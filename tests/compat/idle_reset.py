"""The idle reset: once the last client leaves, the daemon puts the robot back
to sleep and turns the motors off (Python's idle reset). Two cases:

  left:      a client wakes the head, sleeps it with the SDK's goto_sleep()
             (client-side gotos, motors stay on, as the conversation app
             does) and disconnects: the motors must end up off at the sleep
             pose within a few seconds.
  reconnect: a client wakes the head while a bare /ws/sdk connection holds
             the robot; that one closes and another opens 0.5 s later
             (inside the 1.5 s grace): no reset, the head stays up and
             powered; once that one closes too, the reset happens.
  mid-move:  a bare connection starts a 15 s goto and leaves: the reset
             stops it and sleeps well before it would have ended. Bare
             connections for the timing: an SDK client takes seconds to
             leave (a no_media client hands the camera back).

State is read over REST, no client connected. Works on --mock-bus too.

    <reachy_mini>/.venv/bin/python -I tests/compat/idle_reset.py [host[:port]]
"""

import json
import sys
import threading
import time
import urllib.request

from websockets.sync.client import connect

from reachy_mini import ReachyMini
from reachy_mini.utils import create_head_pose

host, _, port = (sys.argv[1] if len(sys.argv) > 1 else "localhost").partition(":")
port = int(port or 8000)


def state():
    """control_mode, head pitch (deg)."""
    with urllib.request.urlopen(f"http://{host}:{port}/api/state/full", timeout=5) as r:
        s = json.load(r)
    return s["control_mode"], float(s["head_pose"]["pitch"]) * 57.2958


def asleep():
    mode, pitch = state()
    return mode == "disabled" and pitch > 15


def until_asleep(limit=12.0):
    t0 = time.time()
    while time.time() - t0 < limit:
        if asleep():
            return time.time() - t0
        time.sleep(0.2)
    return None


def client():
    return ReachyMini(host=host, port=port, connection_mode="network", media_backend="no_media")


def bare():
    """A /ws/sdk connection that only listens (drained, else it stalls)."""
    ws = connect(f"ws://{host}:{port}/ws/sdk", max_queue=None)
    threading.Thread(target=lambda: [None for _ in ws], daemon=True).start()
    return ws


def awake(mini):
    mini.enable_motors()
    mini.goto_target(head=create_head_pose(), duration=1.0)


# left
with client() as mini:
    awake(mini)
    mini.goto_sleep()
    left_on = state()
took = until_asleep()
print(f"left: after the SDK's goto_sleep {left_on[0]} at {left_on[1]:.0f} deg; motors off at the sleep pose after {took} s")
assert left_on[0] == "enabled", "the SDK's goto_sleep turned the motors off: nothing to test"
assert took is not None, "the motors stayed on after the last client left"

# reconnect
holder = bare()
with client() as mini:
    awake(mini)
holder.close()
time.sleep(0.5)
with bare():
    time.sleep(4.0)
    held = state()
took = until_asleep()
print(f"reconnect: 4 s after a reconnect within 0.5 s {held[0]} at {held[1]:.0f} deg; asleep {took} s after it left")
assert held[0] == "enabled" and held[1] < 15, "a reconnect inside the grace didn't cancel the reset"
assert took is not None, "no reset once the second client left too"

# mid-move
holder = bare()
with client() as mini:
    awake(mini)
head = create_head_pose(z=0.01, mm=False).flatten().tolist()
holder.send(json.dumps({"type": "goto_target", "head": head, "duration": 15.0}))
time.sleep(0.5)
holder.close()
took = until_asleep()
print(f"mid-move: asleep {took} s after leaving a 15 s goto running")
assert took is not None, "the reset waited for the move left running"
print("OK")
