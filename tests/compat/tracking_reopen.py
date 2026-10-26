"""Head tracking turned on again, on a Wireless with a face in view: the
last session's aim must not come back. Tracks, stops, looks 20 deg down,
waits (reachyfacetrack ticks on and recenters), starts tracking again and
records what the mixer commands (start/stop_recording: the Rust daemon):
the head may only ease toward the face (15% a tick), never jump to an old
aim. Wakes the robot up first and puts it back to sleep.

    GST_PLUGIN_PATH=... <reachy_mini>/.venv/bin/python -I tests/compat/tracking_reopen.py [host[:port]]
"""

import sys
import time

import numpy as np

from reachy_mini import ReachyMini
from reachy_mini.utils import create_head_pose

host, _, port = (sys.argv[1] if len(sys.argv) > 1 else "localhost").partition(":")
port = int(port or 8000)


def angle(a, b):
    cos = (np.trace(a[:3, :3].T @ b[:3, :3]) - 1) / 2
    return float(np.degrees(np.arccos(np.clip(cos, -1, 1))))


with ReachyMini(host=host, port=port, connection_mode="network") as mini:
    mini.enable_motors()
    mini.wake_up()
    mini.start_head_tracking()
    seen = 0
    for _ in range(4):
        seen += bool(mini.get_tracked_face().detected)
    mini.stop_head_tracking()
    mini.goto_target(head=create_head_pose(pitch=20), duration=1.0)
    time.sleep(3.0)
    # Recording a moment before: the jump, if any, is the first tick after it.
    mini.start_recording()
    time.sleep(0.3)
    mini.start_head_tracking()
    time.sleep(0.6)
    heads = [np.array(r["head"]) for r in mini.stop_recording()]
    mini.stop_head_tracking()
    mini.goto_sleep()

steps = [angle(a, b) for a, b in zip(heads, heads[1:])]
print(f"first session: face in {seen}/4 status samples; reopened: largest step {max(steps):.1f} deg over {len(heads)} ticks")
assert seen, "no face in the first session: nothing to leave behind, the test proves nothing"
assert max(steps) < 5, "the head jumped on reopen: a stale aim"
print("OK")
