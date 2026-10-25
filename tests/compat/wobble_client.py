"""Head wobbling on a client's audio (WebRTC), on a Wireless: a client
streams a steady tone to the robot's speaker with wobbling on, and stops it
three ways: it just stops sending, it stops and the app calls
clear_incoming_audio (barge-in), or it disconnects mid-tone. A second
client records what the mixer commands (start/stop_recording: the Rust
daemon only) and reports how far the command is from where it started, 1 s
after the stop. Wakes the robot up first and puts it back to sleep.

    GST_PLUGIN_PATH=... <reachy_mini>/.venv/bin/python -I tests/compat/wobble_client.py [host[:port]]
"""

import json
import sys
import time
import urllib.request

import numpy as np

from reachy_mini import ReachyMini
from reachy_mini.io.protocol import SetWobblingCmd

host, _, port = (sys.argv[1] if len(sys.argv) > 1 else "localhost").partition(":")
port = int(port or 8000)


def off_by(a, b):
    """How far pose `b` is from `a`: mm, deg."""
    cos = (np.trace(a[:3, :3].T @ b[:3, :3]) - 1) / 2
    return 1000 * np.linalg.norm(b[:3, 3] - a[:3, 3]), float(np.degrees(np.arccos(np.clip(cos, -1, 1))))


def stream(speaker, seconds):
    """A 220 Hz tone at -13 dBFS, pushed in 20 ms chunks at playback pace."""
    rate = speaker.media.get_output_audio_samplerate()
    n = rate // 50
    t0 = time.time()
    for i in range(int(seconds * 50)):
        t = (np.arange(n) + i * n) / rate
        speaker.media.push_audio_sample((0.3 * np.sin(2 * np.pi * 220 * t)).astype(np.float32))
        time.sleep(max(0.0, t0 + (i + 1) / 50 - time.time()))


def case(control, speaker, how):
    """Streams 2 s, stops `how`; (largest sway, command 1 s later) vs before."""
    control.start_recording()
    stream(speaker, 2.0)
    if how == "barge-in":
        req = urllib.request.Request(f"http://{host}:{port}/api/media/clear_incoming_audio", method="POST")
        urllib.request.urlopen(req, timeout=5).read()
    elif how == "disconnect":
        speaker.__exit__(None, None, None)
    time.sleep(1.0)
    heads = [np.array(r["head"]) for r in control.stop_recording()]
    sway = max(off_by(heads[0], h)[1] for h in heads)
    return sway, off_by(heads[0], heads[-1])


def client():
    mini = ReachyMini(host=host, port=port, connection_mode="network")
    mini.media.start_playing()
    time.sleep(2.0)  # the send chain negotiates
    return mini


results = {}
# Not no_media: that releases the daemon's media, WebRTC included.
with ReachyMini(host=host, port=port, connection_mode="network") as control:
    control.enable_motors()
    control.wake_up()
    control.client.send_command(SetWobblingCmd(enabled=True))
    speaker = client()
    for how in ("stops sending", "barge-in"):
        results[how] = case(control, speaker, how)
        time.sleep(1.0)
    results["disconnect"] = case(control, speaker, "disconnect")
    control.client.send_command(SetWobblingCmd(enabled=False))
    control.goto_sleep()
    control.disable_motors()

for how, (sway, (mm, deg)) in results.items():
    print(f"{how:14s} swayed up to {sway:4.1f} deg; 1 s after, the command is {mm:.4f} mm, {deg:.4f} deg off")
print(json.dumps({k: [v[0], *v[1]] for k, v in results.items()}))
assert all(sway > 2 for sway, _ in results.values()), "the client's audio didn't sway the head"
for how in ("barge-in", "disconnect"):
    assert results[how][1][1] < 0.01, f"{how}: the command stays off"
print("OK")
