"""Head wobbling as an app drives it, on a Wireless: the SDK's set_wobbling,
then a daemon sound (play_sound) sways the head while it plays; stopped
halfway (stop_sound), the commanded head comes back (start/stop_recording:
what the mixer commanded, which only the Rust daemon records; the measured
head can rest a few degrees off after a sway, the platform's play, on both
daemons); with wobbling off nothing moves. The sound is a steady tone,
uploaded and removed: speech has pauses where the sway is exactly zero, and
a stop there would pass without the head being brought back. Wakes the
robot up first and puts it back to sleep.

    <reachy_mini>/.venv/bin/python -I tests/compat/wobble.py [host[:port]]
"""

import io
import json
import sys
import time
import urllib.request
import wave

import numpy as np

from reachy_mini import ReachyMini
from reachy_mini.io.protocol import SetWobblingCmd

host, _, port = (sys.argv[1] if len(sys.argv) > 1 else "localhost").partition(":")
port = int(port or 8000)
sound = "wobble_tone.wav"


def post(route, body=None):
    req = urllib.request.Request(
        f"http://{host}:{port}/api/media/{route}",
        data=json.dumps(body or {}).encode(),
        headers={"Content-Type": "application/json"},
        method="POST",
    )
    urllib.request.urlopen(req, timeout=5).read()


def upload_tone(seconds=4.0, rate=16000):
    """A 220 Hz tone at -13 dBFS, loud enough to sway, to the daemon's sounds."""
    t = np.arange(int(seconds * rate)) / rate
    pcm = (0.3 * 32767 * np.sin(2 * np.pi * 220 * t)).astype("<i2")
    buf = io.BytesIO()
    with wave.open(buf, "wb") as w:
        w.setnchannels(1)
        w.setsampwidth(2)
        w.setframerate(rate)
        w.writeframes(pcm.tobytes())
    boundary = "wobbletone"
    body = (
        f'--{boundary}\r\nContent-Disposition: form-data; name="file"; filename="{sound}"\r\n'
        "Content-Type: audio/wav\r\n\r\n"
    ).encode() + buf.getvalue() + f"\r\n--{boundary}--\r\n".encode()
    req = urllib.request.Request(
        f"http://{host}:{port}/api/media/sounds/upload",
        data=body,
        headers={"Content-Type": f"multipart/form-data; boundary={boundary}"},
        method="POST",
    )
    urllib.request.urlopen(req, timeout=10).read()


def off_by(start, pose):
    """How far `pose` is from `start`: mm, deg."""
    cos = (np.trace(start[:3, :3].T @ pose[:3, :3]) - 1) / 2
    return 1000 * np.linalg.norm(pose[:3, 3] - start[:3, 3]), float(np.degrees(np.arccos(np.clip(cos, -1, 1))))


def play_and_watch(mini, seconds=3.0):
    """Plays `sound` for `seconds`; the head's largest move off where it
    started, and how far the command is 0.6 s after the sound is stopped
    from the one before it (mm, deg)."""
    start = mini.get_current_head_pose()
    mini.start_recording()
    post("play_sound", {"file": sound})
    mm = deg = 0.0
    t0 = time.time()
    while time.time() - t0 < seconds:
        m, d = off_by(start, mini.get_current_head_pose())
        mm, deg = max(mm, m), max(deg, d)
        time.sleep(0.02)
    post("stop_sound")
    time.sleep(0.6)
    commanded = mini.stop_recording()
    if not commanded:
        return (mm, deg), None
    return (mm, deg), off_by(np.array(commanded[0]["head"]), np.array(commanded[-1]["head"]))


upload_tone()
with ReachyMini(host=host, port=port, connection_mode="network", media_backend="no_media") as mini:
    mini.enable_motors()
    mini.wake_up()
    time.sleep(1.0)
    mini.client.send_command(SetWobblingCmd(enabled=True))
    # Stopped while it speaks: the wobbler never reaches the sound's end.
    on, after = play_and_watch(mini, seconds=1.5)
    mini.client.send_command(SetWobblingCmd(enabled=False))
    time.sleep(0.5)
    off, _ = play_and_watch(mini)
    mini.goto_sleep()
    mini.disable_motors()
urllib.request.urlopen(
    urllib.request.Request(f"http://{host}:{port}/api/media/sounds/{sound}", method="DELETE"), timeout=5
).read()

stopped = "n/a (not recorded)" if after is None else f"{after[0]:.4f} mm, {after[1]:.4f} deg off"
print(
    f"wobbling on: head moved {on[0]:.1f} mm, {on[1]:.1f} deg; once stopped the command is {stopped};"
    f" wobbling off: {off[0]:.1f} mm, {off[1]:.1f} deg"
)
assert on[1] > 2 * max(off[1], 0.5), "the sound didn't sway the head"
assert after is None or (after[1] < 0.01 and after[0] < 0.01), "stopped mid-sound, the command stays off"
print("OK")
