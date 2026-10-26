"""Head tracking and wobbling at once, as the conversation app runs them, on
a Wireless with a face in view: tracking on, then a client's voice (a
steady tone over WebRTC) with wobbling on, then the voice stops. Per 3 s
phase: how far the head travels (the path of its pose, measured and, on
the Rust daemon, commanded) and how often the face is seen. The voice must
sway the head on top of tracking, tracking must keep the face meanwhile,
and once the voice stops the sway must go: judged on the phase's last
1.5 s, as the voice still plays (jitter buffer, speaker latency) and the
sway releases (250 ms) for about a second after the client stops. Someone
moving in front of the camera moves the head too, and a face the
detector only catches now and then (a profile) makes the tracker lose it,
recenter after 2 s and find it again, bursts of motion that are not sway:
without a face seen in 3/4 of each phase's checks the run is inconclusive
(exit 2). Wakes the robot up first and puts it back to sleep.

    GST_PLUGIN_PATH=... <reachy_mini>/.venv/bin/python -I tests/compat/track_and_wobble.py [host[:port]]
"""

import sys
import threading
import time

import numpy as np

from reachy_mini import ReachyMini
from reachy_mini.io.protocol import SetWobblingCmd

host, _, port = (sys.argv[1] if len(sys.argv) > 1 else "localhost").partition(":")
port = int(port or 8000)
PHASE = 3.0


def angle(a, b):
    cos = (np.trace(a[:3, :3].T @ b[:3, :3]) - 1) / 2
    return float(np.degrees(np.arccos(np.clip(cos, -1, 1))))


def path(poses):
    """Degrees travelled: the sum of the angles between successive poses."""
    return sum(angle(a, b) for a, b in zip(poses, poses[1:]))


def voice(speaker, stop):
    """A 220 Hz tone, in 20 ms chunks at playback pace, until `stop`."""
    rate = speaker.media.get_output_audio_samplerate()
    n, i, t0 = rate // 50, 0, time.time()
    while not stop.is_set():
        t = (np.arange(n) + i * n) / rate
        speaker.media.push_audio_sample((0.3 * np.sin(2 * np.pi * 220 * t)).astype(np.float32))
        i += 1
        time.sleep(max(0.0, t0 + i / 50 - time.time()))


def phase(mini, name):
    """PHASE s: the head's path, measured (50 Hz) and commanded (every tick,
    the Rust daemon only), whole and over the last half; face seen ratio.
    get_tracked_face waits for the next 1 Hz status: counted aside, so the
    pose is sampled without gaps."""
    faces, done = [], threading.Event()

    def count():
        while not done.is_set():
            faces.append(bool(mini.get_tracked_face().detected))

    counter = threading.Thread(target=count)
    mini.start_recording()
    counter.start()
    measured = []
    t0 = time.time()
    while time.time() - t0 < PHASE:
        measured.append(mini.get_current_head_pose())
        time.sleep(0.02)
    commanded = [np.array(r["head"]) for r in mini.stop_recording()]
    done.set()
    counter.join()
    # The commands when recorded, which cover every tick; else the measures.
    poses = commanded or measured
    return {
        "name": name,
        "measured": path(measured),
        "commanded": path(commanded) if commanded else None,
        "path": path(poses),
        "last half": path(poses[len(poses) // 2 :]),
        "seen": sum(faces),
        "checks": len(faces),
        "poses": commanded,
    }


with ReachyMini(host=host, port=port, connection_mode="network") as mini:
    mini.enable_motors()
    mini.wake_up()
    mini.client.send_command(SetWobblingCmd(enabled=True))
    speaker = ReachyMini(host=host, port=port, connection_mode="network")
    speaker.media.start_playing()
    time.sleep(2.0)  # the send chain negotiates
    mini.start_head_tracking()
    time.sleep(2.0)  # the head settles on the face
    phases = [phase(mini, "tracking")]
    stop = threading.Event()
    talking = threading.Thread(target=voice, args=(speaker, stop))
    talking.start()
    phases.append(phase(mini, "tracking + voice"))
    stop.set()
    talking.join()
    time.sleep(0.5)  # the sway's release (250 ms) and the last hops
    phases.append(phase(mini, "voice stopped"))
    mini.stop_head_tracking()
    mini.client.send_command(SetWobblingCmd(enabled=False))
    speaker.__exit__(None, None, None)
    mini.goto_sleep()
    mini.disable_motors()

for p in phases:
    cmd = "n/a" if p["commanded"] is None else f"{p['commanded']:5.1f} deg"
    print(f"{p['name']:17s} head travelled {p['measured']:5.1f} deg measured, {cmd} commanded; face seen {p['seen']}/{p['checks']}")
    if p["poses"]:
        k = len(p["poses"]) // 6
        print(f"{'':17s} commanded per 0.5 s: {[round(path(p['poses'][i * k:(i + 1) * k + 1]), 1) for i in range(6)]}")
quiet, talk, after = phases
if any(4 * p["seen"] < 3 * p["checks"] for p in (quiet, after)):
    print("inconclusive: the face wasn't steadily in view; face the camera and run again")
    sys.exit(2)
assert 4 * talk["seen"] >= 3 * talk["checks"], "the face was lost while the voice swayed the head"
assert talk["path"] > 3 * max(quiet["path"], 1.0), "the voice didn't sway the tracked head"
assert after["last half"] < max(quiet["path"], 1.0), "the sway outlived the voice"
print("OK")
