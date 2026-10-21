"""Phase 0 slice: the shipped Python SDK drives the Rust daemon, unmodified.

Connect, enable the motors, glide the head up and 20 degrees left with a
50 Hz stream of set_target (as SDK apps do), read the measured pose back
(reachyminisrc ! reachyfk), goto_target 15 degrees right, glide back down
to the sleep pose (set_target works again after a move), release.
Run with reachy_mini's venv:

    <reachy_mini>/.venv/bin/python -I tests/compat/slice.py [host[:port]]

host defaults to localhost (a daemon started with --mock-bus).
"""

import json
import sys
import time

import numpy as np

from websockets.sync.client import connect

from reachy_mini import ReachyMini
from reachy_mini.io.protocol import server_msg_adapter
from reachy_mini.reachy_mini import SLEEP_HEAD_POSE
from reachy_mini.utils import create_head_pose
from reachy_mini.utils.interpolation import linear_pose_interpolation
from reachy_mini.utils.rotation import Rotation as R

# host or host:port, default localhost:8000.
host, _, port = (sys.argv[1] if len(sys.argv) > 1 else "localhost").partition(":")
port = int(port or 8000)


def yaw_deg(mini: ReachyMini) -> float:
    pose = mini.get_current_head_pose()
    return float(R.from_matrix(pose[:3, :3]).as_euler("xyz", degrees=True)[2])


def glide(mini: ReachyMini, target: np.ndarray, seconds: float = 2.0) -> None:
    """set_target at 50 Hz from the measured pose to `target`, smoothstep."""
    start = mini.get_current_head_pose()
    steps = int(seconds * 50)
    for i in range(1, steps + 1):
        t = i / steps
        mini.set_target(head=linear_pose_interpolation(start, target, t * t * (3 - 2 * t)))
        time.sleep(1 / 50)
    time.sleep(0.5)


# The SDK drops messages that don't validate: check them strictly first.
with connect(f"ws://{host}:{port}/ws/sdk") as ws:
    seen: dict[str, int] = {}
    t0 = time.time()
    while time.time() - t0 < 1.5:
        raw = ws.recv(timeout=1.5)
        msg = server_msg_adapter.validate_json(raw)
        seen[msg.type] = seen.get(msg.type, 0) + 1
print(f"server messages in 1.5 s, all valid: {seen}")
assert {"joint_positions", "head_pose", "daemon_status"} <= set(seen), seen

with ReachyMini(host=host, port=port, media_backend="no_media", connection_mode="network") as mini:
    status = mini.client.get_status()
    print(f"connected: {status.state.value}, motors {status.backend_status.motor_control_mode.value}")

    mini.enable_motors()
    mini.start_recording()
    glide(mini, create_head_pose(yaw=20, degrees=True))
    left = yaw_deg(mini)
    print(f"yaw after gliding to yaw=20: {left:.1f} deg")

    recorded = mini.stop_recording()
    # The daemon records what it commanded, one record per 50 Hz tick.
    assert all(len(r["head"]) == 4 and len(r["antennas"]) == 2 for r in recorded)
    print(f"recorded {len(recorded)} commanded targets over {recorded[-1]['time'] - recorded[0]['time']:.1f} s")
    glide(mini, create_head_pose())
    center = yaw_deg(mini)
    print(f"yaw after gliding back: {center:.1f} deg")

    head, antennas = mini.get_current_joint_positions()
    print(f"joints: head {np.round(head, 3).tolist()}, antennas {np.round(antennas, 3).tolist()}")

    # A task the daemon plays; the SDK blocks until its task_progress.
    t0 = time.time()
    mini.goto_target(head=create_head_pose(yaw=-15, degrees=True), duration=1.0)
    goto_s = time.time() - t0
    time.sleep(0.3)
    right = yaw_deg(mini)
    print(f"goto_target to yaw=-15 returned after {goto_s:.2f} s: yaw {right:.1f} deg")
    # A second move relinks the mixer's move pad; the first one's removal
    # must not end it early.
    t0 = time.time()
    mini.goto_target(head=create_head_pose(), duration=0.5)
    again_s = time.time() - t0
    print(f"goto_target back to center returned after {again_s:.2f} s")

    glide(mini, SLEEP_HEAD_POSE)
    mini.disable_motors()

# Check the commanded 20 degree swing, not absolute angles: a real head
# rests a few degrees off (calibration residual, body left at its rest yaw)
# and falls short of the swing, the same with the Python daemon (on a
# Wireless: 18.4 deg one day, 15.9 deg the next for both daemons).
swing = left - center
print(f"swing: {swing:.1f} deg")
assert abs(swing - 20) < 5, swing
assert len(recorded) > 50, len(recorded)
assert abs(right - center + 15) < 3, right
assert 1.0 <= goto_s < 1.5, goto_s
assert 0.5 <= again_s < 1.0, again_s
print("OK")
