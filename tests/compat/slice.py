"""Phase 0 slice: the shipped Python SDK drives the Rust daemon, unmodified.

Connect, enable the motors, glide the head up and 20 degrees left with a
50 Hz stream of set_target (as SDK apps do), read the measured pose back
(reachyminisrc ! reachyfk), glide back down to the sleep pose, release.
Run with reachy_mini's venv:

    <reachy_mini>/.venv/bin/python -I tests/compat/slice.py [host]

host defaults to localhost (a daemon started with --mock-bus).
"""

import sys
import time

import numpy as np

from reachy_mini import ReachyMini
from reachy_mini.reachy_mini import SLEEP_HEAD_POSE
from reachy_mini.utils import create_head_pose
from reachy_mini.utils.interpolation import linear_pose_interpolation
from reachy_mini.utils.rotation import Rotation as R

host = sys.argv[1] if len(sys.argv) > 1 else "localhost"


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


with ReachyMini(host=host, media_backend="no_media", connection_mode="network") as mini:
    status = mini.client.get_status()
    print(f"connected: {status.state.value}, motors {status.backend_status.motor_control_mode.value}")

    mini.enable_motors()
    glide(mini, create_head_pose(yaw=20, degrees=True))
    left = yaw_deg(mini)
    print(f"yaw after gliding to yaw=20: {left:.1f} deg")

    glide(mini, create_head_pose())
    center = yaw_deg(mini)
    print(f"yaw after gliding back: {center:.1f} deg")

    head, antennas = mini.get_current_joint_positions()
    print(f"joints: head {np.round(head, 3).tolist()}, antennas {np.round(antennas, 3).tolist()}")

    glide(mini, SLEEP_HEAD_POSE)
    mini.disable_motors()

# Check the commanded 20 degree swing, not absolute angles: a real head
# rests a few degrees off (calibration residual, body left at its rest yaw),
# the same with the Python daemon (24.9 / 7.0 deg on a Wireless).
swing = left - center
print(f"swing: {swing:.1f} deg")
assert abs(swing - 20) < 3, swing
print("OK")
