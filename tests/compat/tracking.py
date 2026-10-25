"""Head tracking as an app drives it, on a Wireless with a face in view: the
SDK's start_head_tracking / get_tracked_face / stop_head_tracking, the head
turning toward the face. Wakes the robot up first and puts it back to sleep.

    GST_PLUGIN_PATH=... <reachy_mini>/.venv/bin/python -I tests/compat/tracking.py [host[:port]]
"""

import math
import sys
import time

import numpy as np

from reachy_mini import ReachyMini

host, _, port = (sys.argv[1] if len(sys.argv) > 1 else "localhost").partition(":")
port = int(port or 8000)

with ReachyMini(host=host, port=port, connection_mode="network") as mini:
    mini.enable_motors()
    mini.wake_up()
    start = mini.get_current_head_pose()
    mini.start_head_tracking()
    # get_tracked_face waits for the next daemon_status: one a second.
    seen, samples, t0 = 0, 0, time.time()
    while time.time() - t0 < 8:
        face = mini.get_tracked_face()
        seen += bool(face.detected)
        samples += 1
    moved = mini.get_current_head_pose()
    mini.stop_head_tracking()
    time.sleep(1.5)
    after = mini.get_tracked_face()
    mini.goto_sleep()

turn = math.degrees(math.acos(np.clip((np.trace(start[:3, :3].T @ moved[:3, :3]) - 1) / 2, -1, 1)))
print(f"face seen in {seen}/{samples} status samples; head turned {turn:.1f} deg toward it; after stop: detected={after.detected}")
assert seen >= samples // 2, "the face was rarely seen: is someone in front of the camera?"
assert not after.detected, "the face is still reported after stop"
print("OK")
