"""set_automatic_body_yaw on a Wireless: the head yawed 80 deg with the body
told 0. Off, the body stays at 0 and the head turns alone; on (the SDK's
default), the body takes what is past 65 deg. Wakes the robot up first and
puts it back to sleep.

    <reachy_mini>/.venv/bin/python -I tests/compat/body_yaw.py [host[:port]]
"""

import math
import sys
import time

from reachy_mini import ReachyMini
from reachy_mini.utils import create_head_pose

host, _, port = (sys.argv[1] if len(sys.argv) > 1 else "localhost").partition(":")
port = int(port or 8000)


def body_at_80(mini):
    mini.goto_target(head=create_head_pose(yaw=80, z=10, mm=True), body_yaw=0.0, duration=1.5)
    time.sleep(0.5)
    body = math.degrees(mini.get_current_joint_positions()[0][0])
    mini.goto_target(head=create_head_pose(), body_yaw=0.0, duration=1.5)
    return body


with ReachyMini(host=host, port=port, connection_mode="network", media_backend="no_media") as mini:
    mini.enable_motors()
    mini.wake_up()
    mini.set_automatic_body_yaw(False)
    fixed = body_at_80(mini)
    mini.set_automatic_body_yaw(True)
    automatic = body_at_80(mini)
    mini.goto_sleep()
    mini.disable_motors()

print(f"head at 80 deg: body {fixed:.1f} deg without automatic body yaw, {automatic:.1f} with it")
assert abs(fixed) < 3, "without automatic body yaw the body must stay at 0"
assert abs(automatic - 15) < 4, "with it, the body takes the 15 deg past 65"
print("OK")
