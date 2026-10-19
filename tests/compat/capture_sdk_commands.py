"""Record what the Python SDK sends on /ws/sdk, one JSON message per line.

Calls the real ReachyMini methods with a client whose socket only records,
so the fixtures are the SDK's own wire output, nothing written by hand.
tests/protocol.rs parses every line. Run with reachy_mini's venv:

    <reachy_mini>/.venv/bin/python -I tests/compat/capture_sdk_commands.py

Writes tests/fixtures/sdk_commands.jsonl.
"""

import threading
from pathlib import Path

import numpy as np

from reachy_mini import ReachyMini
from reachy_mini.io.protocol import SetSpeechOffsetsCmd, SetWobblingCmd, SetHeadTrackingCmd
from reachy_mini.io.ws_client import WSClient
from reachy_mini.utils import create_head_pose

sent: list[str] = []


class RecordingSocket:
    def send(self, text: str) -> None:
        sent.append(text)


# A WSClient without its connection: the real send_command/send_task_request.
client = WSClient.__new__(WSClient)
client._ws = RecordingSocket()
client._is_alive = True
client.tasks = {}
client._tasks_lock = threading.Lock()
client.wait_for_task_completion = lambda *a, **k: None
client.wait_for_recorded_data = lambda *a, **k: True
client.get_recorded_data = lambda *a, **k: []
client.disconnect = lambda: None

mini = ReachyMini.__new__(ReachyMini)
mini.client = client
mini.is_recording = False
mini._last_head_pose = None

pose = create_head_pose(z=0.01, roll=5, yaw=20, degrees=True)
mini.set_target(head=pose, antennas=[0.1, -0.1], body_yaw=0.2)
mini.set_target(head=pose)
mini.set_target(antennas=np.array([0.3, -0.3]))
mini.set_target(body_yaw=-0.1)
mini.set_target_head_pose(pose)
mini.set_target_antenna_joint_positions([0.2, -0.2])
mini.set_target_body_yaw(0.15)
mini._set_joint_positions([0.0, 0.6, -0.6, 0.6, -0.6, 0.6, -0.6], [0.1, -0.1])
mini.goto_target(head=pose, antennas=[0.1, -0.1], duration=1.0)
mini.goto_target(head=pose, body_yaw=None)
mini.enable_motors()
mini.enable_motors(ids=["right_antenna", "left_antenna"])
mini.disable_motors()
mini.enable_gravity_compensation()
mini.disable_gravity_compensation()
mini.set_automatic_body_yaw(True)
mini.set_automatic_body_yaw(False)
mini.start_recording()
mini.set_target(head=pose)  # records while recording: append_record
mini.stop_recording()
# Sent by the media side's callbacks (wobbling) and the tracking methods.
client.send_command(SetSpeechOffsetsCmd(offsets=[0.001, 0.0, 0.002, 0.01, 0.0, -0.01]))
client.send_command(SetWobblingCmd(enabled=True))
client.send_command(SetHeadTrackingCmd(enabled=True, weight=0.5))
client.send_command(SetHeadTrackingCmd(enabled=False))

out = Path(__file__).parents[1] / "fixtures" / "sdk_commands.jsonl"
out.parent.mkdir(exist_ok=True)
out.write_text("\n".join(sent) + "\n")
print(f"{len(sent)} messages, {len({__import__('json').loads(s)['type'] for s in sent})} types -> {out}")
