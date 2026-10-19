"""The REST routes clients call, checked against the Python daemon's models.

Run with reachy_mini's venv, against a daemon (--mock-bus on the laptop):

    <reachy_mini>/.venv/bin/python -I tests/compat/rest.py [host]
"""

import json
import sys
import urllib.error
import urllib.request

from websockets.sync.client import connect

from reachy_mini.daemon.app.models import FullState
from reachy_mini.daemon.app.routers.motors import MotorStatus
from reachy_mini.io.protocol import DaemonStatus

host = sys.argv[1] if len(sys.argv) > 1 else "localhost"
base = f"http://{host}:8000"


def call(path: str, method: str = "GET") -> tuple[int, object]:
    req = urllib.request.Request(base + path, method=method)
    try:
        with urllib.request.urlopen(req, timeout=5) as r:
            return r.status, json.loads(r.read())
    except urllib.error.HTTPError as e:
        return e.code, json.loads(e.read())


status = DaemonStatus.model_validate(call("/api/daemon/status")[1])
print(f"/api/daemon/status: {status.state.value}, motors {status.backend_status.motor_control_mode.value}")

full = FullState.model_validate(call("/api/state/full?with_head_joints=true&with_imu=true")[1])
assert full.head_pose is not None and full.head_joints and len(full.antennas_position) == 2, full
print(f"/api/state/full: yaw {full.head_pose.yaw:.3f}, body {full.body_yaw:.3f}, imu {full.imu}")
matrix = FullState.model_validate(call("/api/state/full?use_pose_matrix=true")[1])
assert len(matrix.head_pose.m) == 16, matrix

for mode in ("enabled", "disabled"):
    code, body = call(f"/api/motors/set_mode/{mode}", "POST")
    assert code == 200, (code, body)
    now = MotorStatus.model_validate(call("/api/motors/status")[1]).mode.value
    assert now == mode, (mode, now)
print("/api/motors/set_mode: enabled, disabled round-trip")
assert call("/api/motors/set_mode/gravity_compensation", "POST")[0] == 400
assert call("/api/motors/set_mode/whatever", "POST")[0] == 422
assert call("/api/motors/status", "POST")[0] == 405

with connect(f"ws://{host}:8000/api/state/ws/full?frequency=20&with_head_joints=true") as ws:
    frames = [FullState.model_validate_json(ws.recv(timeout=2)) for _ in range(10)]
assert all(f.head_joints for f in frames)
print(f"/api/state/ws/full: {len(frames)} valid frames")
print("OK")
