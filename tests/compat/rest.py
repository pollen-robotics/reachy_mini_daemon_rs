"""The REST routes clients call, checked against the Python daemon's models.

Run with reachy_mini's venv, against a daemon (--mock-bus on the laptop):

    <reachy_mini>/.venv/bin/python -I tests/compat/rest.py [host[:port]]
"""

import json
import socket
import sys
import time
import urllib.error
import urllib.request
from pathlib import Path

from websockets.sync.client import connect

import reachy_mini

from reachy_mini.daemon.app.models import FullState
from reachy_mini.daemon.app.routers.motors import MotorStatus
from reachy_mini.io.protocol import DaemonStatus

# host or host:port, default localhost:8000.
host, _, port = (sys.argv[1] if len(sys.argv) > 1 else "localhost").partition(":")
port = int(port or 8000)
base = f"http://{host}:{port}"


def call(path: str, method: str = "GET", headers: dict | None = None, body: dict | None = None) -> tuple[int, object]:
    headers = dict(headers or {})
    data = None
    if body is not None:
        data = json.dumps(body).encode()
        headers["Content-Type"] = "application/json"
    req = urllib.request.Request(base + path, data=data, method=method, headers=headers)
    try:
        with urllib.request.urlopen(req, timeout=5) as r:
            body = r.read()
            return r.status, json.loads(body) if body else None
    except urllib.error.HTTPError as e:
        return e.code, json.loads(e.read())


def raw_status(request: str) -> int:
    """Status code of a hand-written request (for duplicate headers)."""
    with socket.create_connection((host, port), timeout=5) as s:
        s.sendall(request.encode())
        return int(s.recv(4096).split(b" ")[1])


status = DaemonStatus.model_validate(call("/api/daemon/status")[1])
print(f"/api/daemon/status: {status.state.value}, motors {status.backend_status.motor_control_mode.value}")

full = FullState.model_validate(call("/api/state/full?with_head_joints=true&with_imu=true")[1])
assert full.head_pose is not None and full.head_joints and len(full.antennas_position) == 2, full
print(f"/api/state/full: yaw {full.head_pose.yaw:.3f}, body {full.body_yaw:.3f}, imu {full.imu}")
matrix = FullState.model_validate(call("/api/state/full?use_pose_matrix=true")[1])
assert len(matrix.head_pose.m) == 16, matrix
# Raw: an older FullState would drop the target_* fields silently.
flags = "with_target_head_pose=true&with_target_head_joints=true&with_target_body_yaw=true&with_target_antenna_positions=true"
targets = call(f"/api/state/full?{flags}")[1]
assert targets["target_head_pose"] is None or "yaw" in targets["target_head_pose"], targets
assert targets["target_head_joints"] is None or len(targets["target_head_joints"]) == 7, targets
assert targets["target_antennas_position"] is None or len(targets["target_antennas_position"]) == 2, targets
print(f"/api/state/full targets: {targets['target_head_pose']}, joints {targets['target_head_joints']}")

for mode in ("enabled", "disabled"):
    code, body = call(f"/api/motors/set_mode/{mode}", "POST")
    assert code == 200, (code, body)
    now = MotorStatus.model_validate(call("/api/motors/status")[1]).mode.value
    assert now == mode, (mode, now)
print("/api/motors/set_mode: enabled, disabled round-trip")
assert call("/api/motors/set_mode/gravity_compensation", "POST")[0] == 400
assert call("/api/motors/set_mode/whatever", "POST")[0] == 422
assert call("/api/motors/status", "POST")[0] == 405


def state() -> tuple[str, str]:
    s = DaemonStatus.model_validate(call("/api/daemon/status")[1])
    return s.state.value, s.backend_status.motor_control_mode.value


# The daemon start/stop the native apps call (the robot moves: wake, sleep).
code, job = call("/api/daemon/start?wake_up=true", "POST")
assert code == 200 and job["job_id"], (code, job)
assert state() == ("running", "enabled"), state()
assert call("/api/daemon/stop?goto_sleep=true", "POST")[0] == 200
# The sleep waits for the wake_up; meanwhile a start is refused, as Python's.
assert state()[0] == "stopping", state()
assert call("/api/daemon/start?wake_up=false", "POST") == (409, {"detail": "Daemon is busy."})
deadline = time.time() + 20
while state() != ("stopped", "disabled"):
    assert time.time() < deadline, state()
    time.sleep(0.2)
assert call("/api/daemon/start?wake_up=false", "POST")[0] == 200 and state()[0] == "running"
assert call("/api/daemon/stop?goto_sleep=false", "POST")[0] == 200
assert state() == ("stopped", "disabled"), state()
assert call("/api/daemon/start?wake_up=false", "POST")[0] == 200
# The rename, restored after.
name = call("/api/daemon/robot-name")[1]["name"]
assert call("/api/daemon/robot-name", "POST", body={"name": ""})[0] == 422
assert call("/api/daemon/robot-name", "POST", body={"name": "x" * 65})[0] == 422
assert call("/api/daemon/robot-name", "POST", body={"name": f"{name}-compat"}) == (200, {"name": f"{name}-compat"})
assert DaemonStatus.model_validate(call("/api/daemon/status")[1]).robot_name == f"{name}-compat"
assert call("/api/daemon/robot-name", "POST", body={"name": name}) == (200, {"name": name})
print(f"/api/daemon: start/stop (stopping refuses a start), robot-name round-trip ({name})")

with connect(f"ws://{host}:{port}/api/state/ws/full?frequency=20&with_head_joints=true") as ws:
    frames = [FullState.model_validate_json(ws.recv(timeout=2)) for _ in range(10)]
assert all(f.head_joints for f in frames)
print(f"/api/state/ws/full: {len(frames)} valid frames")

# The guard, cases from reachy_mini's tests/unit_tests/test_request_guard.py.
assert call("/api/daemon/status", headers={"Host": "rebind.evil.example.com:8000"}) == (400, {"detail": "Untrusted Host header"})
assert call("/api/motors/set_mode/disabled", "POST", {"Origin": "https://evil.example.com"}) == (403, {"detail": "Cross-origin request rejected"})
assert call("/api/motors/set_mode/disabled", "POST", {"Origin": "tauri://localhost"})[0] == 200
assert call("/api/daemon/status", headers={"Origin": "https://evil.example.com"})[0] == 200  # reads pass
assert raw_status(f"GET /api/daemon/status HTTP/1.1\r\nHost: {host}:{port}\r\nHost: evil.example.com\r\n\r\n") == 400
assert raw_status(f"POST /api/motors/set_mode/disabled HTTP/1.1\r\nHost: {host}:{port}\r\nOrigin: http://localhost\r\nOrigin: https://evil.example.com\r\nContent-Length: 0\r\n\r\n") == 400
# A body over 25 MiB is refused from its headers, before it is read.
assert raw_status(f"POST /api/move/set_target HTTP/1.1\r\nHost: {host}:{port}\r\nContent-Length: 104857600\r\n\r\n") == 413
try:
    with connect(f"ws://{host}:{port}/ws/sdk", origin="https://evil.example.com"):
        raise AssertionError("cross-site WebSocket accepted")
except Exception as e:  # handshake refused
    assert "cross-site" not in str(e), e
with connect(f"ws://{host}:{port}/ws/sdk", origin="http://localhost:3000") as ws:
    ws.recv(timeout=2)
req = urllib.request.Request(base + "/api/daemon/status", headers={"Origin": "http://localhost:5173"})
with urllib.request.urlopen(req, timeout=5) as r:
    assert r.headers["Access-Control-Allow-Origin"] == "http://localhost:5173", dict(r.headers)
pre = urllib.request.Request(base + "/api/motors/set_mode/enabled", method="OPTIONS", headers={"Origin": "tauri://localhost", "Access-Control-Request-Method": "POST", "Access-Control-Request-Headers": "content-type"})
with urllib.request.urlopen(pre, timeout=5) as r:
    assert r.status == 200 and r.headers["Access-Control-Allow-Origin"] == "tauri://localhost", dict(r.headers)
print("guard: rebinding, cross-site POST and WebSocket, duplicate headers, CORS, body size")

# The spec, generated from the Rust types: each route must be one Python
# serves, with the same method; the rest of Python's spec is still to port.
spec = call("/openapi.json")[1]
ours = {(p, m) for p, ops in spec["paths"].items() for m in ops}
assert len(ours) >= 6 and "DaemonStatus" in spec["components"]["schemas"], spec
python_spec = Path(reachy_mini.__file__).parents[2] / "docs/source/API/openapi.json"
if python_spec.exists():
    theirs = {(p, m) for p, ops in json.loads(python_spec.read_text())["paths"].items() for m in ops}
    assert ours <= theirs, ours - theirs
    print(f"/openapi.json: {len(ours)} of Python's {len(theirs)} operations")
# The journal, as the apps' log view gets it (Python also sends "" as a keepalive).
lines = []
with connect(f"ws://{host}:{port}/logs/ws/daemon", open_timeout=5) as ws:
    while len(lines) < 20:
        text = ws.recv(timeout=5)
        if text:
            lines.append(text)
assert all(line[:2] == "20" for line in lines), lines[:3]
print(f"/logs/ws/daemon: {len(lines)} lines, last {lines[-1][:60]!r}")
with urllib.request.urlopen(base + "/docs", timeout=5) as r:
    assert b"swagger-ui" in r.read()
print("OK")
