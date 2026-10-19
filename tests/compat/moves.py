"""The /api/move routes, checked against the Python daemon's models.

wake_up, its stand-down when already up, set_target (REST and WebSocket),
a recorded emotion from the HF cache, goto_sleep and its torque off, and
the ws/updates events. The daemon needs the emotions dataset in its HF
cache (HF_HUB_CACHE). Run with
reachy_mini's venv, against a daemon (--mock-bus on the laptop):

    <reachy_mini>/.venv/bin/python -I tests/compat/moves.py [host]
"""

import json
import sys
import time
import urllib.error
import urllib.request

import numpy as np
from websockets.sync.client import connect

from reachy_mini.daemon.app.models import FullState
from reachy_mini.daemon.app.routers.move import MoveUUID
from reachy_mini.reachy_mini import SLEEP_HEAD_POSE

host = sys.argv[1] if len(sys.argv) > 1 else "localhost"
base = f"http://{host}:8000"


def call(path: str, method: str = "GET", body: object = None) -> object:
    data = json.dumps(body).encode() if body is not None else None
    req = urllib.request.Request(base + path, data=data, method=method, headers={"Content-Type": "application/json"})
    with urllib.request.urlopen(req, timeout=5) as r:
        return json.loads(r.read())


def status(path: str, method: str = "GET") -> int:
    try:
        with urllib.request.urlopen(urllib.request.Request(base + path, method=method), timeout=5) as r:
            return r.status
    except urllib.error.HTTPError as e:
        return e.code


def state() -> FullState:
    return FullState.model_validate(call("/api/state/full?use_pose_matrix=true"))


def near(pose, expected: np.ndarray) -> bool:
    """Measured vs commanded: FK of the read joints lands ~1 deg off."""
    time.sleep(0.2)
    return np.allclose(pose.m, expected.flatten(), atol=0.03)


def wait_done(updates, uuid: str) -> float:
    """Seconds until the move's terminal event; checks the event sequence."""
    t0 = time.time()
    kinds = []
    while True:
        event = json.loads(updates.recv(timeout=10))
        if event["uuid"] != uuid:
            continue
        kinds.append(event["type"])
        if event["type"] in ("move_completed", "move_failed", "move_cancelled"):
            assert kinds == ["move_started", "move_completed"], kinds
            return time.time() - t0


with connect(f"ws://{host}:8000/api/move/ws/updates") as updates:
    call("/api/motors/set_mode/enabled", "POST")

    move = MoveUUID.model_validate(call("/api/move/play/wake_up", "POST"))
    assert [MoveUUID.model_validate(m).uuid for m in call("/api/move/running")] == [move.uuid]
    took = wait_done(updates, str(move.uuid))
    s = state()
    assert near(s.head_pose, np.eye(4)), s.head_pose
    assert np.allclose(s.antennas_position, [-0.1745, 0.1745], atol=1e-2), s.antennas_position
    assert call("/api/move/running") == []
    print(f"wake_up: done in {took:.2f} s, head at init")

    move = MoveUUID.model_validate(call("/api/move/play/wake_up", "POST"))
    took = wait_done(updates, str(move.uuid))
    assert took < 0.3, took
    print(f"wake_up again: stood down in {took:.2f} s")

    # FullBodyTarget, as a pose with defaults (radians) and as a matrix.
    assert call("/api/move/set_target", "POST", {"target_head_pose": {"yaw": 0.2}, "target_antennas": [0.3, -0.3]}) == {"status": "ok"}
    time.sleep(0.3)
    s = state()
    yaw = np.arctan2(s.head_pose.m[4], s.head_pose.m[0])
    assert abs(yaw - 0.2) < 1e-2 and np.allclose(s.antennas_position, [0.3, -0.3], atol=1e-2), (yaw, s)
    assert call("/api/move/set_target", "POST", {"target_head_pose": {"m": np.eye(4).flatten().tolist()}}) == {"status": "ok"}
    with connect(f"ws://{host}:8000/api/move/ws/set_target") as ws:
        ws.send(json.dumps({"target_body_yaw": 0.1}))
        ws.send("not json")
        assert json.loads(ws.recv(timeout=2))["status"] == "error"
    time.sleep(0.3)
    assert abs(state().body_yaw - 0.1) < 1e-2
    print("set_target: REST (xyzrpy, matrix) and WebSocket")

    # A recorded emotion from the HF cache, 2.14 s long.
    emotions = "pollen-robotics/reachy-mini-emotions-library"
    names = call(f"/api/move/recorded-move-datasets/list/{emotions}")
    assert "inquiring1" in names and len(names) > 50, names
    move = MoveUUID.model_validate(call(f"/api/move/play/recorded-move-dataset/{emotions}/inquiring1", "POST"))
    took = wait_done(updates, str(move.uuid))
    assert 2.1 <= took < 2.6, took
    for bad in (
        "/api/move/recorded-move-datasets/list/nobody/nothing",
        "/api/move/recorded-move-datasets/list/..%2F..%2F..%2Fetc",
        "/api/move/recorded-move-datasets/list/../../etc",
    ):
        assert status(bad) in (400, 404), bad  # soup refuses some itself
    assert status(f"/api/move/play/recorded-move-dataset/{emotions}/nothing", "POST") == 404
    print(f"recorded move: {len(names)} emotions listed, inquiring1 played in {took:.2f} s")

    move = MoveUUID.model_validate(call("/api/move/play/goto_sleep", "POST"))
    time.sleep(0.5)
    ignored = call("/api/move/set_target", "POST", {"target_head_pose": {"yaw": 0.5}})
    assert ignored == {"status": "ignored", "reason": "move_running"}, ignored
    took = wait_done(updates, str(move.uuid)) + 0.5
    s = state()
    assert near(s.head_pose, SLEEP_HEAD_POSE), s.head_pose
    assert s.control_mode.value == "disabled", s.control_mode
    print(f"goto_sleep: done in {took:.2f} s, head down, torque off; set_target ignored meanwhile")

spec = call("/openapi.json")
assert {"/api/move/running", "/api/move/play/wake_up", "/api/move/play/goto_sleep", "/api/move/set_target"} <= set(spec["paths"])
print("OK")
