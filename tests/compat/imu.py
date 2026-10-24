"""The IMU as clients see it, on a Wireless at rest: the SDK's `mini.imu`,
`imu_data` at 50 Hz on /ws/sdk, /api/state/imu and /api/state/full.

    <reachy_mini>/.venv/bin/python -I tests/compat/imu.py [host[:port]]
"""

import json
import math
import sys
import time
import urllib.request

from websockets.sync.client import connect

from reachy_mini import ReachyMini

host, _, port = (sys.argv[1] if len(sys.argv) > 1 else "localhost").partition(":")
port = int(port or 8000)


def plausible(imu, where):
    assert set(imu) == {"accelerometer", "gyroscope", "quaternion", "temperature"}, (where, imu)
    g = math.dist(imu["accelerometer"], [0, 0, 0])
    assert 9.0 < g < 10.6, f"{where}: |acc| {g:.2f} m/s² at rest"
    assert max(abs(w) for w in imu["gyroscope"]) < 0.1, f"{where}: gyro {imu['gyroscope']} at rest"
    q = math.dist(imu["quaternion"], [0, 0, 0, 0])
    assert abs(q - 1) < 1e-6, f"{where}: |q| {q}"
    assert 0 < imu["temperature"] < 90, f"{where}: {imu['temperature']} °C"
    return g


imu = json.loads(urllib.request.urlopen(f"http://{host}:{port}/api/state/imu", timeout=5).read())
g = plausible(imu, "/api/state/imu")
full = json.loads(urllib.request.urlopen(f"http://{host}:{port}/api/state/full?with_imu=true", timeout=5).read())
plausible(full["imu"], "/api/state/full")
print(f"/api/state/imu: |acc| {g:.2f} m/s², q {[round(v, 3) for v in imu['quaternion']]}, {imu['temperature']} °C")

with connect(f"ws://{host}:{port}/ws/sdk") as ws:
    t0, n = time.monotonic(), 0
    while time.monotonic() - t0 < 3:
        if json.loads(ws.recv(timeout=2)).get("type") == "imu_data":
            n += 1
rate = n / 3
assert 40 < rate < 60, f"imu_data at {rate:.1f} Hz"
print(f"/ws/sdk: imu_data at {rate:.1f} Hz")

with ReachyMini(host=host, port=port, connection_mode="network") as mini:
    time.sleep(0.5)
    plausible(mini.imu, "mini.imu")
print("mini.imu: ok")
print("OK")
