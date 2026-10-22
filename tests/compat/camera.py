"""The camera for local apps: the shipped SDK's LOCAL backend reads it,
then releases it for direct access and takes it back.

As an app on the robot does: localhost, the camera socket. Run with
reachy_mini's venv, on the machine the daemon runs on (--mock-bus on the
laptop streams a test pattern):

    <reachy_mini>/.venv/bin/python -I tests/compat/camera.py [port]
"""

import os
import sys
import time

import numpy as np

from reachy_mini import ReachyMini
from reachy_mini.daemon.utils import CAMERA_SOCKET_PATH
from reachy_mini.media.media_manager import MediaBackend

port = int(sys.argv[1]) if len(sys.argv) > 1 else 8000


def status_when(mini, ok, secs: float = 2.0):
    """The daemon_status once `ok` holds: it is broadcast at 1 Hz."""
    t0 = time.time()
    while not ok(status := mini.client.get_status()) and time.time() - t0 < secs:
        time.sleep(0.1)
    return status

with ReachyMini(host="localhost", port=port, connection_mode="localhost_only") as mini:
    status = mini.client.get_status()
    assert not status.no_media and status.camera_specs_name == "wireless", status
    assert mini.media.backend == MediaBackend.LOCAL, mini.media.backend
    print(f"status: no_media={status.no_media}, camera {status.camera_specs_name}; SDK on the {mini.media.backend.value} backend ({CAMERA_SOCKET_PATH})")

    frames, t0 = [], time.time()
    while time.time() - t0 < 3:
        frame = mini.media.get_frame()
        if frame is not None and (not frames or not np.array_equal(frame, frames[-1])):
            frames.append(frame)
        time.sleep(0.01)

    # Lent to the app (Daemon.release_media), then taken back.
    mini.release_media()
    status = status_when(mini, lambda s: s.media_released)
    assert status.media_released and not status.no_media, status
    assert not os.path.exists(CAMERA_SOCKET_PATH), "the camera is freed"
    mini.acquire_media()
    status = status_when(mini, lambda s: not s.media_released)
    assert not status.media_released and os.path.exists(CAMERA_SOCKET_PATH), status
    time.sleep(1)
    assert mini.media.get_frame() is not None, "frames again after acquire"
    print("release: socket gone, media_released=True, no_media=False; acquire: frames again")

# An app asking for no_media takes the camera, and gives it back on exit.
with ReachyMini(host="localhost", port=port, connection_mode="localhost_only", media_backend="no_media") as mini:
    assert status_when(mini, lambda s: s.media_released).media_released
    assert not os.path.exists(CAMERA_SOCKET_PATH)
assert os.path.exists(CAMERA_SOCKET_PATH), "given back when the app exits"
print("no_media app: camera released while it runs, back after")

assert frames, "no frame"
assert frames[0].shape == (720, 1280, 3) and frames[0].dtype == np.uint8, frames[0].shape
fps = len(frames) / 3
assert 7 <= fps <= 11, fps  # media_server.IPC_FPS = 10
assert not np.array_equal(frames[0], frames[-1]), "frames never change"
print(f"frames: {frames[0].shape} {frames[0].dtype}, {len(frames)} distinct in 3 s ({fps:.1f} fps)")
print("OK")
