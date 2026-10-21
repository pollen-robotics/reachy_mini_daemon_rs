"""The sound routes, called as the SDK's WebRTC client calls them.

Upload, list, play (by uploaded path, uploaded name, asset name), stop,
delete, media status; and the refusals: non-audio content, a bad extension,
an oversized body, unknown sounds, path traversal. Run with reachy_mini's
venv, against a daemon (--mock-bus on the laptop):

    <reachy_mini>/.venv/bin/python -I tests/compat/sounds.py [host[:port]]
"""

import json
import sys
from pathlib import Path

import requests

import reachy_mini

host, _, port = (sys.argv[1] if len(sys.argv) > 1 else "localhost").partition(":")
base = f"http://{host}:{int(port or 8000)}/api/media"
wav = Path(reachy_mini.__file__).parent / "assets" / "count.wav"

status = requests.get(f"{base}/status", timeout=5).json()
assert set(status) == {"available", "released", "no_media"}, status
print(f"status: {status}")

# Upload as WebRtcClient.upload_sound does, then play what it returns.
with open(wav, "rb") as f:
    r = requests.post(f"{base}/sounds/upload", files={"file": ("rust_test.wav", f)}, timeout=30)
assert r.status_code == 200, (r.status_code, r.text)
path = r.json()["path"]
assert path == "/tmp/reachy_mini_sounds/rust_test.wav", path
assert "rust_test.wav" in requests.get(f"{base}/sounds", timeout=5).json()["files"]
for file in (path, "rust_test.wav", "wake_up.wav", "impatient1.wav"):
    r = requests.post(f"{base}/play_sound", json={"file": file}, timeout=5)
    assert r.json() == {"status": "ok"}, (file, r.status_code, r.text)
assert requests.post(f"{base}/stop_sound", timeout=5).json() == {"status": "ok"}
print("upload, list, play by path / upload name / asset, stop: ok")

# Refusals.
def upload(name: str, data: bytes) -> int:
    return requests.post(f"{base}/sounds/upload", files={"file": (name, data)}, timeout=30).status_code

assert upload("fake.wav", b"this is not audio" * 100) == 400
assert upload("song.exe", wav.read_bytes()) == 400
assert upload("big.wav", b"\0" * (26 * 1024 * 1024)) == 413
assert "fake.wav" not in requests.get(f"{base}/sounds", timeout=5).json()["files"], "a refused upload is not kept"
r = requests.post(f"{base}/play_sound", json={"file": "nothing_like_this.wav"}, timeout=5)
assert r.status_code == 404, r.status_code
assert requests.post(f"{base}/play_sound", json={"file": "/dev/zero"}, timeout=5).status_code == 404
assert requests.delete(f"{base}/sounds/..", timeout=5).status_code in (400, 404)
assert requests.delete(f"{base}/sounds/nothing.wav", timeout=5).status_code == 404
print("refused: non-audio, bad extension, 26 MiB, unknown sound, /dev/zero, traversal, missing file")

assert requests.delete(f"{base}/sounds/rust_test.wav", timeout=5).json() == {"status": "ok"}
assert "rust_test.wav" not in requests.get(f"{base}/sounds", timeout=5).json()["files"]
spec = requests.get(f"http://{host}:{int(port or 8000)}/openapi.json", timeout=5).json()
media = sorted(p for p in spec["paths"] if p.startswith("/api/media"))
print(f"delete: ok; spec: {media}")
print("OK")
