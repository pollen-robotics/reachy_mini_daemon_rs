"""Camera and mic over WebRTC, as a remote app gets them: the shipped SDK's
WEBRTC backend (webrtcsrc) against the daemon's webrtcsink.

Run with reachy_mini's venv and gst-plugins-rs on GST_PLUGIN_PATH (the SDK's
webrtcsrc), against a daemon (--mock-bus on the laptop streams test
sources):

    GST_PLUGIN_PATH=... <reachy_mini>/.venv/bin/python -I tests/compat/webrtc.py [host[:port]]
"""

import sys
import time

import numpy as np

from reachy_mini import ReachyMini
from reachy_mini.media.media_manager import MediaBackend

host, _, port = (sys.argv[1] if len(sys.argv) > 1 else "localhost").partition(":")
port = int(port or 8000)

with ReachyMini(host=host, port=port, connection_mode="network") as mini:
    assert mini.media.backend == MediaBackend.WEBRTC, mini.media.backend
    status = mini.client.get_status()
    print(f"SDK on the {mini.media.backend.value} backend, signalling at {status.wlan_ip or 'localhost'}:8443")

    mini.media.start_recording()
    frames, audio, t0 = [], [], time.time()
    while time.time() - t0 < 8 and (len(frames) < 20 or sum(len(a) for a in audio) < 16000):
        frame = mini.media.get_frame()
        if frame is not None and (not frames or not np.array_equal(frame, frames[-1])):
            frames.append(frame)
        sample = mini.media.get_audio_sample()
        if sample is not None:
            audio.append(sample)
        time.sleep(0.01)
    rate = mini.media.get_input_audio_samplerate()

assert len(frames) >= 20, f"{len(frames)} frames in 8 s"
assert frames[0].ndim == 3 and frames[0].shape[2] == 3, frames[0].shape
assert not np.array_equal(frames[0], frames[-1]), "frames never change"
samples = np.concatenate(audio) if audio else np.zeros(0)
assert len(samples) >= 16000, f"{len(samples)} audio samples"
rms = float(np.sqrt(np.mean(samples.astype(np.float64) ** 2)))
# A live mic has a noise floor (~1e-3 in a quiet room); a dead stream is 0.
assert rms > 1e-4, f"dead mic: rms {rms}"
print(f"video: {len(frames)} distinct frames {frames[0].shape}; audio: {len(samples)} samples at {rate} Hz, rms {rms:.3f}")
print("OK")
