#!/bin/sh
# On the robot, in the folder deploy.sh filled: stops the Python daemon,
# starts the signalling server, then the Rust daemon, which spawns its Python
# sidecar. Logs: signalling.log and daemon.log here. Undo: ./restore.sh.
set -eu
cd "$(dirname "$0")"
if pidof reachy-mini-daemon reachy-mini-signalling >/dev/null; then
    echo "Already running: ./restore.sh first." >&2
    exit 1
fi
sudo ${SUDO_ASKPASS:+-A} systemctl stop reachy-mini-daemon

nohup ./reachy-mini-signalling > signalling.log 2>&1 &
sleep 1

# The OS image's gst-plugins-rs (webrtcsink) and libcamera.
export GST_PLUGIN_PATH=/opt/gst-plugins-rs/lib/aarch64-linux-gnu/
export LD_LIBRARY_PATH=$PWD/lib:/usr/local/lib/aarch64-linux-gnu/
export LIBCAMERA_IPA_MODULE_PATH=/usr/local/lib/aarch64-linux-gnu/libcamera/ipa
export LIBCAMERA_IPA_CONFIG_PATH=/usr/local/share/libcamera/ipa
# Its own registry, rebuilt each start: the default one has onnxinference
# blacklisted, and a blacklist sticks until the plugin file changes.
export GST_REGISTRY=$PWD/registry.bin
rm -f "$GST_REGISTRY"
# Face tracking: the shim in lib/ forwards to a working ONNX Runtime, the
# XNNPACK build if deployed, else the Python daemon's.
export ORT_SHIM_THREADS=1
if [ -f lib/libonnxruntime.so.1.27.0 ]; then
    export ORT_SHIM_TARGET="$PWD/lib/libonnxruntime.so.1.27.0" ORT_SHIM_XNNPACK=1
else
    ORT_SHIM_TARGET=$(ls /venvs/mini_daemon/lib/python3*/site-packages/onnxruntime/capi/libonnxruntime.so.1.* 2>/dev/null | head -1)
    export ORT_SHIM_TARGET
fi
# uv, for the sidecar's app installs.
export PATH="$PATH:/opt/uv"
export REACHY_SIDECAR="/venvs/mini_daemon/bin/python $PWD/sidecar.py --wireless-version"
nohup ./reachy-mini-daemon > daemon.log 2>&1 &

for _ in $(seq 50); do
    if curl -sf -o /dev/null http://127.0.0.1:8000/api/daemon/status; then
        echo "Rust daemon up on :8000 (logs: $PWD/daemon.log)."
        exit 0
    fi
    sleep 0.2
done
echo "No answer on :8000 after 10 s, see $PWD/daemon.log." >&2
exit 1
