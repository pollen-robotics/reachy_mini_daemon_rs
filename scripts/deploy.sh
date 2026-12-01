#!/bin/sh
# Copies the Rust daemon, the signalling server, the Python sidecar and the
# robot scripts to a Wireless, in /tmp/reachy_daemon (gone at reboot). Face
# tracking's ONNX Runtime shim and the XNNPACK ONNX Runtime go too if built
# or downloaded (README, "Try it on a robot").
#
#   scripts/deploy.sh [host]      default reachy-mini.local, user pollen
set -eu
cd "$(dirname "$0")/.."
HOST=pollen@${1:-reachy-mini.local}
DEST=/tmp/reachy_daemon
REL=target-docker/cross/aarch64-unknown-linux-gnu/release
SIDECAR=https://raw.githubusercontent.com/pollen-robotics/reachy_mini/rust_daemon_sidecar/src/reachy_mini/daemon/app/sidecar.py

[ -x "$REL/reachy-mini-daemon" ] || { echo "No $REL/reachy-mini-daemon: build it (README, Build)." >&2; exit 1; }
# reachy_mini_signalling, cloned next to this repo's folder.
SIGNALLING=$(ls ../../reachy_mini_signalling/$REL/reachy-mini-signalling \
    ../../reachy_mini_signalling/*/$REL/reachy-mini-signalling 2>/dev/null | head -1)
[ -n "$SIGNALLING" ] || { echo "No reachy-mini-signalling build next to this repo: build it (its README)." >&2; exit 1; }

mkdir -p target-docker/robot
curl -fsSL "$SIDECAR" -o target-docker/robot/sidecar.py

ssh "$HOST" "mkdir -p $DEST/lib"
scp -q "$REL/reachy-mini-daemon" "$SIGNALLING" target-docker/robot/sidecar.py \
    scripts/robot/start.sh scripts/robot/restore.sh "$HOST:$DEST/"
LIBS=$(ls target-docker/cross/libonnxruntime.so.1.21 target-docker/ort/*/libonnxruntime.so.1.* 2>/dev/null || true)
if [ -n "$LIBS" ]; then
    # shellcheck disable=SC2086 # one path per word
    scp -q $LIBS "$HOST:$DEST/lib/"
else
    echo "No ORT shim built: the daemon runs, face tracking answers unavailable."
fi
echo "Deployed to $HOST:$DEST. On the robot: $DEST/start.sh, then $DEST/restore.sh."
