# reachy_mini_daemon_rs

The Reachy Mini daemon in Rust, with GStreamer pipelines as the orchestrator:
motors, kinematics, moves, face tracking and media are GStreamer elements
(`reachy_mini_gst`), the control loop is a pipeline, and one GLib main loop
runs the HTTP/WebSocket API, the WebRTC relay and the rest.

Drop-in replacement for the Python daemon: same ports, routes and messages,
so the Python and JS SDKs and the apps work unchanged.

Status: runs a Wireless end to end, robot-tested: motors, moves, the Python
SDK over `/ws/sdk`, REST, WebRTC (LAN and HF central, through
`reachy_mini_signalling`), IMU, face tracking, sound direction, the apps
runner. App installs, HF sign-in and Wi-Fi stay in a Python sidecar it
spawns. Started by hand for now, no systemd unit. `ARCHITECTURE.md` is the
design doc, the roadmap and the resource use against the Python daemon.

## Layout

The build path-depends on `reachy_mini_gst` two folders up, and the deploy
script looks for `reachy_mini_signalling` there too:

```sh
mkdir reachy_mini_daemon && cd reachy_mini_daemon
git clone git@github.com:pollen-robotics/reachy_mini_daemon_rs.git main
cd .. && git clone git@github.com:pollen-robotics/reachy_mini_gst.git
git clone git@github.com:pollen-robotics/reachy_mini_signalling.git
```

giving `reachy_mini_daemon/main/`, `reachy_mini_gst/` and
`reachy_mini_signalling/` side by side; commands below run in
`reachy_mini_daemon/main`.

## Build

Dependencies come from Docker, nothing is installed on the host. Both images
are Debian trixie, like ReachyMiniOS.

```sh
docker build --target native -t reachy-mini-daemon:native docker/
docker build --target cross -t reachy-mini-daemon:cross docker/

run() {  # run <image> <target-subdir> <cmd...>
  docker run --rm --user "$(id -u):$(id -g)" -e HOME=/tmp \
    -v "$(realpath ../..):$(realpath ../..):ro" -v "$PWD:$PWD" -v "$PWD/target-docker:/build" \
    -e CARGO_HOME=/build/cargo -e CARGO_TARGET_DIR="/build/$2" -w "$PWD" "$1" "${@:3}"
}
mkdir -p target-docker
run reachy-mini-daemon:native native cargo test
run reachy-mini-daemon:cross cross cargo build --release --target aarch64-unknown-linux-gnu
```

The workspace root is mounted read-only for `reachy_mini_gst`; this checkout
is mounted writable on top for `Cargo.lock`. Through `reachy_mini_gst` come
the `optional-python` branches of `reachy_mini_rust_kinematics` and
`reachy-mini-motor-controller`, git dependencies pinned by `Cargo.lock`.
`HOME` is set because the gio GNOME proxy module complains loudly without one.

`reachy_mini_signalling` builds with the same images, see its README.

## Try it on a robot

On a Wireless running the Python daemon (tested with reachy_mini 1.15.1).
It needs the OS image's gst-plugins-rs
(`/opt/gst-plugins-rs/lib/aarch64-linux-gnu/gstreamer-1.0/libgstrswebrtc.so`).
The robot is left as it was: everything goes in `/tmp/reachy_daemon`, which
a reboot wipes, and `restore.sh` starts the Python daemon again.

1. Build the daemon and `reachy_mini_signalling` for the robot (`cross`
   above, and its README).
2. For face tracking, build the ONNX Runtime shim. Debian's `onnxinference`
   loads an ONNX Runtime that crashes on the CM4 (SIGILL); the shim stands in
   for it and forwards to one that works (`reachy_mini_gst/robot/ort-shim`):

   ```sh
   SHIM=../../reachy_mini_gst/robot/ort-shim
   run reachy-mini-daemon:cross cross aarch64-linux-gnu-gcc -O2 -shared -fPIC -I$SHIM \
     -Wl,-soname,libonnxruntime.so.1.21 -Wl,--version-script=$SHIM/ort_shim.map \
     -o target-docker/cross/libonnxruntime.so.1.21 $SHIM/ort_shim.c -ldl -lpthread
   ```

   Optionally, the ONNX Runtime built with XNNPACK (about 6 points of a core
   less while tracking), from the private Pollen HF repo; without it, the
   shim uses the Python daemon's:

   ```sh
   hf download pollen-robotics/onnxruntime-cm4-xnnpack --local-dir target-docker/ort
   ```

3. Copy it all to the robot (the sidecar comes from reachy_mini's
   `rust_daemon_sidecar` branch):

   ```sh
   scripts/deploy.sh reachy-mini.local
   ```

4. On the robot, swap daemons (`sudo` asks for pollen's password; without a
   terminal, set `SUDO_ASKPASS` to a script printing it, both scripts then
   use `sudo -A`):

   ```sh
   ssh -t pollen@reachy-mini.local /tmp/reachy_daemon/start.sh
   ```

   Clients connect as usual: the SDKs, the desktop and mobile apps, the
   dashboard on :8000. Logs: `/tmp/reachy_daemon/daemon.log` and
   `signalling.log`.

5. Back to the Python daemon:

   ```sh
   ssh -t pollen@reachy-mini.local /tmp/reachy_daemon/restore.sh
   ```

Without the shim the daemon runs the same, and `set_head_tracking` answers
`unavailable`. `tests/compat/` holds the scripts that check it against the
Python daemon's behaviour, each with its own run line.

## The whole graph

With `GST_DEBUG_DUMP_DOT_DIR` set, the daemon writes `motor.dot` there, the
motor pipeline as GStreamer draws it, `camera.dot` and `sound.dot` (a sound
playing), and `daemon.dot`, all of them together the API (routes, sockets, bus
watch, mDNS) with arrows into the elements each part drives or reads. Both are
rewritten at startup and when a move starts, so the move bin shows too.

```sh
GST_DEBUG_DUMP_DOT_DIR=/tmp/dot reachy-mini-daemon --mock-bus
dot -Tsvg /tmp/dot/daemon.dot -o daemon.svg
```
