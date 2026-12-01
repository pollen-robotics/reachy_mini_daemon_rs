# reachy_mini_daemon

The Reachy Mini daemon in Rust, with GStreamer pipelines as the orchestrator:
motors, kinematics, moves, face tracking and media are GStreamer elements
(`../reachy_mini_gst`), the control loop is a pipeline, and one GLib main loop
runs the HTTP/WebSocket API, the WebRTC relay and the rest.

Drop-in replacement for the Python daemon: same ports, routes and messages,
so the Python and JS SDKs and the apps work unchanged.

Status: phase 0 (the Python SDK over /ws/sdk, REST, guard, mDNS) done,
phase 1 (moves) mostly done. `ARCHITECTURE.md` is the design doc
and the roadmap.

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

The workspace root is mounted read-only because the crate path-depends on
`reachy_mini_gst`, cloned next to this repo's folder (`../../reachy_mini_gst`
from this checkout); this checkout is mounted writable on top for
`Cargo.lock`. Through it come the `optional-python` branches of
`reachy_mini_rust_kinematics` and `reachy-mini-motor-controller`, git
dependencies pinned by `Cargo.lock`. `HOME` is set because
the gio GNOME proxy module complains loudly without one.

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
