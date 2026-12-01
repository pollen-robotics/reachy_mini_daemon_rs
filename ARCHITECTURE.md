# Architecture

The living design doc. Any decision that changes the process layout, a
pipeline, the wire contract or the migration path updates this file in the
same commit.

## Context

`reachy_mini_gst` proved the idea: recorded moves, gotos, IK/FK, face tracking
and the motor bus all run as unitary GStreamer elements, at a steady 50 Hz, on
the Wireless robot. This repo is the whole daemon on that model. Pierre's
`daemon-rs` (4.3k lines, April 2026, one squashed commit) is a tokio +
motor-thread prototype with a protocol-compatible `/ws/sdk`, `webrtcsink`
media and an HF central relay, but no apps, sounds, sim or Lite. We keep the
pipeline model at the core and reuse his protocol port and fixtures.

**Hard requirement:** drop-in compatibility with today's clients. Python SDK
(`ws://host:8000/ws/sdk`, local IPC camera socket or WebRTC on :8443 with
`meta name=reachymini`), JS SDK (WebRTC `data` + `pose` channels through the
HF central relay, JSON-RPC multiplexed, `message_chunk` framing), and the apps
that build on them (conversation app, desktop and mobile apps' REST calls).
Nothing in the SDKs changes.

**Scope decisions:** Wireless robot first (Lite/desktop OS later); apps
manager, HF OAuth, wifi/update/cache stay Python for now as a sidecar; MuJoCo
and Placo (gravity compensation, collision) are out of scope,
`set_gravity_compensation` answers the error the analytical engine already
gives.

Sizing of the Python daemon: ~30k lines daemon-side. Media 7.1k, `Backend`
3.2k, routers 4.6k, apps + HF auth 1.9k, wireless-only 2k, BLE 1.6k (separate
process, untouched).

## Process layout

One binary `reachy-mini-daemon`, **one event loop: GLib's**. No tokio, no
axum.

- **GStreamer pipelines** on their own threads: MOTOR (long-lived), TRACKING
  (on demand), MEDIA (camera/audio/WebRTC), per-sound `playbin`s, per-peer
  playback. All pipelines share the `SystemClock` and one base time so running
  times agree.
- **GLib `MainLoop` on the main thread** runs everything that waits on a
  socket or a timer: the HTTP/WebSocket server (**libsoup 3 `SoupServer`** on
  :8000), the central relay (`SoupSession` SSE + POST,
  `websocket_connect_async` to the local signalling), TURN refresh, the sidecar
  proxy (`SoupSession` client, WS bridged), journalctl readers
  (`gio::Subprocess`), the 1 Hz status and 33 ms pose timers
  (`glib::timeout_add_local`), the idle reset, mDNS (avahi over
  `gio::DBusProxy`), the credential-store watch (`gio::FileMonitor`), bus
  watches of every pipeline. Rust `async` on `glib::MainContext::spawn_local`.
  This mirrors the Python daemon (one asyncio loop, one GLib loop) with the
  two merged.
- Pipeline → main loop only through bus messages and `appsink` callbacks that
  do non-blocking stores + `glib::idle_add`/`MainContext::invoke`; main loop →
  pipeline through property sets, `appsrc` pushes, pad links, and sub-bin
  state changes (`set_state` on a sub-bin is fast; the media pipeline's `Null`
  on release runs on a `std::thread` with a completion idle). The motor
  pipeline changes state only at startup and on error.
- Load is a few clients and small JSON at 50 Hz; CPU work lives on pipeline
  threads. If the HTTP side ever needs more, `SoupServer` can run on its own
  `MainContext` thread without changing the design.
- **Python sidecar** on `127.0.0.1:8001`, spawned (and respawned) by the
  Rust daemon from `REACHY_SIDECAR`, its command line (`src/api/sidecar.rs`):
  `python -m reachy_mini.daemon.app.sidecar`, a FastAPI app of its own in
  the reachy_mini repo (branch `rust_daemon_sidecar`), reusing the routers,
  `AppManager` and `JsonRpcRelay` as they are. Rust proxies `/api/apps`,
  `/api/hf-auth`, `/api/telemetry`, `/update`, `/wifi`, `/cache` (redirects
  passed through for OAuth) and bridges the `apps.*` JSON-RPC frames it
  doesn't answer itself over one WebSocket, `/internal/rpc`: `{client,
  frame}` in, the reply back to its client, `client: null` a notification to
  every client. No sidecar: such a call is answered `unavailable` at once.
  The runtime path is the daemon's alone (2026-11-27, `src/api/apps.rs`,
  `app_rpc.rs`), so a conversation never crosses the sidecar: it runs the
  app (`apps_venv/bin/python -u -m <module>`, the module from the
  distributions' `entry_points.txt`, `PR_SET_PDEATHSIG` and its own process
  group; stop = SIGINT, the group killed after 20 s, then back to the init
  pose unless asleep), answers `apps.start/stop/restart/status` and the
  REST start/stop/restart/status routes (soup prefers them to the proxied
  prefix), and relays every other JSON-RPC frame to the app's own `/rpc`
  (its `custom_app_url`, read from its `main.py`) under relay ids, the
  app's notifications to every client. The sidecar installs, lists and
  updates apps; its `DaemonApps` asks the daemon's routes for the running
  app and to stop it before changing its files.
  Not proxied: `/update/ws/logs` (the Rust update channel replaces it) and
  the dead prefixes (`/api/kinematics`, `/api/audio/config`,
  `/apps/ws/apps-manager`). Rust in front because the hot paths
  (`/ws/sdk`, data channel, IPC socket, signalling, mDNS) must not cross
  uvicorn, and the relay must own the app lock.

## Dependencies: one family

- **gtk-rs release train, all glib 0.22:** `gstreamer`, `-base`, `-app`,
  `-video`, `-audio`, `-webrtc`, `-analytics` 0.25, `glib`, `gio`, **`soup3`
  0.9** (HTTP/WS server and client, SSE, TLS through glib-networking).
- **Serialization:** `serde`, `serde_json`; `utoipa` 5 (core only, no web
  framework: derives the OpenAPI spec from the same types).
- **Robot:** `reachy_mini_rust_kinematics`, `reachy-mini-motor-controller`
  (bring `nalgebra`, `rustypot`, `serialport`), `libc` for the I2C ioctl on
  `/dev/i2c-4` (transitive already). `reachy_mini_gst` as an rlib
  (`plugin_register_static`).
- **Replaced by glib/gio, no crate:** uuid → `glib::uuid_string_random`;
  chrono → `glib::DateTime`; clap → `glib::OptionContext`; tracing →
  `gst::DebugCategory` (stderr → journald); mdns-sd → avahi D-Bus; notify →
  `gio::FileMonitor`; tokio::process → `gio::Subprocess`;
  arc-swap/thiserror/anyhow → std.
- **Verified on the robot (2026-10-13):** `libsoup-3.0-0` 3.6.5,
  `glib-networking` 2.80 with `libgiognutls`, `avahi-daemon` on the system
  bus, `libnice10`. Docker images need `libsoup-3.0-dev` (native + arm64).
- **Cost of this choice:** Pierre's tokio/axum code is reference only; the
  `soup3` bindings are less travelled than axum.
- **Spike result (2026-10-13, `src/main.rs` at commit "soup3 spike"):** a
  `SoupServer` with `/ws/sdk` broadcasting JSON every 20 ms to three
  WebSocket clients, plus an HTTPS streaming GET to the HF central (TLS via
  glib-networking, 401 without a token), all on one main loop in the native
  image. Clients received 97 to 99 of 100 messages in 2 s (the rest is connect
  time). Worst tick gap 25.6 ms without the HTTPS request; one 56 to 61 ms
  hitch at t≈0.1 s with it, the first TLS/proxy-resolver setup. Go. Two
  findings: glib 0.22 ships no unix signal or fd source (signals go through a
  libc handler and an atomic polled by a timer); the gio GNOME proxy module
  spams `dconf-CRITICAL` when `HOME` is unset (containers), harmless on the
  robot.

## Control core

```
MOTOR (long-lived)
  reachyminisrc ─ tee ─┬─ appsink joints        → state + broadcast (joint_positions 50 Hz)
                       └─ reachyfk ─ tee ─┬─ appsink pose      → state + broadcast (head_pose 50 Hz)
                                          ├─ reachymix.pose
                                          └─ appsink pose-bridge → TRACKING (appsrc) while tracking
  reachymix ─ reachyik ─ reachyminisink sync=false
     ▲ move pad (static, linked while a move runs):
       [sub-bin: reachygoto | filesrc ! reachymoveparse ! reachyinterp, then clocksync sync-to-first=true]
  BMI088 IMU: 20 ms glib timer on /dev/i2c-4, Madgwick, feeds state only (wireless)

TRACKING (a branch of MEDIA, built with it, valve opened by set_head_tracking)
  libcamerasrc src_0 (ISP, 320x180 YUY2) ! queue ! valve ! videorate 10 fps ! v4l2convert ! RGB
    ! onnxinference ! yunettensordec ! reachyfacetrack ! intersink → MOTOR: intersrc ! mix.aim
  appsrc ◀── pose-bridge → reachyfacetrack.pose
```

- **`reachymix`** (new element, `reachyfacetrack`'s clock-tick pattern) is the
  port of `Backend._update` + `update_target_head_joints_from_ik`
  (`abstract.py:545-595`). Latest-value inputs are properties: the SDK
  target as `head`, `body-yaw`, `antennas` (like `set_target`'s arguments;
  dropped while a move runs), `pin`, `tracking-aim` + `tracking-weight`
  (blend with `linear_pose_interpolation`), `speech-offsets` (6,
  `compose_world_offset`). The timed input is one static `move` sink pad
  (Python runs one move at a time): linked and not EOS = "move running"; on
  EOS the last move value becomes the held target and a
  `reachymix-move-ended` element message is posted; the next move relinks
  it. The `pose` sink pad is what a partial first target merges into.
  Nothing is emitted while there is no target: IK(FK(present)) is not the
  present joints, so sending the measured pose would move the head on
  torque-on, where Python keeps the joint-space pin. For the same reason
  `pin`, set when torque comes back on, *forgets* the target: the mixer goes
  silent and the sink's freshly pinned goals hold. The tick itself
  (`src/ticker.rs`) is shared with `reachyfacetrack`. One 19-value target
  per tick out. Rejected: pipeline per task (loses state
  publishing between tasks), `input-selector` (switches, doesn't blend),
  `GstAggregator` (timed queues, wrong model for latest-value sampling),
  request pads (nothing needs two moves).
- **Moves** are sub-bins added/removed while PLAYING: goto from the measured
  pose (state), recorded/uploaded moves via `filesrc` (uploads assembled to a
  temp file), sequences via `concat` (wake_up = lift+hold, then sound + nod;
  goto_sleep = quiesce tracking/offsets, init, sound, sleep, torque off).
  Sidecar sound and `audio_lead` follow `play_move`'s recipe
  (`abstract.py:874-902`) through the media service's `play_sound`.
  Serialization keeps Python's observable semantics: targets ignored while a
  move runs, a second move is a logged no-op with the usual ack.
- **`reachyminisink`** gains `mode` (enabled/disabled; enabled = pin + torque
  on like `enable_motors`), a `set-torque-ids` action signal, non-fatal write
  errors with a 1 s dead-man, and `reachyminisink-mode`/`-torque` answer
  messages; the
  soft-release ramp and `release-duration` go away (torque-off happens at the
  sleep pose, as the daemon does). Mode and torque ops run on the bus from the
  caller's thread, serialized by the bus mutex (about 2 ms): queuing them for
  `render()` would leave a mode set before the first target unapplied, since
  the mixer is silent until then. For the same reason the sink is
  `async=false`: it must not wait for a preroll buffer, or the pipeline never
  reaches PLAYING and the live source never reads. **`reachyminisrc`** gains the 1 s "no response from the
  motors" error, the hardware-error/voltage register check spread one motor
  per tick, and a 1 s stats message (`control_loop_stats`). **IMU**: a sensor
  others can tap, so elements (changed 2026-10-24 from a main-loop timer):
  `reachyimusrc ! reachymadgwick`, its own pipeline on the shared clock.
  **`reachyfacetrack`**: emit only once it has a target, seed its aim from the
  measured pose, post a face message for `get_tracked_face` (the
  commanded-aim fallback is gone: the `pose` pad is always fed). Pose
  constants (`SLEEP_HEAD_POSE`, antennas) live in `pose.rs`, one copy.
- State: two `appsink`s serialize `joint_positions`/`head_pose` once per tick
  into a broadcast; one `State` snapshot backs `get_state`, `/api/state/*`,
  and the 33 ms `PoseFrame` push. Recording is API-layer only.

## Transport

- One `dispatch(cmd, peer, reply_sink)` shared by `/ws/sdk` (replies
  discarded, as Python) and the data channel (replies chunked, byte-compatible
  shapes: the TS SDK matches by `command`, `completed`/`error`, `upload_id`).
  Every data-channel message cancels the idle reset. JSON-RPC frames go to the
  sidecar bridge.
- `/ws/sdk`: `SoupServer::add_websocket_handler`; per client a `VecDeque(100)`
  dropping the oldest, drained by `SoupWebsocketConnection::send_text` from the
  main loop = Python's `Queue(100)`. Broadcast JSON serialized once per tick.
  `daemon_status` runs from process start (SDK expects it within 5 s).
- Middleware ported from `main.py`/`middleware.py` as one request filter on
  `SoupServer`: CORS regex (localhost, `tauri://`, `capacitor://`),
  LocalNetworkGuard (Host/Origin), 25 MiB limit on sounds upload. The filter
  is the `request-read` signal (`src/api/guard.rs`): an early handler on "/" never
  fires, since early and normal handlers share one path map and each route's
  own entry shadows it. mDNS: `org.freedesktop.Avahi.EntryGroup` over the
  system bus (`src/mdns.rs`), same TXT record; a name collision, local or
  probed on the network, takes avahi's alternative (`reachy_mini #2`), as
  python-zeroconf's `allow_name_change` did.
- Media: plain graph assembly porting `media_server.py`: `libcamerasrc ! tee` →
  `unixfdsink` IPC (kept, apps and the tracker use it) + `webrtcsink
  meta=name=reachymini video-caps=video/x-h264` on the external signalling
  server (Remote, below);
  `alsasrc` ReSpeaker with Opus FEC via `encoder-setup`; per consumer: TURN
  URIs, ordered `data` channel (typed `gst_webrtc::WebRTCDataChannel`, no
  `unsafe`), lazy unordered `pose` channel on first `subscribe_pose` (old
  clients keep the last channel handed to them), 300 ms incoming-audio playback
  into `alsasink` + wobbler appsink, 12 s negotiation watchdog; `play_sound` =
  one `playbin` per sound with the speaker EQ bin; acquire/release rebuild the
  sender pipeline.
- Remote (decided 2026-10-27, replaces porting the relay): the signalling
  server becomes its own process, `reachy-mini-signalling`, in its own repo
  (pollen-robotics/reachy_mini_signalling, workspace `reachy_mini_signalling/`),
  on gst-plugins-rs' stock `gst-plugin-webrtc-signalling` server and handler
  (tokio stays in that process). It serves LAN peers on `:8443` as today and
  brings central in as a second way in: each central session is a virtual
  consumer peer injected into the handler's peer stream (SSE in, POST out),
  and a virtual listener tracks the daemon's producer; the one map left links
  central's session ids to the handler's. No relay, no loopback client. The transport is
  `central_signaling_relay.py`'s: Bearer HF token, heartbeat negotiation,
  health poll, backoff, the 401 path, eviction, `endSession` reasons. The
  daemon keeps one `webrtcsink` with the stock signaller,
  `uri=ws://127.0.0.1:8443`; the stock signaller doesn't reconnect, so when
  the server goes away the daemon runs camera socket only, polls the port
  every 2 s and rebuilds WebRTC once it answers (`src/media/mod.rs`,
  `signalling_lost`). Session gate (decided 2026-10-28): central already
  gates concurrency (another consumer gets `robot_busy`, the same consumer
  re-dialing gets its old session replaced), so the robot's gate is the
  relay's safety net for sessions central forgot. The server applies it, the
  daemon only reports facts: `GET /internal/sessions` (loopback callers
  only) answers `{peer: {live, age_s}}` per webrtcsink consumer, `live` =
  RTCP or a data-channel message from the client within 12 s and no RTCP
  BYE (`src/media/channel.rs`). The server refuses a second remote session
  (`robot_busy_local`) unless every running one is a ghost (settled 10 s,
  not live), which it ends (`superseded`); it keeps a session central drops
  without a reason while its link is live. No answer from the daemon: no
  ghosts. The robot going away (reachy_mini 43d32e867f): a quitting daemon
  answers 503 and, if a central session runs, keeps its media up 2.5 s; the
  server's next check (each second) sends central `robot_stopping` for each
  session while its link still runs, ignores central's echo of it, refuses
  new sessions with the same reason, and lets the media stop close them.
  Ending them first would drop the link before the client hears why, and it
  re-dials (robot-tested 2026-11-28). A daemon killed outright is seen when
  the session ends: late, but with the reason. Media lent to an app is not
  a 503 (Python says `robot_stopping` then): a `no_media` app releases it
  right after evicting the session, which must end with `local_app_started`.
  The phone app still re-dials after `robot_stopping`, with the Python
  daemon too: its side, not ours. Why
  (vs a composite signaller in the daemon): no static webrtc plugin nor tokio
  in the daemon, the robot stays on central across daemon restarts, and
  other producers (an app's own stream) can register, as on Reachy 2
  (`docker_webrtc`). For now it's started by hand; its systemd unit and the
  OS image come later, separately. App lock (`src/api/app_lock.rs`,
  2026-10-28): RobotAppLock's state lives in the daemon, the local app's
  name plus, per central peer, whether it holds the slot (admitted while no
  app ran). Starting an app takes the slot in one of Python's three acquire
  modes (try, evict, keep: `start-app/no-evict`, `start-app`, JSON-RPC);
  its exit gives it back. Evicting marks the holders `evicted` in
  `/internal/sessions`; the server, polling it each second while central
  sessions run, ends them with `local_app_started` (Python awaited the
  teardown before spawning the app; here it lands within a second). A
  running app counts as a client, so the idle reset follows its exit.
  `/internal/*` answers loopback callers only (the guard). HF token
  (2026-10-28): both processes read only the credential store hf_auth
  writes (no store is signed out, an expired token is none), as
  `get_hf_token`. The daemon watches it (`gio::FileMonitor` on its
  directory, Python replaces the file) and fetches TURN credentials again at
  once; the signalling server rereads it each second and reconnects to
  central when it changes, so a sign-out takes the robot off central. Still
  Python's, in the sidecar: OAuth and refreshing a device-code login. TURN: `REACHY_TURN_URL` with the fastrtc default
  (its `turn.fastrtc.org` DNS is dead; the Pollen Space in
  `spaces/reachy-mini-turn` is the replacement).

## Contract generation: Rust becomes the source of truth

The daemon is standalone: once the Python daemon is gone, nothing else
describes the API, so the spec comes from the Rust types. `utoipa` derives
`ToSchema` on the wire types and `#[utoipa::path]` documents each REST
handler; the daemon serves the OpenAPI 3.1 spec at `/openapi.json` and
FastAPI's Swagger UI page at `/docs` (`src/api/rest.rs`). `tests/compat/rest.py`
checks every Rust operation is one Python's spec has, the port's progress
meter while both exist. The `/ws/sdk` messages in `src/api/protocol.rs` get the
same derive, and their schemas go out as OpenAPI components (JSON Schema
2020-12 in 3.1). The SDK repos generate from it with their own tools: `json-schema-to-typescript` → `ts/lib/types.ts`,
`datamodel-code-generator` → `io/protocol.py` (byte-identical JSON, so the
SDKs stay compatible; done when they next change). The schema also produces
the protocol fixtures and replaces `test_js_protocol_sync.py`. Not in scope:
binding the SDK libraries themselves from Rust (pyo3 wheel, wasm): they are
thin clients over the wire, the Python one is extended by third parties, the
JS one is browser glue. A shared client core (protocol, chunking, reply
matching, pose math) is a decision after the daemon.

## Not ported

Audit of 2026-10-13, caller census across every client repo (Python SDK, TS
SDK, desktop, mobile, conversation app, BLE service, tray, flasher, spaces).

- **Dead wire surface, 37 of 109 routes with zero callers:** `/kinematics/*`
  (and the 47 MB `descriptions/`), `/media/{status,wobbling/*,tracking/*}`,
  `/move/{goto,stop,ws/raw/write}`, `/state/present_*`,
  `/apps/{ws/apps-manager,restart-current-app,install-private-space,*/no-evict}`,
  `/audio/config/*`, `/camera/specs`,
  `/daemon/{restart,hardware-id,robot-app-lock-status}`,
  `/hf-auth/{save-token,oauth/configured}`,
  `/update/{install-source,validate-ref}`, `/volume/test-sound`,
  `/wifi/setup_hotspot`, `/health-check`, the HTML pages. Dead commands:
  `restart_daemon`, `get_motor_mode`, `PlayMoveTaskRequest`. Status fields
  nobody reads (`simulation_enabled`, `mockup_sim_enabled`,
  `desktop_app_daemon`, `media_released`, `RobotBackendStatus.*` except
  `error`, `TaskProgress.timestamp`) stay in the JSON as constants, not as
  features. 11 commands only reachable from SDK methods no repo calls
  (`upload_*`, `play_uploaded_*`, `cancel_*`, `stop_move`,
  `get_tracked_face`, `get_hardware_id`, `get_imu`, `read_audio_parameter`)
  ship last.
- **Never runs on Wireless:** MuJoCo/mockup backends and
  `--sim/--scene/--headless`, Placo (`--check-collision`, gravity
  compensation, passive joints), NN kinematics, Windows/macOS media and volume
  branches, old-OS encoder branch, `--desktop-app-daemon`/`--timeout-health-check`.
- **Replaced by the platform:** boot-time unit self-healing → units shipped in
  the package; pip self-update → binary swap; python-zeroconf → avahi;
  `rotation.py` → nalgebra; 7 event loops → one GLib loop; `log-throttling`,
  `rich`, `questionary` → logger.
- **Collapsed:** `Publisher` + `AbstractServer/Client` → one broadcast; two
  upload state machines → one per-peer slot; `bg_job_register` → a task +
  bounded map; `startup_app_config` → one serde struct; `SLEEP_HEAD_POSE` ×3
  and `is_at_sleep_pose` ×2 → one constants module.
- About 7,000 lines, 55 MB of assets and 16 Python deps the port never
  touches.

## Crate layout

```
reachy_mini_daemon/            # this repo, one crate
  src/main.rs                  # GLib main loop; SIGINT/SIGTERM via a libc handler setting an atomic that a
                               #   glib timer polls (glib 0.22 ships no unix signal or fd source); CLI flags
  src/{config,mdns,graph}.rs   # the Python daemon's files, the avahi record, the whole-daemon diagram
  src/control/                 # motor + IMU pipelines and what they play: motors, moves, record, imu, hub
  src/media/                   # camera/mic/WebRTC pipeline (mod.rs), data channels, TURN, tracking, speaker
  src/api/                     # SoupServer side: protocol, sdk (/ws/sdk + dispatch), rest, guard, sounds,
                               #   volume, logs, uploads, app_lock, apps (the running app), app_rpc
                               #   (relay to its /rpc), sidecar (spawn, proxy, apps.* bridge)
  docker/                      # reachy_mini_gst's images + libsoup-3.0-dev (native and arm64)
../reachy_mini_gst/            # plugin, path dependency, linked as rlib; gets reachymix + element changes
```

## Phases

Each phase ends with something runnable on the robot and a compat check.
Scripts/tests follow the `reachy_mini_gst` pattern: Python reference script
per element, `gst_check::Harness` tests, pty mock bus for integration.

### Phase 0: the Python SDK drives the robot over `/ws/sdk`
Status 2026-10-14: a thin slice runs end to end. `tests/compat/slice.py`, the
shipped SDK unmodified, connects, enables the motors, glides the head with a
50 Hz `set_target` stream, reads the measured pose back and releases, against
`--mock-bus` on the laptop. Slice = motor pipeline + `/ws/sdk` with
`set_target`, `set_full_target`, `set_body_yaw`, `set_antennas`,
`set_torque`, and `joint_positions`/`head_pose`/`daemon_status` out
(`no_media: true`). Rule learned: every sink on a live pipeline is
`async=false`, appsink taps included, or a tee feeding two of them from one
thread deadlocks on the first preroll.

Robot run 2026-10-19 (Wireless, CM4): the same script moves the real head
through the Rust daemon. A/B against the Python daemon on the same robot,
same script: yaw 25.2 / 6.8 deg (Rust) vs 24.9 / 7.0 deg (Python), body
joint -0.133 vs -0.135 rad. The few degrees off absolute are the robot (rest
body yaw kept by set_target, calibration residual), so the check is the
commanded 20 deg swing.

Timing on the robot (2026-10-19, gst-plugins-rs tracers, the slice script
streaming set_target at 50 Hz, Python daemon stopped): mixer tick interval
20.00 ms (p1 19.97, p99 20.03, max 20.06), lateness when pushed p99 0.16 ms
(target was < 2 ms); position reads 50.00 Hz, p99 lateness 1.8 ms (under the
2 ms the source declares); a tick costs 1.9 ms median, 2.8 ms p99 (IK about
0.1 ms, the rest the bus write) out of 20. Sharing the bus between source
and sink costs nothing visible.

0. Spike (1 day): `soup3` WS server broadcasting 50 Hz JSON to 3 clients + an
   HTTPS SSE client against central, in the native Docker image. Go/no-go for
   the single-loop design.
1. `reachy_mini_gst`: `reachymix` (target/pin/pose/tick, `move` pad unlinked)
   with `tests/mix.rs` + `scripts/mix_ref.py` (a minimal `Backend` subclass
   prints `_last_target_head_pose`); `compose_world_offset` + pose constants
   in `pose.rs`; `reachyminisink` `mode`/`set-torque-ids`/non-fatal writes,
   release ramp removed; `reachyminisrc` dead-man + stats message; drop
   `robot/look_once.*`, `play.sh` and the `face.sh` knobs (superseded by the
   example + `face_perf.sh`). Extend `tests/motorbus.rs` with a Dynamixel 2.0
   responder on the pty master (ping/read/write/sync_read/sync_write, CRC16,
   position echoes goal, injectable error/silence): this doubles as the
   no-hardware "mockup sim".
2. `src/api/protocol.rs`: the `/ws/sdk` contract only. The Python SDK sends 15
   command types plus the goto task there; the other ~40 live commands are the
   JS SDK's data-channel ones and come with phase 2. Fixtures are not written
   by hand: `tests/compat/capture_sdk_commands.py` calls the real `ReachyMini`
   methods with a recording socket and stores what goes on the wire; a unit
   test parses every line. The other direction is checked live:
   `slice.py` validates every server message with pydantic, since the SDK
   silently drops invalid ones. Done 2026-10-19.
3. `daemon`: GLib main loop + motor pipeline builder + control handle;
   `SoupServer` with `/ws/sdk` and broadcasts; `dispatch` for set_*target,
   get_state, motor modes, speech offsets, recording,
   version/hardware-id/robot-name; `/api/daemon/status`, `/api/state/*`,
   `/api/motors/*`; guard + CORS filter; avahi mDNS; `--mock-bus <pty>` flag.
   Done 2026-10-19 except get_state and version/hardware-id (JS SDK
   data-channel commands, phase 2) and live renames (the sidecar's route,
   phase 4). `tests/compat/rest.py` validates the routes against the Python
   models and runs the guard matrix; the SDK's `find_robots` sees the record.
4. Compat: `tests/compat/` pytest using the shipped SDK against the mock-bus
   daemon (connect, status within 5 s, `set_target`, recording, status schema,
   guard matrix). On robot: 100 Hz `set_target` from a laptop, tracers show
   tick lateness p99 < 2 ms.

### Phase 1: moves
`move` pad link/unlink + ended message; sub-bins with `clocksync
sync-to-first=true` (fallback `identity sync=true` + pad offset);
goto/task/wake_up/goto_sleep/recorded (HF cache)/uploaded/stop/cancel;
`playbin` stopgap for sounds; `/api/move/*` incl. `ws/updates` and
`ws/set_target`. Compat: SDK `goto_target` task round-trip, emotions with
sound, wake_up/goto_sleep by eye.

Status 2026-10-19: goto tasks run. A move is a bin `source ! clocksync
sync-to-first=true` (no fallback needed on 1.26.2) added while PLAYING and
linked to `reachymix.move`; the mixer's `reachymix-move-ended` (posted once
per move, EOS or unlink) removes the bin and answers the task on the bus
watch. Python's rules kept: a move while one runs is a no-op that still
finishes the task, a duration <= 0 plays nothing. `slice.py`: goto_target
returns after 1.00 s for a 1 s move, a second one right after lasts its
0.5 s.

Recorded moves: `giostreamsrc ! reachymoveparse ! reachyinterp` in the same
move bin (the JSON is read into memory anyway, for its first frame), from
the HF cache's snapshot layout (`refs/main` → `snapshots/<rev>`, `*.json`
and `data/*.json`); `recorded-move-datasets/list` and
`play/recorded-move-dataset`. Dataset names must be hub ids (they become a
path). Every recorded move starting more than 20 magic-mm from the head
glides to its first frame first (a `reachygoto` leg ahead of it in the
`concat`, 20 ms per magic-mm): the libraries start 15 to 45 away from
neutral, and Python played them with that jump.

wake_up and goto_sleep are recorded moves like the others, no motion code of
their own: `moves/wake_up.json` and `moves/goto_sleep.json`
(`scripts/gen_rest_moves.py`, Python's gotos and pauses sampled at 20 ms),
shipped in the binary until they join the emotions library. Their routes
only add route actions: goto_sleep zeroes the speech offsets before and
turns the torque off after. Python's stand-down is gone: wake_up from
standing glides down to its start and stands up again (3.5 s).
`/api/move/{running,play/wake_up,play/goto_sleep,set_target}` and the
`ws/updates`, `ws/set_target` sockets: `tests/compat/moves.py`.

Departures from Python, same API (2026-10-20):
- A move asked for while one runs fails ("a move is already running") in
  task_progress' `error` and ws/updates' `move_failed`; Python reported it
  finished.
- Targets dropped during a move: reachymix posts one bus warning per move
  (REST set_target still answers `ignored`).
- goto_sleep has no fixed 2 s pause: the torque goes off once the measured
  head has settled (three 50 ms reads within 0.5 magic-mm), at most 2 s
  after the move.
- start/stop_recording record what the mixer commanded, one record per tick
  (`tee ! valve ! appsink` in `record.rs`), in the SDK's record format; the
  SDK's append_record copies are ignored.
- The REST state reads the taps' `last-sample`; no copy of the measurement.

One timeline (2026-10-21): every pipeline runs on GStreamer's system
clock (monotonic), set explicitly with `use_clock`, never left to clock
selection (an element providing a clock, an audio sink say, would switch
a pipeline to its own). Base times differ per pipeline; anything that
must line up across pipelines (a move and its sound today; camera, mic,
IMU and motor data later) is placed or stamped in absolute clock time,
running time + the pipeline's base time, so it can be collected and
compared on that one timeline.

Sounds (2026-10-21): one short pipeline per sound (`src/media/speaker.rs`),
`giostreamsrc ! decodebin ! audioconvert ! F32 ! equalizer-10bands !
audiodynamic ! audioconvert ! audioresample ! alsasink
device=reachymini_audio_sink`, into the robot's dmix device (`~/.asoundrc`),
which mixes concurrent sounds with each other and with other processes, as
the Python daemon's playbin per sound did. EQ and limiter are Python's
speaker correction, gains from `daemon_config.json`. Nothing runs between
sounds. A sound pipeline is not live and runs on the system clock with its
base time set to the clock time it must be heard at (start time disabled),
so its first sample renders then; the move's `clocksync` gets the same
time as `ts-offset`, 150 ms ahead (`START_MARGIN`), the sound after any
glide. A recorded move's sound is its sidecar file
(`recorded_move.SOUND_EXTENSIONS`, `.wav` first); wake_up/goto_sleep ship
`moves/*.ogg`, made from the SDK's assets by `scripts/gen_rest_moves.py`
(wake_up's delayed to the nod, as Backend.wake_up plays it). A sound
pipeline is dropped at its EOS or error; the daemon stops the ones still
playing before `gst::deinit`, which otherwise waits forever on them.
`speaker::tests` checks on the fakesink that a sound with a silent lead
and one starting at once land on their placed time (0.0 ms, laptop) and
that ended and undecodable sounds are dropped.

Previous design, kept to go back to (commit `b325526`): one always-on
SPEAKER pipeline, `audiomixer force-live ! F32 48 kHz ! EQ ! limiter !
alsasink`, each sound a bin on a mixer request pad placed by pad offset
(clock time minus base time minus the pipeline latency), removed at EOS or
error. It put every sound through one EQ and gives a single place to tap
all outgoing audio (a wobbler, a loopback test). Left because dmix already
mixes (we mixed twice) and it cost 4.5% of a core idle on the CM4
(`mixer:src` 3.8%, ALSA ring buffer 0.7%, measured 2026-10-21; the motor
loop is 3.5%), plus pad bookkeeping. On the CM4 its placement test passed
too (0.0 ms, 3/3).

On the robot (2026-10-21): `speaker::tests` with
`SPEAKER_DEVICE=reachymini_audio_sink` (cross-built test binary) plays
through the real speaker: a sound reaches PLAYING in 65-80 ms when the
device is cold, ~33 ms after, and lands within 0.1 ms of its placed time;
`START_MARGIN` went from 100 to 150 ms for headroom. Daemon idle CPU
dropped from 8.73% to 4.70% of a core (the motor read loop is 4.0% of
it). Compat scripts pass. Sync by ear: good enough (wake_up/goto_sleep and
emotions after a glide). A mic measurement
(`arecord` on dsnoop, cross-correlated) proved unreliable, random even
with the motors off.

Dataset download (`src/control/hub.rs`, 2026-10-22): a dataset not in the cache is
fetched before the move plays or lists, as RecordedMoves' fallback: the
hub's revision API, then each file missing from `snapshots/<sha>/` spliced
from a `soup::Session` stream to disk, `refs/main` written last. Files go
in place, not as blobs + symlinks: huggingface_hub reads that layout online
and offline without fetching again (checked with RecordedMoves). The two
default libraries are refreshed every 24 h, as `--dataset-update-interval`;
nothing is preloaded at boot (Python's default). preload_dataset is the
same fetch, cache-first. A private dataset uses the robot's HF token,
which redirects keep only on the same host (followed by hand, whatever
the libsoup version does). Eight files at a time on 8 connections (libsoup
allows 2 per host by default): the emotions library, 172 files, in 7 s
(Python's snapshot_download: 12.8 s; one at a time: 48 s). A second
request for a dataset being fetched waits for it; a new revision replaces
the old snapshot folder, a full copy since files aren't shared blobs.

### Phase 2: media + local WebRTC
Sender pipeline, IPC branch, webrtcsink + data channel dispatch, pose channel,
TURN, watchdog, incoming audio, play_sound/stop/clear, acquire/release, the
live `/api/media/*` routes (acquire, release, play_sound, stop_sound,
clear_incoming_audio, sounds). Compat: `test_webrtc_loopback.py` pointed at
:8443; Python SDK WebRTC backend from a laptop; on-robot app over IPC.


Status 2026-10-21: the camera for local apps (`src/camera.rs`), media_server's
IPC branch: `libcamerasrc ! YUY2 1280x720 30 fps bt709 ! queue ! videorate
drop-only max-rate=10 ! unixfdsink socket-path=/tmp/reachymini_camera_socket`
on the system clock, stale socket removed first. libcamera's dmabufs are fd
memory, so no `identity drop-allocation` + `videoconvert` trick is needed on
the robot; on `--mock-bus` a `videotestsrc` ball goes through a
`videoconvert`, which gets unixfdsink's shm allocator. While it streams,
`daemon_status` says `no_media: false`, `camera_specs_name: "wireless"`, and
the SDK on the robot (`localhost_only` + the socket) takes its LOCAL backend;
remote SDKs go to WebRTC, which isn't there yet. `tests/compat/camera.py`:
720x1280x3 frames at 10.3 fps through the shipped SDK. No `tee` yet: the
WebRTC branch adds it. `/api/media/release` stops the camera pipeline
(libcamera freed, socket removed) and `acquire` starts it again, as
Daemon.release_media/acquire_media: `daemon_status` then says
`media_released: true` with `no_media: false` (the daemon still has media,
lent out), as Python. The SDK releases when an app asks for no_media and
takes it back on exit. A failed acquire is a 500 (Python said ok).
On the robot (2026-10-21): libcamera configures the imx708 at
1280x720-YUYV/Rec709; `camera.py` run on the robot with its own SDK gets
720p frames at 10.7 fps, and a grabbed frame shows the room with the right
colours. With the camera streaming the daemon idles at 11.6% of a core:
libcamera's own threads (CameraManager 3.4%, IPAProxyRPi 2.2%) plus 0.3%
for the IPC branch, on top of the 4.3% motor loop. Compat scripts pass;
one `slice.py` run timed out waiting 1.5 s for a /ws/sdk message, not
reproduced. Two listeners for 2 min, camera on: on the robot (localhost)
the largest gap between joint_positions is 23 ms, over Wi-Fi 131 ms, both
receiving all 6000: the daemon broadcasts steadily, the jitter is Wi-Fi's.

Status 2026-10-22, data channels (`src/media/channel.rs`): each consumer gets an
ordered `data` channel at consumer-added, before the offer. Its commands go
through the same `sdk::handle` as `/ws/sdk`, with a reply callback (dropped
on `/ws/sdk`, as Python). Replies over 60 kB go out as `message_chunk`
frames. `subscribe_pose` opens an unordered, no-retransmit `pose` channel
(DCEP, no renegotiation) and a 33 ms timer pushes `{"state", "seq"}` to the
subscribers; the timer stops with the last one. Handled: targets, torque,
motor mode, offsets, recording, goto_target/wake_up/goto_sleep (replied with
`completed` once played), play_sound, play_recorded_move (acked on
dispatch), clear_incoming_audio, get_state/version/robot_name/imu (null),
set_head_tracking (`unavailable`), stop_move (the move bin to Null, then
unlinked: reachymix holds its last value and posts move-ended, so it ends
like any move; a stopped goto_sleep keeps the torque on), the settings
(robot name, re-published on mDNS at once; hardware id; first wake-up;
the telemetry choice, stored though this daemon sends no telemetry), all
in the Python daemon's files (`src/config.rs`), the volumes (below),
subscribe_logs/unsubscribe_logs (`src/api/logs.rs`: one `journalctl -u
reachy-mini-daemon -b -f -n 100 --output short-iso` per follower, a gio
subprocess read on the main loop, killed when the peer unsubscribes or
leaves; `/logs/ws/daemon` is the same follower), uploads (`src/api/uploads.rs`:
move and audio slots by upload_id, in-order chunks, json or gzip+base64
moves decoded with gio's ZlibDecompressor under a 64 MB cap, audio kept in
memory rather than a temp file since the speaker plays bytes;
play_uploaded_move is a recorded move with its sound, `audio_lead_ms`
delaying the motion rather than clipping the sound; started/finished/
cancelled/error broadcast to /ws/sdk and every data channel;
cancel_move/cancel_audio only touch the matching id and stop only that
sound; stop_move stops the move's own sound, not others. Finished uploads
wait at most 4 per kind and 5 min: they're RAM, and /ws/sdk is open to the
LAN).

Listened on the robot (2026-10-22): sounds from play_sound, a laptop's
audio over WebRTC on the speaker, and barge-in. The SDK sends through a
live audiomixer, so audio pushed faster than real time waits on the
client, not here: the daemon holds only its 300 ms jitter buffer.
clear_incoming_audio alone therefore cuts nothing audible (8 beeps of 8,
Python the same); the SDK's clear_player flushes its send queue then calls
it, and that cut 8 beeps to 3. The robot's mic can't check playback: the
XMOS echo cancelling removes the speaker from it.
Anything else, and a
malformed command,
gets `{"error", "command"}`: Python leaves `command` out of a parse error,
which leaves a JS SDK call waiting for its timeout. Not yet: audio config
(phase 5), start_update,
delete_hf_token and JSON-RPC (the sidecar). The typed
`gst_webrtc::WebRTCDataChannel` (feature v1_18) is what lets a channel
cross from webrtcsink's threads to the main loop. On the robot
`tests/compat/datachannel.py` (a webrtcsrc consumer) passes against both
daemons: 30.2 Hz of pose frames, goto_target completed after 0.52 s.

TURN (`src/media/turn.rs`), as webrtc_utils.TurnCredentials: Cloudflare
credentials from `REACHY_TURN_URL` (default the fastrtc/turn-service Space,
HTTPS only, `REACHY_TURN_TTL` 600 s), fetched with a `soup::Session` on the
main loop at half their TTL, 30 s after a failure. consumer-added adds the
last set with `add-turn-server`, so a slow proxy never delays an offer. The
token is hf_auth's credential store, read only: refreshing a device-code
login stays Python's (the sidecar's later). `turn_enabled: false` in
daemon_config.json turns it off. On the robot: 6 Cloudflare servers, and
the offer carries `typ relay` candidates.

Volume (`src/api/volume.rs`), moved up from phase 5 because the data channel
needs it: the card found in /proc/asound/cards, its playback/capture
controls from `amixer scontents`, read and set with `amixer` as
volume_control_linux's ALSA backend does (no GStreamer element drives a
hardware mixer), as `gio::Subprocess`es so the main loop never waits. At
start the index-1 controls go to 100%, as Python's init. Routes
`/api/volume/{current,set}` and `/api/volume/microphone/{current,set}`
(set plays no test sound, as Python since #1325), and the four data-channel commands; a
volume over 100 fails to parse, as Python's ge/le. Same values as the
Python daemon on the robot (speaker 62, mic 100).
### Phase 3: state extras + tracking
IMU elements (+ `scripts/imu_ref.py` vs `ahrs.Madgwick`), hardware-error check,
`PoseFrame` 30 Hz, `/api/state/imu`; tracking pipeline on `unixfdsrc` + pose
bridge + `tracking-aim/weight`, `set_head_tracking`/`get_tracked_face`;
`automatic-body-yaw` on `reachyik`.

WebRTC, first step (2026-10-22, `src/media/mod.rs`): the camera pipeline became
media_server's sender pipeline: the camera `tee`s to the IPC branch and to
`webrtcsink` (`video-caps=video/x-h264` on the robot: v4l2h264enc), the mic
(`alsasrc device=reachymini_audio_src`) feeds it too; `run-signalling-server`
on :8443, `meta name=reachymini`, Opus `inband-fec` + 20% loss per consumer
(`encoder-setup`). release/acquire stop and rebuild it all. On the robot (run
with the launcher's `GST_PLUGIN_PATH` for gst-plugins-rs) the shipped SDK,
remote on the laptop, takes its WEBRTC backend: 720p frames and the real mic
at 16 kHz (`tests/compat/webrtc.py`); the IPC branch behind the tee still
gives 10 fps. WebRTC is optional: if the full pipeline won't start (no
gst-plugins-rs on `GST_PLUGIN_PATH`, no mic) it is rebuilt as the camera
socket alone, logged; webrtcsink's own late errors (:8443 taken) leave the
camera branch running. Both checked: on the robot without
`GST_PLUGIN_PATH` the camera still serves, and on the mock with :8443 held.
Opus FEC checked in webrtcsink's session dump on the robot: `inband-fec=TRUE`,
`packet-loss-percentage=20`, next to the v4l2 H264 encoder. On the mock in
the build image webrtcsink fails ("Failed to
request pad from webrtcbin"): the image's stock GStreamer with the laptop's
gst-plugins-rs build, not a setup to test WebRTC on. Client audio to the speaker
(2026-10-22): on `consumer-added`, `webrtcbin latency=300` and every
transceiver `sendrecv` (the SDK then finds its Opus sink pad); an incoming
audio pad gets a probe copying RTP into its own pipeline, `appsrc !
rtpopusdepay ! opusdec use-inband-fec plc !` the speaker's output chain
(`speaker::Output`, same EQ, limiter and dmix device as sounds), on the
media pipeline's base time; dropped on `consumer-removed` and with the
media pipeline. `/api/media/clear_incoming_audio` flushes it
(`reset_time=false`). On the robot the SDK's send chain comes up and the
daemon plays each client's audio; by ear: pending. Not yet: the head
wobbler on that audio (done in phase 3), the data and pose channels, TURN,
the central relay.

Sound routes (2026-10-21, `src/api/sounds.rs`): `play_sound` resolves `file`
as routers/media.py does (an upload's name, a path on the robot, an asset
name) and plays it through the speaker 150 ms ahead, stopping what plays;
`stop_sound` stops every sound; `sounds`, `sounds/upload`,
`sounds/{filename}` handle `/tmp/reachy_mini_sounds` (extension
allow-list, plain names only, content probed by decoding to audio with
GStreamer before the file gets its name; the reply waits for the probe
without blocking the loop); `status`. The SDK's six sound assets ship in
the binary as Ogg (172 KB, `sounds/`), under the names apps use
(`wake_up.wav`). Departures: an unknown sound is a 404 (Python answered
ok); play_sound reads only regular files up to 25 MiB (not /dev/zero).
Every request body is capped at 25 MiB in the guard. `tests/compat/sounds.py`.

IMU (2026-10-24): two elements in reachy_mini_gst, as any sensor others
can tap. `reachyimusrc` reads the BMI088 on /dev/i2c-4 (set up as Pollen's
bmi088 library: ±3 g, ±500 °/s, 100 Hz) through i2c-dev at 50 Hz on the
pipeline clock, each register block once a tick (the library read accel and
gyro twice), the temperature with the datasheet's sign (the library reads
~279 °C below 23 °C); a failed read is skipped with one warning per streak.
`reachymadgwick` adds the orientation: ahrs' Madgwick (gain 0.033), equal
within 1e-12 on `scripts/imu_ref.py`'s samples, stepped by buffer timestamps
rather than a nominal 20 ms. The daemon (`src/control/imu.rs`) runs `reachyimusrc !
reachymadgwick ! appsink` as the `imu` pipeline on the system clock, the
reads off the main loop. Out: `imu_data` on /ws/sdk at 50 Hz (the SDK's
`mini.imu`), get_imu, `/api/state/imu`, `/api/state/full?with_imu=true` and
the state snapshot, null when the reading is over 0.5 s old or there is no
IMU (Lite, mock bus). On the robot `tests/compat/imu.py` (and get_imu plus
the snapshot's `imu` in `tests/compat/datachannel.py`) passes against both
daemons (50.3 Hz here, 49.7 for Python; pitch/roll terms equal, yaw drifts
in both: no magnetometer); idle CPU 18.5% of a core (16.0% without the
IMU, 17.4% with the first, main-loop version).

Head tracking (`src/media/tracking.rs`, 2026-10-24, reworked 2026-10-25): the
tracker reads the camera's second ISP output (libcamerasrc `src_0`, 320x180
YUY2: the ISP scales, no copy of the 720p frame), built with the media
pipeline behind a `valve`. Closed, the valve drops frames before any work:
the second stream and the closed branch cost no CPU on the robot (17.5% of a
core either way), only 24 MB of RSS for the loaded ONNX session. Opening it
flushes the branch, so reachyfacetrack starts over each session, and re-sends
the camera's sticky events (a flush clears the segment); videorate needs
`skip-to-first`, else after a flush it paces from 0 and passes every frame
until it catches up with the camera's clock (the second opening cost 103% of
a core). The branch: `queue ! valve ! videorate 10 fps ! v4l2convert (the
ISP) ! RGB 320x180 ! leaky queue ! onnxinference ! yunettensordec !
reachyfacetrack ! intersink`, the aim crossing into the motor pipeline by
an `intersrc` linked to reachymix's `aim` pad (see below), an `appsrc` feeding reachyfacetrack the measured pose from the
motor pipeline's pose tap (stamped on arrival: within a few ms of the read).
reachyfacetrack pushes nothing before a first face and posts what it sees per
frame: `face_target` in daemon_status (what the SDK's get_tracked_face
reads), get_tracked_face and the state snapshot. Weight 0 pauses (valve
closed), as Python's. The model is YuNet 2026may with a fixed 320x180 input
and constant padding (reachy_mini_gst's yunet_gst_model.py), embedded in the
binary and written to the runtime dir. Inference on the Wireless: Debian's
onnxinference crashes with its own ONNX Runtime, so the daemon runs with
reachy_mini_gst's ORT shim (`LD_LIBRARY_PATH`), an ONNX Runtime built with
XNNPACK (`ORT_SHIM_TARGET`, robot/ort-xnnpack), `ORT_SHIM_XNNPACK=1`
`ORT_SHIM_THREADS=1` and its own `GST_REGISTRY` (the default one has the
plugin blacklisted): identical detections to pip's CPU provider, and one
thread costs less CPU than two at 10 fps (measured in
robot/ort-xnnpack/README.md). Without onnxinference the branch isn't built
(the second stream goes to a fakesink) and set_head_tracking answers
`unavailable`. On the robot, tracking on costs 53 to 56% of a core for the
whole daemon, the same on every opening, back to 17.5% when closed;
`tests/compat/tracking.py` (the SDK's start/stop_head_tracking,
get_tracked_face) sees the face in 9 of 10 status samples, the head turning
19 deg toward it, and keeps detecting over repeated openings.
daemon_status also gained `hardware_id`. Shortcut: the env
is set by hand for now; the systemd unit carries it in phase 4, the OS image
(an ARMv8.0 ONNX Runtime with XNNPACK) replaces the shim later.

Automatic body yaw and head wobbling (2026-10-25): set_automatic_body_yaw
sets `reachyik`'s `automatic-body-yaw` (default on, as the SDK asks on
connect); off, the body stays at the target's yaw instead of taking what is
past 65 deg of head yaw, as AnalyticalKinematics without it. set_wobbling
is done in the pipelines, without Python's GLib timeouts: the speaker chain
every sound and every client's audio go through (`Output::chain`,
`src/media/speaker.rs`) tees its uncorrected signal to `audioconvert !
audioresample ! mono 16 kHz ! reachywobble ! appsink sync=true`.
`reachywobble` (reachy_mini_gst, SwayRollRT within 1e-6) stamps each 50 ms
hop with its first sample, and the appsink, in the speaker's pipeline and
latency, sets the offsets on reachymix's `speech-offsets` when the hop is
heard, while wobbling is on; EOS ends with a zero. Audio cut short never
gets there (stop_sound, a move's sound stopped, a client gone, barge-in's
flush, the media released): `speaker::rest()` zeroes the offsets once that
pipeline is stopped or flushed, as Python's wobbler reset does (without it
the command stayed 13 deg off on the robot). goto_sleep turns wobbling off
first, as _quiesce_aim_sources. The branch is always there: decoding a
sound at 16 kHz mono costs nothing next to playing it. On the robot
(`tests/compat/wobble.py`, `body_yaw.py`, both against the two daemons):
`count.wav` sways the head 15.2 deg and 6.5 mm (Python: 14.2 deg, 6.4 mm),
nothing with wobbling off; a steady tone stopped halfway leaves the
commanded head exactly where it was (start/stop_recording), though the
measured head can rest up to 6 deg off after a sway, on both daemons: the
platform's play, so the test compares commands; the head at 80 deg leaves the body at 0 without
automatic body yaw and at 14.8 deg with it (Python: -0.2 and 14.8).
Superseded the next day by the wobbler's own bridge (below): no more
appsink, `speaker::rest()` or last write wins.

Pipeline to pipeline (2026-10-26): the tracker's aim used to end in an
appsink setting reachymix's `tracking-aim`, a link the graph didn't show.
It now crosses with gst-plugins-rs' `intersink`/`intersrc` (crates.io
`gst-plugin-inter` 0.15.2, on our gstreamer-rs 0.25, linked in like
reachy_mini_gst: not in Debian's packages): one fixed `intersrc
producer-name=tracking-aim` in the motor pipeline, linked to reachymix's
`aim` pad, waits for whichever media pipeline runs, so release/acquire
relinks nothing. Chosen over `proxysink`/`proxysrc` (Debian) after a bench
on the robot: both pass buffers without a copy and leave a 50 Hz tick
unmoved while bridges come and go (max 40.6 vs 42.1 ms on a 40.4 ms mean),
but proxysink doesn't sync and `clocksync` ignores latency (it delivered
70 ms earlier than a synced sink, i.e. before a sound is heard), while
`intersink sync=true` behaves as today's appsink. Cost on the CM4, 1000
buffers/s: proxy +43 us, inter +65 us a buffer, nothing at our rates; the
daemon A/B (appsink vs intersrc, twice): idle 17.7-18.0 vs 17.8-18.8%,
tracking 56.7-59.0 vs 56.9-57.3% of a core, one more thread, +0.5 MB.
Tracking still sees the face 9/10 and turns the head 19.6 deg.

The wobbler crosses the same way, one bridge per source since inter takes
one producer per name: each sound and each client's audio ends in
`intersink sync=true producer-name=wobble-<n>` (handed over when heard),
and a `speaker::Sway` guard adds its own `intersrc` to the motor pipeline,
linked to a reachymix `offsets_%u` request pad. The mixer sums the pads'
latest offsets onto set_speech_offsets' while its `wobble` property is on
(set_wobbling; goto_sleep turns it off): two sounds, or a sound and a
client, now add up instead of overwriting each other. Dropping the guard
releases the pad and its offsets, so however a sound ends (EOS, stop, an
error) it leaves nothing behind; a client's goes when it leaves or the
media is released. Barge-in drops and relinks the client's guard after its
flush. A first try had reachywobble push a zero right after the flush:
barge-in flushes from the main loop, so the zero was pushed there and
blocked it in the intersink's preroll, the whole daemon hung (gdb on the
robot); data never goes out of the thread that flushes. On the robot:
`tests/compat/wobble.py` (a tone stopped halfway) and `wobble_client.py`
(stops sending, barge-in, disconnect) sway 13.3 to 13.5 deg and leave the
command exactly where it was; the speaker test fails without the guard's
teardown. Each sound now also dumps the diagram, with its bridge drawn. A
guard is dropped before its source's pipeline stops: inter forgets a
producer's name only when it leaves with no consumer, else one empty entry
per sound stays in its registry.

reachyfacetrack ticks on at 50 Hz while the valve is closed (it recenters
2 s after the face is lost), so the mixer keeps getting aims with tracking
off. Clearing the aim on close didn't hold: turned on again with nobody in
view, the head jumped 20 deg to the last session's aim
(`tests/compat/tracking_reopen.py`). set_head_tracking now clears it after
the flush that resets the tracker, then sets the weight; and close
flushes the branch too, so the tracker sends nothing while tracking is off
(aims crossed at 50 Hz for good after a first session: 20.8-21.5% of a
core idle then, 18.3% with the flush).

Tracking and wobbling at once, as the conversation app runs them
(`tests/compat/track_and_wobble.py`, a face in view, a client's tone over
WebRTC): the voice sways the tracked head (about 225 deg of commanded path
in 3 s, 43 to 72 measured) while the face stays seen (2 to 4 of 3 to 4
samples), and once the client stops the tone is heard 0.2 to 0.4 s longer
(laptop mic) and the head settles within about a second; 60% of a core
for the daemon meanwhile. Python: 52 deg measured with the voice, 12 after.
Two of the first runs kept moving for the whole 3 s after the voice (101
and 142 deg commanded). Later failures of that shape came with the face
in profile at the edge of the frame (seen 1/4): the tracker loses it,
recenters after 2 s and finds it again, a burst each time, not sway; the
test now calls such runs inconclusive. Its face checks also used to block
the pose sampling (get_tracked_face waits for the 1 Hz status): now aside.

Back to sleep, limp, when nobody drives the robot (2026-10-27,
`src/control/idle.rs`): after the conversation app the motors stayed
powered at the sleep pose. Its shutdown calls the SDK's goto_sleep(),
client-side gotos that never turn torque off; the Python daemon hides that
with its idle reset (reset_to_sleep once its app lock frees) and its stop
(reset_to_sleep too). The Rust daemon now does both: when the last
`/ws/sdk` client and data-channel peer are gone, after Python's 1.5 s
grace (a reconnect cancels it, a new client cuts a reset under way), and
at SIGINT/SIGTERM before quitting (at most 10 s). The reset is Python's:
nothing if already limp at the sleep pose (10 magic-mm), else the running
move stopped (up to 2 s for it to end) and wobbling, speech offsets and
tracking off (Python's stop_running_move + _quiesce_aim_sources, #1513 and
#1488), torque on (pinned) and the daemon's goto_sleep, which glides there
and ends limp. An app's stop does the same before its lift to init. On
a Wireless: `tests/compat/idle_reset.py` (the SDK's goto_sleep then
leaving ends limp; a reconnect within 0.5 s keeps the head up; a 15 s
goto left running is cut, asleep 4 s later on the mock bus) and an exit
with the head up ends limp at the sleep pose. Shortcut: the trigger is
"no client" until phase 4's app lock, which is Python's trigger.

Python vs Rust on a Wireless (2026-10-26, each daemon fresh, 30 s per
scenario; CPU in % of one core of 4, the daemon's process tree; memory
RSS / PSS; the conversation app 1.1.1 listening with the mic muted):

| scenario | Python daemon | Rust daemon |
|---|---|---|
| idle, motors off | 34.8%, 187 / 173 MB, 33 threads | 19.0%, 82 / 73 MB, 27 threads |
| awake, holding | 35.9%, 188 / 175 MB | 21.1%, 85 / 76 MB |
| head tracking on | 83.0%, 204 / 190 MB | 61.0%, 94 / 85 MB |
| WebRTC video viewer | 136.4%, 219 / 201 MB, 57 threads | 94.7%, 110 / 99 MB, 52 threads |
| conversation app listening | 48.8% (app 57.4%) | 29.1% (app 65.0%) |
| conversation app + tracking | 109.0% (app 63.9%) | 62.2% (app 59.8%) |
| all processes, app + tracking | 183.8% | 131.9% |
| startup to state running | 6.5 s (9.9 s first) | 0.5 s (0.7 s first) |
| install | 447 MB venv, 189 packages | 5.4 MB binary + 27 MB ONNX Runtime |

The app's own cost is the same on both (57 to 65%, 163 to 167 MB); the
Python daemon also pays for running it (its manager relays the app's
output), the Rust one starts it by hand until phase 4. Rust reports
`running` once its pipelines play; the camera may still be opening.
Scripts: /tmp/rmd_bench/{measure.sh,bench_all.py,startup.sh} on the laptop.

### Phase 4: remote + sidecar + systemd swap
Spike done (2026-10-27, on a Wireless): a remote client through central
(webrtcbin consumer speaking the JS SDK's central protocol) got 2,295 video
buffers while a LAN Python SDK session got 677 frames, at once. Server
killed mid-run: the camera socket kept streaming, WebRTC came back with the
server (1,861 buffers and 539 frames after). The robot's webrtcsink (1.29)
announces protocol v1.1, which the 0.15 server ignores with a warning; the
JS SDK through central passes the same steps on both daemons (connect,
version/name/IMU, get_state, pose channel, video, wake_up, goto_sleep),
except `rpcCall`, which waits for the sidecar. Session gate done
(2026-10-28): a killed client's link reads idle 13 s later, and central's
reasonless drop then ends it. App lock and sidecar done (2026-10-28), on
a Wireless with the JS SDK through central: `apps.status`,
`apps.list_installed`, `apps.start` of the conversation app by the client
(its session kept, video flowing), `apps.stop`; a REST `start-app` from
the LAN then evicted a fresh session, the SDK showing "a local Python app
started" 0.9 s later; the idle reset followed each app exit, and the
sidecar exits with the daemon. The conversation app's own JSON-RPC through
the sidecar: `conversation.status` answered, and 167 level, 25 activity, 3
turn, 1 transcript notifications reached the JS client in 10 s. Since
2026-11-27 the daemon runs the app and relays to its /rpc itself:
`tests/compat/apps.py` on a Wireless (a LAN data-channel client) got
`conversation.status` 9.5 s after `apps.start` and 172 notifications in
10 s, and started and stopped the app over JSON-RPC and REST; the app died
with a SIGKILLed daemon (the sidecar still outlives it). Token
watch done: a signed-out store took the robot off central (the server
left at once, central dropped it within its lease) and TURN noticed; the
store restored, both were back within a second. The native apps'
daemon routes (2026-10-28): `/api/daemon/start|stop` toggle the status's
`state` and rest the robot (stop: `goto_sleep` or limp; start: torque on
and `wake_up` if asked) but keep media and central, where Python's backend
stop dropped both and the robot off the phone's list when the desktop app
closed; `/api/daemon/robot-name` renames live (central had the new name at
the next heartbeat). For the conversation-app proof of concept the robot
is started by hand (signalling server, then the daemon with
`REACHY_SIDECAR`); the units come later. Then: `launcher.sh` and
unit swap with rollback
(`reachy-mini-daemon-py.service` kept disabled; BLE/GPIO units untouched).
Compat: TS harness through central (`subscribePose`, `wakeUp`, uploads,
`rpcCall('apps.status')`, `robot_busy`), conversation app end to end, desktop
app tour over the Firefox harness, A/B checklist vs the Python daemon.

### Phase 5: strangle the sidecar
DoA done, moved up (2026-10-28): its own pipeline (`src/media/doa.rs`),
`reachydoasrc ! tee`, at 10 Hz on the shared clock. reachydoasrc (gst)
reads `DOA_VALUE_RADIANS` with a usbfs control transfer (an `ioctl`, no
libusb or `rusb`); one branch ends in an appsink for `/api/state/doa`,
`with_doa` and the state's `doa`, the other in `intersink "doa"`, which the
tracking bin takes as `intersrc ! valve ! reachyfacetrack.sound`, the valve
open while tracking. There, speech leads the head: a level look toward the
voice (the angle is in the head's frame, as reachy_mini's `sound_doa.py`
reads it, placed with the measured head pose at the reading's time) while
no face has been seen for a second, a face always winning; the head
recenters 2 s after the last face or sound. Python has no such lead, and
polls only while asked; this reads all the time (ten small control reads
a second). Audio config still
to port; startup-app antenna watcher, Rust binary update channel, then apps/HF OAuth last
(`reachywobble` moved to phase 3).
Lite and desktop OS after that.

### Navigation on a base (Navette), started 2026-12-01
Decided: [Navette](https://github.com/pollen-robotics/Navette) (one camera:
floor mask, virtual laser scan, occupancy grid, frontier exploration or a
joystick, collision monitor) becomes a service of this daemon, offered when
the robot sits on a base (the Poussah hoverboard first). It replaces
Navette's Python runtime with GStreamer elements; its Rust core
(navette-core) stays the logic, a git dependency of reachy_mini_gst. Both
repos have a `navette` branch (this one only adds this section and the
lock); the design, the measurements and the next steps are in
reachy_mini_gst's `docs/NAVETTE.md`.

Done there: `navscan` (the floor model's logits from `onnxinference` to a
scan), `navigator` (one `Navigator::step` per scan, the map's owner),
`navcontrol` (START / STOP, stale-perception watchdog, speed cap, 20 Hz on
the pipeline clock), each tested against the core, the whole chain run on
the robot camera with nothing driving (`robot/navette.sh`).

What changes here, in order: (1) the tracking branch moves to a 320x192
second stream (the ISP gives it directly, same view as the main stream)
and YuNet to a 320x192 copy, so the floor model shares it: both at full
rate, plus the scan, took 99% of a core on a Wireless (one process); (2) a
navigation bin like the tracking one: `tee ! valve ! videorate 15/2 !
v4l2convert ! onnxinference (floor) ! navscan ! navigator ! navcontrol !
<base sink>`, built when a base is found, its 'up' and camera height from
`reachyimusrc` and the measured pose (`intersink "measured-pose"`); (3) an
API mirroring Navette's page: start / stop, behaviour, joystick
(`navigator`'s `set-request`), status, the `navcontrol-halt` reasons; (4)
the base's source and sink (odometry, commands, dead-man), from Navette's
`robots/reachy_poussah/` adapter. Nothing drives the base or the head
without a human's go (Navette's rule).

## Verification

- Harness tests with Python refs for every new/changed element; pty mock-bus
  integration test running the full motor pipeline (goals == IK(mix output),
  mode toggles register 64, warning on reg-70 error, error after 1 s silence).
- Protocol fixtures round-trip; a Rust test that every `_sendCommand({type})`
  in `ts/lib/reachy-mini.ts` has a variant.
- `tests/compat/` pytest with the shipped Python SDK against `--mock-bus`;
  hardware suite in `tests/hardware/compat/` (reachy_mini #1393 layout, enable
  motors first, assert motion actually happened).
- On robot: tracer workflow (`buffer-lateness`, `pad-push-timings`,
  `scripts/trace_summary.py`), then SDK examples, TS harness, apps,
  `systemctl stop` lowers the head gently.

## Resource use vs the Python daemon

Wireless (CM4), 2026-10-22, same robot, same hour. Each daemon measured 30 s
after start, 60 s per scenario: process CPU from `/proc/<pid>/stat`, RSS and
PSS from `smaps_rollup`, system busy from `/proc/stat`. Loads from the laptop:
a raw `/ws/sdk` client sending `set_target` at 50 Hz (±10° yaw sine) and
reading every broadcast; the shipped SDK's WebRTC backend pulling frames and
audio.

| Load | Daemon | CPU (1 core) | RSS | PSS | Threads | System busy (4 cores) |
|---|---|---|---|---|---|---|
| idle | Python | 35.9% | 184 MB | 172 MB | 32 | 12.1% |
| idle | Rust | 16.0% | 47 MB | 40 MB | 20 | 8.1% |
| SDK 50 Hz control | Python | 53.9% | 185 MB | 173 MB | 32 | 15.6% |
| SDK 50 Hz control | Rust | 24.0% | 47 MB | 40 MB | 20 | 12.9% |
| WebRTC viewer | Python | 135.8% | 207 MB | 190 MB | 56 | 37.3% |
| WebRTC viewer | Rust | 84.3% | 64 MB | 53 MB | 37 | 24.9% |

Startup to `/api/daemon/status` answering 200: Rust 0.34 s, Python 9.6 s
(`systemctl start`, backend running at the same time).

Caveats: Python also runs the central relay, the apps manager, the IMU and
the hardware-error check, which Rust doesn't have yet (phases 3-4); the
sidecar will add some of Python's memory back. Python broadcast ~150
messages/s to the control client, Rust ~100 (joints + head pose). Idle CPU
includes the camera pipeline in both; libcamera's own threads are ~5.6% of
Rust's.

Again on 2026-12-01, the same Wireless and method, Python 1.15.1 against the
Rust daemon at 42c369f, now counted with its signalling server and Python
sidecar (all three processes summed). The loads are a raw `/ws/sdk` client
for control and tracking (a `no_media` SDK client makes the daemon release its
camera), and the SDK's WebRTC viewer (29 fps pulled, both daemons). Tracking
saw a face the whole time in both; Rust's ran the ORT shim (1 thread) on
the CPU provider: the deployed shim predated its XNNPACK support (built
2026-10-12), so `ORT_SHIM_XNNPACK=1` did nothing.

| Load | Daemon | CPU (1 core) | RSS | PSS | Threads | System busy |
|---|---|---|---|---|---|---|
| idle | Python | 37.0% | 179 MB | 166 MB | 33 | 18.4% |
| idle | Rust | 20.8% | 220 MB | 198 MB | 45 | 4.5% |
| SDK 50 Hz control | Python | 53.8% | 182 MB | 169 MB | 34 | 15.3% |
| SDK 50 Hz control | Rust | 29.1% | 197 MB | 176 MB | 40 | 14.2% |
| WebRTC viewer | Python | 136.8% | 202 MB | 185 MB | 58 | 37.6% |
| WebRTC viewer | Rust | 90.4% | 220 MB | 195 MB | 66 | 32.1% |
| face tracking | Python | 88.2% | 212 MB | 195 MB | 39 | 26.3% |
| face tracking | Rust | 59.1% | 226 MB | 204 MB | 45 | 14.0% |

Rust's CPU is the daemon alone: the signalling server takes 0.1% and the
sidecar 0.2-0.3%. Its memory is mostly the sidecar (130 MB RSS, Python with
reachy_mini imported); the daemon is 61-89 MB, the signalling server 7 MB.
A second tracking run, same shim: 57.7%. XNNPACK (1 thread) cut the
tracking pipeline from 47.8% to 41.2% at 10 fps in October
(robot/ort-xnnpack), so expect ~6 points less with a current shim.
Both now broadcast 150 messages/s to the control client. Startup to status
200: Rust 0.39 s (the sidecar's routes come a few seconds later), Python
6.1 s. Since October Rust gained the IMU, DoA at 20 Hz, the apps runner and
the 6 V cap re-check; Python's numbers barely moved. System busy at idle
differs mostly by the robot's state after boot (Python's run was its first
minute).

## Open risks

- `clocksync sync-to-first` on 1.26; `unixfdsrc` running-time alignment with
  the shared base time (else bridge video via appsink/appsrc).
- `webrtcsink` rebuild on `acquire`: :8443 reuse after Null.
- Read/write bus phase at the same 20 ms tick (measure; add a `phase` knob
  only if lateness shows it).
- Update flow: the Python package's `install_service.sh` rewrites the unit;
  patch it to detect the Rust unit.
- Madgwick numerics vs `ahrs`; Placo-only features stay unavailable.
