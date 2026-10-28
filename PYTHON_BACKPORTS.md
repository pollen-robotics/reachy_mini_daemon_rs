# Backports to the Python daemon

Bugs and cheap wins found in `reachy_mini` while porting it. Each entry says
where, what goes wrong, and the fix. Paths are under `src/reachy_mini/`.
Checked against the code; "seen on the robot" when it was also reproduced on
a Wireless (CM4).

## Bugs

### 1. A busy robot reports moves as done
`daemon/backend/abstract.py`, `play_move` (`_try_start_move` fails, logs, returns).
Every caller takes the silent return for success:
- `_async_play_uploaded_move` broadcasts `started`, then `finished: true`,
  while nothing played;
- `_async_goto` / `_async_wake_up` / `_async_goto_sleep` answer
  `completed: true`;
- the `/api/move/*` tasks post `move_completed`.

Fix: have `play_move` raise (or return False) when another move runs, and
report it as `error: "a move is already running"`. For uploads, check before
broadcasting `started`.

### 2. Data-channel parse errors can't be matched to the call
`abstract.py`, `_handle_webrtc_message`: an invalid command is answered
`{"error": "Invalid command: ..."}` without `command`. The JS SDK matches
replies by `command`, so the call waits for its timeout instead of failing.
Also hit by any command an older daemon doesn't know (e.g. a new SDK against
an old robot).

Fix: add `"command": obj.get("type")` when the frame parsed as JSON.

### 3. `arecord` never runs in the ALSA device scan
`daemon/app/routers/volume_control_linux.py`, `_alsa_get_all_devices`:
`subprocess.run(["aplay", "-l", ";", "arecord", "-l"])` has no shell, so `;`,
`arecord` and `-l` are passed to `aplay` as arguments. Only playback cards are
listed; a capture-only card is never found. Works on the Wireless because its
card does both.

Fix: run the two commands separately and merge their output.

### 4. Mixer control names with spaces break volume
Same file, `_build_amixer_get_command` / `_build_amixer_set_command`: the
control name goes unquoted into a `shell=True` string
(`amixer -c 0 sset {control},0 62%`). A card whose control is, say,
`Master Playback` sets the wrong thing or fails. Also the only `shell=True`
in the volume path, fed from a subprocess's output.

Fix: pass an argument list, `["amixer", "-c", card, "sset", f"{control},{index}", f"{v}%"]`,
and try the controls in Python rather than with `||`.

### 5. Two config directories for one robot
`utils/robot_name.py` hard-codes `Path.home() / ".config"`, while
`daemon/startup_app_config.py` and `daemon/telemetry.py` use
`platformdirs.user_config_dir` (which honours `XDG_CONFIG_HOME`). With
`XDG_CONFIG_HOME` set, the robot name lands apart from the rest. Not hit on
the stock OS image.

Fix: `platformdirs.user_config_dir("reachy_mini")` in `robot_name.py` too
(the Rust daemon mirrors the current paths until then).

### 6. `acquire_media` says ok when the camera didn't come back
`daemon/daemon.py`, `acquire_media`: `media_server.start()` ignores what
`set_state(PLAYING)` returns, so a pipeline that fails (camera busy, plugin
missing) still clears `media_released` and the route answers ok: the app
thinks media is back.

Fix: check the start, keep `media_released` and answer 500 on failure.

### 7. `play_sound` with an unknown file answers ok
`daemon/app/routers/media.py`, `play_sound`: a file that is neither uploaded,
a path, nor an asset is logged and answered ok. The client has no way to
know nothing played.

Fix: 404 with the reason (the Rust daemon does).

### 8. IMU temperature wrong below 23 °C
`pollen-bmi088-imu-library`, `BMI088.read_temperature`: the datasheet's
11-bit value is two's complement (below 23 °C it goes negative), but the
library never subtracts 2048, so 22.9 °C reads as about 278.9 °C. Not seen
on a running robot (its IMU sits at ~30 °C), but a cold boot in a cool room
reports it. Fix: `if raw > 1023: raw -= 2048` before `* 0.125 + 23`.

### 9. Closing the desktop app takes the robot off central
`daemon/daemon.py`, `Daemon.stop` (what `/api/daemon/stop` runs): besides
resting the robot, it stops the central signaling relay and the media
server. The desktop app calls it whenever its window closes, so a Wireless
then vanishes from the phone's robot list until something starts the daemon
again; the mobile app's `ensureDaemonRunning` (BLE setup) exists to undo it.
Seen on the robot.

Fix: let stop rest the robot only (goto_sleep or torque off, state
`stopped`) and keep the relay and the media up; start then only wakes the
robot. The Rust daemon does this.

### 10. An app outlives the daemon that started it
`apps/manager.py`, `start_app`: the app is spawned with
`asyncio.create_subprocess_exec` and nothing ties it to its parent. If the
daemon dies without its shutdown (SIGKILL, OOM, a crash), the app keeps
running and driving the robot, the restarted daemon doesn't know it, and a
second app can be started beside it. Seen on the robot with the same
`AppManager` code running in the Rust daemon's sidecar: the conversation app
survived a SIGKILL of its parent.

Fix: on Linux, `preexec_fn` setting `PR_SET_PDEATHSIG` to SIGTERM (via
`ctypes` and `prctl`), so the kernel stops the app with its parent.

## Cheap wins

- **`clear_player`'s comment points at the wrong buffer.**
  `media/webrtc_client_gstreamer.py`, `clear_player` says the bulk of the
  buffered audio sits on the daemon. The send chain is a live `audiomixer`,
  so it leaves the client in real time: the bulk sits in the client's
  `send_queue` (up to 10 MB), the daemon holds ~300 ms. Measured on the
  robot: daemon-only clear, 8 beeps of 8; `clear_player`, 3. Worth fixing
  the comment so nobody "optimises" the client flush away.

- **`/logs/ws/daemon` keepalive.** `daemon/app/routers/logs.py` sends an empty
  text message every idle second as a keepalive; clients receive them as log
  lines. A WebSocket ping (or nothing: the read loop already notices a dead
  socket on send) avoids it.
- **Upload audio in memory.** `_handle_audio_finish` writes each uploaded
  sound to a temp file only for `playbin` to read it back, then deletes it.
  `appsrc`/`giostreamsrc` can play the bytes, with no disk write on the eMMC
  and no orphan-file eviction.
- **`imu_data` to every SDK client at 50 Hz.** The 150 messages/s a
  `/ws/sdk` client gets (the Rust daemon sent 100 before it had the IMU)
  are joint_positions, head_pose and imu_data, each at 50 Hz, whether or not
  the client reads `mini.imu`. An opt-in (like the data channel's
  subscribe_pose) would cut a third of the traffic for most apps; the Rust
  daemon mirrors Python for now.
- **Six I2C transactions where four do.** `bmi088.get_quat` reads the
  accelerometer and gyroscope again right after `_read_imu` read them, every
  20 ms in the control loop. Pass the readings to the filter instead.
- **Startup.** Python takes 9.6 s from `systemctl start` to answering
  `/api/daemon/status`, the Rust daemon 0.34 s. Profiling the imports
  (`python -X importtime`) is the cheap first step; the scipy removal
  (#1343) already showed ~1.2 s there.
- **Idle CPU.** 35.9% of a core idle (Rust: 16%, camera included in both),
  53.9% with an SDK client at 50 Hz (Rust: 24%). Numbers and method in
  ARCHITECTURE.md, "Resource use vs the Python daemon".
