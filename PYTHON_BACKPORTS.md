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
- **Messages to SDK clients.** On the robot a `/ws/sdk` client receives
  about 150 messages/s from the Python daemon against 100 from the Rust one
  (joint_positions + head_pose at 50 Hz). The extra 50/s are worth
  identifying: at 50 Hz they cost CPU on both ends and Wi-Fi airtime.
- **Startup.** Python takes 9.6 s from `systemctl start` to answering
  `/api/daemon/status`, the Rust daemon 0.34 s. Profiling the imports
  (`python -X importtime`) is the cheap first step; the scipy removal
  (#1343) already showed ~1.2 s there.
- **Idle CPU.** 35.9% of a core idle (Rust: 16%, camera included in both),
  53.9% with an SDK client at 50 Hz (Rust: 24%). Numbers and method in
  ARCHITECTURE.md, "Resource use vs the Python daemon".
