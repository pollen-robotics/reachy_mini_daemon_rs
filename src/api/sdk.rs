// SPDX-License-Identifier: Apache-2.0

//! `/ws/sdk`, the Python SDK's WebSocket (io/ws_server.py): commands in, no
//! replies; joint_positions and head_pose at 50 Hz and daemon_status at 1 Hz
//! out, to every client. Its commands and the data channel's (channel.rs)
//! go through one dispatch.

use std::cell::RefCell;
use std::rc::Rc;

use serde_json::{Value, json};
use soup::prelude::*;

use crate::api::protocol::{
    DaemonStatus, GotoTask, Interpolation, Message, MotorControlMode, RobotBackendStatus, ServerMsg,
};
use crate::api::volume::{self, Device};
use crate::api::{logs, sounds, uploads};
use crate::control::hub;
use crate::control::motors::Motors;
use crate::control::moves::{self, Move};
use crate::media::Media;
use crate::media::channel;
use crate::{config, mdns};

thread_local! {
    // Main loop only: soup objects stay on the thread that made them.
    static CLIENTS: RefCell<Vec<soup::WebsocketConnection>> = const { RefCell::new(Vec::new()) };
}

/// Sends `text` to every open client. Main loop only.
// ponytail: no backpressure, soup queues for a slow client; drop-oldest
// (Python's Queue(100)) when a client is seen lagging.
pub fn broadcast(text: &str) {
    CLIENTS.with_borrow_mut(|clients| {
        clients.retain(|c| c.state() == soup::WebsocketState::Open);
        for c in clients.iter() {
            c.send_text(text);
        }
    });
}

/// broadcast() from any thread: the streaming threads' way in.
pub fn broadcast_from_thread(text: String) {
    glib::MainContext::default().invoke(move || broadcast(&text));
}

pub fn joint_positions(joints: &[f64]) -> String {
    ServerMsg::JointPositions {
        head_joint_positions: &joints[..7],
        antennas_joint_positions: &joints[7..9],
    }
    .json()
}

pub fn head_pose(target: &[f64]) -> String {
    ServerMsg::HeadPose {
        head_pose: target[..16].chunks(4).collect(),
    }
    .json()
}

/// Python's `datetime.now()`: local time, no offset. GLib's ISO 8601 writes
/// an offset like `+01`, which pydantic rejects, and the SDK then drops the
/// whole message.
pub fn now_iso() -> String {
    glib::DateTime::now_local()
        .and_then(|t| t.format("%Y-%m-%dT%H:%M:%S.%f"))
        .map(|s| s.to_string())
        .unwrap_or_default()
}

thread_local! {
    /// DaemonState as /api/daemon/stop and start set it: running, stopping
    /// (going to sleep), stopped.
    static STATE: std::cell::Cell<&'static str> = const { std::cell::Cell::new("running") };
}

/// Main loop.
pub fn daemon_state() -> &'static str {
    STATE.get()
}

/// Main loop.
pub fn set_daemon_state(state: &'static str) {
    STATE.set(state);
}

/// Fields no client reads are constants.
pub fn daemon_status(motors: &Motors, wireless: bool) -> DaemonStatus {
    DaemonStatus {
        kind: "daemon_status".into(),
        robot_name: crate::mdns::robot_name(),
        state: STATE.get().into(),
        wireless_version: wireless,
        desktop_app_daemon: false,
        simulation_enabled: false,
        mockup_sim_enabled: false,
        // Without it the SDK skips media; with it, apps on the robot read the
        // camera socket (WebRTC for remote ones: phase 2).
        no_media: !crate::media::available(),
        media_released: crate::media::released(),
        camera_specs_name: if crate::media::available() {
            crate::media::SPECS_NAME.into()
        } else {
            String::new()
        },
        backend_status: RobotBackendStatus {
            ready: true,
            motor_control_mode: motors.mode(),
            last_alive: None,
            control_loop_stats: json!({}),
            error: None,
        },
        error: None,
        version: crate::api::protocol::API_VERSION.into(),
        // As Python: the wireless robot only, and not a loopback-only network.
        wlan_ip: Some(crate::mdns::local_ip()).filter(|ip| wireless && ip != "127.0.0.1"),
        // Read once: it's the board's serial.
        hardware_id: {
            static ID: std::sync::OnceLock<Option<String>> = std::sync::OnceLock::new();
            ID.get_or_init(crate::mdns::hardware_id).clone()
        },
        face_target: crate::media::tracking::face(),
    }
}

pub fn daemon_status_json(motors: &Motors, wireless: bool) -> String {
    serde_json::to_string(&daemon_status(motors, wireless)).expect("plain data")
}

/// A goto task is over: the SDK's goto_target returns (or raises `error`).
pub fn task_finished(uuid: &str, error: Option<&str>) {
    broadcast(
        &ServerMsg::TaskProgress {
            uuid,
            finished: true,
            error,
            timestamp: now_iso(),
        }
        .json(),
    )
}

/// A command's answer: sent back on the data channel, dropped on /ws/sdk
/// (as Python).
pub type Reply = Rc<dyn Fn(Value)>;

fn ok(command: &str) -> Value {
    json!({"status": "ok", "command": command})
}

/// StateSnapshot: get_state's `state` and the pose channel's frames. No
/// DoA yet.
pub fn state(motors: &Motors) -> Value {
    let (joints, pose) = motors.measured();
    let read = !joints.is_empty() && !pose.is_empty();
    json!({
        "head_pose": read.then(|| pose[..16].chunks(4).collect::<Vec<_>>()),
        "antennas": read.then(|| &joints[7..9]),
        "head_joint_positions": read.then(|| &joints[..7]),
        "body_yaw": joints.first().copied().unwrap_or_default(),
        "motor_mode": motors.mode(),
        "is_recording": motors.recorder.recording(),
        "is_move_running": motors.busy(),
        "face_target": crate::media::tracking::face(),
        "doa": crate::media::doa::latest(),
        "imu": crate::control::imu::latest_json(),
    })
}

/// startup_app_config.get_first_wake_up_completed: true only if set true.
fn first_wake_up() -> bool {
    config::daemon_config("first_wake_up_completed").as_bool() == Some(true)
}

/// Backend._telemetry_status. Unset means on (telemetry.DEFAULT_ENABLED);
/// anything but a boolean means off, so a typo while opting out stays out.
fn telemetry(command: &str, status: &str) -> Value {
    let enabled = match config::daemon_config("telemetry_enabled") {
        Value::Null => true,
        v => v.as_bool() == Some(true),
    };
    json!({
        "command": command,
        "status": status,
        "enabled": enabled,
        "disabled_by_env": config::telemetry_disabled_by_env(),
    })
}

/// get/set_volume and the microphone's: replied once amixer is done. A
/// volume that can't be read is -1, as Python's.
fn volume_reply(device: Device, to: Option<u8>, kind: &str, reply: Reply) {
    let kind = kind.to_owned();
    glib::MainContext::default().spawn_local(async move {
        let current = || async { volume::get(device).await.map_or(-1, i32::from) };
        reply(match to {
            None => json!({"command": kind, "volume": current().await}),
            Some(v) if volume::set(device, v).await => {
                json!({"status": "ok", "command": kind, "volume": v})
            }
            Some(_) => json!({"status": "error", "command": kind, "volume": current().await}),
        })
    });
}

/// Plays `what`, replying once it's over (the JS SDK awaits `completed`).
fn play_then_reply(motors: &Rc<Motors>, what: Move, command: &'static str, reply: Reply) {
    moves::play(
        motors,
        what,
        Box::new(move |_, err| {
            reply(match err {
                None => json!({"status": "ok", "command": command, "completed": true}),
                Some(e) => json!({"error": e, "command": command}),
            })
        }),
    )
}

/// Backend._handle_webrtc_message: `text` parsed and run. An unknown or
/// malformed command is answered with its `command`, so the JS SDK's call
/// fails instead of waiting for a reply that never comes.
pub fn handle(motors: &Rc<Motors>, media: &Media, text: &[u8], peer: Option<&str>, reply: Reply) {
    let value: Value = match serde_json::from_slice(text) {
        Ok(v) => v,
        Err(e) => return reply(json!({"error": format!("Invalid command: {e}")})),
    };
    // looks_like_jsonrpc: apps.* and the running app's methods, the sidecar's.
    if value["jsonrpc"] == "2.0" {
        return crate::api::sidecar::rpc(&value, reply);
    }
    let kind = value["type"].as_str().unwrap_or_default().to_owned();
    // Fire-and-forget: answered by broadcasts, if at all.
    if kind.starts_with("upload_")
        || kind.starts_with("play_uploaded_")
        || kind.starts_with("cancel_")
    {
        return match serde_json::from_value::<uploads::Command>(value) {
            Ok(cmd) => uploads::handle(motors, cmd),
            Err(e) => reply(json!({"error": format!("Invalid command: {e}"), "command": kind})),
        };
    }
    match serde_json::from_value::<Message>(value) {
        Ok(msg) => dispatch(motors, media, msg, &kind, peer, reply),
        Err(e) => {
            eprintln!("command: {e}: {}", String::from_utf8_lossy(text));
            reply(json!({"error": format!("Invalid command: {e}"), "command": kind}))
        }
    }
}

/// Backend.process_command.
fn dispatch(
    motors: &Rc<Motors>,
    media: &Media,
    msg: Message,
    kind: &str,
    peer: Option<&str>,
    reply: Reply,
) {
    // reachymix drops targets while a move runs, as Python ignores them.
    match msg {
        Message::SetTarget { head } => motors.set_target(Some(head), None, None),
        Message::SetFullTarget {
            head,
            antennas,
            body_yaw,
        } => motors.set_target(head, body_yaw, antennas),
        Message::SetBodyYaw { body_yaw } => motors.set_target(None, Some(body_yaw), None),
        Message::SetAntennas { antennas } => motors.set_target(None, None, Some(antennas)),
        Message::SetTorque { on, ids } => motors.set_torque(on, ids),
        Message::SetSpeechOffsets { offsets } => motors.set_speech_offsets(offsets),
        Message::SetAutomaticBodyYaw { enabled } => motors.set_automatic_body_yaw(enabled),
        // Every sound and the clients' audio sway the head (speaker.rs).
        Message::SetWobbling { enabled } => motors.set_wobbling(enabled),
        Message::StartRecording => {
            motors.recorder.start();
            return reply(json!({"status": "ok", "command": kind, "is_recording": true}));
        }
        // The daemon records what it commands (record.rs), not the SDK's copies.
        Message::AppendRecord => (),
        Message::StopRecording => {
            let data = motors.recorder.stop();
            broadcast(&ServerMsg::RecordedData { data }.json());
            return reply(json!({"status": "ok", "command": kind, "is_recording": false}));
        }
        Message::Task { uuid, req } => {
            return moves::play(
                motors,
                Move::Goto(&req),
                Box::new(move |_, err| task_finished(&uuid, err.as_deref())),
            );
        }
        Message::GotoTarget {
            head,
            antennas,
            duration,
            body_yaw,
        } => {
            let req = GotoTask {
                head,
                antennas,
                duration,
                method: Interpolation::MinJerk,
                body_yaw,
            };
            return play_then_reply(motors, Move::Goto(&req), "goto_target", reply);
        }
        Message::WakeUp => return play_then_reply(motors, moves::wake_up(), "wake_up", reply),
        Message::GotoSleep => {
            return play_then_reply(motors, moves::goto_sleep(motors), "goto_sleep", reply);
        }
        Message::PlaySound { file } => {
            if !sounds::play(motors, &file) {
                return reply(json!({"error": sounds::NO_SUCH_SOUND, "command": kind}));
            }
        }
        Message::PlayRecordedMove {
            move_name,
            dataset_name,
        } => {
            let dataset = dataset_name.unwrap_or_else(|| moves::EMOTIONS.into());
            let (motors, kind) = (motors.clone(), kind.to_owned());
            glib::MainContext::default().spawn_local(async move {
                moves::ensure_dataset(&dataset).await;
                match moves::recorded(&dataset, &move_name) {
                    // Acked once dispatched, not once played (as Python).
                    Ok(what) => {
                        moves::play(
                            &motors,
                            what,
                            Box::new(|_, err| {
                                if let Some(e) = err {
                                    eprintln!("play_recorded_move: {e}");
                                }
                            }),
                        );
                        reply(json!({"command": kind, "status": "ok", "move_name": move_name}))
                    }
                    Err((_, why)) => {
                        reply(json!({"command": kind, "status": "error", "error": why}))
                    }
                }
            });
            return;
        }
        Message::StopMove => {
            // The move's sound goes with it (Motors::stop), other sounds play on.
            let stopped = motors.stop();
            let mut r = json!({"status": "ok", "command": kind, "stopped": stopped});
            if !stopped {
                r["info"] = "no active move".into();
            }
            return reply(r);
        }
        Message::PreloadDataset { dataset_name } => {
            let kind = kind.to_owned();
            glib::MainContext::default().spawn_local(async move {
                // Cache-first: a cached dataset is a no-op, as snapshot_download.
                let path = match moves::ensure_dataset(&dataset_name).await {
                    true => hub::snapshot_dir(&dataset_name),
                    false => None,
                };
                reply(match path {
                    Some(p) => json!({"command": kind, "status": "ok", "dataset_name": dataset_name, "local_path": p}),
                    None => json!({
                        "command": kind,
                        "status": "error",
                        "dataset_name": dataset_name,
                        "error": "download failed (see daemon logs)",
                    }),
                })
            });
            return;
        }
        Message::ClearIncomingAudio => media.clear_incoming_audio(),
        Message::SetMotorMode { mode } => {
            return reply(match serde_json::from_value(Value::from(mode.as_str())) {
                Ok(MotorControlMode::GravityCompensation) => json!({
                    "error": "Gravity compensation is only supported with the Placo kinematics engine.",
                    "command": kind,
                }),
                Ok(m) => {
                    motors.set_torque(m == MotorControlMode::Enabled, None);
                    json!({"motor_mode": mode, "status": "ok"})
                }
                Err(_) => {
                    json!({"error": format!("'{mode}' is not a valid MotorControlMode"), "command": kind})
                }
            });
        }
        Message::GetState => return reply(json!({"state": state(motors)})),
        Message::GetVersion => return reply(json!({"version": crate::api::protocol::API_VERSION})),
        // The persisted name, null when none (as Python).
        Message::GetRobotName => {
            return reply(json!({"command": kind, "name": mdns::stored_name()}));
        }
        Message::SetRobotName { name } => {
            return reply(match mdns::set_robot_name(&name) {
                Some(name) => json!({"command": kind, "status": "ok", "name": name}),
                None => json!({"command": kind, "status": "error", "name": mdns::stored_name()}),
            });
        }
        Message::GetHardwareId => return reply(json!({"hardware_id": mdns::hardware_id()})),
        Message::GetFirstWakeUp => {
            return reply(json!({"command": kind, "is_completed": first_wake_up()}));
        }
        Message::SetFirstWakeUp { is_completed } => {
            return reply(
                match config::set_daemon_config("first_wake_up_completed", is_completed.into()) {
                    Ok(()) => {
                        json!({"command": kind, "status": "ok", "is_completed": is_completed})
                    }
                    Err(e) => {
                        eprintln!("first wake-up: not written: {e}");
                        json!({"command": kind, "status": "error", "is_completed": first_wake_up()})
                    }
                },
            );
        }
        Message::GetVolume => return volume_reply(Device::Speaker, None, kind, reply),
        Message::SetVolume { volume } => {
            return volume_reply(Device::Speaker, Some(volume), kind, reply);
        }
        Message::GetMicrophoneVolume => return volume_reply(Device::Mic, None, kind, reply),
        Message::SetMicrophoneVolume { volume } => {
            return volume_reply(Device::Mic, Some(volume), kind, reply);
        }
        // The choice only: this daemon sends no telemetry.
        Message::GetTelemetry => return reply(telemetry(kind, "ok")),
        Message::SetTelemetry { enabled } => {
            let mut written = config::set_daemon_config("telemetry_enabled", enabled.into());
            if written.is_ok() && !enabled {
                // A later opt-in starts an unlinkable identity.
                written = std::fs::remove_file(config::telemetry_state_path()).or_else(|e| {
                    if e.kind() == std::io::ErrorKind::NotFound {
                        Ok(())
                    } else {
                        Err(e)
                    }
                });
            }
            if let Err(e) = &written {
                eprintln!("telemetry: not written: {e}");
            }
            return reply(telemetry(
                kind,
                if written.is_ok() { "ok" } else { "error" },
            ));
        }
        // Null on IMU-less hardware, or a stale reading.
        Message::GetImu => {
            return reply(json!({"command": kind, "imu": crate::control::imu::latest_json()}));
        }
        Message::SetHeadTracking { enabled, weight } => {
            let ok = crate::media::tracking::set(enabled, weight);
            // Python's replies: enabled reports whether tracking could start.
            let on = enabled && ok;
            let status = if !enabled || ok { "ok" } else { "unavailable" };
            return reply(json!({"status": status, "command": kind, "enabled": on}));
        }
        Message::GetTrackedFace => {
            return reply(json!({"command": kind, "face_target": crate::media::tracking::face()}));
        }
        // Lines, or a log_stream_error, and no ack (as Python).
        Message::SubscribeLogs => {
            return match peer {
                Some(peer) => logs::subscribe(peer, reply),
                None => reply(json!({
                    "type": "log_stream_error",
                    "error": "subscribe_logs requires a peer-aware transport",
                })),
            };
        }
        Message::UnsubscribeLogs => return peer.into_iter().for_each(logs::unsubscribe),
        Message::SubscribePose | Message::UnsubscribePose => {
            if let Some(peer) = peer {
                channel::subscribe_pose(motors, peer, matches!(msg, Message::SubscribePose));
            }
        }
        // Joint-space targets and Placo aren't there yet.
        other => {
            eprintln!("command: unsupported {other:?}");
            return reply(
                json!({"error": format!("{kind} is not supported by this daemon"), "command": kind}),
            );
        }
    }
    reply(ok(kind))
}

/// Adds `/ws/sdk` to `server`.
pub fn register(server: &soup::Server, motors: Rc<Motors>, media: Rc<Media>, wireless: bool) {
    server.add_websocket_handler(Some("/ws/sdk"), None, &[], move |_, _, _, conn| {
        // The SDK waits for a status after connecting: don't make it wait a second.
        conn.send_text(&daemon_status_json(&motors, wireless));
        CLIENTS.with_borrow_mut(|clients| clients.push(conn.clone()));
        crate::control::idle::client_joined();
        conn.connect_closed(|_| crate::control::idle::client_left());
        let (motors, media) = (motors.clone(), media.clone());
        let drop_reply: Reply = Rc::new(|_| ());
        conn.connect_message(move |_, kind, bytes| {
            // WebsocketDataType::Text
            if kind == 1 {
                handle(&motors, &media, bytes, None, drop_reply.clone());
            }
        });
    });
}

#[cfg(test)]
mod tests {
    #[test]
    fn timestamps_have_no_offset() {
        let t = super::now_iso();
        assert_eq!(t.len(), "2026-10-19T16:15:53.875794".len(), "{t}");
        assert!(!t.contains('+') && !t.ends_with('Z'), "{t}");
    }
}
