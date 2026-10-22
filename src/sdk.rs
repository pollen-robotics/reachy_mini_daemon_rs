// SPDX-License-Identifier: Apache-2.0

//! `/ws/sdk`, the Python SDK's WebSocket (io/ws_server.py): commands in, no
//! replies; joint_positions and head_pose at 50 Hz and daemon_status at 1 Hz
//! out, to every client.

use std::cell::RefCell;
use std::rc::Rc;

use serde_json::json;
use soup::prelude::*;

use crate::motors::Motors;
use crate::moves::{self, Move};
use crate::protocol::{DaemonStatus, Message, RobotBackendStatus, ServerMsg};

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

/// Fields no client reads are constants.
pub fn daemon_status(motors: &Motors, wireless: bool) -> DaemonStatus {
    DaemonStatus {
        kind: "daemon_status".into(),
        robot_name: crate::mdns::robot_name(),
        state: "running".into(),
        wireless_version: wireless,
        desktop_app_daemon: false,
        simulation_enabled: false,
        mockup_sim_enabled: false,
        // Without it the SDK skips media; with it, apps on the robot read the
        // camera socket (WebRTC for remote ones: phase 2).
        no_media: !crate::camera::available(),
        media_released: crate::camera::released(),
        camera_specs_name: if crate::camera::available() {
            crate::camera::SPECS_NAME.into()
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
        version: env!("CARGO_PKG_VERSION").into(),
        // As Python: the wireless robot only, and not a loopback-only network.
        wlan_ip: Some(crate::mdns::local_ip()).filter(|ip| wireless && ip != "127.0.0.1"),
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

/// Backend.process_command for /ws/sdk: replies are discarded there, so
/// only side effects and broadcasts matter.
fn dispatch(motors: &Rc<Motors>, msg: Message) {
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
        // reachyik always places the body yaw; the SDK asks for it on connect.
        Message::SetAutomaticBodyYaw { enabled: true } => (),
        Message::StartRecording => motors.recorder.start(),
        // The daemon records what it commands (record.rs), not the SDK's copies.
        Message::AppendRecord => (),
        Message::StopRecording => {
            let data = motors.recorder.stop();
            broadcast(&ServerMsg::RecordedData { data }.json());
        }
        Message::Task { uuid, req } => moves::play(
            motors,
            Move::Goto(&req),
            Box::new(move |_, err| task_finished(&uuid, err.as_deref())),
        ),
        // Joint-space targets, Placo, media and tracking aren't there yet.
        other => eprintln!("/ws/sdk: unsupported {other:?}"),
    }
}

/// Adds `/ws/sdk` to `server`.
pub fn register(server: &soup::Server, motors: Rc<Motors>, wireless: bool) {
    server.add_websocket_handler(Some("/ws/sdk"), None, &[], move |_, _, _, conn| {
        // The SDK waits for a status after connecting: don't make it wait a second.
        conn.send_text(&daemon_status_json(&motors, wireless));
        CLIENTS.with_borrow_mut(|clients| clients.push(conn.clone()));
        let motors = motors.clone();
        conn.connect_message(move |_, kind, bytes| {
            // WebsocketDataType::Text
            if kind != 1 {
                return;
            }
            match serde_json::from_slice::<Message>(bytes) {
                Ok(msg) => dispatch(&motors, msg),
                Err(e) => eprintln!("/ws/sdk: {e}: {}", String::from_utf8_lossy(bytes)),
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
