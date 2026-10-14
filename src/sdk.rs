// SPDX-License-Identifier: Apache-2.0

//! `/ws/sdk`, the Python SDK's WebSocket (io/ws_server.py): commands in, no
//! replies; joint_positions and head_pose at 50 Hz and daemon_status at 1 Hz
//! out, to every client.

use std::cell::RefCell;
use std::rc::Rc;

use serde_json::{Value, json};
use soup::prelude::*;

use crate::motors::Motors;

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
    json!({
        "type": "joint_positions",
        "head_joint_positions": &joints[..7],
        "antennas_joint_positions": &joints[7..9],
    })
    .to_string()
}

pub fn head_pose(target: &[f64]) -> String {
    let rows: Vec<&[f64]> = target[..16].chunks(4).collect();
    json!({"type": "head_pose", "head_pose": rows}).to_string()
}

/// io.protocol.DaemonStatus; fields no client reads are constants.
pub fn daemon_status(motors: &Motors, wireless: bool) -> String {
    json!({
        "type": "daemon_status",
        "robot_name": "reachy_mini",
        "state": "running",
        "wireless_version": wireless,
        "desktop_app_daemon": false,
        "simulation_enabled": false,
        "mockup_sim_enabled": false,
        // No media pipeline yet: the SDK then skips media entirely.
        "no_media": true,
        "media_released": false,
        "camera_specs_name": "",
        "backend_status": {
            "ready": true,
            "motor_control_mode": motors.mode(),
            "last_alive": null,
            "control_loop_stats": {},
            "error": null,
        },
        "error": null,
        "version": env!("CARGO_PKG_VERSION"),
    })
    .to_string()
}

fn floats(v: &Value) -> Option<Vec<f64>> {
    v.as_array()?.iter().map(Value::as_f64).collect()
}

/// Backend.process_command, for the commands this daemon knows so far.
fn dispatch(motors: &Motors, cmd: &Value) {
    match cmd["type"].as_str() {
        Some("set_target") => motors.set_target(floats(&cmd["head"]), None, None),
        Some("set_full_target") => motors.set_target(
            floats(&cmd["head"]),
            cmd["body_yaw"].as_f64(),
            floats(&cmd["antennas"]),
        ),
        Some("set_body_yaw") => motors.set_target(None, cmd["body_yaw"].as_f64(), None),
        Some("set_antennas") => motors.set_target(None, None, floats(&cmd["antennas"])),
        Some("set_torque") => {
            let ids = cmd["ids"].as_array().map(|ids| {
                ids.iter()
                    .filter_map(|i| i.as_str().map(str::to_owned))
                    .collect()
            });
            motors.set_torque(cmd["on"].as_bool().unwrap_or(false), ids);
        }
        // reachyik always places the body yaw; the SDK asks for it on connect.
        Some("set_automatic_body_yaw") if cmd["enabled"].as_bool() == Some(true) => (),
        other => eprintln!("/ws/sdk: unsupported command {other:?}"),
    }
}

/// Serves `/ws/sdk` on `port`, all interfaces.
pub fn serve(port: u32, motors: Rc<Motors>, wireless: bool) -> soup::Server {
    let server = soup::Server::builder().build();
    server.add_websocket_handler(Some("/ws/sdk"), None, &[], move |_, _, _, conn| {
        // The SDK waits for a status after connecting: don't make it wait a second.
        conn.send_text(&daemon_status(&motors, wireless));
        CLIENTS.with_borrow_mut(|clients| clients.push(conn.clone()));
        let motors = motors.clone();
        conn.connect_message(move |_, kind, bytes| {
            // WebsocketDataType::Text
            if kind != 1 {
                return;
            }
            match serde_json::from_slice::<Value>(bytes) {
                Ok(cmd) => dispatch(&motors, &cmd),
                Err(e) => eprintln!("/ws/sdk: invalid JSON: {e}"),
            }
        });
    });
    server
        .listen_all(port, soup::ServerListenOptions::empty())
        .unwrap_or_else(|e| panic!("listen on :{port}: {e}"));
    server
}
