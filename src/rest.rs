// SPDX-License-Identifier: Apache-2.0

//! The REST routes clients call first (daemon/app/routers in Python):
//! daemon status, motor mode, and the measured state, polled
//! (`/api/state/full`) or streamed (`/api/state/ws/full`).

use std::collections::HashMap;
use std::rc::Rc;
use std::time::Duration;

use gstreachymini::pose::{as_euler_xyz, from_matrix, rotation};
use serde_json::{Value, json};
use soup::prelude::*;

use crate::motors::Motors;
use crate::sdk;

fn reply(msg: &soup::ServerMessage, status: u32, body: &Value) {
    msg.set_status(status, None);
    msg.set_response(
        Some("application/json"),
        soup::MemoryUse::Copy,
        body.to_string().as_bytes(),
    );
}

/// The query string as key/value pairs; values here are plain booleans and
/// numbers, nothing to unescape.
fn query(msg: &soup::ServerMessage) -> HashMap<String, String> {
    let q = msg.uri().and_then(|u| u.query()).unwrap_or_default();
    q.split('&')
        .filter_map(|kv| kv.split_once('='))
        .map(|(k, v)| (k.to_owned(), v.to_owned()))
        .collect()
}

/// FastAPI's bool parsing for query parameters.
fn flag(q: &HashMap<String, String>, name: &str, default: bool) -> bool {
    match q.get(name).map(|v| v.to_ascii_lowercase()) {
        Some(v) => matches!(v.as_str(), "true" | "1" | "yes" | "on"),
        None => default,
    }
}

/// models.as_any_pose: XYZRPYPose, or Matrix4x4Pose with use_pose_matrix.
fn as_any_pose(pose: &[f64], matrix: bool) -> Value {
    if matrix {
        return json!({ "m": &pose[..16] });
    }
    let [roll, pitch, yaw] = from_matrix(rotation(pose))
        .map(|r| as_euler_xyz(&r))
        .unwrap_or([0.0; 3]);
    json!({"x": pose[3], "y": pose[7], "z": pose[11], "roll": roll, "pitch": pitch, "yaw": yaw})
}

/// routers/state.get_full_state. The target_* flags add nothing: Python's
/// FullState has no such fields, so they never reach the wire there either.
fn full_state(motors: &Motors, q: &HashMap<String, String>) -> Value {
    let (joints, pose) = motors.measured();
    let mut s = serde_json::Map::new();
    if flag(q, "with_control_mode", true) {
        s.insert("control_mode".into(), json!(motors.mode()));
    }
    if !joints.is_empty() && !pose.is_empty() {
        if flag(q, "with_head_pose", true) {
            s.insert(
                "head_pose".into(),
                as_any_pose(&pose, flag(q, "use_pose_matrix", false)),
            );
        }
        if flag(q, "with_head_joints", false) {
            s.insert("head_joints".into(), json!(&joints[..7]));
        }
        if flag(q, "with_body_yaw", true) {
            s.insert("body_yaw".into(), json!(joints[0]));
        }
        if flag(q, "with_antenna_positions", true) {
            s.insert("antennas_position".into(), json!(&joints[7..9]));
        }
    }
    // No passive joints (Placo), DoA or IMU yet: null, as Python without them.
    for (f, key) in [
        ("with_passive_joints", "passive_joints"),
        ("with_doa", "doa"),
        ("with_imu", "imu"),
    ] {
        if flag(q, f, false) {
            s.insert(key.into(), Value::Null);
        }
    }
    let now = glib::DateTime::now_utc().and_then(|t| t.format_iso8601());
    s.insert("timestamp".into(), json!(now.map(|t| t.to_string()).ok()));
    Value::Object(s)
}

/// Adds the routes to `server`.
pub fn register(server: &soup::Server, motors: Rc<Motors>, wireless: bool) {
    let get = |path: &str, f: Box<dyn Fn(&soup::ServerMessage)>| {
        server.add_handler(Some(path), move |_, msg, _, _| {
            if msg.method().as_deref() != Some("GET") {
                return reply(msg, 405, &json!({"detail": "Method Not Allowed"}));
            }
            f(msg)
        });
    };
    let m = motors.clone();
    get(
        "/api/daemon/status",
        Box::new(move |msg| {
            let status: Value = serde_json::from_str(&sdk::daemon_status(&m, wireless)).unwrap();
            reply(msg, 200, &status)
        }),
    );
    let m = motors.clone();
    get(
        "/api/motors/status",
        Box::new(move |msg| reply(msg, 200, &json!({"mode": m.mode()}))),
    );
    let m = motors.clone();
    get(
        "/api/state/full",
        Box::new(move |msg| reply(msg, 200, &full_state(&m, &query(msg)))),
    );
    // No IMU or DoA yet: null, as Python on a backend without them.
    get(
        "/api/state/imu",
        Box::new(|msg| reply(msg, 200, &Value::Null)),
    );
    get(
        "/api/state/doa",
        Box::new(|msg| reply(msg, 200, &Value::Null)),
    );

    let m = motors.clone();
    server.add_handler(Some("/api/motors/set_mode"), move |_, msg, path, _| {
        if msg.method().as_deref() != Some("POST") {
            return reply(msg, 405, &json!({"detail": "Method Not Allowed"}));
        }
        match path.rsplit('/').next() {
            Some(mode @ ("enabled" | "disabled")) => {
                m.set_torque(mode == "enabled", None);
                reply(
                    msg,
                    200,
                    &json!({"status": format!("motors changed to {mode} mode")}),
                )
            }
            Some("gravity_compensation") => reply(
                msg,
                400,
                &json!({"detail": "Gravity compensation is only supported with the Placo kinematics engine."}),
            ),
            _ => reply(msg, 422, &json!({"detail": "mode must be enabled, disabled or gravity_compensation"})),
        }
    });

    server.add_websocket_handler(
        Some("/api/state/ws/full"),
        None,
        &[],
        move |_, msg, _, conn| {
            let q = query(msg);
            let hz: f64 = q
                .get("frequency")
                .and_then(|f| f.parse().ok())
                .unwrap_or(10.0);
            let (conn, m) = (conn.clone(), motors.clone());
            glib::timeout_add_local(
                Duration::from_secs_f64(1.0 / hz.clamp(0.1, 100.0)),
                move || {
                    if conn.state() != soup::WebsocketState::Open {
                        return glib::ControlFlow::Break;
                    }
                    conn.send_text(&full_state(&m, &q).to_string());
                    glib::ControlFlow::Continue
                },
            );
        },
    );
}
