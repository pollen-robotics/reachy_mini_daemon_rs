// SPDX-License-Identifier: Apache-2.0

//! The REST routes clients call first (daemon/app/routers in Python):
//! daemon status, motor mode, and the measured state, polled
//! (`/api/state/full`) or streamed (`/api/state/ws/full`). The OpenAPI spec
//! is generated from the types and annotations here, served at
//! `/openapi.json` with a Swagger UI at `/docs`, as FastAPI did.

use std::collections::HashMap;
use std::rc::Rc;
use std::time::Duration;

use gstreachymini::pose::{Pose, as_euler_xyz, compose, from_euler_xyz, from_matrix, rotation};
use serde::{Deserialize, Serialize};
use soup::prelude::*;
use utoipa::{IntoParams, OpenApi, ToSchema};

use crate::api::protocol::{DaemonStatus, MotorControlMode};
use crate::api::sdk;
use crate::control::imu::ImuData;
use crate::control::motors::Motors;

#[derive(OpenApi)]
#[openapi(
    info(
        title = "Reachy Mini REST API",
        description = "HTTP and WebSocket API exposed by the Reachy Mini daemon."
    ),
    paths(
        get_daemon_status,
        get_motor_status,
        set_motor_mode,
        get_full_state,
        get_imu,
        get_doa
    )
)]
struct ApiDoc;

/// FastAPI's error body.
#[derive(Serialize, ToSchema)]
pub struct HttpError {
    detail: &'static str,
}

#[derive(Serialize, ToSchema)]
struct MotorStatus {
    mode: MotorControlMode,
}

#[derive(Serialize, ToSchema)]
struct ModeChanged {
    status: String,
}

/// Position in meters, orientation in radians.
#[allow(clippy::upper_case_acronyms)]
#[derive(Serialize, Deserialize, ToSchema)]
#[serde(default)]
#[derive(Default)]
pub struct XYZRPYPose {
    x: f64,
    y: f64,
    z: f64,
    roll: f64,
    pitch: f64,
    yaw: f64,
}

/// The 4x4 transform, row-major, translation in meters.
#[derive(Serialize, Deserialize, ToSchema)]
pub struct Matrix4x4Pose {
    #[schema(min_items = 16, max_items = 16)]
    m: [f64; 16],
}

/// models.AnyPose. Matrix first: an XYZRPY pose has only defaults, so it
/// would take any object.
#[allow(clippy::upper_case_acronyms)]
#[derive(Serialize, Deserialize, ToSchema)]
#[serde(untagged)]
pub enum AnyPose {
    Matrix(Matrix4x4Pose),
    XYZRPY(XYZRPYPose),
}

impl AnyPose {
    /// to_pose_array.
    pub fn matrix(&self) -> Pose {
        match self {
            AnyPose::Matrix(p) => p.m,
            AnyPose::XYZRPY(p) => compose(&from_euler_xyz(p.roll, p.pitch, p.yaw), [p.x, p.y, p.z]),
        }
    }
}

/// models.FullState: every field is sent, null when not asked for.
#[derive(Serialize, ToSchema, Default)]
struct FullState {
    control_mode: Option<MotorControlMode>,
    head_pose: Option<AnyPose>,
    head_joints: Option<Vec<f64>>,
    body_yaw: Option<f64>,
    antennas_position: Option<Vec<f64>>,
    timestamp: Option<String>,
    /// Placo only: always null here.
    passive_joints: Option<Vec<f64>>,
    /// Not read yet (phase 5): always null.
    #[schema(value_type = Option<Object>)]
    doa: Option<()>,
    /// With `with_imu`, null without an IMU.
    imu: Option<ImuData>,
}

/// routers/state.get_full_state's flags. The target_* ones are accepted and
/// ignored: FullState has no field for them, in Python either.
#[derive(IntoParams)]
#[into_params(parameter_in = Query)]
struct FullStateQuery {
    #[param(default = true)]
    with_control_mode: bool,
    #[param(default = true)]
    with_head_pose: bool,
    #[param(default = false)]
    with_head_joints: bool,
    #[param(default = true)]
    with_body_yaw: bool,
    #[param(default = true)]
    with_antenna_positions: bool,
    #[param(default = false)]
    use_pose_matrix: bool,
    #[param(default = false)]
    with_imu: bool,
}

impl FullStateQuery {
    fn parse(q: &HashMap<String, String>) -> Self {
        // FastAPI's bool parsing.
        let flag = |name: &str, default: bool| match q.get(name).map(|v| v.to_ascii_lowercase()) {
            Some(v) => matches!(v.as_str(), "true" | "1" | "yes" | "on"),
            None => default,
        };
        FullStateQuery {
            with_control_mode: flag("with_control_mode", true),
            with_head_pose: flag("with_head_pose", true),
            with_head_joints: flag("with_head_joints", false),
            with_body_yaw: flag("with_body_yaw", true),
            with_antenna_positions: flag("with_antenna_positions", true),
            use_pose_matrix: flag("use_pose_matrix", false),
            with_imu: flag("with_imu", false),
        }
    }
}

pub fn reply(msg: &soup::ServerMessage, status: u32, body: &impl Serialize) {
    msg.set_status(status, None);
    msg.set_response(
        Some("application/json"),
        soup::MemoryUse::Copy,
        &serde_json::to_vec(body).expect("plain data"),
    );
}

pub fn error(msg: &soup::ServerMessage, status: u32, detail: &'static str) {
    reply(msg, status, &HttpError { detail })
}

/// Adds a handler for `method` on `path` (and below: soup matches prefixes);
/// `f` gets the request path.
pub fn route(
    server: &soup::Server,
    method: &'static str,
    path: &str,
    f: impl Fn(&soup::ServerMessage, &str) + 'static,
) {
    server.add_handler(Some(path), move |_, msg, path, _| {
        if msg.method().as_deref() != Some(method) {
            return error(msg, 405, "Method Not Allowed");
        }
        f(msg, path)
    });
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

/// models.as_any_pose.
fn as_any_pose(pose: &[f64], matrix: bool) -> AnyPose {
    if matrix {
        return AnyPose::Matrix(Matrix4x4Pose {
            m: pose[..16].try_into().unwrap(),
        });
    }
    let [roll, pitch, yaw] = from_matrix(rotation(pose))
        .map(|r| as_euler_xyz(&r))
        .unwrap_or([0.0; 3]);
    AnyPose::XYZRPY(XYZRPYPose {
        x: pose[3],
        y: pose[7],
        z: pose[11],
        roll,
        pitch,
        yaw,
    })
}

/// Get the current status of the daemon.
#[utoipa::path(get, path = "/api/daemon/status", responses((status = 200, body = DaemonStatus)))]
fn get_daemon_status(motors: &Motors, wireless: bool) -> DaemonStatus {
    sdk::daemon_status(motors, wireless)
}

/// Get the current status of the motors.
#[utoipa::path(get, path = "/api/motors/status", responses((status = 200, body = MotorStatus)))]
fn get_motor_status(motors: &Motors) -> MotorStatus {
    MotorStatus {
        mode: motors.mode(),
    }
}

/// Set the motor control mode.
#[utoipa::path(
    post,
    path = "/api/motors/set_mode/{mode}",
    params(("mode" = MotorControlMode, Path)),
    responses(
        (status = 200, body = ModeChanged),
        (status = 400, body = HttpError, description = "gravity_compensation needs Placo"),
        (status = 422, body = HttpError, description = "Unknown mode"),
    )
)]
fn set_motor_mode(msg: &soup::ServerMessage, motors: &Motors, mode: &str) {
    match serde_json::from_value(mode.into()) {
        Ok(MotorControlMode::GravityCompensation) => error(
            msg,
            400,
            "Gravity compensation is only supported with the Placo kinematics engine.",
        ),
        Ok(m) => {
            motors.set_torque(m == MotorControlMode::Enabled, None);
            let status = format!("motors changed to {mode} mode");
            reply(msg, 200, &ModeChanged { status })
        }
        Err(_) => error(
            msg,
            422,
            "mode must be enabled, disabled or gravity_compensation",
        ),
    }
}

/// Get the full robot state, with optional fields.
#[utoipa::path(get, path = "/api/state/full", params(FullStateQuery), responses((status = 200, body = FullState)))]
fn get_full_state(motors: &Motors, q: &FullStateQuery) -> FullState {
    let (joints, pose) = motors.measured();
    let mut s = FullState {
        control_mode: q.with_control_mode.then(|| motors.mode()),
        timestamp: glib::DateTime::now_utc()
            .and_then(|t| t.format_iso8601())
            .map(|t| t.to_string())
            .ok(),
        imu: q.with_imu.then(crate::control::imu::latest).flatten(),
        ..Default::default()
    };
    if !joints.is_empty() && !pose.is_empty() {
        s.head_pose = q
            .with_head_pose
            .then(|| as_any_pose(&pose, q.use_pose_matrix));
        s.head_joints = q.with_head_joints.then(|| joints[..7].to_vec());
        s.body_yaw = q.with_body_yaw.then_some(joints[0]);
        s.antennas_position = q.with_antenna_positions.then(|| joints[7..9].to_vec());
    }
    s
}

/// The latest IMU reading (m/s², rad/s, w-first quaternion, °C); null
/// without an IMU or when the reading is stale.
#[utoipa::path(get, path = "/api/state/imu", responses((status = 200, body = Option<ImuData>)))]
fn get_imu() -> Option<ImuData> {
    crate::control::imu::latest()
}

/// The microphone array's direction of arrival; null until read (phase 5).
#[utoipa::path(get, path = "/api/state/doa", responses((status = 200, body = Option<Object>)))]
fn get_doa() -> Option<()> {
    None
}

/// FastAPI's /docs page: Swagger UI from the CDN, on our spec.
const DOCS: &str = r##"<!DOCTYPE html>
<html><head><title>Reachy Mini REST API</title>
<link rel="stylesheet" href="https://cdn.jsdelivr.net/npm/swagger-ui-dist@5/swagger-ui.css">
</head><body><div id="swagger-ui"></div>
<script src="https://cdn.jsdelivr.net/npm/swagger-ui-dist@5/swagger-ui-bundle.js"></script>
<script>SwaggerUIBundle({url: "/openapi.json", dom_id: "#swagger-ui"})</script>
</body></html>"##;

/// Adds the routes to `server`.
pub fn register(server: &soup::Server, motors: Rc<Motors>, wireless: bool) {
    let get = |path: &str, f: Box<dyn Fn(&soup::ServerMessage)>| {
        route(server, "GET", path, move |msg, _| f(msg));
    };
    let spec = ApiDoc::openapi()
        .merge_from(crate::control::moves::MoveApi::openapi())
        .merge_from(crate::api::sounds::SoundApi::openapi())
        .merge_from(crate::api::volume::VolumeApi::openapi())
        .to_json()
        .expect("plain data");
    get(
        "/openapi.json",
        Box::new(move |msg| {
            msg.set_status(200, None);
            msg.set_response(
                Some("application/json"),
                soup::MemoryUse::Copy,
                spec.as_bytes(),
            );
        }),
    );
    get(
        "/docs",
        Box::new(|msg| {
            msg.set_status(200, None);
            msg.set_response(Some("text/html"), soup::MemoryUse::Static, DOCS.as_bytes());
        }),
    );
    let m = motors.clone();
    get(
        "/api/daemon/status",
        Box::new(move |msg| reply(msg, 200, &get_daemon_status(&m, wireless))),
    );
    let m = motors.clone();
    get(
        "/api/motors/status",
        Box::new(move |msg| reply(msg, 200, &get_motor_status(&m))),
    );
    let m = motors.clone();
    get(
        "/api/state/full",
        Box::new(move |msg| {
            let q = FullStateQuery::parse(&query(msg));
            reply(msg, 200, &get_full_state(&m, &q))
        }),
    );
    get(
        "/api/state/imu",
        Box::new(|msg| reply(msg, 200, &get_imu())),
    );
    get(
        "/api/state/doa",
        Box::new(|msg| reply(msg, 200, &get_doa())),
    );

    let m = motors.clone();
    route(server, "POST", "/api/motors/set_mode", move |msg, path| {
        set_motor_mode(msg, &m, path.rsplit('/').next().unwrap_or_default())
    });

    server.add_websocket_handler(
        Some("/api/state/ws/full"),
        None,
        &[],
        move |_, msg, _, conn| {
            let raw = query(msg);
            let hz: f64 = raw
                .get("frequency")
                .and_then(|f| f.parse().ok())
                .unwrap_or(10.0);
            let q = FullStateQuery::parse(&raw);
            let (conn, m) = (conn.clone(), motors.clone());
            glib::timeout_add_local(
                Duration::from_secs_f64(1.0 / hz.clamp(0.1, 100.0)),
                move || {
                    if conn.state() != soup::WebsocketState::Open {
                        return glib::ControlFlow::Break;
                    }
                    let state = serde_json::to_string(&get_full_state(&m, &q)).expect("plain data");
                    conn.send_text(&state);
                    glib::ControlFlow::Continue
                },
            );
        },
    );
}
