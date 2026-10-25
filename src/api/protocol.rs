// SPDX-License-Identifier: Apache-2.0

//! The wire contract of `/ws/sdk` and the WebRTC data channel, from
//! reachy_mini's io/protocol.py: what the SDKs send, and what the daemon
//! sends back. tests/fixtures/sdk_commands.jsonl is the Python SDK's own
//! output (tests/compat/capture_sdk_commands.py); every line must parse.

use serde::{Deserialize, Serialize};
use serde_json::Value;
use utoipa::ToSchema;

/// The reachy_mini release whose API this daemon serves, as `version` in
/// daemon_status, get_version and the mDNS record. Clients gate features on
/// it (the mobile app needs 1.10.0 to talk), so it's the API's version, not
/// this crate's; bump it with the contract.
pub const API_VERSION: &str = "1.12.0";

/// io.protocol.MotorControlMode.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize, ToSchema)]
#[serde(rename_all = "snake_case")]
pub enum MotorControlMode {
    Enabled,
    Disabled,
    /// Placo only: refused by this daemon.
    GravityCompensation,
}

/// io.protocol.RobotBackendStatus.
#[derive(Serialize, ToSchema)]
pub struct RobotBackendStatus {
    pub ready: bool,
    pub motor_control_mode: MotorControlMode,
    pub last_alive: Option<f64>,
    #[schema(value_type = Object)]
    pub control_loop_stats: Value,
    pub error: Option<String>,
}

/// io.protocol.DaemonStatus, also sent on /ws/sdk at 1 Hz.
#[derive(Serialize, ToSchema)]
pub struct DaemonStatus {
    /// Always `daemon_status`.
    #[serde(rename = "type")]
    pub kind: String,
    pub robot_name: String,
    /// Always `running` here: the API comes up with the motor pipeline.
    pub state: String,
    pub wireless_version: bool,
    pub desktop_app_daemon: bool,
    pub simulation_enabled: bool,
    pub mockup_sim_enabled: bool,
    pub no_media: bool,
    pub media_released: bool,
    pub camera_specs_name: String,
    pub backend_status: RobotBackendStatus,
    pub error: Option<String>,
    pub version: String,
    /// The robot's LAN address: where remote SDKs find the WebRTC signalling.
    pub wlan_ip: Option<String>,
    /// The audio board's hashed serial (utils/hardware_id.py).
    pub hardware_id: Option<String>,
    /// The face head tracking last saw: the SDK's get_tracked_face.
    #[schema(value_type = Object)]
    pub face_target: Value,
}

/// io.protocol.AnyMessage, as the Python SDK uses it.
#[derive(Debug, Deserialize)]
#[serde(tag = "type", rename_all = "snake_case")]
pub enum Message {
    SetTarget {
        head: Vec<f64>,
    },
    SetFullTarget {
        head: Option<Vec<f64>>,
        antennas: Option<Vec<f64>>,
        body_yaw: Option<f64>,
    },
    SetBodyYaw {
        body_yaw: f64,
    },
    SetAntennas {
        antennas: Vec<f64>,
    },
    SetHeadJoints,
    SetTorque {
        on: bool,
        ids: Option<Vec<String>>,
    },
    SetGravityCompensation,
    SetAutomaticBodyYaw {
        enabled: bool,
    },
    SetSpeechOffsets {
        offsets: Vec<f64>,
    },
    SetWobbling {
        enabled: bool,
    },
    SetHeadTracking {
        enabled: bool,
        #[serde(default = "one")]
        weight: f64,
    },
    GetTrackedFace,
    StartRecording,
    StopRecording,
    AppendRecord,
    /// TaskRequest: the SDK's goto_target. PlayMoveTaskRequest isn't sent
    /// by any SDK (Python's /ws/sdk only logs it), so it fails to parse.
    Task {
        uuid: String,
        req: GotoTask,
    },
    // The JS SDK's, over the data channel: each gets a reply.
    GotoTarget {
        head: Option<Vec<f64>>,
        antennas: Option<Vec<f64>>,
        #[serde(default = "half_second")]
        duration: f64,
        body_yaw: Option<f64>,
    },
    WakeUp,
    GotoSleep,
    PlaySound {
        file: String,
    },
    /// initial_goto_duration is ignored: a far first frame always glides.
    PlayRecordedMove {
        move_name: String,
        dataset_name: Option<String>,
    },
    StopMove,
    PreloadDataset {
        dataset_name: String,
    },
    ClearIncomingAudio,
    SetMotorMode {
        mode: String,
    },
    GetState,
    GetVersion,
    GetRobotName,
    SetRobotName {
        name: String,
    },
    GetHardwareId,
    GetFirstWakeUp,
    SetFirstWakeUp {
        #[serde(default = "yes")]
        is_completed: bool,
    },
    GetVolume,
    SetVolume {
        #[serde(deserialize_with = "percent")]
        volume: u8,
    },
    GetMicrophoneVolume,
    SetMicrophoneVolume {
        #[serde(deserialize_with = "percent")]
        volume: u8,
    },
    GetTelemetry,
    SetTelemetry {
        enabled: bool,
    },
    GetImu,
    SubscribeLogs,
    UnsubscribeLogs,
    SubscribePose,
    UnsubscribePose,
}

/// 0-100, else the command fails to parse (Python's ge/le).
fn percent<'de, D: serde::Deserializer<'de>>(d: D) -> Result<u8, D::Error> {
    let v = u8::deserialize(d)?;
    if v > 100 {
        return Err(serde::de::Error::custom(format!("volume {v} is over 100")));
    }
    Ok(v)
}

fn one() -> f64 {
    1.0
}

fn yes() -> bool {
    true
}

fn half_second() -> f64 {
    0.5
}

/// io.protocol.GotoTaskRequest; a missing part keeps the measured one.
#[derive(Debug, Deserialize)]
pub struct GotoTask {
    pub head: Option<Vec<f64>>,
    pub antennas: Option<Vec<f64>>,
    pub duration: f64,
    pub method: Interpolation,
    pub body_yaw: Option<f64>,
}

/// utils.interpolation.InterpolationTechnique.
#[derive(Clone, Copy, Debug, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Interpolation {
    Linear,
    #[serde(rename = "minjerk")]
    MinJerk,
    EaseInOut,
    Cartoon,
}

impl Interpolation {
    /// reachygoto's `method` nick.
    pub fn nick(self) -> &'static str {
        match self {
            Interpolation::Linear => "linear",
            Interpolation::MinJerk => "minjerk",
            Interpolation::EaseInOut => "ease-in-out",
            Interpolation::Cartoon => "cartoon",
        }
    }
}

/// Server messages of io.protocol.AnyServerMsg the daemon sends so far
/// (daemon_status is built in sdk.rs: mostly constants).
#[derive(Serialize)]
#[serde(tag = "type", rename_all = "snake_case")]
pub enum ServerMsg<'a> {
    JointPositions {
        head_joint_positions: &'a [f64],
        antennas_joint_positions: &'a [f64],
    },
    HeadPose {
        head_pose: Vec<&'a [f64]>,
    },
    TaskProgress {
        uuid: &'a str,
        finished: bool,
        error: Option<&'a str>,
        timestamp: String,
    },
    RecordedData {
        data: Vec<Value>,
    },
}

impl ServerMsg<'_> {
    pub fn json(&self) -> String {
        serde_json::to_string(self).expect("plain data")
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_everything_the_python_sdk_sends() {
        let lines = include_str!("../../tests/fixtures/sdk_commands.jsonl");
        let mut types = std::collections::BTreeSet::new();
        for line in lines.lines() {
            let msg: Message = serde_json::from_str(line).unwrap_or_else(|e| panic!("{e}: {line}"));
            types.insert(
                format!("{msg:?}")
                    .split([' ', '{'])
                    .next()
                    .unwrap()
                    .to_owned(),
            );
        }
        // Every variant shows up in what the SDK sends.
        assert_eq!(types.len(), 15, "{types:?}");
    }

    #[test]
    fn volumes_over_100_are_refused() {
        let parse = |v: u32| {
            serde_json::from_str::<Message>(&format!(r#"{{"type": "set_volume", "volume": {v}}}"#))
        };
        assert!(matches!(parse(100), Ok(Message::SetVolume { volume: 100 })));
        assert!(parse(101).is_err());
        assert!(parse(300).is_err());
    }
}
