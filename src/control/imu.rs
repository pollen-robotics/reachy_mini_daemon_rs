// SPDX-License-Identifier: Apache-2.0

//! The Wireless's IMU (robot/backend.py's BMI088 reads): its own pipeline on
//! the shared clock, `reachyimusrc ! reachymadgwick ! appsink`, at 50 Hz.
//! Broadcast as `imu_data` on /ws/sdk (the SDK's `mini.imu`), and served by
//! get_imu, /api/state/imu and the state snapshot while fresh.

use std::cell::RefCell;
use std::time::{Duration, Instant};

use gst::prelude::*;
use serde::Serialize;
use serde_json::{Value, json};
use utoipa::ToSchema;

use crate::control::motors::{make, tap};

/// IMU_CACHE_FRESH_S: older, the reading is reported as absent.
const FRESH: Duration = Duration::from_millis(500);

/// io.protocol.ImuData.
#[derive(Clone, Serialize, ToSchema)]
pub struct ImuData {
    /// m/s².
    pub accelerometer: [f64; 3],
    /// rad/s.
    pub gyroscope: [f64; 3],
    /// w first.
    pub quaternion: [f64; 4],
    /// °C.
    pub temperature: f64,
}

impl ImuData {
    /// From reachymadgwick's 11 values: accel, gyro, temperature, quaternion.
    fn from_values(v: &[f64]) -> Option<ImuData> {
        let v: &[f64; 11] = v.try_into().ok()?;
        Some(ImuData {
            accelerometer: [v[0], v[1], v[2]],
            gyroscope: [v[3], v[4], v[5]],
            temperature: v[6],
            quaternion: [v[7], v[8], v[9], v[10]],
        })
    }
}

thread_local! {
    static LATEST: RefCell<Option<(ImuData, Instant)>> = const { RefCell::new(None) };
}

/// The latest reading, if fresh. Main loop.
pub fn latest() -> Option<ImuData> {
    LATEST.with_borrow(|l| {
        l.as_ref()
            .filter(|(_, at)| at.elapsed() <= FRESH)
            .map(|(d, _)| d.clone())
    })
}

/// The latest reading as JSON, null without one.
pub fn latest_json() -> Value {
    latest().map_or(Value::Null, |d| json!(d))
}

/// On the main loop, from the appsink's thread.
fn publish(data: ImuData) {
    let mut msg = json!(data);
    msg["type"] = "imu_data".into();
    crate::api::sdk::broadcast(&msg.to_string());
    LATEST.set(Some((data, Instant::now())));
}

/// The IMU pipeline, playing; None without an IMU (no /dev/i2c-4). Set it
/// to Null before gst::deinit.
pub fn start() -> Option<gst::Pipeline> {
    let pipeline = gst::Pipeline::with_name("imu");
    // One timeline with the other pipelines (ARCHITECTURE.md).
    pipeline.use_clock(Some(&gst::SystemClock::obtain()));
    let sink = tap(
        "imu",
        Box::new(|v| {
            if let Some(data) = ImuData::from_values(v) {
                glib::MainContext::default().invoke(move || publish(data));
            }
        }),
    );
    let chain = [
        make("reachyimusrc", "bmi088"),
        make("reachymadgwick", "orientation"),
        sink,
    ];
    pipeline.add_many(&chain).unwrap();
    gst::Element::link_many(&chain).unwrap();
    // Read warnings come from the streaming thread: stderr straight away.
    pipeline.bus().unwrap().set_sync_handler(|_, msg| {
        match msg.view() {
            gst::MessageView::Error(e) => eprintln!("imu: {} ({:?})", e.error(), e.debug()),
            gst::MessageView::Warning(w) => eprintln!("imu: {}", w.error()),
            _ => (),
        }
        gst::BusSyncReply::Drop
    });
    if pipeline.set_state(gst::State::Playing).is_err() {
        let _ = pipeline.set_state(gst::State::Null);
        eprintln!("imu: none");
        return None;
    }
    crate::graph::add("imu", &pipeline);
    Some(pipeline)
}

#[cfg(test)]
mod tests {
    #[test]
    fn readings_map_to_the_protocol() {
        let v: Vec<f64> = (0..11).map(f64::from).collect();
        let d = super::ImuData::from_values(&v).unwrap();
        assert_eq!(
            serde_json::to_value(d).unwrap(),
            serde_json::json!({
                "accelerometer": [0.0, 1.0, 2.0],
                "gyroscope": [3.0, 4.0, 5.0],
                "quaternion": [7.0, 8.0, 9.0, 10.0],
                "temperature": 6.0,
            })
        );
        assert!(super::ImuData::from_values(&v[..7]).is_none());
    }
}
