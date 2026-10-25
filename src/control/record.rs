// SPDX-License-Identifier: Apache-2.0

//! start_recording / stop_recording: what the mixer commanded meanwhile, one
//! record per tick, set_target's, moves' and offsets' alike. A branch off
//! the mixer's output, `tee ! valve ! appsink`, the valve open only while
//! recording. Records keep the SDK's format (reachy_mini.py set_target):
//! `time` (epoch s), `head` (4x4), `antennas`, `body_yaw`.

use std::sync::{Arc, Mutex};
use std::time::{SystemTime, UNIX_EPOCH};

use gst::prelude::*;
use serde_json::{Value, json};

use crate::control::motors::{make, tap};

pub struct Recorder {
    valve: gst::Element,
    records: Arc<Mutex<Vec<Value>>>,
}

/// One mixer output (head 16, body yaw, antennas) as an SDK record.
fn record(target: &[f64]) -> Option<Value> {
    let head: Vec<&[f64]> = target.get(..16)?.chunks(4).collect();
    let time = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .ok()?
        .as_secs_f64();
    Some(json!({
        "time": time,
        "head": head,
        "antennas": target.get(17..19)?,
        "body_yaw": target[16],
    }))
}

impl Recorder {
    /// Adds the branch to `pipeline`, fed by `tee`, closed.
    pub fn new(pipeline: &gst::Pipeline, tee: &gst::Element) -> Recorder {
        let records = Arc::new(Mutex::new(Vec::new()));
        let valve = make("valve", "record_gate");
        valve.set_property("drop", true);
        let keep = records.clone();
        let sink = tap(
            "record",
            Box::new(move |target| {
                if let Some(r) = record(target) {
                    keep.lock().unwrap().push(r);
                }
            }),
        );
        pipeline.add_many([&valve, &sink]).unwrap();
        gst::Element::link_many([tee, &valve, &sink]).unwrap();
        Recorder { valve, records }
    }

    pub fn start(&self) {
        self.records.lock().unwrap().clear();
        self.valve.set_property("drop", false);
    }

    pub fn recording(&self) -> bool {
        !self.valve.property::<bool>("drop")
    }

    /// Closes the valve and hands over what it let through.
    pub fn stop(&self) -> Vec<Value> {
        self.valve.set_property("drop", true);
        std::mem::take(&mut *self.records.lock().unwrap())
    }
}

#[cfg(test)]
mod tests {
    #[test]
    fn records_in_the_sdk_format() {
        let mut target = [0.0; 19];
        target[..16].copy_from_slice(&gstreachymini::pose::IDENTITY);
        target[16..].copy_from_slice(&[0.1, -0.2, 0.2]);
        let r = super::record(&target).unwrap();
        assert_eq!(r["head"][3], serde_json::json!([0.0, 0.0, 0.0, 1.0]));
        assert_eq!(r["antennas"], serde_json::json!([-0.2, 0.2]));
        assert_eq!(r["body_yaw"], 0.1);
        assert!(r["time"].as_f64().unwrap() > 1.7e9);
    }
}
