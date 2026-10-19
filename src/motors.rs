// SPDX-License-Identifier: Apache-2.0

//! The motor pipeline: the daemon's control loop as GStreamer elements.
//!
//! ```text
//! reachyminisrc ─ tee ─┬─ appsink joints                 → joint_positions
//!                      └─ reachyfk ─ tee ─┬─ appsink pose → head_pose
//!                                         └─ reachymix.pose
//! reachymix ─ reachyik ─ reachyminisink
//! ```

use std::cell::RefCell;
use std::sync::{Arc, Mutex};

use gst::prelude::*;

use crate::protocol::{GotoTask, MotorControlMode};

/// Called from the source's streaming thread with each sample's values.
type OnSample = Box<dyn Fn(&[f64]) + Send + Sync>;

/// The latest measured state, for the REST routes.
#[derive(Default)]
struct Latest {
    joints: Vec<f64>,
    pose: Vec<f64>,
}

pub struct Motors {
    pub pipeline: gst::Pipeline,
    mix: gst::Element,
    sink: gst::Element,
    latest: Arc<Mutex<Latest>>,
    /// The move feeding the mixer, and the SDK task waiting for its end.
    running: RefCell<Option<(gst::Bin, Option<String>)>>,
}

fn make(factory: &str, name: &str) -> gst::Element {
    gst::ElementFactory::make(factory)
        .name(name)
        .build()
        .unwrap_or_else(|e| panic!("element {factory}: {e}"))
}

/// An appsink keeping only the newest sample, handing its values to `f`.
/// It never prerolls: the tee feeding two taps from one thread would block
/// in the first one waiting for the other, which never gets the buffer.
fn tap(name: &str, f: OnSample) -> gst::Element {
    let sink = gst_app::AppSink::builder()
        .name(name)
        .sync(false)
        .async_(false)
        .max_buffers(1)
        .drop(true)
        .callbacks(
            gst_app::AppSinkCallbacks::builder()
                .new_sample(move |s| {
                    let sample = s.pull_sample().map_err(|_| gst::FlowError::Eos)?;
                    let buffer = sample.buffer().ok_or(gst::FlowError::Error)?;
                    let map = buffer.map_readable().map_err(|_| gst::FlowError::Error)?;
                    let values: Vec<f64> = map
                        .as_chunks::<8>()
                        .0
                        .iter()
                        .map(|c| f64::from_le_bytes(*c))
                        .collect();
                    f(&values);
                    Ok(gst::FlowSuccess::Ok)
                })
                .build(),
        )
        .build();
    sink.upcast()
}

impl Motors {
    /// The pipeline on `port`, motors left as they are (torque off at boot,
    /// like the Python daemon without --wake-up-on-start).
    pub fn new(port: &str, on_joints: OnSample, on_pose: OnSample) -> Motors {
        let latest = Arc::new(Mutex::new(Latest::default()));
        let keep = latest.clone();
        let on_joints: OnSample = Box::new(move |j| {
            keep.lock().unwrap().joints = j.to_vec();
            on_joints(j)
        });
        let keep = latest.clone();
        let on_pose: OnSample = Box::new(move |p| {
            keep.lock().unwrap().pose = p.to_vec();
            on_pose(p)
        });
        let positions = make("reachyminisrc", "positions");
        positions.set_property("serial-port", port);
        let joints_tee = make("tee", "joints_tee");
        let joints = tap("joints", on_joints);
        let fk = make("reachyfk", "fk");
        let pose_tee = make("tee", "pose_tee");
        let pose = tap("pose", on_pose);
        let mix = make("reachymix", "mix");
        let ik = make("reachyik", "ik");
        let sink = make("reachyminisink", "motors");
        sink.set_property("serial-port", port);
        sink.set_property("sync", false);
        sink.set_property_from_str("mode", "disabled");

        let pipeline = gst::Pipeline::with_name("motor");
        pipeline
            .add_many([
                &positions,
                &joints_tee,
                &joints,
                &fk,
                &pose_tee,
                &pose,
                &mix,
                &ik,
                &sink,
            ])
            .unwrap();
        gst::Element::link_many([&positions, &joints_tee, &joints]).unwrap();
        gst::Element::link_many([&joints_tee, &fk, &pose_tee, &pose]).unwrap();
        pose_tee.link_pads(None, &mix, Some("pose")).unwrap();
        gst::Element::link_many([&mix, &ik, &sink]).unwrap();
        Motors {
            pipeline,
            mix,
            sink,
            latest,
            running: RefCell::default(),
        }
    }

    /// goto_target (GotoMove) from the measured state. Ok(false) when there
    /// is nothing to play: a move already runs (Python ignores the request)
    /// or the duration isn't positive (Python's loop never runs).
    pub fn goto(&self, g: &GotoTask, task: Option<String>) -> Result<bool, String> {
        if self.running.borrow().is_some() || g.duration <= 0.0 {
            return Ok(false);
        }
        let (_, start) = self.measured();
        if start.len() < 19 {
            return Err("no measured position yet".into());
        }
        let head = g.head.as_deref().unwrap_or(&start[..16]);
        let antennas = g.antennas.as_deref().unwrap_or(&start[17..19]);
        if head.len() != 16 || antennas.len() != 2 {
            return Err("head must be a 4x4 matrix and antennas 2 angles".into());
        }
        let array = |v: &[f64]| gst::Array::new(v.iter().copied());
        let goto = make("reachygoto", "goto");
        goto.set_property("start-head", array(&start[..16]));
        goto.set_property("start-body-yaw", start[16]);
        goto.set_property("start-antennas", array(&start[17..19]));
        goto.set_property("head", array(head));
        goto.set_property("body-yaw", g.body_yaw.unwrap_or(start[16]));
        goto.set_property("antennas", array(antennas));
        goto.set_property("duration", g.duration);
        goto.set_property_from_str("method", g.method.nick());
        self.play(goto, task);
        Ok(true)
    }

    /// Feeds a move source to the mixer, paced on the clock from its first
    /// buffer (sources start their timestamps at 0).
    fn play(&self, source: gst::Element, task: Option<String>) {
        let sync = make("clocksync", "pace");
        sync.set_property("sync-to-first", true);
        let bin = gst::Bin::with_name("move");
        bin.add_many([&source, &sync]).unwrap();
        source.link(&sync).unwrap();
        let src = gst::GhostPad::with_target(&sync.static_pad("src").unwrap()).unwrap();
        bin.add_pad(&src).unwrap();
        self.pipeline.add(&bin).unwrap();
        src.link(&self.mix.static_pad("move").unwrap()).unwrap();
        bin.sync_state_with_parent().unwrap();
        *self.running.borrow_mut() = Some((bin, task));
    }

    /// On reachymix-move-ended: drops the finished move, returns its task.
    pub fn move_ended(&self) -> Option<String> {
        let (bin, task) = self.running.take()?;
        let _ = bin.set_state(gst::State::Null);
        let _ = self.pipeline.remove(&bin);
        task
    }

    /// The 9 present joints (body yaw, stewart 1..6, antennas) and the
    /// measured target (head 4x4 row-major, body yaw, antennas); empty before
    /// the first read.
    pub fn measured(&self) -> (Vec<f64>, Vec<f64>) {
        let l = self.latest.lock().unwrap();
        (l.joints.clone(), l.pose.clone())
    }

    /// set_target / set_full_target: any subset of the three parts.
    pub fn set_target(
        &self,
        head: Option<Vec<f64>>,
        body_yaw: Option<f64>,
        antennas: Option<Vec<f64>>,
    ) {
        if let Some(head) = head {
            self.mix.set_property("head", gst::Array::new(head));
        }
        if let Some(body_yaw) = body_yaw {
            self.mix.set_property("body-yaw", body_yaw);
        }
        if let Some(antennas) = antennas {
            self.mix.set_property("antennas", gst::Array::new(antennas));
        }
    }

    /// set_speech_offsets: (x, y, z in m, roll, pitch, yaw in rad), world frame.
    pub fn set_speech_offsets(&self, offsets: Vec<f64>) {
        if offsets.len() == 6 {
            self.mix
                .set_property("speech-offsets", gst::Array::new(offsets));
        }
    }

    /// set_torque: per motor with `ids`, else the motor control mode.
    pub fn set_torque(&self, on: bool, ids: Option<Vec<String>>) {
        if let Some(ids) = ids {
            self.sink.emit_by_name::<()>("set-torque-ids", &[&ids, &on]);
            return;
        }
        let mode = if on { "enabled" } else { "disabled" };
        // set_motor_control_mode does nothing when the mode doesn't change.
        if (self.mode() == MotorControlMode::Enabled) == on {
            return;
        }
        if on {
            // enable_motors: hold the present joints, no target until a new one.
            self.mix.set_property("pin", true);
        }
        self.sink.set_property_from_str("mode", mode);
    }

    /// The motor control mode in effect, as io.protocol.MotorControlMode.
    pub fn mode(&self) -> MotorControlMode {
        match self.sink.property_value("mode").serialize().as_deref() {
            Ok("enabled") => MotorControlMode::Enabled,
            _ => MotorControlMode::Disabled,
        }
    }
}
