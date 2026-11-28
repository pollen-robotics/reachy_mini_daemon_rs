// SPDX-License-Identifier: Apache-2.0

//! The motor pipeline: the daemon's control loop as GStreamer elements.
//!
//! ```text
//! reachyminisrc ─ tee ─┬─ appsink joints                 → joint_positions
//!                      └─ reachyfk ─ tee ─┬─ appsink pose → head_pose
//!                                         ├─ reachymix.pose
//!                                         └─ intersink "pose" → tracking (reachyfacetrack.pose)
//! reachymix ─ tee ─┬─ reachyik ─ reachyminisink
//!                   └─ valve ─ appsink record    → recorded_data (record.rs)
//! ```
//!
//! The REST routes read the latest measurement from the taps' last sample.

use std::cell::{Cell, RefCell};
use std::rc::Rc;

use gst::prelude::*;

use crate::api::protocol::MotorControlMode;
use crate::control::record::Recorder;
use crate::media::speaker::Speaker;

/// Called from the source's streaming thread with each sample's values.
pub type OnSample = Box<dyn Fn(&[f64]) + Send + Sync>;

/// What to do once a move has played.
pub type OnEnd = Box<dyn FnOnce(&Rc<Motors>)>;

/// One goto of a move, from where the previous one ended.
#[derive(Clone)]
pub struct Leg {
    pub head: [f64; 16],
    pub body_yaw: f64,
    pub antennas: [f64; 2],
    /// Seconds; 0: 20 ms per magic-mm of pose distance (wake_up's rule).
    pub duration: f64,
    /// reachygoto's `method` nick.
    pub method: &'static str,
}

pub struct Motors {
    pub pipeline: gst::Pipeline,
    pub recorder: Recorder,
    pub speaker: Speaker,
    mix: gst::Element,
    sink: gst::Element,
    joints: gst::Element,
    pose: gst::Element,
    /// The move feeding the mixer, and what to do when it ends.
    running: RefCell<Option<(gst::Bin, OnEnd)>>,
    /// The running move was cut short by stop().
    stopped: Cell<bool>,
    /// The running move's sound, which stop() silences with it.
    sound: RefCell<Option<gst::Pipeline>>,
}

/// One timeline (ARCHITECTURE.md): the system clock and the daemon's base
/// time, so running times agree across pipelines, and a timestamp crossing
/// an inter link means the same on both sides.
pub fn on_timeline(pipeline: &gst::Pipeline) {
    static BASE: std::sync::OnceLock<gst::ClockTime> = std::sync::OnceLock::new();
    let clock = gst::SystemClock::obtain();
    let base = *BASE.get_or_init(|| clock.time());
    pipeline.use_clock(Some(&clock));
    pipeline.set_start_time(gst::ClockTime::NONE);
    pipeline.set_base_time(base);
}

pub fn make(factory: &str, name: &str) -> gst::Element {
    gst::ElementFactory::make(factory)
        .name(name)
        .build()
        .unwrap_or_else(|e| panic!("element {factory}: {e}"))
}

/// The f64 values a target or joints buffer carries.
fn values(buffer: &gst::BufferRef) -> Vec<f64> {
    let Ok(map) = buffer.map_readable() else {
        return Vec::new();
    };
    map.as_chunks::<8>()
        .0
        .iter()
        .map(|c| f64::from_le_bytes(*c))
        .collect()
}

/// An appsink handing each sample's values to `f`, and keeping the last one
/// (`last-sample`). It never prerolls: the tee feeding two taps from one
/// thread would block in the first one waiting for the other, which never
/// gets the buffer.
pub fn tap(name: &str, f: OnSample) -> gst::Element {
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
                    f(&values(sample.buffer().ok_or(gst::FlowError::Error)?));
                    Ok(gst::FlowSuccess::Ok)
                })
                .build(),
        )
        .build();
    sink.set_property("enable-last-sample", true);
    sink.upcast()
}

/// The values of a tap's last sample; empty before the first one.
fn last(tap: &gst::Element) -> Vec<f64> {
    tap.property::<Option<gst::Sample>>("last-sample")
        .and_then(|s| s.buffer().map(values))
        .unwrap_or_default()
}

impl Motors {
    /// The pipeline on `port`, motors left as they are (torque off at boot,
    /// like the Python daemon without --wake-up-on-start).
    pub fn new(port: &str, speaker: Speaker, on_joints: OnSample, on_pose: OnSample) -> Motors {
        let positions = make("reachyminisrc", "positions");
        positions.set_property("serial-port", port);
        let joints_tee = make("tee", "joints_tee");
        let joints = tap("joints", on_joints);
        let fk = make("reachyfk", "fk");
        let pose_tee = make("tee", "pose_tee");
        let pose = tap("pose", on_pose);
        // The measured pose for the tracker, stamped with its read time.
        let to_tracking = make("intersink", "pose_to_tracking");
        to_tracking.set_property("producer-name", crate::media::tracking::POSE);
        to_tracking.set_property("sync", false);
        let mix = make("reachymix", "mix");
        // The tracker's aim, from the media pipeline whenever it runs.
        let aim = make("intersrc", "tracking_aim");
        aim.set_property("producer-name", crate::media::tracking::AIM);
        let commanded = make("tee", "commanded");
        let ik = make("reachyik", "ik");
        let sink = make("reachyminisink", "motors");
        sink.set_property("serial-port", port);
        sink.set_property("sync", false);
        sink.set_property_from_str("mode", "disabled");

        let pipeline = gst::Pipeline::with_name("motor");
        on_timeline(&pipeline);
        pipeline
            .add_many([
                &positions,
                &joints_tee,
                &joints,
                &fk,
                &pose_tee,
                &pose,
                &to_tracking,
                &mix,
                &aim,
                &commanded,
                &ik,
                &sink,
            ])
            .unwrap();
        gst::Element::link_many([&positions, &joints_tee, &joints]).unwrap();
        gst::Element::link_many([&joints_tee, &fk, &pose_tee, &pose]).unwrap();
        pose_tee.link_pads(None, &mix, Some("pose")).unwrap();
        pose_tee.link(&to_tracking).unwrap();
        aim.link_pads(None, &mix, Some("aim")).unwrap();
        gst::Element::link_many([&mix, &commanded, &ik, &sink]).unwrap();
        let recorder = Recorder::new(&pipeline, &commanded);
        crate::media::speaker::attach(&pipeline, &mix);
        Motors {
            pipeline,
            recorder,
            speaker,
            mix,
            sink,
            joints,
            pose,
            running: RefCell::default(),
            stopped: Cell::default(),
            sound: RefCell::default(),
        }
    }

    /// A move runs: new ones are refused.
    pub fn busy(&self) -> bool {
        self.running.borrow().is_some()
    }

    /// Plays `legs` one after the other from `start` (head, body yaw,
    /// antennas, 19 values), then the recorded move `json` (RecordedMove
    /// JSON) if any; `on_end` runs on the main loop once all is played. The
    /// first leg starts at clock time `at`, else as soon as it arrives.
    /// Legs are reachygotos, the recorded move `giostreamsrc !
    /// reachymoveparse ! reachyinterp`, joined by concat.
    pub fn play(
        &self,
        start: &[f64],
        legs: &[Leg],
        json: Option<glib::Bytes>,
        at: Option<gst::ClockTime>,
        on_end: OnEnd,
    ) {
        let array = |v: &[f64]| gst::Array::new(v.iter().copied());
        let bin = gst::Bin::with_name("move");
        let concat = make("concat", "legs");
        bin.add(&concat).unwrap();
        let (mut head, mut body_yaw, mut antennas) = (&start[..16], start[16], &start[17..19]);
        for (i, leg) in legs.iter().enumerate() {
            let goto = make("reachygoto", &format!("leg{i}"));
            goto.set_property("start-head", array(head));
            goto.set_property("start-body-yaw", body_yaw);
            goto.set_property("start-antennas", array(antennas));
            goto.set_property("head", array(&leg.head));
            goto.set_property("body-yaw", leg.body_yaw);
            goto.set_property("antennas", array(&leg.antennas));
            goto.set_property("duration", leg.duration);
            goto.set_property_from_str("method", leg.method);
            bin.add(&goto).unwrap();
            goto.link(&concat).unwrap();
            (head, body_yaw, antennas) = (&leg.head, leg.body_yaw, &leg.antennas);
        }
        if let Some(json) = json {
            let src = make("giostreamsrc", "recorded");
            src.set_property("stream", soup::gio::MemoryInputStream::from_bytes(&json));
            let parse = make("reachymoveparse", "parse");
            let interp = make("reachyinterp", "interp");
            bin.add_many([&src, &parse, &interp]).unwrap();
            gst::Element::link_many([&src, &parse, &interp, &concat]).unwrap();
        }
        self.feed(bin, &concat, at, on_end);
    }

    /// Links `bin`'s targets out of `last` to the mixer's move pad, paced on
    /// the clock from clock time `at`, else from the first buffer (move
    /// timestamps start at 0).
    fn feed(&self, bin: gst::Bin, last: &gst::Element, at: Option<gst::ClockTime>, on_end: OnEnd) {
        let sync = make("clocksync", "pace");
        match at {
            // The first buffer's running time is 0: release it at `at`.
            Some(at) => {
                let base = self.pipeline.base_time().unwrap_or_default();
                sync.set_property("ts-offset", at.saturating_sub(base).nseconds() as i64);
            }
            None => sync.set_property("sync-to-first", true),
        }
        bin.add(&sync).unwrap();
        last.link(&sync).unwrap();
        let src = gst::GhostPad::with_target(&sync.static_pad("src").unwrap()).unwrap();
        bin.add_pad(&src).unwrap();
        self.pipeline.add(&bin).unwrap();
        src.link(&self.mix.static_pad("move").unwrap()).unwrap();
        bin.sync_state_with_parent().unwrap();
        *self.running.borrow_mut() = Some((bin, on_end));
        self.stopped.set(false);
        // The last move's sound, if still kept, isn't this one's.
        self.sound.take();
        // The diagram with the move bin, once its caps are negotiated.
        let (pipeline, sounds) = (self.pipeline.clone(), self.speaker.sounds());
        glib::timeout_add_local_once(std::time::Duration::from_millis(300), move || {
            crate::graph::dump(&pipeline, &sounds());
        });
    }

    /// stop_move: cuts the running move where it is. reachymix holds its last
    /// value and posts move-ended (reason "unlinked"), which ends it as usual.
    /// False if no move runs.
    pub fn stop(&self) -> bool {
        let Some(bin) = self.running.borrow().as_ref().map(|(b, _)| b.clone()) else {
            return false;
        };
        self.stopped.set(true);
        self.stop_move_sound();
        // Stopped first: an unlinked source pushing would error the pipeline.
        let _ = bin.set_state(gst::State::Null);
        if let Some(src) = bin.static_pad("src") {
            let _ = src.unlink(&self.mix.static_pad("move").unwrap());
        }
        true
    }

    /// The sound playing with the move just started.
    pub fn set_move_sound(&self, sound: gst::Pipeline) {
        *self.sound.borrow_mut() = Some(sound);
    }

    /// Stops the sound of the move that ran last, if any.
    pub fn stop_move_sound(&self) {
        if let Some(sound) = self.sound.take() {
            self.speaker.stop_one(&sound);
        }
    }

    /// The move that just ended was stopped, not played out.
    pub fn stopped(&self) -> bool {
        self.stopped.get()
    }

    /// On reachymix-move-ended: drops the finished move, returns what to run.
    pub fn move_ended(&self) -> Option<OnEnd> {
        let (bin, on_end) = self.running.take()?;
        // The sound stays known to on_end, which may stop it (uploads do).
        let _ = bin.set_state(gst::State::Null);
        let _ = self.pipeline.remove(&bin);
        Some(on_end)
    }

    /// The 9 present joints (body yaw, stewart 1..6, antennas) and the
    /// measured target (head 4x4 row-major, body yaw, antennas); empty before
    /// the first read.
    pub fn measured(&self) -> (Vec<f64>, Vec<f64>) {
        (last(&self.joints), last(&self.pose))
    }

    /// The target (head 4x4 row-major, body yaw, antennas; the running move's
    /// while one runs) and the 9 goals last sent to the motors; each empty
    /// before the first.
    pub fn targets(&self) -> (Vec<f64>, Vec<f64>) {
        let doubles = |name| -> Vec<f64> {
            self.mix
                .property::<gst::Array>(name)
                .iter()
                .filter_map(|v| v.get().ok())
                .collect()
        };
        let head = doubles("head");
        let target = if head.len() == 16 {
            let mut t = head;
            t.push(self.mix.property("body-yaw"));
            t.extend(doubles("antennas"));
            t
        } else {
            Vec::new()
        };
        (target, last(&self.sink))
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

    /// set_motor_control_mode(Enabled) from any state (reset_to_init): even
    /// when already enabled, so motors an app turned off one by one come back
    /// too, goals pinned to the present pose.
    pub fn enable_all(&self) {
        self.mix.set_property("pin", true);
        self.sink.set_property_from_str("mode", "enabled");
    }

    /// set_wobbling: sounds and clients' audio sway the head; off, the
    /// offsets back to zero, as Python's.
    pub fn set_wobbling(&self, enabled: bool) {
        self.mix.set_property("wobble", enabled);
        if !enabled {
            self.set_speech_offsets(vec![0.0; 6]);
        }
    }

    /// set_automatic_body_yaw: off, the body stays at the target's yaw.
    pub fn set_automatic_body_yaw(&self, enabled: bool) {
        if let Some(ik) = self.pipeline.by_name("ik") {
            ik.set_property("automatic-body-yaw", enabled);
        }
    }

    /// The mixer, for what feeds it from other threads (the tracker's aim).
    pub fn mixer(&self) -> gst::Element {
        self.mix.clone()
    }

    /// The motor control mode in effect, as io.protocol.MotorControlMode.
    pub fn mode(&self) -> MotorControlMode {
        match self.sink.property_value("mode").serialize().as_deref() {
            Ok("enabled") => MotorControlMode::Enabled,
            _ => MotorControlMode::Disabled,
        }
    }
}
