// SPDX-License-Identifier: Apache-2.0

//! Daemon-side head tracking (Backend.enable_head_tracking and the
//! FaceTracker thread): a branch of the media pipeline, built with it on the
//! camera's small second stream, behind a valve that tracking opens.
//!
//! ```text
//! camera src_0 (ISP, 320x180 YUY2) ! queue ! valve ! videorate 10 fps ! v4l2convert ! RGB
//!   ! queue ! onnxinference (YuNet) ! yunettensordec ! reachyfacetrack ! intersink -> motor pipeline: intersrc ! reachymix.aim
//! appsrc (measured pose, from the motor pipeline's pose tap) -> reachyfacetrack.pose
//! intersrc "doa" (doa.rs) ! valve -> reachyfacetrack.sound: speech leads the head until a face is seen
//! ```
//!
//! Closed, the valve drops frames before any work: tracking costs nothing
//! until enabled. Opening it flushes reachyfacetrack first, so each session
//! starts over, as Python's new FaceTracker. reachyfacetrack posts the face
//! it sees on every frame: get_tracked_face and `face_target`. Inference
//! needs `onnxinference`: on the Wireless that's Debian's plugin behind
//! reachy_mini_gst's ORT shim, with an XNNPACK ONNX Runtime on one thread
//! (ARCHITECTURE.md). Without it the branch isn't built and tracking answers
//! `unavailable`, as Python's does without a camera; the camera is unaffected.

use std::cell::{Cell, RefCell};
use std::path::PathBuf;
use std::sync::Mutex;

use gst::prelude::*;
use serde_json::{Value, json};

use crate::control::motors::make;

/// scripts/yunet_gst_model.py's copy of YuNet 2026may for 320x180 frames.
const MODEL: &[u8] = include_bytes!("../../models/yunet_gst_320x180.onnx");
/// The tracker's frame size (the camera's second stream, the model's input)
/// and the daemon's detection rate.
pub const WIDTH: i32 = 320;
pub const HEIGHT: i32 = 180;
const DETECT_FPS: i32 = 10;

/// The intersink/intersrc name the aim crosses pipelines by.
pub const AIM: &str = "tracking-aim";

/// The pose feed, pushed from the motor pipeline's thread.
static POSE: Mutex<Option<gst_app::AppSrc>> = Mutex::new(None);

#[derive(Clone)]
struct Branch {
    valve: gst::Element,
    /// The direction of arrival into reachyfacetrack, open while tracking.
    sound: gst::Element,
    mix: gst::Element,
}

thread_local! {
    static BRANCH: RefCell<Option<Branch>> = const { RefCell::new(None) };
    static ACTIVE: Cell<bool> = const { Cell::new(false) };
    static FACE: RefCell<Value> = RefCell::new(no_face());
}

/// FaceTarget(): nothing seen.
fn no_face() -> Value {
    json!({"detected": false, "x": null, "y": null, "roll": null, "ts": null})
}

/// The latest FaceTarget, for get_tracked_face and the state snapshot.
pub fn face() -> Value {
    FACE.with_borrow(Value::clone)
}

/// The motor pipeline's measured pose (19 values), to the tracker. Any thread.
pub fn feed_pose(values: &[f64]) {
    if let Some(src) = &*POSE.lock().unwrap() {
        let bytes: Vec<u8> = values.iter().flat_map(|v| v.to_le_bytes()).collect();
        let _ = src.push_buffer(gst::Buffer::from_mut_slice(bytes));
    }
}

/// A reachyfacetrack-face message: the FaceTarget, `ts` on the monotonic
/// clock like Python's time.monotonic() (the system clock is CLOCK_MONOTONIC).
pub fn on_face(s: &gst::StructureRef, base_time: gst::ClockTime) {
    // A message still queued when tracking stopped would bring the face back.
    if !ACTIVE.get() {
        return;
    }
    let detected = s.get::<bool>("detected").unwrap_or(false);
    let ts = s
        .get::<gst::ClockTime>("captured")
        .map(|c| (c + base_time).seconds_f64())
        .ok();
    let field = |k| s.get::<f64>(k).ok();
    FACE.set(json!({
        "detected": detected,
        "x": field("x"),
        "y": field("y"),
        "roll": field("roll"),
        "ts": ts,
    }));
}

/// The model, written once where onnxinference can read it.
fn model_path() -> std::io::Result<PathBuf> {
    let path = glib::user_runtime_dir().join("reachy-mini-daemon-yunet-320x180.onnx");
    if std::fs::metadata(&path).map(|m| m.len()).ok() != Some(MODEL.len() as u64) {
        std::fs::write(&path, MODEL)?;
    }
    Ok(path)
}

/// The branch's head: a closed valve, then the detection rate.
fn gate() -> (gst::Element, gst::Element) {
    let valve = make("valve", "tracking_gate");
    valve.set_property("drop", true);
    let rate = make("videorate", "tracking_rate");
    rate.set_property("drop-only", true);
    rate.set_property("max-rate", DETECT_FPS);
    // Else, opened after a flush, it paces from the segment start (0) and
    // passes every frame until it catches up with the camera's timestamps.
    rate.set_property("skip-to-first", true);
    (valve, rate)
}

/// Starts the branch over: reachyfacetrack forgets its face and aim, and
/// pushes nothing until it sees one (its 50 Hz tick runs without frames).
/// Flushed from the branch's head; a flush clears the segment, so the head
/// sends the camera's sticky events (stream-start, caps, segment) again.
fn reset(valve: &gst::Element) {
    let head = valve.static_pad("src").unwrap();
    head.push_event(gst::event::FlushStart::new());
    head.push_event(gst::event::FlushStop::new(false));
    valve
        .static_pad("sink")
        .unwrap()
        .sticky_events_foreach(|e| {
            head.push_event(e.clone());
            std::ops::ControlFlow::Continue(gst::EventForeachAction::Keep)
        });
}

/// Opens the valve on a fresh start: no face, no aim from the last session.
fn open(valve: &gst::Element) {
    reset(valve);
    valve.set_property("drop", false);
}

/// The tracking branch, closed, with a ghost `sink` for 320x180 frames; it
/// feeds `mix`'s tracking aim. Err when it can't track (no onnxinference).
/// Main loop, while the media pipeline is built.
pub fn build(mock: bool, mix: &gst::Element) -> Result<gst::Bin, glib::BoolError> {
    let onnx = gst::ElementFactory::make("onnxinference")
        .name("yunet")
        .build()?;
    let model = model_path().map_err(|e| glib::bool_error!("model: {e}"))?;
    onnx.set_property("model-file", model.to_string_lossy().as_ref());
    onnx.set_property_from_str("input-image-format", "chw");

    let leaky = |name| {
        let q = make("queue", name);
        q.set_property_from_str("leaky", "downstream");
        q.set_property("max-size-buffers", 1u32);
        q
    };
    let (valve, rate) = gate();
    // The ISP's second output is YUV only; the ISP converts too.
    let convert = make(
        if mock { "videoconvert" } else { "v4l2convert" },
        "tracking_rgb",
    );
    let caps = make("capsfilter", "tracking_caps");
    caps.set_property(
        "caps",
        gst::Caps::builder("video/x-raw")
            .field("format", "RGB")
            .field("width", WIDTH)
            .field("height", HEIGHT)
            .build(),
    );
    let video = [
        valve.clone(),
        rate,
        convert,
        caps,
        leaky("tracking_latest"),
        onnx,
        make("yunettensordec", "faces"),
    ];
    let track = make("reachyfacetrack", "track");
    let doa = make("intersrc", "doa");
    doa.set_property("producer-name", crate::media::doa::DOA);
    let sound = make("valve", "sound_gate");
    sound.set_property("drop", true);
    let aim = make("intersink", "aim");
    aim.set_property("producer-name", AIM);
    // Applied on arrival, as the tick samples it.
    aim.set_property("sync", false);
    let pose = gst_app::AppSrc::builder()
        .name("measured_pose")
        .caps(&gst::Caps::new_empty_simple(gstreachymini::TARGET_CAPS))
        .is_live(true)
        .format(gst::Format::Time)
        // Stamped on arrival: within a few ms of the read.
        .do_timestamp(true)
        .build();
    // Late poses are worth nothing: keep the newest few.
    pose.set_property("max-buffers", 4u64);
    pose.set_property_from_str("leaky-type", "downstream");

    let bin = gst::Bin::with_name("tracking");
    bin.add_many(&video)?;
    bin.add_many([&track, &aim, pose.upcast_ref(), &doa, &sound])?;
    gst::Element::link_many(&video)?;
    video[6].link_pads(Some("src"), &track, Some("sink"))?;
    pose.link_pads(Some("src"), &track, Some("pose"))?;
    doa.link(&sound)?;
    sound.link_pads(Some("src"), &track, Some("sound"))?;
    track.link(&aim)?;
    bin.add_pad(&gst::GhostPad::with_target(
        &valve.static_pad("sink").unwrap(),
    )?)?;
    *POSE.lock().unwrap() = Some(pose);
    BRANCH.set(Some(Branch {
        valve,
        sound,
        mix: mix.clone(),
    }));
    Ok(bin)
}

/// enable_head_tracking / disable_head_tracking. False if it can't track
/// (no camera, no onnxinference). Weight 0 pauses, as Python's.
pub fn set(enabled: bool, weight: f64) -> bool {
    let weight = weight.clamp(0.0, 1.0);
    let Some(b) = BRANCH.with_borrow(Clone::clone) else {
        return !enabled || weight == 0.0;
    };
    if !enabled || weight == 0.0 {
        close(&b);
        return true;
    }
    if !ACTIVE.get() {
        open(&b.valve);
        // reachyfacetrack ticks on while closed, so the mixer still holds
        // its last aim: cleared after the flush, which stops those ticks.
        b.mix
            .set_property("tracking-aim", gst::Array::new(std::iter::empty::<f64>()));
        b.sound.set_property("drop", false);
        ACTIVE.set(true);
        eprintln!("tracking: on, weight {weight}");
    }
    b.mix.set_property("tracking-weight", weight);
    true
}

fn close(b: &Branch) {
    b.valve.set_property("drop", true);
    // Else reachyfacetrack aims on at 50 Hz, into the mixer, for nothing.
    reset(&b.valve);
    b.mix.set_property("tracking-weight", 0.0);
    b.mix
        .set_property("tracking-aim", gst::Array::new(std::iter::empty::<f64>()));
    FACE.set(no_face());
    b.sound.set_property("drop", true);
    if ACTIVE.replace(false) {
        eprintln!("tracking: off");
    }
}

/// The media pipeline went down (release, exit): the branch with it.
pub fn forget() {
    *POSE.lock().unwrap() = None;
    if let Some(b) = BRANCH.take() {
        close(&b);
    }
}

#[cfg(test)]
mod tests {
    #[test]
    fn faces_carry_python_s_fields() {
        gst::init().unwrap();
        let seen = gst::Structure::builder("reachyfacetrack-face")
            .field("detected", true)
            .field("x", 0.25)
            .field("y", -0.5)
            .field("roll", 0.1)
            .field("captured", gst::ClockTime::from_mseconds(1500))
            .build();
        super::on_face(&seen, gst::ClockTime::from_seconds(100));
        assert_eq!(super::face()["detected"], false, "closed: ignored");
        super::ACTIVE.set(true);
        super::on_face(&seen, gst::ClockTime::from_seconds(100));
        assert_eq!(
            super::face(),
            serde_json::json!({"detected": true, "x": 0.25, "y": -0.5, "roll": 0.1, "ts": 101.5})
        );
        let lost = gst::Structure::builder("reachyfacetrack-face")
            .field("detected", false)
            .field("captured", gst::ClockTime::ZERO)
            .build();
        super::on_face(&lost, gst::ClockTime::from_seconds(100));
        assert_eq!(super::face()["x"], serde_json::Value::Null);
        assert_eq!(super::face()["detected"], false);
    }

    /// Reopened, the gate still paces at 10 fps and frames come with a
    /// segment (both broke on the robot's second opening).
    #[test]
    fn a_reopened_gate_paces_like_the_first() {
        use gst::prelude::*;
        use std::sync::Arc;
        use std::sync::atomic::{AtomicUsize, Ordering};
        use std::time::Duration;

        gst::init().unwrap();
        let pipeline = gst::Pipeline::new();
        let src = gst::ElementFactory::make("videotestsrc")
            .property("is-live", true)
            .build()
            .unwrap();
        let caps = gst::ElementFactory::make("capsfilter")
            .property(
                "caps",
                gst::Caps::builder("video/x-raw")
                    .field("width", 64)
                    .field("height", 36)
                    .field("framerate", gst::Fraction::new(30, 1))
                    .build(),
            )
            .build()
            .unwrap();
        let (valve, rate) = super::gate();
        let sink = gst::ElementFactory::make("fakesink")
            .property("sync", false)
            .build()
            .unwrap();
        let chain = [&src, &caps, &valve, &rate, &sink];
        pipeline.add_many(chain).unwrap();
        gst::Element::link_many(chain).unwrap();
        let frames = Arc::new(AtomicUsize::new(0));
        let counted = frames.clone();
        sink.static_pad("sink")
            .unwrap()
            .add_probe(gst::PadProbeType::BUFFER, move |_, _| {
                counted.fetch_add(1, Ordering::Relaxed);
                gst::PadProbeReturn::Ok
            });
        pipeline.set_state(gst::State::Playing).unwrap();

        let session = || {
            super::open(&valve);
            frames.store(0, Ordering::Relaxed);
            std::thread::sleep(Duration::from_secs(1));
            valve.set_property("drop", true);
            frames.load(Ordering::Relaxed)
        };
        std::thread::sleep(Duration::from_millis(500));
        let first = session();
        std::thread::sleep(Duration::from_secs(2));
        let second = session();
        let segment = sink
            .static_pad("sink")
            .unwrap()
            .sticky_event::<gst::event::Segment>(0);
        pipeline.set_state(gst::State::Null).unwrap();
        assert!((7..=13).contains(&first), "first opening: {first} frames/s");
        assert!(
            (7..=13).contains(&second),
            "second opening: {second} frames/s"
        );
        assert!(segment.is_some(), "frames without a segment");
    }

    #[test]
    fn without_a_branch_it_answers_unavailable() {
        assert!(!super::set(true, 1.0));
        assert!(super::set(true, 0.0), "weight 0 pauses: fine");
        assert!(super::set(false, 1.0));
    }
}
