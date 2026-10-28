// SPDX-License-Identifier: Apache-2.0

//! The mic array's direction of arrival (media/audio_doa.py and Backend's
//! DoA poller): its own pipeline on the shared clock, at 20 Hz.
//!
//! ```text
//! reachydoasrc ! tee ─┬ queue ! appsink             -> /api/state/doa, with_doa, the state's doa
//!                     └ queue ! intersink "doa"     -> tracking: intersrc ! valve ! reachyfacetrack.sound
//! ```
//!
//! While tracking, speech leads the head until a face is seen (tracking.rs).
//! Python polls only while a client asks, at 10 Hz; this reads all the time,
//! twenty small USB control reads a second, which reachyfacetrack needs to
//! tell a word (400 ms of speech) from a tap.

use std::cell::RefCell;
use std::time::{Duration, Instant};

use gst::prelude::*;
use serde::Serialize;
use utoipa::ToSchema;

use crate::control::motors::{make, tap};

/// The intersink/intersrc name the readings reach tracking by.
pub const DOA: &str = "doa";
/// Older, the reading is reported as absent (the source stalled).
const FRESH: Duration = Duration::from_secs(1);

/// protocol.DoaSnapshot: radians, 0 left, pi/2 front, pi right.
#[derive(Clone, Copy, Debug, Serialize, ToSchema)]
pub struct Doa {
    pub angle: f64,
    pub speech_detected: bool,
}

thread_local! {
    static LATEST: RefCell<Option<(Doa, Instant)>> = const { RefCell::new(None) };
}

/// The latest reading, if fresh. Main loop.
pub fn latest() -> Option<Doa> {
    LATEST.with_borrow(|l| l.filter(|(_, at)| at.elapsed() <= FRESH).map(|(d, _)| d))
}

/// The DoA pipeline, playing; None without the mic array. Set it to Null
/// before gst::deinit.
pub fn start() -> Option<gst::Pipeline> {
    let pipeline = gst::Pipeline::with_name("doa");
    // One timeline with the other pipelines (ARCHITECTURE.md).
    pipeline.use_clock(Some(&gst::SystemClock::obtain()));
    let src = make("reachydoasrc", "xvf3800");
    // reachyfacetrack times speech runs (400 ms) on these readings.
    src.set_property("rate", 20u32);
    let tee = make("tee", "doa_split");
    let sink = tap(
        "doa",
        Box::new(|v| {
            if let &[angle, speech] = v {
                let d = Doa {
                    angle,
                    speech_detected: speech > 0.5,
                };
                glib::MainContext::default().invoke(move || {
                    LATEST.set(Some((d, Instant::now())));
                });
            }
        }),
    );
    let to_tracking = make("intersink", "doa_to_tracking");
    to_tracking.set_property("producer-name", DOA);
    to_tracking.set_property("sync", false);
    let (q1, q2) = (make("queue", "doa_state"), make("queue", "doa_tracking"));
    pipeline
        .add_many([&src, &tee, &q1, &sink, &q2, &to_tracking])
        .unwrap();
    gst::Element::link_many([&src, &tee]).unwrap();
    gst::Element::link_many([&tee, &q1, &sink]).unwrap();
    gst::Element::link_many([&tee, &q2, &to_tracking]).unwrap();
    // Read warnings come from the streaming thread: stderr straight away.
    pipeline.bus().unwrap().set_sync_handler(|_, msg| {
        match msg.view() {
            gst::MessageView::Error(e) => eprintln!("doa: {} ({:?})", e.error(), e.debug()),
            gst::MessageView::Warning(w) => eprintln!("doa: {}", w.error()),
            _ => (),
        }
        gst::BusSyncReply::Drop
    });
    if pipeline.set_state(gst::State::Playing).is_err() {
        let _ = pipeline.set_state(gst::State::Null);
        eprintln!("doa: no mic array");
        return None;
    }
    crate::graph::add("doa", &pipeline);
    Some(pipeline)
}
