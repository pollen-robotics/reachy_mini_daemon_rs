// SPDX-License-Identifier: Apache-2.0

//! The camera for local apps (media_server.py's IPC branch): raw frames on a
//! unix socket the SDK's LOCAL backend and the face tracker read.
//!
//! ```text
//! libcamerasrc ! YUY2 1280x720 30 fps ! queue ! videorate max-rate=10
//!   ! unixfdsink socket-path=/tmp/reachymini_camera_socket
//! ```
//!
//! On the mock bus a test pattern stands in for the camera, converted by a
//! videoconvert: unixfdsink needs fd-backed buffers, which libcamerasrc's
//! dmabufs are and videotestsrc's aren't.

use std::sync::atomic::{AtomicBool, Ordering};

use gst::prelude::*;

use crate::motors::make;

static RUNNING: AtomicBool = AtomicBool::new(false);

/// The camera streams: apps may use media (daemon_status' no_media).
pub fn running() -> bool {
    RUNNING.load(Ordering::Relaxed)
}

/// daemon/utils.py's CAMERA_SOCKET_PATH.
pub const SOCKET: &str = "/tmp/reachymini_camera_socket";
/// camera_constants.ReachyMiniWirelessCamSpecs.name, for daemon_status.
pub const SPECS_NAME: &str = "wireless";
/// media_server.IPC_FPS.
const IPC_FPS: i32 = 10;

pub struct Camera {
    pub pipeline: gst::Pipeline,
    _watch: gst::bus::BusWatchGuard,
}

impl Camera {
    /// Streams the robot's camera, or a test pattern with `mock`, to SOCKET.
    pub fn start(mock: bool) -> Result<Camera, glib::BoolError> {
        let pipeline = gst::Pipeline::with_name("camera");
        // One timeline with the other pipelines (ARCHITECTURE.md).
        pipeline.use_clock(Some(&gst::SystemClock::obtain()));
        // ReachyMiniWirelessCamSpecs.default_resolution, YUY2 as media_server.
        let caps = gst::Caps::builder("video/x-raw")
            .field("format", "YUY2")
            .field("width", 1280i32)
            .field("height", 720i32)
            .field("framerate", gst::Fraction::new(30, 1))
            .field("colorimetry", "bt709")
            .field("interlace-mode", "progressive")
            .build();
        let mut chain = Vec::new();
        if mock {
            let src = make("videotestsrc", "camera_src");
            src.set_property("is-live", true);
            src.set_property_from_str("pattern", "ball");
            let convert = make("videoconvert", "camera_convert");
            chain.extend([src, convert]);
        } else {
            chain.push(make("libcamerasrc", "camera_src"));
        }
        let filter = make("capsfilter", "camera_caps");
        filter.set_property("caps", caps);
        let queue = make("queue", "ipc_queue");
        let rate = make("videorate", "ipc_rate");
        rate.set_property("drop-only", true);
        rate.set_property("max-rate", IPC_FPS);
        let sink = make("unixfdsink", "ipc");
        // A socket left by a crashed daemon would make unixfdsink fail.
        let _ = std::fs::remove_file(SOCKET);
        sink.set_property("socket-path", SOCKET);
        sink.set_property("async", false);
        chain.extend([filter, queue, rate, sink]);
        pipeline.add_many(&chain)?;
        gst::Element::link_many(&chain)?;

        let watch = pipeline
            .bus()
            .unwrap()
            .add_watch_local(|_, msg| {
                match msg.view() {
                    gst::MessageView::Error(e) => {
                        eprintln!("camera: {} ({:?})", e.error(), e.debug())
                    }
                    gst::MessageView::Warning(w) => eprintln!("camera: {}", w.error()),
                    _ => (),
                }
                glib::ControlFlow::Continue
            })
            .expect("bus watch");
        pipeline
            .set_state(gst::State::Playing)
            .map_err(|_| glib::bool_error!("camera pipeline won't start"))?;
        RUNNING.store(true, Ordering::Relaxed);
        Ok(Camera {
            pipeline,
            _watch: watch,
        })
    }
}

impl Drop for Camera {
    fn drop(&mut self) {
        RUNNING.store(false, Ordering::Relaxed);
        let _ = self.pipeline.set_state(gst::State::Null);
        let _ = std::fs::remove_file(SOCKET);
    }
}
