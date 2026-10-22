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

use std::cell::RefCell;
use std::rc::Rc;
use std::sync::atomic::{AtomicBool, Ordering};

use gst::prelude::*;

use crate::motors::make;

static RUNNING: AtomicBool = AtomicBool::new(false);
static RELEASED: AtomicBool = AtomicBool::new(false);

/// The camera streams.
pub fn running() -> bool {
    RUNNING.load(Ordering::Relaxed)
}

/// Lent to an app (/api/media/release): daemon_status' media_released.
pub fn released() -> bool {
    RELEASED.load(Ordering::Relaxed)
}

/// The daemon has media, streaming or lent (daemon_status' no_media).
pub fn available() -> bool {
    running() || released()
}

/// The camera, owned for the routes that lend it out and take it back.
pub struct Media {
    camera: RefCell<Option<Camera>>,
    mock: bool,
}

impl Media {
    /// Starts the camera; without one the daemon runs with no media.
    pub fn start(mock: bool) -> Rc<Media> {
        let media = Rc::new(Media {
            camera: RefCell::default(),
            mock,
        });
        if let Err(e) = media.open() {
            eprintln!("camera: not started: {e}");
        }
        media
    }

    fn open(&self) -> Result<(), glib::BoolError> {
        let camera = Camera::start(self.mock)?;
        crate::graph::add("camera", &camera.pipeline);
        *self.camera.borrow_mut() = Some(camera);
        Ok(())
    }

    /// Daemon.release_media: frees the camera for an app. Idempotent.
    pub fn release(&self) {
        if self.camera.take().is_some() {
            RELEASED.store(true, Ordering::Relaxed);
        }
    }

    /// Daemon.acquire_media: takes the camera back after a release.
    pub fn acquire(&self) -> Result<(), glib::BoolError> {
        if !released() {
            return Ok(());
        }
        self.open()?;
        RELEASED.store(false, Ordering::Relaxed);
        Ok(())
    }

    /// At exit: gst::deinit waits for every pipeline still running.
    pub fn stop(&self) {
        self.camera.take();
    }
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
