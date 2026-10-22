// SPDX-License-Identifier: Apache-2.0

//! The daemon's media (media_server.py's sender pipeline): the camera to
//! local apps over a unix socket (the SDK's LOCAL backend, face tracking),
//! and camera + mic to remote ones over WebRTC (the SDK's webrtcsrc).
//!
//! ```text
//! libcamerasrc ! YUY2 1280x720 30 fps ! tee ─┬ queue ! videorate max-rate=10
//!                                            │   ! unixfdsink /tmp/reachymini_camera_socket
//!                                            └ queue ! webrtcsink (H264, signalling :8443)
//! alsasrc reachymini_audio_src ! queue ──────────────── webrtcsink (Opus)
//! ```
//!
//! On the mock bus test sources stand in for the camera and the mic.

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

/// The media pipeline, owned for the routes that lend it out and take it back.
pub struct Media {
    sender: RefCell<Option<Sender>>,
    mock: bool,
}

impl Media {
    /// Starts the camera; without one the daemon runs with no media.
    pub fn start(mock: bool) -> Rc<Media> {
        let media = Rc::new(Media {
            sender: RefCell::default(),
            mock,
        });
        if let Err(e) = media.open() {
            eprintln!("media: not started: {e}");
        }
        media
    }

    /// With WebRTC if it starts, else the camera socket alone: a missing
    /// plugin, mic or busy :8443 must not take the local camera with it.
    fn open(&self) -> Result<(), glib::BoolError> {
        let sender = Sender::start(self.mock, true).or_else(|e| {
            eprintln!("media: no WebRTC ({e}), camera socket only");
            Sender::start(self.mock, false)
        })?;
        crate::graph::add("media", &sender.pipeline);
        *self.sender.borrow_mut() = Some(sender);
        Ok(())
    }

    /// Daemon.release_media: frees the camera for an app. Idempotent.
    pub fn release(&self) {
        if self.sender.take().is_some() {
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
        self.sender.take();
    }
}

/// daemon/utils.py's CAMERA_SOCKET_PATH.
pub const SOCKET: &str = "/tmp/reachymini_camera_socket";
/// camera_constants.ReachyMiniWirelessCamSpecs.name, for daemon_status.
pub const SPECS_NAME: &str = "wireless";
/// media_server.IPC_FPS.
const IPC_FPS: i32 = 10;
/// media_server.TX_OPUS_FEC_LOSS_PERC: Opus FEC sized for this loss.
const OPUS_LOSS_PERCENT: i32 = 20;

/// media_server's sender pipeline: camera and mic, to local apps and WebRTC.
pub struct Sender {
    pub pipeline: gst::Pipeline,
    _watch: gst::bus::BusWatchGuard,
}

fn caps(format: &str) -> gst::Caps {
    // ReachyMiniWirelessCamSpecs.default_resolution.
    gst::Caps::builder("video/x-raw")
        .field("format", format)
        .field("width", 1280i32)
        .field("height", 720i32)
        .field("framerate", gst::Fraction::new(30, 1))
        .build()
}

fn filter(name: &str, caps: gst::Caps) -> gst::Element {
    let f = make("capsfilter", name);
    f.set_property("caps", caps);
    f
}

/// webrtcsink with media_server's settings: its own signalling server on
/// :8443 (where the SDK's webrtcsrc looks for `name=reachymini`), Opus with
/// in-band FEC for each consumer.
fn webrtcsink(mock: bool) -> Result<gst::Element, glib::BoolError> {
    // From gst-plugins-rs: found only when GST_PLUGIN_PATH points at it.
    let sink = gst::ElementFactory::make("webrtcsink")
        .name("webrtc")
        .build()?;
    sink.set_property(
        "meta",
        gst::Structure::builder("meta")
            .field("name", "reachymini")
            .build(),
    );
    sink.set_property("run-signalling-server", true);
    if !mock {
        // The Pi's v4l2h264enc, rather than a software VP8/VP9 encoder.
        sink.set_property("video-caps", gst::Caps::new_empty_simple("video/x-h264"));
    }
    sink.connect("encoder-setup", false, |args| {
        let encoder = args[3].get::<gst::Element>().ok()?;
        if encoder.factory().is_some_and(|f| f.name() == "opusenc") {
            encoder.set_property("inband-fec", true);
            encoder.set_property("packet-loss-percentage", OPUS_LOSS_PERCENT);
        }
        // Keep webrtcsink's own setup (its congestion-controlled bitrate).
        Some(false.to_value())
    });
    Ok(sink)
}

impl Sender {
    /// The robot's camera and mic, or test sources with `mock`; with
    /// `webrtc` they also go to webrtcsink.
    pub fn start(mock: bool, webrtc: bool) -> Result<Sender, glib::BoolError> {
        let pipeline = gst::Pipeline::with_name("media");
        // One timeline with the other pipelines (ARCHITECTURE.md).
        pipeline.use_clock(Some(&gst::SystemClock::obtain()));

        // Camera, split to the IPC socket and WebRTC.
        let (camera, camera_caps) = if mock {
            let src = make("videotestsrc", "camera_src");
            src.set_property("is-live", true);
            src.set_property_from_str("pattern", "ball");
            (src, filter("camera_caps", caps("I420")))
        } else {
            let mut yuy2 = caps("YUY2");
            yuy2.make_mut().set("colorimetry", "bt709");
            (
                make("libcamerasrc", "camera_src"),
                filter("camera_caps", yuy2),
            )
        };
        let tee = make("tee", "camera_tee");
        let ipc_queue = make("queue", "ipc_queue");
        let rate = make("videorate", "ipc_rate");
        rate.set_property("drop-only", true);
        rate.set_property("max-rate", IPC_FPS);
        let ipc = make("unixfdsink", "ipc");
        // A socket left by a crashed daemon would make unixfdsink fail.
        let _ = std::fs::remove_file(SOCKET);
        ipc.set_property("socket-path", SOCKET);
        ipc.set_property("async", false);
        pipeline.add_many([&camera, &camera_caps, &tee, &ipc_queue, &rate, &ipc])?;
        gst::Element::link_many([&camera, &camera_caps, &tee])?;
        let mut ipc_chain = vec![&tee, &ipc_queue, &rate];
        // unixfdsink needs fd memory. libcamerasrc's dmabufs are; behind the
        // tee the mock's system memory needs media_server's fix: block the
        // allocation query, then convert (a format change, not passthrough)
        // into buffers from unixfdsink's own allocator.
        let mock_fix;
        if mock {
            let identity = make("identity", "ipc_identity");
            identity.set_property("drop-allocation", true);
            let yuy2 = gst::Caps::builder("video/x-raw")
                .field("format", "YUY2")
                .build();
            mock_fix = [
                identity,
                make("videoconvert", "ipc_convert"),
                filter("ipc_caps", yuy2),
            ];
            pipeline.add_many(&mock_fix)?;
            ipc_chain.extend(&mock_fix);
        }
        ipc_chain.push(&ipc);
        gst::Element::link_many(ipc_chain)?;
        if webrtc {
            Self::add_webrtc(&pipeline, &tee, mock)?;
        }

        let watch = pipeline
            .bus()
            .unwrap()
            .add_watch_local(|_, msg| {
                match msg.view() {
                    gst::MessageView::Error(e) => {
                        eprintln!("media: {} ({:?})", e.error(), e.debug())
                    }
                    gst::MessageView::Warning(w) => eprintln!("media: {}", w.error()),
                    _ => (),
                }
                glib::ControlFlow::Continue
            })
            .expect("bus watch");
        if pipeline.set_state(gst::State::Playing).is_err() {
            // Free the devices it opened (libcamera) for the fallback.
            let _ = pipeline.set_state(gst::State::Null);
            return Err(glib::bool_error!("media pipeline won't start"));
        }
        RUNNING.store(true, Ordering::Relaxed);
        Ok(Sender {
            pipeline,
            _watch: watch,
        })
    }
}

impl Sender {
    /// The WebRTC branch: the camera tee's second branch and the mic, into
    /// webrtcsink. Errs when an element is missing (no plugin, no mic).
    fn add_webrtc(
        pipeline: &gst::Pipeline,
        tee: &gst::Element,
        mock: bool,
    ) -> Result<(), glib::BoolError> {
        let webrtc = webrtcsink(mock)?;
        let video_queue = make("queue", "webrtc_video_queue");
        pipeline.add_many([&webrtc, &video_queue])?;
        gst::Element::link_many([tee, &video_queue])?;
        let video_pad = webrtc.request_pad_simple("video_%u").unwrap();
        video_queue
            .static_pad("src")
            .unwrap()
            .link(&video_pad)
            .map_err(|e| glib::bool_error!("{e:?}"))?;

        // Mic: the ReSpeaker's dsnoop device (XMOS does the echo cancelling).
        let mic = if mock {
            let src = gst::ElementFactory::make("audiotestsrc")
                .name("mic")
                .build()?;
            src.set_property("is-live", true);
            src.set_property("volume", 0.1f64);
            src
        } else {
            let src = gst::ElementFactory::make("alsasrc").name("mic").build()?;
            src.set_property("device", "reachymini_audio_src");
            src
        };
        let audio_queue = make("queue", "webrtc_audio_queue");
        pipeline.add_many([&mic, &audio_queue])?;
        mic.link(&audio_queue)?;
        let audio_pad = webrtc.request_pad_simple("audio_%u").unwrap();
        audio_queue
            .static_pad("src")
            .unwrap()
            .link(&audio_pad)
            .map_err(|e| glib::bool_error!("{e:?}"))?;

        Ok(())
    }
}

impl Drop for Sender {
    fn drop(&mut self) {
        RUNNING.store(false, Ordering::Relaxed);
        let _ = self.pipeline.set_state(gst::State::Null);
        let _ = std::fs::remove_file(SOCKET);
    }
}
