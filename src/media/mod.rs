// SPDX-License-Identifier: Apache-2.0

//! The daemon's media (media_server.py's sender pipeline): the camera to
//! local apps over a unix socket (the SDK's LOCAL backend, face tracking),
//! and camera + mic to remote ones over WebRTC (the SDK's webrtcsrc).
//!
//! ```text
//! libcamerasrc ! YUY2 1280x720 30 fps ! tee ─┬ queue ! videorate max-rate=10
//!                                            │   ! unixfdsink /tmp/reachymini_camera_socket
//!                                            └ queue ! webrtcsink (H264, signalling: reachy-mini-signalling on :8443)
//! alsasrc reachymini_audio_src ! queue ──────────────── webrtcsink (Opus)
//! ```
//!
//! Each consumer also gets the data channels (channel.rs). On the mock bus
//! test sources stand in for the camera and the mic.

pub mod channel;
pub mod doa;
pub mod speaker;
pub mod tracking;
pub mod turn;

use std::cell::RefCell;
use std::collections::HashMap;
use std::rc::Rc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};

use gst::prelude::*;

use crate::control::motors::make;
use crate::media::speaker::Output;

static RUNNING: AtomicBool = AtomicBool::new(false);

thread_local! {
    /// Each client's sway in the motor pipeline's mixer, by peer: its
    /// intersink's name and the link. Main loop.
    static SWAYS: RefCell<HashMap<String, (String, Option<speaker::Sway>)>> = RefCell::default();
}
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
    /// Waiting for the signalling server to come back (camera socket only).
    recovering: std::cell::Cell<bool>,
    mock: bool,
    output: Output,
    /// The motor pipeline's mixer, which head tracking aims.
    mix: gst::Element,
}

impl Media {
    /// Starts the camera; without one the daemon runs with no media.
    pub fn start(mock: bool, output: Output, mix: gst::Element) -> Rc<Media> {
        let media = Rc::new(Media {
            sender: RefCell::default(),
            recovering: Default::default(),
            mock,
            output,
            mix,
        });
        if let Err(e) = media.open() {
            eprintln!("media: not started: {e}");
        }
        media
    }

    /// With WebRTC if it starts, else the camera socket alone: a missing
    /// plugin, mic or busy :8443 must not take the local camera with it.
    fn open(self: &Rc<Self>) -> Result<(), glib::BoolError> {
        let media = Rc::downgrade(self);
        let lost: Lost = Box::new(move || {
            if let Some(m) = media.upgrade() {
                m.signalling_lost()
            }
        });
        let sender =
            Sender::start(self.mock, Some((&self.output, lost)), &self.mix).or_else(|e| {
                eprintln!("media: no WebRTC ({e}), camera socket only");
                Sender::start(self.mock, None, &self.mix)
            })?;
        crate::graph::add("media", &sender.pipeline);
        *self.sender.borrow_mut() = Some(sender);
        Ok(())
    }

    /// webrtcsink lost the signalling server (reachy-mini-signalling, its
    /// own process): the stock signaller doesn't reconnect and errors out.
    /// The camera socket goes on alone until the server answers again, then
    /// WebRTC is rebuilt. Also a daemon started before the server.
    fn signalling_lost(self: &Rc<Self>) {
        if released() || self.recovering.replace(true) {
            return;
        }
        eprintln!("media: no signalling server, camera socket only until it's back");
        self.sender.take();
        match Sender::start(self.mock, None, &self.mix) {
            Ok(sender) => {
                crate::graph::add("media", &sender.pipeline);
                *self.sender.borrow_mut() = Some(sender);
            }
            Err(e) => eprintln!("media: not restarted: {e}"),
        }
        let media = Rc::downgrade(self);
        glib::timeout_add_local(std::time::Duration::from_secs(2), move || {
            let Some(m) = media.upgrade() else {
                return glib::ControlFlow::Break;
            };
            if released() {
                m.recovering.set(false);
                return glib::ControlFlow::Break;
            }
            let addr = std::net::SocketAddr::from(([127, 0, 0, 1], SIGNALLING_PORT));
            if std::net::TcpStream::connect_timeout(&addr, std::time::Duration::from_millis(200))
                .is_err()
            {
                return glib::ControlFlow::Continue;
            }
            eprintln!("media: signalling server back, WebRTC again");
            m.recovering.set(false);
            m.sender.take();
            if let Err(e) = m.open() {
                eprintln!("media: not restarted: {e}");
            }
            glib::ControlFlow::Break
        });
    }

    /// Daemon.release_media: frees the camera for an app. Idempotent.
    pub fn release(&self) {
        if self.sender.take().is_some() {
            RELEASED.store(true, Ordering::Relaxed);
        }
    }

    /// Daemon.acquire_media: takes the camera back after a release.
    pub fn acquire(self: &Rc<Self>) -> Result<(), glib::BoolError> {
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

    /// media_server.clear_incoming_audio (barge-in): drops the client audio
    /// queued for the speaker.
    pub fn clear_incoming_audio(&self) {
        if let Some(sender) = &*self.sender.borrow() {
            for (pipeline, _, _) in sender.incoming.lock().unwrap().values() {
                if let Some(src) = pipeline.by_name("audio_in") {
                    // reset_time=false: buffers keep the shared timeline.
                    src.send_event(gst::event::FlushStart::new());
                    src.send_event(gst::event::FlushStop::new(false));
                }
            }
            // Flushed mid-speech, nothing may follow: a new pad drops the old
            // one's offsets. Pushing a zero from here would block the main
            // loop in the intersink's preroll.
            SWAYS.with_borrow_mut(|sways| {
                for (name, sway) in sways.values_mut() {
                    sway.take();
                    *sway = speaker::Sway::link(name);
                }
            });
        }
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
/// media_server.RX_JITTER_LATENCY_MS: room for Wi-Fi jitter on the client's
/// audio before it starves the speaker.
const RX_JITTER_LATENCY_MS: u32 = 300;

/// Client audio playing on the speaker, by peer: its pipeline, and the pad
/// and probe that feed it.
type Incoming = Arc<Mutex<HashMap<String, (gst::Pipeline, gst::Pad, gst::PadProbeId)>>>;

/// media_server's sender pipeline: camera and mic, to local apps and WebRTC.
pub struct Sender {
    pub pipeline: gst::Pipeline,
    incoming: Incoming,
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

/// The signalling server, reachy-mini-signalling: LAN peers (the SDK's
/// webrtcsrc looks for `name=reachymini` there) and central's.
const SIGNALLING_PORT: u16 = 8443;

/// Told when webrtcsink loses the signalling server. Main loop.
type Lost = Box<dyn Fn()>;

/// webrtcsink with media_server's settings, on the signalling server's
/// stock client, Opus with in-band FEC for each consumer.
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
    sink.property::<glib::Object>("signaller")
        .set_property("uri", format!("ws://127.0.0.1:{SIGNALLING_PORT}"));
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

/// media_server's per-consumer setup: a deeper receive jitter buffer, every
/// transceiver sendrecv so clients can send audio back (the SDK finds no
/// Opus sink pad otherwise), and their audio to the speaker. Runs on
/// webrtcsink's threads.
fn on_consumers(
    webrtc: &gst::Element,
    sender: &gst::Pipeline,
    incoming: &Incoming,
    output: &Output,
) {
    let (sender, inc, output) = (sender.downgrade(), incoming.clone(), output.clone());
    webrtc.connect("consumer-added", false, move |args| {
        let peer: String = args[1].get().ok()?;
        let webrtcbin: gst::Element = args[2].get().ok()?;
        webrtcbin.set_property("latency", RX_JITTER_LATENCY_MS);
        crate::media::channel::added(&peer, &webrtcbin);
        crate::media::turn::add_to(&webrtcbin);
        let mut i = 0i32;
        while let Some(t) = webrtcbin.emit_by_name::<Option<glib::Object>>("get-transceiver", &[&i])
        {
            t.set_property_from_str("direction", "sendrecv");
            i += 1;
        }
        let (sender, inc, output) = (sender.clone(), inc.clone(), output.clone());
        webrtcbin.connect_pad_added(move |_, pad| {
            if let Some(sender) = sender.upgrade() {
                play_incoming(&peer, pad, &sender, &inc, &output);
            }
        });
        None
    });
    let inc = incoming.clone();
    webrtc.connect("consumer-removed", false, move |args| {
        let peer: String = args[1].get().ok()?;
        crate::media::channel::removed(&peer);
        let gone = inc
            .lock()
            .unwrap()
            .remove(&peer)
            .map(|(pipeline, pad, probe)| {
                pad.remove_probe(probe);
                pipeline
            });
        glib::MainContext::default().invoke(move || {
            SWAYS.with_borrow_mut(|s| s.remove(&peer));
            crate::graph::remove("client_audio");
            stop_after_sway(gone);
        });
        None
    });
}

/// A client's audio pipeline, stopped once its sway is gone: unsubscribed
/// first, inter forgets the producer's name with it (else an empty entry
/// stays in its registry for each session). Main loop.
fn stop_after_sway(pipeline: Option<gst::Pipeline>) {
    if let Some(pipeline) = pipeline {
        let _ = pipeline.set_state(gst::State::Null);
    }
}

/// media_server._on_consumer_pad_added: a client's audio to the speaker.
/// Nothing may be added inside webrtcsink, so a probe copies the RTP into a
/// pipeline of its own and drops it there. That pipeline shares the media
/// pipeline's base time: the RTP timestamps are on its timeline.
fn play_incoming(
    peer: &str,
    pad: &gst::Pad,
    sender: &gst::Pipeline,
    incoming: &Incoming,
    output: &Output,
) {
    let caps = pad.current_caps().unwrap_or_else(|| pad.query_caps(None));
    let audio = caps.structure(0).and_then(|s| s.get::<&str>("media").ok()) == Some("audio");
    if pad.direction() != gst::PadDirection::Src || !audio {
        return;
    }
    let pipeline = gst::Pipeline::with_name(&format!("incoming_{peer}"));
    pipeline.use_clock(Some(&gst::SystemClock::obtain()));
    pipeline.set_start_time(gst::ClockTime::NONE);
    pipeline.set_base_time(sender.base_time().unwrap_or_default());
    let src = make("appsrc", "audio_in");
    src.set_property("caps", &caps);
    src.set_property("is-live", true);
    src.set_property_from_str("format", "time");
    let decode = make("opusdec", "decode");
    // The client's Opus FEC rebuilds a lost frame from the next packet (one
    // frame later); PLC hides what it can't.
    decode.set_property("use-inband-fec", true);
    decode.set_property("plc", true);
    let sway = speaker::sway_name();
    let mut chain = vec![src.clone(), make("rtpopusdepay", "depay"), decode];
    chain.push(output.chain(&sway).upcast());
    if pipeline
        .add_many(&chain)
        .and_then(|_| gst::Element::link_many(&chain))
        .is_err()
    {
        eprintln!("media: no playback for {peer}'s audio");
        return;
    }
    // Built off the main loop: errors go to stderr from here.
    pipeline.bus().unwrap().set_sync_handler(|_, msg| {
        if let gst::MessageView::Error(e) = msg.view() {
            eprintln!("media: client audio: {} ({:?})", e.error(), e.debug());
        }
        gst::BusSyncReply::Drop
    });
    let _ = pipeline.set_state(gst::State::Playing);
    let appsrc = src.downcast::<gst_app::AppSrc>().unwrap();
    let probe = pad.add_probe(gst::PadProbeType::BUFFER, move |_, info| {
        if let Some(buffer) = info.buffer() {
            let _ = appsrc.push_buffer(buffer.clone());
        }
        gst::PadProbeReturn::Drop
    });
    if let Some(probe) = probe {
        eprintln!("media: playing {peer}'s audio");
        let old = incoming
            .lock()
            .unwrap()
            .insert(peer.to_owned(), (pipeline.clone(), pad.clone(), probe))
            .map(|(old, _, _)| old);
        let who = peer.to_owned();
        glib::MainContext::default().invoke(move || {
            // Released meanwhile: its pipeline is gone, so is the mixer's pad.
            if RUNNING.load(Ordering::Relaxed) {
                let link = speaker::Sway::link(&sway);
                SWAYS.with_borrow_mut(|s| s.insert(who, (sway, link)));
                // The latest client's, drawn as a sound is.
                crate::graph::add("client_audio", &pipeline);
            }
            stop_after_sway(old);
        });
    }
}

impl Sender {
    /// The robot's camera and mic, or test sources with `mock`; with
    /// `webrtc` they also go to webrtcsink.
    pub fn start(
        mock: bool,
        webrtc: Option<(&Output, Lost)>,
        mix: &gst::Element,
    ) -> Result<Sender, glib::BoolError> {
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
        Self::add_small_stream(&pipeline, &camera, &tee, mock, mix)?;
        let incoming = Incoming::default();
        let mut lost = None;
        if let Some((output, on_lost)) = webrtc {
            Self::add_webrtc(&pipeline, &tee, mock, &incoming, output)?;
            lost = Some(on_lost);
        }

        let watch = pipeline
            .bus()
            .unwrap()
            .add_watch_local({
                let pipeline = pipeline.downgrade();
                move |_, msg| {
                    match msg.view() {
                        gst::MessageView::Error(e) => {
                            eprintln!("media: {} ({:?})", e.error(), e.debug());
                            // webrtcsink's wording for its signaller failing, in the debug
                            // string; any other error would rebuild into itself, forever.
                            let signalling =
                                e.debug().is_some_and(|d| d.contains("Signalling error"));
                            // Not from inside this watch: it goes with the pipeline.
                            if signalling && let Some(lost) = lost.take() {
                                glib::idle_add_local_once(lost);
                            }
                        }
                        gst::MessageView::Warning(w) => eprintln!("media: {}", w.error()),
                        gst::MessageView::Element(e) => {
                            if let (Some(s), Some(p)) = (e.structure(), pipeline.upgrade())
                                && s.name() == "reachyfacetrack-face"
                            {
                                crate::media::tracking::on_face(
                                    s,
                                    p.base_time().unwrap_or_default(),
                                );
                            }
                        }
                        _ => (),
                    }
                    glib::ControlFlow::Continue
                }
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
            incoming,
            _watch: watch,
        })
    }
}

impl Sender {
    /// The ISP's second output, 320x180 YUY2, for head tracking: the camera
    /// scales it in hardware, unused it costs nothing measurable. Into the
    /// tracking branch (closed until tracking starts), or nowhere without
    /// onnxinference. On the mock, the test picture scaled down. Without a
    /// second stream only tracking is lost.
    fn add_small_stream(
        pipeline: &gst::Pipeline,
        camera: &gst::Element,
        tee: &gst::Element,
        mock: bool,
        mix: &gst::Element,
    ) -> Result<(), glib::BoolError> {
        let src = if mock {
            let q = make("queue", "small_mock_queue");
            let scale = make("videoscale", "small_scale");
            pipeline.add_many([&q, &scale])?;
            gst::Element::link_many([tee, &q, &scale])?;
            scale.static_pad("src").unwrap()
        } else if let Some(pad) = camera.request_pad_simple("src_%u") {
            pad
        } else {
            eprintln!("tracking: unavailable (no second camera stream)");
            return Ok(());
        };
        let mut size = gst::Caps::builder("video/x-raw")
            .field("width", crate::media::tracking::WIDTH)
            .field("height", crate::media::tracking::HEIGHT);
        if !mock {
            size = size.field("format", "YUY2");
        }
        let small_caps = filter("small_caps", size.build());
        // libcamerasrc pushes all its pads from one thread: each needs a queue.
        let queue = make("queue", "small_queue");
        queue.set_property_from_str("leaky", "downstream");
        queue.set_property("max-size-buffers", 1u32);
        let sink = crate::media::tracking::build(mock, mix).map_or_else(
            |e| {
                eprintln!("tracking: unavailable ({e})");
                let s = make("fakesink", "small_sink");
                s.set_property("sync", false);
                s.set_property("async", false);
                s
            },
            |bin| bin.upcast(),
        );
        pipeline.add_many([&small_caps, &queue, &sink])?;
        gst::Element::link_many([&small_caps, &queue, &sink])?;
        src.link(&small_caps.static_pad("sink").unwrap())
            .map_err(|e| glib::bool_error!("{e:?}"))?;
        Ok(())
    }

    /// The WebRTC branch: the camera tee's second branch and the mic, into
    /// webrtcsink. Errs when an element is missing (no plugin, no mic).
    fn add_webrtc(
        pipeline: &gst::Pipeline,
        tee: &gst::Element,
        mock: bool,
        incoming: &Incoming,
        output: &Output,
    ) -> Result<(), glib::BoolError> {
        let webrtc = webrtcsink(mock)?;
        on_consumers(&webrtc, pipeline, incoming, output);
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
        crate::media::channel::forget_all();
        crate::media::tracking::forget();
        // Sways first: see stop_after_sway.
        SWAYS.take();
        crate::graph::remove("client_audio");
        for (pipeline, _, _) in self.incoming.lock().unwrap().drain().map(|(_, v)| v) {
            let _ = pipeline.set_state(gst::State::Null);
        }
        let _ = self.pipeline.set_state(gst::State::Null);
        let _ = std::fs::remove_file(SOCKET);
    }
}
