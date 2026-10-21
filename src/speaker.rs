// SPDX-License-Identifier: Apache-2.0

//! The speaker: one pipeline every sound goes through, mixed live.
//!
//! ```text
//! sound bins ─┐
//!             audiomixer force-live ! F32 48 kHz ! equalizer-10bands
//!             ! audiodynamic ! audioconvert ! audioresample ! alsasink
//! ```
//!
//! A sound is a bin (`giostreamsrc ! decodebin ! audioconvert !
//! audioresample`) on a mixer pad, placed by pad offset so it is heard at a
//! given clock time, and removed at its end. The pipeline runs on the
//! system clock, as the motor pipeline does, so a move and its sound can
//! be given the same instant. The EQ and limiter are the Python daemon's
//! speaker correction (audio_base.make_speaker_eq).

use gst::prelude::*;

use crate::motors::make;

/// audio_utils.DEFAULT_SPEAKER_EQ_GAINS (dB): the head shell's resonance.
const DEFAULT_EQ: [f64; 10] = [
    0.0, -13.21, -5.55, -4.28, -4.32, 5.80, 4.65, 4.90, 3.41, 0.0,
];

pub struct Speaker {
    pub pipeline: gst::Pipeline,
    mixer: gst::Element,
    _watch: gst::bus::BusWatchGuard,
}

/// `speaker_eq_gains` from the daemon config, as startup_app_config reads
/// it: 10 finite gains in equalizer-10bands' [-24, 12] dB, else the default.
fn eq_gains() -> [f64; 10] {
    let path = glib::home_dir().join(".config/reachy_mini/daemon_config.json");
    std::fs::read_to_string(path)
        .ok()
        .and_then(|s| serde_json::from_str::<serde_json::Value>(&s).ok())
        .and_then(|v| serde_json::from_value::<[f64; 10]>(v["speaker_eq_gains"].clone()).ok())
        .filter(|g| g.iter().all(|x| (-24.0..=12.0).contains(x)))
        .unwrap_or(DEFAULT_EQ)
}

impl Speaker {
    /// The speaker on ALSA `device`, or a clocked fakesink without one (the
    /// mock bus, no sound card).
    pub fn new(device: Option<&str>) -> Speaker {
        let pipeline = gst::Pipeline::with_name("speaker");
        // The sink would offer its own audio clock: keep the motors' one.
        pipeline.use_clock(Some(&gst::SystemClock::obtain()));
        // Live from the start, mixing silence when nothing plays: a sound
        // is then placed by running time, not by when it arrives.
        let mixer = gst::ElementFactory::make("audiomixer")
            .name("mixer")
            .property("force-live", true)
            .build()
            .expect("audiomixer");
        let caps = make("capsfilter", "mix_caps");
        caps.set_property(
            "caps",
            gst::Caps::builder("audio/x-raw")
                .field("format", "F32LE")
                .field("rate", 48000i32)
                .field("channels", 2i32)
                .build(),
        );
        let eq = make("equalizer-10bands", "eq");
        for (i, gain) in eq_gains().iter().enumerate() {
            eq.set_property(&format!("band{i}"), gain);
        }
        // A brickwall limiter: EQ boosts never clip at the int conversion.
        let limiter = make("audiodynamic", "limiter");
        limiter.set_property("threshold", 0.9f32);
        limiter.set_property("ratio", 0.0f32);
        let convert = make("audioconvert", "out_convert");
        let resample = make("audioresample", "out_resample");
        let sink = match device {
            Some(device) => {
                let s = make("alsasink", "speaker");
                s.set_property("device", device);
                s
            }
            None => {
                let s = make("fakesink", "speaker");
                s.set_property("sync", true);
                s
            }
        };
        sink.set_property("async", false);
        let chain = [&mixer, &caps, &eq, &limiter, &convert, &resample, &sink];
        pipeline.add_many(chain).unwrap();
        gst::Element::link_many(chain).unwrap();

        let watch = pipeline
            .bus()
            .unwrap()
            .add_watch_local(|_, msg| {
                match msg.view() {
                    gst::MessageView::Error(e) => {
                        eprintln!("speaker: {} ({:?})", e.error(), e.debug())
                    }
                    gst::MessageView::Warning(w) => eprintln!("speaker: {}", w.error()),
                    _ => (),
                }
                glib::ControlFlow::Continue
            })
            .expect("bus watch");
        pipeline
            .set_state(gst::State::Playing)
            .expect("speaker pipeline to PLAYING");
        Speaker {
            pipeline,
            mixer,
            _watch: watch,
        }
    }

    /// Time from a sample entering the mixer to its being heard.
    pub fn latency(&self) -> gst::ClockTime {
        let mut q = gst::query::Latency::new();
        if self.pipeline.query(&mut q) {
            q.result().1
        } else {
            gst::ClockTime::ZERO
        }
    }

    /// Plays `sound` (any format decodebin knows) so that it is heard from
    /// clock time `at`, or as soon as possible if that has passed.
    pub fn play(&self, sound: glib::Bytes, at: gst::ClockTime) {
        let bin = gst::Bin::new();
        let src = make("giostreamsrc", "src");
        src.set_property("stream", soup::gio::MemoryInputStream::from_bytes(&sound));
        let decode = make("decodebin", "decode");
        let convert = make("audioconvert", "convert");
        let resample = make("audioresample", "resample");
        bin.add_many([&src, &decode, &convert, &resample]).unwrap();
        src.link(&decode).unwrap();
        convert.link(&resample).unwrap();
        let convert_sink = convert.static_pad("sink").unwrap();
        decode.connect_pad_added(move |_, pad| {
            if !convert_sink.is_linked() {
                let _ = pad.link(&convert_sink);
            }
        });
        let out = gst::GhostPad::with_target(&resample.static_pad("src").unwrap()).unwrap();
        bin.add_pad(&out).unwrap();

        // Running time is clock time minus base time; ahead by the latency so
        // the sink renders it at `at`.
        let base = self.pipeline.base_time().unwrap_or_default();
        let start = at.saturating_sub(base).saturating_sub(self.latency());
        out.set_offset(start.nseconds() as i64);

        self.pipeline.add(&bin).unwrap();
        let pad = self.mixer.request_pad_simple("sink_%u").unwrap();
        out.link(&pad).unwrap();
        // Over: give the pad back and drop the bin, from the main loop.
        let (pipeline, mixer) = (self.pipeline.clone(), self.mixer.clone());
        let bin_ref = bin.clone();
        out.add_probe(gst::PadProbeType::EVENT_DOWNSTREAM, move |_, info| {
            if let Some(gst::PadProbeData::Event(e)) = &info.data
                && e.type_() == gst::EventType::Eos
            {
                let (pipeline, mixer, bin, pad) = (
                    pipeline.clone(),
                    mixer.clone(),
                    bin_ref.clone(),
                    pad.clone(),
                );
                glib::MainContext::default().invoke(move || {
                    let _ = bin.set_state(gst::State::Null);
                    let _ = pipeline.remove(&bin);
                    mixer.release_request_pad(&pad);
                });
            }
            gst::PadProbeReturn::Ok
        });
        bin.sync_state_with_parent().unwrap();
    }

    /// The clock's current time, for placing a sound and its move together.
    pub fn now(&self) -> gst::ClockTime {
        self.pipeline.clock().map(|c| c.time()).unwrap_or_default()
    }
}
