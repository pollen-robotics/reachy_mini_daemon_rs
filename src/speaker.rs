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

/// The sound bin `src` belongs to: the pipeline's child bin above it.
fn sound_bin(pipeline: &gst::Pipeline, src: Option<&gst::Object>) -> Option<gst::Bin> {
    let mut o = src?.clone();
    while let Some(parent) = o.parent() {
        if parent == *pipeline.upcast_ref::<gst::Object>() {
            return o.downcast().ok();
        }
        o = parent;
    }
    None
}

/// Takes a sound off the mixer: its pad back, its bin out.
fn drop_sound(pipeline: &gst::Pipeline, mixer: &gst::Element, bin: &gst::Bin) {
    let pad = bin.static_pad("src").and_then(|p| p.peer());
    let _ = bin.set_state(gst::State::Null);
    let _ = pipeline.remove(bin);
    if let Some(pad) = pad {
        mixer.release_request_pad(&pad);
    }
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

        let (p, m) = (pipeline.clone(), mixer.clone());
        let watch = pipeline
            .bus()
            .unwrap()
            .add_watch_local(move |_, msg| {
                match msg.view() {
                    gst::MessageView::Error(e) => {
                        eprintln!("speaker: {} ({:?})", e.error(), e.debug());
                        // A sound that can't play (say no decoder for it) never
                        // ends: drop it now. The mixer chain goes on.
                        if let Some(bin) = sound_bin(&p, msg.src()) {
                            drop_sound(&p, &m, &bin);
                        }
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
    /// clock time `at`. Samples due before they reach the mixer are dropped:
    /// `at` must leave time to build the bin and decode the start.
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
        // Over: drop it, from the main loop.
        let (pipeline, mixer) = (self.pipeline.clone(), self.mixer.clone());
        let bin_ref = bin.clone();
        out.add_probe(gst::PadProbeType::EVENT_DOWNSTREAM, move |_, info| {
            if let Some(gst::PadProbeData::Event(e)) = &info.data
                && e.type_() == gst::EventType::Eos
            {
                let (pipeline, mixer, bin) = (pipeline.clone(), mixer.clone(), bin_ref.clone());
                glib::MainContext::default().invoke(move || drop_sound(&pipeline, &mixer, &bin));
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

#[cfg(test)]
mod tests {
    use std::sync::{Arc, Mutex};
    use std::time::{Duration, Instant};

    use gst::prelude::*;

    use super::Speaker;

    /// A 48 kHz mono 16-bit WAV: `lead` s of silence, then 0.3 s of 1 kHz.
    fn wav(lead: f64) -> glib::Bytes {
        let silent = (lead * 48000.0) as usize;
        let samples: Vec<i16> = (0..silent + 14400)
            .map(|i| match i.checked_sub(silent) {
                Some(k) => ((k as f64 * 2.0 * std::f64::consts::PI / 48.0).sin() * 16000.0) as i16,
                None => 0,
            })
            .collect();
        let data: Vec<u8> = samples.iter().flat_map(|s| s.to_le_bytes()).collect();
        let mut out = Vec::new();
        for chunk in [
            &b"RIFF"[..],
            &(36 + data.len() as u32).to_le_bytes(),
            b"WAVEfmt ",
            &16u32.to_le_bytes(),
            &1u16.to_le_bytes(),
            &1u16.to_le_bytes(),
            &48000u32.to_le_bytes(),
            &96000u32.to_le_bytes(),
            &2u16.to_le_bytes(),
            &16u16.to_le_bytes(),
            b"data",
            &(data.len() as u32).to_le_bytes(),
            &data,
        ] {
            out.extend_from_slice(chunk);
        }
        glib::Bytes::from_owned(out)
    }

    /// The clock time the first audible sample is rendered at: its running
    /// time at the sink, plus the base time and the latency the sink adds.
    fn onset(speaker: &Speaker, timeout: Duration) -> Option<gst::ClockTime> {
        let sink = speaker.pipeline.by_name("speaker").unwrap();
        let pad = sink.static_pad("sink").unwrap();
        let found = Arc::new(Mutex::new(None));
        let keep = found.clone();
        let probe = pad
            .add_probe(gst::PadProbeType::BUFFER, move |pad, info| {
                let Some(buffer) = info.buffer() else {
                    return gst::PadProbeReturn::Ok;
                };
                let caps = pad.current_caps().unwrap();
                let s = caps.structure(0).unwrap();
                assert_eq!(s.get::<&str>("format").unwrap(), "F32LE", "{caps}");
                let rate = s.get::<i32>("rate").unwrap() as u64;
                let channels = s.get::<i32>("channels").unwrap() as usize;
                let map = buffer.map_readable().unwrap();
                let frames: Vec<f32> = map
                    .as_chunks::<4>()
                    .0
                    .iter()
                    .map(|c| f32::from_le_bytes(*c))
                    .collect();
                if let Some(i) = frames.iter().position(|x| x.abs() > 0.05) {
                    let segment = pad
                        .sticky_event::<gst::event::Segment>(0)
                        .unwrap()
                        .segment()
                        .clone()
                        .downcast::<gst::ClockTime>()
                        .unwrap();
                    let pts = buffer.pts().unwrap()
                        + gst::ClockTime::from_nseconds(
                            (i / channels) as u64 * 1_000_000_000 / rate,
                        );
                    let mut f = keep.lock().unwrap();
                    if f.is_none() {
                        *f = segment.to_running_time(pts);
                    }
                }
                gst::PadProbeReturn::Ok
            })
            .unwrap();
        let start = Instant::now();
        while found.lock().unwrap().is_none() && start.elapsed() < timeout {
            glib::MainContext::default().iteration(false);
            std::thread::sleep(Duration::from_millis(5));
        }
        pad.remove_probe(probe);
        let running = (*found.lock().unwrap())?;
        Some(running + speaker.pipeline.base_time().unwrap() + speaker.latency())
    }

    fn speaker() -> Speaker {
        gst::init().unwrap();
        Speaker::new(None)
    }

    /// One test: one speaker, one default main context.
    #[test]
    fn sounds_play_at_their_time_and_bad_ones_go() {
        let speaker = speaker();
        std::thread::sleep(Duration::from_millis(300));
        let ms = |t: gst::ClockTime| t.nseconds() as f64 / 1e6;

        // A sound with a silent lead, placed well ahead: heard at at + lead.
        let at = speaker.now() + gst::ClockTime::from_mseconds(500);
        speaker.play(wav(0.5), at);
        let heard = onset(&speaker, Duration::from_secs(3)).expect("the tone is played");
        let error = ms(heard) - ms(at + gst::ClockTime::from_mseconds(500));
        assert!(error.abs() < 20.0, "lead: heard {error:+.1} ms off");

        // No lead, with the margin moves use: nothing may be cut.
        std::thread::sleep(Duration::from_millis(500));
        let at = speaker.now() + speaker.latency() + crate::moves::START_MARGIN;
        speaker.play(wav(0.0), at);
        let heard = onset(&speaker, Duration::from_secs(3)).expect("the tone is played");
        let error = ms(heard) - ms(at);
        eprintln!(
            "no lead: heard {error:+.1} ms off (margin {})",
            crate::moves::START_MARGIN
        );
        assert!(error.abs() < 20.0, "no lead: heard {error:+.1} ms off");

        // Ended sounds leave the mixer; so does one that can't play.
        let mixer = speaker.pipeline.by_name("mixer").unwrap();
        let drained = |what: &str| {
            let start = Instant::now();
            while mixer.num_sink_pads() > 0 && start.elapsed() < Duration::from_secs(3) {
                glib::MainContext::default().iteration(false);
                std::thread::sleep(Duration::from_millis(5));
            }
            assert_eq!(mixer.num_sink_pads(), 0, "{what}");
        };
        drained("ended sounds give their mixer pad back");
        speaker.play(
            glib::Bytes::from_static(b"not a sound at all"),
            speaker.now(),
        );
        assert_eq!(mixer.num_sink_pads(), 1);
        drained("a sound that can't play is dropped");
        let _ = speaker.pipeline.set_state(gst::State::Null);
    }
}
