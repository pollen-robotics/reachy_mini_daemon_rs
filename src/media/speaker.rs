// SPDX-License-Identifier: Apache-2.0

//! The speaker: one short pipeline per sound, all into the robot's dmix
//! device, which mixes them with each other and with other processes, as
//! the Python daemon's playbin per sound did. Nothing runs between sounds.
//!
//! ```text
//! giostreamsrc ! decodebin ! audioconvert ! F32 ! tee ! queue ! equalizer-10bands
//!   ! audiodynamic ! audioconvert ! audioresample ! alsasink
//! tee ! queue ! audioconvert ! audioresample ! mono 16 kHz ! reachywobble ! appsink sync
//! ```
//!
//! A sound pipeline runs on the system clock, as the motor pipeline does,
//! with its base time set to the clock time the sound must be heard at: a
//! move and its sound get the same instant. The EQ and limiter are the
//! Python daemon's speaker correction (audio_base.make_speaker_eq).
//! ARCHITECTURE.md keeps the previous design, one always-on mixer pipeline.
//!
//! Every sound and the clients' audio also sway the head while wobbling is
//! on (set_wobbling): reachywobble turns the uncorrected signal into speech
//! offsets, and the appsink, in sync with the speaker, sets each on the
//! mixer when its 50 ms are heard.

use std::cell::RefCell;
use std::rc::Rc;
use std::sync::Mutex;

use gst::prelude::*;

use crate::control::motors::make;

/// audio_utils.DEFAULT_SPEAKER_EQ_GAINS (dB): the head shell's resonance.
const DEFAULT_EQ: [f64; 10] = [
    0.0, -13.21, -5.55, -4.28, -4.32, 5.80, 4.65, 4.90, 3.41, 0.0,
];

/// The mixer the speaker's audio sways while wobbling is on.
static WOBBLE: Mutex<Option<gst::Element>> = Mutex::new(None);

/// set_wobbling: on, the mixer to sway; off, the offsets back to zero.
pub fn set_wobbling(mix: Option<gst::Element>) {
    rest();
    *WOBBLE.lock().unwrap() = mix;
}

/// Audio cut short (stopped, flushed, its client gone) never reaches EOS
/// and its zero: the head comes back here. After the pipeline is stopped
/// or flushed, so no offset still in flight lands after it.
pub fn rest() {
    if let Some(mix) = &*WOBBLE.lock().unwrap() {
        mix.set_property("speech-offsets", gst::Array::new([0.0f64; 6]));
    }
}

/// The wobble branch's end: speech offsets, set on the mixer when heard.
fn wobble_sink() -> gst::Element {
    gst_app::AppSink::builder()
        .name("wobble")
        .caps(&gst::Caps::new_empty_simple(
            gstreachymini::SPEECH_OFFSETS_CAPS,
        ))
        .sync(true)
        .max_buffers(1)
        .drop(true)
        .callbacks(
            gst_app::AppSinkCallbacks::builder()
                .new_sample(|s| {
                    let sample = s.pull_sample().map_err(|_| gst::FlowError::Eos)?;
                    if let Some(mix) = &*WOBBLE.lock().unwrap() {
                        let map = sample
                            .buffer()
                            .ok_or(gst::FlowError::Error)?
                            .map_readable()
                            .map_err(|_| gst::FlowError::Error)?;
                        let offsets = map
                            .as_chunks::<8>()
                            .0
                            .iter()
                            .map(|c| f64::from_le_bytes(*c));
                        mix.set_property("speech-offsets", gst::Array::new(offsets));
                    }
                    Ok(gst::FlowSuccess::Ok)
                })
                .build(),
        )
        .build()
        .upcast()
}

/// The sounds playing, kept alive (with their bus watch) until they end.
type Playing = Rc<RefCell<Vec<(gst::Pipeline, gst::bus::BusWatchGuard)>>>;

/// The speaker's output chain: Python's speaker correction into the
/// device. Plain data, so other threads build it too (client audio).
#[derive(Clone)]
pub struct Output {
    /// The ALSA device; None: a clocked fakesink (the mock bus).
    device: Option<String>,
    eq: [f64; 10],
}

impl Output {
    /// `audioconvert ! F32 ! tee`, then `equalizer-10bands ! audiodynamic !
    /// audioconvert ! audioresample ! alsasink` and the wobble branch, in a
    /// bin with a `sink` pad, to add and link after a source.
    pub fn chain(&self) -> gst::Bin {
        let f32 = make("capsfilter", "f32");
        f32.set_property(
            "caps",
            gst::Caps::builder("audio/x-raw")
                .field("format", "F32LE")
                .build(),
        );
        let eq = make("equalizer-10bands", "eq");
        for (i, gain) in self.eq.iter().enumerate() {
            eq.set_property(&format!("band{i}"), gain);
        }
        // A brickwall limiter: EQ boosts never clip at the int conversion.
        let limiter = make("audiodynamic", "limiter");
        limiter.set_property("threshold", 0.9f32);
        limiter.set_property("ratio", 0.0f32);
        let sink = match &self.device {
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
        let tee = make("tee", "split");
        let speaker = [
            make("queue", "speaker_queue"),
            eq,
            limiter,
            make("audioconvert", "out_convert"),
            make("audioresample", "resample"),
            sink,
        ];
        // Python's wobbler rate; the appsink's sync paces it with the speaker.
        let mono = make("capsfilter", "wobble_caps");
        mono.set_property(
            "caps",
            gst::Caps::builder("audio/x-raw")
                .field("format", "F32LE")
                .field("channels", 1)
                .field("rate", 16_000)
                .build(),
        );
        let wobble = [
            make("queue", "wobble_queue"),
            make("audioconvert", "wobble_convert"),
            make("audioresample", "wobble_resample"),
            mono,
            make("reachywobble", "wobbler"),
            wobble_sink(),
        ];
        let head = [make("audioconvert", "convert"), f32, tee.clone()];
        let bin = gst::Bin::with_name("speaker_out");
        for chain in [&head[..], &speaker, &wobble] {
            bin.add_many(chain).unwrap();
            gst::Element::link_many(chain).unwrap();
        }
        tee.link(&speaker[0]).unwrap();
        tee.link(&wobble[0]).unwrap();
        let pad = gst::GhostPad::with_target(&head[0].static_pad("sink").unwrap()).unwrap();
        bin.add_pad(&pad).unwrap();
        bin
    }
}

pub struct Speaker {
    output: Output,
    playing: Playing,
}

/// `speaker_eq_gains` from the daemon config, as startup_app_config reads
/// it: 10 finite gains in equalizer-10bands' [-24, 12] dB, else the default.
fn eq_gains() -> [f64; 10] {
    serde_json::from_value::<[f64; 10]>(crate::config::daemon_config("speaker_eq_gains"))
        .ok()
        .filter(|g| g.iter().all(|x| (-24.0..=12.0).contains(x)))
        .unwrap_or(DEFAULT_EQ)
}

impl Speaker {
    pub fn new(device: Option<&str>) -> Speaker {
        Speaker {
            output: Output {
                device: device.map(str::to_owned),
                eq: eq_gains(),
            },
            playing: Playing::default(),
        }
    }

    /// The output chain, for other pipelines that play on the speaker.
    pub fn output(&self) -> Output {
        self.output.clone()
    }

    /// The clock moves and sounds are placed on.
    pub fn now(&self) -> gst::ClockTime {
        gst::SystemClock::obtain().time()
    }

    /// Plays `sound` (any format decodebin knows) so that its first sample
    /// is heard at clock time `at`. Main loop only. Returns its pipeline.
    pub fn play(&self, sound: glib::Bytes, at: gst::ClockTime) -> gst::Pipeline {
        let pipeline = gst::Pipeline::new();
        pipeline.use_clock(Some(&gst::SystemClock::obtain()));
        // Running time 0, the first sample, is clock time `at`.
        pipeline.set_start_time(gst::ClockTime::NONE);
        pipeline.set_base_time(at);

        let src = make("giostreamsrc", "src");
        src.set_property("stream", soup::gio::MemoryInputStream::from_bytes(&sound));
        let decode = make("decodebin", "decode");
        let chain = self.output.chain();
        pipeline
            .add_many([&src, &decode, chain.upcast_ref()])
            .unwrap();
        src.link(&decode).unwrap();
        let convert_sink = chain.static_pad("sink").unwrap();
        decode.connect_pad_added(move |_, pad| {
            if !convert_sink.is_linked() {
                let _ = pad.link(&convert_sink);
            }
        });

        // Over, played or failed (say no decoder for it): stop and forget it.
        let (weak, playing) = (pipeline.downgrade(), Rc::downgrade(&self.playing));
        let watch = pipeline
            .bus()
            .unwrap()
            .add_watch_local(move |_, msg| {
                match msg.view() {
                    gst::MessageView::Eos(_) => (),
                    gst::MessageView::Error(e) => {
                        eprintln!("speaker: {} ({:?})", e.error(), e.debug())
                    }
                    _ => return glib::ControlFlow::Continue,
                }
                if let (Some(pipeline), Some(playing)) = (weak.upgrade(), playing.upgrade()) {
                    let _ = pipeline.set_state(gst::State::Null);
                    // A failed sound never sent its zero.
                    rest();
                    playing.borrow_mut().retain(|(p, _)| *p != pipeline);
                }
                glib::ControlFlow::Break
            })
            .expect("bus watch");
        if pipeline.set_state(gst::State::Playing).is_err() {
            eprintln!("speaker: can't play on {:?}", self.output.device);
            let _ = pipeline.set_state(gst::State::Null);
            return pipeline;
        }
        self.playing.borrow_mut().push((pipeline.clone(), watch));
        pipeline
    }

    /// The sounds playing, readable later (for the diagram).
    pub fn sounds(&self) -> impl Fn() -> Vec<gst::Pipeline> + 'static {
        let playing = self.playing.clone();
        move || playing.borrow().iter().map(|(p, _)| p.clone()).collect()
    }

    /// Stops every sound (at exit: gst::deinit waits on running pipelines).
    pub fn stop(&self) {
        for (pipeline, _) in self.playing.take() {
            let _ = pipeline.set_state(gst::State::Null);
        }
        rest();
    }

    /// Stops one sound, if still playing.
    pub fn stop_one(&self, pipeline: &gst::Pipeline) {
        let _ = pipeline.set_state(gst::State::Null);
        rest();
        self.playing.borrow_mut().retain(|(p, _)| p != pipeline);
    }

    /// Sounds still playing.
    #[cfg(test)]
    fn playing(&self) -> usize {
        self.playing.borrow().len()
    }
}

#[cfg(test)]
mod tests {
    use std::sync::{Arc, Mutex};
    use std::time::{Duration, Instant};

    use gst::prelude::*;

    use super::Speaker;

    /// A 48 kHz mono 16-bit WAV: `lead` s of silence, then `secs` of 1 kHz.
    fn wav(lead: f64, secs: f64) -> glib::Bytes {
        let silent = (lead * 48000.0) as usize;
        let samples: Vec<i16> = (0..silent + (secs * 48000.0) as usize)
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

    /// Plays `sound` at `at`; the clock time its first audible sample is
    /// rendered at by the (fake)sink: base time + running time.
    fn onset(speaker: &Speaker, sound: glib::Bytes, at: gst::ClockTime) -> Option<gst::ClockTime> {
        let found = Arc::new(Mutex::new(None));
        let asked = Instant::now();
        let pipeline = speaker.play(sound, at);
        let pad = pipeline.by_name("speaker")?.static_pad("sink")?;
        let keep = found.clone();
        pad.add_probe(gst::PadProbeType::BUFFER, move |pad, info| {
            let Some(buffer) = info.buffer() else {
                return gst::PadProbeReturn::Ok;
            };
            let caps = pad.current_caps().unwrap();
            let s = caps.structure(0).unwrap();
            let rate = s.get::<i32>("rate").unwrap() as u64;
            let channels = s.get::<i32>("channels").unwrap() as usize;
            let map = buffer.map_readable().unwrap();
            let samples: Vec<f32> = match s.get::<&str>("format").unwrap() {
                "F32LE" => map
                    .as_chunks::<4>()
                    .0
                    .iter()
                    .map(|c| f32::from_le_bytes(*c))
                    .collect(),
                "S16LE" => map
                    .as_chunks::<2>()
                    .0
                    .iter()
                    .map(|c| i16::from_le_bytes(*c) as f32 / 32768.0)
                    .collect(),
                f => panic!("unexpected format {f}"),
            };
            if let Some(i) = samples.iter().position(|x| x.abs() > 0.05) {
                let segment = pad
                    .sticky_event::<gst::event::Segment>(0)
                    .unwrap()
                    .segment()
                    .clone()
                    .downcast::<gst::ClockTime>()
                    .unwrap();
                let pts = buffer.pts().unwrap()
                    + gst::ClockTime::from_nseconds((i / channels) as u64 * 1_000_000_000 / rate);
                let mut f = keep.lock().unwrap();
                if f.is_none() {
                    *f = segment.to_running_time(pts);
                }
            }
            gst::PadProbeReturn::Ok
        });
        // Opening a real device must fit in the margin moves leave.
        let (_, state, _) = pipeline.state(gst::ClockTime::from_seconds(3));
        let opened = asked.elapsed();
        eprintln!("{state:?} after {opened:?}");
        assert_eq!(state, gst::State::Playing);
        assert!(
            opened < Duration::from_nanos(crate::control::moves::START_MARGIN.nseconds()),
            "{opened:?}"
        );
        let start = Instant::now();
        while found.lock().unwrap().is_none() && start.elapsed() < Duration::from_secs(3) {
            glib::MainContext::default().iteration(false);
            std::thread::sleep(Duration::from_millis(5));
        }
        let running = (*found.lock().unwrap())?;
        Some(running + pipeline.base_time().unwrap())
    }

    /// Main-loop work until no sound is left, or 3 s.
    fn drain(speaker: &Speaker) {
        let start = Instant::now();
        while speaker.playing() > 0 && start.elapsed() < Duration::from_secs(3) {
            glib::MainContext::default().iteration(false);
            std::thread::sleep(Duration::from_millis(5));
        }
    }

    /// One test: one default main context.
    #[test]
    fn sounds_play_at_their_time_and_go() {
        gst::init().unwrap();
        gstreachymini::plugin_register_static().unwrap();
        // SPEAKER_DEVICE=reachymini_audio_sink: the real speaker, on a robot.
        let device = std::env::var("SPEAKER_DEVICE")
            .ok()
            .filter(|d| !d.is_empty());
        let speaker = Speaker::new(device.as_deref());
        let ms = |t: gst::ClockTime| t.nseconds() as f64 / 1e6;

        // A sound with a silent lead: heard at at + lead.
        let at = speaker.now() + gst::ClockTime::from_mseconds(500);
        let heard = onset(&speaker, wav(0.5, 0.3), at).expect("the tone is played");
        let error = ms(heard) - ms(at + gst::ClockTime::from_mseconds(500));
        assert!(error.abs() < 20.0, "lead: heard {error:+.1} ms off");

        // No lead, with the margin moves use: nothing may be cut.
        drain(&speaker);
        let at = speaker.now() + crate::control::moves::START_MARGIN;
        let heard = onset(&speaker, wav(0.0, 0.3), at).expect("the tone is played");
        let error = ms(heard) - ms(at);
        eprintln!(
            "no lead: heard {error:+.1} ms off (margin {})",
            crate::control::moves::START_MARGIN
        );
        assert!(error.abs() < 20.0, "no lead: heard {error:+.1} ms off");

        // Wobbling on: the tone sways the mixer's offsets, back to zero at
        // its end.
        drain(&speaker);
        let mix = gst::ElementFactory::make("reachymix").build().unwrap();
        let seen = Arc::new(Mutex::new(Vec::<Vec<f64>>::new()));
        let keep = seen.clone();
        mix.connect_notify(Some("speech-offsets"), move |mix, _| {
            let v = mix.property::<gst::Array>("speech-offsets");
            keep.lock()
                .unwrap()
                .push(v.iter().map(|x| x.get::<f64>().unwrap()).collect());
        });
        super::set_wobbling(Some(mix));
        speaker.play(wav(0.0, 0.3), speaker.now());
        drain(&speaker);
        let swayed = |seen: &[Vec<f64>]| seen.iter().flatten().fold(0.0f64, |m, v| m.max(v.abs()));
        {
            let seen = seen.lock().unwrap();
            assert!(swayed(&seen) > 0.001, "the tone sways the head");
            assert_eq!(seen.last().unwrap(), &vec![0.0; 6], "and it comes back");
        }

        // Stopped halfway: no EOS, no zero from the wobbler; it still comes back.
        seen.lock().unwrap().clear();
        let long = speaker.play(wav(0.0, 2.0), speaker.now());
        let start = Instant::now();
        while swayed(&seen.lock().unwrap()) < 0.001 && start.elapsed() < Duration::from_secs(2) {
            glib::MainContext::default().iteration(false);
            std::thread::sleep(Duration::from_millis(5));
        }
        speaker.stop_one(&long);
        {
            let seen = seen.lock().unwrap();
            assert!(swayed(&seen) > 0.001, "the long tone sways the head");
            assert_eq!(
                seen.last().unwrap(),
                &vec![0.0; 6],
                "stopped, it comes back"
            );
        }
        super::set_wobbling(None);

        // Played sounds are forgotten; so is one that can't play.
        drain(&speaker);
        assert_eq!(speaker.playing(), 0, "ended sounds are dropped");
        speaker.play(
            glib::Bytes::from_static(b"not a sound at all"),
            speaker.now(),
        );
        drain(&speaker);
        assert_eq!(speaker.playing(), 0, "a sound that can't play is dropped");
    }
}
