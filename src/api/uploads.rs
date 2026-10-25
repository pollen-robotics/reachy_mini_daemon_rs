// SPDX-License-Identifier: Apache-2.0

//! Moves and sounds uploaded over the data channel, then played on the
//! robot (abstract.py's upload_* handlers, play_uploaded_move/audio,
//! cancel_*): the JS SDK's way to play a long move without a round trip
//! per frame. Fire-and-forget: a bad slot is dropped with a log line and
//! the play reports it. Start and end are broadcast to every client.
//!
//! Unlike Python the audio stays in memory, not in a temp file: the
//! speaker plays bytes.

use std::cell::RefCell;
use std::collections::HashMap;
use std::rc::Rc;
use std::time::Instant;

use serde::Deserialize;
use serde_json::json;
use soup::gio;
use soup::prelude::*;

use crate::control::motors::Motors;
use crate::control::moves::{self, Move};

/// _upload_max_active_slots, per kind; also the finished uploads held
/// until played (Python keeps those unbounded, here they're RAM).
const MAX_SLOTS: usize = 4;
/// _upload_ttl_s: a slot left half-way is dropped after this.
const TTL_S: u64 = 300;
/// The protocol's chunk max_length.
const MAX_CHUNK: usize = 16 * 1024;
/// UploadMoveStartCmd's total_chunks bound; audio's is 16384.
const MAX_MOVE_CHUNKS: u32 = 4096;
const MAX_AUDIO_CHUNKS: u32 = 16384;
/// A move's JSON once decoded: past this it's a gzip bomb or a runaway.
const MAX_MOVE_BYTES: usize = 64 * 1024 * 1024;
/// _MAX_AUDIO_UPLOAD_WIRE_BYTES: the sound routes' 25 MiB, base64'd.
const MAX_AUDIO_WIRE: usize = (25 * 1024 * 1024) * 4 / 3;

#[derive(Debug, Deserialize)]
#[serde(tag = "type", rename_all = "snake_case")]
pub enum Command {
    UploadMoveStart {
        upload_id: String,
        total_chunks: u32,
        #[serde(default)]
        encoding: MoveEncoding,
    },
    UploadMoveChunk {
        upload_id: String,
        chunk_index: u32,
        chunk: String,
    },
    UploadMoveFinish {
        upload_id: String,
    },
    UploadAudioStart {
        upload_id: String,
        total_chunks: u32,
    },
    UploadAudioChunk {
        upload_id: String,
        chunk_index: u32,
        chunk: String,
    },
    UploadAudioFinish {
        upload_id: String,
    },
    /// play_frequency and initial_goto_duration are ignored: the motor
    /// loop's tick paces it and a far first frame always glides.
    PlayUploadedMove {
        upload_id: String,
        #[serde(default)]
        audio_lead_ms: f64,
    },
    CancelMove {
        upload_id: String,
    },
    PlayUploadedAudio {
        upload_id: String,
    },
    CancelAudio {
        upload_id: String,
    },
}

#[derive(Debug, Default, Clone, Copy, Deserialize)]
pub enum MoveEncoding {
    #[default]
    #[serde(rename = "json")]
    Json,
    #[serde(rename = "gzip+base64")]
    GzipBase64,
}

/// Chunks being received.
struct Slot {
    total: u32,
    data: String,
    received: u32,
    touched: Instant,
    encoding: MoveEncoding,
}

#[derive(Default)]
struct State {
    moves_in: HashMap<String, Slot>,
    audios_in: HashMap<String, Slot>,
    moves: HashMap<String, (glib::Bytes, Instant)>,
    audios: HashMap<String, (glib::Bytes, Instant)>,
    /// The uploaded move playing, and the standalone audio.
    playing_move: Option<String>,
    playing_audio: Option<(String, gst::Pipeline)>,
}

thread_local! {
    static STATE: RefCell<State> = RefCell::default();
}

/// To /ws/sdk and every data channel, as broadcast_to_all_clients.
fn broadcast(v: serde_json::Value) {
    let text = v.to_string();
    crate::api::sdk::broadcast(&text);
    crate::media::channel::broadcast(&text);
}

fn evict(slots: &mut HashMap<String, Slot>, what: &str) {
    slots.retain(|id, s| {
        let fresh = s.touched.elapsed().as_secs() <= TTL_S;
        if !fresh {
            eprintln!("{what}: evicted stale slot {id}");
        }
        fresh
    });
}

fn start(
    slots: &mut HashMap<String, Slot>,
    what: &str,
    id: String,
    total: u32,
    max: u32,
    encoding: MoveEncoding,
) {
    evict(slots, what);
    if !(1..=max).contains(&total) {
        return eprintln!("{what}_start: {id}: {total} chunks, expected 1-{max}");
    }
    // A second start for an id resets it: a client retries that way.
    if slots.len() >= MAX_SLOTS && !slots.contains_key(&id) {
        return eprintln!("{what}_start: refusing {id}, too many active slots");
    }
    let slot = Slot {
        total,
        data: String::new(),
        received: 0,
        touched: Instant::now(),
        encoding,
    };
    slots.insert(id, slot);
}

/// In order and within bounds, else the slot is dropped.
fn chunk(
    slots: &mut HashMap<String, Slot>,
    what: &str,
    id: &str,
    index: u32,
    chunk: &str,
    max_wire: usize,
) {
    let Some(slot) = slots.get_mut(id) else {
        return eprintln!("{what}_chunk: no slot {id}, dropping chunk {index}");
    };
    let why = if index != slot.received {
        Some(format!(
            "out of order (expected {}, got {index})",
            slot.received
        ))
    } else if index >= slot.total {
        Some(format!("chunk {index} past the declared {}", slot.total))
    } else if chunk.len() > MAX_CHUNK || slot.data.len() + chunk.len() > max_wire {
        Some("too large".to_owned())
    } else {
        None
    };
    if let Some(why) = why {
        slots.remove(id);
        return eprintln!("{what}_chunk: {id}: {why}; dropping the slot");
    }
    slot.data.push_str(chunk);
    slot.received += 1;
    slot.touched = Instant::now();
}

/// The whole payload, if every declared chunk came.
fn finish(slots: &mut HashMap<String, Slot>, what: &str, id: &str) -> Option<Slot> {
    let slot = slots.remove(id).or_else(|| {
        eprintln!("{what}_finish: no slot {id}");
        None
    })?;
    if slot.received != slot.total {
        eprintln!(
            "{what}_finish: {id}: {} of {} chunks",
            slot.received, slot.total
        );
        return None;
    }
    Some(slot)
}

/// gunzip, refusing more than `max` bytes out.
fn gunzip(raw: &[u8], max: usize) -> Result<Vec<u8>, String> {
    let input = gio::MemoryInputStream::from_bytes(&glib::Bytes::from(raw));
    let gz = gio::ZlibDecompressor::new(gio::ZlibCompressorFormat::Gzip);
    let stream = gio::ConverterInputStream::new(&input, &gz);
    let mut out = Vec::new();
    loop {
        let b = stream
            .read_bytes(64 * 1024, gio::Cancellable::NONE)
            .map_err(|e| e.to_string())?;
        if b.is_empty() {
            return Ok(out);
        }
        out.extend_from_slice(&b);
        if out.len() > max {
            return Err(format!("over {max} bytes decoded"));
        }
    }
}

/// The move's JSON from its slot.
fn decode_move(slot: Slot) -> Result<Vec<u8>, String> {
    let json = match slot.encoding {
        MoveEncoding::Json => slot.data.into_bytes(),
        MoveEncoding::GzipBase64 => gunzip(&glib::base64_decode(&slot.data), MAX_MOVE_BYTES)?,
    };
    if json.len() > MAX_MOVE_BYTES {
        return Err(format!("over {MAX_MOVE_BYTES} bytes"));
    }
    Ok(json)
}

#[derive(Deserialize)]
struct Times {
    time: Vec<f64>,
}

/// RecordedMove.duration: first to last timestamp.
fn duration(json: &[u8]) -> Option<f64> {
    let t = serde_json::from_slice::<Times>(json).ok()?.time;
    Some(t.last()? - t.first()?)
}

/// Runs an upload command; none is answered directly.
pub fn handle(motors: &Rc<Motors>, cmd: Command) {
    STATE.with_borrow_mut(|st| match cmd {
        Command::UploadMoveStart {
            upload_id,
            total_chunks,
            encoding,
        } => start(&mut st.moves_in, "upload_move", upload_id, total_chunks, MAX_MOVE_CHUNKS, encoding),
        Command::UploadMoveChunk {
            upload_id,
            chunk_index,
            chunk: c,
        } => chunk(&mut st.moves_in, "upload_move", &upload_id, chunk_index, &c, usize::MAX),
        Command::UploadMoveFinish { upload_id } => {
            let Some(slot) = finish(&mut st.moves_in, "upload_move", &upload_id) else {
                return;
            };
            // Parsed as a move at play time, by reachymoveparse; checked here
            // so a bad upload is reported as missing, as Python's.
            st.moves
                .retain(|_, (_, at)| at.elapsed().as_secs() <= TTL_S);
            if st.moves.len() >= MAX_SLOTS && !st.moves.contains_key(&upload_id) {
                return eprintln!("upload_move_finish: refusing {upload_id}, {MAX_SLOTS} moves already waiting to play");
            }
            match decode_move(slot).and_then(|j| {
                duration(&j).ok_or("not a recorded move".into()).map(|_| j)
            }) {
                Ok(json) => {
                    st.moves
                        .insert(upload_id, (glib::Bytes::from_owned(json), Instant::now()));
                }
                Err(e) => eprintln!("upload_move_finish: {upload_id}: {e}"),
            }
        }
        Command::UploadAudioStart {
            upload_id,
            total_chunks,
        } => {
            st.audios
                .retain(|_, (_, at)| at.elapsed().as_secs() <= TTL_S);
            start(&mut st.audios_in, "upload_audio", upload_id, total_chunks, MAX_AUDIO_CHUNKS, MoveEncoding::Json)
        }
        Command::UploadAudioChunk {
            upload_id,
            chunk_index,
            chunk: c,
        } => chunk(&mut st.audios_in, "upload_audio", &upload_id, chunk_index, &c, MAX_AUDIO_WIRE),
        Command::UploadAudioFinish { upload_id } => {
            st.audios
                .retain(|_, (_, at)| at.elapsed().as_secs() <= TTL_S);
            if st.audios.len() >= MAX_SLOTS && !st.audios.contains_key(&upload_id) {
                st.audios_in.remove(&upload_id);
                return eprintln!("upload_audio_finish: refusing {upload_id}, {MAX_SLOTS} sounds already waiting");
            }
            if let Some(slot) = finish(&mut st.audios_in, "upload_audio", &upload_id) {
                let raw = glib::base64_decode(&slot.data);
                eprintln!("upload_audio_finish: {upload_id}: {} bytes", raw.len());
                st.audios
                    .insert(upload_id, (glib::Bytes::from_owned(raw), Instant::now()));
            }
        }
        Command::PlayUploadedMove {
            upload_id,
            audio_lead_ms,
        } => {
            let audio = st.audios.remove(&upload_id).map(|(a, _)| a);
            let Some((json, _)) = st.moves.remove(&upload_id) else {
                return broadcast(json!({
                    "type": "play_uploaded_move",
                    "upload_id": upload_id,
                    "error": "no such uploaded move (upload first)",
                }));
            };
            if motors.busy() {
                return broadcast(json!({
                    "type": "play_uploaded_move",
                    "upload_id": upload_id,
                    "error": "a move is already running",
                }));
            }
            let has_audio = audio.is_some();
            broadcast(json!({
                "type": "play_uploaded_move",
                "upload_id": upload_id,
                "started": true,
                "duration_s": duration(&json),
                "has_audio": has_audio,
            }));
            st.playing_move = Some(upload_id.clone());
            let what = Move::Recorded {
                json,
                sound: audio,
                torque_off: false,
                lead: audio_lead_ms.clamp(-2000.0, 2000.0) / 1000.0,
            };
            let id = upload_id.clone();
            // play() may call back at once: the state is borrowed here.
            glib::idle_add_local_once({
                let motors = motors.clone();
                move || {
                    moves::play(
                        &motors,
                        what,
                        Box::new(move |m, err| {
                            STATE.with_borrow_mut(|st| {
                                if st.playing_move.as_deref() == Some(&id) {
                                    st.playing_move = None;
                                }
                            });
                            let mut end = json!({"type": "play_uploaded_move", "upload_id": id, "has_audio": has_audio});
                            match err {
                                Some(e) => end["error"] = e.into(),
                                None if m.stopped() => end["cancelled"] = true.into(),
                                None => end["finished"] = true.into(),
                            }
                            // As Python: a song longer than its move ends with it.
                            m.stop_move_sound();
                            broadcast(end);
                        }),
                    )
                }
            });
        }
        Command::CancelMove { upload_id } => {
            if st.playing_move.as_deref() == Some(&upload_id) {
                motors.stop();
            }
        }
        Command::PlayUploadedAudio { upload_id } => {
            let Some((audio, _)) = st.audios.get(&upload_id) else {
                return broadcast(json!({
                    "type": "play_uploaded_audio",
                    "upload_id": upload_id,
                    "error": "no such uploaded audio",
                }));
            };
            // Broadcast first, as play_uploaded_move: the same delta to the
            // speaker in both, so a client's alignment carries over.
            broadcast(json!({"type": "play_uploaded_audio", "upload_id": upload_id, "started": true}));
            let speaker = &motors.speaker;
            // play_sound's rule: a new sound stops the ones playing.
            speaker.stop();
            let sound = speaker.play(audio.clone(), speaker.now() + moves::START_MARGIN);
            st.playing_audio = Some((upload_id, sound));
        }
        Command::CancelAudio { upload_id } => {
            if st.playing_audio.as_ref().is_some_and(|(id, _)| *id == upload_id)
                && let Some((_, sound)) = st.playing_audio.take()
            {
                motors.speaker.stop_one(&sound);
            }
        }
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn slots_with(id: &str, total: u32) -> HashMap<String, Slot> {
        let mut slots = HashMap::new();
        start(
            &mut slots,
            "t",
            id.into(),
            total,
            MAX_MOVE_CHUNKS,
            MoveEncoding::Json,
        );
        slots
    }

    #[test]
    fn chunks_assemble_in_order_only() {
        let mut slots = slots_with("a", 2);
        chunk(&mut slots, "t", "a", 0, "{\"ti", usize::MAX);
        chunk(&mut slots, "t", "a", 1, "me\": [0, 1.5]}", usize::MAX);
        let slot = finish(&mut slots, "t", "a").unwrap();
        assert_eq!(duration(&decode_move(slot).unwrap()), Some(1.5));

        let mut slots = slots_with("b", 2);
        chunk(&mut slots, "t", "b", 1, "x", usize::MAX);
        assert!(slots.is_empty(), "out of order drops the slot");

        let mut slots = slots_with("c", 2);
        chunk(&mut slots, "t", "c", 0, "x", usize::MAX);
        assert!(
            finish(&mut slots, "t", "c").is_none(),
            "a missing chunk fails"
        );
    }

    /// What the JS SDK's gzipBase64 sends.
    fn gzip_base64(text: &str) -> String {
        let gz = gio::ZlibCompressor::new(gio::ZlibCompressorFormat::Gzip, -1);
        let input = gio::MemoryInputStream::from_bytes(&glib::Bytes::from(text.as_bytes()));
        let stream = gio::ConverterInputStream::new(&input, &gz);
        let mut out = Vec::new();
        loop {
            let b = stream.read_bytes(4096, gio::Cancellable::NONE).unwrap();
            if b.is_empty() {
                break;
            }
            out.extend_from_slice(&b);
        }
        glib::base64_encode(&out).to_string()
    }

    #[test]
    fn gzip_base64_moves_decode_and_bombs_dont() {
        let payload = gzip_base64(r#"{"time": [0, 2]}"#);
        let slot = Slot {
            total: 1,
            data: payload.clone(),
            received: 1,
            touched: Instant::now(),
            encoding: MoveEncoding::GzipBase64,
        };
        assert_eq!(duration(&decode_move(slot).unwrap()), Some(2.0));
        assert!(gunzip(&glib::base64_decode(&payload), 4).is_err());
    }
}
