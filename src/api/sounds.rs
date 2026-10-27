// SPDX-License-Identifier: Apache-2.0

//! The media routes (routers/media.py): play_sound and stop_sound on the
//! speaker, the uploads in /tmp/reachy_mini_sounds, the media status, and
//! release/acquire, lending the camera to an app.
//! The SDK's sound assets ship in the binary, as Ogg, under the names apps
//! ask for ("wake_up.wav").

use std::path::{Path, PathBuf};
use std::rc::Rc;

use gst::prelude::*;
use serde::{Deserialize, Serialize};
use soup::prelude::*;
use utoipa::{OpenApi, ToSchema};

use crate::api::rest::{HttpError, error, reply, route};
use crate::control::motors::{Motors, make};

#[derive(OpenApi)]
#[openapi(paths(
    media_status,
    release_media,
    acquire_media,
    clear_incoming_audio,
    play_sound,
    stop_sound,
    list_sounds,
    delete_sound,
    upload_sound
))]
pub struct SoundApi;

/// routers/media.py's SOUNDS_TMP_DIR.
const UPLOADS: &str = "/tmp/reachy_mini_sounds";
/// ALLOWED_SOUND_EXTENSIONS: what an upload may be called.
const EXTENSIONS: [&str; 8] = ["wav", "mp3", "ogg", "oga", "opus", "flac", "m4a", "aac"];
/// MAX_SOUND_UPLOAD_BYTES, also the largest file play_sound reads. The
/// guard caps every request body at it too.
const MAX_BYTES: u64 = 25 * 1024 * 1024;

/// reachy_mini/assets' sounds, by the name apps use.
const ASSETS: [(&str, &[u8]); 6] = [
    (
        "confused1.wav",
        include_bytes!("../../sounds/confused1.ogg"),
    ),
    ("count.wav", include_bytes!("../../sounds/count.ogg")),
    ("dance1.wav", include_bytes!("../../sounds/dance1.ogg")),
    ("go_sleep.wav", include_bytes!("../../sounds/go_sleep.ogg")),
    (
        "impatient1.wav",
        include_bytes!("../../sounds/impatient1.ogg"),
    ),
    ("wake_up.wav", include_bytes!("../../sounds/wake_up.ogg")),
];

pub fn asset(name: &str) -> Option<glib::Bytes> {
    ASSETS
        .iter()
        .find(|(n, _)| *n == name)
        .map(|(_, b)| glib::Bytes::from_static(b))
}

/// A plain file name: no directory, not `.` or `..`.
fn plain_name(name: &str) -> bool {
    !name.is_empty() && name != "." && name != ".." && !name.contains(['/', '\\'])
}

/// A regular file of at most MAX_BYTES (not a device that never ends).
fn read_file(path: &Path) -> Option<glib::Bytes> {
    let meta = std::fs::metadata(path).ok()?;
    (meta.is_file() && meta.len() <= MAX_BYTES)
        .then(|| std::fs::read(path).ok().map(glib::Bytes::from_owned))
        .flatten()
}

/// play_sound's `file`, as routers/media.py resolves it: an upload's name,
/// else a path on the robot, else an asset name.
fn resolve(file: &str) -> Option<glib::Bytes> {
    let upload = plain_name(file).then(|| read_file(&Path::new(UPLOADS).join(file)));
    upload
        .flatten()
        .or_else(|| {
            Path::new(file)
                .is_absolute()
                .then(|| read_file(Path::new(file)))
                .flatten()
        })
        .or_else(|| asset(file))
}

/// Decodes the start of `path` to audio (is_valid_audio_file, in GStreamer):
/// `done(true)` once audio reaches the sink, `done(false)` on an error, on
/// no audio stream, or after 5 s. Main loop only.
fn probe(path: &Path, done: impl FnOnce(bool) + 'static) {
    let pipeline = gst::Pipeline::new();
    let src = make("filesrc", "src");
    src.set_property("location", path);
    let decode = make("decodebin", "decode");
    let sink = make("fakesink", "sink");
    pipeline.add_many([&src, &decode, &sink]).unwrap();
    src.link(&decode).unwrap();
    let sink_pad = sink.static_pad("sink").unwrap();
    // Only an audio stream is linked: a video-only file fails as not-linked.
    decode.connect_pad_added(move |_, pad| {
        let audio = pad
            .current_caps()
            .and_then(|c| c.structure(0).map(|s| s.name().starts_with("audio/")))
            .unwrap_or(false);
        if audio && !sink_pad.is_linked() {
            let _ = pad.link(&sink_pad);
        }
    });
    let done = Rc::new(std::cell::RefCell::new(Some(done)));
    let finish = {
        let (pipeline, done) = (pipeline.clone(), done.clone());
        move |valid: bool| {
            let _ = pipeline.set_state(gst::State::Null);
            if let Some(done) = done.borrow_mut().take() {
                done(valid);
            }
        }
    };
    let on_bus = finish.clone();
    let watch = pipeline
        .bus()
        .unwrap()
        .add_watch_local(move |_, msg| {
            let valid = match msg.view() {
                // Prerolled: a buffer of decoded audio reached the sink.
                gst::MessageView::AsyncDone(_) => true,
                gst::MessageView::Error(_) | gst::MessageView::Eos(_) => false,
                _ => return glib::ControlFlow::Continue,
            };
            on_bus(valid);
            glib::ControlFlow::Break
        })
        .expect("bus watch");
    glib::timeout_add_local_once(std::time::Duration::from_secs(5), move || {
        drop(watch);
        finish(false);
    });
    if pipeline.set_state(gst::State::Paused).is_err() {
        // The bus has the error; the watch answers.
    }
}

#[derive(Serialize, ToSchema)]
struct MediaStatus {
    available: bool,
    released: bool,
    no_media: bool,
}

/// routers/media.py's PlaySoundRequest.
#[derive(Deserialize, ToSchema)]
struct PlaySound {
    /// An uploaded file's name, a path on the robot, or an asset name.
    file: String,
}

#[derive(Serialize, ToSchema)]
struct Status {
    status: &'static str,
}

#[derive(Serialize, ToSchema)]
struct SoundFiles {
    files: Vec<String>,
}

#[derive(Serialize, ToSchema)]
struct Uploaded {
    status: &'static str,
    /// Where it is on the robot: what play_sound takes.
    path: String,
}

const OK: Status = Status { status: "ok" };

/// Get the current media status.
#[utoipa::path(get, path = "/api/media/status", responses((status = 200, body = MediaStatus)))]
fn media_status() -> MediaStatus {
    MediaStatus {
        available: crate::media::running(),
        released: crate::media::released(),
        no_media: !crate::media::available(),
    }
}

/// Release camera and audio hardware for direct client access.
#[utoipa::path(post, path = "/api/media/release", responses((status = 200, body = Status)))]
fn release_media(media: &crate::media::Media) -> Status {
    media.release();
    OK
}

/// Drop audio received from WebRTC clients that is queued for the speaker
/// (barge-in: the robot stops speaking at once).
#[utoipa::path(post, path = "/api/media/clear_incoming_audio", responses((status = 200, body = Status)))]
fn clear_incoming_audio(media: &crate::media::Media) -> Status {
    media.clear_incoming_audio();
    OK
}

/// Re-acquire camera and audio hardware.
#[utoipa::path(
    post,
    path = "/api/media/acquire",
    responses((status = 200, body = Status), (status = 500, body = HttpError))
)]
fn acquire_media(msg: &soup::ServerMessage, media: &Rc<crate::media::Media>) {
    match media.acquire() {
        Ok(()) => reply(msg, 200, &OK),
        // Python answered ok regardless.
        Err(_) => error(msg, 500, "the camera did not start again"),
    }
}

/// Play a sound file on the robot's speaker, stopping the one playing.
#[utoipa::path(
    post,
    path = "/api/media/play_sound",
    request_body = PlaySound,
    responses((status = 200, body = Status), (status = 404, body = HttpError), (status = 422, body = HttpError))
)]
fn play_sound(msg: &soup::ServerMessage, motors: &Motors) {
    let body = msg.request_body().and_then(|b| b.flatten());
    let Ok(req) = serde_json::from_slice::<PlaySound>(body.as_deref().unwrap_or_default()) else {
        return error(msg, 422, "body must be {\"file\": ...}");
    };
    if !play(motors, &req.file) {
        // Python answered ok and only logged it.
        return error(msg, 404, NO_SUCH_SOUND);
    }
    reply(msg, 200, &OK)
}

pub const NO_SUCH_SOUND: &str = "no such sound: not uploaded, not a file, not an asset";

/// Plays `file` (see resolve), stopping the sounds playing; false if
/// there's no such sound.
pub fn play(motors: &Motors, file: &str) -> bool {
    let Some(sound) = resolve(file) else {
        return false;
    };
    let speaker = &motors.speaker;
    speaker.stop();
    speaker.play(sound, speaker.now() + crate::control::moves::START_MARGIN);
    true
}

/// Stop the sounds playing.
#[utoipa::path(post, path = "/api/media/stop_sound", responses((status = 200, body = Status)))]
fn stop_sound(motors: &Motors) -> Status {
    motors.speaker.stop();
    OK
}

/// List sound files in the daemon's temporary sound directory.
#[utoipa::path(get, path = "/api/media/sounds", responses((status = 200, body = SoundFiles)))]
fn list_sounds() -> SoundFiles {
    let mut files: Vec<String> = std::fs::read_dir(UPLOADS)
        .into_iter()
        .flatten()
        .flatten()
        .filter(|e| e.file_type().is_ok_and(|t| t.is_file()))
        .filter_map(|e| e.file_name().into_string().ok())
        .collect();
    files.sort();
    SoundFiles { files }
}

/// Delete a sound file from the daemon's temporary sound directory.
#[utoipa::path(
    delete,
    path = "/api/media/sounds/{filename}",
    params(("filename" = String, Path)),
    responses((status = 200, body = Status), (status = 400, body = HttpError), (status = 404, body = HttpError))
)]
fn delete_sound(msg: &soup::ServerMessage, filename: &str) {
    if !plain_name(filename) {
        return error(msg, 400, "Invalid filename");
    }
    let path = Path::new(UPLOADS).join(filename);
    if !path.is_file() {
        return error(msg, 404, "File not found");
    }
    match std::fs::remove_file(&path) {
        Ok(()) => reply(msg, 200, &OK),
        Err(_) => error(msg, 500, "could not delete the file"),
    }
}

/// Upload a sound file (multipart `file`) to the daemon's temporary sound
/// directory: a known audio extension, at most 25 MiB, and audio GStreamer
/// decodes. The reply waits for that check.
#[utoipa::path(
    post,
    path = "/api/media/sounds/upload",
    request_body(content_type = "multipart/form-data", content = String, description = "a `file` part"),
    responses((status = 200, body = Uploaded), (status = 400, body = HttpError), (status = 413, body = HttpError))
)]
fn upload_sound(msg: &soup::ServerMessage) {
    let (Some(headers), Some(body)) = (
        msg.request_headers(),
        msg.request_body().and_then(|b| b.flatten()),
    ) else {
        return error(msg, 400, "Filename is required");
    };
    if body.len() as u64 > MAX_BYTES {
        return error(msg, 413, "Sound file too large");
    }
    let Some(mut parts) = soup::Multipart::from_message(&headers, &body) else {
        return error(msg, 400, "expected a multipart/form-data body");
    };
    let file = (0..parts.length())
        .filter_map(|i| parts.part(i))
        .find_map(|(h, data)| {
            let (_, params) = h.content_disposition()?;
            (params.get("name").map(String::as_str) == Some("file"))
                .then(|| (params.get("filename").cloned().unwrap_or_default(), data))
        });
    let Some((filename, data)) = file else {
        return error(msg, 400, "Filename is required");
    };
    // Path(filename).name: the last component only.
    let name = filename
        .rsplit(['/', '\\'])
        .next()
        .unwrap_or_default()
        .to_owned();
    if !plain_name(&name) {
        return error(msg, 400, "Invalid filename");
    }
    let extension = Path::new(&name)
        .extension()
        .and_then(|e| e.to_str())
        .map(str::to_ascii_lowercase);
    if !extension.is_some_and(|e| EXTENSIONS.contains(&e.as_str())) {
        return error(
            msg,
            400,
            "Unsupported file extension; allowed: .aac, .flac, .m4a, .mp3, .oga, .ogg, .opus, .wav",
        );
    }
    // Probed under a temporary name: only valid audio gets the public one.
    let _ = std::fs::create_dir_all(UPLOADS);
    let temp = PathBuf::from(UPLOADS).join(format!(".{}.upload", glib::uuid_string_random()));
    if std::fs::write(&temp, &data).is_err() {
        return error(msg, 500, "could not store the upload");
    }
    let dest = PathBuf::from(UPLOADS).join(&name);
    msg.pause();
    let msg = msg.clone();
    probe(&temp.clone(), move |valid| {
        if valid && std::fs::rename(&temp, &dest).is_ok() {
            let path = dest.to_string_lossy().into_owned();
            reply(&msg, 200, &Uploaded { status: "ok", path });
        } else {
            let _ = std::fs::remove_file(&temp);
            error(&msg, 400, "Unsupported or invalid audio file");
        }
        msg.unpause();
    });
}

/// Adds the routes to `server`.
pub fn register(server: &soup::Server, motors: Rc<Motors>, media: Rc<crate::media::Media>) {
    let m = media.clone();
    route(
        server,
        "POST",
        "/api/media/clear_incoming_audio",
        move |msg, _| reply(msg, 200, &clear_incoming_audio(&m)),
    );
    let m = media.clone();
    route(server, "POST", "/api/media/release", move |msg, _| {
        reply(msg, 200, &release_media(&m))
    });
    route(server, "POST", "/api/media/acquire", move |msg, _| {
        acquire_media(msg, &media)
    });
    route(server, "GET", "/api/media/status", |msg, _| {
        reply(msg, 200, &media_status())
    });
    let m = motors.clone();
    route(server, "POST", "/api/media/play_sound", move |msg, _| {
        play_sound(msg, &m)
    });
    route(server, "POST", "/api/media/stop_sound", move |msg, _| {
        reply(msg, 200, &stop_sound(&motors))
    });
    // GET the list, DELETE one file: one path, two methods.
    server.add_handler(Some("/api/media/sounds"), |_, msg, path, _| {
        match (
            msg.method().as_deref(),
            path.strip_prefix("/api/media/sounds"),
        ) {
            (Some("GET"), Some("" | "/")) => reply(msg, 200, &list_sounds()),
            (Some("DELETE"), Some(rest)) if rest.len() > 1 => delete_sound(msg, &rest[1..]),
            _ => error(msg, 405, "Method Not Allowed"),
        }
    });
    route(server, "POST", "/api/media/sounds/upload", |msg, _| {
        upload_sound(msg)
    });
}
