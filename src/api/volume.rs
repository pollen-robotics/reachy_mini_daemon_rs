// SPDX-License-Identifier: Apache-2.0

//! Speaker and microphone volume (routers/volume.py, volume_control_linux's
//! ALSA backend): the Reachy Mini Audio card's mixer through `amixer`, as
//! the Python daemon does; GStreamer has no element for a hardware mixer.
//! Commands run as gio subprocesses: the main loop never waits on them.

use std::ffi::OsStr;
use std::rc::Rc;

use serde::{Deserialize, Serialize};
use soup::gio;
use utoipa::{OpenApi, ToSchema};

use crate::api::rest::{HttpError, error, reply, route};
use crate::control::motors::Motors;

#[derive(OpenApi)]
#[openapi(paths(get_volume, set_volume, get_microphone_volume, set_microphone_volume))]
pub struct VolumeApi;

/// volume_control.SOUND_CARD_NAMES.
const CARD_NAMES: [&str; 2] = ["reachy mini audio", "respeaker"];

#[derive(Clone, Copy, PartialEq)]
pub enum Device {
    Speaker,
    Mic,
}

/// The card's number and name from /proc/asound/cards (` 0 [Audio ]:
/// USB-Audio - Reachy Mini Audio`); None: ALSA's default card.
fn card() -> Option<(String, String)> {
    let cards = std::fs::read_to_string("/proc/asound/cards").ok()?;
    cards.lines().find_map(|line| {
        let (head, name) = line.split_once(" - ")?;
        let number = head.split_whitespace().next()?;
        let ours = CARD_NAMES.iter().any(|n| name.to_lowercase().contains(n));
        (ours && number.bytes().all(|b| b.is_ascii_digit()))
            .then(|| (number.to_owned(), name.trim().to_owned()))
    })
}

/// VolumeResponse's `device`.
fn device_name() -> String {
    card().map_or("Default".into(), |(_, name)| name)
}

/// `amixer [-c card] args`: its stdout if it succeeded.
async fn amixer(args: &[&str]) -> Option<String> {
    let mut argv: Vec<&OsStr> = vec![OsStr::new("amixer")];
    let card = card();
    if let Some((n, _)) = &card {
        argv.extend([OsStr::new("-c"), OsStr::new(n.as_str())]);
    }
    argv.extend(args.iter().map(OsStr::new));
    let p = gio::Subprocess::newv(
        &argv,
        gio::SubprocessFlags::STDOUT_PIPE | gio::SubprocessFlags::STDERR_SILENCE,
    )
    .inspect_err(|e| eprintln!("volume: amixer: {e}"))
    .ok()?;
    let (out, _) = p.communicate_utf8_future(None).await.ok()?;
    p.is_successful()
        .then(|| out.map(|s| s.to_string()).unwrap_or_default())
}

/// _alsa_get_device_controls: the simple controls with playback (speaker)
/// or capture (mic) volume, in amixer's order.
fn controls(scontents: &str, device: Device) -> Vec<String> {
    let capability = if device == Device::Speaker {
        "pvolume"
    } else {
        "cvolume"
    };
    let mut found: Vec<String> = Vec::new();
    let mut current = None;
    for line in scontents.lines() {
        if let Some(rest) = line.strip_prefix("Simple mixer control '") {
            current = rest.split_once('\'').map(|(name, _)| name.to_owned());
        } else if let Some(c) = &current
            && line.contains(capability)
            && !found.contains(c)
        {
            found.push(c.clone());
        }
    }
    found
}

/// The first `[NN%]` on a `Left:` line of `amixer sget`.
fn percent(sget: &str) -> Option<u8> {
    let line = sget
        .lines()
        .find(|l| l.contains("Left:") && l.contains('['))?;
    line.split('[')
        .find_map(|p| p.split_once('%')?.0.parse().ok())
}

/// get_output_volume / get_input_volume: 0-100, None if unreadable.
pub async fn get(device: Device) -> Option<u8> {
    let scontents = amixer(&["scontents"]).await?;
    for control in controls(&scontents, device) {
        if let Some(out) = amixer(&["sget", &format!("{control},0")]).await {
            return percent(&out);
        }
    }
    None
}

/// set_output_volume / set_input_volume, clamped to 0-100: the first
/// control that takes it.
pub async fn set(device: Device, volume: u8) -> bool {
    let Some(scontents) = amixer(&["scontents"]).await else {
        return false;
    };
    let volume = format!("{}%", volume.min(100));
    for control in controls(&scontents, device) {
        if amixer(&["sset", &format!("{control},0"), &volume])
            .await
            .is_some()
        {
            return true;
        }
    }
    false
}

/// _initialize_device: the card's index-1 controls (the USB side's own gain)
/// at 100%, so index 0 is the only volume.
pub fn init() {
    glib::MainContext::default().spawn_local(async {
        let Some(scontents) = amixer(&["scontents"]).await else {
            return;
        };
        for device in [Device::Speaker, Device::Mic] {
            for control in controls(&scontents, device) {
                amixer(&["sset", &format!("{control},1"), "100%"]).await;
            }
        }
    });
}

#[derive(Serialize, ToSchema)]
struct VolumeResponse {
    volume: u8,
    platform: &'static str,
    device: String,
}

#[derive(Deserialize, ToSchema)]
struct VolumeRequest {
    /// 0-100.
    volume: u8,
}

fn response(volume: u8) -> VolumeResponse {
    VolumeResponse {
        volume,
        platform: "Linux",
        device: device_name(),
    }
}

/// Answers `msg` once `f` is done; soup holds the connection meanwhile.
fn later(msg: &soup::ServerMessage, f: impl std::future::Future<Output = ()> + 'static) {
    msg.pause();
    glib::MainContext::default().spawn_local(f);
}

fn read(msg: &soup::ServerMessage, device: Device, failed: &'static str) {
    let m = msg.clone();
    later(msg, async move {
        match get(device).await {
            Some(v) => reply(&m, 200, &response(v)),
            None => error(&m, 500, failed),
        }
        m.unpause();
    });
}

fn write(
    msg: &soup::ServerMessage,
    device: Device,
    failed: &'static str,
    then: impl FnOnce() + 'static,
) {
    let body = msg.request_body().and_then(|b| b.flatten());
    let req = serde_json::from_slice::<VolumeRequest>(body.as_deref().unwrap_or_default())
        .ok()
        .filter(|r| r.volume <= 100);
    let Some(req) = req else {
        return error(msg, 422, "body must be {\"volume\": 0-100}");
    };
    let m = msg.clone();
    later(msg, async move {
        if set(device, req.volume).await {
            reply(&m, 200, &response(req.volume));
            then();
        } else {
            error(&m, 500, failed);
        }
        m.unpause();
    });
}

/// Get the current output volume level.
#[utoipa::path(get, path = "/api/volume/current", responses((status = 200, body = VolumeResponse), (status = 500, body = HttpError)))]
fn get_volume(msg: &soup::ServerMessage) {
    read(msg, Device::Speaker, "Failed to get volume")
}

/// Set the output volume level and play a test sound.
#[utoipa::path(post, path = "/api/volume/set", request_body = VolumeRequest, responses((status = 200, body = VolumeResponse), (status = 422, body = HttpError), (status = 500, body = HttpError)))]
fn set_volume(msg: &soup::ServerMessage, motors: Rc<Motors>) {
    write(msg, Device::Speaker, "Failed to set volume", move || {
        crate::api::sounds::play(&motors, "impatient1.wav");
    })
}

/// Get the current microphone input volume level.
#[utoipa::path(get, path = "/api/volume/microphone/current", responses((status = 200, body = VolumeResponse), (status = 500, body = HttpError)))]
fn get_microphone_volume(msg: &soup::ServerMessage) {
    read(msg, Device::Mic, "Failed to get microphone volume")
}

/// Set the microphone input volume level.
#[utoipa::path(post, path = "/api/volume/microphone/set", request_body = VolumeRequest, responses((status = 200, body = VolumeResponse), (status = 422, body = HttpError), (status = 500, body = HttpError)))]
fn set_microphone_volume(msg: &soup::ServerMessage) {
    write(msg, Device::Mic, "Failed to set microphone volume", || ())
}

/// Adds the /api/volume routes to `server`.
pub fn register(server: &soup::Server, motors: Rc<Motors>) {
    route(server, "GET", "/api/volume/current", |msg, _| {
        get_volume(msg)
    });
    route(server, "POST", "/api/volume/set", move |msg, _| {
        set_volume(msg, motors.clone())
    });
    route(server, "GET", "/api/volume/microphone/current", |msg, _| {
        get_microphone_volume(msg)
    });
    route(server, "POST", "/api/volume/microphone/set", |msg, _| {
        set_microphone_volume(msg)
    });
}

#[cfg(test)]
mod tests {
    use super::*;

    /// `amixer -c 0 scontents` and `sget PCM,0` on a Wireless.
    const SCONTENTS: &str = "Simple mixer control 'PCM',0
  Capabilities: pvolume pswitch
  Mono:
  Front Left: Playback 37 [62%] [-23.00dB] [on]
Simple mixer control 'PCM',1
  Capabilities: pvolume pvolume-joined pswitch pswitch-joined
  Mono: Playback 60 [100%] [0.00dB] [on]
Simple mixer control 'Headset',0
  Capabilities: cvolume cswitch
  Front Left: Capture 60 [100%] [0.00dB] [on]
";

    #[test]
    fn finds_the_controls_and_reads_the_percent() {
        assert_eq!(controls(SCONTENTS, Device::Speaker), ["PCM"]);
        assert_eq!(controls(SCONTENTS, Device::Mic), ["Headset"]);
        assert_eq!(
            percent(&SCONTENTS[..SCONTENTS.find("'PCM',1").unwrap()]),
            Some(62)
        );
        assert_eq!(
            percent("Simple mixer control 'X',0\n  Mono: Playback [50%]"),
            None
        );
    }
}
