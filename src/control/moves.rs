// SPDX-License-Identifier: Apache-2.0

//! Moves: goto_target (daemon/backend/abstract.py) and recorded moves
//! (motion/recorded_move.py) the motor pipeline plays, and the /api/move
//! routes (routers/move.py). wake_up and goto_sleep are recorded moves like
//! the emotions (moves/, from scripts/gen_rest_moves.py). One move at a
//! time: a move asked for while one runs fails with an error (Python
//! reported it as finished).

use std::cell::RefCell;
use std::collections::BTreeMap;
use std::path::PathBuf;
use std::rc::Rc;

use gstreachymini::pose::magic_distance;
use serde::{Deserialize, Serialize};
use serde_json::json;
use soup::prelude::*;
use utoipa::{OpenApi, ToSchema};

use crate::api::protocol::GotoTask;
use crate::api::rest::{AnyPose, HttpError, error, reply, route};
use crate::control::motors::{Leg, Motors};

#[derive(OpenApi)]
#[openapi(paths(
    running,
    play_wake_up,
    play_goto_sleep,
    list_recorded_move_dataset,
    play_recorded_move_dataset,
    set_target
))]
pub struct MoveApi;

thread_local! {
    // Main loop only, as sdk's CLIENTS: ws/updates clients, and every open
    // connection (soup closes one nobody holds).
    static LISTENERS: RefCell<Vec<soup::WebsocketConnection>> = const { RefCell::new(Vec::new()) };
    static OPEN: RefCell<Vec<soup::WebsocketConnection>> = const { RefCell::new(Vec::new()) };
    // The /api/move tasks not over yet (routers/move.py's move_tasks).
    static TASKS: RefCell<Vec<String>> = const { RefCell::new(Vec::new()) };
}

// shortcut: shipped in the binary until they're in the emotions library.
const WAKE_UP: &[u8] = include_bytes!("../../moves/wake_up.json");
const WAKE_UP_SOUND: &[u8] = include_bytes!("../../moves/wake_up.ogg");
const GOTO_SLEEP: &[u8] = include_bytes!("../../moves/goto_sleep.json");

/// recorded_move.SOUND_EXTENSIONS: a move's sound is the file beside it with
/// the same name, the first of these found.
const SOUND_EXTENSIONS: [&str; 8] = ["wav", "mp3", "ogg", "oga", "opus", "flac", "m4a", "aac"];

/// How far ahead a move with a sound is scheduled: time to build the move,
/// open the sound device and decode the sound's start before both are due (speaker.rs's test
/// checks nothing is cut). If the main loop runs late past it, the motion
/// starts late while the sound is clipped to stay on time. On the CM4 a
/// first sound reaches PLAYING in 67-80 ms (cold device), later ones in 33.
pub const START_MARGIN: gst::ClockTime = gst::ClockTime::from_mseconds(150);

/// Further than this (magic-mm) from a move's first frame, the head glides
/// there first instead of jumping.
const GLIDE_ABOVE: f64 = 20.0;

/// Called once the move is over, with its error if it couldn't start.
pub type Done = Box<dyn FnOnce(&Rc<Motors>, Option<String>)>;

pub enum Move<'a> {
    Goto(&'a GotoTask),
    /// A RecordedMove JSON and its sound, heard from its first frame.
    /// `torque_off`: disable the motors once it has played and the head has
    /// settled (goto_sleep).
    /// `lead`: seconds the sound starts before the motion (play_move's
    /// audio_lead_s), negative after.
    Recorded {
        json: glib::Bytes,
        sound: Option<glib::Bytes>,
        torque_off: bool,
        lead: f64,
    },
}

/// One goto leg, min-jerk.
fn leg(head: [f64; 16], body_yaw: f64, antennas: [f64; 2], duration: f64) -> Leg {
    Leg {
        head,
        body_yaw,
        antennas,
        duration,
        method: "minjerk",
    }
}

/// ws_server's goto task: Backend.goto_target, a missing part kept. A
/// duration <= 0 plays nothing (Python's loop never runs).
fn goto(start: &[f64], g: &GotoTask) -> Result<Option<Leg>, String> {
    if g.duration <= 0.0 {
        return Ok(None);
    }
    let head = match &g.head {
        Some(h) => h[..]
            .try_into()
            .map_err(|_| "head must be a 4x4 matrix (16 values)")?,
        None => start[..16].try_into().unwrap(),
    };
    let antennas = match &g.antennas {
        Some(a) => a[..].try_into().map_err(|_| "antennas must be 2 angles")?,
        None => [start[17], start[18]],
    };
    let mut goto = leg(head, g.body_yaw.unwrap_or(start[16]), antennas, g.duration);
    goto.method = g.method.nick();
    Ok(Some(goto))
}

/// The first frame of a RecordedMove JSON.
#[derive(Deserialize)]
struct Frame {
    head: [[f64; 4]; 4],
    antennas: Option<[f64; 2]>,
    body_yaw: Option<f64>,
}

#[derive(Deserialize)]
struct Recorded {
    set_target_data: Vec<Frame>,
}

/// The glide to a recorded move's first frame, if the head is far from it:
/// 20 ms per magic-mm, wake_up's lift rule.
fn glide(start: &[f64], json: &[u8]) -> Result<Option<Leg>, String> {
    let rec: Recorded =
        serde_json::from_slice(json).map_err(|e| format!("not a recorded move: {e}"))?;
    let first = rec
        .set_target_data
        .first()
        .ok_or("a recorded move without frames")?;
    let head: [f64; 16] = first.head.concat().try_into().unwrap();
    let distance = magic_distance(start, &head);
    if distance <= GLIDE_ABOVE {
        return Ok(None);
    }
    let antennas = first.antennas.unwrap_or([start[17], start[18]]);
    Ok(Some(leg(
        head,
        first.body_yaw.unwrap_or(start[16]),
        antennas,
        distance * 0.020,
    )))
}

/// Runs `then` once the measured head has stopped (two reads 50 ms apart
/// within 0.5 magic-mm, three times in a row), or after 2 s: the head trails
/// its last target by ~0.3 s on hardware.
fn when_settled(motors: &Rc<Motors>, then: impl FnOnce(&Rc<Motors>) + 'static) {
    let (motors, mut then) = (motors.clone(), Some(then));
    let (mut prev, mut still, mut polls) = (Vec::new(), 0, 0);
    glib::timeout_add_local(std::time::Duration::from_millis(50), move || {
        let (_, pose) = motors.measured();
        still =
            if prev.len() == pose.len() && !pose.is_empty() && magic_distance(&prev, &pose) < 0.5 {
                still + 1
            } else {
                0
            };
        prev = pose;
        polls += 1;
        if still < 3 && polls < 40 {
            return glib::ControlFlow::Continue;
        }
        (then.take().unwrap())(&motors);
        glib::ControlFlow::Break
    });
}

fn seconds(s: f64) -> gst::ClockTime {
    gst::ClockTime::from_nseconds((s * 1e9) as u64)
}

/// Plays `what`; `done` runs once it's over, at once if nothing plays.
pub fn play(motors: &Rc<Motors>, what: Move, done: Done) {
    if motors.busy() {
        return done(motors, Some("a move is already running".into()));
    }
    let (_, start) = motors.measured();
    if start.len() < 19 {
        return done(motors, Some("no measured position yet".into()));
    }
    let (legs, json, sound, torque_off, lead) = match what {
        Move::Goto(g) => match goto(&start, g) {
            Ok(Some(leg)) => (vec![leg], None, None, false, 0.0),
            Ok(None) => return done(motors, None),
            Err(e) => return done(motors, Some(e)),
        },
        Move::Recorded {
            json,
            sound,
            torque_off,
            lead,
        } => match glide(&start, &json) {
            Ok(leg) => (
                leg.into_iter().collect(),
                Some(json),
                sound,
                torque_off,
                lead,
            ),
            Err(e) => return done(motors, Some(e)),
        },
    };
    // A sound starts with the recorded part, after the glide: both are placed
    // at a clock time far enough ahead to be ready by then.
    let scheduled = sound.map(|sound| {
        let speaker = &motors.speaker;
        // A sound leading the motion delays the motion, not the sound's start.
        let at = speaker.now() + START_MARGIN + seconds(lead.max(0.0));
        let glide: f64 = legs.iter().map(|l| l.duration).sum();
        let heard = at + seconds(glide);
        let pipeline = speaker.play(
            sound,
            if lead >= 0.0 {
                heard - seconds(lead)
            } else {
                heard + seconds(-lead)
            },
        );
        (at, pipeline)
    });
    let at = scheduled.as_ref().map(|(at, _)| *at);
    motors.play(
        &start,
        &legs,
        json,
        at,
        Box::new(move |m| {
            // A stopped goto_sleep leaves the head where it is, held.
            if !torque_off || m.stopped() {
                return done(m, None);
            }
            when_settled(m, move |m| {
                m.set_torque(false, None);
                done(m, None)
            })
        }),
    );
    if let Some((_, sound)) = scheduled {
        motors.set_move_sound(sound);
    }
}

/// A dataset's moves by name, from the local HF cache: snapshot_download's
/// layout, `<hub>/datasets--<org>--<name>/snapshots/<refs/main>/`, moves as
/// `*.json` there and in `data/`. None if the name isn't a dataset id or the
/// dataset isn't cached.
fn dataset(name: &str) -> Option<BTreeMap<String, PathBuf>> {
    let repo = crate::control::hub::repo_dir(name)?;
    let rev = std::fs::read_to_string(repo.join("refs/main")).ok()?;
    let dir = repo.join("snapshots").join(rev.trim());
    let mut moves = BTreeMap::new();
    for d in [dir.clone(), dir.join("data")] {
        for entry in std::fs::read_dir(d).into_iter().flatten().flatten() {
            let path = entry.path();
            if path.extension().is_some_and(|e| e == "json")
                && let Some(stem) = path.file_stem().and_then(|s| s.to_str())
            {
                moves.insert(stem.to_owned(), path);
            }
        }
    }
    dir.is_dir().then_some(moves)
}

/// routers/move.py's MoveUUID.
#[derive(Serialize, ToSchema)]
struct MoveUuid {
    uuid: String,
}

/// models.FullBodyTarget.
#[derive(Deserialize, ToSchema)]
struct FullBodyTarget {
    target_head_pose: Option<AnyPose>,
    target_antennas: Option<[f64; 2]>,
    target_body_yaw: Option<f64>,
    #[allow(dead_code)]
    timestamp: Option<String>,
}

#[derive(Serialize, ToSchema)]
struct Status {
    status: &'static str,
    #[serde(skip_serializing_if = "Option::is_none")]
    reason: Option<&'static str>,
}

/// Holds `conn` in `list` until it closes.
fn keep(
    list: &'static std::thread::LocalKey<RefCell<Vec<soup::WebsocketConnection>>>,
    conn: &soup::WebsocketConnection,
) {
    list.with_borrow_mut(|l| l.push(conn.clone()));
    conn.connect_closed(move |c| list.with_borrow_mut(|l| l.retain(|x| x != c)));
}

/// To every /api/move/ws/updates client.
fn notify(kind: &str, uuid: &str, details: &str) {
    let text = json!({"type": kind, "uuid": uuid, "details": details}).to_string();
    LISTENERS.with_borrow_mut(|clients| {
        for c in clients.iter() {
            c.send_text(&text);
        }
    });
}

/// create_move_task: a uuid now, move_started/completed/failed on ws/updates.
fn start_task(motors: &Rc<Motors>, what: Move) -> MoveUuid {
    let uuid = glib::uuid_string_random().to_string();
    TASKS.with_borrow_mut(|t| t.push(uuid.clone()));
    notify("move_started", &uuid, "");
    let id = uuid.clone();
    play(
        motors,
        what,
        Box::new(move |_, err| {
            TASKS.with_borrow_mut(|t| t.retain(|u| *u != id));
            match err {
                None => notify("move_completed", &id, ""),
                Some(e) => notify("move_failed", &id, &e),
            }
        }),
    );
    MoveUuid { uuid }
}

/// Get a list of currently running move tasks.
#[utoipa::path(get, path = "/api/move/running", responses((status = 200, body = Vec<MoveUuid>)))]
fn running() -> Vec<MoveUuid> {
    TASKS.with_borrow(|t| {
        t.iter()
            .map(|uuid| MoveUuid { uuid: uuid.clone() })
            .collect()
    })
}

/// wake_up: up from wherever the head is, with its sound.
pub fn wake_up() -> Move<'static> {
    Move::Recorded {
        json: glib::Bytes::from_static(WAKE_UP),
        sound: Some(glib::Bytes::from_static(WAKE_UP_SOUND)),
        torque_off: false,
        lead: 0.0,
    }
}

/// goto_sleep: down, then the torque off.
pub fn goto_sleep(motors: &Motors) -> Move<'static> {
    // _quiesce_aim_sources: offsets would push the head off the sleep pose.
    crate::media::speaker::set_wobbling(None);
    motors.set_speech_offsets(vec![0.0; 6]);
    Move::Recorded {
        json: glib::Bytes::from_static(GOTO_SLEEP),
        // Backend.goto_sleep plays the asset as the head starts down.
        sound: crate::api::sounds::asset("go_sleep.wav"),
        torque_off: true,
        lead: 0.0,
    }
}

/// The dataset in the cache, downloaded first if it isn't there
/// (RecordedMoves' fallback). False if it can't be had.
pub async fn ensure_dataset(name: &str) -> bool {
    if dataset(name).is_some() {
        return true;
    }
    match crate::control::hub::snapshot(name).await {
        Ok(_) => dataset(name).is_some(),
        Err(e) => {
            eprintln!("hub: {name}: {e}");
            false
        }
    }
}

/// recorded_move.DEFAULT_EMOTIONS_DATASET.
pub const EMOTIONS: &str = "pollen-robotics/reachy-mini-emotions-library";

/// A dataset's move and its sound, from the local cache; else the HTTP
/// status and why.
pub fn recorded(dataset_name: &str, move_name: &str) -> Result<Move<'static>, (u32, &'static str)> {
    let moves = dataset(dataset_name).ok_or((404, "dataset not found"))?;
    let path = moves
        .get(move_name)
        .ok_or((404, "move not found in the dataset"))?;
    let json = std::fs::read(path).map_err(|_| (500, "move file unreadable"))?;
    let sound = SOUND_EXTENSIONS
        .iter()
        .find_map(|ext| std::fs::read(path.with_extension(ext)).ok());
    Ok(Move::Recorded {
        json: glib::Bytes::from_owned(json),
        sound: sound.map(glib::Bytes::from_owned),
        torque_off: false,
        lead: 0.0,
    })
}

/// Request the robot to wake up.
#[utoipa::path(post, path = "/api/move/play/wake_up", responses((status = 200, body = MoveUuid)))]
fn play_wake_up(motors: &Rc<Motors>) -> MoveUuid {
    start_task(motors, wake_up())
}

/// Request the robot to go to sleep: down, then the torque off.
#[utoipa::path(post, path = "/api/move/play/goto_sleep", responses((status = 200, body = MoveUuid)))]
fn play_goto_sleep(motors: &Rc<Motors>) -> MoveUuid {
    start_task(motors, goto_sleep(motors))
}

/// List available recorded moves in a dataset.
#[utoipa::path(
    get,
    path = "/api/move/recorded-move-datasets/list/{dataset_name}",
    params(("dataset_name" = String, Path, description = "HF dataset id, org/name")),
    responses((status = 200, body = Vec<String>), (status = 404, body = HttpError))
)]
fn list_recorded_move_dataset(msg: &soup::ServerMessage, dataset_name: &str) {
    let (m, name) = (msg.clone(), dataset_name.to_owned());
    msg.pause();
    glib::MainContext::default().spawn_local(async move {
        ensure_dataset(&name).await;
        match dataset(&name) {
            Some(moves) => reply(&m, 200, &moves.keys().collect::<Vec<_>>()),
            None => error(&m, 404, "dataset not found"),
        }
        m.unpause();
    });
}

/// Request the robot to play a predefined recorded move from a dataset.
#[utoipa::path(
    post,
    path = "/api/move/play/recorded-move-dataset/{dataset_name}/{move_name}",
    params(
        ("dataset_name" = String, Path, description = "HF dataset id, org/name"),
        ("move_name" = String, Path),
    ),
    responses((status = 200, body = MoveUuid), (status = 404, body = HttpError))
)]
fn play_recorded_move_dataset(
    msg: &soup::ServerMessage,
    motors: &Rc<Motors>,
    dataset_name: &str,
    move_name: &str,
) {
    let (m, motors) = (msg.clone(), motors.clone());
    let (dataset_name, move_name) = (dataset_name.to_owned(), move_name.to_owned());
    msg.pause();
    glib::MainContext::default().spawn_local(async move {
        ensure_dataset(&dataset_name).await;
        match recorded(&dataset_name, &move_name) {
            Ok(what) => reply(&m, 200, &start_task(&motors, what)),
            Err((status, why)) => error(&m, status, why),
        }
        m.unpause();
    });
}

/// Set a single FullBodyTarget; ignored while a move runs.
#[utoipa::path(
    post,
    path = "/api/move/set_target",
    request_body = FullBodyTarget,
    responses((status = 200, body = Status), (status = 422, body = HttpError))
)]
fn set_target(motors: &Motors, t: FullBodyTarget) -> Status {
    if motors.busy() {
        return Status {
            status: "ignored",
            reason: Some("move_running"),
        };
    }
    motors.set_target(
        t.target_head_pose.map(|p| p.matrix().to_vec()),
        t.target_body_yaw,
        t.target_antennas.map(|a| a.to_vec()),
    );
    Status {
        status: "ok",
        reason: None,
    }
}

/// Adds the /api/move routes to `server`.
pub fn register(server: &soup::Server, motors: Rc<Motors>) {
    route(server, "GET", "/api/move/running", |msg, _| {
        reply(msg, 200, &running())
    });
    let m = motors.clone();
    route(server, "POST", "/api/move/play/wake_up", move |msg, _| {
        reply(msg, 200, &play_wake_up(&m))
    });
    let m = motors.clone();
    route(
        server,
        "POST",
        "/api/move/play/goto_sleep",
        move |msg, _| reply(msg, 200, &play_goto_sleep(&m)),
    );
    const LIST: &str = "/api/move/recorded-move-datasets/list/";
    route(server, "GET", LIST, |msg, path| {
        list_recorded_move_dataset(msg, path.strip_prefix(LIST).unwrap_or_default())
    });
    const PLAY: &str = "/api/move/play/recorded-move-dataset/";
    let m = motors.clone();
    route(server, "POST", PLAY, move |msg, path| {
        let rest = path.strip_prefix(PLAY).unwrap_or_default();
        match rest.rsplit_once('/') {
            Some((dataset_name, move_name)) => {
                play_recorded_move_dataset(msg, &m, dataset_name, move_name)
            }
            None => error(msg, 404, "expected <org>/<dataset>/<move>"),
        }
    });
    let m = motors.clone();
    route(server, "POST", "/api/move/set_target", move |msg, _| {
        let body = msg.request_body().and_then(|b| b.flatten());
        match serde_json::from_slice(body.as_deref().unwrap_or_default()) {
            Ok(t) => reply(msg, 200, &set_target(&m, t)),
            Err(_) => error(msg, 422, "body must be a FullBodyTarget"),
        }
    });

    server.add_websocket_handler(Some("/api/move/ws/updates"), None, &[], |_, _, _, conn| {
        keep(&LISTENERS, conn);
    });
    server.add_websocket_handler(
        Some("/api/move/ws/set_target"),
        None,
        &[],
        move |_, _, _, conn| {
            keep(&OPEN, conn);
            let m = motors.clone();
            conn.connect_message(move |conn, _, bytes| {
                match serde_json::from_slice::<FullBodyTarget>(bytes) {
                    Ok(t) => {
                        set_target(&m, t);
                    }
                    Err(e) => conn.send_text(
                        &json!({"status": "error", "detail": e.to_string()}).to_string(),
                    ),
                }
            });
        },
    );
}
