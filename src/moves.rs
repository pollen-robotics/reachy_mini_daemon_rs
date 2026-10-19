// SPDX-License-Identifier: Apache-2.0

//! Moves: goto_target, wake_up and goto_sleep (daemon/backend/abstract.py)
//! as chains of gotos the motor pipeline plays, and the /api/move routes
//! (routers/move.py). One move at a time: a move asked for while one runs
//! plays nothing and is over at once, as Python's _try_start_move.

use std::cell::RefCell;
use std::rc::Rc;

use gstreachymini::pose::{
    IDENTITY, INIT_ANTENNAS, SLEEP_ANTENNAS, SLEEP_HEAD_POSE, create_head_pose, magic_distance,
};
use serde::{Deserialize, Serialize};
use serde_json::json;
use soup::prelude::*;
use utoipa::{OpenApi, ToSchema};

use crate::motors::{Leg, Motors};
use crate::protocol::{GotoTask, MotorControlMode};
use crate::rest::{AnyPose, HttpError, error, reply, route};

#[derive(OpenApi)]
#[openapi(paths(running, play_wake_up, play_goto_sleep, set_target))]
pub struct MoveApi;

thread_local! {
    // Main loop only, as sdk's CLIENTS: ws/updates clients, and every open
    // connection (soup closes one nobody holds).
    static LISTENERS: RefCell<Vec<soup::WebsocketConnection>> = const { RefCell::new(Vec::new()) };
    static OPEN: RefCell<Vec<soup::WebsocketConnection>> = const { RefCell::new(Vec::new()) };
    // The /api/move tasks not over yet (routers/move.py's move_tasks).
    static TASKS: RefCell<Vec<String>> = const { RefCell::new(Vec::new()) };
}

/// Called once the move is over, with its error if it couldn't start.
pub type Done = Box<dyn FnOnce(&Motors, Option<String>)>;

pub enum Move<'a> {
    Goto(&'a GotoTask),
    WakeUp,
    GotoSleep,
}

/// What a move plays from where the head is: the legs, and whether the
/// torque goes off at the end (goto_sleep). None: nothing to play.
type Plan = Option<(Vec<Leg>, bool)>;

// Backend.INIT_TARGET_ATOL and SLEEP_POSE_MAGIC_ATOL.
const INIT_TARGET_ATOL: f64 = 1e-2;
const SLEEP_POSE_MAGIC_ATOL: f64 = 10.0;

fn leg(head: [f64; 16], body_yaw: f64, antennas: [f64; 2], duration: f64) -> Leg {
    Leg {
        head,
        body_yaw,
        antennas,
        duration,
        method: "minjerk",
    }
}

/// The last leg's target, held for `seconds` (Python's asyncio.sleep
/// between gotos).
fn hold(legs: &mut Vec<Leg>, seconds: f64) {
    let mut last = legs.last().unwrap().clone();
    last.duration = seconds;
    legs.push(last);
}

/// The measured state as a leg: where the first goto starts.
fn here(start: &[f64]) -> Leg {
    leg(
        start[..16].try_into().unwrap(),
        start[16],
        [start[17], start[18]],
        0.0,
    )
}

/// ws_server's goto task: Backend.goto_target, a missing part kept. A
/// duration <= 0 plays nothing (Python's loop never runs).
fn goto(start: &[f64], g: &GotoTask) -> Result<Plan, String> {
    if g.duration <= 0.0 {
        return Ok(None);
    }
    let here = here(start);
    let head = match &g.head {
        Some(h) => h[..]
            .try_into()
            .map_err(|_| "head must be a 4x4 matrix (16 values)")?,
        None => here.head,
    };
    let antennas = match &g.antennas {
        Some(a) => a[..].try_into().map_err(|_| "antennas must be 2 angles")?,
        None => here.antennas,
    };
    let mut goto = leg(
        head,
        g.body_yaw.unwrap_or(here.body_yaw),
        antennas,
        g.duration,
    );
    goto.method = g.method.nick();
    Ok(Some((vec![goto], false)))
}

/// Backend.wake_up: stand up, then the roll nod. Stands down when the
/// motors already hold the init pose.
fn wake_up(motors: &Motors) -> Plan {
    let close = |a: &[f64], b: &[f64]| {
        a.iter()
            .zip(b)
            .all(|(a, b)| (a - b).abs() <= INIT_TARGET_ATOL)
    };
    if motors.mode() == MotorControlMode::Enabled
        && motors.held_target().is_some_and(|(head, antennas)| {
            close(&head, &IDENTITY) && close(&antennas, &INIT_ANTENNAS)
        })
    {
        return None;
    }
    // Duration 0: 20 ms per magic-mm, the lift's own rule.
    let mut legs = vec![leg(IDENTITY, 0.0, INIT_ANTENNAS, 0.0)];
    hold(&mut legs, 0.1);
    legs.push(leg(
        create_head_pose(0.0, 0.0, 0.0, 20.0, 0.0, 0.0),
        0.0,
        INIT_ANTENNAS,
        0.2,
    ));
    legs.push(leg(IDENTITY, 0.0, INIT_ANTENNAS, 0.2));
    Some((legs, false))
}

/// Backend.goto_sleep: through init if far from it, down to the sleep pose,
/// a pause, torque off. Already down: the pause alone.
fn goto_sleep(motors: &Motors, start: &[f64]) -> Plan {
    // _quiesce_aim_sources; tracking and wobbling don't exist here yet.
    motors.set_speech_offsets(vec![0.0; 6]);
    let mut legs = vec![here(start)];
    let mut pause = 2.0;
    if magic_distance(start, &SLEEP_HEAD_POSE) > SLEEP_POSE_MAGIC_ATOL {
        if magic_distance(start, &IDENTITY) > 30.0 {
            legs.push(leg(IDENTITY, 0.0, INIT_ANTENNAS, 1.0));
            hold(&mut legs, 0.2);
        }
        legs.push(leg(SLEEP_HEAD_POSE, 0.0, SLEEP_ANTENNAS, 2.0));
    } else {
        pause += 3.0;
    }
    hold(&mut legs, pause);
    // The first leg only marks where the head is.
    legs.remove(0);
    Some((legs, true))
}

/// Plays `what`; `done` runs once it's over, at once if nothing plays.
pub fn play(motors: &Motors, what: Move, done: Done) {
    if motors.busy() {
        return done(motors, None);
    }
    let (_, start) = motors.measured();
    if start.len() < 19 {
        return done(motors, Some("no measured position yet".into()));
    }
    let plan = match what {
        Move::Goto(g) => goto(&start, g),
        Move::WakeUp => Ok(wake_up(motors)),
        Move::GotoSleep => Ok(goto_sleep(motors, &start)),
    };
    match plan {
        Ok(Some((legs, torque_off))) => motors.play(
            &start,
            &legs,
            Box::new(move |m| {
                if torque_off {
                    m.set_torque(false, None);
                }
                done(m, None)
            }),
        ),
        Ok(None) => done(motors, None),
        Err(e) => done(motors, Some(e)),
    }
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
fn start_task(motors: &Motors, what: Move) -> MoveUuid {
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

/// Request the robot to wake up.
#[utoipa::path(post, path = "/api/move/play/wake_up", responses((status = 200, body = MoveUuid)))]
fn play_wake_up(motors: &Motors) -> MoveUuid {
    start_task(motors, Move::WakeUp)
}

/// Request the robot to go to sleep.
#[utoipa::path(post, path = "/api/move/play/goto_sleep", responses((status = 200, body = MoveUuid)))]
fn play_goto_sleep(motors: &Motors) -> MoveUuid {
    start_task(motors, Move::GotoSleep)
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
