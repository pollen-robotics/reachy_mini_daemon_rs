// SPDX-License-Identifier: Apache-2.0

//! Back to sleep, limp, once nobody drives the robot: the Python daemon's
//! idle reset when the last client is gone, and Daemon.stop's reset_to_sleep
//! at exit. Python triggers on its app lock; until phase 4 brings one, the
//! last `/ws/sdk` client or data-channel peer leaving does. Apps that sleep
//! with the SDK's client-side goto_sleep (the conversation app) leave the
//! motors powered: this is what turns them off.

use std::cell::{Cell, RefCell};
use std::rc::Rc;
use std::time::{Duration, Instant};

use gstreachymini::pose::{SLEEP_HEAD_POSE, magic_distance};

use crate::api::protocol::MotorControlMode;
use crate::control::motors::Motors;
use crate::control::moves;

/// IDLE_RESET_DEBOUNCE_S: a quick reconnect cancels before any motion.
const GRACE: Duration = Duration::from_millis(1500);
/// SLEEP_POSE_MAGIC_ATOL.
const AT_SLEEP: f64 = 10.0;

thread_local! {
    static MOTORS: RefCell<Option<Rc<Motors>>> = const { RefCell::new(None) };
    static CLIENTS: Cell<usize> = const { Cell::new(0) };
    static PENDING: RefCell<Option<glib::SourceId>> = const { RefCell::new(None) };
    /// The reset's own move is playing: a new client cuts it, as Python's
    /// cancelled task lets the newcomer take over.
    static RESETTING: Cell<bool> = const { Cell::new(false) };
    /// The daemon is quitting: its reset is not a newcomer's to cut, or the
    /// head stays powered wherever the cut left it.
    static EXITING: Cell<bool> = const { Cell::new(false) };
    /// No idle reset before then: a requested app stop resets the robot
    /// itself, and its app leaving must not put it to sleep (#1488).
    static QUIET_UNTIL: Cell<Option<Instant>> = const { Cell::new(None) };
}

/// No idle reset for `d`, plus the grace of a client leaving at its end:
/// the caller resets the robot itself. Main loop.
pub fn hold_off(d: Duration) {
    QUIET_UNTIL.set(Some(Instant::now() + d + GRACE * 2));
}

/// Daemon.stop's reset_to_sleep, which no client cuts. Main loop.
pub fn reset_for_exit(m: &Rc<Motors>, done: impl FnOnce() + 'static) {
    EXITING.set(true);
    reset_to_sleep(m, done);
}

/// Main loop, at startup.
pub fn init(motors: &Rc<Motors>) {
    MOTORS.set(Some(motors.clone()));
}

/// _already_idle: limp at the sleep pose. Limp anywhere else is the crashed
/// app's signature, which needs the reset.
fn already_idle(m: &Motors) -> bool {
    let (_, pose) = m.measured();
    m.mode() == MotorControlMode::Disabled
        && pose.len() >= 16
        && magic_distance(&pose, &SLEEP_HEAD_POSE) <= AT_SLEEP
}

/// stop_running_move + _quiesce_aim_sources: a move left running (an app
/// stopped mid-goto, an upload outliving its phone) would hold off the reset's
/// own, and wobbling, speech offsets or tracking would fight it. Main loop.
pub async fn quiesce(m: &Motors) {
    m.stop();
    for _ in 0..20 {
        if !m.busy() {
            break;
        }
        glib::timeout_future(Duration::from_millis(100)).await;
    }
    m.set_wobbling(false);
    crate::media::tracking::set(false, 0.0);
}

/// reset_to_sleep: the running move stopped, torque on (pinned, nothing
/// snaps), then goto_sleep, which glides to its first frame and ends limp.
/// `done` runs once over. Main loop.
pub fn reset_to_sleep(m: &Rc<Motors>, done: impl FnOnce() + 'static) {
    if already_idle(m) {
        return done();
    }
    RESETTING.set(true);
    let m = m.clone();
    glib::MainContext::default().spawn_local(async move {
        quiesce(&m).await;
        // A client joined meanwhile: it drives the robot now.
        if !RESETTING.get() {
            return done();
        }
        sleep(&m, done);
    });
}

fn sleep(m: &Rc<Motors>, done: impl FnOnce() + 'static) {
    m.set_torque(true, None);
    moves::play(
        m,
        moves::goto_sleep(m),
        Box::new(move |_, err| {
            RESETTING.set(false);
            if let Some(e) = err {
                eprintln!("idle: no sleep: {e}");
            }
            done()
        }),
    );
}

/// A client connected: no reset now. Main loop.
pub fn client_joined() {
    CLIENTS.set(CLIENTS.get() + 1);
    if let Some(id) = PENDING.take() {
        id.remove();
    }
    if !EXITING.get()
        && RESETTING.replace(false)
        && let Some(m) = MOTORS.with_borrow(Clone::clone)
    {
        m.stop();
    }
}

/// A client left; the last one starts the grace period. Main loop.
pub fn client_left() {
    CLIENTS.set(CLIENTS.get().saturating_sub(1));
    if CLIENTS.get() > 0 {
        return;
    }
    if let Some(id) = PENDING.take() {
        id.remove();
    }
    let id = glib::timeout_add_local_once(GRACE, || {
        PENDING.take();
        if CLIENTS.get() > 0 || QUIET_UNTIL.get().is_some_and(|t| Instant::now() < t) {
            return;
        }
        if let Some(m) = MOTORS.with_borrow(Clone::clone)
            && !already_idle(&m)
        {
            eprintln!("idle: no client left, back to sleep");
            reset_to_sleep(&m, || ());
        }
    });
    PENDING.set(Some(id));
}
