// SPDX-License-Identifier: Apache-2.0

//! Back to sleep, limp, once nobody drives the robot: the Python daemon's
//! idle reset when the last client is gone, and Daemon.stop's reset_to_sleep
//! at exit. Python triggers on its app lock; until phase 4 brings one, the
//! last `/ws/sdk` client or data-channel peer leaving does. Apps that sleep
//! with the SDK's client-side goto_sleep (the conversation app) leave the
//! motors powered: this is what turns them off.

use std::cell::{Cell, RefCell};
use std::rc::Rc;
use std::time::Duration;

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

/// reset_to_sleep: torque on (pinned, nothing snaps), then goto_sleep, which
/// glides to its first frame and ends limp. Waits for a running move first.
/// `done` runs once over. Main loop.
pub fn reset_to_sleep(m: &Rc<Motors>, done: impl FnOnce() + 'static) {
    if already_idle(m) {
        return done();
    }
    if m.busy() {
        let m = m.clone();
        glib::timeout_add_local_once(Duration::from_millis(100), move || reset_to_sleep(&m, done));
        return;
    }
    m.set_torque(true, None);
    RESETTING.set(true);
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
    if RESETTING.get()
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
        if CLIENTS.get() > 0 {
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
