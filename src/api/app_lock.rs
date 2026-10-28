// SPDX-License-Identifier: Apache-2.0

//! RobotAppLock (daemon/robot_app_lock.py), the managed app slot: a local
//! app, which the sidecar's AppManager takes and gives back over loopback,
//! or a remote session through central (media/channel.rs, the central peers
//! admitted while no app ran). A local app evicting them leaves the ending,
//! with the relay's reason, to the signalling server, which sees `evicted`
//! in `/internal/sessions`.
//!
//! A running app counts as a client: the idle reset waits for it to exit,
//! as Python's on-became-free handler did.

use std::cell::RefCell;

use serde::Deserialize;
use serde_json::json;

use crate::api::rest::{error, reply, route};

thread_local! {
    static APP: RefCell<Option<String>> = const { RefCell::new(None) };
}

/// A local app holds the slot.
pub fn held() -> bool {
    APP.with_borrow(Option::is_some)
}

#[derive(Deserialize)]
struct Acquire {
    name: String,
    /// try_acquire_local, acquire_local_evicting_remote,
    /// acquire_local_keeping_remote.
    mode: Mode,
}

#[derive(Deserialize, PartialEq, Debug)]
#[serde(rename_all = "lowercase")]
enum Mode {
    Try,
    Evict,
    Keep,
}

/// The slot to `a`, or why not. Main loop.
fn acquire(a: Acquire) -> Result<(), &'static str> {
    if let Some(holder) = APP.with_borrow(Clone::clone) {
        eprintln!("app lock: {} refused, {holder} runs", a.name);
        return Err("A local app is already running");
    }
    if a.mode == Mode::Try && crate::media::channel::remote_holds() {
        eprintln!(
            "app lock: {} refused, a remote session holds the robot",
            a.name
        );
        return Err("The robot app slot is already in use");
    }
    crate::media::channel::release_holders(a.mode == Mode::Evict);
    eprintln!("app lock: {} ({:?})", a.name, a.mode);
    APP.set(Some(a.name));
    crate::control::idle::client_joined();
    Ok(())
}

/// Idempotent, whoever asks: release_local releases on a holder mismatch
/// too. Also the sidecar exiting: its app's release would never come.
pub fn release() {
    if let Some(name) = APP.take() {
        eprintln!("app lock: {name} released");
        crate::control::idle::client_left();
    }
}

pub fn register(server: &soup::Server) {
    route(server, "POST", "/internal/app-lock/acquire", |msg, _| {
        let body = msg.request_body().and_then(|b| b.flatten());
        let Ok(a) = serde_json::from_slice::<Acquire>(body.as_deref().unwrap_or_default()) else {
            return error(msg, 422, "Expected {name, mode: try|evict|keep}");
        };
        match acquire(a) {
            Ok(()) => reply(msg, 200, &json!({})),
            Err(why) => error(msg, 409, why),
        }
    });
    route(server, "POST", "/internal/app-lock/release", |msg, _| {
        release();
        reply(msg, 200, &json!({}));
    });
}

#[cfg(test)]
mod tests {
    use super::*;

    fn a(name: &str, mode: Mode) -> Acquire {
        Acquire {
            name: name.into(),
            mode,
        }
    }

    /// One app at a time, whatever the mode; freed, the slot takes the next.
    #[test]
    fn one_app_holds_the_slot() {
        assert!(!held());
        assert_eq!(acquire(a("one", Mode::Try)), Ok(()));
        assert!(held());
        for mode in [Mode::Try, Mode::Evict, Mode::Keep] {
            assert_eq!(
                acquire(a("two", mode)),
                Err("A local app is already running")
            );
        }
        // release() but its idle grace timer, which wants the main loop.
        APP.take();
        assert_eq!(acquire(a("two", Mode::Evict)), Ok(()));
        APP.take();
    }
}
