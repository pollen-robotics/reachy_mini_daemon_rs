// SPDX-License-Identifier: Apache-2.0

//! RobotAppLock (daemon/robot_app_lock.py), the managed app slot: a local
//! app (apps.rs) or a remote session through central (media/channel.rs, the
//! central peers admitted while no app ran). A local app evicting them
//! leaves the ending, with the relay's reason, to the signalling server,
//! which sees `evicted` in `/internal/sessions`.
//!
//! A running app counts as a client: the idle reset waits for it to exit,
//! as Python's on-became-free handler did.

use std::cell::RefCell;

thread_local! {
    static APP: RefCell<Option<String>> = const { RefCell::new(None) };
}

/// A local app holds the slot.
pub fn held() -> bool {
    APP.with_borrow(Option::is_some)
}

/// try_acquire_local, acquire_local_evicting_remote,
/// acquire_local_keeping_remote.
#[derive(Clone, Copy, PartialEq, Debug)]
pub enum Mode {
    Try,
    Evict,
    Keep,
}

/// The slot to `name`, or why not. Main loop.
pub fn acquire(name: &str, mode: Mode) -> Result<(), &'static str> {
    if let Some(holder) = APP.with_borrow(Clone::clone) {
        eprintln!("app lock: {name} refused, {holder} runs");
        return Err("A local app is already running");
    }
    if mode == Mode::Try && crate::media::channel::remote_holds() {
        eprintln!("app lock: {name} refused, a remote session holds the robot");
        return Err("The robot app slot is already in use");
    }
    crate::media::channel::release_holders(mode == Mode::Evict);
    eprintln!("app lock: {name} ({mode:?})");
    APP.set(Some(name.to_owned()));
    crate::control::idle::client_joined();
    Ok(())
}

/// Idempotent: the app has exited, however.
pub fn release() {
    if let Some(name) = APP.take() {
        eprintln!("app lock: {name} released");
        crate::control::idle::client_left();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// One app at a time, whatever the mode; freed, the slot takes the next.
    #[test]
    fn one_app_holds_the_slot() {
        assert!(!held());
        assert_eq!(acquire("one", Mode::Try), Ok(()));
        assert!(held());
        for mode in [Mode::Try, Mode::Evict, Mode::Keep] {
            assert_eq!(acquire("two", mode), Err("A local app is already running"));
        }
        // release() but its idle grace timer, which wants the main loop.
        APP.take();
        assert_eq!(acquire("two", Mode::Evict), Ok(()));
        APP.take();
    }
}
