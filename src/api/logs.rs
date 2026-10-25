// SPDX-License-Identifier: Apache-2.0

//! The daemon's journal, followed line by line (routers/logs.py and
//! Backend._async_subscribe_logs): to `/logs/ws/daemon` and to a data-channel
//! peer's subscribe_logs. One `journalctl` per follower, a gio subprocess
//! read on the main loop.

use std::cell::{Cell, RefCell};
use std::collections::HashMap;
use std::ffi::OsStr;
use std::rc::Rc;

use serde_json::json;
use soup::gio;
use soup::prelude::*;

use crate::api::sdk::Reply;

const JOURNALCTL: [&str; 9] = [
    "journalctl",
    "-u",
    "reachy-mini-daemon",
    "-b",
    "-f",
    "-n",
    "100",
    "--output",
    "short-iso",
];

/// A running journalctl; dropping it stops it.
pub struct Follow {
    process: gio::Subprocess,
    stopped: Rc<Cell<bool>>,
}

impl Drop for Follow {
    fn drop(&mut self) {
        self.stopped.set(true);
        self.process.force_exit();
    }
}

/// Calls `on_line` with each line, then `on_end` with why if the stream
/// ends by itself (not when the Follow is dropped). None if journalctl
/// can't start; `on_end` has been told.
pub fn follow(
    on_line: impl Fn(&str) + 'static,
    on_end: impl FnOnce(String) + 'static,
) -> Option<Follow> {
    let argv: Vec<&OsStr> = JOURNALCTL.iter().map(OsStr::new).collect();
    let process = match gio::Subprocess::newv(
        &argv,
        gio::SubprocessFlags::STDOUT_PIPE | gio::SubprocessFlags::STDERR_MERGE,
    ) {
        Ok(p) => p,
        Err(e) => {
            on_end(format!("journalctl not found ({e})"));
            return None;
        }
    };
    let stopped = Rc::new(Cell::new(false));
    let lines = gio::DataInputStream::new(&process.stdout_pipe().unwrap());
    let stop = stopped.clone();
    glib::MainContext::default().spawn_local(async move {
        let end = loop {
            match lines.read_line_utf8_future(glib::Priority::DEFAULT).await {
                Ok(Some(line)) => on_line(&line),
                // journalctl -f only ends at shutdown: the client may retry.
                Ok(None) => break "journalctl stream ended".to_owned(),
                Err(e) => break e.to_string(),
            }
        };
        if !stop.get() {
            on_end(end);
        }
    });
    Some(Follow { process, stopped })
}

thread_local! {
    // Data-channel subscribers by peer. Main loop.
    static PEERS: RefCell<HashMap<String, Follow>> = RefCell::default();
}

/// subscribe_logs: LogLineMsg per line to `peer`, a LogStreamErrorMsg when
/// it ends. Subscribing again restarts it (clients resubscribe on reconnect).
pub fn subscribe(peer: &str, reply: Reply) {
    unsubscribe(peer);
    let (on_line, id) = (reply.clone(), peer.to_owned());
    let on_line = move |line: &str| {
        // short-iso: the timestamp, a space, the record.
        let (ts, rest) = line.split_once(' ').unwrap_or(("", line));
        on_line(json!({"type": "log_line", "timestamp": ts, "line": rest}));
    };
    let on_end = move |error: String| {
        PEERS.with_borrow_mut(|p| p.remove(&id));
        reply(json!({"type": "log_stream_error", "error": error}));
    };
    if let Some(f) = follow(on_line, on_end) {
        PEERS.with_borrow_mut(|p| p.insert(peer.to_owned(), f));
    }
}

/// unsubscribe_logs, or the peer left.
pub fn unsubscribe(peer: &str) {
    let gone = PEERS.with_borrow_mut(|p| p.remove(peer));
    drop(gone);
}

/// The media pipeline went down with every peer.
pub fn unsubscribe_all() {
    let gone = PEERS.take();
    drop(gone);
}

/// Adds `/logs/ws/daemon`: each line as a text message.
pub fn register(server: &soup::Server) {
    server.add_websocket_handler(Some("/logs/ws/daemon"), None, &[], |_, _, _, conn| {
        let (c, c_end) = (conn.clone(), conn.clone());
        let follow = follow(
            move |line| {
                let line = line.trim();
                if !line.is_empty() {
                    c.send_text(line);
                }
            },
            move |error| {
                c_end.send_text(&format!("ERROR: Failed to stream logs: {error}"));
                c_end.close(1000, None); // normal closure
            },
        );
        // Held until the client leaves; the line callback holds the connection.
        let follow = RefCell::new(follow);
        conn.connect_closed(move |_| drop(follow.take()));
    });
}
