// SPDX-License-Identifier: Apache-2.0

//! The Python sidecar (reachy_mini.daemon.app.sidecar): what the daemon
//! doesn't do yet, the apps, HF sign-in, telemetry settings, update, Wi-Fi
//! and cache. Spawned, and respawned, from `REACHY_SIDECAR` (its command
//! line), it serves 127.0.0.1:8001. Its routes are proxied; the clients'
//! JSON-RPC frames (`apps.*`, a running app's methods) go to its
//! `/internal/rpc` over one WebSocket, each reply back to its caller and
//! each notification to every client. Its AppManager takes the app slot
//! through app_lock.rs.

use std::cell::{Cell, RefCell};
use std::collections::HashMap;
use std::ffi::OsStr;
use std::time::Duration;

use glib::translate::IntoGlib;
use serde_json::{Value, json};
use soup::gio;
use soup::prelude::*;

use crate::api::sdk::Reply;

const BASE: &str = "http://127.0.0.1:8001";
/// Python's routers the daemon doesn't serve.
// shortcut: /update/ws/logs (a WebSocket) isn't proxied; the Rust daemon's
// own update channel replaces it (phase 5).
const PREFIXES: [&str; 6] = [
    "/api/apps",
    "/api/hf-auth",
    "/api/telemetry",
    "/update",
    "/wifi",
    "/cache",
];
const RETRY: Duration = Duration::from_secs(2);
/// Headers of the hop, not of the request; the body's type is set with it.
const SKIP: [&str; 7] = [
    "host",
    "connection",
    "keep-alive",
    "transfer-encoding",
    "content-length",
    "upgrade",
    "content-type",
];

thread_local! {
    static SESSION: soup::Session = soup::Session::new();
    static PROCESS: RefCell<Option<gio::Subprocess>> = const { RefCell::new(None) };
    static RPC: RefCell<Option<soup::WebsocketConnection>> = const { RefCell::new(None) };
    /// Calls waiting for their reply: the caller's own id, and its client.
    static PENDING: RefCell<HashMap<u64, (Value, Reply)>> = RefCell::default();
    static NEXT: Cell<u64> = const { Cell::new(0) };
    /// The daemon is quitting: no respawn.
    static STOPPING: Cell<bool> = const { Cell::new(false) };
}

/// The proxied routes, and the sidecar if `REACHY_SIDECAR` names one.
pub fn start(server: &soup::Server) {
    for prefix in PREFIXES {
        server.add_handler(Some(prefix), |_, msg, path, _| proxy(msg, path));
    }
    let Ok(cmd) = std::env::var("REACHY_SIDECAR") else {
        return eprintln!("sidecar: REACHY_SIDECAR unset, no apps nor HF sign-in");
    };
    spawn(cmd.split_whitespace().map(str::to_owned).collect());
    dial();
}

/// Daemon.stop's app_manager.close: SIGTERM, and the sidecar stops its app.
// shortcut: a daemon killed outright leaves it running, still on :8001.
pub fn stop() {
    STOPPING.set(true);
    if let Some(p) = PROCESS.take() {
        p.send_signal(15 /* SIGTERM */);
    }
}

fn spawn(argv: Vec<String>) {
    if STOPPING.get() {
        return;
    }
    let args: Vec<&OsStr> = argv.iter().map(OsStr::new).collect();
    let process = match gio::Subprocess::newv(&args, gio::SubprocessFlags::NONE) {
        Ok(p) => p,
        Err(e) => return eprintln!("sidecar: {e}"),
    };
    process.wait_async(gio::Cancellable::NONE, move |_| {
        // Taken by stop(): not to be respawned.
        if PROCESS.take().is_some() {
            eprintln!("sidecar: exited, restarting in {RETRY:?}");
            // shortcut: its app, if any, may outlive it (nothing kills a
            // child with its parent); the slot is freed all the same.
            crate::api::app_lock::release();
            glib::timeout_add_local_once(RETRY, move || spawn(argv));
        }
    });
    PROCESS.set(Some(process));
}

/// The JSON-RPC WebSocket, dialed until it holds, again when it drops.
fn dial() {
    let Ok(msg) = soup::Message::new("GET", &format!("{BASE}/internal/rpc")) else {
        return;
    };
    let session = SESSION.with(Clone::clone);
    glib::MainContext::default().spawn_local(async move {
        let conn = match session
            .websocket_connect_async_future(&msg, None, &[], glib::Priority::DEFAULT)
            .await
        {
            Ok(c) => c,
            Err(_) => return redial(),
        };
        eprintln!("sidecar: JSON-RPC connected");
        conn.connect_message(|_, kind, bytes| {
            // WebsocketDataType::Text
            if kind == 1 {
                from_sidecar(bytes);
            }
        });
        conn.connect_closed(|_| {
            eprintln!("sidecar: JSON-RPC closed");
            RPC.set(None);
            for (id, reply) in PENDING.take().into_values() {
                reply(unavailable(&id));
            }
            redial();
        });
        RPC.set(Some(conn));
    });
}

fn redial() {
    glib::timeout_add_local_once(RETRY, dial);
}

/// The relay's error when the sidecar isn't there to answer.
fn unavailable(id: &Value) -> Value {
    json!({
        "jsonrpc": "2.0",
        "id": id,
        "error": {
            "code": -32000,
            "message": "The robot's apps service is not running",
            "data": {"reason": "unavailable"},
        },
    })
}

/// A client's JSON-RPC frame (Backend._jsonrpc_handler). Main loop.
pub fn rpc(frame: &Value, reply: Reply) {
    let id = frame.get("id").filter(|i| !i.is_null()).cloned();
    let sent = RPC.with_borrow(|conn| {
        let conn = conn.as_ref()?;
        let n = NEXT.get() + 1;
        NEXT.set(n);
        if let Some(id) = &id {
            PENDING.with_borrow_mut(|p| p.insert(n, (id.clone(), reply.clone())));
        }
        conn.send_text(&json!({"client": n.to_string(), "frame": frame.to_string()}).to_string());
        Some(())
    });
    if sent.is_none()
        && let Some(id) = id
    {
        reply(unavailable(&id));
    }
}

/// `{client, frame}`: a reply for one caller, or (client null) a
/// notification for every client.
fn from_sidecar(bytes: &glib::Bytes) {
    let Ok(msg) = serde_json::from_slice::<Value>(bytes) else {
        return;
    };
    let frame = msg["frame"].as_str().unwrap_or_default();
    match msg["client"].as_str().and_then(|c| c.parse::<u64>().ok()) {
        Some(n) => {
            if let Some((_, reply)) = PENDING.with_borrow_mut(|p| p.remove(&n)) {
                reply(serde_json::from_str(frame).unwrap_or_default());
            }
        }
        None => {
            crate::api::sdk::broadcast(frame);
            crate::media::channel::broadcast(frame);
        }
    }
}

/// One request through to the sidecar, its answer back as it is.
fn proxy(msg: &soup::ServerMessage, path: &str) {
    let query = msg
        .uri()
        .and_then(|u| u.query())
        .map(|q| format!("?{q}"))
        .unwrap_or_default();
    let method = msg.method().unwrap_or_default();
    let Ok(out) = soup::Message::new(&method, &format!("{BASE}{path}{query}")) else {
        return crate::api::rest::error(msg, 400, "Bad request");
    };
    // The OAuth routes answer redirects for the browser, not for us.
    out.set_flags(soup::MessageFlags::NO_REDIRECT);
    if let (Some(from), Some(to)) = (msg.request_headers(), out.request_headers()) {
        copy_headers(&from, &to);
    }
    if let Some(body) = msg.request_body().and_then(|b| b.flatten())
        && !body.is_empty()
    {
        let kind = msg
            .request_headers()
            .and_then(|h| h.one("Content-Type"))
            .map(|t| t.to_string());
        out.set_request_body_from_bytes(kind.as_deref(), Some(&body));
    }
    msg.pause();
    let (msg, session, path) = (msg.clone(), SESSION.with(Clone::clone), path.to_owned());
    glib::MainContext::default().spawn_local(async move {
        match session
            .send_and_read_future(&out, glib::Priority::DEFAULT)
            .await
        {
            Ok(body) => {
                if let (Some(from), Some(to)) = (out.response_headers(), msg.response_headers()) {
                    copy_headers(&from, &to);
                }
                let kind = out
                    .response_headers()
                    .and_then(|h| h.one("Content-Type"))
                    .map(|t| t.to_string());
                msg.set_status(
                    out.status().into_glib() as u32,
                    out.reason_phrase().as_deref(),
                );
                msg.set_response(kind.as_deref(), soup::MemoryUse::Copy, &body);
            }
            Err(e) => {
                eprintln!("sidecar: {method} {path}: {e}");
                crate::api::rest::error(&msg, 503, "The robot's apps service is not running");
            }
        }
        msg.unpause();
    });
}

fn copy_headers(from: &soup::MessageHeaders, to: &soup::MessageHeaders) {
    from.foreach(|name, value| {
        if !SKIP.contains(&name.to_ascii_lowercase().as_str()) {
            to.append(name, value);
        }
    });
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::rc::Rc;

    fn collect() -> (Reply, Rc<RefCell<Vec<Value>>>) {
        let got = Rc::new(RefCell::new(Vec::new()));
        let g = got.clone();
        (Rc::new(move |v| g.borrow_mut().push(v)), got)
    }

    /// No sidecar: a call is answered at once, with its own id; a
    /// notification isn't answered.
    #[test]
    fn without_a_sidecar_calls_fail_fast() {
        let (reply, got) = collect();
        rpc(
            &json!({"jsonrpc": "2.0", "id": "a7", "method": "apps.status"}),
            reply.clone(),
        );
        rpc(
            &json!({"jsonrpc": "2.0", "method": "conversation.say"}),
            reply,
        );
        let got = got.borrow();
        assert_eq!(got.len(), 1);
        assert_eq!(got[0]["id"], "a7");
        assert_eq!(got[0]["error"]["data"]["reason"], "unavailable");
    }

    /// A reply goes to the call it answers, once; others are left waiting.
    #[test]
    fn replies_find_their_caller() {
        let ((first, got1), (second, got2)) = (collect(), collect());
        PENDING.with_borrow_mut(|p| {
            p.insert(1, (json!(10), first));
            p.insert(2, (json!(20), second));
        });
        let frame = json!({"jsonrpc": "2.0", "id": 20, "result": {"state": "idle"}}).to_string();
        let answer = json!({"client": "2", "frame": frame}).to_string();
        from_sidecar(&glib::Bytes::from(answer.as_bytes()));
        from_sidecar(&glib::Bytes::from(answer.as_bytes()));
        assert!(got1.borrow().is_empty());
        assert_eq!(got2.borrow().len(), 1);
        assert_eq!(got2.borrow()[0]["result"]["state"], "idle");
        assert!(PENDING.with_borrow(|p| p.contains_key(&1) && !p.contains_key(&2)));
    }
}
