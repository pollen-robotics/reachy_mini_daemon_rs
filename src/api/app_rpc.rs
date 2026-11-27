// SPDX-License-Identifier: Apache-2.0

//! The clients' JSON-RPC to the running app's own /rpc WebSocket
//! (jsonrpc_relay.py's _relay_to_app): one connection, opened on the first
//! call and dropped with the app. Calls go out under a relay id, so two
//! clients' ids can't collide, and come back with theirs; what the app
//! pushes without a pending id (conversation.level, turn, ...) goes to
//! every client.

use std::cell::{Cell, RefCell};
use std::collections::HashMap;

use serde_json::Value;
use soup::prelude::*;

use crate::api::apps::rpc_error;
use crate::api::sdk::Reply;

thread_local! {
    static SESSION: soup::Session = {
        let s = soup::Session::new();
        // _CONNECT_TIMEOUT_S.
        s.set_timeout(5);
        s
    };
    static CONN: RefCell<Option<soup::WebsocketConnection>> = const { RefCell::new(None) };
    /// Calls waiting for the connection.
    static QUEUE: RefCell<Vec<(Value, Reply)>> = const { RefCell::new(Vec::new()) };
    static CONNECTING: Cell<bool> = const { Cell::new(false) };
    /// relay id -> the caller's id and reply.
    static PENDING: RefCell<HashMap<String, (Value, Reply)>> = RefCell::default();
    static NEXT: Cell<u64> = const { Cell::new(0) };
}

/// `http://0.0.0.0:7860/` -> `ws://127.0.0.1:7860/rpc`: listening on every
/// interface means the loopback for us.
fn rpc_url(app_url: &str) -> Option<String> {
    let uri = glib::Uri::parse(app_url, glib::UriFlags::NONE).ok()?;
    let scheme = if uri.scheme() == "https" { "wss" } else { "ws" };
    let host = uri
        .host()
        .filter(|h| !h.is_empty() && h != "0.0.0.0")
        .map_or("127.0.0.1".to_owned(), |h| h.to_string());
    let port = if uri.port() > 0 {
        format!(":{}", uri.port())
    } else {
        String::new()
    };
    Some(format!("{scheme}://{host}{port}/rpc"))
}

fn fail(frame: &Value, reply: &Reply, message: &str, reason: &str) {
    if let Some(id) = frame.get("id").filter(|i| !i.is_null()) {
        reply(rpc_error(id, -32000, message, reason));
    }
}

/// A client's frame for the app. Main loop.
pub fn call(frame: &Value, reply: Reply) {
    if CONN.with_borrow(Option::is_some) {
        return send(frame, reply);
    }
    let Some(url) = crate::api::apps::url().as_deref().and_then(rpc_url) else {
        return fail(frame, &reply, "no app is running", "not_running");
    };
    QUEUE.with_borrow_mut(|q| q.push((frame.clone(), reply)));
    if CONNECTING.replace(true) {
        return;
    }
    let Ok(msg) = soup::Message::new("GET", &url) else {
        CONNECTING.set(false);
        return flush(Err(format!("bad app URL {url}")));
    };
    let session = SESSION.with(Clone::clone);
    glib::MainContext::default().spawn_local(async move {
        let conn = session
            .websocket_connect_async_future(&msg, None, &[], glib::Priority::DEFAULT)
            .await;
        CONNECTING.set(false);
        match conn {
            Ok(conn) => {
                eprintln!("apps: relay connected to {url}");
                // WebsocketDataType::Text
                conn.connect_message(|_, kind, bytes| {
                    if kind == 1 {
                        from_app(bytes);
                    }
                });
                conn.connect_closed(|_| dropped());
                CONN.set(Some(conn));
                flush(Ok(()));
            }
            Err(e) => flush(Err(format!("cannot reach app /rpc at {url}: {e}"))),
        }
    });
}

fn flush(connected: Result<(), String>) {
    for (frame, reply) in QUEUE.take() {
        match &connected {
            Ok(()) => send(&frame, reply),
            Err(e) => fail(&frame, &reply, e, "app_unavailable"),
        }
    }
}

fn send(frame: &Value, reply: Reply) {
    let mut out = frame.clone();
    if let Some(id) = frame.get("id").filter(|i| !i.is_null()) {
        let n = NEXT.get() + 1;
        NEXT.set(n);
        let relay_id = format!("relay-{n}");
        out["id"] = relay_id.clone().into();
        PENDING.with_borrow_mut(|p| p.insert(relay_id, (id.clone(), reply)));
    }
    CONN.with_borrow(|c| {
        if let Some(c) = c {
            c.send_text(&out.to_string());
        }
    });
}

/// _on_app_frame: a reply to its caller, anything else to every client.
fn from_app(bytes: &glib::Bytes) {
    let Ok(mut msg) = serde_json::from_slice::<Value>(bytes) else {
        return;
    };
    let pending = msg["id"]
        .as_str()
        .and_then(|rid| PENDING.with_borrow_mut(|p| p.remove(rid)));
    match pending {
        Some((id, reply)) => {
            msg["id"] = id;
            reply(msg);
        }
        None => {
            let text = String::from_utf8_lossy(bytes);
            crate::api::sdk::broadcast(&text);
            crate::media::channel::broadcast(&text);
        }
    }
}

/// The connection is gone: calls in flight fail rather than hang.
fn dropped() {
    CONN.set(None);
    for (id, reply) in PENDING.take().into_values() {
        reply(rpc_error(
            &id,
            -32000,
            "app connection lost",
            "app_unavailable",
        ));
    }
}

/// The app stopped: its connection goes. Main loop.
pub fn forget() {
    if let Some(c) = CONN.take() {
        c.close(1000, None);
    }
    dropped();
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_app_listens_on_the_loopback() {
        assert_eq!(
            rpc_url("http://0.0.0.0:7860/").as_deref(),
            Some("ws://127.0.0.1:7860/rpc")
        );
        assert_eq!(
            rpc_url("https://localhost:8443").as_deref(),
            Some("wss://localhost:8443/rpc")
        );
    }
}
