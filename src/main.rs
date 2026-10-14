// SPDX-License-Identifier: Apache-2.0

//! Phase 0 spike: can one GLib main loop with libsoup carry the daemon's API?
//!
//! - a SoupServer on :8000 with `/ws/sdk` and `/api/daemon/status`;
//! - a 20 ms timer broadcasting a joint_positions-like JSON to every client;
//! - three WebSocket clients counting messages for 2 s;
//! - an HTTPS streaming GET against the HF central (TLS via glib-networking).
//!
//! Prints the message rate per client and the worst tick gap; exits after 3 s.

use std::cell::{Cell, RefCell};
use std::rc::Rc;
use std::time::{Duration, Instant};

use gio::prelude::*;
use soup::prelude::*;

const CENTRAL: &str = "https://pollen-robotics-reachy-mini-central.hf.space/api/robot-status";

fn main() {
    let main_loop = glib::MainLoop::new(None, false);
    let ctx = glib::MainContext::default();

    // Server side.
    let server = soup::Server::builder().build();
    let clients: Rc<RefCell<Vec<soup::WebsocketConnection>>> = Rc::default();
    {
        let clients = clients.clone();
        server.add_websocket_handler(Some("/ws/sdk"), None, &[], move |_, _, _, conn| {
            clients.borrow_mut().push(conn.clone());
        });
    }
    server.add_handler(Some("/api/daemon/status"), |_, msg, _, _| {
        msg.set_status(200, None);
        msg.set_response(
            Some("application/json"),
            soup::MemoryUse::Copy,
            br#"{"state":"running"}"#,
        );
    });
    server
        .listen_all(8000, soup::ServerListenOptions::empty())
        .expect("listen on :8000");

    // 50 Hz broadcast, serialized once per tick; worst gap between ticks and
    // when it happened, to tell a startup stall from a steady-state one.
    let start = Instant::now();
    let worst_gap = Rc::new(Cell::new((Duration::ZERO, Duration::ZERO)));
    let late = Rc::new(Cell::new(0u32));
    {
        let (clients, worst_gap, late) = (clients.clone(), worst_gap.clone(), late.clone());
        let mut last = Instant::now();
        let mut seq = 0u64;
        glib::timeout_add_local(Duration::from_millis(20), move || {
            let now = Instant::now();
            let gap = now - last;
            if gap > worst_gap.get().0 {
                worst_gap.set((gap, now - start));
            }
            if gap > Duration::from_millis(25) {
                late.set(late.get() + 1);
            }
            last = now;
            seq += 1;
            let json = serde_json::json!({
                "type": "joint_positions",
                "head_joint_positions": [0.0, 0.71, -0.66, 0.51, -0.51, 0.66, -0.71],
                "antennas_joint_positions": [-0.1745, 0.1745],
                "seq": seq,
            })
            .to_string();
            let mut clients = clients.borrow_mut();
            clients.retain(|c| c.state() == soup::WebsocketState::Open);
            for c in clients.iter() {
                c.send_text(&json);
            }
            glib::ControlFlow::Continue
        });
    }

    // Client side: three WebSocket clients, same loop.
    let session = soup::Session::new();
    for i in 0..3 {
        let session = session.clone();
        ctx.spawn_local(async move {
            let msg = soup::Message::new("GET", "ws://127.0.0.1:8000/ws/sdk").unwrap();
            let conn = session
                .websocket_connect_async_future(&msg, None, &[], glib::Priority::DEFAULT)
                .await
                .expect("websocket connect");
            let count = Rc::new(Cell::new(0u32));
            let c = count.clone();
            conn.connect_message(move |_, _, _| c.set(c.get() + 1));
            glib::timeout_future(Duration::from_secs(2)).await;
            println!("client {i}: {} messages in 2 s", count.get());
            conn.close(1000, None);
        });
    }

    // HTTPS streaming read, as the central relay's SSE will do.
    if std::env::var_os("SPIKE_CENTRAL").is_none_or(|v| v != "0") {
        let session = session.clone();
        ctx.spawn_local(async move {
            let msg = soup::Message::new("GET", CENTRAL).unwrap();
            msg.request_headers()
                .unwrap()
                .append("Accept", "text/event-stream");
            match session.send_future(&msg, glib::Priority::DEFAULT).await {
                Ok(stream) => {
                    let (buf, n) = stream
                        .read_future(vec![0u8; 4096], glib::Priority::DEFAULT)
                        .await
                        .map_err(|(_, e)| e)
                        .expect("read body");
                    println!(
                        "central: HTTP {}, first chunk {} bytes: {}",
                        msg.status_code(),
                        n,
                        String::from_utf8_lossy(&buf[..n]).trim()
                    );
                }
                Err(e) => println!("central: {e}"),
            }
        });
    }

    let quit = main_loop.clone();
    glib::timeout_add_local_once(Duration::from_secs(3), move || quit.quit());
    main_loop.run();
    let (gap, at) = worst_gap.get();
    println!(
        "worst tick gap: {:.1} ms at t={:.2} s; {} ticks later than 25 ms",
        gap.as_secs_f64() * 1e3,
        at.as_secs_f64(),
        late.get()
    );
}
