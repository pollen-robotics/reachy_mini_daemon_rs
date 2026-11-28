// SPDX-License-Identifier: Apache-2.0

//! media_server's data channels, per WebRTC consumer: `data` (ordered)
//! carries the JS SDK's commands, each answered on it (sdk::handle); `pose`
//! (unordered, no retransmits) is opened on the first subscribe_pose and
//! gets a PoseFrame every 33 ms. Opened lazily because a client older than
//! label routing takes the last channel it's handed for its commands.
//!
//! webrtcsink calls in on its threads; the peers live on the main loop.
//!
//! Each peer's link liveness (media_server.session_idle_seconds) goes to the
//! signalling server's session gate over `GET /internal/sessions`: a ghost
//! (its client vanished) gives way to a new session, a live one keeps the
//! robot.

use std::cell::{Cell, RefCell};
use std::collections::HashMap;
use std::rc::Rc;
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use gst::prelude::*;
use gst_webrtc::WebRTCDataChannel;
use serde_json::json;

use crate::control::motors::Motors;
use crate::media::Media;

/// media_server.POSE_PUSH_INTERVAL_MS.
const POSE_INTERVAL: Duration = Duration::from_millis(33);
/// webrtc_utils.DATA_CHANNEL_MAX_MESSAGE_BYTES: SCTP drops a larger message
/// without a word (64 KiB measured).
const MAX_MESSAGE_BYTES: usize = 60_000;
/// webrtc_utils.DATA_CHANNEL_CHUNK_CHARS.
const CHUNK_CHARS: usize = 4096;
/// central_signaling_relay.SESSION_LINK_IDLE_S: quieter than this, the
/// client is gone.
const LINK_IDLE: Duration = Duration::from_secs(12);

/// The client's last sign of life (its RTCP, a data-channel message);
/// None once it sent an RTCP BYE: it hung up.
type Seen = Arc<Mutex<Option<Instant>>>;

fn alive(seen: &Seen) {
    let mut s = seen.lock().unwrap();
    if s.is_some() {
        *s = Some(Instant::now());
    }
}

struct Peer {
    webrtcbin: gst::Element,
    data: WebRTCDataChannel,
    pose: Option<WebRTCDataChannel>,
    subscribed: bool,
    since: Instant,
    seen: Seen,
    /// A remote session holding the app slot (app_lock): admitted through
    /// central while no local app ran.
    holds: bool,
    /// A local app took the slot from it: the signalling server ends it.
    evicted: bool,
}

thread_local! {
    static PEERS: RefCell<HashMap<String, Peer>> = RefCell::default();
    static CONTEXT: RefCell<Option<(Rc<Motors>, Rc<Media>)>> = const { RefCell::new(None) };
    static POSE_TIMER: Cell<bool> = const { Cell::new(false) };
    static SEQ: Cell<u64> = const { Cell::new(0) };
    /// The daemon is quitting: no links reported any more.
    static LEAVING: Cell<bool> = const { Cell::new(false) };
}

/// The daemon is quitting: `/internal/sessions` answers 503, which the
/// signalling server's next check (each second) takes for the robot going
/// away, ending the central sessions with `robot_stopping` while their link
/// is still up. True if one runs: the media must wait for that, or the
/// client sees its link drop first and re-dials. Main loop.
pub fn leave() -> bool {
    LEAVING.set(true);
    PEERS.with_borrow(|peers| peers.keys().any(|id| id.starts_with("central:")))
}

/// What the commands act on. Main loop, before media starts.
pub fn install(motors: Rc<Motors>, media: Rc<Media>) {
    CONTEXT.set(Some((motors, media)));
}

/// split_for_data_channel: `message` as is, or as ordered message_chunk
/// frames the client joins back.
fn frames(message: &str) -> Vec<String> {
    if message.len() <= MAX_MESSAGE_BYTES {
        return vec![message.to_owned()];
    }
    let id = glib::uuid_string_random().replace('-', "");
    let chars: Vec<char> = message.chars().collect();
    let count = chars.len().div_ceil(CHUNK_CHARS);
    chars
        .chunks(CHUNK_CHARS)
        .enumerate()
        .map(|(index, data)| {
            json!({
                "type": "message_chunk",
                "id": id,
                "index": index,
                "count": count,
                "data": data.iter().collect::<String>(),
            })
            .to_string()
        })
        .collect()
}

fn send(channel: &WebRTCDataChannel, message: &str) {
    for frame in frames(message) {
        channel.send_string(Some(&frame));
    }
}

/// consumer-added, on webrtcsink's thread: the `data` channel, made before
/// the offer so it's negotiated with it.
pub fn added(peer: &str, webrtcbin: &gst::Element) {
    let options = gst::Structure::builder("options")
        .field("ordered", true)
        .build();
    let Some(data) = webrtcbin
        .emit_by_name::<Option<WebRTCDataChannel>>("create-data-channel", &[&"data", &options])
    else {
        return eprintln!("media: no data channel for {peer}");
    };
    let seen: Seen = Arc::new(Mutex::new(Some(Instant::now())));
    match webrtcbin
        .downcast_ref::<gst::Bin>()
        .and_then(|b| b.by_name("rtpbin"))
    {
        Some(rtpbin) => {
            let s = seen.clone();
            rtpbin.connect("on-ssrc-active", false, move |_| {
                alive(&s);
                None
            });
            let s = seen.clone();
            rtpbin.connect("on-bye-ssrc", false, move |_| {
                *s.lock().unwrap() = None;
                None
            });
        }
        None => eprintln!("media: no rtpbin for {peer}, only its messages show it alive"),
    }
    let (id, s) = (peer.to_owned(), seen.clone());
    data.connect_on_message_string(move |channel, text| {
        alive(&s);
        let (peer, channel, text) = (id.clone(), channel.clone(), text.map(str::to_owned));
        if let Some(text) = text {
            glib::MainContext::default().invoke(move || on_message(&peer, channel, text));
        }
    });
    let (peer, webrtcbin) = (peer.to_owned(), webrtcbin.clone());
    glib::MainContext::default().invoke(move || {
        let p = Peer {
            webrtcbin,
            data,
            pose: None,
            subscribed: false,
            since: Instant::now(),
            seen,
            holds: peer.starts_with("central:") && !crate::api::app_lock::held(),
            evicted: false,
        };
        PEERS.with_borrow_mut(|peers| peers.insert(peer, p));
        crate::control::idle::client_joined();
    });
}

/// A remote session holds the app slot.
pub fn remote_holds() -> bool {
    PEERS.with_borrow(|peers| peers.values().any(|p| p.holds))
}

/// A local app takes the slot: the holders lose it, and are ended if `evict`.
pub fn release_holders(evict: bool) {
    PEERS.with_borrow_mut(|peers| {
        for p in peers.values_mut().filter(|p| p.holds) {
            (p.holds, p.evicted) = (false, evict);
        }
    })
}

/// To every peer's data channel (broadcast_to_all_clients' WebRTC half).
/// Main loop.
pub fn broadcast(message: &str) {
    PEERS.with_borrow(|peers| peers.values().for_each(|p| send(&p.data, message)));
}

/// consumer-removed, on webrtcsink's thread.
pub fn removed(peer: &str) {
    let peer = peer.to_owned();
    glib::MainContext::default().invoke(move || {
        if PEERS.with_borrow_mut(|peers| peers.remove(&peer)).is_some() {
            crate::control::idle::client_left();
        }
        crate::api::logs::unsubscribe(&peer);
    });
}

/// The media pipeline went down: its consumers with it. Main loop.
pub fn forget_all() {
    let gone = PEERS.with_borrow_mut(|peers| peers.drain().count());
    (0..gone).for_each(|_| crate::control::idle::client_left());
    crate::api::logs::unsubscribe_all();
}

fn on_message(peer: &str, channel: WebRTCDataChannel, text: String) {
    let Some((motors, media)) = CONTEXT.with_borrow(|c| c.clone()) else {
        return;
    };
    let reply = Rc::new(move |v: serde_json::Value| send(&channel, &v.to_string()));
    crate::api::sdk::handle(&motors, &media, text.as_bytes(), Some(peer), reply);
}

/// `{peer: {live, age_s, evicted}}` for each consumer, to
/// reachy-mini-signalling's session gate, which ends evicted sessions. 503
/// while the daemon is quitting: the robot is going away. Not while its media
/// is lent: a local app that releases it right after taking the robot would
/// turn `local_app_started` into `robot_stopping` (Python says the latter on
/// a release).
pub fn register(server: &soup::Server) {
    crate::api::rest::route(server, "GET", "/internal/sessions", |msg, _| {
        if LEAVING.get() {
            return crate::api::rest::error(msg, 503, "Robot stopping");
        }
        let links: serde_json::Map<String, serde_json::Value> = PEERS.with_borrow(|peers| {
            peers
                .iter()
                .map(|(id, p)| {
                    let live = p
                        .seen
                        .lock()
                        .unwrap()
                        .is_some_and(|t| t.elapsed() < LINK_IDLE);
                    let age = p.since.elapsed().as_secs_f64();
                    let evicted = p.evicted;
                    (
                        id.clone(),
                        json!({"live": live, "age_s": age, "evicted": evicted}),
                    )
                })
                .collect()
        });
        crate::api::rest::reply(msg, 200, &links);
    });
}

/// subscribe_pose / unsubscribe_pose. The pose channel stays open once
/// made: unsubscribing only stops the frames. Main loop.
pub fn subscribe_pose(motors: &Rc<Motors>, peer: &str, on: bool) {
    PEERS.with_borrow_mut(|peers| {
        let Some(p) = peers.get_mut(peer) else {
            return;
        };
        p.subscribed = on;
        if on && p.pose.is_none() {
            // Opened mid-session: DCEP, no renegotiation.
            let options = gst::Structure::builder("options")
                .field("ordered", false)
                .field("max-retransmits", 0i32)
                .build();
            p.pose = p.webrtcbin.emit_by_name::<Option<WebRTCDataChannel>>(
                "create-data-channel",
                &[&"pose", &options],
            );
            match &p.pose {
                Some(pose) => {
                    let id = peer.to_owned();
                    pose.connect_on_close(move |_| {
                        let peer = id.clone();
                        glib::MainContext::default().invoke(move || {
                            PEERS.with_borrow_mut(|peers| {
                                if let Some(p) = peers.get_mut(&peer) {
                                    (p.pose, p.subscribed) = (None, false);
                                }
                            })
                        });
                    });
                }
                None => {
                    eprintln!("media: no pose channel for {peer}");
                    p.subscribed = false;
                }
            }
        }
    });
    if on && !POSE_TIMER.get() {
        POSE_TIMER.set(true);
        let motors = motors.clone();
        glib::timeout_add_local(POSE_INTERVAL, move || push_pose(&motors));
    }
}

/// One PoseFrame to every subscriber; the timer stops with the last one.
fn push_pose(motors: &Motors) -> glib::ControlFlow {
    let channels: Vec<WebRTCDataChannel> = PEERS.with_borrow(|peers| {
        peers
            .values()
            .filter(|p| p.subscribed)
            .filter_map(|p| p.pose.clone())
            .collect()
    });
    if channels.is_empty() {
        POSE_TIMER.set(false);
        return glib::ControlFlow::Break;
    }
    let seq = SEQ.get() + 1;
    SEQ.set(seq);
    let frame = json!({"state": crate::api::sdk::state(motors), "seq": seq}).to_string();
    for channel in channels {
        channel.send_string(Some(&frame));
    }
    glib::ControlFlow::Continue
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn large_messages_go_out_in_chunks_that_join_back() {
        assert_eq!(frames("{}"), ["{}"]);
        let message = "é".repeat(40_000);
        let parts = frames(&message);
        assert_eq!(parts.len(), 40_000usize.div_ceil(CHUNK_CHARS));
        let mut joined = String::new();
        for (i, part) in parts.iter().enumerate() {
            assert!(part.len() <= MAX_MESSAGE_BYTES);
            let v: serde_json::Value = serde_json::from_str(part).unwrap();
            assert_eq!(
                (v["index"].as_u64(), v["count"].as_u64()),
                (Some(i as u64), Some(parts.len() as u64))
            );
            joined += v["data"].as_str().unwrap();
        }
        assert_eq!(joined, message);
    }
}
