// SPDX-License-Identifier: Apache-2.0

//! TURN relay candidates for WebRTC consumers (webrtc_utils.TurnCredentials):
//! short-lived Cloudflare credentials from HF's TURN proxy, paid for with the
//! robot's HF token, so a client behind a strict NAT can still reach the
//! robot. Fetched on the main loop at half their TTL; consumer-added only
//! reads the last set, so a slow proxy never delays an offer. A sign-in or
//! sign-out (the credential store rewritten) fetches again at once.

use std::cell::RefCell;
use std::sync::Mutex;
use std::time::Duration;

use glib::translate::IntoGlib;
use serde::Deserialize;
use soup::gio;
use soup::prelude::*;

/// What webrtcbin's add-turn-server takes, `turn(s)://user:pass@host:port`.
static URIS: Mutex<Vec<String>> = Mutex::new(Vec::new());

/// The fastrtc/turn-service Space (turn.fastrtc.org's DNS is dead).
const DEFAULT_URL: &str = "https://fastrtc-turn-service.hf.space/credentials";
const DEFAULT_TTL: u64 = 600;
/// A daemon that boots offline shouldn't wait out a whole period.
const RETRY: Duration = Duration::from_secs(30);

thread_local! {
    /// Cuts the wait for the next fetch short.
    static WAKE: RefCell<Option<gio::Cancellable>> = const { RefCell::new(None) };
}

/// The TURN URIs last fetched, empty if none yet. Any thread.
pub fn uris() -> Vec<String> {
    URIS.lock().unwrap().clone()
}

#[derive(Deserialize)]
struct IceServer {
    urls: Option<Urls>,
    username: Option<String>,
    credential: Option<String>,
}

#[derive(Deserialize)]
#[serde(untagged)]
enum Urls {
    One(String),
    Many(Vec<String>),
}

#[derive(Deserialize)]
struct Answer {
    #[serde(rename = "iceServers", default)]
    ice_servers: Vec<IceServer>,
}

/// ice_servers_to_turn_uris: TURN urls with their credentials percent-encoded
/// (a `:`, `@` or `/` in a password can't corrupt the URI); STUN and
/// credential-less entries skipped.
fn to_uris(servers: &[IceServer]) -> Vec<String> {
    let escape = |s: &str| glib::Uri::escape_string(s, None, false);
    let mut uris = Vec::new();
    for s in servers {
        let (Some(urls), Some(user), Some(pass)) = (&s.urls, &s.username, &s.credential) else {
            continue;
        };
        let urls = match urls {
            Urls::One(u) => std::slice::from_ref(u),
            Urls::Many(u) => &u[..],
        };
        for url in urls {
            let (scheme, rest) = url.split_once(':').unwrap_or((url, ""));
            let scheme = scheme.to_ascii_lowercase();
            if matches!(scheme.as_str(), "turn" | "turns") && !rest.is_empty() {
                uris.push(format!(
                    "{scheme}://{}:{}@{rest}",
                    escape(user),
                    escape(pass)
                ));
            }
        }
    }
    uris
}

/// validate_secure_http_url: the token goes there, so HTTPS (plain HTTP on
/// loopback only), no credentials, query or fragment.
fn valid_url(url: &str) -> bool {
    let Ok(uri) = glib::Uri::parse(url, glib::UriFlags::NONE) else {
        return false;
    };
    let host = uri.host().unwrap_or_default();
    let loopback = host == "localhost" || host == "127.0.0.1" || host == "::1";
    (uri.scheme() == "https" || (uri.scheme() == "http" && loopback))
        && !host.is_empty()
        && uri.userinfo().is_none()
        && uri.query().is_none()
        && uri.fragment().is_none()
}

/// startup_app_config's `turn_enabled`; on unless set to false.
fn enabled() -> bool {
    crate::config::daemon_config("turn_enabled").as_bool() != Some(false)
}

/// One fetch; how long until the next.
async fn refresh(session: &soup::Session, url: &str, ttl: u64, warned: &mut bool) -> Duration {
    let period = Duration::from_secs(ttl / 2);
    let Some(token) = crate::config::hf_token() else {
        if !std::mem::replace(warned, true) {
            eprintln!(
                "turn: no HF token, no relay candidates; log in to reach this robot from outside its network"
            );
        }
        return period;
    };
    *warned = false;
    let Ok(msg) = soup::Message::new("GET", &format!("{url}?ttl={ttl}")) else {
        return period;
    };
    msg.set_flags(soup::MessageFlags::NO_REDIRECT);
    if let Some(h) = msg.request_headers() {
        h.append("Authorization", &format!("Bearer {token}"));
    }
    let body = match session
        .send_and_read_future(&msg, glib::Priority::DEFAULT)
        .await
    {
        Ok(b) => b,
        Err(e) => {
            eprintln!("turn: fetching credentials: {e}");
            return RETRY;
        }
    };
    let status = msg.status();
    if status != soup::Status::Ok {
        eprintln!("turn: the proxy answered {status:?}, expected 200");
        // A redirect needs a configuration fix, not a fast retry.
        return if (300..400).contains(&(msg.status().into_glib() as u32)) {
            period
        } else {
            RETRY
        };
    }
    let uris = serde_json::from_slice::<Answer>(&body)
        .map(|a| to_uris(&a.ice_servers))
        .unwrap_or_default();
    if uris.is_empty() {
        eprintln!("turn: the proxy offered no relay");
        return period;
    }
    // Hosts only: the URIs carry the credentials.
    let hosts: Vec<_> = uris
        .iter()
        .map(|u| u.rsplit('@').next().unwrap_or_default())
        .collect();
    eprintln!("turn: {} server(s): {hosts:?}", uris.len());
    *URIS.lock().unwrap() = uris;
    period
}

/// Keeps the credentials fresh for the daemon's life. Main loop.
pub fn start() {
    if !enabled() {
        return eprintln!("turn: off (turn_enabled false)");
    }
    let url = std::env::var("REACHY_TURN_URL").unwrap_or_else(|_| DEFAULT_URL.into());
    if !valid_url(&url) {
        return eprintln!(
            "turn: REACHY_TURN_URL must be HTTPS (HTTP on loopback), without credentials, query or fragment"
        );
    }
    let ttl = std::env::var("REACHY_TURN_TTL")
        .ok()
        .and_then(|t| t.parse().ok())
        .unwrap_or(DEFAULT_TTL);
    let monitor = watch_store();
    glib::MainContext::default().spawn_local(async move {
        let _monitor = monitor;
        let session = soup::Session::new();
        session.set_timeout(10);
        let mut warned = false;
        loop {
            // Armed before the fetch: a change during it fetches again.
            let wake = gio::Cancellable::new();
            WAKE.set(Some(wake.clone()));
            let wait = refresh(&session, &url, ttl, &mut warned).await;
            let _ = gio::CancellableFuture::new(glib::timeout_future(wait), wake).await;
        }
    });
}

/// Wakes the fetch loop when hf_auth writes its credential store. Python
/// replaces the file, so the directory is watched, moves included.
fn watch_store() -> Option<gio::FileMonitor> {
    let store = crate::config::hf_store_path();
    let name = store.file_name()?.to_owned();
    let dir = gio::File::for_path(store.parent()?);
    let monitor = dir
        .monitor_directory(gio::FileMonitorFlags::WATCH_MOVES, gio::Cancellable::NONE)
        .inspect_err(|e| eprintln!("turn: not watching the HF credentials: {e}"))
        .ok()?;
    monitor.connect_changed(move |_, file, other, _| {
        let ours = |f: &gio::File| f.basename().is_some_and(|b| b.as_os_str() == name);
        if (ours(file) || other.is_some_and(ours))
            && let Some(wake) = WAKE.take()
        {
            wake.cancel();
        }
    });
    Some(monitor)
}

/// consumer-added: the relays, before the offer is made.
pub fn add_to(webrtcbin: &gst::Element) {
    for uri in uris() {
        if !webrtcbin.emit_by_name::<bool>("add-turn-server", &[&uri]) {
            eprintln!(
                "turn: webrtcbin refused {}",
                uri.rsplit('@').next().unwrap_or_default()
            );
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn turn_uris_carry_escaped_credentials() {
        let answer: Answer = serde_json::from_str(
            r#"{"iceServers": [
                {"urls": "stun:stun.cloudflare.com:3478"},
                {"urls": ["turn:turn.cloudflare.com:3478?transport=udp", "TURNS:turn.cloudflare.com:5349?transport=tcp", "stun:x"],
                 "username": "u:1", "credential": "p@/w"},
                {"urls": "turn:nocreds:3478"}
            ]}"#,
        )
        .unwrap();
        assert_eq!(
            to_uris(&answer.ice_servers),
            [
                "turn://u%3A1:p%40%2Fw@turn.cloudflare.com:3478?transport=udp",
                "turns://u%3A1:p%40%2Fw@turn.cloudflare.com:5349?transport=tcp",
            ]
        );
    }

    #[test]
    fn the_token_only_goes_over_https() {
        assert!(valid_url(DEFAULT_URL));
        assert!(valid_url("http://localhost:8080/credentials"));
        assert!(!valid_url("http://example.com/credentials"));
        assert!(!valid_url("https://user:pw@example.com/"));
        assert!(!valid_url("https://example.com/c?x=1"));
        assert!(!valid_url("ftp://example.com/"));
    }
}
