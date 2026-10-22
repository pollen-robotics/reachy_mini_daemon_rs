// SPDX-License-Identifier: Apache-2.0

//! TURN relay candidates for WebRTC consumers (webrtc_utils.TurnCredentials):
//! short-lived Cloudflare credentials from HF's TURN proxy, paid for with the
//! robot's HF token, so a client behind a strict NAT can still reach the
//! robot. Fetched on the main loop at half their TTL; consumer-added only
//! reads the last set, so a slow proxy never delays an offer.

use std::path::PathBuf;
use std::sync::Mutex;
use std::time::{Duration, SystemTime, UNIX_EPOCH};

use glib::translate::IntoGlib;
use serde::Deserialize;
use soup::prelude::*;

/// What webrtcbin's add-turn-server takes, `turn(s)://user:pass@host:port`.
static URIS: Mutex<Vec<String>> = Mutex::new(Vec::new());

/// The fastrtc/turn-service Space (turn.fastrtc.org's DNS is dead).
const DEFAULT_URL: &str = "https://fastrtc-turn-service.hf.space/credentials";
const DEFAULT_TTL: u64 = 600;
/// A daemon that boots offline shouldn't wait out a whole period.
const RETRY: Duration = Duration::from_secs(30);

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
    let path = glib::user_config_dir().join("reachy_mini/daemon_config.json");
    let config: serde_json::Value = std::fs::read(path)
        .ok()
        .and_then(|b| serde_json::from_slice(&b).ok())
        .unwrap_or_default();
    config["turn_enabled"].as_bool() != Some(false)
}

/// hf_auth's credential store, beside huggingface_hub's token file.
fn store_path() -> PathBuf {
    let token = std::env::var_os("HF_TOKEN_PATH")
        .map(PathBuf::from)
        .unwrap_or_else(|| {
            std::env::var_os("HF_HOME")
                .map(PathBuf::from)
                .unwrap_or_else(|| glib::user_cache_dir().join("huggingface"))
                .join("token")
        });
    token.with_file_name("reachy_mini_daemon_credentials.json")
}

#[derive(Deserialize)]
struct Stored {
    version: u32,
    #[serde(default)]
    signed_out: bool,
    access_token: Option<String>,
    expires_at: Option<i64>,
}

/// get_hf_token without the refresh.
// shortcut: reads only; the Python daemon (later its sidecar) refreshes a
// device-code login before it expires.
fn hf_token() -> Option<String> {
    let s: Stored = serde_json::from_slice(&std::fs::read(store_path()).ok()?).ok()?;
    let now = SystemTime::now().duration_since(UNIX_EPOCH).ok()?.as_secs() as i64;
    if s.version != 1 || s.signed_out || s.expires_at.is_some_and(|t| t <= now) {
        return None;
    }
    s.access_token
}

/// One fetch; how long until the next.
async fn refresh(session: &soup::Session, url: &str, ttl: u64, warned: &mut bool) -> Duration {
    let period = Duration::from_secs(ttl / 2);
    let Some(token) = hf_token() else {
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
    glib::MainContext::default().spawn_local(async move {
        let session = soup::Session::new();
        session.set_timeout(10);
        let mut warned = false;
        loop {
            let wait = refresh(&session, &url, ttl, &mut warned).await;
            glib::timeout_future(wait).await;
        }
    });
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
