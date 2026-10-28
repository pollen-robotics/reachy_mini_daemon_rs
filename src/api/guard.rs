// SPDX-License-Identifier: Apache-2.0

//! The API has no authentication; it relies on network locality. Port of the
//! Python daemon's LocalNetworkGuardMiddleware and its CORS rule
//! (daemon/app/middleware.py, main.py CORS_ORIGIN_REGEX), against the two
//! ways a web page reaches it anyway:
//!
//! - DNS rebinding: the Host header must be an IP literal, `localhost` or a
//!   `.local` name; a rebound request arrives under a public DNS name;
//! - cross-site requests: a state-changing request (any WebSocket handshake
//!   included, browsers apply no CORS to them) with an Origin must come from
//!   a local or private-network page or a native webview.
//!
//! Requests without an Origin (the Python SDK, curl, native apps) only need
//! a trusted Host. Every request body is capped at 25 MiB, as the Python
//! daemon caps uploads.

use std::net::IpAddr;

use std::cell::Cell;
use std::rc::Rc;

use serde_json::json;
use soup::gio::prelude::*;
use soup::prelude::*;

/// The hostname of a `host[:port]` or `[v6]:port`, lowercased.
fn hostname(netloc: &str) -> Option<String> {
    let host = match netloc.strip_prefix('[') {
        Some(rest) => rest.split(']').next()?,
        None => match netloc.rsplit_once(':') {
            Some((h, port)) if port.chars().all(|c| c.is_ascii_digit()) => h,
            _ => netloc,
        },
    };
    (!host.is_empty()).then(|| host.to_ascii_lowercase())
}

fn is_local_name(host: &str) -> bool {
    let host = host.trim_end_matches('.');
    host == "localhost" || host == "tauri.localhost" || host.ends_with(".local")
}

pub fn is_trusted_host(host: Option<&str>) -> bool {
    host.is_some_and(|h| h.parse::<IpAddr>().is_ok() || is_local_name(h))
}

/// (scheme, hostname) of an origin like `http://host:port`.
fn split_origin(origin: &str) -> Option<(&str, String)> {
    let (scheme, rest) = origin.split_once("://")?;
    Some((scheme, hostname(rest.split('/').next()?)?))
}

pub fn is_trusted_origin(origin: &str) -> bool {
    let Some((scheme, host)) = split_origin(origin) else {
        return false;
    };
    match scheme {
        "tauri" | "capacitor" => host == "localhost",
        "http" | "https" => {
            is_local_name(&host)
                || match host.parse::<IpAddr>() {
                    Ok(IpAddr::V4(ip)) => ip.is_loopback() || ip.is_private() || ip.is_link_local(),
                    Ok(IpAddr::V6(ip)) => {
                        ip.is_loopback() || ip.is_unique_local() || ip.is_unicast_link_local()
                    }
                    Err(_) => false,
                }
        }
        _ => false,
    }
}

/// main.CORS_ORIGIN_REGEX, fully matched:
/// `https?://(localhost|127\.0\.0\.1)(:\d+)?|tauri://localhost|https?://tauri\.localhost|capacitor://localhost`.
pub fn is_cors_origin(origin: &str) -> bool {
    let Some((scheme, rest)) = origin.split_once("://") else {
        return false;
    };
    match (scheme, rest) {
        ("tauri" | "capacitor", "localhost") | ("http" | "https", "tauri.localhost") => true,
        ("http" | "https", r) => match r.split_once(':') {
            None => matches!(r, "localhost" | "127.0.0.1"),
            Some((h, port)) => {
                matches!(h, "localhost" | "127.0.0.1")
                    && !port.is_empty()
                    && port.bytes().all(|b| b.is_ascii_digit())
            }
        },
        _ => false,
    }
}

fn deny(msg: &soup::ServerMessage, status: u32, detail: &str) {
    msg.set_status(status, None);
    msg.set_response(
        Some("application/json"),
        soup::MemoryUse::Copy,
        json!({ "detail": detail }).to_string().as_bytes(),
    );
}

/// The largest request body (routers/media.py's MAX_SOUND_UPLOAD_BYTES):
/// soup keeps a body in memory, so a bigger one is refused as it arrives.
const MAX_BODY: u64 = 25 * 1024 * 1024;

/// Answers 413 on the raw connection and closes it. A status set before the
/// body is read only skips it after `Expect: 100-continue`; otherwise soup
/// would read the whole body first.
fn too_large(msg: &soup::ServerMessage) {
    let Some(stream) = msg.steal_connection() else {
        return;
    };
    let body = json!({ "detail": "Request body too large" }).to_string();
    let reply = format!(
        "HTTP/1.1 413 Payload Too Large\r\nContent-Type: application/json\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{body}",
        body.len()
    );
    let _ = stream
        .output_stream()
        .write_all(reply.as_bytes(), soup::gio::Cancellable::NONE);
    let _ = stream.close(soup::gio::Cancellable::NONE);
}

/// Checks every request before its handler; answers CORS preflights.
pub fn install(server: &soup::Server) {
    // Body size: by its announced length, else by what has come so far.
    server.connect_request_started(|_, msg| {
        msg.connect_got_headers(|msg| {
            if msg
                .request_headers()
                .is_some_and(|h| h.content_length() as u64 > MAX_BODY)
            {
                too_large(msg);
            }
        });
        let seen = Rc::new(Cell::new(0u64));
        msg.connect_got_chunk(move |msg, chunk| {
            seen.set(seen.get() + chunk.len() as u64);
            if seen.get() > MAX_BODY {
                too_large(msg);
            }
        });
    });

    // request-read runs for every request, and a status set here skips the
    // handler. An early handler wouldn't do: early and normal callbacks share
    // one path map, so a route's own entry shadows a catch-all early one.
    server.connect_request_read(|_, msg| {
        let Some(headers) = msg.request_headers() else {
            return;
        };
        let (mut hosts, mut origins) = (Vec::new(), Vec::new());
        headers.foreach(|name, value| {
            if name.eq_ignore_ascii_case("host") {
                hosts.push(value.to_owned());
            } else if name.eq_ignore_ascii_case("origin") {
                origins.push(value.to_owned());
            }
        });
        if hosts.len() > 1 || origins.len() > 1 {
            return deny(msg, 400, "Duplicate Host or Origin header");
        }
        if !is_trusted_host(hosts.first().and_then(|h| hostname(h)).as_deref()) {
            return deny(msg, 400, "Untrusted Host header");
        }
        // The robot's own processes (signalling server, sidecar) only.
        let internal = msg
            .uri()
            .is_some_and(|u| u.path().starts_with("/internal/"));
        let loopback = msg.remote_host().is_some_and(|h| {
            h.parse::<IpAddr>()
                .is_ok_and(|ip| ip.to_canonical().is_loopback())
        });
        if internal && !loopback {
            return deny(msg, 403, "Forbidden");
        }
        let method = msg.method().unwrap_or_default();
        let websocket = headers
            .one("Upgrade")
            .is_some_and(|u| u.eq_ignore_ascii_case("websocket"));
        let safe = !websocket && matches!(method.as_str(), "GET" | "HEAD" | "OPTIONS");
        let origin = origins.first().map(String::as_str);
        if !safe && origin.is_some_and(|o| !is_trusted_origin(o)) {
            return deny(msg, 403, "Cross-origin request rejected");
        }

        // CORS, as Starlette's CORSMiddleware with allow_methods/headers "*".
        let Some(origin) = origin.filter(|o| is_cors_origin(o)) else {
            if method == "OPTIONS" && headers.one("Access-Control-Request-Method").is_some() {
                deny(msg, 400, "Disallowed CORS origin");
            }
            return;
        };
        let out = msg.response_headers().unwrap();
        out.replace("Access-Control-Allow-Origin", origin);
        out.append("Vary", "Origin");
        if method == "OPTIONS" && headers.one("Access-Control-Request-Method").is_some() {
            out.replace(
                "Access-Control-Allow-Methods",
                "DELETE, GET, HEAD, OPTIONS, PATCH, POST, PUT",
            );
            if let Some(asked) = headers.one("Access-Control-Request-Headers") {
                out.replace("Access-Control-Allow-Headers", &asked);
            }
            out.replace("Access-Control-Max-Age", "600");
            msg.set_status(200, None);
        }
    });
}

#[cfg(test)]
mod tests {
    use super::*;

    // Cases from reachy_mini's tests/unit_tests/test_request_guard.py.
    #[test]
    fn hosts() {
        for ok in [
            "localhost:8000",
            "127.0.0.1:8000",
            "reachy-mini.local:8000",
            "192.168.1.42:8000",
            "reachy-mini.local.:8000",
            "[::1]:8000",
        ] {
            assert!(is_trusted_host(hostname(ok).as_deref()), "{ok}");
        }
        for bad in ["rebind.evil.example.com:8000", "evil.example.com", ""] {
            assert!(!is_trusted_host(hostname(bad).as_deref()), "{bad}");
        }
    }

    #[test]
    fn origins() {
        for ok in [
            "http://localhost:3000",
            "http://192.168.1.50:8042",
            "http://another-robot.local",
            "tauri://localhost",
            "http://tauri.localhost",
            "capacitor://localhost",
            "http://reachy-mini.local.:8000",
        ] {
            assert!(is_trusted_origin(ok), "{ok}");
        }
        for bad in [
            "https://evil.example.com",
            "http://8.8.8.8",
            "http://8.8.8.8:8000",
            "null",
            "file://evil",
            "tauri://evil.example.com",
            "capacitor://evil.example.com",
        ] {
            assert!(!is_trusted_origin(bad), "{bad}");
        }
    }

    #[test]
    fn cors() {
        for ok in [
            "http://localhost:5173",
            "https://127.0.0.1",
            "tauri://localhost",
            "http://tauri.localhost",
            "capacitor://localhost",
        ] {
            assert!(is_cors_origin(ok), "{ok}");
        }
        for bad in [
            "http://192.168.1.50:8042",
            "https://evil.example.com",
            "tauri://evil",
            "null",
            "http://localhost:",
            "http://tauri.localhost:1420",
        ] {
            assert!(!is_cors_origin(bad), "{bad}");
        }
    }
}
