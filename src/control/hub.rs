// SPDX-License-Identifier: Apache-2.0

//! Recorded-move datasets from the Hugging Face hub into huggingface_hub's
//! cache, so the Python daemon and this one share it (recorded_move.py's
//! snapshot_download): `<hub>/datasets--<org>--<name>/snapshots/<sha>/`
//! with `refs/main` naming the sha. Files are written in place rather than
//! as blobs + symlinks, a layout huggingface_hub reads too. `refs/main` is
//! written last: a download cut half-way is never taken for a dataset.

use std::cell::RefCell;
use std::collections::HashSet;
use std::path::{Component, Path, PathBuf};
use std::rc::Rc;
use std::time::Duration;

use serde::Deserialize;
use soup::gio;
use soup::prelude::*;

const HUB: &str = "https://huggingface.co";

/// recorded_move.DEFAULT_DATASETS: public, so fetched with no token.
pub const DEFAULTS: [&str; 2] = [
    crate::control::moves::EMOTIONS,
    "pollen-robotics/reachy-mini-dances-library",
];

/// Files downloaded at once.
const WORKERS: usize = 8;

/// The daemon's --dataset-update-interval default.
const UPDATE_EVERY: Duration = Duration::from_secs(24 * 3600);

thread_local! {
    // Datasets being fetched: a second request for one waits for it.
    static FETCHING: RefCell<HashSet<String>> = RefCell::default();
}

/// `datasets--<org>--<name>` in the cache, for a hub id; None if `name`
/// isn't one (it ends up in a filesystem path).
pub fn repo_dir(name: &str) -> Option<PathBuf> {
    let valid = |part: &str| {
        !part.is_empty()
            && !part.starts_with('.')
            && part
                .bytes()
                .all(|b| b.is_ascii_alphanumeric() || b"-_.".contains(&b))
    };
    let (org, repo) = name.split_once('/')?;
    (valid(org) && valid(repo))
        .then(|| crate::config::hub_cache().join(format!("datasets--{org}--{repo}")))
}

/// The cached snapshot of `name`, per refs/main.
pub fn snapshot_dir(name: &str) -> Option<PathBuf> {
    let repo = repo_dir(name)?;
    let sha = std::fs::read_to_string(repo.join("refs/main")).ok()?;
    let dir = repo.join("snapshots").join(sha.trim());
    dir.is_dir().then_some(dir)
}

/// recorded_move.dataset_token: none for the public defaults, else the
/// robot's HF token if it has one.
fn token(name: &str) -> Option<String> {
    (!DEFAULTS.contains(&name))
        .then(crate::config::hf_token)
        .flatten()
}

#[derive(Deserialize)]
struct Sibling {
    rfilename: String,
}

#[derive(Deserialize)]
struct Revision {
    sha: String,
    siblings: Vec<Sibling>,
}

/// A repo path that stays inside the snapshot.
fn safe(path: &str) -> bool {
    !path.is_empty()
        && Path::new(path)
            .components()
            .all(|c| matches!(c, Component::Normal(_)))
}

fn sha_ok(sha: &str) -> bool {
    !sha.is_empty() && sha.bytes().all(|b| b.is_ascii_hexdigit())
}

fn get(url: &str, token: Option<&str>) -> Result<soup::Message, String> {
    let msg = soup::Message::new("GET", url).map_err(|e| e.to_string())?;
    if let Some(t) = token {
        msg.request_headers()
            .unwrap()
            .append("Authorization", &format!("Bearer {t}"));
    }
    Ok(msg)
}

/// The redirect target, absolute, if `location` is one; and whether it
/// stays on `from`'s host (where the token may go).
fn redirect(from: &str, location: &str) -> Option<(String, bool)> {
    let to = glib::Uri::resolve_relative(Some(from), location, glib::UriFlags::NONE).ok()?;
    let host = |u: &str| {
        glib::Uri::parse(u, glib::UriFlags::NONE)
            .ok()
            .and_then(|u| u.host())
    };
    let same = host(from).is_some() && host(from) == host(&to);
    Some((to.to_string(), same))
}

/// GET `url`, following redirects by hand: the hub sends files to its CDN,
/// and the token must not follow to another host, whatever libsoup does.
async fn open(
    session: &soup::Session,
    url: &str,
    mut token: Option<&str>,
) -> Result<gio::InputStream, String> {
    let mut url = url.to_owned();
    for _ in 0..5 {
        let msg = get(&url, token)?;
        msg.set_flags(soup::MessageFlags::NO_REDIRECT);
        let body = session
            .send_future(&msg, glib::Priority::DEFAULT)
            .await
            .map_err(|e| e.to_string())?;
        let status = msg.status();
        if status == soup::Status::Ok {
            return Ok(body);
        }
        let location = msg.response_headers().and_then(|h| h.one("Location"));
        let Some((next, same_host)) = location.and_then(|l| redirect(&url, &l)) else {
            return Err(format!("{url}: {status:?}"));
        };
        if !same_host {
            token = None;
        }
        url = next;
    }
    Err(format!("{url}: too many redirects"))
}

/// `url` to `dest`, through a sibling temp file.
async fn download(
    session: &soup::Session,
    url: &str,
    token: Option<&str>,
    dest: &Path,
) -> Result<(), String> {
    let body = open(session, url, token).await?;
    std::fs::create_dir_all(dest.parent().unwrap()).map_err(|e| e.to_string())?;
    let tmp = dest.with_extension(format!("{}.part", glib::uuid_string_random()));
    let file = gio::File::for_path(&tmp);
    let out = file
        .replace_future(
            None,
            false,
            gio::FileCreateFlags::PRIVATE,
            glib::Priority::DEFAULT,
        )
        .await
        .map_err(|e| e.to_string())?;
    let spliced = out
        .splice_future(
            &body,
            gio::OutputStreamSpliceFlags::CLOSE_SOURCE | gio::OutputStreamSpliceFlags::CLOSE_TARGET,
            glib::Priority::DEFAULT,
        )
        .await;
    match spliced {
        Ok(_) => std::fs::rename(&tmp, dest).map_err(|e| e.to_string()),
        Err(e) => {
            let _ = std::fs::remove_file(&tmp);
            Err(e.to_string())
        }
    }
}

/// snapshot_download: the dataset's main revision into the cache, the
/// files already there skipped. Its snapshot directory.
pub async fn snapshot(name: &str) -> Result<PathBuf, String> {
    let repo = repo_dir(name).ok_or("not a dataset id")?;
    if !FETCHING.with_borrow_mut(|f| f.insert(name.to_owned())) {
        // preload_dataset at connect, then a tap on a move: both succeed.
        while FETCHING.with_borrow(|f| f.contains(name)) {
            glib::timeout_future(Duration::from_millis(100)).await;
        }
        return snapshot_dir(name).ok_or_else(|| format!("{name}: the other download failed"));
    }
    let result = fetch(name, &repo).await;
    FETCHING.with_borrow_mut(|f| f.remove(name));
    result
}

async fn fetch(name: &str, repo: &Path) -> Result<PathBuf, String> {
    let token = token(name);
    // libsoup's default is 2 connections per host: the workers would queue.
    let session = soup::Session::builder()
        .max_conns_per_host(WORKERS as i32)
        .timeout(30)
        .build();
    let msg = get(
        &format!("{HUB}/api/datasets/{name}/revision/main"),
        token.as_deref(),
    )?;
    let body = session
        .send_and_read_future(&msg, glib::Priority::DEFAULT)
        .await
        .map_err(|e| e.to_string())?;
    if msg.status() != soup::Status::Ok {
        return Err(format!("{name}: the hub answered {:?}", msg.status()));
    }
    let rev: Revision = serde_json::from_slice(&body).map_err(|e| format!("{name}: {e}"))?;
    if !sha_ok(&rev.sha) {
        return Err(format!("{name}: bad revision {:?}", rev.sha));
    }
    let dir = repo.join("snapshots").join(&rev.sha);
    let missing: Vec<String> = rev
        .siblings
        .into_iter()
        .map(|s| s.rfilename)
        .filter(|f| safe(f) && !dir.join(f).exists())
        .collect();
    let fetched = missing.len();
    // snapshot_download's 8 workers: one file at a time is ~0.3 s each.
    let queue = Rc::new(RefCell::new(missing));
    let workers: Vec<_> = (0..WORKERS)
        .map(|_| {
            let (queue, session, token, dir) =
                (queue.clone(), session.clone(), token.clone(), dir.clone());
            let base = format!("{HUB}/datasets/{name}/resolve/{}", rev.sha);
            glib::MainContext::default().spawn_local(async move {
                loop {
                    let Some(file) = queue.borrow_mut().pop() else {
                        return Ok::<(), String>(());
                    };
                    let url = format!("{base}/{file}");
                    download(&session, &url, token.as_deref(), &dir.join(&file)).await?;
                }
            })
        })
        .collect();
    for w in workers {
        w.await.map_err(|e| e.to_string())??;
    }
    let refs = repo.join("refs");
    let old = snapshot_dir(name);
    std::fs::create_dir_all(&refs)
        .and_then(|_| std::fs::write(refs.join("main"), &rev.sha))
        .map_err(|e| e.to_string())?;
    // Files sit in place, not in shared blobs: the old revision is a full copy.
    if let Some(old) = old.filter(|o| *o != dir) {
        let _ = std::fs::remove_dir_all(old);
        // A snapshot huggingface_hub wrote links into blobs/; ours don't.
        let left = std::fs::read_dir(repo.join("snapshots")).map_or(0, |d| d.count());
        if left == 1 {
            let _ = std::fs::remove_dir_all(repo.join("blobs"));
        }
    }
    if fetched > 0 {
        eprintln!(
            "hub: {name}: {fetched} file(s) downloaded, at {}",
            &rev.sha[..8]
        );
    }
    Ok(dir)
}

/// dataset_updater: the default libraries refreshed once a day.
pub fn start_updates() {
    glib::timeout_add_local(UPDATE_EVERY, || {
        glib::MainContext::default().spawn_local(async {
            for name in DEFAULTS {
                if let Err(e) = snapshot(name).await {
                    eprintln!("hub: update of {name} failed: {e}");
                }
            }
        });
        glib::ControlFlow::Continue
    });
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn hub_paths_stay_in_the_cache() {
        assert!(repo_dir("pollen-robotics/reachy-mini-emotions-library").is_some());
        for bad in ["../x", "a/..", "a", "a/b/c", ".a/b", "a/b c"] {
            assert!(repo_dir(bad).is_none(), "{bad}");
        }
        assert!(safe("data/wake_up.json"));
        for bad in ["../x", "/etc/passwd", "a/../../b", ""] {
            assert!(!safe(bad), "{bad}");
        }
        assert!(sha_ok("4f1c0d2e") && !sha_ok("../") && !sha_ok(""));
    }

    #[test]
    fn the_token_only_follows_redirects_on_the_same_host() {
        let from = "https://huggingface.co/datasets/a/b/resolve/x/f.json";
        assert_eq!(
            redirect(from, "/api/resolve-cache/f.json"),
            Some((
                "https://huggingface.co/api/resolve-cache/f.json".into(),
                true
            ))
        );
        let (to, same) = redirect(from, "https://cas-bridge.xethub.hf.co/f?sig=1").unwrap();
        assert!(!same && to.starts_with("https://cas-bridge"));
    }

    /// Against the hub: run with `cargo test -- --ignored`. A stale revision
    /// is replaced and removed.
    #[test]
    #[ignore]
    fn an_update_replaces_the_old_revision() {
        let cache = std::env::temp_dir().join(format!("hub-{}", glib::uuid_string_random()));
        // SAFETY: the only test touching the env, run alone (--ignored).
        unsafe { std::env::set_var("HF_HUB_CACHE", &cache) };
        let name = "pollen-robotics/reachy-mini-dances-library";
        let repo = repo_dir(name).unwrap();
        let old = repo.join("snapshots/deadbeef");
        std::fs::create_dir_all(&old).unwrap();
        // As huggingface_hub lays it out: the snapshot links into blobs/.
        std::fs::create_dir_all(repo.join("blobs")).unwrap();
        std::fs::write(repo.join("blobs/0123abcd"), "{}").unwrap();
        std::os::unix::fs::symlink("../../blobs/0123abcd", old.join("old.json")).unwrap();
        std::fs::create_dir_all(repo.join("refs")).unwrap();
        std::fs::write(repo.join("refs/main"), "deadbeef").unwrap();
        let dir = glib::MainContext::default()
            .block_on(snapshot(name))
            .unwrap();
        assert!(dir.join("README.md").is_file() && dir != old && !old.exists());
        assert!(!repo.join("blobs").exists(), "orphan blobs left");
        assert_eq!(snapshot_dir(name), Some(dir));
        std::fs::remove_dir_all(cache).unwrap();
    }
}
