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
use std::time::Duration;

use serde::Deserialize;
use soup::gio;
use soup::prelude::*;

const HUB: &str = "https://huggingface.co";

/// recorded_move.DEFAULT_DATASETS: public, so fetched with no token.
pub const DEFAULTS: [&str; 2] = [
    crate::moves::EMOTIONS,
    "pollen-robotics/reachy-mini-dances-library",
];

/// The daemon's --dataset-update-interval default.
const UPDATE_EVERY: Duration = Duration::from_secs(24 * 3600);

thread_local! {
    // Datasets being fetched: a second request waits for nothing, it fails.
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

/// `url` to `dest`, through a sibling temp file.
async fn download(
    session: &soup::Session,
    url: &str,
    token: Option<&str>,
    dest: &Path,
) -> Result<(), String> {
    let msg = get(url, token)?;
    let body = session
        .send_future(&msg, glib::Priority::DEFAULT)
        .await
        .map_err(|e| e.to_string())?;
    if msg.status() != soup::Status::Ok {
        return Err(format!("{url}: {:?}", msg.status()));
    }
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
        return Err(format!("{name} is already downloading"));
    }
    let result = fetch(name, &repo).await;
    FETCHING.with_borrow_mut(|f| f.remove(name));
    result
}

async fn fetch(name: &str, repo: &Path) -> Result<PathBuf, String> {
    let token = token(name);
    let session = soup::Session::new();
    session.set_timeout(30);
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
    let mut fetched = 0;
    for file in rev.siblings.iter().map(|s| &s.rfilename) {
        let dest = dir.join(file);
        if !safe(file) || dest.exists() {
            continue;
        }
        let url = format!("{HUB}/datasets/{name}/resolve/{}/{file}", rev.sha);
        download(&session, &url, token.as_deref(), &dest).await?;
        fetched += 1;
    }
    let refs = repo.join("refs");
    std::fs::create_dir_all(&refs)
        .and_then(|_| std::fs::write(refs.join("main"), &rev.sha))
        .map_err(|e| e.to_string())?;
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
}
