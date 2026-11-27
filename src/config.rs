// SPDX-License-Identifier: Apache-2.0

//! The Python daemon's files under the user's config dir (platformdirs,
//! XDG_CONFIG_HOME), at its paths so both daemons share them.

use std::path::PathBuf;

use serde_json::Value;

/// startup_app_config's daemon_config.json.
pub fn daemon_config_path() -> PathBuf {
    glib::user_config_dir().join("reachy_mini/daemon_config.json")
}

/// utils/robot_name.py's state file, written here, read first.
pub fn robot_name_path() -> PathBuf {
    glib::user_config_dir().join("reachy_mini/robot_name.json")
}

/// Where it lived up to reachy_mini#1568, read when the other has no name.
pub fn legacy_robot_name_path() -> PathBuf {
    glib::home_dir().join(".config/reachy_mini/robot_name.json")
}

/// daemon_config.json's `key`, Null if the file or the key is missing.
pub fn daemon_config(key: &str) -> Value {
    std::fs::read(daemon_config_path())
        .ok()
        .and_then(|b| serde_json::from_slice::<Value>(&b).ok())
        .map(|mut v| v[key].take())
        .unwrap_or_default()
}

/// startup_app_config._update: sets `key`, keeps the others. Written to a
/// sibling then renamed, so a crash mid-write can't truncate the file.
pub fn set_daemon_config(key: &str, value: Value) -> std::io::Result<()> {
    let path = daemon_config_path();
    let mut config = std::fs::read(&path)
        .ok()
        .and_then(|b| serde_json::from_slice::<Value>(&b).ok())
        .filter(Value::is_object)
        .unwrap_or_else(|| Value::Object(Default::default()));
    config[key] = value;
    std::fs::create_dir_all(path.parent().unwrap())?;
    let tmp = path.with_extension("json.tmp");
    std::fs::write(&tmp, serde_json::to_string_pretty(&config)?)?;
    std::fs::rename(tmp, path)
}

/// telemetry.py's robot id, forgotten when telemetry is turned off.
pub fn telemetry_state_path() -> PathBuf {
    glib::user_config_dir().join("reachy_mini/telemetry_state.json")
}

/// telemetry.disabled_by_env.
pub fn telemetry_disabled_by_env() -> bool {
    let var = |k| std::env::var(k).unwrap_or_default().trim().to_lowercase();
    ["0", "false", "no", "off"].contains(&var("REACHY_MINI_TELEMETRY").as_str())
        || ["1", "true", "yes", "on"].contains(&var("DO_NOT_TRACK").as_str())
        || ["1", "true", "yes", "on"].contains(&var("HF_HUB_DISABLE_TELEMETRY").as_str())
}

/// huggingface_hub's HF_HOME: $HF_HOME, else ~/.cache/huggingface (XDG).
fn hf_home() -> PathBuf {
    std::env::var_os("HF_HOME")
        .map(PathBuf::from)
        .unwrap_or_else(|| glib::user_cache_dir().join("huggingface"))
}

/// huggingface_hub's HF_HUB_CACHE: where snapshot_download puts datasets.
pub fn hub_cache() -> PathBuf {
    std::env::var_os("HF_HUB_CACHE")
        .map(PathBuf::from)
        .unwrap_or_else(|| hf_home().join("hub"))
}

/// hf_auth's credential store, beside huggingface_hub's token file.
pub fn hf_store_path() -> PathBuf {
    std::env::var_os("HF_TOKEN_PATH")
        .map(PathBuf::from)
        .unwrap_or_else(|| hf_home().join("token"))
        .with_file_name("reachy_mini_daemon_credentials.json")
}

#[derive(serde::Deserialize)]
struct Stored {
    version: u32,
    #[serde(default)]
    signed_out: bool,
    access_token: Option<String>,
    expires_at: Option<i64>,
}

/// hf_auth.get_hf_token without the refresh.
// shortcut: reads only; the Python daemon (later its sidecar) refreshes a
// device-code login before it expires.
pub fn hf_token() -> Option<String> {
    let s: Stored = serde_json::from_slice(&std::fs::read(hf_store_path()).ok()?).ok()?;
    let now = glib::real_time() / 1_000_000;
    if s.version != 1 || s.signed_out || s.expires_at.is_some_and(|t| t <= now) {
        return None;
    }
    s.access_token
}
