// SPDX-License-Identifier: Apache-2.0

//! The Python daemon's files under the user's config dir, at its paths so
//! both daemons share them. Python is not uniform: startup_app_config goes
//! through platformdirs (XDG_CONFIG_HOME), robot_name.py hard-codes ~/.config.

use std::path::PathBuf;

use serde_json::Value;

/// startup_app_config's daemon_config.json.
pub fn daemon_config_path() -> PathBuf {
    glib::user_config_dir().join("reachy_mini/daemon_config.json")
}

/// utils/robot_name.py's state file.
pub fn robot_name_path() -> PathBuf {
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
