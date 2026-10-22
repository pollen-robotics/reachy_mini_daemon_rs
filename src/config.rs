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
