//! robot.toml <-> ESP32 params: load the store at start, build the push list (keys that
//! `g5_protocol::Param::from_name` knows), and report keys that exist on one side only.
use std::path::Path;

use g5_protocol::Param;
use tracing::{info, warn};

use crate::params::ParamStore;
use crate::state::Shared;

/// Sections whose numeric keys are ESP32-side (config/robot.toml header).
pub const ESP_SECTIONS: &[&str] = &[
    "drive.",
    "speed.",
    "heading.",
    "wall.",
    "turn.",
    "limits.",
    "safety.",
    "imu.",
    "tof.left.",
    "tof.front.",
    "tof.right.",
    "leg.",
];

/// Push list + problems: (list, Param keys missing from the file, ESP-section keys the protocol does not know).
pub fn esp_list(store: &ParamStore) -> (Vec<(Param, f32)>, Vec<&'static str>, Vec<String>) {
    let mut list = Vec::new();
    let mut unknown = Vec::new();
    for (k, v) in store.numeric() {
        match Param::from_name(&k) {
            Some(p) => list.push((p, v as f32)),
            None if ESP_SECTIONS.iter().any(|s| k.starts_with(s)) => unknown.push(k),
            None => {}
        }
    }
    let missing = Param::ALL
        .iter()
        .filter(|p| !list.iter().any(|(q, _)| q == *p))
        .map(|p| p.name())
        .collect();
    (list, missing, unknown)
}

/// Load robot.toml into the shared store and the push list. Missing file = run without params.
pub fn load(sh: &Shared, explicit: Option<&Path>) {
    let Some(path) = crate::config::find_robot_toml(explicit) else {
        warn!(
            "no robot.toml found (--robot, /opt/g5/config/robot.toml, G5_ROBOT_TOML, repo config/): legs/drive stay refused"
        );
        return;
    };
    match ParamStore::load(&path) {
        Ok(store) => {
            install(sh, store);
            info!(path = %path.display(), "robot.toml loaded");
        }
        Err(e) => warn!(path = %path.display(), "robot.toml not loaded: {e:#}"),
    }
}

/// Put a (re)loaded store in place and refresh the push list.
pub fn install(sh: &Shared, store: ParamStore) {
    refresh_list(sh, &store);
    // A bad [colour] is logged and keeps the defaults; params_reload replies the error.
    let _ = crate::colour::refresh_cfg(sh, &store.text());
    *sh.params() = Some(store);
}

pub fn refresh_list(sh: &Shared, store: &ParamStore) {
    let (list, missing, unknown) = esp_list(store);
    if !missing.is_empty() {
        warn!(
            n = missing.len(),
            "robot.toml lacks ESP32 params (device keeps its defaults): {}",
            missing.join(", ")
        );
    }
    if !unknown.is_empty() {
        warn!(
            n = unknown.len(),
            "robot.toml has ESP32-section keys the protocol does not know (not pushed): {}",
            unknown.join(", ")
        );
    }
    let too_close = sh.state().interlock_too_close;
    let mut list = list;
    if let Some(e) = list
        .iter_mut()
        .find(|(k, _)| *k == Param::SafetyTooCloseEnable)
    {
        if !too_close {
            e.1 = 0.0;
        } else {
            sh.state().interlock_too_close = e.1 != 0.0;
        }
    }
    *sh.esp_params.lock().unwrap_or_else(|p| p.into_inner()) = list;
}
