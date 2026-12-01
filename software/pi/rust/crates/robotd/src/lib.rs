//! robotd: the Pi daemon. Owns the ESP32 serial link (`link`), keeps shared state (`state`)
//! and serves the local JSON-lines API (`api`). `main.rs` only wires these together.
pub mod api;
pub mod colour;
pub mod config;
pub mod link;
pub mod params;
pub mod paramsync;
pub mod recglue;
pub mod recorder;
pub mod runctl;
pub mod state;

/// This build's version, as sent to the ESP32 in Hello.
pub fn host_version() -> g5_protocol::Version {
    let p = |s: &str| s.parse().unwrap_or(0);
    g5_protocol::Version {
        major: p(env!("CARGO_PKG_VERSION_MAJOR")),
        minor: p(env!("CARGO_PKG_VERSION_MINOR")),
        patch: p(env!("CARGO_PKG_VERSION_PATCH")),
    }
}
