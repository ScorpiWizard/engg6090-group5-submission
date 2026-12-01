//! Glue between robotd and the run recorder (`recorder.rs`): one recording at a time (a run, or a
//! free-drive session from API `record`), fed from the event bus by [`task`]. Every client is told
//! `{"t":"recording","dir":...,"fps":3}` / `{"t":"recording","dir":null}` so vision can save frames
//! into <dir>/frames/.
use std::sync::Arc;

use serde_json::{Value, json};
use tokio::sync::broadcast::error::RecvError;
use tracing::{info, warn};

use crate::recorder::{RunHandle, StartInfo};
use crate::state::{Event, Shared, telemetry_json};

/// Frames per second vision should save while recording.
pub const FRAME_FPS: u32 = 3;
/// A recording started by driving closes after this long without a drive command.
pub const AUTO_IDLE: std::time::Duration = std::time::Duration::from_secs(30);

/// A client sent a non-zero drive/motors command: record a free-drive session if nothing records.
pub fn note_drive(sh: &Shared) {
    let start = {
        let mut s = sh.state();
        s.last_drive = Some(std::time::Instant::now());
        let run_active = s
            .run_state
            .get("state")
            .and_then(Value::as_str)
            .is_some_and(|st| !matches!(st, "idle" | "done" | "failed"));
        s.recording.is_none() && !run_active
    };
    if start && self::start(sh, "drive", "manual", "free drive", None, None).is_some() {
        sh.state().rec_auto = true;
    }
}

/// Close an auto-started drive recording after AUTO_IDLE without driving.
pub async fn idle_task(sh: Arc<Shared>) {
    let mut t = tokio::time::interval(std::time::Duration::from_secs(1));
    loop {
        t.tick().await;
        let idle = {
            let s = sh.state();
            s.rec_auto && s.last_drive.is_none_or(|d| d.elapsed() >= AUTO_IDLE)
        };
        if idle {
            stop(&sh, "ok");
        }
        let failed = sh
            .rec_active
            .lock()
            .unwrap_or_else(|p| p.into_inner())
            .as_ref()
            .and_then(RunHandle::failed);
        if let Some(f) = failed {
            warn!("recording stopped: {f}");
            let reason = if f == crate::recorder::DISK_FULL {
                "disk full"
            } else {
                f.as_str()
            };
            stop_with(&sh, &f, Some(reason));
        }
    }
}

/// Start a recording (closing any open one). Returns the run id.
pub fn start(
    sh: &Shared,
    kind: &str,
    mode: &str,
    label: &str,
    route: Option<&str>,
    route_toml_text: Option<&str>,
) -> Option<String> {
    stop(sh, "superseded");
    let rec = sh.recorder.lock().unwrap_or_else(|p| p.into_inner());
    let rec = rec.as_ref()?;
    let info = StartInfo {
        kind: kind.to_string(),
        mode: mode.to_string(),
        label: label.to_string(),
        route: route.map(str::to_string),
        robot_toml_path: sh.robot_toml_path(),
        robot_toml_text: sh.robot_toml_text(),
        route_toml_text: route_toml_text.map(str::to_string),
    };
    match rec.start(info) {
        Ok(h) => {
            let id = h.id().to_string();
            let dir = h.dir().display().to_string();
            info!(id, dir, "recording started");
            h.event(json!({"t": "recording_start", "kind": kind, "mode": mode, "label": label}));
            *sh.rec_active.lock().unwrap_or_else(|p| p.into_inner()) = Some(h);
            sh.state().recording = Some(dir.clone());
            let _ = sh.events.send(Event::Push(
                json!({"t": "recording", "dir": dir, "id": id, "fps": FRAME_FPS}),
            ));
            Some(id)
        }
        Err(e) => {
            warn!("recording not started: {e}");
            None
        }
    }
}

/// Close the open recording, if any. Returns at once: the file work (writer join, fsync,
/// gzip, final meta.json) runs in `spawn_blocking` (inline when called outside a runtime).
/// A tokio runtime waits for it when dropped, so robotd's shutdown still finishes the run.
pub fn stop(sh: &Shared, result: &str) {
    stop_with(sh, result, None);
}

/// `stop` with a `reason` added to the `{"t":"recording","dir":null}` push (e.g. "disk full").
pub fn stop_with(sh: &Shared, result: &str, reason: Option<&str>) {
    let h: Option<RunHandle> = sh
        .rec_active
        .lock()
        .unwrap_or_else(|p| p.into_inner())
        .take();
    if let Some(h) = h {
        let id = h.id().to_string();
        {
            let mut s = sh.state();
            s.recording = None;
            s.rec_auto = false;
        }
        let mut push = json!({"t": "recording", "dir": null, "id": id});
        if let Some(r) = reason {
            push["reason"] = json!(r);
        }
        let _ = sh.events.send(Event::Push(push));
        let result = result.to_string();
        let close = move || match h.close(&result) {
            Ok(s) => info!(id, result = s.result, "recording closed"),
            Err(e) => warn!(id, "closing recording: {e}"),
        };
        match tokio::runtime::Handle::try_current() {
            Ok(rt) => {
                rt.spawn_blocking(close);
            }
            Err(_) => close(),
        }
    }
}

pub fn set_meta(sh: &Shared, key: &str, v: Value) {
    if let Some(h) = sh
        .rec_active
        .lock()
        .unwrap_or_else(|p| p.into_inner())
        .as_ref()
    {
        h.set_meta(key, v);
    }
}

fn record(sh: &Shared, v: Value) {
    if let Some(h) = sh
        .rec_active
        .lock()
        .unwrap_or_else(|p| p.into_inner())
        .as_ref()
    {
        h.event(v);
    }
}

/// Copy every bus event into the open recording.
pub async fn task(sh: Arc<Shared>) {
    let mut ev = sh.events.subscribe();
    loop {
        let v = match ev.recv().await {
            Ok(Event::Telemetry(t)) => json!({"t": "telemetry", "data": telemetry_json(&t)}),
            Ok(Event::Push(v)) | Ok(Event::Dev(v)) | Ok(Event::Sent(v)) | Ok(Event::Input(v)) => v,
            Ok(Event::EspLog { level, t_ms, text }) => {
                json!({"t": "log", "level": level, "t_ms": t_ms, "text": text})
            }
            Ok(Event::Mode(m)) => json!({"t": "mode", "mode": m}),
            Ok(Event::Vision(on)) => json!({"t": "vision", "on": on}),
            Ok(Event::Link(l)) => json!({"t": "link", "link": l}),
            Ok(Event::LegDone { .. }) => continue, // also pushed as leg_done
            Ok(Event::EspReset) => json!({"t": "esp_reset"}),
            Err(RecvError::Lagged(n)) => json!({"t": "recorder_lagged", "events": n}),
            Err(RecvError::Closed) => break,
        };
        record(&sh, v);
    }
}
