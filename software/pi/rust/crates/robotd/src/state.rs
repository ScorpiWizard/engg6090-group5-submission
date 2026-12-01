//! State shared by the link task and the API clients.
use std::sync::{Arc, Mutex, MutexGuard};
use std::time::Instant;

use g5_link::Stats;
use g5_protocol::{HostMsg, Telemetry, Version};
use serde::Serialize;
use serde_json::{Value, json};
use tokio::sync::{broadcast, mpsc};

use crate::config::Config;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "lowercase")]
pub enum LinkState {
    /// Port closed / missing / failing to open.
    Down,
    /// Port open and frames arriving.
    Up,
    /// Port open but nothing heard for `silent_ms` (firmware not running, wrong baud...).
    Silent,
}

/// Latest detection from vision, with when robotd received it.
#[derive(Debug, Clone)]
pub struct Detection {
    pub data: Value,
    pub at: Instant,
}

#[derive(Debug)]
pub struct State {
    pub link: LinkState,
    /// ESP32 said Hello with our PROTO_VERSION. Motion commands are refused while false.
    pub proto_ok: bool,
    pub esp_fw: Option<Version>,
    pub esp_features: u32,
    pub telemetry: Option<(Telemetry, Instant)>,
    pub light: Option<Detection>,
    pub bottle: Option<Detection>,
    /// Last line from any client that said hello as "vision".
    pub vision_seen: Option<Instant>,
    pub clients: usize,
    pub mode: String,
    /// Camera wanted by someone (API `{"t":"vision","on":bool}`). Default off: the camera
    /// costs power the Pi 3B+ supply cannot always give (under-voltage, 2026-11-22).
    pub vision_on: bool,
    /// Every ESP32-side robot.toml value was pushed (SetParam) and acked Ok since the last Hello.
    pub params_ok: bool,
    /// SetParam acks still outstanding in the current push.
    pub params_pending: usize,
    /// Why params_ok is false (no robot.toml, a refused key, timeout, firmware without motion).
    pub params_error: Option<String>,
    /// Values the ESP32 reported (DevMsg::Param), by robot.toml key.
    pub dev_params: std::collections::BTreeMap<String, f32>,
    /// Interlock switches (API `interlocks`). Link loss is always on.
    pub interlock_red: bool,
    pub interlock_too_close: bool,
    /// Last run_state object (null when no run ever started).
    pub run_state: Value,
    /// Directory of the active recording, if any.
    pub recording: Option<String>,
    /// ESP32 reported Fault ServoDriverInit since its last Hello (arm unusable).
    pub servo_fault: bool,
    /// The open recording was started automatically by driving (closed after idle).
    pub rec_auto: bool,
    /// Last non-zero drive/motors command from a client.
    pub last_drive: Option<Instant>,
    /// Id of the leg the ESP32 is running (set when sent, cleared by its LegDone / a reboot).
    pub leg_in_flight: Option<u16>,
    /// Id of a forward leg sent from the API (not a run): aborted on a fresh red (interlock).
    pub api_fwd_leg: Option<u16>,
    /// Encoder counts when the running leg was sent (for its travel if the ESP32 resets).
    pub leg_start_enc: Option<[i32; 2]>,
    /// Signed mm the leg dropped by the last ESP32 reset had travelled (runctl -> In::LegTravel).
    pub reset_travel_mm: Option<f32>,
    /// API client name that started the active auto/assisted run (only it may drive/leg meanwhile).
    pub run_owner: Option<String>,
    /// Colour sensor traffic-light backup: [colour] settings + debounced state (colour.rs).
    pub colour: crate::colour::ColourTrack,
}

impl Default for State {
    fn default() -> Self {
        Self {
            link: LinkState::Down,
            proto_ok: false,
            esp_fw: None,
            esp_features: 0,
            telemetry: None,
            light: None,
            bottle: None,
            vision_seen: None,
            clients: 0,
            mode: "find_light".into(),
            vision_on: false,
            params_ok: false,
            params_pending: 0,
            params_error: Some("not pushed yet".into()),
            dev_params: Default::default(),
            interlock_red: true,
            interlock_too_close: true,
            run_state: Value::Null,
            recording: None,
            servo_fault: false,
            rec_auto: false,
            last_drive: None,
            leg_in_flight: None,
            api_fwd_leg: None,
            leg_start_enc: None,
            reset_travel_mm: None,
            run_owner: None,
            colour: Default::default(),
        }
    }
}

/// Pushed to API clients.
#[derive(Debug, Clone)]
pub enum Event {
    Mode(String),
    Vision(bool),
    Link(LinkState),
    Telemetry(Telemetry),
    /// A DevMsg::Log line (probe results arrive this way) or a Fault, as text.
    EspLog {
        level: &'static str,
        t_ms: u32,
        text: String,
    },
    /// A DevMsg as a ready API object (`ack`, `fault`, `i2c_scan`); pushed to `logs` subscribers.
    Dev(Value),
    /// An object pushed to EVERY client (`leg_done`, `run_state`, `interlock`, `recording`, `params_state`).
    Push(Value),
    /// A leg ended on the ESP32 (also pushed as `leg_done`); the run controller listens for it.
    LegDone {
        id: u16,
        result: g5_protocol::LegResult,
        dist_mm: i32,
        yaw_cdeg: i32,
        ms: u32,
    },
    /// A host command was sent to the ESP32 (for the recorder).
    Sent(Value),
    /// The ESP32 rebooted while the link stayed up (t_ms went back / unrequested Hello).
    EspReset,
    /// A line from a client (vision light/bottle, operator commands), for the recorder.
    Input(Value),
}

pub struct Shared {
    pub cfg: Config,
    pub stats: Arc<Stats>,
    state: Mutex<State>,
    pub events: broadcast::Sender<Event>,
    /// Commands for the ESP32 (the link task gates motion and adds seq numbers).
    pub cmds: mpsc::Sender<HostMsg>,
    /// ESP32-side values from robot.toml, pushed after every matching Hello. Empty = no robot.toml.
    pub esp_params: Mutex<Vec<(g5_protocol::Param, f32)>>,
    /// Live param edits not acked yet: key -> (robot.toml value before the edit, ESP32 value
    /// before). An ESP32 refusal puts both back (audit panel H3: refused values are not stored).
    pub param_undo:
        Mutex<std::collections::HashMap<g5_protocol::Param, (Option<serde_json::Value>, f32)>>,
    /// robot.toml (live values, save in place). None = not found / failed to load.
    pub params: Mutex<Option<crate::params::ParamStore>>,
    /// Run recorder (None = recording disabled, e.g. run_dir not writable).
    pub recorder: Mutex<Option<crate::recorder::Recorder>>,
    /// The open recording.
    pub rec_active: Mutex<Option<crate::recorder::RunHandle>>,
    /// Run controller requests (set by main / tests once runctl is spawned).
    pub run_tx: std::sync::OnceLock<mpsc::Sender<crate::runctl::RunReq>>,
    /// Ask the link to push every robot.toml param again (after params_reload).
    pub repush: tokio::sync::Notify,
    /// A light/bottle line just arrived: the run controller feeds it in at once (red -> LegAbort).
    pub vision_new: tokio::sync::Notify,
    /// API `stop` / run StopAll: the link sends HostMsg::Stop at once, past the command queue.
    pub stop_now: tokio::sync::Notify,
}

/// Detections older than this are reported stale (the team interface spec).
pub const STALE_MS: u128 = 300;
/// No line from vision for this long -> vision lost.
pub const VISION_LOST_MS: u128 = 1000;

impl Shared {
    pub fn new(cfg: Config) -> (Arc<Self>, mpsc::Receiver<HostMsg>) {
        let (tx, rx) = mpsc::channel(32);
        let (events, _) = broadcast::channel(1024);
        let sh = Arc::new(Self {
            cfg,
            stats: Arc::new(Stats::default()),
            state: Mutex::new(State::default()),
            events,
            cmds: tx,
            esp_params: Mutex::new(Vec::new()),
            param_undo: Mutex::new(std::collections::HashMap::new()),
            params: Mutex::new(None),
            recorder: Mutex::new(None),
            rec_active: Mutex::new(None),
            run_tx: std::sync::OnceLock::new(),
            repush: tokio::sync::Notify::new(),
            vision_new: tokio::sync::Notify::new(),
            stop_now: tokio::sync::Notify::new(),
        });
        (sh, rx)
    }

    pub fn state(&self) -> MutexGuard<'_, State> {
        self.state.lock().unwrap_or_else(|p| p.into_inner())
    }

    pub fn params(&self) -> MutexGuard<'_, Option<crate::params::ParamStore>> {
        self.params.lock().unwrap_or_else(|p| p.into_inner())
    }

    pub fn robot_toml_path(&self) -> Option<std::path::PathBuf> {
        self.params().as_ref().map(|p| p.path().to_path_buf())
    }

    pub fn robot_toml_text(&self) -> Option<String> {
        self.params().as_ref().map(|p| p.text())
    }

    pub fn esp_params(&self) -> Vec<(g5_protocol::Param, f32)> {
        self.esp_params
            .lock()
            .unwrap_or_else(|p| p.into_inner())
            .clone()
    }

    /// Update params_ok and tell every client.
    pub fn set_params_state(&self, ok: bool, pending: usize, error: Option<String>) {
        let changed = {
            let mut s = self.state();
            // Tell clients only when params_ok flips (details are in every status reply).
            let changed = s.params_ok != ok;
            s.params_ok = ok;
            s.params_pending = pending;
            s.params_error = error.clone();
            changed
        };
        if changed {
            // To `logs` subscribers (the panel); also in every status reply.
            let _ = self.events.send(Event::Dev(serde_json::json!({
                "t": "params_state", "ok": ok, "pending": pending, "error": error,
            })));
        }
    }

    pub fn set_link(&self, link: LinkState) {
        let changed = {
            let mut s = self.state();
            let changed = s.link != link;
            s.link = link;
            if link == LinkState::Down {
                s.proto_ok = false;
                s.params_ok = false;
                s.params_error = Some("link down".into());
            }
            changed
        };
        if changed {
            let _ = self.events.send(Event::Link(link));
        }
    }

    /// The "status" reply of the API.
    pub fn status_json(&self) -> Value {
        let s = self.state();
        let now = Instant::now();
        let det = |d: &Option<Detection>| match d {
            None => Value::Null,
            Some(d) => {
                let age = now.duration_since(d.at).as_millis();
                let mut v = d.data.clone();
                if let Some(o) = v.as_object_mut() {
                    o.insert("age_ms".into(), json!(age as u64));
                    o.insert("stale".into(), json!(age > STALE_MS));
                }
                v
            }
        };
        let vision_lost = s
            .vision_seen
            .is_none_or(|t| now.duration_since(t).as_millis() > VISION_LOST_MS);
        json!({
            "t": "status",
            "link": s.link,
            "proto_ok": s.proto_ok,
            "esp_fw": s.esp_fw.map(|v| format!("{}.{}.{}", v.major, v.minor, v.patch)),
            "esp_features": s.esp_features,
            "rx_frames": Stats::get(&self.stats.rx_frames),
            "tx_frames": Stats::get(&self.stats.tx_frames),
            "bad_frames": Stats::get(&self.stats.bad_frames),
            "clients": s.clients,
            "mode": s.mode,
            "vision_on": s.vision_on,
            "vision_lost": vision_lost,
            "params_ok": s.params_ok,
            "params_pending": s.params_pending,
            "params_error": s.params_error,
            "interlocks": {"red_light": s.interlock_red, "too_close": s.interlock_too_close, "link_loss": true},
            "run_state": s.run_state,
            "recording": s.recording,
            "light": det(&s.light),
            "colour_light": crate::colour::status_json(&s, now),
            "light_fused": crate::colour::fused_json(&s, now),
            "bottle": det(&s.bottle),
            "telemetry": s.telemetry.as_ref().map(|(t, _)| telemetry_json(t)),
            "telemetry_age_ms": s.telemetry.as_ref().map(|(_, at)| now.duration_since(*at).as_millis() as u64),
        })
    }
}

pub fn telemetry_json(t: &Telemetry) -> Value {
    serde_json::to_value(t).unwrap_or(Value::Null)
}
