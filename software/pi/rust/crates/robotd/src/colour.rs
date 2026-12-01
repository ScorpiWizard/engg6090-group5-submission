//! Colour sensor (TCS34725, CJMCU-34725 board, I2C 0x29) in robotd: runs g5-run's classifier and
//! debouncer on every ESP32 telemetry frame (`Telemetry.colour`, raw counts), keeps the result in
//! `State.colour`, writes `"colour_light"` next to `"light"` in the status JSON and records its
//! changes. [`effective_light`] is the one place that decides which light robotd acts on (camera,
//! or the colour sensor standing in with `[colour] light_mode = "backup"`); the run input
//! (runctl) and the red-light interlock (api) both use it.
//! Rules agreed by the team on 2026-11-24 for the colour sensor as a traffic-light source.
use std::time::Instant;

use g5_protocol::Telemetry;
use g5_run::{ColourCfg, ColourState, Debounced, Debouncer, LightMode, LightState};
use serde_json::{Value, json};
use tracing::{info, warn};

use crate::state::{Event, STALE_MS, Shared, State};

/// Colour sensor state in robotd.
#[derive(Debug)]
pub struct ColourTrack {
    /// `[colour]` of the loaded robot.toml (defaults when missing; the last good one when bad).
    pub cfg: ColourCfg,
    /// ms, `[run] light_fresh_ms` of the same robot.toml: a camera reading older than this is
    /// not fresh for the backup rule, and a colour reading older than this is not used.
    pub fresh_ms: f64,
    /// ms, `[run] light_timeout_ms`: a colour green stands in only when the last camera red is
    /// older than this (contract point 6, added 14:20).
    pub timeout_ms: f64,
    /// When vision last sent a red (api "light" line).
    pub last_cam_red: Option<Instant>,
    /// fuse: when vision last sent a red with conf >= cam_red_conf (red_hold_ms latch).
    pub cam_red_at: Option<Instant>,
    /// fuse: confident camera greens in a row (fresh frames, conf >= cam_green_conf), and when the
    /// last camera line arrived (a gap longer than light_timeout_ms restarts the count).
    pub cam_green_n: u32,
    cam_prev_at: Option<Instant>,
    /// fuse: debounced colour greens in a row (one per counted sample), the last counted sample
    /// number, and when the debounced colour state was last red (red_hold_ms latch).
    pub col_green_n: u32,
    col_samples: u64,
    pub col_red_at: Option<Instant>,
    /// fuse: last fused state recorded, and when the last run_log about it went out.
    fused_last: Option<(LightState, &'static str)>,
    fused_logged: Option<LightState>,
    fused_log_at: Option<Instant>,
    deb: Debouncer,
    /// Debounced state after the last telemetry frame that had colour, and when it arrived.
    /// None = the last frame had no colour (sensor missing or read failed).
    pub last: Option<(Debounced, Instant)>,
    t0: Instant,
}

impl Default for ColourTrack {
    fn default() -> Self {
        Self {
            cfg: ColourCfg::default(),
            fresh_ms: STALE_MS as f64,
            timeout_ms: 600.0,
            last_cam_red: None,
            cam_red_at: None,
            cam_green_n: 0,
            cam_prev_at: None,
            col_green_n: 0,
            col_samples: 0,
            col_red_at: None,
            fused_last: None,
            fused_logged: None,
            fused_log_at: None,
            deb: Debouncer::new(),
            last: None,
            t0: Instant::now(),
        }
    }
}

/// Where the light robotd acts on came from.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LightSource {
    Camera,
    Colour,
}

/// The light robotd acts on (run input and red-light interlock).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct EffLight {
    pub state: LightState,
    /// When the reading arrived (vision line, or the telemetry frame for the colour sensor).
    pub at: Instant,
    pub source: LightSource,
}

fn cam_state(d: &crate::state::Detection) -> LightState {
    match d.data.get("state").and_then(Value::as_str) {
        Some("red") => LightState::Red,
        Some("green") => LightState::Green,
        _ => LightState::None,
    }
}

/// The fused light (`light_mode = "fuse"`): state, which source decided it, why, and the time
/// of the newest live reading behind it (None = no live source at all).
#[derive(Debug, Clone, PartialEq)]
pub struct Fused {
    pub state: LightState,
    /// "colour" | "camera" | "both" | "none"
    pub src: &'static str,
    pub why: String,
    pub at: Option<Instant>,
}

fn light_name(s: LightState) -> &'static str {
    match s {
        LightState::Red => "red",
        LightState::Green => "green",
        _ => "none",
    }
}

fn cam_conf(d: &crate::state::Detection) -> f64 {
    // a line without conf (old or fake vision) counts as sure
    d.data.get("conf").and_then(Value::as_f64).unwrap_or(1.0)
}

/// This frame's own raw red (vision e4bbabe `raw_state` / `raw_conf`), if the line has one:
/// Some(raw_conf) when the frame alone saw red (a raw red without raw_conf counts as sure).
fn cam_raw_red(d: &crate::state::Detection) -> Option<f64> {
    (d.data.get("raw_state").and_then(Value::as_str) == Some("red")).then(|| {
        d.data
            .get("raw_conf")
            .and_then(Value::as_f64)
            .unwrap_or(1.0)
    })
}

/// A camera line is a red for the fuse (and its red hold): the debounced `state` red with
/// conf >= `min_conf`, OR this frame's raw red with raw_conf >= `min_conf`. The raw frame makes
/// the stop act on the FIRST red frame: vision's 3-of-5 debounce held it back two frames
/// (~400 ms = ~28 mm at in5's 70 mm/s; real runs 234811/235512/000143 crept ~37 mm, 28 of it
/// here; team 2026-11-30). Green still needs `cam_green_frames` raw greens in a row.
fn cam_is_red(d: &crate::state::Detection, min_conf: f64) -> bool {
    (cam_state(d) == LightState::Red && cam_conf(d) >= min_conf)
        || cam_raw_red(d).is_some_and(|c| c >= min_conf)
}

/// Fuse rule (the team 2026-11-27: "never go on a single unsure green; red from either source =
/// stop"; the camera is the backup when the colour sensor has no confident reading).
/// A source is live when its last reading is at most `[run] light_fresh_ms` old (colour: the
/// telemetry frame had colour; lost or stale -> camera only, and the other way round).
/// 1. RED: a live camera red with conf >= cam_red_conf (debounced, or this frame's raw red:
///    `cam_is_red`), or a live debounced colour red.
/// 2. RED: either red within red_hold_ms (one missed frame does not release it).
/// 3. NONE: any live camera red below cam_red_conf (unsure red blocks green).
/// 4. GREEN: a colour green held green_votes debounced samples in a row (not low-confidence),
///    or cam_green_frames confident camera greens in a row (the latest fresh).
/// 5. Otherwise NONE: the runner's wait / go_if_light_unknown rules apply.
///
/// One red and one green at the same time always ends at 1 (disagreement = red).
pub fn fuse(s: &State, now: Instant) -> Fused {
    let c = &s.colour;
    let cfg = &c.cfg;
    let ms = |at: Instant| now.saturating_duration_since(at).as_secs_f64() * 1000.0;
    let cam = s.light.as_ref().filter(|d| ms(d.at) <= c.fresh_ms);
    let col = s
        .telemetry
        .as_ref()
        .and_then(|(t, _)| t.colour)
        .and(c.last)
        .filter(|&(_, at)| ms(at) <= c.fresh_ms);
    // The run's light watchdog must still see a dead camera: a colour reading only counts as a
    // fresh reading when it has an opinion (debounced red or green), not none/sat.
    let col_opinion = col.filter(|(d, _)| matches!(d.state, ColourState::Red | ColourState::Green));
    let at = cam.map(|d| d.at).max(col_opinion.map(|(_, at)| at));
    let src = match (cam.is_some(), col.is_some()) {
        (true, true) => "both",
        (true, false) => "camera",
        (false, true) => "colour",
        (false, false) => "none",
    };
    let out = |state, src, why: String| Fused {
        state,
        src,
        why,
        at,
    };
    let cam_st = cam.map(cam_state);
    let cam_red = cam.is_some_and(|d| cam_is_red(d, cfg.cam_red_conf));
    let col_red = col.is_some_and(|(d, _)| d.state == ColourState::Red);
    match (cam_red, col_red) {
        (true, true) => return out(LightState::Red, "both", "camera red + colour red".into()),
        (true, false) => {
            let why = if col.is_some_and(|(d, _)| d.state == ColourState::Green) {
                "camera red (colour says green: disagree = red)"
            } else {
                "camera red"
            };
            return out(LightState::Red, "camera", why.into());
        }
        (false, true) => {
            let why = if cam_st == Some(LightState::Green) {
                "colour red (camera says green: disagree = red)"
            } else {
                "colour red"
            };
            return out(LightState::Red, "colour", why.into());
        }
        _ => {}
    }
    let held = |t: Option<Instant>| t.filter(|&t| ms(t) <= cfg.red_hold_ms).map(ms);
    if let Some(a) = held(c.cam_red_at) {
        return out(
            LightState::Red,
            "camera",
            format!("red hold: camera red {a:.0} ms ago"),
        );
    }
    if let Some(a) = held(c.col_red_at) {
        return out(
            LightState::Red,
            "colour",
            format!("red hold: colour red {a:.0} ms ago"),
        );
    }
    if cam_st == Some(LightState::Red) || cam.is_some_and(|d| cam_raw_red(d).is_some()) {
        return out(
            LightState::None,
            "camera",
            "camera red below cam_red_conf: not green".into(),
        );
    }
    let col_green = col.is_some_and(|(d, _)| {
        d.state == ColourState::Green && !d.low_conf && c.col_green_n >= cfg.green_votes
    });
    let cam_green = cam_st == Some(LightState::Green) && c.cam_green_n >= cfg.cam_green_frames;
    match (col_green, cam_green) {
        (true, true) => out(
            LightState::Green,
            "both",
            "colour green + camera green".into(),
        ),
        (true, false) => out(
            LightState::Green,
            "colour",
            format!("colour green held {} samples", c.col_green_n),
        ),
        (false, true) => out(
            LightState::Green,
            "camera",
            format!("camera green {} frames in a row", c.cam_green_n),
        ),
        (false, false) => {
            let mut why = Vec::new();
            if let Some((d, _)) = col {
                why.push(match d.state {
                    ColourState::Green if d.low_conf => {
                        "colour green low-conf (saturated)".to_string()
                    }
                    ColourState::Green => {
                        format!("colour green {}/{}", c.col_green_n, cfg.green_votes)
                    }
                    st => format!("colour {}", st.name()),
                });
            }
            match cam_st {
                Some(LightState::Green) => why.push(format!(
                    "camera green {}/{}",
                    c.cam_green_n, cfg.cam_green_frames
                )),
                Some(_) => why.push("camera none".into()),
                None => {}
            }
            if why.is_empty() {
                why.push("no live source".into());
            }
            out(LightState::None, src, why.join(", "))
        }
    }
}

/// A vision "light" line was stored in `State.light` (api): camera red time (backup and fuse
/// latch) and the camera green streak; in fuse a change of the fused state is recorded/logged.
pub fn on_camera(sh: &Shared) {
    let now = Instant::now();
    let change = {
        let mut s = sh.state();
        let Some(d) = s.light.clone() else { return };
        let st = cam_state(&d);
        let conf = cam_conf(&d);
        let c = &mut s.colour;
        if st == LightState::Red {
            // colour backup: a colour green waits light_timeout_ms after a camera red
            c.last_cam_red = Some(d.at);
        }
        // fuse red hold: from the first red frame on (debounced or raw, `cam_is_red`)
        if cam_is_red(&d, c.cfg.cam_red_conf) {
            c.cam_red_at = Some(d.at);
        }
        let gap = c.cam_prev_at.is_some_and(|p| {
            d.at.saturating_duration_since(p).as_secs_f64() * 1000.0 > c.timeout_ms
        });
        c.cam_prev_at = Some(d.at);
        // the streak counts frames: this frame's own raw_state/raw_conf (vision e4bbabe) when the
        // line has them, else the debounced state/conf
        let (gst, gconf) = match d.data.get("raw_state").and_then(Value::as_str) {
            Some(raw) => (
                match raw {
                    "red" => LightState::Red,
                    "green" => LightState::Green,
                    _ => LightState::None,
                },
                d.data
                    .get("raw_conf")
                    .and_then(Value::as_f64)
                    .unwrap_or(0.0),
            ),
            None => (st, conf),
        };
        c.cam_green_n = if gst == LightState::Green && gconf >= c.cfg.cam_green_conf {
            if gap {
                1
            } else {
                c.cam_green_n.saturating_add(1)
            }
        } else {
            0
        };
        fused_change(&mut s, now)
    };
    send_fused(sh, change);
}

/// fuse only: the fused state if it changed since the last call (recorded every change; the
/// run_log text is rate-limited to one per 500 ms, a held-back change goes out with the next).
fn fused_change(s: &mut State, now: Instant) -> Option<(Value, Option<String>)> {
    if s.colour.cfg.light_mode != LightMode::Fuse {
        s.colour.fused_last = None;
        return None;
    }
    let f = fuse(s, now);
    let c = &mut s.colour;
    if c.fused_last == Some((f.state, f.src)) {
        return None;
    }
    c.fused_last = Some((f.state, f.src));
    let rec = json!({"t": "light_fused", "state": light_name(f.state), "src": f.src, "why": f.why});
    let log = (c.fused_logged != Some(f.state)
        && c.fused_log_at
            .is_none_or(|t| now.saturating_duration_since(t).as_millis() >= 500))
    .then(|| {
        c.fused_logged = Some(f.state);
        c.fused_log_at = Some(now);
        format!(
            "light (fused): {} from {} ({})",
            light_name(f.state),
            f.src,
            f.why
        )
    });
    Some((rec, log))
}

fn send_fused(sh: &Shared, change: Option<(Value, Option<String>)>) {
    let Some((rec, log)) = change else { return };
    let _ = sh.events.send(Event::Input(rec));
    if let Some(text) = log {
        info!("{text}");
        let _ = sh.events.send(Event::Push(
            json!({"t": "run_log", "level": "info", "text": text}),
        ));
    }
}

/// The light robotd acts on now. `light_mode = "off"` (default): the vision light, exactly as
/// before. `"backup"` (contract point 6): when the camera has no fresh red/green (no detection,
/// state none, or older than `[run] light_fresh_ms`), a fresh debounced colour red/green stands
/// in for it; a fresh camera red/green always wins; colour none/sat/missing changes nothing.
/// A colour GREEN stands in only when the last camera red is older than `[run]
/// light_timeout_ms` or there was none (one late camera frame must not let a colour green
/// in between two camera reds); a colour red keeps the rule above.
pub fn effective_light(s: &State, now: Instant) -> Option<EffLight> {
    let cam = s.light.as_ref().map(|d| EffLight {
        state: cam_state(d),
        at: d.at,
        source: LightSource::Camera,
    });
    let c = &s.colour;
    if c.cfg.light_mode == LightMode::Fuse {
        let f = fuse(s, now);
        return match f.at {
            Some(at) => Some(EffLight {
                state: f.state,
                at,
                source: if f.src == "colour" {
                    LightSource::Colour
                } else {
                    LightSource::Camera
                },
            }),
            None => cam,
        };
    }
    if c.cfg.light_mode == LightMode::Backup {
        let fresh =
            |at: Instant| now.saturating_duration_since(at).as_secs_f64() * 1000.0 <= c.fresh_ms;
        let cam_has = cam.is_some_and(|e| e.state != LightState::None && fresh(e.at));
        let cam_red_at = c
            .last_cam_red
            .max(cam.filter(|e| e.state == LightState::Red).map(|e| e.at));
        let green_ok = cam_red_at.is_none_or(|at| {
            now.saturating_duration_since(at).as_secs_f64() * 1000.0 > c.timeout_ms
        });
        let col = s
            .telemetry
            .as_ref()
            .and_then(|(t, _)| t.colour)
            .and(c.last)
            .and_then(|(d, at)| {
                let st = match d.state {
                    ColourState::Red => LightState::Red,
                    ColourState::Green if green_ok => LightState::Green,
                    _ => return None,
                };
                fresh(at).then_some(EffLight {
                    state: st,
                    at,
                    source: LightSource::Colour,
                })
            });
        if !cam_has && col.is_some() {
            return col;
        }
    }
    cam
}

/// Red light now for the interlocks (drive clamp, motors clamp, forward legs refused): the
/// effective light is red and at most STALE_MS old. A fresh camera red always counts, so backup
/// can never clear a red the interlock saw before (only add one).
pub fn red_now(s: &State, now: Instant) -> bool {
    let young = |at: Instant| now.saturating_duration_since(at).as_millis() <= STALE_MS;
    let cam_red = s
        .light
        .as_ref()
        .is_some_and(|d| young(d.at) && d.data.get("state").and_then(Value::as_str) == Some("red"));
    let fused_red =
        s.colour.cfg.light_mode == LightMode::Fuse && fuse(s, now).state == LightState::Red;
    cam_red
        || fused_red
        || effective_light(s, now).is_some_and(|e| e.state == LightState::Red && young(e.at))
}

/// `"colour_light"` of the status JSON (contract point 5): null when telemetry has no colour or
/// the last reading is older than `[run] light_fresh_ms` (telemetry stopped), else `{"state", "conf"}` (debounced) plus `mode` and `standing_in` (the backup is the
/// light robotd acts on right now).
pub fn status_json(s: &State, now: Instant) -> Value {
    let has = s
        .telemetry
        .as_ref()
        .is_some_and(|(t, _)| t.colour.is_some());
    let young =
        |at: Instant| now.saturating_duration_since(at).as_secs_f64() * 1000.0 <= s.colour.fresh_ms;
    match s.colour.last {
        Some((d, at)) if has && young(at) => json!({
            "state": d.state.name(),
            "conf": (d.conf * 1000.0).round() / 1000.0,
            "mode": mode_name(s.colour.cfg.light_mode),
            "standing_in": effective_light(s, now).is_some_and(|e| e.source == LightSource::Colour),
            "fused": fused_json(s, now),
        }),
        _ => Value::Null,
    }
}

/// `{"state","src","why"}` of the fused light with `light_mode = "fuse"`, else null. Also the
/// top-level `"light_fused"` of the status JSON (shown when the colour sensor is lost too).
pub fn fused_json(s: &State, now: Instant) -> Value {
    if s.colour.cfg.light_mode != LightMode::Fuse {
        return Value::Null;
    }
    let f = fuse(s, now);
    json!({"state": light_name(f.state), "src": f.src, "why": f.why})
}

fn fuse_on_now(sh: &Shared) -> bool {
    sh.state().colour.cfg.light_mode == LightMode::Fuse
}

pub fn mode_name(m: LightMode) -> &'static str {
    match m {
        LightMode::Off => "off",
        LightMode::Backup => "backup",
        LightMode::Fuse => "fuse",
    }
}

/// (Re)read `[colour]`, `[run] light_fresh_ms` and `light_timeout_ms` from robot.toml text. A
/// bad `[colour]` keeps the previous settings and returns the error (params_reload replies it;
/// run starts are refused by g5-run's own check).
pub fn refresh_cfg(sh: &Shared, text: &str) -> Result<(), String> {
    let cfg = match ColourCfg::from_toml_str(text) {
        Ok(c) => c,
        Err(e) => {
            warn!("colour: keeping the previous [colour] settings: {e}");
            return Err(format!("[colour] refused, previous settings kept: {e}"));
        }
    };
    #[derive(serde::Deserialize, Default)]
    struct Run {
        #[serde(default)]
        run: g5_run::RunCfg,
    }
    let (fresh, timeout) = toml::from_str::<Run>(text)
        .map(|r| (r.run.light_fresh_ms, r.run.light_timeout_ms))
        .unwrap_or((STALE_MS as f64, 600.0));
    let mut s = sh.state();
    if s.colour.cfg.light_mode != cfg.light_mode {
        info!(
            "colour: light_mode {} (traffic-light backup {})",
            mode_name(cfg.light_mode),
            match cfg.light_mode {
                LightMode::Backup => "on",
                LightMode::Fuse => "fused with the camera",
                LightMode::Off => "off",
            }
        );
    }
    s.colour.cfg = cfg;
    s.colour.fresh_ms = fresh;
    s.colour.timeout_ms = timeout;
    Ok(())
}

/// A telemetry frame arrived (called by the link after it stored the frame). Debounces the
/// colour; a change of the debounced state (or to/from null) goes to the recorder as
/// `{"t":"colour_light",...}`. In backup, a change wakes the run controller, and on every frame
/// a colour red that stands in aborts a forward API leg in flight like a camera red (interlocks
/// red_light; clearing api_fwd_leg makes it fire once per leg).
pub fn on_telemetry(sh: &Shared, t: &Telemetry) {
    let now = Instant::now();
    let (changed, rec, abort, backup, fchange) = {
        let mut s = sh.state();
        let c = &mut s.colour;
        let t_ms = now.saturating_duration_since(c.t0).as_secs_f64() * 1000.0;
        let raw = t.colour.map(|x| [x.r, x.g, x.b, x.c]);
        let before = c.last.map(|(d, _)| d.state);
        let cfg = c.cfg.clone();
        let out = c.deb.push(&cfg, raw, t_ms);
        c.last = out.map(|d| (d, now));
        match out {
            Some(d) if c.deb.samples != c.col_samples => {
                c.col_samples = c.deb.samples;
                c.col_green_n = if d.state == ColourState::Green {
                    c.col_green_n.saturating_add(1)
                } else {
                    0
                };
                if d.state == ColourState::Red {
                    c.col_red_at = Some(now);
                }
            }
            Some(d) => {
                if d.state == ColourState::Red {
                    c.col_red_at = Some(now);
                }
            }
            None => c.col_green_n = 0,
        }
        let after = out.map(|d| d.state);
        let changed = before != after;
        let backup = cfg.light_mode == LightMode::Backup;
        let fuse_on = cfg.light_mode == LightMode::Fuse;
        let rec = json!({
            "t": "colour_light",
            "state": after.map(ColourState::name),
            "conf": out.map(|d| (d.conf * 1000.0).round() / 1000.0),
            "mode": mode_name(cfg.light_mode),
            "raw": t.colour.map(|x| [x.r, x.g, x.b, x.c]),
        });
        let mut abort = false;
        if backup && after == Some(ColourState::Red) {
            let stands_in = effective_light(&s, now)
                .is_some_and(|e| e.source == LightSource::Colour && e.state == LightState::Red);
            abort = stands_in
                && s.interlock_red
                && s.api_fwd_leg.is_some()
                && s.api_fwd_leg == s.leg_in_flight;
            if abort {
                s.api_fwd_leg = None;
            }
        }
        if fuse_on && after == Some(ColourState::Red) {
            // fuse: a colour red is a red (the camera red path aborts in api.rs)
            abort = s.interlock_red && s.api_fwd_leg.is_some() && s.api_fwd_leg == s.leg_in_flight;
            if abort {
                s.api_fwd_leg = None;
            }
        }
        let fchange = fused_change(&mut s, now);
        (changed, rec, abort, backup || fuse_on, fchange)
    };
    send_fused(sh, fchange);
    if abort {
        warn!(
            "colour sensor red (backup): aborting the forward API leg in flight (interlocks red_light)"
        );
        let _ = sh.cmds.try_send(g5_protocol::HostMsg::LegAbort);
        let _ = sh.events.send(Event::Push(json!({
            "t": "interlock", "kind": "red_light", "what": "leg aborted", "source": "colour"
        })));
    }
    if backup && fuse_on_now(sh) {
        // fuse: every frame refreshes the fused light the run reads (colour is the fresh source)
        sh.vision_new.notify_one();
    }
    if !changed {
        return;
    }
    let _ = sh.events.send(Event::Input(rec));
    if backup {
        sh.vision_new.notify_one();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::Config;
    use crate::state::Detection;
    use g5_protocol::Rgbc;
    use std::time::Duration;

    const RED: Rgbc = Rgbc {
        r: 600,
        g: 200,
        b: 200,
        c: 1000,
    };
    const GREEN: Rgbc = Rgbc {
        r: 200,
        g: 500,
        b: 300,
        c: 1000,
    };
    const SAT: Rgbc = Rgbc {
        r: 9000,
        g: 3000,
        b: 2000,
        c: 21000,
    };
    const DARK: Rgbc = Rgbc {
        r: 1,
        g: 1,
        b: 1,
        c: 5,
    };

    fn shared(mode: &str) -> std::sync::Arc<Shared> {
        let (sh, _rx) = Shared::new(Config::default());
        refresh_cfg(&sh, &format!("[colour]\nlight_mode = \"{mode}\"\n")).unwrap();
        sh
    }

    /// Three distinct samples of one colour (noise on r and c), as three telemetry frames.
    fn feed(sh: &Shared, col: Option<Rgbc>) {
        for i in 0..3u16 {
            let t = Telemetry {
                colour: col.map(|c| Rgbc {
                    r: c.r + i,
                    c: c.c + i,
                    ..c
                }),
                ..Default::default()
            };
            sh.state().telemetry = Some((t.clone(), Instant::now()));
            on_telemetry(sh, &t);
        }
    }

    fn camera(sh: &Shared, state: &str, age_ms: u64) {
        sh.state().light = Some(Detection {
            data: json!({"t": "light", "state": state, "conf": 0.9}),
            at: Instant::now()
                .checked_sub(Duration::from_millis(age_ms))
                .unwrap(),
        });
    }

    fn eff(sh: &Shared) -> Option<(LightState, LightSource)> {
        effective_light(&sh.state(), Instant::now()).map(|e| (e.state, e.source))
    }

    fn red(sh: &Shared) -> bool {
        red_now(&sh.state(), Instant::now())
    }

    #[test]
    fn mode_off_colour_red_camera_stale_changes_nothing() {
        let sh = shared("off");
        feed(&sh, Some(RED));
        assert_eq!(status_json(&sh.state(), Instant::now())["state"], "red");
        camera(&sh, "green", 1000);
        assert_eq!(eff(&sh), Some((LightState::Green, LightSource::Camera)));
        assert!(!red(&sh));
        sh.state().light = None;
        assert_eq!(eff(&sh), None);
        assert!(!red(&sh));
        assert_eq!(
            status_json(&sh.state(), Instant::now())["standing_in"],
            false
        );
    }

    #[test]
    fn backup_fresh_camera_green_beats_colour_red() {
        let sh = shared("backup");
        feed(&sh, Some(RED));
        camera(&sh, "green", 0);
        assert_eq!(eff(&sh), Some((LightState::Green, LightSource::Camera)));
        assert!(!red(&sh));
        // and a fresh camera red beats a colour green
        feed(&sh, Some(GREEN));
        camera(&sh, "red", 0);
        assert_eq!(eff(&sh), Some((LightState::Red, LightSource::Camera)));
        assert!(red(&sh));
    }

    #[test]
    fn backup_camera_stale_colour_red_holds_then_green_goes() {
        let sh = shared("backup");
        camera(&sh, "green", 1000);
        feed(&sh, Some(RED));
        assert_eq!(eff(&sh), Some((LightState::Red, LightSource::Colour)));
        assert!(red(&sh));
        assert_eq!(
            status_json(&sh.state(), Instant::now())["standing_in"],
            true
        );
        // camera fresh "none" (lamp not in its view) is not a fresh red/green: colour still rules
        camera(&sh, "none", 0);
        assert_eq!(eff(&sh), Some((LightState::Red, LightSource::Colour)));
        feed(&sh, Some(GREEN));
        assert_eq!(eff(&sh), Some((LightState::Green, LightSource::Colour)));
        assert!(!red(&sh));
    }

    #[test]
    fn backup_colour_sat_none_or_missing_is_no_backup() {
        for col in [Some(SAT), Some(DARK), None] {
            let sh = shared("backup");
            camera(&sh, "green", 1000);
            feed(&sh, col);
            assert_eq!(
                eff(&sh),
                Some((LightState::Green, LightSource::Camera)),
                "{col:?}"
            );
            assert!(!red(&sh), "{col:?}");
            sh.state().light = None;
            assert_eq!(eff(&sh), None, "{col:?}");
        }
        // sensor missing: colour_light null, and a red from before the loss is dropped
        let sh = shared("backup");
        feed(&sh, Some(RED));
        assert!(red(&sh));
        feed(&sh, None);
        assert_eq!(status_json(&sh.state(), Instant::now()), Value::Null);
        assert!(!red(&sh));
        assert_eq!(eff(&sh), None);
    }

    #[test]
    fn backup_old_colour_reading_is_not_used() {
        let sh = shared("backup");
        feed(&sh, Some(RED));
        let old = Instant::now()
            .checked_sub(Duration::from_millis(1000))
            .unwrap();
        sh.state().colour.last.as_mut().unwrap().1 = old;
        assert_eq!(eff(&sh), None);
        assert!(!red(&sh));
        // telemetry stopped: colour_light goes null instead of showing the old state
        assert_eq!(status_json(&sh.state(), Instant::now()), Value::Null);
    }

    #[test]
    fn status_null_without_colour_and_bad_cfg_kept() {
        let sh = shared("backup");
        assert_eq!(status_json(&sh.state(), Instant::now()), Value::Null);
        let e = refresh_cfg(&sh, "[colour]\nvotes = 9\n").unwrap_err();
        assert!(e.contains("votes"), "{e}");
        assert_eq!(sh.state().colour.cfg.light_mode, LightMode::Backup);
        refresh_cfg(&sh, "[run]\nlight_fresh_ms = 450\nlight_timeout_ms = 700\n").unwrap();
        let s = sh.state();
        assert_eq!(s.colour.cfg.light_mode, LightMode::Off);
        assert_eq!(s.colour.fresh_ms, 450.0);
        assert_eq!(s.colour.timeout_ms, 700.0);
    }

    #[test]
    fn backup_abort_fires_when_colour_red_starts_standing_in() {
        let (sh, mut rx) = Shared::new(Config::default());
        refresh_cfg(&sh, "[colour]\nlight_mode = \"backup\"\n").unwrap();
        camera(&sh, "green", 0);
        feed(&sh, Some(RED)); // colour red, but a fresh camera green wins
        {
            let mut s = sh.state();
            s.api_fwd_leg = Some(5);
            s.leg_in_flight = Some(5);
        }
        feed(&sh, Some(RED));
        assert_eq!(sh.state().api_fwd_leg, Some(5));
        assert!(rx.try_recv().is_err());
        // the camera goes silent: colour was already red (no state change), now it stands in
        camera(&sh, "green", 1000);
        feed(&sh, Some(RED));
        assert_eq!(sh.state().api_fwd_leg, None);
        assert!(matches!(rx.try_recv(), Ok(g5_protocol::HostMsg::LegAbort)));
        // once per leg
        feed(&sh, Some(RED));
        assert!(rx.try_recv().is_err());
        // switching light_mode to backup while colour is already red also aborts
        let (sh, mut rx) = Shared::new(Config::default());
        feed(&sh, Some(RED));
        {
            let mut s = sh.state();
            s.api_fwd_leg = Some(6);
            s.leg_in_flight = Some(6);
        }
        feed(&sh, Some(RED));
        assert!(rx.try_recv().is_err(), "mode off: no abort");
        refresh_cfg(&sh, "[colour]\nlight_mode = \"backup\"\n").unwrap();
        feed(&sh, Some(RED));
        assert!(matches!(rx.try_recv(), Ok(g5_protocol::HostMsg::LegAbort)));
    }

    #[test]
    fn backup_colour_green_waits_for_light_timeout_after_camera_red() {
        let sh = shared("backup");
        feed(&sh, Some(GREEN));
        // camera red just stale (older than light_fresh_ms 300, within light_timeout_ms 600)
        camera(&sh, "red", 400);
        assert_eq!(eff(&sh), Some((LightState::Red, LightSource::Camera)));
        // camera red older than the timeout: colour green stands in
        camera(&sh, "red", 700);
        assert_eq!(eff(&sh), Some((LightState::Green, LightSource::Colour)));
        // a camera red 200 ms ago followed by a fresh "none" line still blocks the colour green
        sh.state().colour.last_cam_red = Instant::now().checked_sub(Duration::from_millis(200));
        camera(&sh, "none", 0);
        assert_eq!(eff(&sh), Some((LightState::None, LightSource::Camera)));
        // a colour red keeps the old rule (stands in as soon as the camera has no fresh red/green)
        feed(&sh, Some(RED));
        assert_eq!(eff(&sh), Some((LightState::Red, LightSource::Colour)));
    }

    // ---- light_mode = "fuse" ----

    fn cam_frame(sh: &Shared, state: &str, conf: f64) {
        sh.state().light = Some(Detection {
            data: json!({"t": "light", "state": state, "conf": conf}),
            at: Instant::now(),
        });
        on_camera(sh);
    }

    fn fused(sh: &Shared) -> (LightState, &'static str) {
        let f = fuse(&sh.state(), Instant::now());
        (f.state, f.src)
    }

    /// The colour sensor is lost (frames without colour): the debouncer is emptied.
    fn colour_lost(sh: &Shared) {
        feed(sh, None);
    }

    #[test]
    fn fuse_red_from_either_source_stops() {
        let sh = shared("fuse");
        feed(&sh, Some(RED));
        assert_eq!(fused(&sh), (LightState::Red, "colour"));
        assert_eq!(eff(&sh), Some((LightState::Red, LightSource::Colour)));
        assert!(red(&sh));
        let sh = shared("fuse");
        cam_frame(&sh, "red", 0.9);
        assert_eq!(fused(&sh), (LightState::Red, "camera"));
        assert!(red(&sh));
        // both
        feed(&sh, Some(RED));
        assert_eq!(fused(&sh), (LightState::Red, "both"));
    }

    #[test]
    fn fuse_colour_green_goes_only_after_green_votes() {
        let sh = shared("fuse");
        feed(&sh, Some(DARK));
        feed(&sh, Some(GREEN)); // debounced green at the 3rd sample: 1 of 3
        assert_eq!(fused(&sh).0, LightState::None);
        assert_eq!(sh.state().colour.col_green_n, 1);
        assert!(
            fuse(&sh.state(), Instant::now())
                .why
                .contains("colour green 1/3")
        );
        feed(&sh, Some(GREEN));
        assert_eq!(fused(&sh), (LightState::Green, "colour"));
        assert_eq!(eff(&sh), Some((LightState::Green, LightSource::Colour)));
        assert!(!red(&sh));
        // one non-green debounced sample restarts the count
        feed(&sh, Some(DARK));
        feed(&sh, Some(DARK));
        assert_eq!(sh.state().colour.col_green_n, 0);
    }

    #[test]
    fn fuse_single_camera_green_frame_does_not_go() {
        let sh = shared("fuse");
        cam_frame(&sh, "green", 0.9);
        assert_eq!(fused(&sh), (LightState::None, "camera"));
        assert_eq!(eff(&sh), Some((LightState::None, LightSource::Camera)));
        cam_frame(&sh, "none", 0.0);
        cam_frame(&sh, "green", 0.9);
        assert_eq!(
            fused(&sh).0,
            LightState::None,
            "streak broken by a none frame"
        );
        cam_frame(&sh, "green", 0.9);
        assert_eq!(fused(&sh), (LightState::Green, "camera"));
        // unsure greens do not count
        let sh = shared("fuse");
        for _ in 0..5 {
            cam_frame(&sh, "green", 0.3);
        }
        assert_eq!(fused(&sh).0, LightState::None);
        // a camera gap longer than light_timeout_ms restarts the streak
        let sh = shared("fuse");
        cam_frame(&sh, "green", 0.9);
        sh.state().colour.cam_prev_at = Instant::now().checked_sub(Duration::from_millis(900));
        cam_frame(&sh, "green", 0.9);
        assert_eq!(sh.state().colour.cam_green_n, 1);
    }

    #[test]
    fn fuse_flicker_red_green_red_holds_red() {
        let sh = shared("fuse");
        feed(&sh, Some(GREEN));
        feed(&sh, Some(GREEN)); // colour green held
        assert_eq!(fused(&sh).0, LightState::Green);
        for st in ["red", "green", "red", "green", "green", "none"] {
            cam_frame(&sh, st, 0.9);
            assert_eq!(fused(&sh).0, LightState::Red, "after camera {st}");
            assert!(red(&sh), "{st}");
        }
        // colour flicker: a colour red latches too
        let sh = shared("fuse");
        feed(&sh, Some(RED));
        feed(&sh, Some(GREEN));
        feed(&sh, Some(GREEN));
        assert_eq!(fused(&sh).0, LightState::Red, "colour red hold");
        assert!(fuse(&sh.state(), Instant::now()).why.contains("red hold"));
    }

    #[test]
    fn fuse_red_hold_then_green_after_hold() {
        let sh = shared("fuse");
        cam_frame(&sh, "red", 0.9);
        feed(&sh, Some(GREEN));
        feed(&sh, Some(GREEN));
        // the fresh camera red line itself is still live: red
        assert_eq!(fused(&sh).0, LightState::Red);
        // the camera red line is stale (older than light_fresh_ms) but inside red_hold_ms
        let ago = |ms| Instant::now().checked_sub(Duration::from_millis(ms));
        {
            let mut s = sh.state();
            s.light.as_mut().unwrap().at = ago(400).unwrap();
            s.colour.cam_red_at = ago(400);
        }
        assert_eq!(fused(&sh), (LightState::Red, "camera"));
        assert!(red(&sh), "latched red holds the interlock");
        // past red_hold_ms (800): the held colour green goes
        sh.state().colour.cam_red_at = ago(900);
        assert_eq!(fused(&sh), (LightState::Green, "colour"));
        assert!(!red(&sh));
    }

    #[test]
    fn fuse_sensor_lost_camera_only_and_camera_lost_colour_only() {
        let sh = shared("fuse");
        feed(&sh, Some(GREEN));
        feed(&sh, Some(GREEN));
        colour_lost(&sh);
        assert_eq!(fused(&sh), (LightState::None, "none"));
        cam_frame(&sh, "green", 0.9);
        cam_frame(&sh, "green", 0.9);
        assert_eq!(fused(&sh), (LightState::Green, "camera"));
        cam_frame(&sh, "red", 0.9);
        assert_eq!(fused(&sh), (LightState::Red, "camera"));
        // camera dead + colour without an opinion (dark): no fresh reading for the run (its
        // light watchdog still fires), the stale camera line is passed on as before
        let sh = shared("fuse");
        camera(&sh, "green", 1000);
        for _ in 0..3 {
            feed(&sh, Some(DARK));
        }
        let e = effective_light(&sh.state(), Instant::now()).unwrap();
        assert_eq!(
            (e.state, e.source),
            (LightState::Green, LightSource::Camera)
        );
        assert!(e.at.elapsed() >= Duration::from_millis(900));
        assert_eq!(fused(&sh), (LightState::None, "colour"));
        // a camera-only red hold keeps the interlock red after the camera line goes stale
        let sh = shared("fuse");
        cam_frame(&sh, "red", 0.9);
        sh.state().light.as_mut().unwrap().at = Instant::now()
            .checked_sub(Duration::from_millis(500))
            .unwrap();
        assert_eq!(fused(&sh).0, LightState::Red);
        assert!(red(&sh));
        // colour reading stale (telemetry stopped) = lost
        let sh = shared("fuse");
        feed(&sh, Some(RED));
        sh.state().colour.last.as_mut().unwrap().1 = Instant::now()
            .checked_sub(Duration::from_millis(1000))
            .unwrap();
        sh.state().colour.col_red_at = None;
        assert_eq!(fused(&sh), (LightState::None, "none"));
        // camera stale: colour only
        let sh = shared("fuse");
        camera(&sh, "red", 1000);
        feed(&sh, Some(GREEN));
        feed(&sh, Some(GREEN));
        assert_eq!(fused(&sh), (LightState::Green, "colour"));
    }

    #[test]
    fn fuse_camera_streak_uses_raw_fields_when_present() {
        let sh = shared("fuse");
        let frame = |state: &str, raw: &str, rc: f64| {
            sh.state().light = Some(Detection {
                data: json!({"t": "light", "state": state, "conf": 0.9, "raw_state": raw, "raw_conf": rc}),
                at: Instant::now(),
            });
            on_camera(&sh);
        };
        // debounced green, but this frame alone saw nothing: the streak restarts
        frame("green", "green", 0.9);
        frame("green", "none", 0.0);
        assert_eq!(sh.state().colour.cam_green_n, 0);
        assert_eq!(fused(&sh).0, LightState::None);
        // an unsure raw green does not count either
        frame("green", "green", 0.1);
        assert_eq!(sh.state().colour.cam_green_n, 0);
        frame("green", "green", 0.9);
        frame("green", "green", 0.9);
        assert_eq!(fused(&sh), (LightState::Green, "camera"));
    }

    #[test]
    fn fuse_first_raw_red_frame_stops_before_the_debounce() {
        // team 2026-11-30: vision's debounced state stays green for two more frames after
        // the lamp turns red (3 of 5); the fuse must go red on the first raw red frame.
        let sh = shared("fuse");
        let frame = |state: &str, raw: &str, rc: f64| {
            sh.state().light = Some(Detection {
                data: json!({"t": "light", "state": state, "conf": 0.9, "raw_state": raw, "raw_conf": rc}),
                at: Instant::now(),
            });
            on_camera(&sh);
        };
        for _ in 0..3 {
            frame("green", "green", 0.9);
        }
        assert_eq!(fused(&sh), (LightState::Green, "camera"));
        frame("green", "red", 0.8);
        assert_eq!(fused(&sh), (LightState::Red, "camera"));
        assert!(red(&sh));
        // a raw green next frame does not release it: red hold + a fresh green streak needed
        frame("green", "green", 0.9);
        assert_eq!(fused(&sh).0, LightState::Red);
        assert!(sh.state().colour.cam_red_at.is_some());
        // an unsure raw red (below cam_red_conf) does not stop, but blocks green
        let (sh, _rx) = Shared::new(Config::default());
        refresh_cfg(&sh, "[colour]\nlight_mode = \"fuse\"\ncam_red_conf = 0.6\n").unwrap();
        let frame = |state: &str, raw: &str, rc: f64| {
            sh.state().light = Some(Detection {
                data: json!({"t": "light", "state": state, "conf": 0.9, "raw_state": raw, "raw_conf": rc}),
                at: Instant::now(),
            });
            on_camera(&sh);
        };
        feed(&sh, Some(GREEN));
        feed(&sh, Some(GREEN));
        assert_eq!(fused(&sh), (LightState::Green, "colour"));
        frame("green", "red", 0.4);
        assert_eq!(fused(&sh).0, LightState::None);
        assert!(sh.state().colour.cam_red_at.is_none());
    }

    #[test]
    fn fuse_disagreement_is_red() {
        let sh = shared("fuse");
        feed(&sh, Some(GREEN));
        feed(&sh, Some(GREEN));
        cam_frame(&sh, "red", 0.9);
        let f = fuse(&sh.state(), Instant::now());
        assert_eq!(f.state, LightState::Red);
        assert!(f.why.contains("disagree"), "{f:?}");
        let sh = shared("fuse");
        cam_frame(&sh, "green", 0.9);
        cam_frame(&sh, "green", 0.9);
        cam_frame(&sh, "green", 0.9);
        feed(&sh, Some(RED));
        let f = fuse(&sh.state(), Instant::now());
        assert_eq!((f.state, f.src), (LightState::Red, "colour"));
        assert!(f.why.contains("disagree"), "{f:?}");
        // an unsure camera red (below cam_red_conf) does not stop, but blocks the colour green
        let (sh, _rx) = Shared::new(Config::default());
        refresh_cfg(&sh, "[colour]\nlight_mode = \"fuse\"\ncam_red_conf = 0.6\n").unwrap();
        feed(&sh, Some(GREEN));
        feed(&sh, Some(GREEN));
        cam_frame(&sh, "red", 0.4);
        assert_eq!(fused(&sh).0, LightState::None);
        // the drive interlock still counts any fresh camera red (unchanged from backup/off)
        assert!(red(&sh));
    }

    #[test]
    fn fuse_sat_and_room_light_never_green() {
        let sh = shared("fuse");
        for _ in 0..4 {
            feed(&sh, Some(SAT));
        }
        assert_eq!(fused(&sh), (LightState::None, "colour"));
        let room = Rgbc {
            r: 59,
            g: 44,
            b: 27,
            c: 129,
        };
        let sh = shared("fuse");
        for _ in 0..4 {
            feed(&sh, Some(room));
        }
        assert_eq!(fused(&sh).0, LightState::None);
        // saturated but classified on ratios (sat_channel on): low confidence, not a colour green
        let (sh, _rx) = Shared::new(Config::default());
        refresh_cfg(
            &sh,
            "[colour]\nlight_mode = \"fuse\"\nsat_channel = 20000\n",
        )
        .unwrap();
        let sat_green = Rgbc {
            r: 3000,
            g: 9000,
            b: 4000,
            c: 20000,
        };
        for _ in 0..3 {
            feed(&sh, Some(sat_green));
        }
        let f = fuse(&sh.state(), Instant::now());
        assert_eq!(f.state, LightState::None, "{f:?}");
        assert!(f.why.contains("low-conf"), "{f:?}");
    }

    #[test]
    fn fuse_status_json_and_change_log() {
        let sh = shared("fuse");
        let mut ev = sh.events.subscribe();
        assert_eq!(status_json(&sh.state(), Instant::now()), Value::Null);
        assert_eq!(fused_json(&sh.state(), Instant::now())["src"], "none");
        feed(&sh, Some(RED));
        let st = status_json(&sh.state(), Instant::now());
        assert_eq!(st["mode"], "fuse");
        assert_eq!(st["fused"]["state"], "red");
        assert_eq!(st["fused"]["src"], "colour");
        let mut recs = Vec::new();
        let mut logs = Vec::new();
        while let Ok(e) = ev.try_recv() {
            match e {
                Event::Input(v) if v["t"] == "light_fused" => recs.push(v["state"].clone()),
                Event::Push(v) if v["t"] == "run_log" => logs.push(v["text"].clone()),
                _ => {}
            }
        }
        assert_eq!(recs, vec![json!("none"), json!("red")], "{recs:?}");
        // the none -> red change came within 500 ms of the first log: held back
        assert_eq!(logs.len(), 1, "{logs:?}");
        // off / backup: no fused object
        let sh = shared("backup");
        feed(&sh, Some(RED));
        assert_eq!(
            status_json(&sh.state(), Instant::now())["fused"],
            Value::Null
        );
        assert_eq!(fused_json(&sh.state(), Instant::now()), Value::Null);
    }

    #[test]
    fn fuse_colour_red_aborts_forward_api_leg() {
        let (sh, mut rx) = Shared::new(Config::default());
        refresh_cfg(&sh, "[colour]\nlight_mode = \"fuse\"\n").unwrap();
        {
            let mut s = sh.state();
            s.api_fwd_leg = Some(7);
            s.leg_in_flight = Some(7);
        }
        feed(&sh, Some(RED));
        assert_eq!(sh.state().api_fwd_leg, None);
        assert!(matches!(rx.try_recv(), Ok(g5_protocol::HostMsg::LegAbort)));
    }

    #[test]
    fn changes_are_recorded_once() {
        let sh = shared("off");
        let mut ev = sh.events.subscribe();
        feed(&sh, Some(RED)); // none, none, red: two changes (null -> none, none -> red)
        let mut recs = Vec::new();
        while let Ok(e) = ev.try_recv() {
            if let Event::Input(v) = e {
                recs.push(v["state"].clone());
            }
        }
        assert_eq!(recs, vec![json!("none"), json!("red")]);
    }
}
