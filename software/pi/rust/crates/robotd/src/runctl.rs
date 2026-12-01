//! Run controller: drives a `g5_run::Runner` from robotd. Inputs: API `run` / `grab` requests,
//! ESP32 LegDone, vision light/bottle (from shared state), link state, a 10 Hz tick. Outputs go to
//! the ESP32 (Leg, LegAbort, Stop, ArmPose) and to every client (`run_state`, `run_log`).
//! Every run is recorded (`recglue`). robot.toml + route.toml are re-read at each start, so a
//! saved edit applies to the next run.
use std::path::PathBuf;
use std::sync::Arc;
use std::time::{Duration, Instant};

use g5_protocol::{HostMsg, Leg, LegKind, StopCond, WallSide, features, status};
use g5_run::{Command, In, Mode, Out, RobotCfg, Route, RunResult, Runner};
use serde_json::{Value, json};
use tokio::sync::{broadcast::error::RecvError, mpsc};
use tokio::time::{MissedTickBehavior, interval};
use tracing::{info, warn};

use crate::state::{Event, LinkState, Shared};

/// A request from the API.
#[derive(Debug)]
pub enum RunReq {
    /// Result is pushed to every client as {"t":"run","ok":..} (or an error object with "cmd":"run").
    Start {
        mode: Mode,
        route: String,
        label: String,
        /// API client name; becomes the run owner only if the start succeeds.
        owner: String,
    },
    Cmd(Command),
}

pub fn parse_mode(s: &str) -> Option<Mode> {
    match s {
        "auto" => Some(Mode::Auto),
        "assisted" => Some(Mode::Assisted),
        "manual" => Some(Mode::Manual),
        _ => None,
    }
}

fn mode_name(m: Mode) -> &'static str {
    match m {
        Mode::Auto => "auto",
        Mode::Assisted => "assisted",
        Mode::Manual => "manual",
    }
}

fn side(s: g5_run::WallSide) -> WallSide {
    match s {
        g5_run::WallSide::Left => WallSide::Left,
        g5_run::WallSide::Right => WallSide::Right,
        g5_run::WallSide::Both => WallSide::Both,
        g5_run::WallSide::Auto => WallSide::Auto,
    }
}

fn stop(s: g5_run::Stop) -> StopCond {
    match s {
        g5_run::Stop::Distance { mm } => StopCond::Distance { mm },
        g5_run::Stop::FrontWall { mm } => StopCond::FrontWall { mm },
        g5_run::Stop::Object { mm } => StopCond::Object { mm },
        g5_run::Stop::ObjectConfirmed { mm } => StopCond::ObjectConfirmed { mm },
        g5_run::Stop::SideOpen { side: sd, min_mm } => StopCond::SideOpen {
            side: side(sd),
            min_mm,
        },
        g5_run::Stop::None => StopCond::None,
    }
}

/// g5-run leg -> protocol v1 Leg (degrees -> centi-degrees).
pub fn to_wire(c: &g5_run::LegCmd) -> Leg {
    let kind = match c.kind {
        g5_run::LegKind::FollowWall {
            side: sd,
            setpoint_mm,
            stop: st,
        } => LegKind::FollowWall {
            side: side(sd),
            setpoint_mm,
            stop: stop(st),
        },
        g5_run::LegKind::Straight { stop: st } => LegKind::Straight { stop: stop(st) },
        g5_run::LegKind::Turn { deg } => LegKind::Turn {
            deg_c: (deg * 100.0).round() as i32,
        },
        g5_run::LegKind::Reverse { mm } => LegKind::Reverse { mm },
        g5_run::LegKind::ScanAim {
            half_width_deg,
            max_range_mm,
        } => LegKind::ScanAim {
            half_width_cdeg: (half_width_deg.abs() * 100.0).round().clamp(1.0, 4500.0) as u16,
            max_range_mm,
        },
    };
    Leg {
        id: c.id,
        kind,
        speed_mm_s: c.speed_mm_s,
        timeout_ms: c.timeout_ms,
        max_dist_mm: c.max_dist_mm,
    }
}

fn result_of(r: g5_protocol::LegResult) -> g5_run::LegResult {
    use g5_protocol::LegResult as P;
    use g5_run::LegResult as R;
    match r {
        P::Done => R::Done,
        P::Timeout => R::Timeout,
        P::MaxDistance => R::MaxDistance,
        P::Aborted => R::Aborted,
        P::TooClose => R::TooClose,
        P::SensorLost => R::SensorLost,
        P::Refused => R::Refused,
        P::Stalled => R::Stalled,
    }
}

/// route.toml path: settings, else next to robot.toml, else the repo's config/.
pub fn route_path(sh: &Shared, robot_toml: Option<&PathBuf>) -> Option<PathBuf> {
    if let Some(p) = &sh.cfg.route_toml {
        return Some(p.clone());
    }
    if let Some(r) = robot_toml
        && let Some(dir) = r.parent()
    {
        let p = dir.join("route.toml");
        if p.is_file() {
            return Some(p);
        }
    }
    crate::config::find_robot_toml(None)
        .and_then(|p| p.parent().map(|d| d.join("route.toml")))
        .filter(|p| p.is_file())
}

struct Active {
    /// Last run state seen (for the `grab` started/done/failed pushes).
    last_state: Option<g5_run::RunState>,
    runner: Runner,
    run_id: Option<String>,
    mode: Mode,
    t0: Instant,
    last_light_at: Option<Instant>,
    /// Last colour-sensor light fed (backup only; camera readings keep last_light_at).
    last_colour_at: Option<Instant>,
    /// Source of the last light fed (a switch is logged once).
    light_src: Option<crate::colour::LightSource>,
    /// When the last "colour sensor stands in" run_log went out, and whether its "camera
    /// again" is still owed (rate limit: one pair per second).
    light_log_at: Option<Instant>,
    light_log_open: bool,
    last_bottle_at: Option<Instant>,
    /// tof.front.y_mm at run start: front ToF reading -> axle-frame distance.
    front_y_mm: f64,
    /// Route id of the bottle leg (vision find_bottle from here through the grab).
    bottle_leg: Option<String>,
    /// Plan leg names of the 180 and the return (vision idle).
    ret_names: Vec<String>,
    /// Vision was on before the run (left on at the end).
    vision_was_on: bool,
    /// arm_model.json text last loaded (run start or the last manual grab's re-read).
    model_text: Option<String>,
    /// Manual grab: vision (mode, on) before the grab switched the camera to find_bottle;
    /// restored when the grab ends (2026-11-26: a manual grab ran with the camera off).
    grab_vision: Option<(String, bool)>,
    /// Manual grab held until the camera sends a bottle line (or GRAB_VISION_WAIT): the
    /// approach turn reads the last bottle_window_s of sightings.
    grab_wait: Option<(Command, Instant)>,
}

/// Longest wait for the first bottle line after a manual grab switched the camera on.
const GRAB_VISION_WAIT: Duration = Duration::from_secs(3);

/// Manual grab: switch the camera to find_bottle (remembering the old state) and hold the grab
/// for a bottle line. false = vision was already on in find_bottle: grab at once.
fn grab_vision_on(sh: &Shared, a: &mut Active, c: Command) -> bool {
    let (mode, on) = {
        let s = sh.state();
        (s.mode.clone(), s.vision_on)
    };
    if a.grab_vision.is_none() {
        a.grab_vision = Some((mode.clone(), on));
    }
    if on && mode == "find_bottle" {
        return false;
    }
    set_vision(sh, "find_bottle", true);
    a.grab_wait = Some((c, Instant::now()));
    push_log(
        sh,
        "info",
        "grab: camera on (find_bottle); waiting for the first bottle line (at most 3 s)",
    );
    true
}

/// The held manual grab is due: a bottle line came in after the camera was switched on, or
/// GRAB_VISION_WAIT passed.
fn grab_wait_due(sh: &Shared, a: &Active) -> Option<(Command, bool)> {
    let (c, at) = a.grab_wait?;
    let seen = sh.state().bottle.as_ref().is_some_and(|d| d.at > at);
    (seen || at.elapsed() >= GRAB_VISION_WAIT).then_some((c, seen))
}

/// Manual grab over (or never started): vision back to how it was before it.
fn restore_grab_vision(sh: &Shared, act: &mut Option<Active>) {
    if let Some(a) = act.as_mut()
        && a.grab_wait.is_none()
        && !a.runner.manual_busy()
        && let Some((mode, on)) = a.grab_vision.take()
    {
        set_vision(sh, &mode, on);
    }
}

/// robot.toml (the live params text) + config/arm_model.json next to it (/opt/g5/config on the
/// Pi), attached and checked: (config, arm model warnings, model text). Err = robot.toml missing
/// or invalid. A missing, unreadable or refused model is not an Err: the config carries the
/// model error and the grab is refused with it.
fn load_cfg(sh: &Shared) -> Result<(RobotCfg, Vec<String>, Option<String>), String> {
    let robot_path = sh.robot_toml_path();
    let Some(robot_text) = sh.robot_toml_text() else {
        return Err("no robot.toml loaded".into());
    };
    let mut cfg = RobotCfg::from_toml_str(&robot_text).map_err(|e| format!("robot.toml: {e}"))?;
    let model_path = robot_path
        .as_ref()
        .and_then(|p| p.parent())
        .map(|d| d.join("arm_model.json"));
    let model_text = model_path
        .as_ref()
        .and_then(|p| std::fs::read_to_string(p).ok());
    if let (Some(p), Some(_)) = (&model_path, &model_text) {
        info!(path = %p.display(), "run: arm model loaded");
    }
    let warns = cfg.attach_arm_model(model_text.as_deref());
    Ok((cfg, warns, model_text))
}

/// A manual grab (dry or real) in a manual run that is already open: re-read robot.toml +
/// arm_model.json first, so a changed model (pose timings) is used without stopping the run (a
/// stop sends Stop = limp servos = full-speed wake jumps at the next grab). The new model is
/// checked as at run start: missing, unsafe pose or stale plan stamp = the grab is refused.
fn reload_for_grab(sh: &Shared, a: &mut Active) {
    if a.mode != Mode::Manual {
        return;
    }
    let (cfg, warns, text) = match load_cfg(sh) {
        Ok(v) => v,
        Err(e) => {
            warn!("grab: config not re-read: {e}");
            push_log(
                sh,
                "warn",
                &format!("grab: config not re-read ({e}): using the run's"),
            );
            return;
        }
    };
    let changed = text != a.model_text;
    match a.runner.reload_cfg(cfg) {
        Ok(()) => {
            if changed {
                info!("grab: arm model changed since it was last loaded: using the new one");
                push_log(
                    sh,
                    "info",
                    "arm model re-read for this grab (arm_model.json changed)",
                );
                for w in &warns {
                    warn!("arm model: {w}");
                    push_log(sh, "warn", &format!("arm model: {w}"));
                }
            }
            a.model_text = text;
        }
        // busy: the runner ignores the Grab itself ("grab already running")
        Err(e) => info!("grab: config not re-read: {e}"),
    }
}

/// Set the vision mode (and switch the camera on) like the `set_mode` / `vision` API lines.
fn set_vision(sh: &Shared, mode: &str, on: bool) {
    let (mode_changed, on_changed) = {
        let mut s = sh.state();
        let m = s.mode != mode;
        s.mode = mode.to_string();
        let o = std::mem::replace(&mut s.vision_on, on) != on;
        (m, o)
    };
    if mode_changed {
        info!(mode, "run: vision mode");
        let _ = sh.events.send(Event::Mode(mode.to_string()));
    }
    if on_changed {
        info!("run: vision {}", if on { "on" } else { "off" });
        let _ = sh.events.send(Event::Vision(on));
    }
}

/// Vision mode wanted while leg `name` drives (None = keep the current one).
fn vision_for_leg(a: &Active, name: &str) -> Option<&'static str> {
    if a.bottle_leg.as_deref() == Some(name) || name.starts_with("approach") {
        Some("find_bottle")
    } else if a.ret_names.iter().any(|n| n == name) {
        Some("idle")
    } else {
        None
    }
}

/// Auto/assisted runs need ToF legs, which the ESP32 refuses while tof.range_trusted = 0.
pub const TOF_FILM_MSG: &str =
    "ToF film flag: set tof.range_trusted = 1 in robot.toml after removing the film";

/// Arm usable: firmware has the arm and the servo driver did not fail at boot.
pub fn arm_available(sh: &Shared) -> bool {
    let s = sh.state();
    s.proto_ok && s.esp_features & features::ARM != 0 && !s.servo_fault
}

/// ESP32 servo outputs on (telemetry status SERVOS_ON, fresh within 1 s). Unknown = false:
/// the runner then wakes the arm one joint at a time instead of jumping all six.
pub fn servos_on(sh: &Shared) -> bool {
    let s = sh.state();
    s.telemetry.as_ref().is_some_and(|(t, at)| {
        at.elapsed() < Duration::from_secs(1) && t.status & status::SERVOS_ON != 0
    })
}

/// An auto or assisted run is under way (from the last run_state).
pub fn auto_run_active(sh: &Shared) -> bool {
    let s = sh.state();
    let st = s.run_state["state"].as_str().unwrap_or("");
    let mode = s.run_state["mode"].as_str().unwrap_or("");
    matches!(mode, "auto" | "assisted") && !matches!(st, "" | "idle" | "done" | "failed")
}

/// Run the controller forever.
pub async fn run(sh: Arc<Shared>, mut rx: mpsc::Receiver<RunReq>) {
    let mut events = sh.events.subscribe();
    let mut tick = interval(Duration::from_millis(100));
    tick.set_missed_tick_behavior(MissedTickBehavior::Delay);
    let mut act: Option<Active> = None;
    loop {
        tokio::select! {
            req = rx.recv() => {
                let Some(req) = req else { break };
                match req {
                    RunReq::Start { mode, route, label, owner } => {
                        let mut r = start(&sh, &mut act, mode, &route, &label);
                        if r["ok"] == json!(true) {
                            sh.state().run_owner = Some(owner);
                        }
                        r["cmd"] = json!("run");
                        let _ = sh.events.send(Event::Push(r));
                    }
                    RunReq::Cmd(c) => {
                        // "Pick up bottle" with no run active: open a manual session for it.
                        if matches!(c, Command::Grab | Command::GrabDry) && !act.as_ref().is_some_and(|a| a.runner.is_active()) {
                            let label = if c == Command::GrabDry { "grab-dry" } else { "grab" };
                            let r = start(&sh, &mut act, Mode::Manual, "default", label);
                            if r["t"] == "error" {
                                let mut r = r;
                                r["cmd"] = json!("grab");
                                r["dry"] = json!(c == Command::GrabDry);
                                let _ = sh.events.send(Event::Push(r));
                                continue;
                            }
                        } else if matches!(c, Command::Grab | Command::GrabDry)
                            && let Some(a) = act.as_mut()
                        {
                            reload_for_grab(&sh, a);
                        }
                        if let Some(a) = act.as_mut() {
                            if a.grab_wait.take().is_some() {
                                // a Stop/Pause/another grab while the grab waits for the camera
                                push_log(&sh, "info", "grab: held grab dropped (new command)");
                            }
                            // manual grab: camera on in find_bottle first, the grab once it sees
                            if c == Command::Grab
                                && a.mode == Mode::Manual
                                && !a.runner.manual_busy()
                                && grab_vision_on(&sh, a, c)
                            {
                                continue;
                            }
                            let now = a.t0.elapsed().as_secs_f64();
                            let outs = a.runner.on(now, In::Cmd(c));
                            apply(&sh, &mut act, outs);
                        } else {
                            push_log(&sh, "warn", &format!("{c:?}: no run active (start one first; manual mode allows grab)"));
                        }
                    }
                }
            }
            ev = events.recv() => match ev {
                Ok(Event::LegDone { id, result, dist_mm, yaw_cdeg, ms }) => {
                    if let Some(a) = act.as_mut() {
                        let now = a.t0.elapsed().as_secs_f64();
                        let outs = a.runner.on(now, In::LegDone { id, result: result_of(result), dist_mm, yaw_deg: yaw_cdeg as f32 / 100.0, ms });
                        apply(&sh, &mut act, outs);
                    }
                }
                Ok(Event::EspReset) => {
                    if let Some(a) = act.as_mut() {
                        let now = a.t0.elapsed().as_secs_f64();
                        warn!("ESP32 reset during the run: pausing (operator resumes)");
                        let mut outs = Vec::new();
                        if let Some(mm) = sh.state().reset_travel_mm.take() {
                            outs.extend(a.runner.on(now, In::LegTravel { mm }));
                        }
                        outs.extend(a.runner.on(now, In::EspReset));
                        apply(&sh, &mut act, outs);
                    }
                }
                Ok(Event::Link(LinkState::Down)) => {
                    if let Some(a) = act.as_mut() {
                        let now = a.t0.elapsed().as_secs_f64();
                        let outs = a.runner.on(now, In::LinkLost);
                        apply(&sh, &mut act, outs);
                    }
                }
                Ok(_) => {}
                Err(RecvError::Lagged(_)) => {}
                Err(RecvError::Closed) => break,
            },
            _ = sh.vision_new.notified() => {
                // A light/bottle line just came in: no waiting for the tick (a red aborts the
                // light leg within one API line, not up to 100 ms later).
                let Some(a) = act.as_mut() else { continue };
                let now = a.t0.elapsed().as_secs_f64();
                let outs = feed_vision(&sh, a, now);
                apply(&sh, &mut act, outs);
            }
            _ = tick.tick() => {
                let Some(a) = act.as_mut() else { continue };
                let now = a.t0.elapsed().as_secs_f64();
                let arm = {
                    let s = sh.state();
                    s.proto_ok && s.esp_features & features::ARM != 0 && !s.servo_fault
                };
                let mut outs = a.runner.on(now, In::ServosOn(servos_on(&sh)));
                outs.extend(a.runner.on(now, In::ArmAvailable(arm)));
                outs.extend(a.runner.on(now, In::FrontMm(front_axle_mm(&sh, a.front_y_mm))));
                let (left, right) = side_raw_mm(&sh);
                outs.extend(a.runner.on(now, In::SideMm { left, right }));
                if let Some(deg) = yaw_deg(&sh) {
                    outs.extend(a.runner.on(now, In::Yaw { deg }));
                }
                outs.extend(feed_vision(&sh, a, now));
                if let Some((c, seen)) = grab_wait_due(&sh, a) {
                    a.grab_wait = None;
                    let text = if seen {
                        "grab: camera is sending bottle lines: grabbing"
                    } else {
                        "grab: no bottle line from the camera in 3 s: grabbing anyway (front ToF)"
                    };
                    info!("{text}");
                    push_log(&sh, "info", text);
                    outs.extend(a.runner.on(now, In::Cmd(c)));
                }
                outs.extend(a.runner.on(now, In::Tick));
                apply(&sh, &mut act, outs);
            }
        }
    }
}

/// Front ToF as an axle-frame distance from fresh telemetry (None: stale, no target, no sensor).
/// ToF no-target is reported as the far value (>= 4000 mm), not None.
pub fn front_axle_mm(sh: &Shared, front_y_mm: f64) -> Option<u16> {
    let s = sh.state();
    let (t, at) = s.telemetry.as_ref()?;
    if at.elapsed() > Duration::from_millis(300) {
        return None;
    }
    let r = t.tof_mm[1]?;
    if r >= 4000 {
        return None;
    }
    Some((r as f64 + front_y_mm).round().clamp(0.0, u16::MAX as f64) as u16)
}

/// Raw side ToF readings (left, right) from fresh telemetry, sensor mm (4000 = no target kept:
/// the runner reads it as far). None = no telemetry within 300 ms or no reading.
pub fn side_raw_mm(sh: &Shared) -> (Option<u16>, Option<u16>) {
    let s = sh.state();
    let Some((t, at)) = s.telemetry.as_ref() else {
        return (None, None);
    };
    if at.elapsed() > Duration::from_millis(300) {
        return (None, None);
    }
    (t.tof_mm[0], t.tof_mm[2])
}

/// Heading since the last ZeroHeading from fresh telemetry, deg (+ = left).
pub fn yaw_deg(sh: &Shared) -> Option<f32> {
    let s = sh.state();
    let (t, at) = s.telemetry.as_ref()?;
    if at.elapsed() > Duration::from_millis(300) {
        return None;
    }
    t.yaw_cdeg.map(|c| c as f32 / 100.0)
}

/// Pass each new light/bottle reading to the runner once. The light is the effective light
/// (colour::effective_light: the vision light, or the colour sensor standing in for it in
/// `[colour] light_mode = "backup"`), the same one the red-light interlock uses.
fn feed_vision(sh: &Shared, a: &mut Active, now: f64) -> Vec<Out> {
    use crate::colour::LightSource;
    let mut outs = Vec::new();
    let (light, bottle) = {
        let s = sh.state();
        (
            crate::colour::effective_light(&s, Instant::now()),
            s.bottle.clone(),
        )
    };
    if let Some(e) = light {
        let last = match e.source {
            LightSource::Camera => &mut a.last_light_at,
            LightSource::Colour => &mut a.last_colour_at,
        };
        if *last != Some(e.at) {
            *last = Some(e.at);
            // Source switches are logged at most one pair ("stands in" + "camera again") per
            // second; a "camera again" only follows a logged "stands in".
            if a.light_src.replace(e.source) != Some(e.source) {
                let text = match e.source {
                    LightSource::Colour
                        if a.light_log_at
                            .is_none_or(|t| t.elapsed() >= Duration::from_secs(1)) =>
                    {
                        a.light_log_at = Some(Instant::now());
                        a.light_log_open = true;
                        Some("light: colour sensor stands in (camera has no fresh red/green)")
                    }
                    LightSource::Camera if a.light_log_open => {
                        a.light_log_open = false;
                        Some("light: camera again")
                    }
                    _ => None,
                };
                if let Some(text) = text {
                    info!("run: {text}");
                    push_log(sh, "info", text);
                }
            }
            outs.extend(a.runner.on(
                now,
                In::Light {
                    state: e.state,
                    age_ms: e.at.elapsed().as_millis() as u32,
                },
            ));
        }
    }
    if let Some(d) = bottle
        && a.last_bottle_at != Some(d.at)
    {
        a.last_bottle_at = Some(d.at);
        let age_ms = d.at.elapsed().as_millis() as u32;
        outs.extend(a.runner.on(now, bottle_in(&d.data, age_ms)));
    }
    outs
}

/// A vision bottle line as the runner's input. `clipped` "left" | "right" | "both" = the box
/// touches a frame edge; missing (old vision), null or anything else = not clipped.
fn bottle_in(v: &Value, age_ms: u32) -> In {
    let f32_of = |k: &str| v.get(k).and_then(Value::as_f64).map(|x| x as f32);
    In::Bottle {
        found: v.get("found").and_then(Value::as_bool).unwrap_or(false),
        bearing_deg: f32_of("bearing_deg"),
        dist_mm: f32_of("dist_mm"),
        age_ms,
        clipped: matches!(
            v.get("clipped").and_then(Value::as_str),
            Some("left" | "right" | "both")
        ),
    }
}

fn push_log(sh: &Shared, level: &str, text: &str) {
    let _ = sh.events.send(Event::Push(
        json!({"t": "run_log", "level": level, "text": text}),
    ));
}

fn start(
    sh: &Arc<Shared>,
    act: &mut Option<Active>,
    mode: Mode,
    route_name: &str,
    label: &str,
) -> Value {
    let err = |m: String| json!({"t": "error", "msg": m});
    if act.as_ref().is_some_and(|a| a.runner.is_active()) {
        return err("a run is active: stop it first".into());
    }
    if mode != Mode::Manual {
        let trusted = sh
            .params()
            .as_ref()
            .and_then(|p| {
                p.numeric()
                    .into_iter()
                    .find(|(k, _)| k == "tof.range_trusted")
                    .map(|(_, v)| v)
            })
            .unwrap_or(0.0);
        if trusted < 0.5 {
            return err(TOF_FILM_MSG.into());
        }
    }
    let (proto_ok, params_ok, feats, params_error) = {
        let s = sh.state();
        (
            s.proto_ok,
            s.params_ok,
            s.esp_features,
            s.params_error.clone(),
        )
    };
    if mode != Mode::Manual {
        if !proto_ok {
            return err("ESP32 link not up with a matching protocol version".into());
        }
        if feats & features::MOTION == 0 {
            return err(format!(
                "ESP32 firmware without motion (features {feats:#x})"
            ));
        }
        if sh.cfg.require_params && !params_ok {
            return err(format!(
                "robot.toml params not acked by the ESP32 ({})",
                params_error.unwrap_or_default()
            ));
        }
    }
    let robot_path = sh.robot_toml_path();
    let (cfg, model_warns, model_text) = match load_cfg(sh) {
        Ok(v) => v,
        Err(e) => return err(e),
    };
    if route_name != "default" && !route_name.is_empty() {
        // One route file for now; the name is recorded.
        info!(route_name, "route name given; using route.toml");
    }
    let Some(rp) = route_path(sh, robot_path.as_ref()) else {
        return err("no route.toml found (next to robot.toml or --route)".into());
    };
    let route_text = match std::fs::read_to_string(&rp) {
        Ok(t) => t,
        Err(e) => return err(format!("reading {}: {e}", rp.display())),
    };
    let route = match Route::from_toml_str(&route_text) {
        Ok(r) => r,
        Err(e) => return err(format!("route.toml: {e}")),
    };
    let mut runner = Runner::new(&route, cfg);
    let run_id = crate::recglue::start(
        sh,
        "run",
        mode_name(mode),
        label,
        Some(&route.name),
        Some(&route_text),
    );
    let front_y_mm = sh
        .params()
        .as_ref()
        .and_then(|p| {
            p.numeric()
                .into_iter()
                .find(|(k, _)| k == "tof.front.y_mm")
                .map(|(_, v)| v)
        })
        .unwrap_or(211.8);
    let bottle_leg = route
        .inbound
        .iter()
        .find(|l| l.bottle)
        .map(|l| l.id.clone());
    let plan = runner.plan();
    let ret_names: Vec<String> = std::iter::once(&plan.after_inbound)
        .chain(plan.ret.iter())
        .map(|l| l.cmd.name.clone())
        .collect();
    let vision_was_on = sh.state().vision_on;
    if mode != Mode::Manual {
        // Camera on for the run; the light first.
        set_vision(sh, "find_light", true);
        // Safety audit H1: every auto/assisted run starts with both interlocks on
        // (manual keeps the driver's choice).
        let (r, t) = crate::api::set_interlocks(sh, Some(true), Some(true));
        let _ = sh.events.send(Event::Push(
            json!({"t": "interlocks", "red_light": r, "too_close": t, "link_loss": true}),
        ));
    }
    for w in &model_warns {
        warn!("arm model: {w}");
        push_log(sh, "warn", &format!("arm model: {w}"));
    }
    let t0 = Instant::now();
    // Servo state before start(): the run-start stow pose is not sent to a limp arm.
    let mut outs = runner.on(0.0, In::ServosOn(servos_on(sh)));
    outs.extend(runner.start(mode, 0.0));
    // The arm state now, not at the next tick: a grab right after start (manual "Pick up
    // bottle" with no run) must not see the default "unavailable".
    outs.extend(runner.on(0.0, In::ArmAvailable(arm_available(sh))));
    info!(mode = mode_name(mode), route = %rp.display(), run_id = ?run_id, "run started");
    *act = Some(Active {
        last_state: None,
        runner,
        run_id: run_id.clone(),
        mode,
        t0,
        last_light_at: None,
        last_colour_at: None,
        light_src: None,
        light_log_at: None,
        light_log_open: false,
        last_bottle_at: None,
        front_y_mm,
        bottle_leg,
        ret_names,
        vision_was_on,
        model_text,
        grab_vision: None,
        grab_wait: None,
    });
    apply(sh, act, outs);
    json!({"t": "run", "ok": true, "run_id": run_id, "mode": mode_name(mode)})
}

fn apply(sh: &Shared, act: &mut Option<Active>, outs: Vec<Out>) {
    for o in outs {
        match o {
            Out::SendLeg(c) => {
                info!(id = c.id, name = %c.name, "run: leg");
                if let Some(a) = act.as_ref()
                    && a.mode != Mode::Manual
                    && let Some(m) = vision_for_leg(a, &c.name)
                {
                    set_vision(sh, m, true);
                }
                let _ = sh.events.send(Event::Push(
                    json!({"t": "run_leg", "id": c.id, "name": c.name, "leg": c}),
                ));
                if sh.cmds.try_send(HostMsg::Leg(to_wire(&c))).is_err() {
                    warn!(
                        "run: link queue full, leg {} not sent (the runner's watchdog retries)",
                        c.id
                    );
                }
            }
            Out::AbortLeg => {
                let _ = sh.cmds.try_send(HostMsg::LegAbort);
            }
            Out::StopAll => {
                sh.stop_now.notify_one();
            }
            Out::GyroCalibrate { ms } => {
                info!(ms, "run: gyro calibrate (robot still)");
                let _ = sh.cmds.try_send(HostMsg::GyroCalibrate { ms });
            }
            Out::ZeroHeading => {
                let _ = sh.cmds.try_send(HostMsg::ZeroHeading);
            }
            Out::ArmPose {
                us,
                duration_ms,
                pose,
                step,
            } => {
                if sh
                    .cmds
                    .try_send(HostMsg::ArmPose { us, duration_ms })
                    .is_err()
                {
                    warn!(pose, "run: link queue full, arm pose NOT sent");
                    push_log(
                        sh,
                        "error",
                        &format!("arm pose {pose} NOT sent: link queue full"),
                    );
                }
                if let Some([i, n]) = step {
                    let dry = act.as_ref().is_some_and(|a| a.runner.grab_dry());
                    let _ = sh.events.send(Event::Push(json!({
                        "t": "grab", "state": "step", "step": i, "of": n, "pose": pose,
                        "us": us, "duration_ms": duration_ms, "dry": dry
                    })));
                }
            }
            Out::State(st) => {
                let mut v = serde_json::to_value(&st).unwrap_or(Value::Null);
                if let Some(o) = v.as_object_mut() {
                    o.insert("t".into(), json!("run_state"));
                    o.insert(
                        "run_id".into(),
                        json!(act.as_ref().and_then(|a| a.run_id.clone())),
                    );
                }
                if let Some(a) = act.as_ref() {
                    crate::recglue::set_meta(sh, "red_wait_s", json!(st.red_wait_s));
                    let _ = a.mode;
                }
                if let Some(a) = act.as_mut() {
                    let was = a.last_state.replace(st.state);
                    let grabbing = g5_run::RunState::Grabbing;
                    let dry = a.runner.grab_dry();
                    if st.state == grabbing && was != Some(grabbing) {
                        let _ = sh.events.send(Event::Push(
                            json!({"t": "grab", "state": "started", "dry": dry}),
                        ));
                    } else if was == Some(grabbing)
                        && st.state != grabbing
                        && st.state != g5_run::RunState::Failed
                    {
                        let _ = sh.events.send(Event::Push(
                            json!({"t": "grab", "state": "done", "dry": dry}),
                        ));
                    }
                }
                sh.state().run_state = v.clone();
                let _ = sh.events.send(Event::Push(v));
            }
            Out::Log { level, text } => {
                let l = match level {
                    g5_run::Level::Info => "info",
                    g5_run::Level::Warn => "warn",
                    g5_run::Level::Error => "error",
                };
                info!(level = l, "run: {text}");
                push_log(sh, l, &text);
                if text.contains("grab SKIPPED") {
                    let _ = sh.events.send(Event::Push(
                        json!({"t": "grab", "state": "failed", "reason": text, "skipped": true,
                            "dry": act.as_ref().is_some_and(|a| a.runner.grab_dry())}),
                    ));
                }
            }
            Out::Finished { result } => {
                let (name, reason) = match &result {
                    RunResult::Done => ("done", None),
                    RunResult::Failed(r) => ("failed", Some(r.clone())),
                    RunResult::Stopped => ("stopped", None),
                };
                info!(result = name, reason = ?reason, "run finished");
                let in_grab = act
                    .as_ref()
                    .is_some_and(|a| a.last_state == Some(g5_run::RunState::Grabbing));
                if name == "failed"
                    && (in_grab || reason.as_deref().is_some_and(|r| r.contains("arm")))
                {
                    let _ = sh.events.send(Event::Push(
                        json!({"t": "grab", "state": "failed", "reason": reason,
                            "dry": act.as_ref().is_some_and(|a| a.runner.grab_dry())}),
                    ));
                }
                let _ = sh.events.send(Event::Push(
                    json!({"t": "run_finished", "result": name, "reason": reason}),
                ));
                if let Some(a) = act.as_ref()
                    && a.mode != Mode::Manual
                {
                    set_vision(sh, "idle", a.vision_was_on);
                }
                if let Some(a) = act.as_mut() {
                    a.grab_wait = None;
                }
                sh.state().run_owner = None;
                crate::recglue::stop(sh, name);
            }
        }
    }
    restore_grab_vision(sh, act);
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn servos_on_needs_fresh_telemetry_with_the_bit() {
        let (sh, _cmds) = Shared::new(crate::config::Config::default());
        assert!(!servos_on(&sh), "no telemetry = limp");
        let t = |s: u16| g5_protocol::Telemetry {
            status: s,
            ..Default::default()
        };
        sh.state().telemetry = Some((t(status::SERVOS_ON), Instant::now()));
        assert!(servos_on(&sh));
        sh.state().telemetry = Some((t(0), Instant::now()));
        assert!(!servos_on(&sh));
        let old = Instant::now().checked_sub(Duration::from_secs(2)).unwrap();
        sh.state().telemetry = Some((t(status::SERVOS_ON), old));
        assert!(!servos_on(&sh), "stale telemetry = limp");
    }

    #[test]
    fn dry_grab_blocked_only_by_a_live_auto_or_assisted_run() {
        let (sh, _cmds) = Shared::new(crate::config::Config::default());
        assert!(!auto_run_active(&sh));
        for (mode, st, want) in [
            ("auto", "running", true),
            ("assisted", "paused", true),
            ("auto", "grabbing", true),
            ("auto", "done", false),
            ("auto", "failed", false),
            ("manual", "grabbing", false),
        ] {
            sh.state().run_state = json!({"t": "run_state", "mode": mode, "state": st});
            assert_eq!(auto_run_active(&sh), want, "{mode} {st}");
        }
    }

    fn cmd(kind: g5_run::LegKind) -> g5_run::LegCmd {
        g5_run::LegCmd {
            id: 3,
            name: "approach.scan".into(),
            kind,
            speed_mm_s: 0,
            timeout_ms: 0,
            max_dist_mm: 0,
        }
    }

    /// An Active as start() builds it (manual, idle runner), for feed_vision tests.
    fn active() -> Active {
        let text = std::fs::read_to_string("../../../../config/route.toml").unwrap();
        let route = Route::from_toml_str(&text).unwrap();
        Active {
            last_state: None,
            runner: Runner::new(&route, RobotCfg::default()),
            run_id: None,
            mode: Mode::Manual,
            t0: Instant::now(),
            last_light_at: None,
            last_colour_at: None,
            light_src: None,
            light_log_at: None,
            light_log_open: false,
            last_bottle_at: None,
            front_y_mm: 211.8,
            bottle_leg: None,
            ret_names: Vec::new(),
            vision_was_on: false,
            model_text: None,
            grab_vision: None,
            grab_wait: None,
        }
    }

    /// A manual grab in an open manual run re-reads arm_model.json: a changed model is taken
    /// (run_log says so), a broken one refuses the grab like at run start; the run stays open.
    #[test]
    fn manual_grab_rereads_the_arm_model() {
        let dir = std::env::temp_dir().join(format!("g5-reload-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        for f in ["robot.toml", "route.toml", "arm_model.json"] {
            std::fs::copy(format!("../../../../config/{f}"), dir.join(f)).unwrap();
        }
        let robot = dir.join("robot.toml");
        let (sh, _rx) = Shared::new(crate::config::Config {
            robot_toml: Some(robot.clone()),
            ..crate::config::Config::default()
        });
        crate::paramsync::load(&sh, Some(&robot));
        let mut ev = sh.events.subscribe();
        let (cfg, _, text) = load_cfg(&sh).unwrap();
        assert!(text.is_some(), "model next to robot.toml");
        let mut a = active();
        a.runner = Runner::new(
            &Route::from_toml_str(&std::fs::read_to_string(dir.join("route.toml")).unwrap())
                .unwrap(),
            cfg,
        );
        a.model_text = text.clone();
        a.runner.on(0.0, In::ServosOn(true));
        a.runner.start(Mode::Manual, 0.0);
        a.runner.on(0.0, In::ArmAvailable(true));
        let logs = |ev: &mut tokio::sync::broadcast::Receiver<Event>| {
            let mut v = Vec::new();
            while let Ok(e) = ev.try_recv() {
                if let Event::Push(p) = e
                    && p["t"] == "run_log"
                {
                    v.push(p["text"].as_str().unwrap_or("").to_string());
                }
            }
            v
        };
        // unchanged: re-read quietly
        reload_for_grab(&sh, &mut a);
        assert!(logs(&mut ev).is_empty());
        // changed timings: taken, logged
        // changed file (same poses, one more newline: still valid): taken, logged
        let changed = format!("{}\n", text.unwrap());
        std::fs::write(dir.join("arm_model.json"), &changed).unwrap();
        reload_for_grab(&sh, &mut a);
        let l = logs(&mut ev);
        assert!(l.iter().any(|t| t.contains("arm model re-read")), "{l:?}");
        assert_eq!(a.model_text.as_deref(), Some(changed.as_str()));
        // broken model: the grab is refused, nothing moves, the run is still open
        std::fs::write(dir.join("arm_model.json"), "not json").unwrap();
        reload_for_grab(&sh, &mut a);
        let outs = a.runner.on(1.0, In::Cmd(Command::GrabDry));
        assert!(
            outs.iter()
                .any(|o| matches!(o, Out::Log { text, .. } if text.contains("Grab refused"))),
            "{outs:?}"
        );
        assert!(
            !outs
                .iter()
                .any(|o| matches!(o, Out::ArmPose { .. } | Out::StopAll))
        );
        assert!(a.runner.is_active());
        let _ = std::fs::remove_dir_all(&dir);
    }

    /// 2026-11-26: a manual grab ran with the camera off ("no fresh vision (0 of 0 samples)").
    /// Now it switches vision on in find_bottle, holds the grab for the first bottle line and
    /// puts vision back as it was once the grab is over.
    #[test]
    fn manual_grab_switches_the_camera_on_and_back() {
        let (sh, _rx) = Shared::new(crate::config::Config::default());
        let mut a = active();
        assert!(!sh.state().vision_on);
        let before = sh.state().mode.clone();
        assert!(grab_vision_on(&sh, &mut a, Command::Grab));
        assert!(sh.state().vision_on);
        assert_eq!(sh.state().mode, "find_bottle");
        assert!(
            grab_wait_due(&sh, &a).is_none(),
            "held until the camera sends"
        );
        // while held, an apply() leaves the camera on
        let mut act = Some(a);
        restore_grab_vision(&sh, &mut act);
        assert!(sh.state().vision_on);
        let mut a = act.take().unwrap();
        sh.state().bottle = Some(crate::state::Detection {
            data: json!({"t": "bottle", "found": true, "bearing_deg": 1.0}),
            at: Instant::now(),
        });
        assert_eq!(grab_wait_due(&sh, &a), Some((Command::Grab, true)));
        a.grab_wait = None;
        // the runner is not busy (no grab under way): vision back to off / the old mode
        let mut act = Some(a);
        restore_grab_vision(&sh, &mut act);
        assert!(!sh.state().vision_on);
        assert_eq!(sh.state().mode, before);
        // already on in find_bottle: no hold, still restored to that afterwards
        set_vision(&sh, "find_bottle", true);
        let mut a = act.take().unwrap();
        assert!(!grab_vision_on(&sh, &mut a, Command::Grab));
        assert!(a.grab_wait.is_none());
        let mut act = Some(a);
        restore_grab_vision(&sh, &mut act);
        assert!(sh.state().vision_on);
        assert_eq!(sh.state().mode, "find_bottle");
    }

    #[test]
    fn bottle_line_clipped_flag() {
        let b = |s: &str| bottle_in(&serde_json::from_str::<Value>(s).unwrap(), 40);
        let old = r#"{"t":"bottle","found":true,"bearing_deg":-12.5,"dist_mm":310.0}"#;
        assert_eq!(
            b(old),
            In::Bottle {
                found: true,
                bearing_deg: Some(-12.5),
                dist_mm: Some(310.0),
                age_ms: 40,
                clipped: false
            },
            "old vision line (no clipped field) = not clipped"
        );
        for side in ["left", "right", "both"] {
            let l =
                format!(r#"{{"t":"bottle","found":true,"bearing_deg":30.0,"clipped":"{side}"}}"#);
            assert!(
                matches!(
                    b(&l),
                    In::Bottle {
                        clipped: true,
                        dist_mm: None,
                        ..
                    }
                ),
                "{side}"
            );
        }
        for l in [
            r#"{"t":"bottle","found":true,"bearing_deg":3.0,"clipped":null}"#,
            r#"{"t":"bottle","found":true,"bearing_deg":3.0,"clipped":"none"}"#,
            r#"{"t":"bottle","found":false}"#,
        ] {
            assert!(matches!(b(l), In::Bottle { clipped: false, .. }), "{l}");
        }
    }

    #[test]
    fn feed_vision_colour_stand_in_handover_and_log_limit() {
        use crate::colour::LightSource;
        use crate::state::Detection;
        let (sh, _rx) = Shared::new(crate::config::Config::default());
        crate::colour::refresh_cfg(&sh, "[colour]\nlight_mode = \"backup\"\n").unwrap();
        let mut ev = sh.events.subscribe();
        let mut a = active();
        let mut n = 0u16;
        let mut red_frames = |k: u16| {
            for _ in 0..k {
                n += 1;
                let t = g5_protocol::Telemetry {
                    colour: Some(g5_protocol::Rgbc {
                        r: 600 + n,
                        g: 200,
                        b: 200,
                        c: 1000 + n,
                    }),
                    ..Default::default()
                };
                sh.state().telemetry = Some((t.clone(), Instant::now()));
                crate::colour::on_telemetry(&sh, &t);
            }
        };
        let camera = |state: &str| {
            sh.state().light = Some(Detection {
                data: json!({"t": "light", "state": state}),
                at: Instant::now(),
            });
        };
        // no camera, colour red: the colour sensor is fed to the run
        red_frames(3);
        feed_vision(&sh, &mut a, 0.0);
        assert_eq!(a.light_src, Some(LightSource::Colour));
        let fed = a.last_colour_at;
        assert!(fed.is_some());
        // same colour reading again: not fed twice
        feed_vision(&sh, &mut a, 0.1);
        assert_eq!(a.last_colour_at, fed);
        // fresh camera green: camera wins (handover)
        camera("green");
        feed_vision(&sh, &mut a, 0.2);
        assert_eq!(a.light_src, Some(LightSource::Camera));
        // camera fresh "none": colour red stands in again, but no second log pair within 1 s
        camera("none");
        red_frames(1);
        feed_vision(&sh, &mut a, 0.3);
        assert_eq!(a.light_src, Some(LightSource::Colour));
        assert_ne!(a.last_colour_at, fed);
        let mut logs = Vec::new();
        while let Ok(e) = ev.try_recv() {
            if let Event::Push(v) = e
                && v["t"] == "run_log"
            {
                logs.push(v["text"].as_str().unwrap_or("").to_string());
            }
        }
        assert_eq!(logs.len(), 2, "{logs:?}");
        assert!(logs[0].contains("stands in"), "{logs:?}");
        assert!(logs[1].contains("camera again"), "{logs:?}");
    }

    #[test]
    fn to_wire_reverse_and_scan_aim() {
        assert_eq!(
            to_wire(&cmd(g5_run::LegKind::Reverse { mm: 150 })).kind,
            LegKind::Reverse { mm: 150 }
        );
        assert_eq!(
            to_wire(&cmd(g5_run::LegKind::ScanAim {
                half_width_deg: 12.0,
                max_range_mm: 700
            }))
            .kind,
            LegKind::ScanAim {
                half_width_cdeg: 1200,
                max_range_mm: 700
            }
        );
        assert_eq!(
            to_wire(&cmd(g5_run::LegKind::Straight {
                stop: g5_run::Stop::ObjectConfirmed { mm: 15 }
            }))
            .kind,
            LegKind::Straight {
                stop: StopCond::ObjectConfirmed { mm: 15 }
            }
        );
        // out-of-range half widths clamp into the wire's 1..=4500
        assert_eq!(
            to_wire(&cmd(g5_run::LegKind::ScanAim {
                half_width_deg: 90.0,
                max_range_mm: 0
            }))
            .kind,
            LegKind::ScanAim {
                half_width_cdeg: 4500,
                max_range_mm: 0
            }
        );
    }
}
