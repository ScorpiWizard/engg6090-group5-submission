//! Local API: Unix socket, one JSON object per line (the team interface spec, "pi-software").
//! Clients: vision (Python), tools, a future planner. Debug by hand with
//! `socat - UNIX-CONNECT:/run/robotd/api.sock` and type `{"t":"status"}`.
use std::path::Path;
use std::sync::Arc;
use std::time::Instant;

use futures_util::{SinkExt, StreamExt};
use g5_protocol::{
    ARM_JOINTS, Config as DevConfig, HostMsg, Leg, LegKind, MOTOR_FULL, Param, ProbeCmd, StopCond,
    WallSide, features,
};
use serde_json::{Value, json};
use tokio::net::{UnixListener, UnixStream};
use tokio::sync::broadcast::error::RecvError;
use tokio_util::codec::{Framed, LinesCodec, LinesCodecError};
use tracing::{debug, info, warn};

use crate::state::{Detection, Event, Shared, telemetry_json};

/// 2 = protocol v1 commands (leg, drive, params, run, grab, interlocks, runs, record) exist.
pub const API_VERSION: u32 = 2;
pub const MAX_LINE: usize = 4096;
pub const MODES: &[&str] = &["idle", "find_light", "find_bottle"];

/// Bind the socket (replacing a stale one) with mode 0660.
pub fn bind(path: &Path) -> std::io::Result<UnixListener> {
    if let Some(dir) = path.parent() {
        std::fs::create_dir_all(dir)?;
    }
    if path.exists() {
        std::fs::remove_file(path)?;
    }
    let l = UnixListener::bind(path)?;
    use std::os::unix::fs::PermissionsExt;
    std::fs::set_permissions(path, std::fs::Permissions::from_mode(0o660))?;
    Ok(l)
}

pub async fn serve(listener: UnixListener, sh: Arc<Shared>) {
    loop {
        match listener.accept().await {
            Ok((stream, _)) => {
                let sh = sh.clone();
                tokio::spawn(async move { client(stream, sh).await });
            }
            Err(e) => {
                warn!("api accept failed: {e}");
                tokio::time::sleep(std::time::Duration::from_millis(100)).await;
            }
        }
    }
}

struct ClientGuard<'a>(&'a Shared);
impl Drop for ClientGuard<'_> {
    fn drop(&mut self) {
        self.0.state().clients -= 1;
    }
}

async fn client(stream: UnixStream, sh: Arc<Shared>) {
    sh.state().clients += 1;
    let _guard = ClientGuard(&sh);
    let mut io = Framed::new(stream, LinesCodec::new_with_max_length(MAX_LINE));
    let mut events = sh.events.subscribe();
    let mut name = String::from("?");
    let mut subs = Subs::default();
    // This client is driving right now (last drive/motors non-zero): zero the wheels if it drops.
    // A client that only started an auto run or sent legs must not stop the run by leaving.
    let mut driving = false;
    debug!("api client connected");
    loop {
        let reply: Option<Value> = tokio::select! {
            line = io.next() => match line {
                None => break,
                Some(Err(LinesCodecError::MaxLineLengthExceeded)) => Some(err("line longer than 4096 bytes")),
                Some(Err(LinesCodecError::Io(e))) => { debug!("api client {name}: {e}"); break }
                Some(Ok(line)) => {
                    let mut cand = None;
                    if let Ok(j) = serde_json::from_str::<Value>(&line) {
                        let nz = |k: &str| j.get(k).and_then(Value::as_f64).is_some_and(|x| x != 0.0);
                        cand = match j.get("t").and_then(Value::as_str) {
                            Some("drive") => Some(nz("v_mm_s") || nz("w_dps")),
                            Some("motors") => Some(nz("left") || nz("right")),
                            Some("stop") => Some(false),
                            _ => None,
                        };
                    }
                    let reply = handle_line(&sh, &line, &mut name, &mut subs);
                    // A refused drive (error reply) does not make this client a driver.
                    if let Some(c) = cand
                        && !reply.as_ref().is_some_and(|r| r["t"] == "error")
                    {
                        driving = c;
                    }
                    reply
                }
            },
            ev = events.recv() => match ev {
                Ok(Event::Mode(m)) => Some(json!({"t": "mode", "mode": m})),
                Ok(Event::Vision(on)) => Some(json!({"t": "vision", "on": on})),
                Ok(Event::Link(l)) => Some(json!({"t": "link", "link": l})),
                Ok(Event::Telemetry(t)) if subs.telemetry => Some(json!({"t": "telemetry", "data": telemetry_json(&t)})),
                Ok(Event::Telemetry(_)) => None,
                Ok(Event::EspLog { level, t_ms, text }) if subs.logs => Some(json!({"t": "log", "level": level, "t_ms": t_ms, "text": text})),
                Ok(Event::EspLog { .. }) => None,
                Ok(Event::Dev(v)) if subs.logs => Some(v),
                Ok(Event::Dev(_)) => None,
                Ok(Event::Push(v)) => Some(v),
                Ok(Event::LegDone { .. } | Event::Sent(_) | Event::Input(_) | Event::EspReset) => None,
                Err(RecvError::Lagged(n)) => { debug!("api client {name} lagged {n} events"); None }
                Err(RecvError::Closed) => break,
            },
        };
        if let Some(v) = reply {
            let is_ack = v["t"] == "hello_ack";
            if io.send(v.to_string()).await.is_err() {
                break;
            }
            if is_ack {
                let (mode, on) = {
                    let s = sh.state();
                    (s.mode.clone(), s.vision_on)
                };
                if io
                    .send(json!({"t": "mode", "mode": mode}).to_string())
                    .await
                    .is_err()
                    || io
                        .send(json!({"t": "vision", "on": on}).to_string())
                        .await
                        .is_err()
                {
                    break;
                }
            }
        }
    }
    info!("api client {name} disconnected");
    // A driving client went away: zero the wheels now instead of coasting through the ttl.
    // Never while a leg or an auto/assisted run is active: firmware 6b6b3fd ends the running leg
    // (LegDone Aborted) on ANY Drive/SetMotors, zero included (safety review).
    if driving && sh.state().proto_ok && !leg_or_run_active(&sh) {
        info!("api client {name} left while driving: wheels to 0");
        let _ = sh.cmds.try_send(HostMsg::Drive {
            v_mm_s: 0,
            w_cdeg_s: 0,
            ttl_ms: 0,
        });
        let _ = sh.cmds.try_send(HostMsg::SetMotors { left: 0, right: 0 });
    }
}

/// What a client asked to have pushed to it (`{"t":"sub", ...}`).
#[derive(Debug, Default)]
pub struct Subs {
    pub telemetry: bool,
    /// ESP32 Log lines and Faults as `{"t":"log",...}` (probe results), plus `ack`, `fault`
    /// and `i2c_scan` objects.
    pub logs: bool,
}

/// `{"t":"probe","cmd":...}` -> ProbeCmd (design notes). Limits match the firmware's caps.
pub fn parse_probe(v: &Value) -> Result<ProbeCmd, String> {
    let num = |k: &str, def: u64, max: u64| -> Result<u64, String> {
        match v.get(k) {
            None => Ok(def),
            Some(x) => match x.as_u64() {
                Some(n) if n <= max => Ok(n),
                _ => Err(format!("{k} must be an integer 0..={max}")),
            },
        }
    };
    let flag = |k: &str| v.get(k).and_then(Value::as_bool).unwrap_or(false);
    match v.get("cmd").and_then(Value::as_str).unwrap_or("") {
        "levels" => Ok(ProbeCmd::Levels),
        "lowtest" => Ok(ProbeCmd::LowTest),
        "i2c_pairs" => Ok(ProbeCmd::I2cPairs { all: flag("all") }),
        "watch" => Ok(ProbeCmd::WatchEdges {
            ms: num("ms", 2000, 60_000)? as u16,
            pull_up: flag("pull_up"),
        }),
        "motor_pulse" => {
            let gpio = match v.get("gpio").and_then(Value::as_u64) {
                Some(g) if g <= 48 => g as u8,
                _ => return Err("motor_pulse needs gpio 0..=48".into()),
            };
            Ok(ProbeCmd::MotorPulse {
                gpio,
                duty_pct: num("duty_pct", 20, 40)? as u8,
                ms: num("ms", 200, 500)? as u16,
            })
        }
        "mux" => {
            let pin = |k: &str| match v.get(k).and_then(Value::as_u64) {
                Some(g) if g <= 48 => Ok(g as u8),
                _ => Err(format!("mux needs {k} 0..=48")),
            };
            Ok(ProbeCmd::Mux {
                sda: pin("sda")?,
                scl: pin("scl")?,
            })
        }
        other => Err(format!(
            "probe cmd must be levels | lowtest | i2c_pairs | watch | motor_pulse | mux, not {other:?}"
        )),
    }
}

/// Servo pulse: 0 (channel off) or SERVO_MIN_US..=SERVO_MAX_US.
pub const SERVO_MIN_US: u64 = 400;
pub const SERVO_MAX_US: u64 = 2700;
/// PCA9685 channels.
pub const SERVO_CHANNELS: u64 = 16;
/// The firmware clamps TelemetryHz to this.
pub const TELEMETRY_HZ_MAX: u64 = 100;

fn pulse(x: Option<&Value>) -> Option<u16> {
    match x.and_then(Value::as_u64) {
        Some(0) => Some(0),
        Some(us) if (SERVO_MIN_US..=SERVO_MAX_US).contains(&us) => Some(us as u16),
        _ => None,
    }
}

/// `{"t":"servo","ch":0..=15,"us":0|400..=2700}` -> SetServo.
pub fn parse_servo(v: &Value) -> Result<HostMsg, String> {
    let ch = match v.get("ch").and_then(Value::as_u64) {
        Some(c) if c < SERVO_CHANNELS => c as u8,
        _ => return Err(format!("servo needs ch 0..={}", SERVO_CHANNELS - 1)),
    };
    let us = pulse(v.get("us"))
        .ok_or_else(|| format!("servo us must be 0 (off) or {SERVO_MIN_US}..={SERVO_MAX_US}"))?;
    Ok(HostMsg::SetServo { ch, us })
}

/// `{"t":"arm","us":[6 pulses],"duration_ms":0..=65535}` -> ArmPose (duration defaults to 0).
pub fn parse_arm(v: &Value) -> Result<HostMsg, String> {
    let bad = || {
        format!(
            "arm us must be {ARM_JOINTS} values, each 0 (off) or {SERVO_MIN_US}..={SERVO_MAX_US}"
        )
    };
    let list = v.get("us").and_then(Value::as_array).ok_or_else(bad)?;
    if list.len() != ARM_JOINTS {
        return Err(bad());
    }
    let mut us = [0u16; ARM_JOINTS];
    for (slot, x) in us.iter_mut().zip(list) {
        *slot = pulse(Some(x)).ok_or_else(bad)?;
    }
    let duration_ms = match v.get("duration_ms") {
        None => 0,
        Some(d) => match d.as_u64() {
            Some(d) if d <= u16::MAX as u64 => d as u16,
            _ => return Err("arm duration_ms must be an integer 0..=65535".into()),
        },
    };
    Ok(HostMsg::ArmPose { us, duration_ms })
}

/// `{"t":"config","telemetry_hz":0..=100}` -> SetConfig(TelemetryHz).
pub fn parse_config(v: &Value) -> Result<HostMsg, String> {
    match v.get("telemetry_hz").map(Value::as_u64) {
        Some(Some(hz)) if hz <= TELEMETRY_HZ_MAX => {
            Ok(HostMsg::SetConfig(DevConfig::TelemetryHz(hz as u8)))
        }
        Some(_) => Err(format!(
            "config telemetry_hz must be an integer 0..={TELEMETRY_HZ_MAX}"
        )),
        None => Err("config needs telemetry_hz".into()),
    }
}

/// Leg ids the API hands out when a client gives none (the run controller uses 1..).
static NEXT_API_LEG: std::sync::atomic::AtomicU16 = std::sync::atomic::AtomicU16::new(0xF000);

fn wall_side(s: &str) -> Result<WallSide, String> {
    match s {
        "left" => Ok(WallSide::Left),
        "right" => Ok(WallSide::Right),
        "both" => Ok(WallSide::Both),
        "auto" => Ok(WallSide::Auto),
        o => Err(format!(
            "side must be left | right | both | auto, not {o:?}"
        )),
    }
}

fn u16_field(v: &Value, k: &str, def: u16) -> Result<u16, String> {
    match v.get(k) {
        None | Some(Value::Null) => Ok(def),
        Some(x) => match x.as_f64() {
            Some(n) if (0.0..=65535.0).contains(&n) => Ok(n.round() as u16),
            _ => Err(format!("{k} must be a number 0..=65535")),
        },
    }
}

/// `{"t":"leg","stop":{...}}` stop object -> StopCond.
pub fn parse_stop(v: Option<&Value>) -> Result<StopCond, String> {
    let Some(s) = v else {
        return Ok(StopCond::None);
    };
    let ty = s.get("type").and_then(Value::as_str).unwrap_or("none");
    let mm = || match s.get("mm").and_then(Value::as_f64) {
        Some(n) if (0.0..=65535.0).contains(&n) => Ok(n.round() as u16),
        _ => Err(format!("stop {ty} needs mm 0..=65535")),
    };
    match ty {
        "distance" => Ok(StopCond::Distance { mm: mm()? }),
        "front_wall" => Ok(StopCond::FrontWall { mm: mm()? }),
        "object" => Ok(StopCond::Object { mm: mm()? }),
        // host vouches it is the bottle (camera sees it): the ESP32 arms the close stop
        "object_confirmed" => Ok(StopCond::ObjectConfirmed { mm: mm()? }),
        "side_open" => Ok(StopCond::SideOpen {
            side: wall_side(s.get("side").and_then(Value::as_str).unwrap_or("auto"))?,
            min_mm: mm()?,
        }),
        "none" => Ok(StopCond::None),
        o => Err(format!(
            "stop type must be distance | front_wall | object | object_confirmed | side_open | none, not {o:?}"
        )),
    }
}

/// `{"t":"leg",...}` (the team interface spec v1) -> Leg. Angles in degrees, + = left.
pub fn parse_leg(v: &Value) -> Result<Leg, String> {
    let id = match v.get("id") {
        None | Some(Value::Null) => {
            NEXT_API_LEG.fetch_add(1, std::sync::atomic::Ordering::Relaxed) | 0xF000
        }
        Some(x) => match x.as_u64() {
            Some(n) if (1..=65535).contains(&n) => n as u16,
            _ => return Err("leg id must be 1..=65535".into()),
        },
    };
    let kind = match v.get("kind").and_then(Value::as_str).unwrap_or("") {
        "follow_wall" => LegKind::FollowWall {
            side: wall_side(v.get("side").and_then(Value::as_str).unwrap_or("auto"))?,
            setpoint_mm: u16_field(v, "setpoint_mm", 0)?,
            stop: parse_stop(v.get("stop"))?,
        },
        "straight" => LegKind::Straight {
            stop: parse_stop(v.get("stop"))?,
        },
        "turn" => {
            let deg = v
                .get("turn_deg")
                .and_then(Value::as_f64)
                .ok_or("turn needs turn_deg (+ = left)")?;
            if !(-720.0..=720.0).contains(&deg) {
                return Err("turn_deg must be -720..=720".into());
            }
            LegKind::Turn {
                deg_c: (deg * 100.0).round() as i32,
            }
        }
        "reverse" => {
            // back straight up by mm (ESP32 caps it at limits.reverse_max_mm, speed at
            // limits.reverse_speed_mm_s); LegDone dist_mm comes back negative
            let mm = match v.get("mm").and_then(Value::as_f64) {
                Some(n) if (1.0..=65535.0).contains(&n) => n.round() as u16,
                _ => {
                    return Err(
                        "reverse needs mm 1..=65535 (ESP32 limit limits.reverse_max_mm)".into(),
                    );
                }
            };
            LegKind::Reverse { mm }
        }
        "scan_aim" => {
            // rotate +-half_width_deg recording the front ToF, then aim at the closest object
            // within max_range_mm (0 = wall.max_mm); speed = sweep deg/s (0 = turn.scan_rate_dps)
            let hw = v
                .get("half_width_deg")
                .and_then(Value::as_f64)
                .ok_or("scan_aim needs half_width_deg (0.01..=45)")?;
            if !(0.01..=45.0).contains(&hw) {
                return Err("half_width_deg must be 0.01..=45".into());
            }
            LegKind::ScanAim {
                half_width_cdeg: (hw * 100.0).round() as u16,
                max_range_mm: u16_field(v, "max_range_mm", 0)?,
            }
        }
        o => {
            return Err(format!(
                "leg kind must be follow_wall | straight | turn | reverse | scan_aim, not {o:?}"
            ));
        }
    };
    let timeout_ms = match v.get("timeout_ms") {
        None | Some(Value::Null) => 0,
        Some(x) => match x.as_u64() {
            Some(n) if n <= 600_000 => n as u32,
            _ => return Err("timeout_ms must be 0..=600000".into()),
        },
    };
    Ok(Leg {
        id,
        kind,
        speed_mm_s: u16_field(v, "speed_mm_s", 0)?,
        timeout_ms,
        max_dist_mm: u16_field(v, "max_dist_mm", 0)?,
    })
}

/// Red light now (fresh) for the interlocks: vision, or the colour sensor standing in for it
/// with `[colour] light_mode = "backup"` (colour::red_now; with "off" exactly the vision light).
pub fn red_light_now(sh: &Shared) -> bool {
    crate::colour::red_now(&sh.state(), Instant::now())
}

/// `{"t":"drive","v_mm_s":N,"w_dps":N}` -> Drive (ttl from robotd settings). Returns the
/// message and whether the red-light interlock clamped it.
pub fn parse_drive(sh: &Shared, v: &Value) -> Result<(HostMsg, bool), String> {
    let num = |k: &str| v.get(k).and_then(Value::as_f64).unwrap_or(0.0);
    let mut vf = num("v_mm_s").clamp(-1000.0, 1000.0);
    let w = num("w_dps").clamp(-720.0, 720.0);
    let mut clamped = false;
    if vf > 0.0 && sh.state().interlock_red && red_light_now(sh) {
        vf = 0.0;
        clamped = true;
    }
    Ok((
        HostMsg::Drive {
            v_mm_s: vf.round() as i16,
            w_cdeg_s: (w * 100.0).round() as i32,
            ttl_ms: sh.cfg.drive_ttl_ms.min(500),
        },
        clamped,
    ))
}

/// `{"t":"param","key":K,"value":V}`: live edit of a robot.toml key (not saved until params_save).
/// ESP32-side keys are also sent at once (SetParam) when the link is up.
pub fn param_set(sh: &Shared, v: &Value) -> Value {
    let Some(key) = v.get("key").and_then(Value::as_str) else {
        return err("param needs key");
    };
    let Some(value) = v.get("value") else {
        return err("param needs value");
    };
    if let Some(x) = value.as_f64()
        && !(x.is_finite() && x.abs() < 1e30)
    {
        return err(&format!("param {key}: {value} is not a usable number"));
    }
    let esp = Param::from_name(key);
    let esp_f = esp.map(|_| match value {
        Value::Bool(b) => f32::from(u8::from(*b)),
        x => x.as_f64().unwrap_or(f64::NAN) as f32,
    });
    // ESP32 keys: the protocol's range table (the ESP32 answers BadArgument to the same check),
    // so a refused value is never applied to robot.toml and never saved.
    if let (Some(p), Some(f)) = (esp, esp_f)
        && !p.valid(f)
    {
        return err(&format!(
            "param {key}: {value} refused (out of range for the ESP32, BadArgument)"
        ));
    }
    {
        let mut g = sh.params();
        let Some(store) = g.as_mut() else {
            return err("no robot.toml loaded");
        };
        let old = store.values().get(key).cloned();
        if let Some(p) = esp {
            let prev = sh
                .esp_params
                .lock()
                .unwrap_or_else(|p| p.into_inner())
                .iter()
                .find(|(k, _)| *k == p)
                .map_or(p.default_value(), |e| e.1);
            sh.param_undo
                .lock()
                .unwrap_or_else(|p| p.into_inner())
                .entry(p)
                .or_insert((old.clone(), prev));
        }
        if let Err(e) = store.set(key, value) {
            if let Some(p) = esp {
                sh.param_undo
                    .lock()
                    .unwrap_or_else(|p| p.into_inner())
                    .remove(&p);
            }
            return err(&format!("param {key}: {e}"));
        }
        // Pi-side keys g5-run reads: a value that would make every run start fail is refused now.
        if esp.is_none()
            && let Err(e) = g5_run::RobotCfg::from_toml_str(&store.text())
        {
            if let Some(o) = old {
                let _ = store.set(key, &o);
            }
            return err(&format!("param {key}: {value} refused: {e}"));
        }
        // Already checked by RobotCfg above, so this cannot fail.
        if key.starts_with("colour.")
            || key == "run.light_fresh_ms"
            || key == "run.light_timeout_ms"
        {
            let _ = crate::colour::refresh_cfg(sh, &store.text());
        }
    }
    if let (Some(p), Some(f)) = (esp, esp_f) {
        if let Some(e) = sh
            .esp_params
            .lock()
            .unwrap_or_else(|p| p.into_inner())
            .iter_mut()
            .find(|(k, _)| *k == p)
        {
            e.1 = f;
        }
        if sh.state().proto_ok {
            let _ = send_cmd(sh, HostMsg::SetParam { key: p, value: f });
        }
    }
    let dirty = sh.params().as_ref().is_some_and(|s| s.dirty());
    let out =
        json!({"t": "param", "key": key, "value": value, "esp": esp.is_some(), "dirty": dirty});
    // Other panels learn of it via `logs` subscribers (and the recorder).
    let mut ch = out.clone();
    ch["t"] = json!("param_changed");
    let _ = sh.events.send(Event::Dev(ch));
    out
}

/// f32 from the ESP32 shown with 6 significant digits (245.0 not 245.00000762939453).
pub fn round6(v: f32) -> f64 {
    let f = v as f64;
    if f == 0.0 || !f.is_finite() {
        return f;
    }
    let mag = f.abs().log10().floor() as i32;
    let scale = 10f64.powi(5 - mag);
    (f * scale).round() / scale
}

/// `{"t":"params"}` reply.
pub fn params_json(sh: &Shared) -> Value {
    let g = sh.params();
    let Some(store) = g.as_ref() else {
        return json!({"t": "params", "values": {}, "source": null, "dirty": false, "error": "no robot.toml loaded"});
    };
    let (_, missing, unknown) = crate::paramsync::esp_list(store);
    let s = sh.state();
    json!({
        "t": "params", "values": store.values(), "source": store.path(), "dirty": store.dirty(),
        "esp_keys": g5_protocol::Param::ALL.iter().map(|p| p.name()).collect::<Vec<_>>(),
        "esp_missing": missing, "esp_unknown": unknown,
        "device": s.dev_params.iter().map(|(k, v)| (k.clone(), json!(round6(*v)))).collect::<serde_json::Map<_, _>>(),
        "params_ok": s.params_ok, "params_error": s.params_error,
    })
}

/// Name of one `g5_protocol::features` bit, by index (Fault NotBuiltIn detail).
pub fn feature_name(bit: u32) -> &'static str {
    match 1u32.checked_shl(bit).unwrap_or(0) {
        features::LINK => "link",
        features::DRIVE => "drive",
        features::ENCODERS => "encoders",
        features::I2C => "i2c",
        features::TOF => "tof",
        features::COLOUR => "colour",
        features::ARM => "arm",
        features::STATUS_LED => "status_led",
        features::IMU => "imu",
        features::PROBE => "probe",
        features::MOTION => "motion",
        features::BRINGUP => "bringup",
        _ => "?",
    }
}

/// Queue a command for the ESP32 with the API checks: link not down, motion only after a
/// matching Hello, and (once the Hello told us) the firmware has the feature `need` (0 = any).
fn queue(sh: &Shared, msg: HostMsg, need: u32) -> Option<Value> {
    let (link, proto_ok, feats) = {
        let s = sh.state();
        (s.link, s.proto_ok, s.esp_features)
    };
    if link == crate::state::LinkState::Down {
        return Some(err(
            "ESP32 link down: is it plugged in and robotd running the port?",
        ));
    }
    if crate::link::is_motion(&msg) && !proto_ok {
        return Some(err(
            "motion refused: ESP32 link not up with a matching protocol version",
        ));
    }
    if crate::link::needs_params(&msg) && sh.cfg.require_params && !sh.state().params_ok {
        let why = sh.state().params_error.clone().unwrap_or_default();
        return Some(err(&format!(
            "legs/drive refused until every robot.toml param is acked by the ESP32 ({why})"
        )));
    }
    if need != 0 && proto_ok && feats & need == 0 {
        return Some(err(&format!(
            "ESP32 firmware built without {} (features {feats:#x}): flash a build with it",
            feature_name(need.trailing_zeros())
        )));
    }
    let cmd = format!("{msg:?}");
    send_cmd(sh, msg).or_else(|| Some(json!({"t": "queued", "cmd": cmd})))
}

fn err(msg: &str) -> Value {
    json!({"t": "error", "msg": msg})
}

/// Handle one line from a client; returns the reply, if any.
pub fn handle_line(sh: &Shared, line: &str, name: &mut String, subs: &mut Subs) -> Option<Value> {
    let line = line.trim();
    if line.is_empty() {
        return None;
    }
    let v: Value = match serde_json::from_str(line) {
        Ok(v) => v,
        Err(e) => return Some(err(&format!("bad JSON: {e}"))),
    };
    let t = v.get("t").and_then(Value::as_str).unwrap_or("");
    if name == "vision" {
        sh.state().vision_seen = Some(Instant::now());
    }
    // Recorder: vision lines and operator commands (not hb/status/params reads; drive at 10 Hz is fine).
    if !matches!(
        t,
        "hb" | "status" | "params" | "runs" | "hello" | "sub" | "interlocks" | "vision"
    ) || (t == "interlocks" && (v.get("red_light").is_some() || v.get("too_close").is_some()))
    {
        let mut rec = v.clone();
        if let Some(o) = rec.as_object_mut() {
            o.insert("src".into(), json!(name.as_str()));
            o.insert("in".into(), json!(t));
            o.insert("t".into(), json!("input"));
        }
        let _ = sh.events.send(Event::Input(rec));
    }
    match t {
        // Safety review (3): mid-run, only the run's owner may move, configure or arm the robot.
        // stop, leg_abort, run stop and run pause stay open to everyone (they only stop things).
        _ if guarded(t, &v) && run_guard(sh, name).is_some() => run_guard(sh, name),
        "hello" => {
            *name = v
                .get("name")
                .and_then(Value::as_str)
                .unwrap_or("?")
                .chars()
                .take(32)
                .collect();
            info!("api client hello: {name}");
            if name == "vision" {
                sh.state().vision_seen = Some(Instant::now());
            }
            // The client loop follows hello_ack with the current mode line.
            Some(json!({"t": "hello_ack", "v": API_VERSION, "robotd": env!("CARGO_PKG_VERSION")}))
        }
        "light" => {
            let red = v.get("state").and_then(Value::as_str) == Some("red");
            // Safety review (6): a forward API leg already running when a fresh red arrives is
            // aborted (the interlock refuses new ones; runs handle red themselves in g5-run).
            let abort = {
                let mut s = sh.state();
                s.light = Some(Detection {
                    data: v,
                    at: Instant::now(),
                });
                let hit = red
                    && s.interlock_red
                    && s.api_fwd_leg.is_some()
                    && s.api_fwd_leg == s.leg_in_flight;
                if hit {
                    s.api_fwd_leg = None;
                }
                hit
            };
            if abort {
                warn!("red light: aborting the forward API leg in flight (interlocks red_light)");
                let _ = sh.cmds.try_send(HostMsg::LegAbort);
                let _ = sh.events.send(Event::Push(
                    json!({"t": "interlock", "kind": "red_light", "what": "leg aborted"}),
                ));
            }
            // colour backup / fuse: camera red time, camera green streak, fused change log
            crate::colour::on_camera(sh);
            sh.vision_new.notify_one();
            None
        }
        "bottle" => {
            sh.state().bottle = Some(Detection {
                data: v,
                at: Instant::now(),
            });
            sh.vision_new.notify_one();
            None
        }
        "hb" => None,
        "status" => Some(sh.status_json()),
        "set_mode" => {
            let m = v.get("mode").and_then(Value::as_str).unwrap_or("");
            if !MODES.contains(&m) {
                return Some(err(&format!("mode must be one of {MODES:?}")));
            }
            sh.state().mode = m.to_string();
            let _ = sh.events.send(Event::Mode(m.to_string()));
            None
        }
        "vision" => {
            let Some(on) = v.get("on").and_then(Value::as_bool) else {
                return Some(json!({"t": "vision", "on": sh.state().vision_on}));
            };
            let changed = {
                let mut s = sh.state();
                std::mem::replace(&mut s.vision_on, on) != on
            };
            if changed {
                info!("vision {} (asked by {name})", if on { "on" } else { "off" });
                let _ = sh.events.send(Event::Vision(on));
            }
            Some(json!({"t": "vision", "on": on}))
        }
        "sub" => {
            let flag = |k| v.get(k).and_then(Value::as_bool);
            match (flag("telemetry"), flag("logs")) {
                (None, None) => subs.telemetry = true,
                (t, l) => {
                    subs.telemetry = t.unwrap_or(subs.telemetry);
                    subs.logs = l.unwrap_or(subs.logs);
                }
            }
            None
        }
        "probe" => {
            let cmd = match parse_probe(&v) {
                Ok(c) => c,
                Err(e) => return Some(err(&e)),
            };
            let (link, proto_ok) = {
                let s = sh.state();
                (s.link, s.proto_ok)
            };
            if link == crate::state::LinkState::Down {
                return Some(err(
                    "ESP32 link down: is it plugged in and robotd running the port?",
                ));
            }
            if crate::link::is_motion(&HostMsg::Probe(cmd)) && !proto_ok {
                return Some(err(
                    "motion refused: ESP32 link not up with a matching protocol version",
                ));
            }
            send_cmd(sh, HostMsg::Probe(cmd))
                .or_else(|| Some(json!({"t": "queued", "cmd": format!("{cmd:?}")})))
        }
        "stop" => {
            // Hard stop on the ESP32 at once (own path past the command queue: never dropped,
            // never behind a slow command), and end any run / grab (recorder closes it "stopped").
            sh.stop_now.notify_one();
            let r = None;
            if let Some(tx) = sh.run_tx.get() {
                let _ = tx.try_send(crate::runctl::RunReq::Cmd(g5_run::Command::Stop));
            }
            r
        }
        "leg" => match parse_leg(&v) {
            Ok(l)
                if !matches!(
                    l.kind,
                    LegKind::Turn { .. } | LegKind::Reverse { .. } | LegKind::ScanAim { .. }
                ) && sh.state().interlock_red
                    && red_light_now(sh) =>
            {
                let _ = sh.events.send(Event::Push(
                    json!({"t": "interlock", "kind": "red_light", "what": "leg refused"}),
                ));
                Some(err(
                    "red light: forward legs refused (interlocks red_light)",
                ))
            }
            Ok(l) => {
                let id = l.id;
                let fwd = !matches!(
                    l.kind,
                    LegKind::Turn { .. } | LegKind::Reverse { .. } | LegKind::ScanAim { .. }
                );
                queue(sh, HostMsg::Leg(l), features::MOTION).map(|mut r| {
                    if r["t"] == "queued" {
                        r["id"] = json!(id);
                        if fwd {
                            sh.state().api_fwd_leg = Some(id);
                        }
                    }
                    r
                })
            }
            Err(e) => Some(err(&e)),
        },
        "leg_abort" => queue(sh, HostMsg::LegAbort, 0),
        // Panel watchdog zeros (drive 0 / motors 0) during a leg or a run: a no-op, since the
        // firmware would end the running leg on any Drive/SetMotors (6b6b3fd).
        "drive" | "motors" if zero_drive(t, &v) && leg_or_run_active(sh) => None,
        "drive" => match parse_drive(sh, &v) {
            Ok((m, clamped)) => {
                if matches!(m, HostMsg::Drive { v_mm_s, w_cdeg_s, .. } if v_mm_s != 0 || w_cdeg_s != 0)
                {
                    crate::recglue::note_drive(sh);
                }
                if clamped {
                    let _ = sh.events.send(Event::Push(
                        json!({"t": "interlock", "what": "red_light", "action": "forward speed held at 0"}),
                    ));
                }
                // Drive repeats at 10 Hz: reply only on errors.
                queue(sh, m, features::MOTION).filter(|r| r["t"] != "queued")
            }
            Err(e) => Some(err(&e)),
        },
        "param" => Some(param_set(sh, &v)),
        "params" => Some(params_json(sh)),
        "params_save" => {
            let mut g = sh.params();
            let Some(store) = g.as_mut() else {
                return Some(err("no robot.toml loaded"));
            };
            match store.save() {
                Ok(backup) => {
                    info!(path = %store.path().display(), ?backup, "robot.toml saved (by {name})");
                    Some(json!({"t": "params_saved", "path": store.path(), "backup": backup}))
                }
                Err(e) => Some(err(&format!("saving robot.toml: {e:#}"))),
            }
        }
        "params_reload" => {
            let res = {
                let mut g = sh.params();
                match g.as_mut() {
                    None => Err("no robot.toml loaded".to_string()),
                    Some(store) => store.reload().map_err(|e| format!("{e:#}")).map(|_| {
                        crate::paramsync::refresh_list(sh, store);
                        let colour = crate::colour::refresh_cfg(sh, &store.text()).err();
                        (store.path().display().to_string(), colour)
                    }),
                }
            };
            match res {
                Ok((path, colour_err)) => {
                    sh.state().params_ok = false;
                    sh.repush.notify_one();
                    match colour_err {
                        // The rest reloaded; robotd keeps the previous [colour] (calib must see it).
                        Some(e) => Some(err(&format!("params_reload {path}: {e}"))),
                        None => Some(json!({"t": "params_reloaded", "path": path})),
                    }
                }
                Err(e) => Some(err(&e)),
            }
        }
        "run" => {
            let Some(tx) = sh.run_tx.get() else {
                return Some(err("run controller not running"));
            };
            let cmd = v.get("cmd").and_then(Value::as_str).unwrap_or("");
            let req = match cmd {
                "start" => {
                    // the owner is set by runctl only when the start succeeds (safety review (1))
                    let m = v.get("mode").and_then(Value::as_str).unwrap_or("auto");
                    let Some(mode) = crate::runctl::parse_mode(m) else {
                        return Some(err("run mode must be auto | assisted | manual"));
                    };
                    crate::runctl::RunReq::Start {
                        mode,
                        route: v
                            .get("route")
                            .and_then(Value::as_str)
                            .unwrap_or("default")
                            .to_string(),
                        owner: name.to_string(),
                        label: v
                            .get("label")
                            .and_then(Value::as_str)
                            .unwrap_or("")
                            .chars()
                            .take(64)
                            .collect(),
                    }
                }
                "stop" => crate::runctl::RunReq::Cmd(g5_run::Command::Stop),
                "pause" => crate::runctl::RunReq::Cmd(g5_run::Command::Pause),
                "resume" => crate::runctl::RunReq::Cmd(g5_run::Command::Resume),
                "next" => crate::runctl::RunReq::Cmd(g5_run::Command::Next),
                o => {
                    return Some(err(&format!(
                        "run cmd must be start | stop | pause | resume | next, not {o:?}"
                    )));
                }
            };
            if cmd == "stop" {
                // Stop acts at once on the ESP32 too, whatever the controller is doing.
                sh.stop_now.notify_one();
            }
            match tx.try_send(req) {
                Ok(()) => Some(json!({"t": "queued", "cmd": format!("run {cmd}")})),
                Err(_) => Some(err("run controller busy")),
            }
        }
        "grab" => {
            // {"t":"grab","dry":true}: the arm sequence in place, no search/drive/bottle checks
            let dry = match v.get("dry") {
                None | Some(Value::Null) => false,
                Some(Value::Bool(b)) => *b,
                Some(_) => return Some(err("grab dry must be true or false")),
            };
            if !crate::runctl::arm_available(sh) {
                let feats = sh.state().esp_features;
                return Some(err(&format!(
                    "{} (ESP32 features {feats:#x}{})",
                    g5_run::ARM_UNAVAILABLE,
                    if sh.state().servo_fault {
                        ", ServoDriverInit fault"
                    } else {
                        ""
                    }
                )));
            }
            if dry && crate::runctl::auto_run_active(sh) {
                return Some(err(
                    "dry grab refused: an auto/assisted run is active (dry runs only with no run or in manual)",
                ));
            }
            let Some(tx) = sh.run_tx.get() else {
                return Some(err("run controller not running"));
            };
            let cmd = if dry {
                g5_run::Command::GrabDry
            } else {
                g5_run::Command::Grab
            };
            match tx.try_send(crate::runctl::RunReq::Cmd(cmd)) {
                Ok(()) => Some(json!({"t": "queued", "cmd": "grab", "dry": dry})),
                Err(_) => Some(err("run controller busy")),
            }
        }
        "runs" => {
            let g = sh.recorder.lock().unwrap_or_else(|p| p.into_inner());
            match g.as_ref() {
                None => Some(err("recorder off (run_dir not writable?)")),
                Some(r) => Some(
                    json!({"t": "runs", "dir": sh.cfg.run_dir, "runs": serde_json::to_value(r.list()).unwrap_or(Value::Null)}),
                ),
            }
        }
        "record" => match v.get("on").and_then(Value::as_bool) {
            Some(true) => {
                if sh
                    .state()
                    .run_state
                    .get("state")
                    .and_then(Value::as_str)
                    .is_some_and(|s| !matches!(s, "idle" | "done" | "failed"))
                {
                    return Some(err("a run is active and already recorded"));
                }
                let label = v.get("label").and_then(Value::as_str).unwrap_or("drive");
                match crate::recglue::start(sh, "drive", "manual", label, None, None) {
                    Some(id) => Some(json!({"t": "record", "on": true, "id": id})),
                    None => Some(err("recording failed to start (see robotd log)")),
                }
            }
            Some(false) => {
                crate::recglue::stop(sh, "ok");
                Some(json!({"t": "record", "on": false}))
            }
            None => Some(
                json!({"t": "record", "on": sh.state().recording.is_some(), "dir": sh.state().recording}),
            ),
        },
        "zero_heading" => queue(sh, HostMsg::ZeroHeading, features::MOTION),
        "gyro_calibrate" => {
            let ms = v
                .get("ms")
                .and_then(Value::as_u64)
                .unwrap_or(2000)
                .min(10_000) as u16;
            queue(sh, HostMsg::GyroCalibrate { ms }, features::IMU)
        }
        "get_params" => queue(sh, HostMsg::GetParams, features::MOTION),
        "interlocks" => {
            let red = v.get("red_light").and_then(Value::as_bool);
            let tc = v.get("too_close").and_then(Value::as_bool);
            let (r, t) = set_interlocks(sh, red, tc);
            let out = json!({"t": "interlocks", "red_light": r, "too_close": t, "link_loss": true});
            if red.is_some() || tc.is_some() {
                info!("interlocks red_light={r} too_close={t} (by {name})");
                let _ = sh.events.send(Event::Push(out.clone()));
                None
            } else {
                Some(out)
            }
        }
        // Servos hold their pose (no expiry, unlike motors); `stop` or the ESP32 watchdog limps them.
        "servo" => match parse_servo(&v) {
            Ok(m) => queue(sh, m, features::ARM),
            Err(e) => Some(err(&e)),
        },
        "arm" => match parse_arm(&v) {
            Ok(m) => queue(sh, m, features::ARM),
            Err(e) => Some(err(&e)),
        },
        "reset_encoders" => queue(sh, HostMsg::ResetEncoders, features::ENCODERS),
        "request_sensors" => queue(sh, HostMsg::RequestSensors, 0),
        "i2c_scan" => queue(sh, HostMsg::I2cScan, features::I2C),
        "config" => match parse_config(&v) {
            Ok(m) => queue(sh, m, 0),
            Err(e) => Some(err(&e)),
        },
        "motors" => {
            if !sh.state().proto_ok {
                return Some(err(
                    "motion refused: ESP32 link not up with a matching protocol version",
                ));
            }
            let get = |k| {
                v.get(k)
                    .and_then(Value::as_i64)
                    .unwrap_or(0)
                    .clamp(-(MOTOR_FULL as i64), MOTOR_FULL as i64) as i16
            };
            let (mut left, mut right) = (get("left"), get("right"));
            // Red-light interlock: keep only the turning part (no forward travel on a fresh red).
            let fwd = (i32::from(left) + i32::from(right)) / 2;
            if fwd > 0 && sh.state().interlock_red && red_light_now(sh) {
                left = (i32::from(left) - fwd) as i16;
                right = (i32::from(right) - fwd) as i16;
                let _ = sh.events.send(Event::Push(json!({"t": "interlock", "kind": "red_light", "what": "motors forward clamped"})));
            }
            if left != 0 || right != 0 {
                crate::recglue::note_drive(sh);
            }
            send_cmd(sh, HostMsg::SetMotors { left, right })
        }
        other => {
            debug!("api client {name}: unknown t={other:?}");
            Some(err(&format!("unknown t {other:?}")))
        }
    }
}

/// Set the red-light and/or too-close interlocks (too-close = ESP32 safety.too_close_enable,
/// also kept in the re-push list). Returns the new (red_light, too_close).
pub fn set_interlocks(sh: &Shared, red: Option<bool>, tc: Option<bool>) -> (bool, bool) {
    let (r, t) = {
        let mut s = sh.state();
        if let Some(b) = red {
            s.interlock_red = b;
        }
        if let Some(b) = tc {
            s.interlock_too_close = b;
        }
        (s.interlock_red, s.interlock_too_close)
    };
    if let Some(b) = tc {
        let value = if b { 1.0 } else { 0.0 };
        // Keep the push list in step so a re-push after a reboot keeps the switch.
        if let Some(e) = sh
            .esp_params
            .lock()
            .unwrap_or_else(|p| p.into_inner())
            .iter_mut()
            .find(|(k, _)| *k == Param::SafetyTooCloseEnable)
        {
            e.1 = value;
        }
        if sh.state().proto_ok {
            let _ = send_cmd(
                sh,
                HostMsg::SetParam {
                    key: Param::SafetyTooCloseEnable,
                    value,
                },
            );
        }
    }
    (r, t)
}

/// During an auto/assisted run only the client that started it may drive, use motors or send
/// legs (panel audit L3). STOP is always allowed.
/// Commands a non-owner may not send while an auto/assisted run is active (see run_guard).
/// Reads (no value given) stay open.
pub fn guarded(t: &str, v: &Value) -> bool {
    let has = |k: &str| v.get(k).is_some_and(|x| !x.is_null());
    match t {
        "leg" | "drive" | "motors" | "arm" | "servo" | "probe" | "grab" | "param"
        | "params_save" | "params_reload" | "config" | "zero_heading" | "gyro_calibrate"
        | "reset_encoders" => true,
        "interlocks" => has("red_light") || has("too_close"),
        "record" => has("on"),
        "run" => matches!(
            v.get("cmd").and_then(Value::as_str),
            Some("start" | "resume" | "next")
        ),
        _ => false,
    }
}

/// drive/motors line with every speed 0 (absent = 0).
fn zero_drive(t: &str, v: &Value) -> bool {
    let z = |k: &str| v.get(k).and_then(Value::as_f64).unwrap_or(0.0) == 0.0;
    match t {
        "drive" => z("v_mm_s") && z("w_dps"),
        "motors" => z("left") && z("right"),
        _ => false,
    }
}

/// A leg is running on the ESP32, or an auto/assisted run is active.
pub fn leg_or_run_active(sh: &Shared) -> bool {
    let s = sh.state();
    let st = s
        .run_state
        .get("state")
        .and_then(Value::as_str)
        .unwrap_or("idle");
    let mode = s
        .run_state
        .get("mode")
        .and_then(Value::as_str)
        .unwrap_or("manual");
    s.leg_in_flight.is_some() || (!matches!(st, "idle" | "done" | "failed") && mode != "manual")
}

fn run_guard(sh: &Shared, name: &str) -> Option<Value> {
    let s = sh.state();
    let owner = s.run_owner.as_deref()?;
    let st = s
        .run_state
        .get("state")
        .and_then(Value::as_str)
        .unwrap_or("idle");
    let mode = s
        .run_state
        .get("mode")
        .and_then(Value::as_str)
        .unwrap_or("manual");
    let active = !matches!(st, "idle" | "done" | "failed") && mode != "manual";
    (active && owner != name).then(|| {
        err(&format!(
            "a run is active (started by {owner}): only its owner may drive, arm, set params or resume; STOP always works"
        ))
    })
}

fn send_cmd(sh: &Shared, m: HostMsg) -> Option<Value> {
    match sh.cmds.try_send(m) {
        Ok(()) => None,
        Err(_) => Some(err("link busy or down")),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn round6_and_leg_parse() {
        assert_eq!(round6(245.000_01), 245.0);
        assert_eq!(round6(0.12), 0.12);
        assert_eq!(round6(-1.3), -1.3);
        assert_eq!(round6(211.8), 211.8);
        let p = |s: &str| parse_leg(&serde_json::from_str(s).unwrap());
        // Turn legs: stop missing or none both fine.
        assert!(matches!(
            p(r#"{"id":3,"kind":"turn","turn_deg":-90}"#).unwrap().kind,
            LegKind::Turn { deg_c: -9000 }
        ));
        assert!(p(r#"{"id":3,"kind":"turn","turn_deg":90,"stop":{"type":"none"}}"#).is_ok());
        let l = p(r#"{"id":9,"kind":"follow_wall","side":"left","setpoint_mm":200,"stop":{"type":"front_wall","mm":270},"speed_mm_s":200,"timeout_ms":8000,"max_dist_mm":970}"#).unwrap();
        assert_eq!(
            l.kind,
            LegKind::FollowWall {
                side: WallSide::Left,
                setpoint_mm: 200,
                stop: StopCond::FrontWall { mm: 270 }
            }
        );
        assert!(p(r#"{"id":1,"kind":"follow_wall","side":"up"}"#).is_err());
        let o = p(r#"{"id":4,"kind":"straight","stop":{"type":"object","mm":9},"speed_mm_s":60}"#)
            .unwrap();
        assert!(
            matches!(
                o.kind,
                LegKind::Straight {
                    stop: StopCond::Object { mm: 9 }
                }
            ),
            "{o:?}"
        );
        assert!(p(r#"{"id":1,"kind":"straight","stop":{"type":"distance"}}"#).is_err());
        assert!(p(r#"{"id":0,"kind":"straight"}"#).is_err());
        assert!(p(r#"{"kind":"straight"}"#).unwrap().id >= 0xF000);
        assert_eq!(
            p(r#"{"id":5,"kind":"reverse","mm":150,"speed_mm_s":100}"#)
                .unwrap()
                .kind,
            LegKind::Reverse { mm: 150 }
        );
        assert_eq!(
            p(r#"{"id":6,"kind":"scan_aim","half_width_deg":12,"max_range_mm":800}"#)
                .unwrap()
                .kind,
            LegKind::ScanAim {
                half_width_cdeg: 1200,
                max_range_mm: 800
            }
        );
        assert!(p(r#"{"id":7,"kind":"reverse"}"#).is_err());
        assert_eq!(
            p(r#"{"id":7,"kind":"straight","stop":{"type":"object_confirmed","mm":15}}"#)
                .unwrap()
                .kind,
            LegKind::Straight {
                stop: StopCond::ObjectConfirmed { mm: 15 }
            }
        );
        assert!(p(r#"{"id":7,"kind":"reverse","mm":0}"#).is_err());
        assert!(p(r#"{"id":8,"kind":"scan_aim","half_width_deg":90}"#).is_err());
    }

    #[test]
    fn servo_args() {
        let p = |s: &str| parse_servo(&serde_json::from_str(s).unwrap());
        assert_eq!(
            p(r#"{"ch":15,"us":2500}"#),
            Ok(HostMsg::SetServo { ch: 15, us: 2500 })
        );
        assert_eq!(
            p(r#"{"ch":0,"us":0}"#),
            Ok(HostMsg::SetServo { ch: 0, us: 0 })
        );
        assert!(p(r#"{"ch":16,"us":1500}"#).unwrap_err().contains("ch"));
        assert!(p(r#"{"ch":0,"us":399}"#).unwrap_err().contains("us"));
        assert!(p(r#"{"ch":0,"us":2701}"#).is_err());
        assert!(p(r#"{"ch":0,"us":2700}"#).is_ok());
        assert!(p(r#"{"ch":0}"#).is_err());
        assert!(p(r#"{"ch":-1,"us":1500}"#).is_err());
    }

    #[test]
    fn arm_args() {
        let p = |s: &str| parse_arm(&serde_json::from_str(s).unwrap());
        assert_eq!(
            p(r#"{"us":[1500,0,500,2500,1000,2000],"duration_ms":800}"#),
            Ok(HostMsg::ArmPose {
                us: [1500, 0, 500, 2500, 1000, 2000],
                duration_ms: 800
            })
        );
        assert_eq!(
            p(r#"{"us":[0,0,0,0,0,0]}"#),
            Ok(HostMsg::ArmPose {
                us: [0; 6],
                duration_ms: 0
            })
        );
        assert!(p(r#"{"us":[1500,1500,1500,1500,1500]}"#).is_err());
        assert!(p(r#"{"us":[1500,1500,1500,1500,1500,3000]}"#).is_err());
        assert!(p(r#"{"us":[0,0,0,0,0,0],"duration_ms":70000}"#).is_err());
    }

    #[test]
    fn config_args_and_feature_names() {
        let p = |s: &str| parse_config(&serde_json::from_str(s).unwrap());
        assert_eq!(
            p(r#"{"telemetry_hz":5}"#),
            Ok(HostMsg::SetConfig(DevConfig::TelemetryHz(5)))
        );
        assert!(p(r#"{"telemetry_hz":101}"#).is_err());
        assert!(p(r#"{}"#).is_err());
        assert_eq!(feature_name(6), "arm");
        assert_eq!(feature_name(9), "probe");
        assert_eq!(feature_name(40), "?");
    }
}
