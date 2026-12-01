//! route.toml: parse, validate, expand into leg commands.
//!
//! Schema (schema = 1): `name`, `[after_inbound] turn_deg, timeout_s`, `[[inbound]]` and
//! `[[return]]` legs with `id, kind (follow_wall|straight|turn), side, setpoint_mm,
//! stop = {type, mm, side}, turn_deg, speed_mm_s, timeout_s, max_dist_mm, turn_after_deg,
//! traffic_light, bottle, note`. Unknown keys are ignored. Angles: + = left (CCW).
//!
//! Rules checked: unique ids (also against the generated `<id>.turn` names), at most one
//! `traffic_light` leg and only inbound, at most one `bottle` leg, inbound only, and it must
//! be the last inbound leg (no bottle leg = the last inbound leg ends near the bottle),
//! `side` only on follow_wall, `turn_deg` only (and required) on turn, no `stop` on turn,
//! sane ranges. All problems are reported at once.

use serde::Deserialize;

use crate::Error;
use crate::config::{RunCfg, s_to_ms, to_u16};
use crate::leg::{LegCmd, LegKind, Stop, WallSide};

/// Defaults for keys a leg leaves out.
pub const DEFAULT_SPEED_MM_S: u16 = 200;
pub const DEFAULT_TIMEOUT_S: f64 = 10.0;
pub const DEFAULT_MAX_DIST_MM: u16 = 3000;
/// max_dist_mm of generated turn legs (`turn_after_deg`, approach turn, after_inbound).
pub const TURN_MAX_DIST_MM: u16 = 1000;

/// One leg as written in route.toml, validated.
#[derive(Debug, Clone, PartialEq)]
pub struct LegSpec {
    pub id: String,
    pub kind: LegKind,
    /// None = not given (turn legs then use `[run] turn_speed_dps`, others the default).
    pub speed_mm_s: Option<u16>,
    pub timeout_s: f64,
    pub max_dist_mm: u16,
    pub turn_after_deg: Option<f32>,
    pub traffic_light: bool,
    pub bottle: bool,
}

#[derive(Debug, Clone, PartialEq)]
pub struct AfterInbound {
    pub turn_deg: f32,
    pub timeout_s: f64,
}

#[derive(Debug, Clone, PartialEq)]
pub struct Route {
    pub name: String,
    pub after_inbound: AfterInbound,
    pub inbound: Vec<LegSpec>,
    pub ret: Vec<LegSpec>,
}

/// A leg of the plan (wire id still 0; the runner assigns ids when it sends).
#[derive(Debug, Clone, PartialEq)]
pub struct PlannedLeg {
    pub cmd: LegCmd,
    /// The red-light leg (inbound only).
    pub traffic_light: bool,
}

/// The expanded route: flat leg lists per phase (`turn_after_deg` already split out).
#[derive(Debug, Clone, PartialEq)]
pub struct Plan {
    pub inbound: Vec<PlannedLeg>,
    pub after_inbound: PlannedLeg,
    pub ret: Vec<PlannedLeg>,
}

#[derive(Deserialize)]
struct RawRoute {
    schema: Option<i64>,
    name: Option<String>,
    #[serde(default)]
    after_inbound: RawAfter,
    #[serde(default)]
    inbound: Vec<RawLeg>,
    #[serde(default, rename = "return")]
    ret: Vec<RawLeg>,
}

#[derive(Deserialize, Default)]
struct RawAfter {
    turn_deg: Option<f64>,
    timeout_s: Option<f64>,
}

#[derive(Deserialize)]
struct RawLeg {
    id: Option<String>,
    kind: Option<String>,
    side: Option<String>,
    setpoint_mm: Option<f64>,
    stop: Option<RawStop>,
    turn_deg: Option<f64>,
    speed_mm_s: Option<f64>,
    timeout_s: Option<f64>,
    max_dist_mm: Option<f64>,
    turn_after_deg: Option<f64>,
    #[serde(default)]
    traffic_light: bool,
    #[serde(default)]
    bottle: bool,
}

#[derive(Deserialize)]
struct RawStop {
    #[serde(rename = "type")]
    ty: Option<String>,
    mm: Option<f64>,
    side: Option<String>,
}

fn in_range(v: f64, lo: f64, hi: f64) -> bool {
    v.is_finite() && v >= lo && v <= hi
}

fn parse_side(s: &str) -> Option<WallSide> {
    match s {
        "left" => Some(WallSide::Left),
        "right" => Some(WallSide::Right),
        "both" => Some(WallSide::Both),
        "auto" => Some(WallSide::Auto),
        _ => None,
    }
}

fn turn_ok(d: f64) -> bool {
    in_range(d, -360.0, 360.0) && d != 0.0
}

fn convert_leg(raw: &RawLeg, ctx: &str, errs: &mut Vec<String>) -> Option<LegSpec> {
    let n0 = errs.len();
    let mut err = |m: String| errs.push(format!("{ctx}: {m}"));
    let id = match raw.id.as_deref() {
        Some(s) if !s.trim().is_empty() => s.to_string(),
        _ => {
            err("missing id".into());
            String::new()
        }
    };
    let kind_s = raw.kind.as_deref().unwrap_or("");
    let is_fw = kind_s == "follow_wall";
    let is_turn = kind_s == "turn";
    if !matches!(kind_s, "follow_wall" | "straight" | "turn") {
        err(format!(
            "kind must be follow_wall, straight or turn, got \"{kind_s}\""
        ));
    }
    // stop
    let stop = match &raw.stop {
        None => Stop::None,
        Some(st) => {
            let ty = st.ty.as_deref().unwrap_or("");
            let mm = st.mm;
            match ty {
                "distance" | "front_wall" => match mm {
                    Some(v) if in_range(v, 1.0, 65535.0) => {
                        if ty == "distance" {
                            Stop::Distance { mm: to_u16(v) }
                        } else {
                            Stop::FrontWall { mm: to_u16(v) }
                        }
                    }
                    Some(v) => {
                        err(format!("stop.mm {v} out of range 1..=65535"));
                        Stop::None
                    }
                    None => {
                        err(format!("stop type {ty} needs mm"));
                        Stop::None
                    }
                },
                "side_open" => {
                    let side = match st.side.as_deref() {
                        Some("left") => WallSide::Left,
                        Some("right") => WallSide::Right,
                        other => {
                            err(format!(
                                "stop side_open needs side = left or right, got {other:?}"
                            ));
                            WallSide::Left
                        }
                    };
                    let min = mm.unwrap_or(0.0);
                    if !in_range(min, 0.0, 65535.0) {
                        err(format!("stop.mm {min} out of range 0..=65535"));
                    }
                    Stop::SideOpen {
                        side,
                        min_mm: to_u16(min),
                    }
                }
                "none" => Stop::None,
                "" => {
                    err("stop needs a type (distance, front_wall, side_open or none)".into());
                    Stop::None
                }
                other => {
                    err(format!(
                        "stop type must be distance, front_wall, side_open or none, got \"{other}\""
                    ));
                    Stop::None
                }
            }
        }
    };
    if is_turn && stop != Stop::None {
        err("a turn leg has no stop".into());
    }
    // side / setpoint
    let side = match raw.side.as_deref() {
        Some(s) if !is_fw => {
            err(format!("side = \"{s}\" is only for follow_wall legs"));
            WallSide::Auto
        }
        Some(s) => parse_side(s).unwrap_or_else(|| {
            err(format!(
                "side must be left, right, both or auto, got \"{s}\""
            ));
            WallSide::Auto
        }),
        None => WallSide::Auto,
    };
    let setpoint = raw.setpoint_mm.unwrap_or(0.0);
    if !in_range(setpoint, 0.0, 1000.0) {
        err(format!("setpoint_mm {setpoint} out of range 0..=1000"));
    }
    if raw.setpoint_mm.is_some() && !is_fw {
        err("setpoint_mm is only for follow_wall legs".into());
    }
    // turn_deg
    let mut turn = 0.0f64;
    match (raw.turn_deg, is_turn) {
        (Some(d), true) => {
            if turn_ok(d) {
                turn = d;
            } else {
                err(format!(
                    "turn_deg {d} must be non-zero and within -360..=360"
                ));
            }
        }
        (None, true) => err("turn leg needs turn_deg".into()),
        (Some(_), false) => err("turn_deg is only for turn legs (use turn_after_deg)".into()),
        (None, false) => {}
    }
    // speed / timeout / max_dist
    if let Some(v) = raw.speed_mm_s {
        if !in_range(v, 1.0, 1000.0) {
            err(format!("speed_mm_s {v} out of range 1..=1000"));
        }
    }
    let timeout = raw.timeout_s.unwrap_or(DEFAULT_TIMEOUT_S);
    if !in_range(timeout, 0.1, 600.0) {
        err(format!("timeout_s {timeout} out of range 0.1..=600"));
    }
    let max_dist = raw.max_dist_mm.unwrap_or(DEFAULT_MAX_DIST_MM as f64);
    if !in_range(max_dist, 1.0, 65535.0) {
        err(format!("max_dist_mm {max_dist} out of range 1..=65535"));
    }
    if let Some(d) = raw.turn_after_deg {
        if !turn_ok(d) {
            err(format!(
                "turn_after_deg {d} must be non-zero and within -360..=360"
            ));
        }
    }
    if errs.len() > n0 {
        return None;
    }
    let kind = match kind_s {
        "follow_wall" => LegKind::FollowWall {
            side,
            setpoint_mm: to_u16(setpoint),
            stop,
        },
        "straight" => LegKind::Straight { stop },
        _ => LegKind::Turn { deg: turn as f32 },
    };
    Some(LegSpec {
        id,
        kind,
        speed_mm_s: raw.speed_mm_s.map(to_u16),
        timeout_s: timeout,
        max_dist_mm: to_u16(max_dist),
        turn_after_deg: raw.turn_after_deg.map(|d| d as f32),
        traffic_light: raw.traffic_light,
        bottle: raw.bottle,
    })
}

impl Route {
    /// Parse and validate route.toml text.
    pub fn from_toml_str(text: &str) -> Result<Route, Error> {
        let raw: RawRoute =
            toml::from_str(text).map_err(|e| Error::new(format!("route.toml: {e}")))?;
        let mut errs = Vec::new();
        if let Some(s) = raw.schema {
            if s != 1 {
                errs.push(format!("schema = {s} is not supported (expected 1)"));
            }
        }
        let turn180 = raw.after_inbound.turn_deg.unwrap_or(180.0);
        if !turn_ok(turn180) {
            errs.push(format!(
                "after_inbound.turn_deg {turn180} must be non-zero and within -360..=360"
            ));
        }
        let t180 = raw.after_inbound.timeout_s.unwrap_or(6.0);
        if !in_range(t180, 0.1, 600.0) {
            errs.push(format!(
                "after_inbound.timeout_s {t180} out of range 0.1..=600"
            ));
        }
        let conv = |legs: &[RawLeg], phase: &str, errs: &mut Vec<String>| {
            legs.iter()
                .enumerate()
                .filter_map(|(i, l)| {
                    let ctx = format!("{phase}[{i}] ({})", l.id.as_deref().unwrap_or("?"));
                    convert_leg(l, &ctx, errs)
                })
                .collect::<Vec<_>>()
        };
        let inbound = conv(&raw.inbound, "inbound", &mut errs);
        let ret = conv(&raw.ret, "return", &mut errs);
        if raw.inbound.is_empty() {
            errs.push("route has no [[inbound]] legs".into());
        }
        // unique names, including the generated "<id>.turn" and fixed names
        let mut names: Vec<String> = vec![
            "after_inbound".into(),
            "approach".into(),
            "approach.turn".into(),
            "approach.scan".into(),
            "approach.reverse".into(),
            "grab".into(),
        ];
        for l in inbound.iter().chain(ret.iter()) {
            let mut mine = vec![l.id.clone()];
            if l.turn_after_deg.is_some() {
                mine.push(format!("{}.turn", l.id));
            }
            for n in mine {
                if names.contains(&n) {
                    errs.push(format!("leg name \"{n}\" is used twice (or is reserved)"));
                } else {
                    names.push(n);
                }
            }
        }
        let lights: Vec<&str> = inbound
            .iter()
            .filter(|l| l.traffic_light)
            .map(|l| l.id.as_str())
            .collect();
        if lights.len() > 1 {
            errs.push(format!(
                "only one inbound leg may have traffic_light = true, found {lights:?}"
            ));
        }
        for l in ret.iter().filter(|l| l.traffic_light) {
            errs.push(format!(
                "return leg {}: traffic_light is inbound only (the lamp is ignored on the way back)",
                l.id
            ));
        }
        for l in ret.iter().filter(|l| l.bottle) {
            errs.push(format!("return leg {}: bottle is inbound only", l.id));
        }
        let bottles: Vec<usize> = inbound
            .iter()
            .enumerate()
            .filter(|(_, l)| l.bottle)
            .map(|(i, _)| i)
            .collect();
        if bottles.len() > 1 {
            errs.push("at most one inbound leg may have bottle = true".into());
        } else if let Some(&i) = bottles.first() {
            if i + 1 != inbound.len() {
                errs.push(format!(
                    "bottle leg {} must be the last inbound leg",
                    inbound[i].id
                ));
            }
        }
        if !errs.is_empty() {
            return Err(Error::new(errs.join("; ")));
        }
        Ok(Route {
            name: raw.name.unwrap_or_else(|| "default".into()),
            after_inbound: AfterInbound {
                turn_deg: turn180 as f32,
                timeout_s: t180,
            },
            inbound,
            ret,
        })
    }

    /// Flatten into leg commands per phase. `turn_after_deg` becomes an extra turn leg
    /// `<id>.turn` (timeout `[run] turn_timeout_s`, rate `[run] turn_speed_dps`).
    pub fn expand(&self, run: &RunCfg) -> Plan {
        let turn_speed = to_u16(run.turn_speed_dps);
        let turn_leg = |name: String, deg: f32, timeout_s: f64| PlannedLeg {
            cmd: LegCmd {
                id: 0,
                name,
                kind: LegKind::Turn { deg },
                speed_mm_s: turn_speed,
                timeout_ms: s_to_ms(timeout_s),
                max_dist_mm: TURN_MAX_DIST_MM,
            },
            traffic_light: false,
        };
        let flat = |legs: &[LegSpec]| {
            let mut out = Vec::new();
            for l in legs {
                let speed = match (l.speed_mm_s, &l.kind) {
                    (Some(s), _) => s,
                    (None, LegKind::Turn { .. }) => turn_speed,
                    (None, _) => DEFAULT_SPEED_MM_S,
                };
                out.push(PlannedLeg {
                    cmd: LegCmd {
                        id: 0,
                        name: l.id.clone(),
                        kind: l.kind,
                        speed_mm_s: speed,
                        timeout_ms: s_to_ms(l.timeout_s),
                        max_dist_mm: l.max_dist_mm,
                    },
                    traffic_light: l.traffic_light,
                });
                if let Some(d) = l.turn_after_deg {
                    out.push(turn_leg(format!("{}.turn", l.id), d, run.turn_timeout_s));
                }
            }
            out
        };
        Plan {
            inbound: flat(&self.inbound),
            after_inbound: turn_leg(
                "after_inbound".into(),
                self.after_inbound.turn_deg,
                self.after_inbound.timeout_s,
            ),
            ret: flat(&self.ret),
        }
    }
}
