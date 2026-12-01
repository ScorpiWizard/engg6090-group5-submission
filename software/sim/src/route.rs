//! config/route.toml (team's schema 1) and config/robot.toml (flattened keys) loaders.
//! Used by the built-in sequencer until g5-run (pi/rust/crates/g5-run) can be driven from the sim.
use g5_protocol::{Leg, LegKind, Param, StopCond, WallSide};
use serde::Deserialize;
use std::collections::BTreeMap;

#[derive(Deserialize, Debug, Clone)]
pub struct RouteFile {
    #[serde(default)]
    pub name: String,
    pub after_inbound: AfterInbound,
    pub inbound: Vec<RouteLeg>,
    #[serde(rename = "return")]
    pub ret: Vec<RouteLeg>,
}

#[derive(Deserialize, Debug, Clone)]
pub struct AfterInbound {
    pub turn_deg: f64,
    #[serde(default = "d6")]
    pub timeout_s: f64,
}
fn d6() -> f64 { 6.0 }

#[derive(Deserialize, Debug, Clone)]
pub struct StopDef {
    #[serde(rename = "type")]
    pub kind: String,
    #[serde(default)]
    pub mm: f64,
    #[serde(default)]
    pub side: Option<String>,
}

#[derive(Deserialize, Debug, Clone)]
pub struct RouteLeg {
    pub id: String,
    pub kind: String,
    #[serde(default)]
    pub side: Option<String>,
    #[serde(default)]
    pub setpoint_mm: f64,
    pub stop: Option<StopDef>,
    #[serde(default)]
    pub speed_mm_s: f64,
    #[serde(default)]
    pub timeout_s: f64,
    #[serde(default)]
    pub max_dist_mm: f64,
    #[serde(default)]
    pub turn_after_deg: f64,
    #[serde(default)]
    pub turn_deg: f64,
    #[serde(default)]
    pub traffic_light: bool,
    #[serde(default)]
    pub bottle: bool,
}

fn side(s: &Option<String>) -> WallSide {
    match s.as_deref() {
        Some("left") => WallSide::Left,
        Some("right") => WallSide::Right,
        Some("both") => WallSide::Both,
        _ => WallSide::Auto,
    }
}

pub fn stop_cond(s: &Option<StopDef>) -> StopCond {
    match s {
        None => StopCond::None,
        Some(d) => match d.kind.as_str() {
            "distance" => StopCond::Distance { mm: d.mm as u16 },
            "front_wall" => StopCond::FrontWall { mm: d.mm as u16 },
            "side_open" => StopCond::SideOpen { side: side(&d.side), min_mm: d.mm as u16 },
            "object" => StopCond::Object { mm: d.mm as u16 },
            _ => StopCond::None,
        },
    }
}

impl RouteLeg {
    /// The protocol leg for this route entry (forward part only; the turn after is separate).
    pub fn to_leg(&self, id: u16, speed_factor: f64) -> Leg {
        let stop = stop_cond(&self.stop);
        let kind = match self.kind.as_str() {
            "turn" => LegKind::Turn { deg_c: (self.turn_deg * 100.0).round() as i32 },
            "straight" => LegKind::Straight { stop },
            _ => LegKind::FollowWall { side: side(&self.side), setpoint_mm: self.setpoint_mm as u16, stop },
        };
        Leg {
            id,
            kind,
            speed_mm_s: (self.speed_mm_s * speed_factor).round() as u16,
            timeout_ms: (self.timeout_s * 1000.0) as u32,
            max_dist_mm: self.max_dist_mm.min(65535.0) as u16,
        }
    }
}

pub fn turn_leg(id: u16, deg: f64, timeout_s: f64) -> Leg {
    Leg { id, kind: LegKind::Turn { deg_c: (deg * 100.0).round() as i32 }, speed_mm_s: 0, timeout_ms: (timeout_s * 1000.0) as u32, max_dist_mm: 0 }
}

pub fn load_route(path: &std::path::Path) -> Result<RouteFile, String> {
    let s = std::fs::read_to_string(path).map_err(|e| format!("{}: {e}", path.display()))?;
    toml::from_str(&s).map_err(|e| format!("{}: {e}", path.display()))
}

/// robot.toml flattened to dotted keys with numeric/bool values (bools as 0/1).
pub fn load_robot_toml(path: &std::path::Path) -> Result<BTreeMap<String, f64>, String> {
    let s = std::fs::read_to_string(path).map_err(|e| format!("{}: {e}", path.display()))?;
    let v: toml::Value = toml::from_str(&s).map_err(|e| format!("{}: {e}", path.display()))?;
    let mut out = BTreeMap::new();
    fn walk(prefix: &str, v: &toml::Value, out: &mut BTreeMap<String, f64>) {
        match v {
            toml::Value::Table(t) => {
                for (k, v) in t {
                    let key = if prefix.is_empty() { k.clone() } else { format!("{prefix}.{k}") };
                    walk(&key, v, out);
                }
            }
            toml::Value::Float(f) => { out.insert(prefix.to_string(), *f); }
            toml::Value::Integer(i) => { out.insert(prefix.to_string(), *i as f64); }
            toml::Value::Boolean(b) => { out.insert(prefix.to_string(), if *b { 1.0 } else { 0.0 }); }
            _ => {}
        }
    }
    walk("", &v, &mut out);
    Ok(out)
}

/// The ESP32-side values of robot.toml as SetParam pairs (what robotd pushes at link start).
pub fn device_params(robot: &BTreeMap<String, f64>) -> Vec<(Param, f32)> {
    robot.iter().filter_map(|(k, v)| Param::from_name(k).map(|p| (p, *v as f32))).collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    fn root() -> std::path::PathBuf { std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("..") }
    #[test]
    fn route_toml_parses() {
        let r = load_route(&root().join("config/route.toml")).unwrap();
        assert_eq!(r.inbound.len(), 8);
        assert_eq!(r.ret.len(), 8);
        assert!(r.inbound.iter().any(|l| l.traffic_light));
        assert!(r.inbound.last().unwrap().bottle);
    }
    #[test]
    fn robot_toml_gives_device_params() {
        let m = load_robot_toml(&root().join("config/robot.toml")).unwrap();
        let p = device_params(&m);
        assert!(p.iter().any(|(k, _)| *k == Param::DriveTrackWidthMm), "{p:?}");
    }
}
