//! Fake vision client for Mode B: talks to robotd's local API socket like g5-vision does
//! (the team interface spec "pi-software": newline JSON, hello, light / bottle lines, hb at 2 Hz).
//! Detections come from the shared [World] (the device loop owns the physics).
use crate::world::{LightState, World};
use serde_json::{json, Value};
use std::io::{BufRead, BufReader, ErrorKind, Write};
use std::os::unix::net::UnixStream;
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

/// Assumed bottle height for the box height (mm). Estimate: plain water bottle.
const BOTTLE_H_MM: f64 = 200.0;
/// Vertical FOV (config/robot.toml [camera] vfov_deg, est).
const VFOV_DEG: f64 = 41.0;

#[derive(Clone, Debug)]
pub struct VisionCfg {
    pub sock: PathBuf,
    /// Publish only while robotd's vision flag is on (the real g5-vision rule). Off: mode != idle is enough.
    pub strict: bool,
    /// Sim speed factor: the camera runs at 5 fps of sim time.
    pub speed: f64,
}

/// Light detector shared by the device loop and the vision client: the first time the light is
/// seen, its red timer starts (the sim does not know route leg names in Mode B).
pub fn light_seen(w: &mut World) -> Option<LightState> {
    let s = w.detect_light()?;
    if w.light_triggered_at().is_none() {
        w.trigger_light();
        return Some(w.light_state());
    }
    Some(s)
}

/// Bottle line fields from the world: (found, cx, cy, w, h, bearing_deg, dist_mm).
pub fn bottle_box(w: &mut World) -> Option<(f64, f64, f64, f64, f64, f64)> {
    let b = w.detect_bottle()?;
    let hfov = w.truth.cam_hfov_deg.to_radians();
    let cam = w.cam_pose().0;
    let dist = w.bottle_pos.sub(cam).len().max(50.0);
    let th = (hfov / 2.0).tan();
    let tv = (VFOV_DEG.to_radians() / 2.0).tan();
    let cx = (0.5 - b.to_radians().tan() / (2.0 * th)).clamp(0.0, 1.0);
    let bw = (2.0 * w.maze.bottle_r() / (2.0 * dist * th)).min(1.0);
    let bh = (BOTTLE_H_MM / (2.0 * dist * tv)).min(1.0);
    // dist_mm as vision reports it: the true range x truth.cam_range_scale (the box size is true)
    Some((cx, 0.6, bw, bh, b, dist * w.truth.cam_range_scale))
}

pub fn spawn(cfg: VisionCfg, world: Arc<Mutex<World>>, stop: Arc<AtomicBool>) -> std::thread::JoinHandle<()> {
    std::thread::spawn(move || run(&cfg, &world, &stop))
}

/// Connect, serve, reconnect with backoff until `stop`.
pub fn run(cfg: &VisionCfg, world: &Mutex<World>, stop: &AtomicBool) {
    let t0 = Instant::now();
    let mut seq: u32 = 0;
    let mut backoff = Duration::from_millis(200);
    let mut last_err = String::new();
    while !stop.load(Ordering::SeqCst) {
        match UnixStream::connect(&cfg.sock) {
            Ok(s) => {
                println!("g5-sim vision: connected to {}", cfg.sock.display());
                last_err.clear();
                backoff = Duration::from_millis(200);
                let why = session(cfg, s, world, stop, t0, &mut seq);
                println!("g5-sim vision: disconnected ({why})");
            }
            Err(e) => {
                let m = e.to_string();
                if m != last_err {
                    println!("g5-sim vision: {}: {m} (retrying)", cfg.sock.display());
                    last_err = m;
                }
            }
        }
        let until = Instant::now() + backoff;
        while Instant::now() < until && !stop.load(Ordering::SeqCst) {
            std::thread::sleep(Duration::from_millis(50));
        }
        backoff = (backoff * 2).min(Duration::from_secs(3));
    }
}

fn session(cfg: &VisionCfg, s: UnixStream, world: &Mutex<World>, stop: &AtomicBool, t0: Instant, seq: &mut u32) -> String {
    if let Err(e) = s.set_read_timeout(Some(Duration::from_millis(20))) {
        return e.to_string();
    }
    let mut wr = match s.try_clone() {
        Ok(w) => w,
        Err(e) => return e.to_string(),
    };
    let mut rd = BufReader::new(s);
    let mut send = |v: Value| -> std::io::Result<()> {
        let mut line = v.to_string();
        line.push('\n');
        wr.write_all(line.as_bytes())
    };
    if let Err(e) = send(json!({"t": "hello", "v": 1, "name": "vision"})) {
        return e.to_string();
    }
    let mut mode = String::from("idle");
    let mut on = false;
    let mut next_hb = Instant::now();
    let mut next_frame = Instant::now();
    let frame_dt = Duration::from_secs_f64(0.2 / cfg.speed);
    let mut line = String::new();
    while !stop.load(Ordering::SeqCst) {
        match rd.read_line(&mut line) {
            Ok(0) => return "closed by robotd".into(),
            Ok(_) => {
                if line.ends_with('\n') {
                    if let Ok(v) = serde_json::from_str::<Value>(line.trim()) {
                        match v.get("t").and_then(Value::as_str) {
                            Some("mode") => {
                                if let Some(m) = v.get("mode").and_then(Value::as_str) {
                                    if m != mode {
                                        println!("g5-sim vision: mode {m}");
                                    }
                                    mode = m.to_string();
                                }
                            }
                            Some("vision") => {
                                if let Some(b) = v.get("on").and_then(Value::as_bool) {
                                    on = b;
                                }
                            }
                            _ => {}
                        }
                    }
                    line.clear();
                }
            }
            Err(e) if matches!(e.kind(), ErrorKind::WouldBlock | ErrorKind::TimedOut) => {}
            Err(e) => return e.to_string(),
        }
        let now = Instant::now();
        let ts = (now - t0).as_secs_f64();
        if now >= next_hb {
            next_hb = now + Duration::from_millis(500);
            *seq = seq.wrapping_add(1);
            if let Err(e) = send(json!({"t": "hb", "seq": *seq, "ts": ts})) {
                return e.to_string();
            }
        }
        let active = mode != "idle" && (on || !cfg.strict);
        if active && now >= next_frame {
            next_frame = now + frame_dt;
            *seq = seq.wrapping_add(1);
            let msg = match mode.as_str() {
                "find_light" => {
                    let st = light_seen(&mut world.lock().unwrap());
                    let (state, conf) = match st {
                        Some(LightState::Red) => ("red", 0.9),
                        Some(LightState::Green) => ("green", 0.9),
                        None => ("none", 0.0),
                    };
                    Some(json!({"t": "light", "seq": *seq, "ts": ts, "state": state, "conf": conf}))
                }
                "find_bottle" => Some(match bottle_box(&mut world.lock().unwrap()) {
                    Some((cx, cy, w, h, b, d)) => json!({"t": "bottle", "seq": *seq, "ts": ts, "found": true,
                        "cx": r3(cx), "cy": cy, "w": r3(w), "h": r3(h), "conf": 0.88, "bearing_deg": r3(b), "dist_mm": d.round(), "source": "ai",
                        "clipped": clipped(cx, w)}),
                    None => json!({"t": "bottle", "seq": *seq, "ts": ts, "found": false, "cx": 0.0, "cy": 0.0, "w": 0.0, "h": 0.0, "conf": 0.0, "source": "ai"}),
                }),
                _ => None,
            };
            if let Some(m) = msg {
                if let Err(e) = send(m) {
                    return e.to_string();
                }
            }
        }
    }
    "stopped".into()
}

/// Like g5vision geometry: "left" | "right" | "both" when the box edge is within 0.01 of the frame
/// border (EDGE_MARGIN), else null.
fn clipped(cx: f64, w: f64) -> Value {
    let (l, r) = (cx - w / 2.0 <= 0.01, cx + w / 2.0 >= 0.99);
    match (l, r) {
        (true, true) => json!("both"),
        (true, false) => json!("left"),
        (false, true) => json!("right"),
        (false, false) => Value::Null,
    }
}

fn r3(x: f64) -> f64 {
    (x * 1000.0).round() / 1000.0
}
