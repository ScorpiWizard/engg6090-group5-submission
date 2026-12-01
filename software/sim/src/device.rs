//! Mode B: fake ESP32 on TCP (g5-protocol v1 frames) with the brain + world inside,
//! plus a fake vision client on robotd's socket ([crate::vision]). Owner: team (check sim-modeb).
//!
//! Rules followed (the team interface spec "esp32 (proposed)" + "v1"):
//! - on accept the device "boots" (new brain, params default, t_ms = 0) and sends Hello unprompted;
//! - every HostFrame except Heartbeat / RequestSensors gets an Ack; RequestSensors -> one Telemetry;
//! - motion (Leg, Drive, SetMotors) is refused until a host Hello with the same PROTO_VERSION;
//! - Telemetry at 20 Hz (SetConfig TelemetryHz) after a matching Hello;
//! - watchdog: 500 ms (wall clock) without a valid frame -> Drive / raw motors stop, one Fault
//!   WatchdogTimeout, WATCHDOG_TRIPPED until the next valid frame; an active Leg runs on;
//! - Fake arm (--arm on|dead|off, default on): on = FEATURES has ARM, SetServo/ArmPose Ack Ok,
//!   SERVOS_ON set; when ArmPose closes the gripper (pulse >= world::GRIP_CLOSED_US) the grab is judged
//!   from the true pose: bottle centre within bottle.grasp tolerance of the claw point -> the bottle is
//!   lifted (carried). dead = ARM feature + Fault ServoDriverInit after Hello (PCA9685 missing), ArmPose
//!   Refused. off = no ARM feature, ArmPose Unsupported (firmware built without the arm).
//! - I2cScan / Probe: Ack Unsupported.
//!
//! Clocks: physics, brain and t_ms run on sim time (wall time x --speed); the link watchdog,
//! raw SetMotors expiry and the telemetry period run on wall time (robotd lives in wall time).
use crate::brain::{Brain, Sample};
use crate::runner::{Event, LegLog, Report};
use crate::world::World;
use crate::{make_brain, maze, perturb, repo_root};
use g5_protocol::{
    decode_frame, encode_frame, features, status, AckResult, Config, DevFrame, DevMsg, FaultCode, FrameReader, HostFrame, HostMsg,
    LogLevel, Param, Telemetry, Version, MAX_FRAME, PROTO_VERSION, WATCHDOG_MS,
};
use std::collections::BTreeMap;
use std::io::{Read, Write};
use std::net::{TcpListener, TcpStream};
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{mpsc, Arc, Mutex};
use std::time::{Duration, Instant};

pub const FW_VERSION: Version = Version { major: 0, minor: 1, patch: 0 };
pub const FEATURES: u32 = features::LINK | features::DRIVE | features::ENCODERS | features::TOF | features::IMU | features::MOTION;
/// Raw SetMotors expire after this (wall ms), like robotd's deadman.
const RAW_TTL_MS: u64 = 500;
const DT_CTRL: f64 = 0.01;

pub const USAGE: &str = "g5-sim device [--tcp 127.0.0.1:7878] [--seed N] [--perturb FILE] [--red S] [--brain motion|fallback]
  [--vision-sock PATH|none] [--vision-strict] [--speed X] [--out DIR] [--max-s S] [--maze FILE]
  [--robot FILE] [--arm on|dead|off] [--reset-at S] [--measured]
  --measured     true wiring/wheels/gyro = robot.toml's measured values (use with a real robotd + that robot.toml)
  --reset-at     ESP32 brownout reset this many sim seconds after the first host connects (link stays up)
  --arm          fake arm: on (default, PCA9685 present), dead (Fault ServoDriverInit), off (no ARM feature)
  --vision-sock  robotd API socket for the fake vision client (default $G5_API_SOCK, else /run/robotd/api.sock)
  --vision-strict  publish detections only while robotd's vision flag is on (real g5-vision rule)
  --speed        sim time per wall second (default 1.0 = real time)
  --max-s        exit after this many wall seconds (default: run until killed)";

#[derive(Clone, Debug)]
pub struct DeviceCfg {
    pub tcp: String,
    pub seed: u64,
    pub perturb: Option<PathBuf>,
    pub red_s: Option<f64>,
    pub brain: String,
    pub vision_sock: Option<PathBuf>,
    pub vision_strict: bool,
    pub speed: f64,
    pub out: PathBuf,
    pub maze: PathBuf,
    pub max_s: Option<f64>,
    /// robot.toml: camera pose and grab tolerances (default config/robot.toml)
    pub robot: PathBuf,
    /// fake arm: "on" | "dead" | "off"
    pub arm: String,
    /// ESP32 reset (brownout) at this sim time after the first host connect; TCP link stays up
    pub reset_at_s: Option<f64>,
    /// truth takes robot.toml's measured signs/wheels/gyro (Truth::apply_measured), for a real robotd host
    pub measured: bool,
}

impl DeviceCfg {
    pub fn parse(args: &[String]) -> Result<DeviceCfg, String> {
        let get = |k: &str| args.iter().position(|a| a == k).and_then(|i| args.get(i + 1).cloned());
        let num = |k: &str| -> Result<Option<f64>, String> {
            match get(k) {
                Some(s) => s.parse::<f64>().map(Some).map_err(|_| format!("{k} {s:?}: not a number\n{USAGE}")),
                None => Ok(None),
            }
        };
        if args.iter().any(|a| a == "--help" || a == "-h") {
            return Err(USAGE.into());
        }
        let vision_sock = match get("--vision-sock") {
            Some(s) if s == "none" => None,
            Some(s) => Some(PathBuf::from(s)),
            None => Some(std::env::var_os("G5_API_SOCK").map(PathBuf::from).unwrap_or_else(|| "/run/robotd/api.sock".into())),
        };
        let speed = num("--speed")?.unwrap_or(1.0);
        if !(speed > 0.0 && speed <= 50.0) {
            return Err(format!("--speed {speed}: want 0 < X <= 50"));
        }
        Ok(DeviceCfg {
            tcp: get("--tcp").unwrap_or_else(|| "127.0.0.1:7878".into()),
            seed: num("--seed")?.map(|x| x as u64).unwrap_or(1),
            perturb: get("--perturb").map(PathBuf::from),
            red_s: num("--red")?,
            brain: get("--brain").unwrap_or_else(|| "motion".into()),
            vision_sock,
            vision_strict: args.iter().any(|a| a == "--vision-strict"),
            speed,
            out: get("--out").map(PathBuf::from).unwrap_or_else(|| repo_root().join("sim/out")),
            maze: get("--maze").map(PathBuf::from).unwrap_or_else(|| repo_root().join("config/maze.toml")),
            max_s: num("--max-s")?,
            reset_at_s: num("--reset-at")?,
            measured: args.iter().any(|a| a == "--measured"),
            robot: get("--robot").map(PathBuf::from).unwrap_or_else(|| repo_root().join("config/robot.toml")),
            arm: match get("--arm").as_deref() {
                None => "on".into(),
                Some(a @ ("on" | "dead" | "off")) => a.into(),
                Some(a) => return Err(format!("--arm {a:?}: want on | dead | off\n{USAGE}")),
            },
        })
    }
}

/// `g5-sim device --tcp HOST:PORT ...` (args = full argv after the binary name).
pub fn cmd_device(args: &[String]) -> Result<(), String> {
    let cfg = DeviceCfg::parse(args)?;
    run(&cfg, Arc::new(AtomicBool::new(false)))
}

/// Build the world like `run_once` does (perturbation draw, red time, start jitter).
pub fn make_world(cfg: &DeviceCfg) -> Result<(World, BTreeMap<String, f64>), String> {
    let mz = maze::Maze::load(&cfg.maze)?;
    let pf = match &cfg.perturb {
        Some(p) => Some(perturb::load(p)?),
        None => None,
    };
    let (mut truth, jit, mut log) = match &pf {
        Some(p) => perturb::draw(p, cfg.seed),
        None => (crate::world::Truth::default(), (0.0, 0.0, 0.0), BTreeMap::new()),
    };
    if let Some(r) = cfg.red_s {
        truth.light_red_s = r;
        log.insert("light_red_s".into(), r);
    }
    let robot = crate::route::load_robot_toml(&cfg.robot)?;
    truth.apply_robot(&robot);
    // --measured: the device's wiring is the measured robot's (signs after the L/R pin swap, wheels, gyro),
    // for real robotd + config/robot.toml (sim-stack, route fixtures): without it robotd saw WrongDirection
    // and every Mode B run stalled at in1. Off by default: device_tcp tests push the protocol defaults.
    if cfg.measured {
        truth.apply_measured(&robot);
    }
    let mut w = World::new(mz, truth, cfg.seed);
    w.pose.x += jit.0;
    w.pose.y += jit.1;
    w.pose.th += jit.2.to_radians();
    Ok((w, log))
}

/// Run the device until `stop` is set or --max-s passes.
pub fn run(cfg: &DeviceCfg, stop: Arc<AtomicBool>) -> Result<(), String> {
    let (w, plog) = make_world(cfg)?;
    make_brain(&cfg.brain)?; // fail early on a bad name
    std::fs::create_dir_all(&cfg.out).map_err(|e| format!("{}: {e}", cfg.out.display()))?;
    let listener = TcpListener::bind(&cfg.tcp).map_err(|e| format!("bind {}: {e}", cfg.tcp))?;
    listener.set_nonblocking(true).map_err(|e| e.to_string())?;
    let addr = listener.local_addr().map_err(|e| e.to_string())?;
    println!("g5-sim device: fake ESP32 (proto {PROTO_VERSION}, brain {}) listening on tcp:{addr}, speed x{}, seed {}", cfg.brain, cfg.speed, cfg.seed);
    let world = Arc::new(Mutex::new(w));
    let vis = cfg.vision_sock.clone().map(|sock| {
        println!("g5-sim device: vision client -> {}", sock.display());
        crate::vision::spawn(crate::vision::VisionCfg { sock, strict: cfg.vision_strict, speed: cfg.speed }, world.clone(), stop.clone())
    });
    let mut dev = Dev::new(cfg, plog);
    let r = dev.main_loop(&listener, &world, &stop);
    stop.store(true, Ordering::SeqCst);
    dev.write_svg(&world.lock().unwrap());
    if let Some(h) = vis {
        let _ = h.join();
    }
    r
}

/// One connected host (robotd).
struct Link {
    stream: TcpStream,
    rx: mpsc::Receiver<Option<Vec<u8>>>,
    reader: FrameReader,
    peer: String,
    /// sim time (s) of the accept = device "boot"
    boot_t: f64,
    hello_ok: bool,
    last_valid: Instant,
    wd_tripped: bool,
    telem_hz: u8,
    next_telem: Instant,
    bad_frames: u16,
}

struct Dev {
    cfg: DeviceCfg,
    perturb_log: BTreeMap<String, f64>,
    brain: Box<dyn Brain>,
    params_default: bool,
    raw: Option<([i16; 2], Instant)>,
    enc_off: [i32; 2],
    last_raw_enc: [i32; 2],
    last_tof: [Option<u16>; 3],
    duty: [i16; 2],
    out: Vec<DevMsg>,
    // report
    traj: Vec<[f64; 5]>,
    legs: Vec<LegLog>,
    events: Vec<Event>,
    last_traj_t: f64,
    // fake arm
    servos_on: bool,
    grip_closed: bool,
    grab: Option<(f64, f64, bool)>,
}

impl Dev {
    fn new(cfg: &DeviceCfg, perturb_log: BTreeMap<String, f64>) -> Dev {
        Dev {
            cfg: cfg.clone(),
            perturb_log,
            brain: make_brain(&cfg.brain).expect("brain checked"),
            params_default: true,
            raw: None,
            enc_off: [0; 2],
            last_raw_enc: [0; 2],
            last_tof: [None; 3],
            duty: [0; 2],
            out: Vec::new(),
            traj: Vec::new(),
            legs: Vec::new(),
            events: Vec::new(),
            last_traj_t: -1.0,
            servos_on: false,
            grip_closed: false,
            grab: None,
        }
    }

    fn main_loop(&mut self, listener: &TcpListener, world: &Arc<Mutex<World>>, stop: &AtomicBool) -> Result<(), String> {
        let wall0 = Instant::now();
        let mut ticks: u64 = 0;
        let mut link: Option<Link> = None;
        let mut next_status = Instant::now() + Duration::from_secs(5);
        let mut next_light_t = 0.0;
        let mut reset_t: Option<f64> = None;
        while !stop.load(Ordering::SeqCst) {
            if self.cfg.max_s.is_some_and(|m| wall0.elapsed().as_secs_f64() >= m) {
                break;
            }
            let mut w = world.lock().unwrap();
            // ---- accept ----
            match listener.accept() {
                Ok((s, peer)) => {
                    if link.is_some() {
                        println!("g5-sim device: refusing a second client {peer} (one at a time)");
                        drop(s);
                    } else if let Some(l) = self.accept(s, peer.to_string(), &w) {
                        if reset_t.is_none() { reset_t = self.cfg.reset_at_s.map(|r| w.t + r); }
                        link = Some(l);
                    }
                }
                Err(e) if e.kind() == std::io::ErrorKind::WouldBlock => {}
                Err(e) => println!("g5-sim device: accept: {e}"),
            }
            // ---- receive ----
            let mut drop_link = None;
            if let Some(l) = link.as_mut() {
                loop {
                    match l.rx.try_recv() {
                        Ok(Some(bytes)) => {
                            for b in bytes {
                                let frame = l.reader.push(b).map(decode_frame::<HostFrame>);
                                match frame {
                                    Some(Ok(hf)) => {
                                        l.last_valid = Instant::now();
                                        l.wd_tripped = false;
                                        self.handle(l, &hf, &mut w);
                                    }
                                    Some(Err(e)) => {
                                        l.bad_frames = l.bad_frames.wrapping_add(1);
                                        self.out.push(DevMsg::Fault { code: FaultCode::BadFrame, detail: l.bad_frames });
                                        self.out.push(DevMsg::log(LogLevel::Warn, &format!("bad frame: {e}")));
                                    }
                                    None => {}
                                }
                            }
                        }
                        Ok(None) | Err(mpsc::TryRecvError::Disconnected) => {
                            drop_link = Some("closed by host".to_string());
                            break;
                        }
                        Err(mpsc::TryRecvError::Empty) => break,
                    }
                }
                // ---- watchdog (wall clock) ----
                let quiet = l.last_valid.elapsed();
                if !l.wd_tripped && quiet >= Duration::from_millis(WATCHDOG_MS as u64) {
                    l.wd_tripped = true;
                    let now_us = (w.t * 1e6) as u64;
                    self.brain.watchdog_trip(now_us);
                    self.raw = None;
                    self.out.push(DevMsg::Fault { code: FaultCode::WatchdogTimeout, detail: quiet.as_millis().min(u16::MAX as u128) as u16 });
                }
            }
            // ---- ESP32 reset mid-run (--reset-at): motors off, counters 0, boot Hello, host Hello needed again ----
            if let (Some(rt), Some(l)) = (reset_t, link.as_mut()) {
                if w.t >= rt {
                    reset_t = Some(f64::INFINITY);
                    println!("g5-sim device: ESP32 RESET at t={:.1} s (brownout; link stays up)", w.t);
                    self.events.push(Event { t: w.t, what: "ESP32 reset (sim --reset-at)".into() });
                    self.brain = make_brain(&self.cfg.brain).expect("brain checked");
                    self.params_default = true;
                    self.raw = None;
                    self.servos_on = false;
                    self.enc_off = self.last_raw_enc;
                    l.boot_t = w.t;
                    l.hello_ok = false;
                    l.wd_tripped = false;
                    l.telem_hz = 20;
                    self.out.push(DevMsg::Hello { proto_version: PROTO_VERSION, fw_version: FW_VERSION, features: self.features() });
                    if self.cfg.arm == "dead" {
                        self.out.push(DevMsg::Fault { code: FaultCode::ServoDriverInit, detail: 3 });
                    }
                }
            }
            // ---- control tick + physics ----
            if self.raw.is_some_and(|(_, t)| t.elapsed() >= Duration::from_millis(RAW_TTL_MS)) {
                self.raw = None;
            }
            let raw = w.sample();
            self.last_raw_enc = raw.enc;
            self.last_tof = raw.tof_mm;
            // motion brain: counters zeroed by ResetEncoders (it re-latches); fallback: raw counts
            let enc = if self.is_fallback() { raw.enc } else { [raw.enc[0] - self.enc_off[0], raw.enc[1] - self.enc_off[1]] };
            let s = Sample { t_us: raw.t_us, enc, tof_mm: raw.tof_mm, gyro_z_dps: raw.gyro_z_dps, link_ok: link.as_ref().is_some_and(|l| l.hello_ok && !l.wd_tripped), tof_new: raw.tof_new };
            let mut emitted = Vec::new();
            let o = self.brain.tick(&s, &mut |m| emitted.push(m));
            for m in emitted {
                self.note(&m, &w);
                self.out.push(m);
            }
            let (leg_id, phase) = self.leg_state();
            let (duty, brake) = match self.raw {
                Some((d, _)) if leg_id == 0 && phase != 3 => (d, d == [0, 0]),
                _ => (o.duty, o.brake),
            };
            self.duty = duty;
            w.step(duty, brake, DT_CTRL / 2.0);
            w.step(duty, brake, DT_CTRL / 2.0);
            // ---- traffic light: starts its red time the first time the camera sees it ----
            if w.light_triggered_at().is_none() && w.t >= next_light_t {
                next_light_t = w.t + 0.2;
                if crate::vision::light_seen(&mut w).is_some() {
                    self.events.push(Event { t: w.t, what: "light in view: red timer started".into() });
                }
            }
            // ---- telemetry ----
            if let Some(l) = link.as_mut() {
                if l.hello_ok && l.telem_hz > 0 && Instant::now() >= l.next_telem {
                    l.next_telem += Duration::from_secs_f64(1.0 / l.telem_hz as f64);
                    if l.next_telem < Instant::now() {
                        l.next_telem = Instant::now();
                    }
                    let t = self.telemetry(l, &mut w);
                    self.out.push(DevMsg::Telemetry(t));
                }
                if let Err(e) = self.flush(l, &w) {
                    drop_link = Some(format!("write: {e}"));
                }
            } else {
                self.out.clear();
            }
            if let Some(why) = drop_link {
                if let Some(l) = link.take() {
                    println!("g5-sim device: client {} gone ({why})", l.peer);
                    self.events.push(Event { t: w.t, what: format!("host {} disconnected", l.peer) });
                    let _ = l.stream.shutdown(std::net::Shutdown::Both);
                }
                self.raw = None;
                self.write_svg(&w);
            }
            // ---- report ----
            if w.t - self.last_traj_t >= 0.05 {
                self.last_traj_t = w.t;
                if self.traj.len() < 200_000 {
                    self.traj.push([w.t, w.pose.x, w.pose.y, leg_id as f64, w.pose.th]);
                }
            }
            if Instant::now() >= next_status {
                next_status += Duration::from_secs(5);
                self.write_svg(&w);
                println!(
                    "t={:.1}s pose=({:.0},{:.0},{:.1}deg) leg={} touches={} link={} light={:?}",
                    w.t, w.pose.x, w.pose.y, crate::geom::wrap_deg(w.pose.th.to_degrees()), leg_id, w.wall_touches(),
                    match &link { Some(l) if l.hello_ok => "up", Some(_) => "no-hello", None => "none" },
                    w.light_state(),
                );
            }
            drop(w);
            // ---- pacing: sim time = wall time x speed ----
            ticks += 1;
            let due = wall0 + Duration::from_secs_f64(ticks as f64 * DT_CTRL / self.cfg.speed);
            let now = Instant::now();
            if due > now {
                std::thread::sleep(due - now);
            } else if now - due > Duration::from_millis(500) {
                ticks = ((now - wall0).as_secs_f64() * self.cfg.speed / DT_CTRL) as u64; // fell behind: don't sprint
            }
        }
        Ok(())
    }

    /// New host = ESP32 reset (robotd's port open resets the real one): new brain, boot Hello.
    fn accept(&mut self, s: TcpStream, peer: String, w: &World) -> Option<Link> {
        // macOS/BSD: an accepted socket inherits the listener's O_NONBLOCK; the reader thread blocks.
        let _ = s.set_nonblocking(false);
        let _ = s.set_nodelay(true);
        let _ = s.set_write_timeout(Some(Duration::from_millis(200)));
        let rs = match s.try_clone() {
            Ok(r) => r,
            Err(e) => {
                println!("g5-sim device: {peer}: {e}");
                return None;
            }
        };
        let (tx, rx) = mpsc::channel();
        std::thread::spawn(move || reader(rs, tx));
        println!("g5-sim device: client {peer} connected (device reset, boot Hello)");
        self.brain = make_brain(&self.cfg.brain).expect("brain checked");
        self.params_default = true;
        self.raw = None;
        self.events.push(Event { t: w.t, what: format!("host {peer} connected") });
        let mut l = Link {
            stream: s,
            rx,
            reader: FrameReader::new(),
            peer,
            boot_t: w.t,
            hello_ok: false,
            last_valid: Instant::now(),
            wd_tripped: false,
            telem_hz: 20,
            next_telem: Instant::now(),
            bad_frames: 0,
        };
        self.out.clear();
        self.out.push(DevMsg::Hello { proto_version: PROTO_VERSION, fw_version: FW_VERSION, features: self.features() });
        if self.cfg.arm == "dead" {
            self.out.push(DevMsg::Fault { code: FaultCode::ServoDriverInit, detail: 3 });
        }
        if let Err(e) = self.flush(&mut l, w) {
            println!("g5-sim device: {}: {e}", l.peer);
            return None;
        }
        Some(l)
    }

    fn leg_state(&self) -> (u16, u8) {
        let mut t = Telemetry::default();
        self.brain.telemetry(&mut t);
        (t.leg_id, t.leg_phase)
    }

    /// The fallback brain has no raw SetMotors / ResetEncoders / GyroCalibrate: the shell fakes them.
    /// The motion brain (g5_motion::Device) handles them itself, like the firmware.
    fn features(&self) -> u32 {
        if self.cfg.arm == "off" { FEATURES } else { FEATURES | g5_protocol::features::ARM }
    }

    /// Fake arm: Ack for SetServo / ArmPose; judge the grab when the gripper closes.
    fn arm_cmd(&mut self, l: &Link, msg: &HostMsg, w: &mut World) -> AckResult {
        match self.cfg.arm.as_str() {
            "off" => return AckResult::Unsupported,
            "dead" => return AckResult::Refused,
            _ => {}
        }
        if !l.hello_ok {
            return self.refuse();
        }
        self.servos_on = true;
        if let HostMsg::ArmPose { us, .. } = msg {
            let g = us[g5_protocol::ARM_JOINTS - 1];
            let closed = g >= crate::world::GRIP_CLOSED_US;
            if closed && !self.grip_closed && !self.grab.is_some_and(|g| g.2) {
                // every close until held: a missed bottle stays standing for the runner's lift check + retry
                let (fwd, lat, hit) = w.grab_check();
                self.grab = Some((fwd, lat, hit));
                let what = format!("sim arm: claw closed, bottle centre {fwd:.0} mm ahead of axle, {lat:.0} mm right -> {}", if hit { "GRABBED" } else { "MISS" });
                self.events.push(Event { t: w.t, what: what.clone() });
                self.out.push(DevMsg::log(LogLevel::Info, &what));
                if hit {
                    w.carry_bottle();
                }
            }
            if g > 0 {
                if !closed && self.grip_closed { w.bumps_at_open = w.bottle_bumps; }
                self.grip_closed = closed;
            }
        }
        AckResult::Ok
    }

    fn is_fallback(&self) -> bool {
        self.brain.name() == "fallback"
    }

    fn telemetry(&self, l: &Link, w: &mut World) -> Telemetry {
        let mut t = Telemetry {
            enc: [self.last_raw_enc[0] - self.enc_off[0], self.last_raw_enc[1] - self.enc_off[1]],
            motors: self.duty,
            tof_mm: self.last_tof,
            accel_mg: Some(w.accel_mg()),
            ..Default::default()
        };
        // Shell bits first; then the brain's telemetry (g5-motion overwrites the bits it owns:
        // LEG_ACTIVE, TOO_CLOSE, IMU_OK, PARAMS_DEFAULT, DRIVE_ACTIVE, MOTORS_ON). The fallback
        // brain sets no status bits, so the shell's guesses stay for it.
        let (leg_id, phase) = self.leg_state();
        let mut st = status::IMU_OK;
        if l.hello_ok {
            st |= status::LINK_UP;
        }
        if l.wd_tripped {
            st |= status::WATCHDOG_TRIPPED;
        }
        if self.duty != [0, 0] {
            st |= status::MOTORS_ON;
        }
        if leg_id != 0 {
            st |= status::LEG_ACTIVE;
        }
        if self.params_default {
            st |= status::PARAMS_DEFAULT;
        }
        if self.servos_on {
            st |= status::SERVOS_ON;
        }
        if self.is_fallback() && phase == 3 {
            st |= status::DRIVE_ACTIVE;
        }
        t.status = st;
        self.brain.telemetry(&mut t);
        t
    }

    fn handle(&mut self, l: &mut Link, hf: &HostFrame, w: &mut World) {
        let now_us = (w.t * 1e6).round() as u64;
        let seq = hf.seq;
        // None = no Ack; Some(None) = Ack with the brain's result; Some(Some(r)) = Ack r.
        let mut ack: Option<Option<AckResult>> = Some(Some(AckResult::Ok));
        let mut to_brain = false;
        let fallback = self.is_fallback();
        match &hf.msg {
            HostMsg::Hello { proto_version, .. } => {
                self.out.push(DevMsg::Hello { proto_version: PROTO_VERSION, fw_version: FW_VERSION, features: self.features() });
        if self.cfg.arm == "dead" {
            self.out.push(DevMsg::Fault { code: FaultCode::ServoDriverInit, detail: 3 });
        }
                if *proto_version == PROTO_VERSION {
                    if !l.hello_ok {
                        l.next_telem = Instant::now();
                    }
                    l.hello_ok = true;
                } else {
                    l.hello_ok = false;
                    self.stop_all(now_us, w);
                    self.out.push(DevMsg::Fault { code: FaultCode::ProtoMismatch, detail: *proto_version });
                    ack = Some(Some(AckResult::Refused));
                }
            }
            HostMsg::Heartbeat => ack = None,
            HostMsg::RequestSensors => {
                ack = None;
                let t = self.telemetry(l, w);
                self.out.push(DevMsg::Telemetry(t));
            }
            HostMsg::SetMotors { left, right } => {
                if !l.hello_ok {
                    ack = Some(Some(self.refuse()));
                } else {
                    // like esp32/src/link.rs: SetMotors goes to the device logic, which applies
                    // drive.motor_sign_*; the world then applies the TRUE wiring signs.
                    let _ = (left, right);
                    (ack, to_brain) = (Some(None), true);
                }
            }
            HostMsg::Stop => {
                self.raw = None;
                self.servos_on = false;
                to_brain = true; // Ack Ok whatever the brain says: Stop always acts
            }
            HostMsg::SetServo { .. } | HostMsg::ArmPose { .. } => {
                ack = Some(Some(self.arm_cmd(l, &hf.msg, w)));
            }
            HostMsg::I2cScan | HostMsg::Probe(_) => {
                ack = Some(Some(AckResult::Unsupported));
            }
            HostMsg::SetConfig(c) => match c {
                Config::TelemetryHz(hz) => {
                    l.telem_hz = (*hz).min(100);
                    l.next_telem = Instant::now();
                    if *hz > 100 {
                        ack = Some(Some(AckResult::BadArgument));
                    }
                }
                Config::MotorDeadband(_) => {}
                Config::ServoLimits { .. } => ack = Some(Some(AckResult::Unsupported)),
            },
            HostMsg::ResetEncoders => {
                // the shell zeroes the counters; g5-motion re-latches its odometry
                // fw: the device re-latches, the Ack is Ok whatever it says
                self.enc_off = self.last_raw_enc;
                if !fallback {
                    to_brain = true;
                }
            }
            HostMsg::Leg(_) | HostMsg::Drive { .. } => {
                if l.hello_ok {
                    if matches!(hf.msg, HostMsg::Drive { .. }) {
                        self.raw = None;
                    }
                    // backing off from a standing bottle: earlier touches no longer spoil the next grab
                    if let HostMsg::Leg(g5_protocol::Leg { kind: g5_protocol::LegKind::Reverse { .. }, .. }) = &hf.msg {
                        w.bumps_at_open = w.bottle_bumps;
                    }
                    (ack, to_brain) = (Some(None), true);
                } else {
                    ack = Some(Some(self.refuse()));
                }
            }
            HostMsg::SetParam { .. } => {
                self.params_default = false;
                (ack, to_brain) = (Some(None), true);
            }
            HostMsg::LegAbort | HostMsg::GetParams | HostMsg::ZeroHeading => (ack, to_brain) = (Some(None), true),
            HostMsg::GyroCalibrate { ms } if fallback => {
                // The sim knows the true bias; report it like a finished calibration.
                let bias = w.truth.gyro_bias_dps as f32 * w.truth.gyro_sign as f32;
                self.out.push(DevMsg::Ack { seq, result: AckResult::Ok });
                ack = None;
                self.out.push(DevMsg::log(LogLevel::Info, &format!("gyro calibrate {ms} ms (sim): bias {bias:.3} dps")));
                let mut emitted = Vec::new();
                self.brain.on_msg(now_us, &HostMsg::SetParam { key: Param::ImuGyroBiasDps, value: bias }, &mut |m| emitted.push(m));
                self.out.extend(emitted);
            }
            HostMsg::GyroCalibrate { .. } => (ack, to_brain) = (Some(None), true),
        }
        let mut emitted = Vec::new();
        let brain_ack = if to_brain { Some(self.brain.on_msg(now_us, &hf.msg, &mut |m| emitted.push(m))) } else { None };
        match ack {
            Some(Some(r)) => self.out.push(DevMsg::Ack { seq, result: r }),
            Some(None) => self.out.push(DevMsg::Ack { seq, result: brain_ack.unwrap_or(AckResult::Ok) }),
            None => {}
        }
        for m in emitted {
            self.note(&m, w);
            self.out.push(m);
        }
    }

    fn refuse(&mut self) -> AckResult {
        self.out.push(DevMsg::Fault { code: FaultCode::MotionRefused, detail: 0 });
        AckResult::Refused
    }

    fn stop_all(&mut self, now_us: u64, w: &World) {
        self.raw = None;
        let mut emitted = Vec::new();
        self.brain.on_msg(now_us, &HostMsg::Stop, &mut |m| emitted.push(m));
        for m in emitted {
            self.note(&m, w);
            self.out.push(m);
        }
    }

    /// Record device messages the report cares about.
    fn note(&mut self, m: &DevMsg, w: &World) {
        if let DevMsg::LegDone { id, result, dist_mm, yaw_cdeg, ms } = m {
            self.legs.push(LegLog {
                name: format!("leg{id}"),
                id: *id,
                result: format!("{result:?}"),
                dist_mm: *dist_mm,
                yaw_deg: *yaw_cdeg as f64 / 100.0,
                ms: *ms,
                t_end: w.t,
                end: [w.pose.x, w.pose.y, crate::geom::wrap_deg(w.pose.th.to_degrees())],
            });
            println!("g5-sim device: t={:.1}s LegDone id={id} {result:?} dist={dist_mm} mm yaw={:.1} deg {ms} ms", w.t, *yaw_cdeg as f64 / 100.0);
        }
    }

    fn flush(&mut self, l: &mut Link, w: &World) -> std::io::Result<()> {
        if self.out.is_empty() {
            return Ok(());
        }
        let t_ms = ((w.t - l.boot_t).max(0.0) * 1000.0) as u32;
        let mut bytes = Vec::with_capacity(self.out.len() * 64);
        let mut buf = [0u8; MAX_FRAME];
        for msg in self.out.drain(..) {
            match encode_frame(&DevFrame { t_ms, msg }, &mut buf) {
                Ok(n) => {
                    bytes.push(0); // like the firmware: resync byte before each frame
                    bytes.extend_from_slice(&buf[..n]);
                }
                Err(e) => println!("g5-sim device: encode: {e}"),
            }
        }
        l.stream.write_all(&bytes)
    }

    fn write_svg(&self, w: &World) {
        let rep = Report {
            seed: self.cfg.seed,
            brain: self.brain.name().into(),
            perturb: self.perturb_log.clone(),
            outcome: Default::default(),
            wall_touches: w.wall_touches(),
            bottle_bumps: w.bottle_bumps,
            touches: w.touches.clone(),
            red_light_run: false,
            red_moved_mm: 0.0,
            red_wait_s: 0.0,
            time_s: w.t,
            scored_time_s: w.t,
            score_est: 0.0,
            leg_failures: self.legs.iter().filter(|l| l.result != "Done").map(|l| format!("{}: {}", l.name, l.result)).collect(),
            grab_fwd_mm: self.grab.map(|g| g.0),
            grab_lat_mm: self.grab.map(|g| g.1),
            final_pose: [w.pose.x, w.pose.y, crate::geom::wrap_deg(w.pose.th.to_degrees())],
            legs: self.legs.clone(),
            events: self.events.clone(),
            traj: self.traj.clone(),
            step_names: Vec::new(),
        };
        let p = self.cfg.out.join("device-live.svg");
        if let Err(e) = std::fs::write(&p, crate::report::svg(w, &rep)) {
            println!("g5-sim device: {}: {e}", p.display());
        }
    }
}

/// Blocking reader thread: bytes -> channel; None on EOF / error.
fn reader(mut s: TcpStream, tx: mpsc::Sender<Option<Vec<u8>>>) {
    let mut buf = [0u8; 1024];
    loop {
        match s.read(&mut buf) {
            Ok(0) | Err(_) => {
                let _ = tx.send(None);
                return;
            }
            Ok(n) => {
                if tx.send(Some(buf[..n].to_vec())).is_err() {
                    return;
                }
            }
        }
    }
}
