//! Mode B end to end: start `g5-sim device` as a child process, talk g5-protocol v1 over TCP.
use g5_protocol::{
    decode_frame, encode_frame, AckResult, DevFrame, DevMsg, FaultCode, FrameReader, HostFrame, HostMsg, Leg, LegKind, LegResult,
    Param, StopCond, Version, MAX_FRAME, PROTO_VERSION,
};
use std::io::{Read, Write};
use std::net::TcpStream;
use std::process::{Child, Command, Stdio};
use std::time::{Duration, Instant};

struct Kill(Child);
impl Drop for Kill {
    fn drop(&mut self) {
        let _ = self.0.kill();
        let _ = self.0.wait();
    }
}

struct Client {
    s: TcpStream,
    rd: FrameReader,
    seq: u16,
    got: Vec<DevFrame>,
    /// decoded but not yet looked at by wait()
    unseen: std::collections::VecDeque<DevMsg>,
    last_hb: Instant,
}

impl Client {
    fn send(&mut self, msg: HostMsg) -> u16 {
        self.seq = self.seq.wrapping_add(1);
        let mut buf = [0u8; MAX_FRAME];
        let n = encode_frame(&HostFrame { seq: self.seq, msg }, &mut buf).unwrap();
        self.s.write_all(&buf[..n]).unwrap();
        self.seq
    }
    /// Read for up to `dur` (heartbeats at 10 Hz if `hb`) until `f` matches a new message.
    fn wait(&mut self, dur: Duration, hb: bool, f: impl Fn(&DevMsg) -> bool) -> Option<DevMsg> {
        let end = Instant::now() + dur;
        let mut buf = [0u8; 512];
        loop {
            while let Some(m) = self.unseen.pop_front() {
                if f(&m) {
                    return Some(m);
                }
            }
            if Instant::now() >= end {
                return None;
            }
            if hb && self.last_hb.elapsed() >= Duration::from_millis(100) {
                self.last_hb = Instant::now();
                self.send(HostMsg::Heartbeat);
            }
            match self.s.read(&mut buf) {
                Ok(0) => panic!("device closed the connection"),
                Ok(n) => {
                    for &b in &buf[..n] {
                        if let Some(fr) = self.rd.push(b) {
                            let df: DevFrame = decode_frame(fr).expect("device frame decodes");
                            self.unseen.push_back(df.msg.clone());
                            self.got.push(df);
                        }
                    }
                }
                Err(e) if matches!(e.kind(), std::io::ErrorKind::WouldBlock | std::io::ErrorKind::TimedOut) => {}
                Err(e) => panic!("read: {e}"),
            }
        }
    }
}

/// A port no other test in this process got: tests run in parallel, and the OS can hand the same
/// just-freed ephemeral port to two binds; the second device then fails to bind and the test talks
/// to the other test's device, which refuses a second client (the old "read: connection reset" flake).
fn free_port() -> u16 {
    static USED: std::sync::Mutex<Vec<u16>> = std::sync::Mutex::new(Vec::new());
    let mut used = USED.lock().unwrap();
    loop {
        let p = std::net::TcpListener::bind("127.0.0.1:0").unwrap().local_addr().unwrap().port();
        if !used.contains(&p) {
            used.push(p);
            return p;
        }
    }
}

fn start(port: u16, speed: &str, brain: &str) -> (Kill, Client) {
    start_with(port, speed, brain, &[])
}

fn start_with(port: u16, speed: &str, brain: &str, extra: &[&str]) -> (Kill, Client) {
    let out = std::path::Path::new(env!("CARGO_TARGET_TMPDIR")).join(format!("device-{port}"));
    let child = Command::new(env!("CARGO_BIN_EXE_g5-sim"))
        .args(["device", "--tcp", &format!("127.0.0.1:{port}"), "--vision-sock", "none", "--speed", speed, "--max-s", "60", "--brain", brain])
        .args(extra)
        .arg("--out")
        .arg(&out)
        .stdout(Stdio::null())
        .spawn()
        .expect("spawn g5-sim");
    let k = Kill(child);
    let t0 = Instant::now();
    let s = loop {
        match TcpStream::connect(("127.0.0.1", port)) {
            Ok(s) => break s,
            Err(_) if t0.elapsed() < Duration::from_secs(10) => std::thread::sleep(Duration::from_millis(50)),
            Err(e) => panic!("connect: {e}"),
        }
    };
    s.set_read_timeout(Some(Duration::from_millis(10))).unwrap();
    (k, Client { s, rd: FrameReader::new(), seq: 0, got: Vec::new(), unseen: Default::default(), last_hb: Instant::now() })
}

const HOST_V: Version = Version { major: 0, minor: 9, patch: 0 };

#[test]
fn hello_leg_telemetry_watchdog_motion() {
    hello_leg_telemetry_watchdog("motion");
}

#[test]
fn hello_leg_telemetry_watchdog_fallback() {
    hello_leg_telemetry_watchdog("fallback");
}

fn hello_leg_telemetry_watchdog(brain: &str) {
    let (_k, mut c) = start(free_port(), "2", brain);
    // unprompted boot Hello
    let h = c.wait(Duration::from_secs(3), false, |m| matches!(m, DevMsg::Hello { .. })).expect("boot Hello");
    assert!(matches!(h, DevMsg::Hello { proto_version: PROTO_VERSION, .. }), "{h:?}");
    // motion before Hello is refused
    let s = c.send(HostMsg::SetMotors { left: 3000, right: -3000 });
    let a = c.wait(Duration::from_secs(2), true, |m| matches!(m, DevMsg::Ack { seq, .. } if *seq == s)).expect("ack");
    assert_eq!(a, DevMsg::Ack { seq: s, result: AckResult::Refused });
    // matching Hello
    let s = c.send(HostMsg::Hello { proto_version: PROTO_VERSION, host_version: HOST_V });
    let h = c.wait(Duration::from_secs(2), true, |m| matches!(m, DevMsg::Hello { .. })).expect("Hello reply");
    assert!(matches!(h, DevMsg::Hello { proto_version: 1, .. }), "{h:?}");
    c.wait(Duration::from_secs(2), true, |m| *m == DevMsg::Ack { seq: s, result: AckResult::Ok }).expect("Hello ack");
    // telemetry flows, PARAMS_DEFAULT set until a SetParam
    let t = c.wait(Duration::from_secs(2), true, |m| matches!(m, DevMsg::Telemetry(_))).expect("telemetry");
    let DevMsg::Telemetry(t) = t else { unreachable!() };
    assert!(t.status & g5_protocol::status::LINK_UP != 0 && t.status & g5_protocol::status::PARAMS_DEFAULT != 0, "status {:#x}", t.status);
    assert!(t.yaw_cdeg.is_some());
    assert!(t.accel_mg.is_some_and(|a| a[2].abs() > 900), "accel {:?}", t.accel_mg);
    let s = c.send(HostMsg::SetParam { key: Param::LegDefaultSpeedMmS, value: 250.0 });
    c.wait(Duration::from_secs(2), true, |m| *m == DevMsg::Ack { seq: s, result: AckResult::Ok }).expect("SetParam ack");
    c.wait(Duration::from_secs(2), true, |m| matches!(m, DevMsg::Param { key: Param::LegDefaultSpeedMmS, .. })).expect("Param echo");
    let t = c.wait(Duration::from_secs(2), true, |m| matches!(m, DevMsg::Telemetry(_))).unwrap();
    let DevMsg::Telemetry(t) = t else { unreachable!() };
    assert_eq!(t.status & g5_protocol::status::PARAMS_DEFAULT, 0);
    // a 300 mm straight leg
    let leg = Leg { id: 7, kind: LegKind::Straight { stop: StopCond::Distance { mm: 300 } }, speed_mm_s: 250, timeout_ms: 8000, max_dist_mm: 0 };
    let s = c.send(HostMsg::Leg(leg));
    c.wait(Duration::from_secs(2), true, |m| *m == DevMsg::Ack { seq: s, result: AckResult::Ok }).expect("Leg ack");
    let t_leg = Instant::now();
    let d = c.wait(Duration::from_secs(10), true, |m| matches!(m, DevMsg::LegDone { .. })).expect("LegDone");
    let DevMsg::LegDone { id, result, dist_mm, ms, .. } = d else { unreachable!() };
    assert_eq!((id, result), (7, LegResult::Done));
    assert!((dist_mm - 300).abs() <= 20, "dist {dist_mm}");
    assert!(ms > 500 && ms < 6000, "leg ms {ms}");
    // --speed 2: sim ms of the leg run in about half the wall time
    let wall = t_leg.elapsed().as_millis() as u32;
    assert!(wall < ms, "wall {wall} ms vs sim {ms} ms at speed x2");
    assert!(c.got.iter().any(|f| matches!(&f.msg, DevMsg::Telemetry(t) if t.leg_id == 7 && t.status & g5_protocol::status::LEG_ACTIVE != 0)));
    // RequestSensors: one Telemetry, no Ack
    c.send(HostMsg::RequestSensors);
    // watchdog: stop heartbeats
    let f = c.wait(Duration::from_millis(1500), false, |m| matches!(m, DevMsg::Fault { code: FaultCode::WatchdogTimeout, .. })).expect("watchdog Fault");
    assert!(matches!(f, DevMsg::Fault { detail, .. } if detail >= 500));
    // exactly one Fault per trip
    c.wait(Duration::from_millis(700), false, |_| false);
    let n = c.got.iter().filter(|f| matches!(f.msg, DevMsg::Fault { code: FaultCode::WatchdogTimeout, .. })).count();
    assert_eq!(n, 1);
    let t = c.wait(Duration::from_secs(1), true, |m| matches!(m, DevMsg::Telemetry(t) if t.status & g5_protocol::status::WATCHDOG_TRIPPED == 0)).expect("cleared");
    let _ = t;
    // servo: Ok (fake arm on by default)
    let s = c.send(HostMsg::SetServo { ch: 0, us: 1500 });
    c.wait(Duration::from_secs(2), true, |m| *m == DevMsg::Ack { seq: s, result: AckResult::Ok }).expect("servo ok");
    // mismatched Hello: Fault ProtoMismatch, motion refused afterwards
    c.send(HostMsg::Hello { proto_version: 99, host_version: HOST_V });
    c.wait(Duration::from_secs(2), true, |m| matches!(m, DevMsg::Fault { code: FaultCode::ProtoMismatch, detail: 99 })).expect("ProtoMismatch");
    let s = c.send(HostMsg::Leg(leg));
    c.wait(Duration::from_secs(2), true, |m| *m == DevMsg::Ack { seq: s, result: AckResult::Refused }).expect("leg refused");
}

#[test]
fn raw_motors_move_and_expire_motion() {
    raw_motors_move_and_expire("motion");
}

#[test]
fn raw_motors_move_and_expire_fallback() {
    raw_motors_move_and_expire("fallback");
}

fn raw_motors_move_and_expire(brain: &str) {
    let (_k, mut c) = start(free_port(), "1", brain);
    c.wait(Duration::from_secs(3), false, |m| matches!(m, DevMsg::Hello { .. })).expect("boot Hello");
    c.send(HostMsg::Hello { proto_version: PROTO_VERSION, host_version: HOST_V });
    c.wait(Duration::from_secs(2), true, |m| matches!(m, DevMsg::Telemetry(_))).expect("telemetry");
    c.send(HostMsg::SetMotors { left: 4000, right: 4000 }); // + = forward; telemetry motors = raw duty after signs
    let t = c.wait(Duration::from_millis(400), true, |m| matches!(m, DevMsg::Telemetry(t) if t.motors[0] > 0 && t.motors[1] < 0)).expect("duty applied");
    let DevMsg::Telemetry(t0) = t else { unreachable!() };
    // not repeated: expires after 500 ms
    let t = c.wait(Duration::from_secs(2), true, |m| matches!(m, DevMsg::Telemetry(t) if t.motors == [0, 0])).expect("raw duty expired");
    let DevMsg::Telemetry(t1) = t else { unreachable!() };
    assert!(t1.enc[0] > t0.enc[0] + 50 && t1.enc[1] < t0.enc[1] - 50, "{:?} -> {:?}", t0.enc, t1.enc);
}

/// Fake arm: "on" advertises ARM, acks ArmPose and sets SERVOS_ON; "dead" sends Fault ServoDriverInit
/// after Hello and refuses ArmPose (like the firmware with a missing PCA9685).
#[test]
fn fake_arm_on_and_dead() {
    let pose = HostMsg::ArmPose { us: [1500, 1500, 1500, 1500, 1500, 944], duration_ms: 300 };
    let (_k, mut c) = start(free_port(), "1", "motion");
    c.send(HostMsg::Hello { proto_version: PROTO_VERSION, host_version: HOST_V });
    let h = c.wait(Duration::from_secs(3), true, |m| matches!(m, DevMsg::Hello { .. })).expect("Hello");
    let DevMsg::Hello { features, .. } = h else { unreachable!() };
    assert!(features & g5_protocol::features::ARM != 0, "features {features:#x}");
    let s = c.send(pose.clone());
    c.wait(Duration::from_secs(2), true, |m| *m == DevMsg::Ack { seq: s, result: AckResult::Ok }).expect("ArmPose Ok");
    c.wait(Duration::from_secs(2), true, |m| matches!(m, DevMsg::Telemetry(t) if t.status & g5_protocol::status::SERVOS_ON != 0)).expect("SERVOS_ON");

    let (_k2, mut c2) = start_with(free_port(), "1", "motion", &["--arm", "dead"]);
    c2.send(HostMsg::Hello { proto_version: PROTO_VERSION, host_version: HOST_V });
    c2.wait(Duration::from_secs(3), true, |m| matches!(m, DevMsg::Fault { code: FaultCode::ServoDriverInit, .. })).expect("ServoDriverInit");
    let s = c2.send(pose);
    c2.wait(Duration::from_secs(2), true, |m| *m == DevMsg::Ack { seq: s, result: AckResult::Refused }).expect("ArmPose Refused");
}

#[test]
fn esp32_reset_mid_run_sends_boot_hello_again() {
    let (_k, mut c) = start_with(free_port(), "1", "motion", &["--reset-at", "1.0"]);
    c.send(HostMsg::Hello { proto_version: PROTO_VERSION, host_version: HOST_V });
    c.wait(Duration::from_secs(3), true, |m| matches!(m, DevMsg::Hello { .. })).expect("boot Hello");
    c.wait(Duration::from_secs(2), true, |m| matches!(m, DevMsg::Telemetry(_))).expect("telemetry after host Hello");
    c.wait(Duration::from_secs(4), true, |m| matches!(m, DevMsg::Hello { .. })).expect("second boot Hello after --reset-at");
    // host must say Hello again before telemetry resumes
    c.send(HostMsg::Hello { proto_version: PROTO_VERSION, host_version: HOST_V });
    c.wait(Duration::from_secs(2), true, |m| matches!(m, DevMsg::Telemetry(_))).expect("telemetry after the new host Hello");
}
