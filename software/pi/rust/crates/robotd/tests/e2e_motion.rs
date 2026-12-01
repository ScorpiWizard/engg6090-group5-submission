//! End to end on the Mac: robotd (link over TCP, API on a temp socket, run controller, recorder)
//! against a fake ESP32 = the real g5-motion Device + a tiny 1-D physics model (straight corridor,
//! wall ahead). Checks the robot.toml push, legs, drive, interlocks, run start, grab refusal, recording.
use std::path::PathBuf;
use std::sync::Arc;
use std::time::{Duration, Instant};

use g5_link::{FrameRx, FrameTx, Stats};
use g5_motion::device::{Device, Sample};
use g5_protocol::{
    DevFrame, DevMsg, HostFrame, HostMsg, PROTO_VERSION, Telemetry, Version, features,
};
use robotd::config::Config;
use robotd::state::Shared;
use serde_json::{Value, json};
use tokio::io::{AsyncBufReadExt, AsyncWriteExt, BufReader};
use tokio::net::{TcpListener, UnixStream};

const FEATURES: u32 = features::LINK
    | features::DRIVE
    | features::ENCODERS
    | features::TOF
    | features::IMU
    | features::MOTION;

fn repo() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../../..")
}

/// Fake ESP32: accept one TCP connection, answer Hello, feed every other message to g5-motion,
/// tick at 100 Hz with simulated sensors, telemetry at 20 Hz.
/// Most SetParams the fake ESP32 ever held un-acked (robotd must keep <= 8 in flight).
static MAX_PARAMS_IN_FLIGHT: std::sync::atomic::AtomicUsize =
    std::sync::atomic::AtomicUsize::new(0);
/// SetParams received again after the fake dropped their Ack (robotd retries once).
static PARAM_RETRIES: std::sync::atomic::AtomicUsize = std::sync::atomic::AtomicUsize::new(0);

async fn fake_esp(listener: TcpListener, reboot: Arc<tokio::sync::Notify>) {
    use std::sync::atomic::Ordering::Relaxed;
    // SetParam Acks are held back until the next 10 ms tick (like a busy ESP32), and the very
    // first one is dropped, so robotd's window and retry are exercised.
    let mut held: Vec<DevMsg> = Vec::new();
    let mut dropped: Option<g5_protocol::Param> = None;
    let (s, _) = listener.accept().await.unwrap();
    s.set_nodelay(true).unwrap();
    let (r, w) = s.into_split();
    let st = Arc::new(Stats::default());
    let mut rx: FrameRx<_, HostFrame> = FrameRx::new(r, st.clone());
    let mut tx = FrameTx::new(w, st);
    let t0 = Instant::now();
    let now_us = || t0.elapsed().as_micros() as u64;
    let mut dev = Device::new();
    let (mut x_mm, mut enc, mut encf, mut rate) = (0.0f32, [0i32; 2], [0.0f32; 2], 0.0f32);
    let wall_y = 2000.0f32; // front wall, axle distance at start
    let mut tick = tokio::time::interval(Duration::from_millis(10));
    let mut n = 0u32;
    let send = |m: DevMsg| DevFrame {
        t_ms: t0.elapsed().as_millis() as u32,
        msg: m,
    };
    loop {
        tokio::select! {
            f = rx.recv() => {
                let Ok(f) = f else { return };
                let mut outs = Vec::new();
                match f.msg {
                    HostMsg::Hello { .. } => outs.push(DevMsg::Hello { proto_version: PROTO_VERSION, fw_version: Version { major: 1, minor: 0, patch: 0 }, features: FEATURES }),
                    HostMsg::Heartbeat => {}
                    HostMsg::SetParam { key, value } => {
                        let res = dev.on_msg(now_us(), &HostMsg::SetParam { key, value }, &mut |d| outs.push(d));
                        if dropped.is_none() {
                            dropped = Some(key); // first Ack lost
                        } else {
                            if dropped == Some(key) {
                                PARAM_RETRIES.fetch_add(1, Relaxed);
                            }
                            held.push(DevMsg::Ack { seq: f.seq, result: res });
                            MAX_PARAMS_IN_FLIGHT.fetch_max(held.len(), Relaxed);
                        }
                    }
                    m => {
                        let res = dev.on_msg(now_us(), &m, &mut |d| outs.push(d));
                        outs.insert(0, DevMsg::Ack { seq: f.seq, result: res });
                    }
                }
                for m in outs { if tx.send(&send(m)).await.is_err() { return } }
            }
            _ = reboot.notified() => {
                // Looks like a brown-out reset: fresh boot Hello, params back to defaults.
                dev = Device::new();
                let h = DevMsg::Hello { proto_version: PROTO_VERSION, fw_version: Version { major: 1, minor: 0, patch: 0 }, features: FEATURES };
                if tx.send(&send(h)).await.is_err() { return }
            }
            _ = tick.tick() => {
                let front = (wall_y - x_mm - 211.8).max(0.0);
                let s = Sample { t_us: now_us(), enc, tof_mm: [Some(150), Some(front as u16), Some(150)], gyro_z_dps: Some(rate), link_ok: true, tof_new: [true; 3] };
                let mut outs = std::mem::take(&mut held);
                let o = dev.tick(&s, &mut |d| outs.push(d));
                // Raw duty -> wheel speed (no-load 820 mm/s), right motor and encoder wired inverted.
                let vl = o.duty[0] as f32 / 10000.0 * 820.0;
                let vr = -(o.duty[1] as f32) / 10000.0 * 820.0;
                let dt = 0.01;
                x_mm += (vl + vr) / 2.0 * dt;
                rate = ((vr - vl) / 264.0).to_degrees();
                let cpm = 560.0 / (std::f32::consts::PI * 69.85);
                encf[0] += vl * dt * cpm;
                encf[1] -= vr * dt * cpm;
                enc = [encf[0] as i32, encf[1] as i32];
                n += 1;
                if n % 5 == 0 {
                    let mut t = Telemetry { enc, tof_mm: s.tof_mm, ..Default::default() };
                    dev.telemetry(&mut t);
                    outs.push(DevMsg::Telemetry(t));
                }
                for m in outs { if tx.send(&send(m)).await.is_err() { return } }
            }
        }
    }
}

struct Api {
    lines: tokio::io::Lines<BufReader<tokio::net::unix::OwnedReadHalf>>,
    w: tokio::net::unix::OwnedWriteHalf,
}

impl Api {
    async fn send(&mut self, v: Value) {
        self.w.write_all(format!("{v}\n").as_bytes()).await.unwrap();
    }
    /// Next line whose "t" is `t` (others skipped), within `secs`.
    async fn wait(&mut self, t: &str, secs: u64) -> Value {
        let end = Instant::now() + Duration::from_secs(secs);
        loop {
            let left = end.saturating_duration_since(Instant::now());
            let l = tokio::time::timeout(left, self.lines.next_line())
                .await
                .unwrap_or_else(|_| panic!("timeout waiting for {t}"))
                .unwrap()
                .unwrap();
            let v: Value = serde_json::from_str(&l).unwrap();
            if v["t"] == t {
                return v;
            }
        }
    }
    /// First line of each type in `ts`, in any order.
    async fn collect(
        &mut self,
        ts: &[&str],
        secs: u64,
    ) -> std::collections::HashMap<String, Value> {
        let end = Instant::now() + Duration::from_secs(secs);
        let mut got = std::collections::HashMap::new();
        while got.len() < ts.len() {
            let left = end.saturating_duration_since(Instant::now());
            let l = tokio::time::timeout(left, self.lines.next_line())
                .await
                .unwrap_or_else(|_| panic!("timeout; have {:?} of {ts:?}", got.keys()))
                .unwrap()
                .unwrap();
            let v: Value = serde_json::from_str(&l).unwrap();
            let t = v["t"].as_str().unwrap_or("").to_string();
            if ts.contains(&t.as_str()) && !got.contains_key(&t) {
                got.insert(t, v);
            }
        }
        got
    }
    async fn status(&mut self) -> Value {
        self.send(json!({"t": "status"})).await;
        self.wait("status", 2).await
    }
}

async fn start_robotd(tag: &str) -> (Arc<Shared>, Api, PathBuf) {
    let (sh, api, dir, _reboot) = start_robotd_with(tag).await;
    (sh, api, dir)
}

/// A second API client (like another panel or the vision service).
async fn connect(sock: &std::path::Path, name: &str) -> Api {
    let s = UnixStream::connect(sock).await.unwrap();
    let (r, w) = s.into_split();
    let mut api = Api {
        lines: BufReader::new(r).lines(),
        w,
    };
    api.send(json!({"t": "hello", "v": 2, "name": name})).await;
    api.wait("hello_ack", 2).await;
    api
}

/// Also returns a trigger that makes the fake ESP32 "reboot" (unrequested Hello).
async fn start_robotd_with(tag: &str) -> (Arc<Shared>, Api, PathBuf, Arc<tokio::sync::Notify>) {
    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr = listener.local_addr().unwrap();
    let reboot = Arc::new(tokio::sync::Notify::new());
    tokio::spawn(fake_esp(listener, reboot.clone()));
    let dir = std::env::temp_dir().join(format!("g5-e2e-{tag}-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).unwrap();
    // A private copy of robot.toml + route.toml, so params_save never touches the repo.
    std::fs::copy(repo().join("config/robot.toml"), dir.join("robot.toml")).unwrap();
    std::fs::copy(repo().join("config/route.toml"), dir.join("route.toml")).unwrap();
    std::fs::copy(
        repo().join("config/arm_model.json"),
        dir.join("arm_model.json"),
    )
    .unwrap();
    // The fake's ToF ranges are real distances (no protective film): allow ToF legs.
    let robot = std::fs::read_to_string(dir.join("robot.toml")).unwrap();
    std::fs::write(
        dir.join("robot.toml"),
        robot.replace("range_trusted = 0.0", "range_trusted = 1.0"),
    )
    .unwrap();
    let cfg = Config {
        link: format!("tcp:{addr}"),
        api_sock: dir.join("api.sock"),
        robot_toml: Some(dir.join("robot.toml")),
        run_dir: dir.join("runs"),
        heartbeat_ms: 50,
        ..Config::default()
    };
    let (sh, cmds) = Shared::new(cfg.clone());
    robotd::paramsync::load(&sh, cfg.robot_toml.as_deref());
    std::fs::create_dir_all(&cfg.run_dir).unwrap();
    *sh.recorder.lock().unwrap() = Some(robotd::recorder::Recorder::new(
        cfg.run_dir.clone(),
        Instant::now(),
    ));
    let (run_tx, run_rx) = tokio::sync::mpsc::channel(16);
    let _ = sh.run_tx.set(run_tx);
    tokio::spawn(robotd::runctl::run(sh.clone(), run_rx));
    tokio::spawn(robotd::recglue::task(sh.clone()));
    tokio::spawn(robotd::recglue::idle_task(sh.clone()));
    let l = robotd::api::bind(&cfg.api_sock).unwrap();
    tokio::spawn(robotd::api::serve(l, sh.clone()));
    tokio::spawn(robotd::link::supervise(sh.clone(), cmds));
    let s = UnixStream::connect(&cfg.api_sock).await.unwrap();
    let (r, w) = s.into_split();
    let mut api = Api {
        lines: BufReader::new(r).lines(),
        w,
    };
    api.send(json!({"t": "hello", "v": 2, "name": "e2e"})).await;
    let ack = api.wait("hello_ack", 2).await;
    assert_eq!(ack["v"], 2);
    (sh, api, dir, reboot)
}

async fn wait_params_ok(api: &mut Api) -> Value {
    for _ in 0..60 {
        let st = api.status().await;
        if st["params_ok"] == true {
            return st;
        }
        tokio::time::sleep(Duration::from_millis(100)).await;
    }
    panic!("params never acked: {}", api.status().await);
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn params_push_then_leg_and_drive() {
    let (sh, mut api, dir) = start_robotd("leg").await;
    let st = wait_params_ok(&mut api).await;
    assert_eq!(st["proto_ok"], true);
    assert_eq!(st["params_pending"], 0);
    // Paced push (audit H4): never more than 8 SetParams un-acked; a lost Ack is retried once.
    let inflight = MAX_PARAMS_IN_FLIGHT.load(std::sync::atomic::Ordering::Relaxed);
    assert!((1..=8).contains(&inflight), "in flight {inflight}");
    assert!(
        PARAM_RETRIES.load(std::sync::atomic::Ordering::Relaxed) >= 1,
        "lost Ack never retried"
    );
    // Every Param is in robot.toml, and nothing unknown sits in an ESP32 section.
    api.send(json!({"t": "params"})).await;
    let p = api.wait("params", 2).await;
    assert_eq!(p["esp_missing"], json!([]), "robot.toml lacks ESP32 keys");
    assert_eq!(
        p["esp_unknown"],
        json!([]),
        "robot.toml has keys the protocol does not know"
    );
    // A calibrated value from robot.toml (was a fixed 264.0 until robot day 2026-11-24 measured it).
    let track = p["values"]["drive.track_width_mm"].as_f64().unwrap_or(0.0);
    assert!((180.0..330.0).contains(&track), "track {track}");
    assert!(sh.esp_params().len() == g5_protocol::Param::COUNT);

    // A 300 mm straight leg ends Done near 300 mm.
    api.send(json!({"t": "leg", "id": 7, "kind": "straight", "stop": {"type": "distance", "mm": 300}, "speed_mm_s": 200, "timeout_ms": 8000, "max_dist_mm": 1000})).await;
    let q = api.wait("queued", 2).await;
    assert_eq!(q["id"], 7);
    let done = api.wait("leg_done", 10).await;
    assert_eq!(done["id"], 7);
    assert_eq!(done["result"], "Done", "{done}");
    let d = done["dist_mm"].as_i64().unwrap();
    assert!((250..=360).contains(&d), "dist {d}");
    // Reverse leg via the API (panel "back 150"): Done, dist_mm negative.
    api.send(json!({"t": "leg", "id": 8, "kind": "reverse", "mm": 120, "speed_mm_s": 100, "timeout_ms": 5000}))
        .await;
    assert_eq!(api.wait("queued", 2).await["id"], 8);
    let done = api.wait("leg_done", 8).await;
    assert_eq!(
        (done["id"].as_i64(), done["result"].as_str()),
        (Some(8), Some("Done")),
        "{done}"
    );
    let d = done["dist_mm"].as_i64().unwrap();
    assert!((-160..=-80).contains(&d), "reverse dist {d}");
    // ScanAim via the API (panel "scan aim"): reaches the ESP32 and ends Done (found) or
    // SensorLost (nothing in range), never Refused (range_trusted 1 in the test copy).
    api.send(json!({"t": "leg", "id": 9, "kind": "scan_aim", "half_width_deg": 5, "max_range_mm": 800, "speed_mm_s": 40}))
        .await;
    assert_eq!(api.wait("queued", 2).await["id"], 9);
    let done = api.wait("leg_done", 15).await;
    assert_eq!(done["id"], 9);
    assert!(
        matches!(done["result"].as_str(), Some("Done" | "SensorLost")),
        "{done}"
    );

    // Drive: accepted silently, and starts a free-drive recording by itself.
    api.send(json!({"t": "drive", "v_mm_s": 100, "w_dps": 0}))
        .await;
    let rec = api.wait("recording", 2).await;
    assert!(rec["dir"].as_str().unwrap().contains("manual"), "{rec}");
    assert!(sh.state().rec_auto);
    // Red light (fresh) clamps forward speed and pushes an interlock.
    api.send(json!({"t": "light", "seq": 1, "ts": 1.0, "state": "red", "conf": 0.9}))
        .await;
    api.send(json!({"t": "drive", "v_mm_s": 100, "w_dps": 10}))
        .await;
    let il = api.wait("interlock", 2).await;
    assert_eq!(il["what"], "red_light");
    // Interlock switch off: no clamp.
    api.send(json!({"t": "interlocks", "red_light": false}))
        .await;
    let s = api.wait("interlocks", 2).await;
    assert_eq!(s["red_light"], false);

    // Audit H2: with the interlock on, raw motors and API legs cannot drive forward on red.
    api.send(json!({"t": "interlocks", "red_light": true}))
        .await;
    api.wait("interlocks", 2).await;
    api.send(json!({"t": "light", "seq": 2, "ts": 2.0, "state": "red", "conf": 0.9}))
        .await;
    api.send(json!({"t": "motors", "left": 3000, "right": 3000}))
        .await;
    assert_eq!(
        api.wait("interlock", 2).await["what"],
        "motors forward clamped"
    );
    api.send(json!({"t": "leg", "kind": "straight", "stop": {"type": "distance", "mm": 100}}))
        .await;
    let e = api.wait("error", 2).await;
    assert!(e["msg"].as_str().unwrap().contains("red light"), "{e}");
    api.send(json!({"t": "leg", "kind": "turn", "turn_deg": 10.0, "timeout_ms": 2000}))
        .await;
    assert_eq!(
        api.wait("queued", 2).await["t"],
        "queued",
        "turns stay allowed on red"
    );
    api.send(json!({"t": "interlocks", "red_light": false}))
        .await;
    api.wait("interlocks", 2).await;

    // Audit H3: a value the ESP32 would refuse (BadArgument) is an error and never reaches the store.
    api.send(json!({"t": "param", "key": "limits.max_speed_mm_s", "value": 9000.0}))
        .await;
    let e = api.wait("error", 2).await;
    assert!(e["msg"].as_str().unwrap().contains("refused"), "{e}");
    // Audit M13: Pi-side values that would break every run start are refused at param time.
    api.send(json!({"t": "param", "key": "run.on_no_arm", "value": "xyz"}))
        .await;
    let e = api.wait("error", 2).await;
    assert!(e["msg"].as_str().unwrap().contains("refused"), "{e}");
    api.send(json!({"t": "param", "key": "run.max_run_s", "value": -5.0}))
        .await;
    assert_eq!(api.wait("error", 2).await["t"], "error");

    // Live param edit (ESP32 key) is echoed and applied on the device.
    api.send(json!({"t": "param", "key": "drive.track_width_mm", "value": 250.0}))
        .await;
    let pr = api.wait("param", 2).await;
    assert_eq!(
        (pr["key"].as_str(), pr["esp"].as_bool()),
        (Some("drive.track_width_mm"), Some(true))
    );
    // Pi-side array and bool keys work too.
    api.send(json!({"t": "param", "key": "camera.flip_h", "value": true}))
        .await;
    assert_eq!(api.wait("param", 2).await["value"], true);
    api.send(json!({"t": "param", "key": "arm.zero_deg", "value": [90, 90, 90, 90, 90, 5]}))
        .await;
    assert_eq!(api.wait("param", 2).await["key"], "arm.zero_deg");
    api.send(json!({"t": "param", "key": "drive.no_such_key", "value": 1.0}))
        .await;
    assert_eq!(api.wait("error", 2).await["t"], "error");
    api.send(json!({"t": "params_save"})).await;
    let saved = api.wait("params_saved", 2).await;
    assert!(saved["path"].as_str().unwrap().ends_with("robot.toml"));
    let text = std::fs::read_to_string(dir.join("robot.toml")).unwrap();
    assert!(text.contains("track_width_mm") && text.contains("250"));
    assert!(text.contains("| measure: P4"), "comments kept");
    assert!(
        !text.contains("9000") && !text.contains("xyz") && !text.contains("-5.0"),
        "refused values never saved"
    );
    assert!(text.contains("on_no_arm") && text.contains("\"skip\""));
    let _ = std::fs::remove_dir_all(&dir);
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn run_start_grab_refusal_and_recording() {
    let (_sh, mut api, dir) = start_robotd("run").await;
    wait_params_ok(&mut api).await;

    // Grab: the fake firmware has no arm -> clear refusal (a dry run too).
    api.send(json!({"t": "grab"})).await;
    let e = api.wait("error", 2).await;
    assert!(
        e["msg"].as_str().unwrap().contains("arm unavailable"),
        "{e}"
    );
    api.send(json!({"t": "grab", "dry": true})).await;
    let e = api.wait("error", 2).await;
    assert!(
        e["msg"].as_str().unwrap().contains("arm unavailable"),
        "{e}"
    );
    api.send(json!({"t": "grab", "dry": "yes"})).await;
    let e = api.wait("error", 2).await;
    assert!(
        e["msg"]
            .as_str()
            .unwrap()
            .contains("grab dry must be true or false"),
        "{e}"
    );

    // ToF film still on (tof.range_trusted 0): auto run refused with a clear message.
    api.send(json!({"t": "param", "key": "tof.range_trusted", "value": 0}))
        .await;
    api.wait("param", 2).await;
    api.send(json!({"t": "run", "cmd": "start", "mode": "auto"}))
        .await;
    let e = api.wait("error", 2).await;
    assert!(
        e["msg"].as_str().unwrap().contains("tof.range_trusted = 1"),
        "{e}"
    );
    api.send(json!({"t": "param", "key": "tof.range_trusted", "value": 1}))
        .await;
    api.wait("param", 2).await;

    // Audit H1: interlocks switched off by a driver are back on for an auto run.
    api.send(json!({"t": "interlocks", "red_light": false, "too_close": false}))
        .await;
    api.wait("interlocks", 2).await;

    // Auto run: starts, records, sends the first leg (in1), stops on request.
    api.send(json!({"t": "run", "cmd": "start", "mode": "auto", "label": "e2e"}))
        .await;
    let got = api
        .collect(&["run", "recording", "run_leg", "run_state"], 3)
        .await;
    assert_eq!(got["run"]["ok"], true, "{}", got["run"]);
    let run_dir = PathBuf::from(got["recording"]["dir"].as_str().unwrap());
    assert_eq!(got["recording"]["fps"], 3);
    assert_eq!(got["run_leg"]["name"], "in1");
    assert_eq!(got["run_state"]["mode"], "auto");
    let st = api.status().await;
    assert_eq!(st["interlocks"]["red_light"], true, "{st}");
    assert_eq!(st["interlocks"]["too_close"], true, "{st}");
    api.send(json!({"t": "run", "cmd": "stop"})).await;
    let got = api.collect(&["run_finished", "recording"], 3).await;
    assert_eq!(got["run_finished"]["result"], "stopped");
    assert!(got["recording"]["dir"].is_null());

    // Files: meta.json with the robot.toml copy, gzip events (the close runs off the main
    // thread now, so wait for it).
    let mut meta = Value::Null;
    for _ in 0..40 {
        meta = serde_json::from_str(&std::fs::read_to_string(run_dir.join("meta.json")).unwrap())
            .unwrap();
        if meta["result"] != "running" && run_dir.join("events.jsonl.gz").is_file() {
            break;
        }
        tokio::time::sleep(Duration::from_millis(50)).await;
    }
    assert_eq!(meta["result"], "stopped");
    assert!(meta["robot_toml"]["sha256"].as_str().unwrap().len() == 64);
    assert!(run_dir.join("events.jsonl.gz").is_file());
    api.send(json!({"t": "runs"})).await;
    let runs = api.wait("runs", 2).await;
    assert_eq!(runs["runs"].as_array().unwrap().len(), 1);

    // Free-drive recording.
    api.send(json!({"t": "record", "on": true, "label": "teleop"}))
        .await;
    assert_eq!(api.wait("record", 2).await["on"], true);
    api.send(json!({"t": "drive", "v_mm_s": 50, "w_dps": 0}))
        .await;
    tokio::time::sleep(Duration::from_millis(300)).await;
    api.send(json!({"t": "record", "on": false})).await;
    assert_eq!(api.wait("record", 2).await["on"], false);
    api.send(json!({"t": "runs"})).await;
    assert_eq!(
        api.wait("runs", 2).await["runs"].as_array().unwrap().len(),
        2
    );
    let _ = std::fs::remove_dir_all(&dir);
}

/// Route for the light test: in1 is a straight traffic-light leg toward the fake wall (2 m).
fn light_route(repo_route: &str) -> String {
    // Drop the real red-light leg flag (in5) and make in1 the light leg.
    let text = repo_route.replace("traffic_light = true\n", "");
    let start = text.find("[[inbound]]").unwrap();
    let end = start + 1 + text[start + 1..].find("[[inbound]]").unwrap();
    let in1 = "[[inbound]]\nid = \"in1\"\nkind = \"straight\"\nstop = { type = \"distance\", mm = 1200 }\nspeed_mm_s = 120\ntimeout_s = 15.0\nmax_dist_mm = 1500\nturn_after_deg = -90.0\ntraffic_light = true\n\n";
    format!("{}{}{}", &text[..start], in1, &text[end..])
}

/// Sends a light line every 100 ms with whatever state the watch holds.
async fn light_feeder(sock: PathBuf, state: tokio::sync::watch::Receiver<&'static str>) {
    let s = UnixStream::connect(&sock).await.unwrap();
    let (_r, mut w) = s.into_split();
    w.write_all(b"{\"t\":\"hello\",\"v\":2,\"name\":\"vision\"}\n")
        .await
        .unwrap();
    let mut seq = 0u64;
    loop {
        seq += 1;
        let st = *state.borrow();
        let line =
            json!({"t": "light", "seq": seq, "ts": seq as f64 * 0.1, "state": st, "conf": 0.9});
        if w.write_all(format!("{line}\n").as_bytes()).await.is_err() {
            return;
        }
        tokio::time::sleep(Duration::from_millis(100)).await;
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn red_light_aborts_light_leg_at_once() {
    let (sh, mut api, dir) = start_robotd("light").await;
    wait_params_ok(&mut api).await;
    let route = std::fs::read_to_string(dir.join("route.toml")).unwrap();
    std::fs::write(dir.join("route.toml"), light_route(&route)).unwrap();
    let (light_tx, light_rx) = tokio::sync::watch::channel("green");
    tokio::spawn(light_feeder(dir.join("api.sock"), light_rx));
    tokio::time::sleep(Duration::from_millis(250)).await;

    api.send(json!({"t": "run", "cmd": "start", "mode": "auto", "label": "light"}))
        .await;
    // Gyro calibration hold (~1.3 s), then the light leg goes out on a fresh green.
    let got = api.collect(&["vision", "run_leg"], 5).await;
    assert_eq!(got["vision"]["on"], true, "camera on for the run");
    assert_eq!(sh.state().mode, "find_light");
    assert_eq!(got["run_leg"]["name"], "in1", "{}", got["run_leg"]);
    tokio::time::sleep(Duration::from_millis(400)).await;
    light_tx.send("red").unwrap();
    let t_red = Instant::now();
    let done = api.wait("leg_done", 2).await;
    let react = t_red.elapsed();
    assert_eq!(done["result"], "Aborted", "{done}");
    // Feeder period (<= 100 ms) + link + device brake; the old 100 ms tick path added up to 100 more.
    assert!(react < Duration::from_millis(400), "abort took {react:?}");
    // The runner now holds at the light.
    let mut waiting = false;
    for _ in 0..20 {
        let st = api.wait("run_state", 2).await;
        if st["state"] == "waiting_light" {
            waiting = true;
            break;
        }
    }
    assert!(waiting, "never reported waiting_light");
    // Plain {"t":"stop"} (panel Stop button) ends the run too.
    api.send(json!({"t": "stop"})).await;
    let got = api.collect(&["run_finished", "mode", "vision"], 3).await;
    assert_eq!(got["mode"]["mode"], "idle");
    assert_eq!(got["run_finished"]["result"], "stopped");
    assert_eq!(got["vision"]["on"], false, "camera off again after the run");
    let _ = std::fs::remove_dir_all(&dir);
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn run_owner_panel_drop_and_esp_reset() {
    let (sh, mut api, dir, reboot) = start_robotd_with("owner").await;
    wait_params_ok(&mut api).await;
    api.send(json!({"t": "run", "cmd": "start", "mode": "auto", "label": "owner"}))
        .await;
    let got = api.collect(&["run", "run_leg"], 5).await;
    assert_eq!(got["run"]["ok"], true, "{}", got["run"]);
    let sock = dir.join("api.sock");

    // Panel audit L3: another client cannot drive (or send legs) during the auto run.
    let mut other = connect(&sock, "other-panel").await;
    other
        .send(json!({"t": "drive", "v_mm_s": 200, "w_dps": 0}))
        .await;
    let e = other.wait("error", 2).await;
    assert!(
        e["msg"].as_str().unwrap().contains("a run is active"),
        "{e}"
    );
    other
        .send(json!({"t": "leg", "kind": "turn", "turn_deg": 90.0}))
        .await;
    assert!(
        other.wait("error", 2).await["msg"]
            .as_str()
            .unwrap()
            .contains("a run is active")
    );

    // Run-logic audit H2: a client that never drove leaves: the run goes on (no Drive 0 sent).
    drop(other);
    tokio::time::sleep(Duration::from_millis(400)).await;
    let st = sh.state().run_state.clone();
    assert!(
        !matches!(st["state"].as_str(), Some("failed" | "done" | "idle")),
        "run ended by a client leaving: {st}"
    );

    // H1: the ESP32 resets mid-run -> the run pauses with the reason, no leg re-sent.
    reboot.notify_one();
    let mut paused = None;
    for _ in 0..30 {
        let s = api.wait("run_state", 3).await;
        if s["message"]
            .as_str()
            .is_some_and(|m| m.contains("ESP32 reset"))
        {
            paused = Some(s);
            break;
        }
    }
    let paused = paused.expect("run never paused on the ESP32 reset");
    assert_eq!(paused["state"], "paused", "{paused}");
    api.send(json!({"t": "stop"})).await;
    api.wait("run_finished", 3).await;
    let _ = std::fs::remove_dir_all(&dir);
}
