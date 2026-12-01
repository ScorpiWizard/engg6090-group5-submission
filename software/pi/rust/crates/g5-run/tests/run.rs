//! Scripted runs of the Runner with a fake ESP32 / vision.

use g5_run::*;

const SAMPLE: &str = r#"
schema = 1
name = "test"
[after_inbound]
turn_deg = 180.0
timeout_s = 6
[[inbound]]
id = "in1"
kind = "follow_wall"
side = "left"
setpoint_mm = 0
stop = { type = "distance", mm = 1360 }
speed_mm_s = 240
timeout_s = 12.0
max_dist_mm = 2100
turn_after_deg = -90
note = "ignored"
some_future_key = 5
[[inbound]]
id = "in5"
kind = "follow_wall"
side = "left"
stop = { type = "front_wall", mm = 290 }
speed_mm_s = 160
timeout_s = 8.0
traffic_light = true
turn_after_deg = -90.0
[[inbound]]
id = "in8"
kind = "straight"
stop = { type = "front_wall", mm = 450 }
speed_mm_s = 120
bottle = true
[[return]]
id = "rt1"
kind = "follow_wall"
side = "auto"
stop = { type = "side_open", side = "right", mm = 300 }
turn_after_deg = 90
[[return]]
id = "rt8"
kind = "turn"
turn_deg = 45
"#;

/// Test config: gyro calibration off (tests that want it turn it on), on_no_arm default (skip).
fn cfg(arm: bool) -> RobotCfg {
    let mut c = RobotCfg::default();
    c.arm.available = arm;
    // the scripted runs below use the legacy degree poses; model mode has its own tests
    c.arm.pose_source = PoseSource::Degrees;
    c.run.gyro_cal_ms = 0.0;
    // centred camera: bearings in these tests are axle bearings (offset tested separately)
    c.camera = CameraCfg {
        x_mm: 0.0,
        y_mm: 0.0,
        yaw_deg: 0.0,
    };
    c
}

fn cfg_fail_no_arm() -> RobotCfg {
    let mut c = cfg(false);
    c.run.on_no_arm = OnNoArm::Fail;
    c
}

fn route() -> Route {
    Route::from_toml_str(SAMPLE).unwrap()
}

struct Sim {
    r: Runner,
    now: f64,
    events: Vec<String>,
    sent: Vec<LegCmd>,
    states: Vec<RunStatus>,
    logs: Vec<String>,
    pending: Option<u16>,
    finished: Option<RunResult>,
}

impl Sim {
    fn new(c: RobotCfg) -> Sim {
        Sim {
            r: Runner::new(&route(), c),
            now: 100.0,
            events: vec![],
            sent: vec![],
            states: vec![],
            logs: vec![],
            pending: None,
            finished: None,
        }
    }
    fn feed(&mut self, outs: Vec<Out>) {
        for o in outs {
            match o {
                Out::SendLeg(c) => {
                    self.events.push(c.name.clone());
                    self.pending = Some(c.id);
                    self.sent.push(c);
                }
                Out::AbortLeg => self.events.push("ABORT".into()),
                Out::StopAll => self.events.push("STOP".into()),
                Out::ArmPose { .. } => self.events.push("POSE".into()),
                Out::State(s) => self.states.push(s),
                Out::Log { text, .. } => self.logs.push(text),
                Out::Finished { result } => self.finished = Some(result),
                Out::GyroCalibrate { ms } => self.events.push(format!("GYRO{ms}")),
                Out::ZeroHeading => self.events.push("ZERO".into()),
            }
        }
    }
    /// Starts the run. The run-start arm tuck (M5) is checked in w7_tuck_at_start; it is
    /// dropped from `events` here so the sequences below stay about the legs.
    fn start(&mut self, m: Mode) {
        let o = self.r.start(m, self.now);
        self.feed(o);
        if self.events.first().is_some_and(|e| e == "POSE") {
            self.events.remove(0);
        }
    }
    fn input(&mut self, i: In) {
        let o = self.r.on(self.now, i);
        self.feed(o);
    }
    fn tick(&mut self, dt: f64) {
        self.now += dt;
        self.input(In::Tick);
    }
    fn green(&mut self) {
        self.input(In::Light {
            state: LightState::Green,
            age_ms: 50,
        });
    }
    fn red(&mut self) {
        self.input(In::Light {
            state: LightState::Red,
            age_ms: 50,
        });
    }
    /// LegDone(Done) and then a fresh green (a reading older than light_fresh_ms is unknown).
    fn done_green(&mut self) {
        self.done(LegResult::Done);
        self.green();
    }
    fn done(&mut self, result: LegResult) {
        let id = self.pending.take().expect("a leg in flight");
        self.now += 1.0;
        self.input(In::LegDone {
            id,
            result,
            dist_mm: 500,
            yaw_deg: 0.0,
            ms: 1000,
        });
    }
    fn last(&self) -> &RunStatus {
        self.states.last().unwrap()
    }
    /// Answer every leg with Done, keep the light green, tick through waits.
    fn run_to_end(&mut self, max: usize) {
        for _ in 0..max {
            if self.finished.is_some() {
                return;
            }
            if self.pending.is_some() {
                self.done(LegResult::Done);
            } else {
                self.now += 0.5;
                self.green();
            }
        }
        panic!("run did not finish; events {:?}", self.events);
    }
}

#[test]
fn parse_sample_route() {
    let r = route();
    assert_eq!(r.name, "test");
    assert_eq!(r.inbound.len(), 3);
    assert_eq!(r.ret.len(), 2);
    assert_eq!(r.after_inbound.turn_deg, 180.0);
    let in1 = &r.inbound[0];
    assert_eq!(
        in1.kind,
        LegKind::FollowWall {
            side: WallSide::Left,
            setpoint_mm: 0,
            stop: Stop::Distance { mm: 1360 }
        }
    );
    assert_eq!(in1.speed_mm_s, Some(240));
    assert_eq!(in1.max_dist_mm, 2100);
    assert_eq!(in1.turn_after_deg, Some(-90.0));
    assert!(r.inbound[1].traffic_light);
    assert!(r.inbound[2].bottle);
    assert_eq!(
        r.ret[0].kind,
        LegKind::FollowWall {
            side: WallSide::Auto,
            setpoint_mm: 0,
            stop: Stop::SideOpen {
                side: WallSide::Right,
                min_mm: 300
            }
        }
    );
    assert_eq!(r.ret[1].kind, LegKind::Turn { deg: 45.0 });
}

#[test]
fn real_config_files_parse_and_drive() {
    // config/ lives in robot-sw/, four levels above this crate
    let base = concat!(env!("CARGO_MANIFEST_DIR"), "/../../../../config/");
    let route_p = format!("{base}route.toml");
    let robot_p = format!("{base}robot.toml");
    let rt = std::fs::read_to_string(&route_p).unwrap_or_else(|e| panic!("{route_p}: {e}"));
    let rb = std::fs::read_to_string(&robot_p).unwrap_or_else(|e| panic!("{robot_p}: {e}"));
    let r = Route::from_toml_str(&rt).unwrap_or_else(|e| panic!("{route_p}: {e}"));
    // robot.toml also has [leg], [drive], [tof.*] ... for the ESP32: ignored here
    let mut c = RobotCfg::from_toml_str(&rb).unwrap_or_else(|e| panic!("{robot_p}: {e}"));
    // drift guard: every pose name in robot.toml [arm] resolves in config/arm_model.json, no
    // pose refused, dry run = real grab in pulses and timing, claw_y_mm = the model's bottle
    let model_p = format!("{base}arm_model.json");
    let model = std::fs::read_to_string(&model_p).unwrap_or_else(|e| panic!("{model_p}: {e}"));
    let warns = c.attach_arm_model(Some(&model));
    assert!(warns.is_empty(), "{model_p} vs robot.toml [arm]: {warns:?}");
    // the dry run rehearses pre-grab + grab (drive-in mode)
    assert_eq!(
        c.arm.dry_macro().unwrap().len(),
        c.arm.pregrab_sequence.len() + c.arm.grab_sequence.len()
    );
    assert_eq!(r.inbound.len(), 8);
    assert_eq!(r.inbound.iter().filter(|l| l.traffic_light).count(), 1);
    assert!(r.inbound.last().unwrap().bottle);
    let plan = r.expand(&c.run);
    assert!(
        plan.inbound
            .iter()
            .any(|l| l.cmd.name == "in5" && l.traffic_light)
    );
    assert_eq!(c.arm.grab_macro().unwrap().len(), c.arm.grab_sequence.len());

    // a scripted auto run over the real route reaches done with the right order
    c.arm.available = true;
    let gyro = c.run.gyro_cal_ms;
    let mut want: Vec<String> = vec![];
    if gyro > 0.0 {
        want.push(format!("GYRO{}", gyro.round() as u16));
        want.push("ZERO".into());
    }
    want.extend(plan.inbound.iter().map(|l| l.cmd.name.clone()));
    if gyro > 0.0 {
        want.push(format!("GYRO{}", gyro.round() as u16));
    }
    want.push("approach.scan".into());
    want.push("approach".into());
    let drive_in = c.drive_in();
    if drive_in && c.bottle.centre_scan {
        want.push("approach.centre".into());
    }
    if drive_in {
        want.extend(std::iter::repeat_n(
            "POSE".to_string(),
            c.arm.pregrab_sequence.len(),
        ));
        want.push("drive_in".into());
    }
    want.extend(std::iter::repeat_n(
        "POSE".to_string(),
        c.arm.grab_sequence.len(),
    ));
    want.push("approach.back".into());
    want.push("after_inbound".into());
    want.extend(plan.ret.iter().map(|l| l.cmd.name.clone()));
    // [arm] deposit_at_finish: the floor set-down at the finish (bottle held)
    if c.arm.deposit_at_finish {
        want.extend(std::iter::repeat_n(
            "POSE".to_string(),
            c.arm.floor_release_sequence.len(),
        ));
    }
    let mut s = Sim {
        r: Runner::new(&r, c),
        now: 100.0,
        events: vec![],
        sent: vec![],
        states: vec![],
        logs: vec![],
        pending: None,
        finished: None,
    };
    s.input(In::ServosOn(true));
    s.green();
    s.start(Mode::Auto);
    // the front ToF loses the target: the approach and the drive-in end on the encoders
    for _ in 0..500 {
        if s.finished.is_some() {
            break;
        }
        match s.sent.last().filter(|_| s.pending.is_some()).cloned() {
            Some(l) if drive_in && l.name == "approach" => {
                s.leg(LegResult::MaxDistance, l.max_dist_mm as i32)
            }
            Some(l) if l.name == "drive_in" => s.leg(LegResult::MaxDistance, l.max_dist_mm as i32),
            Some(_) => s.done(LegResult::Done),
            None => {
                s.now += 0.5;
                s.green();
            }
        }
    }
    assert_eq!(s.finished, Some(RunResult::Done), "{:?}", s.logs);
    assert_eq!(s.events, want);
}

fn err_of(toml: &str) -> String {
    Route::from_toml_str(toml).unwrap_err().0
}

#[test]
fn validation_errors() {
    let leg = |extra: &str| format!("[[inbound]]\nid = \"a\"\nkind = \"straight\"\n{extra}\n");
    // duplicate id, also against a generated .turn name
    let e = err_of(&format!("{}{}", leg(""), leg("")));
    assert!(e.contains("\"a\" is used twice"), "{e}");
    let e = err_of(&format!(
        "{}[[inbound]]\nid = \"a.turn\"\nkind = \"straight\"\n",
        leg("turn_after_deg = 90")
    ));
    assert!(e.contains("a.turn"), "{e}");
    // two light legs, light on return, bottle not last
    let e = err_of(
        "[[inbound]]\nid=\"a\"\nkind=\"straight\"\ntraffic_light=true\nbottle=true\n[[inbound]]\nid=\"b\"\nkind=\"straight\"\ntraffic_light=true\n[[return]]\nid=\"r\"\nkind=\"straight\"\ntraffic_light=true\n",
    );
    assert!(
        e.contains("only one inbound leg may have traffic_light"),
        "{e}"
    );
    assert!(
        e.contains("return leg r: traffic_light is inbound only"),
        "{e}"
    );
    assert!(
        e.contains("bottle leg a must be the last inbound leg"),
        "{e}"
    );
    // kind / field consistency
    let e = err_of("[[inbound]]\nid=\"t\"\nkind=\"turn\"\n");
    assert!(e.contains("inbound[0] (t): turn leg needs turn_deg"), "{e}");
    let e = err_of(&leg("side = \"left\"\nturn_deg = 90"));
    assert!(e.contains("side = \"left\" is only for follow_wall"), "{e}");
    assert!(e.contains("turn_deg is only for turn legs"), "{e}");
    let e = err_of("[[inbound]]\nid=\"x\"\nkind=\"drive\"\n");
    assert!(
        e.contains("kind must be follow_wall, straight or turn"),
        "{e}"
    );
    let e = err_of(&leg("stop = { type = \"wall\", mm = 3 }"));
    assert!(e.contains("stop type must be"), "{e}");
    let e = err_of(&leg("stop = { type = \"distance\" }"));
    assert!(e.contains("needs mm"), "{e}");
    let e = err_of(&leg("stop = { type = \"side_open\", side = \"both\" }"));
    assert!(e.contains("side_open needs side"), "{e}");
    // ranges
    let e = err_of(&leg(
        "speed_mm_s = 5000\ntimeout_s = 0\nmax_dist_mm = 70000",
    ));
    assert!(e.contains("speed_mm_s 5000"), "{e}");
    assert!(e.contains("timeout_s 0"), "{e}");
    assert!(e.contains("max_dist_mm 70000"), "{e}");
    // schema, empty
    let e = err_of(&format!("schema = 2\n{}", leg("")));
    assert!(e.contains("schema = 2"), "{e}");
    assert!(err_of("name = \"x\"\n").contains("no [[inbound]]"));
    // bad TOML type
    assert!(err_of("[[inbound]]\nid = 3\n").starts_with("route.toml:"));
}

#[test]
fn turn_after_expansion() {
    let run = RunCfg {
        turn_timeout_s: 3.5,
        turn_speed_dps: 80.0,
        ..Default::default()
    };
    let p = route().expand(&run);
    let names: Vec<&str> = p.inbound.iter().map(|l| l.cmd.name.as_str()).collect();
    assert_eq!(names, ["in1", "in1.turn", "in5", "in5.turn", "in8"]);
    let t = &p.inbound[1].cmd;
    assert_eq!(t.kind, LegKind::Turn { deg: -90.0 });
    assert_eq!(t.timeout_ms, 3500);
    assert_eq!(t.speed_mm_s, 80);
    assert!(p.inbound[2].traffic_light && !p.inbound[3].traffic_light);
    assert_eq!(p.inbound[0].cmd.timeout_ms, 12000);
    assert_eq!(p.after_inbound.cmd.kind, LegKind::Turn { deg: 180.0 });
    assert_eq!(p.after_inbound.cmd.timeout_ms, 6000);
    let rn: Vec<&str> = p.ret.iter().map(|l| l.cmd.name.as_str()).collect();
    assert_eq!(rn, ["rt1", "rt1.turn", "rt8"]);
    // explicit turn leg without speed uses the turn rate; defaults for the rest
    assert_eq!(p.ret[2].cmd.speed_mm_s, 80);
    assert_eq!(p.ret[0].cmd.speed_mm_s, 200);
    assert_eq!(p.ret[0].cmd.timeout_ms, 10000);
}

#[test]
fn full_auto_run() {
    let mut s = Sim::new(cfg(true));
    s.green();
    s.start(Mode::Auto);
    assert_eq!(s.last().state, RunState::Running);
    assert_eq!(s.last().leg.as_deref(), Some("in1"));
    s.run_to_end(200);
    assert_eq!(s.finished, Some(RunResult::Done));
    let order: Vec<&str> = s.events.iter().map(|e| e.as_str()).collect();
    assert_eq!(
        order,
        [
            "in1",
            "in1.turn",
            "in5",
            "in5.turn",
            "in8",
            "approach.scan",
            "approach",
            "POSE",
            "POSE",
            "POSE",
            "POSE",
            "POSE",
            "POSE",
            "approach.back",
            "after_inbound",
            "rt1",
            "rt1.turn",
            "rt8"
        ]
    );
    // wire ids unique, 1..
    let ids: Vec<u16> = s.sent.iter().map(|c| c.id).collect();
    assert_eq!(ids, (1..=ids.len() as u16).collect::<Vec<_>>());
    // approach leg = straight to the grab distance
    let ap = s.sent.iter().find(|c| c.name == "approach").unwrap();
    assert_eq!(
        ap.kind,
        LegKind::Straight {
            stop: Stop::Object { mm: 15 }
        }
    );
    assert_eq!(ap.speed_mm_s, 100);
    let j = serde_json::to_value(ap).unwrap();
    assert_eq!(j["kind"]["stop"]["type"], "object");
    assert_eq!(j["kind"]["stop"]["mm"], 15);
    assert!(s.logs.iter().any(|l| l.contains("no fresh vision")));
    // state sequence passes through each phase
    let st: Vec<RunState> = s.states.iter().map(|x| x.state).collect();
    for want in [
        RunState::Running,
        RunState::ApproachBottle,
        RunState::Grabbing,
        RunState::Returning,
        RunState::Done,
    ] {
        assert!(st.contains(&want), "{want:?} missing in {st:?}");
    }
    assert_eq!(s.last().leg_index, s.last().legs_total);
    assert_eq!(s.last().red_wait_s, 0.0);
    // the grab waited the step times: sum(step_ms) = 4.6 s at least between the first pose and after_inbound
    let json = serde_json::to_string(s.last()).unwrap();
    assert!(
        json.contains("\"state\":\"done\"") && json.contains("\"mode\":\"auto\""),
        "{json}"
    );
}

#[test]
fn auto_run_with_vision_turns_to_bearing() {
    let mut s = Sim::new(cfg(true));
    s.green();
    s.start(Mode::Auto);
    for _ in 0..5 {
        s.done_green(); // in1 .. in8
    }
    assert_eq!(s.events.last().unwrap(), "approach.scan");
    s.done_green();
    assert_eq!(s.events.last().unwrap(), "approach");

    // second run: bottle seen before in8 ends (Sim::done adds 1 s, so allow 2 s old readings)
    let mut c = cfg(true);
    c.run.bottle_window_s = 2.0;
    let mut s = Sim::new(c.clone());
    s.green();
    s.start(Mode::Auto);
    for _ in 0..4 {
        s.done_green();
    }
    s.input(In::Bottle {
        found: true,
        bearing_deg: Some(12.5),
        dist_mm: None,
        age_ms: 100,
        clipped: false,
    });
    s.done(LegResult::Done); // in8
    assert_eq!(s.events.last().unwrap(), "approach.turn");
    assert_eq!(s.sent.last().unwrap().kind, LegKind::Turn { deg: 12.5 });
    s.done(LegResult::Done);
    assert_eq!(
        s.events.last().unwrap(),
        "approach",
        "scan_mode retry: camera aim first"
    );
    assert!(s.logs.iter().any(|l| l.contains("bottle approach: vision")));

    // a too-wide bearing falls back to the front ToF
    let mut s = Sim::new(c);
    s.green();
    s.start(Mode::Auto);
    for _ in 0..4 {
        s.done_green();
    }
    s.input(In::Bottle {
        found: true,
        bearing_deg: Some(45.0),
        dist_mm: None,
        age_ms: 100,
        clipped: false,
    });
    s.done(LegResult::Done);
    assert_eq!(s.events.last().unwrap(), "approach.scan");
    assert!(s.logs.iter().any(|l| l.contains("beyond max")));
}

#[test]
fn red_light_before_light_leg() {
    let mut s = Sim::new(cfg(true));
    s.start(Mode::Auto);
    s.done(LegResult::Done); // in1
    s.done(LegResult::Done); // in1.turn -> in5 gated (no reading yet)
    s.red();
    assert_eq!(s.last().state, RunState::WaitingLight);
    assert_eq!(
        s.last().message.as_deref(),
        Some("red light: waiting for green")
    );
    assert_eq!(s.events, ["in1", "in1.turn"]);
    let before = s.r.status(s.now).elapsed_s;
    for _ in 0..10 {
        s.now += 1.0;
        s.red();
    }
    assert_eq!(s.events.len(), 2, "no leg while red");
    let st = s.r.status(s.now);
    assert!(
        (st.elapsed_s - before).abs() < 1e-9,
        "elapsed frozen during red"
    );
    assert!((st.red_wait_s - 10.0).abs() < 1e-9);
    s.now += 2.0;
    s.green();
    assert_eq!(s.events.last().unwrap(), "in5");
    let st = s.r.status(s.now);
    assert!((st.red_wait_s - 12.0).abs() < 1e-9, "{}", st.red_wait_s);
    assert!((st.elapsed_s - before).abs() < 1e-9);
    assert_eq!(s.last().state, RunState::Running);
}

#[test]
fn red_light_during_light_leg() {
    let mut s = Sim::new(cfg(true));
    s.green();
    s.start(Mode::Auto);
    s.done(LegResult::Done);
    s.done_green(); // in5 sent
    let first_id = s.pending.unwrap();
    assert_eq!(s.events.last().unwrap(), "in5");
    s.now += 0.5;
    s.red();
    assert_eq!(s.events.last().unwrap(), "ABORT");
    assert_eq!(s.last().state, RunState::WaitingLight);
    s.done(LegResult::Aborted); // the ESP32 confirms the abort (now += 1)
    assert!(s.finished.is_none());
    s.now += 3.0;
    s.red();
    assert_eq!(s.events.last().unwrap(), "ABORT", "still waiting");
    s.now += 1.0;
    s.green();
    assert_eq!(s.events.last().unwrap(), "in5", "same leg re-sent");
    assert_ne!(s.pending.unwrap(), first_id, "new wire id");
    let st = s.r.status(s.now);
    assert!((st.red_wait_s - 5.0).abs() < 1e-9, "{}", st.red_wait_s);
    // the gate covers the START of in5.turn only; a red once it runs is ignored
    s.done_green(); // in5 -> in5.turn
    assert_eq!(s.events.last().unwrap(), "in5.turn");
    s.red();
    assert_eq!(
        s.events.last().unwrap(),
        "in5.turn",
        "no abort once the turn runs"
    );
    s.done(LegResult::Done);
    assert_eq!(s.events.last().unwrap(), "in8");
    s.red();
    assert_eq!(
        s.events.last().unwrap(),
        "in8",
        "light ignored after in5.turn"
    );
}

#[test]
fn unknown_light_waits_then_goes_only_if_allowed() {
    // go_if_light_unknown = false: keeps waiting
    let mut s = Sim::new(cfg(true));
    s.start(Mode::Auto);
    s.done(LegResult::Done);
    s.done(LegResult::Done);
    for _ in 0..20 {
        s.tick(1.0);
    }
    assert_eq!(s.events.last().unwrap(), "in1.turn");
    assert_eq!(s.last().state, RunState::WaitingLight);
    assert_eq!(
        s.r.status(s.now).red_wait_s,
        0.0,
        "unknown wait is not red wait"
    );
    // true: goes after light_unknown_wait_s
    let mut c = cfg(true);
    c.run.go_if_light_unknown = true;
    let mut s = Sim::new(c);
    s.start(Mode::Auto);
    s.done(LegResult::Done);
    s.done(LegResult::Done);
    s.tick(2.0);
    assert_eq!(s.events.last().unwrap(), "in1.turn");
    s.tick(1.5);
    assert_eq!(s.events.last().unwrap(), "in5");
}

#[test]
fn retry_once_then_fail() {
    let mut s = Sim::new(cfg(true));
    s.green();
    s.start(Mode::Auto);
    s.done(LegResult::Timeout);
    assert_eq!(s.events, ["in1", "in1"]);
    assert_eq!(s.sent[1].speed_mm_s, 144); // 240 * 0.6
    assert_ne!(s.sent[0].id, s.sent[1].id);
    s.done(LegResult::Stalled);
    assert_eq!(s.events.last().unwrap(), "STOP");
    assert_eq!(
        s.finished,
        Some(RunResult::Failed("leg in1 failed twice: Stalled".into()))
    );
    assert_eq!(s.last().state, RunState::Failed);
    // a later leg gets its own retry
    let mut s = Sim::new(cfg(true));
    s.start(Mode::Auto);
    s.done(LegResult::MaxDistance);
    s.done(LegResult::Done);
    s.done(LegResult::SensorLost);
    assert_eq!(s.events, ["in1", "in1", "in1.turn", "in1.turn"]);
    assert!(s.finished.is_none());
    // TooClose is never retried
    let mut s = Sim::new(cfg(true));
    s.start(Mode::Auto);
    s.done(LegResult::TooClose);
    assert_eq!(
        s.finished,
        Some(RunResult::Failed(
            "leg in1 ended TooClose (not retried)".into()
        ))
    );
}

#[test]
fn refused_and_foreign_abort() {
    let mut s = Sim::new(cfg(true));
    s.start(Mode::Auto);
    s.done(LegResult::Refused);
    assert_eq!(
        s.finished,
        Some(RunResult::Failed("leg in1 refused by the ESP32".into()))
    );
    let mut s = Sim::new(cfg(true));
    s.start(Mode::Auto);
    s.done(LegResult::Aborted);
    assert_eq!(s.finished, Some(RunResult::Stopped));
    assert!(s.events.contains(&"STOP".to_string()));
}

#[test]
fn arm_unavailable_fails_clearly() {
    let mut s = Sim::new(cfg_fail_no_arm());
    s.green();
    s.start(Mode::Auto);
    for _ in 0..5 {
        s.done_green();
    }
    assert_eq!(
        s.finished,
        Some(RunResult::Failed(
            "arm unavailable: servo driver (PCA9685) not detected".into()
        ))
    );
    assert!(
        !s.events.contains(&"approach".to_string()),
        "does not drive to the bottle"
    );
    // robotd reporting the arm present fixes it
    let mut s = Sim::new(cfg_fail_no_arm());
    s.input(In::ArmAvailable(true)); // readings are kept between runs
    s.green();
    s.start(Mode::Auto);
    s.run_to_end(200);
    assert_eq!(s.finished, Some(RunResult::Done));
}

#[test]
fn assisted_waits_for_next() {
    let mut s = Sim::new(cfg(true));
    s.green();
    s.start(Mode::Assisted);
    assert!(s.events.is_empty());
    assert_eq!(s.last().state, RunState::Paused);
    assert_eq!(s.last().message.as_deref(), Some("press Next: in1"));
    s.tick(5.0);
    assert!(s.events.is_empty());
    s.input(In::Cmd(Command::Next));
    assert_eq!(s.events, ["in1"]);
    assert_eq!(s.last().state, RunState::Running);
    s.done(LegResult::Done);
    assert_eq!(s.events.len(), 1);
    assert_eq!(s.last().message.as_deref(), Some("press Next: in1.turn"));
    // retries need no Next
    s.input(In::Cmd(Command::Next));
    s.done(LegResult::Timeout);
    assert_eq!(s.events, ["in1", "in1.turn", "in1.turn"]);
    // drive to the bottle: Next before each leg
    for _ in 0..3 {
        s.done(LegResult::Done);
        s.green();
        s.input(In::Cmd(Command::Next));
    }
    s.done(LegResult::Done); // in8 done -> waits before approach
    assert_eq!(
        s.last().message.as_deref(),
        Some("press Next: approach.turn")
    );
    s.input(In::Cmd(Command::Grab)); // Grab counts as Next here
    assert_eq!(
        s.events.last().unwrap(),
        "approach.scan",
        "scan needs no Next"
    );
    s.done(LegResult::Done);
    assert_eq!(s.events.last().unwrap(), "approach");
    s.done(LegResult::Done);
    assert_eq!(s.last().message.as_deref(), Some("press Next: grab"));
    s.input(In::Cmd(Command::Next));
    assert_eq!(s.events.last().unwrap(), "POSE");
    // without assisted_confirm it is plain auto
    let mut c = cfg(true);
    c.run.assisted_confirm = false;
    let mut s = Sim::new(c);
    s.green();
    s.start(Mode::Assisted);
    assert_eq!(s.events, ["in1"]);
}

#[test]
fn assisted_arm_unavailable_waits_and_next_skips_grab() {
    let mut s = Sim::new(cfg_fail_no_arm());
    s.green();
    s.start(Mode::Assisted);
    for _ in 0..5 {
        s.input(In::Cmd(Command::Next));
        s.green();
        s.done(LegResult::Done);
    }
    s.input(In::Cmd(Command::Next)); // confirm the approach
    assert!(s.finished.is_none());
    assert_eq!(s.last().state, RunState::Paused);
    assert!(
        s.last()
            .message
            .as_deref()
            .unwrap()
            .starts_with("arm unavailable"),
        "{:?}",
        s.last().message
    );
    s.input(In::Cmd(Command::Next)); // skip the grab
    assert_eq!(
        s.events.last().unwrap(),
        "approach.back",
        "front unknown: back off first"
    );
    s.done(LegResult::Done);
    s.input(In::Cmd(Command::Next));
    assert_eq!(s.events.last().unwrap(), "after_inbound");
}

#[test]
fn manual_grab() {
    let mut s = Sim::new(cfg(true));
    s.start(Mode::Manual);
    assert_eq!(s.last().state, RunState::Idle);
    s.tick(10.0);
    assert!(s.events.is_empty());
    s.input(In::Bottle {
        found: true,
        bearing_deg: Some(-8.0),
        dist_mm: None,
        age_ms: 0,
        clipped: false,
    });
    s.input(In::Cmd(Command::Grab));
    assert_eq!(s.events, ["approach.turn"]);
    assert_eq!(s.last().state, RunState::ApproachBottle);
    s.done(LegResult::Done);
    s.done(LegResult::Done);
    for _ in 0..20 {
        s.tick(0.5);
    }
    assert_eq!(s.events.iter().filter(|e| *e == "POSE").count(), 6);
    assert_eq!(s.last().state, RunState::Idle);
    assert_eq!(s.last().message.as_deref(), Some("grab done"));
    assert!(s.finished.is_none());
    s.tick(1000.0); // no run time limit in manual
    assert!(s.finished.is_none());
    s.input(In::Cmd(Command::Stop));
    assert_eq!(s.finished, Some(RunResult::Stopped));

    // arm unavailable: error + message, run goes on
    let mut s = Sim::new(cfg(false));
    s.start(Mode::Manual);
    s.input(In::Cmd(Command::Grab));
    assert!(s.events.is_empty());
    assert!(s.finished.is_none());
    assert_eq!(s.last().state, RunState::Idle);
    assert_eq!(
        s.last().message.as_deref(),
        Some("arm unavailable: servo driver (PCA9685) not detected")
    );
    assert!(
        s.logs
            .iter()
            .any(|l| l.starts_with("Grab refused: arm unavailable"))
    );
}

#[test]
fn run_time_limit() {
    let mut c = cfg(true);
    c.run.max_run_s = 30.0;
    let mut s = Sim::new(c);
    s.start(Mode::Auto);
    s.done(LegResult::Done);
    s.done(LegResult::Done); // at the light leg
    s.red();
    for _ in 0..60 {
        s.now += 1.0;
        s.red();
    }
    assert!(s.finished.is_none(), "red wait does not count");
    s.green();
    for _ in 0..40 {
        s.tick(1.0);
    }
    assert_eq!(s.events.last().unwrap(), "STOP");
    match &s.finished {
        Some(RunResult::Failed(m)) => assert!(m.starts_with("run time limit"), "{m}"),
        other => panic!("{other:?}"),
    }
}

#[test]
fn stale_leg_done_ignored() {
    let mut s = Sim::new(cfg(true));
    s.start(Mode::Auto);
    let id = s.pending.unwrap();
    s.input(In::LegDone {
        id: id + 7,
        result: LegResult::Done,
        dist_mm: 0,
        yaw_deg: 0.0,
        ms: 0,
    });
    assert_eq!(s.events, ["in1"]);
    assert!(s.logs.iter().any(|l| l.contains("stale")));
    s.done(LegResult::Done);
    // a late duplicate of the finished leg is stale too
    s.input(In::LegDone {
        id,
        result: LegResult::Timeout,
        dist_mm: 0,
        yaw_deg: 0.0,
        ms: 0,
    });
    assert_eq!(s.events, ["in1", "in1.turn"]);
}

#[test]
fn watchdog_aborts_and_retries() {
    let mut s = Sim::new(cfg(true));
    s.start(Mode::Auto); // in1 timeout 12 s
    s.tick(13.0);
    assert_eq!(s.events, ["in1"]);
    s.tick(1.5); // 14.5 > 12 + 2
    assert_eq!(s.events, ["in1", "ABORT", "in1"]);
    assert!(s.logs.iter().any(|l| l.contains("runner watchdog")));
}

#[test]
fn pause_resume_and_stop() {
    let mut s = Sim::new(cfg(true));
    s.start(Mode::Auto);
    s.input(In::Cmd(Command::Pause));
    assert_eq!(s.events, ["in1", "ABORT"]);
    assert_eq!(s.last().state, RunState::Paused);
    s.done(LegResult::Aborted);
    assert!(s.finished.is_none());
    s.tick(60.0); // no watchdog while paused
    s.input(In::Cmd(Command::Resume));
    assert_eq!(s.events, ["in1", "ABORT", "in1"]);
    assert_eq!(s.last().state, RunState::Running);
    // link lost: paused, a late Done still counts
    s.input(In::LinkLost);
    assert_eq!(s.last().state, RunState::Paused);
    assert!(s.last().message.as_deref().unwrap().contains("link lost"));
    s.done(LegResult::Done);
    s.input(In::Cmd(Command::Resume));
    assert_eq!(s.events.last().unwrap(), "in1.turn");
    s.input(In::Cmd(Command::Stop));
    assert_eq!(s.events.last().unwrap(), "STOP");
    assert_eq!(s.finished, Some(RunResult::Stopped));
    // ignored after the end
    assert!(s.r.on(s.now, In::Tick).is_empty());
}

#[test]
fn run_status_json_shape() {
    let mut s = Sim::new(cfg(true));
    s.start(Mode::Assisted);
    let v: serde_json::Value = serde_json::to_value(s.last()).unwrap();
    assert_eq!(v["state"], "paused");
    assert_eq!(v["mode"], "assisted");
    assert_eq!(v["leg"], "in1");
    assert_eq!(v["leg_index"], 0);
    assert_eq!(v["legs_total"], 14);
    assert_eq!(v["message"], "press Next: in1");
    let c = serde_json::to_value(&s.r.plan().inbound[0].cmd).unwrap();
    assert_eq!(c["kind"]["kind"], "follow_wall");
    assert_eq!(c["kind"]["stop"]["type"], "distance");
}

#[test]
fn elapsed_excludes_pause_and_next_waits() {
    let mut c = cfg(true);
    c.run.max_run_s = 10_000.0; // the limit is on scored_s now (M5)
    let mut s = Sim::new(c.clone());
    s.start(Mode::Auto);
    s.tick(4.0);
    s.input(In::Cmd(Command::Pause));
    s.done(LegResult::Aborted); // +1 s, paused
    for _ in 0..100 {
        s.tick(1.0); // 100 s paused: no run limit
    }
    assert!(s.finished.is_none());
    let st = s.r.status(s.now);
    assert!((st.elapsed_s - 4.0).abs() < 1e-9, "{}", st.elapsed_s);
    s.input(In::Cmd(Command::Resume));
    s.tick(2.0);
    assert!((s.r.status(s.now).elapsed_s - 6.0).abs() < 1e-9);
    // link lost counts as paused too
    s.input(In::LinkLost);
    s.tick(50.0);
    assert!((s.r.status(s.now).elapsed_s - 6.0).abs() < 1e-9);
    assert!(s.finished.is_none());

    // pause while waiting at a red light: the overlap counts once
    let mut s = Sim::new(c.clone());
    s.start(Mode::Auto);
    s.done(LegResult::Done);
    s.done(LegResult::Done); // 2 s driving, at the light leg (no reading yet)
    s.red();
    s.tick(3.0);
    s.input(In::Cmd(Command::Pause));
    s.tick(5.0);
    s.input(In::Cmd(Command::Resume));
    s.tick(1.0);
    s.green();
    let st = s.r.status(s.now);
    assert!((st.elapsed_s - 2.0).abs() < 1e-9, "{}", st.elapsed_s);
    assert!((st.red_wait_s - 9.0).abs() < 1e-9, "{}", st.red_wait_s);

    // assisted: waiting for Next is not run time
    let mut s = Sim::new(c);
    s.green();
    s.start(Mode::Assisted);
    for _ in 0..100 {
        s.tick(1.0);
    }
    assert!(
        s.finished.is_none(),
        "waiting for Next does not hit the run limit"
    );
    assert_eq!(s.r.status(s.now).elapsed_s, 0.0);
    s.input(In::Cmd(Command::Next));
    s.done(LegResult::Done); // 1 s driving, then waits for Next again
    s.tick(20.0);
    assert!((s.r.status(s.now).elapsed_s - 1.0).abs() < 1e-9);
    // the State pushes carry the same number
    assert!((s.last().elapsed_s - 1.0).abs() < 1e-9);
}

#[test]
fn gyro_calibration_at_start_red_wait_and_approach() {
    let mut c = cfg(true);
    c.run.gyro_cal_ms = 1000.0;
    c.run.gyro_settle_ms = 0.0; // settle wait tested in gyro_settle_after_leg
    let mut s = Sim::new(c);
    s.start(Mode::Auto);
    // (a) start: calibrate, hold 1.3 s, zero heading, then in1
    assert_eq!(s.events, ["GYRO1000"]);
    assert_eq!(
        s.last().message.as_deref(),
        Some("gyro calibration: holding still")
    );
    s.tick(1.0);
    assert_eq!(s.events, ["GYRO1000"]);
    s.tick(0.4);
    assert_eq!(s.events, ["GYRO1000", "ZERO", "in1"]);
    assert!(
        s.r.status(s.now).elapsed_s.abs() < 1e-9,
        "hold is not driving time"
    );
    s.done(LegResult::Done);
    s.done(LegResult::Done); // at the light leg
    // (b) red wait: once, after the robot is stopped; green during the hold waits for its end
    s.red();
    assert_eq!(s.events.last().unwrap(), "GYRO1000");
    s.now += 0.5;
    s.red();
    s.now += 0.3;
    s.green();
    assert_eq!(
        s.events.last().unwrap(),
        "GYRO1000",
        "green during the hold: still holding"
    );
    s.now += 0.6;
    s.green(); // 1.4 s after the calibration started
    assert_eq!(s.events.last().unwrap(), "in5");
    assert_eq!(s.events.iter().filter(|e| e.starts_with("GYRO")).count(), 2);
    // red during in5: abort, LegDone, one more calibration for this new wait
    s.red();
    s.done(LegResult::Aborted);
    s.red();
    assert_eq!(s.events.iter().filter(|e| e.starts_with("GYRO")).count(), 3);
    s.now += 1.5;
    s.green();
    assert_eq!(s.events.last().unwrap(), "in5");
    s.done_green();
    s.done(LegResult::Done); // in5.turn
    s.green(); // 22: the camera was silent during in5.turn: hold until a fresh green
    // (c) before the approach, after in8's LegDone
    s.done(LegResult::Done); // in8
    assert_eq!(s.events.last().unwrap(), "GYRO1000");
    s.tick(1.4);
    assert_eq!(s.events.last().unwrap(), "approach.scan");
    assert_eq!(s.events.iter().filter(|e| *e == "ZERO").count(), 1);

    // manual: no start calibration
    let mut c = cfg(true);
    c.run.gyro_cal_ms = 1000.0;
    let mut s = Sim::new(c);
    s.start(Mode::Manual);
    assert!(s.events.is_empty());
}

#[test]
fn gyro_hold_counts_in_scored_time() {
    // M5: elapsed_s leaves holds out, scored_s (wall - red wait) keeps them and is limited
    let mut c = cfg(true);
    c.run.gyro_cal_ms = 2000.0;
    c.run.max_run_s = 3.0;
    let mut s = Sim::new(c);
    s.start(Mode::Auto);
    s.tick(2.5);
    assert_eq!(s.events, ["GYRO2000", "ZERO", "in1"]);
    let st = s.r.status(s.now);
    assert!(st.elapsed_s.abs() < 1e-9);
    assert!((st.scored_s - 2.5).abs() < 1e-9);
    s.tick(1.0);
    match &s.finished {
        Some(RunResult::Failed(m)) => assert!(m.starts_with("run time limit"), "{m}"),
        other => panic!("{other:?}"),
    }
}

/// Vision "clipped" samples (box at a frame edge, bearing biased inward) count as found but are
/// never aimed at: not in the approach-turn median, not a range for the scan, not a fresh bearing.
#[test]
fn clipped_bottle_samples_not_aimed_at() {
    let mut c = cfg(true);
    c.run.bottle_window_s = 5.0;
    let sim = |c: &RobotCfg| {
        let mut s = Sim::new(c.clone());
        s.green();
        s.start(Mode::Auto);
        for _ in 0..4 {
            s.done_green();
        }
        s
    };
    let bottle = |s: &mut Sim, b: f32, d: Option<f32>, clipped: bool| {
        s.input(In::Bottle {
            found: true,
            bearing_deg: Some(b),
            dist_mm: d,
            age_ms: 0,
            clipped,
        })
    };
    // mixed: the clipped ones would pull the median to +20
    let mut s = sim(&c);
    for (b, cl) in [
        (20.0, true),
        (21.0, true),
        (22.0, true),
        (-6.0, false),
        (-8.0, false),
        (-10.0, false),
    ] {
        bottle(&mut s, b, None, cl);
    }
    s.done(LegResult::Done); // in8
    assert_eq!(s.events.last().unwrap(), "approach.turn");
    assert_eq!(s.sent.last().unwrap().kind, LegKind::Turn { deg: -8.0 });
    assert!(
        s.logs
            .iter()
            .any(|l| l.contains("median of 3 found samples, 6 in 5 s, 3 clipped ignored")),
        "{:?}",
        s.logs
    );

    // only clipped: no camera turn, no range from them, no fresh bearing after a failed scan
    let scan_range = |s: &Sim| match s.sent.last().unwrap().kind {
        LegKind::ScanAim { max_range_mm, .. } => max_range_mm,
        ref k => panic!("{k:?}"),
    };
    let mut none = sim(&c);
    none.done(LegResult::Done);
    assert_eq!(none.events.last().unwrap(), "approach.scan");
    let mut s = sim(&c);
    for b in [20.0, 21.0, 22.0] {
        bottle(&mut s, b, Some(150.0), true);
    }
    s.done(LegResult::Done);
    assert_eq!(s.events.last().unwrap(), "approach.scan", "{:?}", s.events);
    assert!(
        s.logs
            .iter()
            .any(|l| l.contains("only clipped sightings (3 of 3 samples")),
        "{:?}",
        s.logs
    );
    assert_eq!(scan_range(&s), scan_range(&none), "clipped range ignored");
    // the same samples unclipped give a range (and a turn)
    let mut u = sim(&c);
    for b in [20.0, 21.0, 22.0] {
        bottle(&mut u, b, Some(150.0), false);
    }
    u.done(LegResult::Done);
    assert_eq!(u.events.last().unwrap(), "approach.turn");
    s.done(LegResult::SensorLost);
    assert!(
        s.logs
            .iter()
            .any(|l| l.contains("no fresh camera bearing: no approach")),
        "{:?}",
        s.logs
    );
}

#[test]
fn bottle_bearing_fusion() {
    let mut c = cfg(true);
    c.run.bottle_window_s = 1.0;
    let mut s = Sim::new(c);
    s.green();
    s.start(Mode::Auto);
    for _ in 0..4 {
        s.done_green();
    }
    // in8 in flight; samples arrive in the last second before its LegDone
    s.now += 0.5;
    s.input(In::Bottle {
        found: true,
        bearing_deg: Some(-40.0),
        dist_mm: None,
        age_ms: 0,
        clipped: false,
    }); // too wide: ignored
    s.input(In::Bottle {
        found: true,
        bearing_deg: Some(-10.0),
        dist_mm: None,
        age_ms: 0,
        clipped: false,
    });
    s.input(In::Bottle {
        found: true,
        bearing_deg: Some(-6.0),
        dist_mm: None,
        age_ms: 0,
        clipped: false,
    });
    s.input(In::Bottle {
        found: true,
        bearing_deg: Some(-8.0),
        dist_mm: None,
        age_ms: 0,
        clipped: false,
    });
    s.input(In::Bottle {
        found: false,
        bearing_deg: None,
        dist_mm: None,
        age_ms: 0,
        clipped: false,
    }); // one miss
    let id = s.pending.take().unwrap();
    s.now += 0.4;
    s.input(In::LegDone {
        id,
        result: LegResult::Done,
        dist_mm: 0,
        yaw_deg: 0.0,
        ms: 0,
    });
    assert_eq!(s.events.last().unwrap(), "approach.turn");
    assert_eq!(s.sent.last().unwrap().kind, LegKind::Turn { deg: -8.0 });
    assert!(
        s.logs
            .iter()
            .any(|l| l.contains("median of 3 found samples, 5 in 1 s")),
        "{:?}",
        s.logs
    );
    // samples older than the window are dropped
    let mut s = Sim::new(cfg(true));
    s.green();
    s.start(Mode::Auto);
    for _ in 0..4 {
        s.done_green();
    }
    s.input(In::Bottle {
        found: true,
        bearing_deg: Some(12.0),
        dist_mm: None,
        age_ms: 0,
        clipped: false,
    });
    s.done(LegResult::Done); // 1 s later: outside a 1.0 s window? exactly 1.0 -> kept
    assert_eq!(s.events.last().unwrap(), "approach.turn");
    let mut s = Sim::new(cfg(true));
    s.green();
    s.start(Mode::Auto);
    for _ in 0..4 {
        s.done_green();
    }
    s.input(In::Bottle {
        found: true,
        bearing_deg: Some(12.0),
        dist_mm: None,
        age_ms: 200,
        clipped: false,
    });
    s.done(LegResult::Done);
    assert_eq!(s.events.last().unwrap(), "approach.scan");
    assert!(s.logs.iter().any(|l| l.contains("no fresh vision")));
}

#[test]
fn light_leg_gate_and_abort_in_same_call() {
    // no reading at all: in5 is not sent (go_if_light_unknown = false)
    let mut s = Sim::new(cfg(true));
    s.start(Mode::Auto);
    s.done(LegResult::Done);
    s.done(LegResult::Done);
    s.tick(10.0);
    assert_eq!(s.events.last().unwrap(), "in1.turn");
    // a stale green does not open it either
    s.input(In::Light {
        state: LightState::Green,
        age_ms: 400,
    });
    assert_eq!(s.events.last().unwrap(), "in1.turn");
    s.green();
    assert_eq!(s.events.last().unwrap(), "in5");
    assert_eq!(s.sent.last().unwrap().speed_mm_s, 160, "route speed kept");
    // red while in flight: AbortLeg comes from the Light call itself
    s.now += 0.2;
    let outs = s.r.on(
        s.now,
        In::Light {
            state: LightState::Red,
            age_ms: 100,
        },
    );
    assert!(outs.contains(&Out::AbortLeg), "{outs:?}");
}

#[test]
fn missing_arm_skip_does_the_return() {
    let mut s = Sim::new(cfg(false)); // on_no_arm = skip (default)
    s.green();
    s.start(Mode::Auto);
    s.run_to_end(200);
    assert_eq!(s.finished, Some(RunResult::Done));
    let order: Vec<&str> = s.events.iter().map(|e| e.as_str()).collect();
    assert_eq!(
        order,
        [
            "in1",
            "in1.turn",
            "in5",
            "in5.turn",
            "in8",
            "approach.scan",
            "approach",
            "approach.back",
            "after_inbound",
            "rt1",
            "rt1.turn",
            "rt8"
        ]
    );
    assert!(
        s.logs
            .iter()
            .any(|l| l
                .starts_with("arm unavailable: grab SKIPPED, continuing with the 180 + return"))
    );
    assert!(s.logs.iter().any(|l| l.contains("grab skipped")));
    assert_eq!(s.last().message.as_deref(), Some("grab skipped"));
    // assisted + skip: no wait for Next at the missing arm
    let mut s = Sim::new(cfg(false));
    s.green();
    s.start(Mode::Assisted);
    for _ in 0..7 {
        s.input(In::Cmd(Command::Next));
        s.green();
        s.done(LegResult::Done);
    }
    s.input(In::Cmd(Command::Next)); // confirm the grab step -> skipped, then waits for after_inbound
    assert_eq!(
        s.events.last().unwrap(),
        "approach.back",
        "no Next for the back-off"
    );
    s.done(LegResult::Done);
    assert_eq!(
        s.last().message.as_deref(),
        Some("press Next: after_inbound")
    );
    s.input(In::Cmd(Command::Next));
    assert_eq!(s.events.last().unwrap(), "after_inbound");
    // M4: arm lost once the grab started: stop, pause (never skip and drive on)
    let mut c = cfg(true);
    c.arm
        .poses
        .insert("stow".into(), vec![90., 120., 150., 60., 90., -1.]);
    let mut s = Sim::new(c);
    s.green();
    s.start(Mode::Auto);
    for _ in 0..6 {
        s.done_green();
    }
    s.done(LegResult::Done); // approach -> grab starts
    assert_eq!(s.events.last().unwrap(), "POSE");
    let poses = s.events.iter().filter(|e| *e == "POSE").count();
    s.input(In::ArmAvailable(false));
    // stop only: no stow pose (it could reach the ESP32 after the Stop and wake the arm)
    assert_eq!(s.events.last().unwrap(), "STOP");
    assert_eq!(s.events.iter().filter(|e| *e == "POSE").count(), poses);
    assert_eq!(s.last().state, RunState::Paused);
    assert_eq!(
        s.last().message.as_deref(),
        Some("arm lost mid-grab: stopped; Resume retries the grab")
    );
    s.tick(5.0);
    assert!(!s.events.contains(&"after_inbound".to_string()));
    s.input(In::ArmAvailable(true));
    s.input(In::Cmd(Command::Resume));
    assert_eq!(s.events.last().unwrap(), "POSE", "grab restarts");
}

#[test]
fn offset_camera_bearing_converted_to_axle() {
    // sim: camera 80 mm right, 102 ahead; bottle (44 right, 490 ahead) -> camera says +5.30 deg
    let mk = || {
        let mut c = cfg(true);
        c.camera = CameraCfg {
            x_mm: 80.0,
            y_mm: 102.0,
            yaw_deg: 0.0,
        };
        c.run.bottle_window_s = 2.0; // Sim::done adds 1 s
        let mut s = Sim::new(c);
        s.green();
        s.start(Mode::Auto);
        for _ in 0..4 {
            s.done_green();
        }
        s
    };
    let turn = |s: &Sim| match s.sent.last().unwrap().kind {
        LegKind::Turn { deg } => deg,
        k => panic!("{k:?}"),
    };
    let d = (36.0f32 * 36.0 + 388.0 * 388.0).sqrt();
    // from the vision range
    let mut s = mk();
    s.input(In::Bottle {
        found: true,
        bearing_deg: Some(5.30),
        dist_mm: Some(d),
        age_ms: 0,
        clipped: false,
    });
    s.done(LegResult::Done);
    assert_eq!(s.events.last().unwrap(), "approach.turn");
    assert!((turn(&s) + 5.13).abs() < 0.05, "{}", turn(&s));
    // from the front reading (axle frame 490): wins over the default range
    let mut s = mk();
    s.input(In::FrontMm(Some(490)));
    s.input(In::Bottle {
        found: true,
        bearing_deg: Some(5.30),
        dist_mm: None,
        age_ms: 0,
        clipped: false,
    });
    s.done(LegResult::Done);
    assert!((turn(&s) + 5.13).abs() < 0.05, "{}", turn(&s));
    // from the default range (500 ahead of the axle): turns right too
    let mut s = mk();
    s.input(In::Bottle {
        found: true,
        bearing_deg: Some(5.30),
        dist_mm: None,
        age_ms: 0,
        clipped: false,
    });
    s.done(LegResult::Done);
    assert!((turn(&s) + 5.13).abs() < 0.3, "{}", turn(&s));
    // the approach leg stops on the object reading (nose term: 215 + 11.8 - 211.8 = 15);
    // camera-aimed with a fresh sighting: ObjectConfirmed (7b)
    s.done(LegResult::Done);
    s.done(LegResult::Done);
    assert_eq!(
        s.sent.last().unwrap().kind,
        LegKind::Straight {
            stop: Stop::ObjectConfirmed { mm: 15 }
        }
    );
}

#[test]
fn camera_and_tof_keys_from_robot_toml() {
    let c = RobotCfg::from_toml_str(
        "[camera]\nx_mm = 70.0\ny_mm = 90\nyaw_deg = -2.0\nfx = 500\n[tof.front]\ny_mm = 200.0\nx_mm = 1\n[bottle]\ndefault_range_mm = 450\ngrab_reading_mm = 12\n",
    )
    .unwrap();
    assert_eq!(
        c.camera,
        CameraCfg {
            x_mm: 70.0,
            y_mm: 90.0,
            yaw_deg: -2.0
        }
    );
    assert_eq!(c.tof.front.y_mm, 200.0);
    assert_eq!(c.bottle.default_range_mm, 450.0);
    assert_eq!(c.bottle.grab_reading_mm, Some(12.0));
    let d = RobotCfg::default();
    assert_eq!(
        d.camera,
        CameraCfg {
            x_mm: 80.0,
            y_mm: 102.0,
            yaw_deg: 0.0
        }
    );
    assert_eq!(d.tof.front.y_mm, 211.8);
    assert_eq!(d.bottle.default_range_mm, 500.0);
}

#[test]
fn gyro_settle_after_leg() {
    let mut c = cfg(true);
    c.run.gyro_cal_ms = 1000.0;
    c.run.gyro_settle_ms = 500.0;
    let mut s = Sim::new(c);
    s.start(Mode::Auto);
    assert_eq!(s.events, ["GYRO1000"], "run start: no settle wait");
    s.tick(1.4);
    assert_eq!(s.events, ["GYRO1000", "ZERO", "in1"]);
    s.done(LegResult::Done);
    s.done(LegResult::Done); // in1.turn ends; at the light leg
    s.red(); // same instant as the LegDone: settle first
    assert_eq!(s.events.last().unwrap(), "in1.turn");
    assert!(s.logs.iter().any(|l| l.contains("settling 500 ms first")));
    s.tick(0.3);
    assert_eq!(s.events.last().unwrap(), "in1.turn");
    s.now += 0.25;
    s.red();
    assert_eq!(s.events.last().unwrap(), "GYRO1000");
    s.now += 1.0;
    s.green();
    assert_eq!(s.events.last().unwrap(), "GYRO1000", "still in the hold");
    s.now += 0.4;
    s.green();
    assert_eq!(s.events.last().unwrap(), "in5");
    let st = s.r.status(s.now);
    assert!(
        (st.elapsed_s - 2.0).abs() < 1e-9, // in1 + in1.turn only
        "settle + hold not driving: {}",
        st.elapsed_s
    );
    // before the approach: settle after in8's LegDone, then calibrate
    s.done_green();
    s.done_green(); // in5.turn (a fresh green, else the light hold waits)
    s.done(LegResult::Done); // in8
    assert_eq!(s.events.last().unwrap(), "in8");
    s.tick(0.5);
    assert_eq!(s.events.last().unwrap(), "GYRO1000");
    s.tick(1.3);
    assert_eq!(s.events.last().unwrap(), "approach.scan");
}

#[test]
fn retried_turn_only_turns_what_is_left() {
    let leg_done = |s: &mut Sim, result: LegResult, yaw: f32| {
        let id = s.pending.take().unwrap();
        s.now += 1.0;
        s.input(In::LegDone {
            id,
            result,
            dist_mm: 0,
            yaw_deg: yaw,
            ms: 1000,
        });
    };
    // in1.turn = -90; timed out after turning -60 -> retry turns -30 (slower)
    let mut s = Sim::new(cfg(true));
    s.start(Mode::Auto);
    s.done(LegResult::Done); // in1
    assert_eq!(s.sent.last().unwrap().kind, LegKind::Turn { deg: -90.0 });
    leg_done(&mut s, LegResult::Timeout, -60.0);
    let r = s.sent.last().unwrap();
    assert_eq!(r.name, "in1.turn");
    assert_eq!(r.kind, LegKind::Turn { deg: -30.0 });
    assert_eq!(r.speed_mm_s, 54); // 90 * 0.6
    // the retry also falls short: second failure fails the run as before
    leg_done(&mut s, LegResult::Stalled, -20.0);
    assert_eq!(
        s.finished,
        Some(RunResult::Failed(
            "leg in1.turn failed twice: Stalled".into()
        ))
    );

    // timed out at -91 of -90: within turn_tol_deg -> done, next leg, no retry
    let mut s = Sim::new(cfg(true));
    s.green();
    s.start(Mode::Auto);
    s.done(LegResult::Done);
    leg_done(&mut s, LegResult::Timeout, -91.0);
    assert_eq!(s.events, ["in1", "in1.turn"]);
    assert!(
        s.pending.is_none(),
        "waiting at the light leg, not re-turning"
    );
    assert!(s.logs.iter().any(|l| l.contains("within 3 deg: done")));
    s.green();
    assert_eq!(s.events.last().unwrap(), "in5");

    // paused mid-turn: resume turns only the rest
    let mut s = Sim::new(cfg(true));
    s.start(Mode::Auto);
    s.done(LegResult::Done);
    s.input(In::Cmd(Command::Pause));
    leg_done(&mut s, LegResult::Aborted, -45.0);
    s.input(In::Cmd(Command::Resume));
    assert_eq!(s.sent.last().unwrap().kind, LegKind::Turn { deg: -45.0 });
}

// ---------------------------------------------------------------------------
// Run-logic review (2026-11-24) regression tests. Each one first reproduced a bug;
// here it asserts the fixed behaviour.

fn leg_done_at(s: &mut Sim, result: LegResult, yaw: f32, dist: i32) {
    let id = s.pending.take().unwrap();
    s.input(In::LegDone {
        id,
        result,
        dist_mm: dist,
        yaw_deg: yaw,
        ms: 0,
    });
}

/// in1 done, in1.turn (-90, absolute target -90) in flight.
fn at_in1_turn(c: RobotCfg) -> Sim {
    let mut s = Sim::new(c);
    s.input(In::Yaw { deg: 0.0 });
    s.start(Mode::Auto);
    s.done(LegResult::Done);
    assert_eq!(s.sent.last().unwrap().kind, LegKind::Turn { deg: -90.0 });
    s
}

#[test]
fn c1_pause_resume_before_legdone_turns_only_the_rest() {
    let mut s = at_in1_turn(cfg(true));
    s.input(In::Yaw { deg: -60.0 });
    s.input(In::Cmd(Command::Pause));
    s.now += 0.1;
    s.input(In::Cmd(Command::Resume));
    assert_eq!(
        s.events.last().unwrap(),
        "ABORT",
        "waits for the LegDone first"
    );
    s.now += 0.2;
    leg_done_at(&mut s, LegResult::Aborted, -60.0, 0);
    assert_eq!(s.events.last().unwrap(), "in1.turn");
    assert_eq!(s.sent.last().unwrap().kind, LegKind::Turn { deg: -30.0 });
}

#[test]
fn c1_link_lost_resume_does_not_turn_again() {
    let mut s = at_in1_turn(cfg(true));
    s.input(In::LinkLost);
    s.input(In::Yaw { deg: -89.0 }); // the ESP32 finished the turn alone
    s.input(In::Cmd(Command::Resume));
    s.tick(1.1); // no LegDone within 1 s
    assert_eq!(s.events.iter().filter(|e| *e == "in1.turn").count(), 1);
    assert!(
        s.logs.iter().any(|l| l.contains("within 3 deg: done")),
        "{:?}",
        s.logs
    );
    assert_eq!(s.last().leg.as_deref(), Some("in5"));
}

#[test]
fn c1_watchdog_retry_turns_only_the_rest() {
    let mut s = at_in1_turn(cfg(true));
    s.input(In::Yaw { deg: -50.0 });
    s.tick(6.5); // turn timeout 4 s + 2 s
    assert_eq!(s.events[s.events.len() - 2..], ["ABORT", "in1.turn"]);
    assert_eq!(s.sent.last().unwrap().kind, LegKind::Turn { deg: -40.0 });
}

#[test]
fn c1_no_yaw_known_never_resends_a_turn_blind() {
    let mut s = Sim::new(cfg(true));
    s.start(Mode::Auto);
    s.done(LegResult::Done);
    s.tick(6.5);
    match &s.finished {
        Some(RunResult::Failed(m)) => assert!(m.contains("no yaw known"), "{m}"),
        other => panic!("{other:?}"),
    }
}

#[test]
fn h1_esp_reset_pauses_recalibrates_and_keeps_the_frame() {
    let mut c = cfg(true);
    c.run.gyro_cal_ms = 1000.0;
    let mut s = Sim::new(c);
    s.start(Mode::Auto);
    s.tick(1.4); // GYRO, ZERO, in1
    s.done(LegResult::Done); // in1.turn (-90) in flight
    s.input(In::Yaw { deg: -30.0 });
    s.input(In::EspReset);
    assert_eq!(s.last().state, RunState::Paused);
    assert!(
        s.last()
            .message
            .as_deref()
            .unwrap()
            .starts_with("ESP32 reset")
    );
    s.input(In::Yaw { deg: 0.0 }); // new ESP32 frame
    s.tick(20.0);
    assert_eq!(
        s.events.iter().filter(|e| *e == "in1.turn").count(),
        1,
        "no re-send while paused"
    );
    s.input(In::Cmd(Command::Resume));
    assert_eq!(s.events.last().unwrap(), "GYRO1000");
    s.tick(1.4);
    assert_eq!(
        s.events.iter().filter(|e| *e == "ZERO").count(),
        1,
        "no second ZeroHeading"
    );
    assert_eq!(s.events.last().unwrap(), "in1.turn");
    assert_eq!(s.sent.last().unwrap().kind, LegKind::Turn { deg: -60.0 });
}

#[test]
fn h3_snap_window_no_longer_tied_to_the_approach_turn() {
    // the approach (and drive-in) legs are object stops: the ESP32 holds the aimed heading, so the
    // grid snap cannot undo a small approach turn (the drive_in_* tests pin the leg kinds)
    assert!(RobotCfg::from_toml_str("[heading]\nsnap_window_deg = 5.0\n").is_ok());
    assert_eq!(RobotCfg::default().heading.snap_window_deg, 2.5);
}

#[test]
fn h5_vision_dies_on_light_leg_aborts_and_holds() {
    let mut c = cfg(true);
    c.run.go_if_light_unknown = true;
    let mut s = Sim::new(c);
    s.green();
    s.start(Mode::Auto);
    s.done(LegResult::Done);
    s.done_green(); // in5 sent
    assert_eq!(s.events.last().unwrap(), "in5");
    s.tick(0.5);
    assert_eq!(s.events.last().unwrap(), "in5");
    s.tick(0.2); // 700 ms with no light reading
    assert_eq!(s.events.last().unwrap(), "ABORT");
    s.done(LegResult::Aborted);
    for _ in 0..10 {
        s.tick(1.0); // go_if_light_unknown does not apply once the camera went silent
    }
    assert_eq!(s.events.last().unwrap(), "ABORT");
    assert_eq!(s.last().state, RunState::WaitingLight);
    assert_eq!(
        s.last().message.as_deref(),
        Some("no light reading: camera dead?")
    );
    s.green();
    assert_eq!(s.events.last().unwrap(), "in5");
}

fn at_approach(front: Option<u16>) -> Sim {
    let mut c = cfg(true);
    c.run.bottle_window_s = 5.0;
    let mut s = Sim::new(c);
    s.green();
    s.start(Mode::Auto);
    for _ in 0..4 {
        s.done_green();
    }
    if let Some(f) = front {
        s.input(In::FrontMm(Some(f)));
    }
    s.done(LegResult::Done); // in8 -> scan
    assert_eq!(s.events.last().unwrap(), "approach.scan");
    if let Some(f) = front {
        s.input(In::FrontMm(Some(f)));
    }
    s.done(LegResult::Done); // scan -> approach
    assert_eq!(s.events.last().unwrap(), "approach");
    s
}

#[test]
fn h6_approach_timeout_no_forward_retry() {
    // grab point = tof.front.y 211.8 + grab reading 7 (geometry 6.2, clamped) = 218.8 axle mm
    let mut s = at_approach(Some(400));
    assert_eq!(
        s.sent.last().unwrap().max_dist_mm,
        213,
        "capped at 400 - 226.8 + 40 (grab reading 15: nose term)"
    );
    s.done(LegResult::Timeout);
    assert_eq!(s.events.iter().filter(|e| *e == "approach").count(), 1);
    assert_eq!(
        s.events.last().unwrap(),
        "approach.reverse",
        "a miss backs off first, never a forward re-send"
    );
    assert!(
        s.logs
            .iter()
            .any(|l| l.starts_with("approach missed (Timeout"))
    );
    // close enough: grab anyway
    let mut s = at_approach(None);
    s.input(In::FrontMm(Some(250)));
    s.done(LegResult::MaxDistance);
    assert_eq!(s.events.last().unwrap(), "POSE");
}

#[test]
fn m1_maxdistance_retry_gets_only_the_rest() {
    let mut s = Sim::new(cfg(true));
    s.start(Mode::Auto);
    assert_eq!(s.sent[0].max_dist_mm, 2100);
    s.done(LegResult::MaxDistance); // dist_mm 500
    assert_eq!(s.sent[1].max_dist_mm, 1700);
}

#[test]
fn m3_dead_camera_during_red_wait_pauses() {
    let mut s = Sim::new(cfg(true));
    s.start(Mode::Auto);
    s.done(LegResult::Done);
    s.done(LegResult::Done);
    s.red();
    let t_red = s.now;
    for _ in 0..12 {
        s.tick(1.0);
    }
    assert_eq!(s.last().state, RunState::Paused);
    assert!(
        s.last()
            .message
            .as_deref()
            .unwrap()
            .starts_with("vision dead during red wait")
    );
    let st = s.r.status(s.now);
    assert!(
        st.red_wait_s < 0.01,
        "red wait ends at the last reading: {}",
        st.red_wait_s
    );
    assert!(
        st.elapsed_s >= s.now - t_red - 0.01,
        "that time counts: {}",
        st.elapsed_s
    );
    s.input(In::Cmd(Command::Resume));
    s.tick(5.0);
    assert_eq!(s.events.last().unwrap(), "in1.turn", "no blind go");
    s.green();
    assert_eq!(s.events.last().unwrap(), "in5");
}

#[test]
fn m4_arm_flicker_before_grab_is_debounced() {
    let mut s = Sim::new(cfg(true));
    s.green();
    s.start(Mode::Auto);
    for _ in 0..6 {
        s.done_green();
    }
    s.input(In::ArmAvailable(false));
    let id = s.pending.take().unwrap();
    s.now += 0.3;
    s.input(In::LegDone {
        id,
        result: LegResult::Done,
        dist_mm: 0,
        yaw_deg: 0.0,
        ms: 0,
    });
    assert!(
        !s.events.contains(&"POSE".to_string()),
        "waits out the debounce"
    );
    s.now += 0.3;
    s.input(In::ArmAvailable(true));
    assert_eq!(s.events.last().unwrap(), "POSE");
    assert!(!s.logs.iter().any(|l| l.contains("SKIPPED")));
}

#[test]
fn m6_refused_right_after_gyro_cal_is_retried_once() {
    let mut c = cfg(true);
    c.run.gyro_cal_ms = 1000.0;
    let mut s = Sim::new(c);
    s.start(Mode::Auto);
    s.tick(1.3);
    assert_eq!(s.events.last().unwrap(), "in1");
    leg_done_at(&mut s, LegResult::Refused, 0.0, 0);
    assert!(s.finished.is_none());
    s.tick(0.3);
    assert_eq!(s.events.iter().filter(|e| *e == "in1").count(), 1);
    s.tick(0.3);
    assert_eq!(s.events.iter().filter(|e| *e == "in1").count(), 2);
    leg_done_at(&mut s, LegResult::Refused, 0.0, 0);
    assert_eq!(
        s.finished,
        Some(RunResult::Failed("leg in1 refused by the ESP32".into()))
    );
}

#[test]
fn low_wire_ids_continue_across_runs() {
    let mut s = Sim::new(cfg(true));
    s.start(Mode::Auto);
    let first = s.sent[0].id;
    s.input(In::Cmd(Command::Stop));
    s.finished = None;
    s.start(Mode::Auto);
    let second = s.sent.last().unwrap().id;
    assert_ne!(first, second);
    s.input(In::LegDone {
        id: first,
        result: LegResult::Done,
        dist_mm: 0,
        yaw_deg: 0.0,
        ms: 0,
    });
    assert_eq!(
        s.events.last().unwrap(),
        "in1",
        "late LegDone of the old run ignored"
    );
}

#[test]
fn low_route_stop_without_type_is_an_error() {
    let e =
        Route::from_toml_str("[[inbound]]\nid = \"a\"\nkind = \"straight\"\nstop = { mm = 290 }\n")
            .unwrap_err();
    assert!(e.0.contains("stop needs a type"), "{e}");
}

// ---------------------------------------------------------------- regression set 4

/// 23: paused time does not count toward max_run_s (scored_s still wall - red wait).
#[test]
fn w4_paused_time_does_not_end_the_run() {
    let mut c = cfg(true);
    c.run.max_run_s = 100.0;
    let mut s = Sim::new(c);
    s.green();
    s.start(Mode::Auto);
    s.tick(1.0); // in1 under way
    s.input(In::Cmd(Command::Pause));
    for _ in 0..200 {
        s.tick(1.0);
    }
    assert!(s.finished.is_none(), "{:?}", s.finished);
    let st = s.r.status(s.now);
    assert!(
        st.scored_s > 200.0,
        "panel time keeps the pause: {}",
        st.scored_s
    );
    s.input(In::Cmd(Command::Resume));
    s.green();
    s.tick(1.5);
    assert!(s.finished.is_none(), "{:?}", s.finished);
    assert!(
        s.events.iter().filter(|e| *e == "in1").count() >= 2,
        "re-sent: {:?}",
        s.events
    );
}

/// Drive to the approach scan (no vision, no front reading).
fn at_scan(c: RobotCfg) -> Sim {
    let mut s = Sim::new(c);
    s.green();
    s.start(Mode::Auto);
    for _ in 0..5 {
        s.done_green();
    }
    assert_eq!(s.events.last().unwrap(), "approach.scan");
    s
}

fn leg_done(s: &mut Sim, result: LegResult, dist_mm: i32, yaw_deg: f32) {
    let id = s.pending.take().unwrap();
    s.now += 1.0;
    s.input(In::LegDone {
        id,
        result,
        dist_mm,
        yaw_deg,
        ms: 1000,
    });
}

#[test]
fn w4_scan_then_approach_normal_flow() {
    let s0 = at_scan(cfg(true));
    let scan = s0.sent.last().unwrap().clone();
    // range estimate: default 500 axle - tof 211.8 = 288.2 reading, + 200
    assert_eq!(
        scan.kind,
        LegKind::ScanAim {
            half_width_deg: 12.0,
            max_range_mm: 488
        }
    );
    assert_eq!(scan.speed_mm_s, 0, "0 = ESP32 default sweep rate");
    let j = serde_json::to_value(&scan).unwrap();
    assert_eq!(j["kind"]["kind"], "scan_aim");
    assert_eq!(j["kind"]["half_width_deg"], 12.0);
    assert_eq!(j["kind"]["max_range_mm"], 488);
    let mut s = s0;
    leg_done(&mut s, LegResult::Done, 260, 4.5);
    assert!(
        s.logs
            .iter()
            .any(|l| l.contains("scan aim: turned 4.5 deg"))
    );
    let ap = s.sent.last().unwrap().clone();
    assert_eq!(ap.name, "approach");
    // max_dist from the scan's closest reading: 260 + 211.8 - (211.8 + 15) + 40
    assert_eq!(ap.max_dist_mm, 285);
    s.done(LegResult::Done);
    assert_eq!(s.events.last().unwrap(), "POSE");
    // the vision range caps the scan range: 900 at most (scan_mode always: scan despite the bearing)
    let mut c = cfg(true);
    c.run.bottle_window_s = 5.0;
    c.bottle.scan_mode = ScanMode::Always;
    let mut s = Sim::new(c);
    s.green();
    s.start(Mode::Auto);
    for _ in 0..4 {
        s.done_green();
    }
    s.input(In::Bottle {
        found: true,
        bearing_deg: Some(0.5),
        dist_mm: Some(2000.0),
        age_ms: 0,
        clipped: false,
    });
    s.done(LegResult::Done);
    assert_eq!(
        s.sent.last().unwrap().kind,
        LegKind::ScanAim {
            half_width_deg: 12.0,
            max_range_mm: 900
        }
    );
}

#[test]
fn w4_scan_not_found_keeps_camera_aim() {
    // approach only with a fresh camera bearing (found samples kept 30 s);
    // scan_mode always so the scan runs despite the bearing
    let mut c = cfg(true);
    c.run.bottle_window_s = 30.0;
    c.bottle.scan_mode = ScanMode::Always;
    let mut s = Sim::new(c);
    s.green();
    s.start(Mode::Auto);
    for _ in 0..4 {
        s.done_green();
    }
    s.input(In::Bottle {
        found: true,
        bearing_deg: Some(0.5),
        dist_mm: None,
        age_ms: 0,
        clipped: false,
    });
    s.done(LegResult::Done); // in8: |0.5| < MIN_APPROACH_TURN_DEG 1 -> no turn
    assert_eq!(s.events.last().unwrap(), "approach.scan");
    leg_done(&mut s, LegResult::SensorLost, 0, 0.0);
    assert_eq!(s.events.last().unwrap(), "approach");
    assert_eq!(
        s.events.iter().filter(|e| *e == "approach.scan").count(),
        1,
        "no retry"
    );
    assert!(s.logs.iter().any(|l| l.contains("keeping the camera aim")));
    s.done(LegResult::Done);
    assert_eq!(s.events.last().unwrap(), "POSE");
}

#[test]
fn w4_miss_reverse_rescan_retry_success() {
    let mut c = cfg(true);
    c.run.bottle_window_s = 5.0;
    let mut s = at_scan(c);
    leg_done(&mut s, LegResult::Done, 300, 0.0);
    assert_eq!(s.events.last().unwrap(), "approach");
    // Done, but the front reading is far from the grab point (218.8): a miss
    s.input(In::FrontMm(Some(400)));
    s.done(LegResult::Done);
    assert_eq!(s.events.last().unwrap(), "approach.reverse");
    let rev = s.sent.last().unwrap().clone();
    assert_eq!(rev.kind, LegKind::Reverse { mm: 150 });
    assert_eq!(rev.speed_mm_s, 100);
    let j = serde_json::to_value(&rev).unwrap();
    assert_eq!(j["kind"]["kind"], "reverse");
    assert_eq!(j["kind"]["mm"], 150);
    assert!(
        s.logs
            .iter()
            .any(|l| l.contains("reversing 150 mm, rescanning, one retry"))
    );
    leg_done(&mut s, LegResult::Done, -150, 0.0);
    assert_eq!(s.events.last().unwrap(), "approach.scan");
    leg_done(&mut s, LegResult::Done, 330, -3.0);
    assert_eq!(s.events.last().unwrap(), "approach");
    s.input(In::FrontMm(Some(225)));
    s.done(LegResult::Done);
    assert_eq!(s.events.last().unwrap(), "POSE");
    assert!(!s.logs.iter().any(|l| l.contains("SKIPPED")));
}

#[test]
fn w4_two_misses_skip_the_grab() {
    let mut c = cfg(true);
    c.run.bottle_window_s = 5.0;
    let mut s = at_scan(c);
    leg_done(&mut s, LegResult::Done, 300, 0.0);
    s.input(In::FrontMm(Some(400)));
    s.done(LegResult::Timeout);
    assert_eq!(s.events.last().unwrap(), "approach.reverse");
    s.done(LegResult::Done);
    assert_eq!(s.events.last().unwrap(), "approach.scan");
    s.done(LegResult::Done);
    assert_eq!(s.events.last().unwrap(), "approach");
    s.input(In::FrontMm(Some(400)));
    s.done(LegResult::SensorLost);
    assert_eq!(
        s.events.last().unwrap(),
        "approach.back",
        "missed: back off: {:?}",
        s.events
    );
    assert!(s.logs.iter().any(|l| l.contains("approach missed")));
    s.done(LegResult::Done);
    assert_eq!(s.events.last().unwrap(), "after_inbound", "{:?}", s.events);
    assert_eq!(s.events.iter().filter(|e| *e == "approach").count(), 2);
    assert_eq!(
        s.events.iter().filter(|e| *e == "POSE").count(),
        1,
        "only the arm tuck after the skip (M5)"
    );
    assert!(
        s.logs
            .iter()
            .any(|l| l.contains("after the retry: grab SKIPPED"))
    );
    s.run_to_end(50);
    assert_eq!(s.finished, Some(RunResult::Done));
}

/// Item 6 (finding 23 root cause): ESP32 reset during in5.turn, light silent afterwards
/// (out of view after the partial turn): Resume -> cal -> in5.turn re-sent (remaining angle),
/// no endless "traffic light unknown" wait.
#[test]
fn w4_esp_reset_in_light_turn_resends_without_fresh_light() {
    let mut c = cfg(true);
    c.run.gyro_cal_ms = 1000.0;
    let mut s = Sim::new(c);
    s.green();
    s.start(Mode::Auto);
    s.tick(1.4); // GYRO, ZERO, in1
    s.input(In::Yaw { deg: 0.0 });
    s.done_green(); // in1 -> in1.turn
    s.input(In::Yaw { deg: -90.0 });
    s.done_green(); // in1.turn -> in5
    s.done_green(); // in5 -> in5.turn (left on green)
    assert_eq!(s.events.last().unwrap(), "in5.turn");
    s.input(In::Yaw { deg: -130.0 }); // 40 of 90 turned
    s.input(In::EspReset);
    assert_eq!(s.last().state, RunState::Paused);
    s.input(In::Yaw { deg: 0.0 }); // new ESP32 frame
    s.tick(5.0); // no Light inputs from here on
    s.input(In::Cmd(Command::Resume));
    assert_eq!(s.events.last().unwrap(), "GYRO1000");
    s.tick(1.4);
    assert_eq!(s.events.last().unwrap(), "in5.turn", "{:?}", s.logs);
    assert_eq!(s.sent.last().unwrap().kind, LegKind::Turn { deg: -50.0 });
    assert_ne!(s.last().state, RunState::WaitingLight);
    // the re-sent turn has no light watchdog (it went without a fresh reading)
    s.tick(2.0);
    assert!(
        !s.events[s.events.len() - 3..].contains(&"ABORT".to_string()),
        "{:?}",
        s.events
    );
}

/// Item 6, Pause/Resume variant; a red seen meanwhile still gates the re-send.
#[test]
fn w4_pause_in_light_turn_resends_without_fresh_light_but_not_on_red() {
    let to_turn = || {
        let mut s = Sim::new(cfg(true));
        s.green();
        s.start(Mode::Auto);
        s.input(In::Yaw { deg: 0.0 });
        s.done_green();
        s.input(In::Yaw { deg: -90.0 });
        s.done_green();
        s.done_green(); // in5.turn in flight
        assert_eq!(s.events.last().unwrap(), "in5.turn");
        s.input(In::Yaw { deg: -130.0 });
        s.input(In::Cmd(Command::Pause));
        assert_eq!(s.events.last().unwrap(), "ABORT");
        let id = s.pending.take().unwrap();
        s.now += 0.2;
        s.input(In::LegDone {
            id,
            result: LegResult::Aborted,
            dist_mm: 0,
            yaw_deg: -40.0,
            ms: 600,
        });
        s
    };
    let mut s = to_turn();
    s.tick(10.0); // light silent
    s.input(In::Cmd(Command::Resume));
    assert_eq!(s.events.last().unwrap(), "in5.turn", "{:?}", s.logs);
    assert_eq!(s.sent.last().unwrap().kind, LegKind::Turn { deg: -50.0 });
    // a red during the pause no longer gates the turn once it has started
    let mut s = to_turn();
    s.tick(1.0);
    s.red();
    s.tick(5.0);
    s.input(In::Cmd(Command::Resume));
    assert_eq!(s.events.last().unwrap(), "in5.turn", "{:?}", s.events);
}

// ---------------------------------------------------------------- regression set 5

/// Drive to in8 done with a fresh camera bearing of 8 deg; returns at the approach.turn.
fn at_bearing(mode: ScanMode) -> Sim {
    let mut c = cfg(true);
    c.run.bottle_window_s = 5.0;
    c.bottle.scan_mode = mode;
    let mut s = Sim::new(c);
    s.green();
    s.start(Mode::Auto);
    for _ in 0..4 {
        s.done_green();
    }
    s.input(In::Bottle {
        found: true,
        bearing_deg: Some(8.0),
        dist_mm: None,
        age_ms: 0,
        clipped: false,
    });
    s.done(LegResult::Done); // in8
    assert_eq!(s.events.last().unwrap(), "approach.turn");
    s
}

/// 25: scan_mode retry: camera aim first, ScanAim only on the retry after a miss.
#[test]
fn w5_scan_mode_retry_scans_only_on_the_retry() {
    let mut s = at_bearing(ScanMode::Retry);
    assert!(s.logs.iter().any(|l| l == "scan_mode retry"));
    s.done(LegResult::Done); // approach.turn
    assert_eq!(s.events.last().unwrap(), "approach");
    assert!(
        s.logs
            .iter()
            .any(|l| l.contains("no scanaim (scan_mode retry)"))
    );
    s.input(In::FrontMm(Some(400)));
    s.done(LegResult::Timeout); // miss
    assert_eq!(s.events.last().unwrap(), "approach.reverse");
    s.done(LegResult::Done);
    assert_eq!(s.events.last().unwrap(), "approach.scan");
    s.done(LegResult::Done);
    assert_eq!(s.events.last().unwrap(), "approach");
    s.input(In::FrontMm(Some(227)));
    s.done(LegResult::Done);
    assert_eq!(s.events.last().unwrap(), "POSE");
}

/// 25: scan_mode off: never ScanAim; the retry re-aims with the camera.
#[test]
fn w5_scan_mode_off_reaims_with_the_camera() {
    let mut s = at_bearing(ScanMode::Off);
    s.done(LegResult::Done);
    assert_eq!(s.events.last().unwrap(), "approach");
    s.input(In::FrontMm(Some(400)));
    s.done(LegResult::Timeout);
    assert_eq!(s.events.last().unwrap(), "approach.reverse");
    for _ in 0..3 {
        // outvote the old +8 sample in the fusion window
        s.input(In::Bottle {
            found: true,
            bearing_deg: Some(-6.0),
            dist_mm: None,
            age_ms: 0,
            clipped: false,
        });
    }
    s.done(LegResult::Done);
    assert_eq!(s.events.last().unwrap(), "approach.turn", "camera re-aim");
    s.done(LegResult::Done);
    assert_eq!(s.events.last().unwrap(), "approach");
    assert!(!s.events.contains(&"approach.scan".to_string()));
}

/// 25: scan_mode always: ScanAim after the camera turn.
#[test]
fn w5_scan_mode_always_scans_first() {
    let mut s = at_bearing(ScanMode::Always);
    s.done(LegResult::Done);
    assert_eq!(s.events.last().unwrap(), "approach.scan");
}

/// 27: back off before the 180 when the front is close or unknown, not when clear.
#[test]
fn w5_back_off_before_the_180() {
    let to_grab = |front_axle: Option<u16>| {
        let mut c = cfg(true);
        c.run.bottle_window_s = 30.0;
        let mut s = Sim::new(c);
        s.green();
        s.start(Mode::Auto);
        for _ in 0..6 {
            s.done_green(); // .. scan
        }
        assert_eq!(s.events.last().unwrap(), "approach");
        s.input(In::FrontMm(Some(227))); // reading 15.2: at the grab point
        s.done(LegResult::Done);
        assert_eq!(s.events.last().unwrap(), "POSE");
        if let Some(f) = front_axle {
            s.input(In::FrontMm(Some(f)));
        }
        for _ in 0..20 {
            s.tick(0.5);
        }
        s
    };
    // grab success with the front reading 15: reverse retreat_mm, then the 180
    let mut s = to_grab(None);
    assert_eq!(s.events.last().unwrap(), "approach.back", "{:?}", s.events);
    assert_eq!(s.sent.last().unwrap().kind, LegKind::Reverse { mm: 150 });
    assert!(
        s.logs
            .iter()
            .any(|l| l.starts_with("back-off 150 mm before the 180 (front reading 15"))
    );
    s.done(LegResult::Done);
    assert_eq!(s.events.last().unwrap(), "after_inbound");
    // front reading 400 (axle 612): no back-off
    let s = to_grab(Some(612));
    assert_eq!(s.events.last().unwrap(), "after_inbound", "{:?}", s.events);
    assert!(!s.events.contains(&"approach.back".to_string()));
    assert!(
        s.logs
            .iter()
            .any(|l| l.contains("no back-off: front reading 400"))
    );
}

// ---------------------------------------------------------------- regression set 6: lift check

/// Drive to the grab (front reading 15 at the stop): the first POSE is out.
fn at_grab() -> Sim {
    let mut c = cfg(true);
    c.run.bottle_window_s = 30.0;
    let mut s = Sim::new(c);
    s.green();
    s.start(Mode::Auto);
    for _ in 0..6 {
        s.done_green();
    }
    assert_eq!(s.events.last().unwrap(), "approach");
    s.input(In::FrontMm(Some(227)));
    s.done(LegResult::Done);
    assert_eq!(s.events.last().unwrap(), "POSE");
    s
}

/// Run the grab macro in 0.1 s ticks, feeding FrontMm (axle mm) every tick if given, until a leg
/// is sent.
fn run_macro(s: &mut Sim, front_axle: Option<u16>) {
    for _ in 0..100 {
        if s.pending.is_some() {
            return;
        }
        if let Some(f) = front_axle {
            s.input(In::FrontMm(Some(f)));
        }
        s.tick(0.1);
    }
    panic!("no leg after the macro: {:?}", s.events);
}

#[test]
fn w6_lift_check_pass() {
    let mut s = at_grab();
    run_macro(&mut s, Some(527)); // reading 315: bottle gone from the beam
    assert!(
        s.logs
            .iter()
            .any(|l| l.starts_with("lift check: median 315 mm of 5 (< 120 = miss): grabbed")),
        "{:?}",
        s.logs
    );
    assert_eq!(s.events.iter().filter(|e| *e == "POSE").count(), 6);
    assert_eq!(
        s.events.last().unwrap(),
        "after_inbound",
        "front 315 >= 250: no back-off"
    );
}

#[test]
fn w6_lift_miss_retry_then_pass() {
    let mut s = at_grab();
    run_macro(&mut s, Some(227)); // reading 15: bottle still in front
    assert!(
        s.logs
            .iter()
            .any(|l| l.starts_with("lift check: median 15 mm of 5"))
    );
    assert!(
        s.logs
            .iter()
            .any(|l| l.contains("lift check miss: reversing 150 mm, rescanning, one retry"))
    );
    // macro to lift (5) + grip_open + stow/tuck, no tuck of the macro
    assert_eq!(s.events.iter().filter(|e| *e == "POSE").count(), 7);
    assert_eq!(s.events.last().unwrap(), "approach.reverse");
    s.done(LegResult::Done);
    assert_eq!(
        s.events.last().unwrap(),
        "approach.scan",
        "scan on the retry (scan_mode retry)"
    );
    s.done(LegResult::Done);
    assert_eq!(s.events.last().unwrap(), "approach");
    s.input(In::FrontMm(Some(227)));
    s.done(LegResult::Done);
    assert_eq!(s.events.last().unwrap(), "POSE", "grab macro again");
    run_macro(&mut s, Some(527));
    assert!(s.logs.iter().any(|l| l.contains("grabbed")));
    assert!(!s.logs.iter().any(|l| l.contains("SKIPPED")));
    assert_eq!(s.events.last().unwrap(), "after_inbound");
}

#[test]
fn w6_two_lift_misses_skip_the_grab() {
    let mut s = at_grab();
    run_macro(&mut s, Some(227));
    s.done(LegResult::Done); // reverse
    s.done(LegResult::Done); // scan
    s.input(In::FrontMm(Some(227)));
    s.done(LegResult::Done); // approach -> macro
    run_macro(&mut s, Some(227));
    assert!(
        s.logs
            .iter()
            .any(|l| l.contains("lift check miss after the retry: grab SKIPPED")),
        "{:?}",
        s.logs
    );
    assert_eq!(
        s.events.last().unwrap(),
        "approach.back",
        "missed: back off before the 180"
    );
    s.done(LegResult::Done);
    assert_eq!(s.events.last().unwrap(), "after_inbound");
    s.run_to_end(50);
    assert_eq!(s.finished, Some(RunResult::Done));
    assert_eq!(s.last().message.as_deref(), Some("grab skipped"));
}

/// The approach miss and the lift miss share the one retry.
#[test]
fn w6_approach_miss_then_lift_miss_skips() {
    let mut c = cfg(true);
    c.run.bottle_window_s = 30.0;
    let mut s = Sim::new(c);
    s.green();
    s.start(Mode::Auto);
    for _ in 0..6 {
        s.done_green();
    }
    s.input(In::FrontMm(Some(612)));
    s.done(LegResult::Timeout); // approach miss: retry used
    assert_eq!(s.events.last().unwrap(), "approach.reverse");
    s.done(LegResult::Done);
    s.done(LegResult::Done);
    s.input(In::FrontMm(Some(227)));
    s.done(LegResult::Done);
    assert_eq!(s.events.last().unwrap(), "POSE");
    run_macro(&mut s, Some(227));
    assert!(s.logs.iter().any(|l| l.contains("grab SKIPPED")));
    assert_eq!(s.events.last().unwrap(), "approach.back");
}

#[test]
fn w6_lift_check_no_readings_counts_as_grabbed() {
    let mut s = at_grab();
    run_macro(&mut s, None);
    assert!(
        s.logs
            .iter()
            .any(|l| l == "lift check: no fresh front readings, assuming grabbed")
    );
    assert_eq!(s.events.iter().filter(|e| *e == "POSE").count(), 6);
    assert!(!s.logs.iter().any(|l| l.contains("SKIPPED")));
}

// ---------------------------------------------------------------- regression set 7

fn w7_to_in5_turn(s: &mut Sim) {
    s.green();
    s.start(Mode::Auto);
    s.input(In::Yaw { deg: 0.0 });
    s.done_green();
    s.input(In::Yaw { deg: -90.0 });
    s.done_green();
    s.done_green(); // in5 -> in5.turn
    assert_eq!(s.events.last().unwrap(), "in5.turn");
}

/// P1 / H1: red during in5.turn (lamp then out of view, fresh "none" readings): the turn is not
/// aborted and in8 follows (was: in8 never sent).
#[test]
fn w7_p1_red_after_light_turn_started_is_ignored() {
    let mut s = Sim::new(cfg(true));
    w7_to_in5_turn(&mut s);
    s.red();
    assert_eq!(s.events.last().unwrap(), "in5.turn", "no ABORT");
    assert!(
        s.logs
            .iter()
            .any(|l| l.starts_with("red light after the light turn started: ignored"))
    );
    s.input(In::Yaw { deg: -180.0 });
    leg_done_at(&mut s, LegResult::Done, -90.0, 0);
    assert_eq!(s.events.last().unwrap(), "in8", "{:?}", s.logs);
    for _ in 0..50 {
        s.now += 0.2;
        s.input(In::Light {
            state: LightState::None,
            age_ms: 50,
        });
    }
    s.run_to_end(100);
    assert_eq!(s.finished, Some(RunResult::Done));
}

/// H1: a red wait at the light with the lamp out of view (fresh "none") pauses after 20 s;
/// Resume goes.
#[test]
fn w7_red_wait_with_no_lamp_pauses_after_20_s() {
    let mut s = Sim::new(cfg(true));
    s.green();
    s.start(Mode::Auto);
    s.done_green(); // in1
    s.done(LegResult::Done); // in1.turn, the green is now stale
    s.red();
    assert_eq!(s.last().state, RunState::WaitingLight);
    for _ in 0..105 {
        s.now += 0.2;
        s.input(In::Light {
            state: LightState::None,
            age_ms: 50,
        });
    }
    assert_eq!(s.last().state, RunState::Paused);
    assert_eq!(
        s.last().message.as_deref(),
        Some("red wait with no lamp in view for 20 s: check the light, Resume to go")
    );
    assert!(!s.events.contains(&"in5".to_string()));
    s.input(In::Cmd(Command::Resume));
    assert_eq!(s.events.last().unwrap(), "in5");
    assert!(s.finished.is_none());
}

/// P2 / H2: approach turn +8 -> the 180 is sent as 172; the return turns are not skewed.
#[test]
fn w7_p2_planned_turns_use_the_heading() {
    let mut c = cfg(true);
    c.run.bottle_window_s = 5.0;
    let mut s = Sim::new(c);
    w7_to_in5_turn(&mut s);
    s.input(In::Yaw { deg: -180.0 });
    s.done_green(); // in5.turn -> in8
    assert_eq!(s.events.last().unwrap(), "in8");
    s.input(In::Bottle {
        found: true,
        bearing_deg: Some(8.0),
        dist_mm: None,
        age_ms: 0,
        clipped: false,
    });
    s.done(LegResult::Done); // in8 -> approach.turn
    assert_eq!(s.events.last().unwrap(), "approach.turn");
    s.input(In::Yaw { deg: -172.0 });
    leg_done_at(&mut s, LegResult::Done, 8.0, 0);
    assert_eq!(s.events.last().unwrap(), "approach");
    s.input(In::FrontMm(Some(227)));
    s.done(LegResult::Done); // approach -> grab
    for _ in 0..100 {
        if s.sent.iter().any(|c| c.name == "after_inbound") {
            break;
        }
        if s.pending.is_some() {
            s.done(LegResult::Done); // approach.back (heading unchanged)
        } else {
            s.tick(0.2);
        }
    }
    let k = s
        .sent
        .iter()
        .find(|c| c.name == "after_inbound")
        .unwrap()
        .kind;
    let LegKind::Turn { deg } = k else { panic!() };
    assert!((deg - 172.0).abs() < 0.01, "after_inbound {deg}");
    assert!(
        s.logs
            .iter()
            .any(|l| l.starts_with("turn after_inbound: planned 180.0 deg"))
    );
    s.input(In::Yaw { deg: 0.0 });
    s.done(LegResult::Done); // after_inbound -> rt1
    s.done(LegResult::Done); // rt1 -> rt1.turn
    assert_eq!(s.sent.last().unwrap().kind, LegKind::Turn { deg: 90.0 });
}

/// Drive to the approach miss -> approach.reverse in flight.
fn w7_at_reverse() -> Sim {
    let mut c = cfg(true);
    c.run.bottle_window_s = 5.0;
    let mut s = Sim::new(c);
    s.green();
    s.start(Mode::Auto);
    for _ in 0..5 {
        s.done_green();
    }
    leg_done_at(&mut s, LegResult::Done, 0.0, 300); // scan -> approach
    s.input(In::FrontMm(Some(400)));
    s.done(LegResult::Done); // miss
    assert_eq!(s.events.last().unwrap(), "approach.reverse");
    s
}

/// P3 / M1 / L-B: a Reverse cut by Pause or an ESP32 reset is never re-sent.
#[test]
fn w7_p3_reverse_never_resent() {
    let msg = "ESP32 reset/pause during a reverse: check behind the robot; Resume skips the rest of the reverse";
    let mut s = w7_at_reverse();
    s.input(In::Cmd(Command::Pause));
    leg_done_at(&mut s, LegResult::Aborted, 0.0, -140);
    assert_eq!(s.last().message.as_deref(), Some(msg));
    s.input(In::Cmd(Command::Resume));
    assert_eq!(
        s.events.last().unwrap(),
        "approach.scan",
        "next step: rescan"
    );
    assert_eq!(
        s.events.iter().filter(|e| *e == "approach.reverse").count(),
        1
    );
    // ESP32 reset mid-reverse
    let mut s = w7_at_reverse();
    s.input(In::LegTravel { mm: -60.0 });
    s.input(In::EspReset);
    assert_eq!(s.last().message.as_deref(), Some(msg));
    s.tick(2.0);
    s.input(In::Cmd(Command::Resume));
    s.tick(0.2);
    assert_eq!(s.events.last().unwrap(), "approach.scan");
    assert_eq!(
        s.events.iter().filter(|e| *e == "approach.reverse").count(),
        1
    );
}

/// M1: a Distance leg is re-sent with only the rest (Pause: LegDone dist; reset: LegTravel).
#[test]
fn w7_distance_leg_resends_the_rest() {
    let mut s = Sim::new(cfg(true));
    s.start(Mode::Auto);
    assert_eq!(s.events, ["in1"]);
    s.input(In::Cmd(Command::Pause));
    leg_done_at(&mut s, LegResult::Aborted, 0.0, 1000);
    s.input(In::Cmd(Command::Resume));
    let c = s.sent.last().unwrap().clone();
    assert_eq!(c.name, "in1");
    match c.kind {
        LegKind::FollowWall { stop, .. } => assert_eq!(stop, Stop::Distance { mm: 360 }),
        k => panic!("{k:?}"),
    }
    assert!(
        s.logs
            .iter()
            .any(|l| l.contains("re-sending the remaining 360 mm"))
    );
    // ESP32 reset with 10 mm left: counted done, Resume goes on with in1.turn
    s.input(In::LegTravel { mm: 350.0 });
    s.input(In::EspReset);
    s.input(In::Cmd(Command::Resume));
    assert_eq!(s.events.last().unwrap(), "in1.turn", "{:?}", s.events);
}

/// P4 / M2: Reverse TooClose after 0 mm: no sweep at the miss position, grab skipped.
#[test]
fn w7_p4_short_reverse_skips_the_grab() {
    let mut s = w7_at_reverse();
    leg_done_at(&mut s, LegResult::TooClose, 0.0, 0);
    assert!(!s.events[s.events.len() - 2..].contains(&"approach.scan".to_string()));
    assert!(
        s.logs
            .iter()
            .any(|l| l.contains("after only 0 mm: grab SKIPPED"))
    );
    assert_eq!(s.events.last().unwrap(), "approach.back", "{:?}", s.events);
}

/// P5 / M3: ESP32 reset mid-grab: Resume restarts the macro from the first pose.
#[test]
fn w7_p5_esp_reset_mid_grab_restarts_macro() {
    let mut s = Sim::new(cfg(true));
    s.green();
    s.start(Mode::Auto);
    for _ in 0..5 {
        s.done_green();
    }
    leg_done_at(&mut s, LegResult::Done, 0.0, 0); // scan -> approach
    s.done(LegResult::Done); // approach -> grab
    assert_eq!(s.events.last().unwrap(), "POSE");
    s.tick(0.9);
    s.tick(0.5);
    let before = s.events.iter().filter(|e| *e == "POSE").count();
    assert!((2..6).contains(&before), "{before}");
    s.input(In::EspReset);
    s.input(In::ArmAvailable(false));
    s.tick(2.0);
    s.input(In::ArmAvailable(true));
    s.input(In::Cmd(Command::Resume));
    for _ in 0..60 {
        s.tick(0.2);
    }
    let total = s.events.iter().filter(|e| *e == "POSE").count();
    assert_eq!(total, before + 6, "full macro again: {:?}", s.events);
    assert!(s.logs.iter().any(|l| l.contains("ESP32 reset mid-grab")));
}

/// M5 / L1: tuck at run start (arm available); stow falls back to tuck; tuck after a skip.
#[test]
fn w7_tuck_at_start_and_stow() {
    let mut r = Runner::new(&route(), cfg(true));
    let out = r.start(Mode::Auto, 0.0);
    let pose = out.iter().position(|o| matches!(o, Out::ArmPose { .. }));
    let leg = out.iter().position(|o| matches!(o, Out::SendLeg(_)));
    assert!(pose.is_some() && pose < leg, "tuck before in1: {out:?}");
    let mut r = Runner::new(&route(), cfg(false));
    let out = r.start(Mode::Auto, 0.0);
    assert!(!out.iter().any(|o| matches!(o, Out::ArmPose { .. })));
    // lift-check miss: grip_open + stow (= tuck without a stow pose)
    let mut s = at_grab();
    run_macro(&mut s, Some(227));
    assert!(s.logs.iter().any(|l| l.starts_with("arm pose tuck")));
    // with a stow pose in robot.toml it is used
    let mut c = cfg(true);
    c.run.bottle_window_s = 30.0;
    c.arm
        .poses
        .insert("stow".into(), vec![90., 120., 150., 60., 90., -1.]);
    let mut s = Sim::new(c);
    s.green();
    s.start(Mode::Auto);
    for _ in 0..6 {
        s.done_green();
    }
    s.input(In::FrontMm(Some(227)));
    s.done(LegResult::Done);
    run_macro(&mut s, Some(227));
    assert!(s.logs.iter().any(|l| l.starts_with("arm pose stow")));
}

/// H-B: scan found nothing and no fresh camera bearing -> no Object approach, grab skipped;
/// the arm never leaves the stow before the approach LegDone.
#[test]
fn w7_hb_scan_lost_without_bearing_skips() {
    let mut s = at_scan(cfg(true));
    leg_done(&mut s, LegResult::SensorLost, 0, 0.0);
    assert!(!s.events.contains(&"approach".to_string()));
    assert!(
        s.logs
            .iter()
            .any(|l| l.contains("no fresh camera bearing: no approach: grab SKIPPED"))
    );
    assert_eq!(s.events.last().unwrap(), "approach.back");
    // normal flow: no pose between the start tuck and the approach LegDone
    let s = at_grab();
    let first_pose = s.events.iter().position(|e| e == "POSE").unwrap();
    let approach = s.events.iter().position(|e| e == "approach").unwrap();
    assert!(first_pose > approach);
}

// ---------------------------------------------------------------- regression set 7b

/// e: a route Turn ending TooClose (side wall in the spin clearance) pauses; Resume re-sends
/// only the remaining angle.
#[test]
fn w7b_turn_tooclose_pauses_then_resends_the_rest() {
    let mut s = Sim::new(cfg(true));
    s.start(Mode::Auto);
    s.done(LegResult::Done); // in1 -> in1.turn (-90)
    assert_eq!(s.events.last().unwrap(), "in1.turn");
    leg_done_at(&mut s, LegResult::TooClose, -30.0, 0);
    assert_eq!(s.events.last().unwrap(), "STOP");
    assert_eq!(s.last().state, RunState::Paused);
    assert_eq!(
        s.last().message.as_deref(),
        Some(
            "turn in1.turn stopped: side wall too close; re-centre the robot, Resume re-sends the remaining angle"
        )
    );
    s.tick(5.0);
    assert_eq!(
        s.events.iter().filter(|e| *e == "in1.turn").count(),
        1,
        "no blind re-send"
    );
    assert!(s.finished.is_none());
    s.input(In::Cmd(Command::Resume));
    assert_eq!(s.events.last().unwrap(), "in1.turn");
    assert_eq!(s.sent.last().unwrap().kind, LegKind::Turn { deg: -60.0 });
}

/// e: ScanAim TooClose = scan not found: approach only with a fresh camera bearing.
#[test]
fn w7b_scan_tooclose_like_not_found() {
    let mut s = at_scan(cfg(true)); // no camera bearing
    leg_done(&mut s, LegResult::TooClose, 0, 0.0);
    assert!(!s.events.contains(&"approach".to_string()));
    assert!(
        s.logs
            .iter()
            .any(|l| l.contains("scan aim TooClose") && l.contains("grab SKIPPED"))
    );
    assert_eq!(s.events.last().unwrap(), "approach.back");
    // with a fresh bearing: approach, ObjectConfirmed (no ScanAim Done before it)
    let mut s = at_bearing(ScanMode::Always);
    s.done(LegResult::Done); // approach.turn -> scan
    assert_eq!(s.events.last().unwrap(), "approach.scan");
    s.done(LegResult::TooClose);
    assert_eq!(s.events.last().unwrap(), "approach");
    assert_eq!(
        s.sent.last().unwrap().kind,
        LegKind::Straight {
            stop: Stop::ObjectConfirmed { mm: 15 }
        }
    );
}

/// c: ObjectConfirmed for camera-aimed approaches, Object after a ScanAim Done.
#[test]
fn w7b_object_confirmed_only_for_camera_aim() {
    // retry mode, camera bearing: first approach is camera-aimed
    let mut s = at_bearing(ScanMode::Retry);
    s.done(LegResult::Done);
    assert_eq!(s.events.last().unwrap(), "approach");
    let ap = s.sent.last().unwrap().clone();
    assert_eq!(
        ap.kind,
        LegKind::Straight {
            stop: Stop::ObjectConfirmed { mm: 15 }
        }
    );
    let j = serde_json::to_value(&ap).unwrap();
    assert_eq!(j["kind"]["stop"]["type"], "object_confirmed");
    assert_eq!(j["kind"]["stop"]["mm"], 15);
    assert!(
        s.logs
            .iter()
            .any(|l| l.contains("fresh camera bearing, no ScanAim"))
    );
    // the retry after a miss scans: ScanAim Done -> Object
    s.input(In::FrontMm(Some(400)));
    s.done(LegResult::Timeout);
    s.done(LegResult::Done); // reverse
    assert_eq!(s.events.last().unwrap(), "approach.scan");
    s.done(LegResult::Done); // scan Done
    assert_eq!(s.events.last().unwrap(), "approach");
    assert_eq!(
        s.sent.last().unwrap().kind,
        LegKind::Straight {
            stop: Stop::Object { mm: 15 }
        }
    );
    // no camera bearing, scan Done: Object
    let mut s = at_scan(cfg(true));
    leg_done(&mut s, LegResult::Done, 260, 0.0);
    assert_eq!(
        s.sent.last().unwrap().kind,
        LegKind::Straight {
            stop: Stop::Object { mm: 15 }
        }
    );
}

// ---------------------------------------------------------------- arm model + dry run (2026-11-25)

const FIXTURE: &str = include_str!("fixtures/arm_model.json");
const GRAB: [&str; 6] = ["open", "reach", "lower", "close", "lift", "carry"];

/// Model mode with the test fixture (placeholder pose names, like config/robot.toml).
fn model_cfg() -> RobotCfg {
    let mut c = cfg(true);
    c.arm.pose_source = PoseSource::Model;
    c.arm.grab_sequence = GRAB.iter().map(|s| s.to_string()).collect();
    c.arm.release_sequence = ["set_down", "release", "back_off"]
        .iter()
        .map(|s| s.to_string())
        .collect();
    c.arm.stow_pose = "carry".into();
    let w = c.attach_arm_model(Some(FIXTURE));
    assert!(w.is_empty(), "{w:?}");
    c
}

/// (time, pose, us, duration_ms, [step, of])
type PoseRec = (f64, String, [u16; 6], u16, Option<[u16; 2]>);

#[derive(Default)]
struct Rec {
    poses: Vec<PoseRec>,
    logs: Vec<String>,
    legs: usize,
    stops: usize,
}

impl Rec {
    fn eat(&mut self, now: f64, outs: Vec<Out>) {
        for o in outs {
            match o {
                Out::ArmPose {
                    us,
                    duration_ms,
                    pose,
                    step,
                } => self.poses.push((now, pose, us, duration_ms, step)),
                Out::Log { text, .. } => self.logs.push(text),
                Out::SendLeg(_) => self.legs += 1,
                Out::StopAll => self.stops += 1,
                _ => {}
            }
        }
    }
    fn names(&self) -> Vec<&str> {
        self.poses.iter().map(|p| p.1.as_str()).collect()
    }
}

/// A manual session: servos on/limp, one command, then `secs` of 0.1 s ticks.
fn manual(c: RobotCfg, servos_on: bool, cmd: Command, secs: f64) -> (Rec, Runner) {
    let mut r = Runner::new(&route(), c);
    let mut rec = Rec::default();
    let mut now = 100.0;
    rec.eat(now, r.on(now, In::ServosOn(servos_on)));
    rec.eat(now, r.start(Mode::Manual, now));
    rec.eat(now, r.on(now, In::Cmd(cmd)));
    for _ in 0..(secs * 10.0) as usize {
        now += 0.1;
        rec.eat(now, r.on(now, In::Tick));
    }
    (rec, r)
}

#[test]
fn dry_grab_runs_the_arm_sequence_in_place() {
    let (rec, r) = manual(model_cfg(), true, Command::GrabDry, 40.0);
    assert_eq!(rec.legs, 0, "a dry run never drives: {:?}", rec.logs);
    assert_eq!(rec.names(), GRAB);
    // pulses by channel from arm_model.json (roll = ch3, wrist pitch = ch4), ramp = the pose's
    assert_eq!(rec.poses[0].2, [2100, 1500, 1930, 850, 1500, 500]);
    assert_eq!(rec.poses[0].3, 3000);
    assert_eq!(rec.poses[3].2[5], 1280);
    assert_eq!(rec.poses[0].4, Some([1, 6]));
    assert_eq!(rec.poses[5].4, Some([6, 6]));
    // same timing as a real grab: next step after duration + settle (3000 + 300 ms)
    let gap = rec.poses[1].0 - rec.poses[0].0;
    assert!((3.3..3.45).contains(&gap), "{gap}");
    // no bottle checks, every step logged as DRY
    assert!(
        !rec.logs.iter().any(|l| l.contains("lift check")),
        "{:?}",
        rec.logs
    );
    assert_eq!(
        rec.logs
            .iter()
            .filter(|l| l.starts_with("arm pose") && l.contains("DRY"))
            .count(),
        6
    );
    assert!(r.grab_dry());
    assert!(
        rec.logs
            .iter()
            .any(|l| l == "manual DRY grab done (no bottle checks)")
    );
    assert_eq!(rec.stops, 0);
}

#[test]
fn limp_arm_wakes_one_joint_at_a_time() {
    let (rec, _) = manual(model_cfg(), false, Command::GrabDry, 60.0);
    let names = rec.names();
    assert_eq!(
        names[..6],
        [
            "wake gripper",
            "wake wrist_roll",
            "wake wrist",
            "wake elbow",
            "wake shoulder",
            "wake base"
        ]
    );
    assert_eq!(names[6..], GRAB);
    assert_eq!(rec.poses[0].2, [0, 0, 0, 0, 0, 500]); // only the gripper wakes
    assert_eq!(rec.poses[5].2, [2100, 1500, 1930, 850, 1500, 500]);
    assert!(rec.poses[..6].iter().all(|p| p.3 == 0));
    assert_eq!(rec.poses[0].4, Some([1, 12]));
    assert!(rec.logs.iter().any(|l| l.starts_with("arm limp: waking")));
}

#[test]
fn model_mode_limp_arm_gets_no_stow_jump_at_run_start() {
    let mut r = Runner::new(&route(), model_cfg());
    let mut rec = Rec::default();
    rec.eat(0.0, r.on(0.0, In::ServosOn(false)));
    rec.eat(0.0, r.start(Mode::Auto, 0.0));
    assert!(rec.poses.is_empty());
    assert!(
        rec.logs
            .iter()
            .any(|l| l.contains("arm limp: carry pose not sent"))
    );
    let mut r = Runner::new(&route(), model_cfg());
    let mut rec = Rec::default();
    rec.eat(0.0, r.on(0.0, In::ServosOn(true)));
    rec.eat(0.0, r.start(Mode::Auto, 0.0));
    assert_eq!(rec.names(), ["carry"]);
    assert_eq!(rec.poses[0].3, 3000);
}

#[test]
fn dry_grab_refused_during_an_auto_run() {
    let mut s = Sim::new(model_cfg());
    s.input(In::ServosOn(true));
    s.green();
    s.start(Mode::Auto);
    s.input(In::Cmd(Command::GrabDry));
    assert!(
        s.logs.iter().any(|l| l.contains("dry grab refused")),
        "{:?}",
        s.logs
    );
    assert!(!s.events.contains(&"POSE".to_string()));
    assert!(!s.r.grab_dry());
}

/// robotd re-reads arm_model.json before each manual grab and hands the runner the fresh config
/// (reload_cfg): the next grab uses the new timings, a model that is now missing refuses the
/// grab like at run start, all without ending the manual run. Refused mid-grab and in auto.
#[test]
fn manual_run_takes_a_reloaded_arm_model() {
    let with_model = |text: Option<&str>| {
        let mut c = model_cfg();
        c.arm.model = None;
        c.arm.model_error = None;
        c.attach_arm_model(text);
        c
    };
    let (mut rec, mut r) = manual(model_cfg(), true, Command::GrabDry, 40.0);
    assert_eq!(rec.names(), GRAB);
    assert_eq!(rec.poses[0].3, 3000);
    assert!(r.is_active(), "the manual run stays open");
    let slow = FIXTURE.replace("\"duration_ms\": 3000", "\"duration_ms\": 4500");
    assert_eq!(r.reload_cfg(with_model(Some(&slow))), Ok(()));
    let mut now = 200.0;
    rec = Rec::default();
    rec.eat(now, r.on(now, In::Cmd(Command::GrabDry)));
    // mid-grab: no reload (the runner ignores a second Grab anyway)
    assert!(r.reload_cfg(model_cfg()).is_err());
    for _ in 0..500 {
        now += 0.1;
        rec.eat(now, r.on(now, In::Tick));
    }
    assert_eq!(rec.names(), GRAB);
    assert_eq!(rec.poses[0].3, 4500, "new model's ramp");
    assert_eq!(rec.stops, 0, "no Stop: the run was never ended");
    // the model is gone now: the next grab is refused, nothing moves
    assert_eq!(r.reload_cfg(with_model(None)), Ok(()));
    rec = Rec::default();
    rec.eat(now, r.on(now, In::Cmd(Command::GrabDry)));
    assert!(rec.poses.is_empty());
    assert!(
        rec.logs
            .iter()
            .any(|l| l.contains("Grab refused") && l.contains("arm_model.json not found")),
        "{:?}",
        rec.logs
    );
    // auto run: never swapped
    let mut s = Sim::new(model_cfg());
    s.green();
    s.start(Mode::Auto);
    assert!(s.r.reload_cfg(model_cfg()).is_err());
}

#[test]
fn missing_model_or_pose_refuses_the_grab() {
    let mut c = cfg(true);
    c.arm.pose_source = PoseSource::Model;
    let w = c.attach_arm_model(None);
    assert!(w[0].contains("arm_model.json not found"), "{w:?}");
    for cmd in [Command::Grab, Command::GrabDry] {
        let (rec, _) = manual(c.clone(), true, cmd, 3.0);
        assert!(rec.poses.is_empty() && rec.legs == 0, "{:?}", rec.logs);
        assert!(
            rec.logs
                .iter()
                .any(|l| l.contains("Grab refused") && l.contains("arm_model.json not found")),
            "{:?}",
            rec.logs
        );
    }
    // a name the model lacks: refused, named, nothing moves
    let mut c = model_cfg();
    c.arm.grab_sequence.push("wave".into());
    let (rec, _) = manual(c, true, Command::GrabDry, 3.0);
    assert!(rec.poses.is_empty());
    assert!(
        rec.logs.iter().any(|l| l.contains("no pose \"wave\"")),
        "{:?}",
        rec.logs
    );
    // a pulse past the joint's range: refused, not clamped
    let bad = FIXTURE.replace("\"shoulder\": 2200", "\"shoulder\": 2450");
    let mut c = cfg(true);
    c.arm.pose_source = PoseSource::Model;
    c.arm.grab_sequence = GRAB.iter().map(|s| s.to_string()).collect();
    c.arm.stow_pose = "carry".into();
    let w = c.attach_arm_model(Some(&bad));
    assert!(
        w.iter()
            .any(|w| w.contains("shoulder 2450 us outside 900..2400")),
        "{w:?}"
    );
}

#[test]
fn claw_point_comes_from_the_model_bottle() {
    let mut c = cfg(true);
    c.arm.pose_source = PoseSource::Model;
    c.arm.grab_sequence = GRAB.iter().map(|s| s.to_string()).collect();
    c.arm.stow_pose = "carry".into();
    c.arm.claw_y_mm = 300.0;
    let w = c.attach_arm_model(Some(&FIXTURE.replace("9.5,\n   253", "9.5,\n   262")));
    assert_eq!(c.arm.claw_y_mm, 262.0);
    assert!(
        w.iter().any(|w| w.contains("claw_y_mm 300.0 differs")),
        "{w:?}"
    );
    // within 5 mm: no warning
    let mut c = model_cfg();
    c.arm.claw_y_mm = 250.0;
    let w = c.attach_arm_model(Some(FIXTURE));
    assert!(w.is_empty(), "{w:?}");
    assert_eq!(c.arm.claw_y_mm, 253.0);
}

#[test]
fn normal_grab_without_a_bottle_never_moves_the_arm() {
    // manual "Pick up bottle", no camera bearing, the scan finds nothing: grab refused
    let mut s = Sim::new(model_cfg());
    s.input(In::ServosOn(true));
    s.start(Mode::Manual);
    s.input(In::Cmd(Command::Grab));
    for _ in 0..40 {
        if s.pending.is_some() {
            s.done(LegResult::SensorLost);
        } else {
            s.tick(0.2);
        }
    }
    assert!(
        !s.events.contains(&"POSE".to_string()),
        "{:?} {:?}",
        s.events,
        s.logs
    );
    assert!(
        !s.events.contains(&"approach".to_string()),
        "{:?}",
        s.events
    );
    assert!(
        s.logs.iter().any(|l| l.contains("grab SKIPPED")),
        "{:?}",
        s.logs
    );
    assert!(!s.r.grab_dry());
}

#[test]
fn real_config_dry_grab_uses_the_dry_poses() {
    let base = concat!(env!("CARGO_MANIFEST_DIR"), "/../../../../config/");
    let rb = std::fs::read_to_string(format!("{base}robot.toml")).unwrap();
    let model = std::fs::read_to_string(format!("{base}arm_model.json")).unwrap();
    let mut c = RobotCfg::from_toml_str(&rb).unwrap();
    c.arm.available = true;
    c.run.gyro_cal_ms = 0.0;
    assert!(c.attach_arm_model(Some(&model)).is_empty());
    let dry = c.arm.dry_grab_sequence.clone();
    let (rec, r) = manual(c, true, Command::GrabDry, 30.0);
    assert_eq!(rec.legs, 0);
    assert_eq!(rec.names(), dry);
    assert!(r.grab_dry());
    assert!(
        rec.logs
            .iter()
            .any(|l| l == "manual DRY grab done (no bottle checks)"),
        "{:?}",
        rec.logs
    );
}

// ---------------------------------------------------------------- drive-in grab (raised bottle)

/// armplan.py --h 100 --write of the fitted model (tube r 16.25 x 300 on a 100 mm stand).
const DRIVEIN: &str = include_str!("fixtures/arm_model_drivein.json");
const PREGRAB: [&str; 2] = ["bottle_ready", "bottle_reach"];
const GRAB_DI: [&str; 3] = ["bottle_close", "bottle_lift", "bottle_carry"];
const DRY_DI: [&str; 5] = [
    "dry_ready",
    "dry_reach",
    "dry_close",
    "dry_lift",
    "dry_carry",
];

// committed config/robot.toml: rest (balanced pose) -> rise -> reach (the team 2026-11-26: never straight up)
const PREGRAB_REAL: [&str; 3] = ["bottle_ready", "bottle_rise", "bottle_reach"];
const DRY_REAL: [&str; 6] = [
    "dry_ready",
    "dry_rise",
    "dry_reach",
    "dry_close",
    "dry_lift",
    "dry_carry",
];

fn strings(v: &[&str]) -> Vec<String> {
    v.iter().map(|s| s.to_string()).collect()
}

/// Drive-in config with the armplan fixture (same names as config/robot.toml).
fn drivein_cfg_raw() -> RobotCfg {
    let mut c = cfg(true);
    c.arm.pose_source = PoseSource::Model;
    c.arm.pregrab_sequence = strings(&PREGRAB);
    c.arm.grab_sequence = strings(&GRAB_DI);
    c.arm.dry_grab_sequence = strings(&DRY_DI);
    c.arm.release_sequence = strings(&[
        "bottle_lower_carry",
        "bottle_set_down",
        "bottle_open",
        "bottle_back_off",
        "bottle_ready_end",
    ]);
    c.arm.stow_pose = "ready".into();
    c.arm.lift_check_pose = "bottle_lift".into();
    c.bottle.radius_mm = 16.25;
    c.bottle.height_mm = 300.0;
    c.bottle.stand_height_mm = 100.0;
    c.arm.claw_y_mm = 364.0;
    c.run.bottle_window_s = 5.0;
    // the close centring ScanAim has its own tests (drive_in_centre_scan_*)
    c.bottle.centre_scan = false;
    c
}

fn drivein_cfg() -> RobotCfg {
    let mut c = drivein_cfg_raw();
    let w = c.attach_arm_model(Some(DRIVEIN));
    assert!(w.is_empty(), "{w:?}");
    assert!(c.drive_in());
    c
}

impl Sim {
    /// LegDone with a given travel, 0.1 s later (a front reading just before stays fresh).
    fn leg(&mut self, result: LegResult, dist_mm: i32) {
        let id = self.pending.take().expect("a leg in flight");
        self.now += 0.1;
        self.input(In::LegDone {
            id,
            result,
            dist_mm,
            yaw_deg: 0.0,
            ms: 1000,
        });
    }
    fn ticks(&mut self, secs: f64) {
        for _ in 0..(secs * 10.0) as usize {
            self.tick(0.1);
        }
    }
    fn poses(&self) -> usize {
        self.events.iter().filter(|e| *e == "POSE").count()
    }
}

/// Auto run with servos on, driven to the bottle approach; ScanAim closest reading \`scan\` mm.
fn drivein_at_approach(c: RobotCfg, scan: i32) -> Sim {
    let mut s = Sim::new(c);
    s.input(In::ServosOn(true));
    s.green();
    s.start(Mode::Auto);
    for _ in 0..4 {
        s.done_green();
    }
    s.done(LegResult::Done); // in8 -> scan
    assert_eq!(s.events.last().unwrap(), "approach.scan");
    s.leg(LegResult::Done, scan);
    assert_eq!(s.events.last().unwrap(), "approach");
    s
}

#[test]
fn stand_keys_and_old_aliases() {
    let c =
        RobotCfg::from_toml_str("[bottle]\nstand_height_mm = 213\nstand_radius_mm = 52\n").unwrap();
    assert_eq!(
        (c.bottle.stand_height_mm, c.bottle.stand_radius_mm),
        (213.0, Some(52.0))
    );
    let c = RobotCfg::from_toml_str("[bottle]\nstand_mm = 100\nstand_face_mm = 20\n").unwrap();
    assert_eq!(
        (c.bottle.stand_height_mm, c.bottle.stand_radius_mm),
        (100.0, Some(20.0))
    );
}

#[test]
fn drive_in_front_target_bottle_or_stand() {
    let c = drivein_cfg();
    // claw at the model's bottle centre, 364 ahead of the axle
    assert_eq!(c.arm.claw_y_mm, 364.0);
    // at a 136 mm reading the beam spans 63..106 mm: the tube on the 100 mm stand is in it
    // (stand face = tube radius, so the tube is the nearer surface)
    assert_eq!(c.front_target(136.0), (FrontTarget::Bottle, 16.25));
    let (g, src) = c.grab_reading();
    assert!((g - 135.95).abs() < 0.01, "{g} {src}");
    assert!(src.contains("sees the bottle"), "{src}");
    // a 250 mm stand: at 136 mm the beam top is 106 mm, only the stand is in view
    let mut hi = drivein_cfg_raw();
    hi.bottle.stand_height_mm = 250.0;
    assert_eq!(hi.front_target(136.0), (FrontTarget::Stand, 16.25));
    // a wider stand face is the nearer surface when both are in view
    let mut wide = drivein_cfg_raw();
    wide.bottle.stand_radius_mm = Some(40.0);
    assert_eq!(wide.front_target(136.0), (FrontTarget::Stand, 40.0));
    // on the floor nothing is a stand
    let mut fl = drivein_cfg_raw();
    fl.bottle.stand_height_mm = 0.0;
    assert_eq!(fl.front_target(136.0).0, FrontTarget::Bottle);
    // standoff = 80 mm further: 444 - 16.25 - 211.8
    let (so, seen) = c.standoff_reading(g);
    assert!((so - 215.95).abs() < 0.01, "{so}");
    assert_eq!(seen, FrontTarget::Bottle);
    // the stand stays in the beam after the lift: the front-ToF lift check is off
    let why = c.lift_check_skip(g).expect("lift check off");
    assert!(why.contains("stand is in the front ToF beam"), "{why}");
    let mut on = drivein_cfg_raw();
    on.bottle.lift_check = LiftCheck::On;
    assert_eq!(on.lift_check_skip(g), None);
}

#[test]
fn drive_in_tof_lost_finishes_on_the_encoders() {
    // ScanAim closest reading 500 = axle 711.8, sees the tube: centre 728.05.
    // Pre-grab stop = claw 364 + drive-in 80 = 444 -> max_dist exactly 284 (no slack).
    let mut s = drivein_at_approach(drivein_cfg(), 500);
    let a = s.sent.last().unwrap().clone();
    assert_eq!(a.max_dist_mm, 284, "{:?}", s.logs);
    assert_eq!(
        a.kind,
        LegKind::Straight {
            stop: Stop::Object { mm: 216 }
        }
    );
    // the ToF loses the tube: no fresh reading, the leg ends on max distance
    s.leg(LegResult::MaxDistance, 284);
    assert!(
        s.logs
            .iter()
            .any(|l| l.contains("by encoders (front ToF lost the target)")),
        "{:?}",
        s.logs
    );
    // pre-grab macro (2 poses), then the encoder drive-in
    assert!(
        s.logs
            .iter()
            .any(|l| l.starts_with("pre-grab macro: 2 poses")),
        "{:?}",
        s.logs
    );
    let before = s.poses();
    s.ticks(8.0);
    assert_eq!(s.poses() - before + 1, 2, "{:?}", s.events);
    assert_eq!(s.events.last().unwrap(), "drive_in");
    let d = s.sent.last().unwrap().clone();
    // object stop (holds the aimed heading, no grid snap), ends on the encoders at max_dist
    assert!(
        matches!(
            d.kind,
            LegKind::Straight {
                stop: Stop::ObjectConfirmed { .. }
            }
        ),
        "{:?}",
        d.kind
    );
    assert_eq!(d.speed_mm_s, 60);
    assert_eq!(d.max_dist_mm, 80);
    assert_eq!(s.last().state, RunState::Grabbing);
    // at the grab spot: close, lift, carry (no lift check: the stand stays in the ToF beam)
    s.leg(LegResult::MaxDistance, 80);
    assert!(
        s.logs.iter().any(|l| l.starts_with("grab macro: 3 poses")),
        "{:?}",
        s.logs
    );
    assert!(
        s.logs.iter().any(|l| l.starts_with("lift check off:")),
        "{:?}",
        s.logs
    );
    s.ticks(10.0);
    assert_eq!(s.events.last().unwrap(), "approach.back", "{:?}", s.logs);
    assert_eq!(s.poses(), 2 + 3, "{:?}", s.events);
}

#[test]
fn drive_in_tof_sees_the_bottle_uses_the_reading() {
    let mut s = drivein_at_approach(drivein_cfg(), 500);
    // stopped early on a fresh reading: axle 438 = reading 226.2 -> centre 454.25, 90 left
    s.input(In::FrontMm(Some(438)));
    s.leg(LegResult::Done, 270);
    assert!(
        s.logs
            .iter()
            .any(|l| l.contains("90 mm left to the grab spot (by front reading)")),
        "{:?}",
        s.logs
    );
    s.ticks(8.0);
    let d = s.sent.last().unwrap().clone();
    assert!(matches!(
        d.kind,
        LegKind::Straight {
            stop: Stop::ObjectConfirmed { .. }
        }
    ));
    assert_eq!(d.max_dist_mm, 90);
}

#[test]
fn drive_in_camera_range_backup() {
    // no ToF anywhere: ScanAim found nothing (fresh camera bearing keeps the aim), the camera
    // range anchors the approach as a pure encoder leg
    let mut s = Sim::new(drivein_cfg());
    s.input(In::ServosOn(true));
    s.green();
    s.start(Mode::Auto);
    for _ in 0..4 {
        s.done_green();
    }
    s.done(LegResult::Done);
    assert_eq!(s.events.last().unwrap(), "approach.scan");
    s.input(In::Bottle {
        found: true,
        bearing_deg: Some(0.0),
        dist_mm: Some(700.0),
        age_ms: 0,
        clipped: false,
    });
    s.leg(LegResult::MaxDistance, 0);
    assert_eq!(s.events.last().unwrap(), "approach", "{:?}", s.logs);
    let a = s.sent.last().unwrap().clone();
    // camera y 0 in the test cfg: centre 700 -> 700 - 444 = 256 on the encoders; still an object
    // stop (holds the aim; a Distance stop would snap the heading back to the grid)
    assert!(
        matches!(
            a.kind,
            LegKind::Straight {
                stop: Stop::Object { .. } | Stop::ObjectConfirmed { .. }
            }
        ),
        "{:?}",
        a.kind
    );
    // a camera range alone is no encoder finish: the leg may drive past it (budget 2 x 700 - 444
    // = 956, this leg capped at approach_max_dist_mm 600) until the front ToF stops it
    assert_eq!(a.max_dist_mm, 600);
    assert!(
        s.logs.iter().any(|l| l.contains("(camera range)")),
        "{:?}",
        s.logs
    );
    s.leg(LegResult::Done, 256);
    assert!(
        s.logs.iter().any(|l| l.contains("80 mm left")),
        "{:?}",
        s.logs
    );
}

/// Drive-in, ScanAim found nothing, camera range only, all the way to the scan.
fn drivein_camera_only(dist_mm: f32) -> Sim {
    let mut s = Sim::new(drivein_cfg());
    s.input(In::ServosOn(true));
    s.green();
    s.start(Mode::Auto);
    for _ in 0..4 {
        s.done_green();
    }
    s.done(LegResult::Done);
    assert_eq!(s.events.last().unwrap(), "approach.scan");
    s.input(In::Bottle {
        found: true,
        bearing_deg: Some(0.0),
        dist_mm: Some(dist_mm),
        age_ms: 0,
        clipped: false,
    });
    s.leg(LegResult::SensorLost, 0);
    assert_eq!(s.events.last().unwrap(), "approach", "{:?}", s.logs);
    s
}

/// 2026-11-26 robot: camera range ~3x short (box covered stand + bottle), front ToF saw nothing:
/// the approach stopped on the camera's encoder finish after 22 mm and grabbed air ~0.7 m short.
/// Now: camera range 0.5x the truth (700 said, bottle centre 1400): the first leg ends
/// MaxDistance with nothing on the front ToF -> another approach leg on the same heading; the
/// front ToF then sees the stand and the normal object stop + drive-in follow.
#[test]
fn drive_in_camera_range_half_the_truth_drives_on_until_the_tof_sees_the_stand() {
    let mut s = drivein_camera_only(700.0);
    assert!(
        s.logs
            .iter()
            .any(|l| l.contains("camera range only (front ToF sees nothing)")),
        "{:?}",
        s.logs
    );
    let a = s.sent.last().unwrap().clone();
    assert_eq!(a.max_dist_mm, 600);
    s.leg(LegResult::MaxDistance, 600);
    assert_eq!(
        s.poses(),
        0,
        "no pre-grab pose on a camera-only encoder stop"
    );
    assert!(
        s.logs
            .iter()
            .any(|l| l.contains("no front reading yet (camera range only)")),
        "{:?}",
        s.logs
    );
    assert_eq!(s.events.last().unwrap(), "approach", "{:?}", s.logs);
    let b = s.sent.last().unwrap().clone();
    assert!(matches!(
        b.kind,
        LegKind::Straight {
            stop: Stop::Object { .. } | Stop::ObjectConfirmed { .. }
        }
    ));
    // budget 956, 600 used
    assert_eq!(b.max_dist_mm, 356);
    // 1400 - 600 - 356 = 444 = the pre-grab stop: the ESP32's object stop ends the leg (Done) with
    // the stand in the beam (axle 428 = bottle centre 444.25, 80 mm to the grab spot)
    s.input(In::FrontMm(Some(428)));
    s.leg(LegResult::Done, 350);
    assert!(
        s.logs
            .iter()
            .any(|l| l.contains("80 mm left to the grab spot (by front reading)")),
        "{:?}",
        s.logs
    );
    s.ticks(8.0);
    assert!(s.poses() > 0, "pre-grab pose: {:?}", s.events);
    assert_eq!(s.events.last().unwrap(), "drive_in", "{:?}", s.events);
}

/// Camera range only and the front ToF never sees the stand within the budget: a miss
/// (reverse + rescan), never a pre-grab pose on the camera's word alone.
#[test]
fn drive_in_camera_range_only_never_confirmed_is_a_miss() {
    let mut s = drivein_camera_only(700.0);
    s.leg(LegResult::MaxDistance, 600);
    assert_eq!(s.events.last().unwrap(), "approach");
    s.leg(LegResult::MaxDistance, 356);
    assert!(
        s.logs
            .iter()
            .any(|l| l.contains("front ToF never saw the stand (956 mm driven)")),
        "{:?}",
        s.logs
    );
    assert_eq!(s.events.last().unwrap(), "approach.reverse", "{:?}", s.logs);
    assert_eq!(s.poses(), 0);
}

/// The live numbers: camera range short of the pre-grab stop (anchor 454 vs stop 444). The old
/// code drove 10 mm on the encoders and went to the pre-grab; now the leg may go 600 mm.
#[test]
fn drive_in_camera_range_inside_the_stop_is_not_an_encoder_finish() {
    let mut s = drivein_camera_only(454.0);
    let a = s.sent.last().unwrap().clone();
    assert_eq!(a.max_dist_mm, 600, "{:?}", s.logs);
    s.leg(LegResult::MaxDistance, 600);
    assert_eq!(s.poses(), 0);
    // budget max(2 x 454 - 444, 310, 600) = 600: used up, no ToF: a miss
    assert_eq!(s.events.last().unwrap(), "approach.reverse", "{:?}", s.logs);
}

fn drivein_centre_cfg() -> RobotCfg {
    let mut c = drivein_cfg();
    c.bottle.centre_scan = true;
    // the fixture's claw sits 6 mm right (bottle.xy[0]): 0 here, so only the scan turns
    c.arm.claw_x_mm = 0.0;
    c
}

/// The team 2026-11-26: the jaws arrived off-centre and shoved the bottle. After the approach stop a
/// close ScanAim (arm still at rest) re-centres the heading; its closest reading re-sets the
/// drive-in; the Pi logs its own view of the sweeps.
#[test]
fn drive_in_centre_scan_recentres_before_the_pregrab() {
    let mut s = drivein_at_approach(drivein_centre_cfg(), 500);
    // stopped on a fresh reading: axle 438 = reading 226.2 -> 90 mm to the grab spot
    s.input(In::FrontMm(Some(438)));
    s.leg(LegResult::Done, 270);
    assert!(
        s.logs
            .iter()
            .any(|l| l.contains("90 mm left to the grab spot")),
        "{:?}",
        s.logs
    );
    assert_eq!(s.events.last().unwrap(), "approach.centre", "{:?}", s.logs);
    assert_eq!(s.poses(), 0, "arm still at rest during the centre scan");
    assert_eq!(s.last().state, RunState::ApproachBottle);
    let c = s.sent.last().unwrap().clone();
    // reading 226 + 150
    assert_eq!(
        c.kind,
        LegKind::ScanAim {
            half_width_deg: 14.0,
            max_range_mm: 376
        }
    );
    // the Pi's view: heading 0 -> +14 -> -14 -> +2, the stand 2 deg left (run +-9 around it)
    let mut path: Vec<f32> = Vec::new();
    path.extend((0..=14).map(|k| k as f32));
    path.extend((0..=28).map(|k| 14.0 - k as f32));
    path.extend((0..=16).map(|k| -14.0 + k as f32));
    for y in path {
        let r = if (y - 2.0).abs() <= 9.0 { 430 } else { 470 };
        s.input(In::FrontMm(Some(r)));
        s.input(In::Yaw { deg: y });
        s.now += 0.1;
    }
    s.leg(LegResult::Done, 205);
    let view = s
        .logs
        .iter()
        .find(|l| l.starts_with("approach.centre (Pi view"))
        .cloned()
        .unwrap_or_default();
    assert!(view.contains("sweep 2"), "{view}");
    assert!(view.contains("centre +2.0"), "{view}");
    assert!(
        view.contains("mean centre of the unclipped runs +2.0 deg"),
        "{view}"
    );
    // closest 205 -> axle 416.8 -> centre 433.05 -> 69 mm to the grab spot
    assert!(
        s.logs.iter().any(
            |l| l.contains("centre scan: turned 0.0 deg onto the stand centre")
                && l.contains("drive-in 69 mm (was 90)")
        ),
        "{:?}",
        s.logs
    );
    s.ticks(15.0);
    assert!(s.poses() > 0, "pre-grab pose after the centre scan");
    let d = s.sent.last().unwrap().clone();
    assert_eq!(d.name, "drive_in", "{:?}", s.events);
    assert_eq!(d.max_dist_mm, 69);
}

/// A known front ToF mount yaw: the scan centres the beam, a trim turn puts the claw line on
/// the stand centre (3 deg x 221 / 433 = +1.5 deg).
#[test]
fn drive_in_centre_scan_trims_for_the_tof_mount_yaw() {
    let mut c = drivein_centre_cfg();
    c.tof.front.yaw_deg = 3.0;
    let mut s = drivein_at_approach(c, 500);
    s.input(In::FrontMm(Some(438)));
    s.leg(LegResult::Done, 270);
    s.leg(LegResult::Done, 205);
    let u = s.sent.last().unwrap().clone();
    assert_eq!(u.name, "approach.centre.trim", "{:?}", s.logs);
    let LegKind::Turn { deg } = u.kind else {
        panic!("{:?}", u.kind)
    };
    assert!((deg - 1.53).abs() < 0.02, "{deg}");
    s.leg(LegResult::Done, 0);
    s.ticks(15.0);
    let d = s.sent.last().unwrap().clone();
    assert_eq!(d.name, "drive_in", "{:?}", s.events);
    assert_eq!(d.max_dist_mm, 69);
}

/// A centre scan that finds nothing keeps the approach heading and drive-in (no worse than
/// without the step).
#[test]
fn drive_in_centre_scan_lost_keeps_the_heading() {
    let mut s = drivein_at_approach(drivein_centre_cfg(), 500);
    s.input(In::FrontMm(Some(438)));
    s.leg(LegResult::Done, 270);
    assert_eq!(s.events.last().unwrap(), "approach.centre");
    s.leg(LegResult::SensorLost, 0);
    assert!(
        s.logs
            .iter()
            .any(|l| l.contains("centre scan SensorLost") && l.contains("drive-in 90 mm")),
        "{:?}",
        s.logs
    );
    s.ticks(15.0);
    let d = s.sent.last().unwrap().clone();
    assert_eq!(d.name, "drive_in");
    assert_eq!(d.max_dist_mm, 90);
}

/// A closest reading far from the expected stop (another object) does not move the drive-in.
#[test]
fn drive_in_centre_scan_odd_reading_keeps_the_drive_in() {
    let mut s = drivein_at_approach(drivein_centre_cfg(), 500);
    s.input(In::FrontMm(Some(438)));
    s.leg(LegResult::Done, 270);
    s.leg(LegResult::Done, 400);
    assert!(
        s.logs
            .iter()
            .any(|l| l.contains("keeping the drive-in 90 mm")),
        "{:?}",
        s.logs
    );
}

#[test]
fn drive_in_far_off_reading_is_a_miss() {
    let mut s = drivein_at_approach(drivein_cfg(), 500);
    // a fresh reading says the bottle is still 300 mm past the pre-grab stop
    s.input(In::FrontMm(Some(728)));
    s.leg(LegResult::MaxDistance, 284);
    assert_eq!(s.events.last().unwrap(), "approach.reverse", "{:?}", s.logs);
    assert_eq!(s.poses(), 0, "no pre-grab pose on a miss");
}

#[test]
fn drive_in_short_drive_gives_up_the_grab() {
    let mut s = drivein_at_approach(drivein_cfg(), 500);
    s.leg(LegResult::MaxDistance, 284);
    s.ticks(8.0);
    assert_eq!(s.events.last().unwrap(), "drive_in");
    // the front safety veto stopped it after 30 of 80 mm: jaws not around the bottle
    s.leg(LegResult::TooClose, 30);
    assert!(
        s.logs
            .iter()
            .any(|l| l.contains("drive-in stopped TooClose after 30 of 80 mm")),
        "{:?}",
        s.logs
    );
    // given up: the arm stows (jaws open), the grab macro never runs
    assert!(
        !s.logs.iter().any(|l| l.starts_with("grab macro:")),
        "{:?}",
        s.logs
    );
    assert_eq!(s.events.last().unwrap(), "approach.back", "{:?}", s.events);
}

#[test]
fn drive_in_esp_reset_retakes_the_pregrab_pose_and_drives_the_rest() {
    let mut s = drivein_at_approach(drivein_cfg(), 500);
    s.leg(LegResult::MaxDistance, 284);
    s.ticks(8.0);
    assert_eq!(s.events.last().unwrap(), "drive_in");
    s.input(In::LegTravel { mm: 50.0 });
    s.input(In::EspReset);
    assert_eq!(s.last().state, RunState::Paused);
    assert!(
        s.logs
            .iter()
            .any(|l| l.contains("drives the remaining 30 mm")),
        "{:?}",
        s.logs
    );
    let before = s.poses();
    s.input(In::Cmd(Command::Resume));
    s.ticks(20.0);
    assert!(s.poses() > before, "pre-grab pose re-taken: {:?}", s.events);
    let d = s.sent.last().unwrap().clone();
    assert_eq!(d.name, "drive_in");
    assert!(matches!(
        d.kind,
        LegKind::Straight {
            stop: Stop::ObjectConfirmed { .. }
        }
    ));
    assert_eq!(d.max_dist_mm, 30);
}

#[test]
fn drive_in_assisted_waits_for_next_at_each_arm_step() {
    let mut s = Sim::new(drivein_cfg());
    s.input(In::ServosOn(true));
    s.green();
    s.start(Mode::Assisted);
    for _ in 0..4 {
        s.input(In::Cmd(Command::Next));
        s.done(LegResult::Done);
        s.green();
    }
    s.input(In::Cmd(Command::Next));
    s.done(LegResult::Done); // in8
    assert_eq!(
        s.last().message.as_deref(),
        Some("press Next: approach.turn")
    );
    s.input(In::Cmd(Command::Grab));
    assert_eq!(s.events.last().unwrap(), "approach.scan");
    s.leg(LegResult::Done, 500);
    assert_eq!(s.events.last().unwrap(), "approach");
    s.leg(LegResult::MaxDistance, 284);
    assert_eq!(s.last().message.as_deref(), Some("press Next: pregrab"));
    let p = s.poses();
    s.tick(3.0);
    assert_eq!(s.poses(), p, "nothing moves before Next");
    s.input(In::Cmd(Command::Next));
    s.ticks(8.0);
    assert_eq!(
        s.last().message.as_deref(),
        Some("press Next: drive_in"),
        "{:?}",
        s.logs
    );
    s.input(In::Cmd(Command::Grab)); // Grab counts as Next here too
    assert_eq!(s.events.last().unwrap(), "drive_in");
    s.leg(LegResult::Done, 80);
    assert_eq!(s.last().message.as_deref(), Some("press Next: grab"));
    s.input(In::Cmd(Command::Next));
    assert_eq!(s.events.last().unwrap(), "POSE");
}

#[test]
fn drive_in_dry_run_rehearses_pregrab_and_grab() {
    let (rec, _) = manual(drivein_cfg(), true, Command::GrabDry, 30.0);
    assert_eq!(rec.legs, 0, "{:?}", rec.logs);
    assert_eq!(rec.names(), DRY_DI);
}

#[test]
fn drive_in_plan_guard_refuses_a_stale_plan() {
    // stand height changed in robot.toml
    let mut c = drivein_cfg_raw();
    c.bottle.stand_height_mm = 150.0;
    let w = c.attach_arm_model(Some(DRIVEIN));
    assert!(
        w.iter().any(|m| m.contains(
            "planned for a stand of 100 mm but robot.toml bottle.stand_height_mm is 150"
        ) && m.contains("armplan.py --h 150 --write")),
        "{w:?}"
    );
    // grip value changed
    let mut c = drivein_cfg_raw();
    c.arm.grip_us = 1200.0;
    let w = c.attach_arm_model(Some(DRIVEIN));
    assert!(
        w.iter().any(|m| m.contains("close the jaws to 1250 us")),
        "{w:?}"
    );
    // model refit after the plan
    let refit = DRIVEIN.replacen("\"zero_us\": 2025", "\"zero_us\": 2030", 1);
    assert_ne!(refit, DRIVEIN);
    let mut c = drivein_cfg_raw();
    let w = c.attach_arm_model(Some(&refit));
    assert!(
        w.iter()
            .any(|m| m.contains("joint elbow changed after armplan.py")),
        "{w:?}"
    );
    // a model without any plan
    let mut c = drivein_cfg_raw();
    let w = c.attach_arm_model(Some(FIXTURE));
    assert!(
        w.iter().any(|m| m.contains("no armplan.py drive-in plan")),
        "{w:?}"
    );
    // the refusal reaches the run: the grab is refused with the reason, no arm move
    let mut c = drivein_cfg_raw();
    c.bottle.stand_height_mm = 150.0;
    let _ = c.attach_arm_model(Some(DRIVEIN));
    let (rec, _) = manual(c, true, Command::GrabDry, 5.0);
    assert!(rec.poses.is_empty());
    assert!(
        rec.logs.iter().any(|l| l.contains("armplan.py")),
        "{:?}",
        rec.logs
    );
    // grip_us above fully closed is a config error
    let mut c = drivein_cfg_raw();
    c.arm.grip_us = 1300.0;
    assert!(c.arm.grab_macro().is_err());
}

#[test]
fn drive_in_names_in_robot_toml_match_armplan() {
    // config/robot.toml [arm] / [bottle] against config/arm_model.json: every pose name armplan
    // emits that robot.toml uses resolves, the plan guard passes (stand height, grip, drive-in)
    let base = concat!(env!("CARGO_MANIFEST_DIR"), "/../../../../config/");
    let rb = std::fs::read_to_string(format!("{base}robot.toml")).unwrap();
    let model = std::fs::read_to_string(format!("{base}arm_model.json")).unwrap();
    let mut c = RobotCfg::from_toml_str(&rb).unwrap();
    assert_eq!(c.arm.pregrab_sequence, PREGRAB_REAL);
    assert_eq!(c.arm.grab_sequence, GRAB_DI);
    assert_eq!(c.arm.dry_grab_sequence, DRY_REAL);
    assert!(c.arm.grip_us <= 1250.0);
    let w = c.attach_arm_model(Some(&model));
    assert!(w.is_empty(), "{w:?}");
    assert!(c.drive_in());
    assert_eq!(c.arm.pregrab_macro().unwrap().len(), PREGRAB_REAL.len());
}

// ---------------------------------------------------------------- finish deposit (2026-11-26)

const FLOOR: [&str; 4] = [
    "bottle_floor_lower",
    "bottle_floor_drop_open",
    "bottle_floor_drop_rise",
    "bottle_floor_drop_ready_end",
];

/// The committed config files (route.toml, robot.toml + arm_model.json), arm available, with
/// [arm] deposit_at_finish set to `deposit`.
fn real_files(deposit: bool) -> (Route, RobotCfg) {
    let base = concat!(env!("CARGO_MANIFEST_DIR"), "/../../../../config/");
    let rt = std::fs::read_to_string(format!("{base}route.toml")).unwrap();
    let rb = std::fs::read_to_string(format!("{base}robot.toml")).unwrap();
    let model = std::fs::read_to_string(format!("{base}arm_model.json")).unwrap();
    let mut c = RobotCfg::from_toml_str(&rb).unwrap();
    c.arm.deposit_at_finish = deposit;
    let w = c.attach_arm_model(Some(&model));
    assert!(w.is_empty(), "{w:?}");
    c.arm.available = true;
    (Route::from_toml_str(&rt).unwrap(), c)
}

fn real_sim(r: &Route, c: RobotCfg) -> Sim {
    let mut s = Sim {
        r: Runner::new(r, c),
        now: 100.0,
        events: vec![],
        sent: vec![],
        states: vec![],
        logs: vec![],
        pending: None,
        finished: None,
    };
    s.input(In::ServosOn(true));
    s.green();
    s.start(Mode::Auto);
    s
}

/// Answer the legs like real_config_files_parse_and_drive (approach + drive-in end on the
/// encoders), 0.5 s ticks with a green light otherwise, until finished or `until(s)`.
fn drive_real(s: &mut Sim, drive_in: bool, until: impl Fn(&Sim) -> bool) {
    for _ in 0..2000 {
        if s.finished.is_some() || until(s) {
            return;
        }
        match s.sent.last().filter(|_| s.pending.is_some()).cloned() {
            Some(l) if drive_in && l.name == "approach" => {
                s.leg(LegResult::MaxDistance, l.max_dist_mm as i32)
            }
            Some(l) if l.name == "drive_in" => s.leg(LegResult::MaxDistance, l.max_dist_mm as i32),
            Some(_) => s.done(LegResult::Done),
            None => {
                s.now += 0.5;
                s.green();
            }
        }
    }
    panic!("run did not finish: {:?}", s.events);
}

/// Names of the arm poses sent, from the runner's "arm pose NAME [..]" log lines.
fn pose_log_names(s: &Sim) -> Vec<String> {
    s.logs
        .iter()
        .filter_map(|l| l.strip_prefix("arm pose "))
        .map(|l| l.split(" [").next().unwrap_or_default().to_string())
        .collect()
}

fn floor_sent(s: &Sim) -> Vec<String> {
    pose_log_names(s)
        .into_iter()
        .filter(|n| n.starts_with("bottle_floor") || n.starts_with("wake "))
        .collect()
}

/// [arm] deposit_at_finish = true, real config: after the last return leg (the start zone) the
/// robot stands still and the 4 floor poses go out in order (ramp = duration_ms, next pose after
/// duration_ms + settle_ms), then Finished Done with "bottle set down".
#[test]
fn real_config_deposit_at_finish_sets_the_bottle_down() {
    let (r, c) = real_files(true);
    let drive_in = c.drive_in();
    let settle = c.arm.settle_ms;
    let last_leg = r.expand(&c.run).ret.last().unwrap().cmd.name.clone();
    let mut s = real_sim(&r, c);
    assert!(
        s.logs
            .iter()
            .any(|l| l.starts_with("deposit at the finish: on, 4 poses (bottle_floor_lower")),
        "{:?}",
        s.logs
    );
    drive_real(&mut s, drive_in, |_| false);
    assert_eq!(s.finished, Some(RunResult::Done), "{:?}", s.logs);
    assert_eq!(floor_sent(&s), FLOOR);
    // nothing drives after the last return leg: its leg, then only the 4 poses
    let n = s.events.len();
    assert_eq!(s.events[n - 5], last_leg, "{:?}", s.events);
    assert!(
        s.events[n - 4..].iter().all(|e| e == "POSE"),
        "{:?}",
        s.events
    );
    // pulses by channel (roll = ch3, wrist pitch = ch4), ramp = the pose's duration_ms
    let lower = format!(
        "arm pose bottle_floor_lower [1984, 1300, 2694, 850, 1530, 1100] (grab step 1/4, ramp 3800 ms, wait {} ms, DEPOSIT)",
        3800.0 + settle
    );
    assert!(s.logs.contains(&lower), "{:?}", s.logs);
    assert!(s.logs.iter().any(|l| l.starts_with(
        "arm pose bottle_floor_drop_open [1984, 1300, 2694, 850, 1530, 500] (grab step 2/4, ramp 2500 ms"
    )));
    assert!(
        s.logs
            .iter()
            .any(|l| l == "deposit done: bottle set down at the finish")
    );
    // run state: leg "deposit" while it runs, then done with the message
    assert!(
        s.states
            .iter()
            .any(|st| st.leg.as_deref() == Some("deposit") && st.state == RunState::Returning)
    );
    assert_eq!(s.last().state, RunState::Done);
    assert_eq!(s.last().message.as_deref(), Some("bottle set down"));
    assert_eq!(s.last().leg_index, s.last().legs_total);
}

/// deposit_at_finish = false (the committed value): no floor poses, the run ends after the last
/// return leg as before.
#[test]
fn real_config_no_deposit_when_off() {
    let (r, c) = real_files(false);
    let drive_in = c.drive_in();
    let mut s = real_sim(&r, c);
    drive_real(&mut s, drive_in, |_| false);
    assert_eq!(s.finished, Some(RunResult::Done), "{:?}", s.logs);
    assert!(floor_sent(&s).is_empty(), "{:?}", pose_log_names(&s));
    assert!(
        !s.logs.iter().any(|l| l.contains("deposit")),
        "{:?}",
        s.logs
    );
    assert_eq!(s.last().message, None);
}

/// No bottle held (the grab was skipped: arm unavailable at the grab): no floor poses, Done.
#[test]
fn real_config_no_bottle_no_deposit() {
    let (r, mut c) = real_files(true);
    c.arm.available = false;
    let drive_in = c.drive_in();
    let mut s = real_sim(&r, c);
    drive_real(&mut s, drive_in, |_| false);
    assert_eq!(s.finished, Some(RunResult::Done), "{:?}", s.logs);
    assert!(!s.events.contains(&"POSE".to_string()), "{:?}", s.events);
    assert!(
        s.logs
            .iter()
            .any(|l| l == "deposit at the finish skipped: no bottle held (grab skipped)"),
        "{:?}",
        s.logs
    );
    assert_eq!(s.last().message.as_deref(), Some("grab skipped"));
}

/// Model fixture, no drive-in: the lift check misses twice (bottle never held): the run finishes
/// with no deposit pose; the same run with the lift check passing sets the bottle down.
#[test]
fn deposit_only_when_the_lift_check_passed() {
    // the model poses take seconds each: tick until a leg goes out
    let macro_ticks = |s: &mut Sim, front: Option<u16>| {
        for _ in 0..1000 {
            if s.pending.is_some() {
                return;
            }
            if let Some(f) = front {
                s.input(In::FrontMm(Some(f)));
            }
            s.tick(0.1);
        }
        panic!("no leg after the macro: {:?}", s.events);
    };
    let at_grab_model = || {
        let mut c = model_cfg();
        c.run.bottle_window_s = 30.0;
        c.arm.floor_release_sequence = strings(&["set_down", "release", "back_off"]);
        c.arm.deposit_at_finish = true;
        let mut s = Sim::new(c);
        s.input(In::ServosOn(true));
        s.green();
        s.start(Mode::Auto);
        for _ in 0..6 {
            s.done_green();
        }
        assert_eq!(s.events.last().unwrap(), "approach");
        s.input(In::FrontMm(Some(227)));
        s.done(LegResult::Done);
        assert_eq!(s.events.last().unwrap(), "POSE");
        s
    };
    // two misses: grab skipped, no set-down
    let mut s = at_grab_model();
    macro_ticks(&mut s, Some(227));
    s.done(LegResult::Done); // reverse
    s.done(LegResult::Done); // scan
    s.input(In::FrontMm(Some(227)));
    s.done(LegResult::Done); // approach -> macro
    macro_ticks(&mut s, Some(227));
    s.run_to_end(200);
    assert_eq!(s.finished, Some(RunResult::Done));
    let names = pose_log_names(&s);
    assert!(!names.iter().any(|n| n == "set_down"), "{names:?}");
    assert!(s.logs.iter().any(|l| l.contains("skipped: no bottle held")));
    // lift check passes: held, the 3 fixture floor poses at the finish
    let mut s = at_grab_model();
    macro_ticks(&mut s, Some(527));
    s.run_to_end(400);
    assert_eq!(s.finished, Some(RunResult::Done), "{:?}", s.logs);
    let names = pose_log_names(&s);
    assert_eq!(
        names[names.len() - 3..],
        ["set_down", "release", "back_off"]
    );
    assert_eq!(s.last().message.as_deref(), Some("bottle set down"));
}

/// Stop mid-deposit wins at once: StopAll, Finished Stopped, no further pose.
#[test]
fn stop_mid_deposit_stops_at_once() {
    let (r, c) = real_files(true);
    let drive_in = c.drive_in();
    let mut s = real_sim(&r, c);
    drive_real(&mut s, drive_in, |s| !floor_sent(s).is_empty());
    assert_eq!(floor_sent(&s), ["bottle_floor_lower"]);
    s.input(In::Cmd(Command::Stop));
    assert_eq!(s.events.last().unwrap(), "STOP");
    assert_eq!(s.finished, Some(RunResult::Stopped));
    for _ in 0..300 {
        s.tick(0.1);
    }
    assert_eq!(floor_sent(&s), ["bottle_floor_lower"]);
}

/// Pause mid-deposit holds the next pose (like the grab macro); Resume goes on with the rest.
#[test]
fn pause_mid_deposit_holds_the_next_pose() {
    let (r, c) = real_files(true);
    let drive_in = c.drive_in();
    let mut s = real_sim(&r, c);
    drive_real(&mut s, drive_in, |s| floor_sent(s).len() == 2);
    s.input(In::Cmd(Command::Pause));
    assert_eq!(s.last().state, RunState::Paused);
    for _ in 0..300 {
        s.tick(0.1);
    }
    assert_eq!(floor_sent(&s).len(), 2, "no pose while paused");
    assert_eq!(
        s.finished, None,
        "the run time limit does not end a deposit"
    );
    s.input(In::Cmd(Command::Resume));
    drive_real(&mut s, drive_in, |_| false);
    assert_eq!(s.finished, Some(RunResult::Done), "{:?}", s.logs);
    assert_eq!(floor_sent(&s), FLOOR);
}

/// Arm lost mid-deposit: Stop + pause, no pose; Resume (arm back) restarts the set-down from its
/// first pose. Limp servos: woken one joint at a time first, like the grab.
#[test]
fn arm_lost_mid_deposit_pauses_and_resume_restarts_it() {
    let (r, c) = real_files(true);
    let drive_in = c.drive_in();
    let mut s = real_sim(&r, c);
    drive_real(&mut s, drive_in, |s| floor_sent(s).len() == 3);
    s.input(In::ArmAvailable(false));
    assert_eq!(s.events.last().unwrap(), "STOP");
    assert_eq!(s.last().state, RunState::Paused);
    assert!(s.logs.iter().any(|l| l.starts_with("arm lost mid-deposit")));
    for _ in 0..50 {
        s.tick(0.1);
    }
    assert_eq!(floor_sent(&s).len(), 3);
    s.input(In::ArmAvailable(true));
    s.input(In::ServosOn(false));
    s.input(In::Cmd(Command::Resume));
    drive_real(&mut s, drive_in, |_| false);
    assert_eq!(s.finished, Some(RunResult::Done), "{:?}", s.logs);
    let sent = floor_sent(&s);
    assert_eq!(sent[..3], FLOOR[..3]);
    assert!(
        sent[3..9].iter().all(|n| n.starts_with("wake ")),
        "{sent:?}"
    );
    assert_eq!(sent[9..], FLOOR);
}

/// deposit_at_finish = true with an empty or refused floor_release_sequence: a warning at load
/// and at run start, no deposit, never release_sequence instead, the run still finishes Done.
#[test]
fn refused_floor_sequence_warns_and_finishes_without_deposit() {
    let base = concat!(env!("CARGO_MANIFEST_DIR"), "/../../../../config/");
    let model = std::fs::read_to_string(format!("{base}arm_model.json")).unwrap();
    let (r, mut c) = real_files(true);
    c.arm
        .floor_release_sequence
        .push("bottle_floor_wave".into());
    c.arm.model = None;
    let w = c.attach_arm_model(Some(&model));
    assert!(
        w.iter()
            .any(|w| w.starts_with("floor_release_sequence refused")
                && w.contains("no pose \"bottle_floor_wave\"")
                && w.ends_with("no deposit at the finish")),
        "{w:?}"
    );
    let drive_in = c.drive_in();
    let mut s = real_sim(&r, c.clone());
    assert!(
        s.logs
            .iter()
            .any(|l| l.starts_with("deposit at the finish: OFF")),
        "{:?}",
        s.logs
    );
    drive_real(&mut s, drive_in, |_| false);
    assert_eq!(s.finished, Some(RunResult::Done), "{:?}", s.logs);
    let names = pose_log_names(&s);
    assert!(
        !names
            .iter()
            .any(|n| n.starts_with("bottle_floor") || n == "bottle_set_down"),
        "{names:?}"
    );
    // empty list
    c.arm.floor_release_sequence.clear();
    c.arm.model = None;
    let w = c.attach_arm_model(Some(&model));
    assert!(
        w.iter()
            .any(|w| w.contains("floor_release_sequence is empty")),
        "{w:?}"
    );
    // deposit off: a refused list is still named, without the deposit note
    c.arm.deposit_at_finish = false;
    c.arm.floor_release_sequence = strings(&["bottle_floor_wave"]);
    c.arm.model = None;
    let w = c.attach_arm_model(Some(&model));
    assert!(
        w.iter()
            .any(|w| w.starts_with("floor_release_sequence refused") && !w.contains("no deposit")),
        "{w:?}"
    );
}
