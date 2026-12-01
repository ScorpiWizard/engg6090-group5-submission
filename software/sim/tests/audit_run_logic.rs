#![allow(dead_code)]
//! Regression tests from the run-logic review. They drive g5-run's Runner directly (no physics).
//! First ported pinning the buggy behaviour (595597f); flipped to the fixed behaviour after the pi
//! fix-wave-3 commit (168345b: absolute-heading turns, ESP32 reset, audit fixes). The helper feeds
//! In::Yaw like robotd does from telemetry.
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


fn cfg() -> RobotCfg { let mut c = RobotCfg::default(); c.arm.available = true; c.run.gyro_cal_ms = 0.0; c }
struct S { r: Runner, now: f64, head: f32, sent: Vec<LegCmd>, ev: Vec<String>, logs: Vec<String> }
impl S {
  fn new() -> S { S::with(cfg()) }
  fn with(c: RobotCfg) -> S { S { r: Runner::new(&Route::from_toml_str(SAMPLE).unwrap(), c), now: 100.0, head: 0.0, sent: vec![], ev: vec![], logs: vec![] } }
  fn st(&mut self) { let o = self.r.start(Mode::Auto, self.now); self.feed(o); }
  fn feed(&mut self, o: Vec<Out>) { for x in o { match x { Out::SendLeg(c) => { self.ev.push(format!("{}#{}:{:?}", c.name, c.id, c.kind)); self.sent.push(c) } Out::AbortLeg => self.ev.push("ABORT".into()), Out::StopAll => self.ev.push("STOP".into()), Out::Log{text,..} => self.logs.push(text), Out::Finished{result} => self.ev.push(format!("FIN {result:?}")), _ => {} } } }
  fn i(&mut self, x: In) { let o = self.r.on(self.now, x); self.feed(o); }
  /// telemetry heading (run frame), like robotd at 10 Hz
  fn yaw(&mut self, deg: f32) { self.head = deg; self.i(In::Yaw{deg}); }
  fn green(&mut self) { self.i(In::Light{state: LightState::Green, age_ms: 20}); }
  fn done(&mut self, turned: f32) { let id = self.sent.last().unwrap().id; self.now += 1.0; let h = self.head + turned; self.yaw(h); self.i(In::LegDone{id, result: LegResult::Done, dist_mm: 500, yaw_deg: turned, ms: 1000}); }
  /// like done(), with a fresh green light just before the LegDone (the light leg needs fresh readings)
  fn done_green(&mut self, turned: f32) { let id = self.sent.last().unwrap().id; self.now += 1.0; self.green(); let h = self.head + turned; self.yaw(h); self.i(In::LegDone{id, result: LegResult::Done, dist_mm: 500, yaw_deg: turned, ms: 1000}); }
  fn goto_turn(&mut self) { self.st(); self.done(0.0); assert!(self.sent.last().unwrap().name == "in1.turn", "{:?}", self.ev); }
  fn last(&self) -> &LegCmd { self.sent.last().unwrap() }
}
fn deg(c: &LegCmd) -> f32 { match c.kind { g5_run::LegKind::Turn{deg} => deg, _ => f32::NAN } }
fn to_light(s: &mut S) { s.st(); s.done(0.0); s.done(-90.0); s.green(); assert!(s.last().name == "in5", "{:?}", s.ev); }

/// C1: a turn re-sent after pause/resume turns only what is left (was: the full -90 again).
#[test] fn pause_resume_resends_remaining_turn() {
  let mut s = S::new(); s.goto_turn();
  let old = s.last().id;
  s.now += 0.5; s.i(In::Cmd(Command::Pause));
  s.now += 0.1; s.i(In::Cmd(Command::Resume));
  s.yaw(-60.0);
  s.now += 0.1; s.i(In::LegDone{id: old, result: LegResult::Aborted, dist_mm: 0, yaw_deg: -60.0, ms: 500});
  println!("{:?}\n{:?}", s.ev, s.logs);
  assert!((deg(s.last()) + 30.0).abs() < 0.5, "re-send turns the -30 left, got {}", deg(s.last()));
}
/// C1: link lost mid-turn, resume -> the re-sent turn is target - heading.
#[test] fn link_lost_resume_resends_remaining_turn() {
  let mut s = S::new(); s.goto_turn();
  s.yaw(-50.0);
  s.now += 0.5; s.i(In::LinkLost);
  s.now += 3.0; s.i(In::Cmd(Command::Resume));
  for _ in 0..15 { s.now += 0.1; s.i(In::Tick); } // resume waits <= 1 s for the LegDone
  println!("{:?}\n{:?}", s.ev, s.logs);
  assert!(s.sent.len() >= 3, "turn re-sent {:?}", s.ev);
  assert!((deg(s.last()) + 40.0).abs() < 0.5, "got {}", deg(s.last()));
}
/// C1: watchdog retry of a turn uses the heading; with no yaw at all the run fails (never blind).
#[test] fn watchdog_retry_resends_remaining_turn_or_fails_blind() {
  let mut s = S::new(); s.goto_turn();
  s.yaw(-50.0);
  for _ in 0..200 { s.now += 0.1; s.i(In::Tick); }
  println!("{:?}", s.ev);
  assert!(s.sent.len() >= 3 && (deg(&s.sent[2]) + 40.0).abs() < 0.5, "{:?}", s.ev);
  // no yaw ever: fail, no blind re-send
  let mut s = S::new(); s.st(); let id = s.last().id; s.now += 1.0;
  s.i(In::LegDone{id, result: LegResult::Done, dist_mm: 500, yaw_deg: 0.0, ms: 1000});
  for _ in 0..200 { s.now += 0.1; s.i(In::Tick); }
  assert!(s.ev.iter().any(|e| e.starts_with("FIN Failed")), "{:?}", s.ev);
  assert_eq!(s.sent.iter().filter(|c| c.name == "in1.turn").count(), 1);
}
/// Wire ids no longer restart at 1 each run, so a late LegDone of a stopped run cannot advance the next.
#[test] fn wire_ids_continue_across_runs() {
  let mut s = S::new(); s.st(); let a = s.sent[0].id;
  s.i(In::Cmd(Command::Stop));
  s.st(); let b = s.last().id;
  s.now += 0.05; s.i(In::LegDone{id: a, result: LegResult::Done, dist_mm: 10, yaw_deg: 0.0, ms: 50});
  println!("a={a} b={b} {:?}", s.ev);
  assert_ne!(a, b);
  assert_eq!(s.last().name, "in1", "stale LegDone of the old run must not advance the new run");
}
/// H5: vision dies on the light leg -> AbortLeg + hold (no blind go).
#[test] fn vision_dies_on_light_leg_aborts() {
  let mut s = S::new(); to_light(&mut s);
  for _ in 0..50 { s.now += 0.1; s.i(In::Tick); }
  println!("{:?}\n{:?}", s.ev, s.logs);
  assert!(s.ev.iter().any(|e| e == "ABORT"), "light leg must stop without fresh light readings");
}
/// Fixed in pi 7d46470: the light gates only the START of the light leg and of its turn.
/// A red that comes after the light turn started is ignored and the robot drives on into in8
/// (was: abort the turn and hold, audit H5).
#[test] fn red_after_in5_turn_started_is_ignored() {
  let mut s = S::new(); to_light(&mut s);
  s.done_green(0.0);
  assert_eq!(s.last().name, "in5.turn", "{:?}", s.ev);
  s.now += 0.1; s.i(In::Light{state: LightState::Red, age_ms: 20});
  assert!(!s.ev.iter().any(|e| e == "ABORT"), "{:?}", s.ev);
  s.done(-90.0);
  println!("{:?}\n{:?}", s.ev, s.logs);
  assert_eq!(s.last().name, "in8", "{:?}", s.ev);
}
/// ...but a fresh red when the light leg ends holds the light turn (the gate at its start).
#[test] fn red_at_in5_end_holds_the_light_turn() {
  let mut s = S::new(); to_light(&mut s);
  let id = s.last().id;
  s.now += 1.0; s.i(In::Light{state: LightState::Red, age_ms: 20});
  s.yaw(-90.0);
  s.now += 0.05; s.i(In::LegDone{id, result: LegResult::Done, dist_mm: 500, yaw_deg: 0.0, ms: 1000});
  s.i(In::Light{state: LightState::Red, age_ms: 20});
  println!("{:?}\n{:?}", s.ev, s.logs);
  assert!(!s.sent.iter().any(|c| c.name == "in5.turn"), "light turn started on a red: {:?}", s.ev);
}
/// M3: camera dies during the red wait -> surfaced ("vision dead"), not a silent hang.
#[test] fn red_wait_with_dead_camera_is_surfaced() {
  let mut s = S::new(); to_light(&mut s);
  s.now += 0.2; s.i(In::Light{state: LightState::Red, age_ms: 20});
  let id = s.last().id;
  s.now += 0.3; s.i(In::LegDone{id, result: LegResult::Aborted, dist_mm: 40, yaw_deg: 0.0, ms: 500});
  for _ in 0..300 { s.now += 0.1; s.i(In::Tick); }
  println!("{:?}\n{:?}", s.ev, s.logs);
  assert!(s.logs.iter().any(|l| l.contains("vision dead")) || s.ev.iter().any(|e| e.starts_with("FIN")), "dead camera on red must be surfaced");
}
/// MaxDistance retry gets only max_dist - dist + 100 (was: another full max_dist).
#[test] fn maxdistance_retry_gets_the_rest_only() {
  let mut s = S::new(); s.st();
  let first = s.sent[0].clone();
  s.now += 9.0; s.i(In::LegDone{id: first.id, result: LegResult::MaxDistance, dist_mm: first.max_dist_mm as i32, yaw_deg: 0.0, ms: 9000});
  let retry = s.last().clone();
  println!("{:?}", s.ev);
  assert_eq!(retry.name, "in1");
  assert!(retry.max_dist_mm <= 100, "retry max_dist {}", retry.max_dist_mm);
}
/// Approach Timeout is never retried straight forward (was: another full approach, pushing the
/// bottle). Since pi 8536a35 the approach is ScanAim -> Object; a miss backs up (Reverse) first.
#[test] fn approach_timeout_backs_up_before_any_retry() {
  let mut s = S::new(); to_light(&mut s);
  s.done_green(0.0); s.done_green(-90.0);
  assert_eq!(s.last().name, "in8", "{:?}", s.ev);
  s.done(0.0);
  for _ in 0..30 { s.now += 0.1; s.i(In::Tick); }
  assert!(matches!(s.last().kind, g5_run::LegKind::ScanAim{..}), "ScanAim first: {:?}", s.ev);
  let sc = s.last().id; s.now += 5.0;
  s.i(In::LegDone{id: sc, result: LegResult::Done, dist_mm: 200, yaw_deg: 2.0, ms: 5000});
  let a = s.last().clone();
  assert_eq!(a.name, "approach", "{:?}\n{:?}", s.ev, s.logs);
  s.now += 8.1; s.i(In::LegDone{id: a.id, result: LegResult::Timeout, dist_mm: 175, yaw_deg: 0.0, ms: 8100});
  println!("{:?}\n{:?}", s.ev, s.logs);
  assert!(matches!(s.last().kind, g5_run::LegKind::Reverse{..} | g5_run::LegKind::Turn{..}), "after an approach Timeout: Reverse (or give up), not forward again: {:?}", s.ev);
}
#[test] fn elapsed_excludes_gyro_cal_holds() {
  let mut c = cfg(); c.run.gyro_cal_ms = 1000.0;
  let mut s = S::with(c);
  s.st();
  for _ in 0..13 { s.now += 0.1; s.i(In::Tick); }
  let st = s.r.status(s.now);
  assert!(st.elapsed_s < 0.2, "start calibration not counted in the run time: {}", st.elapsed_s);
}
/// A stop table without type is an error now (was: silently Stop::None).
#[test] fn route_stop_without_type_is_rejected() {
  let t = SAMPLE.replace(r#"stop = { type = "front_wall", mm = 290 }"#, r#"stop = { mm = 290 }"#);
  assert!(Route::from_toml_str(&t).is_err(), "typo must be rejected");
}
