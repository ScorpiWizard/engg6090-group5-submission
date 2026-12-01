//! The light leg's turn when the lamp is out of the camera's view at the end of the light leg
//! (maze-robust 2026-11-26: a hand-placed maze moves the lamp; the camera sits right of centre).

use g5_run::*;

const ROUTE: &str = r#"
schema = 1
name = "light-turn"
[after_inbound]
turn_deg = 180.0
timeout_s = 6
[[inbound]]
id = "in5"
kind = "follow_wall"
side = "left"
stop = { type = "front_wall", mm = 290 }
speed_mm_s = 70
timeout_s = 8.0
traffic_light = true
turn_after_deg = -90.0
[[inbound]]
id = "in6"
kind = "follow_wall"
side = "left"
stop = { type = "front_wall", mm = 265 }
speed_mm_s = 200
"#;

struct T {
    r: Runner,
    now: f64,
    sent: Vec<String>,
    pending: Option<u16>,
}

impl T {
    fn new() -> T {
        let mut c = RobotCfg::default();
        c.arm.available = true;
        c.run.gyro_cal_ms = 0.0;
        T {
            r: Runner::new(&Route::from_toml_str(ROUTE).unwrap(), c),
            now: 100.0,
            sent: vec![],
            pending: None,
        }
    }
    fn feed(&mut self, o: Vec<Out>) {
        for o in o {
            match o {
                Out::SendLeg(c) => {
                    self.sent.push(c.name.clone());
                    self.pending = Some(c.id);
                }
                Out::AbortLeg => self.sent.push("ABORT".into()),
                _ => {}
            }
        }
    }
    fn light(&mut self, state: LightState) {
        let o = self.r.on(self.now, In::Light { state, age_ms: 50 });
        self.feed(o);
    }
    fn done(&mut self) {
        let id = self.pending.take().expect("a leg in flight");
        self.now += 0.2;
        let o = self.r.on(
            self.now,
            In::LegDone {
                id,
                result: LegResult::Done,
                dist_mm: 500,
                yaw_deg: 0.0,
                ms: 1000,
            },
        );
        self.feed(o);
    }
    fn tick(&mut self, dt: f64) {
        self.now += dt;
        let o = self.r.on(self.now, In::Tick);
        self.feed(o);
    }
    fn last(&self) -> &str {
        self.sent.last().map(|s| s.as_str()).unwrap_or("")
    }
}

/// Left on green, lamp out of view ("no lamp" readings) at the end: the turn goes (was: waited
/// forever with go_if_light_unknown = false).
#[test]
fn light_turn_goes_with_lamp_out_of_view() {
    let mut t = T::new();
    t.light(LightState::Green);
    let o = t.r.start(Mode::Auto, t.now);
    t.feed(o);
    assert_eq!(t.last(), "in5");
    t.now += 0.5;
    t.light(LightState::None);
    t.done();
    t.light(LightState::None);
    t.tick(0.1);
    assert_eq!(t.last(), "in5.turn", "{:?}", t.sent);
    t.done();
    assert_eq!(t.last(), "in6");
}

/// Camera silent at the end of the light leg (within light_timeout_ms): the turn goes too.
#[test]
fn light_turn_goes_with_camera_silent_briefly() {
    let mut t = T::new();
    t.light(LightState::Green);
    let o = t.r.start(Mode::Auto, t.now);
    t.feed(o);
    t.now += 0.5; // last reading older than light_fresh_ms, within light_timeout_ms
    let id = t.pending.take().unwrap();
    let o = t.r.on(
        t.now,
        In::LegDone {
            id,
            result: LegResult::Done,
            dist_mm: 500,
            yaw_deg: 0.0,
            ms: 1000,
        },
    );
    t.feed(o);
    t.tick(0.1);
    assert_eq!(t.last(), "in5.turn", "{:?}", t.sent);
}

/// Camera dead (no reading for over light_timeout_ms) when the light leg ends: still holds the
/// turn for a fresh green (never drives on blind after a silent camera).
#[test]
fn light_turn_still_holds_on_dead_camera() {
    let mut t = T::new();
    t.light(LightState::Green);
    let o = t.r.start(Mode::Auto, t.now);
    t.feed(o);
    t.now += 1.0; // silent 1.2 s > light_timeout_ms 600 at the LegDone
    t.done();
    for _ in 0..30 {
        t.tick(0.1);
    }
    assert_eq!(t.last(), "in5", "turn held: {:?}", t.sent);
    t.light(LightState::Green);
    assert_eq!(t.last(), "in5.turn", "{:?}", t.sent);
}
