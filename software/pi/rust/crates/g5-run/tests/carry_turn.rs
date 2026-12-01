//! The end-hallway 180 after the grab (route `[after_inbound]`, robot.toml `[turn180]`): with fresh
//! side ToF readings the runner spins toward the side with more room (maze-carry 2026-11-26).
//! The body's nose sweeps ~219 mm on the side it turns toward, its tail ~181 mm on the other; the
//! carried bottle (armgeo bottle_carry: 275 mm out, lowest point 313 mm up) passes over the 250 mm
//! walls, so it counts only when it would hang lower.

use g5_run::*;

const ROUTE: &str = r#"
schema = 1
name = "carry-turn"
[after_inbound]
turn_deg = 180.0
timeout_s = 6
[[inbound]]
id = "in8"
kind = "straight"
stop = { type = "front_wall", mm = 450 }
speed_mm_s = 120
bottle = true
[[return]]
id = "rt1"
kind = "follow_wall"
side = "left"
stop = { type = "front_wall", mm = 265 }
speed_mm_s = 200
turn_after_deg = -90.0
[[return]]
id = "rt2"
kind = "straight"
stop = { type = "distance", mm = 300 }
speed_mm_s = 200
"#;

struct T {
    r: Runner,
    now: f64,
    sent: Vec<LegCmd>,
    logs: Vec<String>,
    pending: Option<u16>,
}

impl T {
    fn new(c: RobotCfg) -> T {
        T {
            r: Runner::new(&Route::from_toml_str(ROUTE).unwrap(), c),
            now: 100.0,
            sent: vec![],
            logs: vec![],
            pending: None,
        }
    }
    fn feed(&mut self, o: Vec<Out>) {
        for o in o {
            match o {
                Out::SendLeg(c) => {
                    self.pending = Some(c.id);
                    self.sent.push(c);
                }
                Out::Log { text, .. } => self.logs.push(text),
                _ => {}
            }
        }
    }
    fn input(&mut self, i: In) {
        let o = self.r.on(self.now, i);
        self.feed(o);
    }
    fn done(&mut self) {
        let id = self.pending.take().expect("a leg in flight");
        self.now += 1.0;
        self.input(In::LegDone {
            id,
            result: LegResult::Done,
            dist_mm: 500,
            yaw_deg: 0.0,
            ms: 1000,
        });
    }
    fn last(&self) -> &LegCmd {
        self.sent.last().unwrap()
    }
    /// Start (no arm: the grab is skipped, the 180 still runs) and answer legs until the back-off
    /// before the 180 is in flight; `side` is fed right before it ends (None = never).
    fn run_to_turn180(
        &mut self,
        side: Option<(Option<u16>, Option<u16>)>,
        yaw: Option<f32>,
    ) -> f32 {
        let o = self.r.start(Mode::Auto, self.now);
        self.feed(o);
        for _ in 0..20 {
            if let Some(y) = yaw {
                self.input(In::Yaw { deg: y });
            }
            if self.last().name == "approach.back" {
                // robotd sends them every 0.1 s: the last one just before the back-off ends
                self.now += 1.0;
                if let Some((left, right)) = side {
                    self.input(In::SideMm { left, right });
                }
                self.now -= 0.9;
                self.done();
                let c = self.last();
                assert_eq!(c.name, "after_inbound", "{:?}", self.sent);
                let LegKind::Turn { deg } = c.kind else {
                    panic!("{:?}", c.kind)
                };
                return deg;
            }
            self.done();
        }
        panic!(
            "no 180: {:?}",
            self.sent.iter().map(|c| &c.name).collect::<Vec<_>>()
        )
    }
}

fn cfg() -> RobotCfg {
    let mut c = RobotCfg::default();
    c.arm.available = false; // on_no_arm = skip: grab skipped, back-off + 180 + return
    c.run.gyro_cal_ms = 0.0;
    c
}

#[test]
fn turns_toward_the_side_with_more_room() {
    // left wall 200 mm from the axle (100 + sensor 100), right 400: a left spin's nose (219)
    // would hit the left wall; a right spin: nose 400 - 219 = 181, tail 200 - 181 = 19 mm
    let mut t = T::new(cfg());
    let deg = t.run_to_turn180(Some((Some(100), Some(300))), Some(0.0));
    assert_eq!(deg, -180.0, "{:?}", t.logs);
    let l = t.logs.iter().find(|l| l.starts_with("180: room")).unwrap();
    assert!(l.contains("room left 200 right 400"), "{l}");
    assert!(l.contains("left turn -19, right turn 19 mm"), "{l}");
    assert!(l.ends_with("turning right (route said left)"), "{l}");
    // same absolute heading afterwards: the robot turned right (yaw -180), the return's -90 turn
    // is still a -90
    t.input(In::Yaw { deg: -180.0 });
    t.done(); // after_inbound
    t.input(In::Yaw { deg: -180.0 });
    assert_eq!(t.last().name, "rt1");
    t.done();
    assert_eq!(t.last().name, "rt1.turn");
    assert_eq!(t.last().kind, LegKind::Turn { deg: -90.0 });
}

#[test]
fn keeps_the_route_sign_when_it_fits_or_nothing_is_known() {
    // centred in a 500 mm hallway: left spin margin 250 - 219 = 31, right the same: keep
    let mut t = T::new(cfg());
    assert_eq!(t.run_to_turn180(Some((Some(150), Some(150))), None), 180.0);
    assert!(
        t.logs
            .iter()
            .any(|l| l.contains("margin left turn 31, right turn 31 mm -> turning left"))
    );
    // no side readings / one side missing / stale: route's sign, logged
    for side in [None, Some((Some(100), None))] {
        let mut t = T::new(cfg());
        assert_eq!(t.run_to_turn180(side, None), 180.0);
        assert!(
            t.logs
                .iter()
                .any(|l| l.starts_with("180: side ToFs unknown")),
            "{:?}",
            t.logs
        );
    }
    // choose_side off: route's sign, no room log
    let mut c = cfg();
    c.turn180.choose_side = false;
    let mut t = T::new(c);
    assert_eq!(t.run_to_turn180(Some((Some(100), Some(300))), None), 180.0);
    assert!(!t.logs.iter().any(|l| l.starts_with("180:")));
}

#[test]
fn stale_side_readings_are_unknown() {
    let mut t = T::new(cfg());
    t.input(In::SideMm {
        left: Some(100),
        right: Some(300),
    });
    // the readings above are > side_fresh_s old by the time the back-off ends
    assert_eq!(t.run_to_turn180(None, None), 180.0);
    assert!(
        t.logs
            .iter()
            .any(|l| l.starts_with("180: side ToFs unknown"))
    );
}

#[test]
fn tight_both_ways_warns() {
    // 440 mm hallway, robot 30 mm left of centre: left spin 190 - 219 < 0, right spin tail
    // 190 - 181 = 9 < min_margin 10
    let mut t = T::new(cfg());
    assert_eq!(t.run_to_turn180(Some((Some(90), Some(150))), None), -180.0);
    let l = t.logs.iter().find(|l| l.starts_with("180: room")).unwrap();
    assert!(
        l.ends_with("turning right (route said left): predicted margin 9 mm is under 10"),
        "{l}"
    );
}

#[test]
fn carried_bottle_counts_only_below_the_wall_tops() {
    let t = Turn180Cfg::default();
    // armgeo bottle_carry: lowest point 313 > 250 + 40: passes over, the body nose decides
    assert_eq!(t.sweep_for(true), t.sweep_mm);
    assert_eq!(
        t.margins(300.0, 300.0, true),
        (300.0 - 219.3, 300.0 - 219.3)
    );
    let low = Turn180Cfg {
        carry_low_z_mm: 200.0,
        ..Turn180Cfg::default()
    };
    assert_eq!(low.sweep_for(false), low.sweep_mm);
    assert_eq!(low.sweep_for(true), low.carry_reach_mm);
    let (l, r) = low.margins(350.0, 250.0, true);
    assert!(
        (l - (350.0 - 322.0)).abs() < 1e-9 && (r - (250.0 - 322.0)).abs() < 1e-9,
        "{l} {r}"
    );
}

#[test]
fn side_room_from_raw_readings_and_heading() {
    let tof = TofCfg::default();
    assert_eq!(tof.side_room(150, 150, 0.0), (250.0, 250.0));
    // no target = far
    assert_eq!(tof.side_room(4000, 150, 0.0).0, 2100.0);
    // 10 deg left of the hallway: the left beam runs long, the left sensor sits further forward
    let (l, r) = tof.side_room(150, 150, 10.0);
    let (c, s) = (10f64.to_radians().cos(), 10f64.to_radians().sin());
    assert!((l - (250.0 * c + 60.0 * s)).abs() < 1e-9 && (r - (250.0 * c - 60.0 * s)).abs() < 1e-9);
}

#[test]
fn robot_toml_turn180_matches_the_carry_pose() {
    let p = concat!(env!("CARGO_MANIFEST_DIR"), "/../../../../config/robot.toml");
    let c = RobotCfg::from_toml_str(&std::fs::read_to_string(p).unwrap()).unwrap();
    let t = &c.turn180;
    assert!(t.choose_side);
    // [robot] spin_radius_mm 219: the nose's swept radius (sim footprint corner (90, 200))
    assert!((215.0..=230.0).contains(&t.sweep_mm), "{t:?}");
    assert_eq!(c.tof.left.x_mm, -100.0);
    assert_eq!(c.tof.right.x_mm, 100.0);
    // the carry pose holds the bottle above the walls (tools/arm/test_carry_reach.py
    // checks these numbers against armgeo)
    assert!(
        t.carry_low_z_mm >= t.wall_height_mm + t.z_margin_mm,
        "{t:?}"
    );
}
