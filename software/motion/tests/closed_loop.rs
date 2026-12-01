//! Closed-loop tests: g5-motion Device against a small kinematic plant (diff drive with motor
//! lag, wheel mismatch, encoder quantisation, gyro bias/mount error, ray-cast ToFs, corridor).
use g5_motion::{Device, Output, Sample};
use g5_protocol::*;

const DEG: f32 = core::f32::consts::PI / 180.0;

#[derive(Clone)]
struct World {
    /// Corridor walls x = -half and x = +half (world frame, corridor along +Y), with optional
    /// gaps [y0, y1] in the left / right wall, and an optional end wall at y = end.
    half: f32,
    left_gap: Option<(f32, f32)>,
    right_gap: Option<(f32, f32)>,
    end: Option<f32>,
    /// Obstacle segment straight across at this y (front emergency tests).
    no_walls: bool,
    /// Round object (bottle): centre x, y and radius, mm.
    bottle: Option<(f32, f32, f32)>,
    /// Front ToF cone, full angle deg (0 = one ray): the reading is the min over the cone, as
    /// the sim's VL53L4CD model (18 deg).
    front_cone_deg: f32,
    /// Rays in the front cone (0 = 19, smooth; the sim casts 5) and extra front ToF noise, mm
    /// (the sim: 2 mm + 1 % of range, ~4 mm at a bottle 200 mm from the sensor).
    front_rays: usize,
    front_noise_mm: f32,
}

impl World {
    fn corridor() -> Self {
        Self {
            half: 250.0,
            left_gap: None,
            right_gap: None,
            end: None,
            no_walls: false,
            bottle: None,
            front_cone_deg: 0.0,
            front_rays: 0,
            front_noise_mm: 0.0,
        }
    }
    fn open() -> Self {
        Self {
            no_walls: true,
            ..Self::corridor()
        }
    }
    /// Distance along the ray from (px, py) with direction (dx, dy); None = nothing within range.
    fn cast(&self, px: f32, py: f32, dx: f32, dy: f32) -> Option<f32> {
        let mut best: Option<f32> = None;
        let mut take = |t: f32| {
            if t > 0.0 && best.is_none_or(|b| t < b) {
                best = Some(t);
            }
        };
        if !self.no_walls {
            for (xw, gap) in [(-self.half, self.left_gap), (self.half, self.right_gap)] {
                if dx.abs() > 1e-6 {
                    let t = (xw - px) / dx;
                    let y = py + t * dy;
                    let in_gap = gap.is_some_and(|(a, b)| y > a && y < b);
                    if !in_gap {
                        take(t);
                    }
                }
            }
        }
        if let Some((cx, cy, r)) = self.bottle {
            // ray / circle: |p + t d - c| = r, d unit
            let (ox, oy) = (px - cx, py - cy);
            let b = ox * dx + oy * dy;
            let c = ox * ox + oy * oy - r * r;
            let disc = b * b - c;
            if disc >= 0.0 {
                take(-b - disc.sqrt());
            }
        }
        if let Some(e) = self.end {
            if dy.abs() > 1e-6 {
                let t = (e - py) / dy;
                take(t);
            }
        }
        best
    }
}

struct Plant {
    x: f32,
    y: f32,
    th: f32,     // world heading of robot +Y, CCW+, rad
    v: [f32; 2], // wheel ground speeds mm/s
    travel: [f64; 2],
    // truth
    diam: [f32; 2],
    cpr: [f32; 2],
    gain: [f32; 2],
    locked: [bool; 2],
    gyro_bias: f32,
    gyro_scale: f32,
    imu_roll: f32,
    has_imu: bool,
    tof_pose: [(f32, f32, f32); 3],
    tof_offset_err: [f32; 3], // reading = true + err
    track: f32,
    world: World,
    seed: u32,
    t_us: u64,
    /// ToF readings held between sensor updates (sensors at 50 Hz, loop at 100 Hz).
    tof_hold: [Option<u16>; 3],
    tick_n: u32,
    /// Command lag (driver + PWM + motor electrical): outputs reach the motors this many
    /// 10 ms ticks late (M3: turns must settle with 30-80 ms lag).
    delay: std::collections::VecDeque<Output>,
    delay_n: usize,
}

impl Plant {
    fn new(world: World) -> Self {
        Self {
            x: 0.0,
            y: 0.0,
            th: 0.0,
            v: [0.0; 2],
            travel: [0.0; 2],
            diam: [69.85; 2],
            cpr: [560.0; 2],
            gain: [1.0; 2],
            locked: [false; 2],
            gyro_bias: 0.0,
            gyro_scale: 1.0,
            imu_roll: 0.0,
            has_imu: true,
            tof_pose: [
                (-100.0, 60.0, 90.0 * DEG),
                (0.0, 211.8, 0.0),
                (100.0, 60.0, -90.0 * DEG),
            ],
            tof_offset_err: [0.0; 3],
            track: 264.0,
            world,
            seed: 12345,
            t_us: 0,
            tof_hold: [None; 3],
            tick_n: 0,
            delay: Default::default(),
            delay_n: 5,
        }
    }
    fn noise(&mut self, amp: f32) -> f32 {
        self.seed = self.seed.wrapping_mul(1_103_515_245).wrapping_add(12345);
        ((self.seed >> 8) as f32 / (1u32 << 24) as f32 - 0.5) * 2.0 * amp
    }
    fn sample(&mut self) -> Sample {
        // encoders: raw, right inverted (as the real wiring: ENC_RIGHT_INVERT)
        let c = |i: usize, s: &Self| {
            (s.travel[i] / (core::f64::consts::PI * s.diam[i] as f64) * s.cpr[i] as f64).floor()
                as i32
        };
        let enc = [c(0, self), -c(1, self)];
        let fresh = self.tick_n.is_multiple_of(2);
        self.tick_n += 1;
        let mut tof = [None; 3];
        for (i, slot) in tof.iter_mut().enumerate() {
            if !fresh {
                *slot = self.tof_hold[i];
                continue;
            }
            let (sx, sy, yaw) = self.tof_pose[i];
            let (s, co) = (self.th.sin(), self.th.cos());
            let px = self.x + sx * co - sy * s;
            let py = self.y + sx * s + sy * co;
            let a = self.th + yaw;
            let cone = if i == 1 {
                self.world.front_cone_deg * DEG
            } else {
                0.0
            };
            let k = match self.world.front_rays {
                n if i == 1 && n > 1 => n - 1,
                _ => 18,
            };
            let r = (0..=k)
                .filter_map(|j| {
                    let b = a + cone * (j as f32 / k as f32 - 0.5);
                    self.world.cast(px, py, -b.sin(), b.cos())
                })
                .reduce(f32::min);
            let mut n = self.noise(2.0);
            if i == 1 && self.world.front_noise_mm > 0.0 {
                n += self.noise(self.world.front_noise_mm);
            }
            *slot = Some(match r {
                Some(r) if r < 1300.0 => (r + self.tof_offset_err[i] + n).max(0.0) as u16,
                _ => 4000, // fw: no target
            });
        }
        if fresh {
            self.tof_hold = tof;
        }
        let w_true = (self.v[1] - self.v[0]) / self.track; // rad/s
        let gyro = self.has_imu.then(|| {
            (w_true / DEG) * self.imu_roll.cos() / self.gyro_scale
                + self.gyro_bias
                + self.noise(0.05)
        });
        Sample {
            t_us: self.t_us,
            enc,
            tof_mm: tof,
            gyro_z_dps: gyro,
            link_ok: true,
            tof_new: [fresh; 3],
        }
    }
    fn step(&mut self, o: Output, dt: f32) {
        self.delay.push_back(o);
        let o = if self.delay.len() > self.delay_n {
            self.delay.pop_front().unwrap_or_default()
        } else {
            Output::default()
        };
        // raw duty -> forward duty (right motor wired inverted: MOTOR_RIGHT_INVERT)
        let u = [
            o.duty[0] as f32 / MOTOR_FULL as f32,
            -(o.duty[1] as f32) / MOTOR_FULL as f32,
        ];
        for i in 0..2 {
            let mag = (u[i].abs() - 0.10).max(0.0) / 1.25 * 1000.0 * self.gain[i];
            let target = if self.locked[i] {
                0.0
            } else {
                mag.copysign(u[i])
            };
            let tau = if o.brake { 0.02 } else { 0.05 };
            self.v[i] += (target - self.v[i]) * (dt / tau).min(1.0);
            self.travel[i] += (self.v[i] * dt) as f64;
        }
        let v = 0.5 * (self.v[0] + self.v[1]);
        let w = (self.v[1] - self.v[0]) / self.track;
        self.x += -v * self.th.sin() * dt;
        self.y += v * self.th.cos() * dt;
        self.th += w * dt;
        self.t_us += (dt * 1e6) as u64;
    }
}

struct Run {
    d: Device,
    p: Plant,
    msgs: Vec<DevMsg>,
}

impl Run {
    fn new(world: World) -> Self {
        let mut r = Run {
            d: Device::new(),
            p: Plant::new(world),
            msgs: vec![],
        };
        // the plant's ToFs see real ranges (no film): ToF legs allowed; keeps PARAMS_DEFAULT
        r.d.params
            .set_internal(Param::TofRangeTrusted, 1.0)
            .unwrap();
        r.tick(); // latch encoders
        r
    }
    fn send(&mut self, m: HostMsg) -> AckResult {
        let msgs = &mut self.msgs;
        self.d.on_msg(self.p.t_us, &m, &mut |x| msgs.push(x))
    }
    fn set(&mut self, k: Param, v: f32) {
        assert_eq!(
            self.send(HostMsg::SetParam { key: k, value: v }),
            AckResult::Ok
        );
    }
    fn tick(&mut self) -> Output {
        let s = self.p.sample();
        let msgs = &mut self.msgs;
        let o = self.d.tick(&s, &mut |x| msgs.push(x));
        self.p.step(o, 0.01);
        o
    }
    fn leg_done(&self) -> Option<(u16, LegResult, i32, i32, u32)> {
        self.msgs.iter().rev().find_map(|m| match *m {
            DevMsg::LegDone {
                id,
                result,
                dist_mm,
                yaw_cdeg,
                ms,
            } => Some((id, result, dist_mm, yaw_cdeg, ms)),
            _ => None,
        })
    }
    fn dones(&self) -> usize {
        self.msgs
            .iter()
            .filter(|m| matches!(m, DevMsg::LegDone { .. }))
            .count()
    }
    /// Tick until a LegDone arrives (or max_s). Calls f every tick.
    fn run_leg(
        &mut self,
        max_s: f32,
        mut f: impl FnMut(&mut Run),
    ) -> (u16, LegResult, i32, i32, u32) {
        let n0 = self.dones();
        for _ in 0..(max_s * 100.0) as usize {
            self.tick();
            f(self);
            if self.dones() > n0 {
                return self.leg_done().unwrap();
            }
        }
        panic!(
            "leg did not end in {max_s} s; plant x={} y={} th={}",
            self.p.x,
            self.p.y,
            self.p.th / DEG
        );
    }
    /// Settle the plant after a leg (brake window).
    fn idle(&mut self, s: f32) {
        for _ in 0..(s * 100.0) as usize {
            self.tick();
        }
    }
}

fn leg(id: u16, kind: LegKind, speed: u16, timeout_ms: u32, max_dist_mm: u16) -> HostMsg {
    HostMsg::Leg(Leg {
        id,
        kind,
        speed_mm_s: speed,
        timeout_ms,
        max_dist_mm,
    })
}

/// Plant with 3 % wheel mismatch, 5 deg IMU mount error + bias + 2 % gyro scale, 10 mm ToF
/// offset errors, track/diameter truth off nominal, and params corrected to match (as after
/// calibration P1..P10).
fn calibrated(world: World) -> Run {
    let mut r = Run::new(world);
    r.p.gain = [1.0, 0.97];
    r.p.imu_roll = 5.0 * DEG;
    r.p.gyro_bias = 0.4;
    r.p.gyro_scale = 1.02;
    r.p.tof_offset_err = [10.0, -10.0, 10.0];
    r.p.diam = [70.3, 69.6];
    r.p.track = 250.0;
    r.set(Param::ImuMountRollDeg, 5.0);
    r.set(Param::ImuGyroBiasDps, 0.4);
    r.set(Param::ImuGyroScale, 1.02);
    r.set(Param::TofLeftOffsetMm, -10.0);
    r.set(Param::TofFrontOffsetMm, 10.0);
    r.set(Param::TofRightOffsetMm, -10.0);
    r.set(Param::DriveWheelDiameterLeftMm, 70.3);
    r.set(Param::DriveWheelDiameterRightMm, 69.6);
    r.set(Param::DriveTrackWidthMm, 250.0);
    r
}

#[test]
fn corridor_follow_converges_to_centre() {
    for side in [
        WallSide::Auto,
        WallSide::Both,
        WallSide::Left,
        WallSide::Right,
    ] {
        let mut r = calibrated(World::corridor());
        r.p.x = 60.0; // 60 mm right of centre, heading aligned with ZeroHeading
        r.p.th = 0.0;
        let mut max_after = 0.0f32;
        r.send(leg(
            1,
            LegKind::FollowWall {
                side,
                setpoint_mm: 0,
                stop: StopCond::Distance { mm: 3000 },
            },
            250,
            20000,
            0,
        ));
        let done = r.run_leg(20.0, |r| {
            if r.p.y > 1500.0 {
                max_after = max_after.max(r.p.x.abs());
            }
        });
        assert_eq!(done.1, LegResult::Done, "{side:?}");
        assert!(max_after < 15.0, "{side:?}: |x| after 1.5 m = {max_after}");
        assert!((done.2 - 3000).abs() <= 15, "{side:?}: dist {}", done.2);
        assert!((r.p.y - 3000.0).abs() < 40.0, "{side:?}: true y {}", r.p.y);
        assert!(
            r.p.th.abs() < 3.0 * DEG,
            "{side:?}: heading {}",
            r.p.th / DEG
        );
    }
}

#[test]
fn misaligned_start_wall_trim() {
    // Robot placed 4 deg off the corridor but the device thinks it is aligned (yaw 0 at boot):
    // the wall trim must find the corridor axis.
    let mut r = calibrated(World::corridor());
    r.p.x = 40.0;
    r.p.th = 4.0 * DEG;
    r.send(leg(
        1,
        LegKind::FollowWall {
            side: WallSide::Auto,
            setpoint_mm: 0,
            stop: StopCond::Distance { mm: 4000 },
        },
        250,
        30000,
        0,
    ));
    let mut max_after = 0.0f32;
    r.run_leg(30.0, |r| {
        if r.p.y > 3000.0 {
            max_after = max_after.max(r.p.x.abs());
        }
    });
    assert!(max_after < 10.0, "|x| after 3 m = {max_after}");
    // heading estimate now matches the corridor
    assert!(
        (r.d.yaw_deg() - r.p.th / DEG).abs() < 1.5,
        "yaw {} vs true {}",
        r.d.yaw_deg(),
        r.p.th / DEG
    );
}

#[test]
fn one_wall_setpoint() {
    // only a left wall at 250; hold 180 mm from it
    let mut r = calibrated(World::corridor());
    r.p.world.right_gap = Some((-1e9, 1e9));
    r.send(leg(
        2,
        LegKind::FollowWall {
            side: WallSide::Left,
            setpoint_mm: 180,
            stop: StopCond::Distance { mm: 2500 },
        },
        250,
        0,
        0,
    ));
    let mut last = 0.0;
    r.run_leg(20.0, |r| last = r.p.x);
    // left wall at x = -250 -> target x = -70
    assert!((last + 70.0).abs() < 15.0, "x = {last}");
}

#[test]
fn straight_without_walls_holds_heading() {
    let mut r = calibrated(World::open());
    let d = r.send(leg(
        3,
        LegKind::Straight {
            stop: StopCond::Distance { mm: 2000 },
        },
        300,
        0,
        0,
    ));
    assert_eq!(d, AckResult::Ok);
    let done = r.run_leg(20.0, |_| {});
    assert_eq!(done.1, LegResult::Done);
    assert!(r.p.th.abs() < 1.0 * DEG, "heading {}", r.p.th / DEG);
    assert!(r.p.x.abs() < 30.0, "drift {}", r.p.x);
}

#[test]
fn turns_within_1_5_deg() {
    let mut r = calibrated(World::open());
    let mut id = 10;
    let mut expect = 0.0f32;
    for deg in [90.0f32, -90.0, 180.0, -180.0, 90.0, 90.0] {
        id += 1;
        expect += deg;
        r.send(leg(
            id,
            LegKind::Turn {
                deg_c: (deg * 100.0) as i32,
            },
            0,
            0,
            0,
        ));
        let done = r.run_leg(8.0, |_| {});
        assert_eq!(done.1, LegResult::Done, "turn {deg}");
        r.idle(0.3);
        let err = (r.p.th / DEG - expect).abs();
        assert!(
            err < 1.5,
            "turn {deg}: true heading {} vs {expect}",
            r.p.th / DEG
        );
        assert!(
            ((done.3 as f32) / 100.0 - deg).abs() < 3.0,
            "reported yaw {}",
            done.3
        );
        assert!(
            done.4 < (1500.0 + 15.0 * deg.abs()) as u32,
            "turn {deg}: {} ms, err {err}",
            done.4
        );
    }
}

#[test]
fn turn_without_imu_uses_encoders() {
    let mut r = calibrated(World::open());
    r.p.has_imu = false;
    r.send(leg(20, LegKind::Turn { deg_c: 9000 }, 0, 0, 0));
    let done = r.run_leg(8.0, |_| {});
    assert_eq!(done.1, LegResult::Done);
    r.idle(0.3);
    assert!(
        (r.p.th / DEG - 90.0).abs() < 3.0,
        "heading {}",
        r.p.th / DEG
    );
    let mut t = Telemetry::default();
    r.d.telemetry(&mut t);
    assert_eq!(t.yaw_cdeg, None);
    assert_eq!(t.status & status::IMU_OK, 0);
}

#[test]
fn front_wall_stop_within_15_mm() {
    for speed in [150u16, 250, 350] {
        let mut r = calibrated(World::corridor());
        r.p.world.end = Some(2000.0);
        r.send(leg(
            30,
            LegKind::FollowWall {
                side: WallSide::Auto,
                setpoint_mm: 0,
                stop: StopCond::FrontWall { mm: 250 },
            },
            speed,
            0,
            0,
        ));
        let done = r.run_leg(20.0, |_| {});
        assert_eq!(done.1, LegResult::Done, "speed {speed}");
        r.idle(0.5);
        let gap = 2000.0 - r.p.y;
        assert!(
            (gap - 250.0).abs() < 15.0,
            "speed {speed}: axle to wall {gap}"
        );
    }
}

#[test]
fn front_emergency_stop() {
    // obstacle closer than the stop target: hard stop TooClose before contact
    let mut r = calibrated(World::corridor());
    r.p.world.end = Some(600.0);
    r.send(leg(
        31,
        LegKind::FollowWall {
            side: WallSide::Auto,
            setpoint_mm: 0,
            stop: StopCond::Distance { mm: 3000 },
        },
        300,
        0,
        0,
    ));
    let done = r.run_leg(20.0, |_| {});
    r.idle(0.5);
    let front_gap = 600.0 - (r.p.y + 211.8);
    assert!(front_gap > 5.0, "hit the wall: {front_gap}");
    assert!(matches!(done.1, LegResult::TooClose), "{:?}", done.1);
    // veto disabled: still the hard stop at safety.front_stop_mm
    let mut r = calibrated(World::corridor());
    r.p.world.end = Some(600.0);
    r.set(Param::SafetyTooCloseEnable, 0.0);
    r.send(leg(
        32,
        LegKind::Straight {
            stop: StopCond::None,
        },
        150,
        0,
        0,
    ));
    let done = r.run_leg(20.0, |_| {});
    assert_eq!(done.1, LegResult::TooClose);
    r.idle(0.5);
    assert!(600.0 - (r.p.y + 211.8) > 0.0);
}

#[test]
fn side_open_stop() {
    let mut r = calibrated(World::corridor());
    r.p.world.left_gap = Some((1000.0, 1500.0));
    r.send(leg(
        33,
        LegKind::FollowWall {
            side: WallSide::Right,
            setpoint_mm: 0,
            stop: StopCond::SideOpen {
                side: WallSide::Left,
                min_mm: 0,
            },
        },
        250,
        0,
        0,
    ));
    let done = r.run_leg(20.0, |_| {});
    assert_eq!(done.1, LegResult::Done);
    // the left sensor (60 mm ahead of the axle) sees the gap at y = 1000 - 60 (+ filter delay)
    assert!(r.p.y > 930.0 && r.p.y < 1000.0, "y {}", r.p.y);
}

#[test]
fn timeout_and_max_distance() {
    let mut r = calibrated(World::open());
    r.send(leg(
        40,
        LegKind::Straight {
            stop: StopCond::None,
        },
        200,
        1000,
        0,
    ));
    let d = r.run_leg(5.0, |_| {});
    assert_eq!(d.1, LegResult::Timeout);
    assert!(d.4 >= 1000 && d.4 < 1600, "{} ms", d.4);
    r.idle(0.5);
    r.send(leg(
        41,
        LegKind::Straight {
            stop: StopCond::None,
        },
        200,
        0,
        500,
    ));
    let d = r.run_leg(10.0, |_| {});
    assert_eq!(d.1, LegResult::MaxDistance);
    assert!(d.2 >= 500 && d.2 < 560, "{}", d.2);
    // a turn that cannot finish (wheel locked) times out or stalls, never runs forever
    r.idle(0.5);
    r.p.locked = [true, true];
    r.send(leg(42, LegKind::Turn { deg_c: 9000 }, 0, 0, 0));
    let d = r.run_leg(5.0, |_| {});
    assert!(
        matches!(d.1, LegResult::Stalled | LegResult::Timeout),
        "{:?}",
        d.1
    );
}

#[test]
fn stalled_wheel() {
    let mut r = calibrated(World::open());
    r.p.locked = [false, true];
    r.send(leg(
        43,
        LegKind::Straight {
            stop: StopCond::Distance { mm: 2000 },
        },
        250,
        0,
        0,
    ));
    let d = r.run_leg(5.0, |_| {});
    assert_eq!(d.1, LegResult::Stalled);
    let o = r.tick();
    assert_eq!(o.duty, [0, 0]);
}

#[test]
fn watchdog_rule_leg_continues_drive_stops() {
    let mut r = calibrated(World::open());
    r.send(leg(
        50,
        LegKind::Straight {
            stop: StopCond::Distance { mm: 500 },
        },
        250,
        0,
        0,
    ));
    for _ in 0..20 {
        r.tick();
    }
    let n0 = r.dones();
    // Pi goes quiet: watchdog trips every tick, the leg still ends on its own (inside the
    // safety.link_lost_max_mm = 600 bound)
    let d = r.run_leg(10.0, |r| r.d.watchdog_trip(r.p.t_us));
    assert_eq!(r.dones(), n0 + 1);
    assert_eq!(d.1, LegResult::Done);
    assert!((d.2 - 500).abs() <= 15);
    r.idle(0.5);
    assert_eq!(r.tick().duty, [0, 0], "holds still after the leg");

    // Drive stops at once on the watchdog
    r.send(HostMsg::Drive {
        v_mm_s: 200,
        w_cdeg_s: 0,
        ttl_ms: 500,
    });
    for _ in 0..30 {
        r.tick();
    }
    assert!(r.p.v[0] > 50.0);
    r.d.watchdog_trip(r.p.t_us);
    assert_eq!(r.tick().duty, [0, 0]);
    assert!(!r.d.drive_active());

    // raw SetMotors stops at once too, and expires on its own after 500 ms
    r.send(HostMsg::SetMotors {
        left: 3000,
        right: 3000,
    });
    let o = r.tick();
    assert_eq!(o.duty, [3000, -3000], "raw passes through with motor signs");
    r.d.watchdog_trip(r.p.t_us);
    assert_eq!(r.tick().duty, [0, 0]);
    r.send(HostMsg::SetMotors {
        left: 3000,
        right: 3000,
    });
    for _ in 0..49 {
        assert_ne!(r.tick().duty, [0, 0]);
    }
    r.idle(0.05);
    assert_eq!(r.tick().duty, [0, 0]);
}

#[test]
fn drive_ttl_and_veto() {
    let mut r = calibrated(World::corridor());
    r.send(HostMsg::Drive {
        v_mm_s: 250,
        w_cdeg_s: 0,
        ttl_ms: 300,
    });
    let mut t = Telemetry::default();
    r.tick();
    r.d.telemetry(&mut t);
    assert_ne!(t.status & status::DRIVE_ACTIVE, 0);
    r.idle(1.5);
    assert!(!r.d.drive_active());
    assert!(r.p.v[0].abs() < 5.0);
    // ttl is clamped to 500 ms
    r.send(HostMsg::Drive {
        v_mm_s: 250,
        w_cdeg_s: 0,
        ttl_ms: 60000,
    });
    r.idle(1.5);
    assert!(!r.d.drive_active());
    // forward into a wall: veto stops it before the front stop distance
    let mut r = calibrated(World::corridor());
    r.p.world.end = Some(500.0);
    for _ in 0..400 {
        r.send(HostMsg::Drive {
            v_mm_s: 300,
            w_cdeg_s: 0,
            ttl_ms: 300,
        });
        r.tick();
    }
    let f = 500.0 - (r.p.y + 211.8);
    assert!(f > 10.0 && f < 60.0, "front gap {f}");
    r.d.telemetry(&mut t);
    assert_ne!(t.status & status::TOO_CLOSE, 0);
    // reverse is allowed
    for _ in 0..50 {
        r.send(HostMsg::Drive {
            v_mm_s: -200,
            w_cdeg_s: 0,
            ttl_ms: 300,
        });
        r.tick();
    }
    assert!(500.0 - (r.p.y + 211.8) > f + 20.0);
}

#[test]
fn stop_and_abort() {
    let mut r = calibrated(World::open());
    r.send(leg(
        60,
        LegKind::Straight {
            stop: StopCond::None,
        },
        300,
        0,
        0,
    ));
    r.idle(1.0);
    r.send(HostMsg::Stop);
    assert_eq!(r.leg_done().unwrap().1, LegResult::Aborted);
    assert_eq!(r.tick().duty, [0, 0]);
    assert!(r.tick().brake);
    r.idle(1.0);
    r.send(leg(
        61,
        LegKind::Straight {
            stop: StopCond::None,
        },
        300,
        0,
        0,
    ));
    r.idle(1.5);
    let v0 = r.p.v[0];
    assert!(v0 > 200.0);
    r.send(HostMsg::LegAbort);
    let d = r.run_leg(3.0, |_| {});
    assert_eq!(d.0, 61);
    assert_eq!(d.1, LegResult::Aborted);
    assert!(r.p.v[0].abs() < 20.0);
    // new leg replaces an active one: the old one reports Aborted
    r.send(leg(
        62,
        LegKind::Straight {
            stop: StopCond::None,
        },
        300,
        0,
        0,
    ));
    r.idle(0.2);
    r.send(leg(63, LegKind::Turn { deg_c: 9000 }, 0, 0, 0));
    assert_eq!(r.leg_done().unwrap().0, 62);
    assert_eq!(r.leg_done().unwrap().1, LegResult::Aborted);
    // Arc is refused in v1
    r.send(leg(
        64,
        LegKind::Arc {
            radius_mm: 300,
            deg_c: 9000,
        },
        200,
        0,
        0,
    ));
    assert_eq!(r.leg_done().unwrap().0, 64);
    assert_eq!(r.leg_done().unwrap().1, LegResult::Refused);
}

#[test]
fn params_and_telemetry() {
    let mut r = Run::new(World::open());
    let mut t = Telemetry::default();
    r.d.telemetry(&mut t);
    assert_ne!(t.status & status::PARAMS_DEFAULT, 0);
    r.send(HostMsg::GetParams);
    assert_eq!(
        r.msgs
            .iter()
            .filter(|m| matches!(m, DevMsg::Param { .. }))
            .count(),
        Param::COUNT
    );
    assert_eq!(
        r.send(HostMsg::SetParam {
            key: Param::DriveTrackWidthMm,
            value: f32::NAN
        }),
        AckResult::BadArgument
    );
    r.set(Param::DriveTrackWidthMm, 250.0);
    r.d.telemetry(&mut t);
    assert_eq!(t.status & status::PARAMS_DEFAULT, 0);
    // leg telemetry
    r.send(leg(70, LegKind::Turn { deg_c: 9000 }, 0, 0, 0));
    r.idle(0.5); // settle 250 ms + 50 ms motor lag first
    r.d.telemetry(&mut t);
    assert_eq!(t.leg_id, 70);
    assert_eq!(t.leg_phase, 2);
    assert_ne!(t.status & status::LEG_ACTIVE, 0);
    assert!(t.yaw_cdeg.unwrap() > 0);
    assert!(t.gyro_z_cdps.unwrap() > 0);
    assert!(t.wheel_mm_s[1] > 0 && t.wheel_mm_s[0] < 0);
    // zero heading refused during a leg, fine after
    assert_eq!(r.send(HostMsg::ZeroHeading), AckResult::Refused);
    r.run_leg(5.0, |_| {});
    assert_eq!(r.send(HostMsg::ZeroHeading), AckResult::Ok);
    r.tick();
    assert!(r.d.yaw_deg().abs() < 0.5);
}

#[test]
fn gyro_calibrate_sets_bias() {
    let mut r = Run::new(World::open());
    r.p.gyro_bias = 0.8;
    assert_eq!(r.send(HostMsg::GyroCalibrate { ms: 1000 }), AckResult::Ok);
    r.idle(1.2);
    let b = r.msgs.iter().find_map(|m| match *m {
        DevMsg::Param {
            key: Param::ImuGyroBiasDps,
            value,
        } => Some(value),
        _ => None,
    });
    assert!((b.unwrap() - 0.8).abs() < 0.05, "{b:?}");
    // now a still robot does not drift
    r.send(HostMsg::ZeroHeading);
    r.idle(10.0);
    assert!(r.d.yaw_deg().abs() < 0.5, "drift {}", r.d.yaw_deg());
}

#[test]
fn manual_full_duty_reachable() {
    // Drive at the speed limit saturates the duty (the team: manual driving may use 100 %)
    let mut r = Run::new(World::open());
    let mut o = Output::default();
    for _ in 0..200 {
        r.send(HostMsg::Drive {
            v_mm_s: 2000,
            w_cdeg_s: 0,
            ttl_ms: 300,
        });
        o = r.tick();
    }
    assert_eq!(o.duty, [MOTOR_FULL, -MOTOR_FULL], "full duty after signs");
    // full-rate spin
    for _ in 0..200 {
        r.send(HostMsg::Drive {
            v_mm_s: 0,
            w_cdeg_s: 100_000,
            ttl_ms: 300,
        });
        o = r.tick();
    }
    assert!(o.duty[1] <= -9000 && o.duty[0] <= -9000, "{:?}", o.duty);
    // raw SetMotors full scale passes through
    r.send(HostMsg::SetMotors {
        left: MOTOR_FULL,
        right: -MOTOR_FULL,
    });
    assert_eq!(r.tick().duty, [MOTOR_FULL, MOTOR_FULL]);
}

#[test]
fn passes_side_openings_straight() {
    // gaps on the left then the right: the robot keeps the centre line through both
    let mut r = calibrated(World::corridor());
    r.p.world.left_gap = Some((800.0, 1300.0));
    r.p.world.right_gap = Some((1800.0, 2300.0));
    r.send(leg(
        80,
        LegKind::FollowWall {
            side: WallSide::Auto,
            setpoint_mm: 0,
            stop: StopCond::Distance { mm: 3000 },
        },
        250,
        0,
        0,
    ));
    let mut max_x = 0.0f32;
    let d = r.run_leg(20.0, |r| {
        if r.p.y > 300.0 {
            max_x = max_x.max(r.p.x.abs());
        }
    });
    assert_eq!(d.1, LegResult::Done);
    assert!(max_x < 15.0, "max |x| {max_x}");
}

#[test]
fn front_sensor_failure_ends_front_stop_leg() {
    let mut r = calibrated(World::corridor());
    r.p.world.end = Some(3000.0);
    r.send(leg(
        81,
        LegKind::FollowWall {
            side: WallSide::Auto,
            setpoint_mm: 0,
            stop: StopCond::FrontWall { mm: 250 },
        },
        250,
        0,
        0,
    ));
    r.idle(0.5);
    // front sensor stops answering (I2C failure): the fw passes None
    let n0 = r.dones();
    for _ in 0..200 {
        let mut s = r.p.sample();
        s.tof_mm[1] = None;
        let msgs = &mut r.msgs;
        let o = r.d.tick(&s, &mut |x| msgs.push(x));
        r.p.step(o, 0.01);
        if r.dones() > n0 {
            break;
        }
    }
    assert_eq!(r.leg_done().unwrap().1, LegResult::SensorLost);
}

#[test]
fn still_robot_does_not_drift_with_bias_error() {
    // param bias wrong by 0.3 deg/s; zero-velocity tracking keeps a parked robot's yaw steady
    let mut r = Run::new(World::open());
    r.p.gyro_bias = 0.3;
    r.idle(1.0);
    r.send(HostMsg::ZeroHeading);
    r.idle(30.0);
    assert!(r.d.yaw_deg().abs() < 0.5, "drift {}", r.d.yaw_deg());
}

#[test]
fn leg_timeout_is_clamped() {
    let mut r = calibrated(World::open());
    r.set(Param::LimitsLegTimeoutMaxMs, 2000.0);
    // no stop, no timeout, no max distance: still ends at the clamp
    r.send(leg(
        90,
        LegKind::Straight {
            stop: StopCond::None,
        },
        100,
        0,
        0,
    ));
    let d = r.run_leg(5.0, |_| {});
    assert_eq!(d.1, LegResult::Timeout);
    assert!(d.4 >= 2000 && d.4 < 2600, "{} ms", d.4);
    r.idle(0.5);
    r.send(leg(
        91,
        LegKind::Straight {
            stop: StopCond::None,
        },
        100,
        u32::MAX,
        0,
    ));
    let d = r.run_leg(5.0, |_| {});
    assert_eq!(d.1, LegResult::Timeout);
    assert!(d.4 < 2600);
    // default clamp is 30 s
    assert_eq!(Param::LimitsLegTimeoutMaxMs.default_value(), 30000.0);
}

#[test]
fn geometry_params_refused_while_moving() {
    let mut r = calibrated(World::open());
    r.send(leg(
        92,
        LegKind::Straight {
            stop: StopCond::Distance { mm: 500 },
        },
        200,
        0,
        0,
    ));
    r.idle(0.2);
    for k in [
        Param::DriveMotorSignLeft,
        Param::DriveEncoderSignRight,
        Param::DriveCountsPerRevLeft,
        Param::DriveWheelDiameterRightMm,
        Param::DriveTrackWidthMm,
        Param::ImuMountRollDeg,
    ] {
        assert_eq!(
            r.send(HostMsg::SetParam {
                key: k,
                value: 1.0f32.max(k.default_value())
            }),
            AckResult::Refused,
            "{}",
            k.name()
        );
    }
    // gains stay live
    assert_eq!(
        r.send(HostMsg::SetParam {
            key: Param::SpeedKp,
            value: 0.5
        }),
        AckResult::Ok
    );
    r.run_leg(10.0, |_| {});
    assert_eq!(
        r.send(HostMsg::SetParam {
            key: Param::DriveTrackWidthMm,
            value: 250.0
        }),
        AckResult::Ok
    );
    // also while Drive or raw SetMotors is active
    r.send(HostMsg::Drive {
        v_mm_s: 100,
        w_cdeg_s: 0,
        ttl_ms: 300,
    });
    assert_eq!(
        r.send(HostMsg::SetParam {
            key: Param::DriveMotorSignLeft,
            value: 1.0
        }),
        AckResult::Refused
    );
    r.send(HostMsg::SetMotors {
        left: 1000,
        right: 1000,
    });
    assert_eq!(
        r.send(HostMsg::SetParam {
            key: Param::DriveEncoderSignLeft,
            value: 1.0
        }),
        AckResult::Refused
    );
    r.send(HostMsg::Stop);
    assert_eq!(
        r.send(HostMsg::SetParam {
            key: Param::DriveEncoderSignLeft,
            value: 1.0
        }),
        AckResult::Ok
    );
}

/// 16 legs (8 corridor follows + 8 turns of 180) with a +-1 dps gyro bias the params do not
/// know and no GyroCalibrate: no wall touch and every turn within 2 deg.
#[test]
fn bias_without_calibration_corridor_and_turns() {
    for bias in [1.0f32, -1.0] {
        let mut r = Run::new(World::corridor());
        r.p.gyro_bias = bias;
        r.p.gain = [1.0, 0.97];
        r.idle(0.5); // robot placed, still
        let mut expect = 0.0f32;
        let mut id = 100;
        for i in 0..8 {
            id += 1;
            let mut max_x = 0.0f32;
            r.send(leg(
                id,
                LegKind::FollowWall {
                    side: WallSide::Auto,
                    setpoint_mm: 0,
                    stop: StopCond::Distance { mm: 1500 },
                },
                250,
                0,
                0,
            ));
            let d = r.run_leg(20.0, |r| max_x = max_x.max(r.p.x.abs()));
            assert_eq!(d.1, LegResult::Done, "bias {bias} leg {i}");
            // body half width 149 mm in a 500 mm corridor
            assert!(max_x < 60.0, "bias {bias} leg {i}: max |x| {max_x}");
            // spin radius 219 mm: a 180 at the corridor centre needs |x| < 31
            assert!(
                r.p.x.abs() < 25.0,
                "bias {bias} leg {i}: x at turn {}",
                r.p.x
            );
            id += 1;
            let deg = if i % 2 == 0 { 180.0f32 } else { -180.0 };
            expect += deg;
            r.send(leg(
                id,
                LegKind::Turn {
                    deg_c: (deg * 100.0) as i32,
                },
                0,
                0,
                0,
            ));
            let d = r.run_leg(10.0, |_| {});
            assert_eq!(d.1, LegResult::Done);
            r.idle(0.1);
            let err = r.p.th / DEG - expect;
            assert!(err.abs() < 2.0, "bias {bias} turn {i}: heading error {err}");
        }
    }
}

/// Open floor, no walls: square of 8 x (1 m straight + 90 turn) with an unknown 1 dps bias.
#[test]
fn bias_without_calibration_open_square() {
    for bias in [1.0f32, -1.0] {
        let mut r = Run::new(World::open());
        r.p.gyro_bias = bias;
        r.idle(0.5);
        let mut expect = 0.0f32;
        for i in 0..8u16 {
            r.send(leg(
                200 + 2 * i,
                LegKind::Straight {
                    stop: StopCond::Distance { mm: 1000 },
                },
                250,
                0,
                0,
            ));
            r.run_leg(10.0, |_| {});
            expect += 90.0;
            r.send(leg(201 + 2 * i, LegKind::Turn { deg_c: 9000 }, 0, 0, 0));
            r.run_leg(10.0, |_| {});
            r.idle(0.1);
            let err = r.p.th / DEG - expect;
            assert!(err.abs() < 2.0, "bias {bias} leg {i}: heading error {err}");
        }
    }
}

#[test]
fn object_approach_creeps_to_a_close_reading() {
    let mut r = calibrated(World::corridor());
    r.p.world.end = Some(1000.0); // the "bottle" face
    r.send(leg(
        300,
        LegKind::FollowWall {
            side: WallSide::Auto,
            setpoint_mm: 0,
            stop: StopCond::Object { mm: 9 },
        },
        250,
        0,
        0,
    ));
    let mut vmax = 0.0f32;
    let mut n = 0;
    let d = r.run_leg(30.0, |r| {
        n += 1;
        if n > 100 {
            // after the 1 s speed-loop transient
            vmax = vmax.max(0.5 * (r.p.v[0] + r.p.v[1]));
        }
    });
    // audit H-B: no ScanAim found an object before this leg, so the full safety.front_stop_mm
    // (25) applies, not object_stop_mm: it stops TooClose short of a wall-like face
    assert_eq!(d.1, LegResult::TooClose);
    r.idle(0.5);
    let front = 1000.0 - (r.p.y + 211.8);
    assert!(front > 18.0 && front < 40.0, "front reading at stop {front}");
    assert!(vmax <= 66.0, "object legs creep: {vmax}");
    // a side wall too close ends it TooClose even with the veto switched off
    let mut r = calibrated(World::corridor());
    r.set(Param::SafetyTooCloseEnable, 0.0);
    r.p.world.end = Some(1000.0);
    r.p.x = 125.0; // right sensor (100 mm right of the axle) ~ 25 mm from the wall
    r.send(leg(
        301,
        LegKind::Straight {
            stop: StopCond::Object { mm: 9 },
        },
        60,
        0,
        0,
    ));
    let d = r.run_leg(5.0, |_| {});
    assert_eq!(d.1, LegResult::TooClose);
}

#[test]
fn off_grid_heading_is_held_not_snapped() {
    // bottle approach turned 9.9 deg: the next straight keeps 9.9, not 0
    let mut r = calibrated(World::open());
    r.send(leg(310, LegKind::Turn { deg_c: 990 }, 0, 0, 0));
    r.run_leg(5.0, |_| {});
    r.send(leg(
        311,
        LegKind::Straight {
            stop: StopCond::Distance { mm: 800 },
        },
        200,
        0,
        0,
    ));
    r.run_leg(10.0, |_| {});
    assert!((r.p.th / DEG - 9.9).abs() < 1.5, "heading {}", r.p.th / DEG);
}

// ---- ScanAim (bottle aim) and Reverse ----

/// Open floor with a bottle (r = 32 mm) whose centre is `dist` mm from the axle at `bearing`
/// deg (CCW+, from the robot's start heading).
fn bottle_world(bearing: f32, dist: f32) -> World {
    let b = bearing * DEG;
    World {
        bottle: Some((-b.sin() * dist, b.cos() * dist, 32.0)),
        ..World::open()
    }
}

/// Bottle centre right of the robot's heading line, mm (+ = right).
fn bottle_lateral(r: &Run) -> f32 {
    let (cx, cy, _) = r.p.world.bottle.unwrap();
    let (s, c) = r.p.th.sin_cos();
    (cx - r.p.x) * c + (cy - r.p.y) * s
}

fn scan_aim(r: &mut Run, id: u16, hw_deg: f32) -> (u16, LegResult, i32, i32, u32) {
    r.send(leg(
        id,
        LegKind::ScanAim {
            half_width_cdeg: (hw_deg * 100.0) as u16,
            max_range_mm: 800,
        },
        0,
        0,
        0,
    ));
    r.run_leg(20.0, |_| {})
}

#[test]
fn scan_aim_finds_bottle_at_8_deg_then_object_approach_hits_centre() {
    for bearing in [8.0f32, -8.0, 3.0] {
        let dist = 550.0;
        let mut r = calibrated(bottle_world(bearing, dist));
        let d = scan_aim(&mut r, 1, 12.0);
        assert_eq!(d.1, LegResult::Done, "bearing {bearing}");
        let aim = r.p.th / DEG;
        assert!(
            (aim - bearing).abs() < 1.0,
            "bearing {bearing}: aimed at {aim}"
        );
        assert!(
            ((d.3 as f32) / 100.0 - bearing).abs() < 1.5,
            "reported {}",
            d.3
        );
        // closest reading: surface straight ahead of the sensor (550 - 211.8 - 32 = 306)
        assert!((d.2 - 306).abs() <= 12, "min reading {}", d.2);
        assert!(d.4 < 12_000, "{} ms", d.4);
        // then the bottle approach: the beam line passes the bottle centre within 8 mm
        r.send(leg(
            2,
            LegKind::Straight {
                stop: StopCond::Object { mm: 40 },
            },
            0,
            0,
            0,
        ));
        let a = r.run_leg(15.0, |_| {});
        assert_eq!(a.1, LegResult::Done, "approach {bearing}");
        let (cx, cy, _) = r.p.world.bottle.unwrap();
        let (s, c) = r.p.th.sin_cos();
        let lateral = (cx - r.p.x) * c + (cy - r.p.y) * s; // bottle centre right of the heading
        assert!(
            lateral.abs() < 8.0,
            "bearing {bearing}: off centre {lateral} mm"
        );
    }
}

#[test]
fn scan_aim_not_found_returns_to_start_heading() {
    let mut r = calibrated(bottle_world(35.0, 550.0));
    let d = scan_aim(&mut r, 3, 12.0);
    assert_eq!(d.1, LegResult::SensorLost);
    assert_eq!(d.2, 0);
    assert!((r.p.th / DEG).abs() < 1.5, "{}", r.p.th / DEG);
    // too far away is not found either
    let mut r = calibrated(bottle_world(5.0, 1500.0));
    assert_eq!(scan_aim(&mut r, 4, 12.0).1, LegResult::SensorLost);
}

#[test]
fn scan_aim_refused_without_trusted_tof_or_bad_width() {
    let mut r = calibrated(bottle_world(8.0, 550.0));
    r.d.params
        .set_internal(Param::TofRangeTrusted, 0.0)
        .unwrap();
    let k = LegKind::ScanAim {
        half_width_cdeg: 1200,
        max_range_mm: 800,
    };
    assert_eq!(r.send(leg(5, k, 0, 0, 0)), AckResult::Refused);
    r.d.params
        .set_internal(Param::TofRangeTrusted, 1.0)
        .unwrap();
    for hw in [0u16, 4501] {
        let k = LegKind::ScanAim {
            half_width_cdeg: hw,
            max_range_mm: 800,
        };
        assert_eq!(r.send(leg(6, k, 0, 0, 0)), AckResult::BadArgument);
    }
}

#[test]
fn reverse_backs_up_holding_heading() {
    // wall 15 mm in front of the front ToF: the front checks must not stop a reverse
    let mut r = calibrated(World {
        end: Some(211.8 + 15.0),
        ..World::open()
    });
    r.send(leg(7, LegKind::Reverse { mm: 150 }, 0, 0, 0));
    let d = r.run_leg(10.0, |_| {});
    assert_eq!(d.1, LegResult::Done);
    assert!((r.p.y + 150.0).abs() < 10.0, "y {}", r.p.y);
    assert!((d.2 + 150).abs() <= 10, "reported {}", d.2);
    assert!((r.p.th / DEG).abs() < 1.0, "heading {}", r.p.th / DEG);
    // speed capped at limits.reverse_speed_mm_s (asked 400): the ramp target is 120; the
    // wheel loop overshoots it with this plant's 100 ms lag, so check the mean and the peak
    r.send(leg(8, LegKind::Reverse { mm: 300 }, 400, 0, 0));
    let (mut vmax, y0, mut n) = (0.0f32, r.p.y, 0);
    while r.d.leg_active() {
        r.tick();
        n += 1;
        vmax = vmax.max(-(r.p.v[0] + r.p.v[1]) * 0.5);
    }
    let mean = (y0 - r.p.y) / (n as f32 * 0.01);
    assert!(mean < 120.0 && vmax < 170.0, "mean {mean} peak {vmax}");
    // beyond limits.reverse_max_mm
    assert_eq!(
        r.send(leg(9, LegKind::Reverse { mm: 301 }, 0, 0, 0)),
        AckResult::BadArgument
    );
}

#[test]
fn reverse_keeps_side_veto() {
    // corridor so narrow the side ToFs read < safety.side_stop_mm
    let mut r = calibrated(World {
        half: 125.0,
        ..World::corridor()
    });
    r.send(leg(10, LegKind::Reverse { mm: 150 }, 0, 0, 0));
    let d = r.run_leg(5.0, |_| {});
    assert_eq!(d.1, LegResult::TooClose);
}

/// sim finding 24: with the sim's 18 deg ToF cone the closest run is ~cone wide, so a bottle 8 deg
/// off at +-12 deg ran past the sweep edge and the aim fell 3.3 deg short. The sweep now goes
/// 6 deg further once when the run touches its end edge.
#[test]
fn scan_aim_wide_cone_bottle_8_deg_either_side() {
    for dist in [450.0f32, 550.0] {
        // +-10 deg needs more than the +-20 deg sweep cap (audit M-B) with an 18 deg cone
        for bearing in [8.0f32, -8.0, 0.0] {
            let mut w = bottle_world(bearing, dist);
            w.front_cone_deg = 18.0;
            let mut r = calibrated(w);
            let d = scan_aim(&mut r, 1, 12.0);
            assert_eq!(d.1, LegResult::Done, "bearing {bearing} at {dist}");
            let aim = r.p.th / DEG;
            let lat = bottle_lateral(&r);
            assert!(
                (aim - bearing).abs() < 1.0 && lat.abs() < 8.0,
                "bearing {bearing} at {dist}: aimed at {aim:.2}, bottle {lat:.1} mm off the line"
            );
        }
    }
}

/// sim finding 25 / sim scan_reverse: the sim's ToF (5 rays over 18 deg, ~4 mm noise) makes the
/// readings over the bottle a flat noisy band. The lowest single reading was a noise outlier and
/// one high reading split the band, so the "run" was a few readings around a random point: 6 deg
/// short in the sim. The run now uses median-of-5 readings and bridges 2-reading gaps, and the aim
/// is checked after it coasts out (nudged up to twice), as the stop is lead_ms-vs-motor dependent.
#[test]
fn scan_aim_sim_tof_model_noisy_5_rays() {
    for dist in [450.0f32, 550.0] {
        for bearing in [8.0f32, -8.0, 6.0, -4.0, 0.0] {
            let mut w = bottle_world(bearing, dist);
            w.front_cone_deg = 18.0;
            w.front_rays = 5;
            w.front_noise_mm = 4.0;
            let mut r = calibrated(w);
            let d = scan_aim(&mut r, 1, 12.0);
            assert_eq!(d.1, LegResult::Done, "bearing {bearing} at {dist}");
            let aim = r.p.th / DEG;
            let lat = bottle_lateral(&r);
            assert!(
                (aim - bearing).abs() < 1.0 && lat.abs() < 8.0,
                "bearing {bearing} at {dist}: aimed at {aim:.2}, bottle {lat:.1} mm off the line"
            );
        }
    }
}
