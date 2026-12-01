//! Regression tests from the safety review of the motion library.
//! Plant: diff drive, 800 mm/s at full duty, first-order motor lag (50 ms, 20 ms braking), real
//! encoder signs [+1, -1], gyro = true yaw rate, a front wall seen by ray cast. Each test first
//! reproduced a bug; now it asserts the fixed behaviour.
use g5_motion::{Device, Sample};
use g5_protocol::*;

const DEG: f32 = core::f32::consts::PI / 180.0;

struct P {
    x: f32,
    y: f32,
    th: f32,
    v: [f32; 2],
    travel: [f64; 2],
    motor_sign: [f32; 2],
    lag: f32,
    gyro: Option<f32>, // Some(x): gyro stuck at x deg/s
    gyro_ok: bool,
    front_ok: bool,
    front_raw: Option<u16>, // Some(r): front reads r whatever is there (film)
    side_raw: Option<u16>,  // Some(r): left side ToF reads r
    end_wall: Option<f32>,
    t_us: u64,
    link_ok: bool,
    min_front: f32,
    crashed: bool,
    max_rate_dps: f32,
    msgs: Vec<DevMsg>,
}

impl P {
    fn new() -> Self {
        P {
            x: 0.0,
            y: 0.0,
            th: 0.0,
            v: [0.0; 2],
            travel: [0.0; 2],
            motor_sign: [1.0, -1.0],
            lag: 0.05,
            gyro: None,
            gyro_ok: true,
            front_ok: true,
            front_raw: None,
            side_raw: None,
            end_wall: None,
            t_us: 0,
            link_ok: true,
            min_front: 1e9,
            crashed: false,
            max_rate_dps: 0.0,
            msgs: vec![],
        }
    }
    fn front(&mut self) -> Option<u16> {
        let (s, c) = self.th.sin_cos();
        let sy = self.y + 211.8 * c;
        let Some(yw) = self.end_wall else {
            return Some(4000);
        };
        if sy >= yw - 5.0 {
            self.crashed = true;
        }
        self.min_front = self.min_front.min(yw - sy);
        let _ = s;
        if c <= 1e-3 {
            return Some(4000);
        }
        let t = (yw - sy) / c;
        if t > 1200.0 {
            Some(4000)
        } else {
            Some(t.max(0.0) as u16)
        }
    }
    fn step(&mut self, d: &mut Device) -> (Option<LegResult>, [i16; 2]) {
        let dt = 0.01;
        let front = self.front();
        let front = self.front_raw.or(front);
        let mpc = core::f64::consts::PI * 69.85 / 560.0;
        let enc = [
            (self.travel[0] / mpc) as i32,
            (-self.travel[1] / mpc) as i32,
        ];
        let wz = (self.v[1] - self.v[0]) / 264.0; // rad/s
        self.max_rate_dps = self.max_rate_dps.max((wz / DEG).abs());
        let gyro = if self.gyro_ok {
            Some(self.gyro.unwrap_or(wz / DEG))
        } else {
            None
        };
        let s = Sample {
            t_us: self.t_us,
            enc,
            tof_mm: [
                Some(self.side_raw.unwrap_or(4000)),
                if self.front_ok { front } else { None },
                Some(4000),
            ],
            gyro_z_dps: gyro,
            link_ok: self.link_ok,
            tof_new: [true; 3],
        };
        let mut res = None;
        let msgs = &mut self.msgs;
        let o = d.tick(&s, &mut |m| {
            if let DevMsg::LegDone { result, .. } = m {
                res = Some(result)
            }
            msgs.push(m);
        });
        for i in 0..2 {
            let target = o.duty[i] as f32 / 10000.0 * self.motor_sign[i] * 800.0;
            let tau = if o.brake { 0.02 } else { self.lag };
            self.v[i] += (target - self.v[i]) * (dt / tau).min(1.0);
            self.travel[i] += (self.v[i] * dt) as f64;
        }
        let vv = 0.5 * (self.v[0] + self.v[1]);
        self.th += wz * dt;
        self.x += -self.th.sin() * vv * dt;
        self.y += self.th.cos() * vv * dt;
        self.t_us += 10_000;
        (res, o.duty)
    }
    /// Step until LegDone (or n ticks); returns (result, ticks).
    fn run(&mut self, d: &mut Device, n: usize) -> (Option<LegResult>, usize) {
        let mut k = 0;
        while k < n {
            k += 1;
            if let (Some(r), _) = self.step(d) {
                return (Some(r), k);
            }
        }
        (None, k)
    }
}

fn msg(d: &mut Device, t: u64, m: HostMsg) -> AckResult {
    d.on_msg(t, &m, &mut |_| {})
}
fn leg(id: u16, kind: LegKind, timeout_ms: u32, max_dist_mm: u16) -> HostMsg {
    leg_v(id, kind, 250, timeout_ms, max_dist_mm)
}
fn leg_v(id: u16, kind: LegKind, speed: u16, timeout_ms: u32, max_dist_mm: u16) -> HostMsg {
    HostMsg::Leg(Leg {
        id,
        kind,
        speed_mm_s: speed,
        timeout_ms,
        max_dist_mm,
    })
}
/// Device with ToF ranges trusted (film removed) or not (the default).
fn dev(trusted: bool) -> Device {
    let mut d = Device::new();
    if trusted {
        d.params.set_internal(Param::TofRangeTrusted, 1.0).unwrap();
    }
    d
}
const STRAIGHT_NONE: LegKind = LegKind::Straight {
    stop: StopCond::None,
};

// ---- C3 + H1: validation ----

#[test]
fn c3_negative_duty_slew_refused() {
    let mut d = dev(false);
    let r = msg(
        &mut d,
        0,
        HostMsg::SetParam {
            key: Param::DriveDutySlew,
            value: -8.0,
        },
    );
    assert_eq!(r, AckResult::BadArgument);
    assert_eq!(d.params.get(Param::DriveDutySlew), 8.0);
    let mut p = P::new();
    let mut last = [0; 2];
    for k in 0..40 {
        if k % 10 == 0 {
            msg(
                &mut d,
                p.t_us,
                HostMsg::Drive {
                    v_mm_s: 0,
                    w_cdeg_s: 0,
                    ttl_ms: 300,
                },
            );
        }
        last = p.step(&mut d).1;
    }
    assert_eq!(last, [0, 0]);
}

#[test]
fn h1_dangerous_params_refused_mid_leg_value_unchanged() {
    let mut d = dev(false);
    msg(&mut d, 0, leg(1, STRAIGHT_NONE, 0, 0));
    assert!(d.leg_active());
    let cases: &[(Param, f32)] = &[
        (Param::SpeedKp, -50.0),
        (Param::SpeedKi, -1.0e5),
        (Param::DriveKv, -10.0),
        (Param::HeadingKp, -1.0e5),
        (Param::ImuGyroScale, -1.0),
        (Param::ImuGyroBiasDps, 1.0e5),
        (Param::TofFrontOffsetMm, 1.0e5),
        (Param::TofFrontYawDeg, 180.0),
        (Param::SafetyObjectStopMm, -1000.0),
        (Param::LimitsObjectSpeedMmS, 1.0e6),
        (Param::LimitsLegTimeoutMaxMs, 600000.0),
        (Param::WallMaxAngleDeg, 1.0e5),
        (Param::LegSettleMs, -1.0e5),
        (Param::SafetyStallDuty, 1.0),
        (Param::SafetySensorTimeoutMs, 5000.0),
        (Param::LimitsDriveTtlMaxMs, 5000.0),
        (Param::DriveMotorSignLeft, -3.0),
    ];
    for &(k, v) in cases {
        let before = d.params.get(k);
        let r = msg(&mut d, 0, HostMsg::SetParam { key: k, value: v });
        assert_ne!(r, AckResult::Ok, "{} = {v}", k.name());
        assert_eq!(d.params.get(k), before, "{}", k.name());
    }
    // stopped: a sign key takes exactly +-1 only
    msg(&mut d, 0, HostMsg::Stop);
    let set = |d: &mut Device, v| {
        msg(
            d,
            0,
            HostMsg::SetParam {
                key: Param::DriveMotorSignLeft,
                value: v,
            },
        )
    };
    assert_eq!(set(&mut d, -3.0), AckResult::BadArgument);
    assert_eq!(set(&mut d, 0.0), AckResult::BadArgument);
    assert_eq!(d.params.get(Param::DriveMotorSignLeft), 1.0);
    assert_eq!(set(&mut d, -1.0), AckResult::Ok);
    assert_eq!(d.params.get(Param::DriveMotorSignLeft), -1.0);
}

#[test]
fn h1_gyro_scale_flip_mid_turn_refused() {
    let mut d = dev(false);
    let mut p = P::new();
    msg(&mut d, 0, leg(2, LegKind::Turn { deg_c: 9000 }, 0, 0));
    for _ in 0..40 {
        p.step(&mut d);
    }
    let r = msg(
        &mut d,
        p.t_us,
        HostMsg::SetParam {
            key: Param::ImuGyroScale,
            value: -1.0,
        },
    );
    assert_ne!(r, AckResult::Ok);
    let (res, _) = p.run(&mut d, 3000);
    assert_eq!(res, Some(LegResult::Done));
    assert!((p.th / DEG - 90.0).abs() < 2.0, "{}", p.th / DEG);
}

// ---- M1: wheel against its command, turn bounded by encoder travel ----

#[test]
fn m1_wrong_motor_sign_turn_faults_fast() {
    for max_dist in [0u16, 400] {
        let mut d = dev(true);
        let mut p = P::new();
        p.motor_sign = [-1.0, -1.0]; // left motor wired the other way than the param says
        p.end_wall = Some(211.8 + 300.0);
        msg(
            &mut d,
            0,
            leg(3, LegKind::Turn { deg_c: 9000 }, 0, max_dist),
        );
        let (res, n) = p.run(&mut d, 3000);
        assert_eq!(res, Some(LegResult::Stalled), "max_dist {max_dist}");
        assert!(n * 10 < 1000, "{} ms", n * 10);
        assert!(p.y.abs() < 80.0 && !p.crashed, "moved {}", p.y);
        assert!(p.msgs.iter().any(|m| matches!(
            m,
            DevMsg::Fault {
                code: FaultCode::WrongDirection,
                detail: 0
            }
        )));
    }
}

#[test]
fn m1_wrong_sign_on_drive_and_raw_stops() {
    for raw in [false, true] {
        let mut d = dev(false);
        let mut p = P::new();
        p.motor_sign = [-1.0, -1.0];
        let mut stopped_at = None;
        for k in 0..100 {
            if k % 10 == 0 && stopped_at.is_none() {
                let m = if raw {
                    HostMsg::SetMotors {
                        left: 4000,
                        right: 4000,
                    }
                } else {
                    HostMsg::Drive {
                        v_mm_s: 300,
                        w_cdeg_s: 0,
                        ttl_ms: 300,
                    }
                };
                msg(&mut d, p.t_us, m);
            }
            p.step(&mut d);
            if stopped_at.is_none()
                && p.msgs.iter().any(|m| {
                    matches!(
                        m,
                        DevMsg::Fault {
                            code: FaultCode::WrongDirection,
                            ..
                        }
                    )
                })
            {
                stopped_at = Some(k);
                assert_eq!(d.output().duty, [0, 0]);
            }
        }
        assert!(
            stopped_at.is_some_and(|k| k < 50),
            "raw {raw}: {stopped_at:?}"
        );
    }
}

#[test]
fn m1_turn_bounded_by_encoder_travel() {
    // gyro stuck at 0 (bad IMU): the heading never moves, the encoders show the spin
    let mut d = dev(false);
    let mut p = P::new();
    p.gyro = Some(0.0);
    msg(&mut d, 0, leg(4, LegKind::Turn { deg_c: 9000 }, 0, 0));
    let (res, _) = p.run(&mut d, 5000);
    assert_eq!(res, Some(LegResult::MaxDistance));
    let yaw = p.th / DEG;
    assert!(yaw > 90.0 && yaw < 190.0, "spun {yaw} deg");
}

// ---- H2: link lost mid-leg; max_dist 0 ----

#[test]
fn h2_link_lost_leg_bounded() {
    let mut d = dev(false);
    let mut p = P::new();
    msg(&mut d, 0, leg(5, STRAIGHT_NONE, 0, 0));
    for _ in 0..100 {
        p.step(&mut d);
    }
    let y0 = p.y;
    p.link_ok = false;
    let (res, _) = p.run(&mut d, 100_000);
    assert_eq!(res, Some(LegResult::MaxDistance));
    let more = p.y - y0;
    assert!(
        more > 500.0 && more < 700.0,
        "drove {more} mm after the link went"
    );
}

#[test]
fn h2_max_dist_zero_uses_default_bound() {
    let mut d = dev(false);
    let mut p = P::new();
    msg(&mut d, 0, leg_v(6, STRAIGHT_NONE, 600, 0, 0));
    let (res, _) = p.run(&mut d, 100_000);
    assert_eq!(res, Some(LegResult::MaxDistance));
    assert!(p.y > 2950.0 && p.y < 3150.0, "drove {}", p.y);
}

// ---- C2: front ToF lost ----

#[test]
fn c2_front_tof_dead_distance_leg_stops() {
    for kind in [
        LegKind::Straight {
            stop: StopCond::Distance { mm: 2500 },
        },
        STRAIGHT_NONE,
    ] {
        let mut d = dev(true);
        let mut p = P::new();
        p.front_ok = false;
        p.end_wall = Some(1000.0);
        msg(&mut d, 0, leg(7, kind, 0, 3000));
        let (res, _) = p.run(&mut d, 5000);
        assert_eq!(res, Some(LegResult::SensorLost));
        assert!(!p.crashed && p.y < 100.0, "y {}", p.y);
    }
}

#[test]
fn c2_front_lost_mid_leg_creeps_then_sensor_lost() {
    let mut d = dev(true);
    let mut p = P::new();
    p.end_wall = Some(5000.0);
    msg(
        &mut d,
        0,
        leg(
            8,
            LegKind::Straight {
                stop: StopCond::Distance { mm: 2500 },
            },
            0,
            3000,
        ),
    );
    for _ in 0..200 {
        p.step(&mut d);
    }
    p.front_ok = false;
    let y0 = p.y;
    let (res, _) = p.run(&mut d, 5000);
    assert_eq!(res, Some(LegResult::SensorLost));
    assert!(p.y - y0 < 150.0, "{} mm after the loss", p.y - y0);
}

#[test]
fn c2_drive_forward_vetoed_while_front_lost() {
    let mut d = dev(true);
    let mut p = P::new();
    p.front_ok = false;
    for k in 0..100 {
        if k % 10 == 0 {
            msg(
                &mut d,
                p.t_us,
                HostMsg::Drive {
                    v_mm_s: 300,
                    w_cdeg_s: 0,
                    ttl_ms: 300,
                },
            );
        }
        p.step(&mut d);
    }
    // moves only inside the safety.sensor_timeout_ms (150 ms) window, then held
    assert!(p.y.abs() < 40.0, "drove {}", p.y);
    // reverse still allowed
    for k in 0..50 {
        if k % 10 == 0 {
            msg(
                &mut d,
                p.t_us,
                HostMsg::Drive {
                    v_mm_s: -200,
                    w_cdeg_s: 0,
                    ttl_ms: 300,
                },
            );
        }
        p.step(&mut d);
    }
    assert!(p.y < -20.0, "{}", p.y);
}

// ---- H6: raw SetMotors gets the front / side veto and the stall check ----

#[test]
fn h6_raw_setmotors_stops_before_the_wall() {
    let mut d = dev(true);
    let mut p = P::new();
    p.end_wall = Some(211.8 + 200.0);
    for n in 0..300 {
        if n % 10 == 0 {
            msg(
                &mut d,
                p.t_us,
                HostMsg::SetMotors {
                    left: 3000,
                    right: 3000,
                },
            );
        }
        p.step(&mut d);
    }
    assert!(!p.crashed && p.min_front > 10.0, "min gap {}", p.min_front);
}

#[test]
fn h6_raw_setmotors_stall() {
    let mut d = dev(false);
    let mut p = P::new();
    p.motor_sign = [0.0, 0.0]; // wheels blocked
    let mut stopped = None;
    for n in 0..150 {
        if n % 10 == 0 && stopped.is_none() {
            msg(
                &mut d,
                p.t_us,
                HostMsg::SetMotors {
                    left: 5000,
                    right: 5000,
                },
            );
        }
        let o = p.step(&mut d).1;
        if n > 5 && o == [0, 0] && stopped.is_none() {
            stopped = Some(n);
        }
    }
    let n = stopped.expect("raw never stopped");
    assert!((55..=75).contains(&n), "stopped after {} ms", n * 10);
}

// ---- L2: LegAbort stops Drive and raw ----

#[test]
fn l2_leg_abort_stops_drive_and_raw() {
    for raw in [false, true] {
        let mut d = dev(false);
        let mut p = P::new();
        let m = if raw {
            HostMsg::SetMotors {
                left: 3000,
                right: 3000,
            }
        } else {
            HostMsg::Drive {
                v_mm_s: 300,
                w_cdeg_s: 0,
                ttl_ms: 500,
            }
        };
        msg(&mut d, 0, m);
        for _ in 0..10 {
            p.step(&mut d);
        }
        assert!(d.motion_active());
        assert_eq!(msg(&mut d, p.t_us, HostMsg::LegAbort), AckResult::Ok);
        assert!(!d.motion_active());
        assert_eq!(p.step(&mut d).1, [0, 0]);
    }
}

// ---- L5, L6: turn speed and range ----

#[test]
fn l5_turn_speed_is_deg_per_s() {
    // this plant has no static friction: drive.ks would add ~40 deg/s on its own
    let mut d = dev(false);
    d.params.set(Param::DriveKs, 0.0).unwrap();
    let mut p = P::new();
    msg(&mut d, 0, leg_v(9, LegKind::Turn { deg_c: 9000 }, 45, 0, 0));
    let (res, _) = p.run(&mut d, 5000);
    assert_eq!(res, Some(LegResult::Done));
    let mut d2 = dev(false);
    d2.params.set(Param::DriveKs, 0.0).unwrap();
    let mut p2 = P::new();
    msg(&mut d2, 0, leg_v(9, LegKind::Turn { deg_c: 9000 }, 0, 0, 0));
    p2.run(&mut d2, 5000);
    eprintln!("peak {} vs {} at speed 0", p.max_rate_dps, p2.max_rate_dps);
    assert!(p.max_rate_dps < 52.0, "peak {} deg/s", p.max_rate_dps);
    assert!(
        p2.max_rate_dps > 100.0,
        "default peak {} deg/s",
        p2.max_rate_dps
    );
}

#[test]
fn l6_turn_beyond_720_refused() {
    let mut d = dev(false);
    let mut got = vec![];
    let r = d.on_msg(
        0,
        &leg(10, LegKind::Turn { deg_c: 72_001 }, 0, 0),
        &mut |m| got.push(m),
    );
    assert_eq!(r, AckResult::BadArgument);
    assert!(got.iter().any(|m| matches!(
        m,
        DevMsg::LegDone {
            id: 10,
            result: LegResult::Refused,
            ..
        }
    )));
    assert!(!d.leg_active());
    assert_eq!(
        msg(&mut d, 0, leg(11, LegKind::Turn { deg_c: -72_000 }, 0, 0)),
        AckResult::Ok
    );
}

// ---- M3: turn with motor lag ----

#[test]
fn m3_turn_settles_with_motor_lag() {
    for lag in [0.01f32, 0.03, 0.05, 0.08] {
        for deg in [90.0f32, -90.0, 180.0] {
            let mut d = dev(false);
            let mut p = P::new();
            p.lag = lag;
            msg(
                &mut d,
                0,
                leg(
                    12,
                    LegKind::Turn {
                        deg_c: (deg * 100.0) as i32,
                    },
                    0,
                    0,
                ),
            );
            let mut peak = 0.0f32;
            let mut n = 0;
            let mut res = None;
            while res.is_none() && n < 3000 {
                res = p.step(&mut d).0;
                n += 1;
                peak = peak.max(p.th / DEG * deg.signum());
            }
            let fin = p.th / DEG;
            assert_eq!(res, Some(LegResult::Done), "lag {lag} deg {deg}");
            assert!((fin - deg).abs() < 2.0, "lag {lag} deg {deg}: final {fin}");
            assert!(
                peak - deg.abs() < 2.0,
                "lag {lag} deg {deg}: overshoot to {peak}"
            );
            assert!(n * 10 < 3000, "lag {lag} deg {deg}: {} ms", n * 10);
        }
    }
}

#[test]
fn imu_lost_mid_turn_falls_back_to_encoders() {
    let mut d = dev(false);
    let mut p = P::new();
    msg(&mut d, 0, leg(13, LegKind::Turn { deg_c: 9000 }, 0, 0));
    let mut res = None;
    let mut n = 0;
    while res.is_none() && n < 3000 {
        if n > 45 {
            p.gyro_ok = false;
        }
        res = p.step(&mut d).0;
        n += 1;
    }
    assert_eq!(res, Some(LegResult::Done));
    assert!((p.th / DEG - 90.0).abs() < 3.0, "{}", p.th / DEG);
}

// ---- L4: saturated gyro sample ----

#[test]
fn l4_saturated_gyro_spike_does_not_turn_the_heading() {
    let mut d = dev(false);
    let mut p = P::new();
    p.gyro = Some(500.0); // pinned at full scale (wall impact)
    for _ in 0..20 {
        p.step(&mut d);
    }
    assert!(d.yaw_deg().abs() < 0.5, "{}", d.yaw_deg());
}

// ---- H3: tof.range_trusted ----

#[test]
fn h3_untrusted_tof_refuses_tof_legs_others_run() {
    assert_eq!(Param::TofRangeTrusted.default_value(), 0.0);
    let refused = [
        LegKind::Straight {
            stop: StopCond::FrontWall { mm: 150 },
        },
        LegKind::Straight {
            stop: StopCond::Object { mm: 30 },
        },
        LegKind::Straight {
            stop: StopCond::SideOpen {
                side: WallSide::Left,
                min_mm: 0,
            },
        },
        LegKind::FollowWall {
            side: WallSide::Left,
            setpoint_mm: 120,
            stop: StopCond::Distance { mm: 500 },
        },
        LegKind::FollowWall {
            side: WallSide::Auto,
            setpoint_mm: 0,
            stop: StopCond::None,
        },
    ];
    for kind in refused {
        let mut d = dev(false);
        let mut got = vec![];
        let r = d.on_msg(0, &leg(20, kind, 0, 0), &mut |m| got.push(m));
        assert_eq!(r, AckResult::Refused, "{kind:?}");
        assert!(got.iter().any(|m| matches!(
            m,
            DevMsg::LegDone {
                result: LegResult::Refused,
                ..
            }
        )));
        assert!(got.iter().any(|m| matches!(m, DevMsg::Log { .. })));
        let mut d = dev(true);
        assert_eq!(
            msg(&mut d, 0, leg(21, kind, 0, 0)),
            AckResult::Ok,
            "{kind:?} trusted"
        );
    }
    // film on: the front reads a false 10 mm; Distance, Turn and Drive still run
    let mut d = dev(false);
    let mut p = P::new();
    p.front_raw = Some(10);
    msg(
        &mut d,
        0,
        leg(
            22,
            LegKind::Straight {
                stop: StopCond::Distance { mm: 400 },
            },
            0,
            0,
        ),
    );
    assert_eq!(p.run(&mut d, 3000).0, Some(LegResult::Done));
    assert!((p.y - 400.0).abs() < 20.0, "{}", p.y);
    msg(&mut d, p.t_us, leg(23, LegKind::Turn { deg_c: 9000 }, 0, 0));
    assert_eq!(p.run(&mut d, 3000).0, Some(LegResult::Done));
    let y0 = p.y;
    let x0 = p.x;
    for k in 0..60 {
        if k % 10 == 0 {
            msg(
                &mut d,
                p.t_us,
                HostMsg::Drive {
                    v_mm_s: 200,
                    w_cdeg_s: 0,
                    ttl_ms: 300,
                },
            );
        }
        p.step(&mut d);
    }
    let moved = ((p.x - x0).powi(2) + (p.y - y0).powi(2)).sqrt();
    assert!(moved > 40.0, "drive moved {moved}");
    // trusted: the same false reading stops the leg at once
    let mut d = dev(true);
    let mut p = P::new();
    p.front_raw = Some(10);
    msg(
        &mut d,
        0,
        leg(
            24,
            LegKind::Straight {
                stop: StopCond::Distance { mm: 400 },
            },
            0,
            0,
        ),
    );
    assert_eq!(p.run(&mut d, 3000).0, Some(LegResult::TooClose));
}

// ---- audit-panel H1: too_close_enable 0 keeps the front braking ----

#[test]
fn panel_h1_too_close_off_keeps_front_braking() {
    for (enable, raw) in [(0.0, false), (0.0, true), (1.0, false)] {
        let mut d = dev(true);
        d.params.set(Param::SafetyTooCloseEnable, enable).unwrap();
        d.params.set(Param::LimitsMaxSpeedMmS, 820.0).unwrap();
        let mut p = P::new();
        p.end_wall = Some(211.8 + 900.0);
        for k in 0..400 {
            if k % 10 == 0 {
                let m = if raw {
                    HostMsg::SetMotors {
                        left: 10000,
                        right: 10000,
                    }
                } else {
                    HostMsg::Drive {
                        v_mm_s: 820,
                        w_cdeg_s: 0,
                        ttl_ms: 300,
                    }
                };
                msg(&mut d, p.t_us, m);
            }
            p.step(&mut d);
        }
        assert!(
            !p.crashed && p.min_front > 10.0,
            "enable {enable} raw {raw}: min gap {}",
            p.min_front
        );
    }
}

// ---- final review: H-A, H-B, M-B, L-A ----

/// Front ToF on a round bottle (radius r, centre bx, by): one ray from the sensor at y 211.8.
fn bottle_ray(p: &P, bx: f32, by: f32, r: f32) -> Option<u16> {
    let (s, c) = p.th.sin_cos();
    let (sx, sy) = (p.x - 211.8 * s, p.y + 211.8 * c);
    let (ox, oy) = (sx - bx, sy - by);
    let b = ox * -s + oy * c;
    let disc = b * b - (ox * ox + oy * oy - r * r);
    if disc < 0.0 {
        return Some(2000);
    }
    let t = -b - disc.sqrt();
    Some(if t < 0.0 { 2000 } else { t as u16 })
}

/// Run ScanAim (hw 12 deg) on a bottle 450 mm out at `bdeg`; returns the LegDone result.
fn scan_bottle(d: &mut Device, p: &mut P, bx: f32, by: f32) -> Option<LegResult> {
    msg(d, p.t_us, leg_v(1, LegKind::ScanAim { half_width_cdeg: 1200, max_range_mm: 900 }, 0, 0, 100));
    for _ in 0..4000 {
        p.front_raw = bottle_ray(p, bx, by, 35.0);
        if let (Some(r), _) = p.step(d) {
            for _ in 0..100 {
                p.front_raw = bottle_ray(p, bx, by, 35.0);
                p.step(d);
            }
            return Some(r);
        }
    }
    None
}

fn bottle_at(bdeg: f32) -> (f32, f32) {
    (-450.0 * (bdeg * DEG).sin(), 450.0 * (bdeg * DEG).cos())
}

/// H-A: the aim stopped 2.8-4.7 deg short with turn.lead_ms 80 and an 80 ms motor lag (the
/// predicted stop ended early; the brake did not carry it on). Fixed in 5dd4874: the aim is
/// checked after it coasts out and nudged.
#[test]
fn final_ha_scan_aim_lands_on_the_bottle_with_lead_80() {
    for lag in [0.05f32, 0.08] {
        for bdeg in [0.0f32, 8.0, -8.0, 14.0] {
            let (bx, by) = bottle_at(bdeg);
            let mut d = dev(true);
            d.params.set_internal(Param::TofFovDeg, 0.0).unwrap(); // single-ray plant
            let mut p = P::new();
            p.lag = lag;
            assert_eq!(scan_bottle(&mut d, &mut p, bx, by), Some(LegResult::Done));
            let truth = (-(bx - p.x)).atan2(by - p.y) / DEG;
            let err = p.th / DEG - truth;
            assert!(err.abs() < 1.0, "lag {lag} bottle {bdeg}: aim error {err:.2} deg");
        }
    }
}

/// H-B: an Object leg with no ScanAim before it drove to ~12 mm from a plain wall. Now the full
/// safety.front_stop_mm applies unless a ScanAim found an object just before.
#[test]
fn final_hb_object_leg_without_scan_keeps_front_stop() {
    let mut d = dev(true);
    let mut p = P::new();
    p.end_wall = Some(211.8 + 300.0);
    msg(&mut d, 0, leg_v(1, LegKind::Straight { stop: StopCond::Object { mm: 7 } }, 100, 8000, 600));
    let (r, _) = p.run(&mut d, 2000);
    assert_eq!(r, Some(LegResult::TooClose));
    assert!(p.min_front > 18.0, "stopped {:.1} mm from the wall", p.min_front);
}

/// H-B: ScanAim reported Done on a flat wall. A closest run wider than a bottle can be ends
/// SensorLost, and the next Object leg is not armed.
#[test]
fn final_hb_scan_on_a_flat_wall_is_not_a_bottle() {
    for wall in [150.0f32, 300.0, 600.0] {
        let mut d = dev(true);
        d.params.set_internal(Param::TofFovDeg, 0.0).unwrap(); // single-ray plant
        let mut p = P::new();
        p.end_wall = Some(211.8 + wall);
        msg(&mut d, 0, leg_v(1, LegKind::ScanAim { half_width_cdeg: 1200, max_range_mm: 900 }, 0, 0, 100));
        let (r, _) = p.run(&mut d, 4000);
        assert_eq!(r, Some(LegResult::SensorLost), "wall at {wall}");
        assert!(p.th.abs() < 1.0 * DEG, "back at the start heading: {}", p.th / DEG);
        if wall > 300.0 {
            continue; // the creep to a far wall outlasts the leg timeout
        }
        msg(&mut d, p.t_us, leg_v(2, LegKind::Straight { stop: StopCond::Object { mm: 7 } }, 100, 8000, 600));
        let (r, _) = p.run(&mut d, 3000);
        assert_eq!(r, Some(LegResult::TooClose), "wall at {wall}");
        assert!(p.min_front > 18.0, "wall at {wall}: stopped {:.1} mm from it", p.min_front);
    }
}

/// H-B + L-A: after a ScanAim that found the bottle the approach may go close, and the Object
/// stop ends at its mm (7), not mm + leg.stop_tol_mm (12).
#[test]
fn final_hb_la_object_after_scan_stops_at_its_mm() {
    let (bx, by) = bottle_at(0.0);
    let mut d = dev(true);
    d.params.set_internal(Param::TofFovDeg, 0.0).unwrap();
    let mut p = P::new();
    assert_eq!(scan_bottle(&mut d, &mut p, bx, by), Some(LegResult::Done));
    msg(&mut d, p.t_us, leg_v(2, LegKind::Straight { stop: StopCond::Object { mm: 7 } }, 100, 8000, 600));
    let mut res = None;
    for _ in 0..3000 {
        p.front_raw = bottle_ray(&p, bx, by, 35.0);
        if let (Some(r), _) = p.step(&mut d) {
            res = Some(r);
            break;
        }
    }
    for _ in 0..50 {
        p.front_raw = bottle_ray(&p, bx, by, 35.0);
        p.step(&mut d);
    }
    assert_eq!(res, Some(LegResult::Done));
    let gap = bottle_ray(&p, bx, by, 35.0).unwrap();
    assert!((4..=8).contains(&gap), "front reading at the stop {gap} mm");
}

/// M-B: ScanAim half width over 20 deg is refused, the sweep (with extensions) stays inside
/// +-20 deg, and a side ToF below turn.spin_clear_mm stops a Turn or a ScanAim (TooClose).
#[test]
fn final_mb_scan_width_cap_and_spin_clearance() {
    let mut d = dev(true);
    let a = msg(&mut d, 0, leg_v(1, LegKind::ScanAim { half_width_cdeg: 2001, max_range_mm: 900 }, 0, 0, 100));
    assert_eq!(a, AckResult::BadArgument);
    // a bottle 14 deg off at hw 18: extensions would pass 20 deg
    let (bx, by) = bottle_at(17.0);
    let mut d = dev(true);
    d.params.set_internal(Param::TofFovDeg, 0.0).unwrap();
    let mut p = P::new();
    msg(&mut d, 0, leg_v(1, LegKind::ScanAim { half_width_cdeg: 1800, max_range_mm: 900 }, 0, 0, 100));
    let mut maxth = 0f32;
    for _ in 0..4000 {
        p.front_raw = bottle_ray(&p, bx, by, 35.0);
        maxth = maxth.max(p.th.abs() / DEG);
        if p.step(&mut d).0.is_some() {
            break;
        }
    }
    assert!(maxth < 21.5, "swept to {maxth:.1} deg");
    for kind in [
        LegKind::Turn { deg_c: 9000 },
        LegKind::ScanAim { half_width_cdeg: 1200, max_range_mm: 900 },
    ] {
        let mut d = dev(true);
        let mut p = P::new();
        p.side_raw = Some(25);
        msg(&mut d, 0, leg_v(1, kind, 0, 0, 100));
        let (r, _) = p.run(&mut d, 2000);
        assert_eq!(r, Some(LegResult::TooClose), "{kind:?}");
        assert!(p.th.abs() < 10.0 * DEG, "{kind:?}: turned {:.1} deg", p.th / DEG);
        // film on (ranges not trusted): no side data, the turn runs
        if let LegKind::Turn { .. } = kind {
            let mut d = dev(false);
            let mut p = P::new();
            p.side_raw = Some(25);
            msg(&mut d, 0, leg_v(1, kind, 0, 0, 100));
            assert_eq!(p.run(&mut d, 2000).0, Some(LegResult::Done));
        }
    }
}

/// H-B follow-up: ObjectConfirmed (the host vouches, e.g. camera-aimed approach with no ScanAim)
/// arms the close stop by itself, so scan_mode retry/off still reaches the grab distance.
#[test]
fn final_hb_object_confirmed_reaches_grab_distance_without_scan() {
    let (bx, by) = bottle_at(0.0);
    let mut d = dev(true);
    let mut p = P::new();
    msg(&mut d, 0, leg_v(1, LegKind::Straight { stop: StopCond::ObjectConfirmed { mm: 15 } }, 100, 8000, 600));
    let mut res = None;
    for _ in 0..3000 {
        p.front_raw = bottle_ray(&p, bx, by, 35.0);
        if let (Some(r), _) = p.step(&mut d) {
            res = Some(r);
            break;
        }
    }
    for _ in 0..50 {
        p.front_raw = bottle_ray(&p, bx, by, 35.0);
        p.step(&mut d);
    }
    assert_eq!(res, Some(LegResult::Done));
    let gap = bottle_ray(&p, bx, by, 35.0).unwrap();
    assert!((12..=16).contains(&gap), "front reading at the stop {gap} mm");
    // plain Object, same place, no scan: front_stop_mm, ends TooClose short of 15
    let mut d = dev(true);
    let mut p = P::new();
    msg(&mut d, 0, leg_v(1, LegKind::Straight { stop: StopCond::Object { mm: 15 } }, 100, 8000, 600));
    let mut res = None;
    for _ in 0..3000 {
        p.front_raw = bottle_ray(&p, bx, by, 35.0);
        if let (Some(r), _) = p.step(&mut d) {
            res = Some(r);
            break;
        }
    }
    assert_eq!(res, Some(LegResult::TooClose));
    // ObjectConfirmed needs trusted ranges like Object
    let mut d = dev(false);
    let a = msg(&mut d, 0, leg_v(1, LegKind::Straight { stop: StopCond::ObjectConfirmed { mm: 15 } }, 100, 8000, 600));
    assert_eq!(a, AckResult::Refused);
}
