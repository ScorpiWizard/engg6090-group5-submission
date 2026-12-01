//! The robot's "brain" seen from the simulator: the same API as g5-motion's Device
//! (the team interface spec "g5-motion"). Two implementations:
//! - [`Fallback`]: a small built-in controller (design notes),
//!   used until g5-motion lands (and kept as a reference to compare against).
//! - [`MotionBrain`]: wraps g5_motion::Device (the real firmware logic). Default.
use g5_protocol::{AckResult, DevMsg, HostMsg, LegKind, LegResult, Param, StopCond, Telemetry, WallSide, MOTOR_FULL};

#[derive(Clone, Copy, Debug, Default)]
pub struct Sample {
    pub t_us: u64,
    pub enc: [i32; 2],
    pub tof_mm: [Option<u16>; 3],
    pub gyro_z_dps: Option<f32>,
    pub link_ok: bool,
    /// true = tof_mm[i] is a fresh reading this tick (ToF ~50 Hz vs 100 Hz ticks)
    pub tof_new: [bool; 3],
}

#[derive(Clone, Copy, Debug, Default)]
pub struct Output {
    /// raw duty, -MOTOR_FULL..=MOTOR_FULL, after signs/trim
    pub duty: [i16; 2],
    pub brake: bool,
}

pub trait Brain {
    fn name(&self) -> &'static str;
    /// Returns the Ack result the firmware would send for this message.
    fn on_msg(&mut self, now_us: u64, msg: &HostMsg, out: &mut dyn FnMut(DevMsg)) -> AckResult;
    fn tick(&mut self, s: &Sample, out: &mut dyn FnMut(DevMsg)) -> Output;
    fn telemetry(&self, base: &mut Telemetry);
    fn watchdog_trip(&mut self, now_us: u64);
}

const NP: usize = 128;

#[derive(Clone, Copy, Debug, PartialEq)]
enum Mode {
    Idle,
    Fwd,
    Turn,
    Drive,
}

pub struct Fallback {
    params: [f32; NP],
    mode: Mode,
    leg: Option<g5_protocol::Leg>,
    leg_t0: u64,
    leg_dist0: f64,
    leg_yaw0: f64,
    now_us: u64,
    last_t: Option<u64>,
    enc_prev: [i32; 2],
    wheel_v: [f64; 2], // mm/s
    dist: f64,         // mm, axle travel since boot
    yaw: f64,          // deg, CCW+
    rate: f64,         // deg/s
    axis: f64,         // deg, current corridor axis
    turn_target: f64,
    settle_ms: f64,
    v_cmd: f64,
    w_cmd: f64,
    e_f: f64,
    integ: [f64; 2],
    duty: [f64; 2],
    tof_c: [Option<f64>; 3], // corrected mm
    drive_until: u64,
    drive_v: f64,
    drive_w: f64,
    open_n: u8,
    raw_duty: Option<[i16; 2]>,
    raw_until_us: u64,
    still_ms: f64,
    raw_gyro_avg: f64,
}

impl Default for Fallback {
    fn default() -> Self { Self::new() }
}

impl Fallback {
    pub fn new() -> Self {
        let mut params = [0f32; NP];
        let mut i = 0;
        while let Some(p) = Param::from_index(i) {
            params[p as usize] = p.default_value();
            i += 1;
        }
        Fallback {
            params, mode: Mode::Idle, leg: None, leg_t0: 0, leg_dist0: 0.0, leg_yaw0: 0.0, now_us: 0, last_t: None,
            enc_prev: [0; 2], wheel_v: [0.0; 2], dist: 0.0, yaw: 0.0, rate: 0.0, axis: 0.0, turn_target: 0.0,
            settle_ms: 0.0, v_cmd: 0.0, w_cmd: 0.0, e_f: 0.0, integ: [0.0; 2], duty: [0.0; 2], tof_c: [None; 3],
            drive_until: 0, drive_v: 0.0, drive_w: 0.0, open_n: 0, raw_duty: None, raw_until_us: 0, still_ms: 0.0, raw_gyro_avg: 0.0,
        }
    }
    fn p(&self, k: Param) -> f64 { self.params[k as usize] as f64 }

    fn end_leg(&mut self, r: LegResult, out: &mut dyn FnMut(DevMsg)) {
        if let Some(l) = self.leg.take() {
            out(DevMsg::LegDone {
                id: l.id,
                result: r,
                dist_mm: (self.dist - self.leg_dist0).round() as i32,
                yaw_cdeg: ((self.yaw - self.leg_yaw0) * 100.0).round() as i32,
                ms: ((self.now_us - self.leg_t0) / 1000) as u32,
            });
        }
        self.mode = Mode::Idle;
        self.v_cmd = 0.0;
        self.w_cmd = 0.0;
    }

    /// Axle-to-wall distances (left, right) from the corrected side readings, using heading error psi (deg).
    fn side_walls(&self, psi_deg: f64) -> (Option<f64>, Option<f64>) {
        let (s, c) = psi_deg.to_radians().sin_cos();
        let open = self.p(Param::WallOpenMm);
        let l = self.tof_c[0].map(|r| (r + self.p(Param::TofLeftXMm).abs()) * c + self.p(Param::TofLeftYMm) * s);
        let r = self.tof_c[2].map(|r| (r + self.p(Param::TofRightXMm).abs()) * c - self.p(Param::TofRightYMm) * s);
        (l.filter(|x| *x < open), r.filter(|x| *x < open))
    }

    fn front_axle(&self) -> Option<f64> {
        self.tof_c[1].map(|f| f + self.p(Param::TofFrontYMm))
    }
}

fn slew(cur: f64, target: f64, rate: f64, dt: f64) -> f64 {
    cur + (target - cur).clamp(-rate * dt, rate * dt)
}

impl Fallback {
    fn tick_inner(&mut self, s: &Sample, out: &mut dyn FnMut(DevMsg)) -> Output {
        self.now_us = s.t_us;
        let dt = match self.last_t {
            Some(t) if s.t_us > t => (s.t_us - t) as f64 * 1e-6,
            _ => 0.01,
        };
        self.last_t = Some(s.t_us);
        // ---- odometry ----
        let sign = [self.p(Param::DriveEncoderSignLeft), self.p(Param::DriveEncoderSignRight)];
        let dia = [self.p(Param::DriveWheelDiameterLeftMm), self.p(Param::DriveWheelDiameterRightMm)];
        let cpr = [self.p(Param::DriveCountsPerRevLeft), self.p(Param::DriveCountsPerRevRight)];
        let alpha = self.p(Param::SpeedFilterAlpha);
        let mut mm = [0.0; 2];
        for i in 0..2 {
            let dc = (s.enc[i] - self.enc_prev[i]) as f64 * sign[i];
            mm[i] = dc * std::f64::consts::PI * dia[i] / cpr[i];
            self.wheel_v[i] += alpha * (mm[i] / dt - self.wheel_v[i]);
        }
        self.enc_prev = s.enc;
        self.dist += (mm[0] + mm[1]) / 2.0;
        let track = self.p(Param::DriveTrackWidthMm);
        self.rate = match s.gyro_z_dps {
            Some(g) => (g as f64 - self.p(Param::ImuGyroBiasDps)) * self.p(Param::ImuGyroScale),
            None => ((mm[1] - mm[0]) / track).to_degrees() / dt,
        };
        // zero-velocity update (imu.zupt_ms): idle, wheels still -> re-estimate the gyro bias
        let still = self.mode == Mode::Idle && mm[0] == 0.0 && mm[1] == 0.0;
        self.still_ms = if still { self.still_ms + dt * 1000.0 } else { 0.0 };
        let zupt = self.p(Param::ImuZuptMs);
        if let Some(g) = s.gyro_z_dps {
            if zupt > 0.0 && self.still_ms >= zupt {
                self.raw_gyro_avg += 0.02 * (g as f64 - self.raw_gyro_avg);
                if self.still_ms >= zupt + 500.0 {
                    self.params[Param::ImuGyroBiasDps as usize] = self.raw_gyro_avg as f32;
                }
                self.rate = 0.0;
            } else if still {
                self.raw_gyro_avg = g as f64;
            }
        }
        self.yaw += self.rate * dt;
        // ---- ToF corrected ----
        let keys = [
            (Param::TofLeftScale, Param::TofLeftOffsetMm),
            (Param::TofFrontScale, Param::TofFrontOffsetMm),
            (Param::TofRightScale, Param::TofRightOffsetMm),
        ];
        let (mn, mx) = (self.p(Param::WallMinMm), self.p(Param::WallMaxMm));
        for i in 0..3 {
            self.tof_c[i] = s.tof_mm[i]
                .map(|r| r as f64)
                .filter(|r| *r >= mn && *r <= mx)
                .map(|r| self.p(keys[i].0) * r + self.p(keys[i].1));
        }
        // ---- safety: front too close ----
        let too_close = self.p(Param::SafetyTooCloseEnable) > 0.5
            && self.tof_c[1].is_some_and(|f| f < self.p(Param::SafetyFrontStopMm));
        let mut v_ref = 0.0;
        let mut w_ref = 0.0; // deg/s
        let mut brake = false;
        match self.mode {
            Mode::Idle => brake = true,
            Mode::Drive => {
                if s.t_us > self.drive_until {
                    self.mode = Mode::Idle;
                    brake = true;
                } else {
                    v_ref = if too_close && self.drive_v > 0.0 { 0.0 } else { self.drive_v };
                    w_ref = self.drive_w;
                }
            }
            Mode::Turn => {
                let l = self.leg.unwrap();
                let err = self.turn_target - self.yaw;
                let wmax = self.p(Param::TurnMaxRateDps);
                let acc = self.p(Param::TurnAccelDps2);
                let tol = self.p(Param::TurnToleranceDeg);
                let mag = (2.0 * acc * err.abs()).sqrt().min(wmax).min((self.p(Param::TurnKp) * err.abs()).max(self.p(Param::TurnMinRateDps)));
                let target = if err.abs() > tol { err.signum() * mag } else { 0.0 };
                self.w_cmd = slew(self.w_cmd, target, acc, dt);
                w_ref = self.w_cmd;
                if err.abs() < tol && self.rate.abs() < self.p(Param::TurnSettleRateDps) {
                    self.settle_ms += dt * 1000.0;
                } else {
                    self.settle_ms = 0.0;
                }
                let timeout = if l.timeout_ms == 0 { 30_000 } else { l.timeout_ms } as u64 * 1000;
                if self.settle_ms >= self.p(Param::TurnSettleMs) {
                    self.axis = self.turn_target;
                    self.end_leg(LegResult::Done, out);
                    brake = true;
                } else if s.t_us - self.leg_t0 > timeout {
                    self.end_leg(LegResult::Timeout, out);
                    brake = true;
                }
            }
            Mode::Fwd => {
                let l = self.leg.unwrap();
                let travelled = self.dist - self.leg_dist0;
                let psi = self.yaw - self.axis;
                let (stop, side, sp) = match l.kind {
                    LegKind::FollowWall { side, setpoint_mm, stop } => (stop, Some(side), setpoint_mm as f64),
                    LegKind::Straight { stop } => (stop, None, 0.0),
                    _ => (StopCond::None, None, 0.0),
                };
                // lateral error
                let corridor = self.p(Param::WallCorridorMm);
                let (xl, xr) = self.side_walls(psi);
                let half = corridor / 2.0;
                let e = match side {
                    None => 0.0,
                    Some(WallSide::Left) => xl.map(|x| x - if sp > 0.0 { sp } else { half }).unwrap_or(0.0),
                    Some(WallSide::Right) => xr.map(|x| (if sp > 0.0 { sp } else { half }) - x).unwrap_or(0.0),
                    Some(WallSide::Both) | Some(WallSide::Auto) => match (xl, xr) {
                        (Some(a), Some(b)) if ((a + b) - corridor).abs() < self.p(Param::WallSumTolMm) => (a - b) / 2.0,
                        (Some(a), Some(b)) => if a < b { a - half } else { half - b },
                        (Some(a), None) => a - half,
                        (None, Some(b)) => half - b,
                        _ => 0.0,
                    },
                };
                let k = self.p(Param::WallEFilter);
                self.e_f += k * (e - self.e_f);
                let maxang = self.p(Param::WallMaxAngleDeg);
                let psi_cmd = self.axis + self.e_f.atan2(self.p(Param::WallLookaheadMm)).to_degrees().clamp(-maxang, maxang);
                let wt = (self.p(Param::HeadingKp) * (psi_cmd - self.yaw)).clamp(-self.p(Param::HeadingMaxRateDps), self.p(Param::HeadingMaxRateDps));
                self.w_cmd = slew(self.w_cmd, wt, self.p(Param::HeadingSlewDps2), dt);
                // speed profile
                let mut v = (l.speed_mm_s as f64).min(self.p(Param::LimitsMaxSpeedMmS));
                if self.e_f.abs() > self.p(Param::WallSlowErrMm) || (psi_cmd - self.yaw).abs() > self.p(Param::WallSlowAngleDeg) {
                    v = v.min(self.p(Param::WallSlowSpeedMmS));
                }
                let dec = self.p(Param::LimitsDecelMmS2);
                let lat = self.p(Param::SafetyLatencyMs) / 1000.0;
                let vmin = self.p(Param::LimitsMinSpeedMmS);
                let mut done = false;
                let rem = match stop {
                    StopCond::Distance { mm } => Some(mm as f64 - travelled),
                    StopCond::FrontWall { mm } => self.front_axle().map(|a| a - mm as f64 - self.v_cmd * lat),
                    StopCond::SideOpen { side: os, min_mm } => {
                        let open = match os {
                            WallSide::Left => xl.is_none_or(|x| x > min_mm as f64),
                            WallSide::Right => xr.is_none_or(|x| x > min_mm as f64),
                            _ => xl.is_none_or(|x| x > min_mm as f64) || xr.is_none_or(|x| x > min_mm as f64),
                        };
                        self.open_n = if open { self.open_n.saturating_add(1) } else { 0 };
                        if self.open_n as f64 >= self.p(Param::WallValidN) { done = true; }
                        None
                    }
                    StopCond::None => None,
                    // fallback: front ToF reading (corrected) down to mm; g5-motion also caps the speed
                    StopCond::Object { mm } | StopCond::ObjectConfirmed { mm } => self.tof_c[1].map(|f| f - mm as f64 - self.v_cmd * lat),
                };
                if let Some(r) = rem {
                    let cap = (2.0 * dec * r.max(0.0)).sqrt();
                    v = v.min(if r > 3.0 { cap.max(vmin) } else { 0.0 });
                    if r <= 3.0 { done = true; }
                }
                self.v_cmd = if v > self.v_cmd { slew(self.v_cmd, v, self.p(Param::LimitsAccelMmS2), dt) } else { v };
                v_ref = self.v_cmd;
                w_ref = self.w_cmd;
                let timeout = if l.timeout_ms == 0 { 30_000 } else { l.timeout_ms } as u64 * 1000;
                if done {
                    self.end_leg(LegResult::Done, out);
                    brake = true;
                    v_ref = 0.0;
                    w_ref = 0.0;
                } else if too_close {
                    self.end_leg(LegResult::TooClose, out);
                    brake = true;
                    v_ref = 0.0;
                    w_ref = 0.0;
                } else if l.max_dist_mm > 0 && travelled > l.max_dist_mm as f64 {
                    self.end_leg(LegResult::MaxDistance, out);
                    brake = true;
                    v_ref = 0.0;
                    w_ref = 0.0;
                } else if s.t_us - self.leg_t0 > timeout {
                    self.end_leg(LegResult::Timeout, out);
                    brake = true;
                    v_ref = 0.0;
                    w_ref = 0.0;
                }
            }
        }
        // ---- wheel speed loop ----
        let half_t = track / 2.0;
        let wr = w_ref.to_radians();
        let mut vr = [v_ref - wr * half_t, v_ref + wr * half_t];
        if self.mode == Mode::Fwd {
            for v in &mut vr {
                *v = v.max(0.0);
            }
        }
        let (ks, kv, kp, ki, imax) = (self.p(Param::DriveKs), self.p(Param::DriveKv), self.p(Param::SpeedKp), self.p(Param::SpeedKi), self.p(Param::SpeedIMax));
        let maxd = self.p(Param::DriveMaxDuty);
        let slew_d = self.p(Param::DriveDutySlew);
        let msign = [self.p(Param::DriveMotorSignLeft), self.p(Param::DriveMotorSignRight)];
        let trim = [self.p(Param::DriveMotorTrimLeft), self.p(Param::DriveMotorTrimRight)];
        let mut out_d = [0i16; 2];
        for i in 0..2 {
            let target = if brake { 0.0 } else {
                let vref = vr[i] / 1000.0;
                let e = vref - self.wheel_v[i] / 1000.0;
                let ff = if vref.abs() > 0.001 { vref.signum() * (ks + kv * vref.abs()) } else { 0.0 };
                let unsat = ff + kp * e + ki * self.integ[i];
                if unsat.abs() < maxd || unsat.signum() != e.signum() {
                    self.integ[i] = (self.integ[i] + e * dt).clamp(-imax / ki.max(1e-6), imax / ki.max(1e-6));
                }
                if vref.abs() < 0.001 { self.integ[i] = 0.0; }
                (ff + kp * e + ki * self.integ[i]).clamp(-maxd, maxd)
            };
            if brake { self.integ[i] = 0.0; self.duty[i] = 0.0; } else { self.duty[i] = slew(self.duty[i], target, slew_d, dt); }
            out_d[i] = (self.duty[i] * trim[i] * msign[i] * MOTOR_FULL as f64).round().clamp(-(MOTOR_FULL as f64), MOTOR_FULL as f64) as i16;
        }
        Output { duty: out_d, brake }
    }

}

impl Brain for Fallback {
    fn name(&self) -> &'static str { "fallback" }

    fn on_msg(&mut self, now_us: u64, msg: &HostMsg, out: &mut dyn FnMut(DevMsg)) -> AckResult {
        self.now_us = now_us;
        let mut ack = AckResult::Ok;
        if matches!(msg, HostMsg::Leg(_) | HostMsg::Drive { .. } | HostMsg::Stop) {
            self.raw_duty = None;
        }
        match msg {
            HostMsg::SetMotors { left, right } => {
                if self.leg.is_some() {
                    self.end_leg(LegResult::Aborted, out);
                }
                self.mode = Mode::Idle;
                if left.unsigned_abs() > g5_protocol::MOTOR_FULL as u16 || right.unsigned_abs() > g5_protocol::MOTOR_FULL as u16 {
                    return AckResult::BadArgument;
                }
                let sg = [self.p(Param::DriveMotorSignLeft), self.p(Param::DriveMotorSignRight)];
                let d = [(*left as f64 * sg[0]) as i16, (*right as f64 * sg[1]) as i16];
                self.raw_duty = if d == [0, 0] { None } else { Some(d) };
                // like g5-motion: a raw command lasts one watchdog period unless repeated
                self.raw_until_us = now_us + g5_protocol::WATCHDOG_MS as u64 * 1000;
            }
            HostMsg::Leg(l) => {
                if self.leg.is_some() {
                    self.end_leg(LegResult::Aborted, out);
                }
                self.leg = Some(*l);
                self.leg_t0 = now_us;
                self.leg_dist0 = self.dist;
                self.leg_yaw0 = self.yaw;
                self.settle_ms = 0.0;
                self.open_n = 0;
                match l.kind {
                    LegKind::Turn { deg_c } => {
                        self.mode = Mode::Turn;
                        self.turn_target = self.axis + deg_c as f64 / 100.0;
                    }
                    // the fallback has no Reverse / ScanAim (core 6076e5c): refuse like Arc
                    LegKind::Arc { .. } | LegKind::Reverse { .. } | LegKind::ScanAim { .. } => {
                        self.mode = Mode::Idle;
                        self.end_leg(LegResult::Refused, out);
                    }
                    _ => self.mode = Mode::Fwd,
                }
            }
            HostMsg::LegAbort => self.end_leg(LegResult::Aborted, out),
            HostMsg::Stop => {
                self.end_leg(LegResult::Aborted, out);
                self.mode = Mode::Idle;
            }
            HostMsg::Drive { v_mm_s, w_cdeg_s, ttl_ms } => {
                if self.leg.is_some() {
                    self.end_leg(LegResult::Aborted, out);
                }
                self.mode = Mode::Drive;
                self.drive_v = *v_mm_s as f64;
                self.drive_w = *w_cdeg_s as f64 / 100.0;
                self.drive_until = now_us + (*ttl_ms).min(500) as u64 * 1000;
            }
            HostMsg::SetParam { key, value } => {
                self.params[*key as usize] = *value;
                out(DevMsg::Param { key: *key, value: *value });
            }
            HostMsg::GetParams => {
                let mut i = 0;
                while let Some(p) = Param::from_index(i) {
                    out(DevMsg::Param { key: p, value: self.params[p as usize] });
                    i += 1;
                }
            }
            HostMsg::ZeroHeading => {
                self.yaw = 0.0;
                self.axis = 0.0;
            }
            _ => ack = AckResult::Unsupported,
        }
        ack
    }

    fn tick(&mut self, s: &Sample, out: &mut dyn FnMut(DevMsg)) -> Output {
        let o = self.tick_inner(s, out);
        if self.raw_duty.is_some() && s.t_us >= self.raw_until_us {
            self.raw_duty = None;
        }
        // raw SetMotors (like g5-motion: + = forward, drive.motor_sign_* applied) overrides the controller
        match self.raw_duty {
            Some(d) => Output { duty: d, brake: false },
            None => o,
        }
    }

    fn telemetry(&self, base: &mut Telemetry) {
        base.yaw_cdeg = Some((self.yaw * 100.0).round() as i32);
        base.gyro_z_cdps = Some((self.rate * 100.0).round() as i32);
        base.wheel_mm_s = [self.wheel_v[0].round() as i16, self.wheel_v[1].round() as i16];
        base.leg_id = self.leg.map(|l| l.id).unwrap_or(0);
        base.leg_phase = match self.mode { Mode::Idle => 0, Mode::Fwd => 1, Mode::Turn => 2, Mode::Drive => 3 };
    }

    fn watchdog_trip(&mut self, _now_us: u64) {
        // v1 rule: Drive and raw SetMotors stop, an active Leg runs to its own end.
        self.raw_duty = None;
        if self.mode == Mode::Drive {
            self.mode = Mode::Idle;
        }
    }
}

/// The real device logic (motion/ crate), exactly what the ESP32 firmware runs.
pub struct MotionBrain {
    pub dev: g5_motion::Device,
}

impl Default for MotionBrain {
    fn default() -> Self { Self::new() }
}

impl MotionBrain {
    pub fn new() -> Self { MotionBrain { dev: g5_motion::Device::new() } }
}

impl Brain for MotionBrain {
    fn name(&self) -> &'static str { "motion" }
    fn on_msg(&mut self, now_us: u64, msg: &HostMsg, out: &mut dyn FnMut(DevMsg)) -> AckResult {
        self.dev.on_msg(now_us, msg, &mut |m| out(m))
    }
    fn tick(&mut self, s: &Sample, out: &mut dyn FnMut(DevMsg)) -> Output {
        let ms = g5_motion::device::Sample { t_us: s.t_us, enc: s.enc, tof_mm: s.tof_mm, gyro_z_dps: s.gyro_z_dps, link_ok: s.link_ok, tof_new: s.tof_new };
        let o = self.dev.tick(&ms, &mut |m| out(m));
        Output { duty: o.duty, brake: o.brake }
    }
    fn telemetry(&self, base: &mut Telemetry) { self.dev.telemetry(base) }
    fn watchdog_trip(&mut self, now_us: u64) { self.dev.watchdog_trip(now_us) }
}
