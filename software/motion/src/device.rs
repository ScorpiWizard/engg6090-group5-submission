//! The device: owns params, estimators and the active command; one `tick` per 10 ms.
//!
//! Command priority: raw SetMotors > Leg > Drive > idle. Output stage (one place for signs, trim,
//! deadband, slew): duty fraction -> * motor_trim -> clamp max_duty -> slew -> deadband ->
//! * motor_sign -> i16 (MOTOR_FULL scale).
use g5_protocol::{
    status, AckResult, DevMsg, FaultCode, HostMsg, LegKind, LegResult, LogLevel, Param, StopCond,
    Telemetry, WallSide, MOTOR_FULL, WATCHDOG_MS,
};

use crate::heading::{CalResult, Heading};
use crate::leg::{needs_tof, LegPhase, LegRun};
use crate::math::{clamp, ramp, slew, DEG};
use crate::odom::Odom;
use crate::params::Params;
use crate::safety;
use crate::scan;
use crate::speed::WheelPi;
use crate::turn::TurnCtl;
use crate::wall::{self, TofFilter};

/// One control-tick input. Raw values: the device applies every sign/offset/scale itself.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Sample {
    /// Monotonic time, microseconds.
    pub t_us: u64,
    /// Raw encoder counts [left, right] (as the PCNT reads them, before any sign).
    pub enc: [i32; 2],
    /// Raw ToF ranges [left, front, right], mm. None = read failed / no data (I2C error, not
    /// wired, older than safety.sensor_timeout_ms); Some(r) with r outside wall.min..max = no target.
    pub tof_mm: [Option<u16>; 3],
    /// Raw sensor-frame z gyro rate, deg/s (before bias / scale / mount). None = no IMU.
    pub gyro_z_dps: Option<f32>,
    /// False when the Pi link is down (same effect as `watchdog_trip`).
    pub link_ok: bool,
    /// True = `tof_mm[i]` is a fresh reading this tick (the sensors run slower than the loop);
    /// only fresh readings enter the median / jump gate / emergency counter.
    pub tof_new: [bool; 3],
}

/// Motor command for the driver.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Output {
    /// -MOTOR_FULL..=MOTOR_FULL per wheel, raw (after signs / trim / deadband).
    pub duty: [i16; 2],
    /// Short both motor terminals (MDD3A both inputs high) instead of coasting. Only with duty 0.
    pub brake: bool,
}

#[derive(Clone, Copy, Debug)]
struct DriveCmd {
    v: f32,
    w: f32,
    until_us: u64,
}

#[derive(Clone, Copy, Debug)]
struct RawCmd {
    duty: [f32; 2],
    until_us: u64,
}

pub struct Device {
    pub params: Params,
    pub odom: Odom,
    pub heading: Heading,
    tof: [TofFilter; 3],
    /// Filtered corrected ranges along the beam [left, front, right].
    pub tof_f: [Option<f32>; 3],
    tof_fail_s: [f32; 3],
    pi: [WheelPi; 2],
    duty: [f32; 2],
    out: Output,
    last_us: Option<u64>,
    now_us: u64,
    leg: Option<LegRun>,
    drive: Option<DriveCmd>,
    raw: Option<RawCmd>,
    /// Ramped speed / yaw rate of Drive.
    dv: f32,
    dw: f32,
    brake_until_us: u64,
    too_close: bool,
    front_close_n: u8,
    front_close: bool,
    /// Seconds each wheel has turned against its command (M1).
    wrong_s: [f32; 2],
    /// Seconds each wheel has been driven (|duty| > safety.stall_duty, |vref| > 20) with no new
    /// count. Counts only while driven, so a long standstill before a command is not a stall.
    stall_s: [f32; 2],
    /// Front reading (corrected, along the beam) when a fresh one came this tick (ScanAim).
    front_fresh: Option<f32>,
    /// The last leg was a ScanAim that found an object: the next leg, if an Object approach,
    /// may use safety.object_stop_mm. Any leg start or Drive clears it.
    scan_armed: bool,
}

impl Default for Device {
    fn default() -> Self {
        Self::new()
    }
}

/// Keys that change signs or geometry of the loops: refused while moving.
pub fn is_motion_critical(p: Param) -> bool {
    use Param::*;
    matches!(
        p,
        DriveMotorSignLeft
            | DriveMotorSignRight
            | DriveEncoderSignLeft
            | DriveEncoderSignRight
            | DriveCountsPerRevLeft
            | DriveCountsPerRevRight
            | DriveWheelDiameterLeftMm
            | DriveWheelDiameterRightMm
            | DriveTrackWidthMm
            | ImuMountRollDeg
            | ImuMountPitchDeg
            | ImuMountYawDeg
            | ImuGyroScale
            | ImuGyroBiasDps
            | TofLeftXMm
            | TofLeftYMm
            | TofLeftYawDeg
            | TofFrontXMm
            | TofFrontYMm
            | TofFrontYawDeg
            | TofRightXMm
            | TofRightYMm
            | TofRightYawDeg
            | TofRangeTrusted
    )
}

/// Largest Turn leg, cdeg (+-720 deg); beyond = BadArgument.
const MAX_TURN_CDEG: u32 = 72_000;
/// Widest ScanAim half width, cdeg (+-45 deg).
/// ScanAim half width limit, and the sweep (with its extensions) never goes further than this
/// from the start heading (audit M-B: spin clearance in a 500 mm corridor).
const MAX_SCAN_HALF_CDEG: u16 = 2000;
const SCAN_MAX_RAD: f32 = 20.0 * DEG;
/// ScanAim: the aim is over once the yaw rate is below this (deg/s) ...
const AIM_STILL_DPS: f32 = 3.0;
/// ... and is redone when it ended further than this (deg) from the target ...
const AIM_REDO_DEG: f32 = 0.5;
/// ... at most this many times.
const AIM_NUDGES: u8 = 2;
/// Axle travel that ends a Turn as runaway (a pivot turn moves the axle ~0).
const TURN_MAX_AXLE_MM: f32 = 100.0;

fn refuse(id: u16, out: &mut impl FnMut(DevMsg)) {
    out(DevMsg::LegDone {
        id,
        result: LegResult::Refused,
        dist_mm: 0,
        yaw_cdeg: 0,
        ms: 0,
    });
}

fn us(s: f32) -> u64 {
    (s.max(0.0) * 1.0e6) as u64
}

impl Device {
    pub fn new() -> Self {
        Self {
            params: Params::new(),
            odom: Odom::default(),
            heading: Heading::default(),
            tof: Default::default(),
            tof_f: [None; 3],
            tof_fail_s: [0.0; 3],
            pi: Default::default(),
            duty: [0.0; 2],
            out: Output::default(),
            last_us: None,
            now_us: 0,
            leg: None,
            drive: None,
            raw: None,
            dv: 0.0,
            dw: 0.0,
            brake_until_us: 0,
            too_close: false,
            front_close_n: 0,
            front_close: false,
            wrong_s: [0.0; 2],
            stall_s: [0.0; 2],
            front_fresh: None,
            scan_armed: false,
        }
    }

    /// A leg, Drive or raw SetMotors is running.
    pub fn motion_active(&self) -> bool {
        self.leg.is_some() || self.drive.is_some() || self.raw.is_some()
    }

    pub fn leg_active(&self) -> bool {
        self.leg.is_some()
    }
    pub fn drive_active(&self) -> bool {
        self.drive.is_some()
    }
    /// Last output (what the motors got).
    pub fn output(&self) -> Output {
        self.out
    }
    /// Integrated yaw, degrees.
    pub fn yaw_deg(&self) -> f32 {
        self.heading.yaw / DEG
    }

    /// Handle one host message. Messages that are not motion messages return Unsupported and
    /// change nothing (the firmware handles them). Pass ResetEncoders too (re-latches odometry).
    pub fn on_msg(
        &mut self,
        now_us: u64,
        msg: &HostMsg,
        out: &mut impl FnMut(DevMsg),
    ) -> AckResult {
        self.now_us = self.now_us.max(now_us);
        match *msg {
            HostMsg::Leg(leg) => {
                if self.raw.take().is_some() {
                    self.stop_outputs(now_us);
                }
                self.drive = None;
                self.abort_leg_now(out);
                if matches!(leg.kind, LegKind::Arc { .. }) {
                    out(DevMsg::LegDone {
                        id: leg.id,
                        result: LegResult::Refused,
                        dist_mm: 0,
                        yaw_cdeg: 0,
                        ms: 0,
                    });
                    return AckResult::Unsupported;
                }
                if self.heading.calibrating() {
                    refuse(leg.id, out);
                    return AckResult::Refused;
                }
                if let LegKind::Turn { deg_c } = leg.kind {
                    if deg_c.unsigned_abs() > MAX_TURN_CDEG {
                        out(DevMsg::log(
                            LogLevel::Warn,
                            "leg refused: turn beyond +-720 deg",
                        ));
                        refuse(leg.id, out);
                        return AckResult::BadArgument;
                    }
                }
                let bad = match leg.kind {
                    LegKind::Reverse { mm } => {
                        mm == 0 || mm as f32 > self.params.get(Param::LimitsReverseMaxMm)
                    }
                    LegKind::ScanAim {
                        half_width_cdeg, ..
                    } => half_width_cdeg == 0 || half_width_cdeg > MAX_SCAN_HALF_CDEG,
                    _ => false,
                };
                if bad {
                    out(DevMsg::log(
                        LogLevel::Warn,
                        "leg refused: Reverse mm or ScanAim width out of range",
                    ));
                    refuse(leg.id, out);
                    return AckResult::BadArgument;
                }
                if needs_tof(&leg.kind) && !self.params.flag(Param::TofRangeTrusted) {
                    out(DevMsg::log(
                        LogLevel::Warn,
                        "leg refused: it needs ToF distances and tof.range_trusted = 0 (film on)",
                    ));
                    refuse(leg.id, out);
                    return AckResult::Refused;
                }
                let mut run = LegRun::new(
                    leg,
                    now_us,
                    self.odom.axle_mm(),
                    self.heading.yaw,
                    &self.params,
                );
                run.object_armed = core::mem::take(&mut self.scan_armed);
                if run.is_object() && !run.object_near() {
                    out(DevMsg::log(
                        LogLevel::Info,
                        "object stop without a ScanAim before it: safety.front_stop_mm applies",
                    ));
                }
                self.leg = Some(run);
                AckResult::Ok
            }
            HostMsg::LegAbort => {
                if let Some(l) = self.leg.as_mut() {
                    l.end(LegResult::Aborted);
                }
                // Drive and raw SetMotors stop too
                let had = self.drive.take().is_some() | self.raw.take().is_some();
                if had && self.leg.is_none() {
                    self.stop_outputs(now_us);
                }
                AckResult::Ok
            }
            HostMsg::Drive {
                v_mm_s,
                w_cdeg_s,
                ttl_ms,
            } => {
                if self.heading.calibrating() {
                    return AckResult::Refused;
                }
                self.scan_armed = false;
                if self.raw.take().is_some() {
                    self.stop_outputs(now_us);
                }
                self.abort_leg_now(out);
                let p = &self.params;
                let vmax = p.get(Param::LimitsMaxSpeedMmS);
                let wmax = p.rad(Param::LimitsMaxTurnDps);
                let ttl = (ttl_ms as f32).min(p.get(Param::LimitsDriveTtlMaxMs)) * 0.001;
                self.drive = Some(DriveCmd {
                    v: clamp(v_mm_s as f32, -vmax, vmax),
                    w: clamp(w_cdeg_s as f32 * 0.01 * DEG, -wmax, wmax),
                    until_us: now_us + us(ttl),
                });
                AckResult::Ok
            }
            HostMsg::SetMotors { left, right } => {
                self.drive = None;
                self.abort_leg_now(out);
                if left == 0 && right == 0 {
                    self.raw = None;
                    self.stop_outputs(now_us);
                } else {
                    let full = MOTOR_FULL as f32;
                    self.raw = Some(RawCmd {
                        duty: [
                            clamp(left as f32 / full, -1.0, 1.0),
                            clamp(right as f32 / full, -1.0, 1.0),
                        ],
                        until_us: now_us + WATCHDOG_MS as u64 * 1000,
                    });
                }
                AckResult::Ok
            }
            HostMsg::Stop => {
                self.raw = None;
                self.drive = None;
                self.abort_leg_now(out);
                self.stop_outputs(now_us);
                AckResult::Ok
            }
            HostMsg::SetParam { key, .. } if self.motion_active() && is_motion_critical(key) => {
                // A sign or geometry change mid-motion can turn the speed loop into positive
                // feedback: only while stopped. Gains and limits stay live-editable.
                AckResult::Refused
            }
            HostMsg::SetParam { key, value } => match self.params.set(key, value) {
                Ok(v) => {
                    if key == Param::ImuGyroBiasDps {
                        self.heading.reset_bias();
                    }
                    out(DevMsg::Param { key, value: v });
                    AckResult::Ok
                }
                Err(_) => AckResult::BadArgument,
            },
            HostMsg::GetParams => {
                for &key in Param::ALL {
                    out(DevMsg::Param {
                        key,
                        value: self.params.get(key),
                    });
                }
                AckResult::Ok
            }
            HostMsg::ZeroHeading => {
                if self.leg.is_some() {
                    return AckResult::Refused;
                }
                self.heading.zero();
                AckResult::Ok
            }
            HostMsg::GyroCalibrate { ms } => {
                if self.leg.is_some() || self.drive.is_some() || self.raw.is_some() {
                    return AckResult::Refused;
                }
                self.heading.start_calibration(ms);
                AckResult::Ok
            }
            HostMsg::ResetEncoders => {
                self.odom.relatch();
                AckResult::Ok
            }
            _ => AckResult::Unsupported,
        }
    }

    /// Link watchdog fired (no valid frame for WATCHDOG_MS): Drive and raw SetMotors stop at once;
    /// an active Leg runs on to its own end (timeout, max distance, safety stops), but at most
    /// safety.link_lost_max_mm further.
    pub fn watchdog_trip(&mut self, now_us: u64) {
        let axle = self.odom.axle_mm();
        let more = self.params.get(Param::SafetyLinkLostMaxMm);
        if let Some(l) = self.leg.as_mut() {
            if l.link_limit.is_none() {
                l.link_limit = Some((axle - l.start_axle_mm).abs() + more);
            }
        }
        let had = self.drive.is_some() || self.raw.is_some();
        self.drive = None;
        self.raw = None;
        if had && self.leg.is_none() {
            self.stop_outputs(now_us);
        }
    }

    fn stop_outputs(&mut self, now_us: u64) {
        self.dv = 0.0;
        self.dw = 0.0;
        self.duty = [0.0; 2];
        for p in self.pi.iter_mut() {
            p.reset();
        }
        self.brake_until_us = now_us + us(self.params.secs(Param::LegBrakeMs));
    }

    /// Hard end of the active leg (new command or Stop): LegDone Aborted at once.
    fn abort_leg_now(&mut self, out: &mut impl FnMut(DevMsg)) {
        if let Some(l) = self.leg.take() {
            let r = l.result.unwrap_or(LegResult::Aborted);
            self.emit_done(&l, r, out);
            self.stop_outputs(self.now_us);
        }
    }

    fn emit_done(&self, l: &LegRun, r: LegResult, out: &mut impl FnMut(DevMsg)) {
        let ms = (self.now_us.saturating_sub(l.start_us) / 1000) as u32;
        out(DevMsg::LegDone {
            id: l.leg.id,
            result: r,
            // ScanAim reports the closest front reading instead of the (zero) axle travel
            dist_mm: match &l.scan {
                Some(s) => s.min_r.map_or(0, |m| m as i32),
                None => (self.odom.axle_mm() - l.start_axle_mm) as i32,
            },
            yaw_cdeg: ((self.heading.yaw - l.start_yaw) / DEG * 100.0) as i32,
            ms,
        });
    }

    /// One control step (100 Hz nominal; dt is taken from t_us, clamped to 1..50 ms).
    pub fn tick(&mut self, s: &Sample, out: &mut impl FnMut(DevMsg)) -> Output {
        // control loops use dt clamped to 1..50 ms; the heading integrates the real gap (<= 0.5 s)
        let gap = self
            .last_us
            .map(|t| s.t_us.saturating_sub(t) as f32 * 1.0e-6);
        let dt = gap.map_or(0.01, |g| clamp(g, 0.001, 0.05));
        let dt_yaw = gap.map_or(0.01, |g| clamp(g, 0.001, 0.5));
        self.last_us = Some(s.t_us);
        self.now_us = s.t_us;
        let now = s.t_us;

        // ---- estimators ----
        self.odom.update(s.enc, dt, &self.params);
        let still = self.odom.no_count_s[0] > 0.05
            && self.odom.no_count_s[1] > 0.05
            && self.duty == [0.0; 2];
        let moving = self.odom.delta_mm != [0.0; 2] || self.duty != [0.0; 2];
        if let Some(r) = self.heading.update(
            s.gyro_z_dps,
            self.odom.yaw_rate,
            still,
            moving,
            dt_yaw,
            &self.params,
        ) {
            match r {
                CalResult::Bias(b) => match self.params.set_internal(Param::ImuGyroBiasDps, b) {
                    Ok(v) => {
                        self.heading.reset_bias();
                        out(DevMsg::log(LogLevel::Info, "gyro calibrate: bias set"));
                        out(DevMsg::Param {
                            key: Param::ImuGyroBiasDps,
                            value: v,
                        });
                    }
                    Err(_) => out(DevMsg::log(
                        LogLevel::Warn,
                        "gyro calibrate: bias out of range, not stored",
                    )),
                },
                CalResult::Moved => out(DevMsg::log(
                    LogLevel::Warn,
                    "gyro calibrate: robot moved, aborted",
                )),
                CalResult::NoGyro => {
                    out(DevMsg::log(LogLevel::Warn, "gyro calibrate: no gyro data"))
                }
            }
        }
        for i in 0..3 {
            let r = s.tof_mm[i].map(|raw| self.params.tof_correct(i, raw));
            if s.tof_mm[i].is_some() {
                self.tof_fail_s[i] = 0.0;
            } else {
                self.tof_fail_s[i] += dt;
            }
            self.tof_f[i] = self.tof[i].update(r, s.tof_new[i], dt, &self.params);
        }
        // Front emergency also on the unfiltered reading (2 in a row), so a wall closer than
        // wall.min_mm or inside a jump hold still stops the robot.
        let object_leg = self.leg.as_ref().is_some_and(|l| l.object_near());
        let stop_mm = if object_leg {
            self.params.get(Param::SafetyObjectStopMm)
        } else {
            self.params.get(Param::SafetyFrontStopMm)
        };
        self.front_fresh = s.tof_mm[1]
            .filter(|_| s.tof_new[1])
            .map(|raw| self.params.tof_correct(1, raw));
        let raw_close = s.tof_mm[1].is_some_and(|raw| self.params.tof_correct(1, raw) < stop_mm);
        if s.tof_new[1] || s.tof_mm[1].is_none() {
            self.front_close_n = if raw_close {
                self.front_close_n.saturating_add(1)
            } else {
                0
            };
        }
        self.front_close =
            self.front_close_n >= 2 || safety::front_emergency_at(self.tof_f[1], stop_mm);
        let trusted = self.params.flag(Param::TofRangeTrusted);
        if !trusted {
            // film on: short false readings must not stop anything (ToF legs are refused)
            self.front_close = false;
        }

        if !s.link_ok {
            self.watchdog_trip(now);
        }

        // ---- command ----
        self.too_close = false;
        if let Some(r) = self.raw {
            let p = &self.params;
            let vfwd = 0.5 * (self.odom.speed_mm_s[0] + self.odom.speed_mm_s[1]);
            let mut veto = false;
            if r.duty[0] + r.duty[1] > 0.0 && trusted {
                // forward raw duty gets the same front / side checks as Drive
                veto = self.front_close
                    || safety::side_too_close(self.tof_f[0], self.tof_f[2], p)
                    || self.front_lost(p)
                    || safety::front_cap(self.tof_f[1], vfwd, p).is_some_and(|c| c < vfwd);
            }
            let vref = [r.duty[0] * 1000.0, r.duty[1] * 1000.0];
            self.update_stall(r.duty, vref, dt);
            let p = &self.params;
            let stall = safety::stalled(r.duty, vref, self.stall_s, p);
            if now >= r.until_us {
                self.raw = None;
                self.stop_outputs(now);
            } else if veto || stall {
                self.raw = None;
                self.too_close = veto;
                self.stop_outputs(now);
                out(DevMsg::log(
                    LogLevel::Warn,
                    if veto {
                        "motors: front / side too close, stopped"
                    } else {
                        "motors: wheel stalled, stopped"
                    },
                ));
            } else if self.wrong_direction(r.duty, vref, dt, out) {
                self.raw = None;
            } else {
                self.duty = r.duty;
                return self.finish([r.duty[0], r.duty[1]], false, true);
            }
        }

        let (v, w, hard_stop) = if self.leg.is_some() {
            self.tick_leg(dt, out)
        } else if self.drive.is_some() {
            self.tick_drive(now, dt, out)
        } else {
            (0.0, 0.0, true)
        };

        // ---- wheel speed loops ----
        let half_t = 0.5 * self.params.track_mm();
        let vref = [v - w * half_t, v + w * half_t];
        let mut u = [0.0f32; 2];
        if !hard_stop {
            for (i, ui) in u.iter_mut().enumerate() {
                *ui = self.pi[i].step(vref[i], self.odom.speed_mm_s[i], dt, &self.params);
            }
        } else {
            for p in self.pi.iter_mut() {
                p.reset();
            }
        }
        let trim = self.params.trim();
        let max = self.params.get(Param::DriveMaxDuty);
        let step = self.params.get(Param::DriveDutySlew) * dt;
        for i in 0..2 {
            let target = clamp(u[i] * trim[i], -max, max);
            self.duty[i] = if hard_stop {
                0.0
            } else {
                slew(self.duty[i], target, step)
            };
        }

        if !hard_stop && self.wrong_direction(self.duty, vref, dt, out) {
            self.duty = [0.0; 2];
        }

        // ---- stall check (loops only) ----
        self.update_stall(if hard_stop { [0.0; 2] } else { self.duty }, vref, dt);
        if !hard_stop && safety::stalled(self.duty, vref, self.stall_s, &self.params) {
            if let Some(l) = self.leg.as_mut() {
                l.end(LegResult::Stalled);
            } else if self.drive.is_some() {
                self.drive = None;
                out(DevMsg::log(LogLevel::Warn, "drive: wheel stalled, stopped"));
            }
            self.stop_outputs(now);
        }

        let brake = self.duty == [0.0; 2] && now < self.brake_until_us;
        self.finish(self.duty, brake, false)
    }

    fn update_stall(&mut self, duty: [f32; 2], vref: [f32; 2], dt: f32) {
        let d = self.params.get(Param::SafetyStallDuty);
        for i in 0..2 {
            let driven = vref[i].abs() > 20.0 && duty[i].abs() > d;
            self.stall_s[i] = if driven && self.odom.delta_mm[i] == 0.0 {
                self.stall_s[i] + dt
            } else {
                0.0
            };
        }
    }

    /// Front ToF gave no data for longer than safety.sensor_timeout_ms (I2C error, dropped
    /// sensor) while its ranges are trusted and the veto is on.
    fn front_lost(&self, p: &Params) -> bool {
        p.flag(Param::TofRangeTrusted)
            && p.flag(Param::SafetyTooCloseEnable)
            && self.tof_fail_s[1] > p.secs(Param::SafetySensorTimeoutMs)
    }

    /// M1: a wheel turns against its command (|duty| > safety.stall_duty, duty and vref the same
    /// sign, wheel speed > 50 mm/s the other way) for safety.wrong_dir_ms: a motor or encoder
    /// sign is wrong. Stops everything and sends Fault WrongDirection (detail = wheel).
    fn wrong_direction(
        &mut self,
        duty: [f32; 2],
        vref: [f32; 2],
        dt: f32,
        out: &mut impl FnMut(DevMsg),
    ) -> bool {
        let p = &self.params;
        let dmin = p.get(Param::SafetyStallDuty);
        let lim = p.secs(Param::SafetyWrongDirMs);
        let mut hit = None;
        for i in 0..2 {
            let (d, s) = (duty[i], self.odom.speed_mm_s[i]);
            let against = d.abs() > dmin
                && vref[i] * d > 0.0
                && vref[i].abs() > 20.0
                && s * d < 0.0
                && s.abs() > 50.0;
            self.wrong_s[i] = if against { self.wrong_s[i] + dt } else { 0.0 };
            if self.wrong_s[i] > lim && hit.is_none() {
                hit = Some(i);
            }
        }
        let Some(i) = hit else {
            return false;
        };
        self.wrong_s = [0.0; 2];
        out(DevMsg::Fault {
            code: FaultCode::WrongDirection,
            detail: i as u16,
        });
        out(DevMsg::log(
            LogLevel::Error,
            "wheel runs against its command: check motor / encoder sign",
        ));
        if let Some(l) = self.leg.as_mut() {
            l.end(LegResult::Stalled);
        }
        self.drive = None;
        self.raw = None;
        self.stop_outputs(self.now_us);
        true
    }

    /// Output stage: deadband (loops only) and motor sign, to i16.
    fn finish(&mut self, duty: [f32; 2], brake: bool, raw: bool) -> Output {
        let sign = self.params.motor_sign();
        let db = self.params.deadband();
        let full = MOTOR_FULL as f32;
        let mut o = Output {
            duty: [0; 2],
            brake,
        };
        for i in 0..2 {
            let d = if !raw && duty[i].abs() < db[i] {
                0.0
            } else {
                duty[i]
            };
            o.duty[i] = clamp(d * sign[i] * full, -full, full) as i16;
        }
        self.out = o;
        o
    }

    /// Drive (teleop): ramped v/w with the too-close veto. Returns (v, w, hard_stop).
    fn tick_drive(&mut self, now: u64, dt: f32, _out: &mut impl FnMut(DevMsg)) -> (f32, f32, bool) {
        let Some(d) = self.drive else {
            return (0.0, 0.0, true);
        };
        let p = &self.params;
        let expired = now >= d.until_us;
        let (mut tv, tw) = if expired { (0.0, 0.0) } else { (d.v, d.w) };
        if tv > 0.0 && p.flag(Param::TofRangeTrusted) {
            let front = self.tof_f[1];
            if let Some(cap) = safety::front_cap(front, self.dv, p) {
                if cap < tv {
                    tv = cap;
                    self.too_close = true;
                }
            }
            if self.front_close
                || self.front_lost(p)
                || safety::side_too_close(self.tof_f[0], self.tof_f[2], p)
            {
                tv = 0.0;
                self.too_close = true;
            }
        }
        let acc = p.get(Param::LimitsAccelMmS2) * dt;
        let dec = p.get(Param::LimitsDecelMmS2) * dt;
        self.dv = ramp(self.dv, tv, acc, dec);
        if self.dv > tv && tv >= 0.0 && self.too_close {
            self.dv = tv; // the veto cuts at once
        }
        self.dw = slew(self.dw, tw, p.rad(Param::HeadingSlewDps2) * dt);
        if expired && self.dv == 0.0 && self.dw == 0.0 {
            self.drive = None;
            self.stop_outputs(now);
            return (0.0, 0.0, true);
        }
        (self.dv, self.dw, false)
    }

    /// Leg step. Returns (v mm/s, w rad/s, hard_stop) and emits LegDone when it ends.
    fn tick_leg(&mut self, dt: f32, out: &mut impl FnMut(DevMsg)) -> (f32, f32, bool) {
        let p = &self.params;
        let now = self.now_us;
        let yaw = self.heading.yaw;
        let rate = self.heading.rate;
        let axle = self.odom.axle_mm();
        let trusted = p.flag(Param::TofRangeTrusted);
        // film on: no ToF range is used (legs that need one are refused at start)
        let tof_f = if trusted { self.tof_f } else { [None; 3] };
        let tof_fail = self.tof_fail_s;
        let speeds = self.odom.speed_mm_s;
        let front_close = self.front_close;
        let front_fresh = if trusted { self.front_fresh } else { None };
        let enc_rate = self.odom.yaw_rate;
        // audit M-B: a pivot with a side ToF nearly touching something stops (film on: no data)
        let clear = p.get(Param::TurnSpinClearMm);
        let spin_close = [tof_f[0], tof_f[2]]
            .iter()
            .any(|r| matches!(r, Some(x) if *x < clear));
        let Some(l) = self.leg.as_mut() else {
            return (0.0, 0.0, true);
        };
        let elapsed = now.saturating_sub(l.start_us) as f32 * 1.0e-6;
        let travelled = axle - l.start_axle_mm;

        // ---- generic end conditions ----
        if l.result.is_none() {
            let lim = l.link_limit.map_or(l.max_dist, |x| x.min(l.max_dist));
            if elapsed > l.timeout_s {
                // a turn that is inside 2 x tolerance at its timeout did its job
                let near = l.phase == LegPhase::Turn
                    && (l.turn.target - yaw).abs() < 2.0 * p.rad(Param::TurnToleranceDeg);
                l.end(if near {
                    LegResult::Done
                } else {
                    LegResult::Timeout
                });
            } else if travelled.abs() > lim {
                l.end(LegResult::MaxDistance);
            }
        }

        let mut result = (0.0, 0.0, false);
        let mut yaw_corr = 0.0;
        let mut bias_corr = 0.0;
        match l.phase {
            LegPhase::Settle => {
                // standstill before the turn: wheels braked, heading frozen and bias re-estimated
                // by the zero-velocity update in Heading
                l.settle_s += dt;
                if l.settle_s >= p.secs(Param::LegSettleMs) {
                    l.phase = if l.scan.is_some() {
                        LegPhase::Scan
                    } else {
                        LegPhase::Turn
                    };
                }
                result = (0.0, 0.0, true);
            }
            LegPhase::Turn => {
                let (w, done) = l.turn.step(yaw, rate, dt, p);
                l.w = w;
                l.enc_yaw += enc_rate * dt;
                // encoder bound: a pivot turn moves the axle ~0 and the wheels by the arc only
                let runaway =
                    travelled.abs() > TURN_MAX_AXLE_MM || l.enc_yaw.abs() > 1.5 * l.turn_span + 0.5;
                if spin_close && l.result.is_none() {
                    out(DevMsg::log(LogLevel::Warn, "turn: side ToF below turn.spin_clear_mm"));
                    l.end(LegResult::TooClose);
                    self.too_close = true;
                } else if runaway && l.result.is_none() {
                    out(DevMsg::log(
                        LogLevel::Warn,
                        "turn: encoder travel beyond the turn (wheel sign, slip or stuck)",
                    ));
                    l.end(LegResult::MaxDistance);
                } else if done {
                    let gap = (yaw - l.start_yaw) - l.enc_yaw;
                    if self.heading.imu_ok && gap.abs() > p.rad(Param::TurnGyroMismatchDeg) {
                        out(DevMsg::log(
                            LogLevel::Warn,
                            "turn: gyro and encoder yaw disagree (slip or bad gyro params)",
                        ));
                    }
                    l.end(LegResult::Done);
                } else {
                    result = (0.0, w, false);
                }
            }
            LegPhase::Scan => {
                let (w, settled) = l.turn.step(yaw, rate, dt, p);
                // a sweep stage ends once inside the tolerance (the next stage takes over):
                // waiting to settle can limit-cycle on a small turn
                let sc_stage = l.scan.as_ref().map_or(0, |s| s.stage);
                // stage 4: stopped after the aim, wait for the turn to coast out
                let w = if sc_stage == 4 { 0.0 } else { w };
                let near = (l.turn.target - yaw).abs() < p.rad(Param::TurnToleranceDeg);
                // The aim (stage 3) runs at scan rate and ends when the PREDICTED heading
                // (yaw + rate x turn.lead_ms) reaches the target: the brake then carries it the
                // rest of the way (a tight settle hunts with ~100 ms motor lag + static friction).
                let done = if sc_stage == 3 {
                    let dir = l.scan.as_ref().map_or(1.0, |s| s.aim_dir);
                    let pred = yaw + rate * p.secs(Param::TurnLeadMs);
                    (l.turn.target - pred) * dir < 0.2 * DEG || settled
                } else if sc_stage == 4 {
                    rate.abs() < AIM_STILL_DPS * DEG
                } else {
                    near || settled
                };
                l.w = w;
                let sc = l.scan.as_mut().expect("scan leg");
                if let (1 | 2, Some(r)) = (sc.stage, front_fresh) {
                    // the reading is tof.lag_ms older than this heading
                    sc.record(yaw - rate * p.secs(Param::TofLagMs), r);
                }
                let mut next = None;
                if done {
                    let st = sc.stage;
                    // sweep 1 runs to +hw, sweep 2 to -hw; each goes 6 deg further (up to twice)
                    // when the closest run touches its end edge (wide cone: the bottle is seen
                    // up to half a cone off-axis, so a bottle near the edge has a run past it)
                    let dir = if st == 1 { 1.0 } else { -1.0 };
                    if (st == 1 || st == 2)
                        && sc.ext[st as usize - 1] < scan::EXTEND_MAX
                        && (l.turn.target + dir * scan::EXTEND_RAD - sc.yaw0).abs()
                            <= SCAN_MAX_RAD + 1e-4
                        && sc.end_touched()
                    {
                        sc.ext[st as usize - 1] += 1;
                        next = Some((l.turn.target + dir * scan::EXTEND_RAD, sc.rate, st));
                    } else {
                        match st {
                            0 => next = Some((sc.yaw0 + sc.hw, sc.rate, 1)),
                            1 => {
                                sc.finish_sweep(0);
                                next = Some((sc.yaw0 - sc.hw, sc.rate, 2));
                            }
                            2 => {
                                sc.finish_sweep(1);
                                // nothing found: back to the start heading
                                let aim = sc.aim().unwrap_or(0.0);
                                next = Some((sc.yaw0 + aim, sc.rate, 3));
                            }
                            // the predicted stop hit: coast out, then check where it ended
                            3 => next = Some((l.turn.target, sc.rate, 4)),
                            // the coast depends on the motor lag vs turn.lead_ms (short or long by
                            // ~1 deg = ~8 mm at the bottle): nudge again, at most AIM_NUDGES times
                            4 if (l.turn.target - yaw).abs() > AIM_REDO_DEG * DEG
                                && sc.nudges < AIM_NUDGES =>
                            {
                                sc.nudges += 1;
                                next = Some((l.turn.target, sc.rate, 3));
                            }
                            _ => {}
                        }
                    }
                    if let Some((_, _, s)) = next {
                        sc.stage = s;
                    }
                }
                let found = sc.aim().is_some();
                if spin_close && l.result.is_none() {
                    out(DevMsg::log(LogLevel::Warn, "scan: side ToF below turn.spin_clear_mm"));
                    l.end(LegResult::TooClose);
                    self.too_close = true;
                } else if travelled.abs() > TURN_MAX_AXLE_MM && l.result.is_none() {
                    out(DevMsg::log(
                        LogLevel::Warn,
                        "scan: axle moved (wheel sign, slip or pushed)",
                    ));
                    l.end(LegResult::MaxDistance);
                } else if let Some((target, w_lim, _)) = next {
                    let mut t = TurnCtl::new(target);
                    t.w_lim = w_lim;
                    if let Some(s) = l.scan.as_mut() {
                        if s.stage == 3 {
                            s.aim_dir = if target >= yaw { 1.0 } else { -1.0 };
                            // keep driving until the predicted-heading stop above
                            t.tol = 0.3 * DEG;
                        }
                    }
                    l.turn = t;
                    result = (0.0, l.w, false);
                } else if done {
                    if found {
                        l.end(LegResult::Done);
                        self.scan_armed = true;
                    } else {
                        // nothing within range (no LegResult::NotFound: robotd and the sim map
                        // LegResult exhaustively); dist_mm 0, back at the start heading
                        let wide = l.scan.as_ref().is_some_and(|s| s.wide);
                        out(DevMsg::log(
                            LogLevel::Info,
                            if wide {
                                "scan: closest run too wide for a bottle (a wall)"
                            } else {
                                "scan: nothing within range"
                            },
                        ));
                        l.end(LegResult::SensorLost);
                    }
                } else {
                    result = (0.0, w, false);
                }
            }
            LegPhase::Run => {
                let psi = yaw - l.axis;
                let rev = l.reverse();
                let (xl, xr) = wall::side_walls(p, tof_f[0], tof_f[2], psi);
                let front_ax = wall::front_wall(p, tof_f[1], psi);
                // safety first
                let object = l.is_object();
                let side_close = if object {
                    safety::side_too_close_always(tof_f[0], tof_f[2], p)
                } else {
                    safety::side_too_close(tof_f[0], tof_f[2], p)
                };
                // Reverse moves away from the front: only the side veto applies
                if (front_close && !rev) || side_close {
                    l.end(LegResult::TooClose);
                    self.too_close = true;
                }
                // C2: no front data while ranges are trusted: creep, then SensorLost
                let front_gone =
                    !rev && trusted && tof_fail[1] > p.secs(Param::SafetySensorTimeoutMs);
                if !rev && trusted && tof_fail[1] > p.secs(Param::SafetySensorLostMs) {
                    l.end(LegResult::SensorLost);
                }
                // heading target
                let mut slow = false;
                let off = match l.side() {
                    Some((side, sp)) => {
                        let (e, mode) = wall::lateral_error(p, side, sp, xl, xr);
                        let off = l.wall.step(e, mode, dt, p);
                        slow |= l.wall.last_e.abs() > p.get(Param::WallSlowErrMm);
                        // Wall trim: centred between both walls and the error flat over the last
                        // 150 mm means the robot is parallel to the corridor, so the heading should
                        // equal the axis: pull it there with time constant heading.wall_trim_tau_s.
                        let tau = p.get(Param::HeadingWallTrimTauS);
                        if tau > 0.0 && mode == wall::WallMode::Centre && e.abs() < 30.0 {
                            match l.trim_e0 {
                                Some(e0) if travelled - l.trim_s0 >= 150.0 => {
                                    l.parallel = ((e - e0) / (travelled - l.trim_s0)).abs() < 0.02;
                                    l.trim_s0 = travelled;
                                    l.trim_e0 = Some(e);
                                }
                                Some(_) => {}
                                None => {
                                    l.trim_s0 = travelled;
                                    l.trim_e0 = Some(e);
                                }
                            }
                            if l.parallel && rate.abs() < 5.0 * DEG {
                                // complementary filter on heading + integral on gyro bias
                                // (critically damped: ki = 1 / (4 tau^2))
                                let err = yaw - l.axis;
                                yaw_corr = (dt / tau).min(1.0) * err;
                                bias_corr = err / (4.0 * tau * tau) * dt / DEG;
                            }
                        } else {
                            l.trim_e0 = None;
                            l.parallel = false;
                        }
                        off
                    }
                    None => 0.0,
                };
                let psi_cmd = l.axis + off;
                let herr = psi_cmd - yaw;
                slow |= herr.abs() > p.rad(Param::WallSlowAngleDeg);
                let wmax = p.rad(Param::HeadingMaxRateDps);
                let wt = clamp(
                    p.get(Param::HeadingKp) * herr - p.get(Param::HeadingKd) * rate,
                    -wmax,
                    wmax,
                );
                l.w = slew(l.w, wt, p.rad(Param::HeadingSlewDps2) * dt);

                // speed target and caps
                let mut vt = l.cruise(p);
                if object {
                    vt = vt.min(p.get(Param::LimitsObjectSpeedMmS));
                }
                if slow {
                    vt = vt.min(p.get(Param::WallSlowSpeedMmS));
                }
                if front_gone {
                    vt = vt.min(p.get(Param::LimitsMinSpeedMmS));
                }
                let acc = p.get(Param::LimitsAccelMmS2) * dt;
                let dec = p.get(Param::LimitsDecelMmS2) * dt;
                l.v = ramp(l.v, vt, acc, dec);
                if front_gone {
                    l.v = l.v.min(vt); // cut at once, not on the decel ramp
                }
                let tol = p.get(Param::LegStopTolMm);
                let vmin = p.get(Param::LimitsMinSpeedMmS);
                let rem = match l.stop_cond() {
                    StopCond::Distance { mm } => {
                        Some(mm as f32 - if rev { -travelled } else { travelled })
                    }
                    StopCond::FrontWall { mm } => front_ax.map(|f| f - mm as f32),
                    StopCond::SideOpen { side, min_mm } => {
                        let min = if min_mm > 0 {
                            min_mm as f32
                        } else {
                            p.get(Param::WallOpenMm)
                        };
                        let (cl, cr) = match side {
                            WallSide::Left => (true, false),
                            WallSide::Right => (false, true),
                            _ => (true, true),
                        };
                        let lost = p.secs(Param::SafetySensorLostMs);
                        if (cl && tof_fail[0] > lost) || (cr && tof_fail[2] > lost) {
                            l.end(LegResult::SensorLost);
                        }
                        // freeze the detector while a sensor has no data at all
                        let ol = cl && tof_fail[0] == 0.0 && l.open[0].update(xl, min, p);
                        let or = cr && tof_fail[2] == 0.0 && l.open[1].update(xr, min, p);
                        if ol || or {
                            l.end(LegResult::Done);
                        }
                        None
                    }
                    StopCond::Object { mm } | StopCond::ObjectConfirmed { mm } => {
                        tof_f[1].map(|f| f - mm as f32)
                    }
                    StopCond::None => None,
                };
                // an Object stop ends AT its mm (audit L-A): the 2 mm margin to the object stop
                // is in the Pi's clamp; the others keep leg.stop_tol_mm
                let tol = if object { 0.0 } else { tol };
                if let Some(rem) = rem {
                    if rem <= tol {
                        l.end(LegResult::Done);
                    } else {
                        let floor = if object {
                            vmin.min(p.get(Param::LimitsObjectSpeedMmS))
                        } else {
                            vmin
                        };
                        let cap = safety::stop_cap(rem - tol, l.v, p).max(floor);
                        l.v = l.v.min(cap);
                    }
                }
                let front_lim = if l.object_near() {
                    p.get(Param::SafetyObjectStopMm)
                } else {
                    p.get(Param::SafetyFrontStopMm)
                };
                if let Some(cap) =
                    safety::front_cap_at(tof_f[1], l.v, front_lim, p).filter(|_| !rev)
                {
                    if cap < l.v {
                        l.v = cap;
                        self.too_close = true;
                    }
                }
                // never spin a wheel backwards while going forward: limit the yaw rate to v / (T/2)
                let wlim = l.v.max(0.0) / (0.5 * p.track_mm());
                let w = clamp(l.w, -wlim, wlim);
                if l.result.is_none() {
                    let v = l.v.max(0.0);
                    result = (if rev { -v } else { v }, w, false);
                }
            }
            LegPhase::Aborting => {
                let rev = l.reverse();
                let dec = p.get(Param::LimitsDecelMmS2) * dt;
                l.v = ramp(l.v, 0.0, 0.0, dec);
                if let Some(c) = safety::front_cap(tof_f[1], l.v, p).filter(|_| !rev) {
                    l.v = l.v.min(c.max(0.0));
                }
                if front_close && !rev && l.v > 0.0 {
                    l.v = 0.0;
                    l.w = 0.0;
                }
                l.w = slew(l.w, 0.0, p.rad(Param::HeadingSlewDps2) * dt);
                if l.v.abs() > 1.0 || l.w.abs() > 0.02 {
                    result = (if rev { -l.v } else { l.v }, l.w, false);
                } else {
                    l.phase = LegPhase::Ending;
                }
            }
            LegPhase::Ending | LegPhase::Idle => {}
        }

        self.heading.yaw -= yaw_corr;
        if bias_corr != 0.0 {
            self.heading.adjust_bias_robot(bias_corr, &self.params);
        }
        let Some(l) = self.leg.as_mut() else {
            return (0.0, 0.0, true);
        };
        if matches!(l.phase, LegPhase::Ending) {
            l.ending_s += dt;
            let stopped = speeds[0].abs() < 15.0 && speeds[1].abs() < 15.0;
            if stopped || l.ending_s > 0.5 {
                let l = self.leg.take().expect("leg");
                let r = l.result.unwrap_or(LegResult::Done);
                self.emit_done(&l, r, out);
                self.stop_outputs(now);
            } else if l.ending_s <= dt * 1.5 {
                self.brake_until_us = now + us(self.params.secs(Param::LegBrakeMs));
            }
            return (0.0, 0.0, true);
        }
        result
    }

    /// Fill the v1 telemetry fields and this crate's status bits (other bits untouched).
    pub fn telemetry(&self, base: &mut Telemetry) {
        base.motors = self.out.duty;
        let ok = self.heading.imu_ok;
        base.yaw_cdeg = ok.then(|| (self.heading.yaw / DEG * 100.0) as i32);
        base.gyro_z_cdps = self
            .heading
            .gyro_robot_dps
            .filter(|_| ok)
            .map(|w| (w * 100.0) as i32);
        base.wheel_mm_s = [
            self.odom.speed_mm_s[0] as i16,
            self.odom.speed_mm_s[1] as i16,
        ];
        base.leg_id = self.leg.as_ref().map_or(0, |l| l.leg.id);
        base.leg_phase = self.leg.as_ref().map_or(0, |l| l.phase as u8);
        let mine = status::LEG_ACTIVE
            | status::TOO_CLOSE
            | status::IMU_OK
            | status::PARAMS_DEFAULT
            | status::DRIVE_ACTIVE
            | status::MOTORS_ON;
        let mut st = base.status & !mine;
        if self.leg.is_some() {
            st |= status::LEG_ACTIVE;
        }
        if self.too_close {
            st |= status::TOO_CLOSE;
        }
        if ok {
            st |= status::IMU_OK;
        }
        if self.params.is_default() {
            st |= status::PARAMS_DEFAULT;
        }
        if self.drive.is_some() {
            st |= status::DRIVE_ACTIVE;
        }
        if self.out.duty != [0; 2] {
            st |= status::MOTORS_ON;
        }
        base.status = st;
    }
}
