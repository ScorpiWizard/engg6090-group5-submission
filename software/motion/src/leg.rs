//! Leg state: what is running, its start point, its controllers and how it ends.
//! The per-tick logic lives in [`crate::device::Device::tick`] so all actuation stays in one place.
use g5_protocol::{Leg, LegKind, LegResult, Param, StopCond, WallSide};

use crate::math::{round, DEG};
use crate::params::Params;
use crate::scan::Scan;
use crate::turn::TurnCtl;
use crate::wall::{OpenDetect, WallLoop};

/// Telemetry.leg_phase values.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
#[repr(u8)]
pub enum LegPhase {
    #[default]
    Idle = 0,
    /// Forward leg running (follow / straight).
    Run = 1,
    /// Turning in place.
    Turn = 2,
    /// Leg ended, waiting for the wheels to stop before LegDone.
    Ending = 3,
    /// Controlled stop after LegAbort (decelerating).
    Aborting = 4,
    /// Standstill before a turn (leg.settle_ms): brake, gyro bias re-estimated.
    Settle = 5,
    /// ScanAim: sweeping / aiming.
    Scan = 6,
}

#[derive(Clone, Debug)]
pub struct LegRun {
    pub leg: Leg,
    /// Set by the Device when the leg before this one was a ScanAim that found an object.
    pub object_armed: bool,
    pub phase: LegPhase,
    pub start_us: u64,
    pub start_axle_mm: f32,
    pub start_yaw: f32,
    /// Corridor axis this leg holds (rad, same frame as the integrated yaw).
    pub axis: f32,
    pub timeout_s: f32,
    pub v: f32,
    pub w: f32,
    pub turn: TurnCtl,
    pub wall: WallLoop,
    pub open: [OpenDetect; 2],
    /// Seconds the sensor this leg needs has had no data at all (read failures).
    pub need_lost_s: f32,
    pub result: Option<LegResult>,
    pub ending_s: f32,
    /// Wall-trim checkpoint (travel mm, lateral error mm) and whether the last 150 mm were parallel.
    pub trim_s0: f32,
    pub trim_e0: Option<f32>,
    pub parallel: bool,
    /// Encoder-only yaw change during a turn (gyro cross-check), rad.
    pub enc_yaw: f32,
    /// Seconds spent in LegPhase::Settle.
    pub settle_s: f32,
    /// Distance bound (mm of axle travel): max_dist_mm, or limits.leg_max_dist_default_mm for 0.
    pub max_dist: f32,
    /// Travel bound set when the link was lost mid-leg (|travel| at loss + safety.link_lost_max_mm).
    pub link_limit: Option<f32>,
    /// |turn angle| asked for, rad (encoder travel bound of a Turn).
    pub turn_span: f32,
    /// ScanAim state.
    pub scan: Option<Scan>,
}

/// The leg uses ToF ranges as distances (wall loop, front wall, bottle, side opening): refused
/// while tof.range_trusted = 0.
pub fn needs_tof(kind: &LegKind) -> bool {
    match *kind {
        LegKind::FollowWall { .. } | LegKind::ScanAim { .. } => true,
        LegKind::Straight { stop } => matches!(
            stop,
            StopCond::FrontWall { .. }
                | StopCond::Object { .. }
                | StopCond::ObjectConfirmed { .. }
                | StopCond::SideOpen { .. }
        ),
        _ => false,
    }
}

/// Leg axis: the heading snapped to the heading.snap_deg grid when within
/// heading.snap_window_deg of it; otherwise the current heading (e.g. after a bottle approach turn).
pub fn snap_axis(yaw: f32, p: &Params) -> f32 {
    let g = p.rad(Param::HeadingSnapDeg);
    if g <= 0.0 {
        return yaw;
    }
    let s = round(yaw / g) * g;
    if (yaw - s).abs() <= p.rad(Param::HeadingSnapWindowDeg) {
        s
    } else {
        yaw
    }
}

impl LegRun {
    pub fn new(leg: Leg, now_us: u64, axle_mm: f32, yaw: f32, p: &Params) -> Self {
        // a bottle approach holds the heading it was aimed at (ScanAim), never the grid
        let axis = match leg.kind {
            LegKind::Straight {
                stop: StopCond::Object { .. } | StopCond::ObjectConfirmed { .. },
            } => yaw,
            _ => snap_axis(yaw, p),
        };
        let (phase, turn, timeout_ms) = match leg.kind {
            LegKind::Turn { deg_c } => {
                let delta = deg_c as f32 * 0.01 * DEG;
                // multiples of the snap grid turn from the snapped axis (errors do not add up)
                let g = p.get(Param::HeadingSnapDeg);
                let deg = deg_c as f32 * 0.01;
                let on_grid = g > 0.0 && (deg / g - round(deg / g)).abs() * g < 0.5;
                let base = if on_grid { axis } else { yaw };
                let t = 1500.0 + 15.0 * deg.abs() + p.get(Param::LegSettleMs);
                let ph = if p.get(Param::LegSettleMs) > 0.0 {
                    LegPhase::Settle
                } else {
                    LegPhase::Turn
                };
                let mut tc = TurnCtl::new(base + delta);
                // Turn legs carry the turn rate in speed_mm_s (deg/s); 0 = turn.max_rate_dps
                if leg.speed_mm_s > 0 {
                    tc.w_lim = leg.speed_mm_s as f32 * DEG;
                }
                (ph, tc, t)
            }
            LegKind::ScanAim {
                half_width_cdeg, ..
            } => {
                let hw = half_width_cdeg as f32 * 0.01;
                let rate = if leg.speed_mm_s > 0 {
                    leg.speed_mm_s as f32
                } else {
                    p.get(Param::TurnScanRateDps)
                };
                // settle + 4 turns + sweeping 6 x hw (with margin)
                let t = p.get(Param::LegSettleMs) + 6000.0 + 1500.0 * 6.0 * hw / rate;
                let ph = if p.get(Param::LegSettleMs) > 0.0 {
                    LegPhase::Settle
                } else {
                    LegPhase::Scan
                };
                (ph, TurnCtl::new(yaw - hw * DEG), t)
            }
            _ => (
                LegPhase::Run,
                TurnCtl::default(),
                p.get(Param::LegDefaultTimeoutMs),
            ),
        };
        let scan = match leg.kind {
            LegKind::ScanAim {
                half_width_cdeg,
                max_range_mm,
            } => {
                let rate = if leg.speed_mm_s > 0 {
                    leg.speed_mm_s as f32
                } else {
                    p.get(Param::TurnScanRateDps)
                };
                let max_r = if max_range_mm > 0 {
                    max_range_mm as f32
                } else {
                    p.get(Param::WallMaxMm)
                };
                let mut s = Scan::new(
                    yaw,
                    half_width_cdeg as f32 * 0.01 * DEG,
                    rate * DEG,
                    max_r,
                    p.get(Param::TurnScanBandMm),
                );
                s.obj_r = p.get(Param::TurnScanObjRMm);
                s.fov = p.rad(Param::TofFovDeg);
                s.sensor_y = p.get(Param::TofFrontYMm);
                Some(s)
            }
            _ => None,
        };
        let timeout_s = if leg.timeout_ms > 0 {
            leg.timeout_ms as f32 * 0.001
        } else {
            timeout_ms * 0.001
        };
        // every leg ends by limits.leg_timeout_max_ms, whatever the Pi asked for
        let timeout_s = timeout_s.min(p.secs(Param::LimitsLegTimeoutMaxMs));
        let max_dist = if leg.max_dist_mm > 0 {
            leg.max_dist_mm as f32
        } else {
            p.get(Param::LimitsLegMaxDistDefaultMm)
        };
        let turn_span = (turn.target - yaw).abs();
        Self {
            leg,
            phase,
            start_us: now_us,
            start_axle_mm: axle_mm,
            start_yaw: yaw,
            axis,
            timeout_s,
            v: 0.0,
            w: 0.0,
            turn,
            wall: WallLoop::default(),
            open: Default::default(),
            need_lost_s: 0.0,
            result: None,
            ending_s: 0.0,
            trim_s0: 0.0,
            trim_e0: None,
            parallel: false,
            enc_yaw: 0.0,
            settle_s: 0.0,
            max_dist,
            link_limit: None,
            turn_span,
            scan,
            object_armed: false,
        }
    }

    pub fn stop_cond(&self) -> StopCond {
        match self.leg.kind {
            LegKind::FollowWall { stop, .. } | LegKind::Straight { stop } => stop,
            LegKind::Reverse { mm } => StopCond::Distance { mm },
            _ => StopCond::None,
        }
    }

    /// Bottle approach (StopCond::Object).
    pub fn is_object(&self) -> bool {
        matches!(
            self.stop_cond(),
            StopCond::Object { .. } | StopCond::ObjectConfirmed { .. }
        )
    }

    /// Bottle approach right after a ScanAim that found an object, or ObjectConfirmed (the host
    /// vouches): only then the front stop is safety.object_stop_mm (5) instead of
    /// safety.front_stop_mm (25) (audit H-B).
    pub fn object_near(&self) -> bool {
        match self.stop_cond() {
            StopCond::ObjectConfirmed { .. } => true,
            StopCond::Object { .. } => self.object_armed,
            _ => false,
        }
    }

    /// Wall side the loop follows (Straight: none).
    pub fn side(&self) -> Option<(WallSide, f32)> {
        match self.leg.kind {
            LegKind::FollowWall {
                side, setpoint_mm, ..
            } => Some((side, setpoint_mm as f32)),
            _ => None,
        }
    }

    /// Reverse leg (drives backwards; speeds here are magnitudes).
    pub fn reverse(&self) -> bool {
        matches!(self.leg.kind, LegKind::Reverse { .. })
    }

    /// Cruise speed for this leg, mm/s (magnitude).
    pub fn cruise(&self, p: &Params) -> f32 {
        if self.reverse() {
            let cap = p.get(Param::LimitsReverseSpeedMmS);
            let v = self.leg.speed_mm_s as f32;
            return if v > 0.0 { v.min(cap) } else { cap };
        }
        let v = if self.leg.speed_mm_s > 0 {
            self.leg.speed_mm_s as f32
        } else {
            p.get(Param::LegDefaultSpeedMmS)
        };
        v.min(p.get(Param::LimitsMaxSpeedMmS))
    }

    /// End the leg (first reason wins).
    pub fn end(&mut self, r: LegResult) {
        if self.result.is_none() {
            self.result = Some(r);
            self.phase = if r == LegResult::Aborted {
                LegPhase::Aborting
            } else {
                LegPhase::Ending
            };
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn snapping() {
        let p = Params::new();
        assert!((snap_axis(5.0 * DEG, &p)).abs() < 1e-6);
        assert!((snap_axis(86.0 * DEG, &p) - 90.0 * DEG).abs() < 1e-5);
        assert!((snap_axis(45.0 * DEG, &p) - 45.0 * DEG).abs() < 1e-6);
        // outside the 5 deg window: keep the heading (bottle approach turned 9.9 deg)
        assert!((snap_axis(9.9 * DEG, &p) - 9.9 * DEG).abs() < 1e-6);
        assert!((snap_axis(94.0 * DEG, &p) - 90.0 * DEG).abs() < 1e-5);
        let l = Leg {
            id: 1,
            kind: LegKind::Turn { deg_c: 9000 },
            speed_mm_s: 0,
            timeout_ms: 0,
            max_dist_mm: 0,
        };
        let r = LegRun::new(l, 0, 0.0, 3.0 * DEG, &p);
        assert!((r.turn.target - 90.0 * DEG).abs() < 1e-5);
        assert!((r.timeout_s - 3.1).abs() < 1e-4);
        assert_eq!(r.phase, LegPhase::Settle);
    }
}
