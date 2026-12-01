//! In-place turn: trapezoid / sqrt profile on the remaining angle, P term near the end, minimum
//! rate so the wheels keep moving, settle on tolerance + rate for settle_ms. Uses the fused
//! heading (gyro, or encoder yaw when the IMU is missing).
use g5_protocol::Param;

use crate::math::{clamp, slew, sqrt};
use crate::params::Params;

#[derive(Clone, Debug, Default)]
pub struct TurnCtl {
    pub target: f32,
    pub w_cmd: f32,
    /// Leg's rate limit, rad/s (Turn speed_mm_s carries deg/s); 0 = params only.
    pub w_lim: f32,
    /// Tolerance override, rad (0 = turn.tolerance_deg). ScanAim's aim uses a tighter one.
    pub tol: f32,
    settle_s: f32,
}

impl TurnCtl {
    pub fn new(target: f32) -> Self {
        Self {
            target,
            ..Self::default()
        }
    }

    /// Returns (yaw rate command rad/s, settled).
    pub fn step(&mut self, yaw: f32, rate: f32, dt: f32, p: &Params) -> (f32, bool) {
        let err = self.target - yaw;
        // profile on the predicted error: with motor lag the yaw keeps moving ~rate x lag after
        // the command drops
        let err_p = err - rate * p.secs(Param::TurnLeadMs);
        let tol = if self.tol > 0.0 {
            self.tol
        } else {
            p.rad(Param::TurnToleranceDeg)
        };
        let alpha = p.rad(Param::TurnAccelDps2);
        let mut w_max = p
            .rad(Param::TurnMaxRateDps)
            .min(p.rad(Param::LimitsMaxTurnDps));
        if self.w_lim > 0.0 {
            w_max = w_max.min(self.w_lim);
        }
        // The minimum rate fades out inside 3 x tolerance: a full turn.min_rate_dps right at the
        // tolerance overshoots it with 30-80 ms motor lag and the turn hunts.
        let w_min = p.rad(Param::TurnMinRateDps) * (err_p.abs() / (3.0 * tol)).min(1.0);
        let w_prof = sqrt(2.0 * alpha * err_p.abs()).min(w_max);
        let w_p = (p.get(Param::TurnKp) * err_p).abs();
        let mut w = w_prof.min(w_p.max(w_min));
        if err.abs() < tol && err_p.abs() < tol {
            w = 0.0;
        }
        let w = clamp(w, 0.0, w_max).copysign(err_p);
        self.w_cmd = slew(self.w_cmd, w, alpha * dt);
        if err.abs() < tol && rate.abs() < p.rad(Param::TurnSettleRateDps) {
            self.settle_s += dt;
        } else {
            self.settle_s = 0.0;
        }
        (self.w_cmd, self.settle_s >= p.secs(Param::TurnSettleMs))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::DEG;
    #[test]
    fn ideal_plant_reaches_target() {
        let p = Params::new();
        for target_deg in [90.0f32, -90.0, 180.0] {
            let mut t = TurnCtl::new(target_deg * DEG);
            let (mut yaw, mut ms) = (0.0f32, 0);
            loop {
                let (w, done) = t.step(yaw, t.w_cmd, 0.01, &p);
                if done {
                    break;
                }
                yaw += w * 0.01;
                ms += 10;
                assert!(ms < 5000);
            }
            assert!((yaw / DEG - target_deg).abs() < 1.0, "{}", yaw / DEG);
        }
    }
}
