//! Per-wheel speed loop: feedforward (ks + kv * v) + PI with conditional-integration anti-windup.
//! Output is a duty fraction (forward +), before trim / deadband / sign (see device output stage).
use g5_protocol::Param;

use crate::math::clamp;
use crate::params::Params;

#[derive(Clone, Debug, Default)]
pub struct WheelPi {
    pub i: f32,
}

impl WheelPi {
    pub fn reset(&mut self) {
        self.i = 0.0;
    }

    /// `vref`, `v` in mm/s. Returns duty fraction in -max_duty..max_duty.
    pub fn step(&mut self, vref: f32, v: f32, dt: f32, p: &Params) -> f32 {
        if vref == 0.0 {
            // Stop: no feedforward, bleed the integrator so a stop does not creep.
            self.i = 0.0;
            return 0.0;
        }
        let max = p.get(Param::DriveMaxDuty);
        let ks = p.get(Param::DriveKs);
        let kv = p.get(Param::DriveKv);
        let kp = p.get(Param::SpeedKp);
        let ki = p.get(Param::SpeedKi);
        let imax = p.get(Param::SpeedIMax);
        let vref_m = vref * 0.001;
        let e = (vref - v) * 0.001; // m/s
        let ff = ks.copysign(vref_m) + kv * vref_m;
        let u_unsat = ff + kp * e + self.i;
        let u = clamp(u_unsat, -max, max);
        // Conditional integration: only integrate when not saturated, or when the error unwinds it.
        if u == u_unsat || (u_unsat > max && e < 0.0) || (u_unsat < -max && e > 0.0) {
            self.i = clamp(self.i + ki * e * dt, -imax, imax);
        }
        u
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn ff_and_windup() {
        let p = Params::new();
        let mut w = WheelPi::default();
        let u = w.step(300.0, 300.0, 0.01, &p);
        assert!((u - (0.12 + 1.3 * 0.3)).abs() < 1e-4, "{u}");
        // stuck wheel: integrator capped, output capped
        for _ in 0..1000 {
            w.step(800.0, 0.0, 0.01, &p);
        }
        assert!(w.i <= 0.25 + 1e-6);
        assert_eq!(w.step(0.0, 100.0, 0.01, &p), 0.0);
        assert_eq!(w.i, 0.0);
    }
}
