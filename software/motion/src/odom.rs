//! Wheel odometry: raw counts -> signed wheel travel (mm), filtered wheel speeds, encoder yaw.
use g5_protocol::Param;

use crate::params::Params;

#[derive(Clone, Debug, Default)]
pub struct Odom {
    last: Option<[i32; 2]>,
    /// Cumulative wheel travel since boot, mm, forward +.
    pub travel_mm: [f32; 2],
    /// Filtered wheel speeds, mm/s, forward +.
    pub speed_mm_s: [f32; 2],
    /// Travel in the last tick, mm.
    pub delta_mm: [f32; 2],
    /// Seconds since each wheel last moved one count.
    pub no_count_s: [f32; 2],
    /// Encoder-only yaw rate this tick, rad/s (CCW+).
    pub yaw_rate: f32,
}

impl Odom {
    /// Forget the last counts (after ResetEncoders): the next sample re-latches with zero travel.
    pub fn relatch(&mut self) {
        self.last = None;
    }

    pub fn update(&mut self, enc_raw: [i32; 2], dt: f32, p: &Params) {
        let sign = p.encoder_sign();
        let mpc = p.mm_per_count();
        let alpha = p.get(Param::SpeedFilterAlpha);
        let prev = self.last.unwrap_or(enc_raw);
        self.last = Some(enc_raw);
        for i in 0..2 {
            let dc = enc_raw[i].wrapping_sub(prev[i]);
            let d = dc as f32 * sign[i] * mpc[i];
            self.delta_mm[i] = d;
            self.travel_mm[i] += d;
            let v = d / dt;
            self.speed_mm_s[i] += alpha * (v - self.speed_mm_s[i]);
            if dc == 0 {
                self.no_count_s[i] += dt;
            } else {
                self.no_count_s[i] = 0.0;
            }
        }
        self.yaw_rate = (self.delta_mm[1] - self.delta_mm[0]) / p.track_mm() / dt;
    }

    /// Mean axle travel since boot, mm.
    pub fn axle_mm(&self) -> f32 {
        0.5 * (self.travel_mm[0] + self.travel_mm[1])
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn signs_scale_and_wrap() {
        let p = Params::new(); // right encoder sign -1
        let mut o = Odom::default();
        o.update([0, 0], 0.01, &p);
        o.update([560, -560], 0.01, &p);
        let circ = core::f32::consts::PI * 69.85;
        assert!((o.travel_mm[0] - circ).abs() < 0.01);
        assert!((o.travel_mm[1] - circ).abs() < 0.01);
        assert!(o.yaw_rate.abs() < 1e-3);
        // wrap-around of the raw counter
        let mut o = Odom::default();
        o.update([i32::MAX - 1, 0], 0.01, &p);
        o.update([i32::MIN + 1, 0], 0.01, &p);
        assert!((o.travel_mm[0] - 3.0 * circ / 560.0).abs() < 1e-3);
        o.relatch();
        o.update([0, 0], 0.01, &p);
        assert!((o.travel_mm[0] - 3.0 * circ / 560.0).abs() < 1e-3);
    }
}
