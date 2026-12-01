//! Heading: integrates the robot-frame yaw rate. Gyro when present (bias, scale and mount
//! projection from params), encoder yaw rate otherwise. Zero-velocity bias tracking while still,
//! and the GyroCalibrate averaging.
//!
//! Mount projection: only the sensor z rate reaches the device. For planar motion the robot yaw
//! rate is w = g_z_sensor / (cos(roll) * cos(pitch)); an upside-down board is roll = 180 (sign
//! flip). Mount yaw does not change the z rate.
use g5_protocol::Param;

use crate::math::{clamp, cos, DEG};
use crate::params::Params;

#[derive(Clone, Debug, Default)]
pub struct Heading {
    /// Integrated yaw since ZeroHeading, rad, CCW+.
    pub yaw: f32,
    /// Robot yaw rate this tick, rad/s.
    pub rate: f32,
    /// Gyro gave data within imu.timeout_ms.
    pub imu_ok: bool,
    /// Robot-frame gyro rate this tick (None = no gyro this tick), deg/s.
    pub gyro_robot_dps: Option<f32>,
    since_gyro_s: f32,
    seen_gyro: bool,
    /// Live bias estimate (deg/s, sensor frame); None = use the param.
    live_bias: Option<f32>,
    still_s: f32,
    /// Samples averaged in the current standstill (zero-velocity update).
    zn: u32,
    cal: Option<Cal>,
    /// Saturated gyro samples dropped so far (|raw| >= imu.gyro_sat_dps).
    pub sat_n: u32,
}

#[derive(Clone, Debug)]
struct Cal {
    left_s: f32,
    sum: f64,
    n: u32,
}

/// Outcome of a GyroCalibrate when it ends.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum CalResult {
    Bias(f32),
    Moved,
    NoGyro,
}

impl Heading {
    pub fn zero(&mut self) {
        self.yaw = 0.0;
    }

    /// Drop the live bias estimate (after SetParam imu.gyro_bias_dps).
    pub fn reset_bias(&mut self) {
        self.live_bias = None;
    }

    pub fn bias_dps(&self, p: &Params) -> f32 {
        self.live_bias.unwrap_or(p.get(Param::ImuGyroBiasDps))
    }

    /// Correct the bias by a robot-frame yaw-rate error (deg/s, + = the integrated rate was too
    /// high). Used by the wall trim.
    pub fn adjust_bias_robot(&mut self, robot_dps: f32, p: &Params) {
        let k = cos(p.rad(Param::ImuMountRollDeg)) * cos(p.rad(Param::ImuMountPitchDeg));
        let s = p.get(Param::ImuGyroScale);
        if self.imu_ok && s != 0.0 {
            let b = self.bias_dps(p) + robot_dps * k / s;
            self.live_bias = Some(clamp(b, -10.0, 10.0));
        }
    }

    pub fn start_calibration(&mut self, ms: u16) {
        self.cal = Some(Cal {
            left_s: ms.max(100) as f32 * 0.001,
            sum: 0.0,
            n: 0,
        });
    }

    pub fn calibrating(&self) -> bool {
        self.cal.is_some()
    }

    /// `still`: wheels not moving for a while and motors off (bias tracking). `moving`: a count
    /// or a duty this tick (aborts a calibration). Returns a calibration result when one ends.
    pub fn update(
        &mut self,
        gyro_z_dps: Option<f32>,
        enc_yaw_rate: f32,
        still: bool,
        moving: bool,
        dt: f32,
        p: &Params,
    ) -> Option<CalResult> {
        let k = cos(p.rad(Param::ImuMountRollDeg)) * cos(p.rad(Param::ImuMountPitchDeg));
        let raw = gyro_z_dps.filter(|g| g.is_finite() && k.abs() > 0.3);
        // a saturated sample (e.g. a wall impact) is dropped: encoder yaw rate for that tick
        let sat = raw.is_some_and(|g| g.abs() >= p.get(Param::ImuGyroSatDps));
        if sat {
            self.sat_n = self.sat_n.wrapping_add(1);
        }
        let g = raw.filter(|_| !sat);
        if raw.is_some() {
            self.since_gyro_s = 0.0;
            self.seen_gyro = true;
        } else {
            self.since_gyro_s += dt;
        }
        self.imu_ok = self.seen_gyro && self.since_gyro_s < p.secs(Param::ImuTimeoutMs);

        // Zero-velocity update of the bias.
        if still {
            self.still_s += dt;
        } else {
            self.still_s = 0.0;
        }
        let zupt_s = p.secs(Param::ImuZuptMs);
        let zupt = zupt_s > 0.0 && self.still_s >= zupt_s;
        if !zupt {
            self.zn = 0;
        }
        if let (true, Some(g)) = (zupt, g) {
            // Running mean of the still gyro with a prior worth 3 samples (so ~150 ms of
            // standstill removes most of a 1 dps error); the weight floor keeps it tracking drift.
            self.zn = (self.zn + 1).min(200);
            let b = self.bias_dps(p);
            self.live_bias = Some(b + (g - b) / (self.zn as f32 + 3.0));
        }

        self.gyro_robot_dps = g.map(|g| (g - self.bias_dps(p)) * p.get(Param::ImuGyroScale) / k);
        self.rate = match self.gyro_robot_dps {
            _ if zupt => 0.0,
            Some(w) => w * DEG,
            None if sat => enc_yaw_rate,
            // short gap: hold the last rate, at most imu.timeout_ms (20..200), then IMU lost
            None if self.imu_ok => self.rate,
            None => enc_yaw_rate,
        };
        self.yaw += self.rate * dt;

        // GyroCalibrate
        let mut done = None;
        if let Some(c) = self.cal.as_mut() {
            if moving {
                done = Some(CalResult::Moved);
            } else {
                if let Some(g) = g {
                    c.sum += g as f64;
                    c.n += 1;
                }
                c.left_s -= dt;
                if c.left_s <= 0.0 {
                    done = Some(if c.n < 10 {
                        CalResult::NoGyro
                    } else {
                        CalResult::Bias((c.sum / c.n as f64) as f32)
                    });
                }
            }
        }
        if done.is_some() {
            self.cal = None;
        }
        done
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn mount_projection_bias_scale() {
        let mut p = Params::new();
        p.set(Param::ImuGyroBiasDps, 0.5).unwrap();
        p.set(Param::ImuGyroScale, 1.02).unwrap();
        p.set(Param::ImuMountRollDeg, 180.0).unwrap(); // upside down
        let mut h = Heading::default();
        for _ in 0..100 {
            // robot turns +90 deg/s: an upside-down sensor reads -90/1.02 + bias
            h.update(Some(-90.0 / 1.02 + 0.5), 0.0, false, true, 0.01, &p);
        }
        assert!((h.yaw / DEG - 90.0).abs() < 0.2, "{}", h.yaw / DEG);
        assert!(h.imu_ok);
    }

    #[test]
    fn encoder_fallback_and_calibration() {
        let p = Params::new();
        let mut h = Heading::default();
        for _ in 0..100 {
            h.update(None, 1.0, false, true, 0.01, &p);
        }
        assert!(!h.imu_ok);
        assert!((h.yaw - 1.0).abs() < 1e-3);
        h.start_calibration(500);
        let mut r = None;
        for _ in 0..60 {
            if let Some(x) = h.update(Some(0.7), 0.0, true, false, 0.01, &p) {
                r = Some(x);
            }
        }
        match r {
            Some(CalResult::Bias(b)) => assert!((b - 0.7).abs() < 1e-4),
            other => panic!("{other:?}"),
        }
        h.start_calibration(500);
        assert_eq!(
            h.update(Some(0.7), 0.0, false, true, 0.01, &p),
            Some(CalResult::Moved)
        );
    }

    #[test]
    fn saturated_samples_dropped_and_gap_hold_bounded() {
        let p = Params::new();
        let mut h = Heading::default();
        for _ in 0..10 {
            h.update(Some(100.0), 0.0, false, true, 0.01, &p);
        }
        // a wall-impact spike at full scale: encoder rate (0) used, yaw not corrupted
        let y0 = h.yaw;
        for _ in 0..5 {
            h.update(Some(500.0), 0.0, false, true, 0.01, &p);
        }
        assert!((h.yaw - y0).abs() < 1e-6, "{}", (h.yaw - y0) / DEG);
        assert_eq!(h.sat_n, 5);
        assert!(h.imu_ok);
        // dropout: the last rate is held for at most imu.timeout_ms, then encoder yaw
        h.update(Some(100.0), 0.0, false, true, 0.01, &p);
        let y1 = h.yaw;
        for _ in 0..50 {
            h.update(None, 0.0, false, true, 0.01, &p);
        }
        assert!(!h.imu_ok);
        let held = (h.yaw - y1) / DEG;
        assert!(held > 5.0 && held < 11.0, "held {held} deg");
    }
}
