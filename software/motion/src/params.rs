//! Parameter store. Defaults = `Param::default_value()` (nominal robot.toml values from the
//! research notes / CAD). The device reads every tunable through here; nothing else holds a copy.
use g5_protocol::Param;

use crate::math::DEG;

/// One f32 per [`Param`] key.
#[derive(Clone, Debug)]
pub struct Params {
    v: [f32; Param::COUNT],
    changed: bool,
}

impl Default for Params {
    fn default() -> Self {
        Self::new()
    }
}

/// Why a SetParam was refused.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ParamError {
    NotFinite,
    OutOfRange,
}

impl Params {
    pub fn new() -> Self {
        let mut v = [0.0; Param::COUNT];
        for &p in Param::ALL {
            v[p.index()] = p.default_value();
        }
        Self { v, changed: false }
    }

    #[inline]
    pub fn get(&self, p: Param) -> f32 {
        self.v[p.index()]
    }

    /// Set a key. Refused (stored value unchanged) unless `Param::valid`: finite, in range, signs exactly +-1. Returns the stored value.
    pub fn set(&mut self, p: Param, value: f32) -> Result<f32, ParamError> {
        if !value.is_finite() {
            return Err(ParamError::NotFinite);
        }
        // the range table lives with the keys (g5_protocol::Param::valid); a refused value
        // leaves the stored one unchanged
        if !p.valid(value) {
            return Err(ParamError::OutOfRange);
        }
        self.v[p.index()] = value;
        self.changed = true;
        Ok(value)
    }

    /// Like [`Params::set`] but from the device itself (GyroCalibrate): keeps PARAMS_DEFAULT.
    pub fn set_internal(&mut self, p: Param, value: f32) -> Result<f32, ParamError> {
        let was = self.changed;
        let r = self.set(p, value);
        self.changed = was;
        r
    }

    /// True until the first successful [`Params::set`] (status bit PARAMS_DEFAULT).
    pub fn is_default(&self) -> bool {
        !self.changed
    }

    // ---- derived values (all conversions in one place) ----

    /// mm of wheel travel per encoder count, [left, right].
    pub fn mm_per_count(&self) -> [f32; 2] {
        let pi = core::f32::consts::PI;
        [
            pi * self.get(Param::DriveWheelDiameterLeftMm) / self.get(Param::DriveCountsPerRevLeft),
            pi * self.get(Param::DriveWheelDiameterRightMm)
                / self.get(Param::DriveCountsPerRevRight),
        ]
    }
    pub fn encoder_sign(&self) -> [f32; 2] {
        [
            self.get(Param::DriveEncoderSignLeft),
            self.get(Param::DriveEncoderSignRight),
        ]
    }
    pub fn motor_sign(&self) -> [f32; 2] {
        [
            self.get(Param::DriveMotorSignLeft),
            self.get(Param::DriveMotorSignRight),
        ]
    }
    pub fn trim(&self) -> [f32; 2] {
        [
            self.get(Param::DriveMotorTrimLeft),
            self.get(Param::DriveMotorTrimRight),
        ]
    }
    pub fn deadband(&self) -> [f32; 2] {
        [
            self.get(Param::DriveDeadbandLeft),
            self.get(Param::DriveDeadbandRight),
        ]
    }
    pub fn track_mm(&self) -> f32 {
        self.get(Param::DriveTrackWidthMm)
    }
    /// Degrees param in radians.
    pub fn rad(&self, p: Param) -> f32 {
        self.get(p) * DEG
    }
    /// Milliseconds param in seconds.
    pub fn secs(&self, p: Param) -> f32 {
        self.get(p) * 0.001
    }
    pub fn flag(&self, p: Param) -> bool {
        self.get(p) >= 0.5
    }

    /// ToF pose of sensor `i` (0 left, 1 front, 2 right): (x mm, y mm, yaw rad).
    pub fn tof_pose(&self, i: usize) -> (f32, f32, f32) {
        let [x, y, yaw] = match i {
            0 => [Param::TofLeftXMm, Param::TofLeftYMm, Param::TofLeftYawDeg],
            1 => [
                Param::TofFrontXMm,
                Param::TofFrontYMm,
                Param::TofFrontYawDeg,
            ],
            _ => [
                Param::TofRightXMm,
                Param::TofRightYMm,
                Param::TofRightYawDeg,
            ],
        };
        (self.get(x), self.get(y), self.rad(yaw))
    }

    /// Raw ToF reading -> corrected range along the beam: scale * raw + offset.
    pub fn tof_correct(&self, i: usize, raw_mm: u16) -> f32 {
        let (s, o) = match i {
            0 => (Param::TofLeftScale, Param::TofLeftOffsetMm),
            1 => (Param::TofFrontScale, Param::TofFrontOffsetMm),
            _ => (Param::TofRightScale, Param::TofRightOffsetMm),
        };
        self.get(s) * raw_mm as f32 + self.get(o)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn defaults_and_set() {
        let mut p = Params::new();
        assert!(p.is_default());
        assert_eq!(p.get(Param::DriveTrackWidthMm), 264.0);
        assert_eq!(p.get(Param::TofLeftYawDeg), 90.0);
        assert_eq!(p.get(Param::TofFrontYMm), 211.8);
        assert_eq!(
            p.set(Param::DriveMotorSignLeft, -3.0),
            Err(ParamError::OutOfRange)
        );
        assert_eq!(p.set(Param::DriveMotorSignLeft, -1.0), Ok(-1.0));
        assert_eq!(
            p.set(Param::DriveMotorSignLeft, 0.0),
            Err(ParamError::OutOfRange)
        );
        assert_eq!(
            p.set(Param::DriveTrackWidthMm, f32::NAN),
            Err(ParamError::NotFinite)
        );
        assert_eq!(
            p.set(Param::DriveTrackWidthMm, 5.0),
            Err(ParamError::OutOfRange)
        );
        assert_eq!(p.set(Param::DriveTrackWidthMm, 245.0), Ok(245.0));
        assert!(!p.is_default());
        let mpc = p.mm_per_count();
        assert!((mpc[0] - 0.39185).abs() < 1e-4, "{}", mpc[0]);
        assert_eq!(p.tof_correct(1, 100), 100.0);
        p.set(Param::TofFrontScale, 1.1).unwrap();
        p.set(Param::TofFrontOffsetMm, -4.0).unwrap();
        assert!((p.tof_correct(1, 100) - 106.0).abs() < 1e-4);
    }

    #[test]
    fn every_default_is_valid_and_refusal_keeps_value() {
        let mut p = Params::new();
        for &k in Param::ALL {
            assert!(k.valid(k.default_value()), "{} default refused", k.name());
            let before = p.get(k);
            assert_eq!(p.set(k, f32::NAN), Err(ParamError::NotFinite));
            assert_eq!(p.set(k, f32::INFINITY), Err(ParamError::NotFinite));
            assert_eq!(p.set(k, 1.0e9), Err(ParamError::OutOfRange), "{}", k.name());
            assert_eq!(p.get(k), before);
        }
    }
}
