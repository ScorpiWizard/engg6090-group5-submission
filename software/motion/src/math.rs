//! Small f32 helpers (libm based, no_std).

pub const DEG: f32 = core::f32::consts::PI / 180.0;

#[inline]
pub fn sqrt(x: f32) -> f32 {
    libm::sqrtf(x)
}
#[inline]
pub fn sin(x: f32) -> f32 {
    libm::sinf(x)
}
#[inline]
pub fn cos(x: f32) -> f32 {
    libm::cosf(x)
}
#[inline]
pub fn atan2(y: f32, x: f32) -> f32 {
    libm::atan2f(y, x)
}
#[inline]
pub fn round(x: f32) -> f32 {
    libm::roundf(x)
}

/// Clamp that tolerates lo > hi (returns lo). NaN gives 0 when 0 is in range, else lo
/// (so a NaN duty never becomes full reverse).
#[inline]
pub fn clamp(x: f32, lo: f32, hi: f32) -> f32 {
    if x.is_nan() {
        return if lo <= 0.0 && hi >= 0.0 { 0.0 } else { lo };
    }
    if x < lo {
        lo
    } else if x > hi {
        hi
    } else {
        x
    }
}

/// Move `cur` toward `target` by at most `step` (step >= 0).
#[inline]
pub fn slew(cur: f32, target: f32, step: f32) -> f32 {
    let d = target - cur;
    if d > step {
        cur + step
    } else if d < -step {
        cur - step
    } else {
        target
    }
}

/// Like [`slew`] with separate up (away from 0) and down (toward 0) steps for a speed.
#[inline]
pub fn ramp(cur: f32, target: f32, up: f32, down: f32) -> f32 {
    let away = (target.abs() > cur.abs()) && (target * cur >= 0.0);
    slew(cur, target, if away { up } else { down })
}

/// Wrap an angle to (-pi, pi].
#[inline]
pub fn wrap_pi(a: f32) -> f32 {
    let two_pi = 2.0 * core::f32::consts::PI;
    let mut x = a - two_pi * round(a / two_pi);
    if x <= -core::f32::consts::PI {
        x += two_pi;
    }
    x
}

/// Median of three.
#[inline]
pub fn median3(a: f32, b: f32, c: f32) -> f32 {
    if (a <= b) == (b <= c) {
        b
    } else if (b <= a) == (a <= c) {
        a
    } else {
        c
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn helpers() {
        assert_eq!(median3(1.0, 5.0, 3.0), 3.0);
        assert_eq!(median3(5.0, 1.0, 3.0), 3.0);
        assert_eq!(median3(3.0, 3.0, 9.0), 3.0);
        assert_eq!(slew(0.0, 10.0, 2.0), 2.0);
        assert_eq!(slew(0.0, -10.0, 2.0), -2.0);
        assert_eq!(ramp(5.0, 0.0, 1.0, 3.0), 2.0);
        assert_eq!(ramp(5.0, 9.0, 1.0, 3.0), 6.0);
        assert!((wrap_pi(3.5 * core::f32::consts::PI) + 0.5 * core::f32::consts::PI).abs() < 1e-5);
        assert_eq!(clamp(f32::NAN, -1.0, 1.0), 0.0);
        assert_eq!(clamp(f32::NAN, 2.0, 3.0), 2.0);
    }
}
