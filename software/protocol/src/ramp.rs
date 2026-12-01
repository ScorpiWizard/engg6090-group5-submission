//! How the ESP32 moves the arm through an `ArmPose` (shared so the host can test it and model it).
//!
//! An `ArmPose { us, duration_ms }` is played as `steps = max(duration_ms / step_ms, 1)` writes, one
//! every `step_ms`; write `k` (1..=steps) sets each joint to [`at`]`(a, b, k, steps, profile)`.
//! Every joint follows the same fraction of its own move, so the pulse path is the same straight
//! line for both profiles (clearance checks along the ramp do not change); only the timing does.
//!
//! [`Profile::Smoothstep`] eases in and out: `f(s) = 3 s^2 - 2 s^3`, speed 0 at both ends and
//! [`SMOOTHSTEP_PEAK`] = 1.5 x the average speed at the middle. Host-side speed checks (armgeo.py,
//! the panel's armsim.js) compare `average * 1.5` with `max_deg_per_s`.

/// Ramp shape of an arm pose move.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Profile {
    /// Constant speed: `a + (b - a) * k / steps` (the firmware before 2026-11-26). Starts and stops abruptly.
    Linear,
    /// Ease in / ease out, `3 s^2 - 2 s^3`: same duration and endpoints, peak speed 1.5 x the average.
    Smoothstep,
}

/// Peak speed of [`Profile::Smoothstep`] over its average speed (`f'(1/2)` = 1.5).
pub const SMOOTHSTEP_PEAK: f32 = 1.5;

impl Profile {
    /// Peak speed over average speed for this profile.
    pub const fn peak_factor(self) -> f32 {
        match self {
            Profile::Linear => 1.0,
            Profile::Smoothstep => SMOOTHSTEP_PEAK,
        }
    }
}

/// Pulse at write `k` of `steps` on the way from `a` to `b` (`k` is clamped to 0..=steps;
/// `steps` 0 counts as 1). Exact at both ends (`k = 0` -> `a`, `k = steps` -> `b`), monotonic in `k`.
/// Integer only (no float on the ESP32 path).
pub fn at(a: i32, b: i32, k: i32, steps: i32, profile: Profile) -> i32 {
    let n = steps.max(1) as i64;
    let k = (k as i64).clamp(0, n);
    let d = (b - a) as i64;
    let v = match profile {
        Profile::Linear => d * k / n,
        // d * s^2 (3 - 2 s) with s = k / n: d * k^2 (3n - 2k) / n^3. The numerator grows with k up to
        // n^3 (2.8e14 at n = 65535), so d * num needs more than i64 for big moves: mul_div uses i128.
        Profile::Smoothstep => mul_div(d, k * k * (3 * n - 2 * k), n * n * n),
    };
    a + v as i32
}

/// `x * num / den` rounded toward zero, in i128 (software on Xtensa: a few ops per joint every 20 ms).
fn mul_div(x: i64, num: i64, den: i64) -> i64 {
    ((x as i128 * num as i128) / den as i128) as i64
}

#[cfg(test)]
mod tests {
    use super::*;

    const P: [Profile; 2] = [Profile::Linear, Profile::Smoothstep];

    #[test]
    fn endpoints_exact() {
        for p in P {
            for &(a, b) in &[(1500, 2100), (2100, 1500), (400, 2700), (2700, 400), (1800, 1800), (1500, 1501)] {
                for n in [1, 2, 3, 7, 70, 180, 3276, 65535] {
                    assert_eq!(at(a, b, 0, n, p), a, "{p:?} {a}->{b} n {n} start");
                    assert_eq!(at(a, b, n, n, p), b, "{p:?} {a}->{b} n {n} end");
                }
            }
        }
    }

    #[test]
    fn monotonic() {
        for p in P {
            for &(a, b) in &[(1500, 2100), (2100, 1500), (400, 2700), (2700, 400), (1500, 1503)] {
                for n in [1, 2, 5, 70, 180, 3276] {
                    let mut prev = a;
                    for k in 1..=n {
                        let v = at(a, b, k, n, p);
                        if b >= a {
                            assert!(v >= prev && v <= b, "{p:?} {a}->{b} n {n} k {k}: {v} after {prev}");
                        } else {
                            assert!(v <= prev && v >= b, "{p:?} {a}->{b} n {n} k {k}: {v} after {prev}");
                        }
                        prev = v;
                    }
                }
            }
        }
    }

    #[test]
    fn symmetric() {
        // Smoothstep is point-symmetric about the middle: (v(k) - a) + (v(n - k) - a) = b - a, to 1 us
        // (each side rounds toward zero once).
        for &(a, b) in &[(1500, 2100), (2100, 1500), (400, 2700), (1500, 1507)] {
            for n in [2, 7, 70, 125, 180] {
                for k in 0..=n {
                    let s = (at(a, b, k, n, Profile::Smoothstep) - a) + (at(a, b, n - k, n, Profile::Smoothstep) - a);
                    assert!((s - (b - a)).abs() <= 1, "{a}->{b} n {n} k {k}: {s}");
                }
                if n % 2 == 0 {
                    assert_eq!(at(a, b, n / 2, n, Profile::Smoothstep), a + (b - a) / 2, "{a}->{b} n {n} middle");
                }
            }
        }
    }

    #[test]
    fn eases_in_and_out_with_peak_1_5() {
        // 600 us over 100 writes: the first and last steps are tiny, the middle step ~1.5 x average (6 us).
        let (a, b, n) = (1500, 2100, 100);
        let step = |k| at(a, b, k, n, Profile::Smoothstep) - at(a, b, k - 1, n, Profile::Smoothstep);
        assert!(step(1) <= 1 && step(n) <= 1, "ends {} {}", step(1), step(n));
        let peak = (1..=n).map(step).max().unwrap();
        let avg = (b - a) as f32 / n as f32;
        assert!((peak as f32 - SMOOTHSTEP_PEAK * avg).abs() <= 1.0, "peak {peak} vs {}", SMOOTHSTEP_PEAK * avg);
        // linear: every step the same (to 1 us)
        let lin = |k| at(a, b, k, n, Profile::Linear) - at(a, b, k - 1, n, Profile::Linear);
        assert!((1..=n).all(|k| lin(k) == 6));
        assert_eq!(Profile::Linear.peak_factor(), 1.0);
        assert_eq!(Profile::Smoothstep.peak_factor(), 1.5);
    }

    #[test]
    fn duration_unchanged() {
        // Same number of writes for both profiles (the step count comes from the duration only), and
        // both reach the target on the last write, not before it.
        let (a, b, n) = (1500, 2100, 90);
        for p in P {
            assert_ne!(at(a, b, n - 1, n, p), b, "{p:?} arrives early");
            assert_eq!(at(a, b, n, n, p), b);
        }
    }

    #[test]
    fn out_of_range_k_clamps_and_matches_old_linear() {
        assert_eq!(at(1500, 2100, -3, 10, Profile::Smoothstep), 1500);
        assert_eq!(at(1500, 2100, 99, 10, Profile::Smoothstep), 2100);
        assert_eq!(at(1500, 2100, 1, 0, Profile::Smoothstep), 2100);
        // the old firmware formula, a + (b - a) * k / steps
        for k in 0..=37 {
            assert_eq!(at(2700, 400, k, 37, Profile::Linear), 2700 + (400 - 2700) * k / 37);
        }
    }
}
