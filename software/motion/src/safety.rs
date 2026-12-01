//! Safety helpers: front stop profile cap, too-close checks, stall detection.
use g5_protocol::Param;

use crate::math::sqrt;
use crate::params::Params;

/// Speed cap (mm/s) to stop `rem` mm ahead with the decel limit, allowing for latency.
pub fn stop_cap(rem: f32, v_now: f32, p: &Params) -> f32 {
    let a = p.get(Param::LimitsDecelMmS2);
    let lat = p.secs(Param::SafetyLatencyMs);
    sqrt(2.0 * a * (rem - v_now.abs() * lat).max(0.0))
}

/// Front ToF (filtered, corrected, along the beam) is inside the hard emergency distance.
pub fn front_emergency(front: Option<f32>, p: &Params) -> bool {
    front_emergency_at(front, p.get(Param::SafetyFrontStopMm))
}

/// Same with an explicit threshold (StopCond::Object legs use safety.object_stop_mm).
pub fn front_emergency_at(front: Option<f32>, lim: f32) -> bool {
    matches!(front, Some(f) if f < lim)
}

/// Side ToF inside safety.side_stop_mm, whatever safety.too_close_enable says.
pub fn side_too_close_always(left: Option<f32>, right: Option<f32>, p: &Params) -> bool {
    let lim = p.get(Param::SafetySideStopMm);
    matches!(left, Some(x) if x < lim) || matches!(right, Some(x) if x < lim)
}

/// Side ToF inside the too-close distance (only when the veto is enabled).
pub fn side_too_close(left: Option<f32>, right: Option<f32>, p: &Params) -> bool {
    if !p.flag(Param::SafetyTooCloseEnable) {
        return false;
    }
    let lim = p.get(Param::SafetySideStopMm);
    matches!(left, Some(x) if x < lim) || matches!(right, Some(x) if x < lim)
}

/// Forward speed cap from the front reading: a stop profile that ends at safety.front_stop_mm
/// (0 inside it). Always on, whatever safety.too_close_enable says (that flag only switches the
/// side veto and the front-lost clamp): turning it off must not remove the front braking.
/// None = no front reading. Callers skip it while tof.range_trusted = 0.
pub fn front_cap(front: Option<f32>, v_now: f32, p: &Params) -> Option<f32> {
    front_cap_at(front, v_now, p.get(Param::SafetyFrontStopMm), p)
}

/// [`front_cap`] with an explicit stop distance.
pub fn front_cap_at(front: Option<f32>, v_now: f32, lim: f32, p: &Params) -> Option<f32> {
    let f = front?;
    Some(stop_cap(f - lim, v_now, p))
}

/// A wheel is stalled when it is asked to move (|vref| > 20 mm/s) with |duty| above
/// safety.stall_duty but no counts came for safety.stall_ms. `no_count_s`: seconds without a
/// count while so driven (the device's stall timer).
pub fn stalled(duty: [f32; 2], vref: [f32; 2], no_count_s: [f32; 2], p: &Params) -> bool {
    let d = p.get(Param::SafetyStallDuty);
    let t = p.secs(Param::SafetyStallMs);
    (0..2).any(|i| vref[i].abs() > 20.0 && duty[i].abs() > d && no_count_s[i] > t)
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn caps() {
        let mut p = Params::new();
        assert!(front_emergency(Some(20.0), &p));
        assert!(!front_emergency(Some(30.0), &p));
        assert!(front_cap(Some(25.0), 0.0, &p).unwrap() < 1e-3);
        assert!(front_cap(Some(525.0), 0.0, &p).unwrap() > 700.0);
        assert!(side_too_close(Some(20.0), None, &p));
        p.set(Param::SafetyTooCloseEnable, 0.0).unwrap();
        assert!(!side_too_close(Some(20.0), None, &p));
        // veto off: the front braking profile stays
        assert!(front_cap(Some(30.0), 0.0, &p).unwrap() < 100.0);
        assert!(front_cap(Some(525.0), 0.0, &p).unwrap() > 700.0);
        assert_eq!(front_cap(Some(20.0), 0.0, &p), Some(0.0));
        assert!(stalled([0.6, 0.0], [100.0, 0.0], [0.7, 0.0], &p));
        assert!(!stalled([0.6, 0.0], [100.0, 0.0], [0.1, 0.0], &p));
        assert!(!stalled([0.6, 0.0], [0.0, 0.0], [0.7, 0.0], &p));
    }
}
