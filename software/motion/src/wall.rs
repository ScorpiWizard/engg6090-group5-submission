//! ToF filtering (median-3, jump gate, validity hysteresis, staleness), wall geometry with the
//! sensor poses from params, lateral error by mode, opening detection and the lookahead wall loop.
use g5_protocol::{Param, WallSide};

use crate::math::{atan2, clamp, cos, median3, sin};
use crate::params::Params;

/// One ToF channel's filter. Feed it the corrected range every tick (None = no reading).
#[derive(Clone, Debug, Default)]
pub struct TofFilter {
    buf: [f32; 3],
    n: u8,
    last: f32,
    hold: u8,
    good: u8,
    bad: u8,
    valid: bool,
    age_s: f32,
}

impl TofFilter {
    /// `fresh` = this is a new reading (not the last one repeated). A repeated reading only ages.
    pub fn update(&mut self, r: Option<f32>, fresh: bool, dt: f32, p: &Params) -> Option<f32> {
        if r.is_some() && !fresh {
            self.age_s += dt;
            return self.get(p);
        }
        let need = p.get(Param::WallValidN).max(1.0) as u8;
        let r = r.filter(|r| *r >= p.get(Param::WallMinMm) && *r <= p.get(Param::WallMaxMm));
        match r {
            None => {
                self.good = 0;
                self.bad = self.bad.saturating_add(1);
                self.age_s += dt;
                if self.bad >= need {
                    self.valid = false;
                    self.n = 0;
                }
            }
            Some(r) => {
                self.bad = 0;
                self.buf = [self.buf[1], self.buf[2], r];
                self.n = (self.n + 1).min(3);
                let m = match self.n {
                    1 => r,
                    2 => 0.5 * (self.buf[1] + self.buf[2]),
                    _ => median3(self.buf[0], self.buf[1], self.buf[2]),
                };
                let jump = (m - self.last).abs() > p.get(Param::WallJumpMm);
                if self.valid && jump && (self.hold as f32) < p.get(Param::WallJumpHold) {
                    self.hold = self.hold.saturating_add(1);
                    self.age_s += dt;
                } else {
                    self.last = m;
                    self.hold = 0;
                    self.age_s = 0.0;
                    self.good = self.good.saturating_add(1);
                    if self.good >= need {
                        self.valid = true;
                    }
                }
            }
        }
        self.get(p)
    }

    pub fn get(&self, p: &Params) -> Option<f32> {
        (self.valid && self.age_s < p.secs(Param::SafetySensorTimeoutMs)).then_some(self.last)
    }

    pub fn reset(&mut self) {
        *self = Self::default();
    }
}

/// Where sensor `i`'s beam hits, in the corridor frame (axle at origin, corridor axis +Y),
/// for heading error `psi` (rad, CCW+) and corrected range `r`. Returns (x, y) mm.
pub fn hit_point(p: &Params, i: usize, r: f32, psi: f32) -> (f32, f32) {
    let (sx, sy, yaw) = p.tof_pose(i);
    let (s, c) = (sin(psi), cos(psi));
    let px = sx * c - sy * s;
    let py = sx * s + sy * c;
    let a = yaw + psi;
    (px - r * sin(a), py + r * cos(a))
}

/// Perpendicular axle-to-wall distances from the side readings: (left, right).
pub fn side_walls(
    p: &Params,
    l: Option<f32>,
    r: Option<f32>,
    psi: f32,
) -> (Option<f32>, Option<f32>) {
    (
        l.map(|r| -hit_point(p, 0, r, psi).0),
        r.map(|r| hit_point(p, 2, r, psi).0),
    )
}

/// Axle-to-front-wall distance along the corridor axis.
pub fn front_wall(p: &Params, f: Option<f32>, psi: f32) -> Option<f32> {
    f.map(|r| hit_point(p, 1, r, psi).1)
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum WallMode {
    #[default]
    Hold,
    Left,
    Right,
    Centre,
}

/// Lateral error (mm, + = robot right of the target line) and the mode used.
/// `setpoint` = axle-to-wall distance on `side` (0 = corridor centre).
pub fn lateral_error(
    p: &Params,
    side: WallSide,
    setpoint: f32,
    xl: Option<f32>,
    xr: Option<f32>,
) -> (f32, WallMode) {
    let corr = p.get(Param::WallCorridorMm);
    let open = p.get(Param::WallOpenMm);
    let xl = xl.filter(|x| *x < open && *x > 0.0);
    let xr = xr.filter(|x| *x < open && *x > 0.0);
    let half = 0.5 * corr;
    // target distance to the left wall and to the right wall
    let (tl, tr) = match side {
        WallSide::Left if setpoint > 0.0 => (setpoint, corr - setpoint),
        WallSide::Right if setpoint > 0.0 => (corr - setpoint, setpoint),
        _ => (half, half),
    };
    let left = xl.map(|x| (x - tl, WallMode::Left));
    let right = xr.map(|x| (tr - x, WallMode::Right));
    match side {
        WallSide::Left => left.or(right).unwrap_or((0.0, WallMode::Hold)),
        WallSide::Right => right.or(left).unwrap_or((0.0, WallMode::Hold)),
        WallSide::Both | WallSide::Auto => match (xl, xr) {
            (Some(l), Some(r)) if ((l + r) - corr).abs() < p.get(Param::WallSumTolMm) => {
                (0.5 * (l - r), WallMode::Centre)
            }
            (Some(l), Some(r)) => {
                // Sum test failed: one side is a gap or a bad reading. Trust the one nearer half width.
                if (l - half).abs() <= (r - half).abs() {
                    (l - half, WallMode::Left)
                } else {
                    (half - r, WallMode::Right)
                }
            }
            _ => left.or(right).unwrap_or((0.0, WallMode::Hold)),
        },
    }
}

/// Lookahead wall loop: lateral error -> heading offset (rad) added to the leg axis.
#[derive(Clone, Debug, Default)]
pub struct WallLoop {
    mode: WallMode,
    e_f: f32,
    blend: f32,
    integ: f32,
    pub last_e: f32,
}

impl WallLoop {
    pub fn reset(&mut self) {
        *self = Self::default();
    }

    pub fn mode(&self) -> WallMode {
        self.mode
    }

    pub fn step(&mut self, e: f32, mode: WallMode, dt: f32, p: &Params) -> f32 {
        if mode != self.mode {
            self.mode = mode;
            self.blend = 0.0;
            self.integ = 0.0;
        }
        let blend_s = p.secs(Param::WallBlendMs);
        self.blend = if blend_s > 0.0 {
            (self.blend + dt / blend_s).min(1.0)
        } else {
            1.0
        };
        let e = if mode == WallMode::Hold {
            0.0
        } else {
            e * self.blend
        };
        self.e_f += p.get(Param::WallEFilter) * (e - self.e_f);
        self.last_e = self.e_f;
        let max = p.rad(Param::WallMaxAngleDeg);
        let ki = p.get(Param::WallKi);
        if ki > 0.0 && mode != WallMode::Hold {
            let lim = 5.0 * crate::math::DEG;
            self.integ = clamp(self.integ + ki * self.e_f * dt, -lim, lim);
        }
        clamp(
            atan2(self.e_f, p.get(Param::WallLookaheadMm)) + self.integ,
            -max,
            max,
        )
    }
}

/// Side-opening detector with hysteresis: `open` after valid_n samples with the side wall
/// beyond `min_mm` (or no target), armed only after the wall was seen.
#[derive(Clone, Debug, Default)]
pub struct OpenDetect {
    seen: bool,
    cnt: u8,
}

impl OpenDetect {
    pub fn update(&mut self, x: Option<f32>, min_mm: f32, p: &Params) -> bool {
        let need = p.get(Param::WallValidN).max(1.0) as u8;
        match x {
            Some(x) if x < min_mm => {
                self.seen = true;
                self.cnt = 0;
                false
            }
            _ => {
                if self.seen {
                    self.cnt = self.cnt.saturating_add(1);
                }
                self.cnt >= need
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::math::DEG;

    #[test]
    fn geometry_matches_control_note() {
        let p = Params::new();
        for psi_deg in [-10.0f32, 0.0, 7.0] {
            let psi = psi_deg * DEG;
            let (xl, xr) = side_walls(&p, Some(150.0), Some(120.0), psi);
            let el = (150.0 + 100.0) * cos(psi) + 60.0 * sin(psi);
            let er = (120.0 + 100.0) * cos(psi) - 60.0 * sin(psi);
            assert!((xl.unwrap() - el).abs() < 1e-3);
            assert!((xr.unwrap() - er).abs() < 1e-3);
        }
        let f = front_wall(&p, Some(38.2), 0.0).unwrap();
        assert!((f - 250.0).abs() < 1e-3);
    }

    #[test]
    fn modes() {
        let p = Params::new();
        // robot 20 mm right of centre: left 270, right 230
        let (e, m) = lateral_error(&p, WallSide::Auto, 0.0, Some(270.0), Some(230.0));
        assert_eq!(m, WallMode::Centre);
        assert!((e - 20.0).abs() < 1e-4);
        let (e, m) = lateral_error(&p, WallSide::Auto, 0.0, None, Some(230.0));
        assert_eq!(m, WallMode::Right);
        assert!((e - 20.0).abs() < 1e-4);
        let (e, m) = lateral_error(&p, WallSide::Left, 200.0, Some(220.0), None);
        assert_eq!(m, WallMode::Left);
        assert!((e - 20.0).abs() < 1e-4);
        let (_, m) = lateral_error(&p, WallSide::Auto, 0.0, Some(900.0), None);
        assert_eq!(m, WallMode::Hold);
        // sum test fails (right is a gap at 400): trust left
        let (_, m) = lateral_error(&p, WallSide::Both, 0.0, Some(245.0), Some(340.0));
        assert_eq!(m, WallMode::Left);
    }

    #[test]
    fn filter_median_jump_hysteresis() {
        let p = Params::new();
        let mut f = TofFilter::default();
        assert_eq!(f.update(Some(150.0), true, 0.01, &p), None);
        assert_eq!(f.update(Some(150.0), true, 0.01, &p), None);
        assert_eq!(f.update(Some(150.0), true, 0.01, &p), Some(150.0));
        // single spike is removed by the median
        assert_eq!(f.update(Some(900.0), true, 0.01, &p), Some(150.0));
        assert_eq!(f.update(Some(151.0), true, 0.01, &p), Some(151.0));
        // real step: held 2 samples, then accepted
        f.update(Some(400.0), true, 0.01, &p);
        f.update(Some(400.0), true, 0.01, &p);
        f.update(Some(400.0), true, 0.01, &p);
        assert_eq!(f.update(Some(400.0), true, 0.01, &p), Some(400.0));
        // dropouts: valid for 2 misses, invalid after 3
        f.update(None, true, 0.01, &p);
        assert!(f.update(None, true, 0.01, &p).is_some());
        assert_eq!(f.update(None, true, 0.01, &p), None);
        // stale
        let mut g = TofFilter::default();
        for _ in 0..3 {
            g.update(Some(100.0), true, 0.01, &p);
        }
        for _ in 0..20 {
            g.update(Some(100.0 + 200.0), true, 0.01, &p); // jumps hold only 2
        }
        assert_eq!(g.get(&p), Some(300.0));
    }

    #[test]
    fn repeated_readings_do_not_fill_the_median() {
        let p = Params::new();
        let mut f = TofFilter::default();
        for _ in 0..3 {
            f.update(Some(150.0), true, 0.01, &p);
        }
        // one fresh spike repeated for 3 ticks: still one sample in the median
        f.update(Some(900.0), true, 0.01, &p);
        for _ in 0..3 {
            assert_eq!(f.update(Some(900.0), false, 0.01, &p), Some(150.0));
        }
        // a reading that is never refreshed goes stale (age only grows)
        for _ in 0..20 {
            f.update(Some(150.0), false, 0.01, &p);
        }
        assert_eq!(f.get(&p), None);
    }

    #[test]
    fn opening() {
        let p = Params::new();
        let mut o = OpenDetect::default();
        assert!(!o.update(None, 350.0, &p)); // never saw the wall: not armed
        assert!(!o.update(Some(250.0), 350.0, &p));
        assert!(!o.update(Some(600.0), 350.0, &p));
        assert!(!o.update(None, 350.0, &p));
        assert!(o.update(None, 350.0, &p));
    }

    #[test]
    fn wall_loop_sign() {
        let p = Params::new();
        let mut w = WallLoop::default();
        let mut off = 0.0;
        for _ in 0..100 {
            off = w.step(20.0, WallMode::Centre, 0.01, &p);
        }
        // right of centre -> positive offset (turn left), about atan(20/300)
        assert!((off - atan2(20.0, 300.0)).abs() < 1e-3);
    }
}
