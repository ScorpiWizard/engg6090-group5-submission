//! ScanAim: sweep the front ToF across +-half width (both ways), find the closest object and
//! the centre of its run of readings, then aim there. Both sweep directions are averaged, so a
//! sensor or loop lag (reading taken slightly after the heading it is logged with) cancels.
use crate::math::DEG;

/// Readings kept per sweep (50 Hz ToF: 5 s of sweep).
pub const SCAN_N: usize = 256;

#[derive(Clone, Debug)]
pub struct Scan {
    /// 0 = turning to the start edge, 1 = sweep to +hw, 2 = sweep to -hw, 3 = aiming,
    /// 4 = coasting out after the aim stop (then done, or back to 3 for a nudge).
    pub stage: u8,
    /// Heading the scan is centred on (rad).
    pub yaw0: f32,
    /// Half width (rad), sweep rate (rad/s), max range (mm), band (mm).
    pub hw: f32,
    pub rate: f32,
    pub max_r: f32,
    pub band: f32,
    n: usize,
    /// Heading of each reading, centi-degrees from yaw0.
    yaw: [i16; SCAN_N],
    /// Reading (corrected, along the beam), mm.
    r: [u16; SCAN_N],
    /// Centre of the closest object per sweep, rad from yaw0.
    pub centre: [Option<f32>; 2],
    /// Closest reading over both sweeps, mm.
    pub min_r: Option<f32>,
    /// Direction of the aim turn (+1 / -1), set when it starts.
    pub aim_dir: f32,
    /// Times sweep i was extended past its edge because the closest run touched it.
    pub ext: [u8; 2],
    /// Sweep i's run touched an edge of the sweep (its centre is biased).
    pub clipped: [bool; 2],
    /// Aim turns redone because the coast after the stop missed the target.
    pub nudges: u8,
    /// Width check: largest object radius (mm), ToF field of view (rad), sensor ahead of the
    /// axle (mm). 0 / 0 / 0 = no check.
    pub obj_r: f32,
    pub fov: f32,
    pub sensor_y: f32,
    /// A sweep's closest run was too wide for an object (a wall): not used for the aim.
    pub wide: bool,
}

/// Extra sweep when the closest run touches the sweep's end edge ...
pub const EXTEND_RAD: f32 = 6.0 * DEG;
/// ... at most this many times per sweep.
pub const EXTEND_MAX: u8 = 2;
/// Readings outside the band that may sit inside the closest run (noise).
const RUN_GAP: usize = 2;

impl Scan {
    pub fn new(yaw0: f32, hw: f32, rate: f32, max_r: f32, band: f32) -> Self {
        Self {
            stage: 0,
            yaw0,
            hw,
            rate,
            max_r,
            band,
            n: 0,
            yaw: [0; SCAN_N],
            r: [0; SCAN_N],
            centre: [None; 2],
            min_r: None,
            aim_dir: 1.0,
            ext: [0; 2],
            clipped: [false; 2],
            nudges: 0,
            obj_r: 0.0,
            fov: 0.0,
            sensor_y: 0.0,
            wide: false,
        }
    }

    /// Log one fresh front reading taken at heading `yaw` (rad).
    pub fn record(&mut self, yaw: f32, r: f32) {
        if self.n < SCAN_N {
            self.yaw[self.n] = ((yaw - self.yaw0) / DEG * 100.0) as i16;
            self.r[self.n] = r.max(0.0) as u16;
            self.n += 1;
        }
    }

    /// Reading j median-filtered over j-2..=j+2 (ToF noise is a few mm; one low outlier
    /// must not become "the closest" and one high one must not split the run).
    fn smooth(&self, j: usize) -> u16 {
        let lo = j.saturating_sub(2);
        let hi = (j + 3).min(self.n);
        let mut w = [0u16; 5];
        let k = hi - lo;
        w[..k].copy_from_slice(&self.r[lo..hi]);
        w[..k].sort_unstable();
        w[k / 2]
    }

    /// Closest (filtered) reading within max range in the current sweep and the run of
    /// readings within `band` of it, allowing gaps of up to RUN_GAP readings:
    /// (first index, last index, closest mm).
    fn run(&self) -> Option<(usize, usize, f32)> {
        let n = self.n;
        let k = (0..n).min_by_key(|&j| self.smooth(j))?;
        let m = self.smooth(k) as f32;
        if m > self.max_r {
            return None;
        }
        let inside = |j: usize| (self.smooth(j) as f32) <= m + self.band;
        let (mut lo, mut hi) = (k, k);
        let mut j = k;
        while j > 0 && lo - (j - 1) <= RUN_GAP + 1 {
            j -= 1;
            if inside(j) {
                lo = j;
            }
        }
        let mut j = k;
        while j + 1 < n && (j + 1) - hi <= RUN_GAP + 1 {
            j += 1;
            if inside(j) {
                hi = j;
            }
        }
        Some((lo, hi, m))
    }

    /// The closest run reaches the last reading of the current sweep: the object may extend
    /// past the sweep edge (a wide ToF cone sees the bottle up to half a cone off-axis).
    pub fn end_touched(&self) -> bool {
        self.run().is_some_and(|(_, hi, _)| hi + 1 == self.n)
    }

    /// End of sweep `i` (0 or 1): the centre of the closest run is the aim for this sweep.
    pub fn finish_sweep(&mut self, i: usize) {
        let run = self.run();
        let n = self.n;
        self.n = 0;
        let Some((lo, hi, m)) = run else {
            return;
        };
        let c = (self.yaw[lo] as f32 + self.yaw[hi] as f32) * 0.5 * 0.01 * DEG;
        self.min_r = Some(self.min_r.map_or(m, |x: f32| x.min(m)));
        let width = (self.yaw[hi] as f32 - self.yaw[lo] as f32).abs() * 0.01 * DEG;
        if self.obj_r > 0.0 && width > self.max_width(m) {
            self.wide = true;
            return;
        }
        self.centre[i] = Some(c);
        self.clipped[i] = lo == 0 || hi + 1 == n;
    }

    /// Widest run (rad) an object of radius obj_r can give when its closest reading is `m`:
    /// its angular size seen from the axle (2 asin(R / D)) + the ToF field of view + 4 deg.
    /// A flat wall's run is much wider (+-14 deg at 300 mm with a 15 mm band, plus the cone).
    pub fn max_width(&self, m: f32) -> f32 {
        let d = m + self.sensor_y + self.obj_r;
        let x = (self.obj_r / d.max(1.0)).min(1.0);
        2.0 * (x + x * x * x / 6.0) + self.fov + 4.0 * DEG
    }

    /// Aim (rad from yaw0): mean of the sweeps that found something, leaving out a sweep whose
    /// run was clipped at its start edge when the other one was not.
    pub fn aim(&self) -> Option<f32> {
        if self.wide {
            return None; // one sweep saw a run no bottle gives: a wall
        }
        let c = self.centre;
        let ok = |i: usize| c[i].is_some() && !self.clipped[i];
        match (ok(0), ok(1)) {
            (true, false) => return c[0],
            (false, true) => return c[1],
            _ => {}
        }
        match self.centre {
            [Some(a), Some(b)] => Some(0.5 * (a + b)),
            [Some(a), None] | [None, Some(a)] => Some(a),
            [None, None] => None,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn centre_of_the_closest_run() {
        let mut s = Scan::new(0.0, 12.0 * DEG, 20.0 * DEG, 800.0, 15.0);
        // wall at 900 (out of range), bottle 400..410 from +6 to +10 deg, edge readings 440
        for k in -120..=120 {
            let d = k as f32 * 0.1;
            let r = if (6.0..=10.0).contains(&d) {
                400.0 + (d - 8.0).abs() * 5.0
            } else if (5.0..=11.0).contains(&d) {
                440.0
            } else {
                900.0
            };
            s.record(d * DEG, r);
        }
        s.finish_sweep(0);
        let c = s.centre[0].unwrap() / DEG;
        assert!((c - 8.0).abs() < 0.15, "{c}");
        assert_eq!(s.min_r, Some(400.0));
        // nothing in range
        for k in -120..=120 {
            s.record(k as f32 * 0.1 * DEG, 900.0);
        }
        s.finish_sweep(1);
        assert_eq!(s.centre[1], None);
        assert!((s.aim().unwrap() / DEG - 8.0).abs() < 0.15);
    }
}
