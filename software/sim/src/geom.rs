//! 2D geometry: vectors, convex polygons, ray casts, overlap tests. f64, mm.

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct V2 {
    pub x: f64,
    pub y: f64,
}

pub const fn v2(x: f64, y: f64) -> V2 {
    V2 { x, y }
}

impl V2 {
    #[allow(clippy::should_implement_trait)]
    pub fn add(self, o: V2) -> V2 { v2(self.x + o.x, self.y + o.y) }
    #[allow(clippy::should_implement_trait)]
    pub fn sub(self, o: V2) -> V2 { v2(self.x - o.x, self.y - o.y) }
    pub fn scale(self, k: f64) -> V2 { v2(self.x * k, self.y * k) }
    pub fn dot(self, o: V2) -> f64 { self.x * o.x + self.y * o.y }
    pub fn cross(self, o: V2) -> f64 { self.x * o.y - self.y * o.x }
    pub fn len(self) -> f64 { self.dot(self).sqrt() }
    pub fn unit(self) -> V2 { let l = self.len(); if l > 0.0 { self.scale(1.0 / l) } else { self } }
    pub fn perp(self) -> V2 { v2(-self.y, self.x) }
    pub fn from_angle(a: f64) -> V2 { v2(a.cos(), a.sin()) }
}

/// Robot pose in the maze frame: position mm, heading rad CCW from +x.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Pose {
    pub x: f64,
    pub y: f64,
    pub th: f64,
}

impl Pose {
    /// Body point (bx right, by forward) -> maze frame.
    pub fn to_world(&self, b: V2) -> V2 {
        let (s, c) = self.th.sin_cos();
        // forward = (c, s), right = (s, -c)
        v2(self.x + b.x * s + b.y * c, self.y - b.x * c + b.y * s)
    }
    /// Body yaw (CCW+ from body +Y) -> maze angle.
    pub fn world_angle(&self, body_yaw: f64) -> f64 {
        self.th + body_yaw
    }
}

/// Convex polygon, counter-clockwise or clockwise (tests do not care).
#[derive(Clone, Debug)]
pub struct Poly {
    pub pts: Vec<V2>,
}

impl Poly {
    pub fn rect(min: V2, max: V2) -> Poly {
        Poly { pts: vec![min, v2(max.x, min.y), max, v2(min.x, max.y)] }
    }
    /// A wall from a to b thickened by t (and extended by t/2 at both ends).
    pub fn thick_segment(a: V2, b: V2, t: f64) -> Poly {
        let d = b.sub(a).unit();
        let n = d.perp().scale(t / 2.0);
        let a2 = a.sub(d.scale(t / 2.0));
        let b2 = b.add(d.scale(t / 2.0));
        Poly { pts: vec![a2.add(n), b2.add(n), b2.sub(n), a2.sub(n)] }
    }
    pub fn edges(&self) -> impl Iterator<Item = (V2, V2)> + '_ {
        let n = self.pts.len();
        (0..n).map(move |i| (self.pts[i], self.pts[(i + 1) % n]))
    }
    fn project(&self, axis: V2) -> (f64, f64) {
        let mut lo = f64::INFINITY;
        let mut hi = f64::NEG_INFINITY;
        for p in &self.pts {
            let d = p.dot(axis);
            lo = lo.min(d);
            hi = hi.max(d);
        }
        (lo, hi)
    }
    /// Separating-axis overlap test for two convex polygons.
    pub fn overlaps(&self, o: &Poly) -> bool {
        for poly in [self, o] {
            for (a, b) in poly.edges() {
                let axis = b.sub(a).perp();
                let (l1, h1) = self.project(axis);
                let (l2, h2) = o.project(axis);
                if h1 < l2 || h2 < l1 {
                    return false;
                }
            }
        }
        true
    }
    /// Convex polygon vs circle.
    pub fn overlaps_circle(&self, c: V2, r: f64) -> bool {
        if self.contains(c) {
            return true;
        }
        self.edges().any(|(a, b)| dist_point_seg(c, a, b) < r)
    }
    pub fn contains(&self, p: V2) -> bool {
        let mut sign = 0.0;
        for (a, b) in self.edges() {
            let c = b.sub(a).cross(p.sub(a));
            if c == 0.0 {
                continue;
            }
            if sign == 0.0 {
                sign = c.signum();
            } else if c.signum() != sign {
                return false;
            }
        }
        true
    }
}

pub fn dist_point_seg(p: V2, a: V2, b: V2) -> f64 {
    let ab = b.sub(a);
    let t = (p.sub(a).dot(ab) / ab.dot(ab)).clamp(0.0, 1.0);
    p.sub(a.add(ab.scale(t))).len()
}

/// Ray o + t*d (d unit) vs segment a-b: smallest t >= 0.
pub fn ray_seg(o: V2, d: V2, a: V2, b: V2) -> Option<f64> {
    let e = b.sub(a);
    let den = d.cross(e);
    if den.abs() < 1e-12 {
        return None;
    }
    let ao = a.sub(o);
    let t = ao.cross(e) / den;
    let u = ao.cross(d) / den;
    if t >= 0.0 && (0.0..=1.0).contains(&u) {
        Some(t)
    } else {
        None
    }
}

/// Ray vs circle: smallest t >= 0.
pub fn ray_circle(o: V2, d: V2, c: V2, r: f64) -> Option<f64> {
    let oc = o.sub(c);
    let b = oc.dot(d);
    let cc = oc.dot(oc) - r * r;
    let disc = b * b - cc;
    if disc < 0.0 {
        return None;
    }
    let s = disc.sqrt();
    let t1 = -b - s;
    let t2 = -b + s;
    if t1 >= 0.0 {
        Some(t1)
    } else if t2 >= 0.0 {
        Some(0.0)
    } else {
        None
    }
}

pub fn wrap_deg(mut a: f64) -> f64 {
    while a > 180.0 { a -= 360.0; }
    while a <= -180.0 { a += 360.0; }
    a
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn pose_to_world_forward_and_right() {
        let p = Pose { x: 0.0, y: 0.0, th: std::f64::consts::FRAC_PI_2 }; // facing north
        let f = p.to_world(v2(0.0, 100.0));
        assert!((f.x).abs() < 1e-9 && (f.y - 100.0).abs() < 1e-9);
        let r = p.to_world(v2(100.0, 0.0)); // right of north = east
        assert!((r.x - 100.0).abs() < 1e-9 && r.y.abs() < 1e-9);
    }
    #[test]
    fn ray_hits_segment_and_circle() {
        let t = ray_seg(v2(0.0, 0.0), v2(1.0, 0.0), v2(10.0, -5.0), v2(10.0, 5.0)).unwrap();
        assert!((t - 10.0).abs() < 1e-9);
        let t = ray_circle(v2(0.0, 0.0), v2(1.0, 0.0), v2(20.0, 0.0), 5.0).unwrap();
        assert!((t - 15.0).abs() < 1e-9);
    }
    #[test]
    fn sat_overlap() {
        let a = Poly::rect(v2(0.0, 0.0), v2(10.0, 10.0));
        let b = Poly::rect(v2(9.0, 9.0), v2(20.0, 20.0));
        let c = Poly::rect(v2(11.0, 0.0), v2(20.0, 10.0));
        assert!(a.overlaps(&b));
        assert!(!a.overlaps(&c));
        assert!(a.overlaps_circle(v2(12.0, 5.0), 2.5));
        assert!(!a.overlaps_circle(v2(13.0, 5.0), 2.5));
    }
}
