//! Monte Carlo perturbations (sim/perturb.toml): uniform ranges applied to the true robot.
use crate::world::Truth;
use rand::rngs::SmallRng;
use rand::{Rng, SeedableRng};
use serde::Deserialize;
use std::collections::BTreeMap;

/// Each field is [lo, hi], drawn uniformly per run. Relative fields multiply the nominal value by (1 + x).
#[derive(Deserialize, Debug, Clone, Default)]
#[serde(default)]
pub struct Ranges {
    pub wheel_d_rel: Option<[f64; 2]>,
    pub track_rel: Option<[f64; 2]>,
    pub tof_offset_mm: Option<[f64; 2]>,
    pub tof_yaw_deg: Option<[f64; 2]>,
    pub tof_pos_mm: Option<[f64; 2]>,
    pub imu_mount_yaw_deg: Option<[f64; 2]>,
    pub imu_tilt_deg: Option<[f64; 2]>,
    pub cam_yaw_err_deg: Option<[f64; 2]>,
    pub gyro_bias_dps: Option<[f64; 2]>,
    pub gyro_scale_rel: Option<[f64; 2]>,
    pub light_red_s: Option<[f64; 2]>,
    pub kv_rel: Option<[f64; 2]>,
    pub ks: Option<[f64; 2]>,
    pub slip_sigma: Option<[f64; 2]>,
    pub turn_scrub: Option<[f64; 2]>,
    pub start_xy_mm: Option<[f64; 2]>,
    pub start_heading_deg: Option<[f64; 2]>,
}

#[derive(Deserialize, Debug, Clone, Default)]
pub struct PerturbFile {
    #[serde(default)]
    pub ranges: Ranges,
    /// fixed overrides of Truth fields (e.g. tof_dropout = 0.05)
    #[serde(default)]
    pub truth: Option<toml::Value>,
    /// hand-placed maze geometry (off when absent: the old batch stays comparable)
    #[serde(default)]
    pub maze: Option<MazeRanges>,
}

pub fn load(path: &std::path::Path) -> Result<PerturbFile, String> {
    let s = std::fs::read_to_string(path).map_err(|e| format!("{}: {e}", path.display()))?;
    toml::from_str(&s).map_err(|e| format!("{}: {e}", path.display()))
}

/// Start pose offset drawn with the truth (dx, dy, dheading_deg).
pub type StartJitter = (f64, f64, f64);

pub fn draw(p: &PerturbFile, seed: u64) -> (Truth, StartJitter, BTreeMap<String, f64>) {
    let mut t = match &p.truth {
        Some(v) => v.clone().try_into::<Truth>().unwrap_or_default(),
        None => Truth::default(),
    };
    let mut rng = SmallRng::seed_from_u64(seed.wrapping_mul(0x2545_f491_4f6c_dd1d).wrapping_add(17));
    let mut log = BTreeMap::new();
    let mut u = |r: &Option<[f64; 2]>, name: &str, log: &mut BTreeMap<String, f64>| -> f64 {
        match r {
            Some([lo, hi]) => {
                let x = if hi > lo { rng.gen_range(*lo..*hi) } else { *lo };
                log.insert(name.to_string(), x);
                x
            }
            None => 0.0,
        }
    };
    let r = &p.ranges;
    for i in 0..2 {
        let x = u(&r.wheel_d_rel, &format!("wheel_d_rel_{}", ["l", "r"][i]), &mut log);
        t.wheel_d_mm[i] *= 1.0 + x;
        let x = u(&r.kv_rel, &format!("kv_rel_{}", ["l", "r"][i]), &mut log);
        t.kv[i] *= 1.0 + x;
        if r.ks.is_some() { t.ks[i] = u(&r.ks, &format!("ks_{}", ["l", "r"][i]), &mut log); }
    }
    t.track_mm *= 1.0 + u(&r.track_rel, "track_rel", &mut log);
    for (i, n) in ["left", "front", "right"].iter().enumerate() {
        t.tof_offset_mm[i] += u(&r.tof_offset_mm, &format!("tof_{n}_offset_mm"), &mut log);
        t.tof_yaw_deg[i] += u(&r.tof_yaw_deg, &format!("tof_{n}_yaw_deg"), &mut log);
        t.tof_x_mm[i] += u(&r.tof_pos_mm, &format!("tof_{n}_dx_mm"), &mut log);
        t.tof_y_mm[i] += u(&r.tof_pos_mm, &format!("tof_{n}_dy_mm"), &mut log);
    }
    t.imu_mount_yaw_deg += u(&r.imu_mount_yaw_deg, "imu_mount_yaw_deg", &mut log);
    t.imu_roll_deg += u(&r.imu_tilt_deg, "imu_roll_deg", &mut log);
    t.imu_pitch_deg += u(&r.imu_tilt_deg, "imu_pitch_deg", &mut log);
    t.cam_yaw_err_deg += u(&r.cam_yaw_err_deg, "cam_yaw_err_deg", &mut log);
    t.gyro_bias_dps += u(&r.gyro_bias_dps, "gyro_bias_dps", &mut log);
    t.gyro_scale *= 1.0 + u(&r.gyro_scale_rel, "gyro_scale_rel", &mut log);
    if r.light_red_s.is_some() { t.light_red_s = u(&r.light_red_s, "light_red_s", &mut log); }
    if r.slip_sigma.is_some() { t.slip_sigma = u(&r.slip_sigma, "slip_sigma", &mut log); }
    if r.turn_scrub.is_some() { t.turn_scrub = u(&r.turn_scrub, "turn_scrub", &mut log); }
    let dx = u(&r.start_xy_mm, "start_dx_mm", &mut log);
    let dy = u(&r.start_xy_mm, "start_dy_mm", &mut log);
    let dh = u(&r.start_heading_deg, "start_dheading_deg", &mut log);
    (t, (dx, dy, dh), log)
}


// ---------------------------------------------------------------------------------------------
// Maze geometry perturbation (sim/perturb-maze.toml, [maze]): a hand-placed styrofoam maze.

/// Ranges for one perturbed maze per run. Magnitudes are drawn uniformly in [lo, hi] with a random
/// sign. Defaults = the team's description (2026-11-26): walls not parallel, a few cm off, uneven joints.
#[derive(Deserialize, Debug, Clone)]
#[serde(default)]
pub struct MazeRanges {
    /// interior wall: |shift| normal to itself, mm
    pub shift_mm: [f64; 2],
    /// interior wall: |rotation| about a random point along it, deg
    pub rot_deg: [f64; 2],
    /// outer wall: |shift| (mm) and |lean| (deg), about a random point
    pub outer_shift_mm: [f64; 2],
    pub outer_rot_deg: [f64; 2],
    /// panel length (each wall is split into round(len / panel_mm) equal panels)
    pub panel_mm: f64,
    /// per panel: |normal offset| (mm) and |extra yaw| (deg) on top of the wall's own move
    pub panel_offset_mm: [f64; 2],
    pub panel_rot_deg: [f64; 2],
    /// clear gap at each panel joint along the wall, mm (0 = panels butt)
    pub joint_gap_mm: [f64; 2],
    /// free wall end (a gap, e.g. the end of x190) moved along the wall, mm (+ = longer)
    pub free_end_mm: [f64; 2],
    /// corridor clear width band for wall pairs whose nominal clear width lies inside it; a pair
    /// outside the band (e.g. the 582 mm end hallway) keeps [min(lo, nom - 50), max(hi, nom + 50)]
    pub corridor_mm: [f64; 2],
    /// pairs of parallel walls this far apart (nominal clear) are corridors and get checked
    pub corridor_pair_mm: [f64; 2],
    /// clear width at a free wall end (the gap the robot drives through)
    pub min_gap_mm: f64,
    /// bottle centre to the nearest wall, mm (stand radius ~52 + room for the arm)
    pub bottle_clear_mm: f64,
    /// robot footprint at the start pose to the nearest wall, mm
    pub start_clear_mm: f64,
    /// redraws until every check passes (deterministic: same seed, same maze)
    pub max_tries: u32,
}

impl Default for MazeRanges {
    fn default() -> Self {
        MazeRanges {
            shift_mm: [30.0, 50.0],
            rot_deg: [2.0, 5.0],
            outer_shift_mm: [0.0, 15.0],
            outer_rot_deg: [0.0, 1.0],
            panel_mm: 600.0,
            panel_offset_mm: [5.0, 15.0],
            panel_rot_deg: [0.0, 1.0],
            joint_gap_mm: [0.0, 5.0],
            free_end_mm: [-40.0, 40.0],
            corridor_mm: [450.0, 550.0],
            corridor_pair_mm: [300.0, 680.0],
            min_gap_mm: 400.0,
            bottle_clear_mm: 150.0,
            start_clear_mm: 30.0,
            max_tries: 5000,
        }
    }
}

/// File with only a [maze] section (--maze-perturb), or a full perturb file that has one.
#[derive(Deserialize, Debug, Clone, Default)]
pub struct MazeFileSection {
    pub maze: Option<MazeRanges>,
}

pub fn load_maze_ranges(path: &std::path::Path) -> Result<MazeRanges, String> {
    let s = std::fs::read_to_string(path).map_err(|e| format!("{}: {e}", path.display()))?;
    let f: MazeFileSection = toml::from_str(&s).map_err(|e| format!("{}: {e}", path.display()))?;
    f.maze.ok_or_else(|| format!("{}: no [maze] section", path.display()))
}

use crate::geom::{dist_point_seg, v2, Pose, Poly, V2};
use crate::maze::{Maze, Solid};

fn rot_about(p: V2, c: V2, th: f64) -> V2 {
    let (s, co) = th.sin_cos();
    let d = p.sub(c);
    c.add(v2(d.x * co - d.y * s, d.x * s + d.y * co))
}

/// Infinite-line intersection of p + t*d and q + u*e: t.
fn line_t(p: V2, d: V2, q: V2, e: V2) -> Option<f64> {
    let den = d.cross(e);
    if den.abs() < 1e-9 { return None; }
    Some(q.sub(p).cross(e) / den)
}

/// End attachments from the nominal maze: Some(j) = this end touches wall j (T-joint or corner).
fn attachments(walls: &[(V2, V2)], t: f64) -> Vec<[Option<usize>; 2]> {
    (0..walls.len())
        .map(|i| {
            let ends = [walls[i].0, walls[i].1];
            let mut r = [None, None];
            for (k, e) in ends.iter().enumerate() {
                let mut best = (f64::INFINITY, None);
                for (j, w) in walls.iter().enumerate() {
                    if j == i { continue; }
                    let d = dist_point_seg(*e, w.0, w.1);
                    if d <= t && d < best.0 { best = (d, Some(j)); }
                }
                r[k] = best.1;
            }
            r
        })
        .collect()
}

/// Draw one hand-placed maze from the nominal one. Deterministic in seed (own RNG stream: the
/// robot draws of the same seed do not change). Log: per-wall shift/rotation, min corridor and gap
/// widths, tries.
pub fn draw_maze(nom: &Maze, mr: &MazeRanges, seed: u64, foot: &[[f64; 2]]) -> Result<(Maze, BTreeMap<String, f64>), String> {
    let f = &nom.file;
    let t = f.meta.wall_thickness_mm;
    let walls: Vec<(V2, V2)> = f.wall.iter().map(|w| (v2(w.a[0], w.a[1]), v2(w.b[0], w.b[1]))).collect();
    let att = attachments(&walls, t);
    let n = walls.len();
    // nominal clearance of each end: free ends with a real gap (>= 300 mm) get free_end_mm
    let seg_d = |p: V2, skip: usize| walls.iter().enumerate().filter(|(j, _)| *j != skip).map(|(_, w)| dist_point_seg(p, w.0, w.1)).fold(f64::INFINITY, f64::min);
    let gap_end: Vec<[bool; 2]> = (0..n).map(|i| [att[i][0].is_none() && seg_d(walls[i].0, i) - t >= 300.0, att[i][1].is_none() && seg_d(walls[i].1, i) - t >= 300.0]).collect();
    // corridor pairs (nominal): parallel, overlapping, clear width in corridor_pair_mm
    let mut pairs = Vec::new();
    for i in 0..n {
        for j in i + 1..n {
            let (a, b) = walls[i];
            let (c, d) = walls[j];
            let u = b.sub(a).unit();
            if u.cross(d.sub(c).unit()).abs() > 0.05 { continue; }
            let len = b.sub(a).len();
            let (s0, s1) = { let x = c.sub(a).dot(u); let y = d.sub(a).dot(u); (x.min(y).max(0.0), x.max(y).min(len)) };
            // >= 40 mm overlap: also the short pinch between the block's south face and the SE pocket's
            // corner (block_south-pocket_north, 56 mm nominal), where in6 squeezes past the pocket
            if s1 - s0 < 40.0 { continue; }
            let clear = u.cross(c.sub(a)).abs() - t;
            if clear < mr.corridor_pair_mm[0] || clear > mr.corridor_pair_mm[1] { continue; }
            let band = if clear >= mr.corridor_mm[0] && clear <= mr.corridor_mm[1] { mr.corridor_mm } else { [mr.corridor_mm[0].min(clear - 50.0), mr.corridor_mm[1].max(clear + 50.0)] };
            // a short pinch only needs its minimum width (its far side is open)
            let band = if s1 - s0 < 200.0 { [band[0], f64::INFINITY] } else { band };
            pairs.push((i, j, s0, s1, band));
        }
    }
    let mut rng = SmallRng::seed_from_u64(seed.wrapping_mul(0x9e37_79b9_7f4a_7c15).wrapping_add(0x6d61_7a65));
    let mag = |r: [f64; 2], rng: &mut SmallRng| -> f64 {
        let m = if r[1] > r[0] { rng.gen_range(r[0]..r[1]) } else { r[0] };
        if rng.gen::<bool>() { m } else { -m }
    };
    let mut last_err = String::new();
    for tries in 1..=mr.max_tries.max(1) {
        let mut log = BTreeMap::new();
        // 1. rigid move per wall: rotate about a random point, then shift along the nominal normal
        let mut moved = Vec::with_capacity(n);
        let mut xf: Vec<(V2, f64, V2)> = Vec::with_capacity(n); // (pivot, rot, shift)
        for (i, (a, b)) in walls.iter().enumerate() {
            let outer = f.wall[i].id.starts_with("outer");
            let (sr, rr) = if outer { (mr.outer_shift_mm, mr.outer_rot_deg) } else { (mr.shift_mm, mr.rot_deg) };
            let s = mag(sr, &mut rng);
            let th = mag(rr, &mut rng).to_radians();
            let piv = a.add(b.sub(*a).scale(rng.gen_range(0.0..1.0)));
            let nrm = b.sub(*a).unit().perp();
            let sh = nrm.scale(s);
            moved.push((rot_about(*a, piv, th).add(sh), rot_about(*b, piv, th).add(sh)));
            xf.push((piv, th, sh));
            log.insert(format!("maze_{}_shift_mm", f.wall[i].id), s);
            log.insert(format!("maze_{}_rot_deg", f.wall[i].id), th.to_degrees());
        }
        // 2. ends: attached ends meet the moved wall they touch (+10 mm into it), gap ends move
        let mut ends = moved.clone();
        for i in 0..n {
            let (a, b) = moved[i];
            let u = b.sub(a).unit();
            for k in 0..2 {
                if let Some(j) = att[i][k] {
                    let (c, d) = moved[j];
                    if let Some(tt) = line_t(a, u, c, d.sub(c).unit()) {
                        let cur = if k == 0 { 0.0 } else { b.sub(a).len() };
                        if (tt - cur).abs() < 200.0 {
                            let p = a.add(u.scale(tt + if k == 0 { -10.0 } else { 10.0 }));
                            if k == 0 { ends[i].0 = p } else { ends[i].1 = p }
                        }
                    }
                } else if gap_end[i][k] {
                    let e = if mr.free_end_mm[1] > mr.free_end_mm[0] { rng.gen_range(mr.free_end_mm[0]..mr.free_end_mm[1]) } else { mr.free_end_mm[0] };
                    if k == 0 { ends[i].0 = a.sub(u.scale(e)) } else { ends[i].1 = b.add(u.scale(e)) }
                    log.insert(format!("maze_{}_end{}_mm", f.wall[i].id, k), e);
                }
            }
        }
        // 3. panels: equal lengths, own offset + yaw, joint gaps
        let mut solids = Vec::new();
        let mut panels: Vec<Vec<(V2, V2)>> = Vec::with_capacity(n);
        for i in 0..n {
            let (a, b) = ends[i];
            let len = b.sub(a).len();
            let u = b.sub(a).unit();
            let nrm = u.perp();
            let k = ((len / mr.panel_mm.max(1.0)).round() as usize).max(1);
            let pl = len / k as f64;
            let mut v = Vec::with_capacity(k);
            for p in 0..k {
                let off = mag(mr.panel_offset_mm, &mut rng);
                let yaw = mag(mr.panel_rot_deg, &mut rng).to_radians();
                // interior joint ends pull back by t/2 (thick_segment's end cap) + half the joint gap
                let g0 = if p == 0 { 0.0 } else { t / 2.0 + rng.gen_range(mr.joint_gap_mm[0]..=mr.joint_gap_mm[1]) / 2.0 };
                let g1 = if p == k - 1 { 0.0 } else { t / 2.0 + rng.gen_range(mr.joint_gap_mm[0]..=mr.joint_gap_mm[1]) / 2.0 };
                let p0 = a.add(u.scale(pl * p as f64 + g0)).add(nrm.scale(off));
                let p1 = a.add(u.scale(pl * (p + 1) as f64 - g1)).add(nrm.scale(off));
                let c = p0.add(p1).scale(0.5);
                let (p0, p1) = (rot_about(p0, c, yaw), rot_about(p1, c, yaw));
                v.push((p0, p1));
                solids.push(Solid { id: f.wall[i].id.clone(), poly: Poly::thick_segment(p0, p1, t) });
            }
            panels.push(v);
        }
        // 4. boxes (the lamp) move rigidly with the wall they hang on; the light with its box
        let mut file = f.clone();
        let mut light_moved = false;
        for bx in &f.boxes {
            let (mn, mx) = (v2(bx.min[0], bx.min[1]), v2(bx.max[0], bx.max[1]));
            let corners = [mn, v2(mx.x, mn.y), mx, v2(mn.x, mx.y)];
            let host = (0..n).map(|j| (corners.iter().map(|c| dist_point_seg(*c, walls[j].0, walls[j].1)).fold(f64::INFINITY, f64::min), j)).filter(|x| x.0 <= t + 5.0).min_by(|x, y| x.0.partial_cmp(&y.0).unwrap()).map(|x| x.1);
            let mv = |p: V2| match host { Some(j) => rot_about(p, xf[j].0, xf[j].1).add(xf[j].2), None => p };
            solids.push(Solid { id: bx.id.clone(), poly: Poly { pts: corners.iter().map(|c| mv(*c)).collect() } });
            let l = v2(f.light.x, f.light.y);
            if !light_moved && l.x >= mn.x - 1.0 && l.x <= mx.x + 1.0 && l.y >= mn.y - 1.0 && l.y <= mx.y + 1.0 {
                let lp = mv(l);
                file.light.x = lp.x;
                file.light.y = lp.y;
                if let Some(j) = host { file.light.facing_deg += xf[j].1.to_degrees(); }
                light_moved = true;
            }
        }
        for (i, w) in file.wall.iter_mut().enumerate() {
            w.a = [ends[i].0.x, ends[i].0.y];
            w.b = [ends[i].1.x, ends[i].1.y];
        }
        // 5. checks: corridors in band, gaps open, bottle + start clear
        let pd = |p: V2, j: usize| panels[j].iter().map(|s| dist_point_seg(p, s.0, s.1)).fold(f64::INFINITY, f64::min);
        let mut ok = true;
        let mut min_corr = f64::INFINITY;
        for &(i, j, s0, s1, band) in &pairs {
            let (a, b) = walls[i];
            let u = b.sub(a).unit();
            let mut lo = f64::INFINITY;
            let mut hi: f64 = 0.0;
            for q in 0..=12 {
                // the point of wall i's panels nearest the nominal sample
                let s = s0 + (s1 - s0) * (0.03 + 0.94 * q as f64 / 12.0);
                let nomp = a.add(u.scale(s));
                let p = panels[i].iter().map(|sg| { let ab = sg.1.sub(sg.0); let tt = (nomp.sub(sg.0).dot(ab) / ab.dot(ab)).clamp(0.0, 1.0); sg.0.add(ab.scale(tt)) }).min_by(|x, y| x.sub(nomp).len().partial_cmp(&y.sub(nomp).len()).unwrap()).unwrap();
                let w = pd(p, j) - t;
                lo = lo.min(w);
                hi = hi.max(w);
            }
            let key = format!("maze_corr_{}_{}_min_mm", f.wall[i].id, f.wall[j].id);
            log.insert(key, lo);
            log.insert(format!("maze_corr_{}_{}_max_mm", f.wall[i].id, f.wall[j].id), hi);
            min_corr = min_corr.min(lo);
            if lo < band[0] || hi > band[1] {
                ok = false;
                last_err = format!("corridor {}-{} {lo:.0}..{hi:.0} outside {band:?}", f.wall[i].id, f.wall[j].id);
            }
        }
        let mut min_gap = f64::INFINITY;
        for i in 0..n {
            for k in 0..2 {
                if !gap_end[i][k] { continue; }
                let e = if k == 0 { ends[i].0 } else { ends[i].1 };
                let g = solids.iter().filter(|s| s.id != f.wall[i].id).flat_map(|s| s.poly.edges().map(move |(a, b)| dist_point_seg(e, a, b)).collect::<Vec<_>>()).fold(f64::INFINITY, f64::min) - t / 2.0;
                log.insert(format!("maze_{}_gap{}_mm", f.wall[i].id, k), g);
                min_gap = min_gap.min(g);
                if g < mr.min_gap_mm {
                    ok = false;
                    last_err = format!("gap at {} end {k}: {g:.0} mm", f.wall[i].id);
                }
            }
        }
        let bc = nom.bottle_c();
        let bd = solids.iter().flat_map(|s| s.poly.edges().map(|(a, b)| dist_point_seg(bc, a, b)).collect::<Vec<_>>()).fold(f64::INFINITY, f64::min);
        if bd < mr.bottle_clear_mm {
            ok = false;
            last_err = format!("bottle {bd:.0} mm from a wall");
        }
        let st = &f.start;
        let pose = Pose { x: st.x, y: st.y, th: st.heading_deg.to_radians() };
        // footprint grown by start_clear_mm (scaled about the axle)
        let grow = |p: &[f64; 2]| { let v = v2(p[0], p[1]); let l = v.len().max(1.0); v.scale((l + mr.start_clear_mm) / l) };
        let fp = Poly { pts: foot.iter().map(|p| pose.to_world(grow(p))).collect() };
        if solids.iter().any(|s| fp.overlaps(&s.poly)) {
            ok = false;
            last_err = "start footprint touches a wall".into();
        }
        if ok {
            log.insert("maze_tries".into(), tries as f64);
            log.insert("maze_min_corridor_mm".into(), min_corr);
            log.insert("maze_min_gap_mm".into(), min_gap);
            return Ok((Maze::from_parts(file, solids), log));
        }
    }
    Err(format!("maze perturbation: no valid maze in {} tries (last: {last_err})", mr.max_tries))
}


#[cfg(test)]
mod maze_tests {
    use super::*;
    fn nom() -> Maze {
        Maze::load(&std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../config/maze.toml")).unwrap()
    }
    fn ranges() -> MazeRanges {
        load_maze_ranges(&std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("perturb-maze.toml")).unwrap()
    }
    fn key(m: &Maze) -> Vec<(String, Vec<(i64, i64)>)> {
        m.solids.iter().map(|s| (s.id.clone(), s.poly.pts.iter().map(|p| ((p.x * 1e6) as i64, (p.y * 1e6) as i64)).collect())).collect()
    }

    /// Same seed = same maze; another seed = another maze; the nominal maze is untouched.
    #[test]
    fn maze_perturbation_is_seeded() {
        let (n, mr, foot) = (nom(), ranges(), crate::world::Truth::default().footprint);
        let (a, _) = draw_maze(&n, &mr, 7, &foot).unwrap();
        let (b, _) = draw_maze(&n, &mr, 7, &foot).unwrap();
        let (c, _) = draw_maze(&n, &mr, 8, &foot).unwrap();
        assert_eq!(key(&a), key(&b));
        assert_ne!(key(&a), key(&c));
        assert_eq!(n.solids.len(), n.file.wall.len() + n.file.boxes.len());
        assert!(a.solids.len() > n.solids.len(), "walls split into panels");
    }

    /// 300 seeds: every maze is valid (corridors 450..550, gaps >= 400, start + bottle clear), every
    /// interior wall really moved by 30..50 mm and 2..5 deg, and the lamp + light moved with its wall.
    #[test]
    fn perturbed_mazes_stay_valid() {
        let (n, mr, foot) = (nom(), ranges(), crate::world::Truth::default().footprint);
        let mut tries = 0.0;
        for seed in 1..=300 {
            let (m, log) = draw_maze(&n, &mr, seed, &foot).unwrap_or_else(|e| panic!("seed {seed}: {e}"));
            tries += log["maze_tries"];
            assert!(log["maze_min_corridor_mm"] >= 450.0, "seed {seed} {}", log["maze_min_corridor_mm"]);
            assert!(log["maze_min_gap_mm"] >= 400.0, "seed {seed}");
            for w in n.file.wall.iter().filter(|w| !w.id.starts_with("outer")) {
                let s = log[&format!("maze_{}_shift_mm", w.id)].abs();
                let r = log[&format!("maze_{}_rot_deg", w.id)].abs();
                assert!((30.0..=50.0).contains(&s) && (2.0..=5.0).contains(&r), "seed {seed} {} {s} {r}", w.id);
            }
            let w = crate::world::World::new(m.clone(), crate::world::Truth::default(), seed);
            assert!(w.hit(&w.pose).is_none(), "seed {seed}: start pose blocked");
            let lamp = m.solids.iter().find(|s| s.id == "lamp").unwrap();
            let ly = lamp.poly.pts.iter().map(|p| p.y).fold(f64::INFINITY, f64::min);
            assert!((m.file.light.y - ly).abs() < 30.0, "seed {seed}: light {} off the lamp {ly}", m.file.light.y);
        }
        eprintln!("mean tries per valid maze: {:.1}", tries / 300.0);
    }
}
