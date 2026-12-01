//! Top-down SVG / HTML plot of one run.
use crate::geom::{v2, Pose, V2};
use crate::runner::Report;
use crate::world::World;
use std::fmt::Write;

const K: f64 = 0.3; // px per mm
const PAD: f64 = 20.0;
const PALETTE: [&str; 6] = ["#2563eb", "#059669", "#d97706", "#7c3aed", "#0891b2", "#db2777"];

fn px(p: V2, h: f64) -> (f64, f64) { (PAD + p.x * K, PAD + h - p.y * K) }

pub fn svg(world: &World, rep: &Report) -> String {
    let arena = world.maze.file.meta.arena_mm;
    let (w, h) = (arena[0] * K, arena[1] * K);
    let mut s = String::new();
    let _ = write!(s, r#"<svg xmlns="http://www.w3.org/2000/svg" width="{:.0}" height="{:.0}" viewBox="0 0 {:.0} {:.0}" font-family="system-ui,sans-serif" font-size="10">"#, w + 2.0 * PAD, h + 2.0 * PAD, w + 2.0 * PAD, h + 2.0 * PAD);
    let _ = write!(s, r##"<rect x="0" y="0" width="100%" height="100%" fill="#fafaf9"/>"##);
    // start square
    let sq = &world.maze.file.start;
    let (x0, y0) = px(v2(sq.square_min[0], sq.square_max[1]), h);
    let _ = write!(s, r##"<rect x="{x0:.1}" y="{y0:.1}" width="{:.1}" height="{:.1}" fill="#fde68a" opacity="0.6"/>"##, (sq.square_max[0] - sq.square_min[0]) * K, (sq.square_max[1] - sq.square_min[1]) * K);
    // solids
    for so in &world.maze.solids {
        let pts: Vec<String> = so.poly.pts.iter().map(|p| { let (x, y) = px(*p, h); format!("{x:.1},{y:.1}") }).collect();
        let fill = if so.id == "lamp" { "#9ca3af" } else { "#44403c" };
        let _ = write!(s, r#"<polygon points="{}" fill="{fill}"><title>{}</title></polygon>"#, pts.join(" "), so.id);
    }
    // light
    let l = &world.maze.file.light;
    let (lx, ly) = px(v2(l.x, l.y), h);
    let _ = write!(s, r##"<circle cx="{lx:.1}" cy="{:.1}" r="5" fill="#dc2626"/><circle cx="{:.1}" cy="{:.1}" r="5" fill="#16a34a"/><text x="{:.1}" y="{:.1}">light</text>"##, ly + 6.0, lx + 12.0, ly + 6.0, lx + 20.0, ly + 9.0);
    // bottle
    let (bx, by) = px(world.maze.bottle_c(), h);
    let _ = write!(s, r##"<circle cx="{bx:.1}" cy="{by:.1}" r="{:.1}" fill="#38bdf8" stroke="#0369a1"/><text x="{:.1}" y="{:.1}">bottle</text>"##, world.maze.bottle_r() * K, bx + 12.0, by + 3.0);
    // footprint ghosts every 1.5 s
    let mut last = -10.0;
    for (i, p) in rep.traj.iter().enumerate() {
        if p[0] - last >= 1.5 || i + 1 == rep.traj.len() {
            last = p[0];
            let th = heading_at(rep, i);
            let pose = Pose { x: p[1], y: p[2], th };
            let f = world.footprint_world(&pose);
            let pts: Vec<String> = f.pts.iter().map(|q| { let (x, y) = px(*q, h); format!("{x:.1},{y:.1}") }).collect();
            let _ = write!(s, r##"<polygon points="{}" fill="none" stroke="#a8a29e" stroke-width="0.6" opacity="0.7"/>"##, pts.join(" "));
        }
    }
    // trajectory per step
    let mut seg: Vec<String> = Vec::new();
    let mut cur = -1.0;
    let flush = |s: &mut String, seg: &mut Vec<String>, step: f64| {
        if seg.len() > 1 {
            let c = PALETTE[(step as usize) % PALETTE.len()];
            let _ = write!(s, r#"<polyline points="{}" fill="none" stroke="{c}" stroke-width="2"/>"#, seg.join(" "));
        }
        seg.clear();
    };
    for p in &rep.traj {
        let (x, y) = px(v2(p[1], p[2]), h);
        if p[3] != cur {
            let keep = seg.last().cloned();
            flush(&mut s, &mut seg, cur);
            if let Some(k) = keep { seg.push(k); }
            cur = p[3];
        }
        seg.push(format!("{x:.1},{y:.1}"));
    }
    flush(&mut s, &mut seg, cur);
    // leg ends
    for lg in &rep.legs {
        let (x, y) = px(v2(lg.end[0], lg.end[1]), h);
        let col = if lg.result == "Done" { "#111827" } else { "#dc2626" };
        let _ = write!(s, r#"<circle cx="{x:.1}" cy="{y:.1}" r="2.5" fill="{col}"><title>{} {} {} mm {:.1} deg</title></circle>"#, lg.name, lg.result, lg.dist_mm, lg.yaw_deg);
        if !lg.name.contains(".turn") && !lg.name.starts_with("approach") {
            let _ = write!(s, r#"<text x="{:.1}" y="{:.1}" fill="{col}">{}</text>"#, x + 4.0, y - 4.0, lg.name);
        }
    }
    // touches
    for t in &rep.touches {
        let (x, y) = px(v2(t.x, t.y), h);
        let _ = write!(s, r##"<g stroke="#dc2626" stroke-width="2"><line x1="{:.1}" y1="{:.1}" x2="{:.1}" y2="{:.1}"/><line x1="{:.1}" y1="{:.1}" x2="{:.1}" y2="{:.1}"/></g><text x="{:.1}" y="{:.1}" fill="#dc2626">touch {} @{:.1}s</text>"##,
            x - 5.0, y - 5.0, x + 5.0, y + 5.0, x - 5.0, y + 5.0, x + 5.0, y - 5.0, x + 7.0, y + 12.0, t.what, t.t);
    }
    s.push_str("</svg>");
    s
}

fn heading_at(rep: &Report, i: usize) -> f64 { rep.traj[i][4] }

fn esc(s: &str) -> String { s.replace('&', "&amp;").replace('<', "&lt;").replace('>', "&gt;") }

pub fn html(world: &World, rep: &Report) -> String {
    let mut s = String::new();
    let o = &rep.outcome;
    let _ = write!(s, "<!doctype html><meta charset=utf-8><title>g5-sim seed {}</title><style>body{{font-family:system-ui,sans-serif;margin:16px;color:#1c1917}}table{{border-collapse:collapse;font-size:13px}}td,th{{border:1px solid #d6d3d1;padding:2px 6px;text-align:left}}.bad{{color:#dc2626;font-weight:600}}.row{{display:flex;gap:24px;align-items:flex-start;flex-wrap:wrap}}</style>", rep.seed);
    let _ = write!(s, "<h2>g5-sim run, seed {} ({} brain): {}</h2>", rep.seed, rep.brain, if o.success { "SUCCESS" } else { "<span class=bad>NOT CLEAN</span>" });
    let _ = write!(s, "<p>time {:.1} s (scored {:.1} s, red wait {:.1} s) | wall touches <b>{}</b> | bottle bumps {} | red light run {} | grabbed {} | back in start zone {} | score est {:.1} %</p>",
        rep.time_s, rep.scored_time_s, rep.red_wait_s, rep.wall_touches, rep.bottle_bumps, rep.red_light_run, o.grabbed, o.in_start_zone, rep.score_est);
    let _ = write!(s, "<div class=row><div>{}</div><div>", svg(world, rep));
    let _ = write!(s, "<table><tr><th>leg</th><th>result</th><th>dist mm</th><th>yaw deg</th><th>s</th><th>end x,y,th</th></tr>");
    for l in &rep.legs {
        let cls = if l.result == "Done" { "" } else { " class=bad" };
        let _ = write!(s, "<tr><td>{}</td><td{cls}>{}</td><td>{}</td><td>{:.1}</td><td>{:.1}</td><td>{:.0}, {:.0}, {:.1}</td></tr>", esc(&l.name), l.result, l.dist_mm, l.yaw_deg, l.ms as f64 / 1000.0, l.end[0], l.end[1], l.end[2]);
    }
    s.push_str("</table><h4>Events</h4><ul>");
    for e in &rep.events { let _ = write!(s, "<li>{:.1} s: {}</li>", e.t, esc(&e.what)); }
    s.push_str("</ul><h4>Perturbation</h4><ul>");
    for (k, v) in &rep.perturb { let _ = write!(s, "<li>{k} = {v:.3}</li>"); }
    s.push_str("</ul></div></div>");
    s
}


/// Top-down SVG of one maze over the nominal one (nominal wall faces dashed red): for the
/// hand-placed maze perturbation (g5-sim mazes).
pub fn maze_svg(nom: &crate::maze::Maze, m: &crate::maze::Maze, title: &str) -> String {
    let arena = m.file.meta.arena_mm;
    let (w, h) = (arena[0] * K, arena[1] * K);
    let mut s = String::new();
    let _ = write!(s, r#"<svg xmlns="http://www.w3.org/2000/svg" width="{:.0}" height="{:.0}" viewBox="0 0 {:.0} {:.0}" font-family="system-ui,sans-serif" font-size="11">"#, w + 2.0 * PAD, h + 2.0 * PAD + 14.0, w + 2.0 * PAD, h + 2.0 * PAD + 14.0);
    let _ = write!(s, r##"<rect x="0" y="0" width="100%" height="100%" fill="#fafaf9"/><text x="{PAD}" y="13">{title}</text><g transform="translate(0,14)">"##);
    let sq = &m.file.start;
    let (x0, y0) = px(v2(sq.square_min[0], sq.square_max[1]), h);
    let _ = write!(s, r##"<rect x="{x0:.1}" y="{y0:.1}" width="{:.1}" height="{:.1}" fill="#fde68a" opacity="0.6"/>"##, (sq.square_max[0] - sq.square_min[0]) * K, (sq.square_max[1] - sq.square_min[1]) * K);
    for so in &m.solids {
        let pts: Vec<String> = so.poly.pts.iter().map(|p| { let (x, y) = px(*p, h); format!("{x:.1},{y:.1}") }).collect();
        let fill = if so.id == "lamp" { "#9ca3af" } else { "#44403c" };
        let _ = write!(s, r##"<polygon points="{}" fill="{fill}" stroke="#fafaf9" stroke-width="0.6"><title>{}</title></polygon>"##, pts.join(" "), so.id);
    }
    for so in &nom.solids {
        let pts: Vec<String> = so.poly.pts.iter().map(|p| { let (x, y) = px(*p, h); format!("{x:.1},{y:.1}") }).collect();
        let _ = write!(s, r##"<polygon points="{}" fill="none" stroke="#dc2626" stroke-width="0.7" stroke-dasharray="3 2"/>"##, pts.join(" "));
    }
    let l = &m.file.light;
    let (lx, ly) = px(v2(l.x, l.y), h);
    let _ = write!(s, r##"<circle cx="{lx:.1}" cy="{:.1}" r="5" fill="#dc2626"/>"##, ly + 6.0);
    let (bx, by) = px(m.bottle_c(), h);
    let _ = write!(s, r##"<circle cx="{bx:.1}" cy="{by:.1}" r="{:.1}" fill="#38bdf8" stroke="#0369a1"/>"##, 52.5 * K);
    s.push_str("</g></svg>");
    s
}
