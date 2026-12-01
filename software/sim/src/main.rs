//! g5-sim CLI. (design notes).
use g5_sim::{repo_root, run_once_with, Inputs};
use std::path::PathBuf;

const USAGE: &str = "g5-sim run   [--seed N] [--perturb FILE] [--red S] [--brain motion|fallback] [--out DIR]
g5-sim device --tcp 127.0.0.1:7878 [--seed N] [--perturb FILE] [--red S] [--vision-sock PATH]
g5-sim mazes [--maze-perturb sim/perturb-maze.toml] [--n 6] [--seed0 1] [--out sim/out/mazes]   (SVGs of hand-placed mazes)
g5-sim batch [--n 200] [--perturb sim/perturb.toml] [--threads 3] [--seed0 1] [--brain motion|fallback] [--out DIR]
common: [--gyro-cal-ms MS (GyroCalibrate before the run)] [--tof-film (keep robot.toml tof.range_trusted; default: sim sends 1)] [--seq g5run|sim (run logic: real g5-run crate, default; or the sim's own sequencer)] [--grab-axle-mm MM (override robot.toml bottle.grab_axle_mm)] [--maze config/maze.toml] [--route config/route.toml] [--robot config/robot.toml] [--maze-perturb sim/perturb-maze.toml (hand-placed maze per seed)]";

struct Args { v: Vec<String> }
impl Args {
    fn get(&self, k: &str) -> Option<String> {
        self.v.iter().position(|a| a == k).and_then(|i| self.v.get(i + 1).cloned())
    }
    fn num<T: std::str::FromStr>(&self, k: &str, d: T) -> T {
        self.get(k).and_then(|s| s.parse().ok()).unwrap_or(d)
    }
    fn path(&self, k: &str, d: &str) -> PathBuf {
        self.get(k).map(PathBuf::from).unwrap_or_else(|| repo_root().join(d))
    }
}

fn main() {
    let v: Vec<String> = std::env::args().skip(1).collect();
    let cmd = v.first().cloned().unwrap_or_default();
    let a = Args { v };
    let r = match cmd.as_str() {
        "run" => cmd_run(&a),
        "batch" => cmd_batch(&a),
        "device" => g5_sim::device::cmd_device(&a.v),
        "mazes" => cmd_mazes(&a),
        _ => { eprintln!("{USAGE}"); std::process::exit(2); }
    };
    if let Err(e) = r {
        eprintln!("g5-sim: {e}");
        std::process::exit(1);
    }
}

fn inputs(a: &Args) -> Result<Inputs, String> {
    let mut i = Inputs::load(&a.path("--maze", "config/maze.toml"), &a.path("--route", "config/route.toml"), &a.path("--robot", "config/robot.toml"))?;
    if let Some(s) = a.get("--seq") { i.seq = s; }
    i.gyro_cal_ms = a.get("--gyro-cal-ms").and_then(|s| s.parse().ok());
    i.tof_film = a.v.iter().any(|x| x == "--tof-film");
    if let Some(p) = a.get("--maze-perturb") { i.maze_perturb = Some(g5_sim::perturb::load_maze_ranges(&PathBuf::from(p))?); }
    Ok(i)
}

fn cmd_run(a: &Args) -> Result<(), String> {
    let inp = inputs(a)?;
    let seed: u64 = a.num("--seed", 1);
    let pf = match a.get("--perturb") { Some(p) => Some(g5_sim::perturb::load(&PathBuf::from(p))?), None => None };
    let red = a.get("--red").and_then(|s| s.parse().ok());
    let brain = a.get("--brain").unwrap_or_else(|| "motion".into());
    let out = a.path("--out", "sim/out");
    std::fs::create_dir_all(&out).map_err(|e| e.to_string())?;
    let grab = a.get("--grab-axle-mm").and_then(|s| s.parse().ok());
    let (rep, w) = run_once_with(&inp, pf.as_ref(), seed, &brain, red, grab)?;
    let base = out.join(format!("run-{seed}"));
    std::fs::write(base.with_extension("json"), serde_json::to_string_pretty(&rep).unwrap()).map_err(|e| e.to_string())?;
    std::fs::write(base.with_extension("svg"), g5_sim::report::svg(&w, &rep)).map_err(|e| e.to_string())?;
    std::fs::write(base.with_extension("html"), g5_sim::report::html(&w, &rep)).map_err(|e| e.to_string())?;
    let o = &rep.outcome;
    println!("seed {seed}: success={} finished={} grabbed={} deposited={} in_start={} touches={} bottle_bumps={} red_run={} red_wait={:.1}s time={:.1}s scored={:.1}s score~{:.1}% failures={:?}",
        o.success, o.finished, o.grabbed, o.deposited, o.in_start_zone, rep.wall_touches, rep.bottle_bumps, rep.red_light_run, rep.red_wait_s, rep.time_s, rep.scored_time_s, rep.score_est, rep.leg_failures);
    println!("plot: {}", base.with_extension("html").display());
    Ok(())
}

/// SVGs of perturbed mazes (no run): sim/out/mazes/maze-SEED.svg over the nominal walls.
fn cmd_mazes(a: &Args) -> Result<(), String> {
    let inp = inputs(a)?;
    let mr = inp.maze_perturb.clone().unwrap_or_default();
    let n: u64 = a.num("--n", 6);
    let seed0: u64 = a.num("--seed0", 1);
    let out = a.path("--out", "sim/out/mazes");
    std::fs::create_dir_all(&out).map_err(|e| e.to_string())?;
    let foot = g5_sim::world::Truth::default().footprint;
    for s in seed0..seed0 + n {
        let (m, log) = g5_sim::perturb::draw_maze(&inp.maze, &mr, s, &foot)?;
        let g = |k: &str| log.get(k).copied().unwrap_or(f64::NAN);
        let title = format!("seed {s}: x190 shift {:+.0} mm rot {:+.1} deg, min corridor {:.0} mm, min gap {:.0} mm, tries {}", g("maze_x190_shift_mm"), g("maze_x190_rot_deg"), g("maze_min_corridor_mm"), g("maze_min_gap_mm"), g("maze_tries"));
        std::fs::write(out.join(format!("maze-{s}.svg")), g5_sim::report::maze_svg(&inp.maze, &m, &title)).map_err(|e| e.to_string())?;
        println!("{title}");
    }
    println!("svg: {}", out.display());
    Ok(())
}

fn cmd_batch(a: &Args) -> Result<(), String> {
    let inp = std::sync::Arc::new(inputs(a)?);
    let n: u64 = a.num("--n", 200);
    let seed0: u64 = a.num("--seed0", 1);
    let threads: u64 = a.num("--threads", 3);
    let pf = std::sync::Arc::new(g5_sim::perturb::load(&a.path("--perturb", "sim/perturb.toml"))?);
    let brain = a.get("--brain").unwrap_or_else(|| "motion".into());
    let grab: Option<f64> = a.get("--grab-axle-mm").and_then(|s| s.parse().ok());
    let out = a.path("--out", "sim/out");
    std::fs::create_dir_all(&out).map_err(|e| e.to_string())?;
    let t0 = std::time::Instant::now();
    let mut hs = Vec::new();
    for k in 0..threads {
        let (inp, pf, brain) = (inp.clone(), pf.clone(), brain.clone());
        hs.push(std::thread::spawn(move || {
            let mut v = Vec::new();
            let mut s = seed0 + k;
            while s < seed0 + n {
                if let Ok((rep, _)) = run_once_with(&inp, Some(&pf), s, &brain, None, grab) { v.push(rep); }
                s += threads;
            }
            v
        }));
    }
    let mut reps: Vec<_> = hs.into_iter().flat_map(|h| h.join().unwrap()).collect();
    reps.sort_by_key(|r| r.seed);
    let cnt = |f: &dyn Fn(&g5_sim::runner::Report) -> bool| reps.iter().filter(|r| f(r)).count();
    let total = reps.len().max(1) as f64;
    let mut fail_hist = std::collections::BTreeMap::<String, usize>::new();
    let mut touch_where = std::collections::BTreeMap::<String, usize>::new();
    for r in &reps {
        for f in &r.leg_failures { *fail_hist.entry(f.clone()).or_default() += 1; }
        for t in &r.touches {
            // which step was active at the touch
            let step = r.traj.iter().rev().find(|p| p[0] <= t.t).map(|p| r.step_names.get(p[3] as usize).cloned().unwrap_or_default()).unwrap_or_default();
            *touch_where.entry(format!("{step} -> {}", t.what)).or_default() += 1;
        }
    }
    let times: Vec<f64> = reps.iter().filter(|r| r.outcome.finished).map(|r| r.scored_time_s).collect();
    let mean = |v: &[f64]| if v.is_empty() { 0.0 } else { v.iter().sum::<f64>() / v.len() as f64 };
    let mut ws: Vec<(f64, u64)> = reps.iter().map(|r| (r.score_est, r.seed)).collect();
    ws.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap());
    let worst: Vec<u64> = ws.into_iter().take(10).map(|x| x.1).collect();
    let summary = serde_json::json!({
        "runs": reps.len(), "brain": brain, "wall_s": t0.elapsed().as_secs_f64(),
        "success_rate": cnt(&|r| r.outcome.success) as f64 / total,
        "finished_rate": cnt(&|r| r.outcome.finished) as f64 / total,
        "grab_rate": cnt(&|r| r.outcome.grabbed) as f64 / total,
        "deposit_rate": cnt(&|r| r.outcome.deposited) as f64 / total,
        "in_start_rate": cnt(&|r| r.outcome.in_start_zone) as f64 / total,
        "red_run_rate": cnt(&|r| r.red_light_run) as f64 / total,
        "zero_touch_rate": cnt(&|r| r.wall_touches == 0) as f64 / total,
        "touches_mean": reps.iter().map(|r| r.wall_touches as f64).sum::<f64>() / total,
        "touches_max": reps.iter().map(|r| r.wall_touches).max().unwrap_or(0),
        "bottle_bump_rate": cnt(&|r| r.bottle_bumps > 0) as f64 / total,
        "scored_time_mean_s": mean(&times),
        "scored_time_max_s": times.iter().cloned().fold(0.0, f64::max),
        "score_mean": reps.iter().map(|r| r.score_est).sum::<f64>() / total,
        "leg_failures": fail_hist,
        "touch_where": touch_where,
        "worst_seeds": worst,
        "grab_lat_abs_mm": lat_stats(&reps),
        "runs_detail": reps.iter().map(|r| serde_json::json!({"seed": r.seed, "success": r.outcome.success, "touches": r.wall_touches, "grabbed": r.outcome.grabbed, "deposited": r.outcome.deposited, "in_start": r.outcome.in_start_zone, "time_s": r.scored_time_s, "score": r.score_est, "failures": r.leg_failures, "perturb": r.perturb, "grab_fwd_mm": r.grab_fwd_mm, "grab_lat_mm": r.grab_lat_mm})).collect::<Vec<_>>(),
    });
    let path = out.join("batch.json");
    std::fs::write(&path, serde_json::to_string_pretty(&summary).unwrap()).map_err(|e| e.to_string())?;
    let md = batch_md(&reps, &summary, &touch_where);
    let mdp = out.join("batch.md");
    std::fs::write(&mdp, &md).map_err(|e| e.to_string())?;
    println!("{md}");
    println!("detail: {}  {}", path.display(), mdp.display());
    Ok(())
}

/// Why a run did not fully succeed: the first reason in this order.
fn end_cause(r: &g5_sim::runner::Report) -> String {
    if let Some(f) = r.leg_failures.iter().find(|f| f.starts_with("run:")) {
        // "run: Some(Failed(\"leg X failed twice: Cause\"))" -> "X: Cause"
        let s = f.trim_start_matches("run: ").trim_start_matches("Some(Failed(\"").trim_end_matches("\"))");
        if let (Some(a), Some(b)) = (s.find("leg "), s.find(" failed twice: ")) {
            if a < b {
                return format!("failed at {}: {}", &s[a + 4..b], &s[b + 15..]);
            }
        }
        return format!("failed: {s}");
    }
    if !r.outcome.finished { return "did not finish (sim time limit)".into(); }
    if !r.outcome.grabbed { return "finished, bottle not grabbed".into(); }
    if !r.outcome.in_start_zone { return "finished, not in the start square".into(); }
    if r.wall_touches > 0 { return "finished, wall touch(es)".into(); }
    if r.red_light_run { return "finished, ran the red light".into(); }
    "success".into()
}

/// |bottle centre - axle line| at the grab, mm: mean, p50, p90, max, n (runs that grabbed).
fn lat_stats(reps: &[g5_sim::runner::Report]) -> serde_json::Value {
    // claw_x_mm is 0 in arm_model.json (bottle.xy[0]): the claw line is the axle line
    let mut v: Vec<f64> = reps.iter().filter_map(|r| r.grab_lat_mm.map(f64::abs)).collect();
    if v.is_empty() {
        return serde_json::Value::Null;
    }
    v.sort_by(|a, b| a.partial_cmp(b).unwrap());
    let q = |p: f64| v[((v.len() - 1) as f64 * p).round() as usize];
    serde_json::json!({"n": v.len(), "mean": v.iter().sum::<f64>() / v.len() as f64, "p50": q(0.5), "p90": q(0.9), "max": v[v.len() - 1]})
}

/// Markdown batch report: rates, run-ending causes, leg failures by leg (incl. retried ones), touches.
fn batch_md(reps: &[g5_sim::runner::Report], s: &serde_json::Value, touch_where: &std::collections::BTreeMap<String, usize>) -> String {
    use std::collections::BTreeMap;
    use std::fmt::Write;
    let n = reps.len().max(1);
    let pct = |k: &str| format!("{:.1} %", s[k].as_f64().unwrap_or(0.0) * 100.0);
    let mut m = String::new();
    let _ = writeln!(m, "# g5-sim batch: {} runs, brain {}, {:.1} s wall\n", reps.len(), s["brain"].as_str().unwrap_or(""), s["wall_s"].as_f64().unwrap_or(0.0));
    let _ = writeln!(m, "| success | finished | grab | deposit | in start | 0 touches | bottle bump | red run | scored time mean/max |");
    let _ = writeln!(m, "|---|---|---|---|---|---|---|---|---|");
    let _ = writeln!(m, "| {} | {} | {} | {} | {} | {} | {} | {} | {:.0} / {:.0} s |\n", pct("success_rate"), pct("finished_rate"), pct("grab_rate"), pct("deposit_rate"), pct("in_start_rate"), pct("zero_touch_rate"), pct("bottle_bump_rate"), pct("red_run_rate"), s["scored_time_mean_s"].as_f64().unwrap_or(0.0), s["scored_time_max_s"].as_f64().unwrap_or(0.0));
    let mut ends: BTreeMap<String, Vec<u64>> = BTreeMap::new();
    for r in reps { ends.entry(end_cause(r)).or_default().push(r.seed); }
    let mut ends: Vec<_> = ends.into_iter().collect();
    ends.sort_by_key(|e| std::cmp::Reverse(e.1.len()));
    let _ = writeln!(m, "## How runs ended\n\n| cause | runs | % | seeds (first 5) |\n|---|---|---|---|");
    for (c, seeds) in &ends {
        let ex: Vec<String> = seeds.iter().take(5).map(|x| x.to_string()).collect();
        let _ = writeln!(m, "| {c} | {} | {:.1} | {} |", seeds.len(), seeds.len() as f64 * 100.0 / n as f64, ex.join(" "));
    }
    // leg failures by leg (every failed attempt, retries included) and runs that ended there
    let mut by_leg: BTreeMap<String, BTreeMap<String, usize>> = BTreeMap::new();
    for r in reps {
        for f in r.leg_failures.iter().filter(|f| !f.starts_with("run:")) {
            if let Some((leg, cause)) = f.split_once(": ") {
                *by_leg.entry(leg.to_string()).or_default().entry(cause.to_string()).or_default() += 1;
            }
        }
    }
    let _ = writeln!(m, "\n## Leg failures by leg (every failed attempt; a retry that worked still counts once)\n\n| leg | attempts failed | causes | runs ended here |\n|---|---|---|---|");
    let mut legs: Vec<_> = by_leg.into_iter().collect();
    legs.sort_by_key(|l| std::cmp::Reverse(l.1.values().sum::<usize>()));
    for (leg, causes) in &legs {
        let tot: usize = causes.values().sum();
        let cs: Vec<String> = causes.iter().map(|(c, k)| format!("{c} {k}")).collect();
        let ended = ends.iter().filter(|(c, _)| c.starts_with(&format!("failed at {leg}: "))).map(|(_, v)| v.len()).sum::<usize>();
        let _ = writeln!(m, "| {leg} | {tot} | {} | {ended} |", cs.join(", "));
    }
    if !touch_where.is_empty() {
        let _ = writeln!(m, "\n## Touches (leg -> what)\n\n| where | count |\n|---|---|");
        let mut tw: Vec<_> = touch_where.iter().collect();
        tw.sort_by(|a, b| b.1.cmp(a.1));
        for (k, v) in tw { let _ = writeln!(m, "| {k} | {v} |"); }
    }
    m
}
