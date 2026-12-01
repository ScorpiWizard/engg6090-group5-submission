//! g5-sim: 2D maze simulator for the Group 5 robot. (design notes).
pub mod brain;
pub mod device;
pub mod g5run_seq;
pub mod geom;
pub mod maze;
pub mod perturb;
pub mod report;
pub mod route;
pub mod runner;
pub mod vision;
pub mod world;

use std::path::{Path, PathBuf};

/// Repo root (robot-sw/), from the crate location at build time; override with G5_ROOT.
pub fn repo_root() -> PathBuf {
    std::env::var_os("G5_ROOT").map(PathBuf::from).unwrap_or_else(|| Path::new(env!("CARGO_MANIFEST_DIR")).join(".."))
}

pub struct Inputs {
    pub maze: maze::Maze,
    pub route: route::RouteFile,
    pub robot: std::collections::BTreeMap<String, f64>,
    /// raw texts for g5-run (it parses robot.toml / route.toml itself, like robotd)
    pub texts: g5run_seq::RunTexts,
    /// "g5run" (real run logic, default) or "sim" (built-in sequencer, runner.rs)
    pub seq: String,
    /// GyroCalibrate before the run (g5run seq only)
    pub gyro_cal_ms: Option<u16>,
    /// keep robot.toml's tof.range_trusted (default: the sim forces 1, its ToF has no film)
    pub tof_film: bool,
    /// hand-placed maze perturbation (--maze-perturb FILE); else the --perturb file's [maze], if any
    pub maze_perturb: Option<perturb::MazeRanges>,
}

impl Inputs {
    pub fn load(maze: &Path, route: &Path, robot: &Path) -> Result<Inputs, String> {
        let rd = |p: &Path| std::fs::read_to_string(p).map_err(|e| format!("{}: {e}", p.display()));
        Ok(Inputs {
            maze: maze::Maze::load(maze)?,
            route: route::load_route(route)?,
            robot: route::load_robot_toml(robot)?,
            texts: g5run_seq::RunTexts {
                robot: rd(robot)?,
                route: rd(route)?,
                // like robotd: config/arm_model.json next to robot.toml
                arm_model: robot.parent().map(|d| d.join("arm_model.json")).filter(|p| p.exists()).map(|p| rd(&p)).transpose()?,
            },
            seq: "g5run".into(),
            gyro_cal_ms: None,
            tof_film: false,
            maze_perturb: None,
        })
    }
}

pub fn make_brain(kind: &str) -> Result<Box<dyn brain::Brain>, String> {
    match kind {
        "motion" => Ok(Box::new(brain::MotionBrain::new())),
        "fallback" => Ok(Box::new(brain::Fallback::new())),
        other => Err(format!("unknown brain {other:?} (motion | fallback)")),
    }
}

/// One Mode A run. Returns the report and the final world (for plotting).
pub fn run_once(inp: &Inputs, pf: Option<&perturb::PerturbFile>, seed: u64, brain_kind: &str, red_s: Option<f64>) -> Result<(runner::Report, world::World), String> {
    run_once_with(inp, pf, seed, brain_kind, red_s, None)
}

/// Like [`run_once`], with an optional override of robot.toml bottle.grab_axle_mm (sim experiments).
pub fn run_once_with(inp: &Inputs, pf: Option<&perturb::PerturbFile>, seed: u64, brain_kind: &str, red_s: Option<f64>, grab_axle_mm: Option<f64>) -> Result<(runner::Report, world::World), String> {
    let (mut truth, jit, mut log) = match pf {
        Some(p) => perturb::draw(p, seed),
        None => (world::Truth::default(), (0.0, 0.0, 0.0), Default::default()),
    };
    if let Some(r) = red_s {
        truth.light_red_s = r;
        log.insert("light_red_s".into(), r);
    }
    truth.apply_robot(&inp.robot);
    truth.apply_measured(&inp.robot);
    // hand-placed maze (own RNG stream: the robot draws above stay the same per seed)
    let maze = match inp.maze_perturb.as_ref().or_else(|| pf.and_then(|p| p.maze.as_ref())) {
        Some(mr) => {
            let (m, ml) = perturb::draw_maze(&inp.maze, mr, seed, &truth.footprint)?;
            log.extend(ml);
            m
        }
        None => inp.maze.clone(),
    };
    let mut w = world::World::new(maze, truth, seed);
    w.pose.x += jit.0;
    w.pose.y += jit.1;
    w.pose.th += jit.2.to_radians();
    let mut b = make_brain(brain_kind)?;
    let mut cfg = runner::RunCfg::from_robot(&inp.robot);
    if let Some(g) = grab_axle_mm { cfg.grab_axle_mm = g; }
    cfg.gyro_cal_ms = inp.gyro_cal_ms;
    // The simulated ToF has no protective film: its ranges are real distances. robot.toml keeps
    // tof.range_trusted = 0 until the film is off on the real robot, which would refuse every ToF
    // leg; the sim sends 1 unless --tof-film is given (sim override, logged in the report).
    if !inp.tof_film {
        cfg.params.retain(|(p, _)| *p != g5_protocol::Param::TofRangeTrusted);
        cfg.params.push((g5_protocol::Param::TofRangeTrusted, 1.0));
    }
    let rep = match inp.seq.as_str() {
        "sim" => runner::run(&mut w, b.as_mut(), &inp.route, &cfg, seed, log),
        _ => g5run_seq::run(&mut w, b.as_mut(), &inp.texts, &cfg, seed, log)?,
    };
    Ok((rep, w))
}
