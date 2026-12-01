//! Mode A smoke tests: full runs with the real g5-motion Device + real g5-run Runner on the committed
//! config (config/maze.toml, config/route.toml, config/robot.toml).
use g5_sim::{repo_root, run_once, Inputs};

fn inputs(maze: &str) -> Inputs {
    let r = repo_root();
    Inputs::load(&r.join(maze), &r.join("config/route.toml"), &r.join("config/robot.toml")).unwrap()
}

/// Nominal robot, committed config: the whole inbound route and the red light pass with no wall touch.
#[test]
fn nominal_inbound_committed_config() {
    let inp = inputs("config/maze.toml");
    let (rep, _) = run_once(&inp, None, 1, "motion", Some(8.0)).unwrap();
    assert_eq!(rep.wall_touches, 0, "{:?}", rep.leg_failures);
    assert!(rep.red_wait_s > 5.0, "red wait {}", rep.red_wait_s);
    assert!(rep.legs.iter().any(|l| l.name == "in8" && l.result == "Done"), "{:?}", rep.leg_failures);
}

/// The gap at the end of wall x190 as drawn in Fig 1.39 (~390 mm clear) is too tight for the 287 mm
/// body: in2 hits the wall end. Guards the geometry finding (config/maze.toml uses ~490 mm).
#[test]
fn figure_gap_too_tight() {
    let inp = inputs("sim/mazes/fig-gap390.toml");
    let (rep, _) = run_once(&inp, None, 1, "motion", Some(8.0)).unwrap();
    assert!(rep.leg_failures.iter().any(|f| f.starts_with("in2:")), "{:?}", rep.leg_failures);
}

/// Miss recovery (pi 898a58a lift check and approach fix): scan_mode retry, camera yaw +5 deg:
/// the camera-aimed approach misses (bottle ~40 mm off the claw line, stays standing in the ToF
/// beam), the runner backs off (Reverse), rescans and the retry holds the bottle (lifted out).
/// The lift check belongs to the one-macro grab of a bottle on the floor (the drive-in grab of a
/// raised bottle turns it off: the stand stays in the beam), so this runs that mode: stand 0, no
/// pregrab_sequence, the planned poses as one macro, arm_model.json copied next to the temp toml.
#[test]
fn lift_check_retry_picks_up_a_missed_bottle() {
    // scan_mode retry: the first approach uses the camera aim only, so a 5 deg camera error misses
    let r = repo_root();
    let robot = std::fs::read_to_string(r.join("config/robot.toml")).unwrap();
    let re = robot
        .lines()
        .map(|l| {
            let t = l.trim_start();
            if t.starts_with("scan_mode") {
                "scan_mode = \"retry\"".to_string()
            } else if t.starts_with("stand_height_mm") {
                "stand_height_mm = 0.0".to_string()
            } else if t.starts_with("pregrab_sequence") {
                "pregrab_sequence = []".to_string()
            } else if t.starts_with("grab_sequence") {
                "grab_sequence = [\"bottle_ready\", \"bottle_reach\", \"bottle_close\", \"bottle_lift\", \"bottle_carry\"]".to_string()
            } else {
                l.to_string()
            }
        })
        .collect::<Vec<_>>()
        .join("\n");
    let dir = std::path::Path::new(env!("CARGO_TARGET_TMPDIR")).join("scan-retry");
    std::fs::create_dir_all(&dir).unwrap();
    let p = dir.join("robot.toml");
    std::fs::write(&p, re).unwrap();
    std::fs::copy(r.join("config/arm_model.json"), dir.join("arm_model.json")).unwrap();
    let inp = Inputs::load(&r.join("config/maze.toml"), &r.join("config/route.toml"), &p).unwrap();
    let pf: g5_sim::perturb::PerturbFile = toml::from_str("[ranges]\ncam_yaw_err_deg = [5.0, 5.0]\n").unwrap();
    let (rep, _) = run_once(&inp, Some(&pf), 1, "motion", Some(0.0)).unwrap();
    let grabs: Vec<&str> = rep.events.iter().filter(|e| e.what.starts_with("grab ")).map(|e| e.what.as_str()).collect();
    println!("{grabs:?}");
    let tail: Vec<&str> = rep.events.iter().filter(|e| e.what.contains("lift") || e.what.contains("approach") || e.what.contains("grab") || e.what.contains("arm")).map(|e| e.what.as_str()).collect();
    assert!(rep.legs.iter().any(|l| l.name == "approach.reverse"), "no back-off retry: {:?}\n{tail:#?}", rep.legs.iter().map(|l| &l.name).collect::<Vec<_>>());
    assert!(grabs.last().is_some_and(|g| g.ends_with("OK")), "{grabs:?}");
}

/// The committed config: drive-in grab of the raised bottle (stand 213 from robot.toml, the sim's
/// front ToF sees the stand), arm_model.json attached like robotd, the whole run with the bottle.
#[test]
fn drive_in_grab_committed_config() {
    let inp = inputs("config/maze.toml");
    assert!(inp.texts.arm_model.is_some(), "config/arm_model.json next to robot.toml");
    let (rep, _) = run_once(&inp, None, 1, "motion", Some(8.0)).unwrap();
    let ev = |s: &str| rep.events.iter().any(|e| e.what.contains(s));
    assert!(!ev("arm model:"), "model warnings: {:?}", rep.events.iter().filter(|e| e.what.starts_with("arm model")).collect::<Vec<_>>());
    assert!(ev("pre-grab macro: 3 poses") && ev("drive-in:"), "no drive-in");
    // [bottle] centre_scan: the close ScanAim re-centred the heading before the pre-grab poses
    assert!(ev("centre scan: turned") && ev("approach.centre (Pi view"), "no centre scan");
    let grabs: Vec<&str> = rep.events.iter().filter(|e| e.what.starts_with("grab ")).map(|e| e.what.as_str()).collect();
    assert!(grabs.len() == 1 && grabs[0].ends_with("OK"), "{grabs:?}");
    assert!(rep.leg_failures.is_empty(), "{:?}", rep.leg_failures);
    // [arm] deposit_at_finish (committed value): the floor set-down at the finish runs exactly when it is on
    let robot = std::fs::read_to_string(repo_root().join("config/robot.toml")).unwrap();
    let on = robot.lines().any(|l| l.split('#').next().unwrap().replace(' ', "") == "deposit_at_finish=true");
    assert_eq!(rep.outcome.deposited, on, "deposited vs committed deposit_at_finish = {on}");
    assert_eq!(ev("arm pose bottle_floor_lower"), on);
}

/// [arm] deposit_at_finish = true (temp copy of the committed robot.toml + arm_model.json): the whole
/// run with the bottle ends with the robot standing in the start square and the 4 floor poses sent
/// in order after the last return leg, the jaws open in the "deposit" step, then Finished Done.
#[test]
fn deposit_at_finish_sets_the_bottle_down() {
    let r = repo_root();
    let robot = std::fs::read_to_string(r.join("config/robot.toml")).unwrap();
    assert!(robot.lines().any(|l| l.trim_start().starts_with("deposit_at_finish")), "no deposit_at_finish key in robot.toml");
    let re = robot
        .lines()
        .map(|l| if l.trim_start().starts_with("deposit_at_finish") { "deposit_at_finish = true".to_string() } else { l.to_string() })
        .collect::<Vec<_>>()
        .join("\n");
    let dir = std::path::Path::new(env!("CARGO_TARGET_TMPDIR")).join("deposit-on");
    std::fs::create_dir_all(&dir).unwrap();
    let p = dir.join("robot.toml");
    std::fs::write(&p, re).unwrap();
    std::fs::copy(r.join("config/arm_model.json"), dir.join("arm_model.json")).unwrap();
    let inp = Inputs::load(&r.join("config/maze.toml"), &r.join("config/route.toml"), &p).unwrap();
    let (rep, _) = run_once(&inp, None, 1, "motion", Some(8.0)).unwrap();
    let ev = |s: &str| rep.events.iter().any(|e| e.what.contains(s));
    assert!(!ev("arm model:"), "model warnings: {:?}", rep.events.iter().filter(|e| e.what.starts_with("arm model")).collect::<Vec<_>>());
    assert!(ev("deposit at the finish: on, 4 poses"), "deposit not armed at run start");
    assert!(rep.outcome.grabbed && rep.outcome.finished && rep.outcome.in_start_zone, "{:?}", rep.outcome);
    assert!(rep.outcome.deposited, "jaws never opened in the deposit step");
    let floor: Vec<&str> = rep
        .events
        .iter()
        .filter_map(|e| e.what.split("arm pose ").nth(1))
        .filter(|w| w.starts_with("bottle_floor"))
        .map(|w| w.split(" [").next().unwrap())
        .collect();
    assert_eq!(floor, ["bottle_floor_lower", "bottle_floor_drop_open", "bottle_floor_drop_rise", "bottle_floor_drop_ready_end"]);
    // after the last return leg's LegDone: no more legs, the set-down, then the finish
    let last_leg_end = rep.legs.last().unwrap().t_end;
    let first_floor = rep.events.iter().find(|e| e.what.contains("arm pose bottle_floor_lower")).unwrap().t;
    assert!(first_floor >= last_leg_end, "deposit before the last leg ended");
    assert!(ev("deposit done: bottle set down at the finish"));
    assert!(ev("deposit: jaws open, bottle set down") && ev("in the start square: true"), "{:?}", rep.events.iter().filter(|e| e.what.contains("deposit")).collect::<Vec<_>>());
    assert!(rep.leg_failures.is_empty(), "{:?}", rep.leg_failures);
    assert!(rep.outcome.success, "{:?}", rep.outcome);
}

/// 2026-11-26 robot: the camera range came out ~3x short (the box covered stand + bottle), the
/// front ToF saw nothing at the scan, and the drive-in approach stopped on the camera's encoder
/// finish after 22 mm: the jaws closed on air ~0.7 m short. Camera range at 0.5x the truth: the
/// approach must keep driving toward the camera bearing until the front ToF sees the stand, then
/// stop at the normal standoff and grab.
#[test]
fn drive_in_grab_with_camera_range_half_the_truth() {
    let inp = inputs("config/maze.toml");
    let pf: g5_sim::perturb::PerturbFile = toml::from_str("[truth]\ncam_range_scale = 0.5\n").unwrap();
    let (rep, _) = run_once(&inp, Some(&pf), 1, "motion", Some(8.0)).unwrap();
    let tail: Vec<&str> = rep
        .events
        .iter()
        .filter(|e| e.what.contains("approach") || e.what.contains("grab") || e.what.contains("scan") || e.what.contains("drive-in"))
        .map(|e| e.what.as_str())
        .collect();
    println!("{tail:#?}");
    let grabs: Vec<&str> = rep.events.iter().filter(|e| e.what.starts_with("grab ")).map(|e| e.what.as_str()).collect();
    assert!(grabs.len() == 1 && grabs[0].ends_with("OK"), "{grabs:?}\n{tail:#?}");
    assert!(rep.leg_failures.is_empty(), "{:?}", rep.leg_failures);
}
