//! Core 6076e5c legs in the sim world: ScanAim finds the round bottle (r 32) with the ray-cast
//! front ToF cone, Reverse backs up. Real g5-motion Device (MotionBrain), robot.toml params.
use g5_protocol::{DevMsg, HostMsg, Leg, LegKind, LegResult};
use g5_sim::brain::{Brain, MotionBrain, Sample};
use g5_sim::geom::Pose;
use g5_sim::maze::Maze;
use g5_sim::world::{Truth, World};
use g5_sim::Inputs;

fn setup(off_deg: f64) -> (World, MotionBrain, f64) {
    let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("..");
    let inp = Inputs::load(&root.join("config/maze.toml"), &root.join("config/route.toml"), &root.join("config/robot.toml")).unwrap();
    let mut t = Truth { tof_dropout: 0.0, ..Truth::default() };
    t.apply_robot(&inp.robot);
    // robot.toml's measured signs/wheels/gyro (the params pushed below): without it the wheels run
    // backwards since the 2026-11-24 L/R pin swap
    t.apply_measured(&inp.robot);
    // these tests are about the round bottle (r 32) on the floor, not the raised bottle's stand
    t.stand_r_mm = 0.0;
    let mut w = World::new(Maze::load(&root.join("config/maze.toml")).unwrap(), t, 1);
    // where in8 ends (Mode A seed 17): ~450 mm east of the bottle, facing west
    let (bx, by) = (w.bottle_pos.x, w.bottle_pos.y);
    let (x, y) = (bx + 450.0, by - 25.0);
    let brg = (by - y).atan2(bx - x).to_degrees();
    w.pose = Pose { x, y, th: (brg + off_deg).to_radians() };
    let mut b = MotionBrain::new();
    let mut params = g5_sim::route::device_params(&inp.robot);
    params.retain(|(p, _)| *p != g5_protocol::Param::TofRangeTrusted);
    params.push((g5_protocol::Param::TofRangeTrusted, 1.0));
    for (k, v) in params { b.on_msg(0, &HostMsg::SetParam { key: k, value: v }, &mut |_| {}); }
    b.on_msg(0, &HostMsg::ZeroHeading, &mut |_| {});
    (w, b, brg)
}

fn run_leg(w: &mut World, b: &mut MotionBrain, kind: LegKind, speed: u16) -> (LegResult, i32, i32) {
    let t0 = (w.t * 1e6) as u64;
    b.on_msg(t0, &HostMsg::Leg(Leg { id: 7, kind, speed_mm_s: speed, timeout_ms: 0, max_dist_mm: 0 }), &mut |_| {});
    let mut done = None;
    while done.is_none() && w.t < 30.0 {
        let raw = w.sample();
        let s = Sample { t_us: raw.t_us, enc: raw.enc, tof_mm: raw.tof_mm, gyro_z_dps: raw.gyro_z_dps, link_ok: true, tof_new: raw.tof_new };
        let o = b.tick(&s, &mut |m| if let DevMsg::LegDone { result, dist_mm, yaw_cdeg, .. } = m { done = Some((result, dist_mm, yaw_cdeg)); });
        w.step(o.duty, o.brake, 0.005);
        w.step(o.duty, o.brake, 0.005);
    }
    done.expect("LegDone within 30 s")
}

#[test]
fn scan_aim_points_at_the_bottle() {
    for off in [6.0, -4.0, 10.0] {
        let (mut w, mut b, brg) = setup(off);
        let (r, d, y) = run_leg(&mut w, &mut b, LegKind::ScanAim { half_width_cdeg: 1200, max_range_mm: 700 }, 0);
        let err = g5_sim::geom::wrap_deg(w.pose.th.to_degrees() - brg);
        println!("off {off}: {r:?} dist {d} yaw {y} cdeg -> heading err {err:.1} deg, t {:.1} s", w.t);
        let (fwd, lat) = w.bottle_rel();
        println!("   bottle fwd {fwd:.0} lat {lat:.1} mm (claw centre line)");
        assert_eq!(r, LegResult::Done);
        assert!(err.abs() < 3.0 && lat.abs() < 10.0, "aim error {err:.1} deg, lat {lat:.1} mm");
        assert!(d > 150 && d < 400, "closest front reading {d}");
    }
}

#[test]
fn reverse_backs_up() {
    let (mut w, mut b, _) = setup(0.0);
    let (x0, y0) = (w.pose.x, w.pose.y);
    let (r, d, _) = run_leg(&mut w, &mut b, LegKind::Reverse { mm: 150 }, 100);
    let moved = ((w.pose.x - x0).powi(2) + (w.pose.y - y0).powi(2)).sqrt();
    println!("{r:?} dist {d} moved {moved:.0} mm");
    assert_eq!(r, LegResult::Done);
    assert!(d < 0, "dist_mm negative for Reverse: {d}");
    assert!((moved - 150.0).abs() < 25.0, "moved {moved:.0}");
    assert!(w.bottle_bumps == 0);
}

/// Finding 24/25, fixed in core 5dd4874: start heading 8 deg right of the bottle (bottle +8 deg, left),
/// half_width 12 deg (6076e5c stopped 3.3 deg short, 846d167 6.1 deg short).
#[test]
fn scan_aim_bottle_8deg_left() {
    let (mut w, mut b, brg) = setup(-8.0);
    let (r, _, _) = run_leg(&mut w, &mut b, LegKind::ScanAim { half_width_cdeg: 1200, max_range_mm: 700 }, 0);
    let err = g5_sim::geom::wrap_deg(w.pose.th.to_degrees() - brg);
    let (_, lat) = w.bottle_rel();
    println!("{r:?} err {err:.1} deg lat {lat:.1} mm");
    assert_eq!(r, LegResult::Done);
    assert!(err.abs() < 2.0 && lat.abs() < 10.0, "aim error {err:.1} deg, lat {lat:.1} mm");
}
