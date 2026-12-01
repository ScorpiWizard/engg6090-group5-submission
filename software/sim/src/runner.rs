//! Mode A: one full maze run in-process (brain + sequencer + world), 100 Hz control, 200 Hz physics.
use crate::brain::{Brain, Sample};
use crate::geom::{v2, wrap_deg};
use crate::route::{turn_leg, RouteFile};
use crate::world::{LightState, Touch, World};
use g5_protocol::{DevMsg, HostMsg, LegKind, LegResult, StopCond};
use serde::Serialize;
use std::collections::BTreeMap;

#[derive(Clone, Debug)]
enum Step {
    Leg { name: String, idx: usize, ret: bool, light: bool },
    Turn { name: String, deg: f64, timeout_s: f64 },
    Approach,
    Grab,
    Finish,
}

#[derive(Clone, Debug, Serialize)]
pub struct LegLog {
    pub name: String,
    pub id: u16,
    pub result: String,
    pub dist_mm: i32,
    pub yaw_deg: f64,
    pub ms: u32,
    pub t_end: f64,
    pub end: [f64; 3],
}

#[derive(Clone, Debug, Serialize)]
pub struct Event { pub t: f64, pub what: String }

#[derive(Clone, Debug, Serialize, Default)]
pub struct Outcome {
    pub finished: bool,
    pub inbound_ok: bool,
    pub light_ok: bool,
    pub bottle_reached: bool,
    pub grabbed: bool,
    pub returned: bool,
    pub in_start_zone: bool,
    pub success: bool,
    /// [arm] deposit_at_finish: the jaws opened on the held bottle in the runner's "deposit" step
    pub deposited: bool,
}

#[derive(Clone, Debug, Serialize)]
pub struct Report {
    pub seed: u64,
    pub brain: String,
    pub perturb: BTreeMap<String, f64>,
    pub outcome: Outcome,
    pub wall_touches: usize,
    pub bottle_bumps: u32,
    pub touches: Vec<Touch>,
    pub red_light_run: bool,
    /// mm travelled while the light was red (a reaction-time creep below RED_RUN_MM is not a "run")
    pub red_moved_mm: f64,
    pub red_wait_s: f64,
    pub time_s: f64,
    pub scored_time_s: f64,
    pub score_est: f64,
    pub leg_failures: Vec<String>,
    pub grab_fwd_mm: Option<f64>,
    pub grab_lat_mm: Option<f64>,
    pub final_pose: [f64; 3],
    pub legs: Vec<LegLog>,
    pub events: Vec<Event>,
    #[serde(skip)]
    pub traj: Vec<[f64; 5]>, // t, x, y, step index, heading rad
    #[serde(skip)]
    pub step_names: Vec<String>,
}

pub struct RunCfg {
    pub max_s: f64,
    pub grab_axle_mm: f64,
    pub approach_speed: f64,
    pub light_unknown_wait_s: f64,
    pub go_if_light_unknown: bool,
    pub grasp_y_mm: f64,
    pub grab_tol_fwd_mm: f64,
    pub grab_tol_lat_mm: f64,
    pub params: Vec<(g5_protocol::Param, f32)>,
    /// g5run seq: send GyroCalibrate{ms} (robot still) before the run starts (None = don't)
    pub gyro_cal_ms: Option<u16>,
    /// robot.nose_y_mm: axle to the front of the nose (start-square check)
    pub nose_mm: f64,
}

impl RunCfg {
    pub fn from_robot(robot: &BTreeMap<String, f64>) -> RunCfg {
        let g = |k: &str, d: f64| robot.get(k).copied().unwrap_or(d);
        RunCfg {
            max_s: g("run.max_run_s", 300.0) + 60.0,
            grab_axle_mm: g("bottle.grab_axle_mm", 332.0),
            approach_speed: g("bottle.approach_speed_mm_s", 100.0),
            light_unknown_wait_s: g("run.light_unknown_wait_s", 3.0),
            go_if_light_unknown: g("run.go_if_light_unknown", 0.0) > 0.5,
            grasp_y_mm: 253.0,
            grab_tol_fwd_mm: 50.0,
            grab_tol_lat_mm: 35.0,
            params: crate::route::device_params(robot),
            gyro_cal_ms: None,
            nose_mm: g("robot.nose_y_mm", 215.0),
        }
    }
}

/// Moving more than this while the light is red counts as running the red light (est: a few cm of
/// reaction-time creep far from the lamp is not "running" it; the TA's rule is unknown).
pub const RED_RUN_MM: f64 = 50.0;

fn result_name(r: LegResult) -> String { format!("{r:?}") }

pub fn run(world: &mut World, brain: &mut dyn Brain, route: &RouteFile, cfg: &RunCfg, seed: u64, perturb: BTreeMap<String, f64>) -> Report {
    // ---- plan ----
    let mut steps = Vec::new();
    for (i, l) in route.inbound.iter().enumerate() {
        steps.push(Step::Leg { name: l.id.clone(), idx: i, ret: false, light: l.traffic_light });
        if l.turn_after_deg != 0.0 {
            steps.push(Step::Turn { name: format!("{}.turn", l.id), deg: l.turn_after_deg, timeout_s: 4.0 });
        }
        if l.bottle {
            steps.push(Step::Approach);
            steps.push(Step::Grab);
        }
    }
    steps.push(Step::Turn { name: "spin180".into(), deg: route.after_inbound.turn_deg, timeout_s: route.after_inbound.timeout_s });
    let n_inbound = steps.len();
    for (i, l) in route.ret.iter().enumerate() {
        steps.push(Step::Leg { name: l.id.clone(), idx: i, ret: true, light: false });
        if l.turn_after_deg != 0.0 {
            steps.push(Step::Turn { name: format!("{}.turn", l.id), deg: l.turn_after_deg, timeout_s: 4.0 });
        }
    }
    steps.push(Step::Finish);
    let step_names: Vec<String> = steps.iter().map(|s| match s {
        Step::Leg { name, .. } | Step::Turn { name, .. } => name.clone(),
        Step::Approach => "approach".into(),
        Step::Grab => "grab".into(),
        Step::Finish => "finish".into(),
    }).collect();

    let mut legs = Vec::new();
    let mut events = Vec::new();
    let mut traj = Vec::new();
    let mut leg_failures = Vec::new();
    let mut outcome = Outcome { light_ok: true, ..Default::default() };
    let mut msgs: Vec<DevMsg> = Vec::new();
    let mut now_us = 0u64;

    // link start: push robot.toml params, zero heading
    for (k, v) in &cfg.params {
        brain.on_msg(0, &HostMsg::SetParam { key: *k, value: *v }, &mut |m| msgs.push(m));
    }
    brain.on_msg(0, &HostMsg::ZeroHeading, &mut |m| msgs.push(m));
    msgs.clear();

    let mut si = 0usize;
    let mut next_id: u16 = 1;
    let mut active: Option<(u16, String)> = None;
    let mut started = false; // current step started
    let mut step_t0 = 0.0;
    // light
    let mut red_since: Option<f64> = None;
    let mut red_wait = 0.0;
    let mut greens = 0u32;
    let mut light_go = false;
    let mut light_wait_started = false;
    let mut bearing_turn = 0.0f64;
    let mut cam_next = 0.0;
    // bottle
    let mut bearings: Vec<f64> = Vec::new();
    let mut approach_phase = 0u8;
    let mut red_run = false;
    let mut red_mm = 0.0f64;
    let mut grab: Option<(f64, f64)> = None;

    let dt_ctrl = 0.01;
    let mut last_traj = -1.0;
    while world.t < cfg.max_s && si < steps.len() {
        let t = world.t;
        now_us = (t * 1e6).round() as u64;
        // ---- camera at 5 fps ----
        let cam_tick = t + 1e-9 >= cam_next;
        if cam_tick { cam_next = t + 0.2; }

        // ---- sequencer ----
        let step = steps[si].clone();
        let mut send: Vec<HostMsg> = Vec::new();
        let mut advance = false;
        match &step {
            Step::Leg { name, idx, ret, light } => {
                let rl = if *ret { &route.ret[*idx] } else { &route.inbound[*idx] };
                if *light && !light_go {
                    if !light_wait_started { world.trigger_light(); light_wait_started = true; step_t0 = t; events.push(Event { t, what: format!("{name}: light check") }); }
                    if cam_tick {
                        match world.detect_light() {
                            Some(LightState::Red) => { greens = 0; if red_since.is_none() { red_since = Some(t); events.push(Event { t, what: "light RED: hold".into() }); } }
                            Some(LightState::Green) => { greens += 1; }
                            None => {}
                        }
                    }
                    // robot.toml run.go_if_light_unknown; the sim also gives up after 30 s without any reading
                    let unknown_go = red_since.is_none() && t - step_t0 > cfg.light_unknown_wait_s && (cfg.go_if_light_unknown || t - step_t0 > 30.0);
                    if unknown_go && !cfg.go_if_light_unknown { events.push(Event { t, what: "light never seen for 30 s: sim goes on".into() }); }
                    if greens >= 2 || unknown_go {
                        if let Some(r0) = red_since.take() { red_wait += t - r0; events.push(Event { t, what: format!("light GREEN after {:.1} s", t - r0) }); }
                        light_go = true;
                        started = false;
                    }
                } else if !started {
                    let id = next_id; next_id += 1;
                    let leg = rl.to_leg(id, 1.0);
                    send.push(HostMsg::Leg(leg));
                    active = Some((id, name.clone()));
                    started = true;
                    step_t0 = t;
                } else if *light && cam_tick {
                    // red seen mid-leg: controlled stop, then wait for green and restart the leg
                    if let Some(LightState::Red) = world.detect_light() {
                        send.push(HostMsg::LegAbort);
                        light_go = false; greens = 0;
                        red_since = Some(t);
                        events.push(Event { t, what: "light RED mid-leg: abort + hold".into() });
                    }
                }
            }
            Step::Turn { name, deg, timeout_s } => {
                if !started {
                    let id = next_id; next_id += 1;
                    // the 180 after the grab also undoes the bearing turn of the approach (back on the corridor axis)
                    let d = if name == "spin180" { *deg - bearing_turn } else { *deg };
                    send.push(HostMsg::Leg(turn_leg(id, d, *timeout_s)));
                    active = Some((id, name.clone()));
                    started = true;
                    step_t0 = t;
                }
            }
            Step::Approach => {
                if !started { started = true; step_t0 = t; bearings.clear(); approach_phase = 0; }
                match approach_phase {
                    0 => {
                        if cam_tick { if let Some(b) = world.detect_bottle() { bearings.push(b); } }
                        if t - step_t0 > 0.8 {
                            let b = if bearings.is_empty() { 0.0 } else { bearings.iter().sum::<f64>() / bearings.len() as f64 };
                            events.push(Event { t, what: format!("bottle bearing {:.1} deg ({} frames)", b, bearings.len()) });
                            if b.abs() > 2.0 && b.abs() < 30.0 {
                                let id = next_id; next_id += 1;
                                send.push(HostMsg::Leg(turn_leg(id, b, 3.0)));
                                bearing_turn = b;
                                active = Some((id, "approach.turn".into()));
                                approach_phase = 1;
                            } else { approach_phase = 2; }
                        }
                    }
                    1 => { if active.is_none() { approach_phase = 2; } }
                    2 => {
                        let id = next_id; next_id += 1;
                        send.push(HostMsg::Leg(g5_protocol::Leg { id, kind: LegKind::Straight { stop: StopCond::FrontWall { mm: cfg.grab_axle_mm as u16 } }, speed_mm_s: cfg.approach_speed as u16, timeout_ms: 8000, max_dist_mm: 600 }));
                        active = Some((id, "approach.straight".into()));
                        approach_phase = 3;
                    }
                    _ => { if active.is_none() { advance = true; } }
                }
            }
            Step::Grab => {
                if !started {
                    started = true; step_t0 = t;
                    let rel = world.bottle_pos.sub(v2(world.pose.x, world.pose.y));
                    let (s, c) = world.pose.th.sin_cos();
                    let fwd = rel.x * c + rel.y * s;
                    let lat = rel.x * s - rel.y * c; // + = right
                    outcome.bottle_reached = true;
                    outcome.grabbed = world.grab_check().2;
                    events.push(Event { t, what: format!("grab: bottle centre {:.0} mm ahead of axle, {:.0} mm right -> {}", fwd, lat, if outcome.grabbed { "OK" } else { "MISS" }) });
                    grab = Some((fwd, lat));
                }
                if t - step_t0 > 3.0 { advance = true; }
            }
            Step::Finish => {
                let sq = &world.maze.file.start;
                outcome.in_start_zone = sq.holds(world.pose.x, world.pose.y, world.pose.th, cfg.nose_mm);
                outcome.finished = true;
                events.push(Event { t, what: format!("finish at ({:.0}, {:.0}) in start zone: {}", world.pose.x, world.pose.y, outcome.in_start_zone) });
                si += 1;
                continue;
            }
        }
        for m in &send {
            brain.on_msg(now_us, m, &mut |d| msgs.push(d));
        }
        // ---- brain tick + physics ----
        let raw = world.sample();
        let s = Sample { t_us: raw.t_us, enc: raw.enc, tof_mm: raw.tof_mm, gyro_z_dps: raw.gyro_z_dps, link_ok: true, tof_new: raw.tof_new };
        let o = brain.tick(&s, &mut |d| msgs.push(d));
        world.step(o.duty, o.brake, dt_ctrl / 2.0);
        world.step(o.duty, o.brake, dt_ctrl / 2.0);
        if world.light_state() == LightState::Red && world.light_triggered_at().is_some() { red_mm += world.true_v_mm_s.abs() * dt_ctrl; }
        if red_mm > RED_RUN_MM && !red_run {
            red_run = true;
            outcome.light_ok = false;
            events.push(Event { t: world.t, what: format!("RAN A RED LIGHT (moved {:.0} mm while red)", red_mm) });
        }
        // ---- device messages ----
        for m in msgs.drain(..) {
            if let DevMsg::LegDone { id, result, dist_mm, yaw_cdeg, ms } = m {
                if let Some((aid, name)) = active.clone() {
                    if aid == id {
                        active = None;
                        legs.push(LegLog { name: name.clone(), id, result: result_name(result), dist_mm, yaw_deg: yaw_cdeg as f64 / 100.0, ms, t_end: world.t, end: [world.pose.x, world.pose.y, wrap_deg(world.pose.th.to_degrees())] });
                        let light_abort = result == LegResult::Aborted && matches!(&steps[si], Step::Leg { light: true, .. });
                        if light_abort {
                            started = false; // wait for green, then restart the leg (light_go is false)
                            continue;
                        }
                        if result != LegResult::Done {
                            leg_failures.push(format!("{name}: {result:?}"));
                            events.push(Event { t: world.t, what: format!("{name} ended {result:?}") });
                        }
                        match &steps[si] {
                            Step::Leg { .. } | Step::Turn { .. } => advance = true,
                            _ => {}
                        }
                    }
                }
            }
        }
        if advance {
            if si + 1 == n_inbound { outcome.inbound_ok = leg_failures.is_empty(); }
            si += 1;
            started = false;
        }
        if world.t - last_traj >= 0.05 {
            last_traj = world.t;
            traj.push([world.t, world.pose.x, world.pose.y, si as f64, world.pose.th]);
        }
    }
    let _ = now_us;
    if si < steps.len() {
        events.push(Event { t: world.t, what: format!("run stopped at step {} ({}) after {:.0} s", si, step_names[si], world.t) });
    }
    outcome.returned = outcome.finished && leg_failures.iter().all(|f| !f.starts_with("rt"));
    outcome.success = outcome.finished && outcome.light_ok && outcome.grabbed && outcome.in_start_zone && leg_failures.is_empty() && world.wall_touches() == 0;
    let time_s = world.t;
    let scored = time_s - red_wait;
    let mut score = 100.0 - 5.0 * world.wall_touches() as f64;
    if red_run { score -= 10.0; }
    if !outcome.grabbed { score -= 20.0; }
    if scored > 180.0 { score -= 0.2 * (scored - 180.0); }
    Report {
        seed, brain: brain.name().into(), perturb, outcome,
        wall_touches: world.wall_touches(), bottle_bumps: world.bottle_bumps, touches: world.touches.clone(),
        red_light_run: red_run, red_moved_mm: red_mm, red_wait_s: red_wait, time_s, scored_time_s: scored, score_est: score,
        leg_failures, grab_fwd_mm: grab.map(|g| g.0), grab_lat_mm: grab.map(|g| g.1),
        final_pose: [world.pose.x, world.pose.y, wrap_deg(world.pose.th.to_degrees())],
        legs, events, traj, step_names,
    }
}

