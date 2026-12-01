//! Mode A with the REAL run logic: pi/rust/crates/g5-run's Runner drives the legs (as inside robotd),
//! the brain (g5-motion Device) executes them, the world plays the robot.
use crate::brain::{Brain, Sample};
use crate::geom::wrap_deg;
use crate::runner::{Event, LegLog, Outcome, Report, RunCfg};
use crate::world::{LightState as WLight, World};
use g5_protocol::{DevMsg, HostMsg, Leg, LegKind, StopCond, WallSide, ARM_JOINTS};
use g5_run::{In, LightState, Mode, Out, RobotCfg, Route, RunResult, RunState, Runner};
use std::collections::{BTreeMap, HashMap};

fn side(s: g5_run::WallSide) -> WallSide {
    match s {
        g5_run::WallSide::Left => WallSide::Left,
        g5_run::WallSide::Right => WallSide::Right,
        g5_run::WallSide::Both => WallSide::Both,
        g5_run::WallSide::Auto => WallSide::Auto,
    }
}
fn stop(s: g5_run::Stop) -> StopCond {
    match s {
        g5_run::Stop::Distance { mm } => StopCond::Distance { mm },
        g5_run::Stop::FrontWall { mm } => StopCond::FrontWall { mm },
        g5_run::Stop::SideOpen { side: sd, min_mm } => StopCond::SideOpen { side: side(sd), min_mm },
        g5_run::Stop::None => StopCond::None,
        g5_run::Stop::Object { mm } => StopCond::Object { mm },
        g5_run::Stop::ObjectConfirmed { mm } => StopCond::ObjectConfirmed { mm },
    }
}
/// Same mapping as robotd's runctl::to_wire.
pub fn to_wire(c: &g5_run::LegCmd) -> Leg {
    let kind = match c.kind {
        g5_run::LegKind::FollowWall { side: sd, setpoint_mm, stop: st } => LegKind::FollowWall { side: side(sd), setpoint_mm, stop: stop(st) },
        g5_run::LegKind::Straight { stop: st } => LegKind::Straight { stop: stop(st) },
        g5_run::LegKind::Turn { deg } => LegKind::Turn { deg_c: (deg * 100.0).round() as i32 },
        g5_run::LegKind::Reverse { mm } => LegKind::Reverse { mm },
        g5_run::LegKind::ScanAim { half_width_deg, max_range_mm } => {
            LegKind::ScanAim { half_width_cdeg: (half_width_deg * 100.0).round().clamp(0.0, u16::MAX as f32) as u16, max_range_mm }
        }
    };
    Leg { id: c.id, kind, speed_mm_s: c.speed_mm_s, timeout_ms: c.timeout_ms, max_dist_mm: c.max_dist_mm }
}
fn result_of(r: g5_protocol::LegResult) -> g5_run::LegResult {
    use g5_protocol::LegResult as P;
    use g5_run::LegResult as R;
    match r {
        P::Done => R::Done,
        P::Timeout => R::Timeout,
        P::MaxDistance => R::MaxDistance,
        P::Aborted => R::Aborted,
        P::TooClose => R::TooClose,
        P::SensorLost => R::SensorLost,
        P::Refused => R::Refused,
        P::Stalled => R::Stalled,
    }
}

/// Texts the runner needs: robot.toml and route.toml as loaded by robotd.
pub struct RunTexts {
    pub robot: String,
    pub route: String,
    /// arm_model.json next to robot.toml (None = none there): attached like robotd does. With it the
    /// true claw spot (Truth::claw_y_mm, unless perturb [truth] set it) is the model's bottle.xy.
    pub arm_model: Option<String>,
}

pub fn run(world: &mut World, brain: &mut dyn Brain, texts: &RunTexts, cfg: &RunCfg, seed: u64, perturb: BTreeMap<String, f64>) -> Result<Report, String> {
    let mut rcfg = RobotCfg::from_toml_str(&texts.robot).map_err(|e| format!("g5-run robot.toml: {e:?}"))?;
    let model_warns = rcfg.attach_arm_model(texts.arm_model.as_deref());
    if rcfg.arm.model_error.is_none() && texts.arm_model.is_some() && world.truth.claw_y_mm == crate::world::Truth::default().claw_y_mm {
        world.truth.claw_y_mm = rcfg.arm.claw_y_mm;
        world.truth.claw_x_mm = rcfg.arm.claw_x_mm;
    }
    // drive-in grab: the approach and the drive-in end on max_dist (the encoders) by design
    let drive_in = rcfg.drive_in();
    let route = Route::from_toml_str(&texts.route).map_err(|e| format!("g5-run route.toml: {e:?}"))?;
    let light_leg: Option<String> = route.expand(&rcfg.run).inbound.iter().find(|l| l.traffic_light).map(|l| l.cmd.name.clone());
    let mut runner = Runner::new(&route, rcfg);
    let mut msgs: Vec<DevMsg> = Vec::new();
    for (k, v) in &cfg.params {
        brain.on_msg(0, &HostMsg::SetParam { key: *k, value: *v }, &mut |m| msgs.push(m));
    }
    brain.on_msg(0, &HostMsg::ZeroHeading, &mut |m| msgs.push(m));
    msgs.clear();

    let mut events: Vec<Event> = model_warns.into_iter().map(|w| Event { t: world.t, what: format!("arm model: {w}") }).collect();
    let mut legs = Vec::new();
    let mut traj = Vec::new();
    let mut leg_failures = Vec::new();
    let mut names: HashMap<u16, String> = HashMap::new();
    let mut step_names: Vec<String> = Vec::new();
    let mut outcome = Outcome { light_ok: true, ..Default::default() };
    let mut cur_step = 0usize;
    let mut cur_leg: Option<String> = None;
    let mut red_wait = 0.0;
    let mut red_run = false;
    let mut red_mm = 0.0f64;
    let mut grab: Option<(f64, f64)> = None;
    let mut grip_closed = false;
    let mut grab_tries = 0u32;
    let mut finished: Option<RunResult> = None;
    let mut inbound_done = false;
    let mut last_traj = -1.0;
    let mut next_tick = 0.0;
    let mut next_cam = 0.0;
    let dt = 0.01;

    if let Some(ms) = cfg.gyro_cal_ms {
        brain.on_msg(0, &HostMsg::GyroCalibrate { ms }, &mut |m| msgs.push(m));
        let until = world.t + ms as f64 / 1000.0 + 0.3;
        while world.t < until {
            let raw = world.sample();
            let s = Sample { t_us: raw.t_us, enc: raw.enc, tof_mm: raw.tof_mm, gyro_z_dps: raw.gyro_z_dps, link_ok: true, tof_new: raw.tof_new };
            let o = brain.tick(&s, &mut |d| msgs.push(d));
            world.step(o.duty, o.brake, dt / 2.0);
            world.step(o.duty, o.brake, dt / 2.0);
        }
        for m in msgs.drain(..) {
            if let DevMsg::Param { key: g5_protocol::Param::ImuGyroBiasDps, value } = m {
                events.push(Event { t: world.t, what: format!("gyro calibrate: bias {value:.3} dps (true {:.3})", world.truth.gyro_bias_dps) });
            }
        }
        brain.on_msg((world.t * 1e6) as u64, &HostMsg::ZeroHeading, &mut |m| msgs.push(m));
        msgs.clear();
    }
    let t_start = world.t;
    let mut bottle_seen = false;
    let mut last_front: Option<u16> = None;
    let mut last_side: [Option<u16>; 2] = [None, None];
    let front_y_mm = cfg.params.iter().find(|(p, _)| *p == g5_protocol::Param::TofFrontYMm).map_or(211.8, |(_, v)| *v as f64);
    let mut pending: Vec<Out> = runner.on(t_start, In::ArmAvailable(true));
    pending.extend(runner.start(Mode::Auto, t_start));
    while world.t < cfg.max_s && finished.is_none() {
        let t = world.t;
        let now_us = (t * 1e6).round() as u64;
        // ---- runner inputs ----
        if t + 1e-9 >= next_cam {
            next_cam = t + 0.2;
            let l = match world.detect_light() { Some(WLight::Red) => LightState::Red, Some(WLight::Green) => LightState::Green, None => LightState::None };
            pending.extend(runner.on(t, In::Light { state: l, age_ms: 0 }));
            let b = world.detect_bottle();
            // vision's distance estimate (camera to bottle centre, from the box size): +-10 % est
            let dist = b.map(|_| world.bottle_cam_dist() as f32);
            if b.is_some() != bottle_seen {
                bottle_seen = b.is_some();
                events.push(Event { t, what: format!("vision: bottle {}", b.map_or("lost".into(), |x| format!("seen at {x:.1} deg"))) });
            }
            pending.extend(runner.on(t, In::Bottle { found: b.is_some(), bearing_deg: b.map(|x| x as f32), dist_mm: dist, age_ms: 0, clipped: false }));
        }
        if t + 1e-9 >= next_tick {
            next_tick = t + 0.1;
            // like robotd front_axle_mm: raw front reading + tof.front.y_mm; no-target (>= 4000) = None
            let front_axle = last_front.filter(|r| *r < 4000).map(|r| (r as f64 + front_y_mm).round() as u16);
            pending.extend(runner.on(t, In::FrontMm(front_axle)));
            // like robotd side_raw_mm: raw side readings (4000 = no target), the 180's room check
            pending.extend(runner.on(t, In::SideMm { left: last_side[0], right: last_side[1] }));
            // like robotd: telemetry heading (since the last ZeroHeading) at 10 Hz
            let mut tl = g5_protocol::Telemetry::default();
            brain.telemetry(&mut tl);
            if let Some(y) = tl.yaw_cdeg {
                pending.extend(runner.on(t, In::Yaw { deg: y as f32 / 100.0 }));
            }
            pending.extend(runner.on(t, In::Tick));
        }
        // ---- runner outputs ----
        for o in pending.drain(..) {
            match o {
                Out::SendLeg(c) => {
                    names.insert(c.id, c.name.clone());
                    // backing off from a standing bottle: earlier touches no longer spoil the next grab
                    if matches!(c.kind, g5_run::LegKind::Reverse { .. }) { world.bumps_at_open = world.bottle_bumps; }
                    brain.on_msg(now_us, &HostMsg::Leg(to_wire(&c)), &mut |m| msgs.push(m));
                }
                Out::AbortLeg => { brain.on_msg(now_us, &HostMsg::LegAbort, &mut |m| msgs.push(m)); }
                Out::StopAll => { brain.on_msg(now_us, &HostMsg::Stop, &mut |m| msgs.push(m)); }
                Out::GyroCalibrate { ms } => {
                    events.push(Event { t, what: format!("run: GyroCalibrate {ms} ms") });
                    brain.on_msg(now_us, &HostMsg::GyroCalibrate { ms }, &mut |m| msgs.push(m));
                }
                Out::ZeroHeading => { brain.on_msg(now_us, &HostMsg::ZeroHeading, &mut |m| msgs.push(m)); }
                Out::ArmPose { us, .. } => {
                    // the grab counts when the claw closes (gripper pulse past GRIP_CLOSED_US)
                    // judged at every open -> closed edge until the bottle is held: a missed bottle stays
                    // standing (the lift check sees it on the front ToF and the runner retries)
                    let closed = us[ARM_JOINTS - 1] >= crate::world::GRIP_CLOSED_US;
                    if closed && !grip_closed && !outcome.grabbed {
                        grab_tries += 1;
                        let (fwd, lat, hit) = world.grab_check();
                        outcome.bottle_reached = true;
                        outcome.grabbed = hit;
                        events.push(Event { t, what: format!("grab {grab_tries}: bottle centre {fwd:.0} mm ahead of axle, {lat:.0} mm right -> {}", if hit { "OK" } else { "MISS" }) });
                        grab = Some((fwd, lat));
                        if hit {
                            world.carry_bottle(); // lifted out of the ToF beam
                        }
                    }
                    if !closed && grip_closed { world.bumps_at_open = world.bottle_bumps; }
                    // [arm] deposit_at_finish: the jaws open on the held bottle in the runner's "deposit" step
                    if !closed && grip_closed && outcome.grabbed && !outcome.deposited && cur_leg.as_deref() == Some("deposit") {
                        outcome.deposited = true;
                        let sq = &world.maze.file.start;
                        let (x, y) = (world.pose.x, world.pose.y);
                        let inside = sq.holds(x, y, world.pose.th, cfg.nose_mm);
                        events.push(Event { t, what: format!("deposit: jaws open, bottle set down (robot at {x:.0}, {y:.0} mm, {:.1} mm/s; in the start square: {inside})", world.true_v_mm_s) });
                    }
                    grip_closed = closed;
                }
                Out::State(st) => {
                    if st.leg != cur_leg {
                        cur_leg = st.leg.clone();
                        if let Some(n) = &cur_leg {
                            step_names.push(n.clone());
                            cur_step = step_names.len() - 1;
                            if Some(n) == light_leg.as_ref() { world.trigger_light(); }
                        }
                    }
                    if st.state == RunState::Returning && !inbound_done { inbound_done = true; outcome.inbound_ok = leg_failures.is_empty(); }
                    red_wait = st.red_wait_s;
                }
                Out::Log { level, text } => events.push(Event { t, what: format!("{level:?}: {text}") }),
                Out::Finished { result } => {
                    events.push(Event { t, what: format!("run finished: {result:?}") });
                    finished = Some(result);
                }
            }
        }
        if finished.is_some() { break; }
        // ---- brain + physics ----
        let raw = world.sample();
        if raw.tof_mm[1].is_some() { last_front = raw.tof_mm[1]; }
        for (k, i) in [(0, 0), (1, 2)] {
            if raw.tof_mm[i].is_some() { last_side[k] = raw.tof_mm[i]; }
        }
        let s = Sample { t_us: raw.t_us, enc: raw.enc, tof_mm: raw.tof_mm, gyro_z_dps: raw.gyro_z_dps, link_ok: true, tof_new: raw.tof_new };
        let o = brain.tick(&s, &mut |d| msgs.push(d));
        world.step(o.duty, o.brake, dt / 2.0);
        world.step(o.duty, o.brake, dt / 2.0);
        if world.light_state() == WLight::Red && world.light_triggered_at().is_some() { red_mm += world.true_v_mm_s.abs() * dt; }
        if red_mm > crate::runner::RED_RUN_MM && !red_run {
            red_run = true;
            outcome.light_ok = false;
            events.push(Event { t: world.t, what: format!("RAN A RED LIGHT (moved {:.0} mm while red)", red_mm) });
        }
        for m in msgs.drain(..) {
            if let DevMsg::Log { level, text } = &m {
                events.push(Event { t: world.t, what: format!("esp32 {level:?}: {}", text.as_str()) });
            }
            if let DevMsg::LegDone { id, result, dist_mm, yaw_cdeg, ms } = m {
                let name = names.get(&id).cloned().unwrap_or_else(|| format!("#{id}"));
                legs.push(LegLog { name: name.clone(), id, result: format!("{result:?}"), dist_mm, yaw_deg: yaw_cdeg as f64 / 100.0, ms, t_end: world.t, end: [world.pose.x, world.pose.y, wrap_deg(world.pose.th.to_degrees())] });
                if name.starts_with("approach") {
                    let (f, l) = world.bottle_rel();
                    events.push(Event { t: world.t, what: format!("truth after {name}: bottle centre {f:.0} mm ahead, {l:.1} mm right of the axle line; bumps {}", world.bottle_bumps) });
                }
                let planned_max = drive_in && result == g5_protocol::LegResult::MaxDistance && (name == "drive_in" || name == "approach");
                if result != g5_protocol::LegResult::Done && result != g5_protocol::LegResult::Aborted && !planned_max {
                    leg_failures.push(format!("{name}: {result:?}"));
                }
                pending.extend(runner.on(world.t, In::LegDone { id, result: result_of(result), dist_mm, yaw_deg: yaw_cdeg as f32 / 100.0, ms }));
            }
        }
        if world.t - last_traj >= 0.05 {
            last_traj = world.t;
            traj.push([world.t, world.pose.x, world.pose.y, cur_step as f64, world.pose.th]);
        }
    }
    let sq = &world.maze.file.start;
    outcome.in_start_zone = sq.holds(world.pose.x, world.pose.y, world.pose.th, cfg.nose_mm);
    outcome.finished = matches!(finished, Some(RunResult::Done));
    if finished.is_none() { events.push(Event { t: world.t, what: format!("sim time limit {:.0} s reached (leg {:?})", cfg.max_s, cur_leg) }); }
    outcome.returned = outcome.finished;
    outcome.success = outcome.finished && outcome.light_ok && outcome.grabbed && outcome.in_start_zone && world.wall_touches() == 0;
    let time_s = world.t - t_start;
    let scored = time_s - red_wait;
    let mut score = 100.0 - 5.0 * world.wall_touches() as f64;
    if red_run { score -= 10.0; }
    if !outcome.grabbed { score -= 20.0; }
    if scored > 180.0 { score -= 0.2 * (scored - 180.0); }
    if !outcome.finished { leg_failures.push(format!("run: {:?}", finished)); }
    Ok(Report {
        seed, brain: format!("{}+g5-run", brain.name()), perturb, outcome,
        wall_touches: world.wall_touches(), bottle_bumps: world.bottle_bumps, touches: world.touches.clone(),
        red_light_run: red_run, red_moved_mm: red_mm, red_wait_s: red_wait, time_s, scored_time_s: scored, score_est: score,
        leg_failures, grab_fwd_mm: grab.map(|g| g.0), grab_lat_mm: grab.map(|g| g.1),
        final_pose: [world.pose.x, world.pose.y, wrap_deg(world.pose.th.to_degrees())],
        legs, events, traj, step_names,
    })
}
