//! The "true" world: robot physics, sensors with errors, traffic light, bottle, collisions.
//! The brain (g5-motion Device or the fallback) never sees these numbers; it only gets raw
//! encoder counts, raw ToF readings and the raw gyro rate, like on the robot.
use crate::geom::{ray_circle, ray_seg, v2, wrap_deg, Pose, Poly, V2};
use crate::maze::Maze;
use rand::rngs::SmallRng;
use rand::{Rng, SeedableRng};
use serde::{Deserialize, Serialize};

/// What the robot really is. Defaults = nominal values (protocol Param defaults, CAD rc5).
/// Perturbations (sim/perturb.toml) change these; the brain keeps believing the nominal ones.
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(default)]
pub struct Truth {
    pub wheel_d_mm: [f64; 2],
    pub track_mm: f64,
    pub cpr: [f64; 2],
    /// raw duty sign that drives each wheel forward (matches Param defaults: left +1, right -1)
    pub motor_sign: [f64; 2],
    pub enc_sign: [f64; 2],
    /// duty -> ground speed for the nominal 69.85 mm wheel: v = (|d| - ks) / kv  [m/s]
    pub ks: [f64; 2],
    pub kv: [f64; 2],
    /// first-order motor lag (s) and the faster lag while braking
    pub motor_tau_s: f64,
    pub brake_tau_s: f64,
    /// multiplicative ground-speed noise per wheel (1 sigma), and in-place turn scrub (0..1)
    pub slip_sigma: f64,
    pub turn_scrub: f64,
    // gyro (z): measured = sign * scale * cos(tilt) * true_rate + bias + noise   [deg/s]
    pub gyro_bias_dps: f64,
    pub gyro_scale: f64,
    pub gyro_noise_dps: f64,
    pub gyro_sign: f64,
    /// IMU board roll (about robot +Y... see accel_mg) and pitch vs the robot; scale the z rate by cos*cos
    pub imu_roll_deg: f64,
    pub imu_pitch_deg: f64,
    /// IMU mount yaw: no effect on the z rate; rotates the accelerometer x/y axes
    pub imu_mount_yaw_deg: f64,
    /// accelerometer noise, milli-g (1 sigma)
    pub accel_noise_mg: f64,
    // ToF [left, front, right]: pose in body frame (x right, y forward, yaw CCW+ from +Y)
    pub tof_x_mm: [f64; 3],
    pub tof_y_mm: [f64; 3],
    pub tof_yaw_deg: [f64; 3],
    /// raw = (d - offset) / scale + noise  (so the device's scale*raw+offset is right only when its params match)
    pub tof_offset_mm: [f64; 3],
    pub tof_scale: [f64; 3],
    pub tof_noise_mm: f64,
    pub tof_noise_rel: f64,
    pub tof_dropout: f64,
    pub tof_cone_deg: f64,
    pub tof_rays: usize,
    pub tof_max_mm: f64,
    pub tof_rate_hz: f64,
    // camera: body pose, horizontal FOV, bearing noise, miss probability
    /// camera lens pose in the robot frame (true values; Truth::apply_robot copies robot.toml [camera])
    pub cam_x_mm: f64,
    pub cam_y_mm: f64,
    pub cam_yaw_deg: f64,
    /// error of the real camera yaw vs robot.toml camera.yaw_deg (deg, + = looks left; perturb cam_yaw_err_deg)
    pub cam_yaw_err_deg: f64,
    /// vision range error: the fake camera's dist_mm is the true range x this (1 = right; 0.5 =
    /// half, like the 2026-11-26 box that covered stand + bottle and read ~1/3 of the range)
    pub cam_range_scale: f64,
    /// Claw: where the closed claw holds the bottle centre (mm ahead of the axle, on the centre line)
    /// and how far off the bottle centre may be for a grab to count. 253 = arm waist y 108 + reach 145
    /// (CAD rc5 grader). Tolerances +-20 mm: conservative est (open jaw ~105 mm vs a 65 mm bottle gives
    /// ~+-20 mm side play; the forward play is unknown). Measure on robot day (claw P-bottle).
    pub claw_y_mm: f64,
    /// mm right of the centre line where the claw holds the bottle (arm_model.json bottle.xy[0])
    pub claw_x_mm: f64,
    pub claw_tol_fwd_mm: f64,
    pub claw_tol_lat_mm: f64,
    /// Raised bottle: radius (mm) of the stand under it, 0 = bottle on the floor. The stand is
    /// what the front ToF (z ~75) and the robot's body meet: the bottle sits above the beam.
    /// apply_robot copies robot.toml bottle.stand_radius_mm when bottle.stand_height_mm > 0.
    pub stand_r_mm: f64,
    /// true: any bottle touch in the run makes every later grab a miss (knocked over). false
    /// (default): only touches since the claw last opened count, because the sim keeps a touched
    /// bottle standing where it was (lift check + retry can still pick it up)
    pub bump_strict: bool,
    pub cam_hfov_deg: f64,
    pub cam_bearing_noise_deg: f64,
    pub cam_miss: f64,
    pub cam_bottle_range_mm: f64,
    /// traffic light: red for this long once the robot reaches the light leg, then green
    pub light_red_s: f64,
    /// footprint polygon (body frame, mm). rc5 est: width 287 wheel-to-wheel, tail y -110,
    /// nose rounded to the 220 mm swept radius (arm tucked).
    pub footprint: Vec<[f64; 2]>,
    /// Raised bottle: stand height (mm). The stand stays where it was after the grab (a solid for
    /// the body and the ToFs) and the carried bottle hits it only when it hangs below this.
    /// apply_robot copies bottle.stand_height_mm.
    pub stand_h_mm: f64,
    /// Carried bottle + claw in plan view while the bottle is held: circles [x, y, r] in the body
    /// frame (mm). armgeo bottle_carry (2026-11-26): bottle centre (6, 255) r 20, claw tip (6, 294)
    /// r 28 (capsule radius) -> 275 / 322 mm from the axle.
    pub carry_circles: Vec<[f64; 3]>,
    /// mm, lowest point of the carried bottle + claw (armgeo bottle_carry: 313). The carried
    /// circles hit a wall only when this is below wall_h_mm (else they pass over it).
    /// apply_robot copies robot.toml turn180.carry_low_z_mm / turn180.wall_height_mm.
    pub carry_low_z_mm: f64,
    pub wall_h_mm: f64,
}

impl Default for Truth {
    fn default() -> Self {
        Truth {
            wheel_d_mm: [69.85, 69.85],
            track_mm: 264.0,
            cpr: [560.0, 560.0],
            motor_sign: [1.0, -1.0],
            enc_sign: [1.0, -1.0],
            ks: [0.12, 0.12],
            kv: [1.3, 1.3],
            motor_tau_s: 0.08,
            brake_tau_s: 0.03,
            slip_sigma: 0.01,
            turn_scrub: 0.0,
            gyro_bias_dps: 0.0,
            gyro_scale: 1.0,
            gyro_noise_dps: 0.05,
            gyro_sign: 1.0,
            imu_roll_deg: 0.0,
            imu_pitch_deg: 0.0,
            imu_mount_yaw_deg: 0.0,
            accel_noise_mg: 3.0,
            tof_x_mm: [-100.0, 0.0, 100.0],
            tof_y_mm: [60.0, 211.8, 60.0],
            tof_yaw_deg: [90.0, 0.0, -90.0],
            tof_offset_mm: [0.0; 3],
            tof_scale: [1.0; 3],
            tof_noise_mm: 2.0,
            tof_noise_rel: 0.01,
            tof_dropout: 0.02,
            tof_cone_deg: 18.0,
            tof_rays: 5,
            tof_max_mm: 1300.0,
            tof_rate_hz: 50.0,
            cam_x_mm: 80.0,
            cam_y_mm: 102.0,
            cam_yaw_deg: 0.0,
            cam_yaw_err_deg: 0.0,
            cam_range_scale: 1.0,
            claw_y_mm: 253.0,
            claw_x_mm: 0.0,
            claw_tol_fwd_mm: 20.0,
            claw_tol_lat_mm: 20.0,
            stand_r_mm: 0.0,
            bump_strict: false,
            cam_hfov_deg: 66.0,
            cam_bearing_noise_deg: 1.5,
            cam_miss: 0.2,
            cam_bottle_range_mm: 2500.0,
            light_red_s: 8.0,
            footprint: vec![
                [-143.5, -110.0], [143.5, -110.0], [143.5, 120.0], [90.0, 200.0],
                [40.0, 215.0], [-40.0, 215.0], [-90.0, 200.0], [-143.5, 120.0],
            ],
            stand_h_mm: 0.0,
            carry_circles: vec![[6.0, 255.0, 20.0], [6.0, 294.0, 28.0]],
            carry_low_z_mm: 313.0,
            wall_h_mm: 250.0,
        }
    }
}

/// Raw sensor sample for the brain (same shape as g5-motion's Sample).
#[derive(Clone, Copy, Debug, Default)]
pub struct RawSample {
    pub t_us: u64,
    pub enc: [i32; 2],
    pub tof_mm: [Option<u16>; 3],
    pub gyro_z_dps: Option<f32>,
    /// true = fresh ToF reading this sample (the ToF runs at tof_rate_hz, slower than the 100 Hz loop)
    pub tof_new: [bool; 3],
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
#[serde(rename_all = "lowercase")]
pub enum LightState { Red, Green }

#[derive(Clone, Debug, Serialize)]
pub struct Touch { pub t: f64, pub x: f64, pub y: f64, pub what: String }

/// Raw ToF value the sim reports when nothing is in range (see World::sample).
pub const NO_TARGET_MM: u16 = 4000;

/// Gripper pulse (us) above which the claw counts as closed. Gripper range 500 open .. 1250 fully
/// closed (the team 2026-11-25); the drive-in grab closes to [arm] grip_us (950 for the light bottle);
/// The team's balanced driving pose holds 775 with no bottle. 850 sits between. (Was 1300 for the old
/// 944/1778 degree poses: a 950 close never counted.)
pub const GRIP_CLOSED_US: u16 = 850;

impl Truth {
    /// Copy what the robot really looks like from robot.toml where the sim has no better source:
    /// the camera pose and field of view ([camera] x_mm, y_mm, yaw_deg, hfov_deg).
    pub fn apply_robot(&mut self, robot: &std::collections::BTreeMap<String, f64>) {
        let g = |k: &str| robot.get(k).copied();
        if let Some(v) = g("camera.x_mm") { self.cam_x_mm = v; }
        if let Some(v) = g("camera.y_mm") { self.cam_y_mm = v; }
        if let Some(v) = g("camera.yaw_deg") { self.cam_yaw_deg = v; }
        if let Some(v) = g("camera.hfov_deg") { self.cam_hfov_deg = v; }
        let stand_h = g("bottle.stand_height_mm").or(g("bottle.stand_mm")).unwrap_or(0.0);
        if stand_h > 0.0 {
            if let Some(v) = g("bottle.stand_radius_mm").or(g("bottle.stand_face_mm")) { self.stand_r_mm = v; }
            self.stand_h_mm = stand_h;
        }
        if let Some(v) = g("turn180.carry_low_z_mm") { self.carry_low_z_mm = v; }
        if let Some(v) = g("turn180.wall_height_mm") { self.wall_h_mm = v; }
    }

    /// Mode A (the brain believes robot.toml): copy what was measured on the robot into the truth.
    /// Not for the TCP device (its host pushes whatever params it likes; device_tcp tests use the
    /// protocol defaults).
    pub fn apply_measured(&mut self, robot: &std::collections::BTreeMap<String, f64>) {
        let g = |k: &str| robot.get(k).copied();
        // measured on the robot (robot day 2026-11-24, P1/P3/P4/P7/P8): the true robot is that, times
        // whatever perturb drew relative to the defaults (signs are copied as they are). Without this
        // the robot.toml signs (motor R +1, encoder L -1 after the L/R pin swap) drove the sim's wheels
        // backwards and every run stalled at in1.
        let d = Truth::default();
        if let Some(v) = g("drive.motor_sign_left") { self.motor_sign[0] = v; }
        if let Some(v) = g("drive.motor_sign_right") { self.motor_sign[1] = v; }
        if let Some(v) = g("drive.encoder_sign_left") { self.enc_sign[0] = v; }
        if let Some(v) = g("drive.encoder_sign_right") { self.enc_sign[1] = v; }
        if let Some(v) = g("drive.wheel_diameter_left_mm") { self.wheel_d_mm[0] *= v / d.wheel_d_mm[0]; }
        if let Some(v) = g("drive.wheel_diameter_right_mm") { self.wheel_d_mm[1] *= v / d.wheel_d_mm[1]; }
        if let Some(v) = g("drive.track_width_mm") { self.track_mm *= v / d.track_mm; }
        // core: robot rate = (raw - bias) * imu.gyro_scale / cos tilt, so the raw gyro reads 1/scale
        if let Some(v) = g("imu.gyro_scale").filter(|v| *v > 0.0) { self.gyro_scale /= v; }
        if let Some(v) = g("imu.gyro_bias_dps") { self.gyro_bias_dps += v; }
        if let Some(v) = g("imu.mount_roll_deg") { self.imu_roll_deg += v; }
        if let Some(v) = g("imu.mount_pitch_deg") { self.imu_pitch_deg += v; }
    }
}
/// ToF value older than this reads as None (safety.sensor_timeout_ms default)
pub const TOF_STALE_S: f64 = 0.15;

fn gauss(rng: &mut SmallRng) -> f64 {
    // Box-Muller
    let u1: f64 = rng.gen::<f64>().max(1e-12);
    let u2: f64 = rng.gen();
    (-2.0 * u1.ln()).sqrt() * (2.0 * std::f64::consts::PI * u2).cos()
}

pub struct World {
    pub maze: Maze,
    pub truth: Truth,
    pub pose: Pose,
    pub t: f64,
    /// wheel ground speed mm/s [l, r] (before slip)
    wheel_v: [f64; 2],
    enc_acc: [f64; 2],
    tof_last: [Option<u16>; 3],
    tof_fresh_t: [f64; 3],
    tof_next_t: f64,
    rng: SmallRng,
    foot: Poly,
    in_contact: bool,
    contact_free_s: f64,
    pub touches: Vec<Touch>,
    pub bottle_bumps: u32,
    /// bottle_bumps when the claw last opened (see Truth::bump_strict)
    pub bumps_at_open: u32,
    pub bottle_pos: V2,
    /// Raised bottle's stand after the grab (it stays standing; None = no stand or not lifted yet).
    pub stand_pos: Option<V2>,
    /// The bottle is held (carry_bottle): the carried circles count in hit().
    pub carrying: bool,
    /// s the carried bottle/claw spent over a wall in plan view (passing above it: low z >= wall
    /// height). Report only; a hit below the wall top is a touch.
    pub carry_overhang_s: f64,
    light_trigger_t: Option<f64>,
    /// true yaw rate deg/s (last step), for reports
    pub true_rate_dps: f64,
    pub true_v_mm_s: f64,
    /// forward acceleration of the robot (mm/s^2), last step
    pub true_acc_mm_s2: f64,
    pub last_duty: [i16; 2],
}

impl World {
    pub fn new(maze: Maze, truth: Truth, seed: u64) -> World {
        let s = &maze.file.start;
        let pose = Pose { x: s.x, y: s.y, th: s.heading_deg.to_radians() };
        let foot = Poly { pts: truth.footprint.iter().map(|p| v2(p[0], p[1])).collect() };
        let bottle_pos = maze.bottle_c();
        World {
            maze, truth, pose, t: 0.0, wheel_v: [0.0; 2], enc_acc: [0.0; 2], tof_last: [None; 3], tof_fresh_t: [0.0; 3], tof_next_t: 0.0,
            rng: SmallRng::seed_from_u64(seed ^ 0x9e37_79b9_7f4a_7c15), foot, in_contact: false, contact_free_s: 10.0,
            touches: Vec::new(), bottle_bumps: 0, bumps_at_open: 0, bottle_pos, stand_pos: None, carrying: false, carry_overhang_s: 0.0, light_trigger_t: None, true_rate_dps: 0.0, true_v_mm_s: 0.0, true_acc_mm_s2: 0.0,
            last_duty: [0; 2],
        }
    }

    pub fn footprint_world(&self, p: &Pose) -> Poly {
        Poly { pts: self.foot.pts.iter().map(|b| p.to_world(*b)).collect() }
    }

    /// What the footprint at pose p overlaps: Some(id) of the first solid / "bottle".
    pub fn hit(&self, p: &Pose) -> Option<String> {
        let f = self.footprint_world(p);
        for s in &self.maze.solids {
            if f.overlaps(&s.poly) {
                return Some(s.id.clone());
            }
        }
        if f.overlaps_circle(self.bottle_pos, self.bottle_hit_r()) {
            return Some("bottle".into());
        }
        if let Some(sp) = self.stand_pos {
            if f.overlaps_circle(sp, self.truth.stand_r_mm) {
                return Some("stand".into());
            }
        }
        if self.carrying {
            let t = &self.truth;
            for (c, r) in self.carry_world(p) {
                if t.carry_low_z_mm < t.wall_h_mm {
                    if let Some(s) = self.maze.solids.iter().find(|s| s.poly.overlaps_circle(c, r)) {
                        return Some(format!("carried bottle vs {}", s.id));
                    }
                }
                if let Some(sp) = self.stand_pos {
                    if t.carry_low_z_mm < t.stand_h_mm && c.sub(sp).len() < r + t.stand_r_mm {
                        return Some("carried bottle vs stand".into());
                    }
                }
            }
        }
        None
    }

    /// The carried circles (world centre, radius) at pose p.
    pub fn carry_world(&self, p: &Pose) -> Vec<(V2, f64)> {
        self.truth.carry_circles.iter().map(|c| (p.to_world(v2(c[0], c[1])), c[2])).collect()
    }

    /// Carried bottle/claw over a wall in plan view at pose p (whatever its height).
    pub fn carry_over_wall(&self, p: &Pose) -> bool {
        self.carrying && self.carry_world(p).iter().any(|(c, r)| self.maze.solids.iter().any(|s| s.poly.overlaps_circle(*c, *r)))
    }

    /// Advance physics by dt with raw duties (-10000..10000, before motor signs) and brake flag.
    pub fn step(&mut self, duty_raw: [i16; 2], brake: bool, dt: f64) {
        self.last_duty = duty_raw;
        let tr = &self.truth;
        for i in 0..2 {
            let d = (tr.motor_sign[i] * duty_raw[i] as f64 / 10000.0).clamp(-1.0, 1.0);
            let v_ss_nominal = d.signum() * ((d.abs() - tr.ks[i]).max(0.0) / tr.kv[i]) * 1000.0; // mm/s, nominal wheel
            let v_ss = v_ss_nominal * tr.wheel_d_mm[i] / 69.85;
            let tau = if brake || d == 0.0 { tr.brake_tau_s } else { tr.motor_tau_s };
            self.wheel_v[i] += (v_ss - self.wheel_v[i]) * (dt / tau).min(1.0);
        }
        let ground = self.wheel_v;
        // encoders count wheel rotation (true diameter), regardless of slip
        for i in 0..2 {
            let rev = self.wheel_v[i] * dt / (std::f64::consts::PI * tr.wheel_d_mm[i]);
            self.enc_acc[i] += tr.enc_sign[i] * rev * tr.cpr[i];
        }
        let slip = tr.slip_sigma;
        let mut g = ground;
        for gi in &mut g {
            *gi *= 1.0 + slip * gauss(&mut self.rng);
        }
        let mut v = (g[0] + g[1]) / 2.0;
        let mut w = (g[1] - g[0]) / tr.track_mm; // rad/s CCW
        if g[0] * g[1] < 0.0 {
            w *= 1.0 - tr.turn_scrub;
        }
        // try the full move, then rotation only, then translation only
        let p0 = self.pose;
        let full = Pose { x: p0.x + v * dt * p0.th.cos(), y: p0.y + v * dt * p0.th.sin(), th: p0.th + w * dt };
        let rot = Pose { x: p0.x, y: p0.y, th: p0.th + w * dt };
        let tra = Pose { x: full.x, y: full.y, th: p0.th };
        let mut blocked = None;
        let mut next = full;
        if let Some(id) = self.hit(&full) {
            blocked = Some(id);
            if v.abs() > 1e-6 && self.hit(&rot).is_none() {
                next = rot;
                v = 0.0;
            } else if w.abs() > 1e-9 && self.hit(&tra).is_none() {
                next = tra;
                w = 0.0;
            } else {
                next = p0;
                v = 0.0;
                w = 0.0;
            }
        }
        self.pose = next;
        if self.carry_over_wall(&next) {
            self.carry_overhang_s += dt;
        }
        self.true_rate_dps = w.to_degrees();
        self.true_acc_mm_s2 = (v - self.true_v_mm_s) / dt;
        self.true_v_mm_s = v;
        self.t += dt;
        match blocked {
            Some(id) => {
                if !self.in_contact && self.contact_free_s > 0.3 {
                    if id == "bottle" {
                        self.bottle_bumps += 1;
                    }
                    self.touches.push(Touch { t: self.t, x: p0.x, y: p0.y, what: id });
                }
                self.in_contact = true;
                self.contact_free_s = 0.0;
            }
            None => {
                self.in_contact = false;
                self.contact_free_s += dt;
            }
        }
    }

    /// Wall touches only (bottle bumps are counted separately).
    pub fn wall_touches(&self) -> usize {
        self.touches.iter().filter(|t| t.what != "bottle").count()
    }

    fn cast(&self, o: V2, ang: f64) -> f64 {
        let d = V2::from_angle(ang);
        let mut best = f64::INFINITY;
        for s in &self.maze.solids {
            for (a, b) in s.poly.edges() {
                if let Some(t) = ray_seg(o, d, a, b) {
                    best = best.min(t);
                }
            }
        }
        if let Some(t) = ray_circle(o, d, self.bottle_pos, self.bottle_hit_r()) {
            best = best.min(t);
        }
        if let Some(t) = self.stand_pos.and_then(|sp| ray_circle(o, d, sp, self.truth.stand_r_mm)) {
            best = best.min(t);
        }
        best
    }

    /// Radius of what the body and the front ToF meet at the bottle: the stand when it is raised.
    pub fn bottle_hit_r(&self) -> f64 {
        if self.truth.stand_r_mm > 0.0 { self.truth.stand_r_mm } else { self.maze.bottle_r() }
    }

    /// True distance seen by ToF i (min over the cone rays), before sensor errors.
    pub fn tof_true(&self, i: usize) -> f64 {
        let tr = &self.truth;
        let o = self.pose.to_world(v2(tr.tof_x_mm[i], tr.tof_y_mm[i]));
        let n = tr.tof_rays.max(1);
        let half = tr.tof_cone_deg.to_radians() / 2.0;
        let mut best = f64::INFINITY;
        for k in 0..n {
            let off = if n == 1 { 0.0 } else { -half + 2.0 * half * k as f64 / (n - 1) as f64 };
            let ang = self.pose.world_angle(tr.tof_yaw_deg[i].to_radians() + off);
            best = best.min(self.cast(o, ang));
        }
        best
    }

    /// One raw sample at the current time (ToF refreshed at tof_rate_hz, held in between).
    pub fn sample(&mut self) -> RawSample {
        let mut tof_new = [false; 3];
        if self.t + 1e-9 >= self.tof_next_t {
            self.tof_next_t = self.t + 1.0 / self.truth.tof_rate_hz;
            for i in 0..3 {
                let d = self.tof_true(i);
                let tr = &self.truth;
                let drop = self.rng.gen::<f64>() < tr.tof_dropout;
                // g5-motion contract: None = read failed (I2C error / dropout); Some(r) beyond
                // wall.max_mm = "no target" (VL53L4CD range status error is passed on as a far value).
                if drop {
                    // a missed reading: the fw holds the last value and reports None once it is
                    // older than safety.sensor_timeout_ms (150 ms default)
                    if self.t - self.tof_fresh_t[i] > TOF_STALE_S {
                        self.tof_last[i] = None;
                    }
                    continue;
                }
                tof_new[i] = true;
                self.tof_fresh_t[i] = self.t;
                self.tof_last[i] = if !d.is_finite() || d > tr.tof_max_mm {
                    Some(NO_TARGET_MM)
                } else {
                    let noise = (tr.tof_noise_mm + tr.tof_noise_rel * d) * gauss(&mut self.rng);
                    let raw = (d - tr.tof_offset_mm[i]) / tr.tof_scale[i] + noise;
                    Some(raw.round().clamp(0.0, 4000.0) as u16)
                };
            }
        }
        let tr = &self.truth;
        let g = tr.gyro_sign * tr.gyro_scale * tr.imu_roll_deg.to_radians().cos() * tr.imu_pitch_deg.to_radians().cos() * self.true_rate_dps
            + tr.gyro_bias_dps
            + tr.gyro_noise_dps * gauss(&mut self.rng);
        let g = (g * 65.6).round() / 65.6; // BMI270 +-500 dps LSB
        RawSample {
            t_us: (self.t * 1e6).round() as u64,
            enc: [self.enc_acc[0].floor() as i32, self.enc_acc[1].floor() as i32],
            tof_mm: self.tof_last,
            gyro_z_dps: Some(g as f32),
            tof_new,
        }
    }

    /// Accelerometer in the IMU frame, milli-g (Telemetry.accel_mg): gravity (+1 g on z when level)
    /// tilted by the true mount roll/pitch, plus forward and centripetal acceleration rotated by the
    /// mount yaw. Robot frame: x right, y forward, z up. Roll = about y (x tips down), pitch = about x
    /// (nose up). Noise accel_noise_mg.
    pub fn accel_mg(&mut self) -> [i16; 3] {
        let tr = &self.truth;
        let g = 9806.65; // mm/s^2
        let (sr, cr) = tr.imu_roll_deg.to_radians().sin_cos();
        let (sp, cp) = tr.imu_pitch_deg.to_radians().sin_cos();
        // body-frame specific force (what an accelerometer reads), mg
        let fwd = self.true_acc_mm_s2 / g * 1000.0;
        let lat = -(self.true_v_mm_s * self.true_rate_dps.to_radians()) / g * 1000.0; // centripetal, + = right
        let (bx, by, bz) = (lat, fwd, 1000.0);
        // tilt: rotate about y by roll, then about x by pitch (small-angle exact enough)
        let x1 = bx * cr - bz * sr;
        let z1 = bx * sr + bz * cr;
        let y2 = by * cp + z1 * sp;
        let z2 = -by * sp + z1 * cp;
        let (sy, cy) = tr.imu_mount_yaw_deg.to_radians().sin_cos();
        let xi = x1 * cy + y2 * sy;
        let yi = -x1 * sy + y2 * cy;
        let n = tr.accel_noise_mg;
        let mut r = [xi, yi, z2];
        for v in &mut r {
            *v += n * gauss(&mut self.rng);
        }
        [r[0].round() as i16, r[1].round() as i16, r[2].round() as i16]
    }

    // ---- traffic light ----
    pub fn trigger_light(&mut self) {
        if self.light_trigger_t.is_none() {
            self.light_trigger_t = Some(self.t);
        }
    }
    pub fn light_state(&self) -> LightState {
        match self.light_trigger_t {
            Some(t0) if self.t < t0 + self.truth.light_red_s => LightState::Red,
            _ => LightState::Green,
        }
    }
    pub fn light_triggered_at(&self) -> Option<f64> { self.light_trigger_t }

    fn cam(&self) -> (V2, f64) {
        (self.pose.to_world(v2(self.truth.cam_x_mm, self.truth.cam_y_mm)), self.pose.world_angle((self.truth.cam_yaw_deg + self.truth.cam_yaw_err_deg).to_radians()))
    }

    /// Bearing (deg, + = left) from the camera to p, if inside the FOV and not hidden by a wall.
    fn visible(&self, p: V2, range: f64, slack: f64) -> Option<f64> {
        let (c, a) = self.cam();
        let d = p.sub(c);
        let dist = d.len();
        if dist > range {
            return None;
        }
        let b = wrap_deg(d.y.atan2(d.x).to_degrees() - a.to_degrees());
        if b.abs() > self.truth.cam_hfov_deg / 2.0 {
            return None;
        }
        // line of sight vs walls (not the bottle itself)
        let dir = d.unit();
        for s in &self.maze.solids {
            for (e0, e1) in s.poly.edges() {
                if let Some(t) = ray_seg(c, dir, e0, e1) {
                    if t < dist - slack {
                        return None;
                    }
                }
            }
        }
        Some(b)
    }

    /// Fake light detector: Some(state) when the light is in view, None when missed / out of view.
    pub fn detect_light(&mut self) -> Option<LightState> {
        let l = &self.maze.file.light;
        let lp = v2(l.x, l.y);
        let (c, _) = self.cam();
        // robot must be in front of the light
        let to_cam = c.sub(lp);
        let facing = V2::from_angle(l.facing_deg.to_radians());
        let ang = to_cam.unit().dot(facing).clamp(-1.0, 1.0).acos().to_degrees();
        if ang > l.visible_half_angle_deg {
            return None;
        }
        self.visible(lp, l.visible_range_mm, 60.0)?;
        if self.rng.gen::<f64>() < self.truth.cam_miss {
            return None;
        }
        Some(self.light_state())
    }

    /// Fake bottle detector: bearing (deg, + = left) with noise, or None.
    pub fn detect_bottle(&mut self) -> Option<f64> {
        let b = self.visible(self.bottle_pos, self.truth.cam_bottle_range_mm, self.maze.bottle_r() + 5.0)?;
        if self.rng.gen::<f64>() < self.truth.cam_miss {
            return None;
        }
        Some(b + self.truth.cam_bearing_noise_deg * gauss(&mut self.rng))
    }

/// Camera lens position (world) and optical axis angle (world, rad).
    pub fn cam_pose(&self) -> (V2, f64) {
        self.cam()
    }

/// Camera-to-bottle distance as vision would estimate it from the box size (+-10 % gaussian, est).
    pub fn bottle_cam_dist(&mut self) -> f64 {
        let d = self.bottle_pos.sub(self.cam().0).len();
        d * self.truth.cam_range_scale * (1.0 + 0.1 * gauss(&mut self.rng))
    }

    /// Bottle centre relative to the axle midpoint: (mm ahead, mm to the right).
    pub fn bottle_rel(&self) -> (f64, f64) {
        let rel = self.bottle_pos.sub(v2(self.pose.x, self.pose.y));
        let (s, c) = self.pose.th.sin_cos();
        (rel.x * c + rel.y * s, rel.x * s - rel.y * c)
    }

/// Would the closing claw hold the bottle now? (mm ahead, mm right, hit). A bottle that was touched
    /// before counts as knocked (miss).
    pub fn grab_check(&self) -> (f64, f64, bool) {
        let (fwd, lat) = self.bottle_rel();
        let t = &self.truth;
        let bumps = if t.bump_strict { self.bottle_bumps } else { self.bottle_bumps - self.bumps_at_open };
        let hit = (fwd - t.claw_y_mm).abs() < t.claw_tol_fwd_mm && (lat - t.claw_x_mm).abs() < t.claw_tol_lat_mm && bumps == 0;
        (fwd, lat, hit)
    }

    /// The claw lifted the bottle: it leaves the floor (no more collisions or detections).
    /// A raised bottle's stand stays where it was (body + ToF solid).
    pub fn carry_bottle(&mut self) {
        if self.truth.stand_r_mm > 0.0 {
            self.stand_pos = Some(self.bottle_pos);
        }
        self.bottle_pos = v2(-1.0e6, -1.0e6);
        self.carrying = true;
    }

    /// Where the gripper would close (body (0, 108 + 145) = arm waist + reach, rc5 grader).
    pub fn grasp_point(&self) -> V2 {
        self.pose.to_world(v2(0.0, 253.0))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn maze() -> Maze {
        Maze::load(&std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../config/maze.toml")).unwrap()
    }
    #[test]
    fn start_pose_is_free_and_sensors_see_walls() {
        let mut w = World::new(maze(), Truth { tof_dropout: 0.0, tof_noise_mm: 0.0, tof_noise_rel: 0.0, ..Truth::default() }, 1);
        assert!(w.hit(&w.pose).is_none(), "start pose overlaps {:?}", w.hit(&w.pose));
        let s = w.sample();
        // facing north at x=216: left wall face x=0 -> left sensor at x=116 reads ~116
        let l = s.tof_mm[0].unwrap() as f64;
        assert!((l - 116.0).abs() < 5.0, "left {l}");
        // right: wall x190 face at 490, sensor at 316 -> ~174
        let r = s.tof_mm[2].unwrap() as f64;
        assert!((r - 174.0).abs() < 5.0, "right {r}");
    }
    #[test]
    fn straight_duty_moves_forward_and_counts() {
        let mut w = World::new(maze(), Truth { slip_sigma: 0.0, ..Truth::default() }, 1);
        for _ in 0..100 {
            w.step([3000, -3000], false, 0.01); // right motor sign -1
        }
        let s = w.sample();
        assert!(w.pose.y > 188.0 + 100.0, "y {}", w.pose.y);
        assert!((w.pose.x - 216.0).abs() < 1.0);
        assert!(s.enc[0] > 0 && s.enc[1] < 0, "{:?}", s.enc);
    }
    #[test]
    fn accel_reads_gravity_and_tilt() {
        let mut w = World::new(maze(), Truth { accel_noise_mg: 0.0, ..Truth::default() }, 1);
        assert_eq!(w.accel_mg(), [0, 0, 1000]);
        w.truth.imu_pitch_deg = 10.0;
        let a = w.accel_mg();
        assert!((a[1] as f64 - 173.6).abs() < 1.0 && (a[2] as f64 - 984.8).abs() < 1.0, "{a:?}");
    }
    #[test]
    fn wall_blocks_and_counts_one_touch() {
        let mut w = World::new(maze(), Truth { slip_sigma: 0.0, ..Truth::default() }, 1);
        w.pose.th = std::f64::consts::PI; // face west, wall at x=0, robot nose 215 ahead
        for _ in 0..300 {
            w.step([3000, -3000], false, 0.01);
        }
        assert!(w.pose.x > 0.0);
        assert_eq!(w.wall_touches(), 1);
    }

    /// Spin in place (CW when cw) until it has turned 180 deg or 15 s passed.
    fn spin_180(w: &mut World, cw: bool) {
        let th0 = w.pose.th;
        let d = if cw { [3000, 3000] } else { [-3000, -3000] };
        for _ in 0..1500 {
            if (w.pose.th - th0).abs() >= std::f64::consts::PI {
                break;
            }
            w.step(d, false, 0.01);
        }
        w.step([0, 0], true, 0.01);
    }

    /// End hallway (north_inner face y 1753, outer north face 2335), robot facing west, 250 mm
    /// from the north wall: a right (CW) 180 swings the nose (219) and the carried bottle (275)
    /// over the north side. Bottle above the walls (armgeo 313 > 250): passes over, no touch;
    /// held lower than the wall top: the carried bottle hits the wall.
    #[test]
    fn carried_bottle_sweeps_over_walls_only_when_high() {
        for (low_z, touch) in [(313.0, false), (200.0, true)] {
            let tr = Truth { slip_sigma: 0.0, carry_low_z_mm: low_z, ..Truth::default() };
            let mut w = World::new(maze(), tr, 1);
            w.pose = Pose { x: 736.0, y: 2085.0, th: std::f64::consts::PI };
            w.carry_bottle();
            assert!(w.hit(&w.pose).is_none());
            spin_180(&mut w, true);
            let hit: Vec<_> = w.touches.iter().map(|t| t.what.clone()).collect();
            if touch {
                assert_eq!(hit, vec!["carried bottle vs outer_north".to_string()], "low z {low_z}");
            } else {
                assert!(hit.is_empty(), "low z {low_z}: {hit:?}");
                assert!((w.pose.th.abs() - 0.0).abs() < 0.2, "turned to {}", w.pose.th);
                assert!(w.carry_overhang_s > 0.2, "overhang {}", w.carry_overhang_s);
            }
        }
    }

    /// The body alone: 208 mm room north (maze.toml bottle line y 2127) is under the nose's
    /// 219 mm swept radius: a right 180 touches, a left one (nose sweeps the 374 mm south side,
    /// the 181 mm tail the north) does not.
    #[test]
    fn end_hallway_180_direction_matters_for_the_body() {
        for (cw, touch) in [(true, true), (false, false)] {
            let mut w = World::new(maze(), Truth { slip_sigma: 0.0, ..Truth::default() }, 1);
            w.pose = Pose { x: 736.0, y: 2127.0, th: std::f64::consts::PI };
            spin_180(&mut w, cw);
            assert_eq!(w.wall_touches() > 0, touch, "cw {cw}: {:?}", w.touches);
        }
    }

    /// A raised bottle's stand stays after the grab: the body and the front ToF still meet it.
    #[test]
    fn stand_stays_after_the_grab() {
        let tr = Truth { tof_dropout: 0.0, tof_noise_mm: 0.0, tof_noise_rel: 0.0, stand_r_mm: 52.0, stand_h_mm: 213.0, ..Truth::default() };
        let mut w = World::new(maze(), tr, 1);
        let b = w.maze.bottle_c();
        w.pose = Pose { x: b.x + 52.0 + 211.8 + 150.0, y: b.y, th: std::f64::consts::PI };
        w.carry_bottle();
        assert_eq!(w.stand_pos, Some(b));
        assert!((w.tof_true(1) - 150.0).abs() < 2.0, "front {}", w.tof_true(1));
        w.pose.x = b.x + 52.0 + 200.0;
        assert_eq!(w.hit(&w.pose).as_deref(), Some("stand"));
    }
}
