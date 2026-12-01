//! The robot.toml sections g5-run reads: `[run]`, `[bottle]`, `[arm]` (+ `[arm.poses]`), and
//! `[colour]` (checked here so a bad value refuses a run start like the others; used by robotd).
//! Every other section and key is ignored; a missing key takes the default below
//! (the nominal values of config/robot.toml, 2026-11-24). Numbers may be written as
//! integers or floats.

use serde::Deserialize;

use crate::Error;
use crate::arm::{ArmConfig, ArmModel};

/// `[run]`: run rules.
#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(default)]
pub struct RunCfg {
    /// s, whole-run limit; red-light wait is excluded.
    pub max_run_s: f64,
    /// ms, a light reading older than this is stale (unknown).
    pub light_fresh_ms: f64,
    /// s to wait at the light leg with no fresh reading before `go_if_light_unknown` applies.
    pub light_unknown_wait_s: f64,
    /// After that wait: true = go anyway, false = keep waiting (the run time limit ends it).
    pub go_if_light_unknown: bool,
    /// A failed leg is retried once at speed x this.
    pub retry_speed_factor: f64,
    /// s, timeout of the turn legs made from `turn_after_deg` and of the bottle approach turn.
    pub turn_timeout_s: f64,
    /// deg/s, sent in `speed_mm_s` of turn legs.
    pub turn_speed_dps: f64,
    /// deg: a failed/interrupted turn with at most this much left counts as done; otherwise
    /// only the remaining angle is sent again.
    pub turn_tol_deg: f64,
    /// ms without a fresh light reading while the light leg (or its turn) runs -> abort and hold.
    pub light_timeout_ms: f64,
    /// Assisted mode waits for Next before each leg and the grab.
    pub assisted_confirm: bool,
    /// ms of GyroCalibrate at the planned stops (run start, red-light wait, before the bottle
    /// approach); the robot then holds still for this + 300 ms. 0 = off.
    pub gyro_cal_ms: f64,
    /// ms to wait after a leg's end before a GyroCalibrate (braking/coasting; leg.settle_ms +
    /// brake margin). The run-start calibration has no leg before it.
    pub gyro_settle_ms: f64,
    /// s of bottle samples fused at the approach decision (any found + median bearing).
    pub bottle_window_s: f64,
    /// What a run does when the arm is missing at the grab: skip it (default) or fail.
    pub on_no_arm: OnNoArm,
}

/// `[run] on_no_arm`: "skip" = no grab, still the 180 + return, result Done with "grab skipped";
/// "fail" = the run fails with [`crate::ARM_UNAVAILABLE`] (assisted then waits for Next to skip).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum OnNoArm {
    #[default]
    Skip,
    Fail,
}

impl Default for RunCfg {
    fn default() -> Self {
        RunCfg {
            max_run_s: 300.0,
            light_fresh_ms: 300.0,
            light_unknown_wait_s: 3.0,
            go_if_light_unknown: false,
            retry_speed_factor: 0.6,
            turn_timeout_s: 4.0,
            turn_speed_dps: 90.0,
            turn_tol_deg: 3.0,
            light_timeout_ms: 600.0,
            assisted_confirm: true,
            gyro_cal_ms: 1000.0,
            gyro_settle_ms: 500.0,
            bottle_window_s: 1.0,
            on_no_arm: OnNoArm::Skip,
        }
    }
}

/// `[bottle]`: the bottle approach before the grab.
#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(default)]
pub struct BottleCfg {
    /// mm, axle-to-bottle distance to stop at for the grab (FrontWall stop of the approach leg).
    pub grab_axle_mm: f64,
    pub approach_speed_mm_s: f64,
    /// ms, an older bottle reading is ignored.
    pub vision_fresh_ms: f64,
    /// deg, a bigger |bearing| is ignored (false hit).
    pub max_bearing_deg: f64,
    pub approach_timeout_s: f64,
    pub approach_max_dist_mm: f64,
    /// mm, override of the front ToF reading (along the beam) to stop at for the grab (the
    /// approach leg's `Stop::Object`). Unset = computed from the geometry, see
    /// [`RobotCfg::grab_reading`]. (`grab_axle_mm` is still parsed but no longer used.)
    pub grab_reading_mm: Option<f64>,
    /// mm, bottle radius (grab geometry).
    pub radius_mm: f64,
    /// deg, half width of the ScanAim sweep before the approach.
    pub scan_half_width_deg: f64,
    /// mm, cap of the ScanAim max range (range estimate + 200, at most this).
    pub scan_max_range_mm: f64,
    /// mm, Reverse distance before the one approach retry.
    pub retreat_mm: f64,
    /// deg/s, ScanAim sweep rate (0 = the ESP32 default turn.scan_rate_dps).
    pub scan_speed_dps: f64,
    /// When the approach uses ScanAim (sim finding 25).
    pub scan_mode: ScanMode,
    /// Drive-in mode: a second, close ScanAim at the pre-grab stop (arm at rest) re-centres the
    /// heading on the stand before the pre-grab poses (2026-11-26: jaws arrived off-centre and
    /// shoved the bottle; the first scan is at 400-570 mm, then 2-3 approach legs drift).
    pub centre_scan: bool,
    /// deg, half width of that close sweep.
    pub centre_scan_half_width_deg: f64,
    /// mm the bottle edge stays clear of the chassis nose at the grab stop (finding 26).
    pub nose_clear_mm: f64,
    /// mm, lift check: median front reading after the lift below this = bottle still in front
    /// (missed grab).
    pub lift_check_mm: f64,
    /// mm, assumed axle-to-bottle forward distance when converting a camera bearing to an axle
    /// bearing and neither a front reading nor a vision range is available.
    pub default_range_mm: f64,
    /// mm, object height (what the front ToF can see of it; armplan.py plans the grip on it).
    pub height_mm: f64,
    /// mm, height of the stand the bottle stands on (0 = on the floor). Vision reads the same key
    /// (camera range off the stand top). The arm poses in
    /// arm_model.json must be an armplan.py plan for this height (drive-in mode refuses the
    /// grab otherwise).
    #[serde(alias = "stand_mm")]
    pub stand_height_mm: f64,
    /// mm from the bottle centre to the stand's front face (the surface the front ToF sees when
    /// it sees the stand). None = radius_mm (stand as wide as the bottle).
    #[serde(alias = "stand_face_mm")]
    pub stand_radius_mm: Option<f64>,
    /// mm, drive-in (with [arm] pregrab_sequence): the approach stops this much short of the grab
    /// spot, the arm takes the pre-grab pose (jaws open at grip height), then the robot drives
    /// this far on the wheel encoders (the front ToF loses the bottle between the jaws).
    pub drive_in_mm: f64,
    /// mm/s of the drive-in leg.
    pub drive_in_speed_mm_s: f64,
    /// Front ToF beam: height above the floor (mm) and how far its cone reaches above / below
    /// level (deg, tilt +- half the field of view). Decides whether it sees the bottle or the stand.
    pub tof_z_mm: f64,
    pub tof_up_deg: f64,
    pub tof_down_deg: f64,
    /// mm the grab lifts the bottle (armplan.py; also the lift-check auto rule).
    pub lift_mm: f64,
    /// Lift check (front ToF after the lift pose): auto = on, except in drive-in mode when the
    /// ToF cannot tell (it sees the stand, or the lifted bottle is still in its beam).
    pub lift_check: LiftCheck,
}

/// `[bottle] lift_check`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum LiftCheck {
    #[default]
    Auto,
    On,
    Off,
}

/// What the front ToF sees at a given reading (with the bottle on a stand of `stand_height_mm`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FrontTarget {
    Bottle,
    Stand,
    /// Neither is inside the beam (the reading would be "no target").
    Nothing,
}

impl FrontTarget {
    pub fn as_str(self) -> &'static str {
        match self {
            FrontTarget::Bottle => "bottle",
            FrontTarget::Stand => "stand",
            FrontTarget::Nothing => "nothing",
        }
    }
}

impl Default for BottleCfg {
    fn default() -> Self {
        BottleCfg {
            grab_axle_mm: 330.0,
            approach_speed_mm_s: 100.0,
            vision_fresh_ms: 500.0,
            max_bearing_deg: 30.0,
            approach_timeout_s: 8.0,
            approach_max_dist_mm: 600.0,
            grab_reading_mm: None,
            default_range_mm: 500.0,
            radius_mm: 35.0,
            scan_half_width_deg: 12.0,
            centre_scan: true,
            centre_scan_half_width_deg: 14.0,
            scan_max_range_mm: 900.0,
            retreat_mm: 150.0,
            scan_speed_dps: 0.0,
            scan_mode: ScanMode::Retry,
            nose_clear_mm: 11.8,
            lift_check_mm: 120.0,
            height_mm: 300.0,
            stand_height_mm: 0.0,
            stand_radius_mm: None,
            drive_in_mm: 80.0,
            drive_in_speed_mm_s: 60.0,
            tof_z_mm: 75.0,
            tof_up_deg: 13.0,
            tof_down_deg: 5.0,
            lift_mm: 40.0,
            lift_check: LiftCheck::Auto,
        }
    }
}

/// `[camera]`: pose of the camera in the robot frame (x right, y forward, from the axle midpoint).
/// Only these keys are read; the camera pose comes only from robot.toml.
#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(default)]
pub struct CameraCfg {
    pub x_mm: f64,
    pub y_mm: f64,
    /// deg, + = camera looks left; added to every vision bearing.
    pub yaw_deg: f64,
}

impl Default for CameraCfg {
    fn default() -> Self {
        // nominal CAD rc5 values (robot.toml [camera])
        CameraCfg {
            x_mm: 80.0,
            y_mm: 102.0,
            yaw_deg: 0.0,
        }
    }
}

/// `[tof.front]` (`y_mm` and `yaw_deg` are read).
#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(default)]
pub struct TofFrontCfg {
    /// mm, front ToF ahead of the axle.
    pub y_mm: f64,
    /// deg, + = the beam looks left of +Y (mount yaw). ScanAim centres the BEAM on the stand;
    /// the centre scan trims the heading by yaw x (sensor-to-centre / axle-to-centre) so the
    /// claw line (not the beam) goes through the stand centre.
    pub yaw_deg: f64,
}

impl Default for TofFrontCfg {
    fn default() -> Self {
        TofFrontCfg {
            y_mm: 211.8,
            yaw_deg: 0.0,
        }
    }
}

/// `[heading]` (`snap_window_deg` is parsed, no longer checked: the bottle approach and the
/// drive-in are object-stop legs, which hold the aimed heading on the ESP32 (motion leg.rs,
/// fw 681bfa6), so the snap cannot undo the approach turn whatever
/// [`crate::runner::MIN_APPROACH_TURN_DEG`] is. The old check snap < MIN_APPROACH_TURN_DEG
/// dates from before that.)
#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(default)]
pub struct HeadingCfg {
    pub snap_window_deg: f64,
}

impl Default for HeadingCfg {
    fn default() -> Self {
        HeadingCfg {
            snap_window_deg: 2.5,
        }
    }
}

/// `[tof.left]` / `[tof.right]`: where a side ToF sits (only the position is read: the 180's
/// room check, [`Turn180Cfg`]).
#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(default)]
pub struct TofSideCfg {
    /// mm, sensor x (+ = right of the axle midpoint).
    pub x_mm: f64,
    /// mm, sensor y (+ = ahead of the axle).
    pub y_mm: f64,
}

impl Default for TofSideCfg {
    fn default() -> Self {
        TofSideCfg {
            x_mm: -100.0,
            y_mm: 60.0,
        }
    }
}

fn tof_right_default() -> TofSideCfg {
    TofSideCfg {
        x_mm: 100.0,
        y_mm: 60.0,
    }
}

/// `[tof]`: `[tof.front]`, and the side sensors' positions.
#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(default)]
pub struct TofCfg {
    pub front: TofFrontCfg,
    pub left: TofSideCfg,
    #[serde(default = "tof_right_default")]
    pub right: TofSideCfg,
}

impl Default for TofCfg {
    fn default() -> Self {
        TofCfg {
            front: TofFrontCfg::default(),
            left: TofSideCfg::default(),
            right: tof_right_default(),
        }
    }
}

/// `[turn180]`: the spin in the end hallway after the grab (route `[after_inbound]`). With
/// fresh side ToF readings the runner turns toward the side with more room: the side the robot
/// turns toward is swept by its front (`sweep_mm`), the other side by its tail (`tail_mm`).
/// A held bottle counts only if it hangs lower than the walls: the carry pose holds it above
/// them (armgeo: lowest point beyond the body `carry_low_z_mm`), so it overhangs the wall tops.
#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(default)]
pub struct Turn180Cfg {
    /// Pick the spin direction from the side ToFs (false = always the route's sign).
    pub choose_side: bool,
    /// mm, furthest body point from the axle on the side the robot turns toward (octagon nose).
    pub sweep_mm: f64,
    /// mm, furthest body point from the axle on the other side (rear corners).
    pub tail_mm: f64,
    /// mm, plan-view reach of claw + held bottle from the axle in the carry pose.
    pub carry_reach_mm: f64,
    /// mm above the floor, lowest point of the arm + held bottle beyond `sweep_mm`.
    pub carry_low_z_mm: f64,
    /// mm, maze wall height.
    pub wall_height_mm: f64,
    /// mm, arm model height error allowance (carry counts as low below wall + this).
    pub z_margin_mm: f64,
    /// mm, below this predicted wall clearance the 180 logs a warning.
    pub min_margin_mm: f64,
    /// mm, the other direction must win by more than this to replace the route's sign.
    pub prefer_mm: f64,
    /// s, side readings older than this are unknown (keep the route's sign).
    pub side_fresh_s: f64,
}

impl Default for Turn180Cfg {
    fn default() -> Self {
        Turn180Cfg {
            choose_side: true,
            sweep_mm: 219.3,
            tail_mm: 180.8,
            carry_reach_mm: 322.0,
            carry_low_z_mm: 313.0,
            wall_height_mm: 250.0,
            z_margin_mm: 40.0,
            min_margin_mm: 10.0,
            prefer_mm: 5.0,
            side_fresh_s: 0.5,
        }
    }
}

impl Turn180Cfg {
    /// mm, how far the front reaches on the turn side: the body, or the carried bottle when it
    /// hangs lower than wall height + z_margin_mm.
    pub fn sweep_for(&self, held: bool) -> f64 {
        if held && self.carry_low_z_mm < self.wall_height_mm + self.z_margin_mm {
            self.sweep_mm.max(self.carry_reach_mm)
        } else {
            self.sweep_mm
        }
    }

    /// Predicted clearance (mm) to the nearer wall for a left (+) and a right (-) spin, from
    /// the axle's room to each wall.
    pub fn margins(&self, room_left: f64, room_right: f64, held: bool) -> (f64, f64) {
        let s = self.sweep_for(held);
        (
            (room_left - s).min(room_right - self.tail_mm),
            (room_right - s).min(room_left - self.tail_mm),
        )
    }
}

impl TofCfg {
    /// Axle-to-wall room (mm) on the left and right from raw side readings (sensor mm, >= 4000
    /// = no target: far), the robot heading psi_deg left of the walls.
    pub fn side_room(&self, left: u16, right: u16, psi_deg: f64) -> (f64, f64) {
        let (c, s) = (psi_deg.to_radians().cos(), psi_deg.to_radians().sin());
        let r = |v: u16| if v >= 4000 { 2000.0 } else { v as f64 };
        (
            (self.left.x_mm.abs() + r(left)) * c + self.left.y_mm * s,
            (self.right.x_mm.abs() + r(right)) * c - self.right.y_mm * s,
        )
    }
}

/// The parts of robot.toml g5-run uses.
#[derive(Debug, Clone, PartialEq, Default, Deserialize)]
pub struct RobotCfg {
    #[serde(default)]
    pub run: RunCfg,
    #[serde(default)]
    pub bottle: BottleCfg,
    #[serde(default)]
    pub arm: ArmConfig,
    #[serde(default)]
    pub camera: CameraCfg,
    #[serde(default)]
    pub tof: TofCfg,
    #[serde(default)]
    pub heading: HeadingCfg,
    #[serde(default)]
    pub safety: SafetyCfg,
    #[serde(default)]
    pub robot: BodyCfg,
    #[serde(default)]
    pub colour: crate::colour::ColourCfg,
    #[serde(default)]
    pub turn180: Turn180Cfg,
}

/// `[bottle] scan_mode`: when the approach runs a ScanAim.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ScanMode {
    /// First approach on the camera bearing only; ScanAim on the retry after a miss, or on the
    /// first approach when there is no camera bearing.
    #[default]
    Retry,
    /// Never ScanAim (the retry re-aims with the camera if a fresh bearing exists).
    Off,
    /// ScanAim before every approach.
    Always,
}

/// `[robot]` keys g5-run reads.
#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(default)]
pub struct BodyCfg {
    /// mm ahead of the axle, front of the chassis nose (grab stop keeps the bottle off it).
    pub nose_y_mm: f64,
}

impl Default for BodyCfg {
    fn default() -> Self {
        BodyCfg { nose_y_mm: 215.0 }
    }
}

/// `[safety]` keys g5-run reads (the rest are ESP32 params).
#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(default)]
pub struct SafetyCfg {
    /// mm, the ESP32 front emergency threshold during a `Stop::Object` leg. The grab reading
    /// is kept at least 2 mm above it.
    pub object_stop_mm: f64,
}

impl Default for SafetyCfg {
    fn default() -> Self {
        SafetyCfg {
            object_stop_mm: 5.0,
        }
    }
}

impl RobotCfg {
    /// Parse robot.toml text (unknown sections/keys ignored) and validate it.
    /// Front ToF reading (mm, along the beam) the bottle approach stops at, and where it came
    /// from. `[bottle] grab_reading_mm` overrides (clamped to >= object_stop_mm + 2); else the
    /// largest of: claw geometry claw_y_mm - radius_mm - tof.front.y_mm (253 - 35 - 211.8 = 6.2),
    /// nose robot.nose_y_mm + nose_clear_mm - tof.front.y_mm (215 + 11.8 - 211.8 = 15.0) and
    /// `[safety] object_stop_mm` + 2 (7). The source names the term that won.
    pub fn grab_reading(&self) -> (f64, String) {
        let min = self.safety.object_stop_mm + 2.0;
        if let Some(v) = self.bottle.grab_reading_mm {
            return if v < min {
                (
                    min,
                    format!(
                        "[bottle] grab_reading_mm override {v:.1} mm, clamped to {min:.1} mm (safety.object_stop_mm + 2)"
                    ),
                )
            } else {
                (v, format!("[bottle] grab_reading_mm override {v:.1} mm"))
            };
        }
        let tof = self.tof.front.y_mm;
        let (claw, target, off) = self.reading_for_centre(self.arm.claw_y_mm);
        let nose = self.robot.nose_y_mm + self.bottle.nose_clear_mm - tof;
        let what = if target == FrontTarget::Stand {
            "stand face"
        } else {
            "radius"
        };
        let terms = format!(
            "claw {:.1} - {what} {off:.1} - tof {tof:.1} = {claw:.1} (front ToF sees the {}); nose {:.1} + clear {:.1} - tof {tof:.1} = {nose:.1}; object_stop + 2 = {min:.1}",
            self.arm.claw_y_mm,
            target.as_str(),
            self.robot.nose_y_mm,
            self.bottle.nose_clear_mm
        );
        if nose >= claw && nose >= min {
            (nose, format!("nose term wins ({terms})"))
        } else if claw >= min {
            (claw, format!("claw geometry wins ({terms})"))
        } else {
            (min, format!("object_stop + 2 wins, clamped ({terms})"))
        }
    }

    /// What the front ToF sees at `reading` (mm along the beam) and the distance from that
    /// surface to the bottle centre: the bottle (radius_mm) and/or the stand (stand_radius_mm),
    /// whichever face is nearer when both are in the beam. Beam: `tof_z_mm`, +`tof_up_deg` /
    /// -`tof_down_deg`. Nothing in the beam: (Nothing, radius_mm).
    pub fn front_target(&self, reading: f64) -> (FrontTarget, f64) {
        let b = &self.bottle;
        let d = reading.max(0.0);
        let top = b.tof_z_mm + d * b.tof_up_deg.to_radians().tan();
        let bot = b.tof_z_mm - d * b.tof_down_deg.to_radians().tan();
        let h = b.stand_height_mm.max(0.0);
        let face = b.stand_radius_mm.unwrap_or(b.radius_mm);
        let bottle = h < top && h + b.height_mm > bot;
        let stand = h > 0.0 && h > bot;
        match (bottle, stand) {
            (true, true) if face > b.radius_mm => (FrontTarget::Stand, face),
            (true, _) => (FrontTarget::Bottle, b.radius_mm),
            (false, true) => (FrontTarget::Stand, face),
            (false, false) => (FrontTarget::Nothing, b.radius_mm),
        }
    }

    /// Front ToF reading with the bottle centre `centre_y` mm ahead of the axle (iterated: the
    /// seen surface depends on the range). (reading, target, centre - surface).
    pub fn reading_for_centre(&self, centre_y: f64) -> (f64, FrontTarget, f64) {
        let tof = self.tof.front.y_mm;
        let mut r = centre_y - self.bottle.radius_mm - tof;
        let mut t = (FrontTarget::Bottle, self.bottle.radius_mm);
        for _ in 0..3 {
            t = self.front_target(r);
            r = centre_y - t.1 - tof;
        }
        (r, t.0, t.1)
    }

    /// Drive-in grab: model poses with a non-empty [arm] pregrab_sequence and drive_in_mm > 0.
    pub fn drive_in(&self) -> bool {
        self.arm.model_mode()
            && !self.arm.pregrab_sequence.is_empty()
            && self.bottle.drive_in_mm > 0.0
    }

    /// Drive-in mode: the front reading the approach stops at (drive_in_mm short of the grab),
    /// and what the ToF sees there. At least object_stop + 2 and the grab reading.
    pub fn standoff_reading(&self, grab_reading: f64) -> (f64, FrontTarget) {
        let (r, t, _) = self.reading_for_centre(self.arm.claw_y_mm + self.bottle.drive_in_mm);
        (r.max(grab_reading).max(self.safety.object_stop_mm + 2.0), t)
    }

    /// Why the lift check is off (None = it runs). Drive-in mode with lift_check = auto: off when
    /// the front ToF sees the stand at the grab (it stays in view after the lift) or the lifted
    /// bottle is still inside the beam there.
    pub fn lift_check_skip(&self, grab_reading: f64) -> Option<String> {
        let b = &self.bottle;
        match b.lift_check {
            LiftCheck::Off => Some("[bottle] lift_check = \"off\"".into()),
            LiftCheck::On => None,
            LiftCheck::Auto if !self.drive_in() => None,
            LiftCheck::Auto => {
                let d = grab_reading.max(0.0);
                let top = b.tof_z_mm + d * b.tof_up_deg.to_radians().tan();
                let bot = b.tof_z_mm - d * b.tof_down_deg.to_radians().tan();
                let h = b.stand_height_mm.max(0.0);
                let bottom = h + b.lift_mm;
                if h > 0.0 && h > bot {
                    Some(format!(
                        "the stand is in the front ToF beam at the grab ({grab_reading:.0} mm): it stays in view after the lift"
                    ))
                } else if bottom < top {
                    Some(format!(
                        "the lifted bottle stays in the front ToF beam (bottom {bottom:.0} mm < beam top {top:.0} mm at {grab_reading:.0} mm)"
                    ))
                } else {
                    None
                }
            }
        }
    }

    /// Drive-in mode: the arm_model.json poses must be an armplan.py drive-in plan for this
    /// stand height, made from these joints. Some(reason) = refuse the grab.
    fn plan_problem(&self, m: &ArmModel) -> Option<String> {
        let rerun = format!(
            "run tools/arm/armplan.py --h {:.0} --write",
            self.bottle.stand_height_mm
        );
        let Some(p) = &m.plan else {
            return Some(format!(
                "arm_model.json has no armplan.py drive-in plan (no \"plan\"): {rerun}"
            ));
        };
        if p.sequence != "drive-in" {
            return Some(format!(
                "arm_model.json plan.sequence is \"{}\", not \"drive-in\": {rerun}",
                p.sequence
            ));
        }
        if (p.stand_mm - self.bottle.stand_height_mm).abs() > 1.0 {
            return Some(format!(
                "arm_model.json poses are planned for a stand of {:.0} mm but robot.toml bottle.stand_height_mm is {:.0}: {rerun}",
                p.stand_mm, self.bottle.stand_height_mm
            ));
        }
        if let Some(g) = p.grip_us
            && (g - self.arm.grip_us).abs() > 0.5
        {
            return Some(format!(
                "arm_model.json poses close the jaws to {g:.0} us but robot.toml arm.grip_us is {:.0}: {rerun}",
                self.arm.grip_us
            ));
        }
        if let Some(d) = p.drive_in_mm
            && (d - self.bottle.drive_in_mm).abs() > 1.0
        {
            return Some(format!(
                "arm_model.json poses are planned for a {d:.0} mm drive-in but robot.toml bottle.drive_in_mm is {:.0}: {rerun}",
                self.bottle.drive_in_mm
            ));
        }
        if p.joints.is_empty() {
            return Some(format!("arm_model.json plan.joints is empty: {rerun}"));
        }
        for (name, pj) in &p.joints {
            let Some(j) = m.joint(name) else {
                return Some(format!(
                    "arm_model.json plan names joint {name}, the model has none: {rerun}"
                ));
            };
            let same_origin = match (&pj.origin, &j.origin) {
                (Some(a), Some(b)) => {
                    a.len() == b.len() && a.iter().zip(b).all(|(x, y)| (x - y).abs() < 0.05)
                }
                (None, None) => true,
                _ => false,
            };
            if j.zero_us.is_none_or(|z| (z - pj.zero_us).abs() > 0.5)
                || (j.sign.unwrap_or(1.0) - pj.sign).abs() > 1e-6
                || !same_origin
            {
                return Some(format!(
                    "arm_model.json joint {name} changed after armplan.py made the poses (model refit?): {rerun}"
                ));
            }
        }
        None
    }

    /// Attach config/arm_model.json (text, or None when robotd found no file next to
    /// robot.toml). Returns warnings for the run log. Model mode: a missing or bad model is kept
    /// as `arm.model_error` (the grab is refused with it; driving still works). With the model's
    /// `bottle.xy`, `arm.claw_y_mm` becomes `bottle.xy[1]`, so the approach stops the robot where
    /// the arm plan expects the bottle centre (one source of truth); robot.toml's value is only
    /// compared (warning above 5 mm).
    pub fn attach_arm_model(&mut self, text: Option<&str>) -> Vec<String> {
        let mut w = Vec::new();
        if !self.arm.model_mode() {
            w.push(
                "[arm] pose_source = \"degrees\": the grab uses the OLD degree guesses in [arm.poses], not the checked arm_model.json poses"
                    .into(),
            );
            return w;
        }
        let Some(text) = text else {
            let e = "config/arm_model.json not found next to robot.toml: grab refused".to_string();
            w.push(e.clone());
            self.arm.model_error = Some(e);
            return w;
        };
        let m = match ArmModel::from_json_str(text) {
            Ok(m) => m,
            Err(e) => {
                let e = format!("{e}: grab refused");
                w.push(e.clone());
                self.arm.model_error = Some(e);
                return w;
            }
        };
        if self.drive_in()
            && let Some(e) = self.plan_problem(&m)
        {
            let e = format!("{e}: grab refused");
            w.push(e.clone());
            self.arm.model_error = Some(e);
            return w;
        }
        match &m.bottle {
            Some(b) => {
                if self.drive_in()
                    && let Some(hm) = b.height_mm
                    && (hm - self.bottle.height_mm).abs() > 5.0
                {
                    w.push(format!(
                        "arm_model.json bottle.height_mm {hm:.1} differs from robot.toml bottle.height_mm {:.1}",
                        self.bottle.height_mm
                    ));
                }
                let (old, new) = (self.arm.claw_y_mm, b.xy[1]);
                if (old - new).abs() > 5.0 {
                    w.push(format!(
                        "robot.toml arm.claw_y_mm {old:.1} differs from arm_model.json bottle.xy[1] {new:.1} by more than 5 mm: the approach uses {new:.1} (the arm plan)"
                    ));
                }
                self.arm.claw_y_mm = new;
                self.arm.claw_x_mm = b.xy[0];
                if let Some(r) = b.radius_mm
                    && (r - self.bottle.radius_mm).abs() > 3.0
                {
                    w.push(format!(
                        "arm_model.json bottle.radius_mm {r:.1} differs from robot.toml bottle.radius_mm {:.1} by more than 3 mm",
                        self.bottle.radius_mm
                    ));
                }
                if b.xy[0].abs() > 15.0 {
                    w.push(format!(
                        "arm_model.json plans the bottle at x = {:.1} mm, but the approach centres it on the axle line (x = 0)",
                        b.xy[0]
                    ));
                }
            }
            None => w.push(format!(
                "arm_model.json has no bottle.xy: the approach stop uses robot.toml arm.claw_y_mm {:.1}",
                self.arm.claw_y_mm
            )),
        }
        self.arm.model = Some(m);
        self.arm.model_error = None;
        let grab = self.arm.grab_macro();
        if let Err(e) = &grab {
            w.push(format!("grab_sequence refused: {e}"));
        }
        // the whole arm sequence the dry run rehearses: pre-grab + grab in drive-in mode
        let mut whole = grab.clone();
        if self.drive_in() {
            match self.arm.pregrab_macro() {
                Err(e) => w.push(format!("pregrab_sequence refused: {e}")),
                Ok(pre) => {
                    if let Ok(g) = &grab {
                        whole = Ok(pre.into_iter().chain(g.iter().cloned()).collect());
                    }
                }
            }
        }
        let grab = whole;
        if !self.arm.dry_grab_sequence.is_empty() {
            match (self.arm.dry_macro(), &grab) {
                (Err(e), _) => w.push(format!("dry_grab_sequence refused (no dry run): {e}")),
                (Ok(d), Ok(g)) => {
                    // the dry run is a rehearsal: same pulses, same ramps, same waits
                    let same = d.len() == g.len()
                        && d.iter().zip(g).all(|(a, b)| {
                            a.us == b.us && a.duration_ms == b.duration_ms && a.wait_ms == b.wait_ms
                        });
                    if !same {
                        w.push(
                            "dry_grab_sequence differs from (pregrab_sequence +) grab_sequence in pulses or timing: the dry run does not rehearse the real grab"
                                .into(),
                        );
                    }
                }
                _ => {}
            }
        }
        if !self.arm.release_sequence.is_empty()
            && let Err(e) = self.arm.release_macro()
        {
            w.push(format!("release_sequence refused: {e}"));
        }
        if let Some(e) = self.deposit_problem() {
            w.push(e);
        }
        if let Err(e) = self
            .arm
            .named_step(&self.arm.stow_pose, &[0; crate::ARM_CHANNELS], 1000)
        {
            w.push(format!("stow_pose refused (no stow moves): {e}"));
        }
        if !self.arm.grab_sequence.contains(&self.arm.lift_check_pose) {
            w.push(format!(
                "lift_check_pose \"{}\" is not in grab_sequence: no lift check",
                self.arm.lift_check_pose
            ));
        }
        w
    }

    /// The run-start warning for the finish deposit: `[arm] deposit_at_finish` with an empty or
    /// refused `floor_release_sequence` (the run finishes without a deposit; never
    /// `release_sequence` instead), or a refused `floor_release_sequence` with the deposit off.
    pub fn deposit_problem(&self) -> Option<String> {
        let a = &self.arm;
        if a.deposit_at_finish && a.floor_release_sequence.is_empty() {
            return Some(
                "deposit_at_finish = true but [arm] floor_release_sequence is empty: no deposit at the finish"
                    .into(),
            );
        }
        if a.floor_release_sequence.is_empty() {
            return None;
        }
        let e = a.floor_release_macro().err()?;
        Some(if a.deposit_at_finish {
            format!("floor_release_sequence refused: {e}: no deposit at the finish")
        } else {
            format!("floor_release_sequence refused: {e}")
        })
    }

    pub fn from_toml_str(text: &str) -> Result<Self, Error> {
        let cfg: RobotCfg =
            toml::from_str(text).map_err(|e| Error::new(format!("robot.toml: {e}")))?;
        cfg.validate()?;
        Ok(cfg)
    }

    /// Range checks. The arm part is checked by [`ArmConfig::validate`].
    pub fn validate(&self) -> Result<(), Error> {
        let mut errs = Vec::new();
        let r = &self.run;
        let b = &self.bottle;
        let mut chk = |ok: bool, what: &str| {
            if !ok {
                errs.push(format!("robot.toml {what}"));
            }
        };
        chk(r.max_run_s > 0.0, "[run] max_run_s must be > 0");
        chk(
            b.stand_height_mm >= 0.0 && b.stand_height_mm <= 1000.0,
            "[bottle] stand_height_mm must be in 0..=1000",
        );
        chk(b.height_mm > 0.0, "[bottle] height_mm must be > 0");
        chk(
            b.drive_in_mm >= 0.0 && b.drive_in_mm <= 300.0,
            "[bottle] drive_in_mm must be in 0..=300",
        );
        chk(
            b.drive_in_speed_mm_s > 0.0 && b.drive_in_speed_mm_s <= 200.0,
            "[bottle] drive_in_speed_mm_s must be in (0, 200]",
        );
        chk(
            b.stand_radius_mm.is_none_or(|f| f >= 0.0),
            "[bottle] stand_radius_mm must be >= 0",
        );
        chk(r.light_fresh_ms > 0.0, "[run] light_fresh_ms must be > 0");
        chk(
            r.light_unknown_wait_s >= 0.0,
            "[run] light_unknown_wait_s must be >= 0",
        );
        chk(
            r.retry_speed_factor > 0.0 && r.retry_speed_factor <= 1.0,
            "[run] retry_speed_factor must be in (0, 1]",
        );
        chk(r.turn_timeout_s > 0.0, "[run] turn_timeout_s must be > 0");
        chk(
            r.light_timeout_ms > 0.0,
            "[run] light_timeout_ms must be > 0",
        );
        chk(
            r.turn_tol_deg >= 0.0 && r.turn_tol_deg <= 45.0,
            "[run] turn_tol_deg must be in 0..=45",
        );
        chk(
            r.gyro_cal_ms >= 0.0 && r.gyro_cal_ms <= 10000.0,
            "[run] gyro_cal_ms must be in 0..=10000",
        );
        chk(
            r.gyro_settle_ms >= 0.0 && r.gyro_settle_ms <= 10000.0,
            "[run] gyro_settle_ms must be in 0..=10000",
        );
        chk(
            r.bottle_window_s > 0.0 && r.bottle_window_s <= 30.0,
            "[run] bottle_window_s must be in (0, 30]",
        );
        chk(
            r.turn_speed_dps >= 1.0 && r.turn_speed_dps <= 720.0,
            "[run] turn_speed_dps must be in 1..=720",
        );
        chk(
            b.grab_axle_mm >= 1.0 && b.grab_axle_mm <= 2000.0,
            "[bottle] grab_axle_mm must be in 1..=2000",
        );
        chk(
            b.approach_speed_mm_s >= 1.0 && b.approach_speed_mm_s <= 1000.0,
            "[bottle] approach_speed_mm_s must be in 1..=1000",
        );
        chk(
            b.default_range_mm > 0.0,
            "[bottle] default_range_mm must be > 0",
        );
        chk(
            b.grab_reading_mm
                .is_none_or(|v| (0.0..=65535.0).contains(&v)),
            "[bottle] grab_reading_mm must be >= 0",
        );
        chk(
            b.radius_mm >= 0.0 && b.radius_mm <= 500.0,
            "[bottle] radius_mm must be in 0..=500",
        );
        chk(
            b.scan_half_width_deg > 0.0 && b.scan_half_width_deg <= 45.0,
            "[bottle] scan_half_width_deg must be in (0, 45]",
        );
        chk(
            b.centre_scan_half_width_deg > 0.0 && b.centre_scan_half_width_deg <= 45.0,
            "[bottle] centre_scan_half_width_deg must be in (0, 45]",
        );
        chk(
            b.scan_max_range_mm >= 1.0 && b.scan_max_range_mm <= 65535.0,
            "[bottle] scan_max_range_mm must be in 1..=65535",
        );
        chk(
            b.retreat_mm >= 1.0 && b.retreat_mm <= 300.0,
            "[bottle] retreat_mm must be in 1..=300 (ESP32 limits.reverse_max_mm)",
        );
        chk(
            b.scan_speed_dps >= 0.0 && b.scan_speed_dps <= 360.0,
            "[bottle] scan_speed_dps must be in 0..=360",
        );
        chk(
            b.lift_check_mm >= 0.0,
            "[bottle] lift_check_mm must be >= 0",
        );
        chk(
            self.safety.object_stop_mm >= 0.0,
            "[safety] object_stop_mm must be >= 0",
        );
        chk(
            b.vision_fresh_ms > 0.0,
            "[bottle] vision_fresh_ms must be > 0",
        );
        chk(
            b.max_bearing_deg >= 0.0 && b.max_bearing_deg <= 90.0,
            "[bottle] max_bearing_deg must be in 0..=90",
        );
        chk(
            b.approach_timeout_s > 0.0,
            "[bottle] approach_timeout_s must be > 0",
        );
        chk(
            b.approach_max_dist_mm >= 1.0 && b.approach_max_dist_mm <= 65535.0,
            "[bottle] approach_max_dist_mm must be in 1..=65535",
        );
        let t = &self.turn180;
        chk(
            [t.sweep_mm, t.tail_mm, t.carry_reach_mm]
                .iter()
                .all(|v| (50.0..=1000.0).contains(v)),
            "[turn180] sweep_mm, tail_mm, carry_reach_mm must be in 50..=1000",
        );
        chk(
            [t.carry_low_z_mm, t.wall_height_mm, t.z_margin_mm]
                .iter()
                .all(|v| (0.0..=2000.0).contains(v)),
            "[turn180] carry_low_z_mm, wall_height_mm, z_margin_mm must be in 0..=2000",
        );
        chk(
            (-200.0..=200.0).contains(&t.min_margin_mm) && (0.0..=200.0).contains(&t.prefer_mm),
            "[turn180] min_margin_mm must be in -200..=200, prefer_mm in 0..=200",
        );
        chk(
            t.side_fresh_s > 0.0 && t.side_fresh_s <= 10.0,
            "[turn180] side_fresh_s must be in (0, 10]",
        );
        if let Err(e) = self.arm.validate() {
            errs.push(e.0);
        }
        self.colour.check(&mut errs);
        if errs.is_empty() {
            Ok(())
        } else {
            Err(Error::new(errs.join("; ")))
        }
    }
}

/// f64 -> u16 with rounding and saturation.
pub(crate) fn to_u16(v: f64) -> u16 {
    v.round().clamp(0.0, u16::MAX as f64) as u16
}

/// seconds -> ms (u32) with rounding and saturation.
pub(crate) fn s_to_ms(s: f64) -> u32 {
    (s * 1000.0).round().clamp(0.0, u32::MAX as f64) as u32
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn partial_robot_toml_takes_defaults_and_ignores_unknown() {
        let cfg = RobotCfg::from_toml_str(
            "[drive]\ntrack_width_mm = 245.0\n[run]\nmax_run_s = 200\nfoo = 1\n[bottle]\ngrab_axle_mm = 332.0\n",
        )
        .unwrap();
        assert_eq!(cfg.run.max_run_s, 200.0);
        assert_eq!(cfg.run.turn_timeout_s, 4.0);
        assert_eq!(cfg.bottle.grab_axle_mm, 332.0);
        assert!(!cfg.arm.available);
        assert_eq!(cfg.arm.grab_sequence.len(), 6);
    }

    #[test]
    fn grab_reading_from_geometry_override_and_clamp() {
        // defaults: max(claw 6.2, nose 215 + 11.8 - 211.8 = 15.0, 5 + 2) = 15.0
        let c = RobotCfg::from_toml_str("").unwrap();
        assert_eq!(c.arm.claw_y_mm, 253.0);
        assert_eq!(c.bottle.radius_mm, 35.0);
        assert_eq!(c.safety.object_stop_mm, 5.0);
        assert_eq!(c.robot.nose_y_mm, 215.0);
        assert_eq!(c.bottle.nose_clear_mm, 11.8);
        let (v, src) = c.grab_reading();
        assert!((v - 15.0).abs() < 1e-9, "{v} {src}");
        assert!(src.starts_with("nose term wins"), "{src}");
        // nose term off (small clearance): claw geometry wins when above the clamp
        let c = RobotCfg::from_toml_str("[arm]\nclaw_y_mm = 280\n[bottle]\nnose_clear_mm = 0\n")
            .unwrap();
        let (v, src) = c.grab_reading();
        assert!((v - 33.2).abs() < 1e-9, "{v} {src}");
        assert!(src.starts_with("claw geometry wins"), "{src}");
        // nose and claw both small: object_stop + 2
        let c = RobotCfg::from_toml_str("[bottle]\nnose_clear_mm = 1\n").unwrap();
        let (v, src) = c.grab_reading();
        assert!((v - 7.0).abs() < 1e-9, "{v} {src}");
        assert!(src.starts_with("object_stop + 2 wins"), "{src}");
        // override wins (and is clamped)
        let c = RobotCfg::from_toml_str("[bottle]\ngrab_reading_mm = 10\n").unwrap();
        let (v, src) = c.grab_reading();
        assert_eq!(v, 10.0);
        assert!(src.contains("override"), "{src}");
        let c = RobotCfg::from_toml_str("[bottle]\ngrab_reading_mm = 3\n").unwrap();
        assert_eq!(c.grab_reading().0, 7.0);
        // scan_mode values; unknown = error
        assert_eq!(RobotCfg::default().bottle.scan_mode, ScanMode::Retry);
        for (t, m) in [
            ("off", ScanMode::Off),
            ("always", ScanMode::Always),
            ("retry", ScanMode::Retry),
        ] {
            let c = RobotCfg::from_toml_str(&format!("[bottle]\nscan_mode = \"{t}\"\n")).unwrap();
            assert_eq!(c.bottle.scan_mode, m);
        }
        assert!(RobotCfg::from_toml_str("[bottle]\nscan_mode = \"sometimes\"\n").is_err());
        // scan / retreat defaults
        let c = RobotCfg::default();
        assert_eq!(
            (
                c.bottle.scan_half_width_deg,
                c.bottle.scan_max_range_mm,
                c.bottle.retreat_mm,
                c.bottle.scan_speed_dps
            ),
            (12.0, 900.0, 150.0, 0.0)
        );
    }

    #[test]
    fn new_keys_defaults_and_on_no_arm() {
        let c = RobotCfg::from_toml_str("").unwrap();
        assert_eq!(c.run.gyro_cal_ms, 1000.0);
        assert_eq!(c.run.gyro_settle_ms, 500.0);
        assert_eq!(c.run.bottle_window_s, 1.0);
        assert_eq!(c.run.on_no_arm, OnNoArm::Skip);
        assert_eq!(c.bottle.grab_reading_mm, None);
        let c = RobotCfg::from_toml_str("[run]\non_no_arm = \"fail\"\n").unwrap();
        assert_eq!(c.run.on_no_arm, OnNoArm::Fail);
        let e = RobotCfg::from_toml_str("[run]\non_no_arm = \"maybe\"\n").unwrap_err();
        assert!(e.0.contains("on_no_arm") || e.0.contains("maybe"), "{e}");
        let e = RobotCfg::from_toml_str("[bottle]\ngrab_reading_mm = -1\n").unwrap_err();
        assert!(e.0.contains("grab_reading_mm"), "{e}");
    }

    #[test]
    fn colour_section_is_checked_with_the_rest() {
        let c = RobotCfg::from_toml_str("").unwrap();
        assert_eq!(c.colour, crate::colour::ColourCfg::default());
        let e = RobotCfg::from_toml_str("[colour]\nvotes = 2\nwindow = 5\n").unwrap_err();
        assert!(e.0.contains("[colour] votes"), "{e}");
    }

    #[test]
    fn bad_values_are_named() {
        let e = RobotCfg::from_toml_str("[run]\nretry_speed_factor = 2.0\n").unwrap_err();
        assert!(e.0.contains("retry_speed_factor"), "{e}");
    }
}
