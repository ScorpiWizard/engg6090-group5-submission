//! Arm config (`[arm]` of robot.toml), the arm model (`config/arm_model.json`) and pose -> pulse.
//!
//! Two pose sources, `[arm] pose_source`:
//! - `"model"` (default): every pose comes from `config/arm_model.json` "poses" (pulses by joint
//!   name, each with its own `duration_ms`). robot.toml only lists pose NAMES (`grab_sequence`,
//!   `release_sequence`, `floor_release_sequence`, `stow_pose`, `lift_check_pose`). A missing model, a missing pose name, a
//!   missing joint, a channel that differs from `[arm] channel`, a pulse outside the joint's
//!   `min_us..max_us` (or 400..2700), or a pose whose armgeo check says unsafe refuses the grab with
//!   that reason. Nothing is clamped and nothing is guessed. Ramp = the pose's `duration_ms` (sent as
//!   the ArmPose duration), wait = `duration_ms + [arm] settle_ms`.
//! - `"degrees"` (legacy, the old guesses: unsafe on the real arm): `[arm.poses]` degrees per joint,
//!   `us[channel[j]] = us_at_0[j] + clamp(deg, min_deg[j], max_deg[j]) / 180 * (us_at_180[j] - us_at_0[j])`.
//!   A negative degree (-1) means "keep": the last pulse sent on that channel. If nothing was
//!   sent on it yet, the joint's value from the `ready` pose is used instead (and 0 = servo off
//!   if `ready` also keeps it or does not exist). Wait = `step_ms`, ramp = 3/4 of it.
//!
//! Wake (model mode): servos that are limp have no known position, and the ESP32 jumps a joint
//! with an unknown start straight to its target at full speed. [`ArmConfig::wake_steps`] turns the
//! first pose into one step per joint (`[arm] wake_order`, `wake_ms` apart), so only one joint
//! jumps at a time.

use std::collections::BTreeMap;

use serde::Deserialize;

use crate::Error;

/// Number of servo channels in an `ArmPose` (and joints).
pub const ARM_CHANNELS: usize = 6;
/// Pulse range robotd and the ESP32 accept (commit 3879d0b).
pub const PULSE_MIN_US: f64 = 400.0;
pub const PULSE_MAX_US: f64 = 2700.0;

/// `[arm] pose_source`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum PoseSource {
    /// Poses from config/arm_model.json (pulses).
    #[default]
    Model,
    /// Legacy `[arm.poses]` degrees.
    Degrees,
}

/// One joint of config/arm_model.json (only the keys the grab needs; the rest is ignored).
#[derive(Debug, Clone, PartialEq, Deserialize)]
pub struct ModelJoint {
    pub name: String,
    pub ch: u8,
    pub min_us: f64,
    pub max_us: f64,
    #[serde(default)]
    pub open_us: Option<f64>,
    #[serde(default)]
    pub closed_us: Option<f64>,
    /// Geometry, only compared against an armplan.py plan (drive-in mode).
    #[serde(default)]
    pub zero_us: Option<f64>,
    #[serde(default)]
    pub sign: Option<f64>,
    #[serde(default)]
    pub origin: Option<Vec<f64>>,
}

/// `plan` of config/arm_model.json, written by tools/arm/armplan.py with the poses.
#[derive(Debug, Clone, PartialEq, Deserialize)]
pub struct ModelPlan {
    #[serde(default)]
    pub tool: String,
    /// "drive-in": pre-grab pose, drive in on the encoders, close, lift, carry.
    #[serde(default)]
    pub sequence: String,
    /// mm, the stand height the poses were planned for.
    pub stand_mm: f64,
    #[serde(default)]
    pub drive_in_mm: Option<f64>,
    #[serde(default)]
    pub grip_us: Option<f64>,
    /// The chain joints the plan was computed from (zero_us, sign, origin).
    #[serde(default)]
    pub joints: BTreeMap<String, PlanJoint>,
}

#[derive(Debug, Clone, PartialEq, Deserialize)]
pub struct PlanJoint {
    pub zero_us: f64,
    #[serde(default = "one")]
    pub sign: f64,
    #[serde(default)]
    pub origin: Option<Vec<f64>>,
}

fn one() -> f64 {
    1.0
}

/// `bottle` of config/arm_model.json: where the arm plan expects the bottle at grab time.
#[derive(Debug, Clone, PartialEq, Deserialize)]
pub struct ModelBottle {
    #[serde(default)]
    pub radius_mm: Option<f64>,
    /// Robot frame mm: [x right, y ahead of the axle].
    pub xy: [f64; 2],
    #[serde(default)]
    pub height_mm: Option<f64>,
    #[serde(default)]
    pub stand_mm: Option<f64>,
}

/// One pose of config/arm_model.json.
#[derive(Debug, Clone, PartialEq, Deserialize)]
pub struct ModelPose {
    pub name: String,
    /// Pulse per joint name.
    pub us: BTreeMap<String, f64>,
    pub duration_ms: f64,
    #[serde(default)]
    pub say: String,
    /// Filled by armgeo.py: `min_clearance_mm`, `worst`, maybe `safe`.
    #[serde(default)]
    pub check: Option<serde_json::Value>,
}

/// config/arm_model.json, the parts the grab uses.
#[derive(Debug, Clone, PartialEq, Deserialize)]
pub struct ArmModel {
    pub joints: Vec<ModelJoint>,
    #[serde(default)]
    pub bottle: Option<ModelBottle>,
    #[serde(default)]
    pub poses: Vec<ModelPose>,
    #[serde(default)]
    pub pulse_limits: Option<[f64; 2]>,
    /// A pose is safe only if armgeo's min_clearance_mm is at least this.
    #[serde(default)]
    pub clearance_mm: Option<f64>,
    /// armplan.py's stamp on the bottle_* / dry_* poses (drive-in mode requires it).
    #[serde(default)]
    pub plan: Option<ModelPlan>,
}

impl ArmModel {
    /// Parse and check the joint table (pose pulses are checked when a pose is used).
    pub fn from_json_str(text: &str) -> Result<Self, Error> {
        let m: ArmModel =
            serde_json::from_str(text).map_err(|e| Error::new(format!("arm_model.json: {e}")))?;
        let mut errs = Vec::new();
        let mut chs = [false; ARM_CHANNELS];
        for (i, j) in m.joints.iter().enumerate() {
            if m.joints[..i].iter().any(|k| k.name == j.name) {
                errs.push(format!("joint {} listed twice", j.name));
            }
            if (j.ch as usize) >= ARM_CHANNELS {
                errs.push(format!(
                    "joint {} ch {} out of range 0..{ARM_CHANNELS}",
                    j.name, j.ch
                ));
            } else if chs[j.ch as usize] {
                errs.push(format!("joint {} ch {} used twice", j.name, j.ch));
            } else {
                chs[j.ch as usize] = true;
            }
            if !(PULSE_MIN_US <= j.min_us && j.min_us <= j.max_us && j.max_us <= PULSE_MAX_US) {
                errs.push(format!(
                    "joint {} min_us..max_us {}..{} must lie inside {PULSE_MIN_US}..{PULSE_MAX_US}",
                    j.name, j.min_us, j.max_us
                ));
            }
        }
        for (i, p) in m.poses.iter().enumerate() {
            if m.poses[..i].iter().any(|q| q.name == p.name) {
                errs.push(format!("pose {} listed twice", p.name));
            }
        }
        if errs.is_empty() {
            Ok(m)
        } else {
            Err(Error::new(format!("arm_model.json: {}", errs.join("; "))))
        }
    }

    pub fn pose(&self, name: &str) -> Option<&ModelPose> {
        self.poses.iter().find(|p| p.name == name)
    }

    pub fn joint(&self, name: &str) -> Option<&ModelJoint> {
        self.joints.iter().find(|j| j.name == name)
    }

    fn pose_names(&self) -> String {
        self.poses
            .iter()
            .map(|p| p.name.as_str())
            .collect::<Vec<_>>()
            .join(", ")
    }
}

#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(default)]
pub struct ArmConfig {
    /// From robot.toml; robotd overrides it at runtime (`In::ArmAvailable`).
    pub available: bool,
    /// Where poses come from: "model" (config/arm_model.json) or "degrees" (legacy [arm.poses]).
    pub pose_source: PoseSource,
    pub joint_names: Vec<String>,
    /// Servo channel per joint (0..6).
    pub channel: Vec<u8>,
    pub us_at_0: Vec<f64>,
    pub us_at_180: Vec<f64>,
    pub min_deg: Vec<f64>,
    pub max_deg: Vec<f64>,
    /// us the jaws close to on the bottle (armplan.py puts it in bottle_close). Max 1250
    /// (The team 2026-11-25: fully closed, never past). Drive-in mode refuses a plan made with another.
    pub grip_us: f64,
    /// Model mode, drive-in grab: poses sent after the approach stopped short of the bottle
    /// (jaws open at grip height), before the encoder drive-in. Empty = no drive-in (one macro).
    pub pregrab_sequence: Vec<String>,
    /// Pose names of the "Pick up bottle" macro, in order (drive-in mode: after the drive-in).
    pub grab_sequence: Vec<String>,
    /// Model mode: poses for `{"t":"grab","dry":true}` (checked with no bottle in the claw).
    /// Empty = the grab_sequence. Should match grab_sequence in pulses and timing.
    pub dry_grab_sequence: Vec<String>,
    /// Pose names of the set-down macro onto a stand (checked at load; the panel's Let go runs
    /// it, the runner does not).
    pub release_sequence: Vec<String>,
    /// Model mode: pose names of the floor set-down macro, from the carry pose (last of
    /// grab_sequence). The runner runs it at the route finish when `deposit_at_finish` is set.
    pub floor_release_sequence: Vec<String>,
    /// At the end of an auto/assisted run, with a bottle held (the grab macro finished), the
    /// robot stands still and runs `floor_release_sequence` before Finished Done. Off = no
    /// deposit. Never falls back to `release_sequence`.
    pub deposit_at_finish: bool,
    /// Degrees mode: ms to wait after each grab step.
    pub step_ms: Vec<f64>,
    /// Model mode: ms to wait after each pose's ramp (duration_ms) before the next step.
    pub settle_ms: f64,
    /// Pose the arm takes for driving (run start, after a skipped grab, lift-check miss).
    pub stow_pose: String,
    /// The lift check (front ToF) runs after this pose of the grab macro.
    pub lift_check_pose: String,
    /// Model mode: joints woken one at a time, in this order, when the servos are limp.
    pub wake_order: Vec<String>,
    /// ms between two wake steps.
    pub wake_ms: f64,
    /// Degrees per joint (joint order), -1 = keep (pose_source = "degrees" only).
    pub poses: BTreeMap<String, Vec<f64>>,
    /// mm, claw (grip centre) ahead of the axle at the grab pose: the grab geometry. With the
    /// arm model loaded, robotd replaces it by arm_model.json bottle.xy[1].
    pub claw_y_mm: f64,
    /// mm right of the axle line where the claw holds the bottle centre (arm_model.json
    /// bottle.xy[0] in model mode): the approach aims this line at the bottle, not the axle line.
    pub claw_x_mm: f64,
    /// config/arm_model.json, attached by robotd ([`crate::RobotCfg::attach_arm_model`]).
    #[serde(skip)]
    pub model: Option<ArmModel>,
    /// Why the model is missing or unreadable (the grab is refused with this).
    #[serde(skip)]
    pub model_error: Option<String>,
}

impl Default for ArmConfig {
    fn default() -> Self {
        let p = |v: [f64; 6]| v.to_vec();
        let mut poses = BTreeMap::new();
        poses.insert("ready".into(), p([90., 90., 90., 90., 90., 40.]));
        poses.insert("grip_open".into(), p([-1., -1., -1., -1., -1., 40.]));
        poses.insert("reach".into(), p([90., 45., 110., 70., 90., -1.]));
        poses.insert("grip_closed".into(), p([-1., -1., -1., -1., -1., 115.]));
        poses.insert("lift".into(), p([90., 60., 110., 70., 90., -1.]));
        poses.insert("tuck".into(), p([90., 110., 150., 60., 90., -1.]));
        poses.insert("release".into(), p([-1., -1., -1., -1., -1., 40.]));
        let s = |v: &[&str]| v.iter().map(|s| s.to_string()).collect::<Vec<_>>();
        ArmConfig {
            claw_y_mm: 253.0,
            claw_x_mm: 0.0,
            available: false,
            pose_source: PoseSource::Model,
            joint_names: s(&[
                "base",
                "shoulder",
                "elbow",
                "wrist",
                "wrist_roll",
                "gripper",
            ]),
            // robot.toml 2026-11-25 (the team's slider test): wrist pitch = ch4, wrist roll = ch3
            channel: vec![0, 1, 2, 4, 3, 5],
            us_at_0: vec![500.0; 6],
            us_at_180: vec![2500.0; 6],
            min_deg: vec![10., 20., 10., 10., 0., 30.],
            max_deg: vec![170., 160., 170., 170., 180., 72.],
            grip_us: 1250.0,
            pregrab_sequence: Vec::new(),
            grab_sequence: s(&["ready", "grip_open", "reach", "grip_closed", "lift", "tuck"]),
            release_sequence: Vec::new(),
            floor_release_sequence: Vec::new(),
            deposit_at_finish: false,
            step_ms: vec![800., 400., 1000., 600., 800., 1000.],
            settle_ms: 300.0,
            dry_grab_sequence: Vec::new(),
            stow_pose: "tuck".into(),
            lift_check_pose: "lift".into(),
            wake_order: s(&[
                "gripper",
                "wrist_roll",
                "wrist",
                "elbow",
                "shoulder",
                "base",
            ]),
            wake_ms: 800.0,
            poses,
            model: None,
            model_error: None,
        }
    }
}

/// One step of the grab macro: send `us` with a `duration_ms` ramp, then wait `wait_ms`
/// (from the send) before the next step.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct GrabStep {
    pub pose: String,
    pub us: [u16; ARM_CHANNELS],
    pub duration_ms: u32,
    pub wait_ms: u32,
}

impl ArmConfig {
    pub fn model_mode(&self) -> bool {
        self.pose_source == PoseSource::Model
    }

    pub fn validate(&self) -> Result<(), Error> {
        let mut errs = Vec::new();
        let n = self.joint_names.len();
        if n != ARM_CHANNELS {
            errs.push(format!(
                "[arm] joint_names must have {ARM_CHANNELS} entries, has {n}"
            ));
        }
        for (name, len) in [
            ("channel", self.channel.len()),
            ("us_at_0", self.us_at_0.len()),
            ("us_at_180", self.us_at_180.len()),
            ("min_deg", self.min_deg.len()),
            ("max_deg", self.max_deg.len()),
        ] {
            if len != ARM_CHANNELS {
                errs.push(format!(
                    "[arm] {name} must have {ARM_CHANNELS} entries, has {len}"
                ));
            }
        }
        let mut seen = [false; ARM_CHANNELS];
        for &c in &self.channel {
            if (c as usize) >= ARM_CHANNELS {
                errs.push(format!("[arm] channel {c} out of range 0..{ARM_CHANNELS}"));
            } else if seen[c as usize] {
                errs.push(format!("[arm] channel {c} used twice"));
            } else {
                seen[c as usize] = true;
            }
        }
        if !(500.0..=1250.0).contains(&self.grip_us) {
            errs.push(format!(
                "[arm] grip_us {} outside 500..=1250 (1250 = fully closed, never past)",
                self.grip_us
            ));
        }
        for j in 0..self.min_deg.len().min(self.max_deg.len()) {
            if self.min_deg[j] > self.max_deg[j] {
                errs.push(format!("[arm] joint {j}: min_deg > max_deg"));
            }
        }
        for (name, pose) in &self.poses {
            if pose.len() != ARM_CHANNELS {
                errs.push(format!(
                    "[arm.poses] {name} must have {ARM_CHANNELS} entries, has {}",
                    pose.len()
                ));
            }
        }
        if !(self.settle_ms >= 0.0 && self.settle_ms <= 10_000.0) {
            errs.push("[arm] settle_ms must be in 0..=10000".into());
        }
        if !(self.wake_ms >= 0.0 && self.wake_ms <= 10_000.0) {
            errs.push("[arm] wake_ms must be in 0..=10000".into());
        }
        let mut wo = self.wake_order.clone();
        wo.sort();
        let mut jn = self.joint_names.clone();
        jn.sort();
        if wo != jn {
            errs.push(format!(
                "[arm] wake_order must name every joint once ({})",
                self.joint_names.join(", ")
            ));
        }
        if self.pose_source == PoseSource::Degrees {
            for name in &self.grab_sequence {
                if !self.poses.contains_key(name) {
                    errs.push(format!("[arm] grab_sequence names unknown pose \"{name}\""));
                }
            }
            if !self.step_ms.is_empty() && self.step_ms.len() != self.grab_sequence.len() {
                errs.push(format!(
                    "[arm] step_ms has {} entries, grab_sequence has {}",
                    self.step_ms.len(),
                    self.grab_sequence.len()
                ));
            }
        }
        if errs.is_empty() {
            Ok(())
        } else {
            Err(Error::new(errs.join("; ")))
        }
    }

    fn joint_us(&self, j: usize, deg: f64) -> u16 {
        let d = deg.clamp(self.min_deg[j], self.max_deg[j]);
        let us = self.us_at_0[j] + d / 180.0 * (self.us_at_180[j] - self.us_at_0[j]);
        crate::config::to_u16(us)
    }

    /// Degrees mode: degrees per joint -> pulse per channel. `last` = the pulses last sent (0 = never).
    pub fn pose_us(
        &self,
        pose: &[f64],
        last: &[u16; ARM_CHANNELS],
    ) -> Result<[u16; ARM_CHANNELS], Error> {
        self.validate()?;
        if pose.len() != ARM_CHANNELS {
            return Err(Error::new(format!(
                "pose must have {ARM_CHANNELS} entries, has {}",
                pose.len()
            )));
        }
        let ready = self.poses.get("ready");
        let mut out = [0u16; ARM_CHANNELS];
        for (j, &deg) in pose.iter().enumerate() {
            let ch = self.channel[j] as usize;
            out[ch] = if deg >= 0.0 {
                self.joint_us(j, deg)
            } else if last[ch] != 0 {
                last[ch]
            } else {
                match ready.map(|r| r[j]) {
                    Some(r) if r >= 0.0 => self.joint_us(j, r),
                    _ => 0,
                }
            };
        }
        Ok(out)
    }

    /// Degrees mode: a named pose from `[arm.poses]`.
    pub fn named_pose_us(
        &self,
        name: &str,
        last: &[u16; ARM_CHANNELS],
    ) -> Result<[u16; ARM_CHANNELS], Error> {
        let pose = self
            .poses
            .get(name)
            .ok_or_else(|| Error::new(format!("unknown arm pose \"{name}\"")))?;
        self.pose_us(pose, last)
    }

    fn model(&self) -> Result<&ArmModel, Error> {
        self.model.as_ref().ok_or_else(|| {
            Error::new(
                self.model_error
                    .clone()
                    .unwrap_or_else(|| "no arm model loaded (config/arm_model.json)".into()),
            )
        })
    }

    /// Model mode: pose `name` of arm_model.json as pulses by channel, checked, never clamped.
    fn model_step(&self, name: &str) -> Result<GrabStep, Error> {
        self.validate()?;
        let m = self.model()?;
        let p = m.pose(name).ok_or_else(|| {
            Error::new(format!(
                "arm_model.json has no pose \"{name}\" (it has: {})",
                m.pose_names()
            ))
        })?;
        let (lo, hi) = match m.pulse_limits {
            Some([a, b]) => (a.max(PULSE_MIN_US), b.min(PULSE_MAX_US)),
            None => (PULSE_MIN_US, PULSE_MAX_US),
        };
        let mut us = [0u16; ARM_CHANNELS];
        let mut errs = Vec::new();
        for (j, jn) in self.joint_names.iter().enumerate() {
            let Some(mj) = m.joint(jn) else {
                errs.push(format!("arm_model.json has no joint {jn}"));
                continue;
            };
            if self.channel.get(j) != Some(&mj.ch) {
                errs.push(format!(
                    "joint {jn}: arm_model.json ch {} but robot.toml arm.channel says {:?}",
                    mj.ch,
                    self.channel.get(j)
                ));
                continue;
            }
            let Some(&v) = p.us.get(jn) else {
                errs.push(format!("pose {name} has no pulse for {jn}"));
                continue;
            };
            let (a, b) = (mj.min_us.max(lo), mj.max_us.min(hi));
            if !(v.is_finite() && v >= a && v <= b) {
                errs.push(format!(
                    "pose {name}: {jn} {v} us outside {a}..{b} (refused, not clamped)"
                ));
                continue;
            }
            us[mj.ch as usize] = crate::config::to_u16(v);
        }
        if !(p.duration_ms >= 0.0 && p.duration_ms <= 65_535.0) {
            errs.push(format!(
                "pose {name}: duration_ms {} must be in 0..=65535",
                p.duration_ms
            ));
        }
        if let Some(c) = &p.check {
            let unsafe_flag = c.get("safe").and_then(|v| v.as_bool()) == Some(false);
            let short = match (
                c.get("min_clearance_mm").and_then(|v| v.as_f64()),
                m.clearance_mm,
            ) {
                (Some(have), Some(need)) => have < need,
                _ => false,
            };
            if unsafe_flag || short {
                errs.push(format!(
                    "pose {name}: armgeo check says UNSAFE ({c}): fix arm_model.json first"
                ));
            }
        }
        if !errs.is_empty() {
            return Err(Error::new(errs.join("; ")));
        }
        let d = p.duration_ms.round() as u32;
        Ok(GrabStep {
            pose: name.into(),
            us,
            duration_ms: d,
            wait_ms: d + self.settle_ms.round() as u32,
        })
    }

    /// A named pose as a step. Model mode: the model's pulses and duration. Degrees mode:
    /// `[arm.poses]` with "keep" from `last`, waiting `wait_ms` (ramp 3/4 of it).
    pub fn named_step(
        &self,
        name: &str,
        last: &[u16; ARM_CHANNELS],
        wait_ms: u32,
    ) -> Result<GrabStep, Error> {
        match self.pose_source {
            PoseSource::Model => self.model_step(name),
            PoseSource::Degrees => Ok(GrabStep {
                pose: name.into(),
                us: self.named_pose_us(name, last)?,
                duration_ms: wait_ms * 3 / 4,
                wait_ms,
            }),
        }
    }

    /// The grab macro (`grab_sequence`). Degrees mode: `step_ms` waits ("keep" resolved step
    /// by step starting from nothing sent; a missing `step_ms` entry means 800 ms).
    pub fn grab_macro(&self) -> Result<Vec<GrabStep>, Error> {
        self.validate()?;
        if self.model_mode() {
            return self.model_macro(&self.grab_sequence, "grab_sequence");
        }
        let mut last = [0u16; ARM_CHANNELS];
        let mut steps = Vec::new();
        for (i, name) in self.grab_sequence.iter().enumerate() {
            let wait = self.step_ms.get(i).copied().unwrap_or(800.0);
            let step = self.named_step(name, &last, crate::config::s_to_ms(wait / 1000.0))?;
            last = step.us;
            steps.push(step);
        }
        Ok(steps)
    }

    /// Drive-in mode's pre-grab macro (`pregrab_sequence`, model mode). Empty list = no steps.
    pub fn pregrab_macro(&self) -> Result<Vec<GrabStep>, Error> {
        self.validate()?;
        if self.pregrab_sequence.is_empty() {
            return Ok(Vec::new());
        }
        if !self.model_mode() {
            return Err(Error::new("pregrab_sequence needs pose_source = \"model\""));
        }
        self.model_macro(&self.pregrab_sequence, "pregrab_sequence")
    }

    /// The dry-run macro: `dry_grab_sequence` in model mode when set, else the grab macro.
    pub fn dry_macro(&self) -> Result<Vec<GrabStep>, Error> {
        if self.model_mode() && !self.dry_grab_sequence.is_empty() {
            return self.model_macro(&self.dry_grab_sequence, "dry_grab_sequence");
        }
        self.grab_macro()
    }

    pub fn release_macro(&self) -> Result<Vec<GrabStep>, Error> {
        self.validate()?;
        if !self.model_mode() {
            return Err(Error::new("release_sequence needs pose_source = \"model\""));
        }
        self.model_macro(&self.release_sequence, "release_sequence")
    }

    /// The floor set-down macro (`floor_release_sequence`, model mode only), from the carry pose.
    pub fn floor_release_macro(&self) -> Result<Vec<GrabStep>, Error> {
        self.validate()?;
        if !self.model_mode() {
            return Err(Error::new(
                "floor_release_sequence needs pose_source = \"model\"",
            ));
        }
        self.model_macro(&self.floor_release_sequence, "floor_release_sequence")
    }

    fn model_macro(&self, names: &[String], key: &str) -> Result<Vec<GrabStep>, Error> {
        if names.is_empty() {
            return Err(Error::new(format!("[arm] {key} is empty")));
        }
        if self.model.is_none() {
            // one reason, not one copy per step
            return Err(self.model_step(&names[0]).unwrap_err());
        }
        let mut errs = Vec::new();
        let mut steps = Vec::new();
        for name in names {
            match self.model_step(name) {
                Ok(s) => steps.push(s),
                Err(e) => errs.push(e.0),
            }
        }
        if errs.is_empty() {
            Ok(steps)
        } else {
            Err(Error::new(errs.join("; ")))
        }
    }

    /// Model mode: the gripper's open pulse from arm_model.json (inside its limits), if given.
    pub fn gripper_open(&self) -> Option<(usize, u16)> {
        let m = self.model.as_ref()?;
        let j = m.joint("gripper")?;
        let v = j.open_us?;
        (v >= j.min_us.max(PULSE_MIN_US) && v <= j.max_us.min(PULSE_MAX_US))
            .then(|| (j.ch as usize, crate::config::to_u16(v)))
    }

    /// Limp servos: `first` split into one step per joint in `wake_order` (the joints not yet
    /// woken stay 0 = off), `wake_ms` apart, no ramp (a limp joint has no known start). The
    /// last wake step holds the whole of `first`.
    pub fn wake_steps(&self, first: &GrabStep) -> Vec<GrabStep> {
        let mut us = [0u16; ARM_CHANNELS];
        let mut out = Vec::new();
        for jn in &self.wake_order {
            let Some(j) = self.joint_names.iter().position(|n| n == jn) else {
                continue;
            };
            let ch = self.channel[j] as usize;
            us[ch] = first.us[ch];
            out.push(GrabStep {
                pose: format!("wake {jn}"),
                us,
                duration_ms: 0,
                wait_ms: self.wake_ms.round() as u32,
            });
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn deg() -> ArmConfig {
        ArmConfig {
            pose_source: PoseSource::Degrees,
            ..ArmConfig::default()
        }
    }

    #[test]
    fn pose_to_us_with_channel_map() {
        let a = deg();
        let us = a.named_pose_us("ready", &[0; 6]).unwrap();
        // 90 deg -> 1500 us; gripper 40 deg -> 500 + 40/180*2000 = 944.4 -> 944 (channel 5).
        assert_eq!(us, [1500, 1500, 1500, 1500, 1500, 944]);
        let reach = a.named_pose_us("reach", &us).unwrap();
        // shoulder (joint 1, channel 1) 45 deg -> 1000 us; base 90 on channel 0.
        assert_eq!(reach[1], 1000);
        assert_eq!(reach[0], 1500);
        // elbow 110 -> 500 + 110/180*2000 = 1722.2 -> 1722
        assert_eq!(reach[2], 1722);
        // wrist pitch (joint 3) 70 deg -> 1278 on channel 4
        assert_eq!(reach[4], 1278);
        // gripper keep (-1) -> last sent value
        assert_eq!(reach[5], 944);
    }

    #[test]
    fn keep_without_history_uses_ready() {
        let a = deg();
        let us = a.named_pose_us("grip_closed", &[0; 6]).unwrap();
        // joints kept but never sent -> their ready value (90 deg = 1500)
        assert_eq!(us[0], 1500);
        // gripper 115 -> clamped to max 72 -> 500 + 72/180*2000 = 1300
        assert_eq!(us[5], 1300);
    }

    #[test]
    fn clamping_to_joint_limits() {
        let a = deg();
        let us = a.pose_us(&[0., 200., 90., 90., 90., 0.], &[0; 6]).unwrap();
        // base min 10 deg -> 611 (channel 0); shoulder max 160 -> 2278 (channel 1); gripper min 30 -> 833
        assert_eq!(us[0], 611);
        assert_eq!(us[1], 2278);
        assert_eq!(us[5], 833);
    }

    #[test]
    fn grab_macro_resolves_keep_in_order() {
        let a = deg();
        let m = a.grab_macro().unwrap();
        assert_eq!(m.len(), 6);
        assert_eq!(m[0].pose, "ready");
        assert_eq!(m[1].us[0..5], m[0].us[0..5]); // grip_open keeps the arm joints
        assert_eq!(m[3].us[5], 1300); // grip_closed
        assert_eq!(m[4].us[5], 1300); // lift keeps the closed gripper
        assert_eq!(m.iter().map(|s| s.wait_ms).sum::<u32>(), 4600);
        assert_eq!(m[2].duration_ms, 750); // 3/4 of 1000
    }

    #[test]
    fn bad_arm_config_is_named() {
        let mut a = deg();
        a.grab_sequence.push("wave".into());
        a.channel[0] = 1;
        let e = a.validate().unwrap_err();
        assert!(e.0.contains("wave"), "{e}");
        assert!(e.0.contains("channel 1 used twice"), "{e}");
    }

    pub(crate) const MODEL: &str = r#"{
      "version": 1,
      "pulse_limits": [400, 2700],
      "clearance_mm": 15,
      "joints": [
        {"name": "base", "ch": 0, "zero_us": 2100, "sign": 1, "min_us": 1200, "max_us": 2700, "origin": [9.5, 106.25, 39], "axis": [0,0,1]},
        {"name": "shoulder", "ch": 1, "min_us": 900, "max_us": 2400},
        {"name": "elbow", "ch": 2, "min_us": 700, "max_us": 2400},
        {"name": "wrist", "ch": 4, "min_us": 500, "max_us": 2500},
        {"name": "wrist_roll", "ch": 3, "min_us": 500, "max_us": 2500},
        {"name": "gripper", "ch": 5, "open_us": 500, "closed_us": 1280, "min_us": 500, "max_us": 1300}
      ],
      "bottle": {"radius_mm": 33, "height_mm": 200, "xy": [9.5, 420]},
      "poses": [
        {"name": "ready", "us": {"base": 2100, "shoulder": 1500, "elbow": 1930, "wrist": 1500, "wrist_roll": 850, "gripper": 500}, "duration_ms": 3000, "bottle": false,
         "check": {"tip": [0, 0, 0], "min_clearance_mm": 41.2, "worst": "forearm vs deck"}},
        {"name": "reach", "us": {"base": 2100, "shoulder": 2300, "elbow": 1930, "wrist": 1500, "wrist_roll": 850, "gripper": 500}, "duration_ms": 2500},
        {"name": "close", "us": {"base": 2100, "shoulder": 2300, "elbow": 1930, "wrist": 1500, "wrist_roll": 850, "gripper": 1280}, "duration_ms": 1500},
        {"name": "lift", "us": {"base": 2100, "shoulder": 2000, "elbow": 1930, "wrist": 1500, "wrist_roll": 850, "gripper": 1280}, "duration_ms": 2000},
        {"name": "carry", "us": {"base": 2100, "shoulder": 1500, "elbow": 1930, "wrist": 1500, "wrist_roll": 850, "gripper": 1280}, "duration_ms": 3000},
        {"name": "too_far", "us": {"base": 2100, "shoulder": 2500, "elbow": 1930, "wrist": 1500, "wrist_roll": 850, "gripper": 500}, "duration_ms": 2000},
        {"name": "no_roll", "us": {"base": 2100, "shoulder": 1500, "elbow": 1930, "wrist": 1500, "gripper": 500}, "duration_ms": 2000},
        {"name": "hits_deck", "us": {"base": 2100, "shoulder": 1500, "elbow": 1930, "wrist": 1500, "wrist_roll": 850, "gripper": 500}, "duration_ms": 2000,
         "check": {"min_clearance_mm": 4.0, "worst": "claw vs deck"}}
      ]
    }"#;

    pub(crate) fn model_cfg() -> ArmConfig {
        let mut a = ArmConfig {
            grab_sequence: ["ready", "reach", "close", "lift", "carry"]
                .iter()
                .map(|s| s.to_string())
                .collect(),
            stow_pose: "carry".into(),
            ..ArmConfig::default()
        };
        a.model = Some(ArmModel::from_json_str(MODEL).unwrap());
        a
    }

    #[test]
    fn model_poses_by_channel_with_duration_and_settle() {
        let a = model_cfg();
        let m = a.grab_macro().unwrap();
        assert_eq!(m.len(), 5);
        // channel order: base 0, shoulder 1, elbow 2, roll 3, wrist pitch 4, gripper 5
        assert_eq!(m[0].us, [2100, 1500, 1930, 850, 1500, 500]);
        assert_eq!(m[0].duration_ms, 3000);
        assert_eq!(m[0].wait_ms, 3300); // + settle_ms 300
        assert_eq!(m[2].us[5], 1280);
        assert_eq!(m[1].duration_ms, 2500);
    }

    #[test]
    fn model_refuses_never_clamps() {
        let mut a = model_cfg();
        // shoulder 2500 > its max 2400
        a.grab_sequence = vec!["ready".into(), "too_far".into()];
        let e = a.grab_macro().unwrap_err();
        assert!(e.0.contains("shoulder 2500 us outside 900..2400"), "{e}");
        // missing joint
        a.grab_sequence = vec!["no_roll".into()];
        assert!(
            a.grab_macro()
                .unwrap_err()
                .0
                .contains("no pulse for wrist_roll")
        );
        // unknown name lists the model's names
        a.grab_sequence = vec!["lower".into()];
        let e = a.grab_macro().unwrap_err();
        assert!(
            e.0.contains("no pose \"lower\"") && e.0.contains("ready, reach"),
            "{e}"
        );
        // armgeo said unsafe
        a.grab_sequence = vec!["hits_deck".into()];
        assert!(a.grab_macro().unwrap_err().0.contains("UNSAFE"));
        // channel map differs from robot.toml
        let mut b = model_cfg();
        b.channel = vec![0, 1, 2, 3, 4, 5];
        assert!(b.grab_macro().unwrap_err().0.contains("arm.channel"));
        // no model at all: the stored reason
        let mut c = model_cfg();
        c.model = None;
        c.model_error = Some("config/arm_model.json not found".into());
        assert_eq!(
            c.grab_macro().unwrap_err().0,
            "config/arm_model.json not found"
        );
    }

    #[test]
    fn model_json_errors_are_named() {
        let bad = MODEL.replace(r#""ch": 4,"#, r#""ch": 0,"#);
        assert!(
            ArmModel::from_json_str(&bad)
                .unwrap_err()
                .0
                .contains("ch 0 used twice")
        );
        let bad = MODEL.replace(
            r#""min_us": 1200, "max_us": 2700"#,
            r#""min_us": 1200, "max_us": 2800"#,
        );
        assert!(
            ArmModel::from_json_str(&bad)
                .unwrap_err()
                .0
                .contains("2800")
        );
        assert!(ArmModel::from_json_str("{").is_err());
    }

    #[test]
    fn wake_one_joint_at_a_time() {
        let a = model_cfg();
        let first = a.grab_macro().unwrap().remove(0);
        let w = a.wake_steps(&first);
        assert_eq!(w.len(), 6);
        assert_eq!(w[0].pose, "wake gripper");
        assert_eq!(w[0].us, [0, 0, 0, 0, 0, 500]);
        assert_eq!(w[1].us, [0, 0, 0, 850, 0, 500]); // wrist_roll = ch3
        assert_eq!(w[2].us, [0, 0, 0, 850, 1500, 500]); // wrist pitch = ch4
        assert_eq!(w[5].us, first.us);
        assert!(w.iter().all(|s| s.duration_ms == 0 && s.wait_ms == 800));
    }

    #[test]
    fn gripper_open_from_model() {
        assert_eq!(model_cfg().gripper_open(), Some((5, 500)));
        assert_eq!(deg().gripper_open(), None);
    }
}
