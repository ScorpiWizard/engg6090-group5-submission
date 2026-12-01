//! The run state machine. robotd feeds it inputs with a monotonic time and executes the outputs.
//! See the crate docs for the behaviour.

use serde::Serialize;

use crate::arm::{ARM_CHANNELS, GrabStep};
use std::collections::VecDeque;

use crate::config::{OnNoArm, RobotCfg, ScanMode, s_to_ms, to_u16};
use crate::geom::{BottleRange, camera_to_axle_bearing};
use crate::leg::{LegCmd, LegKind, LegResult, Stop};
use crate::route::{Plan, PlannedLeg, Route, TURN_MAX_DIST_MM};

/// Message when the arm cannot be used.
pub const ARM_UNAVAILABLE: &str = "arm unavailable: servo driver (PCA9685) not detected";
/// The runner's own watchdog: no LegDone within timeout_ms + this -> abort, treat as Timeout.
pub const LEG_WATCHDOG_MARGIN_S: f64 = 2.0;
/// Within this axle bearing the front ToF beam is taken to see the bottle (its range is used).
pub const FRONT_BEAM_DEG: f32 = 10.0;
/// A Refused LegDone this soon after a GyroCalibrate is retried once (ESP32 still calibrating).
pub const REFUSED_AFTER_CAL_S: f64 = 1.5;
/// Seconds ArmAvailable(false) must last before the approach/grab treats the arm as missing.
pub const ARM_DEBOUNCE_S: f64 = 1.0;
/// Seconds without a light reading during a red wait before the run pauses (vision dead).
pub const VISION_DEAD_S: f64 = 10.0;
/// mm: approach ending this close to the grab point still grabs; also the approach max_dist slack.
pub const APPROACH_SLACK_MM: f64 = 40.0;
/// Front reading (mm, along the beam) at or above which the post-grab back-off is skipped.
const BACK_CLEAR_MM: f64 = 250.0;
/// A red wait with fresh "no lamp" readings this long pauses for the operator.
const NO_LAMP_MAX_S: f64 = 20.0;
/// A re-sent Distance leg with this little left counts as done.
const DIST_DONE_MM: f32 = 20.0;
/// A retreat that moved less than this does not rescan/approach (side veto, stuck).
const RETREAT_MIN_MM: i32 = 100;
/// Lift check: front readings to take after the lift pose, and how long to wait for them.
const LIFT_CHECK_N: usize = 5;
const LIFT_CHECK_TIMEOUT_S: f64 = 1.5;
/// Lift check: a reading below the grab reading + this is the bottle still standing in front, even
/// when that is above lift_check_mm (claw_y 364 puts the grab reading at ~132 mm, above the old 120).
const LIFT_CHECK_MARGIN_MM: f64 = 40.0;
/// Drive-in: a front reading younger than this counts at the end of the approach.
const DRIVE_IN_FRESH_S: f64 = 0.5;
/// Drive-in left below this: no drive-in leg (already there).
const DRIVE_IN_MIN_MM: f64 = 5.0;
/// Source label of a camera-range approach anchor.
const CAMERA_RANGE: &str = "camera range";
/// Drive-in: total travel cap of a camera-range-only approach (see Runner::far_budget).
const APPROACH_FAR_MAX_MM: f64 = 1500.0;
/// Drive-in: a camera-range-only approach is not continued with less budget than this left.
const APPROACH_CONTINUE_MIN_MM: f64 = 50.0;
/// Close ScanAim (Step::CentreScan): max range = expected front reading + this.
const CENTRE_SCAN_RANGE_MARGIN_MM: f64 = 150.0;
/// Centre scan: smaller heading trims are not sent (the turn controller's own error).
const CENTRE_TRIM_MIN_DEG: f32 = 0.3;
/// Pi-side sweep view: band of the run around the closest reading (= turn.scan_band_mm).
const SCAN_VIEW_BAND_MM: f32 = 15.0;
/// Drive-in: approach legs per attempt at most (first + continuations).
const APPROACH_MAX_LEGS: u32 = 4;
/// Drive-in: the leg's front-reading backstop sits this far below the grab reading (the leg
/// itself ends on max_dist_mm, the encoders).
const DRIVE_IN_BACKSTOP_MM: f64 = 15.0;
/// Bearings smaller than this need no approach turn. The approach and drive-in legs are object
/// stops, which hold the aimed heading on the ESP32 (no snap to the 90 deg grid), so this can be
/// below [heading] snap_window_deg (vision pick budget 2026-11-25: 3 deg left ~20 mm of claw error).
pub const MIN_APPROACH_TURN_DEG: f32 = 1.0;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Mode {
    Auto,
    Assisted,
    Manual,
}

/// Traffic light as vision reports it. \`None\` = no lamp seen (treated as unknown).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum LightState {
    Red,
    Green,
    None,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Command {
    Stop,
    Pause,
    Resume,
    Next,
    Grab,
    /// Dry run of the grab (`{"t":"grab","dry":true}`): manual mode only. No bottle search, no
    /// approach drive, no bottle checks (lift check off); the same arm sequence in place with
    /// the same timing, each step logged.
    GrabDry,
}

/// Inputs. Ages are how old the reading already was when robotd passed it in.
#[derive(Debug, Clone, PartialEq)]
pub enum In {
    /// Call at ~10 Hz so timers (watchdog, grab steps, light waits, run limit) advance.
    Tick,
    /// Encoder travel (mm, signed, + = forward) of the leg in flight, sent right BEFORE
    /// `In::EspReset`: a Distance-stop leg is re-sent with only the rest.
    LegTravel {
        mm: f32,
    },
    LegDone {
        id: u16,
        result: LegResult,
        dist_mm: i32,
        yaw_deg: f32,
        ms: u32,
    },
    Light {
        state: LightState,
        age_ms: u32,
    },
    /// Vision bottle line: camera bearing (+ = left) and the optional camera-to-bottle range.
    /// `clipped`: the box touches a frame edge (vision "clipped" left|right|both; bearing biased
    /// inward, range unreliable). Clipped samples count as found but are never aimed at.
    Bottle {
        found: bool,
        bearing_deg: Option<f32>,
        dist_mm: Option<f32>,
        age_ms: u32,
        clipped: bool,
    },
    /// Latest axle-frame front distance if robotd knows it (logged at the approach).
    FrontMm(Option<u16>),
    /// Latest raw side ToF readings (sensor mm, along the beam; >= 4000 = no target), None =
    /// no fresh reading. Used by the end-hallway 180 to pick the side with more room.
    SideMm {
        left: Option<u16>,
        right: Option<u16>,
    },
    Cmd(Command),
    ArmAvailable(bool),
    LinkLost,
    /// Telemetry heading, deg, + = left, since the ESP32's last ZeroHeading (or boot). ~10 Hz.
    Yaw {
        deg: f32,
    },
    /// The ESP32 rebooted mid-run (robotd saw t_ms jump back / an unrequested Hello).
    EspReset,
    /// ESP32 telemetry status SERVOS_ON (false = limp or unknown). Model mode: limp servos are
    /// woken one joint at a time before the first grab pose, and stow moves are not sent.
    ServosOn(bool),
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Level {
    Info,
    Warn,
    Error,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
#[serde(tag = "result", content = "reason", rename_all = "snake_case")]
pub enum RunResult {
    Done,
    Failed(String),
    Stopped,
}

/// Outputs, in the order robotd must execute them.
#[derive(Debug, Clone, PartialEq)]
pub enum Out {
    SendLeg(LegCmd),
    /// Controlled stop of the current leg (protocol LegAbort).
    AbortLeg,
    /// Hard stop (protocol Stop).
    StopAll,
    ArmPose {
        us: [u16; ARM_CHANNELS],
        duration_ms: u16,
        /// Pose name ("wake <joint>" for a wake step).
        pose: String,
        /// [step, of] (1-based) for grab macro steps, None for stow moves.
        step: Option<[u16; 2]>,
    },
    /// Emitted whenever state, leg, index or message changes (robotd's run_state push).
    State(RunStatus),
    /// Human-readable event for the recorder.
    Log {
        level: Level,
        text: String,
    },
    /// Gyro bias calibration (protocol GyroCalibrate{ms}); the robot is still and stays still
    /// for ms + 300 ms (no leg is sent meanwhile).
    GyroCalibrate {
        ms: u16,
    },
    /// Zero the integrated heading (protocol ZeroHeading); sent after the start calibration.
    ZeroHeading,
    /// The run is over; later inputs are ignored until the next start().
    Finished {
        result: RunResult,
    },
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum RunState {
    Idle,
    Running,
    Paused,
    WaitingLight,
    ApproachBottle,
    Grabbing,
    Returning,
    Done,
    Failed,
}

/// Snapshot for robotd's run_state push (robotd adds "t" and run_id).
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct RunStatus {
    pub state: RunState,
    /// Route id of the current step (leg name, "approach", "approach.turn" or "grab").
    pub leg: Option<String>,
    pub mode: Mode,
    /// Driving time so far: paused time, assisted "press Next" waits and red-light wait excluded.
    pub elapsed_s: f64,
    pub red_wait_s: f64,
    /// Lab score time: wall time since start minus red-light wait (pauses, Next waits and
    /// calibration holds included). `max_run_s` limits this.
    pub scored_s: f64,
    /// 0-based index of the current step in the plan; == legs_total when finished.
    pub leg_index: usize,
    /// Steps in the plan (legs + approach turn + approach + grab).
    pub legs_total: usize,
    pub message: Option<String>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Phase {
    Inbound,
    Return,
}

#[derive(Debug, Clone)]
enum Step {
    Leg(PlannedLeg, Phase),
    ApproachTurn,
    /// ScanAim with the front ToF (after a miss: Reverse first, then ScanAim).
    ApproachScan,
    ApproachStraight,
    /// Drive-in mode: a second, close ScanAim at the pre-grab stop (arm at rest) that re-centres
    /// the heading on the stand before the jaws go in ([bottle] centre_scan).
    CentreScan,
    /// Drive-in mode: the pre-grab arm macro (jaws open at grip height) after the approach
    /// stopped drive_in_mm short of the grab spot.
    PreGrab,
    /// Drive-in mode: Straight Distance on the wheel encoders to the grab spot.
    DriveIn,
    Grab,
    /// Reverse off the bottle/wall before the 180 (finding 27).
    ApproachBack,
    /// [arm] deposit_at_finish: after the last return leg (the start zone), robot standing still,
    /// the floor set-down macro (`floor_release_sequence`) when a bottle is held.
    Deposit,
}

impl Step {
    fn name(&self) -> String {
        match self {
            Step::Leg(l, _) => l.cmd.name.clone(),
            Step::ApproachTurn => "approach.turn".into(),
            Step::ApproachScan => "approach.scan".into(),
            Step::ApproachStraight => "approach".into(),
            Step::CentreScan => "approach.centre".into(),
            Step::PreGrab => "pregrab".into(),
            Step::DriveIn => "drive_in".into(),
            Step::Grab => "grab".into(),
            Step::ApproachBack => "approach.back".into(),
            Step::Deposit => "deposit".into(),
        }
    }
    /// Assisted mode asks for Next before this step.
    fn needs_confirm(&self) -> bool {
        !matches!(
            self,
            Step::ApproachStraight | Step::ApproachScan | Step::CentreScan | Step::ApproachBack
        )
    }
    fn is_light(&self) -> bool {
        matches!(self, Step::Leg(l, _) if l.traffic_light)
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum AbortWhy {
    Red,
    Pause,
    NoLight,
}

#[derive(Debug, Clone)]
struct InFlight {
    wire_id: u16,
    name: String,
    sent_at: f64,
    timeout_ms: u32,
    abort: Option<AbortWhy>,
    light: bool,
    /// sent with no light reading (go_if_light_unknown): the light timeout does not apply
    blind: bool,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum PauseWhy {
    Operator,
    LinkLost,
    EspReset,
    VisionDead,
    ArmLost,
    /// Red wait with the lamp out of view (fresh "none" readings) for NO_LAMP_MAX_S.
    NoLamp,
    /// A Turn ended TooClose (side wall within the spin clearance).
    SideWall,
}

/// Gyro calibration: optional settle wait (emit at, why), then the hold until `until`.
#[derive(Debug, Clone)]
struct Cal {
    emit_at: Option<(f64, String)>,
    until: f64,
    zero: bool,
}

#[derive(Debug, Clone, Copy)]
struct BottleSample {
    at: f64,
    found: bool,
    /// camera bearing, deg, + = left
    bearing: Option<f32>,
    /// camera-to-bottle range, mm
    dist: Option<f32>,
    /// box touches a frame edge: found, but no bearing or range is taken from it
    clipped: bool,
}

impl BottleSample {
    /// Found and not clipped: its bearing and range may be used for aiming.
    fn aimable(&self) -> bool {
        self.found && !self.clipped
    }
}

#[derive(Debug, Clone, Copy)]
struct GrabProg {
    /// the drive-in pre-grab macro (no lift check)
    pre: bool,
    /// the finish deposit macro (floor_release_sequence; no lift check)
    deposit: bool,
    i: usize,
    next_at: f64,
    /// when the lift pose was sent / the lift check started / it passed
    lift_at: Option<f64>,
    check_from: Option<f64>,
    checked: bool,
}

/// The run brain. One per robotd; \`start\` resets it for each run.
#[derive(Debug, Clone)]
pub struct Runner {
    cfg: RobotCfg,
    route_name: String,
    plan: Plan,
    grab_steps: Result<Vec<GrabStep>, String>,
    /// dry run macro (`dry_grab_sequence`, or the grab macro when that is empty)
    dry_steps: Result<Vec<GrabStep>, String>,
    /// the finish deposit macro (`floor_release_sequence`)
    floor_steps: Result<Vec<GrabStep>, String>,
    /// The grab macro of this run finished (lift check passed or off): the claw holds the bottle
    /// until the deposit sets it down.
    bottle_held: bool,
    /// The deposit macro was sent at least once this run (a restart after Resume skips the
    /// carry-pose check: the arm is somewhere along the set-down).
    deposit_started: bool,
    /// The deposit macro finished this run.
    deposited: bool,
    arm_available: bool,

    mode: Mode,
    started: bool,
    start_s: f64,
    end_s: Option<f64>,
    result: Option<RunResult>,

    steps: Vec<Step>,
    idx: usize,
    attempt: u8,
    cur: Option<LegCmd>,
    confirmed: bool,
    awaiting_confirm: bool,
    in_flight: Option<InFlight>,
    paused: Option<PauseWhy>,

    waiting_light: bool,
    red_since: Option<f64>,
    red_total: f64,
    unknown_since: Option<f64>,
    /// Non-driving time (paused, waiting for Next, arm wait in assisted, red wait), as one
    /// union so overlaps count once. Sampled at each call: the state after a call holds
    /// until the next call.
    hold_total: f64,
    hold_t: f64,
    holding: bool,

    arm_blocked: Option<String>,
    grab: Option<GrabProg>,
    /// The grab macro being run (wake steps + grab_sequence).
    grab_run: Vec<GrabStep>,
    /// The current manual grab is a dry run.
    dry: bool,
    /// ESP32 SERVOS_ON (In::ServosOn).
    servos_on: bool,
    manual_busy: bool,
    note: Option<String>,

    light: Option<(LightState, f64)>,
    /// (observed at, found, bearing) within the last bottle_window_s.
    bottle: VecDeque<BottleSample>,
    front_at: f64,
    /// Gyro calibration hold: (until, send ZeroHeading after).
    cal: Option<Cal>,
    /// When the last leg ended (LegDone or watchdog); -inf before the first.
    leg_end_at: f64,
    /// latest telemetry yaw (raw ESP32 frame) and the offset to the run frame
    yaw: Option<f32>,
    frame_offset: f32,
    /// absolute run-frame target per step (Turn legs)
    turn_targets: Vec<Option<f32>>,
    cur_target: Option<f32>,
    sent_once: bool,
    /// remaining angle from the last LegDone of the current turn (target - turned)
    turn_rem_done: Option<f32>,
    resume_wait_until: Option<f64>,
    light_lost: bool,
    gate_blind: bool,
    arm_lost_at: Option<f64>,
    last_us: [u16; ARM_CHANNELS],
    hold_until: Option<f64>,
    last_cal_at: f64,
    refused_retry: bool,
    red_cal_done: bool,
    approach_cal_done: bool,
    grab_skipped: bool,
    front_mm: Option<u16>,
    /// Latest In::SideMm (left, right) and when it came.
    side_mm: (Option<u16>, Option<u16>),
    side_at: f64,
    next_wire: u16,
    last_sent: Option<RunStatus>,
    /// A light-phase leg ended while the light was red (or silent past light_timeout_ms):
    /// the next step waits for a fresh green.
    light_hold: bool,
    /// Paused time (outside red waits), excluded from the max_run_s limit.
    pause_total: f64,
    pausing: bool,
    /// The light leg's turn has been sent: reds no longer gate or abort anything.
    light_passed: bool,
    /// The light leg itself ended Done after leaving on green, with no red since: its turn may
    /// go when the lamp is out of the camera's view close up (maze-robust 2026-11-26).
    light_leg_green: bool,
    red_ignored_logged: bool,
    /// First fresh "no lamp" reading of the current red wait.
    no_lamp_since: Option<f64>,
    /// Resume after the no-lamp pause: the next light gate goes.
    resume_go_light: bool,
    /// A Reverse was interrupted (Pause / ESP32 reset / link loss): never re-sent.
    skip_reverse: bool,
    /// Name of the turn that stopped TooClose (PauseWhy::SideWall).
    side_wall_turn: String,
    /// The current approach follows a ScanAim that ended Done (Stop::Object, not Confirmed).
    scan_aimed: bool,
    /// Last In::LegTravel (mm, at).
    leg_travel: Option<(f32, f64)>,
    /// Recent front readings (at, axle mm) for the lift check.
    fronts: VecDeque<(f64, u16)>,
    /// Bottle approach retries used (at most 1) and a Reverse pending before the rescan.
    approach_retry: u8,
    retreat_pending: bool,
    /// ScanAim max_range_mm for the next scan.
    scan_range_mm: f64,
    /// Axle distance of the closest ScanAim reading (fallback for the approach max_dist).
    scan_front_axle: Option<f64>,
    /// The current light step was sent on a green (or a deliberate blind go): a re-send after
    /// Pause / ESP32 reset / link loss only waits if the light is red again (item 6).
    light_departed: bool,
    /// The first approach turn had a camera bearing (scan_mode retry skips the first ScanAim).
    had_bearing: bool,
    /// The approach missed (grab skipped after the retry): back off before the 180.
    approach_missed: bool,
    /// Front reading the approach stops at, and its source (see RobotCfg::grab_reading).
    grab_reading: f64,
    grab_reading_src: String,
    /// Drive-in mode: the pre-grab macro, the front reading the approach stops at (drive_in_mm
    /// short of the grab) and why the lift check is off (None = on).
    pregrab_steps: Result<Vec<GrabStep>, String>,
    standoff_reading: f64,
    lift_skip: Option<String>,
    /// Drive-in mode: approach anchor (axle mm of the bottle CENTRE, source) when the approach
    /// leg was sent, and whether its max_dist is the exact encoder finish (no slack).
    approach_anchor: Option<(f64, &'static str)>,
    /// Drive-in distance still to go (mm), set when the approach ends (and after an ESP32 reset).
    drive_in_left: Option<f64>,
    /// Drive-in mode, camera range only (front ToF saw nothing yet): (travel budget mm, mm
    /// travelled so far) for the approach legs of this attempt. A camera range alone never sets
    /// the pre-grab stop: the approach drives on toward the bearing until the front ToF confirms
    /// the stand (2026-11-26: a 3x short camera range stopped the robot ~0.7 m short).
    approach_far: Option<(f64, f64)>,
    /// Approach legs sent in this attempt (continuations after a camera-range-only leg).
    approach_legs: u32,
    /// (heading deg, front axle mm) pairs seen during the current ScanAim (10 Hz telemetry):
    /// the Pi's own view of the sweep runs for the log.
    scan_view: Vec<(f32, f32)>,
}

impl Runner {
    /// \`cfg.arm.available\` is the starting arm state until robotd sends \`In::ArmAvailable\`.
    pub fn new(route: &Route, cfg: RobotCfg) -> Self {
        let plan = route.expand(&cfg.run);
        let grab_steps = cfg.arm.grab_macro().map_err(|e| e.0);
        let dry_steps = cfg.arm.dry_macro().map_err(|e| e.0);
        let floor_steps = cfg.arm.floor_release_macro().map_err(|e| e.0);
        let arm_available = cfg.arm.available;
        let (grab_reading, grab_reading_src) = cfg.grab_reading();
        let pregrab_steps = cfg.arm.pregrab_macro().map_err(|e| e.0);
        let standoff_reading = if cfg.drive_in() {
            cfg.standoff_reading(grab_reading).0
        } else {
            grab_reading
        };
        let lift_skip = cfg.lift_check_skip(grab_reading);
        let mut r = Runner {
            pregrab_steps,
            standoff_reading,
            lift_skip,
            approach_anchor: None,
            drive_in_left: None,
            approach_far: None,
            approach_legs: 0,
            scan_view: Vec::new(),
            cfg,
            route_name: route.name.clone(),
            plan,
            grab_steps,
            dry_steps,
            floor_steps,
            bottle_held: false,
            deposit_started: false,
            deposited: false,
            arm_available,
            mode: Mode::Auto,
            started: false,
            start_s: 0.0,
            end_s: None,
            result: None,
            steps: Vec::new(),
            idx: 0,
            attempt: 0,
            cur: None,
            confirmed: false,
            awaiting_confirm: false,
            in_flight: None,
            paused: None,
            waiting_light: false,
            red_since: None,
            red_total: 0.0,
            unknown_since: None,
            hold_total: 0.0,
            hold_t: 0.0,
            holding: false,
            arm_blocked: None,
            grab: None,
            grab_run: Vec::new(),
            dry: false,
            servos_on: false,
            manual_busy: false,
            note: None,
            light: None,
            bottle: VecDeque::new(),
            front_at: 0.0,
            cal: None,
            leg_end_at: f64::NEG_INFINITY,
            yaw: None,
            frame_offset: 0.0,
            turn_targets: Vec::new(),
            cur_target: None,
            sent_once: false,
            turn_rem_done: None,
            resume_wait_until: None,
            light_lost: false,
            gate_blind: false,
            arm_lost_at: None,
            last_us: [0; ARM_CHANNELS],
            hold_until: None,
            last_cal_at: f64::NEG_INFINITY,
            refused_retry: false,
            red_cal_done: false,
            approach_cal_done: false,
            grab_skipped: false,
            front_mm: None,
            side_mm: (None, None),
            side_at: f64::NEG_INFINITY,
            next_wire: 1,
            last_sent: None,
            light_hold: false,
            pause_total: 0.0,
            pausing: false,
            approach_retry: 0,
            retreat_pending: false,
            scan_range_mm: 0.0,
            scan_front_axle: None,
            light_departed: false,
            had_bearing: false,
            approach_missed: false,
            fronts: VecDeque::new(),
            light_passed: false,
            light_leg_green: false,
            red_ignored_logged: false,
            no_lamp_since: None,
            resume_go_light: false,
            skip_reverse: false,
            leg_travel: None,
            side_wall_turn: String::new(),
            scan_aimed: false,
            grab_reading,
            grab_reading_src,
        };
        r.reset_run();
        r
    }

    /// Manual run, no grab running and no leg in flight: take a freshly loaded config (robotd
    /// re-reads robot.toml + arm_model.json before each manual grab, like at run start) without
    /// ending the run. The grab macros, grab/standoff readings and lift-check skip are rebuilt
    /// from it, so a model that is now missing, unsafe or has a stale plan stamp refuses the
    /// grab exactly as at start. Run state (servos, arm availability, last pulses, readings) is
    /// kept. Err (config not taken) otherwise.
    pub fn reload_cfg(&mut self, cfg: RobotCfg) -> Result<(), String> {
        if self.started && self.mode != Mode::Manual {
            return Err("config reload only in a manual run".into());
        }
        if self.manual_busy || self.in_flight.is_some() {
            return Err("a grab or leg is running".into());
        }
        self.grab_steps = cfg.arm.grab_macro().map_err(|e| e.0);
        self.dry_steps = cfg.arm.dry_macro().map_err(|e| e.0);
        self.floor_steps = cfg.arm.floor_release_macro().map_err(|e| e.0);
        self.pregrab_steps = cfg.arm.pregrab_macro().map_err(|e| e.0);
        let (grab_reading, src) = cfg.grab_reading();
        self.standoff_reading = if cfg.drive_in() {
            cfg.standoff_reading(grab_reading).0
        } else {
            grab_reading
        };
        self.lift_skip = cfg.lift_check_skip(grab_reading);
        self.grab_reading = grab_reading;
        self.grab_reading_src = src;
        self.cfg = cfg;
        Ok(())
    }

    /// The expanded route plan (what auto mode will drive).
    pub fn plan(&self) -> &Plan {
        &self.plan
    }

    /// True between start() and Finished.
    pub fn is_active(&self) -> bool {
        self.started && self.result.is_none()
    }

    fn reset_run(&mut self) {
        self.started = false;
        self.end_s = None;
        self.result = None;
        self.steps.clear();
        self.idx = 0;
        self.reset_step();
        self.in_flight = None;
        self.paused = None;
        self.red_since = None;
        self.red_total = 0.0;
        self.hold_total = 0.0;
        self.holding = false;
        self.cal = None;
        self.leg_end_at = f64::NEG_INFINITY;
        self.red_cal_done = false;
        self.approach_cal_done = false;
        self.grab_skipped = false;
        self.arm_blocked = None;
        self.grab = None;
        self.grab_run.clear();
        self.dry = false;
        self.bottle_held = false;
        self.deposit_started = false;
        self.deposited = false;
        self.manual_busy = false;
        self.note = None;
        // wire ids continue across runs (a late LegDone of a stopped run must not match)
        self.resume_wait_until = None;
        self.light_lost = false;
        self.hold_until = None;
        self.last_cal_at = f64::NEG_INFINITY;
        self.turn_targets.clear();
        self.last_sent = None;
        self.light_hold = false;
        self.pause_total = 0.0;
        self.pausing = false;
        self.approach_anchor = None;
        self.drive_in_left = None;
        self.approach_far = None;
        self.approach_legs = 0;
        self.approach_retry = 0;
        self.retreat_pending = false;
        self.scan_front_axle = None;
        self.had_bearing = false;
        self.approach_missed = false;
        self.light_passed = false;
        self.light_leg_green = false;
        self.red_ignored_logged = false;
        self.no_lamp_since = None;
        self.resume_go_light = false;
        self.skip_reverse = false;
        self.leg_travel = None;
        self.scan_aimed = false;
    }

    fn reset_step(&mut self) {
        self.attempt = 0;
        self.cur = None;
        self.cur_target = None;
        self.sent_once = false;
        self.turn_rem_done = None;
        self.refused_retry = false;
        self.gate_blind = false;
        self.confirmed = false;
        self.awaiting_confirm = false;
        self.waiting_light = false;
        self.unknown_since = None;
        self.light_departed = false;
    }

    /// Start a run (resets everything). Light/bottle readings and arm availability are kept.
    pub fn start(&mut self, mode: Mode, now_s: f64) -> Vec<Out> {
        self.reset_run();
        self.mode = mode;
        self.started = true;
        self.start_s = now_s;
        self.hold_t = now_s;
        let mut out = Vec::new();
        if mode != Mode::Manual {
            let p = self.plan.clone();
            self.steps
                .extend(p.inbound.into_iter().map(|l| Step::Leg(l, Phase::Inbound)));
            self.steps.push(Step::ApproachTurn);
            self.steps.push(Step::ApproachScan);
            self.steps.push(Step::ApproachStraight);
            if self.cfg.drive_in() {
                if self.cfg.bottle.centre_scan {
                    self.steps.push(Step::CentreScan);
                }
                self.steps.push(Step::PreGrab);
                self.steps.push(Step::DriveIn);
            }
            self.steps.push(Step::Grab);
            self.steps.push(Step::ApproachBack);
            self.steps.push(Step::Leg(p.after_inbound, Phase::Return));
            self.steps
                .extend(p.ret.into_iter().map(|l| Step::Leg(l, Phase::Return)));
            if self.cfg.arm.deposit_at_finish && self.floor_steps.is_ok() {
                self.steps.push(Step::Deposit);
            }
        }
        // the red-light gate also covers the light leg's own turn ("<id>.turn")
        if let Some(i) = self.steps.iter().position(|s| s.is_light()) {
            let turn_name = format!("{}.turn", self.steps[i].name());
            if let Some(Step::Leg(l, _)) = self.steps.get_mut(i + 1) {
                if l.cmd.name == turn_name {
                    l.traffic_light = true;
                }
            }
        }
        // absolute run-frame heading targets of the planned turns
        let mut acc = 0.0f32;
        self.turn_targets = self
            .steps
            .iter()
            .map(|s| match s {
                Step::Leg(l, _) => match l.cmd.kind {
                    LegKind::Turn { deg } => {
                        acc += deg;
                        Some(acc)
                    }
                    _ => None,
                },
                _ => None,
            })
            .collect();
        // run frame = 0 at start (the start ZeroHeading resets the ESP32 yaw; without it,
        // the current yaw is the zero)
        self.frame_offset = -self.yaw.unwrap_or(0.0);
        log(
            &mut out,
            Level::Info,
            format!(
                "run start: mode {:?}, route \"{}\", {} steps, arm {}",
                mode,
                self.route_name,
                self.steps.len(),
                if self.arm_available {
                    "available"
                } else {
                    "unavailable"
                }
            ),
        );
        log(
            &mut out,
            Level::Info,
            format!(
                "grab stop: front reading {:.1} mm ({})",
                self.grab_reading, self.grab_reading_src
            ),
        );
        log(
            &mut out,
            Level::Info,
            format!("scan_mode {:?}", self.cfg.bottle.scan_mode).to_lowercase(),
        );
        if self.cfg.drive_in() {
            let b = &self.cfg.bottle;
            let (_, seen) = self.cfg.standoff_reading(self.grab_reading);
            log(
                &mut out,
                Level::Info,
                format!(
                    "drive-in grab: stand {:.0} mm; approach stops at front reading {:.1} mm (sees the {}), pre-grab pose, then {:.0} mm on the encoders; lift check {}",
                    b.stand_height_mm,
                    self.standoff_reading,
                    seen.as_str(),
                    b.drive_in_mm,
                    match &self.lift_skip {
                        Some(w) => format!("off ({w})"),
                        None => "on".into(),
                    }
                ),
            );
        }
        if mode != Mode::Manual && self.cfg.arm.deposit_at_finish {
            match &self.floor_steps {
                Ok(f) => log(
                    &mut out,
                    Level::Info,
                    format!(
                        "deposit at the finish: on, {} poses ({}) if the bottle is held",
                        f.len(),
                        step_names(f)
                    ),
                ),
                Err(e) => log(
                    &mut out,
                    Level::Warn,
                    format!(
                        "deposit at the finish: OFF, floor_release_sequence refused ({e}): the run finishes without setting the bottle down"
                    ),
                ),
            }
        }
        if mode != Mode::Manual {
            // M5: arm tucked for the drive
            let p = self.drive_pose();
            self.send_named_pose(&p, 1000, &mut out);
            self.start_cal(now_s, true, "at run start", &mut out);
        }
        self.pump(now_s, &mut out);
        self.sample_hold();
        self.emit_state(now_s, &mut out);
        out
    }

    /// Start a gyro calibration hold (robot must be still: only called with no leg in flight).
    /// After a leg it first waits `gyro_settle_ms` from that leg's end (braking/coasting), then
    /// emits GyroCalibrate; the run-start one has no leg before it, so no wait.
    /// False if calibration is off (gyro_cal_ms = 0).
    fn start_cal(&mut self, now: f64, zero_after: bool, why: &str, out: &mut Vec<Out>) -> bool {
        let ms = self.cfg.run.gyro_cal_ms;
        if ms <= 0.0 || self.in_flight.is_some() {
            return false;
        }
        let settle_until = self.leg_end_at + self.cfg.run.gyro_settle_ms / 1000.0;
        if now < settle_until {
            log(
                out,
                Level::Info,
                format!(
                    "gyro calibration {why}: settling {:.0} ms first",
                    (settle_until - now) * 1000.0
                ),
            );
            self.cal = Some(Cal {
                emit_at: Some((settle_until, why.to_string())),
                until: settle_until,
                zero: zero_after,
            });
            return true;
        }
        self.emit_cal(now, zero_after, why, out);
        true
    }

    fn emit_cal(&mut self, now: f64, zero: bool, why: &str, out: &mut Vec<Out>) {
        let ms = self.cfg.run.gyro_cal_ms;
        self.last_cal_at = now;
        out.push(Out::GyroCalibrate { ms: to_u16(ms) });
        log(
            out,
            Level::Info,
            format!("gyro calibration {ms:.0} ms {why}: holding still"),
        );
        self.cal = Some(Cal {
            emit_at: None,
            until: now + ms / 1000.0 + 0.3,
            zero,
        });
    }

    /// True while the settle wait or the calibration hold lasts; at its end sends ZeroHeading
    /// if asked.
    fn cal_holding(&mut self, now: f64, out: &mut Vec<Out>) -> bool {
        let Some(c) = self.cal.clone() else {
            return false;
        };
        if let Some((at, why)) = c.emit_at {
            if now >= at {
                self.emit_cal(now, c.zero, &why, out);
            }
            return true;
        }
        if now < c.until {
            return true;
        }
        self.cal = None;
        if c.zero {
            self.yaw = Some(0.0);
            self.frame_offset = 0.0;
            out.push(Out::ZeroHeading);
            log(
                out,
                Level::Info,
                "gyro calibration done: heading zeroed".into(),
            );
        }
        false
    }

    /// Once per red-light wait, as soon as the robot is stopped and waiting on red.
    fn maybe_light_cal(&mut self, now: f64, out: &mut Vec<Out>) {
        if self.red_since.is_some() && !self.red_cal_done && self.in_flight.is_none() {
            self.red_cal_done = true;
            self.start_cal(now, false, "during the red-light wait", out);
        }
    }

    /// Feed one input; returns what robotd must do now. Before start() and after Finished only
    /// readings (Light, Bottle, FrontMm, ArmAvailable) are stored; everything else is ignored.
    pub fn on(&mut self, now_s: f64, input: In) -> Vec<Out> {
        let mut out = Vec::new();
        if !self.is_active() {
            // between runs only readings are kept (light, bottle, front, arm availability)
            if matches!(
                input,
                In::Light { .. }
                    | In::Bottle { .. }
                    | In::FrontMm(_)
                    | In::SideMm { .. }
                    | In::ArmAvailable(_)
                    | In::ServosOn(_)
            ) {
                self.handle(now_s, input, &mut out);
            }
            return out;
        }
        self.accumulate_hold(now_s);
        self.handle(now_s, input, &mut out);
        if self.is_active() {
            self.check_watchdog(now_s, &mut out);
        }
        if self.is_active() {
            self.check_grab(now_s, &mut out);
        }
        if self.is_active() {
            self.check_time(now_s, &mut out);
        }
        if self.is_active() {
            self.pump(now_s, &mut out);
        }
        self.sample_hold();
        self.emit_state(now_s, &mut out);
        out
    }

    /// Current status (robotd may push it periodically for the elapsed time).
    pub fn status(&self, now_s: f64) -> RunStatus {
        let step = self.steps.get(self.idx);
        let state = if let Some(r) = &self.result {
            match r {
                RunResult::Done => RunState::Done,
                RunResult::Failed(_) => RunState::Failed,
                RunResult::Stopped => RunState::Idle,
            }
        } else if !self.started {
            RunState::Idle
        } else if self.paused.is_some() || self.awaiting_confirm || self.arm_blocked.is_some() {
            RunState::Paused
        } else if self.waiting_light {
            RunState::WaitingLight
        } else if self.mode == Mode::Manual && !self.manual_busy {
            RunState::Idle
        } else {
            match step {
                Some(Step::Leg(_, Phase::Inbound)) | None => RunState::Running,
                Some(Step::Leg(_, Phase::Return)) => RunState::Returning,
                Some(Step::ApproachTurn)
                | Some(Step::ApproachScan)
                | Some(Step::ApproachStraight)
                | Some(Step::CentreScan) => RunState::ApproachBottle,
                Some(Step::PreGrab) | Some(Step::DriveIn) | Some(Step::Grab) => RunState::Grabbing,
                Some(Step::ApproachBack) => RunState::Returning,
                // at the finish, standing still: the panel shows leg "deposit"
                Some(Step::Deposit) => RunState::Returning,
            }
        };
        let leg = if self.mode == Mode::Manual && !self.manual_busy {
            None
        } else {
            step.map(|s| s.name())
        };
        let message = if let Some(r) = &self.result {
            match r {
                RunResult::Failed(m) => Some(m.clone()),
                RunResult::Stopped => Some("stopped".into()),
                RunResult::Done => {
                    if self.grab_skipped {
                        Some("grab skipped".to_string())
                    } else if self.deposited {
                        Some("bottle set down".to_string())
                    } else {
                        None
                    }
                }
            }
        } else if self.skip_reverse && self.paused.is_some() {
            Some("ESP32 reset/pause during a reverse: check behind the robot; Resume skips the rest of the reverse".into())
        } else if self.paused == Some(PauseWhy::SideWall) {
            Some(format!(
                "turn {} stopped: side wall too close; re-centre the robot, Resume re-sends the remaining angle",
                self.side_wall_turn
            ))
        } else if self.paused == Some(PauseWhy::NoLamp) {
            Some("red wait with no lamp in view for 20 s: check the light, Resume to go".into())
        } else if self.paused == Some(PauseWhy::LinkLost) {
            Some("link lost: paused; Resume re-sends the current leg".into())
        } else if self.paused == Some(PauseWhy::Operator) {
            Some("paused; Resume continues".into())
        } else if self.paused == Some(PauseWhy::EspReset) {
            Some("ESP32 reset: paused; Resume calibrates the gyro and continues".into())
        } else if self.paused == Some(PauseWhy::VisionDead) {
            Some("vision dead during red wait: paused; Resume waits for a fresh light".into())
        } else if self.paused == Some(PauseWhy::ArmLost) {
            Some("arm lost mid-grab: stopped; Resume retries the grab".into())
        } else if self.cal.is_some() {
            Some("gyro calibration: holding still".into())
        } else if let Some(m) = &self.arm_blocked {
            Some(format!("{m}; Next skips the grab, Stop ends the run"))
        } else if self.awaiting_confirm {
            Some(format!(
                "press Next: {}",
                step.map(|s| s.name()).unwrap_or_default()
            ))
        } else if self.waiting_light {
            Some(if self.red_since.is_some() {
                "red light: waiting for green".into()
            } else if self.light_lost {
                "no light reading: camera dead?".into()
            } else {
                "traffic light unknown: waiting".into()
            })
        } else {
            self.note.clone()
        };
        RunStatus {
            state,
            leg,
            mode: self.mode,
            elapsed_s: self.elapsed(now_s),
            red_wait_s: self.red_wait(now_s),
            scored_s: self.scored(now_s),
            leg_index: self.idx.min(self.steps.len()),
            legs_total: self.steps.len(),
            message,
        }
    }

    fn red_wait(&self, now_s: f64) -> f64 {
        let end = self.end_s.unwrap_or(now_s);
        self.red_total + self.red_since.map_or(0.0, |t| (end - t).max(0.0))
    }

    /// Driving time: wall time since start minus paused time, assisted "press Next" waits and
    /// red-light wait. This is what `max_run_s` limits and what `elapsed_s` reports.
    /// Lab score time: wall time minus red-light wait.
    fn scored(&self, now_s: f64) -> f64 {
        if !self.started {
            return 0.0;
        }
        let end = self.end_s.unwrap_or(now_s);
        (end - self.start_s - self.red_wait(now_s)).max(0.0)
    }

    fn elapsed(&self, now_s: f64) -> f64 {
        if !self.started {
            return 0.0;
        }
        let end = self.end_s.unwrap_or(now_s);
        let open = if self.holding && self.end_s.is_none() {
            (end - self.hold_t).max(0.0)
        } else {
            0.0
        };
        (end - self.start_s - self.hold_total - open).max(0.0)
    }

    /// What `max_run_s` limits: scored time minus paused time (outside red waits).
    fn limit_time(&self, now_s: f64) -> f64 {
        let end = self.end_s.unwrap_or(now_s);
        let open = if self.pausing && self.end_s.is_none() {
            (end - self.hold_t).max(0.0)
        } else {
            0.0
        };
        (self.scored(now_s) - self.pause_total - open).max(0.0)
    }

    fn is_holding(&self) -> bool {
        (self.paused.is_some() && self.paused != Some(PauseWhy::VisionDead))
            || self.awaiting_confirm
            || self.arm_blocked.is_some()
            || self.red_since.is_some()
            || self.cal.is_some()
    }

    /// Close the interval since the last call (its hold state was fixed after that call).
    fn accumulate_hold(&mut self, now_s: f64) {
        if self.holding {
            self.hold_total += (now_s - self.hold_t).max(0.0);
        }
        if self.pausing {
            self.pause_total += (now_s - self.hold_t).max(0.0);
        }
        self.hold_t = now_s;
    }

    fn sample_hold(&mut self) {
        self.holding = self.is_active() && self.is_holding();
        self.pausing = self.is_active() && self.paused.is_some() && self.red_since.is_none();
    }

    fn emit_state(&mut self, now_s: f64, out: &mut Vec<Out>) {
        if !self.started {
            return;
        }
        let s = self.status(now_s);
        let key = RunStatus {
            elapsed_s: 0.0,
            red_wait_s: 0.0,
            scored_s: 0.0,
            ..s.clone()
        };
        if self.last_sent.as_ref() != Some(&key) {
            self.last_sent = Some(key);
            out.push(Out::State(s));
        }
    }

    // ------------------------------------------------------------------ inputs

    fn handle(&mut self, now: f64, input: In, out: &mut Vec<Out>) {
        match input {
            In::Tick => {}
            In::LegDone {
                id,
                result,
                dist_mm,
                yaw_deg,
                ms,
            } => self.on_leg_done(now, id, result, dist_mm, yaw_deg, ms, out),
            In::Light { state, age_ms } => {
                let at = now - age_ms as f64 / 1000.0;
                self.light = Some((state, at));
                let fresh = age_ms as f64 <= self.cfg.run.light_fresh_ms;
                if fresh {
                    self.light_lost = false;
                }
                if state == LightState::Red
                    && fresh
                    && self.light_passed
                    && !self.red_ignored_logged
                {
                    self.red_ignored_logged = true;
                    log(
                        out,
                        Level::Info,
                        "red light after the light turn started: ignored (the light gates only the start of the light leg and its turn)".into(),
                    );
                }
                if state == LightState::Red && fresh && self.paused.is_none() {
                    if let Some(f) = self.in_flight.as_mut() {
                        if f.light && f.abort.is_none() {
                            f.abort = Some(AbortWhy::Red);
                            let name = f.name.clone();
                            out.push(Out::AbortLeg);
                            self.red_since.get_or_insert(now);
                            self.waiting_light = true;
                            log(
                                out,
                                Level::Warn,
                                format!(
                                    "red light during {name}: aborting the leg, waiting for green"
                                ),
                            );
                        }
                    }
                }
            }
            In::Bottle {
                found,
                bearing_deg,
                dist_mm,
                age_ms,
                clipped,
            } => {
                let at = now - age_ms as f64 / 1000.0;
                self.bottle.push_back(BottleSample {
                    at,
                    found,
                    bearing: bearing_deg,
                    dist: dist_mm,
                    clipped,
                });
                let win = self.cfg.run.bottle_window_s;
                while self.bottle.front().is_some_and(|s| now - s.at > win) {
                    self.bottle.pop_front();
                }
                while self.bottle.len() > 256 {
                    self.bottle.pop_front();
                }
            }
            In::LegTravel { mm } => self.leg_travel = Some((mm, now)),
            In::SideMm { left, right } => {
                self.side_mm = (left, right);
                self.side_at = now;
            }
            In::FrontMm(v) => {
                self.front_mm = v;
                self.front_at = now;
                if let Some(f) = v {
                    self.fronts.push_back((now, f));
                    while self.fronts.len() > 64 {
                        self.fronts.pop_front();
                    }
                }
            }
            In::ArmAvailable(b) => {
                if b != self.arm_available {
                    log(
                        out,
                        Level::Info,
                        format!("arm {}", if b { "available" } else { "unavailable" }),
                    );
                }
                if b {
                    self.arm_lost_at = None;
                } else if self.arm_available {
                    self.arm_lost_at = Some(now);
                }
                self.arm_available = b;
                if b {
                    self.arm_blocked = None;
                } else if self.paused.is_none()
                    && self
                        .in_flight
                        .as_ref()
                        .is_some_and(|f| f.name == "drive_in")
                {
                    // arm gone while driving in with the jaws at the bottle: stop, wait for the
                    // operator; Resume wakes the arm into the pre-grab pose and grabs where it is
                    out.push(Out::StopAll);
                    self.in_flight = None;
                    let moved = self
                        .leg_travel
                        .filter(|(_, at)| now - at <= 1.0)
                        .map(|(mm, _)| mm.max(0.0) as f64);
                    let left = self.drive_in_left.unwrap_or(0.0) - moved.unwrap_or(f64::INFINITY);
                    self.drive_in_left = Some(left.max(0.0));
                    self.redo_pregrab(out);
                    self.paused = Some(PauseWhy::ArmLost);
                    log(
                        out,
                        Level::Error,
                        "arm lost during the drive-in: stopped, run paused".into(),
                    );
                } else if self.grab.is_some() && self.paused.is_none() {
                    // never skip and drive on with the arm out: stop, wait for the operator. No
                    // stow pose: the arm is gone, and a pose that reached the ESP32 after the
                    // Stop would wake the arm and jump it (grab-code report gap 8).
                    let deposit = self.grab.is_some_and(|g| g.deposit);
                    self.grab = None;
                    out.push(Out::StopAll);
                    self.paused = Some(PauseWhy::ArmLost);
                    log(
                        out,
                        Level::Error,
                        if deposit {
                            "arm lost mid-deposit: stopped, run paused; Resume restarts the set-down"
                                .into()
                        } else {
                            "arm lost mid-grab: stopped, run paused".into()
                        },
                    );
                }
            }
            In::LinkLost => {
                if self.paused != Some(PauseWhy::LinkLost) {
                    self.paused = Some(PauseWhy::LinkLost);
                    log(out, Level::Warn, "link lost: run paused".into());
                }
            }
            In::Yaw { deg } => {
                self.yaw = Some(deg);
                // robotd/sim send FrontMm then Yaw from the same telemetry frame (same now)
                if let Some(f) = self.front_mm
                    && self.front_at == now
                    && self.in_flight.as_ref().is_some_and(|l| is_scan(&l.name))
                    && self.scan_view.len() < 1000
                {
                    self.scan_view.push((deg, f as f32));
                }
            }
            In::EspReset => {
                // the new ESP32 yaw starts at 0 where the robot points now
                self.frame_offset += self.yaw.unwrap_or(0.0);
                self.yaw = Some(0.0);
                if let Some(f) = self.in_flight.take() {
                    log(
                        out,
                        Level::Warn,
                        format!("ESP32 reset during {}: leg dropped", f.name),
                    );
                    self.leg_end_at = now;
                    if is_reverse(&f.name) {
                        self.skip_reverse = true;
                    } else if let Some((mm, at)) = self.leg_travel {
                        if now - at <= 1.0 && self.shrink_distance(mm, out) {
                            self.advance(now);
                        }
                    }
                }
                self.leg_travel = None;
                if self.grab.take().is_some() {
                    // M3: the reset dropped the servos: restart the macro on Resume
                    log(
                        out,
                        Level::Warn,
                        "ESP32 reset mid-grab: the grab macro restarts from the start on Resume"
                            .into(),
                    );
                }
                self.redo_pregrab(out);
                self.cal = None;
                self.resume_wait_until = None;
                self.paused = Some(PauseWhy::EspReset);
                log(
                    out,
                    Level::Error,
                    "ESP32 reset: run paused; Resume calibrates the gyro and continues".into(),
                );
            }
            In::Cmd(c) => self.on_cmd(now, c, out),
            In::ServosOn(b) => self.servos_on = b,
        }
    }

    fn on_cmd(&mut self, now: f64, c: Command, out: &mut Vec<Out>) {
        match c {
            Command::Stop => {
                out.push(Out::StopAll);
                log(out, Level::Info, "stopped by operator".into());
                self.finish(now, RunResult::Stopped, out);
            }
            Command::Pause => {
                if self.paused.is_some() {
                    return;
                }
                if let Some(f) = self.in_flight.as_mut() {
                    if f.abort.is_none() {
                        f.abort = Some(AbortWhy::Pause);
                        out.push(Out::AbortLeg);
                    }
                    if is_reverse(&f.name) {
                        self.skip_reverse = true;
                    }
                }
                self.paused = Some(PauseWhy::Operator);
                log(out, Level::Info, "paused by operator".into());
            }
            Command::Resume => {
                if let Some(why) = self.paused.take() {
                    if why == PauseWhy::NoLamp {
                        self.resume_go_light = true;
                    }
                    if self.skip_reverse {
                        // M1: never re-send a Reverse (no rear sensor): go on with the next step
                        self.skip_reverse = false;
                        self.in_flight = None;
                        let back = self.cur.as_ref().is_some_and(|c| c.name == "approach.back");
                        log(
                            out,
                            Level::Warn,
                            "resume: rest of the reverse skipped (never re-sent)".into(),
                        );
                        if back {
                            self.advance(now);
                        } else {
                            self.retreat_pending = false;
                            self.reset_step();
                            self.confirmed = true;
                        }
                    }
                    if let Some(f) = self.in_flight.as_ref() {
                        // wait up to 1 s for its LegDone (how far it got) before re-sending
                        log(
                            out,
                            Level::Info,
                            format!("resume: waiting up to 1 s for the LegDone of {}", f.name),
                        );
                        self.resume_wait_until = Some(now + 1.0);
                    } else {
                        log(out, Level::Info, "resumed".into());
                    }
                    if why == PauseWhy::ArmLost {
                        self.grab = None;
                    }
                    if why == PauseWhy::EspReset {
                        self.leg_end_at = f64::NEG_INFINITY;
                        self.start_cal(now, false, "after the ESP32 reset", out);
                    }
                }
            }
            Command::Next => {
                if self.paused.is_some() {
                    log(
                        out,
                        Level::Info,
                        "Next ignored while paused (Resume first)".into(),
                    );
                } else if self.arm_blocked.is_some() {
                    self.skip_grab(out);
                } else if self.awaiting_confirm {
                    self.awaiting_confirm = false;
                    self.confirmed = true;
                } else {
                    log(
                        out,
                        Level::Info,
                        "Next ignored: nothing waiting for it".into(),
                    );
                }
            }
            Command::GrabDry if self.mode != Mode::Manual => log(
                out,
                Level::Error,
                "dry grab refused: only with no run or in a manual run, never during auto/assisted"
                    .into(),
            ),
            Command::Grab | Command::GrabDry => match self.mode {
                Mode::Manual => {
                    let dry = c == Command::GrabDry;
                    if self.manual_busy {
                        log(
                            out,
                            Level::Info,
                            "Grab ignored: grab already running".into(),
                        );
                    } else if let Some(msg) = self.arm_problem_for(dry) {
                        log(out, Level::Error, format!("Grab refused: {msg}"));
                        self.note = Some(msg);
                    } else {
                        self.steps = if dry {
                            // dry run: no bottle search, no drive, no bottle checks
                            vec![Step::Grab]
                        } else {
                            let mut v = vec![
                                Step::ApproachTurn,
                                Step::ApproachScan,
                                Step::ApproachStraight,
                            ];
                            if self.cfg.drive_in() {
                                if self.cfg.bottle.centre_scan {
                                    v.push(Step::CentreScan);
                                }
                                v.push(Step::PreGrab);
                                v.push(Step::DriveIn);
                            }
                            v.push(Step::Grab);
                            v
                        };
                        self.dry = dry;
                        self.idx = 0;
                        self.reset_step();
                        self.manual_busy = true;
                        self.approach_cal_done = false;
                        self.approach_retry = 0;
                        self.retreat_pending = false;
                        self.scan_front_axle = None;
                        self.approach_anchor = None;
                        self.drive_in_left = None;
                        self.approach_far = None;
                        self.approach_legs = 0;
                        self.note = None;
                        log(
                            out,
                            Level::Info,
                            if dry {
                                "DRY grab: arm sequence in place, no drive, no bottle checks".into()
                            } else {
                                "manual grab: bottle approach + arm macro".into()
                            },
                        );
                    }
                }
                Mode::Assisted => {
                    let at_grab = matches!(
                        self.steps.get(self.idx),
                        Some(Step::ApproachTurn)
                            | Some(Step::PreGrab)
                            | Some(Step::DriveIn)
                            | Some(Step::Grab)
                    );
                    if self.awaiting_confirm && at_grab {
                        self.awaiting_confirm = false;
                        self.confirmed = true;
                    } else {
                        log(
                            out,
                            Level::Info,
                            "Grab ignored: in assisted mode the grab is a route step (press Next)"
                                .into(),
                        );
                    }
                }
                Mode::Auto => log(out, Level::Info, "Grab ignored in auto mode".into()),
            },
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn on_leg_done(
        &mut self,
        now: f64,
        id: u16,
        result: LegResult,
        dist_mm: i32,
        yaw_deg: f32,
        ms: u32,
        out: &mut Vec<Out>,
    ) {
        let Some(f) = self.in_flight.as_ref() else {
            log(
                out,
                Level::Info,
                format!("LegDone id {id} ignored: no leg in flight"),
            );
            return;
        };
        if f.wire_id != id {
            log(
                out,
                Level::Info,
                format!(
                    "LegDone id {id} ignored: stale (current leg {} has id {})",
                    f.name, f.wire_id
                ),
            );
            return;
        }
        let f = self.in_flight.take().expect("checked above");
        self.leg_end_at = now;
        log(
            out,
            if result == LegResult::Done {
                Level::Info
            } else {
                Level::Warn
            },
            format!(
                "leg {} (id {id}) ended {result:?}: {dist_mm} mm, {yaw_deg:.1} deg, {ms} ms",
                f.name
            ),
        );
        // 22: a light-phase leg that ends after a red (or with the light silent) must not let
        // the next leg go: it waits for a fresh green, whatever the result
        if f.light && result == LegResult::Done {
            self.light_phase_check(now, &f, out);
        }
        let own_abort = result == LegResult::Aborted
            && (f.abort.is_some() || self.paused == Some(PauseWhy::LinkLost));
        if f.name == "approach.scan" && result != LegResult::Aborted {
            self.log_scan_view(&f.name, out);
            self.scan_done(now, result, dist_mm, yaw_deg, out);
            return;
        }
        if f.name == "approach.centre" && result != LegResult::Aborted {
            self.log_scan_view(&f.name, out);
            self.centre_scan_done(now, result, dist_mm, yaw_deg, out);
            return;
        }
        if f.name == "approach.reverse" && !own_abort {
            self.skip_reverse = false;
            self.reverse_done(now, result, dist_mm, out);
            return;
        }
        if f.name == "approach.back" && !own_abort {
            self.skip_reverse = false;
            if result != LegResult::Done {
                log(
                    out,
                    Level::Warn,
                    format!("back-off ended {result:?}: doing the 180 anyway"),
                );
            }
            self.advance(now);
            return;
        }
        // e: a Turn stopped by a side wall: never re-sent blindly; pause for the operator
        if result == LegResult::TooClose
            && self
                .cur
                .as_ref()
                .is_some_and(|c| matches!(c.kind, LegKind::Turn { .. }))
        {
            if self.turn_remaining(&f.name, yaw_deg, out) {
                self.advance(now);
                return;
            }
            out.push(Out::StopAll);
            self.side_wall_turn = f.name.clone();
            self.paused = Some(PauseWhy::SideWall);
            log(
                out,
                Level::Error,
                format!(
                    "turn {} stopped: side wall too close; re-centre the robot, Resume re-sends the remaining angle",
                    f.name
                ),
            );
            return;
        }
        // a turn that will be sent again (retry, pause/link re-send) only turns what is left
        let resend = result.is_retryable()
            || (result == LegResult::Aborted
                && (f.abort.is_some() || self.paused == Some(PauseWhy::LinkLost)));
        if resend && self.turn_remaining(&f.name, yaw_deg, out) {
            // counted as done: the light-phase check applies as for Done
            if f.light {
                self.light_phase_check(now, &f, out);
            }
            self.advance(now);
            return;
        }
        // M1: a Distance leg interrupted by our own abort is re-sent with only the rest
        if own_abort && self.shrink_distance(dist_mm as f32, out) {
            self.advance(now);
            return;
        }
        if f.name == "drive_in" && !own_abort {
            self.drive_in_done(now, result, dist_mm, out);
            return;
        }
        // H6: no forward retry of the bottle approach; a miss reverses, rescans, retries once
        if f.name == "approach"
            && matches!(
                result,
                LegResult::Done
                    | LegResult::Timeout
                    | LegResult::MaxDistance
                    | LegResult::TooClose
                    | LegResult::SensorLost
                    | LegResult::Stalled
            )
        {
            self.approach_ended(now, result, dist_mm, out);
            return;
        }
        // M1: a MaxDistance retry only gets what is left (+100 mm)
        if result == LegResult::MaxDistance {
            if let Some(c) = self.cur.as_mut() {
                let left = (c.max_dist_mm as i32 - dist_mm).max(0) + 100;
                c.max_dist_mm = left.clamp(1, u16::MAX as i32) as u16;
            }
        }
        // M6: refused right after a GyroCalibrate (ESP32 still calibrating): retry once in 0.5 s
        if result == LegResult::Refused
            && now - self.last_cal_at <= REFUSED_AFTER_CAL_S
            && !self.refused_retry
        {
            self.refused_retry = true;
            self.hold_until = Some(now + 0.5);
            log(
                out,
                Level::Warn,
                format!(
                    "leg {} refused right after a gyro calibration: retrying in 0.5 s",
                    f.name
                ),
            );
            return;
        }
        match result {
            LegResult::Done => self.advance(now),
            LegResult::Aborted => match f.abort {
                Some(_) => {} // our own abort (red light / pause): same leg again later
                None if self.paused == Some(PauseWhy::LinkLost) => {}
                None => {
                    out.push(Out::StopAll);
                    log(
                        out,
                        Level::Warn,
                        format!("leg {} aborted on the robot: run stopped", f.name),
                    );
                    self.finish(now, RunResult::Stopped, out);
                }
            },
            LegResult::Refused => {
                self.fail(now, format!("leg {} refused by the ESP32", f.name), out);
            }
            r => self.leg_failed(now, &f.name, r, out),
        }
    }

    /// 22: LegDone of a light-phase leg. Latest light red (within light_timeout_ms), or no
    /// reading for light_timeout_ms (unless the leg went blind on purpose): hold the next step
    /// at the light gate.
    fn light_phase_check(&mut self, now: f64, f: &InFlight, out: &mut Vec<Out>) {
        let tmo = self.cfg.run.light_timeout_ms / 1000.0;
        match self.light {
            Some((LightState::Red, at)) if now - at <= tmo => {
                self.light_hold = true;
                log(
                    out,
                    Level::Warn,
                    format!(
                        "leg {} ended with the light red: holding for a fresh green before the next leg",
                        f.name
                    ),
                );
            }
            Some((_, at)) if now - at <= tmo => {
                // left on green (the gate), no red since (a red aborts the leg): its turn may go
                // with the lamp out of view
                self.light_leg_green = f.light;
            }
            _ if f.blind => {}
            _ => {
                self.light_hold = true;
                self.light_lost = true;
                log(
                    out,
                    Level::Warn,
                    format!(
                        "leg {} ended with no light reading for over {} ms: holding for a fresh green",
                        f.name, self.cfg.run.light_timeout_ms
                    ),
                );
            }
        }
    }

    /// ScanAim ended: Done = aimed at the closest reading; anything else (SensorLost = nothing
    /// in range) keeps the camera aim. Either way the approach follows (no scan retry).
    fn scan_done(
        &mut self,
        now: f64,
        r: LegResult,
        dist_mm: i32,
        yaw_deg: f32,
        out: &mut Vec<Out>,
    ) {
        self.scan_aimed = r == LegResult::Done;
        if r == LegResult::Done {
            if dist_mm > 0 {
                self.scan_front_axle = Some(dist_mm as f64 + self.cfg.tof.front.y_mm);
            }
            log(
                out,
                Level::Info,
                format!("scan aim: turned {yaw_deg:.1} deg, closest front reading {dist_mm} mm"),
            );
        } else if self.fresh_bearing(now) {
            log(
                out,
                Level::Warn,
                format!(
                    "scan aim {r:?} (nothing within {:.0} mm?): fresh camera bearing, keeping the camera aim, approaching",
                    self.scan_range_mm
                ),
            );
        } else {
            // H-B: no Object approach into whatever is ahead
            let msg = format!(
                "scan aim {r:?} (nothing within {:.0} mm) and no fresh camera bearing: no approach",
                self.scan_range_mm
            );
            self.give_up_grab(now, msg, out);
            return;
        }
        self.advance(now);
        self.confirmed = true;
    }

    /// Reverse before the rescan ended: rescan (Done; TooClose/MaxDistance moved most of it),
    /// else give up on the grab.
    fn reverse_done(&mut self, now: f64, r: LegResult, dist_mm: i32, out: &mut Vec<Out>) {
        self.retreat_pending = false;
        if dist_mm.abs() < RETREAT_MIN_MM {
            // M2: too little room to back off: no sweep/approach at the miss position
            let msg = format!("retreat ended {r:?} after only {} mm", dist_mm.abs());
            self.give_up_grab(now, msg, out);
            return;
        }
        match r {
            LegResult::Done | LegResult::TooClose | LegResult::MaxDistance => {
                log(out, Level::Info, format!("retreat ended {r:?}: rescanning"));
                self.reset_step();
                self.confirmed = true;
            }
            r => {
                let msg = format!("retreat before the approach retry ended {r:?}");
                self.give_up_grab(now, msg, out);
            }
        }
    }

    /// The approach ended. Done with the front reading (if any) within APPROACH_SLACK_MM of the
    /// grab point, or a short stop (Timeout/MaxDistance/TooClose) that close: grab. Else a miss:
    /// the first one reverses retreat_mm, rescans and approaches again; the second skips the
    /// grab (180 + return; manual: idle).
    fn approach_ended(&mut self, now: f64, r: LegResult, dist_mm: i32, out: &mut Vec<Out>) {
        if self.cfg.drive_in() {
            self.approach_ended_drive_in(now, r, dist_mm, out);
            return;
        }
        let gp = self.grab_point_mm();
        let front = self.front_recent(now);
        let near = front.is_some_and(|f| (f as f64 - gp).abs() <= APPROACH_SLACK_MM);
        if r == LegResult::Done && (near || front.is_none()) {
            self.advance(now);
            return;
        }
        if near {
            log(
                out,
                Level::Warn,
                format!(
                    "approach ended {r:?} at front {} mm (grab point {gp:.0}): grabbing anyway",
                    front.unwrap_or(0)
                ),
            );
            self.advance(now);
            return;
        }
        let what = format!(
            "approach missed ({r:?}, front {}, grab point {gp:.0} mm)",
            front.map_or("unknown".to_string(), |v| format!("{v} mm"))
        );
        self.approach_miss(now, what, out);
    }

    fn approach_miss(&mut self, now: f64, what: String, out: &mut Vec<Out>) {
        if self.approach_retry == 0 {
            self.start_retry(&what, out);
            return;
        }
        self.give_up_grab(now, format!("{what} after the retry"), out);
    }

    /// Front reading (axle mm) newer than DRIVE_IN_FRESH_S.
    fn front_fresh(&self, now: f64) -> Option<u16> {
        (now - self.front_at <= DRIVE_IN_FRESH_S)
            .then_some(self.front_mm)
            .flatten()
    }

    /// Axle mm of the bottle CENTRE from a front axle reading (the seen surface + its offset:
    /// bottle radius or stand face, see RobotCfg::front_target).
    fn centre_from_front(&self, f: f64) -> f64 {
        let (_, off) = self.cfg.front_target(f - self.cfg.tof.front.y_mm);
        f + off
    }

    /// Drive-in mode: where the bottle centre is when the approach leg is sent. Front ToF (recent
    /// reading or the ScanAim closest reading), else the camera range, else unknown.
    fn centre_anchor(&self, now: f64) -> Option<(f64, &'static str)> {
        if let Some(f) = self.front_recent(now) {
            return Some((self.centre_from_front(f as f64), "front ToF"));
        }
        if let Some(f) = self.scan_front_axle {
            return Some((self.centre_from_front(f), "ScanAim"));
        }
        let win = self.cfg.run.bottle_window_s;
        let mut vis: Vec<f32> = self
            .bottle
            .iter()
            .filter(|s| now - s.at <= win && s.aimable())
            .filter_map(|s| s.dist.filter(|d| *d > 0.0))
            .collect();
        median(&mut vis).map(|d| (self.cfg.camera.y_mm + d as f64, CAMERA_RANGE))
    }

    /// Drive-in mode: the approach to the pre-grab stop ended. How far is still left to the grab
    /// spot: a fresh front reading (if the ToF still sees the bottle/stand), else the encoders
    /// (anchor - travelled), else (Done with no anchor) the planned drive_in_mm. Inside
    /// -10 .. drive_in_mm + APPROACH_SLACK_MM: pre-grab pose, then drive in that far. Else a miss.
    fn approach_ended_drive_in(
        &mut self,
        now: f64,
        r: LegResult,
        dist_mm: i32,
        out: &mut Vec<Out>,
    ) {
        let claw = self.cfg.arm.claw_y_mm;
        let planned = self.cfg.bottle.drive_in_mm;
        let front = self.front_fresh(now);
        let by_front = front.map(|f| self.centre_from_front(f as f64) - claw);
        // a camera range alone is no encoder finish (it can be off 2-3x): only the front ToF
        let cam_only = matches!(self.approach_anchor, Some((_, CAMERA_RANGE)));
        let by_enc = self
            .approach_anchor
            .filter(|_| !cam_only)
            .map(|(c, _)| c - dist_mm.max(0) as f64 - claw);
        if cam_only && self.approach_continue(r, dist_mm, by_front, planned, out) {
            return;
        }
        let (left, how) = match (by_front, by_enc) {
            (Some(l), _) => (l, "front reading"),
            (None, Some(l)) => (l, "encoders (front ToF lost the target)"),
            (None, None) if r == LegResult::Done => {
                (planned, "planned drive-in (stopped on the front reading)")
            }
            (None, None) => {
                let what = if cam_only {
                    format!(
                        "approach ended {r:?}: camera range only and the front ToF never saw the stand ({:.0} mm driven)",
                        self.approach_far.map_or(dist_mm as f64, |(_, d)| d)
                    )
                } else {
                    format!("approach ended {r:?} with no front reading and no range to the bottle")
                };
                self.approach_miss(now, what, out);
                return;
            }
        };
        if !(-10.0..=planned + APPROACH_SLACK_MM).contains(&left) {
            let what = format!(
                "approach ended {r:?}: {left:.0} mm left to the grab spot by {how} (want 0..{:.0})",
                planned + APPROACH_SLACK_MM
            );
            self.approach_miss(now, what, out);
            return;
        }
        log(
            out,
            if r == LegResult::Done {
                Level::Info
            } else {
                Level::Warn
            },
            format!(
                "approach ended {r:?} after {dist_mm} mm: {left:.0} mm left to the grab spot (by {how}); pre-grab pose next"
            ),
        );
        self.drive_in_left = Some(left.max(0.0));
        self.advance(now);
    }

    /// Travel budget of a camera-range-only approach: the camera range could be half the truth
    /// (2 x the anchor), at least 300 mm past the camera's pre-grab stop, at most
    /// APPROACH_FAR_MAX_MM. The ESP32's object stop (front reading) ends it normally.
    fn far_budget(&self, centre: f64, target: f64) -> f64 {
        (2.0 * centre - target)
            .max(centre - target + 300.0)
            .max(self.cfg.bottle.approach_max_dist_mm)
            .min(APPROACH_FAR_MAX_MM)
    }

    /// Drive-in, camera-range-only approach leg ended short of the stand (MaxDistance or
    /// Timeout, the front ToF not at the stand yet): send another approach leg on the same
    /// heading while the budget lasts (it re-anchors on the front ToF once that sees the stand).
    /// true = continued.
    fn approach_continue(
        &mut self,
        r: LegResult,
        dist_mm: i32,
        by_front: Option<f64>,
        planned: f64,
        out: &mut Vec<Out>,
    ) -> bool {
        if !matches!(r, LegResult::MaxDistance | LegResult::Timeout) {
            return false;
        }
        let near = by_front.is_some_and(|l| l <= planned + APPROACH_SLACK_MM);
        let Some((budget, done)) = self.approach_far else {
            return false;
        };
        let done = done + dist_mm.max(0) as f64;
        self.approach_far = Some((budget, done));
        if near
            || budget - done < APPROACH_CONTINUE_MIN_MM
            || self.approach_legs >= APPROACH_MAX_LEGS
        {
            return false;
        }
        log(
            out,
            Level::Warn,
            format!(
                "approach ended {r:?} after {dist_mm} mm with {}: driving on toward the bottle ({:.0} mm budget left)",
                match by_front {
                    Some(l) => format!("the stand seen {:.0} mm past the grab spot", l),
                    None => "no front reading yet (camera range only)".into(),
                },
                budget - done
            ),
        );
        self.reset_step();
        self.confirmed = true;
        true
    }

    /// The drive-in leg ended. Done / MaxDistance (both stop on the encoders) = at the grab spot.
    /// Anything else: within 15 mm of the plan still grabs; else the grab is given up.
    fn drive_in_done(&mut self, now: f64, r: LegResult, dist_mm: i32, out: &mut Vec<Out>) {
        let planned = self
            .drive_in_planned()
            .unwrap_or(self.drive_in_left.unwrap_or(self.cfg.bottle.drive_in_mm));
        let moved = dist_mm.max(0) as f64;
        self.drive_in_left = Some((planned - moved).max(0.0));
        if matches!(r, LegResult::Done | LegResult::MaxDistance) || moved >= planned - 15.0 {
            if r != LegResult::Done {
                log(
                    out,
                    Level::Warn,
                    format!(
                        "drive-in ended {r:?} after {moved:.0} of {planned:.0} mm: grabbing here"
                    ),
                );
            }
            self.advance(now);
            return;
        }
        let what = format!(
            "drive-in stopped {r:?} after {moved:.0} of {planned:.0} mm (jaws not around the bottle)"
        );
        self.give_up_grab(now, what, out);
    }

    /// The drive-in leg in flight: its distance (max_dist_mm; the leg ends there on the encoders).
    fn drive_in_planned(&self) -> Option<f64> {
        self.cur
            .as_ref()
            .filter(|c| c.name == "drive_in")
            .map(|c| c.max_dist_mm as f64)
    }

    /// Drive-in leg: an object stop, so the ESP32 holds the aimed heading (a Distance stop snaps
    /// the axis back to the 90 deg grid when within heading.snap_window_deg: ~2 deg swings the
    /// claw ~12 mm sideways at y 350). It ends on max_dist_mm = mm (encoders: the front ToF loses
    /// the bottle between the jaws); the front reading only backstops DRIVE_IN_BACKSTOP_MM below
    /// the grab reading. Object stops hold the robot at safety.object_stop_mm, not front_stop_mm.
    fn drive_in_cmd(&self, mm: f64) -> LegCmd {
        let b = &self.cfg.bottle;
        let backstop =
            (self.grab_reading - DRIVE_IN_BACKSTOP_MM).max(self.cfg.safety.object_stop_mm + 2.0);
        LegCmd {
            id: 0,
            name: "drive_in".into(),
            kind: LegKind::Straight {
                stop: Stop::ObjectConfirmed {
                    mm: to_u16(backstop),
                },
            },
            speed_mm_s: to_u16(b.drive_in_speed_mm_s),
            timeout_ms: s_to_ms(mm / b.drive_in_speed_mm_s + 4.0),
            max_dist_mm: to_u16(mm.max(1.0)),
        }
    }

    /// The one retry of the run (approach miss or lift-check miss): back to the scan step (the
    /// camera turn with scan_mode off), Reverse retreat_mm first.
    fn start_retry(&mut self, what: &str, out: &mut Vec<Out>) {
        self.approach_retry = 1;
        self.approach_far = None;
        self.approach_legs = 0;
        self.scan_aimed = false;
        // scan_mode off: re-aim with the camera; else rescan
        let off = self.cfg.bottle.scan_mode == ScanMode::Off;
        if let Some(p) = self.steps[..self.idx].iter().rposition(|s| {
            if off {
                matches!(s, Step::ApproachTurn)
            } else {
                matches!(s, Step::ApproachScan)
            }
        }) {
            self.idx = p;
        }
        self.reset_step();
        self.confirmed = true;
        self.retreat_pending = true;
        self.scan_range_mm = (self.scan_range_mm + self.cfg.bottle.retreat_mm)
            .min(self.cfg.bottle.scan_max_range_mm);
        log(
            out,
            Level::Warn,
            format!(
                "{what}: reversing {:.0} mm, rescanning, one retry",
                self.cfg.bottle.retreat_mm
            ),
        );
    }

    /// Lift check after the lift pose: median of up to 5 front readings (FrontMm - tof y) newer
    /// than the lift pose. None = still collecting (up to LIFT_CHECK_TIMEOUT_S); Some(true) =
    /// grabbed (median >= max(lift_check_mm, grab reading + LIFT_CHECK_MARGIN_MM), or no
    /// readings); Some(false) = bottle still in front.
    fn lift_check(&mut self, now: f64, g: &mut GrabProg, out: &mut Vec<Out>) -> Option<bool> {
        let from = *g.check_from.get_or_insert(now);
        let lift_at = g.lift_at.unwrap_or(from);
        let tof = self.cfg.tof.front.y_mm;
        let mut v: Vec<f32> = self
            .fronts
            .iter()
            .filter(|(at, _)| *at > lift_at)
            .map(|(_, f)| (*f as f64 - tof) as f32)
            .collect();
        if v.len() > LIFT_CHECK_N {
            v.drain(..v.len() - LIFT_CHECK_N);
        }
        if v.len() < LIFT_CHECK_N && now - from < LIFT_CHECK_TIMEOUT_S {
            return None;
        }
        let n = v.len();
        let Some(m) = median(&mut v) else {
            log(
                out,
                Level::Warn,
                "lift check: no fresh front readings, assuming grabbed".into(),
            );
            return Some(true);
        };
        let lim = self
            .cfg
            .bottle
            .lift_check_mm
            .max(self.grab_reading + LIFT_CHECK_MARGIN_MM);
        let miss = (m as f64) < lim;
        log(
            out,
            if miss { Level::Warn } else { Level::Info },
            format!(
                "lift check: median {m:.0} mm of {n} (< {lim:.0} = miss): {}",
                if miss {
                    "MISS, bottle still in front"
                } else {
                    "grabbed"
                }
            ),
        );
        Some(!miss)
    }

    /// Lift check miss: open + stow the arm, then the one retry (reverse, scan, approach, grab)
    /// or, with the retry used, give up the grab (back-off + 180).
    fn lift_missed(&mut self, now: f64, out: &mut Vec<Out>) {
        self.grab = None;
        let stow = self.stow_name();
        let mut hold = 1.2;
        if self.cfg.arm.model_mode() {
            // one move: the stow pose with the jaws open (two poses back to back: the ESP32 cuts
            // the first ramp short for the newer one)
            match self.cfg.arm.named_step(&stow, &self.last_us, 1000) {
                Ok(mut step) => {
                    if let Some((ch, us)) = self.cfg.arm.gripper_open() {
                        step.us[ch] = us;
                    }
                    step.pose = format!("{stow} (jaws open)");
                    hold = step.wait_ms as f64 / 1000.0;
                    self.send_pose(&step, None, out);
                }
                Err(e) => log(out, Level::Warn, format!("arm pose {stow} not sent: {e}")),
            }
        } else {
            for name in ["grip_open", stow.as_str()] {
                if let Ok(step) = self.cfg.arm.named_step(name, &self.last_us, 600) {
                    self.send_pose(&step, None, out);
                }
            }
        }
        // let the arm open and stow before the robot moves
        self.hold_until = Some(now + hold);
        if self.approach_retry == 0 {
            self.start_retry("lift check miss", out);
        } else {
            self.give_up_grab(now, "lift check miss after the retry".into(), out);
            self.hold_until = Some(now + hold);
        }
    }

    /// A found, unclipped camera bearing within max_bearing_deg in the last bottle_window_s.
    fn fresh_bearing(&self, now: f64) -> bool {
        let win = self.cfg.run.bottle_window_s;
        let max = self.cfg.bottle.max_bearing_deg;
        self.bottle.iter().any(|s| {
            now - s.at <= win && s.aimable() && s.bearing.is_some_and(|b| (b.abs() as f64) <= max)
        })
    }

    /// Model mode: `[arm] stow_pose`. Degrees: "stow" from [arm.poses] if present, else "tuck".
    fn stow_name(&self) -> String {
        if self.cfg.arm.model_mode() {
            self.cfg.arm.stow_pose.clone()
        } else if self.cfg.arm.poses.contains_key("stow") {
            "stow".into()
        } else {
            "tuck".into()
        }
    }

    /// The pose for driving (run start, after a skipped grab). Model mode: `[arm] stow_pose`;
    /// degrees: "tuck".
    fn drive_pose(&self) -> String {
        if self.cfg.arm.model_mode() {
            self.cfg.arm.stow_pose.clone()
        } else {
            "tuck".into()
        }
    }

    /// A manual grab (approach + arm macro, or the dry run) is under way.
    pub fn manual_busy(&self) -> bool {
        self.manual_busy
    }

    /// The current manual grab is a dry run (`Command::GrabDry`).
    pub fn grab_dry(&self) -> bool {
        self.dry
    }

    /// Send a named pose if the arm is available and the pose exists.
    fn send_named_pose(&mut self, name: &str, wait_ms: u32, out: &mut Vec<Out>) {
        if !self.arm_available {
            return;
        }
        if self.cfg.arm.model_mode() && !self.servos_on {
            log(
                out,
                Level::Info,
                format!("arm limp: {name} pose not sent (a limp arm would jump at full speed)"),
            );
            return;
        }
        match self.cfg.arm.named_step(name, &self.last_us, wait_ms) {
            Ok(step) => self.send_pose(&step, None, out),
            Err(e) if self.cfg.arm.model_mode() => {
                log(out, Level::Warn, format!("arm pose {name} not sent: {e}"))
            }
            Err(_) => {}
        }
    }

    /// Drive-in mode: the arm went limp (ESP32 reset, arm lost) at the drive-in or the grab: the
    /// jaws are no longer where the plan put them. Go back to the pre-grab step (it wakes the arm
    /// joint by joint into the pre-grab pose), then the rest of the drive-in, then the grab.
    fn redo_pregrab(&mut self, out: &mut Vec<Out>) {
        if !self.cfg.drive_in() || self.dry {
            return;
        }
        let left = match self.steps.get(self.idx) {
            Some(Step::DriveIn) => self
                .drive_in_planned()
                .unwrap_or(self.drive_in_left.unwrap_or(0.0)),
            Some(Step::Grab) => 0.0,
            _ => return,
        };
        let Some(p) = self.steps[..self.idx]
            .iter()
            .rposition(|s| matches!(s, Step::PreGrab))
        else {
            return;
        };
        self.grab = None;
        self.idx = p;
        self.reset_step();
        self.drive_in_left = Some(left);
        log(
            out,
            Level::Warn,
            format!(
                "arm limp at the bottle: Resume re-takes the pre-grab pose (joint by joint), drives the remaining {left:.0} mm, then grabs"
            ),
        );
    }

    /// No grab: auto/assisted go on with the 180 + return, manual fails (idle).
    fn give_up_grab(&mut self, now: f64, what: String, out: &mut Vec<Out>) {
        let msg = format!("{what}: grab SKIPPED, continuing with the 180 + return");
        if self.mode == Mode::Manual {
            self.fail(now, msg, out);
            return;
        }
        log(out, Level::Error, msg);
        if let Some(p) = self.steps[self.idx..]
            .iter()
            .position(|s| matches!(s, Step::Grab))
        {
            self.idx += p;
        }
        self.approach_missed = true;
        self.grab_skipped = true;
        // M5: arm tucked before the back-off and the 180
        let p = self.drive_pose();
        self.send_named_pose(&p, 1000, out);
        self.note = Some("grab skipped (approach failed)".into());
        self.advance(now);
    }

    /// The end-hallway 180 (`after_inbound`, `[turn180] choose_side`): with fresh readings from
    /// both side ToFs, spin toward the side with more room. The front sweeps the side it turns
    /// toward (`sweep_mm`; the carried bottle only when it hangs below the wall tops), the tail
    /// the other side (`tail_mm`). A flip keeps the absolute target: the run frame moves by 360
    /// deg so target - heading is the flipped turn (and later legs see the same headings).
    fn choose_turn180(&mut self, now: f64, out: &mut Vec<Out>) {
        let t = self.cfg.turn180.clone();
        let Some(c) = self.cur.as_ref() else {
            return;
        };
        let LegKind::Turn { deg } = c.kind else {
            return;
        };
        if c.name != "after_inbound" || !t.choose_side || deg.abs() < 90.0 {
            return;
        }
        let dir = |d: f32| if d > 0.0 { "left" } else { "right" };
        let (l, r) = self.side_mm;
        let fresh = now - self.side_at <= t.side_fresh_s;
        let (Some(l), Some(r)) = (l.filter(|_| fresh), r.filter(|_| fresh)) else {
            log(
                out,
                Level::Info,
                format!(
                    "180: side ToFs unknown (left {l:?}, right {r:?}): turning {} as planned",
                    dir(deg)
                ),
            );
            return;
        };
        // heading off the hallway (+ = left): run-frame heading vs the hallway (target - turn)
        let psi = match (self.cur_target, self.yaw) {
            (Some(tg), Some(y)) => {
                let mut p = (y + self.frame_offset - (tg - deg)) as f64;
                while p > 180.0 {
                    p -= 360.0;
                }
                while p < -180.0 {
                    p += 360.0;
                }
                if p.abs() <= 45.0 { p } else { 0.0 }
            }
            _ => 0.0,
        };
        let held = self.bottle_held;
        let (room_l, room_r) = self.cfg.tof.side_room(l, r, psi);
        let (m_left, m_right) = t.margins(room_l, room_r, held);
        let (m_plan, m_other) = if deg > 0.0 {
            (m_left, m_right)
        } else {
            (m_right, m_left)
        };
        let flip = m_other > m_plan + t.prefer_mm;
        let new_deg = if flip { -deg } else { deg };
        let best = m_plan.max(m_other);
        let sweep = t.sweep_for(held);
        log(
            out,
            if best < t.min_margin_mm {
                Level::Warn
            } else {
                Level::Info
            },
            format!(
                "180: room left {room_l:.0} right {room_r:.0} mm (side ToFs {l}/{r}, heading {psi:+.1} deg off the hallway); front sweeps {sweep:.0} mm ({}), tail {:.0}: wall margin left turn {m_left:.0}, right turn {m_right:.0} mm -> turning {}{}{}",
                if sweep > t.sweep_mm {
                    "carried bottle"
                } else if held {
                    "body; the carried bottle passes above the walls"
                } else {
                    "body"
                },
                t.tail_mm,
                dir(new_deg),
                if flip {
                    format!(" (route said {})", dir(deg))
                } else {
                    String::new()
                },
                if best < t.min_margin_mm {
                    format!(
                        ": predicted margin {best:.0} mm is under {:.0}",
                        t.min_margin_mm
                    )
                } else {
                    String::new()
                }
            ),
        );
        if flip {
            if let Some(c) = self.cur.as_mut() {
                c.kind = LegKind::Turn { deg: new_deg };
            }
            // same absolute target, reached the other way round
            self.frame_offset += 360.0_f32.copysign(deg);
        }
    }

    /// H2: a planned turn is sent as target - run-frame heading when the yaw is known (so an
    /// approach/scan heading change does not skew the 180 and the return), else as planned.
    /// The result stays within 180 deg of the planned angle (a 180 never flips direction).
    fn aim_planned_turn(&mut self, out: &mut Vec<Out>) {
        let (Some(t), Some(y)) = (self.cur_target, self.yaw) else {
            return;
        };
        let h = y + self.frame_offset;
        let Some(c) = self.cur.as_mut() else {
            return;
        };
        let LegKind::Turn { deg } = c.kind else {
            return;
        };
        let mut d = t - h;
        while d - deg > 180.0 {
            d -= 360.0;
        }
        while d - deg < -180.0 {
            d += 360.0;
        }
        if (d - deg).abs() > 0.05 {
            log(
                out,
                Level::Info,
                format!(
                    "turn {}: planned {deg:.1} deg, heading {h:.1}, target {t:.1}: sending {d:.1} deg",
                    c.name
                ),
            );
        }
        c.kind = LegKind::Turn { deg: d };
    }

    /// M1: a Distance-stop leg (Straight / FollowWall) interrupted after `travelled` mm: shrink
    /// it to the rest. True = within DIST_DONE_MM, count it as done.
    fn shrink_distance(&mut self, travelled: f32, out: &mut Vec<Out>) -> bool {
        let Some(c) = self.cur.as_mut() else {
            return false;
        };
        // the drive-in is an object stop that ends on max_dist_mm: shrink that
        if c.name == "drive_in" {
            let mm = c.max_dist_mm;
            let rem = mm as f32 - travelled.max(0.0);
            log(
                out,
                Level::Info,
                format!(
                    "drive_in: {travelled:.0} of {mm} mm done before the interruption, {rem:.0} left"
                ),
            );
            if rem <= DIST_DONE_MM {
                return true;
            }
            c.max_dist_mm = rem.round() as u16;
            return false;
        }
        let stop = match &mut c.kind {
            LegKind::Straight { stop } | LegKind::FollowWall { stop, .. } => stop,
            _ => return false,
        };
        let Stop::Distance { mm } = stop else {
            return false;
        };
        let rem = *mm as f32 - travelled.max(0.0);
        if rem <= DIST_DONE_MM {
            log(
                out,
                Level::Info,
                format!(
                    "{}: {travelled:.0} of {mm} mm done before the interruption, {rem:.0} left: done",
                    c.name
                ),
            );
            return true;
        }
        log(
            out,
            Level::Info,
            format!(
                "{}: {travelled:.0} of {mm} mm done before the interruption: re-sending the remaining {rem:.0} mm",
                c.name
            ),
        );
        *mm = rem.round() as u16;
        c.max_dist_mm = (c.max_dist_mm as f32 - travelled.max(0.0))
            .max(rem + 100.0)
            .round()
            .min(u16::MAX as f32) as u16;
        false
    }

    /// For a Turn leg about to be sent again: shrink it to the angle still left
    /// (target - turned). True = within `turn_tol_deg`: count the turn as done.
    fn turn_remaining(&mut self, name: &str, yaw_deg: f32, out: &mut Vec<Out>) -> bool {
        let tol = self.cfg.run.turn_tol_deg as f32;
        let Some(c) = self.cur.as_mut() else {
            return false;
        };
        let LegKind::Turn { deg } = c.kind else {
            return false;
        };
        // remaining: absolute target - current heading if both known, else sent - turned
        let rem = match (self.cur_target, self.yaw.map(|y| y + self.frame_offset)) {
            (Some(t), Some(h)) => t - h,
            _ => deg - yaw_deg,
        };
        self.turn_rem_done = Some(deg - yaw_deg);
        if rem.abs() <= tol {
            log(
                out,
                Level::Info,
                format!(
                    "turn {name}: turned {yaw_deg:.1} of {deg:.1} deg, {rem:.1} left is within {tol} deg: done"
                ),
            );
            return true;
        }
        log(
            out,
            Level::Info,
            format!("turn {name}: turned {yaw_deg:.1} of {deg:.1} deg, {rem:.1} deg left"),
        );
        false
    }

    /// Before re-sending a Turn: set it to what is left (target - heading, else the last
    /// LegDone). Never re-sends blind. Ok(true) = within tolerance, count it as done.
    fn resend_turn(&mut self, now: f64, out: &mut Vec<Out>) -> Result<bool, ()> {
        let tol = self.cfg.run.turn_tol_deg as f32;
        let heading = self.yaw.map(|y| y + self.frame_offset);
        let target = self.cur_target;
        let Some(c) = self.cur.as_mut() else {
            return Ok(false);
        };
        if !matches!(c.kind, LegKind::Turn { .. }) {
            return Ok(false);
        }
        let name = c.name.clone();
        let rem = match (target, heading, self.turn_rem_done) {
            (Some(t), Some(h), _) => t - h,
            (_, _, Some(r)) => r,
            _ => {
                self.fail(
                    now,
                    format!("turn {name}: no yaw known, not re-sending a turn blind"),
                    out,
                );
                return Err(());
            }
        };
        if rem.abs() <= tol {
            log(
                out,
                Level::Info,
                format!("turn {name}: {rem:.1} deg left is within {tol} deg: done"),
            );
            return Ok(true);
        }
        c.kind = LegKind::Turn { deg: rem };
        log(
            out,
            Level::Info,
            format!("turn {name}: re-send turns the {rem:.1} deg left"),
        );
        Ok(false)
    }

    // ------------------------------------------------------------------ timers

    fn check_watchdog(&mut self, now: f64, out: &mut Vec<Out>) {
        if self.paused.is_some() {
            return;
        }
        if let Some(t) = self.resume_wait_until {
            if self.in_flight.is_none() {
                self.resume_wait_until = None;
            } else if now >= t {
                self.resume_wait_until = None;
                let f = self.in_flight.take().expect("checked above");
                log(
                    out,
                    Level::Warn,
                    format!("resume: no LegDone for {} within 1 s: re-sending", f.name),
                );
                return;
            }
        }
        // light leg (and its turn): no fresh reading for light_timeout_ms -> abort and hold
        let light_age = self.light.map(|(_, at)| at);
        let tmo = self.cfg.run.light_timeout_ms / 1000.0;
        if let Some(f) = self.in_flight.as_mut() {
            if f.light && !f.blind && f.abort.is_none() {
                let since = light_age.unwrap_or(f.sent_at).max(f.sent_at);
                if now - since > tmo {
                    f.abort = Some(AbortWhy::NoLight);
                    let name = f.name.clone();
                    self.light_departed = false;
                    out.push(Out::AbortLeg);
                    self.light_lost = true;
                    self.waiting_light = true;
                    log(
                        out,
                        Level::Warn,
                        format!(
                            "no light reading for {:.0} ms on {name}: aborting, holding",
                            (now - since) * 1000.0
                        ),
                    );
                    return;
                }
            }
        }
        let Some(f) = self.in_flight.as_ref() else {
            return;
        };
        if now <= f.sent_at + f.timeout_ms as f64 / 1000.0 + LEG_WATCHDOG_MARGIN_S {
            return;
        }
        let f = self.in_flight.take().expect("checked above");
        self.leg_end_at = now;
        if f.abort.is_some() {
            log(
                out,
                Level::Warn,
                format!(
                    "leg {}: no LegDone after our abort; treating it as aborted",
                    f.name
                ),
            );
            return;
        }
        out.push(Out::AbortLeg);
        log(
            out,
            Level::Warn,
            format!(
                "leg {} (id {}): no LegDone within timeout + {LEG_WATCHDOG_MARGIN_S} s: aborting (runner watchdog)",
                f.name, f.wire_id
            ),
        );
        self.leg_failed(now, &f.name, LegResult::Timeout, out);
    }

    fn check_grab(&mut self, now: f64, out: &mut Vec<Out>) {
        if self.paused.is_some() {
            return;
        }
        let Some(mut g) = self.grab else {
            return;
        };
        if now < g.next_at {
            return;
        }
        let steps = self.grab_run.clone();
        let lift = self.cfg.arm.lift_check_pose.clone();
        // lift check after the lift pose (not in a dry run: no bottle)
        if !self.dry
            && !g.pre
            && !g.deposit
            && self.lift_skip.is_none()
            && !g.checked
            && steps.get(g.i).is_some_and(|s| s.pose == lift)
        {
            match self.lift_check(now, &mut g, out) {
                None => {
                    self.grab = Some(g);
                    return;
                }
                Some(true) => g.checked = true,
                Some(false) => {
                    self.lift_missed(now, out);
                    return;
                }
            }
        }
        g.i += 1;
        if g.i < steps.len() {
            let n = steps.len() as u16;
            self.send_pose(&steps[g.i], Some([g.i as u16 + 1, n]), out);
            if steps[g.i].pose == lift {
                g.lift_at = Some(now);
            }
            g.next_at = now + steps[g.i].wait_ms as f64 / 1000.0;
            self.grab = Some(g);
        } else {
            self.grab = None;
            if g.deposit {
                self.bottle_held = false;
                self.deposited = true;
                self.note = Some("bottle set down".into());
            } else if !g.pre && !self.dry {
                self.bottle_held = true;
            }
            log(
                out,
                Level::Info,
                if g.pre {
                    "pre-grab macro done".into()
                } else if g.deposit {
                    "deposit done: bottle set down at the finish".into()
                } else if self.dry {
                    "grab macro done (DRY)".into()
                } else {
                    "grab macro done".into()
                },
            );
            self.advance(now);
        }
    }

    fn check_time(&mut self, now: f64, out: &mut Vec<Out>) {
        if self.mode == Mode::Manual {
            return;
        }
        // the deposit stands still in the start zone: never cut it short with the arm half down
        if matches!(self.steps.get(self.idx), Some(Step::Deposit)) {
            return;
        }
        if self.limit_time(now) > self.cfg.run.max_run_s {
            self.fail(
                now,
                format!(
                    "run time limit ({} s, red wait and paused time excluded)",
                    self.cfg.run.max_run_s
                ),
                out,
            );
        }
    }

    // ------------------------------------------------------------------ progress

    fn advance(&mut self, now: f64) {
        self.red_cal_done = false;
        if let Some(t) = self.red_since.take() {
            self.red_total += (now - t).max(0.0);
        }
        self.idx += 1;
        self.reset_step();
    }

    fn leg_failed(&mut self, now: f64, name: &str, r: LegResult, out: &mut Vec<Out>) {
        if self.attempt == 0 && r.is_retryable() {
            self.attempt = 1;
            let factor = self.cfg.run.retry_speed_factor;
            if let Some(c) = self.cur.as_mut() {
                c.speed_mm_s = to_u16(c.speed_mm_s as f64 * factor).max(1);
                log(
                    out,
                    Level::Warn,
                    format!("leg {name} {r:?}: retrying once at {}", c.speed_mm_s),
                );
            }
        } else if r.is_retryable() {
            self.fail(now, format!("leg {name} failed twice: {r:?}"), out);
        } else {
            self.fail(now, format!("leg {name} ended {r:?} (not retried)"), out);
        }
    }

    fn fail(&mut self, now: f64, reason: String, out: &mut Vec<Out>) {
        out.push(Out::StopAll);
        log(out, Level::Error, reason.clone());
        if self.mode == Mode::Manual {
            self.steps.clear();
            self.idx = 0;
            self.reset_step();
            self.in_flight = None;
            self.grab = None;
            self.manual_busy = false;
            self.note = Some(reason);
        } else {
            self.finish(now, RunResult::Failed(reason), out);
        }
    }

    fn finish(&mut self, now: f64, result: RunResult, out: &mut Vec<Out>) {
        if let Some(t) = self.red_since.take() {
            self.red_total += (now - t).max(0.0);
        }
        self.end_s = Some(now);
        self.in_flight = None;
        self.grab = None;
        if matches!(result, RunResult::Done | RunResult::Failed(_)) {
            self.idx = self.steps.len();
        }
        self.result = Some(result.clone());
        out.push(Out::Finished { result });
    }

    fn arm_problem(&self) -> Option<String> {
        self.arm_problem_for(self.dry)
    }

    fn arm_problem_for(&self, dry: bool) -> Option<String> {
        if !self.arm_available {
            Some(ARM_UNAVAILABLE.into())
        } else {
            let steps = if dry {
                &self.dry_steps
            } else {
                &self.grab_steps
            };
            let pre = if !dry && self.cfg.drive_in() {
                self.pregrab_steps.as_ref().err()
            } else {
                None
            };
            pre.or(steps.as_ref().err())
                .map(|e| format!("arm config invalid: {e}"))
        }
    }

    /// False if the arm can't be used; auto/manual fail, assisted waits for Next (skip) or the arm.
    fn arm_ready(&mut self, now: f64, out: &mut Vec<Out>) -> bool {
        let Some(msg) = self.arm_problem() else {
            self.arm_blocked = None;
            return true;
        };
        match self.mode {
            Mode::Assisted => {
                if self.arm_blocked.is_none() {
                    log(out, Level::Error, msg.clone());
                    self.arm_blocked = Some(msg);
                }
            }
            _ => self.fail(now, msg, out),
        }
        false
    }

    /// Why the finish deposit is not run (level of the log line, reason), None = run it. Arm
    /// availability is checked at the step itself (after the flicker debounce).
    fn deposit_skip(&self) -> Option<(Level, String)> {
        if !self.bottle_held {
            return Some((
                Level::Info,
                if self.grab_skipped {
                    "no bottle held (grab skipped)".into()
                } else {
                    "no bottle held".into()
                },
            ));
        }
        match &self.floor_steps {
            Ok(s) if s.is_empty() => {
                return Some((Level::Warn, "floor_release_sequence is empty".into()));
            }
            Ok(_) => {}
            Err(e) => {
                return Some((Level::Warn, format!("floor_release_sequence refused: {e}")));
            }
        }
        // the floor poses (and their ramps) are planned from the carry pose: only from there
        if !self.deposit_started {
            let carry = self.grab_steps.as_ref().ok().and_then(|g| g.last());
            match carry {
                Some(c) if c.us == self.last_us => {}
                Some(c) => {
                    return Some((
                        Level::Warn,
                        format!(
                            "the arm is not in the carry pose {} {:?} (last pose sent {:?}); the floor poses start from there",
                            c.pose, c.us, self.last_us
                        ),
                    ));
                }
                None => return Some((Level::Warn, "no carry pose (grab macro refused)".into())),
            }
        }
        None
    }

    /// on_no_arm = skip applies (not in manual: there Grab is refused up front).
    fn skips_grab(&self) -> bool {
        self.cfg.run.on_no_arm == OnNoArm::Skip && self.mode != Mode::Manual
    }

    /// on_no_arm = skip: no grab, go on with the 180 + return.
    fn skip_grab_auto(&mut self, now: f64, why: &str, out: &mut Vec<Out>) {
        // from the pre-grab or drive-in: skip to the grab itself (never drive in without an arm)
        if let Some(p) = self.steps[self.idx..]
            .iter()
            .position(|s| matches!(s, Step::Grab))
        {
            self.idx += p;
        }
        log(
            out,
            Level::Error,
            format!("arm unavailable: grab SKIPPED, continuing with the 180 + return ({why})"),
        );
        self.grab_skipped = true;
        self.note = Some("grab skipped (arm unavailable)".into());
        self.advance(now);
    }

    fn skip_grab(&mut self, out: &mut Vec<Out>) {
        self.arm_blocked = None;
        if let Some(p) = self.steps[self.idx..]
            .iter()
            .position(|s| matches!(s, Step::Grab))
        {
            self.idx += p + 1;
            self.reset_step();
            // the operator already pressed Next for the step after the grab
            self.confirmed = true;
        }
        log(
            out,
            Level::Warn,
            "grab skipped by operator (arm unavailable)".into(),
        );
    }

    fn next_wire(&mut self) -> u16 {
        let id = self.next_wire;
        self.next_wire = if id == u16::MAX { 1 } else { id + 1 };
        id
    }

    fn send(&mut self, now: f64, out: &mut Vec<Out>) {
        let light = self.steps.get(self.idx).is_some_and(|s| s.is_light());
        let Some(mut cmd) = self.cur.clone() else {
            return;
        };
        cmd.id = self.next_wire();
        if light {
            self.light_departed = true;
        }
        // H1: once the light leg's turn starts, the light gates nothing more
        let light_turn = light && matches!(cmd.kind, LegKind::Turn { .. });
        if light_turn && !self.light_passed {
            self.light_passed = true;
            log(
                out,
                Level::Info,
                format!(
                    "{} started: the traffic light gates nothing after this",
                    cmd.name
                ),
            );
        }
        let light = light && !light_turn;
        self.in_flight = Some(InFlight {
            wire_id: cmd.id,
            name: cmd.name.clone(),
            sent_at: now,
            timeout_ms: cmd.timeout_ms,
            abort: None,
            light,
            blind: std::mem::take(&mut self.gate_blind),
        });
        self.sent_once = true;
        log(
            out,
            Level::Info,
            format!(
                "send leg {} (id {}, speed {}, timeout {} ms)",
                cmd.name, cmd.id, cmd.speed_mm_s, cmd.timeout_ms
            ),
        );
        out.push(Out::SendLeg(cmd));
    }

    /// `at` = [step, of] for grab macro steps (robotd pushes them as {"t":"grab","state":"step"}).
    fn send_pose(&mut self, step: &GrabStep, at: Option<[u16; 2]>, out: &mut Vec<Out>) {
        self.last_us = step.us;
        let duration_ms = step.duration_ms.min(u16::MAX as u32) as u16;
        out.push(Out::ArmPose {
            us: step.us,
            duration_ms,
            pose: step.pose.clone(),
            step: at,
        });
        let deposit = matches!(self.steps.get(self.idx), Some(Step::Deposit));
        let detail = match at {
            Some([i, n]) => format!(
                " (grab step {i}/{n}, ramp {duration_ms} ms, wait {} ms{})",
                step.wait_ms,
                if self.dry {
                    ", DRY"
                } else if deposit {
                    ", DEPOSIT"
                } else {
                    ""
                }
            ),
            None => String::new(),
        };
        log(
            out,
            Level::Info,
            format!("arm pose {} {:?}{detail}", step.pose, step.us),
        );
    }

    /// Red-light gate before (re)sending the light leg. True = go.
    fn light_gate(&mut self, now: f64, out: &mut Vec<Out>) -> bool {
        if self.resume_go_light {
            self.resume_go_light = false;
            self.gate_blind = true;
            self.waiting_light = false;
            self.unknown_since = None;
            self.no_lamp_since = None;
            log(
                out,
                Level::Warn,
                "resumed after the no-lamp pause: going without a light reading".into(),
            );
            return true;
        }
        let fresh = self
            .light
            .and_then(|(s, at)| ((now - at) * 1000.0 <= self.cfg.run.light_fresh_ms).then_some(s));
        match fresh {
            Some(LightState::Green) => {
                self.light_hold = false;
                self.red_cal_done = false;
                if let Some(t) = self.red_since.take() {
                    let w = (now - t).max(0.0);
                    self.red_total += w;
                    log(
                        out,
                        Level::Info,
                        format!("green light: go (red wait {w:.1} s)"),
                    );
                }
                self.waiting_light = false;
                self.unknown_since = None;
                true
            }
            Some(LightState::Red) => {
                if self.red_since.is_none() {
                    self.red_since = Some(now);
                    log(out, Level::Info, "red light: waiting for green".into());
                }
                self.unknown_since = None;
                self.waiting_light = true;
                false
            }
            _ => {
                self.waiting_light = true;
                if let Some(t_red) = self.red_since {
                    // H1: fresh "no lamp" readings during a red wait: pause after 20 s
                    let fresh_ms = self.cfg.run.light_fresh_ms;
                    let no_lamp = matches!(self.light, Some((LightState::None, at)) if (now - at) * 1000.0 <= fresh_ms);
                    if no_lamp {
                        let since = *self.no_lamp_since.get_or_insert(now);
                        if now - since >= NO_LAMP_MAX_S {
                            self.red_total += (now - t_red).max(0.0);
                            self.red_since = None;
                            self.no_lamp_since = None;
                            self.paused = Some(PauseWhy::NoLamp);
                            log(
                                out,
                                Level::Error,
                                "red wait with no lamp in view for 20 s: check the light, Resume to go".into(),
                            );
                            return false;
                        }
                    } else {
                        self.no_lamp_since = None;
                    }
                    // last fresh reading was red: need a fresh green. A camera that stays
                    // silent for 10 s ends the red wait (that time counts) and pauses.
                    let last = self.light.map_or(t_red, |(_, at)| at.max(t_red));
                    if now - last >= VISION_DEAD_S {
                        self.red_total += (last - t_red).max(0.0);
                        self.red_since = None;
                        // the silent time is not red wait: give it back to driving time
                        self.hold_total = (self.hold_total - (now - last).max(0.0)).max(0.0);
                        self.light_lost = true;
                        self.paused = Some(PauseWhy::VisionDead);
                        log(
                            out,
                            Level::Error,
                            format!(
                                "vision dead during red wait: no light reading for {VISION_DEAD_S} s, run paused"
                            ),
                        );
                    }
                    return false;
                }
                let since = *self.unknown_since.get_or_insert(now);
                if now - since >= self.cfg.run.light_unknown_wait_s
                    && self.cfg.run.go_if_light_unknown
                    && !self.light_lost
                {
                    self.gate_blind = true;
                    log(
                        out,
                        Level::Warn,
                        format!(
                            "traffic light unknown for {:.1} s: going anyway (go_if_light_unknown)",
                            now - since
                        ),
                    );
                    self.waiting_light = false;
                    self.unknown_since = None;
                    self.light_hold = false;
                    return true;
                }
                false
            }
        }
    }

    /// The light leg's own turn, right after the light leg ended Done (it left on a green and no
    /// red came while it drove): the lamp is often out of the camera's view this close (camera
    /// ~80 mm right of centre, half FOV ~23 deg: a lamp ~70 mm left of the axle at ~190 mm from
    /// the lens is outside it; a hand-placed maze moves the lamp +-50 mm). A fresh red still
    /// gates; a fresh green takes the normal gate; "no lamp" or a silent camera goes, blind.
    fn light_turn_go(&mut self, now: f64, out: &mut Vec<Out>) -> bool {
        let turn = matches!(
            self.cur.as_ref().map(|c| &c.kind),
            Some(LegKind::Turn { .. })
        );
        if !turn || !self.light_leg_green || self.red_since.is_some() {
            return false;
        }
        let fresh = self
            .light
            .and_then(|(s, at)| ((now - at) * 1000.0 <= self.cfg.run.light_fresh_ms).then_some(s));
        if matches!(fresh, Some(LightState::Red) | Some(LightState::Green)) {
            return false;
        }
        self.light_leg_green = false;
        self.gate_blind = true;
        self.waiting_light = false;
        self.unknown_since = None;
        self.light_hold = false;
        log(
            out,
            Level::Info,
            "light leg ended on green, lamp now out of view: turning (no red seen)".into(),
        );
        true
    }

    /// Item 6: re-send of a light step that already left on a green (after Pause, ESP32 reset,
    /// link loss, retry). Only a red (red wait under way, or the latest reading red) gates it
    /// again; a silent or unknown light goes (the light may be out of view after a partial
    /// turn). Without a fresh reading the leg goes blind (no light watchdog on it).
    fn light_resume_go(&mut self, now: f64, out: &mut Vec<Out>) -> bool {
        if !self.light_departed
            || self.red_since.is_some()
            || matches!(self.light, Some((LightState::Red, _)))
        {
            return false;
        }
        let fresh = self
            .light
            .is_some_and(|(_, at)| (now - at) * 1000.0 <= self.cfg.run.light_fresh_ms);
        if fresh {
            if matches!(self.light, Some((LightState::Green, _))) {
                // the normal gate passes on it
                return false;
            }
            self.waiting_light = false;
            self.unknown_since = None;
            log(
                out,
                Level::Info,
                "re-sending a light-phase leg that left on green: light unknown, not red: going"
                    .into(),
            );
            return true;
        }
        self.gate_blind = true;
        self.waiting_light = false;
        self.unknown_since = None;
        log(
            out,
            Level::Info,
            "re-sending a light-phase leg that left on green: light silent, not red: going".into(),
        );
        true
    }

    fn approach_turn_cmd(&self, deg: f32) -> LegCmd {
        LegCmd {
            id: 0,
            name: "approach.turn".into(),
            kind: LegKind::Turn { deg },
            speed_mm_s: to_u16(self.cfg.run.turn_speed_dps),
            timeout_ms: s_to_ms(self.cfg.run.turn_timeout_s),
            max_dist_mm: TURN_MAX_DIST_MM,
        }
    }

    /// Axle bearing of one camera sample. Range: the vision range if given, else
    /// `[bottle] default_range_mm` ahead of the axle; then, if that bearing is within 10 deg (the
    /// front beam sees the bottle) and a recent front reading exists, the bottle is put at that
    /// front distance instead.
    fn axle_bearing(&self, cam_b: f32, dist: Option<f32>, front: Option<u16>) -> Option<f32> {
        let cam = &self.cfg.camera;
        let prov = match dist {
            Some(d) if d > 0.0 => camera_to_axle_bearing(cam, cam_b, BottleRange::Camera(d as f64)),
            _ => camera_to_axle_bearing(
                cam,
                cam_b,
                BottleRange::AxleY(self.cfg.bottle.default_range_mm),
            ),
        }?;
        match front {
            Some(f) if prov.abs() <= FRONT_BEAM_DEG => {
                // the front ToF sees the bottle or its stand: range to the bottle centre
                let y = if self.cfg.drive_in() {
                    self.centre_from_front(f as f64)
                } else {
                    f as f64
                };
                camera_to_axle_bearing(cam, cam_b, BottleRange::AxleY(y)).or(Some(prov))
            }
            _ => Some(prov),
        }
    }

    /// Front reading (axle mm) if one arrived within bottle_window_s.
    fn front_recent(&self, now: f64) -> Option<u16> {
        (now - self.front_at <= self.cfg.run.bottle_window_s)
            .then_some(self.front_mm)
            .flatten()
    }

    /// Axle-frame front distance at which the grab happens.
    fn grab_point_mm(&self) -> f64 {
        self.cfg.tof.front.y_mm + self.grab_reading
    }

    /// ScanAim max range (front reading, along the beam): bottle range estimate + 200, capped
    /// at scan_max_range_mm. Estimate: vision range, else the front reading, else
    /// default_range_mm.
    fn scan_range(&self, now: f64) -> f64 {
        let b = &self.cfg.bottle;
        let win = self.cfg.run.bottle_window_s;
        let mut vis: Vec<f32> = self
            .bottle
            .iter()
            .filter(|s| now - s.at <= win && s.aimable())
            .filter_map(|s| s.dist.filter(|d| *d > 0.0))
            .collect();
        let axle = median(&mut vis)
            .map(|d| self.cfg.camera.y_mm + d as f64)
            .or(self.front_recent(now).map(|f| f as f64))
            .unwrap_or(b.default_range_mm);
        let reading = (axle - self.cfg.tof.front.y_mm).max(0.0);
        (reading + 200.0).min(b.scan_max_range_mm).max(1.0)
    }

    /// Close ScanAim at the pre-grab stop: max range = the expected front reading + 150 mm.
    fn centre_scan_cmd(&self, now: f64) -> LegCmd {
        let b = &self.cfg.bottle;
        let y = self.cfg.tof.front.y_mm;
        let planned = b.drive_in_mm;
        let reading = self
            .front_fresh(now)
            .map(|f| f as f64 - y)
            .unwrap_or(self.standoff_reading + self.drive_in_left.unwrap_or(planned) - planned);
        let max_r = (reading + CENTRE_SCAN_RANGE_MARGIN_MM).clamp(200.0, b.scan_max_range_mm);
        let rate = if b.scan_speed_dps > 0.0 {
            b.scan_speed_dps
        } else {
            20.0
        };
        let hw = b.centre_scan_half_width_deg;
        let t = 1.0 + 6.0 + 1.5 * 5.0 * hw / rate + 2.0;
        LegCmd {
            id: 0,
            name: "approach.centre".into(),
            kind: LegKind::ScanAim {
                half_width_deg: hw as f32,
                max_range_mm: to_u16(max_r),
            },
            speed_mm_s: to_u16(b.scan_speed_dps),
            timeout_ms: s_to_ms(t),
            max_dist_mm: TURN_MAX_DIST_MM,
        }
    }

    /// The close ScanAim ended. Done: the heading now points the front ToF (and the claw line)
    /// at the stand's centre; the drive-in length is re-taken from its closest reading. Anything
    /// else: the approach heading stays, so does the drive-in (no worse than without the step).
    fn centre_scan_done(
        &mut self,
        now: f64,
        r: LegResult,
        dist_mm: i32,
        yaw_deg: f32,
        out: &mut Vec<Out>,
    ) {
        let planned = self.cfg.bottle.drive_in_mm;
        let before = self.drive_in_left.unwrap_or(planned);
        if r == LegResult::Done && dist_mm > 0 {
            let axle = dist_mm as f64 + self.cfg.tof.front.y_mm;
            let left = self.centre_from_front(axle) - self.cfg.arm.claw_y_mm;
            if (-10.0..=planned + APPROACH_SLACK_MM).contains(&left) {
                self.drive_in_left = Some(left.max(0.0));
                log(
                    out,
                    Level::Info,
                    format!(
                        "centre scan: turned {yaw_deg:.1} deg onto the stand centre, closest front reading {dist_mm} mm: drive-in {left:.0} mm (was {before:.0})"
                    ),
                );
                // the scan centred the BEAM: trim for the beam's mount yaw and the claw's side
                // offset so the claw line goes through the stand centre (+ = left)
                let centre = left + self.cfg.arm.claw_y_mm;
                let l_sensor = (centre - self.cfg.tof.front.y_mm).max(1.0);
                let trim = (self.cfg.tof.front.yaw_deg * l_sensor / centre
                    + (self.cfg.arm.claw_x_mm / centre).atan().to_degrees())
                    as f32;
                if trim.abs() >= CENTRE_TRIM_MIN_DEG {
                    log(
                        out,
                        Level::Info,
                        format!(
                            "centre scan: trim {trim:+.1} deg (tof.front.yaw_deg {:+.1}, claw x {:+.0} mm)",
                            self.cfg.tof.front.yaw_deg, self.cfg.arm.claw_x_mm
                        ),
                    );
                    let mut c = self.approach_turn_cmd(trim);
                    c.name = "approach.centre.trim".into();
                    self.cur = Some(c);
                    self.cur_target = None;
                    self.send(now, out);
                    return;
                }
            } else {
                // aimed at something else (a wall, the arm?): turn back to the approach heading
                log(
                    out,
                    Level::Warn,
                    format!(
                        "centre scan: turned {yaw_deg:.1} deg, closest front reading {dist_mm} mm = {left:.0} mm to the grab spot (want 0..{:.0}): not the stand, turning back, keeping the drive-in {before:.0} mm",
                        planned + APPROACH_SLACK_MM
                    ),
                );
                if yaw_deg.abs() >= 0.5 {
                    let mut c = self.approach_turn_cmd(-yaw_deg);
                    c.name = "approach.centre.undo".into();
                    self.cur = Some(c);
                    self.cur_target = None;
                    self.send(now, out);
                    return;
                }
            }
        } else {
            log(
                out,
                Level::Warn,
                format!(
                    "centre scan {r:?} (turned {yaw_deg:.1} deg): keeping the approach heading and the drive-in {before:.0} mm"
                ),
            );
        }
        self.advance(now);
        self.confirmed = true;
    }

    /// Log the Pi's own view of a ScanAim (10 Hz front + heading pairs, so ~2 deg steps): per
    /// sweep (a run of turning one way) the closest reading, the run within SCAN_VIEW_BAND_MM of
    /// it, its centre and width, in deg from the heading at the scan start. Then cleared.
    fn log_scan_view(&mut self, name: &str, out: &mut Vec<Out>) {
        let v = std::mem::take(&mut self.scan_view);
        let text = scan_view_text(&v);
        log(out, Level::Info, format!("{name} (Pi view, 10 Hz): {text}"));
    }

    fn scan_cmd(&self) -> LegCmd {
        let b = &self.cfg.bottle;
        let rate = if b.scan_speed_dps > 0.0 {
            b.scan_speed_dps
        } else {
            20.0
        };
        // ESP32: settle + 6 s + 1.5 x sweep (-hw, +hw, -hw = 5 hw of turning); + 2 s margin
        let t = 1.0 + 6.0 + 1.5 * 5.0 * b.scan_half_width_deg / rate + 2.0;
        LegCmd {
            id: 0,
            name: "approach.scan".into(),
            kind: LegKind::ScanAim {
                half_width_deg: b.scan_half_width_deg as f32,
                max_range_mm: to_u16(self.scan_range_mm),
            },
            speed_mm_s: to_u16(b.scan_speed_dps),
            timeout_ms: s_to_ms(t),
            max_dist_mm: TURN_MAX_DIST_MM,
        }
    }

    fn reverse_cmd(&self) -> LegCmd {
        self.reverse_named("approach.reverse")
    }

    fn reverse_named(&self, name: &str) -> LegCmd {
        let b = &self.cfg.bottle;
        LegCmd {
            id: 0,
            name: name.into(),
            kind: LegKind::Reverse {
                mm: to_u16(b.retreat_mm),
            },
            speed_mm_s: to_u16(b.approach_speed_mm_s),
            timeout_ms: s_to_ms(b.retreat_mm / b.approach_speed_mm_s.min(120.0) + 3.0),
            max_dist_mm: to_u16(b.retreat_mm + 100.0),
        }
    }

    /// c: camera-aimed approach with a fresh sighting and no ScanAim Done before it:
    /// `Stop::ObjectConfirmed` (the host vouches it is the bottle); else `Stop::Object`.
    fn approach_stop(&self, now: f64) -> Stop {
        let mm = to_u16(if self.cfg.drive_in() {
            self.standoff_reading
        } else {
            self.grab_reading
        });
        if !self.scan_aimed && self.fresh_bearing(now) {
            Stop::ObjectConfirmed { mm }
        } else {
            Stop::Object { mm }
        }
    }

    fn approach_cmd(&self, now: f64) -> LegCmd {
        let b = &self.cfg.bottle;
        if self.cfg.drive_in() {
            // stop drive_in_mm short of the grab spot: on the front reading, and at the latest on
            // the encoders (exact max_dist from the anchor, no slack: the ToF may lose the bottle)
            let target = self.cfg.arm.claw_y_mm + b.drive_in_mm;
            // always an object stop: it holds the aimed heading (a Distance stop would snap it
            // back to the grid), also with only a camera range to go on
            let (stop, max_dist) = match self.approach_anchor {
                // camera range only: not an encoder finish, drive on until the front ToF stops it
                Some((_, CAMERA_RANGE)) if self.approach_far.is_some() => {
                    let (budget, done) = self.approach_far.unwrap_or_default();
                    (
                        self.approach_stop(now),
                        (budget - done).min(b.approach_max_dist_mm).max(1.0),
                    )
                }
                Some((c, _)) => (
                    self.approach_stop(now),
                    (c - target).max(1.0).min(b.approach_max_dist_mm),
                ),
                None => (self.approach_stop(now), b.approach_max_dist_mm),
            };
            return LegCmd {
                id: 0,
                name: "approach".into(),
                kind: LegKind::Straight { stop },
                speed_mm_s: to_u16(b.approach_speed_mm_s),
                timeout_ms: s_to_ms(b.approach_timeout_s),
                max_dist_mm: to_u16(max_dist),
            };
        }
        let mut max_dist = b.approach_max_dist_mm;
        let front = self
            .front_recent(now)
            .map(|f| f as f64)
            .or(self.scan_front_axle);
        if let Some(f) = front {
            max_dist = max_dist.min((f - self.grab_point_mm() + APPROACH_SLACK_MM).max(1.0));
        }
        LegCmd {
            id: 0,
            name: "approach".into(),
            kind: LegKind::Straight {
                stop: self.approach_stop(now),
            },
            speed_mm_s: to_u16(b.approach_speed_mm_s),
            timeout_ms: s_to_ms(b.approach_timeout_s),
            max_dist_mm: to_u16(max_dist),
        }
    }

    /// Make progress until something must be waited for.
    fn pump(&mut self, now: f64, out: &mut Vec<Out>) {
        loop {
            if !self.is_active()
                || self.paused.is_some()
                || self.in_flight.is_some()
                || self.grab.is_some()
                || self.arm_blocked.is_some()
                || self.hold_until.is_some_and(|t| now < t)
                || self.cal_holding(now, out)
            {
                return;
            }
            if self.mode == Mode::Manual && !self.manual_busy {
                return;
            }
            if self.idx >= self.steps.len() {
                if self.mode == Mode::Manual {
                    self.steps.clear();
                    self.idx = 0;
                    self.reset_step();
                    self.manual_busy = false;
                    if self.dry {
                        self.note = Some("dry grab done".into());
                        log(
                            out,
                            Level::Info,
                            "manual DRY grab done (no bottle checks)".into(),
                        );
                    } else {
                        self.note = Some("grab done".into());
                        log(out, Level::Info, "manual grab done".into());
                    }
                } else {
                    log(
                        out,
                        Level::Info,
                        format!(
                            "run done: {:.1} s (red wait {:.1} s){}",
                            self.elapsed(now),
                            self.red_wait(now),
                            if self.grab_skipped {
                                ", grab skipped"
                            } else {
                                ""
                            }
                        ),
                    );
                    self.finish(now, RunResult::Done, out);
                }
                return;
            }
            let step = self.steps[self.idx].clone();
            // no deposit to do (no bottle, arm not in the carry pose): finish without asking Next
            if matches!(step, Step::Deposit)
                && self.grab.is_none()
                && let Some((level, why)) = self.deposit_skip()
            {
                log(out, level, format!("deposit at the finish skipped: {why}"));
                self.advance(now);
                continue;
            }
            if self.mode == Mode::Assisted
                && self.cfg.run.assisted_confirm
                && step.needs_confirm()
                && !self.confirmed
            {
                self.awaiting_confirm = true;
                return;
            }
            // 22: a light-phase leg ended on red / light silent: wait for a fresh green
            if self.light_passed {
                self.light_hold = false;
            }
            if self.light_hold && !self.light_gate(now, out) {
                self.maybe_light_cal(now, out);
                return;
            }
            // a step already under way (retry, red-light or pause re-send)
            self.hold_until = None;
            if self.cur.is_some() {
                if step.is_light()
                    && !self.light_passed
                    && !self.light_resume_go(now, out)
                    && !self.light_gate(now, out)
                {
                    self.maybe_light_cal(now, out);
                    return;
                }
                if self.sent_once {
                    match self.resend_turn(now, out) {
                        Err(()) => return,
                        Ok(true) => {
                            self.advance(now);
                            continue;
                        }
                        Ok(false) => {}
                    }
                }
                self.send(now, out);
                return;
            }
            // arm flicker: wait out the 1 s debounce before deciding at the approach/grab
            if matches!(
                step,
                Step::ApproachTurn | Step::PreGrab | Step::Grab | Step::Deposit
            ) && !self.arm_available
                && self.arm_lost_at.is_some_and(|t| now - t < ARM_DEBOUNCE_S)
            {
                return;
            }
            match step {
                Step::Leg(l, _) => {
                    self.cur = Some(l.cmd.clone());
                    self.cur_target = self.turn_targets.get(self.idx).copied().flatten();
                    self.choose_turn180(now, out);
                    self.aim_planned_turn(out);
                    if l.traffic_light
                        && !self.light_passed
                        && !self.light_turn_go(now, out)
                        && !self.light_gate(now, out)
                    {
                        self.maybe_light_cal(now, out);
                        return;
                    }
                    self.send(now, out);
                    return;
                }
                Step::ApproachTurn => {
                    if self.retreat_pending {
                        self.cur = Some(self.reverse_cmd());
                        self.send(now, out);
                        return;
                    }
                    if self.cfg.run.on_no_arm == OnNoArm::Fail && !self.arm_ready(now, out) {
                        return;
                    }
                    // the robot is stopped after the bottle leg: calibrate the gyro first
                    if !self.approach_cal_done {
                        self.approach_cal_done = true;
                        if self.start_cal(now, false, "before the bottle approach", out) {
                            return;
                        }
                    }
                    self.scan_range_mm = self.scan_range(now);
                    let b = &self.cfg.bottle;
                    let front = self
                        .front_mm
                        .map_or("unknown".to_string(), |v| format!("{v} mm"));
                    let win = self.cfg.run.bottle_window_s;
                    let recent: Vec<BottleSample> = self
                        .bottle
                        .iter()
                        .filter(|s| now - s.at <= win)
                        .copied()
                        .collect();
                    let n_all = recent.len();
                    // camera bearings -> axle bearings (camera is off-centre)
                    let front_recent = (now - self.front_at <= win)
                        .then_some(self.front_mm)
                        .flatten();
                    // clipped samples (box at a frame edge): bearing biased inward, not aimed at
                    let n_clipped = recent.iter().filter(|s| s.found && s.clipped).count();
                    let found: Vec<Option<f32>> = recent
                        .iter()
                        .filter(|s| s.aimable())
                        .map(|s| {
                            s.bearing
                                .and_then(|br| self.axle_bearing(br, s.dist, front_recent))
                        })
                        .collect();
                    let mut ok: Vec<f32> = found
                        .iter()
                        .flatten()
                        .copied()
                        .filter(|br| (br.abs() as f64) <= b.max_bearing_deg)
                        .collect();
                    let n_found = found.len() + n_clipped;
                    let n_wide = found.iter().flatten().count() - ok.len();
                    let clip = if n_clipped > 0 {
                        format!(", {n_clipped} clipped ignored")
                    } else {
                        String::new()
                    };
                    if let Some(br0) = median(&mut ok) {
                        if self.approach_retry == 0 {
                            self.had_bearing = true;
                        }
                        // aim the claw line (claw_x_mm right of the axle), not the axle line
                        let mut dists: Vec<f32> = recent
                            .iter()
                            .filter(|s| s.aimable())
                            .filter_map(|s| s.dist.filter(|d| *d > 0.0))
                            .collect();
                        let range = median(&mut dists)
                            .map(|d| self.cfg.camera.y_mm + d as f64)
                            .or(front_recent.map(|f| self.centre_from_front(f as f64)))
                            .unwrap_or(self.cfg.bottle.default_range_mm)
                            .max(100.0);
                        let br = br0 + (self.cfg.arm.claw_x_mm / range).atan().to_degrees() as f32;
                        let used = ok.len();
                        if br.abs() < MIN_APPROACH_TURN_DEG {
                            log(
                                out,
                                Level::Info,
                                format!(
                                    "bottle approach: vision, median bearing {br:.1} deg of {used} found samples ({n_all} in {win} s{clip}), no turn needed; front {front}"
                                ),
                            );
                            self.advance(now);
                            continue;
                        }
                        log(
                            out,
                            Level::Info,
                            format!(
                                "bottle approach: vision, turn {br:.1} deg (median of {used} found samples, {n_all} in {win} s{clip}), then front ToF; front {front}"
                            ),
                        );
                        self.cur = Some(self.approach_turn_cmd(br));
                        self.cur_target = self.yaw.map(|y| y + self.frame_offset + br);
                        self.send(now, out);
                        return;
                    } else if n_wide > 0 {
                        log(
                            out,
                            Level::Warn,
                            format!(
                                "bottle approach: {n_wide} bearings beyond max {} deg ignored: front ToF only ({n_found} found of {n_all} samples{clip}); front {front}",
                                b.max_bearing_deg
                            ),
                        );
                    } else if n_clipped > 0 {
                        log(
                            out,
                            Level::Warn,
                            format!(
                                "bottle approach: only clipped sightings ({n_clipped} of {n_all} samples, box at the frame edge, bearing biased): front ToF only; front {front}"
                            ),
                        );
                    } else {
                        log(
                            out,
                            Level::Info,
                            format!(
                                "bottle approach: no fresh vision ({n_found} found of {n_all} samples in {win} s): front ToF only; front {front}"
                            ),
                        );
                    }
                    self.advance(now);
                    // the straight approach follows without another Next
                    self.confirmed = true;
                }
                Step::ApproachScan => {
                    let scan = match self.cfg.bottle.scan_mode {
                        ScanMode::Always => true,
                        ScanMode::Off => false,
                        ScanMode::Retry => self.approach_retry > 0 || !self.had_bearing,
                    };
                    if !scan && !self.retreat_pending {
                        log(
                            out,
                            Level::Info,
                            format!(
                                "no ScanAim (scan_mode {:?}): approach on the camera aim",
                                self.cfg.bottle.scan_mode
                            )
                            .to_lowercase(),
                        );
                        self.advance(now);
                        self.confirmed = true;
                        continue;
                    }
                    let cmd = if self.retreat_pending {
                        self.reverse_cmd()
                    } else {
                        self.scan_front_axle = None;
                        self.scan_aimed = false;
                        self.scan_view.clear();
                        self.scan_cmd()
                    };
                    self.cur = Some(cmd);
                    self.send(now, out);
                    return;
                }
                Step::CentreScan => {
                    let cmd = self.centre_scan_cmd(now);
                    if let LegKind::ScanAim {
                        half_width_deg,
                        max_range_mm,
                    } = cmd.kind
                    {
                        log(
                            out,
                            Level::Info,
                            format!(
                                "centre scan: front ToF sweep +-{half_width_deg:.0} deg (max range {max_range_mm} mm) at the pre-grab stop, arm at rest, to centre the jaws on the stand"
                            ),
                        );
                    }
                    self.scan_view.clear();
                    self.cur = Some(cmd);
                    self.send(now, out);
                    return;
                }
                Step::ApproachBack => {
                    // finding 27: back off before the 180 unless the front is clear (reading)
                    let reading = self
                        .front_recent(now)
                        .map(|f| f as f64 - self.cfg.tof.front.y_mm);
                    let clear = reading.is_some_and(|r| r >= BACK_CLEAR_MM);
                    if clear && !self.approach_missed {
                        log(
                            out,
                            Level::Info,
                            format!(
                                "no back-off: front reading {:.0} mm >= {BACK_CLEAR_MM} mm",
                                reading.unwrap_or(0.0)
                            ),
                        );
                        self.advance(now);
                        continue;
                    }
                    log(
                        out,
                        Level::Info,
                        format!(
                            "back-off {:.0} mm before the 180 (front reading {}{})",
                            self.cfg.bottle.retreat_mm,
                            reading.map_or("unknown".to_string(), |r| format!("{r:.0} mm")),
                            if self.approach_missed {
                                ", approach missed"
                            } else {
                                ""
                            }
                        ),
                    );
                    self.cur = Some(self.reverse_named("approach.back"));
                    self.send(now, out);
                    return;
                }
                Step::ApproachStraight => {
                    if self.cfg.drive_in() {
                        self.approach_anchor = self.centre_anchor(now);
                        self.approach_legs += 1;
                        let target = self.cfg.arm.claw_y_mm + self.cfg.bottle.drive_in_mm;
                        match self.approach_anchor {
                            Some((c, CAMERA_RANGE)) => {
                                if self.approach_far.is_none() {
                                    self.approach_far = Some((self.far_budget(c, target), 0.0));
                                }
                                let (budget, done) = self.approach_far.unwrap_or_default();
                                log(
                                    out,
                                    Level::Info,
                                    format!(
                                        "approach: camera range only (front ToF sees nothing): driving on the camera bearing until the front ToF sees the stand, at most {:.0} mm more",
                                        budget - done
                                    ),
                                );
                            }
                            _ => self.approach_far = None,
                        }
                        log(
                            out,
                            Level::Info,
                            match self.approach_anchor {
                                Some((c, src)) => format!(
                                    "approach: bottle centre {c:.0} mm ahead of the axle ({src}); pre-grab stop at {:.0}",
                                    self.cfg.arm.claw_y_mm + self.cfg.bottle.drive_in_mm
                                ),
                                None => "approach: no range to the bottle (no front reading, no camera range): stopping on the front ToF only".into(),
                            },
                        );
                    }
                    let cmd = self.approach_cmd(now);
                    if let LegKind::Straight { stop } = cmd.kind {
                        log(
                            out,
                            Level::Info,
                            format!(
                                "approach stop {stop:?} ({})",
                                if matches!(stop, Stop::ObjectConfirmed { .. }) {
                                    "fresh camera bearing, no ScanAim"
                                } else if self.scan_aimed {
                                    "after ScanAim Done"
                                } else {
                                    "no fresh camera bearing"
                                }
                            ),
                        );
                    }
                    self.cur = Some(cmd);
                    self.send(now, out);
                    return;
                }
                Step::DriveIn => {
                    let left = self.drive_in_left.unwrap_or(self.cfg.bottle.drive_in_mm);
                    if left < DRIVE_IN_MIN_MM {
                        log(
                            out,
                            Level::Info,
                            format!("drive-in: {left:.0} mm left, already at the grab spot"),
                        );
                        self.advance(now);
                        continue;
                    }
                    log(
                        out,
                        Level::Info,
                        format!(
                            "drive-in: {left:.0} mm on the encoders, jaws open around the bottle"
                        ),
                    );
                    self.cur = Some(self.drive_in_cmd(left));
                    self.send(now, out);
                    return;
                }
                Step::Deposit => {
                    // never blocks or fails the run: no arm = finish without the set-down
                    if !self.arm_available {
                        log(
                            out,
                            Level::Warn,
                            format!("deposit at the finish skipped: {ARM_UNAVAILABLE}"),
                        );
                        self.advance(now);
                        continue;
                    }
                    if let Some((level, why)) = self.deposit_skip() {
                        log(out, level, format!("deposit at the finish skipped: {why}"));
                        self.advance(now);
                        continue;
                    }
                    let mut steps = self.floor_steps.clone().unwrap_or_default();
                    let first = steps[0].clone();
                    let poses = steps.len();
                    if self.cfg.arm.model_mode() && !self.servos_on {
                        // same as the grab: limp joints are woken one at a time into the first pose
                        let wake = self.cfg.arm.wake_steps(&first);
                        log(
                            out,
                            Level::Warn,
                            format!(
                                "arm limp: waking one joint at a time ({}), {:.0} ms apart; each joint jumps to the first pose",
                                self.cfg.arm.wake_order.join(", "),
                                self.cfg.arm.wake_ms
                            ),
                        );
                        steps.splice(0..0, wake);
                    }
                    log(
                        out,
                        Level::Info,
                        format!(
                            "deposit: {poses} poses ({}), robot standing still: setting the bottle down at the finish",
                            step_names(&steps)
                        ),
                    );
                    self.deposit_started = true;
                    self.note = Some("deposit: setting the bottle down".into());
                    let n = steps.len() as u16;
                    let first = steps[0].clone();
                    self.grab_run = steps;
                    self.send_pose(&first, Some([1, n]), out);
                    self.grab = Some(GrabProg {
                        pre: false,
                        deposit: true,
                        i: 0,
                        next_at: now + first.wait_ms as f64 / 1000.0,
                        lift_at: None,
                        check_from: None,
                        checked: false,
                    });
                    return;
                }
                Step::PreGrab | Step::Grab => {
                    let pre = matches!(step, Step::PreGrab);
                    if let Some(msg) = self.arm_problem() {
                        if self.skips_grab() {
                            self.skip_grab_auto(now, &msg, out);
                            continue;
                        }
                    }
                    if !self.arm_ready(now, out) {
                        return;
                    }
                    let mut steps = if pre {
                        self.pregrab_steps.clone()
                    } else if self.dry {
                        self.dry_steps.clone()
                    } else {
                        self.grab_steps.clone()
                    }
                    .unwrap_or_default();
                    let label = if pre { "pre-grab macro" } else { "grab macro" };
                    let Some(first) = steps.first().cloned() else {
                        log(out, Level::Warn, format!("{label} is empty"));
                        self.advance(now);
                        continue;
                    };
                    let poses = steps.len();
                    if self.cfg.arm.model_mode() && !self.servos_on {
                        // limp: no known start, the ESP32 would jump every joint at once
                        let wake = self.cfg.arm.wake_steps(&first);
                        log(
                            out,
                            Level::Warn,
                            format!(
                                "arm limp: waking one joint at a time ({}), {:.0} ms apart; each joint jumps to the first pose",
                                self.cfg.arm.wake_order.join(", "),
                                self.cfg.arm.wake_ms
                            ),
                        );
                        steps.splice(0..0, wake);
                    }
                    log(
                        out,
                        Level::Info,
                        format!(
                            "{label}: {poses} poses ({}){}",
                            step_names(&steps),
                            if self.dry { ", DRY RUN" } else { "" }
                        ),
                    );
                    if !pre
                        && !self.dry
                        && let Some(w) = &self.lift_skip
                    {
                        log(out, Level::Info, format!("lift check off: {w}"));
                    }
                    let n = steps.len() as u16;
                    let first = steps[0].clone();
                    self.grab_run = steps;
                    self.send_pose(&first, Some([1, n]), out);
                    self.grab = Some(GrabProg {
                        pre,
                        deposit: false,
                        i: 0,
                        next_at: now + first.wait_ms as f64 / 1000.0,
                        lift_at: None,
                        check_from: None,
                        checked: false,
                    });
                    return;
                }
            }
        }
    }
}

fn step_names(steps: &[GrabStep]) -> String {
    steps
        .iter()
        .map(|s| s.pose.as_str())
        .collect::<Vec<_>>()
        .join(", ")
}

fn is_scan(name: &str) -> bool {
    name == "approach.scan" || name == "approach.centre"
}

/// Text of the Pi's view of a ScanAim: (heading deg, front axle mm) samples split into sweeps
/// (turning one way); per sweep the closest reading and the run within SCAN_VIEW_BAND_MM of it
/// (gaps of one sample allowed), deg from the first sample's heading. "clipped" = the run
/// touches the sweep's end (its centre is biased).
fn scan_view_text(v: &[(f32, f32)]) -> String {
    if v.len() < 4 {
        return format!("{} samples, too few", v.len());
    }
    let y0 = v[0].0;
    // split by turning direction (steps under 0.05 deg join the current sweep)
    let mut segs: Vec<(usize, usize, f32)> = Vec::new();
    let (mut start, mut dir) = (0usize, 0.0f32);
    for i in 1..v.len() {
        let d = v[i].0 - v[i - 1].0;
        if d.abs() < 0.05 {
            continue;
        }
        let s = d.signum();
        if dir != 0.0 && s != dir {
            segs.push((start, i - 1, dir));
            start = i - 1;
        }
        dir = s;
    }
    segs.push((start, v.len() - 1, dir));
    let mut parts = Vec::new();
    let mut centres = Vec::new();
    for (lo0, hi0, dir) in segs.into_iter().filter(|(a, b, _)| b - a + 1 >= 4) {
        let seg = &v[lo0..=hi0];
        let (k, m) = seg
            .iter()
            .enumerate()
            .map(|(i, s)| (i, s.1))
            .fold((0, f32::INFINITY), |a, b| if b.1 < a.1 { b } else { a });
        let inside = |i: usize| seg[i].1 <= m + SCAN_VIEW_BAND_MM;
        let (mut lo, mut hi) = (k, k);
        let mut j = k;
        while j > 0 && lo - (j - 1) <= 2 {
            j -= 1;
            if inside(j) {
                lo = j;
            }
        }
        let mut j = k;
        while j + 1 < seg.len() && (j + 1) - hi <= 2 {
            j += 1;
            if inside(j) {
                hi = j;
            }
        }
        let (a, b) = (seg[lo].0 - y0, seg[hi].0 - y0);
        let clipped = lo == 0 || hi + 1 == seg.len();
        let c = 0.5 * (a + b);
        if !clipped {
            centres.push(c);
        }
        parts.push(format!(
            "sweep {} ({} samples, turning {}): closest {m:.0} mm (axle), run {:+.1}..{:+.1} deg, centre {c:+.1}, width {:.1}{}",
            parts.len() + 1,
            seg.len(),
            if dir >= 0.0 { "left" } else { "right" },
            a.min(b),
            a.max(b),
            (b - a).abs(),
            if clipped { ", clipped" } else { "" }
        ));
    }
    let mean = if centres.is_empty() {
        "no unclipped run".to_string()
    } else {
        format!(
            "mean centre of the unclipped runs {:+.1} deg",
            centres.iter().sum::<f32>() / centres.len() as f32
        )
    };
    format!(
        "{}; {mean}; end heading {:+.1} deg",
        parts.join("; "),
        v[v.len() - 1].0 - y0
    )
}

fn is_reverse(name: &str) -> bool {
    name == "approach.reverse" || name == "approach.back"
}

fn log(out: &mut Vec<Out>, level: Level, text: String) {
    out.push(Out::Log { level, text });
}

/// Median (sorts in place); None when empty.
fn median(v: &mut [f32]) -> Option<f32> {
    if v.is_empty() {
        return None;
    }
    v.sort_by(|a, b| a.total_cmp(b));
    let n = v.len();
    Some(if n % 2 == 1 {
        v[n / 2]
    } else {
        (v[n / 2 - 1] + v[n / 2]) / 2.0
    })
}
