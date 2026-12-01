//! # g5-run: the maze run brain
//!
//! Pure logic, no async, no I/O, deterministic. robotd owns the sockets, the ESP32 link and the
//! clock; it feeds [`Runner`] inputs stamped with a monotonic time `now_s` (seconds) and executes
//! the [`Out`] list each call returns, in order.
//!
//! ## Pieces
//! - [`Route::from_toml_str`] parses and validates `config/route.toml`; [`Route::expand`] flattens
//!   it into a [`Plan`] of [`LegCmd`]s per phase (`turn_after_deg` becomes an extra `<id>.turn` leg).
//! - [`RobotCfg::from_toml_str`] reads the `[run]`, `[bottle]`, `[arm]` sections of
//!   `config/robot.toml` (everything else ignored, missing keys = defaults).
//! - [`colour`]: the `[colour]` section, the colour sensor's red/green/none/sat rule and its vote
//!   debouncer (traffic-light backup; robotd decides when it stands in for the camera).
//! - [`ArmConfig`] turns poses (degrees per joint, -1 = keep) into 6 channel pulses and builds the
//!   grab macro.
//! - [`Runner`]: the run state machine.
//!
//! ## How robotd drives it
//! 1. `let mut r = Runner::new(&route, cfg);` then `r.on(now, In::ArmAvailable(features has arm))`
//!    whenever that is known, and `In::Light` / `In::Bottle` / `In::FrontMm` as vision and telemetry
//!    lines arrive (with their age in ms).
//! 2. `r.start(mode, now)` on `{"t":"run","cmd":"start"}`.
//! 3. `r.on(now, In::Tick)` at ~10 Hz, `In::LegDone` for every ESP32 LegDone (the runner ignores
//!    ids that are not the current leg), `In::Cmd(..)` for run stop/pause/resume, Next and grab,
//!    `In::LinkLost` when the link drops.
//! 4. Execute outputs: `SendLeg` -> protocol `Leg` (deg -> cdeg; for `Turn` legs `speed_mm_s` holds the
//!    turn rate in deg/s), `AbortLeg` -> `LegAbort`, `StopAll` -> `Stop`, `ArmPose` -> `ArmPose`,
//!    `GyroCalibrate` / `ZeroHeading` -> the protocol messages of that name, `State` -> `run_state` push (add `run_id`), `Log` -> recorder, `Finished` -> close the run.
//!    `r.status(now)` gives a fresh snapshot any time (e.g. a 1 Hz push for elapsed time).
//!
//! ## Modes
//! - **auto**: inbound legs in order, then the bottle approach, the grab macro, the
//!   `[after_inbound]` turn (`after_inbound`), the return legs, done. One leg in flight at a time.
//! - **assisted**: the same plan, but before each leg, before the approach and before the grab
//!   it waits in state `paused` with message `press Next: <step>` until `Cmd(Next)` (only if
//!   `[run] assisted_confirm`, else exactly like auto). Retries and red-light re-sends need no Next.
//!   `Cmd(Grab)` while waiting before the approach or the grab counts as Next. If the arm is
//!   unavailable at the approach/grab and `on_no_arm = "fail"` it logs an error and waits (`paused`): Next skips the grab and
//!   goes on with the 180 and the return; `ArmAvailable(true)` continues with the grab.
//! - **manual**: no route. The runner stays `idle` (robotd/teleop drive); `Cmd(Grab)` runs the bottle
//!   approach + grab macro, then back to `idle` (message "grab done"). Failures of that macro (arm
//!   unavailable, a leg failing twice) log an error, put the message in the status and go back
//!   to idle; the run does not end. Only `Cmd(Stop)` ends a manual run. No run time limit.
//!
//! ## Rules
//! - **Red light** (the `traffic_light` leg, inbound only; the light is ignored elsewhere): before
//!   sending it, a fresh red (age <= `light_fresh_ms`) -> `waiting_light` until a fresh green. No fresh
//!   reading (or `LightState::None`) -> wait; after `light_unknown_wait_s` it goes if
//!   `go_if_light_unknown`, else keeps waiting (the run time limit ends it). After a red, only a
//!   fresh green releases it. A fresh red while the leg is in flight -> `AbortLeg`, wait for green,
//!   re-send the same leg with a new wire id. Red wait (red seen -> resume) goes to `red_wait_s` and
//!   is excluded from `elapsed_s` and from the `max_run_s` limit.
//! - **Gyro calibration** (`[run] gyro_cal_ms`, 0 = off): `Out::GyroCalibrate{ms}` only with no leg in
//!   flight and, after a leg, `[run] gyro_settle_ms` after its end; then no leg for ms + 300 ms. At run start (auto, assisted; then `Out::ZeroHeading` and the
//!   first leg), once per red-light wait (as soon as the robot is stopped on red; a green during the
//!   hold waits for its end) and before the bottle approach (after the bottle leg's LegDone, also
//!   for a manual Grab). Hold time is not driving time.
//! - **Bottle approach**: bottle samples of the last `[run] bottle_window_s` are fused: found = any
//!   found sample (a `clipped` one too, but it gives no bearing or range); each camera bearing is converted to an axle bearing with the `[camera]` pose
//!   ([`camera_to_axle_bearing`]; range = vision `dist_mm`, else `[bottle] default_range_mm` ahead of
//!   the axle; if that gives <= 10 deg and a recent `In::FrontMm` exists, the bottle is put at that
//!   front distance); bearing = median of those with |bearing| <= `max_bearing_deg`. A bearing ->
//!   `approach.turn` by it (skipped under 3 deg), then `approach.scan` = `LegKind::ScanAim`
//!   (half width `[bottle] scan_half_width_deg`, max range = range estimate + 200 capped at
//!   `scan_max_range_mm`; estimate = vision range, else front reading, else `default_range_mm`,
//!   as a ToF reading; sweep rate `scan_speed_dps`, 0 = ESP32 default), then `approach` = Straight
//!   with `Stop::Object { mm: grab reading }` at `approach_speed_mm_s`. Scan SensorLost (nothing in
//!   range) or any other non-Done: warn, keep the camera aim, approach anyway (no scan retry).
//!   Grab reading ([`RobotCfg::grab_reading`]): `[bottle] grab_reading_mm` if set, else
//!   `[arm] claw_y_mm` - `[bottle] radius_mm` - `[tof.front] y_mm`; at least
//!   `[safety] object_stop_mm` + 2; logged at run start. A miss (approach Done with a recent front
//!   reading more than 40 mm from the grab point, or Timeout / MaxDistance / TooClose / SensorLost /
//!   Stalled not within 40 mm): `approach.reverse` = `LegKind::Reverse { mm: retreat_mm }`,
//!   rescan, approach again; a second miss skips the grab (Error log, 180 + return; manual fails).
//!   `[bottle] scan_mode` (finding 25): "retry" (default) skips
//!   the first ScanAim when the camera gave a bearing (scan on the retry, or with no bearing); "off"
//!   never scans (the retry re-aims with the camera); "always" scans every time. Logged at start.
//!   Grab reading (finding 26): without the override = max(claw geometry, `[robot] nose_y_mm` +
//!   `[bottle] nose_clear_mm` - tof y, object_stop + 2) = 15.0 with defaults; the log names the
//!   winning term. Back-off (finding 27): after the grab step (done, skipped or missed), before
//!   the 180: `approach.back` = Reverse retreat_mm unless the front reading (axle - tof y) is
//!   at least 250 mm and the approach did not miss. Lift check (sim final): after the lift pose (before tuck) up to
//!   5 front readings newer than the lift (FrontMm - tof y, wait at most 1.5 s), median <
//!   `[bottle] lift_check_mm` (120) = miss: grip_open + stow (or tuck), then the run's one retry
//!   (reverse, ScanAim unless scan_mode off, approach, grab macro again); with the retry used:
//!   "grab SKIPPED", back-off, 180. No readings = grabbed. The light gates only the start of the light
//!   leg and of its turn (once the turn is sent a red is ignored, logged once); a red wait with
//!   fresh "none" readings pauses after 20 s ("red wait with no lamp in view for 20 s: check the
//!   light, Resume to go"; Resume goes). H2 planned turns are sent as target - run-frame heading
//!   when the yaw is known (within 180 deg of the plan). M1 a Reverse cut by Pause / ESP32
//!   reset / link loss is never re-sent (paused "ESP32 reset/pause during a reverse: check behind
//!   the robot; Resume skips the rest of the reverse"); a Distance-stop leg is re-sent with the
//!   rest (`In::LegTravel` before `In::EspReset`, or the Pause LegDone dist_mm; <= 20 mm left =
//!   done). M2 a retreat under 100 mm skips the grab. M3 an ESP32 reset mid-grab restarts the
//!   macro. M5/L1 "tuck" at run start and after a skipped grab; "stow" = [arm.poses] stow, else
//!   tuck. H-B scan not Done without a fresh camera bearing: no approach, grab skipped. 7b: a Turn ending TooClose pauses ("turn NAME stopped: side
//!   wall too close; re-centre the robot, Resume re-sends the remaining angle"), never re-sent
//!   blindly; a ScanAim TooClose is handled like not found; a camera-aimed approach (fresh
//!   bearing, no ScanAim Done before it) uses `Stop::ObjectConfirmed`. The log
//!   says how many samples were used. (`grab_axle_mm` is parsed, unused.)
//! - **Arm**: unavailable (`ArmAvailable(false)`, or `[arm] available = false` and never told true, or an
//!   invalid grab macro). `[run] on_no_arm = "skip"` (default): the approach still runs; at the grab
//!   it logs an Error "arm unavailable: grab SKIPPED, continuing with the 180 + return", does the 180
//!   and the return, and ends Done with message "grab skipped" (also if the arm drops mid-grab).
//!   `"fail"`: auto fails with "arm unavailable: servo driver (PCA9685) not detected" at the approach
//!   (before driving to the bottle); assisted waits for Next to skip. Manual Grab is always refused
//!   without an arm. Grab = one `ArmPose` per `grab_sequence` step. `[arm] pose_source = "model"`
//!   (default): poses by name from config/arm_model.json, attached by robotd with
//!   [`RobotCfg::attach_arm_model`] (missing model / pose / joint, pulse out of the joint's range or an
//!   unsafe armgeo check = grab refused, never clamped); ramp = the pose's `duration_ms`, wait =
//!   `duration_ms + settle_ms`; `claw_y_mm` = the model's `bottle.xy[1]`. With `In::ServosOn(false)`
//!   (limp) the first pose is sent one joint at a time (`wake_order`, `wake_ms` apart) and stow
//!   moves are skipped. `"degrees"` (legacy): `[arm.poses]`, waiting `step_ms` (on Tick time) after
//!   each; `duration_ms` = 3/4 of that wait. The lift check runs after `lift_check_pose`.
//!   `Cmd(GrabDry)` (manual only): the arm macro alone, in place: no approach, no lift check.
//! - **Leg results**: Done -> next. Timeout / MaxDistance / SensorLost / Stalled / TooClose -> retry
//!   once at speed x `retry_speed_factor` (new wire id); a second failure -> `StopAll` + Failed
//!   "leg in3 failed twice: Timeout". Refused -> fails at once. Aborted that we did not ask for ->
//!   `StopAll` + Finished Stopped. Runner watchdog: no LegDone within timeout_ms + 2 s -> `AbortLeg`,
//!   counted as Timeout. Run limit: `elapsed_s` > `max_run_s` -> `StopAll` + Failed "run time limit ...".
//! - **Commands**: Stop -> `StopAll` + Finished Stopped (state `idle`). Pause -> `AbortLeg` (if a leg
//!   is in flight), `paused`; Resume -> re-send the interrupted leg (new id). A LegDone(Done) that
//!   arrives while paused still counts. LinkLost -> `paused` with a message (no AbortLeg: robotd
//!   sends Stop; the ESP32 may finish the leg alone); Resume re-sends the leg unless its LegDone
//!   arrived meanwhile. The leg watchdog sleeps while paused.
//! - **Heading frame / turns (audit C1, H1)**: `In::Yaw` (telemetry, deg) gives the heading; the run
//!   frame is 0 at start (after the start ZeroHeading) and every planned turn has an absolute target
//!   (sum of the planned turns). A turn that is sent again (retry, watchdog, Resume after pause or
//!   link loss, after an ESP32 reset) turns target - heading (else what the last LegDone left), and
//!   counts as done within `turn_tol_deg`; with no yaw at all the run fails, never a blind turn.
//!   Resume with a leg still in flight waits <= 1 s for its LegDone. `In::EspReset` pauses
//!   ("ESP32 reset"), drops the leg and shifts the frame by the last yaw; Resume calibrates the gyro
//!   (no ZeroHeading) and continues.
//! - **Audit fixes**: red-light gate also covers the light leg's `.turn`; on the light leg, no fresh
//!   light reading for `light_timeout_ms` -> AbortLeg + hold ("no light reading: camera dead?", no
//!   blind go); red wait with no reading for 10 s -> pause "vision dead during red wait" (time counts).
//!   Approach Timeout/MaxDistance/TooClose: never retried forward; front within 40 mm of the grab
//!   point (tof.front.y_mm + grab_reading_mm) -> grab, else grab skipped + 180 + return; approach
//!   max_dist capped from the front reading. MaxDistance retry gets max_dist - dist + 100. TooClose is
//!   never retried. Arm lost mid-grab -> StopAll, pause (no stow pose: it could wake the arm after the Stop); before the
//!   grab ArmAvailable(false) is debounced 1 s. Refused within 1.5 s of a GyroCalibrate -> one retry
//!   after 0.5 s. Wire ids continue across runs. Approach and drive-in legs are object stops (the ESP32 holds
//!   the aimed heading, no grid snap), so `[heading] snap_window_deg` is not tied to the approach turn.
//! - **Run time**: `elapsed_s` (and the `max_run_s` limit) counts driving time only: wall time since
//!   start minus paused time (Pause, LinkLost), assisted waits for Next (incl. the arm-unavailable
//!   wait), red-light wait and gyro calibration holds, overlaps counted once. Waiting at an unknown
//!   light counts. `scored_s` = wall time - red wait (lab rule, shown on the panel);
//!   `max_run_s` limits `scored_s` minus paused time (Pause, LinkLost, ESP32 reset, vision dead;
//!   not while a red wait already runs), so a long pause never ends the run.
//! - **Light phase (sim finding 22)**: any LegDone of a light-phase leg (the light leg and its
//!   `.turn`) checks the latest light first: red within `light_timeout_ms`, or no reading for
//!   `light_timeout_ms` (unless the leg went blind on purpose), holds the next step at the light
//!   gate until a fresh green, even when the LegDone is Done. A re-send of a light step that already
//!   left on a green (after Pause, ESP32 reset, link loss, retry) waits only if the light is red
//!   (red wait under way or latest reading red); unknown or silent = go (silent: sent blind, no
//!   light watchdog), so a light out of view after a partial turn never blocks the run.

pub mod arm;
pub mod colour;
pub mod config;
mod error;
pub mod geom;
pub mod leg;
pub mod route;
pub mod runner;

pub use arm::{
    ARM_CHANNELS, ArmConfig, ArmModel, GrabStep, ModelBottle, ModelJoint, ModelPlan, ModelPose,
    PlanJoint, PoseSource,
};
pub use colour::{ColourCfg, ColourState, Debounced, Debouncer, LightMode};
pub use config::{
    BodyCfg, BottleCfg, CameraCfg, FrontTarget, HeadingCfg, LiftCheck, OnNoArm, RobotCfg, RunCfg,
    SafetyCfg, ScanMode, TofCfg, TofFrontCfg, TofSideCfg, Turn180Cfg,
};
pub use error::Error;
pub use geom::{BottleRange, camera_to_axle_bearing};
pub use leg::{LegCmd, LegKind, LegResult, Stop, WallSide};
pub use route::{AfterInbound, LegSpec, Plan, PlannedLeg, Route};
pub use runner::{
    ARM_UNAVAILABLE, Command, In, Level, LightState, Mode, Out, RunResult, RunState, RunStatus,
    Runner,
};
