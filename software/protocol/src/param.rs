//! Device-side tunables: one key per ESP32-side value in robot.toml.
//!
//! `Param` is `#[repr(u16)]` and **append-only**: never reorder or remove a variant (postcard
//! encodes the variant index, and robot.toml / robotd use the names). Each key carries its
//! robot.toml dotted name, its nominal default (CAD / research-note values), a unit and a one-line
//! description, so robotd, the panel and g5-motion all read the same table.
//!
//! Add a key: append one row at the END of the `params!` list below (and a robot.toml line).

macro_rules! params {
    ($( ($v:ident, $name:literal, $def:expr, $unit:literal, $doc:literal) ),* $(,)?) => {
        /// Device parameter key (see module docs). Wire: postcard variant index.
        #[derive(serde::Serialize, serde::Deserialize, Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
        #[repr(u16)]
        pub enum Param {
            $( #[doc = $doc] $v, )*
        }

        impl Param {
            /// Every key, in wire order.
            pub const ALL: &'static [Param] = &[ $( Param::$v, )* ];
            /// Number of keys.
            pub const COUNT: usize = Param::ALL.len();

            /// robot.toml dotted key, e.g. `drive.track_width_mm`.
            pub const fn name(self) -> &'static str {
                match self { $( Param::$v => $name, )* }
            }
            /// Nominal default (what the device uses until a SetParam arrives).
            pub const fn default_value(self) -> f32 {
                match self { $( Param::$v => $def, )* }
            }
            /// Unit, for docs and the panel.
            pub const fn unit(self) -> &'static str {
                match self { $( Param::$v => $unit, )* }
            }
            /// One-line description.
            pub const fn doc(self) -> &'static str {
                match self { $( Param::$v => $doc, )* }
            }
            /// Look a key up by its robot.toml name.
            pub fn from_name(s: &str) -> Option<Param> {
                match s { $( $name => Some(Param::$v), )* _ => None }
            }
            /// Index 0..COUNT (same as the wire index and `self as u16`).
            pub const fn index(self) -> usize {
                self as u16 as usize
            }
            /// Key from its index.
            pub fn from_index(i: usize) -> Option<Param> {
                Param::ALL.get(i).copied()
            }
        }
    };
}

params! {
    // ---- drive (wheels, encoders, motors) ----
    (DriveWheelDiameterLeftMm, "drive.wheel_diameter_left_mm", 69.85, "mm", "left wheel effective diameter (Du-Bro 275T listing; calibrate P3)"),
    (DriveWheelDiameterRightMm, "drive.wheel_diameter_right_mm", 69.85, "mm", "right wheel effective diameter (P3)"),
    (DriveTrackWidthMm, "drive.track_width_mm", 264.0, "mm", "wheel contact centre to centre (CAD rc5 est 242..264; P4)"),
    (DriveCountsPerRevLeft, "drive.counts_per_rev_left", 560.0, "counts", "encoder counts per wheel rev, x4 decode (7 PPR x 20:1 x 4 est; P2)"),
    (DriveCountsPerRevRight, "drive.counts_per_rev_right", 560.0, "counts", "same, right (P2)"),
    (DriveMotorSignLeft, "drive.motor_sign_left", 1.0, "sign", "+1/-1: raw duty sign that drives the left wheel forward (P1)"),
    (DriveMotorSignRight, "drive.motor_sign_right", -1.0, "sign", "+1/-1, right (esp32 MOTOR_RIGHT_INVERT = true; P1)"),
    (DriveEncoderSignLeft, "drive.encoder_sign_left", 1.0, "sign", "+1/-1: raw count direction for left forward (P1)"),
    (DriveEncoderSignRight, "drive.encoder_sign_right", -1.0, "sign", "+1/-1, right (esp32 ENC_RIGHT_INVERT = true; P1)"),
    (DriveMotorTrimLeft, "drive.motor_trim_left", 1.0, "ratio", "duty gain left, equalises L/R motors (P6)"),
    (DriveMotorTrimRight, "drive.motor_trim_right", 1.0, "ratio", "duty gain right (P6)"),
    (DriveDeadbandLeft, "drive.deadband_left", 0.0, "duty 0..1", "left |duty| below this is sent as 0 (P5)"),
    (DriveDeadbandRight, "drive.deadband_right", 0.0, "duty 0..1", "right |duty| below this is sent as 0 (P5)"),
    (DriveKs, "drive.ks", 0.12, "duty 0..1", "static feedforward duty when moving (est; duty sweep)"),
    (DriveKv, "drive.kv", 1.3, "duty per m/s", "velocity feedforward (est from 225 rpm no-load; duty sweep)"),
    (DriveDutySlew, "drive.duty_slew_per_s", 8.0, "duty/s", "max duty change per second (wheel slip guard)"),
    (DriveMaxDuty, "drive.max_duty", 1.0, "duty 0..1", "hard clamp on |duty| from the loops"),
    // ---- wheel speed loop ----
    (SpeedKp, "speed.kp", 0.4, "duty per m/s", "wheel speed PI proportional gain"),
    (SpeedKi, "speed.ki", 4.0, "duty per m", "wheel speed PI integral gain"),
    (SpeedIMax, "speed.i_max", 0.25, "duty 0..1", "integrator clamp"),
    (SpeedFilterAlpha, "speed.filter_alpha", 0.3, "0..1", "EMA weight of the new wheel speed sample"),
    // ---- heading loop ----
    (HeadingKp, "heading.kp", 5.0, "1/s", "yaw rate command per rad of heading error"),
    (HeadingKd, "heading.kd", 0.0, "s", "gyro rate damping"),
    (HeadingMaxRateDps, "heading.max_rate_dps", 90.0, "deg/s", "clamp on the heading loop yaw rate"),
    (HeadingSlewDps2, "heading.slew_dps2", 720.0, "deg/s^2", "yaw rate command slew"),
    (HeadingWallTrimTauS, "heading.wall_trim_tau_s", 3.0, "s", "pull the heading toward the leg axis while centred and parallel to both walls (0 = off)"),
    // ---- wall estimator + loop ----
    (WallLookaheadMm, "wall.lookahead_mm", 300.0, "mm", "lookahead distance: heading offset = atan(e / lookahead)"),
    (WallMaxAngleDeg, "wall.max_angle_deg", 20.0, "deg", "clamp on the wall loop heading offset"),
    (WallCorridorMm, "wall.corridor_mm", 500.0, "mm", "corridor width (lab manual via arena.md)"),
    (WallSumTolMm, "wall.sum_tol_mm", 40.0, "mm", "both walls valid only if Xl + Xr is within this of corridor_mm"),
    (WallJumpMm, "wall.jump_mm", 40.0, "mm", "jump gate: a step larger than this is held"),
    (WallJumpHold, "wall.jump_hold", 2.0, "samples", "samples to hold a jump before accepting it"),
    (WallValidN, "wall.valid_n", 3.0, "samples", "good samples to enter / bad samples to leave valid"),
    (WallMinMm, "wall.min_mm", 5.0, "mm", "readings below are 'no target'"),
    (WallMaxMm, "wall.max_mm", 1200.0, "mm", "readings above are 'no target'"),
    (WallOpenMm, "wall.open_mm", 350.0, "mm", "axle-to-wall distance above which a side counts as open"),
    (WallEFilter, "wall.e_filter", 0.5, "0..1", "EMA weight on the lateral error"),
    (WallKi, "wall.ki", 0.0, "rad per mm s", "integral on lateral error (0 = off)"),
    (WallSlowErrMm, "wall.slow_err_mm", 80.0, "mm", "slow down when |e| exceeds this"),
    (WallSlowAngleDeg, "wall.slow_angle_deg", 15.0, "deg", "slow down when |heading error| exceeds this"),
    (WallSlowSpeedMmS, "wall.slow_speed_mm_s", 150.0, "mm/s", "speed cap while slowed"),
    (WallBlendMs, "wall.blend_ms", 200.0, "ms", "ramp the lateral error in after a mode change"),
    // ---- turn ----
    (TurnMaxRateDps, "turn.max_rate_dps", 120.0, "deg/s", "turn profile peak yaw rate"),
    (TurnAccelDps2, "turn.accel_dps2", 360.0, "deg/s^2", "turn profile accel / decel"),
    (TurnKp, "turn.kp", 6.0, "1/s", "turn end P gain on remaining angle"),
    (TurnMinRateDps, "turn.min_rate_dps", 25.0, "deg/s", "minimum yaw rate while |err| > tolerance"),
    (TurnToleranceDeg, "turn.tolerance_deg", 1.0, "deg", "settled when |err| below this"),
    (TurnSettleRateDps, "turn.settle_rate_dps", 5.0, "deg/s", "and |rate| below this"),
    (TurnSettleMs, "turn.settle_ms", 100.0, "ms", "for this long"),
    (TurnGyroMismatchDeg, "turn.gyro_mismatch_deg", 15.0, "deg", "gyro vs encoder heading gap that means the gyro is bad"),
    // ---- limits ----
    (LimitsAccelMmS2, "limits.accel_mm_s2", 600.0, "mm/s^2", "forward speed ramp up"),
    (LimitsDecelMmS2, "limits.decel_mm_s2", 500.0, "mm/s^2", "ramp down and stop profiles"),
    (LimitsMaxSpeedMmS, "limits.max_speed_mm_s", 800.0, "mm/s", "clamp on any commanded forward speed (Drive, legs); ~no-load top speed est, so manual Drive can reach full duty"),
    (LimitsMaxTurnDps, "limits.max_turn_dps", 360.0, "deg/s", "clamp on any commanded yaw rate (Drive; spin at full duty is ~350 deg/s est)"),
    (LimitsMinSpeedMmS, "limits.min_speed_mm_s", 60.0, "mm/s", "floor speed at the end of a stop profile"),
    // ---- safety ----
    (SafetyFrontStopMm, "safety.front_stop_mm", 25.0, "mm", "front ToF (corrected) below this = emergency stop, any mode"),
    (SafetySideStopMm, "safety.side_stop_mm", 30.0, "mm", "side ToF (corrected) below this = too close"),
    (SafetyTooCloseEnable, "safety.too_close_enable", 1.0, "bool", "1 = side too-close veto and the front-lost forward clamp are on; the front braking to safety.front_stop_mm stays on either way (tof.range_trusted = 1)"),
    (SafetySensorTimeoutMs, "safety.sensor_timeout_ms", 150.0, "ms", "ToF value older than this is invalid"),
    (SafetyStallDuty, "safety.stall_duty", 0.25, "duty 0..1", "stall if the wheel is commanded to move with |duty| above this ..."),
    (SafetyStallMs, "safety.stall_ms", 600.0, "ms", "... with no counts for this long"),
    (SafetyLatencyMs, "safety.latency_ms", 50.0, "ms", "sensor + loop latency added to the front stop distance"),
    (SafetySensorLostMs, "safety.sensor_lost_ms", 500.0, "ms", "a leg that needs a sensor ends SensorLost after this long without it"),
    // ---- imu ----
    (ImuMountRollDeg, "imu.mount_roll_deg", 0.0, "deg", "IMU board roll vs robot (180 = upside down; P7)"),
    (ImuMountPitchDeg, "imu.mount_pitch_deg", 0.0, "deg", "IMU board pitch vs robot (P7)"),
    (ImuMountYawDeg, "imu.mount_yaw_deg", 0.0, "deg", "IMU board yaw vs robot (no effect on z rate; P8)"),
    (ImuGyroBiasDps, "imu.gyro_bias_dps", 0.0, "deg/s", "z gyro bias, sensor frame (GyroCalibrate sets it; P7)"),
    (ImuGyroScale, "imu.gyro_scale", 1.0, "ratio", "z gyro scale (P8)"),
    (ImuZuptMs, "imu.zupt_ms", 60.0, "ms", "still (no counts, motors off) this long = freeze yaw and re-estimate the gyro bias (0 = off)"),
    // ---- tof (raw -> corrected: scale * raw + offset; pose in robot frame, yaw CCW+ from +Y) ----
    (TofLeftOffsetMm, "tof.left.offset_mm", 0.0, "mm", "added after scale (P10)"),
    (TofLeftScale, "tof.left.scale", 1.0, "ratio", "(P10)"),
    (TofLeftXMm, "tof.left.x_mm", -100.0, "mm", "sensor x (CAD rc5)"),
    (TofLeftYMm, "tof.left.y_mm", 60.0, "mm", "sensor y (CAD rc5)"),
    (TofLeftYawDeg, "tof.left.yaw_deg", 90.0, "deg", "beam yaw, CCW+ from +Y (looks -X)"),
    (TofFrontOffsetMm, "tof.front.offset_mm", 0.0, "mm", "(P10)"),
    (TofFrontScale, "tof.front.scale", 1.0, "ratio", "(P10)"),
    (TofFrontXMm, "tof.front.x_mm", 0.0, "mm", "(CAD rc5)"),
    (TofFrontYMm, "tof.front.y_mm", 211.8, "mm", "(CAD rc5)"),
    (TofFrontYawDeg, "tof.front.yaw_deg", 0.0, "deg", "(looks +Y)"),
    (TofRightOffsetMm, "tof.right.offset_mm", 0.0, "mm", "(P10)"),
    (TofRightScale, "tof.right.scale", 1.0, "ratio", "(P10)"),
    (TofRightXMm, "tof.right.x_mm", 100.0, "mm", "(CAD rc5)"),
    (TofRightYMm, "tof.right.y_mm", 60.0, "mm", "(CAD rc5)"),
    (TofRightYawDeg, "tof.right.yaw_deg", -90.0, "deg", "(looks +X)"),
    // ---- appended later (keep appending below) ----
    (LegDefaultSpeedMmS, "leg.default_speed_mm_s", 250.0, "mm/s", "speed for a leg with speed_mm_s = 0"),
    (LegDefaultTimeoutMs, "leg.default_timeout_ms", 30000.0, "ms", "timeout for a forward leg with timeout_ms = 0 (turns: 1500 + 15 ms/deg)"),
    (LegStopTolMm, "leg.stop_tol_mm", 5.0, "mm", "Distance / FrontWall stop: done when the remaining distance is below this"),
    (LegBrakeMs, "leg.brake_ms", 300.0, "ms", "brake (both low) this long after a stop, then coast"),
    (HeadingSnapDeg, "heading.snap_deg", 90.0, "deg", "leg axis = heading rounded to this grid (maze is square to ZeroHeading); 0 = off"),
    (ImuTimeoutMs, "imu.timeout_ms", 100.0, "ms", "no gyro sample for this long = IMU lost (encoder yaw takes over)"),
    (LimitsDriveTtlMaxMs, "limits.drive_ttl_max_ms", 500.0, "ms", "upper clamp on Drive ttl_ms"),
    (LimitsLegTimeoutMaxMs, "limits.leg_timeout_max_ms", 30000.0, "ms", "upper clamp on every leg's timeout (also legs with timeout_ms = 0 and no stop)"),
    (HeadingSnapWindowDeg, "heading.snap_window_deg", 5.0, "deg", "snap the leg axis to the grid only when the start heading is this close to it; else hold the current heading"),
    (LegSettleMs, "leg.settle_ms", 250.0, "ms", "standstill before a turn (brake; the gyro bias is re-estimated meanwhile)"),
    (LimitsObjectSpeedMmS, "limits.object_speed_mm_s", 60.0, "mm/s", "max speed of a StopCond::Object leg (bottle approach)"),
    (SafetyObjectStopMm, "safety.object_stop_mm", 5.0, "mm", "front emergency threshold during a StopCond::Object leg"),
    (TofRangeTrusted, "tof.range_trusted", 0.0, "0/1", "1 = ToF ranges are real distances (protective film removed): enables ToF legs and the ToF safety vetoes; set 1 after removing the ToF film"),
    (SafetyLinkLostMaxMm, "safety.link_lost_max_mm", 600.0, "mm", "link lost mid-leg: the leg ends after at most this much more travel"),
    (LimitsLegMaxDistDefaultMm, "limits.leg_max_dist_default_mm", 3000.0, "mm", "max distance of a leg sent with max_dist_mm 0"),
    (SafetyWrongDirMs, "safety.wrong_dir_ms", 150.0, "ms", "a wheel turning against its command (above safety.stall_duty) this long stops everything: FaultCode::WrongDirection"),
    (ImuGyroSatDps, "imu.gyro_sat_dps", 490.0, "deg/s", "raw |gyro| at or above this is a saturated sample: dropped, encoder yaw used for that tick (BMI270 +-500 dps range)"),
    (TurnLeadMs, "turn.lead_ms", 80.0, "ms", "turn profile works on the yaw predicted this far ahead (yaw + rate x lead): cancels motor lag so the turn does not overshoot; ~ the motor lag"),
    (LimitsReverseMaxMm, "limits.reverse_max_mm", 300.0, "mm", "longest Reverse leg (no rear sensor); longer = BadArgument"),
    (LimitsReverseSpeedMmS, "limits.reverse_speed_mm_s", 120.0, "mm/s", "speed cap of a Reverse leg"),
    (TurnScanRateDps, "turn.scan_rate_dps", 20.0, "deg/s", "ScanAim sweep rate when the leg's speed_mm_s is 0"),
    (TurnScanBandMm, "turn.scan_band_mm", 15.0, "mm", "ScanAim aims at the centre of the readings within this of the closest one (bottle centre, not its edge)"),
    (TofLagMs, "tof.lag_ms", 20.0, "ms", "front ToF reading age vs the heading it is logged with (ranging + I2C); ScanAim shifts sample headings by rate x this"),
    (TofFovDeg, "tof.fov_deg", 18.0, "deg", "front ToF full field of view: an object's ScanAim run is this much wider than the object"),
    (TurnScanObjRMm, "turn.scan_obj_r_mm", 40.0, "mm", "largest object radius ScanAim reports as found: a closest run wider than such an object + tof.fov_deg + 4 deg (a wall) ends SensorLost"),
    (TurnSpinClearMm, "turn.spin_clear_mm", 30.0, "mm", "Turn / ScanAim rotation stops TooClose when a side ToF reads below this (tof.range_trusted = 1)"),
}

impl Param {
    /// Accepted values for this key (SetParam): finite, inside the key's range, and exactly +-1
    /// for the sign keys. Anything else is refused (AckResult::BadArgument) and the stored value
    /// stays unchanged. Ranges guard against typos and against values that switch a guard off;
    /// they are not tuning advice.
    ///
    /// Written as comparisons per arm, not a table of f32 bounds: the Xtensa LLVM backend has
    /// crashed on selects between f32 constants ("XtensaISD::PCREL_WRAPPER TargetConstantPool").
    pub fn valid(self, v: f32) -> bool {
        use Param::*;
        if !v.is_finite() {
            return false;
        }
        let r = |lo: f32, hi: f32| v >= lo && v <= hi;
        match self {
            DriveMotorSignLeft
            | DriveMotorSignRight
            | DriveEncoderSignLeft
            | DriveEncoderSignRight => v == 1.0 || v == -1.0,
            DriveWheelDiameterLeftMm | DriveWheelDiameterRightMm => r(40.0, 120.0),
            DriveTrackWidthMm => r(150.0, 350.0),
            DriveCountsPerRevLeft | DriveCountsPerRevRight => r(50.0, 10_000.0),
            DriveMotorTrimLeft | DriveMotorTrimRight => r(0.2, 2.0),
            DriveDeadbandLeft | DriveDeadbandRight => r(0.0, 0.5),
            DriveKs => r(0.0, 0.5),
            DriveKv => r(0.0, 5.0),
            DriveDutySlew => r(0.1, 100.0),
            DriveMaxDuty => r(0.05, 1.0),
            SpeedKp => r(0.0, 10.0),
            SpeedKi => r(0.0, 100.0),
            SpeedIMax => r(0.0, 1.0),
            SpeedFilterAlpha | WallEFilter => r(0.01, 1.0),
            HeadingKp => r(0.0, 50.0),
            HeadingKd => r(0.0, 10.0),
            HeadingMaxRateDps | TurnMaxRateDps => r(1.0, 720.0),
            HeadingSlewDps2 | TurnAccelDps2 => r(10.0, 100_000.0),
            HeadingWallTrimTauS => r(0.0, 60.0),
            WallLookaheadMm => r(10.0, 5000.0),
            WallMaxAngleDeg => r(1.0, 60.0),
            WallCorridorMm => r(100.0, 5000.0),
            WallSumTolMm | WallJumpMm => r(1.0, 500.0),
            WallJumpHold => r(0.0, 20.0),
            WallValidN => r(1.0, 20.0),
            WallMinMm => r(0.0, 100.0),
            WallMaxMm => r(200.0, 4000.0),
            WallOpenMm => r(50.0, 4000.0),
            WallKi => r(0.0, 10.0),
            WallSlowErrMm => r(1.0, 1000.0),
            WallSlowAngleDeg => r(1.0, 90.0),
            WallSlowSpeedMmS => r(10.0, 2000.0),
            WallBlendMs => r(0.0, 5000.0),
            TurnKp => r(0.0, 50.0),
            TurnMinRateDps => r(0.0, 180.0),
            TurnToleranceDeg => r(0.1, 10.0),
            TurnSettleRateDps => r(0.1, 90.0),
            TurnSettleMs => r(0.0, 2000.0),
            TurnGyroMismatchDeg => r(1.0, 180.0),
            LimitsAccelMmS2 | LimitsDecelMmS2 => r(10.0, 10_000.0),
            LimitsMaxSpeedMmS => r(1.0, 5000.0),
            LimitsMaxTurnDps => r(1.0, 5000.0),
            LimitsMinSpeedMmS => r(0.0, 500.0),
            SafetyFrontStopMm | SafetySideStopMm => r(5.0, 500.0),
            SafetyTooCloseEnable | TofRangeTrusted => r(0.0, 1.0),
            SafetySensorTimeoutMs => r(20.0, 500.0),
            SafetyStallDuty => r(0.05, 0.89),
            SafetyStallMs => r(50.0, 5000.0),
            SafetyLatencyMs => r(0.0, 500.0),
            SafetySensorLostMs => r(20.0, 5000.0),
            ImuMountRollDeg | ImuMountPitchDeg | ImuMountYawDeg => r(-180.0, 180.0),
            ImuGyroBiasDps => r(-10.0, 10.0),
            ImuGyroScale => r(0.8, 1.25),
            ImuZuptMs => r(0.0, 5000.0),
            TofLeftOffsetMm | TofFrontOffsetMm | TofRightOffsetMm => r(-100.0, 100.0),
            TofLeftScale | TofFrontScale | TofRightScale => r(0.5, 2.0),
            TofLeftXMm | TofFrontXMm | TofRightXMm => r(-300.0, 300.0),
            TofLeftYMm | TofFrontYMm | TofRightYMm => r(-300.0, 400.0),
            TofLeftYawDeg | TofFrontYawDeg | TofRightYawDeg => r(-180.0, 180.0),
            LegDefaultSpeedMmS => r(1.0, 2000.0),
            LegDefaultTimeoutMs => r(100.0, 600_000.0),
            LegStopTolMm => r(0.5, 100.0),
            LegBrakeMs => r(0.0, 5000.0),
            HeadingSnapDeg => r(0.0, 180.0),
            ImuTimeoutMs => r(20.0, 200.0),
            LimitsDriveTtlMaxMs => r(50.0, 2000.0),
            LimitsLegTimeoutMaxMs => r(1000.0, 60_000.0),
            HeadingSnapWindowDeg => r(0.0, 45.0),
            LegSettleMs => r(0.0, 2000.0),
            LimitsObjectSpeedMmS => r(1.0, 200.0),
            SafetyObjectStopMm => r(2.0, 100.0),
            SafetyLinkLostMaxMm => r(0.0, 3000.0),
            LimitsLegMaxDistDefaultMm => r(100.0, 10_000.0),
            SafetyWrongDirMs => r(50.0, 2000.0),
            ImuGyroSatDps => r(100.0, 4000.0),
            TurnLeadMs => r(0.0, 300.0),
            LimitsReverseMaxMm => r(10.0, 1000.0),
            LimitsReverseSpeedMmS => r(10.0, 400.0),
            TurnScanRateDps => r(2.0, 90.0),
            TurnScanBandMm => r(1.0, 100.0),
            TofLagMs => r(0.0, 200.0),
            TofFovDeg => r(0.0, 45.0),
            TurnScanObjRMm => r(5.0, 200.0),
            TurnSpinClearMm => r(5.0, 200.0),
        }
    }
}
