//! Message types. Add new variants at the END of an enum (postcard encodes the
//! variant index), and bump [`crate::PROTO_VERSION`] whenever the wire format changes.
use heapless::String;
use serde::{Deserialize, Serialize};

use crate::{Param, LOG_TEXT_LEN};

/// Firmware / host software version.
#[derive(Serialize, Deserialize, Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Version {
    pub major: u8,
    pub minor: u8,
    pub patch: u8,
}

/// Pi -> ESP32 envelope. `seq` is echoed back in [`DevMsg::Ack`].
#[derive(Serialize, Deserialize, Debug, Clone, PartialEq)]
pub struct HostFrame {
    pub seq: u16,
    pub msg: HostMsg,
}

/// ESP32 -> Pi envelope. `t_ms` = milliseconds since ESP32 boot (wraps after ~49 days).
#[derive(Serialize, Deserialize, Debug, Clone, PartialEq)]
pub struct DevFrame {
    pub t_ms: u32,
    pub msg: DevMsg,
}

/// Messages the Pi sends.
#[derive(Serialize, Deserialize, Debug, Clone, PartialEq)]
pub enum HostMsg {
    /// First message after opening the port. Device replies with [`DevMsg::Hello`].
    Hello {
        proto_version: u16,
        host_version: Version,
    },
    /// Keeps the watchdog fed. Send at >= 10 Hz. Any valid frame also feeds it.
    Heartbeat,
    /// Motor command, normalised duty: -[`MOTOR_FULL`]..=[`MOTOR_FULL`] (positive = forward).
    SetMotors { left: i16, right: i16 },
    /// Motors off and all servos limp (PCA9685 /OE high). Clears nothing else.
    Stop,
    /// One servo: pulse width in microseconds; `us == 0` = that channel off.
    SetServo { ch: u8, us: u16 },
    /// Whole arm (PCA9685 channels 0..6), pulse widths in us (0 = off), moved over `duration_ms`.
    ArmPose {
        us: [u16; ARM_JOINTS],
        duration_ms: u16,
    },
    /// Ask for one [`DevMsg::Telemetry`] now.
    RequestSensors,
    /// Change a runtime setting.
    SetConfig(Config),
    /// Zero both encoder counts.
    ResetEncoders,
    /// Ask the device to scan its I2C buses and report each one as [`DevMsg::I2cScan`].
    I2cScan,
    /// Pin discovery, only in the `probe` firmware build. Results come back as Log lines.
    Probe(ProbeCmd),
    // ---- v1 ----
    /// Start a leg (replaces any active leg/drive). Ends with [`DevMsg::LegDone`].
    Leg(Leg),
    /// Controlled stop of the active leg: decelerate, then LegDone Aborted. (`Stop` stays the hard stop.)
    LegAbort,
    /// Velocity command through the wheel-speed loop (teleop). Expires after `ttl_ms` (clamped to 500).
    /// `w_cdeg_s`: yaw rate, centi-deg/s, + = left (CCW). Too-close veto applies.
    Drive {
        v_mm_s: i16,
        w_cdeg_s: i32,
        ttl_ms: u16,
    },
    /// Set one device parameter (live).
    SetParam { key: Param, value: f32 },
    /// Device replies with one [`DevMsg::Param`] per key.
    GetParams,
    /// Integrated yaw := 0.
    ZeroHeading,
    /// Average the gyro for `ms` (robot must be still); result in a Log and DevMsg::Param ImuGyroBiasDps.
    GyroCalibrate { ms: u16 },
}

/// One leg of a route. Units: mm, mm/s, ms.
#[derive(Serialize, Deserialize, Debug, Clone, Copy, PartialEq, Eq)]
pub struct Leg {
    /// Echoed in LegDone and Telemetry.leg_id (0 = none, so use ids from 1).
    pub id: u16,
    pub kind: LegKind,
    /// Cruise speed (forward legs) or ignored (turns use turn.* params; 0 = default).
    pub speed_mm_s: u16,
    /// Leg ends Timeout after this (0 = device default 30 s).
    pub timeout_ms: u32,
    /// Leg ends MaxDistance after this much axle travel (0 = no limit).
    pub max_dist_mm: u16,
}

#[derive(Serialize, Deserialize, Debug, Clone, Copy, PartialEq, Eq)]
pub enum LegKind {
    /// Follow wall(s). `setpoint_mm` = axle-to-wall distance on `side`, 0 = corridor centre.
    FollowWall {
        side: WallSide,
        setpoint_mm: u16,
        stop: StopCond,
    },
    /// Gyro heading hold, no wall loop.
    Straight { stop: StopCond },
    /// Turn in place by `deg_c` centi-degrees (relative, + = left / CCW).
    Turn { deg_c: i32 },
    /// Arc of `radius_mm` (+ = centre on the left) through `deg_c`. May be Refused in v1.
    Arc { radius_mm: i16, deg_c: i32 },
    /// Drive straight BACKWARDS `mm` (axle travel, 1..=limits.reverse_max_mm, else BadArgument),
    /// heading held as in Straight. Speed = `speed_mm_s` (magnitude) capped at
    /// limits.reverse_speed_mm_s (0 = that cap). No rear sensor: bounded by mm, max_dist, stall
    /// and the side too-close veto; the front checks are off (the robot moves away). Ends Done.
    Reverse { mm: u16 },
    /// Bottle aim: rotate in place +-`half_width_cdeg` (1..=4500) around the current heading at
    /// `speed_mm_s` deg/s (0 = turn.scan_rate_dps), both ways, recording the front ToF; then turn
    /// to the centre of the run of readings within turn.scan_band_mm of the closest one within
    /// `max_range_mm` (0 = wall.max_mm). LegDone: Done with yaw_cdeg = final heading change from
    /// the leg start and dist_mm = closest front reading (corrected, along the beam); nothing
    /// within range = SensorLost with dist_mm 0, back at the start heading (no new LegResult:
    /// robotd and the sim map LegResult exhaustively). Refused while tof.range_trusted = 0.
    ScanAim {
        half_width_cdeg: u16,
        max_range_mm: u16,
    },
}

#[derive(Serialize, Deserialize, Debug, Clone, Copy, PartialEq, Eq)]
pub enum WallSide {
    Left,
    Right,
    Both,
    /// Centre with both walls, else whichever is valid, else heading hold.
    Auto,
}

#[derive(Serialize, Deserialize, Debug, Clone, Copy, PartialEq, Eq)]
pub enum StopCond {
    /// Axle travel since leg start.
    Distance { mm: u16 },
    /// Axle-to-front-wall distance (device converts with tof.front.y_mm).
    FrontWall { mm: u16 },
    /// Side wall disappears (axle-to-wall > min_mm, or no target). Both/Auto = either side.
    SideOpen { side: WallSide, min_mm: u16 },
    /// Only timeout / max_dist / abort / safety end the leg.
    None,
    /// Bottle approach: creep (<= limits.object_speed_mm_s) until the front ToF reading (corrected,
    /// along the beam, NOT axle distance) is <= mm. The front emergency for this leg is
    /// safety.object_stop_mm; a side wall closer than safety.side_stop_mm ends it TooClose.
    Object { mm: u16 },
    /// Object with the host vouching for it (camera sees the bottle right now): the close
    /// safety.object_stop_mm front emergency applies even without a ScanAim just before. A plain
    /// Object uses it only right after a ScanAim that ended Done, else safety.front_stop_mm.
    /// Appended (v1, variant index 5).
    ObjectConfirmed { mm: u16 },
}

#[derive(Serialize, Deserialize, Debug, Clone, Copy, PartialEq, Eq)]
pub enum LegResult {
    Done,
    Timeout,
    MaxDistance,
    Aborted,
    TooClose,
    SensorLost,
    Refused,
    Stalled,
}

/// Commands for the `probe` firmware build (design notes).
#[derive(Serialize, Deserialize, Debug, Clone, Copy, PartialEq, Eq)]
pub enum ProbeCmd {
    /// Read every candidate GPIO with pull-down then pull-up; report high / low / floating.
    Levels,
    /// Try I2C on candidate (SDA, SCL) pin pairs. `all = false`: only pins that read high
    /// with pull-down (I2C lines have pull-ups); `true`: every candidate pair (slow, ~10 s).
    I2cPairs { all: bool },
    /// Count edges on every candidate pin for `ms` (turn a wheel meanwhile).
    /// `pull_up = true` also finds open-drain lines with no pull-up, but would raise a motor
    /// input that floats: robot on a stand only.
    WatchEdges { ms: u16, pull_up: bool },
    /// Drive one candidate GPIO with 20 kHz PWM at `duty_pct` (max 40) for `ms` (max 500),
    /// counting edges on all other candidates meanwhile. Needs a matching Hello. Wheels off the ground.
    MotorPulse { gpio: u8, duty_pct: u8, ms: u16 },
    /// For every pin that reads low even with pull-up (motor pins excluded): drive it HIGH at
    /// 5 mA for ~0.2 ms and read it back. Back high = weak low (pull-down resistor or an
    /// unpowered chip's protection diode); still low = hard low (GND or a driving output).
    /// Also lists other pins that flip high meanwhile (they share the unpowered chip's rail).
    LowTest,
    /// Treat (sda, scl) as an I2C bus with a PCA9546 mux at 0x70: select channel masks 1, 2, 4, 8
    /// in turn, scan 0x08..=0x77 behind each, then write 0 (deselect). Also reads back the mux
    /// control register and the chip-ID registers of a device at 0x68 (BMI270 / MPU-6050).
    Mux { sda: u8, scl: u8 },
}

/// Full scale for [`HostMsg::SetMotors`].
pub const MOTOR_FULL: i16 = 10_000;
/// Number of arm servo channels.
pub const ARM_JOINTS: usize = 6;

/// Runtime settings. Not stored in flash; reset on reboot.
#[derive(Serialize, Deserialize, Debug, Clone, PartialEq)]
pub enum Config {
    /// Telemetry push rate in Hz (0 = only on RequestSensors). Default 20.
    TelemetryHz(u8),
    /// Duty below this magnitude is sent as 0 (motor deadband), same units as SetMotors.
    MotorDeadband(i16),
    /// Clamp for one servo channel, microseconds.
    ServoLimits { ch: u8, min_us: u16, max_us: u16 },
}

/// Messages the ESP32 sends.
#[derive(Serialize, Deserialize, Debug, Clone, PartialEq)]
pub enum DevMsg {
    /// Sent on boot (unprompted) and in reply to HostMsg::Hello.
    /// `features` = bit set of [`features`] compiled into this firmware.
    Hello {
        proto_version: u16,
        fw_version: Version,
        features: u32,
    },
    /// Periodic sensor snapshot.
    Telemetry(Telemetry),
    /// Human-readable log line.
    Log {
        level: LogLevel,
        text: String<LOG_TEXT_LEN>,
    },
    /// Something went wrong; `detail` meaning depends on the code.
    Fault { code: FaultCode, detail: u16 },
    /// Reply to a HostFrame with this seq.
    Ack { seq: u16, result: AckResult },
    /// One I2C bus scan result. `mux_ch` = Some(n) when scanned behind PCA9546 channel n.
    I2cScan {
        bus: u8,
        mux_ch: Option<u8>,
        addrs: heapless::Vec<u8, 16>,
    },
    // ---- v1 ----
    /// A leg ended. `dist_mm` = axle travel, `yaw_cdeg` = heading change, `ms` = duration.
    LegDone {
        id: u16,
        result: LegResult,
        dist_mm: i32,
        yaw_cdeg: i32,
        ms: u32,
    },
    /// One parameter value (reply to GetParams / SetParam / GyroCalibrate).
    Param { key: Param, value: f32 },
}

/// Sensor snapshot. `None` = subsystem not built in, not wired, or read failed.
#[derive(Serialize, Deserialize, Debug, Clone, PartialEq, Default)]
pub struct Telemetry {
    /// Encoder counts (x4 quadrature), [left, right], positive = forward.
    pub enc: [i32; 2],
    /// Last motor duty applied, [left, right], same units as SetMotors.
    pub motors: [i16; 2],
    /// Time-of-flight distances in mm, [left, front, right].
    pub tof_mm: [Option<u16>; 3],
    /// Colour sensor raw counts.
    pub colour: Option<Rgbc>,
    /// Battery voltage in mV, if measured.
    pub battery_mv: Option<u16>,
    /// Bit set of [`status`] flags.
    pub status: u16,
    // ---- v1 ----
    /// Integrated heading since ZeroHeading / boot, centi-degrees, + = left (CCW). None = no IMU.
    pub yaw_cdeg: Option<i32>,
    /// Robot-frame yaw rate after bias/scale/mount, centi-deg/s. None = no IMU.
    pub gyro_z_cdps: Option<i32>,
    /// Filtered wheel speeds [left, right], mm/s, + = forward.
    pub wheel_mm_s: [i16; 2],
    /// Active leg id (0 = none).
    pub leg_id: u16,
    /// Leg phase (g5-motion LegPhase as u8; 0 = idle).
    pub leg_phase: u8,
    /// Raw IMU-frame accelerometer [x, y, z], milli-g (firmware fills it; g5-motion leaves it).
    pub accel_mg: Option<[i16; 3]>,
}

#[derive(Serialize, Deserialize, Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Rgbc {
    pub r: u16,
    pub g: u16,
    pub b: u16,
    pub c: u16,
}

#[derive(Serialize, Deserialize, Debug, Clone, Copy, PartialEq, Eq)]
pub enum LogLevel {
    Error,
    Warn,
    Info,
    Debug,
    Trace,
}

#[derive(Serialize, Deserialize, Debug, Clone, Copy, PartialEq, Eq)]
pub enum FaultCode {
    /// No valid frame for WATCHDOG_MS: motors + servos stopped. detail = ms since last frame.
    WatchdogTimeout,
    /// Frame failed CRC/COBS/postcard. detail = running count of bad frames.
    BadFrame,
    /// Host Hello had another PROTO_VERSION. detail = host's version.
    ProtoMismatch,
    /// I2C error. detail = bus number (high byte) | 7-bit address (low byte).
    I2c,
    /// ToF sensor failed to start. detail = sensor index (0 left, 1 front, 2 right).
    TofInit,
    /// Colour sensor failed to start.
    ColourInit,
    /// PCA9685 servo driver failed to start.
    ServoDriverInit,
    /// A command needs a subsystem this firmware was built without. detail = features bit.
    NotBuiltIn,
    /// Motion command refused (e.g. no Hello yet).
    MotionRefused,
    /// A wheel turned against its command (motor or encoder sign wrong, or the wheel was pushed)
    /// for safety.wrong_dir_ms: everything stopped. detail = wheel (0 left, 1 right).
    WrongDirection,
}

#[derive(Serialize, Deserialize, Debug, Clone, Copy, PartialEq, Eq)]
pub enum AckResult {
    Ok,
    /// Unknown or not built in.
    Unsupported,
    /// Value out of range (clamped or ignored).
    BadArgument,
    /// Refused for safety (e.g. motion before Hello, watchdog tripped).
    Refused,
}

/// Feature bits for DevMsg::Hello.features (one per firmware cargo feature).
pub mod features {
    pub const LINK: u32 = 1 << 0;
    pub const DRIVE: u32 = 1 << 1;
    pub const ENCODERS: u32 = 1 << 2;
    pub const I2C: u32 = 1 << 3;
    pub const TOF: u32 = 1 << 4;
    pub const COLOUR: u32 = 1 << 5;
    pub const ARM: u32 = 1 << 6;
    pub const STATUS_LED: u32 = 1 << 7;
    pub const IMU: u32 = 1 << 8;
    pub const PROBE: u32 = 1 << 9;
    /// g5-motion device logic built in (Leg, Drive, params).
    pub const MOTION: u32 = 1 << 10;
    pub const BRINGUP: u32 = 1 << 31;
}

/// Bits for Telemetry.status.
pub mod status {
    /// Host Hello received with matching PROTO_VERSION.
    pub const LINK_UP: u16 = 1 << 0;
    /// Watchdog tripped (motors/servos were stopped); cleared by the next valid frame from the Pi.
    pub const WATCHDOG_TRIPPED: u16 = 1 << 1;
    /// Motors enabled (non-zero command accepted).
    pub const MOTORS_ON: u16 = 1 << 2;
    /// Servos powered (PCA9685 /OE low).
    pub const SERVOS_ON: u16 = 1 << 3;
    /// A leg is running.
    pub const LEG_ACTIVE: u16 = 1 << 4;
    /// Too-close veto is holding the robot.
    pub const TOO_CLOSE: u16 = 1 << 5;
    /// IMU gives gyro data.
    pub const IMU_OK: u16 = 1 << 6;
    /// No SetParam received since boot (device runs on nominal defaults).
    pub const PARAMS_DEFAULT: u16 = 1 << 7;
    /// A Drive command is active (ttl not expired).
    pub const DRIVE_ACTIVE: u16 = 1 << 8;
}

impl DevMsg {
    /// Build a Log message, cutting `text` to LOG_TEXT_LEN bytes on a char boundary.
    pub fn log(level: LogLevel, text: &str) -> Self {
        let mut s: String<LOG_TEXT_LEN> = String::new();
        for ch in text.chars() {
            if s.push(ch).is_err() {
                break;
            }
        }
        DevMsg::Log { level, text: s }
    }
}
