//! Build-time settings. Pins live in [`pins`]; tuning numbers live here.
pub mod pins;

use g5_protocol::Version;

pub const FW_VERSION: Version = Version {
    major: 0,
    minor: 2,
    patch: 0,
};

// ---- I2C addresses (7-bit). Source: docs/HARDWARE.md, the team CAD parts list ----
pub const ADDR_PCA9685: u8 = 0x40;
/// Adafruit PCA9546 mux (5664) default, bus 0. The PCA9685's ALLCALL also answers 0x70, and it is on
/// bus 0 too (pins::PCA9685_BUS, since 2026-11-23): i2c_bus::pca_sleep turns ALLCALL off at boot,
/// before any mux traffic.
pub const ADDR_MUX: u8 = 0x70;
pub const ADDR_VL53L4CD: u8 = 0x29;
pub const ADDR_TCS34725: u8 = 0x29;
/// I2C clock, both buses. 100 kHz is safe for the Qwiic chain; 400 kHz (BMI270, VL53L4CD and
/// PCA9546 all support it per their datasheets) cuts bus time ~4x: try it once wiring is final.
/// At 100 kHz bus 0 carries ~22 % IMU (200 Hz x 9 B) + the ToF polls.
pub const I2C_KHZ: u32 = 100;

/// PCA9546 channel of each ToF, in Telemetry order [left, front, right].
/// probe 2026-11-22, breadboard: VL53L4CD (id 0xEBAA) on mux channels 0, 1 and 3; channel 2 empty.
/// CONFIRMED on the robot 2026-11-24 ~15:47, film off: The team's hand on the LEFT sensor -> ch3 read
/// 10-25 mm, hand on the FRONT sensor -> ch1 read 11-19 mm; RIGHT = ch0 (the one left), checked
/// after the reflash. (Was [0, 3, 1], a guess.)
pub const TOF_MUX_CH: [u8; 3] = [3, 1, 0];
// ToF range trust (protective film still on, team notes): g5-motion param tof.range_trusted
// (default 0, enforced in g5-motion). The firmware always passes the raw readings (audit H3).
/// VL53L4CD timing budget, ms (10..=200). Ranging runs continuous (inter-measurement 0):
/// vl53l4cd 0.4.0 asserts inter <= budget, the reverse of ST's rule, so low-power mode is unusable.
/// 20 ms -> ~50 Hz per sensor (was 33 until 2026-11-24). ST: shorter budget = more noise at range;
/// 20 ms is still fine for the 50..500 mm the maze needs (estimate, check on the robot).
pub const TOF_BUDGET_MS: u32 = 20;
/// Reported for a ToF result with no target in range (signal too weak / wrapped phase), so
/// g5-motion sees "open" instead of "sensor failed". Same value as the simulator.
pub const TOF_NO_TARGET_MM: u16 = 4000;
// ToF staleness: g5-motion param safety.sensor_timeout_ms (control.rs reads it every tick).

// ---- Colour sensor (TCS34725, 0x29; feature "colour", src/colour.rs) ----
// Contract rule 2: the Pi's classifier (config/robot.toml [colour], e.g.
// sat_clear = 75 % of full scale) assumes these values. Change them only together with it.
/// Integration cycles of 2.4 ms (ATIME = 256 - cycles; TCS3472 datasheet Fig 27). 21 -> 50.4 ms
/// = 3 mains periods at 60 Hz; full scale 21 x 1024 = 21504 counts.
pub const COLOUR_CYCLES: u16 = 21;
/// RGBC gain: 1, 4, 16 or 60 (CONTROL.AGAIN, datasheet Fig 31). Contract: 4x.
pub const COLOUR_GAIN_X: u8 = 4;
/// Board lamp OFF through INT (default true). The CJMCU-34725 white LED is on while its LED pin
/// floats or is high, off when pulled low (vendor pages, tcs34725-facts.md section 1). With a
/// jumper cap across INT and LED (rule 8), true makes the chip hold INT low:
/// RGBC interrupt on (AIEN), persistence "every cycle", interrupt cleared once at setup and never
/// again, so INT goes low after the first cycle (~53 ms) and stays low. Re-applied at every
/// (re)start. No jumper: harmless. false = AIEN off, INT released (lamp on if jumpered).
pub const COLOUR_LAMP_OFF: bool = true;
/// Search again this often while the sensor is missing or failing, seconds (Fault each time).
pub const COLOUR_RETRY_S: u64 = 5;

/// One place the colour task looks for the TCS34725.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum ColourSpot {
    /// I2C bus 0 behind each PCA9546 channel that TOF_MUX_CH does not use (now 2), lowest first.
    /// Where the team plugs it (2026-11-24 ~14:00, the mux board's free port). Before the channels the
    /// task looks upstream of the mux (all channels off): a TCS there is on the passive Qwiic hub,
    /// clashes with the ToFs at 0x29 and is never used (colour.rs FAULT_BUS0_CLASH).
    Bus0FreeMux,
    /// I2C bus 1 alone (i2c1_pins!, GPIO9/10). Normally empty: a miss is a fast NACK, not logged.
    Bus1,
}
/// Search order, at boot and on every retry.
pub const COLOUR_SEARCH: [ColourSpot; 2] = [ColourSpot::Bus0FreeMux, ColourSpot::Bus1];

// ---- IMU (BMI270, bus 0, 0x68; feature "imu") ----
/// Gyro range: +-500 dps (65.536 LSB/dps). The robot turns well under 250 dps (estimate), 500
/// leaves margin; imu.rs logs a warning if a sample nears full scale.
/// Source: (design notes) section 5.
#[cfg(feature = "imu")]
pub const IMU_GYRO_RANGE: crate::bmi270::GyroRange = crate::bmi270::GyroRange::Dps500;
/// Accel range (only used for the tilt check at rest).
#[cfg(feature = "imu")]
pub const IMU_ACCEL_RANGE: crate::bmi270::AccelRange = crate::bmi270::AccelRange::G4;
/// Output data rate. imu.rs polls every 5 ms to match: change both together.
#[cfg(feature = "imu")]
pub const IMU_RATE: crate::bmi270::DataRate = crate::bmi270::DataRate::Hz200;
// The firmware passes the CHIP z rate. Mount (board upside down -> imu.mount_roll_deg = 180),
// bias and scale are g5-motion params (robot.toml [imu]), nowhere else. parts.yaml: "mount flat".
/// Re-init interval when the chip is missing or lost, seconds.
pub const IMU_RETRY_S: u64 = 5;

// ---- Drive ----
/// MDD3A PWM frequency (datasheet max 20 kHz per retailer text; (design notes).
pub const MOTOR_PWM_KHZ: u32 = 20;
// Motor and encoder SIGNS are not here any more (2026-11-24): they are g5-motion params
// drive.motor_sign_left/right and drive.encoder_sign_left/right (defaults in
// protocol/src/param.rs: left +1, right -1, from the old MOTOR_/ENC_RIGHT_INVERT = true), set live
// from robot.toml. The firmware passes raw counts and raw duty only.

// ---- Encoders ----
/// Wiring confirmed 2026-11-23 (pulse on GPIO11 -> edges on 15/16, GPIO13 -> 17/18); count
/// direction is a g5-motion param (see Drive above), measured on the robot (robot-day P1).
/// PCNT glitch filter in APB (80 MHz) cycles, max 1023. 800 = 10 us.
pub const ENC_FILTER_CYCLES: u16 = 800;
pub const ENC_POLL_MS: u64 = 5;

// ---- Servos (PCA9685) ----
/// PCA9685 prescale for ~50 Hz with the 25 MHz internal oscillator (25e6 / (4096 * 50) - 1 = 121).
pub const SERVO_PRESCALE: u8 = 121;
/// PWM period that prescale gives, microseconds ((121 + 1) * 4096 / 25 MHz). Clone boards' oscillators vary: calibrate.
pub const SERVO_PERIOD_US: u32 = 19_988;
/// Default clamp for every channel until the Pi sends Config::ServoLimits.
// 400..2700 (was 500..2500): The team 2026-11-25, the base servo's straight-ahead lies past 2500 and
// the base mount only turns in 90 deg steps. Past a servo's own end stop it jams and draws stall
// current: go slowly near the ends and back off when it stops moving or buzzes.
pub const SERVO_MIN_US: u16 = 400;
pub const SERVO_MAX_US: u16 = 2_700;
/// Pose interpolation step.
pub const ARM_STEP_MS: u64 = 20;
/// Ramp shape of every ArmPose move (g5_protocol::ramp). Smoothstep (the team 2026-11-26: "smoother"):
/// same duration and endpoints as Linear, starts and stops gently, peaks at 1.5 x the average speed
/// (armgeo.py / armsim.js check that peak against max_deg_per_s). Linear = the old constant-speed ramp.
pub const ARM_RAMP: g5_protocol::ramp::Profile = g5_protocol::ramp::Profile::Smoothstep;

// ---- Link ----
/// Default telemetry push rate.
pub const TELEMETRY_HZ: u8 = 20;
