//! g5-motion: the robot's device-side motion logic, shared by the ESP32 firmware and the simulator.
//!
//! `no_std`, no alloc, f32 + libm. One entry point: [`Device`]. The firmware shell passes raw
//! encoder counts, raw ToF readings and the raw gyro z rate in a [`Sample`] at 100 Hz and writes
//! the [`Output`] duty straight to the motor driver. Every sign, offset, scale and gain lives in
//! [`params::Params`] (keys = [`g5_protocol::Param`]) and is applied only inside this crate.
//!
//! Units inside: mm, mm/s, rad, rad/s, s; duty as a fraction -1..1 (forward +) until the output
//! stage. Angles CCW+ (left). Robot frame: origin floor under the axle midpoint, +X right, +Y forward.
#![cfg_attr(not(test), no_std)]
#![forbid(unsafe_code)]

pub mod device;
pub mod heading;
pub mod leg;
pub mod math;
pub mod odom;
pub mod params;
pub mod safety;
pub mod scan;
pub mod speed;
pub mod turn;
pub mod wall;

pub use device::{Device, Output, Sample};
pub use params::Params;
