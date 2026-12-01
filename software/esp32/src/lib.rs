//! g5-firmware: ESP32-S3 firmware for the ENGG*6090 Group 5 robot.
//! One module per subsystem, each behind a cargo feature (see Cargo.toml and (design notes).
#![no_std]

#[cfg(all(feature = "link", feature = "text-log"))]
compile_error!("features `link` and `text-log` both use UART0: pick one");

#[cfg(all(
    feature = "probe",
    any(
        feature = "drive",
        feature = "encoders",
        feature = "i2c",
        feature = "tof",
        feature = "colour",
        feature = "arm",
        feature = "imu",
        feature = "motion"
    )
))]
compile_error!("feature `probe` takes over all free GPIOs: build it alone (just esp-build probe)");

pub mod config;
#[cfg(not(feature = "probe"))]
pub mod hwdt;
pub mod logger;
pub mod safety;
pub mod state;

#[cfg(feature = "arm")]
pub mod arm;
#[cfg(feature = "imu")]
pub mod bmi270;
#[cfg(feature = "colour")]
pub mod colour;
#[cfg(feature = "drive")]
pub mod drive;
#[cfg(feature = "motion")]
pub mod control;
#[cfg(feature = "encoders")]
pub mod encoders;
#[cfg(feature = "i2c")]
pub mod i2c_bus;
#[cfg(feature = "imu")]
pub mod imu;
#[cfg(feature = "link")]
pub mod link;
#[cfg(feature = "probe")]
pub mod probe;
#[cfg(feature = "status-led")]
pub mod status_led;
#[cfg(feature = "tof")]
pub mod tof;

/// text-log builds: print queued DevMsgs as text on UART0 instead of framing them.
#[cfg(feature = "text-log")]
#[embassy_executor::task]
pub async fn text_drain_task() {
    loop {
        let m = state::next_tx().await;
        match m {
            g5_protocol::DevMsg::Log { level, text } => {
                esp_println::println!("[{:?}] {}", level, text.as_str())
            }
            other => esp_println::println!("{:?}", other),
        }
    }
}
