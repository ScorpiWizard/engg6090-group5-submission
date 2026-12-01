//! On-board LED (GPIO2). 1 Hz blink = waiting for the Pi; 4 Hz = link up; solid = watchdog tripped.
use embassy_time::{Duration, Timer};
use esp_hal::gpio::Output;
use g5_protocol::status;

use crate::state::status_has;

#[embassy_executor::task]
pub async fn task(mut led: Output<'static>) {
    loop {
        let ms = if status_has(status::WATCHDOG_TRIPPED) {
            led.set_high();
            250
        } else if status_has(status::LINK_UP) {
            led.toggle();
            125
        } else {
            led.toggle();
            500
        };
        Timer::after(Duration::from_millis(ms)).await;
    }
}
