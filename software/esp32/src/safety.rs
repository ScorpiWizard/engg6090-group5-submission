//! Safety outputs that must work in every build.
//! - PCA9685 /OE: HIGH = all servo outputs off (limp). Set HIGH at boot before anything else runs.
//! - Motor inputs: parked LOW in builds without the `drive` feature (no floating MDD3A inputs).
//! - Panic: drive the same pins safe, hold the pads, then reset the chip (esp-backtrace
//!   `custom-halt`). The hold keeps them safe through the reset and bootloader; main releases it.
//! - No custom pre-main hook: esp-hal owns `__pre_init`, so the first lines of main are the
//!   earliest point. ROM + bootloader time after a POWER-ON (~300 ms) cannot be covered in
//!   software; optional hardware fix: 10k pull-up on /OE, 10k pull-downs on MDD3A inputs.
use core::cell::RefCell;

use embassy_sync::blocking_mutex::Mutex;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex as Cs;
use esp_hal::gpio::{AnyPin, Level, Output, OutputConfig, OutputPin};

use crate::config::pins::{PANIC_HIGH_GPIOS, PANIC_LOW_GPIOS};

static SERVO_OE: Mutex<Cs, RefCell<Option<Output<'static>>>> = Mutex::new(RefCell::new(None));
static PARKED: Mutex<Cs, RefCell<heapless::Vec<Output<'static>, 4>>> =
    Mutex::new(RefCell::new(heapless::Vec::new()));

/// Claim the /OE pin and drive it HIGH (servos limp).
pub fn init(oe_pin: impl OutputPin + 'static) {
    let oe = Output::new(oe_pin, Level::High, OutputConfig::default());
    SERVO_OE.lock(|c| c.replace(Some(oe)));
}

/// Hold an unused actuator pin LOW for the life of the firmware.
pub fn park_low(pin: impl OutputPin + 'static) {
    let o = Output::new(pin, Level::Low, OutputConfig::default());
    PARKED.lock(|v| {
        let _ = v.borrow_mut().push(o);
    });
}

/// Servo outputs off (limp). Safe to call from anywhere, any time.
pub fn servos_off() {
    SERVO_OE.lock(|c| {
        if let Some(oe) = c.borrow_mut().as_mut() {
            oe.set_high();
        }
    });
}

/// Servo outputs on. Only the arm task calls this, after it has written valid pulse widths.
#[allow(dead_code)]
pub fn servos_on() {
    SERVO_OE.lock(|c| {
        if let Some(oe) = c.borrow_mut().as_mut() {
            oe.set_low();
        }
    });
}

/// /OE level as the arm diagnostics see it: Some(true) = low (servo outputs on).
pub fn servos_enabled() -> Option<bool> {
    SERVO_OE.lock(|c| c.borrow().as_ref().map(|oe| oe.is_set_low()))
}

/// Release pad holds that custom_halt set before a panic reset. Each pin is first driven to the
/// same safe level it was held at, then released, so it never floats. Call first thing in main,
/// before the real owners (safety::init, park_low, drive::init) take the pins.
pub fn release_pad_holds() {
    for (n, level) in PANIC_LOW_GPIOS
        .iter()
        .map(|&n| (n, Level::Low))
        .chain(PANIC_HIGH_GPIOS.iter().map(|&n| (n, Level::High)))
    {
        // SAFETY: runs before any driver owns these pins; the owner re-creates its driver after.
        let mut o = Output::new(unsafe { AnyPin::steal(n) }, level, OutputConfig::default());
        o.set_pad_hold(false);
    }
}

/// Motor inputs LOW and /OE HIGH, latched with pad hold (survives reset + bootloader).
fn panic_pins_safe() {
    for (n, level) in PANIC_LOW_GPIOS
        .iter()
        .map(|&n| (n, Level::Low))
        .chain(PANIC_HIGH_GPIOS.iter().map(|&n| (n, Level::High)))
    {
        // SAFETY: we are in the panic handler with interrupts off; nothing else runs again
        // before the reset, so taking these pins over cannot conflict.
        let pin = unsafe { AnyPin::steal(n) };
        // Output has no Drop: the pin keeps its level after this value goes away.
        // Pad hold keeps that level through the reset and the bootloader (released at boot).
        let mut o = Output::new(pin, level, OutputConfig::default());
        o.set_pad_hold(true);
    }
}

/// Called by esp-backtrace BEFORE it prints anything (feature `custom-pre-backtrace`, audit L1):
/// printing the backtrace takes ~10 ms or more, the motors must not run at their last duty
/// meanwhile.
#[unsafe(no_mangle)]
pub fn custom_pre_backtrace() {
    panic_pins_safe();
}

/// Called by esp-backtrace after it prints a panic (feature `custom-halt`).
/// Pins safe again (cheap, in case the print path touched them), short pause so the panic text
/// drains out of the UART, then reset. After the reset the firmware boots again and sends a Hello.
#[unsafe(no_mangle)]
pub fn custom_halt() -> ! {
    panic_pins_safe();
    let start = esp_hal::time::Instant::now();
    while start.elapsed() < esp_hal::time::Duration::from_millis(50) {}
    esp_hal::system::software_reset()
}
