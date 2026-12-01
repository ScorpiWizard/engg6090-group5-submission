//! Shared state between tasks. Kept small and explicit: each item says who writes it.
use core::cell::{Cell, RefCell};

use embassy_sync::blocking_mutex::Mutex;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex as Cs;
use embassy_sync::channel::Channel;
use embassy_sync::signal::Signal;
use embassy_time::Instant;
use g5_protocol::{DevMsg, Telemetry, features};
use portable_atomic::{AtomicI16, AtomicU8, AtomicU16, AtomicU32, Ordering};

/// Outgoing messages to the Pi, two queues (audit H4). The tx task always empties TX_CRIT first.
/// TX_CRIT: Ack, LegDone, Param, Fault, Hello, I2cScan: must never be dropped. 128 deep (~17 KB)
/// and link rx waits for room (CRIT_RX_ROOM) before dispatching a frame, so the Pi's bursts
/// (~90 SetParams at link start = ~180 replies) slow the rx instead of overflowing it.
pub static TX_CRIT: Channel<Cs, DevMsg, 128> = Channel::new();
/// TX: Telemetry and Log: may drop when full (counted in TX_DROPS, reported by the telemetry task).
pub static TX: Channel<Cs, DevMsg, 32> = Channel::new();
/// Free TX_CRIT slots link rx waits for before handling the next host frame (one frame makes
/// at most ~3 critical replies).
pub const CRIT_RX_ROOM: usize = 8;
/// Dropped Telemetry / Log messages since boot.
pub static TX_DROPS: AtomicU32 = AtomicU32::new(0);
/// Dropped CRITICAL messages since boot (should stay 0; reported as a Warn log line).
pub static CRIT_DROPS: AtomicU32 = AtomicU32::new(0);

/// Latest sensor values. Sensor tasks write their own fields; the telemetry task copies it out.
pub static TELEMETRY: Mutex<Cs, RefCell<Telemetry>> = Mutex::new(RefCell::new(Telemetry {
    enc: [0; 2],
    motors: [0; 2],
    tof_mm: [None; 3],
    colour: None,
    battery_mv: None,
    status: 0,
    yaw_cdeg: None,
    gyro_z_cdps: None,
    wheel_mm_s: [0; 2],
    leg_id: 0,
    leg_phase: 0,
    accel_mg: None,
}));

/// Time of the last valid frame from the Pi (link rx writes, watchdog reads).
pub static LAST_RX: Mutex<Cs, Cell<Instant>> = Mutex::new(Cell::new(Instant::from_ticks(0)));

/// Time of the last SetMotors (drive::set writes, link watchdog reads): motor deadman.
pub static LAST_MOTOR_CMD: Mutex<Cs, Cell<Instant>> = Mutex::new(Cell::new(Instant::from_ticks(0)));

/// Bumped by every stop_all(). A task that started work under an older epoch must not re-enable outputs.
pub static STOP_EPOCH: AtomicU32 = AtomicU32::new(0);

/// g5_protocol::status bits (anyone sets/clears with the helpers below).
pub static STATUS: AtomicU16 = AtomicU16::new(0);
/// Runtime config (link rx writes).
pub static TELEMETRY_HZ: AtomicU8 = AtomicU8::new(crate::config::TELEMETRY_HZ);
pub static MOTOR_DEADBAND: AtomicI16 = AtomicI16::new(0);

/// Ask for one telemetry frame now.
pub static TELEMETRY_NOW: Signal<Cs, ()> = Signal::new();
/// Zero encoder counts.
pub static ENC_RESET: Signal<Cs, ()> = Signal::new();
/// Run an I2C scan.
pub static SCAN_REQ: Signal<Cs, ()> = Signal::new();

pub fn status_set(bits: u16) {
    STATUS.fetch_or(bits, Ordering::Relaxed);
}
pub fn status_clear(bits: u16) {
    STATUS.fetch_and(!bits, Ordering::Relaxed);
}
pub fn status_has(bits: u16) -> bool {
    STATUS.load(Ordering::Relaxed) & bits == bits
}

/// Edit the shared telemetry under a short critical section.
pub fn telemetry<R>(f: impl FnOnce(&mut Telemetry) -> R) -> R {
    TELEMETRY.lock(|t| f(&mut t.borrow_mut()))
}

/// Queue a message for the Pi without waiting (Telemetry / Log -> TX, everything else ->
/// TX_CRIT). Returns false if the queue was full; the drop is counted.
pub fn send(msg: DevMsg) -> bool {
    let crit = !matches!(msg, DevMsg::Telemetry(_) | DevMsg::Log { .. });
    let ok = if crit {
        TX_CRIT.try_send(msg).is_ok()
    } else {
        TX.try_send(msg).is_ok()
    };
    if !ok {
        let c = if crit { &CRIT_DROPS } else { &TX_DROPS };
        c.fetch_add(1, Ordering::Relaxed);
    }
    ok
}

/// Next message to send: critical first.
pub async fn next_tx() -> DevMsg {
    use embassy_futures::select::{Either, select};
    if let Ok(m) = TX_CRIT.try_receive() {
        return m;
    }
    match select(TX_CRIT.receive(), TX.receive()).await {
        Either::First(m) | Either::Second(m) => m,
    }
}

const fn bit(on: bool, b: u32) -> u32 {
    if on { b } else { 0 }
}

/// Feature bits compiled into this firmware (DevMsg::Hello.features).
pub const FEATURES: u32 = bit(cfg!(feature = "link"), features::LINK)
    | bit(cfg!(feature = "drive"), features::DRIVE)
    | bit(cfg!(feature = "encoders"), features::ENCODERS)
    | bit(cfg!(feature = "i2c"), features::I2C)
    | bit(cfg!(feature = "tof"), features::TOF)
    | bit(cfg!(feature = "colour"), features::COLOUR)
    | bit(cfg!(feature = "arm"), features::ARM)
    | bit(cfg!(feature = "imu"), features::IMU)
    | bit(cfg!(feature = "motion"), features::MOTION)
    | bit(cfg!(feature = "status-led"), features::STATUS_LED)
    | bit(cfg!(feature = "probe"), features::PROBE)
    | bit(cfg!(feature = "bringup"), features::BRINGUP);

/// Stop everything that moves, right now, from any context (watchdog, Stop, fault).
/// Synchronous: does not wait for any task.
pub fn stop_all() {
    critical_section::with(|_| {
        STOP_EPOCH.fetch_add(1, Ordering::SeqCst);
        crate::safety::servos_off();
        status_clear(g5_protocol::status::MOTORS_ON | g5_protocol::status::SERVOS_ON);
    });
    // g5-motion first, so its next tick does not drive the motors again.
    #[cfg(feature = "motion")]
    crate::control::hard_stop();
    #[cfg(feature = "drive")]
    crate::drive::stop();
    #[cfg(feature = "arm")]
    crate::arm::drop_queued();
}

/// Servos limp and the arm queue dropped, motors untouched (link watchdog with g5-motion: an
/// active Leg keeps running, see control.rs).
#[allow(dead_code)] // used by motion builds only
pub fn stop_servos() {
    critical_section::with(|_| {
        STOP_EPOCH.fetch_add(1, Ordering::SeqCst);
        crate::safety::servos_off();
        status_clear(g5_protocol::status::SERVOS_ON);
    });
    #[cfg(feature = "arm")]
    crate::arm::drop_queued();
}
