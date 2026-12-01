//! Control task (feature `motion`): the firmware is a thin HAL shell around g5-motion's `Device`.
//!
//! Every CONTROL_MS (10 ms, 100 Hz): build a `Sample` from RAW sensors (encoder counts as the
//! PCNT sees them, raw ToF mm, chip z gyro rate) -> `Device::tick` -> write the RAW duty it returns
//! to the MDD3A. Every sign, trim, offset, scale and gain lives in g5-motion params (robot.toml
//! keys, `g5_protocol::Param`); the firmware applies none of them (no double inversion).
//! Link rx hands the v1 messages and SetMotors / Stop to [`on_msg`]; DevMsgs the device emits
//! (LegDone, Param, Log) go out through the TX queue.
//! Watchdog v1: link silence -> [`watchdog_trip`] (Drive / SetMotors stop, an active Leg runs on
//! to its own end); `Stop` -> [`hard_stop`] at once.
use core::cell::RefCell;

use embassy_sync::blocking_mutex::Mutex;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex as Cs;
use embassy_time::{Duration, Instant, Ticker};
use g5_motion::{Device, Sample};
use g5_protocol::{AckResult, HostMsg, Param, Telemetry, status};
use portable_atomic::{AtomicU16, Ordering};

use crate::state;

/// Control period. g5-motion is tuned for 100 Hz.
pub const CONTROL_MS: u64 = 10;

/// The one Device. Blocking (critical-section) mutex so link rx (sync dispatch), the watchdog
/// and the control task can all reach it; every lock is short (one tick ~ tens of us).
static DEVICE: Mutex<Cs, RefCell<Option<Device>>> = Mutex::new(RefCell::new(None));

/// Create the device (main, before the link starts).
pub fn init() {
    DEVICE.lock(|d| d.replace(Some(Device::new())));
}

fn now_us() -> u64 {
    Instant::now().as_micros()
}

/// Run `f` on the device unless it is already borrowed (re-entry from inside a tick) or absent.
fn with<R>(f: impl FnOnce(&mut Device) -> R) -> Option<R> {
    DEVICE.lock(|d| d.try_borrow_mut().ok()?.as_mut().map(f))
}

/// DevMsgs from the device go to the Pi (state::send picks the queue; LegDone / Param / Log...).
fn sink(m: g5_protocol::DevMsg) {
    let _ = state::send(m);
}

/// Hand one host message to the device (Leg, LegAbort, Drive, SetParam, GetParams, ZeroHeading,
/// GyroCalibrate, SetMotors, Stop) and return its Ack result (Refused if the device is busy).
pub fn on_msg(msg: &HostMsg) -> AckResult {
    if matches!(msg, HostMsg::GetParams) {
        // ~90 Param replies at once would overflow the TX queue: the control task sends them
        // a few per tick while there is room (Ack goes first, from link.rs).
        DUMP.store(0, Ordering::Relaxed);
        return AckResult::Ok;
    }
    let now = now_us();
    with(|d| d.on_msg(now, msg, &mut sink)).unwrap_or(AckResult::Refused)
}

/// GetParams dump cursor: next Param index to send; >= Param::COUNT = idle.
static DUMP: AtomicU16 = AtomicU16::new(u16::MAX);
/// Leave this much TX queue room for Acks / telemetry while dumping params.
const DUMP_RESERVE: usize = 16;

fn dump_params(d: &Device) {
    let mut i = DUMP.load(Ordering::Relaxed) as usize;
    while i < Param::COUNT && state::TX_CRIT.free_capacity() > DUMP_RESERVE {
        if let Some(key) = Param::from_index(i) {
            let _ = state::send(g5_protocol::DevMsg::Param {
                key,
                value: d.params.get(key),
            });
        }
        i += 1;
    }
    let next = if i < Param::COUNT { i as u16 } else { u16::MAX };
    DUMP.store(next, Ordering::Relaxed);
}

/// Link silence (v1 rule): Drive / SetMotors stop, an active leg continues.
pub fn watchdog_trip() {
    let now = now_us();
    let _ = with(|d| d.watchdog_trip(now));
}

/// Hard stop from `state::stop_all` (Stop, proto mismatch): the device drops legs / drive too,
/// so the next tick does not drive the motors again.
pub fn hard_stop() {
    let _ = on_msg(&HostMsg::Stop);
}

/// Fill the v1 telemetry fields (yaw, gyro, wheel speeds, leg id/phase, status bits it owns).
pub fn telemetry(t: &mut Telemetry) {
    let _ = with(|d| d.telemetry(t));
}

/// Tick timing report period: one Log line with the slowest tick (us) and late ticks.
const STATS_S: u64 = 30;

#[embassy_executor::task]
pub async fn task() {
    let mut ticker = Ticker::every(Duration::from_millis(CONTROL_MS));
    let mut max_us: u64 = 0;
    let mut late: u32 = 0;
    let mut skipped: u32 = 0;
    let mut n: u64 = 0;
    let mut prev = Instant::now();
    #[cfg(feature = "tof")]
    let mut tof_seq = crate::tof::seq();
    loop {
        ticker.next().await;
        let start = Instant::now();
        // Audit M5: a tick that starts more than 1.5 periods after the previous one = the executor
        // was busy. Run this one tick and restart the ticker from now, so the missed ticks are
        // SKIPPED, not run back to back (embassy's Ticker would catch up with dt ~ 0).
        let gap_us = (start - prev).as_micros();
        if gap_us > CONTROL_MS * 1500 {
            late = late.saturating_add(1);
            skipped = skipped.saturating_add((gap_us / (CONTROL_MS * 1000)).saturating_sub(1) as u32);
            ticker.reset();
        }
        prev = start;
        let link_ok = state::status_has(status::LINK_UP) && !state::status_has(status::WATCHDOG_TRIPPED);
        // Sensor reads happen OUTSIDE the device lock (it is a critical section, interrupts off).
        // ToF older than safety.sensor_timeout_ms counts as missing (g5-motion Sample doc);
        // between results the newest value is held and tof_new says which values are fresh.
        #[cfg(feature = "tof")]
        let tof_mm = {
            let ms = with(|d| d.params.get(Param::SafetySensorTimeoutMs)).unwrap_or(150.0);
            crate::tof::latest(Duration::from_millis(ms.max(0.0) as u64))
        };
        #[cfg(not(feature = "tof"))]
        let tof_mm = [None; 3];
        // A reading is new when its sensor's result counter moved since the last tick.
        #[cfg(feature = "tof")]
        let tof_new = {
            let now_seq = crate::tof::seq();
            let new = [0, 1, 2].map(|i| now_seq[i] != tof_seq[i]);
            tof_seq = now_seq;
            new
        };
        #[cfg(not(feature = "tof"))]
        let tof_new = [false; 3];
        let s = Sample {
            t_us: now_us(),
            enc: crate::encoders::raw(),
            tof_mm,
            #[cfg(feature = "imu")]
            gyro_z_dps: crate::imu::take_gyro_z(),
            #[cfg(not(feature = "imu"))]
            gyro_z_dps: None,
            link_ok,
            tof_new,
        };
        let Some(out) = with(|d| {
            let o = d.tick(&s, &mut sink);
            if (DUMP.load(Ordering::Relaxed) as usize) < Param::COUNT {
                dump_params(d);
            }
            o
        }) else {
            continue;
        };
        // Device::tick runs inside a critical section (interrupts off): it must stay well under
        // ~1 ms or the UART rx FIFO (128 B at 921600 baud ~ 1.4 ms) could overflow. Measured here.
        max_us = max_us.max((Instant::now() - start).as_micros());
        n += 1;
        if n.is_multiple_of(STATS_S * 1000 / CONTROL_MS) {
            log::info!(
                "control: slowest tick {} us, late ticks {}, skipped {} (last {} s)",
                max_us,
                late,
                skipped,
                STATS_S
            );
            max_us = 0;
            late = 0;
            skipped = 0;
        }
        // out.brake (both MDD3A inputs high) is not used: both LOW already shorts the motor
        // (MDD3A truth table: low/low = brake; estimate from the Cytron MDD3A datasheet).
        crate::drive::set_raw(out.duty);
        // Audit C1: the hardware watchdog is fed only here, after a finished tick.
        crate::hwdt::feed();
    }
}
