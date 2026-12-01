//! 3 x VL53L4CD (all at 0x29) behind PCA9546 mux channels TOF_MUX_CH, crate vl53l4cd 0.4 (async).
//! Writes Telemetry.tof_mm [left, front, right]; None = no sensor or invalid reading.
//! Also keeps each reading with its time for the control task ([`latest`]).
//! Rate: continuous ranging at TOF_BUDGET_MS (20 ms -> ~50 Hz per sensor). A sensor is not
//! polled again until ~80 % of its budget has passed since its last result, which keeps bus 0
//! free for the 200 Hz IMU.
//! Readings are passed on raw. Whether they count as distances (protective film still on) is
//! g5-motion's param tof.range_trusted (default 0), not a firmware switch.
use core::cell::Cell;

use embassy_sync::blocking_mutex::Mutex;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex as Cs;
use embassy_time::{Delay, Duration, Instant, Timer};
use g5_protocol::{DevMsg, FaultCode};
use vl53l4cd::{Status, Vl53l4cd};
use vl53l4cd::wait::Poll;

use crate::config::{TOF_BUDGET_MS, TOF_MUX_CH, TOF_NO_TARGET_MM};
use crate::i2c_bus::{Bus, MuxDevice};
use crate::state;

type Sensor = Vl53l4cd<MuxDevice, Delay, Poll>;

/// Newest valid reading per sensor [left, front, right]: (raw mm, when read).
type Stamped = [Option<(u16, Instant)>; 3];
static LATEST: Mutex<Cs, Cell<Stamped>> = Mutex::new(Cell::new([None; 3]));

/// Newest raw readings no older than `max_age` (older or invalid -> None). The control task
/// holds the last value between ToF results (g5-motion's filter expects a value every tick).
pub fn latest(max_age: Duration) -> [Option<u16>; 3] {
    let now = Instant::now();
    LATEST
        .lock(|c| c.get())
        .map(|r| r.and_then(|(mm, t)| (now - t <= max_age).then_some(mm)))
}

/// Count of results per sensor (wraps): the control task compares it tick to tick to tell a
/// new reading from a held one (Sample.tof_new).
static SEQ: [portable_atomic::AtomicU32; 3] = [
    portable_atomic::AtomicU32::new(0),
    portable_atomic::AtomicU32::new(0),
    portable_atomic::AtomicU32::new(0),
];

/// Result counters [left, front, right] (see SEQ).
pub fn seq() -> [u32; 3] {
    [0, 1, 2].map(|i| SEQ[i].load(portable_atomic::Ordering::Relaxed))
}

fn store(i: usize, mm: Option<u16>) {
    SEQ[i].fetch_add(1, portable_atomic::Ordering::Relaxed);
    LATEST.lock(|c| {
        let mut a = c.get();
        a[i] = mm.map(|m| (m, Instant::now()));
        c.set(a);
    });
    state::telemetry(|t| t.tof_mm[i] = mm);
}

async fn start(bus: &'static Bus, idx: usize) -> Option<Sensor> {
    let mut s = Vl53l4cd::new(MuxDevice::new(bus, TOF_MUX_CH[idx]), Delay, Poll);
    let ok = s.init().await.is_ok()
        && s.set_range_timing(TOF_BUDGET_MS, 0).await.is_ok()
        && s.start_ranging().await.is_ok();
    if ok {
        log::info!("tof{} up (mux ch {})", idx, TOF_MUX_CH[idx]);
        Some(s)
    } else {
        state::send(DevMsg::Fault {
            code: FaultCode::TofInit,
            detail: idx as u16,
        });
        None
    }
}

/// A running sensor with no new result for this long is restarted (seen 2026-11-24: the front
/// sensor stopped giving data-ready and its last value, 27 mm, stayed in telemetry for minutes).
const STALL: Duration = Duration::from_millis(500);
/// How often each sensor's non-valid result statuses are logged (only when there were any).
const STATUS_LOG: Duration = Duration::from_secs(10);

/// Index of a status in the per-sensor log histogram.
fn status_idx(s: Status) -> usize {
    match s {
        Status::Valid => 0,
        Status::SigmaAboveThreshold => 1,
        Status::SigmaBelowThreshold => 2,
        Status::DistanceBelowDetectionThreshold => 3,
        Status::InvalidPhase => 4,
        Status::HardwareFail => 5,
        Status::NoWrapAroundCheck => 6,
        Status::WrappedTargetPhaseMismatch => 7,
        Status::ProcessingFail => 8,
        Status::XTalkFail => 9,
        Status::InterruptError => 10,
        Status::MergedTarget => 11,
        Status::SignalTooWeak => 12,
        Status::Other => 13,
    }
}

#[embassy_executor::task]
pub async fn task(bus: &'static Bus) {
    let mut sensors: [Option<Sensor>; 3] = [None, None, None];
    let mut next_retry = Instant::now();
    let mut due = [Instant::now(); 3];
    let mut last_ok = [Instant::now(); 3];
    let mut hist = [[0u16; 14]; 3];
    let mut last_mm = [0u16; 3];
    let mut next_log = Instant::now() + STATUS_LOG;
    let gap = Duration::from_millis(TOF_BUDGET_MS as u64 * 4 / 5);
    loop {
        if Instant::now() >= next_log {
            for i in 0..3 {
                let h = hist[i];
                if h[1..].iter().any(|&n| n > 0) {
                    log::info!(
                        "tof{} 10 s: ok {} sigHi {} sigLo {} below {} ph {} hw {} nowrap {} wrap {} proc {} xt {} int {} merg {} weak {} oth {} last {}mm",
                        i, h[0], h[1], h[2], h[3], h[4], h[5], h[6], h[7], h[8], h[9], h[10], h[11], h[12], h[13], last_mm[i]
                    );
                }
            }
            hist = [[0u16; 14]; 3];
            next_log = Instant::now() + STATUS_LOG;
        }
        if Instant::now() >= next_retry {
            for (i, s) in sensors.iter_mut().enumerate() {
                if s.is_none() {
                    *s = start(bus, i).await;
                    last_ok[i] = Instant::now();
                }
            }
            next_retry = Instant::now() + Duration::from_secs(5);
        }
        for (i, slot) in sensors.iter_mut().enumerate() {
            let Some(s) = slot else { continue };
            if Instant::now() < due[i] {
                continue;
            }
            if Instant::now() - last_ok[i] > STALL {
                log::warn!("tof{} (mux ch {}): no new result for {} ms, restarting it", i, TOF_MUX_CH[i], STALL.as_millis());
                *slot = None;
                store(i, None);
                next_retry = Instant::now();
                continue;
            }
            match s.has_measurement().await {
                Ok(true) => {
                    last_ok[i] = Instant::now();
                    let r = s.read_measurement().await;
                    if let Ok(m) = &r {
                        let k = status_idx(m.status);
                        hist[i][k] = hist[i][k].saturating_add(1);
                        last_mm[i] = m.distance;
                    }
                    let mm = match r {
                        Ok(m) if m.is_valid() => Some(m.distance),
                        // Nothing in range: a far value, not None (g5-motion Sample contract:
                        // None = read failed; Some(r) outside wall.min..max = no target; sim uses 4000).
                        // SigmaBelowThreshold = the crate's name for raw range status 4/5 (ST status 2
                        // "signal below threshold" / 4 "out of bounds"): on the robot 2026-11-24, on the
                        // floor with open space ahead, all three sensors gave only this status and the
                        // front-sensor-lost stop blocked every forward drive. It means no usable target.
                        Ok(m) if matches!(
                            m.status,
                            Status::SignalTooWeak
                                | Status::WrappedTargetPhaseMismatch
                                | Status::SigmaBelowThreshold
                        ) =>
                        {
                            Some(TOF_NO_TARGET_MM)
                        }
                        Ok(_) => None,
                        Err(_) => {
                            *slot = None;
                            None
                        }
                    };
                    if let Some(s) = slot.as_mut() {
                        let _ = s.clear_interrupt().await;
                    }
                    due[i] = Instant::now() + gap;
                    store(i, mm);
                }
                Ok(false) => {}
                Err(_) => {
                    *slot = None;
                    store(i, None);
                }
            }
        }
        Timer::after(Duration::from_millis(2)).await;
    }
}
