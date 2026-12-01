//! Hardware watchdog (audit C1): TIMG1 main watchdog (MWDT), stage 0 = full system reset after
//! HWDT_MS without a feed. A reset boots safe (/OE HIGH, motors 0 before anything else).
//!
//! Who feeds it:
//! - builds WITH `motion`: only the control task, at the end of every finished tick. A hung
//!   executor, a deadlock in a critical section or a task that never yields stops the ticks, and
//!   the chip resets with the motors coming up off.
//! - builds without `motion` (bringup, drive-only bench builds, ...): [`feed_task`], so any
//!   executor hang still resets.
//! - `probe`: NOT enabled. Its pin scans busy-wait for seconds by design and it never drives a
//!   motor longer than its own 500 ms pulse cap.
//!
//! esp-hal::init disables every watchdog at boot; [`init`] turns this one on at the END of main,
//! after all boot-time awaits.
use core::cell::RefCell;

use embassy_sync::blocking_mutex::Mutex;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex as Cs;
use esp_hal::peripherals::TIMG1;
use esp_hal::timer::timg::{MwdtStage, TimerGroup, Wdt};

/// Timeout. The control task feeds every 10 ms; 300 ms = 30 missed ticks.
pub const HWDT_MS: u64 = 300;

static WDT: Mutex<Cs, RefCell<Option<Wdt<TIMG1<'static>>>>> = Mutex::new(RefCell::new(None));

/// Enable the watchdog (fed once here).
pub fn init(timg1: TIMG1<'static>) {
    let mut w = TimerGroup::new(timg1).wdt;
    w.set_timeout(MwdtStage::Stage0, esp_hal::time::Duration::from_millis(HWDT_MS));
    w.enable();
    w.feed();
    WDT.lock(|c| c.replace(Some(w)));
    log::info!("hw watchdog on: TIMG1 MWDT, {} ms", HWDT_MS);
}

/// Feed it (no-op before init).
pub fn feed() {
    WDT.lock(|c| {
        if let Some(w) = c.borrow_mut().as_mut() {
            w.feed();
        }
    });
}

/// Feeder for builds without the control task.
#[cfg(not(feature = "motion"))]
#[embassy_executor::task]
pub async fn feed_task() {
    loop {
        embassy_time::Timer::after(embassy_time::Duration::from_millis(50)).await;
        feed();
    }
}
