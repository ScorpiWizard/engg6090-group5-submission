//! MDD3A drive: two PWM inputs per motor (sign-magnitude), LEDC at MOTOR_PWM_KHZ.
//! Forward = PWM on A, B low. Reverse = A low, PWM on B. Zero = both low.
//! Synchronous API (set / stop) so the watchdog never waits on a task.
use core::cell::RefCell;

use embassy_sync::blocking_mutex::Mutex;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex as Cs;
use embedded_hal::pwm::SetDutyCycle;
use esp_hal::gpio::DriveMode;
use esp_hal::gpio::interconnect::PeripheralOutput;
use esp_hal::ledc::channel::{self, ChannelIFace};
use esp_hal::ledc::timer::{self, TimerIFace};
use esp_hal::ledc::{LSGlobalClkSource, Ledc, LowSpeed};
use esp_hal::peripherals::LEDC;
use esp_hal::time::Rate;
use g5_protocol::{AckResult, MOTOR_FULL, status};
use portable_atomic::Ordering;
use static_cell::StaticCell;

use crate::config::MOTOR_PWM_KHZ;
use crate::state;

type Ch = channel::Channel<'static, LowSpeed>;

struct Motors {
    /// [left A, left B, right A, right B]
    ch: [Ch; 4],
}

// SAFETY: LEDC channels hold a &'static timer and raw register pointers, so they are not Send.
// They are only ever touched inside MOTORS' critical-section mutex, one context at a time.
unsafe impl Send for Motors {}

static LEDC_CELL: StaticCell<Ledc<'static>> = StaticCell::new();
static TIMER_CELL: StaticCell<timer::Timer<'static, LowSpeed>> = StaticCell::new();
static MOTORS: Mutex<Cs, RefCell<Option<Motors>>> = Mutex::new(RefCell::new(None));

/// Set up LEDC timer 0 + channels 0..3 at 0 % duty. Pins: (m1a, m1b, m2a, m2b).
pub fn init(
    ledc: LEDC<'static>,
    m1a: impl PeripheralOutput<'static>,
    m1b: impl PeripheralOutput<'static>,
    m2a: impl PeripheralOutput<'static>,
    m2b: impl PeripheralOutput<'static>,
) -> Result<(), &'static str> {
    let ledc = LEDC_CELL.init(Ledc::new(ledc));
    ledc.set_global_slow_clock(LSGlobalClkSource::APBClk);
    let t = TIMER_CELL.init(ledc.timer::<LowSpeed>(timer::Number::Timer0));
    t.configure(timer::config::Config {
        duty: timer::config::Duty::Duty10Bit,
        clock_source: timer::LSClockSource::APBClk,
        frequency: Rate::from_khz(MOTOR_PWM_KHZ),
    })
    .map_err(|_| "ledc timer")?;
    let t: &'static timer::Timer<'static, LowSpeed> = t;
    let cfg = channel::config::Config {
        timer: t,
        duty_pct: 0,
        drive_mode: DriveMode::PushPull,
    };
    let mut c0 = ledc.channel(channel::Number::Channel0, m1a);
    let mut c1 = ledc.channel(channel::Number::Channel1, m1b);
    let mut c2 = ledc.channel(channel::Number::Channel2, m2a);
    let mut c3 = ledc.channel(channel::Number::Channel3, m2b);
    for c in [&mut c0, &mut c1, &mut c2, &mut c3] {
        c.configure(cfg).map_err(|_| "ledc channel")?;
    }
    MOTORS.lock(|m| {
        m.replace(Some(Motors {
            ch: [c0, c1, c2, c3],
        }))
    });
    Ok(())
}

fn apply(a: &mut Ch, b: &mut Ch, cmd: i16) {
    let max = a.max_duty_cycle() as i32;
    let duty = (cmd.unsigned_abs() as i32 * max / MOTOR_FULL as i32) as u16;
    // Order matters: drop the active side first so A and B are never both driven.
    if cmd >= 0 {
        let _ = b.set_duty_cycle(0);
        let _ = a.set_duty_cycle(duty);
    } else {
        let _ = a.set_duty_cycle(0);
        let _ = b.set_duty_cycle(duty);
    }
}

fn shape(cmd: i16) -> i16 {
    let c = cmd.clamp(-MOTOR_FULL, MOTOR_FULL);
    if c.unsigned_abs() < state::MOTOR_DEADBAND.load(Ordering::Relaxed).unsigned_abs() {
        0
    } else {
        c
    }
}

fn write(l: i16, r: i16) -> bool {
    MOTORS.lock(|m| {
        let mut m = m.borrow_mut();
        let Some(m) = m.as_mut() else { return false };
        let [la, lb, ra, rb] = &mut m.ch;
        apply(la, lb, l);
        apply(ra, rb, r);
        true
    })
}

/// Duty from g5-motion's Device (control task, every tick). RAW: + = MDD3A input A gets the PWM;
/// signs / trim / deadband were applied inside g5-motion. Does not feed the SetMotors deadman.
pub fn set_raw(duty: [i16; 2]) {
    let [l, r] = duty.map(|d| d.clamp(-MOTOR_FULL, MOTOR_FULL));
    if !write(l, r) {
        return;
    }
    state::telemetry(|t| t.motors = [l, r]);
    if [l, r] == [0, 0] {
        state::status_clear(status::MOTORS_ON);
    } else {
        state::status_set(status::MOTORS_ON);
    }
}

/// Apply a SetMotors command directly (builds WITHOUT g5-motion): units -MOTOR_FULL..=MOTOR_FULL,
/// RAW sign (+ = input A). Since 2026-11-24 the firmware flips no sign itself: with `motion`
/// SetMotors goes through g5-motion, which applies drive.motor_sign_*.
pub fn set(left: i16, right: i16) -> AckResult {
    state::LAST_MOTOR_CMD.lock(|t| t.set(embassy_time::Instant::now()));
    let shown = [shape(left), shape(right)];
    if !write(shown[0], shown[1]) {
        return AckResult::Unsupported;
    }
    state::telemetry(|t| t.motors = shown);
    if shown == [0, 0] {
        state::status_clear(status::MOTORS_ON);
    } else {
        state::status_set(status::MOTORS_ON);
    }
    if left.unsigned_abs() > MOTOR_FULL as u16 || right.unsigned_abs() > MOTOR_FULL as u16 {
        AckResult::BadArgument
    } else {
        AckResult::Ok
    }
}

/// All four inputs low. Safe from any context.
pub fn stop() {
    MOTORS.lock(|m| {
        if let Some(m) = m.borrow_mut().as_mut() {
            for c in m.ch.iter_mut() {
                let _ = c.set_duty_cycle(0);
            }
        }
    });
    state::telemetry(|t| t.motors = [0, 0]);
}
