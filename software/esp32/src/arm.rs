//! 6-DOF arm on a PCA9685 (0x40, on bus config::pins::PCA9685_BUS), crate pwm-pca9685 1.0 (async).
//! Servos start limp (/OE high, every channel full-off). A command writes pulse widths first, then pulls /OE low.
//! stop_all() (watchdog / Stop) raises /OE directly, without this task.
use core::cell::Cell;

use embedded_hal_async::i2c::I2c as _;

use embassy_embedded_hal::shared_bus::asynch::i2c::I2cDevice;
use embassy_sync::blocking_mutex::Mutex as BlockingMutex;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex as Cs;
use embassy_sync::channel::Channel;
use embassy_time::{Duration, Timer};
use g5_protocol::{ARM_JOINTS, AckResult, DevMsg, FaultCode, ramp, status};
use portable_atomic::{AtomicBool, Ordering};
use pwm_pca9685::{Channel as PwmCh, Pca9685, ProgrammableAddress};

use crate::config::{
    ADDR_PCA9685, ARM_RAMP, ARM_STEP_MS, SERVO_MAX_US, SERVO_MIN_US, SERVO_PERIOD_US, SERVO_PRESCALE,
};
use crate::i2c_bus::Bus;
use crate::{safety, state};

const CHANNELS: usize = 16;

#[derive(Clone, Copy, Debug)]
pub enum ArmCmd {
    Servo {
        ch: u8,
        us: u16,
    },
    Pose {
        us: [u16; ARM_JOINTS],
        duration_ms: u16,
    },
}

static CMDS: Channel<Cs, ArmCmd, 4> = Channel::new();
/// True once the PCA9685 answered and was set up. Until then commands are refused, so nothing
/// queues up while the chip is missing and runs late when it appears.
static READY: AtomicBool = AtomicBool::new(false);
static LIMITS: BlockingMutex<Cs, Cell<[(u16, u16); CHANNELS]>> =
    BlockingMutex::new(Cell::new([(SERVO_MIN_US, SERVO_MAX_US); CHANNELS]));

/// Queue a command for the arm task (called from the link rx task).
pub fn command(c: ArmCmd) -> AckResult {
    if let ArmCmd::Servo { ch, .. } = c
        && ch as usize >= CHANNELS
    {
        return AckResult::BadArgument;
    }
    if !READY.load(Ordering::SeqCst) {
        state::send(DevMsg::Fault {
            code: FaultCode::ServoDriverInit,
            detail: 0,
        });
        return AckResult::Refused;
    }
    match CMDS.try_send(c) {
        Ok(()) => AckResult::Ok,
        Err(_) => AckResult::Refused,
    }
}

pub fn set_limits(ch: u8, min_us: u16, max_us: u16) -> AckResult {
    if ch as usize >= CHANNELS || min_us > max_us {
        return AckResult::BadArgument;
    }
    LIMITS.lock(|l| {
        let mut v = l.get();
        v[ch as usize] = (min_us, max_us);
        l.set(v);
    });
    AckResult::Ok
}

fn clamp(ch: usize, us: u16) -> u16 {
    if us == 0 {
        return 0;
    }
    let (lo, hi) = LIMITS.lock(|l| l.get()[ch]);
    us.clamp(lo, hi)
}

fn ticks(us: u16) -> u16 {
    ((us as u32 * 4096) / SERVO_PERIOD_US).min(4095) as u16
}

type Dev = Pca9685<I2cDevice<'static, Cs, esp_hal::i2c::master::I2c<'static, esp_hal::Async>>>;

async fn write(pwm: &mut Dev, ch: usize, us: u16) -> bool {
    let Ok(c) = PwmCh::try_from(ch) else {
        return false;
    };
    let r = if us == 0 {
        pwm.set_channel_full_off(c).await
    } else {
        pwm.set_channel_on_off(c, 0, ticks(us)).await
    };
    r.is_ok()
}

/// Read one PCA9685 register (separate device handle on the same shared bus).
async fn reg(bus: &'static Bus, r: u8) -> Option<u8> {
    let mut d = I2cDevice::new(bus);
    let mut b = [0u8; 1];
    d.write_read(ADDR_PCA9685, &[r], &mut b).await.ok().map(|_| b[0])
}

/// After each command: read the chip back and log what it really outputs, so "servos do not move"
/// splits into software (registers wrong) and servo power (registers right). A chip that lost its
/// setup (power dip: MODE1 back to SLEEP, prescale reset) is set up again with the same pulses.
/// Returns false when the chip had to be re-initialised and that failed.
async fn check(bus: &'static Bus, pwm: &mut Dev, cur: &[u16; CHANNELS], failed: u16) -> bool {
    let mode1 = reg(bus, 0x00).await;
    let presc = reg(bus, 0xFE).await;
    let mut line: heapless::String<160> = heapless::String::new();
    let _ = core::fmt::write(
        &mut line,
        format_args!(
            "pca9685 check: mode1 {:02x?} prescale {:?} (want 121) /OE {} write errors {}",
            mode1,
            presc,
            match safety::servos_enabled() {
                Some(true) => "low (on)",
                Some(false) => "high (limp)",
                None => "?",
            },
            failed
        ),
    );
    for (ch, &us) in cur.iter().enumerate() {
        if us == 0 {
            continue;
        }
        let r = 0x06 + 4 * ch as u8;
        let off = match (reg(bus, r + 2).await, reg(bus, r + 3).await) {
            (Some(l), Some(h)) => Some((((h & 0x0f) as u16) << 8) | l as u16),
            _ => None,
        };
        let _ = core::fmt::write(&mut line, format_args!(" | ch{} {:?} want {}", ch, off, ticks(us)));
    }
    log::info!("{}", line.as_str());
    let lost = mode1.is_some_and(|m| m & 0x10 != 0) || presc.is_some_and(|p| p != SERVO_PRESCALE);
    if !lost {
        return true;
    }
    log::warn!("pca9685 lost its setup (power dip?): setting it up again");
    match init(bus, true).await {
        Some(p) => {
            *pwm = p;
            for (ch, &us) in cur.iter().enumerate() {
                if us != 0 {
                    write(pwm, ch, us).await;
                }
            }
            true
        }
        None => false,
    }
}

async fn init(bus: &'static Bus, verbose: bool) -> Option<Dev> {
    let mut pwm = Pca9685::new(I2cDevice::new(bus), ADDR_PCA9685).ok()?;
    if let Err(e) = pwm
        .disable_programmable_address(ProgrammableAddress::AllCall)
        .await
    {
        if verbose {
            log::warn!("pca9685 init: MODE1 write failed: {:?}", e);
        }
        return None;
    }
    if let Err(e) = pwm.set_prescale(SERVO_PRESCALE).await {
        if verbose {
            log::warn!("pca9685 init: prescale failed: {:?}", e);
        }
        return None;
    }
    for ch in 0..CHANNELS {
        if !write(&mut pwm, ch, 0).await {
            return None;
        }
    }
    pwm.enable().await.ok()?;
    Some(pwm)
}

/// Drop commands queued before a stop (called from state::stop_all).
pub fn drop_queued() {
    CMDS.clear();
}

#[embassy_executor::task]
pub async fn task(bus: &'static Bus) {
    // A missing PCA9685 only costs the arm: Fault ServoDriverInit (detail = attempt count),
    // retry every 5 s, everything else keeps running.
    let mut attempt: u16 = 0;
    let mut pwm = loop {
        match init(bus, attempt == 0).await {
            Some(p) => break p,
            None => {
                attempt = attempt.saturating_add(1);
                if attempt == 1 {
                    log::warn!(
                        "pca9685 init failed (bus {}, 0x40): arm off, retrying every 5 s",
                        crate::config::pins::PCA9685_BUS
                    );
                }
                state::send(DevMsg::Fault {
                    code: FaultCode::ServoDriverInit,
                    detail: attempt,
                });
                Timer::after(Duration::from_secs(5)).await;
            }
        }
    };
    CMDS.clear();
    READY.store(true, Ordering::SeqCst);
    log::info!("pca9685 up, servos limp");
    // Last pulse width written per PCA9685 channel; 0 = off.
    let mut cur = [0u16; CHANNELS];
    let mut next: Option<ArmCmd> = None;
    let mut failed: u16 = 0;
    loop {
        let cmd = match next.take() {
            Some(c) => c,
            None => CMDS.receive().await,
        };
        let epoch = state::STOP_EPOCH.load(Ordering::SeqCst);
        if !state::status_has(status::SERVOS_ON) {
            // Limp (boot or after a stop), but the PCA9685 still holds old widths: clear them all
            // so that only the joints this command names wake up.
            for (ch, c) in cur.iter_mut().enumerate() {
                if *c != 0 || ch < ARM_JOINTS {
                    write(&mut pwm, ch, 0).await;
                    *c = 0;
                }
            }
        }
        match cmd {
            ArmCmd::Servo { ch, us } => {
                let ch = ch as usize;
                let us = clamp(ch, us);
                if !write(&mut pwm, ch, us).await {
                    failed = failed.saturating_add(1);
                }
                cur[ch] = us;
            }
            ArmCmd::Pose { us, duration_ms } => {
                let target: [u16; ARM_JOINTS] = core::array::from_fn(|i| clamp(i, us[i]));
                let steps = (duration_ms as u64 / ARM_STEP_MS).max(1) as i32;
                let start: [u16; ARM_JOINTS] = core::array::from_fn(|i| cur[i]);
                for k in 1..=steps {
                    if state::STOP_EPOCH.load(Ordering::SeqCst) != epoch {
                        break; // stopped mid-move
                    }
                    for j in 0..ARM_JOINTS {
                        let (a, b) = (start[j] as i32, target[j] as i32);
                        // Unknown start or turning off: jump straight to the target.
                        let v = if a == 0 || b == 0 {
                            b
                        } else {
                            ramp::at(a, b, k, steps, ARM_RAMP)
                        };
                        if !write(&mut pwm, j, v as u16).await {
                            failed = failed.saturating_add(1);
                        }
                        cur[j] = v as u16;
                    }
                    if k == 1 {
                        enable_if_any(&cur, epoch);
                    }
                    if k < steps {
                        Timer::after(Duration::from_millis(ARM_STEP_MS)).await;
                        if let Ok(c) = CMDS.try_receive() {
                            next = Some(c); // newer command wins
                            break;
                        }
                    }
                }
            }
        }
        enable_if_any(&cur, epoch);
        if next.is_none() && !check(bus, &mut pwm, &cur, failed).await {
            log::warn!("pca9685 re-init failed: arm commands still accepted, pulses may not arrive");
        }
    }
}

/// Pull /OE low if any channel has a pulse, unless a stop happened since `epoch` or the link is down.
fn enable_if_any(cur: &[u16; CHANNELS], epoch: u32) {
    if !cur.iter().any(|&u| u != 0) {
        return;
    }
    critical_section::with(|_| {
        if state::STOP_EPOCH.load(Ordering::SeqCst) == epoch && state::status_has(status::LINK_UP) {
            safety::servos_on();
            state::status_set(status::SERVOS_ON);
        }
    });
}
