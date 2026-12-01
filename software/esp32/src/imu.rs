//! BMI270 IMU on I2C bus 0 (0x68), feature `imu`. Driver: vendored `crate::bmi270`.
//!
//! Gyro polled at IMU_RATE (200 Hz) with one 9-byte burst (gyro xyz + SENSORTIME); dt comes from
//! the chip's own 24-bit timestamp, not the executor timer. The chip z rate (sensor frame, dps)
//! is accumulated as sum(rate * dt) and sum(dt); the control task takes the
//! dt-weighted mean once per tick with [`take_gyro_z`] (exact for integration whatever the tick
//! rate). Bias and scale are NOT removed here: g5-motion owns them (params imu.gyro_bias_dps,
//! imu.gyro_scale, GyroCalibrate).
//! Accel is read only at boot (tilt check at rest) and in [`latest`]; temperature every second.
//! Missing or failing chip: `Fault I2c` (detail 0x0068), `take_gyro_z` returns None (motion then
//! turns on encoders only), retry every IMU_RETRY_S.
use core::cell::Cell;

use embassy_embedded_hal::shared_bus::asynch::i2c::I2cDevice;
use embassy_sync::blocking_mutex::Mutex;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex as Cs;
use embassy_time::{Delay, Duration, Instant, Ticker, Timer};
use g5_protocol::{DevMsg, FaultCode};
use portable_atomic::{AtomicBool, Ordering};

use crate::bmi270::{self, Bmi270, Config, sensortime_dt_s};

// Scale factors fixed at compile time. A runtime `match` returning f32 constants trips the Xtensa
// LLVM bug "Cannot select: XtensaISD::PCREL_WRAPPER TargetConstantPool" (esp-rs/rust#282,
// esp toolchain 1.94..1.97): never select between f32 literals at runtime in firmware code.
const GYRO_LSB_PER_DPS: f32 = IMU_GYRO_RANGE.lsb_per_dps();
const ACCEL_LSB_PER_G: f32 = IMU_ACCEL_RANGE.lsb_per_g();
const CFG: Config = Config {
    accel_range: IMU_ACCEL_RANGE,
    gyro_range: IMU_GYRO_RANGE,
    rate: IMU_RATE,
};
const GYR_CONF: u8 = CFG.gyr_conf();
const ACCEL_LSB_PER_G_I32: i32 = ACCEL_LSB_PER_G as i32;
use crate::config::{IMU_ACCEL_RANGE, IMU_GYRO_RANGE, IMU_RATE, IMU_RETRY_S};
use crate::i2c_bus::Bus;
use crate::state;

/// Poll period for IMU_RATE (200 Hz -> 5 ms).
const POLL: Duration = Duration::from_micros(5_000);
/// Consecutive read errors before the IMU is declared lost and re-initialised.
const MAX_ERRORS: u8 = 10;
/// A gap between samples longer than this is not integrated (first sample, bus stall).
const MAX_DT_S: f32 = 0.1;
/// `take_gyro_z` returns None when the newest sample is older than this.
const STALE: Duration = Duration::from_millis(50);
/// I2C per-transaction timeout during the BMI270 config upload (a 65-byte chunk is ~6 ms at
/// 100 kHz; clock stretching adds more).
const UPLOAD_TIMEOUT_MS: u64 = 50;
/// Fault detail: bus 0 (high byte) | address 0x68 (low byte), as FaultCode::I2c documents.
const FAULT_DETAIL: u16 = bmi270::ADDRESS_SDO_LOW as u16;

/// True while the chip is initialised and reads succeed (-> status IMU_OK, features IMU).
pub static OK: AtomicBool = AtomicBool::new(false);

#[derive(Clone, Copy)]
struct Acc {
    /// sum of yaw rate (dps) * dt (s) since the last take: degrees turned.
    deg: f32,
    /// sum of dt (s) since the last take.
    dt: f32,
    /// newest yaw rate, dps (raw scale, bias included).
    last_dps: f32,
    /// when the newest sample was read.
    at: Instant,
    valid: bool,
}

const ACC0: Acc = Acc {
    deg: 0.0,
    dt: 0.0,
    last_dps: 0.0,
    at: Instant::from_ticks(0),
    valid: false,
};

static ACC: Mutex<Cs, Cell<Acc>> = Mutex::new(Cell::new(ACC0));

/// Slow values for logs / telemetry, all in the CHIP frame: gyro dps (bias included), accel g
/// (boot average at rest), accel milli-g (5 Hz, live), temperature deg C.
#[derive(Clone, Copy, Default, Debug)]
pub struct Slow {
    pub gyro_dps: [f32; 3],
    pub accel_g: [f32; 3],
    pub accel_mg: [i16; 3],
    pub accel_at: Option<Instant>,
    pub temp_c: Option<f32>,
}

static SLOW: Mutex<Cs, Cell<Slow>> = Mutex::new(Cell::new(Slow {
    gyro_dps: [0.0; 3],
    accel_g: [0.0; 3],
    accel_mg: [0; 3],
    accel_at: None,
    temp_c: None,
}));

/// Live accel, chip frame, milli-g (None = IMU down or no reading in the last 0.5 s).
pub fn accel_mg() -> Option<[i16; 3]> {
    let s = latest();
    let fresh = s.accel_at.is_some_and(|t| Instant::now() - t <= Duration::from_millis(500));
    (fresh && OK.load(Ordering::Relaxed)).then_some(s.accel_mg)
}

/// Chip z rate in dps (sensor frame, bias included), dt-weighted mean of all samples since the last call
/// (or the newest one if none came in between). None = IMU missing, failed or stale.
pub fn take_gyro_z() -> Option<f32> {
    ACC.lock(|c| {
        let mut a = c.get();
        if !a.valid || !OK.load(Ordering::Relaxed) || Instant::now() - a.at > STALE {
            return None;
        }
        let r = if a.dt > 0.0 { a.deg / a.dt } else { a.last_dps };
        a.deg = 0.0;
        a.dt = 0.0;
        c.set(a);
        Some(r)
    })
}

/// Newest chip z rate (dps, raw) without consuming the accumulator (telemetry, logs).
pub fn peek_z() -> Option<f32> {
    ACC.lock(|c| {
        let a = c.get();
        (a.valid && OK.load(Ordering::Relaxed) && Instant::now() - a.at <= STALE).then_some(a.last_dps)
    })
}

/// Newest slow values (see [`Slow`]).
pub fn latest() -> Slow {
    SLOW.lock(|c| c.get())
}

fn mark_lost() {
    OK.store(false, Ordering::Relaxed);
    ACC.lock(|c| c.set(ACC0));
}

fn fault() {
    state::send(DevMsg::Fault {
        code: FaultCode::I2c,
        detail: FAULT_DETAIL,
    });
}

type Dev = I2cDevice<'static, Cs, esp_hal::i2c::master::I2c<'static, esp_hal::Async>>;

async fn start(bus: &'static Bus, attempt: u16) -> Option<Bmi270<Dev>> {
    let mut imu = Bmi270::new(I2cDevice::new(bus), bmi270::ADDRESS_SDO_LOW, CFG);
    let t0 = Instant::now();
    // The 8 KB upload gets a longer per-transaction timeout (audit L3), then back to normal.
    crate::i2c_bus::set_timeout_ms(bus, UPLOAD_TIMEOUT_MS).await;
    let r = imu.init(&mut Delay).await;
    crate::i2c_bus::set_timeout_ms(bus, crate::i2c_bus::I2C_TIMEOUT_MS).await;
    match r {
        Ok(()) => {
            // Only consts here: reusing `cfg` after `new` tripped the Xtensa LLVM literal-pool bug.
            log::info!(
                "imu: bmi270 up in {} ms (GYR_CONF {:#04x}, {} LSB/dps)",
                (Instant::now() - t0).as_millis(),
                GYR_CONF,
                GYRO_LSB_PER_DPS
            );
            Some(imu)
        }
        Err(e) => {
            // Log the first failure and then every 12th (once a minute at 5 s retries).
            if attempt.is_multiple_of(12) {
                match e {
                    bmi270::Error::I2c(e) => log::warn!("imu: bmi270 i2c error {:?}", e),
                    bmi270::Error::WrongChip(id) => log::warn!("imu: chip id {:#04x}, not bmi270", id),
                    bmi270::Error::InitFailed(s) => log::warn!("imu: config upload refused, status {}", s),
                }
            }
            fault();
            None
        }
    }
}

/// Boot check at rest: average accel for ~0.5 s, log tilt (deg) and |a| (g) so the mount can
/// be checked against imu.mount_roll_deg / imu.mount_pitch_deg.
async fn tilt_check(imu: &mut Bmi270<Dev>) {
    let lsb = ACCEL_LSB_PER_G;
    let mut sum = [0f32; 3];
    let mut n = 0u32;
    for _ in 0..50 {
        if let Ok(r) = imu.read_raw().await {
            for (s, v) in sum.iter_mut().zip(r.accel) {
                *s += f32::from(v) / lsb;
            }
            n += 1;
        }
        Timer::after(Duration::from_millis(10)).await;
    }
    if n == 0 {
        return;
    }
    let a = sum.map(|s| s / n as f32);
    let norm = libm::sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
    let roll = libm::atan2f(a[1], a[2]).to_degrees();
    let pitch = libm::atan2f(-a[0], libm::sqrtf(a[1] * a[1] + a[2] * a[2])).to_degrees();
    SLOW.lock(|c| {
        let mut s = c.get();
        s.accel_g = a;
        c.set(s);
    });
    log::info!(
        "imu: at boot accel [{:.3} {:.3} {:.3}] g |a| {:.3}, chip roll {:.1} pitch {:.1} deg",
        a[0],
        a[1],
        a[2],
        norm,
        roll,
        pitch
    );
}

#[embassy_executor::task]
pub async fn task(bus: &'static Bus) {
    let mut attempt: u16 = 0;
    loop {
        let Some(mut imu) = start(bus, attempt).await else {
            attempt = attempt.wrapping_add(1);
            Timer::after(Duration::from_secs(IMU_RETRY_S)).await;
            continue;
        };
        attempt = 0;
        tilt_check(&mut imu).await;
        let lsb = GYRO_LSB_PER_DPS;
        OK.store(true, Ordering::Relaxed);
        run(&mut imu, lsb).await;
        // run() returns only when the chip stopped answering.
        mark_lost();
        fault();
        log::warn!("imu: lost (too many read errors), re-init in {} s", IMU_RETRY_S);
        Timer::after(Duration::from_secs(IMU_RETRY_S)).await;
    }
}

async fn run(imu: &mut Bmi270<Dev>, lsb: f32) {
    let mut ticker = Ticker::every(POLL);
    let mut prev: Option<u32> = None;
    let mut errors: u8 = 0;
    let mut n: u32 = 0;
    let mut saturated_logged = false;
    loop {
        ticker.next().await;
        let s = match imu.read_gyro_time().await {
            Ok(s) => {
                errors = 0;
                s
            }
            Err(_) => {
                errors += 1;
                if errors >= MAX_ERRORS {
                    return;
                }
                continue;
            }
        };
        let now = Instant::now();
        let dps = s.gyro.map(|v| f32::from(v) / lsb);
        // Chip z, sensor frame. Mount (upside down = imu.mount_roll_deg 180), bias and scale are
        // applied in g5-motion from params only: one place (INTERFACES v1).
        let z = dps[2];
        if !saturated_logged && s.gyro.iter().any(|v| v.unsigned_abs() >= 32_000) {
            saturated_logged = true;
            log::warn!("imu: gyro near full scale ({:?}): raise IMU_GYRO_RANGE", imu.config().gyro_range);
        }
        let dt = prev.map(|p| sensortime_dt_s(p, s.sensortime));
        prev = Some(s.sensortime);
        ACC.lock(|c| {
            let mut a = c.get();
            if let Some(dt) = dt
                && dt > 0.0
                && dt <= MAX_DT_S
            {
                a.deg += z * dt;
                a.dt += dt;
            }
            a.last_dps = z;
            a.at = now;
            a.valid = true;
            c.set(a);
        });
        n = n.wrapping_add(1);
        // 5 Hz: accel (tilt / calib tilt via Telemetry.accel_mg); 1 Hz: temperature.
        if n.is_multiple_of(40) {
            let accel = imu.read_raw().await.ok().map(|r| r.accel);
            let temp = if n.is_multiple_of(200) {
                Some(imu.temperature().await.ok().flatten())
            } else {
                None
            };
            SLOW.lock(|c| {
                let mut sl = c.get();
                sl.gyro_dps = dps;
                if let Some(a) = accel {
                    sl.accel_mg = a.map(|v| (i32::from(v) * 1000 / ACCEL_LSB_PER_G_I32) as i16);
                    sl.accel_at = Some(now);
                }
                if let Some(t) = temp {
                    sl.temp_c = t;
                }
                c.set(sl);
            });
        }
    }
}
