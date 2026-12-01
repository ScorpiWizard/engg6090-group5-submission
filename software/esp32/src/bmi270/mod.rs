//! Bosch BMI270 6-axis IMU over I2C, async, polling (no INT pin wired).
//!
//! Vendored from crate `oxstack-drivers` 0.2.1, module `bmi270` (MIT, (c) 2026 Abdelrahman Ashraf,
//! see LICENSE-OXSTACK; https://github.com/theashraf/oxstack). The 8 KB config blob `config.bin`
//! is Bosch's (BMI270_SensorAPI 41129fcfe39c, BSD-3-Clause, see LICENSE-BOSCH: keep it with the blob).
//! Research and the reasons for each change: (design notes).
//!
//! Changes against upstream (g5, 2026-11-24):
//! 1. `UPLOAD_CHUNK` 256 -> 64: our bus runs at 100 kHz with a 10 ms per-transaction timeout;
//!    258 B would take ~23 ms. 65 B is ~6 ms. Each chunk is copied into one 65-byte write
//!    (register + data) instead of a 2-op transaction, so it does not depend on the HAL
//!    merging adjacent writes.
//! 2. `GYR_CONF` sets bit 6 (gyr_noise_perf): 0xE9 at 200 Hz, the datasheet's performance mode
//!    (0.007 dps/rtHz instead of 0.010). ACC_CONF stays 0xA9.
//! 3. New `read_gyro_time`: one 9-byte burst from 0x12 = gyro xyz + 24-bit SENSORTIME, so each
//!    sample carries the chip's own timestamp (39.0625 us/LSB) for dt.
//! 4. `chip_id_twice`: the first transaction after bus setup can false-ACK (seen with the
//!    PCA9685, i2c_bus.rs), so read CHIP_ID twice and trust the second.
//! 5. Host tests dropped (the firmware crate builds for Xtensa only); upstream's 3 pass on the Mac.

use embedded_hal_async::delay::DelayNs;
use embedded_hal_async::i2c::I2c;

/// I2C address with SDO low (our board: probe 2026-11-22 found it at 0x68).
pub const ADDRESS_SDO_LOW: u8 = 0x68;
/// Value of the `CHIP_ID` register.
pub const CHIP_ID: u8 = 0x24;

/// Bosch's configuration file for the BMI270 feature engine (BSD-3-Clause, see LICENSE-BOSCH).
pub static CONFIG_FILE: &[u8; 8192] = include_bytes!("config.bin");

/// Bytes written per I2C transaction during the config upload. Must be even (the chip addresses
/// its init memory in 16-bit words).
pub const UPLOAD_CHUNK: usize = 64;
const _: () =
    assert!(UPLOAD_CHUNK.is_multiple_of(2) && CONFIG_FILE.len().is_multiple_of(UPLOAD_CHUNK));

/// SENSORTIME resolution: 39.0625 us per LSB (datasheet, SENSORTIME registers).
pub const SENSORTIME_US_PER_LSB: f32 = 39.0625;
/// SENSORTIME is 24 bits wide and wraps.
pub const SENSORTIME_MASK: u32 = 0x00FF_FFFF;

mod reg {
    pub const CHIP_ID: u8 = 0x00;
    pub const ACC_X_LSB: u8 = 0x0C;
    pub const GYR_X_LSB: u8 = 0x12;
    pub const INTERNAL_STATUS: u8 = 0x21;
    pub const TEMPERATURE_0: u8 = 0x22;
    pub const ACC_CONF: u8 = 0x40;
    pub const ACC_RANGE: u8 = 0x41;
    pub const GYR_CONF: u8 = 0x42;
    pub const GYR_RANGE: u8 = 0x43;
    pub const INIT_CTRL: u8 = 0x59;
    pub const INIT_ADDR_0: u8 = 0x5B;
    pub const INIT_DATA: u8 = 0x5E;
    pub const PWR_CONF: u8 = 0x7C;
    pub const PWR_CTRL: u8 = 0x7D;
    pub const CMD: u8 = 0x7E;
}

const CMD_SOFT_RESET: u8 = 0xB6;
/// `PWR_CTRL`: gyroscope, accelerometer and temperature sensor on.
const PWR_CTRL_GYR_ACC_TEMP: u8 = 0x0E;
/// `PWR_CONF`: advanced power save off, FIFO self-wakeup on (Bosch default for performance mode).
const PWR_CONF_PERFORMANCE: u8 = 0x02;
/// `INTERNAL_STATUS.message` value meaning the config upload was accepted.
const STATUS_INIT_OK: u8 = 0x01;

/// Accelerometer full-scale range.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AccelRange {
    G2,
    G4,
    G8,
    G16,
}

impl AccelRange {
    pub const fn lsb_per_g(self) -> f32 {
        match self {
            AccelRange::G2 => 16384.0,
            AccelRange::G4 => 8192.0,
            AccelRange::G8 => 4096.0,
            AccelRange::G16 => 2048.0,
        }
    }
}

/// Gyroscope full-scale range.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum GyroRange {
    Dps2000,
    Dps1000,
    Dps500,
    Dps250,
    Dps125,
}

impl GyroRange {
    pub const fn lsb_per_dps(self) -> f32 {
        match self {
            GyroRange::Dps2000 => 16.384,
            GyroRange::Dps1000 => 32.768,
            GyroRange::Dps500 => 65.536,
            GyroRange::Dps250 => 131.072,
            GyroRange::Dps125 => 262.144,
        }
    }
}

/// Output data rate shared by both sensors.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DataRate {
    Hz25 = 0x06,
    Hz50 = 0x07,
    Hz100 = 0x08,
    Hz200 = 0x09,
    Hz400 = 0x0A,
    Hz800 = 0x0B,
    Hz1600 = 0x0C,
}

/// Sensor configuration applied by [`Bmi270::init`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    pub accel_range: AccelRange,
    pub gyro_range: GyroRange,
    pub rate: DataRate,
}

impl Config {
    /// `ACC_CONF`: performance filter, normal bandwidth, rate (0xA9 at 200 Hz).
    pub const fn acc_conf(&self) -> u8 {
        0x80 | (0x02 << 4) | self.rate as u8
    }

    /// `GYR_CONF`: performance filter, noise performance mode (bit 6, g5 change 2), normal
    /// bandwidth, rate (0xE9 at 200 Hz).
    pub const fn gyr_conf(&self) -> u8 {
        0x80 | 0x40 | (0x02 << 4) | self.rate as u8
    }
}

/// Raw two's-complement readings, X/Y/Z (chip frame).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct RawSample {
    pub accel: [i16; 3],
    pub gyro: [i16; 3],
}

/// One gyro reading with the chip's 24-bit SENSORTIME (g5 change 3).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct GyroTime {
    pub gyro: [i16; 3],
    /// 24-bit counter, 39.0625 us/LSB, wraps at 0xFFFFFF.
    pub sensortime: u32,
}

/// Driver errors.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error<E> {
    /// Bus error.
    I2c(E),
    /// `CHIP_ID` was not [`CHIP_ID`].
    WrongChip(u8),
    /// The chip did not accept the config file; holds `INTERNAL_STATUS` (low nibble).
    InitFailed(u8),
}

impl<E> From<E> for Error<E> {
    fn from(e: E) -> Self {
        Error::I2c(e)
    }
}

/// BMI270 driver.
pub struct Bmi270<I2C> {
    i2c: I2C,
    addr: u8,
    config: Config,
}

impl<I2C: I2c> Bmi270<I2C> {
    /// Wraps a bus handle. Call [`init`](Self::init) before reading.
    pub const fn new(i2c: I2C, addr: u8, config: Config) -> Self {
        Self { i2c, addr, config }
    }

    pub const fn config(&self) -> &Config {
        &self.config
    }

    /// Reads `CHIP_ID`.
    pub async fn chip_id(&mut self) -> Result<u8, I2C::Error> {
        self.read_u8(reg::CHIP_ID).await
    }

    /// Reads `CHIP_ID` twice and returns the second (g5 change 4).
    pub async fn chip_id_twice(&mut self) -> Result<u8, I2C::Error> {
        let _ = self.chip_id().await;
        self.chip_id().await
    }

    /// Resets the chip, uploads [`CONFIG_FILE`], and starts both sensors with the config given
    /// to `new`. About 1 s at 100 kHz (128 chunks), ~0.3 s at 400 kHz.
    pub async fn init(&mut self, delay: &mut impl DelayNs) -> Result<(), Error<I2C::Error>> {
        let id = self.chip_id_twice().await?;
        if id != CHIP_ID {
            return Err(Error::WrongChip(id));
        }

        self.write(reg::CMD, CMD_SOFT_RESET).await?;
        delay.delay_ms(2).await;
        // Advanced power save must be off while loading (datasheet: 450 us).
        self.write(reg::PWR_CONF, 0x00).await?;
        delay.delay_us(450).await;

        self.write(reg::INIT_CTRL, 0x00).await?;
        let mut buf = [0u8; UPLOAD_CHUNK + 1];
        buf[0] = reg::INIT_DATA;
        for (i, chunk) in CONFIG_FILE.chunks(UPLOAD_CHUNK).enumerate() {
            let word = (i * UPLOAD_CHUNK / 2) as u16;
            // INIT_ADDR_0 holds word bits 0..3, INIT_ADDR_1 bits 4..11.
            let addr = [reg::INIT_ADDR_0, (word & 0x0F) as u8, (word >> 4) as u8];
            self.i2c.write(self.addr, &addr).await?;
            buf[1..].copy_from_slice(chunk);
            self.i2c.write(self.addr, &buf).await?;
        }
        self.write(reg::INIT_CTRL, 0x01).await?;

        // The datasheet allows up to 20 ms for initialisation.
        let mut status = 0;
        for _ in 0..25 {
            delay.delay_ms(1).await;
            status = self.read_u8(reg::INTERNAL_STATUS).await? & 0x0F;
            if status == STATUS_INIT_OK {
                break;
            }
        }
        if status != STATUS_INIT_OK {
            return Err(Error::InitFailed(status));
        }

        self.configure(self.config).await
    }

    /// Changes ranges and rate. The chip must already be initialised.
    pub async fn configure(&mut self, config: Config) -> Result<(), Error<I2C::Error>> {
        self.write(reg::ACC_CONF, config.acc_conf()).await?;
        self.write(reg::ACC_RANGE, config.accel_range as u8).await?;
        self.write(reg::GYR_CONF, config.gyr_conf()).await?;
        self.write(reg::GYR_RANGE, config.gyro_range as u8).await?;
        self.write(reg::PWR_CTRL, PWR_CTRL_GYR_ACC_TEMP).await?;
        self.write(reg::PWR_CONF, PWR_CONF_PERFORMANCE).await?;
        self.config = config;
        Ok(())
    }

    /// Reads both sensors in one 12-byte burst.
    pub async fn read_raw(&mut self) -> Result<RawSample, I2C::Error> {
        let mut b = [0u8; 12];
        self.i2c
            .write_read(self.addr, &[reg::ACC_X_LSB], &mut b)
            .await?;
        let v = |i: usize| i16::from_le_bytes([b[i], b[i + 1]]);
        Ok(RawSample {
            accel: [v(0), v(2), v(4)],
            gyro: [v(6), v(8), v(10)],
        })
    }

    /// Gyro xyz + SENSORTIME in one 9-byte burst from 0x12 (g5 change 3).
    pub async fn read_gyro_time(&mut self) -> Result<GyroTime, I2C::Error> {
        let mut b = [0u8; 9];
        self.i2c
            .write_read(self.addr, &[reg::GYR_X_LSB], &mut b)
            .await?;
        let v = |i: usize| i16::from_le_bytes([b[i], b[i + 1]]);
        Ok(GyroTime {
            gyro: [v(0), v(2), v(4)],
            sensortime: u32::from_le_bytes([b[6], b[7], b[8], 0]),
        })
    }

    /// Die temperature in deg C, or `None` while no valid reading exists yet.
    pub async fn temperature(&mut self) -> Result<Option<f32>, I2C::Error> {
        let mut b = [0u8; 2];
        self.i2c
            .write_read(self.addr, &[reg::TEMPERATURE_0], &mut b)
            .await?;
        let raw = i16::from_le_bytes(b);
        // 0x8000 marks "invalid"; otherwise 1/512 K per LSB around 23 deg C.
        Ok((raw != i16::MIN).then(|| 23.0 + f32::from(raw) / 512.0))
    }

    async fn write(&mut self, reg: u8, value: u8) -> Result<(), I2C::Error> {
        self.i2c.write(self.addr, &[reg, value]).await
    }

    async fn read_u8(&mut self, reg: u8) -> Result<u8, I2C::Error> {
        let mut b = [0];
        self.i2c.write_read(self.addr, &[reg], &mut b).await?;
        Ok(b[0])
    }
}

/// Seconds between two SENSORTIME stamps, handling the 24-bit wrap.
pub fn sensortime_dt_s(prev: u32, now: u32) -> f32 {
    let ticks = now.wrapping_sub(prev) & SENSORTIME_MASK;
    // 24-bit value: the i32 detour avoids a u32 -> f32 conversion (Xtensa LLVM constant-pool bug).
    (ticks as i32) as f32 * (SENSORTIME_US_PER_LSB * 1e-6)
}
