//! The two I2C buses, shared between async tasks with an embassy Mutex.
//! Bus 0: PCA9546 mux 0x70 (-> 3 x VL53L4CD 0x29, TCS34725 0x29 on the free channel), BMI270 IMU 0x68.
//! Bus 1: normally empty; colour.rs looks for the TCS34725 (0x29) here second, after the free
//! mux channels on bus 0. PCA9685 0x40 is on the bus pins::PCA9685_BUS names (0 since 2026-11-23,
//! via the Qwiic hub). Pins: config/pins.rs.
//! Also: PCA9685 boot sleep, the mux-channel device, and the I2C scan.
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex as Cs;
use embassy_sync::mutex::Mutex;
use embedded_hal_async::i2c::{ErrorType, I2c as AsyncI2c, Operation};
use esp_hal::Async;
use esp_hal::gpio::interconnect::{PeripheralInput, PeripheralOutput};
use esp_hal::i2c::master::{Config, Error, I2c, Instance, SoftwareTimeout};
use esp_hal::time::Rate;
use g5_protocol::DevMsg;
use static_cell::StaticCell;

use crate::config::{ADDR_MUX, ADDR_PCA9685, I2C_KHZ};
use crate::state;

pub type Bus = Mutex<Cs, I2c<'static, Async>>;

/// Per-transaction software timeout, normal operation.
pub const I2C_TIMEOUT_MS: u64 = 10;

/// Bus config with a given per-transaction timeout. esp-hal's S3 default has no bus timeout:
/// a line stuck low would hang the bus forever.
fn config(timeout_ms: u64) -> Config {
    Config::default()
        .with_frequency(Rate::from_khz(I2C_KHZ))
        .with_software_timeout(SoftwareTimeout::Transaction(
            esp_hal::time::Duration::from_millis(timeout_ms),
        ))
}

/// Change the per-transaction timeout of a whole bus (audit L3: the BMI270 config upload writes
/// 65-byte chunks, ~6 ms each at 100 kHz, close to the normal 10 ms). Set back with
/// `set_timeout_ms(bus, I2C_TIMEOUT_MS)`.
pub async fn set_timeout_ms(bus: &'static Bus, ms: u64) {
    let mut i2c = bus.lock().await;
    if let Err(e) = i2c.apply_config(&config(ms)) {
        log::warn!("i2c timeout {} ms: {:?}", ms, e);
    }
}

pub static BUS0: StaticCell<Bus> = StaticCell::new();
pub static BUS1: StaticCell<Bus> = StaticCell::new();

/// Build one async bus in its StaticCell.
pub fn new_bus(
    cell: &'static StaticCell<Bus>,
    i2c: impl Instance + 'static,
    sda: impl PeripheralInput<'static> + PeripheralOutput<'static>,
    scl: impl PeripheralInput<'static> + PeripheralOutput<'static>,
) -> Option<&'static Bus> {
    match I2c::new(i2c, config(I2C_TIMEOUT_MS)) {
        Ok(i) => Some(cell.init(Mutex::new(i.with_sda(sda).with_scl(scl).into_async()))),
        Err(e) => {
            log::error!("i2c config: {:?}", e);
            None
        }
    }
}

/// Bus 0 boot: deselect all mux channels.
pub async fn init_bus0(bus: &'static Bus) {
    let mut i2c = bus.lock().await;
    let _ = i2c.write_async(ADDR_MUX, &[0x00]).await;
}

/// PCA9685 boot: MODE1 = 0x10 (SLEEP=1, ALLCALL=0), so outputs stay off until the arm driver
/// wakes it. ALLCALL answers 0x70, the mux address: on bus 0 this must run before init_bus0.
pub async fn pca_sleep(bus: &'static Bus, bus_no: u8) {
    let mut i2c = bus.lock().await;
    // The first transaction after I2C setup can report a false ACK: on 2026-11-23 a write to
    // 0x45 (nothing there) came back Ok at boot. Write twice and trust only the second.
    let _ = i2c.write_async(ADDR_PCA9685, &[0x00, 0x10]).await;
    match i2c.write_async(ADDR_PCA9685, &[0x00, 0x10]).await {
        Ok(()) => log::info!("pca9685: asleep, allcall off (bus {})", bus_no),
        Err(_) => log::warn!("pca9685 not answering at 0x40 (bus {})", bus_no),
    }
}

/// One PCA9546 mux channel as an I2C device. Each transaction locks the bus, selects the
/// channel, then runs, so tasks on different channels never interleave.
pub struct MuxDevice {
    bus: &'static Bus,
    mask: u8,
}

impl MuxDevice {
    pub fn new(bus: &'static Bus, ch: u8) -> Self {
        Self { bus, mask: 1 << ch }
    }
}

impl ErrorType for MuxDevice {
    type Error = Error;
}

impl AsyncI2c for MuxDevice {
    async fn transaction(&mut self, address: u8, ops: &mut [Operation<'_>]) -> Result<(), Error> {
        let mut i2c = self.bus.lock().await;
        i2c.write_async(ADDR_MUX, &[self.mask]).await?;
        AsyncI2c::transaction(&mut *i2c, address, ops).await
    }
}

async fn probe(i2c: &mut I2c<'static, Async>, out: &mut heapless::Vec<u8, 16>, skip: &[u8]) {
    for addr in 0x08u8..=0x77 {
        if skip.contains(&addr) {
            continue;
        }
        let mut b = [0u8; 1];
        if i2c.read_async(addr, &mut b).await.is_ok() && out.push(addr).is_err() {
            break;
        }
    }
}

fn report(bus_no: u8, mux_ch: Option<u8>, addrs: heapless::Vec<u8, 16>) {
    let mut line: heapless::String<96> = heapless::String::new();
    use core::fmt::Write;
    let _ = match mux_ch {
        Some(c) => write!(line, "i2c{} mux{}:", bus_no, c),
        None => write!(line, "i2c{}:", bus_no),
    };
    for a in &addrs {
        let _ = write!(line, " {:02x}", a);
    }
    if addrs.is_empty() {
        let _ = line.push_str(" (none)");
    }
    log::info!("{}", line.as_str());
    state::send(DevMsg::I2cScan {
        bus: bus_no,
        mux_ch,
        addrs,
    });
}

/// Scan a bus; with `mux`, also scan behind each of the 4 mux channels.
pub async fn scan(bus: &'static Bus, bus_no: u8, mux: bool) {
    let mut i2c = bus.lock().await;
    if mux {
        // A ToF transaction leaves a mux channel selected; deselect so 0x29 isn't seen upstream.
        let _ = i2c.write_async(ADDR_MUX, &[0x00]).await;
    }
    let mut top = heapless::Vec::new();
    probe(&mut i2c, &mut top, &[]).await;
    let has_mux = mux && top.contains(&ADDR_MUX);
    report(bus_no, None, top.clone());
    if has_mux {
        for ch in 0..4u8 {
            if i2c.write_async(ADDR_MUX, &[1 << ch]).await.is_err() {
                break;
            }
            let mut found = heapless::Vec::new();
            probe(&mut i2c, &mut found, &top).await;
            report(bus_no, Some(ch), found);
        }
        let _ = i2c.write_async(ADDR_MUX, &[0x00]).await;
    }
}

/// Scans both buses at boot (bringup) and whenever the Pi sends HostMsg::I2cScan.
#[embassy_executor::task]
pub async fn scan_task(bus0: Option<&'static Bus>, bus1: Option<&'static Bus>, at_boot: bool) {
    let mut first = at_boot;
    loop {
        if !first {
            state::SCAN_REQ.wait().await;
        }
        first = false;
        match bus0 {
            Some(b) => scan(b, 0, true).await,
            None => log::warn!("i2c0 not set up"),
        }
        match bus1 {
            Some(b) => scan(b, 1, false).await,
            None => log::warn!("i2c1 not set up"),
        }
    }
}
