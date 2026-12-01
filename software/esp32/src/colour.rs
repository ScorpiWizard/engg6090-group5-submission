//! TCS34725 colour sensor (ams TCS3472 family, I2C 0x29): small direct register driver over the
//! esp-hal async I2C (crate tcs3472 dropped 2026-11-24: no STATUS+data block read, no ID check).
//! Writes Telemetry.colour = raw 16-bit counts; None = sensor missing or read failed.
//!
//! Where (rule 8, the team 2026-11-24 ~14:00): searched at boot and on every retry
//! in config::COLOUR_SEARCH order: bus 0 behind each PCA9546 channel that TOF_MUX_CH leaves free
//! (now 2, the mux board's free port), then bus 1 alone (i2c1_pins!, normally empty: a miss there
//! is a quiet NACK). Before the mux channels it looks upstream of the mux (all channels off): a
//! TCS there is on the passive Qwiic hub, shares 0x29 with the three ToFs, is never used and is
//! reported as Fault ColourInit detail [`FAULT_BUS0_CLASH`] with a plain log line.
//! A device counts only if its ID register (0x12) reads 0x44, 0x4D or 0x10 ([`id_ok`]).
//! All Fault detail values: (design notes).
//! Settings: config::COLOUR_CYCLES (21 x 2.4 ms = 50.4 ms), COLOUR_GAIN_X (4x), contract rule 2.
//! Board lamp: config::COLOUR_LAMP_OFF holds INT low (AIEN, APERS 0, interrupt cleared once at
//! setup, never again) for a jumper INT -> LED; re-applied at every (re)start.
//! Reads: timed, the next read READ_US (one cycle + 3 ms) after the previous one actually
//! happened, so no two reads see the same cycle. Each read = one mux select (bus 0) + one 9-byte
//! block read (STATUS + C,R,G,B) in one short bus lock. The block read is not atomic across the
//! four channels: about 1 read in 70 can mix two adjacent cycles (the Pi's 3-of-5 vote absorbs
//! it). AINT cannot mark new samples: with the lamp off it stays set on purpose. Published only
//! when STATUS.AVALID is set; with the lamp off, not the first valid sample after a (re)start
//! (taken with the lamp still on: INT only goes low at the end of cycle 1).
//! Missing or failed: Telemetry.colour = None, Fault ColourInit every COLOUR_RETRY_S (as tof.rs
//! does, 0.2 msg/s), log only when the outcome changes. Never holds a bus lock across a wait.
//! Register facts: ams TCS3472 datasheet v1-03 Figs 24-35 (https://cdn-shop.adafruit.com/datasheets/TCS34725.pdf),
//! ID 0x10 from Adafruit_TCS34725 1.4.4 init(). Not run on hardware yet (2026-11-24).
use embassy_time::{Duration, Instant, Timer};
use esp_hal::i2c::master::Error;
use g5_protocol::{DevMsg, FaultCode, Rgbc};

use crate::config::{
    ADDR_MUX, ADDR_TCS34725, COLOUR_CYCLES, COLOUR_GAIN_X, COLOUR_LAMP_OFF, COLOUR_RETRY_S,
    COLOUR_SEARCH, ColourSpot, TOF_MUX_CH,
};
use crate::i2c_bus::Bus;
use crate::state;

// ---- Fault ColourInit detail values (keep (design notes) in sync) ----
/// No TCS3472x answers at any place in COLOUR_SEARCH.
pub const FAULT_NOT_FOUND: u16 = 0;
/// A TCS3472x answers on bus 0 with every mux channel off: it is plugged into the passive Qwiic
/// hub, upstream of the mux, on the ToFs' address 0x29. Cannot be fixed in software; not used.
pub const FAULT_BUS0_CLASH: u16 = 1;
/// Found, but a register write failed or ATIME/CONTROL read back wrong.
pub const FAULT_SETUP: u16 = 2;
/// Something answers at 0x29 at a searched place, but its ID is not a TCS3472x (logged).
pub const FAULT_WRONG_ID: u16 = 3;
/// Set up, but no cycle completed (STATUS.AVALID stayed 0) within ~4 cycles.
pub const FAULT_NO_DATA: u16 = 4;

// ---- Registers (datasheet Figs 24-35) ----
/// Command byte: bit 7 set; | AUTO_INC for block reads (TYPE = 01).
const CMD: u8 = 0x80;
const AUTO_INC: u8 = 0x20;
const REG_ENABLE: u8 = 0x00;
const REG_ATIME: u8 = 0x01;
const REG_PERS: u8 = 0x0C;
const REG_CONTROL: u8 = 0x0F;
const REG_ID: u8 = 0x12;
/// STATUS, then CDATAL..BDATAH (0x14..0x1B): one 9-byte auto-increment read.
const REG_STATUS: u8 = 0x13;
const EN_PON: u8 = 0x01;
const EN_AEN: u8 = 0x02;
const EN_AIEN: u8 = 0x10;
const ST_AVALID: u8 = 0x01;
const ST_AINT: u8 = 0x10;
/// Special function "clear RGBC interrupt" (0x80 | TYPE 11 | 00110).
const CLEAR_INT: u8 = 0xE6;

/// ATIME = 256 - cycles (datasheet Fig 27).
const ATIME: u8 = {
    assert!(
        matches!(COLOUR_CYCLES, 1..=256),
        "COLOUR_CYCLES must be 1..=256"
    );
    (256 - COLOUR_CYCLES) as u8
};
/// CONTROL.AGAIN code (datasheet Fig 31).
const AGAIN: u8 = match COLOUR_GAIN_X {
    1 => 0,
    4 => 1,
    16 => 2,
    60 => 3,
    _ => panic!("COLOUR_GAIN_X must be 1, 4, 16 or 60"),
};
/// Final ENABLE: PON + AEN, plus AIEN when the lamp is held off through INT.
const ENABLE_RUN: u8 = if COLOUR_LAMP_OFF {
    EN_PON | EN_AEN | EN_AIEN
} else {
    EN_PON | EN_AEN
};

// ---- Timing ----
/// One integration, us (2.4 ms per cycle).
const INTEG_US: u64 = COLOUR_CYCLES as u64 * 2_400;
/// Datasheet: wait >= 2.4 ms after PON before AEN. 3 ms as Adafruit does.
const PON_WAIT: Duration = Duration::from_millis(3);
/// First read: 2.4 ms RGBC init + one integration, plus 3 ms (same margin as READ_US).
const FIRST_US: u64 = 2_400 + INTEG_US + 3_000;
/// Read period: one full cycle (integration + 2.4 ms RGBC init) + 3 ms (team 2026-11-24).
/// 21 cycles -> 55.8 ms, ~17.9 samples/s. Longer than a cycle, so each read lands in a new cycle
/// and no sample is published twice; a skipped cycle now and then is fine. Assumes the chip's
/// oscillator is within ~5 % (tolerance not in the facts we have).
pub const READ_US: u64 = INTEG_US + 2_400 + 3_000;
/// AVALID still 0 this long after start: give up (FAULT_NO_DATA).
const NO_DATA_US: u64 = 4 * READ_US;

/// Accepted ID register values: 0x44 = TCS34725/1, 0x4D = TCS34727/3 (datasheet Fig 33),
/// 0x10 = also accepted by Adafruit_TCS34725 1.4.4 and its CircuitPython driver (no reason given).
pub const fn id_ok(id: u8) -> bool {
    matches!(id, 0x44 | 0x4D | 0x10)
}

/// True for a PCA9546 channel (0..=3) that no ToF uses (TOF_MUX_CH).
pub const fn mux_free(ch: u8) -> bool {
    let mut i = 0;
    while i < TOF_MUX_CH.len() {
        if TOF_MUX_CH[i] == ch {
            return false;
        }
        i += 1;
    }
    ch < 4
}

/// STATUS.AVALID: at least one cycle finished since the ADC was enabled.
pub const fn valid(status: u8) -> bool {
    status & ST_AVALID != 0
}

/// Counts from the 9-byte block STATUS, C, R, G, B (16 bit little endian).
pub fn decode(b: &[u8; 9]) -> Rgbc {
    let w = |i: usize| u16::from_le_bytes([b[i], b[i + 1]]);
    Rgbc {
        c: w(1),
        r: w(3),
        g: w(5),
        b: w(7),
    }
}

/// Where a sensor was found.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Place {
    Bus1,
    Mux(u8),
}

/// The sensor at one place. `mux`: PCA9546 control byte written first in the same bus lock
/// (bus 0), so a channel another task selected in between never matters.
#[derive(Clone, Copy)]
struct Tcs {
    bus: &'static Bus,
    mux: Option<u8>,
}

impl Tcs {
    async fn write(&self, bytes: &[u8]) -> Result<(), Error> {
        let mut i2c = self.bus.lock().await;
        if let Some(m) = self.mux {
            i2c.write_async(ADDR_MUX, &[m]).await?;
        }
        i2c.write_async(ADDR_TCS34725, bytes).await
    }

    async fn read(&self, reg: u8, buf: &mut [u8]) -> Result<(), Error> {
        let cmd = if buf.len() > 1 {
            CMD | AUTO_INC | reg
        } else {
            CMD | reg
        };
        let mut i2c = self.bus.lock().await;
        if let Some(m) = self.mux {
            i2c.write_async(ADDR_MUX, &[m]).await?;
        }
        i2c.write_read_async(ADDR_TCS34725, &[cmd], buf).await
    }

    async fn reg(&self, reg: u8) -> Result<u8, Error> {
        let mut b = [0u8; 1];
        self.read(reg, &mut b).await.map(|_| b[0])
    }
}

/// True when a TCS3472x answers on bus 0 with every mux channel off (Qwiic hub = clash with the
/// ToFs). Two ID reads must both match, so one corrupted byte cannot raise the alarm. An attempt
/// whose mux deselect write fails is skipped (a ToF channel may still be selected).
async fn upstream_on_bus0(bus: &'static Bus) -> bool {
    let mut hits = 0;
    for _ in 0..2 {
        let mut id = [0u8; 1];
        let mut i2c = bus.lock().await;
        if i2c.write_async(ADDR_MUX, &[0x00]).await.is_err() {
            continue;
        }
        if i2c
            .write_read_async(ADDR_TCS34725, &[CMD | REG_ID], &mut id)
            .await
            .is_ok()
            && id_ok(id[0])
        {
            hits += 1;
        }
    }
    hits == 2
}

/// Look in COLOUR_SEARCH order. Ok = (sensor, place, id); Err = (Fault detail, odd id or 0).
async fn search(
    bus0: Option<&'static Bus>,
    bus1: Option<&'static Bus>,
) -> Result<(Tcs, Place, u8), (u16, u8)> {
    let mut wrong: Option<u8> = None;
    for spot in COLOUR_SEARCH {
        match spot {
            ColourSpot::Bus0FreeMux => {
                let Some(bus) = bus0 else { continue };
                // Upstream first: a TCS there also shows behind every channel.
                if upstream_on_bus0(bus).await {
                    return Err((FAULT_BUS0_CLASH, 0));
                }
                for ch in 0..4u8 {
                    if !mux_free(ch) {
                        continue;
                    }
                    let t = Tcs {
                        bus,
                        mux: Some(1 << ch),
                    };
                    match t.reg(REG_ID).await {
                        Ok(id) if id_ok(id) => return Ok((t, Place::Mux(ch), id)),
                        Ok(id) => wrong = Some(id),
                        Err(_) => {}
                    }
                }
            }
            ColourSpot::Bus1 => {
                let Some(bus) = bus1 else { continue };
                let t = Tcs { bus, mux: None };
                // Nothing there is the normal case: a NACK, no log.
                match t.reg(REG_ID).await {
                    Ok(id) if id_ok(id) => return Ok((t, Place::Bus1, id)),
                    Ok(id) => wrong = Some(id),
                    Err(_) => {}
                }
            }
        }
    }
    match wrong {
        Some(id) => Err((FAULT_WRONG_ID, id)),
        None => Err((FAULT_NOT_FOUND, 0)),
    }
}

/// Configure and start cycling. Short transactions; the PON wait holds no lock.
async fn setup(t: &Tcs) -> Result<(), ()> {
    // ENABLE = 0 first: stops a cycle an earlier start left running, so new settings apply cleanly.
    // PERS = 0 (APERS "every cycle"): with AIEN, INT goes low at the end of the first cycle.
    for w in [
        [CMD | REG_ENABLE, 0],
        [CMD | REG_ATIME, ATIME],
        [CMD | REG_CONTROL, AGAIN],
        [CMD | REG_PERS, 0],
        [CMD | REG_ENABLE, EN_PON],
    ] {
        t.write(&w).await.map_err(|_| ())?;
    }
    Timer::after(PON_WAIT).await;
    let atime = t.reg(REG_ATIME).await.map_err(|_| ())?;
    let control = t.reg(REG_CONTROL).await.map_err(|_| ())?;
    if atime != ATIME || control & 0x03 != AGAIN {
        log::warn!(
            "colour: read back ATIME {:#04x} CONTROL {:#04x}, wrote {:#04x} {:#04x}",
            atime,
            control,
            ATIME,
            AGAIN
        );
        return Err(());
    }
    // Clear the interrupt once here and never again: lamp off -> AINT latches at the end of the
    // first cycle and holds INT low from then on; lamp on (no AIEN) -> INT stays released.
    t.write(&[CLEAR_INT]).await.map_err(|_| ())?;
    t.write(&[CMD | REG_ENABLE, ENABLE_RUN])
        .await
        .map_err(|_| ())
}

/// Why the read loop stopped.
enum Stop {
    /// Bus error: search again after one cycle.
    Lost,
    /// AVALID never set: Fault FAULT_NO_DATA, retry later.
    NoData,
}

/// Read loop: each read READ_US after the previous read actually finished (a read delayed by bus
/// contention never pulls the next one into the same cycle). `int_warned`: the lamp-off INT
/// check below logs once per boot.
async fn run(t: &Tcs, int_warned: &mut bool) -> Stop {
    let start = Instant::now();
    let mut wait = FIRST_US;
    let mut first = true;
    loop {
        Timer::after(Duration::from_micros(wait)).await;
        let mut b = [0u8; 9];
        if t.read(REG_STATUS, &mut b).await.is_err() {
            return Stop::Lost;
        }
        let now = Instant::now();
        wait = READ_US;
        if !valid(b[0]) {
            if (now - start).as_micros() > NO_DATA_US {
                return Stop::NoData;
            }
            continue;
        }
        if first && COLOUR_LAMP_OFF {
            // Cycle 1 ran with the lamp on (INT goes low only at its end): check, don't publish.
            first = false;
            if b[0] & ST_AINT == 0 && !*int_warned {
                log::warn!(
                    "colour: STATUS.AINT not set after a cycle: INT not held low, lamp stays on"
                );
                *int_warned = true;
            }
            continue;
        }
        first = false;
        state::telemetry(|tl| tl.colour = Some(decode(&b)));
    }
}

fn log_fault(detail: u16, odd_id: u8) {
    match detail {
        FAULT_BUS0_CLASH => log::error!(
            "colour: sensor is plugged into the Qwiic hub, not the mux board. It shares address \
             0x29 with the 3 ToFs: colour NOT used, ToF readings broken. Move its plug to the free \
             port on the PCA9546 mux board"
        ),
        FAULT_WRONG_ID => log::warn!(
            "colour: device at 0x29 has ID {:#04x}, not a TCS3472x; retry every {} s",
            odd_id,
            COLOUR_RETRY_S
        ),
        FAULT_SETUP => log::warn!(
            "colour: found, setup failed; retry every {} s",
            COLOUR_RETRY_S
        ),
        FAULT_NO_DATA => log::warn!(
            "colour: no result after setup; retry every {} s",
            COLOUR_RETRY_S
        ),
        _ => log::warn!(
            "colour: no TCS34725 on a free mux channel or bus 1; retry every {} s",
            COLOUR_RETRY_S
        ),
    }
}

/// Colour task. `bus1_pins` = (sda, scl) GPIO numbers of bus 1, for the log only.
#[embassy_executor::task]
pub async fn task(bus0: Option<&'static Bus>, bus1: Option<&'static Bus>, bus1_pins: (u8, u8)) {
    let mut last_fault: Option<u16> = None;
    let mut last_up: Option<Place> = None;
    let mut losses: u32 = 0;
    let mut int_warned = false;
    loop {
        let (detail, odd_id) = match search(bus0, bus1).await {
            Ok((t, place, id)) => {
                if setup(&t).await.is_ok() {
                    if last_up != Some(place) || last_fault.is_some() {
                        match place {
                            Place::Mux(ch) => log::info!(
                                "colour: TCS3472x id {:#04x} on bus 0 mux ch {}, {} cycles, gain {}x, lamp {}",
                                id,
                                ch,
                                COLOUR_CYCLES,
                                COLOUR_GAIN_X,
                                if COLOUR_LAMP_OFF { "off via INT" } else { "on" }
                            ),
                            Place::Bus1 => log::info!(
                                "colour: TCS3472x id {:#04x} on bus 1 (GPIO{}/{}), {} cycles, gain {}x, lamp {}",
                                id,
                                bus1_pins.0,
                                bus1_pins.1,
                                COLOUR_CYCLES,
                                COLOUR_GAIN_X,
                                if COLOUR_LAMP_OFF { "off via INT" } else { "on" }
                            ),
                        }
                    }
                    last_up = Some(place);
                    last_fault = None;
                    let stop = run(&t, &mut int_warned).await;
                    state::telemetry(|tl| tl.colour = None);
                    match stop {
                        Stop::Lost => {
                            losses = losses.wrapping_add(1);
                            if losses.is_power_of_two() {
                                log::warn!(
                                    "colour: read failed ({} times so far), searching again",
                                    losses
                                );
                            }
                            // One cycle's pause, so a loose contact cannot spin this loop.
                            Timer::after(Duration::from_micros(READ_US)).await;
                            continue;
                        }
                        Stop::NoData => (FAULT_NO_DATA, 0),
                    }
                } else {
                    (FAULT_SETUP, 0)
                }
            }
            Err(e) => e,
        };
        state::telemetry(|tl| tl.colour = None);
        state::send(DevMsg::Fault {
            code: FaultCode::ColourInit,
            detail,
        });
        if last_fault != Some(detail) {
            log_fault(detail, odd_id);
            last_fault = Some(detail);
        }
        Timer::after(Duration::from_secs(COLOUR_RETRY_S)).await;
    }
}
