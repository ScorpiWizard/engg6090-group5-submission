//! Probe build (feature `probe`): find out what is wired to which GPIO, by test, without rewiring.
//! (design notes). Every result goes to the Pi as Log lines (robotd logs them).
//!
//! Resting state of every candidate pin: input with pull-DOWN, so a motor-driver input on an
//! unknown pin stays low (motor off). Pull-ups are applied for microseconds only, except in
//! WatchEdges { pull_up: true } (robot on a stand).
use core::fmt::Write;

use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex as Cs;
use embassy_sync::channel::Channel;
use embassy_time::{Duration, Timer};
use esp_hal::gpio::{
    AnyPin, DriveMode, DriveStrength, Flex, Input, InputConfig, OutputConfig, Pull,
};
use esp_hal::i2c::master::{Config as I2cConfig, I2c, SoftwareTimeout};
use esp_hal::ledc::channel::{self, ChannelIFace};
use esp_hal::ledc::timer::{self, TimerIFace};
use esp_hal::ledc::{LSGlobalClkSource, Ledc, LowSpeed};
use esp_hal::peripherals::{I2C0, LEDC};
use esp_hal::time::{Instant as HwInstant, Rate};
use g5_protocol::{AckResult, ProbeCmd, status};
use heapless::{String, Vec};
use portable_atomic::Ordering;

use crate::state;

/// GPIOs the probe may touch. Left out: 2 (status LED), 19/20 (native USB), 26-37 (flash + octal
/// PSRAM), 40 (PCA9685 /OE per pin-map, held HIGH so servos stay limp), 43/44 (UART0 = Pi link),
/// 48 (on-board WS2812). Strapping pins 0/3/45/46 are safe to read after boot.
pub const CANDIDATES: [u8; 26] = [
    0, 1, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 21, 38, 39, 41, 42, 45, 46, 47,
];
const N: usize = CANDIDATES.len();

static CMDS: Channel<Cs, ProbeCmd, 4> = Channel::new();

/// Queue a probe command from the link (rx task).
pub fn command(cmd: ProbeCmd) -> AckResult {
    if let ProbeCmd::MotorPulse { gpio, .. } = cmd
        && !CANDIDATES.contains(&gpio)
    {
        return AckResult::BadArgument;
    }
    if let ProbeCmd::Mux { sda, scl } = cmd
        && (sda == scl
            || !CANDIDATES.contains(&sda)
            || !CANDIDATES.contains(&scl)
            || NEVER_DRIVE.contains(&sda)
            || NEVER_DRIVE.contains(&scl))
    {
        return AckResult::BadArgument;
    }
    match CMDS.try_send(cmd) {
        Ok(()) => AckResult::Ok,
        Err(_) => AckResult::Refused,
    }
}

fn pin(n: u8) -> AnyPin<'static> {
    // SAFETY: in the probe build no other driver owns the CANDIDATES pins (lib.rs refuses
    // probe together with any pin-owning feature), and each use below is short and sequential.
    unsafe { AnyPin::steal(n) }
}

fn input(n: u8, pull: Pull) -> Input<'static> {
    Input::new(pin(n), InputConfig::default().with_pull(pull))
}

/// Back to the resting state: input, pull-down.
fn rest(n: u8) {
    let _ = input(n, Pull::Down);
}

fn rest_all() {
    for &n in &CANDIDATES {
        rest(n);
    }
}

fn spin_us(us: u64) {
    let t = HwInstant::now();
    while t.elapsed() < esp_hal::time::Duration::from_micros(us) {}
}

/// Log `label` followed by pin numbers, split over several lines if needed.
fn log_list(label: &str, items: &[u8]) {
    let mut line: String<110> = String::new();
    let _ = write!(line, "{}:", label);
    if items.is_empty() {
        let _ = line.push_str(" (none)");
    }
    for &n in items {
        if line.len() > 100 {
            log::info!("{}", line.as_str());
            line.clear();
            let _ = write!(line, "{} (cont):", label);
        }
        let _ = write!(line, " {}", n);
    }
    log::info!("{}", line.as_str());
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Class {
    /// Reads high even with pull-down: pulled up externally or driven (I2C line, encoder, 3V3).
    High,
    /// Reads low even with pull-up: driven low or strong pull-down (GND, driver input with pull-down).
    Low,
    /// Follows our pull: nothing (or only a high-impedance input) connected.
    Float,
    /// High with pull-down but low with pull-up: something toggling, or a fault.
    Odd,
}

fn classify() -> [Class; N] {
    let mut out = [Class::Float; N];
    for (i, &n) in CANDIDATES.iter().enumerate() {
        let d = input(n, Pull::Down);
        spin_us(50);
        let pd = d.is_high();
        let u = input(n, Pull::Up);
        spin_us(50); // pull-up for ~50 us only
        let pu = u.is_high();
        rest(n);
        out[i] = match (pd, pu) {
            (true, true) => Class::High,
            (false, false) => Class::Low,
            (false, true) => Class::Float,
            (true, false) => Class::Odd,
        };
    }
    out
}

fn levels() -> [Class; N] {
    let c = classify();
    let pick = |k: Class| -> Vec<u8, N> {
        CANDIDATES
            .iter()
            .zip(c.iter())
            .filter(|(_, x)| **x == k)
            .map(|(n, _)| *n)
            .collect()
    };
    log::info!("probe levels (pull-down / pull-up test on {} pins)", N);
    log_list("probe high (pulled up / driven high)", &pick(Class::High));
    log_list(
        "probe low (driven low / strong pull-down)",
        &pick(Class::Low),
    );
    log_list("probe float (nothing connected?)", &pick(Class::Float));
    let odd = pick(Class::Odd);
    if !odd.is_empty() {
        log_list("probe odd (toggling?)", &odd);
    }
    c
}

/// Per-transaction limit: a stuck line (held low) fails in 2 ms instead of hanging.
/// (esp-hal's S3 default has the bus timeout disabled and no software timeout.)
fn i2c_cfg() -> I2cConfig {
    I2cConfig::default()
        .with_frequency(Rate::from_khz(100))
        .with_software_timeout(SoftwareTimeout::Transaction(
            esp_hal::time::Duration::from_millis(2),
        ))
}

enum PairResult {
    Found(Vec<u8, 16>),
    /// Every address acked, or transfers kept timing out: not an I2C bus.
    Stuck,
    /// One of the lines is not idle-high with a pull-up: skipped without clocking.
    NotIdle,
}

/// Try I2C on (sda, scl) with async transfers, so the link keeps running.
async fn try_pair(i2c0: &mut I2C0<'static>, sda: u8, scl: u8) -> PairResult {
    // I2C idles high. Check both lines with a pull-up first; never clock a line held low.
    let idle = {
        let a = input(sda, Pull::Up);
        let b = input(scl, Pull::Up);
        spin_us(50);
        a.is_high() && b.is_high()
    };
    rest(sda);
    rest(scl);
    if !idle {
        return PairResult::NotIdle;
    }
    let mut found: Vec<u8, 16> = Vec::new();
    let (mut acks, mut hard_errors) = (0u32, 0u32);
    {
        let Ok(bus) = I2c::new(i2c0.reborrow(), i2c_cfg()) else {
            return PairResult::Stuck;
        };
        let mut bus = bus.with_sda(pin(sda)).with_scl(pin(scl)).into_async();
        let mut b = [0u8; 1];
        for addr in 0x08u8..=0x77 {
            match bus.read_async(addr, &mut b).await {
                Ok(()) => {
                    acks += 1;
                    let _ = found.push(addr);
                }
                Err(esp_hal::i2c::master::Error::AcknowledgeCheckFailed(_)) => {}
                Err(_) => hard_errors += 1, // timeout, arbitration lost: line fights us
            }
            if hard_errors >= 3 || acks > 16 {
                break;
            }
        }
    }
    rest(sda);
    rest(scl);
    if hard_errors >= 3 || acks > 16 {
        PairResult::Stuck
    } else {
        PairResult::Found(found)
    }
}

async fn i2c_pairs(i2c0: &mut I2C0<'static>, all: bool) {
    let c = classify();
    // Low pins can never be an idle I2C line, so they are always left out.
    let pins: Vec<u8, N> = CANDIDATES
        .iter()
        .zip(c.iter())
        .filter(|(_, k)| {
            if all {
                **k != Class::Low
            } else {
                **k == Class::High
            }
        })
        .map(|(n, _)| *n)
        .collect();
    log_list(
        if all {
            "probe i2c pairs over all non-low pins"
        } else {
            "probe i2c pairs over high pins"
        },
        &pins,
    );
    let total = pins.len() * pins.len().saturating_sub(1);
    let (mut tried, mut hits, mut stuck, mut not_idle) = (0u32, 0u32, 0u32, 0u32);
    for &sda in &pins {
        for &scl in &pins {
            if sda == scl {
                continue;
            }
            if !CMDS.is_empty() {
                log::warn!("probe i2c pairs: stopped early for a new command");
                return;
            }
            tried += 1;
            match try_pair(i2c0, sda, scl).await {
                PairResult::Found(found) if !found.is_empty() => {
                    hits += 1;
                    let mut line: String<110> = String::new();
                    let _ = write!(line, "probe i2c sda={} scl={}:", sda, scl);
                    for a in &found {
                        let _ = write!(line, " {:02x}", a);
                    }
                    log::info!("{}", line.as_str());
                    if found.contains(&MUX_ADDR) {
                        mux_scan(i2c0, sda, scl).await;
                    }
                }
                PairResult::Found(_) => {}
                PairResult::Stuck => stuck += 1,
                PairResult::NotIdle => not_idle += 1,
            }
            if tried.is_multiple_of(50) {
                log::info!(
                    "probe i2c pairs: {}/{} tried, {} with devices",
                    tried,
                    total,
                    hits
                );
            }
            Timer::after(Duration::from_millis(1)).await;
        }
    }
    log::info!(
        "probe i2c pairs: tried {}, {} with devices, {} stuck, {} not idle-high",
        tried,
        hits,
        stuck,
        not_idle
    );
}

const MUX_ADDR: u8 = 0x70;

/// See ProbeCmd::Mux. Logs "probe mux ch N: <addrs>" per channel (0x70 itself left out).
async fn mux_scan(i2c0: &mut I2C0<'static>, sda: u8, scl: u8) {
    let idle = {
        let a = input(sda, Pull::Up);
        let b = input(scl, Pull::Up);
        spin_us(50);
        a.is_high() && b.is_high()
    };
    rest(sda);
    rest(scl);
    if !idle {
        log::warn!(
            "probe mux sda={} scl={}: lines not idle-high, skipped",
            sda,
            scl
        );
        return;
    }
    {
        let Ok(bus) = I2c::new(i2c0.reborrow(), i2c_cfg()) else {
            log::warn!("probe mux: i2c config refused");
            return;
        };
        let mut bus = bus.with_sda(pin(sda)).with_scl(pin(scl)).into_async();
        // PCA9685 write-probe (2026-11-23): the scans use reads; also try writes at 3 speeds.
        // First a throwaway transaction (the first one after setup can false-ACK).
        let _ = bus.write_async(0x45u8, &[0x00]).await;
        for khz in [100u32, 50, 10] {
            let cfg = I2cConfig::default()
                .with_frequency(Rate::from_khz(khz))
                .with_software_timeout(SoftwareTimeout::Transaction(
                    esp_hal::time::Duration::from_millis(50),
                ));
            if bus.apply_config(&cfg).is_err() {
                log::warn!("probe pca {} kHz: config refused", khz);
                continue;
            }
            let mut acks: String<110> = String::new();
            for addr in 0x01u8..=0x7f {
                if bus.write_async(addr, &[0x00]).await.is_ok() {
                    let _ = write!(acks, " {:02x}", addr);
                }
            }
            let w = bus.write_async(0x40u8, &[0x00]).await;
            let mut m = [0u8; 1];
            let r = bus.write_read_async(0x40u8, &[0x00], &mut m).await;
            log::info!("probe pca sda={} scl={} {} kHz: write-acks{} | 40 ptr-write {:?} MODE1 read {:?}={:02x}", sda, scl, khz, acks.as_str(), w, r, m[0]);
        }
        let _ = bus.apply_config(&i2c_cfg());
        let _ = bus.write_async(MUX_ADDR, &[0x00]).await;
        // Chip IDs at 0x68 with no channel selected (it sits on the main bus).
        let mut id = [0u8; 1];
        let r00 = bus
            .write_read_async(0x68, &[0x00], &mut id)
            .await
            .map(|_| id[0]);
        let r75 = bus
            .write_read_async(0x68, &[0x75], &mut id)
            .await
            .map(|_| id[0]);
        match (r00, r75) {
            (Err(_), Err(_)) => log::info!("probe mux: no device at 68"),
            (a, b) => log::info!(
                "probe mux: 68 reg00={:02x} (BMI270=24) reg75={:02x} (MPU-6050=68)",
                a.unwrap_or(0xff),
                b.unwrap_or(0xff)
            ),
        }
        for ch in 0u8..4 {
            let mask = 1u8 << ch;
            if bus.write_async(MUX_ADDR, &[mask]).await.is_err() {
                log::warn!("probe mux ch {}: select failed (no PCA9546 at 70?)", ch);
                continue;
            }
            let mut rb = [0u8; 1];
            let ctl = bus.read_async(MUX_ADDR, &mut rb).await.map(|_| rb[0]);
            let mut line: String<110> = String::new();
            let _ = write!(line, "probe mux ch {}:", ch);
            let (mut n, mut hard, mut has29) = (0u32, 0u32, false);
            let mut b = [0u8; 1];
            for addr in 0x08u8..=0x77 {
                if addr == MUX_ADDR {
                    continue;
                }
                match bus.read_async(addr, &mut b).await {
                    Ok(()) => {
                        n += 1;
                        has29 |= addr == 0x29;
                        let _ = write!(line, " {:02x}", addr);
                    }
                    Err(esp_hal::i2c::master::Error::AcknowledgeCheckFailed(_)) => {}
                    Err(_) => hard += 1,
                }
                if hard >= 3 || n > 16 {
                    let _ = write!(line, " (stuck)");
                    break;
                }
            }
            if n == 0 {
                let _ = write!(line, " none");
            }
            match ctl {
                Ok(v) => {
                    let _ = write!(line, " [ctl={:02x}]", v);
                }
                Err(_) => {
                    let _ = write!(line, " [ctl read failed]");
                }
            }
            log::info!("{}", line.as_str());
            if has29 {
                // 0x29 is both the TCS34725 and the VL53L4CD: tell them apart by ID register.
                // TCS: command byte 0x80|0x12 -> 0x44 (TCS34725) / 0x4d (TCS34727) / 0x10 (accepted by
                // Adafruit's drivers and by colour.rs::id_ok).
                // VL53L4CD: 16-bit index 0x010f -> eb aa.
                let mut one = [0u8; 1];
                let tcs = bus.write_read_async(0x29, &[0x92], &mut one).await.map(|_| one[0]);
                let mut two = [0u8; 2];
                let vl = bus.write_read_async(0x29, &[0x01, 0x0f], &mut two).await.map(|_| two);
                let kind = match (tcs, vl) {
                    (_, Ok([0xeb, 0xaa])) => "VL53L4CD ToF",
                    (Ok(0x44 | 0x4d | 0x10), _) => "TCS3472x colour",
                    _ => "unknown",
                };
                log::info!(
                    "probe mux ch {}: 29 = {} (tcs id {:02x}, vl id {:02x}{:02x})",
                    ch,
                    kind,
                    tcs.unwrap_or(0xff),
                    vl.map(|v| v[0]).unwrap_or(0xff),
                    vl.map(|v| v[1]).unwrap_or(0xff)
                );
            }
            Timer::after(Duration::from_millis(1)).await;
        }
        let ok = bus.write_async(MUX_ADDR, &[0x00]).await.is_ok();
        log::info!(
            "probe mux sda={} scl={}: done, deselect {}",
            sda,
            scl,
            if ok { "ok" } else { "FAILED" }
        );
    }
    rest(sda);
    rest(scl);
}

/// Pins that must never be driven by the probe: the motor-driver inputs from pins.rs.
const NEVER_DRIVE: [u8; 4] = crate::config::pins::PANIC_LOW_GPIOS;

/// See ProbeCmd::LowTest.
async fn low_test() {
    let c = classify();
    let lows: Vec<u8, N> = CANDIDATES
        .iter()
        .zip(c.iter())
        .filter(|(n, k)| **k == Class::Low && !NEVER_DRIVE.contains(n))
        .map(|(n, _)| *n)
        .collect();
    log_list("probe lowtest on (low pins, motor pins skipped)", &lows);
    let others: Vec<u8, N> = CANDIDATES
        .iter()
        .copied()
        .filter(|n| !NEVER_DRIVE.contains(n))
        .collect();
    for &n in &lows {
        // Levels of the other pins with pull-up, before.
        let before: Vec<bool, N> = others
            .iter()
            .map(|&o| {
                if o == n {
                    return false;
                }
                let i = input(o, Pull::Up);
                spin_us(30);
                let v = i.is_high();
                rest(o);
                v
            })
            .collect();
        let (back, flipped) = {
            let mut f = Flex::new(pin(n));
            f.apply_output_config(
                &OutputConfig::default().with_drive_strength(DriveStrength::_5mA),
            );
            f.set_input_enable(true);
            f.set_high();
            f.set_output_enable(true);
            spin_us(200);
            let back = f.is_high();
            let mut flipped: Vec<u8, N> = Vec::new();
            for (k, &o) in others.iter().enumerate() {
                if o == n || before[k] {
                    continue;
                }
                let i = input(o, Pull::Up);
                spin_us(30);
                if i.is_high() {
                    let _ = flipped.push(o);
                }
                rest(o);
            }
            f.set_low();
            f.set_output_enable(false);
            (back, flipped)
        };
        rest(n);
        let mut line: String<110> = String::new();
        let _ = write!(
            line,
            "probe lowtest {}: {}",
            n,
            if back {
                "WEAK low (pull-down or unpowered chip)"
            } else {
                "HARD low (GND / driven)"
            }
        );
        if !flipped.is_empty() {
            let _ = line.push_str("; back-powers:");
            for &o in &flipped {
                let _ = write!(line, " {}", o);
            }
        }
        log::info!("{}", line.as_str());
        Timer::after(Duration::from_millis(2)).await;
    }
}

/// Count level changes on `pins` for `ms`, sampling in 4 ms busy bursts with 1 ms yields.
async fn count_edges(pins: &[u8], pull: Pull, ms: u32, counts: &mut [u32; N]) {
    let inputs: Vec<(usize, Input<'static>), N> = pins
        .iter()
        .map(|&n| {
            (
                CANDIDATES.iter().position(|&c| c == n).unwrap_or(0),
                input(n, pull),
            )
        })
        .collect();
    let mut last: Vec<bool, N> = inputs.iter().map(|(_, i)| i.is_high()).collect();
    let end = HwInstant::now() + esp_hal::time::Duration::from_millis(ms as u64);
    while HwInstant::now() < end {
        let burst = HwInstant::now();
        while burst.elapsed() < esp_hal::time::Duration::from_millis(4) {
            for (k, (idx, inp)) in inputs.iter().enumerate() {
                let v = inp.is_high();
                if v != last[k] {
                    last[k] = v;
                    counts[*idx] += 1;
                }
            }
        }
        Timer::after(Duration::from_millis(1)).await;
    }
    drop(inputs);
    for &n in pins {
        rest(n);
    }
}

fn report_edges(label: &str, counts: &[u32; N]) -> bool {
    let mut line: String<110> = String::new();
    let _ = write!(line, "{}:", label);
    let mut any = false;
    for (i, &c) in counts.iter().enumerate() {
        if c == 0 {
            continue;
        }
        any = true;
        if line.len() > 98 {
            log::info!("{}", line.as_str());
            line.clear();
            let _ = write!(line, "{} (cont):", label);
        }
        let _ = write!(line, " {}:{}", CANDIDATES[i], c);
    }
    if any {
        log::info!("{}", line.as_str());
    }
    any
}

async fn watch(ms: u16, pull_up: bool, quiet: bool) {
    let pins: Vec<u8, N> = if pull_up {
        // Never pull up a pin that is driven low (could be a driver output fighting us).
        let c = classify();
        CANDIDATES
            .iter()
            .zip(c.iter())
            .filter(|(_, k)| **k != Class::Low)
            .map(|(n, _)| *n)
            .collect()
    } else {
        CANDIDATES.iter().copied().collect()
    };
    let mut counts = [0u32; N];
    count_edges(
        &pins,
        if pull_up { Pull::Up } else { Pull::Down },
        ms as u32,
        &mut counts,
    )
    .await;
    let mut label: String<40> = String::new();
    let _ = write!(label, "probe edges {} ms (pin:count)", ms);
    if !report_edges(label.as_str(), &counts) && !quiet {
        log::info!("{}: none", label.as_str());
    }
}

async fn motor_pulse(ledc: &mut LEDC<'static>, gpio: u8, duty_pct: u8, ms: u16) {
    if !state::status_has(status::LINK_UP) {
        log::warn!("probe motor pulse refused: no Hello yet");
        return;
    }
    let duty = duty_pct.min(40);
    let ms = ms.clamp(20, 500);
    let epoch = state::STOP_EPOCH.load(Ordering::SeqCst);
    log::warn!(
        "probe motor pulse: gpio {} at {}% for {} ms",
        gpio,
        duty,
        ms
    );
    let others: Vec<u8, N> = CANDIDATES.iter().copied().filter(|&n| n != gpio).collect();
    let mut counts = [0u32; N];
    {
        let mut l = Ledc::new(ledc.reborrow());
        l.set_global_slow_clock(LSGlobalClkSource::APBClk);
        let mut t = l.timer::<LowSpeed>(timer::Number::Timer0);
        if t.configure(timer::config::Config {
            duty: timer::config::Duty::Duty10Bit,
            clock_source: timer::LSClockSource::APBClk,
            frequency: Rate::from_khz(20),
        })
        .is_err()
        {
            log::error!("probe motor pulse: ledc timer");
            return;
        }
        let mut ch = l.channel(channel::Number::Channel0, pin(gpio));
        if ch
            .configure(channel::config::Config {
                timer: &t,
                duty_pct: 0,
                drive_mode: DriveMode::PushPull,
            })
            .is_err()
        {
            log::error!("probe motor pulse: ledc channel");
            return;
        }
        let _ = ch.set_duty(duty);
        // Count edges on every other pin in 20 ms slices, stopping at once on Stop / watchdog.
        let mut left = ms as u32;
        while left > 0 && state::STOP_EPOCH.load(Ordering::SeqCst) == epoch {
            let slice = left.min(20);
            count_edges(&others, Pull::Down, slice, &mut counts).await;
            left -= slice;
        }
        let _ = ch.set_duty(0);
    }
    rest(gpio);
    if state::STOP_EPOCH.load(Ordering::SeqCst) != epoch {
        log::warn!("probe motor pulse: stopped early");
    }
    let mut label: String<48> = String::new();
    let _ = write!(label, "probe edges during gpio {} pulse", gpio);
    if !report_edges(label.as_str(), &counts) {
        log::info!("{}: none", label.as_str());
    }
}

/// Boot: levels + I2C pairs over high pins, then watch for wheel-turn edges in 2 s windows
/// (reports only when something moved) until a command arrives.
#[embassy_executor::task]
pub async fn task(mut i2c0: I2C0<'static>, mut ledc: LEDC<'static>) {
    rest_all();
    Timer::after(Duration::from_millis(500)).await; // let robotd connect and Hello
    levels();
    low_test().await;
    i2c_pairs(&mut i2c0, false).await;
    log::info!("probe ready: turn a wheel by hand to find encoder pins");
    let mut idle_windows = 0u32;
    loop {
        if let Ok(cmd) = CMDS.try_receive() {
            match cmd {
                ProbeCmd::Levels => {
                    levels();
                }
                ProbeCmd::LowTest => low_test().await,
                ProbeCmd::I2cPairs { all } => i2c_pairs(&mut i2c0, all).await,
                ProbeCmd::Mux { sda, scl } => mux_scan(&mut i2c0, sda, scl).await,
                ProbeCmd::WatchEdges { ms, pull_up } => {
                    watch(ms.clamp(100, 60_000), pull_up, false).await
                }
                ProbeCmd::MotorPulse { gpio, duty_pct, ms } => {
                    motor_pulse(&mut ledc, gpio, duty_pct, ms).await
                }
            }
            continue;
        }
        watch(2000, false, true).await;
        idle_windows += 1;
        if idle_windows.is_multiple_of(15) {
            log::info!("probe idle: watching {} pins for edges", N);
        }
    }
}
