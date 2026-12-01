//! Quadrature encoders on PCNT units 0 (left) and 1 (right), x4 decoding.
//! The 16-bit hardware counter is polled every ENC_POLL_MS and accumulated into i32.
//! Counts are RAW (PCNT direction, no sign flip): g5-motion applies drive.encoder_sign_* (one
//! place, INTERFACES v1). Telemetry.enc shows them raw too unless g5-motion overwrites it.
use embassy_time::{Duration, Timer};
use esp_hal::gpio::{Input, InputConfig, InputPin, Pull};
use esp_hal::pcnt::Pcnt;
use esp_hal::pcnt::channel::{CtrlMode, EdgeMode};
use esp_hal::pcnt::unit::Unit;
use esp_hal::peripherals::PCNT;

use portable_atomic::{AtomicI32, Ordering};

use crate::config::{ENC_FILTER_CYCLES, ENC_POLL_MS};
use crate::state;

/// Raw accumulated counts [left, right] since boot (encoder task writes, control task reads).
/// NOT zeroed by ResetEncoders, so g5-motion's odometry never sees a jump.
static RAW: [AtomicI32; 2] = [AtomicI32::new(0), AtomicI32::new(0)];

/// Raw accumulated counts [left, right] since boot (continuous; ResetEncoders only zeroes
/// Telemetry.enc).
pub fn raw() -> [i32; 2] {
    [RAW[0].load(Ordering::Relaxed), RAW[1].load(Ordering::Relaxed)]
}

const LIMIT: i16 = 30_000;

pub struct Encoders {
    left: Unit<'static, 0>,
    right: Unit<'static, 1>,
    _pins: [Input<'static>; 4],
}

fn setup<const N: usize>(u: &Unit<'static, N>, a: &Input<'static>, b: &Input<'static>) {
    let _ = u.set_low_limit(Some(-LIMIT));
    let _ = u.set_high_limit(Some(LIMIT));
    let _ = u.set_filter(Some(ENC_FILTER_CYCLES.min(1023)));
    u.clear();
    let ch0 = &u.channel0;
    ch0.set_ctrl_signal(a.peripheral_input());
    ch0.set_edge_signal(b.peripheral_input());
    ch0.set_ctrl_mode(CtrlMode::Reverse, CtrlMode::Keep);
    ch0.set_input_mode(EdgeMode::Increment, EdgeMode::Decrement);
    let ch1 = &u.channel1;
    ch1.set_ctrl_signal(b.peripheral_input());
    ch1.set_edge_signal(a.peripheral_input());
    ch1.set_ctrl_mode(CtrlMode::Reverse, CtrlMode::Keep);
    ch1.set_input_mode(EdgeMode::Decrement, EdgeMode::Increment);
    u.resume();
}

pub fn init(
    pcnt: PCNT<'static>,
    la: impl InputPin + 'static,
    lb: impl InputPin + 'static,
    ra: impl InputPin + 'static,
    rb: impl InputPin + 'static,
) -> Encoders {
    let cfg = InputConfig::default().with_pull(Pull::Up);
    let pins = [
        Input::new(la, cfg),
        Input::new(lb, cfg),
        Input::new(ra, cfg),
        Input::new(rb, cfg),
    ];
    let pcnt = Pcnt::new(pcnt);
    let left = pcnt.unit0;
    let right = pcnt.unit1;
    setup(&left, &pins[0], &pins[1]);
    setup(&right, &pins[2], &pins[3]);
    Encoders {
        left,
        right,
        _pins: pins,
    }
}

/// Change since last poll, handling the counter resetting to 0 at +-LIMIT.
fn delta(now: i16, last: i16) -> i32 {
    let mut d = now as i32 - last as i32;
    if d > LIMIT as i32 / 2 {
        d -= LIMIT as i32;
    } else if d < -(LIMIT as i32) / 2 {
        d += LIMIT as i32;
    }
    d
}

#[embassy_executor::task]
pub async fn task(enc: Encoders) {
    let (mut ll, mut lr) = (enc.left.value(), enc.right.value());
    let mut total = [0i32; 2];
    let mut raw = [0i32; 2];
    loop {
        Timer::after(Duration::from_millis(ENC_POLL_MS)).await;
        if state::ENC_RESET.signaled() {
            state::ENC_RESET.reset();
            total = [0, 0];
        }
        let (l, r) = (enc.left.value(), enc.right.value());
        let (dl, dr) = (delta(l, ll), delta(r, lr));
        (ll, lr) = (l, r);
        total[0] = total[0].wrapping_add(dl);
        total[1] = total[1].wrapping_add(dr);
        raw[0] = raw[0].wrapping_add(dl);
        raw[1] = raw[1].wrapping_add(dr);
        RAW[0].store(raw[0], Ordering::Relaxed);
        RAW[1].store(raw[1], Ordering::Relaxed);
        state::telemetry(|t| t.enc = total);
    }
}
