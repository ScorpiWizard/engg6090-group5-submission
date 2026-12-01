#![no_std]
use core::hint::black_box;
use g5_motion::{Device, Sample};
use g5_protocol::*;

#[panic_handler]
fn panic(_: &core::panic::PanicInfo) -> ! { loop {} }

#[no_mangle]
pub extern "C" fn xt_run(n: u32) -> i32 {
    let mut d = Device::new();
    let mut acc = 0i32;
    let mut sink = |m: DevMsg| { if let DevMsg::Param { value, .. } = m { acc = acc.wrapping_add(value as i32) } };
    let i = black_box(n as usize % Param::COUNT);
    let k = Param::from_index(i).unwrap();
    let _ = d.on_msg(0, &HostMsg::SetParam { key: k, value: black_box(k.default_value()) }, &mut sink);
    let _ = d.on_msg(0, &HostMsg::GetParams, &mut sink);
    let leg = Leg { id: 1, kind: LegKind::FollowWall { side: WallSide::Auto, setpoint_mm: 0, stop: StopCond::FrontWall { mm: 250 } }, speed_mm_s: 250, timeout_ms: 0, max_dist_mm: 0 };
    let _ = d.on_msg(0, &HostMsg::Leg(black_box(leg)), &mut sink);
    let mut s = Sample { t_us: 0, enc: [0; 2], tof_mm: [Some(150), Some(800), None], gyro_z_dps: Some(0.1), link_ok: true, tof_new: [true; 3] };
    let mut o = 0i32;
    for t in 0..black_box(n) {
        s.t_us = t as u64 * 10_000;
        s.enc = [t as i32 * 3, -(t as i32) * 3];
        let out = d.tick(black_box(&s), &mut sink);
        o = o.wrapping_add(out.duty[0] as i32);
        d.watchdog_trip(s.t_us);
    }
    let mut tel = Telemetry::default();
    d.telemetry(&mut tel);
    let _ = d.on_msg(0, &HostMsg::Drive { v_mm_s: 100, w_cdeg_s: 100, ttl_ms: 300 }, &mut sink);
    let _ = d.on_msg(0, &HostMsg::Leg(Leg { kind: LegKind::Turn { deg_c: black_box(9000) }, ..leg }), &mut sink);
    let _ = d.tick(&s, &mut sink);
    o.wrapping_add(tel.leg_id as i32).wrapping_add(acc)
}

#[no_mangle]
pub extern "C" fn xt_bad(c: bool) -> f32 { if black_box(c) { 1.0 } else { -1.0 } }
