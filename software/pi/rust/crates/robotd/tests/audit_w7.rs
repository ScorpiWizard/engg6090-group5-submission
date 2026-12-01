//! Regression tests from the robotd safety review: each test first reproduced a bug and now
//! asserts the fixed behaviour.

use std::sync::Arc;
use std::time::Duration;

use g5_link::{FrameRx, FrameTx, Stats};
use g5_protocol::{
    AckResult, DevFrame, DevMsg, HostFrame, HostMsg, PROTO_VERSION, Param, Telemetry, Version,
    features,
};
use robotd::api::{Subs, handle_line};
use robotd::config::Config;
use robotd::state::{Event, LinkState, Shared};
use serde_json::json;

fn active_run(sh: &Shared) {
    let mut s = sh.state();
    s.proto_ok = true;
    s.params_ok = true;
    s.esp_features = features::MOTION | features::ARM;
    s.link = LinkState::Up;
    s.run_owner = Some("panel-A".into());
    s.run_state = json!({"state": "driving", "mode": "auto"});
}

fn dev_hello(t_ms: u32) -> DevFrame {
    DevFrame {
        t_ms,
        msg: DevMsg::Hello {
            proto_version: PROTO_VERSION,
            fw_version: Version::default(),
            features: features::MOTION,
        },
    }
}

/// Safety review (1): a refused run start by B no longer makes B the run owner.
#[tokio::test]
async fn w7_1_refused_run_start_does_not_take_ownership() {
    let (sh, mut cmds) = Shared::new(Config::default());
    let (tx, mut runrx) = tokio::sync::mpsc::channel(8);
    sh.run_tx.set(tx).unwrap();
    active_run(&sh);
    let mut subs = Subs::default();
    let mut b = "panel-B".to_string();
    let r = handle_line(
        &sh,
        r#"{"t":"drive","v_mm_s":300,"w_dps":0}"#,
        &mut b,
        &mut subs,
    );
    assert_eq!(r.unwrap()["t"], "error");
    // B asks to start a run while A's is active: refused by the guard, never reaches runctl
    let r = handle_line(
        &sh,
        r#"{"t":"run","cmd":"start","mode":"auto"}"#,
        &mut b,
        &mut subs,
    );
    assert_eq!(r.unwrap()["t"], "error");
    assert!(runrx.try_recv().is_err());
    assert_eq!(sh.state().run_owner.as_deref(), Some("panel-A"));
    let r = handle_line(
        &sh,
        r#"{"t":"drive","v_mm_s":300,"w_dps":0}"#,
        &mut b,
        &mut subs,
    );
    assert_eq!(r.unwrap()["t"], "error", "B still may not drive");
    assert!(cmds.try_recv().is_err(), "nothing from B reached the ESP32");
}

/// Safety review (3): interlocks, arm, resume, next, grab, param, record, probe are owner-only
/// mid-run; stop, leg_abort, run stop and run pause stay open.
#[tokio::test]
async fn w7_3_non_owner_commands_refused_mid_run() {
    let (sh, mut cmds) = Shared::new(Config::default());
    let (tx, mut runrx) = tokio::sync::mpsc::channel(8);
    sh.run_tx.set(tx).unwrap();
    active_run(&sh);
    sh.state().interlock_red = true;
    let mut subs = Subs::default();
    let mut b = "panel-B".to_string();
    for l in [
        r#"{"t":"interlocks","red_light":false,"too_close":false}"#,
        r#"{"t":"arm","us":[1500,1500,1500,1500,1500,1500],"duration_ms":0}"#,
        r#"{"t":"servo","ch":0,"us":1500}"#,
        r#"{"t":"run","cmd":"resume"}"#,
        r#"{"t":"run","cmd":"next"}"#,
        r#"{"t":"grab"}"#,
        r#"{"t":"param","key":"run.max_run_s","value":10}"#,
        r#"{"t":"record","on":true}"#,
        r#"{"t":"probe","cmd":"motor_pulse","motor":"left","duty":0.3,"ms":100}"#,
        r#"{"t":"leg","kind":"turn","turn_deg":10}"#,
        r#"{"t":"motors","left":1000,"right":1000}"#,
    ] {
        let r = handle_line(&sh, l, &mut b, &mut subs).expect(l);
        assert_eq!(r["t"], "error", "{l} -> {r}");
        assert!(
            r["msg"].as_str().unwrap().contains("a run is active"),
            "{l} -> {r}"
        );
    }
    assert!(sh.state().interlock_red, "interlock untouched");
    assert!(cmds.try_recv().is_err(), "nothing from B reached the ESP32");
    assert!(runrx.try_recv().is_err(), "nothing from B reached runctl");
    // reads stay open
    let r = handle_line(&sh, r#"{"t":"interlocks"}"#, &mut b, &mut subs).unwrap();
    assert_eq!(r["t"], "interlocks");
    // stopping stays open
    handle_line(&sh, r#"{"t":"run","cmd":"pause"}"#, &mut b, &mut subs);
    assert!(runrx.try_recv().is_ok(), "pause reaches runctl");
    handle_line(&sh, r#"{"t":"leg_abort"}"#, &mut b, &mut subs);
    assert!(matches!(cmds.try_recv(), Ok(HostMsg::LegAbort)));
    handle_line(&sh, r#"{"t":"stop"}"#, &mut b, &mut subs);
    assert!(runrx.try_recv().is_ok(), "stop reaches runctl");
    // the owner is not blocked
    let mut a = "panel-A".to_string();
    let r = handle_line(&sh, r#"{"t":"run","cmd":"resume"}"#, &mut a, &mut subs);
    assert_eq!(r.unwrap()["t"], "queued");
}

/// Firmware 6b6b3fd: any Drive/SetMotors ends the running leg. Zeros during a leg or a run are
/// no-ops; outside them they still reach the ESP32.
#[tokio::test]
async fn w7_drive_zero_is_a_noop_during_a_leg_or_run() {
    let (sh, mut cmds) = Shared::new(Config::default());
    {
        let mut s = sh.state();
        s.proto_ok = true;
        s.params_ok = true;
        s.esp_features = features::MOTION;
        s.link = LinkState::Up;
        s.leg_in_flight = Some(7);
    }
    let mut subs = Subs::default();
    let mut a = "panel-A".to_string();
    for l in [
        r#"{"t":"drive","v_mm_s":0,"w_dps":0}"#,
        r#"{"t":"motors","left":0,"right":0}"#,
    ] {
        assert_eq!(handle_line(&sh, l, &mut a, &mut subs), None, "{l}");
    }
    assert!(
        cmds.try_recv().is_err(),
        "no zero reached the ESP32 during a leg"
    );
    assert!(robotd::api::leg_or_run_active(&sh));
    // run active between legs: still a no-op
    {
        let mut s = sh.state();
        s.leg_in_flight = None;
        s.run_state = json!({"state": "running", "mode": "auto"});
    }
    assert_eq!(
        handle_line(
            &sh,
            r#"{"t":"drive","v_mm_s":0,"w_dps":0}"#,
            &mut a,
            &mut subs
        ),
        None
    );
    assert!(cmds.try_recv().is_err());
    // free drive (no leg, no run): the zero goes out
    sh.state().run_state = json!({"state": "idle", "mode": "manual"});
    assert!(!robotd::api::leg_or_run_active(&sh));
    handle_line(
        &sh,
        r#"{"t":"drive","v_mm_s":0,"w_dps":0}"#,
        &mut a,
        &mut subs,
    );
    assert!(matches!(cmds.try_recv(), Ok(HostMsg::Drive { .. })));
}

/// Safety review (6): a forward API leg in flight is aborted by a fresh red with the interlock on.
#[tokio::test]
async fn w7_6_fresh_red_aborts_forward_api_leg() {
    let (sh, mut cmds) = Shared::new(Config::default());
    {
        let mut s = sh.state();
        s.proto_ok = true;
        s.params_ok = true;
        s.esp_features = features::MOTION;
        s.link = LinkState::Up;
        s.interlock_red = true;
    }
    let mut ev = sh.events.subscribe();
    let mut subs = Subs::default();
    let mut a = "panel-A".to_string();
    let r = handle_line(
        &sh,
        r#"{"t":"leg","id":5,"kind":"straight","stop":{"type":"distance","mm":500}}"#,
        &mut a,
        &mut subs,
    );
    assert_eq!(r.unwrap()["t"], "queued");
    assert!(matches!(cmds.try_recv(), Ok(HostMsg::Leg(_))));
    sh.state().leg_in_flight = Some(5); // what link.rs sets when it sends the leg
    let mut v = "vision".to_string();
    handle_line(
        &sh,
        r#"{"t":"light","seq":1,"ts":1.0,"state":"red","conf":0.9}"#,
        &mut v,
        &mut subs,
    );
    assert!(matches!(cmds.try_recv(), Ok(HostMsg::LegAbort)));
    let mut saw = false;
    while let Ok(e) = ev.try_recv() {
        if let Event::Push(p) = e {
            saw |= p["what"] == "leg aborted";
        }
    }
    assert!(saw, "interlock push");
    // a turn is not aborted
    handle_line(
        &sh,
        r#"{"t":"leg","id":6,"kind":"turn","turn_deg":20}"#,
        &mut a,
        &mut subs,
    );
    let _ = cmds.try_recv();
    sh.state().leg_in_flight = Some(6);
    handle_line(
        &sh,
        r#"{"t":"light","seq":2,"ts":2.0,"state":"red","conf":0.9}"#,
        &mut v,
        &mut subs,
    );
    assert!(cmds.try_recv().is_err());
}

fn tel(t_ms: u32) -> DevFrame {
    DevFrame {
        t_ms,
        msg: DevMsg::Telemetry(Telemetry::default()),
    }
}

/// Safety review (2): one undecodable frame between good ones does not make robotd send Hello
/// (a host Hello stops the firmware's leg). Junk with no good frames for 300 ms still does.
#[tokio::test]
async fn w7_2_one_junk_frame_mid_run_sends_no_hello() {
    let cfg = Config {
        heartbeat_ms: 20,
        silent_ms: 2000,
        hello_retry_ms: 1000,
        ..Config::default()
    };
    let (sh, mut cmds) = Shared::new(cfg);
    let (host_io, dev_io) = tokio::io::duplex(65536);
    let sh2 = sh.clone();
    tokio::spawn(async move { robotd::link::run_session(host_io, &sh2, &mut cmds).await });
    let ds = Arc::new(Stats::default());
    let (dr, mut dw) = tokio::io::split(dev_io);
    let mut dev_rx: FrameRx<_, HostFrame> = FrameRx::new(dr, ds.clone());
    let mut buf = [0u8; g5_protocol::MAX_FRAME];
    let mut t_ms = 50_000;
    let mut put = async |dw: &mut _, f: &DevFrame| {
        let n = g5_protocol::encode_frame(f, &mut buf).unwrap();
        tokio::io::AsyncWriteExt::write_all(dw, &buf[..n])
            .await
            .unwrap();
    };
    put(&mut dw, &dev_hello(t_ms)).await;
    // telemetry every 20 ms for 1.2 s (like the real 50 Hz stream)
    let t0 = tokio::time::Instant::now();
    while t0.elapsed() < Duration::from_millis(1200) {
        t_ms += 20;
        put(&mut dw, &tel(t_ms)).await;
        let _ = tokio::time::timeout(Duration::from_millis(20), dev_rx.recv()).await;
    }
    assert!(sh.state().proto_ok);
    // one corrupted frame (EMI) while telemetry keeps flowing
    tokio::io::AsyncWriteExt::write_all(&mut dw, &[0x13, 0x37, 0x55, 0xaa, 0x01, 0x02, 0x00])
        .await
        .unwrap();
    let t1 = tokio::time::Instant::now();
    while t1.elapsed() < Duration::from_millis(800) {
        t_ms += 20;
        put(&mut dw, &tel(t_ms)).await;
        if let Ok(Ok(f)) = tokio::time::timeout(Duration::from_millis(20), dev_rx.recv()).await {
            assert!(
                !matches!(f.msg, HostMsg::Hello { .. }),
                "Hello {} ms after one bad frame with the link up",
                t1.elapsed().as_millis()
            );
        }
    }
    // junk after 400 ms of silence (ESP32 rebooting): Hello again
    tokio::time::sleep(Duration::from_millis(400)).await;
    tokio::io::AsyncWriteExt::write_all(&mut dw, &[0x13, 0x37, 0x55, 0xaa, 0x01, 0x02, 0x00])
        .await
        .unwrap();
    let t2 = tokio::time::Instant::now();
    let mut got = false;
    while t2.elapsed() < Duration::from_millis(800) && !got {
        if let Ok(Ok(f)) = tokio::time::timeout(Duration::from_millis(50), dev_rx.recv()).await {
            got = matches!(f.msg, HostMsg::Hello { .. });
        }
    }
    assert!(got, "junk after silence still says Hello");
}

/// Safety review (4): a live edit during a push is not overwritten by the push's stale copy.
#[tokio::test]
async fn w7_4_live_param_edit_during_push_wins() {
    let cfg = Config {
        heartbeat_ms: 20,
        silent_ms: 2000,
        hello_retry_ms: 1000,
        ..Config::default()
    };
    let (sh, mut cmds) = Shared::new(cfg);
    let list: Vec<(Param, f32)> = Param::ALL.iter().take(12).map(|p| (*p, 1.0)).collect();
    let key = list[11].0;
    *sh.esp_params.lock().unwrap() = list;
    let (host_io, dev_io) = tokio::io::duplex(65536);
    let sh2 = sh.clone();
    tokio::spawn(async move { robotd::link::run_session(host_io, &sh2, &mut cmds).await });
    let ds = Arc::new(Stats::default());
    let (dr, dw) = tokio::io::split(dev_io);
    let mut dev_rx: FrameRx<_, HostFrame> = FrameRx::new(dr, ds.clone());
    let mut dev_tx = FrameTx::new(dw, ds.clone());
    dev_tx.send(&dev_hello(50_000)).await.unwrap();
    let mut pend = vec![];
    while pend.len() < 8 {
        let f = tokio::time::timeout(Duration::from_secs(1), dev_rx.recv())
            .await
            .unwrap()
            .unwrap();
        if matches!(f.msg, HostMsg::SetParam { .. }) {
            pend.push(f.seq);
        }
    }
    sh.esp_params
        .lock()
        .unwrap()
        .iter_mut()
        .find(|(k, _)| *k == key)
        .unwrap()
        .1 = 2.0;
    sh.cmds
        .send(HostMsg::SetParam { key, value: 2.0 })
        .await
        .unwrap();
    for s in &pend {
        dev_tx
            .send(&DevFrame {
                t_ms: 50_010,
                msg: DevMsg::Ack {
                    seq: *s,
                    result: AckResult::Ok,
                },
            })
            .await
            .unwrap();
    }
    let t0 = tokio::time::Instant::now();
    let mut seen = vec![];
    while t0.elapsed() < Duration::from_millis(400) {
        if let Ok(Ok(f)) = tokio::time::timeout(Duration::from_millis(50), dev_rx.recv()).await
            && let HostMsg::SetParam { key: k, value } = f.msg
        {
            if k == key {
                seen.push(value);
            }
            dev_tx
                .send(&DevFrame {
                    t_ms: 50_020,
                    msg: DevMsg::Ack {
                        seq: f.seq,
                        result: AckResult::Ok,
                    },
                })
                .await
                .unwrap();
        }
    }
    assert!(!seen.is_empty());
    assert!(seen.iter().all(|v| *v == 2.0), "stale value sent: {seen:?}");
}

/// Panel H3 remainder: a live edit the ESP32 refuses is put back (not kept in the list).
#[tokio::test]
async fn w7_h3_refused_live_param_is_put_back() {
    let cfg = Config {
        heartbeat_ms: 20,
        silent_ms: 2000,
        hello_retry_ms: 1000,
        ..Config::default()
    };
    let (sh, mut cmds) = Shared::new(cfg);
    let key = Param::ALL[0];
    *sh.esp_params.lock().unwrap() = vec![(key, 1.0)];
    let (host_io, dev_io) = tokio::io::duplex(65536);
    let sh2 = sh.clone();
    tokio::spawn(async move { robotd::link::run_session(host_io, &sh2, &mut cmds).await });
    let ds = Arc::new(Stats::default());
    let (dr, dw) = tokio::io::split(dev_io);
    let mut dev_rx: FrameRx<_, HostFrame> = FrameRx::new(dr, ds.clone());
    let mut dev_tx = FrameTx::new(dw, ds.clone());
    let mut ev = sh.events.subscribe();
    dev_tx.send(&dev_hello(50_000)).await.unwrap();
    // ack the boot push
    let t0 = tokio::time::Instant::now();
    while !sh.state().params_ok && t0.elapsed() < Duration::from_secs(2) {
        if let Ok(Ok(f)) = tokio::time::timeout(Duration::from_millis(50), dev_rx.recv()).await
            && matches!(f.msg, HostMsg::SetParam { .. })
        {
            let ack = DevMsg::Ack {
                seq: f.seq,
                result: AckResult::Ok,
            };
            dev_tx
                .send(&DevFrame {
                    t_ms: 50_010,
                    msg: ack,
                })
                .await
                .unwrap();
        }
    }
    assert!(sh.state().params_ok);
    // a live edit (what api::param_set does): undo copy, list updated, SetParam sent
    sh.param_undo.lock().unwrap().insert(key, (None, 1.0));
    sh.esp_params.lock().unwrap()[0].1 = 3.0;
    sh.cmds
        .send(HostMsg::SetParam { key, value: 3.0 })
        .await
        .unwrap();
    let t1 = tokio::time::Instant::now();
    let mut refused = false;
    while t1.elapsed() < Duration::from_millis(500) && !refused {
        if let Ok(Ok(f)) = tokio::time::timeout(Duration::from_millis(50), dev_rx.recv()).await
            && matches!(f.msg, HostMsg::SetParam { .. })
        {
            let ack = DevMsg::Ack {
                seq: f.seq,
                result: AckResult::Refused,
            };
            dev_tx
                .send(&DevFrame {
                    t_ms: 50_020,
                    msg: ack,
                })
                .await
                .unwrap();
            refused = true;
        }
    }
    assert!(refused);
    tokio::time::sleep(Duration::from_millis(100)).await;
    assert_eq!(
        sh.esp_params.lock().unwrap()[0].1,
        1.0,
        "refused value put back"
    );
    assert!(sh.param_undo.lock().unwrap().is_empty());
    let mut saw = false;
    while let Ok(e) = ev.try_recv() {
        if let Event::Push(p) = e {
            saw |= p["cmd"] == "param" && p["t"] == "error";
        }
    }
    assert!(saw, "panels told");
}

/// Audit L2 + M1: on an ESP32 reboot robotd forgets the old telemetry (old heading frame) and
/// keeps the dropped leg's encoder travel for g5-run (In::LegTravel before In::EspReset).
#[tokio::test]
async fn w7_l2_reboot_clears_telemetry_and_keeps_leg_travel() {
    let cfg = Config {
        heartbeat_ms: 20,
        silent_ms: 2000,
        hello_retry_ms: 1000,
        require_params: false,
        ..Config::default()
    };
    let (sh, mut cmds) = Shared::new(cfg);
    let (host_io, dev_io) = tokio::io::duplex(65536);
    let sh2 = sh.clone();
    tokio::spawn(async move { robotd::link::run_session(host_io, &sh2, &mut cmds).await });
    let ds = Arc::new(Stats::default());
    let (dr, dw) = tokio::io::split(dev_io);
    let mut dev_rx: FrameRx<_, HostFrame> = FrameRx::new(dr, ds.clone());
    let mut dev_tx = FrameTx::new(dw, ds.clone());
    let mut ev = sh.events.subscribe();
    dev_tx.send(&dev_hello(50_000)).await.unwrap();
    let drain = async |rx: &mut FrameRx<_, HostFrame>| {
        let t = tokio::time::Instant::now();
        while t.elapsed() < Duration::from_millis(150) {
            let _ = tokio::time::timeout(Duration::from_millis(20), rx.recv()).await;
        }
    };
    drain(&mut dev_rx).await;
    let t0 = DevFrame {
        t_ms: 50_100,
        msg: DevMsg::Telemetry(Telemetry {
            yaw_cdeg: Some(4500),
            ..Telemetry::default()
        }),
    };
    dev_tx.send(&t0).await.unwrap();
    drain(&mut dev_rx).await;
    assert!(sh.state().proto_ok);
    let leg = g5_protocol::Leg {
        id: 9,
        kind: g5_protocol::LegKind::Reverse { mm: 150 },
        speed_mm_s: 100,
        timeout_ms: 4000,
        max_dist_mm: 250,
    };
    sh.cmds.send(HostMsg::Leg(leg)).await.unwrap();
    drain(&mut dev_rx).await;
    assert_eq!(sh.state().leg_in_flight, Some(9));
    let t1 = DevFrame {
        t_ms: 50_200,
        msg: DevMsg::Telemetry(Telemetry {
            enc: [-280, -280],
            yaw_cdeg: Some(4500),
            ..Telemetry::default()
        }),
    };
    dev_tx.send(&t1).await.unwrap();
    drain(&mut dev_rx).await;
    // brownout: t_ms back near 0
    dev_tx.send(&dev_hello(40)).await.unwrap();
    drain(&mut dev_rx).await;
    let mut reset = false;
    while let Ok(e) = ev.try_recv() {
        reset |= matches!(e, Event::EspReset);
    }
    assert!(reset, "EspReset event");
    let s = sh.state();
    assert!(
        s.telemetry.is_none(),
        "old telemetry (old yaw frame) forgotten"
    );
    assert_eq!(s.leg_in_flight, None);
    // half a wheel turn back: pi x 69.85 / 2 = -109.7 mm
    let mm = s.reset_travel_mm.expect("travel kept");
    assert!((mm + 109.7).abs() < 1.0, "travel {mm}");
}
