//! robotd against a fake ESP32 on an in-memory pipe, and the API on a temp socket.
use std::time::Duration;

use g5_link::{FrameRx, FrameTx, Stats};
use g5_protocol::{DevFrame, DevMsg, HostFrame, HostMsg, PROTO_VERSION, Telemetry, Version};
use robotd::config::Config;
use robotd::state::{LinkState, Shared};
use std::sync::Arc;
use tokio::io::{AsyncBufReadExt, AsyncWriteExt, BufReader};

fn fast_cfg() -> Config {
    Config {
        heartbeat_ms: 20,
        silent_ms: 200,
        hello_retry_ms: 100,
        motor_timeout_ms: 100,
        ..Config::default()
    }
}

#[tokio::test]
async fn handshake_heartbeat_motion_gate_and_deadman() {
    let (sh, mut cmds) = Shared::new(fast_cfg());
    let (host_io, dev_io) = tokio::io::duplex(8192);
    let sh2 = sh.clone();
    let session =
        tokio::spawn(async move { robotd::link::run_session(host_io, &sh2, &mut cmds).await });

    let ds = Arc::new(Stats::default());
    let (dr, dw) = tokio::io::split(dev_io);
    let mut dev_rx: FrameRx<_, HostFrame> = FrameRx::new(dr, ds.clone());
    let mut dev_tx = FrameTx::new(dw, ds.clone());

    // 1. robotd opens with Hello.
    let first = dev_rx.recv().await.unwrap();
    assert!(matches!(
        first.msg,
        HostMsg::Hello {
            proto_version: PROTO_VERSION,
            ..
        }
    ));

    // 2. Motion before our Hello is refused (never reaches the device).
    sh.cmds
        .send(HostMsg::SetMotors {
            left: 100,
            right: 100,
        })
        .await
        .unwrap();
    tokio::time::sleep(Duration::from_millis(50)).await; // let the session see it before our Hello

    // 3. Device answers Hello + telemetry.
    let fw = Version {
        major: 0,
        minor: 2,
        patch: 0,
    };
    dev_tx
        .send(&DevFrame {
            t_ms: 1,
            msg: DevMsg::Hello {
                proto_version: PROTO_VERSION,
                fw_version: fw,
                features: 3,
            },
        })
        .await
        .unwrap();
    dev_tx
        .send(&DevFrame {
            t_ms: 2,
            msg: DevMsg::Telemetry(Telemetry {
                enc: [10, 20],
                ..Default::default()
            }),
        })
        .await
        .unwrap();

    // 4. Heartbeats keep coming at ~50 Hz (fast_cfg); no SetMotors among the first frames.
    let mut hb = 0;
    let t0 = tokio::time::Instant::now();
    while hb < 5 {
        let f = tokio::time::timeout(Duration::from_secs(2), dev_rx.recv())
            .await
            .unwrap()
            .unwrap();
        match f.msg {
            HostMsg::Heartbeat => hb += 1,
            HostMsg::Hello { .. } => {}
            HostMsg::SetMotors { .. } => panic!("motion sent before handshake"),
            other => panic!("unexpected {other:?}"),
        }
    }
    assert!(t0.elapsed() < Duration::from_millis(1000));
    {
        let s = sh.state();
        assert!(s.proto_ok);
        assert_eq!(s.esp_fw, Some(fw));
        assert_eq!(s.link, LinkState::Up);
        assert_eq!(s.telemetry.as_ref().unwrap().0.enc, [10, 20]);
    }

    // 5. Motion after the handshake goes through, then the deadman stops it.
    sh.cmds
        .send(HostMsg::SetMotors {
            left: 30_000,
            right: -5,
        })
        .await
        .unwrap();
    let mut saw_cmd = false;
    loop {
        let f = tokio::time::timeout(Duration::from_secs(2), dev_rx.recv())
            .await
            .unwrap()
            .unwrap();
        if let HostMsg::SetMotors { left, right } = f.msg {
            if !saw_cmd {
                assert_eq!((left, right), (10_000, -5), "clamped to MOTOR_FULL");
                saw_cmd = true;
            } else {
                assert_eq!((left, right), (0, 0), "deadman stop");
                break;
            }
        }
    }

    // 6. Device goes quiet -> silent; device unplugged -> session ends.
    tokio::time::sleep(Duration::from_millis(300)).await;
    assert_eq!(sh.state().link, LinkState::Silent);
    drop(dev_rx);
    drop(dev_tx);
    let reason = tokio::time::timeout(Duration::from_secs(2), session)
        .await
        .unwrap()
        .unwrap();
    assert!(
        reason.to_string().contains("closed") || reason.to_string().contains("I/O"),
        "{reason}"
    );
}

#[tokio::test]
async fn api_hello_status_mode_and_detections() {
    let dir = std::env::temp_dir().join(format!("robotd-test-{}", std::process::id()));
    let sock = dir.join("api.sock");
    let cfg = Config {
        api_sock: sock.clone(),
        ..fast_cfg()
    };
    let listener = robotd::api::bind(&sock).unwrap();
    let (sh, _cmds) = Shared::new(cfg);
    tokio::spawn(robotd::api::serve(listener, sh.clone()));

    let s = tokio::net::UnixStream::connect(&sock).await.unwrap();
    let (r, mut w) = s.into_split();
    let mut lines = BufReader::new(r).lines();
    let mut next = async || -> serde_json::Value {
        let l = tokio::time::timeout(Duration::from_secs(2), lines.next_line())
            .await
            .unwrap()
            .unwrap()
            .unwrap();
        serde_json::from_str(&l).unwrap()
    };

    w.write_all(b"{\"t\":\"hello\",\"v\":1,\"name\":\"vision\"}\n")
        .await
        .unwrap();
    assert_eq!(next().await["t"], "hello_ack");
    assert_eq!(
        next().await,
        serde_json::json!({"t":"mode","mode":"find_light"})
    );
    // Camera is off until someone asks (power budget).
    assert_eq!(next().await, serde_json::json!({"t":"vision","on":false}));
    w.write_all(b"{\"t\":\"vision\",\"on\":true}\n")
        .await
        .unwrap();
    let (a, b) = (next().await, next().await); // reply + broadcast, either order
    assert_eq!(a, serde_json::json!({"t":"vision","on":true}));
    assert_eq!(b, serde_json::json!({"t":"vision","on":true}));
    assert!(sh.state().vision_on);

    w.write_all(b"{\"t\":\"light\",\"seq\":1,\"ts\":1.0,\"state\":\"red\",\"conf\":0.9}\n{\"t\":\"future_thing\"}\nnot json\n").await.unwrap();
    // Unknown "t" gets an error reply (API v2), then "not json".
    let unknown = next().await;
    assert_eq!(unknown["t"], "error");
    assert!(unknown["msg"].as_str().unwrap().contains("future_thing"));
    assert_eq!(next().await["t"], "error"); // "not json"
    w.write_all(b"{\"t\":\"motors\",\"left\":100,\"right\":100}\n")
        .await
        .unwrap();
    assert!(next().await["msg"].as_str().unwrap().contains("refused"));
    w.write_all(b"{\"t\":\"set_mode\",\"mode\":\"find_bottle\"}\n{\"t\":\"status\"}\n")
        .await
        .unwrap();
    // The mode event and the status reply may arrive in either order.
    let (a, b) = (next().await, next().await);
    let (mode, st) = if a["t"] == "mode" { (a, b) } else { (b, a) };
    assert_eq!(mode["mode"], "find_bottle");
    assert_eq!(st["t"], "status");
    assert_eq!(st["link"], "down");
    assert_eq!(st["light"]["state"], "red");
    assert_eq!(st["light"]["stale"], false);
    assert_eq!(st["vision_lost"], false);
    assert_eq!(st["clients"], 1);
    let _ = std::fs::remove_dir_all(&dir);
}

/// ESP32 reboot (panic text, then t_ms starts over) and a MotionRefused fault both make robotd
/// say Hello again, so the link re-arms without waiting for anything else.
#[tokio::test]
async fn reboot_and_motion_refused_trigger_hello() {
    let (sh, mut cmds) = Shared::new(fast_cfg());
    let (host_io, dev_io) = tokio::io::duplex(8192);
    let sh2 = sh.clone();
    tokio::spawn(async move { robotd::link::run_session(host_io, &sh2, &mut cmds).await });
    let ds = Arc::new(Stats::default());
    let (dr, mut dw) = tokio::io::split(dev_io);
    let mut dev_rx: FrameRx<_, HostFrame> = FrameRx::new(dr, ds.clone());

    let hello = |t_ms| DevFrame {
        t_ms,
        msg: DevMsg::Hello {
            proto_version: PROTO_VERSION,
            fw_version: Version::default(),
            features: 0,
        },
    };
    let mut buf = [0u8; g5_protocol::MAX_FRAME];
    let mut send = async |dw: &mut _, f: &DevFrame, prefix: &[u8]| {
        let n = g5_protocol::encode_frame(f, &mut buf).unwrap();
        let mut bytes = prefix.to_vec();
        bytes.extend_from_slice(&buf[..n]);
        tokio::io::AsyncWriteExt::write_all(dw, &bytes)
            .await
            .unwrap();
    };
    async fn next_hello<R: tokio::io::AsyncRead + Unpin>(rx: &mut FrameRx<R, HostFrame>) {
        loop {
            let f = tokio::time::timeout(Duration::from_secs(2), rx.recv())
                .await
                .expect("Hello within 2 s")
                .unwrap();
            if matches!(f.msg, HostMsg::Hello { .. }) {
                return;
            }
        }
    }

    next_hello(&mut dev_rx).await; // on open
    send(&mut dw, &hello(50_000), b"").await;
    tokio::time::sleep(Duration::from_millis(300)).await;
    assert!(sh.state().proto_ok);

    // Panic text glued to the boot Hello (no 0x00 between): the Hello is lost, robotd
    // sees the undecodable burst and says Hello again.
    send(
        &mut dw,
        &hello(3),
        b"panicked at src/x.rs:1:1\r\nESP-ROM:esp32s3\r\n",
    )
    .await;
    next_hello(&mut dev_rx).await;

    // A frame with t_ms far back = reboot: proto_ok cleared, Hello sent.
    send(&mut dw, &hello(60_000), b"").await;
    tokio::time::sleep(Duration::from_millis(300)).await;
    send(
        &mut dw,
        &DevFrame {
            t_ms: 10,
            msg: DevMsg::Fault {
                code: g5_protocol::FaultCode::WatchdogTimeout,
                detail: 0,
            },
        },
        b"",
    )
    .await;
    next_hello(&mut dev_rx).await;
    assert!(!sh.state().proto_ok);

    // MotionRefused: robotd clears proto_ok and says Hello.
    send(&mut dw, &hello(100), b"").await;
    tokio::time::sleep(Duration::from_millis(300)).await;
    assert!(sh.state().proto_ok);
    send(
        &mut dw,
        &DevFrame {
            t_ms: 400,
            msg: DevMsg::Fault {
                code: g5_protocol::FaultCode::MotionRefused,
                detail: 0,
            },
        },
        b"",
    )
    .await;
    next_hello(&mut dev_rx).await;
    assert!(!sh.state().proto_ok);
}

/// A firmware that answers every host Hello with a Hello must not cause a Hello ping-pong.
#[tokio::test]
async fn hello_answers_do_not_ping_pong() {
    let (sh, mut cmds) = Shared::new(fast_cfg());
    let (host_io, dev_io) = tokio::io::duplex(8192);
    let sh2 = sh.clone();
    tokio::spawn(async move { robotd::link::run_session(host_io, &sh2, &mut cmds).await });
    let ds = Arc::new(Stats::default());
    let (dr, dw) = tokio::io::split(dev_io);
    let mut dev_rx: FrameRx<_, HostFrame> = FrameRx::new(dr, ds.clone());
    let mut dev_tx = FrameTx::new(dw, ds.clone());
    let mut t_ms = 1000u32;
    let mut host_hellos = 0;
    let end = tokio::time::Instant::now() + Duration::from_millis(1500);
    // Fake firmware: unprompted boot Hello first, then answer each host Hello, 30 ms later.
    dev_tx
        .send(&DevFrame {
            t_ms,
            msg: DevMsg::Hello {
                proto_version: PROTO_VERSION,
                fw_version: Version::default(),
                features: 0,
            },
        })
        .await
        .unwrap();
    while let Ok(Ok(f)) = tokio::time::timeout_at(end, dev_rx.recv()).await {
        t_ms += 10;
        if matches!(f.msg, HostMsg::Hello { .. }) {
            host_hellos += 1;
            tokio::time::sleep(Duration::from_millis(30)).await;
            dev_tx
                .send(&DevFrame {
                    t_ms,
                    msg: DevMsg::Hello {
                        proto_version: PROTO_VERSION,
                        fw_version: Version::default(),
                        features: 0,
                    },
                })
                .await
                .unwrap();
        }
    }
    // The opening Hello, at most one reply to the boot Hello, then silence.
    assert!(
        host_hellos <= 2,
        "robotd sent {host_hellos} Hellos in 1.5 s"
    );
    assert!(sh.state().proto_ok);
}

/// Probe passthrough: API -> HostMsg::Probe on the wire; probe Log lines come back to
/// subscribed clients at info; MotorPulse is gated on the Hello; bad args are rejected.
#[tokio::test]
async fn probe_passthrough_and_logs() {
    let dir = std::env::temp_dir().join(format!("robotd-probe-{}", std::process::id()));
    let sock = dir.join("api.sock");
    let (sh, mut cmds) = Shared::new(Config {
        api_sock: sock.clone(),
        ..fast_cfg()
    });
    tokio::spawn(robotd::api::serve(
        robotd::api::bind(&sock).unwrap(),
        sh.clone(),
    ));
    let (host_io, dev_io) = tokio::io::duplex(8192);
    let sh2 = sh.clone();
    tokio::spawn(async move { robotd::link::run_session(host_io, &sh2, &mut cmds).await });
    let ds = Arc::new(Stats::default());
    let (dr, dw) = tokio::io::split(dev_io);
    let mut dev_rx: FrameRx<_, HostFrame> = FrameRx::new(dr, ds.clone());
    let mut dev_tx = FrameTx::new(dw, ds.clone());
    // Any frame from the device marks the link up (not yet proto_ok).
    dev_tx
        .send(&DevFrame {
            t_ms: 1,
            msg: DevMsg::log(g5_protocol::LogLevel::Info, "boot"),
        })
        .await
        .unwrap();
    tokio::time::sleep(Duration::from_millis(100)).await;

    let s = tokio::net::UnixStream::connect(&sock).await.unwrap();
    let (r, mut w) = s.into_split();
    let mut lines = BufReader::new(r).lines();
    let mut next = async || -> serde_json::Value {
        loop {
            let l = tokio::time::timeout(Duration::from_secs(2), lines.next_line())
                .await
                .unwrap()
                .unwrap()
                .unwrap();
            let v: serde_json::Value = serde_json::from_str(&l).unwrap();
            if v["t"] != "link" && v["t"] != "mode" && v["t"] != "vision" {
                return v;
            }
        }
    };
    w.write_all(b"{\"t\":\"sub\",\"logs\":true}\n")
        .await
        .unwrap();
    w.write_all(b"{\"t\":\"probe\",\"cmd\":\"motor_pulse\",\"gpio\":11}\n")
        .await
        .unwrap();
    assert!(next().await["msg"].as_str().unwrap().contains("refused"));
    w.write_all(b"{\"t\":\"probe\",\"cmd\":\"motor_pulse\",\"gpio\":11,\"duty_pct\":90}\n")
        .await
        .unwrap();
    assert!(next().await["msg"].as_str().unwrap().contains("duty_pct"));
    w.write_all(b"{\"t\":\"probe\",\"cmd\":\"nope\"}\n")
        .await
        .unwrap();
    assert_eq!(next().await["t"], "error");
    w.write_all(b"{\"t\":\"probe\",\"cmd\":\"watch\",\"ms\":1500,\"pull_up\":true}\n")
        .await
        .unwrap();
    assert_eq!(next().await["t"], "queued");

    let probe_on_wire = async |rx: &mut FrameRx<_, HostFrame>| loop {
        let f = tokio::time::timeout(Duration::from_secs(2), rx.recv())
            .await
            .unwrap()
            .unwrap();
        if let HostMsg::Probe(c) = f.msg {
            return c;
        }
    };
    assert_eq!(
        probe_on_wire(&mut dev_rx).await,
        g5_protocol::ProbeCmd::WatchEdges {
            ms: 1500,
            pull_up: true
        }
    );

    w.write_all(b"{\"t\":\"probe\",\"cmd\":\"mux\",\"sda\":46}\n")
        .await
        .unwrap();
    assert!(next().await["msg"].as_str().unwrap().contains("scl"));
    w.write_all(b"{\"t\":\"probe\",\"cmd\":\"mux\",\"sda\":46,\"scl\":8}\n")
        .await
        .unwrap();
    assert_eq!(next().await["t"], "queued");
    assert_eq!(
        probe_on_wire(&mut dev_rx).await,
        g5_protocol::ProbeCmd::Mux { sda: 46, scl: 8 }
    );
    w.write_all(b"{\"t\":\"probe\",\"cmd\":\"lowtest\"}\n")
        .await
        .unwrap();
    assert_eq!(next().await["t"], "queued");
    assert_eq!(
        probe_on_wire(&mut dev_rx).await,
        g5_protocol::ProbeCmd::LowTest
    );

    // Debug-level probe line is pushed (and logged) at info.
    dev_tx
        .send(&DevFrame {
            t_ms: 5,
            msg: DevMsg::log(
                g5_protocol::LogLevel::Debug,
                "probe edges 1500 ms (pin:count): 15:412",
            ),
        })
        .await
        .unwrap();
    let log = next().await;
    assert_eq!(
        (log["t"].as_str(), log["level"].as_str()),
        (Some("log"), Some("info"))
    );
    assert_eq!(log["text"], "probe edges 1500 ms (pin:count): 15:412");

    // After a matching Hello, MotorPulse goes through with defaults.
    dev_tx
        .send(&DevFrame {
            t_ms: 6,
            msg: DevMsg::Hello {
                proto_version: PROTO_VERSION,
                fw_version: Version::default(),
                features: 0,
            },
        })
        .await
        .unwrap();
    tokio::time::sleep(Duration::from_millis(100)).await;
    w.write_all(b"{\"t\":\"probe\",\"cmd\":\"motor_pulse\",\"gpio\":12}\n")
        .await
        .unwrap();
    assert_eq!(next().await["t"], "queued");
    assert_eq!(
        probe_on_wire(&mut dev_rx).await,
        g5_protocol::ProbeCmd::MotorPulse {
            gpio: 12,
            duty_pct: 20,
            ms: 200
        }
    );
    let _ = std::fs::remove_dir_all(&dir);
}

/// Servo / arm / sensor / config commands: API -> wire, motion gate, firmware feature check;
/// ESP32 Ack, Fault and I2cScan come back to `logs` subscribers as objects.
#[tokio::test]
async fn servo_arm_config_and_dev_objects() {
    let dir = std::env::temp_dir().join(format!("robotd-servo-{}", std::process::id()));
    let sock = dir.join("api.sock");
    let (sh, mut cmds) = Shared::new(Config {
        api_sock: sock.clone(),
        ..fast_cfg()
    });
    tokio::spawn(robotd::api::serve(
        robotd::api::bind(&sock).unwrap(),
        sh.clone(),
    ));
    let s = tokio::net::UnixStream::connect(&sock).await.unwrap();
    let (r, mut w) = s.into_split();
    let mut lines = BufReader::new(r).lines();
    let mut next = async || -> serde_json::Value {
        loop {
            let l = tokio::time::timeout(Duration::from_secs(2), lines.next_line())
                .await
                .unwrap()
                .unwrap()
                .unwrap();
            let v: serde_json::Value = serde_json::from_str(&l).unwrap();
            // Plain ESP32 log lines ("boot", the legacy "fault ..." text) are covered elsewhere.
            if !matches!(v["t"].as_str(), Some("link" | "mode" | "vision" | "log")) {
                return v;
            }
        }
    };
    w.write_all(b"{\"t\":\"sub\",\"logs\":true}\n")
        .await
        .unwrap();
    // No session yet: link down.
    w.write_all(b"{\"t\":\"i2c_scan\"}\n").await.unwrap();
    assert!(next().await["msg"].as_str().unwrap().contains("link down"));

    let (host_io, dev_io) = tokio::io::duplex(8192);
    let sh2 = sh.clone();
    tokio::spawn(async move { robotd::link::run_session(host_io, &sh2, &mut cmds).await });
    let ds = Arc::new(Stats::default());
    let (dr, dw) = tokio::io::split(dev_io);
    let mut dev_rx: FrameRx<_, HostFrame> = FrameRx::new(dr, ds.clone());
    let mut dev_tx = FrameTx::new(dw, ds.clone());
    let hello = |features| DevFrame {
        t_ms: 1,
        msg: DevMsg::Hello {
            proto_version: PROTO_VERSION,
            fw_version: Version::default(),
            features,
        },
    };
    dev_tx
        .send(&DevFrame {
            t_ms: 1,
            msg: DevMsg::log(g5_protocol::LogLevel::Info, "boot"),
        })
        .await
        .unwrap();
    tokio::time::sleep(Duration::from_millis(100)).await;

    // Link up, no Hello yet: servo/arm refused, bad args rejected, non-motion queued.
    w.write_all(b"{\"t\":\"servo\",\"ch\":0,\"us\":1500}\n")
        .await
        .unwrap();
    assert!(next().await["msg"].as_str().unwrap().contains("refused"));
    w.write_all(b"{\"t\":\"arm\",\"us\":[1500,1500,1500,1500,1500,1500]}\n")
        .await
        .unwrap();
    assert!(next().await["msg"].as_str().unwrap().contains("refused"));
    w.write_all(b"{\"t\":\"servo\",\"ch\":16,\"us\":1500}\n")
        .await
        .unwrap();
    assert!(next().await["msg"].as_str().unwrap().contains("ch"));
    w.write_all(b"{\"t\":\"config\",\"telemetry_hz\":500}\n")
        .await
        .unwrap();
    assert!(
        next().await["msg"]
            .as_str()
            .unwrap()
            .contains("telemetry_hz")
    );
    w.write_all(b"{\"t\":\"request_sensors\"}\n").await.unwrap();
    assert_eq!(next().await["t"], "queued");

    let host_cmd = async |rx: &mut FrameRx<_, HostFrame>| loop {
        let f = tokio::time::timeout(Duration::from_secs(2), rx.recv())
            .await
            .unwrap()
            .unwrap();
        if !matches!(f.msg, HostMsg::Heartbeat | HostMsg::Hello { .. }) {
            return f;
        }
    };
    assert_eq!(host_cmd(&mut dev_rx).await.msg, HostMsg::RequestSensors);

    // Hello from a full build: everything goes through.
    use g5_protocol::features as F;
    dev_tx
        .send(&hello(F::LINK | F::ARM | F::ENCODERS | F::I2C))
        .await
        .unwrap();
    tokio::time::sleep(Duration::from_millis(100)).await;
    w.write_all(b"{\"t\":\"servo\",\"ch\":3,\"us\":1200}\n")
        .await
        .unwrap();
    assert_eq!(next().await["t"], "queued");
    let servo = host_cmd(&mut dev_rx).await;
    assert_eq!(servo.msg, HostMsg::SetServo { ch: 3, us: 1200 });
    w.write_all(
        b"{\"t\":\"arm\",\"us\":[1500,0,1500,1500,1500,2000],\"duration_ms\":800}\n{\"t\":\"reset_encoders\"}\n{\"t\":\"i2c_scan\"}\n{\"t\":\"config\",\"telemetry_hz\":5}\n",
    )
    .await
    .unwrap();
    for _ in 0..4 {
        assert_eq!(next().await["t"], "queued");
    }
    assert_eq!(
        host_cmd(&mut dev_rx).await.msg,
        HostMsg::ArmPose {
            us: [1500, 0, 1500, 1500, 1500, 2000],
            duration_ms: 800
        }
    );
    assert_eq!(host_cmd(&mut dev_rx).await.msg, HostMsg::ResetEncoders);
    assert_eq!(host_cmd(&mut dev_rx).await.msg, HostMsg::I2cScan);
    assert_eq!(
        host_cmd(&mut dev_rx).await.msg,
        HostMsg::SetConfig(g5_protocol::Config::TelemetryHz(5))
    );

    // Servos hold: no expiry frame (unlike motors' deadman) within 3x the motor timeout.
    let quiet_until = tokio::time::Instant::now() + Duration::from_millis(300);
    while let Ok(Ok(f)) = tokio::time::timeout_at(quiet_until, dev_rx.recv()).await {
        assert!(
            matches!(f.msg, HostMsg::Heartbeat | HostMsg::Hello { .. }),
            "unexpected {:?}",
            f.msg
        );
    }

    // ESP32 -> client objects.
    dev_tx
        .send(&DevFrame {
            t_ms: 20,
            msg: DevMsg::Ack {
                seq: servo.seq,
                result: g5_protocol::AckResult::Ok,
            },
        })
        .await
        .unwrap();
    let ack = next().await;
    assert_eq!(
        (
            ack["t"].as_str(),
            ack["cmd"].as_str(),
            ack["result"].as_str()
        ),
        (Some("ack"), Some("servo"), Some("Ok"))
    );
    dev_tx
        .send(&DevFrame {
            t_ms: 21,
            msg: DevMsg::Fault {
                code: g5_protocol::FaultCode::NotBuiltIn,
                detail: 6,
            },
        })
        .await
        .unwrap();
    let fault = next().await;
    assert_eq!(fault["code"], "NotBuiltIn");
    assert_eq!(fault["feature"], "arm");
    let mut addrs = heapless::Vec::<u8, 16>::new();
    addrs.push(0x29).unwrap();
    dev_tx
        .send(&DevFrame {
            t_ms: 22,
            msg: DevMsg::I2cScan {
                bus: 0,
                mux_ch: Some(1),
                addrs,
            },
        })
        .await
        .unwrap();
    let scan = next().await;
    assert_eq!(
        scan,
        serde_json::json!({"t":"i2c_scan","t_ms":22,"bus":0,"mux_ch":1,"addrs":[41],"hex":["0x29"]})
    );

    // Probe build (no arm, no i2c): refused by robotd with a clear message.
    dev_tx.send(&hello(0x281)).await.unwrap();
    tokio::time::sleep(Duration::from_millis(100)).await;
    w.write_all(b"{\"t\":\"servo\",\"ch\":0,\"us\":1500}\n")
        .await
        .unwrap();
    assert!(
        next().await["msg"]
            .as_str()
            .unwrap()
            .contains("built without arm")
    );
    w.write_all(b"{\"t\":\"i2c_scan\"}\n").await.unwrap();
    assert!(
        next().await["msg"]
            .as_str()
            .unwrap()
            .contains("built without i2c")
    );
    let _ = std::fs::remove_dir_all(&dir);
}
