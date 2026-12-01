use g5_protocol::*;

fn roundtrip_host(msg: HostMsg) {
    let f = HostFrame { seq: 42, msg };
    let mut buf = [0u8; MAX_FRAME];
    let n = encode_frame(&f, &mut buf).unwrap();
    assert_eq!(buf[n - 1], 0, "frame ends with delimiter");
    assert!(!buf[..n - 1].contains(&0), "no zero inside a COBS frame");
    let back: HostFrame = decode_frame(&mut buf[..n]).unwrap();
    assert_eq!(back, f);
}

fn roundtrip_dev(msg: DevMsg) {
    let f = DevFrame { t_ms: 123_456, msg };
    let mut buf = [0u8; MAX_FRAME];
    let n = encode_frame(&f, &mut buf).unwrap();
    let back: DevFrame = decode_frame(&mut buf[..n]).unwrap();
    assert_eq!(back, f);
}

#[test]
fn host_messages_roundtrip() {
    roundtrip_host(HostMsg::Hello {
        proto_version: PROTO_VERSION,
        host_version: Version {
            major: 0,
            minor: 1,
            patch: 0,
        },
    });
    roundtrip_host(HostMsg::Heartbeat);
    roundtrip_host(HostMsg::SetMotors {
        left: MOTOR_FULL,
        right: -MOTOR_FULL,
    });
    roundtrip_host(HostMsg::Stop);
    roundtrip_host(HostMsg::SetServo { ch: 3, us: 1500 });
    roundtrip_host(HostMsg::ArmPose {
        us: [1500, 0, 2400, 500, 1000, 1500],
        duration_ms: 800,
    });
    roundtrip_host(HostMsg::RequestSensors);
    roundtrip_host(HostMsg::SetConfig(Config::TelemetryHz(50)));
    roundtrip_host(HostMsg::SetConfig(Config::ServoLimits {
        ch: 1,
        min_us: 600,
        max_us: 2400,
    }));
    roundtrip_host(HostMsg::ResetEncoders);
    roundtrip_host(HostMsg::I2cScan);
    roundtrip_host(HostMsg::Probe(ProbeCmd::Levels));
    roundtrip_host(HostMsg::Probe(ProbeCmd::LowTest));
    roundtrip_host(HostMsg::Probe(ProbeCmd::I2cPairs { all: true }));
    roundtrip_host(HostMsg::Probe(ProbeCmd::WatchEdges {
        ms: 5000,
        pull_up: false,
    }));
    roundtrip_host(HostMsg::Probe(ProbeCmd::MotorPulse {
        gpio: 11,
        duty_pct: 20,
        ms: 200,
    }));
    roundtrip_host(HostMsg::Probe(ProbeCmd::Mux { sda: 46, scl: 8 }));
}

#[test]
fn dev_messages_roundtrip() {
    roundtrip_dev(DevMsg::Hello {
        proto_version: PROTO_VERSION,
        fw_version: Version {
            major: 0,
            minor: 1,
            patch: 0,
        },
        features: features::LINK | features::BRINGUP,
    });
    roundtrip_dev(DevMsg::Telemetry(Telemetry {
        enc: [i32::MAX, -5],
        motors: [100, -100],
        tof_mm: [Some(120), None, Some(4000)],
        colour: Some(Rgbc {
            r: 1,
            g: 2,
            b: 3,
            c: 65535,
        }),
        battery_mv: None,
        status: status::LINK_UP | status::SERVOS_ON,
        ..Default::default()
    }));
    roundtrip_dev(DevMsg::log(LogLevel::Info, "i2c0: 0x40 0x70"));
    roundtrip_dev(DevMsg::Fault {
        code: FaultCode::WatchdogTimeout,
        detail: 512,
    });
    roundtrip_dev(DevMsg::Ack {
        seq: 7,
        result: AckResult::Refused,
    });
    let mut addrs = heapless::Vec::new();
    addrs.extend_from_slice(&[0x29, 0x40, 0x70]).unwrap();
    roundtrip_dev(DevMsg::I2cScan {
        bus: 0,
        mux_ch: Some(2),
        addrs,
    });
}

#[test]
fn log_text_is_truncated_not_rejected() {
    let long = "x".repeat(500);
    match DevMsg::log(LogLevel::Warn, &long) {
        DevMsg::Log { text, .. } => assert_eq!(text.len(), LOG_TEXT_LEN),
        _ => unreachable!(),
    }
    roundtrip_dev(DevMsg::log(LogLevel::Warn, &long));
}

#[test]
fn largest_messages_fit() {
    // Max-size log line must fit in one frame.
    let mut buf = [0u8; MAX_FRAME];
    let f = DevFrame {
        t_ms: u32::MAX,
        msg: DevMsg::log(LogLevel::Trace, &"\u{1F916}".repeat(60)),
    };
    encode_frame(&f, &mut buf).unwrap();
}

#[test]
fn crc_catches_corruption() {
    let mut buf = [0u8; MAX_FRAME];
    let n = encode_frame(
        &HostFrame {
            seq: 1,
            msg: HostMsg::SetMotors { left: 1, right: 2 },
        },
        &mut buf,
    )
    .unwrap();
    buf[2] ^= 0x10;
    if buf[2] == 0 {
        buf[2] = 0x55;
    }
    let r: Result<HostFrame, _> = decode_frame(&mut buf[..n]);
    assert!(r.is_err());
}

#[test]
fn crc_check_value() {
    assert_eq!(frame_crc_check(), 0x906E);
}

fn frame_crc_check() -> u16 {
    g5_protocol::frame::CRC16.checksum(b"123456789")
}

#[test]
fn reader_splits_stream_and_resyncs() {
    let mut stream = std::vec::Vec::new();
    // Boot-log garbage first, as the ROM prints at 115200 before our firmware runs.
    stream.extend_from_slice(b"ESP-ROM:esp32s3-20210327\r\nrst:0x1 (POWERON)\r\n");
    stream.push(0);
    let mut buf = [0u8; MAX_FRAME];
    for i in 0..3u16 {
        let n = encode_frame(
            &HostFrame {
                seq: i,
                msg: HostMsg::Heartbeat,
            },
            &mut buf,
        )
        .unwrap();
        stream.extend_from_slice(&buf[..n]);
    }
    // overlong junk with no delimiter, then a good frame
    stream.extend(std::iter::repeat_n(0xAA, MAX_FRAME * 2));
    stream.push(0);
    let n = encode_frame(
        &HostFrame {
            seq: 99,
            msg: HostMsg::Stop,
        },
        &mut buf,
    )
    .unwrap();
    stream.extend_from_slice(&buf[..n]);

    let mut rd: FrameReader = FrameReader::new();
    let mut good = std::vec::Vec::new();
    let mut bad = 0;
    for b in stream {
        if let Some(fr) = rd.push(b) {
            match decode_frame::<HostFrame>(fr) {
                Ok(f) => good.push(f.seq),
                Err(_) => bad += 1,
            }
        }
    }
    assert_eq!(good, [0, 1, 2, 99]);
    assert_eq!(
        bad, 1,
        "boot log line rejected once, overlong junk dropped silently"
    );
}

// ---------------- v1 ----------------

fn all_stops() -> [StopCond; 8] {
    [
        StopCond::Object { mm: 9 },
        StopCond::ObjectConfirmed { mm: 15 },
        StopCond::Distance { mm: 1200 },
        StopCond::FrontWall { mm: 250 },
        StopCond::SideOpen {
            side: WallSide::Left,
            min_mm: 350,
        },
        StopCond::SideOpen {
            side: WallSide::Auto,
            min_mm: u16::MAX,
        },
        StopCond::None,
        StopCond::Distance { mm: u16::MAX },
    ]
}

#[test]
fn v1_host_messages_roundtrip() {
    assert_eq!(PROTO_VERSION, 1);
    for side in [
        WallSide::Left,
        WallSide::Right,
        WallSide::Both,
        WallSide::Auto,
    ] {
        for stop in all_stops() {
            roundtrip_host(HostMsg::Leg(Leg {
                id: 7,
                kind: LegKind::FollowWall {
                    side,
                    setpoint_mm: 0,
                    stop,
                },
                speed_mm_s: 250,
                timeout_ms: 8000,
                max_dist_mm: 2000,
            }));
            roundtrip_host(HostMsg::Leg(Leg {
                id: u16::MAX,
                kind: LegKind::Straight { stop },
                speed_mm_s: u16::MAX,
                timeout_ms: u32::MAX,
                max_dist_mm: u16::MAX,
            }));
        }
    }
    roundtrip_host(HostMsg::Leg(Leg {
        id: 3,
        kind: LegKind::Turn { deg_c: -18000 },
        speed_mm_s: 0,
        timeout_ms: 4000,
        max_dist_mm: 0,
    }));
    roundtrip_host(HostMsg::Leg(Leg {
        id: 4,
        kind: LegKind::Arc {
            radius_mm: -250,
            deg_c: i32::MIN,
        },
        speed_mm_s: 100,
        timeout_ms: 0,
        max_dist_mm: 0,
    }));
    for kind in [
        LegKind::Reverse { mm: 150 },
        LegKind::ScanAim {
            half_width_cdeg: 1200,
            max_range_mm: 800,
        },
    ] {
        roundtrip_host(HostMsg::Leg(Leg {
            id: 5,
            kind,
            speed_mm_s: 120,
            timeout_ms: 0,
            max_dist_mm: 400,
        }));
    }
    roundtrip_host(HostMsg::LegAbort);
    roundtrip_host(HostMsg::Drive {
        v_mm_s: -300,
        w_cdeg_s: 9000,
        ttl_ms: 300,
    });
    for &key in Param::ALL {
        roundtrip_host(HostMsg::SetParam {
            key,
            value: key.default_value(),
        });
    }
    roundtrip_host(HostMsg::SetParam {
        key: Param::DriveTrackWidthMm,
        value: 245.5,
    });
    roundtrip_host(HostMsg::GetParams);
    roundtrip_host(HostMsg::ZeroHeading);
    roundtrip_host(HostMsg::GyroCalibrate { ms: 2000 });
}

#[test]
fn v1_dev_messages_roundtrip() {
    for result in [
        LegResult::Done,
        LegResult::Timeout,
        LegResult::MaxDistance,
        LegResult::Aborted,
        LegResult::TooClose,
        LegResult::SensorLost,
        LegResult::Refused,
        LegResult::Stalled,
    ] {
        roundtrip_dev(DevMsg::LegDone {
            id: 9,
            result,
            dist_mm: -1234,
            yaw_cdeg: 9012,
            ms: 4321,
        });
    }
    for &key in Param::ALL {
        roundtrip_dev(DevMsg::Param {
            key,
            value: key.default_value(),
        });
    }
    roundtrip_dev(DevMsg::Telemetry(Telemetry {
        yaw_cdeg: Some(-9000),
        gyro_z_cdps: Some(12000),
        wheel_mm_s: [250, -251],
        leg_id: 12,
        leg_phase: 3,
        accel_mg: Some([12, -1000, 16000]),
        status: status::LEG_ACTIVE | status::IMU_OK | status::PARAMS_DEFAULT,
        ..Default::default()
    }));
}

#[test]
fn v1_largest_messages_fit() {
    // Worst-case Telemetry and LegDone / Leg, every field at its longest varint.
    let t = Telemetry {
        enc: [i32::MIN, i32::MIN],
        motors: [i16::MIN, i16::MIN],
        tof_mm: [Some(u16::MAX); 3],
        colour: Some(Rgbc {
            r: u16::MAX,
            g: u16::MAX,
            b: u16::MAX,
            c: u16::MAX,
        }),
        battery_mv: Some(u16::MAX),
        status: u16::MAX,
        yaw_cdeg: Some(i32::MIN),
        gyro_z_cdps: Some(i32::MIN),
        wheel_mm_s: [i16::MIN, i16::MIN],
        leg_id: u16::MAX,
        leg_phase: u8::MAX,
        accel_mg: Some([i16::MIN; 3]),
    };
    let mut buf = [0u8; MAX_PAYLOAD];
    let msgs = [
        postcard::to_slice(
            &DevFrame {
                t_ms: u32::MAX,
                msg: DevMsg::Telemetry(t.clone()),
            },
            &mut buf,
        )
        .unwrap()
        .len(),
        postcard::to_slice(
            &DevFrame {
                t_ms: u32::MAX,
                msg: DevMsg::LegDone {
                    id: u16::MAX,
                    result: LegResult::Stalled,
                    dist_mm: i32::MIN,
                    yaw_cdeg: i32::MIN,
                    ms: u32::MAX,
                },
            },
            &mut buf,
        )
        .unwrap()
        .len(),
        postcard::to_slice(
            &HostFrame {
                seq: u16::MAX,
                msg: HostMsg::Leg(Leg {
                    id: u16::MAX,
                    kind: LegKind::FollowWall {
                        side: WallSide::Auto,
                        setpoint_mm: u16::MAX,
                        stop: StopCond::SideOpen {
                            side: WallSide::Auto,
                            min_mm: u16::MAX,
                        },
                    },
                    speed_mm_s: u16::MAX,
                    timeout_ms: u32::MAX,
                    max_dist_mm: u16::MAX,
                }),
            },
            &mut buf,
        )
        .unwrap()
        .len(),
    ];
    for n in msgs {
        assert!(n < MAX_PAYLOAD / 2, "{n} bytes");
    }
    let mut fbuf = [0u8; MAX_FRAME];
    encode_frame(
        &DevFrame {
            t_ms: u32::MAX,
            msg: DevMsg::Telemetry(t),
        },
        &mut fbuf,
    )
    .unwrap();
}

#[test]
fn params_names_unique_and_lookup() {
    const { assert!(Param::COUNT > 60) };
    for (i, &p) in Param::ALL.iter().enumerate() {
        assert_eq!(p.index(), i, "repr matches order");
        assert_eq!(Param::from_index(i), Some(p));
        assert_eq!(Param::from_name(p.name()), Some(p), "{}", p.name());
        assert!(p.default_value().is_finite(), "{}", p.name());
        assert!(!p.unit().is_empty());
        let n = p.name();
        assert!(
            n.contains('.')
                && n.chars()
                    .all(|c| c.is_ascii_lowercase() || c.is_ascii_digit() || c == '.' || c == '_'),
            "{n}"
        );
        for &q in &Param::ALL[i + 1..] {
            assert_ne!(p.name(), q.name());
        }
    }
    assert_eq!(Param::from_name("drive.nope"), None);
    // Names the INTERFACES contract lists explicitly.
    for n in [
        "drive.wheel_diameter_left_mm",
        "drive.track_width_mm",
        "drive.counts_per_rev_left",
        "drive.motor_sign_left",
        "drive.encoder_sign_left",
        "drive.motor_trim_left",
        "drive.deadband_left",
        "drive.ks",
        "drive.kv",
        "speed.kp",
        "speed.ki",
        "heading.kp",
        "wall.lookahead_mm",
        "wall.max_angle_deg",
        "imu.mount_roll_deg",
        "imu.mount_pitch_deg",
        "imu.mount_yaw_deg",
        "imu.gyro_bias_dps",
        "imu.gyro_scale",
        "tof.left.offset_mm",
        "tof.left.scale",
        "tof.left.x_mm",
        "tof.left.y_mm",
        "tof.left.yaw_deg",
        "tof.front.offset_mm",
        "tof.front.y_mm",
        "tof.right.yaw_deg",
        "limits.accel_mm_s2",
        "limits.decel_mm_s2",
        "limits.max_speed_mm_s",
        "limits.max_turn_dps",
        "safety.front_stop_mm",
        "safety.side_stop_mm",
        "safety.too_close_enable",
        "safety.sensor_timeout_ms",
        "turn.tolerance_deg",
    ] {
        assert!(Param::from_name(n).is_some(), "missing {n}");
    }
    // Wire: a Param is one varint byte while COUNT < 128.
    const { assert!(Param::COUNT < 128) };
}

#[test]
fn param_ranges() {
    // every default is accepted; NaN / inf never are
    for &k in Param::ALL {
        assert!(k.valid(k.default_value()), "{}", k.name());
        assert!(!k.valid(f32::NAN) && !k.valid(f32::INFINITY) && !k.valid(f32::NEG_INFINITY));
    }
    // sign keys: exactly +-1
    for k in [
        Param::DriveMotorSignLeft,
        Param::DriveMotorSignRight,
        Param::DriveEncoderSignLeft,
        Param::DriveEncoderSignRight,
    ] {
        assert!(k.valid(1.0) && k.valid(-1.0));
        assert!(!k.valid(0.0) && !k.valid(-3.0) && !k.valid(0.5));
    }
    let bad: &[(Param, f32)] = &[
        (Param::DriveDutySlew, 0.0),
        (Param::DriveDutySlew, -8.0),
        (Param::SpeedKp, -0.1),
        (Param::SpeedKi, -1.0),
        (Param::DriveKv, -1.0),
        (Param::HeadingKp, -1.0),
        (Param::TurnKp, -1.0),
        (Param::ImuGyroScale, -1.0),
        (Param::ImuGyroScale, 0.79),
        (Param::ImuGyroScale, 1.26),
        (Param::TofFrontOffsetMm, 101.0),
        (Param::TofLeftOffsetMm, -101.0),
        (Param::SafetyObjectStopMm, 1.9),
        (Param::SafetyStallDuty, 0.9),
        (Param::DriveWheelDiameterLeftMm, 39.0),
        (Param::DriveWheelDiameterRightMm, 121.0),
        (Param::DriveTrackWidthMm, 149.0),
        (Param::DriveTrackWidthMm, 351.0),
        (Param::DriveCountsPerRevLeft, 49.0),
        (Param::DriveCountsPerRevRight, 10_001.0),
        (Param::ImuTimeoutMs, 5000.0),
        (Param::LimitsLegTimeoutMaxMs, 600_000.0),
    ];
    for &(k, v) in bad {
        assert!(!k.valid(v), "{} = {} accepted", k.name(), v);
    }
    let good: &[(Param, f32)] = &[
        (Param::ImuGyroScale, 0.8),
        (Param::ImuGyroScale, 1.25),
        (Param::TofFrontOffsetMm, -100.0),
        (Param::SafetyObjectStopMm, 2.0),
        (Param::SafetyStallDuty, 0.85),
        (Param::DriveWheelDiameterLeftMm, 40.0),
        (Param::DriveTrackWidthMm, 350.0),
        (Param::DriveCountsPerRevLeft, 10_000.0),
        (Param::TofRangeTrusted, 1.0),
    ];
    for &(k, v) in good {
        assert!(k.valid(v), "{} = {} refused", k.name(), v);
    }
}

/// Append-only: StopCond::ObjectConfirmed is variant 5 on the wire (after Object = 4).
#[test]
fn object_confirmed_is_variant_5() {
    let b = postcard::to_allocvec(&StopCond::ObjectConfirmed { mm: 15 }).unwrap();
    assert_eq!(b, [5, 15]);
    let b = postcard::to_allocvec(&StopCond::Object { mm: 15 }).unwrap();
    assert_eq!(b, [4, 15]);
}
