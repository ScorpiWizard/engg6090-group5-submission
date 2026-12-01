//! Pi link: UART0 (CH343) at 921600 8N1, COBS/postcard frames from g5-protocol.
//! rx task: decode HostFrames, feed the watchdog; stops act at once, the rest queue (PENDING).
//! dispatch task: handle queued frames in order, waiting briefly for room for their replies.
//! tx task: send everything queued in state::TX.
//! telemetry task: push Telemetry at TELEMETRY_HZ.
//! watchdog task: no valid frame for WATCHDOG_MS -> stop_all().
use embassy_futures::select::{Either, select};
use embassy_time::{Duration, Instant, Timer};
use esp_hal::Async;
use esp_hal::uart::{Config, UartRx, UartTx};
use g5_protocol::{
    AckResult, BAUD, Config as Cfg, DevFrame, DevMsg, FaultCode, FrameReader, HostFrame, HostMsg,
    MAX_FRAME, PROTO_VERSION, WATCHDOG_MS, decode_frame, encode_frame, status,
};
use portable_atomic::Ordering;

use crate::state::{self, send, status_clear, status_has, status_set};

pub fn uart_config() -> Config {
    Config::default().with_baudrate(BAUD)
}

#[embassy_executor::task]
pub async fn rx_task(mut rx: UartRx<'static, Async>) {
    let mut reader: FrameReader = FrameReader::new();
    let mut buf = [0u8; 64];
    let mut bad: u16 = 0;
    loop {
        let n = match rx.read_async(&mut buf).await {
            Ok(n) => n,
            Err(e) => {
                log::warn!("uart rx error: {:?}", e);
                reader.clear();
                continue;
            }
        };
        for &b in &buf[..n] {
            let Some(frame) = reader.push(b) else {
                continue;
            };
            match decode_frame::<HostFrame>(frame) {
                Ok(f) => {
                    state::LAST_RX.lock(|t| t.set(Instant::now()));
                    status_clear(status::WATCHDOG_TRIPPED);
                    // Audit M-A: rx never waits, so the UART FIFO keeps draining. Stops act at
                    // once; everything else goes in order through PENDING to dispatch_task,
                    // which waits (briefly) for room for its critical reply (audit H4).
                    if immediate(&f.msg) {
                        if stops_motion(&f.msg) {
                            STOPS.fetch_add(1, Ordering::SeqCst);
                        }
                        dispatch(f);
                    } else {
                        let epoch = STOPS.load(Ordering::SeqCst);
                        if let Err(e) = PENDING.try_send((f, epoch)) {
                            // Only if the Pi ignores its in-flight limit: handle it now, out of
                            // order, rather than stall rx (counted, logged).
                            let embassy_sync::channel::TrySendError::Full((f, _)) = e;
                            PENDING_FULL.fetch_add(1, Ordering::Relaxed);
                            dispatch(f);
                        }
                    }
                }
                Err(_) => {
                    bad = bad.wrapping_add(1);
                    send(DevMsg::Fault {
                        code: FaultCode::BadFrame,
                        detail: bad,
                    });
                }
            }
        }
    }
}

/// Frames rx handles at once, never queued behind others: the stops (Stop, LegAbort, Drive 0,
/// SetMotors 0) and frames without a critical reply (Heartbeat, RequestSensors).
fn immediate(m: &HostMsg) -> bool {
    stops_motion(m) || matches!(m, HostMsg::Heartbeat | HostMsg::RequestSensors)
}

fn stops_motion(m: &HostMsg) -> bool {
    matches!(
        m,
        HostMsg::Stop
            | HostMsg::LegAbort
            | HostMsg::Drive {
                v_mm_s: 0,
                w_cdeg_s: 0,
                ..
            }
            | HostMsg::SetMotors { left: 0, right: 0 }
    )
}

/// Frames that start motion. One still in PENDING when a stop arrives was sent before the stop:
/// it is refused, not started after it.
fn starts_motion(m: &HostMsg) -> bool {
    match m {
        HostMsg::Leg(_) | HostMsg::Drive { .. } | HostMsg::SetMotors { .. } => !stops_motion(m),
        HostMsg::SetServo { .. } | HostMsg::ArmPose { .. } => true,
        HostMsg::Probe(c) => matches!(c, g5_protocol::ProbeCmd::MotorPulse { .. }),
        _ => false,
    }
}

/// Decoded host frames waiting for dispatch, with the STOPS count when they arrived. The Pi keeps
/// <= 8 commands in flight, so 16 is room to spare.
static PENDING: embassy_sync::channel::Channel<
    embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex,
    (HostFrame, u32),
    16,
> = embassy_sync::channel::Channel::new();
/// Stops handled by rx (see PENDING).
static STOPS: portable_atomic::AtomicU32 = portable_atomic::AtomicU32::new(0);
/// Frames dispatched out of order because PENDING was full.
pub static PENDING_FULL: portable_atomic::AtomicU32 = portable_atomic::AtomicU32::new(0);

/// Dispatches PENDING frames in order. A frame waits at most CRIT_WAIT_MS for room for its reply.
#[embassy_executor::task]
pub async fn dispatch_task() {
    loop {
        let (f, epoch) = PENDING.receive().await;
        if epoch != STOPS.load(Ordering::SeqCst) && starts_motion(&f.msg) {
            log::warn!("seq {}: motion command arrived before a stop, refused", f.seq);
            ack(f.seq, AckResult::Refused);
            continue;
        }
        wait_crit_room().await;
        // A stop may have come in during the wait.
        if epoch != STOPS.load(Ordering::SeqCst) && starts_motion(&f.msg) {
            log::warn!("seq {}: motion command arrived before a stop, refused", f.seq);
            ack(f.seq, AckResult::Refused);
            continue;
        }
        dispatch(f);
    }
}

/// Wait until TX_CRIT has CRIT_RX_ROOM free slots, at most CRIT_WAIT_MS (then go on: a drop is
/// counted in CRIT_DROPS and reported).
async fn wait_crit_room() {
    const CRIT_WAIT_MS: u64 = 20;
    let until = Instant::now() + Duration::from_millis(CRIT_WAIT_MS);
    while state::TX_CRIT.free_capacity() < state::CRIT_RX_ROOM && Instant::now() < until {
        Timer::after(Duration::from_micros(500)).await;
    }
}

fn ack(seq: u16, result: AckResult) {
    send(DevMsg::Ack { seq, result });
}

fn hello() -> DevMsg {
    DevMsg::Hello {
        proto_version: PROTO_VERSION,
        fw_version: crate::config::FW_VERSION,
        features: state::FEATURES,
    }
}

/// Queue the boot Hello (called once from main).
pub fn send_boot_hello() {
    send(hello());
}

#[allow(dead_code)] // used by drive / arm builds only
fn motion_allowed(seq: u16) -> bool {
    if status_has(status::LINK_UP) {
        true
    } else {
        send(DevMsg::Fault {
            code: FaultCode::MotionRefused,
            detail: 0,
        });
        ack(seq, AckResult::Refused);
        false
    }
}

#[allow(unused_variables)]
fn dispatch(f: HostFrame) {
    let seq = f.seq;
    match f.msg {
        HostMsg::Hello {
            proto_version,
            host_version,
        } => {
            if proto_version == PROTO_VERSION {
                // Audit M2: a new matching Hello = a (re)started host. Stop whatever the old one
                // left running (leg / drive end with LegDone Aborted) before accepting commands.
                crate::state::stop_all();
                status_set(status::LINK_UP);
                status_clear(status::WATCHDOG_TRIPPED);
                send(hello());
                ack(seq, AckResult::Ok);
                log::info!(
                    "host hello v{}.{}.{}",
                    host_version.major,
                    host_version.minor,
                    host_version.patch
                );
            } else {
                status_clear(status::LINK_UP);
                crate::state::stop_all();
                send(hello());
                send(DevMsg::Fault {
                    code: FaultCode::ProtoMismatch,
                    detail: proto_version,
                });
                ack(seq, AckResult::Refused);
            }
        }
        HostMsg::Heartbeat => {}
        HostMsg::Stop => {
            crate::state::stop_all();
            ack(seq, AckResult::Ok);
        }
        HostMsg::SetMotors { left, right } => {
            #[cfg(feature = "motion")]
            {
                let _ = (left, right);
                if motion_allowed(seq) {
                    ack(seq, crate::control::on_msg(&f.msg));
                }
            }
            #[cfg(all(feature = "drive", not(feature = "motion")))]
            {
                if motion_allowed(seq) {
                    let r = crate::drive::set(left, right);
                    ack(seq, r);
                }
            }
            #[cfg(not(feature = "drive"))]
            not_built_in(seq, g5_protocol::features::DRIVE);
        }
        HostMsg::SetServo { ch, us } => {
            #[cfg(feature = "arm")]
            {
                if motion_allowed(seq) {
                    ack(
                        seq,
                        crate::arm::command(crate::arm::ArmCmd::Servo { ch, us }),
                    );
                }
            }
            #[cfg(not(feature = "arm"))]
            not_built_in(seq, g5_protocol::features::ARM);
        }
        HostMsg::ArmPose { us, duration_ms } => {
            #[cfg(feature = "arm")]
            {
                if motion_allowed(seq) {
                    ack(
                        seq,
                        crate::arm::command(crate::arm::ArmCmd::Pose { us, duration_ms }),
                    );
                }
            }
            #[cfg(not(feature = "arm"))]
            not_built_in(seq, g5_protocol::features::ARM);
        }
        HostMsg::RequestSensors => state::TELEMETRY_NOW.signal(()),
        HostMsg::SetConfig(c) => {
            let r = match c {
                Cfg::TelemetryHz(hz) => {
                    state::TELEMETRY_HZ.store(hz.min(100), Ordering::Relaxed);
                    AckResult::Ok
                }
                Cfg::MotorDeadband(d) => {
                    state::MOTOR_DEADBAND
                        .store(d.clamp(0, g5_protocol::MOTOR_FULL), Ordering::Relaxed);
                    AckResult::Ok
                }
                Cfg::ServoLimits { ch, min_us, max_us } => {
                    #[cfg(feature = "arm")]
                    {
                        crate::arm::set_limits(ch, min_us, max_us)
                    }
                    #[cfg(not(feature = "arm"))]
                    AckResult::Unsupported
                }
            };
            ack(seq, r);
        }
        HostMsg::ResetEncoders => {
            // Zeroes Telemetry.enc only; the control task's raw counts stay continuous (the
            // device re-latches its odometry too, harmless).
            #[cfg(feature = "encoders")]
            {
                #[cfg(feature = "motion")]
                let _ = crate::control::on_msg(&f.msg);
                state::ENC_RESET.signal(());
                ack(seq, AckResult::Ok);
            }
            #[cfg(not(feature = "encoders"))]
            not_built_in(seq, g5_protocol::features::ENCODERS);
        }
        HostMsg::Probe(cmd) => {
            #[cfg(feature = "probe")]
            {
                let motion = matches!(cmd, g5_protocol::ProbeCmd::MotorPulse { .. });
                if !motion || motion_allowed(seq) {
                    ack(seq, crate::probe::command(cmd));
                }
            }
            #[cfg(not(feature = "probe"))]
            {
                let _ = cmd;
                not_built_in(seq, g5_protocol::features::PROBE);
            }
        }
        HostMsg::I2cScan => {
            #[cfg(feature = "i2c")]
            {
                state::SCAN_REQ.signal(());
                ack(seq, AckResult::Ok);
            }
            #[cfg(not(feature = "i2c"))]
            not_built_in(seq, g5_protocol::features::I2C);
        }
        // ---- v1: g5-motion device logic (feature "motion") ----
        HostMsg::Leg(_) | HostMsg::Drive { .. } => {
            #[cfg(feature = "motion")]
            if motion_allowed(seq) {
                ack(seq, crate::control::on_msg(&f.msg));
            }
            #[cfg(not(feature = "motion"))]
            not_built_in(seq, g5_protocol::features::MOTION);
        }
        HostMsg::LegAbort
        | HostMsg::SetParam { .. }
        | HostMsg::GetParams
        | HostMsg::ZeroHeading
        | HostMsg::GyroCalibrate { .. } => {
            #[cfg(feature = "motion")]
            ack(seq, crate::control::on_msg(&f.msg));
            #[cfg(not(feature = "motion"))]
            not_built_in(seq, g5_protocol::features::MOTION);
        }
    }
}

#[allow(dead_code)]
fn not_built_in(seq: u16, bit: u32) {
    send(DevMsg::Fault {
        code: FaultCode::NotBuiltIn,
        detail: bit.trailing_zeros() as u16,
    });
    ack(seq, AckResult::Unsupported);
}

#[embassy_executor::task]
pub async fn tx_task(mut tx: UartTx<'static, Async>) {
    // buf[0] = 0x00: a leading delimiter before every frame, so the frame never gets glued onto
    // ROM / bootloader / panic text (which has no 0x00). Readers skip the empty frame it makes.
    let mut buf = [0u8; MAX_FRAME + 1];
    loop {
        let msg = state::next_tx().await;
        let frame = DevFrame {
            t_ms: Instant::now().as_millis() as u32,
            msg,
        };
        buf[0] = 0;
        let Ok(len) = encode_frame(&frame, &mut buf[1..]) else {
            continue;
        };
        let n = len + 1;
        let mut sent = 0;
        while sent < n {
            match tx.write_async(&buf[sent..n]).await {
                Ok(w) => sent += w,
                Err(_) => break,
            }
        }
    }
}

#[embassy_executor::task]
pub async fn telemetry_task() {
    // Dropped-message report (audit H4): one log line when the counters moved, at most every 5 s.
    let mut reported = (0u32, 0u32);
    let mut reported_pf = 0u32;
    let mut next_report = Instant::now();
    loop {
        if Instant::now() >= next_report {
            next_report = Instant::now() + Duration::from_secs(5);
            let now = (
                state::CRIT_DROPS.load(Ordering::Relaxed),
                state::TX_DROPS.load(Ordering::Relaxed),
            );
            let pf = PENDING_FULL.load(Ordering::Relaxed);
            if pf != reported_pf {
                log::warn!("rx: {} frames handled out of order (queue full) since boot", pf);
                reported_pf = pf;
            }
            if now != reported {
                if now.0 != reported.0 {
                    log::warn!("tx: {} critical messages dropped since boot (Ack/Param/LegDone)", now.0);
                }
                log::info!("tx: {} telemetry/log messages dropped since boot", now.1);
                reported = now;
            }
        }
        let hz = state::TELEMETRY_HZ.load(Ordering::Relaxed);
        let forced = if hz == 0 {
            state::TELEMETRY_NOW.wait().await;
            true
        } else {
            let period = Duration::from_millis(1000 / hz as u64);
            matches!(
                select(Timer::after(period), state::TELEMETRY_NOW.wait()).await,
                Either::Second(())
            )
        };
        let mut t = state::telemetry(|t| t.clone());
        t.status = state::STATUS.load(Ordering::Relaxed);
        #[cfg(all(feature = "imu", not(feature = "motion")))]
        imu_fields(&mut t);
        #[cfg(feature = "motion")]
        crate::control::telemetry(&mut t);
        // Chip-frame accel, milli-g, 5 Hz (tilt / mount calibration on the Pi side).
        #[cfg(feature = "imu")]
        {
            t.accel_mg = crate::imu::accel_mg();
        }
        // Periodic pushes only after a matching Hello; RequestSensors always answers.
        if forced || status_has(status::LINK_UP) {
            send(DevMsg::Telemetry(t));
        }
    }
}

/// IMU_OK status bit; without g5-motion also the RAW chip z rate (bias included, sensor frame)
/// in gyro_z_cdps, so the bench can check rate/noise/bias before motion is built in.
#[cfg(all(feature = "imu", not(feature = "motion")))]
fn imu_fields(t: &mut g5_protocol::Telemetry) {
    if crate::imu::OK.load(Ordering::Relaxed) {
        t.status |= status::IMU_OK;
        t.gyro_z_cdps = crate::imu::peek_z().map(|d| (d * 100.0) as i32);
    }
}

#[embassy_executor::task]
pub async fn watchdog_task() {
    let limit = Duration::from_millis(WATCHDOG_MS as u64);
    loop {
        Timer::after(Duration::from_millis(20)).await;
        let now = Instant::now();
        // Motor deadman (backs up robotd's own 500 ms expiry): wheels turn only while SetMotors
        // keeps arriving. Heartbeats feed the link watchdog below but not this one.
        // With g5-motion the device expires SetMotors (500 ms) and Drive (ttl) itself.
        #[cfg(all(feature = "drive", not(feature = "motion")))]
        if status_has(status::MOTORS_ON)
            && now - state::LAST_MOTOR_CMD.lock(|t| t.get()) > limit
        {
            crate::drive::stop();
            status_clear(status::MOTORS_ON);
            log::warn!("motor deadman: no SetMotors for {} ms, motors 0", WATCHDOG_MS);
        }
        let since = now - state::LAST_RX.lock(|t| t.get());
        // Trips once per silence; the next valid frame clears WATCHDOG_TRIPPED (rx_task).
        // LINK_UP stays set, so the Pi can resume with the next SetMotors (no new Hello needed).
        if since > limit && status_has(status::LINK_UP) && !status_has(status::WATCHDOG_TRIPPED) {
            // v1 rule: Drive / SetMotors stop and servos go limp; an active Leg runs on to its own
            // end (timeout, max distance, safety stops). Without g5-motion: everything stops.
            #[cfg(feature = "motion")]
            {
                crate::state::stop_servos();
                crate::control::watchdog_trip();
            }
            #[cfg(not(feature = "motion"))]
            crate::state::stop_all();
            status_set(status::WATCHDOG_TRIPPED);
            send(DevMsg::Fault {
                code: FaultCode::WatchdogTimeout,
                detail: since.as_millis().min(u16::MAX as u64) as u16,
            });
            log::warn!("watchdog: no frame for {} ms, stopped", since.as_millis());
        }
    }
}
