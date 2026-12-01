//! The ESP32 link: open the port, handshake, heartbeat, decode, reopen on failure.
use std::collections::VecDeque;
use std::sync::Arc;
use std::time::{Duration, Instant};

use g5_link::{FrameRx, FrameTx, RxError};
use std::collections::HashMap;

use g5_protocol::{
    AckResult, DevFrame, DevMsg, FaultCode, HostFrame, HostMsg, LogLevel, MOTOR_FULL,
    PROTO_VERSION, Param, ProbeCmd, features, status,
};
use serde_json::json;
use tokio::io::{AsyncRead, AsyncWrite};
use tokio::sync::mpsc;
use tokio::time::{MissedTickBehavior, interval, sleep};
use tracing::{debug, error, info, warn};

use crate::state::{Event, LinkState, Shared};

/// Motion commands need a matching Hello first (the team interface spec).
pub fn is_motion(m: &HostMsg) -> bool {
    matches!(
        m,
        HostMsg::SetMotors { .. }
            | HostMsg::SetServo { .. }
            | HostMsg::ArmPose { .. }
            | HostMsg::Probe(ProbeCmd::MotorPulse { .. })
            | HostMsg::Leg(_)
            | HostMsg::Drive { .. }
    )
}

/// Commands that run the g5-motion loops: they also need every robot.toml param acked.
pub fn needs_params(m: &HostMsg) -> bool {
    matches!(m, HostMsg::Leg(_) | HostMsg::Drive { .. })
}

/// Short API name of a host command (`ack` objects carry it as `cmd`).
pub fn host_name(m: &HostMsg) -> &'static str {
    match m {
        HostMsg::Hello { .. } => "hello",
        HostMsg::Heartbeat => "hb",
        HostMsg::SetMotors { .. } => "motors",
        HostMsg::Stop => "stop",
        HostMsg::SetServo { .. } => "servo",
        HostMsg::ArmPose { .. } => "arm",
        HostMsg::RequestSensors => "request_sensors",
        HostMsg::SetConfig(_) => "config",
        HostMsg::ResetEncoders => "reset_encoders",
        HostMsg::I2cScan => "i2c_scan",
        HostMsg::Probe(_) => "probe",
        HostMsg::Leg(_) => "leg",
        HostMsg::LegAbort => "leg_abort",
        HostMsg::Drive { .. } => "drive",
        HostMsg::SetParam { .. } => "set_param",
        HostMsg::GetParams => "get_params",
        HostMsg::ZeroHeading => "zero_heading",
        HostMsg::GyroCalibrate { .. } => "gyro_calibrate",
    }
}

/// How many sent commands we remember to name their Acks.
const RECENT_SEQS: usize = 64;

/// Forever: open the serial port, run a session, back off, repeat.
pub async fn supervise(sh: Arc<Shared>, mut cmds: mpsc::Receiver<HostMsg>) {
    let cfg = sh.cfg.clone();
    let mut backoff = Duration::from_millis(cfg.reopen_min_ms);
    let mut last_err = String::new();
    let spec = crate::config::LinkSpec::parse(&cfg.link).unwrap_or(crate::config::LinkSpec::Serial);
    loop {
        let opened: Result<(), String> = match &spec {
            crate::config::LinkSpec::Tcp(addr) => {
                match tokio::net::TcpStream::connect(addr).await {
                    Ok(s) => {
                        let _ = s.set_nodelay(true);
                        info!(addr, "tcp link connected (simulated ESP32)");
                        last_err.clear();
                        backoff = Duration::from_millis(cfg.reopen_min_ms);
                        let reason = run_session(s, &sh, &mut cmds).await;
                        warn!(addr, "link lost: {reason}");
                        Ok(())
                    }
                    Err(e) => Err(format!("tcp {addr}: {e}")),
                }
            }
            crate::config::LinkSpec::Serial => match g5_link::serial::open(&cfg.port, cfg.baud) {
                Ok(port) => {
                    info!(port = %cfg.port, baud = cfg.baud, "serial port open (DTR/RTS off)");
                    last_err.clear();
                    backoff = Duration::from_millis(cfg.reopen_min_ms);
                    let reason = run_session(port, &sh, &mut cmds).await;
                    warn!(port = %cfg.port, "link lost: {reason}");
                    Ok(())
                }
                Err(e) => Err(e.to_string()),
            },
        };
        match opened {
            Ok(()) => {}
            Err(msg) => {
                if msg != last_err {
                    warn!(link = %cfg.link, port = %cfg.port, "cannot open the ESP32 link: {msg} (retrying quietly)");
                    last_err = msg;
                } else {
                    debug!(link = %cfg.link, "still cannot open: {msg}");
                }
            }
        }
        sh.set_link(LinkState::Down);
        // Drop commands queued while the link was down; they are stale by now.
        while cmds.try_recv().is_ok() {}
        sleep(backoff).await;
        backoff = (backoff * 2).min(Duration::from_millis(cfg.reopen_max_ms));
    }
}

/// One session on an open stream. Returns why it ended. Generic so tests can use a duplex pipe.
pub async fn run_session<IO>(io: IO, sh: &Shared, cmds: &mut mpsc::Receiver<HostMsg>) -> RxError
where
    IO: AsyncRead + AsyncWrite,
{
    let cfg = &sh.cfg;
    let (r, w) = tokio::io::split(io);
    let mut rx: FrameRx<_, DevFrame> = FrameRx::new(r, sh.stats.clone());
    let mut tx = Sender {
        tx: FrameTx::new(w, sh.stats.clone()),
        seq: 0,
        recent: VecDeque::with_capacity(RECENT_SEQS),
    };

    let hello = HostMsg::Hello {
        proto_version: PROTO_VERSION,
        host_version: crate::host_version(),
    };
    if let Err(e) = tx.send(hello.clone()).await {
        return e.into();
    }
    let mut last_hello = Instant::now();
    let opened = Instant::now();
    let mut last_rx: Option<Instant> = None;
    let mut last_t_ms: Option<u32> = None;
    let mut motor_deadline: Option<Instant> = None;
    // robot.toml push (SetParam for every ESP32 key) after each matching Hello.
    let mut push: Option<Push> = None;
    // seq -> key of live param edits sent from the API (see live_param_ack).
    let mut live_params: HashMap<u16, Param> = HashMap::new();
    let mut last_push_end: Option<Instant> = None;
    sh.set_params_state(false, 0, Some("waiting for ESP32 hello".into()));
    let mut hb = interval(Duration::from_millis(cfg.heartbeat_ms));
    hb.set_missed_tick_behavior(MissedTickBehavior::Delay);

    loop {
        tokio::select! {
            r = rx.recv() => {
                let frame = match r { Ok(f) => f, Err(e) => return e };
                last_rx = Some(Instant::now());
                if sh.state().link != LinkState::Up {
                    info!("ESP32 link up");
                    sh.set_link(LinkState::Up);
                }
                // t_ms counts from ESP32 boot: a big step back means it rebooted.
                let rebooted = last_t_ms.is_some_and(|t| frame.t_ms.saturating_add(1000) < t);
                last_t_ms = Some(frame.t_ms);
                if rebooted {
                    warn!("ESP32 rebooted (t_ms went back to {})", frame.t_ms);
                    reboot_state(sh);
                    sh.state().proto_ok = false;
                    let _ = sh.events.send(Event::EspReset);
                    sh.set_params_state(false, 0, Some("ESP32 rebooted".into()));
                    push = None;
                }
                if let DevMsg::Ack { seq, result } = &frame.msg
                    && let Some(k) = live_params.remove(seq)
                {
                    live_param_ack(sh, k, *result);
                }
                if let DevMsg::Ack { seq, result } = &frame.msg
                    && let Some(p) = push.as_mut()
                    && let Some(q) = p.pending.remove(seq)
                {
                    p.last_progress = Instant::now();
                    if *result != AckResult::Ok {
                        // BadArgument = out of range on the ESP32: key, value and reason for the panel.
                        p.errors.push(format!("{} = {} {result:?}", q.key.name(), q.value));
                    }
                    if let Err(e) = fill_push(&mut tx, p).await { return e.into(); }
                    if p.left() == 0 {
                        finish_push(sh, p);
                        push = None;
                        last_push_end = Some(Instant::now());
                    } else {
                        sh.state().params_pending = p.left();
                    }
                }
                let lost_params = matches!(&frame.msg, DevMsg::Telemetry(t) if t.status & status::PARAMS_DEFAULT != 0);
                // Say Hello again only on a real reboot or a refusal. The ESP32 answers every
                // host Hello with a Hello, so a DevMsg::Hello counts as unrequested (= reboot)
                // only if we sent no Hello in the last second; otherwise it is the answer and
                // replying would ping-pong.
                let since = last_hello.elapsed();
                let seen = handle_dev(sh, frame, &tx.recent);
                let want_hello = match seen {
                    Seen::Hello => rebooted || since >= Duration::from_secs(1),
                    Seen::Refused => since > Duration::from_millis(200),
                    Seen::Other => rebooted && since > Duration::from_millis(200),
                };
                let (proto_ok, params_ok) = { let s = sh.state(); (s.proto_ok, s.params_ok) };
                let mut start = false;
                if matches!(seen, Seen::Hello) && proto_ok {
                    // An unrequested Hello means the ESP32 rebooted: its params are back to defaults.
                    let reboot = rebooted || since >= Duration::from_secs(1);
                    if reboot && !rebooted {
                        reboot_state(sh);
                        let _ = sh.events.send(Event::EspReset);
                    }
                    start = push.is_none() && (reboot || !params_ok);
                }
                if lost_params && proto_ok && params_ok && push.is_none()
                    && last_push_end.is_none_or(|t| t.elapsed() > Duration::from_secs(2))
                {
                    warn!("ESP32 reports default params (rebooted?): pushing robot.toml again");
                    start = true;
                }
                if start {
                    match start_push(&mut tx, sh).await {
                        Ok(p) => push = p,
                        Err(e) => return e.into(),
                    }
                }
                if want_hello {
                    if let Err(e) = tx.send(hello.clone()).await { return e.into(); }
                    last_hello = Instant::now();
                }
            }
            _ = hb.tick() => {
                if let Err(e) = tx.send(HostMsg::Heartbeat).await { return e.into(); }
                let now = Instant::now();
                // One log line per burst of undecodable bytes: ROM boot text, panic messages.
                if let Some(b) = rx.take_bad(Duration::from_millis(200)) {
                    if b.is_slow_baud_boot_text() {
                        // ROM + bootloader print at 115200; at 921600 that reads as 0x00/0x80.
                        info!(target: "esp32", "ESP32 boot text at 115200, {} bytes (ROM/bootloader)", b.bytes + b.zeros);
                    } else {
                        warn!(target: "esp32", chunks = b.chunks, bytes = b.bytes, err = ?b.last_error, "undecodable: {}", b.text);
                    }
                    // Usually the ESP32 (re)booting: its boot Hello may be inside that text. But a
                    // host Hello makes the firmware stop everything (the leg ends Aborted), so with
                    // the link up only boot text or ~300 ms without a good frame count as a reboot;
                    // one EMI-garbled frame between good ones does not (safety review (2)).
                    let boot_text = b.is_slow_baud_boot_text()
                        || ["ESP-ROM", "rst:", "boot:", "ets "].iter().any(|s| b.text.contains(s));
                    let no_good = last_rx.is_none_or(|t| now.duration_since(t) >= Duration::from_millis(300));
                    let reboot_like = !sh.state().proto_ok || boot_text || no_good;
                    if !reboot_like {
                        debug!("undecodable burst with good frames around it: no Hello (link stays up)");
                    }
                    if reboot_like && now.duration_since(last_hello) > Duration::from_millis(200) {
                        if let Err(e) = tx.send(hello.clone()).await { return e.into(); }
                        last_hello = now;
                    }
                }
                if !sh.state().proto_ok && now.duration_since(last_hello) >= Duration::from_millis(cfg.hello_retry_ms) {
                    if let Err(e) = tx.send(hello.clone()).await { return e.into(); }
                    last_hello = now;
                }
                let quiet_since = last_rx.unwrap_or(opened);
                if now.duration_since(quiet_since) >= Duration::from_millis(cfg.silent_ms)
                    && sh.state().link != LinkState::Silent
                {
                    warn!("ESP32 silent for {} ms (firmware not running? wrong baud?)", cfg.silent_ms);
                    sh.set_link(LinkState::Silent);
                }
                if let Some(p) = push.as_mut()
                    && let Err(e) = retry_push(&mut tx, p).await
                {
                    return e.into();
                }
                if let Some(p) = &push
                    && now.duration_since(p.last_progress) >= Duration::from_millis(cfg.params_ack_timeout_ms)
                {
                    let mut missing: Vec<&str> = p.pending.values().map(|q| q.key.name()).collect();
                    missing.sort_unstable();
                    let msg = format!(
                        "{} of {} params not acked after a retry: {}{}",
                        p.left(), p.total, missing.join(", "),
                        if p.queue.is_empty() { String::new() } else { format!(" (+{} not sent)", p.queue.len()) },
                    );
                    warn!("robot.toml push: {msg}");
                    sh.set_params_state(false, p.left(), Some(msg));
                    push = None;
                    last_push_end = Some(now);
                }
                if motor_deadline.is_some_and(|d| now >= d) {
                    info!("motor command expired (deadman {} ms): stopping motors", cfg.motor_timeout_ms);
                    motor_deadline = None;
                    if let Err(e) = tx.send(HostMsg::SetMotors { left: 0, right: 0 }).await { return e.into(); }
                }
            }
            _ = sh.stop_now.notified() => {
                info!("stop (API): sending Stop now");
                motor_deadline = None;
                if let Err(e) = tx.send(HostMsg::Stop).await { return e.into(); }
            }
            _ = sh.repush.notified() => {
                // A reload during a push restarts it from the new list: the old queue holds stale
                // values that would overwrite the reloaded ones (safety review (4)).
                if sh.state().proto_ok {
                    if push.is_some() {
                        info!("robot.toml reloaded mid-push: restarting the push with the new values");
                    } else {
                        info!("robot.toml reloaded: pushing params again");
                    }
                    match start_push(&mut tx, sh).await {
                        Ok(p) => push = p,
                        Err(e) => return e.into(),
                    }
                }
            }
            Some(cmd) = cmds.recv() => {
                if is_motion(&cmd) && !sh.state().proto_ok {
                    warn!(?cmd, "motion refused: no matching Hello from the ESP32 yet");
                    refuse_leg(sh, &cmd);
                    continue;
                }
                if needs_params(&cmd) && cfg.require_params && !sh.state().params_ok {
                    warn!(?cmd, "leg/drive refused: robot.toml params not all acked by the ESP32");
                    refuse_leg(sh, &cmd);
                    continue;
                }
                // A live param edit during a push: the queued / in-flight copies of that key carry
                // the old value (a retry or a later send would undo the edit). Update them.
                if let (HostMsg::SetParam { key, value }, Some(p)) = (&cmd, push.as_mut()) {
                    for q in p.queue.iter_mut().filter(|q| q.0 == *key) {
                        q.1 = *value;
                    }
                    for q in p.pending.values_mut().filter(|q| q.key == *key) {
                        q.value = *value;
                    }
                }
                if !matches!(cmd, HostMsg::SetMotors { .. } | HostMsg::Drive { .. } | HostMsg::Heartbeat) {
                    let _ = sh.events.send(Event::Sent(json!({"t": "cmd", "cmd": host_name(&cmd), "msg": format!("{cmd:?}")})));
                }
                let cmd = match cmd {
                    HostMsg::SetMotors { left, right } => {
                        let (l, r) = (left.clamp(-MOTOR_FULL, MOTOR_FULL), right.clamp(-MOTOR_FULL, MOTOR_FULL));
                        motor_deadline = (l != 0 || r != 0)
                            .then(|| Instant::now() + Duration::from_millis(cfg.motor_timeout_ms));
                        HostMsg::SetMotors { left: l, right: r }
                    }
                    HostMsg::Stop => { motor_deadline = None; HostMsg::Stop }
                    other => other,
                };
                let live_key = match &cmd { HostMsg::SetParam { key, .. } => Some(*key), _ => None };
                if let HostMsg::Leg(l) = &cmd {
                    let mut s = sh.state();
                    s.leg_in_flight = Some(l.id);
                    s.leg_start_enc = s.telemetry.as_ref().map(|(t, _)| t.enc);
                }
                if let Err(e) = tx.send(cmd).await { return e.into(); }
                if let Some(k) = live_key {
                    live_params.insert(tx.seq, k);
                }
            }
        }
    }
}

/// ESP32 rebooted: work out how far the dropped leg had travelled (encoders, before the reset),
/// then forget the old telemetry (its yaw belongs to the old heading frame: audit L2) and the leg.
fn reboot_state(sh: &Shared) {
    let mm_per_count = |d: Param, c: Param| {
        let l = sh.esp_params();
        let get = |p: Param| {
            l.iter()
                .find(|(k, _)| *k == p)
                .map_or(p.default_value(), |e| e.1)
        };
        std::f32::consts::PI * get(d) / get(c).max(1.0)
    };
    let (ml, mr) = (
        mm_per_count(
            Param::DriveWheelDiameterLeftMm,
            Param::DriveCountsPerRevLeft,
        ),
        mm_per_count(
            Param::DriveWheelDiameterRightMm,
            Param::DriveCountsPerRevRight,
        ),
    );
    let mut s = sh.state();
    s.reset_travel_mm = match (s.leg_in_flight, s.leg_start_enc, s.telemetry.as_ref()) {
        (Some(_), Some(e0), Some((t, _))) => {
            Some(((t.enc[0] - e0[0]) as f32 * ml + (t.enc[1] - e0[1]) as f32 * mr) / 2.0)
        }
        _ => None,
    };
    s.telemetry = None;
    s.leg_in_flight = None;
    s.api_fwd_leg = None;
    s.leg_start_enc = None;
}

/// The Ack of a live param edit (api param_set): Ok forgets the undo copy; anything else puts the
/// robot.toml and ESP32-list values back and tells the panels (a refused value is never stored).
fn live_param_ack(sh: &Shared, key: Param, result: AckResult) {
    let undo = sh
        .param_undo
        .lock()
        .unwrap_or_else(|p| p.into_inner())
        .remove(&key);
    if result == AckResult::Ok {
        return;
    }
    let Some((old_store, old_f)) = undo else {
        return;
    };
    if let Some(e) = sh
        .esp_params
        .lock()
        .unwrap_or_else(|p| p.into_inner())
        .iter_mut()
        .find(|(k, _)| *k == key)
    {
        e.1 = old_f;
    }
    if let Some(store) = sh.params().as_mut() {
        let back = old_store.unwrap_or_else(|| json!(old_f));
        let _ = store.set(key.name(), &back);
    }
    warn!(
        key = key.name(),
        ?result,
        "ESP32 refused a live param edit: robot.toml value put back"
    );
    let _ = sh.events.send(Event::Push(json!({
        "t": "error", "cmd": "param", "key": key.name(),
        "msg": format!("param {}: refused by the ESP32 ({result:?}): not stored, old value {old_f} kept", key.name()),
    })));
}

/// An in-flight robot.toml push.
/// SetParams in flight at once: the ESP32's TX queue (one Ack each) must never overflow.
const PUSH_WINDOW: usize = 8;
/// A SetParam with no Ack after this long is sent once more.
const PUSH_RETRY_MS: u64 = 300;

struct Pending {
    key: Param,
    value: f32,
    sent: Instant,
    tries: u8,
}

struct Push {
    /// Not sent yet.
    queue: VecDeque<(Param, f32)>,
    /// seq -> SetParam in flight.
    pending: HashMap<u16, Pending>,
    /// Last Ack (the timeout counts from here, so a long list is fine).
    last_progress: Instant,
    total: usize,
    errors: Vec<String>,
}

impl Push {
    fn left(&self) -> usize {
        self.pending.len() + self.queue.len()
    }
}

/// Keep up to PUSH_WINDOW SetParams in flight.
async fn fill_push<W: AsyncWrite + Unpin>(tx: &mut Sender<W>, p: &mut Push) -> std::io::Result<()> {
    while p.pending.len() < PUSH_WINDOW {
        let Some((key, value)) = p.queue.pop_front() else {
            break;
        };
        tx.send(HostMsg::SetParam { key, value }).await?;
        p.pending.insert(
            tx.seq,
            Pending {
                key,
                value,
                sent: Instant::now(),
                tries: 0,
            },
        );
    }
    Ok(())
}

/// Send each SetParam without an Ack after PUSH_RETRY_MS once more.
async fn retry_push<W: AsyncWrite + Unpin>(
    tx: &mut Sender<W>,
    p: &mut Push,
) -> std::io::Result<()> {
    let now = Instant::now();
    let stale: Vec<u16> = p
        .pending
        .iter()
        .filter(|(_, q)| {
            q.tries == 0 && now.duration_since(q.sent) >= Duration::from_millis(PUSH_RETRY_MS)
        })
        .map(|(s, _)| *s)
        .collect();
    for s in stale {
        if let Some(mut q) = p.pending.remove(&s) {
            warn!(
                key = q.key.name(),
                "robot.toml push: no Ack, sending once more"
            );
            tx.send(HostMsg::SetParam {
                key: q.key,
                value: q.value,
            })
            .await?;
            q.tries = 1;
            q.sent = now;
            p.pending.insert(tx.seq, q);
        }
    }
    Ok(())
}

/// Send SetParam for every ESP32-side robot.toml value. None = nothing to push (reason in status).
async fn start_push<W: AsyncWrite + Unpin>(
    tx: &mut Sender<W>,
    sh: &Shared,
) -> std::io::Result<Option<Push>> {
    let feats = sh.state().esp_features;
    if feats & features::MOTION == 0 {
        sh.set_params_state(
            false,
            0,
            Some(format!(
                "ESP32 firmware without motion (features {feats:#x}): flash a motion build"
            )),
        );
        return Ok(None);
    }
    let list = sh.esp_params();
    if list.is_empty() {
        sh.set_params_state(false, 0, Some("no robot.toml loaded".into()));
        return Ok(None);
    }
    let mut p = Push {
        queue: list.iter().copied().collect(),
        pending: HashMap::with_capacity(PUSH_WINDOW),
        last_progress: Instant::now(),
        total: list.len(),
        errors: Vec::new(),
    };
    fill_push(tx, &mut p).await?;
    info!(
        n = list.len(),
        "robot.toml: pushed params to the ESP32, waiting for acks"
    );
    sh.set_params_state(
        false,
        list.len(),
        Some(format!("pushing {} params", list.len())),
    );
    Ok(Some(p))
}

fn finish_push(sh: &Shared, p: &Push) {
    if p.errors.is_empty() {
        info!(
            n = p.total,
            "robot.toml: all params acked, legs/drive allowed"
        );
        sh.set_params_state(true, 0, None);
    } else {
        let msg = format!(
            "ESP32 refused {} params: {}",
            p.errors.len(),
            p.errors.join(", ")
        );
        warn!("robot.toml push: {msg}");
        sh.set_params_state(false, 0, Some(msg));
    }
}

struct Sender<W> {
    tx: FrameTx<W>,
    seq: u16,
    /// (seq, command name) of recent non-heartbeat frames, newest last.
    recent: VecDeque<(u16, &'static str)>,
}

impl<W: AsyncWrite + Unpin> Sender<W> {
    async fn send(&mut self, msg: HostMsg) -> std::io::Result<()> {
        self.seq = self.seq.wrapping_add(1);
        if !matches!(msg, HostMsg::Heartbeat) {
            if self.recent.len() == RECENT_SEQS {
                self.recent.pop_front();
            }
            self.recent.push_back((self.seq, host_name(&msg)));
        }
        self.tx.send(&HostFrame { seq: self.seq, msg }).await
    }
}

/// A Leg robotd will not send is reported back as LegDone Refused (the runner must not wait
/// for its timeout + watchdog).
fn refuse_leg(sh: &Shared, cmd: &HostMsg) {
    if let HostMsg::Leg(l) = cmd {
        let _ = sh.events.send(Event::Push(json!({
            "t": "leg_done", "id": l.id, "result": "Refused", "dist_mm": 0, "yaw_deg": 0.0, "ms": 0,
            "reason": "not sent: ESP32 link or params not ready",
        })));
        let _ = sh.events.send(Event::LegDone {
            id: l.id,
            result: g5_protocol::LegResult::Refused,
            dist_mm: 0,
            yaw_cdeg: 0,
            ms: 0,
        });
    }
}

/// What `handle_dev` saw that matters for the handshake.
enum Seen {
    /// DevMsg::Hello (an answer to ours, or unprompted after a reboot).
    Hello,
    /// Fault MotionRefused: the ESP32 has not seen our Hello.
    Refused,
    Other,
}

/// Apply one message from the ESP32.
fn handle_dev(sh: &Shared, f: DevFrame, recent: &VecDeque<(u16, &'static str)>) -> Seen {
    // Structured copies for API `logs` subscribers (the web panel); logging below is unchanged.
    match &f.msg {
        DevMsg::Fault { code, detail } => {
            let mut v = json!({"t": "fault", "t_ms": f.t_ms, "code": format!("{code:?}"), "detail": detail});
            if *code == FaultCode::NotBuiltIn {
                v["feature"] = json!(crate::api::feature_name(u32::from(*detail)));
            }
            let _ = sh.events.send(Event::Dev(v));
        }
        DevMsg::Ack { seq, result } => {
            let cmd = recent.iter().rev().find(|(s, _)| s == seq).map(|(_, n)| *n);
            // Ok acks of the 10 Hz motor stream and of our Hellos are noise; the rest is news.
            let routine = matches!(
                cmd,
                None | Some("motors") | Some("hello") | Some("drive") | Some("set_param")
            );
            if *result != AckResult::Ok || !routine {
                let _ = sh.events.send(Event::Dev(json!({
                    "t": "ack", "t_ms": f.t_ms, "seq": seq, "cmd": cmd, "result": format!("{result:?}"),
                })));
            }
        }
        DevMsg::I2cScan { bus, mux_ch, addrs } => {
            let _ = sh.events.send(Event::Dev(json!({
                "t": "i2c_scan", "t_ms": f.t_ms, "bus": bus, "mux_ch": mux_ch,
                "addrs": addrs.as_slice(),
                "hex": addrs.iter().map(|a| format!("0x{a:02x}")).collect::<Vec<_>>(),
            })));
        }
        _ => {}
    }
    match f.msg {
        DevMsg::Hello {
            proto_version,
            fw_version,
            features,
        } => {
            let ok = proto_version == PROTO_VERSION;
            {
                let mut s = sh.state();
                s.proto_ok = ok;
                s.esp_fw = Some(fw_version);
                s.esp_features = features;
                s.servo_fault = false;
            }
            let fw = format!(
                "{}.{}.{}",
                fw_version.major, fw_version.minor, fw_version.patch
            );
            if ok {
                info!(
                    fw,
                    features = format_args!("{features:#x}"),
                    "ESP32 hello, protocol v{proto_version}"
                );
            } else {
                error!(
                    fw,
                    "ESP32 protocol v{proto_version} != ours v{PROTO_VERSION}: motion refused until both are rebuilt"
                );
            }
            return Seen::Hello;
        }
        DevMsg::Telemetry(t) => {
            sh.state().telemetry = Some((t.clone(), Instant::now()));
            crate::colour::on_telemetry(sh, &t);
            let _ = sh.events.send(Event::Telemetry(t));
        }
        DevMsg::Log { level, text } => {
            // Probe results (design notes) are Log lines starting with "probe": always at
            // least info, whatever level the firmware gave them.
            let probe = text.starts_with("probe");
            let name = match level {
                LogLevel::Error => "error",
                LogLevel::Warn => "warn",
                LogLevel::Info => "info",
                LogLevel::Debug if probe => "info",
                LogLevel::Debug => "debug",
                LogLevel::Trace if probe => "info",
                LogLevel::Trace => "trace",
            };
            match name {
                "error" => error!(target: "esp32", t_ms = f.t_ms, "{text}"),
                "warn" => warn!(target: "esp32", t_ms = f.t_ms, "{text}"),
                "info" => info!(target: "esp32", t_ms = f.t_ms, "{text}"),
                "debug" => debug!(target: "esp32", t_ms = f.t_ms, "{text}"),
                _ => tracing::trace!(target: "esp32", t_ms = f.t_ms, "{text}"),
            }
            let _ = sh.events.send(Event::EspLog {
                level: name,
                t_ms: f.t_ms,
                text: text.as_str().to_string(),
            });
        }
        DevMsg::Fault {
            code: FaultCode::MotionRefused,
            detail,
        } => {
            warn!(
                t_ms = f.t_ms,
                detail, "ESP32 refused motion (no Hello from us?): re-sending Hello"
            );
            sh.state().proto_ok = false;
            return Seen::Refused;
        }
        DevMsg::Fault {
            code: FaultCode::ServoDriverInit,
            detail,
        } => {
            warn!(
                t_ms = f.t_ms,
                detail, "ESP32: servo driver (PCA9685) failed to start: arm unavailable"
            );
            sh.state().servo_fault = true;
            let _ = sh.events.send(Event::EspLog {
                level: "warn",
                t_ms: f.t_ms,
                text: format!("fault ServoDriverInit detail={detail}"),
            });
        }
        DevMsg::Fault {
            code: FaultCode::WatchdogTimeout,
            detail,
        } => warn!(
            t_ms = f.t_ms,
            detail,
            "ESP32 watchdog tripped: motors stopped, servos limp (next motion command resumes)"
        ),
        DevMsg::Fault { code, detail } => {
            warn!(t_ms = f.t_ms, ?code, detail, "ESP32 fault");
            let _ = sh.events.send(Event::EspLog {
                level: "warn",
                t_ms: f.t_ms,
                text: format!("fault {code:?} detail={detail}"),
            });
        }
        DevMsg::Ack {
            seq,
            result: AckResult::Ok,
        } => tracing::trace!(seq, "ack"),
        DevMsg::Ack { seq, result } => warn!(seq, ?result, "ESP32 did not accept command"),
        DevMsg::I2cScan { bus, mux_ch, addrs } => {
            info!(bus, ?mux_ch, addrs = ?addrs.as_slice(), "I2C scan")
        }
        DevMsg::LegDone {
            id,
            result,
            dist_mm,
            yaw_cdeg,
            ms,
        } => {
            info!(id, ?result, dist_mm, yaw_cdeg, ms, "leg done");
            {
                let mut s = sh.state();
                if s.leg_in_flight == Some(id) {
                    s.leg_in_flight = None;
                }
                if s.api_fwd_leg == Some(id) {
                    s.api_fwd_leg = None;
                }
            }
            let _ = sh.events.send(Event::Push(json!({
                "t": "leg_done", "id": id, "result": format!("{result:?}"), "dist_mm": dist_mm,
                "yaw_deg": yaw_cdeg as f64 / 100.0, "ms": ms, "t_ms": f.t_ms,
            })));
            let _ = sh.events.send(Event::LegDone {
                id,
                result,
                dist_mm,
                yaw_cdeg,
                ms,
            });
        }
        DevMsg::Param { key, value } => {
            debug!(key = key.name(), value, "ESP32 param");
            {
                let mut s = sh.state();
                s.dev_params.insert(key.name().to_string(), value);
                // The too-close status follows what the ESP32 really has, whoever set it.
                if key == Param::SafetyTooCloseEnable {
                    s.interlock_too_close = value >= 0.5;
                }
            }
            let _ = sh.events.send(Event::Dev(json!({
                "t": "dev_param", "t_ms": f.t_ms, "key": key.name(), "value": value,
            })));
        }
        // New variants added to g5-protocol later land here until robotd handles them.
        #[allow(unreachable_patterns)]
        other => debug!(?other, "unhandled ESP32 message"),
    }
    Seen::Other
}
