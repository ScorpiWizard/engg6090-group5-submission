//! Run recorder: one folder per run under the run dir (`/var/lib/g5/runs` on the Pi,
//! `G5_RUN_DIR` elsewhere):
//! - `meta.json`: id, kind, mode, label, route, times, result, robot.toml copy + sha256, route
//!   text, git rev, host, counts. Written at start (result "running") and rewritten at close.
//! - `events.jsonl`: one JSON object per line, each with `ts` (s since robotd start) and `wall`
//!   (ISO-8601 UTC). Gzipped to `events.jsonl.gz` on close.
//! - `frames/`: created empty; vision writes JPEGs there.
//!
//! `RunHandle::event` never blocks: lines go through a bounded queue to a writer thread,
//! and a full queue drops (and counts) the event. The file is flushed every second, so a
//! power cut loses at most ~1 s.
use std::collections::HashSet;
use std::fs::File;
use std::io::{self, BufWriter, Write};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::mpsc::{self, RecvTimeoutError, SyncSender, TrySendError};
use std::sync::{Arc, Mutex};
use std::thread::JoinHandle;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use serde::Serialize;
use serde_json::{Map, Value, json};

/// Run dir on the Pi.
pub const DEFAULT_RUN_DIR: &str = "/var/lib/g5/runs";
pub const ENV_RUN_DIR: &str = "G5_RUN_DIR";
/// Queue between `event` callers and the writer thread.
pub const QUEUE_CAP: usize = 4096;
const FLUSH_EVERY: Duration = Duration::from_secs(1);
/// Per-run size cap (events + frames). Over it, the oldest frames are deleted.
pub const DEFAULT_MAX_BYTES: u64 = 200 * 1024 * 1024;
/// How often the writer thread checks the size cap.
pub const CAP_CHECK_EVERY: Duration = Duration::from_secs(5);
/// meta.json result of a run stopped by ENOSPC.
pub const DISK_FULL: &str = "disk_full";
const META: &str = "meta.json";
const EVENTS: &str = "events.jsonl";
const EVENTS_GZ: &str = "events.jsonl.gz";
const FRAMES: &str = "frames";

/// `G5_RUN_DIR` if set, else `/var/lib/g5/runs`.
pub fn default_run_dir() -> PathBuf {
    std::env::var_os(ENV_RUN_DIR)
        .filter(|v| !v.is_empty())
        .map(PathBuf::from)
        .unwrap_or_else(|| PathBuf::from(DEFAULT_RUN_DIR))
}

/// What a run is, given at start.
#[derive(Debug, Clone, Default)]
pub struct StartInfo {
    /// "run" (scripted maze run) or "drive" (free driving with recording on).
    pub kind: String,
    /// "auto" | "assisted" | "manual".
    pub mode: String,
    pub label: String,
    /// Route name, e.g. "default".
    pub route: Option<String>,
    pub robot_toml_path: Option<PathBuf>,
    /// robot.toml text as used by this run (e.g. `ParamStore::text()`). If None but the path
    /// is given, the file is read.
    pub robot_toml_text: Option<String>,
    pub route_toml_text: Option<String>,
}

/// One row of `Recorder::list`.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct RunInfo {
    pub id: String,
    pub kind: String,
    pub mode: String,
    pub label: String,
    /// ISO-8601 UTC start time.
    pub start: String,
    pub duration_s: Option<f64>,
    /// As given to `close`; "running" while open; "interrupted" if never closed.
    pub result: String,
    pub bytes: u64,
}

/// Returned by `RunHandle::close`.
#[derive(Debug, Clone, Serialize)]
pub struct RunSummary {
    pub id: String,
    pub dir: PathBuf,
    pub result: String,
    pub duration_s: f64,
    pub events: u64,
    pub dropped: u64,
    pub bytes: u64,
    /// `events.jsonl.gz`, or `events.jsonl` if gzip failed (the error is in meta "gzip_error").
    pub events_file: PathBuf,
}

#[derive(Debug)]
pub struct Recorder {
    base: PathBuf,
    t0: Instant,
    queue_cap: usize,
    max_bytes: u64,
    cap_check: Duration,
    active: Arc<Mutex<HashSet<String>>>,
}

impl Recorder {
    /// `base` = run dir; `t0` = robotd start (all `ts` are seconds since it).
    pub fn new(base: impl Into<PathBuf>, t0: Instant) -> Self {
        Self {
            base: base.into(),
            t0,
            queue_cap: QUEUE_CAP,
            max_bytes: DEFAULT_MAX_BYTES,
            cap_check: CAP_CHECK_EVERY,
            active: Arc::default(),
        }
    }

    /// Per-run size cap in bytes (default 200 MB). Over it, the oldest `frames/` files are
    /// deleted (events keep going).
    pub fn with_max_bytes(mut self, max_bytes: u64) -> Self {
        self.max_bytes = max_bytes;
        self
    }

    /// How often the size cap is checked (default 5 s; tests use less).
    pub fn with_cap_check(mut self, every: Duration) -> Self {
        self.cap_check = every;
        self
    }

    /// Change the queue size (tests).
    pub fn with_queue_cap(mut self, cap: usize) -> Self {
        self.queue_cap = cap.max(1);
        self
    }

    pub fn base(&self) -> &Path {
        &self.base
    }

    /// Seconds since `t0`, rounded to ms.
    pub fn ts(&self) -> f64 {
        ts_of(self.t0, Instant::now())
    }

    /// Create the run folder, write meta.json (result "running"), start the writer thread.
    pub fn start(&self, info: StartInfo) -> io::Result<RunHandle> {
        std::fs::create_dir_all(&self.base)?;
        let now_wall = SystemTime::now();
        let now = Instant::now();
        let stem = format!("{}-{}", stamp_utc(now_wall), safe_name(&info.mode));
        let (id, dir) = create_unique_dir(&self.base, &stem)?;
        std::fs::create_dir(dir.join(FRAMES))?;
        let file = File::create(dir.join(EVENTS))?;

        let robot_text = info.robot_toml_text.clone().or_else(|| {
            info.robot_toml_path
                .as_ref()
                .and_then(|p| std::fs::read_to_string(p).ok())
        });
        let robot_toml = if robot_text.is_some() || info.robot_toml_path.is_some() {
            json!({
                "path": info.robot_toml_path.as_ref().map(|p| p.display().to_string()),
                "sha256": robot_text.as_ref().map(crate::params::sha256_hex),
                "text": robot_text,
            })
        } else {
            Value::Null
        };
        let mut base_meta = Map::new();
        for (k, v) in [
            ("id", json!(id)),
            ("kind", json!(info.kind)),
            ("mode", json!(info.mode)),
            ("label", json!(info.label)),
            ("route", json!(info.route)),
            ("start_wall", json!(iso_utc(now_wall))),
            ("start_ts", json!(ts_of(self.t0, now))),
            ("robot_toml", robot_toml),
            ("route_toml", json!(info.route_toml_text)),
            ("git_rev", json!(git_rev())),
            ("host", json!(hostname())),
            ("robotd_version", json!(env!("CARGO_PKG_VERSION"))),
        ] {
            base_meta.insert(k.into(), v);
        }

        let counters = Arc::new(Counters::default());
        let (tx, rx) = mpsc::sync_channel(self.queue_cap);
        let c2 = counters.clone();
        let wcfg = WriterCfg {
            t0: self.t0,
            frames: dir.join(FRAMES),
            max_bytes: self.max_bytes,
            cap_check: self.cap_check,
        };
        let writer = std::thread::Builder::new()
            .name(format!("rec-{id}"))
            .spawn(move || writer_loop(file, rx, &wcfg, &c2))?;

        self.active.lock().unwrap().insert(id.clone());
        let h = RunHandle {
            id,
            dir,
            t0: self.t0,
            start: now,
            tx: Some(tx),
            writer: Some(writer),
            counters,
            base_meta,
            extra: Mutex::new(Map::new()),
            active: self.active.clone(),
        };
        h.write_meta("running", None, Map::new())?;
        Ok(h)
    }

    /// All runs, newest first, from each folder's meta.json (folders without a readable meta
    /// are skipped). A "running" run that no handle of this recorder owns is "interrupted".
    pub fn list(&self) -> Vec<RunInfo> {
        let Ok(rd) = std::fs::read_dir(&self.base) else {
            return Vec::new();
        };
        let active = self.active.lock().unwrap().clone();
        let mut out: Vec<RunInfo> = rd
            .flatten()
            .filter(|e| e.path().is_dir())
            .filter_map(|e| {
                let dir = e.path();
                let text = std::fs::read_to_string(dir.join(META)).ok()?;
                let m: Value = serde_json::from_str(&text).ok()?;
                let s = |k: &str| m.get(k).and_then(Value::as_str).unwrap_or("").to_string();
                let id = m.get("id").and_then(Value::as_str)?.to_string();
                let mut result = s("result");
                let mut bytes = m.get("bytes").and_then(Value::as_u64);
                if result == "running" {
                    if !active.contains(&id) {
                        result = "interrupted".into();
                    }
                    bytes = None;
                }
                Some(RunInfo {
                    kind: s("kind"),
                    mode: s("mode"),
                    label: s("label"),
                    start: s("start_wall"),
                    duration_s: m.get("duration_s").and_then(Value::as_f64),
                    result,
                    bytes: bytes.unwrap_or_else(|| dir_bytes(&dir)),
                    id,
                })
            })
            .collect();
        out.sort_by(|a, b| b.start.cmp(&a.start).then_with(|| b.id.cmp(&a.id)));
        out
    }
}

#[derive(Debug, Default)]
struct Counters {
    events: AtomicU64,
    dropped: AtomicU64,
    bytes: AtomicU64,
    frames_pruned: AtomicU64,
    /// Set once when the writer hits an io error: "disk_full" or "io_error: <text>".
    failed: std::sync::OnceLock<String>,
}

enum Msg {
    Event(Value, Instant, SystemTime),
    /// Test hook: act as if the next write failed with this error.
    Fail(io::ErrorKind),
    Close,
}

/// An open run. Share it behind a lock; `event` and `set_meta` take `&self`.
/// Dropped without `close`: the writer flushes and stops, meta stays "running" and the run
/// lists as "interrupted".
pub struct RunHandle {
    id: String,
    dir: PathBuf,
    t0: Instant,
    start: Instant,
    tx: Option<SyncSender<Msg>>,
    writer: Option<JoinHandle<io::Result<()>>>,
    counters: Arc<Counters>,
    base_meta: Map<String, Value>,
    extra: Mutex<Map<String, Value>>,
    active: Arc<Mutex<HashSet<String>>>,
}

impl std::fmt::Debug for RunHandle {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("RunHandle")
            .field("id", &self.id)
            .field("dir", &self.dir)
            .finish_non_exhaustive()
    }
}

impl RunHandle {
    pub fn id(&self) -> &str {
        &self.id
    }

    pub fn dir(&self) -> &Path {
        &self.dir
    }

    pub fn frames_dir(&self) -> PathBuf {
        self.dir.join(FRAMES)
    }

    /// Seconds since the run started.
    pub fn elapsed_s(&self) -> f64 {
        self.start.elapsed().as_secs_f64()
    }

    /// Queue one line. Never blocks; when the queue is full the event is dropped and counted.
    /// `ts` and `wall` are added (time of this call) unless the object has them. A non-object
    /// value is wrapped as `{"t":"raw","v":...}`.
    pub fn event(&self, v: Value) {
        let Some(tx) = &self.tx else { return };
        match tx.try_send(Msg::Event(v, Instant::now(), SystemTime::now())) {
            Ok(()) => {}
            Err(TrySendError::Full(_)) | Err(TrySendError::Disconnected(_)) => {
                self.counters.dropped.fetch_add(1, Ordering::Relaxed);
            }
        }
    }

    /// The writer hit an io error and stopped: "disk_full" or "io_error: <text>". The run
    /// should be closed (its result becomes this).
    pub fn failed(&self) -> Option<String> {
        self.counters.failed.get().cloned()
    }

    /// Test hook: make the writer fail as if a write returned `kind` (e.g. StorageFull).
    #[doc(hidden)]
    pub fn inject_write_error(&self, kind: io::ErrorKind) {
        if let Some(tx) = &self.tx {
            let _ = tx.send(Msg::Fail(kind));
        }
    }

    /// Extra meta.json field, written at close (e.g. `red_wait_s`). Core fields (id, result,
    /// times, counts...) cannot be overridden.
    pub fn set_meta(&self, key: &str, v: Value) {
        self.extra.lock().unwrap().insert(key.to_string(), v);
    }

    /// Lines written / dropped so far.
    pub fn counts(&self) -> (u64, u64) {
        (
            self.counters.events.load(Ordering::Relaxed),
            self.counters.dropped.load(Ordering::Relaxed),
        )
    }

    /// Stop the writer (all queued lines are written), gzip events.jsonl, write the final
    /// meta.json with `result` (e.g. "done", "failed", "stopped"). This blocks (thread join,
    /// fsync, gzip: up to ~1 s for a long run on an SD card); from async code call it in
    /// `spawn_blocking`. If the writer failed (see `failed`), the result is that failure and the
    /// requested one is kept as `requested_result`; after a disk-full error no gzip is tried.
    pub fn close(mut self, result: &str) -> io::Result<RunSummary> {
        if let Some(tx) = self.tx.take() {
            let _ = tx.send(Msg::Close);
        }
        let writer_err = match self.writer.take().map(|w| w.join()) {
            Some(Ok(Ok(()))) | None => None,
            Some(Ok(Err(e))) => Some(e.to_string()),
            Some(Err(_)) => Some("writer thread panicked".to_string()),
        };
        let duration_s = round3(self.start.elapsed().as_secs_f64());
        let plain = self.dir.join(EVENTS);
        let gz = self.dir.join(EVENTS_GZ);
        let mut extra = Map::new();
        if let Some(e) = writer_err {
            extra.insert("writer_error".into(), json!(e));
        }
        let failed = self.failed();
        let result = match &failed {
            Some(f) => {
                extra.insert("requested_result".into(), json!(result));
                f.as_str()
            }
            None => result,
        };
        let gz_res = if failed.as_deref() == Some(DISK_FULL) {
            Err(io::Error::other("skipped: disk full"))
        } else {
            gzip_file(&plain, &gz)
        };
        let events_file = match gz_res {
            Ok(()) => {
                std::fs::remove_file(&plain)?;
                gz
            }
            Err(e) => {
                let _ = std::fs::remove_file(self.dir.join(format!("{EVENTS_GZ}.tmp")));
                extra.insert("gzip_error".into(), json!(e.to_string()));
                plain
            }
        };
        let bytes = dir_bytes(&self.dir);
        self.write_meta(result, Some(duration_s), extra)?;
        let (events, dropped) = self.counts();
        Ok(RunSummary {
            id: self.id.clone(),
            dir: self.dir.clone(),
            result: result.to_string(),
            duration_s,
            events,
            dropped,
            bytes,
            events_file,
        })
    }

    fn write_meta(
        &self,
        result: &str,
        duration_s: Option<f64>,
        more: Map<String, Value>,
    ) -> io::Result<()> {
        let mut m = self.extra.lock().unwrap().clone();
        m.extend(more);
        m.extend(self.base_meta.clone());
        let (events, dropped) = self.counts();
        let end_wall = duration_s.map(|_| iso_utc(SystemTime::now()));
        let bytes = duration_s.map(|_| dir_bytes(&self.dir));
        for (k, v) in [
            ("end_wall", json!(end_wall)),
            (
                "end_ts",
                json!(duration_s.map(|_| ts_of(self.t0, Instant::now()))),
            ),
            ("duration_s", json!(duration_s)),
            ("result", json!(result)),
            ("events", json!(events)),
            ("dropped", json!(dropped)),
            ("bytes", json!(bytes)),
            (
                "frames_pruned",
                json!(self.counters.frames_pruned.load(Ordering::Relaxed)),
            ),
        ] {
            m.insert(k.into(), v);
        }
        let m = Value::Object(m);
        let text = serde_json::to_string_pretty(&m).map_err(io::Error::other)?;
        let path = self.dir.join(META);
        match crate::params::write_atomic(&path, text.as_bytes()) {
            Ok(()) => Ok(()),
            // Disk full: no room for a temp copy. Overwrite in place, compact (smaller than
            // the pretty start copy whose blocks the truncate frees).
            Err(e) => {
                let compact = serde_json::to_string(&m).map_err(io::Error::other)?;
                std::fs::write(&path, compact).map_err(|_| e)
            }
        }
    }
}

impl Drop for RunHandle {
    fn drop(&mut self) {
        if let Ok(mut a) = self.active.lock() {
            a.remove(&self.id);
        }
    }
}

struct WriterCfg {
    t0: Instant,
    frames: PathBuf,
    max_bytes: u64,
    cap_check: Duration,
}

/// Runs until Close (or every handle is gone). On an io error the file is closed, the failure
/// recorded in `c.failed`, and the rest of the queue is drained as dropped events.
fn writer_loop(
    file: File,
    rx: mpsc::Receiver<Msg>,
    cfg: &WriterCfg,
    c: &Counters,
) -> io::Result<()> {
    let res = write_events(file, &rx, cfg, c);
    if let Err(e) = &res {
        let reason = fail_reason(e);
        tracing::warn!("recorder: writing events failed ({e}); recording stops: {reason}");
        let _ = c.failed.set(reason);
        loop {
            match rx.recv() {
                Ok(Msg::Event(..)) => {
                    c.dropped.fetch_add(1, Ordering::Relaxed);
                }
                Ok(Msg::Fail(_)) => {}
                Ok(Msg::Close) | Err(_) => break,
            }
        }
    }
    res
}

fn fail_reason(e: &io::Error) -> String {
    if e.kind() == io::ErrorKind::StorageFull || e.raw_os_error() == Some(28) {
        DISK_FULL.to_string()
    } else {
        format!("io_error: {e}")
    }
}

fn write_events(
    file: File,
    rx: &mpsc::Receiver<Msg>,
    cfg: &WriterCfg,
    c: &Counters,
) -> io::Result<()> {
    let mut w = BufWriter::with_capacity(64 * 1024, file);
    let mut last_flush = Instant::now();
    let mut last_cap = Instant::now();
    let mut cap_logged = false;
    let mut line = Vec::with_capacity(512);
    loop {
        let wait = FLUSH_EVERY
            .saturating_sub(last_flush.elapsed())
            .min(cfg.cap_check.saturating_sub(last_cap.elapsed()));
        match rx.recv_timeout(wait) {
            Ok(Msg::Event(v, at, wall)) => {
                let mut obj = match v {
                    Value::Object(o) => o,
                    other => {
                        let mut o = Map::new();
                        o.insert("t".into(), json!("raw"));
                        o.insert("v".into(), other);
                        o
                    }
                };
                obj.entry("ts").or_insert_with(|| json!(ts_of(cfg.t0, at)));
                obj.entry("wall").or_insert_with(|| json!(iso_utc(wall)));
                line.clear();
                serde_json::to_writer(&mut line, &obj).map_err(io::Error::other)?;
                line.push(b'\n');
                w.write_all(&line)?;
                c.events.fetch_add(1, Ordering::Relaxed);
                c.bytes.fetch_add(line.len() as u64, Ordering::Relaxed);
            }
            Ok(Msg::Fail(kind)) => return Err(io::Error::new(kind, "injected write error")),
            Ok(Msg::Close) | Err(RecvTimeoutError::Disconnected) => break,
            Err(RecvTimeoutError::Timeout) => {}
        }
        if last_flush.elapsed() >= FLUSH_EVERY {
            w.flush()?;
            last_flush = Instant::now();
        }
        if last_cap.elapsed() >= cfg.cap_check {
            last_cap = Instant::now();
            let n = prune_frames(&cfg.frames, c.bytes.load(Ordering::Relaxed), cfg.max_bytes);
            if n > 0 {
                c.frames_pruned.fetch_add(n, Ordering::Relaxed);
                if !cap_logged {
                    cap_logged = true;
                    tracing::warn!(
                        "recorder: run over {} bytes, deleting the oldest frames (logged once)",
                        cfg.max_bytes
                    );
                }
            }
        }
    }
    w.flush()?;
    w.into_inner().map_err(|e| e.into_error())?.sync_all()
}

/// Delete the oldest files in `frames` until events + frames <= `max_bytes`. Returns how many.
fn prune_frames(frames: &Path, events_bytes: u64, max_bytes: u64) -> u64 {
    let Ok(rd) = std::fs::read_dir(frames) else {
        return 0;
    };
    let mut files: Vec<(SystemTime, PathBuf, u64)> = rd
        .flatten()
        .filter_map(|e| {
            let m = e.metadata().ok()?;
            m.is_file()
                .then(|| (m.modified().unwrap_or(UNIX_EPOCH), e.path(), m.len()))
        })
        .collect();
    let mut total = events_bytes + files.iter().map(|f| f.2).sum::<u64>();
    if total <= max_bytes {
        return 0;
    }
    files.sort();
    let mut n = 0;
    for (_, p, len) in files {
        if total <= max_bytes {
            break;
        }
        if std::fs::remove_file(&p).is_ok() {
            total = total.saturating_sub(len);
            n += 1;
        }
    }
    n
}

fn gzip_file(src: &Path, dst: &Path) -> io::Result<()> {
    let tmp = dst.with_file_name(format!("{EVENTS_GZ}.tmp"));
    let mut input = File::open(src)?;
    let out = File::create(&tmp)?;
    let mut enc =
        flate2::write::GzEncoder::new(BufWriter::new(out), flate2::Compression::default());
    io::copy(&mut input, &mut enc)?;
    let out = enc.finish()?.into_inner().map_err(|e| e.into_error())?;
    out.sync_all()?;
    std::fs::rename(&tmp, dst)
}

fn create_unique_dir(base: &Path, stem: &str) -> io::Result<(String, PathBuf)> {
    for n in 1..10_000 {
        let id = if n == 1 {
            stem.to_string()
        } else {
            format!("{stem}-{n}")
        };
        let dir = base.join(&id);
        match std::fs::create_dir(&dir) {
            Ok(()) => return Ok((id, dir)),
            Err(e) if e.kind() == io::ErrorKind::AlreadyExists => continue,
            Err(e) => return Err(e),
        }
    }
    Err(io::Error::other("no free run id"))
}

fn safe_name(s: &str) -> String {
    let s: String = s
        .chars()
        .map(|c| {
            if c.is_ascii_alphanumeric() || c == '-' || c == '_' {
                c
            } else {
                '_'
            }
        })
        .collect();
    if s.is_empty() { "run".into() } else { s }
}

/// Total size of the files in `dir` (recursive), meta.json excluded.
fn dir_bytes(dir: &Path) -> u64 {
    let Ok(rd) = std::fs::read_dir(dir) else {
        return 0;
    };
    rd.flatten()
        .map(|e| {
            let p = e.path();
            match e.metadata() {
                Ok(m) if m.is_dir() => dir_bytes(&p),
                Ok(m) if p.file_name().is_some_and(|n| n != META) => m.len(),
                _ => 0,
            }
        })
        .sum()
}

fn round3(x: f64) -> f64 {
    (x * 1000.0).round() / 1000.0
}

fn ts_of(t0: Instant, at: Instant) -> f64 {
    at.saturating_duration_since(t0).as_millis() as f64 / 1000.0
}

/// Git revision baked in by build.rs (`abc1234`, `abc1234-dirty` or `unknown`).
pub fn git_rev() -> &'static str {
    option_env!("G5_GIT_REV").unwrap_or("unknown")
}

/// /etc/hostname, else $HOSTNAME, else "unknown".
pub fn hostname() -> String {
    std::fs::read_to_string("/etc/hostname")
        .ok()
        .map(|s| s.trim().to_string())
        .filter(|s| !s.is_empty())
        .or_else(|| std::env::var("HOSTNAME").ok().filter(|s| !s.is_empty()))
        .unwrap_or_else(|| "unknown".into())
}

/// UTC calendar fields of `t`: (year, month, day, hour, min, sec, ms).
pub fn utc_fields(t: SystemTime) -> (i64, u32, u32, u32, u32, u32, u32) {
    let ms: i64 = match t.duration_since(UNIX_EPOCH) {
        Ok(d) => d.as_millis() as i64,
        Err(e) => -(e.duration().as_millis() as i64),
    };
    let days = ms.div_euclid(86_400_000);
    let rem = ms.rem_euclid(86_400_000);
    let (y, m, d) = civil_from_days(days);
    let secs = (rem / 1000) as u32;
    (
        y,
        m,
        d,
        secs / 3600,
        secs / 60 % 60,
        secs % 60,
        (rem % 1000) as u32,
    )
}

/// `2026-11-24T05:12:03.123Z`
pub fn iso_utc(t: SystemTime) -> String {
    let (y, mo, d, h, mi, s, ms) = utc_fields(t);
    format!("{y:04}-{mo:02}-{d:02}T{h:02}:{mi:02}:{s:02}.{ms:03}Z")
}

/// `20261124-051203` (UTC), for run ids and backup names.
pub fn stamp_utc(t: SystemTime) -> String {
    let (y, mo, d, h, mi, s, _) = utc_fields(t);
    format!("{y:04}{mo:02}{d:02}-{h:02}{mi:02}{s:02}")
}

/// Days since 1970-01-01 -> (year, month, day), proleptic Gregorian (H. Hinnant's algorithm).
fn civil_from_days(z: i64) -> (i64, u32, u32) {
    let z = z + 719_468;
    let era = z.div_euclid(146_097);
    let doe = z.rem_euclid(146_097); // [0, 146096]
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365; // [0, 399]
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100); // [0, 365]
    let mp = (5 * doy + 2) / 153; // [0, 11]
    let d = (doy - (153 * mp + 2) / 5 + 1) as u32;
    let m = (if mp < 10 { mp + 3 } else { mp - 9 }) as u32;
    let y = yoe + era * 400 + i64::from(m <= 2);
    (y, m, d)
}
