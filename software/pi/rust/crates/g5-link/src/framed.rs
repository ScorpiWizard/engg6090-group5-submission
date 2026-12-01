use std::io;
use std::marker::PhantomData;
use std::sync::Arc;
use std::sync::atomic::{AtomicU64, Ordering};

use std::time::{Duration, Instant};

use g5_protocol::{MAX_FRAME, decode_frame, encode_frame};
use serde::Serialize;
use serde::de::DeserializeOwned;
use tokio::io::{AsyncRead, AsyncReadExt, AsyncWrite, AsyncWriteExt};

/// Link counters, shared between the reader, the writer and whoever reports status.
#[derive(Debug, Default)]
pub struct Stats {
    pub rx_frames: AtomicU64,
    pub tx_frames: AtomicU64,
    pub bad_frames: AtomicU64,
    pub rx_bytes: AtomicU64,
}

impl Stats {
    pub fn get(c: &AtomicU64) -> u64 {
        c.load(Ordering::Relaxed)
    }
}

#[derive(Debug, thiserror::Error)]
pub enum RxError {
    /// The stream ended (device unplugged, port closed).
    #[error("link closed")]
    Closed,
    #[error("link I/O error: {0}")]
    Io(#[from] io::Error),
}

/// Bytes kept per burst of undecodable chunks (the rest is only counted).
pub const BAD_KEEP: usize = 1024;

/// Undecodable bytes seen since the last `take_bad`: ROM boot text, panic text, line noise.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct BadBurst {
    /// Chunks dropped (one per 0x00-delimited run that did not decode, or idle flush).
    pub chunks: u32,
    /// Total bytes dropped.
    pub bytes: usize,
    /// Up to BAD_KEEP of those bytes as text (lossy UTF-8; \r dropped, \n shown as " | ",
    /// other control bytes as '.').
    pub text: String,
    /// Why the last chunk failed (None = it was flushed after the line went idle).
    pub last_error: Option<g5_protocol::Error>,
    /// Of `bytes`, how many were 0x80; plus the 0x00 delimiters seen during the burst.
    pub junk_80: usize,
    pub zeros: usize,
}

impl BadBurst {
    /// ROM / 2nd-stage bootloader text sent at 115200 and read at 921600 turns into mostly
    /// 0x00 and 0x80 bytes (team's capture, 2026-11-22). True when >= 90 % of the
    /// burst (bytes + delimiters) is 0x00/0x80: boot noise, not a readable message.
    pub fn is_slow_baud_boot_text(&self) -> bool {
        let total = self.bytes + self.zeros;
        total > 0 && (self.junk_80 + self.zeros) * 10 >= total * 9
    }
}

/// Reads frames from a byte stream and decodes them as `T`.
///
/// Splits at 0x00 itself (instead of `g5_protocol::FrameReader`) so that text longer than a
/// frame (a panic message) is kept for the log instead of silently overflowing.
pub struct FrameRx<R, T> {
    inner: R,
    buf: Box<[u8; 1024]>,
    pos: usize,
    len: usize,
    /// Frame in progress (<= MAX_FRAME bytes, unless `overflow`).
    frame: Vec<u8>,
    /// Frame in progress grew past MAX_FRAME: it is text/garbage, collected into `bad`.
    overflow: bool,
    scratch: Vec<u8>,
    bad: Vec<u8>,
    bad_chunks: u32,
    bad_bytes: usize,
    bad_error: Option<g5_protocol::Error>,
    bad_80: usize,
    zeros: usize,
    last_byte: Instant,
    stats: Arc<Stats>,
    _t: PhantomData<fn() -> T>,
}

impl<R: AsyncRead + Unpin, T: DeserializeOwned> FrameRx<R, T> {
    pub fn new(inner: R, stats: Arc<Stats>) -> Self {
        Self {
            inner,
            buf: Box::new([0; 1024]),
            pos: 0,
            len: 0,
            frame: Vec::with_capacity(MAX_FRAME),
            overflow: false,
            scratch: Vec::with_capacity(MAX_FRAME),
            bad: Vec::new(),
            bad_chunks: 0,
            bad_bytes: 0,
            bad_error: None,
            bad_80: 0,
            zeros: 0,
            last_byte: Instant::now(),
            stats,
            _t: PhantomData,
        }
    }

    fn keep_bad(&mut self, bytes: &[u8]) {
        self.bad_bytes += bytes.len();
        self.bad_80 += bytes.iter().filter(|b| **b == 0x80).count();
        let room = BAD_KEEP.saturating_sub(self.bad.len());
        self.bad.extend_from_slice(&bytes[..bytes.len().min(room)]);
    }

    fn end_bad_chunk(&mut self, err: Option<g5_protocol::Error>) {
        self.bad_chunks += 1;
        self.bad_error = err;
        self.stats.bad_frames.fetch_add(1, Ordering::Relaxed);
        if self.bad.len() < BAD_KEEP && !self.bad.ends_with(b"\n") {
            self.bad.push(b'\n');
        }
    }

    /// The undecodable bytes since the last call, if any. Bytes of an unfinished frame that
    /// have sat for `idle` with no new byte count too (a valid frame arrives in ~3 ms, so a
    /// stalled one is a panic message or noise).
    pub fn take_bad(&mut self, idle: Duration) -> Option<BadBurst> {
        if (!self.frame.is_empty() || self.overflow) && self.last_byte.elapsed() >= idle {
            let pending = std::mem::take(&mut self.frame);
            self.keep_bad(&pending);
            self.overflow = false;
            self.end_bad_chunk(None);
        }
        if self.bad_chunks == 0 {
            self.zeros = 0;
            return None;
        }
        let text = String::from_utf8_lossy(&self.bad)
            .trim()
            .chars()
            .filter(|c| *c != '\r')
            .map(|c| if c != '\n' && c.is_control() { '.' } else { c })
            .collect::<String>()
            .replace('\n', " | ");
        let b = BadBurst {
            chunks: self.bad_chunks,
            bytes: self.bad_bytes,
            text,
            last_error: self.bad_error.take(),
            junk_80: std::mem::take(&mut self.bad_80),
            zeros: std::mem::take(&mut self.zeros),
        };
        self.bad.clear();
        self.bad_chunks = 0;
        self.bad_bytes = 0;
        Some(b)
    }

    /// Next valid message. Bad chunks are counted in `Stats::bad_frames`, kept for
    /// `take_bad`, and skipped. Cancel-safe: buffered bytes stay in `self` if dropped.
    pub async fn recv(&mut self) -> Result<T, RxError> {
        loop {
            while self.pos < self.len {
                let b = self.buf[self.pos];
                self.pos += 1;
                if b != 0 {
                    if self.overflow {
                        self.keep_bad(&[b]);
                    } else if self.frame.len() < MAX_FRAME {
                        self.frame.push(b);
                    } else {
                        self.overflow = true;
                        let f = std::mem::take(&mut self.frame);
                        self.keep_bad(&f);
                        self.keep_bad(&[b]);
                    }
                    continue;
                }
                if std::mem::take(&mut self.overflow) {
                    self.zeros += 1;
                    self.end_bad_chunk(Some(g5_protocol::Error::TooLarge));
                    continue;
                }
                if self.frame.is_empty() {
                    self.zeros += 1; // back-to-back delimiters (garbage, or the leading 0x00)
                    continue;
                }
                self.scratch.clear();
                self.scratch.extend_from_slice(&self.frame);
                let res = decode_frame::<T>(&mut self.scratch);
                match res {
                    Ok(msg) => {
                        self.frame.clear();
                        self.stats.rx_frames.fetch_add(1, Ordering::Relaxed);
                        return Ok(msg);
                    }
                    Err(e) => {
                        self.zeros += 1;
                        let f = std::mem::take(&mut self.frame);
                        self.keep_bad(&f);
                        self.end_bad_chunk(Some(e));
                    }
                }
            }
            let n = self.inner.read(&mut self.buf[..]).await?;
            if n == 0 {
                return Err(RxError::Closed);
            }
            self.last_byte = Instant::now();
            self.stats.rx_bytes.fetch_add(n as u64, Ordering::Relaxed);
            self.pos = 0;
            self.len = n;
        }
    }
}

/// Encodes messages and writes them as whole frames.
pub struct FrameTx<W> {
    inner: W,
    buf: [u8; MAX_FRAME],
    stats: Arc<Stats>,
}

impl<W: AsyncWrite + Unpin> FrameTx<W> {
    pub fn new(inner: W, stats: Arc<Stats>) -> Self {
        Self {
            inner,
            buf: [0; MAX_FRAME],
            stats,
        }
    }

    /// Encode `msg` and write the frame (flushed). A message too big for MAX_PAYLOAD
    /// is an `InvalidInput` error and nothing is written.
    pub async fn send<T: Serialize>(&mut self, msg: &T) -> io::Result<()> {
        let n = encode_frame(msg, &mut self.buf)
            .map_err(|e| io::Error::new(io::ErrorKind::InvalidInput, e))?;
        self.inner.write_all(&self.buf[..n]).await?;
        self.inner.flush().await?;
        self.stats.tx_frames.fetch_add(1, Ordering::Relaxed);
        Ok(())
    }
}
