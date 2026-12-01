//! Framing: postcard + CRC16 + COBS, 0x00-delimited.
use crc::{Crc, CRC_16_IBM_SDLC};
use serde::{de::DeserializeOwned, Serialize};

use crate::{MAX_FRAME, MAX_PAYLOAD};

/// CRC-16/IBM-SDLC (a.k.a. X.25, CRC-16/ISO-HDLC). Check value 0x906E.
pub const CRC16: Crc<u16> = Crc::<u16>::new(&CRC_16_IBM_SDLC);

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    /// Message does not fit in MAX_PAYLOAD, or output buffer too small.
    TooLarge,
    /// COBS decoding failed (garbage on the line).
    Cobs,
    /// Frame shorter than the CRC.
    TooShort,
    /// CRC mismatch.
    Crc,
    /// postcard could not decode the payload (wrong type or version).
    Decode,
}

impl core::fmt::Display for Error {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        let s = match self {
            Error::TooLarge => "message too large",
            Error::Cobs => "bad COBS frame",
            Error::TooShort => "frame too short",
            Error::Crc => "CRC mismatch",
            Error::Decode => "postcard decode failed",
        };
        f.write_str(s)
    }
}

#[cfg(feature = "std")]
impl std::error::Error for Error {}

/// Encode `msg` into `out` as one complete wire frame (ending in 0x00).
/// Returns the number of bytes written. `out` of MAX_FRAME bytes always fits.
pub fn encode_frame<T: Serialize>(msg: &T, out: &mut [u8]) -> Result<usize, Error> {
    let mut raw = [0u8; MAX_PAYLOAD + 2];
    let n = postcard::to_slice(msg, &mut raw[..MAX_PAYLOAD])
        .map_err(|_| Error::TooLarge)?
        .len();
    let crc = CRC16.checksum(&raw[..n]);
    raw[n..n + 2].copy_from_slice(&crc.to_le_bytes());
    let len = n + 2;
    if out.len() < cobs::max_encoding_length(len) + 1 {
        return Err(Error::TooLarge);
    }
    let w = cobs::encode(&raw[..len], out);
    out[w] = 0;
    Ok(w + 1)
}

/// Decode one frame (bytes between delimiters; a trailing 0x00 is allowed).
/// Decodes in place, so `frame` is overwritten.
pub fn decode_frame<T: DeserializeOwned>(frame: &mut [u8]) -> Result<T, Error> {
    let body = match frame.last() {
        Some(0) => {
            let l = frame.len() - 1;
            &mut frame[..l]
        }
        _ => frame,
    };
    let n = cobs::decode_in_place(body).map_err(|_| Error::Cobs)?;
    if n < 2 {
        return Err(Error::TooShort);
    }
    let (payload, crc) = body[..n].split_at(n - 2);
    if CRC16.checksum(payload).to_le_bytes() != [crc[0], crc[1]] {
        return Err(Error::Crc);
    }
    postcard::from_bytes(payload).map_err(|_| Error::Decode)
}

/// Splits a byte stream into frames. Feed bytes; get a frame slice at each 0x00.
/// Overlong runs are dropped up to the next delimiter (resync after line noise).
pub struct FrameReader<const N: usize = MAX_FRAME> {
    buf: [u8; N],
    len: usize,
    overflow: bool,
}

impl<const N: usize> Default for FrameReader<N> {
    fn default() -> Self {
        Self::new()
    }
}

impl<const N: usize> FrameReader<N> {
    pub const fn new() -> Self {
        Self {
            buf: [0; N],
            len: 0,
            overflow: false,
        }
    }

    /// Push one byte. Returns Some(frame) (without the 0x00) when a frame ends.
    /// Empty frames (back-to-back delimiters) and overflowed frames return None.
    pub fn push(&mut self, b: u8) -> Option<&mut [u8]> {
        if b == 0 {
            let len = core::mem::replace(&mut self.len, 0);
            let overflow = core::mem::replace(&mut self.overflow, false);
            if overflow || len == 0 {
                return None;
            }
            return Some(&mut self.buf[..len]);
        }
        if self.len < N {
            self.buf[self.len] = b;
            self.len += 1;
        } else {
            self.overflow = true;
        }
        None
    }

    /// Bytes buffered of the frame in progress.
    pub fn pending(&self) -> usize {
        self.len
    }

    pub fn clear(&mut self) {
        self.len = 0;
        self.overflow = false;
    }
}
