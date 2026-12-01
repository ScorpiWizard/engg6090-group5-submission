//! g5-protocol: messages between the Raspberry Pi (host) and the ESP32-S3 (device).
//!
//! Wire format of one frame (both directions):
//!
//! ```text
//! COBS( postcard(envelope) ++ crc16_le(postcard bytes) ) ++ 0x00
//! ```
//!
//! * `envelope` is [`HostFrame`] (Pi -> ESP32) or [`DevFrame`] (ESP32 -> Pi).
//! * CRC is CRC-16/IBM-SDLC (X.25) over the postcard bytes, little endian.
//! * `0x00` ends a frame. A reader that sees garbage (ROM boot log at
//!   115200 baud, half a frame) just drops bytes up to the next `0x00`.
//!
//! Use [`encode_frame`] to build a frame and [`FrameReader`] + [`decode_frame`] to read.
#![cfg_attr(not(feature = "std"), no_std)]
#![forbid(unsafe_code)]

pub mod frame;
pub mod msg;
pub mod param;
pub mod ramp;

pub use frame::{decode_frame, encode_frame, Error, FrameReader};
pub use msg::*;
pub use param::Param;

/// Bump on any change that breaks the wire format. Pi refuses motion if Hello versions differ.
/// v1 (2026-11-24): legs, drive, params, telemetry v1 fields.
pub const PROTO_VERSION: u16 = 1;
/// UART0 / CH343 baud rate, 8N1.
pub const BAUD: u32 = 921_600;
/// Device stops motors and servos when no valid frame arrives for this long.
pub const WATCHDOG_MS: u32 = 500;
/// Host should send at least one frame (Heartbeat) this often.
pub const HEARTBEAT_MS: u32 = 100;
/// Largest postcard payload (before CRC and COBS). Keep messages under this.
pub const MAX_PAYLOAD: usize = 240;
/// Largest encoded frame on the wire, including CRC, COBS overhead and the 0x00 delimiter.
pub const MAX_FRAME: usize = MAX_PAYLOAD + 2 + (MAX_PAYLOAD + 2) / 254 + 2;
/// Longest Log text.
pub const LOG_TEXT_LEN: usize = 120;
