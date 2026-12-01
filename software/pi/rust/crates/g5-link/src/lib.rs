//! g5-link: the Pi end of the Pi <-> ESP32 link.
//!
//! * [`FrameRx`] reads a byte stream and yields decoded messages (any `DeserializeOwned`,
//!   normally [`g5_protocol::DevFrame`]). Bad frames (line noise, ROM boot text, CRC errors)
//!   are counted and skipped; reading resyncs at the next 0x00.
//! * [`FrameTx`] encodes messages (normally [`g5_protocol::HostFrame`]) and writes whole frames.
//! * [`serial::open`] (feature `serial`) opens the CH343 port with DTR and RTS off and HUPCL
//!   cleared, so opening/closing does not reset the ESP32 (more than the kernel forces).
//!
//! Both halves are generic over tokio `AsyncRead`/`AsyncWrite`, so tests use
//! `tokio::io::duplex` or a pty pair instead of real hardware.
#![deny(unsafe_code)] // one audited exception: serial::termios_clear_hupcl

mod framed;
#[cfg(feature = "serial")]
pub mod serial;

pub use framed::{BAD_KEEP, BadBurst, FrameRx, FrameTx, RxError, Stats};
pub use g5_protocol;
