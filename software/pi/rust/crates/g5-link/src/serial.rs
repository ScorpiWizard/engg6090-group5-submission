//! Opening the ESP32's CH343 serial port without resetting the board.
//!
//! The Freenove board's auto-reset circuit pulls EN / GPIO0 from DTR and RTS. Linux raises
//! DTR (and RTS) for a moment when a tty opens; that cannot be avoided in user space
//! (serialport-rs docs). What we can do, and do here, right after open:
//! 1. RTS off, then DTR off (the idle state of the auto-reset circuit);
//! 2. clear HUPCL so closing the port (robotd restart, crash) does not toggle DTR again;
//! 3. take the port exclusively (TIOCEXCL) so a second opener (a stray `espflash monitor`)
//!    fails instead of fighting over the bytes.
//!
//! Whether the open pulse still resets this board is a bench test (design notes).
use std::io;

pub use tokio_serial::SerialStream;
use tokio_serial::{SerialPort, SerialPortBuilderExt};

/// Open `path` at `baud` 8N1, no flow control, DTR/RTS off, HUPCL cleared, exclusive.
pub fn open(path: &str, baud: u32) -> io::Result<SerialStream> {
    let mut port = tokio_serial::new(path, baud)
        .data_bits(tokio_serial::DataBits::Eight)
        .parity(tokio_serial::Parity::None)
        .stop_bits(tokio_serial::StopBits::One)
        .flow_control(tokio_serial::FlowControl::None)
        .dtr_on_open(false)
        .open_native_async()
        .map_err(io::Error::from)?;
    port.write_request_to_send(false).map_err(io::Error::from)?;
    port.write_data_terminal_ready(false)
        .map_err(io::Error::from)?;
    if let Err(e) = clear_hupcl(&port) {
        tracing::warn!("could not clear HUPCL on {path}: {e}");
    }
    if let Err(e) = port.set_exclusive(true) {
        tracing::warn!("could not take {path} exclusively: {e}");
    }
    Ok(port)
}

#[cfg(unix)]
fn clear_hupcl(port: &SerialStream) -> io::Result<()> {
    use std::os::fd::AsRawFd;
    termios_clear_hupcl(port.as_raw_fd())
}

#[cfg(not(unix))]
fn clear_hupcl(_port: &SerialStream) -> io::Result<()> {
    Ok(())
}

// The only unsafe in this crate: two termios calls on a fd we own for the call's duration.
#[cfg(unix)]
#[allow(unsafe_code)]
fn termios_clear_hupcl(fd: std::os::fd::RawFd) -> io::Result<()> {
    // SAFETY: fd is a valid open tty fd owned by the SerialStream borrowed by the caller;
    // termios is plain data, zero-initialised then filled by tcgetattr.
    unsafe {
        let mut t: libc::termios = std::mem::zeroed();
        if libc::tcgetattr(fd, &mut t) != 0 {
            return Err(io::Error::last_os_error());
        }
        t.c_cflag &= !libc::HUPCL;
        if libc::tcsetattr(fd, libc::TCSANOW, &t) != 0 {
            return Err(io::Error::last_os_error());
        }
    }
    Ok(())
}
