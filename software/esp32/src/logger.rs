//! `log` crate backend. Default: every log line becomes a DevMsg::Log frame to the Pi
//! (UART0 is the binary link, so plain text must not go there).
//! Feature `text-log`: plain text on UART0 via esp-println instead (no protocol; for espflash monitor).
#[cfg(not(feature = "text-log"))]
use core::fmt::Write;

#[cfg(not(feature = "text-log"))]
use g5_protocol::{DevMsg, LOG_TEXT_LEN, LogLevel};
use log::LevelFilter;
#[cfg(not(feature = "text-log"))]
use log::{Level, Metadata, Record};

#[cfg(not(feature = "text-log"))]
struct FrameLogger;

#[cfg(not(feature = "text-log"))]
static LOGGER: FrameLogger = FrameLogger;

#[cfg(not(feature = "text-log"))]
impl log::Log for FrameLogger {
    fn enabled(&self, m: &Metadata) -> bool {
        m.level() <= log::max_level()
    }

    fn log(&self, r: &Record) {
        if !self.enabled(r.metadata()) {
            return;
        }
        let mut text: heapless::String<LOG_TEXT_LEN> = heapless::String::new();
        // Overflow just truncates: write! stops at the first failed push.
        let _ = write!(text, "{}", r.args());
        let level = match r.level() {
            Level::Error => LogLevel::Error,
            Level::Warn => LogLevel::Warn,
            Level::Info => LogLevel::Info,
            Level::Debug => LogLevel::Debug,
            Level::Trace => LogLevel::Trace,
        };
        crate::state::send(DevMsg::Log { level, text });
    }

    fn flush(&self) {}
}

pub fn init() {
    #[cfg(feature = "text-log")]
    {
        esp_println::logger::init_logger(LevelFilter::Info);
    }
    #[cfg(not(feature = "text-log"))]
    {
        // set_logger_racy: no atomics needed; called once before any task runs.
        // SAFETY: single call at boot, before other threads/tasks exist.
        unsafe {
            let _ = log::set_logger_racy(&LOGGER);
            log::set_max_level_racy(LevelFilter::Info);
        }
    }
}
