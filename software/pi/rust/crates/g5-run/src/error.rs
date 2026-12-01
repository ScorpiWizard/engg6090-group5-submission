//! One error type for config and route problems: a human-readable message.

use std::fmt;

/// A config or route problem. The message names the file part (e.g. `inbound[2] (in3)`)
/// and what is wrong; several problems are joined with "; ".
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Error(pub String);

impl Error {
    pub fn new(msg: impl Into<String>) -> Self {
        Error(msg.into())
    }
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.0)
    }
}

impl std::error::Error for Error {}
