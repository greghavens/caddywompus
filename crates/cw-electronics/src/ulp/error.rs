//! Errors of loading and running a User Language Program.

/// What went wrong.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ErrorKind {
    /// The program text is not valid (reported before anything runs).
    Syntax,
    /// The program stopped while running.
    Runtime,
    /// The program file (or an included file) could not be read.
    Io,
}

/// A load or run failure with the place it refers to.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct UlpError {
    /// Kind of failure.
    pub kind: ErrorKind,
    /// File the failure refers to (empty when none).
    pub file: String,
    /// Line in that file, 1-based (0 when none).
    pub line: u32,
    /// Description.
    pub message: String,
}

impl UlpError {
    /// A syntax error.
    pub fn syntax(file: &str, line: u32, message: &str) -> Self {
        Self {
            kind: ErrorKind::Syntax,
            file: file.to_string(),
            line,
            message: message.to_string(),
        }
    }

    /// A runtime error.
    pub fn runtime(file: &str, line: u32, message: impl Into<String>) -> Self {
        Self {
            kind: ErrorKind::Runtime,
            file: file.to_string(),
            line,
            message: message.into(),
        }
    }

    /// A file error.
    pub fn io(file: &str, message: impl Into<String>) -> Self {
        Self {
            kind: ErrorKind::Io,
            file: file.to_string(),
            line: 0,
            message: message.into(),
        }
    }
}

impl std::fmt::Display for UlpError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        if self.line > 0 {
            write!(f, "{}({}): {}", self.file, self.line, self.message)
        } else if !self.file.is_empty() {
            write!(f, "{}: {}", self.file, self.message)
        } else {
            f.write_str(&self.message)
        }
    }
}

impl std::error::Error for UlpError {}

/// Result alias.
pub type UlpResult<T> = Result<T, UlpError>;
