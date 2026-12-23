//! How building and using a law reports what goes wrong.
//!
//! Three things can go wrong while a law is read, built or evaluated:
//!
//! * A **problem**: input the kernel reports and may carry on from (an argument of the wrong
//!   size, text the parser cannot read, a law-data reference out of range). The caller's
//!   [`Problems`] decides: a restore that stops on problems turns it into
//!   [`LawError::Problem`]; one that carries on records it and the work goes on with whatever
//!   the kernel would go on with.
//! * A **hard error** ([`LawError::Hard`]): the kernel stops whatever it is doing with an error
//!   code, in every mode.
//! * A **crash** ([`LawError::Crash`]): the kernel reaches memory it does not own (a missing
//!   argument it calls into, data it reads past the end of). There is no kernel behaviour to
//!   follow; callers treat it as fatal.

use std::fmt;

/// The error code of a problem (the kernel's code for an inconsistent restore).
pub const PROBLEM_CODE: u32 = 75015;

/// What stopped a law from being read, built or evaluated.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LawError {
    /// A problem, under a caller that stops on problems ([`PROBLEM_CODE`]).
    Problem,
    /// A hard error with the kernel's code.
    Hard(u32),
    /// Input the kernel does not survive.
    Crash(&'static str),
    /// Work this crate does not do yet (the kernel does it; the result would follow from it).
    Unported(&'static str),
}

impl LawError {
    /// The kernel's error code (for a crash, the problem code).
    pub const fn code(self) -> u32 {
        match self {
            Self::Problem | Self::Crash(_) | Self::Unported(_) => PROBLEM_CODE,
            Self::Hard(code) => code,
        }
    }
}

impl fmt::Display for LawError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Problem => write!(f, "law problem ({PROBLEM_CODE})"),
            Self::Hard(code) => write!(f, "law error {code}"),
            Self::Crash(what) => write!(f, "law input the kernel does not survive: {what}"),
            Self::Unported(what) => write!(f, "law work not done yet: {what}"),
        }
    }
}

impl std::error::Error for LawError {}

/// A result of law work.
pub type Result<T> = std::result::Result<T, LawError>;

/// Where problems go.
pub trait Problems {
    /// Reports a problem: `Err` to stop, `Ok` to carry on.
    fn problem(&mut self) -> Result<()>;

    /// Whether the checks made while a law is built are skipped: true once a problem has been
    /// carried on from (the kernel stops checking after the first one it lets through).
    fn checks_skipped(&self) -> bool;

    /// The kernel version the work runs at, as major × 10000 + minor × 100 (232.0 is
    /// 2,320,000): the caller can run older work at the version it was made with, and a few
    /// rules change below some version.
    fn version(&self) -> i32 {
        LATEST_VERSION
    }
}

/// The version of the kernel this crate follows.
pub const LATEST_VERSION: i32 = 2_320_000;

/// A [`Problems`] that either stops on the first problem or records problems and carries on.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Session {
    carry_on: bool,
    found: bool,
    version: i32,
}

impl Default for Session {
    fn default() -> Self {
        Self::STOP
    }
}

impl Session {
    /// A session that stops on the first problem.
    pub const STOP: Self = Self {
        carry_on: false,
        found: false,
        version: LATEST_VERSION,
    };

    /// A session that records problems and carries on.
    pub const CARRY_ON: Self = Self {
        carry_on: true,
        found: false,
        version: LATEST_VERSION,
    };

    /// A session carrying on (`carry_on`) or not, that has already met a problem or not.
    pub const fn new(carry_on: bool, found: bool) -> Self {
        Self {
            carry_on,
            found,
            version: LATEST_VERSION,
        }
    }

    /// The same session running at kernel version `version` (see [`Problems::version`]).
    pub const fn at_version(self, version: i32) -> Self {
        Self { version, ..self }
    }

    /// Whether a problem has been met.
    pub const fn problem_found(&self) -> bool {
        self.found
    }
}

impl Problems for Session {
    fn problem(&mut self) -> Result<()> {
        self.found = true;
        if self.carry_on {
            Ok(())
        } else {
            Err(LawError::Problem)
        }
    }

    fn checks_skipped(&self) -> bool {
        self.carry_on && self.found
    }

    fn version(&self) -> i32 {
        self.version
    }
}

/// A number as the kernel turns it into an integer: a problem when it lies outside the 32-bit
/// range, then truncated (outside the range and NaN become the lowest integer).
pub(crate) fn safe_int(problems: &mut dyn Problems, x: f64) -> Result<i32> {
    if !(-2_147_483_648.0..=2_147_483_647.0).contains(&x) && !x.is_nan() {
        problems.problem()?;
    }
    Ok(truncate(x))
}

/// The processor's truncating conversion: values outside the 32-bit range and NaN become the
/// lowest integer.
pub(crate) fn truncate(x: f64) -> i32 {
    if x.is_nan() || !(-2_147_483_649.0..2_147_483_648.0).contains(&x) {
        i32::MIN
    } else {
        x as i32
    }
}
