//! Evaluating laws.
//!
//! Building some laws evaluates their arguments (a `STEP`'s breakpoints, a `TERM`'s index, the
//! order of a `D`), and asks for the range an argument is defined on. Only constants are
//! evaluated so far; anything else is [`LawError::Unported`].

use crate::law::{Kind, Law};
use crate::problem::{LawError, Result};

/// The law's first output at the one-input point `x`.
pub(crate) fn eval1(law: &Law, x: f64) -> Result<f64> {
    let _ = x;
    match law.kind() {
        Kind::Constant { value, .. } => Ok(*value),
        Kind::Foreign => Err(LawError::Crash("a data item is used as a law")),
        _ => Err(LawError::Unported(
            "evaluating a law that is not a constant",
        )),
    }
}

/// The range a law's input `term` is defined on.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct Domain {
    pub(crate) low: f64,
    pub(crate) high: f64,
    /// The kernel's interval kind: 1 is what the caller starts with, and stays 1 when the law
    /// sets no range.
    pub(crate) kind: i32,
}

/// The law's range for input `term`, from a caller's starting interval.
pub(crate) fn term_domain(law: &Law, term: i32, start: Domain) -> Result<(bool, Domain)> {
    let _ = (term, start);
    match law.kind() {
        Kind::Foreign => Err(LawError::Crash("a data item is used as a law")),
        _ => Err(LawError::Unported("the range a law is defined on")),
    }
}

/// The starting interval the kernel's callers pass: `[1, 0]` of kind 1.
pub(crate) const START: Domain = Domain {
    low: 1.0,
    high: 0.0,
    kind: 1,
};
