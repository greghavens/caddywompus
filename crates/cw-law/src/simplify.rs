//! The kernel's law simplifier.

use crate::law::Law;
use crate::problem::{LawError, Problems, Result};

/// `law` simplified to `level`.
pub(crate) fn simplify(_p: &mut dyn Problems, _law: &Law, _level: i32) -> Result<Law> {
    Err(LawError::Unported("simplification"))
}
