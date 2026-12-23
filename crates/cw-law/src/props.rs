//! The kernel's cached law properties: constant, zero and linear, and evaluating a derivative.

use crate::law::Law;
use crate::problem::{LawError, Problems, Result};

/// Whether `law` is constant, as the kernel's sampling test decides.
pub(crate) fn constant(_p: &mut dyn Problems, _law: &Law) -> Result<bool> {
    Err(LawError::Unported("the constant test"))
}

/// Whether `law` is linear: its simplified first derivative is constant.
pub(crate) fn linear(_p: &mut dyn Problems, _law: &Law) -> Result<bool> {
    Err(LawError::Unported("the linear test"))
}

/// The `order`-th derivative of `law` in its first input, evaluated at `x`.
pub(crate) fn eval_derivative(
    _p: &mut dyn Problems,
    _law: &Law,
    _x: f64,
    _order: i32,
) -> Result<f64> {
    Err(LawError::Unported("evaluating a derivative"))
}

/// Whether `law` is zero to within `tol`.
pub(crate) fn zero(_p: &mut dyn Problems, _law: &Law, _tol: f64) -> Result<bool> {
    Err(LawError::Unported("the zero test"))
}
