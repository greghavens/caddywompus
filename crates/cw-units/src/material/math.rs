//! Rounding helpers of the material engine.

/// Rounding mode for [`round_to_step`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(i32)]
pub enum RoundingType {
    /// Nearest, ties toward +infinity.
    Nearest = 0,
    /// Toward +infinity.
    Up = 1,
    /// Toward -infinity.
    Down = 2,
}

/// The comparison tolerance of the engine's quantities. It is 0.0: nothing in the engine sets
/// it.
pub const QUANTITY_TOLERANCE: f64 = 0.0;

/// Rounds to an integer: the ceiling unless the floor is strictly closer, so ties go toward
/// +infinity (2.5 gives 3, -2.5 gives -2). Values outside the `i32` range saturate.
#[inline]
#[must_use]
pub fn round_to_int(value: f64) -> i32 {
    let c = value.ceil();
    let f = value.floor();
    let r = if value - f < c - value { f } else { c };
    r as i32
}

/// Rounds `value` to a multiple of `step`.
///
/// `step == 0` returns `value` unchanged. Otherwise `q = value / step` and the result is
/// `round(q) * step` with type 0 (nearest, ties up: `ceil(q)` when `ceil(q) - q <= q - floor(q)`),
/// type 1 (`ceil`) or type 2 (`floor`). Any other type returns `q` itself, not multiplied back
/// (this matches the reference behavior).
#[inline]
#[must_use]
pub fn round_to_step(value: f64, step: f64, rounding: i32) -> f64 {
    if step == 0.0 {
        return value;
    }
    let q = value / step;
    match rounding {
        0 => {
            let c = q.ceil();
            let f = q.floor();
            (if c - q <= q - f { c } else { f }) * step
        }
        1 => q.ceil() * step,
        2 => q.floor() * step,
        _ => q,
    }
}
