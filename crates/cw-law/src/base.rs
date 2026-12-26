//! Small numeric helpers of the kernel's base module that laws use.

use crate::interval::RESABS;
use crate::problem::{LawError, Result};

/// Whether `a` and `b` differ by less than the absolute tolerance.
pub(crate) fn is_equal(a: f64, b: f64) -> bool {
    (a - b).abs() < RESABS
}

/// `a / b`, as the kernel divides when the quotient may be infinite or not a number: such a
/// quotient is a hard error, 5025 for a finite overflow, 5022 for a finite value over zero,
/// 5024 otherwise.
pub(crate) fn safe_divide(a: f64, b: f64) -> Result<f64> {
    let q = a / b;
    if q.is_finite() {
        return Ok(q);
    }
    if a.is_finite() && b.is_finite() {
        if b != 0.0 {
            return Err(LawError::Hard(0x13a1));
        }
        if a != 0.0 {
            return Err(LawError::Hard(0x139e));
        }
    }
    Err(LawError::Hard(0x13a0))
}

/// Shifts `x` up by whole periods until it is not below `low`; the number of periods.
fn up(low: f64, x: &mut f64, period: f64) -> Result<f64> {
    if low <= *x {
        return Ok(0.0);
    }
    *x += period;
    if *x < low {
        let n = safe_divide(low - *x, period)?.ceil();
        *x += n * period;
        return Ok(n + 1.0);
    }
    Ok(1.0)
}

/// Like [`up`], then one period more when `x` lands on `low`.
fn up_past(low: f64, x: &mut f64, period: f64) -> Result<f64> {
    let mut n = up(low, x, period)?;
    if *x == low {
        n += 1.0;
        *x += period;
    }
    Ok(n)
}

/// Shifts `x` down by whole periods until it is not above `high`; minus the number of periods.
fn down(high: f64, x: &mut f64, period: f64) -> Result<f64> {
    if *x <= high {
        return Ok(0.0);
    }
    *x -= period;
    if high < *x {
        let n = safe_divide(*x - high, period)?.ceil();
        *x += -n * period;
        return Ok(-n - 1.0);
    }
    Ok(-1.0)
}

/// Like [`down`], then one period more when `x` lands on `high`.
fn down_past(high: f64, x: &mut f64, period: f64) -> Result<f64> {
    let mut n = down(high, x, period)?;
    if *x == high {
        n -= 1.0;
        *x -= period;
    }
    Ok(n)
}

/// The kernel's `map_into_range`: shifts `x` by whole periods into `[low, high]`, the end
/// points included or not as `setting` says; the number of periods shifted. When nothing is
/// shifted `x` is left as it was (setting 13 then raises it to `low`).
pub(crate) fn map_into_range(
    low: f64,
    high: f64,
    x: &mut f64,
    period: f64,
    setting: i32,
) -> Result<f64> {
    let x0 = *x;
    let n = match setting {
        0 => {
            let mut a = up(low, x, period)?;
            if *x == low {
                a += 1.0;
                *x += period;
            }
            down(high, x, period)? + (a + 0.0)
        }
        1 => {
            let a = up(low, x, period)? + 0.0;
            down(high, x, period)? + a
        }
        2 => {
            let a = up(low, x, period)? + 0.0;
            down_past(high, x, period)? + a
        }
        3 => {
            if low < x0 {
                if x0 <= high {
                    0.0
                } else {
                    down(high, x, period)? + 0.0
                }
            } else {
                up_past(low, x, period)? + 0.0
            }
        }
        4 => {
            if x0 < low {
                up(low, x, period)? + 0.0
            } else if x0 <= high {
                0.0
            } else {
                down(high, x, period)? + 0.0
            }
        }
        5 => {
            if x0 < low {
                up(low, x, period)? + 0.0
            } else if x0 < high {
                0.0
            } else {
                down_past(high, x, period)? + 0.0
            }
        }
        6 => {
            let a = down(high, x, period)? + 0.0;
            up(low, x, period)? + a
        }
        7 => {
            let a = down(high, x, period)? + 0.0;
            up_past(low, x, period)? + a
        }
        8 => {
            let a = down_past(high, x, period)? + 0.0;
            up(low, x, period)? + a
        }
        9 => {
            let a = down_past(high, x, period)? + 0.0;
            up_past(low, x, period)? + a
        }
        10 => {
            if high < x0 {
                down(high, x, period)? + 0.0
            } else if low <= x0 {
                0.0
            } else {
                up(low, x, period)? + 0.0
            }
        }
        11 => {
            if high <= x0 {
                down_past(high, x, period)? + 0.0
            } else if low <= x0 {
                0.0
            } else {
                up(low, x, period)? + 0.0
            }
        }
        12 => {
            if high < x0 {
                down(high, x, period)? + 0.0
            } else if low < x0 {
                0.0
            } else {
                up_past(low, x, period)? + 0.0
            }
        }
        13 => {
            let a = up_past(low, x, period)? + 0.0;
            down_past(high, x, period)? + a
        }
        _ => 0.0,
    };
    if n != 0.0 {
        return Ok(n);
    }
    *x = x0;
    if setting == 13 && x0 < low {
        *x = low;
    }
    Ok(n)
}
