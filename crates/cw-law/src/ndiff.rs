//! The kernel's numeric differentiation: repeated differences of a law sampled at `3k + 1`
//! points spaced `1e-4` apart, centred on the input or stepping away from it to one side.

use crate::domain::term_domain;
use crate::eval::{RESNOR, eval_p};
use crate::interval::Interval;
use crate::law::Law;
use crate::problem::{LawError, Problems, Result};

/// The spacing of the samples.
const STEP: f64 = 1e-4;
/// `1/27`, the weight of the outer pair in a centred difference.
const OUTER: f64 = f64::from_bits(0x3fa2_f684_bda1_2f68);
/// `8/9 × 1e-4`, what a centred difference divides by.
const CENTRED: f64 = f64::from_bits(0x3f17_4d3b_7ba7_5828);
/// Below this version, a step to one side ignores the range of the law.
const SIDED_RANGE_FROM: i32 = 0x20_f580;

/// The samples' values, one row per sample point.
fn samples(
    p: &mut dyn Problems,
    law: &Law,
    x: &[f64],
    which: usize,
    points: usize,
    at: impl Fn(f64) -> f64,
) -> Result<Vec<Vec<f64>>> {
    let mut args = x.to_vec();
    let mut rows = Vec::with_capacity(points);
    for j in 0..points {
        args[which] = at(f64::from(j as i32));
        rows.push(eval_p(p, law, &args, None)?);
    }
    Ok(rows)
}

fn points(order: i32) -> Result<usize> {
    usize::try_from(order.wrapping_mul(3).wrapping_add(1))
        .map_err(|_| LawError::Crash("a numeric derivative of negative order"))
}

fn input(x: &[f64], which: i32) -> Result<(usize, f64)> {
    let w =
        usize::try_from(which).map_err(|_| LawError::Crash("an input before the first is read"))?;
    let x0 = *x
        .get(w)
        .ok_or(LawError::Crash("an input past the ones given is read"))?;
    Ok((w, x0))
}

/// Repeats `step` `order` times over each output's samples, then gives the first.
fn reduce(
    rows: &mut [Vec<f64>],
    dim: usize,
    order: i32,
    step: impl Fn(f64, f64, f64, f64) -> f64,
) -> Vec<f64> {
    let mut out = Vec::with_capacity(dim);
    for c in 0..dim {
        let mut len = i64::from(order) * 3 - 2;
        for _ in 0..order {
            for m in 0..usize::try_from(len).unwrap_or(0) {
                rows[m][c] = step(rows[m][c], rows[m + 1][c], rows[m + 2][c], rows[m + 3][c]);
            }
            len -= 3;
        }
        out.push(rows.first().and_then(|r| r.get(c)).copied().unwrap_or(0.0));
    }
    out
}

/// The `order`-th derivative of `law` by input `which` at `x`, from samples centred on it.
pub(crate) fn centred(
    p: &mut dyn Problems,
    law: &Law,
    x: &[f64],
    which: i32,
    order: i32,
) -> Result<Vec<f64>> {
    let (w, x0) = input(x, which)?;
    let n = points(order)?;
    let dim = usize::try_from(law.return_dim()?).unwrap_or(0);
    let start = x0 - f64::from(order.wrapping_mul(3)) * STEP * 0.5;
    let mut rows = samples(p, law, x, w, n, |j| j * STEP + start)?;
    Ok(reduce(&mut rows, dim, order, |a, b, c, d| {
        ((c - b) - (d - a) * OUTER) / CENTRED
    }))
}

/// The `order`-th derivative of `law` by input `which` at `x`, from samples stepping away to
/// the left (`side` 1) or the right (any other), shortened so that they stay in the law's
/// range.
pub(crate) fn sided(
    p: &mut dyn Problems,
    law: &Law,
    x: &[f64],
    which: i32,
    side: i32,
    order: i32,
) -> Result<Vec<f64>> {
    let (w, x0) = input(x, which)?;
    let n = points(order)?;
    let dim = usize::try_from(law.return_dim()?).unwrap_or(0);
    let span = f64::from(order.wrapping_mul(3));
    let h = if p.version() < SIDED_RANGE_FROM {
        if side == 1 { -STEP } else { STEP }
    } else {
        let mut range = Interval::EMPTY;
        term_domain(p, law, which, &mut range)?;
        if side == 1 {
            let mut h = STEP;
            if range.bounded_below() && n > 1 {
                let low = range.low;
                if RESNOR + low < x0 && x0 - span * STEP < low {
                    h = (x0 - low) / span;
                }
            }
            -h
        } else {
            let mut h = STEP;
            if range.bounded_above() && n > 1 {
                let high = range.high;
                if RESNOR + x0 < high && high < span * STEP + x0 {
                    h = (high - x0) / span;
                }
            }
            h
        }
    };
    let mut rows = samples(p, law, x, w, n, |j| j * h + x0)?;
    let six_h = h * 6.0;
    Ok(reduce(&mut rows, dim, order, |a, b, c, d| {
        -(((a * 11.0 - b * 18.0) + c * 9.0) - (d + d)) / six_h
    }))
}
