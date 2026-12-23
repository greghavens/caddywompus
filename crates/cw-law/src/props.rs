//! The kernel's cached law properties: zero, integer, constant and linear, and evaluating a
//! derivative.
//!
//! Each law keeps what it is known to be (`is_level`) and known not to be (`not_level`) on one
//! scale: 1 zero, 2 integer, 3 constant, 4 linear. Knowing a law is one level makes it every
//! higher one; knowing it is not one level makes it none of the lower ones.

use crate::deriv::{deriv, derivative};
use crate::domain::{in_domain, term_domain};
use crate::eval::eval_p;
use crate::interval::{Interval, RESABS};
use crate::law::Law;
use crate::problem::{LawError, Problems, Result};
use crate::simplify::simplify;

/// The point the zero test evaluates at when the law has no domain.
const ZERO_PROBE: f64 = f64::from_bits(0x3fbc_c1eb_c83a_96d5);

fn outputs(p: &mut dyn Problems, law: &Law, x: f64, n: usize) -> Result<Vec<f64>> {
    let v = eval_p(p, law, &[x], None)?;
    if v.len() < n {
        return Err(LawError::Crash("a law gives fewer outputs than it says"));
    }
    Ok(v)
}

/// Whether `law` is constant: it takes no input once simplified, or it takes one and gives
/// the same outputs at a spread of points across its domain (bounded to a width of 10000).
pub(crate) fn constant(p: &mut dyn Problems, law: &Law) -> Result<bool> {
    let node = &law.0;
    if node.not_level.get() > 2 {
        return Ok(false);
    }
    let is = node.is_level.get();
    if is != 0 && is < 4 {
        return Ok(true);
    }
    let s = simplify(p, law, 1)?;
    let take = s.take_dim()?;
    if take == 0 {
        node.is_level.set(3);
        return Ok(true);
    }
    let mut d = Interval::EMPTY;
    let ok = term_domain(p, &s, 0, &mut d)?;
    if take == 1 && ok {
        d.bound_to(10000.0);
        let (lo, hi) = (d.low, d.high);
        let n = s.return_dim()?;
        let count = usize::try_from(n).unwrap_or(0);
        let mut same = true;
        if in_domain(p, law, &[lo])? {
            let first = (hi - lo) * 0.125 + lo;
            let reference = outputs(p, &s, first, count)?;
            let mut k = 2;
            while same && k <= 7 {
                let kf = f64::from(k);
                let mut x = (hi - lo) * kf * 0.125 + lo;
                if !in_domain(p, law, &[x])? {
                    same = false;
                    break;
                }
                let c = kf.cos();
                x += (hi - lo) / 80.0 * c;
                for _ in 0..n.max(0) {
                    x += (hi - lo) / 80.0 * c;
                    let cur = outputs(p, &s, x, count)?;
                    for i in 0..count {
                        if !same {
                            break;
                        }
                        same = (reference[i] - cur[i]).abs() <= RESABS && same;
                    }
                }
                k += 1;
            }
        } else {
            same = false;
        }
        if same {
            node.is_level.set(3);
            return Ok(true);
        }
    }
    node.not_level.set(3);
    Ok(false)
}

/// Whether `law` is zero to within `tol`: constant, with one output, whose value at the
/// middle of its domain (or at a fixed point when it has none) is below `tol`.
pub(crate) fn zero(p: &mut dyn Problems, law: &Law, tol: f64) -> Result<bool> {
    let node = &law.0;
    if node.not_level.get() >= 1 {
        return Ok(false);
    }
    if node.is_level.get() == 1 {
        return Ok(true);
    }
    if constant(p, law)? && law.return_dim()? == 1 {
        let mut d = Interval::EMPTY;
        let x = if term_domain(p, law, 0, &mut d)? {
            d.mid()
        } else {
            ZERO_PROBE
        };
        let v = outputs(p, law, x, 1)?;
        if v[0].abs() < tol {
            node.is_level.set(1);
            return Ok(true);
        }
    }
    node.not_level.set(1);
    Ok(false)
}

/// Whether `law` is a constant integer.
pub(crate) fn integer(p: &mut dyn Problems, law: &Law) -> Result<bool> {
    let node = &law.0;
    if node.not_level.get() >= 2 {
        return Ok(false);
    }
    let is = node.is_level.get();
    if is != 0 && is <= 2 {
        return Ok(true);
    }
    if constant(p, law)? {
        let v = outputs(p, law, 1.0, 1)?[0];
        if f64::from(crate::problem::truncate(v)) == v {
            node.is_level.set(2);
            return Ok(true);
        }
    }
    node.not_level.set(2);
    Ok(false)
}

/// Whether `law` is linear: its simplified first derivative by its first input is constant.
/// A law with no derivative rule is not, and nothing is kept.
pub(crate) fn linear(p: &mut dyn Problems, law: &Law) -> Result<bool> {
    let node = &law.0;
    if node.not_level.get() >= 4 {
        return Ok(false);
    }
    let is = node.is_level.get();
    if is != 0 && is <= 4 {
        return Ok(true);
    }
    if deriv(p, law, 0)?.is_none() {
        return Ok(false);
    }
    let d = derivative(p, law, 0)?;
    let s = simplify(p, &d, 1)?;
    if constant(p, &s)? {
        node.is_level.set(4);
        Ok(true)
    } else {
        node.not_level.set(4);
        Ok(false)
    }
}

/// The `order`-th derivative of `law` by its first input, evaluated at `x`.
pub(crate) fn eval_derivative(p: &mut dyn Problems, law: &Law, x: f64, order: i32) -> Result<f64> {
    let mut f = law.clone();
    for _ in 0..order {
        f = derivative(p, &f, 0)?;
    }
    Ok(outputs(p, &f, x, 1)?[0])
}

/// The kernel's `law::identity`: whether the law gives back its inputs, tried at the ends and
/// middle of each input's range (an unbounded range closed at 10000).
pub(crate) fn is_identity(p: &mut dyn Problems, law: &Law) -> Result<bool> {
    let take = law.take_dim()?;
    if take != law.return_dim()? {
        return Ok(false);
    }
    if take < 1 {
        return Err(LawError::Crash(
            "a law of no inputs is sampled for being the identity",
        ));
    }
    let n = usize::try_from(take).unwrap_or(0);
    let mut ranges = vec![Interval::EMPTY; n];
    for (i, r) in ranges.iter_mut().enumerate() {
        crate::domain::term_domain(p, law, i as i32, r)?;
    }
    for r in &mut ranges {
        r.bound_to(10000.0);
    }
    let mut x: Vec<f64> = ranges.iter().map(|r| r.low).collect();
    gives_inputs(p, law, 0, &mut x, &ranges)
}

fn gives_inputs(
    p: &mut dyn Problems,
    law: &Law,
    k: usize,
    x: &mut [f64],
    ranges: &[Interval],
) -> Result<bool> {
    const SAMPLES: i32 = 3;
    let last = x.len() - 1;
    let mut ok = true;
    for j in 0..SAMPLES {
        if !ok {
            return Ok(false);
        }
        x[k] = ranges[k].interpolate(f64::from(j) / f64::from(SAMPLES - 1));
        if k == last {
            let out = crate::eval::eval_p(p, law, x, None)?;
            for (m, xm) in x.iter().enumerate() {
                if !ok {
                    break;
                }
                let v = *out
                    .get(m)
                    .ok_or(LawError::Crash("a law gives fewer values than it says"))?;
                ok = crate::base::is_equal(*xm, v);
            }
        } else {
            ok = gives_inputs(p, law, k + 1, x, ranges)?;
        }
    }
    Ok(ok)
}
