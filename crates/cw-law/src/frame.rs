//! The kernel's small vector arithmetic and its evaluation of a law as a position, a unit vector
//! or a number at one parameter, which the laws that work out a frame when they are made use.

use crate::eval::{eval_p, hard};
use crate::interval::RESABS;
use crate::law::Law;
use crate::problem::{Problems, Result};

/// The parameter the kernel first tries a law of one value at, before refusing it for not
/// giving three.
const PROBE: f64 = 0.896_543;

/// `a × b`, each component worked out as the kernel does.
pub(crate) fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

/// The kernel's unit vector of `(x, y, z)`: the vector over its length when the sum of the
/// squares is at least `1e-20`, the zero vector otherwise.
pub(crate) fn unit(v: [f64; 3]) -> [f64; 3] {
    let s = v[0] * v[0] + v[1] * v[1] + v[2] * v[2];
    if 1e-20 <= s {
        let l = s.sqrt();
        [v[0] / l, v[1] / l, v[2] / l]
    } else {
        [0.0, 0.0, 0.0]
    }
}

/// The length, the squares summed in order.
pub(crate) fn len(v: [f64; 3]) -> f64 {
    (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt()
}

fn three(v: &[f64]) -> Result<[f64; 3]> {
    match v {
        [a, b, c, ..] => Ok([*a, *b, *c]),
        _ => Err(crate::LawError::Crash(
            "a value of three is read from fewer",
        )),
    }
}

/// The law's value at `t` as a position (the kernel's `evaluateR_P`): a law of one value is
/// first tried at the probe parameter and gives the origin when it is zero there; a law not of
/// three values is refused.
pub(crate) fn position_at(p: &mut dyn Problems, law: &Law, t: f64) -> Result<[f64; 3]> {
    position_side(p, law, t, None)
}

/// As [`position_at`], evaluated from `side`.
pub(crate) fn position_side(
    p: &mut dyn Problems,
    law: &Law,
    t: f64,
    side: Option<i32>,
) -> Result<[f64; 3]> {
    if law.return_dim()? == 1 && eval_p(p, law, &[PROBE], None)?.first().copied() == Some(0.0) {
        return Ok([0.0; 3]);
    }
    if law.return_dim()? != 3 {
        return Err(hard(0x17703));
    }
    three(&eval_p(p, law, &[t], side)?)
}

/// The law's value at `t` as a vector (the kernel's `evaluateR_V`): as [`position_side`], and
/// refused when the law takes more than one input.
pub(crate) fn vector_side(
    p: &mut dyn Problems,
    law: &Law,
    t: f64,
    side: Option<i32>,
) -> Result<[f64; 3]> {
    if law.return_dim()? == 1 && eval_p(p, law, &[PROBE], None)?.first().copied() == Some(0.0) {
        return Ok([0.0; 3]);
    }
    if law.return_dim()? != 3 {
        return Err(hard(0x17703));
    }
    if law.take_dim()? > 1 {
        return Err(hard(0x17704));
    }
    three(&eval_p(p, law, &[t], side)?)
}

/// The law's value at `t` as a unit vector: refused when the law gives one value that is zero
/// at the probe parameter, does not give three, takes more than one input, or is not of unit
/// length within `resabs`.
pub(crate) fn unit_at(p: &mut dyn Problems, law: &Law, t: f64) -> Result<[f64; 3]> {
    if law.return_dim()? == 1 && eval_p(p, law, &[PROBE], None)?.first().copied() == Some(0.0) {
        return Err(hard(0x1773d));
    }
    if law.return_dim()? != 3 {
        return Err(hard(0x17703));
    }
    if law.take_dim()? > 1 {
        return Err(hard(0x17704));
    }
    let v = three(&eval_p(p, law, &[t], None)?)?;
    let off = (len(v) - 1.0).abs();
    if RESABS <= off && off != RESABS {
        return Err(hard(0x1773d));
    }
    Ok(unit(v))
}

/// The law's first value at `t`.
pub(crate) fn number_at(p: &mut dyn Problems, law: &Law, t: f64) -> Result<f64> {
    crate::eval::first(p, law, &[t], None)
}
