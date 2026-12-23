//! MULTI_CUR and MULTI_CURPERP: curves joined end to end into one parameter, and the parameter
//! of the joined curve nearest a point.
//!
//! The last argument is where the joined parameter starts; given a curve there instead, the
//! kernel joins that curve too and starts at 0. Each segment keeps its own range: a segment that
//! is not a PDOMAIN already is wrapped in one over its range.

use std::cell::Cell;

use crate::build::{konst, multi};
use crate::deriv::derivative;
use crate::domain::term_domain;
use crate::eval::{RESNOR, eval_p, eval1, hard};
use crate::interval::{Interval, RESABS};
use crate::inverse::inverse;
use crate::law::{Kind, Law, State};
use crate::problem::{LawError, Problems, Result};
use crate::props;
use crate::registry::Class;

/// How close two joins must be to count as the same.
const SAME: f64 = 1e-11;
/// The id of a PDOMAIN.
const PDOMAIN: i32 = 0x59;
/// From this version on, the segment search does not start from the segment last found.
const FRESH_SEARCH_FROM: i32 = 0x20_f580;
/// The parameter a law of one value is first tried at.
const PROBE: f64 = 0.896_543;

const MISSING: LawError = LawError::Crash("a missing law is used");

fn three(v: &[f64]) -> Result<[f64; 3]> {
    match v {
        [a, b, c, ..] => Ok([*a, *b, *c]),
        _ => Err(LawError::Crash("a value of three is read from fewer")),
    }
}

fn len_sq(v: [f64; 3]) -> f64 {
    v[0] * v[0] + v[1] * v[1] + v[2] * v[2]
}

fn need(law: Option<&Option<Law>>) -> Result<&Law> {
    law.and_then(Option::as_ref).ok_or(MISSING)
}

/// The law's value at `t` as a position (the kernel's `evaluateR_P`).
fn position(p: &mut dyn Problems, law: &Law, t: f64, side: Option<i32>) -> Result<[f64; 3]> {
    if law.return_dim()? == 1 {
        eval_p(p, law, &[PROBE], None)?;
    }
    if law.return_dim()? != 3 {
        return Err(hard(0x17703));
    }
    three(&eval_p(p, law, &[t], side)?)
}

/// The law's first derivative at `t` as a vector (the kernel's `evaluateDR_V`).
fn tangent(p: &mut dyn Problems, law: &Law, t: f64) -> Result<[f64; 3]> {
    let d = derivative(p, law, 0)?;
    if d.return_dim()? == 1 {
        let v = eval_p(p, &d, &[PROBE], None)?;
        if v.first().copied() != Some(0.0) {
            props::constant(p, &d)?;
        }
    }
    if law.return_dim()? != 3 {
        return Err(hard(0x17706));
    }
    if law.take_dim()? > 1 {
        return Err(hard(0x17707));
    }
    if d.return_dim()? == 1 {
        return Ok([0.0; 3]);
    }
    if d.return_dim()? != 3 {
        return Err(hard(0x17705));
    }
    three(&eval_p(p, &d, &[t], None)?)
}

/// The range of `law` by its first input, starting from the empty interval.
fn range(p: &mut dyn Problems, law: &Law) -> Result<Interval> {
    let mut r = Interval::EMPTY;
    term_domain(p, law, 0, &mut r)?;
    Ok(r)
}

/// The laws a joined curve keeps: the segments as given and the start, which is a constant 0
/// when the last argument is a curve.
fn with_start(laws: &[Option<Law>]) -> Result<(Vec<Option<Law>>, usize)> {
    let last = need(laws.last())?;
    let mut kept = laws.to_vec();
    if last.return_dim()? > 1 {
        kept.push(Some(konst(0.0)));
    }
    let segments = kept.len() - 1;
    Ok((kept, segments))
}

/// MULTI_CUR over `laws`, as the kernel's constructor builds it.
pub(crate) fn multiple_curve(p: &mut dyn Problems, laws: &[Option<Law>]) -> Result<Law> {
    if laws.is_empty() {
        return Ok(multi(Class::MultipleCurve, Vec::new()));
    }
    let (kept, segments) = with_start(laws)?;
    let start = eval1(p, need(kept.last())?, 0.0)?;
    let mut starts = Vec::with_capacity(segments);
    let mut ends = Vec::with_capacity(segments);
    let mut joins = Vec::with_capacity(segments);
    let mut total = 0.0;
    let mut stored = Vec::with_capacity(segments + 1);
    for law in &kept[..segments] {
        let law = need(Some(law))?;
        let r = range(p, law)?;
        if r.high < r.low {
            return Err(hard(0x17746));
        }
        total += r.length();
        starts.push(r.low);
        ends.push(r.high);
        joins.push(total + start);
        if law.id()? == PDOMAIN {
            stored.push(Some(law.clone()));
        } else {
            stored.push(Some(multi(
                Class::PermanentDomain,
                vec![law.clone(), konst(r.low), konst(r.high)],
            )));
        }
    }
    stored.push(kept[segments].clone());
    let periodic = periodic(p, &stored)?;
    let law = Law::new(Kind::Multiple {
        class: Class::MultipleCurve,
        subs: Some(stored),
    });
    law.set_state(State::MultipleCurve {
        starts,
        ends,
        joins,
        total,
        periodic,
        last: Cell::new(0),
    });
    Ok(law)
}

/// Whether the joined curve closes: its two ends meet within `resabs`, with tangents pointing
/// the same way and parallel within `resnor`.
fn periodic(p: &mut dyn Problems, stored: &[Option<Law>]) -> Result<bool> {
    let n = stored.len();
    if n < 2 {
        return Err(LawError::Crash("a joined curve of no segments is checked"));
    }
    let first = need(stored.first())?;
    let last = need(stored.get(n - 2))?;
    let r0 = range(p, first)?;
    let r1 = range(p, last)?;
    let a = position(p, first, r0.low, None)?;
    let b = position(p, last, r1.high, None)?;
    let r = RESABS;
    let dx = a[0] - b[0];
    if r < dx || dx < -r {
        return Ok(false);
    }
    let dy = a[1] - b[1];
    if r < dy || dy < -r {
        return Ok(false);
    }
    let dz = a[2] - b[2];
    if r < dz || dz < -r || r * r < len_sq([dx, dy, dz]) {
        return Ok(false);
    }
    let u = tangent(p, first, r0.low)?;
    let v = tangent(p, last, r1.high)?;
    let along = u[0] * v[0] + u[1] * v[1] + u[2] * v[2];
    let lu = len_sq(u);
    let lv = len_sq(v);
    if !(0.0 <= along && lu * 0.999 * lv <= along * along) {
        return Ok(false);
    }
    let c = [
        u[1] * v[2] - u[2] * v[1],
        u[2] * v[0] - u[0] * v[2],
        u[0] * v[1] - u[1] * v[0],
    ];
    Ok(len_sq(c) <= RESNOR * RESNOR * lu * lv)
}

/// The segment of a MULTI_CUR that holds `x`, and the segment's own parameter there. At a join,
/// `side` 1 takes the segment after it; on a closed curve, `side` -1 at the start and 1 at the
/// end wrap round.
pub(crate) fn which_segment(
    p: &mut dyn Problems,
    law: &Law,
    x: f64,
    side: i32,
) -> Result<(usize, f64)> {
    let state = law.state();
    let State::MultipleCurve {
        starts,
        ends,
        joins,
        periodic,
        last,
        ..
    } = &*state
    else {
        return Err(LawError::Crash("a MULTI_CUR kept no segments"));
    };
    let mut x = x;
    if *periodic {
        let mut r = Interval::EMPTY;
        term_domain(p, law, 0, &mut r)?;
        if RESNOR > (x - r.low).abs() && side == -1 {
            x = r.high;
        } else if RESNOR > (x - r.high).abs() && side == 1 {
            x = r.low;
        }
    }
    let count = i32::try_from(joins.len()).unwrap_or(i32::MAX);
    let at = |i: i32| -> Result<f64> {
        usize::try_from(i)
            .ok()
            .and_then(|i| joins.get(i).copied())
            .ok_or(LawError::Crash("a join past the segments is read"))
    };
    let version = p.version();
    let mut found = false;
    let mut cached = None;
    if version < FRESH_SEARCH_FROM {
        let i = last.get();
        let c = at(i)?;
        if SAME > (x - c).abs() {
            found = true;
            if side == 1 {
                if i == count - 1 {
                    return Err(hard(0x17723));
                }
                last.set(i + 1);
                cached = Some(i + 1);
            } else {
                cached = Some(i);
            }
        } else if i == 0 {
            if c > x {
                cached = Some(0);
            }
        } else {
            let c1 = at(i - 1)?;
            if SAME > (x - c1).abs() {
                found = true;
                if side == 1 {
                    cached = Some(i);
                } else {
                    last.set(i - 1);
                    cached = Some(i - 1);
                }
            } else if x > c1 && c > x {
                cached = Some(i);
            }
        }
    }
    let i = if let Some(i) = cached {
        i
    } else {
        let mut lo = 0;
        let mut hi = count - 1;
        let i = loop {
            let mid = (hi + lo) / 2;
            if lo == hi {
                break mid;
            }
            let c = at(mid)?;
            if SAME > (x - c).abs() {
                found = true;
                if side == 1 {
                    if mid < count - 1 {
                        break mid + 1;
                    }
                    return Err(hard(0x17723));
                }
                break mid;
            }
            if c > x {
                if mid == lo {
                    break mid;
                }
                let c1 = at(mid - 1)?;
                hi = mid - 1;
                if SAME > (x - c1).abs() {
                    found = true;
                    break if side == 1 { mid } else { mid - 1 };
                }
                if x > c1 {
                    break mid;
                }
            } else {
                if mid == hi {
                    return Err(hard(0x17723));
                }
                lo = mid + 1;
            }
        };
        if version < FRESH_SEARCH_FROM {
            last.set(i);
        }
        i
    };
    let k = usize::try_from(i).map_err(|_| LawError::Crash("a segment before the first"))?;
    let c = at(i)?;
    let local = if found {
        if SAME > (x - c).abs() {
            ends[k]
        } else {
            starts[k]
        }
    } else {
        (x - c) + ends[k]
    };
    Ok((k, local))
}

/// A MULTI_CUR's value: its segment's value at the segment's own parameter.
pub(crate) fn evaluate(
    p: &mut dyn Problems,
    law: &Law,
    subs: &[Option<Law>],
    x: &[f64],
    side: Option<i32>,
) -> Result<Vec<f64>> {
    let x0 = *x.first().ok_or(MISSING)?;
    let (k, local) = which_segment(p, law, x0, side.unwrap_or(0))?;
    eval_p(p, need(subs.get(k))?, &[local], side)
}

/// A MULTI_CUR's range: from its start along its joined length.
pub(crate) fn domain(p: &mut dyn Problems, law: &Law, subs: &[Option<Law>]) -> Result<Interval> {
    let total = match &*law.state() {
        State::MultipleCurve { total, .. } => *total,
        _ => return Err(LawError::Crash("a MULTI_CUR kept no segments")),
    };
    let start = eval1(p, need(subs.last())?, 0.0)?;
    Ok(Interval::new(start, start + total))
}

/// A MULTI_CUR's derivative: the joined derivatives of its segments, from the same start.
pub(crate) fn derivative_of(p: &mut dyn Problems, subs: &[Option<Law>], which: i32) -> Result<Law> {
    let n = subs.len();
    let mut out = Vec::with_capacity(n);
    for l in &subs[..n.saturating_sub(1)] {
        out.push(Some(derivative(p, need(Some(l))?, which)?));
    }
    out.push(subs.last().cloned().flatten());
    multiple_curve(p, &out)
}

/// MULTI_CURPERP over `laws`, as the kernel's constructor builds it, with the joined curve it
/// builds from the same laws.
pub(crate) fn multiple_curveperp(p: &mut dyn Problems, laws: &[Option<Law>]) -> Result<Law> {
    if laws.is_empty() {
        return Ok(multi(Class::MultipleCurveperp, Vec::new()));
    }
    let (kept, segments) = with_start(laws)?;
    let mut starts = Vec::with_capacity(segments);
    let mut ends = Vec::with_capacity(segments);
    for law in &kept[..segments] {
        let r = range(p, need(Some(law))?)?;
        starts.push(r.low);
        ends.push(r.high);
    }
    let joined = multiple_curve(p, &kept)?;
    let law = Law::with_helper(
        Kind::Multiple {
            class: Class::MultipleCurveperp,
            subs: Some(kept),
        },
        Some(joined),
    );
    law.set_state(State::MultipleCurveperp { starts, ends });
    Ok(law)
}

/// A MULTI_CURPERP's value at the point `x`: the joined parameter of the segment point nearest
/// it, each segment's point found through the segment's inverse.
pub(crate) fn evaluate_perp(
    p: &mut dyn Problems,
    law: &Law,
    subs: &[Option<Law>],
    x: &[f64],
    side: Option<i32>,
) -> Result<Vec<f64>> {
    let (starts, ends) = match &*law.state() {
        State::MultipleCurveperp { starts, ends } => (starts.clone(), ends.clone()),
        _ => return Err(LawError::Crash("a MULTI_CURPERP kept no segments")),
    };
    let point = three(x)?;
    let n = subs.len();
    let nearest = |p: &mut dyn Problems, seg: &Law| -> Result<(f64, f64)> {
        let inv = inverse(p, seg)?.ok_or(LawError::Crash("a segment with no inverse is undone"))?;
        let t = *eval_p(p, &inv, x, side)?
            .first()
            .ok_or(LawError::Crash("an inverse gives no value"))?;
        let q = position(p, seg, t, side)?;
        Ok((
            t,
            len_sq([point[0] - q[0], point[1] - q[1], point[2] - q[2]]),
        ))
    };
    let (mut t, mut best) = nearest(p, need(subs.first())?)?;
    let mut b = 0;
    for (i, seg) in subs.iter().enumerate().take(n.saturating_sub(1)).skip(1) {
        let (ti, di) = nearest(p, need(Some(seg))?)?;
        if di < best {
            best = di;
            t = ti;
            b = i;
        }
    }
    let start = eval1(p, need(subs.last())?, 0.0)?;
    let mut out = t - (starts[b] - start);
    for j in 0..b {
        out += ends[j] - starts[j];
    }
    Ok(vec![out])
}

/// A MULTI_CUR's inverse: the MULTI_CURPERP over its laws.
pub(crate) fn inverse_of(p: &mut dyn Problems, subs: &[Option<Law>]) -> Result<Law> {
    multiple_curveperp(p, subs)
}
