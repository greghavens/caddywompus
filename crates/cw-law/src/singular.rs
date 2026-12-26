//! Where a law is singular: the input values at which it, or one of its derivatives, jumps (the
//! kernel's `singularities`). Each point carries a kind (the order of the derivative that jumps,
//! or `-1` for a point mapped back through an inverse, `2` for a join of a MULTI_CUR).
//!
//! A law of several inputs gives one list of values per input, all of one length. A law of one
//! input sorts its points and keeps only those within `resabs` of `[lo, hi]`, dropping a point
//! within `resabs` of the point before it.

use std::cmp::Ordering;

use crate::data::{DataKind, LawData};
use crate::eval::{RESNOR, eval_p, eval1};
use crate::interval::RESABS;
use crate::inverse::inverse;
use crate::law::{Kind, Law, State, need};
use crate::problem::{LawError, Problems, Result};
use crate::qsort::qsort;
use crate::registry::Class;

/// A law's singular points: for each input, the coordinate of every point, and each point's
/// kind.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Singularities {
    /// `at[i][k]`: input `i` of point `k`.
    pub at: Vec<Vec<f64>>,
    /// The kind of point `k`, kept per input as the kernel keeps it.
    pub kind: Vec<Vec<i32>>,
}

impl Singularities {
    /// How many points there are.
    pub fn len(&self) -> usize {
        self.at.first().map_or(0, Vec::len)
    }

    /// Whether there are none.
    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }

    fn none(inputs: usize) -> Self {
        Self {
            at: vec![Vec::new(); inputs],
            kind: vec![Vec::new(); inputs],
        }
    }
}

const NO_DATA: LawError = LawError::Crash("a missing data item is used");

fn dims(n: i32) -> usize {
    usize::try_from(n).unwrap_or(0)
}

/// The kernel's `sort_singularities` over one input's points: sorted by value, kept when within
/// `resabs` of `[lo, hi]` and more than `resabs` past the point sorted before it (kept or not).
pub(crate) fn sort(at: &[f64], kind: &[i32], lo: f64, hi: f64) -> (Vec<f64>, Vec<i32>) {
    let mut pairs: Vec<(f64, i32)> = at.iter().copied().zip(kind.iter().copied()).collect();
    qsort(&mut pairs, |a, b| {
        if a.0 < b.0 {
            Ordering::Less
        } else if b.0 < a.0 {
            Ordering::Greater
        } else {
            Ordering::Equal
        }
    });
    let mut out_at = Vec::new();
    let mut out_kind = Vec::new();
    for (i, &(v, k)) in pairs.iter().enumerate() {
        if lo <= RESABS + v && v - RESABS <= hi {
            if i != 0 && v - pairs[i - 1].0 < RESABS {
                continue;
            }
            out_at.push(v);
            out_kind.push(k);
        }
    }
    (out_at, out_kind)
}

fn sorted_if_one(law: &Law, s: Singularities, lo: f64, hi: f64) -> Result<Singularities> {
    if law.take_dim()? != 1 || s.is_empty() {
        return Ok(s);
    }
    let (at, kind) = sort(&s.at[0], &s.kind[0], lo, hi);
    Ok(Singularities {
        at: vec![at],
        kind: vec![kind],
    })
}

/// The singular points of `law` over `[lo, hi]`.
pub fn singularities(p: &mut dyn Problems, law: &Law, lo: f64, hi: f64) -> Result<Singularities> {
    use Class as C;
    let inputs = dims(law.take_dim()?);
    let raw = match law.kind() {
        Kind::Foreign => return Err(LawError::Crash("a data item is used as a law")),
        Kind::Constant { .. } | Kind::Identity { .. } => Singularities::none(inputs),
        Kind::Unary { sub, .. } => singularities(p, need(sub)?, lo, hi)?,
        Kind::Binary { class, left, right } => {
            let left = need(left)?;
            let right = need(right)?;
            if *class == C::Composite {
                composite(p, left, right, lo, hi)?
            } else {
                gather(p, law, &[right, left], lo, hi)?
            }
        }
        Kind::Multiple { class, subs } => {
            let subs = subs.as_deref().unwrap_or(&[]);
            match class {
                C::Derivative | C::PermanentDomain => {
                    let first = need(
                        subs.first()
                            .ok_or(LawError::Crash("a missing law is used"))?,
                    )?;
                    singularities(p, first, lo, hi)?
                }
                C::MultipleCurve => multiple_curve(p, law, subs, lo, hi)?,
                _ => {
                    let laws = subs.iter().map(need).collect::<Result<Vec<_>>>()?;
                    gather(p, law, &laws, lo, hi)?
                }
            }
        }
        Kind::UnaryData { class, data } => match class {
            C::Spline | C::Pcurve | C::MinrotRail | C::Curve | C::Curvature | C::Wire => {
                item(data.as_ref().ok_or(NO_DATA)?, inputs)?
            }
            _ => Singularities::none(inputs),
        },
        Kind::MultipleData { class, data } => match class {
            C::Dcurve => {
                let shift_law = data
                    .get(1)
                    .and_then(LawData::held_law)
                    .ok_or(LawError::Crash("a missing law is used"))?;
                // The kernel truncates the value to an int.
                let shift = eval1(p, shift_law, 1.0)? as i32;
                let mut s = item(data.first().ok_or(NO_DATA)?, inputs)?;
                for k in &mut s.kind {
                    for v in k.iter_mut() {
                        *v = v.wrapping_sub(shift);
                    }
                }
                s
            }
            _ => Singularities::none(inputs),
        },
    };
    sorted_if_one(law, raw, lo, hi)
}

/// What a path item reports: none for a curve or a parameter curve; a wire's joins and a
/// spline's knots come with their geometry.
fn item(data: &LawData, inputs: usize) -> Result<Singularities> {
    match data.kind() {
        DataKind::Curve | DataKind::Pcurve => Ok(Singularities::none(inputs)),
        DataKind::Wire => {
            let mut s = Singularities::none(inputs);
            for edge in &data.edges()?[1..] {
                s.at[0].push(edge.start);
                s.kind[0].push(1);
            }
            Ok(s)
        }
        DataKind::Spline => {
            let mut s = Singularities::none(inputs);
            for (t, k) in data.spline_data()?.singularities() {
                s.at[0].push(t);
                s.kind[0].push(k);
            }
            Ok(s)
        }
        _ => Err(LawError::Crash(
            "an item that is not a path is asked its singularities",
        )),
    }
}

/// The points of each operand that takes as many inputs as `law`, operand after operand.
fn gather(
    p: &mut dyn Problems,
    law: &Law,
    laws: &[&Law],
    lo: f64,
    hi: f64,
) -> Result<Singularities> {
    let inputs = law.take_dim()?;
    let mut out = Singularities::none(dims(inputs));
    if inputs == 0 {
        return Ok(out);
    }
    for sub in laws {
        if sub.take_dim()? != inputs {
            continue;
        }
        let s = singularities(p, sub, lo, hi)?;
        for (i, (at, kind)) in s.at.into_iter().zip(s.kind).enumerate() {
            if let (Some(oa), Some(ok)) = (out.at.get_mut(i), out.kind.get_mut(i)) {
                oa.extend(at);
                ok.extend(kind);
            }
        }
    }
    Ok(out)
}

/// `outer(inner)`: the inner law's points, then the outer law's points mapped back through
/// the inverse of the inner law (kind `-1`) when it has one.
fn composite(
    p: &mut dyn Problems,
    outer: &Law,
    inner: &Law,
    lo: f64,
    hi: f64,
) -> Result<Singularities> {
    let inner_n = dims(inner.take_dim()?);
    let mut out = if inner_n > 0 {
        singularities(p, inner, lo, hi)?
    } else {
        Singularities::none(0)
    };
    let outer_n = dims(outer.take_dim()?);
    let mapped = if outer_n > 0 {
        singularities(p, outer, lo, hi)?
    } else {
        Singularities::none(0)
    };
    let inv = inverse(p, inner)?;
    out.at.resize(inner_n, Vec::new());
    out.kind.resize(inner_n, Vec::new());
    if let Some(inv) = inv {
        for k in 0..mapped.len() {
            let point: Vec<f64> = mapped
                .at
                .iter()
                .take(outer_n)
                .map(|a| a.get(k).copied().unwrap_or(0.0))
                .collect();
            let back = eval_p(p, &inv, &point, None)?;
            for i in 0..inner_n {
                out.at[i].push(back.get(i).copied().unwrap_or(0.0));
                out.kind[i].push(-1);
            }
        }
    }
    Ok(out)
}

/// A MULTI_CUR: the start (kind 2), each segment's points moved into the joined parameter
/// (reversed when a segment gives them in falling order), and each join (kind 2); a point within
/// `resnor` of the one before it is left out.
fn multiple_curve(
    p: &mut dyn Problems,
    law: &Law,
    subs: &[Option<Law>],
    lo: f64,
    hi: f64,
) -> Result<Singularities> {
    let (starts, ends) = match &*law.state() {
        State::MultipleCurve { starts, ends, .. } => (starts.clone(), ends.clone()),
        _ => return Err(LawError::Crash("a MULTI_CUR without its segments")),
    };
    let n = subs.len();
    if n == 0 {
        return Err(LawError::Crash("a MULTI_CUR without its start"));
    }
    let start_law = need(&subs[n - 1])?;
    let mut offset = eval1(p, start_law, 0.0)?;
    let mut pieces = Vec::with_capacity(n - 1);
    for (i, sub) in subs[..n - 1].iter().enumerate() {
        let s = singularities(p, need(sub)?, lo, hi)?;
        let start = *starts
            .get(i)
            .ok_or(LawError::Crash("a segment without a range"))?;
        let end = *ends
            .get(i)
            .ok_or(LawError::Crash("a segment without a range"))?;
        let mut at: Vec<f64> = s.at.first().cloned().unwrap_or_default();
        let mut kind: Vec<i32> = s.kind.first().cloned().unwrap_or_default();
        for v in &mut at {
            *v += offset - start;
        }
        if at.len() > 1 && at[1] < at[0] {
            at.reverse();
            kind.reverse();
        }
        pieces.push((at, kind));
        offset += end - start;
    }
    let mut at = vec![eval1(p, start_law, 0.0)?];
    let mut kind = vec![2];
    let mut join = at[0];
    for (i, (pa, pk)) in pieces.into_iter().enumerate() {
        for (v, k) in pa.into_iter().zip(pk) {
            let d = (at[at.len() - 1] - v).abs();
            if RESNOR < d {
                at.push(v);
                kind.push(k);
            }
        }
        join += ends[i] - starts[i];
        let d = (at[at.len() - 1] - join).abs();
        if RESNOR < d {
            at.push(join);
            kind.push(2);
        }
    }
    Ok(Singularities {
        at: vec![at],
        kind: vec![kind],
    })
}

#[cfg(test)]
mod tests {
    use super::sort;

    #[test]
    fn sort_keeps_points_in_range_and_drops_near_repeats() {
        let (at, kind) = sort(
            &[3.0, 1.0, 1.0 + 1e-7, -1.0, 2.0],
            &[1, 2, 3, 4, 5],
            0.0,
            2.5,
        );
        assert_eq!(at, vec![1.0, 2.0]);
        assert_eq!(kind, vec![2, 5]);
    }

    #[test]
    fn a_repeat_after_a_dropped_point_is_still_dropped() {
        // The kernel compares with the point sorted before, kept or not.
        let (at, _) = sort(&[-1.0, -1.0 + 1e-7, 0.5], &[0, 0, 0], -0.5, 1.0);
        assert_eq!(at, vec![0.5]);
    }
}
