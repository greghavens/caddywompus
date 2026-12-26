//! Axis overtravel detection.

use super::range::Range;

/// Overtravel detection tolerance (internal units).
pub const OVERTRAVEL_TOLERANCE: f64 = 1e-4;
/// Below this length a move counts as stationary.
pub const STATIONARY_MOVE: f64 = 1e-6;

/// Which limit a value violates.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Limit {
    /// Below the minimum.
    Lower,
    /// Above the maximum.
    Upper,
}

/// An axis limit with its identification.
#[derive(Clone, Debug, PartialEq)]
pub struct AxisLimit {
    /// Axis name.
    pub name: String,
    /// Machine part id.
    pub part_id: String,
    /// Nominal limits.
    pub range: Range,
}

/// One violation.
#[derive(Clone, Debug, PartialEq)]
pub struct Violation {
    /// Axis name.
    pub axis: String,
    /// Machine part id.
    pub part_id: String,
    /// Violated limit.
    pub limit: Limit,
    /// Excess beyond the nominal bound.
    pub amount: f64,
}

impl Violation {
    /// Message with the four slots: axis, limit, amount, unit.
    #[must_use]
    pub fn format(&self, unit: &str) -> String {
        let which = match self.limit {
            Limit::Lower => "lower",
            Limit::Upper => "upper",
        };
        format!(
            "axis {} exceeds its {which} limit by {}{unit}",
            self.axis, self.amount
        )
    }
}

fn widened(r: &Range) -> (f64, f64) {
    (r.min - OVERTRAVEL_TOLERANCE, r.max + OVERTRAVEL_TOLERANCE)
}

/// Violation of a single value against the widened range; the excess is measured against the
/// nominal bound.
#[must_use]
pub fn compute_value_violation(limit: &AxisLimit, v: f64) -> Option<Violation> {
    let r = &limit.range;
    if r.is_non_range() {
        return None;
    }
    let (lo, hi) = widened(r);
    if (lo..=hi).contains(&v) {
        return None;
    }
    // Upper when the value is at or above the nominal minimum, lower otherwise; a NaN value
    // therefore reports the lower limit with a NaN amount.
    let (which, amount) = if v >= r.min {
        (Limit::Upper, v - r.max)
    } else {
        (Limit::Lower, r.min - v)
    };
    Some(Violation {
        axis: limit.name.clone(),
        part_id: limit.part_id.clone(),
        limit: which,
        amount,
    })
}

/// Fractions t at which `from + t·(to − from)` crosses the nominal bounds, clamped to [0, 1].
fn crossings(r: &Range, from: f64, to: f64) -> (f64, f64) {
    let d = to - from;
    let t_min = ((r.min - from) / d).clamp(0.0, 1.0);
    let t_max = ((r.max - from) / d).clamp(0.0, 1.0);
    (t_min, t_max)
}

/// A fraction interval of a move (start, end in 0..1).
pub type Interval = (f64, f64);

/// The out-of-range fraction intervals of a move: one at the start and one at the end.
#[must_use]
pub fn calculate_overtravels(
    limit: &AxisLimit,
    from: f64,
    to: f64,
) -> (Option<Interval>, Option<Interval>) {
    let r = &limit.range;
    if r.is_non_range() {
        return (None, None);
    }
    let (lo, hi) = widened(r);
    let outside = |v: f64| !(lo..=hi).contains(&v);
    if (to - from).abs() < STATIONARY_MOVE {
        return (outside(to).then_some((0.0, 1.0)), None);
    }
    let (t_min, t_max) = crossings(r, from, to);
    let (t_enter, t_leave) = if to > from {
        (t_min, t_max)
    } else {
        (t_max, t_min)
    };
    let start = outside(from).then_some((0.0, t_enter));
    let end = outside(to).then_some((t_leave, 1.0));
    (start, end)
}

fn worse(a: Option<Violation>, b: Option<Violation>) -> Option<Violation> {
    match (a, b) {
        (Some(x), Some(y)) => Some(if y.amount > x.amount { y } else { x }),
        (x, None) => x,
        (None, y) => y,
    }
}

/// The worst violation over a move: the value at 0, 1 and the two nominal-bound crossings.
#[must_use]
pub fn compute_move_violation(limit: &AxisLimit, from: f64, to: f64) -> Option<Violation> {
    if (to - from).abs() < STATIONARY_MOVE || limit.range.is_non_range() {
        return compute_value_violation(limit, to);
    }
    let (a, b) = crossings(&limit.range, from, to);
    [0.0, 1.0, a, b]
        .into_iter()
        .map(|t| compute_value_violation(limit, from + t * (to - from)))
        .fold(None, worse)
}

/// Violation of a stationary position.
#[must_use]
pub fn compute_stationary_violation(limit: &AxisLimit, v: f64) -> Option<Violation> {
    compute_value_violation(limit, v)
}

/// The worst violation over all axes of a move (`from`, `to` and `limits` of equal size).
#[must_use]
pub fn find_worst_violation(limits: &[AxisLimit], from: &[f64], to: &[f64]) -> Option<Violation> {
    if limits.len() != from.len() || limits.len() != to.len() {
        return None;
    }
    limits
        .iter()
        .zip(from.iter().zip(to))
        .map(|(l, (f, t))| compute_move_violation(l, *f, *t))
        .fold(None, worse)
}

/// True when every axis value lies within its widened limits.
#[must_use]
pub fn is_within_limits(limits: &[AxisLimit], values: &[f64]) -> bool {
    limits.len() == values.len()
        && limits
            .iter()
            .zip(values)
            .all(|(l, v)| compute_value_violation(l, *v).is_none())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::machine::range::Actuator;

    fn x(min: f64, max: f64) -> AxisLimit {
        AxisLimit {
            name: "X".into(),
            part_id: "x".into(),
            range: Range::new(min, max, Actuator::Linear),
        }
    }

    #[test]
    fn value_violation_uses_tolerance_and_nominal_excess() {
        let l = x(0.0, 100.0);
        assert!(compute_value_violation(&l, 100.0 + 0.9e-4).is_none());
        let v = compute_value_violation(&l, 100.5).unwrap();
        assert_eq!(v.limit, Limit::Upper);
        assert!((v.amount - 0.5).abs() < 1e-12);
        let v = compute_value_violation(&l, -2.0).unwrap();
        assert_eq!((v.limit, v.amount), (Limit::Lower, 2.0));
        assert_eq!(v.format("mm"), "axis X exceeds its lower limit by 2mm");
        let v = compute_value_violation(&l, f64::NAN).unwrap();
        assert_eq!(v.limit, Limit::Lower);
        assert!(v.amount.is_nan());
    }

    #[test]
    fn overtravel_intervals() {
        let l = x(0.0, 100.0);
        assert_eq!(
            calculate_overtravels(&l, -10.0, 90.0),
            (Some((0.0, 0.1)), None)
        );
        assert_eq!(
            calculate_overtravels(&l, 50.0, 150.0),
            (None, Some((0.5, 1.0)))
        );
        assert_eq!(
            calculate_overtravels(&l, 150.0, 150.0),
            (Some((0.0, 1.0)), None)
        );
        let (s, e) = calculate_overtravels(&l, 110.0, -10.0);
        assert_eq!(s, Some((0.0, 10.0 / 120.0)));
        assert!((e.unwrap().0 - 110.0 / 120.0).abs() < 1e-12);
    }

    #[test]
    fn move_and_all_axes() {
        let l = x(0.0, 100.0);
        assert!(compute_move_violation(&l, 10.0, 90.0).is_none());
        assert_eq!(
            compute_move_violation(&l, 10.0, 130.0).unwrap().amount,
            30.0
        );
        let limits = [x(0.0, 100.0), x(0.0, 10.0)];
        let w = find_worst_violation(&limits, &[0.0, 0.0], &[101.0, 15.0]).unwrap();
        assert_eq!(w.amount, 5.0);
        assert!(is_within_limits(&limits, &[50.0, 5.0]));
        assert!(!is_within_limits(&limits, &[50.0]));
    }
}
