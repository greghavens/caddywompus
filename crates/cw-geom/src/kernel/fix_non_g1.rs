//! The modeler's smoothing of small kinks in a spline, run when a spline is imported: at an
//! inner knot where the spline's direction changes by no more than one degree, the
//! control points on either side of the knot are put on the line through the knot's point
//! along the mean of the two tangents, and the knot is then removed if it can be.
//!
//! The steps, in the modeler's order:
//!
//! 1. **Breaks.** Each distinct inner knot of the original spline is looked at (from the
//!    knot after the first `degree + 1` up to the one before the last control point's): its
//!    left and right first derivatives are taken with the kernel's evaluator. A zero
//!    derivative on exactly one side (within `1e-6`), or two derivatives whose directions
//!    differ ([`is_zero`] of the cross product of their unit vectors within `1e-6`), make a
//!    change of direction there. Only these are smoothed; a change of speed alone is not.
//! 2. **Smoothing.** For each change of direction in order, on the spline as smoothed so
//!    far: a quadratic is first raised to a cubic ([`raise_degree`]); a spline of lower
//!    degree is left alone. The knot is found again as the first whose successor lies at
//!    least `1e-11` above the parameter; the first knot of the spline is left alone (that is
//!    a periodic spline's seam). The angle between the left and right derivatives there must
//!    be at most one degree. The point `degree + 1` before the knot's index and the one
//!    `degree - 1` before it are each moved to their foot on the line through the knot's point
//!    along the normalised sum of the two unit tangents; each must lie within the caller's
//!    tolerance of its foot, or the spline is left as it was. The knot is then removed once within `1e-6`
//!    ([`remove_knot_once`]), whether or not that succeeds.
//!
//! The result reports whether every change of direction was smoothed.

use super::knot_removal::{SplineData, remove_knot_once};
use super::spline_curve::Bs3;

/// The modeler's absolute tolerance.
const RESABS: f64 = 1e-6;

/// The modeler's normal tolerance.
const RESNOR: f64 = 1e-10;

/// The largest change of direction smoothed, in degrees.
const MAX_ANGLE: f64 = 1.0;

/// The kernel's degrees per radian.
const DEGREES: f64 = 57.29577951308232;

type V = [f64; 3];

fn is_zero(v: V, t: f64) -> bool {
    -t <= v[0]
        && -t <= v[1]
        && -t <= v[2]
        && v[0] <= t
        && v[1] <= t
        && v[2] <= t
        && (v[1] * v[1] + v[0] * v[0]) + v[2] * v[2] <= t * t
}

fn len_sq(a: V) -> f64 {
    a[0] * a[0] + a[1] * a[1] + a[2] * a[2]
}

fn normalise(a: V) -> V {
    let l2 = len_sq(a);
    if l2 >= 1e-20 {
        let l = l2.sqrt();
        [a[0] / l, a[1] / l, a[2] / l]
    } else {
        [0.0; 3]
    }
}

/// The kernel's angle between two vectors (`VEC_angle`): zero when both their cross and
/// dot products are within the normal tolerance of zero.
fn vec_angle(a: V, b: V) -> f64 {
    let x = b[2] * a[1] - b[1] * a[2];
    let y = b[0] * a[2] - a[0] * b[2];
    let z = a[0] * b[1] - b[0] * a[1];
    let l = (y * y + x * x + z * z).sqrt();
    let d = a[0] * b[0] + b[1] * a[1] + a[2] * b[2];
    if l.abs() > RESNOR || d.abs() > RESNOR {
        cw_math::libm::atan2(l, d)
    } else {
        0.0
    }
}

/// The foot of `x` on the line through `a` and `b` (`project_point_to_line`); `a` when the
/// two are within the absolute tolerance.
fn project(a: V, b: V, x: V) -> V {
    let dx = b[0] - a[0];
    let dy = b[1] - a[1];
    let dz = b[2] - a[2];
    if dx * dx + dy * dy + dz * dz <= RESABS * RESABS
        && dx.abs() <= RESABS
        && dy.abs() <= RESABS
        && dz.abs() <= RESABS
    {
        return a;
    }
    let l = (dx * dx + dy * dy + dz * dz).sqrt();
    let d = [dx / l, dy / l, dz / l];
    let t = (x[1] - a[1]) * d[1] + (x[0] - a[0]) * d[0] + (x[2] - a[2]) * d[2];
    [t * d[0] + a[0], t * d[1] + a[1], t * d[2] + a[2]]
}

fn bs3(s: &SplineData) -> Bs3 {
    Bs3 {
        degree: s.degree,
        knots: s.knots.clone(),
        points: s.points.clone(),
        weights: s.weights.clone(),
        periodic: false,
    }
}

/// The point and first derivative at `u`, from the left (`side < 0`) or the right.
fn eval(c: &Bs3, u: f64, side: i8) -> (V, V) {
    let r = c.evaluate_sided(u, 1, side);
    (r[0], r[1])
}

/// The knots of the spline raised by one degree (the textbook knot step): each distinct knot
/// once more, the ends `degree + 2` times.
fn raised_knots(p: usize, u: &[f64]) -> Vec<f64> {
    let m = u.len() - 1;
    let ph = p + 1;
    let mut uh = vec![u[0]; ph + 1];
    let (mut a, mut b) = (p, p + 1);
    let mut r: isize = -1;
    let mut ua = u[0];
    while b < m {
        let i = b;
        while b < m && u[b] == u[b + 1] {
            b += 1;
        }
        let mul = b - i + 1;
        let ub = u[b];
        let oldr = r;
        r = p as isize - mul as isize;
        if a != p {
            for _ in 0..(ph as isize - oldr) {
                uh.push(ua);
            }
        }
        if b < m {
            a = b;
            b += 1;
            ua = ub;
        } else {
            for _ in 0..=ph {
                uh.push(ub);
            }
        }
    }
    uh
}

/// The spline raised by one degree as the kernel raises it (`bs3_curve_degree_elevate`): the
/// new knots from [`raised_knots`], each new control point by the blossom recurrence over
/// the old control points, rational points taken multiplied by their weights and divided by
/// their new weights at the end. A knot span of `1e-11` or less is passed over.
pub fn raise_degree(s: &SplineData) -> SplineData {
    let p = s.degree;
    let u = &s.knots;
    let n = s.points.len();
    let pw: Vec<[f64; 4]> = (0..n)
        .map(|i| {
            let q = s.points[i];
            let w = s.weights.as_ref().map_or(1.0, |w| w[i]);
            [q[0] * w, q[1] * w, q[2] * w, w]
        })
        .collect();
    let uh = raised_knots(p, u);
    let nh = uh.len() - (p + 1) - 1;
    let mut q = Vec::with_capacity(nh);
    let mut pos = p;
    for i in 0..nh {
        while pos + 1 < n + p {
            if uh[i] <= u[pos] && u[pos] != u[pos + 1] {
                break;
            }
            pos += 1;
            if pos + 1 > n - 1 + p {
                break;
            }
        }
        let mut a: Vec<[f64; 4]> = (0..=p).map(|j| pw[pos - p + j]).collect();
        let mut b = a.clone();
        for l in 0..p {
            let u1 = uh[i + p - l];
            let u2 = uh[i + p + 1 - l];
            for m in 0..(p - l) {
                let j = p - 1 - m;
                let tl = u[pos - m];
                let tr = u[pos + (p - l) - m];
                let d = tr - tl;
                if d.abs() > 1e-11 {
                    let mut nb = [0.0; 4];
                    let mut na = [0.0; 4];
                    for c in 0..4 {
                        nb[c] = ((tr - u2) * b[j][c] + (u2 - tl) * b[j + 1][c]) / d;
                        na[c] = ((tr - u1) * a[j][c] + (u1 - tl) * a[j + 1][c]) / d + nb[c];
                    }
                    b[j + 1] = nb;
                    a[j + 1] = na;
                }
            }
        }
        let k = (p + 1) as f64;
        q.push([a[p][0] / k, a[p][1] / k, a[p][2] / k, a[p][3] / k]);
    }
    SplineData {
        degree: p + 1,
        knots: uh,
        // A rational point is divided by its new weight; a polynomial one is kept as it is
        // (different only where a span of `1e-11` or less was passed over).
        points: if s.weights.is_some() {
            q.iter()
                .map(|x| [x[0] / x[3], x[1] / x[3], x[2] / x[3]])
                .collect()
        } else {
            q.iter().map(|x| [x[0], x[1], x[2]]).collect()
        },
        weights: s.weights.as_ref().map(|_| q.iter().map(|x| x[3]).collect()),
    }
}

/// The inner knots where the spline changes direction (step 1 of the module's list).
fn direction_changes(s: &SplineData) -> Vec<f64> {
    let p = s.degree;
    let n = s.points.len();
    let c = bs3(s);
    let mut out = Vec::new();
    for pos in (p + 1)..(n + p).saturating_sub(1) {
        if s.knots[pos] == s.knots[pos + 1] {
            continue;
        }
        let u = s.knots[pos];
        let (_, l) = eval(&c, u, -1);
        let (_, r) = eval(&c, u, 1);
        let (zr, zl) = (is_zero(r, RESABS), is_zero(l, RESABS));
        let mut not_g1 = zr != zl;
        let a = normalise(r);
        let b = normalise(l);
        let x = [
            a[1] * b[2] - b[1] * a[2],
            b[0] * a[2] - a[0] * b[2],
            a[0] * b[1] - b[0] * a[1],
        ];
        if !is_zero(x, RESABS) {
            not_g1 = true;
        }
        if not_g1 {
            out.push(u);
        }
    }
    out
}

/// One smoothing at the parameter `u` (step 2 of the module's list); `None` when the spline
/// is left as it was.
fn smooth_at(s: &SplineData, u: f64, tol: f64) -> Option<SplineData> {
    let raised;
    let s = if s.degree == 2 {
        raised = raise_degree(s);
        &raised
    } else {
        s
    };
    let p = s.degree;
    if p < 3 {
        return None;
    }
    let n = s.points.len();
    let knots = &s.knots;
    let mut pos = p;
    while pos + 1 < n + p {
        if u + 1e-11 <= knots[pos + 1] {
            break;
        }
        pos += 1;
    }
    let uk = knots[pos];
    let c = bs3(s);
    let (pt, l) = eval(&c, uk, -1);
    let (_, r) = eval(&c, uk, 1);
    // Negated so that a NaN angle refuses, as the kernel's comparison does.
    #[allow(clippy::neg_cmp_op_on_partial_ord)]
    if !(vec_angle(l, r) * DEGREES <= MAX_ANGLE) {
        return None;
    }
    if pos == p {
        return None;
    }
    let nr = normalise(r);
    let nl = normalise(l);
    let t = normalise([nl[0] + nr[0], nr[1] + nl[1], nr[2] + nl[2]]);
    let b = [t[0] + pt[0], t[1] + pt[1], t[2] + pt[2]];
    let mut points = s.points.clone();
    for i in [pos - p - 1, pos - p + 1] {
        let f = project(pt, b, points[i]);
        let q = points[i];
        if tol * tol < len_sq([f[0] - q[0], f[1] - q[1], f[2] - q[2]]) {
            return None;
        }
        points[i] = f;
    }
    let moved = SplineData {
        points,
        ..s.clone()
    };
    Some(remove_knot_once(&moved, uk, RESABS))
}

/// What the smoothing made of a spline.
#[derive(Clone, Debug, PartialEq)]
pub struct FixNonG1 {
    /// The spline after every smoothing that was made.
    pub spline: SplineData,
    /// Whether every change of direction was smoothed.
    pub all_fixed: bool,
}

/// The modeler's smoothing of the small kinks of an open spline (`api_fix_curve_nonG1`),
/// each moved control point allowed within `tol` of where it was; see the module's list.
pub fn fix_non_g1(s: &SplineData, tol: f64) -> FixNonG1 {
    let mut cur = s.clone();
    let mut all_fixed = true;
    for u in direction_changes(s) {
        match smooth_at(&cur, u, tol) {
            Some(r) => cur = r,
            None => all_fixed = false,
        }
    }
    FixNonG1 {
        spline: cur,
        all_fixed,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn hex(s: &str) -> f64 {
        f64::from_bits(u64::from_str_radix(s, 16).unwrap())
    }

    /// One recorded curve: `tag D d R r C m points... [W m weights...] K m knots...`.
    fn curve(text: &str) -> SplineData {
        let t: Vec<&str> = text.split_whitespace().collect();
        let degree: usize = t[2].parse().unwrap();
        let m: usize = t[6].parse().unwrap();
        let mut i = 7;
        let points = (0..m)
            .map(|k| {
                [
                    hex(t[i + 3 * k]),
                    hex(t[i + 3 * k + 1]),
                    hex(t[i + 3 * k + 2]),
                ]
            })
            .collect();
        i += 3 * m;
        let mut weights = None;
        if t[i] == "W" {
            let mw: usize = t[i + 1].parse().unwrap();
            weights = Some((0..mw).map(|k| hex(t[i + 2 + k])).collect());
            i += 2 + mw;
        }
        let mk: usize = t[i + 1].parse().unwrap();
        let knots = (0..mk).map(|k| hex(t[i + 2 + k])).collect();
        SplineData {
            degree,
            knots,
            points,
            weights,
        }
    }

    /// Splines the modeler's import repair was run on (tolerance `1e-11`), each with what the
    /// smoothing made of it: kinks within and beyond a degree, points on and off the line,
    /// quadratics raised to cubics, rational and polynomial.
    #[test]
    fn smoothing_matches_the_recorded_modeler() {
        let text = include_str!("fix_non_g1_vectors.txt");
        let mut cases = 0;
        let mut changed = 0;
        for line in text.lines().filter(|l| !l.starts_with('#')) {
            let parts: Vec<&str> = line.split(" | ").collect();
            let before = curve(parts[0]);
            let after = curve(parts[1]);
            let fixed = parts[2] == "F 1";
            let r = fix_non_g1(&before, 1e-11);
            assert_eq!(r.spline, after, "case {cases}");
            assert_eq!(r.all_fixed, fixed, "case {cases}");
            changed += usize::from(before != after);
            cases += 1;
        }
        assert_eq!(cases, 225);
        assert_eq!(changed, 140);
    }

    /// A quadratic raised to a cubic keeps its shape: the raised curve passes through the
    /// same points.
    #[test]
    fn raising_keeps_the_curve() {
        let s = SplineData {
            degree: 2,
            knots: vec![0.0, 0.0, 0.0, 1.0, 2.0, 2.0, 2.0],
            points: vec![
                [0.0, 0.0, 0.0],
                [1.0, 2.0, 0.0],
                [3.0, 2.0, 1.0],
                [4.0, 0.0, 0.0],
            ],
            weights: None,
        };
        let r = raise_degree(&s);
        assert_eq!(r.degree, 3);
        assert_eq!(
            r.knots,
            vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 2.0, 2.0, 2.0, 2.0]
        );
        for t in [0.0, 0.3, 1.0, 1.7, 2.0] {
            let a = eval(&bs3(&s), t, 1).0;
            let b = eval(&bs3(&r), t, 1).0;
            for c in 0..3 {
                assert!((a[c] - b[c]).abs() < 1e-12, "{t}: {a:?} {b:?}");
            }
        }
    }

    /// A point is moved only when it lies within the tolerance of its foot: a kink of a tenth
    /// of a degree on a long span is refused at `1e-4` and smoothed at `1e-3`, the same kink on
    /// a short span smoothed at `1e-4`.
    #[test]
    fn points_beyond_the_tolerance_refuse_the_smoothing() {
        let kinked = |len: f64| {
            let a = 0.1f64.to_radians();
            SplineData {
                degree: 3,
                knots: vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 2.0, 2.0, 2.0, 2.0],
                points: vec![
                    [-3.0 * len, 0.0, 0.0],
                    [-2.0 * len, 0.0, 0.0],
                    [-len, 0.0, 0.0],
                    [0.0, 0.0, 0.0],
                    [len * a.cos(), len * a.sin(), 0.0],
                    [2.0 * len * a.cos(), 2.0 * len * a.sin(), 0.0],
                    [3.0 * len * a.cos(), 3.0 * len * a.sin(), 0.0],
                ],
                weights: None,
            }
        };
        assert!(!fix_non_g1(&kinked(1.0), 1e-4).all_fixed);
        assert_eq!(fix_non_g1(&kinked(1.0), 1e-4).spline, kinked(1.0));
        assert!(fix_non_g1(&kinked(1.0), 1e-3).all_fixed);
        let short = fix_non_g1(&kinked(1e-4), 1e-4);
        assert!(short.all_fixed);
        assert_ne!(short.spline, kinked(1e-4));
    }

    /// A kink of more than a degree is left as it is.
    #[test]
    fn kinks_beyond_a_degree_are_kept() {
        let s = SplineData {
            degree: 3,
            knots: vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 2.0, 2.0, 2.0, 2.0],
            points: vec![
                [-3.0, 0.0, 0.0],
                [-2.0, 0.0, 0.0],
                [-1.0, 0.0, 0.0],
                [0.0, 0.0, 0.0],
                [1.0, 1.0, 0.0],
                [2.0, 2.0, 0.0],
                [3.0, 3.0, 0.0],
            ],
            weights: None,
        };
        let r = fix_non_g1(&s, 1e-4);
        assert!(!r.all_fixed);
        assert_eq!(r.spline, s);
    }

    /// Splines with a knot span from `3e-12` to `5e-9` long, each raised once and twice by
    /// the modeler: spans of `1e-11` or less are passed over, and a polynomial curve's points
    /// are then not renormalised.
    #[test]
    fn raising_matches_the_recorded_modeler_on_short_spans() {
        let bits = |s: &SplineData| {
            let mut v: Vec<u64> = s.knots.iter().map(|x| x.to_bits()).collect();
            v.extend(s.points.iter().flatten().map(|x| x.to_bits()));
            v.extend(s.weights.iter().flatten().map(|x| x.to_bits()));
            (s.degree, v)
        };
        let mut cases = 0;
        for line in include_str!("raise_vectors.txt").lines() {
            let parts: Vec<&str> = line.split(" | ").collect();
            let start = curve(parts[0]);
            let once = curve(parts[1]);
            let twice = curve(parts[2]);
            assert_eq!(bits(&raise_degree(&start)), bits(&once), "case {cases}");
            assert_eq!(bits(&raise_degree(&once)), bits(&twice), "case {cases}");
            cases += 1;
        }
        assert_eq!(cases, 60);
    }
}
