//! The modeler's simplification of a spline edge into a line or a circle.
//!
//! The 2D exporter's modeler repair pass looks at every spline edge and replaces its curve
//! with a straight line or a circle when the spline lies within the modeler's absolute
//! tolerance (1e-6) of one. The exporter then writes the edge as a `LINE` or an `ARC`
//! (`CIRCLE` when it closes) instead of a `SPLINE`. The steps, in the modeler's order:
//!
//! 1. **Ends.** `s` is the point at the start parameter `t₀`. The end is the point at
//!    `t₁ − i·(t₁ − t₀)/10` for the first `i` of 0…9 whose point differs from `s` by more
//!    than the tolerance; a spline whose ten points all coincide with `s` is left alone.
//!    When some `i > 0` had to be taken the spline closes on itself.
//! 2. **Line.** The straight from `s` along the unit vector towards the end is tried
//!    against the spline ([`fits`]); it is kept unless the spline closes.
//! 3. **Middle.** A middle point `m` is sought by halving towards the end that the trial
//!    point did not coincide with, at most four times.
//! 4. **Circle.** The circle through `s`, `m` and the end, of radius at most 1000, with its
//!    major axis from the centre to the end. Its direction is checked against the
//!    spline's tangent at the start, the middle and the end (reversed when two of them
//!    point the other way), then the circle is tried against the spline ([`fits`]).
//! 5. **Range.** The edge runs from the circle parameter of `s` to that of the end (lifted
//!    by a turn when not above it), or over a whole turn from `s` when the spline closes.
//!
//! A trial ([`fits`]) evaluates the spline at the eighths `t₀ + i·h`, `h = (t₁ − t₀)/10`,
//! `i = 1…8`, the third and sixth moved back by `h/7.2` and the fourth moved on by
//! `h/5.9`, and requires the foot of each point on the candidate within the tolerance of
//! it. The point at half the spline's length is checked too when its parameter is at least
//! a hundredth of the range away from the middle.

use cw_geom::kernel::curve::{CurveDerivs, CurveEvaluator, KernelCurve};
use cw_geom::kernel::cvec::{RESABS, is_zero, len_sq, normalise};
use cw_geom::kernel::ellipse_fit::ellipse_5_pos;
use cw_geom::kernel::interval::Interval;
use cw_geom::kernel::spline_curve::Bs3;
use cw_geom::kernel::surface::ellipse_angle;
use cw_math::{Point3, Vector3};
use cw_nurbs::NurbsCurve3;

type V = [f64; 3];

/// The most samples back from the end the closure test takes.
const END_TRIES: i32 = 10;

/// The largest radius a circle may have.
const MAX_RADIUS: f64 = 1000.0;

/// The smallest ratio of the radii an ellipse through five points may have.
const SMALLEST_RATIO: f64 = 0.01;

/// The angle tolerance of the tangent direction checks.
const DIRECTION_TOLERANCE: f64 = 0.314;

/// The shortest tangent the direction checks accept.
const SHORTEST_TANGENT: f64 = 1e-11;

/// What a spline edge becomes.
#[derive(Clone, Debug, PartialEq)]
pub(crate) enum Simplified {
    /// A straight from `root` along the unit vector `direction`, over `start..end`, made
    /// to run to `far`, the point where the spline was first found apart from its start;
    /// `closed` when the spline ends where it starts.
    Line {
        root: V,
        direction: V,
        start: f64,
        end: f64,
        far: V,
        closed: bool,
    },
    /// An ellipse of centre `centre`, unit normal `normal`, major axis `major` (its length
    /// the major radius) and ratio `ratio` of its radii, over `start..end`; a circle when
    /// the ratio is 1.
    Conic {
        centre: V,
        normal: V,
        major: V,
        ratio: f64,
        start: f64,
        end: f64,
        closed: bool,
    },
}

fn sub(a: V, b: V) -> V {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

/// Whether `a` and `b` are the same point within `tol`, the squares summed y, x, z.
fn same(a: V, b: V, tol: f64) -> bool {
    let (dx, dy, dz) = (a[0] - b[0], a[1] - b[1], a[2] - b[2]);
    dx <= tol
        && -tol <= dx
        && dy <= tol
        && -tol <= dy
        && dz <= tol
        && -tol <= dz
        && dy * dy + dx * dx + dz * dz <= tol * tol
}

/// Whether the foot `f` of `p` is within `tol` of it, the squares summed x, y, z.
fn near(p: V, f: V, tol: f64) -> bool {
    let (dx, dy, dz) = (p[0] - f[0], p[1] - f[1], p[2] - f[2]);
    dx <= tol
        && -tol <= dx
        && dy <= tol
        && -tol <= dy
        && dz <= tol
        && -tol <= dz
        && dx * dx + dy * dy + dz * dz <= tol * tol
}

fn len(v: V) -> f64 {
    (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt()
}

/// The modeler's spline as the 2D exporter hands it over: the curve's control points
/// read back divided by their weights, with the weights and knots as they are.
#[derive(Debug)]
struct ExactSpline(Bs3);

impl CurveEvaluator for ExactSpline {
    fn evaluate(&self, t: f64, nd: usize, side: i8) -> Option<CurveDerivs> {
        let e = self.0.evaluate_sided(t, nd, side);
        Some(CurveDerivs {
            point: e[0],
            derivs: e[1..].to_vec(),
        })
    }
    fn param_range(&self) -> Interval {
        let p = self.0.degree;
        Interval::new(self.0.knots[p], self.0.knots[self.0.points.len()])
    }
    fn periodic(&self) -> bool {
        false
    }
    fn param_period(&self) -> f64 {
        0.0
    }
    fn closed(&self) -> bool {
        false
    }
    fn turning_angle(&self, _range: &Interval) -> f64 {
        self.0.angle()
    }
    fn seek_knots(&self) -> Option<(Vec<f64>, bool)> {
        None
    }
    fn approximation(&self) -> Option<Bs3> {
        Some(self.0.clone())
    }
}

/// The modeler's spline curve of `nc`.
pub(crate) fn kernel_spline(nc: &NurbsCurve3) -> KernelCurve {
    let points = nc
        .control_points()
        .iter()
        .map(|p| [p.x, p.y, p.z])
        .collect();
    let b = Bs3 {
        degree: nc.degree(),
        knots: nc.knots().to_vec(),
        points,
        weights: if nc.is_rational() { nc.weights() } else { None },
        periodic: false,
    };
    let curve = ExactSpline(b);
    let subset = curve.param_range();
    KernelCurve::Evaluated {
        curve: std::sync::Arc::new(curve),
        subset,
    }
}

/// The spline the modeler keeps after removing the knots it does not need (to within
/// `1e-11`); a periodic spline, or one it cannot rebuild, as it is.
pub(crate) fn without_extra_knots(nc: &NurbsCurve3) -> NurbsCurve3 {
    use cw_geom::kernel::knot_removal::{SplineData, remove_extra_knots};
    if nc.is_periodic() {
        return nc.clone();
    }
    let data = SplineData {
        degree: nc.degree(),
        knots: nc.knots().to_vec(),
        points: nc
            .control_points()
            .iter()
            .map(|p| [p.x, p.y, p.z])
            .collect(),
        weights: if nc.is_rational() { nc.weights() } else { None },
    };
    let kept = remove_extra_knots(&data, 1e-11);
    if kept == data {
        return nc.clone();
    }
    let pts: Vec<Point3> = kept
        .points
        .iter()
        .map(|p| Point3::new(p[0], p[1], p[2]))
        .collect();
    let built = match &kept.weights {
        Some(w) => NurbsCurve3::create_rational(&pts, kept.degree, &kept.knots, w, false),
        None => NurbsCurve3::create_non_rational(&pts, kept.degree, &kept.knots, false),
    };
    built.unwrap_or_else(|_| nc.clone())
}

/// The foot of `p` on `candidate`.
fn foot(candidate: &KernelCurve, p: V) -> Option<V> {
    candidate.point_perp(p, None).map(|f| f.foot)
}

/// Whether the spline `c` over `t0..t1` lies within `tol` of `candidate`, sampled as the
/// modeler samples it.
pub(crate) fn fits(candidate: &KernelCurve, c: &KernelCurve, t0: f64, t1: f64, tol: f64) -> bool {
    let n = 10;
    let last = n - 1;
    let h = (t1 - t0) / f64::from(n);
    let mut i = 1;
    while i < last {
        let mut t = f64::from(i) * h + t0;
        if 1 < i && i < last - 2 {
            if i == (i / 3) * 3 {
                t -= h / 7.2;
            }
            if i % 4 == 0 {
                t += h / 5.9;
            }
        }
        let Some(p) = c.eval_position(t) else {
            return false;
        };
        let Some(f) = foot(candidate, p) else {
            return false;
        };
        if !near(p, f, tol) {
            return false;
        }
        i += 1;
    }
    let range = Interval::new(t0, t1);
    let Some(length) = c.length(t0, t1) else {
        return false;
    };
    let Some((half, _)) = c.length_param(t0, length * 0.5) else {
        return false;
    };
    if range.length() / 100.0 > (half - range.mid_pt()).abs() {
        return true;
    }
    let Some(p) = c.eval_position(half) else {
        return false;
    };
    match foot(candidate, p) {
        Some(f) => near(p, f, tol),
        None => false,
    }
}

/// The middle point between `s` (at `t0`) and `e` (at `t1`): halving towards the end the
/// trial point did not coincide with, at most `tries` times. `None` when no point apart
/// from both is found.
fn middle(c: &KernelCurve, tries: i32, s: V, t0: f64, e: V, t1: f64) -> Option<(V, f64)> {
    let tol = RESABS;
    let mut t = (t0 + t1) * 0.5;
    for _ in 0..tries {
        let m = c.eval_position(t)?;
        if !same(s, m, tol) {
            if !same(m, e, tol) {
                return Some((m, t));
            }
            t = (t0 + t) * 0.5;
        } else {
            if same(m, e, tol) {
                return None;
            }
            t = (t1 + t) * 0.5;
        }
    }
    None
}

/// The circle through `p1`, `p2` and `p3`: its centre, unit normal and radius. `None` when
/// the three points lie on a line.
pub(crate) fn circle_through(p1: V, p2: V, p3: V) -> Option<(V, V, f64)> {
    let a = sub(p2, p1);
    let b = sub(p3, p1);
    let la = len_sq(a);
    let lb = len_sq(b);
    let c = [
        b[2] * a[1] - b[1] * a[2],
        b[0] * a[2] - b[2] * a[0],
        b[1] * a[0] - b[0] * a[1],
    ];
    if is_zero(c, RESABS) {
        return None;
    }
    let normal = normalise(c);
    let dot = (b[1] * a[1] + b[0] * a[0]) + b[2] * a[2];
    let l2 = len_sq(c);
    let l2 = l2 + l2;
    let d3 = (lb - dot) * la;
    let d9 = (la - dot) * lb;
    let off = [
        (b[0] * d3 + a[0] * d9) / l2,
        (b[1] * d3 + a[1] * d9) / l2,
        (a[2] * d9 + b[2] * d3) / l2,
    ];
    let centre = [off[0] + p1[0], off[1] + p1[1], off[2] + p1[2]];
    Some((centre, normal, len(off)))
}

/// Whether the unit vector `u` and the vector `v` point the same way within `tol`.
fn parallel(u: V, v: V, tol: f64) -> bool {
    let d = v[0] * u[0] + v[1] * u[1] + v[2] * u[2];
    let l = v[0] * v[0] + v[1] * v[1] + v[2] * v[2];
    if d < 0.0 || d * d < l * 0.999 {
        return false;
    }
    let x = u[2] * v[0] - v[2] * u[0];
    let y = u[0] * v[1] - v[0] * u[1];
    let z = v[2] * u[1] - u[2] * v[1];
    x * x + z * z + y * y <= tol * tol * l
}

/// Whether the unit vector `u` and the vector `v` point opposite ways within `tol`.
fn antiparallel(u: V, v: V, tol: f64) -> bool {
    let d = v[0] * u[0] + v[1] * u[1] + v[2] * u[2];
    let l = v[0] * v[0] + v[1] * v[1] + v[2] * v[2];
    if 0.0 < d || d * d < l * 0.999 {
        return false;
    }
    let x = u[2] * v[0] - v[2] * u[0];
    let y = u[0] * v[1] - v[0] * u[1];
    let z = v[2] * u[1] - u[2] * v[1];
    x * x + z * z + y * y <= tol * tol * l
}

fn ellipse(centre: V, normal: V, major: V, ratio: f64) -> KernelCurve {
    KernelCurve::Ellipse {
        centre: Point3::new(centre[0], centre[1], centre[2]),
        normal: Vector3::new(normal[0], normal[1], normal[2]),
        major: Vector3::new(major[0], major[1], major[2]),
        ratio,
        subset: Interval::unbounded(),
    }
}

/// The modeler's parameter of `p` on the whole ellipse of `centre`, `normal`, `major` and
/// `ratio`: for a ratio other than 1, of the foot of `p` on it.
fn conic_param(centre: V, normal: V, major: V, ratio: f64, p: V) -> Option<f64> {
    #[allow(clippy::float_cmp)]
    let p = if ratio == 1.0 {
        p
    } else {
        ellipse(centre, normal, major, ratio)
            .point_perp(p, None)?
            .foot
    };
    ellipse_angle(centre, normal, major, ratio, p, None)
}

/// The ellipse of `centre`, `normal`, `major` and `ratio` checked against the spline `c`
/// over `t0..t1` through the points `pts` (start, middle, end): the ellipse as kept
/// (reversed when it runs against the spline) and its range, or `None` when it does not
/// fit.
#[allow(clippy::too_many_arguments)]
fn conic_fit(
    c: &KernelCurve,
    pts: [V; 3],
    centre: V,
    mut normal: V,
    major: V,
    ratio: f64,
    t0: f64,
    t1: f64,
    closed: bool,
) -> Option<Simplified> {
    let params = [t0, (t0 + t1) * 0.5, t1];
    let mut against = 0;
    let mut middle_against = false;
    let candidate = ellipse(centre, normal, major, ratio);
    for (k, (&p, &t)) in pts.iter().zip(params.iter()).enumerate() {
        let dir = candidate.point_perp(p, None)?.tangent;
        let d = c.evaluate(t, 1, 0)?.derivs[0];
        if len(d) < SHORTEST_TANGENT {
            return None;
        }
        if antiparallel(dir, d, DIRECTION_TOLERANCE) {
            against += 1;
            middle_against |= k == 1;
        } else {
            if k == 0 && !parallel(dir, d, DIRECTION_TOLERANCE) {
                return None;
            }
            if d[1] * dir[1] + d[0] * dir[0] + d[2] * dir[2] < 0.0 {
                against += 1;
                middle_against |= k == 1;
            }
        }
    }
    if 1 < against {
        // Reversed when the middle runs against it, or else unless the spline at three
        // tenths of its range is found not to run against it.
        let reverse = middle_against || {
            let t = (t1 - t0) * 0.3 + t0;
            match c.evaluate(t, 1, 0) {
                Some(ev) => {
                    let dir = candidate.point_perp(ev.point, None)?.tangent;
                    antiparallel(dir, ev.derivs[0], DIRECTION_TOLERANCE)
                }
                None => true,
            }
        };
        if reverse {
            normal = [-normal[0], -normal[1], -normal[2]];
        }
    }
    let candidate = ellipse(centre, normal, major, ratio);
    if !fits(&candidate, c, t0, t1, RESABS) {
        return None;
    }
    let start = conic_param(centre, normal, major, ratio, pts[0])?;
    let end = if closed {
        // A closing spline shorter than half the ellipse is not taken for it.
        let length = c.length(t0, t1)?;
        let whole = candidate.length(-std::f64::consts::PI, std::f64::consts::PI)?;
        if length.abs() + length.abs() < whole {
            return None;
        }
        start + std::f64::consts::TAU
    } else {
        let e = conic_param(centre, normal, major, ratio, pts[2])?;
        if e <= start {
            e + std::f64::consts::TAU
        } else {
            e
        }
    };
    Some(Simplified::Conic {
        centre,
        normal,
        major,
        ratio,
        start,
        end,
        closed,
    })
}

/// Whether the modeler accepts B-spline data of `degree`, `ncp` control points, `knots` and
/// `weights` when it builds a curve from it. A spline it refuses never becomes an edge, so
/// the export leaves it out. The degree must lie in 1..=25; every weight must be finite and
/// at least `1e-11`; the knots must be finite and nondecreasing, with knots closer than
/// `1e-10` counted as one; an interior knot may repeat at most `degree` times, and an end
/// knot `degree + 1` times. The knot vector holds `degree + ncp + 1` knots, or
/// `degree + ncp - 1` without its outer pair, in which form no knot may repeat more than
/// `degree` times.
pub(crate) fn legal_curve_data(
    degree: usize,
    ncp: usize,
    knots: &[f64],
    weights: Option<&[f64]>,
) -> bool {
    let n = knots.len();
    let strict = if n == degree + ncp + 1 {
        false
    } else if degree + ncp >= 1 && n == degree + ncp - 1 {
        true
    } else {
        return false;
    };
    if degree == 0 || 25 < degree {
        return false;
    }
    if let Some(w) = weights
        && w.iter().take(ncp).any(|&w| !w.is_finite() || w < 1e-11)
    {
        return false;
    }
    legal_knots(degree, knots, strict)
}

/// The modeler's knot test for [`legal_curve_data`].
fn legal_knots(degree: usize, knots: &[f64], strict: bool) -> bool {
    let n = knots.len();
    if n != 0 && !knots[0].is_finite() {
        return false;
    }
    let mut legal = true;
    let mut repeats = 1;
    for i in 1..n {
        let k = knots[i];
        if !k.is_finite() || k < knots[i - 1] {
            return false;
        }
        if legal {
            if 1e-10 <= k - knots[i - 1] {
                repeats = 1;
            } else {
                repeats += 1;
                if degree < repeats
                    && (strict || degree + 1 < repeats || (i != degree && i != n - 1))
                {
                    legal = false;
                }
            }
        }
    }
    legal
}

/// The spline `nc`'s end points as the modeler evaluates them: its edge's vertices, at
/// the ends `t0..t1` of the edge's range.
pub(crate) fn spline_ends(nc: &NurbsCurve3, (t0, t1): (f64, f64)) -> Option<(V, V)> {
    let c = kernel_spline(nc);
    Some((c.eval_position(t0)?, c.eval_position(t1)?))
}

/// What the modeler makes of the spline `nc` on its edge's range `t0..t1`: a line, a
/// circle, or `None` for a spline it leaves alone.
pub(crate) fn simplify(nc: &NurbsCurve3, (t0, t1): (f64, f64)) -> Option<Simplified> {
    let c = kernel_spline(nc);
    let s = c.eval_position(t0)?;
    let step = (t1 - t0) / 10.0;
    let mut closed = false;
    for i in 0..END_TRIES {
        let te = t1 - f64::from(i) * step;
        let e = c.eval_position(te)?;
        if same(s, e, RESABS) {
            closed = true;
            continue;
        }
        let direction = normalise(sub(e, s));
        let line = KernelCurve::Straight {
            root: Point3::new(s[0], s[1], s[2]),
            direction: Vector3::new(direction[0], direction[1], direction[2]),
            scale: 1.0,
            subset: Interval::unbounded(),
        };
        if fits(&line, &c, t0, t1, RESABS) {
            return Some(Simplified::Line {
                root: s,
                direction,
                start: line.param_of(s)?,
                end: line.param_of(e)?,
                far: e,
                closed,
            });
        }
        let (m, tm) = middle(&c, 4, s, t0, e, te)?;
        if let Some((centre, normal, _)) = circle_through(s, m, e) {
            let major = sub(e, centre);
            if len(major) <= MAX_RADIUS {
                let fit = conic_fit(&c, [s, m, e], centre, normal, major, 1.0, t0, t1, closed);
                if fit.is_some() {
                    return fit;
                }
            }
        }
        // The ellipse through the start, the end, the middle and a point found the same
        // way between each end and the middle.
        let (q1, _) = middle(&c, 4, s, t0, m, tm)?;
        let (q3, _) = middle(&c, 4, m, tm, e, te)?;
        let el = ellipse_5_pos(&[s, q1, m, q3, e])?;
        if MAX_RADIUS < len(el.major) || el.ratio < SMALLEST_RATIO {
            return None;
        }
        return conic_fit(
            &c,
            [s, m, e],
            el.centre,
            el.normal,
            el.major,
            el.ratio,
            t0,
            t1,
            closed,
        );
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;

    fn p(x: f64, y: f64) -> Point3 {
        Point3::new(x, y, 0.0)
    }

    #[test]
    fn the_middle_halves_towards_the_start_when_the_trial_point_is_the_end() {
        // The second half of this polyline stands still at its end, so the first trial
        // point (t = 0.5) coincides with the end and the next one is halfway back to the
        // start.
        let nc = NurbsCurve3::create_non_rational(
            &[p(0.0, 0.0), p(1.0, 0.0), p(1.0, 0.0)],
            1,
            &[0.0, 0.0, 0.5, 1.0, 1.0],
            false,
        )
        .unwrap();
        let c = kernel_spline(&nc);
        let got = middle(&c, 4, [0.0; 3], 0.0, [1.0, 0.0, 0.0], 1.0);
        assert_eq!(got, Some(([0.5, 0.0, 0.0], 0.25)));
    }

    #[test]
    fn a_closing_spline_shorter_than_half_its_circle_is_not_taken_for_it() {
        // A sixty-degree arc of the unit circle traced out and straight back: it lies on
        // the circle and closes on itself, but covers a third of a turn in all.
        let half = std::f64::consts::FRAC_PI_6;
        let (s, c) = (half.tan(), half.cos());
        let nc = NurbsCurve3::create_rational(
            &[p(1.0, 0.0), p(1.0, s), p(0.5, c), p(1.0, s), p(1.0, 0.0)],
            2,
            &[0.0, 0.0, 0.0, 0.4, 0.4, 1.0, 1.0, 1.0],
            &[1.0, c, 1.0, c, 1.0],
            false,
        )
        .unwrap();
        let curve = kernel_spline(&nc);
        let mid = curve.eval_position(0.5).unwrap();
        let start = [1.0, 0.0, 0.0];
        let got = conic_fit(
            &curve,
            [start, mid, start],
            [0.0; 3],
            [0.0, 0.0, 1.0],
            [1.0, 0.0, 0.0],
            1.0,
            0.0,
            1.0,
            true,
        );
        assert!(got.is_none());
    }
}
