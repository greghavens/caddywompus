//! Spline curve evaluation in the kernel's exact form.
//!
//! This is the kernel's own curve evaluator, the one its intersection routines call. It is not
//! the API's curve evaluator, which belongs to the geometry library and works in power basis.
//! Unlike surfaces, the kernel evaluates curves by de Boor's algorithm on the weighted points
//! `(w·x, w·y, w·z, w)`:
//!
//! 1. **Span choice** as for surfaces: the span facing the middle of the range, moved within
//!    `1e-10` of its near end.
//! 2. **Orientation.** When `t` is nearer the span's end (`t1 − t < t − t0`) the window is read
//!    backwards: `K[k] = T[i+1−k]`, `P[j] = Pw[i−j]`; otherwise `K[k] = T[i+k]`,
//!    `P[j] = Pw[i−p+j]`.
//! 3. **De Boor.** For `r = p … 1` and `j = 0 … r−1`:
//!    `α = (t − K[j+1−r]) / (K[j+1] − K[j+1−r])` (1 when the denominator is within `1e-11`),
//!    `P[j] = α·P[j+1] + (1 − α)·P[j]`.
//! 4. **Derivatives.** For `q = 1 … m` and `k = m … q`:
//!    `P[k] = (P[k] − P[k−1])·((p − q + 1) / (K[k−q+1] − t))` (0 within `1e-11`).
//! 5. **Rational curves:** `S[0] = A[0]·(1/w0)`, then
//!    `S[k] = (A[k] − Σ_{i=1..k} (C(k, i)·w[i])·S[k−i])·(1/w0)`.

use cw_math::Point3;
use cw_nurbs::NurbsCurve;

use super::bbox::Bbox;
use super::curve_function::{minsd, vlen};
use super::cvec::{RESABS, RESMCH, RESNOR, normalise};
use super::interval::Interval;
use super::periodic::{MapSetting, map_into_range};
use super::spline_surface::{binomial, kernel_span, side_towards_middle};

/// The kernel's tolerance for a vanishing knot difference.
const KNOT_DIFFERENCE_TOLERANCE: f64 = 1e-11;

/// Evaluates a non-periodic curve at `t`: the point and derivatives up to `order`, in the
/// kernel's arithmetic, looking from the side facing the middle of the range. `None` for a
/// periodic curve.
pub fn evaluate(c: &NurbsCurve<Point3>, t: f64, order: usize) -> Option<Vec<[f64; 3]>> {
    evaluate_sided(c, t, order, 0)
}

/// As [`evaluate`], looking from above (`side` `1`), from below (`-1`) or, for `0`, from the
/// side facing the middle of the range.
pub fn evaluate_sided(
    c: &NurbsCurve<Point3>,
    t: f64,
    order: usize,
    side: i8,
) -> Option<Vec<[f64; 3]>> {
    if c.is_periodic() {
        return None;
    }
    Some(Bs3::from_nurbs(c).evaluate_sided(t, order, side))
}

/// [`evaluate`] for a spline of the kernel's form 2 (`periodic`) as well: its parameter is
/// taken into the range by whole periods first, as [`Bs3::evaluate_sided`] does it.
pub(super) fn eval_form(
    c: &NurbsCurve<Point3>,
    t: f64,
    order: usize,
    periodic: bool,
    side: i8,
) -> Option<Vec<[f64; 3]>> {
    if !periodic {
        return evaluate_sided(c, t, order, side);
    }
    if c.is_periodic() {
        return None;
    }
    let mut b = Bs3::from_nurbs(c);
    b.periodic = true;
    Some(b.evaluate_sided(t, order, side))
}

/// The parameter at which the kernel evaluates a periodic spline over `[a, b]` asked for at
/// `t` from `side`: first taken by whole periods into the range moved `1e-10` up (looking
/// from below) or down (looking from above), only when outside it and open at its upper end;
/// then, still outside `[a, b]`, wrapped as `a + r` (or `b + r` for a negative remainder `r`
/// of `t − a` by the period), the end itself when `t` was at or past `b` and the result lies
/// within `1e-11` of a period above `a`.
#[allow(clippy::neg_cmp_op_on_partial_ord)] // The kernel's NaN outcome.
fn periodic_parameter(a: f64, b: f64, t: f64, side: i8) -> f64 {
    let per = b - a;
    let (mut lo, mut hi) = (a, b);
    if side < 0 {
        lo += 1e-10;
        hi += 1e-10;
    } else if side > 0 {
        lo -= 1e-10;
        hi -= 1e-10;
    }
    let mut t = t;
    let _ = super::periodic::map_into_range(
        lo,
        hi,
        &mut t,
        per,
        super::periodic::MapSetting::OutsideHiOpen,
    );
    if !(t < a) && b >= t {
        return t;
    }
    let r = (t - a) % per;
    let mut x = if 0.0 > r { b + r } else { a + r };
    if !(t < b) && per * 1e-11 >= x - a {
        x = b;
    }
    x
}

/// How the Newton search for the foot of a perpendicular ended.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum PerpNewton {
    /// The search met its tolerance, or a clamped step stayed where it was, at this parameter.
    Done(f64),
    /// Twenty steps did not settle; this is where the last one ended.
    Exhausted(f64),
}

/// The kernel's Newton search for the parameter of the foot of the perpendicular from `pos`
/// to the non-periodic curve `c`, starting at `guess`. `None` when the curve cannot be
/// evaluated.
///
/// Each step evaluates `P₀`, `P′` and `P″`, and stops when the distance along the unit
/// tangent, `g = t̂·(pos − P₀)`, is under `resabs/1000`. Otherwise, with `L = |P′|²` and
/// `P″` less its part along `P′`, the step is `(pos − P₀)·P′ / (L − (pos − P₀)·P″)`, the
/// divisor kept at least `L/10` in size with its sign. A step that turns back against the
/// previous one by more than half of it is replaced by minus half the previous step; else
/// if `|g|` grew, the previous step is undone and half of it taken, measured from the parameter before it.
/// A parameter past the end of the range is clamped to it, and the search ends at the base
/// of the step when that is already the end, unless the curve is periodic: stored that way,
/// or `periodic` (the kernel's form 2 on a clamped spline).
pub(crate) fn perp_newton(
    c: &NurbsCurve<Point3>,
    pos: [f64; 3],
    guess: f64,
    periodic: bool,
) -> Option<PerpNewton> {
    let k = c.knots();
    let p = c.degree();
    let (lo, hi) = (k[p], k[k.len() - p - 1]);
    let tol = RESABS * 1e-3;
    let mut g_prev: f64 = 1.0 / RESNOR;
    let mut prev: f64 = 0.0;
    let mut t = guess;
    for i in 0..20 {
        let e = eval_form(c, t, 2, periodic, 0)?;
        let (p0, d1, mut d2) = (e[0], e[1], e[2]);
        let (dx, dy, dz) = (pos[0] - p0[0], pos[1] - p0[1], pos[2] - p0[2]);
        let u = normalise(d1);
        let g = u[1] * dy + u[0] * dx + u[2] * dz;
        if tol > g.abs() {
            return Some(PerpNewton::Done(t));
        }
        let l = d1[1] * d1[1] + d1[0] * d1[0] + d1[2] * d1[2];
        let dd = d2[1] * d1[1] + d2[0] * d1[0] + d2[2] * d1[2];
        d2 = [
            d2[0] - (d1[0] * dd) / l,
            d2[1] - (d1[1] * dd) / l,
            d2[2] - (d1[2] * dd) / l,
        ];
        let s = dx * d2[0] + dy * d2[1] + dz * d2[2];
        let mut den = l - s;
        let m = l * 0.1;
        if m > den.abs() {
            den = if 0.0 > den { l * -0.1 } else { m };
        }
        let step = (dx * d1[0] + dy * d1[1] + dz * d1[2]) / den;
        // The base the step is taken from: the previous parameter, or the one before it
        // when the last step is undone.
        let (base, mut next) =
            if i != 0 && (0.0 > step) != (0.0 > prev) && step.abs() > prev.abs() * 0.5 {
                (t, prev * -0.5 + t)
            } else if g.abs() > g_prev.abs() {
                let b = t - prev;
                (b, prev * 0.5 + b)
            } else {
                (t, step + t)
            };
        if !(c.is_periodic() || periodic) {
            if lo > next {
                if base == lo {
                    return Some(PerpNewton::Done(base));
                }
                next = lo;
            } else if next > hi {
                if base == hi {
                    return Some(PerpNewton::Done(base));
                }
                next = hi;
            }
        }
        prev = next - base;
        t = next;
        g_prev = g;
    }
    Some(PerpNewton::Exhausted(t))
}

/// The kernel's parameter of the foot of the perpendicular from `pos` to the non-periodic
/// curve `c`, searched from `guess`. When the Newton search does not settle in twenty steps,
/// the kernel's minimiser looks for the least `|C(x) − pos|²` over the range, from its middle
/// with a step of a tenth of its length; its answer is taken when the distance along the
/// tangent there is under `resabs/1000`, else the Newton search's last parameter. `None` when
/// the curve cannot be evaluated. `periodic` as for [`perp_newton`].
pub(crate) fn perp_param(
    c: &NurbsCurve<Point3>,
    pos: [f64; 3],
    guess: f64,
    periodic: bool,
) -> Option<f64> {
    let t = match perp_newton(c, pos, guess, periodic)? {
        PerpNewton::Done(t) => return Some(t),
        PerpNewton::Exhausted(t) => t,
    };
    let k = c.knots();
    let p = c.degree();
    let (lo, hi) = (k[p], k[k.len() - p - 1]);
    let dist = |x: &[f64]| {
        eval_form(c, x[0], 0, periodic, 0).map_or(f64::NAN, |e| {
            let d = [e[0][0] - pos[0], e[0][1] - pos[1], e[0][2] - pos[2]];
            d[0] * d[0] + d[1] * d[1] + d[2] * d[2]
        })
    };
    let inside = |x: &[f64]| f64::from(u8::from(lo <= x[0] && hi >= x[0]));
    let mid = Interval::new(lo, hi).mid_pt();
    let len = hi - lo;
    let found = super::nmin::nmin(
        dist,
        inside,
        &[mid],
        &[len / 10.0],
        0.0,
        super::nmin::NminLimits::default(),
    );
    let tf = found.x[0];
    let e = eval_form(c, tf, 1, periodic, 0)?;
    let u = normalise(e[1]);
    let g = (pos[1] - e[0][1]) * u[1] + (pos[0] - e[0][0]) * u[0] + (pos[2] - e[0][2]) * u[2];
    Some(if RESABS * 1e-3 > g.abs() { tf } else { t })
}

/// The kernel's turning angle of a spline over `range`: the angles between successive legs of
/// the control polygon of the curve cut to `range`, summed. As the kernel walks it, the
/// first leg runs from the first control point to the second and each later leg from the
/// point the previous leg started after to the next point (so the second leg starts at the
/// first point).
pub fn turning_angle(curve: &super::curve::KernelCurve, range: &super::interval::Interval) -> f64 {
    let super::curve::KernelCurve::Spline { curve, .. } = curve else {
        return 0.0;
    };
    let Ok(cut) = curve.extract(range.lo, range.hi) else {
        return 0.0;
    };
    let pts: Vec<[f64; 3]> = cut
        .control_points()
        .iter()
        .map(|p| [p.x, p.y, p.z])
        .collect();
    polygon_angle(&pts)
}

/// The kernel's `bs3_curve_angle` over a control polygon: the angles between successive
/// legs, summed, the first leg from the first point to the second and each later leg from
/// the point the previous leg started after to the next point.
fn polygon_angle(pts: &[[f64; 3]]) -> f64 {
    if pts.len() < 2 {
        return 0.0;
    }
    let sub = |a: [f64; 3], b: [f64; 3]| [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
    let mut prev_dir = super::cvec::normalise(sub(pts[1], pts[0]));
    let mut prev = pts[0];
    let mut sum = 0.0;
    for &p in &pts[2..] {
        let d = super::cvec::normalise(sub(p, prev));
        let c = prev_dir[0] * d[0] + prev_dir[1] * d[1] + prev_dir[2] * d[2];
        sum += if c > 1.0 {
            0.0
        } else if -1.0 > c {
            std::f64::consts::PI
        } else {
            cw_math::libm::acos(c)
        };
        prev_dir = d;
        prev = p;
    }
    sum
}

/// The kernel's pull-back of a marching step to the first knot it passes (`CUR_pull_back_to_knot`).
/// `prev` is where the step starts and `*t` where it ends; `knots` are the spline's knots and
/// `reversed` whether the curve runs against them. For a periodic spline, `periodic` gives its
/// knot range and period, and the step is first moved by whole periods so that `prev` lies
/// in the range. Returns whether `*t` is at a knot afterwards: moved back onto the first knot
/// more than `1e-10` past `prev`, or already within `1e-10` of one.
pub fn pull_back_to_knot(
    reversed: bool,
    periodic: Option<(Interval, f64)>,
    prev: f64,
    t: &mut f64,
    knots: &[f64],
) -> bool {
    let r = RESNOR;
    let mut prev = prev;
    let mut shift = 0.0;
    if let Some((range, period)) = periodic {
        let range = if reversed { range.negated() } else { range };
        let _ = map_into_range(
            range.lo - prev,
            (range.hi - r) - prev,
            &mut shift,
            period,
            MapSetting::HiOpen,
        );
        prev += shift;
        *t += shift;
    }
    let n = knots.len();
    for i in 0..n {
        let k = if reversed {
            -knots[n - 1 - i]
        } else {
            knots[i]
        };
        if prev > k {
            continue;
        }
        let tv = *t;
        if k >= tv - r {
            let at = tv + r >= k;
            *t = tv - shift;
            return at;
        }
        if k > r + prev {
            *t = k - shift;
            return true;
        }
    }
    *t -= shift;
    false
}

/// The kernel's box of a spline curve: the box of its control points as the kernel stores
/// them, unweighted (`Pw·(1/w)`, as the evaluator reads them), grown by `tol` on every side.
///
/// The control points are folded in order: the first one is the box, and each later one
/// moves a side only when it is strictly beyond it (`lo = lo < p ? lo : p`,
/// `hi = hi > p ? hi : p`). The weights play no part: the kernel only looks at them, and
/// splits the curve where one is not positive, for curves it stores weighted, which a
/// converted curve is not.
pub fn control_box(c: &NurbsCurve<Point3>, tol: f64) -> Bbox {
    let rational = c.is_rational();
    let pts: Vec<[f64; 3]> = c
        .homogeneous_points()
        .iter()
        .map(|q| {
            if rational {
                let inv = 1.0 / q[3];
                [q[0] * inv, q[1] * inv, q[2] * inv]
            } else {
                [q[0], q[1], q[2]]
            }
        })
        .collect();
    points_box(&pts, tol)
}

/// The box of stored control points, folded as [`control_box`] describes, grown by `tol`.
fn points_box(pts: &[[f64; 3]], tol: f64) -> Bbox {
    let mut lo = [0.0; 3];
    let mut hi = [0.0; 3];
    for (k, &p) in pts.iter().enumerate() {
        if k == 0 {
            lo = p;
            hi = p;
            continue;
        }
        for i in 0..3 {
            lo[i] = if lo[i] < p[i] { lo[i] } else { p[i] };
            hi[i] = if hi[i] > p[i] { hi[i] } else { p[i] };
        }
    }
    Bbox::from_points(
        [lo[0] - tol, lo[1] - tol, lo[2] - tol],
        [hi[0] + tol, hi[1] + tol, hi[2] + tol],
    )
}

/// The kernel's tangent cone of a spline piece: its axis and half-angle, and whether every
/// control point lies together (`degenerate`).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PieceCone {
    /// The axis.
    pub axis: [f64; 3],
    /// The half-angle.
    pub angle: f64,
    /// Whether all the control points coincide.
    pub degenerate: bool,
}

/// A spline curve as the kernel holds it: unweighted control points with their weights
/// beside them (none for a polynomial curve), its knots and its degree.
#[derive(Clone, Debug, PartialEq)]
pub struct Bs3 {
    /// The degree.
    pub degree: usize,
    /// The knots.
    pub knots: Vec<f64>,
    /// The control points, unweighted.
    pub points: Vec<[f64; 3]>,
    /// The weights, for a rational curve.
    pub weights: Option<Vec<f64>>,
    /// Whether the curve has the kernel's form 2 (periodic) over
    /// `[knots[degree], knots[points.len()]]`, whatever its knots: evaluation takes the
    /// parameter into that range by whole periods, and lengths count whole periods.
    pub periodic: bool,
}

impl Bs3 {
    /// The kernel's box of the spline (`bs3_curve_box`): its stored control points,
    /// unweighted, grown by `tol` (see [`control_box`]).
    pub fn control_box(&self, tol: f64) -> Bbox {
        points_box(&self.points, tol)
    }

    /// The kernel's tangent cone of the spline (`bs3_curve_tangent_cone`), from its stored
    /// control polygon. A periodic spline gets the X axis and half-angle π.
    ///
    /// Otherwise the start direction is the unit vector from the first control point to the
    /// first one apart from it (`i` its index), and the end direction the unit vector to the
    /// last point from the last one apart from it (`j`). With every point together the cone is
    /// degenerate: the X axis, half-angle 0. The axis is the unit vector of the sum of the
    /// two directions; where that vanishes, the X axis with half-angle π. The half-angle is π
    /// when the chord from the first point to the last, or the start direction, does not point
    /// strictly along the axis; else the arc cosine of the least cosine with the axis among
    /// the start direction and, unless `lower` asks only for that or the start direction runs
    /// to the last point, the legs from point `i` up to point `j` — any leg not strictly along
    /// the axis giving π.
    pub fn tangent_cone(&self, lower: bool) -> PieceCone {
        const X: [f64; 3] = [1.0, 0.0, 0.0];
        let pi = std::f64::consts::PI;
        let degenerate = PieceCone {
            axis: X,
            angle: 0.0,
            degenerate: true,
        };
        let wide = |axis| PieceCone {
            axis,
            angle: pi,
            degenerate: false,
        };
        if self.periodic {
            return wide(X);
        }
        let p = &self.points;
        let n = p.len();
        if n < 2 {
            return degenerate;
        }
        let sub = |a: [f64; 3], b: [f64; 3]| [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
        let mut i = 1;
        let start = loop {
            let u = normalise(sub(p[i], p[0]));
            if u != [0.0; 3] {
                break u;
            }
            if i == n - 1 {
                return degenerate;
            }
            i += 1;
        };
        let last = p[n - 1];
        let mut j = n - 2;
        let end = loop {
            let u = normalise(sub(last, p[j]));
            if u != [0.0; 3] {
                break u;
            }
            if j == 0 {
                return degenerate;
            }
            j -= 1;
        };
        let a = normalise([end[0] + start[0], end[1] + start[1], end[2] + start[2]]);
        if super::cvec::is_zero(a, 0.0) {
            return wide(X);
        }
        let d = sub(last, p[0]);
        let chord = (d[1] * a[1] + d[0] * a[0]) + d[2] * a[2];
        if 0.0 >= chord {
            return wide(a);
        }
        let first = (a[1] * start[1] + a[0] * start[0]) + a[2] * start[2];
        if 0.0 >= first {
            return wide(a);
        }
        let mut m = minsd(first, 1.0);
        if !lower && i != n - 1 {
            let mut prev = p[i];
            for &q in p.iter().take(j + 1).skip(i + 1) {
                let u = normalise(sub(q, prev));
                let c = (u[0] * a[0] + u[1] * a[1]) + u[2] * a[2];
                if 0.0 >= c {
                    return wide(a);
                }
                m = minsd(c, m);
                prev = q;
            }
        }
        let angle = if m > 1.0 {
            0.0
        } else if -1.0 > m {
            pi
        } else {
            cw_math::libm::acos(m)
        };
        PieceCone {
            axis: a,
            angle,
            degenerate: false,
        }
    }

    /// The kernel's first guess at the parameter of the spline point nearest `x`
    /// (`bs3_curve_estimate_param`), from the control polygon.
    ///
    /// Each control point stands for its Greville parameter (the mean of the `p` knots
    /// `U[j+1..=j+p]`), summed from the top down: the kernel starts at the control point's own
    /// knot record, which carries `U[j+p]`, and walks back through the earlier records. A
    /// control point within the absolute resolution of `x` (the kernel's test for a 3D spline;
    /// 2D splines use a normal-resolution test instead) gives its parameter at once. Otherwise
    /// the nearest of the control points and of
    /// the legs whose foot of the perpendicular from `x` falls within them (legs shorter than
    /// the machine resolution skipped) wins, a point winning ties against a leg; a leg's
    /// parameter is interpolated between its ends' by where the foot falls.
    #[allow(clippy::neg_cmp_op_on_partial_ord)] // The kernel's NaN outcome.
    pub fn estimate_param(&self, x: [f64; 3]) -> f64 {
        let p = self.degree;
        let u = &self.knots;
        let g = |j: usize| {
            let mut s = u[j + p];
            for k in 1..p {
                s += u[j + p - k];
            }
            s / p as f64
        };
        let pts = &self.points;
        let sub = |a: [f64; 3], b: [f64; 3]| [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
        let tol2 = RESABS * RESABS;
        let mut best = super::cvec::len_sq(sub(x, pts[0]));
        if tol2 > best {
            return g(0);
        }
        let (mut node, mut on_node, mut along, mut leg) = (0, true, 0.0, 0.0);
        for q in 1..pts.len() {
            let v = sub(x, pts[q]);
            let vp = sub(x, pts[q - 1]);
            let dq = super::cvec::len_sq(v);
            if tol2 > dq {
                return g(q);
            }
            let e = sub(pts[q - 1], pts[q]);
            let l2 = super::cvec::len_sq(e);
            if RESMCH * RESMCH > l2 {
                continue;
            }
            let c = [
                v[2] * vp[1] - v[1] * vp[2],
                v[0] * vp[2] - v[2] * vp[0],
                v[1] * vp[0] - v[0] * vp[1],
            ];
            let cr = super::cvec::len_sq(c) / l2;
            let a = (e[1] * v[1] + e[0] * v[0]) + e[2] * v[2];
            if best > cr && l2 > 0.0 {
                let b = (e[1] * vp[1] + e[0] * vp[0]) + e[2] * vp[2];
                if !(0.0 < b) && !b.is_nan() && a >= 0.0 {
                    best = cr;
                    node = q;
                    along = a;
                    leg = l2;
                    on_node = false;
                }
            }
            if best > dq {
                best = dq;
                node = q;
                on_node = true;
            }
        }
        if on_node || !(leg > RESMCH) {
            return g(node);
        }
        let f = along / leg;
        if 0.0 >= f {
            return g(node);
        }
        if f >= 1.0 {
            return g(node - 1);
        }
        let near = g(node) * (1.0 - f);
        g(node - 1) * f + near
    }

    /// The kernel's turning angle of the spline (`bs3_curve_angle`), from its control
    /// polygon as stored (unweighted).
    pub fn angle(&self) -> f64 {
        polygon_angle(&self.points)
    }

    /// The kernel's copy of a curve: each control point taken back from its weighted form as
    /// `Pw·(1/w)`.
    pub fn from_nurbs(c: &NurbsCurve<Point3>) -> Self {
        let rational = c.is_rational();
        let hw = c.homogeneous_points();
        let points = hw
            .iter()
            .map(|q| {
                if rational {
                    let inv = 1.0 / q[3];
                    [q[0] * inv, q[1] * inv, q[2] * inv]
                } else {
                    [q[0], q[1], q[2]]
                }
            })
            .collect();
        Self {
            degree: c.degree(),
            knots: c.knots().to_vec(),
            points,
            weights: rational.then(|| hw.iter().map(|q| q[3]).collect()),
            periodic: false,
        }
    }

    /// The point and derivatives up to `order` at `t`, as [`evaluate_sided`] works them out.
    pub fn evaluate_sided(&self, t: f64, order: usize, side: i8) -> Vec<[f64; 3]> {
        let p = self.degree;
        let n = self.points.len();
        let kn = &self.knots[..];
        let side = if side == 0 {
            side_towards_middle(t, kn[p], kn[n])
        } else {
            side
        };
        let t = if self.periodic {
            periodic_parameter(kn[p], kn[n], t, side)
        } else {
            t
        };
        let i = kernel_span(kn, p, n, t, side);
        self.evaluate_in_span(i, t, order)
    }

    /// The point and derivatives up to `order` at `t` on the span `[knots[i], knots[i + 1]]`,
    /// whichever span `t` lies in: steps 2 to 5 of the module's evaluation, with the span
    /// given rather than chosen.
    pub(crate) fn evaluate_in_span(&self, i: usize, t: f64, order: usize) -> Vec<[f64; 3]> {
        let p = self.degree;
        let kn = &self.knots[..];
        let rational = self.weights.is_some();
        let (t0, t1) = (kn[i], kn[i + 1]);
        let backwards = t1 - t < t - t0;
        // K[k] for k in 1−p ..= p, stored at k + p.
        let kk = |k: isize| -> f64 {
            let idx = if backwards {
                i as isize + 1 - k
            } else {
                i as isize + k
            };
            kn[idx as usize]
        };
        let mut pts: Vec<[f64; 4]> = (0..=p)
            .map(|j| {
                let idx = if backwards { i - j } else { i - p + j };
                let x = self.points[idx];
                match &self.weights {
                    // Stored unweighted, weighted as `w·x`.
                    Some(ws) => {
                        let w = ws[idx];
                        [w * x[0], w * x[1], w * x[2], w]
                    }
                    None => [x[0], x[1], x[2], 1.0],
                }
            })
            .collect();
        for r in (1..=p).rev() {
            for j in 0..r {
                let a = kk(j as isize + 1 - r as isize);
                let b = kk(j as isize + 1);
                let den = b - a;
                let al = if den.abs() <= KNOT_DIFFERENCE_TOLERANCE {
                    1.0
                } else {
                    (t - a) / den
                };
                let be = 1.0 - al;
                for c in 0..4 {
                    pts[j][c] = al * pts[j + 1][c] + be * pts[j][c];
                }
            }
        }
        let m = order.min(p);
        for q in 1..=m {
            for k in (q..=m).rev() {
                let dk = kk(k as isize - q as isize + 1) - t;
                let f = if dk.abs() <= KNOT_DIFFERENCE_TOLERANCE {
                    0.0
                } else {
                    (p - q + 1) as f64 / dk
                };
                for c in 0..4 {
                    pts[k][c] = (pts[k][c] - pts[k - 1][c]) * f;
                }
            }
        }
        if rational {
            let inv_w = 1.0 / pts[0][3];
            for x in pts[0].iter_mut().take(3) {
                *x *= inv_w;
            }
            for k in 1..=m {
                let mut acc = pts[k];
                for ii in 1..=k {
                    let f = binomial(k, ii) * pts[ii][3];
                    let sv = pts[k - ii];
                    for c in 0..3 {
                        acc[c] -= f * sv[c];
                    }
                }
                for x in acc.iter_mut().take(3) {
                    *x *= inv_w;
                }
                pts[k] = acc;
            }
        }
        (0..=order)
            .map(|a| {
                if a > m {
                    [0.0; 3]
                } else {
                    [pts[a][0], pts[a][1], pts[a][2]]
                }
            })
            .collect()
    }

    /// Inserts the knot `t` until it has multiplicity `mult` (at most one more than the
    /// degree), as the kernel's knot insertion does. Returns how many times it was inserted
    /// and the knot it went in as.
    ///
    /// - Nothing is inserted within `tol` of the first or last knot.
    /// - `t` moves onto a knot within `tol` of it: the one below when it is no further than
    ///   the one above, otherwise the one above. That knot's multiplicity `s` counts towards
    ///   `mult`.
    /// - Insertion `j = 1 … min(mult − s, p − s)` blends, for `i = 0 … p − j − s`,
    ///   `α = (t − U[k−p+j+i]) / (U[k+1+i] − U[k−p+j+i])` and `R[i] = α·R[i+1] + (1 − α)·R[i]`
    ///   (`k` the last knot not above `t`, `R` the points from `P[k−p]` on). For a rational
    ///   curve the weight goes first, `w = (1 − α)·w[i] + α·w[i+1]`, and the point uses
    ///   `α' = (α·w[i+1]) / w`.
    /// - Reaching multiplicity `p + 1` duplicates the point the curve passes through at `t`.
    #[allow(clippy::neg_cmp_op_on_partial_ord, clippy::needless_range_loop)] // The kernel's NaN outcome; parallel arrays.
    pub fn insert_knot(&mut self, t: f64, mult: usize, tol: f64) -> (usize, f64) {
        let n = self.knots.len();
        let (first, last) = (self.knots[0], self.knots[n - 1]);
        if tol > t - first || tol > last - t {
            return (0, t);
        }
        let p = self.degree;
        let mut k = 0;
        while k + 1 < n && self.knots[k + 1] <= t {
            k += 1;
        }
        let mut t = t;
        let below = t - self.knots[k];
        let mut s = 0;
        if tol > below && !(self.knots[k + 1] - t < below) {
            t = self.knots[k];
            s = self.knots[..=k]
                .iter()
                .rev()
                .take_while(|&&u| u == t)
                .count();
        } else if tol > self.knots[k + 1] - t {
            t = self.knots[k + 1];
            s = self.knots[k + 1..].iter().take_while(|&&u| u == t).count();
            k += s;
        }
        if mult <= s {
            return (0, t);
        }
        let count = mult - s;
        let blend = count.min(p.saturating_sub(s));
        let u = self.knots.clone();
        let np = self.points.len();
        let mut q: Vec<[f64; 3]> = Vec::with_capacity(np + count);
        let mut qw: Vec<f64> = Vec::with_capacity(np + count);
        let w = self.weights.clone();
        let wt = |i: usize| w.as_ref().map_or(1.0, |w| w[i]);
        for i in 0..=k - p {
            q.push(self.points[i]);
            qw.push(wt(i));
        }
        let mut r: Vec<[f64; 3]> = (0..=p - s).map(|i| self.points[k - p + i]).collect();
        let mut rw: Vec<f64> = (0..=p - s).map(|i| wt(k - p + i)).collect();
        // Points worked out by the blends, by their final index.
        let mut fixed: Vec<Option<([f64; 3], f64)>> = vec![None; np + count];
        for j in 1..=blend {
            let l = k - p + j;
            for i in 0..=p - j - s {
                let lo = u[l + i];
                let mut a = (t - lo) / (u[i + k + 1] - lo);
                if w.is_some() {
                    let nw = (1.0 - a) * rw[i] + a * rw[i + 1];
                    a = (a * rw[i + 1]) / nw;
                    rw[i] = nw;
                }
                let b = 1.0 - a;
                for c in 0..3 {
                    r[i][c] = a * r[i + 1][c] + b * r[i][c];
                }
            }
            fixed[l] = Some((r[0], rw[0]));
            fixed[k + blend - j - s] = Some((r[p - j - s], rw[p - j - s]));
        }
        let l = k - p + blend;
        for i in l + 1..k - s {
            fixed[i] = Some((r[i - l], rw[i - l]));
        }
        for f in fixed.iter().take(k + blend - s).skip(k - p + 1) {
            let (pt, wv) = f.expect("every point between the kept ones is blended");
            q.push(pt);
            qw.push(wv);
        }
        // Point `i` of the curve becomes point `i + blend`; when nothing is blended at a knot
        // of multiplicity `p`, the first of these is the last point already kept.
        for i in k - s..np {
            if i + blend < q.len() {
                continue;
            }
            q.push(self.points[i]);
            qw.push(wt(i));
        }
        let mut knots = u[..=k].to_vec();
        knots.extend(std::iter::repeat_n(t, blend));
        knots.extend_from_slice(&u[k + 1..]);
        if count > blend {
            // Multiplicity p + 1: the curve point at `t` is doubled.
            let at = k - s;
            q.insert(at + 1, q[at]);
            qw.insert(at + 1, qw[at]);
            knots.insert(k + 1, t);
        }
        self.points = q;
        if self.weights.is_some() {
            self.weights = Some(qw);
        }
        self.knots = knots;
        (count, t)
    }

    /// The kernel's split of the curve at `t` as its spans ask for it (no point to meet
    /// there, and the curve's ends not to be kept clear of): the piece below and the piece
    /// above.
    ///
    /// - `t` before the first knot, or after the last, leaves the whole curve on one side.
    /// - So does `t` closer than `tol_t` to an end whose point the curve point at `t` lies
    ///   on (within the absolute resolution), where `tol_t` is a tenth of the range, or
    ///   `2·resabs/|P'(t)|` when that is smaller and `|P'(t)|` exceeds the angular resolution.
    /// - Otherwise the curve is cut by [`Bs3::split`] with the knot tolerance
    ///   `resabs/|P'(t)|` (`P'` looked at from above) — cut to the smaller of half the
    ///   distances to the ends when it exceeds `0.001`, and never below `1e-10`; `1e-10`
    ///   when `|P'(t)|` is not above the absolute resolution.
    #[allow(clippy::neg_cmp_op_on_partial_ord)] // The kernel's NaN outcome.
    pub fn kernel_split(self, t: f64) -> (Option<Self>, Option<Self>) {
        let (lo, hi, _) = self.kernel_split_free(t, None);
        (lo, hi)
    }

    /// [`Bs3::kernel_split`] for a piece that must meet `end = (point, unit tangent)` at the
    /// cut, as the span code asks for a single-span piece: each piece's control point at the
    /// cut becomes `point`, and, above degree 1, the control point next to it moves onto the
    /// tangent line at its old distance `d` from the replaced end — `point − d·T` below the
    /// cut, `d·T + point` above it.
    #[allow(clippy::neg_cmp_op_on_partial_ord)] // The kernel's NaN outcome.
    pub fn kernel_split_meeting(
        self,
        t: f64,
        end: Option<([f64; 3], [f64; 3])>,
    ) -> (Option<Self>, Option<Self>) {
        let degree = self.degree;
        let (lo, hi, pos) = self.kernel_split_free(t, end.map(|e| e.0));
        let (Some((_, tan)), Some(pos)) = (end, pos) else {
            return (lo, hi);
        };
        // One flag for both pieces: a removal on either side stops the tangent move on both.
        let mut tangent = degree > 1;
        let lo = lo.map(|mut c| {
            let n = c.points.len();
            let old = c.points[n - 1];
            c.points[n - 1] = pos;
            while c.points.len() > c.degree + 1 && c.end_point_removable(pos) {
                let m = c.points.len();
                c.points.remove(m - 2);
                if let Some(w) = c.weights.as_mut() {
                    w.remove(m - 2);
                }
                c.knots.remove(m - 1);
                tangent = false;
            }
            let n = c.points.len();
            if tangent && n > 1 {
                let q = c.points[n - 2];
                let d = vlen([q[0] - old[0], q[1] - old[1], q[2] - old[2]]);
                c.points[n - 2] = [
                    pos[0] - tan[0] * d,
                    pos[1] - tan[1] * d,
                    pos[2] - tan[2] * d,
                ];
            }
            c
        });
        let hi = hi.map(|mut c| {
            let old = c.points[0];
            c.points[0] = pos;
            while c.points.len() > c.degree + 1 && c.start_point_removable(pos) {
                c.points.remove(1);
                if let Some(w) = c.weights.as_mut() {
                    w.remove(1);
                }
                c.knots.remove(c.degree + 1);
                tangent = false;
            }
            if tangent && c.points.len() > 1 {
                let q = c.points[1];
                let d = vlen([q[0] - old[0], q[1] - old[1], q[2] - old[2]]);
                c.points[1] = [
                    d * tan[0] + pos[0],
                    d * tan[1] + pos[1],
                    d * tan[2] + pos[2],
                ];
            }
            c
        });
        (lo, hi)
    }

    /// Whether the kernel drops the control point before the end of a piece whose end has
    /// been set to `pos`, with the last interior knot: that point lies within
    /// `resabs/degree` of `pos`, the last interior knot within `0.001` of the end knot, and
    /// the deviation the removal causes, as the kernel accumulates it over the `degree`
    /// control points before, below the absolute resolution.
    #[allow(clippy::neg_cmp_op_on_partial_ord)] // The kernel's NaN outcome.
    fn end_point_removable(&self, pos: [f64; 3]) -> bool {
        let p = self.degree;
        let nc = self.points.len();
        let u = &self.knots;
        let tol = RESABS / p as f64;
        let q = self.points[nc - 2];
        let d = [pos[0] - q[0], pos[1] - q[1], pos[2] - q[2]];
        for c in d {
            if !(tol >= c) || !(c >= -tol) {
                return false;
            }
        }
        if !(tol * tol >= (d[1] * d[1] + d[0] * d[0]) + d[2] * d[2]) {
            return false;
        }
        let end = u[nc + p - 1];
        if end - u[nc - 1] > 0.001 {
            return false;
        }
        // The kernel's removal test on node `k`, the last whose knot is not the end knot.
        let k = nc - 1 - p;
        let a = u[k + 1 + p];
        let span = u[k + p] - a;
        let mut prev = self.points[k - 1];
        let dir = {
            let n = self.points[k + 1];
            normalise([n[0] - prev[0], n[1] - prev[1], n[2] - prev[2]])
        };
        let mut worst = 0.0_f64;
        let mut acc = 0.0;
        for i in 1..=p {
            let cur = self.points[k + i];
            let w = [prev[0] - cur[0], prev[1] - cur[1], prev[2] - cur[2]];
            let dot = (w[1] * dir[1] + w[0] * dir[0]) + w[2] * dir[2];
            let r = [
                w[0] - dot * dir[0],
                w[1] - dot * dir[1],
                w[2] - dot * dir[2],
            ];
            let l = vlen(r);
            worst = if l > worst { l } else { worst };
            let dt = u[k + i - 1] - a;
            acc += if RESMCH > dt.abs() {
                worst
            } else {
                worst * span / dt
            };
            prev = cur;
        }
        RESABS > acc.abs()
    }

    /// The kernel's test for dropping the control point after the start of a piece whose
    /// start has been set to `pos`, with the first interior knot — the counterpart of
    /// [`Bs3::end_point_removable`], whose accumulation runs from the far side inwards.
    #[allow(clippy::neg_cmp_op_on_partial_ord)] // The kernel's NaN outcome.
    fn start_point_removable(&self, pos: [f64; 3]) -> bool {
        let p = self.degree;
        let u = &self.knots;
        let tol = RESABS / p as f64;
        let q = self.points[1];
        let d = [pos[0] - q[0], pos[1] - q[1], pos[2] - q[2]];
        for c in d {
            if !(tol >= c) || !(c >= -tol) {
                return false;
            }
        }
        if !(tol * tol >= (d[0] * d[0] + d[1] * d[1]) + d[2] * d[2]) {
            return false;
        }
        if u[p + 1] - u[p] > 0.001 {
            return false;
        }
        let a = u[p];
        let span = u[p + 1] - a;
        // The points from the far side in: P[p + 1], P[p], …, P[2], then P[0].
        let seq: Vec<[f64; 3]> = (0..p)
            .map(|i| self.points[p + 1 - i])
            .chain(std::iter::once(self.points[0]))
            .collect();
        let dir = normalise([
            seq[1][0] - seq[0][0],
            seq[1][1] - seq[0][1],
            seq[1][2] - seq[0][2],
        ]);
        let mut prev = seq[0];
        let mut worst = 0.0_f64;
        let mut acc = 0.0;
        for i in 1..=p {
            let cur = seq[i];
            let w = [prev[0] - cur[0], prev[1] - cur[1], prev[2] - cur[2]];
            let dot = (w[1] * dir[1] + w[0] * dir[0]) + w[2] * dir[2];
            let r = [
                w[0] - dot * dir[0],
                w[1] - dot * dir[1],
                w[2] - dot * dir[2],
            ];
            let l = vlen(r);
            worst = if l > worst { l } else { worst };
            let dt = u[2 + 2 * p - i] - a;
            acc += if RESMCH > dt.abs() {
                worst
            } else {
                worst * span / dt
            };
            prev = cur;
        }
        RESABS > acc.abs()
    }

    /// The cut itself, before any end point is imposed.
    #[allow(clippy::neg_cmp_op_on_partial_ord)] // The kernel's NaN outcome.
    fn kernel_split_free(
        self,
        t: f64,
        meet: Option<[f64; 3]>,
    ) -> (Option<Self>, Option<Self>, Option<[f64; 3]>) {
        let p = self.degree;
        let n = self.points.len();
        let (t0, t1) = (self.knots[p], self.knots[n]);
        let p0 = self.evaluate_sided(t0, 0, 0)[0];
        let p1 = self.evaluate_sided(t1, 0, 0)[0];
        let at = self.evaluate_sided(t, 1, 0);
        let (pt, dt) = (at[0], at[1]);
        let res = RESABS;
        let near = |q: [f64; 3]| {
            let d = [pt[0] - q[0], pt[1] - q[1], pt[2] - q[2]];
            for c in d {
                if !(c <= res) || !(-res <= c) {
                    return false;
                }
            }
            let sum = (d[0] * d[0] + d[1] * d[1]) + d[2] * d[2];
            res * res >= sum
        };
        let start_coin = near(p0);
        let end_coin = near(p1);
        let mut tol_t = (t1 - t0) / 10.0;
        let sp = vlen(dt);
        if sp > RESNOR {
            tol_t = minsd(tol_t, (res + res) / sp);
        }
        let at_start = start_coin && tol_t > (t - t0).abs();
        let at_end = end_coin && tol_t > (t - t1).abs();
        if t0 > t || at_start {
            return (None, Some(self), meet);
        }
        if t > t1 || at_end {
            return (Some(self), None, meet);
        }
        let d_above = self.evaluate_sided(t, 1, 1)[1];
        let sp = vlen(d_above);
        let tol = if sp > res {
            let mut q = res / sp;
            if q > 0.001 {
                let mut best = q;
                for c in [(t - t0) * 0.5, (t1 - t) * 0.5] {
                    if c < best {
                        best = c;
                    }
                }
                q = best;
            }
            if 1e-10 > q { 1e-10 } else { q }
        } else {
            1e-10
        };
        let meet = meet.map(|m| {
            if sp > res {
                self.snap_meeting_point(t, tol, m)
            } else {
                m
            }
        });
        let (lo, hi) = self.split(t, tol);
        (lo, hi, meet)
    }

    /// The kernel's move of a meeting point onto a knot near the cut: each distinct knot `k`
    /// (knots closer than the machine resolution to the last taken counting as one) closer to `t`
    /// than the current radius, starting from `radius`, whose curve point (looked at from
    /// below) lies within the absolute resolution of `meet`, becomes the meeting point and
    /// the new radius `|k − t|`; the walk stops past `t + radius`.
    #[allow(clippy::neg_cmp_op_on_partial_ord)] // The kernel's NaN outcome.
    fn snap_meeting_point(&self, t: f64, mut radius: f64, meet: [f64; 3]) -> [f64; 3] {
        if !(radius > RESMCH) {
            return meet;
        }
        let p = self.degree;
        let nodes = &self.knots[p..self.points.len() + p];
        let res = RESABS;
        let mut out = meet;
        let mut i = 0;
        while i < nodes.len() {
            let k = nodes[i];
            if radius > (k - t).abs() {
                let q = self.evaluate_sided(k, 1, -1)[0];
                let d = [q[0] - meet[0], q[1] - meet[1], q[2] - meet[2]];
                let inside = d.iter().all(|&c| !(res < c) && !(c < -res))
                    && !(res * res < (d[1] * d[1] + d[0] * d[0]) + d[2] * d[2]);
                if inside {
                    out = q;
                    radius = (k - t).abs();
                }
            }
            if k > t + radius {
                break;
            }
            let mut j = i + 1;
            while j < nodes.len() && RESMCH > (nodes[j] - k).abs() {
                j += 1;
            }
            i = j;
        }
        out
    }

    /// The curve's spans, between successive distinct knots of its parameter range, in
    /// order.
    pub fn spans(&self) -> Vec<Interval> {
        let p = self.degree;
        let range = &self.knots[p..self.knots.len() - p];
        let mut out = Vec::new();
        let mut lo = range[0];
        for &u in &range[1..] {
            if u != lo {
                out.push(Interval::new(lo, u));
                lo = u;
            }
        }
        out
    }

    /// Splits the curve at `t` as the kernel does, into the piece below and the piece above.
    ///
    /// - `t` no further than `tol` past the first knot: no piece below, the curve above.
    /// - `t` no further than `tol` short of the last knot: the curve below, nothing above.
    /// - Otherwise `t` is inserted until it has multiplicity `p + 1` (moving onto a knot
    ///   within `tol`) and the curve is cut there; if it already had that multiplicity
    ///   there is no piece below and nothing above.
    #[allow(clippy::neg_cmp_op_on_partial_ord)] // The kernel's NaN outcome.
    pub fn split(mut self, t: f64, tol: f64) -> (Option<Self>, Option<Self>) {
        let first = self.knots[0];
        let last = self.knots[self.knots.len() - 1];
        if !(first + tol < t) {
            return (None, Some(self));
        }
        if !(t < last - tol) {
            return (Some(self), None);
        }
        let p = self.degree;
        let (count, at) = self.insert_knot(t, p + 1, tol);
        if count == 0 {
            return (None, None);
        }
        let a = self
            .knots
            .iter()
            .position(|&u| u == at)
            .expect("the knot just inserted");
        let below = Self {
            degree: p,
            knots: self.knots[..=a + p].to_vec(),
            points: self.points[..a].to_vec(),
            weights: self.weights.as_ref().map(|w| w[..a].to_vec()),
            periodic: false,
        };
        let above = Self {
            degree: p,
            knots: self.knots[a..].to_vec(),
            points: self.points[a..].to_vec(),
            weights: self.weights.as_ref().map(|w| w[a..].to_vec()),
            periodic: false,
        };
        (Some(below), Some(above))
    }
}

#[cfg(test)]
mod tests {
    #[test]
    fn estimate_param_follows_the_control_polygon() {
        // A straight degree-1 spline through (0,0,0), (1,0,0), (3,0,0): Greville parameters
        // are the knots 0, 1, 3, and the estimate interpolates along the nearest leg.
        let c = super::Bs3 {
            degree: 1,
            knots: vec![0.0, 0.0, 1.0, 3.0, 3.0],
            points: vec![[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [3.0, 0.0, 0.0]],
            weights: None,
            periodic: false,
        };
        assert_eq!(c.estimate_param([1.0, 0.0, 0.0]), 1.0);
        assert_eq!(c.estimate_param([2.0, 0.5, 0.0]), 2.0);
        assert_eq!(c.estimate_param([0.5, -0.25, 0.0]), 0.5);
        assert_eq!(c.estimate_param([-1.0, 0.0, 0.0]), 0.0);
    }

    use super::*;

    fn net() -> Vec<Point3> {
        vec![
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(1.0, 2.0, 0.5),
            Point3::new(2.5, -1.0, 1.0),
            Point3::new(3.0, 0.3, -0.7),
            Point3::new(4.2, 1.1, 0.2),
            Point3::new(5.0, -0.4, 0.9),
        ]
    }

    /// Same curve values as the general evaluator, to rounding.
    fn agrees(c: &NurbsCurve<Point3>, ts: &[f64]) {
        for &t in ts {
            let k = evaluate(c, t, 2).unwrap();
            let g = c.eval_at(t, 2);
            for o in 0..3 {
                for a in 0..3 {
                    let tol = 1e-12 * (1.0 + g[o][a].abs());
                    assert!(
                        (k[o][a] - g[o][a]).abs() <= tol,
                        "order {o} at {t}: {k:?} vs {g:?}"
                    );
                }
            }
        }
    }

    /// The turning angle of a stored polygon: legs P1−P0, P2−P0, P3−P2, … with the angles
    /// between successive legs summed.
    #[test]
    fn turning_angle_of_the_stored_polygon() {
        let square = Bs3 {
            degree: 3,
            knots: vec![0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0],
            points: vec![[0.0; 3], [1.0, 0.0, 0.0], [1.0, 1.0, 0.0], [1.0, 2.0, 0.0]],
            weights: None,
            periodic: false,
        };
        let quarter = std::f64::consts::FRAC_PI_4;
        assert!((square.angle() - 2.0 * quarter).abs() < 1e-15);
        let line = Bs3 {
            points: vec![[0.0; 3], [1.0, 0.0, 0.0]],
            knots: vec![0.0, 0.0, 1.0, 1.0],
            degree: 1,
            ..square.clone()
        };
        assert_eq!(line.angle(), 0.0);
        let b = square.control_box(0.5);
        assert_eq!((b.lo, b.hi), ([-0.5, -0.5, -0.5], [1.5, 2.5, 0.5]));
    }

    /// The cone axis bisects the start and end directions; the half-angle takes in the inner
    /// legs only for the upper use, and a leg not along the axis widens it to π.
    #[test]
    fn tangent_cone_of_the_stored_polygon() {
        let mk = |points: Vec<[f64; 3]>| Bs3 {
            degree: points.len() - 1,
            knots: [vec![0.0; points.len()], vec![1.0; points.len()]].concat(),
            points,
            weights: None,
            periodic: false,
        };
        let zig = mk(vec![
            [0.0; 3],
            [1.0, 0.0, 0.0],
            [1.2, 0.9, 0.0],
            [1.0, 2.0, 0.0],
        ]);
        let lower = zig.tangent_cone(true);
        let end = normalise([-0.2, 1.1, 0.0]);
        let a = normalise([end[0] + 1.0, end[1], end[2]]);
        assert_eq!(lower.axis, a);
        assert_eq!(lower.angle, cw_math::libm::acos(a[0]));
        let upper = zig.tangent_cone(false);
        let leg = normalise([0.2, 0.9, 0.0]);
        let c = (leg[0] * a[0] + leg[1] * a[1]) + leg[2] * a[2];
        assert_eq!(upper.angle, cw_math::libm::acos(c.min(a[0])));
        let back = mk(vec![
            [0.0; 3],
            [1.0, 0.0, 0.0],
            [0.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
        ]);
        assert_eq!(back.tangent_cone(false).angle, std::f64::consts::PI);
        let diag = normalise([1.0, 1.0, 0.0]);
        assert_eq!(back.tangent_cone(true).angle, cw_math::libm::acos(diag[0]));
        let dot = mk(vec![[2.0, 1.0, 0.0]; 3]);
        assert!(dot.tangent_cone(false).degenerate);
        let u = mk(vec![
            [0.0; 3],
            [1.0, 0.0, 0.0],
            [1.0, 1.0, 0.0],
            [0.0, 1.0, 0.0],
        ]);
        assert_eq!(u.tangent_cone(true).angle, std::f64::consts::PI);
    }

    /// The kernel builds a curve's knot records from its knot array sharing a record only
    /// between neighbours of exactly equal value (no tolerance, and never for NaN), and
    /// counts spans by record: knots one ulp apart bound a span of their own.
    /// A periodic spline is evaluated after its parameter is taken into the range by whole
    /// periods, the range moved 1e-10 towards the side looked from: one period on gives the
    /// same point, and a range end looked at from outside the range moves to the other end.
    #[test]
    fn periodic_evaluation_wraps_the_parameter() {
        assert_eq!(periodic_parameter(2.0, 6.0, 3.3, 1), 3.3);
        assert_eq!(periodic_parameter(2.0, 6.0, 7.3, 1), 7.3 - 4.0);
        assert_eq!(periodic_parameter(2.0, 6.0, 6.0, 1), 2.0);
        assert_eq!(periodic_parameter(2.0, 6.0, 2.0, -1), 6.0);
        assert_eq!(periodic_parameter(2.0, 6.0, 2.0, 1), 2.0);
        assert!(periodic_parameter(2.0, 6.0, f64::NAN, 1).is_nan());
        let pts = vec![
            [0.0, 0.0, 0.0],
            [1.0, 2.0, 0.5],
            [2.5, -1.0, 1.0],
            [3.0, 0.3, -0.7],
            [0.0, 0.0, 0.0],
            [1.0, 2.0, 0.5],
        ];
        let c = Bs3 {
            degree: 2,
            knots: (0..9).map(f64::from).collect(),
            points: pts,
            weights: None,
            periodic: true,
        };
        assert_eq!(
            c.evaluate_sided(7.3, 2, 1),
            c.evaluate_sided(7.3 - 4.0, 2, 1)
        );
        assert_eq!(c.evaluate_sided(6.0, 1, 1), c.evaluate_sided(2.0, 1, 1));
        let open = Bs3 {
            periodic: false,
            ..c.clone()
        };
        assert_eq!(c.evaluate_sided(3.3, 2, 0), open.evaluate_sided(3.3, 2, 0));
    }

    #[test]
    fn spans_follow_exact_knot_equality() {
        let a = 0.6_f64;
        let b = f64::from_bits(a.to_bits() + 1);
        let k = [0.0, 0.0, 0.0, 0.0, 0.25, a, b, 1.7, 1.7, 1.7, 1.7];
        let mut pts = net();
        pts.push(Point3::new(6.0, 0.5, 0.1));
        let c = NurbsCurve::create_non_rational(&pts, 3, &k, false).unwrap();
        let spans = Bs3::from_nurbs(&c).spans();
        let ends: Vec<(f64, f64)> = spans.iter().map(|s| (s.lo, s.hi)).collect();
        assert_eq!(ends, vec![(0.0, 0.25), (0.25, a), (a, b), (b, 1.7)]);
        let k = [0.0, 0.0, 0.0, 0.0, 0.25, 0.6, 0.6, 1.7, 1.7, 1.7, 1.7];
        let c = NurbsCurve::create_non_rational(&pts, 3, &k, false).unwrap();
        assert_eq!(Bs3::from_nurbs(&c).spans().len(), 3);
    }

    #[test]
    fn the_perpendicular_search_finds_a_point_on_the_curve() {
        let k = [0.0, 0.0, 0.0, 0.0, 0.25, 0.6, 1.7, 1.7, 1.7, 1.7];
        let c = NurbsCurve::create_non_rational(&net(), 3, &k, false).unwrap();
        let p = evaluate(&c, 0.37, 0).unwrap()[0];
        let PerpNewton::Done(t) = perp_newton(&c, p, 0.3, false).unwrap() else {
            panic!("the search did not settle");
        };
        assert!((t - 0.37).abs() < 1e-8);
        // A point past the start clamps to the start and stops there.
        let before = [-1.0, -0.5, 0.0];
        assert_eq!(
            perp_newton(&c, before, 0.0, false),
            Some(PerpNewton::Done(0.0))
        );
        assert_eq!(perp_param(&c, p, 0.3, false), Some(t));
    }

    #[test]
    fn agrees_with_the_general_evaluator() {
        let k = [0.0, 0.0, 0.0, 0.0, 0.25, 0.6, 1.7, 1.7, 1.7, 1.7];
        let w = [1.0, 1.3, 0.7, 1.9, 1.1, 1.0];
        let ts = [0.0, 0.1, 0.25, 0.4, 0.6, 1.0, 1.65, 1.7];
        agrees(
            &NurbsCurve::create_non_rational(&net(), 3, &k, false).unwrap(),
            &ts,
        );
        agrees(
            &NurbsCurve::create_rational(&net(), 3, &k, &w, false).unwrap(),
            &ts,
        );
    }

    #[test]
    fn steps_are_pulled_back_to_the_first_knot_they_pass() {
        let knots = [0.0, 0.0, 1.0, 2.0, 3.0, 3.0];
        let mut t = 1.5;
        assert!(pull_back_to_knot(false, None, 0.2, &mut t, &knots));
        assert_eq!(t, 1.0);
        // A step ending on a knot (within 1e-10) stays and reports it.
        let mut t = 2.0 - 5e-11;
        assert!(pull_back_to_knot(false, None, 1.0, &mut t, &knots));
        assert_eq!(t, 2.0 - 5e-11);
        // A step passing no knot is left alone.
        let mut t = 1.8;
        assert!(!pull_back_to_knot(false, None, 1.2, &mut t, &knots));
        assert_eq!(t, 1.8);
        // Reversed: the knots are negated and read backwards.
        let mut t = -1.5;
        assert!(pull_back_to_knot(true, None, -2.5, &mut t, &knots));
        assert_eq!(t, -2.0);
    }

    #[test]
    fn control_box_holds_the_control_points_grown_by_the_tolerance() {
        let k = [0.0, 0.0, 0.0, 0.0, 1.0, 2.0, 3.0, 3.0, 3.0, 3.0];
        let c = NurbsCurve::create_non_rational(&net(), 3, &k, false).unwrap();
        let b = control_box(&c, 0.5);
        assert_eq!(b.lo, [-0.5, -1.5, -1.2]);
        assert_eq!(b.hi, [5.5, 2.5, 1.5]);
        let w = [1.0, 2.0, 0.5, 1.0, 1.0, 1.0];
        let r = NurbsCurve::create_rational(&net(), 3, &k, &w, false).unwrap();
        let rb = control_box(&r, 0.0);
        assert!((rb.hi[1] - 2.0).abs() < 1e-15 && (rb.lo[1] + 1.0).abs() < 1e-15);
        let neg = [1.0, -2.0, 0.5, 1.0, 1.0, 1.0];
        let n = NurbsCurve::create_rational(&net(), 3, &k, &neg, false).unwrap();
        assert!((control_box(&n, 0.0).hi[1] - 2.0).abs() < 1e-15);
    }

    #[test]
    fn knot_insertion_keeps_the_curve() {
        let k = [0.0, 0.0, 0.0, 0.0, 0.25, 0.6, 1.7, 1.7, 1.7, 1.7];
        let w = [1.0, 1.3, 0.7, 1.9, 1.1, 1.0];
        for c in [
            NurbsCurve::create_non_rational(&net(), 3, &k, false).unwrap(),
            NurbsCurve::create_rational(&net(), 3, &k, &w, false).unwrap(),
        ] {
            for (t, mult, want) in [
                (0.4, 1, 1),
                (0.4, 3, 3),
                (0.4, 4, 4),
                (0.6, 4, 3),
                (0.6 + 1e-12, 2, 1),
            ] {
                let mut b = Bs3::from_nurbs(&c);
                assert_eq!(b.insert_knot(t, mult, 1e-10).0, want);
                let hw: Vec<Point3> = b
                    .points
                    .iter()
                    .map(|p| Point3::new(p[0], p[1], p[2]))
                    .collect();
                let d = match &b.weights {
                    Some(ws) => NurbsCurve::create_rational(&hw, 3, &b.knots, ws, false),
                    None => NurbsCurve::create_non_rational(&hw, 3, &b.knots, false),
                };
                let Ok(d) = d else {
                    // Multiplicity p + 1 leaves a doubled point the general constructor
                    // accepts only as two curves; check the count alone.
                    assert_eq!(b.points.len(), 6 + want);
                    continue;
                };
                for s in [0.1, 0.3, 0.5, 0.9, 1.6] {
                    let (a, e) = (
                        evaluate(&c, s, 0).unwrap()[0],
                        evaluate(&d, s, 0).unwrap()[0],
                    );
                    let gap = (0..3).map(|i| (a[i] - e[i]).abs()).fold(0.0, f64::max);
                    assert!(gap < 1e-12, "t {t} mult {mult} at {s}: {gap}");
                }
            }
        }
    }

    #[test]
    fn splitting_cuts_at_the_knot() {
        let k = [0.0, 0.0, 0.0, 0.0, 0.25, 0.6, 1.7, 1.7, 1.7, 1.7];
        let c = NurbsCurve::create_non_rational(&net(), 3, &k, false).unwrap();
        let b = Bs3::from_nurbs(&c);
        let (lo, hi) = b.clone().split(0.4, 1e-10);
        let (lo, hi) = (lo.unwrap(), hi.unwrap());
        assert_eq!(lo.knots.last(), Some(&0.4));
        assert_eq!(hi.knots[0], 0.4);
        assert_eq!(lo.points.last(), hi.points.first());
        let at = evaluate(&c, 0.4, 0).unwrap()[0];
        let gap = (0..3)
            .map(|i| (at[i] - hi.points[0][i]).abs())
            .fold(0.0, f64::max);
        assert!(gap < 1e-12);
        assert_eq!(b.spans().len(), 3);
        assert_eq!(
            lo.spans(),
            vec![Interval::new(0.0, 0.25), Interval::new(0.25, 0.4)]
        );
        let (kl, kh) = b.clone().kernel_split(0.4);
        assert_eq!(kl.unwrap().knots.last(), Some(&0.4));
        assert_eq!(kh.unwrap().knots[0], 0.4);
        assert!(b.clone().kernel_split(1.7 - 1e-9).1.is_none());
        let pos = [1.0, 2.0, 3.0];
        let tan = [0.0, 0.6, 0.8];
        let (ml, mh) = b.clone().kernel_split_meeting(0.4, Some((pos, tan)));
        let (fl, fh) = b.clone().kernel_split(0.4);
        let (ml, mh, fl, fh) = (ml.unwrap(), mh.unwrap(), fl.unwrap(), fh.unwrap());
        let n = ml.points.len();
        assert_eq!(ml.points[n - 1], pos);
        assert_eq!(mh.points[0], pos);
        let d = vlen([
            fl.points[n - 2][0] - fl.points[n - 1][0],
            fl.points[n - 2][1] - fl.points[n - 1][1],
            fl.points[n - 2][2] - fl.points[n - 1][2],
        ]);
        assert_eq!(
            ml.points[n - 2],
            [1.0 - 0.0 * d, 2.0 - 0.6 * d, 3.0 - 0.8 * d]
        );
        assert_eq!(ml.points[..n - 2], fl.points[..n - 2]);
        assert_eq!(mh.points[2..], fh.points[2..]);
        // A piece whose control point before the end already sits on the meeting point, with
        // its last interior knot close to the end, loses that point and knot.
        let k = [0.0, 0.0, 0.0, 0.0, 1.0, 1.0005, 1.0005, 1.0005, 1.0005];
        let q = [
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [2.0, 0.0, 0.0],
            [3.0, 0.0, 0.0],
            [3.0, 0.0, 0.0],
        ];
        let c = Bs3 {
            degree: 3,
            knots: k.to_vec(),
            points: q.to_vec(),
            weights: None,
            periodic: false,
        };
        assert!(c.end_point_removable([3.0, 0.0, 0.0]));
        assert!(!c.end_point_removable([3.0, 1e-6, 0.0]));
        let mut bent = c.clone();
        bent.points[2] = [2.0, 1.0, 0.0];
        assert!(!bent.end_point_removable([3.0, 0.0, 0.0]));
        let k = [0.0, 0.0, 0.0, 0.0, 0.0005, 1.0, 1.0, 1.0, 1.0];
        let q = [
            [0.0, 0.0, 0.0],
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [2.0, 0.0, 0.0],
            [3.0, 0.0, 0.0],
        ];
        let c = Bs3 {
            degree: 3,
            knots: k.to_vec(),
            points: q.to_vec(),
            weights: None,
            periodic: false,
        };
        // A cut a hair above a knot meets at the knot's point (the cut itself lands on the
        // knot through the split's own tolerance).
        let t = 0.6 + 1e-9;
        let at = b.evaluate_sided(t, 0, 0)[0];
        let (ml, mh) = b
            .clone()
            .kernel_split_meeting(t, Some((at, [1.0, 0.0, 0.0])));
        let knot_point = b.evaluate_sided(0.6, 1, -1)[0];
        assert_eq!(ml.as_ref().unwrap().points.last(), Some(&knot_point));
        assert_eq!(mh.as_ref().unwrap().points[0], knot_point);
        assert_eq!(ml.unwrap().knots.last(), Some(&0.6));
        assert!(c.start_point_removable([0.0, 0.0, 0.0]));
        let mut bent = c.clone();
        bent.points[2] = [1.0, 1.0, 0.0];
        assert!(!bent.start_point_removable([0.0, 0.0, 0.0]));
        assert!(b.clone().split(1e-11, 1e-10).0.is_none());
        assert!(b.split(1.7 - 1e-11, 1e-10).1.is_none());
    }
}

#[cfg(test)]
mod split_at_full_knot {
    use super::Bs3;

    /// Cutting at a knot that already has multiplicity equal to the degree keeps each
    /// piece's control points in step with its knots.
    #[test]
    fn pieces_stay_consistent() {
        let c = Bs3 {
            degree: 2,
            knots: vec![0.0, 0.0, 0.0, 0.2, 0.2, 0.7, 1.0, 1.0, 1.0],
            points: vec![
                [2.944, 1.99, -2.559],
                [0.744, 0.252, 3.751],
                [2.294, -2.121, 4.802],
                [-3.819, -0.819, 2.571],
                [-3.48, -0.11, -4.608],
                [1.682, 2.646, 0.73],
            ],
            weights: None,
            periodic: false,
        };
        let (lo, hi) = c.clone().split(0.2, 1e-10);
        let (lo, hi) = (lo.unwrap(), hi.unwrap());
        assert_eq!(lo.knots.len(), lo.points.len() + 3);
        assert_eq!(hi.knots.len(), hi.points.len() + 3);
        assert_eq!(lo.points, c.points[..3].to_vec());
        assert_eq!(hi.points, c.points[2..].to_vec());
    }
}

#[cfg(test)]
mod perp_recorded {
    use super::*;

    /// The curves of the length tests: (degree, control points, knots).
    #[allow(clippy::type_complexity)]
    const CURVES: &[(usize, &[[f64; 3]], &[f64])] = &[
        (
            3,
            &[
                [-1.762, -3.492, 1.509],
                [-4.276, 0.359, -1.343],
                [-4.42, 0.074, -4.625],
                [-0.664, -4.301, -4.093],
            ],
            &[0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0],
        ),
        (
            2,
            &[
                [-0.755, 3.269, -3.762],
                [-2.768, 1.274, 4.477],
                [0.771, -1.033, 4.763],
            ],
            &[0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
        ),
        (
            3,
            &[
                [-4.534, 3.585, -2.104],
                [-3.557, -3.822, -1.915],
                [3.161, -3.193, 0.816],
                [1.389, -1.276, 0.477],
                [-4.372, -4.404, -2.94],
                [1.804, -0.724, -1.859],
                [0.856, -0.468, -2.002],
            ],
            &[0.0, 0.0, 0.0, 0.0, 0.25, 0.5, 0.75, 1.0, 1.0, 1.0, 1.0],
        ),
        (
            2,
            &[
                [2.944, 1.99, -2.559],
                [0.744, 0.252, 3.751],
                [2.294, -2.121, 4.802],
                [-3.819, -0.819, 2.571],
                [-3.48, -0.11, -4.608],
                [1.682, 2.646, 0.73],
            ],
            &[0.0, 0.0, 0.0, 0.2, 0.2, 0.7, 1.0, 1.0, 1.0],
        ),
        (
            5,
            &[
                [3.755, -1.863, 1.953],
                [0.944, 0.799, -0.438],
                [3.4, 4.447, -0.259],
                [1.642, -4.393, 2.015],
                [1.471, 4.931, 3.219],
                [-2.154, -1.142, 1.687],
                [-4.774, -0.383, -3.32],
                [-3.829, -4.41, 2.682],
            ],
            &[
                0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.4, 0.6, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0,
            ],
        ),
        (
            3,
            &[
                [-3.707, -2.524, -1.091],
                [3.714, -4.194, -0.508],
                [0.494, 3.834, 3.193],
                [3.64, -2.216, -0.847],
                [-1.412, 3.842, 4.577],
                [-3.491, -3.238, -2.68],
            ],
            &[0.0, 0.0, 0.0, 0.0, 1.0, 2.5, 4.0, 4.0, 4.0, 4.0],
        ),
        (
            4,
            &[
                [-2.667, -0.15, 0.891],
                [-2.373, -4.959, -0.811],
                [-1.307, 0.663, 4.531],
                [1.905, 0.155, 1.176],
                [1.762, -4.46, 3.995],
                [2.8, 3.745, 2.979],
                [-1.076, -1.01, -3.965],
                [1.343, -4.378, -4.327],
                [-2.912, -3.377, -1.599],
            ],
            &[
                0.0, 0.0, 0.0, 0.0, 0.0, 0.1, 0.3, 0.3, 0.8, 1.0, 1.0, 1.0, 1.0, 1.0,
            ],
        ),
    ];

    /// Recorded feet of perpendiculars searched without a guess: (point, parameter bits).
    const UNGUESSED: &[&[([f64; 3], u64)]] = &[
        &[
            ([5.098, 5.383, 4.709], 0x3fb0f28f73afef5b),
            ([1.104, -0.915, 0.361], 0x3fb2dd165629cac0),
            ([-3.696, -0.665, -3.348], 0x3fe2b57beda427fa),
            ([-5.703, -4.971, 2.52], 0x3f8d67a0ce44e123),
            ([0.152, 2.811, -1.692], 0x3fda29738dfb1b05),
            ([3.397, 1.069, 1.895], 0x3fa2f785497a0da4),
        ],
        &[
            ([5.649, -1.646, 3.117], 0x3ff0000000000000),
            ([0.865, 1.926, -2.227], 0x3fb6e23e5b26ef03),
            ([-0.311, 2.615, 1.087], 0x3fd502e1ce1a5a30),
            ([1.709, -3.816, -3.858], 0x3fb1f0449bf5aa12),
            ([3.79, -3.653, -4.628], 0x0000000000000000),
            ([-5.533, -2.693, 0.874], 0x3fde267cc1d6a302),
        ],
        &[
            ([-2.03, -1.564, -2.538], 0x3fb75c0f46029f0d),
            ([3.331, 0.588, -2.899], 0x3fef47241fd7a7a1),
            ([3.406, 2.486, 3.943], 0x3fd9a03c866ca4fc),
            ([0.546, 5.025, 1.112], 0x0000000000000000),
            ([-3.993, 5.7, -5.329], 0x0000000000000000),
            ([-5.72, 3.715, 2.246], 0x0000000000000000),
        ],
        &[
            ([3.66, 5.386, 0.463], 0x3ff0000000000000),
            ([2.988, -1.846, 5.693], 0x3fc7b6f3a9dddb22),
            ([-3.68, -5.089, -0.409], 0x3fe25b7145481b3a),
            ([5.203, 5.405, -3.409], 0x0000000000000000),
            ([0.348, -3.964, 0.524], 0x3fd6c4367a1ed5ce),
            ([-2.963, -0.939, 4.81], 0x3fd8ce7af4c89de4),
        ],
        &[
            ([-1.887, 4.708, 3.765], 0x3fe502bd51bed1e2),
            ([2.253, -1.049, 2.316], 0x3f9734954b25286b),
            ([1.674, -3.139, -2.457], 0x3fa607682507cb38),
            ([3.26, 0.685, 0.599], 0x3fb32db30399486e),
            ([-4.699, 1.575, -2.01], 0x3febb52420299fe7),
            ([4.024, -3.02, 5.418], 0x0000000000000000),
        ],
        &[
            ([0.744, 0.502, -3.179], 0x3fd04b199bb30f4c),
            ([-0.351, -0.605, 2.621], 0x400b24a2ba147c6a),
            ([-1.474, 3.427, -4.298], 0x400e1e8f8028b3b6),
            ([-3.557, 2.174, -3.922], 0x400ec9b53cd579eb),
            ([-0.929, -5.018, 2.395], 0x3fc8b1e815d43a4d),
            ([2.268, 0.47, 0.67], 0x4001a7cf7804396e),
        ],
        &[
            ([-2.426, 4.785, -4.963], 0x3fe80b29722faf02),
            ([4.362, -0.026, 3.323], 0x3fde94f8504b3e2e),
            ([1.261, -2.5, -2.164], 0x3fea2aab85b36011),
            ([-2.374, 5.516, -1.905], 0x0000000000000000),
            ([-0.965, 3.798, -0.267], 0x3fe549878c6db6f1),
            ([-2.934, -2.663, -4.931], 0x3fef5d8805522940),
        ],
    ];

    /// Recorded feet of perpendiculars searched from a guess: (point, guess, parameter bits).
    #[allow(clippy::type_complexity)]
    const GUESSED: &[&[([f64; 3], f64, u64)]] = &[
        &[
            ([5.098, 5.383, 4.709], 0.0, 0x3fb0f28f73afc9fd),
            ([5.098, 5.383, 4.709], 1.0, 0x3fb0f28f73afc9fd),
            ([5.098, 5.383, 4.709], 0.5, 0x3fb0f28f73afc9fd),
            (
                [5.098, 5.383, 4.709],
                0.08355067683068362,
                0x3fb0f28f73afef59,
            ),
            ([1.104, -0.915, 0.361], 0.0, 0x3fb2dd165629cbf8),
            ([1.104, -0.915, 0.361], 1.0, 0x3fec6bbd9085390f),
            ([1.104, -0.915, 0.361], 0.5, 0x3fe6a6fa5c068231),
            (
                [1.104, -0.915, 0.361],
                0.13030294124748054,
                0x3fb2dd165629cbfe,
            ),
            ([-3.696, -0.665, -3.348], 0.0, 0x3fe2b57beda427f7),
            ([-3.696, -0.665, -3.348], 1.0, 0x3fe2b57beda42ab5),
            ([-3.696, -0.665, -3.348], 0.5, 0x3fe2b57beda4b51d),
            (
                [-3.696, -0.665, -3.348],
                0.45503295884771644,
                0x3fe2b57beda427f7,
            ),
            ([-5.703, -4.971, 2.52], 0.0, 0x3f8d67a0ce44b807),
            ([-5.703, -4.971, 2.52], 1.0, 0x3f8d67a0ce44b807),
            ([-5.703, -4.971, 2.52], 0.5, 0x3f8d67a0ce44b807),
            (
                [-5.703, -4.971, 2.52],
                0.4212483616141941,
                0x3f8d67a0ce44b807,
            ),
            ([0.152, 2.811, -1.692], 0.0, 0x3fda29738dfa245d),
            ([0.152, 2.811, -1.692], 1.0, 0x3fda29738dfb00d8),
            ([0.152, 2.811, -1.692], 0.5, 0x3fda29738dfb0201),
            (
                [0.152, 2.811, -1.692],
                0.05755452964921848,
                0x3fda29738dfaed9c,
            ),
            ([3.397, 1.069, 1.895], 0.0, 0x3fa2f7854979b8b8),
            ([3.397, 1.069, 1.895], 1.0, 0x3feab12c392a1796),
            ([3.397, 1.069, 1.895], 0.5, 0x3fea92d277fe7879),
            ([3.397, 1.069, 1.895], 0.620991455138067, 0x3fe9f8aa6527774c),
        ],
        &[
            ([5.649, -1.646, 3.117], 0.0, 0x0000000000000000),
            ([5.649, -1.646, 3.117], 1.0, 0x3ff0000000000000),
            ([5.649, -1.646, 3.117], 0.5, 0x3fe3052a714a0bc4),
            (
                [5.649, -1.646, 3.117],
                0.3686838147682068,
                0x0000000000000000,
            ),
            ([0.865, 1.926, -2.227], 0.0, 0x3fb6e23e5b26ef5a),
            ([0.865, 1.926, -2.227], 1.0, 0x3ff0000000000000),
            ([0.865, 1.926, -2.227], 0.5, 0x3fb6e23e5b26ef5a),
            (
                [0.865, 1.926, -2.227],
                0.08573612432387134,
                0x3fb6e23e5aeb28d8,
            ),
            ([-0.311, 2.615, 1.087], 0.0, 0x3fd502e1ce18ada9),
            ([-0.311, 2.615, 1.087], 1.0, 0x3fd502e1ce1a52e6),
            ([-0.311, 2.615, 1.087], 0.5, 0x3fd502e1ce1a52e6),
            (
                [-0.311, 2.615, 1.087],
                0.44745155927333435,
                0x3fd502e1ce1a5a2f,
            ),
            ([1.709, -3.816, -3.858], 0.0, 0x3fb1f0449bf5aa1b),
            ([1.709, -3.816, -3.858], 1.0, 0x3fead654723c0719),
            ([1.709, -3.816, -3.858], 0.5, 0x3fead654723c0719),
            (
                [1.709, -3.816, -3.858],
                0.32341234887666004,
                0x3fb1f0449bf5aa1b,
            ),
            ([3.79, -3.653, -4.628], 0.0, 0x0000000000000000),
            ([3.79, -3.653, -4.628], 1.0, 0x3fe8f4b8fdfc9d6e),
            ([3.79, -3.653, -4.628], 0.5, 0x3fe8f4b8fdfc9d7e),
            (
                [3.79, -3.653, -4.628],
                0.0986041979949358,
                0x0000000000000000,
            ),
            ([-5.533, -2.693, 0.874], 0.0, 0x3fde267cc1d67f27),
            ([-5.533, -2.693, 0.874], 1.0, 0x3fde267cc1d6a2fa),
            ([-5.533, -2.693, 0.874], 0.5, 0x3fde267cc1d6a2f8),
            (
                [-5.533, -2.693, 0.874],
                0.8206631808725244,
                0x3fde267cc1c838cf,
            ),
        ],
        &[
            ([-2.03, -1.564, -2.538], 0.0, 0x3fb75c0f46027d5b),
            ([-2.03, -1.564, -2.538], 1.0, 0x3fe9753cfaa514d7),
            ([-2.03, -1.564, -2.538], 0.5, 0x3fe9753cfaa5160f),
            (
                [-2.03, -1.564, -2.538],
                0.30478743385180296,
                0x3fd64412c73f3928,
            ),
            ([3.331, 0.588, -2.899], 0.0, 0x3fb86bab0335e870),
            ([3.331, 0.588, -2.899], 1.0, 0x3fef47241fd7a800),
            ([3.331, 0.588, -2.899], 0.5, 0x3fdc20e558873d69),
            (
                [3.331, 0.588, -2.899],
                0.10712723150590253,
                0x3fb65ab19a774158,
            ),
            ([3.406, 2.486, 3.943], 0.0, 0x3f9dcaee3b74c7ce),
            ([3.406, 2.486, 3.943], 1.0, 0x3fef75705f8f5802),
            ([3.406, 2.486, 3.943], 0.5, 0x3fd9a03c866ca4d2),
            ([3.406, 2.486, 3.943], 0.238026397885845, 0x3fef75705f8f5802),
            ([0.546, 5.025, 1.112], 0.0, 0x0000000000000000),
            ([0.546, 5.025, 1.112], 1.0, 0x3ff0000000000000),
            ([0.546, 5.025, 1.112], 0.5, 0x3fde2834760f77a3),
            (
                [0.546, 5.025, 1.112],
                0.9454664467501246,
                0x3ff0000000000000,
            ),
            ([-3.993, 5.7, -5.329], 0.0, 0x0000000000000000),
            ([-3.993, 5.7, -5.329], 1.0, 0x3ff0000000000000),
            ([-3.993, 5.7, -5.329], 0.5, 0x3fed649de647e6dc),
            (
                [-3.993, 5.7, -5.329],
                0.41622332031564313,
                0x3fed79c72154f839,
            ),
            ([-5.72, 3.715, 2.246], 0.0, 0x0000000000000000),
            ([-5.72, 3.715, 2.246], 1.0, 0x3ff0000000000000),
            ([-5.72, 3.715, 2.246], 0.5, 0x3fe36aee458bb2b1),
            ([-5.72, 3.715, 2.246], 0.973735647068935, 0x3fedfd052de1dff0),
        ],
        &[
            ([3.66, 5.386, 0.463], 0.0, 0x3f98839bb37722ce),
            ([3.66, 5.386, 0.463], 1.0, 0x3ff0000000000000),
            ([3.66, 5.386, 0.463], 0.5, 0x3fd2f3ddd29e5a67),
            ([3.66, 5.386, 0.463], 0.9882175657531495, 0x3ff0000000000000),
            ([2.988, -1.846, 5.693], 0.0, 0x3fc7b7bbb887c916),
            ([2.988, -1.846, 5.693], 1.0, 0x3ff0000000000000),
            ([2.988, -1.846, 5.693], 0.5, 0x3fca01224d9fe068),
            (
                [2.988, -1.846, 5.693],
                0.37699915834216136,
                0x3fc7b6668b5debb4,
            ),
            ([-3.68, -5.089, -0.409], 0.0, 0x3fbc73b7db6571a4),
            ([-3.68, -5.089, -0.409], 1.0, 0x3fe25b7145481b3a),
            ([-3.68, -5.089, -0.409], 0.5, 0x3fe25b7145481b3a),
            (
                [-3.68, -5.089, -0.409],
                0.1966449078541198,
                0x3fbc73b7db641b8b,
            ),
            ([5.203, 5.405, -3.409], 0.0, 0x0000000000000000),
            ([5.203, 5.405, -3.409], 1.0, 0x3ff0000000000000),
            ([5.203, 5.405, -3.409], 0.5, 0x3fd718ad7ec17756),
            (
                [5.203, 5.405, -3.409],
                0.10350345489636059,
                0x0000000000000000,
            ),
            ([0.348, -3.964, 0.524], 0.0, 0x3fbd45a247e13f9b),
            ([0.348, -3.964, 0.524], 1.0, 0x3fed597ef86e4bd4),
            ([0.348, -3.964, 0.524], 0.5, 0x3fd6c4367a1ed5cb),
            (
                [0.348, -3.964, 0.524],
                0.8128427582877767,
                0x3fe90d4f6130b154,
            ),
            ([-2.963, -0.939, 4.81], 0.0, 0x3fc2aadaf68e37e7),
            ([-2.963, -0.939, 4.81], 1.0, 0x3feed317b8c6a918),
            ([-2.963, -0.939, 4.81], 0.5, 0x3fd8ce7af4c5dd0b),
            (
                [-2.963, -0.939, 4.81],
                0.4446925279641446,
                0x3fd8ce7af4c89d56,
            ),
        ],
        &[
            ([-1.887, 4.708, 3.765], 0.0, 0x3fd0d8d383a6b770),
            ([-1.887, 4.708, 3.765], 1.0, 0x3fe502bd51bebff0),
            ([-1.887, 4.708, 3.765], 0.5, 0x3fe502bd51bebff0),
            (
                [-1.887, 4.708, 3.765],
                0.8951816604808429,
                0x3fe502bd51bebd26,
            ),
            ([2.253, -1.049, 2.316], 0.0, 0x3f9734954b24b2d3),
            ([2.253, -1.049, 2.316], 1.0, 0x3fef2a18f7e278f7),
            ([2.253, -1.049, 2.316], 0.5, 0x3fdbbe0693ebdb4f),
            (
                [2.253, -1.049, 2.316],
                0.8298196188927971,
                0x3fdbbe0693e8ea14,
            ),
            ([1.674, -3.139, -2.457], 0.0, 0x3fa607682507c7f8),
            ([1.674, -3.139, -2.457], 1.0, 0x3fea2c78346dd0d7),
            ([1.674, -3.139, -2.457], 0.5, 0x3fea2c78346dd0ec),
            (
                [1.674, -3.139, -2.457],
                0.40961641295891305,
                0x3fd692c3d2db2e86,
            ),
            ([3.26, 0.685, 0.599], 0.0, 0x3fb32db303995f28),
            ([3.26, 0.685, 0.599], 1.0, 0x3fe95c58a44684ea),
            ([3.26, 0.685, 0.599], 0.5, 0x3fd3460291d7df1a),
            ([3.26, 0.685, 0.599], 0.8265409341816413, 0x3fb32db303994406),
            ([-4.699, 1.575, -2.01], 0.0, 0x3fc0f5cd2dec4393),
            ([-4.699, 1.575, -2.01], 1.0, 0x3febb5242029a6da),
            ([-4.699, 1.575, -2.01], 0.5, 0x3fd6ccc6aae2921e),
            (
                [-4.699, 1.575, -2.01],
                0.5593552122171377,
                0x3fd6ccc6aae29224,
            ),
            ([4.024, -3.02, 5.418], 0.0, 0x0000000000000000),
            ([4.024, -3.02, 5.418], 1.0, 0x3ff0000000000000),
            ([4.024, -3.02, 5.418], 0.5, 0x3fdcc3602a26940a),
            (
                [4.024, -3.02, 5.418],
                0.07857539756506449,
                0x0000000000000000,
            ),
        ],
        &[
            ([0.744, 0.502, -3.179], 0.0, 0x3fd04b199ba8de69),
            ([0.744, 0.502, -3.179], 4.0, 0x400e6955f45dee91),
            ([0.744, 0.502, -3.179], 2.0, 0x4002252f08ecd437),
            (
                [0.744, 0.502, -3.179],
                2.243392853665917,
                0x4002252f08ecd3b3,
            ),
            ([-0.351, -0.605, 2.621], 0.0, 0x3fcc1abd21b9c794),
            ([-0.351, -0.605, 2.621], 4.0, 0x400b24a2ba147c93),
            ([-0.351, -0.605, 2.621], 2.0, 0x40000f64f1d6492f),
            (
                [-0.351, -0.605, 2.621],
                0.015767942016412295,
                0x3fd3cd45c5c6f6db,
            ),
            ([-1.474, 3.427, -4.298], 0.0, 0x3fa15865b46474a1),
            ([-1.474, 3.427, -4.298], 4.0, 0x400e1e8f802b0354),
            ([-1.474, 3.427, -4.298], 2.0, 0x3ffd5d77e34beccb),
            (
                [-1.474, 3.427, -4.298],
                3.469563078932631,
                0x400e1e8f8028d29b,
            ),
            ([-3.557, 2.174, -3.922], 0.0, 0x0000000000000000),
            ([-3.557, 2.174, -3.922], 4.0, 0x400ec9b53cd5bcbf),
            ([-3.557, 2.174, -3.922], 2.0, 0x3ffe92dcb74fa4e2),
            (
                [-3.557, 2.174, -3.922],
                1.7972959800314339,
                0x3ffe92dcb74c92a3,
            ),
            ([-0.929, -5.018, 2.395], 0.0, 0x3fc8b1e815c2aea7),
            ([-0.929, -5.018, 2.395], 4.0, 0x400e9beea0270aa7),
            ([-0.929, -5.018, 2.395], 2.0, 0x3ff81d1911841888),
            (
                [-0.929, -5.018, 2.395],
                1.9206997334163853,
                0x3fc8b1e815d43795,
            ),
            ([2.268, 0.47, 0.67], 0.0, 0x3fee57c8246bed9b),
            ([2.268, 0.47, 0.67], 4.0, 0x4001a7cf7803e734),
            ([2.268, 0.47, 0.67], 2.0, 0x4001a7cf7803e738),
            ([2.268, 0.47, 0.67], 2.104506776703419, 0x4001a7cf7803e731),
        ],
        &[
            ([-2.426, 4.785, -4.963], 0.0, 0x0000000000000000),
            ([-2.426, 4.785, -4.963], 1.0, 0x3fefbb307b75adf5),
            ([-2.426, 4.785, -4.963], 0.5, 0x0000000000000000),
            (
                [-2.426, 4.785, -4.963],
                0.8766161133513528,
                0x3fe80b29722fbbd1,
            ),
            ([4.362, -0.026, 3.323], 0.0, 0x0000000000000000),
            ([4.362, -0.026, 3.323], 1.0, 0x3fec399e3f6bb9ab),
            ([4.362, -0.026, 3.323], 0.5, 0x3fde94f8504b3ced),
            (
                [4.362, -0.026, 3.323],
                0.6733666766944025,
                0x3fde94f8504b3cdf,
            ),
            ([1.261, -2.5, -2.164], 0.0, 0x3fa11c12e4492474),
            ([1.261, -2.5, -2.164], 1.0, 0x3fea2aab85b35fd4),
            ([1.261, -2.5, -2.164], 0.5, 0x3fdb3c1fa301d9b5),
            (
                [1.261, -2.5, -2.164],
                0.3493801713343241,
                0x3fdb3c1fa301d99b,
            ),
            ([-2.374, 5.516, -1.905], 0.0, 0x0000000000000000),
            ([-2.374, 5.516, -1.905], 1.0, 0x3ff0000000000000),
            ([-2.374, 5.516, -1.905], 0.5, 0x3ff0000000000000),
            (
                [-2.374, 5.516, -1.905],
                0.3875502202122807,
                0x3fd6444528de3d7b,
            ),
            ([-0.965, 3.798, -0.267], 0.0, 0x0000000000000000),
            ([-0.965, 3.798, -0.267], 1.0, 0x3ff0000000000000),
            ([-0.965, 3.798, -0.267], 0.5, 0x3fe549878c6db6eb),
            (
                [-0.965, 3.798, -0.267],
                0.5537523320570013,
                0x3fe549878c6db6ec,
            ),
            ([-2.934, -2.663, -4.931], 0.0, 0x3f95a2d5c32dfda1),
            ([-2.934, -2.663, -4.931], 1.0, 0x3fef5d8805523c05),
            ([-2.934, -2.663, -4.931], 0.5, 0x3fdaced9dba963db),
            (
                [-2.934, -2.663, -4.931],
                0.21725867609083382,
                0x3fdaced9dba963dc,
            ),
        ],
    ];

    /// Rational curves: (degree, points, weights, knots). The second, a full circle, is the
    /// one the kernel gives form 2 (periodic) when it makes the curve.
    #[allow(clippy::type_complexity)]
    const RATIONAL_CURVES: &[(usize, &[[f64; 3]], &[f64], &[f64])] = &[
        (
            2,
            &[[1.0, 0.0, 0.0], [1.0, 1.0, 0.0], [0.0, 1.0, 0.0]],
            &[1.0, std::f64::consts::FRAC_1_SQRT_2, 1.0],
            &[0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
        ),
        (
            2,
            &[
                [2.0, 0.0, 1.0],
                [2.0, 2.0, 1.0],
                [0.0, 2.0, 1.0],
                [-2.0, 2.0, 1.0],
                [-2.0, 0.0, 1.0],
                [-2.0, -2.0, 1.0],
                [0.0, -2.0, 1.0],
                [2.0, -2.0, 1.0],
                [2.0, 0.0, 1.0],
            ],
            &[
                1.0,
                std::f64::consts::FRAC_1_SQRT_2,
                1.0,
                std::f64::consts::FRAC_1_SQRT_2,
                1.0,
                std::f64::consts::FRAC_1_SQRT_2,
                1.0,
                std::f64::consts::FRAC_1_SQRT_2,
                1.0,
            ],
            &[
                0.0, 0.0, 0.0, 0.25, 0.25, 0.5, 0.5, 0.75, 0.75, 1.0, 1.0, 1.0,
            ],
        ),
        (
            3,
            &[
                [0.0, 0.0, 0.0],
                [1.0, 2.0, 0.5],
                [2.5, 1.5, -0.5],
                [3.5, -1.0, 1.0],
                [5.0, 0.5, 0.0],
                [6.0, 2.0, -1.0],
            ],
            &[1.0, 2.0, 0.5, 1.5, 0.8, 1.0],
            &[0.0, 0.0, 0.0, 0.0, 0.3, 0.7, 1.0, 1.0, 1.0, 1.0],
        ),
        (
            4,
            &[
                [-1.0, 0.0, 2.0],
                [0.0, 3.0, 1.0],
                [2.0, 3.0, 0.0],
                [4.0, 1.0, -1.0],
                [5.0, -2.0, 0.0],
                [7.0, 0.0, 1.0],
            ],
            &[1.0, 0.6, 1.7, 0.9, 2.2, 1.0],
            &[2.0, 2.0, 2.0, 2.0, 2.0, 3.5, 5.0, 5.0, 5.0, 5.0, 5.0],
        ),
    ];

    /// Recorded feet on the rational curves: (point, guess, parameter bits).
    #[allow(clippy::type_complexity)]
    const RATIONAL_FEET: &[&[([f64; 3], Option<f64>, u64)]] = &[
        &[
            ([0.3, 0.4, 0.2], None, 0x3fe2bec33301885d),
            ([0.3, 0.4, 0.2], Some(0.5), 0x3fe2bec333018867),
            ([0.3, 0.4, 0.2], Some(0.0), 0x3fe2bec333018868),
            ([3.0, -1.0, 0.5], None, 0x0000000000000000),
            ([3.0, -1.0, 0.5], Some(0.5), 0x0000000000000000),
            ([3.0, -1.0, 0.5], Some(0.0), 0x0000000000000000),
            ([-0.5, 2.5, -1.0], None, 0x3ff0000000000000),
            ([-0.5, 2.5, -1.0], Some(0.5), 0x3ff0000000000000),
            ([-0.5, 2.5, -1.0], Some(0.0), 0x0000000000000000),
            ([1.0, 1.0, 0.0], None, 0x3fe0000000000000),
            ([1.0, 1.0, 0.0], Some(0.5), 0x3fe0000000000000),
            ([1.0, 1.0, 0.0], Some(0.0), 0x3fdfffffffffffff),
            ([6.0, 3.0, 2.0], None, 0x3fd376989ed2544a),
            ([6.0, 3.0, 2.0], Some(0.5), 0x3fd376989ed2de53),
            ([6.0, 3.0, 2.0], Some(0.0), 0x3fd376989ed25442),
            ([2.2, 0.1, -0.3], None, 0x3fa04b640f94000c),
            ([2.2, 0.1, -0.3], Some(0.5), 0x3fa04b640f94002e),
            ([2.2, 0.1, -0.3], Some(0.0), 0x3fa04b640f94002e),
        ],
        &[
            ([0.3, 0.4, 0.2], None, 0x3fc2bec333018858),
            ([0.3, 0.4, 0.2], Some(0.5), 0x3fe4afb0ccc06219),
            ([0.3, 0.4, 0.2], Some(0.0), 0x3fc2bec333018865),
            ([3.0, -1.0, 0.5], None, 0x3fee4798b7f98a0d),
            ([3.0, -1.0, 0.5], Some(0.5), 0x3fdc8f316ff3142d),
            ([3.0, -1.0, 0.5], Some(0.0), 0xbfab867480675e92),
            ([-0.5, 2.5, -1.0], None, 0x3fd226fbcb9c904d),
            ([-0.5, 2.5, -1.0], Some(0.5), 0xbfcbb20868c6e02c),
            ([-0.5, 2.5, -1.0], Some(0.0), 0xbfe6ec821a31b80b),
            ([1.0, 1.0, 0.0], None, 0x3fc0000000000002),
            ([1.0, 1.0, 0.0], Some(0.5), 0x3fe3ffffffffffff),
            ([1.0, 1.0, 0.0], Some(0.0), 0x3fbffffffffffffd),
            ([6.0, 3.0, 2.0], None, 0x3fb376989ed2544b),
            ([6.0, 3.0, 2.0], Some(0.5), 0x3fe26ed313da4a88),
            ([6.0, 3.0, 2.0], Some(0.0), 0x3fb376989ed25442),
            ([2.2, 0.1, -0.3], None, 0x3f804b640f94000b),
            ([2.2, 0.1, -0.3], Some(0.5), 0x3fe0412d903e5001),
            ([2.2, 0.1, -0.3], Some(0.0), 0x3f804b640f94002a),
        ],
        &[
            ([0.3, 0.4, 0.2], None, 0x3f8c0db5de1a06e9),
            ([0.3, 0.4, 0.2], Some(0.5), 0x3f8c0db5dd8999a9),
            ([0.3, 0.4, 0.2], Some(0.0), 0x3f8c0db5de19f3d3),
            ([3.0, -1.0, 0.5], None, 0x3fe2401bd868c06e),
            ([3.0, -1.0, 0.5], Some(0.5), 0x3fe2401bd868c060),
            ([3.0, -1.0, 0.5], Some(0.0), 0x3f8f363ef398a087),
            ([-0.5, 2.5, -1.0], None, 0x3fb33feed1c58d50),
            ([-0.5, 2.5, -1.0], Some(0.5), 0x3fb33feed1c58a81),
            ([-0.5, 2.5, -1.0], Some(0.0), 0x3fb33feed1c58a81),
            ([1.0, 1.0, 0.0], None, 0x3faa174f7bcb159b),
            ([1.0, 1.0, 0.0], Some(0.5), 0x3fc9df66043db05a),
            ([1.0, 1.0, 0.0], Some(0.0), 0x3faa174f7bc79460),
            ([6.0, 3.0, 2.0], None, 0x3feebb564ea4f793),
            ([6.0, 3.0, 2.0], Some(0.5), 0x3fddb1192ab27a1f),
            ([6.0, 3.0, 2.0], Some(0.0), 0x3fddb1192ab27a1c),
            ([2.2, 0.1, -0.3], None, 0x3fd9c383175e6c77),
            ([2.2, 0.1, -0.3], Some(0.5), 0x3fd9c383175e7c76),
            ([2.2, 0.1, -0.3], Some(0.0), 0x3fa15eaafc6fb4f1),
        ],
        &[
            ([0.3, 0.4, 0.2], None, 0x40023102a55383ac),
            ([0.3, 0.4, 0.2], Some(3.5), 0x40023102a55383d6),
            ([0.3, 0.4, 0.2], Some(2.0), 0x40023102a55383d6),
            ([3.0, -1.0, 0.5], None, 0x4010194d605edd6a),
            ([3.0, -1.0, 0.5], Some(3.5), 0x4010194d605ed9cd),
            ([3.0, -1.0, 0.5], Some(2.0), 0x4000000000000000),
            ([-0.5, 2.5, -1.0], None, 0x40041998260d8f82),
            ([-0.5, 2.5, -1.0], Some(3.5), 0x40041998260d8f80),
            ([-0.5, 2.5, -1.0], Some(2.0), 0x40041998260d27e4),
            ([1.0, 1.0, 0.0], None, 0x4003ddd2b785592f),
            ([1.0, 1.0, 0.0], Some(3.5), 0x4003ddd2b7855493),
            ([1.0, 1.0, 0.0], Some(2.0), 0x4003ddd2b784f860),
            ([6.0, 3.0, 2.0], None, 0x4014000000000000),
            ([6.0, 3.0, 2.0], Some(3.5), 0x400cb2c5aefba941),
            ([6.0, 3.0, 2.0], Some(2.0), 0x4000000000000000),
            ([2.2, 0.1, -0.3], None, 0x400d5b93cc954852),
            ([2.2, 0.1, -0.3], Some(3.5), 0x400d5b93cc95486e),
            ([2.2, 0.1, -0.3], Some(2.0), 0x4000000000000000),
        ],
    ];

    #[test]
    fn guessed_feet_match_the_recorded_values_bit_for_bit() {
        let mut wrong = Vec::new();
        for ((degree, points, knots), queries) in CURVES.iter().zip(GUESSED) {
            let pts: Vec<Point3> = points
                .iter()
                .map(|p| Point3::new(p[0], p[1], p[2]))
                .collect();
            let c = NurbsCurve::create_non_rational(&pts, *degree, knots, false).unwrap();
            for &(pos, guess, bits) in *queries {
                let got = perp_param(&c, pos, guess, false);
                if got.map(f64::to_bits) != Some(bits) {
                    wrong.push((degree, pos, guess, got, f64::from_bits(bits)));
                }
            }
        }
        assert!(wrong.is_empty(), "{} wrong: {wrong:#?}", wrong.len());
    }

    #[test]
    fn unguessed_feet_match_the_recorded_values_bit_for_bit() {
        let mut wrong = Vec::new();
        for ((degree, points, knots), queries) in CURVES.iter().zip(UNGUESSED) {
            let pts: Vec<Point3> = points
                .iter()
                .map(|p| Point3::new(p[0], p[1], p[2]))
                .collect();
            let c = NurbsCurve::create_non_rational(&pts, *degree, knots, false).unwrap();
            let bs = Bs3::from_nurbs(&c);
            for &(pos, bits) in *queries {
                let got = super::super::spline_foot::start_param(&bs, pos)
                    .and_then(|t| perp_param(&c, pos, t, false));
                if got.map(f64::to_bits) != Some(bits) {
                    wrong.push((degree, pos, got, f64::from_bits(bits)));
                }
            }
        }
        assert!(wrong.is_empty(), "{} wrong: {wrong:#?}", wrong.len());
    }

    #[test]
    fn rational_feet_match_the_recorded_values_bit_for_bit() {
        let mut wrong = Vec::new();
        for (i, ((degree, points, weights, knots), queries)) in
            RATIONAL_CURVES.iter().zip(RATIONAL_FEET).enumerate()
        {
            let periodic = i == 1;
            let pts: Vec<Point3> = points
                .iter()
                .map(|p| Point3::new(p[0], p[1], p[2]))
                .collect();
            let c = NurbsCurve::create_rational(&pts, *degree, knots, weights, false).unwrap();
            let bs = Bs3::from_nurbs(&c);
            for &(pos, guess, bits) in *queries {
                let got = match guess {
                    Some(g) => perp_param(&c, pos, g, periodic),
                    None => super::super::spline_foot::start_param(&bs, pos)
                        .and_then(|t| perp_param(&c, pos, t, periodic)),
                };
                if got.map(f64::to_bits) != Some(bits) {
                    wrong.push((degree, pos, guess, got, f64::from_bits(bits)));
                }
            }
        }
        assert!(wrong.is_empty(), "{} wrong: {wrong:#?}", wrong.len());
    }
}
