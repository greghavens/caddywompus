//! Lengths along the kernel's curves, the parameter a given length away, and the foot of the
//! perpendicular from a point.
//!
//! - **Straight:** the length from `a` to `b` is `(b − a)·s` for the parameter scale `s`; the
//!   parameter a length `l` on from `a` is `l / s + a`. The parameter of a point is
//!   `((dy·Dy + dx·Dx) + dz·Dz) / s` with `d` the point less the root; its foot is the point at
//!   that parameter held to the curve's subset.
//! - **Ellipse:** a circle (radius ratio 1) works as the straight, with the major radius as the
//!   scale. Otherwise the length is integrated over the quarter turn `[0, π/2]` in 150 steps
//!   of `π/300`, each by three-point Gauss–Legendre on the speed `√((cos t·r)² + sin² t)` (the
//!   major radius taken out); a parameter inside a step takes the part of the step's integral
//!   that the quadratic through the step's half and whole integrals gives. Parameters are
//!   first brought into `(−π/2, π/2]` by whole half turns (the speed's period), each half turn
//!   counting twice the quarter-turn integral; negative parameters count by symmetry.
//! - **Both:** a length that runs past a bounded end of a non-periodic curve stops there; the
//!   length actually covered is reported with the parameter.

use super::curve::{KernelCurve, SplineForm};
use super::cvec::{RESABS, RESNOR, len_sq};
use super::interval::{Bounds, Interval};
use super::periodic::{MapSetting, map_near_target};
use std::f64::consts::PI;

/// The step of the ellipse length integration, `π/300`.
const STEP: f64 = 0.010471975511965976;
/// The number of steps over a quarter turn.
const STEPS: i32 = 150;
/// How near a start parameter must be to the curve's range for a length to be measured.
const RANGE_TOL: f64 = 1e-11;

fn v(a: &cw_math::Vector3) -> [f64; 3] {
    [a.x, a.y, a.z]
}

/// Whether `a` lies within `resabs` of `b`, in each coordinate and in distance.
fn at_point(a: [f64; 3], b: [f64; 3]) -> bool {
    let r = RESABS;
    let (dx, dy, dz) = (a[0] - b[0], a[1] - b[1], a[2] - b[2]);
    dx <= r
        && -r <= dx
        && dy <= r
        && -r <= dy
        && dz <= r
        && -r <= dz
        && r * r >= dy * dy + dx * dx + dz * dz
}

fn bounded_below(i: &Interval) -> bool {
    matches!(i.bounds, Bounds::Both | Bounds::Below)
}

fn bounded_above(i: &Interval) -> bool {
    matches!(i.bounds, Bounds::Both | Bounds::Above)
}

/// The three-point Gauss–Legendre integral of the ellipse speed (major radius taken out) over
/// `[a, b]` for the radius ratio `r`.
fn gauss(a: f64, b: f64, r: f64) -> f64 {
    let m = (a + b) * 0.5;
    let d = (b - a) * 0.77459666924148 * 0.5;
    let speed = |t: f64| {
        let (s, c) = (cw_math::libm::sin(t), cw_math::libm::cos(t));
        let cr = c * r;
        (cr * cr + s * s).sqrt()
    };
    let f1 = speed(m - d);
    let f2 = speed(m);
    let f3 = speed(d + m);
    (f3 * 5.0 + (f2 * 8.0 + f1 * 5.0)) / 9.0 * ((b - a) * 0.5)
}

/// The part of a step's integral `full` up to the fraction `f` of the step, from the
/// quadratic through the integral `half` over its first half.
fn part(half: f64, full: f64, f: f64) -> f64 {
    if RESNOR > f.abs() {
        return 0.0;
    }
    if RESNOR > (f - 1.0).abs() {
        return full;
    }
    let c = (full + full) - half * 4.0;
    ((full - c) + c * f) * f
}

/// The length of an ellipse of major radius `major` and radius ratio `ratio` from `a` to `b`,
/// with twice the quarter-turn integral in `full` when it is asked for.
fn ellipse_length(major: f64, ratio: f64, a: f64, b: f64, full: Option<&mut f64>) -> Option<f64> {
    if ratio == 1.0 {
        return Some(major * (b - a));
    }
    let (mut a, mut b) = (a, b);
    let ka = map_near_target(0.0, &mut a, PI, MapSetting::AboveLoOpen)?;
    let kb = map_near_target(0.0, &mut b, PI, MapSetting::AboveLoOpen)?;
    let dk = ka - kb;
    let neg_a = 0.0 > a;
    if neg_a {
        a = -a;
    }
    let neg_b = 0.0 > b;
    if neg_b {
        b = -b;
    }
    let (mut sum, mut la, mut lb) = (0.0, 0.0, 0.0);
    let (mut done_a, mut done_b) = (false, false);
    let mut i = 1;
    let mut early = false;
    while i <= STEPS {
        let hi = f64::from(i) * STEP;
        let lo = hi - STEP;
        let seg = gauss(lo, hi, ratio);
        sum += seg;
        if !done_a && hi > a {
            let f = (a - lo) / STEP;
            let half = gauss(lo, (lo + hi) * 0.5, ratio);
            la = part(half, seg, f) + (sum - seg);
            done_a = true;
            if dk == 0.0 && done_b && full.is_none() {
                early = true;
                break;
            }
        }
        if !done_b && hi > b {
            let f = (b - lo) / STEP;
            let half = gauss(lo, (lo + hi) * 0.5, ratio);
            lb = part(half, seg, f) + (sum - seg);
            done_b = true;
            if dk == 0.0 && done_a && full.is_none() {
                early = true;
                break;
            }
        }
        i += 1;
    }
    if !early {
        if !done_a {
            la = sum;
        }
        if !done_b {
            lb = sum;
        }
    }
    if neg_a {
        la = -la;
    }
    if neg_b {
        lb = -lb;
    }
    let mut res = lb - la;
    if i >= STEPS {
        let whole = sum + sum;
        res += whole * dk;
        if let Some(f) = full {
            *f = whole;
        }
    }
    Some(major * res)
}

/// The parameter `len` on from `start` along an ellipse (not a circle), before the end checks.
fn ellipse_length_param(major: f64, ratio: f64, start: f64, len: f64) -> Option<f64> {
    let mut full = 0.0;
    let l0 = ellipse_length(major, ratio, 0.0, start, Some(&mut full))?;
    let mut t = (len + l0) / major;
    let k = map_near_target(0.0, &mut t, full, MapSetting::Closed)?;
    let neg = 0.0 > t;
    if neg {
        t = -t;
    }
    let mut sum = 0.0;
    let mut res = f64::from(STEPS) * STEP;
    for i in 1..=STEPS {
        let hi = f64::from(i) * STEP;
        let lo = hi - STEP;
        let seg = gauss(lo, hi, ratio);
        sum += seg;
        if sum >= t {
            let rem = t - (sum - seg);
            let frac = if RESNOR > rem.abs() {
                0.0
            } else if RESNOR > (rem - seg).abs() {
                1.0
            } else {
                let half = gauss(lo, (lo + hi) * 0.5, ratio);
                let c = (seg + seg) - half * 4.0;
                let b = seg - c;
                if RESABS * RESABS > c.abs() {
                    if seg.abs() > RESABS * RESABS {
                        rem / b
                    } else {
                        0.0
                    }
                } else {
                    let disc = c * 4.0 * rem + b * b;
                    if 0.0 > disc {
                        0.0
                    } else {
                        let s = disc.sqrt();
                        let f = (s - b) / (c + c);
                        if f < 0.0 || 1.0 < f {
                            (-b - s) / (c + c)
                        } else {
                            f
                        }
                    }
                }
            };
            res = frac * STEP + lo;
            break;
        }
    }
    if neg {
        res = -res;
    }
    Some(-k * PI + res)
}

/// What the start of a length measurement settles before the curve's own arithmetic: the
/// start held to the curve's range, and the answer when the length reaches or passes an end
/// (or is zero, or starts off the curve).
struct Pre {
    start: f64,
    /// The parameter and the length covered when already settled.
    settled: Option<(f64, f64)>,
    /// The length to the end the measurement runs towards, when that end is bounded.
    to_end: f64,
}

impl KernelCurve {
    fn length_pre(&self, start: f64, len: f64) -> Option<Pre> {
        let mut pre = Pre {
            start,
            settled: None,
            to_end: 0.0,
        };
        if self.periodic() {
            return Some(pre);
        }
        let r = self.param_range();
        if !r.contains(start, RANGE_TOL) || len == 0.0 {
            pre.settled = Some((start, 0.0));
            return Some(pre);
        }
        if bounded_above(&r) && r.hi < pre.start {
            pre.start = r.hi;
        }
        if bounded_below(&r) && pre.start < r.lo {
            pre.start = r.lo;
        }
        if len <= 0.0 {
            if bounded_below(&r) {
                let d = self.length(pre.start, r.lo)?;
                pre.to_end = d;
                if len < d + RANGE_TOL {
                    pre.settled = Some((r.lo, d));
                }
            }
        } else if bounded_above(&r) {
            let d = self.length(pre.start, r.hi)?;
            pre.to_end = d;
            if d - RANGE_TOL < len {
                pre.settled = Some((r.hi, d));
            }
        }
        Some(pre)
    }

    fn length_post(&self, start: f64, len: f64, result: f64, to_end: f64) -> (f64, f64) {
        if self.periodic() {
            return (result, len);
        }
        let r = self.param_range();
        let (end, toward) = if bounded_above(&r) && result > r.hi {
            (r.hi, len > 0.0)
        } else if bounded_below(&r) && r.lo > result {
            (r.lo, 0.0 > len)
        } else {
            return (result, len);
        };
        if toward { (end, to_end) } else { (start, 0.0) }
    }

    /// The length along the curve from parameter `a` to `b` (negative when `b < a`). `None`
    /// where the kernel reports an error, and for a periodic or rational spline, whose
    /// length is not worked out here yet.
    pub fn length(&self, a: f64, b: f64) -> Option<f64> {
        match self {
            Self::Straight { scale, .. } => Some((b - a) * scale),
            Self::Ellipse { major, ratio, .. } => {
                ellipse_length(len_sq(v(major)).sqrt(), *ratio, a, b, None)
            }
            // A spline curve is measured along its spline (its own for an exact spline, its
            // approximation otherwise); a curve without one has length 0.
            Self::Spline { .. } | Self::Evaluated { .. } => match self.span_spline() {
                Some(bs) => super::spline_length::param_length(&bs, a, b),
                None => Some(0.0),
            },
        }
    }

    /// The parameter `len` along the curve from `start` (backwards for a negative length),
    /// and the length actually covered: a length that runs past a bounded end stops at it.
    /// `None` where the kernel reports an error, and for a periodic or rational spline.
    pub fn length_param(&self, start: f64, len: f64) -> Option<(f64, f64)> {
        let (major, ratio) = match self {
            Self::Straight { scale, .. } => (*scale, 1.0),
            Self::Ellipse { major, ratio, .. } => (len_sq(v(major)).sqrt(), *ratio),
            Self::Spline { .. } | Self::Evaluated { .. } => {
                let pre = self.length_pre(start, len)?;
                if let Some(s) = pre.settled {
                    return Some(s);
                }
                // Along the curve's spline; a curve without one stays at parameter 0.
                let result = match self.span_spline() {
                    Some(bs) => super::spline_length::length_param(&bs, pre.start, len)?,
                    None => 0.0,
                };
                return Some(self.length_post(pre.start, len, result, pre.to_end));
            }
        };
        let pre = self.length_pre(start, len)?;
        if let Some(s) = pre.settled {
            return Some(s);
        }
        let result = if ratio == 1.0 {
            len / major + pre.start
        } else {
            ellipse_length_param(major, ratio, pre.start, len)?
        };
        Some(self.length_post(pre.start, len, result, pre.to_end))
    }

    /// The parameter of `pos`, a point on or near the curve. `None` for the curves whose
    /// parameters are not worked out here, or where the kernel reports an error.
    pub fn param_of(&self, pos: [f64; 3]) -> Option<f64> {
        match self {
            Self::Straight {
                root,
                direction: d,
                scale,
                ..
            } => {
                let t =
                    ((pos[1] - root.y) * d.y + (pos[0] - root.x) * d.x + (pos[2] - root.z) * d.z)
                        / scale;
                t.is_finite().then_some(t)
            }
            _ => None,
        }
    }

    /// The foot of the perpendicular from `pos` to the curve, near the parameter `guess` when
    /// given: its parameter, point, unit tangent and curvature. `None` for the curves whose
    /// feet are not worked out here, or where the kernel reports an error.
    pub fn point_perp(&self, pos: [f64; 3], guess: Option<f64>) -> Option<CurvePerp> {
        match self {
            Self::Ellipse { .. } => super::ellipse_perp::point_perp(self, pos, guess),
            Self::Straight {
                direction, subset, ..
            } => {
                let t = self.param_of(pos)?;
                let mut c = t;
                if bounded_below(subset) && subset.lo > t {
                    c = subset.lo;
                } else if bounded_above(subset) && subset.hi < t {
                    c = subset.hi;
                }
                Some(CurvePerp {
                    param: c,
                    foot: self.eval_position(c)?,
                    tangent: [direction.x, direction.y, direction.z],
                    curvature: [0.0; 3],
                })
            }
            // An exact spline: the spline's own search, from the guess or else from the
            // start it chooses itself. On a periodic spline (form 2) on a subset, the foot
            // moves by whole periods to just above the subset's lower end and just below its
            // upper end (each widened by `1e-11`); still outside the subset (within
            // `resabs`), it goes to the upper end when at or below the subset's middle less
            // half a period, else to the lower end. Otherwise a foot outside the curve's
            // subset moves to the end below it or else to the end above; without a guess on
            // a closed spline (form 1), a foot at the spline's start point moves instead to
            // the subset end nearer its own end of the spline's range.
            Self::Spline {
                curve,
                subset,
                form,
            } => {
                if curve.is_periodic() {
                    return None;
                }
                let start = match guess {
                    Some(g) => g,
                    None => super::spline_foot::start_param(
                        &super::spline_curve::Bs3::from_nurbs(curve),
                        pos,
                    )?,
                };
                let periodic = *form == SplineForm::Periodic;
                let mut t = super::spline_curve::perp_param(curve, pos, start, periodic)?;
                if periodic && subset.bounds != Bounds::Neither {
                    let k = curve.knots();
                    let p = curve.degree();
                    let period = Interval::new(k[p], k[k.len() - p - 1]).length();
                    let mut e = t;
                    if bounded_below(subset) {
                        super::periodic::up_to(subset.lo - 1e-11, &mut e, period)?;
                    }
                    if bounded_above(subset) {
                        super::periodic::down_to(subset.hi + 1e-11, &mut e, period)?;
                    }
                    t = if subset.contains(e, RESABS) {
                        e
                    } else if e <= subset.mid_pt() - period * 0.5 {
                        subset.hi
                    } else {
                        subset.lo
                    };
                    let d = self.evaluate(t, 1, 0)?;
                    return Some(CurvePerp {
                        param: t,
                        foot: d.point,
                        tangent: super::cvec::normalise(d.derivs[0]),
                        curvature: self.eval_curvature(t),
                    });
                }
                let outside = (bounded_below(subset) && subset.lo > t)
                    || (bounded_above(subset) && t > subset.hi);
                if outside {
                    let k = curve.knots();
                    let p = curve.degree();
                    let (lo, hi) = (k[p], k[k.len() - p - 1]);
                    let at_seam = guess.is_none()
                        && *form == SplineForm::Closed
                        && at_point(
                            super::spline_curve::evaluate(curve, t, 0)?[0],
                            super::spline_curve::evaluate(curve, lo, 0)?[0],
                        );
                    t = if at_seam {
                        if hi - subset.hi > subset.lo - lo {
                            subset.lo
                        } else {
                            subset.hi
                        }
                    } else if bounded_below(subset) && t < subset.lo {
                        subset.lo
                    } else {
                        subset.hi
                    };
                }
                let d = self.evaluate(t, 1, 0)?;
                Some(CurvePerp {
                    param: t,
                    foot: d.point,
                    tangent: super::cvec::normalise(d.derivs[0]),
                    curvature: self.eval_curvature(t),
                })
            }
            Self::Evaluated { .. } => None,
        }
    }
}

/// The foot of a perpendicular on a curve.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CurvePerp {
    /// The foot's parameter.
    pub param: f64,
    /// The foot.
    pub foot: [f64; 3],
    /// The unit tangent there.
    pub tangent: [f64; 3],
    /// The curvature vector there.
    pub curvature: [f64; 3],
}

#[cfg(test)]
mod tests {
    use super::*;
    use cw_math::{Point3, Vector3};

    fn ellipse(ratio: f64, subset: Interval) -> KernelCurve {
        KernelCurve::Ellipse {
            centre: Point3::new(0.0, 0.0, 0.0),
            normal: Vector3::new(0.0, 0.0, 1.0),
            major: Vector3::new(2.0, 0.0, 0.0),
            ratio,
            subset,
        }
    }

    #[test]
    fn straight_length_and_param() {
        let c = KernelCurve::Straight {
            root: Point3::new(1.0, 0.0, 0.0),
            direction: Vector3::new(0.0, 1.0, 0.0),
            scale: 2.0,
            subset: Interval::new(0.0, 5.0),
        };
        assert_eq!(c.length(1.0, 3.0), Some(4.0));
        assert_eq!(c.length_param(1.0, 4.0), Some((3.0, 4.0)));
        // Past the upper end: stops there, covering the length to it.
        assert_eq!(c.length_param(1.0, 100.0), Some((5.0, 8.0)));
        // Back past the lower end.
        assert_eq!(c.length_param(1.0, -100.0), Some((0.0, -2.0)));
        // Zero length, or a start off the curve: the start, no length.
        assert_eq!(c.length_param(1.0, 0.0), Some((1.0, 0.0)));
        assert_eq!(c.length_param(9.0, 1.0), Some((9.0, 0.0)));
        let f = c.point_perp([7.0, 4.0, 3.0], None).unwrap();
        assert_eq!(f.param, 2.0);
        assert_eq!(f.foot, [1.0, 4.0, 0.0]);
        assert_eq!(f.tangent, [0.0, 1.0, 0.0]);
        // Held to the subset.
        assert_eq!(c.point_perp([0.0, -9.0, 0.0], None).unwrap().param, 0.0);
        assert_eq!(c.point_perp([0.0, 99.0, 0.0], None).unwrap().param, 5.0);
    }

    #[test]
    fn circle_length_is_radius_times_angle() {
        let c = ellipse(1.0, Interval::unbounded());
        assert_eq!(c.length(0.0, 1.0), Some(2.0));
        assert_eq!(c.length_param(0.5, 2.0), Some((1.5, 2.0)));
    }

    #[test]
    fn ellipse_perimeter_and_inverse() {
        // Major 2, minor 1: perimeter 9.688448220547675.
        let c = ellipse(0.5, Interval::unbounded());
        let quarter = c.length(0.0, PI / 2.0).unwrap();
        assert!(
            (quarter * 4.0 - 9.688448220547675).abs() < 1e-9,
            "{quarter}"
        );
        let whole = c.length(-PI, PI).unwrap();
        assert!((whole - 9.688448220547675).abs() < 1e-9, "{whole}");
        // Symmetric, and adds across half turns.
        let a = c.length(0.3, 2.9).unwrap();
        let b = c.length(-2.9, -0.3).unwrap();
        assert!((a - b).abs() < 1e-12);
        let l = c.length(0.3, 5.0).unwrap();
        let (t, covered) = c.length_param(0.3, l).unwrap();
        assert!((t - 5.0).abs() < 1e-9, "{t}");
        assert_eq!(covered, l);
        let (t, _) = c.length_param(1.0, -c.length(-2.0, 1.0).unwrap()).unwrap();
        assert!((t + 2.0).abs() < 1e-9, "{t}");
    }

    #[test]
    fn bounded_ellipse_stops_at_its_end() {
        let c = ellipse(0.5, Interval::new(0.0, 1.0));
        let to_end = c.length(0.25, 1.0).unwrap();
        assert_eq!(c.length_param(0.25, 50.0), Some((1.0, to_end)));
    }

    #[test]
    fn a_spline_foot_outside_the_subset_moves_to_an_end() {
        use cw_nurbs::NurbsCurve;
        let pts = [
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(1.0, 1.0, 0.0),
            Point3::new(2.0, 1.0, 0.0),
            Point3::new(3.0, 0.0, 0.0),
        ];
        let k = [0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0];
        let curve = NurbsCurve::create_non_rational(&pts, 3, &k, false).unwrap();
        let whole = KernelCurve::Spline {
            curve: curve.clone(),
            subset: Interval::new(0.0, 1.0),
            form: SplineForm::Open,
        };
        let cut = KernelCurve::Spline {
            curve,
            subset: Interval::new(0.25, 0.75),
            form: SplineForm::Open,
        };
        // Near the start: the foot on the whole curve is below 0.25.
        let pos = [0.1, -0.2, 0.0];
        let t = whole.point_perp(pos, Some(0.5)).unwrap().param;
        assert!(t < 0.25);
        assert_eq!(cut.point_perp(pos, Some(0.5)).unwrap().param, 0.25);
        // Near the end: above 0.75, so the end above.
        let pos = [2.9, -0.2, 0.0];
        assert_eq!(cut.point_perp(pos, Some(0.5)).unwrap().param, 0.75);
        // No guess: the spline's own start, then the same move to the end above.
        assert_eq!(cut.point_perp(pos, None).unwrap().param, 0.75);
    }

    #[test]
    fn without_a_guess_a_foot_at_the_start_of_a_closed_spline_moves_to_the_nearer_end() {
        use cw_nurbs::NurbsCurve;
        let pts = [
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(1.0, 2.0, 0.0),
            Point3::new(2.0, -1.0, 0.0),
            Point3::new(0.0, 0.0, 0.0),
        ];
        let k = [0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0];
        let curve = NurbsCurve::create_non_rational(&pts, 3, &k, false).unwrap();
        let subset = Interval::new(0.3, 0.9);
        let open = KernelCurve::Spline {
            curve: curve.clone(),
            subset,
            form: SplineForm::Open,
        };
        let closed = KernelCurve::Spline {
            curve,
            subset,
            form: SplineForm::Closed,
        };
        let pos = [0.0, 0.0, 0.0];
        // The foot is the start point, at parameter 0, below the subset.
        assert_eq!(open.point_perp(pos, None).unwrap().param, 0.3);
        // On a closed spline it is also the end point: the subset's upper end is nearer the
        // end of the range (0.1 from it, against 0.3 for the lower end).
        assert_eq!(closed.point_perp(pos, None).unwrap().param, 0.9);
        // With a guess the closed form plays no part.
        assert_eq!(closed.point_perp(pos, Some(0.0)).unwrap().param, 0.3);
    }
}
