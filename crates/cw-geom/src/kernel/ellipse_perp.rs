//! The foot of the perpendicular from a point to an ellipse, and an ellipse's parameter of a
//! point, as the kernel finds them.
//!
//! - **Parameter of a point** (`param_central`): the point less the centre, its normal part
//!   taken off (when that leaves nothing within `1e-11`, the minor direction `N × M` stands
//!   in), gives `t = atan2(Y, X)` with `X` its component along the major axis and `Y` along
//!   `N × M` divided by the radius ratio; `t` is taken into the turn about the middle of a
//!   bounded subset (`[−π, π)` otherwise).
//! - **A point on the axis** (in-plane offset within `resabs`): every foot is as near; the
//!   guess (mapped to the nearest quarter turn unless a circle), the subset's middle on a
//!   bounded subset (for an ellipse the quarter turn nearest it inside the subset, else the
//!   half turn), or `π/2`; held to the subset.
//! - **Circle:** the offset scaled to the radius gives the foot; on a bounded subset the
//!   opposite point is taken when only it lies in the subset, or when both do and it is
//!   nearer the guess; when neither does, the nearer end. Unbounded, a guess half a turn
//!   from the foot's parameter picks the opposite point.
//! - **Ellipse:** up to six attempts of 200 Newton steps on `(X − P(t))·P′(t) = 0` from
//!   starting parameters taken alternately from the guess and from the point's angle (blended
//!   with its offset along the major axis when that lies within `1 − r²` of the radius). From
//!   the third attempt a bracketing search steps out by `0.1` (shrinking tenfold to `10⁻⁴`)
//!   for a sign change first; the last two attempts drop the second-derivative term. A step
//!   is taken only while it is under `π/8` times the slope, otherwise the parameter moves by
//!   `±0.1`; the search ends when the distance's component along the tangent is under
//!   `resabs/1000` or a step is under `1e-10`. A foot outside a bounded subset moves to the
//!   nearer end.

// The kernel's comparisons are negated ones in places, and NaN goes where they send it.
#![allow(clippy::neg_cmp_op_on_partial_ord)]

use cw_math::libm;

use super::curve::KernelCurve;
use super::curve_length::CurvePerp;
use super::cvec::{RESABS, RESNOR, is_zero, normalise};
use super::interval::{Bounds, Interval};
use super::periodic::{MapSetting, map_into_interval, map_into_range};
use std::f64::consts::{FRAC_PI_2, FRAC_PI_8, PI, TAU};

type V = [f64; 3];

/// The tolerance a point's in-plane offset must exceed for its parameter to be read from it.
const PARAM_TOL: f64 = 1e-11;
/// How near a circle's foot parameter must lie to a bounded subset to count as inside.
const SUBSET_TOL: f64 = 1e-11;

fn v(a: &cw_math::Vector3) -> V {
    [a.x, a.y, a.z]
}

fn p(a: &cw_math::Point3) -> V {
    [a.x, a.y, a.z]
}

/// An ellipse's centre, normal, major axis, radius ratio and subset.
struct Ell {
    c: V,
    n: V,
    m: V,
    r: f64,
    s: Interval,
}

fn bounded_below(i: &Interval) -> bool {
    matches!(i.bounds, Bounds::Both | Bounds::Below)
}

fn bounded_above(i: &Interval) -> bool {
    matches!(i.bounds, Bounds::Both | Bounds::Above)
}

/// The angle `t` taken into the turn about the middle of a bounded `subset` (`[−π, π)`
/// otherwise), both ends lowered by `1e-10`. With a `guess` on a subset a whole turn long, an
/// angle at the low end moves up a turn when the guess lies in the upper half, and one at the
/// high end down a turn when the guess lies in the lower half.
fn map_angle(t: f64, subset: &Interval, guess: Option<f64>) -> Option<f64> {
    let (mut lo, mut hi) = (-PI, PI);
    if subset.bounds == Bounds::Both {
        let m = subset.mid_pt();
        lo = m - PI;
        hi = PI + m;
    }
    let mut t = t;
    map_into_range(
        lo - RESNOR,
        hi - RESNOR,
        &mut t,
        TAU,
        MapSetting::OutsideHiOpen,
    )?;
    if let Some(g) = guess
        && RESNOR > (subset.length() - TAU).abs()
    {
        let m = subset.mid_pt();
        if RESNOR > (t - lo).abs() && g > m - RESNOR {
            return Some(t + TAU);
        }
        if RESNOR > (t - hi).abs() {
            if m - RESNOR > g {
                return Some(t + -TAU);
            }
            return Some(t);
        }
    }
    Some(t)
}

/// `t` taken by whole periods `per` into the period centred on `centre`, and then, for a
/// bounded `subset`, into the subset when that lands within `resabs` of it.
fn map_near(t: f64, per: f64, centre: f64, subset: &Interval) -> Option<f64> {
    let mut t = t;
    map_into_interval(centre - per * 0.5, per * 0.5 + centre, &mut t, per)?;
    if subset.bounds == Bounds::Both {
        let mut t2 = t;
        map_into_interval(subset.lo, subset.hi, &mut t2, per)?;
        if subset.contains(t2, RESABS) {
            return Some(t2);
        }
    }
    Some(t)
}

impl Ell {
    /// The minor axis `(N × M)·r`, each component a difference of products times `r`.
    fn minor(&self) -> V {
        let (n, m, r) = (self.n, self.m, self.r);
        [
            (m[2] * n[1] - m[1] * n[2]) * r,
            (m[0] * n[2] - n[0] * m[2]) * r,
            (n[0] * m[1] - m[0] * n[1]) * r,
        ]
    }

    /// The point and its first and second derivatives at `t`.
    fn eval(&self, t: f64) -> (V, V, V) {
        let mi = self.minor();
        let (s, c) = (libm::sin(t), libm::cos(t));
        let ms = [mi[0] * s, mi[1] * s, mi[2] * s];
        let m = self.m;
        (
            [
                m[0] * c + self.c[0] + ms[0],
                m[1] * c + self.c[1] + ms[1],
                m[2] * c + self.c[2] + ms[2],
            ],
            [
                mi[0] * c - s * m[0],
                mi[1] * c - s * m[1],
                mi[2] * c - s * m[2],
            ],
            [-c * m[0] - ms[0], -c * m[1] - ms[1], -c * m[2] - ms[2]],
        )
    }

    /// `X − C` with its normal part taken off.
    fn in_plane(&self, x: V) -> V {
        let (c, n) = (self.c, self.n);
        let d = [x[0] - c[0], x[1] - c[1], x[2] - c[2]];
        let h = (n[1] * d[1] + n[0] * d[0]) + n[2] * d[2];
        [d[0] - n[0] * h, d[1] - n[1] * h, d[2] - h * n[2]]
    }

    /// The parameter of `x` with no guess (`param_central`).
    fn param_central(&self, x: V) -> Option<f64> {
        let mut d = self.in_plane(x);
        if is_zero(d, PARAM_TOL) {
            let (n, m) = (self.n, self.m);
            d = [
                m[2] * n[1] - m[1] * n[2],
                m[0] * n[2] - n[0] * m[2],
                n[0] * m[1] - m[0] * n[1],
            ];
        }
        let (n, m) = (self.n, self.m);
        let xx = (m[1] * d[1] + m[0] * d[0]) + m[2] * d[2];
        let yy = ((n[1] * m[2] - n[2] * m[1]) * d[0]
            + (n[2] * m[0] - n[0] * m[2]) * d[1]
            + (n[0] * m[1] - n[1] * m[0]) * d[2])
            / self.r;
        if yy == 0.0 && xx == 0.0 {
            return None;
        }
        map_angle(libm::atan2(yy, xx), &self.s, None)
    }

    /// The subset end a parameter outside a bounded subset is held to: the low end when below
    /// it, otherwise the high end.
    fn nearer_end(&self, t: f64) -> f64 {
        if bounded_below(&self.s) && self.s.lo > t {
            self.s.lo
        } else {
            self.s.hi
        }
    }

    fn perp(&self, curve: &KernelCurve, x: V, guess: Option<f64>) -> Option<CurvePerp> {
        let d = self.in_plane(x);
        if is_zero(d, RESABS) {
            return self.on_axis(curve, guess);
        }
        if self.r == 1.0 {
            return self.circle(d, guess);
        }
        self.general(x, guess)
    }

    /// The foot from a point on the axis.
    fn on_axis(&self, curve: &KernelCurve, guess: Option<f64>) -> Option<CurvePerp> {
        let s = &self.s;
        let mut t = match guess {
            Some(g) if self.r == 1.0 => g,
            Some(g) => map_near(0.0, FRAC_PI_2, g, s)?,
            None if s.bounds == Bounds::Both => {
                let m = s.mid_pt();
                if self.r == 1.0 {
                    m
                } else {
                    let t1 = map_near(FRAC_PI_2, PI, m, s)?;
                    if s.contains(t1, RESABS) {
                        t1
                    } else {
                        let t2 = map_near(0.0, PI, m, s)?;
                        if s.contains(t2, RESABS) { t2 } else { t1 }
                    }
                }
            }
            None => map_angle(FRAC_PI_2, s, None)?,
        };
        if s.bounds == Bounds::Both {
            if bounded_below(s) && s.lo > t {
                t = s.lo;
            } else if bounded_above(s) && t > s.hi {
                t = s.hi;
            }
        }
        let (foot, d1, _) = self.eval(t);
        Some(CurvePerp {
            param: t,
            foot,
            tangent: normalise(d1),
            curvature: curve.eval_curvature(t),
        })
    }

    /// The foot on a circle from the in-plane offset `d`.
    fn circle(&self, d: V, guess: Option<f64>) -> Option<CurvePerp> {
        let m = self.m;
        let k = (((m[0] * m[0] + m[1] * m[1]) + m[2] * m[2])
            / ((d[1] * d[1] + d[0] * d[0]) + d[2] * d[2]))
            .sqrt();
        let mut d = [d[0] * k, d[1] * k, d[2] * k];
        let c = self.c;
        let s = &self.s;
        let neg = |d: V| [-d[0], -d[1], -d[2]];
        // The foot's parameter is always asked for here.
        let mut t = self.param_central([d[0] + c[0], d[1] + c[1], d[2] + c[2]])?;
        if s.bounds == Bounds::Both {
            let t2 = self.param_central([c[0] - d[0], c[1] - d[1], c[2] - d[2]])?;
            let in1 = s.contains(t, SUBSET_TOL);
            let in2 = s.contains(t2, SUBSET_TOL);
            if !in1 && in2 {
                d = neg(d);
                t = t2;
            } else if !in1 || in2 {
                if let Some(g) = guess
                    && (g - t).abs() > (g - t2).abs()
                {
                    d = neg(d);
                    t = t2;
                }
                if !in1 {
                    t = self.nearer_end(t);
                    let (f, _, _) = self.eval(t);
                    d = [f[0] - c[0], f[1] - c[1], f[2] - c[2]];
                }
            }
        } else if let Some(g) = guess {
            let ta = map_near(t, TAU, g, s)?;
            let tb = map_near(t, PI, g, s)?;
            if tb != ta {
                d = neg(d);
            }
            t = tb;
        }
        let n = self.n;
        let tangent = normalise([
            d[2] * n[1] - d[1] * n[2],
            d[0] * n[2] - d[2] * n[0],
            d[1] * n[0] - d[0] * n[1],
        ]);
        let l2 = (d[1] * d[1] + d[0] * d[0]) + d[2] * d[2];
        Some(CurvePerp {
            param: t,
            foot: [d[0] + c[0], d[1] + c[1], d[2] + c[2]],
            tangent,
            curvature: [-d[0] / l2, -d[1] / l2, -d[2] / l2],
        })
    }

    /// The angle a search starts from when not starting from the guess.
    fn start_angle(&self, x: V, guess: Option<f64>) -> Option<f64> {
        let d = self.in_plane(x);
        let (n, m, c, r) = (self.n, self.m, self.c, self.r);
        let a = (d[0] * m[0] + d[1] * m[1]) + d[2] * m[2];
        let b = ((n[2] * m[0] - n[0] * m[2]) * d[1]
            + (n[1] * m[2] - n[2] * m[1]) * d[0]
            + (n[0] * m[1] - n[1] * m[0]) * d[2])
            / r;
        if b == 0.0 && a == 0.0 {
            return None;
        }
        let mut t0 = libm::atan2(b, a);
        let q = [x[0] - c[0], x[1] - c[1], x[2] - c[2]];
        let s = ((m[1] * q[1] + m[0] * q[0]) + m[2] * q[2])
            / ((m[0] * m[0] + m[1] * m[1]) + m[2] * m[2]);
        let r2 = r * r;
        if s.abs() < 1.0 - r2 {
            let mut cc = (1.0 - s * s).sqrt();
            let w = (n[2] * m[0] - n[0] * m[2]) * q[1]
                + (n[1] * m[2] - n[2] * m[1]) * q[0]
                + (n[0] * m[1] - n[1] * m[0]) * q[2];
            if 0.0 > w {
                cc = -cc;
            }
            if cc == 0.0 && s == 0.0 {
                return None;
            }
            let angle = libm::atan2(cc, s);
            t0 = (1.0 - r2) * angle + t0 * r2;
        }
        map_angle(t0, &self.s, guess)
    }

    /// `(X − P(t))·P′(t)`.
    fn slope(&self, x: V, t: f64) -> f64 {
        let (q, d, _) = self.eval(t);
        ((x[1] - q[1]) * d[1] + (x[0] - q[0]) * d[0]) + (x[2] - q[2]) * d[2]
    }

    /// The foot on a non-circular ellipse.
    #[allow(clippy::too_many_lines)]
    fn general(&self, x: V, guess: Option<f64>) -> Option<CurvePerp> {
        let tol = RESABS * 0.001;
        let mut stage = 0;
        let mut t = 0.0;
        let (mut q, mut d1, mut d2) = ([0.0; 3], [0.0; 3], [0.0; 3]);
        let mut u = [0.0; 3];
        'stages: while stage < 6 {
            if stage % 2 == 0 {
                match guess {
                    Some(g) => t = g,
                    None => {
                        stage += 1;
                        continue;
                    }
                }
            } else {
                t = self.start_angle(x, guess)?;
            }
            let mut step = 0.1;
            if stage >= 2 {
                let f0 = self.slope(x, t);
                let (mut tp, mut tm) = (t, t);
                for _ in 0..200 {
                    tp += step;
                    let fp = self.slope(x, tp);
                    tm -= step;
                    let fm = self.slope(x, tm) * f0;
                    let fp = fp * f0;
                    if !(0.0 >= fp) {
                        if 0.0 >= fm {
                            t = step * 0.5 + tm;
                            break;
                        }
                    } else if !(0.0 >= fm) {
                        step *= 0.5;
                        t = tp - step;
                        break;
                    } else if 0.0001 > step {
                        t = step * 0.5 + tm;
                        break;
                    } else {
                        tp -= step;
                        tm += step;
                        step *= 0.1;
                    }
                }
            }
            let mut done = false;
            for _ in 0..200 {
                (q, d1, d2) = self.eval(t);
                let rr = [x[0] - q[0], x[1] - q[1], x[2] - q[2]];
                u = normalise(d1);
                if done {
                    break 'stages;
                }
                let g = (u[0] * rr[0] + u[1] * rr[1]) + u[2] * rr[2];
                if tol > g.abs() {
                    break 'stages;
                }
                let mut den = (d1[1] * d1[1] + d1[0] * d1[0]) + d1[2] * d1[2];
                if stage <= 3 {
                    den -= (d2[1] * rr[1] + d2[0] * rr[0]) + d2[2] * rr[2];
                }
                let num = (d1[1] * rr[1] + d1[0] * rr[0]) + d1[2] * rr[2];
                if den.abs() * FRAC_PI_8 > num.abs() {
                    let dt = num / den;
                    t += dt;
                    done = !(dt.abs() > RESNOR);
                } else if (0.0 > num) == (0.0 > den) {
                    t += 0.1;
                } else {
                    t += -0.1;
                }
            }
            stage += 1;
        }
        let s = &self.s;
        if s.bounds == Bounds::Both && !s.contains(t, 0.0) {
            t = self.nearer_end(t);
            (q, d1, d2) = self.eval(t);
            u = normalise(d1);
        }
        let (a, b) = (d1, d2);
        let l2 = (a[1] * a[1] + a[0] * a[0]) + a[2] * a[2];
        let c = [
            a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0],
        ];
        let l4 = l2 * l2;
        let curvature = [
            (c[1] * a[2] - c[2] * a[1]) / l4,
            (c[2] * a[0] - c[0] * a[2]) / l4,
            (c[0] * a[1] - c[1] * a[0]) / l4,
        ];
        if guess.is_none() {
            t = map_angle(t, s, None)?;
        }
        Some(CurvePerp {
            param: t,
            foot: q,
            tangent: u,
            curvature,
        })
    }
}

/// The foot of the perpendicular from `x` to the ellipse `curve`, near the parameter `guess`
/// when given. `None` where the kernel reports an error or `curve` is not an ellipse.
pub(crate) fn point_perp(curve: &KernelCurve, x: V, guess: Option<f64>) -> Option<CurvePerp> {
    let KernelCurve::Ellipse {
        centre,
        normal,
        major,
        ratio,
        subset,
    } = curve
    else {
        return None;
    };
    Ell {
        c: p(centre),
        n: v(normal),
        m: v(major),
        r: *ratio,
        s: *subset,
    }
    .perp(curve, x, guess)
}

#[cfg(test)]
mod tests {
    use super::*;
    use cw_math::{Point3, Vector3};

    fn ellipse(ratio: f64, subset: Interval) -> KernelCurve {
        KernelCurve::Ellipse {
            centre: Point3::new(1.0, 2.0, 0.0),
            normal: Vector3::new(0.0, 0.0, 1.0),
            major: Vector3::new(3.0, 0.0, 0.0),
            ratio,
            subset,
        }
    }

    fn dist(a: V, b: V) -> f64 {
        ((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2) + (a[2] - b[2]).powi(2)).sqrt()
    }

    #[test]
    fn feet_on_an_ellipse_are_perpendicular_and_nearest() {
        let c = ellipse(0.5, Interval::unbounded());
        for x in [
            [5.0, 3.0, 1.0],
            [1.5, 2.2, -2.0],
            [-4.0, -1.0, 0.0],
            [1.0, 9.0, 0.0],
            [2.0, 2.0, 0.0],
        ] {
            let f = c.point_perp(x, None).unwrap();
            let on = c.eval_position(f.param).unwrap();
            assert!(dist(on, f.foot) < 1e-12, "{x:?}");
            let r = [x[0] - f.foot[0], x[1] - f.foot[1], x[2] - f.foot[2]];
            let g = r[0] * f.tangent[0] + r[1] * f.tangent[1] + r[2] * f.tangent[2];
            assert!(g.abs() < 1e-8, "{x:?} {g}");
            // No sampled point is nearer.
            let best = (0..3600)
                .map(|i| dist(x, c.eval_position(f64::from(i) * TAU / 3600.0).unwrap()))
                .fold(f64::INFINITY, f64::min);
            assert!(dist(x, f.foot) <= best + 1e-9, "{x:?}");
            assert!((-PI..PI).contains(&f.param));
        }
    }

    #[test]
    fn feet_on_a_circle() {
        let c = ellipse(1.0, Interval::unbounded());
        let f = c.point_perp([1.0, 7.0, 4.0], None).unwrap();
        assert!(dist(f.foot, [1.0, 5.0, 0.0]) < 1e-15);
        assert!((f.param - FRAC_PI_2).abs() < 1e-15);
        assert!(dist(f.curvature, [0.0, -1.0 / 3.0, 0.0]) < 1e-15);
        assert!(dist(f.tangent, [-1.0, 0.0, 0.0]) < 1e-15);
        // A guess half a turn away picks the opposite point.
        let f = c.point_perp([1.0, 7.0, 0.0], Some(-1.5)).unwrap();
        assert!(dist(f.foot, [1.0, -1.0, 0.0]) < 1e-15, "{f:?}");
        // On a bounded arc missing both points, the nearer end.
        let arc = ellipse(1.0, Interval::new(0.0, 1.0));
        let f = arc.point_perp([1.0, -9.0, 0.0], None).unwrap();
        assert_eq!(f.param, 0.0);
        // Only the opposite point lies on the arc.
        let f = arc.point_perp([-5.0, -1.0, 0.0], None).unwrap();
        assert!(f.param > 0.0 && f.param < 1.0, "{f:?}");
    }

    #[test]
    fn a_point_on_the_axis() {
        let c = ellipse(0.5, Interval::unbounded());
        let f = c.point_perp([1.0, 2.0, 5.0], None).unwrap();
        assert!((f.param - FRAC_PI_2).abs() < 1e-15);
        assert!(dist(f.foot, [1.0, 3.5, 0.0]) < 1e-15);
        let f = c.point_perp([1.0, 2.0, 5.0], Some(3.0)).unwrap();
        assert!((f.param - PI).abs() < 1e-15, "{f:?}");
    }

    #[test]
    fn a_bounded_ellipse_holds_its_foot_to_its_ends() {
        let c = ellipse(0.5, Interval::new(0.5, 1.0));
        let f = c.point_perp([5.0, 2.0, 0.0], None).unwrap();
        assert_eq!(f.param, 0.5);
        let f = c.point_perp([-5.0, 2.5, 0.0], None).unwrap();
        assert_eq!(f.param, 1.0);
    }

    #[test]
    fn map_into_interval_moves_by_whole_periods() {
        let mut t = 7.0;
        assert_eq!(map_into_interval(0.0, TAU, &mut t, TAU), Some(true));
        assert!((t - (7.0 - TAU)).abs() < 1e-15);
        let mut t = -0.5;
        assert_eq!(map_into_interval(0.0, 1.0, &mut t, TAU), Some(false));
        assert_eq!(t, -0.5);
    }
}

#[cfg(test)]
mod recorded {
    use super::*;
    use cw_math::{Point3, Vector3};

    fn hex(s: &str) -> f64 {
        f64::from_bits(u64::from_str_radix(s, 16).unwrap())
    }

    /// Every recorded foot on an ellipse gives the modeler's foot and parameter to the bit,
    /// and the ellipse's own parameter of the point.
    #[test]
    fn recorded_ellipse_feet() {
        let text = include_str!("ellipse_perp_vectors.txt");
        let mut cases = 0;
        for line in text.lines().filter(|l| !l.starts_with('#')) {
            let t: Vec<&str> = line.split(' ').collect();
            assert_eq!(t[0], "P");
            let g = |k: usize| hex(t[1 + k]);
            let curve = KernelCurve::Ellipse {
                centre: Point3::new(g(0), g(1), g(2)),
                normal: Vector3::new(g(3), g(4), g(5)),
                major: Vector3::new(g(6), g(7), g(8)),
                ratio: g(9),
                subset: Interval::unbounded(),
            };
            let x = [g(10), g(11), g(12)];
            let r = point_perp(&curve, x, None).unwrap_or_else(|| panic!("foot of {line}"));
            let want = |i: usize| hex(t[i]).to_bits();
            assert_eq!(
                r.foot.map(f64::to_bits),
                [want(15), want(16), want(17)],
                "foot of {line}"
            );
            assert_eq!(r.param.to_bits(), want(19), "parameter of {line}");
            let on = if g(9) == 1.0 { x } else { r.foot };
            let v = crate::kernel::surface::ellipse_angle(
                [g(0), g(1), g(2)],
                [g(3), g(4), g(5)],
                [g(6), g(7), g(8)],
                g(9),
                on,
                None,
            )
            .unwrap_or_else(|| panic!("angle of {line}"));
            assert_eq!(v.to_bits(), want(21), "angle of {line}");
            cases += 1;
        }
        assert_eq!(cases, 400);
    }
}
