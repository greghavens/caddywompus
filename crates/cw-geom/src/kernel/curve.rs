//! The kernel's curves and their evaluation.
//!
//! The root finder evaluates curves through one interface: a parameter, the side to look
//! from at a discontinuity, and the number of derivatives wanted. The straight line, the
//! ellipse and the spline curve each evaluate in their own arithmetic:
//!
//! - **Straight:** `P = (t·s)·D + R` and `P′ = s·D` for the root `R`, unit direction `D` and
//!   parameter scale `s`; every higher derivative is zero.
//! - **Ellipse:** for the centre `C`, unit normal `N`, major axis `M` (its length the major
//!   radius) and radius ratio `r`, the minor axis is `m = (N × M)·r`, each component formed as
//!   a difference of products then multiplied by `r`. With `c = cos t` and `s = sin t`, the
//!   radial vector is `R = c·M + s·m` and `P = R + C`; `P′ = c·m − s·M`, and the derivatives
//!   after it repeat `−R, −P′, R, P′`.
//! - **Spline:** de Boor's algorithm as in [`spline_curve`](super::spline_curve).

use cw_math::{Point3, Vector3};
use cw_nurbs::NurbsCurve;

use super::bbox::Bbox;
use super::cvec::{RESABS, RESMCH, RESNOR, is_zero, len_sq, normalise};
use super::interval::{Bounds, Interval};
use super::periodic::{MapSetting, map_into_range};
use super::spline_curve::evaluate_sided;

/// A curve as the kernel holds it. `subset` is the part of the parameter line the curve is
/// limited to; unbounded when it is not limited.
#[derive(Clone, Debug)]
pub enum KernelCurve {
    /// A straight line.
    Straight {
        /// The point at parameter `0`.
        root: Point3,
        /// The unit direction.
        direction: Vector3,
        /// The parameter scale.
        scale: f64,
        /// The part of the parameter line the curve is limited to.
        subset: Interval,
    },
    /// An ellipse.
    Ellipse {
        /// The centre.
        centre: Point3,
        /// The unit normal.
        normal: Vector3,
        /// The major axis, its length the major radius.
        major: Vector3,
        /// The ratio of the minor radius to the major.
        ratio: f64,
        /// The part of the parameter line the curve is limited to.
        subset: Interval,
    },
    /// A spline curve.
    Spline {
        /// The spline.
        curve: NurbsCurve<Point3>,
        /// The part of the parameter line the curve is limited to.
        subset: Interval,
        /// The spline's stored form, as recorded when it was made or read.
        form: SplineForm,
    },
    /// A curve evaluated outside this crate, such as a curve defined by a law.
    Evaluated {
        /// The evaluator.
        curve: std::sync::Arc<dyn CurveEvaluator>,
        /// The part of the parameter line the curve is limited to.
        subset: Interval,
    },
}

/// The kernel's stored form of a spline curve.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SplineForm {
    /// Form 0: open.
    Open,
    /// Form 1: closed, its ends meeting.
    Closed,
    /// Form 2: periodic, its ends meeting with the same derivative. A clamped spline can
    /// have this form: it changes how its parameter is treated, not how it is stored.
    Periodic,
}

/// A curve the kernel's root finder works on but does not evaluate itself: the evaluation
/// and the queries the root finder makes of a curve, answered as the kernel's own curve of
/// that kind answers them.
pub trait CurveEvaluator: std::fmt::Debug + Send + Sync {
    /// The point and its first `nd` derivatives at `t`, looking from `side` (`1` above, `-1`
    /// below, `0` the curve's own choice); `None` where the kernel reports an error.
    fn evaluate(&self, t: f64, nd: usize, side: i8) -> Option<CurveDerivs>;
    /// The curve's whole parameter range.
    fn param_range(&self) -> Interval;
    /// Whether the curve is periodic.
    fn periodic(&self) -> bool;
    /// The period, or `0` for a curve that is not periodic.
    fn param_period(&self) -> f64;
    /// Whether the curve is closed.
    fn closed(&self) -> bool;
    /// How far the curve's direction turns over `range`.
    fn turning_angle(&self, range: &Interval) -> f64;
    /// The knots the marching search pulls its steps back to and whether it checks each
    /// step against a cubic, or `None` when it does neither.
    fn seek_knots(&self) -> Option<(Vec<f64>, bool)>;
    /// The spline approximating the curve, which the kernel's spans of an interpolated curve
    /// work from (their boxes, cones, turning angles and first parameter guesses), or `None`
    /// for a curve without one; its spans then answer "not available".
    fn approximation(&self) -> Option<super::spline_curve::Bs3> {
        None
    }
    /// The curve's discontinuities, as parameter and order (`1` tangent, `2` curvature, `3`
    /// rate of curvature) in parameter order, which the kernel's spans halve at; `None` where
    /// the kernel reports an error.
    fn discontinuities(&self) -> Option<Vec<(f64, u32)>> {
        Some(Vec::new())
    }
}

/// Takes an angle by whole turns into the turn centred on the middle of `subset` (on 0 when
/// `subset` is not bounded), the turn open at its upper end and both ends lowered by `1e-10`.
fn map_angle_into(t: f64, subset: &Interval) -> Option<f64> {
    let (mut lo, mut hi) = (-std::f64::consts::PI, std::f64::consts::PI);
    if subset.bounds == Bounds::Both {
        let m = subset.mid_pt();
        lo = m - std::f64::consts::PI;
        hi = m + std::f64::consts::PI;
    }
    let mut t = t;
    map_into_range(
        lo - RESNOR,
        hi - RESNOR,
        &mut t,
        std::f64::consts::TAU,
        MapSetting::OutsideHiOpen,
    )?;
    Some(t)
}

/// A cone of directions: a unit axis and a half-angle.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TangentCone {
    /// The cone's axis.
    pub axis: [f64; 3],
    /// The cone's half-angle.
    pub angle: f64,
}

/// A point and its derivatives.
#[derive(Clone, Debug, PartialEq)]
pub struct CurveDerivs {
    /// The point.
    pub point: [f64; 3],
    /// `derivs[k]` is the `(k + 1)`-th derivative.
    pub derivs: Vec<[f64; 3]>,
}

fn v(a: Vector3) -> [f64; 3] {
    [a.x, a.y, a.z]
}

impl KernelCurve {
    /// The spline the kernel's spans of this curve work from: a spline curve's own, an
    /// evaluated curve's approximation, and `None` for other curves.
    pub(crate) fn span_spline(&self) -> Option<super::spline_curve::Bs3> {
        match self {
            Self::Spline { curve, form, .. } => {
                let mut b = super::spline_curve::Bs3::from_nurbs(curve);
                b.periodic = *form == SplineForm::Periodic;
                Some(b)
            }
            Self::Evaluated { curve, .. } => curve.approximation(),
            _ => None,
        }
    }

    /// The discontinuities a span halves at, as [`CurveEvaluator::discontinuities`] gives
    /// them; `None` where the kernel reports an error.
    pub(crate) fn span_discontinuities(&self) -> Option<Vec<(f64, u32)>> {
        match self {
            Self::Spline { curve, .. } => super::discontinuity::spline_discontinuities(curve),
            Self::Evaluated { curve, .. } => curve.discontinuities(),
            _ => Some(Vec::new()),
        }
    }

    /// The part of the parameter line the curve is limited to.
    pub fn subset(&self) -> &Interval {
        match self {
            Self::Straight { subset, .. }
            | Self::Ellipse { subset, .. }
            | Self::Spline { subset, .. }
            | Self::Evaluated { subset, .. } => subset,
        }
    }

    /// The parameter range: the subset; for an ellipse not limited to a bounded subset,
    /// `[−π, π]`; for a spline not limited at all, its knot range.
    pub fn param_range(&self) -> Interval {
        match self {
            Self::Straight { subset, .. } => *subset,
            Self::Ellipse { subset, .. } => {
                if subset.bounds == Bounds::Both {
                    *subset
                } else {
                    Interval::new(-std::f64::consts::PI, std::f64::consts::PI)
                }
            }
            Self::Spline { curve, subset, .. } => {
                if subset.bounds != Bounds::Neither {
                    *subset
                } else {
                    let r = curve.parameter_range();
                    Interval::new(r.start, r.end)
                }
            }
            Self::Evaluated { curve, subset } => {
                if subset.bounds != Bounds::Neither {
                    *subset
                } else {
                    curve.param_range()
                }
            }
        }
    }

    /// The parameter range, for a straight narrowed to where it passes through the box `bx`
    /// (grown by the absolute resolution) along each axis its direction is not within
    /// `1000 · 1e-10` of square to. A box empty along x narrows it to nothing.
    #[allow(clippy::neg_cmp_op_on_partial_ord)]
    pub fn param_range_in(&self, bx: Option<&Bbox>) -> Interval {
        let mut r = self.param_range();
        let (
            Self::Straight {
                root,
                direction,
                scale,
                ..
            },
            Some(b),
        ) = (self, bx)
        else {
            return r;
        };
        let tol = Interval::new(-RESABS, RESABS);
        let d = [direction.x, direction.y, direction.z];
        let o = [root.x, root.y, root.z];
        for i in 0..3 {
            if d[i].abs() > RESNOR * 1000.0 {
                let s = scale * d[i];
                let side = if !(b.lo[0] > b.hi[0]) {
                    Interval::new(b.lo[i], b.hi[i])
                } else {
                    Interval::empty_interval()
                };
                r.intersect(&side.add(&tol).sub_scalar(o[i]).div(s));
            }
        }
        r
    }

    /// Whether the parameter is periodic: an ellipse not limited to a bounded subset.
    pub fn periodic(&self) -> bool {
        matches!(self, Self::Ellipse { subset, .. } if subset.bounds != Bounds::Both)
    }

    /// The parameter period, zero when not periodic.
    pub fn param_period(&self) -> f64 {
        if self.periodic() {
            std::f64::consts::TAU
        } else {
            0.0
        }
    }

    /// Whether the curve closes on itself: an ellipse not limited to less than a full turn
    /// (within `1e-10`).
    pub fn closed(&self) -> bool {
        match self {
            Self::Ellipse { subset, .. } => {
                subset.bounds != Bounds::Both || subset.length() > std::f64::consts::TAU - RESNOR
            }
            Self::Evaluated { curve, .. } => curve.closed(),
            _ => false,
        }
    }

    /// The point and first derivative by the kernel's shorter evaluator, used for boxes and
    /// tangent cones. A straight gives `(t·s)·D + R` and `s·D`; an ellipse gives
    /// `(M·c + C) + m·s` and `m·c − s·M`, rounding the point differently from
    /// [`Self::evaluate`]. `None` for a spline, which does not take this path here.
    pub fn eval(&self, t: f64) -> Option<([f64; 3], [f64; 3])> {
        match self {
            Self::Straight {
                root,
                direction,
                scale,
                ..
            } => {
                let ts = t * scale;
                Some((
                    [
                        ts * direction.x + root.x,
                        ts * direction.y + root.y,
                        ts * direction.z + root.z,
                    ],
                    [
                        direction.x * scale,
                        direction.y * scale,
                        scale * direction.z,
                    ],
                ))
            }
            Self::Ellipse {
                centre,
                normal,
                major,
                ratio,
                ..
            } => {
                let (n, m) = (normal, major);
                let mi = [
                    (m.z * n.y - m.y * n.z) * ratio,
                    (m.x * n.z - n.x * m.z) * ratio,
                    (n.x * m.y - m.x * n.y) * ratio,
                ];
                let (s, c) = (cw_math::libm::sin(t), cw_math::libm::cos(t));
                Some((
                    [
                        m.x * c + centre.x + mi[0] * s,
                        m.y * c + centre.y + mi[1] * s,
                        m.z * c + centre.z + mi[2] * s,
                    ],
                    [
                        mi[0] * c - s * m.x,
                        mi[1] * c - s * m.y,
                        mi[2] * c - s * m.z,
                    ],
                ))
            }
            Self::Spline { .. } | Self::Evaluated { .. } => None,
        }
    }

    /// The point at `t` by the kernel's position evaluator (the one a law over a curve reads):
    /// a straight's and an ellipse's [`Self::eval`]; a spline's point within its knot range
    /// from [`Self::evaluate`], and outside it a periodic wrap or the end point carried along the end's first
    /// derivative, `P(e) + P′(e)·(t − e)`. `None` where the kernel reports an error.
    pub fn eval_position(&self, t: f64) -> Option<[f64; 3]> {
        match self {
            Self::Straight { .. } | Self::Ellipse { .. } => self.eval(t).map(|(p, _)| p),
            Self::Spline { curve, form, .. } => {
                let r = curve.parameter_range();
                if *form == SplineForm::Periodic || (r.start <= t && t <= r.end) {
                    return self.evaluate(t, 0, 0).map(|d| d.point);
                }
                let end = if r.start <= t { r.end } else { r.start };
                let d = self.evaluate(end, 1, 0)?;
                let dt = t - end;
                let d1 = d.derivs[0];
                Some([
                    d.point[0] + d1[0] * dt,
                    d.point[1] + d1[1] * dt,
                    d.point[2] + d1[2] * dt,
                ])
            }
            Self::Evaluated { curve, .. } => curve.evaluate(t, 0, 0).map(|d| d.point),
        }
    }

    /// The cone holding every tangent direction over the curve's range, narrowed to
    /// `within` when given. `None` where the kernel reports an error.
    ///
    /// - **Straight:** its direction, half-angle 0.
    /// - **Ellipse:** half-angle 0 about +x over an empty range, π about +x over an unbounded
    ///   one or one at least a period long. Otherwise, from the unit end tangents `a` and `b`,
    ///   the turn `θ = atan2((a × b)·N, a·b)` taken into `[0, 2π)`: a range closing on itself
    ///   over more than half its length with `θ < 1e-10` turns a full 2π, and one that does
    ///   not with `θ > 2π − 1e-10` turns 0. The axis is the unit
    ///   `((N × (a − b))·sin(θ/2) + (a + b)·cos(θ/2)) · 0.5` and the half-angle `θ/2`.
    // The negated comparisons keep the kernel's outcome for NaN.
    #[allow(clippy::neg_cmp_op_on_partial_ord)]
    pub fn tangent_cone(&self, within: Option<&Interval>) -> Option<TangentCone> {
        let (normal, subset) = match self {
            Self::Straight { direction, .. } => {
                return Some(TangentCone {
                    axis: [direction.x, direction.y, direction.z],
                    angle: 0.0,
                });
            }
            Self::Ellipse { normal, subset, .. } => (normal, subset),
            Self::Spline { .. } | Self::Evaluated { .. } => return None,
        };
        let mut range = *subset;
        if let Some(w) = within {
            range.intersect(w);
        }
        let x_axis = [1.0, 0.0, 0.0];
        if range.empty() {
            return Some(TangentCone {
                axis: x_axis,
                angle: 0.0,
            });
        }
        let whole = TangentCone {
            axis: x_axis,
            angle: std::f64::consts::PI,
        };
        if range.bounds != Bounds::Both
            || (self.periodic() && self.param_period() <= range.length())
        {
            return Some(whole);
        }
        let a = normalise(self.eval(range.lo)?.1);
        let b = normalise(self.eval(range.hi)?.1);
        let (nx, ny, nz) = (normal.x, normal.y, normal.z);
        let dot = (a[0] * b[0] + b[1] * a[1]) + a[2] * b[2];
        let cross = ((b[0] * a[2] - a[0] * b[2]) * ny + (a[1] * b[2] - b[1] * a[2]) * nx)
            + (a[0] * b[1] - b[0] * a[1]) * nz;
        if cross == 0.0 && dot == 0.0 {
            return None;
        }
        let mut turn = cw_math::libm::atan2(cross, dot);
        if turn < 0.0 {
            turn += std::f64::consts::TAU;
        }
        let wraps = self.closed() && !(range.length() <= self.param_range().length() * 0.5);
        if !(RESNOR <= turn) && wraps {
            turn = std::f64::consts::TAU;
        } else if std::f64::consts::TAU - RESNOR < turn && !wraps {
            turn = 0.0;
        }
        let half = turn * 0.5;
        let s = cw_math::libm::sin(half);
        let (dx, dy, dz) = (a[0] - b[0], a[1] - b[1], a[2] - b[2]);
        let c = cw_math::libm::cos(half);
        let ay = ((nz * dx - nx * dz) * s + (b[1] + a[1]) * c) * 0.5;
        let az = ((nx * dy - ny * dx) * s + (a[2] + b[2]) * c) * 0.5;
        let ax = ((ny * dz - nz * dy) * s + (a[0] + b[0]) * c) * 0.5;
        Some(TangentCone {
            axis: normalise([ax, ay, az]),
            angle: half,
        })
    }

    /// The parameters where an ellipse goes furthest along and against the unit direction
    /// `u`, in increasing order, each with `1` or `2` for which of the two it is; only those
    /// within the absolute resolution of the subset. Empty for a straight or spline, or when
    /// `u` is along the ellipse's normal. An ellipse with no extent gives the middle of its
    /// range with `0`. `None` where the kernel reports an error.
    // The negated comparison keeps the kernel's outcome for NaN.
    #[allow(clippy::neg_cmp_op_on_partial_ord)]
    pub fn find_extrema(&self, u: [f64; 3]) -> Option<Vec<(f64, u8)>> {
        let Self::Ellipse {
            normal: n,
            major: m,
            ratio,
            subset,
            ..
        } = self
        else {
            return Some(Vec::new());
        };
        let w = [
            n.z * u[1] - u[2] * n.y,
            u[2] * n.x - n.z * u[0],
            u[0] * n.y - n.x * u[1],
        ];
        if is_zero(w, RESNOR) {
            let mm = [m.x, m.y, m.z];
            if !(RESMCH * RESMCH <= len_sq(mm) * 4.0 * len_sq(w)) {
                return Some(Vec::new());
            }
        }
        let q = [
            m.z * n.y - n.z * m.y,
            n.z * m.x - m.z * n.x,
            n.x * m.y - m.x * n.y,
        ];
        if is_zero(q, RESNOR) {
            return Some(vec![(self.param_range().mid_pt(), 0)]);
        }
        let ys = -((w[1] * m.y + w[0] * m.x) + w[2] * m.z) * ratio;
        let xs = (q[1] * w[1] + q[0] * w[0]) + q[2] * w[2];
        let len = (xs * xs + ys * ys).sqrt();
        if ys == 0.0 && xs == 0.0 {
            return None;
        }
        let t0 = map_angle_into(cw_math::libm::atan2(ys, xs), subset)?;
        let ys = (ys * ratio) / len;
        let xs = xs / len;
        let mut v = [
            xs * m.x + ys * q[0],
            ys * q[1] + xs * m.y,
            ys * q[2] + xs * m.z,
        ];
        let t1 = map_angle_into(t0 + std::f64::consts::PI, subset)?;
        let (high, low) = if t1 < t0 {
            v = [-v[0], -v[1], -v[2]];
            (t0, t1)
        } else {
            (t1, t0)
        };
        let dot = (v[1] * u[1] + v[0] * u[0]) + v[2] * u[2];
        let mut out = Vec::with_capacity(2);
        if subset.contains(low, RESABS) {
            out.push((low, u8::from(0.0 <= dot) + 1));
        }
        if subset.contains(high, RESABS) {
            out.push((high, u8::from(dot < 0.0) + 1));
        }
        Some(out)
    }

    /// The box round the curve over its subset, narrowed to `within` when given; empty where
    /// that range is empty or, for a straight, not bounded. An ellipse's box holds its end
    /// points and its points furthest along x, y and z inside the range (a periodic one taking
    /// each such parameter into the range first). `None` for a spline, or where the kernel
    /// reports an error.
    // The negated comparisons keep the kernel's outcome for NaN.
    #[allow(clippy::neg_cmp_op_on_partial_ord)]
    pub fn bound(&self, within: Option<&Interval>) -> Option<Bbox> {
        let mut range = *self.subset();
        if let Some(w) = within {
            range.intersect(w);
        }
        match self {
            Self::Straight { .. } => {
                if range.bounds != Bounds::Both {
                    return Some(Bbox::empty_box());
                }
                let hi = self.eval(range.hi)?.0;
                let lo = self.eval(range.lo)?.0;
                Some(Bbox::from_points(lo, hi))
            }
            Self::Ellipse { .. } => {
                if range.empty() {
                    return Some(Bbox::empty_box());
                }
                let mut b = Bbox::empty_box();
                let bounded = range.bounds == Bounds::Both;
                if bounded {
                    b.include_point(self.eval(range.lo)?.0);
                    b.include_point(self.eval(range.hi)?.0);
                }
                let lists = [
                    self.find_extrema([1.0, 0.0, 0.0])?,
                    self.find_extrema([0.0, 1.0, 0.0])?,
                    self.find_extrema([0.0, 0.0, 1.0])?,
                ];
                let period = self.param_period();
                for list in lists {
                    for (t0, _) in list {
                        let mut t = t0;
                        if bounded {
                            if self.periodic() {
                                map_into_range(
                                    range.lo,
                                    range.hi,
                                    &mut t,
                                    period,
                                    MapSetting::DownClosed,
                                )?;
                            } else if !(range.lo < t) {
                                continue;
                            }
                            if !(t < range.hi) {
                                continue;
                            }
                        }
                        b.include_point(self.eval(t)?.0);
                    }
                }
                Some(b)
            }
            Self::Spline { .. } | Self::Evaluated { .. } => None,
        }
    }

    /// The point and its first `nd` derivatives at `t`, looking from `side` (`1` above, `-1`
    /// below, `0` the curve's default). `None` when the curve cannot be evaluated there.
    pub fn evaluate(&self, t: f64, nd: usize, side: i8) -> Option<CurveDerivs> {
        match self {
            Self::Straight {
                root,
                direction,
                scale,
                ..
            } => {
                let ts = t * scale;
                let point = [
                    ts * direction.x + root.x,
                    ts * direction.y + root.y,
                    ts * direction.z + root.z,
                ];
                let mut derivs = vec![[0.0; 3]; nd];
                if nd > 0 {
                    derivs[0] = [
                        scale * direction.x,
                        scale * direction.y,
                        scale * direction.z,
                    ];
                }
                Some(CurveDerivs { point, derivs })
            }
            Self::Ellipse {
                centre,
                normal,
                major,
                ratio,
                ..
            } => {
                let (n, m) = (normal, major);
                let mi = [
                    (m.z * n.y - m.y * n.z) * ratio,
                    (m.x * n.z - n.x * m.z) * ratio,
                    (n.x * m.y - m.x * n.y) * ratio,
                ];
                let (s, c) = (cw_math::libm::sin(t), cw_math::libm::cos(t));
                let mv = v(*m);
                let r = [
                    c * mv[0] + s * mi[0],
                    c * mv[1] + s * mi[1],
                    c * mv[2] + s * mi[2],
                ];
                let point = [r[0] + centre.x, r[1] + centre.y, r[2] + centre.z];
                let d1 = [
                    mi[0] * c - s * mv[0],
                    mi[1] * c - s * mv[1],
                    mi[2] * c - s * mv[2],
                ];
                let mut derivs = Vec::with_capacity(nd);
                let mut sign = 1.0f64;
                let mut first = true;
                for _ in 0..nd {
                    let b = if first { d1 } else { r };
                    derivs.push([sign * b[0], sign * b[1], sign * b[2]]);
                    first = !first;
                    // The sign flips each time the cycle comes back to the radial vector.
                    if !first {
                        sign = -sign;
                    }
                }
                Some(CurveDerivs { point, derivs })
            }
            Self::Spline { curve: c, form, .. } => {
                let e =
                    super::spline_curve::eval_form(c, t, nd, *form == SplineForm::Periodic, side)?;
                Some(CurveDerivs {
                    point: e[0],
                    derivs: e[1..].to_vec(),
                })
            }
            Self::Evaluated { curve, .. } => curve.evaluate(t, nd, side),
        }
    }

    /// The curvature vector at `t`: the second derivative's part across the tangent, divided
    /// by the squared speed.
    ///
    /// - **Straight:** zero.
    /// - **Ellipse:** with `a = P′` and `b = P″` (`P″ = −c·M − s·m`),
    ///   `((a × b) × a) / |a|⁴`, each component divided on its own.
    /// - **Spline:** with `X = |P′|²` and the unit tangent `t̂`, `k = (t̂ × P″) × t̂`. `X = 0`,
    ///   a component of `k` outside `±X/D`, or `|k/X|² > 1/D²` (`D = 1/√(3·10²⁰)`) gives
    ///   `(10¹⁰, 10¹⁰, 10¹⁰)`; otherwise `k/X`. A spline that cannot give two derivatives
    ///   gives zero. A curve evaluated outside the crate is taken as a spline.
    pub fn eval_curvature(&self, t: f64) -> [f64; 3] {
        match self {
            Self::Straight { .. } => [0.0; 3],
            Self::Ellipse {
                normal,
                major,
                ratio,
                ..
            } => {
                let Some((_, a)) = self.eval(t) else {
                    return [0.0; 3];
                };
                let (n, m) = (normal, major);
                let mi = [
                    (m.z * n.y - m.y * n.z) * ratio,
                    (m.x * n.z - n.x * m.z) * ratio,
                    (n.x * m.y - m.x * n.y) * ratio,
                ];
                let (s, c) = (cw_math::libm::sin(t), cw_math::libm::cos(t));
                let b = [
                    -c * m.x - mi[0] * s,
                    -c * m.y - mi[1] * s,
                    -c * m.z - mi[2] * s,
                ];
                let l = a[0] * a[0] + a[1] * a[1] + a[2] * a[2];
                let x = b[2] * a[1] - b[1] * a[2];
                let y = b[0] * a[2] - b[2] * a[0];
                let z = b[1] * a[0] - b[0] * a[1];
                let l2 = l * l;
                let kx = y * a[2] - z * a[1];
                let kz = x * a[1] - y * a[0];
                let ky = z * a[0] - x * a[2];
                [kx / l2, ky / l2, kz / l2]
            }
            Self::Spline { .. } | Self::Evaluated { .. } => {
                const BIG: f64 = 1e10;
                let Some(d) = self.evaluate(t, 2, 0) else {
                    return [0.0; 3];
                };
                if d.derivs.len() < 2 {
                    return [0.0; 3];
                }
                let (p1, p2) = (d.derivs[0], d.derivs[1]);
                let x2 = p1[0] * p1[0] + p1[1] * p1[1] + p1[2] * p1[2];
                if x2 == 0.0 {
                    return [BIG; 3];
                }
                let l = x2.sqrt();
                let u = [p1[0] / l, p1[1] / l, p1[2] / l];
                let cx = u[1] * p2[2] - u[2] * p2[1];
                let cy = u[2] * p2[0] - u[0] * p2[2];
                let cz = u[0] * p2[1] - u[1] * p2[0];
                let k = [
                    cy * u[2] - cz * u[1],
                    cz * u[0] - cx * u[2],
                    cx * u[1] - cy * u[0],
                ];
                let d_lim = 1.0 / 3e20_f64.sqrt();
                let lim = x2 / d_lim;
                if k.iter().all(|&c| -lim <= c && c <= lim) {
                    let q = [k[0] / x2, k[1] / x2, k[2] / x2];
                    if len_sq(q) <= 1.0 / (d_lim * d_lim) {
                        return q;
                    }
                }
                [BIG; 3]
            }
        }
    }

    /// The unit direction of the curve at `pos`, a point on it, near the parameter `guess`;
    /// zero where it is not defined. `None` when it cannot be evaluated, for a curve evaluated
    /// outside the crate, and for a spline
    /// without a guess.
    ///
    /// - **Straight:** its unit direction.
    /// - **Ellipse:** with the unit major axis `l`, `m = N × l`, `a = (P − C)·l` and
    ///   `b = (P − C)·m`: zero when `a² + b² < min(resabs², |M|²/100)`, else the unit
    ///   `(r·a)·m − (b/r)·l`.
    /// - **Spline:** the unit first derivative at the parameter of the foot of the
    ///   perpendicular from `pos`, searched from `guess`. On a closed spline limited to part of
    ///   its range, a parameter outside the part but within resabs of one end of the range
    ///   moves to the other end when that lies in the part.
    pub(crate) fn point_direction(&self, pos: [f64; 3], guess: Option<f64>) -> Option<[f64; 3]> {
        match self {
            Self::Straight { direction, .. } => Some(v(*direction)),
            Self::Ellipse {
                centre,
                normal,
                major,
                ratio,
                ..
            } => Some(ellipse_point_direction(
                [centre.x, centre.y, centre.z],
                v(*normal),
                v(*major),
                *ratio,
                pos,
            )),
            Self::Evaluated { .. } => None,
            Self::Spline {
                curve: c,
                subset,
                form,
            } => {
                let periodic = *form == SplineForm::Periodic;
                let mut t = super::spline_curve::perp_param(c, pos, guess?, periodic)?;
                if subset.bounds != Bounds::Neither && c.is_closed() && !c.is_periodic() {
                    let k = c.knots();
                    let p = c.degree();
                    let (lo, hi) = (k[p], k[k.len() - p - 1]);
                    if !subset.contains(t, RESABS) {
                        if (t - lo).abs() < RESABS && subset.contains(hi, RESABS) {
                            t = hi;
                        } else if (t - hi).abs() < RESABS && subset.contains(lo, RESABS) {
                            t = lo;
                        }
                    }
                }
                let e = evaluate_sided(c, t, 1, 0)?;
                Some(if e.len() < 2 {
                    [0.0; 3]
                } else {
                    normalise(e[1])
                })
            }
        }
    }
}

/// The smallest squared distance from an ellipse's axis at which the kernel gives its
/// direction and curvature at a point: `min(resabs², |M|²/100)`.
fn ellipse_point_tol(major: [f64; 3]) -> f64 {
    let major_sq = len_sq(major) * 0.01;
    if RESABS * RESABS <= major_sq {
        RESABS * RESABS
    } else {
        major_sq
    }
}

/// The unit direction of the ellipse (centre `centre`, unit normal `normal`, major vector
/// `major`, radius ratio `ratio`) at `pos`, a point on it: with the unit major axis `l`,
/// `m = N × l`, `a = (P − C)·l` and `b = (P − C)·m`, zero when `a² + b²` is under
/// [`ellipse_point_tol`], else the unit `(r·a)·m − (b/r)·l`.
pub(crate) fn ellipse_point_direction(
    centre: [f64; 3],
    normal: [f64; 3],
    major: [f64; 3],
    ratio: f64,
    pos: [f64; 3],
) -> [f64; 3] {
    let d = [pos[0] - centre[0], pos[1] - centre[1], pos[2] - centre[2]];
    let l = normalise(major);
    let n = normal;
    let m = [
        n[1] * l[2] - n[2] * l[1],
        n[2] * l[0] - n[0] * l[2],
        n[0] * l[1] - n[1] * l[0],
    ];
    let a = d[1] * l[1] + d[0] * l[0] + d[2] * l[2];
    let b = m[1] * d[1] + m[0] * d[0] + m[2] * d[2];
    let tol = ellipse_point_tol(major);
    let r2 = b * b + a * a;
    if tol <= r2 {
        let b = b / ratio;
        let a = ratio * a;
        normalise([
            a * m[0] - b * l[0],
            a * m[1] - b * l[1],
            a * m[2] - b * l[2],
        ])
    } else {
        [0.0; 3]
    }
}

/// The curvature vector of the ellipse (as in [`ellipse_point_direction`]) at `pos`, a point
/// on it. With `L = |M|`, `l = M/L`, `m = N × l`, `a = (P − C)·l`, `b = (P − C)·m`: zero when
/// `a² + b²` is under [`ellipse_point_tol`]; otherwise, with `a′ = a/L`, `b′ = b/(L·r)`,
/// `A = a′·L·r`, `B = b′·L`, the curvature `k = −L·(L·r)·(b′² + a′²) / (B² + A²)²` and the
/// vector `(k·A)·l + (k·B)·m`.
pub(crate) fn ellipse_point_curvature(
    centre: [f64; 3],
    normal: [f64; 3],
    major: [f64; 3],
    ratio: f64,
    pos: [f64; 3],
) -> [f64; 3] {
    let d = [pos[0] - centre[0], pos[1] - centre[1], pos[2] - centre[2]];
    let big = len_sq(major).sqrt();
    let minor = big * ratio;
    let l = [major[0] / big, major[1] / big, major[2] / big];
    let n = normal;
    let m = [
        n[1] * l[2] - n[2] * l[1],
        n[2] * l[0] - n[0] * l[2],
        n[0] * l[1] - n[1] * l[0],
    ];
    let a = l[1] * d[1] + l[0] * d[0] + l[2] * d[2];
    let b = m[1] * d[1] + m[0] * d[0] + m[2] * d[2];
    let tol = ellipse_point_tol(major);
    let r2 = b * b + a * a;
    if tol > r2 {
        return [0.0; 3];
    }
    let a = a / big;
    let b = b / minor;
    let q = b * b + a * a;
    let bb = b * big;
    let aa = a * minor;
    let den = bb * bb + aa * aa;
    let k = (-big * minor) * q / (den * den);
    let ka = k * aa;
    let kb = k * bb;
    [
        ka * l[0] + kb * m[0],
        ka * l[1] + kb * m[1],
        ka * l[2] + kb * m[2],
    ]
}

#[cfg(test)]
mod tests {
    use super::*;

    fn close(a: [f64; 3], b: [f64; 3]) -> bool {
        (0..3).all(|i| (a[i] - b[i]).abs() < 1e-12)
    }

    #[test]
    fn ellipse_derivatives_cycle() {
        let e = KernelCurve::Ellipse {
            centre: Point3::new(1.0, 2.0, 3.0),
            normal: Vector3::new(0.0, 0.0, 1.0),
            major: Vector3::new(2.0, 0.0, 0.0),
            ratio: 0.5,
            subset: Interval::unbounded(),
        };
        let t = 0.7f64;
        let d = e.evaluate(t, 4, 0).unwrap();
        let (s, c) = t.sin_cos();
        assert!(close(d.point, [1.0 + 2.0 * c, 2.0 + s, 3.0]));
        assert!(close(d.derivs[0], [-2.0 * s, c, 0.0]));
        assert!(close(d.derivs[1], [-2.0 * c, -s, 0.0]));
        assert!(close(d.derivs[2], [2.0 * s, -c, 0.0]));
        assert!(close(d.derivs[3], [2.0 * c, s, 0.0]));
    }

    #[test]
    fn quarter_arc_tangent_cone() {
        let e = KernelCurve::Ellipse {
            centre: Point3::new(0.0, 0.0, 0.0),
            normal: Vector3::new(0.0, 0.0, 1.0),
            major: Vector3::new(1.0, 0.0, 0.0),
            ratio: 1.0,
            subset: Interval::new(0.0, std::f64::consts::FRAC_PI_2),
        };
        let c = e.tangent_cone(None).unwrap();
        let h = std::f64::consts::FRAC_1_SQRT_2;
        assert!((c.axis[0] + h).abs() < 1e-15 && (c.axis[1] - h).abs() < 1e-15);
        assert!((c.angle - std::f64::consts::FRAC_PI_4).abs() < 1e-15);
        let full = KernelCurve::Ellipse {
            centre: Point3::new(0.0, 0.0, 0.0),
            normal: Vector3::new(0.0, 0.0, 1.0),
            major: Vector3::new(1.0, 0.0, 0.0),
            ratio: 1.0,
            subset: Interval::unbounded(),
        };
        assert_eq!(full.tangent_cone(None).unwrap().angle, std::f64::consts::PI);
    }

    #[test]
    fn ellipse_boxes() {
        let circle = |subset| KernelCurve::Ellipse {
            centre: Point3::new(1.0, 0.0, 0.0),
            normal: Vector3::new(0.0, 0.0, 1.0),
            major: Vector3::new(2.0, 0.0, 0.0),
            ratio: 1.0,
            subset,
        };
        let b = circle(Interval::unbounded()).bound(None).unwrap();
        assert!(close(b.lo, [-1.0, -2.0, 0.0]) && close(b.hi, [3.0, 2.0, 0.0]));
        let q = circle(Interval::new(0.0, std::f64::consts::FRAC_PI_2))
            .bound(None)
            .unwrap();
        assert!(close(q.lo, [1.0, 0.0, 0.0]) && close(q.hi, [3.0, 2.0, 0.0]));
        let l = KernelCurve::Straight {
            root: Point3::new(0.0, 0.0, 0.0),
            direction: Vector3::new(1.0, 0.0, 0.0),
            scale: 1.0,
            subset: Interval::unbounded(),
        };
        assert!(l.bound(None).unwrap().empty());
    }

    #[test]
    fn straight_scales_its_parameter() {
        let l = KernelCurve::Straight {
            root: Point3::new(1.0, 0.0, 0.0),
            direction: Vector3::new(0.0, 1.0, 0.0),
            scale: 2.0,
            subset: Interval::unbounded(),
        };
        let d = l.evaluate(1.5, 2, 0).unwrap();
        assert_eq!(d.point, [1.0, 3.0, 0.0]);
        assert_eq!(d.derivs, vec![[0.0, 2.0, 0.0], [0.0; 3]]);
    }

    #[test]
    fn spline_matches_the_general_evaluator() {
        let pts = [
            (0.0, 0.0, 0.0),
            (1.0, 2.0, 0.5),
            (2.5, -1.0, 1.0),
            (3.0, 0.3, -0.7),
        ]
        .map(|(x, y, z)| Point3::new(x, y, z));
        let c = NurbsCurve::create_non_rational(
            &pts,
            3,
            &[0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0],
            false,
        )
        .unwrap();
        let g = c.eval_at(0.3, 1);
        let d = KernelCurve::Spline {
            curve: c,
            subset: Interval::unbounded(),
            form: SplineForm::Open,
        }
        .evaluate(0.3, 1, 0)
        .unwrap();
        assert!(close(d.point, g[0]) && close(d.derivs[0], g[1]));
    }

    #[test]
    fn a_spline_direction_is_its_unit_tangent_at_the_foot() {
        let pts = [
            (0.0, 0.0, 0.0),
            (1.0, 2.0, 0.5),
            (2.5, -1.0, 1.0),
            (3.0, 0.3, -0.7),
        ]
        .map(|(x, y, z)| Point3::new(x, y, z));
        let k = [0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0];
        let c = NurbsCurve::create_non_rational(&pts, 3, &k, false).unwrap();
        let s = KernelCurve::Spline {
            curve: c,
            subset: Interval::unbounded(),
            form: SplineForm::Open,
        };
        let e = s.evaluate(0.6, 1, 0).unwrap();
        let want = normalise(e.derivs[0]);
        let got = s.point_direction(e.point, Some(0.55)).unwrap();
        assert!(close(got, want));
        assert_eq!(s.point_direction(e.point, None), None);
    }
}
