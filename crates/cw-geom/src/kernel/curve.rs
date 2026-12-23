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

use super::cvec::RESNOR;
use super::interval::{Bounds, Interval};
use super::spline_curve::evaluate_sided;

/// A curve as the kernel holds it. `subset` is the part of the parameter line the curve is
/// limited to; unbounded when it is not limited.
#[derive(Clone, Debug)]
pub(crate) enum KernelCurve {
    Straight {
        root: Point3,
        direction: Vector3,
        scale: f64,
        subset: Interval,
    },
    Ellipse {
        centre: Point3,
        normal: Vector3,
        major: Vector3,
        ratio: f64,
        subset: Interval,
    },
    Spline {
        curve: NurbsCurve<Point3>,
        subset: Interval,
    },
}

/// A point and its derivatives.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct CurveDerivs {
    pub point: [f64; 3],
    /// `derivs[k]` is the `(k + 1)`-th derivative.
    pub derivs: Vec<[f64; 3]>,
}

fn v(a: Vector3) -> [f64; 3] {
    [a.x, a.y, a.z]
}

impl KernelCurve {
    /// The part of the parameter line the curve is limited to.
    pub(crate) fn subset(&self) -> &Interval {
        match self {
            Self::Straight { subset, .. }
            | Self::Ellipse { subset, .. }
            | Self::Spline { subset, .. } => subset,
        }
    }

    /// The parameter range: the subset; for an ellipse not limited to a bounded subset,
    /// `[−π, π]`; for a spline not limited at all, its knot range.
    pub(crate) fn param_range(&self) -> Interval {
        match self {
            Self::Straight { subset, .. } => *subset,
            Self::Ellipse { subset, .. } => {
                if subset.bounds == Bounds::Both {
                    *subset
                } else {
                    Interval::new(-std::f64::consts::PI, std::f64::consts::PI)
                }
            }
            Self::Spline { curve, subset } => {
                if subset.bounds != Bounds::Neither {
                    *subset
                } else {
                    let r = curve.parameter_range();
                    Interval::new(r.start, r.end)
                }
            }
        }
    }

    /// Whether the parameter is periodic: an ellipse not limited to a bounded subset.
    pub(crate) fn periodic(&self) -> bool {
        matches!(self, Self::Ellipse { subset, .. } if subset.bounds != Bounds::Both)
    }

    /// The parameter period, zero when not periodic.
    pub(crate) fn param_period(&self) -> f64 {
        if self.periodic() {
            std::f64::consts::TAU
        } else {
            0.0
        }
    }

    /// Whether the curve closes on itself: an ellipse not limited to less than a full turn
    /// (within `1e-10`).
    pub(crate) fn closed(&self) -> bool {
        match self {
            Self::Ellipse { subset, .. } => {
                subset.bounds != Bounds::Both || subset.length() > std::f64::consts::TAU - RESNOR
            }
            _ => false,
        }
    }

    /// The point and its first `nd` derivatives at `t`, looking from `side` (`1` above, `-1`
    /// below, `0` the curve's default). `None` when the curve cannot be evaluated there.
    pub(crate) fn evaluate(&self, t: f64, nd: usize, side: i8) -> Option<CurveDerivs> {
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
                let (s, c) = (t.sin(), t.cos());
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
            Self::Spline { curve: c, .. } => {
                let e = evaluate_sided(c, t, nd, side)?;
                Some(CurveDerivs {
                    point: e[0],
                    derivs: e[1..].to_vec(),
                })
            }
        }
    }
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
        }
        .evaluate(0.3, 1, 0)
        .unwrap();
        assert!(close(d.point, g[0]) && close(d.derivs[0], g[1]));
    }
}
