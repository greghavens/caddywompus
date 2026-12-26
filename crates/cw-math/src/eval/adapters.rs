//! Curves derived from surfaces without copying: iso-parametric curves and parameter-space
//! curves mapped onto a surface.

use crate::eval::numeric::refine_closest_parameter;
use crate::eval::{
    CurveDerivatives, CurveEvaluator, CurveEvaluator2, EvalError, SurfaceEvaluator,
    check_surface_parameter,
};
use crate::interval::Interval;
use crate::point::{Point2, Point3};
use crate::vector::Vector3;

/// The parameter direction an iso-parametric curve runs along.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum IsoDirection {
    /// The curve runs along U; V is held at the fixed parameter.
    U,
    /// The curve runs along V; U is held at the fixed parameter.
    V,
}

/// Maps the boolean iso-curve direction flag to an [`IsoDirection`].
///
/// `true` means the curve runs in the U direction, with V fixed at the given parameter (the
/// u-parameter line); `false` means it runs in V with U fixed. Face evaluators use the flag
/// this way; a geometry evaluator reports no iso curve at all.
#[inline]
#[must_use]
pub const fn iso_direction_from_flag(is_u_direction: bool) -> IsoDirection {
    if is_u_direction {
        IsoDirection::U
    } else {
        IsoDirection::V
    }
}

/// An iso-parametric curve of a surface: the surface with one parameter held fixed.
///
/// Evaluates the surface directly, so it is exact and allocation-free.
/// [`IsoCurve::with_span`] builds one piece, as reported by
/// [`SurfaceEvaluator::iso_curve_spans`] for a trimmed face.
#[derive(Debug)]
pub struct IsoCurve<'a, S: SurfaceEvaluator + ?Sized> {
    surface: &'a S,
    fixed: f64,
    direction: IsoDirection,
    span: Interval,
    period: Option<f64>,
}

impl<S: SurfaceEvaluator + ?Sized> Clone for IsoCurve<'_, S> {
    fn clone(&self) -> Self {
        *self
    }
}
impl<S: SurfaceEvaluator + ?Sized> Copy for IsoCurve<'_, S> {}

impl<'a, S: SurfaceEvaluator + ?Sized> IsoCurve<'a, S> {
    /// The piece over `span` of the curve running along `direction` with the other parameter
    /// fixed at `fixed` (for example one trimmed piece of a face). The piece is periodic only
    /// when `span` is the whole range of a periodic direction.
    ///
    /// # Errors
    /// [`EvalError::NonFinite`] for a NaN span end; when `fixed` is outside the other
    /// direction's range (see [`check_surface_parameter`]).
    pub fn with_span(
        surface: &'a S,
        fixed: f64,
        direction: IsoDirection,
        span: Interval,
    ) -> Result<Self, EvalError> {
        if span.start.is_nan() || span.end.is_nan() {
            return Err(EvalError::NonFinite);
        }
        match direction {
            IsoDirection::U => {
                check_surface_parameter(surface.v_range(), surface.period_v(), fixed)
            }
            IsoDirection::V => {
                check_surface_parameter(surface.u_range(), surface.period_u(), fixed)
            }
        }?;
        let (full, period) = match direction {
            IsoDirection::U => (surface.u_range(), surface.period_u()),
            IsoDirection::V => (surface.v_range(), surface.period_v()),
        };
        Ok(Self {
            surface,
            fixed,
            direction,
            span,
            period: if span == full { period } else { None },
        })
    }

    /// The fixed parameter value.
    #[inline]
    #[must_use]
    pub fn fixed_parameter(&self) -> f64 {
        self.fixed
    }

    /// The running direction.
    #[inline]
    #[must_use]
    pub fn direction(&self) -> IsoDirection {
        self.direction
    }

    #[inline]
    fn uv(&self, t: f64) -> Point2 {
        match self.direction {
            IsoDirection::U => Point2::new(t, self.fixed),
            IsoDirection::V => Point2::new(self.fixed, t),
        }
    }
}

impl<S: SurfaceEvaluator + ?Sized> CurveEvaluator for IsoCurve<'_, S> {
    type Point = Point3;
    type Vector = Vector3;

    #[inline]
    fn parameter_range(&self) -> Interval {
        self.span
    }

    #[inline]
    fn period(&self) -> Option<f64> {
        self.period
    }

    fn is_closed(&self) -> bool {
        let full = match self.direction {
            IsoDirection::U => self.surface.u_range(),
            IsoDirection::V => self.surface.v_range(),
        };
        if self.span == full {
            return match self.direction {
                IsoDirection::U => self.surface.is_closed_in_u(),
                IsoDirection::V => self.surface.is_closed_in_v(),
            };
        }
        // A trimmed piece is closed only when its end points meet.
        match self.end_points() {
            Ok((Some(a), Some(b))) => a.is_equal_to(b),
            _ => false,
        }
    }

    #[inline]
    fn evaluate(
        &self,
        t: f64,
        order: usize,
    ) -> Result<CurveDerivatives<Point3, Vector3>, EvalError> {
        let d = self.surface.evaluate(self.uv(t), order)?;
        Ok(match self.direction {
            IsoDirection::U => CurveDerivatives {
                point: d.point,
                d1: d.du,
                d2: d.duu,
                d3: d.duuu,
            },
            IsoDirection::V => CurveDerivatives {
                point: d.point,
                d1: d.dv,
                d2: d.dvv,
                d3: d.dvvv,
            },
        })
    }

    fn parameter_at_point(&self, point: Point3) -> Result<f64, EvalError> {
        let uv = self.surface.parameter_at_point(point)?;
        let guess = match self.direction {
            IsoDirection::U => uv.x,
            IsoDirection::V => uv.y,
        };
        refine_closest_parameter(self, point, guess)
    }
}

/// A parameter-space curve mapped onto a surface: `t ↦ S(c(t))`.
///
/// Derivatives follow from the chain rule (exact up to the third derivative), so it is
/// allocation-free and as accurate as the two evaluators. [`CurveOnSurface::new`] is untrimmed;
/// [`CurveOnSurface::with_span`] restricts it to one piece, as reported by
/// [`SurfaceEvaluator::model_curve_spans`] for a trimmed face.
#[derive(Debug)]
pub struct CurveOnSurface<'a, S: SurfaceEvaluator + ?Sized, C: CurveEvaluator2 + ?Sized> {
    surface: &'a S,
    curve: &'a C,
    span: Interval,
    period: Option<f64>,
}

impl<S: SurfaceEvaluator + ?Sized, C: CurveEvaluator2 + ?Sized> Clone for CurveOnSurface<'_, S, C> {
    fn clone(&self) -> Self {
        *self
    }
}
impl<S: SurfaceEvaluator + ?Sized, C: CurveEvaluator2 + ?Sized> Copy for CurveOnSurface<'_, S, C> {}

impl<'a, S: SurfaceEvaluator + ?Sized, C: CurveEvaluator2 + ?Sized> CurveOnSurface<'a, S, C> {
    /// Maps `curve` (in the surface's `(u, v)` space) onto `surface`.
    #[inline]
    #[must_use]
    pub fn new(surface: &'a S, curve: &'a C) -> Self {
        Self {
            surface,
            curve,
            span: curve.parameter_range(),
            period: curve.period(),
        }
    }

    /// The piece of the mapped curve over `span` (a sub-range of the parameter-space curve's
    /// range, for example one trimmed piece on a face). The piece is not periodic unless
    /// `span` is the curve's whole range.
    #[must_use]
    pub fn with_span(surface: &'a S, curve: &'a C, span: Interval) -> Self {
        let mut c = Self::new(surface, curve);
        if span != c.span {
            c.span = span;
            c.period = None;
        }
        c
    }
}

impl<S: SurfaceEvaluator + ?Sized, C: CurveEvaluator2 + ?Sized> CurveEvaluator
    for CurveOnSurface<'_, S, C>
{
    type Point = Point3;
    type Vector = Vector3;

    #[inline]
    fn parameter_range(&self) -> Interval {
        self.span
    }

    #[inline]
    fn period(&self) -> Option<f64> {
        self.period
    }

    fn evaluate(
        &self,
        t: f64,
        order: usize,
    ) -> Result<CurveDerivatives<Point3, Vector3>, EvalError> {
        let c = self.curve.evaluate(t, order)?;
        let s = self.surface.evaluate(c.point, order)?;
        let mut out = CurveDerivatives::at(s.point);
        if order >= 1 {
            let (u1, v1) = (c.d1.x, c.d1.y);
            out.d1 = s.du * u1 + s.dv * v1;
            if order >= 2 {
                let (u2, v2) = (c.d2.x, c.d2.y);
                out.d2 = s.duu * (u1 * u1)
                    + s.duv * (2.0 * u1 * v1)
                    + s.dvv * (v1 * v1)
                    + s.du * u2
                    + s.dv * v2;
                if order >= 3 {
                    let (u3, v3) = (c.d3.x, c.d3.y);
                    out.d3 = s.duuu * (u1 * u1 * u1)
                        + s.duuv * (3.0 * u1 * u1 * v1)
                        + s.duvv * (3.0 * u1 * v1 * v1)
                        + s.dvvv * (v1 * v1 * v1)
                        + s.duu * (3.0 * u1 * u2)
                        + s.duv * (3.0 * (u1 * v2 + u2 * v1))
                        + s.dvv * (3.0 * v1 * v2)
                        + s.du * u3
                        + s.dv * v3;
                }
            }
        }
        Ok(out)
    }

    fn parameter_at_point(&self, point: Point3) -> Result<f64, EvalError> {
        let uv = self.surface.parameter_at_point(point)?;
        let guess = self.curve.parameter_at_point(uv)?;
        refine_closest_parameter(self, point, guess)
    }
}
