//! The curve evaluator trait.

use crate::eval::{EvalError, check_batch, numeric, run_batch};
use crate::interval::Interval;
use crate::point::{EuclideanPoint, Point2, Point3};
use crate::tolerance::Tolerance;
use crate::vector::{EuclideanVector, Vector2, Vector3};

/// Point and derivatives of a curve at one parameter.
///
/// Produced by [`CurveEvaluator::evaluate`] for a requested derivative `order` (0 to 3).
/// Fields above the requested order are not meaningful (implementations should leave them
/// zero).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CurveDerivatives<P, V> {
    /// Position `C(t)`.
    pub point: P,
    /// First derivative `C'(t)` (order ≥ 1).
    pub d1: V,
    /// Second derivative `C''(t)` (order ≥ 2).
    pub d2: V,
    /// Third derivative `C'''(t)` (order 3).
    pub d3: V,
}

impl<P: EuclideanPoint<Vector = V>, V: EuclideanVector> CurveDerivatives<P, V> {
    /// Point only, all derivatives zero.
    #[inline]
    #[must_use]
    pub fn at(point: P) -> Self {
        Self {
            point,
            d1: V::ZERO,
            d2: V::ZERO,
            d3: V::ZERO,
        }
    }
}

/// Curvature of a curve from its first two derivatives, for any dimension.
///
/// Returns `(direction, curvature)`: `curvature = |C' × C''| / |C'|³ >= 0` and `direction` is
/// the unit vector toward the centre of curvature (the component of `C''` perpendicular to
/// `C'`, normalised), or the zero vector where the curve is straight.
///
/// Fusion's curvature output conventions match (`UNCERTAIN.md` item 19): the direction is
/// the unit perpendicular toward the centre and zero on straight pieces; every provided
/// curvature method goes through this function.
///
/// # Errors
/// [`EvalError::Degenerate`] when `d1` is exactly zero.
#[inline]
pub fn curve_curvature<V: EuclideanVector>(d1: V, d2: V) -> Result<(V, f64), EvalError> {
    let s2 = d1.length_squared();
    if s2 == 0.0 || !s2.is_finite() {
        return Err(EvalError::Degenerate);
    }
    let perp = d2 - d1 * (d2.dot(d1) / s2);
    let plen = perp.length();
    let kappa = plen / s2;
    let dir = if plen > 0.0 {
        perp * (1.0 / plen)
    } else {
        V::ZERO
    };
    Ok((dir, kappa))
}

/// Start and end point of a curve, each `None` when that end is unbounded (see
/// [`CurveEvaluator::end_points`]).
pub type EndPoints<P> = (Option<P>, Option<P>);

/// Evaluates a parametric curve.
///
/// Mirrors Fusion's 2D and 3D curve evaluators. The 2D and 3D forms are the same trait with
/// different [`Point`](Self::Point)/[`Vector`](Self::Vector) types; use the aliases
/// [`CurveEvaluator2`] and [`CurveEvaluator3`] in bounds and trait objects
/// (`&dyn CurveEvaluator3`).
///
/// # Implementing
///
/// Required: [`parameter_range`](Self::parameter_range), [`evaluate`](Self::evaluate) and
/// [`parameter_at_point`](Self::parameter_at_point). Override [`period`](Self::period) for
/// periodic curves and [`is_closed`](Self::is_closed) when closure is known exactly. Override
/// any provided method that has a closed form (for example `length_between` for lines and
/// arcs) or a faster batch path (for example span caching in NURBS batch evaluation).
///
/// Parameterisation conventions to match Fusion (the geometry crates own these): a line
/// segment runs over `[0, 1]` (not arc length); circles and arcs use the angle in radians;
/// ellipses use the eccentric angle from the major axis; NURBS use their knot range.
///
/// # Conventions of the provided methods
///
/// - Parameters outside the range: implementations validate with
///   [`check_parameter`](crate::eval::check_parameter) in `evaluate`, and every provided method
///   inherits that.
/// - Tangents are unit vectors; curvature directions are unit vectors toward the centre of
///   curvature (zero for straight pieces), see [`curve_curvature`].
/// - Batch methods require every output slice to have the input's length, write element `i`
///   for input `i`, and fail as a whole on the first failing element.
pub trait CurveEvaluator {
    /// Point type ([`Point2`] or [`Point3`]).
    type Point: EuclideanPoint<Vector = Self::Vector>;
    /// Vector type ([`Vector2`] or [`Vector3`]).
    type Vector: EuclideanVector;

    // ----- required -----

    /// Natural parameter range of the curve. Either end may be infinite (an infinite line is
    /// `(−∞, +∞)`). For a periodic curve this is one principal period.
    fn parameter_range(&self) -> Interval;

    /// Point and derivatives up to `order` (0 to 3) at parameter `t`.
    ///
    /// # Errors
    /// Out-of-range or non-finite parameters (see
    /// [`check_parameter`](crate::eval::check_parameter)), or any implementation-specific
    /// failure.
    fn evaluate(
        &self,
        t: f64,
        order: usize,
    ) -> Result<CurveDerivatives<Self::Point, Self::Vector>, EvalError>;

    /// Parameter of `point`. For a point on the curve (within model tolerance) this is its
    /// parameter; for a point off the curve, the parameter of the closest curve point (ties:
    /// the implementation's choice, documented by the implementor).
    ///
    /// # Errors
    /// Implementation-specific failures (for example a non-converging projection).
    fn parameter_at_point(&self, point: Self::Point) -> Result<f64, EvalError>;

    // ----- shape queries -----

    /// Period for a periodic curve (a full circle has `2π`), `None` otherwise.
    #[inline]
    fn period(&self) -> Option<f64> {
        None
    }

    /// True for a periodic curve.
    #[inline]
    fn is_periodic(&self) -> bool {
        self.period().is_some()
    }

    /// True when the curve is closed: periodic, or bounded with start and end points equal
    /// under the global point tolerance.
    fn is_closed(&self) -> bool {
        if self.is_periodic() {
            return true;
        }
        match self.end_points() {
            Ok((Some(a), Some(b))) => {
                a.distance_squared_to(b)
                    <= Tolerance::GLOBAL.equal_point * Tolerance::GLOBAL.equal_point
            }
            _ => false,
        }
    }

    /// Fusion's parameter extents: the parameter range when both ends are finite, `None`
    /// for a curve unbounded at either end.
    #[inline]
    fn parameter_extents(&self) -> Option<(f64, f64)> {
        let r = self.parameter_range();
        r.is_bounded().then_some((r.start, r.end))
    }

    /// Start and end points; each is `None` when that end of the range is unbounded.
    ///
    /// # Errors
    /// A failure to evaluate a bounded end is reported (it is not folded into `None`, which
    /// only ever means "unbounded").
    fn end_points(&self) -> Result<EndPoints<Self::Point>, EvalError> {
        let r = self.parameter_range();
        let at = |t: f64| -> Result<Option<Self::Point>, EvalError> {
            if t.is_finite() {
                self.point_at(t).map(Some)
            } else {
                Ok(None)
            }
        };
        Ok((at(r.start)?, at(r.end)?))
    }

    // ----- single evaluation -----

    /// Point at `t`.
    ///
    /// # Errors
    /// As [`evaluate`](Self::evaluate).
    #[inline]
    fn point_at(&self, t: f64) -> Result<Self::Point, EvalError> {
        Ok(self.evaluate(t, 0)?.point)
    }

    /// First derivative at `t`.
    ///
    /// # Errors
    /// As [`evaluate`](Self::evaluate).
    #[inline]
    fn first_derivative(&self, t: f64) -> Result<Self::Vector, EvalError> {
        Ok(self.evaluate(t, 1)?.d1)
    }

    /// Second derivative at `t`.
    ///
    /// # Errors
    /// As [`evaluate`](Self::evaluate).
    #[inline]
    fn second_derivative(&self, t: f64) -> Result<Self::Vector, EvalError> {
        Ok(self.evaluate(t, 2)?.d2)
    }

    /// Third derivative at `t`.
    ///
    /// # Errors
    /// As [`evaluate`](Self::evaluate).
    #[inline]
    fn third_derivative(&self, t: f64) -> Result<Self::Vector, EvalError> {
        Ok(self.evaluate(t, 3)?.d3)
    }

    /// Unit tangent at `t`.
    ///
    /// # Errors
    /// [`EvalError::Degenerate`] where the first derivative is exactly zero, or as
    /// [`evaluate`](Self::evaluate).
    #[inline]
    fn tangent(&self, t: f64) -> Result<Self::Vector, EvalError> {
        let d1 = self.first_derivative(t)?;
        let len = d1.length();
        if len == 0.0 || !len.is_finite() {
            return Err(EvalError::Degenerate);
        }
        Ok(d1 * (1.0 / len))
    }

    /// Curvature at `t` as `(direction, curvature)` (see [`curve_curvature`]).
    ///
    /// # Errors
    /// As [`curve_curvature`] and [`evaluate`](Self::evaluate).
    #[inline]
    fn curvature(&self, t: f64) -> Result<(Self::Vector, f64), EvalError> {
        let d = self.evaluate(t, 2)?;
        curve_curvature(d.d1, d.d2)
    }

    // ----- length -----

    /// Arc length between two parameters, always non-negative (the order of the arguments
    /// does not matter). The provided version integrates `|C'|` numerically
    /// ([`numeric::arc_length`]).
    ///
    /// # Errors
    /// Non-finite parameters, or as [`evaluate`](Self::evaluate).
    fn length_between(&self, from: f64, to: f64) -> Result<f64, EvalError> {
        numeric::arc_length(self, from, to)
    }

    /// Parameter reached by travelling `length` along the curve from `from`; a negative length
    /// travels toward smaller parameters. Provided version: [`numeric::parameter_at_length`].
    ///
    /// # Errors
    /// [`EvalError::ParameterOutOfRange`] when the length runs past a bounded end of a
    /// non-periodic curve, or as [`evaluate`](Self::evaluate).
    fn parameter_at_length(&self, from: f64, length: f64) -> Result<f64, EvalError> {
        numeric::parameter_at_length(self, from, length)
    }

    /// Polyline approximation between two parameters with chord deviation at most `tolerance`
    /// (cm), written into `out` (cleared first) and including both end points. Provided
    /// version: [`numeric::adaptive_strokes`].
    ///
    /// # Errors
    /// [`EvalError::InvalidTolerance`] for a tolerance that is not strictly positive, or as
    /// [`evaluate`](Self::evaluate).
    fn strokes(
        &self,
        from: f64,
        to: f64,
        tolerance: f64,
        out: &mut Vec<Self::Point>,
    ) -> Result<(), EvalError> {
        numeric::adaptive_strokes(self, from, to, tolerance, out)
    }

    // ----- batch evaluation -----

    /// Points at `params`, written to `out`.
    ///
    /// # Errors
    /// [`EvalError::LengthMismatch`], or the first element failure.
    fn points_at(&self, params: &[f64], out: &mut [Self::Point]) -> Result<(), EvalError> {
        run_batch(params, out, |t| self.point_at(t))
    }

    /// First derivatives at `params`, written to `out`.
    ///
    /// # Errors
    /// [`EvalError::LengthMismatch`], or the first element failure.
    fn first_derivatives(&self, params: &[f64], out: &mut [Self::Vector]) -> Result<(), EvalError> {
        run_batch(params, out, |t| self.first_derivative(t))
    }

    /// Second derivatives at `params`, written to `out`.
    ///
    /// # Errors
    /// [`EvalError::LengthMismatch`], or the first element failure.
    fn second_derivatives(
        &self,
        params: &[f64],
        out: &mut [Self::Vector],
    ) -> Result<(), EvalError> {
        run_batch(params, out, |t| self.second_derivative(t))
    }

    /// Third derivatives at `params`, written to `out`.
    ///
    /// # Errors
    /// [`EvalError::LengthMismatch`], or the first element failure.
    fn third_derivatives(&self, params: &[f64], out: &mut [Self::Vector]) -> Result<(), EvalError> {
        run_batch(params, out, |t| self.third_derivative(t))
    }

    /// Unit tangents at `params`, written to `out`.
    ///
    /// # Errors
    /// [`EvalError::LengthMismatch`], or the first element failure.
    fn tangents(&self, params: &[f64], out: &mut [Self::Vector]) -> Result<(), EvalError> {
        run_batch(params, out, |t| self.tangent(t))
    }

    /// Curvatures at `params`: directions to `directions`, magnitudes to `curvatures`.
    ///
    /// # Errors
    /// [`EvalError::LengthMismatch`] (either output), or the first element failure.
    fn curvatures(
        &self,
        params: &[f64],
        directions: &mut [Self::Vector],
        curvatures: &mut [f64],
    ) -> Result<(), EvalError> {
        check_batch(params.len(), directions.len())?;
        check_batch(params.len(), curvatures.len())?;
        for ((&t, d), k) in params
            .iter()
            .zip(directions.iter_mut())
            .zip(curvatures.iter_mut())
        {
            (*d, *k) = self.curvature(t)?;
        }
        Ok(())
    }

    /// Parameters of `points`, written to `out` (see
    /// [`parameter_at_point`](Self::parameter_at_point)).
    ///
    /// # Errors
    /// [`EvalError::LengthMismatch`], or the first element failure.
    fn parameters_at_points(
        &self,
        points: &[Self::Point],
        out: &mut [f64],
    ) -> Result<(), EvalError> {
        run_batch(points, out, |p| self.parameter_at_point(p))
    }
}

/// A 2D curve evaluator: [`CurveEvaluator`] with [`Point2`]/[`Vector2`]. Implemented
/// automatically; usable as `dyn CurveEvaluator2`.
pub trait CurveEvaluator2: CurveEvaluator<Point = Point2, Vector = Vector2> {}
impl<T: CurveEvaluator<Point = Point2, Vector = Vector2> + ?Sized> CurveEvaluator2 for T {}

/// A 3D curve evaluator: [`CurveEvaluator`] with [`Point3`]/[`Vector3`]. Implemented
/// automatically; usable as `dyn CurveEvaluator3`.
pub trait CurveEvaluator3: CurveEvaluator<Point = Point3, Vector = Vector3> {}
impl<T: CurveEvaluator<Point = Point3, Vector = Vector3> + ?Sized> CurveEvaluator3 for T {}
