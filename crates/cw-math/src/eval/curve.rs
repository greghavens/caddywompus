//! The curve evaluator trait.

use crate::eval::{EvalError, bounded_curve_parameter_check, check_batch, numeric, run_batch};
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
/// Returns `(direction, curvature)`. The curvature vector `v` is
/// [`EuclideanVector::curvature_vector`] (`((d1 × d2) × d1) / |d1|⁴` in 3D, the matching
/// plane formula in 2D), and the curvature is `|v| = |d1 × d2| / |d1|³`, never negative. The
/// direction is `v` itself when `v` is zero-length (squared length at most `1e-24`), so a
/// straight piece gives the zero vector; otherwise it is `v` normalised under the global
/// vector tolerance, which leaves a curvature at or below `1e-12` with an unnormalised
/// direction whose length is the curvature. A zero `d1` gives NaN for both and is not an
/// error.
#[inline]
#[must_use]
pub fn curve_curvature<V: EuclideanVector>(d1: V, d2: V) -> (V, f64) {
    let v = V::curvature_vector(d1, d2);
    let k = v.length();
    let s2 = v.length_squared();
    let dir = if s2 <= 1e-24 {
        v
    } else {
        let len = s2.sqrt();
        if len > Tolerance::GLOBAL.equal_vector {
            v * (1.0 / len)
        } else {
            v
        }
    };
    (dir, k)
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
/// [`validate_parameter`](Self::validate_parameter) for line segments, infinite lines and
/// conics, and the computation hooks [`raw_length_between`](Self::raw_length_between),
/// [`raw_parameter_at_length`](Self::raw_parameter_at_length) and
/// [`raw_strokes`](Self::raw_strokes) where a closed form exists (lines, circles, conics).
/// Batch methods can be overridden for a faster path.
///
/// Parameterisation conventions to match Fusion (the geometry crates own these): a line
/// segment runs over `[0, 1]` (not arc length); circles and arcs use the angle in radians;
/// ellipses use the eccentric angle from the major axis; NURBS use their knot range.
///
/// # Conventions of the provided methods
///
/// - Every single-parameter method first runs
///   [`validate_parameter`](Self::validate_parameter) on its parameter(s), then evaluates at
///   the given parameter: an accepted parameter outside the range gives the extrapolated
///   value, and a NaN parameter gives NaN results.
/// - The tangent is the first derivative as evaluated (not normalised, zero where the curve
///   stops). Curvature follows [`curve_curvature`].
/// - Batch methods follow [`run_batch`]: an empty input fails, output slices must match the
///   input's length, and every element is validated before anything is written.
pub trait CurveEvaluator {
    /// Point type ([`Point2`] or [`Point3`]).
    type Point: EuclideanPoint<Vector = Self::Vector>;
    /// Vector type ([`Vector2`] or [`Vector3`]).
    type Vector: EuclideanVector;

    // ----- required -----

    /// Natural parameter range of the curve. Either end may be infinite (an infinite line is
    /// `(−∞, +∞)`). For a periodic curve this is one principal period.
    fn parameter_range(&self) -> Interval;

    /// Point and derivatives up to `order` (0 to 3) at parameter `t`, computed at `t` as given
    /// (no validation, no clamping): outside the range the curve's own formula is
    /// extrapolated, and a NaN parameter gives NaN values.
    ///
    /// # Errors
    /// Implementation-specific failures only.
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
                self.evaluate(t, 0).map(|d| Some(d.point))
            } else {
                Ok(None)
            }
        };
        Ok((at(r.start)?, at(r.end)?))
    }

    // ----- validation -----

    /// Whether `t` may be evaluated. The provided version is the rule for bounded curves
    /// such as NURBS ([`bounded_curve_parameter_check`]); line segments
    /// ([`segment_parameter_valid`](crate::eval::segment_parameter_valid)), infinite lines
    /// (every parameter) and conics
    /// ([`angle_parameter_check`](crate::eval::angle_parameter_check)) override it.
    ///
    /// # Errors
    /// [`EvalError::ParameterOutOfRange`] for a rejected parameter, or the overriding rule's
    /// errors.
    #[inline]
    fn validate_parameter(&self, t: f64) -> Result<(), EvalError> {
        bounded_curve_parameter_check(self, t)
    }

    // ----- single evaluation -----

    /// Point at `t`.
    ///
    /// # Errors
    /// As [`validate_parameter`](Self::validate_parameter) and [`evaluate`](Self::evaluate).
    #[inline]
    fn point_at(&self, t: f64) -> Result<Self::Point, EvalError> {
        self.validate_parameter(t)?;
        Ok(self.evaluate(t, 0)?.point)
    }

    /// First derivative at `t`.
    ///
    /// # Errors
    /// As [`point_at`](Self::point_at).
    #[inline]
    fn first_derivative(&self, t: f64) -> Result<Self::Vector, EvalError> {
        self.validate_parameter(t)?;
        Ok(self.evaluate(t, 1)?.d1)
    }

    /// Second derivative at `t`.
    ///
    /// # Errors
    /// As [`point_at`](Self::point_at).
    #[inline]
    fn second_derivative(&self, t: f64) -> Result<Self::Vector, EvalError> {
        self.validate_parameter(t)?;
        Ok(self.evaluate(t, 2)?.d2)
    }

    /// Third derivative at `t`.
    ///
    /// # Errors
    /// As [`point_at`](Self::point_at).
    #[inline]
    fn third_derivative(&self, t: f64) -> Result<Self::Vector, EvalError> {
        self.validate_parameter(t)?;
        Ok(self.evaluate(t, 3)?.d3)
    }

    /// Tangent at `t`: the first derivative exactly as evaluated, not normalised. Where the
    /// first derivative vanishes the tangent is the zero vector (not an error).
    ///
    /// # Errors
    /// As [`point_at`](Self::point_at).
    #[inline]
    fn tangent(&self, t: f64) -> Result<Self::Vector, EvalError> {
        self.first_derivative(t)
    }

    /// Curvature at `t` as `(direction, curvature)` (see [`curve_curvature`]).
    ///
    /// # Errors
    /// As [`point_at`](Self::point_at).
    #[inline]
    fn curvature(&self, t: f64) -> Result<(Self::Vector, f64), EvalError> {
        self.validate_parameter(t)?;
        let d = self.evaluate(t, 2)?;
        Ok(curve_curvature(d.d1, d.d2))
    }

    // ----- length -----

    /// Arc length from `from` to `to`, after validating both parameters. The value comes from
    /// [`raw_length_between`](Self::raw_length_between): signed for general curves
    /// (negative when `to < from`), unsigned for lines and circular arcs.
    ///
    /// # Errors
    /// As [`validate_parameter`](Self::validate_parameter) for either parameter, or as
    /// [`evaluate`](Self::evaluate).
    fn length_between(&self, from: f64, to: f64) -> Result<f64, EvalError> {
        self.validate_parameter(from)?;
        self.validate_parameter(to)?;
        self.raw_length_between(from, to)
    }

    /// The length computation behind [`length_between`](Self::length_between), without
    /// validation. Provided version: the signed adaptive integral of the speed
    /// ([`numeric::arc_length`]). Lines and circular arcs override it with their closed
    /// forms ([`numeric::line_length`], [`numeric::circular_length`]).
    ///
    /// # Errors
    /// Evaluation failures.
    fn raw_length_between(&self, from: f64, to: f64) -> Result<f64, EvalError> {
        numeric::arc_length(self, from, to)
    }

    /// Parameter reached by travelling `length` along the curve from `from` (a negative
    /// length travels toward smaller parameters). Only `from` is validated; `length` flows
    /// through as given.
    ///
    /// A 2D curve first clamps against its bounded ends: when the length from `from` to the
    /// upper end ([`raw_length_between`](Self::raw_length_between)) is less than `length`
    /// the upper end is returned, otherwise when `length` is less than the length from
    /// `from` to the lower end the lower end is returned. Every other case, and every 3D
    /// curve, uses [`raw_parameter_at_length`](Self::raw_parameter_at_length), which never
    /// fails on an overrun.
    ///
    /// # Errors
    /// As [`validate_parameter`](Self::validate_parameter) for `from`, or evaluation
    /// failures.
    fn parameter_at_length(&self, from: f64, length: f64) -> Result<f64, EvalError> {
        self.validate_parameter(from)?;
        if Self::Vector::DIMENSION == 2 {
            let r = self.parameter_range();
            if r.end.is_finite() && self.raw_length_between(from, r.end)? < length {
                return Ok(r.end);
            }
            if r.start.is_finite() && length < self.raw_length_between(from, r.start)? {
                return Ok(r.start);
            }
        }
        self.raw_parameter_at_length(from, length)
    }

    /// The search behind [`parameter_at_length`](Self::parameter_at_length), without
    /// validation or the 2D clamp. Provided version: [`numeric::parameter_at_length`]. Lines
    /// and circular arcs override it with [`numeric::line_parameter_at_length`] and
    /// [`numeric::circular_parameter_at_length`].
    ///
    /// # Errors
    /// Evaluation failures.
    fn raw_parameter_at_length(&self, from: f64, length: f64) -> Result<f64, EvalError> {
        numeric::parameter_at_length(self, from, length)
    }

    /// Polyline approximation from `from` to `to` with chord deviation `tolerance` (cm),
    /// written into `out` (cleared first). Checks, in order: `from` and `to` with
    /// [`validate_parameter`](Self::validate_parameter), then `tolerance <= 0` (a NaN
    /// tolerance passes); then [`raw_strokes`](Self::raw_strokes) produces the points.
    ///
    /// # Errors
    /// As [`validate_parameter`](Self::validate_parameter),
    /// [`EvalError::InvalidTolerance`] for `tolerance <= 0`, or evaluation failures.
    fn strokes(
        &self,
        from: f64,
        to: f64,
        tolerance: f64,
        out: &mut Vec<Self::Point>,
    ) -> Result<(), EvalError> {
        self.validate_parameter(from)?;
        self.validate_parameter(to)?;
        if tolerance <= 0.0 {
            return Err(EvalError::InvalidTolerance);
        }
        self.raw_strokes(from, to, tolerance, out)
    }

    /// The point generation behind [`strokes`](Self::strokes), without validation. Provided
    /// version: midpoint subdivision ([`numeric::subdivision_strokes`]). Circles, arcs and
    /// ellipses override it with the fixed-step sampler ([`numeric::conic_strokes`]).
    ///
    /// # Errors
    /// Evaluation failures.
    fn raw_strokes(
        &self,
        from: f64,
        to: f64,
        tolerance: f64,
        out: &mut Vec<Self::Point>,
    ) -> Result<(), EvalError> {
        numeric::subdivision_strokes(self, from, to, tolerance, out)
    }

    // ----- batch evaluation -----

    /// Points at `params`, written to `out`.
    ///
    /// # Errors
    /// As [`run_batch`] with [`validate_parameter`](Self::validate_parameter).
    fn points_at(&self, params: &[f64], out: &mut [Self::Point]) -> Result<(), EvalError> {
        run_batch(
            params,
            out,
            |t| self.validate_parameter(t),
            |t| Ok(self.evaluate(t, 0)?.point),
        )
    }

    /// First derivatives at `params`, written to `out`.
    ///
    /// # Errors
    /// As [`points_at`](Self::points_at).
    fn first_derivatives(&self, params: &[f64], out: &mut [Self::Vector]) -> Result<(), EvalError> {
        run_batch(
            params,
            out,
            |t| self.validate_parameter(t),
            |t| Ok(self.evaluate(t, 1)?.d1),
        )
    }

    /// Second derivatives at `params`, written to `out`.
    ///
    /// # Errors
    /// As [`points_at`](Self::points_at).
    fn second_derivatives(
        &self,
        params: &[f64],
        out: &mut [Self::Vector],
    ) -> Result<(), EvalError> {
        run_batch(
            params,
            out,
            |t| self.validate_parameter(t),
            |t| Ok(self.evaluate(t, 2)?.d2),
        )
    }

    /// Third derivatives at `params`, written to `out`.
    ///
    /// # Errors
    /// As [`points_at`](Self::points_at).
    fn third_derivatives(&self, params: &[f64], out: &mut [Self::Vector]) -> Result<(), EvalError> {
        run_batch(
            params,
            out,
            |t| self.validate_parameter(t),
            |t| Ok(self.evaluate(t, 3)?.d3),
        )
    }

    /// Tangents (first derivatives as evaluated) at `params`, written to `out`.
    ///
    /// # Errors
    /// As [`points_at`](Self::points_at).
    fn tangents(&self, params: &[f64], out: &mut [Self::Vector]) -> Result<(), EvalError> {
        self.first_derivatives(params, out)
    }

    /// Curvatures at `params`: directions to `directions`, magnitudes to `curvatures`.
    ///
    /// # Errors
    /// As [`points_at`](Self::points_at) (either output's length is checked).
    fn curvatures(
        &self,
        params: &[f64],
        directions: &mut [Self::Vector],
        curvatures: &mut [f64],
    ) -> Result<(), EvalError> {
        check_batch(params.len(), directions.len())?;
        check_batch(params.len(), curvatures.len())?;
        for &t in params {
            self.validate_parameter(t)?;
        }
        for ((&t, d), k) in params
            .iter()
            .zip(directions.iter_mut())
            .zip(curvatures.iter_mut())
        {
            let e = self.evaluate(t, 2)?;
            (*d, *k) = curve_curvature(e.d1, e.d2);
        }
        Ok(())
    }

    /// Parameters of `points`, written to `out` (see
    /// [`parameter_at_point`](Self::parameter_at_point)).
    ///
    /// # Errors
    /// As [`check_batch`], or the first element failure.
    fn parameters_at_points(
        &self,
        points: &[Self::Point],
        out: &mut [f64],
    ) -> Result<(), EvalError> {
        run_batch(points, out, |_| Ok(()), |p| self.parameter_at_point(p))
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
