//! The surface evaluator trait.

use crate::bbox::BoundingBox2;
use crate::eval::{CurveEvaluator2, EvalError, IsoDirection, check_batch, check_uv, run_batch};
use crate::interval::Interval;
use crate::point::{Point2, Point3};
use crate::vector::Vector3;

/// Point and partial derivatives of a surface at one `(u, v)`.
///
/// Produced by [`SurfaceEvaluator::evaluate`] for a requested `order` (0 to 3). Fields above
/// the requested order are not meaningful (implementations should leave them zero). All four
/// third partials are carried (Fusion exposes only `uuu` and `vvv`, but composing a curve on
/// the surface needs the mixed ones too).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct SurfaceDerivatives {
    /// Position `S(u, v)`.
    pub point: Point3,
    /// `∂S/∂u`.
    pub du: Vector3,
    /// `∂S/∂v`.
    pub dv: Vector3,
    /// `∂²S/∂u²`.
    pub duu: Vector3,
    /// `∂²S/∂u∂v`.
    pub duv: Vector3,
    /// `∂²S/∂v²`.
    pub dvv: Vector3,
    /// `∂³S/∂u³`.
    pub duuu: Vector3,
    /// `∂³S/∂u²∂v`.
    pub duuv: Vector3,
    /// `∂³S/∂u∂v²`.
    pub duvv: Vector3,
    /// `∂³S/∂v³`.
    pub dvvv: Vector3,
}

impl SurfaceDerivatives {
    /// Point only, all derivatives zero.
    #[inline]
    #[must_use]
    pub fn at(point: Point3) -> Self {
        Self {
            point,
            ..Self::default()
        }
    }
}

/// Periodicity of one surface parameter direction.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Periodicity {
    /// Period (> 0).
    pub period: f64,
    /// Start of the principal period.
    pub start: f64,
}

/// Length of the periodicity array for a non-periodic direction: `[0, 0]`, the same length
/// as a periodic direction's `[period, start]`.
pub const NOT_PERIODIC_ARRAY_LEN: usize = 2;

impl Periodicity {
    /// The periodicity array for an optional periodicity: `[period, start]` when periodic,
    /// otherwise `[0, 0]`. Returned as a fixed buffer and the number of valid entries, which
    /// is always 2.
    #[inline]
    #[must_use]
    pub fn to_fusion_array(p: Option<Periodicity>) -> ([f64; 2], usize) {
        match p {
            Some(p) => ([p.period, p.start], 2),
            None => ([0.0, 0.0], NOT_PERIODIC_ARRAY_LEN),
        }
    }
}

/// Parameter values in one direction where a surface degenerates (for example the poles of a
/// sphere, or the apex of a cone). Any number of values is allowed; the empty set
/// ([`Singularities::NONE`]) does not allocate.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Singularities {
    values: Vec<f64>,
}

impl Singularities {
    /// No singularities.
    pub const NONE: Singularities = Singularities { values: Vec::new() };

    /// Builds from the given values, in the given order.
    #[must_use]
    pub fn new(values: &[f64]) -> Self {
        Self {
            values: values.to_vec(),
        }
    }

    /// The values.
    #[inline]
    #[must_use]
    pub fn as_slice(&self) -> &[f64] {
        &self.values
    }

    /// True when there are none.
    #[inline]
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.values.is_empty()
    }
}

impl From<Vec<f64>> for Singularities {
    #[inline]
    fn from(values: Vec<f64>) -> Self {
        Self { values }
    }
}

/// Parameter-space anomalies of a surface, as Fusion reports them.
#[derive(Clone, Debug, PartialEq)]
pub struct ParamAnomaly {
    /// Periodicity in U, if periodic.
    pub periodicity_u: Option<Periodicity>,
    /// Periodicity in V, if periodic.
    pub periodicity_v: Option<Periodicity>,
    /// Singular U values.
    pub singularities_u: Singularities,
    /// Singular V values.
    pub singularities_v: Singularities,
    /// True when the U range is unbounded at either end.
    pub unbounded_u: bool,
    /// True when the V range is unbounded at either end.
    pub unbounded_v: bool,
}

/// Curvature output at one surface point (see [`principal_curvatures`]).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PrincipalCurvatures {
    /// Tangent direction reported with the maximum curvature (unit unless zero-length).
    pub max_tangent: Vector3,
    /// Reported maximum curvature.
    pub max_curvature: f64,
    /// Reported minimum curvature.
    pub min_curvature: f64,
}

/// Value reported for a curvature whose denominator vanishes (`−1e12` when the numerator is
/// non-negative, `+1e12` otherwise).
const FLAT_CURVATURE: f64 = 1e12;

/// Curvature output of a geometry surface evaluator from the derivatives `d` and the unit
/// normal `n` (the vector [`SurfaceEvaluator::normal_at_parameter`] returns).
///
/// The formula combines, in this order, `D0 = du`, `D1 = duu`, `D2 = dv`, `D3 = dvv`,
/// `D4 = duv`: `e = D0·D0`, `f = D1·D0`, `g = D1·D1`, `l = N·D2`, `p = N·D3`, `q = N·D4`;
/// `A = p·f − q·g`, `B = p·e + g·l`, `C = q·e − l·f`; `s = sqrt(|B² − 4AC|)`, `r1 = B − s`,
/// `r2 = s + B`. Two coefficient pairs follow: `(r1, −2C)` and `(−2A, r1)` when
/// `|r2| < |r1|`, else `(−2A, r2)` and `(r2, −2C)`; the second pair is negated when the pairs
/// turn clockwise. Each pair `(x, y)` gives the direction `x·D0 + y·D1` (normalised unless
/// zero-length) and the value `−num/den` with `num = q·x² + l·2xy + p·y²` and
/// `den = f·2xy + e·x² + g·y²` (`∓1e12` when `den` is zero).
///
/// Output: when the first value is at least the second, it is the maximum with its direction
/// and the second is the minimum; otherwise (including NaN) the second value is reported as
/// both maximum and minimum, with its direction. A plane or cylinder therefore reports
/// `−1e12` for both with a zero tangent. This is the geometry evaluator's own formula, not the
/// textbook principal curvatures.
#[must_use]
pub fn principal_curvatures(d: &SurfaceDerivatives, n: Vector3) -> PrincipalCurvatures {
    let (d0, d1, d2, d3, d4) = (d.du, d.duu, d.dv, d.dvv, d.duv);
    let e = (d0.y * d0.y + d0.x * d0.x) + d0.z * d0.z;
    let f = (d1.y * d0.y + d1.x * d0.x) + d1.z * d0.z;
    let g = (d1.y * d1.y + d1.x * d1.x) + d1.z * d1.z;
    let l = (n.y * d2.y + n.x * d2.x) + n.z * d2.z;
    let p = (n.y * d3.y + n.x * d3.x) + n.z * d3.z;
    let q = (n.y * d4.y + n.x * d4.x) + n.z * d4.z;
    let a = p * f - q * g;
    let b = p * e - (-g) * l;
    let c = q * e - l * f;
    let s = (b * b - (a * 4.0) * c).abs().sqrt();
    let r1 = b - s;
    let r2 = s + b;
    let a2 = a * (-2.0);
    let c2 = c * (-2.0);
    let ((x1, y1), (mut x2, mut y2)) = if r2.abs() < r1.abs() {
        ((r1, c2), (a2, r1))
    } else {
        ((a2, r2), (r2, c2))
    };
    if (y2 * x1 - x2 * y1) < 0.0 {
        x2 = -x2;
        y2 = -y2;
    }
    let pair = |x: f64, y: f64| -> (Vector3, f64) {
        let mut t = d0 * x + d1 * y;
        if (t.y * t.y + t.x * t.x) + t.z * t.z > 1e-24 {
            t = t.normalized();
        }
        let xx = x * x;
        let yy = y * y;
        let xy = (x + x) * y;
        let num = (q * xx + l * xy) + p * yy;
        let den = (f * xy + e * xx) + g * yy;
        let k = if den == 0.0 {
            if 0.0 <= num {
                -FLAT_CURVATURE
            } else {
                FLAT_CURVATURE
            }
        } else {
            (-num) / den
        };
        (t, k)
    };
    let (t1, k1) = pair(x1, y1);
    let (t2, k2) = pair(x2, y2);
    if k1 >= k2 {
        PrincipalCurvatures {
            max_tangent: t1,
            max_curvature: k1,
            min_curvature: k2,
        }
    } else {
        PrincipalCurvatures {
            max_tangent: t2,
            max_curvature: k2,
            min_curvature: k2,
        }
    }
}

/// Tolerance of the zero-partial test of [`surface_normal`] (cm per unit parameter).
pub const ZERO_PARTIAL_TOLERANCE: f64 = 1e-10;

/// Smallest squared length of `du × dv` (and of the limit normal) that is normalised.
const NORMAL_MIN_SQUARED: f64 = 1e-20;

/// Unit vector `v / |v|` (division per component) when `|v|² >= 1e-20`, else zero.
#[inline]
fn unit_or_zero(v: Vector3) -> Vector3 {
    let s2 = (v.x * v.x + v.y * v.y) + v.z * v.z;
    if s2 >= NORMAL_MIN_SQUARED {
        v / s2.sqrt()
    } else {
        Vector3::ZERO
    }
}

/// True when every component lies in `[−tol, tol]` and the squared length is at most `tol²`.
#[inline]
fn is_zero_partial(v: Vector3) -> bool {
    let tol = ZERO_PARTIAL_TOLERANCE;
    let within = |c: f64| -tol <= c && c <= tol;
    within(v.x) && within(v.y) && within(v.z) && (v.y * v.y + v.x * v.x) + v.z * v.z <= tol * tol
}

/// The general surface normal from the partials in `d` (first and second order).
///
/// 1. `n = du × dv`; when `|n|² >= 1e-20` (an absolute threshold) the result is `n / |n|`.
/// 2. Otherwise, when both partials are zero ([`ZERO_PARTIAL_TOLERANCE`] per component and
///    in squared length), the result is the zero vector.
/// 3. Otherwise a limit normal from the second partials: `duv × dv` when `du` is zero
///    (negated when `v_past_mid`), `du × duv` when `dv` is zero (negated when `u_past_mid`),
///    and for parallel partials `a = duu × dv + du × duv`, `b = du × dvv + duv × dv`: `b`
///    (negated when `v_past_mid`) when `|a|² <= |b|²`, else `a` (negated when `u_past_mid`).
///    It is normalised the same way, or zero when shorter.
///
/// `u_past_mid` / `v_past_mid` say whether the parameter lies past the midpoint of its range.
/// The normal is never an error.
#[must_use]
pub fn surface_normal(d: &SurfaceDerivatives, u_past_mid: bool, v_past_mid: bool) -> Vector3 {
    let n = d.du.cross(d.dv);
    if (n.x * n.x + n.y * n.y) + n.z * n.z >= NORMAL_MIN_SQUARED {
        return unit_or_zero(n);
    }
    let du_zero = is_zero_partial(d.du);
    let dv_zero = is_zero_partial(d.dv);
    if du_zero && dv_zero {
        return Vector3::ZERO;
    }
    let flip = |m: Vector3, past: bool| if past { -m } else { m };
    let m = if du_zero {
        flip(d.duv.cross(d.dv), v_past_mid)
    } else if dv_zero {
        flip(d.du.cross(d.duv), u_past_mid)
    } else {
        let a = d.duu.cross(d.dv) + d.du.cross(d.duv);
        let b = d.du.cross(d.dvv) + d.duv.cross(d.dv);
        if a.length_squared() <= b.length_squared() {
            flip(b, v_past_mid)
        } else {
            flip(a, u_past_mid)
        }
    };
    unit_or_zero(m)
}

/// Fusion's parametric-range box from the U and V ranges: X holds U, Y holds V. Per
/// direction: both ends finite are reported as is; only an upper end gives
/// `[−f64::MAX, upper]`; only a lower end gives `[lower, f64::MAX]`; no finite end gives
/// `[0, 0]`.
#[must_use]
pub fn fusion_parametric_range(u: Interval, v: Interval) -> BoundingBox2 {
    fn map(i: Interval) -> (f64, f64) {
        match (i.start.is_finite(), i.end.is_finite()) {
            (true, true) => (i.start, i.end),
            (false, true) => (-f64::MAX, i.end),
            (true, false) => (i.start, f64::MAX),
            (false, false) => (0.0, 0.0),
        }
    }
    let (u0, u1) = map(u);
    let (v0, v1) = map(v);
    BoundingBox2 {
        min: Point2::new(u0, v0),
        max: Point2::new(u1, v1),
    }
}

/// Midpoint of a parameter range, `(start + end) · 0.5` (NaN for an unbounded range, which
/// is never exceeded).
#[inline]
fn range_mid(r: Interval) -> f64 {
    (r.start + r.end) * 0.5
}

/// Evaluates a parametric surface `S(u, v)`.
///
/// Mirrors Fusion's surface evaluator. Parameters are passed as [`Point2`] with `x = u` and
/// `y = v`, as in Fusion.
///
/// # Implementing
///
/// Required: [`u_range`](Self::u_range), [`v_range`](Self::v_range),
/// [`evaluate`](Self::evaluate) and [`parameter_at_point`](Self::parameter_at_point). Override
/// the period, closure and singularity queries as they apply, `normal_at_parameter` where the
/// surface has a closed-form normal (planes, spheres, tori, cones, cylinders) or where the
/// face orientation flips the normal, and any batch method with a faster path.
///
/// Iso-parametric curves and curves mapped from parameter space are provided as zero-copy
/// adapters that implement [`CurveEvaluator3`](crate::eval::CurveEvaluator3):
/// [`IsoCurve`](crate::eval::IsoCurve) and [`CurveOnSurface`](crate::eval::CurveOnSurface).
/// They work with `&dyn SurfaceEvaluator` too.
///
/// # Conventions of the provided methods
///
/// - Point and derivative queries validate their parameters with
///   [`validate_uv`](Self::validate_uv) first. The normal and curvature queries do not: they
///   evaluate at any parameter.
/// - The normal follows [`surface_normal`] and never fails for degenerate partials.
/// - Curvature follows [`principal_curvatures`].
/// - A geometry evaluator reports no iso curve ([`iso_curve_spans`](Self::iso_curve_spans)
///   gives no pieces); face evaluators override it.
/// - [`area`](Self::area) fails with [`EvalError::NotSupported`]: Fusion provides area only
///   for face (topology) evaluators; in this trait, face evaluators override the provided
///   version.
/// - Batch methods follow [`run_batch`]: an empty input fails, output slices must match the
///   input's length, and every element is validated before anything is written.
pub trait SurfaceEvaluator {
    // ----- required -----

    /// Natural U range. Either end may be infinite. For a periodic direction this is one
    /// principal period.
    fn u_range(&self) -> Interval;

    /// Natural V range (same rules as [`u_range`](Self::u_range)).
    fn v_range(&self) -> Interval;

    /// Point and partials up to `order` (0 to 3) at `uv`, computed at `uv` as given (no
    /// validation).
    ///
    /// # Errors
    /// Implementation-specific failures only.
    fn evaluate(&self, uv: Point2, order: usize) -> Result<SurfaceDerivatives, EvalError>;

    /// Parameters of `point`. For a point on the surface (within model tolerance) this is its
    /// parameter pair; for a point off the surface, generally the parameters of the closest
    /// surface point (not guaranteed far from the surface, as in Fusion).
    ///
    /// # Errors
    /// Implementation-specific failures.
    fn parameter_at_point(&self, point: Point3) -> Result<Point2, EvalError>;

    // ----- shape queries -----

    /// U period, `None` when not periodic in U.
    #[inline]
    fn period_u(&self) -> Option<f64> {
        None
    }

    /// V period, `None` when not periodic in V.
    #[inline]
    fn period_v(&self) -> Option<f64> {
        None
    }

    /// True when closed in U. Provided version: periodic in U.
    #[inline]
    fn is_closed_in_u(&self) -> bool {
        self.period_u().is_some()
    }

    /// True when closed in V. Provided version: periodic in V.
    #[inline]
    fn is_closed_in_v(&self) -> bool {
        self.period_v().is_some()
    }

    /// U values where the surface degenerates. Provided version: none.
    #[inline]
    fn singularities_u(&self) -> Singularities {
        Singularities::NONE
    }

    /// V values where the surface degenerates. Provided version: none.
    #[inline]
    fn singularities_v(&self) -> Singularities {
        Singularities::NONE
    }

    /// Fusion's parameter-anomaly data. A periodic direction reports its period and the lower
    /// end of its range (0 when that end is unbounded).
    fn param_anomaly(&self) -> ParamAnomaly {
        let (u, v) = (self.u_range(), self.v_range());
        let start = |r: Interval| if r.start.is_finite() { r.start } else { 0.0 };
        ParamAnomaly {
            periodicity_u: self.period_u().map(|period| Periodicity {
                period,
                start: start(u),
            }),
            periodicity_v: self.period_v().map(|period| Periodicity {
                period,
                start: start(v),
            }),
            singularities_u: self.singularities_u(),
            singularities_v: self.singularities_v(),
            unbounded_u: !u.is_bounded(),
            unbounded_v: !v.is_bounded(),
        }
    }

    /// Fusion's parametric-range box (see [`fusion_parametric_range`]).
    #[inline]
    fn parametric_range(&self) -> BoundingBox2 {
        fusion_parametric_range(self.u_range(), self.v_range())
    }

    /// cw-math's default face-membership rule for a geometry evaluator: `uv` lies inside the U
    /// and V ranges (inclusive). In this trait, face evaluators override the provided version
    /// with a trimmed-face test; Fusion's face evaluators report trimmed-face membership
    /// results.
    #[inline]
    fn is_parameter_on_face(&self, uv: Point2) -> bool {
        self.u_range().contains(uv.x) && self.v_range().contains(uv.y)
    }

    /// Iso-curve pieces: the parameter spans (in the running direction) of the iso curve with
    /// the other parameter held at `fixed`, written to `out` in parameter order (`out` is
    /// cleared first). Build each piece with
    /// [`IsoCurve::with_span`](crate::eval::IsoCurve::with_span).
    ///
    /// A geometry evaluator reports no iso curve: the provided version clears `out` and
    /// succeeds, whatever `fixed` and `direction` are. Face evaluators override it to report
    /// the pieces of the iso line trimmed to the face, which can be several.
    ///
    /// # Errors
    /// None in the provided version; implementation failures in overrides.
    fn iso_curve_spans(
        &self,
        fixed: f64,
        direction: IsoDirection,
        out: &mut Vec<Interval>,
    ) -> Result<(), EvalError> {
        let _ = (fixed, direction);
        out.clear();
        Ok(())
    }

    /// Model-curve pieces: the parameter spans of `curve` (a
    /// curve in this surface's `(u, v)` space) whose images form the model curve, written to
    /// `out` in parameter order (`out` is cleared first). Build each piece with
    /// [`CurveOnSurface::with_span`](crate::eval::CurveOnSurface::with_span).
    ///
    /// The provided version is the geometry-evaluator rule: one untrimmed piece over the
    /// curve's whole range. Face evaluators override it to report the pieces inside the face.
    ///
    /// # Errors
    /// Implementation failures.
    fn model_curve_spans(
        &self,
        curve: &dyn CurveEvaluator2,
        out: &mut Vec<Interval>,
    ) -> Result<(), EvalError> {
        out.clear();
        out.push(curve.parameter_range());
        Ok(())
    }

    /// Surface area. Geometry evaluators do not support it (as in Fusion); face evaluators
    /// override it.
    ///
    /// # Errors
    /// [`EvalError::NotSupported`] in the provided version.
    #[inline]
    fn area(&self) -> Result<f64, EvalError> {
        Err(EvalError::NotSupported)
    }

    // ----- validation -----

    /// Whether `uv` may be evaluated by the point and derivative queries. Provided version:
    /// [`check_uv`] over the ranges and periods.
    ///
    /// # Errors
    /// As [`check_uv`].
    #[inline]
    fn validate_uv(&self, uv: Point2) -> Result<(), EvalError> {
        check_uv(
            self.u_range(),
            self.v_range(),
            self.period_u(),
            self.period_v(),
            uv,
        )
    }

    // ----- single evaluation -----

    /// Point at `uv`.
    ///
    /// # Errors
    /// As [`validate_uv`](Self::validate_uv) and [`evaluate`](Self::evaluate).
    #[inline]
    fn point_at(&self, uv: Point2) -> Result<Point3, EvalError> {
        self.validate_uv(uv)?;
        Ok(self.evaluate(uv, 0)?.point)
    }

    /// First partials `(du, dv)` at `uv`.
    ///
    /// # Errors
    /// As [`point_at`](Self::point_at).
    #[inline]
    fn first_derivative(&self, uv: Point2) -> Result<(Vector3, Vector3), EvalError> {
        self.validate_uv(uv)?;
        let d = self.evaluate(uv, 1)?;
        Ok((d.du, d.dv))
    }

    /// Second partials `(duu, duv, dvv)` at `uv`.
    ///
    /// # Errors
    /// As [`point_at`](Self::point_at).
    #[inline]
    fn second_derivative(&self, uv: Point2) -> Result<(Vector3, Vector3, Vector3), EvalError> {
        self.validate_uv(uv)?;
        let d = self.evaluate(uv, 2)?;
        Ok((d.duu, d.duv, d.dvv))
    }

    /// Pure third partials `(duuu, dvvv)` at `uv` (the mixed ones are not part of Fusion's
    /// interface; use [`evaluate`](Self::evaluate) for them).
    ///
    /// # Errors
    /// As [`point_at`](Self::point_at).
    #[inline]
    fn third_derivative(&self, uv: Point2) -> Result<(Vector3, Vector3), EvalError> {
        self.validate_uv(uv)?;
        let d = self.evaluate(uv, 3)?;
        Ok((d.duuu, d.dvvv))
    }

    /// Unit normal at `uv`, at any parameter (no range check). Provided version: the general
    /// rule of [`surface_normal`] on derivatives up to order 2, with the range midpoints
    /// deciding the side of a limit normal. Degenerate partials give a limit normal or the
    /// zero vector, never an error.
    ///
    /// # Errors
    /// As [`evaluate`](Self::evaluate).
    #[inline]
    fn normal_at_parameter(&self, uv: Point2) -> Result<Vector3, EvalError> {
        let d = self.evaluate(uv, 2)?;
        Ok(surface_normal(
            &d,
            uv.x > range_mid(self.u_range()),
            uv.y > range_mid(self.v_range()),
        ))
    }

    /// Unit normal at a point that should lie on the surface (its parameters are found with
    /// [`parameter_at_point`](Self::parameter_at_point)).
    ///
    /// # Errors
    /// As [`parameter_at_point`](Self::parameter_at_point) and
    /// [`normal_at_parameter`](Self::normal_at_parameter).
    #[inline]
    fn normal_at_point(&self, point: Point3) -> Result<Vector3, EvalError> {
        self.normal_at_parameter(self.parameter_at_point(point)?)
    }

    /// Curvature output at `uv` (see [`principal_curvatures`]), at any parameter (no range
    /// check), with the normal from [`normal_at_parameter`](Self::normal_at_parameter).
    ///
    /// # Errors
    /// As [`evaluate`](Self::evaluate) and [`normal_at_parameter`](Self::normal_at_parameter).
    fn curvature(&self, uv: Point2) -> Result<PrincipalCurvatures, EvalError> {
        let d = self.evaluate(uv, 2)?;
        let n = self.normal_at_parameter(uv)?;
        Ok(principal_curvatures(&d, n))
    }

    // ----- batch evaluation -----

    /// Points at `uvs`, written to `out`.
    ///
    /// # Errors
    /// As [`run_batch`] with [`validate_uv`](Self::validate_uv).
    fn points_at(&self, uvs: &[Point2], out: &mut [Point3]) -> Result<(), EvalError> {
        run_batch(
            uvs,
            out,
            |uv| self.validate_uv(uv),
            |uv| Ok(self.evaluate(uv, 0)?.point),
        )
    }

    /// First partials at `uvs`, written to `du` and `dv`.
    ///
    /// # Errors
    /// As [`points_at`](Self::points_at) (every output's length is checked).
    fn first_derivatives(
        &self,
        uvs: &[Point2],
        du: &mut [Vector3],
        dv: &mut [Vector3],
    ) -> Result<(), EvalError> {
        check_batch(uvs.len(), du.len())?;
        check_batch(uvs.len(), dv.len())?;
        for &uv in uvs {
            self.validate_uv(uv)?;
        }
        for (i, &uv) in uvs.iter().enumerate() {
            let d = self.evaluate(uv, 1)?;
            (du[i], dv[i]) = (d.du, d.dv);
        }
        Ok(())
    }

    /// Second partials at `uvs`, written to `duu`, `duv` and `dvv`.
    ///
    /// # Errors
    /// As [`points_at`](Self::points_at) (every output's length is checked).
    fn second_derivatives(
        &self,
        uvs: &[Point2],
        duu: &mut [Vector3],
        duv: &mut [Vector3],
        dvv: &mut [Vector3],
    ) -> Result<(), EvalError> {
        check_batch(uvs.len(), duu.len())?;
        check_batch(uvs.len(), duv.len())?;
        check_batch(uvs.len(), dvv.len())?;
        for &uv in uvs {
            self.validate_uv(uv)?;
        }
        for (i, &uv) in uvs.iter().enumerate() {
            let d = self.evaluate(uv, 2)?;
            (duu[i], duv[i], dvv[i]) = (d.duu, d.duv, d.dvv);
        }
        Ok(())
    }

    /// Pure third partials at `uvs`, written to `duuu` and `dvvv`.
    ///
    /// # Errors
    /// As [`points_at`](Self::points_at) (every output's length is checked).
    fn third_derivatives(
        &self,
        uvs: &[Point2],
        duuu: &mut [Vector3],
        dvvv: &mut [Vector3],
    ) -> Result<(), EvalError> {
        check_batch(uvs.len(), duuu.len())?;
        check_batch(uvs.len(), dvvv.len())?;
        for &uv in uvs {
            self.validate_uv(uv)?;
        }
        for (i, &uv) in uvs.iter().enumerate() {
            let d = self.evaluate(uv, 3)?;
            (duuu[i], dvvv[i]) = (d.duuu, d.dvvv);
        }
        Ok(())
    }

    /// Normals at `uvs` (no range check), written to `out`.
    ///
    /// # Errors
    /// As [`check_batch`], or the first evaluation failure.
    fn normals_at_parameters(&self, uvs: &[Point2], out: &mut [Vector3]) -> Result<(), EvalError> {
        run_batch(uvs, out, |_| Ok(()), |uv| self.normal_at_parameter(uv))
    }

    /// Normals at points on the surface, written to `out`.
    ///
    /// # Errors
    /// As [`check_batch`], or the first element failure.
    fn normals_at_points(&self, points: &[Point3], out: &mut [Vector3]) -> Result<(), EvalError> {
        run_batch(points, out, |_| Ok(()), |p| self.normal_at_point(p))
    }

    /// Parameters of `points`, written to `out`.
    ///
    /// # Errors
    /// As [`check_batch`], or the first element failure.
    fn parameters_at_points(&self, points: &[Point3], out: &mut [Point2]) -> Result<(), EvalError> {
        run_batch(points, out, |_| Ok(()), |p| self.parameter_at_point(p))
    }

    /// Curvature outputs at `uvs` (no range check), written to `max_tangents`,
    /// `max_curvatures` and `min_curvatures`.
    ///
    /// # Errors
    /// As [`check_batch`] (every output's length is checked), or the first evaluation
    /// failure.
    fn curvatures(
        &self,
        uvs: &[Point2],
        max_tangents: &mut [Vector3],
        max_curvatures: &mut [f64],
        min_curvatures: &mut [f64],
    ) -> Result<(), EvalError> {
        check_batch(uvs.len(), max_tangents.len())?;
        check_batch(uvs.len(), max_curvatures.len())?;
        check_batch(uvs.len(), min_curvatures.len())?;
        for (i, &uv) in uvs.iter().enumerate() {
            let c = self.curvature(uv)?;
            max_tangents[i] = c.max_tangent;
            max_curvatures[i] = c.max_curvature;
            min_curvatures[i] = c.min_curvature;
        }
        Ok(())
    }
}
