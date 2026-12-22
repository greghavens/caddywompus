//! The surface evaluator trait.

use crate::bbox::BoundingBox2;
use crate::eval::{
    CurveEvaluator2, EvalError, IsoDirection, check_batch, run_batch, untrimmed_iso_curve_span,
};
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

/// Length of the periodicity array for a non-periodic direction (`[0]` when 1,
/// `[0, 0]` when 2). Confirmed-divergent (UNCERTAIN.md item 24): Fusion's parameter-anomaly
/// export always emits size-2 arrays and uses `[0, 0]` for non-periodic directions; cw-math keeps the
/// length-1 convention. This constant is the single place that decides it.
pub const NOT_PERIODIC_ARRAY_LEN: usize = 1;

impl Periodicity {
    /// cw-math's periodicity output for an optional periodicity: `[period, start]` when
    /// periodic, otherwise `[0]` (see [`NOT_PERIODIC_ARRAY_LEN`]). Returned as a fixed buffer
    /// and the number of valid entries. For Fusion's own output — always size-2 arrays — see
    /// UNCERTAIN.md item 24.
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

/// Principal curvatures at one surface point.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PrincipalCurvatures {
    /// Unit tangent direction of the maximum curvature. The minimum-curvature direction is
    /// `normal × max_tangent`.
    pub max_tangent: Vector3,
    /// Maximum principal curvature (algebraically larger, sign per
    /// [`surface_curvature_sign`]).
    pub max_curvature: f64,
    /// Minimum principal curvature.
    pub min_curvature: f64,
}

/// Sign applied to normal curvatures before they are reported.
///
/// cw-math's own convention: with `-1.0`, a surface that bends away from its normal has
/// positive curvature, so cw-math reports `+1/r` in both directions for a sphere with
/// outward normals — cw-math's own result, not a reference read-back.
///
/// The reference's exact sphere parity stays OPEN pending a fixture — the open parity
/// question and the recorded curvature observations are in the review registry, see
/// `UNCERTAIN.md` item 22. This function is the single place that decides the sign.
#[inline]
#[must_use]
pub const fn surface_curvature_sign() -> f64 {
    -1.0
}

/// Principal curvatures from first and second partials and the unit normal.
///
/// Uses the first fundamental form `E, F, G` and the second `L, M, N` (taken against
/// `normal`, then multiplied by [`surface_curvature_sign`]). `max_curvature >= min_curvature`
/// algebraically. At an umbilic point (equal curvatures) the max tangent is the unit `du`;
/// the reference skips the tangent normalisation there instead (recorded in the review
/// registry; a read-back difference at umbilics only, see `UNCERTAIN.md` item 22).
///
/// # Errors
/// [`EvalError::Degenerate`] when `du` and `dv` are parallel or zero (`EG − F² <= 0`).
pub fn principal_curvatures(
    d: &SurfaceDerivatives,
    normal: Vector3,
) -> Result<PrincipalCurvatures, EvalError> {
    let e = d.du.dot(d.du);
    let f = d.du.dot(d.dv);
    let g = d.dv.dot(d.dv);
    let sign = surface_curvature_sign();
    let l = sign * d.duu.dot(normal);
    let m = sign * d.duv.dot(normal);
    let n = sign * d.dvv.dot(normal);
    let den = e * g - f * f;
    if den.is_nan() || den <= 0.0 {
        return Err(EvalError::Degenerate);
    }
    // Shape operator S = I⁻¹·II = [[sa, sb], [sc, sd]] acting on (du, dv) coefficients. Its
    // eigenvalues are the principal curvatures; the discriminant form below stays accurate at
    // umbilic points, where H² − K would cancel catastrophically.
    let inv = 1.0 / den;
    let sa = (g * l - f * m) * inv;
    let sb = (g * m - f * n) * inv;
    let sc = (e * m - f * l) * inv;
    let sd = (e * n - f * m) * inv;
    let h = 0.5 * (sa + sd);
    let half_diff = 0.5 * (sa - sd);
    let disc = (half_diff * half_diff + sb * sc).max(0.0).sqrt();
    let kmax = h + disc;
    let kmin = h - disc;
    let umbilic = disc <= 1e-12 * h.abs().max(disc).max(f64::MIN_POSITIVE);
    let max_tangent = if umbilic {
        d.du.normalized()
    } else {
        // Two candidate eigenvectors of S for kmax; take the better conditioned one.
        let c1 = d.du * sb + d.dv * (kmax - sa);
        let c2 = d.du * (kmax - sd) + d.dv * sc;
        let c = if c1.length_squared() >= c2.length_squared() {
            c1
        } else {
            c2
        };
        // Any non-zero candidate is a valid direction, however small the curvatures are, so
        // normalise without the global vector tolerance (which would discard eigenvectors of
        // a surface whose curvatures are tiny and fall back to the wrong direction).
        let len = c.length();
        if len > 0.0 && len.is_finite() {
            c * (1.0 / len)
        } else {
            d.du.normalized()
        }
    };
    Ok(PrincipalCurvatures {
        max_tangent,
        max_curvature: kmax,
        min_curvature: kmin,
    })
}

/// Relative threshold of [`surface_normal`]: the normal is degenerate when
/// `|du × dv| <= SURFACE_NORMAL_RELATIVE_TOLERANCE · |du| · |dv|`, i.e. when the sine of the
/// angle between the partials is at most this value.
pub const SURFACE_NORMAL_RELATIVE_TOLERANCE: f64 = 1e-12;

/// Unit normal `du × dv / |du × dv|` from the first partials.
///
/// The degeneracy test is relative to the partials' lengths, so it does not depend on how the
/// surface is parameterised (a plane with partials of length `1e-7` still has a normal), and
/// is exact zero when either partial vanishes.
///
/// # Errors
/// [`EvalError::Degenerate`] when either partial is zero, the partials are parallel within
/// [`SURFACE_NORMAL_RELATIVE_TOLERANCE`], or the result is not finite.
#[inline]
pub fn surface_normal(du: Vector3, dv: Vector3) -> Result<Vector3, EvalError> {
    let n = du.cross(dv);
    let len = n.length();
    let scale = du.length() * dv.length();
    // Written so that a NaN anywhere also counts as degenerate.
    let regular = len.is_finite() && len > SURFACE_NORMAL_RELATIVE_TOLERANCE * scale;
    if !regular {
        return Err(EvalError::Degenerate);
    }
    Ok(n * (1.0 / len))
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
/// cross product of the partials vanishes (poles, apexes) or where the face orientation flips
/// the normal, and any batch method with a faster path.
///
/// Iso-parametric curves and curves mapped from parameter space are provided as zero-copy
/// adapters that implement [`CurveEvaluator3`](crate::eval::CurveEvaluator3):
/// [`IsoCurve`](crate::eval::IsoCurve) and [`CurveOnSurface`](crate::eval::CurveOnSurface).
/// They work with `&dyn SurfaceEvaluator` too.
///
/// # Conventions of the provided methods
///
/// - The normal is `du × dv`, normalised.
/// - Principal curvatures follow [`principal_curvatures`].
/// - [`area`](Self::area) fails with [`EvalError::NotSupported`]: Fusion provides area only
///   for face (topology) evaluators; in this trait, face evaluators override the provided
///   version.
/// - Batch methods require every output slice to have the input's length and fail as a whole
///   on the first failing element.
pub trait SurfaceEvaluator {
    // ----- required -----

    /// Natural U range. Either end may be infinite. For a periodic direction this is one
    /// principal period.
    fn u_range(&self) -> Interval;

    /// Natural V range (same rules as [`u_range`](Self::u_range)).
    fn v_range(&self) -> Interval;

    /// Point and partials up to `order` (0 to 3) at `uv`.
    ///
    /// # Errors
    /// Out-of-range or non-finite parameters (see [`check_uv`](crate::eval::check_uv)), or
    /// implementation-specific failures.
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

    /// Fusion's parameter-anomaly data.
    fn param_anomaly(&self) -> ParamAnomaly {
        let (u, v) = (self.u_range(), self.v_range());
        ParamAnomaly {
            periodicity_u: self.period_u().map(|period| Periodicity {
                period,
                start: u.start,
            }),
            periodicity_v: self.period_v().map(|period| Periodicity {
                period,
                start: v.start,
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
    /// the other parameter held at `fixed`, written to `out` in parameter order — cw-math's
    /// buffer contract clears `out` before writing the spans. Build each piece with
    /// [`IsoCurve::with_span`](crate::eval::IsoCurve::with_span).
    ///
    /// The provided version is cw-math's geometry-evaluator rule: one untrimmed piece over the
    /// full range ([`untrimmed_iso_curve_span`]) — a DIVERGENCE from Fusion, whose geometry
    /// surface evaluators report no iso curve (`UNCERTAIN.md` item 23). Face evaluators
    /// override it to report the pieces trimmed to the face, which can be several.
    ///
    /// # Errors
    /// When `fixed` is outside the other direction's range, or implementation failures.
    fn iso_curve_spans(
        &self,
        fixed: f64,
        direction: IsoDirection,
        out: &mut Vec<Interval>,
    ) -> Result<(), EvalError> {
        untrimmed_iso_curve_span(self, fixed, direction, out)
    }

    /// Model-curve pieces: the parameter spans of `curve` (a
    /// curve in this surface's `(u, v)` space) whose images form the model curve, written to
    /// `out` in parameter order — cw-math's buffer contract clears `out` before writing the
    /// spans. Build each piece with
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

    // ----- single evaluation -----

    /// Point at `uv`.
    ///
    /// # Errors
    /// As [`evaluate`](Self::evaluate).
    #[inline]
    fn point_at(&self, uv: Point2) -> Result<Point3, EvalError> {
        Ok(self.evaluate(uv, 0)?.point)
    }

    /// First partials `(du, dv)` at `uv`.
    ///
    /// # Errors
    /// As [`evaluate`](Self::evaluate).
    #[inline]
    fn first_derivative(&self, uv: Point2) -> Result<(Vector3, Vector3), EvalError> {
        let d = self.evaluate(uv, 1)?;
        Ok((d.du, d.dv))
    }

    /// Second partials `(duu, duv, dvv)` at `uv`.
    ///
    /// # Errors
    /// As [`evaluate`](Self::evaluate).
    #[inline]
    fn second_derivative(&self, uv: Point2) -> Result<(Vector3, Vector3, Vector3), EvalError> {
        let d = self.evaluate(uv, 2)?;
        Ok((d.duu, d.duv, d.dvv))
    }

    /// Pure third partials `(duuu, dvvv)` at `uv` (the mixed ones are not part of Fusion's
    /// interface; use [`evaluate`](Self::evaluate) for them).
    ///
    /// # Errors
    /// As [`evaluate`](Self::evaluate).
    #[inline]
    fn third_derivative(&self, uv: Point2) -> Result<(Vector3, Vector3), EvalError> {
        let d = self.evaluate(uv, 3)?;
        Ok((d.duuu, d.dvvv))
    }

    /// Unit normal at `uv`: `du × dv`, normalised (see [`surface_normal`]).
    ///
    /// # Errors
    /// [`EvalError::Degenerate`] where the partials are (nearly) parallel or zero, or as
    /// [`evaluate`](Self::evaluate).
    #[inline]
    fn normal_at_parameter(&self, uv: Point2) -> Result<Vector3, EvalError> {
        let d = self.evaluate(uv, 1)?;
        surface_normal(d.du, d.dv)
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

    /// Principal curvatures at `uv` (see [`principal_curvatures`]).
    ///
    /// # Errors
    /// As [`principal_curvatures`] and [`normal_at_parameter`](Self::normal_at_parameter).
    fn curvature(&self, uv: Point2) -> Result<PrincipalCurvatures, EvalError> {
        let d = self.evaluate(uv, 2)?;
        let n = self.normal_at_parameter(uv)?;
        principal_curvatures(&d, n)
    }

    // ----- batch evaluation -----

    /// Points at `uvs`, written to `out`.
    ///
    /// # Errors
    /// [`EvalError::LengthMismatch`], or the first element failure.
    fn points_at(&self, uvs: &[Point2], out: &mut [Point3]) -> Result<(), EvalError> {
        run_batch(uvs, out, |uv| self.point_at(uv))
    }

    /// First partials at `uvs`, written to `du` and `dv`.
    ///
    /// # Errors
    /// [`EvalError::LengthMismatch`] (any output), or the first element failure.
    fn first_derivatives(
        &self,
        uvs: &[Point2],
        du: &mut [Vector3],
        dv: &mut [Vector3],
    ) -> Result<(), EvalError> {
        check_batch(uvs.len(), du.len())?;
        check_batch(uvs.len(), dv.len())?;
        for (i, &uv) in uvs.iter().enumerate() {
            (du[i], dv[i]) = self.first_derivative(uv)?;
        }
        Ok(())
    }

    /// Second partials at `uvs`, written to `duu`, `duv` and `dvv`.
    ///
    /// # Errors
    /// [`EvalError::LengthMismatch`] (any output), or the first element failure.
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
        for (i, &uv) in uvs.iter().enumerate() {
            (duu[i], duv[i], dvv[i]) = self.second_derivative(uv)?;
        }
        Ok(())
    }

    /// Pure third partials at `uvs`, written to `duuu` and `dvvv`.
    ///
    /// # Errors
    /// [`EvalError::LengthMismatch`] (any output), or the first element failure.
    fn third_derivatives(
        &self,
        uvs: &[Point2],
        duuu: &mut [Vector3],
        dvvv: &mut [Vector3],
    ) -> Result<(), EvalError> {
        check_batch(uvs.len(), duuu.len())?;
        check_batch(uvs.len(), dvvv.len())?;
        for (i, &uv) in uvs.iter().enumerate() {
            (duuu[i], dvvv[i]) = self.third_derivative(uv)?;
        }
        Ok(())
    }

    /// Normals at `uvs`, written to `out`.
    ///
    /// # Errors
    /// [`EvalError::LengthMismatch`], or the first element failure.
    fn normals_at_parameters(&self, uvs: &[Point2], out: &mut [Vector3]) -> Result<(), EvalError> {
        run_batch(uvs, out, |uv| self.normal_at_parameter(uv))
    }

    /// Normals at points on the surface, written to `out`.
    ///
    /// # Errors
    /// [`EvalError::LengthMismatch`], or the first element failure.
    fn normals_at_points(&self, points: &[Point3], out: &mut [Vector3]) -> Result<(), EvalError> {
        run_batch(points, out, |p| self.normal_at_point(p))
    }

    /// Parameters of `points`, written to `out`.
    ///
    /// # Errors
    /// [`EvalError::LengthMismatch`], or the first element failure.
    fn parameters_at_points(&self, points: &[Point3], out: &mut [Point2]) -> Result<(), EvalError> {
        run_batch(points, out, |p| self.parameter_at_point(p))
    }

    /// Principal curvatures at `uvs`, written to `max_tangents`, `max_curvatures` and
    /// `min_curvatures`.
    ///
    /// # Errors
    /// [`EvalError::LengthMismatch`] (any output), or the first element failure.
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
