//! Surfaces: the analytic types and NURBS surfaces.

pub(crate) mod frame;
mod plane;
mod revolved;
pub(crate) mod ruled;

pub use plane::Plane;
pub use revolved::{Sphere, Torus};
pub use ruled::{Cone, Cylinder, EllipticalCone, EllipticalCylinder};

use cw_math::eval::{EvalError, Singularities, SurfaceDerivatives, SurfaceEvaluator};
use cw_math::{BoundingBox2, Interval, Matrix4, Point2, Point3, Vector3};
use cw_nurbs::NurbsSurface;

use crate::curve2d::from_variant;
use crate::error::GeomError;
use crate::types::SurfaceType;
use crate::util::similarity4;

/// Any surface (Fusion's abstract `Surface`).
///
/// Implements [`SurfaceEvaluator`] by forwarding to the variant; the evaluator works on the
/// surface's natural (untrimmed) parameter range (the knot ranges of a NURBS surface).
#[derive(Clone, Debug, PartialEq)]
#[non_exhaustive]
pub enum Surface {
    /// An infinite plane.
    Plane(Plane),
    /// A circular cylinder.
    Cylinder(Cylinder),
    /// A circular cone.
    Cone(Cone),
    /// A sphere.
    Sphere(Sphere),
    /// A torus.
    Torus(Torus),
    /// An elliptical cylinder.
    EllipticalCylinder(EllipticalCylinder),
    /// An elliptical cone.
    EllipticalCone(EllipticalCone),
    /// A NURBS surface.
    Nurbs(NurbsSurface),
}

macro_rules! each {
    ($s:expr, $c:ident => $e:expr) => {
        match $s {
            Surface::Plane($c) => $e,
            Surface::Cylinder($c) => $e,
            Surface::Cone($c) => $e,
            Surface::Sphere($c) => $e,
            Surface::Torus($c) => $e,
            Surface::EllipticalCylinder($c) => $e,
            Surface::EllipticalCone($c) => $e,
            Surface::Nurbs($c) => $e,
        }
    };
}

impl Surface {
    /// The surface type.
    #[must_use]
    pub fn surface_type(&self) -> SurfaceType {
        match self {
            Surface::Nurbs(_) => SurfaceType::Nurbs,
            Surface::Plane(s) => s.surface_type(),
            Surface::Cylinder(s) => s.surface_type(),
            Surface::Cone(s) => s.surface_type(),
            Surface::Sphere(s) => s.surface_type(),
            Surface::Torus(s) => s.surface_type(),
            Surface::EllipticalCylinder(s) => s.surface_type(),
            Surface::EllipticalCone(s) => s.surface_type(),
        }
    }

    /// Transforms the surface in place (see each type's `transform_by`). Every call succeeds:
    /// a plane takes any matrix, every other surface (NURBS included) takes a similarity and
    /// is left unchanged by any other matrix (a non-uniform scale, a shear or a projective
    /// matrix), which is what the geometry API does for these types. Callers that must know
    /// whether a matrix was applied use [`transform_proper`](Self::transform_proper). This
    /// transforms free-standing surfaces only; transforming bodies is the modelling kernel's
    /// job (`cw-brep`).
    ///
    /// # Errors
    /// None; the `Result` keeps the transform shape.
    pub fn transform_by(&mut self, matrix: &Matrix4) -> Result<(), GeomError> {
        match self {
            Surface::Nurbs(s) => {
                if similarity4(matrix).is_some() {
                    let mut t = s.clone();
                    if t.transform_by(matrix).is_ok() {
                        *s = t;
                    }
                }
                Ok(())
            }
            Surface::Plane(s) => s.transform_by(matrix),
            Surface::Cylinder(s) => s.transform_by(matrix),
            Surface::Cone(s) => s.transform_by(matrix),
            Surface::Sphere(s) => s.transform_by(matrix),
            Surface::Torus(s) => s.transform_by(matrix),
            Surface::EllipticalCylinder(s) => s.transform_by(matrix),
            Surface::EllipticalCone(s) => s.transform_by(matrix),
        }
    }

    /// True for a cylinder or cone (circular or elliptical) whose major radius is zero: it
    /// evaluates to NaN, and nothing intersects it.
    pub(crate) fn is_degenerate_ruled(&self) -> bool {
        match self {
            Surface::Cylinder(s) => s.core().is_degenerate(),
            Surface::Cone(s) => s.core().is_degenerate(),
            Surface::EllipticalCylinder(s) => s.core().is_degenerate(),
            Surface::EllipticalCone(s) => s.core().is_degenerate(),
            _ => false,
        }
    }

    /// The parametric range as the reference reports it: none for a surface unbounded and
    /// non-periodic in both directions (the plane), otherwise the
    /// [`SurfaceEvaluator::parametric_range`] box, except that a direction whose bounds are
    /// NaN (a cone with a zero major radius) reads NaN at both ends.
    #[must_use]
    pub fn reported_parametric_range(&self) -> Option<BoundingBox2> {
        let unbounded = |r: Interval, p: Option<f64>| p.is_none() && !r.is_bounded();
        let (u, v) = (self.u_range(), self.v_range());
        if unbounded(u, self.period_u()) && unbounded(v, self.period_v()) {
            return None;
        }
        let mut b = self.parametric_range();
        let nan = |r: Interval| r.start.is_nan() || r.end.is_nan();
        if nan(u) {
            (b.min.x, b.max.x) = (f64::NAN, f64::NAN);
        }
        if nan(v) {
            (b.min.y, b.max.y) = (f64::NAN, f64::NAN);
        }
        Some(b)
    }

    /// Distance from `point` to the (untrimmed) surface (for a NURBS surface, to its closest
    /// point found by projection).
    #[must_use]
    pub fn distance_to(&self, point: Point3) -> f64 {
        match self {
            Surface::Nurbs(s) => nurbs_distance(s, point),
            Surface::Plane(s) => s.distance_to(point),
            Surface::Cylinder(s) => s.distance_to(point),
            Surface::Cone(s) => s.distance_to(point),
            Surface::Sphere(s) => s.distance_to(point),
            Surface::Torus(s) => s.distance_to(point),
            Surface::EllipticalCylinder(s) => s.distance_to(point),
            Surface::EllipticalCone(s) => s.distance_to(point),
        }
    }
}

/// `isClosedInU`/`isClosedInV` for an analytic surface: the parameter range along the
/// direction is bounded at both ends, and at two sample values of the other parameter the
/// surface points at the two ends coincide within the point tolerance (squared distance at
/// most its square).
///
/// The samples split the other parameter's interval `[lo, hi]` near its golden-ratio points:
/// `0.6251637485769099·hi + 0.37483625142309·lo` and `0.6251637485769099·lo + 0.37483625142309·hi`.
/// An unbounded end is replaced 100 away from the bounded one, and an interval unbounded at
/// both ends reads `[−100, 100]`. A periodic direction closes; so does the latitude range of
/// a sphere of radius 0, whose poles meet.
pub(crate) fn closed_by_ends<S: SurfaceEvaluator + ?Sized>(s: &S, along_u: bool) -> bool {
    // The two blend weights, bit for bit.
    let wide = f64::from_bits(0x3fe4_0157_67d9_0b04);
    let narrow = f64::from_bits(0x3fd7_fd51_304d_e9f7);
    let (r, other) = if along_u {
        (s.u_range(), s.v_range())
    } else {
        (s.v_range(), s.u_range())
    };
    let bounded = |x: f64| x.is_finite() && x.abs() != f64::MAX;
    if !(bounded(r.start) && bounded(r.end)) {
        return false;
    }
    let (lo, hi) = match (bounded(other.start), bounded(other.end)) {
        (true, true) => (other.start, other.end),
        (true, false) => (other.start, other.start + 100.0),
        (false, true) => (other.end - 100.0, other.end),
        (false, false) => (-100.0, 100.0),
    };
    let tol = cw_math::Tolerance::GLOBAL.equal_point;
    let at = |a: f64, b: f64| {
        if along_u {
            Point2::new(a, b)
        } else {
            Point2::new(b, a)
        }
    };
    [hi * wide + lo * narrow, lo * wide + hi * narrow]
        .into_iter()
        .all(
            |o| match (s.evaluate(at(r.start, o), 0), s.evaluate(at(r.end, o), 0)) {
                (Ok(p), Ok(q)) => p.point.distance_squared_to(q.point) <= tol * tol,
                _ => false,
            },
        )
}

/// Distance from `point` to the NURBS surface (infinite for a non-finite point).
/// The closest point comes from the projection itself: the API parameter lookup fails for
/// any point off the surface, so it cannot measure a distance.
pub(crate) fn nurbs_distance(s: &NurbsSurface, point: Point3) -> f64 {
    if !(point.x.is_finite() && point.y.is_finite() && point.z.is_finite()) {
        return f64::INFINITY;
    }
    match s.point_at(s.closest_parameters(point)) {
        Ok(q) => q.distance_to(point),
        Err(_) => f64::INFINITY,
    }
}

impl SurfaceEvaluator for Surface {
    #[inline]
    fn u_range(&self) -> Interval {
        each!(self, s => s.u_range())
    }

    #[inline]
    fn v_range(&self) -> Interval {
        each!(self, s => s.v_range())
    }

    #[inline]
    fn evaluate(&self, uv: Point2, order: usize) -> Result<SurfaceDerivatives, EvalError> {
        each!(self, s => s.evaluate(uv, order))
    }

    #[inline]
    fn parameter_at_point(&self, point: Point3) -> Result<Point2, EvalError> {
        each!(self, s => s.parameter_at_point(point))
    }

    #[inline]
    fn period_u(&self) -> Option<f64> {
        each!(self, s => s.period_u())
    }

    #[inline]
    fn period_v(&self) -> Option<f64> {
        each!(self, s => s.period_v())
    }

    #[inline]
    fn is_closed_in_u(&self) -> bool {
        each!(self, s => s.is_closed_in_u())
    }

    #[inline]
    fn is_closed_in_v(&self) -> bool {
        each!(self, s => s.is_closed_in_v())
    }

    fn singularities_u(&self) -> Singularities {
        each!(self, s => s.singularities_u())
    }

    fn singularities_v(&self) -> Singularities {
        each!(self, s => s.singularities_v())
    }

    #[inline]
    fn normal_at_parameter(&self, uv: Point2) -> Result<Vector3, EvalError> {
        each!(self, s => s.normal_at_parameter(uv))
    }

    #[inline]
    fn normal_at_point(&self, point: Point3) -> Result<Vector3, EvalError> {
        each!(self, s => s.normal_at_point(point))
    }

    #[inline]
    fn points_at(&self, uvs: &[Point2], out: &mut [Point3]) -> Result<(), EvalError> {
        each!(self, s => s.points_at(uvs, out))
    }
}

from_variant!(
    Surface,
    Plane(Plane),
    Cylinder(Cylinder),
    Cone(Cone),
    Sphere(Sphere),
    Torus(Torus),
    EllipticalCylinder(EllipticalCylinder),
    EllipticalCone(EllipticalCone),
    Nurbs(NurbsSurface)
);
