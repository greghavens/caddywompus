//! Analytic surfaces.

pub(crate) mod frame;
mod plane;
mod revolved;
pub(crate) mod ruled;

pub use plane::Plane;
pub use revolved::{Sphere, Torus};
pub use ruled::{Cone, Cylinder, EllipticalCone, EllipticalCylinder};

use cw_math::eval::{EvalError, Singularities, SurfaceDerivatives, SurfaceEvaluator};
use cw_math::{Interval, Matrix4, Point2, Point3, Vector3};

use crate::curve2d::from_variant;
use crate::error::GeomError;
use crate::types::SurfaceType;

/// Any analytic surface (the analytic part of Fusion's abstract `Surface`).
///
/// Implements [`SurfaceEvaluator`] by forwarding to the variant; the evaluator works on the
/// surface's natural (untrimmed) parameter range.
#[derive(Clone, Copy, Debug, PartialEq)]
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
        }
    };
}

impl Surface {
    /// The surface type.
    #[must_use]
    pub fn surface_type(&self) -> SurfaceType {
        each!(self, s => s.surface_type())
    }

    /// Transforms the surface in place (see each type's `transform_by`).
    ///
    /// # Errors
    /// As the variant's `transform_by`; unchanged on error.
    pub fn transform_by(&mut self, matrix: &Matrix4) -> Result<(), GeomError> {
        each!(self, s => s.transform_by(matrix))
    }

    /// Distance from `point` to the (untrimmed) surface.
    #[must_use]
    pub fn distance_to(&self, point: Point3) -> f64 {
        each!(self, s => s.distance_to(point))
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
}

from_variant!(
    Surface,
    Plane(Plane),
    Cylinder(Cylinder),
    Cone(Cone),
    Sphere(Sphere),
    Torus(Torus),
    EllipticalCylinder(EllipticalCylinder),
    EllipticalCone(EllipticalCone)
);
