//! 3D analytic curves.

pub(crate) mod circular;
mod elliptical;
mod line;

pub use circular::{ARC3D_OVERLOAD_MESSAGE, Arc3D, Circle3D};
pub use elliptical::{Ellipse3D, EllipticalArc3D};
pub use line::{InfiniteLine3D, Line3D};

use cw_math::{Matrix4, Point3, Vector3};

use crate::curve2d::from_variant;
use crate::dispatch::dispatch_curve_evaluator;
use crate::error::GeomError;
use crate::types::Curve3DType;

/// Any analytic 3D curve (the analytic part of Fusion's abstract `Curve3D`).
///
/// Implements [`CurveEvaluator`](cw_math::eval::CurveEvaluator) by forwarding to the variant;
/// the evaluator works on the curve's natural parameter range (unbounded for an infinite
/// line).
#[derive(Clone, Copy, Debug, PartialEq)]
#[non_exhaustive]
pub enum Curve3D {
    /// A line segment.
    Line(Line3D),
    /// An unbounded line.
    InfiniteLine(InfiniteLine3D),
    /// A circular arc.
    Arc(Arc3D),
    /// A full circle.
    Circle(Circle3D),
    /// A full ellipse.
    Ellipse(Ellipse3D),
    /// An elliptical arc.
    EllipticalArc(EllipticalArc3D),
}

impl Curve3D {
    /// The curve type.
    #[must_use]
    pub fn curve_type(&self) -> Curve3DType {
        match self {
            Curve3D::Line(c) => c.curve_type(),
            Curve3D::InfiniteLine(c) => c.curve_type(),
            Curve3D::Arc(c) => c.curve_type(),
            Curve3D::Circle(c) => c.curve_type(),
            Curve3D::Ellipse(c) => c.curve_type(),
            Curve3D::EllipticalArc(c) => c.curve_type(),
        }
    }

    /// Transforms the curve in place (see each type's `transform_by`).
    ///
    /// # Errors
    /// As the variant's `transform_by`; unchanged on error.
    pub fn transform_by(&mut self, matrix: &Matrix4) -> Result<(), GeomError> {
        match self {
            Curve3D::Line(c) => c.transform_by(matrix),
            Curve3D::InfiniteLine(c) => c.transform_by(matrix),
            Curve3D::Arc(c) => c.transform_by(matrix),
            Curve3D::Circle(c) => c.transform_by(matrix),
            Curve3D::Ellipse(c) => c.transform_by(matrix),
            Curve3D::EllipticalArc(c) => c.transform_by(matrix),
        }
    }
}

dispatch_curve_evaluator!(
    Curve3D,
    Point3,
    Vector3,
    [Line, InfiniteLine, Arc, Circle, Ellipse, EllipticalArc]
);

from_variant!(
    Curve3D,
    Line(Line3D),
    InfiniteLine(InfiniteLine3D),
    Arc(Arc3D),
    Circle(Circle3D),
    Ellipse(Ellipse3D),
    EllipticalArc(EllipticalArc3D)
);
