//! 3D curves: the analytic types and NURBS curves.

pub(crate) mod circular;
mod elliptical;
mod line;
mod polyline;
mod projected;

pub use circular::{ARC3D_OVERLOAD_MESSAGE, Arc3D, Circle3D};
pub use elliptical::{Ellipse3D, EllipticalArc3D};
pub use line::{InfiniteLine3D, Line3D};
pub use polyline::Polyline3D;
pub use projected::ProjectedCurve3D;

use cw_math::{Matrix4, Point3, Vector3};
use cw_nurbs::NurbsCurve3;

use crate::curve2d::from_variant;
use crate::dispatch::dispatch_curve_evaluator;
use crate::error::{GeomError, invalid};
use crate::types::Curve3DType;

/// Any 3D curve (Fusion's abstract `Curve3D`).
///
/// Implements [`CurveEvaluator`](cw_math::eval::CurveEvaluator) by forwarding to the variant;
/// the evaluator works on the curve's natural parameter range (unbounded for an infinite
/// line, the knot range of a NURBS curve).
#[derive(Clone, Debug, PartialEq)]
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
    /// A polyline.
    Polyline(Polyline3D),
    /// A NURBS curve.
    Nurbs(NurbsCurve3),
    /// A curve projected onto a sphere, evaluated exactly and read as a NURBS curve through
    /// its approximation (the API's type is `NurbsCurve3D`).
    Projected(Box<ProjectedCurve3D>),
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
            Curve3D::Polyline(c) => c.curve_type(),
            Curve3D::Nurbs(_) | Curve3D::Projected(_) => Curve3DType::NurbsCurve3D,
        }
    }

    /// Transforms the curve in place (see each type's `transform_by`). Every matrix is
    /// accepted; a NURBS curve maps its control points, and keeps its definition when the
    /// mapped curve would not be a valid NURBS curve (non-finite or invalid weights).
    ///
    /// # Errors
    /// None; the `Result` keeps the transform shape.
    pub fn transform_by(&mut self, matrix: &Matrix4) -> Result<(), GeomError> {
        match self {
            Curve3D::Line(c) => c.transform_by(matrix),
            Curve3D::InfiniteLine(c) => c.transform_by(matrix),
            Curve3D::Arc(c) => c.transform_by(matrix),
            Curve3D::Circle(c) => c.transform_by(matrix),
            Curve3D::Ellipse(c) => c.transform_by(matrix),
            Curve3D::EllipticalArc(c) => c.transform_by(matrix),
            Curve3D::Polyline(c) => c.transform_by(matrix),
            Curve3D::Nurbs(c) => {
                c.transform_by(matrix);
                Ok(())
            }
            Curve3D::Projected(c) => {
                c.transform_by(matrix);
                Ok(())
            }
        }
    }

    /// The curve as a NURBS curve (Fusion's `asNurbsCurve` of the bounded curve types; a NURBS
    /// curve is copied).
    ///
    /// # Errors
    /// `argument curve is invalid` for an [`InfiniteLine3D`], which has no NURBS form (Fusion's
    /// `InfiniteLine3D` has no `asNurbsCurve`); otherwise as the variant's `as_nurbs_curve`.
    pub fn as_nurbs_curve(&self) -> Result<NurbsCurve3, GeomError> {
        match self {
            Curve3D::Line(c) => c.as_nurbs_curve(),
            Curve3D::InfiniteLine(_) => invalid("argument curve is invalid"),
            Curve3D::Arc(c) => c.as_nurbs_curve(),
            Curve3D::Circle(c) => c.as_nurbs_curve(),
            Curve3D::Ellipse(c) => c.as_nurbs_curve(),
            Curve3D::EllipticalArc(c) => c.as_nurbs_curve(),
            Curve3D::Polyline(c) => c.as_nurbs_curve(),
            Curve3D::Nurbs(c) => Ok(c.clone()),
            Curve3D::Projected(c) => Ok(c.approximation().clone()),
        }
    }
}

dispatch_curve_evaluator!(
    Curve3D,
    Point3,
    Vector3,
    [
        Line,
        InfiniteLine,
        Arc,
        Circle,
        Ellipse,
        EllipticalArc,
        Polyline,
        Nurbs,
        Projected
    ]
);

from_variant!(
    Curve3D,
    Line(Line3D),
    InfiniteLine(InfiniteLine3D),
    Arc(Arc3D),
    Circle(Circle3D),
    Ellipse(Ellipse3D),
    EllipticalArc(EllipticalArc3D),
    Polyline(Polyline3D),
    Nurbs(NurbsCurve3)
);

impl From<ProjectedCurve3D> for Curve3D {
    #[inline]
    fn from(c: ProjectedCurve3D) -> Self {
        Curve3D::Projected(Box::new(c))
    }
}
