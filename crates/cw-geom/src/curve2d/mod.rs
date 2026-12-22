//! 2D curves: the analytic types and NURBS curves.

mod circular;
mod elliptical;
mod line;
mod polyline;

pub use circular::{ARC2D_OVERLOAD_MESSAGE, Arc2D, Circle2D};
pub use elliptical::{Ellipse2D, EllipticalArc2D};
pub use line::Line2D;
pub use polyline::Polyline2D;

use cw_math::{Matrix3, Point2, Vector2};
use cw_nurbs::NurbsCurve2;

use crate::dispatch::dispatch_curve_evaluator;
use crate::error::GeomError;
use crate::types::Curve2DType;

/// Any 2D curve (Fusion's abstract `Curve2D`).
///
/// Implements [`CurveEvaluator`](cw_math::eval::CurveEvaluator) by forwarding to the variant;
/// the evaluator works on the curve's natural parameter range (the knot range of a NURBS
/// curve).
#[derive(Clone, Debug, PartialEq)]
#[non_exhaustive]
pub enum Curve2D {
    /// A line segment.
    Line(Line2D),
    /// A circular arc.
    Arc(Arc2D),
    /// A full circle.
    Circle(Circle2D),
    /// A full ellipse.
    Ellipse(Ellipse2D),
    /// An elliptical arc.
    EllipticalArc(EllipticalArc2D),
    /// A polyline.
    Polyline(Polyline2D),
    /// A NURBS curve.
    Nurbs(NurbsCurve2),
}

impl Curve2D {
    /// The curve type.
    #[must_use]
    pub fn curve_type(&self) -> Curve2DType {
        match self {
            Curve2D::Line(c) => c.curve_type(),
            Curve2D::Arc(c) => c.curve_type(),
            Curve2D::Circle(c) => c.curve_type(),
            Curve2D::Ellipse(c) => c.curve_type(),
            Curve2D::EllipticalArc(c) => c.curve_type(),
            Curve2D::Polyline(c) => c.curve_type(),
            Curve2D::Nurbs(_) => Curve2DType::NurbsCurve2D,
        }
    }

    /// Transforms the curve in place (see each type's `transform_by`). Every matrix is
    /// accepted; a NURBS curve maps its control points, and keeps its definition when the
    /// mapped curve would not be a valid NURBS curve (non-finite or invalid weights).
    ///
    /// # Errors
    /// None; the `Result` keeps the transform shape.
    pub fn transform_by(&mut self, matrix: &Matrix3) -> Result<(), GeomError> {
        match self {
            Curve2D::Line(c) => c.transform_by(matrix),
            Curve2D::Arc(c) => c.transform_by(matrix),
            Curve2D::Circle(c) => c.transform_by(matrix),
            Curve2D::Ellipse(c) => c.transform_by(matrix),
            Curve2D::EllipticalArc(c) => c.transform_by(matrix),
            Curve2D::Polyline(c) => c.transform_by(matrix),
            Curve2D::Nurbs(c) => {
                c.transform_by(matrix);
                Ok(())
            }
        }
    }

    /// The curve as a NURBS curve (Fusion's `asNurbsCurve`; a NURBS curve is copied). This is
    /// the only conversion the transient curve types offer: the API has no projection, offset,
    /// extension, trimming or approximation of these curves. Extracting, merging and reversing
    /// NURBS curves are `cw-nurbs` operations.
    ///
    /// # Errors
    /// As the variant's `as_nurbs_curve`.
    pub fn as_nurbs_curve(&self) -> Result<NurbsCurve2, GeomError> {
        match self {
            Curve2D::Line(c) => c.as_nurbs_curve(),
            Curve2D::Arc(c) => c.as_nurbs_curve(),
            Curve2D::Circle(c) => c.as_nurbs_curve(),
            Curve2D::Ellipse(c) => c.as_nurbs_curve(),
            Curve2D::EllipticalArc(c) => c.as_nurbs_curve(),
            Curve2D::Polyline(c) => c.as_nurbs_curve(),
            Curve2D::Nurbs(c) => Ok(c.clone()),
        }
    }
}

dispatch_curve_evaluator!(
    Curve2D,
    Point2,
    Vector2,
    [Line, Arc, Circle, Ellipse, EllipticalArc, Polyline, Nurbs]
);

macro_rules! from_variant {
    ($E:ident, $($var:ident($T:ty)),+) => {
        $(impl From<$T> for $E {
            #[inline]
            fn from(c: $T) -> Self {
                $E::$var(c)
            }
        })+
    };
}
pub(crate) use from_variant;

from_variant!(
    Curve2D,
    Line(Line2D),
    Arc(Arc2D),
    Circle(Circle2D),
    Ellipse(Ellipse2D),
    EllipticalArc(EllipticalArc2D),
    Polyline(Polyline2D),
    Nurbs(NurbsCurve2)
);
