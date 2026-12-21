//! 2D analytic curves.

mod circular;
mod elliptical;
mod line;

pub use circular::{ARC2D_OVERLOAD_MESSAGE, Arc2D, Circle2D};
pub use elliptical::{Ellipse2D, EllipticalArc2D};
pub use line::Line2D;

use cw_math::{Matrix3, Point2, Vector2};

use crate::dispatch::dispatch_curve_evaluator;
use crate::error::GeomError;
use crate::types::Curve2DType;

/// Any analytic 2D curve (the analytic part of Fusion's abstract `Curve2D`).
///
/// Implements [`CurveEvaluator`](cw_math::eval::CurveEvaluator) by forwarding to the variant;
/// the evaluator works on the curve's natural parameter range.
#[derive(Clone, Copy, Debug, PartialEq)]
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
        }
    }

    /// Transforms the curve in place (see each type's `transform_by`).
    ///
    /// # Errors
    /// As the variant's `transform_by`; unchanged on error.
    pub fn transform_by(&mut self, matrix: &Matrix3) -> Result<(), GeomError> {
        match self {
            Curve2D::Line(c) => c.transform_by(matrix),
            Curve2D::Arc(c) => c.transform_by(matrix),
            Curve2D::Circle(c) => c.transform_by(matrix),
            Curve2D::Ellipse(c) => c.transform_by(matrix),
            Curve2D::EllipticalArc(c) => c.transform_by(matrix),
        }
    }
}

dispatch_curve_evaluator!(
    Curve2D,
    Point2,
    Vector2,
    [Line, Arc, Circle, Ellipse, EllipticalArc]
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
    EllipticalArc(EllipticalArc2D)
);
