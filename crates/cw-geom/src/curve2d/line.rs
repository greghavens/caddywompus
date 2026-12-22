//! 2D line segment.

use cw_math::eval::{
    CurveDerivatives, CurveEvaluator, EvalError, numeric, segment_parameter_valid,
};
use cw_math::{Interval, Matrix3, Point2, Vector2};

use crate::conventions::line_points_are_valid;
use crate::error::{GeomError, invalid};
use crate::segment::segment_common;
use crate::types::Curve2DType;
use crate::util::check_affine3;

/// A 2D line segment (Fusion's `Line2D`).
///
/// Parameterisation: `C(t) = start + t·(end − start)` for `t ∈ [0, 1]`, so the parameter is
/// not arc length. The two end points may not coincide.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Line2D {
    start: Point2,
    end: Point2,
}

segment_common!(
    Line2D,
    Point2,
    Vector2,
    Matrix3,
    check_affine3,
    Curve2DType::Line2D,
    Curve2DType
);

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn basics() {
        let mut l = Line2D::create(Point2::new(1.0, 1.0), Point2::new(4.0, 5.0)).unwrap();
        assert_eq!(l.curve_type(), Curve2DType::Line2D);
        assert_eq!(l.length(), 5.0);
        assert_eq!(l.point_at(0.5).unwrap(), Point2::new(2.5, 3.0));
        assert_eq!(l.first_derivative(0.2).unwrap(), Vector2::new(3.0, 4.0));
        assert_eq!(l.parameter_at_point(Point2::new(4.0, 5.0)).unwrap(), 1.0);
        assert_eq!(l.parameter_at_point(Point2::new(-10.0, 1.0)).unwrap(), 0.0);
        assert_eq!(l.length_between(0.0, 0.5).unwrap(), 2.5);
        assert_eq!(l.parameter_at_length(0.0, 2.5).unwrap(), 0.5);
        // A 2D curve clamps an overrun to the bounded end; the backward chord length from
        // an interior parameter is positive, so a short forward length clamps to the start.
        assert_eq!(l.parameter_at_length(0.5, 3.0).unwrap(), 1.0);
        assert_eq!(l.parameter_at_length(0.5, 0.1).unwrap(), 0.0);
        assert_eq!(l.length_between(0.5, 0.0).unwrap(), 2.5);
        assert!(l.set_end_point(Point2::new(1.0, 1.0)).is_err());
        assert_eq!(l.end_point(), Point2::new(4.0, 5.0));
        assert_eq!(
            Line2D::create(Point2::ORIGIN, Point2::ORIGIN).unwrap_err(),
            GeomError::InvalidArgument("argument endPoint is invalid")
        );
        let m = Matrix3::from_translation(Vector2::new(1.0, 0.0));
        l.transform_by(&m).unwrap();
        assert_eq!(l.get_data(), (Point2::new(2.0, 1.0), Point2::new(5.0, 5.0)));
        let mut pts = Vec::new();
        l.strokes(0.0, 1.0, 0.01, &mut pts).unwrap();
        assert_eq!(pts.len(), 2);
        assert!(l.point_at(1.5).is_err());
    }
}
