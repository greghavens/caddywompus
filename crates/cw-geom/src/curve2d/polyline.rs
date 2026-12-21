//! 2D polyline.

use cw_math::{Matrix3, Point2, Vector2};
use cw_nurbs::NurbsCurve2;

use crate::conventions::PointLike;
use crate::error::GeomError;
use crate::polyline_common::polyline_common;
use crate::types::Curve2DType;
use crate::util::check_affine3;

/// A polyline: an ordered list of at least two points, the vertices (repeated vertices are
/// allowed), parameterised by the accumulated chord length over `[0, L]` with `L` the total
/// chord length.
#[derive(Clone, Debug, PartialEq)]
pub struct Polyline2D {
    points: Vec<Point2>,
    /// The accumulated chord lengths (`knots[0] = 0`, one entry per vertex).
    knots: Vec<f64>,
}

polyline_common!(
    Polyline2D,
    Point2,
    Vector2,
    Matrix3,
    check_affine3,
    Curve2DType::Polyline2D,
    Curve2DType,
    NurbsCurve2,
    2,
    |c: &[f64]| Point2::new(c[0], c[1])
);
