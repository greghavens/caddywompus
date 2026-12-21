//! 3D polyline.

use cw_math::{Matrix4, Point3, Vector3};
use cw_nurbs::NurbsCurve3;

use crate::conventions::PointLike;
use crate::error::GeomError;
use crate::polyline_common::polyline_common;
use crate::types::Curve3DType;
use crate::util::check_affine4;

/// A polyline: an ordered list of at least two points, the vertices (repeated vertices are
/// allowed), parameterised by the accumulated chord length over `[0, L]` with `L` the total
/// chord length.
#[derive(Clone, Debug, PartialEq)]
pub struct Polyline3D {
    points: Vec<Point3>,
    /// The accumulated chord lengths (`knots[0] = 0`, one entry per vertex).
    knots: Vec<f64>,
}

polyline_common!(
    Polyline3D,
    Point3,
    Vector3,
    Matrix4,
    check_affine4,
    Curve3DType::Polyline3D,
    Curve3DType,
    NurbsCurve3,
    3,
    |c: &[f64]| Point3::new(c[0], c[1], c[2])
);
