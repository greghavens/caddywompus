//! 3D line segment and unbounded line.

use cw_math::eval::{
    CurveDerivatives, CurveEvaluator, EvalError, numeric, segment_parameter_valid,
};
use cw_math::{Interval, Matrix4, Point3, Tolerance, Vector3};

use crate::conventions::{AS_INFINITE_LINE_NORMALIZES, line_points_are_valid};
use crate::error::{GeomError, invalid};
use crate::segment::segment_common;
use crate::types::Curve3DType;
use crate::util::{check_affine4, finite_p3, finite3};

/// A 3D line segment (Fusion's `Line3D`).
///
/// Parameterisation: `C(t) = start + t·(end − start)` for `t ∈ [0, 1]`, so the parameter is
/// not arc length. The two end points may not coincide. Intersections are computed on the
/// bounded segment.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Line3D {
    start: Point3,
    end: Point3,
}

segment_common!(
    Line3D,
    Point3,
    Vector3,
    Matrix4,
    check_affine4,
    Curve3DType::Line3D,
    Curve3DType
);

/// True when `p` lies on the unbounded line through `origin` along `dir` (non-zero) within the
/// global point tolerance.
#[inline]
pub(crate) fn point_on_line(origin: Point3, dir: Vector3, p: Point3) -> bool {
    let w = p - origin;
    let t = w.dot(dir) / dir.length_squared();
    let foot = origin + dir * t;
    p.is_equal_to(foot)
}

impl Line3D {
    /// The unbounded line through this segment: origin at the start point, direction
    /// `end − start` (not normalised, see
    /// [`AS_INFINITE_LINE_NORMALIZES`](crate::conventions::AS_INFINITE_LINE_NORMALIZES)).
    #[must_use]
    pub fn as_infinite_line(&self) -> InfiniteLine3D {
        let d = self.direction();
        InfiniteLine3D {
            origin: self.start,
            direction: if AS_INFINITE_LINE_NORMALIZES {
                d.normalized()
            } else {
                d
            },
        }
    }

    /// True when `line` lies on the unbounded line through this segment: the directions are
    /// parallel and the other line's start point lies on this line, under the global tolerance
    /// — the same origin-and-direction predicate the unbounded overload uses. The other line's
    /// end point is not checked, so a far endpoint can leave the line by more than the point
    /// tolerance.
    #[must_use]
    pub fn is_colinear_to(&self, line: &Line3D) -> bool {
        let d = self.direction();
        d.is_parallel_to_with(line.direction(), Tolerance::GLOBAL)
            && point_on_line(self.start, d, line.start)
    }
}

/// An unbounded 3D line (Fusion's `InfiniteLine3D`).
///
/// Parameterisation: `C(t) = origin + t·direction` with cw-geom storing the direction as given
/// (not normalised), so `t` measures distance in units of the direction's length. The
/// [`direction`](Self::direction) getter returns the unit vector. The parameter range is
/// unbounded: [`CurveEvaluator::parameter_extents`] is `None` and both end points are `None`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct InfiniteLine3D {
    origin: Point3,
    direction: Vector3,
}

#[inline]
fn direction_is_valid(d: Vector3) -> bool {
    finite3(d) && !d.is_zero_length()
}

impl InfiniteLine3D {
    /// Creates the line through `origin` along `direction`.
    ///
    /// # Errors
    /// `argument direction is invalid` for a zero-length (under the global tolerance) or
    /// non-finite direction; `argument origin is invalid` for a non-finite origin.
    pub fn create(origin: Point3, direction: Vector3) -> Result<Self, GeomError> {
        if !finite_p3(origin) {
            return invalid("argument origin is invalid");
        }
        if !direction_is_valid(direction) {
            return invalid("argument direction is invalid");
        }
        Ok(Self { origin, direction })
    }

    /// The curve type.
    #[inline]
    #[must_use]
    pub fn curve_type(&self) -> Curve3DType {
        Curve3DType::InfiniteLine3D
    }

    /// Origin (parameter 0).
    #[inline]
    #[must_use]
    pub fn origin(&self) -> Point3 {
        self.origin
    }

    /// Replaces the origin.
    ///
    /// # Errors
    /// `argument value is invalid` for a non-finite point.
    pub fn set_origin(&mut self, value: Point3) -> Result<(), GeomError> {
        if !finite_p3(value) {
            return invalid("argument value is invalid");
        }
        self.origin = value;
        Ok(())
    }

    /// The unit direction.
    #[inline]
    #[must_use]
    pub fn direction(&self) -> Vector3 {
        self.direction.normalized()
    }

    /// The direction as stored (the first derivative of the parameterisation).
    #[inline]
    #[must_use]
    pub fn raw_direction(&self) -> Vector3 {
        self.direction
    }

    /// Replaces the direction (stored as given).
    ///
    /// # Errors
    /// `argument value is invalid` for a zero-length or non-finite vector.
    pub fn set_direction(&mut self, value: Vector3) -> Result<(), GeomError> {
        if !direction_is_valid(value) {
            return invalid("argument value is invalid");
        }
        self.direction = value;
        Ok(())
    }

    /// True when `line` is the same unbounded line: parallel directions and the other origin on
    /// this line, under the global tolerance.
    #[must_use]
    pub fn is_colinear_to(&self, line: &InfiniteLine3D) -> bool {
        self.direction
            .is_parallel_to_with(line.direction, Tolerance::GLOBAL)
            && point_on_line(self.origin, self.direction, line.origin)
    }

    /// `(origin, direction)`, with the unit direction as the getter reports it.
    #[inline]
    #[must_use]
    pub fn get_data(&self) -> (Point3, Vector3) {
        (self.origin, self.direction())
    }

    /// Replaces the whole definition (same rules as [`create`](Self::create)).
    ///
    /// # Errors
    /// As [`create`](Self::create); unchanged on error.
    pub fn set(&mut self, origin: Point3, direction: Vector3) -> Result<(), GeomError> {
        *self = Self::create(origin, direction)?;
        Ok(())
    }

    /// Applies an affine transform (origin as a point, direction as a vector).
    ///
    /// # Errors
    /// `argument matrix is invalid` when the matrix is not affine or collapses the direction;
    /// unchanged on error.
    pub fn transform_by(&mut self, matrix: &Matrix4) -> Result<(), GeomError> {
        check_affine4(matrix)?;
        let d = matrix.transform_vector(self.direction);
        let origin = matrix.transform_point(self.origin);
        if !(direction_is_valid(d) && finite_p3(origin)) {
            return invalid(crate::util::MATRIX_MESSAGE);
        }
        self.origin = origin;
        self.direction = d;
        Ok(())
    }
}

impl CurveEvaluator for InfiniteLine3D {
    type Point = Point3;
    type Vector = Vector3;

    #[inline]
    fn parameter_range(&self) -> Interval {
        Interval::UNBOUNDED
    }

    #[inline]
    fn evaluate(
        &self,
        t: f64,
        order: usize,
    ) -> Result<CurveDerivatives<Point3, Vector3>, EvalError> {
        let mut out = CurveDerivatives::at(self.origin + self.direction * t);
        if order >= 1 {
            out.d1 = self.direction;
        }
        Ok(out)
    }

    /// Parameter of the orthogonal projection of `point`.
    #[inline]
    fn parameter_at_point(&self, point: Point3) -> Result<f64, EvalError> {
        let t = (point - self.origin).dot(self.direction) / self.direction.length_squared();
        if t.is_finite() {
            Ok(t)
        } else {
            Err(EvalError::NonFinite)
        }
    }

    /// Every parameter is valid on an unbounded line.
    #[inline]
    fn validate_parameter(&self, _t: f64) -> Result<(), EvalError> {
        Ok(())
    }

    /// The chord distance between the two parameters' points, never negative
    /// ([`numeric::line_length`]).
    #[inline]
    fn raw_length_between(&self, from: f64, to: f64) -> Result<f64, EvalError> {
        Ok(numeric::line_length(self.origin, self.direction, from, to))
    }

    /// `from + length / |direction|` ([`numeric::line_parameter_at_length`]).
    #[inline]
    fn raw_parameter_at_length(&self, from: f64, length: f64) -> Result<f64, EvalError> {
        Ok(numeric::line_parameter_at_length(
            from,
            length,
            self.direction.length(),
        ))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn segment() {
        let l = Line3D::create(Point3::new(1.0, 2.0, 3.0), Point3::new(3.0, 2.0, 3.0)).unwrap();
        assert_eq!(l.curve_type(), Curve3DType::Line3D);
        assert_eq!(l.point_at(0.25).unwrap(), Point3::new(1.5, 2.0, 3.0));
        let inf = l.as_infinite_line();
        assert_eq!(inf.raw_direction(), Vector3::new(2.0, 0.0, 0.0));
        assert_eq!(inf.direction(), Vector3::X);
        let m = Line3D::create(Point3::new(7.0, 2.0, 3.0), Point3::new(5.0, 2.0, 3.0)).unwrap();
        assert!(l.is_colinear_to(&m));
        let n = Line3D::create(
            Point3::new(7.0, 2.0, 3.0 + 1e-9),
            Point3::new(5.0, 2.0, 3.0),
        )
        .unwrap();
        assert!(!l.is_colinear_to(&n));
        assert_eq!(l.end_points().unwrap().1, Some(Point3::new(3.0, 2.0, 3.0)));
    }

    #[test]
    fn infinite() {
        let mut l = InfiniteLine3D::create(Point3::ORIGIN, Vector3::new(0.0, 2.0, 0.0)).unwrap();
        assert_eq!(l.direction(), Vector3::Y);
        assert_eq!(l.point_at(1.5).unwrap(), Point3::new(0.0, 3.0, 0.0));
        assert_eq!(
            l.parameter_at_point(Point3::new(5.0, 4.0, 1.0)).unwrap(),
            2.0
        );
        assert_eq!(l.parameter_extents(), None);
        assert_eq!(l.end_points().unwrap(), (None, None));
        assert_eq!(l.length_between(-1.0, 1.0).unwrap(), 4.0);
        assert_eq!(l.length_between(1.0, -1.0).unwrap(), 4.0);
        assert_eq!(l.parameter_at_length(0.0, -4.0).unwrap(), -2.0);
        assert_eq!(l.point_at(f64::INFINITY).unwrap().y, f64::INFINITY);
        let mut pts = Vec::new();
        l.strokes(-1.0, 1.0, 0.01, &mut pts).unwrap();
        assert_eq!(
            pts,
            [Point3::new(0.0, -2.0, 0.0), Point3::new(0.0, 2.0, 0.0)]
        );
        assert_eq!(
            InfiniteLine3D::create(Point3::ORIGIN, Vector3::new(0.0, 0.0, 1e-13)).unwrap_err(),
            GeomError::InvalidArgument("argument direction is invalid")
        );
        assert!(l.set_direction(Vector3::ZERO).is_err());
        let other = InfiniteLine3D::create(Point3::new(0.0, -7.0, 0.0), Vector3::Y * -3.0).unwrap();
        assert!(l.is_colinear_to(&other));
        let mut m = Matrix4::IDENTITY;
        m.m[0][3] = 1.0;
        l.transform_by(&m).unwrap();
        assert_eq!(l.get_data(), (Point3::new(1.0, 0.0, 0.0), Vector3::Y));
    }
}
