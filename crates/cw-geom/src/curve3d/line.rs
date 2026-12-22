//! 3D line segment and unbounded line.

use cw_math::eval::{
    CurveDerivatives, CurveEvaluator, EvalError, numeric, segment_parameter_valid,
};
use cw_math::{Interval, Matrix4, Point3, Tolerance, Vector3};

use crate::conventions::guarded_unit;
use crate::error::GeomError;
use crate::segment::segment_common;
use crate::types::Curve3DType;

/// A 3D line segment (Fusion's `Line3D`).
///
/// Parameterisation: `C(t) = start + t·(end − start)` for `t ∈ [0, 1]`, so the parameter is
/// not arc length. The end points may coincide (a segment of zero length). Intersections are
/// computed on the bounded segment.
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
    /// `end − start` as is (not normalised), so parameter 1 is the end point; the
    /// [`direction`](InfiniteLine3D::direction) getter reads the unit vector.
    #[must_use]
    pub fn as_infinite_line(&self) -> InfiniteLine3D {
        InfiniteLine3D {
            origin: self.start,
            direction: self.direction(),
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
/// [`direction`](Self::direction) getter returns the unit vector (the stored vector when its
/// length is `1e-12` or less). Any origin and direction are accepted, a zero direction
/// included. The parameter range is
/// unbounded: [`CurveEvaluator::parameter_extents`] is `None` and both end points are `None`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct InfiniteLine3D {
    origin: Point3,
    direction: Vector3,
}

impl InfiniteLine3D {
    /// Creates the line through `origin` along `direction` (stored as given).
    ///
    /// # Errors
    /// None; the `Result` keeps the factory shape.
    pub fn create(origin: Point3, direction: Vector3) -> Result<Self, GeomError> {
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

    /// Replaces the origin (any point is accepted).
    ///
    /// # Errors
    /// None; the `Result` keeps the setter shape.
    pub fn set_origin(&mut self, value: Point3) -> Result<(), GeomError> {
        self.origin = value;
        Ok(())
    }

    /// The unit direction (the stored vector when its length is `1e-12` or less).
    #[inline]
    #[must_use]
    pub fn direction(&self) -> Vector3 {
        guarded_unit(self.direction)
    }

    /// The direction as stored (the first derivative of the parameterisation).
    #[inline]
    #[must_use]
    pub fn raw_direction(&self) -> Vector3 {
        self.direction
    }

    /// Replaces the direction (stored as given; any vector is accepted).
    ///
    /// # Errors
    /// None; the `Result` keeps the setter shape.
    pub fn set_direction(&mut self, value: Vector3) -> Result<(), GeomError> {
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

    /// `(origin, direction)`, with the direction as the getter reports it (unit when longer
    /// than `1e-12`), so `set` with it keeps the line but makes its parameter measure
    /// distance.
    #[inline]
    #[must_use]
    pub fn get_data(&self) -> (Point3, Vector3) {
        (self.origin, self.direction())
    }

    /// Replaces the whole definition (same rules as [`create`](Self::create)).
    ///
    /// # Errors
    /// None; the `Result` keeps the setter shape.
    pub fn set(&mut self, origin: Point3, direction: Vector3) -> Result<(), GeomError> {
        *self = Self::create(origin, direction)?;
        Ok(())
    }

    /// Maps the line by any matrix: the origin and the point at parameter 1 through the full
    /// matrix (with the perspective divide), so the direction is the image of that point minus
    /// the image of the origin.
    ///
    /// # Errors
    /// None; the `Result` keeps the transform shape.
    pub fn transform_by(&mut self, matrix: &Matrix4) -> Result<(), GeomError> {
        let origin = matrix.transform_point(self.origin);
        let tip = matrix.transform_point(self.origin + self.direction);
        self.origin = origin;
        self.direction = tip - origin;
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
        // Coincident points are accepted: every parameter is the start point.
        let a = Point3::new(1.0, 2.0, 3.0);
        let z = Line3D::create(a, a).unwrap();
        assert_eq!(z.point_at(0.7).unwrap(), a);
        assert_eq!(z.direction(), Vector3::ZERO);
        assert_eq!(
            z.parameter_at_point(Point3::new(9.0, 9.0, 9.0)).unwrap(),
            0.0
        );
        let mut m = l;
        m.set_end_point(a).unwrap();
        assert_eq!(m.get_data(), (a, a));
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
        // Any direction is accepted; a direction of length 1e-12 or less reads back as is.
        let tiny = InfiniteLine3D::create(Point3::ORIGIN, Vector3::new(0.0, 0.0, 1e-13)).unwrap();
        assert_eq!(tiny.get_data().1, Vector3::new(0.0, 0.0, 1e-13));
        assert!(
            InfiniteLine3D::create(Point3::ORIGIN, Vector3::new(f64::INFINITY, 0.0, 0.0)).is_ok()
        );
        let mut z = l;
        z.set_direction(Vector3::ZERO).unwrap();
        assert_eq!(z.direction(), Vector3::ZERO);
        let other = InfiniteLine3D::create(Point3::new(0.0, -7.0, 0.0), Vector3::Y * -3.0).unwrap();
        assert!(l.is_colinear_to(&other));
        let mut m = Matrix4::IDENTITY;
        m.m[0][3] = 1.0;
        l.transform_by(&m).unwrap();
        assert_eq!(l.get_data(), (Point3::new(1.0, 0.0, 0.0), Vector3::Y));
    }
}
