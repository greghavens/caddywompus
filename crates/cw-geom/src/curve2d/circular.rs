//! 2D circles and circular arcs.

use std::f64::consts::TAU;

use cw_math::{Interval, Matrix3, Point2, Tolerance, Vector2};

use crate::conic::Conic;
use crate::conic_eval::conic_evaluator;
use crate::conventions::{
    DegenerateCircle, arc_angles_are_valid, arc2d_parameter_range, circle_radius,
    circle_radius_flips_reference, curve_radius_is_valid, degenerate_three_point_circle,
    normalize_angle, three_point_arc2d_angles,
};
use crate::error::{GeomError, invalid};
use crate::types::Curve2DType;
use crate::util::{MATRIX_MESSAGE, finite_p2, perp, similarity3, unit_scaled2};

/// The message `Arc2D`'s factories report when the arguments match neither overload or
/// describe no arc.
pub const ARC2D_OVERLOAD_MESSAGE: &str = "arguments fit neither (startPoint, point, endPoint) nor (center, radius, startAngle, endAngle, isClockwise)";

/// Centre of the circle through three points, or `None` when two points coincide or the
/// three are collinear (under the global tolerance).
pub(crate) fn circumcenter2(p1: Point2, p2: Point2, p3: Point2) -> Option<Point2> {
    if p1.is_equal_to(p2) || p2.is_equal_to(p3) || p1.is_equal_to(p3) {
        return None;
    }
    let b = p2 - p1;
    let c = p3 - p1;
    if b.is_parallel_to_with(c, Tolerance::GLOBAL) {
        return None;
    }
    let d = 2.0 * (b.x * c.y - b.y * c.x);
    let b2 = b.length_squared();
    let c2 = c.length_squared();
    let ux = (c.y * b2 - b.y * c2) / d;
    let uy = (b.x * c2 - c.x * b2) / d;
    let center = p1 + Vector2::new(ux, uy);
    (ux.is_finite() && uy.is_finite()).then_some(center)
}

/// The degenerate-triple rule of the three-point factories applied to 2D points (placed at
/// `z = 0`); `None` for a regular triple. See
/// [`degenerate_three_point_circle`](crate::conventions::degenerate_three_point_circle).
pub(crate) fn degenerate2(p1: Point2, p2: Point2, p3: Point2) -> Option<DegenerateCircle> {
    let lift = |p: Point2| cw_math::Point3::new(p.x, p.y, 0.0);
    degenerate_three_point_circle(lift(p1), lift(p2), lift(p3))
}

/// A full 2D circle (Fusion's `Circle2D`).
///
/// Parameterisation: `C(t) = center + r·(cos t, sin t)` for `t ∈ [0, 2π]`, counter-clockwise
/// from +X; the curve is periodic. A transform carries the parameterisation along (see
/// [`transform_by`](Self::transform_by)), so a transformed circle may start elsewhere and
/// run clockwise; [`set`](Self::set) restores the default.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Circle2D {
    center: Point2,
    radius: f64,
    /// Unit direction of parameter 0.
    reference: Vector2,
    /// True when the parameter runs clockwise (after a mirroring transform).
    clockwise: bool,
}

impl Circle2D {
    /// Creates the circle with the given centre and radius. The radius is never rejected: its
    /// absolute value is stored (see [`circle_radius`](crate::conventions::circle_radius)), and
    /// a negative radius starts the parameter at −X instead of +X
    /// ([`circle_radius_flips_reference`](crate::conventions::circle_radius_flips_reference)).
    ///
    /// # Errors
    /// `argument center is invalid` for a non-finite centre.
    pub fn create_by_center(center: Point2, radius: f64) -> Result<Self, GeomError> {
        if !finite_p2(center) {
            return invalid("argument center is invalid");
        }
        let reference = if circle_radius_flips_reference(radius) {
            -Vector2::X
        } else {
            Vector2::X
        };
        Ok(Self {
            center,
            radius: circle_radius(radius),
            reference,
            clockwise: false,
        })
    }

    /// Creates the circle through three points. Coincident or collinear points still give a
    /// circle, by the rule in
    /// [`degenerate_three_point_circle`](crate::conventions::degenerate_three_point_circle)
    /// (three coincident points give radius 0 at the first point).
    ///
    /// # Errors
    /// [`GeomError::CollinearPoints`] when a regular triple has no finite circumcircle.
    pub fn create_by_three_points(
        point_one: Point2,
        point_two: Point2,
        point_three: Point2,
    ) -> Result<Self, GeomError> {
        if let Some(d) = degenerate2(point_one, point_two, point_three) {
            return Self::create_by_center(Point2::new(d.center.x, d.center.y), d.radius);
        }
        let c =
            circumcenter2(point_one, point_two, point_three).ok_or(GeomError::CollinearPoints)?;
        Self::create_by_center(c, c.distance_to(point_one))
    }

    /// The curve type.
    #[inline]
    #[must_use]
    pub fn curve_type(&self) -> Curve2DType {
        Curve2DType::Circle2D
    }

    /// Centre.
    #[inline]
    #[must_use]
    pub fn center(&self) -> Point2 {
        self.center
    }

    /// Replaces the centre.
    ///
    /// # Errors
    /// `argument value is invalid` for a non-finite point.
    pub fn set_center(&mut self, value: Point2) -> Result<(), GeomError> {
        if !finite_p2(value) {
            return invalid("argument value is invalid");
        }
        self.center = value;
        Ok(())
    }

    /// Radius.
    #[inline]
    #[must_use]
    pub fn radius(&self) -> f64 {
        self.radius
    }

    /// Replaces the radius; never rejected. The absolute value is stored, and a negative value
    /// turns the parameter origin by half a turn.
    ///
    /// # Errors
    /// None in practice; the `Result` keeps the setter shape.
    pub fn set_radius(&mut self, value: f64) -> Result<(), GeomError> {
        if circle_radius_flips_reference(value) {
            self.reference = -self.reference;
        }
        self.radius = circle_radius(value);
        Ok(())
    }

    /// `(center, radius)`.
    #[inline]
    #[must_use]
    pub fn get_data(&self) -> (Point2, f64) {
        (self.center, self.radius)
    }

    /// Replaces the whole definition (same rules as [`create_by_center`](Self::create_by_center)).
    ///
    /// # Errors
    /// As [`create_by_center`](Self::create_by_center); unchanged on error.
    pub fn set(&mut self, center: Point2, radius: f64) -> Result<(), GeomError> {
        *self = Self::create_by_center(center, radius)?;
        Ok(())
    }

    /// Applies a similarity transform (rotation, translation, uniform scale, mirror). The
    /// parameterisation is carried along: the point at parameter `t` maps to the new point at
    /// `t` (a rotation turns the parameter origin, a mirror reverses the sense of the
    /// parameter).
    ///
    /// # Errors
    /// `argument matrix is invalid` for a non-affine matrix, a non-uniform scale or a shear, or
    /// one whose result is not finite; unchanged on error.
    pub fn transform_by(&mut self, matrix: &Matrix3) -> Result<(), GeomError> {
        let s = similarity3(matrix)?;
        let center = matrix.transform_point(self.center);
        let radius = self.radius * s.scale;
        if !finite_p2(center) {
            return invalid(MATRIX_MESSAGE);
        }
        self.center = center;
        self.radius = radius;
        self.reference = unit_scaled2(matrix.transform_vector(self.reference));
        self.clockwise ^= s.mirror;
        Ok(())
    }

    #[inline]
    pub(crate) fn conic(&self) -> Conic<Point2> {
        let b = if self.clockwise {
            -perp(self.reference)
        } else {
            perp(self.reference)
        };
        Conic {
            center: self.center,
            a: self.reference * self.radius,
            b: b * self.radius,
        }
    }

    #[inline]
    fn param_range(&self) -> Interval {
        Interval::new(0.0, TAU)
    }

    #[inline]
    fn is_full(&self) -> bool {
        true
    }

    #[inline]
    fn circle_radius(&self) -> Option<f64> {
        Some(self.radius)
    }
}

conic_evaluator!(Circle2D, Point2, Vector2, radius);

/// A 2D circular arc (Fusion's `Arc2D`).
///
/// Angles are in radians. The arc runs from the start angle to the end angle, counter-clockwise
/// unless `is_clockwise`. The stored angles are returned as given. For a counter-clockwise arc
/// they are world angles (counter-clockwise from +X); for a clockwise arc they are frame
/// angles: a point at parameter `t` has world angle `−t`, so the world angles of the end points
/// are the negated stored ones.
///
/// Parameterisation: `C(t) = center + r·(cos t, sin t)` counter-clockwise and
/// `C(t) = center + r·(cos t, −sin t)` clockwise, both over `[start, start + sweep]` (see
/// [`arc2d_parameter_range`](crate::conventions::arc2d_parameter_range)); the direction of
/// rotation is carried by the conic's negated second axis, not by the parameter range.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Arc2D {
    center: Point2,
    radius: f64,
    start_angle: f64,
    end_angle: f64,
    clockwise: bool,
}

impl Arc2D {
    /// Creates an arc from its centre, radius and angles.
    ///
    /// # Errors
    /// `argument center is invalid` for a non-finite centre, `argument radius is invalid` for an
    /// invalid radius, and [`ARC2D_OVERLOAD_MESSAGE`] when the angles give no sweep (equal or
    /// non-finite, see [`arc_angles_are_valid`](crate::conventions::arc_angles_are_valid)).
    pub fn create_by_center(
        center: Point2,
        radius: f64,
        start_angle: f64,
        end_angle: f64,
        is_clockwise: bool,
    ) -> Result<Self, GeomError> {
        if !finite_p2(center) {
            return invalid("argument center is invalid");
        }
        if !curve_radius_is_valid(radius) {
            return invalid("argument radius is invalid");
        }
        if !arc_angles_are_valid(start_angle, end_angle) {
            return invalid(ARC2D_OVERLOAD_MESSAGE);
        }
        Ok(Self {
            center,
            radius,
            start_angle,
            end_angle,
            clockwise: is_clockwise,
        })
    }

    /// Creates the arc from `start_point` through `point` to `end_point`. It is clockwise when
    /// the three points turn clockwise. A clockwise arc stores frame angles, so the world
    /// angles of the end points are mirrored (negated) before storing; mirroring leaves the
    /// sweep unchanged.
    ///
    /// Coincident or collinear points still give an arc, on the circle
    /// [`degenerate_three_point_circle`](crate::conventions::degenerate_three_point_circle)
    /// picks: a clockwise half turn (stored angles `s` and `s + π`, `s` the mirrored world
    /// angle of the diameter direction, so `0` and `π` for a diameter along +X) from the far
    /// end of the diameter back to `start_point`. Three coincident points give a
    /// counter-clockwise arc of radius 0 at `start_point` with angles `0` and `π`.
    ///
    /// # Errors
    /// [`ARC2D_OVERLOAD_MESSAGE`] when a regular triple has no finite circumcircle or the
    /// result is not finite.
    pub fn create_by_three_points(
        start_point: Point2,
        point: Point2,
        end_point: Point2,
    ) -> Result<Self, GeomError> {
        let fail = GeomError::InvalidArgument(ARC2D_OVERLOAD_MESSAGE);
        if let Some(d) = degenerate2(start_point, point, end_point) {
            let center = Point2::new(d.center.x, d.center.y);
            if !finite_p2(center) || !d.radius.is_finite() {
                return Err(fail);
            }
            let (start_angle, clockwise) = if d.all_coincident {
                (0.0, false)
            } else {
                (normalize_angle(-d.reference.y.atan2(d.reference.x)), true)
            };
            return Ok(Self {
                center,
                radius: d.radius,
                start_angle,
                end_angle: normalize_angle(start_angle + std::f64::consts::PI),
                clockwise,
            });
        }
        let c = circumcenter2(start_point, point, end_point).ok_or(fail)?;
        let turn = (point - start_point).cross(end_point - start_point);
        let (s, e) = three_point_arc2d_angles(c, start_point, end_point);
        let (s, e) = if turn < 0.0 {
            (normalize_angle(-s), normalize_angle(-e))
        } else {
            (s, e)
        };
        Self::create_by_center(c, c.distance_to(start_point), s, e, turn < 0.0)
            .map_err(|_| GeomError::InvalidArgument(ARC2D_OVERLOAD_MESSAGE))
    }

    /// The curve type.
    #[inline]
    #[must_use]
    pub fn curve_type(&self) -> Curve2DType {
        Curve2DType::Arc2D
    }

    /// Centre.
    #[inline]
    #[must_use]
    pub fn center(&self) -> Point2 {
        self.center
    }

    /// Replaces the centre.
    ///
    /// # Errors
    /// `argument value is invalid` for a non-finite point.
    pub fn set_center(&mut self, value: Point2) -> Result<(), GeomError> {
        if !finite_p2(value) {
            return invalid("argument value is invalid");
        }
        self.center = value;
        Ok(())
    }

    /// Radius.
    #[inline]
    #[must_use]
    pub fn radius(&self) -> f64 {
        self.radius
    }

    /// Replaces the radius.
    ///
    /// # Errors
    /// `argument value is invalid` for an invalid radius.
    pub fn set_radius(&mut self, value: f64) -> Result<(), GeomError> {
        if !curve_radius_is_valid(value) {
            return invalid("argument value is invalid");
        }
        self.radius = value;
        Ok(())
    }

    /// Start angle (radians from +X).
    #[inline]
    #[must_use]
    pub fn start_angle(&self) -> f64 {
        self.start_angle
    }

    /// Replaces the start angle.
    ///
    /// # Errors
    /// `argument value is invalid` when the arc would have no sweep.
    pub fn set_start_angle(&mut self, value: f64) -> Result<(), GeomError> {
        if !arc_angles_are_valid(value, self.end_angle) {
            return invalid("argument value is invalid");
        }
        self.start_angle = value;
        Ok(())
    }

    /// End angle (radians from +X).
    #[inline]
    #[must_use]
    pub fn end_angle(&self) -> f64 {
        self.end_angle
    }

    /// Replaces the end angle.
    ///
    /// # Errors
    /// `argument value is invalid` when the arc would have no sweep.
    pub fn set_end_angle(&mut self, value: f64) -> Result<(), GeomError> {
        if !arc_angles_are_valid(self.start_angle, value) {
            return invalid("argument value is invalid");
        }
        self.end_angle = value;
        Ok(())
    }

    /// True when the arc runs clockwise from start to end.
    #[inline]
    #[must_use]
    pub fn is_clockwise(&self) -> bool {
        self.clockwise
    }

    /// The swept angle (positive, at most 2π) in the arc's direction.
    #[inline]
    #[must_use]
    pub fn sweep(&self) -> f64 {
        let r = self.param_range();
        r.end - r.start
    }

    /// Point at the start angle.
    #[inline]
    #[must_use]
    pub fn start_point(&self) -> Point2 {
        self.conic().point(self.param_range().start)
    }

    /// Point at the end angle.
    #[inline]
    #[must_use]
    pub fn end_point(&self) -> Point2 {
        self.conic().point(self.param_range().end)
    }

    /// `(center, radius, startAngle, endAngle, isClockwise)`.
    #[inline]
    #[must_use]
    pub fn get_data(&self) -> (Point2, f64, f64, f64, bool) {
        (
            self.center,
            self.radius,
            self.start_angle,
            self.end_angle,
            self.clockwise,
        )
    }

    /// Replaces the whole definition (same rules as [`create_by_center`](Self::create_by_center)).
    ///
    /// # Errors
    /// As [`create_by_center`](Self::create_by_center); unchanged on error.
    pub fn set(
        &mut self,
        center: Point2,
        radius: f64,
        start_angle: f64,
        end_angle: f64,
        is_clockwise: bool,
    ) -> Result<(), GeomError> {
        *self = Self::create_by_center(center, radius, start_angle, end_angle, is_clockwise)?;
        Ok(())
    }

    /// Applies a similarity transform. The new start angle is the (frame) direction of the
    /// transformed start point — negated for a clockwise arc, whose stored angles are frame
    /// angles — the sweep is kept (`end = start + sweep` in both directions), and a mirror
    /// flips `is_clockwise`.
    ///
    /// # Errors
    /// `argument matrix is invalid` for a non-affine matrix, a non-uniform scale or a shear, or
    /// one whose result is not finite; unchanged on error.
    pub fn transform_by(&mut self, matrix: &Matrix3) -> Result<(), GeomError> {
        let s = similarity3(matrix)?;
        let sweep = self.sweep();
        // World direction of the start point: a clockwise arc's stored start angle is a frame
        // angle, so its world direction is (cos s, −sin s).
        let (sn, cs) = self.start_angle.sin_cos();
        let (wx, wy) = if self.clockwise { (cs, -sn) } else { (cs, sn) };
        let d = matrix.transform_vector(Vector2::new(wx, wy));
        let dir = d.y.atan2(d.x);
        let clockwise = self.clockwise ^ s.mirror;
        let start = if clockwise { -dir } else { dir };
        let center = matrix.transform_point(self.center);
        let radius = self.radius * s.scale;
        if !(finite_p2(center) && curve_radius_is_valid(radius)) {
            return invalid(MATRIX_MESSAGE);
        }
        self.center = center;
        self.radius = radius;
        self.start_angle = start;
        self.end_angle = start + sweep;
        self.clockwise = clockwise;
        Ok(())
    }

    #[inline]
    pub(crate) fn conic(&self) -> Conic<Point2> {
        let b = if self.clockwise {
            -self.radius
        } else {
            self.radius
        };
        Conic {
            center: self.center,
            a: Vector2::new(self.radius, 0.0),
            b: Vector2::new(0.0, b),
        }
    }

    #[inline]
    fn param_range(&self) -> Interval {
        let (a, b) = arc2d_parameter_range(self.start_angle, self.end_angle, self.clockwise);
        Interval::new(a, b)
    }

    #[inline]
    fn is_full(&self) -> bool {
        false
    }

    #[inline]
    fn circle_radius(&self) -> Option<f64> {
        Some(self.radius)
    }
}

conic_evaluator!(Arc2D, Point2, Vector2, radius);

#[cfg(test)]
mod tests {
    use super::*;
    use cw_math::eval::CurveEvaluator;
    use std::f64::consts::{FRAC_PI_2, FRAC_PI_4, PI};

    fn close(a: Point2, b: Point2) -> bool {
        a.distance_to(b) < 1e-12
    }

    #[test]
    fn circle() {
        let c = Circle2D::create_by_center(Point2::new(1.0, 2.0), 2.0).unwrap();
        assert_eq!(c.curve_type(), Curve2DType::Circle2D);
        assert_eq!(c.point_at(0.0).unwrap(), Point2::new(3.0, 2.0));
        assert!(close(c.point_at(FRAC_PI_2).unwrap(), Point2::new(1.0, 4.0)));
        assert_eq!(c.parameter_extents(), Some((0.0, TAU)));
        assert!(c.is_periodic());
        assert!((c.length_between(0.0, TAU).unwrap() - 2.0 * TAU).abs() < 1e-14);
        assert!((c.parameter_at_point(Point2::new(1.0, -5.0)).unwrap() - 1.5 * PI).abs() < 1e-15);
        let (dir, k) = c.curvature(0.3).unwrap();
        assert!((k - 0.5).abs() < 1e-15);
        assert!((dir.x + 0.3f64.cos()).abs() < 1e-15);
        assert!(
            Circle2D::create_by_center(Point2::ORIGIN, f64::NAN)
                .unwrap()
                .radius()
                .is_nan()
        );
        let t = Circle2D::create_by_three_points(
            Point2::new(1.0, 0.0),
            Point2::new(0.0, 1.0),
            Point2::new(-1.0, 0.0),
        )
        .unwrap();
        assert!(close(t.center(), Point2::ORIGIN));
        assert!((t.radius() - 1.0).abs() < 1e-15);
        let z = Circle2D::create_by_three_points(Point2::ORIGIN, Point2::ORIGIN, Point2::ORIGIN)
            .unwrap();
        assert_eq!(z.get_data(), (Point2::ORIGIN, 0.0));
        // Distinct collinear points give radius 0.5 from the first point towards the third.
        let d = Circle2D::create_by_three_points(
            Point2::ORIGIN,
            Point2::new(1.0, 1.0),
            Point2::new(2.0, 2.0),
        )
        .unwrap();
        let h = 0.5 * 0.5f64.sqrt();
        assert!(close(d.center(), Point2::new(h, h)));
        assert!((d.radius() - 0.5).abs() < 1e-15);
        let mut pts = Vec::new();
        c.strokes(
            0.0,
            TAU,
            2.0 * (1.0 - (PI / 8.0).cos()) * 1.000_001,
            &mut pts,
        )
        .unwrap();
        assert_eq!(pts.len(), 9);
    }

    #[test]
    fn arc() {
        let a = Arc2D::create_by_center(Point2::ORIGIN, 2.0, 0.0, FRAC_PI_2, false).unwrap();
        assert_eq!(a.start_point(), Point2::new(2.0, 0.0));
        assert!(close(a.end_point(), Point2::new(0.0, 2.0)));
        assert_eq!(a.parameter_extents(), Some((0.0, FRAC_PI_2)));
        assert!((a.length_between(0.0, FRAC_PI_2).unwrap() - PI).abs() < 1e-15);
        // Clockwise, frame angles 0 to +π/2: world angles 0 to −π/2 (a quarter through the
        // fourth quadrant).
        let cw = Arc2D::create_by_center(Point2::ORIGIN, 1.0, 0.0, FRAC_PI_2, true).unwrap();
        assert!((cw.sweep() - FRAC_PI_2).abs() < 1e-15);
        assert!(close(cw.end_point(), Point2::new(0.0, -1.0)));
        assert!(close(
            cw.point_at(PI / 4.0).unwrap(),
            Point2::new(0.5f64.sqrt(), -(0.5f64.sqrt()))
        ));
        // Clockwise, frame angles 0 to −π/2: world angles 0 to +π/2, the long way (3π/2).
        let long = Arc2D::create_by_center(Point2::ORIGIN, 1.0, 0.0, -FRAC_PI_2, true).unwrap();
        assert!((long.sweep() - 1.5 * PI).abs() < 1e-15);
        assert!(close(long.end_point(), Point2::new(0.0, 1.0)));
        assert_eq!(
            Arc2D::create_by_center(Point2::ORIGIN, 1.0, 1.0, 1.0, false).unwrap_err(),
            GeomError::InvalidArgument(ARC2D_OVERLOAD_MESSAGE)
        );
        let full = Arc2D::create_by_center(Point2::ORIGIN, 1.0, 0.0, TAU, false).unwrap();
        assert_eq!(full.sweep(), TAU);
        assert!(!full.is_periodic());
    }

    #[test]
    fn three_point_arcs() {
        let a = Arc2D::create_by_three_points(
            Point2::new(1.0, 0.0),
            Point2::new(0.0, 1.0),
            Point2::new(-1.0, 0.0),
        )
        .unwrap();
        assert!(!a.is_clockwise());
        assert_eq!(a.start_angle(), 0.0);
        assert_eq!(a.end_angle(), PI);
        let b = Arc2D::create_by_three_points(
            Point2::new(1.0, 0.0),
            Point2::new(0.0, -1.0),
            Point2::new(-1.0, 0.0),
        )
        .unwrap();
        assert!(b.is_clockwise());
        assert!(close(
            b.point_at(FRAC_PI_2).unwrap(),
            Point2::new(0.0, -1.0)
        ));
        assert!(close(b.end_point(), Point2::new(-1.0, 0.0)));
        // A quarter clockwise arc through the fourth quadrant: the stored angles are the
        // mirrored frame angles (0, π/2), so the parameter range runs from the start point to
        // the mid point at π/4 and to the end point at π/2.
        let q = Arc2D::create_by_three_points(
            Point2::new(1.0, 0.0),
            Point2::new(0.5f64.sqrt(), -(0.5f64.sqrt())),
            Point2::new(0.0, -1.0),
        )
        .unwrap();
        assert!(q.is_clockwise());
        assert!(close(q.center(), Point2::ORIGIN));
        assert_eq!(q.start_angle(), 0.0);
        assert!((q.end_angle() - FRAC_PI_2).abs() < 1e-15);
        assert!((q.sweep() - FRAC_PI_2).abs() < 1e-15);
        assert_eq!(q.parameter_extents(), Some((0.0, FRAC_PI_2)));
        assert!(close(
            q.point_at(FRAC_PI_4).unwrap(),
            Point2::new(0.5f64.sqrt(), -(0.5f64.sqrt()))
        ));
        assert!(close(q.end_point(), Point2::new(0.0, -1.0)));
    }

    #[test]
    fn transforms() {
        let mut a = Arc2D::create_by_center(Point2::ORIGIN, 1.0, 0.0, FRAC_PI_2, false).unwrap();
        let mut mirror = Matrix3::IDENTITY;
        mirror.m[1][1] = -1.0;
        a.transform_by(&mirror).unwrap();
        assert!(a.is_clockwise());
        assert!(close(a.end_point(), Point2::new(0.0, -1.0)));
        assert!(close(a.start_point(), Point2::new(1.0, 0.0)));
        let mut c = Circle2D::create_by_center(Point2::new(1.0, 0.0), 1.0).unwrap();
        let mut scale = Matrix3::IDENTITY;
        scale.m[0][0] = 2.0;
        scale.m[1][1] = 2.0;
        c.transform_by(&scale).unwrap();
        assert_eq!(c.get_data(), (Point2::new(2.0, 0.0), 2.0));
        scale.m[1][1] = 3.0;
        assert!(c.transform_by(&scale).is_err());
        assert_eq!(c.radius(), 2.0);
    }
}
