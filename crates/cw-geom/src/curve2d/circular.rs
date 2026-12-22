//! 2D circles and circular arcs.

use std::f64::consts::{PI, TAU};

use cw_math::{Interval, Matrix3, Point2, Tolerance, Vector2};

use crate::conic::Conic;
use crate::conic_eval::conic_evaluator;
use crate::conventions::{
    DegenerateCircle, arc_end_angle, circle_radius, circle_radius_flips_reference,
    degenerate_three_point_circle, normalize_angle,
};
use crate::error::GeomError;
use crate::types::Curve2DType;
use crate::util::{map_conic_frame2, perp, unit_scaled2};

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
/// Parameterisation: `C(t) = center + r·(cos t·X + sin t·Y)` for `t ∈ [0, 2π]` in the circle's
/// frame `(X, Y)`: `X = +X` and `Y = +Y` for a circle made by a factory (both negated for a
/// negative radius), so the curve starts on +X and runs counter-clockwise; it is periodic. A
/// transform maps the frame (see [`transform_by`](Self::transform_by)), so a transformed
/// circle may start elsewhere and run clockwise; [`set`](Self::set) restores the default.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Circle2D {
    center: Point2,
    radius: f64,
    /// Direction of parameter 0.
    x: Vector2,
    /// Direction of parameter π/2.
    y: Vector2,
}

/// The frame `(X, Y)` of a 2D circle or arc made with `radius`: `(+X, ±Y)` by the sense of
/// rotation, both negated for a negative radius.
#[inline]
fn frame_for(radius: f64, clockwise: bool) -> (Vector2, Vector2) {
    let y = if clockwise { -Vector2::Y } else { Vector2::Y };
    if circle_radius_flips_reference(radius) {
        (-Vector2::X, -y)
    } else {
        (Vector2::X, y)
    }
}

impl Circle2D {
    /// Creates the circle with the given centre and radius. Nothing is rejected: the absolute
    /// value of the radius is stored (see [`circle_radius`](crate::conventions::circle_radius)),
    /// and a negative radius starts the parameter at −X instead of +X
    /// ([`circle_radius_flips_reference`](crate::conventions::circle_radius_flips_reference)).
    ///
    /// # Errors
    /// None; the `Result` keeps the factory shape.
    pub fn create_by_center(center: Point2, radius: f64) -> Result<Self, GeomError> {
        let (x, y) = frame_for(radius, false);
        Ok(Self {
            center,
            radius: circle_radius(radius),
            x,
            y,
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

    /// Replaces the centre (any point is accepted).
    ///
    /// # Errors
    /// None; the `Result` keeps the setter shape.
    pub fn set_center(&mut self, value: Point2) -> Result<(), GeomError> {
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
    /// None; the `Result` keeps the setter shape.
    pub fn set_radius(&mut self, value: f64) -> Result<(), GeomError> {
        if circle_radius_flips_reference(value) {
            self.x = -self.x;
            self.y = -self.y;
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
    /// None; the `Result` keeps the setter shape.
    pub fn set(&mut self, center: Point2, radius: f64) -> Result<(), GeomError> {
        *self = Self::create_by_center(center, radius)?;
        Ok(())
    }

    /// Applies any matrix: the result is the exact image of the circle. The centre is mapped
    /// as a point, the frame through the linear part and divided by the length `L` of the
    /// mapped first axis, and the radius is multiplied by `L`, so the point at parameter `t`
    /// maps to the new point at `t` (a rotation turns the parameter origin, a mirror reverses
    /// the sense; a non-uniform scale or a shear leaves an elliptical image whose `radius`
    /// reads `r·L`).
    ///
    /// # Errors
    /// None; the `Result` keeps the transform shape.
    pub fn transform_by(&mut self, matrix: &Matrix3) -> Result<(), GeomError> {
        let (center, x, y, l) = map_conic_frame2(matrix, self.center, self.x, self.y);
        self.center = center;
        self.x = x;
        self.y = y;
        self.radius *= l;
        Ok(())
    }

    #[inline]
    pub(crate) fn conic(&self) -> Conic<Point2> {
        Conic {
            center: self.center,
            a: self.x * self.radius,
            b: self.y * self.radius,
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
        circular_frame(self.x, self.y).then_some(self.radius)
    }
}

/// True when `(x, y)` is an orthonormal frame (the curve is a true circle, not the image of
/// one under a non-uniform scale or a shear).
#[inline]
fn circular_frame(x: Vector2, y: Vector2) -> bool {
    let tol = 1e-12;
    (x.length() - 1.0).abs() <= tol && (y.length() - 1.0).abs() <= tol && x.dot(y).abs() <= tol
}

conic_evaluator!(Circle2D, Point2, Vector2, radius);

/// A 2D circular arc (Fusion's `Arc2D`).
///
/// Angles are in radians, measured in the arc's frame `(X, Y)` from its reference direction
/// `X`. An arc made by [`create_by_center`](Self::create_by_center) has `X = +X` and `Y = +Y`
/// counter-clockwise or `Y = −Y` clockwise (both negated for a negative radius), so for a
/// counter-clockwise arc the angles are world angles and for a clockwise arc they are frame
/// angles: a point at parameter `t` has world angle `−t`. A three-point arc takes the
/// direction from its centre to its start point as `X`, with angles `0` and the sweep.
///
/// The start angle is stored as given; the end angle is lifted by whole turns until it is at
/// least the start (see [`arc_end_angle`](crate::conventions::arc_end_angle)), so equal angles
/// give an arc of zero sweep and a sweep above 2π is kept.
///
/// Parameterisation: `C(t) = center + r·(cos t·X + sin t·Y)` over `[start, end]`; the sense of
/// rotation is carried by the frame, not by the parameter range.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Arc2D {
    center: Point2,
    radius: f64,
    x: Vector2,
    y: Vector2,
    start_angle: f64,
    end_angle: f64,
}

impl Arc2D {
    /// Creates an arc from its centre, radius and angles. Nothing is rejected: the radius is
    /// stored as its absolute value (a negative radius turns the frame by half a turn) and the
    /// end angle is lifted to at least the start angle.
    ///
    /// # Errors
    /// None; the `Result` keeps the factory shape.
    pub fn create_by_center(
        center: Point2,
        radius: f64,
        start_angle: f64,
        end_angle: f64,
        is_clockwise: bool,
    ) -> Result<Self, GeomError> {
        let (x, y) = frame_for(radius, is_clockwise);
        Ok(Self {
            center,
            radius: circle_radius(radius),
            x,
            y,
            start_angle,
            end_angle: arc_end_angle(start_angle, end_angle),
        })
    }

    /// Creates the arc from `start_point` through `point` to `end_point`. The frame's `X` is
    /// the unit direction from the centre to `start_point`, the arc is clockwise when the
    /// three points turn clockwise (`Y` is then the clockwise quarter turn of `X`), and the
    /// angles are `0` and the sweep from `start_point` to `end_point` in `[0, 2π)`.
    ///
    /// Coincident or collinear points still give an arc, on the circle
    /// [`degenerate_three_point_circle`](crate::conventions::degenerate_three_point_circle)
    /// picks: a clockwise half turn (angles `0` and `π`, `X` along the diameter) from the far
    /// end of the diameter back to `start_point`. Three coincident points give a
    /// counter-clockwise arc of radius 0 at `start_point` with angles `0` and `π`.
    ///
    /// # Errors
    /// [`ARC2D_OVERLOAD_MESSAGE`] when a regular triple has no finite circumcircle.
    pub fn create_by_three_points(
        start_point: Point2,
        point: Point2,
        end_point: Point2,
    ) -> Result<Self, GeomError> {
        let fail = GeomError::InvalidArgument(ARC2D_OVERLOAD_MESSAGE);
        if let Some(d) = degenerate2(start_point, point, end_point) {
            let center = Point2::new(d.center.x, d.center.y);
            let x = Vector2::new(d.reference.x, d.reference.y);
            let y = if d.all_coincident { perp(x) } else { -perp(x) };
            return Ok(Self {
                center,
                radius: d.radius,
                x,
                y,
                start_angle: 0.0,
                end_angle: PI,
            });
        }
        let c = circumcenter2(start_point, point, end_point).ok_or(fail)?;
        let turn = (point - start_point).cross(end_point - start_point);
        let x = unit_scaled2(start_point - c);
        let y = if turn < 0.0 { -perp(x) } else { perp(x) };
        let e = end_point - c;
        let sweep = normalize_angle(e.dot(y).atan2(e.dot(x)));
        Ok(Self {
            center: c,
            radius: c.distance_to(start_point),
            x,
            y,
            start_angle: 0.0,
            end_angle: sweep,
        })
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

    /// Replaces the centre (any point is accepted).
    ///
    /// # Errors
    /// None; the `Result` keeps the setter shape.
    pub fn set_center(&mut self, value: Point2) -> Result<(), GeomError> {
        self.center = value;
        Ok(())
    }

    /// Radius.
    #[inline]
    #[must_use]
    pub fn radius(&self) -> f64 {
        self.radius
    }

    /// Replaces the radius; never rejected (absolute value stored, a negative value turns
    /// the frame by half a turn).
    ///
    /// # Errors
    /// None; the `Result` keeps the setter shape.
    pub fn set_radius(&mut self, value: f64) -> Result<(), GeomError> {
        if circle_radius_flips_reference(value) {
            self.x = -self.x;
            self.y = -self.y;
        }
        self.radius = circle_radius(value);
        Ok(())
    }

    /// Unit reference direction (parameter 0) of the arc's frame.
    #[inline]
    #[must_use]
    pub fn reference_vector(&self) -> Vector2 {
        self.x
    }

    /// Start angle (radians from the reference direction).
    #[inline]
    #[must_use]
    pub fn start_angle(&self) -> f64 {
        self.start_angle
    }

    /// Replaces the start angle; the end angle is lifted again to at least the new start.
    ///
    /// # Errors
    /// None; the `Result` keeps the setter shape.
    pub fn set_start_angle(&mut self, value: f64) -> Result<(), GeomError> {
        self.start_angle = value;
        self.end_angle = arc_end_angle(value, self.end_angle);
        Ok(())
    }

    /// End angle (radians from the reference direction).
    #[inline]
    #[must_use]
    pub fn end_angle(&self) -> f64 {
        self.end_angle
    }

    /// Replaces the end angle (lifted to at least the start angle).
    ///
    /// # Errors
    /// None; the `Result` keeps the setter shape.
    pub fn set_end_angle(&mut self, value: f64) -> Result<(), GeomError> {
        self.end_angle = arc_end_angle(self.start_angle, value);
        Ok(())
    }

    /// True when the arc runs clockwise from start to end.
    #[inline]
    #[must_use]
    pub fn is_clockwise(&self) -> bool {
        self.x.cross(self.y) < 0.0
    }

    /// The swept angle (non-negative) in the arc's direction.
    #[inline]
    #[must_use]
    pub fn sweep(&self) -> f64 {
        self.end_angle - self.start_angle
    }

    /// Point at the start angle.
    #[inline]
    #[must_use]
    pub fn start_point(&self) -> Point2 {
        self.conic().point(self.start_angle)
    }

    /// Point at the end angle.
    #[inline]
    #[must_use]
    pub fn end_point(&self) -> Point2 {
        self.conic().point(self.end_angle)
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
            self.is_clockwise(),
        )
    }

    /// Replaces the whole definition (same rules as [`create_by_center`](Self::create_by_center));
    /// the frame returns to `(+X, ±Y)`.
    ///
    /// # Errors
    /// None; the `Result` keeps the setter shape.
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

    /// Applies any matrix, as [`Circle2D::transform_by`]: the frame is mapped and the angles
    /// are kept, so the arc becomes the exact image of the original (a mirror makes it run the
    /// other way between the same image end points).
    ///
    /// # Errors
    /// None; the `Result` keeps the transform shape.
    pub fn transform_by(&mut self, matrix: &Matrix3) -> Result<(), GeomError> {
        let (center, x, y, l) = map_conic_frame2(matrix, self.center, self.x, self.y);
        self.center = center;
        self.x = x;
        self.y = y;
        self.radius *= l;
        Ok(())
    }

    #[inline]
    pub(crate) fn conic(&self) -> Conic<Point2> {
        Conic {
            center: self.center,
            a: self.x * self.radius,
            b: self.y * self.radius,
        }
    }

    #[inline]
    fn param_range(&self) -> Interval {
        Interval::new(self.start_angle, self.end_angle)
    }

    #[inline]
    fn is_full(&self) -> bool {
        false
    }

    #[inline]
    fn circle_radius(&self) -> Option<f64> {
        circular_frame(self.x, self.y).then_some(self.radius)
    }
}

conic_evaluator!(Arc2D, Point2, Vector2, radius);

#[cfg(test)]
mod tests {
    use super::*;
    use cw_math::eval::CurveEvaluator;
    use std::f64::consts::{FRAC_PI_2, FRAC_PI_4};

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
        // A NaN centre is accepted.
        assert!(Circle2D::create_by_center(Point2::new(f64::NAN, 0.0), 1.0).is_ok());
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
        // Radius 2, full turn, tolerance 0.1: ten chords.
        let mut pts = Vec::new();
        c.strokes(0.0, TAU, 0.1, &mut pts).unwrap();
        assert_eq!(pts.len(), 11);
        assert!(c.strokes(0.0, TAU, 0.0, &mut pts).is_err());
        let zero = Circle2D::create_by_center(Point2::ORIGIN, 0.0).unwrap();
        zero.strokes(0.0, TAU, 0.1, &mut pts).unwrap();
        assert!(pts.is_empty());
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
        // Clockwise, frame angles 0 to −π/2: the end is lifted to 3π/2, world angles 0 to +π/2
        // the long way.
        let long = Arc2D::create_by_center(Point2::ORIGIN, 1.0, 0.0, -FRAC_PI_2, true).unwrap();
        assert_eq!(long.get_data(), (Point2::ORIGIN, 1.0, 0.0, 1.5 * PI, true));
        assert!(close(long.end_point(), Point2::new(0.0, 1.0)));
        // Equal angles give a zero sweep; a negative radius turns the frame.
        let z = Arc2D::create_by_center(Point2::ORIGIN, 1.0, 1.0, 1.0, false).unwrap();
        assert_eq!(z.sweep(), 0.0);
        assert_eq!(z.start_point(), z.end_point());
        let neg = Arc2D::create_by_center(Point2::ORIGIN, -1.0, 0.0, FRAC_PI_2, false).unwrap();
        assert_eq!(neg.radius(), 1.0);
        assert!(close(neg.point_at(0.0).unwrap(), Point2::new(-1.0, 0.0)));
        let full = Arc2D::create_by_center(Point2::ORIGIN, 1.0, 0.0, TAU, false).unwrap();
        assert_eq!(full.sweep(), TAU);
        assert!(!full.is_periodic());
        let mut s = full;
        s.set_start_angle(7.0).unwrap();
        assert_eq!(s.end_angle(), TAU + TAU);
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
        assert!((a.end_angle() - PI).abs() < 1e-15);
        // Clockwise: the frame starts at the first point and turns clockwise.
        let b = Arc2D::create_by_three_points(
            Point2::new(-1.0, 0.0),
            Point2::new(0.0, 1.0),
            Point2::new(1.0, 0.0),
        )
        .unwrap();
        assert!(b.is_clockwise());
        assert_eq!(b.start_angle(), 0.0);
        assert!((b.end_angle() - PI).abs() < 1e-15);
        assert!(close(b.point_at(0.0).unwrap(), Point2::new(-1.0, 0.0)));
        assert!(close(b.point_at(FRAC_PI_2).unwrap(), Point2::new(0.0, 1.0)));
        let c = Arc2D::create_by_three_points(
            Point2::new(0.0, -1.0),
            Point2::new(1.0, 0.0),
            Point2::new(-1.0, 0.0),
        )
        .unwrap();
        assert_eq!(c.start_angle(), 0.0);
        assert!((c.end_angle() - 1.5 * PI).abs() < 1e-15);
        let q = Arc2D::create_by_three_points(
            Point2::new(1.0, 0.0),
            Point2::new(0.5f64.sqrt(), -(0.5f64.sqrt())),
            Point2::new(0.0, -1.0),
        )
        .unwrap();
        assert!(q.is_clockwise());
        assert!((q.sweep() - FRAC_PI_2).abs() < 1e-15);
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
        // A non-uniform scale gives the exact image; the radius reads r·L.
        scale.m[1][1] = 6.0;
        c.transform_by(&scale).unwrap();
        assert_eq!(c.radius(), 4.0);
        assert!(close(
            c.point_at(FRAC_PI_2).unwrap(),
            Point2::new(4.0, 12.0)
        ));
    }
}
