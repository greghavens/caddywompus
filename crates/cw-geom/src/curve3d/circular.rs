//! 3D circles and circular arcs.

use std::f64::consts::TAU;

use cw_math::{Interval, Matrix4, Point3, Tolerance, Vector3};

use crate::conic::Conic;
use crate::conic_eval::conic_evaluator;
use crate::conventions::{
    arc_angles_are_valid, arc_sweep, circle_radius, circle_reference_direction,
    curve_radius_is_valid, degenerate_three_point_diameter, degenerate_three_point_normal,
    three_point_arc3d_reference, three_point_circle3d_reference,
};
use crate::error::{GeomError, invalid};
use crate::types::Curve3DType;
use crate::util::{
    MATRIX_MESSAGE, finite_p3, finite3, second_axis, similarity4, unit_scaled3, unit3,
};

/// The message `Arc3D`'s factories report when the arguments match neither overload or
/// describe no arc.
pub const ARC3D_OVERLOAD_MESSAGE: &str = "arguments fit neither (pointOne, pointTwo, pointThree) nor (center, normal, referenceVector, radius, startAngle, endAngle)";

/// Centre and unit normal (the direction of `(p2 − p1) × (p3 − p1)`) of the circle through three
/// points, or `None` when two points coincide or the three are collinear (under the global
/// tolerance). The normal is taken from the unit edge directions, so small but valid triangles
/// (whose edge cross product is below the zero-length tolerance) still give a unit normal.
pub(crate) fn circumcircle3(p1: Point3, p2: Point3, p3: Point3) -> Option<(Point3, Vector3)> {
    if p1.is_equal_to(p2) || p2.is_equal_to(p3) || p1.is_equal_to(p3) {
        return None;
    }
    let a = p2 - p1;
    let b = p3 - p1;
    if a.is_parallel_to_with(b, Tolerance::GLOBAL) {
        return None;
    }
    let n = a.cross(b);
    let n2 = n.length_squared();
    let off = (b.cross(n) * a.length_squared() + n.cross(a) * b.length_squared()) / (2.0 * n2);
    let unit = unit_scaled3(unit_scaled3(a).cross(unit_scaled3(b)));
    finite3(off).then_some((p1 + off, unit))
}

/// The circle the three-point factories build for a coincident or collinear triple: centre,
/// radius and unit normal of the circle on the diameter
/// [`degenerate_three_point_diameter`] picks, with the normal from
/// [`degenerate_three_point_normal`]. `None` when all three points coincide.
pub(crate) fn degenerate_circle3(
    p1: Point3,
    p2: Point3,
    p3: Point3,
) -> Option<(Point3, f64, Vector3)> {
    let (a, b) = degenerate_three_point_diameter(p1, p2, p3)?;
    let c = a.midpoint(b);
    Some((c, c.distance_to(a), degenerate_three_point_normal(b - a)))
}

/// Applies a similarity to an orthonormal frame `(x, n × x)` and returns the new
/// `(x', n')`, preserving the parameterisation's image.
#[inline]
pub(crate) fn transform_frame(
    m: &Matrix4,
    scale: f64,
    x: Vector3,
    n: Vector3,
) -> (Vector3, Vector3) {
    let y = n.cross(x);
    let x2 = (m.transform_vector(x) / scale).normalized();
    let y2 = m.transform_vector(y) / scale;
    let n2 = x2.cross(y2).normalized();
    (x2, n2)
}

/// A full 3D circle (Fusion's `Circle3D`).
///
/// Parameterisation: `C(t) = center + r·(cos t·X + sin t·(N × X))` for `t ∈ [0, 2π]`, where
/// `N` is the unit normal and `X` the reference direction: the centre-and-normal constructor
/// passes the supplied normal components to the arbitrary-perpendicular rule rather than the
/// unit normal, so inputs with different magnitudes can select different branches (see
/// [`circle_reference_direction`](crate::conventions::circle_reference_direction)).
/// Periodic.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Circle3D {
    center: Point3,
    normal: Vector3,
    reference: Vector3,
    radius: f64,
}

impl Circle3D {
    /// Creates the circle with the given centre, normal and radius. A zero radius is kept and
    /// a negative radius is stored as its absolute value (see
    /// [`circle_radius`](crate::conventions::circle_radius)).
    ///
    /// # Errors
    /// `argument center is invalid` (non-finite), `argument normal is invalid` (zero-length under
    /// the global tolerance or non-finite), `argument radius is invalid` (non-finite).
    pub fn create_by_center(
        center: Point3,
        normal: Vector3,
        radius: f64,
    ) -> Result<Self, GeomError> {
        if !finite_p3(center) {
            return invalid("argument center is invalid");
        }
        let n = unit3(normal, "argument normal is invalid")?;
        let Some(radius) = circle_radius(radius) else {
            return invalid("argument radius is invalid");
        };
        Ok(Self {
            center,
            normal: n,
            reference: circle_reference_direction(normal),
            radius,
        })
    }

    /// Creates the circle through three points; the normal is `(p2 − p1) × (p3 − p1)`,
    /// normalised, so the points run counter-clockwise about it. The reference direction is
    /// the arbitrary perpendicular of the computed unit normal — normalisation precedes the
    /// rule, so unlike the centre-and-normal constructor the raw components cannot reach it
    /// (see [`three_point_circle3d_reference`](crate::conventions::three_point_circle3d_reference)).
    /// Coincident or collinear points still give a circle: the one on the diameter
    /// [`degenerate_three_point_diameter`](crate::conventions::degenerate_three_point_diameter)
    /// picks, in the plane
    /// [`degenerate_three_point_normal`](crate::conventions::degenerate_three_point_normal)
    /// gives.
    ///
    /// # Errors
    /// [`GeomError::CollinearPoints`] when all three points coincide.
    pub fn create_by_three_points(
        point_one: Point3,
        point_two: Point3,
        point_three: Point3,
    ) -> Result<Self, GeomError> {
        let (c, r, n) = match circumcircle3(point_one, point_two, point_three) {
            Some((c, n)) => (c, c.distance_to(point_one), n),
            None => degenerate_circle3(point_one, point_two, point_three)
                .ok_or(GeomError::CollinearPoints)?,
        };
        let mut circle = Self::create_by_center(c, n, r)?;
        circle.reference = three_point_circle3d_reference(circle.normal);
        Ok(circle)
    }

    /// The curve type.
    #[inline]
    #[must_use]
    pub fn curve_type(&self) -> Curve3DType {
        Curve3DType::Circle3D
    }

    /// Centre.
    #[inline]
    #[must_use]
    pub fn center(&self) -> Point3 {
        self.center
    }

    /// Replaces the centre.
    ///
    /// # Errors
    /// `argument value is invalid` for a non-finite point.
    pub fn set_center(&mut self, value: Point3) -> Result<(), GeomError> {
        if !finite_p3(value) {
            return invalid("argument value is invalid");
        }
        self.center = value;
        Ok(())
    }

    /// Unit normal.
    #[inline]
    #[must_use]
    pub fn normal(&self) -> Vector3 {
        self.normal
    }

    /// Replaces the normal; the reference direction (parameter 0) is recomputed from it.
    ///
    /// # Errors
    /// `argument value is invalid` for a zero-length or non-finite vector.
    pub fn set_normal(&mut self, value: Vector3) -> Result<(), GeomError> {
        let n = unit3(value, "argument value is invalid")?;
        self.normal = n;
        self.reference = circle_reference_direction(value);
        Ok(())
    }

    /// Unit reference direction (the direction of parameter 0).
    #[inline]
    #[must_use]
    pub fn reference_vector(&self) -> Vector3 {
        self.reference
    }

    /// Radius.
    #[inline]
    #[must_use]
    pub fn radius(&self) -> f64 {
        self.radius
    }

    /// Replaces the radius; a negative value is stored as its absolute value.
    ///
    /// # Errors
    /// `argument value is invalid` for a non-finite radius.
    pub fn set_radius(&mut self, value: f64) -> Result<(), GeomError> {
        let Some(radius) = circle_radius(value) else {
            return invalid("argument value is invalid");
        };
        self.radius = radius;
        Ok(())
    }

    /// `(center, normal, radius)`.
    #[inline]
    #[must_use]
    pub fn get_data(&self) -> (Point3, Vector3, f64) {
        (self.center, self.normal, self.radius)
    }

    /// Replaces the whole definition (same rules as [`create_by_center`](Self::create_by_center)).
    ///
    /// # Errors
    /// As [`create_by_center`](Self::create_by_center); unchanged on error.
    pub fn set(&mut self, center: Point3, normal: Vector3, radius: f64) -> Result<(), GeomError> {
        *self = Self::create_by_center(center, normal, radius)?;
        Ok(())
    }

    /// Applies a similarity transform; the parameterisation is carried along (the point at
    /// parameter `t` maps to the new point at `t`).
    ///
    /// # Errors
    /// `argument matrix is invalid` for a non-affine matrix, a non-uniform scale or a shear, or
    /// one whose result is not finite; unchanged on error.
    pub fn transform_by(&mut self, matrix: &Matrix4) -> Result<(), GeomError> {
        let s = similarity4(matrix)?;
        let (x, n) = transform_frame(matrix, s.scale, self.reference, self.normal);
        let center = matrix.transform_point(self.center);
        let radius = self.radius * s.scale;
        if !(finite_p3(center) && circle_radius(radius).is_some()) {
            return invalid(MATRIX_MESSAGE);
        }
        self.center = center;
        self.reference = x;
        self.normal = n;
        self.radius = radius;
        Ok(())
    }

    #[inline]
    pub(crate) fn conic(&self) -> Conic<Point3> {
        Conic {
            center: self.center,
            a: self.reference * self.radius,
            b: second_axis(self.normal, self.reference) * self.radius,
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

conic_evaluator!(Circle3D, Point3, Vector3);

/// A 3D circular arc (Fusion's `Arc3D`).
///
/// The arc lies in the plane through `center` perpendicular to `normal`; angles are measured
/// from `referenceVector` with a right-hand rotation about the normal, and the arc runs
/// counter-clockwise about the normal from the start angle to the end angle. The stored angles
/// are returned as given.
///
/// Parameterisation: `C(t) = center + r·(cos t·X + sin t·(N × X))` over
/// `[start, start + sweep]`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Arc3D {
    center: Point3,
    normal: Vector3,
    reference: Vector3,
    radius: f64,
    start_angle: f64,
    end_angle: f64,
}

/// Validates an arc's axes; returns the unit normal and unit reference vector.
fn check_axes(
    normal: Vector3,
    reference: Vector3,
    normal_message: &'static str,
) -> Result<(Vector3, Vector3), GeomError> {
    let n = unit3(normal, normal_message)?;
    let r = unit3(reference, "argument referenceVector is invalid")?;
    if !n.is_perpendicular_to_with(r, Tolerance::GLOBAL) {
        return invalid("argument referenceVector is invalid");
    }
    Ok((n, r))
}

impl Arc3D {
    /// Creates the arc.
    ///
    /// # Errors
    /// `argument center is invalid` (non-finite), `argument normal is invalid for the arc axes` (zero-length or
    /// non-finite), `argument referenceVector is invalid` (zero-length, non-finite
    /// or not perpendicular to the normal under the global tolerance), `argument radius is invalid`,
    /// and
    /// [`ARC3D_OVERLOAD_MESSAGE`] when the angles give no sweep.
    pub fn create_by_center(
        center: Point3,
        normal: Vector3,
        reference_vector: Vector3,
        radius: f64,
        start_angle: f64,
        end_angle: f64,
    ) -> Result<Self, GeomError> {
        if !finite_p3(center) {
            return invalid("argument center is invalid");
        }
        let (n, r) = check_axes(
            normal,
            reference_vector,
            "argument normal is invalid for the arc axes",
        )?;
        if !curve_radius_is_valid(radius) {
            return invalid("argument radius is invalid");
        }
        if !arc_angles_are_valid(start_angle, end_angle) {
            return invalid(ARC3D_OVERLOAD_MESSAGE);
        }
        Ok(Self {
            center,
            normal: n,
            reference: r,
            radius,
            start_angle,
            end_angle,
        })
    }

    /// Creates the arc from `point_one` through `point_two` to `point_three`. The normal is
    /// `(p2 − p1) × (p3 − p1)`, normalised; the reference vector and angles follow
    /// [`three_point_arc3d_reference`](crate::conventions::three_point_arc3d_reference).
    ///
    /// Coincident or collinear points still give an arc: half of the circle on the diameter
    /// [`degenerate_three_point_diameter`](crate::conventions::degenerate_three_point_diameter)
    /// picks, in the plane
    /// [`degenerate_three_point_normal`](crate::conventions::degenerate_three_point_normal)
    /// gives, from `point_one` (angle 0) to the far end of that diameter (angle `π`).
    ///
    /// # Errors
    /// [`ARC3D_OVERLOAD_MESSAGE`] when all three points coincide or the result is not finite.
    pub fn create_by_three_points(
        point_one: Point3,
        point_two: Point3,
        point_three: Point3,
    ) -> Result<Self, GeomError> {
        let fail = GeomError::InvalidArgument(ARC3D_OVERLOAD_MESSAGE);
        let Some((c, n)) = circumcircle3(point_one, point_two, point_three) else {
            let (c, r, n) = degenerate_circle3(point_one, point_two, point_three).ok_or(fail)?;
            let x = three_point_arc3d_reference(c, point_one);
            return Self::create_by_center(c, n, x, r, 0.0, std::f64::consts::PI)
                .map_err(|_| fail);
        };
        let x = three_point_arc3d_reference(c, point_one);
        let y = n.cross(x);
        let w = point_three - c;
        let sweep = crate::conventions::normalize_angle(w.dot(y).atan2(w.dot(x)));
        Self::create_by_center(c, n, x, c.distance_to(point_one), 0.0, sweep).map_err(|_| fail)
    }

    /// The curve type.
    #[inline]
    #[must_use]
    pub fn curve_type(&self) -> Curve3DType {
        Curve3DType::Arc3D
    }

    /// Centre.
    #[inline]
    #[must_use]
    pub fn center(&self) -> Point3 {
        self.center
    }

    /// Replaces the centre.
    ///
    /// # Errors
    /// `argument value is invalid` for a non-finite point.
    pub fn set_center(&mut self, value: Point3) -> Result<(), GeomError> {
        if !finite_p3(value) {
            return invalid("argument value is invalid");
        }
        self.center = value;
        Ok(())
    }

    /// Unit normal.
    #[inline]
    #[must_use]
    pub fn normal(&self) -> Vector3 {
        self.normal
    }

    /// Unit reference vector (the direction of angle 0).
    #[inline]
    #[must_use]
    pub fn reference_vector(&self) -> Vector3 {
        self.reference
    }

    /// Replaces both axes; they must be perpendicular.
    ///
    /// # Errors
    /// `argument normal is invalid for the arc axes` for a zero-length or non-finite normal,
    /// `argument referenceVector is invalid` for a bad or non-perpendicular reference vector;
    /// unchanged on error.
    pub fn set_axes(
        &mut self,
        normal: Vector3,
        reference_vector: Vector3,
    ) -> Result<(), GeomError> {
        let (n, r) = check_axes(
            normal,
            reference_vector,
            "argument normal is invalid for the arc axes",
        )?;
        self.normal = n;
        self.reference = r;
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

    /// Start angle.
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

    /// End angle.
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

    /// The swept angle (positive, at most 2π).
    #[inline]
    #[must_use]
    pub fn sweep(&self) -> f64 {
        arc_sweep(self.start_angle, self.end_angle)
    }

    /// Point at the start angle.
    #[inline]
    #[must_use]
    pub fn start_point(&self) -> Point3 {
        self.conic().point(self.start_angle)
    }

    /// Point at the end angle.
    #[inline]
    #[must_use]
    pub fn end_point(&self) -> Point3 {
        self.conic().point(self.start_angle + self.sweep())
    }

    /// `(center, normal, referenceVector, radius, startAngle, endAngle)`.
    #[inline]
    #[must_use]
    pub fn get_data(&self) -> (Point3, Vector3, Vector3, f64, f64, f64) {
        (
            self.center,
            self.normal,
            self.reference,
            self.radius,
            self.start_angle,
            self.end_angle,
        )
    }

    /// Replaces the whole definition (same rules as [`create_by_center`](Self::create_by_center)).
    ///
    /// # Errors
    /// As [`create_by_center`](Self::create_by_center); unchanged on error.
    pub fn set(
        &mut self,
        center: Point3,
        normal: Vector3,
        reference_vector: Vector3,
        radius: f64,
        start_angle: f64,
        end_angle: f64,
    ) -> Result<(), GeomError> {
        *self = Self::create_by_center(
            center,
            normal,
            reference_vector,
            radius,
            start_angle,
            end_angle,
        )?;
        Ok(())
    }

    /// Applies a similarity transform; the frame is carried along and the angles are kept (a
    /// mirror flips the normal).
    ///
    /// # Errors
    /// `argument matrix is invalid` for a non-affine matrix, a non-uniform scale or a shear, or
    /// one whose result is not finite; unchanged on error.
    pub fn transform_by(&mut self, matrix: &Matrix4) -> Result<(), GeomError> {
        let s = similarity4(matrix)?;
        let (x, n) = transform_frame(matrix, s.scale, self.reference, self.normal);
        let center = matrix.transform_point(self.center);
        let radius = self.radius * s.scale;
        if !(finite_p3(center) && curve_radius_is_valid(radius)) {
            return invalid(MATRIX_MESSAGE);
        }
        self.center = center;
        self.reference = x;
        self.normal = n;
        self.radius = radius;
        Ok(())
    }

    #[inline]
    pub(crate) fn conic(&self) -> Conic<Point3> {
        Conic {
            center: self.center,
            a: self.reference * self.radius,
            b: second_axis(self.normal, self.reference) * self.radius,
        }
    }

    #[inline]
    fn param_range(&self) -> Interval {
        Interval::new(self.start_angle, self.start_angle + self.sweep())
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

conic_evaluator!(Arc3D, Point3, Vector3);

#[cfg(test)]
mod tests {
    use super::*;
    use cw_math::eval::CurveEvaluator;
    use std::f64::consts::{FRAC_PI_2, PI};

    fn close(a: Point3, b: Point3) -> bool {
        a.distance_to(b) < 1e-12
    }

    #[test]
    fn circle_parameter_origin() {
        // Normal +Z: the perpendicular is (z, 0, −x) = (1, 0, 0).
        let c = Circle3D::create_by_center(Point3::ORIGIN, Vector3::Z, 2.0).unwrap();
        assert_eq!(c.reference_vector(), Vector3::X);
        assert_eq!(c.point_at(0.0).unwrap(), Point3::new(2.0, 0.0, 0.0));
        assert!(close(
            c.point_at(FRAC_PI_2).unwrap(),
            Point3::new(0.0, 2.0, 0.0)
        ));
        // Normal +X: (−y, x, 0) = (0, 1, 0).
        let c = Circle3D::create_by_center(Point3::ORIGIN, Vector3::X, 1.0).unwrap();
        assert_eq!(c.reference_vector(), Vector3::Y);
        assert!(close(
            c.point_at(FRAC_PI_2).unwrap(),
            Point3::new(0.0, 0.0, 1.0)
        ));
        assert_eq!(
            Circle3D::create_by_center(Point3::ORIGIN, Vector3::ZERO, 1.0).unwrap_err(),
            GeomError::InvalidArgument("argument normal is invalid")
        );
        assert_eq!(
            Circle3D::create_by_center(Point3::ORIGIN, Vector3::Z, f64::INFINITY).unwrap_err(),
            GeomError::InvalidArgument("argument radius is invalid")
        );
    }

    #[test]
    fn circle_three_points() {
        let c = Circle3D::create_by_three_points(
            Point3::new(1.0, 0.0, 5.0),
            Point3::new(0.0, 1.0, 5.0),
            Point3::new(-1.0, 0.0, 5.0),
        )
        .unwrap();
        assert!(close(c.center(), Point3::new(0.0, 0.0, 5.0)));
        assert_eq!(c.normal(), Vector3::Z);
        assert!((c.radius() - 1.0).abs() < 1e-15);
        assert_eq!(
            Circle3D::create_by_three_points(Point3::ORIGIN, Point3::ORIGIN, Point3::ORIGIN)
                .unwrap_err(),
            GeomError::CollinearPoints
        );
        let t = c.parameter_at_point(Point3::new(0.0, -3.0, 9.0)).unwrap();
        assert!((t - 1.5 * PI).abs() < 1e-15);
    }

    #[test]
    fn arc() {
        let a =
            Arc3D::create_by_center(Point3::ORIGIN, Vector3::Z, Vector3::Y, 1.0, 0.0, FRAC_PI_2)
                .unwrap();
        assert_eq!(a.start_point(), Point3::new(0.0, 1.0, 0.0));
        assert!(close(a.end_point(), Point3::new(-1.0, 0.0, 0.0)));
        assert_eq!(
            Arc3D::create_by_center(
                Point3::ORIGIN,
                Vector3::Z,
                Vector3::new(0.0, 1.0, 0.1),
                1.0,
                0.0,
                1.0
            )
            .unwrap_err(),
            GeomError::InvalidArgument("argument referenceVector is invalid")
        );
        assert_eq!(
            Arc3D::create_by_center(Point3::ORIGIN, Vector3::Z, Vector3::X, 1.0, 2.0, 2.0)
                .unwrap_err(),
            GeomError::InvalidArgument(ARC3D_OVERLOAD_MESSAGE)
        );
        let mut b = a;
        assert_eq!(
            b.set_axes(Vector3::ZERO, Vector3::X).unwrap_err(),
            GeomError::InvalidArgument("argument normal is invalid for the arc axes")
        );
        assert_eq!(b, a);
        let t = Arc3D::create_by_three_points(
            Point3::new(1.0, 0.0, 0.0),
            Point3::new(0.0, -1.0, 0.0),
            Point3::new(-1.0, 0.0, 0.0),
        )
        .unwrap();
        assert_eq!(t.normal(), -Vector3::Z);
        assert_eq!(t.start_angle(), 0.0);
        assert!((t.end_angle() - PI).abs() < 1e-15);
        assert!(close(
            t.point_at(FRAC_PI_2).unwrap(),
            Point3::new(0.0, -1.0, 0.0)
        ));
        assert!(close(t.end_point(), Point3::new(-1.0, 0.0, 0.0)));
    }

    #[test]
    fn transforms_carry_the_frame() {
        let mut a =
            Arc3D::create_by_center(Point3::ORIGIN, Vector3::Z, Vector3::X, 1.0, 0.0, 1.0).unwrap();
        let before = a.point_at(0.5).unwrap();
        let mut m = Matrix4::IDENTITY;
        m.m[2][2] = -1.0; // mirror z
        m.m[0][3] = 3.0;
        a.transform_by(&m).unwrap();
        assert!(close(a.point_at(0.5).unwrap(), m.transform_point(before)));
        // Mirroring across the arc's own plane leaves the arc and its normal unchanged.
        assert_eq!(a.normal(), Vector3::Z);
        let rot = Matrix4::rotation(0.7, Vector3::new(1.0, 2.0, 3.0), Point3::new(1.0, 0.0, 0.0))
            .unwrap();
        let mut c = Circle3D::create_by_center(
            Point3::new(1.0, 2.0, 3.0),
            Vector3::new(1.0, 1.0, 0.0),
            2.0,
        )
        .unwrap();
        let p = c.point_at(1.0).unwrap();
        c.transform_by(&rot).unwrap();
        assert!(close(c.point_at(1.0).unwrap(), rot.transform_point(p)));
    }
}
