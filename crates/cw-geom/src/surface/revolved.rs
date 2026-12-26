//! Sphere and torus.

use std::f64::consts::TAU;

use cw_math::eval::{EvalError, Singularities, SurfaceDerivatives, SurfaceEvaluator};
use cw_math::{Interval, Matrix4, Point2, Point3, Vector3};

use crate::conventions::{
    SPHERE_AXIS, SPHERE_LATITUDE_RANGE, SPHERE_REFERENCE, guarded_unit, torus_reference_direction,
};
use crate::error::{GeomError, invalid};
use crate::surface::frame::{Frame, angle_range, radial, wrap};
use crate::types::SurfaceType;
use crate::util::similarity4;

/// A sphere (Fusion's `Sphere`).
///
/// `S(u, v) = origin + r·cos u·(cos v·X + sin v·Y) + r·sin u·Z` with `(X, Y, Z)` the world
/// axes (see [`SPHERE_AXIS`](crate::conventions::SPHERE_AXIS)), or the sphere's own axes
/// for one made with [`Sphere::with_axes`]: `u` is the latitude in
/// `[−π/2, π/2]` with the poles as singular values, `v` the longitude in `[−π, π]`
/// (periodic, seam opposite `X`). The normal points outward.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Sphere {
    frame: Frame,
    radius: f64,
}

impl Sphere {
    /// Creates the sphere. The origin is not checked; a radius of 0 is accepted.
    ///
    /// # Errors
    /// An internal validation error for a negative or NaN radius.
    pub fn create(origin: Point3, radius: f64) -> Result<Self, GeomError> {
        if radius < 0.0 || radius.is_nan() {
            return Err(GeomError::InternalValidation("radius must not be negative"));
        }
        Ok(Self::build(origin, radius))
    }

    /// Creates the sphere on its own axes: `pole` is the direction of latitude π/2 and
    /// `reference` the direction of zero longitude (made perpendicular to the pole). With
    /// `reversed_longitude` the longitude runs the other way round the pole, from the
    /// reference direction towards `reference × pole` instead of `pole × reference`.
    ///
    /// # Errors
    /// An internal validation error for a negative or NaN radius, a pole of zero length,
    /// or a reference direction parallel to the pole.
    pub fn with_axes(
        origin: Point3,
        radius: f64,
        pole: Vector3,
        reference: Vector3,
        reversed_longitude: bool,
    ) -> Result<Self, GeomError> {
        if radius < 0.0 || radius.is_nan() {
            return Err(GeomError::InternalValidation("radius must not be negative"));
        }
        let z = pole
            .try_normalized()
            .ok_or(GeomError::InternalValidation("the pole must not be zero"))?;
        let x = (reference - z * reference.dot(z)).try_normalized().ok_or(
            GeomError::InternalValidation(
                "the reference direction must not be parallel to the pole",
            ),
        )?;
        let mut frame = Frame::from_axes(origin, z, x);
        if reversed_longitude {
            frame.y = -frame.y;
        }
        Ok(Self { frame, radius })
    }

    /// The direction of latitude π/2.
    #[inline]
    #[must_use]
    pub fn pole(&self) -> Vector3 {
        self.frame.z
    }

    /// The direction of zero latitude and zero longitude.
    #[inline]
    #[must_use]
    pub fn reference_direction(&self) -> Vector3 {
        self.frame.x
    }

    /// Whether the longitude runs from the reference direction towards
    /// `reference × pole` (the other way round from [`Sphere::create`]'s spheres).
    #[inline]
    #[must_use]
    pub fn longitude_reversed(&self) -> bool {
        self.frame.z.cross(self.frame.x).dot(self.frame.y) < 0.0
    }

    fn build(origin: Point3, radius: f64) -> Self {
        Self {
            frame: Frame::from_axes(origin, SPHERE_AXIS, SPHERE_REFERENCE),
            radius,
        }
    }

    /// The surface type.
    #[inline]
    #[must_use]
    pub fn surface_type(&self) -> SurfaceType {
        SurfaceType::Sphere
    }

    /// Centre.
    #[inline]
    #[must_use]
    pub fn origin(&self) -> Point3 {
        self.frame.origin
    }

    /// Replaces the centre (any point is accepted).
    ///
    /// # Errors
    /// None; the `Result` keeps the setter shape.
    pub fn set_origin(&mut self, value: Point3) -> Result<(), GeomError> {
        self.frame.origin = value;
        Ok(())
    }

    /// Radius.
    #[inline]
    #[must_use]
    pub fn radius(&self) -> f64 {
        self.radius
    }

    /// Replaces the radius: any value is accepted and its absolute value stored.
    ///
    /// # Errors
    /// None; the `Result` keeps the setter shape.
    pub fn set_radius(&mut self, value: f64) -> Result<(), GeomError> {
        self.radius = value.abs();
        Ok(())
    }

    /// `(origin, radius)`.
    #[inline]
    #[must_use]
    pub fn get_data(&self) -> (Point3, f64) {
        (self.frame.origin, self.radius)
    }

    /// Replaces the whole definition; the parameterisation axes return to the world axes.
    ///
    /// # Errors
    /// `argument radius is invalid` for a negative or NaN radius; unchanged on error.
    pub fn set(&mut self, origin: Point3, radius: f64) -> Result<(), GeomError> {
        if radius < 0.0 || radius.is_nan() {
            return invalid("argument radius is invalid");
        }
        *self = Self::build(origin, radius);
        Ok(())
    }

    /// Applies a similarity transform (the parameterisation axes are carried along, so each
    /// parameter maps to the image of its point). Any other matrix leaves the sphere
    /// unchanged; the call always succeeds.
    ///
    /// # Errors
    /// None; the `Result` keeps the transform shape.
    pub fn transform_by(&mut self, matrix: &Matrix4) -> Result<(), GeomError> {
        if let Some(s) = similarity4(matrix) {
            self.frame = self.frame.transformed(matrix, s);
            self.radius *= s.scale;
        }
        Ok(())
    }

    /// Distance from `point` to the sphere.
    #[inline]
    #[must_use]
    pub fn distance_to(&self, point: Point3) -> f64 {
        (point.distance_to(self.frame.origin) - self.radius).abs()
    }

    /// The sphere's frame: `x` the direction of zero longitude, `z` the pole.
    #[inline]
    pub(crate) fn frame(&self) -> &Frame {
        &self.frame
    }

    #[inline]
    fn u_interval() -> Interval {
        Interval::new(SPHERE_LATITUDE_RANGE.0, SPHERE_LATITUDE_RANGE.1)
    }
}

impl SurfaceEvaluator for Sphere {
    #[inline]
    fn u_range(&self) -> Interval {
        Self::u_interval()
    }

    #[inline]
    fn v_range(&self) -> Interval {
        angle_range()
    }

    #[inline]
    fn period_v(&self) -> Option<f64> {
        Some(TAU)
    }

    /// See [`closed_by_ends`](crate::surface::closed_by_ends).
    fn is_closed_in_u(&self) -> bool {
        crate::surface::closed_by_ends(self, true)
    }

    fn is_closed_in_v(&self) -> bool {
        crate::surface::closed_by_ends(self, false)
    }

    fn singularities_u(&self) -> Singularities {
        Singularities::new(&[SPHERE_LATITUDE_RANGE.0, SPHERE_LATITUDE_RANGE.1])
    }

    fn evaluate(&self, uv: Point2, order: usize) -> Result<SurfaceDerivatives, EvalError> {
        let f = &self.frame;
        let r = self.radius;
        let (su, cu) = uv.x.sin_cos();
        let (e, ep) = radial(f, uv.y);
        let mut d = SurfaceDerivatives::at(f.origin + e * (r * cu) + f.z * (r * su));
        if order >= 1 {
            d.du = f.z * (r * cu) - e * (r * su);
            d.dv = ep * (r * cu);
            if order >= 2 {
                d.duu = -(e * (r * cu) + f.z * (r * su));
                d.duv = -ep * (r * su);
                d.dvv = -e * (r * cu);
                if order >= 3 {
                    d.duuu = e * (r * su) - f.z * (r * cu);
                    d.duuv = -ep * (r * cu);
                    d.duvv = e * (r * su);
                    d.dvvv = -ep * (r * cu);
                }
            }
        }
        Ok(d)
    }

    /// Latitude and longitude (in `[−π, π)`, 0 on the reference direction) of the direction
    /// from the centre (0, 0 at the centre itself).
    fn parameter_at_point(&self, point: Point3) -> Result<Point2, EvalError> {
        let l = self.frame.local_point(point);
        if !(l.x.is_finite() && l.y.is_finite() && l.z.is_finite()) {
            return Err(EvalError::NonFinite);
        }
        let rho = l.x.hypot(l.y);
        let v = if rho == 0.0 {
            0.0
        } else {
            wrap(l.y.atan2(l.x))
        };
        Ok(Point2::new(l.z.atan2(rho), v))
    }

    /// The outward unit normal, also at the poles.
    fn normal_at_parameter(&self, uv: Point2) -> Result<Vector3, EvalError> {
        let (e, _) = radial(&self.frame, uv.y);
        let (su, cu) = uv.x.sin_cos();
        Ok(e * cu + self.frame.z * su)
    }

    /// Outward normal at a point (the direction from the centre).
    fn normal_at_point(&self, point: Point3) -> Result<Vector3, EvalError> {
        let d = point - self.frame.origin;
        d.try_normalized().ok_or(EvalError::Degenerate)
    }
}

/// A torus (Fusion's `Torus`).
///
/// `S(u, v) = origin + (R + r·cos u)·(cos v·X + sin v·Y) + r·sin u·Z`: `u` is the angle around
/// the tube (0 on the outer equator, `π/2` on the side the axis points to) and `v` the angle
/// around the axis, both in `[−π, π]` and periodic. `X` is the reference direction of
/// [`torus_reference_direction`], or the torus's own for one made with
/// [`Torus::with_reference`]. The normal points out of the tube everywhere (the unit
/// direction from the tube's centre circle).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Torus {
    frame: Frame,
    major_radius: f64,
    minor_radius: f64,
}

impl Torus {
    /// Creates the torus. The origin and axis are not checked; a minor radius above the major
    /// radius (a spindle torus) is accepted, as are a NaN major radius and an infinite minor
    /// radius.
    ///
    /// # Errors
    /// An internal validation error for a major radius of 0 or below, or a minor radius of 0
    /// or below or NaN.
    pub fn create(
        origin: Point3,
        axis: Vector3,
        major_radius: f64,
        minor_radius: f64,
    ) -> Result<Self, GeomError> {
        if major_radius <= 0.0 {
            return Err(GeomError::InternalValidation(
                "majorRadius must be positive",
            ));
        }
        if minor_radius.is_nan() || minor_radius <= 0.0 {
            return Err(GeomError::InternalValidation(
                "minorRadius must be positive",
            ));
        }
        Ok(Self::build(origin, axis, major_radius, minor_radius))
    }

    /// Creates the torus with its own reference direction (`v = 0`, made perpendicular to
    /// the axis) in place of [`torus_reference_direction`]'s. With `reversed_longitude` `v`
    /// runs the other way round the axis, from the reference direction towards
    /// `reference × axis` instead of `axis × reference`.
    ///
    /// # Errors
    /// [`Torus::create`]'s, and an internal validation error for an axis of zero length or
    /// a reference direction parallel to the axis.
    pub fn with_reference(
        origin: Point3,
        axis: Vector3,
        major_radius: f64,
        minor_radius: f64,
        reference: Vector3,
        reversed_longitude: bool,
    ) -> Result<Self, GeomError> {
        let mut t = Self::create(origin, axis, major_radius, minor_radius)?;
        let z = axis
            .try_normalized()
            .ok_or(GeomError::InternalValidation("the axis must not be zero"))?;
        let x = (reference - z * reference.dot(z)).try_normalized().ok_or(
            GeomError::InternalValidation(
                "the reference direction must not be parallel to the axis",
            ),
        )?;
        t.frame = Frame::from_axes(origin, z, x);
        if reversed_longitude {
            t.frame.y = -t.frame.y;
        }
        Ok(t)
    }

    /// Whether `v` runs from the reference direction towards `reference × axis` (the other
    /// way round from [`Torus::create`]'s tori).
    #[inline]
    #[must_use]
    pub fn longitude_reversed(&self) -> bool {
        self.frame.z.cross(self.frame.x).dot(self.frame.y) < 0.0
    }

    fn build(origin: Point3, axis: Vector3, major_radius: f64, minor_radius: f64) -> Self {
        let z = guarded_unit(axis);
        Self {
            frame: Frame::from_axes(origin, z, torus_reference_direction(z)),
            major_radius,
            minor_radius,
        }
    }

    /// The surface type.
    #[inline]
    #[must_use]
    pub fn surface_type(&self) -> SurfaceType {
        SurfaceType::Torus
    }

    /// Centre.
    #[inline]
    #[must_use]
    pub fn origin(&self) -> Point3 {
        self.frame.origin
    }

    /// Replaces the centre (any point is accepted).
    ///
    /// # Errors
    /// None; the `Result` keeps the setter shape.
    pub fn set_origin(&mut self, value: Point3) -> Result<(), GeomError> {
        self.frame.origin = value;
        Ok(())
    }

    /// Axis (unit unless given with a length of `1e-12` or less).
    #[inline]
    #[must_use]
    pub fn axis(&self) -> Vector3 {
        self.frame.z
    }

    /// Replaces the axis (any vector is accepted); the reference direction is recomputed
    /// from it.
    ///
    /// # Errors
    /// None; the `Result` keeps the setter shape.
    pub fn set_axis(&mut self, value: Vector3) -> Result<(), GeomError> {
        *self = Self::build(
            self.frame.origin,
            value,
            self.major_radius,
            self.minor_radius,
        );
        Ok(())
    }

    /// Unit direction of `v = 0`.
    #[inline]
    #[must_use]
    pub fn reference_direction(&self) -> Vector3 {
        self.frame.x
    }

    /// Major radius (axis to tube centre).
    #[inline]
    #[must_use]
    pub fn major_radius(&self) -> f64 {
        self.major_radius
    }

    /// Replaces the major radius (any value is accepted).
    ///
    /// # Errors
    /// None; the `Result` keeps the setter shape.
    pub fn set_major_radius(&mut self, value: f64) -> Result<(), GeomError> {
        self.major_radius = value;
        Ok(())
    }

    /// Minor (tube) radius.
    #[inline]
    #[must_use]
    pub fn minor_radius(&self) -> f64 {
        self.minor_radius
    }

    /// Replaces the minor radius (any value is accepted).
    ///
    /// # Errors
    /// None; the `Result` keeps the setter shape.
    pub fn set_minor_radius(&mut self, value: f64) -> Result<(), GeomError> {
        self.minor_radius = value;
        Ok(())
    }

    /// `(origin, axis, majorRadius, minorRadius)`.
    #[inline]
    #[must_use]
    pub fn get_data(&self) -> (Point3, Vector3, f64, f64) {
        (
            self.frame.origin,
            self.frame.z,
            self.major_radius,
            self.minor_radius,
        )
    }

    /// Replaces the whole definition.
    ///
    /// # Errors
    /// `argument majorRadius is invalid` for a major radius of 0 or below (NaN passes);
    /// `argument minorRadius is invalid` for a negative or NaN minor radius (0 passes);
    /// unchanged on error.
    pub fn set(
        &mut self,
        origin: Point3,
        axis: Vector3,
        major_radius: f64,
        minor_radius: f64,
    ) -> Result<(), GeomError> {
        if major_radius <= 0.0 {
            return invalid("argument majorRadius is invalid");
        }
        if minor_radius < 0.0 || minor_radius.is_nan() {
            return invalid("argument minorRadius is invalid");
        }
        *self = Self::build(origin, axis, major_radius, minor_radius);
        Ok(())
    }

    /// Applies a similarity transform (the frame is carried along, radii scale). Any other
    /// matrix leaves the torus unchanged; the call always succeeds.
    ///
    /// # Errors
    /// None; the `Result` keeps the transform shape.
    pub fn transform_by(&mut self, matrix: &Matrix4) -> Result<(), GeomError> {
        if let Some(s) = similarity4(matrix) {
            self.frame = self.frame.transformed(matrix, s);
            self.major_radius *= s.scale;
            self.minor_radius *= s.scale;
        }
        Ok(())
    }

    /// Distance from `point` to the torus.
    #[must_use]
    pub fn distance_to(&self, point: Point3) -> f64 {
        let l = self.frame.local_point(point);
        let rho = l.x.hypot(l.y);
        let d1 = ((rho - self.major_radius).hypot(l.z) - self.minor_radius).abs();
        let d2 = ((rho + self.major_radius).hypot(l.z) - self.minor_radius).abs();
        d1.min(d2)
    }

    #[inline]
    pub(crate) fn frame(&self) -> &Frame {
        &self.frame
    }
}

impl SurfaceEvaluator for Torus {
    #[inline]
    fn u_range(&self) -> Interval {
        angle_range()
    }

    #[inline]
    fn v_range(&self) -> Interval {
        angle_range()
    }

    #[inline]
    fn period_u(&self) -> Option<f64> {
        Some(TAU)
    }

    #[inline]
    fn period_v(&self) -> Option<f64> {
        Some(TAU)
    }

    /// See [`closed_by_ends`](crate::surface::closed_by_ends).
    fn is_closed_in_u(&self) -> bool {
        crate::surface::closed_by_ends(self, true)
    }

    fn is_closed_in_v(&self) -> bool {
        crate::surface::closed_by_ends(self, false)
    }

    /// The tube angles where the whole circle around the axis collapses onto the axis: none
    /// for a ring torus, `±π` for a horn torus (`R = r` within the point tolerance), and the
    /// two solutions of `cos u = −R/r` for a spindle torus.
    fn singularities_u(&self) -> Singularities {
        let (big, r) = (self.major_radius, self.minor_radius);
        if r - big < -cw_math::Tolerance::GLOBAL.equal_point {
            Singularities::NONE
        } else if (r - big).abs() <= cw_math::Tolerance::GLOBAL.equal_point {
            Singularities::new(&[-std::f64::consts::PI, std::f64::consts::PI])
        } else {
            let a = (-big / r).acos();
            Singularities::new(&[-a, a])
        }
    }

    fn evaluate(&self, uv: Point2, order: usize) -> Result<SurfaceDerivatives, EvalError> {
        let f = &self.frame;
        let (big, r) = (self.major_radius, self.minor_radius);
        let (su, cu) = uv.x.sin_cos();
        let (e, ep) = radial(f, uv.y);
        let rho = big + r * cu;
        let mut d = SurfaceDerivatives::at(f.origin + e * rho + f.z * (r * su));
        if order >= 1 {
            d.du = f.z * (r * cu) - e * (r * su);
            d.dv = ep * rho;
            if order >= 2 {
                d.duu = -(e * (r * cu) + f.z * (r * su));
                d.duv = -ep * (r * su);
                d.dvv = -e * rho;
                if order >= 3 {
                    d.duuu = e * (r * su) - f.z * (r * cu);
                    d.duuv = -ep * (r * cu);
                    d.duvv = e * (r * su);
                    d.dvvv = -ep * rho;
                }
            }
        }
        Ok(d)
    }

    /// Parameters of the closest point: `v` from the meridian of the point (or the opposite
    /// meridian when the tube on that side is nearer, as inside a spindle torus), `u` the
    /// angle around the nearer tube circle.
    fn parameter_at_point(&self, point: Point3) -> Result<Point2, EvalError> {
        let l = self.frame.local_point(point);
        if !(l.x.is_finite() && l.y.is_finite() && l.z.is_finite()) {
            return Err(EvalError::NonFinite);
        }
        let rho = l.x.hypot(l.y);
        let v0 = if rho == 0.0 { 0.0 } else { l.y.atan2(l.x) };
        let big = self.major_radius;
        let r = self.minor_radius;
        let d1 = ((rho - big).hypot(l.z) - r).abs();
        let d2 = ((rho + big).hypot(l.z) - r).abs();
        let (u, v) = if d2 < d1 {
            (l.z.atan2(-rho - big), v0 + std::f64::consts::PI)
        } else {
            (l.z.atan2(rho - big), v0)
        };
        Ok(Point2::new(wrap(u), wrap(v)))
    }

    /// The unit radial direction from the tube's centre circle, `cos u·(cos v·X + sin v·Y) +
    /// sin u·Z`, at any parameter and never an error (also where the tube meets the axis).
    fn normal_at_parameter(&self, uv: Point2) -> Result<Vector3, EvalError> {
        let (e, _) = radial(&self.frame, uv.y);
        let (su, cu) = uv.x.sin_cos();
        Ok(e * cu + self.frame.z * su)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::{FRAC_PI_2, PI};

    fn close(a: Point3, b: Point3) -> bool {
        a.distance_to(b) < 1e-12
    }

    #[test]
    fn sphere() {
        let s = Sphere::create(Point3::new(1.0, 0.0, 0.0), 2.0).unwrap();
        assert_eq!(
            s.point_at(Point2::new(0.0, 0.0)).unwrap(),
            Point3::new(3.0, 0.0, 0.0)
        );
        assert!(close(
            s.point_at(Point2::new(0.0, FRAC_PI_2)).unwrap(),
            Point3::new(1.0, 2.0, 0.0)
        ));
        assert!(close(
            s.point_at(Point2::new(FRAC_PI_2, 0.0)).unwrap(),
            Point3::new(1.0, 0.0, 2.0)
        ));
        let n = s.normal_at_parameter(Point2::new(FRAC_PI_2, 0.0)).unwrap();
        assert!((n - Vector3::Z).length() < 1e-15);
        // Outward: the opposite of du × dv.
        let n = s.normal_at_parameter(Point2::new(0.3, 1.0)).unwrap();
        let d = s.evaluate(Point2::new(0.3, 1.0), 1).unwrap();
        assert!((n + d.du.cross(d.dv).normalized()).length() < 1e-15);
        let uv = s.parameter_at_point(Point3::new(1.0, -5.0, 5.0)).unwrap();
        assert!((uv.x - PI / 4.0).abs() < 1e-15 && (uv.y + FRAC_PI_2).abs() < 1e-15);
        // The geometry curvature formula (not the textbook principal curvatures): at
        // latitude 0.4, longitude 0.3 the larger candidate is cos²(0.4)/2, reported as both
        // outputs, with the radial direction.
        let k = s.curvature(Point2::new(0.4, 0.3)).unwrap();
        assert!((k.max_curvature - 0.424_176_677_336_791_3).abs() < 1e-12);
        assert!((k.min_curvature - 0.424_176_677_336_791_3).abs() < 1e-12);
        let radial = Vector3::new(
            0.879_923_176_281_257_2,
            0.272_192_135_295_431_46,
            0.389_418_342_308_650_6,
        );
        assert!((k.max_tangent - radial).length() < 1e-12);
        assert_eq!(s.singularities_u().as_slice(), &[-FRAC_PI_2, FRAC_PI_2]);
        assert!(!s.is_closed_in_u() && s.is_closed_in_v());
        assert!(Sphere::create(Point3::ORIGIN, 0.0).is_ok());
        assert_eq!(
            Sphere::create(Point3::ORIGIN, -1.0).unwrap_err().code() as i32,
            2
        );
        let mut t = s;
        assert_eq!(
            t.set(Point3::ORIGIN, f64::NAN).unwrap_err(),
            GeomError::InvalidArgument("argument radius is invalid")
        );
        assert_eq!(t, s);
        t.set_radius(-2.0).unwrap();
        assert_eq!(t.radius(), 2.0);
        assert!(s.area().is_err());
    }

    #[test]
    fn torus() {
        let t = Torus::create(Point3::ORIGIN, Vector3::Z, 3.0, 1.0).unwrap();
        assert_eq!(t.reference_direction(), -Vector3::X);
        assert!(close(
            t.point_at(Point2::new(0.0, 0.0)).unwrap(),
            Point3::new(-4.0, 0.0, 0.0)
        ));
        assert!(close(
            t.point_at(Point2::new(FRAC_PI_2, 0.0)).unwrap(),
            Point3::new(-3.0, 0.0, 1.0)
        ));
        assert!(close(
            t.point_at(Point2::new(PI, 0.0)).unwrap(),
            Point3::new(-2.0, 0.0, 0.0)
        ));
        let n = t.normal_at_parameter(Point2::new(PI, 0.0)).unwrap();
        assert!((n - Vector3::X).length() < 1e-15);
        let uv = t.parameter_at_point(Point3::new(0.0, 3.0, 2.0)).unwrap();
        assert!((uv.x - FRAC_PI_2).abs() < 1e-15 && (uv.y + FRAC_PI_2).abs() < 1e-15);
        assert!((t.distance_to(Point3::new(0.0, 0.0, 0.0)) - 2.0).abs() < 1e-15);
        // The geometry curvature formula on the outer equator: the larger candidate, 4, is
        // reported as both outputs, with the direction (−1, 0, 0).
        let k = t.curvature(Point2::new(0.0, 0.0)).unwrap();
        assert_eq!((k.max_curvature, k.min_curvature), (4.0, 4.0));
        assert!((k.max_tangent + Vector3::X).length() < 1e-15);
        assert!(Torus::create(Point3::ORIGIN, Vector3::ZERO, 3.0, 1.0).is_ok());
        for (big, r) in [(0.0, 1.0), (1.0, 0.0), (1.0, f64::NAN)] {
            assert_eq!(
                Torus::create(Point3::ORIGIN, Vector3::Z, big, r)
                    .unwrap_err()
                    .code() as i32,
                2
            );
        }
        assert!(Torus::create(Point3::ORIGIN, Vector3::Z, f64::NAN, 1.0).is_ok());
        assert!(Torus::create(Point3::ORIGIN, Vector3::Z, 3.0, f64::INFINITY).is_ok());
        let mut s = t;
        assert_eq!(
            s.set(Point3::ORIGIN, Vector3::Z, 0.0, 1.0).unwrap_err(),
            GeomError::InvalidArgument("argument majorRadius is invalid")
        );
        assert_eq!(
            s.set(Point3::ORIGIN, Vector3::Z, 1.0, -1.0).unwrap_err(),
            GeomError::InvalidArgument("argument minorRadius is invalid")
        );
        assert_eq!(s, t);
        s.set(Point3::ORIGIN, Vector3::Z, 1.0, 0.0).unwrap();
        assert!(t.is_closed_in_u() && t.is_closed_in_v());
        // Spindle torus: inside both tubes near the axis the opposite tube can be nearer.
        let s = Torus::create(Point3::ORIGIN, Vector3::Z, 1.0, 2.0).unwrap();
        let p = Point3::new(0.5, 0.0, 0.0);
        let uv = s.parameter_at_point(p).unwrap();
        let q = s.point_at(uv).unwrap();
        assert!((q.distance_to(p) - s.distance_to(p)).abs() < 1e-14);
        let a = (-0.5f64).acos();
        assert_eq!(s.singularities_u().as_slice(), &[-a, a]);
    }
}
