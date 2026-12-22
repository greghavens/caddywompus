//! Sphere and torus.

use std::f64::consts::{PI, TAU};

use cw_math::eval::{EvalError, Singularities, SurfaceDerivatives, SurfaceEvaluator};
use cw_math::{Interval, Matrix4, Point2, Point3, Vector3};

use crate::conventions::{
    SPHERE_AXIS, SPHERE_LATITUDE_RANGE, TORUS_ALLOWS_SPINDLE, curve_radius_is_valid,
};
use crate::error::{GeomError, invalid};
use crate::surface::frame::{Frame, angle_range, radial, wrap};
use crate::types::SurfaceType;
use crate::util::{finite_p3, finite_point3, scaled_length, similarity4, unit3};

/// A sphere (Fusion's `Sphere`).
///
/// `S(u, v) = origin + r·cos v·(cos u·X + sin u·Y) + r·sin v·Z` with `(X, Y, Z)` the world
/// axes (see [`SPHERE_AXIS`](crate::conventions::SPHERE_AXIS)): `u` is the longitude in
/// `[0, 2π]` (periodic, seam along `X`), `v` the latitude in `[−π/2, π/2]` with the poles as
/// singular values. The normal points outward.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Sphere {
    frame: Frame,
    radius: f64,
}

impl Sphere {
    /// Creates the sphere.
    ///
    /// # Errors
    /// `argument origin is invalid` for a non-finite origin; `argument radius is invalid` for a
    /// radius that is not finite and strictly positive.
    pub fn create(origin: Point3, radius: f64) -> Result<Self, GeomError> {
        if !finite_p3(origin) {
            return invalid("argument origin is invalid");
        }
        if !curve_radius_is_valid(radius) {
            return invalid("argument radius is invalid");
        }
        Ok(Self {
            frame: Frame::from_axis(origin, SPHERE_AXIS),
            radius,
        })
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

    /// Replaces the centre.
    ///
    /// # Errors
    /// `argument value is invalid` for a non-finite point.
    pub fn set_origin(&mut self, value: Point3) -> Result<(), GeomError> {
        if !finite_p3(value) {
            return invalid("argument value is invalid");
        }
        self.frame.origin = value;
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
    /// `argument value is invalid` for a radius that is not finite and strictly positive.
    pub fn set_radius(&mut self, value: f64) -> Result<(), GeomError> {
        if !curve_radius_is_valid(value) {
            return invalid("argument value is invalid");
        }
        self.radius = value;
        Ok(())
    }

    /// `(origin, radius)`.
    #[inline]
    #[must_use]
    pub fn get_data(&self) -> (Point3, f64) {
        (self.frame.origin, self.radius)
    }

    /// Replaces the whole definition (same rules as [`create`](Self::create)); the
    /// parameterisation axes return to the world axes.
    ///
    /// # Errors
    /// As [`create`](Self::create); unchanged on error.
    pub fn set(&mut self, origin: Point3, radius: f64) -> Result<(), GeomError> {
        *self = Self::create(origin, radius)?;
        Ok(())
    }

    /// Applies a similarity transform (the parameterisation axes are carried along).
    ///
    /// # Errors
    /// `argument matrix is invalid` for a non-affine matrix, a non-uniform scale or a shear, or
    /// one whose result is not finite; unchanged on error.
    pub fn transform_by(&mut self, matrix: &Matrix4) -> Result<(), GeomError> {
        let s = similarity4(matrix)?;
        let frame = self.frame.transformed(matrix, s);
        finite_point3(frame.origin)?;
        let radius = scaled_length(self.radius, s.scale)?;
        self.frame = frame;
        self.radius = radius;
        Ok(())
    }

    /// Distance from `point` to the sphere.
    #[inline]
    #[must_use]
    pub fn distance_to(&self, point: Point3) -> f64 {
        (point.distance_to(self.frame.origin) - self.radius).abs()
    }

    #[inline]
    fn v_interval() -> Interval {
        Interval::new(SPHERE_LATITUDE_RANGE.0, SPHERE_LATITUDE_RANGE.1)
    }
}

impl SurfaceEvaluator for Sphere {
    #[inline]
    fn u_range(&self) -> Interval {
        angle_range()
    }

    #[inline]
    fn v_range(&self) -> Interval {
        Self::v_interval()
    }

    #[inline]
    fn period_u(&self) -> Option<f64> {
        Some(TAU)
    }

    // Closedness as reported by the differential harness (v3 run): a sphere gives
    // `isClosedInU = false` and `isClosedInV = true`. Fixed here rather than derived from
    // periodicity — cw-geom parameterises the sphere with U as the (periodic) angle
    // (`period_u` is `Some(TAU)`, and the provided version would report closed in U), yet
    // the harness readback reports the sphere closed in V, not U. The closedness flags are
    // their own readback, not a claim about the evaluator's periods.
    #[inline]
    fn is_closed_in_u(&self) -> bool {
        false
    }

    #[inline]
    fn is_closed_in_v(&self) -> bool {
        true
    }

    fn singularities_v(&self) -> Singularities {
        Singularities::new(&[SPHERE_LATITUDE_RANGE.0, SPHERE_LATITUDE_RANGE.1])
    }

    fn evaluate(&self, uv: Point2, order: usize) -> Result<SurfaceDerivatives, EvalError> {
        let f = &self.frame;
        let r = self.radius;
        let (e, ep) = radial(f, uv.x);
        let (sv, cv) = uv.y.sin_cos();
        let mut d = SurfaceDerivatives::at(f.origin + e * (r * cv) + f.z * (r * sv));
        if order >= 1 {
            d.du = ep * (r * cv);
            d.dv = f.z * (r * cv) - e * (r * sv);
            if order >= 2 {
                d.duu = -e * (r * cv);
                d.duv = -ep * (r * sv);
                d.dvv = -(e * (r * cv) + f.z * (r * sv));
                if order >= 3 {
                    d.duuu = -ep * (r * cv);
                    d.duuv = e * (r * sv);
                    d.duvv = -ep * (r * cv);
                    d.dvvv = e * (r * sv) - f.z * (r * cv);
                }
            }
        }
        Ok(d)
    }

    /// Longitude in `[0, 2π)` (0 on the axis) and latitude of the direction from the centre
    /// (0, 0 at the centre itself).
    fn parameter_at_point(&self, point: Point3) -> Result<Point2, EvalError> {
        let l = self.frame.local_point(point);
        if !(l.x.is_finite() && l.y.is_finite() && l.z.is_finite()) {
            return Err(EvalError::NonFinite);
        }
        let rho = l.x.hypot(l.y);
        let u = if rho == 0.0 {
            0.0
        } else {
            wrap(l.y.atan2(l.x))
        };
        Ok(Point2::new(u, l.z.atan2(rho)))
    }

    /// The outward unit normal, also at the poles.
    fn normal_at_parameter(&self, uv: Point2) -> Result<Vector3, EvalError> {
        let (e, _) = radial(&self.frame, uv.x);
        let (sv, cv) = uv.y.sin_cos();
        Ok(e * cv + self.frame.z * sv)
    }

    /// Outward normal at a point (the direction from the centre).
    fn normal_at_point(&self, point: Point3) -> Result<Vector3, EvalError> {
        let d = point - self.frame.origin;
        d.try_normalized().ok_or(EvalError::Degenerate)
    }
}

/// A torus (Fusion's `Torus`).
///
/// `S(u, v) = origin + (R + r·cos v)·(cos u·X + sin u·Y) + r·sin v·Z`: `u` is the angle around
/// the axis and `v` the angle around the tube (0 on the outer equator), both in `[0, 2π]` and
/// periodic, with the seams along `X` and on the outer equator. The normal points out of the
/// tube everywhere (the unit direction from the tube's centre circle).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Torus {
    frame: Frame,
    major_radius: f64,
    minor_radius: f64,
}

fn check_torus_radii(major: f64, minor: f64) -> Result<(), GeomError> {
    if !(major.is_finite() && major > 0.0) {
        return Err(GeomError::InternalValidation(
            "majorRadius must be positive",
        ));
    }
    if !(minor.is_finite() && minor > 0.0) {
        return Err(GeomError::InternalValidation(
            "minorRadius must be positive",
        ));
    }
    if !TORUS_ALLOWS_SPINDLE && minor > major {
        return invalid("argument minorRadius is invalid");
    }
    Ok(())
}

impl Torus {
    /// Creates the torus.
    ///
    /// # Errors
    /// `argument origin is invalid` (non-finite), `argument axisVector is invalid` (zero-length or
    /// non-finite axis), and an internal validation error when a radius is not finite and
    /// strictly positive. A minor radius above the major radius is accepted (see
    /// [`TORUS_ALLOWS_SPINDLE`](crate::conventions::TORUS_ALLOWS_SPINDLE)).
    pub fn create(
        origin: Point3,
        axis: Vector3,
        major_radius: f64,
        minor_radius: f64,
    ) -> Result<Self, GeomError> {
        if !finite_p3(origin) {
            return invalid("argument origin is invalid");
        }
        let z = unit3(axis, "argument axisVector is invalid")?;
        check_torus_radii(major_radius, minor_radius)?;
        Ok(Self {
            frame: Frame::from_axis(origin, z),
            major_radius,
            minor_radius,
        })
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

    /// Replaces the centre.
    ///
    /// # Errors
    /// `argument value is invalid` for a non-finite point.
    pub fn set_origin(&mut self, value: Point3) -> Result<(), GeomError> {
        if !finite_p3(value) {
            return invalid("argument value is invalid");
        }
        self.frame.origin = value;
        Ok(())
    }

    /// Unit axis.
    #[inline]
    #[must_use]
    pub fn axis(&self) -> Vector3 {
        self.frame.z
    }

    /// Replaces the axis; the reference direction is recomputed from it.
    ///
    /// # Errors
    /// `argument value is invalid` for a zero-length or non-finite vector.
    pub fn set_axis(&mut self, value: Vector3) -> Result<(), GeomError> {
        let z = unit3(value, "argument value is invalid")?;
        self.frame = Frame::from_axis(self.frame.origin, z);
        Ok(())
    }

    /// Unit direction of `u = 0`.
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

    /// Replaces the major radius.
    ///
    /// # Errors
    /// An internal validation error for a radius that is not finite and strictly positive.
    pub fn set_major_radius(&mut self, value: f64) -> Result<(), GeomError> {
        check_torus_radii(value, self.minor_radius)?;
        self.major_radius = value;
        Ok(())
    }

    /// Minor (tube) radius.
    #[inline]
    #[must_use]
    pub fn minor_radius(&self) -> f64 {
        self.minor_radius
    }

    /// Replaces the minor radius.
    ///
    /// # Errors
    /// An internal validation error for a radius that is not finite and strictly positive.
    pub fn set_minor_radius(&mut self, value: f64) -> Result<(), GeomError> {
        check_torus_radii(self.major_radius, value)?;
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

    /// Replaces the whole definition (same rules as [`create`](Self::create)).
    ///
    /// # Errors
    /// As [`create`](Self::create); unchanged on error.
    pub fn set(
        &mut self,
        origin: Point3,
        axis: Vector3,
        major_radius: f64,
        minor_radius: f64,
    ) -> Result<(), GeomError> {
        *self = Self::create(origin, axis, major_radius, minor_radius)?;
        Ok(())
    }

    /// Applies a similarity transform (the frame is carried along, radii scale).
    ///
    /// # Errors
    /// `argument matrix is invalid` for a non-affine matrix, a non-uniform scale or a shear, or
    /// one whose result is not finite; unchanged on error.
    pub fn transform_by(&mut self, matrix: &Matrix4) -> Result<(), GeomError> {
        let s = similarity4(matrix)?;
        let frame = self.frame.transformed(matrix, s);
        finite_point3(frame.origin)?;
        let major_radius = scaled_length(self.major_radius, s.scale)?;
        let minor_radius = scaled_length(self.minor_radius, s.scale)?;
        self.frame = frame;
        self.major_radius = major_radius;
        self.minor_radius = minor_radius;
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

    /// The tube angles where the whole circle around the axis collapses onto the axis: none
    /// for a ring torus, `π` for a horn torus (`R = r` within the point tolerance), and the two
    /// solutions of `cos v = −R/r` for a spindle torus.
    fn singularities_v(&self) -> Singularities {
        let (big, r) = (self.major_radius, self.minor_radius);
        if r - big < -cw_math::Tolerance::GLOBAL.equal_point {
            Singularities::NONE
        } else if (r - big).abs() <= cw_math::Tolerance::GLOBAL.equal_point {
            Singularities::new(&[PI])
        } else {
            let a = (-big / r).acos();
            Singularities::new(&[a, TAU - a])
        }
    }

    fn evaluate(&self, uv: Point2, order: usize) -> Result<SurfaceDerivatives, EvalError> {
        let f = &self.frame;
        let (big, r) = (self.major_radius, self.minor_radius);
        let (e, ep) = radial(f, uv.x);
        let (sv, cv) = uv.y.sin_cos();
        let rho = big + r * cv;
        let mut d = SurfaceDerivatives::at(f.origin + e * rho + f.z * (r * sv));
        if order >= 1 {
            d.du = ep * rho;
            d.dv = f.z * (r * cv) - e * (r * sv);
            if order >= 2 {
                d.duu = -e * rho;
                d.duv = -ep * (r * sv);
                d.dvv = -(e * (r * cv) + f.z * (r * sv));
                if order >= 3 {
                    d.duuu = -ep * rho;
                    d.duuv = e * (r * sv);
                    d.duvv = -ep * (r * cv);
                    d.dvvv = e * (r * sv) - f.z * (r * cv);
                }
            }
        }
        Ok(d)
    }

    /// Parameters of the closest point: `u` from the meridian of the point (or the opposite
    /// meridian when the tube on that side is nearer, as inside a spindle torus), `v` the
    /// angle around the nearer tube circle.
    fn parameter_at_point(&self, point: Point3) -> Result<Point2, EvalError> {
        let l = self.frame.local_point(point);
        if !(l.x.is_finite() && l.y.is_finite() && l.z.is_finite()) {
            return Err(EvalError::NonFinite);
        }
        let rho = l.x.hypot(l.y);
        let u0 = if rho == 0.0 { 0.0 } else { l.y.atan2(l.x) };
        let big = self.major_radius;
        let r = self.minor_radius;
        let d1 = ((rho - big).hypot(l.z) - r).abs();
        let d2 = ((rho + big).hypot(l.z) - r).abs();
        let (u, v) = if d2 < d1 {
            (u0 + PI, l.z.atan2(-rho - big))
        } else {
            (u0, l.z.atan2(rho - big))
        };
        Ok(Point2::new(wrap(u), wrap(v)))
    }

    /// The unit radial direction from the tube's centre circle, `cos v·(cos u·X + sin u·Y) +
    /// sin v·Z`, at any parameter and never an error (also where the tube meets the axis).
    fn normal_at_parameter(&self, uv: Point2) -> Result<Vector3, EvalError> {
        let (e, _) = radial(&self.frame, uv.x);
        let (sv, cv) = uv.y.sin_cos();
        Ok(e * cv + self.frame.z * sv)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::FRAC_PI_2;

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
            s.point_at(Point2::new(FRAC_PI_2, 0.0)).unwrap(),
            Point3::new(1.0, 2.0, 0.0)
        ));
        assert!(close(
            s.point_at(Point2::new(0.0, FRAC_PI_2)).unwrap(),
            Point3::new(1.0, 0.0, 2.0)
        ));
        let n = s.normal_at_parameter(Point2::new(0.0, FRAC_PI_2)).unwrap();
        assert!((n - Vector3::Z).length() < 1e-15);
        let n = s.normal_at_parameter(Point2::new(1.0, 0.3)).unwrap();
        let d = s.evaluate(Point2::new(1.0, 0.3), 1).unwrap();
        assert!((n - d.du.cross(d.dv).normalized()).length() < 1e-15);
        let uv = s.parameter_at_point(Point3::new(1.0, -5.0, 5.0)).unwrap();
        assert!((uv.x - 1.5 * PI).abs() < 1e-15 && (uv.y - PI / 4.0).abs() < 1e-15);
        // The geometry curvature formula (not the textbook principal curvatures): on a sphere
        // of radius 2 at (0.3, 0.4) both outputs are 0.5893770529054876, with the tangent along
        // the u direction.
        let k = s.curvature(Point2::new(0.3, 0.4)).unwrap();
        assert!((k.max_curvature - 0.589_377_052_905_487_6).abs() < 1e-12);
        assert!((k.min_curvature - 0.589_377_052_905_487_6).abs() < 1e-12);
        assert!(
            (k.max_tangent - Vector3::new(0.955_336_489_125_606, 0.295_520_206_661_339_5, 0.0))
                .length()
                < 1e-12
        );
        assert_eq!(s.singularities_v().as_slice(), &[-FRAC_PI_2, FRAC_PI_2]);
        assert_eq!(
            Sphere::create(Point3::ORIGIN, 0.0).unwrap_err(),
            GeomError::InvalidArgument("argument radius is invalid")
        );
        assert!(s.area().is_err());
    }

    #[test]
    fn torus() {
        let t = Torus::create(Point3::ORIGIN, Vector3::Z, 3.0, 1.0).unwrap();
        assert_eq!(
            t.point_at(Point2::new(0.0, 0.0)).unwrap(),
            Point3::new(4.0, 0.0, 0.0)
        );
        assert!(close(
            t.point_at(Point2::new(0.0, PI)).unwrap(),
            Point3::new(2.0, 0.0, 0.0)
        ));
        assert!(close(
            t.point_at(Point2::new(FRAC_PI_2, FRAC_PI_2)).unwrap(),
            Point3::new(0.0, 3.0, 1.0)
        ));
        let n = t.normal_at_parameter(Point2::new(0.0, PI)).unwrap();
        assert!((n + Vector3::X).length() < 1e-15);
        let uv = t.parameter_at_point(Point3::new(0.0, -3.0, 2.0)).unwrap();
        assert!((uv.x - 1.5 * PI).abs() < 1e-15 && (uv.y - FRAC_PI_2).abs() < 1e-15);
        assert!((t.distance_to(Point3::new(0.0, 0.0, 0.0)) - 2.0).abs() < 1e-15);
        let k = t.curvature(Point2::new(0.0, 0.0)).unwrap();
        // The geometry curvature formula on the outer equator: (Su, Suu, Sv, Svv, Suv) =
        // (4Y, −4X, Z, −X, 0) with normal X give k1 = 0 < k2 = 1/16, so both outputs are
        // 1/16 with the tangent along Suu.
        assert_eq!((k.max_curvature, k.min_curvature), (0.0625, 0.0625));
        assert!((k.max_tangent - Vector3::X).length() < 1e-15);
        assert_eq!(
            Torus::create(Point3::ORIGIN, Vector3::ZERO, 3.0, 1.0).unwrap_err(),
            GeomError::InvalidArgument("argument axisVector is invalid")
        );
        assert_eq!(
            Torus::create(Point3::ORIGIN, Vector3::Z, 0.0, 1.0)
                .unwrap_err()
                .code() as i32,
            2
        );
        assert!(t.is_closed_in_u() && t.is_closed_in_v());
        // Spindle torus: inside both tubes near the axis the opposite tube can be nearer.
        let s = Torus::create(Point3::ORIGIN, Vector3::Z, 1.0, 2.0).unwrap();
        let p = Point3::new(0.5, 0.0, 0.0);
        let uv = s.parameter_at_point(p).unwrap();
        let q = s.point_at(uv).unwrap();
        assert!((q.distance_to(p) - s.distance_to(p)).abs() < 1e-14);
    }
}
