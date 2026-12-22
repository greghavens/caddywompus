//! Cylinders and cones, circular and elliptical.
//!
//! All four share one parameterisation, in the surface's frame `(X, Y, Z)` (`Z` the unit axis,
//! `X` the reference or major-axis direction, `Y = Z × X`):
//!
//! `S(u, v) = origin + ρa(v)·cos u·X + ρb(v)·sin u·Y + v·Z`, with `ρa(v) = a + ka·v` and
//! `ρb(v) = b + kb·v`.
//!
//! `u` is the angle around the axis in `[0, 2π]` (periodic, seam along `X`) and `v` the
//! signed distance along the axis from the origin. Cylinders have `ka = kb = 0` and are
//! unbounded in `v`. Cones have `ka = tan(halfAngle)` (and `kb = ka·b/a` for an elliptical
//! cone), so the major radius grows at the half-angle; they end at the apex `v = −a/ka`, which
//! bounds the `v` range on one side (see `UNCERTAIN.md`). The normal `∂S/∂u × ∂S/∂v` points
//! away from the axis.

use std::f64::consts::{FRAC_PI_2, PI};

use cw_math::eval::{EvalError, Singularities, SurfaceDerivatives, SurfaceEvaluator, check_uv};
use cw_math::{Interval, Matrix4, Point2, Point3, Tolerance, Vector3};

use crate::conic::ellipse_closest_angle;
use crate::conventions::{cone_half_angle_is_valid, cone_half_angle_reflect};
use crate::error::{GeomError, invalid};
use crate::surface::frame::{Frame, angle_range, refine_closest_uv, wrap};
use crate::types::SurfaceType;
use crate::util::{finite_p3, finite_point3, scaled_length, similarity4, unit3};

/// The shared shape of the four surfaces.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct RuledCore {
    pub frame: Frame,
    pub a: f64,
    pub b: f64,
    pub ka: f64,
    pub kb: f64,
}

impl RuledCore {
    /// `v` of the apex (`ρa = 0`), for a cone.
    #[inline]
    pub fn apex_v(&self) -> f64 {
        -self.a / self.ka
    }

    /// True for a cone.
    #[inline]
    pub fn is_cone(&self) -> bool {
        self.ka != 0.0
    }

    /// True when the cross-sections are circles.
    #[inline]
    pub fn is_circular(&self) -> bool {
        self.a == self.b && self.ka == self.kb
    }

    #[inline]
    pub fn v_range(&self) -> Interval {
        if !self.is_cone() {
            Interval::UNBOUNDED
        } else if self.ka > 0.0 {
            Interval::new(self.apex_v(), f64::INFINITY)
        } else {
            Interval::new(f64::NEG_INFINITY, self.apex_v())
        }
    }

    #[inline]
    pub fn evaluate(&self, uv: Point2, order: usize) -> Result<SurfaceDerivatives, EvalError> {
        // A non-finite slope (a NaN half-angle is accepted by cw-geom) makes the surface
        // unevaluable: every derived value would be non-finite, so fail instead of
        // returning NaN points inside `Ok`.
        if !self.ka.is_finite() || !self.kb.is_finite() {
            return Err(EvalError::NonFinite);
        }
        check_uv(
            angle_range(),
            self.v_range(),
            Some(std::f64::consts::TAU),
            None,
            uv,
        )?;
        let f = &self.frame;
        let (s, c) = uv.x.sin_cos();
        let v = uv.y;
        let ra = self.a + self.ka * v;
        let rb = self.b + self.kb * v;
        let radial = f.x * (ra * c) + f.y * (rb * s);
        let mut d = SurfaceDerivatives::at(f.origin + radial + f.z * v);
        if order >= 1 {
            d.du = f.y * (rb * c) - f.x * (ra * s);
            d.dv = f.x * (self.ka * c) + f.y * (self.kb * s) + f.z;
            if order >= 2 {
                d.duu = -radial;
                d.duv = f.y * (self.kb * c) - f.x * (self.ka * s);
                if order >= 3 {
                    d.duuu = -d.du;
                    d.duuv = -(f.x * (self.ka * c) + f.y * (self.kb * s));
                }
            }
        }
        Ok(d)
    }

    /// Parameters of the closest surface point.
    pub fn parameter_at_point<S: SurfaceEvaluator>(
        &self,
        s: &S,
        p: Point3,
    ) -> Result<Point2, EvalError> {
        let l = self.frame.local_point(p);
        if !(l.x.is_finite() && l.y.is_finite() && l.z.is_finite()) {
            return Err(EvalError::NonFinite);
        }
        if !self.ka.is_finite() || !self.kb.is_finite() {
            // As `evaluate`: a non-finite slope makes the surface unevaluable.
            return Err(EvalError::NonFinite);
        }
        if !self.is_cone() {
            let u = if self.a == self.b {
                if l.x == 0.0 && l.y == 0.0 {
                    0.0
                } else {
                    l.y.atan2(l.x)
                }
            } else {
                ellipse_closest_angle(self.a, self.b, l.x, l.y)
            };
            return Ok(Point2::new(wrap(u), l.z));
        }
        if self.is_circular() {
            return Ok(self.circular_cone_parameter(l));
        }
        // Elliptical cone: start from the scaled angle at the point's height, refine.
        let vr = self.v_range();
        let v0 = vr.clamp(l.z);
        let ra = self.a + self.ka * v0;
        let rb = self.b + self.kb * v0;
        let u0 = if ra > 0.0 && rb > 0.0 {
            (l.y / rb).atan2(l.x / ra)
        } else {
            l.y.atan2(l.x)
        };
        let mut best = Point2::new(wrap(u0), v0);
        let mut best_d = f64::INFINITY;
        for seed in [u0, u0 + PI] {
            let uv = refine_closest_uv(s, p, Point2::new(seed, v0));
            if let Ok(q) = self.evaluate(uv, 0) {
                let d = q.point.distance_squared_to(p);
                if d < best_d {
                    best_d = d;
                    best = Point2::new(wrap(uv.x), uv.y);
                }
            }
        }
        Ok(best)
    }

    /// Closed-form closest point on a circular cone, in the meridian plane of the point and the
    /// opposite meridian.
    fn circular_cone_parameter(&self, l: Vector3) -> Point2 {
        let rho = l.x.hypot(l.y);
        let u0 = if rho == 0.0 { 0.0 } else { l.y.atan2(l.x) };
        let va = self.apex_v();
        let norm = (1.0 + self.ka * self.ka).sqrt();
        let (er, ez) = (self.ka.abs() / norm, self.ka.signum() / norm);
        let on_ray = |r: f64| -> (f64, f64) {
            let (qr, qz) = (r, l.z - va);
            let lam = (qr * er + qz * ez).max(0.0);
            let d = (qr - lam * er).hypot(qz - lam * ez);
            (lam, d)
        };
        let (l1, d1) = on_ray(rho);
        let (l2, d2) = on_ray(-rho);
        let (u, lam) = if d2 < d1 { (u0 + PI, l2) } else { (u0, l1) };
        Point2::new(wrap(u), va + lam * ez)
    }

    /// Distance from `p` to the surface.
    pub fn distance<S: SurfaceEvaluator>(&self, s: &S, p: Point3) -> f64 {
        match self
            .parameter_at_point(s, p)
            .and_then(|uv| self.evaluate(uv, 0))
        {
            Ok(d) => d.point.distance_to(p),
            Err(_) => f64::INFINITY,
        }
    }

    /// The angles where the `u` derivative vanishes along the whole generator, for an
    /// elliptical cylinder with one zero radius (a strip, whose cross-sections are segments
    /// traversed back and forth): `0` and `π` when the second radius is zero, `π/2` and `3π/2`
    /// when the first is. None otherwise, also when both are zero (the whole surface is its
    /// axis, so there are no isolated singular values). Elliptical cones have positive radii.
    fn singularities_u(&self) -> Singularities {
        let flat_a = self.a == 0.0 && self.ka == 0.0;
        let flat_b = self.b == 0.0 && self.kb == 0.0;
        match (flat_a, flat_b) {
            (false, true) => Singularities::new(&[0.0, PI]),
            (true, false) => Singularities::new(&[FRAC_PI_2, 1.5 * PI]),
            _ => Singularities::NONE,
        }
    }

    fn singularities_v(&self) -> Singularities {
        if self.is_cone() {
            Singularities::new(&[self.apex_v()])
        } else {
            Singularities::NONE
        }
    }

    fn transformed(&self, m: &Matrix4) -> Result<Self, GeomError> {
        let s = similarity4(m)?;
        let frame = self.frame.transformed(m, s);
        finite_point3(frame.origin)?;
        Ok(Self {
            frame,
            a: scaled_length(self.a, s.scale)?,
            b: scaled_length(self.b, s.scale)?,
            ..*self
        })
    }
}

macro_rules! ruled_evaluator {
    ($T:ident) => {
        impl SurfaceEvaluator for $T {
            #[inline]
            fn u_range(&self) -> Interval {
                angle_range()
            }

            #[inline]
            fn v_range(&self) -> Interval {
                self.core.v_range()
            }

            #[inline]
            fn period_u(&self) -> Option<f64> {
                Some(std::f64::consts::TAU)
            }

            // Closedness as reported by the differential harness (v3 run): a ruled surface
            // gives `isClosedInU = false`, `isClosedInV = true`. These are reported
            // independently of this parameterisation's periodicity (`u` is the angle, which is
            // periodic), so they are fixed here rather than derived from `period_u`/`period_v`.
            #[inline]
            fn is_closed_in_u(&self) -> bool {
                false
            }

            #[inline]
            fn is_closed_in_v(&self) -> bool {
                true
            }

            #[inline]
            fn singularities_u(&self) -> Singularities {
                self.core.singularities_u()
            }

            #[inline]
            fn singularities_v(&self) -> Singularities {
                self.core.singularities_v()
            }

            #[inline]
            fn evaluate(&self, uv: Point2, order: usize) -> Result<SurfaceDerivatives, EvalError> {
                self.core.evaluate(uv, order)
            }

            /// Parameters of the closest surface point (`u` in `[0, 2π)`).
            fn parameter_at_point(&self, point: Point3) -> Result<Point2, EvalError> {
                self.core.parameter_at_point(self, point)
            }
        }

        impl $T {
            /// Origin (on the axis; for a cone the centre of the circle of the given radius).
            #[inline]
            #[must_use]
            pub fn origin(&self) -> Point3 {
                self.core.frame.origin
            }

            /// Replaces the origin.
            ///
            /// # Errors
            /// `invalid argument for value` for a non-finite point.
            pub fn set_origin(&mut self, value: Point3) -> Result<(), GeomError> {
                if !finite_p3(value) {
                    return invalid("invalid argument for value");
                }
                self.core.frame.origin = value;
                Ok(())
            }

            /// Unit axis.
            #[inline]
            #[must_use]
            pub fn axis(&self) -> Vector3 {
                self.core.frame.z
            }

            /// Unit direction of parameter `u = 0` (the reference or major-axis direction).
            #[inline]
            #[must_use]
            pub fn reference_direction(&self) -> Vector3 {
                self.core.frame.x
            }

            /// Applies a similarity transform (the frame is carried along, radii scale).
            ///
            /// # Errors
            /// `invalid argument for matrix` for a non-affine matrix, a non-uniform scale or a
            /// shear, or one whose result is not finite; unchanged on error.
            pub fn transform_by(&mut self, matrix: &Matrix4) -> Result<(), GeomError> {
                self.core = self.core.transformed(matrix)?;
                Ok(())
            }

            /// Distance from `point` to the surface.
            #[must_use]
            pub fn distance_to(&self, point: Point3) -> f64 {
                self.core.distance(self, point)
            }

            #[inline]
            pub(crate) fn core(&self) -> &RuledCore {
                &self.core
            }
        }
    };
}

/// Validates an axis and a perpendicular major axis; returns both unit vectors.
fn axes(
    axis: Vector3,
    major: Vector3,
    axis_message: &'static str,
    major_message: &'static str,
) -> Result<(Vector3, Vector3), GeomError> {
    let z = unit3(axis, axis_message)?;
    let x = unit3(major, major_message)?;
    if !z.is_perpendicular_to_with(x, Tolerance::GLOBAL) {
        return invalid(major_message);
    }
    Ok((z, x))
}

/// A circular cylinder (Fusion's `Cylinder`), unbounded along its axis.
///
/// `S(u, v) = origin + r·(cos u·X + sin u·Y) + v·Z` with `Z` the unit axis and `X` the
/// arbitrary perpendicular derived from it (see
/// [`surface_reference_direction`](crate::conventions::surface_reference_direction)); the
/// constructors and `set_axis` normalise the axis first, so a scaled oblique axis selects
/// the perpendicular of its unit direction, not of the raw argument.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Cylinder {
    core: RuledCore,
}

ruled_evaluator!(Cylinder);

/// Message condition of the cylinder radius assertion.
const CYLINDER_RADIUS: &str = "radius must be >= 0";

impl Cylinder {
    /// Creates the cylinder.
    ///
    /// # Errors
    /// `invalid argument for origin` (non-finite), `invalid argument for axis` (zero-length or
    /// non-finite), and an internal validation error for a negative or non-finite radius (a
    /// radius of 0 is accepted).
    pub fn create(origin: Point3, axis: Vector3, radius: f64) -> Result<Self, GeomError> {
        if !finite_p3(origin) {
            return invalid("invalid argument for origin");
        }
        let z = unit3(axis, "invalid argument for axis")?;
        if !(radius.is_finite() && radius >= 0.0) {
            return Err(GeomError::InternalValidation(CYLINDER_RADIUS));
        }
        Ok(Self {
            core: RuledCore {
                frame: Frame::from_axis(origin, z),
                a: radius,
                b: radius,
                ka: 0.0,
                kb: 0.0,
            },
        })
    }

    /// The surface type.
    #[inline]
    #[must_use]
    pub fn surface_type(&self) -> SurfaceType {
        SurfaceType::Cylinder
    }

    /// Replaces the axis; the reference direction is recomputed from it.
    ///
    /// # Errors
    /// `invalid argument for value` for a zero-length or non-finite vector.
    pub fn set_axis(&mut self, value: Vector3) -> Result<(), GeomError> {
        let z = unit3(value, "invalid argument for value")?;
        self.core.frame = Frame::from_axis(self.core.frame.origin, z);
        Ok(())
    }

    /// Radius.
    #[inline]
    #[must_use]
    pub fn radius(&self) -> f64 {
        self.core.a
    }

    /// Replaces the radius.
    ///
    /// # Errors
    /// An internal validation error for a negative or non-finite radius.
    pub fn set_radius(&mut self, value: f64) -> Result<(), GeomError> {
        if !(value.is_finite() && value >= 0.0) {
            return Err(GeomError::InternalValidation(CYLINDER_RADIUS));
        }
        self.core.a = value;
        self.core.b = value;
        Ok(())
    }

    /// `(origin, axis, radius)`.
    #[inline]
    #[must_use]
    pub fn get_data(&self) -> (Point3, Vector3, f64) {
        (self.origin(), self.axis(), self.radius())
    }

    /// Replaces the whole definition (same rules as [`create`](Self::create)).
    ///
    /// # Errors
    /// As [`create`](Self::create); unchanged on error.
    pub fn set(&mut self, origin: Point3, axis: Vector3, radius: f64) -> Result<(), GeomError> {
        *self = Self::create(origin, axis, radius)?;
        Ok(())
    }
}

/// A circular cone (Fusion's `Cone`), bounded by its apex on one side.
///
/// `origin` is the centre of the circle of radius `radius`; the radius changes by
/// `tan(halfAngle)` per unit along the axis (a positive half-angle widens along the axis, a
/// negative one narrows). `S(u, v) = origin + (r + v·tan h)·(cos u·X + sin u·Y) + v·Z`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Cone {
    core: RuledCore,
    half_angle: f64,
}

ruled_evaluator!(Cone);

impl Cone {
    /// Creates the cone.
    ///
    /// # Errors
    /// `invalid argument for origin`, `invalid argument for axis` (zero-length or non-finite),
    /// `invalid argument for radius` (negative or non-finite; 0 puts the apex at the origin),
    /// `invalid argument for halfAngle` (see
    /// [`cone_half_angle_is_valid`](crate::conventions::cone_half_angle_is_valid): the check
    /// accepts every value, so a non-finite half-angle — NaN included — is accepted and
    /// leaves the cone unevaluable, UNCERTAIN item 6).
    pub fn create(
        origin: Point3,
        axis: Vector3,
        radius: f64,
        half_angle: f64,
    ) -> Result<Self, GeomError> {
        if !finite_p3(origin) {
            return invalid("invalid argument for origin");
        }
        let z = unit3(axis, "invalid argument for axis")?;
        if !(radius.is_finite() && radius >= 0.0) {
            return invalid("invalid argument for radius");
        }
        if !cone_half_angle_is_valid(half_angle) {
            return invalid("invalid argument for halfAngle");
        }
        // cw-geom's factory stores the half-angle normalised to `[−π/2, π/2]` and derives the
        // slope from the normalised angle; the recorded factory readback: `2` reads back `π−2`.
        let h = cone_half_angle_reflect(half_angle);
        let k = h.tan();
        Ok(Self {
            core: RuledCore {
                frame: Frame::from_axis(origin, z),
                a: radius,
                b: radius,
                ka: k,
                kb: k,
            },
            half_angle: h,
        })
    }

    /// The surface type.
    #[inline]
    #[must_use]
    pub fn surface_type(&self) -> SurfaceType {
        SurfaceType::Cone
    }

    /// Replaces the axis; the reference direction is recomputed from it.
    ///
    /// # Errors
    /// `invalid argument for value` for a zero-length or non-finite vector.
    pub fn set_axis(&mut self, value: Vector3) -> Result<(), GeomError> {
        let z = unit3(value, "invalid argument for value")?;
        self.core.frame = Frame::from_axis(self.core.frame.origin, z);
        Ok(())
    }

    /// Radius at the origin.
    #[inline]
    #[must_use]
    pub fn radius(&self) -> f64 {
        self.core.a
    }

    /// Replaces the radius.
    ///
    /// # Errors
    /// `invalid argument for value` for a negative or non-finite radius.
    pub fn set_radius(&mut self, value: f64) -> Result<(), GeomError> {
        if !(value.is_finite() && value >= 0.0) {
            return invalid("invalid argument for value");
        }
        self.core.a = value;
        self.core.b = value;
        Ok(())
    }

    /// Half-angle in radians (signed).
    #[inline]
    #[must_use]
    pub fn half_angle(&self) -> f64 {
        self.half_angle
    }

    /// Replaces the half-angle.
    ///
    /// # Errors
    /// `invalid argument for value` for an invalid half-angle — but no half-angle is invalid
    /// ([`cone_half_angle_is_valid`](crate::conventions::cone_half_angle_is_valid) accepts
    /// every value, NaN included), so this setter never fails on its argument and a NaN
    /// half-angle is accepted, leaving the cone unevaluable (UNCERTAIN item 6).
    pub fn set_half_angle(&mut self, value: f64) -> Result<(), GeomError> {
        if !cone_half_angle_is_valid(value) {
            return invalid("invalid argument for value");
        }
        // cw-geom's setter takes the absolute value of the argument first and then normalises
        // like the factory; the recorded readback for the circular cone: assigning `−1` reads
        // back `+1`.
        let h = cone_half_angle_reflect(value.abs());
        self.half_angle = h;
        self.core.ka = h.tan();
        self.core.kb = self.core.ka;
        Ok(())
    }

    /// The apex point.
    #[inline]
    #[must_use]
    pub fn apex(&self) -> Point3 {
        self.origin() + self.axis() * self.core.apex_v()
    }

    /// `(origin, axis, radius, halfAngle)`.
    #[inline]
    #[must_use]
    pub fn get_data(&self) -> (Point3, Vector3, f64, f64) {
        (self.origin(), self.axis(), self.radius(), self.half_angle)
    }

    /// Replaces the whole definition (same rules as [`create`](Self::create)).
    ///
    /// # Errors
    /// As [`create`](Self::create); unchanged on error.
    pub fn set(
        &mut self,
        origin: Point3,
        axis: Vector3,
        radius: f64,
        half_angle: f64,
    ) -> Result<(), GeomError> {
        *self = Self::create(origin, axis, radius, half_angle)?;
        Ok(())
    }
}

/// An elliptical cylinder (Fusion's `EllipticalCylinder`), unbounded along its axis.
///
/// `S(u, v) = origin + a·cos u·M + b·sin u·(Z × M) + v·Z` with `M` the unit major axis.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct EllipticalCylinder {
    core: RuledCore,
}

ruled_evaluator!(EllipticalCylinder);

fn check_nonnegative_radii(major: f64, minor: f64) -> Result<(), GeomError> {
    if !(major.is_finite() && major >= 0.0) {
        return Err(GeomError::InternalValidation("majorRadius >= 0"));
    }
    if !(minor.is_finite() && minor >= 0.0) {
        return Err(GeomError::InternalValidation("minorRadius >= 0"));
    }
    Ok(())
}

impl EllipticalCylinder {
    /// Creates the elliptical cylinder.
    ///
    /// # Errors
    /// `invalid argument for origin`, `invalid argument for axis`, `invalid argument for majorAxis`
    /// (zero-length, non-finite or not perpendicular to the axis under the global tolerance),
    /// and an internal validation error for a negative or non-finite radius.
    pub fn create(
        origin: Point3,
        axis: Vector3,
        major_axis: Vector3,
        major_radius: f64,
        minor_radius: f64,
    ) -> Result<Self, GeomError> {
        if !finite_p3(origin) {
            return invalid("invalid argument for origin");
        }
        let (z, x) = axes(
            axis,
            major_axis,
            "invalid argument for axis",
            "invalid argument for majorAxis",
        )?;
        check_nonnegative_radii(major_radius, minor_radius)?;
        Ok(Self {
            core: RuledCore {
                frame: Frame::from_axes(origin, z, x),
                a: major_radius,
                b: minor_radius,
                ka: 0.0,
                kb: 0.0,
            },
        })
    }

    /// The surface type.
    #[inline]
    #[must_use]
    pub fn surface_type(&self) -> SurfaceType {
        SurfaceType::EllipticalCylinder
    }

    /// Replaces the axis; it must be perpendicular to the major axis.
    ///
    /// # Errors
    /// `invalid argument for value` for a zero-length, non-finite or non-perpendicular vector.
    pub fn set_axis(&mut self, value: Vector3) -> Result<(), GeomError> {
        let f = &self.core.frame;
        let (z, x) = axes(
            value,
            f.x,
            "invalid argument for value",
            "invalid argument for value",
        )?;
        self.core.frame = Frame::from_axes(f.origin, z, x);
        Ok(())
    }

    /// Unit major-axis direction.
    #[inline]
    #[must_use]
    pub fn major_axis(&self) -> Vector3 {
        self.core.frame.x
    }

    /// Replaces the major-axis direction; it must be perpendicular to the axis.
    ///
    /// # Errors
    /// `invalid argument for value` for a zero-length, non-finite or non-perpendicular vector.
    pub fn set_major_axis(&mut self, value: Vector3) -> Result<(), GeomError> {
        let f = &self.core.frame;
        let (z, x) = axes(
            f.z,
            value,
            "invalid argument for value",
            "invalid argument for value",
        )?;
        self.core.frame = Frame::from_axes(f.origin, z, x);
        Ok(())
    }

    /// Major radius.
    #[inline]
    #[must_use]
    pub fn major_radius(&self) -> f64 {
        self.core.a
    }

    /// Replaces the major radius.
    ///
    /// # Errors
    /// An internal validation error for a negative or non-finite radius.
    pub fn set_major_radius(&mut self, value: f64) -> Result<(), GeomError> {
        check_nonnegative_radii(value, self.core.b)?;
        self.core.a = value;
        Ok(())
    }

    /// Minor radius.
    #[inline]
    #[must_use]
    pub fn minor_radius(&self) -> f64 {
        self.core.b
    }

    /// Replaces the minor radius.
    ///
    /// # Errors
    /// An internal validation error for a negative or non-finite radius.
    pub fn set_minor_radius(&mut self, value: f64) -> Result<(), GeomError> {
        check_nonnegative_radii(self.core.a, value)?;
        self.core.b = value;
        Ok(())
    }

    /// `(origin, axis, majorAxis, majorRadius, minorRadius)`.
    #[inline]
    #[must_use]
    pub fn get_data(&self) -> (Point3, Vector3, Vector3, f64, f64) {
        (
            self.origin(),
            self.axis(),
            self.major_axis(),
            self.core.a,
            self.core.b,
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
        major_axis: Vector3,
        major_radius: f64,
        minor_radius: f64,
    ) -> Result<(), GeomError> {
        *self = Self::create(origin, axis, major_axis, major_radius, minor_radius)?;
        Ok(())
    }
}

/// An elliptical cone (Fusion's `EllipticalCone`), bounded by its apex on one side.
///
/// `origin` is the centre of the ellipse with radii `majorRadius` (along the major-axis
/// direction `M`) and `minorRadius`. The major radius changes by `tan(halfAngle)` per unit along
/// the axis and the minor radius in proportion, so every cross-section is a similar ellipse:
/// `S(u, v) = origin + s(v)·(a·cos u·M + b·sin u·(Z × M)) + v·Z`, `s(v) = 1 + v·tan(h)/a`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct EllipticalCone {
    core: RuledCore,
    half_angle: f64,
}

ruled_evaluator!(EllipticalCone);

fn check_cone_radii(major: f64, minor: f64) -> Result<(), GeomError> {
    if !(major.is_finite() && major > 0.0) {
        return invalid("invalid argument for majorRadius");
    }
    if !(minor.is_finite() && minor > 0.0) {
        return invalid("invalid argument for minorRadius");
    }
    Ok(())
}

impl EllipticalCone {
    /// Creates the elliptical cone.
    ///
    /// # Errors
    /// `invalid argument for origin`, `invalid argument for axis`,
    /// `invalid argument for majorAxisDirection` (zero-length, non-finite or not perpendicular
    /// to the axis), `invalid argument for majorRadius` / `invalid argument for minorRadius`
    /// (not finite and strictly positive), `invalid argument for halfAngle` (see
    /// [`cone_half_angle_is_valid`](crate::conventions::cone_half_angle_is_valid): the check
    /// accepts every value, so a non-finite half-angle — NaN included — is accepted and
    /// leaves the cone unevaluable, UNCERTAIN item 6).
    pub fn create(
        origin: Point3,
        axis: Vector3,
        major_axis_direction: Vector3,
        major_radius: f64,
        minor_radius: f64,
        half_angle: f64,
    ) -> Result<Self, GeomError> {
        if !finite_p3(origin) {
            return invalid("invalid argument for origin");
        }
        let (z, x) = axes(
            axis,
            major_axis_direction,
            "invalid argument for axis",
            "invalid argument for majorAxisDirection",
        )?;
        check_cone_radii(major_radius, minor_radius)?;
        if !cone_half_angle_is_valid(half_angle) {
            return invalid("invalid argument for halfAngle");
        }
        // As `Cone::create`: the normalised half-angle carries the slope.
        let h = cone_half_angle_reflect(half_angle);
        let k = h.tan();
        Ok(Self {
            core: RuledCore {
                frame: Frame::from_axes(origin, z, x),
                a: major_radius,
                b: minor_radius,
                ka: k,
                kb: k * minor_radius / major_radius,
            },
            half_angle: h,
        })
    }

    /// The surface type.
    #[inline]
    #[must_use]
    pub fn surface_type(&self) -> SurfaceType {
        SurfaceType::EllipticalCone
    }

    /// `(axis, majorAxisDirection)`, both unit.
    #[inline]
    #[must_use]
    pub fn get_axes(&self) -> (Vector3, Vector3) {
        (self.core.frame.z, self.core.frame.x)
    }

    /// Replaces both axes; they must be perpendicular.
    ///
    /// # Errors
    /// `invalid argument for axis` / `invalid argument for majorAxisDirection`; unchanged on error.
    pub fn set_axes(
        &mut self,
        axis: Vector3,
        major_axis_direction: Vector3,
    ) -> Result<(), GeomError> {
        let (z, x) = axes(
            axis,
            major_axis_direction,
            "invalid argument for axis",
            "invalid argument for majorAxisDirection",
        )?;
        self.core.frame = Frame::from_axes(self.core.frame.origin, z, x);
        Ok(())
    }

    /// Major radius at the origin.
    #[inline]
    #[must_use]
    pub fn major_radius(&self) -> f64 {
        self.core.a
    }

    /// Replaces the major radius (the minor radius is kept).
    ///
    /// # Errors
    /// `invalid argument for value` for a radius that is not finite and strictly positive.
    pub fn set_major_radius(&mut self, value: f64) -> Result<(), GeomError> {
        if check_cone_radii(value, self.core.b).is_err() {
            return invalid("invalid argument for value");
        }
        self.core.a = value;
        self.core.kb = self.core.ka * self.core.b / value;
        Ok(())
    }

    /// Minor radius at the origin.
    #[inline]
    #[must_use]
    pub fn minor_radius(&self) -> f64 {
        self.core.b
    }

    /// Replaces the minor radius.
    ///
    /// # Errors
    /// `invalid argument for value` for a radius that is not finite and strictly positive.
    pub fn set_minor_radius(&mut self, value: f64) -> Result<(), GeomError> {
        if check_cone_radii(self.core.a, value).is_err() {
            return invalid("invalid argument for value");
        }
        self.core.b = value;
        self.core.kb = self.core.ka * value / self.core.a;
        Ok(())
    }

    /// Half-angle in radians (signed, applies to the major radius).
    #[inline]
    #[must_use]
    pub fn half_angle(&self) -> f64 {
        self.half_angle
    }

    /// Replaces the half-angle.
    ///
    /// # Errors
    /// `invalid argument for value` for an invalid half-angle — but no half-angle is invalid
    /// ([`cone_half_angle_is_valid`](crate::conventions::cone_half_angle_is_valid) accepts
    /// every value, NaN included), so this setter never fails on its argument and a NaN
    /// half-angle is accepted, leaving the cone unevaluable (UNCERTAIN item 6).
    pub fn set_half_angle(&mut self, value: f64) -> Result<(), GeomError> {
        if !cone_half_angle_is_valid(value) {
            return invalid("invalid argument for value");
        }
        // As `Cone::set_half_angle`: cw-geom takes the absolute value first, then normalises
        // (the elliptical cone follows the same rule; no readback is recorded for this
        // setter — UNCERTAIN item 6).
        let h = cone_half_angle_reflect(value.abs());
        self.half_angle = h;
        self.core.ka = h.tan();
        self.core.kb = self.core.ka * self.core.b / self.core.a;
        Ok(())
    }

    /// The apex point.
    #[inline]
    #[must_use]
    pub fn apex(&self) -> Point3 {
        self.origin() + self.axis() * self.core.apex_v()
    }

    /// `(origin, axis, majorAxisDirection, majorRadius, minorRadius, halfAngle)`.
    #[inline]
    #[must_use]
    pub fn get_data(&self) -> (Point3, Vector3, Vector3, f64, f64, f64) {
        let (z, x) = self.get_axes();
        (
            self.origin(),
            z,
            x,
            self.core.a,
            self.core.b,
            self.half_angle,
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
        major_axis_direction: Vector3,
        major_radius: f64,
        minor_radius: f64,
        half_angle: f64,
    ) -> Result<(), GeomError> {
        *self = Self::create(
            origin,
            axis,
            major_axis_direction,
            major_radius,
            minor_radius,
            half_angle,
        )?;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::{FRAC_PI_2, FRAC_PI_4, TAU};

    fn close(a: Point3, b: Point3) -> bool {
        a.distance_to(b) < 1e-12
    }

    #[test]
    fn cylinder() {
        let c = Cylinder::create(Point3::ORIGIN, Vector3::Z * 3.0, 2.0).unwrap();
        assert_eq!(c.reference_direction(), Vector3::X);
        assert_eq!(
            c.point_at(Point2::new(0.0, 5.0)).unwrap(),
            Point3::new(2.0, 0.0, 5.0)
        );
        assert!(close(
            c.point_at(Point2::new(FRAC_PI_2, 0.0)).unwrap(),
            Point3::new(0.0, 2.0, 0.0)
        ));
        let n = c.normal_at_parameter(Point2::new(0.0, 1.0)).unwrap();
        assert!((n - Vector3::X).length() < 1e-15);
        let uv = c.parameter_at_point(Point3::new(0.0, -7.0, 1.5)).unwrap();
        assert!((uv.x - 1.5 * std::f64::consts::PI).abs() < 1e-15 && uv.y == 1.5);
        let r = c.parametric_range();
        assert_eq!((r.min.x, r.max.x, r.min.y, r.max.y), (0.0, TAU, 0.0, 0.0));
        // Differential harness (v3): a cylinder reports isClosedInU = false, isClosedInV = true.
        assert!(!c.is_closed_in_u() && c.is_closed_in_v());
        let k = c.curvature(Point2::new(0.3, 0.0)).unwrap();
        assert!((k.max_curvature - 0.5).abs() < 1e-15 && k.min_curvature.abs() < 1e-15);
        assert_eq!(
            Cylinder::create(Point3::ORIGIN, Vector3::ZERO, 1.0).unwrap_err(),
            GeomError::InvalidArgument("invalid argument for axis")
        );
        assert_eq!(
            Cylinder::create(Point3::ORIGIN, Vector3::Z, -1.0)
                .unwrap_err()
                .code() as i32,
            2
        );
        assert!(Cylinder::create(Point3::ORIGIN, Vector3::Z, 0.0).is_ok());
        assert!((c.distance_to(Point3::new(5.0, 0.0, 9.0)) - 3.0).abs() < 1e-15);
    }

    #[test]
    fn cone() {
        let c = Cone::create(Point3::ORIGIN, Vector3::Z, 1.0, FRAC_PI_4).unwrap();
        let apex = c.apex();
        assert!(close(apex, Point3::new(0.0, 0.0, -1.0)));
        assert!((c.v_range().start + 1.0).abs() < 1e-15);
        assert_eq!(c.v_range().end, f64::INFINITY);
        assert!(close(
            c.point_at(Point2::new(0.0, 1.0)).unwrap(),
            Point3::new(2.0, 0.0, 1.0)
        ));
        let n = c.normal_at_parameter(Point2::new(0.0, 0.0)).unwrap();
        let h = 0.5f64.sqrt();
        assert!((n - Vector3::new(h, 0.0, -h)).length() < 1e-15);
        // Narrowing cone: apex above.
        let d = Cone::create(Point3::ORIGIN, Vector3::Z, 1.0, -FRAC_PI_4).unwrap();
        assert!(close(d.apex(), Point3::new(0.0, 0.0, 1.0)));
        assert!((d.v_range().end - 1.0).abs() < 1e-15);
        assert_eq!(d.singularities_v().as_slice(), &[d.v_range().end]);
        // Closest point.
        let uv = c.parameter_at_point(Point3::new(3.0, 0.0, 0.0)).unwrap();
        let q = c.point_at(uv).unwrap();
        assert!((q.distance_to(Point3::new(3.0, 0.0, 0.0)) - 2.0 * h).abs() < 1e-14);
        // A point beyond the apex projects onto the apex.
        let uv = c.parameter_at_point(Point3::new(0.0, 0.0, -5.0)).unwrap();
        assert!((uv.y + 1.0).abs() < 1e-15);
        // cw-geom performs no half-angle validation: a zero half-angle (a cylinder) is
        // accepted (registry).
        assert!(Cone::create(Point3::ORIGIN, Vector3::Z, 1.0, 0.0).is_ok());
        assert_eq!(
            Cone::create(Point3::ORIGIN, Vector3::Z, -1.0, 0.1).unwrap_err(),
            GeomError::InvalidArgument("invalid argument for radius")
        );
        assert!(c.point_at(Point2::new(0.0, -2.0)).is_err());
    }

    #[test]
    fn elliptical() {
        let e =
            EllipticalCylinder::create(Point3::ORIGIN, Vector3::Z, Vector3::Y, 2.0, 1.0).unwrap();
        assert_eq!(
            e.point_at(Point2::new(0.0, 0.0)).unwrap(),
            Point3::new(0.0, 2.0, 0.0)
        );
        assert!(close(
            e.point_at(Point2::new(FRAC_PI_2, 1.0)).unwrap(),
            Point3::new(-1.0, 0.0, 1.0)
        ));
        let uv = e.parameter_at_point(Point3::new(0.0, 5.0, 2.0)).unwrap();
        assert_eq!(uv, Point2::new(0.0, 2.0));
        assert_eq!(
            EllipticalCylinder::create(Point3::ORIGIN, Vector3::Z, Vector3::Z, 2.0, 1.0)
                .unwrap_err(),
            GeomError::InvalidArgument("invalid argument for majorAxis")
        );
        let k = EllipticalCone::create(Point3::ORIGIN, Vector3::Z, Vector3::X, 2.0, 1.0, FRAC_PI_4)
            .unwrap();
        assert!(close(k.apex(), Point3::new(0.0, 0.0, -2.0)));
        assert!(close(
            k.point_at(Point2::new(FRAC_PI_2, 2.0)).unwrap(),
            Point3::new(0.0, 2.0, 2.0)
        ));
        let p = k.point_at(Point2::new(1.0, 0.5)).unwrap() + Vector3::new(0.0, 0.0, 0.0);
        let uv = k.parameter_at_point(p).unwrap();
        assert!((uv.x - 1.0).abs() < 1e-9 && (uv.y - 0.5).abs() < 1e-9);
        assert_eq!(
            EllipticalCone::create(Point3::ORIGIN, Vector3::Z, Vector3::X, 0.0, 1.0, 0.1)
                .unwrap_err(),
            GeomError::InvalidArgument("invalid argument for majorRadius")
        );
    }
}
