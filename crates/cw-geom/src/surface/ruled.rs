//! Cylinders and cones, circular and elliptical.
//!
//! All four share one shape, in the surface's frame `(X, Y, Z)` (`Z` the axis, `X` the
//! reference or major-axis direction, `Y = Z × X` as built): with major radius `a`, minor
//! radius `b` (`b = a` for the circular types) and the half-angle's cosine `c` and sine `s`
//! (`c = 1`, `s = 0` for cylinders),
//!
//! `S(u, v) = origin + (1 + u·s)·(a·cos v·X + b·sin v·Y) + u·a·c·Z`.
//!
//! `u` runs along the axis in units of the major radius and `v` is the angle around the axis
//! in `[−π, π]` (periodic, seam opposite `X`). Cylinders are unbounded in `u`; a circular cone
//! ends at its apex `u = −1/s` and is open on the other side; an elliptical cone spans
//! `[−1/|s|, 1/|s|]`. The normal is `c·radial − s·Z` on circular surfaces, so it points away
//! from the axis unless the cosine is negative (a half-angle beyond a right angle), when the
//! cone narrows along its axis and the normal points inward.
//!
//! The intersectors read the shape as radii varying with the height `z` along the axis:
//! `ρa(z) = a + ka·z` and `ρb(z) = b + kb·z` with `ka = s/c` and `kb = ka·b/a`.

use std::f64::consts::{FRAC_PI_2, PI, TAU};

use cw_math::eval::{
    EvalError, Singularities, SurfaceDerivatives, SurfaceEvaluator, surface_normal,
};
use cw_math::{Interval, Matrix4, Point2, Point3, Vector3};

use crate::conic::ellipse_closest_angle;
use crate::conventions::{
    circle_reference_direction, cone_angle_from_factory, cone_angle_from_setter, guarded_unit,
};
use crate::curve3d::circular::frame_from_axes;
use crate::error::{GeomError, invalid};
use crate::surface::frame::{Frame, angle_range, refine_closest_uv, wrap};
use crate::types::SurfaceType;
use crate::util::similarity4;

/// A ruled surface in the reference kernel's stored form (see `RuledCore::kernel_form`).
pub(crate) struct KernelCone {
    pub(crate) centre: Point3,
    pub(crate) normal: Vector3,
    pub(crate) major: Vector3,
    pub(crate) ratio: f64,
    pub(crate) sin: f64,
    pub(crate) cos: f64,
    pub(crate) scale: f64,
    pub(crate) reflected: bool,
}

/// The shared shape of the four surfaces.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct RuledCore {
    pub frame: Frame,
    pub a: f64,
    pub b: f64,
    /// Cosine of the half-angle (1 for cylinders).
    pub cos_h: f64,
    /// Sine of the half-angle (0 for cylinders).
    pub sin_h: f64,
    /// Rate of the major radius per unit height (`s/c`).
    pub ka: f64,
    /// Rate of the minor radius per unit height (`ka·b/a`).
    pub kb: f64,
    /// True for the elliptical cone, whose `u` range is bounded on both sides.
    pub bounded_cone: bool,
}

impl RuledCore {
    fn new(frame: Frame, a: f64, b: f64, cos_h: f64, sin_h: f64, elliptical_cone: bool) -> Self {
        let mut core = Self {
            frame,
            a,
            b,
            cos_h,
            sin_h,
            ka: 0.0,
            kb: 0.0,
            bounded_cone: elliptical_cone,
        };
        core.update_slopes();
        core
    }

    fn update_slopes(&mut self) {
        if self.sin_h == 0.0 {
            self.ka = 0.0;
            self.kb = 0.0;
        } else {
            self.ka = self.sin_h / self.cos_h;
            self.kb = if self.a == self.b {
                self.ka
            } else {
                self.ka * self.b / self.a
            };
        }
    }

    /// Height of the apex (`ρa = 0`) along the axis, for a cone.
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

    /// Height along the axis per unit of `u`.
    #[inline]
    fn axial_scale(&self) -> f64 {
        self.a * self.cos_h.abs()
    }

    /// The sine the kernel's evaluator uses: the stored sine, negated when
    /// the cosine is negative (the inward form keeps its points).
    #[inline]
    fn effective_sin(&self) -> f64 {
        if self.cos_h < 0.0 {
            -self.sin_h
        } else {
            self.sin_h
        }
    }

    /// The `u` range: unbounded for cylinders (and cones with a NaN half-angle), from the apex
    /// to the open side for circular cones, `[−1/|s|, 1/|s|]` for elliptical cones, and NaN at
    /// both ends for a cone whose major radius is zero.
    pub fn u_range(&self) -> Interval {
        let s = self.sin_h;
        if s == 0.0 || s.is_nan() {
            Interval::UNBOUNDED
        } else if self.is_degenerate() {
            // The apex parameter is `0/0`, and both ends take it.
            Interval::new(f64::NAN, f64::NAN)
        } else if self.bounded_cone {
            Interval::new(-1.0 / s.abs(), 1.0 / s.abs())
        } else if s > 0.0 {
            Interval::new(-1.0 / s, f64::INFINITY)
        } else {
            Interval::new(f64::NEG_INFINITY, -1.0 / s)
        }
    }

    /// True when the major radius is zero: the surface has no major axis to build its
    /// cross-section from, so the minor axis is zero too and every point is the origin.
    #[inline]
    pub fn is_degenerate(&self) -> bool {
        self.a == 0.0
    }

    /// The surface in the form the reference's kernel stores it: the base ellipse's centre,
    /// unit normal `n` and major vector `M` (the unit major axis times the major radius), the
    /// radius ratio, the sine and cosine of the half-angle, the length scale of `u` (the major
    /// radius) and a reflection flag. A mirror maps the ellipse, then negates `n` and the sine
    /// and sets the flag; a second mirror clears it. The flag also reverses the normal.
    pub(crate) fn kernel_form(&self) -> KernelCone {
        let f = &self.frame;
        let reflected = f.handedness() < 0.0;
        KernelCone {
            centre: f.origin,
            normal: if reflected { -f.z } else { f.z },
            major: f.x * self.a,
            ratio: self.b / self.a,
            sin: if reflected { -self.sin_h } else { self.sin_h },
            cos: self.cos_h,
            scale: self.a,
            reflected,
        }
    }

    /// Point and derivatives, computed step for step as the reference's kernel evaluates its
    /// cone (`u` along the axis in units of the major radius, `v` the angle): with `P` and
    /// `T` the base ellipse's radial vector and its tangent at `v`, `w = 1 + u·s·k`,
    /// `S = P·w + C + (u·L·|c|)·n`, `∂S/∂u = P·(s·k) + (|c|·L)·n`, `∂S/∂v = T·w`. A zero major
    /// radius gives the origin with zero derivatives.
    pub fn evaluate(&self, uv: Point2, order: usize) -> Result<SurfaceDerivatives, EvalError> {
        if self.is_degenerate() {
            return Ok(SurfaceDerivatives::at(self.frame.origin));
        }
        let kc = self.kernel_form();
        let (n, m, ratio) = (kc.normal, kc.major, kc.ratio);
        let (sv, cv) = (uv.y.sin(), uv.y.cos());
        let minor = Vector3::new(
            (n.y * m.z - n.z * m.y) * ratio,
            (m.x * n.z - n.x * m.z) * ratio,
            (n.x * m.y - m.x * n.y) * ratio,
        );
        let k = kc.scale / m.length();
        let mut sp = kc.sin;
        let mut cabs = kc.cos;
        if cabs < 0.0 {
            sp = -sp;
            cabs = -cabs;
        }
        let mut scale = kc.scale;
        if kc.reflected {
            scale = -scale;
            sp = -sp;
        }
        let p = Vector3::new(
            minor.x * sv + m.x * cv,
            minor.y * sv + m.y * cv,
            minor.z * sv + m.z * cv,
        );
        let t = Vector3::new(
            minor.x * cv + (-sv) * m.x,
            minor.y * cv + (-sv) * m.y,
            minor.z * cv + (-sv) * m.z,
        );
        let w = uv.x * sp * k + 1.0;
        let along = uv.x * scale * cabs;
        let c = kc.centre;
        let mut d = SurfaceDerivatives::at(Point3::new(
            p.x * w + c.x + along * n.x,
            p.y * w + c.y + along * n.y,
            p.z * w + c.z + along * n.z,
        ));
        if order >= 1 {
            let (rate, axial) = (sp * k, cabs * scale);
            d.du = Vector3::new(
                p.x * rate + axial * n.x,
                p.y * rate + axial * n.y,
                p.z * rate + axial * n.z,
            );
            d.dv = t * w;
            if order >= 2 {
                d.duv = t * rate;
                d.dvv = p * -w;
                if order >= 3 {
                    d.duvv = p * -rate;
                    d.dvvv = t * -w;
                }
            }
        }
        Ok(d)
    }

    /// The unit normal as the reference's kernel computes it: `∂S/∂u × ∂S/∂v` component by
    /// component (`x = v_z·u_y − v_y·u_z`, `y = v_x·u_z − u_x·v_z`, `z = u_x·v_y − v_x·u_y`),
    /// each divided by the length, then negated unless the surface is reflected (the kernel
    /// stores these surfaces with their normal reversed so that it points outward); a negative
    /// cosine swaps that choice, so its normals point inward, as the reference reports. At the
    /// apex, where that product vanishes, the general rule's limit gives the direction. NaN
    /// when the major radius is zero.
    pub fn normal(&self, uv: Point2) -> Result<Vector3, EvalError> {
        if self.is_degenerate() {
            return Ok(Vector3::new(f64::NAN, f64::NAN, f64::NAN));
        }
        let f = &self.frame;
        let d = self.evaluate(uv, 2)?;
        let (a, b) = (d.du, d.dv);
        let n = Vector3::new(
            b.z * a.y - b.y * a.z,
            b.x * a.z - a.x * b.z,
            a.x * b.y - b.x * a.y,
        );
        let l = (n.x * n.x + n.y * n.y + n.z * n.z).sqrt();
        if l * l >= 1e-20 {
            let unit = Vector3::new(n.x / l, n.y / l, n.z / l);
            let keep = (f.handedness() < 0.0) ^ (self.cos_h < 0.0);
            return Ok(if keep { unit } else { -unit });
        }
        let mid = |r: Interval| (r.start + r.end) * 0.5;
        let n = surface_normal(&d, uv.x > mid(self.u_range()), uv.y > mid(angle_range()));
        Ok(-n * f.handedness())
    }

    /// Parameters of the closest surface point.
    pub fn parameter_at_point<S: SurfaceEvaluator>(
        &self,
        s: &S,
        p: Point3,
    ) -> Result<Point2, EvalError> {
        let l = self.frame.local_point(p);
        if self.is_degenerate() || !(l.x.is_finite() && l.y.is_finite() && l.z.is_finite()) {
            return Err(EvalError::NonFinite);
        }
        let scale = self.axial_scale();
        if !self.is_cone() {
            let angle = if self.a == self.b {
                if l.x == 0.0 && l.y == 0.0 {
                    0.0
                } else {
                    l.y.atan2(l.x)
                }
            } else {
                ellipse_closest_angle(self.a, self.b, l.x, l.y)
            };
            return Ok(Point2::new(l.z / scale, wrap(angle)));
        }
        if self.is_circular() {
            let (angle, z) = self.circular_cone_parameter(l);
            return Ok(Point2::new(z / scale, angle));
        }
        // Elliptical cone: start from the scaled angle at the point's height, refine.
        let u0 = self.u_range().clamp(l.z / scale);
        let w = 1.0 + u0 * self.effective_sin();
        let (ra, rb) = (self.a * w, self.b * w);
        let v0 = if ra > 0.0 && rb > 0.0 {
            (l.y / rb).atan2(l.x / ra)
        } else {
            l.y.atan2(l.x)
        };
        let mut best = Point2::new(u0, wrap(v0));
        let mut best_d = f64::INFINITY;
        for seed in [v0, v0 + PI] {
            let uv = refine_closest_uv(s, p, Point2::new(u0, wrap(seed)));
            if let Ok(q) = self.evaluate(Point2::new(uv.x, wrap(uv.y)), 0) {
                let d = q.point.distance_squared_to(p);
                if d < best_d {
                    best_d = d;
                    best = Point2::new(uv.x, wrap(uv.y));
                }
            }
        }
        Ok(best)
    }

    /// Closed-form closest point on a circular cone, in the meridian plane of the point and the
    /// opposite meridian: `(angle, height)`.
    fn circular_cone_parameter(&self, l: Vector3) -> (f64, f64) {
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
        (wrap(u), va + lam * ez)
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

    /// The angles where the `v` derivative vanishes along the whole generator, for an
    /// elliptical cylinder with one zero radius (a strip, whose cross-sections are segments
    /// traversed back and forth): `−π`, `0` and `π` when the minor radius is zero, `±π/2` when
    /// the major radius is. None otherwise, also when both are zero.
    fn singularities_v(&self) -> Singularities {
        if self.is_cone() {
            return Singularities::NONE;
        }
        match (self.a == 0.0, self.b == 0.0) {
            (false, true) => Singularities::new(&[-PI, 0.0, PI]),
            (true, false) => Singularities::new(&[-FRAC_PI_2, FRAC_PI_2]),
            _ => Singularities::NONE,
        }
    }

    /// The core moved by a similarity transform; the identity and any non-similarity leave
    /// it unchanged.
    fn transformed(&self, m: &Matrix4) -> Self {
        // The identity is skipped: the reference leaves the surface bit for bit as it was
        // (mapping the frame would turn its negative zero components positive).
        if *m == Matrix4::IDENTITY {
            return *self;
        }
        match similarity4(m) {
            Some(s) => Self {
                frame: self.frame.transformed(m, s),
                a: self.a * s.scale,
                b: self.b * s.scale,
                ..*self
            },
            None => *self,
        }
    }
}

/// The frame about an axis with the reference direction of
/// [`circle_reference_direction`] taken from the axis as given.
fn axis_frame(origin: Point3, axis: Vector3) -> Frame {
    Frame::from_axes(origin, guarded_unit(axis), circle_reference_direction(axis))
}

/// The frame of an elliptical surface: the axis, and the major axis projected onto the plane
/// perpendicular to it (each normalised when longer than `1e-12`; nothing is rejected).
fn elliptical_frame(origin: Point3, axis: Vector3, major: Vector3) -> Frame {
    let (z, x, y) = frame_from_axes(axis, major);
    Frame { origin, x, y, z }
}

macro_rules! ruled_evaluator {
    ($T:ident) => {
        impl SurfaceEvaluator for $T {
            #[inline]
            fn u_range(&self) -> Interval {
                self.core.u_range()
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

            #[inline]
            fn singularities_v(&self) -> Singularities {
                self.core.singularities_v()
            }

            #[inline]
            fn evaluate(&self, uv: Point2, order: usize) -> Result<SurfaceDerivatives, EvalError> {
                self.core.evaluate(uv, order)
            }

            #[inline]
            fn normal_at_parameter(&self, uv: Point2) -> Result<Vector3, EvalError> {
                self.core.normal(uv)
            }

            /// Parameters of the closest surface point (`v` in `[−π, π)`).
            fn parameter_at_point(&self, point: Point3) -> Result<Point2, EvalError> {
                self.core.parameter_at_point(self, point)
            }
        }

        impl $T {
            /// Origin (on the axis; for a cone the centre of the section of the given radius).
            #[inline]
            #[must_use]
            pub fn origin(&self) -> Point3 {
                self.core.frame.origin
            }

            /// Replaces the origin (any point is accepted).
            ///
            /// # Errors
            /// None; the `Result` keeps the setter shape.
            pub fn set_origin(&mut self, value: Point3) -> Result<(), GeomError> {
                self.core.frame.origin = value;
                Ok(())
            }

            /// Axis (unit unless given with a length of `1e-12` or less).
            #[inline]
            #[must_use]
            pub fn axis(&self) -> Vector3 {
                self.core.frame.z
            }

            /// Unit direction of parameter `v = 0` (the reference or major-axis direction).
            #[inline]
            #[must_use]
            pub fn reference_direction(&self) -> Vector3 {
                self.core.frame.x
            }

            /// Applies a similarity transform (the frame is carried along axis by axis, so
            /// each parameter maps to the image of its point; radii scale). Any other matrix
            /// leaves the surface unchanged; the call always succeeds.
            ///
            /// # Errors
            /// None; the `Result` keeps the transform shape.
            pub fn transform_by(&mut self, matrix: &Matrix4) -> Result<(), GeomError> {
                self.core = self.core.transformed(matrix);
                Ok(())
            }

            /// Distance from `point` to the surface.
            #[must_use]
            pub fn distance_to(&self, point: Point3) -> f64 {
                self.core.distance(self, point)
            }

            /// True when the surface's normals point toward its axis: the
            /// kernel stores such a surface with a negative cosine of its
            /// half-angle.
            #[inline]
            #[must_use]
            pub fn is_inward(&self) -> bool {
                self.core.cos_h < 0.0
            }

            /// Turns the normals toward the axis (`true`) or away from it.
            /// The stored sine and cosine are both negated, which the
            /// evaluator reads as the same points with the normals reversed.
            pub fn set_inward(&mut self, inward: bool) {
                if inward != self.is_inward() {
                    self.core.cos_h = -self.core.cos_h;
                    self.core.sin_h = -self.core.sin_h;
                    self.core.update_slopes();
                }
            }

            #[inline]
            pub(crate) fn core(&self) -> &RuledCore {
                &self.core
            }
        }
    };
}

/// A circular cylinder (Fusion's `Cylinder`), unbounded along its axis.
///
/// `S(u, v) = origin + r·(cos v·X + sin v·Y) + u·r·Z` with `Z` the axis and `X` the
/// arbitrary perpendicular of the axis as given (see
/// [`circle_reference_direction`](crate::conventions::circle_reference_direction)).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Cylinder {
    core: RuledCore,
}

ruled_evaluator!(Cylinder);

/// Message condition of the cylinder, cone and sphere radius assertion.
const RADIUS_NOT_NEGATIVE: &str = "radius must not be negative";

impl Cylinder {
    /// Creates the cylinder. The origin and axis are not checked; a radius of 0 is accepted.
    ///
    /// # Errors
    /// An internal validation error for a negative or NaN radius.
    pub fn create(origin: Point3, axis: Vector3, radius: f64) -> Result<Self, GeomError> {
        if radius < 0.0 || radius.is_nan() {
            return Err(GeomError::InternalValidation(RADIUS_NOT_NEGATIVE));
        }
        Ok(Self::build(origin, axis, radius))
    }

    fn build(origin: Point3, axis: Vector3, radius: f64) -> Self {
        Self {
            core: RuledCore::new(axis_frame(origin, axis), radius, radius, 1.0, 0.0, false),
        }
    }

    /// Puts parameter `v = 0` on `reference` (made perpendicular to the axis); `v` runs
    /// towards `axis × reference`. The points of the surface stay where they are.
    ///
    /// # Errors
    /// An internal validation error for a reference direction parallel to the axis or of
    /// zero length; the surface is unchanged on error.
    pub fn set_reference_direction(&mut self, reference: Vector3) -> Result<(), GeomError> {
        let f = &mut self.core.frame;
        let x = (reference - f.z * reference.dot(f.z))
            .try_normalized()
            .ok_or(GeomError::InternalValidation(
                "the reference direction must not be parallel to the axis",
            ))?;
        *f = Frame::from_axes(f.origin, f.z, x);
        Ok(())
    }

    /// The surface type.
    #[inline]
    #[must_use]
    pub fn surface_type(&self) -> SurfaceType {
        SurfaceType::Cylinder
    }

    /// Replaces the axis (any vector is accepted); the reference direction is recomputed
    /// from it.
    ///
    /// # Errors
    /// None; the `Result` keeps the setter shape.
    pub fn set_axis(&mut self, value: Vector3) -> Result<(), GeomError> {
        *self = Self::build(self.origin(), value, self.radius());
        Ok(())
    }

    /// Radius.
    #[inline]
    #[must_use]
    pub fn radius(&self) -> f64 {
        self.core.a
    }

    /// Replaces the radius (any value is accepted).
    ///
    /// # Errors
    /// None; the `Result` keeps the setter shape.
    pub fn set_radius(&mut self, value: f64) -> Result<(), GeomError> {
        self.core.a = value;
        self.core.b = value;
        Ok(())
    }

    /// `(origin, axis, radius)`. After an odd number of mirrors the axis reads negated: the
    /// surface keeps its points and normals, but its stored axis is reversed.
    #[inline]
    #[must_use]
    pub fn get_data(&self) -> (Point3, Vector3, f64) {
        let h = self.core.frame.handedness();
        (self.origin(), self.axis() * h, self.radius())
    }

    /// Replaces the whole definition.
    ///
    /// # Errors
    /// `argument minorRadius is invalid` (the name the reference gives this argument) for a
    /// negative or NaN radius; unchanged on error.
    pub fn set(&mut self, origin: Point3, axis: Vector3, radius: f64) -> Result<(), GeomError> {
        if radius < 0.0 || radius.is_nan() {
            return invalid("argument minorRadius is invalid");
        }
        *self = Self::build(origin, axis, radius);
        Ok(())
    }
}

/// A circular cone (Fusion's `Cone`), bounded by its apex on one side.
///
/// `origin` is the centre of the circle of radius `r`; with the half-angle's cosine `c` and
/// sine `s`, `S(u, v) = origin + r·(1 + u·s)·(cos v·X + sin v·Y) + u·r·c·Z`. The half-angle
/// reads back as the arcsine of the stored sine.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Cone {
    core: RuledCore,
}

ruled_evaluator!(Cone);

impl Cone {
    /// Creates the cone. The origin, axis and half-angle are not checked (see
    /// [`cone_angle_from_factory`](crate::conventions::cone_angle_from_factory)); a NaN
    /// half-angle gives a cone that evaluates to NaN.
    ///
    /// # Errors
    /// An internal validation error for a negative radius (NaN passes).
    pub fn create(
        origin: Point3,
        axis: Vector3,
        radius: f64,
        half_angle: f64,
    ) -> Result<Self, GeomError> {
        if radius < 0.0 {
            return Err(GeomError::InternalValidation(RADIUS_NOT_NEGATIVE));
        }
        let (c, s) = cone_angle_from_factory(half_angle);
        Ok(Self::build(origin, axis, radius, c, s))
    }

    fn build(origin: Point3, axis: Vector3, radius: f64, c: f64, s: f64) -> Self {
        Self {
            core: RuledCore::new(axis_frame(origin, axis), radius, radius, c, s, false),
        }
    }

    /// Puts parameter `v = 0` on `reference` (made perpendicular to the axis); `v` runs
    /// towards `axis × reference`. The points of the surface stay where they are.
    ///
    /// # Errors
    /// An internal validation error for a reference direction parallel to the axis or of
    /// zero length; the surface is unchanged on error.
    pub fn set_reference_direction(&mut self, reference: Vector3) -> Result<(), GeomError> {
        let f = &mut self.core.frame;
        let x = (reference - f.z * reference.dot(f.z))
            .try_normalized()
            .ok_or(GeomError::InternalValidation(
                "the reference direction must not be parallel to the axis",
            ))?;
        *f = Frame::from_axes(f.origin, f.z, x);
        Ok(())
    }

    /// The surface type.
    #[inline]
    #[must_use]
    pub fn surface_type(&self) -> SurfaceType {
        SurfaceType::Cone
    }

    /// Replaces the axis (any vector is accepted); the reference direction is recomputed
    /// from it.
    ///
    /// # Errors
    /// None; the `Result` keeps the setter shape.
    pub fn set_axis(&mut self, value: Vector3) -> Result<(), GeomError> {
        let k = self.core;
        *self = Self::build(self.origin(), value, k.a, k.cos_h, k.sin_h);
        Ok(())
    }

    /// Radius at the origin.
    #[inline]
    #[must_use]
    pub fn radius(&self) -> f64 {
        self.core.a
    }

    /// Replaces the radius (any value is accepted).
    ///
    /// # Errors
    /// None; the `Result` keeps the setter shape.
    pub fn set_radius(&mut self, value: f64) -> Result<(), GeomError> {
        self.core.a = value;
        self.core.b = value;
        self.core.update_slopes();
        Ok(())
    }

    /// Half-angle in radians: the arcsine of the stored sine.
    #[inline]
    #[must_use]
    pub fn half_angle(&self) -> f64 {
        self.core.sin_h.asin()
    }

    /// Replaces the half-angle (any value is accepted; see
    /// [`cone_angle_from_setter`](crate::conventions::cone_angle_from_setter)).
    ///
    /// # Errors
    /// None; the `Result` keeps the setter shape.
    pub fn set_half_angle(&mut self, value: f64) -> Result<(), GeomError> {
        let (c, s) = cone_angle_from_setter(value);
        self.core.cos_h = c;
        self.core.sin_h = s;
        self.core.update_slopes();
        Ok(())
    }

    /// The apex point.
    #[inline]
    #[must_use]
    pub fn apex(&self) -> Point3 {
        self.origin() + self.axis() * self.core.apex_v()
    }

    /// `(origin, axis, radius, halfAngle)`. After an odd number of mirrors the axis and the
    /// half-angle read negated: the surface keeps its points and normals, but its stored axis
    /// and the sine of its half-angle are reversed.
    #[inline]
    #[must_use]
    pub fn get_data(&self) -> (Point3, Vector3, f64, f64) {
        let h = self.core.frame.handedness();
        (
            self.origin(),
            self.axis() * h,
            self.radius(),
            self.half_angle() * h,
        )
    }

    /// Replaces the whole definition (the half-angle as in [`create`](Self::create)).
    ///
    /// # Errors
    /// `argument radius is invalid` for a negative or NaN radius; unchanged on error.
    pub fn set(
        &mut self,
        origin: Point3,
        axis: Vector3,
        radius: f64,
        half_angle: f64,
    ) -> Result<(), GeomError> {
        if radius < 0.0 || radius.is_nan() {
            return invalid("argument radius is invalid");
        }
        let (c, s) = cone_angle_from_factory(half_angle);
        *self = Self::build(origin, axis, radius, c, s);
        Ok(())
    }
}

/// The radius checks of `set` on the elliptical surfaces: a major radius of 0 or below names
/// `majorRadius` (NaN passes), a negative or NaN minor radius names `minorRadius`.
fn check_set_radii(major: f64, minor: f64) -> Result<(), GeomError> {
    if major <= 0.0 {
        return invalid("argument majorRadius is invalid");
    }
    if minor < 0.0 || minor.is_nan() {
        return invalid("argument minorRadius is invalid");
    }
    Ok(())
}

/// An elliptical cylinder (Fusion's `EllipticalCylinder`), unbounded along its axis.
///
/// `S(u, v) = origin + a·cos v·M + b·sin v·(Z × M) + u·a·Z` with `M` the unit major axis.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct EllipticalCylinder {
    core: RuledCore,
}

ruled_evaluator!(EllipticalCylinder);

impl EllipticalCylinder {
    /// Creates the elliptical cylinder. The origin and axes are not checked: the major axis
    /// is projected onto the plane perpendicular to the axis.
    ///
    /// # Errors
    /// An internal validation error for a negative major radius (NaN passes) or a negative or
    /// NaN minor radius.
    pub fn create(
        origin: Point3,
        axis: Vector3,
        major_axis: Vector3,
        major_radius: f64,
        minor_radius: f64,
    ) -> Result<Self, GeomError> {
        if major_radius < 0.0 {
            return Err(GeomError::InternalValidation("majorRadius >= 0"));
        }
        if minor_radius < 0.0 || minor_radius.is_nan() {
            return Err(GeomError::InternalValidation("minorRadius >= 0"));
        }
        Ok(Self::build(
            origin,
            axis,
            major_axis,
            major_radius,
            minor_radius,
        ))
    }

    fn build(origin: Point3, axis: Vector3, major_axis: Vector3, a: f64, b: f64) -> Self {
        Self {
            core: RuledCore::new(
                elliptical_frame(origin, axis, major_axis),
                a,
                b,
                1.0,
                0.0,
                false,
            ),
        }
    }

    /// The surface type.
    #[inline]
    #[must_use]
    pub fn surface_type(&self) -> SurfaceType {
        SurfaceType::EllipticalCylinder
    }

    /// Replaces the axis (any vector is accepted); the major axis is projected onto the new
    /// perpendicular plane.
    ///
    /// # Errors
    /// None; the `Result` keeps the setter shape.
    pub fn set_axis(&mut self, value: Vector3) -> Result<(), GeomError> {
        let f = self.core.frame;
        self.core.frame = elliptical_frame(f.origin, value, f.x);
        Ok(())
    }

    /// Major-axis direction.
    #[inline]
    #[must_use]
    pub fn major_axis(&self) -> Vector3 {
        self.core.frame.x
    }

    /// Replaces the major-axis direction (any vector is accepted; it is projected onto the
    /// plane perpendicular to the axis).
    ///
    /// # Errors
    /// None; the `Result` keeps the setter shape.
    pub fn set_major_axis(&mut self, value: Vector3) -> Result<(), GeomError> {
        let f = self.core.frame;
        self.core.frame = elliptical_frame(f.origin, f.z, value);
        Ok(())
    }

    /// Major radius.
    #[inline]
    #[must_use]
    pub fn major_radius(&self) -> f64 {
        self.core.a
    }

    /// Replaces the major radius (any value is accepted).
    ///
    /// # Errors
    /// None; the `Result` keeps the setter shape.
    pub fn set_major_radius(&mut self, value: f64) -> Result<(), GeomError> {
        self.core.a = value;
        Ok(())
    }

    /// Minor radius.
    #[inline]
    #[must_use]
    pub fn minor_radius(&self) -> f64 {
        self.core.b
    }

    /// Replaces the minor radius (any value is accepted).
    ///
    /// # Errors
    /// None; the `Result` keeps the setter shape.
    pub fn set_minor_radius(&mut self, value: f64) -> Result<(), GeomError> {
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

    /// Replaces the whole definition.
    ///
    /// # Errors
    /// `argument majorRadius is invalid` / `argument minorRadius is invalid` (see
    /// `check_set_radii`); unchanged on error.
    pub fn set(
        &mut self,
        origin: Point3,
        axis: Vector3,
        major_axis: Vector3,
        major_radius: f64,
        minor_radius: f64,
    ) -> Result<(), GeomError> {
        check_set_radii(major_radius, minor_radius)?;
        *self = Self::build(origin, axis, major_axis, major_radius, minor_radius);
        Ok(())
    }
}

/// An elliptical cone (Fusion's `EllipticalCone`), bounded on both sides of its parameter
/// range.
///
/// `origin` is the centre of the ellipse with radii `a` (along the major-axis direction `M`)
/// and `b`; the minor radius changes in proportion with the major radius, so every
/// cross-section is a similar ellipse:
/// `S(u, v) = origin + (1 + u·s)·(a·cos v·M + b·sin v·(Z × M)) + u·a·c·Z`, `u` in
/// `[−1/|s|, 1/|s|]`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct EllipticalCone {
    core: RuledCore,
}

ruled_evaluator!(EllipticalCone);

impl EllipticalCone {
    /// Creates the elliptical cone. The origin, axes and half-angle are not checked.
    ///
    /// # Errors
    /// An internal validation error for a negative major or minor radius (NaN passes).
    pub fn create(
        origin: Point3,
        axis: Vector3,
        major_axis_direction: Vector3,
        major_radius: f64,
        minor_radius: f64,
        half_angle: f64,
    ) -> Result<Self, GeomError> {
        if major_radius < 0.0 {
            return Err(GeomError::InternalValidation("majorRadius >= 0"));
        }
        if minor_radius < 0.0 {
            return Err(GeomError::InternalValidation("minorRadius >= 0"));
        }
        let (c, s) = cone_angle_from_factory(half_angle);
        Ok(Self::build(
            elliptical_frame(origin, axis, major_axis_direction),
            major_radius,
            minor_radius,
            c,
            s,
        ))
    }

    fn build(frame: Frame, a: f64, b: f64, c: f64, s: f64) -> Self {
        Self {
            core: RuledCore::new(frame, a, b, c, s, true),
        }
    }

    /// The surface type.
    #[inline]
    #[must_use]
    pub fn surface_type(&self) -> SurfaceType {
        SurfaceType::EllipticalCone
    }

    /// `(axis, majorAxisDirection)`.
    #[inline]
    #[must_use]
    pub fn get_axes(&self) -> (Vector3, Vector3) {
        (self.core.frame.z, self.core.frame.x)
    }

    /// Replaces both axes (any vectors are accepted; the major axis is projected onto the
    /// plane perpendicular to the axis).
    ///
    /// # Errors
    /// None; the `Result` keeps the setter shape.
    pub fn set_axes(
        &mut self,
        axis: Vector3,
        major_axis_direction: Vector3,
    ) -> Result<(), GeomError> {
        self.core.frame = elliptical_frame(self.origin(), axis, major_axis_direction);
        Ok(())
    }

    /// Major radius at the origin.
    #[inline]
    #[must_use]
    pub fn major_radius(&self) -> f64 {
        self.core.a
    }

    /// Replaces the major radius (any value is accepted; the minor radius is kept).
    ///
    /// # Errors
    /// None; the `Result` keeps the setter shape.
    pub fn set_major_radius(&mut self, value: f64) -> Result<(), GeomError> {
        self.core.a = value;
        self.core.update_slopes();
        Ok(())
    }

    /// Minor radius at the origin.
    #[inline]
    #[must_use]
    pub fn minor_radius(&self) -> f64 {
        self.core.b
    }

    /// Replaces the minor radius (any value is accepted).
    ///
    /// # Errors
    /// None; the `Result` keeps the setter shape.
    pub fn set_minor_radius(&mut self, value: f64) -> Result<(), GeomError> {
        self.core.b = value;
        self.core.update_slopes();
        Ok(())
    }

    /// Half-angle in radians (applies to the major radius): the arcsine of the stored sine.
    #[inline]
    #[must_use]
    pub fn half_angle(&self) -> f64 {
        self.core.sin_h.asin()
    }

    /// Replaces the half-angle (any value is accepted; see
    /// [`cone_angle_from_setter`](crate::conventions::cone_angle_from_setter)).
    ///
    /// # Errors
    /// None; the `Result` keeps the setter shape.
    pub fn set_half_angle(&mut self, value: f64) -> Result<(), GeomError> {
        let (c, s) = cone_angle_from_setter(value);
        self.core.cos_h = c;
        self.core.sin_h = s;
        self.core.update_slopes();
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
            self.half_angle(),
        )
    }

    /// Replaces the whole definition (the half-angle as in [`create`](Self::create)).
    ///
    /// # Errors
    /// `argument majorRadius is invalid` / `argument minorRadius is invalid` (see
    /// `check_set_radii`); unchanged on error.
    pub fn set(
        &mut self,
        origin: Point3,
        axis: Vector3,
        major_axis_direction: Vector3,
        major_radius: f64,
        minor_radius: f64,
        half_angle: f64,
    ) -> Result<(), GeomError> {
        check_set_radii(major_radius, minor_radius)?;
        let (c, s) = cone_angle_from_factory(half_angle);
        *self = Self::build(
            elliptical_frame(origin, axis, major_axis_direction),
            major_radius,
            minor_radius,
            c,
            s,
        );
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::FRAC_PI_4;

    fn close(a: Point3, b: Point3) -> bool {
        a.distance_to(b) < 1e-12
    }

    #[test]
    fn cylinder() {
        let c = Cylinder::create(Point3::ORIGIN, Vector3::Z * 3.0, 2.0).unwrap();
        assert_eq!(c.reference_direction(), Vector3::X);
        assert!(close(
            c.point_at(Point2::new(1.5, FRAC_PI_2)).unwrap(),
            Point3::new(0.0, 2.0, 3.0)
        ));
        let n = c.normal_at_parameter(Point2::new(0.0, 0.0)).unwrap();
        assert!((n - Vector3::X).length() < 1e-15);
        let uv = c.parameter_at_point(Point3::new(0.0, -7.0, 1.5)).unwrap();
        assert!((uv.y + FRAC_PI_2).abs() < 1e-15 && uv.x == 0.75);
        let r = c.parametric_range();
        assert_eq!((r.min.x, r.max.x, r.min.y, r.max.y), (0.0, 0.0, -PI, PI));
        assert!(!c.is_closed_in_u() && c.is_closed_in_v());
        // The geometry curvature formula: the second candidate has a zero first form and a
        // negative second form, so both outputs are the +1e12 sentinel with a zero direction.
        let k = c.curvature(Point2::new(0.0, 0.3)).unwrap();
        assert_eq!((k.max_curvature, k.min_curvature), (1e12, 1e12));
        assert_eq!(k.max_tangent, Vector3::ZERO);
        assert!(Cylinder::create(Point3::ORIGIN, Vector3::ZERO, 1.0).is_ok());
        assert_eq!(
            Cylinder::create(Point3::ORIGIN, Vector3::Z, -1.0)
                .unwrap_err()
                .code() as i32,
            2
        );
        assert!(Cylinder::create(Point3::ORIGIN, Vector3::Z, 0.0).is_ok());
        let mut d = c;
        assert_eq!(
            d.set(Point3::ORIGIN, Vector3::Z, f64::NAN).unwrap_err(),
            GeomError::InvalidArgument("argument minorRadius is invalid")
        );
        assert_eq!(d, c);
        assert!((c.distance_to(Point3::new(5.0, 0.0, 9.0)) - 3.0).abs() < 1e-15);
        // The reference direction follows the axis as given.
        let o = Cylinder::create(Point3::ORIGIN, Vector3::new(0.02, 0.0, 2.0), 1.0).unwrap();
        assert_eq!(o.reference_direction(), Vector3::Y);
    }

    #[test]
    fn cone() {
        let c = Cone::create(Point3::ORIGIN, Vector3::Z, 1.0, FRAC_PI_4).unwrap();
        assert!(close(c.apex(), Point3::new(0.0, 0.0, -1.0)));
        assert!((c.u_range().start + 2f64.sqrt()).abs() < 1e-15);
        assert_eq!(c.u_range().end, f64::INFINITY);
        assert!(close(
            c.point_at(Point2::new(2f64.sqrt(), 0.0)).unwrap(),
            Point3::new(2.0, 0.0, 1.0)
        ));
        let n = c.normal_at_parameter(Point2::new(0.0, 0.0)).unwrap();
        let h = 0.5f64.sqrt();
        assert!((n - Vector3::new(h, 0.0, -h)).length() < 1e-15);
        // A negative half-angle narrows the cone along its axis: apex above.
        let d = Cone::create(Point3::ORIGIN, Vector3::Z, 1.0, -FRAC_PI_4).unwrap();
        assert!(close(d.apex(), Point3::new(0.0, 0.0, 1.0)));
        assert!((d.u_range().end - 2f64.sqrt()).abs() < 1e-15);
        // Closest point.
        let uv = c.parameter_at_point(Point3::new(3.0, 0.0, 0.0)).unwrap();
        let q = c.point_at(uv).unwrap();
        assert!((q.distance_to(Point3::new(3.0, 0.0, 0.0)) - 2.0 * h).abs() < 1e-14);
        // A point beyond the apex projects onto the apex.
        let uv = c.parameter_at_point(Point3::new(0.0, 0.0, -5.0)).unwrap();
        assert!((uv.x + 2f64.sqrt()).abs() < 1e-15);
        assert!(Cone::create(Point3::ORIGIN, Vector3::Z, 1.0, 0.0).is_ok());
        assert_eq!(
            Cone::create(Point3::ORIGIN, Vector3::Z, -1.0, 0.1)
                .unwrap_err()
                .code() as i32,
            2
        );
        let mut e = c;
        assert_eq!(
            e.set(Point3::ORIGIN, Vector3::Z, f64::NAN, 0.1)
                .unwrap_err(),
            GeomError::InvalidArgument("argument radius is invalid")
        );
        assert!(c.point_at(Point2::new(-2.0, 0.0)).is_err());
        // A half-angle beyond a right angle: the cone narrows along its axis and its normals
        // point inward.
        let w = Cone::create(Point3::ORIGIN, Vector3::Z, 1.0, 2.0).unwrap();
        assert!((w.apex().z - 0.45765755436).abs() < 1e-10);
        assert!((w.half_angle() - (PI - 2.0)).abs() < 1e-15);
        assert!(w.normal_at_parameter(Point2::new(0.0, 0.0)).unwrap().x < 0.0);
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
            e.point_at(Point2::new(0.5, FRAC_PI_2)).unwrap(),
            Point3::new(-1.0, 0.0, 1.0)
        ));
        let n = e.normal_at_parameter(Point2::new(0.0, 0.0)).unwrap();
        assert!((n - Vector3::Y).length() < 1e-15);
        let uv = e.parameter_at_point(Point3::new(0.0, 5.0, 2.0)).unwrap();
        assert_eq!(uv, Point2::new(1.0, 0.0));
        // The major axis is projected onto the plane perpendicular to the axis.
        let p = EllipticalCylinder::create(
            Point3::ORIGIN,
            Vector3::Z,
            Vector3::new(1.0, 0.0, 1.0),
            2.0,
            1.0,
        )
        .unwrap();
        assert!((p.major_axis() - Vector3::X).length() < 1e-15);
        let k = EllipticalCone::create(Point3::ORIGIN, Vector3::Z, Vector3::X, 2.0, 1.0, FRAC_PI_4)
            .unwrap();
        assert!(close(k.apex(), Point3::new(0.0, 0.0, -2.0)));
        let r = std::f64::consts::FRAC_1_SQRT_2;
        assert!(close(
            k.point_at(Point2::new(r, 0.0)).unwrap(),
            Point3::new(3.0, 0.0, 1.0)
        ));
        assert!(close(
            k.point_at(Point2::new(r, FRAC_PI_2)).unwrap(),
            Point3::new(0.0, 1.5, 1.0)
        ));
        assert!((k.u_range().start + 2f64.sqrt()).abs() < 1e-15);
        assert!((k.u_range().end - 2f64.sqrt()).abs() < 1e-15);
        let p = k.point_at(Point2::new(0.5, 1.0)).unwrap();
        let uv = k.parameter_at_point(p).unwrap();
        assert!((uv.x - 0.5).abs() < 1e-9 && (uv.y - 1.0).abs() < 1e-9);
        assert_eq!(
            EllipticalCone::create(Point3::ORIGIN, Vector3::Z, Vector3::X, -1.0, 1.0, 0.1)
                .unwrap_err()
                .code() as i32,
            2
        );
        let mut m = k;
        assert_eq!(
            m.set(Point3::ORIGIN, Vector3::Z, Vector3::X, 0.0, 1.0, 0.1)
                .unwrap_err(),
            GeomError::InvalidArgument("argument majorRadius is invalid")
        );
        assert_eq!(m, k);
    }
}
