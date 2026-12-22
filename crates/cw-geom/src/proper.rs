//! Strict constructors for callers that build model geometry.
//!
//! The public factories accept degenerate input: coincident points, zero or non-finite
//! directions, zero or negative radii, equal arc angles and a minor radius above the major.
//! Code that builds bodies, sketches and features needs curves with a direction, a frame and
//! a positive extent. The `create_proper` constructors check for that, then delegate to the
//! factory. [`Line3D::create_proper`](crate::Line3D::create_proper) is the segment
//! counterpart. Likewise `transform_by` maps conics by any affine matrix and leaves surfaces
//! it cannot transform unchanged; `transform_proper` applies only exact, shape-keeping
//! transforms and reports the others.

use std::f64::consts::TAU;

use cw_math::{Matrix4, Point3, Tolerance, Vector3};

use crate::curve3d::{
    ARC3D_OVERLOAD_MESSAGE, Arc3D, Circle3D, Curve3D, Ellipse3D, EllipticalArc3D,
};
use crate::error::{GeomError, invalid};
use crate::surface::Surface;
use crate::util::{finite_p3, finite3, similarity4};

/// `v` is finite and not zero-length under the global tolerance.
fn usable(v: Vector3) -> bool {
    finite3(v) && !v.is_zero_length()
}

/// `a` and `b` are usable and perpendicular under the global tolerance.
fn perpendicular(a: Vector3, b: Vector3) -> bool {
    a.normalized()
        .is_perpendicular_to_with(b.normalized(), Tolerance::GLOBAL)
}

/// The counter-clockwise sweep from `start` to `end` reduced into `(0, 2π]`, or 0 for equal
/// angles and for angles so large that the sweep does not change `start`.
fn reduced_sweep(start: f64, end: f64) -> f64 {
    let d = end - start;
    let s = d.rem_euclid(TAU);
    let s = if s == 0.0 && d != 0.0 { TAU } else { s };
    if start + s == start { 0.0 } else { s }
}

/// The angles give a positive, representable sweep in both senses of rotation.
fn proper_angles(start: f64, end: f64) -> bool {
    let ok = |s: f64| s.is_finite() && s > 0.0;
    ok(reduced_sweep(start, end)) && ok(reduced_sweep(-start, -end))
}

/// The radii give a proper ellipse: both finite and positive, the minor not above the major.
/// `Err(true)` blames the major radius, `Err(false)` the minor.
fn proper_radii(major: f64, minor: f64) -> Result<(), bool> {
    if !(major.is_finite() && major > 0.0) {
        return Err(true);
    }
    if !(minor.is_finite() && minor > 0.0) || minor > major {
        return Err(false);
    }
    Ok(())
}

/// The ellipse checks shared by [`Ellipse3D::create_proper`] and
/// [`EllipticalArc3D::create_proper`].
fn check_ellipse(
    center: Point3,
    normal: Vector3,
    major_axis: Vector3,
    major_radius: f64,
    minor_radius: f64,
) -> Result<(), GeomError> {
    if !finite_p3(center) {
        return invalid("argument center is invalid");
    }
    if !usable(normal) {
        return invalid("argument normal is invalid");
    }
    if !usable(major_axis) || !perpendicular(normal, major_axis) {
        return invalid("argument majorAxis is invalid");
    }
    match proper_radii(major_radius, minor_radius) {
        Ok(()) => Ok(()),
        Err(true) => invalid("argument majorRadius is invalid"),
        Err(false) => invalid("argument minorRadius is invalid"),
    }
}

impl Circle3D {
    /// Creates the circle only when it has a frame: a finite centre and a finite normal of
    /// non-zero length. The radius is stored as [`create_by_center`](Self::create_by_center)
    /// stores it.
    ///
    /// # Errors
    /// `argument center is invalid` or `argument normal is invalid`.
    pub fn create_proper(center: Point3, normal: Vector3, radius: f64) -> Result<Self, GeomError> {
        if !finite_p3(center) {
            return invalid("argument center is invalid");
        }
        if !usable(normal) {
            return invalid("argument normal is invalid");
        }
        Self::create_by_center(center, normal, radius)
    }
}

impl Arc3D {
    /// Creates the arc only when it is a proper arc: a finite centre, a finite non-zero
    /// normal, a finite non-zero reference vector perpendicular to it, a finite positive
    /// radius, and angles with a positive, representable sweep.
    ///
    /// # Errors
    /// `argument center is invalid`, `argument normal is invalid for the arc axes`,
    /// `argument referenceVector is invalid`, `argument radius is invalid`, or
    /// [`ARC3D_OVERLOAD_MESSAGE`] for angles without a sweep.
    pub fn create_proper(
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
        if !usable(normal) {
            return invalid("argument normal is invalid for the arc axes");
        }
        if !usable(reference_vector) || !perpendicular(normal, reference_vector) {
            return invalid("argument referenceVector is invalid");
        }
        if !(radius.is_finite() && radius > 0.0) {
            return invalid("argument radius is invalid");
        }
        if !proper_angles(start_angle, end_angle) {
            return invalid(ARC3D_OVERLOAD_MESSAGE);
        }
        Self::create_by_center(
            center,
            normal,
            reference_vector,
            radius,
            start_angle,
            end_angle,
        )
    }
}

impl Ellipse3D {
    /// Creates the ellipse only when it is a proper ellipse: a finite centre, a finite
    /// non-zero normal, a finite non-zero major axis perpendicular to it, and finite positive
    /// radii with the minor not above the major.
    ///
    /// # Errors
    /// `argument center is invalid`, `argument normal is invalid`, `argument majorAxis is
    /// invalid`, `argument majorRadius is invalid` or `argument minorRadius is invalid`.
    pub fn create_proper(
        center: Point3,
        normal: Vector3,
        major_axis: Vector3,
        major_radius: f64,
        minor_radius: f64,
    ) -> Result<Self, GeomError> {
        check_ellipse(center, normal, major_axis, major_radius, minor_radius)?;
        Self::create(center, normal, major_axis, major_radius, minor_radius)
    }
}

impl EllipticalArc3D {
    /// Creates the elliptical arc only when its ellipse is proper (as
    /// [`Ellipse3D::create_proper`]) and its angles have a positive, representable sweep.
    ///
    /// # Errors
    /// The [`Ellipse3D::create_proper`] errors, then `argument endAngle is invalid`.
    #[allow(clippy::too_many_arguments)]
    pub fn create_proper(
        center: Point3,
        normal: Vector3,
        major_axis: Vector3,
        major_radius: f64,
        minor_radius: f64,
        start_angle: f64,
        end_angle: f64,
    ) -> Result<Self, GeomError> {
        check_ellipse(center, normal, major_axis, major_radius, minor_radius)?;
        if !proper_angles(start_angle, end_angle) {
            return invalid("argument endAngle is invalid");
        }
        Self::create(
            center,
            normal,
            major_axis,
            major_radius,
            minor_radius,
            start_angle,
            end_angle,
        )
    }
}

/// The message of every [`Curve3D::transform_proper`] and [`Surface::transform_proper`]
/// rejection.
const MATRIX_MESSAGE: &str = "argument matrix is invalid";

/// `m` is affine (bottom row `0 0 0 1`) and finite.
fn affine(m: &Matrix4) -> bool {
    m.m[3] == [0.0, 0.0, 0.0, 1.0] && m.m.iter().flatten().all(|x| x.is_finite())
}

/// A transformed length is finite and keeps the sign of the original (a positive length
/// neither overflows nor underflows to zero).
fn length_kept(before: f64, after: f64) -> bool {
    after.is_finite() && (after > 0.0) == (before > 0.0)
}

impl Curve3D {
    /// Applies `matrix` only when the result is the curve's exact image with the same shape:
    /// the matrix is affine and finite, circles, arcs, ellipses and elliptical arcs need a
    /// similarity (a uniform scale with rotation, mirror and translation), and the result has
    /// finite points, a non-degenerate segment or direction, and radii that neither overflow
    /// nor vanish. [`transform_by`](Self::transform_by) maps conics by any affine matrix and
    /// keeps the curve type; this is for callers that need the geometry to stay what it was.
    ///
    /// # Errors
    /// `argument matrix is invalid`; the curve is unchanged.
    pub fn transform_proper(&mut self, matrix: &Matrix4) -> Result<(), GeomError> {
        if !affine(matrix) {
            return invalid(MATRIX_MESSAGE);
        }
        let conic = matches!(
            self,
            Curve3D::Arc(_) | Curve3D::Circle(_) | Curve3D::Ellipse(_) | Curve3D::EllipticalArc(_)
        );
        if conic && similarity4(matrix).is_none() {
            return invalid(MATRIX_MESSAGE);
        }
        let mut t = self.clone();
        match &mut t {
            Curve3D::Nurbs(c) => c
                .transform_by(matrix)
                .or_else(|_| invalid(MATRIX_MESSAGE))?,
            other => other.transform_by(matrix)?,
        }
        let ok = match (&*self, &t) {
            (Curve3D::Line(_), Curve3D::Line(l)) => {
                let (a, b) = l.get_data();
                finite_p3(a) && finite_p3(b) && !a.is_equal_to(b)
            }
            (Curve3D::InfiniteLine(_), Curve3D::InfiniteLine(l)) => {
                finite_p3(l.origin()) && usable(l.raw_direction())
            }
            (Curve3D::Polyline(_), Curve3D::Polyline(p)) => {
                p.points().iter().all(|q| finite_p3(*q))
            }
            (Curve3D::Circle(a), Curve3D::Circle(b)) => {
                finite_p3(b.center()) && length_kept(a.radius(), b.radius())
            }
            (Curve3D::Arc(a), Curve3D::Arc(b)) => {
                finite_p3(b.center()) && length_kept(a.radius(), b.radius())
            }
            (Curve3D::Ellipse(a), Curve3D::Ellipse(b)) => {
                finite_p3(b.center())
                    && length_kept(a.major_radius(), b.major_radius())
                    && length_kept(a.minor_radius(), b.minor_radius())
            }
            (Curve3D::EllipticalArc(a), Curve3D::EllipticalArc(b)) => {
                finite_p3(b.center())
                    && length_kept(a.major_radius(), b.major_radius())
                    && length_kept(a.minor_radius(), b.minor_radius())
            }
            _ => true,
        };
        if !ok {
            return invalid(MATRIX_MESSAGE);
        }
        *self = t;
        Ok(())
    }
}

impl Surface {
    /// Applies `matrix` only when the result is the surface's exact image: the matrix is
    /// affine and finite; the analytic surfaces other than the plane need a similarity; a
    /// NURBS surface takes any such matrix through its control points; the result has a
    /// finite origin, radii that neither overflow nor vanish, and, for a plane, directions
    /// that stay independent. [`transform_by`](Self::transform_by) leaves a surface unchanged
    /// for a matrix it cannot apply and still succeeds; this is for callers that must know.
    ///
    /// # Errors
    /// `argument matrix is invalid`; the surface is unchanged.
    pub fn transform_proper(&mut self, matrix: &Matrix4) -> Result<(), GeomError> {
        if !affine(matrix) {
            return invalid(MATRIX_MESSAGE);
        }
        let needs_similarity = !matches!(self, Surface::Plane(_) | Surface::Nurbs(_));
        if needs_similarity && similarity4(matrix).is_none() {
            return invalid(MATRIX_MESSAGE);
        }
        let mut t = self.clone();
        match &mut t {
            Surface::Nurbs(s) => s
                .transform_by(matrix)
                .or_else(|_| invalid(MATRIX_MESSAGE))?,
            other => other.transform_by(matrix)?,
        }
        let ok = match (&*self, &t) {
            (Surface::Plane(a), Surface::Plane(b)) => {
                let (u, v) = (b.u_direction(), b.v_direction());
                finite_p3(b.origin())
                    && finite3(u)
                    && finite3(v)
                    && (a.unit_normal().is_zero_length() || !u.cross(v).is_zero_length())
            }
            (Surface::Sphere(a), Surface::Sphere(b)) => {
                finite_p3(b.origin()) && length_kept(a.radius(), b.radius())
            }
            (Surface::Cylinder(a), Surface::Cylinder(b)) => {
                finite_p3(b.origin()) && length_kept(a.radius(), b.radius())
            }
            (Surface::Cone(a), Surface::Cone(b)) => {
                finite_p3(b.origin()) && length_kept(a.radius(), b.radius())
            }
            (Surface::Torus(a), Surface::Torus(b)) => {
                finite_p3(b.origin())
                    && length_kept(a.major_radius(), b.major_radius())
                    && length_kept(a.minor_radius(), b.minor_radius())
            }
            (Surface::EllipticalCylinder(a), Surface::EllipticalCylinder(b)) => {
                finite_p3(b.origin())
                    && length_kept(a.major_radius(), b.major_radius())
                    && length_kept(a.minor_radius(), b.minor_radius())
            }
            (Surface::EllipticalCone(a), Surface::EllipticalCone(b)) => {
                finite_p3(b.origin())
                    && length_kept(a.major_radius(), b.major_radius())
                    && length_kept(a.minor_radius(), b.minor_radius())
            }
            _ => true,
        };
        if !ok {
            return invalid(MATRIX_MESSAGE);
        }
        *self = t;
        Ok(())
    }
}
