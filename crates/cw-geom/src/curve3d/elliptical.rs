//! 3D ellipses and elliptical arcs.

use std::f64::consts::TAU;

use cw_math::{Interval, Matrix4, Point3, Tolerance, Vector3};

use crate::conic::Conic;
use crate::conic_eval::conic_evaluator;
use crate::conventions::{arc_angles_are_valid, arc_sweep, ellipse_radii_are_valid};
use crate::curve3d::circular::transform_frame;
use crate::error::{GeomError, invalid};
use crate::types::Curve3DType;
use crate::util::{MATRIX_MESSAGE, finite_p3, second_axis, similarity4, unit3};

/// Validates centre, normal, major axis and radii; returns the unit normal and major axis.
fn check_ellipse(
    center: Point3,
    normal: Vector3,
    major_axis: Vector3,
    major_radius: f64,
    minor_radius: f64,
) -> Result<(Vector3, Vector3), GeomError> {
    if !finite_p3(center) {
        return invalid("invalid argument for center");
    }
    let n = unit3(normal, "invalid argument for normal")?;
    let m = unit3(major_axis, "invalid argument for majorAxis")?;
    if !n.is_perpendicular_to_with(m, Tolerance::GLOBAL) {
        return invalid("invalid argument for majorAxis");
    }
    match ellipse_radii_are_valid(major_radius, minor_radius) {
        Ok(()) => Ok((n, m)),
        Err(true) => invalid("invalid argument for majorRadius"),
        Err(false) => invalid("invalid argument for minorRadius"),
    }
}

/// Members shared by the two 3D elliptical types (fields `center`, `normal`, `major_axis`,
/// `major_radius`, `minor_radius`).
macro_rules! elliptical3d_common {
    ($T:ident) => {
        impl $T {
            /// Centre.
            #[inline]
            #[must_use]
            pub fn center(&self) -> Point3 {
                self.center
            }

            /// Replaces the centre.
            ///
            /// # Errors
            /// `invalid argument for value` for a non-finite point.
            pub fn set_center(&mut self, value: Point3) -> Result<(), GeomError> {
                if !finite_p3(value) {
                    return invalid("invalid argument for value");
                }
                self.center = value;
                Ok(())
            }

            /// Unit normal (changed only through `set`).
            #[inline]
            #[must_use]
            pub fn normal(&self) -> Vector3 {
                self.normal
            }

            /// Unit major-axis direction.
            #[inline]
            #[must_use]
            pub fn major_axis(&self) -> Vector3 {
                self.major_axis
            }

            /// Replaces the major-axis direction (normalised); it must be perpendicular to the
            /// normal.
            ///
            /// # Errors
            /// `invalid argument for value` for a zero-length, non-finite or non-perpendicular
            /// vector.
            pub fn set_major_axis(&mut self, value: Vector3) -> Result<(), GeomError> {
                let m = unit3(value, "invalid argument for value")?;
                if !m.is_perpendicular_to_with(self.normal, Tolerance::GLOBAL) {
                    return invalid("invalid argument for value");
                }
                self.major_axis = m;
                Ok(())
            }

            /// Major radius.
            #[inline]
            #[must_use]
            pub fn major_radius(&self) -> f64 {
                self.major_radius
            }

            /// Replaces the major radius.
            ///
            /// # Errors
            /// `invalid argument for value` when the radii would become invalid.
            pub fn set_major_radius(&mut self, value: f64) -> Result<(), GeomError> {
                if ellipse_radii_are_valid(value, self.minor_radius).is_err() {
                    return invalid("invalid argument for value");
                }
                self.major_radius = value;
                Ok(())
            }

            /// Minor radius.
            #[inline]
            #[must_use]
            pub fn minor_radius(&self) -> f64 {
                self.minor_radius
            }

            /// Replaces the minor radius.
            ///
            /// # Errors
            /// `invalid argument for value` when the radii would become invalid.
            pub fn set_minor_radius(&mut self, value: f64) -> Result<(), GeomError> {
                if ellipse_radii_are_valid(self.major_radius, value).is_err() {
                    return invalid("invalid argument for value");
                }
                self.minor_radius = value;
                Ok(())
            }

            /// Applies a similarity transform; the frame is carried along (the point at
            /// parameter `t` maps to the new point at `t`), so a mirror flips the normal.
            ///
            /// # Errors
            /// `invalid argument for matrix` for a non-affine matrix, a non-uniform scale or a
            /// shear, or one whose result is not finite; unchanged on error.
            pub fn transform_by(&mut self, matrix: &Matrix4) -> Result<(), GeomError> {
                let s = similarity4(matrix)?;
                let (x, n) = transform_frame(matrix, s.scale, self.major_axis, self.normal);
                let center = matrix.transform_point(self.center);
                let (a, b) = (self.major_radius * s.scale, self.minor_radius * s.scale);
                if !(finite_p3(center) && ellipse_radii_are_valid(a, b).is_ok()) {
                    return invalid(MATRIX_MESSAGE);
                }
                self.center = center;
                self.major_axis = x;
                self.normal = n;
                self.major_radius = a;
                self.minor_radius = b;
                Ok(())
            }

            #[inline]
            pub(crate) fn conic(&self) -> Conic<Point3> {
                Conic {
                    center: self.center,
                    a: self.major_axis * self.major_radius,
                    b: second_axis(self.normal, self.major_axis) * self.minor_radius,
                }
            }

            #[inline]
            fn circle_radius(&self) -> Option<f64> {
                (self.major_radius == self.minor_radius).then_some(self.major_radius)
            }
        }
    };
}

/// A full 3D ellipse (Fusion's `Ellipse3D`).
///
/// Parameterisation (eccentric angle from the major axis, right-handed about the normal):
/// `C(t) = center + a·cos t·M + b·sin t·(N × M)` for `t ∈ [0, 2π]`; periodic.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Ellipse3D {
    center: Point3,
    normal: Vector3,
    major_axis: Vector3,
    major_radius: f64,
    minor_radius: f64,
}

elliptical3d_common!(Ellipse3D);

impl Ellipse3D {
    /// Creates the ellipse. The normal and major axis are normalised.
    ///
    /// # Errors
    /// `invalid argument for center` (non-finite), `invalid argument for normal` (zero-length or
    /// non-finite), `invalid argument for majorAxis` (zero-length, non-finite or not perpendicular
    /// to the normal under the global tolerance), `invalid argument for majorRadius` /
    /// `invalid argument for minorRadius` (see
    /// [`ellipse_radii_are_valid`](crate::conventions::ellipse_radii_are_valid)).
    pub fn create(
        center: Point3,
        normal: Vector3,
        major_axis: Vector3,
        major_radius: f64,
        minor_radius: f64,
    ) -> Result<Self, GeomError> {
        let (normal, major_axis) =
            check_ellipse(center, normal, major_axis, major_radius, minor_radius)?;
        Ok(Self {
            center,
            normal,
            major_axis,
            major_radius,
            minor_radius,
        })
    }

    /// The curve type.
    #[inline]
    #[must_use]
    pub fn curve_type(&self) -> Curve3DType {
        Curve3DType::Ellipse3D
    }

    /// `(center, normal, majorAxis, majorRadius, minorRadius)`.
    #[inline]
    #[must_use]
    pub fn get_data(&self) -> (Point3, Vector3, Vector3, f64, f64) {
        (
            self.center,
            self.normal,
            self.major_axis,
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
        center: Point3,
        normal: Vector3,
        major_axis: Vector3,
        major_radius: f64,
        minor_radius: f64,
    ) -> Result<(), GeomError> {
        *self = Self::create(center, normal, major_axis, major_radius, minor_radius)?;
        Ok(())
    }

    #[inline]
    fn param_range(&self) -> Interval {
        Interval::new(0.0, TAU)
    }

    #[inline]
    fn is_full(&self) -> bool {
        true
    }
}

conic_evaluator!(Ellipse3D, Point3, Vector3);

/// A 3D elliptical arc (Fusion's `EllipticalArc3D`).
///
/// Angles are eccentric angles from the major axis, right-handed about the normal; the arc runs
/// from the start angle to the end angle in that sense. Parameterisation as for
/// [`Ellipse3D`] over `[start, start + sweep]`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct EllipticalArc3D {
    center: Point3,
    normal: Vector3,
    major_axis: Vector3,
    major_radius: f64,
    minor_radius: f64,
    start_angle: f64,
    end_angle: f64,
}

elliptical3d_common!(EllipticalArc3D);

impl EllipticalArc3D {
    /// Creates the arc.
    ///
    /// # Errors
    /// As [`Ellipse3D::create`], plus `invalid argument for endAngle` when the angles give no
    /// sweep (equal or non-finite).
    #[allow(clippy::too_many_arguments)]
    pub fn create(
        center: Point3,
        normal: Vector3,
        major_axis: Vector3,
        major_radius: f64,
        minor_radius: f64,
        start_angle: f64,
        end_angle: f64,
    ) -> Result<Self, GeomError> {
        let (normal, major_axis) =
            check_ellipse(center, normal, major_axis, major_radius, minor_radius)?;
        if !arc_angles_are_valid(start_angle, end_angle) {
            return invalid("invalid argument for endAngle");
        }
        Ok(Self {
            center,
            normal,
            major_axis,
            major_radius,
            minor_radius,
            start_angle,
            end_angle,
        })
    }

    /// The curve type.
    #[inline]
    #[must_use]
    pub fn curve_type(&self) -> Curve3DType {
        Curve3DType::EllipticalArc3D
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
    /// `invalid argument for value` when the arc would have no sweep.
    pub fn set_start_angle(&mut self, value: f64) -> Result<(), GeomError> {
        if !arc_angles_are_valid(value, self.end_angle) {
            return invalid("invalid argument for value");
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
    /// `invalid argument for value` when the arc would have no sweep.
    pub fn set_end_angle(&mut self, value: f64) -> Result<(), GeomError> {
        if !arc_angles_are_valid(self.start_angle, value) {
            return invalid("invalid argument for value");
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

    /// `(center, normal, majorAxis, majorRadius, minorRadius, startAngle, endAngle)`.
    #[inline]
    #[must_use]
    pub fn get_data(&self) -> (Point3, Vector3, Vector3, f64, f64, f64, f64) {
        (
            self.center,
            self.normal,
            self.major_axis,
            self.major_radius,
            self.minor_radius,
            self.start_angle,
            self.end_angle,
        )
    }

    /// Replaces the whole definition (same rules as [`create`](Self::create)).
    ///
    /// # Errors
    /// As [`create`](Self::create); unchanged on error.
    #[allow(clippy::too_many_arguments)]
    pub fn set(
        &mut self,
        center: Point3,
        normal: Vector3,
        major_axis: Vector3,
        major_radius: f64,
        minor_radius: f64,
        start_angle: f64,
        end_angle: f64,
    ) -> Result<(), GeomError> {
        *self = Self::create(
            center,
            normal,
            major_axis,
            major_radius,
            minor_radius,
            start_angle,
            end_angle,
        )?;
        Ok(())
    }

    #[inline]
    fn param_range(&self) -> Interval {
        Interval::new(self.start_angle, self.start_angle + self.sweep())
    }

    #[inline]
    fn is_full(&self) -> bool {
        false
    }
}

conic_evaluator!(EllipticalArc3D, Point3, Vector3);

#[cfg(test)]
mod tests {
    use super::*;
    use cw_math::eval::CurveEvaluator;
    use std::f64::consts::{FRAC_PI_2, PI};

    fn close(a: Point3, b: Point3) -> bool {
        a.distance_to(b) < 1e-12
    }

    #[test]
    fn ellipse() {
        let e = Ellipse3D::create(Point3::ORIGIN, Vector3::Z, Vector3::Y * 3.0, 2.0, 1.0).unwrap();
        assert_eq!(e.major_axis(), Vector3::Y);
        assert_eq!(e.point_at(0.0).unwrap(), Point3::new(0.0, 2.0, 0.0));
        assert!(close(
            e.point_at(FRAC_PI_2).unwrap(),
            Point3::new(-1.0, 0.0, 0.0)
        ));
        assert_eq!(
            Ellipse3D::create(Point3::ORIGIN, Vector3::ZERO, Vector3::Y, 2.0, 1.0).unwrap_err(),
            GeomError::InvalidArgument("invalid argument for normal")
        );
        assert_eq!(
            Ellipse3D::create(
                Point3::ORIGIN,
                Vector3::Z,
                Vector3::new(0.0, 1.0, 1.0),
                2.0,
                1.0
            )
            .unwrap_err(),
            GeomError::InvalidArgument("invalid argument for majorAxis")
        );
        let t = e.parameter_at_point(Point3::new(0.0, -7.0, 3.0)).unwrap();
        assert!((t - PI).abs() < 1e-15);
        let mut f = e;
        assert!(f.set_major_axis(Vector3::Z).is_err());
        f.set_major_axis(Vector3::X).unwrap();
        assert_eq!(f.point_at(0.0).unwrap(), Point3::new(2.0, 0.0, 0.0));
    }

    #[test]
    fn arc() {
        let a = EllipticalArc3D::create(
            Point3::new(0.0, 0.0, 1.0),
            Vector3::Z,
            Vector3::X,
            2.0,
            1.0,
            FRAC_PI_2,
            PI,
        )
        .unwrap();
        assert_eq!(a.parameter_extents(), Some((FRAC_PI_2, PI)));
        assert!(close(a.point_at(PI).unwrap(), Point3::new(-2.0, 0.0, 1.0)));
        assert_eq!(
            EllipticalArc3D::create(Point3::ORIGIN, Vector3::Z, Vector3::X, 2.0, 1.0, 1.0, 1.0)
                .unwrap_err(),
            GeomError::InvalidArgument("invalid argument for endAngle")
        );
        let mut m = a;
        let mut mx = Matrix4::IDENTITY;
        mx.m[0][0] = 2.0;
        mx.m[1][1] = 2.0;
        mx.m[2][2] = 2.0;
        let p = a.point_at(2.0).unwrap();
        m.transform_by(&mx).unwrap();
        assert!(close(m.point_at(2.0).unwrap(), mx.transform_point(p)));
        assert_eq!(m.major_radius(), 4.0);
    }
}
