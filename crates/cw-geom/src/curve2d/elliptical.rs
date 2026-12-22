//! 2D ellipses and elliptical arcs.

use std::f64::consts::TAU;

use cw_math::{Interval, Matrix3, Point2, Vector2};

use crate::conic::Conic;
use crate::conic_eval::conic_evaluator;
use crate::conventions::{
    IS_CIRCULAR_TOLERANCE, arc_angles_are_valid, arc2d_parameter_range, ellipse_radii_are_valid,
};
use crate::error::{GeomError, invalid};
use crate::types::Curve2DType;
use crate::util::{MATRIX_MESSAGE, finite_p2, perp, similarity3, unit_scaled2, unit2};

/// An elliptical frame after a similarity transform.
struct Transformed {
    center: Point2,
    major_axis: Vector2,
    major_radius: f64,
    minor_radius: f64,
    mirror: bool,
}

/// Applies a similarity transform to an elliptical frame: the centre as a point, the unit
/// major axis as a vector (renormalised whatever the scale), the radii scaled.
///
/// # Errors
/// `argument matrix is invalid` for a matrix that is not a similarity or whose result is not
/// finite (or collapses a radius).
fn transformed_frame(
    matrix: &Matrix3,
    center: Point2,
    major_axis: Vector2,
    major_radius: f64,
    minor_radius: f64,
) -> Result<Transformed, GeomError> {
    let s = similarity3(matrix)?;
    let t = Transformed {
        center: matrix.transform_point(center),
        major_axis: unit_scaled2(matrix.transform_vector(major_axis)),
        major_radius: major_radius * s.scale,
        minor_radius: minor_radius * s.scale,
        mirror: s.mirror,
    };
    if !(finite_p2(t.center) && ellipse_radii_are_valid(t.major_radius, t.minor_radius).is_ok()) {
        return invalid(MATRIX_MESSAGE);
    }
    Ok(t)
}

/// Validates the radii with the factory messages.
fn check_radii(major: f64, minor: f64) -> Result<(), GeomError> {
    match ellipse_radii_are_valid(major, minor) {
        Ok(()) => Ok(()),
        Err(true) => invalid("argument majorRadius is invalid"),
        Err(false) => invalid("argument minorRadius is invalid"),
    }
}

/// Members shared by the two elliptical types (fields `center`, `major_axis` (unit),
/// `major_radius`, `minor_radius`).
macro_rules! elliptical2d_common {
    ($T:ident) => {
        impl $T {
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

            /// Unit direction of the major axis.
            #[inline]
            #[must_use]
            pub fn major_axis(&self) -> Vector2 {
                self.major_axis
            }

            /// Replaces the major-axis direction (normalised).
            ///
            /// # Errors
            /// `argument value is invalid` for a zero-length or non-finite
            /// vector.
            pub fn set_major_axis(&mut self, value: Vector2) -> Result<(), GeomError> {
                self.major_axis = unit2(value, "argument value is invalid")?;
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
            /// `argument value is invalid` when the radii would become invalid (see
            /// [`ellipse_radii_are_valid`](crate::conventions::ellipse_radii_are_valid)).
            pub fn set_major_radius(&mut self, value: f64) -> Result<(), GeomError> {
                if ellipse_radii_are_valid(value, self.minor_radius).is_err() {
                    return invalid("argument value is invalid");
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
            /// `argument value is invalid` when the radii would become invalid.
            pub fn set_minor_radius(&mut self, value: f64) -> Result<(), GeomError> {
                if ellipse_radii_are_valid(self.major_radius, value).is_err() {
                    return invalid("argument value is invalid");
                }
                self.minor_radius = value;
                Ok(())
            }

            #[inline]
            fn circle_radius(&self) -> Option<f64> {
                (self.major_radius == self.minor_radius).then_some(self.major_radius)
            }
        }
    };
}

/// A full 2D ellipse (Fusion's `Ellipse2D`).
///
/// Parameterisation (eccentric angle from the major axis, counter-clockwise):
/// `C(t) = center + a·cos t·M + b·sin t·perp(M)` for `t ∈ [0, 2π]`, where `M` is the unit
/// major axis and `perp(M)` its quarter turn counter-clockwise; the curve is periodic. A
/// mirroring transform makes the parameter run clockwise (`perp(M)` negated); [`set`](Self::set)
/// restores the default.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Ellipse2D {
    center: Point2,
    major_axis: Vector2,
    major_radius: f64,
    minor_radius: f64,
    /// True when the parameter runs clockwise (after a mirroring transform).
    clockwise: bool,
}

elliptical2d_common!(Ellipse2D);

impl Ellipse2D {
    /// Creates the ellipse. The major axis is normalised.
    ///
    /// # Errors
    /// `argument center is invalid` (non-finite centre), `argument majorAxis is invalid`
    /// (zero-length or non-finite axis), `argument majorRadius is invalid` /
    /// `argument minorRadius is invalid` (see
    /// [`ellipse_radii_are_valid`](crate::conventions::ellipse_radii_are_valid)).
    pub fn create(
        center: Point2,
        major_axis: Vector2,
        major_radius: f64,
        minor_radius: f64,
    ) -> Result<Self, GeomError> {
        if !finite_p2(center) {
            return invalid("argument center is invalid");
        }
        let major_axis = unit2(major_axis, "argument majorAxis is invalid")?;
        check_radii(major_radius, minor_radius)?;
        Ok(Self {
            center,
            major_axis,
            major_radius,
            minor_radius,
            clockwise: false,
        })
    }

    /// The curve type.
    #[inline]
    #[must_use]
    pub fn curve_type(&self) -> Curve2DType {
        Curve2DType::Ellipse2D
    }

    /// `(center, majorAxis, majorRadius, minorRadius)`.
    #[inline]
    #[must_use]
    pub fn get_data(&self) -> (Point2, Vector2, f64, f64) {
        (
            self.center,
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
        center: Point2,
        major_axis: Vector2,
        major_radius: f64,
        minor_radius: f64,
    ) -> Result<(), GeomError> {
        *self = Self::create(center, major_axis, major_radius, minor_radius)?;
        Ok(())
    }

    /// Applies a similarity transform (the radii scale, the major axis turns with it). The
    /// parameterisation is carried along: the point at parameter `t` maps to the new point at
    /// `t`, so a mirror reverses the sense of the parameter.
    ///
    /// # Errors
    /// `argument matrix is invalid` for a non-affine matrix, a non-uniform scale or a shear, or
    /// one whose result is not finite; unchanged on error.
    pub fn transform_by(&mut self, matrix: &Matrix3) -> Result<(), GeomError> {
        let t = transformed_frame(
            matrix,
            self.center,
            self.major_axis,
            self.major_radius,
            self.minor_radius,
        )?;
        (
            self.center,
            self.major_axis,
            self.major_radius,
            self.minor_radius,
        ) = (t.center, t.major_axis, t.major_radius, t.minor_radius);
        self.clockwise ^= t.mirror;
        Ok(())
    }

    #[inline]
    pub(crate) fn conic(&self) -> Conic<Point2> {
        let b = if self.clockwise {
            -self.minor_radius
        } else {
            self.minor_radius
        };
        Conic {
            center: self.center,
            a: self.major_axis * self.major_radius,
            b: perp(self.major_axis) * b,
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
}

conic_evaluator!(Ellipse2D, Point2, Vector2, major_radius);

/// A 2D elliptical arc (Fusion's `EllipticalArc2D`).
///
/// The angles are eccentric angles from the major axis. An arc made by
/// [`create`](Self::create) runs counter-clockwise from the start angle to the end angle; a
/// mirroring transform makes it clockwise, keeping the stored angles and flipping only the
/// direction — the conic's negated minor-axis term carries it. Parameterisation as for
/// [`Ellipse2D`] over `[start, start + sweep]` in both directions (see
/// [`arc2d_parameter_range`](crate::conventions::arc2d_parameter_range)).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct EllipticalArc2D {
    center: Point2,
    major_axis: Vector2,
    major_radius: f64,
    minor_radius: f64,
    start_angle: f64,
    end_angle: f64,
    clockwise: bool,
}

elliptical2d_common!(EllipticalArc2D);

impl EllipticalArc2D {
    /// Creates the arc (counter-clockwise from `start_angle` to `end_angle`).
    ///
    /// # Errors
    /// As [`Ellipse2D::create`], plus `argument endAngle is invalid` when the angles give no
    /// sweep (equal or non-finite).
    pub fn create(
        center: Point2,
        major_axis: Vector2,
        major_radius: f64,
        minor_radius: f64,
        start_angle: f64,
        end_angle: f64,
    ) -> Result<Self, GeomError> {
        let e = Ellipse2D::create(center, major_axis, major_radius, minor_radius)?;
        if !arc_angles_are_valid(start_angle, end_angle) {
            return invalid("argument endAngle is invalid");
        }
        Ok(Self {
            center: e.center,
            major_axis: e.major_axis,
            major_radius,
            minor_radius,
            start_angle,
            end_angle,
            clockwise: false,
        })
    }

    /// The curve type.
    #[inline]
    #[must_use]
    pub fn curve_type(&self) -> Curve2DType {
        Curve2DType::EllipticalArc2D
    }

    /// Start angle (eccentric angle from the major axis).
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

    /// End angle (eccentric angle from the major axis).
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

    /// True when the arc runs clockwise (only after a mirroring transform).
    #[inline]
    #[must_use]
    pub fn is_clockwise(&self) -> bool {
        self.clockwise
    }

    /// True when the two radii are exactly equal, or when the points obtained by translating
    /// the centre along the major axis by each radius agree within
    /// [`IS_CIRCULAR_TOLERANCE`](crate::conventions::IS_CIRCULAR_TOLERANCE). The exact-radius
    /// check comes first: the translated-point comparison overflows to NaN for very large
    /// radii. Otherwise the two translated points are compared rather than the radii, so
    /// with a far centre the points can round to the same coordinates even when the radius
    /// difference exceeds the tolerance.
    #[inline]
    #[must_use]
    pub fn is_circular(&self) -> bool {
        if self.major_radius == self.minor_radius {
            return true;
        }
        let major_point = self.center + self.major_axis * self.major_radius;
        let minor_point = self.center + self.major_axis * self.minor_radius;
        major_point.distance_to(minor_point) <= IS_CIRCULAR_TOLERANCE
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

    /// `(center, majorAxis, majorRadius, minorRadius, startAngle, endAngle)`.
    #[inline]
    #[must_use]
    pub fn get_data(&self) -> (Point2, Vector2, f64, f64, f64, f64) {
        (
            self.center,
            self.major_axis,
            self.major_radius,
            self.minor_radius,
            self.start_angle,
            self.end_angle,
        )
    }

    /// Replaces the whole definition (same rules as [`create`](Self::create)); the arc becomes
    /// counter-clockwise.
    ///
    /// # Errors
    /// As [`create`](Self::create); unchanged on error.
    pub fn set(
        &mut self,
        center: Point2,
        major_axis: Vector2,
        major_radius: f64,
        minor_radius: f64,
        start_angle: f64,
        end_angle: f64,
    ) -> Result<(), GeomError> {
        *self = Self::create(
            center,
            major_axis,
            major_radius,
            minor_radius,
            start_angle,
            end_angle,
        )?;
        Ok(())
    }

    /// Applies a similarity transform. The angles are relative to the major axis, which turns
    /// with the transform, so they are unchanged; a mirror only flips `is_clockwise` (the
    /// conic's negated minor-axis term carries the direction).
    ///
    /// # Errors
    /// `argument matrix is invalid` for a non-affine matrix, a non-uniform scale or a shear, or
    /// one whose result is not finite; unchanged on error.
    pub fn transform_by(&mut self, matrix: &Matrix3) -> Result<(), GeomError> {
        let t = transformed_frame(
            matrix,
            self.center,
            self.major_axis,
            self.major_radius,
            self.minor_radius,
        )?;
        (
            self.center,
            self.major_axis,
            self.major_radius,
            self.minor_radius,
        ) = (t.center, t.major_axis, t.major_radius, t.minor_radius);
        if t.mirror {
            self.clockwise = !self.clockwise;
        }
        Ok(())
    }

    #[inline]
    pub(crate) fn conic(&self) -> Conic<Point2> {
        let b = if self.clockwise {
            -self.minor_radius
        } else {
            self.minor_radius
        };
        Conic {
            center: self.center,
            a: self.major_axis * self.major_radius,
            b: perp(self.major_axis) * b,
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
}

conic_evaluator!(EllipticalArc2D, Point2, Vector2, major_radius);

#[cfg(test)]
mod tests {
    use super::*;
    use cw_math::eval::CurveEvaluator;
    use std::f64::consts::{FRAC_PI_2, PI};

    fn close(a: Point2, b: Point2) -> bool {
        a.distance_to(b) < 1e-12
    }

    #[test]
    fn ellipse() {
        let e = Ellipse2D::create(Point2::new(1.0, 1.0), Vector2::new(0.0, 2.0), 3.0, 1.0).unwrap();
        assert_eq!(e.major_axis(), Vector2::Y);
        assert!(close(e.point_at(0.0).unwrap(), Point2::new(1.0, 4.0)));
        assert!(close(e.point_at(FRAC_PI_2).unwrap(), Point2::new(0.0, 1.0)));
        let (_, k) = e.curvature(0.0).unwrap();
        assert!((k - 3.0).abs() < 1e-12);
        let t = e.parameter_at_point(Point2::new(-5.0, 1.0)).unwrap();
        assert!((t - FRAC_PI_2).abs() < 1e-15);
        assert_eq!(
            Ellipse2D::create(Point2::ORIGIN, Vector2::ZERO, 2.0, 1.0).unwrap_err(),
            GeomError::InvalidArgument("argument majorAxis is invalid")
        );
        assert_eq!(
            Ellipse2D::create(Point2::ORIGIN, Vector2::X, 1.0, 2.0).unwrap_err(),
            GeomError::InvalidArgument("argument minorRadius is invalid")
        );
        assert_eq!(
            Ellipse2D::create(Point2::ORIGIN, Vector2::X, -1.0, 2.0).unwrap_err(),
            GeomError::InvalidArgument("argument majorRadius is invalid")
        );
        let mut e2 = e;
        assert_eq!(
            e2.set_major_axis(Vector2::ZERO).unwrap_err(),
            GeomError::InvalidArgument("argument value is invalid")
        );
        assert!(e2.set_minor_radius(4.0).is_err());
        assert_eq!(e2, e);
        // Perimeter of a circle-like ellipse equals the circle's.
        let c = Ellipse2D::create(Point2::ORIGIN, Vector2::X, 2.0, 2.0).unwrap();
        assert!((c.length_between(0.0, TAU).unwrap() - 4.0 * PI).abs() < 1e-12);
        // Numeric perimeter of a 2:1 ellipse (reference value 9.688448220547676).
        let f = Ellipse2D::create(Point2::ORIGIN, Vector2::X, 2.0, 1.0).unwrap();
        // The adaptive integral stops at a relative accuracy of about 1e-10.
        assert!((f.length_between(0.0, TAU).unwrap() - 9.688_448_220_547_676).abs() < 1e-9);
    }

    #[test]
    fn elliptical_arc() {
        let a =
            EllipticalArc2D::create(Point2::ORIGIN, Vector2::X, 2.0, 1.0, 0.0, FRAC_PI_2).unwrap();
        assert!(!a.is_clockwise());
        assert!(!a.is_circular());
        assert!(close(a.start_point(), Point2::new(2.0, 0.0)));
        assert!(close(a.end_point(), Point2::new(0.0, 1.0)));
        assert_eq!(
            EllipticalArc2D::create(Point2::ORIGIN, Vector2::X, 2.0, 1.0, 1.0, 1.0).unwrap_err(),
            GeomError::InvalidArgument("argument endAngle is invalid")
        );
        let mut m = a;
        let mut mirror = Matrix3::IDENTITY;
        mirror.m[1][1] = -1.0;
        m.transform_by(&mirror).unwrap();
        assert!(m.is_clockwise());
        assert!(close(m.start_point(), Point2::new(2.0, 0.0)));
        assert!(close(m.end_point(), Point2::new(0.0, -1.0)));
        assert!(close(
            m.point_at(PI / 4.0).unwrap(),
            Point2::new(2.0 * (PI / 4.0).cos(), -(PI / 4.0).sin())
        ));
        let circ = EllipticalArc2D::create(Point2::ORIGIN, Vector2::X, 1.0, 1.0, 0.0, 1.0).unwrap();
        assert!(circ.is_circular());
        // Closest point outside the arc picks the nearer end.
        let t = a.parameter_at_point(Point2::new(-3.0, -0.1)).unwrap();
        assert_eq!(t, FRAC_PI_2);
    }
}
