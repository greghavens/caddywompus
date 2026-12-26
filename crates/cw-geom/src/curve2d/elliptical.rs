//! 2D ellipses and elliptical arcs.

use std::f64::consts::TAU;

use cw_math::{Interval, Matrix3, Point2, Vector2};

use crate::conic::Conic;
use crate::conic_eval::conic_evaluator;
use crate::conventions::{
    IS_CIRCULAR_TOLERANCE, arc_end_angle, circle_radius, circle_radius_flips_reference,
    ellipse_set_radii, ellipse_setter_value_is_valid,
};
use crate::error::{GeomError, invalid};
use crate::types::Curve2DType;
use crate::util::{guarded_unit2, map_conic_frame2, perp};

/// The frame and radii an ellipse factory stores: the major axis normalised when longer than
/// `1e-12` (kept as given otherwise, a zero axis included), the minor axis its
/// counter-clockwise quarter turn, the radii as absolute values with the matching axis negated
/// for a negative radius. Nothing is rejected; the radii are never swapped.
fn frame(major_axis: Vector2, major_radius: f64, minor_radius: f64) -> (Vector2, Vector2) {
    let x = guarded_unit2(major_axis);
    let y = perp(x);
    let x = if circle_radius_flips_reference(major_radius) {
        -x
    } else {
        x
    };
    let y = if circle_radius_flips_reference(minor_radius) {
        -y
    } else {
        y
    };
    (x, y)
}

/// Members shared by the two elliptical types (fields `center`, `x` (major-axis direction),
/// `y` (minor-axis direction), `major_radius`, `minor_radius`).
macro_rules! elliptical2d_common {
    ($T:ident) => {
        impl $T {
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

            /// Direction of the major axis (unit unless set to a vector of length `1e-12` or
            /// less).
            #[inline]
            #[must_use]
            pub fn major_axis(&self) -> Vector2 {
                self.x
            }

            /// Replaces the major-axis direction (normalised when longer than `1e-12`; a zero
            /// vector is accepted). The minor axis becomes its quarter turn in the curve's
            /// current sense of rotation.
            ///
            /// # Errors
            /// None; the `Result` keeps the setter shape.
            pub fn set_major_axis(&mut self, value: Vector2) -> Result<(), GeomError> {
                let clockwise = self.x.cross(self.y) < 0.0;
                self.x = guarded_unit2(value);
                self.y = if clockwise {
                    -perp(self.x)
                } else {
                    perp(self.x)
                };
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
            /// `argument value is invalid` for a negative or NaN value (see
            /// [`ellipse_setter_value_is_valid`](crate::conventions::ellipse_setter_value_is_valid)).
            pub fn set_major_radius(&mut self, value: f64) -> Result<(), GeomError> {
                if !ellipse_setter_value_is_valid(value) {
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

            /// Replaces the minor radius (it may exceed the major radius).
            ///
            /// # Errors
            /// `argument value is invalid` for a negative or NaN value.
            pub fn set_minor_radius(&mut self, value: f64) -> Result<(), GeomError> {
                if !ellipse_setter_value_is_valid(value) {
                    return invalid("argument value is invalid");
                }
                self.minor_radius = value;
                Ok(())
            }

            /// True when the curve runs clockwise (only after a mirroring transform or for a
            /// negative radius).
            #[inline]
            #[must_use]
            pub fn is_clockwise(&self) -> bool {
                self.x.cross(self.y) < 0.0
            }

            /// Applies any matrix: the result is the exact image (the frame is mapped and
            /// divided by the length `L` of the mapped major axis, both radii are multiplied
            /// by `L`, the angles are kept; a mirror reverses the sense).
            ///
            /// # Errors
            /// None; the `Result` keeps the transform shape.
            pub fn transform_by(&mut self, matrix: &Matrix3) -> Result<(), GeomError> {
                let (center, x, y, l) = map_conic_frame2(matrix, self.center, self.x, self.y);
                self.center = center;
                self.x = x;
                self.y = y;
                self.major_radius *= l;
                self.minor_radius *= l;
                Ok(())
            }

            #[inline]
            pub(crate) fn conic(&self) -> Conic<Point2> {
                Conic {
                    center: self.center,
                    a: self.x * self.major_radius,
                    b: self.y * self.minor_radius,
                }
            }

            #[inline]
            fn circle_radius(&self) -> Option<f64> {
                let tol = 1e-12;
                let orthonormal = (self.x.length() - 1.0).abs() <= tol
                    && (self.y.length() - 1.0).abs() <= tol
                    && self.x.dot(self.y).abs() <= tol;
                (orthonormal && self.major_radius == self.minor_radius).then_some(self.major_radius)
            }
        }
    };
}

/// A full 2D ellipse (Fusion's `Ellipse2D`).
///
/// Parameterisation (eccentric angle from the major axis):
/// `C(t) = center + a·cos t·M + b·sin t·N` for `t ∈ [0, 2π]`, where `M` is the major axis and
/// `N` its counter-clockwise quarter turn; the curve is periodic. A transform maps the frame,
/// so a mirrored ellipse runs clockwise; [`set`](Self::set) restores the default.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Ellipse2D {
    center: Point2,
    x: Vector2,
    y: Vector2,
    major_radius: f64,
    minor_radius: f64,
}

elliptical2d_common!(Ellipse2D);

impl Ellipse2D {
    /// Creates the ellipse. Nothing is rejected: the major axis is normalised when longer than
    /// `1e-12`, the radii are stored as absolute values (a negative radius negates its axis)
    /// and never swapped, so the minor radius may exceed the major radius.
    ///
    /// # Errors
    /// None; the `Result` keeps the factory shape.
    pub fn create(
        center: Point2,
        major_axis: Vector2,
        major_radius: f64,
        minor_radius: f64,
    ) -> Result<Self, GeomError> {
        let (x, y) = frame(major_axis, major_radius, minor_radius);
        Ok(Self {
            center,
            x,
            y,
            major_radius: circle_radius(major_radius),
            minor_radius: circle_radius(minor_radius),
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
        (self.center, self.x, self.major_radius, self.minor_radius)
    }

    /// Replaces the whole definition.
    ///
    /// # Errors
    /// `argument majorRadius is invalid` / `argument minorRadius is invalid` (see
    /// [`ellipse_set_radii`](crate::conventions::ellipse_set_radii)); unchanged on error.
    pub fn set(
        &mut self,
        center: Point2,
        major_axis: Vector2,
        major_radius: f64,
        minor_radius: f64,
    ) -> Result<(), GeomError> {
        ellipse_set_radii(major_radius, minor_radius)?;
        *self = Self::create(center, major_axis, major_radius, minor_radius)?;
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

conic_evaluator!(Ellipse2D, Point2, Vector2, major_radius);

/// A 2D elliptical arc (Fusion's `EllipticalArc2D`).
///
/// The angles are eccentric angles from the major axis. An arc made by
/// [`create`](Self::create) runs counter-clockwise from the start angle to the end angle; a
/// mirroring transform makes it clockwise, keeping the stored angles and flipping only the
/// minor axis. The start angle is stored as given and the end angle lifted by whole turns to
/// at least the start (see [`arc_end_angle`](crate::conventions::arc_end_angle));
/// parameterisation as for [`Ellipse2D`] over `[start, end]`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct EllipticalArc2D {
    center: Point2,
    x: Vector2,
    y: Vector2,
    major_radius: f64,
    minor_radius: f64,
    start_angle: f64,
    end_angle: f64,
}

elliptical2d_common!(EllipticalArc2D);

impl EllipticalArc2D {
    /// Creates the arc (counter-clockwise from `start_angle` to `end_angle`). Nothing is
    /// rejected (as [`Ellipse2D::create`]; the angles are not checked).
    ///
    /// # Errors
    /// None; the `Result` keeps the factory shape.
    pub fn create(
        center: Point2,
        major_axis: Vector2,
        major_radius: f64,
        minor_radius: f64,
        start_angle: f64,
        end_angle: f64,
    ) -> Result<Self, GeomError> {
        let e = Ellipse2D::create(center, major_axis, major_radius, minor_radius)?;
        Ok(Self {
            center: e.center,
            x: e.x,
            y: e.y,
            major_radius: e.major_radius,
            minor_radius: e.minor_radius,
            start_angle,
            end_angle: arc_end_angle(start_angle, end_angle),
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

    /// Replaces the start angle; the end angle is lifted again to at least the new start.
    ///
    /// # Errors
    /// `argument value is invalid` for a negative or NaN angle.
    pub fn set_start_angle(&mut self, value: f64) -> Result<(), GeomError> {
        if !ellipse_setter_value_is_valid(value) {
            return invalid("argument value is invalid");
        }
        self.start_angle = value;
        self.end_angle = arc_end_angle(value, self.end_angle);
        Ok(())
    }

    /// End angle (eccentric angle from the major axis).
    #[inline]
    #[must_use]
    pub fn end_angle(&self) -> f64 {
        self.end_angle
    }

    /// Replaces the end angle (lifted to at least the start angle).
    ///
    /// # Errors
    /// `argument value is invalid` for a negative or NaN angle.
    pub fn set_end_angle(&mut self, value: f64) -> Result<(), GeomError> {
        if !ellipse_setter_value_is_valid(value) {
            return invalid("argument value is invalid");
        }
        self.end_angle = arc_end_angle(self.start_angle, value);
        Ok(())
    }

    /// True when the points obtained by translating the centre along the major axis by each
    /// radius have a squared distance of at most the square of
    /// [`IS_CIRCULAR_TOLERANCE`](crate::conventions::IS_CIRCULAR_TOLERANCE) (inclusive). The
    /// translated points are compared, not the radii, so with a far centre the points can
    /// round to the same coordinates even when the radius difference exceeds the tolerance,
    /// and points that overflow compare as NaN and read not circular.
    #[inline]
    #[must_use]
    pub fn is_circular(&self) -> bool {
        let major_point = self.center + self.x * self.major_radius;
        let minor_point = self.center + self.x * self.minor_radius;
        major_point.distance_squared_to(minor_point)
            <= IS_CIRCULAR_TOLERANCE * IS_CIRCULAR_TOLERANCE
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

    /// `(center, majorAxis, majorRadius, minorRadius, startAngle, endAngle)` — without the
    /// sense of rotation, so `set` with these values gives the counter-clockwise arc.
    #[inline]
    #[must_use]
    pub fn get_data(&self) -> (Point2, Vector2, f64, f64, f64, f64) {
        (
            self.center,
            self.x,
            self.major_radius,
            self.minor_radius,
            self.start_angle,
            self.end_angle,
        )
    }

    /// Replaces the whole definition; the arc becomes counter-clockwise.
    ///
    /// # Errors
    /// As [`Ellipse2D::set`]; unchanged on error.
    pub fn set(
        &mut self,
        center: Point2,
        major_axis: Vector2,
        major_radius: f64,
        minor_radius: f64,
        start_angle: f64,
        end_angle: f64,
    ) -> Result<(), GeomError> {
        ellipse_set_radii(major_radius, minor_radius)?;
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

    #[inline]
    fn param_range(&self) -> Interval {
        Interval::new(self.start_angle, self.end_angle)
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
        // Nothing is rejected by the factory; the radii are never swapped.
        let z = Ellipse2D::create(Point2::ORIGIN, Vector2::ZERO, 2.0, 1.0).unwrap();
        assert_eq!(z.major_axis(), Vector2::ZERO);
        let swapped = Ellipse2D::create(Point2::ORIGIN, Vector2::X, 1.0, 2.0).unwrap();
        assert_eq!(swapped.get_data(), (Point2::ORIGIN, Vector2::X, 1.0, 2.0));
        let neg = Ellipse2D::create(Point2::ORIGIN, Vector2::X, -2.0, 1.0).unwrap();
        assert_eq!(neg.major_radius(), 2.0);
        assert!(close(neg.point_at(0.0).unwrap(), Point2::new(-2.0, 0.0)));
        // `set` and the setters check the radii.
        let mut e2 = e;
        assert_eq!(
            e2.set(Point2::ORIGIN, Vector2::X, -1.0, 1.0).unwrap_err(),
            GeomError::InvalidArgument("argument majorRadius is invalid")
        );
        assert_eq!(
            e2.set(Point2::ORIGIN, Vector2::X, 1.0, -1.0).unwrap_err(),
            GeomError::InvalidArgument("argument minorRadius is invalid")
        );
        assert_eq!(
            e2.set_major_radius(-1.0).unwrap_err(),
            GeomError::InvalidArgument("argument value is invalid")
        );
        assert!(e2.set_minor_radius(f64::NAN).is_err());
        assert_eq!(e2, e);
        e2.set_major_axis(Vector2::ZERO).unwrap();
        assert_eq!(e2.major_axis(), Vector2::ZERO);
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
        let z = EllipticalArc2D::create(Point2::ORIGIN, Vector2::X, 2.0, 1.0, 1.0, 1.0).unwrap();
        assert_eq!(z.start_point(), z.end_point());
        let lifted =
            EllipticalArc2D::create(Point2::ORIGIN, Vector2::X, 2.0, 1.0, 5.9, 0.3).unwrap();
        assert_eq!(lifted.end_angle(), 0.3 + TAU);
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
        // Points that overflow read not circular.
        let huge =
            EllipticalArc2D::create(Point2::new(1e308, 0.0), Vector2::X, 1e308, 1e308, 0.0, 1.0)
                .unwrap();
        assert!(!huge.is_circular());
        // The angle setters reject negative or NaN values.
        let mut s = a;
        assert_eq!(
            s.set_start_angle(-0.1).unwrap_err(),
            GeomError::InvalidArgument("argument value is invalid")
        );
        assert!(s.set_end_angle(f64::NAN).is_err());
        assert_eq!(s, a);
        // Closest point outside the arc picks the nearer end.
        let t = a.parameter_at_point(Point2::new(-3.0, -0.1)).unwrap();
        assert_eq!(t, FRAC_PI_2);
    }
}
