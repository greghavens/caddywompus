//! 3D ellipses and elliptical arcs.

use std::f64::consts::TAU;

use cw_math::{Interval, Matrix4, Point3, Vector3};

use crate::conic::Conic;
use crate::conic_eval::conic_evaluator;
use crate::conventions::{
    arc_end_angle, circle_radius, circle_radius_flips_reference, ellipse_set_radii,
    ellipse_setter_value_is_valid,
};
use crate::curve3d::circular::{circular_frame3, curve_frame};
use crate::error::{GeomError, invalid};
use crate::types::Curve3DType;
use crate::util::map_conic_frame3;

/// The frame an ellipse factory stores (see
/// [`curve_frame`](crate::curve3d::circular::curve_frame)), with the major axis
/// negated for a negative major radius and the minor axis for a negative minor radius; the
/// normal is the major axis crossed with the minor, so one negative radius flips it.
/// Nothing is rejected; the radii are never swapped.
fn ellipse_frame(
    normal: Vector3,
    major_axis: Vector3,
    major_radius: f64,
    minor_radius: f64,
) -> (Vector3, Vector3, Vector3) {
    let (_, x, y) = curve_frame(normal, major_axis);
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
    (x.cross(y), x, y)
}

/// Members shared by the two 3D elliptical types (fields `center`, `normal`, `x` (major
/// axis), `y` (minor axis), `major_radius`, `minor_radius`).
macro_rules! elliptical3d_common {
    ($T:ident) => {
        impl $T {
            /// Centre.
            #[inline]
            #[must_use]
            pub fn center(&self) -> Point3 {
                self.center
            }

            /// Replaces the centre (any point is accepted).
            ///
            /// # Errors
            /// None; the `Result` keeps the setter shape.
            pub fn set_center(&mut self, value: Point3) -> Result<(), GeomError> {
                self.center = value;
                Ok(())
            }

            /// Normal (unit unless given with a length of `1e-12` or less; changed only
            /// through `set` and transforms).
            #[inline]
            #[must_use]
            pub fn normal(&self) -> Vector3 {
                self.normal
            }

            /// Major-axis direction.
            #[inline]
            #[must_use]
            pub fn major_axis(&self) -> Vector3 {
                self.x
            }

            /// Minor-axis direction.
            #[inline]
            #[must_use]
            pub fn minor_axis(&self) -> Vector3 {
                self.y
            }

            /// Replaces the major-axis direction: the major axis is the value and the minor
            /// axis `normal × value` (the current normal), each normalised when longer than
            /// `1e-12`; the normal becomes major × minor. Any vector is accepted: a zero value
            /// gives a zero frame and a zero normal.
            ///
            /// # Errors
            /// None; the `Result` keeps the setter shape.
            pub fn set_major_axis(&mut self, value: Vector3) -> Result<(), GeomError> {
                let (n, x, y) = curve_frame(self.normal, value);
                self.normal = n;
                self.x = x;
                self.y = y;
                Ok(())
            }

            /// Major radius.
            #[inline]
            #[must_use]
            pub fn major_radius(&self) -> f64 {
                self.major_radius
            }

            /// Replaces the major radius. The only check is the value itself: negative or NaN
            /// is rejected before anything changes, so a rejected call leaves the curve
            /// unchanged; zero and `+∞` are accepted and stored as given.
            ///
            /// # Errors
            /// `argument value is invalid` (naming the setter's value) for a negative or NaN
            /// value.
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

            /// Replaces the minor radius (it may exceed the major radius). The only check is the
            /// value itself: negative or NaN is rejected before anything changes, so a rejected
            /// call leaves the curve unchanged; zero and `+∞` are accepted and stored as given.
            ///
            /// # Errors
            /// `argument value is invalid` (naming the setter's value) for a negative or NaN
            /// value.
            pub fn set_minor_radius(&mut self, value: f64) -> Result<(), GeomError> {
                if !ellipse_setter_value_is_valid(value) {
                    return invalid("argument value is invalid");
                }
                self.minor_radius = value;
                Ok(())
            }

            /// Applies any matrix: the result is the exact image (the frame is mapped and
            /// divided by the length `L` of the mapped major axis, both radii are multiplied
            /// by `L`, the angles are kept; the normal becomes the cross product of the mapped
            /// axes, not scaled again, so a mirror flips it).
            ///
            /// # Errors
            /// None; the `Result` keeps the transform shape.
            pub fn transform_by(&mut self, matrix: &Matrix4) -> Result<(), GeomError> {
                let (center, x, y, l) = map_conic_frame3(matrix, self.center, self.x, self.y);
                self.center = center;
                self.x = x;
                self.y = y;
                self.normal = x.cross(y);
                self.major_radius *= l;
                self.minor_radius *= l;
                Ok(())
            }

            #[inline]
            pub(crate) fn conic(&self) -> Conic<Point3> {
                Conic {
                    center: self.center,
                    a: self.x * self.major_radius,
                    b: self.y * self.minor_radius,
                }
            }

            #[inline]
            fn circle_radius(&self) -> Option<f64> {
                (circular_frame3(self.x, self.y) && self.major_radius == self.minor_radius)
                    .then_some(self.major_radius)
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
    x: Vector3,
    y: Vector3,
    major_radius: f64,
    minor_radius: f64,
    /// Start of the parameter range (the range is one turn from it; `−π` for a plane
    /// section, 0 otherwise).
    start: f64,
}

elliptical3d_common!(Ellipse3D);

impl Ellipse3D {
    /// Creates the ellipse. Nothing is rejected: the normal and the major axis (projected onto
    /// the plane) are normalised when longer than `1e-12`, the radii are stored as absolute
    /// values (a negative radius negates its axis) and never swapped.
    ///
    /// # Errors
    /// None; the `Result` keeps the factory shape.
    pub fn create(
        center: Point3,
        normal: Vector3,
        major_axis: Vector3,
        major_radius: f64,
        minor_radius: f64,
    ) -> Result<Self, GeomError> {
        let (normal, x, y) = ellipse_frame(normal, major_axis, major_radius, minor_radius);
        Ok(Self {
            center,
            normal,
            x,
            y,
            major_radius: circle_radius(major_radius),
            minor_radius: circle_radius(minor_radius),
            start: 0.0,
        })
    }

    /// The ellipse with exactly the given frame: `normal`, major axis `x`, minor axis `y` and
    /// the radii are stored unchanged, with no normalising or re-derivation. For callers that
    /// have built the frame themselves to the reference's rounding.
    #[must_use]
    pub fn from_frame(
        center: Point3,
        normal: Vector3,
        x: Vector3,
        y: Vector3,
        major_radius: f64,
        minor_radius: f64,
    ) -> Self {
        Self {
            center,
            normal,
            x,
            y,
            major_radius,
            minor_radius,
            start: 0.0,
        }
    }

    /// The same ellipse with its parameter range starting at `start`.
    #[inline]
    pub(crate) fn with_range_start(mut self, start: f64) -> Self {
        self.start = start;
        self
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
            self.x,
            self.major_radius,
            self.minor_radius,
        )
    }

    /// Replaces the whole definition.
    ///
    /// # Errors
    /// `argument majorRadius is invalid` / `argument minorRadius is invalid` (see
    /// [`ellipse_set_radii`](crate::conventions::ellipse_set_radii)); unchanged on error.
    pub fn set(
        &mut self,
        center: Point3,
        normal: Vector3,
        major_axis: Vector3,
        major_radius: f64,
        minor_radius: f64,
    ) -> Result<(), GeomError> {
        ellipse_set_radii(major_radius, minor_radius)?;
        *self = Self::create(center, normal, major_axis, major_radius, minor_radius)?;
        Ok(())
    }

    #[inline]
    fn param_range(&self) -> Interval {
        Interval::new(self.start, self.start + TAU)
    }

    #[inline]
    fn is_full(&self) -> bool {
        true
    }
}

conic_evaluator!(Ellipse3D, Point3, Vector3, major_radius);

/// A 3D elliptical arc (Fusion's `EllipticalArc3D`).
///
/// Angles are eccentric angles from the major axis, right-handed about the normal; the arc runs
/// from the start angle to the end angle in that sense. The start angle is stored as given and
/// the end angle lifted by whole turns to at least the start. Parameterisation as for
/// [`Ellipse3D`] over `[start, end]`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct EllipticalArc3D {
    center: Point3,
    normal: Vector3,
    x: Vector3,
    y: Vector3,
    major_radius: f64,
    minor_radius: f64,
    start_angle: f64,
    end_angle: f64,
}

elliptical3d_common!(EllipticalArc3D);

impl EllipticalArc3D {
    /// Creates the arc. Nothing is rejected (as [`Ellipse3D::create`]; the angles are not
    /// checked).
    ///
    /// # Errors
    /// None; the `Result` keeps the factory shape.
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
        let e = Ellipse3D::create(center, normal, major_axis, major_radius, minor_radius)?;
        Ok(Self {
            center,
            normal: e.normal,
            x: e.x,
            y: e.y,
            major_radius: e.major_radius,
            minor_radius: e.minor_radius,
            start_angle,
            end_angle: arc_end_angle(start_angle, end_angle),
        })
    }

    /// The arc with exactly the given frame (as [`Ellipse3D::from_frame`]); the end angle
    /// is lifted to at least the start angle.
    #[allow(clippy::too_many_arguments)]
    #[must_use]
    pub fn from_frame(
        center: Point3,
        normal: Vector3,
        x: Vector3,
        y: Vector3,
        major_radius: f64,
        minor_radius: f64,
        start_angle: f64,
        end_angle: f64,
    ) -> Self {
        Self {
            center,
            normal,
            x,
            y,
            major_radius,
            minor_radius,
            start_angle,
            end_angle: arc_end_angle(start_angle, end_angle),
        }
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

    /// End angle.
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

    /// The swept angle (non-negative).
    #[inline]
    #[must_use]
    pub fn sweep(&self) -> f64 {
        self.end_angle - self.start_angle
    }

    /// `(center, normal, majorAxis, majorRadius, minorRadius, startAngle, endAngle)`.
    #[inline]
    #[must_use]
    pub fn get_data(&self) -> (Point3, Vector3, Vector3, f64, f64, f64, f64) {
        (
            self.center,
            self.normal,
            self.x,
            self.major_radius,
            self.minor_radius,
            self.start_angle,
            self.end_angle,
        )
    }

    /// Replaces the whole definition.
    ///
    /// # Errors
    /// As [`Ellipse3D::set`]; unchanged on error.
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
        ellipse_set_radii(major_radius, minor_radius)?;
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
        Interval::new(self.start_angle, self.end_angle)
    }

    #[inline]
    fn is_full(&self) -> bool {
        false
    }
}

conic_evaluator!(EllipticalArc3D, Point3, Vector3, major_radius);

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
        // Nothing is rejected by the factory: a tilted major axis is kept and the normal
        // tilts to stay perpendicular to it, and the minor radius may exceed the major radius.
        let m = Vector3::new(0.0, 1.0, 1.0);
        let p = Ellipse3D::create(Point3::ORIGIN, Vector3::Z, m, 2.0, 1.0).unwrap();
        assert!((p.major_axis() - m.normalized()).length() < 1e-15);
        assert!((p.normal() - Vector3::new(0.0, -1.0, 1.0).normalized()).length() < 1e-15);
        let swapped = Ellipse3D::create(Point3::ORIGIN, Vector3::Z, Vector3::X, 1.0, 2.0).unwrap();
        assert_eq!((swapped.major_radius(), swapped.minor_radius()), (1.0, 2.0));
        let mut g = e;
        assert_eq!(
            g.set(Point3::ORIGIN, Vector3::Z, Vector3::X, -1.0, 1.0)
                .unwrap_err(),
            GeomError::InvalidArgument("argument majorRadius is invalid")
        );
        assert_eq!(g, e);
        let t = e.parameter_at_point(Point3::new(0.0, -7.0, 3.0)).unwrap();
        assert!((t - PI).abs() < 1e-15);
        let mut f = e;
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
        let z = EllipticalArc3D::create(Point3::ORIGIN, Vector3::Z, Vector3::X, 2.0, 1.0, 1.0, 1.0)
            .unwrap();
        assert_eq!(z.sweep(), 0.0);
        let mut s = z;
        assert!(s.set_end_angle(-1.0).is_err());
        assert_eq!(s, z);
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
