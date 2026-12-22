//! Numeric conventions shared by the geometry types: the argument rules of the factories and
//! setters, parameter origins and ranges, transform tolerances, stroke counts, the layouts of
//! derived NURBS curves and the tolerances of the intersections.
//!
//! Each rule lives in one named function or constant so every type applies it the same way.

use std::f64::consts::{FRAC_PI_2, PI, TAU};

use cw_math::{Point2, Point3, Tolerance, Vector3};

use crate::error::GeomError;
use crate::util::unit_scaled3;

// ----- radii -----

/// The radius a circular or elliptical curve stores for a requested radius: the factories,
/// `set` and the radius setters of circles, arcs and ellipses never reject a radius; they
/// store its absolute value (0 reads 0, −1 reads +1, −∞ reads +∞, NaN stays NaN).
#[inline]
#[must_use]
pub fn circle_radius(radius: f64) -> f64 {
    radius.abs()
}

/// True when a requested radius turns the curve's frame by half a turn: a negative radius
/// (−∞ included, NaN never) negates both frame axes, so parameter 0 moves to the opposite
/// side. This holds for the `Circle2D` and `Arc2D` factories, `set` and radius setters, the
/// `Circle3D` and `Arc3D` radius setters and the ellipse factories (for each radius, its
/// own axis); the `Circle3D` factory and `set` take the absolute value without turning.
#[inline]
#[must_use]
pub fn circle_radius_flips_reference(radius: f64) -> bool {
    radius < 0.0
}

/// The radius check of `Ellipse2D`/`Ellipse3D`/`EllipticalArc2D`/`EllipticalArc3D.set`: a
/// negative or NaN major radius names `majorRadius`, a negative or NaN minor radius
/// names `minorRadius`. The factories check nothing.
///
/// # Errors
/// As described.
#[inline]
pub fn ellipse_set_radii(major: f64, minor: f64) -> Result<(), GeomError> {
    if major < 0.0 || major.is_nan() {
        return Err(GeomError::InvalidArgument(
            "argument majorRadius is invalid",
        ));
    }
    if minor < 0.0 || minor.is_nan() {
        return Err(GeomError::InvalidArgument(
            "argument minorRadius is invalid",
        ));
    }
    Ok(())
}

/// True when the `majorRadius`/`minorRadius` setter of an ellipse or elliptical arc (and the
/// `startAngle`/`endAngle` setter of an elliptical arc) accepts `value`: anything but a
/// negative number or NaN. Rejections name `value`.
#[inline]
#[must_use]
pub fn ellipse_setter_value_is_valid(value: f64) -> bool {
    !(value < 0.0 || value.is_nan())
}

/// Length under which a three-point cross product or diameter vector counts as zero.
pub const THREE_POINT_VECTOR_TOLERANCE: f64 = 1e-12;

/// Distance under which a three-point input point counts as coinciding with the first point.
pub const THREE_POINT_POINT_TOLERANCE: f64 = 1e-10;

/// The circle the three-point factories build from a degenerate triple (see
/// [`degenerate_three_point_circle`]).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DegenerateCircle {
    /// Centre.
    pub center: Point3,
    /// Radius (0 when all three points coincide).
    pub radius: f64,
    /// Unit reference direction: from the first point along the diameter.
    pub reference: Vector3,
    /// Unit normal.
    pub normal: Vector3,
    /// True when all three points coincide.
    pub all_coincident: bool,
}

/// The rule for coincident or collinear points given to the four three-point factories
/// (`Circle2D`, `Circle3D`, `Arc2D`, `Arc3D`; 2D points sit at `z = 0`). Returns `None` when the
/// triple is regular (the circumcircle applies).
///
/// With `a = p2 − p1`, `c = p3 − p1`, `n = a × c`:
/// - `|n| > 1e-12`: regular.
/// - else if `|a| ≤ 1e-10` or `|c| ≤ 1e-10`: degenerate with `n = +Z` and `d = c` as is;
/// - else, when the cross product of the unit directions of `a` and `c` reaches `1e-12`, the
///   triple is regular after all; below it the points are collinear, `d` is the unit
///   direction of `c`, and `n = +Z` when the unit `a` has `|z| ≤ 1e-12`, otherwise the unit
///   arbitrary perpendicular of the unit `a`.
///
/// The diameter then starts at `p1`: along `d` when `|d| > 1e-12` (radius `|d|/2`, so distinct
/// collinear points always give radius 0.5), else from `p1` to `p2` when `|a| > 1e-12`, else
/// all three coincide (centre `p1`, radius 0, reference `+X`, normal `+Z`). The reference `M` is
/// the unit diameter direction and the normal is the unit `(M·n)M − n` (so `−Z` for planar
/// input); in the corner where that vector vanishes (`d` along the Z axis with `n = +Z`) the
/// unit arbitrary perpendicular of `M` stands in.
#[must_use]
pub fn degenerate_three_point_circle(
    p1: Point3,
    p2: Point3,
    p3: Point3,
) -> Option<DegenerateCircle> {
    let tol = THREE_POINT_VECTOR_TOLERANCE;
    let a = p2 - p1;
    let c = p3 - p1;
    if a.cross(c).length() > tol {
        return None;
    }
    let (n, d) =
        if a.length() <= THREE_POINT_POINT_TOLERANCE || c.length() <= THREE_POINT_POINT_TOLERANCE {
            (Vector3::Z, c)
        } else {
            let (ua, uc) = (unit_scaled3(a), unit_scaled3(c));
            if ua.cross(uc).length() >= tol {
                return None;
            }
            let n = if ua.z.abs() <= tol {
                Vector3::Z
            } else {
                unit_scaled3(ua.arbitrary_perpendicular())
            };
            (n, uc)
        };
    let (center, radius, m) = if d.length() > tol {
        (p1 + d * 0.5, 0.5 * d.length(), unit_scaled3(d))
    } else if a.length() > tol {
        (p1.midpoint(p2), 0.5 * a.length(), unit_scaled3(a))
    } else {
        return Some(DegenerateCircle {
            center: p1,
            radius: 0.0,
            reference: Vector3::X,
            normal: Vector3::Z,
            all_coincident: true,
        });
    };
    let raw = m * m.dot(n) - n;
    let normal = if raw.length() > tol {
        unit_scaled3(raw)
    } else {
        unit_scaled3(m.arbitrary_perpendicular())
    };
    Some(DegenerateCircle {
        center,
        radius,
        reference: m,
        normal,
        all_coincident: false,
    })
}

/// Tolerance of `EllipticalArc2D.isCircular`: the radii read equal when the centre translated
/// along the major axis by each radius gives two points whose squared distance is at most the
/// square of this many cm (the global point tolerance).
pub const IS_CIRCULAR_TOLERANCE: f64 = Tolerance::DEFAULT_EQUAL_POINT;

// ----- angles -----

/// The end angle an arc stores for the requested `start` and `end`: the start is kept as
/// given and the end is lifted by whole turns until it is at least the start; an end already
/// at or above the start is kept as given (a sweep above 2π stays). NaN angles are stored as
/// given.
#[inline]
#[must_use]
pub fn arc_end_angle(start: f64, end: f64) -> f64 {
    if end >= start || end.is_nan() || start.is_nan() {
        return end;
    }
    let mut e = end;
    // Whole turns one at a time, as the stored value is built; a gap of more than a million
    // turns is lifted in one step (the repeated sum and the product agree to rounding there).
    let turns = ((start - e) / TAU).floor();
    if turns > 1e6 {
        e += turns * TAU;
    }
    while e < start {
        let next = e + TAU;
        if next == e {
            break;
        }
        e = next;
    }
    e
}

/// The sweep of an arc from `start` to `end`: `arc_end_angle(start, end) − start`, so equal
/// angles give 0, a gap below zero is lifted into `[0, 2π)` and a positive gap is kept as
/// given (also above 2π).
#[inline]
#[must_use]
pub fn arc_sweep(start: f64, end: f64) -> f64 {
    arc_end_angle(start, end) - start
}

/// Reduces an angle to `[0, 2π)`.
#[inline]
#[must_use]
pub fn normalize_angle(a: f64) -> f64 {
    let r = a.rem_euclid(TAU);
    if r >= TAU { 0.0 } else { r }
}

/// Reference direction (parameter 0) of a circle or arc built from a centre and a normal, and
/// of a cylinder or cone built from an axis: the arbitrary perpendicular of the vector **as
/// given** (the rule sees the raw components, so a scaled oblique vector can select another
/// branch than its unit direction), scaled to unit length only when its length is above
/// `1e-12` and left as is otherwise. The three-point circle passes its unit normal.
#[inline]
#[must_use]
pub fn circle_reference_direction(normal: Vector3) -> Vector3 {
    guarded_unit(normal.arbitrary_perpendicular())
}

/// Reference direction (parameter `v = 0`) of a torus with the given unit axis:
/// `unit(axis × Y)`, or `unit(axis × X)` when the first cross product is shorter than 0.5.
#[inline]
#[must_use]
pub fn torus_reference_direction(axis: Vector3) -> Vector3 {
    let c = axis.cross(Vector3::Y);
    if c.length() < 0.5 {
        guarded_unit(axis.cross(Vector3::X))
    } else {
        guarded_unit(c)
    }
}

/// `v` scaled to unit length when its length is above `1e-12`, otherwise unchanged.
#[inline]
#[must_use]
pub(crate) fn guarded_unit(v: Vector3) -> Vector3 {
    if v.length() > 1e-12 {
        unit_scaled3(v)
    } else {
        v
    }
}

// ----- NURBS forms -----

/// Number of rational quadratic segments of the NURBS form (`asNurbsCurve`) of a circular or
/// elliptical curve with this sweep: 1 up to a quarter turn, 2 up to a half turn, 3 up to
/// three quarters and 4 beyond (also for a sweep above a full turn). The knots are the
/// curve's own parameters, and a full circle or ellipse gives a closed, non-periodic
/// (clamped) curve.
#[inline]
#[must_use]
pub fn conic_nurbs_segments(sweep: f64) -> usize {
    if sweep <= FRAC_PI_2 {
        1
    } else if sweep <= PI {
        2
    } else if sweep <= 1.5 * PI {
        3
    } else {
        4
    }
}

// ----- surfaces -----

/// Start of the principal period of every angular surface parameter (the angle around the
/// axis of cylinders, cones, spheres and tori, and the tube angle of tori): the range is
/// `[−π, π]`, angle 0 is the reference direction and the seam lies opposite it.
pub const SURFACE_ANGLE_START: f64 = -PI;

/// Range of a sphere's latitude parameter (`u`): `[−π/2, π/2]`.
pub const SPHERE_LATITUDE_RANGE: (f64, f64) = (-FRAC_PI_2, FRAC_PI_2);

/// Axis (pole direction) of a sphere's parameterisation: +Z.
pub const SPHERE_AXIS: Vector3 = Vector3::Z;

/// Reference direction (longitude 0) of a sphere's parameterisation: +X.
pub const SPHERE_REFERENCE: Vector3 = Vector3::X;

/// The cosine and sine a cone stores for a half-angle given to its factory (or `set`): the
/// angle's own cosine and sine. The half-angle reads back as the arcsine of the stored sine,
/// so `2` reads back `π − 2`, and the geometry follows the given angle (with a negative cosine
/// the cone narrows along its axis and its normals point inward).
#[inline]
#[must_use]
pub fn cone_angle_from_factory(half_angle: f64) -> (f64, f64) {
    let (s, c) = half_angle.sin_cos();
    (c, s)
}

/// The cosine and sine a cone stores for a half-angle given to its `halfAngle` setter: the
/// angle's cosine and sine, both negated when the sine is negative (the setter keeps the
/// orientation of the normals), so the half-angle reads back as `asin(|sin h|)`.
#[inline]
#[must_use]
pub fn cone_angle_from_setter(half_angle: f64) -> (f64, f64) {
    let (c, s) = cone_angle_from_factory(half_angle);
    if s < 0.0 { (-c, -s) } else { (c, s) }
}

// ----- transforms -----

/// Relative tolerance of the similarity test of `transformBy` on surfaces: the columns of the
/// linear part must have equal lengths and be pairwise orthogonal within this fraction of the
/// scale. A surface given any other matrix is left unchanged (the call still succeeds).
pub const UNIFORM_SCALE_RELATIVE_TOLERANCE: f64 = 1e-11;

// ----- intersections -----

/// Distance (cm) within which an intersection point is accepted and two intersection points
/// are merged into one (tangency): the global point tolerance.
pub const INTERSECTION_TOLERANCE: f64 = Tolerance::DEFAULT_EQUAL_POINT;

/// Half-width (cm) of the world box that bounds open plane sections (the branches of a
/// parabolic or hyperbolic cone section end where they leave it).
pub const SECTION_WORLD_BOX_EXTENT: f64 = 1e4;

/// Distance (cm) from the torus centre to the plane within which the plane counts as passing
/// through the centre, one of the two conditions of the analytic Villarceau section: the
/// global point tolerance.
pub const VILLARCEAU_CENTRE_TOLERANCE: f64 = Tolerance::DEFAULT_EQUAL_POINT;

/// Dimensionless tolerance on `|n_perp| - r / R` within which the plane counts as bitangent,
/// the other condition of the analytic Villarceau section; `n_perp` is the part of the unit
/// plane normal perpendicular to the torus axis.
pub const VILLARCEAU_ANGLE_TOLERANCE: f64 = 1e-12;

/// Smallest fit tolerance (cm) of a traced section curve.
pub const TRACER_MIN_FIT_TOLERANCE: f64 = 1e-6;

/// Largest fit tolerance (cm) of a traced section curve.
pub const TRACER_MAX_FIT_TOLERANCE: f64 = 1e-3;

/// Fit tolerance of a traced section curve whose interpolation points have the largest
/// curvature `max_curvature`: `max(1e-6, min(1e-3, 0.1 / max_curvature))` cm.
#[inline]
#[must_use]
pub fn tracer_fit_tolerance(max_curvature: f64) -> f64 {
    let t = if max_curvature > 0.0 {
        0.1 / max_curvature
    } else {
        TRACER_MAX_FIT_TOLERANCE
    };
    t.clamp(TRACER_MIN_FIT_TOLERANCE, TRACER_MAX_FIT_TOLERANCE)
}

// ----- point helper trait -----

/// Minimal point operations the validation helpers need, for both dimensions.
pub trait PointLike: Copy {
    /// All coordinates are finite.
    fn finite(self) -> bool;
    /// Equal under the global point tolerance.
    fn equal_under_global(self, other: Self) -> bool;
}

impl PointLike for Point2 {
    #[inline]
    fn finite(self) -> bool {
        self.x.is_finite() && self.y.is_finite()
    }
    #[inline]
    fn equal_under_global(self, other: Self) -> bool {
        self.is_equal_to(other)
    }
}

impl PointLike for Point3 {
    #[inline]
    fn finite(self) -> bool {
        self.x.is_finite() && self.y.is_finite() && self.z.is_finite()
    }
    #[inline]
    fn equal_under_global(self, other: Self) -> bool {
        self.is_equal_to(other)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sweeps() {
        assert_eq!(arc_sweep(0.0, PI), PI);
        assert_eq!(arc_sweep(0.0, TAU), TAU);
        assert_eq!(arc_sweep(0.0, 3.0 * TAU), 3.0 * TAU);
        assert_eq!(arc_sweep(1.0, 1.0), 0.0);
        assert_eq!(arc_end_angle(5.9, 0.3), 0.3 + TAU);
        assert_eq!(arc_end_angle(PI, 0.0), TAU);
        assert_eq!(arc_end_angle(0.0, -FRAC_PI_2), -FRAC_PI_2 + TAU);
        assert_eq!(arc_end_angle(0.0, -TAU), 0.0);
        assert!(arc_end_angle(0.0, f64::NAN).is_nan());
        let far = arc_end_angle(1e9, 0.0);
        assert!((1e9..1e9 + TAU).contains(&far));
    }

    #[test]
    fn references_and_cones() {
        assert_eq!(circle_reference_direction(Vector3::Z), Vector3::X);
        assert_eq!(
            circle_reference_direction(Vector3::new(0.02, 0.0, 2.0)),
            Vector3::Y
        );
        let tiny = Vector3::new(0.0, 0.0, 1e-13);
        assert_eq!(circle_reference_direction(tiny), Vector3::ZERO);
        assert_eq!(torus_reference_direction(Vector3::Z), -Vector3::X);
        assert_eq!(torus_reference_direction(Vector3::Y), -Vector3::Z);
        let (c, s) = cone_angle_from_factory(2.0);
        assert!((s.asin() - (PI - 2.0)).abs() < 1e-15 && c < 0.0);
        let (c, s) = cone_angle_from_setter(-1.0);
        assert!((s.asin() - 1.0).abs() < 1e-15 && c < 0.0);
        let (_, s) = cone_angle_from_setter(-5.0);
        assert!((s.asin() - (TAU - 5.0)).abs() < 1e-15);
    }

    #[test]
    fn validity() {
        assert_eq!(circle_radius(0.0), 0.0);
        assert_eq!(circle_radius(-1.0), 1.0);
        assert!(circle_radius(f64::NAN).is_nan());
        assert_eq!(circle_radius(f64::NEG_INFINITY), f64::INFINITY);
        assert!(circle_radius_flips_reference(f64::NEG_INFINITY));
        assert!(!circle_radius_flips_reference(f64::NAN));
        assert_eq!(
            ellipse_set_radii(-1.0, 1.0),
            Err(GeomError::InvalidArgument(
                "argument majorRadius is invalid"
            ))
        );
        assert_eq!(
            ellipse_set_radii(1.0, f64::NAN),
            Err(GeomError::InvalidArgument(
                "argument minorRadius is invalid"
            ))
        );
        assert_eq!(
            ellipse_set_radii(f64::NAN, 2.0),
            Err(GeomError::InvalidArgument(
                "argument majorRadius is invalid"
            ))
        );
        assert_eq!(ellipse_set_radii(1.0, 2.0), Ok(()));
        assert!(!ellipse_setter_value_is_valid(-0.5));
        assert!(!ellipse_setter_value_is_valid(f64::NAN));
        assert!(ellipse_setter_value_is_valid(0.0));
        let x = |v: f64| Point3::new(v, 0.0, 0.0);
        assert_eq!(
            degenerate_three_point_circle(x(0.0), Point3::new(0.0, 1.0, 0.0), x(1.0)),
            None
        );
        let d = degenerate_three_point_circle(x(0.0), x(1.0), x(3.0)).unwrap();
        assert_eq!((d.center, d.radius), (x(0.5), 0.5));
        assert_eq!((d.reference, d.normal), (Vector3::X, -Vector3::Z));
        let d = degenerate_three_point_circle(x(0.0), x(3.0), x(0.0)).unwrap();
        assert_eq!((d.center, d.radius), (x(1.5), 1.5));
        let d = degenerate_three_point_circle(x(0.0), x(0.0), x(0.0)).unwrap();
        assert!(d.all_coincident);
        assert_eq!((d.radius, d.normal), (0.0, Vector3::Z));
        assert_eq!(normalize_angle(-0.5 * PI), 1.5 * PI);
        assert_eq!(normalize_angle(TAU), 0.0);
        assert_eq!(conic_nurbs_segments(2.0), 2);
        assert_eq!(conic_nurbs_segments(7.0), 4);
        assert_eq!(tracer_fit_tolerance(1.0), 1e-3);
        assert_eq!(tracer_fit_tolerance(1e9), 1e-6);
        assert!((tracer_fit_tolerance(1000.0) - 1e-4).abs() < 1e-18);
    }
}
