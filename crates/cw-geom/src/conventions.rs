//! Behaviour choices that are not yet confirmed against Fusion.
//!
//! Every choice this crate makes where Fusion's exact behaviour is not confirmed lives here,
//! as one named function or constant, so a differential test can settle it in one place. Each
//! is listed in plain words in the crate's `UNCERTAIN.md` and has an ignored test in
//! `tests/uncertain.rs` that pins the current behaviour.

use std::f64::consts::{FRAC_PI_2, PI, TAU};

use cw_math::{Point2, Point3, Tolerance, Vector3};

use crate::util::unit_scaled3;

/// Whether a line segment whose start and end points coincide (under the global point
/// tolerance) is rejected. Current choice: rejected.
pub const LINE_REJECTS_COINCIDENT_POINTS: bool = true;

/// True when `start` and `end` can define a line segment (see
/// [`LINE_REJECTS_COINCIDENT_POINTS`]). Non-finite coordinates are always rejected.
#[inline]
#[must_use]
pub fn line_points_are_valid<P: PointLike>(start: P, end: P) -> bool {
    if !start.finite() || !end.finite() {
        return false;
    }
    !(LINE_REJECTS_COINCIDENT_POINTS && start.equal_under_global(end))
}

/// True when `radius` is a valid radius of an arc or sphere. Current choice: finite and
/// strictly positive (zero is rejected). Full circles follow [`circle_radius`] instead.
#[inline]
#[must_use]
pub fn curve_radius_is_valid(radius: f64) -> bool {
    radius.is_finite() && radius > 0.0
}

/// The radius a full circle (`Circle2D`, `Circle3D`) stores for a requested radius, or `None`
/// when it is rejected. Settled for finite inputs: the circle factories, `set` and the radius
/// setters accept zero and negative radii and store the absolute value (0 reads back 0, −1
/// reads back +1). Current choice: non-finite radii are still rejected.
#[inline]
#[must_use]
pub fn circle_radius(radius: f64) -> Option<f64> {
    radius.is_finite().then_some(radius.abs())
}

/// The two ends of the diameter that a coincident or collinear point triple gives to the
/// three-point circle and arc factories, or `None` when all three points coincide (rejected).
/// Settled for the recorded triples: on the X axis, `(0, 1, 2)` and `(0, 0, 1)` both give the
/// circle with centre `0.5·X` and radius `0.5`. Current choice generalising them: the
/// diameter runs from the first point to the second point, or to the third when the second
/// coincides with the first.
#[inline]
#[must_use]
pub fn degenerate_three_point_diameter<P: PointLike>(p1: P, p2: P, p3: P) -> Option<(P, P)> {
    if !p2.equal_under_global(p1) {
        Some((p1, p2))
    } else if !p3.equal_under_global(p1) {
        Some((p1, p3))
    } else {
        None
    }
}

/// Unit normal of a circle or arc built from a degenerate (coincident or collinear) point
/// triple whose diameter runs along `diameter`. Current choice: the arbitrary perpendicular of
/// the diameter direction, normalised, so the diameter lies in the circle's plane. The 3D arc
/// then starts at the first point (reference vector towards it from the centre) and sweeps `π`
/// to the other end of the diameter; the 2D arc runs counter-clockwise over the same half.
#[inline]
#[must_use]
pub fn degenerate_three_point_normal(diameter: Vector3) -> Vector3 {
    unit_scaled3(unit_scaled3(diameter).arbitrary_perpendicular())
}

/// True when the radii can define an ellipse or elliptical arc. Current choice: both finite
/// and strictly positive, and the minor radius not larger than the major radius (equal radii
/// are allowed). Returns `Err(true)` when the major radius is at fault and `Err(false)` when
/// the minor radius is.
///
/// # Errors
/// As described.
#[inline]
pub fn ellipse_radii_are_valid(major: f64, minor: f64) -> Result<(), bool> {
    if !(major.is_finite() && major > 0.0) {
        return Err(true);
    }
    if !(minor.is_finite() && minor > 0.0) || minor > major {
        return Err(false);
    }
    Ok(())
}

/// Tolerance of `EllipticalArc2D.isCircular`: exactly equal radii short-circuit to circular;
/// otherwise the radii read equal when the centre translated along the major axis by each
/// radius gives two points within this many cm of each other (the global point tolerance).
pub const IS_CIRCULAR_TOLERANCE: f64 = Tolerance::DEFAULT_EQUAL_POINT;

/// Angular sweep of an arc from `start` to `end`, counter-clockwise, in `[0, 2π]`.
///
/// `end − start` is reduced modulo 2π; a non-zero difference that is a whole multiple of 2π
/// gives a full turn (2π), and equal angles give 0, which the factories reject (see
/// [`arc_sweep_is_valid`]). The stored angles are kept as given (they are not normalised).
///
/// A sweep too small to change `start` in floating point (angles so large that the arc's
/// parameter interval cannot be represented) is reported as 0, so such arcs are rejected too.
#[inline]
#[must_use]
pub fn arc_sweep(start: f64, end: f64) -> f64 {
    let d = end - start;
    let s = d.rem_euclid(TAU);
    let s = if s == 0.0 && d != 0.0 { TAU } else { s };
    if start + s == start { 0.0 } else { s }
}

/// True when `start` and `end` define an arc in either sense of rotation: the
/// counter-clockwise sweep from `start` to `end` and the sweep of the mirrored angles (from
/// `−start` to `−end`, the frame angles a clockwise arc stores) are both valid (see
/// [`arc_sweep_is_valid`]).
#[inline]
#[must_use]
pub fn arc_angles_are_valid(start: f64, end: f64) -> bool {
    arc_sweep_is_valid(arc_sweep(start, end)) && arc_sweep_is_valid(arc_sweep(-start, -end))
}

/// True when an arc with this sweep is accepted. Current choice: a zero sweep (equal start
/// and end angles) is rejected, as are non-finite angles.
#[inline]
#[must_use]
pub fn arc_sweep_is_valid(sweep: f64) -> bool {
    sweep.is_finite() && sweep > 0.0
}

/// Parameter range of a 2D arc or elliptical arc.
///
/// Both directions use the angles as stored: `[start, start + sweep]`, where `sweep` is the
/// counter-clockwise sweep of the stored angles. A clockwise arc stores frame angles (the world
/// angle is the negated stored angle) and its conic form negates the second axis, so the
/// direction of rotation is carried by the conic, not by the parameter range; the range length
/// is the arc's own sweep in both directions.
#[inline]
#[must_use]
pub fn arc2d_parameter_range(start: f64, end: f64, _clockwise: bool) -> (f64, f64) {
    (start, start + arc_sweep(start, end))
}

/// World angles (radians from +X, in `[0, 2π)`) of the end points seen from `center`, as
/// returned for `Arc2D.createByThreePoints`. Current choice: each is `atan2` of the end point
/// seen from the centre, reduced to `[0, 2π)`; a clockwise arc stores their mirrors (frame
/// angles), the counter-clockwise arc stores them as given.
#[inline]
#[must_use]
pub fn three_point_arc2d_angles(center: Point2, start: Point2, end: Point2) -> (f64, f64) {
    let a = (start.y - center.y).atan2(start.x - center.x);
    let b = (end.y - center.y).atan2(end.x - center.x);
    (normalize_angle(a), normalize_angle(b))
}

/// Reference direction of an `Arc3D` built from three points. Current choice: the unit vector
/// from the centre to the first point, with a start angle of 0 and an end angle equal to the
/// sweep.
#[inline]
#[must_use]
pub fn three_point_arc3d_reference(center: Point3, first: Point3) -> Vector3 {
    (first - center).normalized()
}

/// Reference direction (parameter 0) of a circle built from a centre and a normal. Current
/// choice: the arbitrary perpendicular of the normal **as given** (the rule is applied to the
/// raw components, not to a pre-normalised direction), scaled to unit length by the scale-safe
/// helper: a normal given with a large enough length can land in a different rule branch than
/// its unit direction, and the selected perpendicular can sit below the zero-length
/// tolerance, where a guarded normalisation would leave it unchanged.
#[inline]
#[must_use]
pub fn circle_reference_direction(normal: Vector3) -> Vector3 {
    unit_scaled3(normal.arbitrary_perpendicular())
}

/// Reference direction (parameter 0) of a `Circle3D` built from three points. Current choice:
/// the arbitrary perpendicular of the normal (so the first point is not at parameter 0 in
/// general). The input form differs from the centre-and-normal constructor's: this caller
/// supplies the computed unit normal — the unit direction of `(p2 − p1) × (p3 − p1)` — so
/// normalisation precedes the rule and the raw cross product never reaches it; the
/// centre-and-normal constructor supplies the raw components as given.
#[inline]
#[must_use]
pub fn three_point_circle3d_reference(normal: Vector3) -> Vector3 {
    circle_reference_direction(normal)
}

/// Reduces an angle to `[0, 2π)`.
#[inline]
#[must_use]
pub fn normalize_angle(a: f64) -> f64 {
    let r = a.rem_euclid(TAU);
    if r >= TAU { 0.0 } else { r }
}

/// Most chords the stroker of a circle or circular arc produces. A request whose span and
/// tolerance need more (a tolerance far below the radius, or a span of many turns on a full
/// circle) fails with `EvalError::InvalidTolerance` instead of allocating without bound.
pub const MAX_STROKE_SEGMENTS: usize = 1 << 20;

/// Whether `Line3D.asInfiniteLine` normalises the direction. Current choice: no, the direction
/// is `end − start` as is.
pub const AS_INFINITE_LINE_NORMALIZES: bool = false;

// ----- NURBS forms -----

/// Knot range of the NURBS form (`asNurbsCurve`) of a circular or elliptical curve whose own
/// parameter range is `[start, end]`. Current choice: the curve's own range, so the knots at
/// the segment joints are the curve parameters (angles) of the joints and the NURBS curve
/// has the same parameter extents as the curve. (Lines are the exception: their NURBS form
/// runs over `[0, L]` with `L` the segment length, while the segment itself runs over
/// `[0, 1]`.)
///
/// The rest of the form (rational quadratic, one Bézier segment per started quarter turn,
/// interior knots of multiplicity 2, middle weights `cos(Δθ/2)`) is the standard exact
/// construction of the NURBS crate.
#[inline]
#[must_use]
pub fn conic_nurbs_knot_range(start: f64, end: f64) -> (f64, f64) {
    (start, end)
}

/// Whether the NURBS form of a full circle or ellipse is periodic. Current choice: no, it is
/// a closed (clamped) curve that starts and ends at parameter 0.
pub const CONIC_NURBS_IS_PERIODIC: bool = false;

// ----- surfaces -----

/// Start of the principal period of every angular surface parameter (the U angle around the
/// axis of cylinders, cones, spheres and tori, and the V tube angle of tori). Current choice:
/// 0, so the range is `[0, 2π]` and the seam lies along the reference direction.
pub const SURFACE_ANGLE_START: f64 = 0.0;

/// Range of the latitude parameter (V) of a sphere: `[−π/2, π/2]`, the poles being the
/// singular values.
pub const SPHERE_LATITUDE_RANGE: (f64, f64) = (-FRAC_PI_2, FRAC_PI_2);

/// Reference direction (parameter `u = 0`, the seam) of a surface of revolution with the
/// given unit axis: the arbitrary perpendicular of the axis, normalised — the same rule as
/// the circle parameter origin (item 13, still pending differential confirmation), with one
/// qualification: the surface constructors pass a unit axis, while the centre-and-normal
/// circle constructor applies the rule to the raw components as given — the three-point
/// circle constructor computes the unit normal first, so its raw cross product never
/// reaches the rule (item 13) — so the same input direction can select a different rule
/// branch before normalisation. Note this is *not* the least-parallel-axis rule the
/// plane's U direction uses: cw-geom computes the two rules separately. The returned
/// reference directions agree on every axis normal but can differ for oblique axes —
/// cw-geom's own rule behaviour: `plane_rules` records the plane side (six axis normals
/// plus a tilted normal), `surface_seams` the surface side (three axis-aligned seams),
/// the two agreeing on the axes both cover; no fixture compares the two rules on an
/// oblique axis.
#[inline]
#[must_use]
pub fn surface_reference_direction(axis: Vector3) -> Vector3 {
    axis.arbitrary_perpendicular().normalized()
}

/// Axis of a sphere's parameterisation (a sphere has no axis input): +Z, with the reference
/// direction from [`surface_reference_direction`] (+X).
pub const SPHERE_AXIS: Vector3 = Vector3::Z;

/// Whether the plane evaluator uses the unit `uDirection`/`vDirection` (true) or the stored,
/// possibly non-unit, vectors given to `createUsingDirections` (false). Current choice: unit.
pub const PLANE_EVALUATOR_USES_UNIT_DIRECTIONS: bool = true;

/// Representation of a fully unbounded parameter range. Fusion's `parametricRange` is a null
/// box for a fully unbounded surface (confirmed for the
/// plane), but `BoundingBox2` cannot represent null, and cw-math's `fusion_parametric_range`
/// encodes a direction with no finite end as `[0, 0]`. Current choice: report the degenerate
/// `[0, 0]` box, with the unbounded flags of `param_anomaly` carrying the information that
/// the range is unbounded.
pub const UNBOUNDED_PARAMETRIC_RANGE_IS_ZERO_BOX: bool = true;

/// True when `half_angle` is a valid cone half-angle. cw-geom performs no half-angle
/// validation: any value is accepted, including `0`, angles beyond `π/2` and NaN — the
/// universal acceptance rule attributed to cw-geom. The recorded factory readbacks
/// (UNCERTAIN item 6) name their inputs: a factory call with `2` returns a cone
/// whose half-angle reads back `π−2`; `0`, `−1` and `±π/2` round-trip (item 6 enumerates
/// them).
/// A zero half-angle is the cylinder of the same radii (a cylinder is a zero-half-angle cone),
/// so `0` must be accepted.
/// Current choice: accept all values; the stored angle is normalised by [`cone_half_angle_reflect`].
#[inline]
#[must_use]
pub fn cone_half_angle_is_valid(_half_angle: f64) -> bool {
    true
}

/// Normalises a cone half-angle to its canonical representative in `[−π/2, π/2]` (the
/// triangle wave of period `2π`): recorded factory readbacks are `0 → 0`, `−1 → −1`,
/// `2 → π−2` and `±π/2 → ±π/2`. cw-geom's half-angle setter takes the absolute value of its
/// argument first and then applies this reflection. For the circular cone, assigning `−1`
/// reads back `+1`. Non-finite inputs
/// (including NaN, which the acceptance above lets through) pass through unchanged and make
/// the cone unevaluable: the slope `tan` of the stored angle is then non-finite and
/// evaluation fails. Current choice: the reflection rule derived from the recorded
/// readbacks (UNCERTAIN item 6).
#[inline]
#[must_use]
pub fn cone_half_angle_reflect(half_angle: f64) -> f64 {
    if !half_angle.is_finite() {
        return half_angle;
    }
    // Reduce far-out inputs by whole periods first so the reflection loop stays short for
    // any finite argument; small inputs (the recorded ones) skip this and keep their exact
    // value.
    let mut x = half_angle;
    if x.abs() > TAU {
        x = x.rem_euclid(TAU);
    }
    // The two reductions must alternate: lifting x out of the lower band can put it above
    // the upper band (−5 lifts to 5−π, which is above π/2), so each pass rechecks both.
    loop {
        if x > FRAC_PI_2 {
            x = PI - x;
        } else if x < -FRAC_PI_2 {
            x = -PI - x;
        } else {
            break;
        }
    }
    x
}

/// Whether a torus whose minor radius exceeds its major radius (a self-intersecting spindle
/// torus) is accepted. Current choice: accepted.
pub const TORUS_ALLOWS_SPINDLE: bool = true;

// ----- transforms -----

/// Relative tolerance of the similarity test used by `transformBy` on circular and elliptical
/// geometry: the columns of the linear part must have equal lengths and be pairwise orthogonal
/// within this fraction of the scale. A matrix that fails it (non-uniform scale or shear) is
/// rejected with `argument matrix is invalid`.
pub const UNIFORM_SCALE_RELATIVE_TOLERANCE: f64 = 1e-10;

// ----- intersections -----

/// Distance (cm) within which an intersection point is accepted and two intersection points
/// are merged into one (tangency): the global point tolerance.
pub const INTERSECTION_TOLERANCE: f64 = Tolerance::DEFAULT_EQUAL_POINT;

/// Whether overlapping (coincident) geometry reports nothing (true) for intersections that
/// return points. Current choice: nothing is reported for the overlapping part.
pub const OVERLAP_REPORTS_NOTHING: bool = true;

/// Axial extent (cm) of the cap plane that bounds a parabolic or hyperbolic cone section: the
/// cap sits this far from the section's vertex, along the cone axis on the side the branch
/// opens towards. Current choice: 1e4 cm (100 m).
pub const CONE_SECTION_CAP_EXTENT: f64 = 1e4;

/// Knot range of the rational quadratic NURBS form of a parabolic or hyperbolic cone section.
/// Current choice: `[0, 1]`.
pub const CONE_SECTION_KNOT_RANGE: (f64, f64) = (0.0, 1.0);

/// Start-to-end direction of a parabolic or hyperbolic cone section: the travel chord from
/// the start point to the end point has a non-negative dot with `n_plane × N_cone` (the
/// plane normal cross the cone axis); the two ends are swapped when it is negative.
/// Current choice: yes.
pub const CONE_SECTION_DIRECTION_FOLLOWS_N_CROSS_AXIS: bool = true;

/// Distance (cm) from the torus centre to the plane within which the plane counts as passing
/// through the centre, one of the two conditions of the analytic Villarceau section. Current
/// choice: the global point tolerance, 1e-10 cm.
pub const VILLARCEAU_CENTRE_TOLERANCE: f64 = Tolerance::DEFAULT_EQUAL_POINT;

/// Dimensionless tolerance on `|n_perp| - r / R` within which the plane counts as bitangent,
/// the other condition of the analytic Villarceau section; `n_perp` is the part of the unit
/// plane normal perpendicular to the torus axis. Current choice: 1e-12.
pub const VILLARCEAU_ANGLE_TOLERANCE: f64 = 1e-12;

/// A point's deviation is the distance to the returned projection iterate when the
/// projection returns a point — the Newton updates can leave the span and the final return
/// checks only the plane residual — and the larger of its plane and surface distances
/// otherwise — a deviation that can understate the distance to their intersection. A traced
/// section curve is accepted when the largest such deviation, over samples of the fitted
/// curve — every span midpoint, plus the conditional quarter-point re-checks — is at or
/// below this tolerance.
/// Current choice: 1e-6 cm.
pub const TRACER_FIT_TOLERANCE: f64 = 1e-6;

/// Knot range of the NURBS section curve the tracer produces. Current choice: `[0, 1]`.
pub const TRACER_SECTION_KNOT_RANGE: (f64, f64) = (0.0, 1.0);

/// Branch order of the analytic Villarceau section: the circle centred at
/// `centre + r·unit(n × axis)` is emitted first, the circle centred at
/// `centre − r·unit(n × axis)` second (`n` the unit plane normal, `r` the minor radius,
/// `centre` the torus centre). Current choice: + side first.
pub const VILLARCEAU_PLUS_SIDE_FIRST: bool = true;

/// Order, start point and direction of the section curves the tracer produces: one closed
/// or open curve per surviving chain (a component can survive as more than one chain when
/// fine refinement adds crossings under its own node IDs), emitted in the order the
/// marching-squares chain walk discovers the chains — discovery order scopes the chain
/// list, not each curve's start: a closed chain starts at its first-discovered crossing
/// node; an open chain's walk prepends one arm, so it usually starts at that arm's far
/// endpoint — a boundary endpoint of the section, not necessarily a first-discovered
/// crossing (a horizontal cut across a planar patch registers the first cell's right-edge
/// crossing before its left one, yet the open chain starts at the left endpoint) — unless
/// the first-discovered crossing is already a chain endpoint: the backward walk is then
/// empty, nothing is prepended and the chain starts at that node. Each curve is
/// walked in its chain's node order, fitted over the knot range
/// [`TRACER_SECTION_KNOT_RANGE`]. Current choice: yes.
pub const TRACER_LOOP_ORDER_IS_DISCOVERY_ORDER: bool = true;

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
    use std::f64::consts::PI;

    #[test]
    fn sweeps() {
        assert_eq!(arc_sweep(0.0, PI), PI);
        assert_eq!(arc_sweep(0.0, TAU), TAU);
        assert_eq!(arc_sweep(0.0, -TAU), TAU);
        assert_eq!(arc_sweep(1.0, 1.0), 0.0);
        assert!((arc_sweep(1.5 * PI, 0.5 * PI) - PI).abs() < 1e-15);
        assert!((arc_sweep(0.0, -0.5 * PI) - 1.5 * PI).abs() < 1e-15);
        assert!(!arc_sweep_is_valid(0.0));
        assert!(!arc_sweep_is_valid(f64::NAN));
        // Both directions take the sweep in the arc's own direction from the start angle.
        let (a, b) = arc2d_parameter_range(0.0, -0.5 * PI, true);
        assert_eq!(a, 0.0);
        assert!((b - 1.5 * PI).abs() < 1e-15);
        let (a, b) = arc2d_parameter_range(0.0, -0.5 * PI, false);
        assert_eq!(a, 0.0);
        assert!((b - 1.5 * PI).abs() < 1e-15);
    }

    #[test]
    fn validity() {
        assert!(curve_radius_is_valid(1.0));
        assert!(!curve_radius_is_valid(0.0));
        assert!(!curve_radius_is_valid(f64::INFINITY));
        assert_eq!(circle_radius(0.0), Some(0.0));
        assert_eq!(circle_radius(-1.0), Some(1.0));
        assert_eq!(circle_radius(f64::NAN), None);
        assert_eq!(circle_radius(f64::NEG_INFINITY), None);
        let (o, x) = (Point2::ORIGIN, Point2::new(1.0, 0.0));
        assert_eq!(degenerate_three_point_diameter(o, x, o), Some((o, x)));
        assert_eq!(degenerate_three_point_diameter(o, o, x), Some((o, x)));
        assert_eq!(degenerate_three_point_diameter(o, o, o), None);
        assert_eq!(degenerate_three_point_normal(Vector3::X * 3.0), Vector3::Y);
        assert_eq!(ellipse_radii_are_valid(2.0, 1.0), Ok(()));
        assert_eq!(ellipse_radii_are_valid(1.0, 1.0), Ok(()));
        assert_eq!(ellipse_radii_are_valid(1.0, 2.0), Err(false));
        assert_eq!(ellipse_radii_are_valid(0.0, 0.0), Err(true));
        assert!(cone_half_angle_is_valid(0.3));
        assert!(cone_half_angle_is_valid(-0.3));
        // cw-geom performs no half-angle validation: the predicate accepts every value. The
        // recorded factory readbacks (UNCERTAIN item 6) name their inputs: a
        // factory call with `2` returns a cone whose half-angle reads back `π−2`; `0` and
        // `±π/2` round-trip.
        assert!(cone_half_angle_is_valid(0.0));
        assert!(cone_half_angle_is_valid(FRAC_PI_2));
        assert!(cone_half_angle_is_valid(f64::NAN));
        assert!(line_points_are_valid(
            Point3::ORIGIN,
            Point3::new(1.0, 0.0, 0.0)
        ));
        assert!(!line_points_are_valid(
            Point3::ORIGIN,
            Point3::new(1e-11, 0.0, 0.0)
        ));
        assert!(!line_points_are_valid(
            Point2::ORIGIN,
            Point2::new(f64::NAN, 0.0)
        ));
        assert_eq!(normalize_angle(-0.5 * PI), 1.5 * PI);
        assert_eq!(normalize_angle(TAU), 0.0);
    }
}
