//! Behaviour choices that are not yet confirmed against Fusion.
//!
//! Every choice this crate makes where Fusion's exact behaviour is unknown lives here, behind
//! one named constant or function, so a differential run that settles an item changes exactly
//! one place. Each item is listed in the crate's `UNCERTAIN.md` and pinned by an ignored test
//! in `tests/uncertain.rs`.

use cw_math::Tolerance;

use crate::properties::NurbsSurfaceProperties;

/// Smallest accepted degree. Degree 0 (piecewise-constant) curves are rejected.
pub const MIN_DEGREE: usize = 1;

/// Largest accepted degree (curves and each surface direction).
///
/// Fusion's limit is not confirmed; 25 covers every degree produced by modelling operations.
/// Degrees up to 7 are evaluated with small stack buffers, higher ones with larger stack
/// buffers; nothing allocates either way.
pub const MAX_DEGREE: usize = 25;

/// Whether a knot vector of length `actual` is accepted when the standard rule needs
/// `required = controlPointCount + degree + 1` knots.
///
/// Fusion documents "at least" `required`; standard NURBS needs exactly `required`. This crate
/// requires exactly `required` (fewer or more are rejected with `invalid argument knots`).
#[inline]
#[must_use]
pub const fn knot_count_accepted(actual: usize, required: usize) -> bool {
    actual == required
}

/// Largest multiplicity accepted for any knot value (interior or end) of a degree-`degree`
/// knot vector: `degree + 1`.
///
/// An interior knot of multiplicity `degree + 1` makes the curve discontinuous there (this is
/// what [`merge`](crate::NurbsCurve::merge) produces for two curves whose ends are apart).
#[inline]
#[must_use]
pub const fn max_knot_multiplicity(degree: usize) -> usize {
    degree + 1
}

/// Whether a weight is accepted: finite and strictly positive.
#[inline]
#[must_use]
pub fn weight_is_valid(w: f64) -> bool {
    w.is_finite() && w > 0.0
}

/// Whether `set` with `is_rational == false` ignores the `weights` argument (`true`) rather
/// than requiring it to be empty.
pub const SET_IGNORES_WEIGHTS_WHEN_NON_RATIONAL: bool = true;

/// Whether a periodic curve's or surface's control points must wrap (the last `degree` equal
/// to the first `degree`) to be accepted.
///
/// The periodic encoding this crate uses is the "wrapped" one: `N + degree + 1` knots whose
/// spacing repeats with the period, and `N` control points of which the last `degree` repeat
/// the first `degree`. The parameter range is `[knots[degree], knots[N]]`. Whether Fusion
/// rejects periodic input that does not wrap is not confirmed; this crate accepts it (the flag
/// is kept and evaluation wraps the parameter).
pub const PERIODIC_REQUIRES_WRAPPED_POINTS: bool = false;

/// Tolerance used to decide closure (`isClosed`, the Closed surface property) and degenerate
/// boundaries (surface singularities): the global equal-point tolerance (`1e-10` cm).
#[inline]
#[must_use]
pub fn closure_tolerance() -> f64 {
    Tolerance::GLOBAL.equal_point
}

/// Tolerance within which [`merge`](crate::NurbsCurve::merge) removes the junction knot: the
/// global equal-point tolerance (`1e-10` cm).
#[inline]
#[must_use]
pub fn merge_removal_tolerance() -> f64 {
    Tolerance::GLOBAL.equal_point
}

/// How many times [`merge`](crate::NurbsCurve::merge) tries to remove the junction knot.
///
/// The junction starts with multiplicity `degree + 1` (all control points of both curves
/// kept). This crate removes it as many times as the removal stays within
/// [`merge_removal_tolerance`], at most `degree + 1` times: once when the ends meet with a
/// corner, more when the join is smooth. Fusion's exact count is not confirmed.
#[inline]
#[must_use]
pub const fn merge_max_junction_removals(degree: usize) -> usize {
    degree + 1
}

/// What `extract` does when `end_param <= start_param` on a non-periodic curve: it fails with
/// `invalid argument endParam`. (On a periodic curve a smaller end wraps through the seam.)
pub const EXTRACT_REVERSED_RANGE_FAILS: bool = true;

/// New knot value for old knot `k` when a curve is reversed over its parameter range
/// `[start, end]`: `start + end − k`, so the range is preserved.
#[inline]
#[must_use]
pub fn reversed_knot(start: f64, end: f64, k: f64) -> f64 {
    start + end - k
}

/// Index of control point `(i, j)` (`i` along U, `j` along V) in a surface's flat control-point
/// array with `count_v` points along V: U-major, `i * count_v + j` (all V for the first U, then
/// the next U, ...).
#[inline]
#[must_use]
pub const fn surface_point_index(i: usize, j: usize, count_v: usize) -> usize {
    i * count_v + j
}

/// The argument name reported for an invalid `propertiesU` value.
///
/// Fusion's message catalogue only has `invalid argument PropertiesV`; this crate reports that
/// name for both directions.
pub const PROPERTIES_U_ERROR_NAME: &str = "PropertiesV";

/// Whether a properties value is accepted on input: only the four defined bits, and not both
/// Open and Closed.
#[inline]
#[must_use]
pub fn properties_input_valid(p: NurbsSurfaceProperties) -> bool {
    let bits = p.bits();
    bits & !0x0F == 0
        && !(p.contains(NurbsSurfaceProperties::OPEN) && p.contains(NurbsSurfaceProperties::CLOSED))
}

/// Properties reported for one surface direction.
///
/// Exactly one of Open, Closed and Periodic (Periodic for a periodic direction, else Closed
/// when the boundary iso curves coincide, else Open), plus Rational when the surface has
/// weights.
#[inline]
#[must_use]
pub fn output_properties(periodic: bool, closed: bool, rational: bool) -> NurbsSurfaceProperties {
    let form = if periodic {
        NurbsSurfaceProperties::PERIODIC
    } else if closed {
        NurbsSurfaceProperties::CLOSED
    } else {
        NurbsSurfaceProperties::OPEN
    };
    if rational {
        form | NurbsSurfaceProperties::RATIONAL
    } else {
        form
    }
}

/// Whether a curve is rational: it was created with weights (`createRational`, or `set` with
/// `isRational`), even if all weights are equal.
pub const RATIONAL_MEANS_HAS_WEIGHTS: bool = true;

/// Whether conic conversions ([`crate::convert`]) produce knots over `[0, 1]` (`true`) or over
/// the arc's angular range `[start_angle, end_angle]` (`false`).
///
/// Fusion's `asNurbsCurve` output (degree, knots, weights) for arcs, circles and ellipses is
/// not confirmed. This crate builds the standard rational quadratic form: one segment per
/// started quarter turn, interior knots of multiplicity 2, middle weights `cos(Δθ / 2)`.
pub const CONIC_KNOTS_NORMALISED: bool = true;

/// Knot values of a polyline converted to a degree-1 curve: the vertex index (`0, 1, ...,
/// n − 1`), matching the expected polyline parameterisation, with both ends doubled.
#[inline]
#[must_use]
pub fn polyline_knot(index: usize) -> f64 {
    index as f64
}
