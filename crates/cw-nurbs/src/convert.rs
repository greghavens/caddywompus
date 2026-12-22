//! Exact NURBS forms of lines, polylines, circular and elliptical arcs.
//!
//! These back the `asNurbsCurve` conversions of the analytic curve types. The knot layout of
//! conics is a choice listed in `UNCERTAIN.md` ([`CONIC_KNOTS_NORMALISED`]).

use std::f64::consts::{FRAC_PI_2, TAU};

use crate::curve::NurbsCurve;
use crate::error::{NurbsError, invalid};
use crate::point::ControlPoint;
use crate::policy::CONIC_KNOTS_NORMALISED;

/// A degree-1 curve from `start` to `end` over `[0, 1]` (knots `[0, 0, 1, 1]`), which matches
/// the line-segment parameterisation.
///
/// # Errors
/// `invalid argument startPoint` / `endPoint` for a non-finite coordinate.
pub fn line_segment<P: ControlPoint>(start: P, end: P) -> Result<NurbsCurve<P>, NurbsError> {
    if !start.is_finite() {
        return invalid("startPoint");
    }
    if !end.is_finite() {
        return invalid("endPoint");
    }
    Ok(NurbsCurve::from_parts(
        1,
        vec![start, end],
        None,
        vec![0.0, 0.0, 1.0, 1.0],
        false,
    ))
}

/// A degree-1 curve through `points`, parameterised by accumulated chord length: the knots
/// are `[0, 0, c₁, c₁ + c₂, …, T, T]` with `cᵢ = ‖Pᵢ − Pᵢ₋₁‖` and total chord `T`, both
/// ends doubled. Fusion's polyline conversion keeps the polyline's chord-length
/// parameterisation; for unit chords this coincides with the vertex index.
///
/// # Errors
/// `invalid argument points` for fewer than 2 points or a non-finite coordinate.
pub fn polyline<P: ControlPoint>(points: &[P]) -> Result<NurbsCurve<P>, NurbsError> {
    if points.len() < 2 || points.iter().any(|p| !p.is_finite()) {
        return invalid("points");
    }
    let n = points.len();
    // Fusion builds the polyline's own knot vector as the cumulative chord length and the
    // degree-1 conversion reproduces it with both ends doubled: [0, 0, cumulative, T].
    let mut knots = Vec::with_capacity(n + 2);
    knots.push(0.0);
    knots.push(0.0);
    let mut total = 0.0;
    for i in 1..n - 1 {
        total += points[i].distance_to(points[i - 1]);
        knots.push(total);
    }
    total += points[n - 1].distance_to(points[n - 2]);
    knots.push(total);
    knots.push(total);
    Ok(NurbsCurve::from_parts(
        1,
        points.to_vec(),
        None,
        knots,
        false,
    ))
}

/// The elliptical arc `center + a·cos θ·x_axis + b·sin θ·y_axis` for `θ` from `start_angle`
/// to `end_angle` (radians, `end > start`, sweep at most `2π`) as a rational quadratic curve.
///
/// `x_axis` and `y_axis` are used as given (pass unit, perpendicular vectors for a true
/// ellipse). One Bézier segment is used per started quarter turn of sweep.
///
/// # Errors
/// `invalid argument center` / `xAxis` / `yAxis` for a non-finite coordinate,
/// `majorRadius` / `minorRadius` for a radius that is not finite and positive, `startAngle` /
/// `endAngle` for non-finite angles, `endAngle` when the sweep is not in `(0, 2π]`, and
/// `majorRadius` when the scaled axes overflow.
#[allow(clippy::too_many_arguments)]
pub fn elliptical_arc<P: ControlPoint>(
    center: P,
    x_axis: P::Vector,
    y_axis: P::Vector,
    major_radius: f64,
    minor_radius: f64,
    start_angle: f64,
    end_angle: f64,
) -> Result<NurbsCurve<P>, NurbsError> {
    if !center.is_finite() {
        return invalid("center");
    }
    if !(P::ORIGIN + x_axis).is_finite() {
        return invalid("xAxis");
    }
    if !(P::ORIGIN + y_axis).is_finite() {
        return invalid("yAxis");
    }
    if !(major_radius.is_finite() && major_radius > 0.0) {
        return invalid("majorRadius");
    }
    if !(minor_radius.is_finite() && minor_radius > 0.0) {
        return invalid("minorRadius");
    }
    if !start_angle.is_finite() {
        return invalid("startAngle");
    }
    if !end_angle.is_finite() {
        return invalid("endAngle");
    }
    let sweep = end_angle - start_angle;
    if !(sweep > 0.0 && sweep <= TAU * (1.0 + 1e-15)) {
        return invalid("endAngle");
    }
    let sweep = sweep.min(TAU);
    let narcs = ((sweep / FRAC_PI_2) - 1e-12).ceil().clamp(1.0, 4.0) as usize;
    let dtheta = sweep / narcs as f64;
    let w1 = (0.5 * dtheta).cos();
    let map = |x: f64, y: f64| center + x_axis * (major_radius * x) + y_axis * (minor_radius * y);
    let mut points = Vec::with_capacity(2 * narcs + 1);
    let mut weights = Vec::with_capacity(2 * narcs + 1);
    points.push(map(start_angle.cos(), start_angle.sin()));
    weights.push(1.0);
    for i in 1..=narcs {
        let a0 = start_angle + dtheta * (i - 1) as f64;
        let a1 = if i == narcs {
            end_angle
        } else {
            start_angle + dtheta * i as f64
        };
        let mid = a0 + 0.5 * dtheta;
        points.push(map(mid.cos() / w1, mid.sin() / w1));
        weights.push(w1);
        points.push(map(a1.cos(), a1.sin()));
        weights.push(1.0);
    }
    if !points.iter().all(|p| p.is_finite()) {
        return invalid("majorRadius");
    }
    let (k0, k1) = if CONIC_KNOTS_NORMALISED {
        (0.0, 1.0)
    } else {
        (start_angle, end_angle)
    };
    let mut knots = Vec::with_capacity(2 * narcs + 4);
    knots.extend([k0; 3]);
    for i in 1..narcs {
        let k = k0 + (k1 - k0) * (i as f64 / narcs as f64);
        knots.extend([k, k]);
    }
    knots.extend([k1; 3]);
    Ok(NurbsCurve::from_parts(
        2,
        points,
        Some(weights),
        knots,
        false,
    ))
}

/// A circular arc of `radius` (see [`elliptical_arc`] with equal radii).
///
/// # Errors
/// `invalid argument radius` for a radius that is not finite and positive; angle errors as
/// [`elliptical_arc`].
pub fn circular_arc<P: ControlPoint>(
    center: P,
    x_axis: P::Vector,
    y_axis: P::Vector,
    radius: f64,
    start_angle: f64,
    end_angle: f64,
) -> Result<NurbsCurve<P>, NurbsError> {
    if !(radius.is_finite() && radius > 0.0) {
        return invalid("radius");
    }
    elliptical_arc(
        center,
        x_axis,
        y_axis,
        radius,
        radius,
        start_angle,
        end_angle,
    )
}

/// A full circle (angle `0` to `2π`, four segments), closed but not periodic.
///
/// # Errors
/// As [`circular_arc`].
pub fn circle<P: ControlPoint>(
    center: P,
    x_axis: P::Vector,
    y_axis: P::Vector,
    radius: f64,
) -> Result<NurbsCurve<P>, NurbsError> {
    circular_arc(center, x_axis, y_axis, radius, 0.0, TAU)
}
