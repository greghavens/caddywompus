//! Edge faceting: the points the kernel's faceter places along an edge, shared by the
//! faces either side so their meshes meet.
//!
//! An edge's points run from its start to its end, each with its curve parameter. A
//! straight edge is cut into equal parameter steps no longer than the maximum edge
//! length. A circular edge (an ellipse within a tenth of round) is cut into equal angle
//! steps, the count the largest of: 2 (1 or 2 for a short arc whose ends nearly meet),
//! the steps of the normal tolerance (89° when unset or above 89°), the steps whose
//! chord height stays within the surface tolerance (`√(8·tol/r)`), and the steps of the
//! maximum edge length along the arc. Any other curve (an ellipse away from round, a
//! spline or a polyline), and a circle with points forced onto it, takes the general
//! subdivision.

use cw_geom::Curve3D;
use cw_math::eval::{CurveDerivatives, CurveEvaluator, EvalError};
use cw_math::{Point3, Vector3};

pub use super::subdivide::EdgeContext;
use super::subdivide::{sample, subdivide_edge};

/// The kernel's absolute (distance) tolerance.
const RESABS: f64 = 1e-6;

/// The settings one edge is faceted with.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct EdgeFacetSettings {
    /// The surface tolerance (cm); 0 or below when unset.
    pub surface_tol: f64,
    /// The maximum edge length (cm); 0 when unlimited.
    pub max_edge_length: f64,
    /// The normal tolerance (degrees); 0 or below when unset.
    pub normal_tol: f64,
    /// The most grid lines.
    pub max_grid_lines: i32,
}

/// A point of a faceted edge.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct EdgePoint {
    /// The model point.
    pub point: Point3,
    /// Its curve parameter.
    pub parameter: f64,
}

/// Why an edge could not be faceted.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum EdgeFacetError {
    /// The curve could not be evaluated.
    Evaluation(EvalError),
}

impl From<EvalError> for EdgeFacetError {
    fn from(e: EvalError) -> Self {
        Self::Evaluation(e)
    }
}

/// The curve's point and derivatives up to `order` at `t`. The kernel evaluates a
/// periodic curve at any parameter: one refused outside its range is evaluated there
/// after moving `t` into the range by whole periods.
///
/// # Errors
/// An evaluation failure.
pub fn evaluate_curve(
    curve: &Curve3D,
    t: f64,
    order: usize,
) -> Result<CurveDerivatives<Point3, Vector3>, EvalError> {
    match curve.evaluate(t, order) {
        Err(e) => {
            let r = curve.parameter_range();
            match curve.period() {
                Some(p) if p > 0.0 && r.start.is_finite() => {
                    curve.evaluate(r.start + (t - r.start).rem_euclid(p), order)
                }
                _ => Err(e),
            }
        }
        ok => ok,
    }
}

fn point_at(curve: &Curve3D, t: f64) -> Result<EdgePoint, EvalError> {
    Ok(EdgePoint {
        point: evaluate_curve(curve, t, 0)?.point,
        parameter: t,
    })
}

/// The radius of a curve the kernel treats as a circle: a circle or arc, or an ellipse
/// whose radius ratio is within 0.1 of 1 (its major radius).
fn circular_radius(curve: &Curve3D) -> Option<f64> {
    match curve {
        Curve3D::Circle(c) => Some(c.radius()),
        Curve3D::Arc(a) => Some(a.radius()),
        Curve3D::Ellipse(e) => {
            let (_, _, _, major, minor) = e.get_data();
            ((minor / major - 1.0).abs() < 0.1).then_some(major)
        }
        Curve3D::EllipticalArc(e) => {
            let (_, _, _, major, minor, _, _) = e.get_data();
            ((minor / major - 1.0).abs() < 0.1).then_some(major)
        }
        _ => None,
    }
}

/// The points along a manifold edge's curve from parameter `t0` to `t1`, ends included,
/// with nothing forced onto it by its faces.
///
/// # Errors
/// An evaluation failure.
pub fn facet_edge(
    curve: &Curve3D,
    t0: f64,
    t1: f64,
    s: &EdgeFacetSettings,
) -> Result<Vec<EdgePoint>, EdgeFacetError> {
    facet_edge_in(curve, t0, t1, s, &EdgeContext::manifold())
}

/// The points along an edge's curve from parameter `t0` to `t1`, ends included, with
/// what its faces add.
///
/// # Errors
/// An evaluation failure.
pub fn facet_edge_in(
    curve: &Curve3D,
    t0: f64,
    t1: f64,
    s: &EdgeFacetSettings,
    ctx: &EdgeContext,
) -> Result<Vec<EdgePoint>, EdgeFacetError> {
    let start = point_at(curve, t0)?;
    let end = point_at(curve, t1)?;
    let span = t1 - t0;
    let mut points = vec![start];
    let interior = |n: i32, points: &mut Vec<EdgePoint>| -> Result<(), EvalError> {
        for i in 1..n {
            points.push(point_at(curve, f64::from(i) * (span / f64::from(n)) + t0)?);
        }
        Ok(())
    };
    let straight = matches!(curve, Curve3D::Line(_) | Curve3D::InfiniteLine(_));
    if straight {
        if s.max_edge_length > 0.0 {
            let length = curve.length_between(t0, t1)?;
            let step = (span * s.max_edge_length) / length;
            let n = ((t1 - t0) / step + 0.999) as i32;
            interior(n.max(1), &mut points)?;
        }
    } else if let Some(r) = circular_radius(curve).filter(|_| ctx.forced.is_empty()) {
        let mut n = 2;
        let normal = if s.normal_tol <= 0.0 || 89.0 < s.normal_tol {
            89.0
        } else {
            s.normal_tol
        };
        let surface_step = if s.surface_tol > 0.0 {
            (s.surface_tol * 8.0 / r).sqrt()
        } else {
            0.0
        };
        let a = span.abs();
        if a < std::f64::consts::FRAC_PI_2 {
            let near = 30.0 * RESABS;
            let d = near.max((RESABS + RESABS) * 3.0);
            if a < RESABS * 300.0 || start.point.is_equal_to_by_tolerance(end.point, d) {
                n = 2;
                let d2 = (RESABS * 20.0).max(d + d);
                if a < RESABS * 200.0 || start.point.is_equal_to_by_tolerance(end.point, d2) {
                    n = 1;
                }
            }
        }
        let normal_step = normal * std::f64::consts::PI / 180.0;
        if 0.0 < normal_step && normal_step < a {
            n = n.max((a / normal_step + 0.999) as i32);
        }
        if s.surface_tol > 0.0 && surface_step > 0.0 && surface_step < a {
            n = n.max((a / surface_step + 0.999) as i32);
        }
        if s.max_edge_length > 0.0 && s.max_edge_length < a * r {
            n = n.max((a * r / s.max_edge_length + 0.999) as i32);
        }
        interior(n, &mut points)?;
    } else {
        let (a, b) = (sample(curve, t0)?, sample(curve, t1)?);
        let (inner, _) = subdivide_edge(curve, &a, &b, s, ctx)?;
        points.extend(inner.iter().map(|q| EdgePoint {
            point: q.point3(),
            parameter: q.t,
        }));
    }
    // A single-segment edge is sampled further against its faces only where a co-edge
    // on a non-planar face carries a parameter-space curve; co-edges here carry none,
    // so the edge stays one segment.
    points.push(end);
    Ok(points)
}
