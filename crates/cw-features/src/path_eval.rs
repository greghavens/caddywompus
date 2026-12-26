//! `path_eval.rs`: a path's curves as one arc-length parameterised chain,
//! shared by the computes that follow a path (path pattern, sweep, pipe).
//!
//! The chain runs through the path's entities in order, each traversed in
//! the path's settled direction (a curve after the first is turned to meet
//! the end of the chain so far when the path carries no settled direction).
//! A point is addressed by its arc length from the chain start.

use cw_geom::Curve3D;
use cw_math::eval::CurveEvaluator;
use cw_math::{Point3, Vector3};

use crate::component::Component;
use crate::loft::{Path, PathEntity};

/// One curve of the chain.
#[derive(Clone, Debug)]
pub(crate) struct Segment {
    /// The curve.
    pub curve: Curve3D,
    /// Whether the chain runs against the curve's parameter.
    pub reversed: bool,
    /// The curve's parameter range.
    pub t0: f64,
    pub t1: f64,
    /// The arc length of the segment.
    pub length: f64,
}

/// A path as an arc-length parameterised chain.
#[derive(Clone, Debug)]
pub(crate) struct PathEval {
    pub segments: Vec<Segment>,
    pub total: f64,
}

/// The model-space curve of a path entity: a sketch curve's registered
/// geometry, an edge's curve, or the path-geometry registry's curve.
pub(crate) fn entity_curve(comp: &Component, entity: &PathEntity) -> Option<Curve3D> {
    match entity {
        PathEntity::SketchCurve(id) => comp
            .sketch_curve_geometry(*id)
            .cloned()
            .or_else(|| crate::paths::registered_curve(entity)),
        PathEntity::BRepEdge(edge) => comp
            .edge_owner(*edge)
            .and_then(|(_, body)| body.edge(*edge).and_then(|e| e.curve.clone()))
            .or_else(|| crate::paths::registered_curve(entity)),
    }
}

impl PathEval {
    /// The chain of `path`, `None` when an entity has no geometry or a
    /// curve is unbounded.
    pub(crate) fn new(comp: &Component, path: &Path) -> Option<Self> {
        let mut segments: Vec<Segment> = Vec::new();
        let mut end: Option<Point3> = None;
        for (i, entity) in path.entities().iter().enumerate() {
            let curve = entity_curve(comp, entity)?;
            let range = curve.parameter_range();
            if !range.is_bounded() {
                return None;
            }
            let (t0, t1) = (range.start, range.end);
            let a = curve.evaluate(t0, 0).ok()?.point;
            let b = curve.evaluate(t1, 0).ok()?.point;
            let mut reversed = path.is_opposed_at(i);
            if let Some(e) = end {
                let meets_start = (a - e).length() <= 1e-6;
                let meets_end = (b - e).length() <= 1e-6;
                if meets_end && !meets_start {
                    reversed = true;
                } else if meets_start {
                    reversed = false;
                }
            } else if let Some(next) = path.entities().get(1) {
                // The first curve runs towards the second when they meet.
                if let Some(nc) = entity_curve(comp, next)
                    && let Ok((Some(na), Some(nb))) = nc.end_points()
                {
                    let near = |p: Point3| (p - na).length() <= 1e-6 || (p - nb).length() <= 1e-6;
                    if near(a) && !near(b) {
                        reversed = true;
                    } else if near(b) {
                        reversed = false;
                    }
                }
            }
            let length = curve.length_between(t0, t1).ok()?;
            if !length.is_finite() || length <= 0.0 {
                return None;
            }
            end = Some(if reversed { a } else { b });
            segments.push(Segment {
                curve,
                reversed,
                t0,
                t1,
                length,
            });
        }
        if segments.is_empty() {
            return None;
        }
        let total = segments.iter().map(|s| s.length).sum();
        Some(Self { segments, total })
    }

    /// The point and unit tangent (along the chain) at arc length `s` from
    /// the chain start, `extended along the end tangents.
    pub(crate) fn at(&self, s: f64) -> Option<(Point3, Vector3)> {
        let mut s = s;
        let last = self.segments.len() - 1;
        for (i, seg) in self.segments.iter().enumerate() {
            if s <= seg.length || i == last {
                let local = s.clamp(0.0, seg.length);
                let length = if seg.reversed {
                    seg.length - local
                } else {
                    local
                };
                let t = if length <= 0.0 {
                    seg.t0
                } else if length >= seg.length {
                    seg.t1
                } else {
                    seg.curve.parameter_at_length(seg.t0, length).ok()?
                };
                let d = seg.curve.evaluate(t, 1).ok()?;
                let tangent = d.d1.try_normalized()?;
                let tangent = if seg.reversed { -tangent } else { tangent };
                return Some((d.point + tangent * (s - local), tangent));
            }
            s -= seg.length;
        }
        None
    }
}
