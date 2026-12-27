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

impl Segment {
    /// Evaluate with this segment's own tangent at either endpoint.
    pub(crate) fn at(&self, s: f64) -> Option<(Point3, Vector3)> {
        let local = s.clamp(0.0, self.length);
        let length = if self.reversed {
            self.length - local
        } else {
            local
        };
        let t = if length <= 0.0 {
            self.t0
        } else if length >= self.length {
            self.t1
        } else {
            self.curve.parameter_at_length(self.t0, length).ok()?
        };
        let d = self.curve.evaluate(t, 1).ok()?;
        let tangent = d.d1.try_normalized()?;
        let tangent = if self.reversed { -tangent } else { tangent };
        Some((d.point + tangent * (s - local), tangent))
    }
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

/// A topological edge can run backwards over just part of its carrier.
fn path_curve(comp: &Component, entity: &PathEntity) -> Option<(Curve3D, cw_math::Interval, bool)> {
    if let PathEntity::BRepEdge(id) = entity
        && let Some((_, body)) = comp.edge_owner(*id)
    {
        let edge = body.edge(*id)?;
        return Some((edge.curve.clone()?, edge.parameter_range()?, edge.reversed));
    }
    let curve = entity_curve(comp, entity)?;
    let range = curve.parameter_range();
    Some((curve, range, false))
}

impl PathEval {
    /// The chain of `path`, `None` when an entity has no geometry or a
    /// curve is unbounded.
    pub(crate) fn new(comp: &Component, path: &Path) -> Option<Self> {
        let mut segments: Vec<Segment> = Vec::new();
        let mut end: Option<Point3> = None;
        for (i, entity) in path.entities().iter().enumerate() {
            let (curve, range, backwards) = path_curve(comp, entity)?;
            if !range.is_bounded() {
                return None;
            }
            let (t0, t1) = (range.start, range.end);
            let a = curve.evaluate(t0, 0).ok()?.point;
            let b = curve.evaluate(t1, 0).ok()?.point;
            let mut reversed = backwards ^ path.is_opposed_at(i);
            if let Some(e) = end {
                let meets_start = (a - e).length() <= 1e-6;
                let meets_end = (b - e).length() <= 1e-6;
                if !meets_start && !meets_end {
                    return None;
                }
                if meets_end && !meets_start {
                    reversed = true;
                } else if meets_start && !meets_end {
                    reversed = false;
                }
            } else if let Some(next) = path.entities().get(1) {
                // The first curve runs towards the second when they meet.
                if let Some((nc, r, _)) = path_curve(comp, next)
                    && r.is_bounded()
                    && let (Ok(na), Ok(nb)) = (nc.evaluate(r.start, 0), nc.evaluate(r.end, 0))
                {
                    let near = |p: Point3| {
                        (p - na.point).length() <= 1e-6 || (p - nb.point).length() <= 1e-6
                    };
                    if near(a) && !near(b) {
                        reversed = true;
                    } else if near(b) && !near(a) {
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
    /// the chain start, extended along the end tangents.
    pub(crate) fn at(&self, s: f64) -> Option<(Point3, Vector3)> {
        let mut s = s;
        let last = self.segments.len() - 1;
        for (i, seg) in self.segments.iter().enumerate() {
            if s <= seg.length || i == last {
                return seg.at(s);
            }
            s -= seg.length;
        }
        None
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    use crate::brep_build::line_curve;
    use cw_math::Interval;
    #[test]
    fn chain_uses_trim_endpoints_and_edge_direction() {
        let p = |x| Point3::new(x, 0., 0.);
        let (mut body, ids) = cw_brep::TemporaryBRepManager::get()
            .create_wire_from_curves(
                &[
                    line_curve(p(2.), p(0.)).unwrap(),
                    line_curve(p(2.), p(5.)).unwrap(),
                ],
                false,
            )
            .unwrap();
        // Replace the second edge's carrier, keeping its original endpoints.
        let edge = &mut body.topology_mut().parts_mut().edges[ids[1].index() as usize];
        let longer = line_curve(p(6.), p(1.)).unwrap();
        let r = longer.parameter_range();
        let t = |x: f64| r.start + (6. - x) / 5. * (r.end - r.start);
        edge.range = Some(Interval::new(t(5.), t(2.)));
        edge.curve = Some(longer);
        edge.reversed = true;
        let mut comp = Component::new_direct();
        comp.register_body_geometry(cw_topology::BodyId::new(0), body);
        let item = PathEntity::BRepEdge(ids[1]);
        let mut single = Path::from_entities(vec![item]);
        for opposed in [false, true] {
            single.set_opposed_flags(vec![opposed]);
            let path = PathEval::new(&comp, &single).unwrap();
            assert!((path.total - 3.).abs() < 1e-10);
            let (q, u) = path.at(1.).unwrap();
            assert!((q - p(if opposed { 4. } else { 3. })).length() < 1e-10);
            assert_eq!(u.x, if opposed { -1. } else { 1. });
        }
        let chain = Path::from_entities(vec![PathEntity::BRepEdge(ids[0]), item]);
        let path = PathEval::new(&comp, &chain).unwrap();
        assert!((path.total - 5.).abs() < 1e-10);
        for x in [-1., 0., 1., 2., 3., 5., 6.] {
            assert!((path.at(x).unwrap().0 - p(x)).length() < 1e-10);
        }
    }
}
