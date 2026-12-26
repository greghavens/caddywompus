//! Vertex-level checks: each vertex against the ends of its edges' curves
//! and its faces' surfaces, and the vertices of the edges against each
//! other and against the other edges.

use std::collections::BTreeSet;

use cw_geom::Curve3D;
use cw_math::Point3;
use cw_math::eval::CurveEvaluator;

use crate::error::TopologyError;
use crate::ids::VertexId;
use crate::topology::Topology;
use crate::validity::RESOLUTION;

/// The slack on a vertex's required tolerance (cm).
const TOLERANCE_SLACK: f64 = 1e-11;

fn finite(p: Point3) -> bool {
    p.x.is_finite() && p.y.is_finite() && p.z.is_finite()
}

/// Every vertex used by a co-edge must lie within its tolerance of the
/// curve end of every such edge at that vertex (the curve evaluated at the
/// edge's own parameter there; a curve-less edge ends exactly at its
/// vertex) and of the surface of every face such a co-edge bounds. The
/// vertex is reported once, in the given order; it passes when its largest
/// gap, less a slack of 1e-11, is within its working tolerance.
pub(crate) fn check_vertex_tolerances(topo: &Topology, order: &[VertexId]) -> Vec<TopologyError> {
    let parts = topo.parts();
    let mut gaps: Vec<Option<f64>> = vec![None; parts.vertices.len()];
    let mut widen = |v: VertexId, gap: f64| {
        if let Some(slot) = gaps.get_mut(v.index() as usize) {
            let gap = if gap.is_nan() { f64::INFINITY } else { gap };
            *slot = Some(slot.map_or(gap, |g: f64| g.max(gap)));
        }
    };
    for coedge in &parts.coedges {
        let Some(edge) = topo.edge(coedge.edge) else {
            continue;
        };
        let face = coedge
            .in_loop()
            .and_then(|l| topo.loop_(l))
            .and_then(|l| topo.face(l.face));
        let ends = [(edge.start, 0usize), (edge.end, 1usize)];
        for (v, which) in ends {
            let Some(point) = topo.vertex(v).map(|x| x.point) else {
                continue;
            };
            let mut gap: f64 = 0.0;
            if !finite(point) {
                gap = f64::INFINITY;
            } else if let (Some(curve), Some((t0, t1))) =
                (edge.curve.as_ref(), edge.vertex_parameters())
            {
                let t = if which == 0 { t0 } else { t1 };
                gap = match curve.point_at(t) {
                    Ok(q) if finite(q) => q.distance_to(point),
                    _ => f64::INFINITY,
                };
            }
            if let Some(face) = face
                && finite(point)
            {
                gap = gap.max(face.surface.distance_to(point));
            }
            widen(v, gap);
        }
    }
    order
        .iter()
        .filter(|v| {
            gaps.get(v.index() as usize)
                .copied()
                .flatten()
                .is_some_and(|g| {
                    let tolerance = topo.vertex(**v).and_then(|vertex| vertex.tolerance);
                    g - TOLERANCE_SLACK > crate::validity::working_tolerance(tolerance)
                })
        })
        .map(|v| TopologyError::VertexToleranceTooSmall { vertex: v.index() })
        .collect()
}

/// The vertices at the ends of the topology's edges, in order.
fn edge_vertices(topo: &Topology) -> Vec<(VertexId, Point3)> {
    let set: BTreeSet<u32> = topo
        .parts()
        .edges
        .iter()
        .flat_map(|e| [e.start.index(), e.end.index()])
        .collect();
    set.into_iter()
        .filter_map(|i| {
            let id = VertexId::new(i);
            topo.vertex(id).map(|v| (id, v.point))
        })
        .collect()
}

/// Two different vertices of the edges strictly closer than the resolution
/// are duplicates; each pair is reported once, in vertex order.
pub(crate) fn check_duplicate_vertices(topo: &Topology) -> Vec<TopologyError> {
    let mut vertices = edge_vertices(topo);
    vertices.retain(|(_, p)| finite(*p));
    // Sweep along x: only vertices within the resolution in x can pair.
    let mut by_x = vertices.clone();
    by_x.sort_by(|a, b| a.1.x.total_cmp(&b.1.x));
    let mut pairs: Vec<(u32, u32)> = Vec::new();
    for i in 0..by_x.len() {
        for j in i + 1..by_x.len() {
            if by_x[j].1.x - by_x[i].1.x >= RESOLUTION {
                break;
            }
            if by_x[i].1.distance_squared_to(by_x[j].1) < RESOLUTION * RESOLUTION {
                let (a, b) = (by_x[i].0.index(), by_x[j].0.index());
                pairs.push((a.min(b), a.max(b)));
            }
        }
    }
    pairs.sort_unstable();
    pairs
        .into_iter()
        .map(|(first, second)| TopologyError::DuplicateVertices { first, second })
        .collect()
}

/// Samples per edge for the vertex-on-edge bounding box.
const EDGE_BOX_SAMPLES: usize = 64;

/// No vertex of the edges may lie on the interior of an edge it does not
/// bound: within the resolution of the edge curve at a parameter inside the
/// edge's range, and farther than the resolution from both of the edge's
/// end points. Each vertex is reported once, with the first such edge, in
/// vertex order.
pub(crate) fn check_vertices_on_edges(topo: &Topology) -> Vec<TopologyError> {
    let vertices = edge_vertices(topo);
    let mut found: Vec<Option<u32>> = vec![None; vertices.len()];
    // The finite vertices sorted along x: each edge looks only at those
    // inside its box's x-range.
    let mut by_x: Vec<usize> = (0..vertices.len())
        .filter(|&slot| finite(vertices[slot].1))
        .collect();
    by_x.sort_by(|&a, &b| vertices[a].1.x.total_cmp(&vertices[b].1.x));
    let xs: Vec<f64> = by_x.iter().map(|&slot| vertices[slot].1.x).collect();
    for (edge_index, edge) in topo.parts().edges.iter().enumerate() {
        let (Some(curve), Some(range)) = (edge.curve.as_ref(), edge.parameter_range()) else {
            continue;
        };
        if !range.is_bounded() || range.length() <= 0.0 {
            continue;
        }
        let mut samples = Vec::with_capacity(EDGE_BOX_SAMPLES + 1);
        for k in 0..=EDGE_BOX_SAMPLES {
            let t = range.start + range.length() * k as f64 / EDGE_BOX_SAMPLES as f64;
            match curve.point_at(t) {
                Ok(p) if finite(p) => samples.push(p),
                _ => break,
            }
        }
        if samples.len() != EDGE_BOX_SAMPLES + 1 {
            continue;
        }
        let step = samples
            .windows(2)
            .map(|w| w[0].distance_to(w[1]))
            .fold(0.0, f64::max);
        let margin = step + RESOLUTION;
        let (mut lo, mut hi) = (samples[0], samples[0]);
        for p in &samples {
            lo = Point3::new(lo.x.min(p.x), lo.y.min(p.y), lo.z.min(p.z));
            hi = Point3::new(hi.x.max(p.x), hi.y.max(p.y), hi.z.max(p.z));
        }
        let ends: Vec<Point3> = [edge.start, edge.end]
            .iter()
            .filter_map(|&v| topo.vertex(v).map(|x| x.point))
            .collect();
        let first = xs.partition_point(|&x| x < lo.x - margin);
        let last = xs.partition_point(|&x| x <= hi.x + margin);
        for &slot in &by_x[first..last] {
            let (id, p) = vertices[slot];
            if found[slot].is_some() || id == edge.start || id == edge.end {
                continue;
            }
            if p.y < lo.y - margin
                || p.z < lo.z - margin
                || p.y > hi.y + margin
                || p.z > hi.z + margin
            {
                continue;
            }
            if ends.iter().any(|e| e.distance_to(p) <= RESOLUTION) {
                continue;
            }
            if point_on_curve_interior(curve, range, p) {
                found[slot] = Some(edge_index as u32);
            }
        }
    }
    vertices
        .iter()
        .zip(found)
        .filter_map(|(&(id, _), edge)| {
            edge.map(|edge| TopologyError::VertexOnEdge {
                vertex: id.index(),
                edge,
            })
        })
        .collect()
}

/// Whether `p` is within the resolution of the curve at a parameter inside
/// `range`. The curve's own projection gives the candidate parameter; a
/// periodic curve's parameter is also tried one period up and down.
fn point_on_curve_interior(curve: &Curve3D, range: cw_math::Interval, p: Point3) -> bool {
    let Ok(t) = curve.parameter_at_point(p) else {
        return false;
    };
    let mut candidates = vec![t];
    if let Some(period) = curve.period() {
        candidates.push(t + period);
        candidates.push(t - period);
    }
    candidates.into_iter().any(|t| {
        t >= range.start
            && t <= range.end
            && curve
                .point_at(t)
                .is_ok_and(|q| q.distance_to(p) <= RESOLUTION)
    })
}
