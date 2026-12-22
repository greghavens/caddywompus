//! In-place repairs.
//!
//! [`reverse_loop`] reverses a loop's cyclic order and flips every co-edge:
//! the loop stays a closed chain starting at the same co-edge, and each
//! co-edge's parameter-space curve is reversed with it. The face's sense is
//! left alone. [`flip_coedge`] flips a single co-edge's sense and nothing
//! else; it can break the loop's chaining, so re-run
//! [`crate::validity::check`] after repairing. [`weld_vertices`] merges
//! coincident vertices, collapsing an edge that directly joins two of them.

use std::collections::HashSet;

use cw_geom::{Curve2D, NurbsCurve2};

use crate::entities::{CoEdge, Edge, TopologyParts, Vertex};
use crate::ids::{CoEdgeId, EdgeId, LoopId, ShellId, VertexId, WireId};
use crate::passes::VisitOrder;
use crate::topology::Topology;

/// Reverses a loop: the first co-edge stays first and the others follow in
/// reverse order, so the chained loop stays a closed chain run the other
/// way. Every co-edge's sense flips and its parameter-space curve is
/// reversed (parameter `t` becomes `-t`); a curve that cannot be reversed is
/// dropped, leaving the co-edge to be mapped from its edge. The face's
/// sense, the edges and the partner rings are unchanged. Only co-edges that
/// genuinely belong to this loop are touched, each at most once: a stored
/// loop listing another loop's co-edge or a duplicate cannot corrupt the
/// other loop or flip the same co-edge twice.
pub fn reverse_loop(topo: &mut Topology, id: LoopId) {
    let Some(loop_) = topo.loop_(id) else {
        return;
    };
    // Membership first: only co-edges naming this loop, each listed once.
    let mut members: Vec<usize> = Vec::new();
    for &coedge in &loop_.coedges {
        let slot = coedge.index() as usize;
        if let Some(c) = topo.parts().coedges.get(slot)
            && c.in_loop() == Some(id)
            && !members.contains(&slot)
        {
            members.push(slot);
        }
    }
    for &slot in &members {
        if let Some(c) = topo.parts_mut().coedges.get_mut(slot) {
            c.forward = !c.forward;
            c.pcurve = c.pcurve.take().and_then(|curve| reversed_pcurve(&curve));
        }
    }
    if let Some(loop_) = topo.parts_mut().loops.get_mut(id.index() as usize) {
        loop_.coedges = members
            .iter()
            .take(1)
            .chain(members.iter().skip(1).rev())
            .map(|&slot| CoEdgeId::new(slot as u32))
            .collect();
    }
}

/// The parameter-space curve run the other way, with parameter `t` mapped
/// to `-t`: its range `[a, b]` becomes `[-b, -a]`. The curve is carried in
/// its exact NURBS form.
fn reversed_pcurve(curve: &Curve2D) -> Option<Curve2D> {
    let mut nurbs = curve.as_nurbs_curve().ok()?;
    let range = nurbs.parameter_range();
    nurbs.reverse().ok()?;
    // Mirroring within the range maps `k` to `a + b - k`; shift by
    // `-(a + b)` to land on `-k`.
    let shift = range.start + range.end;
    let data = nurbs.get_data();
    let knots: Vec<f64> = data.knots.iter().map(|k| k - shift).collect();
    let shifted = if data.is_rational {
        NurbsCurve2::create_rational(
            &data.control_points,
            data.degree,
            &knots,
            &data.weights,
            data.is_periodic,
        )
    } else {
        NurbsCurve2::create_non_rational(
            &data.control_points,
            data.degree,
            &knots,
            data.is_periodic,
        )
    };
    shifted.ok().map(Curve2D::Nurbs)
}

/// Flips a single co-edge's sense. Its parameter-space curve, its loop's
/// order and its edge are unchanged, so the curve then runs against the
/// co-edge and the loop's chaining may break; re-run
/// [`crate::validity::check`] after repairing.
pub fn flip_coedge(topo: &mut Topology, id: CoEdgeId) {
    if let Some(c) = topo.parts_mut().coedges.get_mut(id.index() as usize) {
        c.forward = !c.forward;
    }
}

/// The largest distance merged when no cap is given.
const SEARCH_LIMIT: f64 = 0.1;

/// Slack on the cap test.
const CAP_SLACK: f64 = 1e-11;

/// Merges vertices closer than `tolerance` (strictly). The distance searched
/// is `tolerance`, limited to `cap` when one is given and to 0.1 otherwise,
/// and a pair farther apart than `cap` is never merged.
///
/// Only vertices at the ends of edges take part, in the order the checker
/// visits them. Each vertex not yet in a group seeds one, and the group
/// gathers the vertices within the distance of the seed (closeness is not
/// chained). The pairs of a group are then merged in order, the earlier
/// vertex surviving at its own position, except that two vertices on faces
/// of different shells, or on two different wires each, are kept apart. When
/// an edge joins the two vertices directly, the edge and its co-edges are
/// removed; otherwise every edge end at the later vertex moves to the
/// earlier one. The whole pass repeats until nothing changes.
///
/// Edges that come to share both ends are not merged. The result is a new
/// topology whose vertex, edge and co-edge arenas are compacted: survivors
/// keep their order and are renumbered past the removed entries.
#[must_use]
pub fn weld_vertices(topo: &Topology, tolerance: f64, cap: Option<f64>) -> Topology {
    let mut parts = topo.parts().clone();
    let search = match cap {
        Some(cap) => tolerance.min(cap),
        None => tolerance.min(SEARCH_LIMIT),
    };
    loop {
        let current = Topology::from_parts(parts.clone());
        let Some(next) = weld_pass(&current, search, cap) else {
            return current;
        };
        parts = next;
    }
}

/// One welding pass: the merged parts, or `None` when nothing merged.
fn weld_pass(topo: &Topology, search: f64, cap: Option<f64>) -> Option<TopologyParts> {
    let parts = topo.parts();
    let order = VisitOrder::build(topo).vertices;
    let point = |v: VertexId| parts.vertices[v.index() as usize].point;
    let within =
        |a: VertexId, b: VertexId| point(a).distance_squared_to(point(b)) < search * search;
    let (shells, wires) = vertex_owners(topo);
    let apart = |a: VertexId, b: VertexId| {
        let (sa, sb) = (&shells[a.index() as usize], &shells[b.index() as usize]);
        let (wa, wb) = (&wires[a.index() as usize], &wires[b.index() as usize]);
        let other_shell = !sa.is_empty() && !sb.is_empty() && sa.is_disjoint(sb);
        let other_wire = wa.len() == 1 && wb.len() == 1 && wa != wb;
        let beyond_cap = cap.is_some_and(|cap| point(a).distance_to(point(b)) > cap + CAP_SLACK);
        other_shell || other_wire || beyond_cap
    };

    let mut grouped: HashSet<VertexId> = HashSet::new();
    let mut merged_into: Vec<Option<VertexId>> = vec![None; parts.vertices.len()];
    let mut removed_edges: HashSet<EdgeId> = HashSet::new();
    let mut changed = false;
    for (seed_at, &seed) in order.iter().enumerate() {
        if grouped.contains(&seed) {
            continue;
        }
        let group: Vec<VertexId> = std::iter::once(seed)
            .chain(
                order[seed_at + 1..]
                    .iter()
                    .copied()
                    .filter(|&v| !grouped.contains(&v) && within(seed, v)),
            )
            .collect();
        grouped.extend(group.iter().copied());
        for i in 0..group.len() {
            for j in i + 1..group.len() {
                let (a, b) = (group[i], group[j]);
                if merged_into[a.index() as usize].is_some()
                    || merged_into[b.index() as usize].is_some()
                    || !within(a, b)
                    || apart(a, b)
                {
                    continue;
                }
                merged_into[b.index() as usize] = Some(a);
                changed = true;
                for (index, edge) in parts.edges.iter().enumerate() {
                    let ends = (edge.start, edge.end);
                    if ends == (a, b) || ends == (b, a) {
                        removed_edges.insert(EdgeId::new(index as u32));
                    }
                }
            }
        }
    }
    changed.then(|| rebuild(parts, &merged_into, &removed_edges))
}

/// For every vertex, the shells of the faces and the wires whose co-edges
/// use an edge ending at it.
fn vertex_owners(topo: &Topology) -> (Vec<HashSet<ShellId>>, Vec<HashSet<WireId>>) {
    let parts = topo.parts();
    let mut shells = vec![HashSet::new(); parts.vertices.len()];
    let mut wires = vec![HashSet::new(); parts.vertices.len()];
    for coedge in &parts.coedges {
        let Some(edge) = topo.edge(coedge.edge) else {
            continue;
        };
        let shell = coedge
            .in_loop()
            .and_then(|l| topo.loop_(l))
            .and_then(|l| topo.face(l.face))
            .map(|f| f.shell);
        for v in [edge.start, edge.end] {
            let slot = v.index() as usize;
            if slot >= parts.vertices.len() {
                continue;
            }
            if let Some(shell) = shell {
                shells[slot].insert(shell);
            }
            if let Some(wire) = coedge.in_wire() {
                wires[slot].insert(wire);
            }
        }
    }
    (shells, wires)
}

/// The parts with merged vertices folded into their survivors and the
/// collapsed edges and their co-edges removed, arenas compacted.
fn rebuild(
    parts: &TopologyParts,
    merged_into: &[Option<VertexId>],
    removed_edges: &HashSet<EdgeId>,
) -> TopologyParts {
    let survivor = |v: VertexId| {
        let mut v = v;
        while let Some(Some(into)) = merged_into.get(v.index() as usize) {
            v = *into;
        }
        v
    };
    // Vertices: survivors keep their order.
    let mut vertex_map: Vec<u32> = Vec::with_capacity(parts.vertices.len());
    let mut vertices: Vec<Vertex> = Vec::new();
    for (index, vertex) in parts.vertices.iter().enumerate() {
        if merged_into[index].is_none() {
            vertex_map.push(vertices.len() as u32);
            vertices.push(vertex.clone());
        } else {
            vertex_map.push(u32::MAX);
        }
    }
    let map_vertex = |v: VertexId| {
        let v = survivor(v);
        VertexId::new(
            vertex_map
                .get(v.index() as usize)
                .copied()
                .unwrap_or(v.index()),
        )
    };
    // Edges, without the collapsed ones.
    let mut edge_map: Vec<Option<u32>> = Vec::with_capacity(parts.edges.len());
    let mut edges: Vec<Edge> = Vec::new();
    for (index, edge) in parts.edges.iter().enumerate() {
        if removed_edges.contains(&EdgeId::new(index as u32)) {
            edge_map.push(None);
        } else {
            edge_map.push(Some(edges.len() as u32));
            edges.push(Edge {
                start: map_vertex(edge.start),
                end: map_vertex(edge.end),
                ..edge.clone()
            });
        }
    }
    let map_edge = |e: EdgeId| -> Option<EdgeId> {
        match edge_map.get(e.index() as usize) {
            Some(Some(new)) => Some(EdgeId::new(*new)),
            Some(None) => None,
            None => Some(e),
        }
    };
    // Co-edges, without those of collapsed edges.
    let mut coedge_map: Vec<Option<u32>> = Vec::with_capacity(parts.coedges.len());
    let mut coedges: Vec<CoEdge> = Vec::new();
    for coedge in &parts.coedges {
        match map_edge(coedge.edge) {
            Some(edge) => {
                coedge_map.push(Some(coedges.len() as u32));
                coedges.push(CoEdge {
                    edge,
                    ..coedge.clone()
                });
            }
            None => coedge_map.push(None),
        }
    }
    let map_coedges = |list: &[CoEdgeId]| -> Vec<CoEdgeId> {
        list.iter()
            .filter_map(|c| match coedge_map.get(c.index() as usize) {
                Some(Some(new)) => Some(CoEdgeId::new(*new)),
                Some(None) => None,
                None => Some(*c),
            })
            .collect()
    };
    let mut loops = parts.loops.clone();
    for l in &mut loops {
        l.coedges = map_coedges(&l.coedges);
    }
    let mut wires = parts.wires.clone();
    for w in &mut wires {
        w.coedges = map_coedges(&w.coedges);
    }
    TopologyParts {
        vertices,
        edges,
        coedges,
        loops,
        wires,
        faces: parts.faces.clone(),
        shells: parts.shells.clone(),
        lumps: parts.lumps.clone(),
        bodies: parts.bodies.clone(),
    }
}
