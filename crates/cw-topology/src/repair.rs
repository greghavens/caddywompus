//! In-place repairs.
//!
//! [`reverse_loop`] reverses a loop's cyclic order and flips every co-edge:
//! the loop stays a closed chain and the face orientation flips (this is what
//! a consistently oriented shell does to a mis-oriented face). [`flip_coedge`]
//! flips a single co-edge (the kernel's Euler-operator direction flip); it can
//! break the loop's chaining, so re-run [`crate::validity::check`] after
//! repairing. [`weld_vertices`] is the explicit tolerance-based merge of
//! coincident vertices that updates the edge incidence.

use crate::entities::{Edge, TopologyParts, Vertex};
use crate::ids::{CoEdgeId, LoopId, VertexId};
use crate::topology::Topology;

/// Flips every co-edge of a loop: reverses the cyclic order as well as each
/// co-edge's direction, so the chained loop stays a closed chain (the kernel
/// reverses the loop and flips every co-edge). The face orientation flips.
/// Only co-edges that genuinely belong to this loop are flipped, each at
/// most once: a stored loop listing another loop's co-edge or a duplicate
/// cannot corrupt the other loop or flip the same co-edge twice.
pub fn reverse_loop(topo: &mut Topology, id: LoopId) {
    let Some(loop_) = topo.loop_(id) else {
        return;
    };
    // Membership first: only co-edges naming this loop, each listed once.
    let mut members: Vec<usize> = Vec::new();
    for &coedge in &loop_.coedges {
        let slot = coedge.index() as usize;
        if let Some(c) = topo.parts().coedges.get(slot)
            && c.in_loop == id
            && !members.contains(&slot)
        {
            members.push(slot);
        }
    }
    for &slot in &members {
        if let Some(c) = topo.parts_mut().coedges.get_mut(slot) {
            c.forward = !c.forward;
        }
    }
    if let Some(loop_) = topo.parts_mut().loops.get_mut(id.index() as usize) {
        loop_.coedges = members
            .iter()
            .rev()
            .map(|&slot| CoEdgeId::new(slot as u32))
            .collect();
    }
}

/// Flips a single co-edge's direction. The loop's chaining may break; re-run
/// [`crate::validity::check`] after repairing.
pub fn flip_coedge(topo: &mut Topology, id: CoEdgeId) {
    if let Some(c) = topo.parts_mut().coedges.get_mut(id.index() as usize) {
        c.forward = !c.forward;
    }
}

/// Welds vertices that coincide within `tolerance`: each duplicate is merged
/// into the earliest vertex at its position and every edge endpoint is
/// rewritten to the surviving vertex, so junctions that were merely
/// coincident become properly shared. Comparison is against surviving
/// representatives only: a point that itself moved to a representative is
/// not a welding target, so no endpoint is ever moved farther than
/// `tolerance` from its original position. Nothing else changes — co-edges,
/// loops and the rest of the hierarchy reference edges, not vertices — and
/// the incidence stays consistent. Dangling edge endpoints stay dangling.
#[must_use]
pub fn weld_vertices(topo: &Topology, tolerance: f64) -> Topology {
    let parts = topo.parts();
    // The earliest vertex of each tolerance group, by original index.
    let mut group_of: Vec<u32> = Vec::with_capacity(parts.vertices.len());
    for (index, vertex) in parts.vertices.iter().enumerate() {
        let mut group = index as u32;
        for (earlier, &keep) in group_of.iter().enumerate() {
            if keep == earlier as u32
                && parts.vertices[earlier]
                    .point
                    .is_equal_to_by_tolerance(vertex.point, tolerance)
            {
                group = keep;
                break;
            }
        }
        group_of.push(group);
    }
    // Compact: survivors keep original order, each old index maps to its
    // survivor's new index.
    let mut remap: Vec<u32> = Vec::with_capacity(parts.vertices.len());
    let mut vertices: Vec<Vertex> = Vec::new();
    for (index, vertex) in parts.vertices.iter().enumerate() {
        if group_of[index] == index as u32 {
            remap.push(vertices.len() as u32);
            vertices.push(vertex.clone());
        } else {
            let keep = group_of[index] as usize;
            remap.push(remap[keep]);
        }
    }
    let remapped = |id: VertexId| {
        VertexId::new(
            usize::try_from(id.index())
                .ok()
                .and_then(|slot| remap.get(slot).copied())
                .unwrap_or(id.index()),
        )
    };
    let edges: Vec<Edge> = parts
        .edges
        .iter()
        .map(|edge| Edge {
            curve: edge.curve.clone(),
            start: remapped(edge.start),
            end: remapped(edge.end),
        })
        .collect();
    Topology::from_parts(TopologyParts {
        vertices,
        edges,
        coedges: parts.coedges.clone(),
        loops: parts.loops.clone(),
        faces: parts.faces.clone(),
        shells: parts.shells.clone(),
        lumps: parts.lumps.clone(),
        bodies: parts.bodies.clone(),
    })
}
