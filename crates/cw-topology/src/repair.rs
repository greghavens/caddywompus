//! In-place repairs.
//!
//! [`reverse_loop`] flips every co-edge of a loop: the loop keeps its order
//! and its chaining, and the face orientation flips (this is what a
//! consistently oriented shell does to a mis-oriented face). [`flip_coedge`]
//! flips a single co-edge (the kernel's Euler-operator direction flip); it can
//! break the loop's chaining, so re-run [`crate::validity::check`] after
//! repairing.

use crate::ids::{CoEdgeId, LoopId};
use crate::topology::Topology;

/// Flips every co-edge of a loop (each turns opposed-to-its-edge or not).
/// Chaining is preserved; the face orientation flips.
pub fn reverse_loop(topo: &mut Topology, id: LoopId) {
    let coedges: Vec<CoEdgeId> = topo
        .loop_(id)
        .map(|l| l.coedges.clone())
        .unwrap_or_default();
    for coedge in coedges {
        if let Some(c) = topo.parts_mut().coedges.get_mut(coedge.index() as usize) {
            c.forward = !c.forward;
        }
    }
}

/// Flips a single co-edge's direction. The loop's chaining may break; re-run
/// [`crate::validity::check`] after repairing.
pub fn flip_coedge(topo: &mut Topology, id: CoEdgeId) {
    if let Some(c) = topo.parts_mut().coedges.get_mut(id.index() as usize) {
        c.forward = !c.forward;
    }
}
