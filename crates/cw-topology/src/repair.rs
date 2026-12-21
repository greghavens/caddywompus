//! In-place repairs.
//!
//! [`reverse_loop`] reverses a loop's cyclic order and flips every co-edge:
//! the loop stays a closed chain and the face orientation flips (this is what
//! a consistently oriented shell does to a mis-oriented face). [`flip_coedge`]
//! flips a single co-edge (the kernel's Euler-operator direction flip); it can
//! break the loop's chaining, so re-run [`crate::validity::check`] after
//! repairing.

use crate::ids::{CoEdgeId, LoopId};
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
