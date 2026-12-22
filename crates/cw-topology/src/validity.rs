//! The structural validity checks.
//!
//! [`check`] runs every check and collects all problems. The geometric
//! checks work at the modelling resolution [`RESOLUTION`] (1e-6 cm). The
//! rules:
//!
//! - **References**: every co-edge, loop, wire and face reference must
//!   resolve (a dangling one is `broken-coedge-structure`); a co-edge is
//!   owned by a loop or by a wire, and a wire by a shell or by its body.
//! - **Edges**: an edge with a curve must agree with its end vertices
//!   (outcome code 37); an edge without a curve (degenerate) must start and
//!   end at one vertex (`edge-without-geometry`). Around every edge the
//!   co-edges bounding single-sided faces must alternate in direction, in
//!   ring order ([`traversal::coedge_ring`](crate::traversal::coedge_ring)):
//!   two uses run opposite ways, including the two uses of a seam in one
//!   loop, and a non-manifold edge (three or more uses, which is allowed)
//!   needs its uses alternating around it (`misoriented-faces`).
//!   Double-sided faces, as sheet bodies have, are exempt. An edge repeated
//!   on one face through different loops is outcome code 41.
//! - **Vertices**: the co-edges at a vertex form one fan (not checked where
//!   a non-manifold edge meets the vertex), and no vertex lies on the
//!   interior of an edge it does not bound (`vertex-on-edge`).
//! - **Loops**: an empty loop is outcome code 43; consecutive co-edges must
//!   chain vertex-to-vertex, cyclically (`broken-coedge-structure`). Every
//!   loop co-edge must lie on its face: its start and end vertices within
//!   the resolution of the face surface (`vertex-not-on-face`), and its
//!   edge curve too, sampled at 21 evenly spaced parameters
//!   (`coedge-off-face`).
//! - **Faces**: a face without loops is outcome code 33, except on a sphere
//!   or a torus (a full sphere or torus face has none). The loops are
//!   classified ([`loops::loop_type`](crate::loops::loop_type)): at most one
//!   outer loop (so a hole wound like the outer loop fails); every hole and
//!   unclassifiable loop inside the outer loop; holes outside each other;
//!   at most two separating loops, each containing the other and every
//!   hole; a face of holes only on a sphere or torus; no vertex shared by
//!   two loops (`face-loop-error`). The loops causing a containment failure
//!   are named (`inner-loop-outside-outer`). A cone face whose region
//!   encloses the apex needs a degenerate edge or a loop vertex there
//!   (`cone-apex-missing`). On a planar face every loop must also be simple
//!   and holes must not cross or touch each other.
//! - **Shells**: a shell marked closed must have no boundary edge (an edge
//!   with a single co-edge reachable from its faces; degenerate edges do
//!   not bound anything), `closed-shell-with-boundary`, and its faces must
//!   be connected.
//! - **Wires**: a wire must have co-edges (`wire-without-coedges`).

use std::collections::{HashMap, HashSet};

use cw_geom::{Curve3D, Surface};
use cw_math::Tolerance;
use cw_math::eval::CurveEvaluator;

use crate::entities::{CoEdgeOwner, FaceSides, TopologyParts, WireOwner};
use crate::error::{EntityKind, FaceLoopProblem, TopologyError};
use crate::ids::{CoEdgeId, EdgeId, FaceId, LoopId, LumpId, ShellId, VertexId, WireId};
use crate::loops::{LoopType, UvLoop, singular_parameter};
use crate::planar;
use crate::topology::Topology;

/// The modelling resolution (cm): the distance under which points, curves
/// and surfaces count as touching in the geometric checks.
pub const RESOLUTION: f64 = 1e-6;

/// Samples per co-edge for the on-surface check (both ends included).
const ON_FACE_SAMPLES: usize = 21;

/// Runs every structural check and collects all problems, in entity order.
#[must_use]
pub fn check(topo: &Topology) -> Vec<TopologyError> {
    let mut problems = Vec::new();
    problems.extend(check_references(topo));
    problems.extend(check_edges(topo));
    problems.extend(check_vertices(topo));
    problems.extend(check_vertices_on_edges(topo));
    problems.extend(check_loops(topo));
    problems.extend(check_faces(topo));
    problems.extend(check_shells(topo));
    problems.extend(check_wires(topo));
    problems
}

/// The vertex fans: the co-edges incident to each vertex must form one fan —
/// a single cycle at an interior vertex or a single path at a sheet boundary.
/// Two disconnected fans (faces meeting at the vertex without sharing an
/// edge) or a branching fan are non-manifold.
fn check_vertices(topo: &Topology) -> Vec<TopologyError> {
    let fans = FanIndex::build(topo);
    let mut problems = Vec::new();
    for index in 0..topo.parts().vertices.len() {
        if !fans.fan_is_manifold(topo, index) {
            problems.push(TopologyError::BrokenVertexFan {
                index: index as u32,
            });
        }
    }
    problems
}

/// Whether the co-edges incident to vertex `index` form one fan. The fan is
/// built on directed edge-end occurrences: every co-edge contributes its
/// start-end node (placed at the edge's start vertex) and its end-end node
/// (placed at the edge's end vertex), so a self-loop keeps both ends as
/// distinct nodes. Neighbours are linked two ways: across a shared
/// edge-end — the uses of one end of one edge; an end with more than two
/// uses belongs to a non-manifold edge, where the fan rule does not apply — and
/// across consecutive co-edges of one face's loop that meet at the vertex
/// (a single-co-edge loop wraps its own exit onto its entry). The fan must
/// be one connected component in which every occurrence has degree two (an
/// interior cycle) or exactly two occurrences have degree one (a sheet
/// boundary path). Occurrences with no link at all carry no fan structure;
/// malformed chaining around them is reported by the loop and reference
/// checks.
#[must_use]
pub fn vertex_fan_is_manifold(topo: &Topology, index: usize) -> bool {
    if topo.parts().vertices.get(index).is_none() {
        return true; // dangling vertex ids are reported elsewhere
    }
    FanIndex::build(topo).fan_is_manifold(topo, index)
}

/// The fan incidences of the whole topology, indexed once: for every vertex
/// the directed edge-end occurrences at it, and the face-chain links between
/// consecutive co-edges meeting at it. Built in a single pass over the
/// co-edges and loops, so validating every vertex costs one incidence pass
/// plus the per-vertex fan checks instead of rescanning the co-edges and
/// loops per vertex.
pub(crate) struct FanIndex {
    /// Per vertex, the (co-edge slot, end flag) occurrences at it.
    occurrences: Vec<Vec<(usize, u8)>>,
    /// Per vertex, the (node, node) face-chain links meeting at it.
    face_links: Vec<Vec<(usize, usize)>>,
}

impl FanIndex {
    pub(crate) fn build(topo: &Topology) -> FanIndex {
        let parts = topo.parts();
        let vertex_count = parts.vertices.len();
        let mut occurrences: Vec<Vec<(usize, u8)>> = vec![Vec::new(); vertex_count];
        for (slot, coedge) in parts.coedges.iter().enumerate() {
            if coedge.in_loop().is_none() {
                continue; // wire co-edges bound no face and join no fan
            }
            let Some(edge) = parts.edges.get(coedge.edge.index() as usize) else {
                continue; // dangling edge; reported elsewhere
            };
            if let Some(v) = vertex_slot(edge.start, vertex_count) {
                occurrences[v].push((slot, 0));
            }
            if let Some(v) = vertex_slot(edge.end, vertex_count) {
                occurrences[v].push((slot, 1));
            }
        }
        let mut face_links: Vec<Vec<(usize, usize)>> = vec![Vec::new(); vertex_count];
        for (loop_index, loop_) in parts.loops.iter().enumerate() {
            // A loop past the u32 id capacity cannot be named by any co-edge
            // (in_loop is a u32 id); skipping it keeps a wrapped id from
            // matching an unrelated loop.
            let Ok(loop_slot) = u32::try_from(loop_index) else {
                continue;
            };
            let id = crate::ids::LoopId::new(loop_slot);
            let n = loop_.coedges.len();
            if n == 0 {
                continue;
            }
            for i in 0..n {
                let slot_a = loop_.coedges[i].index() as usize;
                let slot_b = loop_.coedges[(i + 1) % n].index() as usize;
                let Some(a) = parts.coedges.get(slot_a) else {
                    continue;
                };
                let Some(b) = parts.coedges.get(slot_b) else {
                    continue;
                };
                // Only co-edges that genuinely belong to the loop count.
                if a.in_loop() != Some(id) || b.in_loop() != Some(id) {
                    continue;
                }
                let Some(a_edge) = parts.edges.get(a.edge.index() as usize) else {
                    continue;
                };
                let Some(b_edge) = parts.edges.get(b.edge.index() as usize) else {
                    continue;
                };
                // Traversal direction picks which end each co-edge exits and
                // enters at; the linked occurrences must sit at one vertex.
                let a_exit_end = if a.forward { 1 } else { 0 };
                let b_entry_end = if b.forward { 0 } else { 1 };
                let a_exit_vertex = if a.forward { a_edge.end } else { a_edge.start };
                let b_entry_vertex = if b.forward { b_edge.start } else { b_edge.end };
                if a_exit_vertex != b_entry_vertex {
                    continue;
                }
                let Some(v) = vertex_slot(a_exit_vertex, vertex_count) else {
                    continue; // dangling vertex; reported elsewhere
                };
                let a_node = slot_a * 2 + a_exit_end as usize;
                let b_node = slot_b * 2 + b_entry_end as usize;
                if a_node != b_node {
                    face_links[v].push((a_node, b_node));
                }
            }
        }
        FanIndex {
            occurrences,
            face_links,
        }
    }

    /// The per-vertex fan check over the indexed incidences: edge links and
    /// face links are assembled from the vertex's own rows only, then the
    /// fan is one connected component of degree-two occurrences (an interior
    /// cycle) or with exactly two degree-one occurrences (a sheet boundary).
    pub(crate) fn fan_is_manifold(&self, topo: &Topology, index: usize) -> bool {
        let parts = topo.parts();
        // Node ids are `slot * 2 + flag`, so every co-edge has exactly two
        // nodes; the flag names which end of the edge the node sits at.
        let occurrences = &self.occurrences[index];
        if occurrences.is_empty() {
            return true;
        }
        let node_id = |slot: usize, end: u8| slot * 2 + end as usize;
        let mut adjacency = vec![Vec::new(); parts.coedges.len() * 2];
        let mut linked_any = false;

        // Edge links. The uses of one end of a non-self-loop edge are
        // neighbours; an end with more than two uses belongs to a non-manifold
        // edge, where the fan rule does not apply. A self-loop edge (start == end) has
        // both ends at this vertex: its two uses are paired cross-wise — each
        // use's start occurrence with the other's end occurrence — which keeps
        // the closed edge's occurrences in a single fan instead of two; more
        // than two uses make the edge non-manifold as well.
        let mut end_groups: std::collections::BTreeMap<(u32, u8), Vec<usize>> =
            std::collections::BTreeMap::new();
        let mut selfloop_slots: std::collections::BTreeMap<u32, Vec<usize>> =
            std::collections::BTreeMap::new();
        for &(slot, end) in occurrences {
            let edge_index = parts.coedges[slot].edge.index();
            let Some(edge) = parts.edges.get(edge_index as usize) else {
                continue; // unreachable: the index holds resolved edges only
            };
            if edge.start == edge.end {
                if end == 0 {
                    // the start occurrence suffices; a self-loop has both
                    selfloop_slots.entry(edge_index).or_default().push(slot);
                }
            } else {
                end_groups
                    .entry((edge_index, end))
                    .or_default()
                    .push(node_id(slot, end));
            }
        }
        for members in end_groups.values() {
            if members.len() > 2 {
                return true; // a non-manifold edge: no fan rule here
            }
            if members.len() == 2 {
                adjacency[members[0]].push(members[1]);
                adjacency[members[1]].push(members[0]);
                linked_any = true;
            }
        }
        for slots in selfloop_slots.values() {
            if slots.len() > 2 {
                return true; // a non-manifold self-loop edge
            }
            if slots.len() == 2 {
                let (a, b) = (slots[0], slots[1]);
                adjacency[node_id(a, 0)].push(node_id(b, 1));
                adjacency[node_id(b, 1)].push(node_id(a, 0));
                adjacency[node_id(a, 1)].push(node_id(b, 0));
                adjacency[node_id(b, 0)].push(node_id(a, 1));
                linked_any = true;
            }
        }

        // Face links: the indexed chain pairs meeting at this vertex,
        // linked at the first co-edge's exit occurrence and the second's
        // entry occurrence; a repeated pair is skipped.
        for &(a_node, b_node) in &self.face_links[index] {
            if !adjacency[a_node].contains(&b_node) {
                adjacency[a_node].push(b_node);
                adjacency[b_node].push(a_node);
                linked_any = true;
            }
        }

        if !linked_any {
            // No fan structure to check at this vertex; anything malformed
            // around these occurrences is reported by the other checks.
            return true;
        }

        // One connected component, no occurrence with more than two
        // neighbours, and either every occurrence paired (a cycle) or exactly
        // two open ends (a path).
        let mut seen = vec![false; parts.coedges.len() * 2];
        let mut components = 0;
        let mut open_ends = 0;
        for &(slot, end) in occurrences {
            let start = node_id(slot, end);
            if !seen[start] {
                components += 1;
                let mut stack = vec![start];
                seen[start] = true;
                while let Some(node) = stack.pop() {
                    if adjacency[node].len() > 2 {
                        return false;
                    }
                    if adjacency[node].is_empty() {
                        // an isolated occurrence beside a linked fan splits
                        // the component count below; nothing else to check
                    } else if adjacency[node].len() == 1 {
                        open_ends += 1;
                    }
                    for &neighbour in &adjacency[node] {
                        if !seen[neighbour] {
                            seen[neighbour] = true;
                            stack.push(neighbour);
                        }
                    }
                }
            }
        }
        components == 1 && (open_ends == 0 || open_ends == 2)
    }
}

/// The vertex slot of `id`, or `None` when it dangles past the arena (the
/// reference checks report dangling ids).
fn vertex_slot(id: crate::ids::VertexId, vertex_count: usize) -> Option<usize> {
    usize::try_from(id.index())
        .ok()
        .filter(|slot| *slot < vertex_count)
}

/// Every reference inside the topology resolves.
fn check_references(topo: &Topology) -> Vec<TopologyError> {
    let mut problems = Vec::new();
    let parts = topo.parts();
    for (index, coedge) in parts.coedges.iter().enumerate() {
        let edge_ok = parts.edges.get(coedge.edge.index() as usize).is_some();
        let owner_ok = match coedge.owner {
            CoEdgeOwner::Loop(l) => parts.loops.get(l.index() as usize).is_some(),
            CoEdgeOwner::Wire(w) => parts.wires.get(w.index() as usize).is_some(),
        };
        if !edge_ok || !owner_ok {
            problems.push(TopologyError::BrokenCoedgeStructure {
                index: index as u32,
            });
        }
        // A dangling edge reference sits outside the hierarchy (edges are
        // not parent-child entities), so the hierarchy pass does not report
        // it: name it here with both the referring entity and the bad
        // reference. A dangling owner reference is a hierarchy reference and
        // the hierarchy pass reports it.
        if !edge_ok {
            problems.push(TopologyError::DanglingReference {
                entity: format!("co-edge {index}"),
                reference: format!("edge {}", coedge.edge.index()),
            });
        }
    }
    for (index, loop_) in parts.loops.iter().enumerate() {
        if parts.faces.get(loop_.face.index() as usize).is_none() {
            problems.push(TopologyError::BrokenCoedgeStructure {
                index: index as u32,
            });
        }
    }
    for (index, face) in parts.faces.iter().enumerate() {
        if parts.shells.get(face.shell.index() as usize).is_none() {
            problems.push(TopologyError::BrokenCoedgeStructure {
                index: index as u32,
            });
        }
    }
    // Edge → its two end vertices.
    for (index, edge) in parts.edges.iter().enumerate() {
        for (which, vertex) in [("start", edge.start), ("end", edge.end)] {
            if parts.vertices.get(vertex.index() as usize).is_none() {
                problems.push(TopologyError::DanglingReference {
                    entity: format!("edge {index}"),
                    reference: format!("{which} vertex {}", vertex.index()),
                });
            }
        }
    }
    check_hierarchy(parts, &mut problems);
    problems
}

/// The hierarchy, loop and wire membership, in both directions: every child
/// exists exactly once under its declared parent, names an existing parent
/// that lists it, and every listed child names the parent back. The
/// validating constructors keep this consistent; stored parts may not.
fn check_hierarchy(parts: &TopologyParts, problems: &mut Vec<TopologyError>) {
    let bodies: Vec<&[LumpId]> = parts.bodies.iter().map(|b| b.lumps.as_slice()).collect();
    check_level(
        problems,
        EntityKind::Body,
        EntityKind::Lump,
        &bodies,
        parts.lumps.len(),
        |l| l.index(),
        |l| parts.lumps.get(l as usize).map(|x| Some(x.body.index())),
    );
    let lumps: Vec<&[ShellId]> = parts.lumps.iter().map(|l| l.shells.as_slice()).collect();
    check_level(
        problems,
        EntityKind::Lump,
        EntityKind::Shell,
        &lumps,
        parts.shells.len(),
        |s| s.index(),
        |s| parts.shells.get(s as usize).map(|x| Some(x.lump.index())),
    );
    let shells: Vec<&[FaceId]> = parts.shells.iter().map(|s| s.faces.as_slice()).collect();
    check_level(
        problems,
        EntityKind::Shell,
        EntityKind::Face,
        &shells,
        parts.faces.len(),
        |f| f.index(),
        |f| parts.faces.get(f as usize).map(|x| Some(x.shell.index())),
    );
    let faces: Vec<&[LoopId]> = parts.faces.iter().map(|f| f.loops.as_slice()).collect();
    check_level(
        problems,
        EntityKind::Face,
        EntityKind::Loop,
        &faces,
        parts.loops.len(),
        |l| l.index(),
        |l| parts.loops.get(l as usize).map(|x| Some(x.face.index())),
    );
    let loops: Vec<&[CoEdgeId]> = parts.loops.iter().map(|l| l.coedges.as_slice()).collect();
    check_level(
        problems,
        EntityKind::Loop,
        EntityKind::CoEdge,
        &loops,
        parts.coedges.len(),
        |c| c.index(),
        |c| {
            parts
                .coedges
                .get(c as usize)
                .map(|x| x.in_loop().map(LoopId::index))
        },
    );
    let wires: Vec<&[CoEdgeId]> = parts.wires.iter().map(|w| w.coedges.as_slice()).collect();
    check_level(
        problems,
        EntityKind::Wire,
        EntityKind::CoEdge,
        &wires,
        parts.coedges.len(),
        |c| c.index(),
        |c| {
            parts
                .coedges
                .get(c as usize)
                .map(|x| x.in_wire().map(WireId::index))
        },
    );
    let shell_wires: Vec<&[WireId]> = parts.shells.iter().map(|s| s.wires.as_slice()).collect();
    check_level(
        problems,
        EntityKind::Shell,
        EntityKind::Wire,
        &shell_wires,
        parts.wires.len(),
        |w| w.index(),
        |w| {
            parts.wires.get(w as usize).map(|x| match x.owner {
                WireOwner::Shell(s) => Some(s.index()),
                WireOwner::Body(_) => None,
            })
        },
    );
    let body_wires: Vec<&[WireId]> = parts.bodies.iter().map(|b| b.wires.as_slice()).collect();
    check_level(
        problems,
        EntityKind::Body,
        EntityKind::Wire,
        &body_wires,
        parts.wires.len(),
        |w| w.index(),
        |w| {
            parts.wires.get(w as usize).map(|x| match x.owner {
                WireOwner::Body(b) => Some(b.index()),
                WireOwner::Shell(_) => None,
            })
        },
    );
}

/// One parent → child incidence level. Every listed child is checked for
/// existence, single occurrence and agreement with its reverse reference;
/// every existing child at this level must also name an existing parent that
/// lists it (the orphan direction). `named_parent` gives `None` for a
/// missing child, `Some(None)` for a child owned by a parent of another kind
/// (a wire co-edge seen from the loop level) and `Some(Some(p))` otherwise.
/// The level's incidences are indexed once up front, so duplicate
/// detection, the reverse agreement and the orphan pass are linear in the
/// lists instead of rescanning them per parent.
fn check_level<I: Copy>(
    problems: &mut Vec<TopologyError>,
    parent_kind: EntityKind,
    child_kind: EntityKind,
    parents: &[&[I]],
    child_count: usize,
    child_index_of: impl Fn(I) -> u32,
    named_parent: impl Fn(u32) -> Option<Option<u32>>,
) {
    let parent_label = parent_kind.name();
    let child_label = child_kind.name();
    let parent_count = parents.len();
    // Index the level once: the parents listing each child.
    let mut listed_by: std::collections::BTreeMap<u32, Vec<usize>> =
        std::collections::BTreeMap::new();
    for (pi, list) in parents.iter().enumerate() {
        for &child in *list {
            listed_by.entry(child_index_of(child)).or_default().push(pi);
        }
    }
    // Forward: the listed children — existence, single occurrence within the
    // listing parent and agreement with the child's declared parent.
    for (pi, list) in parents.iter().enumerate() {
        let mut listed: HashSet<u32> = HashSet::new();
        for &child in *list {
            let ci = child_index_of(child);
            if !listed.insert(ci) {
                problems.push(TopologyError::HierarchyMismatch {
                    entity: format!("{parent_label} {pi}"),
                    reference: format!("{child_label} {ci} listed twice"),
                });
            }
            match named_parent(ci) {
                None => problems.push(TopologyError::DanglingReference {
                    entity: format!("{parent_label} {pi}"),
                    reference: format!("{child_label} {ci}"),
                }),
                Some(None) => problems.push(TopologyError::HierarchyMismatch {
                    entity: format!("{parent_label} {pi}"),
                    reference: format!("{child_label} {ci} is owned by no {parent_label}"),
                }),
                Some(Some(named)) if (named as usize) < parent_count && named as usize != pi => {
                    problems.push(TopologyError::HierarchyMismatch {
                        entity: format!("{parent_label} {pi}"),
                        reference: format!("{child_label} {ci} names {parent_label} {named}"),
                    });
                }
                // A dangling parent reference is reported by the reverse
                // pass below, whether or not the child is listed here.
                Some(Some(_)) => {}
            }
        }
    }
    // Reverse: a single pass over the child arena, iterating the length as
    // usize so an arena at the u32 capacity boundary is still scanned (the
    // `child_count as u32` cast would wrap 2^32 onto 0 and skip every child).
    // A child whose declared parent does not exist is dangling; one that
    // names an existing parent must be listed under it. Slots past u32::MAX
    // cannot be named by any entity id, so no parent can reference them;
    // the arena capacity validation reports such an arena.
    for ci in 0..child_count {
        let Some(ci) = u32::try_from(ci).ok() else {
            break;
        };
        if let Some(Some(named)) = named_parent(ci) {
            if (named as usize) >= parent_count {
                problems.push(TopologyError::DanglingReference {
                    entity: format!("{child_label} {ci}"),
                    reference: format!("{parent_label} {named}"),
                });
            } else if !listed_by
                .get(&ci)
                .is_some_and(|listing_parents| listing_parents.contains(&(named as usize)))
            {
                problems.push(TopologyError::HierarchyMismatch {
                    entity: format!("{child_label} {ci}"),
                    reference: format!("not listed under {parent_label} {named}"),
                });
            }
        }
    }
}

/// Edge geometry and the order of the co-edges around every edge.
fn check_edges(topo: &Topology) -> Vec<TopologyError> {
    let mut problems = Vec::new();
    let parts = topo.parts();
    for (edge_index, edge) in parts.edges.iter().enumerate() {
        let index = edge_index as u32;
        if edge.is_degenerate() {
            if edge.start != edge.end {
                problems.push(TopologyError::EdgeWithoutGeometry { index });
            }
        } else {
            check_edge_curve(topo, index, edge, &mut problems);
        }
        if !ring_alternates(topo, EdgeId::new(index)) {
            problems.push(TopologyError::MisorientedFaces { index });
        }
    }
    problems
}

/// Whether the loop co-edges of an edge are in order around it. Walking the
/// ring ([`traversal::coedge_ring`](crate::traversal::coedge_ring)), each
/// use carries a pair of side flags from its face: a single-sided face gives
/// (runs along the edge, runs against it), an embedded double-sided face
/// (true, true) and a sheet face (false, false). Each use's first flag must
/// equal the previous use's second flag, the last use wrapping round to the
/// first. So two single-sided uses must run opposite ways (a seam's two uses
/// in one loop included), two sheet uses pass whatever their directions, and
/// a single-sided face beside a sheet face never passes. Wire co-edges and
/// co-edges whose loop or face dangles take no part; an edge with fewer than
/// two loop uses has no order.
fn ring_alternates(topo: &Topology, edge: EdgeId) -> bool {
    let flags: Vec<(bool, bool)> = crate::traversal::coedge_ring(topo, edge)
        .into_iter()
        .filter_map(|id| {
            let c = topo.coedge(id)?;
            let face = topo.face(topo.loop_(c.in_loop()?)?.face)?;
            Some(match face.sides {
                FaceSides::Single => (c.forward, !c.forward),
                FaceSides::Embedded => (true, true),
                FaceSides::Sheet => (false, false),
            })
        })
        .collect();
    if flags.len() < 2 {
        return true;
    }
    (0..flags.len()).all(|i| {
        let previous = flags[(i + flags.len() - 1) % flags.len()];
        flags[i].0 == previous.1
    })
}


/// The edge's curve must be valid bounded edge geometry — arc, circle,
/// ellipse, elliptical arc, line or NURBS, not an infinite line or a polyline
/// — and the curve points at the edge's start and end parameters must agree
/// with the end vertices' points under the global point tolerance (outcome
/// code 37, checked at body-definition time). Evaluation must succeed and
/// every point involved must be finite: a NaN coordinate makes the distance
/// comparison vacuously true. A closed curve used whole must carry one
/// shared vertex at both ends — by id, not merely by coincident points.
fn check_edge_curve(
    topo: &Topology,
    index: u32,
    edge: &crate::entities::Edge,
    problems: &mut Vec<TopologyError>,
) {
    let Some(curve) = edge.curve.as_ref() else {
        return;
    };
    if matches!(curve, Curve3D::InfiniteLine(_) | Curve3D::Polyline(_)) {
        problems.push(TopologyError::EdgeGeometryMismatch { index });
        return;
    }
    // A closed curve used whole carries one shared vertex at both ends:
    // coincident points under two distinct ids do not establish closure.
    if edge.range.is_none() && curve.is_closed() && edge.start != edge.end {
        problems.push(TopologyError::EdgeGeometryMismatch { index });
        return;
    }
    let Some(start_v) = topo.vertex(edge.start) else {
        return; // dangling vertex; reported by check_references
    };
    let Some(end_v) = topo.vertex(edge.end) else {
        return;
    };
    let Some(range) = edge.parameter_range() else {
        return;
    };
    if !range.is_bounded() || range.start > range.end {
        problems.push(TopologyError::EdgeGeometryMismatch { index });
        return;
    }
    let Some((t_start, t_end)) = edge.vertex_parameters() else {
        return;
    };
    // A failed evaluation is a mismatch, not a silent pass: the structural
    // checks cannot judge an edge whose curve they cannot evaluate, and
    // returning would be fail-open.
    let Ok(at_start) = curve.point_at(t_start) else {
        problems.push(TopologyError::EdgeGeometryMismatch { index });
        return;
    };
    let Ok(at_end) = curve.point_at(t_end) else {
        problems.push(TopologyError::EdgeGeometryMismatch { index });
        return;
    };
    let tol_sq = Tolerance::GLOBAL.equal_point * Tolerance::GLOBAL.equal_point;
    // Non-finite coordinates must be rejected before the comparison: every
    // distance built from them is NaN, and NaN > tol_sq is false.
    if !point_is_finite(at_start) || !point_is_finite(at_end) {
        problems.push(TopologyError::EdgeGeometryMismatch { index });
        return;
    }
    if !point_is_finite(start_v.point)
        || !point_is_finite(end_v.point)
        || at_start.distance_squared_to(start_v.point) > tol_sq
        || at_end.distance_squared_to(end_v.point) > tol_sq
    {
        problems.push(TopologyError::EdgeGeometryMismatch { index });
    }
}

/// Whether a point has no NaN or infinite coordinate. Predicates that
/// compare points must reject non-finite data first: every arithmetic
/// comparison against NaN is false, so a vacuous pass would follow.
fn point_is_finite(point: cw_math::Point3) -> bool {
    point.x.is_finite() && point.y.is_finite() && point.z.is_finite()
}

/// Samples per edge for the vertex-on-edge bounding box.
const EDGE_BOX_SAMPLES: usize = 64;

/// No vertex may lie on the interior of an edge it does not bound: within
/// [`RESOLUTION`] of the edge curve at a parameter inside the edge's range,
/// and farther than the resolution from both of the edge's end points. A
/// bounding box of the edge's samples, widened by the longest sample step
/// and the resolution, rules out distant vertices cheaply.
fn check_vertices_on_edges(topo: &Topology) -> Vec<TopologyError> {
    let mut problems = Vec::new();
    let parts = topo.parts();
    for (edge_index, edge) in parts.edges.iter().enumerate() {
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
                Ok(p) if point_is_finite(p) => samples.push(p),
                _ => break,
            }
        }
        if samples.len() != EDGE_BOX_SAMPLES + 1 {
            continue; // unevaluable; the edge-curve check reports it
        }
        let step = samples
            .windows(2)
            .map(|w| w[0].distance_to(w[1]))
            .fold(0.0, f64::max);
        let margin = step + RESOLUTION;
        let (mut lo, mut hi) = (samples[0], samples[0]);
        for p in &samples {
            lo = cw_math::Point3::new(lo.x.min(p.x), lo.y.min(p.y), lo.z.min(p.z));
            hi = cw_math::Point3::new(hi.x.max(p.x), hi.y.max(p.y), hi.z.max(p.z));
        }
        let ends: Vec<cw_math::Point3> = [edge.start, edge.end]
            .iter()
            .filter_map(|&v| topo.vertex(v).map(|x| x.point))
            .collect();
        for (vertex_index, vertex) in parts.vertices.iter().enumerate() {
            let id = VertexId::new(vertex_index as u32);
            if id == edge.start || id == edge.end {
                continue;
            }
            let p = vertex.point;
            if !point_is_finite(p)
                || p.x < lo.x - margin
                || p.y < lo.y - margin
                || p.z < lo.z - margin
                || p.x > hi.x + margin
                || p.y > hi.y + margin
                || p.z > hi.z + margin
            {
                continue;
            }
            if ends.iter().any(|e| e.distance_to(p) <= RESOLUTION) {
                continue;
            }
            if point_on_curve_interior(curve, range, p) {
                problems.push(TopologyError::VertexOnEdge {
                    vertex: vertex_index as u32,
                    edge: edge_index as u32,
                });
            }
        }
    }
    problems
}

/// Whether `p` is within [`RESOLUTION`] of the curve at a parameter inside
/// `range`. The curve's own projection gives the candidate parameter; a
/// periodic curve's parameter is also tried one period up and down.
fn point_on_curve_interior(curve: &Curve3D, range: cw_math::Interval, p: cw_math::Point3) -> bool {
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

/// Loops: non-empty, chained vertex-to-vertex, and lying on their face.
fn check_loops(topo: &Topology) -> Vec<TopologyError> {
    let mut problems = Vec::new();
    for (loop_index, loop_) in topo.parts().loops.iter().enumerate() {
        if loop_.coedges.is_empty() {
            problems.push(TopologyError::LoopWithoutEdges {
                index: loop_index as u32,
            });
            continue;
        }
        let n = loop_.coedges.len();
        for i in 0..n {
            let Some(current) = topo.coedge(loop_.coedges[i]) else {
                continue; // dangling; reported by check_references
            };
            let Some(next) = topo.coedge(loop_.coedges[(i + 1) % n]) else {
                continue;
            };
            let Some(current_edge) = topo.edge(current.edge) else {
                continue;
            };
            let Some(next_edge) = topo.edge(next.edge) else {
                continue;
            };
            // The junction must match by vertex ID: geometric coincidence
            // between distinct vertices is not topological connectivity, so
            // distinct IDs at a junction break the chain even when the
            // coordinates agree (weld them with `repair::weld_vertices`).
            let end = if current.forward {
                current_edge.end
            } else {
                current_edge.start
            };
            let start = if next.forward {
                next_edge.start
            } else {
                next_edge.end
            };
            if end != start {
                problems.push(TopologyError::BrokenCoedgeStructure {
                    index: loop_index as u32,
                });
                break;
            }
        }
        if let Some(face) = topo.face(loop_.face) {
            check_loop_on_face(
                topo,
                loop_.face.index(),
                face,
                &loop_.coedges,
                &mut problems,
            );
        }
    }
    problems
}

/// Every co-edge of a loop must lie on the face: its start and end vertex
/// within [`RESOLUTION`] of the face surface, each vertex reported once per
/// face, and — for an edge with a curve — the curve sampled at 21 evenly
/// spaced parameters across the edge's range (ends included), the farthest
/// sample no more than the resolution away.
fn check_loop_on_face(
    topo: &Topology,
    face_index: u32,
    face: &crate::entities::Face,
    coedges: &[CoEdgeId],
    problems: &mut Vec<TopologyError>,
) {
    let mut reported: HashSet<VertexId> = HashSet::new();
    for &id in coedges {
        let Some(c) = topo.coedge(id) else {
            continue;
        };
        let Some(edge) = topo.edge(c.edge) else {
            continue;
        };
        for v in [edge.start, edge.end] {
            let Some(vertex) = topo.vertex(v) else {
                continue;
            };
            let off = !point_is_finite(vertex.point)
                || face.surface.distance_to(vertex.point).is_nan()
                || face.surface.distance_to(vertex.point) > RESOLUTION;
            if off
                && !problems.contains(&TopologyError::VertexNotOnFace {
                    vertex: v.index(),
                    face: face_index,
                })
                && reported.insert(v)
            {
                problems.push(TopologyError::VertexNotOnFace {
                    vertex: v.index(),
                    face: face_index,
                });
            }
        }
        let (Some(curve), Some(range)) = (edge.curve.as_ref(), edge.parameter_range()) else {
            continue;
        };
        if !range.is_bounded() {
            continue;
        }
        let mut worst = 0.0_f64;
        for k in 0..ON_FACE_SAMPLES {
            let t = range.start + range.length() * k as f64 / (ON_FACE_SAMPLES - 1) as f64;
            let Ok(p) = curve.point_at(t) else {
                worst = f64::INFINITY;
                break;
            };
            let d = face.surface.distance_to(p);
            worst = if d.is_nan() {
                f64::INFINITY
            } else {
                worst.max(d)
            };
        }
        if worst > RESOLUTION {
            problems.push(TopologyError::CoEdgeOffFace {
                coedge: id.index(),
                face: face_index,
                distance: worst,
            });
        }
    }
}

/// Faces: loops exist (a sphere or torus face may have none), no edge
/// repeated across different loops, the loop roles and containment, no
/// vertex shared between loops, a cone face's apex, and planar simplicity.
fn check_faces(topo: &Topology) -> Vec<TopologyError> {
    let mut problems = Vec::new();
    for (face_index, face) in topo.parts().faces.iter().enumerate() {
        if face.loops.is_empty() {
            if !matches!(face.surface, Surface::Sphere(_) | Surface::Torus(_)) {
                problems.push(TopologyError::FaceWithoutLoops {
                    index: face_index as u32,
                });
            }
            continue;
        }
        check_repeated_edges(topo, face_index as u32, &face.loops, &mut problems);
        check_face_loops(topo, face_index as u32, face, &mut problems);
        check_shared_vertices(topo, face_index as u32, face, &mut problems);
        check_cone_apex(topo, face_index as u32, face, &mut problems);
        if let Surface::Plane(plane) = &face.surface {
            // A face with repeated edges across loops (code 41) is
            // structurally invalid; its loop geometry is not meaningful
            // enough to check. Only this face's repeats suppress the check.
            let has_repeats = problems.iter().any(|p| {
                matches!(
                    p,
                    TopologyError::RepeatedEdgeOnFace { face, .. } if *face == face_index as u32
                )
            });
            if !has_repeats {
                check_planar_loops(topo, plane, &face.loops, &mut problems);
            }
        }
    }
    problems
}

/// An edge used by co-edges in two different loops of the same face is
/// outcome code 41 (a seam, same loop, is handled by the edge checks). One
/// hashed pass per face: each edge is registered against the first loop that
/// uses it, and a later loop using it again reports the repetition — no
/// pairwise loop comparison.
fn check_repeated_edges(
    topo: &Topology,
    face_index: u32,
    loops: &[LoopId],
    problems: &mut Vec<TopologyError>,
) {
    let mut first_loop_of: HashMap<EdgeId, usize> = HashMap::new();
    for (loop_position, &loop_id) in loops.iter().enumerate() {
        for &coedge in topo.loop_coedges(loop_id) {
            let Some(c) = topo.coedge(coedge) else {
                continue; // dangling; reported by check_references
            };
            match first_loop_of.get(&c.edge) {
                None => {
                    first_loop_of.insert(c.edge, loop_position);
                }
                Some(&first) if first != loop_position => {
                    problems.push(TopologyError::RepeatedEdgeOnFace {
                        face: face_index,
                        edge: c.edge.index(),
                    })
                }
                Some(_) => {} // the same loop uses it twice: a seam, not a repeat
            }
        }
    }
}

/// The loop roles and containment rules of a face, in order: at most one
/// outer loop; with one, every hole and unclassifiable loop inside it; holes
/// each outside the others; at most two separating loops, and with two,
/// each containing the other and every hole inside both; a face of holes
/// only on a sphere or a torus. Each failed rule is reported once. After a
/// hole-outside-outer or separating-containment failure (on any surface but
/// a torus) the loops causing it are named: every loop is tested against
/// every other at a sample point, and a loop outside another's material is
/// reported once, against the first such loop.
fn check_face_loops(
    topo: &Topology,
    face_index: u32,
    face: &crate::entities::Face,
    problems: &mut Vec<TopologyError>,
) {
    let built: Vec<(LoopId, Option<UvLoop>)> = face
        .loops
        .iter()
        .map(|&id| (id, UvLoop::build(topo, id)))
        .collect();
    let of_kind = |pred: &dyn Fn(LoopType) -> bool| -> Vec<&UvLoop> {
        built
            .iter()
            .filter_map(|(_, uv)| uv.as_ref())
            .filter(|uv| pred(uv.kind))
            .collect()
    };
    let outers = of_kind(&|k| k == LoopType::Outer);
    let separations = of_kind(&LoopType::is_separation);
    let holes = of_kind(&|k| k == LoopType::Hole);
    let unknowns = of_kind(&|k| k == LoopType::Unknown);
    let mut failed: Vec<FaceLoopProblem> = Vec::new();
    let mut fail = |problem: FaceLoopProblem| {
        if !failed.contains(&problem) {
            failed.push(problem);
        }
    };
    // An outer loop beside any separating loop ends the check: no
    // containment is asked of it.
    let outer_with_separation = !outers.is_empty() && !separations.is_empty();
    if outer_with_separation {
        fail(FaceLoopProblem::OuterWithSeparation);
    } else if outers.len() > 1 {
        fail(FaceLoopProblem::TooManyOuterLoops);
    } else if let Some(outer) = outers.first()
        && holes
            .iter()
            .chain(unknowns.iter())
            .any(|inner| !outer.contains_loop(inner))
    {
        fail(FaceLoopProblem::HoleOutsideOuter);
    }
    for (i, a) in holes.iter().enumerate().filter(|_| !outer_with_separation) {
        for (j, b) in holes.iter().enumerate() {
            if i != j && !a.contains_loop(b) {
                fail(FaceLoopProblem::HolesNotDisjoint);
            }
        }
    }
    if !outer_with_separation && separations.len() > 2 {
        fail(FaceLoopProblem::TooManySeparationLoops);
    } else if !outer_with_separation && separations.len() == 2 {
        let (a, b) = (separations[0], separations[1]);
        if !a.contains_loop(b)
            || !b.contains_loop(a)
            || holes
                .iter()
                .any(|h| !a.contains_loop(h) || !b.contains_loop(h))
        {
            fail(FaceLoopProblem::SeparationContainment);
        }
    }
    let all_holes = built
        .iter()
        .all(|(_, uv)| uv.as_ref().is_some_and(|uv| uv.kind == LoopType::Hole));
    if all_holes && !matches!(face.surface, Surface::Sphere(_) | Surface::Torus(_)) {
        fail(FaceLoopProblem::AllHoles);
    }
    let name_loops = (failed.contains(&FaceLoopProblem::HoleOutsideOuter)
        || failed.contains(&FaceLoopProblem::SeparationContainment))
        && !matches!(face.surface, Surface::Torus(_));
    for problem in failed {
        problems.push(TopologyError::FaceLoopError {
            face: face_index,
            problem,
        });
    }
    if !name_loops {
        return;
    }
    for (b_id, _) in &built {
        for (a_id, a_uv) in &built {
            let Some(a_uv) = a_uv else {
                continue;
            };
            if a_id == b_id {
                continue;
            }
            let Some(point) = loop_sample_point(topo, *b_id, *a_id) else {
                continue;
            };
            let Ok(uv) = cw_math::eval::SurfaceEvaluator::parameter_at_point(&face.surface, point)
            else {
                continue;
            };
            if a_uv.side_of(uv) == Some(false) {
                problems.push(TopologyError::InnerLoopOutsideOuter {
                    inner: b_id.index(),
                    outer: a_id.index(),
                });
                break;
            }
        }
    }
}

/// A point of loop `b` to test against loop `a`: the start vertex of `b`'s
/// first co-edge whose start vertex is not a vertex of `a`, else the point
/// halfway along `b`'s first co-edge.
fn loop_sample_point(topo: &Topology, b: LoopId, a: LoopId) -> Option<cw_math::Point3> {
    let a_vertices = loop_vertices(topo, a);
    let coedges = topo.loop_coedges(b);
    for &id in coedges {
        let c = topo.coedge(id)?;
        let edge = topo.edge(c.edge)?;
        let start = if c.forward { edge.start } else { edge.end };
        if !a_vertices.contains(&start) {
            return topo.vertex(start).map(|v| v.point);
        }
    }
    let c = topo.coedge(*coedges.first()?)?;
    let edge = topo.edge(c.edge)?;
    match (edge.curve.as_ref(), edge.parameter_range()) {
        (Some(curve), Some(range)) => curve.point_at(range.mid()).ok(),
        _ => topo.vertex(edge.start).map(|v| v.point),
    }
}

/// The vertices at the ends of a loop's co-edges.
fn loop_vertices(topo: &Topology, id: LoopId) -> Vec<VertexId> {
    let mut vertices = Vec::new();
    for &cid in topo.loop_coedges(id) {
        if let Some(edge) = topo.coedge(cid).and_then(|c| topo.edge(c.edge)) {
            for v in [edge.start, edge.end] {
                if !vertices.contains(&v) {
                    vertices.push(v);
                }
            }
        }
    }
    vertices
}

/// Two loops of one face may not share a vertex, except at a singular point
/// of a torus.
fn check_shared_vertices(
    topo: &Topology,
    face_index: u32,
    face: &crate::entities::Face,
    problems: &mut Vec<TopologyError>,
) {
    let mut owner: HashMap<VertexId, LoopId> = HashMap::new();
    for &loop_id in &face.loops {
        for v in loop_vertices(topo, loop_id) {
            match owner.get(&v) {
                None => {
                    owner.insert(v, loop_id);
                }
                Some(&other) if other != loop_id => {
                    let torus_singular = matches!(face.surface, Surface::Torus(_))
                        && topo
                            .vertex(v)
                            .is_some_and(|x| singular_parameter(&face.surface, x.point).is_some());
                    if !torus_singular {
                        problems.push(TopologyError::FaceLoopError {
                            face: face_index,
                            problem: FaceLoopProblem::SharedVertex,
                        });
                        return;
                    }
                }
                Some(_) => {}
            }
        }
    }
}

/// A cone face bounded by a single separating loop must not enclose the
/// cone's apex unless a loop of degenerate edges or a loop vertex sits at
/// the apex (within [`RESOLUTION`]).
fn check_cone_apex(
    topo: &Topology,
    face_index: u32,
    face: &crate::entities::Face,
    problems: &mut Vec<TopologyError>,
) {
    if !matches!(face.surface, Surface::Cone(_) | Surface::EllipticalCone(_)) {
        return;
    }
    let singular = cw_math::eval::SurfaceEvaluator::singularities_v(&face.surface);
    let Some(&apex_v) = singular.as_slice().first() else {
        return;
    };
    let Ok(apex) =
        cw_math::eval::SurfaceEvaluator::point_at(&face.surface, cw_math::Point2::new(0.0, apex_v))
    else {
        return;
    };
    let mut separations = Vec::new();
    for &loop_id in &face.loops {
        let degenerate_only = !topo.loop_coedges(loop_id).is_empty()
            && topo.loop_coedges(loop_id).iter().all(|&c| {
                topo.coedge(c)
                    .and_then(|c| topo.edge(c.edge))
                    .is_some_and(crate::entities::Edge::is_degenerate)
            });
        let at_apex = loop_vertices(topo, loop_id).iter().any(|&v| {
            topo.vertex(v)
                .is_some_and(|x| x.point.distance_to(apex) <= RESOLUTION)
        });
        if degenerate_only || at_apex {
            return;
        }
        if let Some(uv) = UvLoop::build(topo, loop_id)
            && uv.kind.is_separation()
        {
            separations.push(uv);
        }
    }
    if let [only] = separations.as_slice() {
        let probe = cw_math::Point2::new(only.first_point().x, apex_v);
        if only.side_of(probe) == Some(true) {
            problems.push(TopologyError::ConeApexMissing { face: face_index });
        }
    }
}

/// Planar simplicity of a face's loops: every loop is checked against
/// itself (no two non-adjacent boundary segments crossing or touching);
/// every hole or unclassifiable loop must not properly cross an outer loop
/// (a crossing loop lies partly outside it, whatever the containment sample
/// found); and every pair of holes is checked against each other (no
/// crossing, touching or nesting).
fn check_planar_loops(
    topo: &Topology,
    plane: &cw_geom::Plane,
    loops: &[LoopId],
    problems: &mut Vec<TopologyError>,
) {
    let mut outer_polys: Vec<(LoopId, Vec<planar::Pt>)> = Vec::new();
    let mut inner_polys: Vec<(LoopId, Vec<planar::Pt>)> = Vec::new();
    let mut hole_polys: Vec<(LoopId, Vec<planar::Pt>)> = Vec::new();
    for &id in loops {
        let points = loop_points(topo, id, plane);
        if planar::polygon_self_intersects(&points) {
            problems.push(TopologyError::SelfIntersectingLoop { index: id.index() });
        }
        match crate::loops::loop_type(topo, id) {
            LoopType::Hole => {
                inner_polys.push((id, points.clone()));
                hole_polys.push((id, points));
            }
            LoopType::Unknown => inner_polys.push((id, points)),
            _ => outer_polys.push((id, points)),
        }
    }
    for (inner, inner_points) in &inner_polys {
        for (outer, outer_points) in &outer_polys {
            let problem = TopologyError::InnerLoopOutsideOuter {
                inner: inner.index(),
                outer: outer.index(),
            };
            if planar::polygons_cross(inner_points, outer_points) && !problems.contains(&problem) {
                problems.push(problem);
            }
        }
    }
    for i in 0..hole_polys.len() {
        for j in i + 1..hole_polys.len() {
            if planar::polygons_intersect(&hole_polys[i].1, &hole_polys[j].1) {
                problems.push(TopologyError::HolesIntersecting {
                    first: hole_polys[i].0.index(),
                    second: hole_polys[j].0.index(),
                });
            }
        }
    }
}

/// The loop's boundary points projected onto the plane, in loop order: every
/// co-edge contributes its edge's curve, sampled along the traversal
/// direction. Each topological junction is emitted exactly once — the point
/// of the vertex the co-edge starts at — because the previous co-edge ends
/// at the same vertex; a curved edge therefore contributes only the interior
/// samples between its junctions. Straight, unbounded, degenerate or
/// unevaluable edges contribute their single junction vertex. The
/// tessellation is an error-bounded adaptive approximation of the curve.
fn loop_points(topo: &Topology, id: LoopId, plane: &cw_geom::Plane) -> Vec<planar::Pt> {
    let mut points = Vec::new();
    if let Some(loop_) = topo.loop_(id) {
        for &coedge in &loop_.coedges {
            let Some(c) = topo.coedge(coedge) else {
                continue;
            };
            let Some(edge) = topo.edge(c.edge) else {
                continue;
            };
            // The junction this co-edge starts at. Emitting it here — and
            // never the end junction, which is the next co-edge's start —
            // keeps every junction exactly once per loop: a duplicated
            // junction would create a zero-length chord, and the segments
            // around it would compare as touching non-adjacent edges.
            let junction = if c.forward { edge.start } else { edge.end };
            let Some(vertex) = topo.vertex(junction) else {
                continue;
            };
            points.push(planar::project(plane, vertex.point));
            if let Some(interior) = tessellate_edge(edge, c.forward, plane) {
                points.extend(interior);
            }
        }
    }
    points
}

/// Maximum chord deviation of the adaptive tessellation, as a 3D distance:
/// a parameter sub-interval becomes a leaf when the curve's midpoint lies at
/// most this far from the sub-interval's chord. The bound is tied to the
/// tolerance the validity checks act at: `Tolerance::GLOBAL.equal_point`
/// (1e-10) is the scale at which points count as coincident, and resolving
/// boundaries a thousand times finer than that scale keeps every
/// projection-rule decision stable at the tolerances the checks use, while
/// keeping the sample count low — the simplicity check is quadratic in it.
const TESSELLATION_TOLERANCE: f64 = 1e-7;

/// Safety valves on the subdivision, both documented fallbacks that sane
/// curves never reach (the deviation criterion binds first): a depth cap at
/// the parameter-resolution limit of bisection, and a work budget. On either
/// trigger the current chord is accepted.
const TESSELLATION_MAX_DEPTH: u32 = 64;
const TESSELLATION_MAX_SUBDIVISIONS: usize = 1 << 18;

/// The edge's curve tessellated into interior chord points on the plane, in
/// traversal order, excluding both junctions: the caller emits each junction
/// once from the topology vertex. Returns `None` when the edge is not a
/// curved type, has no curve (a degenerate edge), its edge parameter
/// range is unbounded, or any evaluation fails or is non-finite — the caller
/// then contributes only the junction vertex.
///
/// The tessellation is adaptive: each parameter sub-interval is bisected
/// until the curve deviates from its chord by at most
/// [`TESSELLATION_TOLERANCE`], so the sampled boundary approximates the
/// curve to a bounded 3D error instead of a fixed sample count. Closed and
/// periodic curves need no special case: their root chord joins a point to
/// itself, the deviation test rejects it, and bisection splits the period.
/// For a bounded edge the chords run junction → first interior → … → last
/// interior → the next co-edge's junction, and for a periodic edge the
/// closing chord runs from the last interior sample back to the start
/// junction.
fn tessellate_edge(
    edge: &crate::entities::Edge,
    forward: bool,
    plane: &cw_geom::Plane,
) -> Option<Vec<planar::Pt>> {
    let curve = edge.curve.as_ref()?;
    let curved = matches!(
        curve,
        Curve3D::Circle(_)
            | Curve3D::Ellipse(_)
            | Curve3D::Arc(_)
            | Curve3D::EllipticalArc(_)
            | Curve3D::Nurbs(_)
    );
    if !curved {
        return None;
    }
    let range = edge.parameter_range()?;
    if !range.is_bounded() {
        return None;
    }
    let pa = curve.point_at(range.start).ok()?;
    let pb = curve.point_at(range.end).ok()?;
    if !point_is_finite(pa) || !point_is_finite(pb) {
        return None;
    }
    let mut sampled = Vec::new();
    let mut budget = TESSELLATION_MAX_SUBDIVISIONS;
    tessellate_interval(
        curve,
        range.start,
        pa,
        range.end,
        pb,
        0,
        plane,
        &mut sampled,
        &mut budget,
    );
    // The samples run up the curve's parameters; the traversal runs along
    // the co-edge, which follows the curve only when the co-edge's and the
    // edge's senses agree.
    if forward == edge.reversed {
        sampled.reverse();
    }
    Some(sampled)
}

/// Bisects `[ta, tb]` (with the curve points at its ends) until the curve
/// deviates from the chord by at most [`TESSELLATION_TOLERANCE`], pushing
/// each leaf's midpoint as an interior sample, in parameter order. Returns
/// `false` when an evaluation fails or is non-finite, aborting the whole
/// edge's tessellation (the caller then contributes only the junction
/// vertex). The depth and budget valves accept the chord when they bind.
#[allow(clippy::too_many_arguments)] // one refinement context, passed through by value
fn tessellate_interval(
    curve: &Curve3D,
    ta: f64,
    pa: cw_math::Point3,
    tb: f64,
    pb: cw_math::Point3,
    depth: u32,
    plane: &cw_geom::Plane,
    out: &mut Vec<planar::Pt>,
    budget: &mut usize,
) -> bool {
    let tm = (ta + tb) / 2.0;
    let Ok(pm) = curve.point_at(tm) else {
        return false;
    };
    if !point_is_finite(pm) {
        return false;
    }
    *budget = budget.saturating_sub(1);
    let dev2 = chord_deviation_squared(pa, pb, pm);
    if depth >= TESSELLATION_MAX_DEPTH
        || *budget == 0
        || dev2 <= TESSELLATION_TOLERANCE * TESSELLATION_TOLERANCE
    {
        out.push(planar::project(plane, pm));
        return true;
    }
    tessellate_interval(curve, ta, pa, tm, pm, depth + 1, plane, out, budget)
        && tessellate_interval(curve, tm, pm, tb, pb, depth + 1, plane, out, budget)
}

/// Squared distance from `p` to the line through `a`–`b`: the curve's
/// deviation from the sub-interval's chord. A zero-length chord (the root of
/// a closed curve) falls back to the distance from `a`, which rejects it and
/// lets bisection split the period.
fn chord_deviation_squared(a: cw_math::Point3, b: cw_math::Point3, p: cw_math::Point3) -> f64 {
    let ab = b - a;
    let ap = p - a;
    let len2 = ab.dot(ab);
    if len2 <= 0.0 {
        return ap.dot(ap);
    }
    let proj = ap.dot(ab);
    (ap.dot(ap) - proj * proj / len2).max(0.0)
}

/// Shells marked closed must have no boundary edge reachable from their faces.
fn check_shells(topo: &Topology) -> Vec<TopologyError> {
    let mut problems = Vec::new();
    let parts = topo.parts();
    for (shell_index, shell) in parts.shells.iter().enumerate() {
        if !shell.closed {
            continue;
        }
        // Incidence is validated within the shell: a co-edge living in
        // another shell does not close this one.
        if !shell_is_closed(topo, shell_index) {
            problems.push(TopologyError::ClosedShellWithBoundary {
                index: shell_index as u32,
            });
            continue;
        }
        // The faces must form one connected sheet.
        if !shell_is_connected(topo, shell_index) {
            problems.push(TopologyError::ShellNotConnected {
                index: shell_index as u32,
            });
        }
    }
    problems
}

/// The co-edges of the shell's own faces, deduplicated in face order. A
/// face counts only when it reciprocally belongs to this shell: the shell
/// lists it (iterated here) and the face names this shell back, so a shell
/// cannot borrow another shell's face towards its closure tally.
fn shell_coedges(topo: &Topology, shell_index: usize) -> Vec<CoEdgeId> {
    let mut result = Vec::new();
    let mut seen = std::collections::HashSet::new();
    let Some(shell) = topo.parts().shells.get(shell_index) else {
        return result;
    };
    for &face in &shell.faces {
        let Some(face) = topo.face(face) else {
            continue;
        };
        if face.shell.index() != shell_index as u32 {
            continue; // borrowed face: owned by another shell
        }
        for &loop_id in &face.loops {
            for &coedge in topo.loop_coedges(loop_id) {
                if seen.insert(coedge) {
                    result.push(coedge);
                }
            }
        }
    }
    result
}

/// Whether the shell is closed by its own faces: it has a face, every
/// co-edge resolves, and no edge it uses is a boundary — every edge with a
/// curve has at least two co-edges inside the shell (a non-manifold edge has
/// more). A degenerate edge bounds nothing and is not counted. A face
/// without loops (a full sphere or torus) leaves no boundary. A partner
/// living in another shell does not count towards the closure.
#[must_use]
pub fn shell_is_closed(topo: &Topology, shell_index: usize) -> bool {
    let has_face = topo.parts().shells.get(shell_index).is_some_and(|shell| {
        shell.faces.iter().any(|&f| {
            topo.face(f)
                .is_some_and(|face| face.shell.index() == shell_index as u32)
        })
    });
    if !has_face {
        return false;
    }
    let coedges = shell_coedges(topo, shell_index);
    // One hashed incidence pass: count the co-edges of every edge inside the
    // shell, then require none to be used once. A co-edge that does not
    // resolve makes the closure claim unsound — the co-edge check reports it
    // separately — so the shell is not closed rather than skipped towards an
    // empty tally.
    let mut uses: HashMap<EdgeId, usize> = HashMap::new();
    for &coedge in &coedges {
        let Some(c) = topo.coedge(coedge) else {
            return false; // dangling co-edge: closure cannot be verified
        };
        let Some(edge) = topo.edge(c.edge) else {
            return false; // dangling edge reference: likewise unsound
        };
        if edge.is_degenerate() {
            continue;
        }
        *uses.entry(c.edge).or_insert(0) += 1;
    }
    uses.values().all(|&count| count >= 2)
}

/// Whether the faces of the shell form one connected sheet: every face is
/// reachable from the first resolvable face across the shell's own edges.
/// `true` when no face resolves (the dangling faces are reported elsewhere).
#[must_use]
pub fn shell_is_connected(topo: &Topology, shell_index: usize) -> bool {
    use std::collections::BTreeMap;
    let parts = topo.parts();
    let Some(shell) = parts.shells.get(shell_index) else {
        return true;
    };
    let Some(seed) = shell
        .faces
        .iter()
        .copied()
        .find(|f| topo.face(*f).is_some())
    else {
        return true;
    };
    // Faces adjacent across each edge of the shell.
    let mut by_edge: BTreeMap<u32, Vec<crate::ids::FaceId>> = BTreeMap::new();
    for &coedge in &shell_coedges(topo, shell_index) {
        let Some(c) = topo.coedge(coedge) else {
            continue;
        };
        if let Some(face) = c.in_loop().and_then(|l| topo.loop_(l)).map(|l| l.face) {
            by_edge.entry(c.edge.index()).or_default().push(face);
        }
    }
    // Each edge bucket is visited once: consecutive faces across the shared
    // edge are chained, which gives the same connected components as linking
    // every pair while costing one link per co-edge instead of one per pair.
    let mut adjacency: BTreeMap<u32, Vec<crate::ids::FaceId>> = BTreeMap::new();
    for faces in by_edge.values() {
        for pair in faces.windows(2) {
            let (f, g) = (pair[0], pair[1]);
            adjacency.entry(f.index()).or_default().push(g);
            adjacency.entry(g.index()).or_default().push(f);
        }
    }
    let mut seen = vec![false; parts.faces.len()];
    let mut queue = vec![seed];
    if let Ok(slot) = usize::try_from(seed.index()) {
        seen[slot] = true;
    }
    while let Some(face) = queue.pop() {
        if let Some(neighbors) = adjacency.get(&face.index()) {
            for &neighbor in neighbors {
                if let Ok(nslot) = usize::try_from(neighbor.index())
                    && nslot < seen.len()
                    && !seen[nslot]
                {
                    seen[nslot] = true;
                    queue.push(neighbor);
                }
            }
        }
    }
    shell.faces.iter().copied().all(|f| {
        topo.face(f).is_none()
            || usize::try_from(f.index()).is_ok_and(|slot| slot < seen.len() && seen[slot])
    })
}

/// Every wire has co-edges. (Its owner and its co-edges' owner references
/// are checked with the hierarchy.)
fn check_wires(topo: &Topology) -> Vec<TopologyError> {
    topo.parts()
        .wires
        .iter()
        .enumerate()
        .filter(|(_, wire)| wire.coedges.is_empty())
        .map(|(index, _)| TopologyError::WireWithoutCoedges {
            index: index as u32,
        })
        .collect()
}
