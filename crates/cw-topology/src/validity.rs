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

use crate::entities::{CoEdgeOwner, TopologyParts, WireOwner};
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

/// Below this projected area (cm²) a loop is too degenerate to wind-check.
const AREA_EPS: f64 = 1e-12;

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

/// Edge usage: manifoldness, seams, repeated edges on a face, degenerate edges.
fn check_edges(topo: &Topology) -> Vec<TopologyError> {
    let mut problems = Vec::new();
    let parts = topo.parts();
    for (edge_index, edge) in parts.edges.iter().enumerate() {
        let coedges = topo.edge_coedges(EdgeId::new(edge_index as u32));
        if coedges.len() > 2 {
            problems.push(TopologyError::EdgeUsedMoreThanTwice {
                index: edge_index as u32,
            });
            continue;
        }
        if coedges.len() == 2 {
            check_edge_pair(topo, edge_index as u32, coedges, &mut problems);
        }
        if edge.is_degenerate() {
            check_degenerate(topo, edge_index as u32, edge, coedges, &mut problems);
        } else {
            check_edge_curve(topo, edge_index as u32, edge, &mut problems);
        }
    }
    problems
}

/// The edge's curve must be valid bounded edge geometry — arc, circle,
/// ellipse, elliptical arc, line or NURBS, not an infinite line or a polyline
/// — and its parameter-range ends must agree with the end vertices' points
/// under the global point tolerance (outcome code 37, checked at
/// body-definition time). Evaluation must succeed and every point involved
/// must be finite: a NaN coordinate makes the distance comparison vacuously
/// true. A closed curve must carry one shared vertex at both ends — by id,
/// not merely by coincident points. Degenerate (pole) edges are exempt and
/// handled by [`check_degenerate`]: their curve is a stand-in with no
/// trimmed geometry.
fn check_edge_curve(
    topo: &Topology,
    index: u32,
    edge: &crate::entities::Edge,
    problems: &mut Vec<TopologyError>,
) {
    if matches!(edge.curve, Curve3D::InfiniteLine(_) | Curve3D::Polyline(_)) {
        problems.push(TopologyError::EdgeGeometryMismatch { index });
        return;
    }
    // A closed curve carries one shared vertex at both ends: coincident
    // points under two distinct ids do not establish closure.
    if edge.curve.is_closed() && edge.start != edge.end {
        problems.push(TopologyError::EdgeGeometryMismatch { index });
        return;
    }
    let Some(start_v) = topo.vertex(edge.start) else {
        return; // dangling vertex; reported by check_references
    };
    let Some(end_v) = topo.vertex(edge.end) else {
        return;
    };
    let range = edge.curve.parameter_range();
    if !range.is_bounded() {
        problems.push(TopologyError::EdgeGeometryMismatch { index });
        return;
    }
    // A failed evaluation is a mismatch, not a silent pass: the structural
    // checks cannot judge an edge whose curve they cannot evaluate, and
    // returning would be fail-open.
    let Ok(low) = edge.curve.point_at(range.start) else {
        problems.push(TopologyError::EdgeGeometryMismatch { index });
        return;
    };
    let Ok(high) = edge.curve.point_at(range.end) else {
        problems.push(TopologyError::EdgeGeometryMismatch { index });
        return;
    };
    let tol_sq = Tolerance::GLOBAL.equal_point * Tolerance::GLOBAL.equal_point;
    // Non-finite coordinates must be rejected before the comparison: every
    // distance built from them is NaN, and NaN > tol_sq is false.
    if !point_is_finite(low) || !point_is_finite(high) {
        problems.push(TopologyError::EdgeGeometryMismatch { index });
        return;
    }
    if !point_is_finite(start_v.point)
        || !point_is_finite(end_v.point)
        || low.distance_squared_to(start_v.point) > tol_sq
        || high.distance_squared_to(end_v.point) > tol_sq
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

/// The two co-edges of a manifold edge: seam rules when they share a loop,
/// opposite directions when they do not and the shell is closed.
fn check_edge_pair(
    topo: &Topology,
    edge_index: u32,
    coedges: &[CoEdgeId],
    problems: &mut Vec<TopologyError>,
) {
    let Some(first) = topo.coedge(coedges[0]) else {
        return; // dangling; reported by check_references
    };
    let Some(second) = topo.coedge(coedges[1]) else {
        return;
    };
    if first.in_loop == second.in_loop {
        // A seam: the two co-edges must be opposed, and the face's surface
        // must be periodic — the seam runs along a periodic direction, which
        // is U or V (a V seam on a V-periodic surface is as valid as a U
        // seam). Which direction this seam runs, and whether the paired
        // trims actually lie across it, needs the co-edges' UV trim data
        // (deferred with the face-sense/trim model); until then the check
        // requires periodicity in at least one direction.
        if first.forward == second.forward {
            problems.push(TopologyError::MisorientedFaces { index: edge_index });
        }
        let periodic = topo
            .loop_(first.in_loop)
            .and_then(|l| topo.face(l.face))
            .is_some_and(|face| {
                face.surface.period_u().is_some() || face.surface.period_v().is_some()
            });
        if !periodic {
            problems.push(TopologyError::BrokenCoedgeStructure { index: edge_index });
        }
    } else if closed_shell(topo, first.in_loop) && closed_shell(topo, second.in_loop) {
        // Two faces of a closed shell cross this edge in opposite directions.
        if first.forward == second.forward {
            problems.push(TopologyError::MisorientedFaces { index: edge_index });
        }
    }
}

/// True when the loop's face belongs to a closed shell.
fn closed_shell(topo: &Topology, in_loop: crate::ids::LoopId) -> bool {
    topo.loop_(in_loop)
        .and_then(|l| topo.face(l.face))
        .and_then(|face| topo.shell(face.shell))
        .is_some_and(|shell| shell.closed)
}

/// Degenerate (zero-length) edges: one-sided use only, and every use must
/// lie on the singular locus of the owning face's surface. A collapsed trim
/// only occurs at a surface singularity (a sphere pole, a cone apex): a
/// surface without singularities cannot carry one at all, and a vertex away
/// from the singular locus is a regular point. Each owning face is checked,
/// not just the first.
fn check_degenerate(
    topo: &Topology,
    edge_index: u32,
    edge: &crate::entities::Edge,
    coedges: &[CoEdgeId],
    problems: &mut Vec<TopologyError>,
) {
    let mut forward = None;
    let mut owners: Vec<u32> = Vec::new();
    for &coedge in coedges {
        let Some(c) = topo.coedge(coedge) else {
            continue;
        };
        match forward {
            None => forward = Some(c.forward),
            Some(f) if f != c.forward => {
                problems.push(TopologyError::DegenerateEdgeUsedBothWays { index: edge_index });
                return;
            }
            Some(_) => {}
        }
        if let Some(face_id) = topo.loop_(c.in_loop).map(|l| l.face) {
            let face_index = face_id.index();
            if !owners.contains(&face_index) {
                owners.push(face_index);
            }
        }
    }
    // Every owning face must carry the collapse at the edge's vertex. A
    // dangling vertex is reported by check_references, so it is skipped.
    let Some(start_v) = topo.vertex(edge.start) else {
        return;
    };
    for face_index in owners {
        let Some(face) = topo.parts().faces.get(face_index as usize) else {
            continue;
        };
        if !point_is_on_singular_locus(&face.surface, start_v.point) {
            problems.push(TopologyError::DegenerateEdgeOnRegularSurface {
                edge: edge_index,
                face: face_index,
            });
        }
    }
}

/// Whether `point` lies on the singular locus of `surface`: the surface has
/// at least one singular parameter, and the projection of `point` onto the
/// surface places it on one of the singular curves (the curve point at the
/// projected parameter with the singular parameter substituted, compared
/// under the global point tolerance). A failed projection or a vertex away
/// from every singular curve means the surface cannot carry a collapsed trim
/// there. A cone apex counts too: the cone reports no singular parameter, but
/// its apex is a point where the generators meet.
fn point_is_on_singular_locus(surface: &Surface, point: cw_math::Point3) -> bool {
    let tol_sq = Tolerance::GLOBAL.equal_point * Tolerance::GLOBAL.equal_point;
    let apex = match surface {
        Surface::Cone(c) => Some(c.apex()),
        Surface::EllipticalCone(c) => Some(c.apex()),
        _ => None,
    };
    if apex.is_some_and(|a| a.distance_squared_to(point) <= tol_sq) {
        return true;
    }
    let sing_u = surface.singularities_u();
    let sing_v = surface.singularities_v();
    if sing_u.is_empty() && sing_v.is_empty() {
        return false;
    }
    let Ok(uv) = surface.parameter_at_point(point) else {
        return false;
    };
    for &s in sing_v.as_slice() {
        if let Ok(p) = surface.point_at(cw_math::Point2::new(uv.x, s))
            && p.distance_squared_to(point) <= tol_sq
        {
            return true;
        }
    }
    for &s in sing_u.as_slice() {
        if let Ok(p) = surface.point_at(cw_math::Point2::new(s, uv.y))
            && p.distance_squared_to(point) <= tol_sq
        {
            return true;
        }
    }
    false
}

/// Loops: non-empty, and chained vertex-to-vertex under the point tolerance.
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
    }
    problems
}

/// Faces: loops exist, no edge repeated across different loops, planar
/// inner/outer containment and simplicity.
fn check_faces(topo: &Topology) -> Vec<TopologyError> {
    let mut problems = Vec::new();
    for (face_index, face) in topo.parts().faces.iter().enumerate() {
        if face.loops.is_empty() {
            problems.push(TopologyError::FaceWithoutLoops {
                index: face_index as u32,
            });
            continue;
        }
        check_repeated_edges(topo, face_index as u32, &face.loops, &mut problems);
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
            // A seam loop (one edge used twice in the loop, the periodic-surface
            // seam model) is never a simple planar polygon: its projected
            // boundary revisits the seam, so the simplicity rules do not apply
            // to it. The seam is still reported by the edge checks (a plane is
            // not periodic in U), and the projection self-intersection is
            // reported too — both are true of the stored topology.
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
/// pairwise loop comparison (the review's amplification concern).
fn check_repeated_edges(
    topo: &Topology,
    face_index: u32,
    loops: &[LoopId],
    problems: &mut Vec<TopologyError>,
) {
    use std::collections::HashMap;
    let mut first_loop_of: HashMap<crate::ids::EdgeId, usize> = HashMap::new();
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

/// Planar containment and simplicity of a face's loops, plus boundary
/// self-intersection and hole-hole intersection. Every loop (outer and
/// inner) is checked against itself; every pair of inner loops against each
/// other — neither depends on the outer projection. Only the containment
/// check needs a non-degenerate outer polygon to test against. The winding
/// direction of an inner loop is not checked: containment alone is the rule.
fn check_planar_loops(
    topo: &Topology,
    plane: &cw_geom::Plane,
    loops: &[LoopId],
    problems: &mut Vec<TopologyError>,
) {
    let Some(&outer) = loops.first() else {
        return;
    };
    let outer_points = loop_points(topo, outer, plane);
    if planar::polygon_self_intersects(&outer_points) {
        problems.push(TopologyError::SelfIntersectingLoop {
            index: outer.index(),
        });
    }
    // A degenerate outer projection cannot answer containment, but it does
    // not excuse the inner loops' own checks: their simplicity and the
    // hole-hole disjointness are checked regardless.
    let outer_usable = planar::signed_area(&outer_points).abs() >= AREA_EPS;
    let mut inner_polys: Vec<(LoopId, Vec<planar::Pt>)> = Vec::new();
    for &inner in &loops[1..] {
        let inner_points = loop_points(topo, inner, plane);
        if planar::polygon_self_intersects(&inner_points) {
            problems.push(TopologyError::SelfIntersectingLoop {
                index: inner.index(),
            });
        }
        if outer_usable && !loop_inside_outer(&outer_points, &inner_points) {
            problems.push(TopologyError::InnerLoopOutsideOuter {
                inner: inner.index(),
                outer: outer.index(),
            });
        }
        inner_polys.push((inner, inner_points));
    }
    // Holes must be disjoint: none may cross, touch or nest in another.
    for i in 0..inner_polys.len() {
        for j in i + 1..inner_polys.len() {
            if planar::polygons_intersect(&inner_polys[i].1, &inner_polys[j].1) {
                problems.push(TopologyError::HolesIntersecting {
                    first: inner_polys[i].0.index(),
                    second: inner_polys[j].0.index(),
                });
            }
        }
    }
}

/// True when every inner-loop vertex is strictly inside the outer polygon and
/// no inner-loop segment crosses or touches an outer-loop segment.
fn loop_inside_outer(outer: &[planar::Pt], inner: &[planar::Pt]) -> bool {
    planar::polygon_inside(outer, inner)
}

/// The loop's boundary points projected onto the plane, in loop order: every
/// co-edge contributes its edge's curve, sampled along the traversal
/// direction. Each topological junction is emitted exactly once — the point
/// of the vertex the co-edge starts at — because the previous co-edge ends
/// at the same vertex; a curved edge therefore contributes only the interior
/// samples between its junctions. Straight, unbounded, degenerate or
/// unevaluable edges contribute their single junction vertex. The
/// tessellation is an error-bounded adaptive approximation of the curve;
/// exact trimmed-curve evaluation is deferred.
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
/// curved type, is degenerate (a pole's curve is a stand-in), its parameter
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
/// junction. Exact trimmed-curve evaluation is deferred.
fn tessellate_edge(
    edge: &crate::entities::Edge,
    forward: bool,
    plane: &cw_geom::Plane,
) -> Option<Vec<planar::Pt>> {
    let curved = matches!(
        edge.curve,
        Curve3D::Circle(_)
            | Curve3D::Ellipse(_)
            | Curve3D::Arc(_)
            | Curve3D::EllipticalArc(_)
            | Curve3D::Nurbs(_)
    );
    if !curved || edge.is_degenerate() {
        return None;
    }
    let range = edge.curve.parameter_range();
    if !range.is_bounded() {
        return None;
    }
    let pa = edge.curve.point_at(range.start).ok()?;
    let pb = edge.curve.point_at(range.end).ok()?;
    if !point_is_finite(pa) || !point_is_finite(pb) {
        return None;
    }
    let mut sampled = Vec::new();
    let mut budget = TESSELLATION_MAX_SUBDIVISIONS;
    tessellate_interval(
        &edge.curve,
        range.start,
        pa,
        range.end,
        pb,
        0,
        plane,
        &mut sampled,
        &mut budget,
    );
    if !forward {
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

/// Whether the shell is closed by its own faces: not empty, every co-edge
/// resolves, and every non-degenerate edge it uses has exactly two co-edges
/// inside the shell. A degenerate (collapsed) edge is exempt from the
/// two-use rule only after its collapse is validated on every face that
/// owns it — a sphere pole or cone apex carries one, a regular surface
/// cannot. A partner living in another shell does not count towards the
/// closure.
#[must_use]
pub fn shell_is_closed(topo: &Topology, shell_index: usize) -> bool {
    use std::collections::HashMap;
    let coedges = shell_coedges(topo, shell_index);
    if coedges.is_empty() {
        return false;
    }
    // One hashed incidence pass: count the co-edges of every edge inside the
    // shell, then require each to be used exactly twice. A co-edge that does
    // not resolve makes the closure claim unsound — the co-edge check reports
    // it separately — so the shell is not closed rather than skipped towards
    // an empty tally.
    let mut uses: HashMap<crate::ids::EdgeId, usize> = HashMap::new();
    for &coedge in &coedges {
        let Some(c) = topo.coedge(coedge) else {
            return false; // dangling co-edge: closure cannot be verified
        };
        let Some(edge) = topo.edge(c.edge) else {
            return false; // dangling edge reference: likewise unsound
        };
        if edge.is_degenerate() {
            // A collapsed trim leaves no open boundary segment, but only
            // where the collapse is valid on its owning surface.
            if !degenerate_collapse_is_valid(topo, c.edge) {
                return false;
            }
            continue;
        }
        *uses.entry(c.edge).or_insert(0) += 1;
    }
    uses.values().all(|&count| count == 2)
}

/// Whether the degenerate edge `edge` carries a valid collapse: all of its
/// uses run in one direction (opposed uses are a degenerate edge used both
/// ways, which `check_degenerate` reports), and every face owning a use
/// carries the edge's start vertex on its singular locus. A use whose loop, face or the
/// edge's start vertex does not resolve cannot show ownership and fails the
/// exemption. Mirrors the degenerate-edge check without its diagnostics.
fn degenerate_collapse_is_valid(topo: &Topology, edge: crate::ids::EdgeId) -> bool {
    let Some(edge_ref) = topo.edge(edge) else {
        return false;
    };
    let mut forward = None;
    let mut owners: Vec<u32> = Vec::new();
    for &coedge in topo.edge_coedges(edge) {
        let Some(c) = topo.coedge(coedge) else {
            continue;
        };
        match forward {
            None => forward = Some(c.forward),
            Some(f) if f != c.forward => return false, // used both ways, not a collapse
            Some(_) => {}
        }
        if let Some(face_id) = topo.loop_(c.in_loop).map(|l| l.face) {
            let face_index = face_id.index();
            if !owners.contains(&face_index) {
                owners.push(face_index);
            }
        }
    }
    if owners.is_empty() {
        return false; // no resolvable owner: the exemption cannot be shown
    }
    let Some(start_v) = topo.vertex(edge_ref.start) else {
        return false; // dangling vertex: ownership cannot be shown
    };
    owners.iter().all(|&face_index| {
        topo.parts()
            .faces
            .get(face_index as usize)
            .is_some_and(|face| point_is_on_singular_locus(&face.surface, start_v.point))
    })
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
        if let Some(face) = topo.loop_(c.in_loop).map(|l| l.face) {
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
