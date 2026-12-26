//! The structural validity checks.
//!
//! [`check`] runs every check and collects all problems. The geometric
//! checks use [`RESOLUTION`] (1e-6 cm) unless an edge or vertex has
//! a larger finite tolerance for agreement with its geometry. The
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
use cw_math::eval::CurveEvaluator;
use cw_math::eval::SurfaceEvaluator;

use crate::entities::{CoEdgeOwner, FaceSides, TopologyParts, WireOwner};
use crate::error::{ChainBreak, EntityKind, FaceLoopProblem, TopologyError};
use crate::ids::{BodyId, CoEdgeId, EdgeId, FaceId, LoopId, LumpId, ShellId, VertexId, WireId};
use crate::loops::{LoopType, UvLoop};
use crate::passes::{Problems, VisitOrder};
use crate::topology::Topology;
use crate::{face_checks, planar, vertex_checks};

/// The modelling resolution (cm): the distance under which points, curves
/// and surfaces count as touching in the geometric checks.
pub const RESOLUTION: f64 = 1e-6;

/// Invalid stored radii must never disable the geometric checks.
pub(crate) fn working_tolerance(stored: Option<f64>) -> f64 {
    stored
        .filter(|r| r.is_finite() && *r > RESOLUTION)
        .unwrap_or(RESOLUTION)
}

/// Samples per co-edge for the on-surface check (both ends included).
const ON_FACE_SAMPLES: usize = 21;

/// The distance from a cone's base centre beyond which its apex is not
/// checked (cm).
const APEX_RANGE: f64 = 1e6;

/// Runs every check and collects all problems, pass by pass: the
/// references, then every vertex, then by entity kind — bodies, lumps,
/// shells, wires, faces, loops, co-edges, edges — in the order the entities
/// are reached from their bodies, then the coincidences between vertices
/// and edges. A problem of the same kind naming the same entities as one
/// already found is not repeated.
#[must_use]
pub fn check(topo: &Topology) -> Vec<TopologyError> {
    let mut problems = Problems::default();
    problems.extend(check_references(topo));
    let order = VisitOrder::build(topo);
    problems.extend(vertex_checks::check_vertex_tolerances(
        topo,
        &order.vertices,
    ));
    for &body in &order.bodies {
        check_body(topo, body, &mut problems);
    }
    for &lump in &order.lumps {
        if topo.lump(lump).is_some_and(|l| l.shells.is_empty()) {
            problems.push(TopologyError::LumpWithoutShells {
                index: lump.index(),
            });
        }
    }
    for &shell in &order.shells {
        check_shell(topo, shell, &mut problems);
    }
    for &wire in &order.wires {
        if topo.wire(wire).is_some_and(|w| w.coedges.is_empty()) {
            problems.push(TopologyError::WireWithoutCoedges {
                index: wire.index(),
            });
        }
    }
    for &face in &order.faces {
        check_face(topo, face, &mut problems);
    }
    for &l in &order.loops {
        check_loop(topo, l, &mut problems);
    }
    for &coedge in &order.coedges {
        check_coedge(topo, coedge, &mut problems);
    }
    for &edge in &order.edges {
        check_edge(topo, edge, &mut problems);
    }
    problems.extend(vertex_checks::check_duplicate_vertices(topo));
    problems.extend(vertex_checks::check_vertices_on_edges(topo));
    problems.into_vec()
}

/// A body may not hold both faces and wires.
fn check_body(topo: &Topology, body: BodyId, problems: &mut Problems) {
    let Some(part) = topo.body(body) else {
        return;
    };
    let shells: Vec<&crate::entities::Shell> = part
        .lumps
        .iter()
        .filter_map(|&l| topo.lump(l))
        .flat_map(|l| l.shells.iter().filter_map(|&s| topo.shell(s)))
        .collect();
    let has_face = shells.iter().any(|s| !s.faces.is_empty());
    let has_wire = !part.wires.is_empty() || shells.iter().any(|s| !s.wires.is_empty());
    if has_face && has_wire {
        problems.push(TopologyError::BodyWithFacesAndWires {
            index: body.index(),
        });
    }
}

/// A shell holds a face or a wire; a shell without wires is connected (its
/// faces reach each other through shared edges or vertices); and a shell
/// marked closed is closed ([`shell_is_closed`]).
fn check_shell(topo: &Topology, shell: ShellId, problems: &mut Problems) {
    let Some(part) = topo.shell(shell) else {
        return;
    };
    let index = shell.index();
    if part.faces.is_empty() && part.wires.is_empty() {
        problems.push(TopologyError::EmptyShell { index });
        return;
    }
    if part.wires.is_empty() && !shell_is_connected(topo, index as usize) {
        problems.push(TopologyError::ShellNotConnected { index });
    }
    if part.closed && !shell_is_closed(topo, index as usize) {
        problems.push(TopologyError::ClosedShellWithBoundary { index });
    }
}

/// A loop has co-edges, and its co-edge chain closes: walking forward from
/// the first co-edge, no co-edge's next is missing and none but the first is
/// its own next; walking back from where that walk ended, no co-edge's
/// previous is missing or itself (before the walk comes round). Each walk
/// reports at most one break.
fn check_loop(topo: &Topology, l: LoopId, problems: &mut Problems) {
    let Some(part) = topo.loop_(l) else {
        return;
    };
    let index = l.index();
    let chain = &part.coedges;
    let n = chain.len();
    if n == 0 {
        problems.push(TopologyError::LoopWithoutEdges { index });
        return;
    }
    let mut end = 0;
    for i in 0..n {
        end = i;
        let next = chain[(i + 1) % n];
        if topo.coedge(next).is_none() {
            problems.push(TopologyError::LoopChainBroken {
                index,
                problem: ChainBreak::NextOpen,
            });
            break;
        }
        if i > 0 && next == chain[i] {
            problems.push(TopologyError::LoopChainBroken {
                index,
                problem: ChainBreak::NextInconsistent,
            });
            break;
        }
    }
    for step in 0..n {
        let at = (end + n - step) % n;
        let previous = chain[(at + n - 1) % n];
        if step + 1 < n && topo.coedge(previous).is_none() {
            problems.push(TopologyError::LoopChainBroken {
                index,
                problem: ChainBreak::PreviousOpen,
            });
            break;
        }
        if step + 1 < n && previous == chain[at] {
            problems.push(TopologyError::LoopChainBroken {
                index,
                problem: ChainBreak::PreviousInconsistent,
            });
            break;
        }
    }
    check_slit_edges(topo, l, problems);
}

/// A loop co-edge ends where its successor starts (a co-edge whose end
/// vertex is not its successor's start vertex is named), and its edge's
/// curve lies on the face: sampled at 21 evenly spaced parameters across the
/// edge's range (ends included), no sample is farther than the resolution
/// from the face's surface.
fn check_coedge(topo: &Topology, id: CoEdgeId, problems: &mut Problems) {
    let Some(c) = topo.coedge(id) else {
        return;
    };
    let Some(l) = c.in_loop() else {
        return;
    };
    let Some(part) = topo.loop_(l) else {
        return;
    };
    let ends = |c: &crate::entities::CoEdge| -> Option<(VertexId, VertexId)> {
        let e = topo.edge(c.edge)?;
        Some(if c.forward {
            (e.start, e.end)
        } else {
            (e.end, e.start)
        })
    };
    if let Some(pos) = part.coedges.iter().position(|&x| x == id) {
        let next = part.coedges[(pos + 1) % part.coedges.len()];
        if let (Some((_, end)), Some((start, _))) = (ends(c), topo.coedge(next).and_then(ends))
            && end != start
        {
            problems.push(TopologyError::BrokenCoedgeStructure { index: id.index() });
        }
    }
    let (Some(face), Some(edge)) = (topo.face(part.face), topo.edge(c.edge)) else {
        return;
    };
    let (Some(curve), Some(range)) = (edge.curve.as_ref(), edge.parameter_range()) else {
        return;
    };
    if !range.is_bounded() {
        return;
    }
    let mut worst = 0.0_f64;
    for k in 0..ON_FACE_SAMPLES {
        let t = range.start + range.length() * k as f64 / (ON_FACE_SAMPLES - 1) as f64;
        let d = curve
            .point_at(t)
            .map_or(f64::INFINITY, |p| face.surface.distance_to(p));
        worst = if d.is_nan() {
            f64::INFINITY
        } else {
            worst.max(d)
        };
    }
    if worst > working_tolerance(edge.tolerance) {
        problems.push(TopologyError::CoEdgeOffFace {
            coedge: id.index(),
            face: part.face.index(),
            distance: worst,
        });
    }
}

/// On a face whose surface is closed in neither direction, two different
/// edges of one loop, each with a curve and exactly two co-edges both in
/// this loop, may not join the same vertices (each end of the first being an
/// end of the second): the slit is doubled.
fn check_slit_edges(topo: &Topology, l: LoopId, problems: &mut Problems) {
    let Some(part) = topo.loop_(l) else {
        return;
    };
    let Some(face) = topo.face(part.face) else {
        return;
    };
    if face.surface.is_closed_in_u() || face.surface.is_closed_in_v() {
        return;
    }
    let mut candidates: Vec<EdgeId> = Vec::new();
    for &c in &part.coedges {
        let Some(edge_id) = topo.coedge(c).map(|c| c.edge) else {
            continue;
        };
        let Some(edge) = topo.edge(edge_id) else {
            continue;
        };
        let uses = topo.edge_coedges(edge_id);
        if edge.curve.is_some()
            && uses.len() == 2
            && uses
                .iter()
                .all(|&u| topo.coedge(u).is_some_and(|x| x.in_loop() == Some(l)))
            && !candidates.contains(&edge_id)
        {
            candidates.push(edge_id);
        }
    }
    for (i, &a) in candidates.iter().enumerate() {
        for &b in &candidates[i + 1..] {
            let (Some(ea), Some(eb)) = (topo.edge(a), topo.edge(b)) else {
                continue;
            };
            let ends = [eb.start, eb.end];
            if ends.contains(&ea.start) && ends.contains(&ea.end) {
                problems.push(TopologyError::FaceLoopError {
                    face: part.face.index(),
                    problem: FaceLoopProblem::SlitEdges,
                });
                return;
            }
        }
    }
}

/// An edge without a curve starts and ends at one vertex; an edge with a
/// curve has one a product edge can carry (bounded, evaluable at both ends,
/// not a polyline); and its co-edges are in order around it.
fn check_edge(topo: &Topology, id: EdgeId, problems: &mut Problems) {
    let Some(edge) = topo.edge(id) else {
        return;
    };
    let index = id.index();
    match edge.curve.as_ref() {
        None => {
            if edge.start != edge.end {
                problems.push(TopologyError::EdgeWithoutGeometry { index });
            }
        }
        Some(curve) => {
            let evaluable = edge.vertex_parameters().is_some_and(|(t0, t1)| {
                [t0, t1]
                    .iter()
                    .all(|&t| curve.point_at(t).is_ok_and(point_is_finite))
            });
            let bounded = edge.parameter_range().is_some_and(|r| r.is_bounded());
            if matches!(curve, Curve3D::Polyline(_)) || !bounded || !evaluable {
                problems.push(TopologyError::UnsupportedEdgeCurve { index });
            }
        }
    }
    if !ring_alternates(topo, id) {
        problems.push(TopologyError::MisorientedFaces { index });
    }
}

/// Whether the surface is a degenerate torus: the major radius under the
/// minor radius's size plus the resolution (a lemon, apple or vortex torus).
fn is_degenerate_torus(surface: &Surface) -> bool {
    matches!(surface, Surface::Torus(t) if t.major_radius() < t.minor_radius().abs() + RESOLUTION)
}

/// The face pass. A face without loops is valid only on a sphere or a
/// non-degenerate torus, as the only face of its shell; nothing more is
/// checked on it. Otherwise, in order: a cone face's apex, a degenerate
/// torus face's apexes, then the loop rules ([`check_face_loops`]), the
/// area of a planar face with no outer loop (only after the loop rules
/// pass), point loops lying on another loop, vertices shared between loops
/// and the angular sectors at vertices, and the containment of the loops.
fn check_face(topo: &Topology, id: FaceId, problems: &mut Problems) {
    let Some(face) = topo.face(id) else {
        return;
    };
    let index = id.index();
    if face.loops.is_empty() {
        let sole = topo
            .shell(face.shell)
            .is_some_and(|s| s.faces.iter().filter(|&&f| topo.face(f).is_some()).count() == 1);
        let closed_surface = matches!(face.surface, Surface::Sphere(_))
            || (matches!(face.surface, Surface::Torus(_)) && !is_degenerate_torus(&face.surface));
        if !(closed_surface && sole) {
            problems.push(TopologyError::FaceWithoutLoops { index });
        }
        return;
    }
    check_cone_apex(topo, index, face, problems);
    if is_degenerate_torus(&face.surface) {
        check_torus_apex(topo, index, face, problems);
    }
    let passed = check_face_loops(topo, index, face, problems);
    if passed
        && let Surface::Plane(plane) = &face.surface
        && face_checks::area_check_applies(topo, face)
    {
        let loops: Vec<Vec<planar::Pt>> = face
            .loops
            .iter()
            .map(|&l| loop_points(topo, l, plane))
            .collect();
        match face_checks::area_problem(face_checks::planar_face_area(face, &loops)) {
            Some(true) => problems.push(TopologyError::FaceZeroArea { face: index }),
            Some(false) => problems.push(TopologyError::FaceNegativeArea { face: index }),
            None => {}
        }
    }
    if let Some(problem) = face_checks::check_point_loops(topo, face) {
        problems.push(TopologyError::FaceLoopError {
            face: index,
            problem,
        });
    }
    if !matches!(face.surface, Surface::Torus(_)) {
        check_shared_vertices(topo, index, face, problems);
    }
    if let Some(problem) = face_checks::check_sectors(topo, face) {
        problems.push(TopologyError::FaceLoopError {
            face: index,
            problem,
        });
    }
    if passed && face.loops.len() >= 2 {
        if matches!(face.surface, Surface::Torus(_)) && !is_degenerate_torus(&face.surface) {
            for l in face_checks::torus_misoriented_loops(topo, face) {
                problems.push(TopologyError::TorusLoopOrientation { index: l.index() });
            }
        } else {
            check_loop_orientations(topo, index, face, problems);
        }
    }
}

/// A degenerate (apple or lemon) torus face with no outer loop must not
/// hold either apex strictly inside: the points on the axis at
/// `sqrt(r² − R²)` from the centre.
fn check_torus_apex(
    topo: &Topology,
    index: u32,
    face: &crate::entities::Face,
    problems: &mut Problems,
) {
    let Surface::Torus(torus) = &face.surface else {
        return;
    };
    let kinds: Vec<LoopType> = face
        .loops
        .iter()
        .map(|&l| crate::loops::loop_type(topo, l))
        .collect();
    if kinds.contains(&LoopType::Outer) {
        return;
    }
    let (big, small) = (torus.major_radius(), torus.minor_radius().abs());
    let square = small * small - big * big;
    if square < 1e-11 {
        return;
    }
    let d = square.sqrt();
    let axis = torus.axis();
    let uv_loops: Vec<UvLoop> = face
        .loops
        .iter()
        .filter_map(|&l| UvLoop::build(topo, l))
        .collect();
    let mut apexes = vec![torus.origin() + axis * d];
    let second = torus.origin() - axis * d;
    if second.distance_to(apexes[0]) > 0.0 {
        apexes.push(second);
    }
    for apex in apexes {
        let Some(uv) = crate::loops::project_uv(&face.surface, apex) else {
            continue;
        };
        if uv_loops.iter().all(|l| l.side_of(uv) == Some(true)) {
            problems.push(TopologyError::TorusApexMissing { face: index });
            return;
        }
    }
}

/// Whether the co-edge ends at vertex `index` form a single group (the
/// vertex is manifold). See [`FanIndex`] for how the groups are formed.
#[must_use]
pub fn vertex_fan_is_manifold(topo: &Topology, index: usize) -> bool {
    if topo.parts().vertices.get(index).is_none() {
        return true; // dangling vertex ids are reported elsewhere
    }
    FanIndex::build(topo).groups_at(index) <= 1
}

/// The groups of co-edge ends at every vertex. Every co-edge, of a loop or
/// of a wire, has an end node at its edge's start vertex and one at its
/// edge's end vertex. Nodes are joined:
/// - across the uses of one edge: all co-edges of an edge are one ring, so
///   their nodes at the same end of the edge join;
/// - along a loop: a co-edge's exit node joins the next co-edge's entry
///   node when both sit at one vertex (cyclically);
/// - along a wire: consecutive co-edges of the wire join at the vertex they
///   share;
/// - across a curve-less edge: its two ends join.
///
/// Nothing is joined by position. A vertex whose nodes fall into more than
/// one group is non-manifold: faces meeting only at the vertex, or a wire
/// edge ending at a face vertex.
pub(crate) struct FanIndex {
    /// Per vertex, the nodes (`co-edge slot * 2 + end`) at it.
    nodes_at: Vec<Vec<usize>>,
    /// Union-find parents over all nodes.
    parent: Vec<usize>,
}

impl FanIndex {
    pub(crate) fn build(topo: &Topology) -> FanIndex {
        let parts = topo.parts();
        let vertex_count = parts.vertices.len();
        let mut index = FanIndex {
            nodes_at: vec![Vec::new(); vertex_count],
            parent: (0..parts.coedges.len() * 2).collect(),
        };
        // The vertex at each end of each co-edge's edge.
        let ends = |slot: usize| -> Option<(VertexId, VertexId)> {
            let c = parts.coedges.get(slot)?;
            let e = parts.edges.get(c.edge.index() as usize)?;
            Some((e.start, e.end))
        };
        let mut by_edge_end: HashMap<(u32, u8), usize> = HashMap::new();
        for (slot, coedge) in parts.coedges.iter().enumerate() {
            let Some(edge) = parts.edges.get(coedge.edge.index() as usize) else {
                continue; // dangling edge; reported elsewhere
            };
            for (end, vertex) in [(0u8, edge.start), (1u8, edge.end)] {
                let node = slot * 2 + end as usize;
                if let Some(v) = vertex_slot(vertex, vertex_count) {
                    index.nodes_at[v].push(node);
                }
                match by_edge_end.get(&(coedge.edge.index(), end)) {
                    Some(&first) => index.join(first, node),
                    None => {
                        by_edge_end.insert((coedge.edge.index(), end), node);
                    }
                }
            }
            if edge.is_degenerate() {
                index.join(slot * 2, slot * 2 + 1);
            }
        }
        // Along loops, cyclically: exit node to the next entry node.
        for (loop_index, loop_) in parts.loops.iter().enumerate() {
            let Ok(loop_slot) = u32::try_from(loop_index) else {
                continue;
            };
            let id = LoopId::new(loop_slot);
            let n = loop_.coedges.len();
            for i in 0..n {
                let (a, b) = (
                    loop_.coedges[i].index() as usize,
                    loop_.coedges[(i + 1) % n].index() as usize,
                );
                let (Some(ca), Some(cb)) = (parts.coedges.get(a), parts.coedges.get(b)) else {
                    continue;
                };
                if ca.in_loop() != Some(id) || cb.in_loop() != Some(id) {
                    continue;
                }
                let (Some(ea), Some(eb)) = (ends(a), ends(b)) else {
                    continue;
                };
                let (exit_end, exit_vertex) = if ca.forward { (1, ea.1) } else { (0, ea.0) };
                let (entry_end, entry_vertex) = if cb.forward { (0, eb.0) } else { (1, eb.1) };
                if exit_vertex == entry_vertex {
                    index.join(a * 2 + exit_end, b * 2 + entry_end);
                }
            }
        }
        // Along wires: consecutive co-edges join at the vertex they share.
        for (wire_index, wire) in parts.wires.iter().enumerate() {
            let Ok(wire_slot) = u32::try_from(wire_index) else {
                continue;
            };
            let id = WireId::new(wire_slot);
            for pair in wire.coedges.windows(2) {
                let (a, b) = (pair[0].index() as usize, pair[1].index() as usize);
                let (Some(ca), Some(cb)) = (parts.coedges.get(a), parts.coedges.get(b)) else {
                    continue;
                };
                if ca.in_wire() != Some(id) || cb.in_wire() != Some(id) {
                    continue;
                }
                let (Some(ea), Some(eb)) = (ends(a), ends(b)) else {
                    continue;
                };
                for (end_a, va) in [(0, ea.0), (1, ea.1)] {
                    for (end_b, vb) in [(0, eb.0), (1, eb.1)] {
                        if va == vb {
                            index.join(a * 2 + end_a, b * 2 + end_b);
                        }
                    }
                }
            }
        }
        index
    }

    fn find(&mut self, mut node: usize) -> usize {
        while self.parent[node] != node {
            self.parent[node] = self.parent[self.parent[node]];
            node = self.parent[node];
        }
        node
    }

    fn join(&mut self, a: usize, b: usize) {
        let (ra, rb) = (self.find(a), self.find(b));
        if ra != rb {
            self.parent[rb] = ra;
        }
    }

    /// The number of groups of co-edge ends at vertex `index`.
    pub(crate) fn groups_at(&mut self, index: usize) -> usize {
        let nodes = self.nodes_at.get(index).cloned().unwrap_or_default();
        let mut roots: Vec<usize> = nodes.into_iter().map(|n| self.find(n)).collect();
        roots.sort_unstable();
        roots.dedup();
        roots.len()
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

/// Whether the loop co-edges of an edge are in order around it. Walking the
/// ring ([`traversal::coedge_ring`](crate::traversal::coedge_ring)), each
/// use carries a pair of side flags from its face: a single-sided face gives
/// (runs along the edge, runs against it), an embedded double-sided face
/// (true, true) and a sheet face (false, false). Each use's first flag must
/// equal the previous use's second flag, the last use wrapping round to the
/// first. So two single-sided uses must run opposite ways (a seam's two uses
/// in one loop included), two sheet uses pass whatever their directions, and
/// a single-sided face beside a sheet face never passes. An edge with fewer
/// than two co-edges has no order; the walk ends without a verdict at a
/// co-edge outside a loop or in a loop without a face, so wire edges are
/// never checked.
fn ring_alternates(topo: &Topology, edge: EdgeId) -> bool {
    let ring = crate::traversal::coedge_ring(topo, edge);
    let mut flags: Vec<(bool, bool)> = Vec::new();
    for id in ring {
        let Some(c) = topo.coedge(id) else {
            return true;
        };
        let Some(face) = c
            .in_loop()
            .and_then(|l| topo.loop_(l))
            .and_then(|l| topo.face(l.face))
        else {
            return true;
        };
        flags.push(match face.sides {
            FaceSides::Single => (c.forward, !c.forward),
            FaceSides::Embedded => (true, true),
            FaceSides::Sheet => (false, false),
        });
    }
    if flags.len() < 2 {
        return true;
    }
    (0..flags.len()).all(|i| {
        let previous = flags[(i + flags.len() - 1) % flags.len()];
        flags[i].0 == previous.1
    })
}

/// Whether a point has no NaN or infinite coordinate. Predicates that
/// compare points must reject non-finite data first: every arithmetic
/// comparison against NaN is false, so a vacuous pass would follow.
fn point_is_finite(point: cw_math::Point3) -> bool {
    point.x.is_finite() && point.y.is_finite() && point.z.is_finite()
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
    problems: &mut Problems,
) -> bool {
    // A loop without co-edges, or one that cannot be mapped into the face's
    // parameter space (a co-edge or edge that does not resolve, a point the
    // surface cannot invert), fails validation outright: its role is
    // unknowable.
    let built: Option<Vec<(LoopId, Option<UvLoop>)>> = face
        .loops
        .iter()
        .map(|&id| {
            let part = topo.loop_(id)?;
            if part.coedges.is_empty() {
                return None;
            }
            UvLoop::build_checked(topo, id).map(|uv| (id, Some(uv)))
        })
        .collect();
    let Some(built) = built else {
        problems.push(TopologyError::FaceLoopError {
            face: face_index,
            problem: FaceLoopProblem::BrokenLoop,
        });
        return false;
    };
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
    let mut lone_rim = false;
    if outers.is_empty() && !separations.is_empty() {
        match separation_rules(topo, face, &separations, &holes) {
            SeparationVerdict::Pass => {}
            SeparationVerdict::Fail(problem) => fail(problem),
            SeparationVerdict::LoneRim => lone_rim = true,
        }
    }
    let all_unknown = built
        .iter()
        .all(|(_, uv)| uv.as_ref().is_some_and(|uv| uv.kind == LoopType::Unknown));
    if all_unknown && matches!(face.surface, Surface::Plane(_)) {
        fail(FaceLoopProblem::NoOuterBoundary);
    }
    let all_holes = built
        .iter()
        .all(|(_, uv)| uv.as_ref().is_some_and(|uv| uv.kind == LoopType::Hole));
    if all_holes && !matches!(face.surface, Surface::Sphere(_) | Surface::Torus(_)) {
        fail(FaceLoopProblem::AllHoles);
    }
    // On a torus the two containment failures are not reported.
    if matches!(face.surface, Surface::Torus(_)) {
        failed.retain(|p| {
            !matches!(
                p,
                FaceLoopProblem::HoleOutsideOuter | FaceLoopProblem::SeparationContainment
            )
        });
    }
    let passed = failed.is_empty() && !lone_rim;
    if lone_rim && failed.is_empty() {
        problems.push(TopologyError::ConeApexMissing { face: face_index });
    }
    for problem in failed {
        problems.push(TopologyError::FaceLoopError {
            face: face_index,
            problem,
        });
    }
    passed
}

/// A cylinder, or a cone whose half-angle's sine is within the normal
/// resolution.
fn is_cylindrical(surface: &Surface) -> bool {
    match surface {
        Surface::Cylinder(_) | Surface::EllipticalCylinder(_) => true,
        Surface::Cone(c) => c.half_angle().sin().abs() <= crate::loops::NORMAL_RESOLUTION,
        Surface::EllipticalCone(c) => c.half_angle().sin().abs() <= crate::loops::NORMAL_RESOLUTION,
        _ => false,
    }
}

/// The outcome of the rules for a face's separating loops.
enum SeparationVerdict {
    Pass,
    Fail(FaceLoopProblem),
    /// A cylinder face bounded by a single rim: reported as a missing apex.
    LoneRim,
}

/// The rules for a face with separating loops and no outer loop. A spline
/// face may not have one. At most two loops separate in a single direction
/// (loops separating in both directions are not counted). On a torus the
/// rules depend on the direction (below). Elsewhere the rims are the loops
/// separating in v (around the axis): a cylinder face needs two, every rim
/// must hold every hole on its material side, and two rims must each lie on
/// the other's material side by the pair test.
///
/// On a torus a loop separating in u runs around the tube and one
/// separating in v runs around the axis. One such loop alone fails, except
/// a loop around the axis lying on the torus's singular circle. Two loops
/// around the tube fail on a degenerate torus; otherwise their pair tests
/// must agree, and when both fail the face may hold no hole. Two loops
/// around the axis must both pass the pair test on a degenerate torus and
/// agree otherwise, and may not run the same way around the axis.
fn separation_rules(
    topo: &Topology,
    face: &crate::entities::Face,
    separations: &[&UvLoop],
    holes: &[&UvLoop],
) -> SeparationVerdict {
    use SeparationVerdict::{Fail, LoneRim, Pass};
    if matches!(face.surface, Surface::Nurbs(_)) {
        return Fail(FaceLoopProblem::SeparationOnSpline);
    }
    let of = |kind: LoopType| -> Vec<&UvLoop> {
        separations
            .iter()
            .copied()
            .filter(|s| s.kind == kind)
            .collect()
    };
    let (in_u, in_v) = (of(LoopType::SeparationU), of(LoopType::SeparationV));
    if in_u.len() + in_v.len() > 2 {
        return Fail(FaceLoopProblem::TooManySeparationLoops);
    }
    if let Surface::Torus(_) = &face.surface {
        let degenerate = is_degenerate_torus(&face.surface);
        return match (in_u.len(), in_v.len()) {
            (0, 1) if in_v[0].lies_on_singular_line(&face.surface) => Pass,
            (1, 0) | (0, 1) => Fail(FaceLoopProblem::LoneSeparation),
            (2, 0) => {
                let (x, y) = in_u[0].pair_test(in_u[1]);
                if degenerate || x != y || (!x && !holes.is_empty()) {
                    Fail(FaceLoopProblem::SeparationContainment)
                } else {
                    Pass
                }
            }
            (0, 2) => {
                let (x, y) = in_v[0].pair_test(in_v[1]);
                let ok = if degenerate { x && y } else { x == y };
                let same_way = matches!(
                    (
                        in_v[0].axis_direction(topo, &face.surface),
                        in_v[1].axis_direction(topo, &face.surface),
                    ),
                    (Some(a), Some(b)) if a == b
                );
                if ok && !same_way {
                    Pass
                } else {
                    Fail(FaceLoopProblem::SeparationContainment)
                }
            }
            _ => Pass,
        };
    }
    // Elsewhere the rims are the loops separating in v (around the axis).
    if is_cylindrical(&face.surface) && in_v.len() == 1 {
        return LoneRim;
    }
    if in_v
        .iter()
        .any(|rim| holes.iter().any(|h| !rim.contains_loop(h)))
    {
        return Fail(FaceLoopProblem::SeparationContainment);
    }
    if in_v.len() == 2 {
        let (x, y) = in_v[0].pair_test(in_v[1]);
        if !(x && y) {
            return Fail(FaceLoopProblem::SeparationContainment);
        }
    }
    Pass
}

/// Every pair of a face's loops lies each on the other's material side,
/// judged at a single point of the contained loop; one problem is reported
/// for each loop that fails to hold another, all naming the face.
fn check_loop_orientations(
    topo: &Topology,
    face_index: u32,
    face: &crate::entities::Face,
    problems: &mut Problems,
) {
    let built: Vec<(LoopId, UvLoop)> = face
        .loops
        .iter()
        .filter_map(|&l| UvLoop::build(topo, l).map(|uv| (l, uv)))
        .collect();
    for (a, a_uv) in &built {
        let holds_all = built
            .iter()
            .filter(|(b, _)| b != a)
            .all(|(b, _)| loop_holds_point_of(topo, face, *a, a_uv, *b));
        if !holds_all {
            problems.push(TopologyError::FaceLoopOrientation { face: face_index });
        }
    }
}

/// Whether loop `a` holds loop `b` on its material side, judged at one
/// point of `b`: the start of `b`'s first co-edge not starting at a vertex
/// of `a`, then that co-edge's middle; a point on `a`'s boundary or one
/// that cannot be judged counts as held.
fn loop_holds_point_of(
    topo: &Topology,
    face: &crate::entities::Face,
    a: LoopId,
    a_uv: &UvLoop,
    b: LoopId,
) -> bool {
    if a_uv.is_point_loop() {
        return true;
    }
    let a_vertices: Vec<VertexId> = topo
        .loop_coedges(a)
        .iter()
        .filter_map(|&c| topo.coedge(c).and_then(|c| topo.edge(c.edge)))
        .flat_map(|e| [e.start, e.end])
        .collect();
    let b_coedges = topo.loop_coedges(b);
    let chosen = b_coedges
        .iter()
        .copied()
        .find(|&c| coedge_start(topo, c).is_some_and(|v| !a_vertices.contains(&v)))
        .or_else(|| b_coedges.last().copied());
    let Some(coedge) = chosen.and_then(|c| topo.coedge(c)) else {
        return true;
    };
    let Some(edge) = topo.edge(coedge.edge) else {
        return true;
    };
    let surface = &face.surface;
    let start_uv = match &coedge.pcurve {
        Some(p) => p.point_at(p.parameter_range().start).ok(),
        None => coedge_start(topo, chosen.unwrap_or(CoEdgeId::new(0)))
            .and_then(|v| topo.vertex(v))
            .and_then(|v| crate::loops::project_uv(surface, v.point)),
    };
    if let Some(answer) = start_uv.and_then(|uv| a_uv.classify_point(uv)) {
        return answer;
    }
    let Some(curve) = edge.curve.as_ref() else {
        return true;
    };
    let mid_uv = match &coedge.pcurve {
        Some(p) => {
            let r = p.parameter_range();
            p.point_at(0.5 * (r.start + r.end)).ok()
        }
        None => edge.vertex_parameters().and_then(|(t0, t1)| {
            curve
                .point_at(0.5 * (t0 + t1))
                .ok()
                .and_then(|q| crate::loops::project_uv(surface, q))
        }),
    };
    mid_uv
        .and_then(|uv| a_uv.classify_point(uv))
        .unwrap_or(true)
}

/// The vertex a co-edge starts at.
fn coedge_start(topo: &Topology, id: CoEdgeId) -> Option<VertexId> {
    let c = topo.coedge(id)?;
    let e = topo.edge(c.edge)?;
    Some(if c.forward { e.start } else { e.end })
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

/// Two loops of one face may not share a vertex, except at the singular
/// point of a vortex surface (not checked on a torus at all).
fn check_shared_vertices(
    topo: &Topology,
    face_index: u32,
    face: &crate::entities::Face,
    problems: &mut Problems,
) {
    let mut owner: HashMap<VertexId, LoopId> = HashMap::new();
    for &loop_id in &face.loops {
        for v in loop_vertices(topo, loop_id) {
            match owner.get(&v) {
                None => {
                    owner.insert(v, loop_id);
                }
                Some(&other) if other != loop_id => {
                    let vortex = topo
                        .vertex(v)
                        .is_some_and(|x| face_checks::at_vortex_point(&face.surface, x.point));
                    if !vortex {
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
/// the apex (within [`RESOLUTION`]). Not checked when the apex lies more
/// than [`APEX_RANGE`] from the cone's base centre.
fn check_cone_apex(
    topo: &Topology,
    face_index: u32,
    face: &crate::entities::Face,
    problems: &mut Problems,
) {
    let base = match &face.surface {
        Surface::Cone(c) => c.origin(),
        Surface::EllipticalCone(c) => c.origin(),
        _ => return,
    };
    // A cone opening by less than the normal resolution is a cylinder.
    if is_cylindrical(&face.surface) {
        return;
    }
    let Some((apex_u, apex)) = crate::loops::cone_apex(&face.surface) else {
        return;
    };
    if apex.distance_to(base) > APEX_RANGE {
        return;
    }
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
        let probe = cw_math::Point2::new(apex_u, only.first_point().y);
        if only.side_of(probe) == Some(true) {
            problems.push(TopologyError::ConeApexMissing { face: face_index });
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

/// Whether the shell is closed (`BRepShell.isClosed`): it is not a sheet.
/// A shell is a sheet when one of its faces is a sheet face, when every
/// face is double-sided, or when a single-sided face has a co-edge on an
/// edge with a curve and no other use (no partner, in this shell or
/// another). So an empty shell, a shell holding a wire, a shell whose
/// partners live in another shell and a shell with non-manifold edges are
/// closed; curve-less edges and loopless faces leave no boundary. The
/// faces are the ones the shell lists, whichever shell each names as its
/// own. A shell that does not resolve, or a co-edge or edge that dangles,
/// is not closed.
#[must_use]
pub fn shell_is_closed(topo: &Topology, shell_index: usize) -> bool {
    let Some(shell) = topo.parts().shells.get(shell_index) else {
        return false;
    };
    if !shell.wires.is_empty() {
        return true;
    }
    let faces: Vec<&crate::entities::Face> =
        shell.faces.iter().filter_map(|&f| topo.face(f)).collect();
    if faces.is_empty() {
        return true;
    }
    if faces.iter().any(|f| f.sides == FaceSides::Sheet)
        || faces.iter().all(|f| f.sides.is_double_sided())
    {
        return false;
    }
    for face in faces.iter().filter(|f| f.sides == FaceSides::Single) {
        for &loop_id in &face.loops {
            for &coedge in topo.loop_coedges(loop_id) {
                let Some(c) = topo.coedge(coedge) else {
                    return false;
                };
                let Some(edge) = topo.edge(c.edge) else {
                    return false;
                };
                if !edge.is_degenerate() && topo.edge_coedges(c.edge).len() < 2 {
                    return false;
                }
            }
        }
    }
    true
}

/// Whether the faces of the shell form one connected set: faces join when
/// they share an edge or a vertex. The faces are the ones the shell lists;
/// those that do not resolve take no part. A shell with one face or none is
/// connected.
#[must_use]
pub fn shell_is_connected(topo: &Topology, shell_index: usize) -> bool {
    let Some(shell) = topo.parts().shells.get(shell_index) else {
        return true;
    };
    let faces: Vec<FaceId> = shell
        .faces
        .iter()
        .copied()
        .filter(|&f| topo.face(f).is_some())
        .collect();
    if faces.len() < 2 {
        return true;
    }
    let mut parent: Vec<usize> = (0..faces.len()).collect();
    fn find(parent: &mut [usize], mut i: usize) -> usize {
        while parent[i] != i {
            parent[i] = parent[parent[i]];
            i = parent[i];
        }
        i
    }
    let mut by_edge: HashMap<EdgeId, usize> = HashMap::new();
    let mut by_vertex: HashMap<VertexId, usize> = HashMap::new();
    for (slot, &f) in faces.iter().enumerate() {
        let face = &topo.parts().faces[f.index() as usize];
        for &l in &face.loops {
            for &c in topo.loop_coedges(l) {
                let Some(coedge) = topo.coedge(c) else {
                    continue;
                };
                let mut join = |other: usize| {
                    let (a, b) = (find(&mut parent, slot), find(&mut parent, other));
                    if a != b {
                        parent[b] = a;
                    }
                };
                join(*by_edge.entry(coedge.edge).or_insert(slot));
                if let Some(edge) = topo.edge(coedge.edge) {
                    for v in [edge.start, edge.end] {
                        join(*by_vertex.entry(v).or_insert(slot));
                    }
                }
            }
        }
    }
    let root = find(&mut parent, 0);
    (1..faces.len()).all(|i| find(&mut parent, i) == root)
}
