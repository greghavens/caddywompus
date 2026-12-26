//! The order the checker visits entities in, and its problem list.

use std::collections::HashSet;
use std::mem::Discriminant;

use crate::error::{ChainBreak, TopologyError};
use crate::ids::{BodyId, CoEdgeId, EdgeId, FaceId, LoopId, LumpId, ShellId, VertexId, WireId};
use crate::topology::Topology;

/// The entities of a topology in the order the checker visits them: from
/// each body (in storage order) its lumps, each lump's shells, each shell's
/// faces then its wires, the body's own wires, each face's loops and each
/// loop's co-edges, then each wire's co-edges. An edge is visited at its
/// first co-edge (or at the first co-edge reaching it), a vertex at the
/// first visited edge ending at it. Entities no body reaches follow, in
/// storage order.
pub(crate) struct VisitOrder {
    pub(crate) bodies: Vec<BodyId>,
    pub(crate) lumps: Vec<LumpId>,
    pub(crate) shells: Vec<ShellId>,
    pub(crate) wires: Vec<WireId>,
    pub(crate) faces: Vec<FaceId>,
    pub(crate) loops: Vec<LoopId>,
    pub(crate) coedges: Vec<CoEdgeId>,
    pub(crate) edges: Vec<EdgeId>,
    pub(crate) vertices: Vec<VertexId>,
}

/// Appends `id` when it has not been seen yet.
fn visit<T: Copy + Eq + std::hash::Hash>(list: &mut Vec<T>, seen: &mut HashSet<T>, id: T) {
    if seen.insert(id) {
        list.push(id);
    }
}

impl VisitOrder {
    pub(crate) fn build(topo: &Topology) -> VisitOrder {
        let parts = topo.parts();
        let mut order = VisitOrder {
            bodies: Vec::new(),
            lumps: Vec::new(),
            shells: Vec::new(),
            wires: Vec::new(),
            faces: Vec::new(),
            loops: Vec::new(),
            coedges: Vec::new(),
            edges: Vec::new(),
            vertices: Vec::new(),
        };
        let (mut sb, mut sl, mut ss, mut sw, mut sf) = (
            HashSet::new(),
            HashSet::new(),
            HashSet::new(),
            HashSet::new(),
            HashSet::new(),
        );
        let (mut slo, mut sc) = (HashSet::new(), HashSet::new());
        for (b, part) in parts.bodies.iter().enumerate() {
            visit(&mut order.bodies, &mut sb, BodyId::new(b as u32));
            for &lump in &part.lumps {
                if topo.lump(lump).is_none() {
                    continue;
                }
                visit(&mut order.lumps, &mut sl, lump);
                for &shell in &topo
                    .lump(lump)
                    .map(|l| l.shells.clone())
                    .unwrap_or_default()
                {
                    let Some(s) = topo.shell(shell) else {
                        continue;
                    };
                    visit(&mut order.shells, &mut ss, shell);
                    for &face in &s.faces {
                        if topo.face(face).is_some() {
                            visit(&mut order.faces, &mut sf, face);
                        }
                    }
                    for &wire in &s.wires {
                        if topo.wire(wire).is_some() {
                            visit(&mut order.wires, &mut sw, wire);
                        }
                    }
                }
            }
            for &wire in &part.wires {
                if topo.wire(wire).is_some() {
                    visit(&mut order.wires, &mut sw, wire);
                }
            }
        }
        // Entities no body reaches, in storage order.
        for i in 0..parts.bodies.len() {
            visit(&mut order.bodies, &mut sb, BodyId::new(i as u32));
        }
        for i in 0..parts.lumps.len() {
            visit(&mut order.lumps, &mut sl, LumpId::new(i as u32));
        }
        for i in 0..parts.shells.len() {
            visit(&mut order.shells, &mut ss, ShellId::new(i as u32));
        }
        for i in 0..parts.faces.len() {
            visit(&mut order.faces, &mut sf, FaceId::new(i as u32));
        }
        for i in 0..parts.wires.len() {
            visit(&mut order.wires, &mut sw, WireId::new(i as u32));
        }
        // Loops and co-edges follow their faces and wires.
        for &face in &order.faces {
            for &l in &parts.faces[face.index() as usize].loops {
                if topo.loop_(l).is_some() {
                    visit(&mut order.loops, &mut slo, l);
                }
            }
        }
        for i in 0..parts.loops.len() {
            visit(&mut order.loops, &mut slo, LoopId::new(i as u32));
        }
        for &l in &order.loops {
            for &c in &parts.loops[l.index() as usize].coedges {
                if topo.coedge(c).is_some() {
                    visit(&mut order.coedges, &mut sc, c);
                }
            }
        }
        for &w in &order.wires {
            for &c in &parts.wires[w.index() as usize].coedges {
                if topo.coedge(c).is_some() {
                    visit(&mut order.coedges, &mut sc, c);
                }
            }
        }
        for i in 0..parts.coedges.len() {
            visit(&mut order.coedges, &mut sc, CoEdgeId::new(i as u32));
        }
        // Edges at their first co-edge, or the first co-edge reaching them.
        let mut se = HashSet::new();
        let mut later = Vec::new();
        for &c in &order.coedges {
            let edge = parts.coedges[c.index() as usize].edge;
            if topo.edge(edge).is_none() {
                continue;
            }
            match topo.edge_coedges(edge).first() {
                Some(&first) if first == c => visit(&mut order.edges, &mut se, edge),
                Some(&first) if topo.coedge(first).is_some() => {}
                _ => later.push(edge),
            }
        }
        for edge in later {
            visit(&mut order.edges, &mut se, edge);
        }
        for i in 0..parts.edges.len() {
            visit(&mut order.edges, &mut se, EdgeId::new(i as u32));
        }
        let mut sv = HashSet::new();
        for &e in &order.edges {
            let edge = &parts.edges[e.index() as usize];
            for v in [edge.start, edge.end] {
                if topo.vertex(v).is_some() {
                    visit(&mut order.vertices, &mut sv, v);
                }
            }
        }
        order
    }
}

/// The checker's problem list: a problem of the same kind naming the same
/// entities as one already listed is dropped, so the first one recorded
/// stands.
#[derive(Default)]
pub(crate) struct Problems {
    list: Vec<TopologyError>,
    keys: HashSet<(Discriminant<TopologyError>, Option<ChainBreak>, Vec<u32>)>,
}

/// The entities a problem names, as a sorted set of raw indices (an empty
/// set for problems naming no entity by index, which are never dropped).
fn entities(problem: &TopologyError) -> Option<Vec<u32>> {
    use TopologyError as E;
    let mut ids = match problem {
        E::BrokenCoedgeStructure { index }
        | E::MisorientedFaces { index }
        | E::ClosedShellWithBoundary { index }
        | E::ShellNotConnected { index }
        | E::SolidWithoutClosedShell { index }
        | E::FaceWithoutLoops { index }
        | E::LoopWithoutEdges { index }
        | E::EdgeWithoutGeometry { index }
        | E::WireWithoutCoedges { index }
        | E::UnsupportedEdgeCurve { index }
        | E::LumpWithoutShells { index }
        | E::EmptyShell { index }
        | E::BodyWithFacesAndWires { index }
        | E::TorusLoopOrientation { index } => vec![*index],
        E::VertexToleranceTooSmall { vertex } => vec![*vertex],
        E::DuplicateVertices { first, second } => vec![*first, *second],
        E::CoEdgeOffFace { coedge, .. } => vec![*coedge],
        E::VertexOnEdge { vertex, edge } => vec![*vertex, *edge],
        E::FaceLoopError { face, .. }
        | E::ConeApexMissing { face }
        | E::TorusApexMissing { face } => vec![*face],
        E::FaceZeroArea { face } | E::FaceNegativeArea { face } => vec![*face],
        E::FaceLoopOrientation { face } => vec![*face],
        E::LoopChainBroken { index, .. } => vec![*index],
        _ => return None,
    };
    ids.sort_unstable();
    Some(ids)
}

impl Problems {
    /// Records a problem unless an equal-kind problem names the same
    /// entities.
    pub(crate) fn push(&mut self, problem: TopologyError) {
        if let Some(ids) = entities(&problem) {
            // Each way a chain breaks is its own kind.
            let chain = match problem {
                TopologyError::LoopChainBroken { problem, .. } => Some(problem),
                _ => None,
            };
            if !self
                .keys
                .insert((std::mem::discriminant(&problem), chain, ids))
            {
                return;
            }
        }
        self.list.push(problem);
    }

    pub(crate) fn extend(&mut self, problems: impl IntoIterator<Item = TopologyError>) {
        for p in problems {
            self.push(p);
        }
    }

    pub(crate) fn into_vec(self) -> Vec<TopologyError> {
        self.list
    }
}
