//! The entity collections of bodies, lumps, shells, faces, loops and wires.
//!
//! Each collection lists its entities in the order a walk of the stored
//! structure first meets them, without repeats; only a loop's edges keep
//! them (an edge used twice by one loop is listed twice). The walk goes from
//! a body to its lumps, from a lump to its shells, from a shell to its
//! faces, from a face to its loops and from a loop to its co-edges in loop
//! order, each co-edge giving its edge. Vertices come from an edge list by
//! chaining consecutive edges (see [`Topology::face_vertices`]).

use std::collections::{HashSet, VecDeque};
use std::hash::Hash;

use crate::ids::{BodyId, CoEdgeId, EdgeId, FaceId, LoopId, LumpId, ShellId, VertexId, WireId};
use crate::topology::Topology;
use crate::traversal;

/// A list that keeps each item once, at its first position.
struct Listing<T> {
    items: Vec<T>,
    seen: HashSet<T>,
}

impl<T: Copy + Eq + Hash> Listing<T> {
    fn new() -> Self {
        Self {
            items: Vec::new(),
            seen: HashSet::new(),
        }
    }

    /// Appends `item` unless it is already listed.
    fn push(&mut self, item: T) {
        if self.seen.insert(item) {
            self.items.push(item);
        }
    }

    fn into_vec(self) -> Vec<T> {
        self.items
    }
}

impl Topology {
    /// The edges of a loop's co-edges in loop order, repeats kept: a seam
    /// run both ways by the loop is listed twice (`BRepLoop.edges`).
    #[must_use]
    pub fn loop_edges(&self, id: LoopId) -> Vec<EdgeId> {
        self.loop_coedges(id)
            .iter()
            .filter_map(|&c| self.coedge(c).map(|c| c.edge))
            .collect()
    }

    /// The edges of a face: its loops in order, each loop's edges in loop
    /// order, each edge once (`BRepFace.edges`). Curve-less edges are
    /// included.
    #[must_use]
    pub fn face_edges(&self, id: FaceId) -> Vec<EdgeId> {
        let mut edges = Listing::new();
        for &l in self.face_loops(id) {
            for e in self.loop_edges(l) {
                edges.push(e);
            }
        }
        edges.into_vec()
    }

    /// The vertices of a face, chained from its edges
    /// (`BRepFace.vertices`).
    ///
    /// Successive edges sharing a vertex form a chain. The first edge of a
    /// chain gives its far end, then the end it shares with the next edge;
    /// each further edge of the chain gives its end it does not share with
    /// the edge before. An edge sharing no vertex with the edge before or
    /// after it gives nothing, except the last edge, which gives its start
    /// then its end. Each vertex is listed once.
    #[must_use]
    pub fn face_vertices(&self, id: FaceId) -> Vec<VertexId> {
        self.chained_vertices(&self.face_edges(id))
    }

    /// The edges of a shell's wires, in wire walk order, each once.
    fn shell_wire_edges(&self, id: ShellId) -> Vec<EdgeId> {
        let mut edges = Listing::new();
        if let Some(shell) = self.shell(id) {
            for &w in &shell.wires {
                for e in self.wire_edges(w) {
                    edges.push(e);
                }
            }
        }
        edges.into_vec()
    }

    /// The edges of a body (`BRepBody.edges`): for each lump and shell, the
    /// edges of the shell's faces, then the edges of its wires; last, the
    /// edges of the body's own wires. Each edge once.
    #[must_use]
    pub fn body_edges(&self, id: BodyId) -> Vec<EdgeId> {
        let mut edges = Listing::new();
        let Some(body) = self.body(id) else {
            return Vec::new();
        };
        for &lump in &body.lumps {
            for &shell in self.lump(lump).map_or(&[][..], |l| l.shells.as_slice()) {
                for &face in self.shell_faces(shell) {
                    for e in self.face_edges(face) {
                        edges.push(e);
                    }
                }
                for e in self.shell_wire_edges(shell) {
                    edges.push(e);
                }
            }
        }
        for &w in &body.wires {
            for e in self.wire_edges(w) {
                edges.push(e);
            }
        }
        edges.into_vec()
    }

    /// The vertices of a body, chained from its edges like a face's
    /// (`BRepBody.vertices`).
    #[must_use]
    pub fn body_vertices(&self, id: BodyId) -> Vec<VertexId> {
        self.chained_vertices(&self.body_edges(id))
    }

    /// The shells of a body: each lump's shells in order
    /// (`BRepBody.shells`).
    #[must_use]
    pub fn body_shells(&self, id: BodyId) -> Vec<ShellId> {
        let mut shells = Listing::new();
        if let Some(body) = self.body(id) {
            for &lump in &body.lumps {
                for &s in self.lump(lump).map_or(&[][..], |l| l.shells.as_slice()) {
                    shells.push(s);
                }
            }
        }
        shells.into_vec()
    }

    /// The wires of a body: its own wires, then each shell's wires
    /// (`BRepBody.wires`).
    #[must_use]
    pub fn body_wires(&self, id: BodyId) -> Vec<WireId> {
        let mut wires = Listing::new();
        if let Some(body) = self.body(id) {
            for &w in &body.wires {
                wires.push(w);
            }
        }
        for shell in self.body_shells(id) {
            for &w in self.shell(shell).map_or(&[][..], |s| s.wires.as_slice()) {
                wires.push(w);
            }
        }
        wires.into_vec()
    }

    /// The faces of a lump: each shell's faces, each once
    /// (`BRepLump.faces`).
    #[must_use]
    pub fn lump_faces(&self, id: LumpId) -> Vec<FaceId> {
        let mut faces = Listing::new();
        for &s in self.lump(id).map_or(&[][..], |l| l.shells.as_slice()) {
            for &f in self.shell_faces(s) {
                faces.push(f);
            }
        }
        faces.into_vec()
    }

    /// The edges of a lump's faces, each once; wire edges are not included
    /// (`BRepLump.edges`).
    #[must_use]
    pub fn lump_edges(&self, id: LumpId) -> Vec<EdgeId> {
        let mut edges = Listing::new();
        for f in self.lump_faces(id) {
            for e in self.face_edges(f) {
                edges.push(e);
            }
        }
        edges.into_vec()
    }

    /// The vertices of a lump's face edges, each once
    /// (`BRepLump.vertices`).
    #[must_use]
    pub fn lump_vertices(&self, id: LumpId) -> Vec<VertexId> {
        self.edge_end_vertices(&self.lump_edges(id))
    }

    /// The edges of a shell's faces, each once; wire edges are not included
    /// (`BRepShell.edges`).
    #[must_use]
    pub fn shell_edges(&self, id: ShellId) -> Vec<EdgeId> {
        let mut edges = Listing::new();
        for &f in self.shell_faces(id) {
            for e in self.face_edges(f) {
                edges.push(e);
            }
        }
        edges.into_vec()
    }

    /// The vertices of a shell's face edges, each once
    /// (`BRepShell.vertices`).
    #[must_use]
    pub fn shell_vertices(&self, id: ShellId) -> Vec<VertexId> {
        self.edge_end_vertices(&self.shell_edges(id))
    }

    /// The shell's first wire, if any (`BRepShell.wire`).
    #[must_use]
    pub fn shell_wire(&self, id: ShellId) -> Option<WireId> {
        self.shell(id).and_then(|s| s.wires.first().copied())
    }

    /// The edges of a wire in walk order, each once (`BRepWire.edges`).
    #[must_use]
    pub fn wire_edges(&self, id: WireId) -> Vec<EdgeId> {
        let mut edges = Listing::new();
        for c in traversal::wire_coedges(self, id) {
            if let Some(c) = self.coedge(c) {
                edges.push(c.edge);
            }
        }
        edges.into_vec()
    }

    /// The ends of a wire's edges, each once (`BRepWire.vertices`).
    #[must_use]
    pub fn wire_vertices(&self, id: WireId) -> Vec<VertexId> {
        self.edge_end_vertices(&self.wire_edges(id))
    }

    /// The edges meeting at a vertex (`BRepVertex.edges`): the walk starts
    /// at the vertex's stored edges that end there, in stored order, from
    /// each one's stored co-edge, and goes breadth first over co-edges. Each
    /// co-edge gives its edge, then queues the other co-edges of its edge's
    /// ring, its previous co-edge when it starts at the vertex and its next
    /// when it ends there. A stored edge with no co-edge gives just itself.
    /// Each edge once; curve-less and wire edges included.
    #[must_use]
    pub fn vertex_edges(&self, id: VertexId) -> Vec<EdgeId> {
        let mut edges = Listing::new();
        let Some(vertex) = self.vertex(id) else {
            return Vec::new();
        };
        let mut queue: VecDeque<CoEdgeId> = VecDeque::new();
        let mut queued: HashSet<CoEdgeId> = HashSet::new();
        for &e in &vertex.edges {
            let Some(edge) = self.edge(e) else { continue };
            if edge.start != id && edge.end != id {
                continue;
            }
            match edge.coedge {
                Some(c) if self.coedge(c).is_some() => {
                    if queued.insert(c) {
                        queue.push_back(c);
                    }
                }
                _ => edges.push(e),
            }
        }
        while let Some(c) = queue.pop_front() {
            let Some(coedge) = self.coedge(c) else {
                continue;
            };
            edges.push(coedge.edge);
            let Some(edge) = self.edge(coedge.edge) else {
                continue;
            };
            let (start, end) = if coedge.forward {
                (edge.start, edge.end)
            } else {
                (edge.end, edge.start)
            };
            let mut next = traversal::coedge_ring(self, coedge.edge);
            next.retain(|&other| other != c);
            if start == id {
                next.extend(traversal::coedge_previous(self, c));
            }
            if end == id {
                next.extend(traversal::coedge_next(self, c));
            }
            for other in next {
                if queued.insert(other) {
                    queue.push_back(other);
                }
            }
        }
        edges.into_vec()
    }

    /// The faces around a vertex: the faces of each of its edges in turn
    /// ([`Topology::vertex_edges`], each edge's faces in ring order), each
    /// face once (`BRepVertex.faces`).
    #[must_use]
    pub fn vertex_faces(&self, id: VertexId) -> Vec<FaceId> {
        let mut faces = Listing::new();
        for e in self.vertex_edges(id) {
            for f in self.edge_faces(e) {
                faces.push(f);
            }
        }
        faces.into_vec()
    }

    /// The start and end of each edge in turn, each vertex once.
    fn edge_end_vertices(&self, edges: &[EdgeId]) -> Vec<VertexId> {
        let mut vertices = Listing::new();
        for &e in edges {
            if let Some(edge) = self.edge(e) {
                vertices.push(edge.start);
                vertices.push(edge.end);
            }
        }
        vertices.into_vec()
    }

    /// The vertices of an edge list, chained as described at
    /// [`Topology::face_vertices`].
    fn chained_vertices(&self, edges: &[EdgeId]) -> Vec<VertexId> {
        let ends: Vec<Option<(VertexId, VertexId)>> = edges
            .iter()
            .map(|&e| self.edge(e).map(|x| (x.start, x.end)))
            .collect();
        let mut vertices = Listing::new();
        // Whether the edge before the current one is chained to its own
        // predecessor.
        let mut chained = false;
        for i in 1..ends.len() {
            let (Some(prev), Some(cur)) = (ends[i - 1], ends[i]) else {
                chained = false;
                continue;
            };
            let shared = [prev.1, prev.0]
                .into_iter()
                .find(|&v| v == cur.0 || v == cur.1);
            let Some(shared) = shared else {
                chained = false;
                continue;
            };
            if !chained {
                let far = if prev.0 == shared { prev.1 } else { prev.0 };
                vertices.push(far);
                vertices.push(shared);
            }
            let other = if cur.0 == shared { cur.1 } else { cur.0 };
            vertices.push(other);
            chained = true;
        }
        if !chained && let Some(Some((start, end))) = ends.last() {
            vertices.push(*start);
            vertices.push(*end);
        }
        vertices.into_vec()
    }
}
