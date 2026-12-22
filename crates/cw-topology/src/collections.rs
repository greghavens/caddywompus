//! The entity collections of bodies, lumps, shells, faces, loops and wires.
//!
//! Each collection lists its entities in the order a walk of the stored
//! structure first meets them, without repeats; only a loop's edges keep
//! them (an edge used twice by one loop is listed twice). The walk goes from
//! a body to its lumps, from a lump to its shells, from a shell to its
//! faces, from a face to its loops and from a loop to its co-edges in loop
//! order, each co-edge giving its edge. Vertices come from an edge list by
//! chaining consecutive edges (see [`Topology::face_vertices`]).

use crate::ids::{BodyId, EdgeId, FaceId, LoopId, LumpId, ShellId, VertexId, WireId};
use crate::topology::Topology;
use crate::traversal;

/// Appends `item` unless it is already listed.
fn push_new<T: PartialEq>(list: &mut Vec<T>, item: T) {
    if !list.contains(&item) {
        list.push(item);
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
        let mut edges = Vec::new();
        for &l in self.face_loops(id) {
            for e in self.loop_edges(l) {
                push_new(&mut edges, e);
            }
        }
        edges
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
        let mut edges = Vec::new();
        if let Some(shell) = self.shell(id) {
            for &w in &shell.wires {
                for e in self.wire_edges(w) {
                    push_new(&mut edges, e);
                }
            }
        }
        edges
    }

    /// The edges of a body (`BRepBody.edges`): for each lump and shell, the
    /// edges of the shell's faces, then the edges of its wires; last, the
    /// edges of the body's own wires. Each edge once.
    #[must_use]
    pub fn body_edges(&self, id: BodyId) -> Vec<EdgeId> {
        let mut edges = Vec::new();
        let Some(body) = self.body(id) else {
            return edges;
        };
        for &lump in &body.lumps {
            for &shell in self.lump(lump).map_or(&[][..], |l| l.shells.as_slice()) {
                for &face in self.shell_faces(shell) {
                    for e in self.face_edges(face) {
                        push_new(&mut edges, e);
                    }
                }
                for e in self.shell_wire_edges(shell) {
                    push_new(&mut edges, e);
                }
            }
        }
        for &w in &body.wires {
            for e in self.wire_edges(w) {
                push_new(&mut edges, e);
            }
        }
        edges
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
        let mut shells = Vec::new();
        if let Some(body) = self.body(id) {
            for &lump in &body.lumps {
                for &s in self.lump(lump).map_or(&[][..], |l| l.shells.as_slice()) {
                    push_new(&mut shells, s);
                }
            }
        }
        shells
    }

    /// The wires of a body: its own wires, then each shell's wires
    /// (`BRepBody.wires`).
    #[must_use]
    pub fn body_wires(&self, id: BodyId) -> Vec<WireId> {
        let mut wires = Vec::new();
        if let Some(body) = self.body(id) {
            for &w in &body.wires {
                push_new(&mut wires, w);
            }
        }
        for shell in self.body_shells(id) {
            for &w in self.shell(shell).map_or(&[][..], |s| s.wires.as_slice()) {
                push_new(&mut wires, w);
            }
        }
        wires
    }

    /// The faces of a lump: each shell's faces, each once
    /// (`BRepLump.faces`).
    #[must_use]
    pub fn lump_faces(&self, id: LumpId) -> Vec<FaceId> {
        let mut faces = Vec::new();
        for &s in self.lump(id).map_or(&[][..], |l| l.shells.as_slice()) {
            for &f in self.shell_faces(s) {
                push_new(&mut faces, f);
            }
        }
        faces
    }

    /// The edges of a lump's faces, each once; wire edges are not included
    /// (`BRepLump.edges`).
    #[must_use]
    pub fn lump_edges(&self, id: LumpId) -> Vec<EdgeId> {
        let mut edges = Vec::new();
        for f in self.lump_faces(id) {
            for e in self.face_edges(f) {
                push_new(&mut edges, e);
            }
        }
        edges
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
        let mut edges = Vec::new();
        for &f in self.shell_faces(id) {
            for e in self.face_edges(f) {
                push_new(&mut edges, e);
            }
        }
        edges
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
        let mut edges = Vec::new();
        for c in traversal::wire_coedges(self, id) {
            if let Some(c) = self.coedge(c) {
                push_new(&mut edges, c.edge);
            }
        }
        edges
    }

    /// The ends of a wire's edges, each once (`BRepWire.vertices`).
    #[must_use]
    pub fn wire_vertices(&self, id: WireId) -> Vec<VertexId> {
        self.edge_end_vertices(&self.wire_edges(id))
    }

    /// The start and end of each edge in turn, each vertex once.
    fn edge_end_vertices(&self, edges: &[EdgeId]) -> Vec<VertexId> {
        let mut vertices = Vec::new();
        for &e in edges {
            if let Some(edge) = self.edge(e) {
                push_new(&mut vertices, edge.start);
                push_new(&mut vertices, edge.end);
            }
        }
        vertices
    }

    /// The vertices of an edge list, chained as described at
    /// [`Topology::face_vertices`].
    fn chained_vertices(&self, edges: &[EdgeId]) -> Vec<VertexId> {
        let ends: Vec<Option<(VertexId, VertexId)>> = edges
            .iter()
            .map(|&e| self.edge(e).map(|x| (x.start, x.end)))
            .collect();
        let mut vertices = Vec::new();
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
                push_new(&mut vertices, far);
                push_new(&mut vertices, shared);
            }
            let other = if cur.0 == shared { cur.1 } else { cur.0 };
            push_new(&mut vertices, other);
            chained = true;
        }
        if !chained && let Some(Some((start, end))) = ends.last() {
            push_new(&mut vertices, *start);
            push_new(&mut vertices, *end);
        }
        vertices
    }
}
