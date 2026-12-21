//! The topology arena: the eight entity collections plus the derived
//! edge-to-co-edge back-reference, with validating constructors and the
//! adjacency queries.
//!
//! Collections are append-only; adding an entity validates its references and
//! keeps every back-reference in step (the shell's face list, the face's loop
//! list, the loop's co-edge list, the edge's co-edge list). [`Topology::new`]
//! gives an empty topology; [`Topology::from_parts`] takes stored parts (as a
//! file reader produces) without validating them, for a later
//! [`validity::check`](crate::validity::check) pass.

use cw_geom::Curve3D;
use cw_math::Point3;

use crate::entities::{Body, CoEdge, Edge, Face, Loop, Lump, Shell, TopologyParts, Vertex};
use crate::error::{EntityKind, TopologyError};
use crate::ids::{BodyId, CoEdgeId, EdgeId, FaceId, LoopId, LumpId, ShellId, VertexId};

/// The topology: every entity of every body, in one set of parallel
/// collections, plus the derived back-references.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Topology {
    parts: TopologyParts,
    /// For each edge, the co-edges using it, in co-edge order. Derived from
    /// the co-edge list; rebuilt by [`Topology::from_parts`].
    edge_coedges: Vec<Vec<CoEdgeId>>,
}

impl Topology {
    /// An empty topology.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// Builds a topology from stored parts, rebuilding the derived
    /// back-references. References are not validated; dangling ones survive
    /// and [`validity::check`](crate::validity::check) reports them.
    #[must_use]
    pub fn from_parts(parts: TopologyParts) -> Self {
        let mut topo = Self {
            parts,
            edge_coedges: Vec::new(),
        };
        topo.rebuild_index();
        topo
    }

    /// The stored parts (read-only).
    #[must_use]
    pub fn parts(&self) -> &TopologyParts {
        &self.parts
    }

    /// The stored parts (mutable, for repairs).
    ///
    /// The derived edge index is only kept in step by the validating
    /// constructors, by [`Topology::add_coedge`] and by
    /// [`Topology::rebuild_index`]: after a bulk edit through this handle,
    /// call [`Topology::rebuild_index`] before querying incidence. Note
    /// that removing or reordering arena entries also breaks ID identity
    /// (an existing id may resolve to a different entity);
    /// [`validity::check`](crate::validity::check) reports the result.
    pub fn parts_mut(&mut self) -> &mut TopologyParts {
        &mut self.parts
    }

    /// Rebuilds the derived edge-to-co-edge index from the stored parts:
    /// the checked reconstruction path for bulk edits made through
    /// [`Topology::parts_mut`].
    pub fn rebuild_index(&mut self) {
        let mut edge_coedges = vec![Vec::new(); self.parts.edges.len()];
        for (index, coedge) in self.parts.coedges.iter().enumerate() {
            if let Some(slot) = edge_coedges.get_mut(coedge.edge.index() as usize) {
                slot.push(CoEdgeId::new(index as u32));
            }
        }
        self.edge_coedges = edge_coedges;
    }

    /// Splits the topology back into stored parts, dropping the derived
    /// back-references.
    #[must_use]
    pub fn into_parts(self) -> TopologyParts {
        self.parts
    }

    // ----- construction -----

    /// Adds a vertex; infallible.
    pub fn add_vertex(&mut self, point: Point3) -> VertexId {
        self.parts.vertices.push(Vertex { point });
        VertexId::new((self.parts.vertices.len() - 1) as u32)
    }

    /// Adds an edge with the given curve and end vertices. Fails when a vertex
    /// is missing (`MissingReference`).
    pub fn add_edge(
        &mut self,
        curve: Curve3D,
        start: VertexId,
        end: VertexId,
    ) -> Result<EdgeId, TopologyError> {
        for (kind, id) in [(EntityKind::Vertex, start), (EntityKind::Vertex, end)] {
            if self.parts.vertices.get(id.index() as usize).is_none() {
                return Err(TopologyError::MissingReference {
                    kind,
                    index: id.index(),
                });
            }
        }
        self.parts.edges.push(Edge { curve, start, end });
        self.edge_coedges.push(Vec::new());
        Ok(EdgeId::new((self.parts.edges.len() - 1) as u32))
    }

    /// Adds a body; infallible.
    pub fn add_body(&mut self) -> BodyId {
        self.parts.bodies.push(Body { lumps: Vec::new() });
        BodyId::new((self.parts.bodies.len() - 1) as u32)
    }

    /// Adds a lump to a body. Fails when the body is missing.
    pub fn add_lump(&mut self, body: BodyId) -> Result<LumpId, TopologyError> {
        let slot = self.parts.bodies.get_mut(body.index() as usize).ok_or(
            TopologyError::MissingReference {
                kind: EntityKind::Body,
                index: body.index(),
            },
        )?;
        slot.lumps.push(LumpId::new(self.parts.lumps.len() as u32));
        self.parts.lumps.push(Lump {
            shells: Vec::new(),
            body,
        });
        Ok(LumpId::new((self.parts.lumps.len() - 1) as u32))
    }

    /// Adds a shell to a lump. Fails when the lump is missing.
    pub fn add_shell(&mut self, lump: LumpId, closed: bool) -> Result<ShellId, TopologyError> {
        let slot = self.parts.lumps.get_mut(lump.index() as usize).ok_or(
            TopologyError::MissingReference {
                kind: EntityKind::Lump,
                index: lump.index(),
            },
        )?;
        slot.shells
            .push(ShellId::new(self.parts.shells.len() as u32));
        self.parts.shells.push(Shell {
            faces: Vec::new(),
            lump,
            closed,
            void: false,
        });
        Ok(ShellId::new((self.parts.shells.len() - 1) as u32))
    }

    /// Adds a face to a shell with the given surface. Fails when the shell is
    /// missing. The face starts without loops; [`Topology::add_loop`] adds
    /// them.
    pub fn add_face(
        &mut self,
        surface: cw_geom::Surface,
        shell: ShellId,
    ) -> Result<FaceId, TopologyError> {
        let slot = self.parts.shells.get_mut(shell.index() as usize).ok_or(
            TopologyError::MissingReference {
                kind: EntityKind::Shell,
                index: shell.index(),
            },
        )?;
        slot.faces.push(FaceId::new(self.parts.faces.len() as u32));
        self.parts.faces.push(Face {
            surface,
            shell,
            loops: Vec::new(),
        });
        Ok(FaceId::new((self.parts.faces.len() - 1) as u32))
    }

    /// Adds an empty loop to a face. Fails when the face is missing.
    pub fn add_loop(&mut self, face: FaceId) -> Result<LoopId, TopologyError> {
        let slot = self.parts.faces.get_mut(face.index() as usize).ok_or(
            TopologyError::MissingReference {
                kind: EntityKind::Face,
                index: face.index(),
            },
        )?;
        slot.loops.push(LoopId::new(self.parts.loops.len() as u32));
        self.parts.loops.push(Loop {
            face,
            coedges: Vec::new(),
        });
        Ok(LoopId::new((self.parts.loops.len() - 1) as u32))
    }

    /// Adds a co-edge using an edge in a loop, and appends it to the loop's
    /// co-edge list and the edge's back-reference list. Fails when the edge or
    /// the loop is missing.
    pub fn add_coedge(
        &mut self,
        edge: EdgeId,
        in_loop: LoopId,
        forward: bool,
    ) -> Result<CoEdgeId, TopologyError> {
        if self.parts.edges.get(edge.index() as usize).is_none() {
            return Err(TopologyError::MissingReference {
                kind: EntityKind::Edge,
                index: edge.index(),
            });
        }
        let loop_slot = self.parts.loops.get_mut(in_loop.index() as usize).ok_or(
            TopologyError::MissingReference {
                kind: EntityKind::Loop,
                index: in_loop.index(),
            },
        )?;
        loop_slot
            .coedges
            .push(CoEdgeId::new(self.parts.coedges.len() as u32));
        self.parts.coedges.push(CoEdge {
            edge,
            in_loop,
            forward,
        });
        // The edge exists (validated above), so the cache must have a slot
        // for it. A bulk edit through `parts_mut` can have grown the edge
        // arena behind the cache's back; grow the cache to match instead of
        // silently dropping the incidence.
        while self.edge_coedges.len() < self.parts.edges.len() {
            self.edge_coedges.push(Vec::new());
        }
        // Sound: edge.index() < edges.len() <= edge_coedges.len().
        self.edge_coedges[edge.index() as usize]
            .push(CoEdgeId::new((self.parts.coedges.len() - 1) as u32));
        Ok(CoEdgeId::new((self.parts.coedges.len() - 1) as u32))
    }

    // ----- accessors -----

    /// The vertex, or `None` when the id dangles.
    #[must_use]
    pub fn vertex(&self, id: VertexId) -> Option<&Vertex> {
        self.parts.vertices.get(id.index() as usize)
    }

    /// The edge, or `None` when the id dangles.
    #[must_use]
    pub fn edge(&self, id: EdgeId) -> Option<&Edge> {
        self.parts.edges.get(id.index() as usize)
    }

    /// The co-edge, or `None` when the id dangles.
    #[must_use]
    pub fn coedge(&self, id: CoEdgeId) -> Option<&CoEdge> {
        self.parts.coedges.get(id.index() as usize)
    }

    /// The loop, or `None` when the id dangles.
    #[must_use]
    pub fn loop_(&self, id: LoopId) -> Option<&Loop> {
        self.parts.loops.get(id.index() as usize)
    }

    /// The face, or `None` when the id dangles.
    #[must_use]
    pub fn face(&self, id: FaceId) -> Option<&Face> {
        self.parts.faces.get(id.index() as usize)
    }

    /// The shell, or `None` when the id dangles.
    #[must_use]
    pub fn shell(&self, id: ShellId) -> Option<&Shell> {
        self.parts.shells.get(id.index() as usize)
    }

    /// The lump, or `None` when the id dangles.
    #[must_use]
    pub fn lump(&self, id: LumpId) -> Option<&Lump> {
        self.parts.lumps.get(id.index() as usize)
    }

    /// The body, or `None` when the id dangles.
    #[must_use]
    pub fn body(&self, id: BodyId) -> Option<&Body> {
        self.parts.bodies.get(id.index() as usize)
    }

    /// The co-edges using an edge, in co-edge order.
    #[must_use]
    pub fn edge_coedges(&self, edge: EdgeId) -> &[CoEdgeId] {
        self.edge_coedges
            .get(edge.index() as usize)
            .map_or(&[], Vec::as_slice)
    }

    /// The co-edges of a loop, in loop order.
    #[must_use]
    pub fn loop_coedges(&self, id: LoopId) -> &[CoEdgeId] {
        self.parts
            .loops
            .get(id.index() as usize)
            .map_or(&[], |l| l.coedges.as_slice())
    }

    /// The loops of a face, in kernel order (first is the outer loop).
    #[must_use]
    pub fn face_loops(&self, id: FaceId) -> &[LoopId] {
        self.parts
            .faces
            .get(id.index() as usize)
            .map_or(&[], |f| f.loops.as_slice())
    }

    /// The faces of a shell, in kernel order.
    #[must_use]
    pub fn shell_faces(&self, id: ShellId) -> &[FaceId] {
        self.parts
            .shells
            .get(id.index() as usize)
            .map_or(&[], |s| s.faces.as_slice())
    }

    /// The faces using an edge through their co-edges (`BRepEdge.faces`), in
    /// co-edge order and with duplicates (a seam's face appears twice).
    #[must_use]
    pub fn edge_faces(&self, edge: EdgeId) -> Vec<FaceId> {
        let mut faces = Vec::new();
        for &coedge in self.edge_coedges(edge) {
            if let Some(loop_id) = self
                .parts
                .coedges
                .get(coedge.index() as usize)
                .map(|c| c.in_loop)
                .and_then(|l| self.parts.loops.get(l.index() as usize))
                .map(|l| l.face)
            {
                faces.push(loop_id);
            }
        }
        faces
    }

    /// True when every edge is used by at most two co-edges (the aggregate
    /// result the kernel calls `IS_NONMANIFOLD`).
    #[must_use]
    pub fn is_manifold(&self) -> bool {
        self.edge_coedges.iter().all(|list| list.len() <= 2)
    }

    /// True when the body is a closed solid: it has at least one lump, every
    /// lump has at least one shell and every shell is closed. Fails with
    /// `BodyHasNoGeometry` when the body has no lumps (`BRepBody.isSolid`
    /// fails on an empty body).
    pub fn is_solid(&self, body: BodyId) -> Result<bool, TopologyError> {
        let Some(part) = self.body(body) else {
            return Err(TopologyError::BodyHasNoGeometry {
                index: body.index(),
            });
        };
        if part.lumps.is_empty() {
            return Err(TopologyError::BodyHasNoGeometry {
                index: body.index(),
            });
        }
        let mut solid = true;
        for &lump in &part.lumps {
            let Some(lump) = self.lump(lump) else {
                solid = false;
                continue;
            };
            // A solid lump needs an exterior (non-void) shell, and every
            // shell must be closed by its own faces — the stored `closed`
            // flag alone is not enough.
            let has_exterior = lump
                .shells
                .iter()
                .any(|&s| self.shell(s).is_some_and(|sh| !sh.void));
            if !has_exterior {
                solid = false;
                continue;
            }
            for &shell in &lump.shells {
                let index = shell.index() as usize;
                if !self
                    .shell(shell)
                    .is_some_and(|s| s.closed && crate::validity::shell_is_closed(self, index))
                    || !crate::validity::shell_is_connected(self, index)
                {
                    solid = false;
                }
            }
        }
        Ok(solid)
    }

    /// The faces of a body (lumps to shells to faces), in kernel order.
    #[must_use]
    pub fn body_faces(&self, body: BodyId) -> Vec<FaceId> {
        let mut faces = Vec::new();
        if let Some(part) = self.body(body) {
            for &lump in &part.lumps {
                if let Some(lump) = self.lump(lump) {
                    for &shell in &lump.shells {
                        if let Some(shell) = self.shell(shell) {
                            faces.extend_from_slice(&shell.faces);
                        }
                    }
                }
            }
        }
        faces
    }
}
