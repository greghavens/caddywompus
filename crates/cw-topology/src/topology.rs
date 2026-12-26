//! The topology arena: the nine entity collections plus the derived
//! edge-to-co-edge back-reference, with validating constructors and the
//! adjacency queries.
//!
//! Collections are append-only; adding an entity validates its references and
//! keeps every back-reference in step (the shell's face list, the face's loop
//! list, the loop's co-edge list, the edge's co-edge list). [`Topology::new`]
//! gives an empty topology; [`Topology::from_parts`] takes stored parts (as a
//! file reader produces) without validating them, for a later
//! [`validity::check`](crate::validity::check) pass.

use std::collections::HashSet;

use cw_geom::Curve3D;
use cw_math::eval::CurveEvaluator;
use cw_math::{Interval, Point3};

use crate::entities::{
    Body, CoEdge, CoEdgeOwner, Edge, Face, FaceSides, Loop, Lump, Shell, TopologyParts, Vertex,
    Wire, WireOwner,
};
use crate::error::{EntityKind, TopologyError};
use crate::ids::{BodyId, CoEdgeId, EdgeId, FaceId, LoopId, LumpId, ShellId, VertexId, WireId};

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
    /// and [`validity::check`](crate::validity::check) reports them. Every
    /// arena capacity is validated during the rebuild: a stored arena past
    /// the `u32` entity-id capacity is rejected (see
    /// [`Topology::rebuild_index`]).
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
    /// [`Topology::parts_mut`]. Every arena capacity is validated before
    /// reconstruction: an oversized stored arena (more than `u32::MAX + 1`
    /// entries in any collection) cannot be represented by `u32` entity ids,
    /// and this infallible entry point rejects it with a capacity panic
    /// instead of rebuilding on a wrapping index. Fallible entry points
    /// report [`TopologyError::ArenaCapacityExceeded`] instead.
    pub fn rebuild_index(&mut self) {
        for (kind, len) in [
            (EntityKind::Vertex, self.parts.vertices.len()),
            (EntityKind::Edge, self.parts.edges.len()),
            (EntityKind::CoEdge, self.parts.coedges.len()),
            (EntityKind::Loop, self.parts.loops.len()),
            (EntityKind::Face, self.parts.faces.len()),
            (EntityKind::Shell, self.parts.shells.len()),
            (EntityKind::Lump, self.parts.lumps.len()),
            (EntityKind::Body, self.parts.bodies.len()),
            (EntityKind::Wire, self.parts.wires.len()),
        ] {
            if !arena_fits(len) {
                panic!(
                    "the {kind} collection holds {len} entries; entity ids are u32 indices (max {} entries)",
                    u32::MAX as usize + 1
                );
            }
        }
        let mut edge_coedges = vec![Vec::new(); self.parts.edges.len()];
        for (index, coedge) in self.parts.coedges.iter().enumerate() {
            if let Some(slot) = edge_coedges.get_mut(coedge.edge.index() as usize) {
                slot.push(CoEdgeId::new(arena_slot(index)));
            }
        }
        // Stored links missing from hand-built parts follow construction
        // order: an edge's first co-edge, a vertex's first edge.
        for (edge, uses) in self.parts.edges.iter_mut().zip(&edge_coedges) {
            if edge.coedge.is_none_or(|c| !uses.contains(&c)) {
                edge.coedge = uses.first().copied();
            }
        }
        for (index, edge) in self.parts.edges.iter().enumerate() {
            for v in [edge.start, edge.end] {
                if let Some(vertex) = self.parts.vertices.get_mut(v.index() as usize)
                    && vertex.edges.is_empty()
                {
                    vertex.edges.push(EdgeId::new(arena_slot(index)));
                }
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

    /// Adds a vertex; infallible. The vertex arena must stay below the `u32`
    /// entity-id capacity: past it the slot conversion rejects the new slot
    /// instead of wrapping it onto an existing entity.
    pub fn add_vertex(&mut self, point: Point3) -> VertexId {
        let id = VertexId::new(arena_slot(self.parts.vertices.len()));
        self.parts.vertices.push(Vertex::new(point));
        id
    }

    /// Adds an edge over the whole of `curve`, running along the curve's
    /// parameter direction. Fails when a vertex is missing
    /// (`MissingReference`).
    pub fn add_edge(
        &mut self,
        curve: Curve3D,
        start: VertexId,
        end: VertexId,
    ) -> Result<EdgeId, TopologyError> {
        let mut edge = Edge::new(curve, start, end);
        self.bound_by_vertices(&mut edge);
        self.push_edge(edge)
    }

    /// An edge on a curve with no bounded range (an infinite line) uses the
    /// stretch between its vertices: the range runs between the vertices'
    /// parameters on the curve, reversed when the end vertex comes first.
    /// Vertices that do not resolve or do not project leave the edge as it is.
    fn bound_by_vertices(&self, edge: &mut Edge) {
        let Some(curve) = edge.curve.as_ref() else {
            return;
        };
        if curve.parameter_range().is_bounded() {
            return;
        }
        let parameter = |v: VertexId| {
            self.parts
                .vertices
                .get(v.index() as usize)
                .and_then(|vertex| curve.parameter_at_point(vertex.point).ok())
        };
        if let (Some(t0), Some(t1)) = (parameter(edge.start), parameter(edge.end)) {
            edge.range = Some(Interval::new(t0.min(t1), t0.max(t1)));
            edge.reversed = t1 < t0;
        }
    }

    /// Adds an edge over the curve parameters `range` (low to high), running
    /// against the curve's parameter direction when `reversed`. Fails when a
    /// vertex is missing (`MissingReference`).
    pub fn add_edge_on_range(
        &mut self,
        curve: Curve3D,
        start: VertexId,
        end: VertexId,
        range: Interval,
        reversed: bool,
    ) -> Result<EdgeId, TopologyError> {
        let mut edge = Edge::new(curve, start, end);
        edge.range = Some(range);
        edge.reversed = reversed;
        self.push_edge(edge)
    }

    /// Adds a degenerate edge: no curve, `vertex` at both ends (the apex of
    /// a cone). Fails when the vertex is missing (`MissingReference`).
    pub fn add_degenerate_edge(&mut self, vertex: VertexId) -> Result<EdgeId, TopologyError> {
        self.push_edge(Edge::degenerate(vertex))
    }

    /// Adds an edge with the curve, sense and parameter range of `edge`
    /// (a degenerate edge stays degenerate) between `start` and `end`: how
    /// an edge is copied into another topology. Fails when a vertex is
    /// missing (`MissingReference`).
    pub fn add_edge_like(
        &mut self,
        edge: &Edge,
        start: VertexId,
        end: VertexId,
    ) -> Result<EdgeId, TopologyError> {
        self.push_edge(Edge {
            start,
            end,
            ..edge.clone()
        })
    }

    /// Validates an edge's end vertices and appends it.
    fn push_edge(&mut self, edge: Edge) -> Result<EdgeId, TopologyError> {
        for id in [edge.start, edge.end] {
            if self.parts.vertices.get(id.index() as usize).is_none() {
                return Err(TopologyError::MissingReference {
                    kind: EntityKind::Vertex,
                    index: id.index(),
                });
            }
        }
        let len = self.parts.edges.len();
        let Some(new_slot) = try_arena_slot(len) else {
            return Err(TopologyError::ArenaCapacityExceeded {
                kind: EntityKind::Edge,
                slot: len,
            });
        };
        let id = EdgeId::new(new_slot);
        // A vertex without an edge stores the first one built at it.
        for v in [edge.start, edge.end] {
            let vertex = &mut self.parts.vertices[v.index() as usize];
            if vertex.edges.is_empty() {
                vertex.edges.push(id);
            }
        }
        self.parts.edges.push(Edge {
            coedge: None,
            ..edge
        });
        self.edge_coedges.push(Vec::new());
        Ok(id)
    }

    /// Adds a body; infallible. The body arena must stay below the `u32`
    /// entity-id capacity: past it the slot conversion rejects the new slot
    /// instead of wrapping it onto an existing entity.
    pub fn add_body(&mut self) -> BodyId {
        let id = BodyId::new(arena_slot(self.parts.bodies.len()));
        self.parts.bodies.push(Body {
            lumps: Vec::new(),
            wires: Vec::new(),
        });
        id
    }

    /// Adds a lump to a body. Fails when the body is missing, or when the
    /// lump arena is past the `u32` entity-id capacity.
    pub fn add_lump(&mut self, body: BodyId) -> Result<LumpId, TopologyError> {
        let len = self.parts.lumps.len();
        let Some(new_slot) = try_arena_slot(len) else {
            return Err(TopologyError::ArenaCapacityExceeded {
                kind: EntityKind::Lump,
                slot: len,
            });
        };
        let slot = self.parts.bodies.get_mut(body.index() as usize).ok_or(
            TopologyError::MissingReference {
                kind: EntityKind::Body,
                index: body.index(),
            },
        )?;
        let id = LumpId::new(new_slot);
        slot.lumps.push(id);
        self.parts.lumps.push(Lump {
            shells: Vec::new(),
            body,
        });
        Ok(id)
    }

    /// Adds a shell to a lump. Fails when the lump is missing, or when the
    /// shell arena is past the `u32` entity-id capacity.
    pub fn add_shell(&mut self, lump: LumpId, closed: bool) -> Result<ShellId, TopologyError> {
        let len = self.parts.shells.len();
        let Some(new_slot) = try_arena_slot(len) else {
            return Err(TopologyError::ArenaCapacityExceeded {
                kind: EntityKind::Shell,
                slot: len,
            });
        };
        let slot = self.parts.lumps.get_mut(lump.index() as usize).ok_or(
            TopologyError::MissingReference {
                kind: EntityKind::Lump,
                index: lump.index(),
            },
        )?;
        let id = ShellId::new(new_slot);
        slot.shells.push(id);
        self.parts.shells.push(Shell {
            faces: Vec::new(),
            wires: Vec::new(),
            lump,
            closed,
            void: false,
        });
        Ok(id)
    }

    /// Adds a face to a shell with the given surface. Fails when the shell is
    /// missing, or when the face arena is past the `u32` entity-id capacity.
    /// The face starts without loops ([`Topology::add_loop`] adds them),
    /// with the surface's own normal ([`Topology::set_face_reversed`] flips
    /// it), and single-sided in a closed shell, a sheet face in an open one
    /// ([`Topology::set_face_sides`] overrides it).
    pub fn add_face(
        &mut self,
        surface: cw_geom::Surface,
        shell: ShellId,
    ) -> Result<FaceId, TopologyError> {
        let len = self.parts.faces.len();
        let Some(new_slot) = try_arena_slot(len) else {
            return Err(TopologyError::ArenaCapacityExceeded {
                kind: EntityKind::Face,
                slot: len,
            });
        };
        let slot = self.parts.shells.get_mut(shell.index() as usize).ok_or(
            TopologyError::MissingReference {
                kind: EntityKind::Shell,
                index: shell.index(),
            },
        )?;
        let id = FaceId::new(new_slot);
        slot.faces.push(id);
        let sides = if slot.closed {
            FaceSides::Single
        } else {
            FaceSides::Sheet
        };
        self.parts.faces.push(Face {
            surface,
            shell,
            loops: Vec::new(),
            stored_loop_order: Vec::new(),
            stored_blend: None,
            reversed: false,
            sides,
        });
        Ok(id)
    }

    /// Sets whether a face's normal runs against its surface's normal.
    /// Fails when the face is missing.
    pub fn set_face_reversed(&mut self, face: FaceId, reversed: bool) -> Result<(), TopologyError> {
        self.face_mut(face)?.reversed = reversed;
        Ok(())
    }

    /// Sets which sides of a face hold material. Fails when the face is
    /// missing.
    pub fn set_face_sides(&mut self, face: FaceId, sides: FaceSides) -> Result<(), TopologyError> {
        self.face_mut(face)?.sides = sides;
        Ok(())
    }

    /// Sets the convexity class an edge stores
    /// ([`EdgeConvexity::Unknown`](crate::convexity::EdgeConvexity::Unknown)
    /// leaves it to be computed). Fails when the edge is missing.
    pub fn set_edge_convexity(
        &mut self,
        edge: EdgeId,
        class: crate::convexity::EdgeConvexity,
    ) -> Result<(), TopologyError> {
        let slot = usize::try_from(edge.index()).ok();
        let e = slot.and_then(|i| self.parts.edges.get_mut(i)).ok_or(
            TopologyError::MissingReference {
                kind: EntityKind::Edge,
                index: edge.index(),
            },
        )?;
        e.convexity = class;
        Ok(())
    }

    /// The face, mutably, or `MissingReference`.
    fn face_mut(&mut self, face: FaceId) -> Result<&mut Face, TopologyError> {
        self.parts
            .faces
            .get_mut(face.index() as usize)
            .ok_or(TopologyError::MissingReference {
                kind: EntityKind::Face,
                index: face.index(),
            })
    }

    /// Adds an empty loop to a face. Fails when the face is missing, or when
    /// the loop arena is past the `u32` entity-id capacity.
    pub fn add_loop(&mut self, face: FaceId) -> Result<LoopId, TopologyError> {
        let len = self.parts.loops.len();
        let Some(new_slot) = try_arena_slot(len) else {
            return Err(TopologyError::ArenaCapacityExceeded {
                kind: EntityKind::Loop,
                slot: len,
            });
        };
        let slot = self.parts.faces.get_mut(face.index() as usize).ok_or(
            TopologyError::MissingReference {
                kind: EntityKind::Face,
                index: face.index(),
            },
        )?;
        let id = LoopId::new(new_slot);
        slot.loops.push(id);
        slot.stored_loop_order.clear();
        self.parts.loops.push(Loop {
            face,
            coedges: Vec::new(),
        });
        Ok(id)
    }

    /// Adds an empty wire owned by a shell or by a body. Fails when the
    /// owner is missing, or when the wire arena is past the `u32` entity-id
    /// capacity.
    pub fn add_wire(&mut self, owner: WireOwner) -> Result<WireId, TopologyError> {
        let len = self.parts.wires.len();
        let Some(new_slot) = try_arena_slot(len) else {
            return Err(TopologyError::ArenaCapacityExceeded {
                kind: EntityKind::Wire,
                slot: len,
            });
        };
        let id = WireId::new(new_slot);
        match owner {
            WireOwner::Shell(shell) => self
                .parts
                .shells
                .get_mut(shell.index() as usize)
                .ok_or(TopologyError::MissingReference {
                    kind: EntityKind::Shell,
                    index: shell.index(),
                })?
                .wires
                .push(id),
            WireOwner::Body(body) => self
                .parts
                .bodies
                .get_mut(body.index() as usize)
                .ok_or(TopologyError::MissingReference {
                    kind: EntityKind::Body,
                    index: body.index(),
                })?
                .wires
                .push(id),
        }
        self.parts.wires.push(Wire {
            coedges: Vec::new(),
            owner,
        });
        Ok(id)
    }

    /// Adds a co-edge using an edge in a loop, and appends it to the loop's
    /// co-edge list and the edge's back-reference list. Fails when the edge
    /// or the loop is missing, or when the co-edge arena is past the `u32`
    /// entity-id capacity.
    pub fn add_coedge(
        &mut self,
        edge: EdgeId,
        in_loop: LoopId,
        forward: bool,
    ) -> Result<CoEdgeId, TopologyError> {
        self.push_coedge(edge, CoEdgeOwner::Loop(in_loop), forward)
    }

    /// Adds a co-edge using an edge in a wire, appended to the wire's chain
    /// and the edge's back-reference list. Fails when the edge or the wire
    /// is missing, or when the co-edge arena is past the `u32` entity-id
    /// capacity.
    pub fn add_wire_coedge(
        &mut self,
        edge: EdgeId,
        wire: WireId,
        forward: bool,
    ) -> Result<CoEdgeId, TopologyError> {
        self.push_coedge(edge, CoEdgeOwner::Wire(wire), forward)
    }

    /// Sets (or clears) a co-edge's curve in its face's parameter space.
    /// Fails when the co-edge is missing.
    pub fn set_coedge_pcurve(
        &mut self,
        coedge: CoEdgeId,
        pcurve: Option<cw_geom::Curve2D>,
    ) -> Result<(), TopologyError> {
        self.parts
            .coedges
            .get_mut(coedge.index() as usize)
            .ok_or(TopologyError::MissingReference {
                kind: EntityKind::CoEdge,
                index: coedge.index(),
            })?
            .pcurve = pcurve;
        Ok(())
    }

    /// Validates a co-edge's edge and owner, then appends it to the owner's
    /// list and to the edge's back-reference list.
    fn push_coedge(
        &mut self,
        edge: EdgeId,
        owner: CoEdgeOwner,
        forward: bool,
    ) -> Result<CoEdgeId, TopologyError> {
        if self.parts.edges.get(edge.index() as usize).is_none() {
            return Err(TopologyError::MissingReference {
                kind: EntityKind::Edge,
                index: edge.index(),
            });
        }
        let len = self.parts.coedges.len();
        let Some(new_slot) = try_arena_slot(len) else {
            return Err(TopologyError::ArenaCapacityExceeded {
                kind: EntityKind::CoEdge,
                slot: len,
            });
        };
        let id = CoEdgeId::new(new_slot);
        match owner {
            CoEdgeOwner::Loop(in_loop) => self
                .parts
                .loops
                .get_mut(in_loop.index() as usize)
                .ok_or(TopologyError::MissingReference {
                    kind: EntityKind::Loop,
                    index: in_loop.index(),
                })?
                .coedges
                .push(id),
            CoEdgeOwner::Wire(wire) => self
                .parts
                .wires
                .get_mut(wire.index() as usize)
                .ok_or(TopologyError::MissingReference {
                    kind: EntityKind::Wire,
                    index: wire.index(),
                })?
                .coedges
                .push(id),
        }
        self.parts.coedges.push(CoEdge {
            edge,
            owner,
            forward,
            pcurve: None,
            singular_side: None,
        });
        // The edge exists (validated above), so the cache must have a slot
        // for it. A bulk edit through `parts_mut` can have grown the edge
        // arena behind the cache's back; grow the cache to match instead of
        // silently dropping the incidence.
        while self.edge_coedges.len() < self.parts.edges.len() {
            self.edge_coedges.push(Vec::new());
        }
        // Sound: edge.index() < edges.len() <= edge_coedges.len().
        self.edge_coedges[edge.index() as usize].push(id);
        // The edge stores the first co-edge attached to it.
        let stored = &mut self.parts.edges[edge.index() as usize].coedge;
        if stored.is_none() {
            *stored = Some(id);
        }
        Ok(id)
    }

    /// Makes `edge` the one edge `vertex` stores, replacing any it stored.
    /// Fails when either is missing.
    pub fn set_vertex_edge(&mut self, vertex: VertexId, edge: EdgeId) -> Result<(), TopologyError> {
        self.edge(edge).ok_or(TopologyError::MissingReference {
            kind: EntityKind::Edge,
            index: edge.index(),
        })?;
        let v = self.parts.vertices.get_mut(vertex.index() as usize).ok_or(
            TopologyError::MissingReference {
                kind: EntityKind::Vertex,
                index: vertex.index(),
            },
        )?;
        v.edges = vec![edge];
        Ok(())
    }

    /// Adds `edge` to the edges `vertex` stores (one per fan of edges meeting
    /// there), unless it stores it already. Fails when either is missing.
    pub fn add_vertex_edge(&mut self, vertex: VertexId, edge: EdgeId) -> Result<(), TopologyError> {
        self.edge(edge).ok_or(TopologyError::MissingReference {
            kind: EntityKind::Edge,
            index: edge.index(),
        })?;
        let v = self.parts.vertices.get_mut(vertex.index() as usize).ok_or(
            TopologyError::MissingReference {
                kind: EntityKind::Vertex,
                index: vertex.index(),
            },
        )?;
        if !v.edges.contains(&edge) {
            v.edges.push(edge);
        }
        Ok(())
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

    /// The wire, or `None` when the id dangles.
    #[must_use]
    pub fn wire(&self, id: WireId) -> Option<&Wire> {
        self.parts.wires.get(id.index() as usize)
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

    /// The loops of a face, in insertion order (the order carries no role).
    #[must_use]
    pub fn face_loops(&self, id: FaceId) -> &[LoopId] {
        self.parts
            .faces
            .get(id.index() as usize)
            .map_or(&[], |f| f.loops.as_slice())
    }

    /// The faces of a shell, in insertion order.
    #[must_use]
    pub fn shell_faces(&self, id: ShellId) -> &[FaceId] {
        self.parts
            .shells
            .get(id.index() as usize)
            .map_or(&[], |s| s.faces.as_slice())
    }

    /// The faces using an edge (`BRepEdge.faces`): around the edge's
    /// co-edge ring, each loop co-edge's face, each face once (a seam's face
    /// is listed once); wire co-edges give none.
    #[must_use]
    pub fn edge_faces(&self, edge: EdgeId) -> Vec<FaceId> {
        let mut faces = Vec::new();
        for coedge in crate::traversal::coedge_ring(self, edge) {
            if let Some(face) = self
                .parts
                .coedges
                .get(coedge.index() as usize)
                .and_then(|c| c.in_loop())
                .and_then(|l| self.parts.loops.get(l.index() as usize))
                .map(|l| l.face)
                && !faces.contains(&face)
            {
                faces.push(face);
            }
        }
        faces
    }

    /// True when the topology is manifold: every edge is used by at most two
    /// co-edges (of loops or wires), and the co-edge ends at every vertex
    /// form one group ([`validity::vertex_fan_is_manifold`](crate::validity::vertex_fan_is_manifold)):
    /// faces meeting only at a vertex, or a wire edge ending at a face
    /// vertex, make it non-manifold.
    #[must_use]
    pub fn is_manifold(&self) -> bool {
        self.edge_coedges.iter().all(|list| list.len() <= 2) && {
            let mut fans = crate::validity::FanIndex::build(self);
            (0..self.parts().vertices.len()).all(|index| fans.groups_at(index) <= 1)
        }
    }

    /// True when the body is a solid (`BRepBody.isSolid`): it has a face, no
    /// wire anywhere (on the body or in a shell), none of its shells is a
    /// sheet ([`validity::shell_is_closed`](crate::validity::shell_is_closed)),
    /// and not every face is double-sided. When the first shell of the first
    /// lump has no face, the shells are not tested. Neither connectivity, an
    /// exterior shell, the shells' stored closed flags nor face orientation
    /// is required: an inside-out closed shell is a solid. A body without
    /// lumps is not a solid. Fails with `MissingOrEmptyBody` only when the
    /// body id does not resolve.
    pub fn is_solid(&self, body: BodyId) -> Result<bool, TopologyError> {
        let Some(part) = self.body(body) else {
            return Err(TopologyError::MissingOrEmptyBody {
                index: body.index(),
            });
        };
        let shells: Vec<ShellId> = part
            .lumps
            .iter()
            .filter_map(|&l| self.lump(l))
            .flat_map(|l| l.shells.iter().copied())
            .collect();
        let faces = self.body_faces(body);
        let has_wire = !part.wires.is_empty()
            || shells
                .iter()
                .any(|&s| self.shell(s).is_some_and(|sh| !sh.wires.is_empty()));
        if faces.is_empty() || has_wire {
            return Ok(false);
        }
        let first_shell_has_face = part
            .lumps
            .first()
            .and_then(|&l| self.lump(l))
            .and_then(|l| l.shells.first())
            .and_then(|&s| self.shell(s))
            .is_some_and(|s| !s.faces.is_empty());
        if first_shell_has_face
            && shells
                .iter()
                .any(|&s| !crate::validity::shell_is_closed(self, s.index() as usize))
        {
            return Ok(false);
        }
        Ok(!faces.iter().all(|&f| {
            self.face(f)
                .is_some_and(|face| face.sides.is_double_sided())
        }))
    }

    /// True when the lump is closed (`BRepLump.isClosed`): when its body is a
    /// solid; otherwise false when the body has a single lump, and true for
    /// one of several lumps unless one of its own shells is a sheet. Fails
    /// with `MissingReference` when the lump or its body does not resolve.
    pub fn lump_is_closed(&self, lump: LumpId) -> Result<bool, TopologyError> {
        let missing = |kind, index| TopologyError::MissingReference { kind, index };
        let part = self
            .lump(lump)
            .ok_or(missing(EntityKind::Lump, lump.index()))?;
        let body = self
            .body(part.body)
            .ok_or(missing(EntityKind::Body, part.body.index()))?;
        if self.is_solid(part.body)? {
            return Ok(true);
        }
        if body.lumps.len() == 1 {
            return Ok(false);
        }
        Ok(part
            .shells
            .iter()
            .all(|&s| crate::validity::shell_is_closed(self, s.index() as usize)))
    }

    /// True when the body is connected: it has exactly one lump. Fails with
    /// `MissingOrEmptyBody` when the body id does not resolve.
    pub fn is_connected(&self, body: BodyId) -> Result<bool, TopologyError> {
        self.body(body)
            .map(|b| b.lumps.len() == 1)
            .ok_or(TopologyError::MissingOrEmptyBody {
                index: body.index(),
            })
    }

    /// The faces of a body (lumps to shells to faces), in insertion order.
    ///
    /// Repeated lump or shell ids in malformed parts would emit the same
    /// faces many times (cubic output on adversarial input); the first
    /// occurrence of each is kept. A lump, shell or face counts only when it
    /// reciprocally belongs to its parent (the lump names this body, the
    /// shell names this lump, the face names this shell), so a borrowed
    /// entity cannot contribute faces; and a face must resolve — dangling
    /// face ids stored in a shell are not emitted.
    #[must_use]
    pub fn body_faces(&self, body: BodyId) -> Vec<FaceId> {
        let mut faces = Vec::new();
        if let Some(part) = self.body(body) {
            let mut seen_lumps = HashSet::new();
            let mut seen_shells = HashSet::new();
            for &lump in &part.lumps {
                if !seen_lumps.insert(lump) {
                    continue;
                }
                if let Some(entry) = self.lump(lump) {
                    if entry.body != body {
                        continue; // borrowed lump: owned by another body
                    }
                    for &shell in &entry.shells {
                        if !seen_shells.insert(shell) {
                            continue;
                        }
                        if let Some(owner) = self.shell(shell) {
                            if owner.lump != lump {
                                continue; // borrowed shell: owned by another lump
                            }
                            for &face in &owner.faces {
                                // The face must resolve and name this
                                // shell back to count towards the body.
                                if self.face(face).is_some_and(|f| f.shell == shell) {
                                    faces.push(face);
                                }
                            }
                        }
                    }
                }
            }
        }
        faces
    }
}

/// The `u32` slot of a collection index for an entity id. Ids are `u32`
/// indices into the arena collections, so an index past `u32::MAX` cannot be
/// represented: the truncating cast would silently map it onto an existing
/// entity (2³² onto 0). Reject it before any entity or adjacency list
/// changes.
fn arena_slot(slot: usize) -> u32 {
    u32::try_from(slot).unwrap_or_else(|_| {
        panic!(
            "collection index {slot} does not fit a u32 entity id (max {})",
            u32::MAX
        )
    })
}

/// The `u32` slot of a collection index, or `None` when the index does not
/// fit a `u32` entity id. Fallible entry points use this to report
/// [`TopologyError::ArenaCapacityExceeded`] instead of rejecting the slot
/// with a panic through [`arena_slot`].
fn try_arena_slot(slot: usize) -> Option<u32> {
    u32::try_from(slot).ok()
}

/// Whether a collection of this length can hold every one of its slots
/// (`0..len - 1`) as a `u32` entity id: the largest slot `len - 1` must fit
/// `u32`, so the capacity is `u32::MAX + 1` entries.
fn arena_fits(len: usize) -> bool {
    len == 0 || u32::try_from(len - 1).is_ok()
}

#[cfg(test)]
mod tests {
    use super::{arena_fits, arena_slot, try_arena_slot};

    #[test]
    fn oversized_slots_are_rejected_instead_of_wrapping() {
        // The last representable slot converts; the first one past it is
        // rejected instead of wrapping onto entity zero.
        assert_eq!(arena_slot(u32::MAX as usize), u32::MAX);
        assert!(std::panic::catch_unwind(|| arena_slot(u32::MAX as usize + 1)).is_err());
    }

    #[test]
    fn capacity_helpers_bound_the_arena_at_the_u32_limit() {
        // Slot boundary: u32::MAX fits, the next slot does not.
        assert_eq!(try_arena_slot(u32::MAX as usize), Some(u32::MAX));
        assert_eq!(try_arena_slot(u32::MAX as usize + 1), None);
        // Arena-length boundary: u32::MAX + 1 entries (slots 0..=u32::MAX)
        // all fit a u32 id; one entry more does not.
        assert!(arena_fits(0));
        assert!(arena_fits(u32::MAX as usize + 1));
        assert!(!arena_fits(u32::MAX as usize + 2));
    }
}
