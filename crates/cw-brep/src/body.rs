//! The temporary body: the result of [`BRepBodyDefinition::create_body`](crate::builder::BRepBodyDefinition::create_body)
//! and the input of the [`TemporaryBRepManager`](crate::manager::TemporaryBRepManager) operations.
//!
//! A body owns one [`Topology`] (whose single body slot holds the body itself) plus the
//! transient flags the manager's entry conditions read: `isTransient` (checked by `transform`)
//! and `isTemporary` (checked by `booleanOperation`). Bodies built here are always both.
//!
//! The assembly-context transform is the occurrence transform `booleanOperation` applies to
//! the tool copy; it is the identity unless set.
//!
//! Face handles: a [`FaceId`] handed out by [`BRepBody::faces`] stays valid as long as its
//! face exists. `deleteFaces` removes faces without disturbing the handles of the faces that
//! survive — a held handle keeps naming the same face — while the handles of the deleted
//! faces stop resolving. Operations that rebuild the whole topology (a boolean) start a new
//! handle space.

mod drill;
mod merge;

use cw_math::{BoundingBox3, Matrix4};
use cw_topology::{
    BodyId, CoEdgeId, CoEdgeOwner, EdgeId, FaceId, FaceSides, LoopId, LumpId, ShellId, Topology,
    TopologyError, VertexId,
};

/// A temporary B-Rep body (§8): topology, transient flags and assembly-context transform.
#[derive(Clone, Debug, PartialEq)]
pub struct BRepBody {
    topo: Topology,
    body: BodyId,
    is_transient: bool,
    is_temporary: bool,
    assembly_transform: Matrix4,
    extent: BoundingBox3,
    /// Handle → topology slot of every face handle issued before a deletion; `None`
    /// while the handles are the topology slots themselves.
    face_slots: Option<Vec<Option<FaceId>>>,
    /// The topology slots of the faces marked double-sided (a sheet both of whose sides
    /// are material boundaries).
    double_sided: Vec<FaceId>,
    /// The topology slots of the faces whose normal is opposite their surface's normal
    /// (`isParamReversed`).
    param_reversed: Vec<FaceId>,
}

impl BRepBody {
    /// An empty body: one empty topology slot, no lumps, identity transform, transient and
    /// temporary.
    #[must_use]
    pub fn new_empty() -> Self {
        let mut topo = Topology::new();
        let body = topo.add_body();
        Self {
            topo,
            body,
            is_transient: true,
            is_temporary: true,
            assembly_transform: Matrix4::IDENTITY,
            extent: BoundingBox3::EMPTY,
            face_slots: None,
            double_sided: Vec::new(),
            param_reversed: Vec::new(),
        }
    }

    /// Builds a body from a topology whose slot 0 is the body, with the given extent hint.
    pub(crate) fn from_topology(topo: Topology, extent: BoundingBox3) -> Self {
        Self {
            topo,
            body: BodyId::new(0),
            is_transient: true,
            is_temporary: true,
            assembly_transform: Matrix4::IDENTITY,
            extent,
            face_slots: None,
            double_sided: Vec::new(),
            param_reversed: Vec::new(),
        }
    }

    /// A temporary body over a built topology whose slot 0 is the body: each
    /// face marked reversed in the topology runs opposite its surface's
    /// normal (`isParamReversed`), each sheet face is double-sided, and the
    /// extent is the exact extent of the geometry.
    #[must_use]
    pub fn from_built_topology(topo: Topology) -> Self {
        let mut body = Self::from_topology(topo, BoundingBox3::EMPTY);
        for (slot, face) in body.topo.parts().faces.iter().enumerate() {
            let slot = FaceId::new(slot as u32);
            if face.reversed {
                body.param_reversed.push(slot);
            }
            if face.sides == FaceSides::Sheet {
                body.double_sided.push(slot);
            }
        }
        body.extent = crate::extent::body_extent(&body);
        body
    }

    /// The body over `topo`, an edit of this body's topology that kept every
    /// face in its slot and appended any new face: the existing faces keep
    /// their handles, each new face takes the next unused handle, and the
    /// reversed and double-sided marks are read from the topology as
    /// [`BRepBody::from_built_topology`] does.
    #[must_use]
    pub fn with_edited_topology(&self, topo: Topology) -> Self {
        let kept = self.topo.parts().faces.len();
        let mut body = Self::from_built_topology(topo);
        if let Some(slots) = &self.face_slots {
            let mut slots = slots.clone();
            for slot in kept..body.topo.parts().faces.len() {
                slots.push(Some(FaceId::new(slot as u32)));
            }
            body.face_slots = Some(slots);
        }
        body.is_transient = self.is_transient;
        body.is_temporary = self.is_temporary;
        body.assembly_transform = self.assembly_transform;
        body
    }

    /// Replaces the whole topology (an operation that rebuilds the body): the face
    /// handles start over from the new topology's slots and the double-sided marks are
    /// dropped.
    pub(crate) fn replace_topology(&mut self, topo: Topology) {
        self.topo = topo;
        self.face_slots = None;
        self.double_sided.clear();
        self.param_reversed.clear();
    }

    /// The topology slot a face handle names, or `None` when the handle does not
    /// resolve (never issued, or its face was deleted).
    #[must_use]
    pub fn face_slot(&self, handle: FaceId) -> Option<FaceId> {
        let slot = match &self.face_slots {
            None => handle,
            Some(slots) => slots.get(handle.index() as usize).copied().flatten()?,
        };
        self.topo.face(slot).map(|_| slot)
    }

    /// The handle of the face in topology slot `slot`.
    pub(crate) fn handle_of(&self, slot: FaceId) -> Option<FaceId> {
        match &self.face_slots {
            None => Some(slot),
            Some(slots) => slots
                .iter()
                .position(|s| *s == Some(slot))
                .map(|h| FaceId::new(h as u32)),
        }
    }

    /// Marks the face in topology slot `slot` double-sided.
    pub(crate) fn mark_double_sided(&mut self, slot: FaceId) {
        if !self.double_sided.contains(&slot) {
            self.double_sided.push(slot);
        }
        // The topology's checker reads the face's sides: a free sheet face.
        let _ = self.topo.set_face_sides(slot, FaceSides::Sheet);
    }

    /// Marks the face in topology slot `slot` as running opposite its surface's normal.
    pub(crate) fn mark_param_reversed(&mut self, slot: FaceId) {
        if !self.param_reversed.contains(&slot) {
            self.param_reversed.push(slot);
        }
        // The topology's checker reads the face's own sense.
        let _ = self.topo.set_face_reversed(slot, true);
    }

    /// Turns a face over (handle): its normal runs the other way, so its
    /// `isParamReversed` flag flips and each of its loops runs the other way
    /// round. The surface is unchanged. Returns whether the handle resolved.
    pub fn reverse_face_sense(&mut self, face: FaceId) -> bool {
        let Some(slot) = self.face_slot(face) else {
            return false;
        };
        let reversed = self.param_reversed.contains(&slot);
        if reversed {
            self.param_reversed.retain(|s| *s != slot);
        } else {
            self.param_reversed.push(slot);
        }
        let _ = self.topo.set_face_reversed(slot, !reversed);
        let loops = self.topo.face_loops(slot).to_vec();
        for l in loops {
            cw_topology::repair::reverse_loop(&mut self.topo, l);
        }
        let parts = self.topo.parts().clone();
        self.topo = Topology::from_parts(parts);
        true
    }

    /// True when the face in topology slot `slot` runs opposite its surface's normal.
    pub(crate) fn slot_is_param_reversed(&self, slot: FaceId) -> bool {
        self.param_reversed.contains(&slot)
    }

    /// True when the face's normal is opposite its surface's normal (`isParamReversed`).
    #[must_use]
    pub fn is_param_reversed(&self, face: FaceId) -> bool {
        self.face_slot(face)
            .is_some_and(|slot| self.param_reversed.contains(&slot))
    }

    /// True when the face in topology slot `slot` is double-sided.
    pub(crate) fn slot_is_double_sided(&self, slot: FaceId) -> bool {
        self.double_sided.contains(&slot)
    }

    /// True when the face is double-sided: a sheet face both of whose sides bound
    /// material (`createFaceFromPlanarWires` results and the zero-height box).
    #[must_use]
    pub fn is_double_sided(&self, face: FaceId) -> bool {
        self.face_slot(face)
            .is_some_and(|slot| self.double_sided.contains(&slot))
    }

    /// The topology (read-only).
    #[must_use]
    pub fn topology(&self) -> &Topology {
        &self.topo
    }

    /// The topology (mutable).
    pub fn topology_mut(&mut self) -> &mut Topology {
        &mut self.topo
    }

    /// The body slot id (always 0).
    #[must_use]
    pub fn body_id(&self) -> BodyId {
        self.body
    }

    /// True for a body `transform` accepts (the `isTransient` flag).
    #[must_use]
    pub fn is_transient(&self) -> bool {
        self.is_transient
    }

    /// Sets the `isTransient` flag.
    pub fn set_is_transient(&mut self, value: bool) {
        self.is_transient = value;
    }

    /// True for a body `booleanOperation` accepts (the `isTemporary` flag).
    #[must_use]
    pub fn is_temporary(&self) -> bool {
        self.is_temporary
    }

    /// Sets the `isTemporary` flag.
    pub fn set_is_temporary(&mut self, value: bool) {
        self.is_temporary = value;
    }

    /// The assembly-context transform (the occurrence transform of the body).
    #[must_use]
    pub fn assembly_transform(&self) -> Matrix4 {
        self.assembly_transform
    }

    /// Sets the assembly-context transform.
    pub fn set_assembly_transform(&mut self, value: Matrix4) {
        self.assembly_transform = value;
    }

    /// The bounding box of the body (cm): the exact extent of its geometry.
    #[must_use]
    pub fn bounding_box(&self) -> BoundingBox3 {
        self.extent
    }

    /// Sets the bounding box (used by the construction paths that know the exact extent).
    pub fn set_bounding_box(&mut self, value: BoundingBox3) {
        self.extent = value;
    }

    /// The face handles of the body, in kernel order.
    #[must_use]
    pub fn faces(&self) -> Vec<FaceId> {
        self.topo
            .parts()
            .shells
            .iter()
            .flat_map(|shell| shell.faces.iter())
            .filter_map(|&slot| self.handle_of(slot))
            .collect()
    }

    /// The face a handle names, or `None` when the handle dangles (never issued, or
    /// its face was deleted).
    #[must_use]
    pub fn face(&self, id: FaceId) -> Option<&cw_topology::Face> {
        self.topo.face(self.face_slot(id)?)
    }

    /// The edges of the body, in creation order.
    #[must_use]
    pub fn edges(&self) -> Vec<EdgeId> {
        (0..self.topo.parts().edges.len())
            .map(|i| EdgeId::new(i as u32))
            .collect()
    }

    /// The edge, or `None` when the id dangles.
    #[must_use]
    pub fn edge(&self, id: EdgeId) -> Option<&cw_topology::Edge> {
        self.topo.edge(id)
    }

    /// The loops of the body, in creation order.
    #[must_use]
    pub fn loops(&self) -> Vec<LoopId> {
        (0..self.topo.parts().loops.len())
            .map(|i| LoopId::new(i as u32))
            .collect()
    }

    /// The loop, or `None` when the id dangles.
    #[must_use]
    pub fn loop_(&self, id: LoopId) -> Option<&cw_topology::Loop> {
        self.topo.loop_(id)
    }

    /// The shells of the body, in kernel order.
    #[must_use]
    pub fn shells(&self) -> Vec<ShellId> {
        (0..self.topo.parts().shells.len())
            .map(|i| ShellId::new(i as u32))
            .collect()
    }

    /// The shell, or `None` when the id dangles.
    #[must_use]
    pub fn shell(&self, id: ShellId) -> Option<&cw_topology::Shell> {
        self.topo.shell(id)
    }

    /// The vertices of the body, in creation order.
    #[must_use]
    pub fn vertices(&self) -> Vec<VertexId> {
        (0..self.topo.parts().vertices.len())
            .map(|i| VertexId::new(i as u32))
            .collect()
    }

    /// The vertex, or `None` when the id dangles.
    #[must_use]
    pub fn vertex(&self, id: VertexId) -> Option<&cw_topology::Vertex> {
        self.topo.vertex(id)
    }

    /// The co-edges of the body, in creation order.
    #[must_use]
    pub fn coedges(&self) -> Vec<CoEdgeId> {
        (0..self.topo.parts().coedges.len())
            .map(|i| CoEdgeId::new(i as u32))
            .collect()
    }

    /// The validity problems of the body (the same check the builder's outcome list uses).
    #[must_use]
    pub fn validate(&self) -> Vec<TopologyError> {
        cw_topology::validity::check(&self.topo)
    }

    /// Removes the listed faces without healing (§8 `deleteFaces`): the faces, their loops
    /// and their co-edges go; the edges and vertices survive as free entities. The shells
    /// and lumps survive too (emptied where their faces went, and open where a shell lost
    /// a face) — nothing is healed. The
    /// handles of the surviving faces keep naming the same faces, the handles of the
    /// removed faces stop resolving, and edge and vertex ids are unchanged. Handles that
    /// do not resolve are ignored. Returns the new topology.
    pub fn remove_faces(&mut self, handles: &[FaceId]) -> Topology {
        self.remove_boundaries(handles, &[])
    }

    /// Fill selected inner loops whose edges belong only to the sheet.
    /// Face handles survive. Loop, edge and vertex indices may change.
    #[must_use]
    pub fn fill_free_loops(mut self, loops: &[LoopId]) -> Self {
        let holes: Vec<_> = loops
            .iter()
            .copied()
            .filter(|l| {
                cw_topology::loops::loop_type(&self.topo, *l) == cw_topology::loops::LoopType::Hole
                    && self
                        .topo
                        .loop_edges(*l)
                        .iter()
                        .all(|e| self.topo.edge_coedges(*e).len() == 1)
            })
            .collect();
        if holes.is_empty() {
            return self;
        }
        self.remove_boundaries(&[], &holes);
        crate::heal::compact(self)
    }

    fn remove_boundaries(&mut self, handles: &[FaceId], holes: &[LoopId]) -> Topology {
        use cw_topology::TopologyParts;
        let faces: Vec<FaceId> = handles.iter().filter_map(|h| self.face_slot(*h)).collect();
        let issued: Vec<Option<FaceId>> = match &self.face_slots {
            Some(slots) => slots.clone(),
            None => (0..self.topo.parts().faces.len())
                .map(|i| Some(FaceId::new(i as u32)))
                .collect(),
        };
        let old = self.topo.parts();
        // Vertices and edges survive untouched.
        let mut parts = TopologyParts {
            vertices: old.vertices.clone(),
            edges: old.edges.clone(),
            ..Default::default()
        };
        // Faces: keep the survivors, renumber.
        let mut face_map = vec![u32::MAX; old.faces.len()];
        for (index, face) in old.faces.iter().enumerate() {
            if faces.iter().any(|f| f.index() as usize == index) {
                continue;
            }
            face_map[index] = parts.faces.len() as u32;
            parts.faces.push(face.clone());
        }
        // Loops and co-edges of kept faces.
        let mut loop_map = vec![u32::MAX; old.loops.len()];
        for (index, loop_) in old.loops.iter().enumerate() {
            if holes.contains(&LoopId::new(index as u32)) {
                continue;
            }
            let new_face = face_map
                .get(loop_.face.index() as usize)
                .copied()
                .filter(|m| *m != u32::MAX);
            let Some(new_face) = new_face else { continue };
            loop_map[index] = parts.loops.len() as u32;
            let mut kept = loop_.clone();
            kept.face = FaceId::new(new_face);
            parts.loops.push(kept);
        }
        // Wires survive untouched apart from their renumbered co-edges.
        let mut coedge_map = vec![u32::MAX; old.coedges.len()];
        for (index, coedge) in old.coedges.iter().enumerate() {
            let owner = match coedge.owner {
                CoEdgeOwner::Loop(l) => {
                    let new_loop = loop_map
                        .get(l.index() as usize)
                        .copied()
                        .filter(|m| *m != u32::MAX);
                    let Some(new_loop) = new_loop else { continue };
                    CoEdgeOwner::Loop(LoopId::new(new_loop))
                }
                CoEdgeOwner::Wire(w) => CoEdgeOwner::Wire(w),
            };
            coedge_map[index] = parts.coedges.len() as u32;
            let mut kept = coedge.clone();
            kept.owner = owner;
            parts.coedges.push(kept);
        }
        // The kept loops name their co-edges by the new numbering, and every edge's
        // stored first co-edge follows it (or is cleared when its co-edge went).
        let remap_coedge = |c: CoEdgeId| -> Option<CoEdgeId> {
            let m = coedge_map.get(c.index() as usize).copied()?;
            (m != u32::MAX).then(|| CoEdgeId::new(m))
        };
        for face in &mut parts.faces {
            if face.loops.iter().any(|id| holes.contains(id)) {
                face.stored_loop_order.clear();
            }
            face.loops = face
                .loops
                .iter()
                .filter_map(|l| {
                    let m = loop_map.get(l.index() as usize).copied()?;
                    (m != u32::MAX).then(|| LoopId::new(m))
                })
                .collect();
        }
        for loop_ in &mut parts.loops {
            loop_.coedges = loop_
                .coedges
                .iter()
                .filter_map(|c| remap_coedge(*c))
                .collect();
        }
        for edge in &mut parts.edges {
            edge.coedge = edge.coedge.and_then(remap_coedge);
        }
        parts.wires = old
            .wires
            .iter()
            .map(|wire| {
                let mut kept = wire.clone();
                kept.coedges = wire
                    .coedges
                    .iter()
                    .filter_map(|c| {
                        let m = coedge_map.get(c.index() as usize).copied()?;
                        (m != u32::MAX).then(|| CoEdgeId::new(m))
                    })
                    .collect();
                kept
            })
            .collect();
        // Shells: keep every shell (even emptied — the body opens up where faces went),
        // filtering the dead faces out of each.
        let mut shell_map = vec![u32::MAX; old.shells.len()];
        for (index, shell) in old.shells.iter().enumerate() {
            shell_map[index] = parts.shells.len() as u32;
            let mut kept = shell.clone();
            kept.faces = shell
                .faces
                .iter()
                .filter_map(|f| {
                    let m = face_map.get(f.index() as usize).copied()?;
                    (m != u32::MAX).then(|| FaceId::new(m))
                })
                .collect();
            // A shell that lost a face is open (the reference's body is no
            // longer solid after deleteFaces).
            kept.closed = shell.closed && kept.faces.len() == shell.faces.len();
            parts.shells.push(kept);
        }
        // Lumps and bodies: kept, filtering the dead children out.
        let mut lump_map = vec![u32::MAX; old.lumps.len()];
        for (index, lump) in old.lumps.iter().enumerate() {
            lump_map[index] = parts.lumps.len() as u32;
            let mut kept = lump.clone();
            kept.shells = lump
                .shells
                .iter()
                .filter_map(|s| {
                    let m = shell_map.get(s.index() as usize).copied()?;
                    (m != u32::MAX).then(|| ShellId::new(m))
                })
                .collect();
            parts.lumps.push(kept);
        }
        for body in &old.bodies {
            let mut kept = body.clone();
            kept.lumps = body
                .lumps
                .iter()
                .filter_map(|l| {
                    let m = lump_map.get(l.index() as usize).copied()?;
                    (m != u32::MAX).then(|| LumpId::new(m))
                })
                .collect();
            parts.bodies.push(kept);
        }
        let topo = Topology::from_parts(parts);
        self.topo = topo.clone();
        // Every issued handle follows its face to the new slot; a removed face's handle
        // stops resolving.
        let remap = |slot: FaceId| -> Option<FaceId> {
            let m = face_map.get(slot.index() as usize).copied()?;
            (m != u32::MAX).then(|| FaceId::new(m))
        };
        self.face_slots = Some(issued.into_iter().map(|s| s.and_then(remap)).collect());
        self.double_sided = self.double_sided.iter().filter_map(|s| remap(*s)).collect();
        self.param_reversed = self
            .param_reversed
            .iter()
            .filter_map(|s| remap(*s))
            .collect();
        topo
    }
}

/// A reference to one of the four entity kinds `TemporaryBRepManager::copy` accepts (§8).
#[derive(Debug)]
pub enum BRepEntity<'a> {
    /// A whole body.
    Body(&'a BRepBody),
    /// One face of a body.
    Face(&'a BRepBody, FaceId),
    /// One loop of a body.
    Loop(&'a BRepBody, LoopId),
    /// One edge of a body.
    Edge(&'a BRepBody, EdgeId),
}

/// The boolean operation kind (`BooleanTypes`, §4.9: 0 Difference, 1 Intersection, 2 Union).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BooleanType {
    /// `subtract(target, toolCopy)` (`DifferenceBooleanType`, raw 0).
    Difference,
    /// `intersect(toolCopy, target)` — the operand order the implementation swaps to (§8)
    /// (`IntersectionBooleanType`, raw 1).
    Intersection,
    /// `Union(target, toolCopy)` (`UnionBooleanType`, raw 2).
    Union,
}

impl BooleanType {
    /// The raw `fusion::BooleanTypes` value (§4.9), or `None` for an unknown value — the
    /// entry condition `booleanOperation` rejects with a validation failure for
    /// `booleanType`.
    #[must_use]
    pub fn from_raw(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::Difference),
            1 => Some(Self::Intersection),
            2 => Some(Self::Union),
            _ => None,
        }
    }

    /// The raw `fusion::BooleanTypes` value (§4.9).
    #[must_use]
    pub fn to_raw(self) -> i32 {
        match self {
            Self::Difference => 0,
            Self::Intersection => 1,
            Self::Union => 2,
        }
    }
}

/// A face together with the body that owns it (`deleteFaces` compares owners).
#[derive(Clone, Copy, Debug)]
pub struct FaceRef<'a> {
    /// The owning body.
    pub body: &'a BRepBody,
    /// The face id within that body.
    pub id: FaceId,
}
