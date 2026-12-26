//! The manager (§6.1) and the editing inputs (§6.3-§6.7).
//!
//! `Manager` is the preview manager behind `Component.tSplineManager` and
//! `FormFeature.tSplineManager`. The caller passes the owner kind
//! ([`ManagerOwner`]); direct-modeling designs support every method, parametric
//! Component managers support only the non-mutating methods (§6 rules), so each
//! mutator first applies the owner gate before looking at its input: a
//! Component-owned manager in a parametric design fails with code 3 before any
//! input check (the caller sees `false`/`null`/empty).
//!
//! Entity arguments are [`Entity`] handles: a body (by serial) or a cage face,
//! edge, vertex or grip (by its cage-scoped id), optionally seen through an
//! occurrence (§2 proxies). A cage id resolves only on the body whose cage
//! issued it; an id of a cage the manager does not hold is "outside the
//! parent" (code 3) and an id whose slot no longer holds a live entity is a
//! deleted entity (code 4). Every mutator validates its whole input
//! before it changes anything and runs as one undoable transaction: a failure
//! part-way restores every body it touched.

use std::collections::HashMap;

use cw_math::tolerance::kernel;
use cw_math::{Matrix4, Point3, Tolerance, Vector3};

use crate::body::{is_finite_affine, is_valid_unscaled_transform, next_transaction};
use crate::cage::{CageEdgeId, CageFaceId, CageGripId, CageVertexId};
use crate::creation::TsplineBodies;
use crate::design::{BodiesOwner, OccurrenceId};
use crate::enums::{DisplayMode, FormEdgeInsertionSide, FormInsertionMode, RelationshipType};
use crate::error::TsplineError;
use crate::ops::{self, PointLocation, SnapTarget, SubdividePlan};
use crate::relations::{self, Kind};
use crate::{TsplineBody, ops::Inserted};

/// The owner a manager was taken from (§6.1 `parent`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ManagerOwner {
    /// `Component.tSplineManager`: direct-modeling designs support every
    /// method; parametric designs only the non-mutating ones.
    Component,
    /// `FormFeature.tSplineManager`: always full-featured.
    FormFeature,
}

/// The five mutators of §6.1, in their settled order.
pub const MUTATOR_NAMES: [&str; 5] = [
    "insertEdge",
    "addFace",
    "insertPoint",
    "editForm",
    "subdivide",
];

/// What an entity handle refers to.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum EntityTarget {
    /// A whole body, by its process-wide serial (§6.3 `TSplineBody`).
    Body(usize),
    /// A cage face (§4.2).
    Face(CageFaceId),
    /// A cage edge (§4.3).
    Edge(CageEdgeId),
    /// A cage vertex (§4.4).
    Vertex(CageVertexId),
    /// A cage grip (§4.5).
    Grip(CageGripId),
    /// A null entity.
    Null,
}

/// An entity handle (§2): a target, optionally seen through an occurrence
/// (an assembly-context proxy).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct Entity {
    /// The entity the handle refers to.
    pub target: EntityTarget,
    /// The occurrence the entity is seen through, if it is a proxy.
    pub occurrence: Option<OccurrenceId>,
}

impl Entity {
    /// The null entity.
    pub const NULL: Self = Self {
        target: EntityTarget::Null,
        occurrence: None,
    };

    /// A body handle.
    #[must_use]
    pub const fn body(serial: usize) -> Self {
        Self {
            target: EntityTarget::Body(serial),
            occurrence: None,
        }
    }

    /// A face handle.
    #[must_use]
    pub const fn face(id: CageFaceId) -> Self {
        Self {
            target: EntityTarget::Face(id),
            occurrence: None,
        }
    }

    /// An edge handle.
    #[must_use]
    pub const fn edge(id: CageEdgeId) -> Self {
        Self {
            target: EntityTarget::Edge(id),
            occurrence: None,
        }
    }

    /// A vertex handle.
    #[must_use]
    pub const fn vertex(id: CageVertexId) -> Self {
        Self {
            target: EntityTarget::Vertex(id),
            occurrence: None,
        }
    }

    /// A grip handle.
    #[must_use]
    pub const fn grip(id: CageGripId) -> Self {
        Self {
            target: EntityTarget::Grip(id),
            occurrence: None,
        }
    }

    /// The same entity seen through an occurrence
    /// (`createForAssemblyContext`, §2).
    #[must_use]
    pub const fn in_occurrence(self, occurrence: OccurrenceId) -> Self {
        Self {
            target: self.target,
            occurrence: Some(occurrence),
        }
    }

    /// The same entity in its native context (`nativeObject`, §2).
    #[must_use]
    pub const fn native(self) -> Self {
        Self {
            target: self.target,
            occurrence: None,
        }
    }
}

/// Where an entity handle resolves among the manager's bodies.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Located {
    /// On the body at this index of the manager.
    Body(usize),
    /// The id's cage belongs to no body of the manager (code 3).
    Outside,
    /// The id's cage is held, but the slot holds no live entity (code 4).
    Stale,
    /// The null entity.
    Null,
}

fn deleted_element() -> TsplineError {
    TsplineError::deleted("the cage element no longer exists")
}

fn outside() -> TsplineError {
    TsplineError::validation_message("an entity outside the manager's parent")
}

fn two_bodies() -> TsplineError {
    TsplineError::validation_message("entities from two different bodies")
}

/// The failure a refused mutator call reports (§6): code 3.
fn refused() -> TsplineError {
    TsplineError::validation_message(
        "the manager belongs to a Component of a parametric design; the method must be called on FormFeature.tSplineManager",
    )
}

/// The bodies of a manager's parent: borrowed one by one, or the whole
/// creation collection, through which a mutator can also add and remove
/// bodies (`addFace`).
#[derive(Debug)]
enum ParentBodies<'a> {
    Borrowed(Vec<&'a mut TsplineBody>),
    Collection(&'a mut TsplineBodies),
}

impl ParentBodies<'_> {
    fn iter(&self) -> Box<dyn Iterator<Item = &TsplineBody> + '_> {
        match self {
            Self::Borrowed(bodies) => Box::new(bodies.iter().map(|b| &**b)),
            Self::Collection(collection) => Box::new(collection.bodies().iter()),
        }
    }

    /// The collection, when the manager was taken from one.
    fn collection(&mut self) -> Option<&mut TsplineBodies> {
        match self {
            Self::Borrowed(_) => None,
            Self::Collection(collection) => Some(collection),
        }
    }
}

impl std::ops::Index<usize> for ParentBodies<'_> {
    type Output = TsplineBody;

    fn index(&self, index: usize) -> &TsplineBody {
        match self {
            Self::Borrowed(bodies) => bodies[index],
            Self::Collection(collection) => &collection.bodies()[index],
        }
    }
}

impl std::ops::IndexMut<usize> for ParentBodies<'_> {
    fn index_mut(&mut self, index: usize) -> &mut TsplineBody {
        match self {
            Self::Borrowed(bodies) => bodies[index],
            Self::Collection(collection) => &mut collection.bodies_mut()[index],
        }
    }
}

/// The T-Spline manager of a body's owner (§6.1).
#[derive(Debug)]
pub struct Manager<'a> {
    owner: ManagerOwner,
    /// Whether the design is direct-modeling (the Component gate §6).
    direct_modeling: bool,
    /// The bodies of the manager's parent.
    bodies: ParentBodies<'a>,
    /// The geometry the object-snap options snap to (§6.3), in search order
    /// by kind.
    snap_targets: Vec<&'a dyn SnapTarget>,
}

impl<'a> Manager<'a> {
    /// A manager over the given bodies with the given owner.
    pub fn new(
        owner: ManagerOwner,
        direct_modeling: bool,
        bodies: Vec<&'a mut TsplineBody>,
    ) -> Self {
        Self {
            owner,
            direct_modeling,
            bodies: ParentBodies::Borrowed(bodies),
            snap_targets: Vec::new(),
        }
    }

    /// The manager over a whole creation collection: a mutator can then also
    /// add bodies to it and remove bodies from it.
    pub(crate) fn over_collection(
        owner: ManagerOwner,
        direct_modeling: bool,
        collection: &'a mut TsplineBodies,
    ) -> Self {
        Self {
            owner,
            direct_modeling,
            bodies: ParentBodies::Collection(collection),
            snap_targets: Vec::new(),
        }
    }

    /// The manager with the snap targets of its root component: the visible
    /// B-Rep bodies, mesh bodies and sketch curves (§6.3).
    #[must_use]
    pub fn with_snap_targets(mut self, targets: Vec<&'a dyn SnapTarget>) -> Self {
        self.snap_targets = targets;
        self
    }

    /// The owner the manager came from (§6.1 `parent`).
    #[must_use]
    pub const fn owner(&self) -> ManagerOwner {
        self.owner
    }

    /// The bodies of the manager's parent.
    pub fn bodies(&self) -> impl Iterator<Item = &TsplineBody> + '_ {
        self.bodies.iter()
    }

    fn mutators_allowed(&self) -> bool {
        match self.owner {
            ManagerOwner::FormFeature => true,
            ManagerOwner::Component => self.direct_modeling,
        }
    }

    // ------------------------------------------------------------------
    // Resolution
    // ------------------------------------------------------------------

    fn index_of_cage(&self, uid: u64) -> Option<usize> {
        self.bodies.iter().position(|b| b.cage().uid() == uid)
    }

    fn locate(&self, entity: &Entity) -> Located {
        let uid = match entity.target {
            EntityTarget::Null => return Located::Null,
            EntityTarget::Body(serial) => {
                return self
                    .bodies
                    .iter()
                    .position(|b| b.serial() == serial)
                    .map_or(Located::Outside, Located::Body);
            }
            EntityTarget::Face(id) => id.cage_uid(),
            EntityTarget::Edge(id) => id.cage_uid(),
            EntityTarget::Vertex(id) => id.cage_uid(),
            EntityTarget::Grip(id) => id.cage_uid(),
        };
        let Some(index) = self.index_of_cage(uid) else {
            return Located::Outside;
        };
        let cage = self.bodies[index].cage();
        let live = match entity.target {
            EntityTarget::Face(id) => cage.face(id).is_some(),
            EntityTarget::Edge(id) => cage.edge(id).is_some(),
            EntityTarget::Vertex(id) => cage.vertex(id).is_some(),
            EntityTarget::Grip(id) => cage.grip(id).is_some(),
            EntityTarget::Body(_) | EntityTarget::Null => false,
        };
        if live {
            Located::Body(index)
        } else {
            Located::Stale
        }
    }

    /// Resolves a list of cage entities to one body (and one occurrence
    /// context): outside → 3, stale → 2, a second body → 3.
    fn one_body(&self, entities: &[Entity]) -> Result<(usize, Option<OccurrenceId>), TsplineError> {
        let mut found: Option<(usize, Option<OccurrenceId>)> = None;
        for entity in entities {
            let index = match self.locate(entity) {
                Located::Body(index) => index,
                Located::Outside => return Err(outside()),
                Located::Stale => return Err(deleted_element()),
                Located::Null => {
                    return Err(TsplineError::validation_message("a null entity"));
                }
            };
            let here = (index, entity.occurrence);
            if found.is_some_and(|f| f != here) {
                return Err(two_bodies());
            }
            found = Some(here);
        }
        found.ok_or_else(|| TsplineError::validation_message("an empty array"))
    }

    /// The world matrix of an occurrence context (identity for native).
    fn context_matrix(
        &self,
        index: usize,
        occurrence: Option<OccurrenceId>,
    ) -> Result<Matrix4, TsplineError> {
        match occurrence {
            None => Ok(Matrix4::IDENTITY),
            Some(occurrence) => self.bodies[index]
                .design()
                .occurrence_transform(occurrence)
                .ok_or_else(|| TsplineError::validation_message("the occurrence does not exist")),
        }
    }

    /// Snaps body-space positions (§6.3): each position is taken to world
    /// space through the occurrence context, snapped, and mapped back. The
    /// snap-direction frame is rigid (validated by the callers), so it does
    /// not change which candidate is closest.
    fn snap_positions(
        &self,
        index: usize,
        occurrence: Option<OccurrenceId>,
        positions: &mut HashMap<u32, Point3>,
        offset: f64,
    ) -> Result<(), TsplineError> {
        if self.snap_targets.is_empty() {
            return Ok(());
        }
        let edited_feature = match self.bodies[index].context().owner() {
            BodiesOwner::FormFeature(handle) => Some(handle),
            BodiesOwner::Component => None,
        };
        let to_world = self.context_matrix(index, occurrence)?;
        let to_body = crate::body::finite_inverse(&to_world)
            .ok_or_else(|| TsplineError::internal("the occurrence transform is singular"))?;
        for position in positions.values_mut() {
            let world = to_world.transform_point(*position);
            let snapped = ops::snap(&self.snap_targets, edited_feature, world, offset);
            *position = to_body.transform_point(snapped);
        }
        Ok(())
    }

    // ------------------------------------------------------------------
    // Non-mutating methods: supported everywhere (§6 rules).
    // ------------------------------------------------------------------

    /// `getRelatedEntities` (§6.1, §6.2) with the relationship as its raw
    /// enumeration value: a value outside 0 to 14 is code 3.
    pub fn get_related_entities_by_value(
        &self,
        entities: &[Entity],
        relationship: i32,
        transform: Option<&Matrix4>,
    ) -> Result<Vec<Entity>, TsplineError> {
        let Some(relationship) = RelationshipType::try_from_raw(relationship) else {
            return Err(TsplineError::validation("relationshipType"));
        };
        self.get_related_entities(entities, relationship, transform)
    }

    /// `getRelatedEntities` (§6.1, §6.2): the entities related to the input
    /// set. Every input must be a face, an edge or a vertex (a body, a grip or
    /// a null entry is code 3), all of one type and of one body of the
    /// manager's parent; an empty array, mixed types, two bodies and an
    /// unusable `transform` are code 3. The directional types map each cage
    /// displacement through `transform` (translation ignored; null: none)
    /// and step towards its +X, +Y, -X or -Y axis; when a group of inputs
    /// does not step back onto itself every input comes back unchanged. The
    /// output is in ascending id order and has the
    /// input's type and occurrence context.
    pub fn get_related_entities(
        &self,
        entities: &[Entity],
        relationship: RelationshipType,
        transform: Option<&Matrix4>,
    ) -> Result<Vec<Entity>, TsplineError> {
        if entities.is_empty() {
            return Err(TsplineError::validation_message("an empty array"));
        }
        let kind_of = |e: &Entity| -> Result<Kind, TsplineError> {
            match e.target {
                EntityTarget::Face(_) => Ok(Kind::Face),
                EntityTarget::Edge(_) => Ok(Kind::Edge),
                EntityTarget::Vertex(_) => Ok(Kind::Vertex),
                _ => Err(TsplineError::validation_message(
                    "an entry that is not a T-Spline face, edge or vertex",
                )),
            }
        };
        let kind = kind_of(&entities[0])?;
        for entity in entities {
            if kind_of(entity)? != kind {
                return Err(TsplineError::validation_message("entities of mixed types"));
            }
        }
        let (index, occurrence) = self.one_body(entities)?;
        // A cage displacement (body space) is taken into the context's space
        // and then through the caller's transform, its translation ignored;
        // the directional types compare it with that frame's X and Y axes.
        if let Some(m) = transform
            && usable_axes(m).is_none()
        {
            return Err(TsplineError::validation("transform"));
        }
        let mut map = self.context_matrix(index, occurrence)?;
        if let Some(m) = transform {
            map.transform_by(m);
        }
        let mut raw = Vec::new();
        for entity in entities {
            let r = match entity.target {
                EntityTarget::Face(id) => id.index(),
                EntityTarget::Edge(id) => id.index(),
                EntityTarget::Vertex(id) => id.index(),
                _ => unreachable!("checked above"),
            };
            if !raw.contains(&r) {
                raw.push(r);
            }
        }
        let cage = self.bodies[index].cage();
        let related = relations::related(cage, kind, &raw, relationship, &map);
        Ok(related
            .into_iter()
            .map(|r| {
                let target = match kind {
                    Kind::Face => EntityTarget::Face(cage.face_id(r).expect("live")),
                    Kind::Edge => EntityTarget::Edge(cage.edge_id(r).expect("live")),
                    Kind::Vertex => EntityTarget::Vertex(cage.vertex_id(r).expect("live")),
                };
                Entity { target, occurrence }
            })
            .collect())
    }

    /// `hasConsistentOrientation` (§6.1): true only when every face is a
    /// quad and the set has a consistent UV mapping, propagated across the
    /// shared edges. An empty array, a non-face entry, a face outside the
    /// manager's parent or faces from two bodies are errors (code 3); a
    /// deleted cage face is code 4.
    pub fn has_consistent_orientation(&self, faces: &[Entity]) -> Result<bool, TsplineError> {
        if faces.is_empty() {
            return Err(TsplineError::validation_message("an empty array of faces"));
        }
        if faces
            .iter()
            .any(|f| !matches!(f.target, EntityTarget::Face(_)))
        {
            return Err(TsplineError::validation_message("a non-face entry"));
        }
        let (index, _) = self.one_body(faces)?;
        let raw = dedup_indices(faces);
        Ok(relations::has_consistent_orientation(
            self.bodies[index].cage(),
            &raw,
        ))
    }

    // ------------------------------------------------------------------
    // editForm (§6.3)
    // ------------------------------------------------------------------

    /// `editForm` (§6.3): validates the input in the documented order and
    /// then performs the edit as one undoable transaction.
    ///
    /// Order: owner gate; empty entities → 3 (before the transform); an
    /// unusable transform (non-finite, not affine, or an axis not longer than
    /// the kernel absolute resolution) → 3; the per-entry loop in array order
    /// (a null entry → 2; with `isExtrude` a non-face → 3; with soft
    /// modification or `isExtrude` a body or grip → 3; an entry that does not
    /// resolve to a live cage element of the parent → 3); a non-null
    /// `snapDirection` that is not a transform without scaling → 3.
    ///
    /// Execution: every whole-body entry, in array order (a body listed twice
    /// moves twice), maps its body; then per body (and occurrence context)
    /// the faces, edges, vertices and grips — each counted once — are edited:
    /// with `isExtrude` the faces are extruded and the copies moved; with
    /// soft modification the region around the selection moves by its
    /// falloff; otherwise the selected vertices and grips move, snapped to
    /// the targets when `isObjectSnap` is set. A proxy entry's transform is
    /// conjugated into body space. Symmetric partners follow.
    pub fn edit_form(&mut self, input: &EditFormInput) -> (bool, Option<TsplineError>) {
        match self.edit_form_inner(input) {
            Ok(()) => (true, None),
            Err(error) => (false, Some(error)),
        }
    }

    fn edit_form_inner(&mut self, input: &EditFormInput) -> Result<(), TsplineError> {
        if !self.mutators_allowed() {
            return Err(refused());
        }
        if input.entities.is_empty() {
            return Err(TsplineError::validation_message(
                "an empty array of entities",
            ));
        }
        if !has_usable_transform(&input.transform) {
            return Err(TsplineError::validation("transform"));
        }
        let soft = input.soft_modification.is_some() && !input.is_extrude;
        let mut located = Vec::with_capacity(input.entities.len());
        for entity in &input.entities {
            if entity.target == EntityTarget::Null {
                return Err(TsplineError::internal("a null entry"));
            }
            if input.is_extrude && !matches!(entity.target, EntityTarget::Face(_)) {
                return Err(TsplineError::validation_message(
                    "extrude requires faces only",
                ));
            }
            if (soft || input.is_extrude)
                && matches!(entity.target, EntityTarget::Body(_) | EntityTarget::Grip(_))
            {
                return Err(TsplineError::validation_message(
                    "a body or grip entry is refused with soft modification or extrude",
                ));
            }
            let Located::Body(index) = self.locate(entity) else {
                return Err(TsplineError::validation_message(
                    "an entity that does not resolve to a cage element of the manager's parent",
                ));
            };
            if let Some(occurrence) = entity.occurrence {
                self.context_matrix(index, Some(occurrence))?;
            }
            located.push((index, *entity));
        }
        if let Some(direction) = &input.snap_direction
            && !is_valid_unscaled_transform(direction)
        {
            return Err(TsplineError::validation("snapDirection"));
        }

        // Group the cage entities per body and context, each counted once.
        #[derive(Default)]
        struct Group {
            faces: Vec<u32>,
            vertices: Vec<u32>,
            grips: Vec<CageGripId>,
        }
        let mut groups: Vec<((usize, Option<OccurrenceId>), Group)> = Vec::new();
        let mut body_moves: Vec<(usize, Option<OccurrenceId>)> = Vec::new();
        for &(index, entity) in &located {
            if let EntityTarget::Body(_) = entity.target {
                body_moves.push((index, entity.occurrence));
                continue;
            }
            let key = (index, entity.occurrence);
            let slot = match groups.iter().position(|(k, _)| *k == key) {
                Some(slot) => slot,
                None => {
                    groups.push((key, Group::default()));
                    groups.len() - 1
                }
            };
            let group = &mut groups[slot].1;
            let body = &self.bodies[index];
            match entity.target {
                EntityTarget::Grip(id) => {
                    if !group.grips.contains(&id) {
                        group.grips.push(id);
                    }
                }
                EntityTarget::Face(id) => {
                    if !group.faces.contains(&id.index()) {
                        group.faces.push(id.index());
                    }
                    for v in body.target_vertices(entity.target).expect("resolved") {
                        if !group.vertices.contains(&v) {
                            group.vertices.push(v);
                        }
                    }
                }
                target => {
                    for v in body.target_vertices(target).expect("resolved") {
                        if !group.vertices.contains(&v) {
                            group.vertices.push(v);
                        }
                    }
                }
            }
        }
        groups.sort_by_key(|(key, _)| *key);

        let transaction = next_transaction();
        let mut touched: Vec<usize> = Vec::new();
        let result = (|| -> Result<(), TsplineError> {
            for &(index, occurrence) in &body_moves {
                touched.push(index);
                self.bodies[index].map_all(occurrence, &input.transform, transaction)?;
            }
            for ((index, occurrence), group) in &groups {
                let (index, occurrence) = (*index, *occurrence);
                touched.push(index);
                let matrix = self.bodies[index].to_body_space(occurrence, &input.transform)?;
                if input.is_extrude {
                    let maintain = input.is_maintain_creases;
                    let faces = group.faces.clone();
                    let moved = self.bodies[index].edit_cage(transaction, |cage| {
                        Ok(ops::extrude_faces(cage, &faces, maintain))
                    })?;
                    let cage = self.bodies[index].cage();
                    let moves: HashMap<u32, Point3> = moved
                        .iter()
                        .map(|&v| (v, matrix.transform_point(cage.position_of(v))))
                        .collect();
                    self.bodies[index].write_vertex_positions(&moves, transaction)?;
                } else if let (true, Some(mode)) = (soft, input.soft_modification) {
                    let cage = self.bodies[index].cage();
                    let weights = ops::soft_weights(
                        cage,
                        &group.vertices,
                        mode,
                        input.soft_modification_weight,
                    );
                    let moves = ops::soft_moves(cage, &weights, &matrix);
                    self.bodies[index].apply_vertex_moves(&moves, transaction)?;
                } else {
                    let cage = self.bodies[index].cage();
                    let mut moves: HashMap<u32, Point3> = group
                        .vertices
                        .iter()
                        .map(|&v| (v, matrix.transform_point(cage.position_of(v))))
                        .collect();
                    let mut grip_moves: Vec<(CageGripId, Point3)> = Vec::new();
                    for &grip in &group.grips {
                        let g = cage.grip(grip).expect("resolved");
                        if !g.is_tangency() && moves.contains_key(&g.vertex().index()) {
                            continue;
                        }
                        let target = matrix.transform_point(g.position());
                        if g.is_tangency() {
                            grip_moves.push((grip, target));
                        } else {
                            moves.insert(g.vertex().index(), target);
                        }
                    }
                    if input.is_object_snap {
                        self.snap_positions(index, occurrence, &mut moves, input.offset)?;
                        let mut tangents: HashMap<u32, Point3> =
                            grip_moves.iter().map(|(g, p)| (g.index(), *p)).collect();
                        self.snap_positions(index, occurrence, &mut tangents, input.offset)?;
                        for (grip, position) in &mut grip_moves {
                            *position = tangents[&grip.index()];
                        }
                    }
                    self.bodies[index].apply_vertex_moves(&moves, transaction)?;
                    for (grip, position) in grip_moves {
                        self.bodies[index].move_grip_to(grip, position, transaction)?;
                    }
                }
            }
            Ok(())
        })();
        if result.is_err() {
            for &index in &touched {
                self.bodies[index].rollback(transaction);
            }
        }
        result
    }

    // ------------------------------------------------------------------
    // insertEdge (§6.4)
    // ------------------------------------------------------------------

    /// `insertEdge` (§6.4): inserts edges beside the given edges and returns
    /// the new edges (empty with an error on failure).
    ///
    /// Checks, before anything changes: the owner gate; an empty edge list
    /// (3); an entry that is not an edge (3), outside the parent (3) or a
    /// missing cage edge (2); edges of two bodies (3). Repeated edges count
    /// once. In simple mode an immobilized edge is code 3. The edges must lie
    /// on one simple chain (3). In exact mode a distance ≤ −1 or ≥ 1 (or not
    /// a number) is refused (3) before the insertion runs. The sign of the
    /// distance picks the side; see [`FormInsertEdgeInput`].
    pub fn insert_edge(
        &mut self,
        input: &FormInsertEdgeInput,
    ) -> (Vec<Entity>, Option<TsplineError>) {
        match self.insert_edge_inner(input) {
            Ok(edges) => (edges, None),
            Err(error) => (Vec::new(), Some(error)),
        }
    }

    fn insert_edge_inner(
        &mut self,
        input: &FormInsertEdgeInput,
    ) -> Result<Vec<Entity>, TsplineError> {
        if !self.mutators_allowed() {
            return Err(refused());
        }
        if input.edges.is_empty() {
            return Err(TsplineError::validation_message("an empty array of edges"));
        }
        if input
            .edges
            .iter()
            .any(|e| !matches!(e.target, EntityTarget::Edge(_)))
        {
            return Err(TsplineError::validation_message(
                "an entry that is not an edge",
            ));
        }
        if !(-1.0..=1.0).contains(&input.distance) {
            return Err(TsplineError::validation_message(
                "the insertion distance must lie in [-1, 1]",
            ));
        }
        let (index, occurrence) = self.one_body(&input.edges)?;
        let chain = dedup_indices(&input.edges);
        let exact = input.insertion_mode == FormInsertionMode::Exact;
        let cage = self.bodies[index].cage();
        if !exact
            && chain
                .iter()
                .any(|&e| cage.raw_edge(e).expect("live").is_immobilized())
        {
            return Err(TsplineError::validation_message(
                "an immobilized edge in simple insertion mode",
            ));
        }
        if ops::oriented_selection(cage, &chain).is_none() {
            return Err(TsplineError::validation_message(
                "the edges do not lie on the edge loop of the first edge",
            ));
        }
        let single = input.insertion_side == FormEdgeInsertionSide::Single;
        if exact && input.distance.abs() == 1.0 {
            return Err(TsplineError::status("the new edges could not be created"));
        }
        if exact && !single && input.distance == 0.0 {
            return Err(TsplineError::status("the new edges could not be created"));
        }
        if single && input.distance == 0.0 {
            return Ok(Vec::new());
        }
        let transaction = next_transaction();
        let (side, distance) = (input.insertion_side, input.distance);
        let inserted: Inserted = self.bodies[index].edit_cage(transaction, |cage| {
            ops::insert_edges(cage, &chain, side, distance, exact)
        })?;
        if input.is_object_snap {
            self.snap_new_vertices(
                index,
                occurrence,
                &inserted.vertices,
                input.offset,
                transaction,
            )?;
        }
        let cage = self.bodies[index].cage();
        Ok(inserted
            .edges
            .iter()
            .map(|&e| Entity {
                target: EntityTarget::Edge(cage.edge_id(e).expect("new edge")),
                occurrence,
            })
            .collect())
    }

    fn snap_new_vertices(
        &mut self,
        index: usize,
        occurrence: Option<OccurrenceId>,
        vertices: &[u32],
        offset: f64,
        transaction: u64,
    ) -> Result<(), TsplineError> {
        let cage = self.bodies[index].cage();
        let mut positions: HashMap<u32, Point3> =
            vertices.iter().map(|&v| (v, cage.position_of(v))).collect();
        if let Err(error) = self.snap_positions(index, occurrence, &mut positions, offset) {
            self.bodies[index].rollback(transaction);
            return Err(error);
        }
        let result = self.bodies[index].apply_vertex_moves(&positions, transaction);
        if result.is_err() {
            self.bodies[index].rollback(transaction);
        }
        result
    }

    // ------------------------------------------------------------------
    // addFace (§6.7)
    // ------------------------------------------------------------------

    /// `addFace` (§6.7): adds a face whose corners are, in order, existing
    /// vertices or new points (body space). Every corner is resolved first:
    /// fewer than three corners, a vertex outside the parent or a
    /// non-finite point is code 3, a deleted vertex code 4. The face is
    /// built on its own from the corners in the given order, never
    /// reversed, and merged ([`ops::add_merged_face`]):
    ///
    /// * corners on one body: into that body;
    /// * corners on several bodies: every corner body, in creation order, is
    ///   merged into one cage (the newest keeps its numbering, the rest are
    ///   appended newest first, then the new face), which the first corner's
    ///   body takes; the others leave the collection;
    /// * points only: built alone in a new blank body of the collection, one
    ///   vertex per corner (coincident points stay separate vertices).
    ///
    /// A face that cannot be built (two corners on one vertex) is code 3.
    /// Nothing changes on failure.
    pub fn add_face(&mut self, input: &FormAddFaceInput) -> (Option<Entity>, Option<TsplineError>) {
        match self.add_face_inner(input) {
            Ok(face) => (Some(face), None),
            Err(error) => (None, Some(error)),
        }
    }

    fn add_face_inner(&mut self, input: &FormAddFaceInput) -> Result<Entity, TsplineError> {
        if !self.mutators_allowed() {
            return Err(refused());
        }
        if input.corners.len() < 3 {
            return Err(TsplineError::validation_message("fewer than three corners"));
        }
        // Every corner is resolved first: a vertex of the parent (deleted →
        // 4, outside → 3) or a finite point.
        let mut positions: Vec<Point3> = Vec::with_capacity(input.corners.len());
        let mut corner_bodies: Vec<usize> = Vec::new();
        for corner in &input.corners {
            match corner {
                FaceCorner::Vertex(id) => match self.locate(&Entity::vertex(*id)) {
                    Located::Body(index) => {
                        positions.push(self.bodies[index].cage().position_of(id.index()));
                        if !corner_bodies.contains(&index) {
                            corner_bodies.push(index);
                        }
                    }
                    Located::Stale => return Err(deleted_element()),
                    Located::Outside | Located::Null => return Err(outside()),
                },
                FaceCorner::Point(p) => {
                    if !(p.x.is_finite() && p.y.is_finite() && p.z.is_finite()) {
                        return Err(TsplineError::validation_message(
                            "a corner point must be finite",
                        ));
                    }
                    positions.push(*p);
                }
            }
        }
        let transaction = next_transaction();
        let Some((&first, others)) = corner_bodies.split_first() else {
            // Points only: the face is built alone in a new blank body.
            let Some(collection) = self.bodies.collection() else {
                return Err(TsplineError::internal(
                    "the manager has no collection to create the body in",
                ));
            };
            let index = collection.add_blank_body();
            return match self.bodies[index]
                .edit_cage(transaction, |cage| ops::add_points_face(cage, &positions))
            {
                Ok(face) => {
                    let cage = self.bodies[index].cage();
                    Ok(Entity::face(cage.face_id(face).expect("new face")))
                }
                Err(error) => {
                    if let Some(collection) = self.bodies.collection() {
                        collection.remove_body(index);
                    }
                    Err(error)
                }
            };
        };
        if others.is_empty() {
            let face = self.bodies[first]
                .edit_cage(transaction, |cage| ops::add_merged_face(cage, &positions))?;
            let cage = self.bodies[first].cage();
            return Ok(Entity::face(cage.face_id(face).expect("new face")));
        }
        // Several bodies: the merge list is every corner body in creation
        // order. The newest receives and keeps its numbering; the rest are
        // appended newest first, then the new face. The first corner's body
        // takes the merged cage and the others leave the collection.
        if self.bodies.collection().is_none() {
            return Err(TsplineError::internal(
                "the manager has no collection to remove merged bodies from",
            ));
        }
        let mut list = corner_bodies.clone();
        list.sort_by_key(|&i| self.bodies[i].serial());
        let receiver = *list.last().expect("several bodies");
        let mut merged = self.bodies[receiver].cage().clone();
        for &index in list.iter().rev().skip(1) {
            merged.append(self.bodies[index].cage());
        }
        let face = ops::add_merged_face(&mut merged, &positions)?;
        self.bodies[first].edit_cage(transaction, |cage| {
            *cage = merged;
            Ok(())
        })?;
        let survivor = self.bodies[first].serial();
        let mut absorbed: Vec<usize> = others.to_vec();
        absorbed.sort_unstable_by(|a, b| b.cmp(a));
        let collection = self.bodies.collection().expect("checked above");
        for index in absorbed {
            collection.remove_body(index);
        }
        let index = self
            .bodies
            .iter()
            .position(|b| b.serial() == survivor)
            .expect("the first corner's body stays");
        let cage = self.bodies[index].cage();
        Ok(Entity::face(cage.face_id(face).expect("new face")))
    }

    // ------------------------------------------------------------------
    // insertPoint (§6.5)
    // ------------------------------------------------------------------

    /// `insertPoint` (§6.5): inserts the recorded points. Simple mode
    /// returns every new vertex; exact mode the vertex on the recorded edge.
    /// An empty input is code 3; a recorded entity that no longer exists is
    /// code 4; in exact mode a `parallelEdge` that is not on the ring of the
    /// recorded edge is code 3. With `isObjectSnap` (simple mode only) the
    /// new vertices snap. One undoable transaction.
    pub fn insert_point(
        &mut self,
        input: &FormInsertPointInput,
    ) -> (Vec<Entity>, Option<TsplineError>) {
        match self.insert_point_inner(input) {
            Ok(vertices) => (vertices, None),
            Err(error) => (Vec::new(), Some(error)),
        }
    }

    fn insert_point_inner(
        &mut self,
        input: &FormInsertPointInput,
    ) -> Result<Vec<Entity>, TsplineError> {
        if !self.mutators_allowed() {
            return Err(refused());
        }
        if input.locations.is_empty() {
            return Err(TsplineError::validation_message("no insertion location"));
        }
        let entities: Vec<Entity> = input.locations.iter().map(|l| l.entity()).collect();
        let (index, occurrence) = self.one_body(&entities)?;
        let exact = input.mode == FormInsertionMode::Exact;
        let parallel = match (exact, input.parallel_edge) {
            (true, Some(edge)) => {
                let entity = Entity::edge(edge);
                match self.locate(&entity) {
                    Located::Body(i) if i == index => Some(edge.index()),
                    Located::Stale => return Err(deleted_element()),
                    _ => {
                        return Err(TsplineError::validation_message(
                            "parallelEdge is not an edge of the recorded body",
                        ));
                    }
                }
            }
            _ => None,
        };
        let locations: Vec<PointLocation> = input
            .locations
            .iter()
            .map(|l| match *l {
                InsertPointLocation::Fraction { edge, fraction } => PointLocation::Edge {
                    edge: edge.index(),
                    fraction,
                },
                InsertPointLocation::Vertex(v) => PointLocation::Vertex(v.index()),
            })
            .collect();
        let transaction = next_transaction();
        let inserted = self.bodies[index].edit_cage(transaction, |cage| {
            if exact {
                let PointLocation::Edge { edge, fraction } = locations[0] else {
                    return Err(TsplineError::validation_message(
                        "exact insertion needs an edge location",
                    ));
                };
                ops::insert_point_exact(cage, edge, fraction, parallel)
            } else {
                Ok(ops::insert_points_simple(cage, &locations))
            }
        })?;
        if !exact && input.is_object_snap {
            self.snap_new_vertices(
                index,
                occurrence,
                &inserted.vertices,
                input.offset,
                transaction,
            )?;
        }
        let cage = self.bodies[index].cage();
        Ok(inserted
            .vertices
            .iter()
            .map(|&v| Entity {
                target: EntityTarget::Vertex(cage.vertex_id(v).expect("new vertex")),
                occurrence,
            })
            .collect())
    }

    // ------------------------------------------------------------------
    // subdivide (§6.6)
    // ------------------------------------------------------------------

    /// `subdivide` (§6.6): subdivides the faces as one undoable change.
    ///
    /// Order: owner gate; face collection in array order (empty → 3; a
    /// non-face or a face outside the parent → 3; a missing cage face → 2; a
    /// second body → 3; in simple mode an immobilized face → 3; repeated
    /// faces count once); classification (every face a quad and the set
    /// passing [`has_consistent_orientation`](Self::has_consistent_orientation)
    /// → the consistent-quad case: both counts in [1, 8] with at least one
    /// greater than 1; otherwise the length count must be in [2, 8] and the
    /// width is not checked); object snap with exact insertion mode → 3.
    /// The consistent-quad case cuts each face into a grid of `length` faces
    /// along its U sides and `width` along its V sides; otherwise every side
    /// of every face is cut into `length` pieces (quads become grids, other
    /// faces one grid per corner around a centre vertex). Neighbouring faces
    /// keep the new side vertices as T-junctions.
    pub fn subdivide(&mut self, input: &FormSubdivideInput) -> (bool, Option<TsplineError>) {
        match self.subdivide_inner(input) {
            Ok(()) => (true, None),
            Err(error) => (false, Some(error)),
        }
    }

    fn subdivide_inner(&mut self, input: &FormSubdivideInput) -> Result<(), TsplineError> {
        if !self.mutators_allowed() {
            return Err(refused());
        }
        if input.faces.is_empty() {
            return Err(TsplineError::validation_message("an empty array of faces"));
        }
        let simple = input.insertion_mode == FormInsertionMode::Simple;
        let mut found: Option<(usize, Option<OccurrenceId>)> = None;
        let mut faces: Vec<u32> = Vec::new();
        for entity in &input.faces {
            let EntityTarget::Face(id) = entity.target else {
                return Err(TsplineError::validation_message(
                    "a face outside the parent",
                ));
            };
            let index = match self.locate(entity) {
                Located::Body(index) => index,
                Located::Stale => return Err(deleted_element()),
                _ => {
                    return Err(TsplineError::validation_message(
                        "a face outside the parent",
                    ));
                }
            };
            let here = (index, entity.occurrence);
            if found.is_some_and(|f| f != here) {
                return Err(TsplineError::validation_message("faces from a second body"));
            }
            found = Some(here);
            if simple
                && self.bodies[index]
                    .cage()
                    .face(id)
                    .expect("live")
                    .is_immobilized()
            {
                return Err(TsplineError::validation_message(
                    "an immobilized face in simple insertion mode",
                ));
            }
            if !faces.contains(&id.index()) {
                faces.push(id.index());
            }
        }
        let (index, occurrence) = found.expect("non-empty");
        let cage = self.bodies[index].cage();
        let offsets = relations::uv_offsets(cage, &faces);
        let (length, width) = (input.length_face_count, input.width_face_count);
        let plan = if let Some(offsets) = offsets {
            if !((1..=8).contains(&length) && (1..=8).contains(&width) && (length > 1 || width > 1))
            {
                return Err(TsplineError::validation_message(
                    "the consistent-quad case needs both counts in [1, 8] with at least one greater than 1",
                ));
            }
            let counts = faces
                .iter()
                .map(|&f| {
                    let (l, w) = (length as usize, width as usize);
                    let along_u = offsets[&f] % 2 == 0;
                    (f, if along_u { (l, w) } else { (w, l) })
                })
                .collect();
            SubdividePlan::Grid(counts)
        } else {
            if !(2..=8).contains(&length) {
                return Err(TsplineError::validation_message(
                    "the length face count must be in [2, 8]",
                ));
            }
            SubdividePlan::PerSide(length as usize)
        };
        if input.is_object_snap && !simple {
            return Err(TsplineError::validation_message(
                "object snap requires simple insertion mode",
            ));
        }
        let transaction = next_transaction();
        let created = self.bodies[index]
            .edit_cage(transaction, |cage| Ok(ops::subdivide(cage, &faces, &plan)))?;
        if input.is_object_snap {
            self.snap_new_vertices(index, occurrence, &created, input.offset, transaction)?;
        }
        Ok(())
    }
}

/// The raw slot indices of cage handles, first occurrence kept.
fn dedup_indices(entities: &[Entity]) -> Vec<u32> {
    let mut out = Vec::new();
    for entity in entities {
        let raw = match entity.target {
            EntityTarget::Face(id) => id.index(),
            EntityTarget::Edge(id) => id.index(),
            EntityTarget::Vertex(id) => id.index(),
            EntityTarget::Grip(id) => id.index(),
            _ => continue,
        };
        if !out.contains(&raw) {
            out.push(raw);
        }
    }
    out
}

/// The X and Y axes of a `getRelatedEntities` transform, normalised, when
/// the matrix is a finite affine matrix whose X and Y axes are longer than
/// the kernel resolution and not parallel.
fn usable_axes(matrix: &Matrix4) -> Option<(Vector3, Vector3)> {
    if !is_finite_affine(matrix) {
        return None;
    }
    let (_, x, y, _) = matrix.get_as_coordinate_system();
    let resabs = kernel::resabs();
    if x.length() <= resabs || y.length() <= resabs {
        return None;
    }
    let tol = Tolerance::GLOBAL;
    let (x, y) = (x.normalized_with(tol), y.normalized_with(tol));
    if x.cross(y).length() <= resabs {
        return None;
    }
    Some((x, y))
}

/// Whether the `editForm` transform is usable (§6.3): a finite affine matrix
/// whose three axes are longer than the kernel absolute resolution.
fn has_usable_transform(matrix: &Matrix4) -> bool {
    if !is_finite_affine(matrix) {
        return false;
    }
    let (_, x, y, z) = matrix.get_as_coordinate_system();
    x.length() > kernel::resabs() && y.length() > kernel::resabs() && z.length() > kernel::resabs()
}

// ---------------------------------------------------------------------------
// The inputs
// ---------------------------------------------------------------------------

/// A corner of an `addFace` input (§6.7): an existing cage vertex or a point
/// in the body's space.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum FaceCorner {
    /// An existing cage vertex (§4.4).
    Vertex(CageVertexId),
    /// A point; the face gets a new vertex there.
    Point(Point3),
}

/// The `addFace` input (§6.7 `FormAddFaceInput`): the ordered corners.
#[derive(Clone, Debug, PartialEq)]
pub struct FormAddFaceInput {
    corners: Vec<FaceCorner>,
}

impl FormAddFaceInput {
    /// The `create` factory: fewer than three corners is code 3.
    pub fn new(corners: Vec<FaceCorner>) -> Result<Self, TsplineError> {
        if corners.len() < 3 {
            return Err(TsplineError::validation_message("fewer than three corners"));
        }
        Ok(Self { corners })
    }

    /// The corners.
    #[must_use]
    pub fn corners(&self) -> &[FaceCorner] {
        &self.corners
    }

    /// Sets the corners: fewer than three is code 3 and keeps the old ones.
    pub fn set_corners(&mut self, corners: Vec<FaceCorner>) -> bool {
        if corners.len() < 3 {
            return false;
        }
        self.corners = corners;
        true
    }
}

/// The `insertEdge` input (§6.4 `FormInsertEdgeInput`).
#[derive(Clone, Debug, PartialEq)]
pub struct FormInsertEdgeInput {
    /// The edges beside which the new edges are inserted (`edges`): one body,
    /// one chain; checked by `insertEdge`.
    pub edges: Vec<Entity>,
    /// The relative insert position across the adjacent faces (`distance`,
    /// documented range [−1, 1], not checked at set time). A positive value
    /// picks the faces on the left of the chain as it is walked, zero or a
    /// negative value the faces on the right.
    pub distance: f64,
    /// The insertion mode (`insertionMode`, default simple). Exact mode
    /// places the new knot at `|distance|` of the rails.
    pub insertion_mode: FormInsertionMode,
    /// The insertion side (`insertionSide`, default single).
    pub insertion_side: FormEdgeInsertionSide,
    /// Whether the new vertices snap (`isObjectSnap`).
    pub is_object_snap: bool,
    /// The snap offset in cm (`offset`).
    pub offset: f64,
}

impl FormInsertEdgeInput {
    /// The `create` factory: `edges` must be non-empty (code 3); the distance
    /// is not range-checked.
    pub fn new(edges: Vec<Entity>, distance: f64) -> Result<Self, TsplineError> {
        if edges.is_empty() {
            return Err(TsplineError::validation_message(
                "edges must be a non-empty object array",
            ));
        }
        Ok(Self {
            edges,
            distance,
            insertion_mode: FormInsertionMode::Simple,
            insertion_side: FormEdgeInsertionSide::Single,
            is_object_snap: false,
            offset: 0.0,
        })
    }

    /// Sets `insertionMode` from its raw value: outside 0..1 is code 3.
    pub fn set_insertion_mode_value(&mut self, raw: i32) -> bool {
        match FormInsertionMode::try_from_raw(raw) {
            Some(mode) => {
                self.insertion_mode = mode;
                true
            }
            None => false,
        }
    }

    /// Sets `insertionSide` from its raw value: outside 0..1 is code 3.
    pub fn set_insertion_side_value(&mut self, raw: i32) -> bool {
        match FormEdgeInsertionSide::try_from_raw(raw) {
            Some(side) => {
                self.insertion_side = side;
                true
            }
            None => false,
        }
    }
}

/// One recorded location of `insertPoint` (§6.5).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum InsertPointLocation {
    /// An edge location with its normalised fraction from the edge's start.
    Fraction {
        /// The edge carrying the point.
        edge: CageEdgeId,
        /// The normalised fraction along the edge.
        fraction: f64,
    },
    /// A vertex location.
    Vertex(CageVertexId),
}

impl InsertPointLocation {
    fn entity(&self) -> Entity {
        match *self {
            Self::Fraction { edge, .. } => Entity::edge(edge),
            Self::Vertex(v) => Entity::vertex(v),
        }
    }
}

/// The `insertPoint` input (§6.5 `FormInsertPointInput`): created empty;
/// locations are added one by one, each validated before it is appended, so
/// a refused addition leaves the earlier entries intact.
#[derive(Clone, Debug, PartialEq, Default)]
pub struct FormInsertPointInput {
    mode: FormInsertionMode,
    locations: Vec<InsertPointLocation>,
    occurrence: Option<OccurrenceId>,
    parallel_edge: Option<CageEdgeId>,
    /// Whether the new vertices snap (`isObjectSnap`, simple mode only).
    pub is_object_snap: bool,
    /// The snap offset in cm (`offset`).
    pub offset: f64,
}

/// The open interval an edge fraction must lie in (§6.5).
const FRACTION_MIN: f64 = 1e-6;
const FRACTION_MAX: f64 = 0.999999;

impl FormInsertPointInput {
    /// The `create` factory: no arguments, no checks.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// The insertion mode.
    #[must_use]
    pub const fn insertion_mode(&self) -> FormInsertionMode {
        self.mode
    }

    /// The recorded locations, in order.
    #[must_use]
    pub fn locations(&self) -> &[InsertPointLocation] {
        &self.locations
    }

    /// The recorded `parallelEdge`.
    #[must_use]
    pub const fn parallel_edge(&self) -> Option<CageEdgeId> {
        self.parallel_edge
    }

    /// Sets the insertion mode. Assigning the current mode keeps everything;
    /// a change empties the input (locations and `parallelEdge`).
    pub fn set_insertion_mode(&mut self, mode: FormInsertionMode) {
        if mode != self.mode {
            self.mode = mode;
            self.locations.clear();
            self.occurrence = None;
            self.parallel_edge = None;
        }
    }

    /// Sets the insertion mode from its raw value: outside 0..1 is code 3.
    pub fn set_insertion_mode_value(&mut self, raw: i32) -> bool {
        match FormInsertionMode::try_from_raw(raw) {
            Some(mode) => {
                self.set_insertion_mode(mode);
                true
            }
            None => false,
        }
    }

    /// The checks shared by every addition: the entity resolves (outside →
    /// 3, missing → 2) and belongs to the body of the first recorded
    /// location (3).
    fn check_owner(&self, manager: &Manager<'_>, entity: &Entity) -> Result<usize, TsplineError> {
        let index = match manager.locate(entity) {
            Located::Body(index) => index,
            Located::Stale => return Err(deleted_element()),
            _ => return Err(outside()),
        };
        if let Some(first) = self.locations.first() {
            let first = first.entity();
            if manager.locate(&first) != Located::Body(index)
                || self.occurrence != entity.occurrence
            {
                return Err(TsplineError::validation_message(
                    "the entity is not on the body of the first recorded location",
                ));
            }
        }
        Ok(index)
    }

    /// `addEdgePointAtFraction` (§6.5): records a point on an edge at a
    /// normalised parameter. Code 3: the fraction outside (1e-6, 0.999999);
    /// in simple mode an immobilized edge; an edge of another body than the
    /// first location; an edge already recorded, unless the very first
    /// location is that edge (closing a loop); in exact mode a second edge
    /// location. A deleted edge is code 4. Every check runs before anything is
    /// appended.
    pub fn add_edge_point_at_fraction(
        &mut self,
        manager: &Manager<'_>,
        edge: &Entity,
        fraction: f64,
    ) -> (bool, Option<TsplineError>) {
        match self.add_edge_point_inner(manager, edge, fraction) {
            Ok(()) => (true, None),
            Err(error) => (false, Some(error)),
        }
    }

    fn add_edge_point_inner(
        &mut self,
        manager: &Manager<'_>,
        edge: &Entity,
        fraction: f64,
    ) -> Result<(), TsplineError> {
        let EntityTarget::Edge(id) = edge.target else {
            return Err(TsplineError::validation("edge"));
        };
        if !(fraction > FRACTION_MIN && fraction < FRACTION_MAX) {
            return Err(TsplineError::validation_message(
                "the fraction is outside (1e-6, 0.999999)",
            ));
        }
        let index = self.check_owner(manager, edge)?;
        let e = manager.bodies[index].cage().edge(id).expect("resolved");
        if self.mode == FormInsertionMode::Simple && e.is_immobilized() {
            return Err(TsplineError::validation_message(
                "an immobilized edge in simple insertion mode",
            ));
        }
        let recorded = self.locations.iter().any(
            |l| matches!(l, InsertPointLocation::Fraction { edge: other, .. } if *other == id),
        );
        let first_is_same = matches!(
            self.locations.first(),
            Some(InsertPointLocation::Fraction { edge: other, .. }) if *other == id
        );
        if recorded && !first_is_same {
            return Err(TsplineError::validation_message(
                "the edge is already recorded",
            ));
        }
        if self.mode == FormInsertionMode::Exact
            && self
                .locations
                .iter()
                .any(|l| matches!(l, InsertPointLocation::Fraction { .. }))
        {
            return Err(TsplineError::validation_message(
                "exact insertion mode accepts a single edge location",
            ));
        }
        self.occurrence = edge.occurrence;
        self.locations
            .push(InsertPointLocation::Fraction { edge: id, fraction });
        Ok(())
    }

    /// `addEdgePoint` (§6.5): records a point on an edge given as a point in
    /// the space of the edge's context. The point is mapped into body space
    /// and projected to the closest parameter of the edge's smooth curve (in
    /// the box display state, [`DisplayMode::ControlFrameOnly`], onto the
    /// straight cage segment); the fraction along the edge is clamped to
    /// [0, 1], so a point beyond an end fails the open-interval rule of
    /// [`add_edge_point_at_fraction`](Self::add_edge_point_at_fraction)
    /// (code 3).
    pub fn add_edge_point(
        &mut self,
        manager: &Manager<'_>,
        edge: &Entity,
        point: Point3,
    ) -> (bool, Option<TsplineError>) {
        let EntityTarget::Edge(id) = edge.target else {
            return (false, Some(TsplineError::validation("edge")));
        };
        let index = match manager.locate(edge) {
            Located::Body(index) => index,
            Located::Stale => return (false, Some(deleted_element())),
            _ => return (false, Some(outside())),
        };
        let body_point = match manager.context_matrix(index, edge.occurrence) {
            Ok(m) => match crate::body::finite_inverse(&m) {
                Some(inverse) => inverse.transform_point(point),
                None => {
                    return (
                        false,
                        Some(TsplineError::internal(
                            "the occurrence transform is singular",
                        )),
                    );
                }
            },
            Err(error) => return (false, Some(error)),
        };
        let body = &manager.bodies[index];
        let fraction = if body.display_mode() == DisplayMode::ControlFrameOnly {
            // The box display state: the straight cage segment.
            let cage = body.cage();
            let e = cage.edge(id).expect("resolved");
            let a = cage.position_of(e.start().index());
            let b = cage.position_of(e.end().index());
            let direction = b - a;
            let length_squared = direction.dot(direction);
            if length_squared > 0.0 {
                (body_point - a).dot(direction) / length_squared
            } else {
                f64::NAN
            }
        } else {
            match body.edge_smooth_geometry(id) {
                Some(curve) => {
                    let range = curve.parameter_range();
                    let t = curve.closest_parameter(body_point);
                    let span = range.end - range.start;
                    if span > 0.0 {
                        (t - range.start) / span
                    } else {
                        f64::NAN
                    }
                }
                None => f64::NAN,
            }
        };
        // The projection is clamped onto the edge; a clamped end then fails
        // the open-interval check of the fraction.
        let fraction = if fraction.is_nan() {
            fraction
        } else {
            fraction.clamp(0.0, 1.0)
        };
        self.add_edge_point_at_fraction(manager, edge, fraction)
    }

    /// `addVertex` (§6.5): records an existing vertex. Simple mode only (code
    /// 3 in exact mode); an immobilized vertex, a vertex of another body than
    /// the first location and a vertex already recorded are code 3.
    pub fn add_vertex(
        &mut self,
        manager: &Manager<'_>,
        vertex: &Entity,
    ) -> (bool, Option<TsplineError>) {
        let EntityTarget::Vertex(id) = vertex.target else {
            return (false, Some(TsplineError::validation("vertex")));
        };
        if self.mode == FormInsertionMode::Exact {
            return (
                false,
                Some(TsplineError::validation_message(
                    "addVertex is a simple-mode operation",
                )),
            );
        }
        let index = match self.check_owner(manager, vertex) {
            Ok(index) => index,
            Err(error) => return (false, Some(error)),
        };
        if manager.bodies[index]
            .cage()
            .vertex(id)
            .expect("resolved")
            .is_immobilized()
        {
            return (
                false,
                Some(TsplineError::validation_message("an immobilized vertex")),
            );
        }
        if self
            .locations
            .iter()
            .any(|l| matches!(l, InsertPointLocation::Vertex(v) if *v == id))
        {
            return (
                false,
                Some(TsplineError::validation_message(
                    "the vertex is already recorded",
                )),
            );
        }
        self.occurrence = vertex.occurrence;
        self.locations.push(InsertPointLocation::Vertex(id));
        (true, None)
    }

    /// Sets `parallelEdge` (exact mode only; ignored in simple mode). It must
    /// be an edge of the body of the recorded locations (code 3); whether it
    /// is on the ring of the recorded edge is checked by `insertPoint`.
    pub fn set_parallel_edge(
        &mut self,
        manager: &Manager<'_>,
        edge: &Entity,
    ) -> (bool, Option<TsplineError>) {
        let EntityTarget::Edge(id) = edge.target else {
            return (false, Some(TsplineError::validation("parallelEdge")));
        };
        if let Err(error) = self.check_owner(manager, edge) {
            return (false, Some(error));
        }
        self.parallel_edge = Some(id);
        (true, None)
    }
}

/// The `subdivide` input (§6.6 `FormSubdivideInput`).
#[derive(Clone, Debug, PartialEq)]
pub struct FormSubdivideInput {
    /// The faces to subdivide (`faces`): all on one body.
    pub faces: Vec<Entity>,
    /// The split count along the face length (`lengthFaceCount`, [1, 8]).
    pub length_face_count: u32,
    /// The split count along the face width (`widthFaceCount`, [1, 8]); used
    /// only in the consistent-quad case.
    pub width_face_count: u32,
    /// The insertion mode (`insertionMode`, default simple).
    pub insertion_mode: FormInsertionMode,
    /// Whether the new vertices snap (`isObjectSnap`, simple mode only).
    pub is_object_snap: bool,
    /// The snap offset in cm (`offset`).
    pub offset: f64,
}

impl Default for FormSubdivideInput {
    fn default() -> Self {
        Self {
            faces: Vec::new(),
            length_face_count: 0,
            width_face_count: 0,
            insertion_mode: FormInsertionMode::default(),
            is_object_snap: false,
            offset: 0.0,
        }
    }
}

impl FormSubdivideInput {
    /// The `create` factory: `faces` must be non-empty and both counts in
    /// [1, 8] (code 3).
    pub fn new(
        faces: Vec<Entity>,
        length_face_count: u32,
        width_face_count: u32,
    ) -> Result<Self, TsplineError> {
        if faces.is_empty() {
            return Err(TsplineError::validation_message(
                "faces must be a non-empty object array",
            ));
        }
        if !(1..=8).contains(&length_face_count) || !(1..=8).contains(&width_face_count) {
            return Err(TsplineError::validation_message(
                "the face counts must be ints in [1, 8]",
            ));
        }
        Ok(Self {
            faces,
            length_face_count,
            width_face_count,
            ..Self::default()
        })
    }

    /// Sets `lengthFaceCount`: outside [1, 8] is code 3.
    pub fn set_length_face_count(&mut self, count: u32) -> bool {
        if (1..=8).contains(&count) {
            self.length_face_count = count;
            true
        } else {
            false
        }
    }

    /// Sets `widthFaceCount`: outside [1, 8] is code 3.
    pub fn set_width_face_count(&mut self, count: u32) -> bool {
        if (1..=8).contains(&count) {
            self.width_face_count = count;
            true
        } else {
            false
        }
    }
}

/// The soft-modification region of `EditFormInput` (§6.3): the state left by
/// the last `setSoftModification*` call.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum SoftModification {
    /// Circular distance falloff: the distance is strictly positive.
    Distance {
        /// The falloff distance, in cm.
        distance: f64,
    },
    /// Region growth by face count: the count is at least 1.
    FaceCount {
        /// The number of face rings in the region.
        face_count: u32,
    },
    /// Rectangular region by face count: both counts are at least 1.
    RectangularFaceCount {
        /// The length face count.
        length: u32,
        /// The width face count.
        width: u32,
    },
}

/// The `editForm` input (§6.3): the selected entities, the transform they
/// move under, and the soft-modification and snap settings.
#[derive(Clone, Debug, PartialEq)]
pub struct EditFormInput {
    /// The selected entities: bodies, faces, edges, vertices and grips of
    /// the manager's parent.
    pub entities: Vec<Entity>,
    /// The transform the selection moves under; affine, including
    /// non-uniform scale.
    pub transform: Matrix4,
    /// Whether moved entities snap to other geometry.
    pub is_object_snap: bool,
    /// The snap offset, in cm; used only when object snap is on.
    pub offset: f64,
    /// The coordinate system that sets the snap direction; a non-null value
    /// is validated by `editForm` even when object snap is off.
    pub snap_direction: Option<Matrix4>,
    /// Whether the selected faces are extruded instead of moved.
    pub is_extrude: bool,
    /// Whether creases are kept on extruded faces.
    pub is_maintain_creases: bool,
    /// The soft-modification region: null until a `set_soft_modification_*`
    /// method turns it on.
    pub soft_modification: Option<SoftModification>,
    /// The soft-modification weight, valid range [-1, 1].
    pub soft_modification_weight: f64,
}

impl Default for EditFormInput {
    fn default() -> Self {
        Self {
            entities: Vec::new(),
            transform: Matrix4::IDENTITY,
            is_object_snap: false,
            offset: 0.0,
            snap_direction: None,
            is_extrude: false,
            is_maintain_creases: false,
            soft_modification: None,
            soft_modification_weight: 0.0,
        }
    }
}

impl EditFormInput {
    /// The `create` factory: `entities` must be non-empty (code 3); no
    /// entity-type check is made at creation.
    pub fn new(entities: Vec<Entity>, transform: Matrix4) -> Result<Self, TsplineError> {
        if entities.is_empty() {
            return Err(TsplineError::validation_message(
                "entities must be a non-empty object array",
            ));
        }
        Ok(Self {
            entities,
            transform,
            ..Self::default()
        })
    }

    /// `setSoftModificationDistance`: the distance must be > 0 (code 3).
    pub fn set_soft_modification_distance(&mut self, distance: f64) -> bool {
        if distance > 0.0 {
            self.soft_modification = Some(SoftModification::Distance { distance });
            true
        } else {
            false
        }
    }

    /// `setSoftModificationFaceCount`: the count must be ≥ 1 (code 3).
    pub fn set_soft_modification_face_count(&mut self, face_count: u32) -> bool {
        if face_count < 1 {
            return false;
        }
        self.soft_modification = Some(SoftModification::FaceCount { face_count });
        true
    }

    /// `setSoftModificationRectangularFaceCount`: both counts ≥ 1 (code 3).
    pub fn set_soft_modification_rectangular_face_count(
        &mut self,
        length: u32,
        width: u32,
    ) -> bool {
        if length < 1 || width < 1 {
            return false;
        }
        self.soft_modification = Some(SoftModification::RectangularFaceCount { length, width });
        true
    }

    /// `isSoftModification`: true after any `set_soft_modification_*` call.
    #[must_use]
    pub const fn is_soft_modification(&self) -> bool {
        self.soft_modification.is_some()
    }

    /// The `isSoftModification` setter: only turning it off is meaningful;
    /// assigning `true` is code 3.
    pub fn set_is_soft_modification(&mut self, value: bool) -> bool {
        if value {
            return false;
        }
        self.soft_modification = None;
        true
    }

    /// `softModificationWeight`: the range is [-1, 1] inclusive (code 3
    /// outside).
    pub fn set_soft_modification_weight(&mut self, weight: f64) -> bool {
        if !(-1.0..=1.0).contains(&weight) {
            return false;
        }
        self.soft_modification_weight = weight;
        true
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cage::Cage;
    use crate::design::{BodiesContext, BodiesOwner, Design};
    use crate::symmetry::Symmetry;
    use crate::tsm::TsmSurface;
    use cw_geom::ErrorCode;
    use std::sync::Arc;

    fn context() -> Arc<BodiesContext> {
        BodiesContext::new(Design::new(true), BodiesOwner::Component)
    }

    /// An nx × ny flat quad grid body; vertex (i, j) at (i, j, 0).
    fn grid_body(nx: usize, ny: usize) -> (TsplineBody, Vec<Vec<CageVertexId>>) {
        let mut cage = Cage::new();
        let ids: Vec<Vec<_>> = (0..=ny)
            .map(|j| {
                (0..=nx)
                    .map(|i| {
                        cage.add_vertex(Point3::new(i as f64, j as f64, 0.0))
                            .unwrap()
                    })
                    .collect()
            })
            .collect();
        let mut oriented = std::collections::HashSet::new();
        for j in 0..ny {
            for i in 0..nx {
                let corners = [ids[j][i], ids[j][i + 1], ids[j + 1][i + 1], ids[j + 1][i]];
                cage.add_face(&corners).unwrap();
                let raw: Vec<u32> = corners.iter().map(|v| v.index()).collect();
                crate::ops::orient_built_face(&mut cage, &raw, &mut oriented);
            }
        }
        (
            TsplineBody::new(
                context(),
                "grid",
                TsmSurface::primitive(),
                cage,
                Symmetry::none(),
            ),
            ids,
        )
    }

    fn tri_body() -> TsplineBody {
        let mut cage = Cage::new();
        let v: Vec<_> = [(0.0, 0.0), (1.0, 0.0), (0.0, 1.0)]
            .iter()
            .map(|&(x, y)| cage.add_vertex(Point3::new(x, y, 0.0)).unwrap())
            .collect();
        cage.add_face(&v).unwrap();
        TsplineBody::new(
            context(),
            "tri",
            TsmSurface::primitive(),
            cage,
            Symmetry::none(),
        )
    }

    fn first_face(body: &TsplineBody) -> Entity {
        Entity::face(body.cage().faces().next().unwrap().id())
    }

    fn edge_between(body: &TsplineBody, a: CageVertexId, b: CageVertexId) -> Entity {
        let e = body.cage().find_edge(a.index(), b.index()).unwrap();
        Entity::edge(body.cage().edge_id(e).unwrap())
    }

    fn code(error: Option<TsplineError>) -> ErrorCode {
        error.expect("error").code()
    }

    fn translation(x: f64, y: f64, z: f64) -> Matrix4 {
        Matrix4::from_translation(Vector3::new(x, y, z))
    }

    #[test]
    fn component_mutators_fail_before_input_checks() {
        let (mut body, _) = grid_body(1, 1);
        let mut manager = Manager::new(ManagerOwner::Component, false, vec![&mut body]);
        let (ok, error) = manager.edit_form(&EditFormInput::default());
        assert!(!ok);
        let error = error.expect("error");
        assert_eq!(error.code(), ErrorCode::BadApiCallError);
        assert!(error.message().contains("parametric"));
        let insert = FormInsertEdgeInput {
            edges: Vec::new(),
            ..FormInsertEdgeInput::new(vec![Entity::NULL], 0.5).unwrap()
        };
        let (edges, error) = manager.insert_edge(&insert);
        assert!(edges.is_empty());
        assert!(error.unwrap().message().contains("parametric"));
        let face = FormAddFaceInput {
            corners: Vec::new(),
        };
        assert!(manager.add_face(&face).0.is_none());
        let (vertices, error) = manager.insert_point(&FormInsertPointInput::new());
        assert!(vertices.is_empty());
        assert!(error.unwrap().message().contains("parametric"));
        assert!(!manager.subdivide(&FormSubdivideInput::default()).0);
    }

    #[test]
    fn get_related_entities_checks_inputs() {
        let (mut body, v) = grid_body(2, 2);
        let face = first_face(&body);
        let edge = edge_between(&body, v[0][0], v[0][1]);
        let serial = body.serial();
        let (other, _) = grid_body(1, 1);
        let foreign = first_face(&other);
        let manager = Manager::new(ManagerOwner::FormFeature, true, vec![&mut body]);
        let r = RelationshipType::Grow;
        for entities in [
            vec![],
            vec![face, edge],
            vec![Entity::body(serial)],
            vec![Entity::NULL],
            vec![foreign],
        ] {
            let error = manager
                .get_related_entities(&entities, r, None)
                .unwrap_err();
            assert_eq!(error.code(), ErrorCode::BadApiCallError, "{entities:?}");
        }
        let error = manager
            .get_related_entities_by_value(&[face], 15, None)
            .unwrap_err();
        assert_eq!(error.code(), ErrorCode::BadApiCallError);
        // A degenerate transform is refused.
        let flat = Matrix4::from_rows([
            [1.0, 1.0, 0.0, 0.0],
            [0.0, 0.0, 0.0, 0.0],
            [0.0, 0.0, 1.0, 0.0],
            [0.0, 0.0, 0.0, 1.0],
        ]);
        assert!(
            manager
                .get_related_entities(&[face], r, Some(&flat))
                .is_err()
        );
        // Grow returns the input plus the faces sharing a vertex with it (a
        // corner face of the 2 × 2 grid has three), not just the input.
        let grown = manager.get_related_entities(&[face], r, None).unwrap();
        assert_eq!(grown.len(), 4);
        assert_eq!(grown[0], face);
        // Invert returns the complement.
        let inverted = manager
            .get_related_entities(&[face], RelationshipType::Invert, None)
            .unwrap();
        assert_eq!(inverted.len(), 3);
        assert!(!inverted.contains(&face));
    }

    #[test]
    fn directional_relationships_use_the_transform_and_fall_back() {
        let (mut body, v) = grid_body(3, 3);
        let manager = Manager::new(ManagerOwner::FormFeature, true, vec![&mut body]);
        let centre = Entity::vertex(v[1][1]);
        let next = manager
            .get_related_entities(&[centre], RelationshipType::NextX, None)
            .unwrap();
        assert_eq!(next, vec![Entity::vertex(v[1][2])]);
        let rotated = Matrix4::rotation_about_unit_axis(std::f64::consts::FRAC_PI_2, Vector3::Z);
        let next = manager
            .get_related_entities(&[centre], RelationshipType::NextX, Some(&rotated))
            .unwrap();
        // The displacements are mapped by the transform: a quarter turn
        // takes the -Y neighbour onto +X.
        assert_eq!(next, vec![Entity::vertex(v[0][1])]);
        let corner = Entity::vertex(v[0][0]);
        let stuck = manager
            .get_related_entities(&[corner], RelationshipType::PreviousX, None)
            .unwrap();
        assert_eq!(stuck, vec![corner]);
    }

    #[test]
    fn has_consistent_orientation_is_fallible() {
        let (mut body, _) = grid_body(2, 1);
        let faces: Vec<Entity> = body.cage().faces().map(|f| Entity::face(f.id())).collect();
        let edge = Entity::edge(body.cage().edges().next().unwrap().id());
        let manager = Manager::new(ManagerOwner::Component, false, vec![&mut body]);
        // Non-mutating: no owner gate.
        assert_eq!(manager.has_consistent_orientation(&faces), Ok(true));
        assert_eq!(
            manager.has_consistent_orientation(&[]).unwrap_err().code(),
            ErrorCode::BadApiCallError
        );
        assert_eq!(
            manager
                .has_consistent_orientation(&[edge])
                .unwrap_err()
                .code(),
            ErrorCode::BadApiCallError
        );
        let mut tri = tri_body();
        let tri_face = first_face(&tri);
        let manager = Manager::new(ManagerOwner::FormFeature, true, vec![&mut tri]);
        assert_eq!(manager.has_consistent_orientation(&[tri_face]), Ok(false));
    }

    #[test]
    fn edit_form_validates_transform_and_snap_direction() {
        let (mut body, _) = grid_body(1, 1);
        let serial = body.serial();
        let mut manager = Manager::new(ManagerOwner::FormFeature, true, vec![&mut body]);
        let entities = vec![Entity::body(serial)];
        for transform in [
            Matrix4::from_rows([
                [0.0, 0.0, 0.0, 0.0],
                [0.0, 0.0, 0.0, 0.0],
                [0.0, 0.0, 0.0, 0.0],
                [0.0, 0.0, 0.0, 1.0],
            ]),
            translation(f64::NAN, 0.0, 0.0),
            Matrix4::from_rows([
                [1.0, 0.0, 0.0, 0.0],
                [0.0, 1.0, 0.0, 0.0],
                [0.0, 0.0, 1.0, 0.0],
                [0.0, 0.0, 0.0, 0.0],
            ]),
        ] {
            let input = EditFormInput::new(entities.clone(), transform).unwrap();
            let (ok, error) = manager.edit_form(&input);
            assert!(!ok);
            assert_eq!(code(error), ErrorCode::BadApiCallError);
        }
        let mut input = EditFormInput::new(entities.clone(), Matrix4::IDENTITY).unwrap();
        input.snap_direction = Some(Matrix4::from_rows([
            [2.0, 0.0, 0.0, 0.0],
            [0.0, 2.0, 0.0, 0.0],
            [0.0, 0.0, 2.0, 0.0],
            [0.0, 0.0, 0.0, 1.0],
        ]));
        assert_eq!(
            code(manager.edit_form(&input).1),
            ErrorCode::BadApiCallError
        );
        let mut input = EditFormInput::new(entities, Matrix4::IDENTITY).unwrap();
        input.snap_direction = Some(translation(1.0, 2.0, 3.0));
        assert!(manager.edit_form(&input).0);
    }

    #[test]
    fn edit_form_moves_vertices_once_and_bodies_per_entry() {
        let (mut body, v) = grid_body(1, 1);
        let serial = body.serial();
        let face = first_face(&body);
        let edge = edge_between(&body, v[0][0], v[0][1]);
        {
            let mut manager = Manager::new(ManagerOwner::FormFeature, true, vec![&mut body]);
            // The face and an edge of it: each vertex moves once.
            let input =
                EditFormInput::new(vec![face, edge, face], translation(0.0, 0.0, 1.0)).unwrap();
            assert!(manager.edit_form(&input).0);
        }
        assert!(body.cage().vertices().all(|x| x.position().z == 1.0));
        {
            // A body listed twice moves twice.
            let mut manager = Manager::new(ManagerOwner::FormFeature, true, vec![&mut body]);
            let input = EditFormInput::new(
                vec![Entity::body(serial), Entity::body(serial)],
                translation(1.0, 0.0, 0.0),
            )
            .unwrap();
            assert!(manager.edit_form(&input).0);
        }
        assert_eq!(
            body.vertex(v[0][0]).unwrap().position(),
            Point3::new(2.0, 0.0, 1.0)
        );
        // The whole edit is one undo step.
        assert!(body.undo());
        assert_eq!(
            body.vertex(v[0][0]).unwrap().position(),
            Point3::new(0.0, 0.0, 1.0)
        );
    }

    #[test]
    fn edit_form_extrudes_and_rolls_back_on_failure() {
        let (mut body, _) = grid_body(1, 1);
        let face = first_face(&body);
        {
            let mut manager = Manager::new(ManagerOwner::FormFeature, true, vec![&mut body]);
            let mut input = EditFormInput::new(vec![face], translation(0.0, 0.0, 2.0)).unwrap();
            input.is_extrude = true;
            assert!(manager.edit_form(&input).0);
        }
        assert_eq!(body.cage().face_count(), 5);
        assert_eq!(body.cage().vertex_count(), 8);
        assert_eq!(body.bounding_box().unwrap().max().z, 2.0);
        assert!(body.undo());
        assert_eq!(body.cage().face_count(), 1);
        // A transform that overflows the cage fails and leaves it unchanged.
        let before = body.cage().snapshot();
        let face = first_face(&body);
        {
            let mut manager = Manager::new(ManagerOwner::FormFeature, true, vec![&mut body]);
            let huge = Matrix4::from_rows([
                [1e308, 0.0, 0.0, 1e308],
                [0.0, 1.0, 0.0, 0.0],
                [0.0, 0.0, 1.0, 0.0],
                [0.0, 0.0, 0.0, 1.0],
            ]);
            let mut input = EditFormInput::new(vec![face], huge).unwrap();
            input.is_extrude = true;
            let (ok, error) = manager.edit_form(&input);
            assert!(!ok);
            assert_eq!(code(error), ErrorCode::BadApiCallError);
        }
        assert_eq!(*body.cage(), before);
    }

    #[test]
    fn edit_form_soft_modification_moves_the_region_by_falloff() {
        let (mut body, v) = grid_body(4, 1);
        {
            let mut manager = Manager::new(ManagerOwner::FormFeature, true, vec![&mut body]);
            let mut input =
                EditFormInput::new(vec![Entity::vertex(v[0][0])], translation(0.0, 0.0, 1.0))
                    .unwrap();
            assert!(input.set_soft_modification_distance(2.0));
            assert!(manager.edit_form(&input).0);
        }
        assert_eq!(body.vertex(v[0][0]).unwrap().position().z, 1.0);
        // One edge away at distance 2: the curve at t = 0.5 is 0.25.
        assert!((body.vertex(v[0][1]).unwrap().position().z - 0.25).abs() < 1e-12);
        assert_eq!(body.vertex(v[0][3]).unwrap().position().z, 0.0);
    }

    #[test]
    fn edit_form_conjugates_proxy_entries() {
        let (mut body, v) = grid_body(1, 1);
        let rotation = Matrix4::rotation_about_unit_axis(std::f64::consts::FRAC_PI_2, Vector3::Z);
        let occurrence = body.design().add_occurrence(rotation).unwrap();
        {
            let mut manager = Manager::new(ManagerOwner::FormFeature, true, vec![&mut body]);
            let vertex = Entity::vertex(v[0][0]).in_occurrence(occurrence);
            let input = EditFormInput::new(vec![vertex], translation(1.0, 0.0, 0.0)).unwrap();
            assert!(manager.edit_form(&input).0);
        }
        let p = body.vertex(v[0][0]).unwrap().position();
        assert!(p.x.abs() < 1e-12 && (p.y + 1.0).abs() < 1e-12);
    }

    #[test]
    fn edit_form_rejects_foreign_and_stale_entities() {
        let (mut body, _) = grid_body(1, 1);
        let (other, _) = grid_body(1, 1);
        let foreign = first_face(&other);
        let mut manager = Manager::new(ManagerOwner::FormFeature, true, vec![&mut body]);
        let input = EditFormInput::new(vec![foreign], Matrix4::IDENTITY).unwrap();
        assert_eq!(
            code(manager.edit_form(&input).1),
            ErrorCode::BadApiCallError
        );
        let input = EditFormInput::new(vec![Entity::NULL], Matrix4::IDENTITY).unwrap();
        assert_eq!(
            code(manager.edit_form(&input).1),
            ErrorCode::InternalValidationError
        );
    }

    #[test]
    fn edit_form_snaps_moved_vertices() {
        #[derive(Debug)]
        struct Floor;
        impl SnapTarget for Floor {
            fn kind(&self) -> ops::SnapKind {
                ops::SnapKind::BRep
            }
            fn closest_point(&self, q: Point3) -> Option<(Point3, Vector3)> {
                Some((Point3::new(q.x, q.y, 5.0), Vector3::Z))
            }
        }
        let floor = Floor;
        let (mut body, v) = grid_body(1, 1);
        {
            let mut manager = Manager::new(ManagerOwner::FormFeature, true, vec![&mut body])
                .with_snap_targets(vec![&floor]);
            let mut input =
                EditFormInput::new(vec![Entity::vertex(v[0][0])], translation(0.0, 0.0, 1.0))
                    .unwrap();
            input.is_object_snap = true;
            assert!(manager.edit_form(&input).0);
        }
        assert_eq!(body.vertex(v[0][0]).unwrap().position().z, 5.0);
        assert_eq!(body.vertex(v[1][1]).unwrap().position().z, 0.0);
    }

    #[test]
    fn insert_edge_returns_the_new_edges() {
        let (mut body, v) = grid_body(3, 2);
        let chain: Vec<Entity> = (0..3)
            .map(|i| edge_between(&body, v[1][i], v[1][i + 1]))
            .collect();
        let before = body.cage().face_count();
        {
            let mut manager = Manager::new(ManagerOwner::FormFeature, true, vec![&mut body]);
            let mut input = FormInsertEdgeInput::new(chain.clone(), 0.5).unwrap();
            input.insertion_side = FormEdgeInsertionSide::Both;
            let (edges, error) = manager.insert_edge(&input);
            assert!(error.is_none(), "{error:?}");
            // Eight split-off rail pieces and six inserted edges.
            assert_eq!(edges.len(), 14);
            for e in &edges {
                assert!(!chain.contains(e));
            }
        }
        assert_eq!(body.cage().face_count(), before + 6);
        assert!(body.undo());
        assert_eq!(body.cage().face_count(), before);
    }

    #[test]
    fn insert_edge_checks_mode_chain_and_ownership() {
        let (mut body, v) = grid_body(2, 2);
        let a = edge_between(&body, v[0][0], v[0][1]);
        let far = edge_between(&body, v[2][1], v[2][2]);
        let (other, ov) = grid_body(1, 1);
        let foreign = edge_between(&other, ov[0][0], ov[0][1]);
        body.cage_mut().set_edge_immobilized(
            match a.target {
                EntityTarget::Edge(id) => id.index(),
                _ => unreachable!(),
            },
            true,
        );
        let mut manager = Manager::new(ManagerOwner::FormFeature, true, vec![&mut body]);
        // Simple mode refuses the immobilized edge; exact mode does not.
        let input = FormInsertEdgeInput::new(vec![a], 0.5).unwrap();
        assert_eq!(
            code(manager.insert_edge(&input).1),
            ErrorCode::BadApiCallError
        );
        let mut exact = FormInsertEdgeInput::new(vec![a], 0.5).unwrap();
        exact.insertion_mode = FormInsertionMode::Exact;
        // Exact mode: the distance must be inside (-1, 1).
        exact.distance = 1.0;
        assert_eq!(
            code(manager.insert_edge(&exact).1),
            ErrorCode::BadApiCallError
        );
        exact.distance = 0.5;
        assert!(manager.insert_edge(&exact).1.is_none());
        // Two disconnected edges do not lie on one loop.
        let input = FormInsertEdgeInput::new(vec![far, foreign], 0.5).unwrap();
        assert_eq!(
            code(manager.insert_edge(&input).1),
            ErrorCode::BadApiCallError
        );
        let (vv, _) = (v[2][0], v[2][2]);
        let disconnected =
            FormInsertEdgeInput::new(vec![far, edge_between_body(&manager, vv)], 0.5).unwrap();
        assert_eq!(
            code(manager.insert_edge(&disconnected).1),
            ErrorCode::BadApiCallError
        );
        // The raw setters refuse values outside 0..1.
        let mut input = FormInsertEdgeInput::new(vec![far], 0.5).unwrap();
        assert!(!input.set_insertion_mode_value(2));
        assert!(!input.set_insertion_side_value(-1));
        assert!(input.set_insertion_side_value(1));
    }

    fn edge_between_body(manager: &Manager<'_>, vertex: CageVertexId) -> Entity {
        let body = manager.bodies().next().unwrap();
        let e = body.vertex(vertex).unwrap().edges()[0];
        Entity::edge(e)
    }

    #[test]
    fn add_face_resolves_every_corner_first() {
        let (mut body, v) = grid_body(1, 1);
        let (other, ov) = grid_body(1, 1);
        let before = body.cage().snapshot();
        let mut manager = Manager::new(ManagerOwner::FormFeature, true, vec![&mut body]);
        // Mixed corners on the open top side, walking the top edge the way
        // its face does: the new face keeps its own edge beside it.
        let input = FormAddFaceInput::new(vec![
            FaceCorner::Vertex(v[1][1]),
            FaceCorner::Vertex(v[1][0]),
            FaceCorner::Point(Point3::new(0.0, 2.0, 0.0)),
            FaceCorner::Point(Point3::new(1.0, 2.0, 0.0)),
        ])
        .unwrap();
        let (face, error) = manager.add_face(&input);
        assert!(error.is_none(), "{error:?}");
        assert!(face.is_some());
        // Nothing is reversed or refused for the winding.
        let body_ref = manager.bodies().next().unwrap();
        assert_eq!(body_ref.cage().face_count(), 2);
        assert!(body_ref.cage().edges().all(|e| e.faces().len() <= 2));
        // Refusals leave the cage unchanged.
        let snapshot = body_ref.cage().snapshot();
        for corners in [
            vec![
                FaceCorner::Vertex(v[0][0]),
                FaceCorner::Vertex(v[0][0]),
                FaceCorner::Point(Point3::new(5.0, 5.0, 0.0)),
            ],
            vec![
                FaceCorner::Vertex(ov[0][0]),
                FaceCorner::Vertex(ov[0][1]),
                FaceCorner::Point(Point3::new(5.0, 5.0, 0.0)),
            ],
            vec![
                FaceCorner::Vertex(v[0][0]),
                FaceCorner::Point(Point3::new(f64::NAN, 0.0, 0.0)),
                FaceCorner::Point(Point3::new(5.0, 5.0, 0.0)),
            ],
            vec![
                FaceCorner::Vertex(v[0][0]),
                FaceCorner::Point(Point3::new(5.0, 5.0, 0.0)),
                FaceCorner::Point(Point3::new(5.0, 5.0, 0.0)),
            ],
        ] {
            let input = FormAddFaceInput::new(corners).unwrap();
            let (face, error) = manager.add_face(&input);
            assert!(face.is_none());
            assert_eq!(code(error), ErrorCode::BadApiCallError);
            assert_eq!(*manager.bodies().next().unwrap().cage(), snapshot);
        }
        drop(manager);
        assert_ne!(*body.cage(), before);
        drop(other);
    }

    #[test]
    fn insert_point_input_validates_each_addition() {
        let (mut body, v) = grid_body(1, 3);
        let bottom = edge_between(&body, v[0][0], v[0][1]);
        let top = edge_between(&body, v[1][0], v[1][1]);
        let side = edge_between(&body, v[0][0], v[1][0]);
        let (other, ov) = grid_body(1, 1);
        let foreign = edge_between(&other, ov[0][0], ov[0][1]);
        let mut manager = Manager::new(ManagerOwner::FormFeature, true, vec![&mut body]);
        let mut input = FormInsertPointInput::new();
        // Fractions at the bounds are refused.
        assert!(!input.add_edge_point_at_fraction(&manager, &bottom, 1e-6).0);
        assert!(
            !input
                .add_edge_point_at_fraction(&manager, &bottom, f64::NAN)
                .0
        );
        assert!(input.add_edge_point_at_fraction(&manager, &bottom, 0.5).0);
        // Another body: refused; the earlier entry stays.
        assert!(!input.add_edge_point_at_fraction(&manager, &foreign, 0.5).0);
        assert_eq!(input.locations().len(), 1);
        assert!(
            input
                .add_edge_point(&manager, &top, Point3::new(0.25, 1.0, 0.0))
                .0
        );
        // A recorded edge other than the first is refused; the first closes.
        assert!(!input.add_edge_point_at_fraction(&manager, &top, 0.5).0);
        assert!(input.add_edge_point_at_fraction(&manager, &bottom, 0.5).0);
        assert_eq!(input.locations().len(), 3);
        // A mode change empties the input; the same mode keeps it.
        input.set_insertion_mode(FormInsertionMode::Simple);
        assert_eq!(input.locations().len(), 3);
        input.set_insertion_mode(FormInsertionMode::Exact);
        assert!(input.locations().is_empty());
        // Exact mode: one edge location, no vertices.
        assert!(input.add_edge_point_at_fraction(&manager, &bottom, 0.5).0);
        assert!(!input.add_edge_point_at_fraction(&manager, &top, 0.5).0);
        assert!(!input.add_vertex(&manager, &Entity::vertex(v[2][0])).0);
        assert!(input.set_parallel_edge(&manager, &side).0);
        // insertPoint with a parallel edge off the ring is code 3 and leaves
        // the cage unchanged.
        let snapshot = manager.bodies().next().unwrap().cage().snapshot();
        let (vertices, error) = manager.insert_point(&input);
        assert!(vertices.is_empty());
        assert_eq!(code(error), ErrorCode::BadApiCallError);
        assert_eq!(*manager.bodies().next().unwrap().cage(), snapshot);
        drop(other);
    }

    #[test]
    fn add_edge_point_projects_onto_the_smooth_curve_or_the_box_segment() {
        let (mut body, v) = grid_body(3, 1);
        let bottom = edge_between(&body, v[0][1], v[0][2]);
        let EntityTarget::Edge(id) = bottom.target else {
            unreachable!()
        };
        let curve = body.edge_smooth_geometry(id).expect("an edge curve");
        let range = curve.parameter_range();
        let mid = curve.eval_at(range.start + 0.3 * (range.end - range.start), 0)[0];
        let on_curve = Point3::new(mid[0], mid[1], mid[2]);
        for mode in [
            DisplayMode::ControlFrameAndSmooth,
            DisplayMode::ControlFrameOnly,
        ] {
            body.set_display_mode(mode);
            let manager = Manager::new(ManagerOwner::FormFeature, true, vec![&mut body]);
            // A point beyond an end clamps to the end and is refused.
            let mut input = FormInsertPointInput::new();
            let (ok, error) = input.add_edge_point(&manager, &bottom, Point3::new(9.0, 0.0, 0.0));
            assert!(!ok);
            assert_eq!(code(error), ErrorCode::BadApiCallError);
            // A point on the smooth curve: its curve parameter in the smooth
            // display states, the chord projection in the box state.
            let mut input = FormInsertPointInput::new();
            assert!(input.add_edge_point(&manager, &bottom, on_curve).0);
            let InsertPointLocation::Fraction { fraction, .. } = input.locations()[0] else {
                unreachable!()
            };
            let expected = if mode == DisplayMode::ControlFrameOnly {
                on_curve.x - 1.0
            } else {
                0.3
            };
            assert!((fraction - expected).abs() < 1e-6, "{mode:?}: {fraction}");
        }
    }

    #[test]
    fn insert_point_simple_and_exact_execute() {
        let (mut body, v) = grid_body(1, 3);
        let bottom = edge_between(&body, v[0][0], v[0][1]);
        let top = edge_between(&body, v[1][0], v[1][1]);
        {
            let mut manager = Manager::new(ManagerOwner::FormFeature, true, vec![&mut body]);
            let mut input = FormInsertPointInput::new();
            assert!(input.add_edge_point_at_fraction(&manager, &bottom, 0.5).0);
            assert!(input.add_edge_point_at_fraction(&manager, &top, 0.5).0);
            let (vertices, error) = manager.insert_point(&input);
            assert!(error.is_none(), "{error:?}");
            assert_eq!(vertices.len(), 2);
        }
        assert_eq!(body.cage().face_count(), 4);
        assert!(body.undo());
        let bottom = edge_between(&body, v[0][0], v[0][1]);
        {
            let mut manager = Manager::new(ManagerOwner::FormFeature, true, vec![&mut body]);
            let mut input = FormInsertPointInput::new();
            input.set_insertion_mode(FormInsertionMode::Exact);
            assert!(input.add_edge_point_at_fraction(&manager, &bottom, 0.25).0);
            let (vertices, error) = manager.insert_point(&input);
            assert!(error.is_none(), "{error:?}");
            assert_eq!(vertices.len(), 1);
        }
        // The exact insertion cut the whole ring: 3 faces became 6.
        assert_eq!(body.cage().face_count(), 6);
    }

    #[test]
    fn subdivide_splits_and_checks_counts() {
        let (mut body, _) = grid_body(2, 1);
        let faces: Vec<Entity> = body.cage().faces().map(|f| Entity::face(f.id())).collect();
        {
            let mut manager = Manager::new(ManagerOwner::FormFeature, true, vec![&mut body]);
            let bad = FormSubdivideInput {
                faces: faces.clone(),
                length_face_count: 1,
                width_face_count: 1,
                ..FormSubdivideInput::default()
            };
            assert_eq!(code(manager.subdivide(&bad).1), ErrorCode::BadApiCallError);
            let input = FormSubdivideInput::new(faces.clone(), 2, 3).unwrap();
            let (ok, error) = manager.subdivide(&input);
            assert!(ok, "{error:?}");
        }
        assert_eq!(body.cage().face_count(), 12);
        assert!(
            body.cage()
                .edges()
                .all(|e| (1..=2).contains(&e.faces().len()))
        );
        assert!(body.undo());
        assert_eq!(body.cage().face_count(), 2);
        // The stale handles of the undone subdivision no longer resolve, but
        // the original faces do again.
        let mut tri = tri_body();
        let face = first_face(&tri);
        let mut manager = Manager::new(ManagerOwner::FormFeature, true, vec![&mut tri]);
        let one = FormSubdivideInput {
            faces: vec![face],
            length_face_count: 1,
            width_face_count: 0,
            ..FormSubdivideInput::default()
        };
        assert_eq!(code(manager.subdivide(&one).1), ErrorCode::BadApiCallError);
        let two = FormSubdivideInput {
            length_face_count: 2,
            ..one
        };
        assert!(manager.subdivide(&two).0);
        assert_eq!(manager.bodies().next().unwrap().cage().face_count(), 3);
    }

    #[test]
    fn subdivide_face_collection_rules() {
        let (mut body, _) = grid_body(1, 1);
        let face = first_face(&body);
        let (other, _) = grid_body(1, 1);
        let foreign = first_face(&other);
        let mut manager = Manager::new(ManagerOwner::FormFeature, true, vec![&mut body]);
        let input = |faces| FormSubdivideInput {
            faces,
            length_face_count: 2,
            width_face_count: 1,
            ..FormSubdivideInput::default()
        };
        assert_eq!(
            code(manager.subdivide(&input(vec![])).1),
            ErrorCode::BadApiCallError
        );
        assert_eq!(
            code(manager.subdivide(&input(vec![foreign])).1),
            ErrorCode::BadApiCallError
        );
        // Subdivide once; the original face handle is then deleted: code 4.
        assert!(manager.subdivide(&input(vec![face])).0);
        assert_eq!(
            code(manager.subdivide(&input(vec![face])).1),
            ErrorCode::UnderlyingObjectDeletedError
        );
        // Object snap with exact insertion is refused.
        let fresh = Entity::face(
            manager
                .bodies()
                .next()
                .unwrap()
                .cage()
                .faces()
                .next()
                .unwrap()
                .id(),
        );
        let mut exact = input(vec![fresh]);
        exact.insertion_mode = FormInsertionMode::Exact;
        exact.is_object_snap = true;
        assert_eq!(
            code(manager.subdivide(&exact).1),
            ErrorCode::BadApiCallError
        );
        drop(other);
    }

    #[test]
    fn subdivide_input_factory_rules() {
        let face = Entity::face(Cage::new().face_id(0).unwrap_or_else(|| {
            let mut c = Cage::new();
            let v: Vec<_> = (0..3)
                .map(|i| {
                    c.add_vertex(Point3::new(i as f64, (i % 2) as f64, 0.0))
                        .unwrap()
                })
                .collect();
            c.add_face(&v).unwrap()
        }));
        assert!(FormSubdivideInput::new(Vec::new(), 1, 1).is_err());
        assert!(FormSubdivideInput::new(vec![face], 0, 1).is_err());
        assert!(FormSubdivideInput::new(vec![face], 1, 9).is_err());
        let mut input = FormSubdivideInput::new(vec![face], 2, 3).expect("ok");
        assert_eq!(input.insertion_mode, FormInsertionMode::Simple);
        assert!(!input.set_length_face_count(9));
        assert!(input.set_width_face_count(8));
    }

    #[test]
    fn soft_modification_setter_rules() {
        let mut input = EditFormInput::default();
        assert!(!input.is_soft_modification());
        assert!(!input.set_soft_modification_distance(0.0));
        assert!(!input.set_soft_modification_distance(f64::NAN));
        assert!(input.set_soft_modification_distance(2.5));
        assert!(input.is_soft_modification());
        assert!(!input.set_soft_modification_face_count(0));
        assert!(input.set_soft_modification_face_count(3));
        assert!(!input.set_soft_modification_rectangular_face_count(2, 0));
        assert!(input.set_soft_modification_rectangular_face_count(2, 3));
        assert!(!input.set_is_soft_modification(true));
        assert!(input.set_is_soft_modification(false));
        assert!(!input.is_soft_modification());
        assert!(!input.set_soft_modification_weight(1.0001));
        assert!(input.set_soft_modification_weight(-1.0));
    }

    #[test]
    fn edit_form_input_factory_rejects_empty_entities() {
        let error = EditFormInput::new(Vec::new(), Matrix4::IDENTITY).expect_err("empty");
        assert_eq!(error.code(), ErrorCode::BadApiCallError);
        assert!(FormInsertEdgeInput::new(Vec::new(), 0.0).is_err());
        assert!(FormAddFaceInput::new(vec![FaceCorner::Point(Point3::ORIGIN); 2]).is_err());
    }
}
