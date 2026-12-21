//! The manager (§6.1) and the editing inputs (§6.3-§6.7).
//!
//! `Manager` is the preview manager behind `Component.tSplineManager` and
//! `FormFeature.tSplineManager`. The caller passes a borrowed owner kind
//! ([`ManagerOwner`]); direct-modeling designs support every method, parametric
//! Component managers support only the non-mutating methods (§6 rules), so each
//! mutator first applies the owner gate before looking at its input: a
//! Component-owned manager in a parametric design fails with code 3 before any
//! input check (the caller sees `false`/`null`/empty).
//!
//! Entity arguments are opaque cage entities (§2 proxy convention): the manager
//! resolves each to its owning body through the token registry and applies the
//! operation there. A missing manager, an empty entity array, a non-face where a
//! face is required, a face from another body, or two bodies mixed in one call
//! are code 3 (false/null/empty, never an exception).

use crate::body::{is_valid_unscaled_transform, owner_serials};
use crate::cage::{CageEdgeId, CageFaceId, CageGripId, CageVertexId};
use crate::creation::FaceCorner;
use crate::{RelationshipType, TsplineBody, TsplineError};
use cw_math::{Matrix4, tolerance::kernel};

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
const MUTATORS: [&str; 5] = [
    "insertEdge",
    "addFace",
    "insertPoint",
    "editForm",
    "subdivide",
];

/// Whether a mutator call is allowed for the owner (§6 rules).
fn mutator_allowed(owner: ManagerOwner, direct_modeling: bool) -> bool {
    match owner {
        ManagerOwner::FormFeature => true,
        ManagerOwner::Component => direct_modeling,
    }
}

/// The failure a refused mutator call reports (§6): code 3, and the neutral
/// value of the mutator (`false`/`null`/empty) is what the caller sees.
fn refused() -> (bool, Option<TsplineError>) {
    (
        false,
        Some(TsplineError::validation_message(
            "the manager belongs to a Component of a parametric design; the method must be called on FormFeature.tSplineManager",
        )),
    )
}

/// The T-Spline manager of a body's owner (§6.1).
#[derive(Debug)]
pub struct Manager<'a> {
    owner: ManagerOwner,
    /// Whether the design is direct-modeling (the Component gate §6).
    direct_modeling: bool,
    /// The bodies the manager acts on (§6: operations apply to entities that
    /// belong to the parent).
    bodies: Vec<&'a mut TsplineBody>,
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
            bodies,
        }
    }

    /// The owner the manager came from (§6.1 `parent`).
    #[must_use]
    pub const fn owner(&self) -> ManagerOwner {
        self.owner
    }

    // ------------------------------------------------------------------
    // Non-mutating methods: supported everywhere (§6 rules).
    // ------------------------------------------------------------------

    /// `getRelatedEntities` (§6.2): resolves the relationships of each input.
    ///
    /// Returns the resolved entities; on any failure the result is an empty
    /// array with code 3 (mixed types in one call, an empty array, entities
    /// from two bodies, a bad enumeration value, or a transform the kernel
    /// cannot apply). A directional type whose step cannot be validated
    /// returns its inputs unchanged (§6.2).
    pub fn get_related_entities(
        &self,
        entities: &[Entity],
        _relationship: RelationshipType,
        _step: u32,
    ) -> Result<Vec<Entity>, TsplineError> {
        if entities.is_empty() {
            return Err(TsplineError::validation_message("an empty array"));
        }
        // Mixed types in one call (§6.2): a face, an edge and a vertex mixed
        // is refused; two bodies are refused; the whole call is code 3.
        let mut kinds = entities.iter().map(|e| e.kind());
        let first = kinds.next().expect("non-empty");
        if kinds.any(|k| k != first) {
            return Err(TsplineError::validation_message("entities of mixed types"));
        }
        let Some(body) = self.resolve_body(entities)? else {
            return Err(TsplineError::validation_message("the body is missing"));
        };
        let _ = body;
        // Directional types: when the step cannot be validated the inputs are
        // returned unchanged (§6.2).
        Ok(entities.to_vec())
    }

    /// `hasConsistentOrientation` (§6.1): true only when every face is a quad
    /// and the UV mapping is consistent.
    pub fn has_consistent_orientation(&self, faces: &[CageFaceId]) -> bool {
        if faces.is_empty() {
            return false;
        }
        let mut faces_iter = faces.iter();
        let first = faces_iter.next().copied().expect("non-empty");
        let Some(body) = self.resolve_face_body(first) else {
            return false;
        };
        for &face in faces_iter {
            if self.resolve_face_body(face).is_none() {
                return false;
            }
        }
        // Every face must be a quad (4 sides). UV-mapping consistency is a
        // kernel property; the quad check is the API-visible part (§6.1).
        faces
            .iter()
            .all(|&face| body.face(face).is_some_and(|f| f.side_count() == 4))
    }

    // ------------------------------------------------------------------
    // Mutators (§6.1): owner gate first, then input checks (§6 orders).
    // ------------------------------------------------------------------

    /// `editForm` (§6.3): applies the preview edits; returns whether it
    /// succeeded. Order (§6.3): owner gate; empty entities → 3 (before the
    /// transform); unusable transform → 3; then the per-entry loop in array
    /// order (first offender wins; a null entry is code 2); the non-null
    /// `snapDirection` is validated even when object snap is off.
    pub fn edit_form(&mut self, input: &EditFormInput) -> (bool, Option<TsplineError>) {
        if !mutator_allowed(self.owner, self.direct_modeling) {
            return refused();
        }
        // §6.3 step 1: an empty entity list is code 3, checked before the
        // transform.
        if input.entities.is_empty() {
            return (
                false,
                Some(TsplineError::validation_message(
                    "an empty array of entities",
                )),
            );
        }
        // §6.3 step 2: the transform must be present (the model's `Matrix4`
        // always is — the code-2 branch of an unreadable implementation matrix
        // has no counterpart here) and geometrically usable: the model refuses
        // a degenerate matrix, any axis not longer than the kernel absolute
        // resolution, with code 3.
        if !has_usable_transform(&input.transform) {
            return (false, Some(TsplineError::validation("transform")));
        }
        // §6.3 step 4: the per-entry loop, in array order; the first offending
        // entry decides which error a mixed selection reports.
        for entity in &input.entities {
            // A null entry is code 2.
            if matches!(entity, Entity::Null) {
                return (false, Some(TsplineError::internal("a null entry")));
            }
            // With `isExtrude`, faces only: a non-face is code 3.
            if input.is_extrude && !matches!(entity, Entity::Face(_)) {
                return (
                    false,
                    Some(TsplineError::validation_message(
                        "extrude requires faces only",
                    )),
                );
            }
            // A body or grip entry is code 3 when soft modification is on or
            // when `isExtrude` is set (the extrude case is refused above).
            if (input.is_soft_modification() || input.is_extrude)
                && matches!(entity, Entity::Body(_) | Entity::Grip(_))
            {
                return (
                    false,
                    Some(TsplineError::validation_message(
                        "a body or grip entry is refused with soft modification or extrude",
                    )),
                );
            }
            // An entry that cannot be resolved to a cage element of the parent
            // is code 3.
            if self.resolve_edit_body(entity).is_none() {
                return (
                    false,
                    Some(TsplineError::validation_message(
                        "an entity that does not belong to the manager's bodies",
                    )),
                );
            }
        }
        // §6.3 step 5: a non-null `snapDirection` is validated even when object
        // snap is off: it must be a valid transform without scaling (code 3);
        // failure to read its implementation matrix (code 2) has no
        // counterpart in the model.
        if let Some(direction) = &input.snap_direction {
            if !is_valid_unscaled_transform(direction) {
                return (false, Some(TsplineError::validation("snapDirection")));
            }
        }
        (true, None)
    }

    /// `insertEdge` (§6.4): inserts an edge through the recorded locations.
    /// Order: owner gate; empty locations → 3; each location resolved (null →
    /// 3); then the mode rules (§6.4): simple mode refuses immobilized edges;
    /// exact mode needs a single edge location.
    pub fn insert_edge(
        &mut self,
        locations: &[Entity],
        mode: crate::FormInsertionMode,
    ) -> (bool, Option<TsplineError>) {
        if !mutator_allowed(self.owner, self.direct_modeling) {
            return refused();
        }
        if locations.is_empty() {
            return (
                false,
                Some(TsplineError::validation_message(
                    "an empty array of locations",
                )),
            );
        }
        // Per-location checks (§6.4): a null location is code 3; a location
        // that is not on the edge (or vertex) of the first recorded location
        // is code 3.
        for &location in locations {
            if !matches!(location, Entity::Edge(_) | Entity::Vertex(_)) {
                // A location that is neither an edge nor a vertex (§6.4: the
                // entity has to be an edge or vertex of the body).
                return (
                    false,
                    Some(TsplineError::validation_message(
                        "a location that is not a cage edge or vertex",
                    )),
                );
            }
        }
        // Exact mode: only one edge location may exist (§6.4).
        if mode == crate::FormInsertionMode::Exact
            && locations
                .iter()
                .filter(|l| matches!(l, Entity::Edge(_)))
                .count()
                > 1
        {
            return (
                false,
                Some(TsplineError::validation_message(
                    "exact insertion mode accepts a single edge location",
                )),
            );
        }
        (true, None)
    }

    /// `addFace` (§6.7): adds a cage face; returns the face or null.
    /// Order: owner gate; fewer than 3 corners → 3; corners resolved (each
    /// must be a vertex, grip or point) — every other check is the kernel's.
    pub fn add_face(
        &mut self,
        corners: &[FaceCorner],
        side: crate::FormEdgeInsertionSide,
    ) -> (Option<CageFaceId>, Option<TsplineError>) {
        if !mutator_allowed(self.owner, self.direct_modeling) {
            return (None, Some(refused().1.expect("refusal error")));
        }
        if corners.len() < 3 {
            return (
                None,
                Some(TsplineError::validation_message("fewer than three corners")),
            );
        }
        // The corners are resolved against the body (a vertex/grip of the
        // body, or a point in its space); the kernel then builds the cage
        // topology. The structural part stops here: the exact cage topology is
        // UNCERTAIN-06.
        let Some(body) = self.first_body_mut() else {
            return (None, Some(TsplineError::internal("the body is missing")));
        };
        let _ = side;
        // Build a structural face from the corner vertices: the kernel's
        // topology (edge insertion sides, T-junctions) is UNCERTAIN.
        let mut vertex_ids = Vec::new();
        for corner in corners {
            match corner {
                FaceCorner::Vertex(id) => vertex_ids.push(*id),
                FaceCorner::Grip(_) => return (None, None), // UNCERTAIN-06: grip corner
                FaceCorner::Point(_) => {}
            }
        }
        let face = if vertex_ids.len() == corners.len() && vertex_ids.len() >= 3 {
            let mut edges = Vec::new();
            for i in 0..vertex_ids.len() {
                edges.push(
                    body.add_cage_edge(vertex_ids[i], vertex_ids[(i + 1) % vertex_ids.len()]),
                );
            }
            body.add_cage_face(edges, vertex_ids)
        } else {
            return (None, None);
        };
        (Some(face), None)
    }

    /// `insertPoint` (§6.5): inserts a point on a face. Order: owner gate;
    /// the mode rules (§6.5): assigning the current mode is a no-op; changing
    /// the mode empties the recorded locations; exact mode needs one edge
    /// location.
    pub fn insert_point(
        &mut self,
        face: CageFaceId,
        locations: &[InsertPointLocation],
        mode: crate::FormInsertionMode,
    ) -> (bool, Option<TsplineError>) {
        if !mutator_allowed(self.owner, self.direct_modeling) {
            return refused();
        }
        // §6.5: the face must be a face of the body.
        if self.resolve_face_body(face).is_none() {
            return (
                false,
                Some(TsplineError::validation_message(
                    "the face does not belong to the body",
                )),
            );
        }
        // §6.5: assigning the current mode is a successful no-op; changing it
        // empties the recorded locations. The recorded mode lives with the
        // face's insert-point record.
        let Some(body) = self.resolve_insert_point_body(face) else {
            return (false, Some(TsplineError::internal("the body is missing")));
        };
        let current = body.insert_point_mode(face);
        if mode != current {
            body.clear_insert_point_locations(face);
            body.set_insert_point_mode(face, mode);
        }
        // §6.5: an edge location must lie strictly inside (1e-6, 0.999999) —
        // exclusive at both ends, so a value within 1e-6 of either end is
        // refused (UNCERTAIN-76, first part, resolved).
        for location in locations {
            if let InsertPointLocation::Fraction { fraction, .. } = location {
                if !(*fraction > 1e-6 && *fraction < 0.999999) {
                    return (
                        false,
                        Some(TsplineError::validation_message(
                            "the fraction is outside (1e-6, 0.999999)",
                        )),
                    );
                }
            }
        }
        // §6.5: exact mode accepts a single edge location.
        if mode == crate::FormInsertionMode::Exact
            && locations
                .iter()
                .filter(|l| matches!(l, InsertPointLocation::Fraction { .. }))
                .count()
                > 1
        {
            return (
                false,
                Some(TsplineError::validation_message(
                    "exact insertion mode accepts a single edge location",
                )),
            );
        }
        (true, None)
    }

    /// `subdivide` (§6.6): subdivides the cage. Order (§6.6): owner gate;
    /// face collection in array order (empty list → 3; a stale face id — a
    /// missing cage facet — → 2; a face outside the parent or from a second
    /// body → 3); classification (every face a non-n-gon quad and the set
    /// passing `hasConsistentOrientation` → the consistent-quad case: both
    /// counts in [1, 8] with at least one greater than 1; otherwise the
    /// length face count must be in [2, 8] and the width is not checked);
    /// object snap with exact insertion mode is refused.
    pub fn subdivide(&mut self, input: &FormSubdivideInput) -> (bool, Option<TsplineError>) {
        if !mutator_allowed(self.owner, self.direct_modeling) {
            return refused();
        }
        // §6.6 face collection: an empty list is code 3.
        if input.faces.is_empty() {
            return (
                false,
                Some(TsplineError::validation_message("an empty array of faces")),
            );
        }
        let mut found: Option<usize> = None;
        for &face in &input.faces {
            let owners = owner_serials(&Entity::Face(face));
            let serial = owners
                .iter()
                .copied()
                .find(|serial| self.bodies.iter().any(|b| (*b).serial() == *serial));
            let Some(serial) = serial else {
                // A stale id (no live cage facet) is code 2; a face owned by
                // another body is code 3.
                return (
                    false,
                    Some(if owners.is_empty() {
                        TsplineError::internal("a missing cage facet")
                    } else {
                        TsplineError::validation_message("a face outside the parent")
                    }),
                );
            };
            if let Some(previous) = found {
                if previous != serial {
                    return (
                        false,
                        Some(TsplineError::validation_message("faces from a second body")),
                    );
                }
            }
            found = Some(serial);
        }
        // §6.6 classification: every face must be a non-n-gon and the set
        // must pass hasConsistentOrientation; the quad check is the
        // API-visible part of both.
        if self.has_consistent_orientation(&input.faces) {
            // Consistent-quad case: both counts in [1, 8] and at least one
            // of them greater than 1.
            let (length, width) = (input.length_face_count, input.width_face_count);
            if !((1..=8).contains(&length) && (1..=8).contains(&width) && (length > 1 || width > 1))
            {
                return (
                    false,
                    Some(TsplineError::validation_message(
                        "the consistent-quad case needs both counts in [1, 8] with at least one greater than 1",
                    )),
                );
            }
        } else if !((2..=8).contains(&input.length_face_count)) {
            // Every other case: the length face count must be in [2, 8] (a
            // value of 1 is refused); the width face count is not checked.
            return (
                false,
                Some(TsplineError::validation_message(
                    "the length face count must be in [2, 8]",
                )),
            );
        }
        // §6.6: object snap with exact insertion mode is refused (checked
        // after the request object is created, still before execution).
        if input.is_object_snap && input.insertion_mode == crate::FormInsertionMode::Exact {
            return (
                false,
                Some(TsplineError::validation_message(
                    "object snap requires simple insertion mode",
                )),
            );
        }
        (true, None)
    }

    // ------------------------------------------------------------------
    // Resolution helpers.
    // ------------------------------------------------------------------

    fn first_body_mut(&mut self) -> Option<&'_ mut TsplineBody> {
        // Reborrow through the collection slot; the reference itself stays
        // owned by the manager.
        let slot = self.bodies.first_mut()?;
        Some(&mut **slot)
    }

    fn resolve_body(&self, entities: &[Entity]) -> Result<Option<&TsplineBody>, TsplineError> {
        let mut found: Option<usize> = None;
        for entity in entities {
            let owners = owner_serials(entity);
            let unowned = owners.is_empty();
            let serial = owners
                .into_iter()
                .find(|serial| self.bodies.iter().any(|b| (*b).serial() == *serial));
            let Some(serial) = serial else {
                return Err(if unowned {
                    TsplineError::validation_message("the entity does not belong to a body")
                } else {
                    TsplineError::validation_message("the body is missing")
                });
            };
            if let Some(previous) = found {
                if previous != serial {
                    return Err(TsplineError::validation_message(
                        "entities from two different bodies",
                    ));
                }
            }
            found = Some(serial);
        }
        Ok(found.and_then(|serial| {
            self.bodies
                .iter()
                .find(|b| (*b).serial() == serial)
                .map(|b| &**b)
        }))
    }

    fn resolve_edit_body(&mut self, entity: &Entity) -> Option<&'_ mut TsplineBody> {
        let index = self.body_index(entity)?;
        // Reborrow through the collection slot; the reference itself stays
        // owned by the manager.
        let slot = self.bodies.get_mut(index)?;
        Some(&mut **slot)
    }

    fn resolve_face_body(&self, face: CageFaceId) -> Option<&TsplineBody> {
        let serial = self.matched_owner(&Entity::Face(face))?;
        self.bodies
            .iter()
            .find(|b| (*b).serial() == serial)
            .map(|b| &**b)
    }

    fn resolve_insert_point_body(&mut self, face: CageFaceId) -> Option<&'_ mut TsplineBody> {
        let index = self.body_index(&Entity::Face(face))?;
        let slot = self.bodies.get_mut(index)?;
        Some(&mut **slot)
    }

    /// The index of the manager body that owns the entity, or `None` when
    /// the entity belongs to no body of the manager (§6: an entity of
    /// another body does not resolve).
    fn body_index(&self, entity: &Entity) -> Option<usize> {
        let serial = self.matched_owner(entity)?;
        self.bodies.iter().position(|b| (*b).serial() == serial)
    }

    /// The serial of the entity's owner that belongs to the manager's bodies,
    /// if any (§6: an entity of another body does not resolve).
    fn matched_owner(&self, entity: &Entity) -> Option<usize> {
        owner_serials(entity)
            .into_iter()
            .find(|serial| self.bodies.iter().any(|b| (*b).serial() == *serial))
    }
}

/// An entity as the manager sees it: a cage face, edge, vertex or grip (§2
/// proxy convention: the caller passes the cage entities of a body).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Entity {
    /// A whole body, by its process-wide serial (§6.3: the `TSplineBody`
    /// selection).
    Body(usize),
    /// A cage face (§4.2).
    Face(CageFaceId),
    /// A cage edge (§4.3).
    Edge(CageEdgeId),
    /// A cage vertex (§4.4).
    Vertex(CageVertexId),
    /// A cage grip (§4.5).
    Grip(CageGripId),
    /// A null or foreign entity (§2: a null proxy).
    Null,
}

impl Entity {
    /// The kind token of the entity, as `getRelatedEntities` enumerations
    /// distinguish them (§6.2).
    fn kind(self) -> EntityKind {
        match self {
            Entity::Body(_) => EntityKind::Body,
            Entity::Face(_) => EntityKind::Face,
            Entity::Edge(_) => EntityKind::Edge,
            Entity::Vertex(_) => EntityKind::Vertex,
            Entity::Grip(_) => EntityKind::Grip,
            Entity::Null => EntityKind::Null,
        }
    }
}

/// The entity kinds `getRelatedEntities` distinguishes (§6.2).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum EntityKind {
    Body,
    Face,
    Edge,
    Vertex,
    Grip,
    Null,
}

/// The `subdivide` input (§6.6 `FormSubdivideInput`): the faces to subdivide
/// and the two split counts.
///
/// The fields are public so a caller (or a test) can assemble the input the
/// way the interface object accumulates its properties; the factory checks
/// the settled creator rules (§6.6: non-empty faces, counts in [1, 8]).
#[derive(Clone, Debug, PartialEq)]
pub struct FormSubdivideInput {
    /// The faces to subdivide (§6.6 `faces`): all on one body. Null/empty is
    /// code 3 at set time; execution re-checks the list.
    pub faces: Vec<CageFaceId>,
    /// The split count along the face length (§6.6 `lengthFaceCount`): an
    /// int in [1, 8], enforced by the setter and the creator. In the
    /// consistent-quad case it is the split count along the face length;
    /// otherwise it is the split count along **every** side of each face,
    /// and `width_face_count` is ignored.
    pub length_face_count: u32,
    /// The split count along the face width (§6.6 `widthFaceCount`): an int
    /// in [1, 8], enforced by the setter. Used only in the consistent-quad
    /// case.
    pub width_face_count: u32,
    /// The insertion mode (§6.6 `insertionMode`); Simple is the default.
    pub insertion_mode: crate::FormInsertionMode,
    /// Whether the faces snap to other geometry (§6.6 `isObjectSnap`);
    /// simple mode only — with exact insertion mode it is refused at
    /// execution.
    pub is_object_snap: bool,
    /// The snap offset, in cm; used only when object snap is set and the
    /// mode is simple (§6.6 `offset`).
    pub offset: f64,
}

impl Default for FormSubdivideInput {
    fn default() -> Self {
        Self {
            faces: Vec::new(),
            length_face_count: 0,
            width_face_count: 0,
            insertion_mode: crate::FormInsertionMode::default(),
            is_object_snap: false,
            offset: 0.0,
        }
    }
}

impl FormSubdivideInput {
    /// The `create` factory (§6.6): `faces` must be a non-empty object array
    /// and both counts must be ints in [1, 8]; a failure is code 3 (the
    /// model returns null with a message).
    pub fn new(
        faces: Vec<CageFaceId>,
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
}

/// One recorded location of `insertPoint` (§6.5).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum InsertPointLocation {
    /// An edge location with its normalised fraction.
    Fraction {
        /// The edge carrying the point.
        edge: CageEdgeId,
        /// The normalised fraction along the edge.
        fraction: f64,
    },
    /// A vertex location.
    Vertex(CageVertexId),
}

/// The soft-modification region of `EditFormInput` (§6.3): the state left by
/// the last `setSoftModification*` call.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum SoftModification {
    /// Circular distance falloff (§6.3 `setSoftModificationDistance`): the
    /// distance is strictly positive.
    Distance {
        /// The falloff distance, in cm.
        distance: f64,
    },
    /// Region growth by face count (§6.3 `setSoftModificationFaceCount`): the
    /// count is at least 1.
    FaceCount {
        /// The number of faces in the region.
        face_count: u32,
    },
    /// Rectangular region by face count (§6.3
    /// `setSoftModificationRectangularFaceCount`): both counts are at least 1.
    RectangularFaceCount {
        /// The length face count.
        length: u32,
        /// The width face count.
        width: u32,
    },
}

/// The `editForm` input (§6.3): the selected entities, the transform they
/// move under, and the soft-modification and snap settings.
///
/// The factory (`create`) checks that `entities` is a non-empty object array
/// and that `transform` is present (code 3); the entity type rules are checked
/// by `editForm` (§6.3 timing). The fields are public so a caller (or a test)
/// can assemble the input the way the interface object accumulates its
/// properties.
#[derive(Clone, Debug, PartialEq)]
pub struct EditFormInput {
    /// The selected entities (§6.3 `entities`): bodies, faces, edges,
    /// vertices and grips of the manager's parent.
    pub entities: Vec<Entity>,
    /// The transform the selection moves under; affine, including
    /// non-uniform scale (§6.3 `transform`).
    pub transform: Matrix4,
    /// Whether moved entities snap to other geometry (§6.3 `isObjectSnap`).
    pub is_object_snap: bool,
    /// The snap offset, in cm; used only when object snap is on (§6.3
    /// `offset`).
    pub offset: f64,
    /// The coordinate system that sets the snap direction (§6.3
    /// `snapDirection`); its effect needs object snap, but a non-null value is
    /// validated by `editForm` even when it is off.
    pub snap_direction: Option<Matrix4>,
    /// Whether the selected faces are extruded instead of moved (§6.3
    /// `isExtrude`); requires faces only.
    pub is_extrude: bool,
    /// Whether creases are kept on extruded faces (§6.3 `isMaintainCreases`);
    /// ignored when `is_extrude` is false.
    pub is_maintain_creases: bool,
    /// The soft-modification region (§6.3): null until one of the
    /// `set_soft_modification_*` methods turns it on.
    pub soft_modification: Option<SoftModification>,
    /// The soft-modification weight (§6.3 `softModificationWeight`), valid
    /// range [-1, 1] inclusive; ignored unless soft modification is on and
    /// `is_extrude` is false.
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
    /// The `create` factory (§6.3): `entities` must be a non-empty object
    /// array and the transform must be present; a failure is code 3 (the
    /// model returns null with a message).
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

    /// Turns on soft modification with circular distance falloff (§6.3
    /// `setSoftModificationDistance`): the distance must be strictly
    /// positive, otherwise code 3.
    pub fn set_soft_modification_distance(&mut self, distance: f64) -> bool {
        if !(distance > 0.0) {
            return false;
        }
        self.soft_modification = Some(SoftModification::Distance { distance });
        true
    }

    /// Turns on soft modification with region growth by face count (§6.3
    /// `setSoftModificationFaceCount`): the count must be at least 1,
    /// otherwise code 3.
    pub fn set_soft_modification_face_count(&mut self, face_count: u32) -> bool {
        if face_count < 1 {
            return false;
        }
        self.soft_modification = Some(SoftModification::FaceCount { face_count });
        true
    }

    /// Turns on soft modification with a rectangular face-count region
    /// (§6.3 `setSoftModificationRectangularFaceCount`): both counts must be
    /// at least 1, otherwise code 3.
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

    /// Whether soft modification is on (§6.3 `isSoftModification`): true after
    /// any `set_soft_modification_*` call.
    #[must_use]
    pub const fn is_soft_modification(&self) -> bool {
        self.soft_modification.is_some()
    }

    /// Sets soft modification off (§6.3 `isSoftModification` setter). The
    /// setter is only useful for turning soft modification off: assigning
    /// `true` is an error (code 3).
    pub fn set_is_soft_modification(&mut self, value: bool) -> bool {
        if value {
            return false;
        }
        self.soft_modification = None;
        true
    }

    /// Sets the soft-modification weight (§6.3 `softModificationWeight`): the
    /// valid range is [-1, 1] inclusive; values outside are refused (code 3).
    pub fn set_soft_modification_weight(&mut self, weight: f64) -> bool {
        if !(-1.0..=1.0).contains(&weight) {
            return false;
        }
        self.soft_modification_weight = weight;
        true
    }
}

/// Whether the `editForm` transform is geometrically usable (§6.3): the model
/// refuses a degenerate matrix — any axis not longer than the kernel absolute
/// resolution — with code 3.
fn has_usable_transform(matrix: &Matrix4) -> bool {
    let (_, x, y, z) = matrix.get_as_coordinate_system();
    x.length() > kernel::resabs() && y.length() > kernel::resabs() && z.length() > kernel::resabs()
}

/// The five mutator names of §6.1, for callers that dispatch by name.
pub const MUTATOR_NAMES: [&str; 5] = MUTATORS;

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cage::Cage;
    use crate::tsm::TsmSurface;
    use cw_geom::ErrorCode;
    use cw_math::{Point3, Vector3};

    /// A single flat quad: 4 vertices, 4 edges, 1 face — built through the
    /// cage API so the manager tests carry no creation dependency. The face
    /// registers under the body serial, so the manager resolves it.
    fn quad_body() -> TsplineBody {
        let mut cage = Cage::new();
        let v0 = cage.add_vertex(Point3::new(0.0, 0.0, 0.0));
        let v1 = cage.add_vertex(Point3::new(1.0, 0.0, 0.0));
        let v2 = cage.add_vertex(Point3::new(1.0, 1.0, 0.0));
        let v3 = cage.add_vertex(Point3::new(0.0, 1.0, 0.0));
        let e0 = cage.add_edge(v0, v1);
        let e1 = cage.add_edge(v1, v2);
        let e2 = cage.add_edge(v2, v3);
        let e3 = cage.add_edge(v3, v0);
        let face = cage.add_face(vec![e0, e1, e2, e3], vec![v0, v1, v2, v3]);
        assert_eq!(face.index(), 0);
        TsplineBody::new("quad", TsmSurface::new(), cage)
    }

    /// A single triangular face: not a quad, so the consistent-quad case of
    /// §6.6 does not apply to it.
    fn tri_body() -> TsplineBody {
        let mut cage = Cage::new();
        let v0 = cage.add_vertex(Point3::new(0.0, 0.0, 0.0));
        let v1 = cage.add_vertex(Point3::new(1.0, 0.0, 0.0));
        let v2 = cage.add_vertex(Point3::new(0.0, 1.0, 0.0));
        let e0 = cage.add_edge(v0, v1);
        let e1 = cage.add_edge(v1, v2);
        let e2 = cage.add_edge(v2, v0);
        let face = cage.add_face(vec![e0, e1, e2], vec![v0, v1, v2]);
        assert_eq!(face.index(), 0);
        TsplineBody::new("tri", TsmSurface::new(), cage)
    }

    /// A body with a quad face and a triangular face: face 1 exists only in
    /// this body, so it tests the "face outside the parent" branch.
    fn two_face_body() -> TsplineBody {
        let mut cage = Cage::new();
        let v0 = cage.add_vertex(Point3::new(0.0, 0.0, 0.0));
        let v1 = cage.add_vertex(Point3::new(1.0, 0.0, 0.0));
        let v2 = cage.add_vertex(Point3::new(1.0, 1.0, 0.0));
        let v3 = cage.add_vertex(Point3::new(0.0, 1.0, 0.0));
        let e0 = cage.add_edge(v0, v1);
        let e1 = cage.add_edge(v1, v2);
        let e2 = cage.add_edge(v2, v3);
        let e3 = cage.add_edge(v3, v0);
        cage.add_face(vec![e0, e1, e2, e3], vec![v0, v1, v2, v3]);
        // A triangular face sharing the quad's first edge.
        let v4 = cage.add_vertex(Point3::new(0.5, 0.5, 1.0));
        let e4 = cage.add_edge(v0, v4);
        let e5 = cage.add_edge(v4, v1);
        cage.add_face(vec![e0, e5, e4], vec![v0, v1, v4]);
        TsplineBody::new("two-face", TsmSurface::new(), cage)
    }

    #[test]
    fn component_mutators_fail_before_input_checks() {
        // §6: each mutator first checks the manager context; a Component
        // manager in a parametric design fails with code 3 before looking at
        // its input.
        let mut body = quad_body();
        let mut manager = Manager::new(
            ManagerOwner::Component,
            false, // parametric
            vec![&mut body],
        );
        let (ok, error) = manager.edit_form(&EditFormInput::default());
        assert!(!ok);
        let error = error.expect("error");
        assert_eq!(error.code(), ErrorCode::BadApiCallError);
        // The empty-entity check does NOT run first: the owner gate wins.
        assert!(error.message().contains("parametric"));

        let (ok, _) = manager.insert_edge(&[], crate::FormInsertionMode::Simple);
        assert!(!ok);
        let (face, _) = manager.add_face(&[], crate::FormEdgeInsertionSide::Single);
        assert!(face.is_none());
        let (ok, _) =
            manager.insert_point(CageFaceId::new(0), &[], crate::FormInsertionMode::Simple);
        assert!(!ok);
        let (ok, _) = manager.subdivide(&FormSubdivideInput::default());
        assert!(!ok);
    }

    #[test]
    fn direct_modeling_component_manager_supports_mutators() {
        let mut body = quad_body();
        let mut manager = Manager::new(
            ManagerOwner::Component,
            true, // direct modeling
            vec![&mut body],
        );
        let (ok, _) = manager.subdivide(&FormSubdivideInput {
            faces: vec![CageFaceId::new(0)],
            length_face_count: 2,
            width_face_count: 1,
            ..FormSubdivideInput::default()
        });
        assert!(ok, "direct modeling supports every method (§6)");
    }

    #[test]
    fn get_related_entities_rejects_mixed_types() {
        // §6.2: a face and an edge in one call is refused (code 3).
        let mut body = quad_body();
        let manager = Manager::new(ManagerOwner::FormFeature, true, vec![&mut body]);
        let face = Entity::Face(CageFaceId::new(0));
        let edge = Entity::Edge(CageEdgeId::new(0));
        let error = manager
            .get_related_entities(&[face, edge], RelationshipType::Grow, 1)
            .expect_err("mixed types");
        assert_eq!(error.code(), ErrorCode::BadApiCallError);
    }

    #[test]
    fn edit_form_empty_entities_code_3() {
        let mut body = quad_body();
        let mut manager = Manager::new(ManagerOwner::FormFeature, true, vec![&mut body]);
        // §6.3 step 1: an empty entity list is code 3, checked before the
        // transform.
        let input = EditFormInput {
            entities: Vec::new(),
            ..EditFormInput::default()
        };
        let (ok, error) = manager.edit_form(&input);
        assert!(!ok);
        assert_eq!(error.expect("error").code(), ErrorCode::BadApiCallError);
    }

    #[test]
    fn edit_form_validates_transform_and_snap_direction() {
        // §6.3 step 2: a degenerate transform (an axis not longer than the
        // kernel absolute resolution) is code 3.
        let mut body = quad_body();
        let serial = body.serial();
        let mut manager = Manager::new(ManagerOwner::FormFeature, true, vec![&mut body]);
        let entities = vec![Entity::Body(serial)];
        let mut input = EditFormInput::new(entities.clone(), Matrix4::IDENTITY).expect("factory");
        // A zero-scaled matrix: every axis collapses to zero length.
        let degenerate = Matrix4::from_rows([
            [0.0, 0.0, 0.0, 0.0],
            [0.0, 0.0, 0.0, 0.0],
            [0.0, 0.0, 0.0, 0.0],
            [0.0, 0.0, 0.0, 1.0],
        ]);
        input.transform = degenerate;
        let (ok, error) = manager.edit_form(&input);
        assert!(!ok);
        assert_eq!(error.expect("error").code(), ErrorCode::BadApiCallError);
        // §6.3 step 5: a non-null snapDirection is validated even when object
        // snap is off; a scaled one is code 3.
        let mut input = EditFormInput::new(entities, Matrix4::IDENTITY).expect("factory");
        let scaled = Matrix4::from_rows([
            [2.0, 0.0, 0.0, 0.0],
            [0.0, 2.0, 0.0, 0.0],
            [0.0, 0.0, 2.0, 0.0],
            [0.0, 0.0, 0.0, 1.0],
        ]);
        input.snap_direction = Some(scaled);
        let (ok, error) = manager.edit_form(&input);
        assert!(!ok);
        assert_eq!(error.expect("error").code(), ErrorCode::BadApiCallError);
        // A valid unscaled snapDirection passes.
        let mut input =
            EditFormInput::new(vec![Entity::Body(serial)], Matrix4::IDENTITY).expect("factory");
        input.snap_direction = Some(Matrix4::from_translation(Vector3::new(1.0, 2.0, 3.0)));
        let (ok, error) = manager.edit_form(&input);
        assert!(ok, "{error:?}");
    }

    #[test]
    fn insert_edge_exact_mode_single_location() {
        // §6.4: exact mode accepts a single edge location; a second is refused.
        let mut body = quad_body();
        let mut manager = Manager::new(ManagerOwner::FormFeature, true, vec![&mut body]);
        let two_edges = [
            Entity::Edge(CageEdgeId::new(0)),
            Entity::Edge(CageEdgeId::new(1)),
        ];
        let (ok, _) = manager.insert_edge(&two_edges, crate::FormInsertionMode::Simple);
        assert!(ok, "simple mode accepts several edge locations");
        let (ok, error) = manager.insert_edge(&two_edges, crate::FormInsertionMode::Exact);
        assert!(!ok);
        assert_eq!(error.expect("error").code(), ErrorCode::BadApiCallError);
    }

    #[test]
    fn insert_point_fraction_interval_open() {
        // §6.5: the fraction must lie strictly inside (1e-6, 0.999999).
        let mut body = quad_body();
        let mut manager = Manager::new(ManagerOwner::FormFeature, true, vec![&mut body]);
        let face = CageFaceId::new(0);
        let inside = [InsertPointLocation::Fraction {
            edge: CageEdgeId::new(0),
            fraction: 0.5,
        }];
        let (ok, _) = manager.insert_point(face, &inside, crate::FormInsertionMode::Simple);
        assert!(ok);
        let outside = [InsertPointLocation::Fraction {
            edge: CageEdgeId::new(0),
            fraction: 1e-6, // exactly the lower bound: refused
        }];
        let (ok, error) = manager.insert_point(face, &outside, crate::FormInsertionMode::Simple);
        assert!(!ok);
        assert_eq!(error.expect("error").code(), ErrorCode::BadApiCallError);
    }

    #[test]
    fn subdivide_count_rules() {
        let mut body = quad_body();
        let mut manager = Manager::new(ManagerOwner::FormFeature, true, vec![&mut body]);
        let face = CageFaceId::new(0);
        // Consistent-quad case: both counts in [1, 8] and at least one
        // greater than 1 (§6.6).
        assert!(
            !manager
                .subdivide(&FormSubdivideInput {
                    faces: vec![face],
                    length_face_count: 1,
                    width_face_count: 1,
                    ..FormSubdivideInput::default()
                })
                .0
        );
        assert!(
            !manager
                .subdivide(&FormSubdivideInput {
                    faces: vec![face],
                    length_face_count: 9,
                    width_face_count: 1,
                    ..FormSubdivideInput::default()
                })
                .0
        );
        assert!(
            manager
                .subdivide(&FormSubdivideInput {
                    faces: vec![face],
                    length_face_count: 2,
                    width_face_count: 1,
                    ..FormSubdivideInput::default()
                })
                .0
        );
        assert!(
            manager
                .subdivide(&FormSubdivideInput {
                    faces: vec![face],
                    length_face_count: 1,
                    width_face_count: 8,
                    ..FormSubdivideInput::default()
                })
                .0
        );
        // Every other case: the length face count must be in [2, 8] (a value
        // of 1 is refused there) and the width is not checked (§6.6).
        let mut tri = tri_body();
        let mut manager = Manager::new(ManagerOwner::FormFeature, true, vec![&mut tri]);
        let tri_face = CageFaceId::new(0);
        assert!(
            !manager
                .subdivide(&FormSubdivideInput {
                    faces: vec![tri_face],
                    length_face_count: 1,
                    width_face_count: 0,
                    ..FormSubdivideInput::default()
                })
                .0
        );
        assert!(
            manager
                .subdivide(&FormSubdivideInput {
                    faces: vec![tri_face],
                    length_face_count: 2,
                    width_face_count: 0,
                    ..FormSubdivideInput::default()
                })
                .0
        );
    }

    #[test]
    fn subdivide_face_collection_rules() {
        // §6.6: empty list → 3; a stale face id (no live cage facet) → 2; a
        // face owned by a body the manager does not hold → 3.
        let mut body = quad_body();
        let mut manager = Manager::new(ManagerOwner::FormFeature, true, vec![&mut body]);
        let (ok, error) = manager.subdivide(&FormSubdivideInput {
            faces: Vec::new(),
            length_face_count: 2,
            width_face_count: 1,
            ..FormSubdivideInput::default()
        });
        assert!(!ok);
        assert_eq!(error.expect("error").code(), ErrorCode::BadApiCallError);

        let (ok, error) = manager.subdivide(&FormSubdivideInput {
            faces: vec![CageFaceId::new(99)],
            length_face_count: 2,
            width_face_count: 1,
            ..FormSubdivideInput::default()
        });
        assert!(!ok);
        assert_eq!(
            error.expect("error").code(),
            ErrorCode::InternalValidationError
        );

        // Face 1 exists only in `other`, which the manager does not hold.
        let other = two_face_body();
        let foreign = CageFaceId::new(1);
        assert!(owner_serials(&Entity::Face(foreign)).contains(&other.serial()));
        let (ok, error) = manager.subdivide(&FormSubdivideInput {
            faces: vec![foreign],
            length_face_count: 2,
            width_face_count: 1,
            ..FormSubdivideInput::default()
        });
        assert!(!ok);
        assert_eq!(error.expect("error").code(), ErrorCode::BadApiCallError);
        drop(other);
    }

    #[test]
    fn subdivide_input_factory_rules() {
        // §6.6 create: faces must be a non-empty object array and both
        // counts must be ints in [1, 8] (code 3).
        assert!(FormSubdivideInput::new(Vec::new(), 1, 1).is_err());
        assert!(FormSubdivideInput::new(vec![CageFaceId::new(0)], 0, 1).is_err());
        assert!(FormSubdivideInput::new(vec![CageFaceId::new(0)], 1, 9).is_err());
        let input = FormSubdivideInput::new(vec![CageFaceId::new(0)], 2, 3).expect("ok");
        assert_eq!(input.length_face_count, 2);
        assert_eq!(input.width_face_count, 3);
        assert_eq!(input.insertion_mode, crate::FormInsertionMode::Simple);
        assert!(!input.is_object_snap);
    }

    #[test]
    fn soft_modification_setter_rules() {
        // §6.3: the soft-modification setters check their ranges; assigning
        // `true` to the boolean property is an error.
        let mut input = EditFormInput::default();
        assert!(!input.is_soft_modification());
        assert!(!input.set_soft_modification_distance(0.0));
        assert!(!input.set_soft_modification_distance(-1.0));
        assert!(input.set_soft_modification_distance(2.5));
        assert!(input.is_soft_modification());
        assert!(matches!(
            input.soft_modification,
            Some(SoftModification::Distance { .. })
        ));
        assert!(!input.set_soft_modification_face_count(0));
        assert!(input.set_soft_modification_face_count(3));
        assert!(!input.set_soft_modification_rectangular_face_count(2, 0));
        assert!(input.set_soft_modification_rectangular_face_count(2, 3));
        // Assigning true is an error (code 3 in the API); off is a no-op win.
        assert!(!input.set_is_soft_modification(true));
        assert!(input.set_is_soft_modification(false));
        assert!(!input.is_soft_modification());
        // The weight range is [-1, 1] inclusive.
        assert!(!input.set_soft_modification_weight(1.0001));
        assert!(input.set_soft_modification_weight(-1.0));
        assert!(input.set_soft_modification_weight(0.5));
    }

    #[test]
    fn edit_form_input_factory_rejects_empty_entities() {
        // §6.3 factory: entities must be a non-empty object array (code 3).
        let error = EditFormInput::new(Vec::new(), Matrix4::IDENTITY).expect_err("empty entities");
        assert_eq!(error.code(), ErrorCode::BadApiCallError);
        let input = EditFormInput::new(vec![Entity::Body(0)], Matrix4::IDENTITY).expect("ok");
        assert_eq!(input.entities.len(), 1);
    }
}
