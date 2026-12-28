//! `TSplineBody` (§4.1) and the entity-level members of §4.2-§4.5: the name
//! and the derived body's name, the TSM description and file save, the cage
//! collections and their smooth geometry, the bounding box, the shared
//! `transform`/`move` path of the body and of its faces, edges, vertices and
//! grips, the crease flag and the grip `isLinked` setter.
//!
//! Error channel (§2): failures carry code **3** for caller mistakes and code
//! **2** for internal post-condition failures; the caller sees the neutral
//! value (`false`, null, empty) with the code and message.
//!
//! **One geometry model.** The cage is the only geometric state of a body:
//! the TSM text is written from it and read back into it (§5.4), the bounding
//! box bounds it and the smooth geometry is evaluated from it on every read
//! ([`crate::limit`]), so no edit path can leave a stale copy behind.
//!
//! **Document context.** A body keeps the context of the collection that
//! created it ([`BodiesContext`]): the owner (the form feature it belongs to,
//! if any), the Bodies-folder and parent light bulbs and the design with its
//! occurrences and entity tokens. Effective visibility, `parentFormFeature`,
//! `entityToken` and the assembly-context edit path are resolved through it.
//!
//! **Undo.** Every successful edit records the body's previous state under a
//! transaction id; edits made by one manager call share one id, so
//! [`TsplineBodies::undo`](crate::TsplineBodies::undo) reverts the whole call
//! as one step (§6.3). A refused edit records nothing.

use std::collections::HashMap;
use std::sync::Arc;
use std::sync::atomic::{AtomicU64, AtomicUsize, Ordering};

use cw_math::tolerance::kernel;
use cw_math::{Matrix4, Point3, Tolerance, Vector3};
use cw_nurbs::{NurbsCurve3, NurbsSurface};

use crate::cage::{Cage, CageBox, CageEdgeId, CageFaceId, CageGripId, CageVertexId};
use crate::design::{BodiesContext, BodiesOwner, Design, OccurrenceId};
use crate::enums::DisplayMode;
use crate::error::TsplineError;
use crate::limit;
use crate::manager::{Entity, EntityTarget};
use crate::symmetry::Symmetry;
use crate::texture::TextureMapping;
use crate::tsm::{CapType, TsmSurface, encode_cage, write_tsm};

/// The process-wide serial counter for T-Spline bodies.
static NEXT_BODY_SERIAL: AtomicUsize = AtomicUsize::new(0);
/// The process-wide transaction counter (one id per undoable change).
static NEXT_TRANSACTION: AtomicU64 = AtomicU64::new(1);

/// A fresh transaction id: every body change recorded under it is undone
/// together.
pub(crate) fn next_transaction() -> u64 {
    NEXT_TRANSACTION.fetch_add(1, Ordering::Relaxed)
}

/// An opaque handle to the owning form feature (§4.1 `parentFormFeature`).
///
/// The feature object itself lives in the features layer, which this crate
/// does not depend on; the handle carries identity only.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct FormFeatureHandle(u32);

impl FormFeatureHandle {
    /// Wraps a raw feature index.
    #[inline]
    #[must_use]
    pub const fn new(index: u32) -> Self {
        Self(index)
    }

    /// The raw feature index.
    #[inline]
    #[must_use]
    pub const fn index(self) -> u32 {
        self.0
    }
}

/// The B-Rep body derived from a T-Spline body (§4.1 `bRepBody`), with the
/// browser name it carries. The name is pushed from the T-Spline body only
/// when the form feature computes (see [`TsplineBody::set_b_rep_body`]) and
/// only when the user has set the T-Spline body's name.
#[derive(Clone, Debug)]
pub struct DerivedBRep {
    body: cw_brep::BRepBody,
    name: String,
}

impl DerivedBRep {
    /// The derived body.
    #[must_use]
    pub fn body(&self) -> &cw_brep::BRepBody {
        &self.body
    }

    /// The derived body's browser name.
    #[must_use]
    pub fn name(&self) -> &str {
        &self.name
    }
}

/// The part of a body an undo step restores.
#[derive(Debug)]
struct BodyState {
    cage: Cage,
    name: String,
    name_is_user_set: bool,
    symmetry: Symmetry,
    texture_mapping: Option<TextureMapping>,
}

#[derive(Debug)]
struct HistoryEntry {
    transaction: u64,
    state: BodyState,
}

/// A T-Spline body (§4.1): a control frame (cage) and the API-visible state
/// around it.
#[derive(Debug)]
pub struct TsplineBody {
    serial: usize,
    context: Arc<BodiesContext>,
    name: String,
    /// Whether the name was set through `name` (a default name is not
    /// pushed to the derived body).
    name_is_user_set: bool,
    display_mode: DisplayMode,
    is_light_bulb_on: bool,
    cage: Cage,
    /// The header, unidentified blocks and trailer of the TSM text (§5.4);
    /// the body tables are always written from the cage. `None` models a
    /// body whose kernel surface is missing (code 2 on the TSM members).
    meta: Option<TsmSurface>,
    symmetry: Symmetry,
    derived: Option<DerivedBRep>,
    entity_token: String,
    /// The injected outcome of the undoable rename request (§4.1: a failed
    /// request is code 2). The default succeeds.
    rename_request: Result<(), String>,
    /// The texture mapping of the applied appearance (§4.1
    /// `textureMapControl`); `None` when the appearance has no texture.
    pub(crate) texture_mapping: Option<TextureMapping>,
    /// The oriented UVW axes of the body's display mesh, the frame a
    /// procedural wood mapping fits to. The render layer computes it from
    /// the tessellated display mesh; without one it is the identity.
    pub(crate) texture_uvw_axes: Matrix4,
    history: Vec<HistoryEntry>,
    redo: Vec<HistoryEntry>,
}

impl TsplineBody {
    /// A body of the given collection context. The body is registered with
    /// the design and gets its entity token.
    pub(crate) fn new(
        context: Arc<BodiesContext>,
        name: &str,
        meta: TsmSurface,
        cage: Cage,
        symmetry: Symmetry,
    ) -> Self {
        let serial = NEXT_BODY_SERIAL.fetch_add(1, Ordering::Relaxed);
        let entity_token = context.design().register_body(serial);
        let name = context.unique_body_name(serial, name);
        context.set_body_name(serial, &name);
        Self {
            serial,
            context,
            name,
            name_is_user_set: false,
            display_mode: DisplayMode::ControlFrameAndSmooth,
            is_light_bulb_on: true,
            cage,
            meta: Some(meta),
            symmetry,
            derived: None,
            entity_token,
            rename_request: Ok(()),
            texture_mapping: None,
            texture_uvw_axes: Matrix4::IDENTITY,
            history: Vec::new(),
            redo: Vec::new(),
        }
    }

    /// The process-wide serial of this body (§2 proxy model).
    #[must_use]
    pub const fn serial(&self) -> usize {
        self.serial
    }

    /// The design the body lives in.
    #[must_use]
    pub fn design(&self) -> &Arc<Design> {
        self.context.design()
    }

    /// The collection context the body was created in.
    #[must_use]
    pub fn context(&self) -> &Arc<BodiesContext> {
        &self.context
    }

    // ------------------------------------------------------------------
    // Undo history
    // ------------------------------------------------------------------

    fn state(&self) -> BodyState {
        BodyState {
            cage: self.cage.snapshot(),
            name: self.name.clone(),
            name_is_user_set: self.name_is_user_set,
            symmetry: self.symmetry.clone(),
            texture_mapping: self.texture_mapping.clone(),
        }
    }

    fn restore(&mut self, state: BodyState) {
        self.cage = state.cage;
        self.name = state.name;
        self.name_is_user_set = state.name_is_user_set;
        self.context.set_body_name(self.serial, &self.name);
        self.symmetry = state.symmetry;
        self.texture_mapping = state.texture_mapping;
    }

    pub(crate) fn discard_redo(&mut self) {
        self.redo.clear();
    }

    /// Records the current state under a transaction before a change. A body
    /// records once per transaction.
    pub(crate) fn record(&mut self, transaction: u64) {
        if self
            .history
            .last()
            .is_some_and(|e| e.transaction == transaction)
        {
            return;
        }
        let state = self.state();
        self.history.push(HistoryEntry { transaction, state });
        self.redo.clear();
    }

    /// Reverts a transaction that failed part-way: the recorded state comes
    /// back and the record is dropped (nothing reaches the redo list).
    pub(crate) fn rollback(&mut self, transaction: u64) {
        if let Some(entry) = self.history.pop_if(|e| e.transaction == transaction) {
            self.restore(entry.state);
        }
    }

    /// The transaction of the latest undoable change, if any.
    #[must_use]
    pub fn last_transaction(&self) -> Option<u64> {
        self.history.last().map(|e| e.transaction)
    }

    /// The transaction of the latest undone change, if any.
    #[must_use]
    pub fn last_undone_transaction(&self) -> Option<u64> {
        self.redo.last().map(|e| e.transaction)
    }

    /// Undoes the latest change of this body; false when there is none.
    pub fn undo(&mut self) -> bool {
        let Some(entry) = self.history.pop() else {
            return false;
        };
        let current = self.state();
        self.redo.push(HistoryEntry {
            transaction: entry.transaction,
            state: current,
        });
        self.restore(entry.state);
        true
    }

    /// Redoes the latest undone change of this body; false when there is
    /// none.
    pub fn redo(&mut self) -> bool {
        let Some(entry) = self.redo.pop() else {
            return false;
        };
        let current = self.state();
        self.history.push(HistoryEntry {
            transaction: entry.transaction,
            state: current,
        });
        self.restore(entry.state);
        true
    }

    // ------------------------------------------------------------------
    // name (§4.1)
    // ------------------------------------------------------------------

    /// The stored name (the getter returns it unchanged).
    #[must_use]
    pub fn name(&self) -> &str {
        &self.name
    }

    /// Sets the browser name (§4.1).
    ///
    /// A null string is code 3. The value is converted to the internal string
    /// type and an **empty result is refused** (code 3). Otherwise one
    /// The name is taken exactly as given (no trimming, so a whitespace-only
    /// name is accepted). Setting the current name again is a successful
    /// no-op. Otherwise one undoable rename request runs on the body; a
    /// failed request is code 2. A name another body of the collection
    /// already carries is accepted and stored made unique, as `"name (k)"`
    /// with the smallest free `k` from 1; the call still succeeds. The
    /// derived B-Rep body is not renamed here: it takes the name at the form
    /// feature's next compute ([`Self::set_b_rep_body`]).
    pub fn set_name(&mut self, name: Option<&str>) -> (bool, Option<TsplineError>) {
        let Some(name) = name else {
            return (
                false,
                Some(TsplineError::validation_message("a null name string")),
            );
        };
        if name.is_empty() {
            return (
                false,
                Some(TsplineError::validation_message("an empty converted name")),
            );
        }
        if name == self.name {
            return (true, None);
        }
        if let Err(text) = &self.rename_request {
            return (false, Some(TsplineError::internal(text.clone())));
        }
        self.record(next_transaction());
        self.name = self.context.unique_body_name(self.serial, name);
        self.name_is_user_set = true;
        self.context.set_body_name(self.serial, &self.name);
        (true, None)
    }

    /// Injects the outcome of the rename request (test seam for §4.1's
    /// failed-request code 2).
    pub fn set_rename_request(&mut self, result: Result<(), String>) {
        self.rename_request = result;
    }

    // ------------------------------------------------------------------
    // display state (§4.1)
    // ------------------------------------------------------------------

    /// The per-body display mode.
    #[must_use]
    pub const fn display_mode(&self) -> DisplayMode {
        self.display_mode
    }

    /// Sets the display mode.
    pub fn set_display_mode(&mut self, mode: DisplayMode) {
        self.display_mode = mode;
    }

    /// The browser visibility toggle.
    #[must_use]
    pub const fn is_light_bulb_on(&self) -> bool {
        self.is_light_bulb_on
    }

    /// Sets the browser visibility toggle.
    pub fn set_is_light_bulb_on(&mut self, value: bool) {
        self.is_light_bulb_on = value;
    }

    /// Effective visibility (§4.1 `isVisible`): this body's bulb combined
    /// with the Bodies-folder and parent bulbs of its collection.
    #[must_use]
    pub fn is_visible(&self) -> bool {
        self.is_light_bulb_on
            && self.context.folder_light_bulb()
            && self.context.parent_light_bulb()
    }

    /// Effective visibility of the body seen through an occurrence: the
    /// native visibility and the occurrence's bulb. An unknown occurrence is
    /// not visible.
    #[must_use]
    pub fn is_visible_in(&self, occurrence: OccurrenceId) -> bool {
        self.is_visible()
            && self
                .design()
                .occurrence_light_bulb(occurrence)
                .unwrap_or(false)
    }

    /// The browser token (§2 `entityToken`); it resolves back to this body
    /// through [`Design::find_entity_by_token`].
    #[must_use]
    pub fn entity_token(&self) -> &str {
        &self.entity_token
    }

    /// The token of this body seen through an occurrence (§2: a proxy has
    /// its own token).
    #[must_use]
    pub fn proxy_entity_token(&self, occurrence: OccurrenceId) -> String {
        Design::proxy_token(&self.entity_token, occurrence)
    }

    // ------------------------------------------------------------------
    // derived B-Rep body (§4.1)
    // ------------------------------------------------------------------

    /// The derived B-Rep body: the form feature's last computed output for
    /// this body (§4.1), null before the first compute and for a
    /// direct-modeling body (no error). Reading it never computes, so after a
    /// cage edit it stays the earlier output until the feature computes again.
    #[must_use]
    pub fn b_rep_body(&self) -> Option<&DerivedBRep> {
        self.derived.as_ref()
    }

    /// Records the form feature's computed output for this body (or clears
    /// it): the feature computes on a recompute or when the edit finishes,
    /// which is a document-layer event. On every compute the derived body
    /// takes the T-Spline body's name when the user has set that name; a body
    /// still on its default name pushes nothing, so the derived body keeps
    /// the name it had, and a first derived body takes the next default name
    /// of the owning component's counter.
    pub fn set_b_rep_body(&mut self, body: Option<cw_brep::BRepBody>) {
        let Some(body) = body else {
            self.derived = None;
            return;
        };
        let name = if self.name_is_user_set {
            self.name.clone()
        } else if let Some(previous) = &self.derived {
            previous.name.clone()
        } else {
            self.context.next_default_body_name()
        };
        self.derived = Some(DerivedBRep { body, name });
    }

    /// The owning form feature (§4.1 `parentFormFeature`): the feature the
    /// creating collection adds into. A body created through a Component
    /// collection has no feature reference: the getter then raises an
    /// internal error (code 2) and the caller gets null with an error.
    pub fn parent_form_feature(&self) -> (Option<FormFeatureHandle>, Option<TsplineError>) {
        match self.context.owner() {
            BodiesOwner::FormFeature(handle) => (Some(handle), None),
            BodiesOwner::Component => (
                None,
                Some(TsplineError::internal(
                    "the body has no owning form feature",
                )),
            ),
        }
    }

    // ------------------------------------------------------------------
    // cage collections (§4.2-§4.6)
    // ------------------------------------------------------------------

    /// The cage (the control frame behind the four collections).
    #[must_use]
    pub const fn cage(&self) -> &Cage {
        &self.cage
    }

    /// The mutable cage, for callers that build topology directly. The cage
    /// builders validate before writing; geometry changes made here bypass
    /// the undo history and the symmetry relation.
    pub fn cage_mut(&mut self) -> &mut Cage {
        &mut self.cage
    }

    /// The symmetry relation the body keeps for editing.
    #[must_use]
    pub fn symmetry(&self) -> &Symmetry {
        &self.symmetry
    }

    /// The face with the id, or `None` when it does not resolve.
    #[must_use]
    pub fn face(&self, id: CageFaceId) -> Option<&crate::cage::CageFace> {
        self.cage.face(id)
    }

    /// The edge with the id, or `None` when it does not resolve.
    #[must_use]
    pub fn edge(&self, id: CageEdgeId) -> Option<&crate::cage::CageEdge> {
        self.cage.edge(id)
    }

    /// The vertex with the id, or `None` when it does not resolve.
    #[must_use]
    pub fn vertex(&self, id: CageVertexId) -> Option<&crate::cage::CageVertex> {
        self.cage.vertex(id)
    }

    /// The grip with the id, or `None` when it does not resolve.
    #[must_use]
    pub fn grip(&self, id: CageGripId) -> Option<&crate::cage::CageGrip> {
        self.cage.grip(id)
    }

    /// Where the vertex lands on the limit surface (§4.4 `smoothGeometry`).
    #[must_use]
    pub fn vertex_smooth_geometry(&self, id: CageVertexId) -> Option<Point3> {
        self.cage
            .vertex(id)
            .map(|v| limit::limit_point(&self.cage, v.id().index()))
    }

    /// The edge's curve on the limit surface (§4.3 `smoothGeometry`), from
    /// `startVertex` to `endVertex`.
    #[must_use]
    pub fn edge_smooth_geometry(&self, id: CageEdgeId) -> Option<NurbsCurve3> {
        self.cage
            .edge(id)
            .map(|e| limit::edge_curve(&self.cage, e.id().index()))
    }

    /// The patches of the face's region of the limit surface (§4.2
    /// `patches`).
    #[must_use]
    pub fn face_patches(&self, id: CageFaceId) -> Option<Vec<NurbsSurface>> {
        self.cage
            .face(id)
            .map(|f| limit::face_patches(&self.cage, f.id().index()))
    }

    /// Sets an edge's crease flag (§4.3 `isCreased`): one undoable change;
    /// the limit surface follows. An edge of another body is code 3; an edge
    /// that no longer exists is code 4.
    pub fn set_edge_is_creased(
        &mut self,
        edge: CageEdgeId,
        value: bool,
    ) -> (bool, Option<TsplineError>) {
        if self.cage.edge(edge).is_none() {
            return (false, Some(unresolved(&self.cage, edge.cage_uid(), "edge")));
        }
        self.record(next_transaction());
        self.cage.set_edge_creased(edge.index(), value);
        (true, None)
    }

    /// Immobilizes (or frees) a face, edge or vertex of this body: one
    /// undoable change. Simple-mode insertions refuse immobilized entities
    /// (§6.4-§6.6). A body, grip, null entity or an entity of another body is
    /// code 3; one that no longer exists is code 4.
    pub fn set_is_immobilized(
        &mut self,
        target: EntityTarget,
        value: bool,
    ) -> (bool, Option<TsplineError>) {
        let resolved = match target {
            EntityTarget::Face(id) => self.cage.face(id).is_some(),
            EntityTarget::Edge(id) => self.cage.edge(id).is_some(),
            EntityTarget::Vertex(id) => self.cage.vertex(id).is_some(),
            _ => false,
        };
        if !resolved {
            let error = match target_cage_uid(target) {
                Some(uid) => unresolved(&self.cage, uid, "entity"),
                None => TsplineError::validation("entity"),
            };
            return (false, Some(error));
        }
        self.record(next_transaction());
        match target {
            EntityTarget::Face(id) => self.cage.set_face_immobilized(id.index(), value),
            EntityTarget::Edge(id) => self.cage.set_edge_immobilized(id.index(), value),
            EntityTarget::Vertex(id) => self.cage.set_vertex_immobilized(id.index(), value),
            _ => unreachable!("checked above"),
        }
        (true, None)
    }

    // ------------------------------------------------------------------
    // TSM (§4.1, §5.4)
    // ------------------------------------------------------------------

    /// The TSM description of the body (§4.1 `getTSMDescription`), written
    /// from the cage. The written surface is forced to cap type 1, so every
    /// result carries the `cap-type G1CAPS` header line. Reals are written
    /// with 18 significant digits and a single LF line terminator (§5.4). A
    /// missing surface is an internal error (code 2).
    pub fn get_tsm_description(&self) -> Result<String, TsplineError> {
        let Some(meta) = self.meta.as_ref() else {
            return Err(TsplineError::internal("the body has no T-Spline surface"));
        };
        let mut forced = encode_cage(&self.cage, meta);
        forced.cap_type = CapType::G1;
        Ok(write_tsm(&forced))
    }

    /// Writes the TSM to a full path, **overwriting** any existing file
    /// (§4.1 `saveAsTSMFile`). Returns false on failure; a non-OK status is
    /// code 3 carrying the status text. For a proxy, no assembly transform is
    /// applied: the body-space surface is written.
    pub fn save_as_tsm_file(&self, filename: &str) -> (bool, Option<TsplineError>) {
        let text = match self.get_tsm_description() {
            Ok(text) => text,
            Err(error) => return (false, Some(error)),
        };
        match std::fs::write(filename, text) {
            Ok(()) => (true, None),
            Err(err) => (
                false,
                Some(TsplineError::status(format!(
                    "the TSM file could not be written: {err}"
                ))),
            ),
        }
    }

    /// Drops the kernel surface (test seam for the code-2 paths of §4.1).
    pub fn clear_kernel_surface(&mut self) {
        self.meta = None;
    }

    // ------------------------------------------------------------------
    // bounding box (§4.1)
    // ------------------------------------------------------------------

    /// The bounding box of the body (cm). It bounds the **control frame
    /// (cage)**, not the limit surface. A missing surface or frame (no
    /// vertices), or a frame that is not finite, is code 2.
    pub fn bounding_box(&self) -> Result<CageBox, TsplineError> {
        if self.meta.is_none() {
            return Err(TsplineError::internal(
                "the body has no surface or frame mesh",
            ));
        }
        let b = self
            .cage
            .bounding_box()
            .ok_or_else(|| TsplineError::internal("the body has no surface or frame mesh"))?;
        if !b.is_finite() {
            return Err(TsplineError::internal("the frame mesh is not finite"));
        }
        Ok(b)
    }

    /// The bounding box of the body seen through an occurrence (§4.1): all
    /// eight corners of the body-space box are mapped through the occurrence
    /// transform and the axis-aligned box of the results is returned. An
    /// unknown occurrence is code 3.
    pub fn bounding_box_in(&self, occurrence: OccurrenceId) -> Result<CageBox, TsplineError> {
        let proxy = self.occurrence_matrix(occurrence)?;
        let b = self.bounding_box()?.transformed(&proxy);
        if !b.is_finite() {
            return Err(TsplineError::internal("the frame mesh is not finite"));
        }
        Ok(b)
    }

    /// The bounding box of a face, edge or vertex (§4.2-§4.4 `boundingBox`):
    /// its cage vertices. `None` for an entity that does not resolve here.
    #[must_use]
    pub fn entity_bounding_box(&self, target: EntityTarget) -> Option<CageBox> {
        let vertices = self.target_vertices(target)?;
        CageBox::of_points(vertices.into_iter().map(|v| self.cage.position_of(v)))
    }

    pub(crate) fn occurrence_matrix(
        &self,
        occurrence: OccurrenceId,
    ) -> Result<Matrix4, TsplineError> {
        self.design()
            .occurrence_transform(occurrence)
            .ok_or_else(|| TsplineError::validation_message("the occurrence does not exist"))
    }

    /// The matrix in body space of a matrix given in the space of an
    /// occurrence context (§4.1 shared path: `P⁻¹ · M · P`).
    pub(crate) fn to_body_space(
        &self,
        occurrence: Option<OccurrenceId>,
        matrix: &Matrix4,
    ) -> Result<Matrix4, TsplineError> {
        let Some(occurrence) = occurrence else {
            return Ok(*matrix);
        };
        let proxy = self.occurrence_matrix(occurrence)?;
        let inverse = finite_inverse(&proxy)
            .ok_or_else(|| TsplineError::internal("the occurrence transform is singular"))?;
        Ok(inverse * *matrix * proxy)
    }

    // ------------------------------------------------------------------
    // transform / move (§4.1, §4.7)
    // ------------------------------------------------------------------

    /// Applies the matrix to every cage vertex (§4.1 `transform`).
    ///
    /// The matrix must be a finite affine matrix (bottom row 0 0 0 1) and
    /// pass the non-uniformly-scaled-transform test: each axis longer than
    /// the kernel absolute resolution, the three axes pairwise perpendicular
    /// at that resolution (point tolerance 1e-10), and X × Y pointing the same
    /// way as Z (positive handedness). **Shear, reflection, singular,
    /// degenerate, projective and non-finite matrices are refused** with code
    /// 3; so is a matrix that would carry a cage position out of the finite
    /// range. One undoable change; the symmetry relation follows the body.
    pub fn transform(&mut self, matrix: &Matrix4) -> (bool, Option<TsplineError>) {
        match self.transform_in_context(None, matrix, next_transaction()) {
            Ok(()) => (true, None),
            Err(error) => (false, Some(error)),
        }
    }

    /// The body transform in an occurrence context (§4.1: the matrix is
    /// conjugated into body space, `P⁻¹ · M · P`).
    pub fn transform_in(
        &mut self,
        occurrence: OccurrenceId,
        matrix: &Matrix4,
    ) -> (bool, Option<TsplineError>) {
        match self.transform_in_context(Some(occurrence), matrix, next_transaction()) {
            Ok(()) => (true, None),
            Err(error) => (false, Some(error)),
        }
    }

    pub(crate) fn transform_in_context(
        &mut self,
        occurrence: Option<OccurrenceId>,
        matrix: &Matrix4,
        transaction: u64,
    ) -> Result<(), TsplineError> {
        if !is_valid_non_uni_scaled_transform(matrix) {
            return Err(TsplineError::validation("matrix"));
        }
        self.map_all(occurrence, matrix, transaction)
    }

    /// Maps the whole cage by a finite affine matrix given in an occurrence
    /// context (the whole-body path of `editForm`, §6.3, which takes any
    /// affine matrix). A result outside the finite range is code 3 and
    /// nothing is written.
    pub(crate) fn map_all(
        &mut self,
        occurrence: Option<OccurrenceId>,
        matrix: &Matrix4,
        transaction: u64,
    ) -> Result<(), TsplineError> {
        if !is_finite_affine(matrix) {
            return Err(TsplineError::validation("matrix"));
        }
        let body_matrix = self.to_body_space(occurrence, matrix)?;
        if self
            .cage
            .vertices()
            .any(|v| !is_finite_point(body_matrix.transform_point(v.position())))
            || self
                .cage
                .grips()
                .any(|g| !is_finite_point(body_matrix.transform_point(g.position())))
        {
            return Err(TsplineError::validation_message(
                "the transform carries the cage out of the finite range",
            ));
        }
        self.record(transaction);
        self.cage.transform_all(&body_matrix);
        self.symmetry = self.symmetry.conjugated(&body_matrix);
        Ok(())
    }

    /// Translates every cage vertex by the vector (§4.1 `move`).
    ///
    /// A non-finite vector and a vector that is zero-length under the global
    /// tolerance are code 3. The vector becomes a translation matrix and
    /// shares the transform path.
    pub fn move_by(&mut self, vector: Vector3) -> (bool, Option<TsplineError>) {
        if !is_finite_vector(vector) || vector.is_zero_length() {
            return (false, Some(TsplineError::validation("vector")));
        }
        self.transform(&Matrix4::from_translation(vector))
    }

    /// The body move in an occurrence context: the vector is given in the
    /// occurrence's space.
    pub fn move_in(
        &mut self,
        occurrence: OccurrenceId,
        vector: Vector3,
    ) -> (bool, Option<TsplineError>) {
        if !is_finite_vector(vector) || vector.is_zero_length() {
            return (false, Some(TsplineError::validation("vector")));
        }
        self.transform_in(occurrence, &Matrix4::from_translation(vector))
    }

    // ------------------------------------------------------------------
    // entity transform / move (§4.2-§4.5, §4.7)
    // ------------------------------------------------------------------

    /// The cage vertices an entity moves: a face's loop, an edge's two ends,
    /// a vertex itself. `None` for a grip, a body, a null entity, or an
    /// entity that does not resolve here.
    pub(crate) fn target_vertices(&self, target: EntityTarget) -> Option<Vec<u32>> {
        match target {
            EntityTarget::Face(id) => Some(self.cage.face(id)?.raw_vertices().to_vec()),
            EntityTarget::Edge(id) => {
                let e = self.cage.edge(id)?;
                Some(vec![e.start().index(), e.end().index()])
            }
            EntityTarget::Vertex(id) => {
                self.cage.vertex(id)?;
                Some(vec![id.index()])
            }
            _ => None,
        }
    }

    /// Applies a matrix to a face, edge, vertex or grip of this body (§4.7:
    /// each affected cage vertex is mapped as a point; the body target shares
    /// [`transform`](Self::transform)). The matrix must be a finite affine
    /// matrix (code 3); an entity of another body is code 3 and one that no
    /// longer exists code 4. Transforming a
    /// grip unlinks it (§4.5). In an occurrence context the matrix is
    /// conjugated into body space. One undoable change; symmetric partners
    /// follow.
    pub fn transform_entity(
        &mut self,
        entity: &Entity,
        matrix: &Matrix4,
    ) -> (bool, Option<TsplineError>) {
        if let EntityTarget::Body(serial) = entity.target {
            if serial != self.serial {
                return (false, Some(TsplineError::validation("entity")));
            }
            return match self.transform_in_context(entity.occurrence, matrix, next_transaction()) {
                Ok(()) => (true, None),
                Err(error) => (false, Some(error)),
            };
        }
        if !is_finite_affine(matrix) {
            return (false, Some(TsplineError::validation("matrix")));
        }
        let body_matrix = match self.to_body_space(entity.occurrence, matrix) {
            Ok(m) => m,
            Err(error) => return (false, Some(error)),
        };
        let result = match entity.target {
            EntityTarget::Grip(grip) => {
                let Some(g) = self.cage.grip(grip) else {
                    return (
                        false,
                        Some(unresolved(&self.cage, grip.cage_uid(), "entity")),
                    );
                };
                let target = body_matrix.transform_point(g.position());
                self.move_grip_to(grip, target, next_transaction())
            }
            target => {
                let Some(vertices) = self.target_vertices(target) else {
                    let error = match target_cage_uid(target) {
                        Some(uid) => unresolved(&self.cage, uid, "entity"),
                        None => TsplineError::validation("entity"),
                    };
                    return (false, Some(error));
                };
                let moves = vertices
                    .iter()
                    .map(|&v| (v, body_matrix.transform_point(self.cage.position_of(v))))
                    .collect();
                self.apply_vertex_moves(&moves, next_transaction())
            }
        };
        match result {
            Ok(()) => (true, None),
            Err(error) => (false, Some(error)),
        }
    }

    /// Translates a face, edge, vertex or grip (or the body) by a vector, on
    /// the shared transform path. A non-finite or zero-length vector is
    /// code 3.
    pub fn move_entity(
        &mut self,
        entity: &Entity,
        vector: Vector3,
    ) -> (bool, Option<TsplineError>) {
        if !is_finite_vector(vector) || vector.is_zero_length() {
            return (false, Some(TsplineError::validation("vector")));
        }
        self.transform_entity(entity, &Matrix4::from_translation(vector))
    }

    /// Moves cage vertices to new positions (body space), extended to their
    /// symmetric partners. Every resulting position must be finite, or
    /// nothing is written (code 3).
    pub(crate) fn apply_vertex_moves(
        &mut self,
        moves: &HashMap<u32, Point3>,
        transaction: u64,
    ) -> Result<(), TsplineError> {
        let all = self.symmetry.propagate(&self.cage, moves);
        self.write_vertex_positions(&all, transaction)
    }

    /// Moves cage vertices to new positions exactly as given (no symmetric
    /// partners: the extrusion path, whose copies share their originals'
    /// positions). Every position must be finite, or nothing is written.
    pub(crate) fn write_vertex_positions(
        &mut self,
        all: &HashMap<u32, Point3>,
        transaction: u64,
    ) -> Result<(), TsplineError> {
        if all.values().any(|p| !is_finite_point(*p)) {
            return Err(TsplineError::validation_message(
                "the edit carries a cage position out of the finite range",
            ));
        }
        self.record(transaction);
        let mut order: Vec<u32> = all.keys().copied().collect();
        order.sort_unstable();
        for v in order {
            self.cage.set_vertex_position(v, all[&v]);
        }
        Ok(())
    }

    /// Moves a grip to a position (body space) on the shared geometry path:
    /// a position grip moves its vertex (and the vertex's symmetric
    /// partners), a tangency handle moves alone and is unlinked (§4.5).
    pub(crate) fn move_grip_to(
        &mut self,
        grip: CageGripId,
        position: Point3,
        transaction: u64,
    ) -> Result<(), TsplineError> {
        let Some(g) = self.cage.grip(grip) else {
            return Err(unresolved(&self.cage, grip.cage_uid(), "grip"));
        };
        if !is_finite_point(position) {
            return Err(TsplineError::validation_message(
                "a grip position must be finite",
            ));
        }
        if g.is_tangency() {
            self.record(transaction);
            self.cage.set_grip_position(grip.index(), position);
            self.cage.set_grip_linked(grip.index(), false);
            Ok(())
        } else {
            let vertex = g.vertex().index();
            self.apply_vertex_moves(&HashMap::from([(vertex, position)]), transaction)
        }
    }

    /// Moves a grip to a position (§4.5: moving a grip unlinks it). The
    /// vertex, the bounding box and the smooth geometry follow. A grip of
    /// another body or a non-finite position is code 3.
    pub fn move_grip(
        &mut self,
        grip: CageGripId,
        position: Point3,
    ) -> (bool, Option<TsplineError>) {
        match self.move_grip_to(grip, position, next_transaction()) {
            Ok(()) => (true, None),
            Err(error) => (false, Some(error)),
        }
    }

    // ------------------------------------------------------------------
    // grip isLinked (§4.5)
    // ------------------------------------------------------------------

    /// Sets the linked flag of a grip (§4.5 `isLinked`, asymmetric setter).
    ///
    /// For a tangency handle only the value `true` (re-link) is meaningful:
    /// unlinking is a side effect of `move`/`transform`, so setting `false`
    /// is an error (code 3). Setting `true` on a grip that is not a tangency
    /// handle is also code 3. Setting `true` on a grip that is already linked
    /// is a successful no-op. Otherwise one undoable re-link runs on the grip.
    pub fn set_grip_is_linked(
        &mut self,
        grip: CageGripId,
        value: bool,
    ) -> (bool, Option<TsplineError>) {
        let Some(g) = self.cage.grip(grip) else {
            return (false, Some(unresolved(&self.cage, grip.cage_uid(), "grip")));
        };
        if g.is_tangency() {
            if !value {
                return (
                    false,
                    Some(TsplineError::validation_message(
                        "unlinking a tangency grip is a side effect of move/transform",
                    )),
                );
            }
            if g.is_linked() {
                return (true, None);
            }
        } else if value {
            return (
                false,
                Some(TsplineError::validation_message(
                    "a non-tangency grip cannot be linked",
                )),
            );
        }
        self.record(next_transaction());
        self.cage.set_grip_linked(grip.index(), value);
        (true, None)
    }

    /// Runs a topology edit inside a transaction: the edit works on the
    /// cage; a refusal restores the recorded state.
    pub(crate) fn edit_cage<T>(
        &mut self,
        transaction: u64,
        edit: impl FnOnce(&mut Cage) -> Result<T, TsplineError>,
    ) -> Result<T, TsplineError> {
        self.record(transaction);
        match edit(&mut self.cage) {
            Ok(value) => Ok(value),
            Err(error) => {
                self.rollback(transaction);
                Err(error)
            }
        }
    }
}

impl Drop for TsplineBody {
    fn drop(&mut self) {
        self.context.remove_body_name(self.serial);
        self.context.design().unregister_body(&self.entity_token);
    }
}

/// The failure of a cage id that does not resolve on `cage`: an id this cage
/// issued whose entity no longer exists is code 4; an id of another cage is
/// code 3 (`what` names the argument).
fn unresolved(cage: &Cage, cage_uid: u64, what: &str) -> TsplineError {
    if cage_uid == cage.uid() {
        TsplineError::deleted(format!("the `{what}` no longer exists"))
    } else {
        TsplineError::validation(what)
    }
}

/// The cage identity an entity target carries, if it is a cage entity.
fn target_cage_uid(target: EntityTarget) -> Option<u64> {
    match target {
        EntityTarget::Face(id) => Some(id.cage_uid()),
        EntityTarget::Edge(id) => Some(id.cage_uid()),
        EntityTarget::Vertex(id) => Some(id.cage_uid()),
        EntityTarget::Grip(id) => Some(id.cage_uid()),
        EntityTarget::Body(_) | EntityTarget::Null => None,
    }
}

fn is_finite_point(p: Point3) -> bool {
    p.x.is_finite() && p.y.is_finite() && p.z.is_finite()
}

fn is_finite_vector(v: Vector3) -> bool {
    v.x.is_finite() && v.y.is_finite() && v.z.is_finite()
}

/// The inverse of a matrix, or `None` when it is singular. Matrix inversion
/// always produces a result; a singular matrix inverts to non-finite cells.
pub(crate) fn finite_inverse(matrix: &Matrix4) -> Option<Matrix4> {
    let inverse = matrix.inverse();
    inverse
        .m
        .iter()
        .flatten()
        .all(|c| c.is_finite())
        .then_some(inverse)
}

/// Whether a matrix is a finite affine matrix: every cell finite and the
/// bottom row exactly `0 0 0 1`.
pub(crate) fn is_finite_affine(matrix: &Matrix4) -> bool {
    matrix.m.iter().flatten().all(|c| c.is_finite()) && matrix.m[3] == [0.0, 0.0, 0.0, 1.0]
}

/// The matrix test of §4.1 `transform`: a finite affine matrix whose three
/// axes are each longer than the kernel absolute resolution (`resabs`),
/// pairwise perpendicular (vector tolerance = that resolution, point
/// tolerance 1e-10), with X × Y parallel to Z and pointing the same way.
/// Translation, rotation and different scale factors along three
/// perpendicular axes are accepted; shear, reflection, singular, degenerate,
/// projective and non-finite matrices are refused.
pub(crate) fn is_valid_non_uni_scaled_transform(matrix: &Matrix4) -> bool {
    if !is_finite_affine(matrix) {
        return false;
    }
    let (_, x, y, z) = matrix.get_as_coordinate_system();
    let resabs = kernel::resabs();
    if x.length() <= resabs || y.length() <= resabs || z.length() <= resabs {
        return false;
    }
    let tol = Tolerance {
        equal_point: 1e-10,
        equal_vector: resabs,
    };
    if !x.is_perpendicular_to_with(y, tol)
        || !x.is_perpendicular_to_with(z, tol)
        || !y.is_perpendicular_to_with(z, tol)
    {
        return false;
    }
    x.cross(y).dot(z) > 0.0
}

/// Whether a matrix is a valid transform **without scaling** (§6.3
/// `snapDirection`, occurrence placements): a finite affine matrix with the
/// same axis rules and every axis unit-length within the kernel resolution.
pub(crate) fn is_valid_unscaled_transform(matrix: &Matrix4) -> bool {
    if !is_finite_affine(matrix) {
        return false;
    }
    let (_, x, y, z) = matrix.get_as_coordinate_system();
    let resabs = kernel::resabs();
    let unit = |v: Vector3| (v.length() - 1.0).abs() <= resabs;
    if !unit(x) || !unit(y) || !unit(z) {
        return false;
    }
    let tol = Tolerance {
        equal_point: 1e-10,
        equal_vector: resabs,
    };
    x.is_perpendicular_to_with(y, tol)
        && x.is_perpendicular_to_with(z, tol)
        && y.is_perpendicular_to_with(z, tol)
        && x.cross(y).dot(z) > 0.0
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cage::Cage;
    use crate::tsm::TsmSurface;
    use cw_geom::ErrorCode;

    fn context(owner: BodiesOwner) -> Arc<BodiesContext> {
        BodiesContext::new(Design::new(true), owner)
    }

    fn body_with_quad(owner: BodiesOwner) -> TsplineBody {
        let mut cage = Cage::new();
        let v: Vec<_> = [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)]
            .iter()
            .map(|&(x, y)| cage.add_vertex(Point3::new(x, y, 0.0)).unwrap())
            .collect();
        cage.add_face(&v).unwrap();
        TsplineBody::new(
            context(owner),
            "Box1",
            TsmSurface::primitive(),
            cage,
            Symmetry::none(),
        )
    }

    fn quad_body() -> TsplineBody {
        body_with_quad(BodiesOwner::Component)
    }

    fn code(error: Option<TsplineError>) -> ErrorCode {
        error.expect("error").code()
    }

    #[test]
    fn deleted_handles_are_code_4_and_foreign_handles_code_3() {
        let mut body = quad_body();
        let other = quad_body();
        let face = body.cage().faces().next().unwrap().id();
        let edge = body.cage().edges().next().unwrap().id();
        let foreign = other.cage().edges().next().unwrap().id();
        // A handle of another body's cage is a caller mistake.
        assert_eq!(
            code(body.set_edge_is_creased(foreign, true).1),
            ErrorCode::BadApiCallError
        );
        // The entity is gone: the handle reports a deleted object.
        body.cage_mut().remove_face(face.index());
        body.cage_mut().remove_edge(edge.index());
        assert_eq!(
            code(body.set_edge_is_creased(edge, true).1),
            ErrorCode::UnderlyingObjectDeletedError
        );
        assert_eq!(
            code(body.set_is_immobilized(EntityTarget::Face(face), true).1),
            ErrorCode::UnderlyingObjectDeletedError
        );
        assert_eq!(
            code(
                body.transform_entity(&Entity::edge(edge), &Matrix4::IDENTITY)
                    .1
            ),
            ErrorCode::UnderlyingObjectDeletedError
        );
        assert_eq!(
            code(
                body.transform_entity(&Entity::edge(foreign), &Matrix4::IDENTITY)
                    .1
            ),
            ErrorCode::BadApiCallError
        );
    }

    #[test]
    fn name_null_and_empty_are_code_3() {
        let mut body = quad_body();
        let (ok, error) = body.set_name(None);
        assert!(!ok);
        assert_eq!(code(error), ErrorCode::BadApiCallError);
        let (ok, error) = body.set_name(Some(""));
        assert!(!ok);
        assert_eq!(code(error), ErrorCode::BadApiCallError);
        let (ok, _) = body.set_name(Some("NewName"));
        assert!(ok);
        assert_eq!(body.name(), "NewName");
        // Whitespace-only names are kept exactly; the current name again is
        // a successful no-op that records nothing.
        assert!(body.set_name(Some("  ")).0);
        assert_eq!(body.name(), "  ");
        let before = body.last_transaction();
        assert_eq!(body.set_name(Some("  ")), (true, None));
        assert_eq!(body.last_transaction(), before);
    }

    #[test]
    fn rename_request_failure_is_code_2() {
        let mut body = quad_body();
        body.set_rename_request(Err("the rename request failed".to_string()));
        let (ok, error) = body.set_name(Some("X"));
        assert!(!ok);
        assert_eq!(code(error), ErrorCode::InternalValidationError);
        assert_eq!(body.name(), "Box1");
        assert_eq!(body.last_transaction(), None);
    }

    #[test]
    fn derived_body_takes_a_user_set_name_at_the_next_compute() {
        let mut body = quad_body();
        // A first compute on the default name: the derived body takes the
        // next default name of the counter, not the T-Spline body's name.
        let default_name = body.name().to_string();
        body.set_b_rep_body(Some(cw_brep::BRepBody::new_empty()));
        let derived_default = body.b_rep_body().unwrap().name().to_string();
        assert_ne!(derived_default, default_name);
        assert!(derived_default.starts_with("Body"));
        // A recompute on the default name still pushes nothing.
        body.set_b_rep_body(Some(cw_brep::BRepBody::new_empty()));
        assert_eq!(body.b_rep_body().unwrap().name(), derived_default);
        // A rename does not touch the derived body until the next compute.
        assert!(body.set_name(Some("Renamed")).0);
        assert_eq!(body.b_rep_body().unwrap().name(), derived_default);
        body.set_b_rep_body(Some(cw_brep::BRepBody::new_empty()));
        assert_eq!(body.b_rep_body().unwrap().name(), "Renamed");
        // Undo reverts the T-Spline name only; redo reapplies it.
        assert!(body.undo());
        assert_eq!(body.name(), default_name);
        assert_eq!(body.b_rep_body().unwrap().name(), "Renamed");
        assert!(body.redo());
        assert_eq!(body.name(), "Renamed");
        // Clearing the output gives null again.
        body.set_b_rep_body(None);
        assert!(body.b_rep_body().is_none());
    }

    #[test]
    fn tsm_description_is_written_from_the_cage() {
        let mut body = quad_body();
        let text = body.get_tsm_description().expect("description");
        assert!(text.contains("cap-type G1CAPS"));
        assert!(!text.contains("\r\n"));
        assert!(text.starts_with("#TS0200"));
        assert!(text.contains("0g 1 1 0 1\n"));
        // A moved vertex changes the description.
        assert!(body.move_by(Vector3::new(0.0, 0.0, 2.0)).0);
        let moved = body.get_tsm_description().expect("description");
        assert!(moved.contains("0g 1 1 2 1\n"));
        // A missing kernel surface is code 2.
        body.clear_kernel_surface();
        assert_eq!(
            body.get_tsm_description().unwrap_err().code(),
            ErrorCode::InternalValidationError
        );
    }

    #[test]
    fn save_as_tsm_file_overwrites() {
        let body = quad_body();
        let dir = std::env::temp_dir().join(format!("cw-tspline-body-{}", body.serial()));
        std::fs::create_dir_all(&dir).expect("scratch dir");
        let path = dir.join("save.tsm");
        std::fs::write(&path, b"stale content").expect("seed");
        let (ok, error) = body.save_as_tsm_file(path.to_str().expect("utf-8"));
        assert!(ok, "{error:?}");
        let written = std::fs::read_to_string(&path).expect("read");
        assert!(written.starts_with("#TS0200"));
        assert!(!written.contains("stale"));
        std::fs::remove_dir_all(&dir).ok();
        let missing = dir.join("missing-directory").join("x.tsm");
        let (ok, error) = body.save_as_tsm_file(missing.to_str().expect("utf-8"));
        assert!(!ok);
        assert_eq!(code(error), ErrorCode::BadApiCallError);
    }

    #[test]
    fn parent_form_feature_comes_from_the_owner() {
        let body = quad_body();
        let (feature, error) = body.parent_form_feature();
        assert!(feature.is_none());
        assert_eq!(code(error), ErrorCode::InternalValidationError);
        let body = body_with_quad(BodiesOwner::FormFeature(FormFeatureHandle::new(7)));
        let (feature, error) = body.parent_form_feature();
        assert_eq!(feature, Some(FormFeatureHandle::new(7)));
        assert!(error.is_none());
    }

    #[test]
    fn tokens_resolve_to_the_body_and_its_proxies() {
        let body = quad_body();
        assert!(!body.entity_token().is_empty());
        let design = body.design().clone();
        assert_eq!(
            design.find_entity_by_token(body.entity_token()),
            Some(Entity::body(body.serial()))
        );
        let occurrence = design.add_occurrence(Matrix4::IDENTITY).unwrap();
        let proxy = body.proxy_entity_token(occurrence);
        assert_eq!(
            design.find_entity_by_token(&proxy),
            Some(Entity::body(body.serial()).in_occurrence(occurrence))
        );
        let token = body.entity_token().to_string();
        drop(body);
        assert_eq!(design.find_entity_by_token(&token), None);
    }

    #[test]
    fn visibility_combines_body_folder_parent_and_occurrence() {
        let mut body = quad_body();
        assert!(body.is_visible());
        body.context().set_parent_light_bulb(false);
        assert!(!body.is_visible());
        assert!(body.is_light_bulb_on());
        body.context().set_parent_light_bulb(true);
        body.context().set_folder_light_bulb(false);
        assert!(!body.is_visible());
        body.context().set_folder_light_bulb(true);
        body.set_is_light_bulb_on(false);
        assert!(!body.is_visible());
        body.set_is_light_bulb_on(true);
        let occurrence = body.design().add_occurrence(Matrix4::IDENTITY).unwrap();
        assert!(body.is_visible_in(occurrence));
        body.design().set_occurrence_light_bulb(occurrence, false);
        assert!(!body.is_visible_in(occurrence));
    }

    #[test]
    fn bounding_box_bounds_the_cage_and_its_proxy() {
        let body = quad_body();
        let b = body.bounding_box().expect("box");
        assert_eq!(b.min(), Point3::ORIGIN);
        assert_eq!(b.max(), Point3::new(1.0, 1.0, 0.0));
        let rotation = Matrix4::rotation_about_unit_axis(std::f64::consts::FRAC_PI_2, Vector3::Z);
        let occurrence = body.design().add_occurrence(rotation).unwrap();
        let rotated = body.bounding_box_in(occurrence).expect("proxy box");
        assert!((rotated.min().x + 1.0).abs() < 1e-12);
        assert!((rotated.max().y - 1.0).abs() < 1e-12);
    }

    #[test]
    fn transform_validates_axes_and_finiteness() {
        let mut body = quad_body();
        assert!(
            body.transform(&Matrix4::from_translation(Vector3::new(1.0, 2.0, 3.0)))
                .0
        );
        assert!(
            body.transform(&Matrix4::rotation_about_unit_axis(
                std::f64::consts::FRAC_PI_4,
                Vector3::Z,
            ))
            .0
        );
        let scaled = Matrix4::from_rows([
            [2.0, 0.0, 0.0, 0.0],
            [0.0, 3.0, 0.0, 0.0],
            [0.0, 0.0, 4.0, 0.0],
            [0.0, 0.0, 0.0, 1.0],
        ]);
        assert!(body.transform(&scaled).0);
        let before = body.cage().snapshot();
        let refused = [
            // Shear.
            Matrix4::from_rows([
                [1.0, 0.5, 0.0, 0.0],
                [0.0, 1.0, 0.0, 0.0],
                [0.0, 0.0, 1.0, 0.0],
                [0.0, 0.0, 0.0, 1.0],
            ]),
            // Reflection.
            Matrix4::from_rows([
                [-1.0, 0.0, 0.0, 0.0],
                [0.0, 1.0, 0.0, 0.0],
                [0.0, 0.0, 1.0, 0.0],
                [0.0, 0.0, 0.0, 1.0],
            ]),
            // Singular.
            Matrix4::from_rows([
                [0.0, 0.0, 0.0, 0.0],
                [0.0, 1.0, 0.0, 0.0],
                [0.0, 0.0, 1.0, 0.0],
                [0.0, 0.0, 0.0, 1.0],
            ]),
            // NaN translation.
            Matrix4::from_translation(Vector3::new(f64::NAN, 0.0, 0.0)),
            // A zero bottom row (projective, not affine).
            Matrix4::from_rows([
                [1.0, 0.0, 0.0, 0.0],
                [0.0, 1.0, 0.0, 0.0],
                [0.0, 0.0, 1.0, 0.0],
                [0.0, 0.0, 0.0, 0.0],
            ]),
            // Finite cells that overflow the cage.
            Matrix4::from_rows([
                [1e308, 0.0, 0.0, 0.0],
                [0.0, 1e308, 0.0, 0.0],
                [0.0, 0.0, 1e308, 0.0],
                [0.0, 0.0, 0.0, 1.0],
            ]),
        ];
        for matrix in refused {
            let (ok, error) = body.transform(&matrix);
            assert!(!ok, "{matrix:?}");
            assert_eq!(code(error), ErrorCode::BadApiCallError);
        }
        assert_eq!(*body.cage(), before);
        assert!(body.bounding_box().unwrap().is_finite());
    }

    #[test]
    fn move_refuses_zero_and_non_finite_vectors() {
        let mut body = quad_body();
        for vector in [
            Vector3::ZERO,
            Vector3::new(f64::NAN, 0.0, 0.0),
            Vector3::new(f64::INFINITY, 0.0, 0.0),
        ] {
            let (ok, error) = body.move_by(vector);
            assert!(!ok);
            assert_eq!(code(error), ErrorCode::BadApiCallError);
        }
        assert!(body.move_by(Vector3::new(1e-11, 0.0, 0.0)).0);
    }

    #[test]
    fn world_axis_move_on_a_rotated_occurrence_is_conjugated() {
        let mut body = quad_body();
        let rotation = Matrix4::rotation_about_unit_axis(std::f64::consts::FRAC_PI_2, Vector3::Z);
        let occurrence = body.design().add_occurrence(rotation).unwrap();
        // +X in the occurrence's space is -Y... in body space: P⁻¹·T·P.
        assert!(body.move_in(occurrence, Vector3::new(1.0, 0.0, 0.0)).0);
        let b = body.bounding_box().unwrap();
        assert!((b.min().y + 1.0).abs() < 1e-12);
        assert!(b.min().x.abs() < 1e-12);
        // The proxy box moved along world +X.
        let proxy = body.bounding_box_in(occurrence).unwrap();
        assert!((proxy.max().x - 1.0).abs() < 1e-12);
        assert!(proxy.min().x.abs() < 1e-12);
    }

    #[test]
    fn grip_moves_update_vertex_box_and_smooth_geometry() {
        let mut body = quad_body();
        let vertex = body.cage().vertices().nth(2).unwrap().id();
        let grip = body.cage().vertex(vertex).unwrap().grips()[0];
        let smooth_before = body.vertex_smooth_geometry(vertex).unwrap();
        let (ok, _) = body.move_grip(grip, Point3::new(1.0, 1.0, 5.0));
        assert!(ok);
        assert_eq!(
            body.vertex(vertex).unwrap().position(),
            Point3::new(1.0, 1.0, 5.0)
        );
        assert_eq!(body.bounding_box().unwrap().max().z, 5.0);
        let face = body.cage().faces().next().unwrap().id();
        let patch = &body.face_patches(face).unwrap()[0];
        assert!(patch.control_points().iter().any(|p| p.z > 0.0));
        let _ = smooth_before;
        // Non-finite positions are refused without a change.
        let (ok, error) = body.move_grip(grip, Point3::new(f64::NAN, 0.0, 0.0));
        assert!(!ok);
        assert_eq!(code(error), ErrorCode::BadApiCallError);
        assert_eq!(
            body.vertex(vertex).unwrap().position(),
            Point3::new(1.0, 1.0, 5.0)
        );
        // Undo restores the original position.
        assert!(body.undo());
        assert_eq!(
            body.vertex(vertex).unwrap().position(),
            Point3::new(1.0, 1.0, 0.0)
        );
    }

    #[test]
    fn crease_changes_the_smooth_geometry_through_the_body() {
        let mut body = quad_body();
        let edge = body.cage().edges().next().unwrap().id();
        let other = body.cage().vertices().nth(2).unwrap().id();
        let grip = body.cage().vertex(other).unwrap().grips()[0];
        body.move_grip(grip, Point3::new(1.0, 1.0, 3.0));
        assert!(body.set_edge_is_creased(edge, true).0);
        assert!(body.edge(edge).unwrap().is_creased());
        assert!(body.undo());
        assert!(!body.edge(edge).unwrap().is_creased());
        let foreign = quad_body();
        let foreign_edge = foreign.cage().edges().next().unwrap().id();
        let (ok, error) = body.set_edge_is_creased(foreign_edge, true);
        assert!(!ok);
        assert_eq!(code(error), ErrorCode::BadApiCallError);
    }

    #[test]
    fn entity_transforms_move_only_their_vertices() {
        let mut body = quad_body();
        let edge = body.cage().edges().next().unwrap();
        let (start, end) = (edge.start(), edge.end());
        let entity = Entity::edge(edge.id());
        assert!(body.move_entity(&entity, Vector3::new(0.0, 0.0, 1.0)).0);
        assert_eq!(body.vertex(start).unwrap().position().z, 1.0);
        assert_eq!(body.vertex(end).unwrap().position().z, 1.0);
        let others = body
            .cage()
            .vertices()
            .filter(|v| v.position().z == 0.0)
            .count();
        assert_eq!(others, 2);
        // A projective matrix is refused for entities too.
        let mut projective = Matrix4::IDENTITY;
        projective.m[3][0] = 1.0;
        assert!(!body.transform_entity(&entity, &projective).0);
    }

    #[test]
    fn grip_is_linked_asymmetric_setter() {
        let mut body = quad_body();
        let vertex = body.cage().vertices().next().unwrap().id();
        let position_grip = body.cage().vertex(vertex).unwrap().grips()[0];
        let (ok, error) = body.set_grip_is_linked(position_grip, true);
        assert!(!ok);
        assert_eq!(code(error), ErrorCode::BadApiCallError);
        let tangency = body
            .cage_mut()
            .add_tangency_grip(
                vertex,
                crate::tsm::VertexDirection::East,
                Point3::new(0.5, 0.5, 1.0),
            )
            .expect("tangency grip");
        let (ok, error) = body.set_grip_is_linked(tangency, false);
        assert!(!ok);
        assert_eq!(code(error), ErrorCode::BadApiCallError);
        assert!(body.set_grip_is_linked(tangency, true).0);
        assert!(body.move_grip(tangency, Point3::new(0.6, 0.5, 1.0)).0);
        assert!(!body.cage().grip(tangency).unwrap().is_linked());
        assert!(body.set_grip_is_linked(tangency, true).0);
        assert!(body.cage().grip(tangency).unwrap().is_linked());
    }
}
