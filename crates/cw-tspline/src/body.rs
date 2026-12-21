//! `TSplineBody` (§4.1): the body object — name with its rename side effect,
//! the TSM description and file save, the cage collections, the bounding box
//! of the control frame, the shared `transform`/`move` path and the grip
//! `isLinked` setter.
//!
//! Error channel (§2): failures carry code **3** for caller mistakes and code
//! **2** for internal post-condition failures; the caller sees the neutral
//! value (`false`, null, empty) with the code and message.
//!
//! Entity resolution for the manager (§6) goes through a process-wide registry
//! mapping each cage entity (kind tag, collection index) to the serial of the
//! body that owns it; the serial is a process-wide counter assigned at body
//! creation. The registry is the model's stand-in for the proxy token of §2.

use std::collections::HashMap;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::{Mutex, MutexGuard, OnceLock};

use cw_math::tolerance::kernel;
use cw_math::{Matrix4, Point3, Tolerance, Vector3};

use crate::cage::{Cage, CageBox, CageEdgeId, CageFaceId, CageGripId, CageVertexId};
use crate::enums::{DisplayMode, FormInsertionMode};
use crate::error::TsplineError;
use crate::manager::{Entity, InsertPointLocation};
use crate::tsm::{CapType, TsmSurface, write_tsm};

/// The process-wide serial counter for T-Spline bodies.
static NEXT_BODY_SERIAL: AtomicUsize = AtomicUsize::new(0);

/// The entity-owner registry key: a cage entity kind tag (0 face, 1 edge,
/// 2 vertex, 3 grip) and its collection index.
type EntityKey = (u8, u32);

/// Maps a cage entity — a kind tag (0 face, 1 edge, 2 vertex, 3 grip) and its
/// collection index — to the serials of **every live body** that owns an
/// entity with that key (§2 proxy model). Cage ids are per-cage collection
/// indices, so two live bodies share every key; resolution through the
/// manager's body list (§6) picks the owner that belongs to it.
fn entity_owners() -> &'static Mutex<HashMap<EntityKey, Vec<usize>>> {
    static OWNERS: OnceLock<Mutex<HashMap<EntityKey, Vec<usize>>>> = OnceLock::new();
    OWNERS.get_or_init(|| Mutex::new(HashMap::new()))
}

fn owners_lock() -> MutexGuard<'static, HashMap<EntityKey, Vec<usize>>> {
    entity_owners()
        .lock()
        .expect("the entity-owner registry is not poisoned")
}

/// The registry key of a cage entity, or `None` for a body or a null entity.
fn entity_key(entity: &Entity) -> Option<(u8, u32)> {
    match entity {
        Entity::Face(id) => Some((0, id.index())),
        Entity::Edge(id) => Some((1, id.index())),
        Entity::Vertex(id) => Some((2, id.index())),
        Entity::Grip(id) => Some((3, id.index())),
        Entity::Body(_) | Entity::Null => None,
    }
}

/// The serials of every live body that owns the entity, in registration
/// order; empty for a null entity or an entity no live body owns (stale or
/// foreign).
pub(crate) fn owner_serials(entity: &Entity) -> Vec<usize> {
    match entity {
        Entity::Body(serial) => vec![*serial],
        Entity::Null => Vec::new(),
        _ => {
            let Some(key) = entity_key(entity) else {
                return Vec::new();
            };
            owners_lock().get(&key).cloned().unwrap_or_default()
        }
    }
}

/// The serial of the first live body that owns the entity. The manager's
/// §6.3 resolution uses [`owner_serials`] (it must check every owner); this
/// first-owner variant is reserved for the single-owner entity paths.
#[allow(dead_code)]
pub(crate) fn owner_of_entity(entity: &Entity) -> Option<usize> {
    match entity {
        Entity::Body(serial) => Some(*serial),
        Entity::Null => None,
        _ => {
            let key = entity_key(entity)?;
            owners_lock()
                .get(&key)
                .and_then(|owners| owners.first().copied())
        }
    }
}

/// Registers every entity of the cage under the body serial.
fn register_cage(serial: usize, cage: &Cage) {
    let mut owners = owners_lock();
    for (tag, len) in [
        (0u8, cage.faces().len()),
        (1, cage.edges().len()),
        (2, cage.vertices().len()),
        (3, cage.grips().len()),
    ] {
        for index in 0..len as u32 {
            let entry = owners.entry((tag, index)).or_default();
            if entry.last() != Some(&serial) {
                entry.push(serial);
            }
        }
    }
}

/// Removes every entity of the cage from the registry.
fn unregister_cage(serial: usize, cage: &Cage) {
    let mut owners = owners_lock();
    for (tag, len) in [
        (0u8, cage.faces().len()),
        (1, cage.edges().len()),
        (2, cage.vertices().len()),
        (3, cage.grips().len()),
    ] {
        for index in 0..len as u32 {
            if let Some(entry) = owners.get_mut(&(tag, index)) {
                entry.retain(|&s| s != serial);
                if entry.is_empty() {
                    owners.remove(&(tag, index));
                }
            }
        }
    }
}

/// An opaque handle to the owning form feature (§4.1 `parentFormFeature`).
///
/// The feature object itself lives in the features layer, which this crate
/// does not depend on; the handle carries identity only. Whether every
/// direct-modeling T-Spline body lacks a feature reference (and so always
/// produces the code-2 error) is UNCERTAIN-87.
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

/// The insertPoint record of one face (§6.5): the recorded mode and the
/// accumulated locations.
#[derive(Debug)]
struct InsertPointRecord {
    mode: FormInsertionMode,
    locations: Vec<InsertPointLocation>,
}

/// A T-Spline body (§4.1): a control frame (cage) and the API-visible state
/// around it.
#[derive(Debug)]
pub struct TsplineBody {
    serial: usize,
    name: String,
    display_mode: DisplayMode,
    is_light_bulb_on: bool,
    cage: Cage,
    /// The kernel surface backing `getTSMDescription` and `saveAsTSMFile`
    /// (§4.1): a missing surface is an internal error (code 2).
    tsm: Option<TsmSurface>,
    /// The derived B-Rep body: null unless the timeline is rolled past the
    /// owning form feature (§4.1 `bRepBody`).
    b_rep_body: Option<cw_brep::BRepBody>,
    /// The stored T-Spline feature reference (§4.1 `parentFormFeature`).
    parent_form_feature: Option<FormFeatureHandle>,
    /// The browser token (§2 `entityToken`).
    entity_token: String,
    /// The injected outcome of the undoable rename request (§4.1: a failed
    /// request is code 2). The default succeeds.
    rename_request: Result<(), String>,
    /// The name the derived B-Rep body carries after a successful rename
    /// (§4.1 side effect). When the derived body shows the new name — at
    /// once, after recompute, across undo/redo — is decided below the API
    /// layer (UNCERTAIN-04).
    derived_brep_name: Option<String>,
    /// Per-face insertPoint records (§6.5).
    insert_points: HashMap<CageFaceId, InsertPointRecord>,
}

impl TsplineBody {
    /// A body with the given name and kernel surface. Used by the creation
    /// builders; the cage entities are registered under the new serial.
    pub(crate) fn new(name: &str, tsm: TsmSurface, cage: Cage) -> Self {
        let serial = NEXT_BODY_SERIAL.fetch_add(1, Ordering::Relaxed);
        let body = Self {
            serial,
            name: name.to_string(),
            display_mode: DisplayMode::ControlFrameAndSmooth,
            is_light_bulb_on: true,
            cage,
            tsm: Some(tsm),
            b_rep_body: None,
            parent_form_feature: None,
            entity_token: String::new(),
            rename_request: Ok(()),
            derived_brep_name: None,
            insert_points: HashMap::new(),
        };
        register_cage(serial, &body.cage);
        body
    }

    /// The process-wide serial of this body (§2 proxy model).
    #[must_use]
    pub const fn serial(&self) -> usize {
        self.serial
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
    /// undoable rename request runs on the body's asset; a failed request is
    /// code 2. Duplicate names are not checked here. Side effect: the B-Rep
    /// body derived from this T-Spline is renamed too (when it exists).
    pub fn set_name(&mut self, name: Option<&str>) -> (bool, Option<TsplineError>) {
        let Some(name) = name else {
            return (
                false,
                Some(TsplineError::validation_message("a null name string")),
            );
        };
        // The conversion to the internal string type; an empty result is
        // refused. The model's conversion is the identity on UTF-8.
        if name.is_empty() {
            return (
                false,
                Some(TsplineError::validation_message("an empty converted name")),
            );
        }
        // The undoable rename request. The model's request succeeds unless a
        // failure was injected; a failed request is code 2 carrying its text.
        if let Err(text) = &self.rename_request {
            return (false, Some(TsplineError::internal(text.clone())));
        }
        self.name = name.to_string();
        // Side effect: the derived B-Rep body is renamed too.
        if self.b_rep_body.is_some() {
            self.derived_brep_name = Some(name.to_string());
        }
        (true, None)
    }

    /// Injects the outcome of the rename request (test seam for §4.1's
    /// failed-request code 2).
    pub fn set_rename_request(&mut self, result: Result<(), String>) {
        self.rename_request = result;
    }

    /// The name the derived B-Rep body carries (§4.1 side effect), when a
    /// derived body exists and has been renamed.
    #[must_use]
    pub fn derived_brep_name(&self) -> Option<&str> {
        self.derived_brep_name.as_deref()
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

    /// Effective visibility: this body's bulb combined with the Bodies-folder
    /// and parent bulbs. The folder and parent state lives above this layer;
    /// the model reports the body's own bulb.
    #[must_use]
    pub const fn is_visible(&self) -> bool {
        self.is_light_bulb_on
    }

    /// The browser token (§2 `entityToken`).
    #[must_use]
    pub fn entity_token(&self) -> &str {
        &self.entity_token
    }

    /// The derived B-Rep body: null unless the timeline is rolled past the
    /// owning form feature (§4.1).
    #[must_use]
    pub fn b_rep_body(&self) -> Option<cw_brep::BRepBody> {
        self.b_rep_body.clone()
    }

    /// Sets the derived B-Rep body (the timeline rolling past the form
    /// feature is a document-layer event).
    pub fn set_b_rep_body(&mut self, body: Option<cw_brep::BRepBody>) {
        self.b_rep_body = body;
    }

    /// Sets the stored form-feature reference (the creation builders and the
    /// document layer own this state).
    pub fn set_parent_form_feature(&mut self, handle: Option<FormFeatureHandle>) {
        self.parent_form_feature = handle;
    }

    // ------------------------------------------------------------------
    // cage collections (§4.6)
    // ------------------------------------------------------------------

    /// The cage (the control frame behind the four collections).
    #[must_use]
    pub const fn cage(&self) -> &Cage {
        &self.cage
    }

    /// The mutable cage.
    pub const fn cage_mut(&mut self) -> &mut Cage {
        &mut self.cage
    }

    /// The face with the id, or `None` when it dangles.
    #[must_use]
    pub fn face(&self, id: CageFaceId) -> Option<&crate::cage::CageFace> {
        self.cage.face(id)
    }

    /// The edge with the id, or `None` when it dangles.
    #[must_use]
    pub fn edge(&self, id: CageEdgeId) -> Option<&crate::cage::CageEdge> {
        self.cage.edge(id)
    }

    /// The vertex with the id, or `None` when it dangles.
    #[must_use]
    pub fn vertex(&self, id: CageVertexId) -> Option<&crate::cage::CageVertex> {
        self.cage.vertex(id)
    }

    /// The grip with the id, or `None` when it dangles.
    #[must_use]
    pub fn grip(&self, id: CageGripId) -> Option<&crate::cage::CageGrip> {
        self.cage.grip(id)
    }

    /// Adds a cage edge through the shared builder and registers it.
    pub fn add_cage_edge(&mut self, start: CageVertexId, end: CageVertexId) -> CageEdgeId {
        let id = self.cage.add_edge(start, end);
        let mut owners = owners_lock();
        let entry = owners.entry((1, id.index())).or_default();
        if entry.last() != Some(&self.serial) {
            entry.push(self.serial);
        }
        id
    }

    /// Adds a cage face through the shared builder and registers it.
    pub fn add_cage_face(
        &mut self,
        edges: Vec<CageEdgeId>,
        vertices: Vec<CageVertexId>,
    ) -> CageFaceId {
        let id = self.cage.add_face(edges, vertices);
        let mut owners = owners_lock();
        let entry = owners.entry((0, id.index())).or_default();
        if entry.last() != Some(&self.serial) {
            entry.push(self.serial);
        }
        id
    }

    // ------------------------------------------------------------------
    // TSM (§4.1, §5.4)
    // ------------------------------------------------------------------

    /// The TSM description of the body (§4.1 `getTSMDescription`).
    ///
    /// Before writing, the cap-continuity setting is read and, when it is
    /// anything other than 1, the original surface is saved to the kernel
    /// cache and the written surface is forced to cap type 1 — so every result
    /// carries the `cap-type G1CAPS` header line. Reals are written with 18
    /// significant digits and a single LF line terminator (§5.4). A missing
    /// surface or a failed save is an internal error (code 2).
    pub fn get_tsm_description(&self) -> Result<String, TsplineError> {
        let Some(surface) = self.tsm_surface() else {
            return Err(TsplineError::internal("the body has no T-Spline surface"));
        };
        // The forcing itself is unconditional: cap type 1 on the locked
        // surface that is written.
        let mut forced = surface.clone();
        forced.cap_type = CapType::G1;
        Ok(write_tsm(&forced))
    }

    /// Writes the TSM to a full path, **overwriting** any existing file
    /// (§4.1 `saveAsTSMFile`). Returns false on failure; a non-OK status is
    /// code 3 carrying the status text. The filename pointer is not
    /// null-checked by the original (both bindings always pass a string); the
    /// model takes a `&str`. For a proxy, no assembly transform is applied.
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

    /// The kernel surface backing the TSM members, for the creation builders.
    pub(crate) fn tsm_surface(&self) -> Option<&TsmSurface> {
        self.tsm.as_ref()
    }

    /// Replaces the kernel surface (the creation builders install the
    /// primitive's surface). Reserved for the creation and edit paths that
    /// install a surface on an existing body; the builders of §5 pass it
    /// through [`TsplineBody::new`](Self::new).
    #[allow(dead_code)]
    pub(crate) fn set_tsm_surface(&mut self, surface: TsmSurface) {
        self.tsm = Some(surface);
    }

    /// The owning form feature (§4.1 `parentFormFeature`).
    ///
    /// When the stored reference has no target the getter does **not** return
    /// null quietly: it raises an internal error (code 2) and the caller gets
    /// null with an error.
    pub fn parent_form_feature(&self) -> (Option<FormFeatureHandle>, Option<TsplineError>) {
        match self.parent_form_feature {
            Some(handle) => (Some(handle), None),
            None => (
                None,
                Some(TsplineError::internal(
                    "the body has no owning form feature",
                )),
            ),
        }
    }

    // ------------------------------------------------------------------
    // bounding box (§4.1)
    // ------------------------------------------------------------------

    /// The bounding box of the body (cm). It bounds the **control frame
    /// (cage)**, not the limit surface. A missing surface or frame mesh is
    /// code 2.
    pub fn bounding_box(&self) -> Result<CageBox, TsplineError> {
        if self.tsm.is_none() {
            return Err(TsplineError::internal(
                "the body has no surface or frame mesh",
            ));
        }
        self.cage
            .bounding_box()
            .ok_or_else(|| TsplineError::internal("the body has no surface or frame mesh"))
    }

    /// The proxy rule (§4.1 `boundingBox`): map **all eight corners** of the
    /// body-space box through the proxy transform and return the
    /// axis-aligned box of the eight results, so a rotated occurrence gets a
    /// box that contains the whole transformed cage box.
    pub fn bounding_box_with_proxy(&self, proxy: &Matrix4) -> Result<CageBox, TsplineError> {
        Ok(self.bounding_box()?.transformed(proxy))
    }

    // ------------------------------------------------------------------
    // transform / move (§4.1, §4.7)
    // ------------------------------------------------------------------

    /// Applies the matrix to every cage vertex (§4.1 `transform`).
    ///
    /// The matrix must pass the non-uniformly-scaled-transform test: each
    /// axis longer than the kernel absolute resolution, the three axes
    /// pairwise perpendicular at that resolution (point tolerance 1e-10),
    /// and X × Y pointing the same way as Z (positive handedness).
    /// **Shear, reflection (negative determinant), singular and degenerate
    /// matrices are refused** with code 3. The API layer makes no edit-mode
    /// or design-type check before a direct cage edit (§4.7); a failed
    /// request status becomes code 3 carrying its text — the model's request
    /// always succeeds.
    pub fn transform(&mut self, matrix: &Matrix4) -> (bool, Option<TsplineError>) {
        if !is_valid_non_uni_scaled_transform(matrix) {
            return (false, Some(TsplineError::validation("matrix")));
        }
        self.cage.transform(matrix);
        (true, None)
    }

    /// Translates every cage vertex by the vector (§4.1 `move`).
    ///
    /// A null vector, a vector of a foreign implementation and a vector that
    /// is zero-length under the global tolerance are all code 3. The vector
    /// becomes a translation matrix and shares the transform path.
    pub fn move_by(&mut self, vector: Vector3) -> (bool, Option<TsplineError>) {
        if vector.is_zero_length() {
            return (false, Some(TsplineError::validation("vector")));
        }
        self.transform(&Matrix4::from_translation(vector))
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
    /// is a successful no-op. Otherwise one undoable re-link request runs on
    /// the selected grip; a missing body node, asset or request object on that
    /// path is an internal error (code 2) — the model's request always
    /// succeeds.
    pub fn set_grip_is_linked(
        &mut self,
        grip: CageGripId,
        value: bool,
    ) -> (bool, Option<TsplineError>) {
        let Some(g) = self.cage.grip(grip) else {
            return (false, Some(TsplineError::validation("grip")));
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
                // A successful no-op.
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
        // The undoable update-positions request with its re-link flag.
        if let Some(g) = self.cage.grip_mut(grip) {
            g.set_is_linked(value);
        }
        (true, None)
    }

    /// Moves a grip: moving or transforming a grip unlinks it (§4.5).
    pub fn move_grip(&mut self, grip: CageGripId, position: Point3) -> bool {
        let Some(g) = self.cage.grip_mut(grip) else {
            return false;
        };
        g.set_position(position);
        g.set_is_linked(false);
        true
    }

    // ------------------------------------------------------------------
    // insertPoint records (§6.5)
    // ------------------------------------------------------------------

    /// The insertPoint mode recorded for the face (§6.5).
    #[must_use]
    pub fn insert_point_mode(&self, face: CageFaceId) -> FormInsertionMode {
        self.insert_points
            .get(&face)
            .map(|r| r.mode)
            .unwrap_or(FormInsertionMode::Simple)
    }

    /// Sets the insertPoint mode of the face.
    pub fn set_insert_point_mode(&mut self, face: CageFaceId, mode: FormInsertionMode) {
        self.insert_points
            .entry(face)
            .or_insert_with(|| InsertPointRecord {
                mode: FormInsertionMode::Simple,
                locations: Vec::new(),
            })
            .mode = mode;
    }

    /// Empties the recorded insertPoint locations of the face (§6.5: a mode
    /// change empties the input).
    pub fn clear_insert_point_locations(&mut self, face: CageFaceId) {
        if let Some(record) = self.insert_points.get_mut(&face) {
            record.locations.clear();
        }
    }

    /// Records an insertPoint location on the face (§6.5).
    pub fn record_insert_point_location(
        &mut self,
        face: CageFaceId,
        location: InsertPointLocation,
    ) {
        self.insert_points
            .entry(face)
            .or_insert_with(|| InsertPointRecord {
                mode: FormInsertionMode::Simple,
                locations: Vec::new(),
            })
            .locations
            .push(location);
    }

    /// The recorded insertPoint locations of the face (§6.5).
    #[must_use]
    pub fn insert_point_locations(&self, face: CageFaceId) -> &[InsertPointLocation] {
        self.insert_points
            .get(&face)
            .map(|r| r.locations.as_slice())
            .unwrap_or(&[])
    }
}

impl Drop for TsplineBody {
    fn drop(&mut self) {
        unregister_cage(self.serial, &self.cage);
    }
}

/// The matrix test of §4.1 `transform`:
/// `isValidNonUniScaledTransformMatrix`.
///
/// The test ignores the translation and reads the matrix's three axis vectors.
/// It accepts the matrix only when (a) each axis is longer than the kernel
/// absolute resolution (`resabs`), (b) the three axes are pairwise
/// perpendicular (vector tolerance = that resolution, point tolerance 1e-10),
/// and (c) X × Y is parallel to Z and points the same way (positive
/// handedness). Translation, rotation and different scale factors along three
/// perpendicular axes are accepted; shear, reflection, singular and degenerate
/// matrices are refused.
fn is_valid_non_uni_scaled_transform(matrix: &Matrix4) -> bool {
    let (_, x, y, z) = matrix.get_as_coordinate_system();
    let resabs = kernel::resabs();
    // (a) each axis is longer than the absolute resolution.
    if x.length() <= resabs || y.length() <= resabs || z.length() <= resabs {
        return false;
    }
    // (b) pairwise perpendicular, vector tolerance = resabs, point tolerance
    // 1e-10.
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
    // (c) X × Y points the same way as Z (positive handedness). Parallelism to
    // Z follows from (b); the sign test refuses reflection.
    x.cross(y).dot(z) > 0.0
}

/// Whether a matrix is a valid transform **without scaling** (§6.3
/// `snapDirection`): the same axis rules with every axis unit-length within
/// the kernel resolution.
pub(crate) fn is_valid_unscaled_transform(matrix: &Matrix4) -> bool {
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

    fn body_with_box_cage() -> TsplineBody {
        // A minimal cage: one quad face.
        let mut cage = Cage::new();
        let a = cage.add_vertex(Point3::ORIGIN);
        let b = cage.add_vertex(Point3 {
            x: 1.0,
            y: 0.0,
            z: 0.0,
        });
        let c = cage.add_vertex(Point3 {
            x: 1.0,
            y: 1.0,
            z: 0.0,
        });
        let d = cage.add_vertex(Point3 {
            x: 0.0,
            y: 1.0,
            z: 0.0,
        });
        let e0 = cage.add_edge(a, b);
        let e1 = cage.add_edge(b, c);
        let e2 = cage.add_edge(c, d);
        let e3 = cage.add_edge(d, a);
        cage.add_face(vec![e0, e1, e2, e3], vec![a, b, c, d]);
        TsplineBody::new("Box1", TsmSurface::new(), cage)
    }

    #[test]
    fn name_null_and_empty_are_code_3() {
        let mut body = body_with_box_cage();
        let (ok, error) = body.set_name(None);
        assert!(!ok);
        assert_eq!(error.expect("error").code(), ErrorCode::BadApiCallError);
        let (ok, error) = body.set_name(Some(""));
        assert!(!ok);
        assert_eq!(error.expect("error").code(), ErrorCode::BadApiCallError);
        // A valid name is stored.
        let (ok, _) = body.set_name(Some("NewName"));
        assert!(ok);
        assert_eq!(body.name(), "NewName");
    }

    #[test]
    fn rename_request_failure_is_code_2() {
        let mut body = body_with_box_cage();
        body.set_rename_request(Err("the rename request failed".to_string()));
        let (ok, error) = body.set_name(Some("X"));
        assert!(!ok);
        assert_eq!(
            error.expect("error").code(),
            ErrorCode::InternalValidationError
        );
        // The old name stays in place.
        assert_eq!(body.name(), "Box1");
    }

    #[test]
    fn rename_renames_the_derived_brep_body_too() {
        let mut body = body_with_box_cage();
        // No derived body yet: no side effect.
        let (ok, _) = body.set_name(Some("Renamed"));
        assert!(ok);
        assert!(body.derived_brep_name().is_none());
        // With a derived B-Rep body the rename side effect applies (§4.1).
        body.set_b_rep_body(Some(cw_brep::BRepBody::new_empty()));
        let (ok, _) = body.set_name(Some("Renamed2"));
        assert!(ok);
        assert_eq!(body.derived_brep_name(), Some("Renamed2"));
    }

    #[test]
    fn tsm_description_forces_g1caps() {
        let body = body_with_box_cage();
        let text = body.get_tsm_description().expect("description");
        // §4.1: every result carries the cap-type G1CAPS header line, single
        // LF terminators and 18-significant-digit reals.
        assert!(text.contains("cap-type G1CAPS"));
        assert!(!text.contains("\r\n"));
        assert!(text.starts_with("#TS0200"));
    }

    #[test]
    fn save_as_tsm_file_overwrites() {
        let body = body_with_box_cage();
        let path = std::env::temp_dir().join("cw_tspline_save_test.tsm");
        // An existing file is overwritten.
        std::fs::write(&path, b"stale content").expect("seed");
        let (ok, error) = body.save_as_tsm_file(path.to_str().expect("utf-8"));
        assert!(ok, "{error:?}");
        let written = std::fs::read_to_string(&path).expect("read");
        assert!(written.starts_with("#TS0200"));
        assert!(!written.contains("stale"));
        std::fs::remove_file(&path).ok();
        // An unwritable path is code 3 with the status text.
        let (ok, error) = body.save_as_tsm_file("/nonexistent-directory/x.tsm");
        assert!(!ok);
        assert_eq!(error.expect("error").code(), ErrorCode::BadApiCallError);
    }

    #[test]
    fn parent_form_feature_without_target_is_code_2() {
        let body = body_with_box_cage();
        let (feature, error) = body.parent_form_feature();
        assert!(feature.is_none());
        assert_eq!(
            error.expect("error").code(),
            ErrorCode::InternalValidationError
        );
        // With a stored reference the getter returns it.
        let mut body = body_with_box_cage();
        body.set_parent_form_feature(Some(FormFeatureHandle::new(7)));
        let (feature, error) = body.parent_form_feature();
        assert_eq!(feature, Some(FormFeatureHandle::new(7)));
        assert!(error.is_none());
    }

    #[test]
    fn bounding_box_bounds_the_cage() {
        let body = body_with_box_cage();
        let b = body.bounding_box().expect("box");
        assert_eq!(b.min(), Point3::ORIGIN);
        assert_eq!(
            b.max(),
            Point3 {
                x: 1.0,
                y: 1.0,
                z: 0.0
            }
        );
    }

    #[test]
    fn transform_validates_axes() {
        let mut body = body_with_box_cage();
        // A pure translation is valid.
        let (ok, _) = body.transform(&Matrix4::from_translation(Vector3::new(1.0, 2.0, 3.0)));
        assert!(ok);
        // A rotation is valid.
        let (ok, _) = body.transform(&Matrix4::rotation_about_unit_axis(
            std::f64::consts::FRAC_PI_4,
            Vector3::Z,
        ));
        assert!(ok);
        // Non-uniform scale along three perpendicular axes is valid.
        let scaled = Matrix4::from_rows([
            [2.0, 0.0, 0.0, 0.0],
            [0.0, 3.0, 0.0, 0.0],
            [0.0, 0.0, 4.0, 0.0],
            [0.0, 0.0, 0.0, 1.0],
        ]);
        let (ok, _) = body.transform(&scaled);
        assert!(ok);
        // Shear is refused with code 3.
        let shear = Matrix4::from_rows([
            [1.0, 0.5, 0.0, 0.0],
            [0.0, 1.0, 0.0, 0.0],
            [0.0, 0.0, 1.0, 0.0],
            [0.0, 0.0, 0.0, 1.0],
        ]);
        let (ok, error) = body.transform(&shear);
        assert!(!ok);
        assert_eq!(error.expect("error").code(), ErrorCode::BadApiCallError);
        // Reflection (negative determinant) is refused.
        let reflected = Matrix4::from_rows([
            [-1.0, 0.0, 0.0, 0.0],
            [0.0, 1.0, 0.0, 0.0],
            [0.0, 0.0, 1.0, 0.0],
            [0.0, 0.0, 0.0, 1.0],
        ]);
        let (ok, error) = body.transform(&reflected);
        assert!(!ok);
        assert_eq!(error.expect("error").code(), ErrorCode::BadApiCallError);
        // A singular (zero-axis) matrix is refused.
        let singular = Matrix4::from_rows([
            [0.0, 0.0, 0.0, 0.0],
            [0.0, 1.0, 0.0, 0.0],
            [0.0, 0.0, 1.0, 0.0],
            [0.0, 0.0, 0.0, 1.0],
        ]);
        let (ok, error) = body.transform(&singular);
        assert!(!ok);
        assert_eq!(error.expect("error").code(), ErrorCode::BadApiCallError);
    }

    #[test]
    fn move_zero_length_is_code_3() {
        let mut body = body_with_box_cage();
        let (ok, error) = body.move_by(Vector3::ZERO);
        assert!(!ok);
        assert_eq!(error.expect("error").code(), ErrorCode::BadApiCallError);
        // A tiny-but-nonzero vector passes the global tolerance and moves.
        let (ok, _) = body.move_by(Vector3::new(1e-11, 0.0, 0.0));
        assert!(ok);
    }

    #[test]
    fn grip_is_linked_asymmetric_setter() {
        let mut body = body_with_box_cage();
        // §4.5: the position grip of a vertex is not a tangency handle.
        let vertex = body.cage().vertices()[0].id();
        let position_grip = body.cage().vertex(vertex).unwrap().grips()[0];
        // Setting true on a non-tangency grip is code 3.
        let (ok, error) = body.set_grip_is_linked(position_grip, true);
        assert!(!ok);
        assert_eq!(error.expect("error").code(), ErrorCode::BadApiCallError);

        // Add a tangency handle.
        let tangency = body
            .cage_mut()
            .add_tangency_grip(
                vertex,
                Point3 {
                    x: 0.5,
                    y: 0.5,
                    z: 1.0,
                },
            )
            .expect("tangency grip");
        // Setting false on a tangency handle is code 3.
        let (ok, error) = body.set_grip_is_linked(tangency, false);
        assert!(!ok);
        assert_eq!(error.expect("error").code(), ErrorCode::BadApiCallError);
        // Setting true on an already linked grip is a successful no-op.
        let (ok, _) = body.set_grip_is_linked(tangency, true);
        assert!(ok);
        // Unlink via move (§4.5: moving a grip unlinks it), then re-link.
        assert!(body.move_grip(
            tangency,
            Point3 {
                x: 0.6,
                y: 0.5,
                z: 1.0
            }
        ));
        assert!(!body.cage().grip(tangency).unwrap().is_linked());
        let (ok, _) = body.set_grip_is_linked(tangency, true);
        assert!(ok);
        assert!(body.cage().grip(tangency).unwrap().is_linked());
    }

    #[test]
    fn entity_registry_tracks_bodies() {
        let body = body_with_box_cage();
        let serial = body.serial();
        let face = Entity::Face(CageFaceId::new(0));
        // The registry is process-wide and every cage has a face 0, so the
        // first owner of the id can be another test body's; what the
        // tracking guarantees is that this body's serial is registered
        // under each of its cage entities.
        let owners = owner_serials(&face);
        assert!(owners.contains(&serial));
        // The first-owner variant agrees with the registry: its answer is
        // one of the registered owners (a concurrent body's drop can move
        // the first owner between the two reads, so the equality, not the
        // membership, is what the registry guarantees).
        let first = owner_of_entity(&face).expect("face 0 has a registered owner");
        assert!(owners.contains(&first));
        // A body entity resolves to itself without a registry lookup.
        assert_eq!(owner_of_entity(&Entity::Body(serial)), Some(serial));
        // An id no cage can reach and the null entity have no owner.
        let foreign = Entity::Face(CageFaceId::new(u32::MAX));
        assert_eq!(owner_of_entity(&foreign), None);
        let null = Entity::Null;
        assert_eq!(owner_of_entity(&null), None);
    }
}
