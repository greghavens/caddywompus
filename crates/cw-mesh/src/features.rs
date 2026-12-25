//! The §8 mesh timeline features: the 14 feature classes with their input and
//! collection types, plus [`FaceGroup`]/[`FaceGroups`] (§7.5) and the shared
//! machinery of §8.1 — the timeline-marker gate ([`MeshTimeline`]), the
//! [`ValueInput`]/[`ModelParameter`] pair, [`MeshSelection`] and the
//! [`DesignMode`] the `add` return depends on.
//!
//! Settled §8.1 behaviours modelled here:
//!
//! - `createInput` returns defaults or an error (code 3) for invalid arguments;
//! - `add` returns the feature in a parametric design and **null in direct
//!   modeling** even on success ([`DesignMode`]); `MeshRemoveFeatures.add` is
//!   the exception: parametric-only (code 3 in direct modeling), returning one
//!   feature per input body in input order;
//! - every setter on the 14 existing-feature classes calls the marker gate
//!   first: code 3 unless the timeline marker sits at or before the
//!   feature (`isRolledBack`; adjacency not tested), and code 3 when that
//!   feature is suppressed;
//! - no getter makes a marker check: the selection properties (`mesh`,
//!   `inputFaceGroups`, `inputBodies`) and every other value read back from
//!   any marker position, suppressed or not;
//! - each collection holds one record per feature: `add` returns that record
//!   (not a copy), and `item`, `item_mut` and `itemByName` reach the same
//!   one, so an edit is visible through every path;
//! - Reverse Normal applies its operation: the selected body, or the
//!   selected face groups of their body, is reversed (winding, derived
//!   normals and display mesh) before `add` returns, in both design modes;
//! - `ValueInput` properties start **unset**: their setters reject only null
//!   (code 3) with no range check, and their getters fail with an internal
//!   error (code 2) when unset — except `MeshConvertFeatureInput.numberOfFaces`,
//!   which returns null without an error. On the existing feature they are
//!   `ModelParameter` objects (read-only getters); Reduce's are named `maxdev`,
//!   `proportion` and `facecount`, the others use their property identifier;
//! - enum setters check the ordinal range
//!   (the raw boundary lives in [`from_raw`](crate::enums) and
//!   is unit-tested there); selection setters reject null or empty (code 3);
//! - `add` refuses a null input (code 3); a failing feature computation would
//!   be code 2 — those computations are not reproduced here (the faceter gap).
//!
//! Not modelled (documented only): `nativeObject()`, assembly-context proxies
//! (`createForAssemblyContext(occurrence)`) and `Feature.bodies`/`faces` returning null on
//! `MeshFeature`. `MeshConvertFeature` derives from
//! `Feature` directly (§8.4).

// `MeshTimeline` intentionally holds `RefCell`/`Cell` state (single-threaded
// design tool); the `Arc` is for shared ownership between a collection and its
// features on one thread, never across threads.
#![allow(clippy::arc_with_non_send_sync)]

use std::cell::{Cell, Ref, RefCell};
use std::sync::Arc;

use cw_brep::{BRepBody, BoundingBox3D};
use cw_math::Point3;

use crate::body::MeshBody;
use crate::enums::{
    MeshCombineAlgorithmTypes, MeshCombineOperationTypes, MeshConvertAccuracyTypes,
    MeshConvertMethodTypes, MeshConvertOperationTypes, MeshConvertResolutionTypes,
    MeshGenerateFaceGroupsMethodTypes, MeshPlaneCutFillTypes, MeshPlaneCutTypes,
    MeshReduceMethodTypes, MeshReduceTargetTypes, MeshRemeshMethodTypes, MeshRemeshTargetTypes,
    MeshRepairRebuildTypes, MeshRepairTypes, MeshSeparateTypes, TessellateRefinementTypes,
};
use crate::error::MeshError;
pub use crate::parameters::ModelParameter;
use crate::parameters::{ParameterRequest, ParameterTable, ParameterUnit};

// ---------------------------------------------------------------------------
// §7.5 FaceGroup and FaceGroups
// ---------------------------------------------------------------------------

/// A face group (§7.5): a connected region of triangles lying on a single
/// geometric surface of a [`MeshBody`].
///
/// `area` is in cm², `boundingBox`/`centroid` in the document units (cm). The
/// centroid is the **area-weighted** centre of the group's triangles.
/// `tempId` is valid only while the document is open and the owning body is
/// unchanged, and matches the values in `PolygonMesh.triangleFaceGroupTempIds`
/// (§9.5); `entityToken` is valid only for non-temporary face groups.
/// `core::Attributes` and the proxy trio are not modelled.
#[derive(Clone, Debug, PartialEq)]
pub struct FaceGroup {
    parent_body: MeshBody,
    area: f64,
    bounding_box: BoundingBox3D,
    centroid: Point3,
    temp_id: i32,
    entity_token: String,
    is_planar: bool,
}

impl FaceGroup {
    /// An empty face group (zero area, degenerate box, origin centroid).
    #[must_use]
    pub fn new(
        parent_body: MeshBody,
        temp_id: i32,
        entity_token: impl Into<String>,
        is_planar: bool,
    ) -> Self {
        Self {
            parent_body,
            area: 0.0,
            bounding_box: BoundingBox3D::create(Point3::new(0.0, 0.0, 0.0), Point3::ORIGIN),
            centroid: Point3::ORIGIN,
            temp_id,
            entity_token: entity_token.into(),
            is_planar,
        }
    }

    /// A face group covering `triangles` (index triples into `coords`) of the
    /// parent body's display mesh: the area, bounding box and the
    /// **area-weighted** centroid are computed from the triangles.
    #[must_use]
    pub fn from_triangles(
        parent_body: MeshBody,
        temp_id: i32,
        entity_token: impl Into<String>,
        is_planar: bool,
        triangles: &[[usize; 3]],
        coords: &[Point3],
    ) -> Self {
        let mut area = 0.0_f64;
        let mut weighted = Point3::ORIGIN;
        let mut bounding_box = BoundingBox3D::create(Point3::ORIGIN, Point3::ORIGIN);
        for tri in triangles {
            let (a, b, c) = (coords[tri[0]], coords[tri[1]], coords[tri[2]]);
            let tri_area = triangle_area(a, b, c);
            area += tri_area;
            let centre = Point3::new(
                (a.x + b.x + c.x) / 3.0,
                (a.y + b.y + c.y) / 3.0,
                (a.z + b.z + c.z) / 3.0,
            );
            weighted = Point3::new(
                weighted.x + centre.x * tri_area,
                weighted.y + centre.y * tri_area,
                weighted.z + centre.z * tri_area,
            );
            for &index in tri {
                bounding_box.expand(coords[index]);
            }
        }
        let centroid = if area > 0.0 {
            Point3::new(weighted.x / area, weighted.y / area, weighted.z / area)
        } else {
            Point3::ORIGIN
        };
        Self {
            parent_body,
            area,
            bounding_box,
            centroid,
            temp_id,
            entity_token: entity_token.into(),
            is_planar,
        }
    }

    /// The body the group belongs to (§7.5 `parentBody`).
    #[must_use]
    pub fn parent_body(&self) -> &MeshBody {
        &self.parent_body
    }

    /// The group area in cm² (§7.5 `area`).
    #[must_use]
    pub fn area(&self) -> f64 {
        self.area
    }

    /// The axis-aligned bounding box (§7.5 `boundingBox`).
    #[must_use]
    pub fn bounding_box(&self) -> &BoundingBox3D {
        &self.bounding_box
    }

    /// The area-weighted centre (§7.5 `centroid`).
    #[must_use]
    pub fn centroid(&self) -> Point3 {
        self.centroid
    }

    /// The temporary id (§7.5 `tempId`).
    #[must_use]
    pub fn temp_id(&self) -> i32 {
        self.temp_id
    }

    /// The entity token (§7.5 `entityToken`); valid only for non-temporary
    /// face groups.
    #[must_use]
    pub fn entity_token(&self) -> &str {
        &self.entity_token
    }

    /// Whether the group lies on a plane (§7.5 `isPlanar`).
    #[must_use]
    pub fn is_planar(&self) -> bool {
        self.is_planar
    }
}

/// The triangle area (half the cross-product magnitude).
fn triangle_area(a: Point3, b: Point3, c: Point3) -> f64 {
    let ux = b.x - a.x;
    let uy = b.y - a.y;
    let uz = b.z - a.z;
    let vx = c.x - a.x;
    let vy = c.y - a.y;
    let vz = c.z - a.z;
    let cx = uy * vz - uz * vy;
    let cy = uz * vx - ux * vz;
    let cz = ux * vy - uy * vx;
    0.5 * (cx * cx + cy * cy + cz * cz).sqrt()
}

/// The face-group collection (§7.5 `FaceGroups`): read-only `item`/`count`.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct FaceGroups {
    groups: Vec<FaceGroup>,
}

impl FaceGroups {
    /// An empty collection.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// The group count (§7.5).
    #[must_use]
    pub fn count(&self) -> usize {
        self.groups.len()
    }

    /// The group at `index`, or `None` (§7.5 `item`).
    #[must_use]
    pub fn item(&self, index: usize) -> Option<&FaceGroup> {
        self.groups.get(index)
    }

    /// Appends a group.
    pub fn add(&mut self, group: FaceGroup) -> &Self {
        self.groups.push(group);
        self
    }
}

// ---------------------------------------------------------------------------
// §8.1 shared machinery
// ---------------------------------------------------------------------------

/// The design mode the §8.1 `add` return depends on.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub enum DesignMode {
    /// Parametric: `add` creates and returns a timeline feature.
    #[default]
    Parametric,
    /// Direct modeling: the operation applies to the bodies and `add` returns
    /// **null** even on success (§8.1 item 3; parity must reproduce it).
    Direct,
}

/// One timeline entry: the feature's name and suppressed flag (§8.1 item 6).
#[derive(Clone, Debug, PartialEq)]
struct TimelineEntry {
    name: String,
    suppressed: bool,
}

/// The mesh timeline (§8.1 item 6): the entries of the mesh features plus the
/// marker position. `roll_to(i)` puts the marker **immediately before** entry
/// `i`; a feature is *rolled back* when the marker position is at or before
/// its own index (adjacency is not tested).
///
/// Shared with every feature of a collection through [`Arc`], so the host can
/// move the marker after the features were created.
#[derive(Debug)]
pub struct MeshTimeline {
    entries: RefCell<Vec<TimelineEntry>>,
    marker: Cell<Option<usize>>,
    parameters: RefCell<ParameterTable>,
}

impl Default for MeshTimeline {
    fn default() -> Self {
        Self::new()
    }
}

impl PartialEq for MeshTimeline {
    fn eq(&self, other: &Self) -> bool {
        self.marker.get() == other.marker.get()
            && *self.entries.borrow() == *other.entries.borrow()
            && *self.parameters.borrow() == *other.parameters.borrow()
    }
}

impl MeshTimeline {
    /// An empty timeline with no marker.
    #[must_use]
    pub fn new() -> Self {
        Self {
            entries: RefCell::new(Vec::new()),
            marker: Cell::new(None),
            parameters: RefCell::new(ParameterTable::new()),
        }
    }

    /// The design's parameter table: the parameters the features of this timeline created.
    #[must_use]
    pub fn parameters(&self) -> Ref<'_, ParameterTable> {
        self.parameters.borrow()
    }

    /// Sets the design's length unit, in which later length parameters are written.
    ///
    /// # Errors
    /// The text when it is not a length unit.
    pub fn set_length_unit(&self, unit: &str) -> Result<(), String> {
        self.parameters.borrow_mut().set_length_unit(unit)
    }

    /// The parameters `requests` would create, without adding them.
    fn prepare_parameters(&self, requests: &[ParameterRequest]) -> Vec<ModelParameter> {
        self.parameters.borrow().prepare(requests)
    }

    /// Adds a feature: its parameters (made by [`prepare_parameters`](Self::prepare_parameters)
    /// on the current state) and its entry. Returns the entry index.
    fn add_feature(&self, name: impl Into<String>, parameters: &[ModelParameter]) -> usize {
        self.parameters.borrow_mut().commit(parameters);
        self.push_feature(name)
    }

    /// How many entries are named `prefix` followed by a number.
    fn count_named(&self, prefix: &str) -> usize {
        self.entries
            .borrow()
            .iter()
            .filter(|e| {
                e.name
                    .strip_prefix(prefix)
                    .is_some_and(|n| !n.is_empty() && n.bytes().all(|b| b.is_ascii_digit()))
            })
            .count()
    }

    /// Appends an entry and returns its index.
    pub fn push_feature(&self, name: impl Into<String>) -> usize {
        let mut entries = self.entries.borrow_mut();
        entries.push(TimelineEntry {
            name: name.into(),
            suppressed: false,
        });
        entries.len() - 1
    }

    /// Moves the marker **immediately before** entry `index` (§8.1 item 6
    /// `timelineObject.rollTo(True)`). `index` may equal the entry count (the
    /// marker after the last entry).
    pub fn roll_to(&self, index: usize) {
        self.marker.set(Some(index));
    }

    /// The marker position: `Some(i)` when the marker sits immediately before
    /// entry `i`, `None` when it has not been placed.
    #[must_use]
    pub fn marker(&self) -> Option<usize> {
        self.marker.get()
    }

    /// The entry count.
    #[must_use]
    pub fn count(&self) -> usize {
        self.entries.borrow().len()
    }

    /// The entry name, or `None` past the end.
    #[must_use]
    pub fn name(&self, index: usize) -> Option<String> {
        self.entries.borrow().get(index).map(|e| e.name.clone())
    }

    /// Sets an entry's suppressed flag (§8.1 item 6: a suppressed feature also
    /// fails the marker gate).
    pub fn set_suppressed(&self, index: usize, suppressed: bool) -> bool {
        match self.entries.borrow_mut().get_mut(index) {
            Some(entry) => {
                entry.suppressed = suppressed;
                true
            }
            None => false,
        }
    }

    /// Whether an entry is suppressed.
    #[must_use]
    pub fn is_suppressed(&self, index: usize) -> bool {
        self.entries
            .borrow()
            .get(index)
            .is_some_and(|entry| entry.suppressed)
    }

    /// Whether the feature at `index` is rolled back: the marker exists and
    /// sits at or before the feature (adjacency is not tested).
    #[must_use]
    pub fn is_rolled_back(&self, index: usize) -> bool {
        self.marker.get().is_some_and(|marker| marker <= index)
    }
}

/// The §8.1 item 6 gate: code 3 unless the feature's timeline reports
/// `isRolledBack` (the marker is at or before the feature), and code 3
/// when that rolled-back feature is suppressed.
fn check_feature_edit(timeline: &MeshTimeline, index: usize) -> Result<(), MeshError> {
    if !timeline.is_rolled_back(index) {
        return Err(MeshError::validation_message(
            "editing needs the timeline rolled back to or before the feature",
        ));
    }
    if timeline.is_suppressed(index) {
        return Err(MeshError::validation_message(
            "a suppressed feature cannot be edited",
        ));
    }
    Ok(())
}

/// A numeric input (§8.1 item 7, `core::ValueInput`). Input properties start
/// **unset** ([`None`]); the setter rejects only null (code 3) and makes no
/// range check. The getters of an unset value fail with an internal error
/// (code 2).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ValueInput {
    value: f64,
}

impl ValueInput {
    /// A value input carrying `value`.
    #[must_use]
    pub fn new(value: f64) -> Self {
        Self { value }
    }

    /// The carried value.
    #[must_use]
    pub fn value(self) -> f64 {
        self.value
    }
}

/// Reads an unset [`ValueInput`] property: the settled code 2 failure of
/// §8.1 item 9.
fn unset_value_input(property: &str) -> MeshError {
    MeshError::internal(format!(
        "the `{property}` ValueInput is unset (a fresh input never returns its documented default)"
    ))
}

/// A range check a feature's computation makes on its parameters before it runs. A failed
/// check fails `add` with code 3 and leaves nothing behind: no timeline entry, no parameters.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum ComputeFailure {
    /// Convert's face number is outside 10..=5000.
    ConvertFaceNumber,
    /// Generate Face Groups' minimum face group size is outside [0, 1].
    FaceGroupSize,
    /// Generate Face Groups' angle threshold is outside [0, π/2].
    FaceGroupAngle,
    /// Generate Face Groups' boundary tolerance is outside [1e-8, 0.01] cm.
    FaceGroupBoundaryTolerance,
    /// Tessellate's normal deviation is outside [1.0001, 41.0001].
    TessellateNormalDeviation,
    /// Tessellate's aspect ratio is outside [1.0001, 21.5001].
    TessellateAspectRatio,
    /// Shell's thickness is below 1e-6 cm.
    ShellThickness,
}

impl ComputeFailure {
    /// The failure's code.
    #[must_use]
    pub fn code(self) -> &'static str {
        match self {
            Self::ConvertFaceNumber => "MESH_OOB_CONVERT_FACENUMBER",
            Self::FaceGroupSize => "MESH_OOB_GENERATEFACEGRP_SEGMENTAREA",
            Self::FaceGroupAngle => "MESH_OOB_GENERATEFACEGRP_OPENINGANGLE",
            Self::FaceGroupBoundaryTolerance => "MESH_OOB_GENERATEFACEGRP_SEGMENTTOLERANCE",
            Self::TessellateNormalDeviation => "MESH_OOB_TESSELLATE_NORMAL_TOL",
            Self::TessellateAspectRatio => "MESH_OOB_TESSELLATE_GRID_RATIO",
            Self::ShellThickness => "MESH_OOB_HOLLOW_INSIDETHICKNESS",
        }
    }

    /// The failure's text.
    #[must_use]
    pub fn text(self) -> &'static str {
        match self {
            Self::ConvertFaceNumber => {
                "Face Number value is out of range. The valid range is from 10 to 5000"
            }
            Self::FaceGroupSize => {
                "Minimum Face Group Size is out of range. The valid range is from 0 to 1"
            }
            Self::FaceGroupAngle => {
                "Angle threshold is out of range. The valid range is from 0 deg to 90 deg"
            }
            Self::FaceGroupBoundaryTolerance => {
                "Boundary tolerance is out of range. The valid range is from 1e-08 cm to 0.01 cm"
            }
            Self::TessellateNormalDeviation => {
                "Normal deviation is out of range. The valid range is from 1.0001 to 41.0001"
            }
            Self::TessellateAspectRatio => {
                "Aspect ratio is out of range. The valid range is from 1.0001 to 21.5001"
            }
            Self::ShellThickness => "Thickness is too small. The minimum value is 1e-06 cm",
        }
    }
}

/// The error of a feature whose computation refused its parameters: code 3,
/// `<feature name> / Compute Failed // <code> - <text>`.
fn compute_failed(feature_name: &str, failure: ComputeFailure) -> MeshError {
    MeshError::validation_message(format!(
        "{feature_name} / Compute Failed // {} - {}",
        failure.code(),
        failure.text()
    ))
}

/// The value of the parameter at `index` of a prepared set.
fn prepared(parameters: &[ModelParameter], index: usize) -> f64 {
    parameters.get(index).map_or(0.0, ModelParameter::value)
}

/// The selection of the mesh-selection features (§8.1): a [`MeshBody`] or an
/// `ObjectCollection` of [`FaceGroup`]s. ReverseNormal and Separate accept
/// both; the other single-mesh features take a body only.
// The variants are mutually exclusive by design (a selection is either the
// whole body or a face-group collection); the size difference is inherent to
// the parity model, so boxing is not worth the ergonomic cost.
#[allow(clippy::large_enum_variant)]
#[derive(Clone, Debug, PartialEq)]
pub enum MeshSelection {
    /// The whole body.
    Body(MeshBody),
    /// The selected face groups (at least one; they must belong to one body).
    FaceGroups(Vec<FaceGroup>),
}

impl MeshSelection {
    /// The selected groups, when the selection is a face-group collection.
    #[must_use]
    pub fn face_groups(&self) -> Option<&[FaceGroup]> {
        match self {
            Self::FaceGroups(groups) => Some(groups),
            Self::Body(_) => None,
        }
    }
}

/// The `cutPlane` argument of the (hidden) PlaneCut feature (§8.6): it accepts
/// either a construction plane or a transient `core::Plane`. Modelled as an
/// opaque marker — the plane itself is not reproduced.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub struct PlaneCutPlane;

/// The local entitlement inputs of the §8.4 Convert method gate: the
/// settled flag pairs (read as "known and
/// restricted") and the feature-pack switch for the organic mesh pack.
/// In Fusion these come from the
/// online account (out of scope); the host keeps these local inputs so
/// tests can drive both branches. Defaults: the restriction flags are "not
/// restricted" and the organic feature pack is not enabled.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ConvertEntitlements {
    /// The first flag pair is known and restricted.
    known_and_restricted_pair_a: bool,
    /// The second flag pair is known and restricted.
    known_and_restricted_pair_b: bool,
    /// The organic feature pack is enabled.
    organic_mesh_feature_pack_enabled: bool,
}

impl ConvertEntitlements {
    /// The defaults: not restricted, organic pack not enabled.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// Sets the first restriction flag.
    pub fn set_known_and_restricted_pair_a(&mut self, value: bool) -> &Self {
        self.known_and_restricted_pair_a = value;
        self
    }

    /// Sets the second restriction flag.
    pub fn set_known_and_restricted_pair_b(&mut self, value: bool) -> &Self {
        self.known_and_restricted_pair_b = value;
        self
    }

    /// Sets the organic-mesh feature-pack switch.
    pub fn set_organic_mesh_feature_pack_enabled(&mut self, value: bool) -> &Self {
        self.organic_mesh_feature_pack_enabled = value;
        self
    }

    /// Whether either restriction flag pair is known and restricted (§8.4
    /// check 2a: any non-zero method value is refused).
    #[must_use]
    pub fn any_restricted(&self) -> bool {
        self.known_and_restricted_pair_a || self.known_and_restricted_pair_b
    }

    /// Whether the organic-mesh feature pack is enabled (§8.4 check 2b).
    #[must_use]
    pub fn organic_mesh_feature_pack_enabled(&self) -> bool {
        self.organic_mesh_feature_pack_enabled
    }
}

// ---------------------------------------------------------------------------
// §8.2 MeshCombineFeature / Input / Features
// ---------------------------------------------------------------------------

/// The `MeshCombineFeatureInput` (§8.2): `createInput(targetBody, toolBodies)`
/// fills it with the §8.1 item 9 defaults — enums and bools zero/false.
#[derive(Clone, Debug, PartialEq)]
pub struct MeshCombineFeatureInput {
    target_body: MeshBody,
    tool_bodies: Vec<MeshBody>,
    operation_type: MeshCombineOperationTypes,
    new_component: bool,
    keep_tool_bodies: bool,
    algorithm_type: MeshCombineAlgorithmTypes,
    target_base_feature: Option<String>,
}

impl MeshCombineFeatureInput {
    fn new(target_body: MeshBody, tool_bodies: Vec<MeshBody>) -> Self {
        Self {
            target_body,
            tool_bodies,
            operation_type: MeshCombineOperationTypes::default(),
            new_component: false,
            keep_tool_bodies: false,
            algorithm_type: MeshCombineAlgorithmTypes::default(),
            target_base_feature: None,
        }
    }

    /// `targetBody` (rw). A null body is code 3 (§8.1 item 9).
    pub fn set_target_body(&mut self, value: Option<MeshBody>) -> Result<(), MeshError> {
        self.target_body = value.ok_or_else(|| MeshError::validation("targetBody"))?;
        Ok(())
    }

    /// `toolBodies` (rw). An empty array is code 3; a null entry would also be
    /// code 3 (unrepresentable in Rust — the vector cannot hold null).
    pub fn set_tool_bodies(&mut self, value: Vec<MeshBody>) -> Result<(), MeshError> {
        if value.is_empty() {
            return Err(MeshError::validation("toolBodies"));
        }
        self.tool_bodies = value;
        Ok(())
    }

    /// `meshCombineOperationType` (rw). Default `JoinMeshCombineType`.
    pub fn set_operation_type(&mut self, value: MeshCombineOperationTypes) -> &Self {
        self.operation_type = value;
        self
    }

    /// `isNewComponent` (rw on the input; **read-only on the feature**).
    pub fn set_new_component(&mut self, value: bool) -> &Self {
        self.new_component = value;
        self
    }

    /// `isKeepToolBodies` (rw). Default false.
    pub fn set_keep_tool_bodies(&mut self, value: bool) -> &Self {
        self.keep_tool_bodies = value;
        self
    }

    /// `algorithmType` (rw). Default `LegacyMeshCombineAlgorithmType`; applies
    /// to Join, Cut and Intersect — Merge does not use it.
    pub fn set_algorithm_type(&mut self, value: MeshCombineAlgorithmTypes) -> &Self {
        self.algorithm_type = value;
        self
    }

    /// `targetBaseFeature` (rw, default null). Using it requires
    /// `baseFeature.startEdit()` before `add` and `finishEdit()` afterwards
    /// (§8.1 item 5) — documented, not enforced.
    pub fn set_target_base_feature(&mut self, value: Option<impl Into<String>>) -> &Self {
        self.target_base_feature = value.map(Into::into);
        self
    }

    /// The target body.
    #[must_use]
    pub fn target_body(&self) -> &MeshBody {
        &self.target_body
    }

    /// The tool bodies.
    #[must_use]
    pub fn tool_bodies(&self) -> &[MeshBody] {
        &self.tool_bodies
    }

    /// The operation type.
    #[must_use]
    pub fn operation_type(&self) -> MeshCombineOperationTypes {
        self.operation_type
    }

    /// The new-component flag.
    #[must_use]
    pub fn new_component(&self) -> bool {
        self.new_component
    }

    /// The keep-tool-bodies flag.
    #[must_use]
    pub fn keep_tool_bodies(&self) -> bool {
        self.keep_tool_bodies
    }

    /// The algorithm type.
    #[must_use]
    pub fn algorithm_type(&self) -> MeshCombineAlgorithmTypes {
        self.algorithm_type
    }

    /// The target base feature.
    #[must_use]
    pub fn target_base_feature(&self) -> Option<&str> {
        self.target_base_feature.as_deref()
    }
}

/// The existing `MeshCombineFeature` (§8.2). Derives from `MeshFeature`;
/// `nativeObject()`, assembly-context proxies and `Feature.bodies`/`faces`
/// returning null are documented, not modelled.
///
/// Every setter calls the §8.1 item 6 marker gate first. `targetBody` and
/// `toolBodies` are rw; `isNewComponent` is **read-only** on the feature.
/// Like every getter, theirs make no marker check.
#[derive(Clone, Debug, PartialEq)]
pub struct MeshCombineFeature {
    timeline: Arc<MeshTimeline>,
    index: usize,
    target_body: MeshBody,
    tool_bodies: Vec<MeshBody>,
    operation_type: MeshCombineOperationTypes,
    new_component: bool,
    keep_tool_bodies: bool,
    algorithm_type: MeshCombineAlgorithmTypes,
}

impl MeshCombineFeature {
    fn from_input(
        timeline: &Arc<MeshTimeline>,
        index: usize,
        input: &MeshCombineFeatureInput,
    ) -> Self {
        Self {
            timeline: Arc::clone(timeline),
            index,
            target_body: input.target_body.clone(),
            tool_bodies: input.tool_bodies.clone(),
            operation_type: input.operation_type,
            new_component: input.new_component,
            keep_tool_bodies: input.keep_tool_bodies,
            algorithm_type: input.algorithm_type,
        }
    }

    /// The timeline index of this feature.
    #[must_use]
    pub fn index(&self) -> usize {
        self.index
    }

    /// `targetBody` (rw getter).
    #[must_use]
    pub fn target_body(&self) -> &MeshBody {
        &self.target_body
    }

    /// `targetBody` setter (gated).
    pub fn set_target_body(&mut self, value: MeshBody) -> Result<(), MeshError> {
        check_feature_edit(&self.timeline, self.index)?;
        self.target_body = value;
        Ok(())
    }

    /// `toolBodies` (rw getter).
    #[must_use]
    pub fn tool_bodies(&self) -> &[MeshBody] {
        &self.tool_bodies
    }

    /// `toolBodies` setter (gated); an empty array is code 3.
    pub fn set_tool_bodies(&mut self, value: Vec<MeshBody>) -> Result<(), MeshError> {
        check_feature_edit(&self.timeline, self.index)?;
        if value.is_empty() {
            return Err(MeshError::validation("toolBodies"));
        }
        self.tool_bodies = value;
        Ok(())
    }

    /// `meshCombineOperationType` (rw getter).
    #[must_use]
    pub fn operation_type(&self) -> MeshCombineOperationTypes {
        self.operation_type
    }

    /// `meshCombineOperationType` setter (gated).
    pub fn set_operation_type(
        &mut self,
        value: MeshCombineOperationTypes,
    ) -> Result<(), MeshError> {
        check_feature_edit(&self.timeline, self.index)?;
        self.operation_type = value;
        Ok(())
    }

    /// `isNewComponent` (**read-only** on the feature, §8.16).
    #[must_use]
    pub fn new_component(&self) -> bool {
        self.new_component
    }

    /// `isKeepToolBodies` (rw getter).
    #[must_use]
    pub fn keep_tool_bodies(&self) -> bool {
        self.keep_tool_bodies
    }

    /// `isKeepToolBodies` setter (gated).
    pub fn set_keep_tool_bodies(&mut self, value: bool) -> Result<(), MeshError> {
        check_feature_edit(&self.timeline, self.index)?;
        self.keep_tool_bodies = value;
        Ok(())
    }

    /// `algorithmType` (rw getter).
    #[must_use]
    pub fn algorithm_type(&self) -> MeshCombineAlgorithmTypes {
        self.algorithm_type
    }

    /// `algorithmType` setter (gated).
    pub fn set_algorithm_type(
        &mut self,
        value: MeshCombineAlgorithmTypes,
    ) -> Result<(), MeshError> {
        check_feature_edit(&self.timeline, self.index)?;
        self.algorithm_type = value;
        Ok(())
    }
}

/// The `MeshCombineFeatures` collection (§8.2).
#[derive(Clone, Debug, PartialEq)]
pub struct MeshCombineFeatures {
    design_mode: DesignMode,
    timeline: Arc<MeshTimeline>,
    entries: Vec<MeshCombineFeature>,
}

impl MeshCombineFeatures {
    /// A collection for the given design mode.
    #[must_use]
    pub fn new(design_mode: DesignMode) -> Self {
        Self::with_timeline(design_mode, Arc::new(MeshTimeline::new()))
    }

    /// A collection on a design's timeline: the collections built on one timeline share its
    /// entries and its parameter table.
    #[must_use]
    pub fn with_timeline(design_mode: DesignMode, timeline: Arc<MeshTimeline>) -> Self {
        Self {
            design_mode,
            timeline,
            entries: Vec::new(),
        }
    }

    /// The design mode (`add` returns null in [`DesignMode::Direct`]).
    #[must_use]
    pub fn design_mode(&self) -> DesignMode {
        self.design_mode
    }

    /// Sets the design mode.
    pub fn set_design_mode(&mut self, value: DesignMode) -> &Self {
        self.design_mode = value;
        self
    }

    /// The shared timeline (for `roll_to` and the suppressed flag).
    #[must_use]
    pub fn timeline(&self) -> &MeshTimeline {
        &self.timeline
    }

    /// Moves the timeline marker immediately before entry `index` (§8.1 item 6).
    pub fn roll_to(&self, index: usize) {
        self.timeline.roll_to(index);
    }

    /// The feature count (§8.1 item 4).
    #[must_use]
    pub fn count(&self) -> usize {
        self.entries.len()
    }

    /// The feature at `index`, or `None`.
    #[must_use]
    pub fn item(&self, index: usize) -> Option<&MeshCombineFeature> {
        self.entries.get(index)
    }

    /// The feature at `index` for editing, or `None`. This is the same record
    /// [`item`](Self::item), `item_by_name` and the value `add` returned refer
    /// to, so an edit made through any of them is seen by all.
    pub fn item_mut(&mut self, index: usize) -> Option<&mut MeshCombineFeature> {
        self.entries.get_mut(index)
    }

    /// The feature with the given timeline name, or `None` (§8.1 item 4).
    #[must_use]
    pub fn item_by_name(&self, name: &str) -> Option<&MeshCombineFeature> {
        self.entries.iter().find(|feature| {
            self.timeline
                .name(feature.index())
                .as_deref()
                .is_some_and(|n| n == name)
        })
    }

    /// §8.2 `createInput(targetBody, toolBodies)`: a null or empty selection
    /// is code 3 (§8.1 item 9); the input carries the item 9 defaults.
    pub fn create_input(
        &self,
        target_body: Option<MeshBody>,
        tool_bodies: Vec<MeshBody>,
    ) -> Result<MeshCombineFeatureInput, MeshError> {
        let target_body = target_body.ok_or_else(|| MeshError::validation("targetBody"))?;
        if tool_bodies.is_empty() {
            return Err(MeshError::validation("toolBodies"));
        }
        Ok(MeshCombineFeatureInput::new(target_body, tool_bodies))
    }

    /// §8.1 items 3/10 `add`: a null input is code 3; a parametric design gets
    /// the new feature, a direct-modeling design gets **null** even on success.
    pub fn add(
        &mut self,
        input: Option<MeshCombineFeatureInput>,
    ) -> Result<Option<&mut MeshCombineFeature>, MeshError> {
        let input = input.ok_or_else(|| MeshError::validation("input"))?;
        if self.design_mode == DesignMode::Direct {
            return Ok(None);
        }
        let index = self
            .timeline
            .push_feature(format!("MeshCombine{}", self.entries.len() + 1));
        self.entries.push(MeshCombineFeature::from_input(
            &self.timeline,
            index,
            &input,
        ));
        Ok(self.entries.last_mut())
    }
}

// ---------------------------------------------------------------------------
// §8.3 MeshCombineFaceGroupsFeature / Input / Features
// ---------------------------------------------------------------------------

/// The `MeshCombineFaceGroupsFeatureInput` (§8.3): `createInput(inputFaceGroups)`
/// — all face groups must belong to one mesh body (checked here, code 3
/// otherwise). No defaults beyond the empty selections; the output is one
/// merged face group.
#[derive(Clone, Debug, PartialEq)]
pub struct MeshCombineFaceGroupsFeatureInput {
    input_face_groups: Vec<FaceGroup>,
    target_base_feature: Option<String>,
}

impl MeshCombineFaceGroupsFeatureInput {
    fn new(input_face_groups: Vec<FaceGroup>) -> Self {
        Self {
            input_face_groups,
            target_base_feature: None,
        }
    }

    /// `inputFaceGroups` (rw). An empty array is code 3; the groups must all
    /// belong to one mesh body (code 3 otherwise).
    pub fn set_input_face_groups(&mut self, value: Vec<FaceGroup>) -> Result<(), MeshError> {
        if value.is_empty() {
            return Err(MeshError::validation("inputFaceGroups"));
        }
        Self::check_single_body(&value)?;
        self.input_face_groups = value;
        Ok(())
    }

    fn check_single_body(groups: &[FaceGroup]) -> Result<(), MeshError> {
        let first = &groups[0].parent_body;
        if groups.iter().skip(1).any(|g| &g.parent_body != first) {
            return Err(MeshError::validation(
                "inputFaceGroups: the face groups must belong to one mesh body",
            ));
        }
        Ok(())
    }

    /// `targetBaseFeature` (rw, default null).
    pub fn set_target_base_feature(&mut self, value: Option<impl Into<String>>) -> &Self {
        self.target_base_feature = value.map(Into::into);
        self
    }

    /// The input face groups.
    #[must_use]
    pub fn input_face_groups(&self) -> &[FaceGroup] {
        &self.input_face_groups
    }

    /// The target base feature.
    #[must_use]
    pub fn target_base_feature(&self) -> Option<&str> {
        self.target_base_feature.as_deref()
    }
}

/// The existing `MeshCombineFaceGroupsFeature` (§8.3). `mesh` is a
/// **read-only** Base giving the implied body (the single body the input
/// face groups belong to); `inputFaceGroups` can be read from any marker
/// position and set only with the marker at or before the feature, like
/// every setter.
#[derive(Clone, Debug, PartialEq)]
pub struct MeshCombineFaceGroupsFeature {
    timeline: Arc<MeshTimeline>,
    index: usize,
    mesh: MeshBody,
    input_face_groups: Vec<FaceGroup>,
}

impl MeshCombineFaceGroupsFeature {
    fn from_input(
        timeline: &Arc<MeshTimeline>,
        index: usize,
        input: &MeshCombineFaceGroupsFeatureInput,
    ) -> Self {
        Self {
            timeline: Arc::clone(timeline),
            index,
            // The implied body: all groups belong to one body (§8.3).
            mesh: input.input_face_groups[0].parent_body.clone(),
            input_face_groups: input.input_face_groups.clone(),
        }
    }

    /// The timeline index of this feature.
    #[must_use]
    pub fn index(&self) -> usize {
        self.index
    }

    /// `mesh` (read-only): the implied body. No marker check.
    #[must_use]
    pub fn mesh(&self) -> &MeshBody {
        &self.mesh
    }

    /// `inputFaceGroups` (rw getter): the stored value, readable from any
    /// marker position and whether or not the feature is suppressed
    /// (§8.1 item 6: getters make no marker check; only the setter is gated).
    #[must_use]
    pub fn input_face_groups(&self) -> &[FaceGroup] {
        &self.input_face_groups
    }

    /// `inputFaceGroups` setter (gated); empty is code 3.
    pub fn set_input_face_groups(&mut self, value: Vec<FaceGroup>) -> Result<(), MeshError> {
        check_feature_edit(&self.timeline, self.index)?;
        if value.is_empty() {
            return Err(MeshError::validation("inputFaceGroups"));
        }
        MeshCombineFaceGroupsFeatureInput::check_single_body(&value)?;
        self.input_face_groups = value;
        Ok(())
    }
}

/// The `MeshCombineFaceGroupsFeatures` collection (§8.3).
#[derive(Clone, Debug, PartialEq)]
pub struct MeshCombineFaceGroupsFeatures {
    design_mode: DesignMode,
    timeline: Arc<MeshTimeline>,
    entries: Vec<MeshCombineFaceGroupsFeature>,
}

impl MeshCombineFaceGroupsFeatures {
    /// A collection for the given design mode.
    #[must_use]
    pub fn new(design_mode: DesignMode) -> Self {
        Self::with_timeline(design_mode, Arc::new(MeshTimeline::new()))
    }

    /// A collection on a design's timeline: the collections built on one timeline share its
    /// entries and its parameter table.
    #[must_use]
    pub fn with_timeline(design_mode: DesignMode, timeline: Arc<MeshTimeline>) -> Self {
        Self {
            design_mode,
            timeline,
            entries: Vec::new(),
        }
    }

    /// The design mode.
    #[must_use]
    pub fn design_mode(&self) -> DesignMode {
        self.design_mode
    }

    /// Sets the design mode.
    pub fn set_design_mode(&mut self, value: DesignMode) -> &Self {
        self.design_mode = value;
        self
    }

    /// The shared timeline.
    #[must_use]
    pub fn timeline(&self) -> &MeshTimeline {
        &self.timeline
    }

    /// Moves the timeline marker immediately before entry `index`.
    pub fn roll_to(&self, index: usize) {
        self.timeline.roll_to(index);
    }

    /// The feature count.
    #[must_use]
    pub fn count(&self) -> usize {
        self.entries.len()
    }

    /// The feature at `index`, or `None`.
    #[must_use]
    pub fn item(&self, index: usize) -> Option<&MeshCombineFaceGroupsFeature> {
        self.entries.get(index)
    }

    /// The feature at `index` for editing, or `None`. This is the same record
    /// [`item`](Self::item), `item_by_name` and the value `add` returned refer
    /// to, so an edit made through any of them is seen by all.
    pub fn item_mut(&mut self, index: usize) -> Option<&mut MeshCombineFaceGroupsFeature> {
        self.entries.get_mut(index)
    }

    /// The feature with the given timeline name, or `None`.
    #[must_use]
    pub fn item_by_name(&self, name: &str) -> Option<&MeshCombineFaceGroupsFeature> {
        self.entries.iter().find(|feature| {
            self.timeline
                .name(feature.index())
                .as_deref()
                .is_some_and(|n| n == name)
        })
    }

    /// §8.3 `createInput(inputFaceGroups)`: an empty array or groups from more
    /// than one body is code 3.
    pub fn create_input(
        &self,
        input_face_groups: Vec<FaceGroup>,
    ) -> Result<MeshCombineFaceGroupsFeatureInput, MeshError> {
        if input_face_groups.is_empty() {
            return Err(MeshError::validation("inputFaceGroups"));
        }
        MeshCombineFaceGroupsFeatureInput::check_single_body(&input_face_groups)?;
        Ok(MeshCombineFaceGroupsFeatureInput::new(input_face_groups))
    }

    /// §8.1 items 3/10 `add`: null input code 3; null in direct modeling.
    pub fn add(
        &mut self,
        input: Option<MeshCombineFaceGroupsFeatureInput>,
    ) -> Result<Option<&mut MeshCombineFaceGroupsFeature>, MeshError> {
        let input = input.ok_or_else(|| MeshError::validation("input"))?;
        if self.design_mode == DesignMode::Direct {
            return Ok(None);
        }
        let index = self
            .timeline
            .push_feature(format!("MeshCombineFaceGroups{}", self.entries.len() + 1));
        self.entries.push(MeshCombineFaceGroupsFeature::from_input(
            &self.timeline,
            index,
            &input,
        ));
        Ok(self.entries.last_mut())
    }
}

// ---------------------------------------------------------------------------
// §8.4 MeshConvertFeature / Input / Features (derives from Feature directly)
// ---------------------------------------------------------------------------

/// The `MeshConvertFeatureInput` (§8.4). Derives the §8.1 item 9 defaults
/// **except** the settled ones: accuracy defaults to `Medium` (=1). The
/// local entitlement state lives in [`ConvertEntitlements`] (defaults: not
/// restricted, organic pack not enabled).
///
/// `numberOfFaces` starts **unset**: its getter returns null **without** an
/// error (§8.4); the value `add` uses when unset is UNCERTAIN.md item 15.
/// `meshConvertOperationType` is **input only**.
#[derive(Clone, Debug, PartialEq)]
pub struct MeshConvertFeatureInput {
    input_bodies: Vec<MeshBody>,
    method_type: MeshConvertMethodTypes,
    resolution_type: MeshConvertResolutionTypes,
    accuracy_type: MeshConvertAccuracyTypes,
    number_of_faces: Option<ValueInput>,
    is_preprocess_holes: bool,
    operation_type: MeshConvertOperationTypes,
    target_base_feature: Option<String>,
    entitlements: ConvertEntitlements,
}

impl MeshConvertFeatureInput {
    fn new(input_bodies: Vec<MeshBody>) -> Self {
        Self {
            input_bodies,
            method_type: MeshConvertMethodTypes::default(),
            resolution_type: MeshConvertResolutionTypes::default(),
            // §8.1 item 9: Convert accuracy defaults to Medium (=1), the one
            // non-zero enum default.
            accuracy_type: MeshConvertAccuracyTypes::Medium,
            number_of_faces: None,
            is_preprocess_holes: false,
            operation_type: MeshConvertOperationTypes::default(),
            target_base_feature: None,
            entitlements: ConvertEntitlements::new(),
        }
    }

    /// `meshConvertMethodType` (rw). The settled §8.4 check order, all code 3
    /// with the stored value unchanged on refusal:
    ///
    /// 1. a value outside 0..=2 (the raw boundary is
    ///    [`MeshConvertMethodTypes::from_raw`], unrepresentable here);
    ///
    /// 2a. any non-zero value (Prismatic or Organic) is refused when either
    ///     local entitlement flag pair is known and restricted;
    ///
    /// 2b. **Organic only** is refused when the organic feature pack is
    ///     not enabled (Prismatic is not subject to the feature-pack test).
    pub fn set_method_type(&mut self, value: MeshConvertMethodTypes) -> Result<(), MeshError> {
        if !matches!(value, MeshConvertMethodTypes::Faceted) && self.entitlements.any_restricted() {
            return Err(MeshError::validation("meshConvertMethodType"));
        }
        if value == MeshConvertMethodTypes::Organic
            && !self.entitlements.organic_mesh_feature_pack_enabled()
        {
            return Err(MeshError::validation("meshConvertMethodType"));
        }
        self.method_type = value;
        Ok(())
    }

    /// `meshConvertResolutionType` (rw). Default `ByAccuracy`; Organic only.
    pub fn set_resolution_type(&mut self, value: MeshConvertResolutionTypes) -> &Self {
        self.resolution_type = value;
        self
    }

    /// `meshConvertAccuracyType` (rw). Default `Medium` (the API documentation names a
    /// non-existent "MediumMeshConvertResolutionType" — it means
    /// `MediumMeshConvertAccuracyType` = 1). Organic + ByAccuracy only.
    pub fn set_accuracy_type(&mut self, value: MeshConvertAccuracyTypes) -> &Self {
        self.accuracy_type = value;
        self
    }

    /// `numberOfFaces` (rw on the input, a `ValueInput`). The setter rejects
    /// only null (code 3) with no range check (§8.1 item 9).
    pub fn set_number_of_faces(&mut self, value: Option<ValueInput>) -> Result<(), MeshError> {
        self.number_of_faces = Some(value.ok_or_else(|| MeshError::validation("numberOfFaces"))?);
        Ok(())
    }

    /// `isPreprocessHoles` (rw). Default false; Organic only.
    pub fn set_is_preprocess_holes(&mut self, value: bool) -> &Self {
        self.is_preprocess_holes = value;
        self
    }

    /// `meshConvertOperationType` (**input only**). Default
    /// `ParametricFeatureMeshConvertOperationType`; with `BaseFeature...` the
    /// result goes into a base feature instead of a parametric convert feature
    /// (what `add` returns then is UNCERTAIN.md item 16).
    pub fn set_operation_type(&mut self, value: MeshConvertOperationTypes) -> &Self {
        self.operation_type = value;
        self
    }

    /// `targetBaseFeature` (rw, default null).
    pub fn set_target_base_feature(&mut self, value: Option<impl Into<String>>) -> &Self {
        self.target_base_feature = value.map(Into::into);
        self
    }

    /// The local entitlement inputs (host-driven; defaults: not restricted,
    /// organic pack not enabled).
    #[must_use]
    pub fn entitlements(&self) -> &ConvertEntitlements {
        &self.entitlements
    }

    /// Mutable access to the local entitlement inputs.
    pub fn entitlements_mut(&mut self) -> &mut ConvertEntitlements {
        &mut self.entitlements
    }

    /// The input bodies.
    #[must_use]
    pub fn input_bodies(&self) -> &[MeshBody] {
        &self.input_bodies
    }

    /// The method type.
    #[must_use]
    pub fn method_type(&self) -> MeshConvertMethodTypes {
        self.method_type
    }

    /// The resolution type.
    #[must_use]
    pub fn resolution_type(&self) -> MeshConvertResolutionTypes {
        self.resolution_type
    }

    /// The accuracy type.
    #[must_use]
    pub fn accuracy_type(&self) -> MeshConvertAccuracyTypes {
        self.accuracy_type
    }

    /// `numberOfFaces`: **null without an error** when unset (§8.4) — the one
    /// `ValueInput` getter that does not fail with code 2.
    #[must_use]
    pub fn number_of_faces(&self) -> Option<f64> {
        self.number_of_faces.map(ValueInput::value)
    }

    /// The preprocess-holes flag.
    #[must_use]
    pub fn is_preprocess_holes(&self) -> bool {
        self.is_preprocess_holes
    }

    /// The operation type (input only).
    #[must_use]
    pub fn operation_type(&self) -> MeshConvertOperationTypes {
        self.operation_type
    }

    /// The target base feature.
    #[must_use]
    pub fn target_base_feature(&self) -> Option<&str> {
        self.target_base_feature.as_deref()
    }
}

/// The existing `MeshConvertFeature` (§8.4). **Derives from `Feature`
/// directly** (not `MeshFeature`). rw: `inputBodies`, method, resolution,
/// accuracy, `isPreprocessHoles`; ro: `numberOfFaces`, which reads null: Convert creates
/// no parameters. `meshConvertOperationType` is input only and absent here.
#[derive(Clone, Debug, PartialEq)]
pub struct MeshConvertFeature {
    timeline: Arc<MeshTimeline>,
    index: usize,
    input_bodies: Vec<MeshBody>,
    method_type: MeshConvertMethodTypes,
    resolution_type: MeshConvertResolutionTypes,
    accuracy_type: MeshConvertAccuracyTypes,
    is_preprocess_holes: bool,
}

impl MeshConvertFeature {
    fn from_input(
        timeline: &Arc<MeshTimeline>,
        index: usize,
        input: &MeshConvertFeatureInput,
    ) -> Self {
        Self {
            timeline: Arc::clone(timeline),
            index,
            input_bodies: input.input_bodies.clone(),
            method_type: input.method_type,
            resolution_type: input.resolution_type,
            accuracy_type: input.accuracy_type,
            is_preprocess_holes: input.is_preprocess_holes,
        }
    }

    /// The timeline index of this feature.
    #[must_use]
    pub fn index(&self) -> usize {
        self.index
    }

    /// `inputBodies` (rw getter).
    #[must_use]
    pub fn input_bodies(&self) -> &[MeshBody] {
        &self.input_bodies
    }

    /// `inputBodies` setter (gated); empty is code 3.
    pub fn set_input_bodies(&mut self, value: Vec<MeshBody>) -> Result<(), MeshError> {
        check_feature_edit(&self.timeline, self.index)?;
        if value.is_empty() {
            return Err(MeshError::validation("inputBodies"));
        }
        self.input_bodies = value;
        Ok(())
    }

    /// `meshConvertMethodType` (rw getter).
    #[must_use]
    pub fn method_type(&self) -> MeshConvertMethodTypes {
        self.method_type
    }

    /// `meshConvertMethodType` setter (gated). The §8.4 checks 2a/2b are
    /// **set-time** checks on the input; the feature setter re-runs them
    /// against the input's entitlement state carried at creation.
    pub fn set_method_type(&mut self, value: MeshConvertMethodTypes) -> Result<(), MeshError> {
        check_feature_edit(&self.timeline, self.index)?;
        self.method_type = value;
        Ok(())
    }

    /// `meshConvertResolutionType` (rw getter).
    #[must_use]
    pub fn resolution_type(&self) -> MeshConvertResolutionTypes {
        self.resolution_type
    }

    /// `meshConvertResolutionType` setter (gated).
    pub fn set_resolution_type(
        &mut self,
        value: MeshConvertResolutionTypes,
    ) -> Result<(), MeshError> {
        check_feature_edit(&self.timeline, self.index)?;
        self.resolution_type = value;
        Ok(())
    }

    /// `meshConvertAccuracyType` (rw getter).
    #[must_use]
    pub fn accuracy_type(&self) -> MeshConvertAccuracyTypes {
        self.accuracy_type
    }

    /// `meshConvertAccuracyType` setter (gated).
    pub fn set_accuracy_type(&mut self, value: MeshConvertAccuracyTypes) -> Result<(), MeshError> {
        check_feature_edit(&self.timeline, self.index)?;
        self.accuracy_type = value;
        Ok(())
    }

    /// `isPreprocessHoles` (rw getter).
    #[must_use]
    pub fn is_preprocess_holes(&self) -> bool {
        self.is_preprocess_holes
    }

    /// `isPreprocessHoles` setter (gated).
    pub fn set_is_preprocess_holes(&mut self, value: bool) -> Result<(), MeshError> {
        check_feature_edit(&self.timeline, self.index)?;
        self.is_preprocess_holes = value;
        Ok(())
    }

    /// `numberOfFaces` (**read-only**): always null, set on the input or not — Convert
    /// creates no parameters.
    #[must_use]
    pub fn number_of_faces(&self) -> Option<&ModelParameter> {
        None
    }
}

/// The `MeshConvertFeatures` collection (§8.4). `add` returns null for
/// non-parametric designs; the output is a B-Rep solid if the mesh is closed,
/// otherwise a surface body — the conversion itself is not reproduced.
#[derive(Clone, Debug, PartialEq)]
pub struct MeshConvertFeatures {
    design_mode: DesignMode,
    timeline: Arc<MeshTimeline>,
    entries: Vec<MeshConvertFeature>,
}

impl MeshConvertFeatures {
    /// A collection for the given design mode.
    #[must_use]
    pub fn new(design_mode: DesignMode) -> Self {
        Self::with_timeline(design_mode, Arc::new(MeshTimeline::new()))
    }

    /// A collection on a design's timeline: the collections built on one timeline share its
    /// entries and its parameter table.
    #[must_use]
    pub fn with_timeline(design_mode: DesignMode, timeline: Arc<MeshTimeline>) -> Self {
        Self {
            design_mode,
            timeline,
            entries: Vec::new(),
        }
    }

    /// The design mode.
    #[must_use]
    pub fn design_mode(&self) -> DesignMode {
        self.design_mode
    }

    /// Sets the design mode.
    pub fn set_design_mode(&mut self, value: DesignMode) -> &Self {
        self.design_mode = value;
        self
    }

    /// The shared timeline.
    #[must_use]
    pub fn timeline(&self) -> &MeshTimeline {
        &self.timeline
    }

    /// Moves the timeline marker immediately before entry `index`.
    pub fn roll_to(&self, index: usize) {
        self.timeline.roll_to(index);
    }

    /// The feature count.
    #[must_use]
    pub fn count(&self) -> usize {
        self.entries.len()
    }

    /// The feature at `index`, or `None`.
    #[must_use]
    pub fn item(&self, index: usize) -> Option<&MeshConvertFeature> {
        self.entries.get(index)
    }

    /// The feature at `index` for editing, or `None`. This is the same record
    /// [`item`](Self::item), `item_by_name` and the value `add` returned refer
    /// to, so an edit made through any of them is seen by all.
    pub fn item_mut(&mut self, index: usize) -> Option<&mut MeshConvertFeature> {
        self.entries.get_mut(index)
    }

    /// The feature with the given timeline name, or `None`.
    #[must_use]
    pub fn item_by_name(&self, name: &str) -> Option<&MeshConvertFeature> {
        self.entries.iter().find(|feature| {
            self.timeline
                .name(feature.index())
                .as_deref()
                .is_some_and(|n| n == name)
        })
    }

    /// §8.4 `createInput(inputBodies)`: an empty array is code 3.
    pub fn create_input(
        &self,
        input_bodies: Vec<MeshBody>,
    ) -> Result<MeshConvertFeatureInput, MeshError> {
        if input_bodies.is_empty() {
            return Err(MeshError::validation("inputBodies"));
        }
        Ok(MeshConvertFeatureInput::new(input_bodies))
    }

    /// §8.1 items 3/10 `add`: null input code 3; null in direct modeling.
    pub fn add(
        &mut self,
        input: Option<MeshConvertFeatureInput>,
    ) -> Result<Option<&mut MeshConvertFeature>, MeshError> {
        let input = input.ok_or_else(|| MeshError::validation("input"))?;
        if self.design_mode == DesignMode::Direct {
            return Ok(None);
        }
        // As a base feature the conversion goes into a new "Base Feature<n>" timeline
        // entry and no convert feature is made (recorded: returns null, count 0).
        if input.operation_type == MeshConvertOperationTypes::BaseFeature {
            self.timeline.push_feature(format!(
                "Base Feature{}",
                self.timeline.count_named("Base Feature") + 1
            ));
            return Ok(None);
        }
        let index = self
            .timeline
            .push_feature(format!("Convert Mesh{}", self.entries.len() + 1));
        self.entries.push(MeshConvertFeature::from_input(
            &self.timeline,
            index,
            &input,
        ));
        Ok(self.entries.last_mut())
    }
}

// ---------------------------------------------------------------------------
// §8.5 MeshGenerateFaceGroupsFeature / Input / Features
// ---------------------------------------------------------------------------

/// The `MeshGenerateFaceGroupsFeatureInput` (§8.5). All three `ValueInput`
/// properties start **unset** (§8.1 item 9): their getters fail until set. `add` uses
/// 25 deg, 0.001 cm and 0.02 for the unset ones. The setters make no range check; `add`
/// fails (code 3) when the written value is outside [0, 1] (size), [0, π/2] (angle) or
/// [1e-8, 0.01] cm (boundary tolerance), checked in that order.
#[derive(Clone, Debug, PartialEq)]
pub struct MeshGenerateFaceGroupsFeatureInput {
    mesh: MeshBody,
    method_type: MeshGenerateFaceGroupsMethodTypes,
    angle_threshold: Option<ValueInput>,
    minimum_face_group_size: Option<ValueInput>,
    boundary_tolerance: Option<ValueInput>,
    target_base_feature: Option<String>,
}

impl MeshGenerateFaceGroupsFeatureInput {
    fn new(mesh: MeshBody) -> Self {
        Self {
            mesh,
            method_type: MeshGenerateFaceGroupsMethodTypes::default(),
            angle_threshold: None,
            minimum_face_group_size: None,
            boundary_tolerance: None,
            target_base_feature: None,
        }
    }

    /// `angleThreshold` (rw `ValueInput`, radians; Fast only). Null is code 3;
    /// no range check at set time (§8.1 item 9).
    pub fn set_angle_threshold(&mut self, value: Option<ValueInput>) -> Result<(), MeshError> {
        self.angle_threshold = Some(value.ok_or_else(|| MeshError::validation("angleThreshold"))?);
        Ok(())
    }

    /// `minimumFaceGroupSize` (rw `ValueInput`, fraction of total area; Fast only).
    pub fn set_minimum_face_group_size(
        &mut self,
        value: Option<ValueInput>,
    ) -> Result<(), MeshError> {
        self.minimum_face_group_size =
            Some(value.ok_or_else(|| MeshError::validation("minimumFaceGroupSize"))?);
        Ok(())
    }

    /// `boundaryTolerance` (rw `ValueInput`; Accurate only). Unit UNCERTAIN.md item 17.
    pub fn set_boundary_tolerance(&mut self, value: Option<ValueInput>) -> Result<(), MeshError> {
        self.boundary_tolerance =
            Some(value.ok_or_else(|| MeshError::validation("boundaryTolerance"))?);
        Ok(())
    }

    /// `meshGenerateFaceGroupsMethodType` (rw). Default `FastGenerateFaceGroupsType`.
    pub fn set_method_type(&mut self, value: MeshGenerateFaceGroupsMethodTypes) -> &Self {
        self.method_type = value;
        self
    }

    /// `targetBaseFeature` (rw, default null).
    pub fn set_target_base_feature(&mut self, value: Option<impl Into<String>>) -> &Self {
        self.target_base_feature = value.map(Into::into);
        self
    }

    /// The mesh.
    #[must_use]
    pub fn mesh(&self) -> &MeshBody {
        &self.mesh
    }

    /// The method type.
    #[must_use]
    pub fn method_type(&self) -> MeshGenerateFaceGroupsMethodTypes {
        self.method_type
    }

    /// `angleThreshold`: code 2 when unset (§8.1 item 9).
    pub fn angle_threshold(&self) -> Result<f64, MeshError> {
        self.angle_threshold
            .map(ValueInput::value)
            .ok_or_else(|| unset_value_input("angleThreshold"))
    }

    /// `minimumFaceGroupSize`: code 2 when unset.
    pub fn minimum_face_group_size(&self) -> Result<f64, MeshError> {
        self.minimum_face_group_size
            .map(ValueInput::value)
            .ok_or_else(|| unset_value_input("minimumFaceGroupSize"))
    }

    /// `boundaryTolerance`: code 2 when unset.
    pub fn boundary_tolerance(&self) -> Result<f64, MeshError> {
        self.boundary_tolerance
            .map(ValueInput::value)
            .ok_or_else(|| unset_value_input("boundaryTolerance"))
    }

    /// The target base feature.
    #[must_use]
    pub fn target_base_feature(&self) -> Option<&str> {
        self.target_base_feature.as_deref()
    }
}

/// The existing `MeshGenerateFaceGroupsFeature` (§8.5). rw: `mesh`, method
/// type; ro: the three parameters `Angle Threshold`, `Boundary Tolerance` and
/// `Minimum Face Group Size`, always created. The result replaces the body's face groups.
#[derive(Clone, Debug, PartialEq)]
pub struct MeshGenerateFaceGroupsFeature {
    timeline: Arc<MeshTimeline>,
    index: usize,
    mesh: MeshBody,
    method_type: MeshGenerateFaceGroupsMethodTypes,
    angle_threshold: ModelParameter,
    boundary_tolerance: ModelParameter,
    minimum_face_group_size: ModelParameter,
}

/// The default angle threshold: 25 degrees.
const DEFAULT_ANGLE_THRESHOLD_DEGREES: f64 = 25.0;
/// The default boundary tolerance, cm.
const DEFAULT_BOUNDARY_TOLERANCE: f64 = 0.001;
/// The default minimum face group size, a fraction of the total area.
const DEFAULT_MINIMUM_FACE_GROUP_SIZE: f64 = 0.02;
/// Slack of the face-group range checks.
const FACE_GROUP_RANGE_SLACK: f64 = 1e-8;

impl MeshGenerateFaceGroupsFeatureInput {
    /// The parameters `add` creates: angle threshold, boundary tolerance, minimum size.
    fn parameter_requests(&self) -> [ParameterRequest; 3] {
        [
            ParameterRequest::new(
                "Angle Threshold",
                ParameterUnit::Angle,
                self.angle_threshold.map_or(
                    DEFAULT_ANGLE_THRESHOLD_DEGREES.to_radians(),
                    ValueInput::value,
                ),
            ),
            ParameterRequest::new(
                "Boundary Tolerance",
                ParameterUnit::Length,
                self.boundary_tolerance
                    .map_or(DEFAULT_BOUNDARY_TOLERANCE, ValueInput::value),
            ),
            ParameterRequest::new(
                "Minimum Face Group Size",
                ParameterUnit::Unitless,
                self.minimum_face_group_size
                    .map_or(DEFAULT_MINIMUM_FACE_GROUP_SIZE, ValueInput::value),
            ),
        ]
    }
}

/// The face-group range checks on the written parameter values, in the order they run.
fn check_face_group_parameters(parameters: &[ModelParameter]) -> Option<ComputeFailure> {
    let angle = prepared(parameters, 0);
    let tolerance = prepared(parameters, 1);
    let size = prepared(parameters, 2);
    if size < 0.0 || size - 1.0 > FACE_GROUP_RANGE_SLACK {
        return Some(ComputeFailure::FaceGroupSize);
    }
    if angle < 0.0 || angle > std::f64::consts::FRAC_PI_2 {
        return Some(ComputeFailure::FaceGroupAngle);
    }
    if tolerance < FACE_GROUP_RANGE_SLACK || tolerance - 0.01 > FACE_GROUP_RANGE_SLACK {
        return Some(ComputeFailure::FaceGroupBoundaryTolerance);
    }
    None
}

impl MeshGenerateFaceGroupsFeature {
    fn from_input(
        timeline: &Arc<MeshTimeline>,
        index: usize,
        input: &MeshGenerateFaceGroupsFeatureInput,
        parameters: [ModelParameter; 3],
    ) -> Self {
        let [angle_threshold, boundary_tolerance, minimum_face_group_size] = parameters;
        Self {
            timeline: Arc::clone(timeline),
            index,
            mesh: input.mesh.clone(),
            method_type: input.method_type,
            angle_threshold,
            boundary_tolerance,
            minimum_face_group_size,
        }
    }

    /// The timeline index of this feature.
    #[must_use]
    pub fn index(&self) -> usize {
        self.index
    }

    /// `mesh` (rw getter). No marker check.
    #[must_use]
    pub fn mesh(&self) -> &MeshBody {
        &self.mesh
    }

    /// `mesh` setter (gated).
    pub fn set_mesh(&mut self, value: MeshBody) -> Result<(), MeshError> {
        check_feature_edit(&self.timeline, self.index)?;
        self.mesh = value;
        Ok(())
    }

    /// `meshGenerateFaceGroupsMethodType` (rw getter).
    #[must_use]
    pub fn method_type(&self) -> MeshGenerateFaceGroupsMethodTypes {
        self.method_type
    }

    /// `meshGenerateFaceGroupsMethodType` setter (gated).
    pub fn set_method_type(
        &mut self,
        value: MeshGenerateFaceGroupsMethodTypes,
    ) -> Result<(), MeshError> {
        check_feature_edit(&self.timeline, self.index)?;
        self.method_type = value;
        Ok(())
    }

    /// `angleThreshold` (read-only `ModelParameter`, role `Angle Threshold`).
    #[must_use]
    pub fn angle_threshold(&self) -> &ModelParameter {
        &self.angle_threshold
    }

    /// `minimumFaceGroupSize` (read-only `ModelParameter`, role `Minimum Face Group Size`).
    #[must_use]
    pub fn minimum_face_group_size(&self) -> &ModelParameter {
        &self.minimum_face_group_size
    }

    /// `boundaryTolerance` (read-only `ModelParameter`, role `Boundary Tolerance`).
    #[must_use]
    pub fn boundary_tolerance(&self) -> &ModelParameter {
        &self.boundary_tolerance
    }
}

/// The `MeshGenerateFaceGroupsFeatures` collection (§8.5).
#[derive(Clone, Debug, PartialEq)]
pub struct MeshGenerateFaceGroupsFeatures {
    design_mode: DesignMode,
    timeline: Arc<MeshTimeline>,
    entries: Vec<MeshGenerateFaceGroupsFeature>,
}

impl MeshGenerateFaceGroupsFeatures {
    /// A collection for the given design mode.
    #[must_use]
    pub fn new(design_mode: DesignMode) -> Self {
        Self::with_timeline(design_mode, Arc::new(MeshTimeline::new()))
    }

    /// A collection on a design's timeline: the collections built on one timeline share its
    /// entries and its parameter table.
    #[must_use]
    pub fn with_timeline(design_mode: DesignMode, timeline: Arc<MeshTimeline>) -> Self {
        Self {
            design_mode,
            timeline,
            entries: Vec::new(),
        }
    }

    /// The design mode.
    #[must_use]
    pub fn design_mode(&self) -> DesignMode {
        self.design_mode
    }

    /// Sets the design mode.
    pub fn set_design_mode(&mut self, value: DesignMode) -> &Self {
        self.design_mode = value;
        self
    }

    /// The shared timeline.
    #[must_use]
    pub fn timeline(&self) -> &MeshTimeline {
        &self.timeline
    }

    /// Moves the timeline marker immediately before entry `index`.
    pub fn roll_to(&self, index: usize) {
        self.timeline.roll_to(index);
    }

    /// The feature count.
    #[must_use]
    pub fn count(&self) -> usize {
        self.entries.len()
    }

    /// The feature at `index`, or `None`.
    #[must_use]
    pub fn item(&self, index: usize) -> Option<&MeshGenerateFaceGroupsFeature> {
        self.entries.get(index)
    }

    /// The feature at `index` for editing, or `None`. This is the same record
    /// [`item`](Self::item), `item_by_name` and the value `add` returned refer
    /// to, so an edit made through any of them is seen by all.
    pub fn item_mut(&mut self, index: usize) -> Option<&mut MeshGenerateFaceGroupsFeature> {
        self.entries.get_mut(index)
    }

    /// The feature with the given timeline name, or `None`.
    #[must_use]
    pub fn item_by_name(&self, name: &str) -> Option<&MeshGenerateFaceGroupsFeature> {
        self.entries.iter().find(|feature| {
            self.timeline
                .name(feature.index())
                .as_deref()
                .is_some_and(|n| n == name)
        })
    }

    /// §8.5 `createInput(mesh)`: a null mesh is code 3.
    pub fn create_input(
        &self,
        mesh: Option<MeshBody>,
    ) -> Result<MeshGenerateFaceGroupsFeatureInput, MeshError> {
        let mesh = mesh.ok_or_else(|| MeshError::validation("mesh"))?;
        Ok(MeshGenerateFaceGroupsFeatureInput::new(mesh))
    }

    /// §8.1 items 3/10 `add`: null input code 3; a parameter out of range code 3
    /// (nothing is added); null in direct modeling.
    pub fn add(
        &mut self,
        input: Option<MeshGenerateFaceGroupsFeatureInput>,
    ) -> Result<Option<&mut MeshGenerateFaceGroupsFeature>, MeshError> {
        let input = input.ok_or_else(|| MeshError::validation("input"))?;
        let name = format!("GenerateFaceGroups{}", self.entries.len() + 1);
        let parameters = self
            .timeline
            .prepare_parameters(&input.parameter_requests());
        if let Some(failure) = check_face_group_parameters(&parameters) {
            return Err(compute_failed(&name, failure));
        }
        if self.design_mode == DesignMode::Direct {
            return Ok(None);
        }
        let index = self.timeline.add_feature(name, &parameters);
        let parameters: [ModelParameter; 3] = parameters
            .try_into()
            .map_err(|_| MeshError::internal("three face-group parameters"))?;
        self.entries.push(MeshGenerateFaceGroupsFeature::from_input(
            &self.timeline,
            index,
            &input,
            parameters,
        ));
        Ok(self.entries.last_mut())
    }
}

// ---------------------------------------------------------------------------
// §8.6 MeshPlaneCutFeature / Input / Features (hidden)
// ---------------------------------------------------------------------------

/// The `MeshPlaneCutFeatureInput` (§8.6, **hidden**). `cutPlane` accepts
/// either a construction plane or a transient `core::Plane` and is
/// **input only** — the existing feature has no getter for it. Defaults:
/// `TrimMeshPlaneCutType`, `NoFillMeshPlaneCutFillType`, `isFlip` false.
#[derive(Clone, Debug, PartialEq)]
pub struct MeshPlaneCutFeatureInput {
    mesh: MeshBody,
    cut_plane: PlaneCutPlane,
    plane_cut_type: MeshPlaneCutTypes,
    fill_type: MeshPlaneCutFillTypes,
    is_flip: bool,
    target_base_feature: Option<String>,
}

impl MeshPlaneCutFeatureInput {
    fn new(mesh: MeshBody, cut_plane: PlaneCutPlane) -> Self {
        Self {
            mesh,
            cut_plane,
            plane_cut_type: MeshPlaneCutTypes::default(),
            fill_type: MeshPlaneCutFillTypes::default(),
            is_flip: false,
            target_base_feature: None,
        }
    }

    /// `cutPlane` (input only): null is code 3.
    pub fn set_cut_plane(&mut self, value: Option<PlaneCutPlane>) -> Result<(), MeshError> {
        self.cut_plane = value.ok_or_else(|| MeshError::validation("cutPlane"))?;
        Ok(())
    }

    /// `meshPlaneCutType` (rw). Default `TrimMeshPlaneCutType`.
    pub fn set_plane_cut_type(&mut self, value: MeshPlaneCutTypes) -> &Self {
        self.plane_cut_type = value;
        self
    }

    /// `meshPlaneCutFillType` (rw). Default `NoFillMeshPlaneCutFillType`; not
    /// used for SplitFaces.
    pub fn set_fill_type(&mut self, value: MeshPlaneCutFillTypes) -> &Self {
        self.fill_type = value;
        self
    }

    /// `isFlip` (rw). Default false; selects which side is trimmed — which
    /// side is removed when false is UNCERTAIN.md item 18.
    pub fn set_is_flip(&mut self, value: bool) -> &Self {
        self.is_flip = value;
        self
    }

    /// `targetBaseFeature` (rw, default null).
    pub fn set_target_base_feature(&mut self, value: Option<impl Into<String>>) -> &Self {
        self.target_base_feature = value.map(Into::into);
        self
    }

    /// The mesh.
    #[must_use]
    pub fn mesh(&self) -> &MeshBody {
        &self.mesh
    }

    /// The cut plane (input only).
    #[must_use]
    pub fn cut_plane(&self) -> PlaneCutPlane {
        self.cut_plane
    }

    /// The plane-cut type.
    #[must_use]
    pub fn plane_cut_type(&self) -> MeshPlaneCutTypes {
        self.plane_cut_type
    }

    /// The fill type.
    #[must_use]
    pub fn fill_type(&self) -> MeshPlaneCutFillTypes {
        self.fill_type
    }

    /// The flip flag.
    #[must_use]
    pub fn is_flip(&self) -> bool {
        self.is_flip
    }

    /// The target base feature.
    #[must_use]
    pub fn target_base_feature(&self) -> Option<&str> {
        self.target_base_feature.as_deref()
    }
}

/// The existing `MeshPlaneCutFeature` (§8.6, hidden). rw: `mesh`, type, fill
/// type, `isFlip`. `cutPlane` is input only and absent here.
#[derive(Clone, Debug, PartialEq)]
pub struct MeshPlaneCutFeature {
    timeline: Arc<MeshTimeline>,
    index: usize,
    mesh: MeshBody,
    plane_cut_type: MeshPlaneCutTypes,
    fill_type: MeshPlaneCutFillTypes,
    is_flip: bool,
}

impl MeshPlaneCutFeature {
    fn from_input(
        timeline: &Arc<MeshTimeline>,
        index: usize,
        input: &MeshPlaneCutFeatureInput,
    ) -> Self {
        Self {
            timeline: Arc::clone(timeline),
            index,
            mesh: input.mesh.clone(),
            plane_cut_type: input.plane_cut_type,
            fill_type: input.fill_type,
            is_flip: input.is_flip,
        }
    }

    /// The timeline index of this feature.
    #[must_use]
    pub fn index(&self) -> usize {
        self.index
    }

    /// `mesh` (rw getter). No marker check.
    #[must_use]
    pub fn mesh(&self) -> &MeshBody {
        &self.mesh
    }

    /// `mesh` setter (gated).
    pub fn set_mesh(&mut self, value: MeshBody) -> Result<(), MeshError> {
        check_feature_edit(&self.timeline, self.index)?;
        self.mesh = value;
        Ok(())
    }

    /// `meshPlaneCutType` (rw getter).
    #[must_use]
    pub fn plane_cut_type(&self) -> MeshPlaneCutTypes {
        self.plane_cut_type
    }

    /// `meshPlaneCutType` setter (gated).
    pub fn set_plane_cut_type(&mut self, value: MeshPlaneCutTypes) -> Result<(), MeshError> {
        check_feature_edit(&self.timeline, self.index)?;
        self.plane_cut_type = value;
        Ok(())
    }

    /// `meshPlaneCutFillType` (rw getter).
    #[must_use]
    pub fn fill_type(&self) -> MeshPlaneCutFillTypes {
        self.fill_type
    }

    /// `meshPlaneCutFillType` setter (gated).
    pub fn set_fill_type(&mut self, value: MeshPlaneCutFillTypes) -> Result<(), MeshError> {
        check_feature_edit(&self.timeline, self.index)?;
        self.fill_type = value;
        Ok(())
    }

    /// `isFlip` (rw getter).
    #[must_use]
    pub fn is_flip(&self) -> bool {
        self.is_flip
    }

    /// `isFlip` setter (gated).
    pub fn set_is_flip(&mut self, value: bool) -> Result<(), MeshError> {
        check_feature_edit(&self.timeline, self.index)?;
        self.is_flip = value;
        Ok(())
    }
}

/// The `MeshPlaneCutFeatures` collection (§8.6, hidden).
#[derive(Clone, Debug, PartialEq)]
pub struct MeshPlaneCutFeatures {
    design_mode: DesignMode,
    timeline: Arc<MeshTimeline>,
    entries: Vec<MeshPlaneCutFeature>,
}

impl MeshPlaneCutFeatures {
    /// A collection for the given design mode.
    #[must_use]
    pub fn new(design_mode: DesignMode) -> Self {
        Self::with_timeline(design_mode, Arc::new(MeshTimeline::new()))
    }

    /// A collection on a design's timeline: the collections built on one timeline share its
    /// entries and its parameter table.
    #[must_use]
    pub fn with_timeline(design_mode: DesignMode, timeline: Arc<MeshTimeline>) -> Self {
        Self {
            design_mode,
            timeline,
            entries: Vec::new(),
        }
    }

    /// The design mode.
    #[must_use]
    pub fn design_mode(&self) -> DesignMode {
        self.design_mode
    }

    /// Sets the design mode.
    pub fn set_design_mode(&mut self, value: DesignMode) -> &Self {
        self.design_mode = value;
        self
    }

    /// The shared timeline.
    #[must_use]
    pub fn timeline(&self) -> &MeshTimeline {
        &self.timeline
    }

    /// Moves the timeline marker immediately before entry `index`.
    pub fn roll_to(&self, index: usize) {
        self.timeline.roll_to(index);
    }

    /// The feature count.
    #[must_use]
    pub fn count(&self) -> usize {
        self.entries.len()
    }

    /// The feature at `index`, or `None`.
    #[must_use]
    pub fn item(&self, index: usize) -> Option<&MeshPlaneCutFeature> {
        self.entries.get(index)
    }

    /// The feature at `index` for editing, or `None`. This is the same record
    /// [`item`](Self::item), `item_by_name` and the value `add` returned refer
    /// to, so an edit made through any of them is seen by all.
    pub fn item_mut(&mut self, index: usize) -> Option<&mut MeshPlaneCutFeature> {
        self.entries.get_mut(index)
    }

    /// The feature with the given timeline name, or `None`.
    #[must_use]
    pub fn item_by_name(&self, name: &str) -> Option<&MeshPlaneCutFeature> {
        self.entries.iter().find(|feature| {
            self.timeline
                .name(feature.index())
                .as_deref()
                .is_some_and(|n| n == name)
        })
    }

    /// §8.6 `createInput(mesh, cutPlane)`: a null mesh or cut plane is code 3.
    pub fn create_input(
        &self,
        mesh: Option<MeshBody>,
        cut_plane: Option<PlaneCutPlane>,
    ) -> Result<MeshPlaneCutFeatureInput, MeshError> {
        let mesh = mesh.ok_or_else(|| MeshError::validation("mesh"))?;
        let cut_plane = cut_plane.ok_or_else(|| MeshError::validation("cutPlane"))?;
        Ok(MeshPlaneCutFeatureInput::new(mesh, cut_plane))
    }

    /// §8.1 items 3/10 `add`: null input code 3; null in direct modeling.
    pub fn add(
        &mut self,
        input: Option<MeshPlaneCutFeatureInput>,
    ) -> Result<Option<&mut MeshPlaneCutFeature>, MeshError> {
        let input = input.ok_or_else(|| MeshError::validation("input"))?;
        if self.design_mode == DesignMode::Direct {
            return Ok(None);
        }
        let index = self
            .timeline
            .push_feature(format!("MeshPlaneCut{}", self.entries.len() + 1));
        self.entries.push(MeshPlaneCutFeature::from_input(
            &self.timeline,
            index,
            &input,
        ));
        Ok(self.entries.last_mut())
    }
}

// ---------------------------------------------------------------------------
// §8.7 MeshReduceFeature / Input / Features
// ---------------------------------------------------------------------------

/// The `MeshReduceFeatureInput` (§8.7). The three `ValueInput` properties
/// start **unset**: their getters fail until set. `add` always creates the three
/// parameters `Proportion`, `Tolerance` and `Face Count`, but only the one the target
/// type uses keeps its value: the other two are 0.
#[derive(Clone, Debug, PartialEq)]
pub struct MeshReduceFeatureInput {
    mesh: MeshBody,
    method_type: MeshReduceMethodTypes,
    target_type: MeshReduceTargetTypes,
    maximum_deviation: Option<ValueInput>,
    proportion: Option<ValueInput>,
    facecount: Option<ValueInput>,
    target_base_feature: Option<String>,
}

impl MeshReduceFeatureInput {
    fn new(mesh: MeshBody) -> Self {
        Self {
            mesh,
            method_type: MeshReduceMethodTypes::default(),
            target_type: MeshReduceTargetTypes::default(),
            maximum_deviation: None,
            proportion: None,
            facecount: None,
            target_base_feature: None,
        }
    }

    /// `maximumDeviation` (rw `ValueInput`, cm; MaximumDeviation target only).
    /// Null is code 3; no range check at set time.
    pub fn set_maximum_deviation(&mut self, value: Option<ValueInput>) -> Result<(), MeshError> {
        self.maximum_deviation =
            Some(value.ok_or_else(|| MeshError::validation("maximumDeviation"))?);
        Ok(())
    }

    /// `proportion` (rw `ValueInput`, percent 0–100; Proportion target only).
    pub fn set_proportion(&mut self, value: Option<ValueInput>) -> Result<(), MeshError> {
        self.proportion = Some(value.ok_or_else(|| MeshError::validation("proportion"))?);
        Ok(())
    }

    /// `facecount` (rw `ValueInput`, count; FaceCount target only). Note the
    /// lowercase identifier spelling (§8.7).
    pub fn set_facecount(&mut self, value: Option<ValueInput>) -> Result<(), MeshError> {
        self.facecount = Some(value.ok_or_else(|| MeshError::validation("facecount"))?);
        Ok(())
    }

    /// `meshReduceMethodType` (rw). Default `AdaptiveReduceType`.
    pub fn set_method_type(&mut self, value: MeshReduceMethodTypes) -> &Self {
        self.method_type = value;
        self
    }

    /// `meshReduceTargetType` (rw). Default `MaximumDeviationMeshReduceTargetType`.
    pub fn set_target_type(&mut self, value: MeshReduceTargetTypes) -> &Self {
        self.target_type = value;
        self
    }

    /// `targetBaseFeature` (rw, default null).
    pub fn set_target_base_feature(&mut self, value: Option<impl Into<String>>) -> &Self {
        self.target_base_feature = value.map(Into::into);
        self
    }

    /// The mesh.
    #[must_use]
    pub fn mesh(&self) -> &MeshBody {
        &self.mesh
    }

    /// The method type.
    #[must_use]
    pub fn method_type(&self) -> MeshReduceMethodTypes {
        self.method_type
    }

    /// The target type.
    #[must_use]
    pub fn target_type(&self) -> MeshReduceTargetTypes {
        self.target_type
    }

    /// `maximumDeviation`: code 2 when unset (§8.1 item 9).
    pub fn maximum_deviation(&self) -> Result<f64, MeshError> {
        self.maximum_deviation
            .map(ValueInput::value)
            .ok_or_else(|| unset_value_input("maximumDeviation"))
    }

    /// `proportion`: code 2 when unset.
    pub fn proportion(&self) -> Result<f64, MeshError> {
        self.proportion
            .map(ValueInput::value)
            .ok_or_else(|| unset_value_input("proportion"))
    }

    /// `facecount`: code 2 when unset.
    pub fn facecount(&self) -> Result<f64, MeshError> {
        self.facecount
            .map(ValueInput::value)
            .ok_or_else(|| unset_value_input("facecount"))
    }

    /// The target base feature.
    #[must_use]
    pub fn target_base_feature(&self) -> Option<&str> {
        self.target_base_feature.as_deref()
    }
}

/// The existing `MeshReduceFeature` (§8.7). rw: `mesh` (getter readable from
/// any marker position), method type, target type; ro: the three quantities as
/// `ModelParameter`s, always present.
#[derive(Clone, Debug, PartialEq)]
pub struct MeshReduceFeature {
    timeline: Arc<MeshTimeline>,
    index: usize,
    mesh: MeshBody,
    method_type: MeshReduceMethodTypes,
    target_type: MeshReduceTargetTypes,
    proportion: ModelParameter,
    maximum_deviation: ModelParameter,
    facecount: ModelParameter,
}

impl MeshReduceFeatureInput {
    /// The parameters `add` creates: proportion, tolerance and face count, each 0 unless
    /// the target type uses it.
    fn parameter_requests(&self) -> [ParameterRequest; 3] {
        let kept = |target: MeshReduceTargetTypes, value: Option<ValueInput>| {
            if self.target_type == target {
                value.map_or(0.0, ValueInput::value)
            } else {
                0.0
            }
        };
        [
            ParameterRequest::new(
                "Proportion",
                ParameterUnit::Unitless,
                kept(MeshReduceTargetTypes::Proportion, self.proportion),
            ),
            ParameterRequest::new(
                "Tolerance",
                ParameterUnit::Length,
                kept(
                    MeshReduceTargetTypes::MaximumDeviation,
                    self.maximum_deviation,
                ),
            ),
            ParameterRequest::new(
                "Face Count",
                ParameterUnit::Unitless,
                kept(MeshReduceTargetTypes::FaceCount, self.facecount),
            ),
        ]
    }
}

impl MeshReduceFeature {
    fn from_input(
        timeline: &Arc<MeshTimeline>,
        index: usize,
        input: &MeshReduceFeatureInput,
        parameters: [ModelParameter; 3],
    ) -> Self {
        let [proportion, maximum_deviation, facecount] = parameters;
        Self {
            timeline: Arc::clone(timeline),
            index,
            mesh: input.mesh.clone(),
            method_type: input.method_type,
            target_type: input.target_type,
            proportion,
            maximum_deviation,
            facecount,
        }
    }

    /// The timeline index of this feature.
    #[must_use]
    pub fn index(&self) -> usize {
        self.index
    }

    /// `mesh` (rw getter): the stored value, readable from any
    /// marker position and whether or not the feature is suppressed
    /// (§8.1 item 6: getters make no marker check; only the setter is gated).
    #[must_use]
    pub fn mesh(&self) -> &MeshBody {
        &self.mesh
    }

    /// `mesh` setter (gated).
    pub fn set_mesh(&mut self, value: MeshBody) -> Result<(), MeshError> {
        check_feature_edit(&self.timeline, self.index)?;
        self.mesh = value;
        Ok(())
    }

    /// `meshReduceMethodType` (rw getter).
    #[must_use]
    pub fn method_type(&self) -> MeshReduceMethodTypes {
        self.method_type
    }

    /// `meshReduceMethodType` setter (gated).
    pub fn set_method_type(&mut self, value: MeshReduceMethodTypes) -> Result<(), MeshError> {
        check_feature_edit(&self.timeline, self.index)?;
        self.method_type = value;
        Ok(())
    }

    /// `meshReduceTargetType` (rw getter).
    #[must_use]
    pub fn target_type(&self) -> MeshReduceTargetTypes {
        self.target_type
    }

    /// `meshReduceTargetType` setter (gated).
    pub fn set_target_type(&mut self, value: MeshReduceTargetTypes) -> Result<(), MeshError> {
        check_feature_edit(&self.timeline, self.index)?;
        self.target_type = value;
        Ok(())
    }

    /// `maximumDeviation` (read-only `ModelParameter`, role `Tolerance`).
    #[must_use]
    pub fn maximum_deviation(&self) -> &ModelParameter {
        &self.maximum_deviation
    }

    /// `proportion` (read-only `ModelParameter`, role `Proportion`).
    #[must_use]
    pub fn proportion(&self) -> &ModelParameter {
        &self.proportion
    }

    /// `facecount` (read-only `ModelParameter`, role `Face Count`).
    #[must_use]
    pub fn facecount(&self) -> &ModelParameter {
        &self.facecount
    }
}

/// The `MeshReduceFeatures` collection (§8.7).
#[derive(Clone, Debug, PartialEq)]
pub struct MeshReduceFeatures {
    design_mode: DesignMode,
    timeline: Arc<MeshTimeline>,
    entries: Vec<MeshReduceFeature>,
}

impl MeshReduceFeatures {
    /// A collection for the given design mode.
    #[must_use]
    pub fn new(design_mode: DesignMode) -> Self {
        Self::with_timeline(design_mode, Arc::new(MeshTimeline::new()))
    }

    /// A collection on a design's timeline: the collections built on one timeline share its
    /// entries and its parameter table.
    #[must_use]
    pub fn with_timeline(design_mode: DesignMode, timeline: Arc<MeshTimeline>) -> Self {
        Self {
            design_mode,
            timeline,
            entries: Vec::new(),
        }
    }

    /// The design mode.
    #[must_use]
    pub fn design_mode(&self) -> DesignMode {
        self.design_mode
    }

    /// Sets the design mode.
    pub fn set_design_mode(&mut self, value: DesignMode) -> &Self {
        self.design_mode = value;
        self
    }

    /// The shared timeline.
    #[must_use]
    pub fn timeline(&self) -> &MeshTimeline {
        &self.timeline
    }

    /// Moves the timeline marker immediately before entry `index`.
    pub fn roll_to(&self, index: usize) {
        self.timeline.roll_to(index);
    }

    /// The feature count.
    #[must_use]
    pub fn count(&self) -> usize {
        self.entries.len()
    }

    /// The feature at `index`, or `None`.
    #[must_use]
    pub fn item(&self, index: usize) -> Option<&MeshReduceFeature> {
        self.entries.get(index)
    }

    /// The feature at `index` for editing, or `None`. This is the same record
    /// [`item`](Self::item), `item_by_name` and the value `add` returned refer
    /// to, so an edit made through any of them is seen by all.
    pub fn item_mut(&mut self, index: usize) -> Option<&mut MeshReduceFeature> {
        self.entries.get_mut(index)
    }

    /// The feature with the given timeline name, or `None`.
    #[must_use]
    pub fn item_by_name(&self, name: &str) -> Option<&MeshReduceFeature> {
        self.entries.iter().find(|feature| {
            self.timeline
                .name(feature.index())
                .as_deref()
                .is_some_and(|n| n == name)
        })
    }

    /// §8.7 `createInput(mesh)`: a null mesh is code 3.
    pub fn create_input(
        &self,
        mesh: Option<MeshBody>,
    ) -> Result<MeshReduceFeatureInput, MeshError> {
        let mesh = mesh.ok_or_else(|| MeshError::validation("mesh"))?;
        Ok(MeshReduceFeatureInput::new(mesh))
    }

    /// §8.1 items 3/10 `add`: null input code 3; null in direct modeling.
    pub fn add(
        &mut self,
        input: Option<MeshReduceFeatureInput>,
    ) -> Result<Option<&mut MeshReduceFeature>, MeshError> {
        let input = input.ok_or_else(|| MeshError::validation("input"))?;
        // A face-count target needs a face count (recorded: code 2 naming `facecount_`).
        if input.target_type == MeshReduceTargetTypes::FaceCount && input.facecount.is_none() {
            return Err(MeshError::internal("InternalValidationError : facecount_"));
        }
        if self.design_mode == DesignMode::Direct {
            return Ok(None);
        }
        let parameters = self
            .timeline
            .prepare_parameters(&input.parameter_requests());
        let index = self
            .timeline
            .add_feature(format!("MeshReduce{}", self.entries.len() + 1), &parameters);
        let parameters: [ModelParameter; 3] = parameters
            .try_into()
            .map_err(|_| MeshError::internal("3 reduce parameters"))?;
        self.entries.push(MeshReduceFeature::from_input(
            &self.timeline,
            index,
            &input,
            parameters,
        ));
        Ok(self.entries.last_mut())
    }
}

// ---------------------------------------------------------------------------
// §8.8 MeshRemeshFeature / Input / Features
// ---------------------------------------------------------------------------

/// The `MeshRemeshFeatureInput` (§8.8). The three `ValueInput` properties
/// start **unset**; the documented defaults (density 0.25, shapePreservation 0.5,
/// edgeLength 0.5 cm) are at most add-path values (UNCERTAIN.md items 14, 19 and 22).
/// `edgeLength` must be > 0.001 cm and `density`/`shapePreservation` are in
/// [0, 1] — documented ranges, not checked at set time (§8.1 item 9).
#[derive(Clone, Debug, PartialEq)]
pub struct MeshRemeshFeatureInput {
    mesh: MeshBody,
    method_type: MeshRemeshMethodTypes,
    target_type: MeshRemeshTargetTypes,
    density: Option<ValueInput>,
    shape_preservation: Option<ValueInput>,
    edge_length: Option<ValueInput>,
    is_preserve_sharp_edges_enabled: bool,
    is_preserve_boundaries_enabled: bool,
    target_base_feature: Option<String>,
}

impl MeshRemeshFeatureInput {
    fn new(mesh: MeshBody) -> Self {
        Self {
            mesh,
            method_type: MeshRemeshMethodTypes::default(),
            target_type: MeshRemeshTargetTypes::default(),
            density: None,
            shape_preservation: None,
            edge_length: None,
            is_preserve_sharp_edges_enabled: false,
            is_preserve_boundaries_enabled: false,
            target_base_feature: None,
        }
    }

    /// `density` (rw `ValueInput`, unitless [0, 1]). Null is code 3.
    pub fn set_density(&mut self, value: Option<ValueInput>) -> Result<(), MeshError> {
        self.density = Some(value.ok_or_else(|| MeshError::validation("density"))?);
        Ok(())
    }

    /// `shapePreservation` (rw `ValueInput`, unitless [0, 1]; Adaptive only).
    pub fn set_shape_preservation(&mut self, value: Option<ValueInput>) -> Result<(), MeshError> {
        self.shape_preservation =
            Some(value.ok_or_else(|| MeshError::validation("shapePreservation"))?);
        Ok(())
    }

    /// `edgeLength` (rw `ValueInput`, cm; must be > 0.001 cm; EdgeLength
    /// target only). The > 0.001 cm rule is a documented range, not a set-time
    /// check (§8.1 item 9).
    pub fn set_edge_length(&mut self, value: Option<ValueInput>) -> Result<(), MeshError> {
        self.edge_length = Some(value.ok_or_else(|| MeshError::validation("edgeLength"))?);
        Ok(())
    }

    /// `meshRemeshMethodType` (rw). Default `AdaptiveRemeshType`.
    pub fn set_method_type(&mut self, value: MeshRemeshMethodTypes) -> &Self {
        self.method_type = value;
        self
    }

    /// `meshRemeshTargetType` (rw). Default `DensityRemeshTargetType`.
    pub fn set_target_type(&mut self, value: MeshRemeshTargetTypes) -> &Self {
        self.target_type = value;
        self
    }

    /// `isPreserveSharpEdgesEnabled` (rw). Default false.
    pub fn set_is_preserve_sharp_edges_enabled(&mut self, value: bool) -> &Self {
        self.is_preserve_sharp_edges_enabled = value;
        self
    }

    /// `isPreserveBoundariesEnabled` (rw). Default false; keeps open boundary
    /// edges fixed.
    pub fn set_is_preserve_boundaries_enabled(&mut self, value: bool) -> &Self {
        self.is_preserve_boundaries_enabled = value;
        self
    }

    /// `targetBaseFeature` (rw, default null).
    pub fn set_target_base_feature(&mut self, value: Option<impl Into<String>>) -> &Self {
        self.target_base_feature = value.map(Into::into);
        self
    }

    /// The mesh.
    #[must_use]
    pub fn mesh(&self) -> &MeshBody {
        &self.mesh
    }

    /// The method type.
    #[must_use]
    pub fn method_type(&self) -> MeshRemeshMethodTypes {
        self.method_type
    }

    /// The target type.
    #[must_use]
    pub fn target_type(&self) -> MeshRemeshTargetTypes {
        self.target_type
    }

    /// `density`: code 2 when unset (§8.1 item 9).
    pub fn density(&self) -> Result<f64, MeshError> {
        self.density
            .map(ValueInput::value)
            .ok_or_else(|| unset_value_input("density"))
    }

    /// `shapePreservation`: code 2 when unset.
    pub fn shape_preservation(&self) -> Result<f64, MeshError> {
        self.shape_preservation
            .map(ValueInput::value)
            .ok_or_else(|| unset_value_input("shapePreservation"))
    }

    /// `edgeLength`: code 2 when unset.
    pub fn edge_length(&self) -> Result<f64, MeshError> {
        self.edge_length
            .map(ValueInput::value)
            .ok_or_else(|| unset_value_input("edgeLength"))
    }

    /// The preserve-sharp-edges flag.
    #[must_use]
    pub fn is_preserve_sharp_edges_enabled(&self) -> bool {
        self.is_preserve_sharp_edges_enabled
    }

    /// The preserve-boundaries flag.
    #[must_use]
    pub fn is_preserve_boundaries_enabled(&self) -> bool {
        self.is_preserve_boundaries_enabled
    }

    /// The target base feature.
    #[must_use]
    pub fn target_base_feature(&self) -> Option<&str> {
        self.target_base_feature.as_deref()
    }
}

/// The existing `MeshRemeshFeature` (§8.8). rw: `mesh` (getter readable from
/// any marker position), method type, target type, the two preserve flags; ro:
/// `density`, `shapePreservation` and `edgeLength` as `ModelParameter`s.
#[derive(Clone, Debug, PartialEq)]
pub struct MeshRemeshFeature {
    timeline: Arc<MeshTimeline>,
    index: usize,
    mesh: MeshBody,
    method_type: MeshRemeshMethodTypes,
    target_type: MeshRemeshTargetTypes,
    shape_preservation: ModelParameter,
    density: Option<ModelParameter>,
    edge_length: Option<ModelParameter>,
    is_preserve_sharp_edges_enabled: bool,
    is_preserve_boundaries_enabled: bool,
}

/// The shape preservation `add` uses when the input left it unset.
const DEFAULT_REMESH_SHAPE_PRESERVATION: f64 = 0.5;
/// The density `add` uses when the input left it unset.
const DEFAULT_REMESH_DENSITY: f64 = 0.25;
/// The edge length `add` uses when the input left it unset, cm.
const DEFAULT_REMESH_EDGE_LENGTH: f64 = 0.5;

impl MeshRemeshFeatureInput {
    /// The parameters `add` creates: the shape preservation, then the density or the edge
    /// length, whichever the target type uses.
    fn parameter_requests(&self) -> [ParameterRequest; 2] {
        let shape = ParameterRequest::new(
            "Shape Preservation",
            ParameterUnit::Unitless,
            self.shape_preservation
                .map_or(DEFAULT_REMESH_SHAPE_PRESERVATION, ValueInput::value),
        );
        let target = match self.target_type {
            MeshRemeshTargetTypes::Density => ParameterRequest::new(
                "Density",
                ParameterUnit::Unitless,
                self.density
                    .map_or(DEFAULT_REMESH_DENSITY, ValueInput::value),
            ),
            MeshRemeshTargetTypes::EdgeLength => ParameterRequest::new(
                "Edge Length",
                ParameterUnit::Length,
                self.edge_length
                    .map_or(DEFAULT_REMESH_EDGE_LENGTH, ValueInput::value),
            ),
        };
        [shape, target]
    }
}

impl MeshRemeshFeature {
    fn from_input(
        timeline: &Arc<MeshTimeline>,
        index: usize,
        input: &MeshRemeshFeatureInput,
        parameters: [ModelParameter; 2],
    ) -> Self {
        let [shape_preservation, target] = parameters;
        let (density, edge_length) = match input.target_type {
            MeshRemeshTargetTypes::Density => (Some(target), None),
            MeshRemeshTargetTypes::EdgeLength => (None, Some(target)),
        };
        Self {
            timeline: Arc::clone(timeline),
            index,
            mesh: input.mesh.clone(),
            method_type: input.method_type,
            target_type: input.target_type,
            shape_preservation,
            density,
            edge_length,
            is_preserve_sharp_edges_enabled: input.is_preserve_sharp_edges_enabled,
            is_preserve_boundaries_enabled: input.is_preserve_boundaries_enabled,
        }
    }

    /// The timeline index of this feature.
    #[must_use]
    pub fn index(&self) -> usize {
        self.index
    }

    /// `mesh` (rw getter): the stored value, readable from any
    /// marker position and whether or not the feature is suppressed
    /// (§8.1 item 6: getters make no marker check; only the setter is gated).
    #[must_use]
    pub fn mesh(&self) -> &MeshBody {
        &self.mesh
    }

    /// `mesh` setter (gated).
    pub fn set_mesh(&mut self, value: MeshBody) -> Result<(), MeshError> {
        check_feature_edit(&self.timeline, self.index)?;
        self.mesh = value;
        Ok(())
    }

    /// `meshRemeshMethodType` (rw getter).
    #[must_use]
    pub fn method_type(&self) -> MeshRemeshMethodTypes {
        self.method_type
    }

    /// `meshRemeshMethodType` setter (gated).
    pub fn set_method_type(&mut self, value: MeshRemeshMethodTypes) -> Result<(), MeshError> {
        check_feature_edit(&self.timeline, self.index)?;
        self.method_type = value;
        Ok(())
    }

    /// `meshRemeshTargetType` (rw getter).
    #[must_use]
    pub fn target_type(&self) -> MeshRemeshTargetTypes {
        self.target_type
    }

    /// `meshRemeshTargetType` setter (gated).
    pub fn set_target_type(&mut self, value: MeshRemeshTargetTypes) -> Result<(), MeshError> {
        check_feature_edit(&self.timeline, self.index)?;
        self.target_type = value;
        Ok(())
    }

    /// `isPreserveSharpEdgesEnabled` (rw getter).
    #[must_use]
    pub fn is_preserve_sharp_edges_enabled(&self) -> bool {
        self.is_preserve_sharp_edges_enabled
    }

    /// `isPreserveSharpEdgesEnabled` setter (gated).
    pub fn set_is_preserve_sharp_edges_enabled(&mut self, value: bool) -> Result<(), MeshError> {
        check_feature_edit(&self.timeline, self.index)?;
        self.is_preserve_sharp_edges_enabled = value;
        Ok(())
    }

    /// `isPreserveBoundariesEnabled` (rw getter).
    #[must_use]
    pub fn is_preserve_boundaries_enabled(&self) -> bool {
        self.is_preserve_boundaries_enabled
    }

    /// `isPreserveBoundariesEnabled` setter (gated).
    pub fn set_is_preserve_boundaries_enabled(&mut self, value: bool) -> Result<(), MeshError> {
        check_feature_edit(&self.timeline, self.index)?;
        self.is_preserve_boundaries_enabled = value;
        Ok(())
    }

    /// `density` (read-only `ModelParameter`, role `Density`): `None` when the target
    /// type is the edge length.
    #[must_use]
    pub fn density(&self) -> Option<&ModelParameter> {
        self.density.as_ref()
    }

    /// `shapePreservation` (read-only `ModelParameter`, role `Shape Preservation`).
    #[must_use]
    pub fn shape_preservation(&self) -> &ModelParameter {
        &self.shape_preservation
    }

    /// `edgeLength` (read-only `ModelParameter`): `None` when the target type is the density.
    #[must_use]
    pub fn edge_length(&self) -> Option<&ModelParameter> {
        self.edge_length.as_ref()
    }
}

/// The `MeshRemeshFeatures` collection (§8.8).
#[derive(Clone, Debug, PartialEq)]
pub struct MeshRemeshFeatures {
    design_mode: DesignMode,
    timeline: Arc<MeshTimeline>,
    entries: Vec<MeshRemeshFeature>,
}

impl MeshRemeshFeatures {
    /// A collection for the given design mode.
    #[must_use]
    pub fn new(design_mode: DesignMode) -> Self {
        Self::with_timeline(design_mode, Arc::new(MeshTimeline::new()))
    }

    /// A collection on a design's timeline: the collections built on one timeline share its
    /// entries and its parameter table.
    #[must_use]
    pub fn with_timeline(design_mode: DesignMode, timeline: Arc<MeshTimeline>) -> Self {
        Self {
            design_mode,
            timeline,
            entries: Vec::new(),
        }
    }

    /// The design mode.
    #[must_use]
    pub fn design_mode(&self) -> DesignMode {
        self.design_mode
    }

    /// Sets the design mode.
    pub fn set_design_mode(&mut self, value: DesignMode) -> &Self {
        self.design_mode = value;
        self
    }

    /// The shared timeline.
    #[must_use]
    pub fn timeline(&self) -> &MeshTimeline {
        &self.timeline
    }

    /// Moves the timeline marker immediately before entry `index`.
    pub fn roll_to(&self, index: usize) {
        self.timeline.roll_to(index);
    }

    /// The feature count.
    #[must_use]
    pub fn count(&self) -> usize {
        self.entries.len()
    }

    /// The feature at `index`, or `None`.
    #[must_use]
    pub fn item(&self, index: usize) -> Option<&MeshRemeshFeature> {
        self.entries.get(index)
    }

    /// The feature at `index` for editing, or `None`. This is the same record
    /// [`item`](Self::item), `item_by_name` and the value `add` returned refer
    /// to, so an edit made through any of them is seen by all.
    pub fn item_mut(&mut self, index: usize) -> Option<&mut MeshRemeshFeature> {
        self.entries.get_mut(index)
    }

    /// The feature with the given timeline name, or `None`.
    #[must_use]
    pub fn item_by_name(&self, name: &str) -> Option<&MeshRemeshFeature> {
        self.entries.iter().find(|feature| {
            self.timeline
                .name(feature.index())
                .as_deref()
                .is_some_and(|n| n == name)
        })
    }

    /// §8.8 `createInput(mesh)`: a null mesh is code 3.
    pub fn create_input(
        &self,
        mesh: Option<MeshBody>,
    ) -> Result<MeshRemeshFeatureInput, MeshError> {
        let mesh = mesh.ok_or_else(|| MeshError::validation("mesh"))?;
        Ok(MeshRemeshFeatureInput::new(mesh))
    }

    /// §8.1 items 3/10 `add`: null input code 3; null in direct modeling.
    pub fn add(
        &mut self,
        input: Option<MeshRemeshFeatureInput>,
    ) -> Result<Option<&mut MeshRemeshFeature>, MeshError> {
        let input = input.ok_or_else(|| MeshError::validation("input"))?;
        if self.design_mode == DesignMode::Direct {
            return Ok(None);
        }
        let parameters = self
            .timeline
            .prepare_parameters(&input.parameter_requests());
        let index = self
            .timeline
            .add_feature(format!("MeshRemesh{}", self.entries.len() + 1), &parameters);
        let parameters: [ModelParameter; 2] = parameters
            .try_into()
            .map_err(|_| MeshError::internal("2 remesh parameters"))?;
        self.entries.push(MeshRemeshFeature::from_input(
            &self.timeline,
            index,
            &input,
            parameters,
        ));
        Ok(self.entries.last_mut())
    }
}

// ---------------------------------------------------------------------------
// §8.11 MeshRemoveFeature / Input / Features (parametric only)
// ---------------------------------------------------------------------------

/// The `MeshRemoveFeatureInput` (§8.11). `createInput` makes **no design-type
/// check**; it allocates the input (allocation failure would be code 2 —
/// unrepresentable here). An empty `inputBodies` is code 3 like every other
/// selection (§8.1 item 9).
#[derive(Clone, Debug, PartialEq)]
pub struct MeshRemoveFeatureInput {
    input_bodies: Vec<MeshBody>,
    target_base_feature: Option<String>,
}

impl MeshRemoveFeatureInput {
    fn new(input_bodies: Vec<MeshBody>) -> Self {
        Self {
            input_bodies,
            target_base_feature: None,
        }
    }

    /// `inputBodies` (rw on the input). An empty array is code 3; a null entry
    /// would also be code 3 (unrepresentable).
    pub fn set_input_bodies(&mut self, value: Vec<MeshBody>) -> Result<(), MeshError> {
        if value.is_empty() {
            return Err(MeshError::validation("inputBodies"));
        }
        self.input_bodies = value;
        Ok(())
    }

    /// `targetBaseFeature` (rw, default null).
    pub fn set_target_base_feature(&mut self, value: Option<impl Into<String>>) -> &Self {
        self.target_base_feature = value.map(Into::into);
        self
    }

    /// The input bodies.
    #[must_use]
    pub fn input_bodies(&self) -> &[MeshBody] {
        &self.input_bodies
    }

    /// The target base feature.
    #[must_use]
    pub fn target_base_feature(&self) -> Option<&str> {
        self.target_base_feature.as_deref()
    }
}

/// The existing `MeshRemoveFeature` (§8.11). `inputBodies` is **read-only**
/// on the feature; the feature has no other members. One feature is produced
/// per input body, in input order — each feature stores the full input
/// list (the per-feature granularity is not settled beyond the order).
#[derive(Clone, Debug, PartialEq)]
pub struct MeshRemoveFeature {
    timeline: Arc<MeshTimeline>,
    index: usize,
    input_bodies: Vec<MeshBody>,
}

impl MeshRemoveFeature {
    fn from_input(
        timeline: &Arc<MeshTimeline>,
        index: usize,
        input: &MeshRemoveFeatureInput,
    ) -> Self {
        Self {
            timeline: Arc::clone(timeline),
            index,
            input_bodies: input.input_bodies.clone(),
        }
    }

    /// The timeline index of this feature.
    #[must_use]
    pub fn index(&self) -> usize {
        self.index
    }

    /// `inputBodies` (**read-only** on the feature, §8.16). No marker check.
    #[must_use]
    pub fn input_bodies(&self) -> &[MeshBody] {
        &self.input_bodies
    }
}

/// The `MeshRemoveFeatures` collection (§8.11): **parametric only** — `add`
/// returns an **array** with one feature per input body, in input order.
/// In a direct-modeling design `add` fails with code 3 and removes nothing.
#[derive(Clone, Debug, PartialEq)]
pub struct MeshRemoveFeatures {
    design_mode: DesignMode,
    timeline: Arc<MeshTimeline>,
    entries: Vec<MeshRemoveFeature>,
}

impl MeshRemoveFeatures {
    /// A collection for the given design mode.
    #[must_use]
    pub fn new(design_mode: DesignMode) -> Self {
        Self::with_timeline(design_mode, Arc::new(MeshTimeline::new()))
    }

    /// A collection on a design's timeline: the collections built on one timeline share its
    /// entries and its parameter table.
    #[must_use]
    pub fn with_timeline(design_mode: DesignMode, timeline: Arc<MeshTimeline>) -> Self {
        Self {
            design_mode,
            timeline,
            entries: Vec::new(),
        }
    }

    /// The design mode.
    #[must_use]
    pub fn design_mode(&self) -> DesignMode {
        self.design_mode
    }

    /// Sets the design mode.
    pub fn set_design_mode(&mut self, value: DesignMode) -> &Self {
        self.design_mode = value;
        self
    }

    /// The shared timeline.
    #[must_use]
    pub fn timeline(&self) -> &MeshTimeline {
        &self.timeline
    }

    /// Moves the timeline marker immediately before entry `index`.
    pub fn roll_to(&self, index: usize) {
        self.timeline.roll_to(index);
    }

    /// The feature count.
    #[must_use]
    pub fn count(&self) -> usize {
        self.entries.len()
    }

    /// The feature at `index`, or `None`.
    #[must_use]
    pub fn item(&self, index: usize) -> Option<&MeshRemoveFeature> {
        self.entries.get(index)
    }

    /// The feature with the given timeline name, or `None`.
    #[must_use]
    pub fn item_by_name(&self, name: &str) -> Option<&MeshRemoveFeature> {
        self.entries.iter().find(|feature| {
            self.timeline
                .name(feature.index())
                .as_deref()
                .is_some_and(|n| n == name)
        })
    }

    /// §8.11 `createInput(inputBodies)`: no design-type check; an empty array
    /// is code 3 (§8.1 item 9 selection rule).
    pub fn create_input(
        &self,
        input_bodies: Vec<MeshBody>,
    ) -> Result<MeshRemoveFeatureInput, MeshError> {
        if input_bodies.is_empty() {
            return Err(MeshError::validation("inputBodies"));
        }
        Ok(MeshRemoveFeatureInput::new(input_bodies))
    }

    /// §8.11 `add`: **parametric only**. A null input is code 3; the parametric
    /// path returns one feature per input body in input order. In a
    /// direct-modeling design the result is UNCERTAIN.md item 20 —
    /// modelled as an empty array.
    pub fn add(
        &mut self,
        input: Option<MeshRemoveFeatureInput>,
    ) -> Result<&[MeshRemoveFeature], MeshError> {
        let input = input.ok_or_else(|| MeshError::validation("input"))?;
        if self.design_mode == DesignMode::Direct {
            // Removal is a timeline feature only: direct modeling refuses it and
            // keeps the bodies.
            return Err(MeshError::validation_message(
                "Mesh remove only available in parametric mode",
            ));
        }
        let base = self.entries.len();
        for i in 0..input.input_bodies.len() {
            let index = self
                .timeline
                .push_feature(format!("MeshRemove{}", base + i + 1));
            self.entries
                .push(MeshRemoveFeature::from_input(&self.timeline, index, &input));
        }
        // The features just added, as stored in the collection.
        Ok(&self.entries[base..])
    }
}

// ---------------------------------------------------------------------------
// §8.9 MeshRepairFeature / Input / Features
// ---------------------------------------------------------------------------

/// The `MeshRepairFeatureInput` (§8.9). The two `ValueInput` properties start
/// **unset**. The settled non-zero default: `meshRepairType` defaults to
/// `StitchAndRemoveMeshRepairType` (=1, §8.1 item 9); `add` uses density 128 and
/// offset 0 cm for the unset values. Ranges: density [8, 256] (Rebuild only),
/// offset — Rebuild + Accurate only; not checked at set time (§8.1 item 9).
#[derive(Clone, Debug, PartialEq)]
pub struct MeshRepairFeatureInput {
    mesh: MeshBody,
    repair_type: MeshRepairTypes,
    rebuild_type: MeshRepairRebuildTypes,
    density: Option<ValueInput>,
    offset: Option<ValueInput>,
    target_base_feature: Option<String>,
}

impl MeshRepairFeatureInput {
    fn new(mesh: MeshBody) -> Self {
        Self {
            mesh,
            // §8.1 item 9: Repair type defaults to 1 (StitchAndRemove).
            repair_type: MeshRepairTypes::StitchAndRemove,
            rebuild_type: MeshRepairRebuildTypes::default(),
            density: None,
            offset: None,
            target_base_feature: None,
        }
    }

    /// `meshRepairType` (rw). Default `StitchAndRemoveMeshRepairType`.
    pub fn set_repair_type(&mut self, value: MeshRepairTypes) -> &Self {
        self.repair_type = value;
        self
    }

    /// `meshRepairRebuildType` (rw). Default `FastMeshRepairRebuildType`;
    /// Rebuild only. All six declared values are accepted (validator settled;
    /// UNCERTAIN.md item 24).
    pub fn set_rebuild_type(&mut self, value: MeshRepairRebuildTypes) -> &Self {
        self.rebuild_type = value;
        self
    }

    /// `density` (rw `ValueInput`, unitless [8, 256]; Rebuild only).
    pub fn set_density(&mut self, value: Option<ValueInput>) -> Result<(), MeshError> {
        self.density = Some(value.ok_or_else(|| MeshError::validation("density"))?);
        Ok(())
    }

    /// `offset` (rw `ValueInput`, cm; Rebuild + Accurate only).
    pub fn set_offset(&mut self, value: Option<ValueInput>) -> Result<(), MeshError> {
        self.offset = Some(value.ok_or_else(|| MeshError::validation("offset"))?);
        Ok(())
    }

    /// `targetBaseFeature` (rw, default null).
    pub fn set_target_base_feature(&mut self, value: Option<impl Into<String>>) -> &Self {
        self.target_base_feature = value.map(Into::into);
        self
    }

    /// The mesh.
    #[must_use]
    pub fn mesh(&self) -> &MeshBody {
        &self.mesh
    }

    /// The repair type.
    #[must_use]
    pub fn repair_type(&self) -> MeshRepairTypes {
        self.repair_type
    }

    /// The rebuild type.
    #[must_use]
    pub fn rebuild_type(&self) -> MeshRepairRebuildTypes {
        self.rebuild_type
    }

    /// `density`: code 2 when unset (§8.1 item 9).
    pub fn density(&self) -> Result<f64, MeshError> {
        self.density
            .map(ValueInput::value)
            .ok_or_else(|| unset_value_input("density"))
    }

    /// `offset`: code 2 when unset.
    pub fn offset(&self) -> Result<f64, MeshError> {
        self.offset
            .map(ValueInput::value)
            .ok_or_else(|| unset_value_input("offset"))
    }

    /// The target base feature.
    #[must_use]
    pub fn target_base_feature(&self) -> Option<&str> {
        self.target_base_feature.as_deref()
    }
}

/// The existing `MeshRepairFeature` (§8.9). rw: `mesh` (getter readable from
/// any marker position), repair type, rebuild type; ro: `density` and `offset` as
/// `ModelParameter`s.
#[derive(Clone, Debug, PartialEq)]
pub struct MeshRepairFeature {
    timeline: Arc<MeshTimeline>,
    index: usize,
    mesh: MeshBody,
    repair_type: MeshRepairTypes,
    rebuild_type: MeshRepairRebuildTypes,
    density: ModelParameter,
    offset: ModelParameter,
}

/// The rebuild density `add` uses when the input left it unset.
const DEFAULT_REPAIR_DENSITY: f64 = 128.0;
/// The rebuild offset `add` uses when the input left it unset, cm.
const DEFAULT_REPAIR_OFFSET: f64 = 0.0;

impl MeshRepairFeatureInput {
    /// The parameters `add` creates: density, then offset.
    fn parameter_requests(&self) -> [ParameterRequest; 2] {
        [
            ParameterRequest::new(
                "Density",
                ParameterUnit::Unitless,
                self.density
                    .map_or(DEFAULT_REPAIR_DENSITY, ValueInput::value),
            ),
            ParameterRequest::new(
                "Offset",
                ParameterUnit::Length,
                self.offset.map_or(DEFAULT_REPAIR_OFFSET, ValueInput::value),
            ),
        ]
    }
}

impl MeshRepairFeature {
    fn from_input(
        timeline: &Arc<MeshTimeline>,
        index: usize,
        input: &MeshRepairFeatureInput,
        parameters: [ModelParameter; 2],
    ) -> Self {
        let [density, offset] = parameters;
        Self {
            timeline: Arc::clone(timeline),
            index,
            mesh: input.mesh.clone(),
            repair_type: input.repair_type,
            rebuild_type: input.rebuild_type,
            density,
            offset,
        }
    }

    /// The timeline index of this feature.
    #[must_use]
    pub fn index(&self) -> usize {
        self.index
    }

    /// `mesh` (rw getter): the stored value, readable from any
    /// marker position and whether or not the feature is suppressed
    /// (§8.1 item 6: getters make no marker check; only the setter is gated).
    #[must_use]
    pub fn mesh(&self) -> &MeshBody {
        &self.mesh
    }

    /// `mesh` setter (gated).
    pub fn set_mesh(&mut self, value: MeshBody) -> Result<(), MeshError> {
        check_feature_edit(&self.timeline, self.index)?;
        self.mesh = value;
        Ok(())
    }

    /// `meshRepairType` (rw getter).
    #[must_use]
    pub fn repair_type(&self) -> MeshRepairTypes {
        self.repair_type
    }

    /// `meshRepairType` setter (gated).
    pub fn set_repair_type(&mut self, value: MeshRepairTypes) -> Result<(), MeshError> {
        check_feature_edit(&self.timeline, self.index)?;
        self.repair_type = value;
        Ok(())
    }

    /// `meshRepairRebuildType` (rw getter).
    #[must_use]
    pub fn rebuild_type(&self) -> MeshRepairRebuildTypes {
        self.rebuild_type
    }

    /// `meshRepairRebuildType` setter (gated).
    pub fn set_rebuild_type(&mut self, value: MeshRepairRebuildTypes) -> Result<(), MeshError> {
        check_feature_edit(&self.timeline, self.index)?;
        self.rebuild_type = value;
        Ok(())
    }

    /// `density` (read-only `ModelParameter`, role `Density`).
    #[must_use]
    pub fn density(&self) -> &ModelParameter {
        &self.density
    }

    /// `offset` (read-only `ModelParameter`, role `Offset`).
    #[must_use]
    pub fn offset(&self) -> &ModelParameter {
        &self.offset
    }
}

/// The `MeshRepairFeatures` collection (§8.9).
#[derive(Clone, Debug, PartialEq)]
pub struct MeshRepairFeatures {
    design_mode: DesignMode,
    timeline: Arc<MeshTimeline>,
    entries: Vec<MeshRepairFeature>,
}

impl MeshRepairFeatures {
    /// A collection for the given design mode.
    #[must_use]
    pub fn new(design_mode: DesignMode) -> Self {
        Self::with_timeline(design_mode, Arc::new(MeshTimeline::new()))
    }

    /// A collection on a design's timeline: the collections built on one timeline share its
    /// entries and its parameter table.
    #[must_use]
    pub fn with_timeline(design_mode: DesignMode, timeline: Arc<MeshTimeline>) -> Self {
        Self {
            design_mode,
            timeline,
            entries: Vec::new(),
        }
    }

    /// The design mode.
    #[must_use]
    pub fn design_mode(&self) -> DesignMode {
        self.design_mode
    }

    /// Sets the design mode.
    pub fn set_design_mode(&mut self, value: DesignMode) -> &Self {
        self.design_mode = value;
        self
    }

    /// The shared timeline.
    #[must_use]
    pub fn timeline(&self) -> &MeshTimeline {
        &self.timeline
    }

    /// Moves the timeline marker immediately before entry `index`.
    pub fn roll_to(&self, index: usize) {
        self.timeline.roll_to(index);
    }

    /// The feature count.
    #[must_use]
    pub fn count(&self) -> usize {
        self.entries.len()
    }

    /// The feature at `index`, or `None`.
    #[must_use]
    pub fn item(&self, index: usize) -> Option<&MeshRepairFeature> {
        self.entries.get(index)
    }

    /// The feature at `index` for editing, or `None`. This is the same record
    /// [`item`](Self::item), `item_by_name` and the value `add` returned refer
    /// to, so an edit made through any of them is seen by all.
    pub fn item_mut(&mut self, index: usize) -> Option<&mut MeshRepairFeature> {
        self.entries.get_mut(index)
    }

    /// The feature with the given timeline name, or `None`.
    #[must_use]
    pub fn item_by_name(&self, name: &str) -> Option<&MeshRepairFeature> {
        self.entries.iter().find(|feature| {
            self.timeline
                .name(feature.index())
                .as_deref()
                .is_some_and(|n| n == name)
        })
    }

    /// §8.9 `createInput(mesh)`: a null mesh is code 3.
    pub fn create_input(
        &self,
        mesh: Option<MeshBody>,
    ) -> Result<MeshRepairFeatureInput, MeshError> {
        let mesh = mesh.ok_or_else(|| MeshError::validation("mesh"))?;
        Ok(MeshRepairFeatureInput::new(mesh))
    }

    /// §8.1 items 3/10 `add`: null input code 3; null in direct modeling.
    pub fn add(
        &mut self,
        input: Option<MeshRepairFeatureInput>,
    ) -> Result<Option<&mut MeshRepairFeature>, MeshError> {
        let input = input.ok_or_else(|| MeshError::validation("input"))?;
        if self.design_mode == DesignMode::Direct {
            return Ok(None);
        }
        let parameters = self
            .timeline
            .prepare_parameters(&input.parameter_requests());
        let index = self
            .timeline
            .add_feature(format!("MeshRepair{}", self.entries.len() + 1), &parameters);
        let parameters: [ModelParameter; 2] = parameters
            .try_into()
            .map_err(|_| MeshError::internal("two repair parameters"))?;
        self.entries.push(MeshRepairFeature::from_input(
            &self.timeline,
            index,
            &input,
            parameters,
        ));
        Ok(self.entries.last_mut())
    }
}

// ---------------------------------------------------------------------------
// §8.10 MeshReverseNormalFeature / Input / Features
// ---------------------------------------------------------------------------

/// The `MeshReverseNormalFeatureInput` (§8.10). `mesh` is either a
/// [`MeshBody`] (flip the whole body) or a [`MeshSelection::FaceGroups`]
/// collection (flip only those groups). No other parameters.
#[derive(Clone, Debug, PartialEq)]
pub struct MeshReverseNormalFeatureInput {
    mesh: MeshSelection,
    target_base_feature: Option<String>,
}

impl MeshReverseNormalFeatureInput {
    fn new(mesh: MeshSelection) -> Self {
        Self {
            mesh,
            target_base_feature: None,
        }
    }

    /// `mesh` (rw): a null selection is code 3; an empty face-group list is
    /// code 3 (§8.1 item 9).
    pub fn set_mesh(&mut self, value: Option<MeshSelection>) -> Result<(), MeshError> {
        self.mesh = value.ok_or_else(|| MeshError::validation("mesh"))?;
        if let Some(groups) = self.mesh.face_groups()
            && groups.is_empty()
        {
            return Err(MeshError::validation("mesh"));
        }
        Ok(())
    }

    /// `targetBaseFeature` (rw, default null).
    pub fn set_target_base_feature(&mut self, value: Option<impl Into<String>>) -> &Self {
        self.target_base_feature = value.map(Into::into);
        self
    }

    /// The mesh selection.
    #[must_use]
    pub fn mesh(&self) -> &MeshSelection {
        &self.mesh
    }

    /// The target base feature.
    #[must_use]
    pub fn target_base_feature(&self) -> Option<&str> {
        self.target_base_feature.as_deref()
    }
}

/// Applies Reverse Normal (§8.10) to a selection: a whole body has every face
/// reversed; a face-group selection has the triangles of the selected groups
/// reversed in their parent body, and every selected group then refers to
/// that reversed body. The winding, the derived normals and the display mesh
/// all change together ([`MeshBody::edit_mesh`]).
fn reverse_selection(selection: &mut MeshSelection) {
    match selection {
        MeshSelection::Body(body) => {
            body.edit_mesh(|mesh| {
                mesh.reverse_all_faces();
            });
        }
        MeshSelection::FaceGroups(groups) => {
            // The temp ids selected on each group's own body, collected before
            // any body changes.
            let ids: Vec<Vec<i32>> = groups
                .iter()
                .map(|group| {
                    groups
                        .iter()
                        .filter(|other| other.parent_body == group.parent_body)
                        .map(|other| other.temp_id)
                        .collect()
                })
                .collect();
            for (group, ids) in groups.iter_mut().zip(ids) {
                group.parent_body.edit_mesh(|mesh| {
                    mesh.reverse_triangles_in_groups(&ids);
                });
            }
        }
    }
}

/// The existing `MeshReverseNormalFeature` (§8.10). `mesh` is rw; its getter
/// is readable from any marker position. No other members.
///
/// The stored `mesh` is the selection as the feature left it: its body (or
/// the parent body of its face groups) already reversed.
#[derive(Clone, Debug, PartialEq)]
pub struct MeshReverseNormalFeature {
    timeline: Arc<MeshTimeline>,
    index: usize,
    mesh: MeshSelection,
}

impl MeshReverseNormalFeature {
    fn from_input(
        timeline: &Arc<MeshTimeline>,
        index: usize,
        input: &MeshReverseNormalFeatureInput,
    ) -> Self {
        let mut mesh = input.mesh.clone();
        reverse_selection(&mut mesh);
        Self {
            timeline: Arc::clone(timeline),
            index,
            mesh,
        }
    }

    /// The timeline index of this feature.
    #[must_use]
    pub fn index(&self) -> usize {
        self.index
    }

    /// `mesh` (rw getter): the stored value, readable from any
    /// marker position and whether or not the feature is suppressed
    /// (§8.1 item 6: getters make no marker check; only the setter is gated).
    #[must_use]
    pub fn mesh(&self) -> &MeshSelection {
        &self.mesh
    }

    /// `mesh` setter (gated); an empty face-group list is code 3. The feature
    /// recomputes on the new selection, so the stored selection is reversed.
    pub fn set_mesh(&mut self, value: MeshSelection) -> Result<(), MeshError> {
        check_feature_edit(&self.timeline, self.index)?;
        if let Some(groups) = value.face_groups()
            && groups.is_empty()
        {
            return Err(MeshError::validation("mesh"));
        }
        let mut value = value;
        reverse_selection(&mut value);
        self.mesh = value;
        Ok(())
    }
}

/// The `MeshReverseNormalFeatures` collection (§8.10).
#[derive(Clone, Debug, PartialEq)]
pub struct MeshReverseNormalFeatures {
    design_mode: DesignMode,
    timeline: Arc<MeshTimeline>,
    entries: Vec<MeshReverseNormalFeature>,
    /// The selections the direct-mode adds reversed, in call order.
    direct_results: Vec<MeshSelection>,
}

impl MeshReverseNormalFeatures {
    /// A collection for the given design mode.
    #[must_use]
    pub fn new(design_mode: DesignMode) -> Self {
        Self::with_timeline(design_mode, Arc::new(MeshTimeline::new()))
    }

    /// A collection on a design's timeline: the collections built on one timeline share its
    /// entries and its parameter table.
    #[must_use]
    pub fn with_timeline(design_mode: DesignMode, timeline: Arc<MeshTimeline>) -> Self {
        Self {
            design_mode,
            timeline,
            entries: Vec::new(),
            direct_results: Vec::new(),
        }
    }

    /// The design mode.
    #[must_use]
    pub fn design_mode(&self) -> DesignMode {
        self.design_mode
    }

    /// Sets the design mode.
    pub fn set_design_mode(&mut self, value: DesignMode) -> &Self {
        self.design_mode = value;
        self
    }

    /// The shared timeline.
    #[must_use]
    pub fn timeline(&self) -> &MeshTimeline {
        &self.timeline
    }

    /// Moves the timeline marker immediately before entry `index`.
    pub fn roll_to(&self, index: usize) {
        self.timeline.roll_to(index);
    }

    /// The feature count.
    #[must_use]
    pub fn count(&self) -> usize {
        self.entries.len()
    }

    /// The feature at `index`, or `None`.
    #[must_use]
    pub fn item(&self, index: usize) -> Option<&MeshReverseNormalFeature> {
        self.entries.get(index)
    }

    /// The feature at `index` for editing, or `None`. This is the same record
    /// [`item`](Self::item), `item_by_name` and the value `add` returned refer
    /// to, so an edit made through any of them is seen by all.
    pub fn item_mut(&mut self, index: usize) -> Option<&mut MeshReverseNormalFeature> {
        self.entries.get_mut(index)
    }

    /// The feature with the given timeline name, or `None`.
    #[must_use]
    pub fn item_by_name(&self, name: &str) -> Option<&MeshReverseNormalFeature> {
        self.entries.iter().find(|feature| {
            self.timeline
                .name(feature.index())
                .as_deref()
                .is_some_and(|n| n == name)
        })
    }

    /// The selections reversed by direct-mode adds, in call order: each one's
    /// body (or the parent body of its face groups) as the operation left it.
    /// `add` returns null in a direct-modeling design, so this is where the
    /// result is read.
    #[must_use]
    pub fn direct_results(&self) -> &[MeshSelection] {
        &self.direct_results
    }

    /// §8.10 `createInput(mesh)`: `mesh` is a body or a face-group
    /// collection; a null selection or an empty face-group list is code 3.
    pub fn create_input(
        &self,
        mesh: Option<MeshSelection>,
    ) -> Result<MeshReverseNormalFeatureInput, MeshError> {
        let mesh = mesh.ok_or_else(|| MeshError::validation("mesh"))?;
        if let Some(groups) = mesh.face_groups()
            && groups.is_empty()
        {
            return Err(MeshError::validation("mesh"));
        }
        Ok(MeshReverseNormalFeatureInput::new(mesh))
    }

    /// §8.1 items 3/10 `add`: null input code 3; null in direct modeling.
    pub fn add(
        &mut self,
        input: Option<MeshReverseNormalFeatureInput>,
    ) -> Result<Option<&mut MeshReverseNormalFeature>, MeshError> {
        let input = input.ok_or_else(|| MeshError::validation("input"))?;
        if self.design_mode == DesignMode::Direct {
            // The operation is applied to the selection's body even though
            // nothing is returned (§8.1 item 3).
            let mut selection = input.mesh;
            reverse_selection(&mut selection);
            self.direct_results.push(selection);
            return Ok(None);
        }
        let index = self
            .timeline
            .push_feature(format!("MeshReverseNormal{}", self.entries.len() + 1));
        self.entries.push(MeshReverseNormalFeature::from_input(
            &self.timeline,
            index,
            &input,
        ));
        Ok(self.entries.last_mut())
    }
}

// ---------------------------------------------------------------------------
// §8.12 MeshSeparateFeature / Input / Features
// ---------------------------------------------------------------------------

/// The `MeshSeparateFeatureInput` (§8.12). `mesh` is a [`MeshBody`] or a
/// [`MeshSelection::FaceGroups`] collection. Defaults: `ShellMeshSeparateType`,
/// both bools false.
#[derive(Clone, Debug, PartialEq)]
pub struct MeshSeparateFeatureInput {
    mesh: MeshSelection,
    separate_type: MeshSeparateTypes,
    is_keep_body: bool,
    is_multiple_bodies: bool,
    target_base_feature: Option<String>,
}

impl MeshSeparateFeatureInput {
    fn new(mesh: MeshSelection) -> Self {
        Self {
            mesh,
            separate_type: MeshSeparateTypes::default(),
            is_keep_body: false,
            is_multiple_bodies: false,
            target_base_feature: None,
        }
    }

    /// `meshSeparateType` (rw). Default `ShellMeshSeparateType`; applies only
    /// when the input is a body.
    pub fn set_separate_type(&mut self, value: MeshSeparateTypes) -> &Self {
        self.separate_type = value;
        self
    }

    /// `isKeepBody` (rw). Default false; keeps a copy of the original.
    pub fn set_is_keep_body(&mut self, value: bool) -> &Self {
        self.is_keep_body = value;
        self
    }

    /// `isMultipleBodies` (rw). Default false; applies only to face-group
    /// input: each group becomes its own body instead of all selected groups
    /// becoming one body.
    pub fn set_is_multiple_bodies(&mut self, value: bool) -> &Self {
        self.is_multiple_bodies = value;
        self
    }

    /// `targetBaseFeature` (rw, default null).
    pub fn set_target_base_feature(&mut self, value: Option<impl Into<String>>) -> &Self {
        self.target_base_feature = value.map(Into::into);
        self
    }

    /// The mesh selection.
    #[must_use]
    pub fn mesh(&self) -> &MeshSelection {
        &self.mesh
    }

    /// The separate type.
    #[must_use]
    pub fn separate_type(&self) -> MeshSeparateTypes {
        self.separate_type
    }

    /// The keep-body flag.
    #[must_use]
    pub fn is_keep_body(&self) -> bool {
        self.is_keep_body
    }

    /// The multiple-bodies flag.
    #[must_use]
    pub fn is_multiple_bodies(&self) -> bool {
        self.is_multiple_bodies
    }

    /// The target base feature.
    #[must_use]
    pub fn target_base_feature(&self) -> Option<&str> {
        self.target_base_feature.as_deref()
    }
}

/// The existing `MeshSeparateFeature` (§8.12). rw: `mesh` (getter readable from
/// any marker position), separate type, `isKeepBody`, `isMultipleBodies`.
#[derive(Clone, Debug, PartialEq)]
pub struct MeshSeparateFeature {
    timeline: Arc<MeshTimeline>,
    index: usize,
    mesh: MeshSelection,
    separate_type: MeshSeparateTypes,
    is_keep_body: bool,
    is_multiple_bodies: bool,
}

impl MeshSeparateFeature {
    fn from_input(
        timeline: &Arc<MeshTimeline>,
        index: usize,
        input: &MeshSeparateFeatureInput,
    ) -> Self {
        Self {
            timeline: Arc::clone(timeline),
            index,
            mesh: input.mesh.clone(),
            separate_type: input.separate_type,
            is_keep_body: input.is_keep_body,
            is_multiple_bodies: input.is_multiple_bodies,
        }
    }

    /// The timeline index of this feature.
    #[must_use]
    pub fn index(&self) -> usize {
        self.index
    }

    /// `mesh` (rw getter): the stored value, readable from any
    /// marker position and whether or not the feature is suppressed
    /// (§8.1 item 6: getters make no marker check; only the setter is gated).
    #[must_use]
    pub fn mesh(&self) -> &MeshSelection {
        &self.mesh
    }

    /// `mesh` setter (gated); an empty face-group list is code 3.
    pub fn set_mesh(&mut self, value: MeshSelection) -> Result<(), MeshError> {
        check_feature_edit(&self.timeline, self.index)?;
        if let Some(groups) = value.face_groups()
            && groups.is_empty()
        {
            return Err(MeshError::validation("mesh"));
        }
        self.mesh = value;
        Ok(())
    }

    /// `meshSeparateType` (rw getter).
    #[must_use]
    pub fn separate_type(&self) -> MeshSeparateTypes {
        self.separate_type
    }

    /// `meshSeparateType` setter (gated).
    pub fn set_separate_type(&mut self, value: MeshSeparateTypes) -> Result<(), MeshError> {
        check_feature_edit(&self.timeline, self.index)?;
        self.separate_type = value;
        Ok(())
    }

    /// `isKeepBody` (rw getter).
    #[must_use]
    pub fn is_keep_body(&self) -> bool {
        self.is_keep_body
    }

    /// `isKeepBody` setter (gated).
    pub fn set_is_keep_body(&mut self, value: bool) -> Result<(), MeshError> {
        check_feature_edit(&self.timeline, self.index)?;
        self.is_keep_body = value;
        Ok(())
    }

    /// `isMultipleBodies` (rw getter).
    #[must_use]
    pub fn is_multiple_bodies(&self) -> bool {
        self.is_multiple_bodies
    }

    /// `isMultipleBodies` setter (gated).
    pub fn set_is_multiple_bodies(&mut self, value: bool) -> Result<(), MeshError> {
        check_feature_edit(&self.timeline, self.index)?;
        self.is_multiple_bodies = value;
        Ok(())
    }
}

/// The `MeshSeparateFeatures` collection (§8.12).
#[derive(Clone, Debug, PartialEq)]
pub struct MeshSeparateFeatures {
    design_mode: DesignMode,
    timeline: Arc<MeshTimeline>,
    entries: Vec<MeshSeparateFeature>,
}

impl MeshSeparateFeatures {
    /// A collection for the given design mode.
    #[must_use]
    pub fn new(design_mode: DesignMode) -> Self {
        Self::with_timeline(design_mode, Arc::new(MeshTimeline::new()))
    }

    /// A collection on a design's timeline: the collections built on one timeline share its
    /// entries and its parameter table.
    #[must_use]
    pub fn with_timeline(design_mode: DesignMode, timeline: Arc<MeshTimeline>) -> Self {
        Self {
            design_mode,
            timeline,
            entries: Vec::new(),
        }
    }

    /// The design mode.
    #[must_use]
    pub fn design_mode(&self) -> DesignMode {
        self.design_mode
    }

    /// Sets the design mode.
    pub fn set_design_mode(&mut self, value: DesignMode) -> &Self {
        self.design_mode = value;
        self
    }

    /// The shared timeline.
    #[must_use]
    pub fn timeline(&self) -> &MeshTimeline {
        &self.timeline
    }

    /// Moves the timeline marker immediately before entry `index`.
    pub fn roll_to(&self, index: usize) {
        self.timeline.roll_to(index);
    }

    /// The feature count.
    #[must_use]
    pub fn count(&self) -> usize {
        self.entries.len()
    }

    /// The feature at `index`, or `None`.
    #[must_use]
    pub fn item(&self, index: usize) -> Option<&MeshSeparateFeature> {
        self.entries.get(index)
    }

    /// The feature at `index` for editing, or `None`. This is the same record
    /// [`item`](Self::item), `item_by_name` and the value `add` returned refer
    /// to, so an edit made through any of them is seen by all.
    pub fn item_mut(&mut self, index: usize) -> Option<&mut MeshSeparateFeature> {
        self.entries.get_mut(index)
    }

    /// The feature with the given timeline name, or `None`.
    #[must_use]
    pub fn item_by_name(&self, name: &str) -> Option<&MeshSeparateFeature> {
        self.entries.iter().find(|feature| {
            self.timeline
                .name(feature.index())
                .as_deref()
                .is_some_and(|n| n == name)
        })
    }

    /// §8.12 `createInput(mesh)`: a body or a face-group collection; a null
    /// selection or an empty face-group list is code 3.
    pub fn create_input(
        &self,
        mesh: Option<MeshSelection>,
    ) -> Result<MeshSeparateFeatureInput, MeshError> {
        let mesh = mesh.ok_or_else(|| MeshError::validation("mesh"))?;
        if let Some(groups) = mesh.face_groups()
            && groups.is_empty()
        {
            return Err(MeshError::validation("mesh"));
        }
        Ok(MeshSeparateFeatureInput::new(mesh))
    }

    /// §8.1 items 3/10 `add`: null input code 3; null in direct modeling.
    pub fn add(
        &mut self,
        input: Option<MeshSeparateFeatureInput>,
    ) -> Result<Option<&mut MeshSeparateFeature>, MeshError> {
        let input = input.ok_or_else(|| MeshError::validation("input"))?;
        if self.design_mode == DesignMode::Direct {
            return Ok(None);
        }
        let index = self
            .timeline
            .push_feature(format!("MeshSeparate{}", self.entries.len() + 1));
        self.entries.push(MeshSeparateFeature::from_input(
            &self.timeline,
            index,
            &input,
        ));
        Ok(self.entries.last_mut())
    }
}

// ---------------------------------------------------------------------------
// §8.13 MeshShellFeature / Input / Features
// ---------------------------------------------------------------------------

/// The `MeshShellFeatureInput` (§8.13). `thickness` (cm) starts **unset**: its getter
/// fails until set, and `add` uses 0.2 cm then. The setter makes no range check; `add`
/// fails (code 3) when the written thickness is below 1e-6 cm (negative values included).
#[derive(Clone, Debug, PartialEq)]
pub struct MeshShellFeatureInput {
    mesh: MeshBody,
    thickness: Option<ValueInput>,
    target_base_feature: Option<String>,
}

impl MeshShellFeatureInput {
    fn new(mesh: MeshBody) -> Self {
        Self {
            mesh,
            thickness: None,
            target_base_feature: None,
        }
    }

    /// `thickness` (rw `ValueInput`). Null is code 3; no range check at set
    /// time (§8.1 item 9).
    pub fn set_thickness(&mut self, value: Option<ValueInput>) -> Result<(), MeshError> {
        self.thickness = Some(value.ok_or_else(|| MeshError::validation("thickness"))?);
        Ok(())
    }

    /// `targetBaseFeature` (rw, default null).
    pub fn set_target_base_feature(&mut self, value: Option<impl Into<String>>) -> &Self {
        self.target_base_feature = value.map(Into::into);
        self
    }

    /// The mesh.
    #[must_use]
    pub fn mesh(&self) -> &MeshBody {
        &self.mesh
    }

    /// `thickness`: code 2 when unset (§8.1 item 9).
    pub fn thickness(&self) -> Result<f64, MeshError> {
        self.thickness
            .map(ValueInput::value)
            .ok_or_else(|| unset_value_input("thickness"))
    }

    /// The target base feature.
    #[must_use]
    pub fn target_base_feature(&self) -> Option<&str> {
        self.target_base_feature.as_deref()
    }
}

/// The existing `MeshShellFeature` (§8.13). rw: `mesh` (getter readable from
/// any marker position); ro: `thickness` as a `ModelParameter`.
#[derive(Clone, Debug, PartialEq)]
pub struct MeshShellFeature {
    timeline: Arc<MeshTimeline>,
    index: usize,
    mesh: MeshBody,
    thickness: ModelParameter,
}

/// The thickness `add` uses when the input left it unset, cm.
const DEFAULT_SHELL_THICKNESS: f64 = 0.2;

impl MeshShellFeatureInput {
    /// The parameter `add` creates: the thickness.
    fn parameter_requests(&self) -> [ParameterRequest; 1] {
        [ParameterRequest::new(
            "Thickness",
            ParameterUnit::Length,
            self.thickness
                .map_or(DEFAULT_SHELL_THICKNESS, ValueInput::value),
        )]
    }
}

impl MeshShellFeature {
    fn from_input(
        timeline: &Arc<MeshTimeline>,
        index: usize,
        input: &MeshShellFeatureInput,
        thickness: ModelParameter,
    ) -> Self {
        Self {
            timeline: Arc::clone(timeline),
            index,
            mesh: input.mesh.clone(),
            thickness,
        }
    }

    /// The timeline index of this feature.
    #[must_use]
    pub fn index(&self) -> usize {
        self.index
    }

    /// `mesh` (rw getter): the stored value, readable from any
    /// marker position and whether or not the feature is suppressed
    /// (§8.1 item 6: getters make no marker check; only the setter is gated).
    #[must_use]
    pub fn mesh(&self) -> &MeshBody {
        &self.mesh
    }

    /// `mesh` setter (gated).
    pub fn set_mesh(&mut self, value: MeshBody) -> Result<(), MeshError> {
        check_feature_edit(&self.timeline, self.index)?;
        self.mesh = value;
        Ok(())
    }

    /// `thickness` (read-only `ModelParameter`, role `Thickness`).
    #[must_use]
    pub fn thickness(&self) -> &ModelParameter {
        &self.thickness
    }
}

/// The `MeshShellFeatures` collection (§8.13).
#[derive(Clone, Debug, PartialEq)]
pub struct MeshShellFeatures {
    design_mode: DesignMode,
    timeline: Arc<MeshTimeline>,
    entries: Vec<MeshShellFeature>,
}

impl MeshShellFeatures {
    /// A collection for the given design mode.
    #[must_use]
    pub fn new(design_mode: DesignMode) -> Self {
        Self::with_timeline(design_mode, Arc::new(MeshTimeline::new()))
    }

    /// A collection on a design's timeline: the collections built on one timeline share its
    /// entries and its parameter table.
    #[must_use]
    pub fn with_timeline(design_mode: DesignMode, timeline: Arc<MeshTimeline>) -> Self {
        Self {
            design_mode,
            timeline,
            entries: Vec::new(),
        }
    }

    /// The design mode.
    #[must_use]
    pub fn design_mode(&self) -> DesignMode {
        self.design_mode
    }

    /// Sets the design mode.
    pub fn set_design_mode(&mut self, value: DesignMode) -> &Self {
        self.design_mode = value;
        self
    }

    /// The shared timeline.
    #[must_use]
    pub fn timeline(&self) -> &MeshTimeline {
        &self.timeline
    }

    /// Moves the timeline marker immediately before entry `index`.
    pub fn roll_to(&self, index: usize) {
        self.timeline.roll_to(index);
    }

    /// The feature count.
    #[must_use]
    pub fn count(&self) -> usize {
        self.entries.len()
    }

    /// The feature at `index`, or `None`.
    #[must_use]
    pub fn item(&self, index: usize) -> Option<&MeshShellFeature> {
        self.entries.get(index)
    }

    /// The feature at `index` for editing, or `None`. This is the same record
    /// [`item`](Self::item), `item_by_name` and the value `add` returned refer
    /// to, so an edit made through any of them is seen by all.
    pub fn item_mut(&mut self, index: usize) -> Option<&mut MeshShellFeature> {
        self.entries.get_mut(index)
    }

    /// The feature with the given timeline name, or `None`.
    #[must_use]
    pub fn item_by_name(&self, name: &str) -> Option<&MeshShellFeature> {
        self.entries.iter().find(|feature| {
            self.timeline
                .name(feature.index())
                .as_deref()
                .is_some_and(|n| n == name)
        })
    }

    /// §8.13 `createInput(mesh)`: a null mesh is code 3.
    pub fn create_input(&self, mesh: Option<MeshBody>) -> Result<MeshShellFeatureInput, MeshError> {
        let mesh = mesh.ok_or_else(|| MeshError::validation("mesh"))?;
        Ok(MeshShellFeatureInput::new(mesh))
    }

    /// §8.1 items 3/10 `add`: null input code 3; null in direct modeling.
    pub fn add(
        &mut self,
        input: Option<MeshShellFeatureInput>,
    ) -> Result<Option<&mut MeshShellFeature>, MeshError> {
        let input = input.ok_or_else(|| MeshError::validation("input"))?;
        let name = format!("MeshShell{}", self.entries.len() + 1);
        let [thickness] = self
            .timeline
            .prepare_parameters(&input.parameter_requests())
            .try_into()
            .map_err(|_| MeshError::internal("one shell parameter"))?;
        // The limit is 1e-6 held in single precision.
        if thickness.value() < f64::from(1e-6_f32) {
            return Err(compute_failed(&name, ComputeFailure::ShellThickness));
        }
        if self.design_mode == DesignMode::Direct {
            return Ok(None);
        }
        let index = self
            .timeline
            .add_feature(name, std::slice::from_ref(&thickness));
        self.entries.push(MeshShellFeature::from_input(
            &self.timeline,
            index,
            &input,
            thickness,
        ));
        Ok(self.entries.last_mut())
    }
}

// ---------------------------------------------------------------------------
// §8.14 MeshSmoothFeature / Input / Features
// ---------------------------------------------------------------------------

/// The `MeshSmoothFeatureInput` (§8.14). `smoothness` (unitless, higher values smooth
/// more) starts **unset**: its getter fails until set, and `add` uses 0.02 then.
#[derive(Clone, Debug, PartialEq)]
pub struct MeshSmoothFeatureInput {
    mesh: MeshBody,
    smoothness: Option<ValueInput>,
    target_base_feature: Option<String>,
}

impl MeshSmoothFeatureInput {
    fn new(mesh: MeshBody) -> Self {
        Self {
            mesh,
            smoothness: None,
            target_base_feature: None,
        }
    }

    /// `smoothness` (rw `ValueInput`). Null is code 3; no range check at set
    /// time (§8.1 item 9).
    pub fn set_smoothness(&mut self, value: Option<ValueInput>) -> Result<(), MeshError> {
        self.smoothness = Some(value.ok_or_else(|| MeshError::validation("smoothness"))?);
        Ok(())
    }

    /// `targetBaseFeature` (rw, default null).
    pub fn set_target_base_feature(&mut self, value: Option<impl Into<String>>) -> &Self {
        self.target_base_feature = value.map(Into::into);
        self
    }

    /// The mesh.
    #[must_use]
    pub fn mesh(&self) -> &MeshBody {
        &self.mesh
    }

    /// `smoothness`: code 2 when unset (§8.1 item 9).
    pub fn smoothness(&self) -> Result<f64, MeshError> {
        self.smoothness
            .map(ValueInput::value)
            .ok_or_else(|| unset_value_input("smoothness"))
    }

    /// The target base feature.
    #[must_use]
    pub fn target_base_feature(&self) -> Option<&str> {
        self.target_base_feature.as_deref()
    }
}

/// The existing `MeshSmoothFeature` (§8.14). rw: `mesh` (getter readable from
/// any marker position); ro: `smoothness` as a `ModelParameter`.
#[derive(Clone, Debug, PartialEq)]
pub struct MeshSmoothFeature {
    timeline: Arc<MeshTimeline>,
    index: usize,
    mesh: MeshBody,
    smoothness: ModelParameter,
}

/// The smoothness `add` uses when the input left it unset.
const DEFAULT_SMOOTHNESS: f64 = 0.02;

impl MeshSmoothFeatureInput {
    /// The parameter `add` creates: the smoothness.
    fn parameter_requests(&self) -> [ParameterRequest; 1] {
        [ParameterRequest::new(
            "Smoothness",
            ParameterUnit::Unitless,
            self.smoothness
                .map_or(DEFAULT_SMOOTHNESS, ValueInput::value),
        )]
    }
}

impl MeshSmoothFeature {
    fn from_input(
        timeline: &Arc<MeshTimeline>,
        index: usize,
        input: &MeshSmoothFeatureInput,
        smoothness: ModelParameter,
    ) -> Self {
        Self {
            timeline: Arc::clone(timeline),
            index,
            mesh: input.mesh.clone(),
            smoothness,
        }
    }

    /// The timeline index of this feature.
    #[must_use]
    pub fn index(&self) -> usize {
        self.index
    }

    /// `mesh` (rw getter): the stored value, readable from any
    /// marker position and whether or not the feature is suppressed
    /// (§8.1 item 6: getters make no marker check; only the setter is gated).
    #[must_use]
    pub fn mesh(&self) -> &MeshBody {
        &self.mesh
    }

    /// `mesh` setter (gated).
    pub fn set_mesh(&mut self, value: MeshBody) -> Result<(), MeshError> {
        check_feature_edit(&self.timeline, self.index)?;
        self.mesh = value;
        Ok(())
    }

    /// `smoothness` (read-only `ModelParameter`).
    #[must_use]
    pub fn smoothness(&self) -> &ModelParameter {
        &self.smoothness
    }
}

/// The `MeshSmoothFeatures` collection (§8.14).
#[derive(Clone, Debug, PartialEq)]
pub struct MeshSmoothFeatures {
    design_mode: DesignMode,
    timeline: Arc<MeshTimeline>,
    entries: Vec<MeshSmoothFeature>,
}

impl MeshSmoothFeatures {
    /// A collection for the given design mode.
    #[must_use]
    pub fn new(design_mode: DesignMode) -> Self {
        Self::with_timeline(design_mode, Arc::new(MeshTimeline::new()))
    }

    /// A collection on a design's timeline: the collections built on one timeline share its
    /// entries and its parameter table.
    #[must_use]
    pub fn with_timeline(design_mode: DesignMode, timeline: Arc<MeshTimeline>) -> Self {
        Self {
            design_mode,
            timeline,
            entries: Vec::new(),
        }
    }

    /// The design mode.
    #[must_use]
    pub fn design_mode(&self) -> DesignMode {
        self.design_mode
    }

    /// Sets the design mode.
    pub fn set_design_mode(&mut self, value: DesignMode) -> &Self {
        self.design_mode = value;
        self
    }

    /// The shared timeline.
    #[must_use]
    pub fn timeline(&self) -> &MeshTimeline {
        &self.timeline
    }

    /// Moves the timeline marker immediately before entry `index`.
    pub fn roll_to(&self, index: usize) {
        self.timeline.roll_to(index);
    }

    /// The feature count.
    #[must_use]
    pub fn count(&self) -> usize {
        self.entries.len()
    }

    /// The feature at `index`, or `None`.
    #[must_use]
    pub fn item(&self, index: usize) -> Option<&MeshSmoothFeature> {
        self.entries.get(index)
    }

    /// The feature at `index` for editing, or `None`. This is the same record
    /// [`item`](Self::item), `item_by_name` and the value `add` returned refer
    /// to, so an edit made through any of them is seen by all.
    pub fn item_mut(&mut self, index: usize) -> Option<&mut MeshSmoothFeature> {
        self.entries.get_mut(index)
    }

    /// The feature with the given timeline name, or `None`.
    #[must_use]
    pub fn item_by_name(&self, name: &str) -> Option<&MeshSmoothFeature> {
        self.entries.iter().find(|feature| {
            self.timeline
                .name(feature.index())
                .as_deref()
                .is_some_and(|n| n == name)
        })
    }

    /// §8.14 `createInput(mesh)`: a null mesh is code 3.
    pub fn create_input(
        &self,
        mesh: Option<MeshBody>,
    ) -> Result<MeshSmoothFeatureInput, MeshError> {
        let mesh = mesh.ok_or_else(|| MeshError::validation("mesh"))?;
        Ok(MeshSmoothFeatureInput::new(mesh))
    }

    /// §8.1 items 3/10 `add`: null input code 3; null in direct modeling.
    pub fn add(
        &mut self,
        input: Option<MeshSmoothFeatureInput>,
    ) -> Result<Option<&mut MeshSmoothFeature>, MeshError> {
        let input = input.ok_or_else(|| MeshError::validation("input"))?;
        if self.design_mode == DesignMode::Direct {
            return Ok(None);
        }
        let [smoothness] = self
            .timeline
            .prepare_parameters(&input.parameter_requests())
            .try_into()
            .map_err(|_| MeshError::internal("one smooth parameter"))?;
        let index = self.timeline.add_feature(
            format!("MeshSmooth{}", self.entries.len() + 1),
            std::slice::from_ref(&smoothness),
        );
        self.entries.push(MeshSmoothFeature::from_input(
            &self.timeline,
            index,
            &input,
            smoothness,
        ));
        Ok(self.entries.last_mut())
    }
}

// ---------------------------------------------------------------------------
// §8.15 TessellateFeature / Input / Features
// ---------------------------------------------------------------------------

/// The `TessellateFeatureInput` (§8.15): converts B-Rep bodies into mesh
/// bodies. The settled non-zero default: `tessellateRefinementType` defaults
/// to `MediumTessellateRefinementType` (=1, constructor settled); the
/// setter accepts 0..=3, otherwise code 3. `createQuads` defaults false.
///
/// The four Custom `ValueInput` setters reject only null; all four start **unset** and
/// their getters fail with code 2 (§8.1 item 9). `add` always creates four parameters:
/// `Surface Deviation`, `Normal Deviation`, `Maximum Edge Length` and `Aspect Ratio`.
/// A preset writes its own values (High 0.0001 cm and 10, Medium 0.0004 cm and 15,
/// Low 0.0009 cm and 30; the maximum edge length is the diagonal of the bodies' box,
/// the aspect ratio 21.5); the feature then reads as Custom. `add` fails (code 3) when
/// the written normal deviation is outside [1.0001, 41.0001] or the aspect ratio outside
/// [1.0001, 21.5001].
#[derive(Clone, Debug, PartialEq)]
pub struct TessellateFeatureInput {
    input_bodies: Vec<BRepBody>,
    refinement_type: TessellateRefinementTypes,
    surface_deviation: Option<ValueInput>,
    normal_deviation: Option<ValueInput>,
    maximum_edge_length: Option<ValueInput>,
    aspect_ratio: Option<ValueInput>,
    create_quads: bool,
    target_base_feature: Option<String>,
}

impl TessellateFeatureInput {
    fn new(input_bodies: Vec<BRepBody>) -> Self {
        Self {
            input_bodies,
            // §8.1 item 9: Tessellate refinement defaults to Medium (=1).
            refinement_type: TessellateRefinementTypes::Medium,
            surface_deviation: None,
            normal_deviation: None,
            maximum_edge_length: None,
            aspect_ratio: None,
            create_quads: false,
            target_base_feature: None,
        }
    }

    /// `inputBodies` (rw on the input). An empty array is code 3; a null entry
    /// would also be code 3 (unrepresentable).
    pub fn set_input_bodies(&mut self, value: Vec<BRepBody>) -> Result<(), MeshError> {
        if value.is_empty() {
            return Err(MeshError::validation("inputBodies"));
        }
        self.input_bodies = value;
        Ok(())
    }

    /// `tessellateRefinementType` (rw). Setter accepts 0..=3; the
    /// raw boundary is [`TessellateRefinementTypes::from_raw`].
    pub fn set_refinement_type(&mut self, value: TessellateRefinementTypes) -> &Self {
        self.refinement_type = value;
        self
    }

    /// `surfaceDeviation` (rw `ValueInput`, cm; Custom only — maximum distance
    /// between mesh and surface). Null is code 3.
    pub fn set_surface_deviation(&mut self, value: Option<ValueInput>) -> Result<(), MeshError> {
        self.surface_deviation =
            Some(value.ok_or_else(|| MeshError::validation("surfaceDeviation"))?);
        Ok(())
    }

    /// `normalDeviation` (rw `ValueInput`, rad; Custom only — maximum angle
    /// between facet normals).
    pub fn set_normal_deviation(&mut self, value: Option<ValueInput>) -> Result<(), MeshError> {
        self.normal_deviation =
            Some(value.ok_or_else(|| MeshError::validation("normalDeviation"))?);
        Ok(())
    }

    /// `maximumEdgeLength` (rw `ValueInput`, cm; Custom only).
    pub fn set_maximum_edge_length(&mut self, value: Option<ValueInput>) -> Result<(), MeshError> {
        self.maximum_edge_length =
            Some(value.ok_or_else(|| MeshError::validation("maximumEdgeLength"))?);
        Ok(())
    }

    /// `aspectRatio` (rw `ValueInput`, unitless; Custom only — height-to-width
    /// ratio limit).
    pub fn set_aspect_ratio(&mut self, value: Option<ValueInput>) -> Result<(), MeshError> {
        self.aspect_ratio = Some(value.ok_or_else(|| MeshError::validation("aspectRatio"))?);
        Ok(())
    }

    /// `createQuads` (rw). Default false; when true the output mesh may contain
    /// four-sided faces wherever the tessellator can pair triangles, when
    /// false it is all triangles.
    pub fn set_create_quads(&mut self, value: bool) -> &Self {
        self.create_quads = value;
        self
    }

    /// `targetBaseFeature` (rw, default null).
    pub fn set_target_base_feature(&mut self, value: Option<impl Into<String>>) -> &Self {
        self.target_base_feature = value.map(Into::into);
        self
    }

    /// The input bodies.
    #[must_use]
    pub fn input_bodies(&self) -> &[BRepBody] {
        &self.input_bodies
    }

    /// The refinement type.
    #[must_use]
    pub fn refinement_type(&self) -> TessellateRefinementTypes {
        self.refinement_type
    }

    /// `surfaceDeviation`: code 2 when unset (§8.1 item 9).
    pub fn surface_deviation(&self) -> Result<f64, MeshError> {
        self.surface_deviation
            .map(ValueInput::value)
            .ok_or_else(|| unset_value_input("surfaceDeviation"))
    }

    /// `normalDeviation`: code 2 when unset.
    pub fn normal_deviation(&self) -> Result<f64, MeshError> {
        self.normal_deviation
            .map(ValueInput::value)
            .ok_or_else(|| unset_value_input("normalDeviation"))
    }

    /// `maximumEdgeLength`: code 2 when unset.
    pub fn maximum_edge_length(&self) -> Result<f64, MeshError> {
        self.maximum_edge_length
            .map(ValueInput::value)
            .ok_or_else(|| unset_value_input("maximumEdgeLength"))
    }

    /// `aspectRatio`: code 2 when unset.
    pub fn aspect_ratio(&self) -> Result<f64, MeshError> {
        self.aspect_ratio
            .map(ValueInput::value)
            .ok_or_else(|| unset_value_input("aspectRatio"))
    }

    /// The create-quads flag.
    #[must_use]
    pub fn create_quads(&self) -> bool {
        self.create_quads
    }

    /// The target base feature.
    #[must_use]
    pub fn target_base_feature(&self) -> Option<&str> {
        self.target_base_feature.as_deref()
    }
}

/// The existing `TessellateFeature` (§8.15). rw: `inputBodies` (getter readable from
/// any marker position), refinement type (Custom once added), `createQuads`; ro: the four
/// quantities as `ModelParameter`s.
#[derive(Clone, Debug, PartialEq)]
pub struct TessellateFeature {
    timeline: Arc<MeshTimeline>,
    index: usize,
    input_bodies: Vec<BRepBody>,
    refinement_type: TessellateRefinementTypes,
    surface_deviation: ModelParameter,
    normal_deviation: ModelParameter,
    maximum_edge_length: ModelParameter,
    aspect_ratio: ModelParameter,
    create_quads: bool,
}

/// The aspect ratio a preset writes.
const PRESET_ASPECT_RATIO: f64 = 21.5;
/// The normal deviation range of a tessellation, held in single precision.
const NORMAL_DEVIATION_RANGE: (f64, f64) = (1.000_090_016_593_933, 41.000_109_182_128_91);
/// The aspect ratio range of a tessellation, held in single precision.
const ASPECT_RATIO_RANGE: (f64, f64) = (1.000_090_016_593_933, 21.500_109_182_128_906);

impl TessellateFeatureInput {
    /// The surface deviation (cm) and normal deviation a preset writes; `None` for Custom.
    fn preset(&self) -> Option<(f64, f64)> {
        match self.refinement_type {
            TessellateRefinementTypes::High => Some((0.0001, 10.0)),
            TessellateRefinementTypes::Medium => Some((0.0004, 15.0)),
            TessellateRefinementTypes::Low => Some((0.0009, 30.0)),
            TessellateRefinementTypes::Custom => None,
        }
    }

    /// The diagonal of the box around every input body, cm (0 when there is none).
    fn bodies_diagonal(&self) -> f64 {
        let mut extent = cw_math::BoundingBox3::EMPTY;
        for body in &self.input_bodies {
            let b = body.bounding_box();
            if !b.is_empty() {
                extent.combine(&b);
            }
        }
        if extent.is_empty() {
            0.0
        } else {
            extent.size().length()
        }
    }

    /// The parameters `add` creates: surface deviation, normal deviation, maximum edge
    /// length and aspect ratio.
    fn parameter_requests(&self) -> [ParameterRequest; 4] {
        let (surface, normal, edge, aspect) = match self.preset() {
            Some((surface, normal)) => {
                (surface, normal, self.bodies_diagonal(), PRESET_ASPECT_RATIO)
            }
            None => (
                self.surface_deviation.map_or(0.0, ValueInput::value),
                self.normal_deviation.map_or(0.0, ValueInput::value),
                self.maximum_edge_length.map_or(0.0, ValueInput::value),
                self.aspect_ratio.map_or(0.0, ValueInput::value),
            ),
        };
        [
            ParameterRequest::new("Surface Deviation", ParameterUnit::Length, surface),
            ParameterRequest::new("Normal Deviation", ParameterUnit::Unitless, normal),
            ParameterRequest::new("Maximum Edge Length", ParameterUnit::Length, edge),
            ParameterRequest::new("Aspect Ratio", ParameterUnit::Unitless, aspect),
        ]
    }
}

/// The tessellation range checks on the written parameter values, in the order they run.
fn check_tessellate_parameters(parameters: &[ModelParameter]) -> Option<ComputeFailure> {
    let normal = prepared(parameters, 1);
    let aspect = prepared(parameters, 3);
    if normal > NORMAL_DEVIATION_RANGE.1 || normal < NORMAL_DEVIATION_RANGE.0 {
        return Some(ComputeFailure::TessellateNormalDeviation);
    }
    if aspect > ASPECT_RATIO_RANGE.1 || aspect < ASPECT_RATIO_RANGE.0 {
        return Some(ComputeFailure::TessellateAspectRatio);
    }
    None
}

impl TessellateFeature {
    fn from_input(
        timeline: &Arc<MeshTimeline>,
        index: usize,
        input: &TessellateFeatureInput,
        parameters: [ModelParameter; 4],
    ) -> Self {
        let [
            surface_deviation,
            normal_deviation,
            maximum_edge_length,
            aspect_ratio,
        ] = parameters;
        Self {
            timeline: Arc::clone(timeline),
            index,
            input_bodies: input.input_bodies.clone(),
            // A preset is written out as its values: the feature reads as Custom.
            refinement_type: TessellateRefinementTypes::Custom,
            surface_deviation,
            normal_deviation,
            maximum_edge_length,
            aspect_ratio,
            create_quads: input.create_quads,
        }
    }

    /// The timeline index of this feature.
    #[must_use]
    pub fn index(&self) -> usize {
        self.index
    }

    /// `inputBodies` (rw getter): the stored value, readable from any
    /// marker position and whether or not the feature is suppressed
    /// (§8.1 item 6: getters make no marker check; only the setter is gated).
    #[must_use]
    pub fn input_bodies(&self) -> &[BRepBody] {
        &self.input_bodies
    }

    /// `inputBodies` setter (gated); empty is code 3.
    pub fn set_input_bodies(&mut self, value: Vec<BRepBody>) -> Result<(), MeshError> {
        check_feature_edit(&self.timeline, self.index)?;
        if value.is_empty() {
            return Err(MeshError::validation("inputBodies"));
        }
        self.input_bodies = value;
        Ok(())
    }

    /// `tessellateRefinementType` (rw getter).
    #[must_use]
    pub fn refinement_type(&self) -> TessellateRefinementTypes {
        self.refinement_type
    }

    /// `tessellateRefinementType` setter (gated).
    pub fn set_refinement_type(
        &mut self,
        value: TessellateRefinementTypes,
    ) -> Result<(), MeshError> {
        check_feature_edit(&self.timeline, self.index)?;
        self.refinement_type = value;
        Ok(())
    }

    /// `createQuads` (rw getter).
    #[must_use]
    pub fn create_quads(&self) -> bool {
        self.create_quads
    }

    /// `createQuads` setter (gated).
    pub fn set_create_quads(&mut self, value: bool) -> Result<(), MeshError> {
        check_feature_edit(&self.timeline, self.index)?;
        self.create_quads = value;
        Ok(())
    }

    /// `surfaceDeviation` (read-only `ModelParameter`, role `Surface Deviation`).
    #[must_use]
    pub fn surface_deviation(&self) -> &ModelParameter {
        &self.surface_deviation
    }

    /// `normalDeviation` (read-only `ModelParameter`, role `Normal Deviation`).
    #[must_use]
    pub fn normal_deviation(&self) -> &ModelParameter {
        &self.normal_deviation
    }

    /// `maximumEdgeLength`: returns the **surface deviation** parameter, as the
    /// reference does; the `Maximum Edge Length` parameter itself is
    /// [`maximum_edge_length_parameter`](Self::maximum_edge_length_parameter).
    #[must_use]
    #[allow(
        clippy::misnamed_getters,
        reason = "the reference returns this parameter"
    )]
    pub fn maximum_edge_length(&self) -> &ModelParameter {
        &self.surface_deviation
    }

    /// The `Maximum Edge Length` parameter the feature created.
    #[must_use]
    pub fn maximum_edge_length_parameter(&self) -> &ModelParameter {
        &self.maximum_edge_length
    }

    /// `aspectRatio` (read-only `ModelParameter`, role `Aspect Ratio`).
    #[must_use]
    pub fn aspect_ratio(&self) -> &ModelParameter {
        &self.aspect_ratio
    }
}

/// The `TessellateFeatures` collection (§8.15).
#[derive(Clone, Debug, PartialEq)]
pub struct TessellateFeatures {
    design_mode: DesignMode,
    timeline: Arc<MeshTimeline>,
    entries: Vec<TessellateFeature>,
}

impl TessellateFeatures {
    /// A collection for the given design mode.
    #[must_use]
    pub fn new(design_mode: DesignMode) -> Self {
        Self::with_timeline(design_mode, Arc::new(MeshTimeline::new()))
    }

    /// A collection on a design's timeline: the collections built on one timeline share its
    /// entries and its parameter table.
    #[must_use]
    pub fn with_timeline(design_mode: DesignMode, timeline: Arc<MeshTimeline>) -> Self {
        Self {
            design_mode,
            timeline,
            entries: Vec::new(),
        }
    }

    /// The design mode.
    #[must_use]
    pub fn design_mode(&self) -> DesignMode {
        self.design_mode
    }

    /// Sets the design mode.
    pub fn set_design_mode(&mut self, value: DesignMode) -> &Self {
        self.design_mode = value;
        self
    }

    /// The shared timeline.
    #[must_use]
    pub fn timeline(&self) -> &MeshTimeline {
        &self.timeline
    }

    /// Moves the timeline marker immediately before entry `index`.
    pub fn roll_to(&self, index: usize) {
        self.timeline.roll_to(index);
    }

    /// The feature count.
    #[must_use]
    pub fn count(&self) -> usize {
        self.entries.len()
    }

    /// The feature at `index`, or `None`.
    #[must_use]
    pub fn item(&self, index: usize) -> Option<&TessellateFeature> {
        self.entries.get(index)
    }

    /// The feature at `index` for editing, or `None`. This is the same record
    /// [`item`](Self::item), `item_by_name` and the value `add` returned refer
    /// to, so an edit made through any of them is seen by all.
    pub fn item_mut(&mut self, index: usize) -> Option<&mut TessellateFeature> {
        self.entries.get_mut(index)
    }

    /// The feature with the given timeline name, or `None`.
    #[must_use]
    pub fn item_by_name(&self, name: &str) -> Option<&TessellateFeature> {
        self.entries.iter().find(|feature| {
            self.timeline
                .name(feature.index())
                .as_deref()
                .is_some_and(|n| n == name)
        })
    }

    /// §8.15 `createInput(bodies)`: an empty array is code 3.
    pub fn create_input(&self, bodies: Vec<BRepBody>) -> Result<TessellateFeatureInput, MeshError> {
        if bodies.is_empty() {
            return Err(MeshError::validation("inputBodies"));
        }
        Ok(TessellateFeatureInput::new(bodies))
    }

    /// §8.1 items 3/10 `add`: null input code 3; null in direct modeling.
    pub fn add(
        &mut self,
        input: Option<TessellateFeatureInput>,
    ) -> Result<Option<&mut TessellateFeature>, MeshError> {
        let input = input.ok_or_else(|| MeshError::validation("input"))?;
        // Custom refinement needs its two deviations (recorded: code 2 naming the first
        // missing one).
        if input.refinement_type == TessellateRefinementTypes::Custom {
            if input.surface_deviation.is_none() {
                return Err(MeshError::internal(
                    "InternalValidationError : surfaceDeviation_",
                ));
            }
            if input.normal_deviation.is_none() {
                return Err(MeshError::internal(
                    "InternalValidationError : normalDeviation_",
                ));
            }
        }
        let name = format!("MeshTessellate{}", self.entries.len() + 1);
        let parameters = self
            .timeline
            .prepare_parameters(&input.parameter_requests());
        if let Some(failure) = check_tessellate_parameters(&parameters) {
            return Err(compute_failed(&name, failure));
        }
        if self.design_mode == DesignMode::Direct {
            return Ok(None);
        }
        let index = self.timeline.add_feature(name, &parameters);
        let parameters: [ModelParameter; 4] = parameters
            .try_into()
            .map_err(|_| MeshError::internal("four tessellate parameters"))?;
        self.entries.push(TessellateFeature::from_input(
            &self.timeline,
            index,
            &input,
            parameters,
        ));
        Ok(self.entries.last_mut())
    }
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;
    use cw_brep::BRepBody;
    use cw_geom::ErrorCode;

    fn body(name: &str) -> MeshBody {
        MeshBody::new(name)
    }

    fn face_group(body: &MeshBody, temp_id: i32) -> FaceGroup {
        FaceGroup::new(body.clone(), temp_id, "token", true)
    }

    fn assert_code(err: &MeshError, expected: ErrorCode) {
        assert_eq!(err.code(), expected, "unexpected code: {}", err.message());
    }

    /// A body of two counter-clockwise triangles in the XY plane (normals
    /// +Z), in face groups 1 and 2.
    fn two_triangle_body(name: &str) -> MeshBody {
        let mut mesh = crate::mesh_data::PolygonMesh::new();
        mesh.add_node([0.0, 0.0, 0.0]);
        mesh.add_node([1.0, 0.0, 0.0]);
        mesh.add_node([0.0, 1.0, 0.0]);
        mesh.add_node([5.0, 0.0, 0.0]);
        mesh.add_node([6.0, 0.0, 0.0]);
        mesh.add_node([5.0, 1.0, 0.0]);
        mesh.add_face(crate::mesh_data::PolygonFace::Triangle([0, 1, 2]));
        mesh.add_face(crate::mesh_data::PolygonFace::Triangle([3, 4, 5]));
        mesh.set_triangle_face_group_temp_ids(vec![1, 2]);
        let mut body = MeshBody::new(name);
        body.set_mesh(mesh);
        body
    }

    // -- §8.1 / §8.16: one record per feature ------------------------------

    #[test]
    fn returned_feature_and_item_share_one_record() {
        let mut coll = MeshReduceFeatures::new(DesignMode::Parametric);
        coll.roll_to(0);
        let input = coll.create_input(Some(body("a"))).unwrap();
        // An edit through the value `add` returned is the collection's edit.
        let feature = coll.add(Some(input)).unwrap().unwrap();
        feature.set_mesh(body("b")).unwrap();
        assert_eq!(coll.item(0).unwrap().mesh().name(), "b");
        assert_eq!(coll.item_by_name("MeshReduce1").unwrap().mesh().name(), "b");
        // And an edit through `item_mut` is seen by both lookups.
        coll.item_mut(0).unwrap().set_mesh(body("c")).unwrap();
        assert_eq!(coll.item(0).unwrap().mesh().name(), "c");
        assert_eq!(coll.item_by_name("MeshReduce1").unwrap().mesh().name(), "c");
        // A failed (gated) edit changes nothing on any path.
        coll.roll_to(1);
        assert!(coll.item_mut(0).unwrap().set_mesh(body("d")).is_err());
        assert_eq!(coll.item(0).unwrap().mesh().name(), "c");

        // The same holds for a feature with an enum property.
        let mut coll = MeshCombineFeatures::new(DesignMode::Parametric);
        coll.roll_to(0);
        let input = coll.create_input(Some(body("a")), vec![body("b")]).unwrap();
        let feature = coll.add(Some(input)).unwrap().unwrap();
        feature
            .set_operation_type(MeshCombineOperationTypes::Cut)
            .unwrap();
        assert_eq!(
            coll.item(0).unwrap().operation_type(),
            MeshCombineOperationTypes::Cut
        );
    }

    // -- §8.1 item 6: getters make no marker check --------------------------

    #[test]
    fn selection_getters_read_from_any_marker_position() {
        // Readable with no marker, with the marker after the feature, and
        // with the feature rolled back but suppressed.
        macro_rules! readable {
            ($coll:expr, $read:expr) => {{
                assert!($read($coll.item(0).unwrap()), "no marker");
                $coll.roll_to(1);
                assert!($read($coll.item(0).unwrap()), "marker after the feature");
                $coll.roll_to(0);
                assert!($coll.timeline().set_suppressed(0, true));
                assert!($read($coll.item(0).unwrap()), "suppressed");
            }};
        }
        let named = |b: &MeshBody| b.name() == "a";
        let selected = |s: &MeshSelection| matches!(s, MeshSelection::Body(b) if b.name() == "a");

        let mut c = MeshReduceFeatures::new(DesignMode::Parametric);
        let i = c.create_input(Some(body("a"))).unwrap();
        c.add(Some(i)).unwrap();
        readable!(c, |f: &MeshReduceFeature| named(f.mesh()));

        let mut c = MeshRemeshFeatures::new(DesignMode::Parametric);
        let i = c.create_input(Some(body("a"))).unwrap();
        c.add(Some(i)).unwrap();
        readable!(c, |f: &MeshRemeshFeature| named(f.mesh()));

        let mut c = MeshRepairFeatures::new(DesignMode::Parametric);
        let i = c.create_input(Some(body("a"))).unwrap();
        c.add(Some(i)).unwrap();
        readable!(c, |f: &MeshRepairFeature| named(f.mesh()));

        let mut c = MeshShellFeatures::new(DesignMode::Parametric);
        let i = c.create_input(Some(body("a"))).unwrap();
        c.add(Some(i)).unwrap();
        readable!(c, |f: &MeshShellFeature| named(f.mesh()));

        let mut c = MeshSmoothFeatures::new(DesignMode::Parametric);
        let i = c.create_input(Some(body("a"))).unwrap();
        c.add(Some(i)).unwrap();
        readable!(c, |f: &MeshSmoothFeature| named(f.mesh()));

        let mut c = MeshReverseNormalFeatures::new(DesignMode::Parametric);
        let i = c
            .create_input(Some(MeshSelection::Body(body("a"))))
            .unwrap();
        c.add(Some(i)).unwrap();
        readable!(c, |f: &MeshReverseNormalFeature| selected(f.mesh()));

        let mut c = MeshSeparateFeatures::new(DesignMode::Parametric);
        let i = c
            .create_input(Some(MeshSelection::Body(body("a"))))
            .unwrap();
        c.add(Some(i)).unwrap();
        readable!(c, |f: &MeshSeparateFeature| selected(f.mesh()));

        let mut c = MeshCombineFaceGroupsFeatures::new(DesignMode::Parametric);
        let i = c.create_input(vec![face_group(&body("a"), 1)]).unwrap();
        c.add(Some(i)).unwrap();
        readable!(c, |f: &MeshCombineFaceGroupsFeature| f
            .input_face_groups()
            .len()
            == 1);

        let mut c = TessellateFeatures::new(DesignMode::Parametric);
        let i = c.create_input(vec![BRepBody::new_empty()]).unwrap();
        c.add(Some(i)).unwrap();
        readable!(c, |f: &TessellateFeature| f.input_bodies().len() == 1);
    }

    // -- §8.10 Reverse Normal applies the reversal --------------------------

    #[test]
    fn reverse_normal_reverses_the_whole_body() {
        let mut coll = MeshReverseNormalFeatures::new(DesignMode::Parametric);
        let input = coll
            .create_input(Some(MeshSelection::Body(two_triangle_body("a"))))
            .unwrap();
        let feature = coll.add(Some(input)).unwrap().unwrap();
        let MeshSelection::Body(reversed) = feature.mesh() else {
            panic!("body selection expected");
        };
        assert_eq!(
            reversed.mesh().triangle_node_indices(),
            vec![0, 2, 1, 3, 5, 4]
        );
        assert_eq!(
            reversed.mesh().normal_vectors_as_double(),
            vec![[0.0, 0.0, -1.0]; 6]
        );
        let display = reversed.display_meshes().item(0).unwrap();
        assert_eq!(display.node_indices(), &[0, 2, 1, 3, 5, 4]);
        assert_eq!(
            display.normal_vectors_as_double(),
            vec![[0.0, 0.0, -1.0]; 6]
        );
        assert_eq!(coll.count(), 1);

        // Direct modeling: `add` returns null, but the body is reversed.
        let mut direct = MeshReverseNormalFeatures::new(DesignMode::Direct);
        let input = direct
            .create_input(Some(MeshSelection::Body(two_triangle_body("a"))))
            .unwrap();
        assert!(direct.add(Some(input)).unwrap().is_none());
        assert_eq!(direct.count(), 0);
        let [MeshSelection::Body(reversed)] = direct.direct_results() else {
            panic!("one body result expected");
        };
        assert_eq!(
            reversed.mesh().triangle_node_indices(),
            vec![0, 2, 1, 3, 5, 4]
        );
        assert_eq!(
            reversed.display_meshes().item(0).unwrap().node_indices(),
            &[0, 2, 1, 3, 5, 4]
        );

        // Setting a new selection on the feature reverses that selection.
        let mut coll = MeshReverseNormalFeatures::new(DesignMode::Parametric);
        coll.roll_to(0);
        let input = coll
            .create_input(Some(MeshSelection::Body(body("a"))))
            .unwrap();
        let feature = coll.add(Some(input)).unwrap().unwrap();
        feature
            .set_mesh(MeshSelection::Body(two_triangle_body("b")))
            .unwrap();
        let MeshSelection::Body(reversed) = coll.item(0).unwrap().mesh() else {
            panic!("body selection expected");
        };
        assert_eq!(
            reversed.mesh().triangle_node_indices(),
            vec![0, 2, 1, 3, 5, 4]
        );
    }

    #[test]
    fn reverse_normal_reverses_only_the_selected_face_groups() {
        let mut coll = MeshReverseNormalFeatures::new(DesignMode::Parametric);
        let source = two_triangle_body("a");
        let input = coll
            .create_input(Some(MeshSelection::FaceGroups(vec![face_group(
                &source, 2,
            )])))
            .unwrap();
        let feature = coll.add(Some(input)).unwrap().unwrap();
        let groups = feature.mesh().face_groups().unwrap();
        let reversed = groups[0].parent_body();
        assert_eq!(
            reversed.mesh().triangle_node_indices(),
            vec![0, 1, 2, 3, 5, 4]
        );
        let normals = reversed.mesh().normal_vectors_as_double();
        assert_eq!(normals[..3], [[0.0, 0.0, 1.0]; 3]);
        assert_eq!(normals[3..], [[0.0, 0.0, -1.0]; 3]);
        assert_eq!(
            reversed.display_meshes().item(0).unwrap().node_indices(),
            &[0, 1, 2, 3, 5, 4]
        );
    }

    // -- §8.1 item 6: the marker gate ------------------------------------

    #[test]
    fn setter_gate_marker_and_suppression() {
        let mut coll = MeshCombineFeatures::new(DesignMode::Parametric);
        let input = coll.create_input(Some(body("a")), vec![body("b")]).unwrap();
        let feature = coll.add(Some(input)).unwrap().unwrap();

        // No marker placed yet: every setter is code 3.
        assert_code(
            &feature.set_keep_tool_bodies(true).unwrap_err(),
            ErrorCode::BadApiCallError,
        );

        // Marker immediately before entry 0: setters work.
        coll.roll_to(0);
        let feature = coll.item_mut(0).unwrap();
        assert!(feature.set_keep_tool_bodies(true).is_ok());
        assert!(
            feature
                .set_operation_type(MeshCombineOperationTypes::Cut)
                .is_ok()
        );

        // A suppressed feature fails the gate too.
        assert!(coll.timeline().set_suppressed(0, true));
        assert_code(
            &coll
                .item_mut(0)
                .unwrap()
                .set_target_body(body("c"))
                .unwrap_err(),
            ErrorCode::BadApiCallError,
        );
        assert!(coll.timeline().set_suppressed(0, false));
        assert!(coll.item_mut(0).unwrap().set_target_body(body("c")).is_ok());

        // Marker after the feature (immediately before entry 1): the feature
        // is no longer rolled back, so setters fail again.
        coll.roll_to(1);
        assert_code(
            &coll
                .item_mut(0)
                .unwrap()
                .set_keep_tool_bodies(false)
                .unwrap_err(),
            ErrorCode::BadApiCallError,
        );
    }

    #[test]
    fn timeline_marker_and_names() {
        let timeline = MeshTimeline::new();
        assert_eq!(timeline.marker(), None);
        assert_eq!(timeline.count(), 0);
        let i0 = timeline.push_feature("MeshCombine1");
        let i1 = timeline.push_feature("MeshCombine2");
        assert_eq!((i0, i1), (0, 1));
        assert_eq!(timeline.name(0).as_deref(), Some("MeshCombine1"));
        assert_eq!(timeline.name(2), None);
        timeline.roll_to(1);
        assert_eq!(timeline.marker(), Some(1));
        assert!(timeline.is_rolled_back(1));
        assert!(timeline.is_rolled_back(2));
        assert!(!timeline.is_rolled_back(0));
    }

    // -- §8.2 Combine: defaults, selection checks, add ---------------------

    #[test]
    fn combine_input_defaults_and_selection_checks() {
        let coll = MeshCombineFeatures::new(DesignMode::Parametric);
        let input = coll
            .create_input(Some(body("a")), vec![body("b"), body("c")])
            .unwrap();
        // §8.1 item 9: enums and bools zero/false.
        assert_eq!(input.operation_type(), MeshCombineOperationTypes::Join);
        assert_eq!(input.algorithm_type(), MeshCombineAlgorithmTypes::Legacy);
        assert!(!input.new_component());
        assert!(!input.keep_tool_bodies());
        assert_eq!(input.target_base_feature(), None);

        // Null target / empty tools: code 3.
        assert_code(
            &coll.create_input(None, vec![body("b")]).unwrap_err(),
            ErrorCode::BadApiCallError,
        );
        assert_code(
            &coll.create_input(Some(body("a")), Vec::new()).unwrap_err(),
            ErrorCode::BadApiCallError,
        );
    }

    #[test]
    fn combine_add_modes() {
        // Parametric: the feature is returned and the timeline entry named.
        let mut coll = MeshCombineFeatures::new(DesignMode::Parametric);
        let input = coll.create_input(Some(body("a")), vec![body("b")]).unwrap();
        let feature = coll.add(Some(input)).unwrap().unwrap();
        assert_eq!(feature.index(), 0);
        assert_eq!(coll.count(), 1);
        assert_eq!(
            coll.timeline().name(0).as_deref(),
            Some("MeshCombine1"),
            "timeline names are generated, not settled"
        );
        assert!(coll.item_by_name("MeshCombine1").is_some());

        // Null input: code 3 in both modes.
        assert_code(&coll.add(None).unwrap_err(), ErrorCode::BadApiCallError);

        // Direct modeling: add returns null even on success (§8.1 item 3).
        let mut direct = MeshCombineFeatures::new(DesignMode::Direct);
        let input = direct
            .create_input(Some(body("a")), vec![body("b")])
            .unwrap();
        assert_eq!(direct.add(Some(input)).unwrap(), None);
        assert_eq!(direct.count(), 0);
    }

    // -- §8.11 Remove: array per input body, parametric only ---------------

    #[test]
    fn remove_returns_array_in_input_order() {
        let mut coll = MeshRemoveFeatures::new(DesignMode::Parametric);
        let input = coll
            .create_input(vec![body("a"), body("b"), body("c")])
            .unwrap();
        let produced = coll.add(Some(input)).unwrap();
        // One feature per input body, in input order.
        assert_eq!(produced.len(), 3);
        for (i, feature) in produced.iter().enumerate() {
            assert_eq!(feature.index(), i);
            assert_eq!(feature.input_bodies().len(), 3);
        }
        assert_eq!(coll.count(), 3);
        assert_eq!(coll.timeline().name(0).as_deref(), Some("MeshRemove1"));
        assert_eq!(coll.timeline().name(2).as_deref(), Some("MeshRemove3"));
        // inputBodies on the feature is read-only (no setter exists).
    }

    #[test]
    fn remove_direct_fails_and_null_input() {
        let mut direct = MeshRemoveFeatures::new(DesignMode::Direct);
        let input = direct.create_input(vec![body("a")]).unwrap();
        let err = direct.add(Some(input)).unwrap_err();
        assert_code(&err, ErrorCode::BadApiCallError);
        assert_eq!(
            err.message(),
            "Mesh remove only available in parametric mode"
        );
        assert_eq!(direct.count(), 0);

        let mut coll = MeshRemoveFeatures::new(DesignMode::Parametric);
        assert_code(&coll.add(None).unwrap_err(), ErrorCode::BadApiCallError);
        assert_code(
            &coll.create_input(Vec::new()).unwrap_err(),
            ErrorCode::BadApiCallError,
        );
    }

    // -- §8.4 Convert: defaults, entitlement gate, numberOfFaces ----------

    #[test]
    fn convert_defaults_and_number_of_faces() {
        let mut coll = MeshConvertFeatures::new(DesignMode::Parametric);
        let mut input = coll.create_input(vec![body("a")]).unwrap();
        // §8.1 item 9: the one non-zero default — accuracy Medium.
        assert_eq!(input.accuracy_type(), MeshConvertAccuracyTypes::Medium);
        assert_eq!(input.method_type(), MeshConvertMethodTypes::Faceted);
        // numberOfFaces starts unset: the getter returns null WITHOUT error.
        assert_eq!(input.number_of_faces(), None);

        // Null: code 3; a value: accepted, no range check.
        assert_code(
            &input.set_number_of_faces(None).unwrap_err(),
            ErrorCode::BadApiCallError,
        );
        input
            .set_number_of_faces(Some(ValueInput::new(12.0)))
            .unwrap();
        assert_eq!(input.number_of_faces(), Some(12.0));

        // Convert creates no parameters: the feature's numberOfFaces reads null even
        // though the input carried a value.
        let feature = coll.add(Some(input)).unwrap().unwrap();
        assert!(feature.number_of_faces().is_none());
        assert_eq!(coll.timeline().parameters().count(), 0);
    }

    #[test]
    fn convert_method_entitlement_gate() {
        let coll = MeshConvertFeatures::new(DesignMode::Parametric);
        let mut input = coll.create_input(vec![body("a")]).unwrap();

        // Defaults: no restriction, organic pack off. Prismatic passes 2a and
        // is not subject to 2b, so it is accepted.
        assert!(
            input
                .set_method_type(MeshConvertMethodTypes::Prismatic)
                .is_ok()
        );
        assert_eq!(input.method_type(), MeshConvertMethodTypes::Prismatic);

        // 2a: either flag pair known and restricted refuses any non-zero.
        input
            .entitlements_mut()
            .set_known_and_restricted_pair_a(true);
        assert_code(
            &input
                .set_method_type(MeshConvertMethodTypes::Prismatic)
                .unwrap_err(),
            ErrorCode::BadApiCallError,
        );
        assert_code(
            &input
                .set_method_type(MeshConvertMethodTypes::Organic)
                .unwrap_err(),
            ErrorCode::BadApiCallError,
        );
        // Faceted (zero) is never refused by 2a.
        assert!(
            input
                .set_method_type(MeshConvertMethodTypes::Faceted)
                .is_ok()
        );
        // The stored value is unchanged on refusal.
        assert_eq!(input.method_type(), MeshConvertMethodTypes::Faceted);

        // 2b: Organic only, refused without the feature pack, accepted with.
        input
            .entitlements_mut()
            .set_known_and_restricted_pair_a(false);
        assert_code(
            &input
                .set_method_type(MeshConvertMethodTypes::Organic)
                .unwrap_err(),
            ErrorCode::BadApiCallError,
        );
        input
            .entitlements_mut()
            .set_organic_mesh_feature_pack_enabled(true);
        assert!(
            input
                .set_method_type(MeshConvertMethodTypes::Organic)
                .is_ok()
        );
        assert_eq!(input.method_type(), MeshConvertMethodTypes::Organic);
    }

    // -- §8.1 item 9: unset ValueInput getters -----------------------------

    #[test]
    fn unset_value_input_getters_fail_code2() {
        let coll = MeshGenerateFaceGroupsFeatures::new(DesignMode::Parametric);
        let mut input = coll.create_input(Some(body("a"))).unwrap();
        // Unset: code 2 (internal), not code 3.
        assert_code(
            &input.angle_threshold().unwrap_err(),
            ErrorCode::InternalValidationError,
        );
        assert_code(
            &input.minimum_face_group_size().unwrap_err(),
            ErrorCode::InternalValidationError,
        );
        assert_code(
            &input.boundary_tolerance().unwrap_err(),
            ErrorCode::InternalValidationError,
        );
        // Null setter: code 3; a value: no range check at set time.
        assert_code(
            &input.set_angle_threshold(None).unwrap_err(),
            ErrorCode::BadApiCallError,
        );
        input
            .set_angle_threshold(Some(ValueInput::new(0.436)))
            .unwrap();
        assert_eq!(input.angle_threshold().unwrap(), 0.436);
    }

    // -- §7.5 FaceGroup: area-weighted centroid ----------------------------

    #[test]
    fn face_group_area_and_centroid() {
        let parent = body("a");
        // Two right triangles forming the unit square in z = 0.
        let coords = [
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(1.0, 0.0, 0.0),
            Point3::new(1.0, 1.0, 0.0),
            Point3::new(0.0, 1.0, 0.0),
        ];
        let group =
            FaceGroup::from_triangles(parent, 7, "token-7", true, &[[0, 1, 2], [0, 2, 3]], &coords);
        assert_eq!(group.area(), 1.0);
        // Area-weighted centroid of the two half-unit triangles: (0.5, 0.5).
        let centroid = group.centroid();
        assert!((centroid.x - 0.5).abs() < 1e-12);
        assert!((centroid.y - 0.5).abs() < 1e-12);
        assert_eq!(centroid.z, 0.0);
        assert_eq!(group.temp_id(), 7);
        assert_eq!(group.entity_token(), "token-7");
        assert!(group.is_planar());
        // Bounding box covers the unit square.
        let bbox = group.bounding_box();
        assert_eq!(bbox.min_point(), Point3::new(0.0, 0.0, 0.0));
        assert_eq!(bbox.max_point(), Point3::new(1.0, 1.0, 0.0));
    }

    // -- §8.3 CombineFaceGroups: single-body check -------------------------

    #[test]
    fn combine_face_groups_requires_one_body() {
        let coll = MeshCombineFaceGroupsFeatures::new(DesignMode::Parametric);
        // Two groups from different bodies: code 3.
        assert_code(
            &coll
                .create_input(vec![face_group(&body("a"), 1), face_group(&body("b"), 2)])
                .unwrap_err(),
            ErrorCode::BadApiCallError,
        );
        // Empty: code 3.
        assert_code(
            &coll.create_input(Vec::new()).unwrap_err(),
            ErrorCode::BadApiCallError,
        );
        // One body: fine.
        let input = coll
            .create_input(vec![face_group(&body("a"), 1), face_group(&body("a"), 2)])
            .unwrap();
        assert_eq!(input.input_face_groups().len(), 2);
    }

    // -- §8.10/§8.12 selection features: empty face-group list -------------

    #[test]
    fn selection_features_reject_empty_face_groups() {
        let reverse = MeshReverseNormalFeatures::new(DesignMode::Parametric);
        assert_code(
            &reverse.create_input(None).unwrap_err(),
            ErrorCode::BadApiCallError,
        );
        assert_code(
            &reverse
                .create_input(Some(MeshSelection::FaceGroups(Vec::new())))
                .unwrap_err(),
            ErrorCode::BadApiCallError,
        );
        let input = reverse
            .create_input(Some(MeshSelection::FaceGroups(vec![face_group(
                &body("a"),
                1,
            )])))
            .unwrap();
        assert!(input.mesh().face_groups().is_some());

        let separate = MeshSeparateFeatures::new(DesignMode::Parametric);
        assert_code(
            &separate
                .create_input(Some(MeshSelection::FaceGroups(Vec::new())))
                .unwrap_err(),
            ErrorCode::BadApiCallError,
        );
        // A body selection is always fine.
        let input = separate
            .create_input(Some(MeshSelection::Body(body("a"))))
            .unwrap();
        assert_eq!(input.separate_type(), MeshSeparateTypes::Shell);
        assert!(!input.is_keep_body());
        assert!(!input.is_multiple_bodies());
    }

    // -- §8.9/§8.15 settled non-zero defaults ------------------------------

    #[test]
    fn repair_and_tessellate_defaults() {
        let repair = MeshRepairFeatures::new(DesignMode::Parametric);
        let input = repair.create_input(Some(body("a"))).unwrap();
        // §8.1 item 9: Repair type defaults to 1 (StitchAndRemove).
        assert_eq!(input.repair_type(), MeshRepairTypes::StitchAndRemove);
        assert_eq!(input.rebuild_type(), MeshRepairRebuildTypes::Fast);
        // Unset ValueInputs: code 2.
        assert_code(
            &input.density().unwrap_err(),
            ErrorCode::InternalValidationError,
        );

        let tessellate = TessellateFeatures::new(DesignMode::Parametric);
        let input = tessellate
            .create_input(vec![BRepBody::new_empty()])
            .unwrap();
        // §8.1 item 9: Tessellate refinement defaults to Medium (=1).
        assert_eq!(input.refinement_type(), TessellateRefinementTypes::Medium);
        assert!(!input.create_quads());
        assert_code(
            &tessellate.create_input(Vec::new()).unwrap_err(),
            ErrorCode::BadApiCallError,
        );
    }
}
