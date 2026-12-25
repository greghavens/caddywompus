//! The patch (surface) feature family (M-Z §5.2): the `PatchFeatures`
//! collection, the `PatchFeatureInput` request builder and the `PatchFeature`
//! readback surface, modelled on the settled §5.2 ground truth.
//!
//! Settled facts modelled here:
//! - §5.2 `createInput(boundaryCurve: Base, operation)`: the input's
//!   `operation` setter accepts only 3 (`NewBodyFeatureOperation`)
//!   or 4 (`NewComponentFeatureOperation`) and fails with code 3 for any other
//!   value; the input constructor stores 3 before `createInput` applies its
//!   argument, and the rejection happens at `createInput` (which
//!   calls the setter) — the caller sees the setter's code 3 and text, not
//!   createInput's own internal code 2 (the §1.2 code-3 rule).
//! - §5.2 `boundaryCurve` may be a sketch Profile, one sketch curve or one
//!   BRep edge (if open, Fusion finds connected curves/edges to close a loop),
//!   an ObjectCollection (must form a closed shape) or a Path (must be closed).
//!   The closedness/connectivity rules are kernel properties this layer cannot
//!   read (capture item, `UNCERTAIN.md`).
//! - §5.2 input defaults: `continuity`/`groupContinuity`
//!   ConnectedSurfaceContinuityType, `targetBaseFeature` null,
//!   `creationOccurrence` null, `interiorRailsAndPoints` null (set null to
//!   clear), `isGroupEdges` **true**, `groupWeight` **0.5** (confirmed, the
//!   constructor), `groupIsContinuityDirectionFlipped` false.
//! - §5.2 `groupWeight` setter: a value <= 0 fails with code 3,
//!   except exactly -1.0 (accepted; matched 0.5 in the grouped circular case).
//!   No upper bound.
//! - §5.2 `setContinuity(int[], double[], bool[])` (input): a
//!   null or empty continuity array, a weight array whose length differs from
//!   the continuity array, or a flip array whose length differs, each fail
//!   with code 3; then the arrays are walked in order — a continuity value
//!   other than 0/1/2 fails with code 3, and a weight that is negative and not
//!   exactly -1.0 fails with code 3 (0 is accepted per edge, unlike
//!   `groupWeight`). Values are copied into the input's own lists; the length
//!   against the boundary edge count is decided at `add` or recompute (capture
//!   item). A successful `setContinuity` cleared the grouping (§22.1 fixtures).
//! - §5.2/§21.1d: the feature's `setContinuity` runs the rollTo
//!   gate **first**, rebuilds an input from the feature, calls the same input
//!   setter (so every check applies and its code 3 is what the caller sees,
//!   §1.2), and commits the edit as one named undo step (a failed commit is
//!   code 2 — the undo layer is not modelled, capture item). §21.1d gates
//!   exactly eight members: the `boundaryCurve`, `continuity`,
//!   `groupContinuity`, `groupIsContinuityDirectionFlipped`, `groupWeight` and
//!   `interiorRailsAndPoints` setters and `isGroupEdges`, plus `setContinuity`.
//!   The getters run no roll-back check (§21.1d: a member not listed runs
//!   none, whatever the header says — including `getContinuity`, whose header
//!   §5.2 claims rollTo for).
//! - §5.2: `PatchFeature` has the input's members except `targetBaseFeature`
//!   and `creationOccurrence` (both input-only; the persisted
//!   patch feature data names neither, §21.2) plus `nativeObject`
//!   and `createForAssemblyContext` (not modelled, house pattern).
//! - §5.2 names no `ModelParameter` property and §24.6 has no patch row: the
//!   family allocates **no** role parameters (capture item, `UNCERTAIN.md`).
//!
//! Open items (pins in `tests/uncertain_pins.rs`, register in `UNCERTAIN.md`):
//! the default-name key (CF-135), the no-roles allocation (CF-136), the
//! boundaryCurve readback shape (CF-137), the continuity-length rule at `add`
//! (CF-138), the boundary closedness rules (CF-139), the `setContinuity` undo
//! commit (CF-140) and an `add` without a boundary curve (CF-141).

use cw_topology::{EdgeId, VertexId};

use crate::assembly::OccurrenceId;
use crate::component::Component;
use crate::error::{FeatureError, record_feature_error};
use crate::extrude::{FeatureOperations, ProfileId};
use crate::feature::{Feature, FeatureClass, FeatureId};
use crate::fillet::SurfaceContinuityTypes;
use crate::loft::{ConstructionPointId, Path, PathEntity, SketchCurveId, SketchPointId};
use crate::topology_query::{free_edge_chain, is_free_edge};

// ---------------------------------------------------------------------------
// The boundary-curve source kinds (§5.2)
// ---------------------------------------------------------------------------

/// The `boundaryCurve` source (§5.2): a sketch Profile, one sketch curve, one
/// BRep edge, an ObjectCollection (must form a closed shape) or a Path (must
/// be closed). The closedness/connectivity rules are kernel properties this
/// layer cannot read (capture item, `UNCERTAIN.md`).
#[derive(Clone, Debug, PartialEq)]
pub enum PatchBoundaryCurve {
    /// A sketch Profile.
    Profile(ProfileId),
    /// One sketch curve (if open, Fusion finds connected curves to close a
    /// loop).
    SketchCurve(SketchCurveId),
    /// One BRep edge (if open, Fusion finds connected edges to close a loop).
    BRepEdge(EdgeId),
    /// An ObjectCollection of sketch curves and BRep edges (must form a closed
    /// shape).
    Collection(Vec<PathEntity>),
    /// A Path (must be closed).
    Path(Path),
}

/// One entry of `interiorRailsAndPoints` (§5.2): the property accepts
/// connected-curve collections, Paths, sketch curves, sketch points, BRep
/// edges and construction points; on read the entries are edges, curves,
/// points, vertices, or nested ObjectCollections (groups).
#[derive(Clone, Debug, PartialEq)]
pub enum PatchInteriorEntity {
    /// A sketch curve.
    SketchCurve(SketchCurveId),
    /// A sketch point.
    SketchPoint(SketchPointId),
    /// A BRep edge.
    BRepEdge(EdgeId),
    /// A construction point.
    ConstructionPoint(ConstructionPointId),
    /// A Path.
    Path(Path),
    /// A nested ObjectCollection (a group on read, §5.2).
    Collection(Vec<PatchInteriorEntity>),
}

// ---------------------------------------------------------------------------
// The input object (§5.2)
// ---------------------------------------------------------------------------

/// The `PatchFeatureInput` request object (§5.2).
///
/// The `operation` field stores the raw API integer: the input constructor
/// stores 3 before `createInput` applies its argument, and the setter
/// filters every value to 3/4, so the stored value is always in
/// {3, 4}. The `targetBaseFeature` and `creationOccurrence` fields are
/// input-only: `PatchFeature` does not expose them and the persisted
/// patch feature data names neither (§5.2, §21.2).
#[derive(Clone, Debug)]
pub struct PatchFeatureInput {
    boundary_curve: Option<PatchBoundaryCurve>,
    operation: i32,
    /// The RETIRED `continuity` property (§5.2: replaced by `groupContinuity`
    /// or `setContinuity`).
    continuity: SurfaceContinuityTypes,
    target_base_feature: Option<FeatureId>,
    creation_occurrence: Option<OccurrenceId>,
    interior_rails_and_points: Option<Vec<PatchInteriorEntity>>,
    is_group_edges: bool,
    group_continuity: SurfaceContinuityTypes,
    group_weight: f64,
    group_is_continuity_direction_flipped: bool,
    /// The `setContinuity` arrays (§5.2), in the edge order `getContinuity`
    /// returns.
    continuity_values: Vec<i32>,
    continuity_weights: Vec<f64>,
    continuity_flipped: Vec<bool>,
}

impl Default for PatchFeatureInput {
    fn default() -> Self {
        Self::new()
    }
}

impl PatchFeatureInput {
    /// A fresh input (§5.2 defaults): operation 3 (the constructor stores 3
    /// before `createInput` applies its argument), continuity/groupContinuity
    /// Connected, isGroupEdges true, groupWeight 0.5 (confirmed, the
    /// constructor), flip flag false, the two reference fields
    /// null.
    #[must_use]
    pub fn new() -> Self {
        Self {
            boundary_curve: None,
            operation: FeatureOperations::NewBodyFeatureOperation.api_value(),
            continuity: SurfaceContinuityTypes::ConnectedSurfaceContinuityType,
            target_base_feature: None,
            creation_occurrence: None,
            interior_rails_and_points: None,
            is_group_edges: true,
            group_continuity: SurfaceContinuityTypes::ConnectedSurfaceContinuityType,
            group_weight: 0.5,
            group_is_continuity_direction_flipped: false,
            continuity_values: Vec::new(),
            continuity_weights: Vec::new(),
            continuity_flipped: Vec::new(),
        }
    }

    /// `boundaryCurve` (get, §5.2).
    #[must_use]
    pub const fn boundary_curve(&self) -> Option<&PatchBoundaryCurve> {
        self.boundary_curve.as_ref()
    }

    /// `boundaryCurve` (set, §5.2): stores the source. No value check: the
    /// closedness/connectivity rules are kernel properties (§5.2, capture
    /// item).
    pub fn set_boundary_curve(&mut self, curve: Option<PatchBoundaryCurve>) {
        self.boundary_curve = curve;
    }

    /// `operation` (get, §5.2): the raw API integer (always in {3, 4}: the
    /// constructor stores 3 and the setter filters).
    #[must_use]
    pub const fn operation(&self) -> i32 {
        self.operation
    }

    /// `operation` as the typed enum.
    #[must_use]
    pub const fn operation_typed(&self) -> Option<FeatureOperations> {
        FeatureOperations::from_api_value(self.operation)
    }

    /// `operation` (set, §5.2) from the typed value: delegates to the raw
    /// setter, so the 3/4 filter runs.
    pub fn set_operation(&mut self, operation: FeatureOperations) -> Result<(), FeatureError> {
        self.set_operation_raw(operation.api_value())
    }

    /// `operation` (set, §5.2) from the raw API integer: only
    /// 3 (`NewBodyFeatureOperation`) and 4 (`NewComponentFeatureOperation`)
    /// are accepted; every other value fails with code 3.
    ///
    /// # Errors
    /// Code 3 for a value outside {3, 4}.
    pub fn set_operation_raw(&mut self, operation: i32) -> Result<(), FeatureError> {
        if operation != FeatureOperations::NewBodyFeatureOperation.api_value()
            && operation != FeatureOperations::NewComponentFeatureOperation.api_value()
        {
            return Err(FeatureError::InvalidArgument("operation"));
        }
        self.operation = operation;
        Ok(())
    }

    /// `continuity` (get, §5.2): the RETIRED property (replaced by
    /// `groupContinuity` or `setContinuity`); default Connected.
    #[must_use]
    pub const fn continuity(&self) -> SurfaceContinuityTypes {
        self.continuity
    }

    /// `continuity` (set, §5.2) from the typed value (RETIRED property).
    pub fn set_continuity_value(
        &mut self,
        continuity: SurfaceContinuityTypes,
    ) -> Result<(), FeatureError> {
        self.set_continuity_value_raw(continuity.api_value())
    }

    /// `continuity` (set, §5.2) from the raw API integer (RETIRED property):
    /// the shared range check fails every value outside 0..=2 with code 3
    /// (§24.7 general rule for enum setters).
    ///
    /// # Errors
    /// Code 3 for an out-of-range value.
    pub fn set_continuity_value_raw(&mut self, value: i32) -> Result<(), FeatureError> {
        if SurfaceContinuityTypes::from_api_value(value).is_none() {
            return Err(FeatureError::EnumOutOfRange("continuity"));
        }
        self.continuity = match value {
            1 => SurfaceContinuityTypes::TangentSurfaceContinuityType,
            2 => SurfaceContinuityTypes::CurvatureSurfaceContinuityType,
            _ => SurfaceContinuityTypes::ConnectedSurfaceContinuityType,
        };
        Ok(())
    }

    /// `targetBaseFeature` (get, §5.2): null by default; input-only (the
    /// feature does not expose it).
    #[must_use]
    pub const fn target_base_feature(&self) -> Option<FeatureId> {
        self.target_base_feature
    }

    /// `targetBaseFeature` (set, §5.2): stores the reference; null is the
    /// default read-back.
    pub const fn set_target_base_feature(&mut self, feature: Option<FeatureId>) -> bool {
        self.target_base_feature = feature;
        true
    }

    /// `creationOccurrence` (get, §5.2): null by default; input-only.
    #[must_use]
    pub const fn creation_occurrence(&self) -> Option<OccurrenceId> {
        self.creation_occurrence
    }

    /// `creationOccurrence` (set, §5.2): stores the occurrence; null is the
    /// default read-back.
    pub const fn set_creation_occurrence(&mut self, occurrence: Option<OccurrenceId>) -> bool {
        self.creation_occurrence = occurrence;
        true
    }

    /// `interiorRailsAndPoints` (get, §5.2): null by default (set null to
    /// clear).
    #[must_use]
    pub fn interior_rails_and_points(&self) -> Option<&[PatchInteriorEntity]> {
        self.interior_rails_and_points.as_deref()
    }

    /// `interiorRailsAndPoints` (set, §5.2): stores the collection; null
    /// clears it. No value check is settled (§5.2 names the accepted kinds
    /// only; the kernel resolves them).
    pub fn set_interior_rails_and_points(&mut self, points: Option<Vec<PatchInteriorEntity>>) {
        self.interior_rails_and_points = points;
    }

    /// `isGroupEdges` (get, §5.2): default true.
    #[must_use]
    pub const fn is_group_edges(&self) -> bool {
        self.is_group_edges
    }

    /// `isGroupEdges` (set, §5.2): when true, every edge uses
    /// `groupContinuity` (setting it true copies edge 1's continuity and
    /// weight to all edges — an edge-array rule this layer cannot apply
    /// without boundary geometry); setting it false starts every edge with the
    /// same values.
    pub const fn set_is_group_edges(&mut self, group: bool) {
        self.is_group_edges = group;
    }

    /// `groupContinuity` (get, §5.2): default Connected. Applies to BRep
    /// edges only; sketch curves ignore it; ignored entirely while
    /// `isGroupEdges` is false.
    #[must_use]
    pub const fn group_continuity(&self) -> SurfaceContinuityTypes {
        self.group_continuity
    }

    /// `groupContinuity` (set, §5.2) from the typed value: delegates to the
    /// raw setter, so the range check runs.
    pub fn set_group_continuity(
        &mut self,
        continuity: SurfaceContinuityTypes,
    ) -> Result<(), FeatureError> {
        self.set_group_continuity_raw(continuity.api_value())
    }

    /// `groupContinuity` (set, §5.2) from the raw API integer: the shared
    /// range check fails every value outside 0..=2 with code 3 (§24.7).
    ///
    /// # Errors
    /// Code 3 for an out-of-range value.
    pub fn set_group_continuity_raw(&mut self, value: i32) -> Result<(), FeatureError> {
        if SurfaceContinuityTypes::from_api_value(value).is_none() {
            return Err(FeatureError::EnumOutOfRange("groupContinuity"));
        }
        self.group_continuity = match value {
            1 => SurfaceContinuityTypes::TangentSurfaceContinuityType,
            2 => SurfaceContinuityTypes::CurvatureSurfaceContinuityType,
            _ => SurfaceContinuityTypes::ConnectedSurfaceContinuityType,
        };
        Ok(())
    }

    /// `groupWeight` (get, §5.2): default 0.5 (confirmed, the
    /// constructor).
    #[must_use]
    pub const fn group_weight(&self) -> f64 {
        self.group_weight
    }

    /// `groupWeight` (set, §5.2): a value <= 0 fails with code 3,
    /// except exactly -1.0 (accepted; matched 0.5 in the grouped circular
    /// case). No upper bound is checked.
    ///
    /// # Errors
    /// Code 3 for a value <= 0 that is not exactly -1.0.
    pub fn set_group_weight(&mut self, weight: f64) -> Result<(), FeatureError> {
        if weight <= 0.0 && weight != -1.0 {
            return Err(FeatureError::InvalidArgument("groupWeight"));
        }
        self.group_weight = weight;
        Ok(())
    }

    /// `groupIsContinuityDirectionFlipped` (get, §5.2): default false.
    #[must_use]
    pub const fn group_is_continuity_direction_flipped(&self) -> bool {
        self.group_is_continuity_direction_flipped
    }

    /// `groupIsContinuityDirectionFlipped` (set, §5.2): BRep edges only;
    /// ignored while `isGroupEdges` is false.
    pub const fn set_group_is_continuity_direction_flipped(&mut self, flipped: bool) {
        self.group_is_continuity_direction_flipped = flipped;
    }

    /// The `setContinuity` continuity values (the `getContinuity` continuity
    /// output; §5.2). The `edges` output array (the BRep boundary edge order)
    /// is a kernel property this layer cannot produce (capture item).
    #[must_use]
    pub fn continuity_values(&self) -> &[i32] {
        &self.continuity_values
    }

    /// The `setContinuity` weights (the `getContinuity` weight output, §5.2).
    #[must_use]
    pub fn continuity_weights(&self) -> &[f64] {
        &self.continuity_weights
    }

    /// The `setContinuity` flip flags (the `getContinuity` flipped output,
    /// §5.2).
    #[must_use]
    pub fn continuity_flipped(&self) -> &[bool] {
        &self.continuity_flipped
    }

    /// `setContinuity(continuity: int[], weight: double[], isContinuityDirectionFlipped:
    /// bool[]) -> bool` (§5.2): the checks run in the settled
    /// order — a null or empty continuity array first, then the weight and flip
    /// length mismatches, then the value walk (a continuity value other than
    /// 0/1/2 fails; a weight that is negative and not exactly -1.0 fails; 0 is
    /// accepted per edge). The values are copied into the input's own lists;
    /// the length against the boundary edge count is decided at `add` or
    /// recompute (capture item). A successful call clears the grouping
    /// (§22.1 fixtures).
    ///
    /// # Errors
    /// Code 3 for a null or empty continuity array, a length mismatch, an
    /// out-of-range continuity value or an invalid weight.
    pub fn set_continuity(
        &mut self,
        continuity: Option<Vec<i32>>,
        weight: Option<Vec<f64>>,
        flipped: Option<Vec<bool>>,
    ) -> Result<bool, FeatureError> {
        let Some(continuity) = continuity else {
            return Err(FeatureError::NullArgument("continuity"));
        };
        if continuity.is_empty() {
            return Err(FeatureError::InvalidArgument("continuity"));
        }
        let weight = weight.unwrap_or_default();
        let flipped = flipped.unwrap_or_default();
        if weight.len() != continuity.len() {
            return Err(FeatureError::InvalidArgument("weight"));
        }
        if flipped.len() != continuity.len() {
            return Err(FeatureError::InvalidArgument(
                "isContinuityDirectionFlipped",
            ));
        }
        for &value in &continuity {
            if SurfaceContinuityTypes::from_api_value(value).is_none() {
                return Err(FeatureError::EnumOutOfRange("continuity"));
            }
        }
        for &w in &weight {
            if w < 0.0 && w != -1.0 {
                return Err(FeatureError::InvalidArgument("weight"));
            }
        }
        self.continuity_values = continuity;
        self.continuity_weights = weight;
        self.continuity_flipped = flipped;
        // A successful setContinuity cleared the grouping (§22.1 fixtures).
        self.is_group_edges = false;
        Ok(true)
    }
}

// ---------------------------------------------------------------------------
// Stored patch state (Component side table, indexed by FeatureId)
// ---------------------------------------------------------------------------

/// The stored state of a parametric patch feature (§5.2). Direct features
/// have no state (§6.3 state pattern): their state readbacks return null.
///
/// `targetBaseFeature` and `creationOccurrence` are **not** stored: the
/// feature does not expose them and the persisted patch feature
/// data names neither (§5.2, §21.2). No role parameters are allocated (§5.2
/// names no ModelParameter property; §24.6 has no patch row — CF-136).
#[derive(Clone, Debug)]
pub struct PatchState {
    boundary_curve: Option<PatchBoundaryCurve>,
    operation: i32,
    /// The RETIRED `continuity` property (§5.2).
    continuity: SurfaceContinuityTypes,
    interior_rails_and_points: Option<Vec<PatchInteriorEntity>>,
    is_group_edges: bool,
    group_continuity: SurfaceContinuityTypes,
    group_weight: f64,
    group_is_continuity_direction_flipped: bool,
    /// The `setContinuity` arrays (§5.2).
    continuity_values: Vec<i32>,
    continuity_weights: Vec<f64>,
    continuity_flipped: Vec<bool>,
}

impl PatchState {
    fn new(input: &PatchFeatureInput) -> Self {
        Self {
            boundary_curve: input.boundary_curve.clone(),
            operation: input.operation,
            continuity: input.continuity,
            interior_rails_and_points: input.interior_rails_and_points.clone(),
            is_group_edges: input.is_group_edges,
            group_continuity: input.group_continuity,
            group_weight: input.group_weight,
            group_is_continuity_direction_flipped: input.group_is_continuity_direction_flipped,
            continuity_values: input.continuity_values.clone(),
            continuity_weights: input.continuity_weights.clone(),
            continuity_flipped: input.continuity_flipped.clone(),
        }
    }

    /// The stored boundary curve.
    #[must_use]
    pub const fn boundary_curve(&self) -> Option<&PatchBoundaryCurve> {
        self.boundary_curve.as_ref()
    }

    /// The stored raw operation value.
    #[must_use]
    pub const fn operation(&self) -> i32 {
        self.operation
    }

    /// The stored RETIRED continuity property.
    #[must_use]
    pub const fn continuity(&self) -> SurfaceContinuityTypes {
        self.continuity
    }

    /// The stored interior rails and points.
    #[must_use]
    pub fn interior_rails_and_points(&self) -> Option<&[PatchInteriorEntity]> {
        self.interior_rails_and_points.as_deref()
    }

    /// The stored grouping flag.
    #[must_use]
    pub const fn is_group_edges(&self) -> bool {
        self.is_group_edges
    }

    /// The stored group continuity.
    #[must_use]
    pub const fn group_continuity(&self) -> SurfaceContinuityTypes {
        self.group_continuity
    }

    /// The stored group weight.
    #[must_use]
    pub const fn group_weight(&self) -> f64 {
        self.group_weight
    }

    /// The stored group flip flag.
    #[must_use]
    pub const fn group_is_continuity_direction_flipped(&self) -> bool {
        self.group_is_continuity_direction_flipped
    }

    /// The stored continuity values.
    #[must_use]
    pub fn continuity_values(&self) -> &[i32] {
        &self.continuity_values
    }

    /// The stored continuity weights.
    #[must_use]
    pub fn continuity_weights(&self) -> &[f64] {
        &self.continuity_weights
    }

    /// The stored flip flags.
    #[must_use]
    pub fn continuity_flipped(&self) -> &[bool] {
        &self.continuity_flipped
    }

    // -----------------------------------------------------------------------
    // Edit storage (the gated setters)
    // -----------------------------------------------------------------------

    /// `boundaryCurve` storage (§5.2).
    pub fn set_boundary_curve(&mut self, curve: Option<PatchBoundaryCurve>) {
        self.boundary_curve = curve;
    }

    /// The RETIRED `continuity` property storage (§5.2).
    pub const fn set_continuity_value(&mut self, continuity: SurfaceContinuityTypes) {
        self.continuity = continuity;
    }

    /// `interiorRailsAndPoints` storage (§5.2).
    pub fn set_interior_rails_and_points(&mut self, points: Option<Vec<PatchInteriorEntity>>) {
        self.interior_rails_and_points = points;
    }

    /// `isGroupEdges` storage (§5.2).
    pub const fn set_is_group_edges(&mut self, group: bool) {
        self.is_group_edges = group;
    }

    /// `groupContinuity` storage (§5.2).
    pub const fn set_group_continuity(&mut self, continuity: SurfaceContinuityTypes) {
        self.group_continuity = continuity;
    }

    /// `groupWeight` storage (§5.2).
    pub const fn set_group_weight(&mut self, weight: f64) {
        self.group_weight = weight;
    }

    /// `groupIsContinuityDirectionFlipped` storage (§5.2).
    pub const fn set_group_is_continuity_direction_flipped(&mut self, flipped: bool) {
        self.group_is_continuity_direction_flipped = flipped;
    }

    /// `setContinuity` array storage (§5.2): the three lists together with
    /// the grouping-clear side effect (a successful `setContinuity` cleared
    /// the grouping, §22.1 fixtures).
    pub fn set_continuity_arrays(
        &mut self,
        continuity: Vec<i32>,
        weight: Vec<f64>,
        flipped: Vec<bool>,
    ) {
        self.continuity_values = continuity;
        self.continuity_weights = weight;
        self.continuity_flipped = flipped;
        self.is_group_edges = false;
    }
}

// ---------------------------------------------------------------------------
// The collection (§5.2)
// ---------------------------------------------------------------------------

/// The `PatchFeatures` collection view (§5.2): `createInput`, `add`, `item`,
/// `count`, `itemByName`.
#[derive(Clone, Copy, Debug)]
pub struct PatchFeatures<'a> {
    comp: &'a Component,
}

impl<'a> PatchFeatures<'a> {
    /// The collection view of a component.
    #[must_use]
    pub const fn new(comp: &'a Component) -> Self {
        Self { comp }
    }

    /// The Patch features in creation order (§5.2).
    fn live_ids(&self) -> Vec<FeatureId> {
        self.comp
            .iter_creation_order()
            .filter(|f| f.class() == FeatureClass::Patch)
            .map(Feature::id)
            .collect()
    }

    /// `item(index)` (§5.2): index out of range → code 3 (§1.2).
    pub fn item(&self, index: usize) -> Result<PatchFeature<'a>, FeatureError> {
        let Some(&id) = self.live_ids().get(index) else {
            return Err(FeatureError::BadIndex);
        };
        if self.comp.feature(id).is_none() {
            return Err(FeatureError::EmptySlot);
        }
        Ok(PatchFeature::new(self.comp, id))
    }

    /// `count` (§5.2): the live Patch features.
    #[must_use]
    pub fn count(&self) -> usize {
        self.live_ids().len()
    }

    /// `itemByName(name)` (§5.2): the first exact case-sensitive match in
    /// creation order; an unknown name is `None` without an error (§24.7).
    #[must_use]
    pub fn item_by_name(&self, name: &str) -> Option<PatchFeature<'a>> {
        let id = self
            .live_ids()
            .into_iter()
            .find(|id| self.comp.feature(*id).is_some_and(|f| f.name() == name))?;
        Some(PatchFeature::new(self.comp, id))
    }

    /// `createInput(boundaryCurve, operation)` for a boundary that is present.
    ///
    /// # Errors
    /// As [`Self::create_input_raw`].
    pub fn create_input(
        &self,
        boundary_curve: PatchBoundaryCurve,
        operation: FeatureOperations,
    ) -> Result<PatchFeatureInput, FeatureError> {
        self.create_input_raw(Some(boundary_curve), operation.api_value())
    }

    /// `createInput(boundaryCurve, operation)`: a profile or path is kept as
    /// given; a sketch curve, an edge or a collection becomes a path. A
    /// single free edge gathers the free edges joined end to end with it (a
    /// closed edge stays alone); a collection must meet end to end.
    ///
    /// # Errors
    /// Code 3 for a null or empty boundary, a registered edge that is not a
    /// free edge, a gap in a collection, or an operation other than NewBody
    /// or NewComponent.
    pub fn create_input_raw(
        &self,
        boundary_curve: Option<PatchBoundaryCurve>,
        operation: i32,
    ) -> Result<PatchFeatureInput, FeatureError> {
        let Some(boundary_curve) = boundary_curve else {
            return Err(FeatureError::NullArgument("boundaryCurve"));
        };
        let boundary = boundary_path(self.comp, boundary_curve)?;
        let mut input = PatchFeatureInput::new();
        input.boundary_curve = Some(boundary);
        input.set_operation_raw(operation)?;
        Ok(input)
    }

    /// §5.2 `add(input)`: creates the patch. See [`add_patch`].
    pub fn add(comp: &mut Component, input: &PatchFeatureInput) -> Result<FeatureId, FeatureError> {
        add_patch(comp, input)
    }
}

/// The registered topology an edge belongs to, with the edge's two vertices.
fn edge_ends(
    comp: &Component,
    edge: EdgeId,
) -> Option<(&cw_topology::Topology, VertexId, VertexId)> {
    let (_, body) = comp.edge_owner(edge)?;
    let topo = body.topology();
    let e = topo.edge(edge)?;
    Some((topo, e.start, e.end))
}

/// The stored form of a boundary: profiles and paths as given, the rest as
/// a path.
fn boundary_path(
    comp: &Component,
    boundary: PatchBoundaryCurve,
) -> Result<PatchBoundaryCurve, FeatureError> {
    Ok(match boundary {
        PatchBoundaryCurve::Profile(_) | PatchBoundaryCurve::Path(_) => boundary,
        PatchBoundaryCurve::SketchCurve(curve) => {
            PatchBoundaryCurve::Path(Path::from_entities(vec![PathEntity::SketchCurve(curve)]))
        }
        PatchBoundaryCurve::BRepEdge(edge) => {
            let chain = match edge_ends(comp, edge) {
                Some((topo, _, _)) => {
                    if !is_free_edge(topo, edge) {
                        return Err(FeatureError::InvalidArgument("boundaryCurve"));
                    }
                    free_edge_chain(topo, edge)
                }
                None => vec![edge],
            };
            PatchBoundaryCurve::Path(Path::from_entities(
                chain.into_iter().map(PathEntity::BRepEdge).collect(),
            ))
        }
        PatchBoundaryCurve::Collection(entities) => {
            if entities.is_empty() {
                return Err(FeatureError::InvalidArgument("boundaryCurve"));
            }
            check_collection_joined(comp, &entities)?;
            PatchBoundaryCurve::Path(Path::from_entities(entities))
        }
    })
}

/// Registered edges of a collection must be free edges joined end to end.
fn check_collection_joined(comp: &Component, entities: &[PathEntity]) -> Result<(), FeatureError> {
    let mut previous: Option<(VertexId, VertexId)> = None;
    for entity in entities {
        let PathEntity::BRepEdge(edge) = entity else {
            previous = None;
            continue;
        };
        let Some((topo, a, b)) = edge_ends(comp, *edge) else {
            previous = None;
            continue;
        };
        if !is_free_edge(topo, *edge) {
            return Err(FeatureError::InvalidArgument("boundaryCurve"));
        }
        if let Some((pa, pb)) = previous
            && ![pa, pb].contains(&a)
            && ![pa, pb].contains(&b)
        {
            return Err(FeatureError::InvalidArgument("boundaryCurve"));
        }
        previous = Some((a, b));
    }
    Ok(())
}

/// The BRep edges of a stored boundary, in boundary order.
fn boundary_edges(boundary: Option<&PatchBoundaryCurve>) -> Vec<EdgeId> {
    match boundary {
        Some(PatchBoundaryCurve::Path(path)) => path
            .entities()
            .iter()
            .filter_map(|e| match e {
                PathEntity::BRepEdge(edge) => Some(*edge),
                PathEntity::SketchCurve(_) => None,
            })
            .collect(),
        Some(PatchBoundaryCurve::BRepEdge(edge)) => vec![*edge],
        Some(PatchBoundaryCurve::Collection(entities)) => entities
            .iter()
            .filter_map(|e| match e {
                PathEntity::BRepEdge(edge) => Some(*edge),
                PathEntity::SketchCurve(_) => None,
            })
            .collect(),
        _ => Vec::new(),
    }
}

/// Whether every boundary edge is registered and the edges do not close into
/// a loop.
fn boundary_is_open(comp: &Component, edges: &[EdgeId]) -> bool {
    let mut uses: std::collections::HashMap<VertexId, usize> = std::collections::HashMap::new();
    for edge in edges {
        let Some((_, a, b)) = edge_ends(comp, *edge) else {
            return false;
        };
        *uses.entry(a).or_default() += 1;
        *uses.entry(b).or_default() += 1;
    }
    !edges.is_empty() && uses.values().any(|n| n % 2 == 1)
}

// ---------------------------------------------------------------------------
// The creation routine (§5.2)
// ---------------------------------------------------------------------------

/// §5.2 `add(input)`: the failed calls are recorded into the last-error sink
/// (§24) before they are returned.
///
/// # Errors
/// No argument check runs here: the input setter already filtered the
/// operation to {3, 4} and the constructor default is 3 (§5.2). A null
/// boundary curve (an input built without `createInput`) is accepted — §5.2
/// settles no rule for it (capture item, `UNCERTAIN.md`).
pub fn add_patch(
    comp: &mut Component,
    input: &PatchFeatureInput,
) -> Result<FeatureId, FeatureError> {
    match create_patch(comp, input) {
        Ok(id) => Ok(id),
        Err(err) => {
            record_feature_error(&err);
            Err(err)
        }
    }
}

/// The creation routine (§5.2): the feature is created with **no** role
/// parameters (§5.2 names no ModelParameter property; §24.6 has no patch
/// row), and the state is stored on parametric designs only.
fn create_patch(
    comp: &mut Component,
    input: &PatchFeatureInput,
) -> Result<FeatureId, FeatureError> {
    if input.operation != FeatureOperations::NewBodyFeatureOperation.api_value()
        && input.operation != FeatureOperations::NewComponentFeatureOperation.api_value()
    {
        return Err(FeatureError::InvalidArgument("operation"));
    }
    if input.boundary_curve.is_none() {
        return Err(FeatureError::InternalValidation(
            "the patch has no boundary curve",
        ));
    }
    comp.check_occurrence_inputs(&input.creation_occurrence)?;
    let edges = boundary_edges(input.boundary_curve.as_ref());
    let open = boundary_is_open(comp, &edges);
    // A direct design builds the patch body in the request: an open loop
    // cannot be covered.
    if open && !comp.is_parametric_component() {
        return Err(FeatureError::RequestFailed(
            "the boundary does not close, so the patch cannot be built",
        ));
    }
    // The patch body is built as part of the creation.
    let planned = if open {
        None
    } else {
        plan_patch(comp, input.boundary_curve.as_ref(), input.operation)
    };
    let id = if comp.is_parametric_component() {
        comp.add_feature_with_roles(FeatureClass::Patch, &[])
    } else {
        comp.add_feature_without_timeline(FeatureClass::Patch, &[])
    };
    if comp.is_parametric_component() {
        let mut state = PatchState::new(input);
        let (values, weights, flipped) = edge_continuity(comp, input, &edges);
        state.continuity_values = values;
        state.continuity_weights = weights;
        state.continuity_flipped = flipped;
        comp.set_patch_state(id, state);
        if open {
            comp.store_computed(
                id,
                crate::compute::Computed {
                    volume: 0.0,
                    radii: Vec::new(),
                    start_faces: Vec::new(),
                    end_faces: Vec::new(),
                    side_faces: Vec::new(),
                    face_areas: Vec::new(),
                    topology: None,
                },
                crate::feature::FeatureHealthState::ErrorFeatureHealthState,
                "The boundary does not close, so no patch body was built.".to_owned(),
            );
        }
        comp.set_feature_inputs(id, crate::body_ops::InputSnapshot::default());
    }
    crate::body_ops::apply_planned(comp, id, planned)?;
    Ok(id)
}

/// The model-space curves of a boundary as loops (the first the outer one)
/// with the side the patch faces when the boundary carries one (a profile's
/// sketch normal). `None` when a curve has no geometry.
fn boundary_loops(
    comp: &Component,
    boundary: &PatchBoundaryCurve,
) -> Option<(Vec<Vec<cw_geom::Curve3D>>, Option<cw_math::Vector3>)> {
    let entities = |list: &[PathEntity]| -> Option<Vec<cw_geom::Curve3D>> {
        list.iter()
            .map(|e| crate::path_eval::entity_curve(comp, e))
            .collect()
    };
    Some(match boundary {
        PatchBoundaryCurve::Profile(id) => {
            let profile = comp.profile(*id)?;
            let curves = match &profile.shape {
                crate::extrude::ProfileShape::Circle { center, radius } => {
                    vec![
                        crate::brep_build::circle_curve(*center, profile.normal, *radius)
                            .ok()?
                            .0,
                    ]
                }
                crate::extrude::ProfileShape::Polygon { points, .. } => {
                    let mut out = Vec::with_capacity(points.len());
                    for (i, a) in points.iter().enumerate() {
                        let b = points[(i + 1) % points.len()];
                        if (b - *a).length() > 1e-12 {
                            out.push(crate::brep_build::line_curve(*a, b).ok()?);
                        }
                    }
                    out
                }
                crate::extrude::ProfileShape::Unresolved => return None,
            };
            (vec![curves], Some(profile.normal))
        }
        PatchBoundaryCurve::Path(path) => (vec![entities(path.entities())?], None),
        PatchBoundaryCurve::Collection(list) => (vec![entities(list)?], None),
        PatchBoundaryCurve::SketchCurve(curve) => {
            (vec![entities(&[PathEntity::SketchCurve(*curve)])?], None)
        }
        PatchBoundaryCurve::BRepEdge(edge) => {
            (vec![entities(&[PathEntity::BRepEdge(*edge)])?], None)
        }
    })
}

/// The patch compute: a sheet body spanning the closed boundary, as a new
/// body (or in a new component). `None` when the boundary has no geometry.
fn plan_patch(
    comp: &Component,
    boundary: Option<&PatchBoundaryCurve>,
    operation: i32,
) -> Option<crate::body_ops::BodyOutcome> {
    let (loops, hint) = boundary_loops(comp, boundary?)?;
    let sheet = crate::surface_ops::planar_sheet(&loops, hint)?;
    Some(crate::body_ops::BodyOutcome {
        bodies: vec![(None, sheet)],
        removed: Vec::new(),
        new_component: operation == FeatureOperations::NewComponentFeatureOperation.api_value(),
    })
}

/// The continuity stored per boundary BRep edge: the group values when the
/// edges are grouped; otherwise entry i of each array, or past the end the
/// single continuity value, the default-weight marker −1 and no flip. An
/// edge without exactly two coedges keeps no flip.
fn edge_continuity(
    comp: &Component,
    input: &PatchFeatureInput,
    edges: &[EdgeId],
) -> (Vec<i32>, Vec<f64>, Vec<bool>) {
    let mut values = Vec::with_capacity(edges.len());
    let mut weights = Vec::with_capacity(edges.len());
    let mut flipped = Vec::with_capacity(edges.len());
    for (i, edge) in edges.iter().enumerate() {
        let (value, weight, flip) = if input.is_group_edges {
            (
                input.group_continuity.api_value(),
                input.group_weight,
                input.group_is_continuity_direction_flipped,
            )
        } else {
            (
                input
                    .continuity_values
                    .get(i)
                    .copied()
                    .unwrap_or(input.continuity.api_value()),
                input.continuity_weights.get(i).copied().unwrap_or(-1.0),
                input.continuity_flipped.get(i).copied().unwrap_or(false),
            )
        };
        let two_sided =
            edge_ends(comp, *edge).is_none_or(|(topo, _, _)| topo.edge_coedges(*edge).len() == 2);
        values.push(value);
        weights.push(weight);
        flipped.push(flip && two_sided);
    }
    (values, weights, flipped)
}

// ---------------------------------------------------------------------------
// The feature view (§5.2)
// ---------------------------------------------------------------------------

/// The `PatchFeature` readback surface (§5.2). The getters run no roll-back
/// check (§21.1d: a member not listed runs none, whatever the header says —
/// including `getContinuity`); they are state-gated instead (§6.3): null for a
/// direct feature.
#[derive(Clone, Copy, Debug)]
pub struct PatchFeature<'a> {
    comp: &'a Component,
    feature: FeatureId,
}

impl<'a> PatchFeature<'a> {
    pub(crate) const fn new(comp: &'a Component, feature: FeatureId) -> Self {
        Self { comp, feature }
    }

    /// The underlying feature record.
    #[must_use]
    pub fn feature(&self) -> Option<&'a Feature> {
        self.comp.feature(self.feature)
    }

    /// The feature id.
    #[must_use]
    pub const fn id(&self) -> FeatureId {
        self.feature
    }

    fn state(&self) -> Option<&'a PatchState> {
        self.comp.patch_state(self.feature)
    }

    /// `boundaryCurve` (get, §5.2): null for a direct feature (§6.3). The
    /// original returns an ObjectCollection of sketch curves or BRep edges
    /// (§5.2 read rule); the model returns the stored source form (capture
    /// item, `UNCERTAIN.md`).
    /// `boundaryCurve`: the boundary rebuilt as a collection, the closed
    /// regions first and then the edges and sketch curves of each boundary.
    /// `None` on a direct design.
    ///
    /// # Errors
    /// Code 3 when the feature is not rolled back to.
    pub fn boundary_curve(&self) -> Result<Option<Vec<PatchBoundaryCurve>>, FeatureError> {
        let Some(state) = self.state() else {
            return Ok(None);
        };
        self.comp.rollback_state(self.feature).check()?;
        let mut items = Vec::new();
        match state.boundary_curve() {
            Some(PatchBoundaryCurve::Profile(p)) => items.push(PatchBoundaryCurve::Profile(*p)),
            Some(PatchBoundaryCurve::Path(path)) => {
                items.extend(path.entities().iter().map(|e| match e {
                    PathEntity::BRepEdge(edge) => PatchBoundaryCurve::BRepEdge(*edge),
                    PathEntity::SketchCurve(c) => PatchBoundaryCurve::SketchCurve(*c),
                }));
            }
            Some(PatchBoundaryCurve::Collection(entities)) => {
                items.extend(entities.iter().map(|e| match e {
                    PathEntity::BRepEdge(edge) => PatchBoundaryCurve::BRepEdge(*edge),
                    PathEntity::SketchCurve(c) => PatchBoundaryCurve::SketchCurve(*c),
                }));
            }
            Some(other) => items.push(other.clone()),
            None => {}
        }
        Ok(Some(items))
    }

    /// `operation` (get, §5.2): read-only; the raw stored integer (always in
    /// {3, 4}), null for a direct feature (§6.3).
    #[must_use]
    pub fn operation(&self) -> Option<i32> {
        self.state().map(PatchState::operation)
    }

    /// `continuity` (get, §5.2): the RETIRED property; null for a direct
    /// feature (§6.3).
    #[must_use]
    pub fn continuity(&self) -> Option<SurfaceContinuityTypes> {
        self.state().map(PatchState::continuity)
    }

    /// `interiorRailsAndPoints` (get, §5.2): null for a direct feature (§6.3).
    #[must_use]
    pub fn interior_rails_and_points(&self) -> Option<&'a [PatchInteriorEntity]> {
        self.state().and_then(PatchState::interior_rails_and_points)
    }

    /// `isGroupEdges` (get, §5.2): null for a direct feature (§6.3).
    #[must_use]
    pub fn is_group_edges(&self) -> Option<bool> {
        self.state().map(PatchState::is_group_edges)
    }

    /// `groupContinuity` (get, §5.2): null for a direct feature (§6.3).
    #[must_use]
    pub fn group_continuity(&self) -> Option<SurfaceContinuityTypes> {
        self.state().map(PatchState::group_continuity)
    }

    /// `groupWeight` (get, §5.2): null for a direct feature (§6.3).
    #[must_use]
    pub fn group_weight(&self) -> Option<f64> {
        self.state().map(PatchState::group_weight)
    }

    /// `groupIsContinuityDirectionFlipped` (get, §5.2): null for a direct
    /// feature (§6.3).
    #[must_use]
    pub fn group_is_continuity_direction_flipped(&self) -> Option<bool> {
        self.state()
            .map(PatchState::group_is_continuity_direction_flipped)
    }

    /// `getContinuity` readbacks (§5.2): the continuity values, weights and
    /// flip flags; null for a direct feature (§6.3). The `edges` output array
    /// (the BRep boundary edge order) is a kernel property this layer cannot
    /// produce (capture item, `UNCERTAIN.md`). The getter runs no roll-back
    /// check (§21.1d does not list it, whatever the §5.2 header says).
    /// `getContinuity`: one entry per boundary BRep edge (a defaulted weight
    /// reads −1). `None` on a direct design.
    ///
    /// # Errors
    /// Code 3 when the feature is not rolled back to.
    #[allow(clippy::type_complexity)]
    pub fn get_continuity(
        &self,
    ) -> Result<Option<(&'a [i32], &'a [f64], &'a [bool])>, FeatureError> {
        let Some(state) = self.state() else {
            return Ok(None);
        };
        self.comp.rollback_state(self.feature).check()?;
        Ok(Some((
            state.continuity_values(),
            state.continuity_weights(),
            state.continuity_flipped(),
        )))
    }

    // -----------------------------------------------------------------------
    // The gated setters (§5.2/§21.1d): associated functions over the component,
    // the house pattern for feature-side setters. §21.1d gates exactly the
    // eight members below. §1.6: the gate runs **first** ("the check runs
    // before any request is built"), then the rebuilt input applies the same
    // argument checks (§5.2's setContinuity ordering is explicit about it).
    // -----------------------------------------------------------------------

    /// `boundaryCurve` (set [RB], §5.2): the roll-back gate first (code 3
    /// when not editable), then the store. No value check (§5.2 settles none
    /// for the setter; the closedness rules are kernel properties).
    ///
    /// # Errors
    /// Code 3 for a feature that cannot be edited (§1.6).
    pub fn set_boundary_curve(
        comp: &mut Component,
        feature: FeatureId,
        curve: Option<PatchBoundaryCurve>,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        let curve = match curve {
            Some(c) => Some(boundary_path(comp, c)?),
            None => None,
        };
        if let Some(s) = comp.patch_state_mut(feature) {
            s.set_boundary_curve(curve.clone());
        }
        let operation = comp.patch_state(feature).map_or(
            FeatureOperations::NewBodyFeatureOperation.api_value(),
            |s| s.operation,
        );
        crate::body_ops::recompute_with(comp, feature, |c, _| {
            Ok(plan_patch(c, curve.as_ref(), operation))
        });
        Ok(())
    }

    /// The RETIRED `continuity` property (set [RB], §5.2): the gate first,
    /// then the store (typed value; no range check needed).
    ///
    /// # Errors
    /// Code 3 for a feature that cannot be edited (§1.6).
    pub fn set_continuity_value(
        comp: &mut Component,
        feature: FeatureId,
        continuity: SurfaceContinuityTypes,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        if let Some(s) = comp.patch_state_mut(feature) {
            s.set_continuity_value(continuity);
        }
        Ok(())
    }

    /// `interiorRailsAndPoints` (set [RB], §5.2): the gate first, then the
    /// store (null clears).
    ///
    /// # Errors
    /// Code 3 for a feature that cannot be edited (§1.6).
    pub fn set_interior_rails_and_points(
        comp: &mut Component,
        feature: FeatureId,
        points: Option<Vec<PatchInteriorEntity>>,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        if let Some(s) = comp.patch_state_mut(feature) {
            s.set_interior_rails_and_points(points);
        }
        Ok(())
    }

    /// `isGroupEdges` (set [RB], §5.2): the gate first, then the store.
    ///
    /// # Errors
    /// Code 3 for a feature that cannot be edited (§1.6).
    pub fn set_is_group_edges(
        comp: &mut Component,
        feature: FeatureId,
        group: bool,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        if let Some(s) = comp.patch_state_mut(feature) {
            s.set_is_group_edges(group);
        }
        Ok(())
    }

    /// `groupContinuity` (set [RB], §5.2) from the typed value: delegates to
    /// the raw setter, so the gate runs and the range check follows (§1.6
    /// ordering).
    ///
    /// # Errors
    /// Code 3 for a feature that cannot be edited, then for an out-of-range
    /// value.
    pub fn set_group_continuity(
        comp: &mut Component,
        feature: FeatureId,
        continuity: SurfaceContinuityTypes,
    ) -> Result<(), FeatureError> {
        Self::set_group_continuity_raw(comp, feature, continuity.api_value())
    }

    /// `groupContinuity` (set [RB], §5.2) from the raw API integer: the gate
    /// first (§1.6), then the shared range check fails every value outside
    /// 0..=2 with code 3 (§24.7), then the store.
    ///
    /// # Errors
    /// Code 3 for a feature that cannot be edited, then for an out-of-range
    /// value.
    pub fn set_group_continuity_raw(
        comp: &mut Component,
        feature: FeatureId,
        value: i32,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        if SurfaceContinuityTypes::from_api_value(value).is_none() {
            return Err(FeatureError::EnumOutOfRange("groupContinuity"));
        }
        let continuity = match value {
            1 => SurfaceContinuityTypes::TangentSurfaceContinuityType,
            2 => SurfaceContinuityTypes::CurvatureSurfaceContinuityType,
            _ => SurfaceContinuityTypes::ConnectedSurfaceContinuityType,
        };
        if let Some(s) = comp.patch_state_mut(feature) {
            s.set_group_continuity(continuity);
        }
        Ok(())
    }

    /// `groupWeight` (set [RB], §5.2): the gate first (§1.6), then the input
    /// setter's value check (<= 0 fails, except exactly -1.0),
    /// then the store.
    ///
    /// # Errors
    /// Code 3 for a feature that cannot be edited, then for a value <= 0 that
    /// is not exactly -1.0.
    pub fn set_group_weight(
        comp: &mut Component,
        feature: FeatureId,
        weight: f64,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        if weight <= 0.0 && weight != -1.0 {
            return Err(FeatureError::InvalidArgument("groupWeight"));
        }
        if let Some(s) = comp.patch_state_mut(feature) {
            s.set_group_weight(weight);
        }
        Ok(())
    }

    /// `groupIsContinuityDirectionFlipped` (set [RB], §5.2): the gate first,
    /// then the store.
    ///
    /// # Errors
    /// Code 3 for a feature that cannot be edited (§1.6).
    pub fn set_group_is_continuity_direction_flipped(
        comp: &mut Component,
        feature: FeatureId,
        flipped: bool,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        if let Some(s) = comp.patch_state_mut(feature) {
            s.set_group_is_continuity_direction_flipped(flipped);
        }
        Ok(())
    }

    /// `setContinuity(continuity, weight, flipped) -> bool` (set [RB], §5.2):
    /// the roll-back gate runs **first** (§5.2: "runs the rollTo
    /// gate ... rebuilds an input from the feature, calls this same input
    /// setter"), then the rebuilt input applies every input-setter check (the
    /// caller sees their code 3, §1.2), then the arrays are committed to the
    /// state together with the grouping-clear side effect (§22.1 fixtures).
    /// The named undo-step commit (a failed commit is code 2) is not modelled
    /// (capture item, `UNCERTAIN.md`).
    ///
    /// # Errors
    /// Code 3 for a feature that cannot be edited (§1.6), then for any
    /// input-setter check failure (§5.2).
    pub fn set_continuity(
        comp: &mut Component,
        feature: FeatureId,
        continuity: Option<Vec<i32>>,
        weight: Option<Vec<f64>>,
        flipped: Option<Vec<bool>>,
    ) -> Result<bool, FeatureError> {
        comp.rollback_state(feature).check()?;
        if let Some(s) = comp.patch_state_mut(feature) {
            // Rebuild an input from the feature (§1.6) and re-run the input
            // setter, so every check applies and its code 3 is what the
            // caller sees (§5.2, §1.2).
            let mut rebuilt = PatchFeatureInput::new();
            rebuilt.boundary_curve = s.boundary_curve.clone();
            rebuilt.operation = s.operation;
            rebuilt.is_group_edges = s.is_group_edges;
            rebuilt.group_continuity = s.group_continuity;
            rebuilt.group_weight = s.group_weight;
            rebuilt.group_is_continuity_direction_flipped = s.group_is_continuity_direction_flipped;
            rebuilt.continuity_values = s.continuity_values.clone();
            rebuilt.continuity_weights = s.continuity_weights.clone();
            rebuilt.continuity_flipped = s.continuity_flipped.clone();
            rebuilt.set_continuity(continuity, weight, flipped)?;
            s.set_continuity_arrays(
                rebuilt.continuity_values.clone(),
                rebuilt.continuity_weights.clone(),
                rebuilt.continuity_flipped.clone(),
            );
        }
        Ok(true)
    }
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;
    use crate::component::ComponentId;
    use crate::error::FeatureErrorCode;
    use crate::{Component, add_patch};

    fn curve() -> PatchBoundaryCurve {
        PatchBoundaryCurve::BRepEdge(EdgeId::new(0))
    }

    fn closed_path() -> PatchBoundaryCurve {
        PatchBoundaryCurve::Path(Path::from_entities_closed(
            vec![
                PathEntity::BRepEdge(EdgeId::new(0)),
                PathEntity::BRepEdge(EdgeId::new(1)),
            ],
            true,
        ))
    }

    fn sketch_curve() -> SketchCurveId {
        SketchCurveId(ComponentId::NULL, 0)
    }

    #[test]
    fn create_input_defaults() {
        // §5.2 defaults: the constructor stores operation 3, continuity and
        // groupContinuity Connected, isGroupEdges true, groupWeight 0.5
        // (confirmed), flip flag false, the reference fields null.
        let input = PatchFeatureInput::new();
        assert_eq!(input.operation(), 3);
        assert_eq!(
            input.continuity(),
            SurfaceContinuityTypes::ConnectedSurfaceContinuityType
        );
        assert_eq!(
            input.group_continuity(),
            SurfaceContinuityTypes::ConnectedSurfaceContinuityType
        );
        assert!(input.is_group_edges());
        assert_eq!(input.group_weight(), 0.5);
        assert!(!input.group_is_continuity_direction_flipped());
        assert!(input.boundary_curve().is_none());
        assert!(input.target_base_feature().is_none());
        assert!(input.creation_occurrence().is_none());
        assert!(input.interior_rails_and_points().is_none());
    }

    #[test]
    fn create_input_operation_rule() {
        // §5.2: createInput rejects any operation
        // outside {3, 4} with the setter's code 3.
        for value in [0, 1, 2, 5, -1] {
            let err = PatchFeatures::new(&Component::new())
                .create_input_raw(Some(curve()), value)
                .unwrap_err();
            assert!(matches!(err, FeatureError::InvalidArgument("operation")));
            assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        }
        let input = PatchFeatures::new(&Component::new())
            .create_input(curve(), FeatureOperations::NewBodyFeatureOperation)
            .unwrap();
        assert_eq!(input.operation(), 3);
        assert_eq!(
            input.operation_typed(),
            Some(FeatureOperations::NewBodyFeatureOperation)
        );
        let input = PatchFeatures::new(&Component::new())
            .create_input(curve(), FeatureOperations::NewComponentFeatureOperation)
            .unwrap();
        assert_eq!(
            input.operation_typed(),
            Some(FeatureOperations::NewComponentFeatureOperation)
        );
    }

    #[test]
    fn create_input_null_boundary_first() {
        // §24.7 general rule: a null boundary curve fails with code 3, before
        // the operation rule (argument order).
        let err = PatchFeatures::new(&Component::new())
            .create_input_raw(None, 0)
            .unwrap_err();
        assert!(matches!(err, FeatureError::NullArgument("boundaryCurve")));
    }

    #[test]
    fn boundary_curve_forms() {
        // §5.2: the five accepted source forms store and read back.
        let forms = [
            PatchBoundaryCurve::Profile(ProfileId(ComponentId::NULL, 0)),
            PatchBoundaryCurve::SketchCurve(sketch_curve()),
            PatchBoundaryCurve::BRepEdge(EdgeId::new(3)),
            PatchBoundaryCurve::Collection(vec![
                PathEntity::BRepEdge(EdgeId::new(0)),
                PathEntity::SketchCurve(sketch_curve()),
            ]),
            closed_path(),
        ];
        for form in forms {
            let input = PatchFeatures::new(&Component::new())
                .create_input(form.clone(), FeatureOperations::NewBodyFeatureOperation)
                .unwrap();
            let stored = match form {
                PatchBoundaryCurve::SketchCurve(c) => {
                    PatchBoundaryCurve::Path(Path::from_entities(vec![PathEntity::SketchCurve(c)]))
                }
                PatchBoundaryCurve::BRepEdge(e) => {
                    PatchBoundaryCurve::Path(Path::from_entities(vec![PathEntity::BRepEdge(e)]))
                }
                PatchBoundaryCurve::Collection(v) => {
                    PatchBoundaryCurve::Path(Path::from_entities(v))
                }
                other => other,
            };
            assert_eq!(input.boundary_curve(), Some(&stored));
        }
    }

    #[test]
    fn group_weight_setter() {
        // §5.2: <= 0 fails except exactly -1.0; no upper bound.
        let mut input = PatchFeatureInput::new();
        let err = input.set_group_weight(0.0).unwrap_err();
        assert!(matches!(err, FeatureError::InvalidArgument("groupWeight")));
        let err = input.set_group_weight(-2.0).unwrap_err();
        assert!(matches!(err, FeatureError::InvalidArgument("groupWeight")));
        input.set_group_weight(-1.0).unwrap();
        assert_eq!(input.group_weight(), -1.0);
        input.set_group_weight(1e9).unwrap();
        assert_eq!(input.group_weight(), 1e9);
    }

    #[test]
    fn continuity_property_setter() {
        // The RETIRED property: typed round-trip; the raw setter range-checks
        // 0..=2 (§24.7).
        let mut input = PatchFeatureInput::new();
        input
            .set_continuity_value(SurfaceContinuityTypes::TangentSurfaceContinuityType)
            .unwrap();
        assert_eq!(
            input.continuity(),
            SurfaceContinuityTypes::TangentSurfaceContinuityType
        );
        let err = input.set_continuity_value_raw(3).unwrap_err();
        assert!(matches!(err, FeatureError::EnumOutOfRange("continuity")));
        let err = input.set_group_continuity_raw(-1).unwrap_err();
        assert!(matches!(
            err,
            FeatureError::EnumOutOfRange("groupContinuity")
        ));
        input
            .set_group_continuity(SurfaceContinuityTypes::CurvatureSurfaceContinuityType)
            .unwrap();
        assert_eq!(
            input.group_continuity(),
            SurfaceContinuityTypes::CurvatureSurfaceContinuityType
        );
    }

    #[test]
    fn set_continuity_input_checks() {
        // §5.2 check order: null/empty continuity, then the length
        // mismatches, then the value walk.
        let mut input = PatchFeatureInput::new();
        let err = input.set_continuity(None, None, None).unwrap_err();
        assert!(matches!(err, FeatureError::NullArgument("continuity")));
        let err = input
            .set_continuity(Some(Vec::new()), Some(vec![0.5]), Some(vec![false]))
            .unwrap_err();
        assert!(matches!(err, FeatureError::InvalidArgument("continuity")));
        let err = input
            .set_continuity(Some(vec![1, 2]), Some(vec![0.5]), Some(vec![false]))
            .unwrap_err();
        assert!(matches!(err, FeatureError::InvalidArgument("weight")));
        let err = input
            .set_continuity(Some(vec![1, 2]), Some(vec![0.5, 0.5]), None)
            .unwrap_err();
        assert!(matches!(
            err,
            FeatureError::InvalidArgument("isContinuityDirectionFlipped")
        ));
        let err = input
            .set_continuity(Some(vec![3]), Some(vec![0.5]), Some(vec![false]))
            .unwrap_err();
        assert!(matches!(err, FeatureError::EnumOutOfRange("continuity")));
        let err = input
            .set_continuity(Some(vec![1]), Some(vec![-2.0]), Some(vec![false]))
            .unwrap_err();
        assert!(matches!(err, FeatureError::InvalidArgument("weight")));
        // -1.0 and 0.0 are accepted weights (§5.2).
        assert!(
            input
                .set_continuity(
                    Some(vec![1, 0]),
                    Some(vec![-1.0, 0.0]),
                    Some(vec![true, false])
                )
                .unwrap()
        );
        assert_eq!(input.continuity_values(), &[1, 0]);
        assert_eq!(input.continuity_weights(), &[-1.0, 0.0]);
        assert_eq!(input.continuity_flipped(), &[true, false]);
        // A successful setContinuity cleared the grouping (§22.1 fixtures).
        assert!(!input.is_group_edges());
    }

    #[test]
    fn interior_rails_and_points() {
        // §5.2: the collection stores; null clears; nested groups model.
        let mut input = PatchFeatureInput::new();
        let points = vec![
            PatchInteriorEntity::SketchPoint(SketchPointId(ComponentId::NULL, 1)),
            PatchInteriorEntity::Collection(vec![PatchInteriorEntity::BRepEdge(EdgeId::new(2))]),
            PatchInteriorEntity::ConstructionPoint(ConstructionPointId(ComponentId::NULL, 3)),
        ];
        input.set_interior_rails_and_points(Some(points.clone()));
        assert_eq!(input.interior_rails_and_points(), Some(points.as_slice()));
        input.set_interior_rails_and_points(None);
        assert!(input.interior_rails_and_points().is_none());
    }

    #[test]
    fn add_stores_state_parametric() {
        // §5.2 + §6.3: the parametric feature stores its state; the readbacks
        // report it.
        let mut comp = Component::new();
        let input = PatchFeatures::new(&Component::new())
            .create_input(curve(), FeatureOperations::NewBodyFeatureOperation)
            .unwrap();
        let id = add_patch(&mut comp, &input).unwrap();
        comp.roll_to(id).unwrap();
        let feature = PatchFeatures::new(&comp).item(0).unwrap();
        assert_eq!(feature.id(), id);
        assert_eq!(feature.boundary_curve().unwrap(), Some(vec![curve()]));
        assert_eq!(feature.operation(), Some(3));
        assert_eq!(
            feature.continuity(),
            Some(SurfaceContinuityTypes::ConnectedSurfaceContinuityType)
        );
        assert_eq!(feature.is_group_edges(), Some(true));
        assert_eq!(feature.group_weight(), Some(0.5));
        assert_eq!(PatchFeatures::new(&Component::new()).count(), 0);
    }

    #[test]
    fn add_no_role_parameters() {
        // CF-136: §5.2 names no ModelParameter property and §24.6 has no patch
        // row — the family allocates no role parameters on either design kind.
        let mut comp = Component::new();
        let input = PatchFeatures::new(&Component::new())
            .create_input(curve(), FeatureOperations::NewBodyFeatureOperation)
            .unwrap();
        let id = add_patch(&mut comp, &input).unwrap();
        assert!(comp.feature(id).unwrap().parameters().is_empty());
        let mut comp = Component::new_direct();
        let input = PatchFeatures::new(&Component::new())
            .create_input(curve(), FeatureOperations::NewBodyFeatureOperation)
            .unwrap();
        let id = add_patch(&mut comp, &input).unwrap();
        assert!(comp.feature(id).unwrap().parameters().is_empty());
    }

    #[test]
    fn add_direct_design_state_null() {
        // §6.3 state pattern: a direct feature has no state (the readbacks are
        // null), and the gated setters fail (no timeline object, §1.6).
        let mut comp = Component::new_direct();
        let input = PatchFeatures::new(&Component::new())
            .create_input(curve(), FeatureOperations::NewBodyFeatureOperation)
            .unwrap();
        let id = add_patch(&mut comp, &input).unwrap();
        let feature = PatchFeature::new(&comp, id);
        assert!(feature.boundary_curve().unwrap().is_none());
        assert!(feature.operation().is_none());
        assert!(feature.is_group_edges().is_none());
        assert!(feature.group_weight().is_none());
        assert!(feature.get_continuity().unwrap().is_none());
        let err = PatchFeature::set_is_group_edges(&mut comp, id, false).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    }

    #[test]
    fn gated_setters_need_rollback() {
        // §1.6/§21.1d: the marker is at the end — every gated member fails
        // with code 3; after the roll they store.
        let mut comp = Component::new();
        let input = PatchFeatures::new(&Component::new())
            .create_input(curve(), FeatureOperations::NewBodyFeatureOperation)
            .unwrap();
        let id = add_patch(&mut comp, &input).unwrap();
        let err = PatchFeature::set_boundary_curve(
            &mut comp,
            id,
            Some(PatchBoundaryCurve::SketchCurve(sketch_curve())),
        )
        .unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        let err = PatchFeature::set_group_weight(&mut comp, id, 0.25).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        let err = PatchFeature::set_group_continuity(
            &mut comp,
            id,
            SurfaceContinuityTypes::TangentSurfaceContinuityType,
        )
        .unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        let err = PatchFeature::set_interior_rails_and_points(&mut comp, id, None).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        let err = PatchFeature::set_is_group_edges(&mut comp, id, false).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        let err = PatchFeature::set_group_is_continuity_direction_flipped(&mut comp, id, true)
            .unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        let err = PatchFeature::set_continuity_value(
            &mut comp,
            id,
            SurfaceContinuityTypes::TangentSurfaceContinuityType,
        )
        .unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        let err = PatchFeature::set_continuity(
            &mut comp,
            id,
            Some(vec![1]),
            Some(vec![0.5]),
            Some(vec![false]),
        )
        .unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);

        // Roll the marker to the feature: the setters store.
        comp.roll_to(id).unwrap();
        PatchFeature::set_boundary_curve(
            &mut comp,
            id,
            Some(PatchBoundaryCurve::SketchCurve(sketch_curve())),
        )
        .unwrap();
        PatchFeature::set_group_weight(&mut comp, id, 0.25).unwrap();
        PatchFeature::set_group_continuity(
            &mut comp,
            id,
            SurfaceContinuityTypes::TangentSurfaceContinuityType,
        )
        .unwrap();
        PatchFeature::set_is_group_edges(&mut comp, id, false).unwrap();
        PatchFeature::set_group_is_continuity_direction_flipped(&mut comp, id, true).unwrap();
        PatchFeature::set_continuity_value(
            &mut comp,
            id,
            SurfaceContinuityTypes::CurvatureSurfaceContinuityType,
        )
        .unwrap();
        let feature = PatchFeatures::new(&comp).item(0).unwrap();
        assert_eq!(
            feature.boundary_curve().unwrap(),
            Some(vec![PatchBoundaryCurve::SketchCurve(sketch_curve())])
        );
        assert_eq!(feature.group_weight(), Some(0.25));
        assert_eq!(
            feature.group_continuity(),
            Some(SurfaceContinuityTypes::TangentSurfaceContinuityType)
        );
        assert!(!feature.is_group_edges().unwrap());
        assert!(feature.group_is_continuity_direction_flipped().unwrap());
        assert_eq!(
            feature.continuity(),
            Some(SurfaceContinuityTypes::CurvatureSurfaceContinuityType)
        );
    }

    #[test]
    fn feature_set_continuity_gate_first() {
        // §5.2 ordering: the gate runs first — an invalid array fails with the
        // gate's code 3 before the input-setter checks even run; after the
        // roll the input-setter checks apply.
        let mut comp = Component::new();
        let input = PatchFeatures::new(&Component::new())
            .create_input(curve(), FeatureOperations::NewBodyFeatureOperation)
            .unwrap();
        let id = add_patch(&mut comp, &input).unwrap();
        let err = PatchFeature::set_continuity(&mut comp, id, None, None, None).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        comp.roll_to(id).unwrap();
        let err = PatchFeature::set_continuity(&mut comp, id, None, None, None).unwrap_err();
        assert!(matches!(err, FeatureError::NullArgument("continuity")));
        let err = PatchFeature::set_continuity(
            &mut comp,
            id,
            Some(vec![1, 2]),
            Some(vec![0.5]),
            Some(vec![false]),
        )
        .unwrap_err();
        assert!(matches!(err, FeatureError::InvalidArgument("weight")));
        assert!(
            PatchFeature::set_continuity(
                &mut comp,
                id,
                Some(vec![1, 2]),
                Some(vec![0.5, 0.5]),
                Some(vec![false, true])
            )
            .unwrap()
        );
        let feature = PatchFeatures::new(&comp).item(0).unwrap();
        assert_eq!(
            feature.get_continuity().unwrap(),
            Some((&[1, 2][..], &[0.5, 0.5][..], &[false, true][..]))
        );
    }

    #[test]
    fn feature_set_continuity_clears_grouping() {
        // §22.1 fixtures: a successful setContinuity cleared the grouping —
        // the feature readback reports it even though the input set
        // isGroupEdges true at create time.
        let mut comp = Component::new();
        let input = PatchFeatures::new(&Component::new())
            .create_input(curve(), FeatureOperations::NewBodyFeatureOperation)
            .unwrap();
        let id = add_patch(&mut comp, &input).unwrap();
        comp.roll_to(id).unwrap();
        assert_eq!(PatchFeature::new(&comp, id).is_group_edges(), Some(true));
        PatchFeature::set_continuity(
            &mut comp,
            id,
            Some(vec![1]),
            Some(vec![0.5]),
            Some(vec![false]),
        )
        .unwrap();
        let feature = PatchFeatures::new(&comp).item(0).unwrap();
        assert!(!feature.is_group_edges().unwrap());
    }

    #[test]
    fn feature_group_weight_value_check_after_gate() {
        // §1.6 ordering: gate first, then the input setter's value check.
        let mut comp = Component::new();
        let input = PatchFeatures::new(&Component::new())
            .create_input(curve(), FeatureOperations::NewBodyFeatureOperation)
            .unwrap();
        let id = add_patch(&mut comp, &input).unwrap();
        comp.roll_to(id).unwrap();
        let err = PatchFeature::set_group_weight(&mut comp, id, 0.0).unwrap_err();
        assert!(matches!(err, FeatureError::InvalidArgument("groupWeight")));
        PatchFeature::set_group_weight(&mut comp, id, -1.0).unwrap();
        assert_eq!(PatchFeature::new(&comp, id).group_weight(), Some(-1.0));
        // The groupContinuity raw range check runs after the gate too.
        let err = PatchFeature::set_group_continuity_raw(&mut comp, id, 7).unwrap_err();
        assert!(matches!(
            err,
            FeatureError::EnumOutOfRange("groupContinuity")
        ));
    }

    #[test]
    fn interior_rails_state_gated() {
        // §5.2: interiorRailsAndPoints stores and reads back state-gated.
        let mut comp = Component::new();
        let mut input = PatchFeatures::new(&Component::new())
            .create_input(curve(), FeatureOperations::NewBodyFeatureOperation)
            .unwrap();
        input.set_interior_rails_and_points(Some(vec![PatchInteriorEntity::SketchPoint(
            SketchPointId(ComponentId::NULL, 0),
        )]));
        let id = add_patch(&mut comp, &input).unwrap();
        let feature = PatchFeatures::new(&comp).item(0).unwrap();
        assert_eq!(
            feature.interior_rails_and_points(),
            Some(
                &[PatchInteriorEntity::SketchPoint(SketchPointId(
                    ComponentId::NULL,
                    0
                ))][..]
            )
        );
        // The gated setter replaces it after the roll.
        comp.roll_to(id).unwrap();
        PatchFeature::set_interior_rails_and_points(&mut comp, id, None).unwrap();
        let feature = PatchFeatures::new(&comp).item(0).unwrap();
        assert!(feature.interior_rails_and_points().is_none());
    }

    #[test]
    fn item_by_name_and_default_name() {
        // The display name is "SurfacePatch" with the per-class running
        // number appended.
        let mut comp = Component::new();
        let input = PatchFeatures::new(&Component::new())
            .create_input(curve(), FeatureOperations::NewBodyFeatureOperation)
            .unwrap();
        add_patch(&mut comp, &input).unwrap();
        let input2 = PatchFeatures::new(&Component::new())
            .create_input(
                closed_path(),
                FeatureOperations::NewComponentFeatureOperation,
            )
            .unwrap();
        add_patch(&mut comp, &input2).unwrap();
        let collection = PatchFeatures::new(&comp);
        assert_eq!(collection.count(), 2);
        let first = collection.item(0).unwrap();
        assert_eq!(first.feature().unwrap().name(), "SurfacePatch1");
        assert!(collection.item_by_name("SurfacePatch1").is_some());
        assert!(collection.item_by_name("SurfacePatch2").is_some());
        assert!(collection.item_by_name("Nope").is_none());
        assert!(collection.item(2).is_err());
    }

    #[test]
    fn a_creation_occurrence_a_remove_has_removed_is_refused() {
        // §3.5: a creation occurrence an active Remove has removed is absent
        // from the end of the Remove onward, so add refuses it (code 3);
        // rolled back before the Remove it is a context again.
        let mut comp = Component::new();
        let occurrence = comp.allocate_occurrence();
        let remove = crate::direct_edit::add_remove(
            &mut comp,
            Some(crate::direct_edit::RemoveItem::Occurrence(occurrence)),
        )
        .unwrap();
        let mut input = PatchFeatures::new(&Component::new())
            .create_input(curve(), FeatureOperations::NewBodyFeatureOperation)
            .unwrap();
        input.set_creation_occurrence(Some(occurrence));
        let err = add_patch(&mut comp, &input).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        comp.roll_to(remove).unwrap();
        assert!(add_patch(&mut comp, &input).is_ok());
    }
}
