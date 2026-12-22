//! `web.rs`: the web family model (M-Z §20, the sibling of Rib §9.2).
//!
//! `WebFeatures` / `WebFeature` / `WebFeatureInput` (M-Z §20). The settled
//! contracts:
//!
//! - The collection factory is `createInput(curves: SketchCurve[], thickness:
//!   ValueInput, targetBody: BRepBody)` (§20). `curves` may describe **several**
//!   chains: consecutive curves that meet end to end form one chain and the
//!   first curve that does not meet the previous one begins the next chain,
//!   each chain producing its own web (§20, §22.1). The chain grouping is a
//!   kernel property — the model stores the curve array as given (the unstitch
//!   CF-188 precedent); `UNCERTAIN.md` CF-197.
//! - `isExtended` (extra property vs Rib): extends the profile past the ends
//!   of the curves to the nearest faces of the target body. **Default true** on
//!   the input (§20, §21.1a constructor); RW on the feature, the
//!   setter needs the roll-to (§21.1d).
//! - `isFlipped` selects which of the two sides of the profile (measured
//!   against the sketch-plane normal) the web grows toward; false is the
//!   default side (§20). **No `draftPullDirection` and no
//!   `isDraftDirectionFlipped`** on the input or the feature: the web sweep
//!   derives its direction from profile-local −Z, reversed by the flip flag
//!   (§20, §22.1 line 2130).
//! - Shared with Rib (§20): thickness, isSymmetric (default true),
//!   isThicknessFromTop (default false), extentType / setToNextExtent /
//!   setDistanceExtent / depth (extent default **ToNext**), draftAngle
//!   (default 0), filletRadius (default 0), targetBody, targetBaseFeature,
//!   creationOccurrence, nativeObject, createForAssemblyContext.
//! - `RibWebExtentTypes` (enum table line 233): `ToNextRibWebExtentType=0`,
//!   `DistanceRibWebExtentType=1`.
//! - The §21.1a constructor sets isSymmetric true, isFlipped
//!   false, isExtended true and depth/draft/fillet 0. The draft and fillet
//!   "0" is modelled as **unset** (`None`): the §22.1 getters treat an
//!   essentially-zero value as null, so unset and 0 read back the same.
//!   `UNCERTAIN.md` CF-199.
//! - **Zero-to-null draft/fillet getters** (§22.1 line 2130): the draft-angle
//!   and fillet-radius getters test the stored numeric value on every read; a
//!   missing value or |value| < 1e-8 (the essentially-zero test) returns
//!   null; a nonzero value without a usable wrapper
//!   raises code 2. The code-2 wrapper path is unreachable in the model (an
//!   expression draft reads back as its stored value); `UNCERTAIN.md` CF-199.
//!   The reuse of `circular_pattern::essentially_zero` (|v| < 1e-8, exactly
//!   1e-8 is **not** zero) is the shared threshold.
//! - Feature-side gates (§21.1d line 1860): **exactly seven** `WebFeature`
//!   members — `curves`, `isExtended`, `isFlipped`,
//!   `isSymmetric`, `isThicknessFromTop`,
//!   `setDistanceExtent`, `setToNextExtent`. There are
//!   **no** gated `WebFeatureInput` members (§21.1d lists feature-side only),
//!   so the input setters run ungated. The feature `thickness` / `depth` /
//!   `draftAngle` / `filletRadius` / `extentType` are single read-only members
//!   (§25): `thickness` resolves to its `ModelParameter` (editing it needs no
//!   roll-back, §24.6).
//! - The family allocates **four provisional role parameters** (§21.3 lines
//!   1883-1884: the persisted web feature derives from the rib feature, whose
//!   fields include `rThickness`, `rDepth`, `rDraftAngle`, `rFilletRadius`;
//!   §24.6 has no Web row — the roles follow the thicken `rThickness`/CF-151
//!   precedent): `UNCERTAIN.md` CF-196.
//! - `targetBaseFeature` (§25 input RW, feature table silent): stored with a
//!   public input getter/setter; the target-base-feature check (line 138,
//!   Web **is** in that family list) is not modelled at `add` (the stitch
//!   store-only precedent, CF-20). The `WebFeatureInput` member listing has a
//!   gap exactly where `targetBaseFeature` belongs (as the RibFeatureInput
//!   listing does): it is **not** a listed member in either family, so it is modelled as
//!   a plain stored field; `UNCERTAIN.md` CF-198 (the CF-191 precedent).
//! - Web is **proxyable** automatically: `FeatureClass::is_proxyable` excludes
//!   only Box/Cylinder/Coil/CopyPasteBodies/CutPasteBodies/Form, and §25 lists
//!   `nativeObject`/`createForAssemblyContext` on WebFeature — no code change.
//! - Line 1968: Revolve, Rib, RuledSurface and Web have a direct branch (the
//!   helper builds the non-parametric request). The direct
//!   design gets no timeline node and no stored state (§6.3).
//! - The default-name key is not in the §23.3 table: the model follows the
//!   Revolve precedent (`FeatureWeb` / display "Web"); `UNCERTAIN.md` CF-195.

use cw_topology::BodyId;

use crate::assembly::OccurrenceId;
use crate::circular_pattern::essentially_zero;
use crate::component::Component;
use crate::error::{FeatureError, record_feature_error};
use crate::extent::ValueInput;
use crate::feature::{Feature, FeatureClass, FeatureId};
use crate::loft::SketchCurveId;
use crate::parameter::ModelParameter;

// ---------------------------------------------------------------------------
// The RibWebExtentTypes enum (M-Z §20, enum table line 233)
// ---------------------------------------------------------------------------

/// The `RibWebExtentTypes` enum (M-Z §20, line 233): how far a web/rib
/// extends past its profile.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub enum RibWebExtentTypes {
    /// Extends to the next face of the target body (the default, §20).
    #[default]
    ToNextRibWebExtentType = 0,
    /// Extends by a fixed distance (`setDistanceExtent`, §20).
    DistanceRibWebExtentType = 1,
}

impl RibWebExtentTypes {
    /// The numeric value the API reports.
    #[must_use]
    pub const fn api_value(self) -> i32 {
        self as i32
    }

    /// Builds the enum from the raw API integer; out of range gives `None`.
    #[must_use]
    pub const fn from_api_value(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::ToNextRibWebExtentType),
            1 => Some(Self::DistanceRibWebExtentType),
            _ => None,
        }
    }

    /// The shared range check: every value in 0..=1 is in range (§24.7 general
    /// rule for enum setters).
    #[must_use]
    pub const fn in_range(value: i32) -> bool {
        matches!(value, 0 | 1)
    }
}

// ---------------------------------------------------------------------------
// The provisional web roles (§21.3, CF-196)
// ---------------------------------------------------------------------------

/// The provisional role parameters the web family allocates, in the §24.6
/// source order: the persisted web feature (derived from the rib feature,
/// §21.3 lines 1883-1884) carries `rThickness`, `rDepth`, `rDraftAngle` and
/// `rFilletRadius`. §24.6 has no Web row, so the roles follow the thicken
/// `rThickness`/CF-151 precedent (capture item, `UNCERTAIN.md` CF-196).
const WEB_ROLES: &[&str] = &["rThickness", "rDepth", "rDraftAngle", "rFilletRadius"];

// ---------------------------------------------------------------------------
// The input object (§20)
// ---------------------------------------------------------------------------

/// The `WebFeatureInput` request object (§20).
///
/// The `extentType` and `depth` members are read-only on the input (§25): they
/// change only through `setToNextExtent` / `setDistanceExtent`. The
/// `targetBaseFeature` and `creationOccurrence` members are input-only (the
/// §25 feature table lists neither).
#[derive(Clone, Debug)]
pub struct WebFeatureInput {
    curves: Vec<SketchCurveId>,
    thickness: Option<ValueInput>,
    is_symmetric: bool,
    is_thickness_from_top: bool,
    is_extended: bool,
    is_flipped: bool,
    extent_type: RibWebExtentTypes,
    depth: Option<ValueInput>,
    draft_angle: Option<ValueInput>,
    fillet_radius: Option<ValueInput>,
    target_body: Option<BodyId>,
    target_base_feature: Option<FeatureId>,
    creation_occurrence: Option<OccurrenceId>,
}

impl Default for WebFeatureInput {
    fn default() -> Self {
        Self::new()
    }
}

impl WebFeatureInput {
    /// A fresh input: isSymmetric **true**, isFlipped **false**, isExtended
    /// **true**, isThicknessFromTop **false**, extent **ToNext**, no depth /
    /// draft / fillet (the §21.1a constructor sets depth/draft/
    /// fillet 0, modelled as unset — CF-199), no target body, no target base
    /// feature, no creation occurrence.
    #[must_use]
    pub fn new() -> Self {
        Self {
            curves: Vec::new(),
            thickness: None,
            is_symmetric: true,
            is_thickness_from_top: false,
            is_extended: true,
            is_flipped: false,
            extent_type: RibWebExtentTypes::ToNextRibWebExtentType,
            depth: None,
            draft_angle: None,
            fillet_radius: None,
            target_body: None,
            target_base_feature: None,
            creation_occurrence: None,
        }
    }

    /// `curves` (get, §20): the sketch curves, in order. Consecutive curves
    /// that meet end to end form one chain (§20); the grouping is a kernel
    /// property (CF-197).
    #[must_use]
    pub fn curves(&self) -> &[SketchCurveId] {
        &self.curves
    }

    /// `curves` (set, §20): a null list fails with code 3 (§24.7 general
    /// rule). No value filter: the chain grouping is a kernel property
    /// (CF-197), so any array is stored.
    ///
    /// # Errors
    /// Code 3 for a null curve list (§24.7).
    pub fn set_curves(&mut self, curves: Option<Vec<SketchCurveId>>) -> Result<(), FeatureError> {
        let Some(curves) = curves else {
            return Err(FeatureError::NullArgument("curves"));
        };
        self.curves = curves;
        Ok(())
    }

    /// `thickness` (get, §20): null until a successful set or `createInput`.
    #[must_use]
    pub const fn thickness(&self) -> Option<&ValueInput> {
        self.thickness.as_ref()
    }

    /// `thickness` (set, §20): a null ValueInput fails with code 3; no range
    /// or unit check happens at set time (§24.7 general rule).
    ///
    /// # Errors
    /// Code 3 for a null thickness (§24.7).
    pub fn set_thickness(&mut self, thickness: Option<ValueInput>) -> Result<(), FeatureError> {
        let Some(thickness) = thickness else {
            return Err(FeatureError::NullArgument("thickness"));
        };
        self.thickness = Some(thickness);
        Ok(())
    }

    /// `isSymmetric` (get, §20): **true** by default (§21.1a).
    #[must_use]
    pub const fn is_symmetric(&self) -> bool {
        self.is_symmetric
    }

    /// `isSymmetric` (set, §20).
    pub const fn set_is_symmetric(&mut self, symmetric: bool) {
        self.is_symmetric = symmetric;
    }

    /// `isThicknessFromTop` (get, §20): **false** by default (§21.1a).
    #[must_use]
    pub const fn is_thickness_from_top(&self) -> bool {
        self.is_thickness_from_top
    }

    /// `isThicknessFromTop` (set, §20).
    pub const fn set_is_thickness_from_top(&mut self, from_top: bool) {
        self.is_thickness_from_top = from_top;
    }

    /// `isExtended` (get, §20): **true** by default (§21.1a).
    #[must_use]
    pub const fn is_extended(&self) -> bool {
        self.is_extended
    }

    /// `isExtended` (set, §20).
    pub const fn set_is_extended(&mut self, extended: bool) {
        self.is_extended = extended;
    }

    /// `isFlipped` (get, §20): **false** by default (§21.1a); true grows the
    /// web toward the opposite side of the sketch-plane normal.
    #[must_use]
    pub const fn is_flipped(&self) -> bool {
        self.is_flipped
    }

    /// `isFlipped` (set, §20).
    pub const fn set_is_flipped(&mut self, flipped: bool) {
        self.is_flipped = flipped;
    }

    /// `extentType` (get, §20): read-only on the input (§25); default
    /// `ToNextRibWebExtentType`. It changes only through `setToNextExtent` /
    /// `setDistanceExtent`.
    #[must_use]
    pub const fn extent_type(&self) -> RibWebExtentTypes {
        self.extent_type
    }

    /// `depth` (get, §20): read-only on the input (§25); null until a
    /// successful `setDistanceExtent`. Null again after `setToNextExtent`.
    #[must_use]
    pub const fn depth(&self) -> Option<&ValueInput> {
        self.depth.as_ref()
    }

    /// `draftAngle` (get, §20): null until a successful set (the constructor's
    /// "0" is modelled as unset — CF-199).
    #[must_use]
    pub const fn draft_angle(&self) -> Option<&ValueInput> {
        self.draft_angle.as_ref()
    }

    /// `draftAngle` (set, §20): a null ValueInput fails with code 3; no range
    /// check at set time (§24.7 general rule — the compute-time checks apply).
    ///
    /// # Errors
    /// Code 3 for a null draft angle (§24.7).
    pub fn set_draft_angle(&mut self, draft: Option<ValueInput>) -> Result<(), FeatureError> {
        let Some(draft) = draft else {
            return Err(FeatureError::NullArgument("draftAngle"));
        };
        self.draft_angle = Some(draft);
        Ok(())
    }

    /// `filletRadius` (get, §20): null until a successful set (the
    /// constructor's "0" is modelled as unset — CF-199).
    #[must_use]
    pub const fn fillet_radius(&self) -> Option<&ValueInput> {
        self.fillet_radius.as_ref()
    }

    /// `filletRadius` (set, §20): a null ValueInput fails with code 3; no range
    /// check at set time (§24.7 general rule).
    ///
    /// # Errors
    /// Code 3 for a null fillet radius (§24.7).
    pub fn set_fillet_radius(&mut self, radius: Option<ValueInput>) -> Result<(), FeatureError> {
        let Some(radius) = radius else {
            return Err(FeatureError::NullArgument("filletRadius"));
        };
        self.fillet_radius = Some(radius);
        Ok(())
    }

    /// `targetBody` (get, §20): null until a successful set or `createInput`.
    #[must_use]
    pub const fn target_body(&self) -> Option<BodyId> {
        self.target_body
    }

    /// `targetBody` (set, §20): a null body fails with code 3 (`createInput`
    /// requires the target body, §20). The null rejection is the modelled
    /// reading (CF-200).
    ///
    /// # Errors
    /// Code 3 for a null target body (§24.7).
    pub fn set_target_body(&mut self, body: Option<BodyId>) -> Result<(), FeatureError> {
        let Some(body) = body else {
            return Err(FeatureError::NullArgument("targetBody"));
        };
        self.target_body = Some(body);
        Ok(())
    }

    /// `targetBaseFeature` (get, §20): null by default; input-only (the §25
    /// feature table does not list it).
    #[must_use]
    pub const fn target_base_feature(&self) -> Option<FeatureId> {
        self.target_base_feature
    }

    /// `targetBaseFeature` (set, §20): stores the reference; null is the
    /// default read-back. The target-base-feature check (line 138) is not
    /// modelled at `add` (CF-20 precedent).
    pub const fn set_target_base_feature(&mut self, feature: Option<FeatureId>) -> bool {
        self.target_base_feature = feature;
        true
    }

    /// `creationOccurrence` (get, §20): null by default; input-only.
    #[must_use]
    pub const fn creation_occurrence(&self) -> Option<OccurrenceId> {
        self.creation_occurrence
    }

    /// `creationOccurrence` (set, §20): stores the reference; null is the
    /// default read-back.
    pub const fn set_creation_occurrence(&mut self, occurrence: Option<OccurrenceId>) -> bool {
        self.creation_occurrence = occurrence;
        true
    }

    /// `setToNextExtent()` (§20 method): extent **ToNext**, depth cleared.
    /// Ungated on the input (§21.1d lists feature-side only).
    pub fn set_to_next_extent(&mut self) {
        self.extent_type = RibWebExtentTypes::ToNextRibWebExtentType;
        self.depth = None;
    }

    /// `setDistanceExtent(distance)` (§20 method): extent **Distance**, depth
    /// set. A null distance fails with code 3 (§24.7 general rule; the null
    /// rejection is the modelled reading, CF-200).
    ///
    /// # Errors
    /// Code 3 for a null distance (§24.7).
    pub fn set_distance_extent(
        &mut self,
        distance: Option<ValueInput>,
    ) -> Result<(), FeatureError> {
        let Some(distance) = distance else {
            return Err(FeatureError::NullArgument("distance"));
        };
        self.extent_type = RibWebExtentTypes::DistanceRibWebExtentType;
        self.depth = Some(distance);
        Ok(())
    }
}

// ---------------------------------------------------------------------------
// The feature state (§6.3 state pattern)
// ---------------------------------------------------------------------------

/// The stored state of a parametric web feature (M-Z §20). Direct features
/// carry no state (§6.3): their state readbacks return null.
#[derive(Clone, Debug)]
pub struct WebState {
    curves: Vec<SketchCurveId>,
    thickness: Option<ValueInput>,
    is_symmetric: bool,
    is_thickness_from_top: bool,
    is_extended: bool,
    is_flipped: bool,
    extent_type: RibWebExtentTypes,
    depth: Option<ValueInput>,
    draft_angle: Option<ValueInput>,
    fillet_radius: Option<ValueInput>,
    target_body: Option<BodyId>,
    /// The role parameters allocated at `add` (the §24.6 source order).
    param_ids: Vec<crate::parameter::ParamId>,
}

impl WebState {
    fn new(input: &WebFeatureInput) -> Self {
        Self {
            curves: input.curves.clone(),
            thickness: input.thickness.clone(),
            is_symmetric: input.is_symmetric,
            is_thickness_from_top: input.is_thickness_from_top,
            is_extended: input.is_extended,
            is_flipped: input.is_flipped,
            extent_type: input.extent_type,
            depth: input.depth.clone(),
            draft_angle: input.draft_angle.clone(),
            fillet_radius: input.fillet_radius.clone(),
            target_body: input.target_body,
            param_ids: Vec::new(),
        }
    }

    /// Sets the role parameters (the `add` path after the allocation).
    pub(crate) fn set_param_ids(&mut self, param_ids: Vec<crate::parameter::ParamId>) {
        self.param_ids = param_ids;
    }

    /// The sketch curves (§20).
    #[must_use]
    pub fn curves(&self) -> &[SketchCurveId] {
        &self.curves
    }

    /// The thickness value the input carried at creation (§20).
    #[must_use]
    pub const fn thickness(&self) -> Option<&ValueInput> {
        self.thickness.as_ref()
    }

    /// The symmetric flag (§20).
    #[must_use]
    pub const fn is_symmetric(&self) -> bool {
        self.is_symmetric
    }

    /// The thickness-from-top flag (§20).
    #[must_use]
    pub const fn is_thickness_from_top(&self) -> bool {
        self.is_thickness_from_top
    }

    /// The extended flag (§20).
    #[must_use]
    pub const fn is_extended(&self) -> bool {
        self.is_extended
    }

    /// The flipped flag (§20).
    #[must_use]
    pub const fn is_flipped(&self) -> bool {
        self.is_flipped
    }

    /// The extent type (§20).
    #[must_use]
    pub const fn extent_type(&self) -> RibWebExtentTypes {
        self.extent_type
    }

    /// The depth value (§20): null while the extent is `ToNext`.
    #[must_use]
    pub const fn depth(&self) -> Option<&ValueInput> {
        self.depth.as_ref()
    }

    /// The draft angle (§20): null while unset (the "0" default, CF-199).
    #[must_use]
    pub const fn draft_angle(&self) -> Option<&ValueInput> {
        self.draft_angle.as_ref()
    }

    /// The fillet radius (§20): null while unset (the "0" default, CF-199).
    #[must_use]
    pub const fn fillet_radius(&self) -> Option<&ValueInput> {
        self.fillet_radius.as_ref()
    }

    /// The target body (§20): input-only (the feature does not expose it).
    #[must_use]
    pub const fn target_body(&self) -> Option<BodyId> {
        self.target_body
    }

    /// Sets the curve array (the gated `curves` setter).
    pub(crate) fn set_curves(&mut self, curves: Vec<SketchCurveId>) {
        self.curves = curves;
    }

    /// Sets the symmetric flag (the gated `isSymmetric` setter).
    pub(crate) fn set_is_symmetric(&mut self, symmetric: bool) {
        self.is_symmetric = symmetric;
    }

    /// Sets the thickness-from-top flag (the gated `isThicknessFromTop`
    /// setter).
    pub(crate) fn set_is_thickness_from_top(&mut self, from_top: bool) {
        self.is_thickness_from_top = from_top;
    }

    /// Sets the extended flag (the gated `isExtended` setter).
    pub(crate) fn set_is_extended(&mut self, extended: bool) {
        self.is_extended = extended;
    }

    /// Sets the flipped flag (the gated `isFlipped` setter).
    pub(crate) fn set_is_flipped(&mut self, flipped: bool) {
        self.is_flipped = flipped;
    }

    /// Sets the extent type and depth together (the gated `setToNextExtent` /
    /// `setDistanceExtent` methods).
    pub(crate) fn set_extent(&mut self, extent_type: RibWebExtentTypes, depth: Option<ValueInput>) {
        self.extent_type = extent_type;
        self.depth = depth;
    }
}

// ---------------------------------------------------------------------------
// The collection view (§20)
// ---------------------------------------------------------------------------

/// The `WebFeatures` collection view (§20).
#[derive(Clone, Copy, Debug)]
pub struct WebFeatures<'a> {
    comp: &'a Component,
}

impl<'a> WebFeatures<'a> {
    /// The collection view of a component.
    #[must_use]
    pub const fn new(comp: &'a Component) -> Self {
        Self { comp }
    }

    /// The Web features in creation order (§20).
    fn live_ids(&self) -> Vec<FeatureId> {
        self.comp
            .iter_creation_order()
            .filter(|f| f.class() == FeatureClass::Web)
            .map(Feature::id)
            .collect()
    }

    /// `item(index)` (§20): index out of range → code 3 (§1.2).
    ///
    /// # Errors
    /// Code 3 for an out-of-range index; code 2 for an empty slot.
    pub fn item(&self, index: usize) -> Result<WebFeature<'a>, FeatureError> {
        let Some(&id) = self.live_ids().get(index) else {
            return Err(FeatureError::BadIndex);
        };
        if self.comp.feature(id).is_none() {
            return Err(FeatureError::EmptySlot);
        }
        Ok(WebFeature::new(self.comp, id))
    }

    /// `count` (§20): the live Web features.
    #[must_use]
    pub fn count(&self) -> usize {
        self.live_ids().len()
    }

    /// `itemByName(name)` (§20): the first exact case-sensitive match in
    /// creation order; an unknown name is `None` without an error (§24.7).
    #[must_use]
    pub fn item_by_name(&self, name: &str) -> Option<WebFeature<'a>> {
        let id = self
            .live_ids()
            .into_iter()
            .find(|id| self.comp.feature(*id).is_some_and(|f| f.name() == name))?;
        Some(WebFeature::new(self.comp, id))
    }

    /// §20 `createInput(curves, thickness, targetBody)`: the three arguments
    /// fill the input.
    #[must_use]
    pub fn create_input(
        curves: Vec<SketchCurveId>,
        thickness: ValueInput,
        target_body: BodyId,
    ) -> WebFeatureInput {
        let mut input = WebFeatureInput::new();
        input.curves = curves;
        input.thickness = Some(thickness);
        input.target_body = Some(target_body);
        input
    }

    /// §20 `createInput` from the raw API: the null checks run in argument
    /// order — curves, then thickness, then targetBody (code 3 each, §24.7
    /// general rule). The target-body null rejection is the modelled reading
    /// (CF-200).
    ///
    /// # Errors
    /// Code 3 for a null curve list, a null thickness or a null target body.
    pub fn create_input_raw(
        curves: Option<Vec<SketchCurveId>>,
        thickness: Option<ValueInput>,
        target_body: Option<BodyId>,
    ) -> Result<WebFeatureInput, FeatureError> {
        let Some(curves) = curves else {
            return Err(FeatureError::NullArgument("curves"));
        };
        let Some(thickness) = thickness else {
            return Err(FeatureError::NullArgument("thickness"));
        };
        let Some(target_body) = target_body else {
            return Err(FeatureError::NullArgument("targetBody"));
        };
        Ok(WebFeatures::create_input(curves, thickness, target_body))
    }
}

// ---------------------------------------------------------------------------
// The add path (§20)
// ---------------------------------------------------------------------------

/// `WebFeatures.add(input)` (§20): creates the web feature.
///
/// # Errors
/// The creation error, recorded in the last-error sink.
pub fn add_web(comp: &mut Component, input: &WebFeatureInput) -> Result<FeatureId, FeatureError> {
    match create_web(comp, input) {
        Ok(id) => Ok(id),
        Err(err) => {
            record_feature_error(&err);
            Err(err)
        }
    }
}

/// The feature creation (§20): no argument checks — the `createInput` path
/// enforces the explicit arguments, and the input itself carries whatever the
/// caller set. The feature is created with the four provisional roles, and the
/// state is stored on parametric designs only.
fn create_web(comp: &mut Component, input: &WebFeatureInput) -> Result<FeatureId, FeatureError> {
    // §3.5: a target body an active Remove has removed is absent (code 3).
    comp.check_body_inputs(&input.target_body)?;
    // §3.5: a creation occurrence an active Remove has removed is absent
    // (code 3).
    comp.check_occurrence_inputs(&input.creation_occurrence)?;
    // The request executes: the provisional role parameters are allocated in
    // the fixed source order. A direct design gets no timeline node (§3.1,
    // line 1968: Web has a direct branch).
    let id = if comp.is_parametric_component() {
        comp.add_feature_with_roles(FeatureClass::Web, WEB_ROLES)
    } else {
        comp.add_feature_without_timeline(FeatureClass::Web, WEB_ROLES)
    };

    // The state is stored on parametric designs only (the §6.3 state
    // pattern): a direct feature has no timeline object, so its state readbacks
    // return null. The role parameters exist on both design kinds (the shared
    // add body allocates them).
    if comp.is_parametric_component() {
        let param_ids: Vec<crate::parameter::ParamId> = match comp.feature(id) {
            Some(f) => f.parameters().to_vec(),
            None => {
                return Err(FeatureError::InternalValidation(
                    "the fresh web feature is not live",
                ));
            }
        };
        let mut state = WebState::new(input);
        state.set_param_ids(param_ids);
        comp.set_web_state(id, state);
    }

    Ok(id)
}

// ---------------------------------------------------------------------------
// The feature view (§20)
// ---------------------------------------------------------------------------

/// The `WebFeature` readback surface (§20).
#[derive(Clone, Copy, Debug)]
pub struct WebFeature<'a> {
    comp: &'a Component,
    feature: FeatureId,
}

impl<'a> WebFeature<'a> {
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

    fn state(&self) -> Option<&'a WebState> {
        self.comp.web_state(self.feature)
    }

    /// The feature parameter with `role`, when the feature carries it. The web
    /// thickness parameter resolves on **both design kinds** (the shared add
    /// body allocates it; ModelParameter edits are not gated, §24.6).
    fn param_by_role(&self, role: &'static str) -> Option<&'a ModelParameter> {
        let feature = self.comp.feature(self.feature)?;
        let pid = feature
            .parameters()
            .iter()
            .copied()
            .find(|pid| self.comp.param(*pid).is_some_and(|p| p.role() == role))?;
        self.comp.param(pid)
    }

    /// `thickness` (§20): the feature's thickness `ModelParameter` (the
    /// provisional `rThickness` role — CF-196). Read-only (§25 property table);
    /// editing through it needs no roll-back (§24.6). Resolves on **both design
    /// kinds** (the shared add body allocates the role).
    #[must_use]
    pub fn thickness(&self) -> Option<&'a ModelParameter> {
        self.param_by_role("rThickness")
    }

    /// `curves` (get, §20): the sketch curves; null for a direct feature
    /// (§6.3). The getter runs no roll-back check (§21.1d lists only the
    /// setter).
    #[must_use]
    pub fn curves(&self) -> Option<&'a [SketchCurveId]> {
        self.state().map(WebState::curves)
    }

    /// `isSymmetric` (get, §20): null for a direct feature (§6.3).
    #[must_use]
    pub fn is_symmetric(&self) -> Option<bool> {
        self.state().map(WebState::is_symmetric)
    }

    /// `isThicknessFromTop` (get, §20): null for a direct feature (§6.3).
    #[must_use]
    pub fn is_thickness_from_top(&self) -> Option<bool> {
        self.state().map(WebState::is_thickness_from_top)
    }

    /// `isExtended` (get, §20): null for a direct feature (§6.3).
    #[must_use]
    pub fn is_extended(&self) -> Option<bool> {
        self.state().map(WebState::is_extended)
    }

    /// `isFlipped` (get, §20): null for a direct feature (§6.3).
    #[must_use]
    pub fn is_flipped(&self) -> Option<bool> {
        self.state().map(WebState::is_flipped)
    }

    /// `extentType` (get, §20): null for a direct feature (§6.3).
    #[must_use]
    pub fn extent_type(&self) -> Option<RibWebExtentTypes> {
        self.state().map(WebState::extent_type)
    }

    /// `depth` (get, §20): null while the extent is `ToNextRibWebExtentType`
    /// (§20: the depth reads only for a distance extent); otherwise the stored
    /// depth. Null for a direct feature (§6.3).
    #[must_use]
    pub fn depth(&self) -> Option<ValueInput> {
        let state = self.state()?;
        if state.extent_type() == RibWebExtentTypes::ToNextRibWebExtentType {
            return None;
        }
        state.depth().cloned()
    }

    /// `draftAngle` (get, §20): the §22.1 line-2130 zero-to-null rule — null
    /// while unset or when the stored value is essentially zero (|v| < 1e-8);
    /// otherwise the stored value. The code-2 "no usable wrapper" path is
    /// unreachable in the model (CF-199). Null for a direct feature (§6.3).
    #[must_use]
    pub fn draft_angle(&self) -> Option<ValueInput> {
        let state = self.state()?;
        let draft = state.draft_angle()?;
        if let Some(real) = draft.as_real()
            && essentially_zero(real)
        {
            return None;
        }
        Some(draft.clone())
    }

    /// `filletRadius` (get, §20): the same §22.1 line-2130 zero-to-null rule as
    /// `draftAngle` (CF-199). Null for a direct feature (§6.3).
    #[must_use]
    pub fn fillet_radius(&self) -> Option<ValueInput> {
        let state = self.state()?;
        let radius = state.fillet_radius()?;
        if let Some(real) = radius.as_real()
            && essentially_zero(real)
        {
            return None;
        }
        Some(radius.clone())
    }

    // -----------------------------------------------------------------------
    // The gated setters (§20): associated functions over the component, the
    // house pattern for feature-side setters (thicken §11.3 precedent).
    // §21.1d gates exactly seven members: `curves`, `isExtended`,
    // `isFlipped`, `isSymmetric`,
    // `isThicknessFromTop`, `setDistanceExtent` and
    // `setToNextExtent`. The argument checks run before the gate
    // (§1.6 precedent).
    // -----------------------------------------------------------------------

    /// `curves` (set [RB], §20): a null list fails with code 3 first (§1.6
    /// precedent), then the roll-back gate (code 3 when not editable), then the
    /// store. No value filter: the chain grouping is a kernel property (CF-197).
    ///
    /// # Errors
    /// Code 3 for a null curve list (§24.7), then for a feature that cannot be
    /// edited (§1.6).
    pub fn set_curves(
        comp: &mut Component,
        feature: FeatureId,
        curves: Option<Vec<SketchCurveId>>,
    ) -> Result<(), FeatureError> {
        let Some(curves) = curves else {
            return Err(FeatureError::NullArgument("curves"));
        };
        comp.rollback_state(feature).check()?;
        if let Some(s) = comp.web_state_mut(feature) {
            s.set_curves(curves);
        }
        Ok(())
    }

    /// `isExtended` (set [RB], §20): the roll-back gate (code 3 when not
    /// editable), then the store.
    ///
    /// # Errors
    /// Code 3 for a feature that cannot be edited (§1.6).
    pub fn set_is_extended(
        comp: &mut Component,
        feature: FeatureId,
        extended: bool,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        if let Some(s) = comp.web_state_mut(feature) {
            s.set_is_extended(extended);
        }
        Ok(())
    }

    /// `isFlipped` (set [RB], §20): the roll-back gate (code 3 when not
    /// editable), then the store.
    ///
    /// # Errors
    /// Code 3 for a feature that cannot be edited (§1.6).
    pub fn set_is_flipped(
        comp: &mut Component,
        feature: FeatureId,
        flipped: bool,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        if let Some(s) = comp.web_state_mut(feature) {
            s.set_is_flipped(flipped);
        }
        Ok(())
    }

    /// `isSymmetric` (set [RB], §20): the roll-back gate (code 3 when not
    /// editable), then the store.
    ///
    /// # Errors
    /// Code 3 for a feature that cannot be edited (§1.6).
    pub fn set_is_symmetric(
        comp: &mut Component,
        feature: FeatureId,
        symmetric: bool,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        if let Some(s) = comp.web_state_mut(feature) {
            s.set_is_symmetric(symmetric);
        }
        Ok(())
    }

    /// `isThicknessFromTop` (set [RB], §20): the roll-back gate (code 3 when
    /// not editable), then the store.
    ///
    /// # Errors
    /// Code 3 for a feature that cannot be edited (§1.6).
    pub fn set_is_thickness_from_top(
        comp: &mut Component,
        feature: FeatureId,
        from_top: bool,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        if let Some(s) = comp.web_state_mut(feature) {
            s.set_is_thickness_from_top(from_top);
        }
        Ok(())
    }

    /// `setDistanceExtent(distance)` (set [RB], §20): a null distance fails
    /// with code 3 first (§1.6 precedent), then the roll-back gate (code 3 when
    /// not editable), then the store — extent **Distance**, depth set. The
    /// `Result<(), FeatureError>` return and the null rejection are the
    /// modelled readings (CF-200).
    ///
    /// # Errors
    /// Code 3 for a null distance (§24.7), then for a feature that cannot be
    /// edited (§1.6).
    pub fn set_distance_extent(
        comp: &mut Component,
        feature: FeatureId,
        distance: Option<ValueInput>,
    ) -> Result<(), FeatureError> {
        let Some(distance) = distance else {
            return Err(FeatureError::NullArgument("distance"));
        };
        comp.rollback_state(feature).check()?;
        if let Some(s) = comp.web_state_mut(feature) {
            s.set_extent(RibWebExtentTypes::DistanceRibWebExtentType, Some(distance));
        }
        Ok(())
    }

    /// `setToNextExtent()` (set [RB], §20): the roll-back gate (code 3 when not
    /// editable), then the store — extent **ToNext**, depth cleared. The
    /// `Result<(), FeatureError>` return is the modelled reading (CF-200).
    ///
    /// # Errors
    /// Code 3 for a feature that cannot be edited (§1.6).
    pub fn set_to_next_extent(
        comp: &mut Component,
        feature: FeatureId,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        if let Some(s) = comp.web_state_mut(feature) {
            s.set_extent(RibWebExtentTypes::ToNextRibWebExtentType, None);
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::component::ComponentId;
    use crate::error::FeatureErrorCode;
    use crate::{Component, add_web};

    fn curve(id: u64) -> SketchCurveId {
        SketchCurveId(ComponentId::NULL, id)
    }

    fn curves() -> Vec<SketchCurveId> {
        vec![curve(1), curve(2)]
    }

    fn thickness() -> ValueInput {
        ValueInput::Real(0.5)
    }

    fn input() -> WebFeatureInput {
        WebFeatures::create_input(curves(), thickness(), BodyId::new(7))
    }

    #[test]
    fn web_feature_class_surface() {
        assert_eq!(FeatureClass::Web.index(), 39);
        assert_eq!(FeatureClass::COUNT, 49);
        assert_eq!(FeatureClass::Web.class_type(), "adsk::fusion::WebFeature");
        // CF-195: the provisional default-name key (Revolve precedent).
        assert_eq!(FeatureClass::Web.default_name_key(), "FeatureWeb");
        // Web carries nativeObject / createForAssemblyContext (§25).
        assert!(FeatureClass::Web.is_proxyable());
        // The provisional roles are allocated by the add path, not by
        // `initial_parameter_roles` (which has no Web arm — CF-196).
        assert!(FeatureClass::Web.initial_parameter_roles().is_empty());
    }

    #[test]
    fn web_input_defaults() {
        // §21.1a constructor: isSymmetric true, isFlipped false,
        // isExtended true; depth/draft/fillet unset (CF-199); extent ToNext.
        let input = WebFeatureInput::new();
        assert!(input.is_symmetric());
        assert!(!input.is_flipped());
        assert!(input.is_extended());
        assert!(!input.is_thickness_from_top());
        assert_eq!(
            input.extent_type(),
            RibWebExtentTypes::ToNextRibWebExtentType
        );
        assert!(input.thickness().is_none());
        assert!(input.depth().is_none());
        assert!(input.draft_angle().is_none());
        assert!(input.fillet_radius().is_none());
        assert!(input.target_body().is_none());
        assert!(input.target_base_feature().is_none());
        assert!(input.creation_occurrence().is_none());
        assert!(input.curves().is_empty());
    }

    #[test]
    fn web_input_setters() {
        let mut input = WebFeatureInput::new();
        // Null rejections run with code 3 (§24.7 general rule).
        assert!(matches!(
            input.set_curves(None),
            Err(FeatureError::NullArgument("curves"))
        ));
        assert!(matches!(
            input.set_thickness(None),
            Err(FeatureError::NullArgument("thickness"))
        ));
        assert!(matches!(
            input.set_draft_angle(None),
            Err(FeatureError::NullArgument("draftAngle"))
        ));
        assert!(matches!(
            input.set_fillet_radius(None),
            Err(FeatureError::NullArgument("filletRadius"))
        ));
        assert!(matches!(
            input.set_target_body(None),
            Err(FeatureError::NullArgument("targetBody"))
        ));
        assert!(matches!(
            input.set_distance_extent(None),
            Err(FeatureError::NullArgument("distance"))
        ));

        input.set_curves(Some(curves())).unwrap();
        input.set_thickness(Some(thickness())).unwrap();
        input.set_draft_angle(Some(ValueInput::Real(3.0))).unwrap();
        input
            .set_fillet_radius(Some(ValueInput::Real(1.5)))
            .unwrap();
        input.set_target_body(Some(BodyId::new(9))).unwrap();
        input.set_is_symmetric(false);
        input.set_is_thickness_from_top(true);
        input.set_is_extended(false);
        input.set_is_flipped(true);
        input.set_target_base_feature(Some(FeatureId(ComponentId::NULL, 0)));
        input.set_creation_occurrence(Some(OccurrenceId::new(ComponentId::NULL, 4)));

        assert_eq!(input.curves(), &[curve(1), curve(2)][..]);
        assert_eq!(input.thickness(), Some(&thickness()));
        assert_eq!(input.draft_angle(), Some(&ValueInput::Real(3.0)));
        assert_eq!(input.fillet_radius(), Some(&ValueInput::Real(1.5)));
        assert_eq!(input.target_body(), Some(BodyId::new(9)));
        assert!(!input.is_symmetric());
        assert!(input.is_thickness_from_top());
        assert!(!input.is_extended());
        assert!(input.is_flipped());
        assert_eq!(
            input.target_base_feature(),
            Some(FeatureId(ComponentId::NULL, 0))
        );
        assert_eq!(
            input.creation_occurrence(),
            Some(OccurrenceId::new(ComponentId::NULL, 4))
        );
    }

    #[test]
    fn web_input_extent_methods() {
        let mut input = WebFeatureInput::new();
        // The default extent is ToNext with no depth.
        assert_eq!(
            input.extent_type(),
            RibWebExtentTypes::ToNextRibWebExtentType
        );
        assert!(input.depth().is_none());

        // setDistanceExtent sets Distance + depth.
        input
            .set_distance_extent(Some(ValueInput::Real(2.0)))
            .unwrap();
        assert_eq!(
            input.extent_type(),
            RibWebExtentTypes::DistanceRibWebExtentType
        );
        assert_eq!(input.depth(), Some(&ValueInput::Real(2.0)));

        // setToNextExtent clears the depth and resets ToNext.
        input.set_to_next_extent();
        assert_eq!(
            input.extent_type(),
            RibWebExtentTypes::ToNextRibWebExtentType
        );
        assert!(input.depth().is_none());
    }

    #[test]
    fn web_create_input_and_raw() {
        // The typed createInput fills the three arguments.
        let input = WebFeatures::create_input(curves(), thickness(), BodyId::new(7));
        assert_eq!(input.curves(), &[curve(1), curve(2)][..]);
        assert_eq!(input.thickness(), Some(&thickness()));
        assert_eq!(input.target_body(), Some(BodyId::new(7)));

        // The raw path null-checks in argument order: curves, thickness,
        // targetBody.
        assert!(matches!(
            WebFeatures::create_input_raw(None, Some(thickness()), Some(BodyId::new(7))),
            Err(FeatureError::NullArgument("curves"))
        ));
        assert!(matches!(
            WebFeatures::create_input_raw(Some(curves()), None, Some(BodyId::new(7))),
            Err(FeatureError::NullArgument("thickness"))
        ));
        assert!(matches!(
            WebFeatures::create_input_raw(Some(curves()), Some(thickness()), None),
            Err(FeatureError::NullArgument("targetBody"))
        ));
        let input =
            WebFeatures::create_input_raw(Some(curves()), Some(thickness()), Some(BodyId::new(7)))
                .unwrap();
        assert_eq!(input.curves(), &[curve(1), curve(2)][..]);
    }

    #[test]
    fn web_add_stores_state() {
        let mut comp = Component::new();
        let id = add_web(&mut comp, &input()).unwrap();
        assert_eq!(comp.feature(id).unwrap().name(), "Web1");

        let view = WebFeatures::new(&comp).item(0).unwrap();
        assert_eq!(view.curves(), Some(&[curve(1), curve(2)][..]));
        assert_eq!(view.is_symmetric(), Some(true));
        assert_eq!(view.is_thickness_from_top(), Some(false));
        assert_eq!(view.is_extended(), Some(true));
        assert_eq!(view.is_flipped(), Some(false));
        assert_eq!(
            view.extent_type(),
            Some(RibWebExtentTypes::ToNextRibWebExtentType)
        );
        // The extent is ToNext: the depth reads null (§20).
        assert_eq!(view.depth(), None);
        // The unset draft/fillet read null (§22.1 zero-to-null, CF-199).
        assert_eq!(view.draft_angle(), None);
        assert_eq!(view.fillet_radius(), None);

        assert_eq!(WebFeatures::new(&comp).count(), 1);
        assert!(WebFeatures::new(&comp).item_by_name("Web1").is_some());
    }

    #[test]
    fn web_direct_feature_carries_no_state() {
        // §6.3 / line 1968: a direct design has no timeline object, so the
        // state readbacks return null.
        let mut comp = Component::new_direct();
        let id = add_web(&mut comp, &input()).unwrap();
        let view = WebFeatures::new(&comp).item(0).unwrap();
        assert!(view.curves().is_none());
        assert!(view.is_symmetric().is_none());
        assert!(view.extent_type().is_none());
        assert!(view.depth().is_none());
        assert!(view.draft_angle().is_none());
        // The thickness role parameter resolves on both design kinds (the
        // shared add body allocates it).
        assert!(view.thickness().is_some());
        let _ = id;
    }

    #[test]
    fn web_thickness_param() {
        let mut comp = Component::new();
        add_web(&mut comp, &input()).unwrap();
        let view = WebFeatures::new(&comp).item(0).unwrap();
        let param = view.thickness().expect("the rThickness parameter");
        assert_eq!(param.role(), "rThickness");
    }

    #[test]
    fn web_draft_and_fillet_zero_to_null() {
        let mut comp = Component::new();
        let mut input_zero = input();
        // An essentially-zero draft/fillet reads null (§22.1, CF-199).
        input_zero
            .set_draft_angle(Some(ValueInput::Real(0.0)))
            .unwrap();
        input_zero
            .set_fillet_radius(Some(ValueInput::Real(1e-9)))
            .unwrap();
        add_web(&mut comp, &input_zero).unwrap();
        let view = WebFeatures::new(&comp).item(0).unwrap();
        assert_eq!(view.draft_angle(), None);
        assert_eq!(view.fillet_radius(), None);

        // A nonzero draft/fillet reads back its value. Exactly 1e-8 is **not**
        // zero (the essentially-zero threshold).
        let mut comp2 = Component::new();
        let mut input_nonzero = input();
        input_nonzero
            .set_draft_angle(Some(ValueInput::Real(5.0)))
            .unwrap();
        input_nonzero
            .set_fillet_radius(Some(ValueInput::Real(1e-8)))
            .unwrap();
        add_web(&mut comp2, &input_nonzero).unwrap();
        let view2 = WebFeatures::new(&comp2).item(0).unwrap();
        assert_eq!(view2.draft_angle(), Some(ValueInput::Real(5.0)));
        assert_eq!(view2.fillet_radius(), Some(ValueInput::Real(1e-8)));
    }

    #[test]
    fn web_depth_reads_for_distance_extent() {
        let mut comp = Component::new();
        let mut input = input();
        input
            .set_distance_extent(Some(ValueInput::Real(2.0)))
            .unwrap();
        add_web(&mut comp, &input).unwrap();
        let view = WebFeatures::new(&comp).item(0).unwrap();
        assert_eq!(
            view.extent_type(),
            Some(RibWebExtentTypes::DistanceRibWebExtentType)
        );
        assert_eq!(view.depth(), Some(ValueInput::Real(2.0)));
    }

    #[test]
    fn web_gated_setters_need_rollback() {
        // §1.6/§21.1d: the marker is at the end — the feature is not rolled
        // back, so the seven gated members fail with code 3.
        let mut comp = Component::new();
        let id = add_web(&mut comp, &input()).unwrap();
        let err = WebFeature::set_curves(&mut comp, id, Some(curves())).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        let err = WebFeature::set_is_extended(&mut comp, id, false).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        let err = WebFeature::set_is_flipped(&mut comp, id, true).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        let err = WebFeature::set_is_symmetric(&mut comp, id, false).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        let err = WebFeature::set_is_thickness_from_top(&mut comp, id, true).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        let err = WebFeature::set_distance_extent(&mut comp, id, Some(thickness())).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        let err = WebFeature::set_to_next_extent(&mut comp, id).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);

        // The null check runs before the gate (§1.6 precedent).
        let err = WebFeature::set_curves(&mut comp, id, None).unwrap_err();
        assert!(matches!(err, FeatureError::NullArgument("curves")));
        let err = WebFeature::set_distance_extent(&mut comp, id, None).unwrap_err();
        assert!(matches!(err, FeatureError::NullArgument("distance")));

        // Roll the marker to the feature: the setters store.
        comp.roll_to(id).unwrap();
        WebFeature::set_curves(&mut comp, id, Some(vec![curve(9)])).unwrap();
        assert_eq!(
            WebFeatures::new(&comp).item(0).unwrap().curves(),
            Some(&[curve(9)][..])
        );
        WebFeature::set_is_extended(&mut comp, id, false).unwrap();
        assert_eq!(
            WebFeatures::new(&comp).item(0).unwrap().is_extended(),
            Some(false)
        );
        WebFeature::set_is_flipped(&mut comp, id, true).unwrap();
        assert_eq!(
            WebFeatures::new(&comp).item(0).unwrap().is_flipped(),
            Some(true)
        );
        WebFeature::set_is_symmetric(&mut comp, id, false).unwrap();
        assert_eq!(
            WebFeatures::new(&comp).item(0).unwrap().is_symmetric(),
            Some(false)
        );
        WebFeature::set_is_thickness_from_top(&mut comp, id, true).unwrap();
        assert_eq!(
            WebFeatures::new(&comp)
                .item(0)
                .unwrap()
                .is_thickness_from_top(),
            Some(true)
        );
        WebFeature::set_distance_extent(&mut comp, id, Some(ValueInput::Real(3.0))).unwrap();
        let view = WebFeatures::new(&comp).item(0).unwrap();
        assert_eq!(
            view.extent_type(),
            Some(RibWebExtentTypes::DistanceRibWebExtentType)
        );
        assert_eq!(view.depth(), Some(ValueInput::Real(3.0)));
        WebFeature::set_to_next_extent(&mut comp, id).unwrap();
        let view = WebFeatures::new(&comp).item(0).unwrap();
        assert_eq!(
            view.extent_type(),
            Some(RibWebExtentTypes::ToNextRibWebExtentType)
        );
        assert_eq!(view.depth(), None);
    }

    #[test]
    fn web_item_out_of_range() {
        let mut comp = Component::new();
        add_web(&mut comp, &input()).unwrap();
        let err = WebFeatures::new(&comp).item(1).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert!(WebFeatures::new(&comp).item_by_name("Web9").is_none());
    }

    #[test]
    fn a_target_body_a_remove_has_removed_is_refused() {
        // §3.5: a target body an active Remove has removed is absent from the
        // end of the Remove onward: add refuses it (code 3, recorded); rolled
        // back before the Remove it is a target again.
        let mut comp = Component::new();
        let gone = BodyId::new(9);
        let remove = crate::direct_edit::add_remove(
            &mut comp,
            Some(crate::direct_edit::RemoveItem::Body(gone)),
        )
        .unwrap();
        let mut gone_input = input();
        gone_input.set_target_body(Some(gone)).unwrap();
        crate::error::clear_last_error();
        let err = add_web(&mut comp, &gone_input).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(
            crate::error::get_last_error().code(),
            FeatureErrorCode::BadApiCallError
        );
        comp.roll_to(remove).unwrap();
        assert!(add_web(&mut comp, &gone_input).is_ok());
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
        let mut gone_input = input();
        gone_input.set_creation_occurrence(Some(occurrence));
        let err = add_web(&mut comp, &gone_input).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        comp.roll_to(remove).unwrap();
        assert!(add_web(&mut comp, &gone_input).is_ok());
    }
}
