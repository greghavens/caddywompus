//! `untrim.rs`: the untrim family model (M-Z §17.3).
//!
//! `UntrimFeatures` / `UntrimFeature` / `UntrimFeatureInput` (M-Z §17.3).
//! The settled contracts:
//!
//! - The input is created through the two factories (§17.3, §21.1c vtable
//!   27/28 — there is **no** plain `createInput`):
//!   `createInputFromFaces(faces, untrimLoopType, extensionDistance = null)`
//!   and `createInputFromLoops(loops, extensionDistance = null)`. A null
//!   faces/loops list fails with code 3; a loop type above 3 fails with
//!   code 3 (§24.7 shared range helper shape).
//! - The definition is face-based or loop-based and **always present** after
//!   a factory call: a face-based input carries the loop type it received
//!   (`untrimLoopType` is used for faces) and its `loopsToUntrim` is null; a
//!   loop-based input reports `ManualLoopsUntrimType` (§17.3) and its
//!   `facesToUntrim` is null.
//! - `setLoopsFromFaces(faces, type) -> bool` redefines the face-based
//!   definition; `setLoops(loops) -> bool` discards any face-based
//!   definition and makes the input loop-based. Neither documents a
//!   failure; the type system precludes a null list and an empty list is
//!   accepted (no documented rule either way). The faces-to-loops
//!   derivation is a kernel property (§21.2: face-based inputs are reduced
//!   to their loop edges **at creation**), so the model stores the faces
//!   and leaves the derivation to the compute layer (UNCERTAIN CF-193).
//! - `extensionDistance` is RW on the input (vtable 30/31, §25 matrix):
//!   null is the factories' documented default; the setter rejects a null
//!   ValueInput with code 3 (§24.7 general rule — the house pattern shared
//!   with chamfer/emboss/extend/fillet/offset/thicken; null is the factory
//!   default, not a settable value).
//! - The feature side (`UntrimFeature`, §17.3): `untrimLoopType`,
//!   `facesToUntrim`, `loopsToUntrim` are read-only and **ungated** (§21.1d
//!   lists only the two redefine members). `redefineLoopsFromFaces`
//!   (`1805956a0`) and `redefineLoops` (`180595a90`) are roll-back gated
//!   (§21.1d, §22.1 item 28) and return true after the gate. The
//!   feature-side `extensionDistance` is a **ModelParameter** (§17.3: null
//!   when only internal loops were removed — a compute outcome; §24.6 is
//!   silent, so no role is settled) and is **not** modelled nor exposed
//!   (UNCERTAIN CF-190); the state stores the value the input carried for
//!   the compute layer.
//! - The constraints (§17.3: faces and loops belong to surface bodies
//!   `isSolid == false`; a loop is removable only if it is a free boundary;
//!   the extension applies to All or External for face input, and for loop
//!   input outer-alone and mixed use it while inner alone ignores it
//!   geometrically but retained the supplied parameter in the measured
//!   case) are kernel properties — the model stores the inputs as given
//!   (UNCERTAIN CF-192).
//! - Divergence (settled precedent applied): Untrim **is** in the line-138
//!   `checkTargetBaseFeature` family list (§1.4) — the creation helper
//!   `180596770` calls it first — but the §21.1c vtable (25..31) and §17.3
//!   list no `targetBaseFeature` property, so the model stores the field
//!   with **no public accessor** (the stitch precedent inverted: there the
//!   property table listed it RW and the model exposes the accessors). The
//!   check itself is not modelled at `add`, following the store-only
//!   precedent (CF-20). UNCERTAIN CF-191.
//! - The creation helper `180596770` (`XLayerUntrimFeatureInput.cpp`,
//!   §21.2a) raises `InternalValidationError` (code 2) on a null feature,
//!   component or asset after the `checkTargetBaseFeature` call — internal
//!   sanity checks that cannot occur at this layer, so the model runs no
//!   user-facing check at `add` (§17.3 documents none). The request classes
//!   are `ParametricSurfaceUntrimRequest` / `SurfaceUntrimRequest` (§21.2).
//! - The persisted `DcSurfaceUntrimFeature` carries `edgeDataRefs`,
//!   `untrimEdgeType`, `extensionDist` (§21.2) and no role fields; §24.6 is
//!   silent, so the family allocates **no** role parameters.
//! - The default-name key is provisional (`FeatureUntrim` / display name
//!   "Untrim", Revolve precedent — UNCERTAIN CF-189); the instantiated
//!   timeline names carry the per-class running number ("Untrim1", ...).
//! - Direct features carry no state (§6.3): their state readbacks return
//!   null.

use cw_topology::{FaceId, LoopId};

use crate::component::Component;
use crate::error::{FeatureError, record_feature_error};
use crate::extent::ValueInput;
use crate::feature::{Feature, FeatureClass, FeatureId};

// ---------------------------------------------------------------------------
// The loop types (§17.3)
// ---------------------------------------------------------------------------

/// `UntrimLoopTypes` (§17.3). The header comments spell these names without
/// the "s" (`AllLoopUntrimType`, and so on); the enum identifiers are the
/// plural forms the §17.3 table lists.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum UntrimLoopTypes {
    /// `AllLoopsUntrimType` (0).
    AllLoops = 0,
    /// `ExternalLoopsUntrimType` (1).
    ExternalLoops = 1,
    /// `InternalLoopsUntrimType` (2).
    InternalLoops = 2,
    /// `ManualLoopsUntrimType` (3): what loop-based inputs report (§17.3).
    ManualLoops = 3,
}

impl UntrimLoopTypes {
    /// The numeric value the API reports (§17.3 table).
    #[must_use]
    pub const fn api_value(self) -> i32 {
        self as i32
    }

    /// Builds the enum from the raw API integer; out of range gives `None`
    /// (the raw factories fail it with code 3, §24.7 shared range helper).
    #[must_use]
    pub const fn from_api_value(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::AllLoops),
            1 => Some(Self::ExternalLoops),
            2 => Some(Self::InternalLoops),
            3 => Some(Self::ManualLoops),
            _ => None,
        }
    }
}

// ---------------------------------------------------------------------------
// The definition (§17.3)
// ---------------------------------------------------------------------------

/// The untrim definition (§17.3): face-based or loop-based. Always present
/// after a factory call; the shape decides what `facesToUntrim` /
/// `loopsToUntrim` / `untrimLoopType` read back.
#[derive(Clone, Debug, PartialEq, Eq)]
pub(crate) enum UntrimDefinition {
    /// Face-based: the face list and the loop type the factory received
    /// (`untrimLoopType` is used for faces). The reduction of the faces to
    /// their loop edges happens at creation (§21.2) — a kernel property the
    /// compute layer runs (UNCERTAIN CF-193).
    Faces {
        faces: Vec<FaceId>,
        loop_type: UntrimLoopTypes,
    },
    /// Loop-based: the loop list; the loop type then reads `ManualLoops`
    /// (§17.3: "ManualLoopsUntrimType is what loop-based inputs report").
    Loops { loops: Vec<LoopId> },
}

// ---------------------------------------------------------------------------
// UntrimFeatureInput (§17.3)
// ---------------------------------------------------------------------------

/// `UntrimFeatureInput` (§17.3): the definition is always present after a
/// factory call; `extensionDistance` is RW (null is the factories'
/// documented default). There is no plain `createInput` — only the two
/// factories (§21.1c vtable 27/28).
#[derive(Clone, Debug)]
pub struct UntrimFeatureInput {
    /// The definition (§17.3): face-based or loop-based.
    definition: UntrimDefinition,
    /// `extensionDistance` (§17.3): null until set (the factories'
    /// documented default).
    extension_distance: Option<ValueInput>,
    /// `targetBaseFeature` divergence (§1.4, §17.3): Untrim is in the
    /// line-138 family list and the creation helper `180596770` calls
    /// `checkTargetBaseFeature` first, but the §21.1c vtable lists no slot —
    /// the field is stored with no public accessor (UNCERTAIN CF-191).
    target_base_feature: Option<FeatureId>,
}

impl UntrimFeatureInput {
    /// `untrimLoopType()` (§17.3, read-only): used for faces, ignored for
    /// loops. A face-based input reports the type the factory received; a
    /// loop-based input reports `ManualLoops` (§17.3).
    #[must_use]
    pub fn untrim_loop_type(&self) -> UntrimLoopTypes {
        match &self.definition {
            UntrimDefinition::Faces { loop_type, .. } => *loop_type,
            UntrimDefinition::Loops { .. } => UntrimLoopTypes::ManualLoops,
        }
    }

    /// `facesToUntrim()` (§17.3): null when the input is loop-based.
    #[must_use]
    pub fn faces_to_untrim(&self) -> Option<&[FaceId]> {
        match &self.definition {
            UntrimDefinition::Faces { faces, .. } => Some(faces),
            UntrimDefinition::Loops { .. } => None,
        }
    }

    /// `loopsToUntrim()` (§17.3): null when the input is face-based.
    #[must_use]
    pub fn loops_to_untrim(&self) -> Option<&[LoopId]> {
        match &self.definition {
            UntrimDefinition::Loops { loops } => Some(loops),
            UntrimDefinition::Faces { .. } => None,
        }
    }

    /// `setLoopsFromFaces(faces, type) -> bool` (§17.3): redefines the
    /// face-based definition with the given faces and loop type. The
    /// faces-to-loops derivation is a kernel property at creation (§21.2),
    /// so the model stores the faces and leaves the derivation to the
    /// compute layer (UNCERTAIN CF-193). No failure is documented; the
    /// type system precludes a null list and an empty list is accepted.
    pub fn set_loops_from_faces(&mut self, faces: &[FaceId], loop_type: UntrimLoopTypes) -> bool {
        self.definition = UntrimDefinition::Faces {
            faces: faces.to_vec(),
            loop_type,
        };
        true
    }

    /// `setLoops(loops) -> bool` (§17.3): discards any face-based
    /// definition and makes the input loop-based (the loop type then reads
    /// `ManualLoops`). No failure is documented; the type system precludes a
    /// null list and an empty list is accepted.
    pub fn set_loops(&mut self, loops: &[LoopId]) -> bool {
        self.definition = UntrimDefinition::Loops {
            loops: loops.to_vec(),
        };
        true
    }

    /// `extensionDistance` (get, §17.3): null until set (the factories'
    /// documented default).
    #[must_use]
    pub const fn extension_distance(&self) -> Option<&ValueInput> {
        self.extension_distance.as_ref()
    }

    /// `extensionDistance` (set, §17.3): a null ValueInput fails with code 3
    /// (§24.7 general rule — the house pattern shared with
    /// chamfer/emboss/extend/fillet/offset/thicken). Null is the factories'
    /// default, not a settable value.
    pub fn set_extension_distance(
        &mut self,
        value: Option<ValueInput>,
    ) -> Result<(), FeatureError> {
        let Some(value) = value else {
            return Err(FeatureError::NullArgument("extensionDistance"));
        };
        self.extension_distance = Some(value);
        Ok(())
    }

    /// `targetBaseFeature` divergence (§1.4, §17.3): stored, no public
    /// accessor — the §21.1c vtable lists no slot. The creation helper
    /// `180596770` validates a set target first (§1.4: the target must be a
    /// `BaseFeature` and be in edit mode); the check is not modelled at
    /// `add` (store-only precedent CF-20, UNCERTAIN CF-191).
    pub(crate) const fn target_base_feature(&self) -> Option<FeatureId> {
        self.target_base_feature
    }
}

// ---------------------------------------------------------------------------
// UntrimState (the §6.3 state pattern)
// ---------------------------------------------------------------------------

/// The stored state of a parametric untrim feature (M-Z §17.3). Direct
/// features carry no state (§6.3): their state readbacks return null. The
/// family allocates no role parameters (§21.2: the persisted
/// `DcSurfaceUntrimFeature` has no role fields), so the state carries no
/// parameter ids (the boundary-fill state shape).
#[derive(Clone, Debug)]
pub struct UntrimState {
    /// The definition (§17.3): face-based or loop-based, always present.
    definition: UntrimDefinition,
    /// `extensionDistance` (§17.3): the value the input carried at creation
    /// (null when the factory received null). The feature-side
    /// ModelParameter is not modelled (§17.3: null when only internal loops
    /// were removed — a compute outcome; §24.6 is silent; UNCERTAIN
    /// CF-190); the compute layer reads this value.
    extension_distance: Option<ValueInput>,
}

impl UntrimState {
    pub(crate) fn new(input: &UntrimFeatureInput) -> Self {
        Self {
            definition: input.definition.clone(),
            extension_distance: input.extension_distance.clone(),
        }
    }

    /// `untrimLoopType` (§17.3): the stored loop type.
    #[must_use]
    pub fn untrim_loop_type(&self) -> UntrimLoopTypes {
        match &self.definition {
            UntrimDefinition::Faces { loop_type, .. } => *loop_type,
            UntrimDefinition::Loops { .. } => UntrimLoopTypes::ManualLoops,
        }
    }

    /// `facesToUntrim` (§17.3): null when loop-based.
    #[must_use]
    pub fn faces(&self) -> Option<&[FaceId]> {
        match &self.definition {
            UntrimDefinition::Faces { faces, .. } => Some(faces),
            UntrimDefinition::Loops { .. } => None,
        }
    }

    /// `loopsToUntrim` (§17.3): null when face-based.
    #[must_use]
    pub fn loops(&self) -> Option<&[LoopId]> {
        match &self.definition {
            UntrimDefinition::Loops { loops } => Some(loops),
            UntrimDefinition::Faces { .. } => None,
        }
    }

    /// The extension distance the input carried at creation (§17.3): the
    /// compute layer's ModelParameter value (null when the factory received
    /// null; UNCERTAIN CF-190).
    #[must_use]
    pub const fn extension_distance(&self) -> Option<&ValueInput> {
        self.extension_distance.as_ref()
    }

    /// The gated `redefineLoopsFromFaces` path (§17.3): replaces the
    /// definition with the face-based form.
    pub(crate) fn set_definition_faces(&mut self, faces: &[FaceId], loop_type: UntrimLoopTypes) {
        self.definition = UntrimDefinition::Faces {
            faces: faces.to_vec(),
            loop_type,
        };
    }

    /// The gated `redefineLoops` path (§17.3): discards any face-based
    /// definition and makes the feature loop-based.
    pub(crate) fn set_definition_loops(&mut self, loops: &[LoopId]) {
        self.definition = UntrimDefinition::Loops {
            loops: loops.to_vec(),
        };
    }
}

// ---------------------------------------------------------------------------
// UntrimFeature (§17.3)
// ---------------------------------------------------------------------------

/// `UntrimFeature` (§17.3): the feature-side handle. The two redefine
/// members are roll-back gated (§21.1d: `redefineLoopsFromFaces`
/// `1805956a0`, `redefineLoops` `180595a90`; §22.1 item 28); the read paths
/// run no gate (§21.1d lists none). The feature-side `extensionDistance`
/// (vtable 94) is a ModelParameter compute outcome and is not modelled
/// (UNCERTAIN CF-190).
#[derive(Clone, Copy, Debug)]
pub struct UntrimFeature<'a> {
    comp: &'a Component,
    feature: FeatureId,
}

impl<'a> UntrimFeature<'a> {
    pub(crate) const fn new(comp: &'a Component, feature: FeatureId) -> Self {
        Self { comp, feature }
    }

    /// The feature id.
    #[must_use]
    pub const fn id(&self) -> FeatureId {
        self.feature
    }

    fn state(&self) -> Option<&'a UntrimState> {
        self.comp.untrim_state(self.feature)
    }

    /// `untrimLoopType()` (§17.3, read-only): the stored loop type. Direct
    /// features carry no state (§6.3), so the readback is null.
    #[must_use]
    pub fn untrim_loop_type(&self) -> Option<UntrimLoopTypes> {
        self.state().map(UntrimState::untrim_loop_type)
    }

    /// `facesToUntrim()` (§17.3, read-only): null when loop-based or for a
    /// direct feature.
    #[must_use]
    pub fn faces_to_untrim(&self) -> Option<&'a [FaceId]> {
        self.state().and_then(UntrimState::faces)
    }

    /// `loopsToUntrim()` (§17.3, read-only): null when face-based or for a
    /// direct feature.
    #[must_use]
    pub fn loops_to_untrim(&self) -> Option<&'a [LoopId]> {
        self.state().and_then(UntrimState::loops)
    }

    /// `redefineLoopsFromFaces(faces, type) -> bool` (§17.3) [RB — gate
    /// `1805956a0`]: replaces the definition with the face-based form. The
    /// roll-back gate runs first (§21.1d, §22.1 item 28).
    pub fn redefine_loops_from_faces(
        comp: &mut Component,
        feature: FeatureId,
        faces: &[FaceId],
        loop_type: UntrimLoopTypes,
    ) -> Result<bool, FeatureError> {
        comp.rollback_state(feature).check()?;
        if let Some(state) = comp.untrim_state_mut(feature) {
            state.set_definition_faces(faces, loop_type);
        }
        Ok(true)
    }

    /// `redefineLoops(loops) -> bool` (§17.3) [RB — gate `180595a90`]:
    /// discards any face-based definition and makes the feature loop-based.
    /// The roll-back gate runs first (§21.1d, §22.1 item 28).
    pub fn redefine_loops(
        comp: &mut Component,
        feature: FeatureId,
        loops: &[LoopId],
    ) -> Result<bool, FeatureError> {
        comp.rollback_state(feature).check()?;
        if let Some(state) = comp.untrim_state_mut(feature) {
            state.set_definition_loops(loops);
        }
        Ok(true)
    }
}

// ---------------------------------------------------------------------------
// UntrimFeatures (§17.3)
// ---------------------------------------------------------------------------

/// `UntrimFeatures` (§17.3): the typed collection of untrim features.
/// Creation is through the two factories (there is no plain `createInput`,
/// §21.1c vtable 27/28) and [`add_untrim`] taking `&mut Component`; failed
/// calls are recorded into the last-error sink (§24).
#[derive(Clone, Copy, Debug)]
pub struct UntrimFeatures<'a> {
    comp: &'a Component,
}

impl<'a> UntrimFeatures<'a> {
    /// The collection view of a component.
    #[must_use]
    pub const fn new(comp: &'a Component) -> Self {
        Self { comp }
    }

    /// The untrim features in creation order (§17.3).
    fn live_ids(&self) -> Vec<FeatureId> {
        self.comp
            .iter_creation_order()
            .filter(|f| f.class() == FeatureClass::Untrim)
            .map(Feature::id)
            .collect()
    }

    /// `item(index)`: index out of range → code 3, a dead slot → code 2 (§1.2).
    pub fn item(&self, index: usize) -> Result<UntrimFeature<'a>, FeatureError> {
        let Some(&id) = self.live_ids().get(index) else {
            return Err(FeatureError::BadIndex);
        };
        Ok(UntrimFeature::new(self.comp, id))
    }

    /// `count`: the live untrim features.
    #[must_use]
    pub fn count(&self) -> usize {
        self.live_ids().len()
    }

    /// `itemByName(name)`: an unknown name is `None` without error (§1.2).
    #[must_use]
    pub fn item_by_name(&self, name: &str) -> Option<UntrimFeature<'a>> {
        let id = self
            .live_ids()
            .into_iter()
            .find(|id| self.comp.feature(*id).is_some_and(|f| f.name() == name))?;
        Some(UntrimFeature::new(self.comp, id))
    }

    /// §17.3 `createInputFromFaces(faces, untrimLoopType,
    /// extensionDistance = null)`: the input with the face-based
    /// definition; the loop type is used for faces.
    pub fn create_input_from_faces(
        faces: Vec<FaceId>,
        untrim_loop_type: UntrimLoopTypes,
        extension_distance: Option<ValueInput>,
    ) -> UntrimFeatureInput {
        UntrimFeatureInput {
            definition: UntrimDefinition::Faces {
                faces,
                loop_type: untrim_loop_type,
            },
            extension_distance,
            target_base_feature: None,
        }
    }

    /// §17.3 `createInputFromFaces` from the raw API: a null faces list
    /// fails with code 3; a loop type above 3 fails with code 3 (§24.7
    /// shared range helper shape). The extension distance defaults to null
    /// (§17.3).
    pub fn create_input_from_faces_raw(
        faces: Option<Vec<FaceId>>,
        untrim_loop_type: i32,
        extension_distance: Option<ValueInput>,
    ) -> Result<UntrimFeatureInput, FeatureError> {
        let Some(faces) = faces else {
            return Err(FeatureError::NullArgument("faces"));
        };
        let Some(loop_type) = UntrimLoopTypes::from_api_value(untrim_loop_type) else {
            return Err(FeatureError::EnumOutOfRange("untrimLoopType"));
        };
        Ok(UntrimFeatures::create_input_from_faces(
            faces,
            loop_type,
            extension_distance,
        ))
    }

    /// §17.3 `createInputFromLoops(loops, extensionDistance = null)`: the
    /// input with the loop-based definition; the loop type reads
    /// `ManualLoops` (§17.3).
    pub fn create_input_from_loops(
        loops: Vec<LoopId>,
        extension_distance: Option<ValueInput>,
    ) -> UntrimFeatureInput {
        UntrimFeatureInput {
            definition: UntrimDefinition::Loops { loops },
            extension_distance,
            target_base_feature: None,
        }
    }

    /// §17.3 `createInputFromLoops` from the raw API: a null loops list
    /// fails with code 3. The extension distance defaults to null (§17.3).
    pub fn create_input_from_loops_raw(
        loops: Option<Vec<LoopId>>,
        extension_distance: Option<ValueInput>,
    ) -> Result<UntrimFeatureInput, FeatureError> {
        let Some(loops) = loops else {
            return Err(FeatureError::NullArgument("loops"));
        };
        Ok(UntrimFeatures::create_input_from_loops(
            loops,
            extension_distance,
        ))
    }

    /// §17.3 `add(input)`: creates the feature.
    pub fn add(
        comp: &mut Component,
        input: &UntrimFeatureInput,
    ) -> Result<FeatureId, FeatureError> {
        add_untrim(comp, input)
    }
}

// ---------------------------------------------------------------------------
// The creation routine (§17.3)
// ---------------------------------------------------------------------------

/// §17.3 `add(input)`: the failed calls are recorded into the last-error
/// sink (§24) before they are returned. §17.3 documents no user-facing
/// check at `add` (the creation helper `180596770` raises only internal
/// code-2 sanity checks after the `checkTargetBaseFeature` call), so the
/// definition goes straight into the state.
pub fn add_untrim(
    comp: &mut Component,
    input: &UntrimFeatureInput,
) -> Result<FeatureId, FeatureError> {
    match create_untrim(comp, input) {
        Ok(id) => Ok(id),
        Err(err) => {
            record_feature_error(&err);
            Err(err)
        }
    }
}

/// The feature creation (§17.3): no argument checks. The creation helper
/// `180596770` calls `checkTargetBaseFeature` first (Untrim is in the
/// line-138 §1.4 family list); the check is not modelled (store-only
/// precedent CF-20) — a set target would be validated here in the real
/// helper (the target must be a `BaseFeature` and be in edit mode). The
/// family allocates **no** role parameters (§21.2), and the state is stored
/// on parametric designs only (the §6.3 state pattern): a direct feature
/// has no timeline object, so its state readbacks return null.
fn create_untrim(
    comp: &mut Component,
    input: &UntrimFeatureInput,
) -> Result<FeatureId, FeatureError> {
    // The `checkTargetBaseFeature` call site of `180596770` (§1.4): the
    // stored target is read here; the check itself is not modelled.
    let _target = input.target_base_feature();
    let id = comp.add_feature(FeatureClass::Untrim);
    if comp.is_parametric_component() {
        let state = UntrimState::new(input);
        comp.set_untrim_state(id, state);
    }
    Ok(id)
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;
    use crate::error::FeatureErrorCode;

    fn face(i: u32) -> FaceId {
        FaceId::new(i)
    }

    fn loop_id(i: u32) -> LoopId {
        LoopId::new(i)
    }

    /// §17.3: the faces factory stores the face-based definition; the loop
    /// type reads back the type received, `loopsToUntrim` is null.
    #[test]
    fn faces_factory_stores_face_definition() {
        let input = UntrimFeatures::create_input_from_faces(
            vec![face(1), face(2)],
            UntrimLoopTypes::ExternalLoops,
            None,
        );
        assert_eq!(input.faces_to_untrim(), Some(&[face(1), face(2)][..]));
        assert_eq!(input.loops_to_untrim(), None);
        assert_eq!(input.untrim_loop_type(), UntrimLoopTypes::ExternalLoops);
        assert_eq!(input.extension_distance(), None);
    }

    /// §17.3: the loops factory stores the loop-based definition; the loop
    /// type reads `ManualLoops` and `facesToUntrim` is null.
    #[test]
    fn loops_factory_reports_manual() {
        let input = UntrimFeatures::create_input_from_loops(vec![loop_id(1)], None);
        assert_eq!(input.faces_to_untrim(), None);
        assert_eq!(input.loops_to_untrim(), Some(&[loop_id(1)][..]));
        assert_eq!(input.untrim_loop_type(), UntrimLoopTypes::ManualLoops);
    }

    /// §17.3/§24.7: the raw factories fail a null list with code 3 and a
    /// loop type above 3 with code 3.
    #[test]
    fn raw_factories_null_and_range() {
        let err = UntrimFeatures::create_input_from_faces_raw(None, 0, None).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        let err = UntrimFeatures::create_input_from_loops_raw(None, None).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        let err =
            UntrimFeatures::create_input_from_faces_raw(Some(vec![face(1)]), 4, None).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        // In range the raw factory builds the same input.
        let input =
            UntrimFeatures::create_input_from_faces_raw(Some(vec![face(1)]), 2, None).unwrap();
        assert_eq!(input.untrim_loop_type(), UntrimLoopTypes::InternalLoops);
    }

    /// §17.3: `setLoopsFromFaces` redefines the face-based definition;
    /// `setLoops` discards it and makes the input loop-based. Neither
    /// documents a failure (both return true).
    #[test]
    fn redefine_members_switch_definitions() {
        let mut input =
            UntrimFeatures::create_input_from_faces(vec![face(1)], UntrimLoopTypes::AllLoops, None);
        assert!(input.set_loops_from_faces(&[face(2), face(3)], UntrimLoopTypes::InternalLoops));
        assert_eq!(input.faces_to_untrim(), Some(&[face(2), face(3)][..]));
        assert_eq!(input.untrim_loop_type(), UntrimLoopTypes::InternalLoops);
        assert_eq!(input.loops_to_untrim(), None);
        assert!(input.set_loops(&[loop_id(5)]));
        assert_eq!(input.faces_to_untrim(), None);
        assert_eq!(input.loops_to_untrim(), Some(&[loop_id(5)][..]));
        assert_eq!(input.untrim_loop_type(), UntrimLoopTypes::ManualLoops);
        // An empty list is accepted (no documented rule either way).
        assert!(input.set_loops(&[]));
        assert_eq!(input.loops_to_untrim(), Some(&[][..]));
    }

    /// §17.3/§24.7: `extensionDistance` is RW on the input — null is the
    /// factory default, the setter rejects null with code 3.
    #[test]
    fn extension_distance_rw() {
        let mut input =
            UntrimFeatures::create_input_from_faces(vec![face(1)], UntrimLoopTypes::AllLoops, None);
        assert_eq!(input.extension_distance(), None);
        let err = input.set_extension_distance(None).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(input.extension_distance(), None);
        input
            .set_extension_distance(Some(ValueInput::Real(0.5)))
            .unwrap();
        assert_eq!(input.extension_distance(), Some(&ValueInput::Real(0.5)));
    }

    /// §17.3: `add` creates the feature; the state carries the definition
    /// and the extension distance; the collection counts it.
    #[test]
    fn add_creates_the_feature() {
        let mut comp = Component::new();
        let input = UntrimFeatures::create_input_from_faces(
            vec![face(1)],
            UntrimLoopTypes::AllLoops,
            Some(ValueInput::Real(0.25)),
        );
        let id = UntrimFeatures::add(&mut comp, &input).unwrap();
        let features = UntrimFeatures::new(&comp);
        assert_eq!(features.count(), 1);
        let feature = features.item(0).unwrap();
        assert_eq!(feature.id(), id);
        assert_eq!(feature.untrim_loop_type(), Some(UntrimLoopTypes::AllLoops));
        assert_eq!(feature.faces_to_untrim(), Some(&[face(1)][..]));
        assert_eq!(feature.loops_to_untrim(), None);
        assert_eq!(
            comp.untrim_state(id).unwrap().extension_distance(),
            Some(&ValueInput::Real(0.25))
        );
        assert_eq!(comp.feature(id).unwrap().name(), "Untrim1");
        assert!(features.item_by_name("Untrim1").is_some());
        assert!(features.item_by_name("Untrim2").is_none());
    }

    /// §17.3/§21.1d: `redefineLoopsFromFaces` is gated — without the
    /// roll-back it fails code 3; rolled back it replaces the definition
    /// and returns true.
    #[test]
    fn redefine_loops_from_faces_is_gated() {
        let mut comp = Component::new();
        let input =
            UntrimFeatures::create_input_from_faces(vec![face(1)], UntrimLoopTypes::AllLoops, None);
        let id = add_untrim(&mut comp, &input).unwrap();
        let err = UntrimFeature::redefine_loops_from_faces(
            &mut comp,
            id,
            &[face(2)],
            UntrimLoopTypes::ExternalLoops,
        )
        .unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        // The definition is untouched.
        assert_eq!(
            UntrimFeatures::new(&comp)
                .item(0)
                .unwrap()
                .faces_to_untrim(),
            Some(&[face(1)][..])
        );
        comp.roll_to(id).unwrap();
        assert!(
            UntrimFeature::redefine_loops_from_faces(
                &mut comp,
                id,
                &[face(2)],
                UntrimLoopTypes::ExternalLoops
            )
            .unwrap()
        );
        let feature = UntrimFeatures::new(&comp).item(0).unwrap();
        assert_eq!(feature.faces_to_untrim(), Some(&[face(2)][..]));
        assert_eq!(
            feature.untrim_loop_type(),
            Some(UntrimLoopTypes::ExternalLoops)
        );
    }

    /// §17.3/§21.1d: `redefineLoops` is gated and discards a face-based
    /// definition.
    #[test]
    fn redefine_loops_is_gated() {
        let mut comp = Component::new();
        let input =
            UntrimFeatures::create_input_from_faces(vec![face(1)], UntrimLoopTypes::AllLoops, None);
        let id = add_untrim(&mut comp, &input).unwrap();
        let err = UntrimFeature::redefine_loops(&mut comp, id, &[loop_id(1)]).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        comp.roll_to(id).unwrap();
        assert!(UntrimFeature::redefine_loops(&mut comp, id, &[loop_id(1)]).unwrap());
        let feature = UntrimFeatures::new(&comp).item(0).unwrap();
        assert_eq!(feature.faces_to_untrim(), None);
        assert_eq!(feature.loops_to_untrim(), Some(&[loop_id(1)][..]));
        assert_eq!(
            feature.untrim_loop_type(),
            Some(UntrimLoopTypes::ManualLoops)
        );
    }

    /// §6.3: a direct feature carries no state — the state readbacks return
    /// null and the `add` still creates the feature.
    #[test]
    fn direct_feature_carries_no_state() {
        let mut comp = Component::new_direct();
        let input =
            UntrimFeatures::create_input_from_faces(vec![face(1)], UntrimLoopTypes::AllLoops, None);
        let id = add_untrim(&mut comp, &input).unwrap();
        assert!(comp.untrim_state(id).is_none());
        assert_eq!(UntrimFeatures::new(&comp).count(), 1);
        let feature = UntrimFeatures::new(&comp).item(0).unwrap();
        assert_eq!(feature.untrim_loop_type(), None);
        assert_eq!(feature.faces_to_untrim(), None);
        assert_eq!(feature.loops_to_untrim(), None);
    }

    /// §6.3/§1.2: `delete_me` clears the state slot.
    #[test]
    fn delete_me_clears_the_state() {
        let mut comp = Component::new();
        let input =
            UntrimFeatures::create_input_from_faces(vec![face(1)], UntrimLoopTypes::AllLoops, None);
        let id = add_untrim(&mut comp, &input).unwrap();
        assert!(comp.untrim_state(id).is_some());
        assert!(comp.delete_me(id).unwrap());
        assert!(comp.untrim_state(id).is_none());
        assert_eq!(UntrimFeatures::new(&comp).count(), 0);
    }

    /// §17.3: an empty face list is accepted (no documented rule either
    /// way — the definition goes straight into the state).
    #[test]
    fn add_empty_faces_accepted() {
        let mut comp = Component::new();
        let input =
            UntrimFeatures::create_input_from_faces(vec![], UntrimLoopTypes::AllLoops, None);
        let id = add_untrim(&mut comp, &input).unwrap();
        let feature = UntrimFeatures::new(&comp).item(0).unwrap();
        assert_eq!(feature.faces_to_untrim(), Some(&[][..]));
        assert!(comp.untrim_state(id).unwrap().faces().unwrap().is_empty());
    }
}
