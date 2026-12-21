//! §13 Unfold and refold.
//!
//! The unfold lays a sheet-metal body flat around its stationary face; the
//! refold folds it back. The API surface (§13 tables): [`UnfoldFeatures`]
//! (`item`, `count`, `itemByName`, `createInput`, `add`), [`UnfoldFeatureInput`]
//! (`stationaryFace`, `bendFaces` default empty, `isUnfoldAllBends` default
//! **false**), [`UnfoldFeature`] (`refoldFeature`, `stationaryFace`,
//! `bendFaces`, `isUnfoldAllBends`, `setUnfoldBends`), [`RefoldFeatures`],
//! [`RefoldFeatureInput`] (`unfoldFeature`) and [`RefoldFeature`]
//! (`unfoldFeature`, never null).
//!
//! Verified literals (FusionXLayer10, `strings.txt`):
//!
//! - [`UnfoldFeatures::create_input`] (`18076d4c0`): "Invalid stationaryFace
//!   argument" (`0x56`) — code 3; [`RefoldFeatures::create_input`] (`18073aaa0`):
//!   "Invalid unfold argument" (`0x56`) — code 3;
//! - the input's `stationaryFace` setter (`18076c430`): "Invalid stationaryFace
//!   argument" (`0x5e`), "InternalValidationError : xlStationary" (`0x62`, code
//!   2), "Bend faces must be on the same sheet metal body as the stationary
//!   face." (`0x6b`, code 3 — against bend faces already set), "InternalValidationError :
//!   bendApi" (`0x66`, code 2). The geometric half (sheet-metal body in the
//!   component context, planarity) is unmodeled (UNCERTAIN SM-45); the planarity
//!   helper (`18076c7e0`) throws "The stationary face for unfold must be
//!   planar." (`0x35`) and the cylindrical helper (`18076c750`) throws "Each
//!   bend face for unfold must be cylindrical (inner or outer bend wall on
//!   sheet metal)." (`0x3c`);
//! - the input's `bendFaces` setter (`180769f80`): clears the stored list
//!   first, then per entry "Invalid bend face argument" (`0x93`, code 3),
//!   "InternalValidationError : xlBend" (`0x97`, code 2), "All bend faces must
//!   be on the same sheet metal body." (`0x9f`), "Bend faces must be on the
//!   same sheet metal body as the stationary face." (`0xa5`). A rejected entry
//!   leaves the earlier valid entries stored; an empty list (or null) simply
//!   clears the selection (§1.10);
//! - [`UnfoldFeatures::add`] (`18076d190`) / [`RefoldFeatures::add`]
//!   (`18073a770`): "Invalid argument input" (`0x6e`) and "Input must be
//!   created using createInput()" (`0x71`) — code 3; the typed model cannot
//!   hold a null or wrong-type input. The add-path validation
//!   (`XLayerUnfoldFeatureInput`) additionally refuses an empty selection with
//!   unfold-all off — "At least one bend face must be specified, or
//!   isUnfoldAllBends must be set to true" (code 3, §22.1/U-44) — modelled in
//!   [`UnfoldFeatures::add`];
//! - [`UnfoldFeature::set_unfold_bends`] (`1807691f0`, edit pattern of §1.10):
//!   "The feature cannot be edited" (`0xd4`, the roll-back guard), "InternalValidationError :
//!   dcFeature()" (`0xd5`, code 2), "When isUnfoldAllBends is false, at least
//!   one bend face must be provided" (`0xdb`, code 3 — an empty list fails
//!   before anything changes, U-72), "InternalValidationError : input" (`0xe1`,
//!   code 2), "InternalValidationError : input->isUnfoldAllBends_raw(isUnfoldAllBends)"
//!   (`0xe2`, code 2), "Failed to clear bend faces on unfold input." (`0xe5`,
//!   code 3); the edit wrapper's description is "Update Unfold bends". The
//!   per-face check inside it carries "One or more bend faces are invalid for
//!   unfold: each must be a cylindrical sheet metal bend face on the same body
//!   as the stationary face and in this component context." (geometric,
//!   unmodeled, UNCERTAIN SM-45);
//! - the feature's `stationaryFace` setter (`180769...`, getter and setter
//!   share `UnfoldFeature::stationaryFace_raw`): "InternalValidationError :
//!   dcUnfold" (`0x86`), "InternalValidationError : stationaryRef" (`0x89`),
//!   "InternalValidationError : stationaryRef->getTargetObjectPath(facePath)"
//!   (`0x8c`), "InternalValidationError : face" (`0x8f`) — all code 2;
//! - [`RefoldFeatureInput::set_unfold_feature`] (`180739bc0`): "Invalid
//!   unfoldFeature argument" (`0x47`) — code 3; the setter rejects null before
//!   replacing the stored unfold, so the previous value survives a failed call
//!   (§1.10).
//!
//! §13.4/§13.5: the refold's `unfoldFeature` getter is never null (the two
//! features are created together in a group); `UnfoldFeature.refoldFeature`
//! is the pairing as usually reported (*often* grouped) and null when there is
//! no refold. The internal grouping mode `UnfoldRefoldGroupModeName`
//! (`180ae9340`) does not establish the timeline group name a user sees
//! (UNCERTAIN SM-44). Compute failures (`UNFOLD_ERROR`, `UNFOLD_COLLISION`,
//! `UNFOLD_FEATURE_BENDFACE_REF_LOST`, `UNFOLD_FEATURE_NO_STATIONARY_FACE`,
//! `UNFOLD_NO_BENDS_FOR_STATIONARAY`, `NoStationaryEntity`, `RefoldComputeError`)
//! and the refold's toolkit refusals (`REFOLD_NO_VALID_INPUT`,
//! `REFOLD_NO_BODY_INPUT`, `REFOLD_NO_TARGET_COMPONENT`) are status-level
//! (`FusionErrorInterface::addError`), not API exceptions; the modelable steps
//! are the free functions [`unfold_split_candidates`],
//! [`unfold_effective_bend_faces`], [`refold_unfold_birthday`] and
//! [`refold_validate_inputs`].
//!
//! Naming by the flange/hem convention (first plain `Unfold`/`Refold`, nth
//! `Unfold{n}`/`Refold{n}`) — unmeasured (UNCERTAIN SM-44). The standard
//! feature members (`nativeObject`, `createForAssemblyContext`) are not
//! modeled, mirroring the crate's other feature types. The UI facts
//! `CommandsInsideUnfold` and `UnfoldInsideOtherGroup` (§13.4) are command
//! layer, unmodeled.

use cw_topology::FaceId;

use crate::error::{SheetMetalError, failure};

/// `18076d4c0` / `18076c430` line `0x56` / `0x5e`: the null-stationary-face
/// literal (createInput and the input's setter).
const INVALID_STATIONARY_FACE_ARG_MSG: &str = "Invalid stationaryFace argument";
/// `18073a770` / `18076d190` line `0x6e`: the collection add's null-input
/// literal. The typed API passes the input by value, so the null path is
/// unrepresentable.
#[allow(dead_code)]
const INVALID_ARGUMENT_INPUT_MSG: &str = "Invalid argument input";
/// `18073a770` / `18076d190` line `0x71`: the collection add's wrong-type
/// literal. The typed model cannot hold a wrong-type input.
#[allow(dead_code)]
const INPUT_NOT_FROM_CREATE_MSG: &str = "Input must be created using createInput()";
/// `18073aaa0` line `0x56`: `RefoldFeatures.createInput`'s null-unfold literal.
const INVALID_UNFOLD_ARG_MSG: &str = "Invalid unfold argument";
/// `180739bc0` line `0x47`: `RefoldFeatureInput.unfoldFeature` setter's
/// null literal.
const INVALID_UNFOLD_FEATURE_ARG_MSG: &str = "Invalid unfoldFeature argument";
/// `18076c7e0` line `0x35`: the planarity helper's literal (stationary-face
/// setter; geometric, unmodeled standalone).
#[allow(dead_code)]
const STATIONARY_MUST_BE_PLANAR_MSG: &str = "The stationary face for unfold must be planar.";
/// `18076c750` line `0x3c`: the cylindrical helper's literal (bend-face
/// setter; geometric, unmodeled standalone).
#[allow(dead_code)]
const BEND_FACE_MUST_BE_CYLINDRICAL_MSG: &str =
    "Each bend face for unfold must be cylindrical (inner or outer bend wall on sheet metal).";
/// `180769f80` line `0x93`: the bendFaces setter's per-entry null literal.
/// A `Vec<FaceId>` cannot hold a null, so the path is unrepresentable.
#[allow(dead_code)]
const INVALID_BEND_FACE_ARG_MSG: &str = "Invalid bend face argument";
/// `180769f80` line `0x9f`: the bendFaces setter's cross-body literal.
#[allow(dead_code)]
const BEND_FACES_SAME_BODY_MSG: &str = "All bend faces must be on the same sheet metal body.";
/// `180769f80` line `0xa5` / `18076c430` line `0x6b`: the shared literal of
/// the bendFaces setter (against the stationary face's body) and the
/// stationaryFace setter (against bend faces already set).
#[allow(dead_code)]
const BEND_FACES_MATCH_STATIONARY_MSG: &str =
    "Bend faces must be on the same sheet metal body as the stationary face.";
/// The add-path validation (`XLayerUnfoldFeatureInput`): the empty-selection
/// refusal with unfold-all off (§22.1/U-44).
const AT_LEAST_ONE_BEND_FACE_MSG: &str =
    "At least one bend face must be specified, or isUnfoldAllBends must be set to true";
/// `1807691f0` line `0xdb`: `setUnfoldBends`' empty-list refusal with
/// unfold-all false (fails before anything changes, U-72).
const WHEN_FALSE_AT_LEAST_ONE_FACE_MSG: &str =
    "When isUnfoldAllBends is false, at least one bend face must be provided";
/// `1807691f0` line `0xd4`: the roll-back guard (also the feature
/// `stationaryFace` setter's guard, §1.4).
const FEATURE_CANNOT_BE_EDITED_MSG: &str = "The feature cannot be edited";
/// `1807691f0` line `0xe5`: the failed-clear literal of `setUnfoldBends` with
/// unfold-all true.
#[allow(dead_code)]
const FAILED_TO_CLEAR_BEND_FACES_MSG: &str = "Failed to clear bend faces on unfold input.";
/// `1807691f0`: the per-face check inside `setUnfoldBends` (geometric,
/// unmodeled standalone, UNCERTAIN SM-45).
#[allow(dead_code)]
const SET_UNFOLD_BENDS_FACE_INVALID_MSG: &str = "One or more bend faces are invalid for unfold: each must be a cylindrical sheet metal bend face on the same body as the stationary face and in this component context.";
/// `1807691f0` line `0x14`: the edit wrapper's description string.
#[allow(dead_code)]
const UPDATE_UNFOLD_BENDS_MSG: &str = "Update Unfold bends";

/// [`UnfoldId`]: the feature identity of a created unfold.
///
/// The crate models sheet-metal features standalone, so it uses its own id
/// type: `cw_features::FeatureId` is not constructible outside its own crate.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct UnfoldId(u32);

impl UnfoldId {
    /// Wraps a raw collection index.
    #[inline]
    #[must_use]
    pub const fn new(index: u32) -> Self {
        Self(index)
    }

    /// The raw collection index.
    #[inline]
    #[must_use]
    pub const fn index(self) -> u32 {
        self.0
    }
}

/// [`RefoldId`]: the feature identity of a created refold.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct RefoldId(u32);

impl RefoldId {
    /// Wraps a raw collection index.
    #[inline]
    #[must_use]
    pub const fn new(index: u32) -> Self {
        Self(index)
    }

    /// The raw collection index.
    #[inline]
    #[must_use]
    pub const fn index(self) -> u32 {
        self.0
    }
}

// ---------------------------------------------------------------------------
// §13.2 UnfoldFeatureInput
// ---------------------------------------------------------------------------

/// The unfold input (§13.2): the face that stays put while the sheet unfolds,
/// the bend faces to unfold (one or both curved walls of each bend; the
/// remaining faces of each bend, side faces included, are found automatically
/// during `add`), and the unfold-all flag.
///
/// Defaults from the constructor (`180769dd0`): no stationary face (the
/// factory supplies it), an **empty** bend-face selection and `isUnfoldAllBends`
/// **false**. The selection is not used when `isUnfoldAllBends` is true
/// (§13.2).
#[derive(Clone, Debug)]
pub struct UnfoldFeatureInput {
    stationary_face: Option<FaceId>,
    bend_faces: Vec<FaceId>,
    is_unfold_all_bends: bool,
}

impl Default for UnfoldFeatureInput {
    fn default() -> Self {
        Self::new()
    }
}

impl UnfoldFeatureInput {
    /// An input with no stationary face, an empty selection and unfold-all
    /// off (§13.2 defaults).
    #[must_use]
    pub const fn new() -> Self {
        Self {
            stationary_face: None,
            bend_faces: Vec::new(),
            is_unfold_all_bends: false,
        }
    }

    /// `stationaryFace` getter (`18076c430`, shared trace name): the stored
    /// face, null when unset.
    #[must_use]
    pub const fn stationary_face(&self) -> Option<FaceId> {
        self.stationary_face
    }

    /// `stationaryFace` setter (`18076c430`).
    ///
    /// Verified order: a null face throws "Invalid stationaryFace argument"
    /// (code 3); the internal resolutions throw the code-2 literals
    /// `xlStationary` / `bendApi` (unrepresentable here). The geometric
    /// checks — the face must be on a sheet-metal body in the input's
    /// component context, must be **planar** ("The stationary face for unfold
    /// must be planar.", `0x35`), and must be on the same body as any bend
    /// faces already set ("Bend faces must be on the same sheet metal body as
    /// the stationary face.", `0x6b`) — are unmodeled (UNCERTAIN SM-45).
    ///
    /// # Errors
    /// [`SheetMetalError::BadApi`] with the null-face literal.
    pub fn set_stationary_face(&mut self, face: Option<FaceId>) -> Result<bool, SheetMetalError> {
        let Some(face) = face else {
            return Err(SheetMetalError::BadApi(INVALID_STATIONARY_FACE_ARG_MSG));
        };
        self.stationary_face = Some(face);
        Ok(true)
    }

    /// `bendFaces` getter (`180769f80`): the stored selection.
    #[must_use]
    pub fn bend_faces(&self) -> &[FaceId] {
        &self.bend_faces
    }

    /// `bendFaces` setter (`180769f80`).
    ///
    /// The stored list is **cleared first** and then refilled entry by entry,
    /// so a rejected entry leaves the earlier valid entries stored (§1.10). An
    /// empty list (or null) simply clears the selection. Per entry the raw
    /// setter checks non-null ("Invalid bend face argument", `0x93`), sheet-metal
    /// body and component context, cylindrical-or-elliptical-cylindrical
    /// ("Each bend face for unfold must be cylindrical (inner or outer bend
    /// wall on sheet metal).", `0x3c`), and that all faces are on one body
    /// matching the stationary face's body ("All bend faces must be on the
    /// same sheet metal body.", `0x9f`; "Bend faces must be on the same sheet
    /// metal body as the stationary face.", `0xa5`). The geometric checks are
    /// unmodeled (UNCERTAIN SM-45); in the typed model every entry is stored.
    /// A cylindrical face that is not a bend wall (for example a hole wall)
    /// passes this test and is handled at compute (§1.10, §13.5 step 4).
    pub fn set_bend_faces(&mut self, faces: Vec<FaceId>) -> bool {
        self.bend_faces.clear();
        self.bend_faces.extend(faces);
        true
    }

    /// `isUnfoldAllBends` getter (`180769...`): default **false** (§13.2).
    #[must_use]
    pub const fn is_unfold_all_bends(&self) -> bool {
        self.is_unfold_all_bends
    }

    /// `isUnfoldAllBends` setter. No API-layer range check exists (plain
    /// flag).
    pub const fn set_is_unfold_all_bends(&mut self, is_unfold_all_bends: bool) {
        self.is_unfold_all_bends = is_unfold_all_bends;
    }
}

// ---------------------------------------------------------------------------
// §13.3 UnfoldFeature
// ---------------------------------------------------------------------------

/// A created unfold feature (§13.3).
#[derive(Clone, Debug)]
pub struct UnfoldFeature {
    id: UnfoldId,
    name: String,
    stationary_face: Option<FaceId>,
    /// The selection resolved at creation. `bendFaces` (§13.3) returns every
    /// face of each selected bend (both curved walls and the partner side
    /// faces) as they were resolved at creation — the expansion
    /// (`Na::SheetMetalUtil::expandBendFacesToFullGroups`) is geometric and
    /// unmodeled (UNCERTAIN SM-45); the model returns the selection as stored.
    /// With unfold-all on the documentation allows this to come back empty or
    /// to be emptied by the solve; face order within the array is
    /// undocumented (U-44).
    bend_faces: Vec<FaceId>,
    is_unfold_all_bends: bool,
    /// The paired refold, null when there is none (§13.3). The timeline's
    /// group mechanism that establishes the pairing is unmodeled;
    /// [`UnfoldFeatures::link_refold`] stands in for it (§13.4, UNCERTAIN
    /// SM-44).
    refold_pairing: Option<RefoldId>,
    can_be_edited: bool,
}

impl UnfoldFeature {
    fn new(id: UnfoldId, name: String, input: &UnfoldFeatureInput) -> Self {
        Self {
            id,
            name,
            stationary_face: input.stationary_face,
            bend_faces: input.bend_faces.clone(),
            is_unfold_all_bends: input.is_unfold_all_bends,
            refold_pairing: None,
            can_be_edited: true,
        }
    }

    /// The feature identity.
    #[must_use]
    pub const fn id(&self) -> UnfoldId {
        self.id
    }

    /// The feature name (§12.1 naming convention; unmeasured for unfolds,
    /// UNCERTAIN SM-44).
    #[must_use]
    pub fn name(&self) -> &str {
        &self.name
    }

    /// `canBeEdited` (§1.4 roll-back guard).
    #[must_use]
    pub const fn can_be_edited(&self) -> bool {
        self.can_be_edited
    }

    /// Sets `canBeEdited` (test support for the roll-back guard).
    pub const fn set_can_be_edited(&mut self, can_be_edited: bool) {
        self.can_be_edited = can_be_edited;
    }

    /// `refoldFeature` getter (§13.3): the paired refold, null when there is
    /// none.
    #[must_use]
    pub const fn refold_feature_id(&self) -> Option<RefoldId> {
        self.refold_pairing
    }

    /// `stationaryFace` getter (§13.3, preview).
    #[must_use]
    pub const fn stationary_face(&self) -> Option<FaceId> {
        self.stationary_face
    }

    /// `stationaryFace` setter on the feature (§13.3, roll-back, preview).
    ///
    /// Edit pattern (§1.10): the setter rebuilds a temporary input from the
    /// feature and applies the change through the input's own setter, so the
    /// argument checks are the input's checks — a null face fails with "Invalid
    /// stationaryFace argument" (code 3). The raw member additionally carries
    /// the code-2 literals `dcUnfold`, `stationaryRef`,
    /// `stationaryRef->getTargetObjectPath(facePath)` and `face` (the
    /// feature-side resolution chain, unrepresentable here) and the
    /// roll-back guard "The feature cannot be edited" (`0xd4`). The geometric
    /// checks are the input's (UNCERTAIN SM-45).
    ///
    /// # Errors
    /// [`SheetMetalError::BadApi`] with the null-face literal or the
    /// roll-back-guard literal.
    pub fn set_stationary_face(&mut self, face: Option<FaceId>) -> Result<bool, SheetMetalError> {
        if !self.can_be_edited {
            return Err(SheetMetalError::BadApi(FEATURE_CANNOT_BE_EDITED_MSG));
        }
        // The edit pattern: the input's setter performs the checks.
        let mut input = UnfoldFeatureInput::new();
        input.stationary_face = self.stationary_face;
        input.set_bend_faces(self.bend_faces.clone());
        input.is_unfold_all_bends = self.is_unfold_all_bends;
        input.set_stationary_face(face)?;
        self.stationary_face = input.stationary_face;
        Ok(true)
    }

    /// `bendFaces` getter (§13.3): the resolved bend faces (see the struct
    /// doc for the expansion residue, U-44).
    #[must_use]
    pub fn bend_faces(&self) -> &[FaceId] {
        &self.bend_faces
    }

    /// `isUnfoldAllBends` getter (§13.3).
    #[must_use]
    pub const fn is_unfold_all_bends(&self) -> bool {
        self.is_unfold_all_bends
    }

    /// `setUnfoldBends(isUnfoldAllBends, bendFaces = empty vector)`
    /// (§13.3, roll-back; `1807691f0`).
    ///
    /// Verified order: after the `canBeEdited` guard ("The feature cannot be
    /// edited", code 3), with `isUnfoldAllBends` false an empty list fails
    /// with "When isUnfoldAllBends is false, at least one bend face must be
    /// provided" (code 3) **before anything changes** (U-72). The change then
    /// edits through a rebuilt input: `isUnfoldAllBends` is applied first (a
    /// failure surfaces as the code-2 `input->isUnfoldAllBends_raw(...)`),
    /// then with the flag false the faces are stored (per-face geometric
    /// checks, unmodeled, UNCERTAIN SM-45), and with the flag true the stored
    /// selection is cleared and the passed faces are ignored (a failed clear
    /// would surface as "Failed to clear bend faces on unfold input.", code
    /// 3). The C++ default argument and an explicit empty vector reach the raw
    /// member identically (U-72 resolved for that point).
    ///
    /// # Errors
    /// [`SheetMetalError::BadApi`] with the roll-back-guard or the
    /// empty-selection literal.
    pub fn set_unfold_bends(
        &mut self,
        is_unfold_all_bends: bool,
        bend_faces: Vec<FaceId>,
    ) -> Result<bool, SheetMetalError> {
        if !self.can_be_edited {
            return Err(SheetMetalError::BadApi(FEATURE_CANNOT_BE_EDITED_MSG));
        }
        if !is_unfold_all_bends && bend_faces.is_empty() {
            return Err(SheetMetalError::BadApi(WHEN_FALSE_AT_LEAST_ONE_FACE_MSG));
        }
        // The edit applies through the rebuilt input; the per-face geometric
        // checks are unmodeled (UNCERTAIN SM-45).
        self.is_unfold_all_bends = is_unfold_all_bends;
        if is_unfold_all_bends {
            // When all is true the stored selection is cleared and the faces
            // are ignored (§13.3).
            self.bend_faces.clear();
        } else {
            self.bend_faces = bend_faces;
        }
        Ok(true)
    }
}

// ---------------------------------------------------------------------------
// §13.1 UnfoldFeatures
// ---------------------------------------------------------------------------

/// The unfold collection (§13.1).
#[derive(Clone, Debug, Default)]
pub struct UnfoldFeatures {
    features: Vec<UnfoldFeature>,
    count: u32,
}

impl UnfoldFeatures {
    /// An empty collection.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// `count` (§13.1).
    #[must_use]
    pub const fn count(&self) -> usize {
        self.features.len()
    }

    /// `item` (§13.1): the feature at `index`, null out of range. (The raw
    /// `item` throws BadApiCallError out of range, §1.10; the typed model
    /// returns null, mirroring the crate's other collections.)
    #[must_use]
    pub fn item(&self, index: usize) -> Option<&UnfoldFeature> {
        self.features.get(index)
    }

    /// `itemByName` (§13.1): exact-name match, null when absent.
    #[must_use]
    pub fn item_by_name(&self, name: &str) -> Option<&UnfoldFeature> {
        self.features.iter().find(|feature| feature.name == name)
    }

    /// `createInput(stationaryFace)` (§13.1): the factory — the face that
    /// stays put while the sheet unfolds. The raw factory rejects a null
    /// stationary face ("Invalid stationaryFace argument", `0x56`, code 3).
    ///
    /// # Errors
    /// [`SheetMetalError::BadApi`] with the null-face literal.
    pub fn create_input(
        &self,
        stationary_face: Option<FaceId>,
    ) -> Result<UnfoldFeatureInput, SheetMetalError> {
        let Some(stationary_face) = stationary_face else {
            return Err(SheetMetalError::BadApi(INVALID_STATIONARY_FACE_ARG_MSG));
        };
        let mut input = UnfoldFeatureInput::new();
        input.set_stationary_face(Some(stationary_face))?;
        Ok(input)
    }

    /// `add(input)` (§13.1): creates the unfold feature.
    ///
    /// The add-path validation refuses an empty bend-face selection with
    /// unfold-all off — "At least one bend face must be specified, or
    /// isUnfoldAllBends must be set to true" (code 3, §22.1/U-44). The
    /// geometric per-face and stationary-face checks (§13.5 step 2, §1.10) are
    /// unmodeled (UNCERTAIN SM-45). The feature then copies the input: the
    /// stationary face, the selection and the flag. Compute discards the
    /// resolved bend faces when unfold-all is on (§13.5 step 2).
    ///
    /// # Errors
    /// [`SheetMetalError::BadApi`] with the empty-selection literal (the only
    /// reachable refusal; the null/wrong-type literals are unrepresentable,
    /// the geometric refusals are unmodeled).
    pub fn add(&mut self, input: UnfoldFeatureInput) -> Result<UnfoldFeature, SheetMetalError> {
        if input.bend_faces.is_empty() && !input.is_unfold_all_bends {
            return Err(SheetMetalError::BadApi(AT_LEAST_ONE_BEND_FACE_MSG));
        }
        self.count += 1;
        // Naming by the flange/hem convention (first plain, nth "Unfold{n}") —
        // unmeasured for unfolds (UNCERTAIN SM-44).
        let name = if self.count <= 1 {
            "Unfold".to_owned()
        } else {
            format!("Unfold{}", self.count)
        };
        let feature = UnfoldFeature::new(UnfoldId::new(self.features.len() as u32), name, &input);
        self.features.push(feature.clone());
        Ok(feature)
    }

    /// Stands in for the timeline's group linkage (§13.4: the unfold and the
    /// refold are created together in a group; `DcUnfoldFeature::getAssociatedRefoldFeature`
    /// resolves the pairing). The internal mechanism is unmodeled
    /// (UNCERTAIN SM-44), so the link is applied explicitly. Returns false
    /// for an out-of-range index.
    pub fn link_refold(&mut self, index: usize, refold_id: RefoldId) -> bool {
        match self.features.get_mut(index) {
            Some(feature) => {
                feature.refold_pairing = Some(refold_id);
                true
            }
            None => false,
        }
    }
}

// ---------------------------------------------------------------------------
// §13.4 RefoldFeatureInput, RefoldFeature, RefoldFeatures
// ---------------------------------------------------------------------------

/// The refold input (§13.4): the unfold whose body gets refolded. The body
/// that gets refolded is the one that holds the unfold's stationary face.
#[derive(Clone, Debug, Default)]
pub struct RefoldFeatureInput {
    unfold_id: Option<UnfoldId>,
}

impl RefoldFeatureInput {
    /// An input with no unfold yet (the factory supplies it).
    #[must_use]
    pub const fn new() -> Self {
        Self { unfold_id: None }
    }

    /// `unfoldFeature` getter (§13.4): set by `createInput`; may be changed
    /// before `add`.
    #[must_use]
    pub const fn unfold_feature_id(&self) -> Option<UnfoldId> {
        self.unfold_id
    }

    /// `unfoldFeature` setter (`180739bc0`): rejects a null argument before
    /// replacing the stored unfold, so the previous value survives a failed
    /// call (§1.10).
    ///
    /// # Errors
    /// [`SheetMetalError::BadApi`] with the null literal.
    pub fn set_unfold_feature(
        &mut self,
        unfold: Option<UnfoldId>,
    ) -> Result<bool, SheetMetalError> {
        let Some(unfold) = unfold else {
            return Err(SheetMetalError::BadApi(INVALID_UNFOLD_FEATURE_ARG_MSG));
        };
        self.unfold_id = Some(unfold);
        Ok(true)
    }
}

/// A created refold feature (§13.4).
#[derive(Clone, Debug)]
pub struct RefoldFeature {
    id: RefoldId,
    name: String,
    /// The associated unfold. `RefoldFeature.unfoldFeature` (§13.4) is never
    /// null — the header explains this by the two features being created
    /// together in a group.
    unfold_id: UnfoldId,
}

impl RefoldFeature {
    /// The feature identity.
    #[must_use]
    pub const fn id(&self) -> RefoldId {
        self.id
    }

    /// The feature name (§12.1 naming convention; unmeasured for refolds,
    /// UNCERTAIN SM-44).
    #[must_use]
    pub fn name(&self) -> &str {
        &self.name
    }

    /// `unfoldFeature` getter (§13.4): never null.
    #[must_use]
    pub const fn unfold_feature_id(&self) -> UnfoldId {
        self.unfold_id
    }
}

/// The refold collection (§13.4).
#[derive(Clone, Debug, Default)]
pub struct RefoldFeatures {
    features: Vec<RefoldFeature>,
    count: u32,
}

impl RefoldFeatures {
    /// An empty collection.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// `count` (§13.4).
    #[must_use]
    pub const fn count(&self) -> usize {
        self.features.len()
    }

    /// `item` (§13.4): the feature at `index`, null out of range.
    #[must_use]
    pub fn item(&self, index: usize) -> Option<&RefoldFeature> {
        self.features.get(index)
    }

    /// `itemByName` (§13.4): exact-name match, null when absent.
    #[must_use]
    pub fn item_by_name(&self, name: &str) -> Option<&RefoldFeature> {
        self.features.iter().find(|feature| feature.name == name)
    }

    /// `createInput(unfold)` (§13.4): the factory — the body that gets
    /// refolded is the one that holds the unfold's stationary face. The raw
    /// factory rejects a null unfold ("Invalid unfold argument", `0x56`, code
    /// 3).
    ///
    /// # Errors
    /// [`SheetMetalError::BadApi`] with the null-unfold literal.
    pub fn create_input(
        &self,
        unfold: Option<&UnfoldFeature>,
    ) -> Result<RefoldFeatureInput, SheetMetalError> {
        let Some(unfold) = unfold else {
            return Err(SheetMetalError::BadApi(INVALID_UNFOLD_ARG_MSG));
        };
        let mut input = RefoldFeatureInput::new();
        input.set_unfold_feature(Some(unfold.id()))?;
        Ok(input)
    }

    /// `add(input)` (§13.4): creates the refold feature.
    ///
    /// Null on failure (`REFOLD_NO_VALID_INPUT`, `REFOLD_NO_BODY_INPUT`,
    /// §13.4). The typed model surfaces the reachable refusal — an input with
    /// no unfold feature — as a [`SheetMetalError::BadApi`] carrying the
    /// toolkit failure ID; the body-path and target-component refusals
    /// ([`refold_validate_inputs`]) are geometric and unmodeled (UNCERTAIN
    /// SM-45).
    ///
    /// # Errors
    /// [`SheetMetalError::BadApi`] with [`failure::REFOLD_NO_VALID_INPUT`].
    pub fn add(&mut self, input: RefoldFeatureInput) -> Result<RefoldFeature, SheetMetalError> {
        let Some(unfold_id) = input.unfold_id else {
            return Err(SheetMetalError::BadApi(failure::REFOLD_NO_VALID_INPUT));
        };
        self.count += 1;
        // Naming by the flange/hem convention (first plain, nth "Refold{n}") —
        // unmeasured for refolds (UNCERTAIN SM-44).
        let name = if self.count <= 1 {
            "Refold".to_owned()
        } else {
            format!("Refold{}", self.count)
        };
        let feature = RefoldFeature {
            id: RefoldId::new(self.features.len() as u32),
            name,
            unfold_id,
        };
        self.features.push(feature.clone());
        Ok(feature)
    }
}

// ---------------------------------------------------------------------------
// §13.5 compute path (the modelable steps)
// ---------------------------------------------------------------------------

/// §13.5 step 4 (`UnfoldComputeUtil::compute`, `181107870`): the split of the
/// solver's candidate bends by the stored selection.
///
/// The test is a plain membership lookup (linear search), so the **order** of
/// the selection does not matter, **duplicates** have no effect, and a
/// selected face that is not a candidate bend is silently ignored at this
/// stage. The returned list — the one handed to `ST::Unfold::mark_deformable`
/// (`180119ed0`), which records one kernel bend hint (`ufld::bend_hint`) per
/// face — holds every candidate **not** found in the selection, in candidate
/// order. With unfold-all on the split is skipped and the list is empty. An
/// empty selection with unfold-all off raises no error here: NaFusion10 does
/// not reject it; the public add request rejects the combination before
/// reaching the solver (§22.1/U-44, [`UnfoldFeatures::add`]).
#[must_use]
pub fn unfold_split_candidates(
    candidates: &[FaceId],
    selection: &[FaceId],
    unfold_all: bool,
) -> Vec<FaceId> {
    if unfold_all {
        return Vec::new();
    }
    candidates
        .iter()
        .copied()
        .filter(|candidate| !selection.contains(candidate))
        .collect()
}

/// §13.5 step 2 (`DcUnfoldFeature::compute`, `180ae9370`): the resolved bend
/// faces with unfold-all applied.
///
/// When unfold-all is on, the compute **discards** the resolved bend faces
/// before going on, so stored faces have no geometric effect in that mode;
/// otherwise the stored list is used as is. The resolution itself runs first
/// with the live compute status, so a stored bend-face reference that no
/// longer resolves can still add a reference-resolution diagnostic
/// ([`failure::UNFOLD_FEATURE_BENDFACE_REF_LOST`]) even when unfold-all is on
/// (the resolution is geometric, unmodeled, UNCERTAIN SM-45).
#[must_use]
pub fn unfold_effective_bend_faces(resolved: &[FaceId], unfold_all: bool) -> &[FaceId] {
    if unfold_all { &[] } else { resolved }
}

/// §13.5: the birthday the refold solver runs with.
///
/// `RefoldComputeUtil::isRefoldPossible` (`1810fa270`) and
/// `DcRefoldFeature::compute` (`180ad2b00`) pass the birthday of the
/// associated unfold feature (`DcRefoldFeature::getAssociatedUnfoldFeatureBirthday`,
/// `180ad30e0`) to the refold solver, which returns **0** when no unfold is
/// associated — so legacy solver behavior for refolds follows the unfold's
/// creation stamp, not the refold's.
#[must_use]
pub const fn refold_unfold_birthday(associated_unfold_birthday: Option<u64>) -> u64 {
    match associated_unfold_birthday {
        Some(birthday) => birthday,
        None => 0,
    }
}

/// §13.5: the refold request's input validation
/// (`ParametricSheetmetalRefoldRequest::hasValidInputsForRefold`,
/// `181903940`), in the verified order: an empty body path reports
/// [`failure::REFOLD_NO_BODY_INPUT`], a null target component reports
/// [`failure::REFOLD_NO_TARGET_COMPONENT`]. `RefoldComputeUtil::isRefoldPossible`
/// and `DcRefoldFeature::compute` also report `REFOLD_NO_BODY_INPUT`;
/// `DcFlatPatternFeature::compute` reports the same ID when the flat pattern
/// has no body to work from (§16). The failures are status-level
/// (`FusionErrorInterface::addError`), not API exceptions.
#[must_use]
pub fn refold_validate_inputs(
    body_path_empty: bool,
    target_component_null: bool,
) -> Option<&'static str> {
    if body_path_empty {
        return Some(failure::REFOLD_NO_BODY_INPUT);
    }
    if target_component_null {
        return Some(failure::REFOLD_NO_TARGET_COMPONENT);
    }
    None
}
