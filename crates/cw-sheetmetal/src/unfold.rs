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
//! Failure messages (code 3 unless noted):
//!
//! - [`UnfoldFeatures::create_input`]: a null stationary face;
//!   [`RefoldFeatures::create_input`]: a null unfold;
//! - the input's `stationaryFace` setter: a null face, then internal validation
//!   (code 2), then bend faces already set on another body. The geometric half
//!   (sheet-metal body in the component context, planarity) is unmodeled
//!   (UNCERTAIN SM-45); a non-planar stationary face and a non-cylindrical bend
//!   face each have their own message;
//! - the input's `bendFaces` setter: clears the stored list first, then per
//!   entry a null face, internal validation (code 2), faces on different
//!   bodies, faces not on the stationary face's body. A rejected entry leaves
//!   the earlier valid entries stored; an empty list (or null) simply clears
//!   the selection (§1.10);
//! - [`UnfoldFeatures::add`] / [`RefoldFeatures::add`]: a null input and an
//!   input not made by `createInput` — the typed model cannot hold a null or
//!   wrong-type input. The add-path validation additionally refuses an input
//!   without a stationary face and an empty selection with unfold-all off
//!   (code 3, §22.1/U-44) — modelled in [`UnfoldFeatures::add`]. The refold
//!   add refuses an unfold of another timeline and an unfold that already has
//!   its refold (code 3), and pairs the two features;
//! - [`UnfoldFeature::set_unfold_bends`] (edit pattern of §1.10): the roll-back
//!   guard, internal validation (code 2), an empty list with unfold-all off
//!   (code 3 — fails before anything changes, U-72), internal validation of the
//!   rebuilt input (code 2), a failed clear of the bend faces (code 3). The
//!   per-face check inside it is geometric and unmodeled (UNCERTAIN SM-45);
//! - the feature's `stationaryFace` setter: the roll-back gate (code 3), the
//!   input setter's null check (code 3), internal validation (code 2);
//! - [`RefoldFeatureInput::set_unfold_feature`]: a null unfold — the setter
//!   rejects null before replacing the stored unfold, so the previous value
//!   survives a failed call (§1.10).
//!
//! §13.4/§13.5: the refold's `unfoldFeature` getter is never null (the two
//! features are created together in a group); `UnfoldFeature.refoldFeature`
//! is the pairing as usually reported (*often* grouped) and null when there is
//! no refold. The internal grouping mode does not establish the timeline group
//! name a user sees (UNCERTAIN SM-44). Compute failures (`UNFOLD_ERROR`,
//! `UNFOLD_COLLISION`, `UNFOLD_FEATURE_BENDFACE_REF_LOST`,
//! `UNFOLD_FEATURE_NO_STATIONARY_FACE`, `UNFOLD_NO_BENDS_FOR_STATIONARAY`,
//! `NoStationaryEntity`, `RefoldComputeError`) and the refold's refusals
//! (`REFOLD_NO_VALID_INPUT`, `REFOLD_NO_BODY_INPUT`,
//! `REFOLD_NO_TARGET_COMPONENT`) are compute-status entries, not API
//! exceptions; the modelable steps are the free functions
//! [`unfold_split_candidates`], [`unfold_effective_bend_faces`],
//! [`refold_unfold_birthday`] and [`refold_validate_inputs`].
//!
//! Naming by the flange/hem convention (first plain `Unfold`/`Refold`, nth
//! `Unfold{n}`/`Refold{n}`) — unmeasured (UNCERTAIN SM-44). The standard
//! feature members (`nativeObject`, `createForAssemblyContext`) are not
//! modeled, mirroring the crate's other feature types. The UI facts
//! `CommandsInsideUnfold` and `UnfoldInsideOtherGroup` (§13.4) are command
//! layer, unmodeled.

use std::cell::RefCell;
use std::rc::Rc;

use cw_topology::FaceId;

use crate::error::{SheetMetalError, failure};
use crate::timeline::{Timeline, TimelineObject};
use crate::value::api;

/// The null-stationary-face message (createInput and the input's setter).
const INVALID_STATIONARY_FACE_ARG_MSG: &str = "Invalid stationaryFace argument";
/// The collection add's null-input message. The typed API passes the input by
/// value, so the null path is unrepresentable.
#[allow(dead_code)]
const INVALID_ARGUMENT_INPUT_MSG: &str = "Invalid argument input";
/// The collection add's wrong-type message. The typed model cannot hold a
/// wrong-type input.
#[allow(dead_code)]
const INPUT_NOT_FROM_CREATE_MSG: &str = "Input must be created using createInput()";
/// `RefoldFeatures.createInput`'s null-unfold message.
const INVALID_UNFOLD_ARG_MSG: &str = "Invalid unfold argument";
/// `RefoldFeatureInput.unfoldFeature` setter's null message.
const INVALID_UNFOLD_FEATURE_ARG_MSG: &str = "Invalid unfoldFeature argument";
/// The stationary-face planarity message (geometric, unmodeled standalone).
#[allow(dead_code)]
const STATIONARY_MUST_BE_PLANAR_MSG: &str = "The stationary face for unfold must be planar.";
/// The bend-face cylinder message (geometric, unmodeled standalone).
#[allow(dead_code)]
const BEND_FACE_MUST_BE_CYLINDRICAL_MSG: &str =
    "Each bend face for unfold must be cylindrical (inner or outer bend wall on sheet metal).";
/// The bendFaces setter's per-entry null message. A `Vec<FaceId>` cannot hold
/// a null, so the path is unrepresentable.
#[allow(dead_code)]
const INVALID_BEND_FACE_ARG_MSG: &str = "Invalid bend face argument";
/// The bendFaces setter's cross-body message.
#[allow(dead_code)]
const BEND_FACES_SAME_BODY_MSG: &str = "All bend faces must be on the same sheet metal body.";
/// The message shared by the bendFaces setter (against the stationary face's
/// body) and the stationaryFace setter (against bend faces already set).
#[allow(dead_code)]
const BEND_FACES_MATCH_STATIONARY_MSG: &str =
    "Bend faces must be on the same sheet metal body as the stationary face.";
/// The add-path validation: the empty-selection refusal with unfold-all off
/// (§22.1/U-44).
const AT_LEAST_ONE_BEND_FACE_MSG: &str =
    "At least one bend face must be specified, or isUnfoldAllBends must be set to true";
/// `setUnfoldBends`' empty-list refusal with unfold-all false (fails before
/// anything changes, U-72).
const WHEN_FALSE_AT_LEAST_ONE_FACE_MSG: &str =
    "When isUnfoldAllBends is false, at least one bend face must be provided";
/// The roll-back guard (also the feature `stationaryFace` setter's guard,
/// §1.4).
const FEATURE_CANNOT_BE_EDITED_MSG: &str = "The feature cannot be edited";
/// The refold add's refusal of an unfold that sits in another timeline (another
/// component's features).
const UNFOLD_NOT_IN_TIMELINE_MSG: &str = "The unfold feature is not in this component's timeline";
/// The refold add's refusal of an unfold that already has its refold (§13.4: an
/// unfold pairs with one refold).
const UNFOLD_ALREADY_REFOLDED_MSG: &str = "The unfold feature already has a refold";
/// The failed-clear message of `setUnfoldBends` with unfold-all true.
#[allow(dead_code)]
const FAILED_TO_CLEAR_BEND_FACES_MSG: &str = "Failed to clear bend faces on unfold input.";
/// The per-face check inside `setUnfoldBends` (geometric, unmodeled
/// standalone, UNCERTAIN SM-45).
#[allow(dead_code)]
const SET_UNFOLD_BENDS_FACE_INVALID_MSG: &str = "One or more bend faces are invalid for unfold: each must be a cylindrical sheet metal bend face on the same body as the stationary face and in this component context.";
/// The edit wrapper's description string.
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
/// Defaults: no stationary face (the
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

    /// `stationaryFace` getter: the stored
    /// face, null when unset.
    #[must_use]
    pub const fn stationary_face(&self) -> Option<FaceId> {
        self.stationary_face
    }

    /// `stationaryFace` setter.
    ///
    /// Order: a null face fails with "Invalid stationaryFace argument"
    /// (code 3); the internal resolutions fail with internal-validation
    /// errors (code 2, unrepresentable here). The geometric
    /// checks — the face must be on a sheet-metal body in the input's
    /// component context, must be **planar** ("The stationary face for unfold
    /// must be planar."), and must be on the same body as any bend
    /// faces already set ("Bend faces must be on the same sheet metal body as
    /// the stationary face.") — are unmodeled (UNCERTAIN SM-45).
    ///
    /// # Errors
    /// [`SheetMetalError::BadApi`] with the null-face literal.
    pub fn set_stationary_face(&mut self, face: Option<FaceId>) -> Result<bool, SheetMetalError> {
        api(|| {
            let Some(face) = face else {
                return Err(SheetMetalError::BadApi(INVALID_STATIONARY_FACE_ARG_MSG));
            };
            self.stationary_face = Some(face);
            Ok(true)
        })
    }

    /// `bendFaces` getter: the stored selection.
    #[must_use]
    pub fn bend_faces(&self) -> &[FaceId] {
        &self.bend_faces
    }

    /// `bendFaces` setter.
    ///
    /// The stored list is **cleared first** and then refilled entry by entry,
    /// so a rejected entry leaves the earlier valid entries stored (§1.10). An
    /// empty list (or null) simply clears the selection. Per entry the
    /// setter checks non-null ("Invalid bend face argument"), sheet-metal
    /// body and component context, cylindrical-or-elliptical-cylindrical
    /// ("Each bend face for unfold must be cylindrical (inner or outer bend
    /// wall on sheet metal)."), and that all faces are on one body
    /// matching the stationary face's body ("All bend faces must be on the
    /// same sheet metal body."; "Bend faces must be on the same sheet
    /// metal body as the stationary face."). The geometric checks are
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

/// The one record every handle of a created unfold shares.
#[derive(Debug)]
struct UnfoldRecord {
    id: UnfoldId,
    name: String,
    timeline: TimelineObject,
    stationary_face: Option<FaceId>,
    /// The selection resolved at creation. `bendFaces` (§13.3) returns every
    /// face of each selected bend (both curved walls and the partner side
    /// faces) as they were resolved at creation — the expansion to full bend
    /// groups is geometric and
    /// unmodeled (UNCERTAIN SM-45); the model returns the selection as stored.
    /// With unfold-all on the documentation allows this to come back empty or
    /// to be emptied by the solve; face order within the array is
    /// undocumented (U-44).
    bend_faces: Vec<FaceId>,
    is_unfold_all_bends: bool,
    /// The paired refold, null when there is none (§13.3). The refold's `add`
    /// sets it: the two features are created together in a group (§13.4), and
    /// the timeline group a user sees is unmodeled (UNCERTAIN SM-44).
    refold_pairing: Option<RefoldId>,
}

/// A created unfold feature (§13.3): a handle onto the feature's record — every
/// handle of the same feature (the one `add` returns, `item`, `itemByName`, a
/// refold's `unfoldFeature`) reads and edits the same state.
#[derive(Clone, Debug)]
pub struct UnfoldFeature {
    record: Rc<RefCell<UnfoldRecord>>,
}

impl UnfoldFeature {
    /// The feature identity.
    #[must_use]
    pub fn id(&self) -> UnfoldId {
        self.record.borrow().id
    }

    /// The feature name (§12.1 naming convention; unmeasured for unfolds,
    /// UNCERTAIN SM-44).
    #[must_use]
    pub fn name(&self) -> String {
        self.record.borrow().name.clone()
    }

    /// `timelineObject`: the feature's node in its timeline.
    #[must_use]
    pub fn timeline_object(&self) -> TimelineObject {
        self.record.borrow().timeline.clone()
    }

    /// `canBeEdited` (§1.4): the feature is rolled back to and not suppressed.
    #[must_use]
    pub fn can_be_edited(&self) -> bool {
        self.record.borrow().timeline.can_be_edited()
    }

    /// `refoldFeature` getter (§13.3): the paired refold, null when there is
    /// none.
    #[must_use]
    pub fn refold_feature_id(&self) -> Option<RefoldId> {
        self.record.borrow().refold_pairing
    }

    /// `stationaryFace` getter (§13.3, preview).
    #[must_use]
    pub fn stationary_face(&self) -> Option<FaceId> {
        self.record.borrow().stationary_face
    }

    /// The input the edit pattern (§1.10) rebuilds from the feature.
    fn rebuilt_input(&self) -> UnfoldFeatureInput {
        let record = self.record.borrow();
        UnfoldFeatureInput {
            stationary_face: record.stationary_face,
            bend_faces: record.bend_faces.clone(),
            is_unfold_all_bends: record.is_unfold_all_bends,
        }
    }

    /// `stationaryFace` setter on the feature (§13.3, roll-back, preview).
    ///
    /// Edit pattern (§1.10): after the roll-back gate ("The feature cannot be
    /// edited", code 3), the setter rebuilds a temporary input from the
    /// feature and applies the change through the input's own setter, so the
    /// argument checks are the input's checks — a null face fails with "Invalid
    /// stationaryFace argument" (code 3). The member additionally carries
    /// internal-validation failures (code 2) for the feature-side resolution
    /// chain (unrepresentable here). The geometric
    /// checks are the input's (UNCERTAIN SM-45). A failed call changes nothing.
    ///
    /// # Errors
    /// [`SheetMetalError::BadApi`] with the null-face literal or the
    /// roll-back-guard literal.
    pub fn set_stationary_face(&self, face: Option<FaceId>) -> Result<bool, SheetMetalError> {
        api(|| {
            self.record
                .borrow()
                .timeline
                .edit_gate(FEATURE_CANNOT_BE_EDITED_MSG)?;
            let mut input = self.rebuilt_input();
            input.set_stationary_face(face)?;
            self.record.borrow_mut().stationary_face = input.stationary_face;
            Ok(true)
        })
    }

    /// `bendFaces` getter (§13.3): the resolved bend faces (see the record
    /// doc for the expansion residue, U-44).
    #[must_use]
    pub fn bend_faces(&self) -> Vec<FaceId> {
        self.record.borrow().bend_faces.clone()
    }

    /// `isUnfoldAllBends` getter (§13.3).
    #[must_use]
    pub fn is_unfold_all_bends(&self) -> bool {
        self.record.borrow().is_unfold_all_bends
    }

    /// `setUnfoldBends(isUnfoldAllBends, bendFaces = empty vector)`
    /// (§13.3, roll-back).
    ///
    /// Order: after the roll-back gate ("The feature cannot be
    /// edited", code 3), with `isUnfoldAllBends` false an empty list fails
    /// with "When isUnfoldAllBends is false, at least one bend face must be
    /// provided" (code 3) **before anything changes** (U-72). The change then
    /// edits through a rebuilt input: `isUnfoldAllBends` is applied first (a
    /// failure surfaces as a code-2 internal-validation error),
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
        &self,
        is_unfold_all_bends: bool,
        bend_faces: Vec<FaceId>,
    ) -> Result<bool, SheetMetalError> {
        api(|| {
            self.record
                .borrow()
                .timeline
                .edit_gate(FEATURE_CANNOT_BE_EDITED_MSG)?;
            if !is_unfold_all_bends && bend_faces.is_empty() {
                return Err(SheetMetalError::BadApi(WHEN_FALSE_AT_LEAST_ONE_FACE_MSG));
            }
            // The edit applies through the rebuilt input; the per-face geometric
            // checks are unmodeled (UNCERTAIN SM-45).
            let mut input = self.rebuilt_input();
            input.set_is_unfold_all_bends(is_unfold_all_bends);
            if is_unfold_all_bends {
                // When all is true the stored selection is cleared and the faces
                // are ignored (§13.3).
                input.set_bend_faces(Vec::new());
            } else {
                input.set_bend_faces(bend_faces);
            }
            let mut record = self.record.borrow_mut();
            record.is_unfold_all_bends = input.is_unfold_all_bends;
            record.bend_faces = input.bend_faces;
            Ok(true)
        })
    }
}

// ---------------------------------------------------------------------------
// §13.1 UnfoldFeatures
// ---------------------------------------------------------------------------

/// The unfold collection (§13.1).
#[derive(Debug, Default)]
pub struct UnfoldFeatures {
    records: Rc<RefCell<Vec<Rc<RefCell<UnfoldRecord>>>>>,
    count: u32,
    timeline: Timeline,
}

impl UnfoldFeatures {
    /// An empty collection with a timeline of its own.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// An empty collection whose features go into `timeline`.
    #[must_use]
    pub fn with_timeline(timeline: &Timeline) -> Self {
        Self {
            timeline: timeline.clone(),
            ..Self::default()
        }
    }

    /// The timeline the collection's features sit in.
    #[must_use]
    pub fn timeline(&self) -> Timeline {
        self.timeline.clone()
    }

    /// `count` (§13.1).
    #[must_use]
    pub fn count(&self) -> usize {
        self.records.borrow().len()
    }

    /// `item` (§13.1): the feature at `index`, null out of range. (The raw
    /// `item` throws BadApiCallError out of range, §1.10; the typed model
    /// returns null, mirroring the crate's other collections.)
    #[must_use]
    pub fn item(&self, index: usize) -> Option<UnfoldFeature> {
        let record = Rc::clone(self.records.borrow().get(index)?);
        Some(UnfoldFeature { record })
    }

    /// `itemByName` (§13.1): exact-name match, null when absent.
    #[must_use]
    pub fn item_by_name(&self, name: &str) -> Option<UnfoldFeature> {
        let record = self
            .records
            .borrow()
            .iter()
            .find(|record| record.borrow().name == name)
            .cloned()?;
        Some(UnfoldFeature { record })
    }

    /// `createInput(stationaryFace)` (§13.1): the factory — the face that
    /// stays put while the sheet unfolds. The factory rejects a null
    /// stationary face ("Invalid stationaryFace argument", code 3).
    ///
    /// # Errors
    /// [`SheetMetalError::BadApi`] with the null-face literal.
    pub fn create_input(
        &self,
        stationary_face: Option<FaceId>,
    ) -> Result<UnfoldFeatureInput, SheetMetalError> {
        api(|| {
            let Some(stationary_face) = stationary_face else {
                return Err(SheetMetalError::BadApi(INVALID_STATIONARY_FACE_ARG_MSG));
            };
            let mut input = UnfoldFeatureInput::new();
            input.set_stationary_face(Some(stationary_face))?;
            Ok(input)
        })
    }

    /// `add(input)` (§13.1): creates the unfold feature.
    ///
    /// The add-path validation refuses an input without a stationary face
    /// ("Invalid stationaryFace argument", code 3 — reachable through
    /// [`UnfoldFeatureInput::new`], which the factory never returns; the unfold
    /// always needs the face that stays put, unfold-all or not) and an empty
    /// bend-face selection with unfold-all off — "At least one bend face must
    /// be specified, or isUnfoldAllBends must be set to true" (code 3,
    /// §22.1/U-44). The geometric per-face and stationary-face checks (§13.5
    /// step 2, §1.10) are unmodeled (UNCERTAIN SM-45). The feature then copies
    /// the input: the stationary face, the selection and the flag. Compute
    /// discards the resolved bend faces when unfold-all is on (§13.5 step 2).
    /// The feature goes into the timeline at the marker.
    ///
    /// # Errors
    /// [`SheetMetalError::BadApi`] with the missing-face or the
    /// empty-selection literal (the null/wrong-type literals are
    /// unrepresentable, the geometric refusals are unmodeled).
    pub fn add(&mut self, input: UnfoldFeatureInput) -> Result<UnfoldFeature, SheetMetalError> {
        api(|| {
            if input.stationary_face.is_none() {
                return Err(SheetMetalError::BadApi(INVALID_STATIONARY_FACE_ARG_MSG));
            }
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
            let record = Rc::new(RefCell::new(UnfoldRecord {
                id: UnfoldId::new(self.records.borrow().len() as u32),
                name,
                timeline: self.timeline.insert(),
                stationary_face: input.stationary_face,
                bend_faces: input.bend_faces,
                is_unfold_all_bends: input.is_unfold_all_bends,
                refold_pairing: None,
            }));
            self.records.borrow_mut().push(Rc::clone(&record));
            Ok(UnfoldFeature { record })
        })
    }
}

// ---------------------------------------------------------------------------
// §13.4 RefoldFeatureInput, RefoldFeature, RefoldFeatures
// ---------------------------------------------------------------------------

/// The refold input (§13.4): the unfold whose body gets refolded. The body
/// that gets refolded is the one that holds the unfold's stationary face.
///
/// The input holds the unfold feature itself, not an id, so it can only name a
/// feature that was created.
#[derive(Clone, Debug, Default)]
pub struct RefoldFeatureInput {
    unfold: Option<UnfoldFeature>,
}

impl RefoldFeatureInput {
    /// An input with no unfold yet (the factory supplies it).
    #[must_use]
    pub const fn new() -> Self {
        Self { unfold: None }
    }

    /// `unfoldFeature` getter (§13.4): set by `createInput`; may be changed
    /// before `add`.
    #[must_use]
    pub fn unfold_feature(&self) -> Option<UnfoldFeature> {
        self.unfold.clone()
    }

    /// The identity of [`Self::unfold_feature`].
    #[must_use]
    pub fn unfold_feature_id(&self) -> Option<UnfoldId> {
        self.unfold.as_ref().map(UnfoldFeature::id)
    }

    /// `unfoldFeature` setter: rejects a null argument before
    /// replacing the stored unfold, so the previous value survives a failed
    /// call (§1.10).
    ///
    /// # Errors
    /// [`SheetMetalError::BadApi`] with the null literal.
    pub fn set_unfold_feature(
        &mut self,
        unfold: Option<&UnfoldFeature>,
    ) -> Result<bool, SheetMetalError> {
        api(|| {
            let Some(unfold) = unfold else {
                return Err(SheetMetalError::BadApi(INVALID_UNFOLD_FEATURE_ARG_MSG));
            };
            self.unfold = Some(unfold.clone());
            Ok(true)
        })
    }
}

/// The one record every handle of a created refold shares.
#[derive(Debug)]
struct RefoldRecord {
    id: RefoldId,
    name: String,
    timeline: TimelineObject,
    /// The associated unfold. `RefoldFeature.unfoldFeature` (§13.4) is never
    /// null — the two features are created together in a group.
    unfold: UnfoldFeature,
}

/// A created refold feature (§13.4): a handle onto the feature's record.
#[derive(Clone, Debug)]
pub struct RefoldFeature {
    record: Rc<RefoldRecord>,
}

impl RefoldFeature {
    /// The feature identity.
    #[must_use]
    pub fn id(&self) -> RefoldId {
        self.record.id
    }

    /// The feature name (§12.1 naming convention; unmeasured for refolds,
    /// UNCERTAIN SM-44).
    #[must_use]
    pub fn name(&self) -> String {
        self.record.name.clone()
    }

    /// `timelineObject`: the feature's node in its timeline.
    #[must_use]
    pub fn timeline_object(&self) -> TimelineObject {
        self.record.timeline.clone()
    }

    /// `unfoldFeature` getter (§13.4): never null.
    #[must_use]
    pub fn unfold_feature(&self) -> UnfoldFeature {
        self.record.unfold.clone()
    }

    /// The identity of [`Self::unfold_feature`].
    #[must_use]
    pub fn unfold_feature_id(&self) -> UnfoldId {
        self.record.unfold.id()
    }
}

/// The refold collection (§13.4).
#[derive(Debug, Default)]
pub struct RefoldFeatures {
    records: Rc<RefCell<Vec<Rc<RefoldRecord>>>>,
    count: u32,
    timeline: Timeline,
}

impl RefoldFeatures {
    /// An empty collection with a timeline of its own.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// An empty collection whose features go into `timeline` — the timeline of
    /// the unfolds it refolds.
    #[must_use]
    pub fn with_timeline(timeline: &Timeline) -> Self {
        Self {
            timeline: timeline.clone(),
            ..Self::default()
        }
    }

    /// The timeline the collection's features sit in.
    #[must_use]
    pub fn timeline(&self) -> Timeline {
        self.timeline.clone()
    }

    /// `count` (§13.4).
    #[must_use]
    pub fn count(&self) -> usize {
        self.records.borrow().len()
    }

    /// `item` (§13.4): the feature at `index`, null out of range.
    #[must_use]
    pub fn item(&self, index: usize) -> Option<RefoldFeature> {
        let record = Rc::clone(self.records.borrow().get(index)?);
        Some(RefoldFeature { record })
    }

    /// `itemByName` (§13.4): exact-name match, null when absent.
    #[must_use]
    pub fn item_by_name(&self, name: &str) -> Option<RefoldFeature> {
        let record = self
            .records
            .borrow()
            .iter()
            .find(|record| record.name == name)
            .cloned()?;
        Some(RefoldFeature { record })
    }

    /// `createInput(unfold)` (§13.4): the factory — the body that gets
    /// refolded is the one that holds the unfold's stationary face. The
    /// factory rejects a null unfold ("Invalid unfold argument", code 3).
    ///
    /// # Errors
    /// [`SheetMetalError::BadApi`] with the null-unfold literal.
    pub fn create_input(
        &self,
        unfold: Option<&UnfoldFeature>,
    ) -> Result<RefoldFeatureInput, SheetMetalError> {
        api(|| {
            let Some(unfold) = unfold else {
                return Err(SheetMetalError::BadApi(INVALID_UNFOLD_ARG_MSG));
            };
            let mut input = RefoldFeatureInput::new();
            input.set_unfold_feature(Some(unfold))?;
            Ok(input)
        })
    }

    /// `add(input)` (§13.4): creates the refold feature and pairs it with its
    /// unfold, so the unfold's `refoldFeature` reports it.
    ///
    /// Refusals, in order, all code 3 and before anything changes: an input
    /// with no unfold feature ([`failure::REFOLD_NO_VALID_INPUT`], a compute
    /// status the typed model surfaces as the error), an unfold in another
    /// timeline (another component's features), and an unfold that already has
    /// its refold. The body-path and target-component refusals
    /// ([`refold_validate_inputs`]) are geometric and unmodeled (UNCERTAIN
    /// SM-45). The feature goes into the timeline at the marker.
    ///
    /// # Errors
    /// [`SheetMetalError::BadApi`] with the first failing refusal.
    pub fn add(&mut self, input: RefoldFeatureInput) -> Result<RefoldFeature, SheetMetalError> {
        api(|| {
            let Some(unfold) = input.unfold else {
                return Err(SheetMetalError::BadApi(failure::REFOLD_NO_VALID_INPUT));
            };
            {
                let unfold_record = unfold.record.borrow();
                if !unfold_record.timeline.timeline().ptr_eq(&self.timeline) {
                    return Err(SheetMetalError::BadApi(UNFOLD_NOT_IN_TIMELINE_MSG));
                }
                if unfold_record.refold_pairing.is_some() {
                    return Err(SheetMetalError::BadApi(UNFOLD_ALREADY_REFOLDED_MSG));
                }
            }
            self.count += 1;
            // Naming by the flange/hem convention (first plain, nth "Refold{n}") —
            // unmeasured for refolds (UNCERTAIN SM-44).
            let name = if self.count <= 1 {
                "Refold".to_owned()
            } else {
                format!("Refold{}", self.count)
            };
            let id = RefoldId::new(self.records.borrow().len() as u32);
            unfold.record.borrow_mut().refold_pairing = Some(id);
            let record = Rc::new(RefoldRecord {
                id,
                name,
                timeline: self.timeline.insert(),
                unfold,
            });
            self.records.borrow_mut().push(Rc::clone(&record));
            Ok(RefoldFeature { record })
        })
    }
}

// ---------------------------------------------------------------------------
// §13.5 compute path (the modelable steps)
// ---------------------------------------------------------------------------

/// §13.5 step 4 (the unfold compute): the split of the
/// solver's candidate bends by the stored selection.
///
/// The test is a plain membership lookup (linear search), so the **order** of
/// the selection does not matter, **duplicates** have no effect, and a
/// selected face that is not a candidate bend is silently ignored at this
/// stage. The returned list — the one handed to the unfold solver, which
/// records one bend hint per face — holds every candidate **not** found in
/// the selection, in candidate order. With unfold-all on the split is skipped
/// and the list is empty. An empty selection with unfold-all off raises no
/// error here: the compute does not reject it; the public add request rejects
/// the combination before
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

/// §13.5 step 2 (the unfold feature compute): the resolved bend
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
/// The refold feasibility check and the refold compute pass the birthday of
/// the associated unfold feature to the refold solver; the birthday is **0**
/// when no unfold is associated — so legacy solver behavior for refolds
/// follows the unfold's
/// creation stamp, not the refold's.
#[must_use]
pub const fn refold_unfold_birthday(associated_unfold_birthday: Option<u64>) -> u64 {
    match associated_unfold_birthday {
        Some(birthday) => birthday,
        None => 0,
    }
}

/// §13.5: the refold request's input validation, in order: an empty body path
/// reports [`failure::REFOLD_NO_BODY_INPUT`], a null target component reports
/// [`failure::REFOLD_NO_TARGET_COMPONENT`]. The refold feasibility check and
/// the refold compute also report `REFOLD_NO_BODY_INPUT`; the flat-pattern
/// compute reports the same ID when the flat pattern has no body to work from
/// (§16). The failures are compute-status entries, not API exceptions.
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

// ---------------------------------------------------------------------------
// Tests: the add-path refusals, the refold pairing and the shared feature record
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;
    use cw_features::FeatureErrorCode;

    fn unfold_in(unfolds: &mut UnfoldFeatures, stationary: u32, bend: u32) -> UnfoldFeature {
        let mut input = unfolds.create_input(Some(FaceId::new(stationary))).unwrap();
        input.set_bend_faces(vec![FaceId::new(bend)]);
        unfolds.add(input).unwrap()
    }

    #[test]
    fn an_unfold_needs_its_stationary_face_even_with_unfold_all() {
        let mut unfolds = UnfoldFeatures::new();
        let mut input = UnfoldFeatureInput::new();
        input.set_is_unfold_all_bends(true);
        let err = unfolds.add(input).expect_err("no stationary face");
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(err.message(), INVALID_STATIONARY_FACE_ARG_MSG);
        assert_eq!(
            cw_features::get_last_error().message(),
            INVALID_STATIONARY_FACE_ARG_MSG
        );
        // The input setter refuses a null face and logs it too.
        cw_features::clear_last_error();
        let mut input = UnfoldFeatureInput::new();
        assert!(input.set_stationary_face(None).is_err());
        assert_eq!(
            cw_features::get_last_error().code(),
            FeatureErrorCode::BadApiCallError
        );
        assert_eq!(input.stationary_face(), None);
        assert_eq!(unfolds.count(), 0);
        assert_eq!(unfolds.timeline().count(), 0);
    }

    #[test]
    fn the_refold_pairs_with_its_unfold() {
        let mut unfolds = UnfoldFeatures::new();
        let mut refolds = RefoldFeatures::with_timeline(&unfolds.timeline());
        let unfold = unfold_in(&mut unfolds, 7, 1);
        assert_eq!(unfold.refold_feature_id(), None);
        let input = refolds.create_input(Some(&unfold)).unwrap();
        let refold = refolds.add(input).unwrap();
        assert_eq!(refold.unfold_feature_id(), unfold.id());
        // The handle `add` returned and the collection's item both see the pairing.
        assert_eq!(unfold.refold_feature_id(), Some(refold.id()));
        assert_eq!(
            unfolds.item(0).unwrap().refold_feature_id(),
            Some(refold.id())
        );
        assert_eq!(unfolds.timeline().count(), 2);
    }

    #[test]
    fn a_second_refold_for_the_same_unfold_is_refused() {
        let mut unfolds = UnfoldFeatures::new();
        let mut refolds = RefoldFeatures::with_timeline(&unfolds.timeline());
        let unfold = unfold_in(&mut unfolds, 7, 1);
        let first = refolds
            .add(refolds.create_input(Some(&unfold)).unwrap())
            .unwrap();
        let err = refolds
            .add(refolds.create_input(Some(&unfold)).unwrap())
            .expect_err("second refold");
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(err.message(), UNFOLD_ALREADY_REFOLDED_MSG);
        assert_eq!(refolds.count(), 1);
        assert_eq!(unfold.refold_feature_id(), Some(first.id()));
    }

    #[test]
    fn a_refold_of_another_components_unfold_is_refused() {
        let mut other_unfolds = UnfoldFeatures::new();
        let foreign = unfold_in(&mut other_unfolds, 7, 1);
        let mut unfolds = UnfoldFeatures::new();
        let _own = unfold_in(&mut unfolds, 7, 1);
        let mut refolds = RefoldFeatures::with_timeline(&unfolds.timeline());
        let err = refolds
            .add(refolds.create_input(Some(&foreign)).unwrap())
            .expect_err("foreign unfold");
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(err.message(), UNFOLD_NOT_IN_TIMELINE_MSG);
        assert_eq!(refolds.count(), 0);
        assert_eq!(foreign.refold_feature_id(), None);
        // An input without an unfold reports the compute refusal.
        let err = refolds
            .add(RefoldFeatureInput::new())
            .expect_err("no unfold");
        assert_eq!(err.message(), failure::REFOLD_NO_VALID_INPUT);
    }

    #[test]
    fn unfold_edits_need_the_roll_back_and_share_the_record() {
        let mut unfolds = UnfoldFeatures::new();
        let unfold = unfold_in(&mut unfolds, 7, 1);
        // At the end of the timeline the edit fails and changes nothing.
        let err = unfold
            .set_unfold_bends(false, vec![FaceId::new(2)])
            .expect_err("not rolled back");
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(err.message(), FEATURE_CANNOT_BE_EDITED_MSG);
        let err = unfold
            .set_stationary_face(Some(FaceId::new(8)))
            .expect_err("not rolled back");
        assert_eq!(err.message(), FEATURE_CANNOT_BE_EDITED_MSG);
        assert_eq!(unfold.bend_faces(), vec![FaceId::new(1)]);
        assert_eq!(unfold.stationary_face(), Some(FaceId::new(7)));

        assert!(unfold.timeline_object().roll_to(true));
        // The empty-selection refusal changes nothing (U-72).
        let err = unfold
            .set_unfold_bends(false, vec![])
            .expect_err("empty selection");
        assert_eq!(err.message(), WHEN_FALSE_AT_LEAST_ONE_FACE_MSG);
        assert_eq!(unfold.bend_faces(), vec![FaceId::new(1)]);
        // A null stationary face is refused and the previous face survives.
        let err = unfold
            .set_stationary_face(None)
            .expect_err("null stationary face");
        assert_eq!(err.message(), INVALID_STATIONARY_FACE_ARG_MSG);
        assert_eq!(unfold.stationary_face(), Some(FaceId::new(7)));

        assert!(
            unfold
                .set_unfold_bends(false, vec![FaceId::new(3)])
                .unwrap()
        );
        assert!(unfold.set_stationary_face(Some(FaceId::new(8))).unwrap());
        // Every handle of the feature sees the edit.
        let item = unfolds.item(0).unwrap();
        assert_eq!(item.bend_faces(), vec![FaceId::new(3)]);
        assert_eq!(item.stationary_face(), Some(FaceId::new(8)));
        // Unfold-all clears the stored selection and ignores the faces.
        assert!(unfold.set_unfold_bends(true, vec![FaceId::new(5)]).unwrap());
        assert!(item.is_unfold_all_bends());
        assert!(item.bend_faces().is_empty());
    }
}
