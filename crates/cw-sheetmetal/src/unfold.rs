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
//! Failure messages (code 3):
//!
//! - [`UnfoldFeatures::create_input`]: a null stationary face;
//!   [`RefoldFeatures::create_input`]: a null unfold;
//! - the input's `stationaryFace` setter: a null face, a face that is not on a
//!   sheet-metal body of the design, a face that is not flat, a face on another body
//!   than the bend faces already chosen; a refused face keeps the previous one;
//! - the input's `bendFaces` setter: clears the stored list first, then per entry a
//!   face that is not on a sheet-metal body of the design, a face that is not curved,
//!   faces on different bodies, a face not on the stationary face's body. A rejected
//!   entry leaves the earlier valid entries stored; an empty list simply clears the
//!   selection (§1.10);
//! - [`UnfoldFeatures::add`]: no stationary face, an empty selection with unfold-all
//!   off, the setter checks again against the bodies at the marker, a selected face
//!   that is not a wall of a bend, then the compute (the stationary face must still
//!   be there, and with unfold-all at least one bend must be found);
//! - [`RefoldFeatures::add`]: an unfold of another timeline and an unfold that already
//!   has its refold, then the compute;
//! - [`UnfoldFeature::set_unfold_bends`] (an edit, §1.10): the roll-back guard, an
//!   empty list with unfold-all off (before anything changes), then a face the
//!   selection cannot use;
//! - the feature's `stationaryFace` setter: the roll-back guard, then the input
//!   setter's checks;
//! - [`RefoldFeatureInput::set_unfold_feature`]: a null unfold — the previous value
//!   survives a failed call (§1.10).
//!
//! §13.4/§13.5: the refold's `unfoldFeature` getter is never null.
//! `UnfoldFeature.refoldFeature` reads the unfold's refold while that refold is in the
//! timeline (suppressed or not); deleting the refold ends the pairing, and the unfold
//! can then take a new refold.
//!
//! Unfolds and refolds are numbered on their own counters from 1 (`Unfold{n}`,
//! `Refold{n}`). The standard feature members (`nativeObject`,
//! `createForAssemblyContext`) are not part of this crate's feature types.

use std::cell::RefCell;
use std::rc::{Rc, Weak};

use crate::body::{BodyKey, FaceKind, FaceRef, SheetBody};
use crate::error::{SheetMetalError, failure};
use crate::geometry;
use crate::parameters::ParameterStore;
use crate::timeline::{
    BodySet, CANNOT_BE_EDITED_MSG, ComputeStep, NameClass, Timeline, TimelineObject,
};
use crate::value::api;

/// A null stationary face (the factory and the input's setter).
const NO_STATIONARY_FACE_MSG: &str = "a stationary face is required";
/// A null unfold (the refold factory and the refold input's setter).
const NO_UNFOLD_MSG: &str = "an unfold feature is required";
/// A face that is not a face of a sheet-metal body of the design.
const FACE_NOT_IN_DESIGN_MSG: &str =
    "the face does not belong to a sheet-metal body of this design";
/// A stationary face that is not flat.
const STATIONARY_NOT_FLAT_MSG: &str = "the stationary face must be a flat face of the sheet";
/// A bend face that is not curved.
const BEND_FACE_NOT_CURVED_MSG: &str = "each bend face must be a curved face of the sheet";
/// Bend faces on more than one body.
const BEND_FACES_ONE_BODY_MSG: &str = "all bend faces must lie on one sheet-metal body";
/// Bend faces on another body than the stationary face.
const BEND_FACES_STATIONARY_BODY_MSG: &str =
    "the bend faces must lie on the same body as the stationary face";
/// A selected curved face that is not a wall of a bend.
const NOT_A_BEND_WALL_MSG: &str = "each selected face must be a wall of a bend";
/// An empty selection with unfold-all off, at `add`.
const NOTHING_TO_UNFOLD_MSG: &str = "select at least one bend face or unfold every bend";
/// An empty selection with unfold-all off, in `setUnfoldBends`.
const EMPTY_SELECTION_MSG: &str = "without unfold-all, at least one bend face is required";
/// A face `setUnfoldBends` cannot use.
const UNFOLD_BENDS_FACE_INVALID_MSG: &str =
    "every bend face must be a curved face on the stationary face's body";
/// The refold add's refusal of an unfold of another component's timeline.
const UNFOLD_NOT_IN_TIMELINE_MSG: &str = "the unfold feature belongs to another component";
/// The refold add's refusal of an unfold that already has its refold.
const UNFOLD_ALREADY_REFOLDED_MSG: &str = "the unfold feature already has a refold";

/// The body a face belongs to, if it is a face of a sheet body at the marker.
fn face_body(bodies: &BodySet, face: FaceRef) -> Result<&SheetBody, SheetMetalError> {
    bodies
        .body_of_face(face)
        .ok_or(SheetMetalError::BadApi(FACE_NOT_IN_DESIGN_MSG))
}

/// The set-time check of a stationary face: on a body of the design, flat, and on the
/// body of the bend faces already chosen.
fn check_stationary(
    bodies: &BodySet,
    face: FaceRef,
    bend_faces: &[FaceRef],
) -> Result<(), SheetMetalError> {
    let body = face_body(bodies, face)?;
    if !matches!(
        body.face_kind(face),
        Some(FaceKind::Reference | FaceKind::Opposite)
    ) {
        return Err(SheetMetalError::BadApi(STATIONARY_NOT_FLAT_MSG));
    }
    if bend_faces.iter().any(|f| f.body() != face.body()) {
        return Err(SheetMetalError::BadApi(BEND_FACES_STATIONARY_BODY_MSG));
    }
    Ok(())
}

/// The set-time check of one bend face: on a body of the design, curved, on the body of
/// the faces before it and on the stationary face's body.
fn check_bend_face(
    bodies: &BodySet,
    face: FaceRef,
    previous: &[FaceRef],
    stationary: Option<FaceRef>,
) -> Result<(), SheetMetalError> {
    let body = face_body(bodies, face)?;
    if !matches!(body.face_surface(face), Some(cw_geom::Surface::Cylinder(_))) {
        return Err(SheetMetalError::BadApi(BEND_FACE_NOT_CURVED_MSG));
    }
    if previous.iter().any(|f| f.body() != face.body()) {
        return Err(SheetMetalError::BadApi(BEND_FACES_ONE_BODY_MSG));
    }
    if stationary.is_some_and(|s| s.body() != face.body()) {
        return Err(SheetMetalError::BadApi(BEND_FACES_STATIONARY_BODY_MSG));
    }
    Ok(())
}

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

/// The unfold input (§13.2): the face that stays put while the sheet unfolds, the bend
/// faces to unfold (one curved wall of a bend is enough: `add` takes in the whole bend),
/// and the unfold-all flag.
///
/// Defaults: no stationary face (the factory supplies it), an **empty** bend-face
/// selection and `isUnfoldAllBends` **false**. The selection is not used when
/// `isUnfoldAllBends` is true (§13.2). An input made by the factory checks its faces
/// against the design's bodies when they are set; an input made with
/// [`UnfoldFeatureInput::new`] has no design yet and is checked at `add`.
#[derive(Clone, Debug)]
pub struct UnfoldFeatureInput {
    timeline: Option<Timeline>,
    stationary_face: Option<FaceRef>,
    bend_faces: Vec<FaceRef>,
    is_unfold_all_bends: bool,
}

impl Default for UnfoldFeatureInput {
    fn default() -> Self {
        Self::new()
    }
}

impl UnfoldFeatureInput {
    /// An input with no design, no stationary face, an empty selection and unfold-all off
    /// (§13.2 defaults).
    #[must_use]
    pub const fn new() -> Self {
        Self {
            timeline: None,
            stationary_face: None,
            bend_faces: Vec::new(),
            is_unfold_all_bends: false,
        }
    }

    /// `stationaryFace` getter: the stored face, null when unset.
    #[must_use]
    pub const fn stationary_face(&self) -> Option<FaceRef> {
        self.stationary_face
    }

    /// `stationaryFace` setter: a null face fails (code 3); so does a face that is not a
    /// face of a sheet-metal body of the design, a face that is not flat, and a face on
    /// another body than the bend faces already chosen. A failed call keeps the previous
    /// face.
    ///
    /// # Errors
    /// [`SheetMetalError::BadApi`] with the failing check's message.
    pub fn set_stationary_face(&mut self, face: Option<FaceRef>) -> Result<bool, SheetMetalError> {
        api(|| {
            let face = face.ok_or(SheetMetalError::BadApi(NO_STATIONARY_FACE_MSG))?;
            if let Some(timeline) = &self.timeline {
                timeline.with_bodies(|bodies| check_stationary(bodies, face, &self.bend_faces))?;
            }
            self.stationary_face = Some(face);
            Ok(true)
        })
    }

    /// `bendFaces` getter: the stored selection.
    #[must_use]
    pub fn bend_faces(&self) -> &[FaceRef] {
        &self.bend_faces
    }

    /// `bendFaces` setter. The stored list is **cleared first** and then refilled entry by
    /// entry, so a rejected entry leaves the earlier valid entries stored (§1.10); an empty
    /// list simply clears the selection. Each face must be a curved face of a sheet-metal
    /// body of the design, on the body of the faces before it and on the stationary face's
    /// body. A curved face that is not a bend wall (a hole wall, say) passes here; `add`
    /// refuses it.
    ///
    /// # Errors
    /// [`SheetMetalError::BadApi`] with the first failing check's message.
    pub fn set_bend_faces(&mut self, faces: Vec<FaceRef>) -> Result<bool, SheetMetalError> {
        api(|| {
            self.bend_faces.clear();
            for face in faces {
                if let Some(timeline) = &self.timeline {
                    timeline.with_bodies(|bodies| {
                        check_bend_face(bodies, face, &self.bend_faces, self.stationary_face)
                    })?;
                }
                self.bend_faces.push(face);
            }
            Ok(true)
        })
    }

    /// `isUnfoldAllBends` getter: default **false** (§13.2).
    #[must_use]
    pub const fn is_unfold_all_bends(&self) -> bool {
        self.is_unfold_all_bends
    }

    /// `isUnfoldAllBends` setter (a plain flag).
    pub const fn set_is_unfold_all_bends(&mut self, is_unfold_all_bends: bool) {
        self.is_unfold_all_bends = is_unfold_all_bends;
    }
}

// ---------------------------------------------------------------------------
// §13.3 UnfoldFeature
// ---------------------------------------------------------------------------

/// What an unfold's last compute flattened: the body, the face that stayed put and the
/// bends — what its refold folds back.
#[derive(Clone, Debug, PartialEq)]
struct Unfolded {
    body: BodyKey,
    stationary: usize,
    bends: Vec<u32>,
}

/// The one record every handle of a created unfold shares.
#[derive(Debug)]
struct UnfoldRecord {
    id: UnfoldId,
    name: String,
    timeline: TimelineObject,
    stationary_face: Option<FaceRef>,
    /// The bend faces: every curved wall of each selected bend, resolved when the
    /// selection was made (empty with unfold-all on).
    bend_faces: Vec<FaceRef>,
    is_unfold_all_bends: bool,
    /// The paired refold and its timeline node (§13.3). The pairing holds while the
    /// node is in the timeline, suppressed or not; deleting the refold ends it.
    refold_pairing: Option<(RefoldId, TimelineObject)>,
    /// What the last compute flattened.
    unfolded: Option<Unfolded>,
}

impl UnfoldRecord {
    /// The paired refold, while its node is still in the timeline.
    fn paired_refold(&self) -> Option<RefoldId> {
        self.refold_pairing
            .as_ref()
            .filter(|(_, node)| node.is_valid())
            .map(|(id, _)| *id)
    }
}
/// The unfold's geometric step: the stationary face stays where it is and the chosen
/// bends (every bend with unfold-all) lie flat.
struct UnfoldStep {
    record: RefCell<Weak<RefCell<UnfoldRecord>>>,
    initial: (FaceRef, Vec<FaceRef>, bool),
}

impl ComputeStep for UnfoldStep {
    fn compute(
        &self,
        bodies: &mut BodySet,
        _parameters: &ParameterStore,
    ) -> Result<(), SheetMetalError> {
        let record = self.record.borrow().upgrade();
        if let Some(record) = &record {
            record.borrow_mut().unfolded = None;
        }
        let (stationary, faces, all) = match &record {
            Some(record) => {
                let record = record.borrow();
                (
                    record.stationary_face.ok_or(SheetMetalError::Compute(
                        failure::UNFOLD_STATIONARY_FACE_LOST,
                    ))?,
                    record.bend_faces.clone(),
                    record.is_unfold_all_bends,
                )
            }
            None => self.initial.clone(),
        };
        let mut body = bodies
            .take_copy(stationary.body())
            .ok_or(SheetMetalError::Compute(
                failure::UNFOLD_STATIONARY_FACE_LOST,
            ))?;
        let (piece, _) = geometry::flat_face_piece(&body, stationary)
            .map_err(|_| SheetMetalError::Compute(failure::UNFOLD_STATIONARY_FACE_LOST))?;
        let bent = geometry::bent_bends(&body);
        let bends: Vec<u32> = if all {
            bent
        } else {
            // A selected face that is not a wall of a bent bend is left alone.
            let mut chosen = Vec::new();
            for face in faces {
                if body.face_kind(face).is_none() {
                    return Err(SheetMetalError::Compute(failure::UNFOLD_BEND_FACE_LOST));
                }
                if let Ok(found) = geometry::bends_of_faces(&body, &[face]) {
                    for bend in found {
                        if bent.contains(&bend) && !chosen.contains(&bend) {
                            chosen.push(bend);
                        }
                    }
                }
            }
            chosen
        };
        if bends.is_empty() {
            return Err(SheetMetalError::Compute(failure::UNFOLD_NO_BENDS_AT_FACE));
        }
        geometry::set_bends_flat(&mut body, piece, &bends, true)?;
        let key = body.key();
        let stationary_piece = body.root;
        bodies.replace(body)?;
        if let Some(record) = record {
            record.borrow_mut().unfolded = Some(Unfolded {
                body: key,
                stationary: stationary_piece,
                bends,
            });
        }
        Ok(())
    }
}

/// A created unfold feature (§13.3): a handle onto the feature's record — every handle
/// of the same feature (the one `add` returns, `item`, `itemByName`, a refold's
/// `unfoldFeature`) reads and edits the same state.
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

    /// The feature name.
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

    /// `refoldFeature` getter (§13.3): the paired refold, null when there is none.
    #[must_use]
    pub fn refold_feature_id(&self) -> Option<RefoldId> {
        self.record.borrow().paired_refold()
    }

    /// `stationaryFace` getter (§13.3).
    #[must_use]
    pub fn stationary_face(&self) -> Option<FaceRef> {
        self.record.borrow().stationary_face
    }

    /// The input the edit pattern (§1.10) rebuilds from the feature, checking faces
    /// against the bodies at the marker (the feature is rolled back to).
    fn rebuilt_input(&self) -> UnfoldFeatureInput {
        let record = self.record.borrow();
        UnfoldFeatureInput {
            timeline: Some(record.timeline.timeline()),
            stationary_face: record.stationary_face,
            bend_faces: record.bend_faces.clone(),
            is_unfold_all_bends: record.is_unfold_all_bends,
        }
    }

    /// `stationaryFace` setter on the feature (§13.3): after the roll-back gate (code 3)
    /// the change goes through a rebuilt input, so the checks are the input setter's. A
    /// failed call changes nothing.
    ///
    /// # Errors
    /// [`SheetMetalError::BadApi`] with the roll-back message or the input setter's.
    pub fn set_stationary_face(&self, face: Option<FaceRef>) -> Result<bool, SheetMetalError> {
        api(|| {
            self.record
                .borrow()
                .timeline
                .edit_gate(CANNOT_BE_EDITED_MSG)?;
            let mut input = self.rebuilt_input();
            input.set_stationary_face(face)?;
            self.record.borrow_mut().stationary_face = input.stationary_face;
            Ok(true)
        })
    }

    /// `bendFaces` getter (§13.3): every curved wall of each selected bend.
    #[must_use]
    pub fn bend_faces(&self) -> Vec<FaceRef> {
        self.record.borrow().bend_faces.clone()
    }

    /// `isUnfoldAllBends` getter (§13.3).
    #[must_use]
    pub fn is_unfold_all_bends(&self) -> bool {
        self.record.borrow().is_unfold_all_bends
    }

    /// `setUnfoldBends(isUnfoldAllBends, bendFaces)` (§13.3).
    ///
    /// After the roll-back gate (code 3), with `isUnfoldAllBends` false an empty list
    /// fails (code 3) **before anything changes**. With the flag false every face
    /// must be a curved face on the stationary face's body (code 3, nothing changes on a
    /// failure); the selection then becomes every wall of the chosen bends. With the flag
    /// true the stored selection is cleared and the passed faces are ignored.
    ///
    /// # Errors
    /// [`SheetMetalError::BadApi`] with the roll-back, empty-selection or face message.
    pub fn set_unfold_bends(
        &self,
        is_unfold_all_bends: bool,
        bend_faces: Vec<FaceRef>,
    ) -> Result<bool, SheetMetalError> {
        api(|| {
            let timeline = self.record.borrow().timeline.clone();
            timeline.edit_gate(CANNOT_BE_EDITED_MSG)?;
            if !is_unfold_all_bends && bend_faces.is_empty() {
                return Err(SheetMetalError::BadApi(EMPTY_SELECTION_MSG));
            }
            let mut input = self.rebuilt_input();
            input.set_is_unfold_all_bends(is_unfold_all_bends);
            let faces = if is_unfold_all_bends {
                Vec::new()
            } else {
                input
                    .set_bend_faces(bend_faces)
                    .map_err(|_| SheetMetalError::BadApi(UNFOLD_BENDS_FACE_INVALID_MSG))?;
                timeline
                    .timeline()
                    .with_bodies(|bodies| expand_selection(bodies, &input.bend_faces))
                    .map_err(|_| SheetMetalError::BadApi(UNFOLD_BENDS_FACE_INVALID_MSG))?
            };
            let mut record = self.record.borrow_mut();
            record.is_unfold_all_bends = is_unfold_all_bends;
            record.bend_faces = faces;
            Ok(true)
        })
    }
}

/// Every curved wall of each bend a selected face belongs to, in face order. A selected
/// face that is not a wall of a bend (a curved outline face, say) is refused (code 3).
fn expand_selection(bodies: &BodySet, faces: &[FaceRef]) -> Result<Vec<FaceRef>, SheetMetalError> {
    let Some(first) = faces.first() else {
        return Ok(Vec::new());
    };
    let body = face_body(bodies, *first)?;
    let mut bends = Vec::new();
    for &face in faces {
        match body.face_kind(face) {
            Some(FaceKind::BendInner | FaceKind::BendOuter) => {
                for bend in geometry::bends_of_faces(body, &[face])? {
                    if !bends.contains(&bend) {
                        bends.push(bend);
                    }
                }
            }
            Some(_) => return Err(SheetMetalError::BadApi(NOT_A_BEND_WALL_MSG)),
            None => return Err(SheetMetalError::BadApi(FACE_NOT_IN_DESIGN_MSG)),
        }
    }
    Ok(geometry::bend_walls(body, &bends))
}

// ---------------------------------------------------------------------------
// §13.1 UnfoldFeatures
// ---------------------------------------------------------------------------

/// The unfold collection (§13.1).
#[derive(Debug, Default)]
pub struct UnfoldFeatures {
    records: Rc<RefCell<Vec<Rc<RefCell<UnfoldRecord>>>>>,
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

    /// `item` (§13.1): the feature at `index`, null out of range.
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

    /// `createInput(stationaryFace)` (§13.1): the face that stays put while the sheet
    /// unfolds, checked like the input's setter against the design's bodies.
    ///
    /// # Errors
    /// [`SheetMetalError::BadApi`] with the setter's message.
    pub fn create_input(
        &self,
        stationary_face: Option<FaceRef>,
    ) -> Result<UnfoldFeatureInput, SheetMetalError> {
        api(|| {
            let mut input = UnfoldFeatureInput::new();
            input.timeline = Some(self.timeline.clone());
            input.set_stationary_face(stationary_face)?;
            Ok(input)
        })
    }

    /// `add(input)` (§13.1): creates the unfold feature and unfolds its bends.
    ///
    /// Refusals (code 3, nothing created): no stationary face, an empty selection with
    /// unfold-all off (§22.1), then the face checks of the input setters against the
    /// design's bodies, then the compute (the stationary face must resolve, and at least
    /// one bend must be found to unfold). The feature keeps the stationary face and every
    /// curved wall of the selected bends (nothing with unfold-all on, §13.5) and goes into
    /// the timeline at the marker.
    ///
    /// # Errors
    /// [`SheetMetalError::BadApi`] with the failing check's message, or the compute's
    /// failure.
    pub fn add(&mut self, input: UnfoldFeatureInput) -> Result<UnfoldFeature, SheetMetalError> {
        api(|| {
            let stationary = input
                .stationary_face
                .ok_or(SheetMetalError::BadApi(NO_STATIONARY_FACE_MSG))?;
            if input.bend_faces.is_empty() && !input.is_unfold_all_bends {
                return Err(SheetMetalError::BadApi(NOTHING_TO_UNFOLD_MSG));
            }
            let bend_faces = self.timeline.with_bodies(|bodies| {
                check_stationary(bodies, stationary, &input.bend_faces)?;
                for (i, &face) in input.bend_faces.iter().enumerate() {
                    check_bend_face(bodies, face, &input.bend_faces[..i], Some(stationary))?;
                }
                if input.is_unfold_all_bends {
                    Ok(Vec::new())
                } else {
                    expand_selection(bodies, &input.bend_faces)
                }
            })?;
            let step = Rc::new(UnfoldStep {
                record: RefCell::new(Weak::new()),
                initial: (stationary, bend_faces.clone(), input.is_unfold_all_bends),
            });
            let timeline = self.timeline.add_step(step.clone())?;
            let name = format!(
                "Unfold{}",
                self.timeline.take_name_number(NameClass::Unfold)
            );
            let record = Rc::new(RefCell::new(UnfoldRecord {
                id: UnfoldId::new(self.records.borrow().len() as u32),
                name,
                timeline,
                stationary_face: Some(stationary),
                bend_faces,
                is_unfold_all_bends: input.is_unfold_all_bends,
                refold_pairing: None,
                unfolded: None,
            }));
            *step.record.borrow_mut() = Rc::downgrade(&record);
            // Recompute so the record holds what the step flattened.
            self.timeline.recompute();
            self.records.borrow_mut().push(Rc::clone(&record));
            Ok(UnfoldFeature { record })
        })
    }
}

// ---------------------------------------------------------------------------
// §13.4 RefoldFeatureInput, RefoldFeature, RefoldFeatures
// ---------------------------------------------------------------------------

/// The refold input (§13.4): the unfold whose bends get folded back. The input holds the
/// unfold feature itself, so it can only name a feature that was created.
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

    /// `unfoldFeature` getter (§13.4): set by `createInput`; may be changed before `add`.
    #[must_use]
    pub fn unfold_feature(&self) -> Option<UnfoldFeature> {
        self.unfold.clone()
    }

    /// The identity of [`Self::unfold_feature`].
    #[must_use]
    pub fn unfold_feature_id(&self) -> Option<UnfoldId> {
        self.unfold.as_ref().map(UnfoldFeature::id)
    }

    /// `unfoldFeature` setter: a null argument fails (code 3) and keeps the previous
    /// unfold (§1.10).
    ///
    /// # Errors
    /// [`SheetMetalError::BadApi`] for a null unfold.
    pub fn set_unfold_feature(
        &mut self,
        unfold: Option<&UnfoldFeature>,
    ) -> Result<bool, SheetMetalError> {
        api(|| {
            let unfold = unfold.ok_or(SheetMetalError::BadApi(NO_UNFOLD_MSG))?;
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
    /// The associated unfold: never null (§13.4).
    unfold: UnfoldFeature,
}

/// The refold's geometric step: the bends its unfold flattened fold back, the unfold's
/// stationary face staying where it is.
struct RefoldStep {
    unfold: Weak<RefCell<UnfoldRecord>>,
}

impl ComputeStep for RefoldStep {
    fn compute(
        &self,
        bodies: &mut BodySet,
        _parameters: &ParameterStore,
    ) -> Result<(), SheetMetalError> {
        let unfold = self
            .unfold
            .upgrade()
            .ok_or(SheetMetalError::Compute(failure::REFOLD_INPUT_UNUSABLE))?;
        let unfolded = unfold
            .borrow()
            .unfolded
            .clone()
            .ok_or(SheetMetalError::Compute(failure::REFOLD_BODY_MISSING))?;
        let mut body = bodies
            .take_copy(unfolded.body)
            .ok_or(SheetMetalError::Compute(failure::REFOLD_BODY_MISSING))?;
        if unfolded.stationary >= body.pieces.len() {
            return Err(SheetMetalError::Compute(failure::REFOLD_BODY_MISSING));
        }
        geometry::set_bends_flat(&mut body, unfolded.stationary, &unfolded.bends, false)?;
        bodies.replace(body)
    }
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

    /// The feature name.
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
    timeline: Timeline,
}

impl RefoldFeatures {
    /// An empty collection with a timeline of its own.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// An empty collection whose features go into `timeline` — the timeline of the
    /// unfolds it refolds.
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

    /// `createInput(unfold)` (§13.4): a null unfold fails (code 3).
    ///
    /// # Errors
    /// [`SheetMetalError::BadApi`] for a null unfold.
    pub fn create_input(
        &self,
        unfold: Option<&UnfoldFeature>,
    ) -> Result<RefoldFeatureInput, SheetMetalError> {
        api(|| {
            let mut input = RefoldFeatureInput::new();
            input.set_unfold_feature(unfold)?;
            Ok(input)
        })
    }

    /// `add(input)` (§13.4): creates the refold, folds the unfold's bends back and pairs
    /// the two features, so the unfold's `refoldFeature` reports it.
    ///
    /// Refusals, in order, all code 3 and before anything changes: an input with no unfold
    /// ([`failure::REFOLD_INPUT_UNUSABLE`]), an unfold of another component's timeline, an
    /// unfold that already has its refold, then the compute.
    ///
    /// # Errors
    /// [`SheetMetalError::BadApi`] with the first failing refusal, or the compute's
    /// failure.
    pub fn add(&mut self, input: RefoldFeatureInput) -> Result<RefoldFeature, SheetMetalError> {
        api(|| {
            let Some(unfold) = input.unfold else {
                return Err(SheetMetalError::BadApi(failure::REFOLD_INPUT_UNUSABLE));
            };
            {
                let unfold_record = unfold.record.borrow();
                if !unfold_record.timeline.timeline().ptr_eq(&self.timeline) {
                    return Err(SheetMetalError::BadApi(UNFOLD_NOT_IN_TIMELINE_MSG));
                }
                if unfold_record.paired_refold().is_some() {
                    return Err(SheetMetalError::BadApi(UNFOLD_ALREADY_REFOLDED_MSG));
                }
            }
            let step = Rc::new(RefoldStep {
                unfold: Rc::downgrade(&unfold.record),
            });
            let timeline = self.timeline.add_step(step)?;
            let name = format!(
                "Refold{}",
                self.timeline.take_name_number(NameClass::Refold)
            );
            let id = RefoldId::new(self.records.borrow().len() as u32);
            unfold.record.borrow_mut().refold_pairing = Some((id, timeline.clone()));
            let record = Rc::new(RefoldRecord {
                id,
                name,
                timeline,
                unfold,
            });
            self.records.borrow_mut().push(Rc::clone(&record));
            Ok(RefoldFeature { record })
        })
    }
}

// ---------------------------------------------------------------------------
// Tests: the add-path refusals, the refold pairing and the shared feature record
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;
    use crate::body::FaceKind;
    use crate::testing::{assert_bounds, faces_of, flanged_plate, plate, top_face};
    use cw_features::FeatureErrorCode;

    /// The flanged plate with an unfold of its one bend (the top face stays put).
    fn unfolded() -> (Timeline, UnfoldFeatures, UnfoldFeature) {
        let timeline = flanged_plate();
        let mut unfolds = UnfoldFeatures::with_timeline(&timeline);
        let wall = faces_of(&timeline, FaceKind::BendInner)[0];
        let mut input = unfolds.create_input(Some(top_face(&timeline))).unwrap();
        input.set_bend_faces(vec![wall]).unwrap();
        let unfold = unfolds.add(input).unwrap();
        (timeline, unfolds, unfold)
    }

    #[test]
    fn unfolding_the_flange_lays_it_flat_and_the_refold_restores_it() {
        let (timeline, _unfolds, unfold) = unfolded();
        // 6 + π/2·(0.25 + 0.44·0.25) + 1.5 (§22.1: 8.065486677646163).
        assert_bounds(&timeline, [0.0, 0.0, 0.0, 10.0, 8.065486677646163, 0.25]);
        // The selection became both walls of the bend.
        assert_eq!(unfold.bend_faces().len(), 2);
        let mut refolds = RefoldFeatures::with_timeline(&timeline);
        let refold = refolds
            .add(refolds.create_input(Some(&unfold)).unwrap())
            .unwrap();
        assert_bounds(&timeline, [0.0, 0.0, -1.75, 10.0, 6.5, 0.25]);
        assert_eq!(unfold.refold_feature_id(), Some(refold.id()));
        // Rolled back between the two, the sheet is flat again.
        refold.timeline_object().roll_to(true);
        assert_bounds(&timeline, [0.0, 0.0, 0.0, 10.0, 8.065486677646163, 0.25]);
    }

    #[test]
    fn unfold_all_needs_no_selection() {
        let timeline = flanged_plate();
        let mut unfolds = UnfoldFeatures::with_timeline(&timeline);
        let mut input = unfolds.create_input(Some(top_face(&timeline))).unwrap();
        input.set_is_unfold_all_bends(true);
        let unfold = unfolds.add(input).unwrap();
        assert!(unfold.bend_faces().is_empty());
        assert_bounds(&timeline, [0.0, 0.0, 0.0, 10.0, 8.065486677646163, 0.25]);
    }

    #[test]
    fn an_unfold_needs_its_stationary_face_even_with_unfold_all() {
        let mut unfolds = UnfoldFeatures::with_timeline(&plate());
        let mut input = UnfoldFeatureInput::new();
        input.set_is_unfold_all_bends(true);
        let err = unfolds.add(input).expect_err("no stationary face");
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(err.message(), NO_STATIONARY_FACE_MSG);
        assert_eq!(
            cw_features::get_last_error().message(),
            NO_STATIONARY_FACE_MSG
        );
        cw_features::clear_last_error();
        let mut input = UnfoldFeatureInput::new();
        assert!(input.set_stationary_face(None).is_err());
        assert_eq!(
            cw_features::get_last_error().code(),
            FeatureErrorCode::BadApiCallError
        );
        assert_eq!(input.stationary_face(), None);
        assert_eq!(unfolds.count(), 0);
    }

    #[test]
    fn faces_are_checked_against_the_design() {
        let timeline = flanged_plate();
        let unfolds = UnfoldFeatures::with_timeline(&timeline);
        // A bend wall cannot stay put.
        let wall = faces_of(&timeline, FaceKind::BendInner)[0];
        let err = unfolds.create_input(Some(wall)).unwrap_err();
        assert_eq!(err.message(), STATIONARY_NOT_FLAT_MSG);
        // A face of another design is not found.
        let foreign = top_face(&plate());
        let err = unfolds.create_input(Some(foreign)).unwrap_err();
        assert_eq!(err.message(), FACE_NOT_IN_DESIGN_MSG);
        // A flat face is not a bend face; the walls before it stay selected.
        let mut input = unfolds.create_input(Some(top_face(&timeline))).unwrap();
        let err = input
            .set_bend_faces(vec![wall, top_face(&timeline)])
            .unwrap_err();
        assert_eq!(err.message(), BEND_FACE_NOT_CURVED_MSG);
        assert_eq!(input.bend_faces(), &[wall]);
    }

    #[test]
    fn a_curved_face_that_is_not_a_bend_wall_fails_the_add() {
        // A disc's rim is curved, so the setter takes it; the add refuses it before
        // anything is created.
        let mut component = cw_features::Component::new();
        let disc = component.add_profile(cw_features::extrude::ProfileGeometry {
            normal: cw_math::Vector3::new(0.0, 0.0, 1.0),
            origin: cw_math::Point3::ORIGIN,
            shape: cw_features::extrude::ProfileShape::Circle {
                center: cw_math::Point3::ORIGIN,
                radius: 3.0,
            },
        });
        let timeline = Timeline::new();
        let mut flanges = crate::flanges::FlangeFeatures::with_timeline(&timeline);
        let input = flanges
            .create_base_flange_input(&component, vec![disc])
            .unwrap();
        flanges
            .add(crate::flanges::FlangeFeatureInput::Base(input))
            .unwrap();
        let mut unfolds = UnfoldFeatures::with_timeline(&timeline);
        let rim = faces_of(&timeline, FaceKind::Side)[0];
        let mut input = unfolds.create_input(Some(top_face(&timeline))).unwrap();
        assert!(input.set_bend_faces(vec![rim]).unwrap());
        let err = unfolds.add(input).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(err.message(), NOT_A_BEND_WALL_MSG);
        assert_eq!(unfolds.count(), 0);
        assert_eq!(timeline.count(), 1);
    }

    #[test]
    fn a_plate_without_bends_has_nothing_to_unfold() {
        let timeline = plate();
        let mut unfolds = UnfoldFeatures::with_timeline(&timeline);
        let mut input = unfolds.create_input(Some(top_face(&timeline))).unwrap();
        input.set_is_unfold_all_bends(true);
        let err = unfolds.add(input).unwrap_err();
        assert_eq!(err.message(), failure::UNFOLD_NO_BENDS_AT_FACE);
        assert_eq!(unfolds.count(), 0);
        assert_eq!(timeline.count(), 1);
    }

    #[test]
    fn a_second_refold_for_the_same_unfold_is_refused() {
        let (timeline, _unfolds, unfold) = unfolded();
        let mut refolds = RefoldFeatures::with_timeline(&timeline);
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
        // A suppressed refold is still the pair; a deleted one is not, and the unfold
        // can take a new refold.
        assert!(first.timeline_object().set_suppressed(true));
        assert_eq!(unfold.refold_feature_id(), Some(first.id()));
        assert!(
            refolds
                .add(refolds.create_input(Some(&unfold)).unwrap())
                .is_err()
        );
        assert!(first.timeline_object().delete_me());
        assert_eq!(unfold.refold_feature_id(), None);
        let second = refolds
            .add(refolds.create_input(Some(&unfold)).unwrap())
            .unwrap();
        assert_eq!(unfold.refold_feature_id(), Some(second.id()));
    }

    #[test]
    fn a_refold_of_another_components_unfold_is_refused() {
        let (_other, _other_unfolds, foreign) = unfolded();
        let (timeline, _unfolds, _own) = unfolded();
        let mut refolds = RefoldFeatures::with_timeline(&timeline);
        let err = refolds
            .add(refolds.create_input(Some(&foreign)).unwrap())
            .expect_err("foreign unfold");
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(err.message(), UNFOLD_NOT_IN_TIMELINE_MSG);
        assert_eq!(refolds.count(), 0);
        assert_eq!(foreign.refold_feature_id(), None);
        let err = refolds
            .add(RefoldFeatureInput::new())
            .expect_err("no unfold");
        assert_eq!(err.message(), failure::REFOLD_INPUT_UNUSABLE);
        let err = refolds.create_input(None).unwrap_err();
        assert_eq!(err.message(), NO_UNFOLD_MSG);
    }

    #[test]
    fn unfold_edits_need_the_roll_back_and_keep_the_selection_on_failure() {
        let (timeline, unfolds, unfold) = unfolded();
        let walls = unfold.bend_faces();
        // At the end of the timeline the edit fails and changes nothing.
        let err = unfold
            .set_unfold_bends(true, vec![])
            .expect_err("not rolled back");
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(err.message(), CANNOT_BE_EDITED_MSG);
        assert!(unfold.timeline_object().roll_to(true));
        // The empty-selection refusal changes nothing.
        let err = unfold
            .set_unfold_bends(false, vec![])
            .expect_err("empty selection");
        assert_eq!(err.message(), EMPTY_SELECTION_MSG);
        // A curved wall then a flat face fails and keeps the previous selection.
        let wall = faces_of(&timeline, FaceKind::BendOuter)[0];
        let err = unfold
            .set_unfold_bends(false, vec![wall, top_face(&timeline)])
            .expect_err("a flat face");
        assert_eq!(err.message(), UNFOLD_BENDS_FACE_INVALID_MSG);
        assert_eq!(unfold.bend_faces(), walls);
        // A null stationary face is refused and the previous face survives.
        let before = unfold.stationary_face();
        assert!(unfold.set_stationary_face(None).is_err());
        assert_eq!(unfold.stationary_face(), before);
        // The outer wall alone selects the whole bend again.
        assert!(unfold.set_unfold_bends(false, vec![wall]).unwrap());
        assert_eq!(unfolds.item(0).unwrap().bend_faces(), walls);
        // Unfold-all clears the stored selection and ignores the faces.
        assert!(unfold.set_unfold_bends(true, vec![wall]).unwrap());
        assert!(unfold.is_unfold_all_bends());
        assert!(unfold.bend_faces().is_empty());
        timeline.move_to_end();
        assert_bounds(&timeline, [0.0, 0.0, 0.0, 10.0, 8.065486677646163, 0.25]);
    }

    #[test]
    fn the_second_unfold_and_refold_take_numbered_names() {
        let (timeline, mut unfolds, first) = unfolded();
        assert_eq!(first.name(), "Unfold1");
        let mut refolds = RefoldFeatures::with_timeline(&timeline);
        let refold = refolds
            .add(refolds.create_input(Some(&first)).unwrap())
            .unwrap();
        assert_eq!(refold.name(), "Refold1");
        let mut input = unfolds.create_input(Some(top_face(&timeline))).unwrap();
        input.set_is_unfold_all_bends(true);
        let second = unfolds.add(input).unwrap();
        assert_eq!(second.name(), "Unfold2");
    }
}
