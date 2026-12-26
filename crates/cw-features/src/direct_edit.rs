//! The direct-edit face operations: `MergeFacesFeatures`,
//! `OffsetFacesFeatures`, `ReplaceFaceFeatures`, `ReverseNormalFeatures` and
//! `RemoveFeatures`.
//!
//! - MergeFaces has no feature object: `add` returns a success flag. It runs
//!   only in a direct design or while a base feature is being edited (code 2
//!   otherwise). The merged faces are those of the first face's body, with
//!   faces of other bodies dropped; chain selection adds the faces
//!   tangent-connected to them.
//! - OffsetFaces creates one `rParamDistance` parameter. In a direct design
//!   the offset is applied and no feature is created: `add` returns null.
//! - ReplaceFace checks its sources (all on one body) and target (not on a
//!   solid). In a direct design the change is applied and `add` fails with
//!   code 2.
//! - ReverseNormal takes surface bodies only; a direct design creates no
//!   feature.
//! - Remove fails in a direct design before anything else. Its name follows
//!   the item: `RemoveBody` for a body, `RemoveInstance` for an occurrence,
//!   each with its own running number.
//! - Where body geometry is registered, faces and bodies resolve through it;
//!   a component that has registered no geometry keeps the plain handles.

use cw_topology::{BodyId, FaceId};

use crate::assembly::OccurrenceId;
use crate::component::Component;
use crate::error::{FeatureError, record_feature_error};
use crate::extent::{PlaneId, ValueInput};
use crate::feature::{Feature, FeatureClass, FeatureId};
use crate::parameter::{ModelParameter, ParamId};

fn recorded<T>(result: Result<T, FeatureError>) -> Result<T, FeatureError> {
    if let Err(err) = &result {
        record_feature_error(err);
    }
    result
}

/// Whether any body geometry is registered: faces then resolve through it.
fn geometry_known(comp: &Component) -> bool {
    !comp.resolved_body_geometries().is_empty()
}

/// Whether a registered body is a solid (`None` without geometry).
fn body_is_solid(comp: &Component, body: BodyId) -> Option<bool> {
    comp.body_geometry(body)
        .map(|g| crate::topology_query::is_solid(g.topology()))
}

/// Whether a body handle names nothing: the topology layer knows its bodies
/// and this one is not among them.
fn body_unresolvable(comp: &Component, body: BodyId) -> bool {
    comp.knows_bodies() && !comp.owns_body(body) && !comp.is_body_removed(body)
}

/// Replaces `target` with the elements of `items` up to the first null; a
/// null element or an empty list fails with code 3.
fn fill_elements<T: Copy>(
    target: &mut Vec<T>,
    items: Option<Vec<Option<T>>>,
    name: &'static str,
) -> Result<(), FeatureError> {
    let Some(items) = items else {
        return Err(FeatureError::NullArgument(name));
    };
    if items.is_empty() {
        return Err(FeatureError::InvalidArgument(name));
    }
    target.clear();
    for item in items {
        let Some(item) = item else {
            return Err(FeatureError::InvalidArgument(name));
        };
        target.push(item);
    }
    Ok(())
}

/// Whether a value input is exactly zero: a real 0, or a text that is a
/// zero number with at most a unit after it.
fn is_exact_zero(value: &ValueInput) -> bool {
    match value {
        ValueInput::Real(v) => *v == 0.0,
        ValueInput::Expression(text) => {
            let text = text.trim();
            let number_end = text
                .find(|c: char| !(c.is_ascii_digit() || c == '.' || c == '+' || c == '-'))
                .unwrap_or(text.len());
            let (number, rest) = text.split_at(number_end);
            number.parse::<f64>().is_ok_and(|v| v == 0.0)
                && rest.trim().chars().all(char::is_alphabetic)
        }
    }
}

// ---------------------------------------------------------------------------
// MergeFaces (collection, no feature object)
// ---------------------------------------------------------------------------

/// The `MergeFacesFeatureInput`: the faces to merge, the chain flag and the
/// creation occurrence.
#[derive(Clone, Debug, PartialEq)]
pub struct MergeFacesFeatureInput {
    input_faces: Vec<FaceId>,
    is_chain_selection: bool,
    creation_occurrence: Option<OccurrenceId>,
}

impl MergeFacesFeatureInput {
    /// A fresh input: no faces, chaining off, no creation occurrence.
    #[must_use]
    pub fn new() -> Self {
        Self {
            input_faces: Vec::new(),
            is_chain_selection: false,
            creation_occurrence: None,
        }
    }

    /// `inputFaces` (get).
    #[must_use]
    pub fn input_faces(&self) -> &[FaceId] {
        &self.input_faces
    }

    /// `inputFaces` (set).
    ///
    /// # Errors
    /// Code 3 for a null or empty face list.
    pub fn set_input_faces(&mut self, faces: Option<Vec<FaceId>>) -> Result<(), FeatureError> {
        self.set_input_faces_raw(faces.map(|f| f.into_iter().map(Some).collect()))
    }

    /// `inputFaces` (set) from the raw API: the list is cleared first, so a
    /// null element leaves the elements before it.
    ///
    /// # Errors
    /// Code 3 for a null or empty list or a null element.
    pub fn set_input_faces_raw(
        &mut self,
        faces: Option<Vec<Option<FaceId>>>,
    ) -> Result<(), FeatureError> {
        fill_elements(&mut self.input_faces, faces, "inputFaces")
    }

    /// `isChainSelection` (get).
    #[must_use]
    pub const fn is_chain_selection(&self) -> bool {
        self.is_chain_selection
    }

    /// `isChainSelection` (set).
    pub const fn set_is_chain_selection(&mut self, chain: bool) {
        self.is_chain_selection = chain;
    }

    /// `creationOccurrence` (get).
    #[must_use]
    pub const fn creation_occurrence(&self) -> Option<OccurrenceId> {
        self.creation_occurrence
    }

    /// `creationOccurrence` (set).
    pub const fn set_creation_occurrence(&mut self, occurrence: Option<OccurrenceId>) {
        self.creation_occurrence = occurrence;
    }
}

impl Default for MergeFacesFeatureInput {
    fn default() -> Self {
        Self::new()
    }
}

/// The `MergeFacesFeatures` collection view: only the two factories exist.
#[derive(Clone, Copy, Debug)]
pub struct MergeFacesFeatures<'a> {
    comp: &'a Component,
}

impl<'a> MergeFacesFeatures<'a> {
    /// The collection view of a component.
    #[must_use]
    pub const fn new(comp: &'a Component) -> Self {
        Self { comp }
    }

    /// `createInput(inputFaces, isChainSelection = false)`.
    ///
    /// # Errors
    /// Code 3 for an empty face list.
    pub fn create_input(
        input_faces: Vec<FaceId>,
        is_chain_selection: bool,
    ) -> Result<MergeFacesFeatureInput, FeatureError> {
        Self::create_input_raw(Some(input_faces), is_chain_selection)
    }

    /// `createInput` from the raw API.
    ///
    /// # Errors
    /// Code 3 for a null or empty face list.
    pub fn create_input_raw(
        input_faces: Option<Vec<FaceId>>,
        is_chain_selection: bool,
    ) -> Result<MergeFacesFeatureInput, FeatureError> {
        let mut input = MergeFacesFeatureInput::new();
        recorded(input.set_input_faces(input_faces))?;
        input.is_chain_selection = is_chain_selection;
        Ok(input)
    }

    /// The faces a merge works on: those on the first face's body (faces of
    /// other bodies are dropped), with the tangent-connected faces added when
    /// chain selection is on, each once.
    #[must_use]
    pub fn merge_set(&self, input: &MergeFacesFeatureInput) -> Vec<FaceId> {
        merge_face_set(self.comp, input)
    }
}

fn merge_face_set(comp: &Component, input: &MergeFacesFeatureInput) -> Vec<FaceId> {
    let Some(first) = input.input_faces.first() else {
        return Vec::new();
    };
    let Some((body, geometry)) = comp.face_owner(*first) else {
        return input.input_faces.clone();
    };
    let mut faces: Vec<FaceId> = Vec::new();
    for face in &input.input_faces {
        if comp.face_owner(*face).is_some_and(|(b, _)| b == body) && !faces.contains(face) {
            faces.push(*face);
        }
    }
    if input.is_chain_selection {
        let slots: Vec<_> = faces
            .iter()
            .filter_map(|f| geometry.face_slot(*f))
            .collect();
        let handles = geometry.faces();
        faces = crate::topology_query::tangent_chain(geometry.topology(), &slots)
            .into_iter()
            .filter_map(|s| {
                handles
                    .iter()
                    .copied()
                    .find(|h| geometry.face_slot(*h) == Some(s))
            })
            .collect();
    }
    faces
}

/// Whether the design is in the direct-modelling environment a merge needs:
/// a direct design, or a live base feature being edited.
fn in_direct_edit_environment(comp: &Component) -> bool {
    if !comp.is_parametric_component() {
        return true;
    }
    comp.iter_creation_order()
        .filter(|f| f.class() == FeatureClass::BaseFeature)
        .any(|f| {
            comp.base_feature_state(f.id())
                .is_some_and(|s| s.is_editing())
        })
}

/// `MergeFacesFeatures.add(input)`: returns the success flag.
///
/// # Errors
/// Code 3 for a null input; code 2 outside the direct-modelling environment.
pub fn add_merge_faces(
    comp: &mut Component,
    input: Option<&MergeFacesFeatureInput>,
) -> Result<bool, FeatureError> {
    recorded(create_merge_faces(comp, input))
}

fn create_merge_faces(
    comp: &mut Component,
    input: Option<&MergeFacesFeatureInput>,
) -> Result<bool, FeatureError> {
    let Some(input) = input else {
        return Err(FeatureError::NullArgument("input"));
    };
    if !in_direct_edit_environment(comp) {
        return Err(FeatureError::InternalValidation(
            "faces can be merged only in a direct design or while a base feature is edited",
        ));
    }
    comp.check_occurrence_inputs(&input.creation_occurrence)?;
    let mut faces = merge_face_set(comp, input);
    if let Some((id, body)) = faces.first().and_then(|first| comp.face_owner(*first)) {
        let mut result = body.clone();
        let mut changed = false;
        while let Some((&keep, rest)) = faces.split_first() {
            if let Some((index, merged)) = rest
                .iter()
                .enumerate()
                .find_map(|(i, &f)| result.merge_faces(keep, f).map(|body| (i, body)))
            {
                result = merged;
                faces.remove(index + 1);
                changed = true;
            } else {
                faces.remove(0);
            }
        }
        if changed {
            crate::body_ops::measure(&result)?;
            comp.replace_body_geometry(id, result);
        }
    }
    Ok(true)
}

// ---------------------------------------------------------------------------
// OffsetFaces
// ---------------------------------------------------------------------------

/// The distance parameter role of an offset-faces feature.
const OFFSET_FACES_DISTANCE_ROLE: &str = "rParamDistance";

/// The `OffsetFacesFeatureInput`: the faces, the distance and the target
/// base feature.
#[derive(Clone, Debug)]
pub struct OffsetFacesFeatureInput {
    faces: Vec<FaceId>,
    distance: Option<ValueInput>,
    target_base_feature: Option<FeatureId>,
}

impl OffsetFacesFeatureInput {
    /// A fresh input: no faces, no distance, no target base feature.
    #[must_use]
    pub fn new() -> Self {
        Self {
            faces: Vec::new(),
            distance: None,
            target_base_feature: None,
        }
    }

    /// `faces` (get).
    #[must_use]
    pub fn faces(&self) -> &[FaceId] {
        &self.faces
    }

    /// `faces` (set): the list is checked before it replaces the stored one.
    ///
    /// # Errors
    /// Code 3 for a null or empty list.
    pub fn set_faces(&mut self, faces: Option<Vec<FaceId>>) -> Result<(), FeatureError> {
        self.set_faces_raw(faces.map(|f| f.into_iter().map(Some).collect()))
    }

    /// `faces` (set) from the raw API.
    ///
    /// # Errors
    /// Code 3 for a null or empty list or a null element.
    pub fn set_faces_raw(
        &mut self,
        faces: Option<Vec<Option<FaceId>>>,
    ) -> Result<(), FeatureError> {
        let mut checked = Vec::new();
        fill_elements(&mut checked, faces, "faces")?;
        self.faces = checked;
        Ok(())
    }

    /// `distance` (get): null when unset.
    #[must_use]
    pub const fn distance(&self) -> Option<&ValueInput> {
        self.distance.as_ref()
    }

    /// `distance` (set).
    ///
    /// # Errors
    /// Code 3 for a null distance or a distance of exactly 0.
    pub fn set_distance(&mut self, distance: Option<ValueInput>) -> Result<(), FeatureError> {
        let Some(distance) = distance else {
            return Err(FeatureError::NullArgument("distance"));
        };
        if is_exact_zero(&distance) {
            return Err(FeatureError::InvalidArgument("distance"));
        }
        self.distance = Some(distance);
        Ok(())
    }

    /// `targetBaseFeature` (get).
    #[must_use]
    pub const fn target_base_feature(&self) -> Option<FeatureId> {
        self.target_base_feature
    }

    /// `targetBaseFeature` (set).
    pub const fn set_target_base_feature(&mut self, target: Option<FeatureId>) {
        self.target_base_feature = target;
    }
}

impl Default for OffsetFacesFeatureInput {
    fn default() -> Self {
        Self::new()
    }
}

/// The stored offset-faces state: the input faces and the parameter ids.
#[derive(Clone, Debug)]
pub struct OffsetFacesState {
    input_faces: Vec<FaceId>,
    param_ids: Vec<ParamId>,
    /// The evaluated distance (cm) the faces move.
    distance: f64,
}

impl OffsetFacesState {
    /// `inputFaces` (get): the stored faces.
    #[must_use]
    pub fn input_faces(&self) -> &[FaceId] {
        &self.input_faces
    }

    /// The parameter ids allocated at `add`.
    #[must_use]
    pub fn param_ids(&self) -> &[ParamId] {
        &self.param_ids
    }
}

/// The `OffsetFacesFeatures` collection view.
#[derive(Clone, Copy, Debug)]
pub struct OffsetFacesFeatures<'a> {
    comp: &'a Component,
}

fn live_of(comp: &Component, class: FeatureClass) -> Vec<FeatureId> {
    comp.iter_creation_order()
        .filter(|f| f.class() == class)
        .map(Feature::id)
        .collect()
}

fn find_named(comp: &Component, class: FeatureClass, name: &str) -> Option<FeatureId> {
    live_of(comp, class)
        .into_iter()
        .find(|id| comp.feature(*id).is_some_and(|f| f.name() == name))
}

impl<'a> OffsetFacesFeatures<'a> {
    /// The collection view of a component.
    #[must_use]
    pub const fn new(comp: &'a Component) -> Self {
        Self { comp }
    }

    /// `item(index)`: null without an error when out of range (a direct
    /// design's collection is always empty).
    #[must_use]
    pub fn item(&self, index: usize) -> Option<OffsetFacesFeature<'a>> {
        live_of(self.comp, FeatureClass::OffsetFaces)
            .get(index)
            .map(|id| OffsetFacesFeature::new(self.comp, *id))
    }

    /// `count`.
    #[must_use]
    pub fn count(&self) -> usize {
        live_of(self.comp, FeatureClass::OffsetFaces).len()
    }

    /// `itemByName(name)`: the exact name; null when absent.
    #[must_use]
    pub fn item_by_name(&self, name: &str) -> Option<OffsetFacesFeature<'a>> {
        find_named(self.comp, FeatureClass::OffsetFaces, name)
            .map(|id| OffsetFacesFeature::new(self.comp, id))
    }

    /// `createInput(faces, distance)`: the faces setter runs, then the
    /// distance setter.
    ///
    /// # Errors
    /// Code 3 for an empty face list or a zero distance.
    pub fn create_input(
        faces: Vec<FaceId>,
        distance: ValueInput,
    ) -> Result<OffsetFacesFeatureInput, FeatureError> {
        Self::create_input_raw(Some(faces), Some(distance))
    }

    /// `createInput` from the raw API.
    ///
    /// # Errors
    /// Code 3 for a null or empty face list, then a null or zero distance.
    pub fn create_input_raw(
        faces: Option<Vec<FaceId>>,
        distance: Option<ValueInput>,
    ) -> Result<OffsetFacesFeatureInput, FeatureError> {
        let mut input = OffsetFacesFeatureInput::new();
        recorded(
            input
                .set_faces(faces)
                .and_then(|()| input.set_distance(distance)),
        )?;
        Ok(input)
    }
}

/// `OffsetFacesFeatures.add(input)`: the feature in a parametric design; in
/// a direct design the offset is applied and no feature is created (null,
/// with no error).
///
/// # Errors
/// The creation error, recorded in the last-error sink.
pub fn add_offset_faces(
    comp: &mut Component,
    input: &OffsetFacesFeatureInput,
) -> Result<Option<FeatureId>, FeatureError> {
    recorded(create_offset_faces(comp, input))
}

fn create_offset_faces(
    comp: &mut Component,
    input: &OffsetFacesFeatureInput,
) -> Result<Option<FeatureId>, FeatureError> {
    if let Some(target) = input.target_base_feature {
        comp.check_target_base_feature(target)?;
    }
    if input.faces.is_empty() {
        return Err(FeatureError::InvalidArgument("faces"));
    }
    let Some(distance) = input.distance.clone() else {
        return Err(FeatureError::NullArgument("distance"));
    };
    // The faces move as part of the request.
    let d = match &distance {
        ValueInput::Real(v) => *v,
        ValueInput::Expression(text) => {
            comp.params().evaluate(text, "cm", comp.document_units())?
        }
    };
    let inputs = crate::body_ops::InputSnapshot::capture_all(comp);
    let name = comp.next_feature_name(FeatureClass::OffsetFaces);
    let planned = plan_offset_faces(&inputs, &input.faces, d, &name)?;
    if !comp.is_parametric_component() {
        if let Some(outcome) = planned {
            crate::body_ops::apply_bodies(comp, outcome);
        }
        return Ok(None);
    }
    let id = comp.add_feature_with_roles(FeatureClass::OffsetFaces, &[OFFSET_FACES_DISTANCE_ROLE]);
    let param_ids: Vec<ParamId> = comp
        .feature(id)
        .map(|f| f.parameters().to_vec())
        .unwrap_or_default();
    if let Some(pid) = param_ids.first() {
        comp.write_value(*pid, &distance);
    }
    comp.set_offset_faces_state(
        id,
        OffsetFacesState {
            input_faces: input.faces.clone(),
            param_ids,
            distance: d,
        },
    );
    comp.set_feature_inputs(id, inputs);
    crate::body_ops::apply_planned(comp, id, planned)?;
    Ok(Some(id))
}

/// The key and text of a face edit that turns the body inside out.
const NO_LUMP_KEY: &str = "ASM_RBI_NO_LUMP_LEFT";
const NO_LUMP_TEXT: &str = "  The operation does not cause a meaningful shape change.\n    Try adjusting the values or changing the input geometry.";

/// The failure of a face edit named `name` that the tweak refuses: code 3
/// for a change of shape the faces cannot make, code 2 for faces the kernel
/// cannot move.
pub(crate) fn tweak_failure(err: crate::tweak::TweakError, name: &str) -> FeatureError {
    match err {
        crate::tweak::TweakError::TopologyChange => FeatureError::RequestFailedRuntime(format!(
            "{name} / Compute Failed // {NO_LUMP_KEY} - {NO_LUMP_TEXT}"
        )),
        crate::tweak::TweakError::Unsupported => {
            FeatureError::InternalValidation("the faces cannot be moved")
        }
    }
}

/// The faces of `faces` grouped by the one captured body holding each, in
/// first-appearance order (a face no body or several bodies hold is left
/// out).
pub(crate) fn faces_by_body(
    inputs: &crate::body_ops::InputSnapshot,
    faces: &[FaceId],
) -> Vec<(BodyId, Vec<FaceId>)> {
    let mut groups: Vec<(BodyId, Vec<FaceId>)> = Vec::new();
    for face in faces {
        let mut owners = inputs
            .bodies()
            .iter()
            .filter(|(_, b)| b.face(*face).is_some());
        let Some((owner, _)) = owners.next() else {
            continue;
        };
        if owners.next().is_some() {
            continue;
        }
        match groups.iter_mut().find(|(o, _)| o == owner) {
            Some((_, list)) => {
                if !list.contains(face) {
                    list.push(*face);
                }
            }
            None => groups.push((*owner, vec![*face])),
        }
    }
    groups
}

/// The offset faces compute: every face moves `distance` along its outward
/// normal and its neighbours follow. `None` when no face resolves (the
/// handle-only model).
///
/// # Errors
/// As [`tweak_failure`]; code 2 for a face whose surface has no exact
/// offset.
fn plan_offset_faces(
    inputs: &crate::body_ops::InputSnapshot,
    faces: &[FaceId],
    distance: f64,
    name: &str,
) -> Result<Option<crate::body_ops::BodyOutcome>, FeatureError> {
    let groups = faces_by_body(inputs, faces);
    if groups.is_empty() {
        return Ok(None);
    }
    let mut outcome = crate::body_ops::BodyOutcome::default();
    for (owner, list) in groups {
        let Some(body) = inputs.body(owner) else {
            continue;
        };
        let mut changes = Vec::new();
        for f in list {
            let face = body
                .face(f)
                .ok_or(FeatureError::InternalValidation("the face cannot be read"))?;
            let along = if body.is_param_reversed(f) {
                -distance
            } else {
                distance
            };
            let moved = crate::tweak::offset_surface(&face.surface, along).ok_or(
                FeatureError::InternalValidation("the face's surface has no exact offset"),
            )?;
            changes.push((f, moved));
        }
        let tweaked =
            crate::tweak::tweak_faces(body, &changes).map_err(|e| tweak_failure(e, name))?;
        outcome.bodies.push((Some(owner), tweaked));
    }
    Ok(Some(outcome))
}

/// Recomputes an offset faces feature after an edit.
pub(crate) fn recompute_offset_faces(comp: &mut Component, feature: FeatureId) {
    let Some(mut state) = comp.offset_faces_state(feature).cloned() else {
        return;
    };
    // The distance parameter holds the current distance.
    if let Some(d) = state
        .param_ids
        .first()
        .and_then(|id| comp.params().value(*id, comp.document_units()).ok())
    {
        state.distance = d;
        if let Some(s) = comp.offset_faces_state_mut(feature) {
            s.distance = d;
        }
    }
    let name = comp
        .feature(feature)
        .map(|f| f.name().to_owned())
        .unwrap_or_default();
    crate::body_ops::recompute_with(comp, feature, |_, inputs| {
        plan_offset_faces(inputs, &state.input_faces, state.distance, &name)
    });
}

/// The `OffsetFacesFeature` readback surface.
#[derive(Clone, Copy, Debug)]
pub struct OffsetFacesFeature<'a> {
    comp: &'a Component,
    feature: FeatureId,
}

impl<'a> OffsetFacesFeature<'a> {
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

    fn state(&self) -> Option<&'a OffsetFacesState> {
        self.comp.offset_faces_state(self.feature)
    }

    /// `distance`: the distance parameter.
    #[must_use]
    pub fn distance(&self) -> Option<&'a ModelParameter> {
        let feature = self.comp.feature(self.feature)?;
        feature
            .parameters()
            .iter()
            .filter_map(|pid| self.comp.param(*pid))
            .find(|p| p.role() == OFFSET_FACES_DISTANCE_ROLE)
    }

    /// `inputFaces` (get).
    #[must_use]
    pub fn input_faces(&self) -> Option<&'a [FaceId]> {
        self.state().map(OffsetFacesState::input_faces)
    }

    /// `inputFaces` (set): the list is checked, then the roll-back gate.
    ///
    /// # Errors
    /// Code 3 for a null or empty list, then for a feature that cannot be
    /// edited.
    pub fn set_input_faces(
        comp: &mut Component,
        feature: FeatureId,
        faces: Option<Vec<FaceId>>,
    ) -> Result<(), FeatureError> {
        let Some(faces) = faces else {
            return Err(FeatureError::NullArgument("inputFaces"));
        };
        if faces.is_empty() {
            return Err(FeatureError::InvalidArgument("inputFaces"));
        }
        comp.rollback_state(feature).check()?;
        if let Some(s) = comp.offset_faces_state_mut(feature) {
            s.input_faces = faces;
        }
        recompute_offset_faces(comp, feature);
        Ok(())
    }
}

// ---------------------------------------------------------------------------
// ReplaceFace
// ---------------------------------------------------------------------------

/// One `targetFaces` value of a ReplaceFace: surface faces, surface bodies or
/// construction planes.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum ReplaceFaceTarget {
    /// A surface face.
    Face(FaceId),
    /// A surface body.
    SurfaceBody(BodyId),
    /// A construction plane.
    ConstructionPlane(PlaneId),
}

/// The `ReplaceFaceFeatureInput`: the source faces, the target, the
/// tangent-chain flag (true by default) and the target base feature.
#[derive(Clone, Debug)]
pub struct ReplaceFaceFeatureInput {
    source_faces: Vec<FaceId>,
    target_faces: Option<ReplaceFaceTarget>,
    is_tangent_chain: bool,
    target_base_feature: Option<FeatureId>,
}

impl ReplaceFaceFeatureInput {
    /// A fresh input: no sources, no target, tangent chain on.
    #[must_use]
    pub fn new() -> Self {
        Self {
            source_faces: Vec::new(),
            target_faces: None,
            is_tangent_chain: true,
            target_base_feature: None,
        }
    }

    /// `sourceFaces` (get).
    #[must_use]
    pub fn source_faces(&self) -> &[FaceId] {
        &self.source_faces
    }

    /// `sourceFaces` (set).
    ///
    /// # Errors
    /// Code 3 for a null list.
    pub fn set_source_faces(&mut self, faces: Option<Vec<FaceId>>) -> Result<(), FeatureError> {
        let Some(faces) = faces else {
            return Err(FeatureError::NullArgument("sourceFaces"));
        };
        self.source_faces = faces;
        Ok(())
    }

    /// `targetFaces` (get).
    #[must_use]
    pub const fn target_faces(&self) -> Option<ReplaceFaceTarget> {
        self.target_faces
    }

    /// `targetFaces` (set).
    ///
    /// # Errors
    /// Code 3 for a null target.
    pub fn set_target_faces(
        &mut self,
        target: Option<ReplaceFaceTarget>,
    ) -> Result<(), FeatureError> {
        let Some(target) = target else {
            return Err(FeatureError::NullArgument("targetFaces"));
        };
        self.target_faces = Some(target);
        Ok(())
    }

    /// `isTangentChain` (get).
    #[must_use]
    pub const fn is_tangent_chain(&self) -> bool {
        self.is_tangent_chain
    }

    /// `isTangentChain` (set).
    pub const fn set_is_tangent_chain(&mut self, chain: bool) {
        self.is_tangent_chain = chain;
    }

    /// `targetBaseFeature` (get).
    #[must_use]
    pub const fn target_base_feature(&self) -> Option<FeatureId> {
        self.target_base_feature
    }

    /// `targetBaseFeature` (set).
    pub const fn set_target_base_feature(&mut self, target: Option<FeatureId>) {
        self.target_base_feature = target;
    }
}

impl Default for ReplaceFaceFeatureInput {
    fn default() -> Self {
        Self::new()
    }
}

/// The stored ReplaceFace state.
#[derive(Clone, Debug)]
pub struct ReplaceFaceState {
    source_faces: Vec<FaceId>,
    target_faces: Option<ReplaceFaceTarget>,
    is_tangent_chain: bool,
}

impl ReplaceFaceState {
    /// The stored source faces.
    #[must_use]
    pub fn source_faces(&self) -> &[FaceId] {
        &self.source_faces
    }

    /// The stored target.
    #[must_use]
    pub const fn target_faces(&self) -> Option<ReplaceFaceTarget> {
        self.target_faces
    }

    /// The stored tangent-chain flag.
    #[must_use]
    pub const fn is_tangent_chain(&self) -> bool {
        self.is_tangent_chain
    }
}

/// The `ReplaceFaceFeatures` collection view.
#[derive(Clone, Copy, Debug)]
pub struct ReplaceFaceFeatures<'a> {
    comp: &'a Component,
}

impl<'a> ReplaceFaceFeatures<'a> {
    /// The collection view of a component.
    #[must_use]
    pub const fn new(comp: &'a Component) -> Self {
        Self { comp }
    }

    /// `item(index)`.
    ///
    /// # Errors
    /// Code 3 for an out-of-range index.
    pub fn item(&self, index: usize) -> Result<ReplaceFaceFeature<'a>, FeatureError> {
        live_of(self.comp, FeatureClass::ReplaceFace)
            .get(index)
            .map(|id| ReplaceFaceFeature::new(self.comp, *id))
            .ok_or(FeatureError::BadIndex)
    }

    /// `count`.
    #[must_use]
    pub fn count(&self) -> usize {
        live_of(self.comp, FeatureClass::ReplaceFace).len()
    }

    /// `itemByName(name)`.
    #[must_use]
    pub fn item_by_name(&self, name: &str) -> Option<ReplaceFaceFeature<'a>> {
        find_named(self.comp, FeatureClass::ReplaceFace, name)
            .map(|id| ReplaceFaceFeature::new(self.comp, id))
    }

    /// `createInput(sourceFaces, isTangentChain, targetFaces)`.
    #[must_use]
    pub fn create_input(
        source_faces: Vec<FaceId>,
        is_tangent_chain: bool,
        target_faces: ReplaceFaceTarget,
    ) -> ReplaceFaceFeatureInput {
        let mut input = ReplaceFaceFeatureInput::new();
        input.source_faces = source_faces;
        input.is_tangent_chain = is_tangent_chain;
        input.target_faces = Some(target_faces);
        input
    }

    /// `createInput` from the raw API.
    ///
    /// # Errors
    /// Code 3 for a null source list, then for a null target.
    pub fn create_input_raw(
        source_faces: Option<Vec<FaceId>>,
        is_tangent_chain: bool,
        target_faces: Option<ReplaceFaceTarget>,
    ) -> Result<ReplaceFaceFeatureInput, FeatureError> {
        let Some(source_faces) = source_faces else {
            return recorded(Err(FeatureError::NullArgument("sourceFaces")));
        };
        let Some(target_faces) = target_faces else {
            return recorded(Err(FeatureError::NullArgument("targetFaces")));
        };
        Ok(Self::create_input(
            source_faces,
            is_tangent_chain,
            target_faces,
        ))
    }
}

/// The source and target checks of a replace-face request.
fn check_replace_entities(
    comp: &Component,
    sources: &[FaceId],
    target: Option<ReplaceFaceTarget>,
) -> Result<(), FeatureError> {
    if let Some(ReplaceFaceTarget::SurfaceBody(body)) = target {
        comp.check_body_inputs([&body])?;
    }
    if !geometry_known(comp) {
        return Ok(());
    }
    let mut source_body = None;
    for face in sources {
        let Some((body, _)) = comp.face_owner(*face) else {
            return Err(FeatureError::InternalValidation(
                "a source face does not resolve",
            ));
        };
        match source_body {
            None => source_body = Some(body),
            Some(b) if b != body => {
                return Err(FeatureError::RequestFailed(
                    "the source faces lie on more than one body",
                ));
            }
            Some(_) => {}
        }
    }
    match target {
        Some(ReplaceFaceTarget::Face(face)) => {
            let Some((body, _)) = comp.face_owner(face) else {
                return Err(FeatureError::InternalValidation(
                    "the target face does not resolve",
                ));
            };
            if body_is_solid(comp, body) == Some(true) {
                return Err(FeatureError::RequestFailed(
                    "the target face lies on a solid body",
                ));
            }
        }
        Some(ReplaceFaceTarget::SurfaceBody(body)) => match body_is_solid(comp, body) {
            None => {
                return Err(FeatureError::InternalValidation(
                    "the target body does not resolve",
                ));
            }
            Some(true) => {
                return Err(FeatureError::RequestFailed("the target body is a solid"));
            }
            Some(false) => {}
        },
        Some(ReplaceFaceTarget::ConstructionPlane(_)) | None => {}
    }
    Ok(())
}

/// `ReplaceFaceFeatures.add(input)`: in a direct design the change is
/// applied and `add` fails with code 2, as no feature is created.
///
/// # Errors
/// The creation error, recorded in the last-error sink.
pub fn add_replace_face(
    comp: &mut Component,
    input: &ReplaceFaceFeatureInput,
) -> Result<FeatureId, FeatureError> {
    recorded(create_replace_face(comp, input))
}

fn create_replace_face(
    comp: &mut Component,
    input: &ReplaceFaceFeatureInput,
) -> Result<FeatureId, FeatureError> {
    if let Some(target) = input.target_base_feature {
        comp.check_target_base_feature(target)?;
    }
    check_replace_entities(comp, &input.source_faces, input.target_faces)?;
    if !comp.is_parametric_component() {
        return Err(FeatureError::InternalValidation(
            "a direct design keeps no replace-face feature",
        ));
    }
    // The faces are replaced as part of the request.
    let inputs = crate::body_ops::InputSnapshot::capture_all(comp);
    let name = comp.next_feature_name(FeatureClass::ReplaceFace);
    let planned = plan_replace_face(
        comp,
        &inputs,
        &input.source_faces,
        input.target_faces,
        input.is_tangent_chain,
        &name,
    )?;
    let id = comp.add_feature_with_roles(FeatureClass::ReplaceFace, &[]);
    comp.set_replace_face_state(
        id,
        ReplaceFaceState {
            source_faces: input.source_faces.clone(),
            target_faces: input.target_faces,
            is_tangent_chain: input.is_tangent_chain,
        },
    );
    comp.set_feature_inputs(id, inputs);
    crate::body_ops::apply_planned(comp, id, planned)?;
    Ok(id)
}

/// The surfaces a replace-face target offers: a construction plane's plane,
/// a surface body's face surfaces, a face's surface.
fn target_surfaces(
    comp: &Component,
    inputs: &crate::body_ops::InputSnapshot,
    target: ReplaceFaceTarget,
) -> Vec<cw_geom::Surface> {
    match target {
        ReplaceFaceTarget::ConstructionPlane(p) => comp
            .plane_geometry(p)
            .map(|plane| vec![cw_geom::Surface::Plane(*plane)])
            .unwrap_or_default(),
        ReplaceFaceTarget::SurfaceBody(b) => inputs
            .body(b)
            .or_else(|| comp.body_geometry(b))
            .map(|body| {
                body.faces()
                    .into_iter()
                    .filter_map(|f| body.face(f).map(|x| x.surface.clone()))
                    .collect()
            })
            .unwrap_or_default(),
        ReplaceFaceTarget::Face(f) => inputs
            .bodies()
            .iter()
            .find_map(|(_, body)| body.face(f).map(|x| vec![x.surface.clone()]))
            .unwrap_or_default(),
    }
}

/// The faces smoothly joined to `faces` across their edges, `faces` first:
/// a neighbour joins when the two faces' normals agree at the middle of the
/// edge they share.
pub(crate) fn tangent_chain(body: &cw_brep::BRepBody, faces: &[FaceId]) -> Vec<FaceId> {
    use cw_math::eval::{CurveEvaluator, SurfaceEvaluator};
    let mut out: Vec<FaceId> = faces.to_vec();
    let topo = body.topology();
    let mut k = 0;
    while k < out.len() {
        let face = out[k];
        k += 1;
        let Some(slot) = body.face_slot(face) else {
            continue;
        };
        for l in topo.face_loops(slot) {
            for c in topo.loop_coedges(*l) {
                let Some(edge_id) = topo.coedge(*c).map(|x| x.edge) else {
                    continue;
                };
                let Some(edge) = topo.edge(edge_id) else {
                    continue;
                };
                let (Some(curve), Some(range)) = (edge.curve.as_ref(), edge.parameter_range())
                else {
                    continue;
                };
                let Ok(mid) = curve.evaluate(0.5 * (range.start + range.end), 0) else {
                    continue;
                };
                for other in topo.edge_coedges(edge_id) {
                    let Some(cw_topology::CoEdgeOwner::Loop(ol)) =
                        topo.coedge(*other).map(|x| x.owner)
                    else {
                        continue;
                    };
                    let Some(other_slot) = topo.loop_(ol).map(|x| x.face) else {
                        continue;
                    };
                    let Some(other_face) = body
                        .faces()
                        .into_iter()
                        .find(|h| body.face_slot(*h) == Some(other_slot))
                    else {
                        continue;
                    };
                    if out.contains(&other_face) {
                        continue;
                    }
                    let normal = |h: FaceId| {
                        let e = body.face_evaluator(h)?;
                        e.normal_at_point(mid.point).ok()
                    };
                    if let (Some(a), Some(b)) = (normal(face), normal(other_face))
                        && a.normalized().dot(b.normalized()) >= (1e-6f64).cos()
                    {
                        out.push(other_face);
                    }
                }
            }
        }
    }
    out
}

/// The replace face compute: every source face (with its smoothly joined
/// neighbours when chained) takes the target surface nearest it, and its
/// neighbours follow. `None` when no face or target resolves (the
/// handle-only model).
///
/// # Errors
/// As [`tweak_failure`].
fn plan_replace_face(
    comp: &Component,
    inputs: &crate::body_ops::InputSnapshot,
    sources: &[FaceId],
    target: Option<ReplaceFaceTarget>,
    chain: bool,
    name: &str,
) -> Result<Option<crate::body_ops::BodyOutcome>, FeatureError> {
    use cw_math::eval::SurfaceEvaluator;
    let Some(target) = target else {
        return Ok(None);
    };
    let surfaces = target_surfaces(comp, inputs, target);
    if surfaces.is_empty() {
        return Ok(None);
    }
    let groups = faces_by_body(inputs, sources);
    if groups.is_empty() {
        return Ok(None);
    }
    let mut outcome = crate::body_ops::BodyOutcome::default();
    for (owner, list) in groups {
        let Some(body) = inputs.body(owner) else {
            continue;
        };
        let list = if chain {
            tangent_chain(body, &list)
        } else {
            list
        };
        let mut changes = Vec::new();
        for f in list {
            let outline = crate::body_ops::face_outer_polyline(body, f)
                .ok_or(FeatureError::InternalValidation("the face cannot be read"))?;
            let (_, probe) = crate::body_ops::newell(&outline);
            let nearest = surfaces
                .iter()
                .filter_map(|s| {
                    let uv = s.parameter_at_point(probe).ok()?;
                    let q = s.evaluate(uv, 0).ok()?.point;
                    Some(((q - probe).length(), s))
                })
                .min_by(|a, b| a.0.total_cmp(&b.0))
                .map(|(_, s)| s.clone())
                .ok_or(FeatureError::InternalValidation(
                    "the target surface cannot be read",
                ))?;
            changes.push((f, nearest));
        }
        let tweaked =
            crate::tweak::tweak_faces(body, &changes).map_err(|e| tweak_failure(e, name))?;
        outcome.bodies.push((Some(owner), tweaked));
    }
    Ok(Some(outcome))
}

/// Recomputes a replace face after an edit.
fn recompute_replace_face(comp: &mut Component, feature: FeatureId) {
    let Some(state) = comp.replace_face_state(feature).cloned() else {
        return;
    };
    let name = comp
        .feature(feature)
        .map(|f| f.name().to_owned())
        .unwrap_or_default();
    crate::body_ops::recompute_with(comp, feature, |c, inputs| {
        plan_replace_face(
            c,
            inputs,
            &state.source_faces,
            state.target_faces,
            state.is_tangent_chain,
            &name,
        )
    });
}

/// The `ReplaceFaceFeature` readback surface; it has no source-faces getter.
#[derive(Clone, Copy, Debug)]
pub struct ReplaceFaceFeature<'a> {
    comp: &'a Component,
    feature: FeatureId,
}

impl<'a> ReplaceFaceFeature<'a> {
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

    fn state(&self) -> Option<&'a ReplaceFaceState> {
        self.comp.replace_face_state(self.feature)
    }

    /// `targetFaces` (get).
    #[must_use]
    pub fn target_faces(&self) -> Option<ReplaceFaceTarget> {
        self.state().and_then(ReplaceFaceState::target_faces)
    }

    /// `isTangentChain` (get).
    #[must_use]
    pub fn is_tangent_chain(&self) -> Option<bool> {
        self.state().map(ReplaceFaceState::is_tangent_chain)
    }

    /// `setInputEntities(sourceFaces, isTangentChain)`: the roll-back gate
    /// runs first, then the null check.
    ///
    /// # Errors
    /// Code 3 for a feature that cannot be edited, then for a null list.
    pub fn set_input_entities(
        comp: &mut Component,
        feature: FeatureId,
        source_faces: Option<Vec<FaceId>>,
        is_tangent_chain: bool,
    ) -> Result<bool, FeatureError> {
        comp.rollback_state(feature).check()?;
        let Some(source_faces) = source_faces else {
            return Err(FeatureError::NullArgument("sourceFaces"));
        };
        let target = comp
            .replace_face_state(feature)
            .and_then(ReplaceFaceState::target_faces);
        check_replace_entities(comp, &source_faces, target)?;
        if let Some(s) = comp.replace_face_state_mut(feature) {
            s.source_faces = source_faces;
            s.is_tangent_chain = is_tangent_chain;
        }
        recompute_replace_face(comp, feature);
        Ok(true)
    }

    /// `targetFaces` (set): the roll-back gate runs first, then the null
    /// check.
    ///
    /// # Errors
    /// Code 3 for a feature that cannot be edited, then for a null target.
    pub fn set_target_faces(
        comp: &mut Component,
        feature: FeatureId,
        target: Option<ReplaceFaceTarget>,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        let Some(target) = target else {
            return Err(FeatureError::NullArgument("targetFaces"));
        };
        check_replace_entities(comp, &[], Some(target))?;
        if let Some(s) = comp.replace_face_state_mut(feature) {
            s.target_faces = Some(target);
        }
        recompute_replace_face(comp, feature);
        Ok(())
    }
}

// ---------------------------------------------------------------------------
// ReverseNormal
// ---------------------------------------------------------------------------

/// The stored ReverseNormal state: the surface bodies.
#[derive(Clone, Debug)]
pub struct ReverseNormalState {
    surfaces: Vec<BodyId>,
}

impl ReverseNormalState {
    /// `surfaces` (get).
    #[must_use]
    pub fn surfaces(&self) -> &[BodyId] {
        &self.surfaces
    }
}

/// Checks the bodies of a reverse-normal request in order, stopping at the
/// first bad one.
fn check_surfaces(comp: &Component, surfaces: &[BodyId]) -> Result<(), FeatureError> {
    comp.check_body_inputs(surfaces)?;
    for body in surfaces {
        if body_unresolvable(comp, *body) {
            return Err(FeatureError::InternalValidation(
                "a surface body does not resolve",
            ));
        }
        if body_is_solid(comp, *body) == Some(true) {
            return Err(FeatureError::RequestFailed(
                "only surface bodies are allowed",
            ));
        }
    }
    Ok(())
}

/// `ReverseNormalFeatures.add(surfaces)`.
///
/// # Errors
/// Code 3 for a null collection or a solid body.
pub fn add_reverse_normal(
    comp: &mut Component,
    surfaces: Option<Vec<BodyId>>,
) -> Result<Option<FeatureId>, FeatureError> {
    add_reverse_normal_raw(comp, surfaces.map(|s| s.into_iter().map(Some).collect()))
}

/// `ReverseNormalFeatures.add(surfaces)` from the raw API: null entries are
/// skipped; in a direct design no feature is created (null, with no error).
///
/// # Errors
/// Code 3 for a null collection or a solid body; code 2 for a body that does
/// not resolve.
pub fn add_reverse_normal_raw(
    comp: &mut Component,
    surfaces: Option<Vec<Option<BodyId>>>,
) -> Result<Option<FeatureId>, FeatureError> {
    recorded(create_reverse_normal(comp, surfaces))
}

fn create_reverse_normal(
    comp: &mut Component,
    surfaces: Option<Vec<Option<BodyId>>>,
) -> Result<Option<FeatureId>, FeatureError> {
    let Some(surfaces) = surfaces else {
        return Err(FeatureError::NullArgument("surfaces"));
    };
    let surfaces: Vec<BodyId> = surfaces.into_iter().flatten().collect();
    check_surfaces(comp, &surfaces)?;
    // The faces are turned over as part of the request.
    let inputs = crate::body_ops::InputSnapshot::capture_all(comp);
    let planned = crate::surface_ops::plan_reverse_normal(&inputs, &surfaces);
    if !comp.is_parametric_component() {
        if let Some(outcome) = planned {
            crate::body_ops::apply_bodies(comp, outcome);
        }
        return Ok(None);
    }
    let id = comp.add_feature_with_roles(FeatureClass::ReverseNormal, &[]);
    comp.set_reverse_normal_state(id, ReverseNormalState { surfaces });
    comp.set_feature_inputs(id, inputs);
    crate::body_ops::apply_planned(comp, id, planned)?;
    Ok(Some(id))
}

/// The `ReverseNormalFeatures` collection view; there is no `createInput`.
#[derive(Clone, Copy, Debug)]
pub struct ReverseNormalFeatures<'a> {
    comp: &'a Component,
}

impl<'a> ReverseNormalFeatures<'a> {
    /// The collection view of a component.
    #[must_use]
    pub const fn new(comp: &'a Component) -> Self {
        Self { comp }
    }

    /// `item(index)`: null without an error when out of range.
    #[must_use]
    pub fn item(&self, index: usize) -> Option<ReverseNormalFeature<'a>> {
        live_of(self.comp, FeatureClass::ReverseNormal)
            .get(index)
            .map(|id| ReverseNormalFeature::new(self.comp, *id))
    }

    /// `count`.
    #[must_use]
    pub fn count(&self) -> usize {
        live_of(self.comp, FeatureClass::ReverseNormal).len()
    }

    /// `itemByName(name)`.
    #[must_use]
    pub fn item_by_name(&self, name: &str) -> Option<ReverseNormalFeature<'a>> {
        find_named(self.comp, FeatureClass::ReverseNormal, name)
            .map(|id| ReverseNormalFeature::new(self.comp, id))
    }
}

/// The `ReverseNormalFeature` readback surface.
#[derive(Clone, Copy, Debug)]
pub struct ReverseNormalFeature<'a> {
    comp: &'a Component,
    feature: FeatureId,
}

impl<'a> ReverseNormalFeature<'a> {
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

    /// `surfaces` (get).
    #[must_use]
    pub fn surfaces(&self) -> Option<&'a [BodyId]> {
        self.comp
            .reverse_normal_state(self.feature)
            .map(ReverseNormalState::surfaces)
    }

    /// `surfaces` (set): null and empty fail, then the roll-back gate, then
    /// the body checks.
    ///
    /// # Errors
    /// Code 3 for a null or empty collection, a feature that cannot be edited
    /// or a solid body.
    pub fn set_surfaces(
        comp: &mut Component,
        feature: FeatureId,
        surfaces: Option<Vec<BodyId>>,
    ) -> Result<(), FeatureError> {
        let Some(surfaces) = surfaces else {
            return Err(FeatureError::NullArgument("surfaces"));
        };
        if surfaces.is_empty() {
            return Err(FeatureError::InvalidArgument("surfaces"));
        }
        comp.rollback_state(feature).check()?;
        check_surfaces(comp, &surfaces)?;
        if let Some(s) = comp.reverse_normal_state_mut(feature) {
            s.surfaces.clone_from(&surfaces);
        }
        crate::body_ops::recompute_with(comp, feature, |_, inputs| {
            Ok(crate::surface_ops::plan_reverse_normal(inputs, &surfaces))
        });
        Ok(())
    }
}

// ---------------------------------------------------------------------------
// Remove
// ---------------------------------------------------------------------------

/// One `itemToRemove` value of a Remove: a body or a component occurrence.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum RemoveItem {
    /// A solid or surface body.
    Body(BodyId),
    /// A component occurrence.
    Occurrence(OccurrenceId),
}

/// The stored Remove state: the removed item.
#[derive(Clone, Debug)]
pub struct RemoveState {
    item: RemoveItem,
}

impl RemoveState {
    /// `itemToRemove` (get).
    #[must_use]
    pub const fn item(&self) -> &RemoveItem {
        &self.item
    }
}

/// `RemoveFeatures.add(itemToRemove)`.
///
/// # Errors
/// Code 3 in a direct design, then for a null item; code 2 for a body or an
/// occurrence that does not resolve; code 3 for an item already removed.
pub fn add_remove(
    comp: &mut Component,
    item: Option<RemoveItem>,
) -> Result<FeatureId, FeatureError> {
    recorded(create_remove(comp, item))
}

fn create_remove(
    comp: &mut Component,
    item: Option<RemoveItem>,
) -> Result<FeatureId, FeatureError> {
    if !comp.is_parametric_component() {
        return Err(FeatureError::RequestFailed(
            "remove is not available in a direct design",
        ));
    }
    let Some(item) = item else {
        return Err(FeatureError::NullArgument("itemToRemove"));
    };
    match item {
        RemoveItem::Body(body) if body_unresolvable(comp, body) => {
            return Err(FeatureError::InternalValidation(
                "the body does not resolve",
            ));
        }
        RemoveItem::Occurrence(occurrence)
            if comp.resolve_occurrence(occurrence).is_none()
                && !comp.is_occurrence_removed(occurrence) =>
        {
            return Err(FeatureError::InternalValidation(
                "the occurrence does not resolve",
            ));
        }
        _ => {}
    }
    if comp.is_item_removed(item) {
        return Err(FeatureError::InvalidArgument("itemToRemove"));
    }
    let label = match item {
        RemoveItem::Body(_) => "RemoveBody",
        RemoveItem::Occurrence(_) => "RemoveInstance",
    };
    let id = comp.add_feature_with_counted_label(FeatureClass::Remove, &[], true, label);
    comp.set_remove_state(id, RemoveState { item });
    Ok(id)
}

/// The `RemoveFeatures` collection view; there is no `createInput`.
#[derive(Clone, Copy, Debug)]
pub struct RemoveFeatures<'a> {
    comp: &'a Component,
}

impl<'a> RemoveFeatures<'a> {
    /// The collection view of a component.
    #[must_use]
    pub const fn new(comp: &'a Component) -> Self {
        Self { comp }
    }

    /// `item(index)`.
    ///
    /// # Errors
    /// Code 3 for an out-of-range index.
    pub fn item(&self, index: usize) -> Result<RemoveFeature<'a>, FeatureError> {
        live_of(self.comp, FeatureClass::Remove)
            .get(index)
            .map(|id| RemoveFeature::new(self.comp, *id))
            .ok_or(FeatureError::BadIndex)
    }

    /// `count`.
    #[must_use]
    pub fn count(&self) -> usize {
        live_of(self.comp, FeatureClass::Remove).len()
    }

    /// `itemByName(name)`.
    #[must_use]
    pub fn item_by_name(&self, name: &str) -> Option<RemoveFeature<'a>> {
        find_named(self.comp, FeatureClass::Remove, name)
            .map(|id| RemoveFeature::new(self.comp, id))
    }
}

/// The `RemoveFeature` readback surface.
#[derive(Clone, Copy, Debug)]
pub struct RemoveFeature<'a> {
    comp: &'a Component,
    feature: FeatureId,
}

impl<'a> RemoveFeature<'a> {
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

    /// `itemToRemove` (get): read without a roll-back check.
    #[must_use]
    pub fn item_to_remove(&self) -> Option<&'a RemoveItem> {
        self.comp.remove_state(self.feature).map(RemoveState::item)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::error::FeatureErrorCode;
    use crate::{Component, add_base_feature};

    fn face(id: u32) -> FaceId {
        FaceId::new(id)
    }

    fn body(id: u32) -> BodyId {
        BodyId::new(id)
    }

    // -----------------------------------------------------------------------
    // MergeFaces
    // -----------------------------------------------------------------------

    #[test]
    fn merge_faces_input_checks() {
        let input = MergeFacesFeatureInput::new();
        assert!(input.input_faces().is_empty());
        assert!(!input.is_chain_selection());
        let input = MergeFacesFeatures::create_input(vec![face(1), face(2)], true).unwrap();
        assert_eq!(input.input_faces(), &[face(1), face(2)]);
        for faces in [None, Some(vec![])] {
            let err = MergeFacesFeatures::create_input_raw(faces, false).unwrap_err();
            assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        }
        // A null element fails; the setter cleared first, so the elements
        // before it stay.
        let mut input = MergeFacesFeatures::create_input(vec![face(9)], false).unwrap();
        let err = input
            .set_input_faces_raw(Some(vec![Some(face(4)), None, Some(face(5))]))
            .unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(input.input_faces(), &[face(4)]);
    }

    #[test]
    fn merge_faces_needs_the_direct_environment() {
        let input = MergeFacesFeatures::create_input(vec![face(1)], false).unwrap();
        let mut direct = Component::new_direct();
        assert!(add_merge_faces(&mut direct, Some(&input)).unwrap());
        let mut comp = Component::new();
        let base = add_base_feature(&mut comp).unwrap();
        let outside = add_merge_faces(&mut comp, Some(&input)).unwrap_err();
        assert_eq!(outside.code(), FeatureErrorCode::InternalValidationError);
        assert!(crate::base_feature::BaseFeature::start_edit(
            &mut comp, base
        ));
        assert!(add_merge_faces(&mut comp, Some(&input)).unwrap());
        assert!(crate::base_feature::BaseFeature::finish_edit(
            &mut comp, base
        ));
        let after = add_merge_faces(&mut comp, Some(&input)).unwrap_err();
        assert_eq!(after.code(), FeatureErrorCode::InternalValidationError);
        let err = add_merge_faces(&mut direct, None).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    }

    #[test]
    fn merge_faces_refuses_a_creation_occurrence_a_remove_has_removed() {
        let mut comp = Component::new();
        let gone = comp.allocate_occurrence();
        let live = comp.allocate_occurrence();
        add_remove(&mut comp, Some(RemoveItem::Occurrence(gone))).unwrap();
        let base = add_base_feature(&mut comp).unwrap();
        assert!(crate::base_feature::BaseFeature::start_edit(
            &mut comp, base
        ));
        let mut input = MergeFacesFeatures::create_input(vec![face(1)], false).unwrap();
        input.set_creation_occurrence(Some(gone));
        let err = add_merge_faces(&mut comp, Some(&input)).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        input.set_creation_occurrence(Some(live));
        assert!(add_merge_faces(&mut comp, Some(&input)).unwrap());
    }

    // -----------------------------------------------------------------------
    // OffsetFaces
    // -----------------------------------------------------------------------

    #[test]
    fn offset_faces_add_writes_the_distance() {
        let mut comp = Component::new();
        let input =
            OffsetFacesFeatures::create_input(vec![face(1), face(2)], ValueInput::Real(3.0))
                .unwrap();
        let id = add_offset_faces(&mut comp, &input).unwrap().unwrap();
        let view = OffsetFacesFeatures::new(&comp).item(0).unwrap();
        assert_eq!(view.id(), id);
        let distance = view.distance().unwrap();
        assert_eq!(distance.role(), "rParamDistance");
        assert!((distance.value(comp.document_units()).unwrap() - 3.0).abs() < 1e-12);
        assert_eq!(view.input_faces(), Some(&[face(1), face(2)][..]));
        assert!(OffsetFacesFeatures::new(&comp).item(5).is_none());
    }

    #[test]
    fn offset_faces_set_input_faces_checks_then_gates() {
        let mut comp = Component::new();
        let input =
            OffsetFacesFeatures::create_input(vec![face(1)], ValueInput::Real(1.0)).unwrap();
        let id = add_offset_faces(&mut comp, &input).unwrap().unwrap();
        let err = OffsetFacesFeature::set_input_faces(&mut comp, id, Some(vec![])).unwrap_err();
        assert!(matches!(err, FeatureError::InvalidArgument("inputFaces")));
        let err =
            OffsetFacesFeature::set_input_faces(&mut comp, id, Some(vec![face(9)])).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        comp.roll_to(id).unwrap();
        OffsetFacesFeature::set_input_faces(&mut comp, id, Some(vec![face(9)])).unwrap();
        assert_eq!(
            OffsetFacesFeatures::new(&comp)
                .item(0)
                .unwrap()
                .input_faces(),
            Some(&[face(9)][..])
        );
    }

    // -----------------------------------------------------------------------
    // ReplaceFace
    // -----------------------------------------------------------------------

    #[test]
    fn replace_face_setters_gate_before_the_null_check() {
        let mut comp = Component::new();
        let input = ReplaceFaceFeatures::create_input(
            vec![face(1)],
            true,
            ReplaceFaceTarget::Face(face(7)),
        );
        let id = add_replace_face(&mut comp, &input).unwrap();
        let err = ReplaceFaceFeature::set_target_faces(&mut comp, id, None).unwrap_err();
        assert!(matches!(err, FeatureError::NotRolledBack));
        let err = ReplaceFaceFeature::set_input_entities(&mut comp, id, None, true).unwrap_err();
        assert!(matches!(err, FeatureError::NotRolledBack));
        comp.roll_to(id).unwrap();
        let err = ReplaceFaceFeature::set_target_faces(&mut comp, id, None).unwrap_err();
        assert!(matches!(err, FeatureError::NullArgument("targetFaces")));
        assert!(
            ReplaceFaceFeature::set_input_entities(&mut comp, id, Some(vec![face(3)]), false)
                .unwrap()
        );
        let view = ReplaceFaceFeatures::new(&comp).item(0).unwrap();
        assert_eq!(view.is_tangent_chain(), Some(false));
        assert_eq!(
            comp.replace_face_state(id).unwrap().source_faces(),
            &[face(3)]
        );
    }

    // -----------------------------------------------------------------------
    // ReverseNormal
    // -----------------------------------------------------------------------

    #[test]
    fn reverse_normal_add_and_setter() {
        let mut comp = Component::new();
        let err = add_reverse_normal(&mut comp, None).unwrap_err();
        assert!(matches!(err, FeatureError::NullArgument("surfaces")));
        let id = add_reverse_normal_raw(&mut comp, Some(vec![Some(body(1)), None, Some(body(2))]))
            .unwrap()
            .unwrap();
        let view = ReverseNormalFeatures::new(&comp).item(0).unwrap();
        assert_eq!(view.id(), id);
        assert_eq!(view.surfaces(), Some(&[body(1), body(2)][..]));
        let err = ReverseNormalFeature::set_surfaces(&mut comp, id, Some(vec![])).unwrap_err();
        assert!(matches!(err, FeatureError::InvalidArgument("surfaces")));
        let err =
            ReverseNormalFeature::set_surfaces(&mut comp, id, Some(vec![body(5)])).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        comp.roll_to(id).unwrap();
        ReverseNormalFeature::set_surfaces(&mut comp, id, Some(vec![body(5)])).unwrap();
        assert_eq!(
            ReverseNormalFeatures::new(&comp)
                .item(0)
                .unwrap()
                .surfaces(),
            Some(&[body(5)][..])
        );
    }

    // -----------------------------------------------------------------------
    // §3.5 Remove
    // -----------------------------------------------------------------------

    #[test]
    fn remove_feature_class_surface() {
        assert_eq!(FeatureClass::Remove.index(), 46);
        assert_eq!(
            FeatureClass::Remove.class_type(),
            "cw::fusion::RemoveFeature"
        );
        assert_eq!(FeatureClass::Remove.default_name_key(), "FeatureDeleteBody");
        assert!(FeatureClass::Remove.is_proxyable());
        assert!(FeatureClass::Remove.initial_parameter_roles().is_empty());
    }

    #[test]
    fn remove_add_null_and_direct_fail_with_code_3() {
        // §3.5 RESOLVED: a null item fails with code 3.
        let mut comp = Component::new();
        let err = add_remove(&mut comp, None).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert!(matches!(err, FeatureError::NullArgument("itemToRemove")));

        // §3.5 RESOLVED: in a direct-modeling design `add` always fails with
        // code 3 (Remove is not supported there).
        let mut direct = Component::new_direct();
        let err = add_remove(&mut direct, Some(RemoveItem::Body(body(1)))).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    }

    #[test]
    fn remove_add_stores_the_item_and_readback_is_ungated() {
        let mut comp = Component::new();
        let occ = comp.allocate_occurrence();
        let id = add_remove(&mut comp, Some(RemoveItem::Occurrence(occ))).unwrap();

        // The feature stores the item; the read-only readback runs no
        // API-layer roll-back check (§21.1d lists no member of this class).
        let view = RemoveFeatures::new(&comp).item(0).unwrap();
        assert_eq!(view.id(), id);
        assert_eq!(view.item_to_remove(), Some(&RemoveItem::Occurrence(occ)));

        // The body path stores too.
        let id2 = add_remove(&mut comp, Some(RemoveItem::Body(body(3)))).unwrap();
        assert_eq!(comp.feature(id2).unwrap().class(), FeatureClass::Remove);
        assert_eq!(
            RemoveFeatures::new(&comp).item(1).unwrap().item_to_remove(),
            Some(&RemoveItem::Body(body(3)))
        );
        assert_eq!(RemoveFeatures::new(&comp).count(), 2);
    }

    #[test]
    fn remove_delete_me_clears_the_state() {
        let mut comp = Component::new();
        let id = add_remove(&mut comp, Some(RemoveItem::Body(body(1)))).unwrap();
        assert!(comp.delete_me(id).unwrap());
        assert!(comp.remove_state(id).is_none());
        assert_eq!(RemoveFeatures::new(&comp).count(), 0);
    }

    #[test]
    fn remove_timeline_effect_hides_and_restores_the_item() {
        let mut comp = Component::new();
        let occ = comp.allocate_occurrence();
        let body_item = RemoveItem::Body(body(7));
        let id = add_remove(&mut comp, Some(RemoveItem::Occurrence(occ))).unwrap();
        let id2 = add_remove(&mut comp, Some(body_item)).unwrap();

        // No rollback is active (the marker sits at the end): both nodes are
        // active, so both items are absent from the end of their Remove nodes
        // onward (§3.5). An item no Remove targets stays visible.
        assert!(comp.is_item_removed(RemoveItem::Occurrence(occ)));
        assert!(comp.is_item_removed(body_item));
        assert!(!comp.is_item_removed(RemoveItem::Body(body(8))));

        // Rolling back before the second Remove restores its item; the first
        // node is still ahead of the marker, so its item stays removed.
        comp.roll_to(id2).unwrap();
        assert!(comp.is_item_removed(RemoveItem::Occurrence(occ)));
        assert!(!comp.is_item_removed(body_item));

        // Rolling back before the first Remove restores both items (the second
        // node now sits behind the marker).
        comp.roll_to(id).unwrap();
        assert!(!comp.is_item_removed(RemoveItem::Occurrence(occ)));
        assert!(!comp.is_item_removed(body_item));

        // A marker before every node (node 0) leaves the whole timeline
        // rolled back: nothing is removed.
        comp.set_timeline_marker(Some(0));
        assert!(!comp.is_item_removed(RemoveItem::Occurrence(occ)));
        assert!(!comp.is_item_removed(body_item));
    }

    #[test]
    fn suppressed_remove_removes_nothing() {
        let mut comp = Component::new();
        let id = add_remove(&mut comp, Some(RemoveItem::Body(body(1)))).unwrap();
        assert!(comp.is_item_removed(RemoveItem::Body(body(1))));

        // A suppressed Remove is excluded from compute (§3.1): its item stays.
        comp.set_suppressed(id, true).unwrap();
        assert!(!comp.is_item_removed(RemoveItem::Body(body(1))));

        comp.set_suppressed(id, false).unwrap();
        assert!(comp.is_item_removed(RemoveItem::Body(body(1))));
    }

    #[test]
    fn deleted_remove_restores_its_item() {
        let mut comp = Component::new();
        let id = add_remove(&mut comp, Some(RemoveItem::Body(body(2)))).unwrap();
        assert!(comp.is_item_removed(RemoveItem::Body(body(2))));
        assert!(comp.delete_me(id).unwrap());
        assert!(!comp.is_item_removed(RemoveItem::Body(body(2))));
    }

    #[test]
    fn remove_predicate_applies_to_body_and_occurrence_resolution() {
        let mut comp = Component::new();
        let occ = comp.allocate_occurrence();
        let other_occ = comp.allocate_occurrence();
        let body_item = body(7);
        comp.register_body(body_item);
        comp.register_body(body(8));
        let id = add_remove(&mut comp, Some(RemoveItem::Occurrence(occ))).unwrap();
        let id2 = add_remove(&mut comp, Some(RemoveItem::Body(body_item))).unwrap();

        // No rollback is active: both Remove nodes are active, so both items
        // are absent from resolution (§3.5). Untargeted items stay visible.
        assert_eq!(comp.resolve_body(body_item), None);
        assert_eq!(comp.resolve_occurrence(occ), None);
        assert_eq!(comp.resolve_body(body(8)), Some(body(8)));
        assert_eq!(comp.resolve_occurrence(other_occ), Some(other_occ));

        // The ownership scope: a body this component never registered (foreign
        // or never allocated) does not resolve, and neither does one the
        // topology layer has unregistered (deleted).
        assert_eq!(comp.resolve_body(body(9)), None);
        comp.register_body(body(10));
        assert_eq!(comp.resolve_body(body(10)), Some(body(10)));
        assert!(comp.unregister_body(body(10)));
        assert_eq!(comp.resolve_body(body(10)), None);

        // A foreign or unallocated occurrence never resolves (§1.3 scope),
        // removed or not.
        let mut foreign = Component::new();
        let foreign_occ = foreign.allocate_occurrence();
        assert_eq!(comp.resolve_occurrence(foreign_occ), None);
        assert_eq!(
            comp.resolve_occurrence(OccurrenceId::new(comp.id(), 99)),
            None
        );

        // Rolling back before the second Remove restores its body; the first
        // node is still active, so its occurrence stays removed.
        comp.roll_to(id2).unwrap();
        assert_eq!(comp.resolve_body(body_item), Some(body_item));
        assert_eq!(comp.resolve_occurrence(occ), None);

        // Rolling back before the first Remove restores both items.
        comp.roll_to(id).unwrap();
        assert_eq!(comp.resolve_body(body_item), Some(body_item));
        assert_eq!(comp.resolve_occurrence(occ), Some(occ));

        // A suppressed Remove removes nothing: its occurrence resolves again
        // even with no rollback active.
        comp.set_timeline_marker(None);
        comp.set_suppressed(id, true).unwrap();
        assert_eq!(comp.resolve_occurrence(occ), Some(occ));
    }

    #[test]
    fn occurrence_enumeration_hides_removed_occurrences_across_rollback() {
        let mut comp = Component::new();
        let first = comp.allocate_occurrence();
        let second = comp.allocate_occurrence();
        let id = add_remove(&mut comp, Some(RemoveItem::Occurrence(second))).unwrap();

        // No rollback: the removed occurrence is absent from the enumeration
        // (§3.5); allocation order is kept.
        assert_eq!(comp.live_occurrences().collect::<Vec<_>>(), vec![first]);

        // Suppressing the Remove removes nothing: the occurrence stays.
        comp.set_suppressed(id, true).unwrap();
        assert_eq!(
            comp.live_occurrences().collect::<Vec<_>>(),
            vec![first, second]
        );
        comp.set_suppressed(id, false).unwrap();
        assert_eq!(comp.live_occurrences().collect::<Vec<_>>(), vec![first]);

        // Rolling back before the Remove restores it to the enumeration.
        comp.roll_to(id).unwrap();
        assert_eq!(
            comp.live_occurrences().collect::<Vec<_>>(),
            vec![first, second]
        );
    }

    #[test]
    fn proxy_creation_refuses_an_occurrence_a_remove_has_removed() {
        // §3.5 + §1.3: createForAssemblyContext resolves the occurrence in the
        // current timeline state. While a Remove of it is active the
        // occurrence is absent (code 3, no proxy); rolled back before the
        // Remove it is present again and the proxy is made.
        let mut comp = Component::new();
        let occ = comp.allocate_occurrence();
        let feature = add_remove(&mut comp, Some(RemoveItem::Body(body(40)))).unwrap();
        let remove = add_remove(&mut comp, Some(RemoveItem::Occurrence(occ))).unwrap();
        let err = comp.create_for_assembly_context(feature, occ).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert!(comp.feature(feature).unwrap().is_native());

        comp.roll_to(remove).unwrap();
        assert!(matches!(
            comp.create_for_assembly_context(feature, occ).unwrap(),
            crate::assembly::ProxyResult::Proxy(_)
        ));
    }

    #[test]
    fn body_inputs_refuse_a_body_a_remove_has_removed() {
        // §3.5: a removed body is absent from the end of its Remove onward,
        // so the body-taking direct-edit inputs refuse it (code 3) — at add
        // and at the gated setters — and Remove refuses removing it again.
        // Rolled back before the Remove, the body is consumable again.
        let mut comp = Component::new();
        let gone = body(41);
        let remove = add_remove(&mut comp, Some(RemoveItem::Body(gone))).unwrap();

        let err = add_reverse_normal(&mut comp, Some(vec![body(42), gone])).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        let input = ReplaceFaceFeatures::create_input(
            vec![face(1)],
            false,
            ReplaceFaceTarget::SurfaceBody(gone),
        );
        let err = add_replace_face(&mut comp, &input).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        let err = add_remove(&mut comp, Some(RemoveItem::Body(gone))).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);

        // The gated setters refuse it on a feature that passes the gate.
        let normal = add_reverse_normal(&mut comp, Some(vec![body(42)]))
            .unwrap()
            .unwrap();
        let replace = add_replace_face(
            &mut comp,
            &ReplaceFaceFeatures::create_input(
                vec![face(1)],
                false,
                ReplaceFaceTarget::SurfaceBody(body(42)),
            ),
        )
        .unwrap();
        comp.roll_to(normal).unwrap();
        // The marker now sits before `normal`, after the Remove: still gone.
        let err =
            ReverseNormalFeature::set_surfaces(&mut comp, normal, Some(vec![gone])).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        comp.roll_to(replace).unwrap();
        let err = ReplaceFaceFeature::set_target_faces(
            &mut comp,
            replace,
            Some(ReplaceFaceTarget::SurfaceBody(gone)),
        )
        .unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);

        // Rolled back before the Remove, the body is present again.
        comp.roll_to(remove).unwrap();
        assert!(add_reverse_normal(&mut comp, Some(vec![gone])).is_ok());
    }
}
