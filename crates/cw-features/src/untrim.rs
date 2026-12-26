//! `untrim.rs`: the untrim family model (M-Z §17.3).
//!
//! `UntrimFeatures` / `UntrimFeature` / `UntrimFeatureInput` (M-Z §17.3):
//!
//! - The input is created through the two factories
//!   `createInputFromFaces(faces, untrimLoopType, extensionDistance = null)`
//!   and `createInputFromLoops(loops, extensionDistance = null)`.
//! - Faces: a null list, a loop type outside 0..=3, the manual type (at
//!   `createInputFromFaces` only), a face of a solid body or a face outside
//!   the component fail with code 3. Loops: a null list, a loop of a solid
//!   body, a loop outside the component or a loop edge that is not bounded
//!   by exactly one face fail with code 3. The body checks run where the
//!   body geometry is registered.
//! - A face-based definition keeps the faces as given and the loop type; the
//!   loops are picked from the faces at each compute. A loop-based input
//!   reports `ManualLoopsUntrimType` and its `facesToUntrim` is null.
//! - `add` runs the target-base-feature check first; the input has no public
//!   `targetBaseFeature`, so the target is always null. An empty face or loop
//!   list creates nothing and fails with code 2.
//! - Every parametric untrim owns one length parameter, `Extension
//!   Distance`: the input's distance, or 0 without one.
//! - The default name is `SurfaceUntrim` plus the running number.
//! - Direct features carry no state (§6.3).

use cw_topology::{FaceId, LoopId};

use crate::component::Component;
use crate::error::{FeatureError, record_feature_error};
use crate::extent::ValueInput;
use crate::feature::{Feature, FeatureClass, FeatureId};
use crate::parameter::ParamId;

/// The role of the extension distance parameter.
pub const EXTENSION_DISTANCE_ROLE: &str = "Extension Distance";

// ---------------------------------------------------------------------------
// The loop types (§17.3)
// ---------------------------------------------------------------------------

/// `UntrimLoopTypes` (§17.3).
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

/// The untrim definition (§17.3): face-based or loop-based.
#[derive(Clone, Debug, PartialEq, Eq)]
pub(crate) enum UntrimDefinition {
    /// Face-based: the faces as given and the loop type.
    Faces {
        faces: Vec<FaceId>,
        loop_type: UntrimLoopTypes,
    },
    /// Loop-based: the loop list; the loop type then reads `ManualLoops`.
    Loops { loops: Vec<LoopId> },
}

impl UntrimDefinition {
    fn is_empty(&self) -> bool {
        match self {
            Self::Faces { faces, .. } => faces.is_empty(),
            Self::Loops { loops } => loops.is_empty(),
        }
    }
}

/// The face checks the face factory and `setLoopsFromFaces` run: a face of a
/// solid body, or (with body geometry registered) a face of no body of the
/// component, is a bad argument.
fn check_faces(comp: &Component, faces: &[FaceId]) -> Result<(), FeatureError> {
    let registered = !comp.resolved_body_geometries().is_empty();
    for face in faces {
        match comp.face_owner(*face) {
            Some((_, body)) if crate::topology_query::is_solid(body.topology()) => {
                return Err(FeatureError::InvalidArgument("faces"));
            }
            None if registered => return Err(FeatureError::InvalidArgument("faces")),
            _ => {}
        }
    }
    Ok(())
}

/// The loop checks the loop factory and `setLoops` run: a loop of a solid
/// body, a loop of no body of the component (with body geometry registered),
/// or a loop with an edge not bounded by exactly one face is a bad argument.
fn check_loops(comp: &Component, loops: &[LoopId]) -> Result<(), FeatureError> {
    let registered = !comp.resolved_body_geometries().is_empty();
    for id in loops {
        match comp.loop_owner(*id) {
            Some((_, body)) => {
                let topo = body.topology();
                if crate::topology_query::is_solid(topo) {
                    return Err(FeatureError::InvalidArgument("loops"));
                }
                let free = topo.loop_coedges(*id).iter().all(|coedge| {
                    topo.coedge(*coedge)
                        .is_some_and(|c| crate::topology_query::is_free_edge(topo, c.edge))
                });
                if !free {
                    return Err(FeatureError::InvalidArgument("loops"));
                }
            }
            None if registered => return Err(FeatureError::InvalidArgument("loops")),
            None => {}
        }
    }
    Ok(())
}

// ---------------------------------------------------------------------------
// UntrimFeatureInput (§17.3)
// ---------------------------------------------------------------------------

/// `UntrimFeatureInput` (§17.3): the definition and `extensionDistance` (null
/// by default).
#[derive(Clone, Debug)]
pub struct UntrimFeatureInput {
    /// The definition (§17.3): face-based or loop-based.
    definition: UntrimDefinition,
    /// `extensionDistance` (§17.3): null until set.
    extension_distance: Option<ValueInput>,
}

impl UntrimFeatureInput {
    /// `untrimLoopType()` (§17.3, read-only): used for faces; a loop-based
    /// input reports `ManualLoops`.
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
    /// face-based definition.
    ///
    /// # Errors
    /// Code 3 for a null list, a loop type outside 0..=3, a face of a solid
    /// body or a face outside the component.
    pub fn set_loops_from_faces(
        &mut self,
        comp: &Component,
        faces: Option<&[FaceId]>,
        loop_type: i32,
    ) -> Result<bool, FeatureError> {
        let Some(faces) = faces else {
            return Err(FeatureError::NullArgument("faces"));
        };
        let Some(loop_type) = UntrimLoopTypes::from_api_value(loop_type) else {
            return Err(FeatureError::EnumOutOfRange("untrimLoopType"));
        };
        check_faces(comp, faces)?;
        self.definition = UntrimDefinition::Faces {
            faces: faces.to_vec(),
            loop_type,
        };
        Ok(true)
    }

    /// `setLoops(loops) -> bool` (§17.3): discards any face-based definition
    /// and makes the input loop-based.
    ///
    /// # Errors
    /// Code 3 for a null list, a loop of a solid body, a loop outside the
    /// component or a loop edge not bounded by exactly one face.
    pub fn set_loops(
        &mut self,
        comp: &Component,
        loops: Option<&[LoopId]>,
    ) -> Result<bool, FeatureError> {
        let Some(loops) = loops else {
            return Err(FeatureError::NullArgument("loops"));
        };
        check_loops(comp, loops)?;
        self.definition = UntrimDefinition::Loops {
            loops: loops.to_vec(),
        };
        Ok(true)
    }

    /// `extensionDistance` (get, §17.3): null until set.
    #[must_use]
    pub const fn extension_distance(&self) -> Option<&ValueInput> {
        self.extension_distance.as_ref()
    }

    /// `extensionDistance` (set, §17.3).
    ///
    /// # Errors
    /// Code 3 for a null value.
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
}

// ---------------------------------------------------------------------------
// UntrimState (the §6.3 state pattern)
// ---------------------------------------------------------------------------

/// The stored state of a parametric untrim feature (M-Z §17.3). Direct
/// features carry no state (§6.3).
#[derive(Clone, Debug)]
pub struct UntrimState {
    /// The definition (§17.3).
    definition: UntrimDefinition,
    /// The `Extension Distance` parameter.
    extension_distance: ParamId,
}

impl UntrimState {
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

    /// The `Extension Distance` parameter.
    #[must_use]
    pub const fn extension_distance(&self) -> ParamId {
        self.extension_distance
    }
}

// ---------------------------------------------------------------------------
// UntrimFeature (§17.3)
// ---------------------------------------------------------------------------

/// `UntrimFeature` (§17.3): the feature-side handle.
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

    /// `untrimLoopType()` (§17.3, read-only); null for a direct feature.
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

    /// `extensionDistance()` (§17.3): the feature's `Extension Distance`
    /// parameter.
    ///
    /// # Errors
    /// Code 2 for a direct feature, which has none.
    pub fn extension_distance(&self) -> Result<ParamId, FeatureError> {
        self.state()
            .map(UntrimState::extension_distance)
            .ok_or(FeatureError::InternalValidation(
                "the untrim feature has no extension distance parameter",
            ))
    }

    /// `redefineLoopsFromFaces(faces, type) -> bool` (§17.3) [RB]: replaces
    /// the definition with the face-based form.
    ///
    /// # Errors
    /// Code 3 when the feature is not rolled back to or is suppressed.
    pub fn redefine_loops_from_faces(
        comp: &mut Component,
        feature: FeatureId,
        faces: &[FaceId],
        loop_type: UntrimLoopTypes,
    ) -> Result<bool, FeatureError> {
        comp.rollback_state(feature).check()?;
        if let Some(state) = comp.untrim_state_mut(feature) {
            state.definition = UntrimDefinition::Faces {
                faces: faces.to_vec(),
                loop_type,
            };
        }
        recompute(comp, feature);
        Ok(true)
    }

    /// `redefineLoops(loops) -> bool` (§17.3) [RB]: makes the feature
    /// loop-based.
    ///
    /// # Errors
    /// Code 3 when the feature is not rolled back to or is suppressed.
    pub fn redefine_loops(
        comp: &mut Component,
        feature: FeatureId,
        loops: &[LoopId],
    ) -> Result<bool, FeatureError> {
        comp.rollback_state(feature).check()?;
        if let Some(state) = comp.untrim_state_mut(feature) {
            state.definition = UntrimDefinition::Loops {
                loops: loops.to_vec(),
            };
        }
        recompute(comp, feature);
        Ok(true)
    }
}

// ---------------------------------------------------------------------------
// UntrimFeatures (§17.3)
// ---------------------------------------------------------------------------

/// `UntrimFeatures` (§17.3): the typed collection of untrim features.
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

    /// `item(index)`: index out of range → code 3 (§1.2).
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

    /// §17.3 `createInputFromFaces(faces, untrimLoopType, extensionDistance =
    /// null)`: the input with the face-based definition.
    ///
    /// # Errors
    /// Code 3 for the manual loop type, a face of a solid body or a face
    /// outside the component.
    pub fn create_input_from_faces(
        comp: &Component,
        faces: Vec<FaceId>,
        untrim_loop_type: UntrimLoopTypes,
        extension_distance: Option<ValueInput>,
    ) -> Result<UntrimFeatureInput, FeatureError> {
        Self::create_input_from_faces_raw(
            comp,
            Some(faces),
            untrim_loop_type.api_value(),
            extension_distance,
        )
    }

    /// §17.3 `createInputFromFaces` from the raw API.
    ///
    /// # Errors
    /// Code 3 for a null list, a loop type of 3 or more, a face of a solid
    /// body or a face outside the component.
    pub fn create_input_from_faces_raw(
        comp: &Component,
        faces: Option<Vec<FaceId>>,
        untrim_loop_type: i32,
        extension_distance: Option<ValueInput>,
    ) -> Result<UntrimFeatureInput, FeatureError> {
        let result = (|| {
            let Some(faces) = faces else {
                return Err(FeatureError::NullArgument("faces"));
            };
            let loop_type = match UntrimLoopTypes::from_api_value(untrim_loop_type) {
                Some(UntrimLoopTypes::ManualLoops) | None => {
                    return Err(FeatureError::EnumOutOfRange("untrimLoopType"));
                }
                Some(loop_type) => loop_type,
            };
            check_faces(comp, &faces)?;
            Ok(UntrimFeatureInput {
                definition: UntrimDefinition::Faces { faces, loop_type },
                extension_distance,
            })
        })();
        if let Err(err) = &result {
            record_feature_error(err);
        }
        result
    }

    /// §17.3 `createInputFromLoops(loops, extensionDistance = null)`: the
    /// input with the loop-based definition.
    ///
    /// # Errors
    /// Code 3 for a loop of a solid body, a loop outside the component or a
    /// loop edge not bounded by exactly one face.
    pub fn create_input_from_loops(
        comp: &Component,
        loops: Vec<LoopId>,
        extension_distance: Option<ValueInput>,
    ) -> Result<UntrimFeatureInput, FeatureError> {
        Self::create_input_from_loops_raw(comp, Some(loops), extension_distance)
    }

    /// §17.3 `createInputFromLoops` from the raw API.
    ///
    /// # Errors
    /// Code 3 for a null list and the loop checks of
    /// [`Self::create_input_from_loops`].
    pub fn create_input_from_loops_raw(
        comp: &Component,
        loops: Option<Vec<LoopId>>,
        extension_distance: Option<ValueInput>,
    ) -> Result<UntrimFeatureInput, FeatureError> {
        let result = (|| {
            let Some(loops) = loops else {
                return Err(FeatureError::NullArgument("loops"));
            };
            check_loops(comp, &loops)?;
            Ok(UntrimFeatureInput {
                definition: UntrimDefinition::Loops { loops },
                extension_distance,
            })
        })();
        if let Err(err) = &result {
            record_feature_error(err);
        }
        result
    }

    /// §17.3 `add(input)`: creates the feature.
    ///
    /// # Errors
    /// See [`add_untrim`].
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
/// sink (§24) before they are returned.
///
/// # Errors
/// Code 2 when the face or loop list is empty: nothing is created.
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

/// The feature creation (§17.3): the target-base-feature check (the input
/// has no target, so it passes), then the empty-list check, the feature and,
/// on a parametric design, its state with the `Extension Distance`
/// parameter.
fn create_untrim(
    comp: &mut Component,
    input: &UntrimFeatureInput,
) -> Result<FeatureId, FeatureError> {
    if input.definition.is_empty() {
        return Err(FeatureError::InternalValidation(
            "the untrim created no feature",
        ));
    }
    let distance = match input.extension_distance.as_ref() {
        Some(value) => crate::path_pattern::evaluate_distance(comp, value)?,
        None => 0.,
    };
    let inputs = crate::body_ops::InputSnapshot::capture_all(comp);
    let planned = plan(&inputs, &input.definition, distance)?;
    let parametric = comp.is_parametric_component();
    let id = comp.add_feature(FeatureClass::Untrim);
    if parametric {
        let param = comp.allocate_param_with_units(EXTENSION_DISTANCE_ROLE, "cm");
        let value = input
            .extension_distance
            .clone()
            .unwrap_or(ValueInput::Real(0.0));
        comp.write_value(param, &value);
        if let Some(f) = comp.feature_mut(id) {
            f.param_ids.push(param);
        }
        comp.set_untrim_state(
            id,
            UntrimState {
                definition: input.definition.clone(),
                extension_distance: param,
            },
        );
        comp.set_feature_inputs(id, inputs);
    }
    crate::body_ops::apply_planned(comp, id, planned)?;
    Ok(id)
}

fn plan(
    inputs: &crate::body_ops::InputSnapshot,
    definition: &UntrimDefinition,
    distance: f64,
) -> Result<Option<crate::body_ops::BodyOutcome>, FeatureError> {
    use cw_topology::loops::{LoopType, loop_type};
    let mut outcome = crate::body_ops::BodyOutcome::default();
    for (id, body) in inputs.bodies() {
        let topology = body.topology();
        let selected: Vec<_> = match definition {
            UntrimDefinition::Faces {
                faces,
                loop_type: kind,
            } => faces
                .iter()
                .filter(|f| crate::surface_ops::owner_of(inputs, **f) == Some(*id))
                .filter_map(|f| body.face(*f))
                .flat_map(|face| face.loops.iter().copied())
                .filter(|l| match kind {
                    UntrimLoopTypes::AllLoops => true,
                    UntrimLoopTypes::InternalLoops => loop_type(topology, *l) == LoopType::Hole,
                    UntrimLoopTypes::ExternalLoops => loop_type(topology, *l).is_outer(),
                    UntrimLoopTypes::ManualLoops => false,
                })
                .collect(),
            UntrimDefinition::Loops { loops } => loops
                .iter()
                .copied()
                .filter(|l| body.loop_(*l).is_some())
                .collect(),
        };
        if selected.is_empty() {
            continue;
        }
        let mut holes = Vec::new();
        let mut edges = Vec::new();
        for l in selected {
            if loop_type(topology, l) == LoopType::Hole {
                holes.push(l);
            } else if distance != 0. {
                for edge in topology.loop_edges(l) {
                    if crate::topology_query::is_free_edge(topology, edge) && !edges.contains(&edge)
                    {
                        edges.push(edge);
                    }
                }
            }
        }
        let sheet = if edges.is_empty() {
            body.clone()
        } else {
            crate::extend_compute::natural(body, &edges, distance, "Untrim")?
        };
        outcome
            .bodies
            .push((Some(*id), sheet.fill_free_loops(&holes)));
    }
    Ok((!outcome.bodies.is_empty()).then_some(outcome))
}

pub(crate) fn recompute(comp: &mut Component, id: FeatureId) {
    crate::body_ops::recompute_with(comp, id, |comp, inputs| {
        let Some(state) = comp.untrim_state(id) else {
            return Ok(None);
        };
        let distance = comp
            .params()
            .value(state.extension_distance, comp.document_units())?;
        plan(inputs, &state.definition, distance)
    });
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

    fn faces_input(comp: &Component, faces: Vec<FaceId>) -> UntrimFeatureInput {
        UntrimFeatures::create_input_from_faces(comp, faces, UntrimLoopTypes::AllLoops, None)
            .unwrap()
    }

    /// §17.3: the faces factory stores the face-based definition; the loop
    /// type reads back the type received, `loopsToUntrim` is null.
    #[test]
    fn faces_factory_stores_face_definition() {
        let comp = Component::new();
        let input = UntrimFeatures::create_input_from_faces(
            &comp,
            vec![face(1), face(2)],
            UntrimLoopTypes::ExternalLoops,
            None,
        )
        .unwrap();
        assert_eq!(input.faces_to_untrim(), Some(&[face(1), face(2)][..]));
        assert_eq!(input.loops_to_untrim(), None);
        assert_eq!(input.untrim_loop_type(), UntrimLoopTypes::ExternalLoops);
        assert_eq!(input.extension_distance(), None);
    }

    /// §17.3: the loops factory stores the loop-based definition; the loop
    /// type reads `ManualLoops` and `facesToUntrim` is null.
    #[test]
    fn loops_factory_reports_manual() {
        let comp = Component::new();
        let input = UntrimFeatures::create_input_from_loops(&comp, vec![loop_id(1)], None).unwrap();
        assert_eq!(input.faces_to_untrim(), None);
        assert_eq!(input.loops_to_untrim(), Some(&[loop_id(1)][..]));
        assert_eq!(input.untrim_loop_type(), UntrimLoopTypes::ManualLoops);
    }

    /// The raw factories fail a null list, a loop type of 4 or more and the
    /// manual type (faces factory only) with code 3.
    #[test]
    fn raw_factories_null_and_range() {
        let comp = Component::new();
        for err in [
            UntrimFeatures::create_input_from_faces_raw(&comp, None, 0, None).unwrap_err(),
            UntrimFeatures::create_input_from_loops_raw(&comp, None, None).unwrap_err(),
            UntrimFeatures::create_input_from_faces_raw(&comp, Some(vec![face(1)]), 4, None)
                .unwrap_err(),
            UntrimFeatures::create_input_from_faces_raw(&comp, Some(vec![face(1)]), 3, None)
                .unwrap_err(),
        ] {
            assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        }
        let input =
            UntrimFeatures::create_input_from_faces_raw(&comp, Some(vec![face(1)]), 2, None)
                .unwrap();
        assert_eq!(input.untrim_loop_type(), UntrimLoopTypes::InternalLoops);
    }

    /// `setLoopsFromFaces` redefines the face-based definition (the manual
    /// type is accepted here); `setLoops` makes the input loop-based; null
    /// lists are refused.
    #[test]
    fn redefine_members_switch_definitions() {
        let comp = Component::new();
        let mut input = faces_input(&comp, vec![face(1)]);
        assert_eq!(
            input.set_loops_from_faces(&comp, Some(&[face(2), face(3)]), 2),
            Ok(true)
        );
        assert_eq!(input.faces_to_untrim(), Some(&[face(2), face(3)][..]));
        assert_eq!(input.untrim_loop_type(), UntrimLoopTypes::InternalLoops);
        assert!(input.set_loops_from_faces(&comp, None, 0).is_err());
        assert!(
            input
                .set_loops_from_faces(&comp, Some(&[face(2)]), 4)
                .is_err()
        );
        assert_eq!(input.set_loops(&comp, Some(&[loop_id(5)])), Ok(true));
        assert_eq!(input.faces_to_untrim(), None);
        assert_eq!(input.loops_to_untrim(), Some(&[loop_id(5)][..]));
        assert_eq!(input.untrim_loop_type(), UntrimLoopTypes::ManualLoops);
        assert!(input.set_loops(&comp, None).is_err());
    }

    /// §17.3/§24.7: `extensionDistance` is RW on the input — null is the
    /// factory default, the setter rejects null with code 3.
    #[test]
    fn extension_distance_rw() {
        let comp = Component::new();
        let mut input = faces_input(&comp, vec![face(1)]);
        assert_eq!(input.extension_distance(), None);
        let err = input.set_extension_distance(None).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        input
            .set_extension_distance(Some(ValueInput::Real(0.5)))
            .unwrap();
        assert_eq!(input.extension_distance(), Some(&ValueInput::Real(0.5)));
    }

    /// `add` creates the feature with its `Extension Distance` parameter.
    #[test]
    fn add_creates_the_feature() {
        let mut comp = Component::new();
        let input = UntrimFeatures::create_input_from_faces(
            &comp,
            vec![face(1)],
            UntrimLoopTypes::AllLoops,
            Some(ValueInput::Real(0.25)),
        )
        .unwrap();
        let id = UntrimFeatures::add(&mut comp, &input).unwrap();
        let features = UntrimFeatures::new(&comp);
        assert_eq!(features.count(), 1);
        let feature = features.item(0).unwrap();
        assert_eq!(feature.id(), id);
        assert_eq!(feature.untrim_loop_type(), Some(UntrimLoopTypes::AllLoops));
        assert_eq!(feature.faces_to_untrim(), Some(&[face(1)][..]));
        assert_eq!(feature.loops_to_untrim(), None);
        let param = comp.param(feature.extension_distance().unwrap()).unwrap();
        assert_eq!(param.role(), EXTENSION_DISTANCE_ROLE);
        assert!((param.value(comp.document_units()).unwrap() - 0.25).abs() < 1e-12);
        assert_eq!(comp.feature(id).unwrap().name(), "SurfaceUntrim1");
        assert!(features.item_by_name("SurfaceUntrim1").is_some());
        assert!(features.item_by_name("SurfaceUntrim2").is_none());
    }

    /// §17.3/§21.1d: `redefineLoopsFromFaces` is gated — without the
    /// roll-back it fails code 3; rolled back it replaces the definition
    /// and returns true.
    #[test]
    fn redefine_loops_from_faces_is_gated() {
        let mut comp = Component::new();
        let input = faces_input(&comp, vec![face(1)]);
        let id = add_untrim(&mut comp, &input).unwrap();
        let err = UntrimFeature::redefine_loops_from_faces(
            &mut comp,
            id,
            &[face(2)],
            UntrimLoopTypes::ExternalLoops,
        )
        .unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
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
        let input = faces_input(&comp, vec![face(1)]);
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

    /// §6.3: a direct feature carries no state and no extension distance
    /// parameter (code 2).
    #[test]
    fn direct_feature_carries_no_state() {
        let mut comp = Component::new_direct();
        let input = faces_input(&comp, vec![face(1)]);
        let id = add_untrim(&mut comp, &input).unwrap();
        assert!(comp.untrim_state(id).is_none());
        assert_eq!(UntrimFeatures::new(&comp).count(), 1);
        let feature = UntrimFeatures::new(&comp).item(0).unwrap();
        assert_eq!(feature.untrim_loop_type(), None);
        assert_eq!(feature.faces_to_untrim(), None);
        assert_eq!(feature.loops_to_untrim(), None);
        let err = feature.extension_distance().unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::InternalValidationError);
    }

    /// §6.3/§1.2: `delete_me` clears the state slot.
    #[test]
    fn delete_me_clears_the_state() {
        let mut comp = Component::new();
        let input = faces_input(&comp, vec![face(1)]);
        let id = add_untrim(&mut comp, &input).unwrap();
        assert!(comp.untrim_state(id).is_some());
        assert!(comp.delete_me(id).unwrap());
        assert!(comp.untrim_state(id).is_none());
        assert_eq!(UntrimFeatures::new(&comp).count(), 0);
    }

    /// An empty face list creates nothing and fails with code 2.
    #[test]
    fn add_empty_faces_fails() {
        let mut comp = Component::new();
        let input = faces_input(&comp, vec![]);
        let err = add_untrim(&mut comp, &input).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::InternalValidationError);
        assert_eq!(UntrimFeatures::new(&comp).count(), 0);
    }
}
