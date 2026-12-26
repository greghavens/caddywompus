// Copyright 2026 OpenCADD
// SPDX-License-Identifier: Apache-2.0
//
// Split features (M-Z §10) — the model layer of the API surface: the SplitBody
// input factory and members (§10.2), the SplitFace input factory and members
// (§10.3), the committed state a feature stores and the feature readback
// surface (the §10 member tables).
//
// The behaviour modelled:
//
// - §10.2 (SplitBody collection): `item`, `count`, `createInput(splitBodies,
//   splittingTool, isSplittingToolExtended)`, `add`, `itemByName`.
//   `splitBodies` is one BRepBody or an ObjectCollection of bodies (solid and
//   open bodies are both allowed). `splittingTool` is exactly one entity at
//   the API level; the input setter and `createInput` only
//   null-check (code 3) and accept any other object — type acceptance is
//   decided in one place, the creation helper, which `add`
//   and `SplitBodyFeature.setSplittingTool` (after the rollTo gate, null
//   tool code 3) both call.
// - §10.2/§10.3 (the shared classifier): the helper passes the tool through
//   the splitting-tool classifier, built with an "allow several tools"
//   flag — false for SplitBody, true for SplitFace. With the flag false an
//   ObjectCollection tool fails with code 3; with it true each item is
//   classified in turn. Each single entity goes through the per-entity
//   classifier, which tests, in order: ConstructionPlane, BRepBody (solid
//   or open), SketchCurve of any kind, BRepFace; any other object —
//   including Profile and ConstructionAxis — fails with code 3 ("the
//   splitting tool cannot be used"). So the entry points share one
//   acceptance rule: the header's "Profile" in createInput is accepted by
//   the input layer and rejected at `add`, and the "sketch curve" of
//   setSplittingTool is right.
// - §10.3 (SplitFace): `createInput(facesToSplit, splittingTool,
//   isSplittingToolExtended)` starts in surface-intersection mode; only the
//   `set*SplitType` methods change the mode. `splitType` is read-only on both
//   the input and the feature (SplitFaceSplitTypes: surfaceIntersection=0,
//   alongVector=1, closestPoint=2). The input's
//   `setAlongVectorSplitType(directionEntity)` accepts a
//   BRepFace, a BRepEdge, a SketchLine, a ConstructionAxis (the header's
//   "ConstructionLine") and also a ConstructionPlane (which the header does
//   not mention); any other type, and null, fail with code 3. The setter
//   does not check the geometry; `add` does (see 6 below).
//   Setting it switches the input's split type to 1. The feature-side
//   `directionEntity` is null unless the type is alongVector.
//   `SplitFaceFeature.setSplittingTool` is HIDDEN, not
//   officially supported: it takes one entity or an ObjectCollection and is
//   equivalent to setAsSurfaceIntersectionSplitType.
// - §21.1d (gating): the SplitBodyFeature members that run the rollTo gate
//   are `setSplittingTool` and `splitBodies`; the
//   SplitFaceFeature members are `facesToSplit`,
//   `setAsAlongVectorSplitType`, `setAsClosestPointSplitType`,
//   `setAsSurfaceIntersectionSplitType` and
//   `setSplittingTool`. §10.2/§10.3 additionally attach "needs
//   rollTo" to the `splittingTool` getters, which the §21.1d list does not
//   carry — both getters fail with code 3 outside the roll-back. The other readers
//   (`isSplittingToolExtended`, `splitType`, `directionEntity`) carry no gate
//   mark and read through as plain Option values.
// - the shared target-base-feature check runs at `add`: the target must be a
//   base feature (code 3), still exist (code 2) and be in edit mode (code 3).
//
// Settled behavioural facts the model implements (all cited above):
//
// 1. Neither split class creates ModelParameters (no ValueInput members in
//    either input or feature), so `add` allocates no parameter roles.
// 2. The classifier's five request lists (work planes, bodies, sketch curves,
//    faces, paths) are compute-layer business; at the model layer the
//    classifier decides acceptance only.
// 3. An empty tool collection under the allow-several flag classifies zero
//    items, so every request list is empty and `add` fails with code 3.
// 4. The feature-side tool setters run the shared classifier too (the entry
//    points share one acceptance rule), with the class's own flag: SplitBody
//    false, SplitFace true.
// 5. A split body takes the name key "FeatureSplit", shown as "Split"; a
//    split face "FeatureSplitFace", shown as "SplitFace"; each counts on its
//    own.
// 6. The along-vector direction is checked at `add` (and by the feature's
//    along-vector setter) wherever its geometry is registered: an edge or
//    sketch line must be straight and a face planar (code 3 otherwise).
// 7. The `-> bool` feature setters return Result (the gate fails with code
//    3).

use crate::component::Component;
use crate::error::{FeatureError, record_feature_error};
use crate::extent::PlaneId;
use crate::extrude::ProfileId;
use crate::feature::{Feature, FeatureClass, FeatureId};
use crate::loft::SketchCurveId;
use crate::sweep::ConstructionAxisId;
use cw_topology::{BodyId, EdgeId, FaceId};

// ---------------------------------------------------------------------------
// The split types (§10.3)
// ---------------------------------------------------------------------------

/// The split-face split types (§10.3, §2 enum table): how the tool cuts the
/// faces.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash, PartialOrd, Ord)]
#[repr(i32)]
pub enum SplitFaceSplitTypes {
    /// Faces are cut where they intersect the tool. A curve tool is first
    /// extruded into a surface; a surface tool can be extended so it fully
    /// crosses the faces (`isSplittingToolExtended`).
    #[default]
    SurfaceIntersectionSplitType = 0,
    /// The tool curves are projected along a direction entity. A face tool
    /// contributes its edges.
    AlongVectorSplitType = 1,
    /// The tool curves are projected onto the surface by closest point. A
    /// face tool contributes its edges.
    ClosestPointSplitType = 2,
}

impl SplitFaceSplitTypes {
    /// The numeric value the API reports.
    #[must_use]
    pub const fn api_value(self) -> i32 {
        self as i32
    }

    /// Builds the enum from the raw API integer; out of range (0..=2) gives
    /// `None` (§24.7's range check).
    #[must_use]
    pub const fn from_api_value(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::SurfaceIntersectionSplitType),
            1 => Some(Self::AlongVectorSplitType),
            2 => Some(Self::ClosestPointSplitType),
            _ => None,
        }
    }
}

// ---------------------------------------------------------------------------
// The splitting tool (§10.2/§10.3)
// ---------------------------------------------------------------------------

/// A splitting-tool entity (§10.2/§10.3): the four classes the shared
/// per-entity classifier accepts — ConstructionPlane, BRepBody
/// (solid or open), SketchCurve of any kind, BRepFace — plus Profile and
/// ConstructionAxis, which the input layer accepts (null check only) and the
/// classifier then rejects with code 3.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum SplitTool {
    /// A work plane (the classifier's first test).
    ConstructionPlane(PlaneId),
    /// A solid or open body (the classifier's second test).
    BRepBody(BodyId),
    /// A sketch curve of any kind; the curve's sketch and component are
    /// resolved and connected curves gathered (the classifier's third test).
    SketchCurve(SketchCurveId),
    /// A face (the classifier's fourth test).
    BRepFace(FaceId),
    /// A profile: accepted by `createInput` and the input setter (null check
    /// only), rejected at `add` — the header's "Profile" is not supported by
    /// the code path (§10.2).
    Profile(ProfileId),
    /// A construction axis: rejected by the classifier (§10.2).
    ConstructionAxis(ConstructionAxisId),
}

impl SplitTool {
    /// Whether the shared per-entity classifier accepts this entity: the
    /// classifier tests ConstructionPlane, BRepBody, SketchCurve and BRepFace
    /// (in that order); any other object fails with code 3 ("the splitting
    /// tool cannot be used").
    #[must_use]
    pub const fn accepted_by_classifier(&self) -> bool {
        matches!(
            self,
            Self::ConstructionPlane(_)
                | Self::BRepBody(_)
                | Self::SketchCurve(_)
                | Self::BRepFace(_)
        )
    }
}

/// The splitting tool of a split input (§10.2/§10.3): a single entity or an
/// ObjectCollection. The shared classifier is built with an "allow several
/// tools" flag: SplitBody sets it false (an ObjectCollection
/// tool fails with code 3) and SplitFace sets it true (each item is
/// classified in turn).
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum SplitToolSource {
    /// A single entity.
    Entity(SplitTool),
    /// An ObjectCollection of entities.
    Collection(Vec<SplitTool>),
}

impl SplitToolSource {
    /// The collection items, when this is an ObjectCollection tool (the single
    /// entity form gives `None`).
    #[must_use]
    pub fn as_collection(&self) -> Option<&[SplitTool]> {
        match self {
            Self::Entity(_) => None,
            Self::Collection(items) => Some(items),
        }
    }

    /// The BRep bodies among the tool entities (§3.5: the removed-body check
    /// reads them).
    pub(crate) fn bodies(&self) -> Vec<BodyId> {
        let items: &[SplitTool] = match self {
            Self::Entity(tool) => std::slice::from_ref(tool),
            Self::Collection(items) => items,
        };
        items
            .iter()
            .filter_map(|tool| match tool {
                SplitTool::BRepBody(body) => Some(*body),
                _ => None,
            })
            .collect()
    }
}

/// The direction entity `setAlongVectorSplitType` accepts (§10.3):
/// a BRepFace, a BRepEdge, a SketchLine, a ConstructionAxis
/// (the header's "ConstructionLine") or a ConstructionPlane (which the header
/// does not mention). Null and any other type fail with code 3; the setter
/// does not check that an edge is straight or a face flat — `add` does, where
/// the geometry is registered.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum SplitFaceDirection {
    /// A face; its normal gives the direction.
    BRepFace(FaceId),
    /// A straight edge.
    BRepEdge(EdgeId),
    /// A sketch line.
    SketchLine(SketchCurveId),
    /// A construction axis.
    ConstructionAxis(ConstructionAxisId),
    /// A construction plane.
    ConstructionPlane(PlaneId),
}

/// The shared splitting-tool classifier (§10.2, with the
/// per-entity classifier): entities are sorted into request lists (work
/// planes, bodies, sketch curves, faces, paths) and any object the classifier
/// cannot use fails with code 3. `allow_several` is the "allow several tools"
/// flag: false for SplitBody (an ObjectCollection tool fails with code 3),
/// true for SplitFace (each item is classified in turn).
pub(crate) fn classify_split_tool(
    source: &SplitToolSource,
    allow_several: bool,
) -> Result<(), FeatureError> {
    match source {
        SplitToolSource::Entity(tool) => classify_entity(tool),
        SplitToolSource::Collection(items) => {
            if !allow_several {
                return Err(FeatureError::InvalidArgument(
                    "the splitting tool cannot be used",
                ));
            }
            // Zero items leave every request list empty: code 3.
            if items.is_empty() {
                return Err(FeatureError::InvalidArgument(
                    "the splitting tool cannot be used",
                ));
            }
            for tool in items {
                classify_entity(tool)?;
            }
            Ok(())
        }
    }
}

/// One entity through the per-entity classifier: the four accepted classes
/// pass; Profile, ConstructionAxis and any other object fail with code 3.
fn classify_entity(tool: &SplitTool) -> Result<(), FeatureError> {
    if tool.accepted_by_classifier() {
        Ok(())
    } else {
        Err(FeatureError::InvalidArgument(
            "the splitting tool cannot be used",
        ))
    }
}

// ---------------------------------------------------------------------------
// The SplitBody input (§10.2)
// ---------------------------------------------------------------------------

/// The SplitBody feature input (§10.2): the factory is
/// [`SplitBodyFeatures::create_input`]; [`add_split_body`] commits it.
///
/// Defaults: splitBodies empty; splittingTool null (the input setter and
/// `createInput` only null-check it — type acceptance is decided by the
/// classifier at `add`); isSplittingToolExtended false; targetBaseFeature
/// null.
#[derive(Clone, Debug, Default)]
pub struct SplitBodyFeatureInput {
    pub(crate) split_bodies: Vec<BodyId>,
    pub(crate) splitting_tool: Option<SplitToolSource>,
    pub(crate) is_splitting_tool_extended: bool,
    pub(crate) target_base_feature: Option<FeatureId>,
}

impl SplitBodyFeatureInput {
    /// A fresh input (the defaults above).
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// `splitBodies` (§10.2): one BRepBody or an ObjectCollection of bodies;
    /// solid and open bodies are both allowed.
    #[must_use]
    pub fn split_bodies(&self) -> &[BodyId] {
        &self.split_bodies
    }

    /// Sets the split bodies.
    pub fn set_split_bodies(&mut self, bodies: Vec<BodyId>) {
        self.split_bodies = bodies;
    }

    /// `splittingTool` (§10.2): null until set; the setter and `createInput`
    /// only null-check, so any other object is stored here and its type is
    /// decided by the classifier at `add`.
    #[must_use]
    pub const fn splitting_tool(&self) -> Option<&SplitToolSource> {
        self.splitting_tool.as_ref()
    }

    /// Sets the splitting tool (the null check lives in [`create_input_raw`]
    /// and at `add`; the typed setter stores the source as-is).
    pub fn set_splitting_tool(&mut self, tool: SplitToolSource) {
        self.splitting_tool = Some(tool);
    }

    /// `isSplittingToolExtended` (§10.2): false default.
    #[must_use]
    pub const fn is_splitting_tool_extended(&self) -> bool {
        self.is_splitting_tool_extended
    }

    /// Sets the extended flag.
    pub const fn set_is_splitting_tool_extended(&mut self, extended: bool) {
        self.is_splitting_tool_extended = extended;
    }

    /// `targetBaseFeature` (§10.2): null default.
    #[must_use]
    pub const fn target_base_feature(&self) -> Option<FeatureId> {
        self.target_base_feature
    }

    /// Sets the target base feature.
    pub const fn set_target_base_feature(&mut self, feature: Option<FeatureId>) {
        self.target_base_feature = feature;
    }
}

// ---------------------------------------------------------------------------
// The SplitBody state (§10.2)
// ---------------------------------------------------------------------------

/// The committed state a parametric SplitBodyFeature stores (§10.2): the
/// split bodies, the stored tool and the extended flag. No ModelParameters
/// (neither the input nor the feature carries any ValueInput member).
#[derive(Clone, Debug)]
pub struct SplitBodyState {
    split_bodies: Vec<BodyId>,
    splitting_tool: SplitToolSource,
    is_splitting_tool_extended: bool,
    /// The split bodies and tool bodies at the feature's timeline position.
    inputs: crate::body_ops::InputSnapshot,
}

impl SplitBodyState {
    /// The state captured from the input at add; the tool is the validated
    /// source `add` classified.
    pub(crate) fn new(input: &SplitBodyFeatureInput, tool: &SplitToolSource) -> Self {
        Self {
            split_bodies: input.split_bodies.clone(),
            splitting_tool: tool.clone(),
            is_splitting_tool_extended: input.is_splitting_tool_extended,
            inputs: crate::body_ops::InputSnapshot::default(),
        }
    }

    /// `splitBodies()`: the stored collection.
    #[must_use]
    pub fn split_bodies(&self) -> &[BodyId] {
        &self.split_bodies
    }

    /// `splitBodies(value)`: the typed setter (the gated feature setter runs
    /// the gate first).
    pub fn set_split_bodies(&mut self, bodies: Vec<BodyId>) {
        self.split_bodies = bodies;
    }

    /// `splittingTool()`: the stored tool.
    #[must_use]
    pub const fn splitting_tool(&self) -> &SplitToolSource {
        &self.splitting_tool
    }

    /// The state-level tool store (the gated feature setter classifies first).
    pub(crate) fn set_splitting_tool(&mut self, tool: SplitToolSource) {
        self.splitting_tool = tool;
    }

    /// `isSplittingToolExtended()`: the stored flag.
    #[must_use]
    pub const fn is_splitting_tool_extended(&self) -> bool {
        self.is_splitting_tool_extended
    }

    /// The state-level extended-flag store (the gated feature setter runs the
    /// gate first).
    pub(crate) fn set_is_splitting_tool_extended(&mut self, extended: bool) {
        self.is_splitting_tool_extended = extended;
    }
}

// ---------------------------------------------------------------------------
// The SplitBody feature (§10.2)
// ---------------------------------------------------------------------------

/// The `SplitBodyFeature` readback surface (§10.2). Null readbacks (no stored
/// state) mark a non-parametric feature: a direct feature has no timeline
/// object.
#[derive(Clone, Copy, Debug)]
pub struct SplitBodyFeature<'a> {
    comp: &'a Component,
    feature: FeatureId,
}

impl<'a> SplitBodyFeature<'a> {
    pub(crate) const fn new(comp: &'a Component, feature: FeatureId) -> Self {
        Self { comp, feature }
    }

    /// This feature's id.
    #[must_use]
    pub const fn id(&self) -> FeatureId {
        self.feature
    }

    /// The base [`Feature`] record, when the feature is live.
    #[must_use]
    pub fn feature(&self) -> Option<&'a Feature> {
        self.comp.feature(self.feature)
    }

    fn state(&self) -> Result<&'a SplitBodyState, FeatureError> {
        self.comp
            .split_body_state(self.feature)
            .ok_or(FeatureError::EmptySlot)
    }

    /// `splitBodies()` (§10.2): gated (§21.1d) — code 3 when the
    /// marker is not immediately before the feature.
    pub fn split_bodies(&self) -> Result<&'a [BodyId], FeatureError> {
        self.comp.rollback_state(self.feature).check()?;
        Ok(self.state()?.split_bodies())
    }

    /// `splittingTool()` (§10.2): gated — code 3 unless the marker is
    /// immediately before the feature.
    pub fn splitting_tool(&self) -> Result<&'a SplitToolSource, FeatureError> {
        self.comp.rollback_state(self.feature).check()?;
        Ok(self.state()?.splitting_tool())
    }

    /// `isSplittingToolExtended()` (§10.2): read-only, no gate mark. Null when
    /// non-parametric (no stored state).
    #[must_use]
    pub fn is_splitting_tool_extended(&self) -> Option<bool> {
        self.state()
            .ok()
            .map(SplitBodyState::is_splitting_tool_extended)
    }
}

impl<'a> SplitBodyFeature<'a> {
    /// `splitBodies(value)` (§10.2): gated (§21.1d).
    pub fn set_split_bodies(
        comp: &mut Component,
        feature: FeatureId,
        bodies: Vec<BodyId>,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        comp.check_body_inputs(&bodies)?;
        if let Some(state) = comp.split_body_state_mut(feature) {
            state.set_split_bodies(bodies);
        }
        mark_recompute(comp, feature);
        Ok(())
    }

    /// `setSplittingTool(tool, isExtended)` (§10.2): gated (§21.1d;
    /// after the rollTo gate, null tool code 3). The tool runs
    /// the shared classifier with the allow-several flag false: an
    /// ObjectCollection tool fails with code 3. The API returns bool; the
    /// model returns Result (the gate fails with code 3).
    pub fn set_splitting_tool(
        comp: &mut Component,
        feature: FeatureId,
        tool: Option<SplitToolSource>,
        is_extended: bool,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        let Some(tool) = tool else {
            return Err(FeatureError::NullArgument("splittingTool"));
        };
        classify_split_tool(&tool, false)?;
        // §3.5: a tool body an active Remove has removed is absent (code 3).
        comp.check_body_inputs(&tool.bodies())?;
        if let Some(state) = comp.split_body_state_mut(feature) {
            state.set_splitting_tool(tool);
            state.set_is_splitting_tool_extended(is_extended);
        }
        mark_recompute(comp, feature);
        Ok(())
    }
}

// ---------------------------------------------------------------------------
// The SplitBody collection (§10.2)
// ---------------------------------------------------------------------------

/// The `SplitBodyFeatures` collection view (§10.2): `item`, `count`,
/// `createInput`, `add`, `itemByName`.
#[derive(Clone, Copy, Debug)]
pub struct SplitBodyFeatures<'a> {
    comp: &'a Component,
}

impl<'a> SplitBodyFeatures<'a> {
    /// The collection view of a component.
    #[must_use]
    pub const fn new(comp: &'a Component) -> Self {
        Self { comp }
    }

    /// The SplitBody features in creation order (§10.2).
    fn live_ids(&self) -> Vec<FeatureId> {
        self.comp
            .iter_creation_order()
            .filter(|f| f.class() == FeatureClass::SplitBody)
            .map(Feature::id)
            .collect()
    }

    /// `item(index)`: index out of range → code 3 (§1.2).
    pub fn item(&self, index: usize) -> Result<SplitBodyFeature<'a>, FeatureError> {
        let Some(&id) = self.live_ids().get(index) else {
            return Err(FeatureError::BadIndex);
        };
        Ok(SplitBodyFeature::new(self.comp, id))
    }

    /// `count`: the live SplitBody features.
    #[must_use]
    pub fn count(&self) -> usize {
        self.live_ids().len()
    }

    /// `itemByName(name)`: the live SplitBody with the name, when there is one.
    #[must_use]
    pub fn item_by_name(&self, name: &str) -> Option<SplitBodyFeature<'a>> {
        let id = self
            .live_ids()
            .into_iter()
            .find(|id| self.comp.feature(*id).is_some_and(|f| f.name() == name))?;
        Some(SplitBodyFeature::new(self.comp, id))
    }

    /// §10.2 `createInput(splitBodies, splittingTool,
    /// isSplittingToolExtended)`: the input with the bodies, the tool and the
    /// extended flag stored.
    #[must_use]
    pub fn create_input(
        split_bodies: Vec<BodyId>,
        splitting_tool: SplitToolSource,
        is_splitting_tool_extended: bool,
    ) -> SplitBodyFeatureInput {
        let mut input = SplitBodyFeatureInput::new();
        input.split_bodies = split_bodies;
        input.splitting_tool = Some(splitting_tool);
        input.is_splitting_tool_extended = is_splitting_tool_extended;
        input
    }

    /// §10.2 `createInput` from the raw API: a null splitBodies or tool fails
    /// with code 3 (§24.7); any other object passes the null check and is
    /// stored for the classifier to decide at `add`.
    pub fn create_input_raw(
        split_bodies: Option<Vec<BodyId>>,
        splitting_tool: Option<SplitToolSource>,
        is_splitting_tool_extended: bool,
    ) -> Result<SplitBodyFeatureInput, FeatureError> {
        let Some(split_bodies) = split_bodies else {
            return Err(FeatureError::NullArgument("splitBodies"));
        };
        let Some(splitting_tool) = splitting_tool else {
            return Err(FeatureError::NullArgument("splittingTool"));
        };
        Ok(SplitBodyFeatures::create_input(
            split_bodies,
            splitting_tool,
            is_splitting_tool_extended,
        ))
    }

    /// §10.2 `add(input)`: commits the input (the official API takes the
    /// SplitBodyFeatureInput object).
    pub fn add(
        comp: &mut Component,
        input: &mut SplitBodyFeatureInput,
    ) -> Result<FeatureId, FeatureError> {
        add_split_body(comp, input)
    }
}

// ---------------------------------------------------------------------------
// The SplitBody creation routine (§10.2)
// ---------------------------------------------------------------------------

/// §10.2 `add(input)`: the failed calls are recorded into the last-error sink
/// (§24) before they are returned.
pub fn add_split_body(
    comp: &mut Component,
    input: &mut SplitBodyFeatureInput,
) -> Result<FeatureId, FeatureError> {
    match create_split_body(comp, input) {
        Ok(id) => Ok(id),
        Err(err) => {
            record_feature_error(&err);
            Err(err)
        }
    }
}

/// The creation checks and the feature creation (§10.2): the target
/// check ([`Component::check_target_base_feature`]), the null-tool
/// check, the shared classifier with the allow-several flag false, then the
/// state on parametric designs only. Neither class creates ModelParameters.
fn create_split_body(
    comp: &mut Component,
    input: &mut SplitBodyFeatureInput,
) -> Result<FeatureId, FeatureError> {
    // The target base feature: a base feature in edit mode.
    if let Some(target) = input.target_base_feature {
        comp.check_target_base_feature(target)?;
    }

    // The tool: the input setter and createInput only null-check, so a null
    // tool reaches here and fails with code 3; the classifier then decides
    // type acceptance (allow-several false for SplitBody).
    let Some(tool) = input.splitting_tool.clone() else {
        return Err(FeatureError::NullArgument("splittingTool"));
    };
    classify_split_tool(&tool, false)?;
    // §3.5: a split body or tool body an active Remove has removed is absent
    // (code 3).
    comp.check_body_inputs(tool.bodies().iter().chain(&input.split_bodies))?;

    // The split runs as part of the creation: a tool that does not split
    // the bodies fails the add (code 3) and leaves no feature.
    let mut snapshot_bodies = input.split_bodies.clone();
    snapshot_bodies.extend(tool.bodies());
    let inputs = crate::body_ops::InputSnapshot::capture(comp, &snapshot_bodies);
    let outcome = crate::split_compute::plan_split_body(
        comp,
        &inputs,
        &input.split_bodies,
        &tool,
        input.is_splitting_tool_extended,
    )?;

    let id = comp.add_feature_with_roles(FeatureClass::SplitBody, &[]);

    // The state is stored on parametric designs only (the §7.3/§12.1 state
    // pattern): a direct feature has no timeline object, so its readbacks
    // return null.
    if comp.is_parametric_component() {
        let mut state = SplitBodyState::new(input, &tool);
        state.inputs = inputs;
        comp.set_split_body_state(id, state);
    }
    if let Some(outcome) = outcome {
        crate::body_ops::apply_outcome(
            comp,
            id,
            outcome,
            crate::feature::FeatureHealthState::HealthyFeatureHealthState,
            String::new(),
        )?;
    }

    Ok(id)
}

// ---------------------------------------------------------------------------
// The SplitFace input (§10.3)
// ---------------------------------------------------------------------------

/// The SplitFace feature input (§10.3): the factory is
/// [`SplitFaceFeatures::create_input`]; [`add_split_face`] commits it.
///
/// Defaults: facesToSplit empty; splittingTool null; isSplittingToolExtended
/// false; targetBaseFeature null; splitType surfaceIntersection (createInput
/// starts in surface-intersection mode; only the `set*SplitType` methods
/// change the mode); directionEntity null.
#[derive(Clone, Debug)]
pub struct SplitFaceFeatureInput {
    pub(crate) faces_to_split: Vec<FaceId>,
    pub(crate) splitting_tool: Option<SplitToolSource>,
    pub(crate) is_splitting_tool_extended: bool,
    pub(crate) target_base_feature: Option<FeatureId>,
    pub(crate) split_type: SplitFaceSplitTypes,
    pub(crate) direction_entity: Option<SplitFaceDirection>,
}

impl Default for SplitFaceFeatureInput {
    fn default() -> Self {
        Self {
            faces_to_split: Vec::new(),
            splitting_tool: None,
            is_splitting_tool_extended: false,
            target_base_feature: None,
            split_type: SplitFaceSplitTypes::SurfaceIntersectionSplitType,
            direction_entity: None,
        }
    }
}

impl SplitFaceFeatureInput {
    /// A fresh input (the defaults above).
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// `facesToSplit` (§10.3): BRepFaces; they may belong to solid bodies,
    /// open bodies, or both.
    #[must_use]
    pub fn faces_to_split(&self) -> &[FaceId] {
        &self.faces_to_split
    }

    /// Sets the faces to split.
    pub fn set_faces_to_split(&mut self, faces: Vec<FaceId>) {
        self.faces_to_split = faces;
    }

    /// `splittingTool` (§10.3): a single entity or an ObjectCollection; each
    /// item is a BRepBody, ConstructionPlane, BRepFace or SketchCurve — the
    /// shared classifier decides acceptance at `add` (SplitFace builds it with
    /// collections allowed).
    #[must_use]
    pub const fn splitting_tool(&self) -> Option<&SplitToolSource> {
        self.splitting_tool.as_ref()
    }

    /// Sets the splitting tool.
    pub fn set_splitting_tool(&mut self, tool: SplitToolSource) {
        self.splitting_tool = Some(tool);
    }

    /// `isSplittingToolExtended` (§10.3): false default; meaningful only for
    /// surfaceIntersectionSplitType.
    #[must_use]
    pub const fn is_splitting_tool_extended(&self) -> bool {
        self.is_splitting_tool_extended
    }

    /// Sets the extended flag.
    pub const fn set_is_splitting_tool_extended(&mut self, extended: bool) {
        self.is_splitting_tool_extended = extended;
    }

    /// `targetBaseFeature` (§10.3): null default.
    #[must_use]
    pub const fn target_base_feature(&self) -> Option<FeatureId> {
        self.target_base_feature
    }

    /// Sets the target base feature.
    pub const fn set_target_base_feature(&mut self, feature: Option<FeatureId>) {
        self.target_base_feature = feature;
    }

    /// `splitType` (§10.3): read-only — only the `set*SplitType` methods
    /// change it.
    #[must_use]
    pub const fn split_type(&self) -> SplitFaceSplitTypes {
        self.split_type
    }

    /// `setAlongVectorSplitType(directionEntity)` (§10.3):
    /// accepts the five direction types; setting it switches the split type
    /// to 1. It does not check that an edge is straight or a face flat — `add`
    /// does. The API returns bool; the model returns Result.
    pub fn set_along_vector_split_type(
        &mut self,
        direction: SplitFaceDirection,
    ) -> Result<(), FeatureError> {
        self.set_along_vector_split_type_raw(Some(direction))
    }

    /// `setAlongVectorSplitType` from the raw API: null fails with code 3
    /// (§10.3); any other type fails with code 3 too — the typed enum carries
    /// exactly the accepted classes, so the raw variant models the null case.
    pub fn set_along_vector_split_type_raw(
        &mut self,
        direction: Option<SplitFaceDirection>,
    ) -> Result<(), FeatureError> {
        let Some(direction) = direction else {
            return Err(FeatureError::NullArgument("directionEntity"));
        };
        self.direction_entity = Some(direction);
        self.split_type = SplitFaceSplitTypes::AlongVectorSplitType;
        Ok(())
    }

    /// `setClosestPointSplitType()` (§10.3): switches the split type to 2.
    pub fn set_closest_point_split_type(&mut self) -> Result<(), FeatureError> {
        self.split_type = SplitFaceSplitTypes::ClosestPointSplitType;
        Ok(())
    }

    /// `setSurfaceIntersectionSplitType(isSplittingToolExtended)` (§10.3):
    /// switches the split type to 0 and stores the extended flag.
    pub fn set_surface_intersection_split_type(
        &mut self,
        is_extended: bool,
    ) -> Result<(), FeatureError> {
        self.split_type = SplitFaceSplitTypes::SurfaceIntersectionSplitType;
        self.is_splitting_tool_extended = is_extended;
        Ok(())
    }
}

// ---------------------------------------------------------------------------
// The SplitFace state (§10.3)
// ---------------------------------------------------------------------------

/// The committed state a parametric SplitFaceFeature stores (§10.3): the
/// faces, the stored tool, the extended flag, the split type and the direction
/// entity. No ModelParameters.
#[derive(Clone, Debug)]
pub struct SplitFaceState {
    faces_to_split: Vec<FaceId>,
    splitting_tool: SplitToolSource,
    is_splitting_tool_extended: bool,
    split_type: SplitFaceSplitTypes,
    direction_entity: Option<SplitFaceDirection>,
}

impl SplitFaceState {
    /// The state captured from the input at add; the tool is the validated
    /// source `add` classified.
    pub(crate) fn new(input: &SplitFaceFeatureInput, tool: &SplitToolSource) -> Self {
        Self {
            faces_to_split: input.faces_to_split.clone(),
            splitting_tool: tool.clone(),
            is_splitting_tool_extended: input.is_splitting_tool_extended,
            split_type: input.split_type,
            direction_entity: input.direction_entity,
        }
    }

    /// `facesToSplit()`: the stored collection.
    #[must_use]
    pub fn faces_to_split(&self) -> &[FaceId] {
        &self.faces_to_split
    }

    /// `facesToSplit(value)`: the typed setter (the gated feature setter runs
    /// the gate first).
    pub fn set_faces_to_split(&mut self, faces: Vec<FaceId>) {
        self.faces_to_split = faces;
    }

    /// `splittingTool()`: the stored tool.
    #[must_use]
    pub const fn splitting_tool(&self) -> &SplitToolSource {
        &self.splitting_tool
    }

    /// The state-level tool store (the gated feature setters classify first).
    pub(crate) fn set_splitting_tool(&mut self, tool: SplitToolSource) {
        self.splitting_tool = tool;
    }

    /// `isSplittingToolExtended()`: the stored flag.
    #[must_use]
    pub const fn is_splitting_tool_extended(&self) -> bool {
        self.is_splitting_tool_extended
    }

    /// The state-level extended-flag store.
    pub(crate) fn set_is_splitting_tool_extended(&mut self, extended: bool) {
        self.is_splitting_tool_extended = extended;
    }

    /// `splitType()`: the stored split type.
    #[must_use]
    pub const fn split_type(&self) -> SplitFaceSplitTypes {
        self.split_type
    }

    /// The state-level split-type store.
    pub(crate) fn set_split_type(&mut self, split_type: SplitFaceSplitTypes) {
        self.split_type = split_type;
    }

    /// `directionEntity()`: the stored direction, when there is one.
    #[must_use]
    pub const fn direction_entity(&self) -> Option<&SplitFaceDirection> {
        self.direction_entity.as_ref()
    }

    /// The state-level direction store.
    pub(crate) fn set_direction_entity(&mut self, direction: Option<SplitFaceDirection>) {
        self.direction_entity = direction;
    }
}

// ---------------------------------------------------------------------------
// The SplitFace feature (§10.3)
// ---------------------------------------------------------------------------

/// The `SplitFaceFeature` readback surface (§10.3). Null readbacks (no stored
/// state) mark a non-parametric feature.
#[derive(Clone, Copy, Debug)]
pub struct SplitFaceFeature<'a> {
    comp: &'a Component,
    feature: FeatureId,
}

impl<'a> SplitFaceFeature<'a> {
    pub(crate) const fn new(comp: &'a Component, feature: FeatureId) -> Self {
        Self { comp, feature }
    }

    /// This feature's id.
    #[must_use]
    pub const fn id(&self) -> FeatureId {
        self.feature
    }

    /// The base [`Feature`] record, when the feature is live.
    #[must_use]
    pub fn feature(&self) -> Option<&'a Feature> {
        self.comp.feature(self.feature)
    }

    fn state(&self) -> Result<&'a SplitFaceState, FeatureError> {
        self.comp
            .split_face_state(self.feature)
            .ok_or(FeatureError::EmptySlot)
    }

    /// `facesToSplit()` (§10.3): gated (§21.1d) — code 3 when
    /// the marker is not immediately before the feature.
    pub fn faces_to_split(&self) -> Result<&'a [FaceId], FeatureError> {
        self.comp.rollback_state(self.feature).check()?;
        Ok(self.state()?.faces_to_split())
    }

    /// `splittingTool()` (§10.3): gated — code 3 unless the marker is
    /// immediately before the feature. Holds BRepBody,
    /// ConstructionPlane, BRepFace or sketch curve.
    pub fn splitting_tool(&self) -> Result<&'a SplitToolSource, FeatureError> {
        self.comp.rollback_state(self.feature).check()?;
        Ok(self.state()?.splitting_tool())
    }

    /// `isSplittingToolExtended()` (§10.3): read-only, no gate mark;
    /// meaningful only for surfaceIntersectionSplitType. Null when
    /// non-parametric.
    #[must_use]
    pub fn is_splitting_tool_extended(&self) -> Option<bool> {
        self.state()
            .ok()
            .map(SplitFaceState::is_splitting_tool_extended)
    }

    /// `directionEntity()` (§10.3): null unless the type is alongVector. The
    /// read path is ungated (§21.1d does not list it). Null when
    /// non-parametric.
    pub fn direction_entity(&self) -> Option<&'a SplitFaceDirection> {
        let state = self.state().ok()?;
        if state.split_type() != SplitFaceSplitTypes::AlongVectorSplitType {
            return None;
        }
        state.direction_entity()
    }

    /// `splitType()` (§10.3): read-only, no gate mark. Null when
    /// non-parametric.
    #[must_use]
    pub fn split_type(&self) -> Option<SplitFaceSplitTypes> {
        self.state().ok().map(SplitFaceState::split_type)
    }
}

impl<'a> SplitFaceFeature<'a> {
    /// `facesToSplit(value)` (§10.3): gated (§21.1d).
    pub fn set_faces_to_split(
        comp: &mut Component,
        feature: FeatureId,
        faces: Vec<FaceId>,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        if let Some(state) = comp.split_face_state_mut(feature) {
            state.set_faces_to_split(faces);
        }
        mark_recompute(comp, feature);
        Ok(())
    }

    /// `setSplittingTool(splittingTool, isExtended)` (§10.3): HIDDEN, not
    /// officially supported; takes one entity or an ObjectCollection and is
    /// equivalent to [`set_as_surface_intersection_split_type`](Self::set_as_surface_intersection_split_type).
    /// Gated (§21.1d).
    pub fn set_splitting_tool(
        comp: &mut Component,
        feature: FeatureId,
        tool: SplitToolSource,
        is_extended: bool,
    ) -> Result<(), FeatureError> {
        Self::set_as_surface_intersection_split_type(comp, feature, tool, is_extended)
    }

    /// `setAsSurfaceIntersectionSplitType(tool, isExtended)` (§10.3): gated
    /// (§21.1d). Stores the tool (shared classifier,
    /// allow-several true), the extended flag and switches the split type to
    /// 0. The API returns bool; the model returns Result (the gate throws).
    pub fn set_as_surface_intersection_split_type(
        comp: &mut Component,
        feature: FeatureId,
        tool: SplitToolSource,
        is_extended: bool,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        classify_split_tool(&tool, true)?;
        // §3.5: a tool body an active Remove has removed is absent (code 3).
        comp.check_body_inputs(&tool.bodies())?;
        if let Some(state) = comp.split_face_state_mut(feature) {
            state.set_splitting_tool(tool);
            state.set_is_splitting_tool_extended(is_extended);
            state.set_split_type(SplitFaceSplitTypes::SurfaceIntersectionSplitType);
        }
        mark_recompute(comp, feature);
        Ok(())
    }

    /// `setAsAlongVectorSplitType(tool, directionEntity)` (§10.3): gated
    /// (§21.1d). Stores the tool (shared classifier,
    /// allow-several true), the direction entity and switches the split type
    /// to 1. §10.3 notes the tool is faces or sketch curves in this mode; the
    /// model runs the shared classifier's acceptance rule only (the mode's
    /// tool semantics are compute-layer business). The API returns bool; the
    /// model returns Result.
    pub fn set_as_along_vector_split_type(
        comp: &mut Component,
        feature: FeatureId,
        tool: SplitToolSource,
        direction: SplitFaceDirection,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        classify_split_tool(&tool, true)?;
        // §3.5: a tool body an active Remove has removed is absent (code 3).
        comp.check_body_inputs(&tool.bodies())?;
        check_direction_geometry(comp, &direction)?;
        if let Some(state) = comp.split_face_state_mut(feature) {
            state.set_splitting_tool(tool);
            state.set_direction_entity(Some(direction));
            state.set_split_type(SplitFaceSplitTypes::AlongVectorSplitType);
        }
        mark_recompute(comp, feature);
        Ok(())
    }

    /// `setAsClosestPointSplitType(tool)` (§10.3): gated (§21.1d).
    /// Stores the tool (shared classifier, allow-several true)
    /// and switches the split type to 2. The API returns bool; the model
    /// returns Result.
    pub fn set_as_closest_point_split_type(
        comp: &mut Component,
        feature: FeatureId,
        tool: SplitToolSource,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        classify_split_tool(&tool, true)?;
        // §3.5: a tool body an active Remove has removed is absent (code 3).
        comp.check_body_inputs(&tool.bodies())?;
        if let Some(state) = comp.split_face_state_mut(feature) {
            state.set_splitting_tool(tool);
            state.set_split_type(SplitFaceSplitTypes::ClosestPointSplitType);
        }
        mark_recompute(comp, feature);
        Ok(())
    }
}

// ---------------------------------------------------------------------------
// The SplitFace collection (§10.3)
// ---------------------------------------------------------------------------

/// The `SplitFaceFeatures` collection view (§10.3): `item`, `count`,
/// `createInput`, `add`, `itemByName`.
#[derive(Clone, Copy, Debug)]
pub struct SplitFaceFeatures<'a> {
    comp: &'a Component,
}

impl<'a> SplitFaceFeatures<'a> {
    /// The collection view of a component.
    #[must_use]
    pub const fn new(comp: &'a Component) -> Self {
        Self { comp }
    }

    /// The SplitFace features in creation order (§10.3).
    fn live_ids(&self) -> Vec<FeatureId> {
        self.comp
            .iter_creation_order()
            .filter(|f| f.class() == FeatureClass::SplitFace)
            .map(Feature::id)
            .collect()
    }

    /// `item(index)`: index out of range → code 3 (§1.2).
    pub fn item(&self, index: usize) -> Result<SplitFaceFeature<'a>, FeatureError> {
        let Some(&id) = self.live_ids().get(index) else {
            return Err(FeatureError::BadIndex);
        };
        Ok(SplitFaceFeature::new(self.comp, id))
    }

    /// `count`: the live SplitFace features.
    #[must_use]
    pub fn count(&self) -> usize {
        self.live_ids().len()
    }

    /// `itemByName(name)`: the live SplitFace with the name, when there is one.
    #[must_use]
    pub fn item_by_name(&self, name: &str) -> Option<SplitFaceFeature<'a>> {
        let id = self
            .live_ids()
            .into_iter()
            .find(|id| self.comp.feature(*id).is_some_and(|f| f.name() == name))?;
        Some(SplitFaceFeature::new(self.comp, id))
    }

    /// §10.3 `createInput(facesToSplit, splittingTool,
    /// isSplittingToolExtended)`: the input with the faces, the tool and the
    /// extended flag stored. `createInput` starts in surface-intersection
    /// mode; its extended argument only matters in that mode.
    #[must_use]
    pub fn create_input(
        faces_to_split: Vec<FaceId>,
        splitting_tool: SplitToolSource,
        is_splitting_tool_extended: bool,
    ) -> SplitFaceFeatureInput {
        let mut input = SplitFaceFeatureInput::new();
        input.faces_to_split = faces_to_split;
        input.splitting_tool = Some(splitting_tool);
        input.is_splitting_tool_extended = is_splitting_tool_extended;
        input
    }

    /// §10.3 `createInput` from the raw API: a null facesToSplit or tool fails
    /// with code 3 (§24.7); any other object passes the null check and is
    /// stored for the classifier to decide at `add`.
    pub fn create_input_raw(
        faces_to_split: Option<Vec<FaceId>>,
        splitting_tool: Option<SplitToolSource>,
        is_splitting_tool_extended: bool,
    ) -> Result<SplitFaceFeatureInput, FeatureError> {
        let Some(faces_to_split) = faces_to_split else {
            return Err(FeatureError::NullArgument("facesToSplit"));
        };
        let Some(splitting_tool) = splitting_tool else {
            return Err(FeatureError::NullArgument("splittingTool"));
        };
        Ok(SplitFaceFeatures::create_input(
            faces_to_split,
            splitting_tool,
            is_splitting_tool_extended,
        ))
    }

    /// §10.3 `add(input)`: commits the input (the official API takes the
    /// SplitFaceFeatureInput object).
    pub fn add(
        comp: &mut Component,
        input: &mut SplitFaceFeatureInput,
    ) -> Result<FeatureId, FeatureError> {
        add_split_face(comp, input)
    }
}

// ---------------------------------------------------------------------------
// The SplitFace creation routine (§10.3)
// ---------------------------------------------------------------------------

/// §10.3 `add(input)`: the failed calls are recorded into the last-error sink
/// (§24) before they are returned.
pub fn add_split_face(
    comp: &mut Component,
    input: &mut SplitFaceFeatureInput,
) -> Result<FeatureId, FeatureError> {
    match create_split_face(comp, input) {
        Ok(id) => Ok(id),
        Err(err) => {
            record_feature_error(&err);
            Err(err)
        }
    }
}

/// The creation checks and the feature creation (§10.3): the target
/// check ([`Component::check_target_base_feature`]), the null-tool check, the shared classifier
/// with the allow-several flag true (each collection item classified in turn),
/// then the state on parametric designs only. Neither class creates
/// ModelParameters.
fn create_split_face(
    comp: &mut Component,
    input: &mut SplitFaceFeatureInput,
) -> Result<FeatureId, FeatureError> {
    // The target base feature: a base feature in edit mode.
    if let Some(target) = input.target_base_feature {
        comp.check_target_base_feature(target)?;
    }

    // The tool: the input layer null-checks only, so a null tool reaches here
    // and fails with code 3; the classifier then decides type acceptance
    // (allow-several true for SplitFace).
    let Some(tool) = input.splitting_tool.clone() else {
        return Err(FeatureError::NullArgument("splittingTool"));
    };
    classify_split_tool(&tool, true)?;
    // §3.5: a tool body an active Remove has removed is absent (code 3).
    comp.check_body_inputs(&tool.bodies())?;
    if input.split_type == SplitFaceSplitTypes::AlongVectorSplitType
        && let Some(direction) = &input.direction_entity
    {
        check_direction_geometry(comp, direction)?;
    }

    // The split runs as part of the creation: a tool that divides no face
    // fails the add and leaves no feature.
    let inputs = crate::body_ops::InputSnapshot::capture_all(comp);
    let planned = crate::split_compute::plan_split_face(
        comp,
        &inputs,
        &input.faces_to_split,
        &tool,
        input.is_splitting_tool_extended,
        input.split_type,
        split_direction(input.split_type, input.direction_entity.as_ref()),
    )?;

    let id = comp.add_feature_with_roles(FeatureClass::SplitFace, &[]);

    // The state is stored on parametric designs only (the §7.3/§12.1 state
    // pattern): a direct feature has no timeline object, so its readbacks
    // return null.
    if comp.is_parametric_component() {
        let state = SplitFaceState::new(input, &tool);
        comp.set_split_face_state(id, state);
        comp.set_feature_inputs(id, inputs);
    }
    crate::body_ops::apply_planned(comp, id, planned)?;

    Ok(id)
}

/// The along-vector direction check at add: a construction axis and a
/// construction plane always give a direction; an edge or sketch line must
/// be straight and a face planar (code 3 otherwise). An entity whose geometry
/// is not registered is accepted as given.
fn check_direction_geometry(
    comp: &Component,
    direction: &SplitFaceDirection,
) -> Result<(), FeatureError> {
    let straight = |curve: &cw_geom::Curve3D| {
        matches!(
            curve,
            cw_geom::Curve3D::Line(_) | cw_geom::Curve3D::InfiniteLine(_)
        )
    };
    let usable = match direction {
        SplitFaceDirection::ConstructionAxis(_) | SplitFaceDirection::ConstructionPlane(_) => true,
        SplitFaceDirection::BRepEdge(edge) => comp
            .edge_owner(*edge)
            .and_then(|(_, body)| body.edge(*edge))
            .is_none_or(|e| e.curve.as_ref().is_some_and(straight)),
        SplitFaceDirection::BRepFace(face) => comp
            .face_owner(*face)
            .and_then(|(_, body)| body.face(*face))
            .is_none_or(|f| matches!(f.surface, cw_geom::Surface::Plane(_))),
        SplitFaceDirection::SketchLine(curve) => {
            crate::paths::registered_curve(&crate::loft::PathEntity::SketchCurve(*curve))
                .is_none_or(|c| straight(&c))
        }
    };
    if usable {
        Ok(())
    } else {
        Err(FeatureError::InvalidArgument(
            "the split direction must be a straight edge or line, a planar face, an axis or a plane",
        ))
    }
}

fn mark_recompute(comp: &mut Component, id: FeatureId) {
    if let Some(f) = comp.feature_mut(id) {
        f.recompute_pending = true;
    }
    if let Some(state) = comp.split_body_state(id).cloned() {
        recompute_split_body(comp, id, &state);
    }
    if let Some(state) = comp.split_face_state(id).cloned() {
        crate::body_ops::recompute_with(comp, id, |comp, inputs| {
            crate::split_compute::plan_split_face(
                comp,
                inputs,
                state.faces_to_split(),
                &state.splitting_tool,
                state.is_splitting_tool_extended,
                state.split_type,
                split_direction(state.split_type, state.direction_entity.as_ref()),
            )
        });
    }
}

/// The direction a split face projects its tool along: the direction entity
/// in the along-vector mode, none otherwise.
fn split_direction(
    split_type: SplitFaceSplitTypes,
    direction: Option<&SplitFaceDirection>,
) -> Option<&SplitFaceDirection> {
    (split_type == SplitFaceSplitTypes::AlongVectorSplitType)
        .then_some(direction)
        .flatten()
}

/// Recomputes a split body after an edit made at its timeline position:
/// the captured inputs are put back and the split runs again; a split that
/// no longer builds leaves the inputs whole and marks the feature failed.
fn recompute_split_body(comp: &mut Component, id: FeatureId, state: &SplitBodyState) {
    use crate::feature::FeatureHealthState;
    if state.inputs.is_empty() {
        return;
    }
    state.inputs.restore(comp, id);
    let planned = crate::split_compute::plan_split_body(
        comp,
        &state.inputs,
        &state.split_bodies,
        &state.splitting_tool,
        state.is_splitting_tool_extended,
    );
    match planned {
        Ok(Some(outcome)) => {
            let _ = crate::body_ops::apply_outcome(
                comp,
                id,
                outcome,
                FeatureHealthState::HealthyFeatureHealthState,
                String::new(),
            );
        }
        Ok(None) => {}
        Err(err) => {
            comp.set_result_bodies(id, Vec::new());
            if let Some(f) = comp.feature_mut(id) {
                f.compute_health = FeatureHealthState::ErrorFeatureHealthState;
                f.error_or_warning_message = err.message();
            }
        }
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

    fn body(i: u32) -> BodyId {
        BodyId::new(i)
    }

    fn face(i: u32) -> FaceId {
        FaceId::new(i)
    }

    fn edge(i: u32) -> EdgeId {
        EdgeId::new(i)
    }

    fn plane(i: u32) -> PlaneId {
        PlaneId(i)
    }

    fn profile_id(i: u64) -> ProfileId {
        ProfileId(ComponentId::NULL, i)
    }

    fn sketch_curve(i: u64) -> SketchCurveId {
        SketchCurveId(ComponentId::NULL, i)
    }

    fn axis(i: u64) -> ConstructionAxisId {
        ConstructionAxisId(ComponentId::NULL, i)
    }

    fn body_tool() -> SplitTool {
        SplitTool::BRepBody(body(1))
    }

    fn body_source() -> SplitToolSource {
        SplitToolSource::Entity(body_tool())
    }

    fn body_input() -> SplitBodyFeatureInput {
        SplitBodyFeatures::create_input(vec![body(1), body(2)], body_source(), false)
    }

    fn face_input() -> SplitFaceFeatureInput {
        SplitFaceFeatures::create_input(vec![face(1), face(2)], body_source(), false)
    }

    // -- The enum surface (§10.3) ------------------------------------------

    #[test]
    fn split_face_split_types_api_values() {
        assert_eq!(
            SplitFaceSplitTypes::SurfaceIntersectionSplitType.api_value(),
            0
        );
        assert_eq!(SplitFaceSplitTypes::AlongVectorSplitType.api_value(), 1);
        assert_eq!(SplitFaceSplitTypes::ClosestPointSplitType.api_value(), 2);
        assert_eq!(
            SplitFaceSplitTypes::from_api_value(0),
            Some(SplitFaceSplitTypes::SurfaceIntersectionSplitType)
        );
        assert_eq!(
            SplitFaceSplitTypes::from_api_value(1),
            Some(SplitFaceSplitTypes::AlongVectorSplitType)
        );
        assert_eq!(
            SplitFaceSplitTypes::from_api_value(2),
            Some(SplitFaceSplitTypes::ClosestPointSplitType)
        );
        assert_eq!(SplitFaceSplitTypes::from_api_value(3), None);
        assert_eq!(SplitFaceSplitTypes::from_api_value(-1), None);
    }

    // -- The input defaults -------------------------------------------------

    #[test]
    fn split_body_input_defaults() {
        let input = SplitBodyFeatureInput::new();
        assert!(input.split_bodies().is_empty());
        assert_eq!(input.splitting_tool(), None);
        assert!(!input.is_splitting_tool_extended());
        assert_eq!(input.target_base_feature(), None);
    }

    #[test]
    fn split_face_input_defaults() {
        let input = SplitFaceFeatureInput::new();
        assert!(input.faces_to_split().is_empty());
        assert_eq!(input.splitting_tool(), None);
        assert!(!input.is_splitting_tool_extended());
        assert_eq!(input.target_base_feature(), None);
        // createInput starts in surface-intersection mode.
        assert_eq!(
            input.split_type(),
            SplitFaceSplitTypes::SurfaceIntersectionSplitType
        );
    }

    // -- The classifier (§10.2/§10.3) ---------------------------------------

    #[test]
    fn split_tool_classifier_acceptance() {
        // The four accepted classes pass the per-entity classifier.
        assert!(SplitTool::ConstructionPlane(plane(1)).accepted_by_classifier());
        assert!(body_tool().accepted_by_classifier());
        assert!(SplitTool::SketchCurve(sketch_curve(1)).accepted_by_classifier());
        assert!(SplitTool::BRepFace(face(1)).accepted_by_classifier());
        // Profile and ConstructionAxis fail with code 3.
        assert!(!SplitTool::Profile(profile_id(1)).accepted_by_classifier());
        assert!(!SplitTool::ConstructionAxis(axis(1)).accepted_by_classifier());
    }

    #[test]
    fn split_tool_classification_rules() {
        // A single accepted entity passes both flags.
        classify_split_tool(&body_source(), false).unwrap();
        classify_split_tool(&body_source(), true).unwrap();
        // A Profile entity fails both flags at the classifier (code 3).
        let profile = SplitToolSource::Entity(SplitTool::Profile(profile_id(1)));
        assert_eq!(
            classify_split_tool(&profile, false).unwrap_err().code(),
            FeatureErrorCode::BadApiCallError
        );
        assert_eq!(
            classify_split_tool(&profile, true).unwrap_err().code(),
            FeatureErrorCode::BadApiCallError
        );
        // A collection passes with the flag true (each item classified in
        // turn) and fails with it false (SplitBody).
        let collection = SplitToolSource::Collection(vec![
            SplitTool::BRepFace(face(1)),
            SplitTool::SketchCurve(sketch_curve(2)),
        ]);
        classify_split_tool(&collection, true).unwrap();
        assert_eq!(
            classify_split_tool(&collection, false).unwrap_err().code(),
            FeatureErrorCode::BadApiCallError
        );
        // One rejected item fails the whole collection.
        let mixed =
            SplitToolSource::Collection(vec![body_tool(), SplitTool::ConstructionAxis(axis(1))]);
        assert!(classify_split_tool(&mixed, true).is_err());
        // Zero items: code 3.
        assert_eq!(
            classify_split_tool(&SplitToolSource::Collection(Vec::new()), true)
                .unwrap_err()
                .code(),
            FeatureErrorCode::BadApiCallError
        );
    }

    // -- SplitBody add (§10.2) ----------------------------------------------

    #[test]
    fn add_split_body_commits() {
        let mut comp = Component::new();
        let mut input = body_input();
        let id = add_split_body(&mut comp, &mut input).unwrap();
        let feature = SplitBodyFeatures::new(&comp).item(0).unwrap();
        assert_eq!(feature.id(), id);
        assert_eq!(feature.feature().unwrap().name(), "Split1");
        // The stored state reads back through the gated members.
        comp.roll_to(id).unwrap();
        let feature = SplitBodyFeatures::new(&comp).item(0).unwrap();
        assert_eq!(feature.split_bodies().unwrap(), &[body(1), body(2)]);
        assert_eq!(feature.splitting_tool().unwrap(), &body_source());
        assert!(!feature.is_splitting_tool_extended().unwrap());
        // No ModelParameters (neither class carries any).
        assert!(comp.feature(id).unwrap().parameters().is_empty());
    }

    #[test]
    fn add_split_body_null_tool_code_3() {
        let mut comp = Component::new();
        let mut input = SplitBodyFeatureInput::new();
        input.set_split_bodies(vec![body(1)]);
        let err = add_split_body(&mut comp, &mut input).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert!(matches!(err, FeatureError::NullArgument("splittingTool")));
    }

    #[test]
    fn add_split_body_profile_tool_code_3() {
        // The header's "Profile" is accepted by the input layer and rejected
        // at add (§10.2): the classifier decides type acceptance there.
        let mut comp = Component::new();
        let mut input = SplitBodyFeatures::create_input(
            vec![body(1)],
            SplitToolSource::Entity(SplitTool::Profile(profile_id(1))),
            false,
        );
        let err = add_split_body(&mut comp, &mut input).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(SplitBodyFeatures::new(&comp).count(), 0);
    }

    #[test]
    fn add_split_body_collection_tool_code_3() {
        // The allow-several flag is false for SplitBody: an ObjectCollection
        // tool fails with code 3.
        let mut comp = Component::new();
        let mut input = SplitBodyFeatures::create_input(
            vec![body(1)],
            SplitToolSource::Collection(vec![body_tool()]),
            false,
        );
        let err = add_split_body(&mut comp, &mut input).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    }

    #[test]
    fn add_split_body_target_check() {
        // The target must be a base feature (code 3 otherwise).
        let mut comp = Component::new();
        let not_base = comp.add_feature(FeatureClass::Extrude);
        let mut input = body_input();
        input.set_target_base_feature(Some(not_base));
        let err = add_split_body(&mut comp, &mut input).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        // A live base feature in edit mode is accepted.
        let base = crate::base_feature::BaseFeatureFeatures::add(&mut comp).unwrap();
        crate::base_feature::BaseFeature::start_edit(&mut comp, base);
        let mut input = body_input();
        input.set_target_base_feature(Some(base));
        add_split_body(&mut comp, &mut input).unwrap();
    }

    #[test]
    fn split_body_create_input_raw_null_checks() {
        // The createInput null checks (§24.7).
        assert!(matches!(
            SplitBodyFeatures::create_input_raw(None, Some(body_source()), false).unwrap_err(),
            FeatureError::NullArgument("splitBodies")
        ));
        assert!(matches!(
            SplitBodyFeatures::create_input_raw(Some(vec![body(1)]), None, false).unwrap_err(),
            FeatureError::NullArgument("splittingTool")
        ));
        let input =
            SplitBodyFeatures::create_input_raw(Some(vec![body(1)]), Some(body_source()), true)
                .unwrap();
        assert_eq!(input.split_bodies(), &[body(1)]);
        assert_eq!(input.splitting_tool(), Some(&body_source()));
        assert!(input.is_splitting_tool_extended());
    }

    // -- SplitBody feature surface (§10.2) ----------------------------------

    #[test]
    fn split_body_gated_members() {
        let mut comp = Component::new();
        let mut input = body_input();
        let id = add_split_body(&mut comp, &mut input).unwrap();
        // Without roll-back: the gated members fail with code 3 (§21.1d).
        assert_eq!(
            SplitBodyFeatures::new(&comp)
                .item(0)
                .unwrap()
                .split_bodies()
                .unwrap_err()
                .code(),
            FeatureErrorCode::BadApiCallError
        );
        assert_eq!(
            SplitBodyFeatures::new(&comp)
                .item(0)
                .unwrap()
                .splitting_tool()
                .unwrap_err()
                .code(),
            FeatureErrorCode::BadApiCallError
        );
        assert!(SplitBodyFeature::set_split_bodies(&mut comp, id, vec![body(3)]).is_err());
        assert!(
            SplitBodyFeature::set_splitting_tool(&mut comp, id, Some(body_source()), false)
                .is_err()
        );
        // The ungated reader still reads through.
        assert!(
            !SplitBodyFeatures::new(&comp)
                .item(0)
                .unwrap()
                .is_splitting_tool_extended()
                .unwrap()
        );
        // With the marker immediately before the feature: the members run.
        comp.roll_to(id).unwrap();
        SplitBodyFeature::set_split_bodies(&mut comp, id, vec![body(3)]).unwrap();
        assert_eq!(
            SplitBodyFeatures::new(&comp)
                .item(0)
                .unwrap()
                .split_bodies()
                .unwrap(),
            &[body(3)]
        );
        // Null tool: code 3 (after the rollTo gate).
        let null_err = SplitBodyFeature::set_splitting_tool(&mut comp, id, None, true).unwrap_err();
        assert_eq!(null_err.code(), FeatureErrorCode::BadApiCallError);
        SplitBodyFeature::set_splitting_tool(&mut comp, id, Some(body_source()), true).unwrap();
        assert_eq!(
            SplitBodyFeatures::new(&comp)
                .item(0)
                .unwrap()
                .splitting_tool()
                .unwrap(),
            &body_source()
        );
        assert!(
            SplitBodyFeatures::new(&comp)
                .item(0)
                .unwrap()
                .is_splitting_tool_extended()
                .unwrap()
        );
    }

    #[test]
    fn split_body_set_splitting_tool_validation() {
        let mut comp = Component::new();
        let mut input = body_input();
        let id = add_split_body(&mut comp, &mut input).unwrap();
        comp.roll_to(id).unwrap();
        // Null tool: code 3 (after the rollTo gate).
        assert!(SplitBodyFeature::set_splitting_tool(&mut comp, id, None, false).is_err());
        // Profile: rejected by the classifier (code 3).
        let profile = SplitToolSource::Entity(SplitTool::Profile(profile_id(1)));
        assert!(SplitBodyFeature::set_splitting_tool(&mut comp, id, Some(profile), false).is_err());
        // Collection: the allow-several flag is false (code 3).
        let collection = SplitToolSource::Collection(vec![body_tool()]);
        assert!(
            SplitBodyFeature::set_splitting_tool(&mut comp, id, Some(collection), false).is_err()
        );
        // A sketch curve: right (§10.2) — accepted and stored.
        let curve = SplitToolSource::Entity(SplitTool::SketchCurve(sketch_curve(1)));
        SplitBodyFeature::set_splitting_tool(&mut comp, id, Some(curve.clone()), true).unwrap();
        assert_eq!(
            SplitBodyFeatures::new(&comp)
                .item(0)
                .unwrap()
                .splitting_tool()
                .unwrap(),
            &curve
        );
    }

    // -- SplitFace add (§10.3) ----------------------------------------------

    #[test]
    fn add_split_face_commits() {
        let mut comp = Component::new();
        let mut input = face_input();
        let id = add_split_face(&mut comp, &mut input).unwrap();
        let feature = SplitFaceFeatures::new(&comp).item(0).unwrap();
        assert_eq!(feature.id(), id);
        assert_eq!(feature.feature().unwrap().name(), "SplitFace1");
        comp.roll_to(id).unwrap();
        let feature = SplitFaceFeatures::new(&comp).item(0).unwrap();
        assert_eq!(feature.faces_to_split().unwrap(), &[face(1), face(2)]);
        assert_eq!(feature.splitting_tool().unwrap(), &body_source());
        // createInput starts in surface-intersection mode.
        assert_eq!(
            feature.split_type(),
            Some(SplitFaceSplitTypes::SurfaceIntersectionSplitType)
        );
        assert!(!feature.is_splitting_tool_extended().unwrap());
        // The direction entity is null unless the type is alongVector.
        assert_eq!(feature.direction_entity(), None);
        assert!(comp.feature(id).unwrap().parameters().is_empty());
    }

    #[test]
    fn add_split_face_null_tool_code_3() {
        let mut comp = Component::new();
        let mut input = SplitFaceFeatureInput::new();
        input.set_faces_to_split(vec![face(1)]);
        let err = add_split_face(&mut comp, &mut input).unwrap_err();
        assert!(matches!(err, FeatureError::NullArgument("splittingTool")));
    }

    #[test]
    fn add_split_face_collection_tool_accepted() {
        // SplitFace builds the classifier with collections allowed: each item
        // is classified in turn.
        let mut comp = Component::new();
        let tool = SplitToolSource::Collection(vec![
            SplitTool::BRepFace(face(1)),
            SplitTool::ConstructionPlane(plane(1)),
        ]);
        let mut input = SplitFaceFeatures::create_input(vec![face(2)], tool, false);
        let id = add_split_face(&mut comp, &mut input).unwrap();
        comp.roll_to(id).unwrap();
        let feature = SplitFaceFeatures::new(&comp).item(0).unwrap();
        assert_eq!(
            feature
                .splitting_tool()
                .unwrap()
                .as_collection()
                .unwrap()
                .len(),
            2
        );
    }

    #[test]
    fn add_split_face_rejects_profile_item() {
        // One rejected item fails the whole collection (code 3).
        let mut comp = Component::new();
        let tool =
            SplitToolSource::Collection(vec![body_tool(), SplitTool::ConstructionAxis(axis(1))]);
        let mut input = SplitFaceFeatures::create_input(vec![face(1)], tool, false);
        let err = add_split_face(&mut comp, &mut input).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(SplitFaceFeatures::new(&comp).count(), 0);
    }

    #[test]
    fn split_face_create_input_raw_null_checks() {
        assert!(matches!(
            SplitFaceFeatures::create_input_raw(None, Some(body_source()), false).unwrap_err(),
            FeatureError::NullArgument("facesToSplit")
        ));
        assert!(matches!(
            SplitFaceFeatures::create_input_raw(Some(vec![face(1)]), None, false).unwrap_err(),
            FeatureError::NullArgument("splittingTool")
        ));
    }

    // -- SplitFace input split-type methods (§10.3) -------------------------

    #[test]
    fn split_face_input_set_split_type_methods() {
        let mut input = face_input();
        // setAlongVectorSplitType switches the type to 1 and stores the
        // direction.
        input
            .set_along_vector_split_type(SplitFaceDirection::ConstructionPlane(plane(1)))
            .unwrap();
        assert_eq!(
            input.split_type(),
            SplitFaceSplitTypes::AlongVectorSplitType
        );
        // setClosestPointSplitType switches the type to 2.
        input.set_closest_point_split_type().unwrap();
        assert_eq!(
            input.split_type(),
            SplitFaceSplitTypes::ClosestPointSplitType
        );
        // setSurfaceIntersectionSplitType switches the type to 0 and stores
        // the extended flag.
        input.set_surface_intersection_split_type(true).unwrap();
        assert_eq!(
            input.split_type(),
            SplitFaceSplitTypes::SurfaceIntersectionSplitType
        );
        assert!(input.is_splitting_tool_extended());
        // The raw variant's null case: code 3.
        let err = input.set_along_vector_split_type_raw(None).unwrap_err();
        assert!(matches!(err, FeatureError::NullArgument("directionEntity")));
    }

    // -- SplitFace feature surface (§10.3) ----------------------------------

    #[test]
    fn split_face_gated_members() {
        let mut comp = Component::new();
        let mut input = face_input();
        let id = add_split_face(&mut comp, &mut input).unwrap();
        // Without roll-back: the five §21.1d members fail with code 3.
        assert_eq!(
            SplitFaceFeatures::new(&comp)
                .item(0)
                .unwrap()
                .faces_to_split()
                .unwrap_err()
                .code(),
            FeatureErrorCode::BadApiCallError
        );
        assert_eq!(
            SplitFaceFeatures::new(&comp)
                .item(0)
                .unwrap()
                .splitting_tool()
                .unwrap_err()
                .code(),
            FeatureErrorCode::BadApiCallError
        );
        assert!(SplitFaceFeature::set_faces_to_split(&mut comp, id, vec![face(3)]).is_err());
        assert!(SplitFaceFeature::set_splitting_tool(&mut comp, id, body_source(), false).is_err());
        assert!(
            SplitFaceFeature::set_as_surface_intersection_split_type(
                &mut comp,
                id,
                body_source(),
                false
            )
            .is_err()
        );
        assert!(
            SplitFaceFeature::set_as_along_vector_split_type(
                &mut comp,
                id,
                body_source(),
                SplitFaceDirection::BRepEdge(edge(1))
            )
            .is_err()
        );
        assert!(
            SplitFaceFeature::set_as_closest_point_split_type(&mut comp, id, body_source())
                .is_err()
        );
        // The ungated readers still read through.
        let feature = SplitFaceFeatures::new(&comp).item(0).unwrap();
        assert!(!feature.is_splitting_tool_extended().unwrap());
        assert_eq!(feature.direction_entity(), None);
        assert_eq!(
            feature.split_type(),
            Some(SplitFaceSplitTypes::SurfaceIntersectionSplitType)
        );
    }

    #[test]
    fn split_face_feature_split_type_setters() {
        let mut comp = Component::new();
        let mut input = face_input();
        let id = add_split_face(&mut comp, &mut input).unwrap();
        comp.roll_to(id).unwrap();
        // alongVector: the type switches to 1 and the direction reads back.
        SplitFaceFeature::set_as_along_vector_split_type(
            &mut comp,
            id,
            body_source(),
            SplitFaceDirection::SketchLine(sketch_curve(1)),
        )
        .unwrap();
        assert_eq!(
            SplitFaceFeatures::new(&comp).item(0).unwrap().split_type(),
            Some(SplitFaceSplitTypes::AlongVectorSplitType)
        );
        assert_eq!(
            SplitFaceFeatures::new(&comp)
                .item(0)
                .unwrap()
                .direction_entity(),
            Some(&SplitFaceDirection::SketchLine(sketch_curve(1)))
        );
        // closestPoint: the type switches to 2.
        SplitFaceFeature::set_as_closest_point_split_type(&mut comp, id, body_source()).unwrap();
        assert_eq!(
            SplitFaceFeatures::new(&comp).item(0).unwrap().split_type(),
            Some(SplitFaceSplitTypes::ClosestPointSplitType)
        );
        // surfaceIntersection: the type switches back to 0 and the extended
        // flag is stored.
        SplitFaceFeature::set_as_surface_intersection_split_type(
            &mut comp,
            id,
            body_source(),
            true,
        )
        .unwrap();
        assert_eq!(
            SplitFaceFeatures::new(&comp).item(0).unwrap().split_type(),
            Some(SplitFaceSplitTypes::SurfaceIntersectionSplitType)
        );
        assert!(
            SplitFaceFeatures::new(&comp)
                .item(0)
                .unwrap()
                .is_splitting_tool_extended()
                .unwrap()
        );
    }

    #[test]
    fn split_face_direction_entity_null_unless_along_vector() {
        let mut comp = Component::new();
        let mut input = face_input();
        input
            .set_along_vector_split_type(SplitFaceDirection::BRepFace(face(1)))
            .unwrap();
        let id = add_split_face(&mut comp, &mut input).unwrap();
        // The type is alongVector: the direction reads back.
        assert_eq!(
            SplitFaceFeatures::new(&comp)
                .item(0)
                .unwrap()
                .direction_entity(),
            Some(&SplitFaceDirection::BRepFace(face(1)))
        );
        // Switching the type on the feature hides the direction.
        comp.roll_to(id).unwrap();
        SplitFaceFeature::set_as_closest_point_split_type(&mut comp, id, body_source()).unwrap();
        assert_eq!(
            SplitFaceFeatures::new(&comp)
                .item(0)
                .unwrap()
                .direction_entity(),
            None
        );
    }

    #[test]
    fn split_face_set_splitting_tool_hidden_equivalent() {
        // The HIDDEN setSplittingTool is equivalent to
        // setAsSurfaceIntersectionSplitType: it stores the tool and the
        // extended flag and switches the type to 0.
        let mut comp = Component::new();
        let mut input = face_input();
        input
            .set_along_vector_split_type(SplitFaceDirection::BRepEdge(edge(1)))
            .unwrap();
        let id = add_split_face(&mut comp, &mut input).unwrap();
        comp.roll_to(id).unwrap();
        let tool = SplitToolSource::Collection(vec![
            SplitTool::BRepFace(face(1)),
            SplitTool::SketchCurve(sketch_curve(2)),
        ]);
        SplitFaceFeature::set_splitting_tool(&mut comp, id, tool.clone(), true).unwrap();
        let feature = SplitFaceFeatures::new(&comp).item(0).unwrap();
        assert_eq!(
            feature.split_type(),
            Some(SplitFaceSplitTypes::SurfaceIntersectionSplitType)
        );
        assert_eq!(feature.splitting_tool().unwrap(), &tool);
        assert!(feature.is_splitting_tool_extended().unwrap());
        assert_eq!(feature.direction_entity(), None);
    }

    #[test]
    fn split_face_feature_setters_reject_unusable_tools() {
        // The feature-side tool setters run the shared classifier too (the
        // entry points share one acceptance rule).
        let mut comp = Component::new();
        let mut input = face_input();
        let id = add_split_face(&mut comp, &mut input).unwrap();
        comp.roll_to(id).unwrap();
        let profile = SplitToolSource::Entity(SplitTool::Profile(profile_id(1)));
        assert!(
            SplitFaceFeature::set_as_surface_intersection_split_type(
                &mut comp,
                id,
                profile.clone(),
                false
            )
            .is_err()
        );
        assert!(
            SplitFaceFeature::set_as_along_vector_split_type(
                &mut comp,
                id,
                profile.clone(),
                SplitFaceDirection::BRepEdge(edge(1))
            )
            .is_err()
        );
        assert!(SplitFaceFeature::set_as_closest_point_split_type(&mut comp, id, profile).is_err());
    }

    // -- The collections ----------------------------------------------------

    #[test]
    fn split_collections_item_count_name() {
        let mut comp = Component::new();
        let mut body_a = body_input();
        let mut body_b = body_input();
        let mut face_a = face_input();
        add_split_body(&mut comp, &mut body_a).unwrap();
        add_split_body(&mut comp, &mut body_b).unwrap();
        add_split_face(&mut comp, &mut face_a).unwrap();
        let bodies = SplitBodyFeatures::new(&comp);
        assert_eq!(bodies.count(), 2);
        assert_eq!(SplitFaceFeatures::new(&comp).count(), 1);
        assert!(bodies.item(2).is_err());
        assert!(bodies.item(0).is_ok());
        // The default names carry the per-class running numbers.
        assert_eq!(bodies.item(0).unwrap().feature().unwrap().name(), "Split1");
        assert_eq!(bodies.item(1).unwrap().feature().unwrap().name(), "Split2");
        assert_eq!(
            bodies
                .item_by_name("Split2")
                .unwrap()
                .feature()
                .unwrap()
                .name(),
            "Split2"
        );
        assert!(bodies.item_by_name("SplitFace1").is_none());
        assert_eq!(
            SplitFaceFeatures::new(&comp)
                .item_by_name("SplitFace1")
                .unwrap()
                .feature()
                .unwrap()
                .name(),
            "SplitFace1"
        );
    }

    // -- The class surface --------------------------------------------------

    #[test]
    fn split_feature_class_surface() {
        assert_eq!(FeatureClass::SplitBody.index(), 25);
        assert_eq!(FeatureClass::SplitFace.index(), 26);
        assert_eq!(
            FeatureClass::SplitBody.class_type(),
            "cw::fusion::SplitBodyFeature"
        );
        assert_eq!(
            FeatureClass::SplitFace.class_type(),
            "cw::fusion::SplitFaceFeature"
        );
        // Both carry nativeObject and createForAssemblyContext.
        assert!(FeatureClass::SplitBody.is_proxyable());
        assert!(FeatureClass::SplitFace.is_proxyable());
        // Neither class creates ModelParameters.
        assert!(FeatureClass::SplitBody.initial_parameter_roles().is_empty());
        assert!(FeatureClass::SplitFace.initial_parameter_roles().is_empty());
    }

    #[test]
    fn a_body_a_remove_has_removed_is_refused() {
        // §3.5: a removed body is absent from the end of its Remove onward.
        // SplitBody refuses it as a split body or as the tool, SplitFace as
        // the tool (code 3), and the gated setters refuse it; rolled back
        // before the Remove it is consumable again.
        let mut comp = Component::new();
        let gone = body(9);
        let gone_tool = SplitToolSource::Entity(SplitTool::BRepBody(gone));
        let remove = crate::direct_edit::add_remove(
            &mut comp,
            Some(crate::direct_edit::RemoveItem::Body(gone)),
        )
        .unwrap();

        let mut input = SplitBodyFeatures::create_input(vec![body(1), gone], body_source(), false);
        let err = add_split_body(&mut comp, &mut input).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        let mut input = SplitBodyFeatures::create_input(vec![body(1)], gone_tool.clone(), false);
        let err = add_split_body(&mut comp, &mut input).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        let mut input = SplitFaceFeatures::create_input(
            vec![face(1)],
            SplitToolSource::Collection(vec![
                SplitTool::BRepBody(body(1)),
                SplitTool::BRepBody(gone),
            ]),
            false,
        );
        let err = add_split_face(&mut comp, &mut input).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);

        let body_feature = add_split_body(&mut comp, &mut body_input()).unwrap();
        let face_feature = add_split_face(&mut comp, &mut face_input()).unwrap();
        comp.roll_to(body_feature).unwrap();
        let err =
            SplitBodyFeature::set_split_bodies(&mut comp, body_feature, vec![gone]).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        let err = SplitBodyFeature::set_splitting_tool(
            &mut comp,
            body_feature,
            Some(gone_tool.clone()),
            false,
        )
        .unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        comp.roll_to(face_feature).unwrap();
        let err =
            SplitFaceFeature::set_as_closest_point_split_type(&mut comp, face_feature, gone_tool)
                .unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);

        comp.roll_to(remove).unwrap();
        let mut input = SplitBodyFeatures::create_input(vec![gone], body_source(), false);
        assert!(add_split_body(&mut comp, &mut input).is_ok());
    }
}
