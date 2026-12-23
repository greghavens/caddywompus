// Copyright 2026 OpenCADD
// SPDX-License-Identifier: Apache-2.0
//
// Combine features (A-L §10) — the model layer of the API surface: the combine
// input factory and members (§10), the settled state a committed CombineFeature
// stores and the feature readback surface (the §10 member tables + the §28
// member listing).
//
// The behaviour modelled:
//
// - §10 (collection): `item`, `count`, `createInput(targetBody, toolBodies)`,
//   `add(input)`, `itemByName`. `createInput`: a null target body fails with
//   code 3, then a null tool collection with code 3; the input is built by the
//   constructor (operation 0 = Join, both flags false) and filled
//   through its own setters (a setter failure inside `createInput` reports
//   code 2 — unreachable on the raw path: the setters only fail on null, and
//   the nulls are checked first). `add`: a null input fails with code 3
//   (structural here: the typed reference); the request is built and executed
//   by the creation helper (undo label for creating a combine); a direct design gets
//   a direct combine request and a parametric design a parametric one; the
//   request copies target body, tool bodies, operation, keep-tools and
//   new-component flags; any failure inside, including a failed execution, is
//   code 2 (unlike circular pattern, whose failures come back as code 3 with
//   the status text). In a direct design `add` succeeds and returns null
//   without recording an error: `CombineFeature` does not exist in
//   non-parametric designs.
// - §10 (item/count/itemByName): `count` returns 0 in a non-parametric design
//   (the design-type check comes first and skips enumeration); in a parametric
//   design it is the number of combine features. `item(i)`: in a non-parametric
//   design the index check is skipped and null is returned for every index
//   without recording an error (settled round-3 verification; U-CB2 resolved);
//   in a parametric design an index ≥ count fails with code 3 (null plus last
//   error) and a valid index returns the feature. `itemByName` was not read —
//   the §24.7 general rule applies (null name code 3, structural here; an
//   unknown name returns null without an error).
// - §10 (input): `targetBody`/`toolBodies` from createInput (the setters
//   reject null with code 3); `operation` Join default — only Join, Cut and
//   Intersect are valid: U-CB1 settled, the input and feature setters reject
//   any value above 2 (NewBody 3, NewComponent 4) with code 3 and leave the
//   value unchanged; `isNewComponent` false (puts the result in a new
//   component; "not supported inside a base feature" — the edit state itself
//   is not modelled at this layer, the l.138 precedent); `isKeepToolBodies`
//   false; `targetBaseFeature` null.
// - §10 (feature): `targetBody`, `toolBodies`, `operation` get/set [RB];
//   `isNewComponent` get only; `isKeepToolBodies` get/set [RB on set].
// - §1.6 (gating): `CombineFeature.targetBody`/`toolBodies` are on the gated
//   getter list (the entity-list readers fail with code 3 outside the
//   roll-back); `CombineFeature.operation`/`isKeepToolBodies` are on the gated
//   edit list, and the §10 table marks `operation` get/set [RB] — the model
//   gates the operation getter too. `isNewComponent` and the `isKeepToolBodies`
//   getter carry no gate mark and read through.
// - §24.6/§24.2: no Combine parameter roles exist (§24.6 lists no Combine
//   roles; the §24.2 persisted combine layout carries only `booleanOperation`
//   and `toolBodiesDateRefs`) — the feature allocates no ModelParameters.
// - §10 records no targetBaseFeature check at `add` (the l.138 helper is not
//   cited for Combine, unlike the pipe and split lanes): the flag is copied
//   into the request and unchecked.
//
// Settled behavioural facts the model implements (all cited above):
//
// 1. The direct-design `add` returns null without a feature and without an
//    error: `add_combine` returns `Ok(None)` and the collections read 0/None
//    on a direct design (§10, U-CB2).
// 2. The parametric `add` failures are code 2 (`InternalValidation`), never
//    the code-3 status-text failures of the circular pattern (§10).
// 3. The operation range check (0..=2) runs on both the input and the feature
//    setters, after the gate on the feature side (U-CB1; §24.7's general rule:
//    edits run the roll-back gate first).
//
// 4. An empty (non-null) tool collection is accepted by `createInput`; `add`
//    rejects it with code 3 and creates no feature.
//
// Model-layer notes:
//
// - The input's `targetBody` has no null representation in the model layer
//   (the typed `BodyId`); the constructor's zero-init value is `BodyId(0)`.
//   The API's null target fails
//   `createInput` with code 3 — modelled by `create_input_raw`.
// - `isNewComponent` "not supported inside a base feature" is unmodelled: the
//   base-feature edit state is not modelled at this layer (the pipe/split
//   l.138 precedent), so the constraint has no surface to run on.

use crate::body_ops::{BodyOutcome, InputSnapshot, apply_outcome, boolean, lumps};
use crate::component::Component;
use crate::error::{FeatureError, record_feature_error};
use crate::extrude::FeatureOperations;
use crate::feature::{Feature, FeatureClass, FeatureHealthState, FeatureId};
use cw_brep::{BRepBody, BooleanType};
use cw_topology::BodyId;

// ---------------------------------------------------------------------------
// The combine input (§10)
// ---------------------------------------------------------------------------

/// The combine feature input (§10): the factory is
/// [`CombineFeatures::create_input`]; [`add_combine`] commits it.
///
/// Defaults (all settled, §10): operation Join (the constructor
/// sets operation 0 and both flags false); targetBody/toolBodies from
/// createInput (the typed default target is the zero-init `BodyId(0)` — the
/// API's null target fails `createInput` with code 3, `create_input_raw`);
/// isNewComponent false; isKeepToolBodies false; targetBaseFeature null.
#[derive(Clone, Debug)]
pub struct CombineFeatureInput {
    target_body: BodyId,
    tool_bodies: Vec<BodyId>,
    operation: FeatureOperations,
    is_new_component: bool,
    is_keep_tool_bodies: bool,
    target_base_feature: Option<FeatureId>,
}

impl Default for CombineFeatureInput {
    fn default() -> Self {
        Self {
            // The constructor zero-inits the fields (§10):
            // operation 0 = Join, both flags false. The target body comes from
            // createInput; BodyId(0) is the zero-init value.
            target_body: BodyId::new(0),
            tool_bodies: Vec::new(),
            operation: FeatureOperations::default(),
            is_new_component: false,
            is_keep_tool_bodies: false,
            target_base_feature: None,
        }
    }
}

impl CombineFeatureInput {
    /// A fresh input (the defaults above).
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// `targetBody` (§10): from createInput, the blank body.
    #[must_use]
    pub const fn target_body(&self) -> BodyId {
        self.target_body
    }

    /// `targetBody(value)` (§10): a null body fails with code 3 (§10).
    pub fn set_target_body(&mut self, body: Option<BodyId>) -> Result<(), FeatureError> {
        let Some(body) = body else {
            return Err(FeatureError::NullArgument("targetBody"));
        };
        self.target_body = body;
        Ok(())
    }

    /// `toolBodies` (§10): from createInput, the tool bodies.
    #[must_use]
    pub fn tool_bodies(&self) -> &[BodyId] {
        &self.tool_bodies
    }

    /// `toolBodies(value)` (§10): a null collection fails with code 3. An
    /// empty (non-null) collection is accepted here; `add` rejects it with
    /// code 3.
    pub fn set_tool_bodies(&mut self, bodies: Option<Vec<BodyId>>) -> Result<(), FeatureError> {
        let Some(bodies) = bodies else {
            return Err(FeatureError::NullArgument("toolBodies"));
        };
        self.tool_bodies = bodies;
        Ok(())
    }

    /// `operation` (§10): Join default; only Join, Cut and Intersect are
    /// valid (U-CB1).
    #[must_use]
    pub const fn operation(&self) -> FeatureOperations {
        self.operation
    }

    /// `operation(value)` (§10): the input setter rejects any value above 2
    /// (NewBody 3, NewComponent 4) with code 3 and leaves the value unchanged
    /// (U-CB1).
    pub const fn set_operation(
        &mut self,
        operation: FeatureOperations,
    ) -> Result<(), FeatureError> {
        if operation.api_value() > 2 {
            return Err(FeatureError::EnumOutOfRange("operation"));
        }
        self.operation = operation;
        Ok(())
    }

    /// `operation(value)` (§10) from the raw API integer: the shared range
    /// helper fails every value outside 0..=2 with code 3 (§24.7: `Combine`
    /// uses the below-3 helper).
    pub fn set_operation_raw(&mut self, operation: i32) -> Result<(), FeatureError> {
        if !(0..=2).contains(&operation) {
            return Err(FeatureError::EnumOutOfRange("operation"));
        }
        self.operation = FeatureOperations::from_api_value(operation)
            .unwrap_or(FeatureOperations::JoinFeatureOperation);
        Ok(())
    }

    /// `isNewComponent` (§10): false default; puts the result in a new
    /// component.
    #[must_use]
    pub const fn is_new_component(&self) -> bool {
        self.is_new_component
    }

    /// Sets the new-component flag.
    pub const fn set_is_new_component(&mut self, new_component: bool) {
        self.is_new_component = new_component;
    }

    /// `isKeepToolBodies` (§10): false default; keeps the tool bodies after
    /// combining.
    #[must_use]
    pub const fn is_keep_tool_bodies(&self) -> bool {
        self.is_keep_tool_bodies
    }

    /// Sets the keep-tool-bodies flag.
    pub const fn set_is_keep_tool_bodies(&mut self, keep: bool) {
        self.is_keep_tool_bodies = keep;
    }

    /// `targetBaseFeature` (§10): null default (§1.4's input list carries
    /// CombineFeatureInput).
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
// The committed combine state (§10)
// ---------------------------------------------------------------------------

/// The committed state a parametric CombineFeature stores (§10): the target
/// body, the tool bodies, the operation and the two flags. No ModelParameters
/// (§24.6 lists no Combine roles; §24.2's persisted combine layout carries
/// none).
#[derive(Clone, Debug)]
pub struct CombineState {
    target_body: BodyId,
    tool_bodies: Vec<BodyId>,
    operation: FeatureOperations,
    is_new_component: bool,
    is_keep_tool_bodies: bool,
    /// The target and tool geometry at the feature's timeline position.
    inputs: InputSnapshot,
}

impl CombineState {
    /// The state captured from the input at add.
    pub(crate) fn new(input: &CombineFeatureInput) -> Self {
        Self {
            target_body: input.target_body,
            tool_bodies: input.tool_bodies.clone(),
            operation: input.operation,
            is_new_component: input.is_new_component,
            is_keep_tool_bodies: input.is_keep_tool_bodies,
            inputs: InputSnapshot::default(),
        }
    }

    /// `targetBody()`: the stored target.
    #[must_use]
    pub const fn target_body(&self) -> BodyId {
        self.target_body
    }

    /// `targetBody(value)`: the typed setter (the gated feature setter runs
    /// the gate and the null check first).
    pub const fn set_target_body(&mut self, body: BodyId) {
        self.target_body = body;
    }

    /// `toolBodies()`: the stored collection.
    #[must_use]
    pub fn tool_bodies(&self) -> &[BodyId] {
        &self.tool_bodies
    }

    /// `toolBodies(value)`: the typed setter (the gated feature setter runs
    /// the gate and the null check first).
    pub fn set_tool_bodies(&mut self, bodies: Vec<BodyId>) {
        self.tool_bodies = bodies;
    }

    /// `operation()`: the stored operation.
    #[must_use]
    pub const fn operation(&self) -> FeatureOperations {
        self.operation
    }

    /// `operation(value)`: the typed setter (the gated feature setter runs
    /// the gate and the range check first).
    pub const fn set_operation(&mut self, operation: FeatureOperations) {
        self.operation = operation;
    }

    /// `isNewComponent()`: the stored flag.
    #[must_use]
    pub const fn is_new_component(&self) -> bool {
        self.is_new_component
    }

    /// `isKeepToolBodies()`: the stored flag.
    #[must_use]
    pub const fn is_keep_tool_bodies(&self) -> bool {
        self.is_keep_tool_bodies
    }

    /// The state-level keep-flag store (the gated feature setter runs the
    /// gate first).
    pub(crate) fn set_is_keep_tool_bodies(&mut self, keep: bool) {
        self.is_keep_tool_bodies = keep;
    }
}

// ---------------------------------------------------------------------------
// The combine feature (§10)
// ---------------------------------------------------------------------------

/// The `CombineFeature` readback surface (§10). Null readbacks (no stored
/// state) mark a non-parametric feature — but a combine feature never exists
/// on a direct design (§10: `add` returns null there), so the null paths are
/// unreachable through the collection.
#[derive(Clone, Copy, Debug)]
pub struct CombineFeature<'a> {
    comp: &'a Component,
    feature: FeatureId,
}

impl<'a> CombineFeature<'a> {
    /// The feature view of a component.
    #[must_use]
    pub const fn new(comp: &'a Component, feature: FeatureId) -> Self {
        Self { comp, feature }
    }

    /// The feature id.
    #[must_use]
    pub const fn id(&self) -> FeatureId {
        self.feature
    }

    fn state(&self) -> Result<&'a CombineState, FeatureError> {
        self.comp
            .combine_state(self.feature)
            .ok_or(FeatureError::EmptySlot)
    }

    /// `targetBody()` (§10): gated [RB] — §1.6 carries the entity-list
    /// getters; code 3 when the marker is not immediately before the feature.
    pub fn target_body(&self) -> Result<BodyId, FeatureError> {
        self.comp.rollback_state(self.feature).check()?;
        Ok(self.state()?.target_body())
    }

    /// `toolBodies()` (§10): gated [RB] — §1.6 carries the entity-list
    /// getters.
    pub fn tool_bodies(&self) -> Result<&'a [BodyId], FeatureError> {
        self.comp.rollback_state(self.feature).check()?;
        Ok(self.state()?.tool_bodies())
    }

    /// `operation()` (§10): gated — the §10 table marks the property get/set
    /// [RB].
    pub fn operation(&self) -> Result<FeatureOperations, FeatureError> {
        self.comp.rollback_state(self.feature).check()?;
        Ok(self.state()?.operation())
    }

    /// `isNewComponent()` (§10): get only, no gate mark. Null when
    /// non-parametric (no stored state) — unreachable through the collection.
    #[must_use]
    pub fn is_new_component(&self) -> Option<bool> {
        self.state().ok().map(CombineState::is_new_component)
    }

    /// `isKeepToolBodies()` (§10): the getter carries no gate mark ([RB on
    /// set] only). Null when non-parametric.
    #[must_use]
    pub fn is_keep_tool_bodies(&self) -> Option<bool> {
        self.state().ok().map(CombineState::is_keep_tool_bodies)
    }
}

// ---------------------------------------------------------------------------
// Gated feature edits (§10 [RB] members; §1.6's gate runs first)
// ---------------------------------------------------------------------------

impl<'a> CombineFeature<'a> {
    /// `targetBody(value)` (§10): gated (§1.6 — edits run the gate first),
    /// then the null check (code 3, §10).
    pub fn set_target_body(
        comp: &mut Component,
        feature: FeatureId,
        body: Option<BodyId>,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        let Some(body) = body else {
            return Err(FeatureError::NullArgument("targetBody"));
        };
        comp.check_body_inputs([&body])?;
        if let Some(state) = comp.combine_state_mut(feature) {
            state.set_target_body(body);
        }
        mark_recompute(comp, feature);
        Ok(())
    }

    /// `toolBodies(value)` (§10): gated, then the null check (code 3, §10).
    pub fn set_tool_bodies(
        comp: &mut Component,
        feature: FeatureId,
        bodies: Option<Vec<BodyId>>,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        let Some(bodies) = bodies else {
            return Err(FeatureError::NullArgument("toolBodies"));
        };
        comp.check_body_inputs(&bodies)?;
        if let Some(state) = comp.combine_state_mut(feature) {
            state.set_tool_bodies(bodies);
        }
        mark_recompute(comp, feature);
        Ok(())
    }

    /// `operation(value)` (§10): gated first (§1.6 — "the feature setter does
    /// the roll-back gate first ... then the same range check"), then the
    /// range check (code 3 above 2, U-CB1).
    pub fn set_operation(
        comp: &mut Component,
        feature: FeatureId,
        operation: FeatureOperations,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        if operation.api_value() > 2 {
            return Err(FeatureError::EnumOutOfRange("operation"));
        }
        if let Some(state) = comp.combine_state_mut(feature) {
            state.set_operation(operation);
        }
        mark_recompute(comp, feature);
        Ok(())
    }

    /// `operation(value)` (§10) from the raw API integer: the gate runs first,
    /// then the range check (code 3 outside 0..=2, U-CB1).
    pub fn set_operation_raw(
        comp: &mut Component,
        feature: FeatureId,
        operation: i32,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        if !(0..=2).contains(&operation) {
            return Err(FeatureError::EnumOutOfRange("operation"));
        }
        if let Some(state) = comp.combine_state_mut(feature) {
            state.set_operation(
                FeatureOperations::from_api_value(operation)
                    .unwrap_or(FeatureOperations::JoinFeatureOperation),
            );
        }
        mark_recompute(comp, feature);
        Ok(())
    }

    /// `isKeepToolBodies(value)` (§10): gated ([RB on set]).
    pub fn set_is_keep_tool_bodies(
        comp: &mut Component,
        feature: FeatureId,
        keep: bool,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        if let Some(state) = comp.combine_state_mut(feature) {
            state.set_is_keep_tool_bodies(keep);
        }
        mark_recompute(comp, feature);
        Ok(())
    }
}

fn mark_recompute(comp: &mut Component, id: FeatureId) {
    if let Some(f) = comp.feature_mut(id) {
        f.recompute_pending = true;
    }
    recompute_combine(comp, id);
}

/// Recomputes a combine after an edit (the marker sits before it, so its
/// inputs are the captured ones): the inputs are put back and the combine
/// runs again. A combine that no longer builds keeps its inputs and is
/// marked failed.
fn recompute_combine(comp: &mut Component, id: FeatureId) {
    let Some(state) = comp.combine_state(id).cloned() else {
        return;
    };
    if state.inputs.is_empty() {
        return;
    }
    state.inputs.restore(comp, id);
    let planned = plan_combine(
        &state.inputs,
        state.target_body,
        &state.tool_bodies,
        state.operation,
        state.is_keep_tool_bodies,
        state.is_new_component,
    );
    match planned {
        Ok(Some(outcome)) => {
            let _ = apply_outcome(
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

/// The status of a combine that leaves no body.
const NOTHING_LEFT: &str = "the combine leaves no body";

/// The combine compute: the target joined with every tool in turn, cut by
/// every tool in turn, or intersected with the union of the tools. A result
/// in disconnected pieces becomes one body per piece, the first keeping the
/// target's identity (with a new component, every piece is a new body there
/// and the target stays as it was). The tools are consumed unless kept.
/// `None` when a body has no registered geometry (the handle-only model).
///
/// # Errors
/// Code 3 when nothing is left (a cut that removes the whole target, an
/// intersection of bodies that share no volume); code 2 when the kernel
/// Boolean cannot handle the operands.
pub(crate) fn plan_combine(
    inputs: &InputSnapshot,
    target: BodyId,
    tools: &[BodyId],
    operation: FeatureOperations,
    keep_tools: bool,
    new_component: bool,
) -> Result<Option<BodyOutcome>, FeatureError> {
    let Some(target_geometry) = inputs.body(target) else {
        return Ok(None);
    };
    let tool_bodies: Vec<BodyId> = tools.iter().copied().filter(|t| *t != target).collect();
    let mut tool_geometry: Vec<&BRepBody> = Vec::with_capacity(tool_bodies.len());
    for t in &tool_bodies {
        match inputs.body(*t) {
            Some(g) => tool_geometry.push(g),
            None => return Ok(None),
        }
    }
    let nothing_left = || FeatureError::RequestFailed(NOTHING_LEFT);
    let result: BRepBody = match operation {
        FeatureOperations::CutFeatureOperation => {
            let mut acc = target_geometry.clone();
            for tool in &tool_geometry {
                acc = boolean(&acc, tool, BooleanType::Difference)?.ok_or_else(nothing_left)?;
            }
            acc
        }
        FeatureOperations::IntersectFeatureOperation => {
            let mut tools_union: Option<BRepBody> = None;
            for tool in &tool_geometry {
                tools_union = Some(match tools_union {
                    None => (*tool).clone(),
                    Some(acc) => {
                        boolean(&acc, tool, BooleanType::Union)?.ok_or_else(nothing_left)?
                    }
                });
            }
            match tools_union {
                None => target_geometry.clone(),
                Some(u) => boolean(target_geometry, &u, BooleanType::Intersection)?
                    .ok_or_else(nothing_left)?,
            }
        }
        _ => {
            let mut acc = target_geometry.clone();
            for tool in &tool_geometry {
                acc = boolean(&acc, tool, BooleanType::Union)?.ok_or_else(nothing_left)?;
            }
            acc
        }
    };
    let pieces = lumps(&result);
    let mut outcome = BodyOutcome {
        new_component,
        ..BodyOutcome::default()
    };
    for (i, piece) in pieces.into_iter().enumerate() {
        let id = (i == 0 && !new_component).then_some(target);
        outcome.bodies.push((id, piece));
    }
    if !keep_tools {
        outcome.removed = tool_bodies;
    }
    Ok(Some(outcome))
}

// ---------------------------------------------------------------------------
// The combine collection (§10)
// ---------------------------------------------------------------------------

/// The `CombineFeatures` collection view (§10): `item`, `count`, `createInput`,
/// `add`, `itemByName`.
#[derive(Clone, Copy, Debug)]
pub struct CombineFeatures<'a> {
    comp: &'a Component,
}

impl<'a> CombineFeatures<'a> {
    /// The collection view of a component.
    #[must_use]
    pub const fn new(comp: &'a Component) -> Self {
        Self { comp }
    }

    fn live_ids(&self) -> Vec<FeatureId> {
        self.comp
            .iter_creation_order()
            .filter(|f| f.class() == FeatureClass::Combine)
            .map(Feature::id)
            .collect()
    }

    /// `count` (§10): the live combine features. A direct design holds none
    /// (`add` returns null there), so the scan yields 0 — matching §10's
    /// design-type check that skips enumeration (U-CB2).
    #[must_use]
    pub fn count(&self) -> usize {
        self.live_ids().len()
    }

    /// `item(index)` (§10): in a non-parametric design the index check is
    /// skipped and null is returned for every index without recording an
    /// error; in a parametric design an index ≥ count fails with code 3 and a
    /// valid index returns the feature.
    pub fn item(&self, index: usize) -> Result<Option<CombineFeature<'a>>, FeatureError> {
        if !self.comp.is_parametric_component() {
            return Ok(None);
        }
        let Some(&id) = self.live_ids().get(index) else {
            return Err(FeatureError::BadIndex);
        };
        Ok(Some(CombineFeature::new(self.comp, id)))
    }

    /// `itemByName(name)` (§10: "was not read" — the §24.7 general rule): the
    /// live combine with the name, when there is one. A null name fails with
    /// code 3 (structural here: `&str`); an unknown name returns null without
    /// an error.
    #[must_use]
    pub fn item_by_name(&self, name: &str) -> Option<CombineFeature<'a>> {
        let id = self
            .live_ids()
            .into_iter()
            .find(|id| self.comp.feature(*id).is_some_and(|f| f.name() == name))?;
        Some(CombineFeature::new(self.comp, id))
    }

    /// §10 `createInput(targetBody, toolBodies)`: the input with the target
    /// body and the tool bodies stored.
    #[must_use]
    pub fn create_input(target_body: BodyId, tool_bodies: Vec<BodyId>) -> CombineFeatureInput {
        let mut input = CombineFeatureInput::new();
        input.target_body = target_body;
        input.tool_bodies = tool_bodies;
        input
    }

    /// §10 `createInput` from the raw API: a null target body fails with code
    /// 3, then a null tool collection with code 3. A setter failure inside
    /// `createInput` would report code 2; on this path the setters only fail
    /// on null, checked here first, so it is unreachable.
    pub fn create_input_raw(
        target_body: Option<BodyId>,
        tool_bodies: Option<Vec<BodyId>>,
    ) -> Result<CombineFeatureInput, FeatureError> {
        let Some(target_body) = target_body else {
            return Err(FeatureError::NullArgument("targetBody"));
        };
        let Some(tool_bodies) = tool_bodies else {
            return Err(FeatureError::NullArgument("toolBodies"));
        };
        Ok(CombineFeatures::create_input(target_body, tool_bodies))
    }

    /// §10 `add(input)`: commits the input (the official API takes the
    /// CombineFeatureInput object — `combines.add(combineInput)`). The return
    /// is `Option`: a direct design returns null (§10), a parametric design
    /// the feature id.
    pub fn add(
        comp: &mut Component,
        input: &mut CombineFeatureInput,
    ) -> Result<Option<FeatureId>, FeatureError> {
        add_combine(comp, input)
    }
}

// ---------------------------------------------------------------------------
// The creation routine (§10)
// ---------------------------------------------------------------------------

/// §10 `add(input)`: the failed calls are recorded into the last-error sink
/// (§24) before they are returned.
pub fn add_combine(
    comp: &mut Component,
    input: &mut CombineFeatureInput,
) -> Result<Option<FeatureId>, FeatureError> {
    match create_combine(comp, input) {
        Ok(id) => Ok(id),
        Err(err) => {
            record_feature_error(&err);
            Err(err)
        }
    }
}

/// The creation routine (§10): a direct design builds and executes the direct
/// combine request (the geometry is the compute layer's business) and creates
/// no feature — `CombineFeature` does not exist in non-parametric designs —
/// returning null without an error. A parametric design creates the parametric
/// feature; any failure inside is code 2 (§10). §10 records no targetBaseFeature
/// check at add and no ModelParameters (§24.6 lists no Combine roles).
fn create_combine(
    comp: &mut Component,
    input: &mut CombineFeatureInput,
) -> Result<Option<FeatureId>, FeatureError> {
    // The target base feature is checked before anything else, on direct and
    // parametric designs alike.
    if let Some(target) = input.target_base_feature {
        comp.check_target_base_feature(target)?;
        // Inside a base-feature edit the combine runs as a direct operation
        // and creates no timeline feature.
        return Ok(None);
    }
    if !comp.is_parametric_component() {
        return Ok(None);
    }
    // §3.5: a target or tool body an active Remove has removed is absent in
    // the current timeline state (code 3).
    comp.check_body_inputs(std::iter::once(&input.target_body).chain(&input.tool_bodies))?;
    // A combine needs at least one tool body (code 3).
    if input.tool_bodies.is_empty() {
        return Err(FeatureError::RequestFailed(
            "a combine needs at least one tool body",
        ));
    }

    // The combine runs as part of the creation: a combine that cannot be
    // built fails the add and leaves no feature behind.
    let mut state = CombineState::new(input);
    let mut bodies = vec![input.target_body];
    bodies.extend(input.tool_bodies.iter().copied());
    state.inputs = InputSnapshot::capture(comp, &bodies);
    let outcome = plan_combine(
        &state.inputs,
        state.target_body,
        &state.tool_bodies,
        state.operation,
        state.is_keep_tool_bodies,
        state.is_new_component,
    )
    .map_err(|err| match err {
        // The reference names the feature the add would have created.
        FeatureError::RequestFailed(NOTHING_LEFT) => comp.compute_failed(
            FeatureClass::Combine,
            "FEATURE_FAILED_TO_CREATE",
            "Failed to create feature",
        ),
        other => other,
    })?;

    let id = comp.add_feature_with_roles(FeatureClass::Combine, &[]);
    if comp.feature(id).is_none() {
        return Err(FeatureError::InternalValidation(
            "the fresh combine feature is not live",
        ));
    }

    // The state copies the request fields (§10: target body, tool bodies,
    // operation, keep-tools and new-component flags).
    comp.set_combine_state(id, state);
    if let Some(outcome) = outcome {
        apply_outcome(
            comp,
            id,
            outcome,
            FeatureHealthState::HealthyFeatureHealthState,
            String::new(),
        )?;
    }

    Ok(Some(id))
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;
    use crate::error::FeatureErrorCode;

    fn body(i: u32) -> BodyId {
        BodyId::new(i)
    }

    #[test]
    fn defaults_match_10() {
        let i = CombineFeatureInput::new();
        assert_eq!(i.operation(), FeatureOperations::JoinFeatureOperation);
        assert!(!i.is_new_component());
        assert!(!i.is_keep_tool_bodies());
        assert_eq!(i.target_base_feature(), None);
        assert!(i.tool_bodies().is_empty());
    }

    #[test]
    fn create_input_stores_target_and_tools() {
        let input = CombineFeatures::create_input(body(0), vec![body(1), body(2)]);
        assert_eq!(input.target_body(), body(0));
        assert_eq!(input.tool_bodies(), &[body(1), body(2)]);
        // The raw path: the null target fails first (code 3), then the null
        // collection (§10).
        let err = CombineFeatures::create_input_raw(None, None).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        let err = CombineFeatures::create_input_raw(None, Some(vec![body(1)])).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        let err = CombineFeatures::create_input_raw(Some(body(0)), None).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        let input = CombineFeatures::create_input_raw(Some(body(0)), Some(vec![body(1)])).unwrap();
        assert_eq!(input.target_body(), body(0));
    }

    #[test]
    fn operation_setter_rejects_above_2() {
        // U-CB1: the input setter rejects any value above 2 with code 3 and
        // leaves the value unchanged.
        let mut i = CombineFeatureInput::new();
        let err = i
            .set_operation(FeatureOperations::NewBodyFeatureOperation)
            .unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(i.operation(), FeatureOperations::JoinFeatureOperation);
        i.set_operation(FeatureOperations::IntersectFeatureOperation)
            .unwrap();
        assert_eq!(i.operation(), FeatureOperations::IntersectFeatureOperation);

        // The raw setter: every value outside 0..=2 fails with code 3.
        i.set_operation_raw(1).unwrap();
        assert_eq!(i.operation(), FeatureOperations::CutFeatureOperation);
        for bad in [3, 4, 5, -1, i32::MAX] {
            let err = i.set_operation_raw(bad).unwrap_err();
            assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        }
        assert_eq!(i.operation(), FeatureOperations::CutFeatureOperation);
    }

    #[test]
    fn add_defaults_name_and_collection() {
        let mut comp = Component::new();
        let mut input = CombineFeatures::create_input(body(0), vec![body(1)]);
        let id = add_combine(&mut comp, &mut input).unwrap().unwrap();
        // The per-class running number (§23.3: the key FeatureCombine is
        // settled; the model's display value is "Combine").
        assert_eq!(comp.feature(id).unwrap().name(), "Combine1");
        let combines = CombineFeatures::new(&comp);
        assert_eq!(combines.count(), 1);
        assert_eq!(combines.item(0).unwrap().unwrap().id(), id);
        assert!(combines.item(1).is_err());
        assert_eq!(
            combines.item_by_name("Combine1").map(|f| f.id()).unwrap(),
            id
        );
        assert!(combines.item_by_name("Combine2").is_none());
        // No parameters (§24.6 lists no Combine roles).
        assert!(comp.feature(id).unwrap().parameters().is_empty());
    }

    #[test]
    fn feature_readers_gating() {
        let mut comp = Component::new();
        let mut input = CombineFeatures::create_input(body(0), vec![body(1), body(2)]);
        let id = add_combine(&mut comp, &mut input).unwrap().unwrap();
        // Without the roll-back: the [RB] readers fail with code 3.
        let feature = CombineFeatures::new(&comp).item(0).unwrap().unwrap();
        assert!(feature.target_body().is_err());
        assert!(feature.tool_bodies().is_err());
        assert!(feature.operation().is_err());
        // The ungated getters read through.
        assert_eq!(feature.is_new_component(), Some(false));
        assert_eq!(feature.is_keep_tool_bodies(), Some(false));
        // With the marker immediately before the feature: the readers pass.
        comp.roll_to(id).unwrap();
        let feature = CombineFeatures::new(&comp).item(0).unwrap().unwrap();
        assert_eq!(feature.target_body().unwrap(), body(0));
        assert_eq!(feature.tool_bodies().unwrap(), &[body(1), body(2)]);
        assert_eq!(
            feature.operation().unwrap(),
            FeatureOperations::JoinFeatureOperation
        );
    }

    #[test]
    fn feature_setters_gated() {
        let mut comp = Component::new();
        let mut input = CombineFeatures::create_input(body(0), vec![body(1)]);
        let id = add_combine(&mut comp, &mut input).unwrap().unwrap();
        // Without the roll-back: every [RB] setter fails with code 3.
        let err =
            CombineFeature::set_operation(&mut comp, id, FeatureOperations::CutFeatureOperation)
                .unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        let err = CombineFeature::set_target_body(&mut comp, id, Some(body(5))).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        let err = CombineFeature::set_is_keep_tool_bodies(&mut comp, id, true).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        // With the roll-back: the setters store.
        comp.roll_to(id).unwrap();
        CombineFeature::set_operation(&mut comp, id, FeatureOperations::CutFeatureOperation)
            .unwrap();
        // The feature setter runs the gate first, then the range check
        // (U-CB1).
        let err = CombineFeature::set_operation(
            &mut comp,
            id,
            FeatureOperations::NewComponentFeatureOperation,
        )
        .unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        // The null checks run after the gate.
        let err = CombineFeature::set_target_body(&mut comp, id, None).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        let err = CombineFeature::set_tool_bodies(&mut comp, id, None).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        CombineFeature::set_target_body(&mut comp, id, Some(body(5))).unwrap();
        CombineFeature::set_is_keep_tool_bodies(&mut comp, id, true).unwrap();
        let feature = CombineFeatures::new(&comp).item(0).unwrap().unwrap();
        assert_eq!(
            feature.operation().unwrap(),
            FeatureOperations::CutFeatureOperation
        );
        assert_eq!(feature.target_body().unwrap(), body(5));
        assert_eq!(feature.is_keep_tool_bodies(), Some(true));
    }

    #[test]
    fn direct_design_add_returns_null() {
        // §10: CombineFeature does not exist in non-parametric designs; add
        // succeeds and returns null without recording an error; count is 0 and
        // item returns null for every index without an error (U-CB2).
        let mut comp = Component::new_direct();
        let mut input = CombineFeatures::create_input(body(0), vec![body(1)]);
        let result = add_combine(&mut comp, &mut input);
        assert_eq!(result.unwrap(), None);
        assert_eq!(comp.iter_creation_order().count(), 0);
        let combines = CombineFeatures::new(&comp);
        assert_eq!(combines.count(), 0);
        assert_eq!(combines.item(0).unwrap().map(|f| f.id()), None);
        assert_eq!(combines.item(100).unwrap().map(|f| f.id()), None);
        assert!(combines.item_by_name("Combine1").is_none());
    }

    #[test]
    fn state_cleared_on_delete() {
        let mut comp = Component::new();
        let mut input = CombineFeatures::create_input(body(0), vec![body(1)]);
        let id = add_combine(&mut comp, &mut input).unwrap().unwrap();
        assert!(comp.combine_state(id).is_some());
        assert!(comp.delete_me(id).unwrap());
        assert!(comp.combine_state(id).is_none());
        assert_eq!(CombineFeatures::new(&comp).count(), 0);
    }

    #[test]
    fn a_body_a_remove_has_removed_is_refused() {
        // §3.5: a removed body is absent from the end of its Remove onward.
        // add refuses it as the target or a tool (code 3, recorded), and the
        // gated setters refuse it too; rolled back before the Remove it is
        // consumable again.
        let mut comp = Component::new();
        let gone = body(9);
        let remove = crate::direct_edit::add_remove(
            &mut comp,
            Some(crate::direct_edit::RemoveItem::Body(gone)),
        )
        .unwrap();
        for mut input in [
            CombineFeatures::create_input(gone, vec![body(1)]),
            CombineFeatures::create_input(body(0), vec![body(1), gone]),
        ] {
            crate::error::clear_last_error();
            let err = add_combine(&mut comp, &mut input).unwrap_err();
            assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
            assert_eq!(
                crate::error::get_last_error().code(),
                FeatureErrorCode::BadApiCallError
            );
        }
        let mut input = CombineFeatures::create_input(body(0), vec![body(1)]);
        let id = add_combine(&mut comp, &mut input).unwrap().unwrap();
        comp.roll_to(id).unwrap();
        let err = CombineFeature::set_target_body(&mut comp, id, Some(gone)).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        let err = CombineFeature::set_tool_bodies(&mut comp, id, Some(vec![gone])).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);

        comp.roll_to(remove).unwrap();
        let mut input = CombineFeatures::create_input(gone, vec![body(1)]);
        assert!(add_combine(&mut comp, &mut input).unwrap().is_some());
    }
}
