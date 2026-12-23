//! `trim.rs`: the trim family model (M-Z §17.1).
//!
//! `TrimFeatures` / `TrimFeature` / `TrimFeatureInput` (M-Z §17.1). The
//! settled contracts:
//!
//! - The tool (`trimTool`, RW on the input and the feature) can be a patch
//!   body, a BRep face, a ConstructionPlane or a sketch curve (§17.1).
//! - **Transaction rules** (§17.1, measured in §22.1 items 28/55):
//!   `createInput` partly computes the trim so it can list the candidate
//!   cells — it **opens a trim-feature transaction** and computes the cells
//!   eagerly (unlike the boundary-fill input, whose generation is lazy).
//!   A successful `add` commits. With no cell selected, the creation helper
//!   raises code 3 before the final execution step and the input
//!   remains usable (the transaction stays open; select and retry on the same
//!   input — §22.1 item 55). An explicit `cancel()` discards the preview; two
//!   successive cancels return true (§22.1 item 28).
//! - The input `trimTool` setter: a null or unusable value
//!   fails with code 3; otherwise the tool is replaced and the cell
//!   computation routine runs again, so `bRepCells` read
//!   afterwards reflects the new tool. Changing the tool resets the cell
//!   selections (§22.1: two cells start unselected; select the first, change
//!   the tool, both new cells are unselected).
//! - Trim reuses the boundary-fill [`BRepCell`] class (A-L §15.3, §17.1) but
//!   the selection semantics invert: a **selected** cell is **removed** by
//!   trim (boundary fill retains selected cells).
//! - Feature-side gates (§21.1d): `applyCellChanges` and the
//!   `trimTool` setter. `bRepCells` is **not** listed — per the
//!   §21.1d preamble a member of the area that is not listed runs no roll-back
//!   check at the API layer, whatever its header says (the §17.1 "only valid
//!   with the timeline rolled to just before the feature" note is a data
//!   validity note, not an API check). `set_cell_selected` is likewise not
//!   gated.
//! - `applyCellChanges` with nothing pending is **not** a failure site for trim
//!   (§24.7 is silent; the boundary-fill analog is a settled throw — A-L
//!   CF-61). The model commits and returns true (UNCERTAIN CF-186).
//! - The family allocates **no** role parameters (§21.2: the persisted
//!   trim feature carries `faceTrackers`/`toolBodyDR` data fields,
//!   no role fields; §24.6 is silent — UNCERTAIN register item for the §17
//!   families), so there are no ModelParameters and no initial roles.
//! - Line-138 target-base-feature check (§1.4): Trim is **not** in the family
//!   list, so `add` runs no such step; the input's `targetBaseFeature` is
//!   store-only.
//! - The cell geometry is the compute layer's sheet-trim request
//!   (§21.2: blank/tool bodies, cell groups, all groups marked for removal); at
//!   this layer the cells are a placeholder — the tool yields one cell
//!   bounded by that tool (UNCERTAIN CF-185, the CF-59 boundary-fill shape).
//! - The default-name key is provisional (`FeatureTrim` / display name
//!   "Trim", Revolve precedent — UNCERTAIN CF-184); the instantiated timeline
//!   names carry the per-class running number ("Trim1", ...).
//! - The creation path (§21.2a) builds a parametric request in a parametric
//!   design and a direct one otherwise (§21.2).

use cw_topology::{BodyId, FaceId};

use crate::component::Component;
use crate::error::{FeatureError, record_feature_error};
use crate::extent::PlaneId;
use crate::feature::{Feature, FeatureClass, FeatureId};
use crate::loft::SketchCurveId;

// ---------------------------------------------------------------------------
// The tool (§17.1)
// ---------------------------------------------------------------------------

/// A `trimTool` (§17.1): a patch body, a BRep face, a ConstructionPlane or a
/// sketch curve.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum TrimTool {
    /// A patch body (a surface BRep body).
    PatchBody(BodyId),
    /// A BRep face.
    BRepFace(FaceId),
    /// A construction plane.
    ConstructionPlane(PlaneId),
    /// A sketch curve.
    SketchCurve(SketchCurveId),
}

// ---------------------------------------------------------------------------
// The trim transaction (§17.1)
// ---------------------------------------------------------------------------

/// The state of the trim-feature transaction (§17.1): `createInput` opens
/// it, a successful `add` commits it, `cancel()` (and destruction of a still
/// open input) discards it. Mirrors the boundary-fill sculpt request
/// (A-L §15.1) with the trim transaction semantics of §17.1.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TrimRequest {
    /// No live transaction: the preview was cancelled, committed or the
    /// input was destroyed.
    None,
    /// A live transaction: `createInput` computed the candidate cells and
    /// opened the transaction.
    Open,
    /// The transaction was committed by `add`.
    Committed,
}

// ---------------------------------------------------------------------------
// The candidate-cell collection (§17.1, A-L §15.3)
// ---------------------------------------------------------------------------

/// The source a [`TrimBRepCells`] wrapper reads. The trim cells are computed
/// eagerly by `createInput` (§17.1) — there is no lazy generation path like
/// the boundary-fill input's — and `cancel()` discards them with the open
/// transaction (UNCERTAIN CF-187).
#[derive(Debug)]
enum TrimBRepCellsSource<'a> {
    /// The input side (§17.1): the eagerly computed candidate cells.
    Input(&'a mut TrimFeatureInput),
    /// The feature side: the committed cells of a feature. The §17.1
    /// readback is valid only with the marker immediately before the feature
    /// (a data validity note — §21.1d lists no gate for this member).
    Feature {
        comp: &'a Component,
        feature: FeatureId,
    },
}

/// `BRepCells` for trim (§17.1): `item(index)`, `count`, and the in-place
/// selection edit. The class serves the input and the feature like the
/// boundary-fill [`crate::boundary_fill::BRepCells`], but trim gets its own
/// wrapper because the boundary-fill source is hardwired to the boundary-fill
/// input (there is no `itemByName` — the sub-collection pattern, §1.2).
#[derive(Debug)]
pub struct TrimBRepCells<'a> {
    source: TrimBRepCellsSource<'a>,
}

impl<'a> TrimBRepCells<'a> {
    pub(crate) fn for_input(input: &'a mut TrimFeatureInput) -> Self {
        Self {
            source: TrimBRepCellsSource::Input(input),
        }
    }

    pub(crate) fn for_feature(comp: &'a Component, feature: FeatureId) -> Self {
        Self {
            source: TrimBRepCellsSource::Feature { comp, feature },
        }
    }

    /// `count` (§17.1): the candidate cells of the input (zero after
    /// `cancel()` discarded the preview) or the committed cells of the
    /// feature.
    pub fn count(&mut self) -> usize {
        match &self.source {
            TrimBRepCellsSource::Input(input) => input.cells.as_ref().map_or(0, Vec::len),
            TrimBRepCellsSource::Feature { comp, feature } => comp
                .trim_state(*feature)
                .map_or(0, |state| state.cells().len()),
        }
    }

    /// `item(index)` (§17.1): an index at or above `count` fails with code 3.
    pub fn item(
        &mut self,
        index: usize,
    ) -> Result<crate::boundary_fill::BRepCell<TrimTool>, FeatureError> {
        let count = self.count();
        if index >= count {
            return Err(FeatureError::BadIndex);
        }
        match &self.source {
            TrimBRepCellsSource::Input(input) => input
                .cells
                .as_ref()
                .and_then(|cells| cells.get(index))
                .cloned()
                .ok_or(FeatureError::BadIndex),
            TrimBRepCellsSource::Feature { comp, feature } => comp
                .trim_state(*feature)
                .and_then(|state| state.cells().get(index).cloned())
                .ok_or(FeatureError::BadIndex),
        }
    }

    /// The in-place selection edit the API makes through `BRepCell.isSelected`
    /// (input side): mark the cells to trim away (§17.1). The feature-side
    /// cells are edited through [`TrimFeature::set_cell_selected`], which goes
    /// through the component. An index out of range fails with code 3.
    pub fn set_selected(&mut self, index: usize, selected: bool) -> Result<(), FeatureError> {
        if let TrimBRepCellsSource::Input(input) = &mut self.source {
            let Some(cells) = input.cells.as_mut() else {
                // No live preview (cancelled before any selection): nothing to
                // edit — code 3, the same shape as the out-of-range index.
                return Err(FeatureError::BadIndex);
            };
            let Some(cell) = cells.get_mut(index) else {
                return Err(FeatureError::BadIndex);
            };
            cell.set_selected(selected);
            return Ok(());
        }
        Err(FeatureError::InternalValidation(
            "feature-side cells are edited through TrimFeature::set_cell_selected",
        ))
    }
}

// ---------------------------------------------------------------------------
// TrimFeatureInput (§17.1)
// ---------------------------------------------------------------------------

/// `TrimFeatureInput` (§17.1): the transaction opens at `createInput` and the
/// cells are computed eagerly there (the §17.1 transaction rules); the
/// `trimTool` setter replaces the tool and re-runs the cell computation
/// (the recompute), resetting the selections.
#[derive(Clone, Debug)]
pub struct TrimFeatureInput {
    /// `trimTool` (§17.1): the tool the candidate cells are computed from.
    trim_tool: TrimTool,
    /// The eagerly computed candidate cells (§17.1): `None` once
    /// `cancel()` discarded the preview.
    cells: Option<Vec<crate::boundary_fill::BRepCell<TrimTool>>>,
    /// The trim transaction (§17.1).
    request: TrimRequest,
    /// `targetBaseFeature` (§17.1): null by default; store-only — Trim is not
    /// in the line-138 target-base-feature check list (§1.4).
    target_base_feature: Option<FeatureId>,
}

impl TrimFeatureInput {
    /// `trimTool()` (§17.1): the stored tool.
    #[must_use]
    pub const fn trim_tool(&self) -> TrimTool {
        self.trim_tool
    }

    /// `trimTool(value)` (§17.1): a null value fails with code 3; otherwise the
    /// tool is replaced and the cell computation routine runs again,
    /// so `bRepCells` read afterwards
    /// reflects the new tool. The recompute produces fresh unselected cells —
    /// the selection reset §22.1 measured for a tool change.
    pub fn set_trim_tool(&mut self, tool: Option<TrimTool>) -> Result<(), FeatureError> {
        let Some(tool) = tool else {
            return Err(FeatureError::NullArgument("trimTool"));
        };
        self.trim_tool = tool;
        self.recompute_cells();
        Ok(())
    }

    /// `cancel()` (§17.1): discards the preview — the open transaction and the
    /// provisional cells are released and the original sheet and timeline stay
    /// intact (§22.1: two successive cancels return true; the return is true
    /// even without a live transaction).
    pub fn cancel(&mut self) -> bool {
        if matches!(self.request, TrimRequest::Open) {
            self.request = TrimRequest::None;
            self.cells = None;
        }
        true
    }

    /// `bRepCells()` (§17.1): the candidate cells computed from the tool. Mark
    /// the cells to trim away.
    pub fn b_rep_cells(&mut self) -> TrimBRepCells<'_> {
        TrimBRepCells::for_input(self)
    }

    /// `targetBaseFeature()` (§17.1): null by default; store-only (§1.4: Trim
    /// runs no target-base-feature check at `add`).
    #[must_use]
    pub const fn target_base_feature(&self) -> Option<FeatureId> {
        self.target_base_feature
    }

    /// `targetBaseFeature(value)` (§17.1): stores the reference; null is the
    /// default read-back.
    pub const fn set_target_base_feature(&mut self, feature: Option<FeatureId>) -> bool {
        self.target_base_feature = feature;
        true
    }

    /// The transaction state (§17.1): diagnostics and tests.
    #[must_use]
    pub const fn request(&self) -> TrimRequest {
        self.request
    }

    /// The stored cells after the eager computation; `None` after `cancel()`
    /// discarded the preview.
    #[must_use]
    pub fn cells(&self) -> Option<&[crate::boundary_fill::BRepCell<TrimTool>]> {
        self.cells.as_deref()
    }

    /// The cell computation routine (§17.1): the placeholder of
    /// the compute layer's sheet-trim request (§21.2) — the tool yields
    /// one cell bounded by that tool, unselected (UNCERTAIN CF-185, the CF-59
    /// boundary-fill shape).
    fn recompute_cells(&mut self) {
        self.cells = Some(vec![crate::boundary_fill::BRepCell::new(vec![
            self.trim_tool,
        ])]);
    }
}

impl Drop for TrimFeatureInput {
    /// §17.1: destruction releases the provisional state — a still-open
    /// transaction is discarded (the next undo reverts the preceding committed
    /// action, the original sheet and timeline intact). A committed or already
    /// cancelled transaction stays as it is.
    fn drop(&mut self) {
        if matches!(self.request, TrimRequest::Open) {
            self.request = TrimRequest::None;
        }
    }
}

// ---------------------------------------------------------------------------
// TrimState (the §6.3 state pattern)
// ---------------------------------------------------------------------------

/// The stored state of a parametric trim feature (M-Z §17.1). Direct features
/// carry no state (§6.3): their state readbacks return null. The family
/// allocates no role parameters (§21.2: the persisted trim feature
/// carries data fields, no role fields), so the state carries no parameter ids
/// (the boundary-fill state shape).
#[derive(Clone, Debug)]
pub struct TrimState {
    trim_tool: TrimTool,
    /// The committed cells with their selections: a selected cell is removed
    /// by the trim (§17.1).
    cells: Vec<crate::boundary_fill::BRepCell<TrimTool>>,
    /// Selection edits since the last `applyCellChanges` commit (§17.1).
    selections_pending: bool,
}

impl TrimState {
    pub(crate) fn new(input: &TrimFeatureInput) -> Self {
        Self {
            trim_tool: input.trim_tool,
            cells: input.cells.clone().unwrap_or_default(),
            selections_pending: false,
        }
    }

    /// The stored tool.
    #[must_use]
    pub const fn trim_tool(&self) -> TrimTool {
        self.trim_tool
    }

    /// The committed cells with their selections (§17.1).
    #[must_use]
    pub fn cells(&self) -> &[crate::boundary_fill::BRepCell<TrimTool>] {
        &self.cells
    }

    /// Whether selection edits are pending the `applyCellChanges` commit
    /// (§17.1).
    #[must_use]
    pub const fn selections_pending(&self) -> bool {
        self.selections_pending
    }

    /// §17.1: the feature-side `trimTool` setter replaces the stored tool.
    /// The committed cells and selections stay (the recompute that follows the
    /// edit is the compute layer's — UNCERTAIN register item for the
    /// setter's aftermath).
    pub(crate) const fn set_trim_tool(&mut self, tool: TrimTool) {
        self.trim_tool = tool;
    }

    /// The selection edit (§17.1): index out of range fails with code 3; the
    /// edit stays pending until `applyCellChanges` commits it.
    pub(crate) fn mark_selection(
        &mut self,
        index: usize,
        selected: bool,
    ) -> Result<(), FeatureError> {
        let cell = self.cells.get_mut(index).ok_or(FeatureError::BadIndex)?;
        cell.set_selected(selected);
        self.selections_pending = true;
        Ok(())
    }

    pub(crate) fn commit_selections(&mut self) {
        self.selections_pending = false;
    }
}

// ---------------------------------------------------------------------------
// TrimFeature (§17.1)
// ---------------------------------------------------------------------------

/// `TrimFeature` (§17.1): the feature-side handle. The gated setters
/// (§21.1d: `trimTool`, `applyCellChanges`) run the
/// shared roll-back gate (§1.6) first; the read paths and
/// [`TrimFeature::set_cell_selected`] run no gate (§21.1d lists none).
#[derive(Clone, Copy, Debug)]
pub struct TrimFeature<'a> {
    comp: &'a Component,
    feature: FeatureId,
}

impl<'a> TrimFeature<'a> {
    pub(crate) const fn new(comp: &'a Component, feature: FeatureId) -> Self {
        Self { comp, feature }
    }

    /// The feature id.
    #[must_use]
    pub const fn id(&self) -> FeatureId {
        self.feature
    }

    fn state(&self) -> Result<&'a TrimState, FeatureError> {
        self.comp
            .trim_state(self.feature)
            .ok_or(FeatureError::EmptySlot)
    }

    /// `trimTool()` (§17.1): the stored tool. The read path is ungated —
    /// §21.1d lists the `trimTool` setter only.
    #[must_use]
    pub fn trim_tool(&self) -> Option<TrimTool> {
        self.state().ok().map(TrimState::trim_tool)
    }

    /// `bRepCells()` (§17.1): the committed cells. Valid only with the
    /// timeline rolled to just before the feature (§17.1 data validity note),
    /// but **ungated** — §21.1d lists no gate for this member, and its
    /// preamble settles that a member not listed runs no roll-back check at
    /// the API layer. After changing `isSelected` on cells, call
    /// [`TrimFeature::apply_cell_changes`].
    pub fn b_rep_cells(&self) -> Result<TrimBRepCells<'a>, FeatureError> {
        self.state()?;
        Ok(TrimBRepCells::for_feature(self.comp, self.feature))
    }

    /// The cell-selection edit the API makes through `BRepCell.isSelected`
    /// (§17.1): mark the cells to trim away. Not roll-back gated (§21.1d
    /// lists neither this member nor the `bRepCells` read). The edit stays
    /// pending until [`TrimFeature::apply_cell_changes`] commits it. Index out
    /// of range fails with code 3.
    pub fn set_cell_selected(
        comp: &mut Component,
        feature: FeatureId,
        index: usize,
        selected: bool,
    ) -> Result<(), FeatureError> {
        let Some(state) = comp.trim_state_mut(feature) else {
            return Err(FeatureError::EmptySlot);
        };
        state.mark_selection(index, selected)
    }

    /// `trimTool(value)` (§17.1) [RB]: replaces the stored
    /// tool and marks the feature for recompute; the committed cells and
    /// selections stay until the recompute runs (the recompute is the compute
    /// layer's — UNCERTAIN register item for the setter's aftermath).
    pub fn set_trim_tool(
        comp: &mut Component,
        feature: FeatureId,
        tool: TrimTool,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        if let TrimTool::PatchBody(body) = tool {
            comp.check_body_inputs([&body])?;
        }
        if let Some(state) = comp.trim_state_mut(feature) {
            state.set_trim_tool(tool);
        }
        mark_recompute(comp, feature);
        Ok(())
    }

    /// `applyCellChanges()` (§17.1): commits cell-selection edits to the
    /// feature. Gated. **Nothing pending is not a failure site for
    /// trim** — §24.7 is silent and the boundary-fill analog (a settled throw,
    /// A-L CF-61) has no trim counterpart; the model commits and returns true
    /// (UNCERTAIN CF-186).
    pub fn apply_cell_changes(
        comp: &mut Component,
        feature: FeatureId,
    ) -> Result<bool, FeatureError> {
        comp.rollback_state(feature).check()?;
        let Some(state) = comp.trim_state_mut(feature) else {
            return Err(FeatureError::EmptySlot);
        };
        state.commit_selections();
        Ok(true)
    }
}

// ---------------------------------------------------------------------------
// TrimFeatures (§17.1)
// ---------------------------------------------------------------------------

/// `TrimFeatures` (§17.1): the typed collection of trim features. Creation is
/// through the [`add_trim`] associated function taking `&mut Component` (the
/// boundary-fill pattern); failed calls are recorded into the last-error sink
/// (§24).
#[derive(Clone, Copy, Debug)]
pub struct TrimFeatures<'a> {
    comp: &'a Component,
}

impl<'a> TrimFeatures<'a> {
    /// The collection view of a component.
    #[must_use]
    pub const fn new(comp: &'a Component) -> Self {
        Self { comp }
    }

    /// The trim features in creation order (§17.1).
    fn live_ids(&self) -> Vec<FeatureId> {
        self.comp
            .iter_creation_order()
            .filter(|f| f.class() == FeatureClass::Trim)
            .map(Feature::id)
            .collect()
    }

    /// `item(index)`: index out of range → code 3, a dead slot → code 2 (§1.2).
    pub fn item(&self, index: usize) -> Result<TrimFeature<'a>, FeatureError> {
        let Some(&id) = self.live_ids().get(index) else {
            return Err(FeatureError::BadIndex);
        };
        Ok(TrimFeature::new(self.comp, id))
    }

    /// `count`: the live trim features.
    #[must_use]
    pub fn count(&self) -> usize {
        self.live_ids().len()
    }

    /// `itemByName(name)`: an unknown name is `None` without error (§1.2).
    #[must_use]
    pub fn item_by_name(&self, name: &str) -> Option<TrimFeature<'a>> {
        let id = self
            .live_ids()
            .into_iter()
            .find(|id| self.comp.feature(*id).is_some_and(|f| f.name() == name))?;
        Some(TrimFeature::new(self.comp, id))
    }

    /// §17.1 `createInput(trimTool)`: the input with the tool stored; the
    /// transaction opens and the candidate cells are computed eagerly (the
    /// §17.1 transaction rules).
    pub fn create_input(tool: TrimTool) -> TrimFeatureInput {
        let mut input = TrimFeatureInput {
            trim_tool: tool,
            cells: None,
            request: TrimRequest::None,
            target_base_feature: None,
        };
        input.recompute_cells();
        input.request = TrimRequest::Open;
        input
    }

    /// §17.1 `createInput(trimTool)` from the raw API: a null tool fails with
    /// code 3 (§17.1: "a null or unusable value fails with code 3").
    pub fn create_input_raw(tool: Option<TrimTool>) -> Result<TrimFeatureInput, FeatureError> {
        let Some(tool) = tool else {
            return Err(FeatureError::NullArgument("trimTool"));
        };
        Ok(TrimFeatures::create_input(tool))
    }

    /// §17.1 `add(input)`: commits the open transaction and creates the
    /// feature. The signature takes `&mut` for the commit state (the
    /// boundary-fill `add` shape).
    pub fn add(
        comp: &mut Component,
        input: &mut TrimFeatureInput,
    ) -> Result<FeatureId, FeatureError> {
        add_trim(comp, input)
    }
}

// ---------------------------------------------------------------------------
// The creation routine (§17.1)
// ---------------------------------------------------------------------------

/// §17.1 `add(input)`: the failed calls are recorded into the last-error sink
/// (§24) before they are returned.
pub fn add_trim(
    comp: &mut Component,
    input: &mut TrimFeatureInput,
) -> Result<FeatureId, FeatureError> {
    match create_trim(comp, input) {
        Ok(id) => {
            // The commit (§17.1): the transaction is committed; the input
            // keeps the committed state.
            input.request = TrimRequest::Committed;
            Ok(id)
        }
        Err(err) => {
            record_feature_error(&err);
            Err(err)
        }
    }
}

/// The creation checks and the feature creation (§17.1): the input must hold
/// a selected cell — with no cell selected the creation helper
/// raises code 3 **before the final execution step** and the input remains
/// usable (the transaction stays open; select and retry on the same input,
/// §22.1 item 55). Trim is not in the line-138 target-base-feature check
/// list (§1.4), so `add` runs no such step.
fn create_trim(comp: &mut Component, input: &TrimFeatureInput) -> Result<FeatureId, FeatureError> {
    let has_selection = input
        .cells
        .as_deref()
        .is_some_and(|cells| cells.iter().any(|cell| cell.is_selected()));
    if !has_selection {
        return Err(FeatureError::RequestFailed(
            "trim add without a selected cell",
        ));
    }
    // §3.5: a patch-body tool an active Remove has removed is absent
    // (code 3).
    if let TrimTool::PatchBody(body) = input.trim_tool {
        comp.check_body_inputs([&body])?;
    }
    // The persisted trim feature (§21.2)
    // carries no §24.6 role parameters.
    let id = comp.add_feature(FeatureClass::Trim);
    // The state is stored on parametric designs only (the §6.3 state pattern).
    if comp.is_parametric_component() {
        let state = TrimState::new(input);
        comp.set_trim_state(id, state);
    }
    Ok(id)
}

// ---------------------------------------------------------------------------
// Local helpers (the boundary_fill.rs pattern)
// ---------------------------------------------------------------------------

fn mark_recompute(comp: &mut Component, id: FeatureId) {
    if let Some(f) = comp.feature_mut(id) {
        f.recompute_pending = true;
    }
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;
    use crate::error::FeatureErrorCode;

    fn plane(i: u32) -> TrimTool {
        TrimTool::ConstructionPlane(PlaneId::new(i))
    }

    /// An open input with one unselected placeholder cell (§17.1).
    fn open_input() -> TrimFeatureInput {
        TrimFeatures::create_input(plane(1))
    }

    /// §17.1: `createInput` opens the transaction and computes the cells
    /// eagerly — one placeholder cell (CF-185), unselected (§22.1: cells start
    /// unselected).
    #[test]
    fn create_input_opens_the_transaction_and_computes_eagerly() {
        let input = open_input();
        assert_eq!(input.request(), TrimRequest::Open);
        let cells = input.cells().unwrap();
        assert_eq!(cells.len(), 1);
        assert!(!cells[0].is_selected());
        assert_eq!(cells[0].source_tools(), &[plane(1)]);
        assert_eq!(input.trim_tool(), plane(1));
        assert_eq!(input.target_base_feature(), None);
    }

    /// §17.1: a null tool at `createInput` fails with code 3.
    #[test]
    fn create_input_null_tool_fails_code_3() {
        let err = TrimFeatures::create_input_raw(None).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    }

    /// §17.1/§22.1: the `trimTool` setter replaces the tool, re-runs the cell
    /// computation and resets the selections (a null value fails code 3).
    #[test]
    fn tool_setter_recomputes_and_resets_selection() {
        let mut input = open_input();
        input.b_rep_cells().set_selected(0, true).unwrap();
        // The null value fails code 3 and leaves the input untouched.
        let err = input.set_trim_tool(None).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(input.trim_tool(), plane(1));
        assert!(input.cells().unwrap()[0].is_selected());
        // A real tool replaces it: fresh cells, unselected (§22.1).
        input.set_trim_tool(Some(plane(2))).unwrap();
        assert_eq!(input.trim_tool(), plane(2));
        let cells = input.cells().unwrap();
        assert_eq!(cells.len(), 1);
        assert!(!cells[0].is_selected());
        assert_eq!(cells[0].source_tools(), &[plane(2)]);
    }

    /// §17.1/§22.1: `cancel()` discards the preview; two successive cancels
    /// return true, and the discarded input has no cells.
    #[test]
    fn cancel_discards_the_preview_and_returns_true_twice() {
        let mut input = open_input();
        assert!(input.cancel());
        assert_eq!(input.request(), TrimRequest::None);
        assert!(input.cells().is_none());
        assert!(input.cancel());
        assert_eq!(input.request(), TrimRequest::None);
        assert_eq!(input.b_rep_cells().count(), 0);
    }

    /// §17.1/§22.1: `add` with no cell selected raises code 3 before the final
    /// execution step and the input remains usable — the transaction stays
    /// open; select the first cell and retry on the same input.
    #[test]
    fn add_without_selection_fails_and_input_stays_usable() {
        let mut comp = Component::new();
        let mut input = open_input();
        let err = add_trim(&mut comp, &mut input).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(TrimFeatures::new(&comp).count(), 0);
        // The input remains usable: the transaction is still open and the
        // cells are intact.
        assert_eq!(input.request(), TrimRequest::Open);
        assert_eq!(input.cells().unwrap().len(), 1);
        input.b_rep_cells().set_selected(0, true).unwrap();
        let id = add_trim(&mut comp, &mut input).unwrap();
        assert_eq!(input.request(), TrimRequest::Committed);
        assert_eq!(TrimFeatures::new(&comp).count(), 1);
        let state = comp.trim_state(id).unwrap();
        assert!(state.cells()[0].is_selected());
    }

    /// §17.1: a successful `add` commits — the feature exists, the state
    /// carries the tool and the committed cells, and the collection counts it.
    #[test]
    fn add_commits_the_feature() {
        let mut comp = Component::new();
        let mut input = open_input();
        input.b_rep_cells().set_selected(0, true).unwrap();
        let id = add_trim(&mut comp, &mut input).unwrap();
        let features = TrimFeatures::new(&comp);
        assert_eq!(features.count(), 1);
        let feature = features.item(0).unwrap();
        assert_eq!(feature.id(), id);
        assert_eq!(feature.trim_tool(), Some(plane(1)));
        let state = comp.trim_state(id).unwrap();
        assert_eq!(state.cells().len(), 1);
        assert!(state.cells()[0].is_selected());
        assert_eq!(comp.feature(id).unwrap().name(), "SurfaceTrim1");
        assert!(features.item_by_name("SurfaceTrim1").is_some());
        assert!(features.item_by_name("SurfaceTrim2").is_none());
    }

    /// §6.3: a direct feature carries no state — the state readbacks return
    /// null and the `add` still creates the feature.
    #[test]
    fn direct_feature_carries_no_state() {
        let mut comp = Component::new_direct();
        let mut input = open_input();
        input.b_rep_cells().set_selected(0, true).unwrap();
        let id = add_trim(&mut comp, &mut input).unwrap();
        assert!(comp.trim_state(id).is_none());
        assert_eq!(TrimFeatures::new(&comp).count(), 1);
    }

    /// §17.1: the collection item/index failures (§1.2 shape).
    #[test]
    fn collection_item_bounds() {
        let mut comp = Component::new();
        let mut input = open_input();
        input.b_rep_cells().set_selected(0, true).unwrap();
        add_trim(&mut comp, &mut input).unwrap();
        let features = TrimFeatures::new(&comp);
        let err = features.item(1).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        // The input-side selection edit out of range fails code 3 too.
        let mut input = open_input();
        let err = input.b_rep_cells().set_selected(1, true).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        // After cancel there is no preview to edit.
        input.cancel();
        let err = input.b_rep_cells().set_selected(0, true).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    }

    /// §17.1/§21.1d: the feature-side selection edit is ungated; out of range
    /// fails code 3; the edit stays pending until `applyCellChanges`.
    #[test]
    fn feature_selection_edit_is_ungated_and_pending() {
        let mut comp = Component::new();
        let mut input = open_input();
        input.b_rep_cells().set_selected(0, true).unwrap();
        let id = add_trim(&mut comp, &mut input).unwrap();
        // No rollback yet: the edit still succeeds (ungated).
        TrimFeature::set_cell_selected(&mut comp, id, 0, false).unwrap();
        assert!(!comp.trim_state(id).unwrap().cells()[0].is_selected());
        assert!(comp.trim_state(id).unwrap().selections_pending());
        // The out-of-range index fails code 3.
        let err = TrimFeature::set_cell_selected(&mut comp, id, 1, true).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    }

    /// §17.1/§21.1d: `applyCellChanges` is gated — without the roll-back it
    /// fails code 3; rolled back it commits and returns true. With nothing
    /// pending it is **not** a failure site for trim: it commits and returns
    /// true (CF-186, unlike the boundary-fill CF-61 throw).
    #[test]
    fn apply_cell_changes_gate_and_nothing_pending() {
        let mut comp = Component::new();
        let mut input = open_input();
        input.b_rep_cells().set_selected(0, true).unwrap();
        let id = add_trim(&mut comp, &mut input).unwrap();
        // Not rolled back: the gate fails code 3.
        let err = TrimFeature::apply_cell_changes(&mut comp, id).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        comp.roll_to(id).unwrap();
        // Nothing pending: commit-and-true (CF-186).
        assert!(TrimFeature::apply_cell_changes(&mut comp, id).unwrap());
        assert!(!comp.trim_state(id).unwrap().selections_pending());
        // A pending edit commits.
        TrimFeature::set_cell_selected(&mut comp, id, 0, false).unwrap();
        assert!(comp.trim_state(id).unwrap().selections_pending());
        assert!(TrimFeature::apply_cell_changes(&mut comp, id).unwrap());
        assert!(!comp.trim_state(id).unwrap().selections_pending());
    }

    /// §17.1/§21.1d: the feature-side `trimTool` setter is gated; rolled back
    /// it replaces the tool and marks the recompute, leaving the committed
    /// cells and selections (the setter's aftermath is unsettled — the
    /// recompute is the compute layer's).
    #[test]
    fn feature_tool_setter_is_gated() {
        let mut comp = Component::new();
        let mut input = open_input();
        input.b_rep_cells().set_selected(0, true).unwrap();
        let id = add_trim(&mut comp, &mut input).unwrap();
        // Not rolled back: the gate fails code 3.
        let err = TrimFeature::set_trim_tool(&mut comp, id, plane(2)).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        comp.roll_to(id).unwrap();
        TrimFeature::set_trim_tool(&mut comp, id, plane(2)).unwrap();
        assert_eq!(comp.trim_state(id).unwrap().trim_tool(), plane(2));
        // The committed cells and selection stay.
        assert!(comp.trim_state(id).unwrap().cells()[0].is_selected());
        assert!(comp.feature(id).unwrap().recompute_pending());
    }

    /// §17.1: the feature-side `bRepCells` read is ungated (§21.1d lists no
    /// gate) and reads the committed cells.
    #[test]
    fn feature_b_rep_cells_is_ungated() {
        let mut comp = Component::new();
        let mut input = open_input();
        input.b_rep_cells().set_selected(0, true).unwrap();
        let id = add_trim(&mut comp, &mut input).unwrap();
        // No rollback: the read succeeds (ungated) and sees the cells.
        let mut cells = TrimFeature::new(&comp, id).b_rep_cells().unwrap();
        assert_eq!(cells.count(), 1);
        let cell = cells.item(0).unwrap();
        assert!(cell.is_selected());
        // The feature-side wrapper edits through the feature setter, not here.
        let err = cells.set_selected(0, false).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::InternalValidationError);
    }

    /// §6.3/§1.2: `delete_me` clears the state slot.
    #[test]
    fn delete_me_clears_the_state() {
        let mut comp = Component::new();
        let mut input = open_input();
        input.b_rep_cells().set_selected(0, true).unwrap();
        let id = add_trim(&mut comp, &mut input).unwrap();
        assert!(comp.trim_state(id).is_some());
        assert!(comp.delete_me(id).unwrap());
        assert!(comp.trim_state(id).is_none());
        assert_eq!(TrimFeatures::new(&comp).count(), 0);
    }

    /// §3.5: a patch-body tool an active Remove has removed is absent from
    /// the end of the Remove onward: add and the gated setter refuse it
    /// (code 3); rolled back before the Remove it is a tool again.
    #[test]
    fn a_patch_body_a_remove_has_removed_is_refused() {
        let mut comp = Component::new();
        let gone = BodyId::new(9);
        let remove = crate::direct_edit::add_remove(
            &mut comp,
            Some(crate::direct_edit::RemoveItem::Body(gone)),
        )
        .unwrap();
        let mut input = TrimFeatures::create_input(TrimTool::PatchBody(gone));
        input.b_rep_cells().set_selected(0, true).unwrap();
        let err = add_trim(&mut comp, &mut input).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);

        let mut ok = open_input();
        ok.b_rep_cells().set_selected(0, true).unwrap();
        let id = add_trim(&mut comp, &mut ok).unwrap();
        comp.roll_to(id).unwrap();
        let err = TrimFeature::set_trim_tool(&mut comp, id, TrimTool::PatchBody(gone)).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);

        comp.roll_to(remove).unwrap();
        let mut input = TrimFeatures::create_input(TrimTool::PatchBody(gone));
        input.b_rep_cells().set_selected(0, true).unwrap();
        assert!(add_trim(&mut comp, &mut input).is_ok());
    }
}
