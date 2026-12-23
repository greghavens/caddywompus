//! `trim.rs`: the trim family model (M-Z §17.1).
//!
//! `TrimFeatures` / `TrimFeature` / `TrimFeatureInput` (M-Z §17.1):
//!
//! - The tool (`trimTool`, RW on the input and the feature) can be a patch
//!   body, a BRep face, a ConstructionPlane or a sketch curve (§17.1).
//! - `createInput` stores the tool only. The first `count` or `item` read of
//!   the input's cells opens the trim request and computes the cells; new
//!   cells are unselected. The `trimTool` setter refuses null (code 3), stores
//!   the tool and discards the cells, their selections and any open request.
//!   `cancel()` does the same discarding and always returns true; the input
//!   stays usable and the next cell read computes a fresh set.
//! - A **selected** cell is **removed** by trim (boundary fill keeps selected
//!   cells).
//! - On the feature, the `bRepCells` read needs the roll-back and opens a
//!   cell-edit session whose cells come back with the stored selections;
//!   `applyCellChanges` commits that session's selections.
//! - The family allocates no role parameters.
//! - `add` needs a selected cell, then runs the target-base-feature check.
//! - The default name is `SurfaceTrim` plus the running number.

use cw_topology::{BodyId, FaceId};

use crate::boundary_fill::BRepCell;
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
// The trim request (§17.1)
// ---------------------------------------------------------------------------

/// The state of the input's trim request (§17.1): the first cell read opens
/// it, a successful `add` commits it, `cancel()` and a tool change discard it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TrimRequest {
    /// No live request: none was opened yet, or it was cancelled or
    /// discarded.
    None,
    /// A live request: the cells were computed from the tool.
    Open,
    /// The request was committed by `add`.
    Committed,
}

/// The cells the target surfaces split into along the tool, unselected. The
/// split itself is the geometry kernel's; one cell bounded by the tool stands
/// for the result here.
fn compute_cells(tool: TrimTool) -> Vec<BRepCell<TrimTool>> {
    vec![BRepCell::new(vec![tool])]
}

// ---------------------------------------------------------------------------
// The candidate-cell collection (§17.1, A-L §15.3)
// ---------------------------------------------------------------------------

/// The source a [`TrimBRepCells`] wrapper reads.
#[derive(Debug)]
enum TrimBRepCellsSource<'a> {
    /// The input side (§17.1): the cells are computed on the first read.
    Input(&'a mut TrimFeatureInput),
    /// The feature side: the open cell-edit session of a feature.
    Feature {
        comp: &'a Component,
        feature: FeatureId,
    },
}

/// `BRepCells` for trim (§17.1): `item(index)`, `count`, and the in-place
/// selection edit (there is no `itemByName`).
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

    /// `count` (§17.1): the input's cells, computed on the first read, or the
    /// cells of the feature's open session.
    pub fn count(&mut self) -> usize {
        match &mut self.source {
            TrimBRepCellsSource::Input(input) => input.ensure_cells().len(),
            TrimBRepCellsSource::Feature { comp, feature } => comp
                .trim_state(*feature)
                .and_then(|state| state.session_cells.as_ref())
                .map_or(0, Vec::len),
        }
    }

    /// `item(index)` (§17.1): an index at or above `count` fails with code 3.
    pub fn item(&mut self, index: usize) -> Result<BRepCell<TrimTool>, FeatureError> {
        match &mut self.source {
            TrimBRepCellsSource::Input(input) => input.ensure_cells().get(index).cloned(),
            TrimBRepCellsSource::Feature { comp, feature } => comp
                .trim_state(*feature)
                .and_then(|state| state.session_cells.as_ref())
                .and_then(|cells| cells.get(index).cloned()),
        }
        .ok_or(FeatureError::BadIndex)
    }

    /// The in-place selection edit the API makes through `BRepCell.isSelected`
    /// (input side): mark the cells to trim away (§17.1). The feature-side
    /// cells are edited through [`TrimFeature::set_cell_selected`]. An index
    /// out of range fails with code 3.
    pub fn set_selected(&mut self, index: usize, selected: bool) -> Result<(), FeatureError> {
        if let TrimBRepCellsSource::Input(input) = &mut self.source {
            let cell = input
                .ensure_cells()
                .get_mut(index)
                .ok_or(FeatureError::BadIndex)?;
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

/// `TrimFeatureInput` (§17.1): the tool, the cells computed on the first read
/// and the request they belong to.
#[derive(Clone, Debug)]
pub struct TrimFeatureInput {
    /// `trimTool` (§17.1): the tool the candidate cells are computed from.
    trim_tool: TrimTool,
    /// The computed candidate cells; `None` until the first read and after a
    /// tool change or `cancel()`.
    cells: Option<Vec<BRepCell<TrimTool>>>,
    /// The trim request (§17.1).
    request: TrimRequest,
    /// `targetBaseFeature` (§17.1): null by default; checked at `add`.
    target_base_feature: Option<FeatureId>,
}

impl TrimFeatureInput {
    /// `trimTool()` (§17.1): the stored tool.
    #[must_use]
    pub const fn trim_tool(&self) -> TrimTool {
        self.trim_tool
    }

    /// `trimTool(value)` (§17.1): a null value fails with code 3; otherwise the
    /// tool is replaced and the cells, their selections and any open request
    /// are discarded.
    ///
    /// # Errors
    /// Code 3 for a null value.
    pub fn set_trim_tool(&mut self, tool: Option<TrimTool>) -> Result<(), FeatureError> {
        let Some(tool) = tool else {
            return Err(FeatureError::NullArgument("trimTool"));
        };
        self.trim_tool = tool;
        self.discard();
        Ok(())
    }

    /// `cancel()` (§17.1): cancels any open request and discards the cells and
    /// their selections. Always true; the input stays usable.
    pub fn cancel(&mut self) -> bool {
        self.discard();
        true
    }

    fn discard(&mut self) {
        self.cells = None;
        self.request = TrimRequest::None;
    }

    /// The cells, computed from the tool on the first read (the read opens
    /// the request).
    fn ensure_cells(&mut self) -> &mut Vec<BRepCell<TrimTool>> {
        if self.cells.is_none() {
            self.request = TrimRequest::Open;
        }
        let tool = self.trim_tool;
        self.cells.get_or_insert_with(|| compute_cells(tool))
    }

    /// `bRepCells()` (§17.1): the candidate cells computed from the tool. Mark
    /// the cells to trim away.
    pub fn b_rep_cells(&mut self) -> TrimBRepCells<'_> {
        TrimBRepCells::for_input(self)
    }

    /// `targetBaseFeature()` (§17.1): null by default.
    #[must_use]
    pub const fn target_base_feature(&self) -> Option<FeatureId> {
        self.target_base_feature
    }

    /// `targetBaseFeature(value)` (§17.1): stores the reference; null clears
    /// it.
    pub const fn set_target_base_feature(&mut self, feature: Option<FeatureId>) -> bool {
        self.target_base_feature = feature;
        true
    }

    /// The request state (§17.1).
    #[must_use]
    pub const fn request(&self) -> TrimRequest {
        self.request
    }

    /// The computed cells; `None` before the first read and after a tool
    /// change or `cancel()`.
    #[must_use]
    pub fn cells(&self) -> Option<&[BRepCell<TrimTool>]> {
        self.cells.as_deref()
    }
}

impl Drop for TrimFeatureInput {
    /// §17.1: destruction releases a still-open request; a committed one stays
    /// as it is.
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
/// carry no state (§6.3). The family allocates no role parameters.
#[derive(Clone, Debug)]
pub struct TrimState {
    trim_tool: TrimTool,
    /// The committed cells with their selections: a selected cell is removed
    /// by the trim (§17.1).
    cells: Vec<BRepCell<TrimTool>>,
    /// Whether a cell-edit session is open: the first feature-side cell read
    /// opens it and it stays open after a commit.
    session_open: bool,
    /// The session's cells; cleared by a commit and rebuilt by the next read.
    session_cells: Option<Vec<BRepCell<TrimTool>>>,
}

impl TrimState {
    pub(crate) fn new(input: &TrimFeatureInput) -> Self {
        Self {
            trim_tool: input.trim_tool,
            cells: input.cells.clone().unwrap_or_default(),
            session_open: false,
            session_cells: None,
        }
    }

    /// The stored tool.
    #[must_use]
    pub const fn trim_tool(&self) -> TrimTool {
        self.trim_tool
    }

    /// The committed cells with their selections (§17.1).
    #[must_use]
    pub fn cells(&self) -> &[BRepCell<TrimTool>] {
        &self.cells
    }

    /// Whether a cell-edit session is open.
    #[must_use]
    pub const fn session_open(&self) -> bool {
        self.session_open
    }

    /// The cell-edit session's cells, when they have been read since the last
    /// commit.
    #[must_use]
    pub fn session_cells(&self) -> Option<&[BRepCell<TrimTool>]> {
        self.session_cells.as_deref()
    }

    /// Opens the session and rebuilds its cells: the removed cells come back
    /// selected.
    fn open_session(&mut self) {
        self.session_open = true;
        if self.session_cells.is_none() {
            let mut cells = compute_cells(self.trim_tool);
            for (cell, stored) in cells.iter_mut().zip(&self.cells) {
                cell.set_selected(stored.is_selected());
            }
            self.session_cells = Some(cells);
        }
    }
}

// ---------------------------------------------------------------------------
// TrimFeature (§17.1)
// ---------------------------------------------------------------------------

/// `TrimFeature` (§17.1): the feature-side handle.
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

    /// `trimTool()` (§17.1): the stored tool; ungated.
    #[must_use]
    pub fn trim_tool(&self) -> Option<TrimTool> {
        self.comp.trim_state(self.feature).map(TrimState::trim_tool)
    }

    /// `bRepCells()` (§17.1): opens the cell-edit session and returns its
    /// cells, the removed ones selected. After changing `isSelected` on cells,
    /// call [`TrimFeature::apply_cell_changes`].
    ///
    /// # Errors
    /// Code 3 when the feature is not rolled back to or is suppressed; code 2
    /// for a feature without trim state.
    pub fn b_rep_cells(
        comp: &mut Component,
        feature: FeatureId,
    ) -> Result<TrimBRepCells<'_>, FeatureError> {
        comp.rollback_state(feature).check()?;
        comp.trim_state_mut(feature)
            .ok_or(FeatureError::EmptySlot)?
            .open_session();
        Ok(TrimBRepCells::for_feature(comp, feature))
    }

    /// The cell-selection edit the API makes through `BRepCell.isSelected` on
    /// the session's cells (§17.1): mark the cells to trim away. The edit
    /// stays in the session until [`TrimFeature::apply_cell_changes`] commits
    /// it.
    ///
    /// # Errors
    /// Code 3 for an index that names no cell of the read session.
    pub fn set_cell_selected(
        comp: &mut Component,
        feature: FeatureId,
        index: usize,
        selected: bool,
    ) -> Result<(), FeatureError> {
        let cell = comp
            .trim_state_mut(feature)
            .and_then(|state| state.session_cells.as_mut())
            .and_then(|cells| cells.get_mut(index))
            .ok_or(FeatureError::BadIndex)?;
        cell.set_selected(selected);
        Ok(())
    }

    /// `trimTool(value)` (§17.1) [RB]: replaces the stored tool and marks the
    /// feature for recompute.
    ///
    /// # Errors
    /// Code 3 when the feature is not rolled back to or is suppressed, or for
    /// a patch body an active Remove has removed.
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
            state.trim_tool = tool;
        }
        mark_recompute(comp, feature);
        Ok(())
    }

    /// `applyCellChanges()` (§17.1): commits the session's selections. A
    /// direct feature returns false. After the commit the session's cells are
    /// cleared but the session stays open.
    ///
    /// # Errors
    /// Code 3 when the feature is not rolled back to or is suppressed, when no
    /// cell-edit session is open, or when no cell is selected; code 2 when the
    /// session has no cells.
    pub fn apply_cell_changes(
        comp: &mut Component,
        feature: FeatureId,
    ) -> Result<bool, FeatureError> {
        if comp.feature(feature).is_some_and(|f| !f.is_parametric()) {
            return Ok(false);
        }
        comp.rollback_state(feature).check()?;
        let Some(state) = comp.trim_state_mut(feature) else {
            return Err(FeatureError::EmptySlot);
        };
        if !state.session_open {
            return Err(FeatureError::RequestFailed(
                "there are no cell changes to apply",
            ));
        }
        let cells = state.session_cells.take().unwrap_or_default();
        if cells.is_empty() {
            return Err(FeatureError::InternalValidation(
                "the cell-edit session has no cells",
            ));
        }
        if !cells.iter().any(BRepCell::is_selected) {
            state.session_cells = Some(cells);
            return Err(FeatureError::RequestFailed("no cell is selected"));
        }
        state.cells = cells;
        mark_recompute(comp, feature);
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
    /// cells are computed on the first read.
    pub fn create_input(tool: TrimTool) -> TrimFeatureInput {
        TrimFeatureInput {
            trim_tool: tool,
            cells: None,
            request: TrimRequest::None,
            target_base_feature: None,
        }
    }

    /// §17.1 `createInput(trimTool)` from the raw API: a null tool fails with
    /// code 3 (§17.1: "a null or unusable value fails with code 3").
    pub fn create_input_raw(tool: Option<TrimTool>) -> Result<TrimFeatureInput, FeatureError> {
        let Some(tool) = tool else {
            return Err(FeatureError::NullArgument("trimTool"));
        };
        Ok(TrimFeatures::create_input(tool))
    }

    /// §17.1 `add(input)`: commits the open request and creates the feature.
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
/// a selected cell (code 3; the input stays usable), then the
/// target-base-feature check runs.
fn create_trim(comp: &mut Component, input: &TrimFeatureInput) -> Result<FeatureId, FeatureError> {
    let has_selection = input
        .cells
        .as_deref()
        .is_some_and(|cells| cells.iter().any(BRepCell::is_selected));
    if !has_selection {
        return Err(FeatureError::RequestFailed(
            "trim add without a selected cell",
        ));
    }
    if let Some(target) = input.target_base_feature {
        comp.check_target_base_feature(target)?;
    }
    // §3.5: a patch-body tool an active Remove has removed is absent
    // (code 3).
    if let TrimTool::PatchBody(body) = input.trim_tool {
        comp.check_body_inputs([&body])?;
    }
    let id = comp.add_feature(FeatureClass::Trim);
    // The state is stored on parametric designs only (the §6.3 state pattern).
    if comp.is_parametric_component() {
        let state = TrimState::new(input);
        comp.set_trim_state(id, state);
    }
    Ok(id)
}

// ---------------------------------------------------------------------------
// Local helpers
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

    /// A fresh input on a construction plane.
    fn open_input() -> TrimFeatureInput {
        TrimFeatures::create_input(plane(1))
    }

    /// `createInput` stores the tool; the first cell read opens the request
    /// and computes one unselected cell.
    #[test]
    fn create_input_computes_the_cells_on_the_first_read() {
        let mut input = open_input();
        assert_eq!(input.request(), TrimRequest::None);
        assert!(input.cells().is_none());
        assert_eq!(input.b_rep_cells().count(), 1);
        assert_eq!(input.request(), TrimRequest::Open);
        let cells = input.cells().unwrap();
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

    /// The `trimTool` setter refuses null and otherwise discards the cells,
    /// their selections and the open request.
    #[test]
    fn tool_setter_discards_the_cells() {
        let mut input = open_input();
        input.b_rep_cells().set_selected(0, true).unwrap();
        let err = input.set_trim_tool(None).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(input.trim_tool(), plane(1));
        assert!(input.cells().unwrap()[0].is_selected());
        input.set_trim_tool(Some(plane(2))).unwrap();
        assert_eq!(input.trim_tool(), plane(2));
        assert!(input.cells().is_none());
        assert_eq!(input.request(), TrimRequest::None);
        let mut cells = input.b_rep_cells();
        assert_eq!(cells.count(), 1);
        assert!(!cells.item(0).unwrap().is_selected());
        assert_eq!(cells.item(0).unwrap().source_tools(), &[plane(2)]);
    }

    /// `cancel()` discards the cells and the request, returns true every time,
    /// and the next read computes a fresh unselected set.
    #[test]
    fn cancel_discards_the_cells_and_returns_true_twice() {
        let mut input = open_input();
        input.b_rep_cells().set_selected(0, true).unwrap();
        assert!(input.cancel());
        assert_eq!(input.request(), TrimRequest::None);
        assert!(input.cells().is_none());
        assert!(input.cancel());
        let mut cells = input.b_rep_cells();
        assert_eq!(cells.count(), 1);
        assert!(!cells.item(0).unwrap().is_selected());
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
        // The input remains usable: select a cell and retry.
        assert_eq!(input.request(), TrimRequest::None);
        input.b_rep_cells().set_selected(0, true).unwrap();
        assert_eq!(input.request(), TrimRequest::Open);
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
        // After cancel the next edit works on a fresh set.
        input.cancel();
        assert!(input.b_rep_cells().set_selected(0, true).is_ok());
    }

    /// The feature-side selection edit works on the read session's cells and
    /// stays there until `applyCellChanges`.
    #[test]
    fn feature_selection_edit_works_on_the_session() {
        let mut comp = Component::new();
        let mut input = open_input();
        input.b_rep_cells().set_selected(0, true).unwrap();
        let id = add_trim(&mut comp, &mut input).unwrap();
        let err = TrimFeature::set_cell_selected(&mut comp, id, 0, false).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        comp.roll_to(id).unwrap();
        TrimFeature::b_rep_cells(&mut comp, id).unwrap();
        TrimFeature::set_cell_selected(&mut comp, id, 0, false).unwrap();
        assert!(!comp.trim_state(id).unwrap().session_cells().unwrap()[0].is_selected());
        assert!(comp.trim_state(id).unwrap().cells()[0].is_selected());
        let err = TrimFeature::set_cell_selected(&mut comp, id, 1, true).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    }

    /// `applyCellChanges` needs the roll-back and an open session, and a
    /// selected cell; the commit clears the session's cells.
    #[test]
    fn apply_cell_changes_needs_an_open_session() {
        let mut comp = Component::new();
        let mut input = open_input();
        input.b_rep_cells().set_selected(0, true).unwrap();
        let id = add_trim(&mut comp, &mut input).unwrap();
        let err = TrimFeature::apply_cell_changes(&mut comp, id).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        comp.roll_to(id).unwrap();
        let err = TrimFeature::apply_cell_changes(&mut comp, id).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        TrimFeature::b_rep_cells(&mut comp, id).unwrap();
        assert!(TrimFeature::apply_cell_changes(&mut comp, id).unwrap());
        let state = comp.trim_state(id).unwrap();
        assert!(state.session_open());
        assert!(state.session_cells().is_none());
        assert!(state.cells()[0].is_selected());
        // The cleared session has no cells: code 2.
        let err = TrimFeature::apply_cell_changes(&mut comp, id).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::InternalValidationError);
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

    /// The feature-side `bRepCells` read needs the roll-back and returns the
    /// cells with the removed ones selected.
    #[test]
    fn feature_b_rep_cells_is_gated() {
        let mut comp = Component::new();
        let mut input = open_input();
        input.b_rep_cells().set_selected(0, true).unwrap();
        let id = add_trim(&mut comp, &mut input).unwrap();
        let err = TrimFeature::b_rep_cells(&mut comp, id).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        comp.roll_to(id).unwrap();
        let mut cells = TrimFeature::b_rep_cells(&mut comp, id).unwrap();
        assert_eq!(cells.count(), 1);
        assert!(cells.item(0).unwrap().is_selected());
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
