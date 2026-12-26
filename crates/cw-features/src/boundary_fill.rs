//! The BoundaryFill family model (A-L §15): `BoundaryFillFeatures`,
//! `BoundaryFillFeatureInput`, `BoundaryFillFeature` and the cell classes
//! `BRepCells`/`BRepCell` (§15.3).
//!
//! Settled behaviour (§15.1–15.4, §24.7, §28):
//!
//! - the input constructor sets the operation to 3 (NewBody)
//!   and `isRemoveTools` false (U-BF3);
//! - `createInput(tools, operation)`: null tools fail with
//!   code 3; the operation is stored through the input setter, so an
//!   operation above 4 makes `createInput` fail with code **2** (not 3),
//!   returning null (§15.2);
//! - the input `tools`/`creationOccurrence` setters store the value and then
//!   discard the computed cell list and the pending sculpt request
//!   (U-BF3); nothing recomputes at that moment — the cell
//!   list is rebuilt lazily when `bRepCells` is counted or indexed, so cell
//!   selections made before changing the tools are lost;
//! - cell generation creates the sculpt request and starts the
//!   transaction (§15.1, then runs its first step);
//!   `add(input)` commits it and creates the feature; `cancel()`
//!   ends without committing and returns true even without a
//!   request; destruction aborts a
//!   still-open transaction;
//! - `BRepCells.item` with an index at or above the count fails with code 3;
//!   a missing source object or a null result is code 2 (§15.3);
//! - a cell marked selected is **retained** for boundary fill (for trim —
//!   which reuses the same class, M-Z §17.1 — it is removed);
//! - the feature `tools` setter [RB] clears all current selections; the
//!   feature `tools`/`bRepCells` getters and every feature setter are
//!   roll-back gated (§15.4, §1.6, §24.7); reading the feature's cells opens
//!   an edit session that `applyCellChanges` commits and releases;
//! - the modeling class is the sculpt feature, with the
//!   default-name string key `SculptFeatureName` (U-BF4); the class carries
//!   no §24.6 role parameters.
//!
//! The cells are generated from the tool geometry: closed planar tool bodies
//! are split against each other and construction planes cut the regions they
//! cross ([`compute_cells`]).

use std::cell::RefCell;

use crate::assembly::OccurrenceId;
use crate::component::Component;
use crate::csg::{
    CsgOp, Polygon, body_polygons, csg, cuboid_polygons, faces_polygons, polygons_to_shells,
};
use crate::error::{FeatureError, record_feature_error};
use crate::extent::PlaneId;
use crate::extrude::FeatureOperations;
use crate::feature::{Feature, FeatureClass, FeatureId};
use crate::polyhedral::{PlanarFace, ShellSpec, build_topology};
use cw_math::Point3;
use cw_topology::BodyId;

// ---------------------------------------------------------------------------
// Tools (§15.1)
// ---------------------------------------------------------------------------

/// A boundary-fill tool (§15.1): the tools are ConstructionPlanes and open or
/// closed BRepBodies; they define the closed regions (cells). Stage one turns
/// every construction-plane tool into a sheet body and copies every tool body
/// into the target component's space (§15.3).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum BoundaryFillTool {
    /// A construction plane (a sheet-body tool).
    ConstructionPlane(PlaneId),
    /// An open or closed BRep body.
    BRepBody(BodyId),
}

// ---------------------------------------------------------------------------
// BRepCell / BRepCells (§15.3)
// ---------------------------------------------------------------------------

/// `BRepCell` (§15.3): one cell of the boundary-fill computation.
///
/// For **boundary fill**, a cell marked selected is **retained** and
/// participates in the result; for **trim** (which reuses the same class,
/// M-Z §17.1), a selected cell is **removed**. The type parameter is the
/// tool type that bounds the cell: the boundary-fill tools by default, the
/// trim tools (`crate::trim::TrimTool`) for the trim family.
#[derive(Clone, Debug, PartialEq)]
pub struct BRepCell<T = BoundaryFillTool> {
    /// `sourceTools` (§15.3): the tools that bound the cell.
    source_tools: Vec<T>,
    /// `isSelected` (get/set).
    selected: bool,
    /// `cellBody` (§15.3): the transient body of the cell; null only for a
    /// cell of a tool whose geometry could not be resolved.
    cell_body: Option<Box<cw_brep::BRepBody>>,
}

impl<T> BRepCell<T> {
    pub(crate) fn new(source_tools: Vec<T>) -> Self {
        Self {
            source_tools,
            selected: false,
            cell_body: None,
        }
    }

    pub(crate) fn with_body(source_tools: Vec<T>, body: cw_brep::BRepBody) -> Self {
        Self {
            source_tools,
            selected: false,
            cell_body: Some(Box::new(body)),
        }
    }

    /// `isSelected` (get, §15.3).
    #[must_use]
    pub const fn is_selected(&self) -> bool {
        self.selected
    }

    /// `isSelected` (set, §15.3).
    pub const fn set_selected(&mut self, selected: bool) {
        self.selected = selected;
    }

    /// `sourceTools` (get, §15.3): the tools that bound the cell.
    #[must_use]
    pub fn source_tools(&self) -> &[T] {
        &self.source_tools
    }

    /// `cellBody` (get, §15.3): the transient cell body.
    #[must_use]
    pub fn cell_body(&self) -> Option<&cw_brep::BRepBody> {
        self.cell_body.as_deref()
    }
}

/// The source a [`BRepCells`] wrapper reads (§15.3: the same class serves the
/// input and the feature, and trim reuses it too, M-Z §17.1).
#[derive(Debug)]
enum BRepCellsSource<'a> {
    /// The input side (§15.2): lazy — counting or indexing rebuilds the cell
    /// list when the stored count is zero.
    Input(&'a mut BoundaryFillFeatureInput, &'a Component),
    /// The feature side (§15.4): the committed cells of a feature whose
    /// marker is immediately before it.
    Feature {
        comp: &'a Component,
        feature: FeatureId,
    },
}

/// `BRepCells` (§15.3): `item(index)`, `count`. Reading the collection from an
/// input wrapper triggers the lazy generation
/// when the stored cell count is zero; from a feature wrapper it reads the
/// committed cells. There is no `itemByName` (the sub-collection pattern,
/// §1.2).
#[derive(Debug)]
pub struct BRepCells<'a> {
    source: BRepCellsSource<'a>,
}

impl<'a> BRepCells<'a> {
    pub(crate) fn for_input(input: &'a mut BoundaryFillFeatureInput, comp: &'a Component) -> Self {
        Self {
            source: BRepCellsSource::Input(input, comp),
        }
    }

    pub(crate) fn for_feature(comp: &'a Component, feature: FeatureId) -> Self {
        Self {
            source: BRepCellsSource::Feature { comp, feature },
        }
    }

    /// `count` (§15.3). The input side rebuilds lazily when the stored cell
    /// count is zero (§15.2); a failed generation on the count path gives code
    /// **2** (§15.1).
    pub fn count(&mut self) -> Result<usize, FeatureError> {
        match &mut self.source {
            BRepCellsSource::Input(input, comp) => {
                if input.cells.is_none() {
                    input.generate_cells(comp)?;
                }
                Ok(input.cells.as_ref().map_or(0, Vec::len))
            }
            BRepCellsSource::Feature { comp, feature } => {
                let state = comp
                    .boundary_fill_state(*feature)
                    .ok_or(FeatureError::EmptySlot)?;
                Ok(state.edit_cells().len())
            }
        }
    }

    /// `item(index)` (§15.3): an index ≥ `count` fails
    /// with code 3 (null plus last error); a missing source object or a null
    /// result is an internal failure (code 2). The source cannot be missing
    /// here — the wrapper borrows it — so the null-result path is the failed
    /// generation [`Self::count`] propagates.
    pub fn item(&mut self, index: usize) -> Result<BRepCell, FeatureError> {
        let count = self.count()?;
        if index >= count {
            return Err(FeatureError::BadIndex);
        }
        match &mut self.source {
            BRepCellsSource::Input(input, _) => input
                .cells
                .as_ref()
                .and_then(|cells| cells.get(index))
                .cloned()
                .ok_or(FeatureError::BadIndex),
            BRepCellsSource::Feature { comp, feature } => comp
                .boundary_fill_state(*feature)
                .and_then(|state| state.edit_cells().get(index).cloned())
                .ok_or(FeatureError::BadIndex),
        }
    }

    /// The in-place selection edit the API makes through `BRepCell.isSelected`
    /// (input side). The feature-side cells are edited through
    /// [`BoundaryFillFeature::set_cell_selected`], which goes through the
    /// component (§15.4). An index out of range fails with code 3.
    pub fn set_selected(&mut self, index: usize, selected: bool) -> Result<(), FeatureError> {
        if let BRepCellsSource::Input(input, comp) = &mut self.source {
            if input.cells.is_none() {
                input.generate_cells(comp)?;
            }
            let Some(cells) = input.cells.as_mut() else {
                return Err(FeatureError::InternalValidation(
                    "the cell list is empty after generation",
                ));
            };
            let Some(cell) = cells.get_mut(index) else {
                return Err(FeatureError::BadIndex);
            };
            cell.set_selected(selected);
            return Ok(());
        }
        Err(FeatureError::InternalValidation(
            "feature-side cells are edited through BoundaryFillFeature::set_cell_selected",
        ))
    }
}

// ---------------------------------------------------------------------------
// The pending sculpt request (§15.1)
// ---------------------------------------------------------------------------

/// The state of the pending sculpt request (§15.1): generation
/// creates the request and starts the transaction; `add`
/// commits it (the shared end routine destroys the request
/// before committing), `cancel()` aborts it, and destruction
/// aborts a still-open transaction on the
/// recorded asset.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SculptRequest {
    /// No live request: the input has not generated cells yet, or the request
    /// was aborted or committed.
    None,
    /// A live request with an open transaction.
    Pending,
    /// The request was committed by `add`.
    Committed,
}

// ---------------------------------------------------------------------------
// BoundaryFillFeatureInput (§15.2)
// ---------------------------------------------------------------------------

/// `BoundaryFillFeatureInput` (§15.2): the settled defaults are the
/// constructor's (operation 3 NewBody, `isRemoveTools` false,
/// U-BF3).
#[derive(Clone, Debug)]
pub struct BoundaryFillFeatureInput {
    /// `tools` (§15.2): ConstructionPlanes and open or closed BRepBodies.
    tools: Vec<BoundaryFillTool>,
    /// `operation` (§15.2): 3 (NewBody) from the constructor.
    operation: FeatureOperations,
    /// `creationOccurrence` (§15.2, §1.5): null by default.
    creation_occurrence: Option<OccurrenceId>,
    /// `targetBaseFeature` (§15.2): null by default.
    target_base_feature: Option<FeatureId>,
    /// `isRemoveTools` (§15.2): delete the tool bodies as part of the feature;
    /// default **false** (U-BF3).
    is_remove_tools: bool,
    /// The computed cells (§15.3): `None` until generated, discarded by the
    /// `tools`/`creationOccurrence` setters (U-BF3) and rebuilt lazily on the
    /// next count or index.
    cells: Option<Vec<BRepCell>>,
    /// The pending sculpt request (§15.1).
    request: SculptRequest,
}

impl BoundaryFillFeatureInput {
    /// The constructor (§15.2): operation 3 (NewBody),
    /// `isRemoveTools` false, no tools, no cells, no request (U-BF3).
    #[must_use]
    pub fn new() -> Self {
        Self {
            tools: Vec::new(),
            operation: FeatureOperations::NewBodyFeatureOperation,
            creation_occurrence: None,
            target_base_feature: None,
            is_remove_tools: false,
            cells: None,
            request: SculptRequest::None,
        }
    }

    /// `tools()` (§15.2): the stored collection.
    #[must_use]
    pub fn tools(&self) -> &[BoundaryFillTool] {
        &self.tools
    }

    /// `tools(value)` (§15.2): a null collection fails with code 3 (§24.7);
    /// otherwise the setter stores the collection and then discards the
    /// computed cell list and the pending sculpt request
    /// (U-BF3). Nothing recomputes at that moment: the cell list is rebuilt the
    /// next time `bRepCells` is counted or indexed (§15.2).
    pub fn set_tools(&mut self, tools: Option<Vec<BoundaryFillTool>>) -> Result<(), FeatureError> {
        let Some(tools) = tools else {
            return Err(FeatureError::NullArgument("tools"));
        };
        self.tools = tools;
        self.discard_cells_and_request();
        Ok(())
    }

    /// `operation()` (§15.2).
    #[must_use]
    pub const fn operation(&self) -> FeatureOperations {
        self.operation
    }

    /// `operation(value)` (§15.2): the typed setter stores the operation.
    pub const fn set_operation(&mut self, operation: FeatureOperations) {
        self.operation = operation;
    }

    /// `operation(value)` (§15.2) from the raw API integer: the enum setter
    /// rejects values outside 0..=4 with code 3 (§24.7).
    pub fn set_operation_raw(&mut self, operation: i32) -> Result<(), FeatureError> {
        match FeatureOperations::from_api_value(operation) {
            Some(op) => {
                self.operation = op;
                Ok(())
            }
            None => Err(FeatureError::EnumOutOfRange("operation")),
        }
    }

    /// `creationOccurrence()` (§15.2, §1.5): null by default.
    #[must_use]
    pub const fn creation_occurrence(&self) -> Option<OccurrenceId> {
        self.creation_occurrence
    }

    /// `creationOccurrence(value)` (§15.2, §1.5): setting it discards the
    /// computed cell list and the pending sculpt request like the `tools`
    /// setter does (U-BF3); null is the default read-back.
    pub fn set_creation_occurrence(&mut self, occurrence: Option<OccurrenceId>) -> bool {
        self.creation_occurrence = occurrence;
        self.discard_cells_and_request();
        true
    }

    /// `targetBaseFeature()` (§15.2): null by default (§1.5).
    #[must_use]
    pub const fn target_base_feature(&self) -> Option<FeatureId> {
        self.target_base_feature
    }

    /// `targetBaseFeature(value)` (§15.2): stores the reference; null is the
    /// default read-back.
    pub const fn set_target_base_feature(&mut self, feature: Option<FeatureId>) -> bool {
        self.target_base_feature = feature;
        true
    }

    /// `isRemoveTools()` (§15.2): delete the tool bodies as part of the
    /// feature; default **false** (U-BF3).
    #[must_use]
    pub const fn is_remove_tools(&self) -> bool {
        self.is_remove_tools
    }

    /// `isRemoveTools(value)` (§15.2).
    pub const fn set_is_remove_tools(&mut self, remove: bool) {
        self.is_remove_tools = remove;
    }

    /// `cancel()` (§15.1): cancels a live sculpt request if
    /// present and ends without committing. The normal return is **true even
    /// without a request**.
    pub fn cancel(&mut self) -> bool {
        if matches!(self.request, SculptRequest::Pending) {
            self.request = SculptRequest::None;
        }
        true
    }

    /// `bRepCells()` (§15.2): the collection wrapper. Cell
    /// generation is lazy: counting or indexing the wrapper rebuilds the list
    /// when the stored cell count is zero (§15.3).
    pub fn b_rep_cells<'a>(&'a mut self, comp: &'a Component) -> BRepCells<'a> {
        BRepCells::for_input(self, comp)
    }

    /// The request state (§15.1): diagnostics and tests.
    #[must_use]
    pub const fn request(&self) -> SculptRequest {
        self.request
    }

    /// The stored cells (§15.3) after generation; `None` before the first
    /// count or index access.
    #[must_use]
    pub fn cells(&self) -> Option<&[BRepCell]> {
        self.cells.as_deref()
    }

    /// The discard the `tools`/`creationOccurrence` setters run after storing
    /// (§15.2, U-BF3): the computed cell list and the
    /// pending sculpt request. A committed request is not pending and stays.
    fn discard_cells_and_request(&mut self) {
        self.cells = None;
        if matches!(self.request, SculptRequest::Pending) {
            self.request = SculptRequest::None;
        }
    }

    /// The lazy builder (§15.2, §15.3), run when the cells are counted or
    /// indexed and none are stored: the tools are split into cells
    /// ([`compute_cells`]), every cell starts unselected, and the sculpt
    /// request starts. A failed generation gives code **2** (§15.1).
    pub(crate) fn generate_cells(&mut self, comp: &Component) -> Result<(), FeatureError> {
        self.cells = Some(compute_cells(comp, &self.tools)?);
        // Generation creates the sculpt request and starts the transaction
        // (§15.1).
        self.request = SculptRequest::Pending;
        Ok(())
    }
}

impl Default for BoundaryFillFeatureInput {
    fn default() -> Self {
        Self::new()
    }
}

impl Drop for BoundaryFillFeatureInput {
    /// §15.1: destruction destroys any
    /// remaining request and aborts a still-open transaction on the recorded
    /// asset. A committed request survives the input; a pending one is
    /// aborted — the feature is never created and the model stays healthy
    /// (U-BF1 E: releasing the selected input without `add` or `cancel` left
    /// zero boundary fills and allowed a healthy cut).
    fn drop(&mut self) {
        if matches!(self.request, SculptRequest::Pending) {
            self.request = SculptRequest::None;
        }
    }
}

// ---------------------------------------------------------------------------
// BoundaryFillState (the §6.3 state pattern)
// ---------------------------------------------------------------------------

/// The feature-side state (the §6.3 state pattern): the settled inputs plus
/// the committed cells and the pending-selection bookkeeping (§15.4).
#[derive(Clone, Debug)]
pub struct BoundaryFillState {
    tools: Vec<BoundaryFillTool>,
    operation: FeatureOperations,
    is_remove_tools: bool,
    /// The committed cells with their selections (§15.4).
    cells: Vec<BRepCell>,
    /// The edit session: opened by reading the feature's cells, holding a
    /// copy of the committed cells that selection edits change, released by
    /// every `applyCellChanges`.
    session: RefCell<Option<Vec<BRepCell>>>,
}

impl BoundaryFillState {
    pub(crate) fn new(input: &BoundaryFillFeatureInput) -> Self {
        Self {
            tools: input.tools.clone(),
            operation: input.operation,
            is_remove_tools: input.is_remove_tools,
            cells: input.cells.clone().unwrap_or_default(),
            session: RefCell::new(None),
        }
    }

    /// The stored tools.
    #[must_use]
    pub fn tools(&self) -> &[BoundaryFillTool] {
        &self.tools
    }

    /// The stored operation.
    #[must_use]
    pub const fn operation(&self) -> FeatureOperations {
        self.operation
    }

    /// The stored `isRemoveTools`.
    #[must_use]
    pub const fn is_remove_tools(&self) -> bool {
        self.is_remove_tools
    }

    /// The committed cells with their selections (§15.4).
    #[must_use]
    pub fn cells(&self) -> &[BRepCell] {
        &self.cells
    }

    /// Whether an edit session is open (§15.4).
    #[must_use]
    pub fn has_edit_session(&self) -> bool {
        self.session.borrow().is_some()
    }

    /// Opens the edit session, pre-filled with the committed cells and their
    /// selections, unless one is open.
    pub(crate) fn open_session(&self) {
        let mut session = self.session.borrow_mut();
        if session.is_none() {
            *session = Some(self.cells.clone());
        }
    }

    /// The cells the feature's cell collection shows: the edit session's when
    /// one is open, else the committed ones.
    pub(crate) fn edit_cells(&self) -> Vec<BRepCell> {
        self.session
            .borrow()
            .clone()
            .unwrap_or_else(|| self.cells.clone())
    }

    pub(crate) const fn set_operation(&mut self, operation: FeatureOperations) {
        self.operation = operation;
    }

    pub(crate) const fn set_is_remove_tools(&mut self, remove: bool) {
        self.is_remove_tools = remove;
    }

    /// §15.4: setting the feature's `tools` clears all current selections. The
    /// setter re-executes the feature as an edit request (§1.6), so no
    /// selection edit stays pending afterwards.
    pub(crate) fn set_tools(&mut self, tools: Vec<BoundaryFillTool>) {
        self.tools = tools;
        for cell in &mut self.cells {
            cell.set_selected(false);
        }
        *self.session.get_mut() = None;
    }

    /// The selection edit (§15.4) in the edit session, which it opens when
    /// none is open: index out of range fails with code 3; the edit stays in
    /// the session until `applyCellChanges` commits it.
    pub(crate) fn mark_selection(
        &mut self,
        index: usize,
        selected: bool,
    ) -> Result<(), FeatureError> {
        self.open_session();
        let session = self.session.get_mut();
        let cell = session
            .as_mut()
            .and_then(|cells| cells.get_mut(index))
            .ok_or(FeatureError::BadIndex)?;
        cell.set_selected(selected);
        Ok(())
    }

    /// Releases the edit session and returns its cells.
    pub(crate) fn take_session(&mut self) -> Option<Vec<BRepCell>> {
        self.session.get_mut().take()
    }

    pub(crate) fn commit_cells(&mut self, cells: Vec<BRepCell>) {
        self.cells = cells;
    }
}

// ---------------------------------------------------------------------------
// BoundaryFillFeature (§15.4, §28)
// ---------------------------------------------------------------------------

/// `BoundaryFillFeature` (§15.4, §28): the feature-side handle. Setters are
/// associated functions taking `&mut Component` (the fillet/loft pattern):
/// every one runs the shared roll-back gate (§1.6) first.
#[derive(Clone, Copy, Debug)]
pub struct BoundaryFillFeature<'a> {
    comp: &'a Component,
    feature: FeatureId,
}

impl<'a> BoundaryFillFeature<'a> {
    pub(crate) const fn new(comp: &'a Component, feature: FeatureId) -> Self {
        Self { comp, feature }
    }

    /// The feature id.
    #[must_use]
    pub const fn id(&self) -> FeatureId {
        self.feature
    }

    fn state(&self) -> Result<&'a BoundaryFillState, FeatureError> {
        self.comp
            .boundary_fill_state(self.feature)
            .ok_or(FeatureError::EmptySlot)
    }

    /// `tools()` (§15.4) [RB]: gated — code 3 when the marker is not
    /// immediately before the feature.
    pub fn tools(&self) -> Result<&'a [BoundaryFillTool], FeatureError> {
        self.comp.rollback_state(self.feature).check()?;
        Ok(self.state()?.tools())
    }

    /// `bRepCells()` (§15.4): valid only with the marker immediately before
    /// the feature (gated). Reading it opens the edit session, pre-filled
    /// with the committed selection; after changing `isSelected` on cells,
    /// call [`BoundaryFillFeature::apply_cell_changes`].
    pub fn b_rep_cells(&self) -> Result<BRepCells<'a>, FeatureError> {
        self.comp.rollback_state(self.feature).check()?;
        self.state()?.open_session();
        Ok(BRepCells::for_feature(self.comp, self.feature))
    }

    /// `operation()` (§15.4): the read path is ungated — the failure-site list
    /// gates `BoundaryFillFeature.operation` (a setter; §1.6, §24.7), and the
    /// §15.4 table leaves the getter unmarked.
    #[must_use]
    pub fn operation(&self) -> Option<FeatureOperations> {
        self.state().ok().map(BoundaryFillState::operation)
    }

    /// `isRemoveTools()` (§15.4): the read path is ungated — the §15.4 marker
    /// "[RB on set]" limits the gate to the setter.
    #[must_use]
    pub fn is_remove_tools(&self) -> Option<bool> {
        self.state().ok().map(BoundaryFillState::is_remove_tools)
    }

    /// The cell-selection edit the API makes through `BRepCell.isSelected`
    /// (§15.4), in the edit session (opened here when none is open). Not
    /// roll-back gated; the edit stays in the session until
    /// [`BoundaryFillFeature::apply_cell_changes`] commits it. Index out of
    /// range fails with code 3.
    pub fn set_cell_selected(
        comp: &mut Component,
        feature: FeatureId,
        index: usize,
        selected: bool,
    ) -> Result<(), FeatureError> {
        let Some(state) = comp.boundary_fill_state_mut(feature) else {
            return Err(FeatureError::EmptySlot);
        };
        state.mark_selection(index, selected)
    }

    /// `tools(value)` (§15.4) [RB]: setting it clears all current selections.
    pub fn set_tools(
        comp: &mut Component,
        feature: FeatureId,
        tools: Vec<BoundaryFillTool>,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        comp.check_body_inputs(&tool_bodies(&tools))?;
        // Resolve removed tools from the snapshot without changing live
        // bodies until the new arrangement has succeeded.
        let cells = if tools.is_empty() {
            Vec::new()
        } else {
            arrangement(comp, &tools, comp.feature_inputs(feature))?
        };
        if let Some(state) = comp.boundary_fill_state_mut(feature) {
            state.set_tools(tools);
            state.cells = cells;
        }
        mark_recompute(comp, feature);
        Ok(())
    }

    /// `operation(value)` (§15.4): gated (the failure-site list, §24.7; the
    /// header leaves the gate unmarked, §1.6).
    pub fn set_operation(
        comp: &mut Component,
        feature: FeatureId,
        operation: FeatureOperations,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        if let Some(state) = comp.boundary_fill_state_mut(feature) {
            state.set_operation(operation);
        }
        mark_recompute(comp, feature);
        Ok(())
    }

    /// `operation(value)` (§15.4) from the raw API integer: the gate runs
    /// first (code 3 when not rolled back), then the enum range check (code 3
    /// above 4, §24.7).
    pub fn set_operation_raw(
        comp: &mut Component,
        feature: FeatureId,
        operation: i32,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        match FeatureOperations::from_api_value(operation) {
            Some(op) => {
                if let Some(state) = comp.boundary_fill_state_mut(feature) {
                    state.set_operation(op);
                }
                mark_recompute(comp, feature);
                Ok(())
            }
            None => Err(FeatureError::EnumOutOfRange("operation")),
        }
    }

    /// `isRemoveTools(value)` (§15.4) [RB on set].
    pub fn set_is_remove_tools(
        comp: &mut Component,
        feature: FeatureId,
        remove: bool,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(feature).check()?;
        if let Some(state) = comp.boundary_fill_state_mut(feature) {
            state.set_is_remove_tools(remove);
        }
        mark_recompute(comp, feature);
        Ok(())
    }

    /// `applyCellChanges()` (§15.4): commits the edit session's selection to
    /// the feature. A direct design returns false without error; then the
    /// gate (code 3); no edit session (code 3); a session with no cells (code
    /// 2); a session with every cell deselected (code 3); a new-component
    /// operation, which an edit cannot run (code 3). The session is released
    /// whether the apply succeeds or fails.
    pub fn apply_cell_changes(
        comp: &mut Component,
        feature: FeatureId,
    ) -> Result<bool, FeatureError> {
        if !comp.is_parametric_component() {
            return Ok(false);
        }
        comp.rollback_state(feature).check()?;
        let Some(state) = comp.boundary_fill_state_mut(feature) else {
            return Err(FeatureError::EmptySlot);
        };
        let Some(cells) = state.take_session() else {
            return Err(FeatureError::RequestFailed(
                "there are no cell changes to apply: read the cells first",
            ));
        };
        if cells.is_empty() {
            return Err(FeatureError::InternalValidation(
                "the cell edit holds no cells",
            ));
        }
        check_selected_cells(&cells)?;
        if state.operation() == FeatureOperations::NewComponentFeatureOperation {
            return Err(FeatureError::RequestFailed(
                "an edit cannot create a new component",
            ));
        }
        state.commit_cells(cells);
        mark_recompute(comp, feature);
        Ok(true)
    }
}

// ---------------------------------------------------------------------------
// BoundaryFillFeatures (§15.1, §28)
// ---------------------------------------------------------------------------

/// `BoundaryFillFeatures` (§15.1, §28): the typed collection of boundary fill
/// features. Creation is through the [`add_boundary_fill`] associated function
/// taking `&mut Component` (the loft pattern); failed calls are recorded into
/// the last-error sink (§24).
#[derive(Clone, Copy, Debug)]
pub struct BoundaryFillFeatures<'a> {
    comp: &'a Component,
}

impl<'a> BoundaryFillFeatures<'a> {
    /// The collection view of a component.
    #[must_use]
    pub const fn new(comp: &'a Component) -> Self {
        Self { comp }
    }

    /// The boundary fill features in creation order (§15.1).
    fn live_ids(&self) -> Vec<FeatureId> {
        self.comp
            .iter_creation_order()
            .filter(|f| f.class() == FeatureClass::BoundaryFill)
            .map(Feature::id)
            .collect()
    }

    /// `item(index)`: index out of range → code 3, a dead slot → code 2 (§1.2).
    pub fn item(&self, index: usize) -> Result<BoundaryFillFeature<'a>, FeatureError> {
        let Some(&id) = self.live_ids().get(index) else {
            return Err(FeatureError::BadIndex);
        };
        Ok(BoundaryFillFeature::new(self.comp, id))
    }

    /// `count`: the live boundary fill features.
    #[must_use]
    pub fn count(&self) -> usize {
        self.live_ids().len()
    }

    /// `itemByName(name)`: an unknown name is `None` without error (§1.2).
    #[must_use]
    pub fn item_by_name(&self, name: &str) -> Option<BoundaryFillFeature<'a>> {
        let id = self
            .live_ids()
            .into_iter()
            .find(|id| self.comp.feature(*id).is_some_and(|f| f.name() == name))?;
        Some(BoundaryFillFeature::new(self.comp, id))
    }

    /// §15.2 `createInput(tools, operation)`: the input with the tools and the
    /// operation stored (`createInput` stores the operation through the input
    /// setter, §15.2).
    #[must_use]
    pub fn create_input(
        tools: Vec<BoundaryFillTool>,
        operation: FeatureOperations,
    ) -> BoundaryFillFeatureInput {
        let mut input = BoundaryFillFeatureInput::new();
        input.tools = tools;
        input.operation = operation;
        input
    }

    /// §15.2 `createInput(tools, operation)` from the raw API: null tools fail
    /// with code 3 (§24.7); an operation above 4 fails the input setter and
    /// `createInput` reports code **2** (not 3), returning null (§15.2).
    pub fn create_input_raw(
        tools: Option<Vec<BoundaryFillTool>>,
        operation: i32,
    ) -> Result<BoundaryFillFeatureInput, FeatureError> {
        let Some(tools) = tools else {
            return Err(FeatureError::NullArgument("tools"));
        };
        match FeatureOperations::from_api_value(operation) {
            Some(op) => Ok(BoundaryFillFeatures::create_input(tools, op)),
            None => Err(FeatureError::InternalValidation(
                "the operation is out of range for createInput",
            )),
        }
    }

    /// §15.1 `add(input)`: commits the pending transaction and creates the
    /// feature. The input records the commit (§15.1) — the signature takes
    /// `&mut` for that state, where the loft `add` takes `&` (loft has no
    /// transaction protocol).
    pub fn add(
        comp: &mut Component,
        input: &mut BoundaryFillFeatureInput,
    ) -> Result<FeatureId, FeatureError> {
        add_boundary_fill(comp, input)
    }
}

// ---------------------------------------------------------------------------
// The creation routine (§15.1, §15.2)
// ---------------------------------------------------------------------------

/// §15.1 `add(input)`: the failed calls are recorded into the last-error sink
/// (§24) before they are returned.
pub fn add_boundary_fill(
    comp: &mut Component,
    input: &mut BoundaryFillFeatureInput,
) -> Result<FeatureId, FeatureError> {
    match create_boundary_fill(comp, input) {
        Ok(id) => {
            // The commit (§15.1): the shared end routine destroys the request
            // before committing; the input keeps the committed state.
            input.request = SculptRequest::Committed;
            Ok(id)
        }
        Err(err) => {
            record_feature_error(&err);
            Err(err)
        }
    }
}

/// The creation checks and the feature creation (§15.1, §15.2), in order:
/// the target base feature, the removed tool bodies and creation occurrence
/// (code 3), then at least one selected cell (code 3). The add never generates
/// cells: an input whose cells were never listed has none selected.
fn create_boundary_fill(
    comp: &mut Component,
    input: &mut BoundaryFillFeatureInput,
) -> Result<FeatureId, FeatureError> {
    if let Some(target) = input.target_base_feature {
        comp.check_target_base_feature(target)?;
    }
    // §3.5: a tool body or creation occurrence an active Remove has removed
    // is absent in the current timeline state (code 3).
    comp.check_body_inputs(&tool_bodies(&input.tools))?;
    comp.check_occurrence_inputs(&input.creation_occurrence)?;
    check_selected_cells(input.cells.as_deref().unwrap_or_default())?;
    let state = BoundaryFillState::new(input);
    let inputs = crate::body_ops::InputSnapshot::capture_all(comp);
    let planned = plan(&inputs, &state)?;
    // The modeling class (the sculpt feature) takes its default
    // name from the string key `SculptFeatureName` (U-BF4); the class carries
    // no §24.6 role parameters.
    let id = comp.add_feature(FeatureClass::BoundaryFill);
    // The state is stored on parametric designs only (the §6.3 state pattern).
    if comp.is_parametric_component() {
        comp.set_boundary_fill_state(id, state);
        comp.set_feature_inputs(id, inputs);
    }
    crate::body_ops::apply_planned(comp, id, planned)?;
    Ok(id)
}

// ---------------------------------------------------------------------------
// Cell generation
// ---------------------------------------------------------------------------

/// How far a cell face may sit from a tool and still count as bounded by it
/// (cm).
const TOUCH_TOL: f64 = 1e-7;

/// The closed regions the tools divide space into, in generation order.
///
/// Every closed planar tool body takes part with its own copy: space is split
/// by all bodies at once, so each region lies inside one fixed set of bodies
/// and outside the rest, and a region in several disconnected pieces gives
/// one cell per piece. Every construction plane with registered geometry
/// then cuts the regions it crosses into the part on each side; a plane on
/// its own encloses nothing. A cell's source tools are the tools its
/// boundary lies on, and its cell body is a transient body of its own.
///
/// A body tool without registered planar closed geometry cannot be split and
/// gives one cell bounded by itself, without a cell body.
///
/// # Errors
/// Code 2 when the tools enclose no region, or a region cannot be built.
pub(crate) fn compute_cells(
    comp: &Component,
    tools: &[BoundaryFillTool],
) -> Result<Vec<BRepCell>, FeatureError> {
    arrangement(comp, tools, None)
}

fn arrangement(
    comp: &Component,
    tools: &[BoundaryFillTool],
    inputs: Option<&crate::body_ops::InputSnapshot>,
) -> Result<Vec<BRepCell>, FeatureError> {
    let geometry = |id| {
        inputs
            .and_then(|i| i.body(id))
            .or_else(|| comp.body_geometry(id))
    };
    if let Some(cells) = curved_cells(&geometry, tools)? {
        return Ok(cells);
    }
    let mut solids: Vec<(BoundaryFillTool, Vec<Polygon>)> = Vec::new();
    let mut planes: Vec<(BoundaryFillTool, cw_geom::Plane)> = Vec::new();
    let mut unresolved: Vec<BoundaryFillTool> = Vec::new();
    for tool in tools {
        match tool {
            BoundaryFillTool::BRepBody(id) => {
                let polygons = geometry(*id)
                    .and_then(|body| body_polygons(body.topology(), body.body_id()).ok())
                    .filter(|polygons| !polygons.is_empty());
                match polygons {
                    Some(polygons) => solids.push((*tool, polygons)),
                    None => unresolved.push(*tool),
                }
            }
            BoundaryFillTool::ConstructionPlane(id) => {
                if let Some(plane) = comp.plane_geometry(*id) {
                    planes.push((*tool, *plane));
                }
            }
        }
    }

    // The arrangement of the bodies: each region inside a fixed set of them.
    let mut regions: Vec<Vec<Polygon>> = Vec::new();
    let mut covered: Option<Vec<Polygon>> = None;
    for (_, solid) in &solids {
        let mut next = Vec::with_capacity(regions.len() * 2 + 1);
        let mut overlaps = Vec::new();
        for region in regions {
            push_non_empty(
                &mut overlaps,
                csg(region.clone(), solid.clone(), CsgOp::Intersect),
            );
            push_non_empty(&mut next, csg(region, solid.clone(), CsgOp::Subtract));
        }
        let fresh = match &covered {
            Some(covered) => csg(solid.clone(), covered.clone(), CsgOp::Subtract),
            None => solid.clone(),
        };
        push_non_empty(&mut next, fresh);
        next.extend(overlaps);
        covered = Some(match covered {
            Some(covered) => csg(covered, solid.clone(), CsgOp::Union),
            None => solid.clone(),
        });
        regions = next;
    }

    // Each plane cuts the regions it crosses.
    for (_, plane) in &planes {
        let mut next = Vec::with_capacity(regions.len());
        for region in regions {
            let (below, above) = split_by_plane(&region, plane);
            if below.is_empty() || above.is_empty() {
                next.push(region);
            } else {
                next.push(below);
                next.push(above);
            }
        }
        regions = next;
    }

    let mut cells = Vec::new();
    for region in &regions {
        for shells in connected_cells(polygons_to_shells(region)?) {
            let faces: Vec<PlanarFace> = shells
                .iter()
                .flat_map(|shell| shell.faces.iter().cloned())
                .collect();
            let centers: Vec<Point3> = faces_polygons(&faces).iter().map(Polygon::center).collect();
            let source_tools = tools
                .iter()
                .copied()
                .filter(|tool| {
                    if let Some((_, polygons)) = solids.iter().find(|(t, _)| t == tool) {
                        return centers
                            .iter()
                            .any(|c| polygons.iter().any(|p| p.contains(*c, TOUCH_TOL)));
                    }
                    if let Some((_, plane)) = planes.iter().find(|(t, _)| t == tool) {
                        return centers
                            .iter()
                            .any(|c| plane.distance_to(*c).abs() < TOUCH_TOL);
                    }
                    false
                })
                .collect();
            let mut body = cw_brep::BRepBody::from_built_topology(build_topology(&shells)?);
            body.set_is_transient(true);
            cells.push(BRepCell::with_body(source_tools, body));
        }
    }
    cells.extend(unresolved.into_iter().map(|tool| BRepCell::new(vec![tool])));
    if cells.is_empty() {
        return Err(FeatureError::InternalValidation(
            "the boundary fill tools define no closed region",
        ));
    }
    Ok(cells)
}

fn push_non_empty(regions: &mut Vec<Vec<Polygon>>, region: Vec<Polygon>) {
    if !region.is_empty() {
        regions.push(region);
    }
}

/// The parts of a region below and above a plane (against and along its
/// normal), each empty when the region has nothing on that side.
fn split_by_plane(region: &[Polygon], plane: &cw_geom::Plane) -> (Vec<Polygon>, Vec<Polygon>) {
    let origin = plane.origin();
    let n = plane.unit_normal();
    let Some(u) = plane.u_direction().try_normalized() else {
        return (Vec::new(), Vec::new());
    };
    let v = n.cross(u);
    let reach = region
        .iter()
        .flat_map(Polygon::points)
        .map(|p| (*p - origin).length())
        .fold(0.0_f64, f64::max)
        * 2.0
        + 1.0;
    let half =
        |rn: [f64; 2]| cuboid_polygons(origin, (u, v, n), [-reach, reach], [-reach, reach], rn);
    let below = csg(region.to_vec(), half([-reach, 0.0]), CsgOp::Intersect);
    let above = csg(region.to_vec(), half([0.0, reach]), CsgOp::Intersect);
    (below, above)
}

/// Groups shells into cells: every outer shell is a cell, with the void
/// shells that lie inside it.
fn connected_cells(shells: Vec<ShellSpec>) -> Vec<Vec<ShellSpec>> {
    let (voids, outers): (Vec<ShellSpec>, Vec<ShellSpec>) =
        shells.into_iter().partition(|shell| shell.void);
    let mut cells: Vec<Vec<ShellSpec>> = outers.into_iter().map(|shell| vec![shell]).collect();
    for void in voids {
        let (lo, hi) = shell_bounds(&void);
        let home = cells.iter().position(|cell| {
            let (clo, chi) = shell_bounds(&cell[0]);
            (0..3).all(|i| clo[i] <= lo[i] + TOUCH_TOL && hi[i] <= chi[i] + TOUCH_TOL)
        });
        if let Some(home) = home {
            cells[home].push(void);
        }
    }
    cells
}

/// The axis-aligned bounds of a shell's vertices.
fn shell_bounds(shell: &ShellSpec) -> ([f64; 3], [f64; 3]) {
    let mut lo = [f64::INFINITY; 3];
    let mut hi = [f64::NEG_INFINITY; 3];
    for face in &shell.faces {
        for ring in &face.loops {
            for (p, _) in ring {
                for (i, c) in [p.x, p.y, p.z].into_iter().enumerate() {
                    lo[i] = lo[i].min(c);
                    hi[i] = hi[i].max(c);
                }
            }
        }
    }
    (lo, hi)
}

// ---------------------------------------------------------------------------
// Local helpers (the loft.rs pattern)
// ---------------------------------------------------------------------------

/// The BRep bodies among boundary-fill tools (§3.5: the removed-body check
/// reads them).
fn tool_bodies(tools: &[BoundaryFillTool]) -> Vec<BodyId> {
    tools
        .iter()
        .filter_map(|tool| match tool {
            BoundaryFillTool::BRepBody(body) => Some(*body),
            BoundaryFillTool::ConstructionPlane(_) => None,
        })
        .collect()
}

/// A boundary fill keeps the selected cells: with none selected there is
/// nothing to fill (code 3).
fn check_selected_cells(cells: &[BRepCell]) -> Result<(), FeatureError> {
    if cells.iter().any(BRepCell::is_selected) {
        Ok(())
    } else {
        Err(FeatureError::RequestFailed(
            "select at least one cell to fill",
        ))
    }
}

/// Keep curved boundaries analytic when the kernel supports the pair.
/// The two exclusive regions precede the common one in selection order.
fn curved_cells<'a>(
    geometry: &impl Fn(BodyId) -> Option<&'a cw_brep::BRepBody>,
    tools: &[BoundaryFillTool],
) -> Result<Option<Vec<BRepCell>>, FeatureError> {
    use crate::body_ops::{boolean, is_solid_body, lumps};
    use cw_brep::BooleanType::{Difference, Intersection};
    let mut bodies = Vec::new();
    for tool in tools {
        let BoundaryFillTool::BRepBody(id) = tool else {
            return Ok(None);
        };
        let Some(body) = geometry(*id) else {
            return Ok(None);
        };
        if !is_solid_body(body) {
            return Ok(None);
        }
        bodies.push(body);
    }
    if !bodies.iter().any(|b| {
        b.topology()
            .parts()
            .faces
            .iter()
            .any(|f| !matches!(f.surface, cw_geom::Surface::Plane(_)))
    }) {
        return Ok(None);
    }
    let mut cells = Vec::new();
    let mut append = |body: &cw_brep::BRepBody, sources: Vec<BoundaryFillTool>| {
        for mut piece in lumps(body) {
            piece.set_is_transient(true);
            cells.push(BRepCell::with_body(sources.clone(), piece));
        }
    };
    match bodies.as_slice() {
        [body] => append(body, tools.to_vec()),
        [a, b] => {
            let Some(common) = boolean(a, b, Intersection)? else {
                append(a, vec![tools[0]]);
                append(b, vec![tools[1]]);
                return Ok(Some(cells));
            };
            for (left, right) in [(a, b), (b, a)] {
                if let Some(body) = boolean(left, right, Difference)? {
                    append(&body, tools.to_vec());
                }
            }
            append(&common, tools.to_vec());
        }
        _ => return Ok(None),
    }
    Ok(Some(cells))
}

fn plan(
    inputs: &crate::body_ops::InputSnapshot,
    state: &BoundaryFillState,
) -> Result<Option<crate::body_ops::BodyOutcome>, FeatureError> {
    use crate::body_ops::{boolean, lumps};
    use cw_brep::BooleanType;
    let mut selected = state.cells.iter().filter(|cell| cell.selected);
    let Some(mut shape) = selected.next().and_then(BRepCell::cell_body).cloned() else {
        return Ok(None);
    };
    for cell in selected {
        let Some(other) = cell.cell_body() else {
            return Ok(None);
        };
        shape = boolean(&shape, other, BooleanType::Union)?.ok_or(
            FeatureError::InternalValidation("the selected cells cannot be joined"),
        )?;
    }
    let mut outcome = if matches!(
        state.operation,
        FeatureOperations::NewBodyFeatureOperation
            | FeatureOperations::NewComponentFeatureOperation
    ) {
        crate::body_ops::BodyOutcome {
            bodies: lumps(&shape).into_iter().map(|b| (None, b)).collect(),
            new_component: state.operation == FeatureOperations::NewComponentFeatureOperation,
            ..Default::default()
        }
    } else {
        crate::sections::outcome(inputs, &shape, state.operation, &[])?
    };
    if state.is_remove_tools {
        let remove = tool_bodies(&state.tools);
        outcome
            .bodies
            .retain(|(id, _)| id.is_none_or(|id| !remove.contains(&id)));
        outcome.removed.extend(remove);
    }
    Ok(Some(outcome))
}

fn mark_recompute(comp: &mut Component, id: FeatureId) {
    if let Some(f) = comp.feature_mut(id) {
        f.recompute_pending = true;
    }
    crate::body_ops::recompute_with(comp, id, |comp, inputs| {
        let Some(state) = comp.boundary_fill_state(id) else {
            return Ok(None);
        };
        plan(inputs, state)
    });
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;
    use crate::component::ComponentId;
    use crate::error::FeatureErrorCode;
    use cw_math::Vector3;

    fn body(i: u32) -> BodyId {
        BodyId::new(i)
    }

    /// A unit cube with its low corner at `(x, 0, 0)`.
    fn unit_cube(x: f64) -> cw_brep::BRepBody {
        let obb = cw_brep::OrientedBoundingBox3D::create(
            Point3::new(x + 0.5, 0.5, 0.5),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            1.0,
            1.0,
            1.0,
        )
        .unwrap();
        cw_brep::TemporaryBRepManager::get()
            .create_box(&obb)
            .unwrap()
    }

    /// A component with two disjoint unit cubes, bodies 0 (x in [0, 1]) and
    /// 1 (x in [2, 3]), and construction plane 1 at z = 0.5.
    fn fixture() -> Component {
        let mut comp = Component::new();
        comp.register_body_geometry(body(0), unit_cube(0.0));
        comp.register_body_geometry(body(1), unit_cube(2.0));
        comp.register_plane_geometry(
            PlaneId(1),
            cw_geom::Plane::create(Point3::new(0.0, 0.0, 0.5), Vector3::new(0.0, 0.0, 1.0))
                .unwrap(),
        );
        comp
    }

    /// The two cubes.
    fn tools2() -> Vec<BoundaryFillTool> {
        vec![
            BoundaryFillTool::BRepBody(body(0)),
            BoundaryFillTool::BRepBody(body(1)),
        ]
    }

    fn new_body_input() -> BoundaryFillFeatureInput {
        BoundaryFillFeatures::create_input(tools2(), FeatureOperations::NewBodyFeatureOperation)
    }

    fn cell_volume(cell: &BRepCell) -> f64 {
        crate::polyhedral::signed_volume(cell.cell_body().unwrap().topology()).unwrap()
    }

    /// A committed boundary fill feature with cell 0 selected.
    fn added(comp: &mut Component) -> FeatureId {
        let mut input = new_body_input();
        input.b_rep_cells(comp).set_selected(0, true).unwrap();
        add_boundary_fill(comp, &mut input).unwrap()
    }

    /// §15.2/U-BF3: the constructor defaults are the settled
    /// shape: operation 3 (NewBody), `isRemoveTools` false.
    #[test]
    fn input_defaults_are_the_constructor_settled() {
        let input = BoundaryFillFeatureInput::new();
        assert_eq!(input.operation().api_value(), 3);
        assert!(!input.is_remove_tools());
        assert!(input.tools().is_empty());
        assert!(input.cells().is_none());
        assert_eq!(input.request(), SculptRequest::None);
        assert_eq!(input.creation_occurrence(), None);
        assert_eq!(input.target_base_feature(), None);
    }

    /// §15.2: `createInput` stores tools and operation; an operation above 4
    /// fails it with code 2 (not 3), null tools with code 3.
    #[test]
    fn create_input_stores_tools_and_operation() {
        let input =
            BoundaryFillFeatures::create_input(tools2(), FeatureOperations::CutFeatureOperation);
        assert_eq!(input.tools().len(), 2);
        assert_eq!(input.operation(), FeatureOperations::CutFeatureOperation);

        let err = BoundaryFillFeatures::create_input_raw(None, 3).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        let err = BoundaryFillFeatures::create_input_raw(Some(tools2()), 5).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::InternalValidationError);
        assert!(BoundaryFillFeatures::create_input_raw(Some(tools2()), 4).is_ok());
        assert!(BoundaryFillFeatures::create_input_raw(Some(tools2()), 0).is_ok());
    }

    /// Cell generation is lazy and starts the request; tools that enclose
    /// nothing fail it with code 2. Two disjoint cubes give one cell each,
    /// bounded by that cube, with a unit-volume cell body.
    #[test]
    fn cell_generation_is_lazy() {
        let comp = fixture();
        let mut empty = BoundaryFillFeatures::create_input(
            Vec::new(),
            FeatureOperations::NewBodyFeatureOperation,
        );
        let err = empty.b_rep_cells(&comp).count().unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::InternalValidationError);
        assert_eq!(empty.request(), SculptRequest::None);

        let mut input = new_body_input();
        assert_eq!(input.request(), SculptRequest::None);
        assert_eq!(input.b_rep_cells(&comp).count().unwrap(), 2);
        assert_eq!(input.request(), SculptRequest::Pending);
        assert_eq!(input.b_rep_cells(&comp).count().unwrap(), 2);
        for (index, tool) in tools2().into_iter().enumerate() {
            let cell = input.b_rep_cells(&comp).item(index).unwrap();
            assert_eq!(cell.source_tools(), &[tool]);
            assert!(!cell.is_selected());
            assert!((cell_volume(&cell) - 1.0).abs() < 1e-9);
        }
    }

    /// A plane on its own encloses nothing (code 2); a cube and a plane
    /// through it give two half cubes, each bounded by both tools.
    #[test]
    fn a_plane_splits_the_cells_it_crosses() {
        let comp = fixture();
        let plane = BoundaryFillTool::ConstructionPlane(PlaneId(1));
        let mut alone = BoundaryFillFeatures::create_input(
            vec![plane],
            FeatureOperations::NewBodyFeatureOperation,
        );
        let err = alone.b_rep_cells(&comp).count().unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::InternalValidationError);

        let cube = BoundaryFillTool::BRepBody(body(0));
        let mut input = BoundaryFillFeatures::create_input(
            vec![cube, plane],
            FeatureOperations::NewBodyFeatureOperation,
        );
        assert_eq!(input.b_rep_cells(&comp).count().unwrap(), 2);
        for index in 0..2 {
            let cell = input.b_rep_cells(&comp).item(index).unwrap();
            assert_eq!(cell.source_tools(), &[cube, plane]);
            assert!((cell_volume(&cell) - 0.5).abs() < 1e-9);
        }
    }

    /// Two overlapping cubes split space into the overlap and the two
    /// remainders; the overlap is bounded by both cubes.
    #[test]
    fn overlapping_bodies_give_their_arrangement() {
        let mut comp = Component::new();
        comp.register_body_geometry(body(0), unit_cube(0.0));
        comp.register_body_geometry(body(1), unit_cube(0.5));
        let mut input = new_body_input();
        assert_eq!(input.b_rep_cells(&comp).count().unwrap(), 3);
        let cells: Vec<BRepCell> = (0..3)
            .map(|i| input.b_rep_cells(&comp).item(i).unwrap())
            .collect();
        for cell in &cells {
            assert!((cell_volume(cell) - 0.5).abs() < 1e-9);
        }
        assert_eq!(
            cells.iter().filter(|c| c.source_tools().len() == 2).count(),
            3,
            "each remainder touches the other cube along the overlap"
        );
    }

    /// A body tool without registered geometry still gives one cell bounded by
    /// itself, without a cell body.
    #[test]
    fn an_unresolved_body_gives_its_own_cell() {
        let comp = Component::new();
        let mut input = BoundaryFillFeatures::create_input(
            vec![BoundaryFillTool::BRepBody(body(7))],
            FeatureOperations::NewBodyFeatureOperation,
        );
        let cell = input.b_rep_cells(&comp).item(0).unwrap();
        assert_eq!(cell.source_tools(), &[BoundaryFillTool::BRepBody(body(7))]);
        assert!(cell.cell_body().is_none());
    }

    /// §15.2/U-BF3: the `tools` setter stores, then discards the computed cell
    /// list and the pending sculpt request; `creationOccurrence` does the
    /// same; nothing recomputes at that moment.
    #[test]
    fn tools_and_occurrence_setters_discard_cells_and_request() {
        let comp = fixture();
        let mut input = new_body_input();
        assert_eq!(input.b_rep_cells(&comp).count().unwrap(), 2);
        input.b_rep_cells(&comp).set_selected(0, true).unwrap();

        input
            .set_tools(Some(vec![BoundaryFillTool::BRepBody(body(1))]))
            .unwrap();
        assert_eq!(input.request(), SculptRequest::None);
        assert!(input.cells().is_none());
        assert_eq!(input.b_rep_cells(&comp).count().unwrap(), 1);
        assert!(!input.b_rep_cells(&comp).item(0).unwrap().is_selected());

        // Null tools fail with code 3 (§24.7) and change nothing.
        assert!(input.set_tools(None).is_err());
        assert_eq!(input.tools().len(), 1);

        input.b_rep_cells(&comp).set_selected(0, true).unwrap();
        let occurrence = OccurrenceId(ComponentId::NULL, 7);
        assert!(input.set_creation_occurrence(Some(occurrence)));
        assert_eq!(input.request(), SculptRequest::None);
        assert_eq!(input.creation_occurrence(), Some(occurrence));
        assert!(!input.b_rep_cells(&comp).item(0).unwrap().is_selected());
    }

    /// §15.1: `cancel()` returns true even without a request and ends without
    /// committing.
    #[test]
    fn cancel_returns_true_and_aborts_the_request() {
        let comp = fixture();
        let mut input = new_body_input();
        assert!(input.cancel());
        assert_eq!(input.request(), SculptRequest::None);

        assert_eq!(input.b_rep_cells(&comp).count().unwrap(), 2);
        assert_eq!(input.request(), SculptRequest::Pending);
        assert!(input.cancel());
        assert_eq!(input.request(), SculptRequest::None);
        assert_eq!(input.b_rep_cells(&comp).count().unwrap(), 2);
    }

    /// U-BF1 B/F/G: an interleaved feature does not change the cell count; a
    /// second input can be created and cancelled before enumeration with the
    /// first still pending; the first input keeps its selection through `add`.
    #[test]
    fn interleaved_inputs_survive_cancel_and_add() {
        let mut comp = fixture();
        let mut a = new_body_input();
        assert_eq!(a.b_rep_cells(&comp).count().unwrap(), 2);
        a.b_rep_cells(&comp).set_selected(0, true).unwrap();

        let mut b = new_body_input();
        assert!(b.cancel());
        comp.add_feature(FeatureClass::Extrude);
        assert_eq!(a.b_rep_cells(&comp).count().unwrap(), 2);
        assert!(a.b_rep_cells(&comp).item(0).unwrap().is_selected());

        let id = add_boundary_fill(&mut comp, &mut a).unwrap();
        assert_eq!(a.request(), SculptRequest::Committed);
        assert_eq!(BoundaryFillFeatures::new(&comp).count(), 1);
        assert_eq!(BoundaryFillFeatures::new(&comp).item(0).unwrap().id(), id);
    }

    /// §15.3: `item` with an index ≥ `count` fails with code 3; the input-side
    /// selection edit works in place.
    #[test]
    fn brep_cells_item_and_selection_codes() {
        let comp = fixture();
        let mut input = new_body_input();
        assert_eq!(input.b_rep_cells(&comp).count().unwrap(), 2);
        let err = input.b_rep_cells(&comp).item(2).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert!(input.b_rep_cells(&comp).item(1).is_ok());

        input.b_rep_cells(&comp).set_selected(0, true).unwrap();
        assert!(input.b_rep_cells(&comp).item(0).unwrap().is_selected());
        assert!(!input.b_rep_cells(&comp).item(1).unwrap().is_selected());
        let err = input.b_rep_cells(&comp).set_selected(5, true).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    }

    /// §15.1: `add` commits the pending transaction and creates the feature;
    /// the committed cells keep their selections (§15.4).
    #[test]
    fn add_commits_and_creates_the_feature() {
        let mut comp = fixture();
        let mut input = new_body_input();
        input.b_rep_cells(&comp).set_selected(1, true).unwrap();

        let id = add_boundary_fill(&mut comp, &mut input).unwrap();
        assert_eq!(input.request(), SculptRequest::Committed);
        let features = BoundaryFillFeatures::new(&comp);
        assert_eq!(features.count(), 1);
        assert_eq!(features.item(0).unwrap().id(), id);
        assert_eq!(comp.feature(id).unwrap().name(), "BoundaryFill1");

        let state = comp.boundary_fill_state(id).unwrap();
        assert_eq!(state.cells().len(), 2);
        assert!(state.cells()[1].is_selected());
        assert!(!state.cells()[0].is_selected());
        assert_eq!(state.tools().len(), 2);
        assert_eq!(
            state.operation(),
            FeatureOperations::NewBodyFeatureOperation
        );
        assert!(!state.is_remove_tools());
    }

    /// `add` never generates cells: an input never listed, or listed with
    /// nothing selected, fails with code 3 and creates nothing.
    #[test]
    fn add_needs_a_selected_cell() {
        let mut comp = fixture();
        let mut input = new_body_input();
        let err = add_boundary_fill(&mut comp, &mut input).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert!(input.cells().is_none());
        assert_eq!(input.request(), SculptRequest::None);

        assert_eq!(input.b_rep_cells(&comp).count().unwrap(), 2);
        let err = add_boundary_fill(&mut comp, &mut input).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(BoundaryFillFeatures::new(&comp).count(), 0);
    }

    /// §15.1/U-BF1 E: releasing the selected input without `add` or `cancel`
    /// leaves zero boundary fills and keeps the model healthy; a fresh input
    /// on the same tools still works.
    #[test]
    fn drop_aborts_a_pending_request_without_creating_a_feature() {
        let mut comp = fixture();
        {
            let mut input = new_body_input();
            input.b_rep_cells(&comp).set_selected(0, true).unwrap();
            assert_eq!(input.request(), SculptRequest::Pending);
        }
        comp.add_feature(FeatureClass::Extrude);
        assert_eq!(BoundaryFillFeatures::new(&comp).count(), 0);
        let mut fresh = new_body_input();
        assert_eq!(fresh.b_rep_cells(&comp).count().unwrap(), 2);
    }

    /// §15.4: the `tools`/`bRepCells` readers are gated (code 3 when the
    /// marker is not immediately before the feature); `operation` and
    /// `isRemoveTools` read ungated.
    #[test]
    fn feature_readers_are_gated_where_the_map_says_so() {
        let mut comp = fixture();
        let id = added(&mut comp);

        let feature = BoundaryFillFeatures::new(&comp).item(0).unwrap();
        assert!(feature.tools().is_err());
        assert!(feature.b_rep_cells().is_err());
        assert_eq!(
            feature.operation(),
            Some(FeatureOperations::NewBodyFeatureOperation)
        );
        assert_eq!(feature.is_remove_tools(), Some(false));

        comp.roll_to(id).unwrap();
        let feature = BoundaryFillFeatures::new(&comp).item(0).unwrap();
        assert_eq!(feature.tools().unwrap().len(), 2);
        let mut cells = feature.b_rep_cells().unwrap();
        assert_eq!(cells.count().unwrap(), 2);
        // The edit-side cells start from the committed selection.
        assert!(cells.item(0).unwrap().is_selected());
        assert!(!cells.item(1).unwrap().is_selected());
    }

    /// §15.4: setting the feature's `tools` clears all current selections and
    /// releases the edit session.
    #[test]
    fn feature_set_tools_clears_selections() {
        let mut comp = fixture();
        let id = added(&mut comp);
        comp.roll_to(id).unwrap();

        BoundaryFillFeature::set_cell_selected(&mut comp, id, 1, true).unwrap();
        assert!(comp.boundary_fill_state(id).unwrap().has_edit_session());

        BoundaryFillFeature::set_tools(&mut comp, id, vec![BoundaryFillTool::BRepBody(body(1))])
            .unwrap();
        let state = comp.boundary_fill_state(id).unwrap();
        assert_eq!(state.tools().len(), 1);
        assert_eq!(state.cells().len(), 1);
        assert_eq!(state.cells()[0].source_tools(), state.tools());
        assert!(!state.cells()[0].is_selected());
        assert!(!state.has_edit_session());
        assert!(BoundaryFillFeature::apply_cell_changes(&mut comp, id).is_err());
    }

    /// `applyCellChanges`: the gate first, then code 3 without an edit
    /// session; reading the cells opens one and the apply commits it; every
    /// apply releases the session; all cells deselected fails with code 3.
    #[test]
    fn apply_cell_changes_needs_an_edit_session() {
        let mut comp = fixture();
        let id = added(&mut comp);

        let err = BoundaryFillFeature::apply_cell_changes(&mut comp, id).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);

        comp.roll_to(id).unwrap();
        let err = BoundaryFillFeature::apply_cell_changes(&mut comp, id).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);

        BoundaryFillFeatures::new(&comp)
            .item(0)
            .unwrap()
            .b_rep_cells()
            .unwrap();
        assert!(BoundaryFillFeature::apply_cell_changes(&mut comp, id).unwrap());
        assert!(!comp.boundary_fill_state(id).unwrap().has_edit_session());
        assert!(BoundaryFillFeature::apply_cell_changes(&mut comp, id).is_err());

        // Moving the selection to cell 1 commits it.
        BoundaryFillFeature::set_cell_selected(&mut comp, id, 0, false).unwrap();
        BoundaryFillFeature::set_cell_selected(&mut comp, id, 1, true).unwrap();
        assert!(BoundaryFillFeature::apply_cell_changes(&mut comp, id).unwrap());
        let state = comp.boundary_fill_state(id).unwrap();
        assert!(!state.cells()[0].is_selected());
        assert!(state.cells()[1].is_selected());

        // Deselecting everything fails, keeps the committed cells and releases
        // the session.
        BoundaryFillFeature::set_cell_selected(&mut comp, id, 1, false).unwrap();
        let err = BoundaryFillFeature::apply_cell_changes(&mut comp, id).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        let state = comp.boundary_fill_state(id).unwrap();
        assert!(state.cells()[1].is_selected());
        assert!(!state.has_edit_session());

        assert!(BoundaryFillFeature::set_cell_selected(&mut comp, id, 9, true).is_err());
    }

    /// §1.6/§24.7: every feature setter is gated; the raw operation form checks
    /// the enum range after the gate.
    #[test]
    fn feature_setters_are_gated() {
        let mut comp = fixture();
        let id = added(&mut comp);

        assert!(
            BoundaryFillFeature::set_operation(
                &mut comp,
                id,
                FeatureOperations::CutFeatureOperation
            )
            .is_err()
        );
        assert!(BoundaryFillFeature::set_is_remove_tools(&mut comp, id, true).is_err());
        assert!(BoundaryFillFeature::set_tools(&mut comp, id, tools2()).is_err());
        assert!(BoundaryFillFeature::set_operation_raw(&mut comp, id, 0).is_err());

        comp.roll_to(id).unwrap();
        BoundaryFillFeature::set_operation(&mut comp, id, FeatureOperations::CutFeatureOperation)
            .unwrap();
        BoundaryFillFeature::set_is_remove_tools(&mut comp, id, true).unwrap();
        BoundaryFillFeature::set_tools(&mut comp, id, tools2()).unwrap();
        BoundaryFillFeature::set_operation_raw(&mut comp, id, 0).unwrap();
        let err = BoundaryFillFeature::set_operation_raw(&mut comp, id, 5).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);

        let feature = BoundaryFillFeatures::new(&comp).item(0).unwrap();
        assert_eq!(
            feature.operation(),
            Some(FeatureOperations::JoinFeatureOperation)
        );
        assert_eq!(feature.is_remove_tools(), Some(true));
    }

    /// §15.1/§1.2: the collection enumerates in creation order; the delete
    /// cleanup loses the state with the feature (§6.3).
    #[test]
    fn collection_enumeration_and_delete_cleanup() {
        let mut comp = fixture();
        let id = added(&mut comp);
        let features = BoundaryFillFeatures::new(&comp);
        assert_eq!(features.count(), 1);
        assert_eq!(features.item(0).unwrap().id(), id);
        assert!(features.item(1).is_err());
        assert!(features.item_by_name("BoundaryFill1").is_some());
        assert!(features.item_by_name("Nope").is_none());

        assert!(comp.delete_me(id).unwrap());
        assert_eq!(BoundaryFillFeatures::new(&comp).count(), 0);
        assert!(comp.boundary_fill_state(id).is_none());
    }

    #[test]
    fn a_removed_tool_body_or_creation_occurrence_is_refused() {
        // §3.5: a tool body or creation occurrence an active Remove has
        // removed is absent from the end of the Remove onward: add and the
        // gated setter refuse it (code 3); rolled back before the Removes it
        // is an input again.
        let mut comp = fixture();
        let gone = body(9);
        comp.register_body(gone);
        let occurrence = comp.allocate_occurrence();
        let first = crate::direct_edit::add_remove(
            &mut comp,
            Some(crate::direct_edit::RemoveItem::Body(gone)),
        )
        .unwrap();
        crate::direct_edit::add_remove(
            &mut comp,
            Some(crate::direct_edit::RemoveItem::Occurrence(occurrence)),
        )
        .unwrap();
        let mut gone_tool = BoundaryFillFeatures::create_input(
            vec![BoundaryFillTool::BRepBody(gone)],
            FeatureOperations::NewBodyFeatureOperation,
        );
        gone_tool.b_rep_cells(&comp).set_selected(0, true).unwrap();
        let err = add_boundary_fill(&mut comp, &mut gone_tool).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        let mut gone_context = new_body_input();
        gone_context
            .b_rep_cells(&comp)
            .set_selected(0, true)
            .unwrap();
        gone_context.set_creation_occurrence(Some(occurrence));
        gone_context
            .b_rep_cells(&comp)
            .set_selected(0, true)
            .unwrap();
        let err = add_boundary_fill(&mut comp, &mut gone_context).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);

        let id = added(&mut comp);
        comp.roll_to(id).unwrap();
        let err =
            BoundaryFillFeature::set_tools(&mut comp, id, vec![BoundaryFillTool::BRepBody(gone)])
                .unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);

        comp.roll_to(first).unwrap();
        assert!(add_boundary_fill(&mut comp, &mut gone_tool).is_ok());
        assert!(add_boundary_fill(&mut comp, &mut gone_context).is_ok());
    }
}
