//! §15 Sheet-metal fillet and chamfer: rounding (fillet, a radius) or cutting (chamfer, one
//! equal distance) the thickness-direction edges of a sheet-metal body.
//!
//! The two features have the same shape, so one set of generic types serves both, named
//! through aliases: [`SheetMetalFilletFeatures`] / [`SheetMetalChamferFeatures`], the
//! inputs, their edge-set inputs, the created features and their edge sets. Each edge set
//! carries one size (the fillet's radius, the chamfer's distance) for all of its edges;
//! on a created feature each set holds it in a model parameter of its own (role `Radius`
//! or `Distance`).
//!
//! Only thickness-direction edges qualify: the short edges that run straight through the
//! sheet where two side faces that are not parallel meet. Every edge of every set must be
//! on one sheet-metal body. `add` refuses an input without an edge set, a set without
//! edges, an edge that is not a thickness edge and edges on more than one body (code 3);
//! a compute that fails (a corner at a bend or one whose cut runs into a bend, a cut that
//! leaves its corner's outline edges, two cuts that overlap, a size that is not a
//! positive length) fails `add` with code 3 too.
//!
//! A thickness edge is a corner of the sheet's flat outline (or of a hole), so the fillet
//! replaces the corner with a circular arc tangent to both sides and the chamfer with a
//! straight cut, through the whole thickness. The corner's sides may be straight or
//! circular. The created feature's edits (adding, deleting and re-pointing edge sets)
//! need the roll-back (§1.10); deleting the last set fails.
//!
//! `targetBaseFeature`: an input aimed at a base feature makes a feature that keeps no
//! history, so its edits fail like those of other non-parametric features.
//!
//! Units: sizes in cm (§1.5).

mod geometry;

use std::cell::{OnceCell, RefCell};
use std::marker::PhantomData;
use std::rc::{Rc, Weak};

use cw_features::{FeatureId, ValueInput};

use crate::body::{EdgeKind, EdgeRef};
use crate::error::{SheetMetalError, failure};
use crate::parameters::{
    Display, Numbers, ParameterStore, Quantity, SheetMetalParameter, Slot, normalize,
};
use crate::timeline::{BodySet, ComputeStep, NameClass, Timeline, TimelineObject};
use crate::value::{self, api};

const NO_EDGE_SET_MSG: &str = "the feature needs at least one edge set";
const EMPTY_EDGE_SET_MSG: &str = "an edge set needs at least one edge";
const NOT_THICKNESS_EDGE_MSG: &str =
    "only the edges through the thickness of a sheet-metal body can be treated";
const TWO_BODIES_MSG: &str = "every edge must be on the same sheet-metal body";
const OTHER_BODY_MSG: &str = "the edges must be on the body the feature was made on";
const LAST_SET_MSG: &str = "the last edge set of the feature cannot be deleted";
const SET_DELETED_MSG: &str = "the edge set has been deleted";
const HISTORY_BASED_MSG: &str = "this member needs a design that keeps its history";
const CANNOT_BE_EDITED_MSG: &str = "roll the timeline back to just before this feature to edit it";

/// Which of the two features a type belongs to.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TreatmentKind {
    /// The sheet-metal fillet: a radius.
    Fillet,
    /// The sheet-metal chamfer: one equal distance.
    Chamfer,
}

impl TreatmentKind {
    const fn role(self) -> &'static str {
        match self {
            Self::Fillet => "Radius",
            Self::Chamfer => "Distance",
        }
    }

    const fn name_class(self) -> NameClass {
        match self {
            Self::Fillet => NameClass::Fillet,
            Self::Chamfer => NameClass::Chamfer,
        }
    }

    const fn base_name(self) -> &'static str {
        match self {
            Self::Fillet => "Fillet",
            Self::Chamfer => "Chamfer",
        }
    }

    const fn not_positive(self) -> &'static str {
        match self {
            Self::Fillet => failure::FILLET_RADIUS_NOT_POSITIVE,
            Self::Chamfer => failure::CHAMFER_DISTANCE_NOT_POSITIVE,
        }
    }
}

/// The marker types that pick the feature.
pub trait Kind: Clone + std::fmt::Debug + private::Sealed + 'static {
    /// The feature this marker stands for.
    const KIND: TreatmentKind;
}

mod private {
    pub trait Sealed {}
}

/// Marker of the sheet-metal fillet types.
#[derive(Clone, Copy, Debug)]
pub struct Fillet;
/// Marker of the sheet-metal chamfer types.
#[derive(Clone, Copy, Debug)]
pub struct Chamfer;

impl private::Sealed for Fillet {}
impl private::Sealed for Chamfer {}
impl Kind for Fillet {
    const KIND: TreatmentKind = TreatmentKind::Fillet;
}
impl Kind for Chamfer {
    const KIND: TreatmentKind = TreatmentKind::Chamfer;
}

/// `SheetMetalFilletFeatures`.
pub type SheetMetalFilletFeatures = EdgeTreatmentFeatures<Fillet>;
/// `SheetMetalChamferFeatures`.
pub type SheetMetalChamferFeatures = EdgeTreatmentFeatures<Chamfer>;
/// `SheetMetalFilletFeatureInput`.
pub type SheetMetalFilletFeatureInput = EdgeTreatmentFeatureInput<Fillet>;
/// `SheetMetalChamferFeatureInput`.
pub type SheetMetalChamferFeatureInput = EdgeTreatmentFeatureInput<Chamfer>;
/// `SheetMetalFilletEdgeSetInputs`.
pub type SheetMetalFilletEdgeSetInputs = EdgeSetInputs<Fillet>;
/// `SheetMetalChamferEdgeSetInputs`.
pub type SheetMetalChamferEdgeSetInputs = EdgeSetInputs<Chamfer>;
/// `SheetMetalFilletEdgeSetInput`.
pub type SheetMetalFilletEdgeSetInput = EdgeSetInput<Fillet>;
/// `SheetMetalChamferEdgeSetInput`.
pub type SheetMetalChamferEdgeSetInput = EdgeSetInput<Chamfer>;
/// `SheetMetalFilletFeature`.
pub type SheetMetalFilletFeature = EdgeTreatmentFeature<Fillet>;
/// `SheetMetalChamferFeature`.
pub type SheetMetalChamferFeature = EdgeTreatmentFeature<Chamfer>;
/// `SheetMetalFilletEdgeSets`.
pub type SheetMetalFilletEdgeSets = EdgeSets<Fillet>;
/// `SheetMetalChamferEdgeSets`.
pub type SheetMetalChamferEdgeSets = EdgeSets<Chamfer>;
/// `SheetMetalFilletEdgeSet`.
pub type SheetMetalFilletEdgeSet = EdgeSet<Fillet>;
/// `SheetMetalChamferEdgeSet`.
pub type SheetMetalChamferEdgeSet = EdgeSet<Chamfer>;

// ---------------------------------------------------------------------------
// Inputs
// ---------------------------------------------------------------------------

#[derive(Clone, Debug)]
struct SetData {
    /// Stable within the feature: the ordinal of the set's parameter.
    serial: usize,
    edges: Vec<EdgeRef>,
    size: ValueInput,
}

#[derive(Debug, Default)]
struct InputState {
    sets: Vec<SetData>,
    next_serial: usize,
    target_base_feature: Option<FeatureId>,
}

/// `SheetMetal{Fillet,Chamfer}FeatureInput`: the edge sets and the target base feature.
/// Every handle onto the input, its set collection and its sets shares one state.
#[derive(Clone, Debug)]
pub struct EdgeTreatmentFeatureInput<K: Kind> {
    state: Rc<RefCell<InputState>>,
    _kind: PhantomData<K>,
}

impl<K: Kind> EdgeTreatmentFeatureInput<K> {
    fn new() -> Self {
        Self {
            state: Rc::default(),
            _kind: PhantomData,
        }
    }

    /// `edgeSetInputs`.
    #[must_use]
    pub fn edge_set_inputs(&self) -> EdgeSetInputs<K> {
        EdgeSetInputs {
            state: Rc::clone(&self.state),
            _kind: PhantomData,
        }
    }

    /// `targetBaseFeature`: `None` (the default) makes a parametric feature.
    #[must_use]
    pub fn target_base_feature(&self) -> Option<FeatureId> {
        self.state.borrow().target_base_feature
    }

    /// `targetBaseFeature` setter.
    pub fn set_target_base_feature(&self, feature: Option<FeatureId>) {
        self.state.borrow_mut().target_base_feature = feature;
    }
}

/// `SheetMetal{Fillet,Chamfer}EdgeSetInputs`: the input's edge sets.
#[derive(Clone, Debug)]
pub struct EdgeSetInputs<K: Kind> {
    state: Rc<RefCell<InputState>>,
    _kind: PhantomData<K>,
}

impl<K: Kind> EdgeSetInputs<K> {
    /// `count`.
    #[must_use]
    pub fn count(&self) -> usize {
        self.state.borrow().sets.len()
    }

    /// `item`: the set at `index`, `None` out of range.
    #[must_use]
    pub fn item(&self, index: usize) -> Option<EdgeSetInput<K>> {
        let serial = self.state.borrow().sets.get(index)?.serial;
        Some(EdgeSetInput {
            state: Rc::clone(&self.state),
            serial,
            _kind: PhantomData,
        })
    }

    /// `add(edges, radius | distance)`: a new set. The edges are checked when the feature
    /// is added.
    pub fn add(&self, edges: Vec<EdgeRef>, size: ValueInput) -> EdgeSetInput<K> {
        let mut state = self.state.borrow_mut();
        let serial = state.next_serial;
        state.next_serial += 1;
        state.sets.push(SetData {
            serial,
            edges,
            size,
        });
        EdgeSetInput {
            state: Rc::clone(&self.state),
            serial,
            _kind: PhantomData,
        }
    }
}

/// `SheetMetal{Fillet,Chamfer}EdgeSetInput`: one set of an input.
#[derive(Clone, Debug)]
pub struct EdgeSetInput<K: Kind> {
    state: Rc<RefCell<InputState>>,
    serial: usize,
    _kind: PhantomData<K>,
}

impl<K: Kind> EdgeSetInput<K> {
    fn with<R>(&self, f: impl FnOnce(&mut SetData) -> R) -> Option<R> {
        let mut state = self.state.borrow_mut();
        state
            .sets
            .iter_mut()
            .find(|set| set.serial == self.serial)
            .map(f)
    }

    /// `edges`.
    #[must_use]
    pub fn edges(&self) -> Vec<EdgeRef> {
        self.with(|set| set.edges.clone()).unwrap_or_default()
    }

    /// `edges` setter.
    pub fn set_edges(&self, edges: Vec<EdgeRef>) {
        let _ = self.with(|set| set.edges = edges);
    }

    /// The set's size: `radius` of a fillet set, `distance` of a chamfer set.
    #[must_use]
    pub fn size(&self) -> Option<ValueInput> {
        self.with(|set| set.size.clone())
    }

    /// The size setter.
    pub fn set_size(&self, size: ValueInput) {
        let _ = self.with(|set| set.size = size);
    }
}

impl EdgeSetInput<Fillet> {
    /// `radius`.
    #[must_use]
    pub fn radius(&self) -> Option<ValueInput> {
        self.size()
    }

    /// `radius` setter.
    pub fn set_radius(&self, radius: ValueInput) {
        self.set_size(radius);
    }
}

impl EdgeSetInput<Chamfer> {
    /// `distance`.
    #[must_use]
    pub fn distance(&self) -> Option<ValueInput> {
        self.size()
    }

    /// `distance` setter.
    pub fn set_distance(&self, distance: ValueInput) {
        self.set_size(distance);
    }
}

// ---------------------------------------------------------------------------
// The created feature
// ---------------------------------------------------------------------------

#[derive(Debug)]
struct Record {
    name: String,
    timeline: TimelineObject,
    sets: Vec<SetData>,
    next_serial: usize,
    history_based: bool,
    numbers: Numbers,
}

impl Record {
    fn slots(sets: &mut [SetData], kind: TreatmentKind) -> Vec<Slot<'_>> {
        sets.iter_mut()
            .enumerate()
            .map(|(rank, set)| Slot {
                role: kind.role(),
                ordinal: set.serial,
                quantity: Quantity::Length,
                display: Display::Millimetres,
                rank: Some(rank as u32),
                value: &mut set.size,
            })
            .collect()
    }

    fn reconcile(&mut self, kind: TreatmentKind) {
        let timeline = self.timeline.timeline();
        let entry = self.timeline.entry();
        self.numbers
            .reconcile(&timeline, entry, Self::slots(&mut self.sets, kind));
    }

    /// The edit pattern: the history gate, the roll-back gate, `edit` on a candidate copy
    /// of the sets checked against the bodies before the feature; the candidate is written
    /// only when both pass.
    fn edit<R>(
        record: &RefCell<Self>,
        kind: TreatmentKind,
        edit: impl FnOnce(&mut Vec<SetData>, &mut usize) -> Result<R, SheetMetalError>,
    ) -> Result<R, SheetMetalError> {
        let timeline = {
            let current = record.borrow();
            if !current.history_based {
                return Err(SheetMetalError::BadApi(HISTORY_BASED_MSG));
            }
            current.timeline.edit_gate(CANNOT_BE_EDITED_MSG)?;
            current.timeline.timeline()
        };
        let (mut sets, mut next) = {
            let current = record.borrow();
            (current.sets.clone(), current.next_serial)
        };
        let result = edit(&mut sets, &mut next)?;
        let body = record
            .borrow()
            .sets
            .first()
            .and_then(|s| s.edges.first())
            .map(|e| e.body());
        timeline.with_bodies(|bodies| check_sets(bodies, &sets, body))?;
        let mut current = record.borrow_mut();
        current.sets = sets;
        current.next_serial = next;
        current.reconcile(kind);
        Ok(result)
    }
}

/// The `add` checks: at least one set, no empty set, only thickness edges, one body (and,
/// for an edit, the body the feature was made on).
fn check_sets(
    bodies: &BodySet,
    sets: &[SetData],
    body: Option<crate::body::BodyKey>,
) -> Result<(), SheetMetalError> {
    if sets.is_empty() {
        return Err(SheetMetalError::BadApi(NO_EDGE_SET_MSG));
    }
    let mut first = body;
    for set in sets {
        if set.edges.is_empty() {
            return Err(SheetMetalError::BadApi(EMPTY_EDGE_SET_MSG));
        }
        for &edge in &set.edges {
            let kind = bodies.body_of_edge(edge).and_then(|b| b.edge_kind(edge));
            if kind != Some(EdgeKind::Thickness) {
                return Err(SheetMetalError::BadApi(NOT_THICKNESS_EDGE_MSG));
            }
            match first {
                None => first = Some(edge.body()),
                Some(key) if key != edge.body() => {
                    return Err(SheetMetalError::BadApi(if body.is_some() {
                        OTHER_BODY_MSG
                    } else {
                        TWO_BODIES_MSG
                    }));
                }
                Some(_) => {}
            }
        }
    }
    Ok(())
}

/// The geometric step: every set's corners on the body, with the set's size.
struct Step {
    kind: TreatmentKind,
    record: OnceCell<Weak<RefCell<Record>>>,
    initial: Vec<SetData>,
}

impl ComputeStep for Step {
    fn compute(
        &self,
        bodies: &mut BodySet,
        parameters: &ParameterStore,
    ) -> Result<(), SheetMetalError> {
        let sets = match self.record.get().and_then(Weak::upgrade) {
            Some(record) => record.borrow().sets.clone(),
            None => self.initial.clone(),
        };
        let lost = || SheetMetalError::Compute(failure::EDGE_TREATMENT_EDGE_LOST);
        let key = sets
            .first()
            .and_then(|set| set.edges.first())
            .map(|edge| edge.body())
            .ok_or_else(lost)?;
        let scope = parameters.scope(None);
        let mut corners = Vec::new();
        for set in &sets {
            let size = scope
                .evaluate(&set.size, value::LENGTH)
                .ok_or(SheetMetalError::Compute(self.kind.not_positive()))?;
            if size <= 0.0 {
                return Err(SheetMetalError::Compute(self.kind.not_positive()));
            }
            for &edge in &set.edges {
                if edge.body() != key {
                    return Err(lost());
                }
                corners.push((edge, size));
            }
        }
        let mut body = bodies.take_copy(key).ok_or_else(lost)?;
        geometry::treat_corners(&mut body, &corners, self.kind)?;
        bodies.replace(body)
    }
}

/// `SheetMetal{Fillet,Chamfer}Feature`: a handle onto the feature's one record.
#[derive(Clone, Debug)]
pub struct EdgeTreatmentFeature<K: Kind> {
    record: Rc<RefCell<Record>>,
    _kind: PhantomData<K>,
}

impl<K: Kind> EdgeTreatmentFeature<K> {
    /// The feature's name.
    #[must_use]
    pub fn name(&self) -> String {
        self.record.borrow().name.clone()
    }

    /// `timelineObject`.
    #[must_use]
    pub fn timeline_object(&self) -> TimelineObject {
        self.record.borrow().timeline.clone()
    }

    /// Whether the feature keeps history (false for one made in a base feature).
    #[must_use]
    pub fn is_history_based(&self) -> bool {
        self.record.borrow().history_based
    }

    /// `edgeSets`.
    #[must_use]
    pub fn edge_sets(&self) -> EdgeSets<K> {
        EdgeSets {
            record: Rc::clone(&self.record),
            _kind: PhantomData,
        }
    }
}

/// `SheetMetal{Fillet,Chamfer}EdgeSets`: the sets of a created feature.
#[derive(Clone, Debug)]
pub struct EdgeSets<K: Kind> {
    record: Rc<RefCell<Record>>,
    _kind: PhantomData<K>,
}

impl<K: Kind> EdgeSets<K> {
    /// `count`.
    #[must_use]
    pub fn count(&self) -> usize {
        self.record.borrow().sets.len()
    }

    /// `item`: the set at `index`, `None` out of range.
    #[must_use]
    pub fn item(&self, index: usize) -> Option<EdgeSet<K>> {
        let serial = self.record.borrow().sets.get(index)?.serial;
        Some(EdgeSet {
            record: Rc::clone(&self.record),
            serial,
            _kind: PhantomData,
        })
    }

    /// `add(edges, radius | distance)`: a new set on the feature (roll-back). The edges
    /// must be thickness edges of the body the feature was made on.
    ///
    /// # Errors
    /// Code 3 for the gates and the edge checks.
    pub fn add(
        &self,
        edges: Vec<EdgeRef>,
        size: ValueInput,
    ) -> Result<EdgeSet<K>, SheetMetalError> {
        api(|| {
            let serial = Record::edit(&self.record, K::KIND, |sets, next| {
                let serial = *next;
                *next += 1;
                sets.push(SetData {
                    serial,
                    edges,
                    size,
                });
                Ok(serial)
            })?;
            Ok(EdgeSet {
                record: Rc::clone(&self.record),
                serial,
                _kind: PhantomData,
            })
        })
    }
}

/// `SheetMetal{Fillet,Chamfer}EdgeSet`: one set of a created feature.
#[derive(Clone, Debug)]
pub struct EdgeSet<K: Kind> {
    record: Rc<RefCell<Record>>,
    serial: usize,
    _kind: PhantomData<K>,
}

impl<K: Kind> EdgeSet<K> {
    fn index(&self) -> Option<usize> {
        self.record
            .borrow()
            .sets
            .iter()
            .position(|set| set.serial == self.serial)
    }

    /// `edges`.
    ///
    /// # Errors
    /// Code 3 when the set was deleted.
    pub fn edges(&self) -> Result<Vec<EdgeRef>, SheetMetalError> {
        api(|| {
            let index = self
                .index()
                .ok_or(SheetMetalError::BadApi(SET_DELETED_MSG))?;
            Ok(self.record.borrow().sets[index].edges.clone())
        })
    }

    /// `edges` setter (roll-back): a rejected list leaves the set as it was.
    ///
    /// # Errors
    /// Code 3 for the gates and the edge checks.
    pub fn set_edges(&self, edges: Vec<EdgeRef>) -> Result<bool, SheetMetalError> {
        api(|| {
            let serial = self.serial;
            Record::edit(&self.record, K::KIND, |sets, _| {
                let set = sets
                    .iter_mut()
                    .find(|set| set.serial == serial)
                    .ok_or(SheetMetalError::BadApi(SET_DELETED_MSG))?;
                set.edges = edges;
                Ok(true)
            })
        })
    }

    /// The set's size parameter: `radius` of a fillet set, `distance` of a chamfer set.
    #[must_use]
    pub fn size(&self) -> Option<SheetMetalParameter> {
        self.index()?;
        let record = self.record.borrow();
        record
            .numbers
            .parameter(&record.timeline.timeline(), K::KIND.role(), self.serial)
    }

    /// `deleteMe` (roll-back): the last set cannot be deleted.
    ///
    /// # Errors
    /// Code 3 for the gates, the last set and a set already deleted.
    pub fn delete_me(&self) -> Result<bool, SheetMetalError> {
        api(|| {
            let serial = self.serial;
            Record::edit(&self.record, K::KIND, |sets, _| {
                let index = sets
                    .iter()
                    .position(|set| set.serial == serial)
                    .ok_or(SheetMetalError::BadApi(SET_DELETED_MSG))?;
                if sets.len() == 1 {
                    return Err(SheetMetalError::BadApi(LAST_SET_MSG));
                }
                sets.remove(index);
                Ok(true)
            })
        })
    }
}

impl EdgeSet<Fillet> {
    /// `radius`.
    #[must_use]
    pub fn radius(&self) -> Option<SheetMetalParameter> {
        self.size()
    }
}

impl EdgeSet<Chamfer> {
    /// `distance`.
    #[must_use]
    pub fn distance(&self) -> Option<SheetMetalParameter> {
        self.size()
    }
}

// ---------------------------------------------------------------------------
// The collection
// ---------------------------------------------------------------------------

/// `SheetMetal{Fillet,Chamfer}Features`: the collection of a component.
#[derive(Debug)]
pub struct EdgeTreatmentFeatures<K: Kind> {
    records: Rc<RefCell<Vec<Rc<RefCell<Record>>>>>,
    timeline: Timeline,
    _kind: PhantomData<K>,
}

impl<K: Kind> Default for EdgeTreatmentFeatures<K> {
    fn default() -> Self {
        Self {
            records: Rc::default(),
            timeline: Timeline::default(),
            _kind: PhantomData,
        }
    }
}

impl<K: Kind> EdgeTreatmentFeatures<K> {
    /// An empty collection whose features go into `timeline`.
    #[must_use]
    pub fn with_timeline(timeline: &Timeline) -> Self {
        Self {
            timeline: timeline.clone(),
            ..Self::default()
        }
    }

    /// `count`.
    #[must_use]
    pub fn count(&self) -> usize {
        self.records.borrow().len()
    }

    /// `item`: the feature at `index`, `None` out of range.
    #[must_use]
    pub fn item(&self, index: usize) -> Option<EdgeTreatmentFeature<K>> {
        let record = Rc::clone(self.records.borrow().get(index)?);
        Some(EdgeTreatmentFeature {
            record,
            _kind: PhantomData,
        })
    }

    /// `itemByName`: exact-name match, `None` when absent.
    #[must_use]
    pub fn item_by_name(&self, name: &str) -> Option<EdgeTreatmentFeature<K>> {
        let record = self
            .records
            .borrow()
            .iter()
            .find(|record| record.borrow().name == name)
            .cloned()?;
        Some(EdgeTreatmentFeature {
            record,
            _kind: PhantomData,
        })
    }

    /// `createInput()`: an empty input.
    #[must_use]
    pub fn create_input(&self) -> EdgeTreatmentFeatureInput<K> {
        EdgeTreatmentFeatureInput::new()
    }

    /// `add(input)`: the feature, computed at the timeline marker.
    ///
    /// # Errors
    /// Code 3 for the edge-set checks (see the module docs) and a failing compute.
    pub fn add(
        &mut self,
        input: &EdgeTreatmentFeatureInput<K>,
    ) -> Result<EdgeTreatmentFeature<K>, SheetMetalError> {
        api(|| {
            let (mut sets, next_serial, target) = {
                let state = input.state.borrow();
                (
                    state.sets.clone(),
                    state.next_serial,
                    state.target_base_feature,
                )
            };
            self.timeline
                .with_bodies(|bodies| check_sets(bodies, &sets, None))?;
            // The feature computes with the values its parameters will hold.
            normalize(Record::slots(&mut sets, K::KIND));
            let step = Rc::new(Step {
                kind: K::KIND,
                record: OnceCell::new(),
                initial: sets.clone(),
            });
            let timeline = self.timeline.add_step(step.clone())?;
            let number = self.timeline.take_name_number(K::KIND.name_class());
            let record = Rc::new(RefCell::new(Record {
                name: format!("{}{number}", K::KIND.base_name()),
                timeline,
                sets,
                next_serial,
                history_based: target.is_none(),
                numbers: Numbers::default(),
            }));
            let _ = step.record.set(Rc::downgrade(&record));
            self.records.borrow_mut().push(Rc::clone(&record));
            record.borrow_mut().reconcile(K::KIND);
            Ok(EdgeTreatmentFeature {
                record,
                _kind: PhantomData,
            })
        })
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::PI;

    use super::*;
    use crate::testing::{add_plate, body, edge, flanged_plate, plate};
    use cw_features::FeatureErrorCode;

    fn real(v: f64) -> ValueInput {
        ValueInput::Real(v)
    }

    /// The thickness edge standing on flat corner (x, y) of the 0.25 cm plate.
    fn thickness(timeline: &Timeline, x: f64, y: f64) -> EdgeRef {
        edge(timeline, [x, y, 0.0], [x, y, 0.25])
    }

    fn has_vertex(timeline: &Timeline, p: [f64; 3]) -> bool {
        let b = body(timeline);
        b.vertices().into_iter().any(|v| {
            let q = b.vertex_point(v).unwrap();
            (q.x - p[0]).abs() < 1e-9 && (q.y - p[1]).abs() < 1e-9 && (q.z - p[2]).abs() < 1e-9
        })
    }

    fn fillet(
        timeline: &Timeline,
        sets: &[(&[EdgeRef], f64)],
    ) -> Result<SheetMetalFilletFeature, SheetMetalError> {
        let mut features = SheetMetalFilletFeatures::with_timeline(timeline);
        let input = features.create_input();
        for (edges, r) in sets {
            input.edge_set_inputs().add(edges.to_vec(), real(*r));
        }
        features.add(&input)
    }

    fn chamfer(
        timeline: &Timeline,
        sets: &[(&[EdgeRef], f64)],
    ) -> Result<SheetMetalChamferFeature, SheetMetalError> {
        let mut features = SheetMetalChamferFeatures::with_timeline(timeline);
        let input = features.create_input();
        for (edges, d) in sets {
            input.edge_set_inputs().add(edges.to_vec(), real(*d));
        }
        features.add(&input)
    }

    #[test]
    fn a_fillet_rounds_a_corner_through_the_thickness() {
        let timeline = plate();
        let before = body(&timeline).volume();
        let corner = thickness(&timeline, 10.0, 0.0);
        let feature = fillet(&timeline, &[(&[corner], 1.0)]).unwrap();
        assert_eq!(feature.name(), "Fillet1");
        assert!(has_vertex(&timeline, [9.0, 0.0, 0.0]));
        assert!(has_vertex(&timeline, [10.0, 1.0, 0.25]));
        assert!(!has_vertex(&timeline, [10.0, 0.0, 0.0]));
        let removed = (1.0 - PI / 4.0) * 0.25;
        assert!((before - body(&timeline).volume() - removed).abs() < 1e-9);
        let set = feature.edge_sets().item(0).unwrap();
        let radius = set.radius().unwrap();
        assert_eq!(radius.role(), Some("Radius"));
        assert_eq!(radius.expression().as_deref(), Some("10.00 mm"));
    }

    #[test]
    fn a_chamfer_cuts_a_corner_at_equal_distances() {
        let timeline = plate();
        let before = body(&timeline).volume();
        let corner = thickness(&timeline, 10.0, 6.0);
        let feature = chamfer(&timeline, &[(&[corner], 1.0)]).unwrap();
        assert_eq!(feature.name(), "Chamfer1");
        assert!(has_vertex(&timeline, [9.0, 6.0, 0.0]));
        assert!(has_vertex(&timeline, [10.0, 5.0, 0.0]));
        assert!((before - body(&timeline).volume() - 0.5 * 0.25).abs() < 1e-9);
        let set = feature.edge_sets().item(0).unwrap();
        assert_eq!(set.distance().unwrap().role(), Some("Distance"));
    }

    #[test]
    fn a_concave_corner_is_filled() {
        let timeline = Timeline::new();
        add_plate(
            &timeline,
            &[
                [0.0, 0.0, 0.0],
                [6.0, 0.0, 0.0],
                [6.0, 2.0, 0.0],
                [3.0, 2.0, 0.0],
                [3.0, 4.0, 0.0],
                [0.0, 4.0, 0.0],
            ],
            [0.0, 0.0, 1.0],
        );
        let before = body(&timeline).volume();
        let corner = thickness(&timeline, 3.0, 2.0);
        fillet(&timeline, &[(&[corner], 0.5)]).unwrap();
        let added = 0.25 * (1.0 - PI / 4.0) * 0.25;
        assert!((body(&timeline).volume() - before - added).abs() < 1e-9);
        assert!(has_vertex(&timeline, [3.5, 2.0, 0.0]));
        assert!(has_vertex(&timeline, [3.0, 2.5, 0.0]));
    }

    #[test]
    fn several_sets_treat_every_corner_with_their_own_size() {
        let timeline = plate();
        let a = thickness(&timeline, 0.0, 0.0);
        let b = thickness(&timeline, 10.0, 0.0);
        let c = thickness(&timeline, 10.0, 6.0);
        let feature = fillet(&timeline, &[(&[a, b], 1.0), (&[c], 2.0)]).unwrap();
        assert!(has_vertex(&timeline, [1.0, 0.0, 0.0]));
        assert!(has_vertex(&timeline, [9.0, 0.0, 0.0]));
        assert!(has_vertex(&timeline, [8.0, 6.0, 0.0]));
        assert!(has_vertex(&timeline, [10.0, 4.0, 0.0]));
        let sets = feature.edge_sets();
        assert_eq!(sets.count(), 2);
        assert_eq!(
            sets.item(1)
                .unwrap()
                .radius()
                .unwrap()
                .expression()
                .as_deref(),
            Some("20.00 mm")
        );
    }

    #[test]
    fn add_refuses_bad_inputs() {
        let timeline = plate();
        let err = fillet(&timeline, &[]).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(err.message(), NO_EDGE_SET_MSG);
        let err = fillet(&timeline, &[(&[], 1.0)]).unwrap_err();
        assert_eq!(err.message(), EMPTY_EDGE_SET_MSG);
        let outline = edge(&timeline, [0.0, 0.0, 0.0], [10.0, 0.0, 0.0]);
        let err = chamfer(&timeline, &[(&[outline], 1.0)]).unwrap_err();
        assert_eq!(err.message(), NOT_THICKNESS_EDGE_MSG);
        let corner = thickness(&timeline, 10.0, 0.0);
        let err = fillet(&timeline, &[(&[corner], 0.0)]).unwrap_err();
        assert_eq!(err.message(), failure::FILLET_RADIUS_NOT_POSITIVE);
        let err = chamfer(&timeline, &[(&[corner], -1.0)]).unwrap_err();
        assert_eq!(err.message(), failure::CHAMFER_DISTANCE_NOT_POSITIVE);
        // Nothing was added.
        assert!(has_vertex(&timeline, [10.0, 0.0, 0.0]));
    }

    #[test]
    fn overlapping_cuts_and_bends_fail() {
        let timeline = plate();
        let b = thickness(&timeline, 10.0, 0.0);
        let c = thickness(&timeline, 10.0, 6.0);
        // Two 4 cm fillets on the 6 cm side overlap.
        let err = fillet(&timeline, &[(&[b, c], 4.0)]).unwrap_err();
        assert_eq!(err.message(), failure::FILLET_JUNCTION_NOT_BUILT);
        // A cut longer than its side.
        let err = chamfer(&timeline, &[(&[b], 7.0)]).unwrap_err();
        assert_eq!(err.message(), failure::CHAMFER_JUNCTION_NOT_BUILT);
        // On the flanged plate the x = 10 side ends at the bend.
        let flanged = flanged_plate();
        let b = thickness(&flanged, 10.0, 0.0);
        let err = fillet(&flanged, &[(&[b], 6.2)]).unwrap_err();
        assert_eq!(err.message(), failure::FILLET_TOO_NEAR_BEND);
        let err = chamfer(&flanged, &[(&[b], 6.2)]).unwrap_err();
        assert_eq!(err.message(), failure::CHAMFER_TOO_NEAR_BEND);
        assert!(fillet(&flanged, &[(&[b], 1.0)]).is_ok());
    }

    #[test]
    fn edge_sets_edit_through_the_roll_back() {
        let timeline = plate();
        let b = thickness(&timeline, 10.0, 0.0);
        let c = thickness(&timeline, 10.0, 6.0);
        let feature = fillet(&timeline, &[(&[b], 1.0)]).unwrap();
        let sets = feature.edge_sets();
        let err = sets.add(vec![c], real(1.0)).unwrap_err();
        assert_eq!(err.message(), CANNOT_BE_EDITED_MSG);
        assert!(feature.timeline_object().roll_to(true));
        // The edges are checked against the body before the feature.
        let added = sets.add(vec![c], real(0.5)).unwrap();
        assert_eq!(sets.count(), 2);
        assert_eq!(
            added.radius().unwrap().expression().as_deref(),
            Some("5.00 mm")
        );
        let outline = edge(&timeline, [0.0, 0.0, 0.0], [10.0, 0.0, 0.0]);
        let err = added.set_edges(vec![outline]).unwrap_err();
        assert_eq!(err.message(), NOT_THICKNESS_EDGE_MSG);
        assert_eq!(added.edges().unwrap(), vec![c]);
        assert!(sets.item(0).unwrap().delete_me().unwrap());
        let err = added.delete_me().unwrap_err();
        assert_eq!(err.message(), LAST_SET_MSG);
        timeline.move_to_end();
        assert!(has_vertex(&timeline, [10.0, 5.5, 0.0]));
        assert!(has_vertex(&timeline, [10.0, 0.0, 0.0]));
    }

    #[test]
    fn a_base_feature_target_keeps_no_history() {
        let timeline = plate();
        let mut features = SheetMetalChamferFeatures::with_timeline(&timeline);
        let input = features.create_input();
        assert_eq!(input.target_base_feature(), None);
        input
            .edge_set_inputs()
            .add(vec![thickness(&timeline, 10.0, 0.0)], real(1.0));
        let set = input.edge_set_inputs().item(0).unwrap();
        assert_eq!(set.distance(), Some(real(1.0)));
        let feature = features.add(&input).unwrap();
        assert!(feature.is_history_based());
    }
}
