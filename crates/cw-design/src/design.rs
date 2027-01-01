//! The `Design` product (design-structure.md §4–§6): design type and intent, units,
//! object visibility, the ground plane, the timeline with groups and snapshots, the
//! parameters, bulk light-bulb and suppression edits, compute-all, undo and redo, and
//! the local events.
//!
//! Every public member runs at the API boundary: an outermost call clears the last error,
//! and a failure records *(code, message)* into the shared last-error sink while the
//! member returns `Err`. A member the reference reports as "null" or "false" with an
//! error returns `Err`; a documented false without an error returns `Ok(false)`.
//!
//! Every change is committed as one transaction of history operations, followed by the
//! minimum recompute; the design is a pure function of its history, so undo removes the
//! latest undoable transaction and rebuilds.

use std::collections::{BTreeMap, BTreeSet};
use std::fmt;

use cw_expr::is_valid_parameter_name;
use cw_features::{Component, FeatureClass, FeatureId};
use cw_units::{DistanceUnits, MassUnits, UnitContext, UnitSystem};

use crate::components::NewComponentKind;
use crate::error::{DesignError, DesignResult, ErrorCode, api};
use crate::events::{DesignEvent, EventBus, SubscriptionId};
use crate::health::{DefaultCatalog, MessageCatalog, error_or_warning_message};
use crate::journal::{BulbTarget, Op, ParamEdit, Seed, Transaction, UserParamSource};
use crate::params::{ParamOwner, ParamStore, is_text, request_error};
use crate::recompute::{
    DEP_INPUT, DefaultComputer, FeatureComputer, compute_all, compute_minimum,
    compute_time_in_theory, sort_entries, would_cycle,
};
use crate::state::{EntryData, Node, State};
use crate::types::{
    ComponentKey, DesignIntent, DesignType, Entity, EntryKey, EntryKind, HealthState,
    OccurrenceKey, ParamKey, ParameterValueType, SketchDimensionKind, Transform, ValueInput,
    VisibilityFlag, next_design_uid,
};
use crate::units::{DefaultUnitsPreferences, check_unit_system};

/// The options of a new design.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct NewDesignOptions {
    /// Direct or parametric.
    pub design_type: DesignType,
    /// The design intent of the new design.
    pub intent: DesignIntent,
    /// The units of new designs.
    pub units: DefaultUnitsPreferences,
}

/// The intent of a new design under the out-of-box settings: a new design carries no
/// intent of its own and reads as Hybrid, so setting Hybrid on it changes nothing.
pub const DEFAULT_NEW_DESIGN_INTENT: DesignIntent = DesignIntent::Hybrid;

/// The undo label of every marker move: each real move is one undo step under the same
/// label, whichever member moved the marker.
pub const ROLL_LABEL: &str = "roll to feature";

impl Default for NewDesignOptions {
    fn default() -> Self {
        Self {
            design_type: DesignType::Parametric,
            intent: DEFAULT_NEW_DESIGN_INTENT,
            units: DefaultUnitsPreferences::default(),
        }
    }
}

/// A design.
pub struct Design {
    pub(crate) state: State,
    seed: Seed,
    journal: Vec<Transaction>,
    redo: Vec<Transaction>,
    /// The open transaction groups, innermost last: the journal length and the redo
    /// stack when each was begun.
    groups: Vec<(usize, Vec<Transaction>)>,
    /// The undo label of the outermost open group.
    group_label: String,
    /// How many changes of several steps are under way, whose configuration rules run once
    /// at their end.
    rules_held: usize,
    computer: Box<dyn FeatureComputer>,
    catalog: Box<dyn MessageCatalog>,
    events: EventBus,
    /// Colours taken from the cycle for components that store none, by component.
    pub(crate) lazy_colors:
        std::cell::RefCell<std::collections::BTreeMap<u64, crate::types::Color>>,
    /// `isFirstComponentGroundToParent` of the product preferences in effect.
    pub(crate) first_ground_to_parent: bool,
    /// Whether the design was loaded from a file holding a configuration table (that
    /// makes it a configured design for good).
    pub(crate) config_loaded: bool,
    /// The feature edit in progress.
    pub(crate) feature_edit: Option<crate::feature_edit::FeatureEdit>,
}

impl Design {
    /// Applies the product preferences that govern new design objects.
    pub fn set_product_preferences(
        &mut self,
        preferences: &crate::preferences::ProductPreferences,
    ) {
        self.first_ground_to_parent = preferences.is_first_component_ground_to_parent;
    }

    /// Whether a new component's first occurrence placed in `parent` is grounded to its
    /// parent: the preference is on, the occurrence will be the only one `parent` holds,
    /// and the component is an ordinary (not a referenced) one.
    pub(crate) fn new_ground_to_parent(&self, parent: u64, kind: &NewComponentKind) -> bool {
        self.first_ground_to_parent
            && !matches!(kind, NewComponentKind::Reference { .. })
            && self.state.child_occurrences(parent).is_empty()
    }
}

impl fmt::Debug for Design {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Design")
            .field("uid", &self.state.uid)
            .field("design_type", &self.state.design_type)
            .field("entries", &self.state.entries.len())
            .field("transactions", &self.journal.len())
            .finish_non_exhaustive()
    }
}

impl Default for Design {
    fn default() -> Self {
        Self::new(NewDesignOptions::default())
    }
}

impl Design {
    // =================================================================== creation

    /// A new, empty design.
    #[must_use]
    pub fn new(options: NewDesignOptions) -> Self {
        let seed = Seed {
            design_type: options.design_type,
            intent: options.intent,
            has_experience: true,
            unit_system: options.units.default_unit_system().api_value(),
            distance_units: options.units.distance_display_units() as i32,
            mass_units: options.units.mass_display_units() as i32,
        };
        Self::from_seed(seed)
    }

    /// A new, empty parametric design with the out-of-box settings.
    #[must_use]
    pub fn new_parametric() -> Self {
        Self::new(NewDesignOptions::default())
    }

    /// A new, empty direct design with the out-of-box settings.
    #[must_use]
    pub fn new_direct() -> Self {
        Self::new(NewDesignOptions {
            design_type: DesignType::Direct,
            ..NewDesignOptions::default()
        })
    }

    fn from_seed(seed: Seed) -> Self {
        let uid = next_design_uid();
        let mut design = Self {
            state: State::new(uid, &seed),
            seed,
            journal: Vec::new(),
            redo: Vec::new(),
            groups: Vec::new(),
            group_label: String::new(),
            rules_held: 0,
            computer: Box::new(DefaultComputer),
            catalog: Box::new(DefaultCatalog),
            events: EventBus::default(),
            lazy_colors: std::cell::RefCell::default(),
            first_ground_to_parent: crate::preferences::ProductPreferences::default()
                .is_first_component_ground_to_parent,
            config_loaded: false,
            feature_edit: None,
        };
        design.set_root_id(crate::document::random_guid());
        design
    }

    /// Rebuilds a design from its seed and history (the loader's path).
    ///
    /// # Errors
    /// Code 2 when an operation of the history does not apply.
    pub fn from_history(seed: Seed, journal: Vec<Transaction>) -> DesignResult<Self> {
        Self::from_history_with(seed, journal, Box::new(DefaultComputer))
    }

    /// Rebuilds a design from its seed and history with a compute.
    ///
    /// # Errors
    /// Code 2 when an operation of the history does not apply.
    pub fn from_history_with(
        seed: Seed,
        journal: Vec<Transaction>,
        computer: Box<dyn FeatureComputer>,
    ) -> DesignResult<Self> {
        let mut d = Self::from_seed(seed);
        d.computer = computer;
        d.journal = journal;
        d.rebuild()?;
        d.config_loaded = d.state.configs.top().is_some();
        Ok(d)
    }

    /// The seed of the history.
    #[must_use]
    pub const fn seed(&self) -> &Seed {
        &self.seed
    }

    /// The committed history, oldest first.
    #[must_use]
    pub fn history(&self) -> &[Transaction] {
        &self.journal
    }

    /// Replaces the per-entry compute and recomputes everything.
    pub fn set_computer(&mut self, computer: Box<dyn FeatureComputer>) {
        self.computer = computer;
        let mut events = Vec::new();
        compute_all(&mut self.state, self.computer.as_mut(), &mut events);
        self.events.deliver(&events);
    }

    /// Replaces the message catalog of health messages.
    pub fn set_catalog(&mut self, catalog: Box<dyn MessageCatalog>) {
        self.catalog = catalog;
    }

    /// The root component of the feature layer (read-only: every change goes through the
    /// design so it is captured in the history).
    #[must_use]
    pub const fn root_component(&self) -> &Component {
        &self.state.component
    }

    // =================================================================== transactions

    /// Applies and records one transaction, then recomputes and delivers the events.
    pub(crate) fn commit(&mut self, label: &str, undoable: bool, ops: Vec<Op>) -> DesignResult<()> {
        let mut recorded = self.record_before(&ops)?;
        let ops = self.redirected(ops)?;
        recorded.extend(ops);
        self.commit_ops_as(label, undoable, recorded, true)
    }

    /// Applies and records one transaction. Without `record` nothing is added to it for
    /// features whose bodies are not recorded, as when it is done again.
    fn commit_ops_as(
        &mut self,
        label: &str,
        undoable: bool,
        ops: Vec<Op>,
        record: bool,
    ) -> DesignResult<()> {
        let mut events = Vec::new();
        for op in &ops {
            match self.state.apply(op) {
                Ok(ev) => events.extend(ev),
                Err(e) => {
                    self.rebuild()?;
                    return Err(e);
                }
            }
        }
        if let Err(e) = compute_minimum(&mut self.state, self.computer.as_mut(), &mut events) {
            self.rebuild()?;
            return Err(e);
        }
        // Configuration rules follow every change: their corrections and statuses are
        // part of the same step.
        let follow = if self.rules_held == 0 {
            self.rules_follow_up()
        } else {
            Vec::new()
        };
        let mut ops = ops;
        if !follow.is_empty() {
            for op in &follow {
                match self.state.apply(op) {
                    Ok(ev) => events.extend(ev),
                    Err(e) => {
                        self.rebuild()?;
                        return Err(e);
                    }
                }
            }
            if let Err(e) = compute_minimum(&mut self.state, self.computer.as_mut(), &mut events) {
                self.rebuild()?;
                return Err(e);
            }
            ops.extend(follow);
        }
        if record {
            ops.extend(self.record_given()?);
        }
        if !self.state.given_bodies.is_empty()
            && !(ops.iter()).all(|op| self.state.leaves_bodies(op))
        {
            self.state.settle_places();
        }
        self.journal.push(Transaction {
            label: label.to_owned(),
            undoable,
            ops,
        });
        if undoable {
            self.redo.clear();
        }
        events.push(DesignEvent::TransactionCommitted {
            label: label.to_owned(),
        });
        self.events.deliver(&events);
        Ok(())
    }

    /// Records the bodies of the features that have no record, as far as all of them are
    /// there, and returns the operations that do.
    fn record_given(&mut self) -> DesignResult<Vec<Op>> {
        let ops = self.state.unrecorded_bodies();
        let built = self.state.revision;
        for op in &ops {
            self.state.apply(op)?;
        }
        self.state.keep_solids(built);
        Ok(ops)
    }

    /// Records the bodies of features from before this was kept, which have those at their
    /// places, ahead of operations that may move them. Until then, and when undoing and
    /// redoing in such a history, all is as it was saved.
    fn record_before(&mut self, ops: &[Op]) -> DesignResult<Vec<Op>> {
        let rolled = self.state.marker < self.state.entries.len();
        if self.state.ungiven.is_empty()
            || !rolled && ops.iter().all(|op| self.state.leaves_bodies(op))
        {
            return Ok(Vec::new());
        }
        self.record_missing()
    }

    /// Commits the records of all features from before this was kept, so that what reads
    /// the bodies they were given has those, and not the ones at their places by now.
    pub(crate) fn commit_records(&mut self, label: &str) -> DesignResult<()> {
        if self.state.ungiven.is_empty() {
            return Ok(());
        }
        let ops = self.record_missing()?;
        if !ops.is_empty() {
            self.commit_ops_as(label, true, ops, false)?;
            self.state.settle_places();
        }
        Ok(())
    }

    /// Makes the records that are missing and returns the operations that do.
    fn record_missing(&mut self) -> DesignResult<Vec<Op>> {
        let rolled = self.state.marker < self.state.entries.len();
        let mut recorded = self.record_given()?;
        let behind = |entry: &u64| {
            self.state.pos(*entry) > Some(self.state.marker) && self.state.names_bodies(*entry)
        };
        if rolled && self.state.ungiven.iter().any(behind) {
            // Those the timeline is rolled back to before, as they are with it at the end.
            self.state.apply(&Op::SetMarker(self.state.entries.len()))?;
            let mut sink = Vec::new();
            let computed = compute_minimum(&mut self.state, self.computer.as_mut(), &mut sink);
            let more = self.state.unrecorded_bodies();
            self.rebuild()?;
            computed?;
            for op in recorded.iter().chain(&more) {
                self.state.apply(op)?;
            }
            recorded.extend(more);
        }
        // A feature that does not find all its bodies now has those it was given.
        let wanting: BTreeSet<u64> = (self.state.ungiven.iter().copied())
            .filter(|entry| self.state.names_bodies(*entry))
            .collect();
        if !wanting.is_empty() {
            for op in self.bodies_when_given(&wanting)? {
                self.state.apply(&op)?;
                recorded.push(op);
            }
        }
        Ok(recorded)
    }

    /// The records of the bodies at the places features were given, as the design was right
    /// then.
    fn bodies_when_given(&mut self, wanted: &BTreeSet<u64>) -> DesignResult<Vec<Op>> {
        let mut state = State::new(self.state.uid, &self.seed);
        state.sketches.replaying = true;
        let (mut sink, mut found) = (Vec::new(), BTreeMap::new());
        for t in &self.journal {
            for op in &t.ops {
                state.apply(op)?;
                for entry in state.ungiven.clone() {
                    if !wanted.contains(&entry) {
                        state.ungiven.remove(&entry);
                        continue;
                    }
                    // What comes before it has to be known; what follows may not be yet.
                    let _ = compute_minimum(&mut state, self.computer.as_mut(), &mut sink);
                    if let Some(bodies) = state.bodies_by_place(entry) {
                        found.insert(entry, Op::BodiesGiven { entry, bodies });
                        state.ungiven.remove(&entry);
                    }
                }
            }
            compute_minimum(&mut state, self.computer.as_mut(), &mut sink)?;
            sink.clear();
        }
        Ok(found.into_values().collect())
    }

    /// Withdraws the transaction just committed (a creation whose result failed) and
    /// rebuilds the state without it.
    pub(crate) fn retract_last(&mut self) -> DesignResult<()> {
        self.journal.pop();
        self.rebuild()
    }

    /// The health message catalog.
    pub(crate) fn message_catalog(&self) -> &dyn MessageCatalog {
        self.catalog.as_ref()
    }

    /// Rebuilds the state from the seed and the history: each transaction is applied and
    /// followed by its recompute, exactly as when it was committed.
    fn rebuild(&mut self) -> DesignResult<()> {
        let mut state = State::new(self.state.uid, &self.seed);
        state.root_name.clone_from(&self.state.root_name);
        let root_id = self.root_id();
        let mut sink = Vec::new();
        state.sketches.replaying = true;
        for t in &self.journal {
            for op in &t.ops {
                state.apply(op).map_err(|e| {
                    DesignError::internal(format!(
                        "history does not replay at '{}': {}",
                        t.label,
                        e.message()
                    ))
                })?;
            }
            compute_minimum(&mut state, self.computer.as_mut(), &mut sink).map_err(|e| {
                DesignError::internal(format!("history recompute failed: {}", e.message()))
            })?;
            sink.clear();
        }
        state.sketches.replaying = false;
        state.settle_places();
        self.state = state;
        self.set_root_id(root_id);
        Ok(())
    }

    /// Begins a transaction group: every transaction committed until the group ends
    /// becomes one transaction under `label`, so the whole group is one undo step.
    /// Groups nest; only the outermost one merges.
    pub fn begin_transaction(&mut self, label: &str) {
        self.groups.push((self.journal.len(), self.redo.clone()));
        if self.groups.len() == 1 {
            self.group_label = label.to_owned();
        }
    }

    /// Makes several steps one change: one undo step, which the configuration rules follow
    /// once when all of it is done. An error withdraws all of it.
    ///
    /// # Errors
    /// The failure of `with`, or of the change the rules ask for.
    pub fn as_one_change<T>(
        &mut self,
        label: &str,
        with: impl FnOnce(&mut Self) -> DesignResult<T>,
    ) -> DesignResult<T> {
        let before = self.journal.len();
        self.begin_transaction(label);
        let result = self.without_rules(with).and_then(|out| {
            if self.rules_held == 0
                && self.journal.len() > before
                && !self.rules_follow_up().is_empty()
            {
                self.commit_ops_as(label, true, Vec::new(), true)?;
            }
            Ok(out)
        });
        if result.is_ok() {
            self.commit_transaction();
        } else {
            self.abort_transaction()?;
        }
        result
    }

    /// Runs `with` while no configuration rules follow its steps.
    pub(crate) fn without_rules<T>(&mut self, with: impl FnOnce(&mut Self) -> T) -> T {
        self.rules_held += 1;
        let result = with(self);
        self.rules_held -= 1;
        result
    }

    /// Ends the innermost transaction group and keeps its changes. The outermost group's
    /// transactions are merged into one, undoable when any of them is. A group that
    /// committed nothing leaves no transaction. False when no group is open.
    pub fn commit_transaction(&mut self) -> bool {
        let Some((mark, _)) = self.groups.pop() else {
            return false;
        };
        if self.groups.is_empty() && self.journal.len() > mark {
            let parts: Vec<Transaction> = self.journal.drain(mark..).collect();
            let undoable = parts.iter().any(|t| t.undoable);
            let ops = parts.into_iter().flat_map(|t| t.ops).collect();
            self.journal.push(Transaction {
                label: std::mem::take(&mut self.group_label),
                undoable,
                ops,
            });
        }
        true
    }

    /// Ends the innermost transaction group and withdraws every transaction committed in
    /// it: the design and the redo history return to the state the group began in.
    ///
    /// # Errors
    /// Code 2 when the remaining history does not replay.
    pub fn abort_transaction(&mut self) -> DesignResult<bool> {
        let Some((mark, redo)) = self.groups.pop() else {
            return Ok(false);
        };
        self.redo = redo;
        if self.journal.len() > mark {
            self.journal.truncate(mark);
            self.rebuild()?;
        }
        Ok(true)
    }

    /// Whether a transaction group is open.
    #[must_use]
    pub fn in_transaction(&self) -> bool {
        !self.groups.is_empty()
    }

    /// Undoes the latest undoable transaction. False when there is nothing to undo.
    ///
    /// # Errors
    /// Code 2 when the remaining history does not replay.
    pub fn undo(&mut self) -> DesignResult<bool> {
        api(|| {
            if self.in_transaction() {
                return Err(DesignError::bad_call(
                    "undo is not possible inside a transaction",
                ));
            }
            let Some(i) = self.journal.iter().rposition(|t| t.undoable) else {
                return Ok(false);
            };
            let t = self.journal.remove(i);
            self.rebuild()?;
            let label = t.label.clone();
            self.redo.push(t);
            self.events.deliver(&[DesignEvent::Undone { label }]);
            Ok(true)
        })
    }

    /// Redoes the latest undone transaction. False when there is nothing to redo.
    ///
    /// # Errors
    /// The transaction's own failure when it no longer applies.
    pub fn redo(&mut self) -> DesignResult<bool> {
        api(|| {
            if self.in_transaction() {
                return Err(DesignError::bad_call(
                    "redo is not possible inside a transaction",
                ));
            }
            let Some(t) = self.redo.pop() else {
                return Ok(false);
            };
            let label = t.label.clone();
            let redo = std::mem::take(&mut self.redo);
            let result = self.commit_ops_as(&t.label, t.undoable, t.ops, false);
            self.redo = redo;
            result?;
            self.events.deliver(&[DesignEvent::Redone { label }]);
            Ok(true)
        })
    }

    /// The undo labels of the undoable transactions, oldest first.
    #[must_use]
    pub fn undo_labels(&self) -> Vec<String> {
        self.journal
            .iter()
            .filter(|t| t.undoable)
            .map(|t| t.label.clone())
            .collect()
    }

    // =================================================================== events

    /// Subscribes a handler to every design event.
    pub fn subscribe(&mut self, handler: impl FnMut(&DesignEvent) + 'static) -> SubscriptionId {
        self.events.subscribe(Box::new(handler))
    }

    /// Removes a subscription; false when it was not subscribed.
    pub fn unsubscribe(&mut self, id: SubscriptionId) -> bool {
        self.events.unsubscribe(id)
    }

    /// Subscribes a handler to the notice a document sends before it writes a save; the
    /// handler may cancel the save.
    pub fn subscribe_document_saving(
        &mut self,
        handler: impl FnMut(&mut crate::events::DocumentSaving) + 'static,
    ) -> SubscriptionId {
        self.events.subscribe_saving(Box::new(handler))
    }

    pub(crate) fn deliver(&mut self, events: &[DesignEvent]) {
        self.events.deliver(events);
    }

    /// Sends the saving notice; true when a handler cancelled the save.
    pub(crate) fn notify_saving(&mut self, is_save_as: bool) -> bool {
        self.events.saving(is_save_as)
    }

    // =================================================================== handle checks

    pub(crate) fn entry_index(&self, key: EntryKey) -> DesignResult<u64> {
        if key.design != self.state.uid {
            return Err(DesignError::bad_call(
                "the object belongs to another design",
            ));
        }
        if self.state.entry(key.index).is_none() {
            return Err(DesignError::bad_call(
                "the timeline object no longer exists",
            ));
        }
        Ok(key.index)
    }

    pub(crate) fn param_index(&self, key: ParamKey) -> DesignResult<u64> {
        if key.design != self.state.uid {
            return Err(DesignError::bad_call(
                "the parameter belongs to another design",
            ));
        }
        if self.state.params.record(key.index).is_none() {
            return Err(DesignError::bad_call("the parameter no longer exists"));
        }
        Ok(key.index)
    }

    pub(crate) fn occurrence_index(&self, key: OccurrenceKey) -> DesignResult<u64> {
        if key.design != self.state.uid {
            return Err(DesignError::bad_call(
                "the occurrence belongs to another design",
            ));
        }
        if !self.state.occurrences.contains_key(&key.index) {
            return Err(DesignError::bad_call("the occurrence no longer exists"));
        }
        Ok(key.index)
    }

    /// `Design.timeline` availability: a direct design has no timeline (code 3).
    pub(crate) fn timeline_check(&self) -> DesignResult<()> {
        if self.state.parametric() {
            Ok(())
        } else {
            Err(DesignError::bad_call("the design is not parametric"))
        }
    }

    // =================================================================== design type / intent

    /// `designType`.
    #[must_use]
    pub fn design_type(&self) -> DesignType {
        self.state.design_type
    }

    /// `designType` setter. Parametric to direct deletes the timeline and all history;
    /// direct to parametric starts capturing (one base feature when the design has
    /// bodies). Setting the current type changes nothing.
    ///
    /// # Errors
    /// None in this model; the member reports success.
    pub fn set_design_type(&mut self, design_type: DesignType) -> DesignResult<bool> {
        api(|| {
            if design_type == self.state.design_type {
                return Ok(true);
            }
            self.commit(
                "change design type",
                true,
                vec![Op::SetDesignType(design_type)],
            )?;
            Ok(true)
        })
    }

    /// `designIntent`: the stored intent, or Hybrid for a design without a
    /// design-experience record.
    #[must_use]
    pub fn design_intent(&self) -> DesignIntent {
        if self.state.has_experience {
            self.state.intent
        } else {
            DesignIntent::Hybrid
        }
    }

    /// `designIntent` setter: a value outside 0–2 is code 3; the current value is a no-op;
    /// a change to Part from Assembly or Hybrid needs a design without child components
    /// (code 3 otherwise). Part to Assembly keeps modeling enabled when the root
    /// component has bodies; every other route into Assembly starts with modeling
    /// disabled. One undo step.
    ///
    /// # Errors
    /// Code 3 as above.
    pub fn set_design_intent(&mut self, value: i32) -> DesignResult<bool> {
        api(|| {
            let target = DesignIntent::from_api(value).ok_or_else(|| {
                DesignError::bad_call(format!("design intent value {value} out of range"))
            })?;
            if self.state.has_experience && target == self.state.intent {
                return Ok(true);
            }
            if target == DesignIntent::Part && self.state.child_component_count() > 0 {
                return Err(DesignError::bad_call(
                    "a design with child components cannot become a part design",
                ));
            }
            self.commit(target.label(), true, vec![Op::SetIntent(target)])?;
            Ok(true)
        })
    }

    /// `isModelingInAssemblyEnabled`.
    ///
    /// # Errors
    /// Code 3 when the intent is not Assembly.
    pub fn is_modeling_in_assembly_enabled(&self) -> DesignResult<bool> {
        api(|| {
            if self.design_intent() != DesignIntent::Assembly {
                return Err(DesignError::bad_call(
                    "modeling in an assembly applies to assembly designs only",
                ));
            }
            Ok(self.state.modeling_in_assembly)
        })
    }

    /// `isModelingInAssemblyEnabled` setter: one undo step, even for the current value.
    ///
    /// # Errors
    /// Code 3 when the intent is not Assembly.
    pub fn set_modeling_in_assembly_enabled(&mut self, on: bool) -> DesignResult<bool> {
        api(|| {
            if self.design_intent() != DesignIntent::Assembly {
                return Err(DesignError::bad_call(
                    "modeling in an assembly applies to assembly designs only",
                ));
            }
            let label = if on {
                "enable modeling in assembly"
            } else {
                "disable modeling in assembly"
            };
            self.commit(label, true, vec![Op::SetModelingInAssembly(on)])?;
            Ok(true)
        })
    }

    // =================================================================== units

    /// `FusionUnitsManager.unitSystem` (API value).
    #[must_use]
    pub fn unit_system(&self) -> UnitSystem {
        self.state.units.system()
    }

    /// `FusionUnitsManager.unitSystem` setter: out of range is code 3; selecting Custom
    /// when the design has no custom system creates one first in its own undo step.
    /// Setting the active value still runs the change.
    ///
    /// # Errors
    /// Code 3 as above.
    pub fn set_unit_system(&mut self, value: i32) -> DesignResult<bool> {
        api(|| {
            let system = check_unit_system(value, false)?;
            if system == UnitSystem::Custom && !self.state.units.custom_defined() {
                self.commit(
                    "create custom unit system",
                    true,
                    vec![Op::CreateCustomUnitSystem],
                )?;
            }
            self.commit("change units", true, vec![Op::SetUnitSystem(value)])?;
            Ok(true)
        })
    }

    /// `distanceDisplayUnits`.
    #[must_use]
    pub fn distance_display_units(&self) -> DistanceUnits {
        self.state.units.distance()
    }

    /// `distanceDisplayUnits` setter; the unit system becomes Custom.
    ///
    /// # Errors
    /// Code 3 for a value outside the enumeration.
    pub fn set_distance_display_units(&mut self, value: i32) -> DesignResult<bool> {
        api(|| {
            DistanceUnits::from_api(value).ok_or_else(|| {
                DesignError::bad_call(format!("distance unit value {value} out of range"))
            })?;
            self.commit("change units", true, vec![Op::SetDistanceUnits(value)])?;
            Ok(true)
        })
    }

    /// `massDisplayUnits`.
    #[must_use]
    pub fn mass_display_units(&self) -> MassUnits {
        self.state.units.mass()
    }

    /// `massDisplayUnits` setter; the unit system becomes Custom.
    ///
    /// # Errors
    /// Code 3 for a value outside the enumeration.
    pub fn set_mass_display_units(&mut self, value: i32) -> DesignResult<bool> {
        api(|| {
            MassUnits::from_api(value).ok_or_else(|| {
                DesignError::bad_call(format!("mass unit value {value} out of range"))
            })?;
            self.commit("change units", true, vec![Op::SetMassUnits(value)])?;
            Ok(true)
        })
    }

    /// The unit context expressions are read in.
    #[must_use]
    pub fn unit_context(&self) -> UnitContext {
        self.state.units.context()
    }

    // =================================================================== visibility, ground

    /// One object-visibility filter.
    #[must_use]
    pub fn is_visible(&self, flag: VisibilityFlag) -> bool {
        self.state.visibility[flag.index()]
    }

    /// Sets one object-visibility filter.
    ///
    /// # Errors
    /// None in this model.
    pub fn set_visible(&mut self, flag: VisibilityFlag, on: bool) -> DesignResult<bool> {
        api(|| {
            self.commit(
                "object visibility",
                false,
                vec![Op::SetVisibility(flag, on)],
            )?;
            Ok(true)
        })
    }

    /// `isAllObjectsVisible`: true only when every filter is on.
    #[must_use]
    pub fn is_all_objects_visible(&self) -> bool {
        self.state.visibility.iter().all(|v| *v)
    }

    /// `isAllObjectsVisible` setter: sets every filter to the value.
    ///
    /// # Errors
    /// None in this model.
    pub fn set_all_objects_visible(&mut self, on: bool) -> DesignResult<bool> {
        api(|| {
            self.commit("object visibility", false, vec![Op::SetAllVisible(on)])?;
            Ok(true)
        })
    }

    /// `isAdaptiveGroundPlane`: true exactly when the stored offset is 0.
    #[must_use]
    pub fn is_adaptive_ground_plane(&self) -> bool {
        self.state.ground_offset == 0.0
    }

    /// `isAdaptiveGroundPlane` setter: true resets the offset to 0. Only
    /// `setGroundPlaneOffset` leaves adaptive mode, so false is refused. Not an undo
    /// step.
    ///
    /// # Errors
    /// Code 3 for false.
    pub fn set_adaptive_ground_plane(&mut self, on: bool) -> DesignResult<bool> {
        api(|| {
            if !on {
                return Err(DesignError::bad_call(
                    "adaptive mode ends only by offsetting the ground plane",
                ));
            }
            self.commit("ground plane", false, vec![Op::SetAdaptiveGround])?;
            Ok(true)
        })
    }

    /// The ground plane's offset from its reference position (cm, positive toward the
    /// geometry), kept in single precision.
    #[must_use]
    pub fn ground_plane_offset(&self) -> f64 {
        f64::from(self.state.ground_offset)
    }

    /// `setGroundPlaneOffset`: adds the offset, in single precision, to the stored one.
    /// The argument is not checked: an infinite or NaN offset is stored as such. An
    /// offset of 0 keeps an adaptive plane adaptive. Not an undo step.
    ///
    /// # Errors
    /// None in this model.
    pub fn set_ground_plane_offset(&mut self, offset: f64) -> DesignResult<bool> {
        api(|| {
            #[allow(clippy::cast_possible_truncation)]
            let single = offset as f32;
            self.commit("ground plane", false, vec![Op::OffsetGround(single)])?;
            Ok(true)
        })
    }

    // =================================================================== content

    /// Adds a feature of `class` with the class's initial parameter roles and the given
    /// initial expressions (missing ones are `0`). The feature lands at the marker and is
    /// live; in a direct design it has no timeline object and the result is `None`.
    ///
    /// # Errors
    /// Code 3 when there are more expressions than roles or an expression does not fit
    /// its role.
    pub fn add_feature(
        &mut self,
        class: FeatureClass,
        expressions: &[&str],
    ) -> DesignResult<Option<EntryKey>> {
        let roles: Vec<&str> = class.initial_parameter_roles().to_vec();
        self.add_feature_with_roles(class, &roles, expressions)
    }

    /// Adds a feature with an explicit role list (the class's options decide which roles
    /// exist).
    ///
    /// # Errors
    /// As [`Design::add_feature`].
    pub fn add_feature_with_roles(
        &mut self,
        class: FeatureClass,
        roles: &[&str],
        expressions: &[&str],
    ) -> DesignResult<Option<EntryKey>> {
        api(|| {
            if expressions.len() > roles.len() {
                return Err(DesignError::bad_call(
                    "more expressions than parameter roles",
                ));
            }
            let parametric = self.state.parametric();
            let before = self.state.next_index;
            self.commit(
                &format!("create {}", class.default_name()),
                true,
                vec![Op::AddFeature {
                    class: class.index(),
                    roles: roles.iter().map(|r| (*r).to_owned()).collect(),
                    expressions: expressions.iter().map(|e| (*e).to_owned()).collect(),
                }],
            )?;
            if !parametric {
                return Ok(None);
            }
            Ok(self
                .state
                .entries
                .iter()
                .find(|e| e.index >= before && matches!(e.data, EntryData::Feature { .. }))
                .map(|e| self.state.entry_key(e.index)))
        })
    }

    /// Adds a sketch at the marker.
    ///
    /// # Errors
    /// Code 3 in a direct design; code 3 for an empty explicit name.
    pub fn add_sketch(&mut self, name: Option<&str>) -> DesignResult<EntryKey> {
        api(|| {
            self.timeline_check()?;
            if name.is_some_and(str::is_empty) {
                return Err(DesignError::bad_call("a sketch name must not be empty"));
            }
            let before = self.state.next_index;
            self.commit(
                "create sketch",
                true,
                vec![Op::AddSketch(name.map(str::to_owned))],
            )?;
            Ok(self.state.entry_key(before))
        })
    }

    /// Adds a linear driving dimension to a sketch: a model parameter owned by the sketch,
    /// in the design's length unit.
    ///
    /// # Errors
    /// Code 3 for a stale or non-sketch entry, or an expression that does not evaluate
    /// to a length.
    pub fn add_sketch_dimension(
        &mut self,
        sketch: EntryKey,
        expression: &str,
    ) -> DesignResult<ParamKey> {
        self.add_sketch_dimension_of_kind(sketch, SketchDimensionKind::Linear, expression)
    }

    /// Adds a driving dimension of a kind to a sketch: a model parameter owned by the
    /// sketch, in the design's angle unit for an angular dimension and its length unit
    /// otherwise. Its role is the kind name, a hyphen and one more than the number of
    /// the sketch's dimensions of that kind counting the new one.
    ///
    /// # Errors
    /// Code 3 for a stale or non-sketch entry, or an expression that does not evaluate
    /// to the kind's unit.
    pub fn add_sketch_dimension_of_kind(
        &mut self,
        sketch: EntryKey,
        kind: SketchDimensionKind,
        expression: &str,
    ) -> DesignResult<ParamKey> {
        api(|| {
            let index = self.entry_index(sketch)?;
            if !matches!(
                self.state.entry(index).map(|e| &e.data),
                Some(EntryData::Sketch { .. })
            ) {
                return Err(DesignError::bad_call("the entry is not a sketch"));
            }
            let before = self.state.next_index;
            self.commit(
                "add dimension",
                true,
                vec![Op::AddSketchDimension {
                    sketch: index,
                    kind,
                    expression: expression.to_owned(),
                }],
            )?;
            Ok(self.state.param_key(before))
        })
    }

    /// Creates an occurrence of a new child component at a placement. In a parametric
    /// design the creation is a timeline entry.
    ///
    /// # Errors
    /// Code 3 for a non-finite placement or an empty explicit name.
    pub fn add_occurrence(
        &mut self,
        name: Option<&str>,
        transform: Transform,
    ) -> DesignResult<OccurrenceKey> {
        api(|| {
            if transform.iter().any(|v| !v.is_finite()) {
                return Err(DesignError::bad_call("the placement must be finite"));
            }
            if name.is_some_and(str::is_empty) {
                return Err(DesignError::bad_call("a component name must not be empty"));
            }
            // The component takes the first index, its occurrence the next.
            let before = self.state.next_index + 1;
            self.commit(
                "new component",
                true,
                vec![Op::AddOccurrence {
                    name: name.map(str::to_owned),
                    transform,
                    parent: self.state.active_component(),
                    id: Some(crate::document::random_guid()),
                    kind: NewComponentKind::Local,
                    color: Some(crate::components::next_cycle_color()),
                    ground_to_parent: self.new_ground_to_parent(
                        self.state.active_component(),
                        &NewComponentKind::Local,
                    ),
                }],
            )?;
            Ok(self.state.occurrence_key(before))
        })
    }

    /// Records that `consumer` consumes `supplier` (default bits [`DEP_INPUT`]).
    ///
    /// # Errors
    /// As [`Design::add_dependency_with_bits`].
    pub fn add_dependency(&mut self, supplier: EntryKey, consumer: EntryKey) -> DesignResult<()> {
        self.add_dependency_with_bits(supplier, consumer, DEP_INPUT)
    }

    /// Records that `consumer` consumes `supplier` with these dependency bits. The
    /// supplier must come first in the timeline, and the dependency must not close a
    /// cycle.
    ///
    /// # Errors
    /// Code 3 for stale handles, a group, zero bits, a supplier after the consumer, or a
    /// cycle.
    pub fn add_dependency_with_bits(
        &mut self,
        supplier: EntryKey,
        consumer: EntryKey,
        bits: u16,
    ) -> DesignResult<()> {
        api(|| {
            let s = self.entry_index(supplier)?;
            let c = self.entry_index(consumer)?;
            if bits == 0 {
                return Err(DesignError::bad_call("a dependency needs at least one bit"));
            }
            if self
                .state
                .entry(s)
                .is_some_and(crate::state::Entry::is_group)
                || self
                    .state
                    .entry(c)
                    .is_some_and(crate::state::Entry::is_group)
            {
                return Err(DesignError::bad_call(
                    "a timeline group has no dependencies",
                ));
            }
            if would_cycle(&self.state, s, c) {
                return Err(DesignError::bad_call("the dependency would form a cycle"));
            }
            if self.state.pos(s) > self.state.pos(c) {
                return Err(DesignError::bad_call(
                    "a consumed entry must come before its consumer",
                ));
            }
            self.commit(
                "add dependency",
                true,
                vec![Op::AddDependency {
                    supplier: s,
                    consumer: c,
                    bits,
                }],
            )
        })
    }

    // =================================================================== entry views

    /// Every timeline node in timeline order (group nodes included).
    #[must_use]
    pub fn entries(&self) -> Vec<EntryKey> {
        self.state
            .entries
            .iter()
            .map(|e| self.state.entry_key(e.index))
            .collect()
    }

    /// Timeline entries owned by a component, in timeline order.
    pub fn component_entries(
        &self,
        component: crate::types::ComponentKey,
    ) -> DesignResult<Vec<EntryKey>> {
        api(|| {
            let c = self.component_index(component)?;
            Ok(self
                .state
                .entries
                .iter()
                .filter(|e| e.component == c)
                .map(|e| self.state.entry_key(e.index))
                .collect())
        })
    }

    /// What an entry is.
    #[must_use]
    pub fn entry_kind(&self, key: EntryKey) -> Option<EntryKind> {
        self.entry_index(key)
            .ok()
            .and_then(|i| self.state.entry(i))
            .map(crate::state::Entry::kind)
    }

    /// The feature-layer feature behind a feature entry.
    #[must_use]
    pub fn feature_id(&self, key: EntryKey) -> Option<FeatureId> {
        let i = self.entry_index(key).ok()?;
        match self.state.entry(i)?.data {
            EntryData::Feature { fid, .. } => Some(fid),
            _ => None,
        }
    }

    /// The model parameters an entry owns, in creation order.
    #[must_use]
    pub fn entry_parameters(&self, key: EntryKey) -> Vec<ParamKey> {
        self.entry_index(key)
            .map(|i| {
                self.state
                    .params
                    .owned_by(i)
                    .into_iter()
                    .map(|p| self.state.param_key(p))
                    .collect()
            })
            .unwrap_or_default()
    }

    /// The parameter roles and values (internal units) of an entry at its last compute,
    /// and how many times it was computed.
    #[must_use]
    pub fn computed_values(&self, key: EntryKey) -> Option<(Vec<(String, f64)>, u64)> {
        let i = self.entry_index(key).ok()?;
        self.state
            .results
            .get(&i)
            .map(|r| (r.values.clone(), r.computations))
    }

    /// Whether the root component has bodies at the current marker.
    #[must_use]
    pub fn has_bodies(&self) -> bool {
        self.state.has_bodies()
    }

    // =================================================================== timeline

    /// `Timeline.count`: the represented items.
    ///
    /// # Errors
    /// Code 3 in a direct design.
    pub fn timeline_count(&self) -> DesignResult<usize> {
        api(|| {
            self.timeline_check()?;
            Ok(self.state.represented().len())
        })
    }

    /// `Timeline.item(index)`: `None` out of range.
    ///
    /// # Errors
    /// Code 3 in a direct design.
    pub fn timeline_item(&self, index: usize) -> DesignResult<Option<EntryKey>> {
        api(|| {
            self.timeline_check()?;
            Ok(self
                .state
                .represented()
                .get(index)
                .map(|i| self.state.entry_key(*i)))
        })
    }

    /// `Timeline.markerPosition`.
    ///
    /// # Errors
    /// Code 3 in a direct design.
    pub fn marker_position(&self) -> DesignResult<usize> {
        api(|| {
            self.timeline_check()?;
            Ok(self.state.marker_position())
        })
    }

    /// `Timeline.markerPosition` setter: negative or above `count` is code 3; the current
    /// position returns true without a change.
    ///
    /// # Errors
    /// Code 3 as above, or in a direct design.
    pub fn set_marker_position(&mut self, value: i64) -> DesignResult<bool> {
        api(|| {
            self.timeline_check()?;
            if value < 0 {
                return Err(DesignError::bad_call("the marker position is negative"));
            }
            let position = usize::try_from(value).unwrap_or(usize::MAX);
            if position > self.state.represented().len() {
                return Err(DesignError::bad_call("the marker position is past the end"));
            }
            if position == self.state.marker_position() {
                return Ok(true);
            }
            let flat = self
                .state
                .flat_marker_for(position)
                .ok_or_else(|| DesignError::internal("marker target not found"))?;
            self.commit(ROLL_LABEL, true, vec![Op::SetMarker(flat)])?;
            Ok(true)
        })
    }

    /// Moves the marker to an item position; `None` (a step past either end) changes
    /// nothing and reports true.
    fn step_marker(&mut self, to: Option<usize>) -> DesignResult<bool> {
        let Some(to) = to else {
            return Ok(true);
        };
        self.set_marker_position(i64::try_from(to).unwrap_or(i64::MAX))
    }

    /// `Timeline.moveToBeginning`.
    ///
    /// # Errors
    /// Code 3 in a direct design.
    pub fn move_to_beginning(&mut self) -> DesignResult<bool> {
        api(|| {
            self.timeline_check()?;
            self.step_marker(Some(0))
        })
    }

    /// `Timeline.moveToEnd`.
    ///
    /// # Errors
    /// Code 3 in a direct design.
    pub fn move_to_end(&mut self) -> DesignResult<bool> {
        api(|| {
            self.timeline_check()?;
            let count = self.state.represented().len();
            self.step_marker(Some(count))
        })
    }

    /// `Timeline.movetoNextStep`: at the end it returns true without a change or an undo
    /// step.
    ///
    /// # Errors
    /// Code 3 in a direct design.
    pub fn move_to_next_step(&mut self) -> DesignResult<bool> {
        api(|| {
            self.timeline_check()?;
            let p = self.state.marker_position();
            let count = self.state.represented().len();
            self.step_marker((p < count).then_some(p + 1))
        })
    }

    /// `Timeline.moveToPreviousStep`: at the beginning it returns true without a change or
    /// an undo step.
    ///
    /// # Errors
    /// Code 3 in a direct design.
    pub fn move_to_previous_step(&mut self) -> DesignResult<bool> {
        api(|| {
            self.timeline_check()?;
            let p = self.state.marker_position();
            self.step_marker(p.checked_sub(1))
        })
    }

    /// `Timeline.play`: rolls to the beginning (no step when already there), then steps
    /// the marker forward to the end, one undo step per item.
    ///
    /// # Errors
    /// Code 3 in a direct design.
    pub fn play(&mut self) -> DesignResult<bool> {
        api(|| {
            self.timeline_check()?;
            self.move_to_beginning()?;
            while self.state.marker_position() < self.state.represented().len() {
                self.move_to_next_step()?;
            }
            Ok(true)
        })
    }

    /// `Timeline.deleteAllAfterMarker`.
    ///
    /// # Errors
    /// Code 3 in a direct design.
    pub fn delete_all_after_marker(&mut self) -> DesignResult<bool> {
        api(|| {
            self.timeline_check()?;
            let doomed: Vec<u64> = self.state.entries[self.state.marker..]
                .iter()
                .rev()
                .map(|e| e.index)
                .collect();
            if doomed.is_empty() {
                return Ok(true);
            }
            self.commit("delete", true, vec![Op::DeleteEntries(doomed)])?;
            Ok(true)
        })
    }

    // -------------------------------------------------------------- TimelineObject

    /// `TimelineObject.index`: −1 when not represented.
    ///
    /// # Errors
    /// Code 3 for a stale or foreign object.
    pub fn entry_item_index(&self, key: EntryKey) -> DesignResult<i64> {
        api(|| {
            let i = self.entry_index(key)?;
            Ok(self.state.item_index(i))
        })
    }

    /// `TimelineObject.isGroup`.
    ///
    /// # Errors
    /// Code 3 for a stale or foreign object.
    pub fn is_group(&self, key: EntryKey) -> DesignResult<bool> {
        api(|| {
            let i = self.entry_index(key)?;
            Ok(self
                .state
                .entry(i)
                .is_some_and(crate::state::Entry::is_group))
        })
    }

    /// `TimelineObject.isRolledBack`.
    ///
    /// # Errors
    /// Code 3 for a stale or foreign object.
    pub fn is_rolled_back(&self, key: EntryKey) -> DesignResult<bool> {
        api(|| {
            let i = self.entry_index(key)?;
            Ok(self.state.is_rolled_back(i))
        })
    }

    /// `TimelineObject.isSuppressed`.
    ///
    /// # Errors
    /// Code 3 for a stale or foreign object.
    pub fn is_suppressed(&self, key: EntryKey) -> DesignResult<bool> {
        api(|| {
            let i = self.entry_index(key)?;
            Ok(self.state.entry(i).is_some_and(|e| e.suppressed))
        })
    }

    /// `TimelineObject.isSuppressed` setter; a group's object suppresses every entry in
    /// the group. The current state changes nothing.
    ///
    /// # Errors
    /// Code 3 for a stale or foreign object.
    pub fn set_entry_suppressed(&mut self, key: EntryKey, suppressed: bool) -> DesignResult<bool> {
        self.set_suppressed(&[Entity::TimelineObject(key)], suppressed)
    }

    /// `TimelineObject.name` (shared with the entity).
    ///
    /// # Errors
    /// Code 3 for a stale or foreign object.
    pub fn entry_name(&self, key: EntryKey) -> DesignResult<String> {
        api(|| {
            let i = self.entry_index(key)?;
            Ok(self
                .state
                .entry(i)
                .map(|e| self.state.entry_name(e))
                .unwrap_or_default())
        })
    }

    /// `TimelineObject.name` setter: renames the entry and its entity. A feature name
    /// already in use is replaced by a unique one.
    ///
    /// # Errors
    /// Code 3 for an empty name or a stale object.
    pub fn set_entry_name(&mut self, key: EntryKey, name: &str) -> DesignResult<bool> {
        api(|| {
            let i = self.entry_index(key)?;
            if name.is_empty() {
                return Err(DesignError::bad_call("a name must not be empty"));
            }
            self.commit("rename", true, vec![Op::RenameEntry(i, name.to_owned())])?;
            Ok(true)
        })
    }

    /// `TimelineObject.healthState`: Unknown for groups.
    ///
    /// # Errors
    /// Code 3 for a stale or foreign object.
    pub fn health_state(&self, key: EntryKey) -> DesignResult<HealthState> {
        api(|| {
            let i = self.entry_index(key)?;
            Ok(self.state.entry_health(i))
        })
    }

    /// `TimelineObject.errorOrWarningMessage`.
    ///
    /// # Errors
    /// Code 3 for a stale or foreign object.
    pub fn error_or_warning_message(&self, key: EntryKey) -> DesignResult<String> {
        api(|| {
            let i = self.entry_index(key)?;
            let statuses = self
                .state
                .results
                .get(&i)
                .map(|r| r.statuses.clone())
                .unwrap_or_default();
            Ok(error_or_warning_message(
                self.state.entry_health(i),
                &statuses,
                self.catalog.as_ref(),
            ))
        })
    }

    /// `TimelineObject.parentGroup`.
    ///
    /// # Errors
    /// Code 3 for a stale or foreign object.
    pub fn parent_group(&self, key: EntryKey) -> DesignResult<Option<EntryKey>> {
        api(|| {
            let i = self.entry_index(key)?;
            Ok(self
                .state
                .entry(i)
                .and_then(|e| e.parent_group)
                .map(|g| self.state.entry_key(g)))
        })
    }

    /// `TimelineObject.rollTo(rollBefore)`: moves the marker just before or just after
    /// the item.
    ///
    /// # Errors
    /// Code 3 for an expanded group, an entry hidden in a collapsed group, or a stale
    /// object.
    pub fn roll_to(&mut self, key: EntryKey, before: bool) -> DesignResult<bool> {
        api(|| {
            let i = self.entry_index(key)?;
            if !self.state.is_represented(i) {
                return Err(DesignError::bad_call(
                    "the object is not shown in the timeline",
                ));
            }
            let target = self
                .state
                .roll_target(i, before)
                .ok_or_else(|| DesignError::internal("roll target not found"))?;
            if target == self.state.marker {
                return Ok(true);
            }
            self.commit(ROLL_LABEL, true, vec![Op::SetMarker(target)])?;
            Ok(true)
        })
    }

    /// `TimelineObject.canReorder(beforeIndex)`: −1 tests the end. True when the index
    /// lies in the item's reorder window and the item just before it (when there is
    /// one) is live; false, without an error, otherwise.
    ///
    /// # Errors
    /// Code 3 for an expanded group or a stale object.
    pub fn can_reorder(&self, key: EntryKey, before_index: i64) -> DesignResult<bool> {
        api(|| {
            let i = self.entry_index(key)?;
            self.reorder_check(i, before_index).map(|t| t.is_some())
        })
    }

    /// The reorder target when the move is legal: `Some(None)` for the end.
    fn reorder_check(&self, index: u64, before_index: i64) -> DesignResult<Option<Option<usize>>> {
        if !self.state.is_represented(index) {
            return Err(DesignError::bad_call(
                "the object is not shown in the timeline",
            ));
        }
        let items = self.state.represented();
        let count = items.len();
        let Some((lower, upper)) = self.state.reorder_window(index) else {
            return Ok(None);
        };
        let before = match before_index {
            -1 => count,
            b if b < -1 => return Ok(None),
            b => usize::try_from(b).unwrap_or(usize::MAX),
        };
        if before > count || before < lower || before > upper {
            return Ok(None);
        }
        // Nothing may go after a rolled-back item.
        if before > 0 && self.state.is_rolled_back(items[before - 1]) {
            return Ok(None);
        }
        Ok(Some((before < count).then_some(before)))
    }

    /// `TimelineObject.reorder(beforeIndex)`. A move to the item's own index or the
    /// index just after it is true without a change. −1 moves nothing: it is code 2
    /// unless the item is already last. A move `canReorder` refuses is code 2.
    ///
    /// # Errors
    /// Code 3 for an expanded group or a stale object; code 2 as above.
    pub fn reorder(&mut self, key: EntryKey, before_index: i64) -> DesignResult<bool> {
        api(|| {
            let i = self.entry_index(key)?;
            let legal = self.reorder_check(i, before_index)?;
            let items = self.state.represented();
            let own = items.iter().position(|x| *x == i).unwrap_or(usize::MAX);
            let before = match before_index {
                -1 => items.len(),
                b => usize::try_from(b).unwrap_or(usize::MAX),
            };
            if before == own || before == own.saturating_add(1) {
                return Ok(true);
            }
            if before_index == -1 {
                return Err(DesignError::internal(
                    "there is no item at the end to move before",
                ));
            }
            let Some(target) = legal else {
                return Err(DesignError::internal(
                    "the dependencies do not allow the move",
                ));
            };
            let before = self.state.reorder_target(target);
            self.commit("reorder", true, vec![Op::Reorder { entry: i, before }])?;
            Ok(true)
        })
    }

    /// `TimelineObject.isDeletable`: false for a snapshot and a group's own object. An
    /// entry other entries consume is deletable: its consumers stay and fail.
    ///
    /// # Errors
    /// Code 3 for a stale or foreign object.
    pub fn is_deletable(&self, key: EntryKey) -> DesignResult<bool> {
        api(|| {
            let i = self.entry_index(key)?;
            Ok(self.deletable(i))
        })
    }

    pub(crate) fn deletable(&self, index: u64) -> bool {
        let Some(e) = self.state.entry(index) else {
            return false;
        };
        !matches!(e.data, EntryData::Snapshot { .. } | EntryData::Group { .. })
    }

    /// `TimelineObject.deleteObject`: false without an error when the object is not
    /// deletable. Only the entry goes: the entries that consume it stay and recompute
    /// into error health, each reporting the reference it lost.
    ///
    /// # Errors
    /// Code 3 for a stale or foreign object.
    pub fn delete_object(&mut self, key: EntryKey) -> DesignResult<bool> {
        self.delete_objects(&[key])
    }

    /// The edit gate of timeline-based objects (§2.4): the marker is never moved here.
    /// A suppressed entry is code 3; an object without a timeline entry (or in a direct
    /// design) is code 2; an entry the marker does not roll back is code 3. "Rolled
    /// back" means the marker is anywhere before the entry.
    ///
    /// # Errors
    /// As above.
    pub fn edit_gate(&self, key: EntryKey) -> DesignResult<()> {
        api(|| {
            if key.design != self.state.uid || !self.state.parametric() {
                return Err(DesignError::internal("the object has no timeline entry"));
            }
            let Some(e) = self.state.entry(key.index) else {
                return Err(DesignError::internal("the object has no timeline entry"));
            };
            if e.suppressed {
                return Err(DesignError::bad_call("the object is suppressed"));
            }
            if !self.state.is_rolled_back(key.index) {
                return Err(DesignError::bad_call(
                    "roll the timeline back before the object to edit it",
                ));
            }
            Ok(())
        })
    }

    // -------------------------------------------------------------- groups

    /// `TimelineGroups.count`.
    ///
    /// # Errors
    /// Code 3 in a direct design.
    pub fn timeline_groups_count(&self) -> DesignResult<usize> {
        api(|| {
            self.timeline_check()?;
            Ok(self.state.groups().len())
        })
    }

    /// `TimelineGroups.item(index)`, in creation order; `None` out of range.
    ///
    /// # Errors
    /// Code 3 in a direct design.
    pub fn timeline_group(&self, index: usize) -> DesignResult<Option<EntryKey>> {
        api(|| {
            self.timeline_check()?;
            Ok(self
                .state
                .groups()
                .get(index)
                .map(|g| self.state.entry_key(*g)))
        })
    }

    /// `TimelineGroups.itemByName`: every group with the name (an empty array when none
    /// matches; an empty name is a plain miss).
    ///
    /// # Errors
    /// Code 3 for a null name or in a direct design.
    pub fn timeline_groups_by_name(&self, name: Option<&str>) -> DesignResult<Vec<EntryKey>> {
        api(|| {
            self.timeline_check()?;
            let name = name.ok_or_else(|| DesignError::bad_call("invalid argument name"))?;
            Ok(self
                .state
                .groups()
                .into_iter()
                .filter(|g| {
                    self.state
                        .entry(*g)
                        .is_some_and(|e| self.state.entry_name(e) == name)
                })
                .map(|g| self.state.entry_key(g))
                .collect())
        })
    }

    /// `TimelineGroups.add(startIndex, endIndex)`: groups the items from start to end
    /// (inclusive). Check order: a negative start or an end before the start is code 3; an
    /// index with no item, or an item that is a group, is code 2; then the request needs
    /// every collected item live (not rolled back) and at least two items (code 3). An
    /// existing group in the range is not checked; an item already in a group keeps its
    /// group. The new group is collapsed.
    ///
    /// # Errors
    /// As above; code 3 in a direct design.
    pub fn add_timeline_group(&mut self, start: i64, end: i64) -> DesignResult<EntryKey> {
        api(|| {
            if start < 0 {
                return Err(DesignError::bad_call("startIndex is negative"));
            }
            if end < start {
                return Err(DesignError::bad_call("endIndex is before startIndex"));
            }
            self.timeline_check()?;
            let items = self.state.represented();
            let mut collected = Vec::new();
            for k in start..=end {
                let item = usize::try_from(k)
                    .ok()
                    .and_then(|k| items.get(k).copied())
                    .ok_or_else(|| DesignError::internal("no timeline entry at the index"))?;
                if self
                    .state
                    .entry(item)
                    .is_some_and(crate::state::Entry::is_group)
                {
                    return Err(DesignError::internal(
                        "the timeline entry is not a design feature",
                    ));
                }
                collected.push(item);
            }
            if collected.is_empty() {
                return Err(DesignError::internal("nothing to group"));
            }
            if collected.iter().any(|i| self.state.is_rolled_back(*i)) {
                return Err(DesignError::bad_call(
                    "cannot group features that are rolled back",
                ));
            }
            if collected.len() < 2 {
                return Err(DesignError::bad_call("a group needs at least two features"));
            }
            let before = self.state.next_index;
            self.commit("create group", true, vec![Op::AddGroup(collected)])?;
            Ok(self.state.entry_key(before))
        })
    }

    fn group_index(&self, key: EntryKey) -> DesignResult<u64> {
        let i = self.entry_index(key)?;
        if !self
            .state
            .entry(i)
            .is_some_and(crate::state::Entry::is_group)
        {
            return Err(DesignError::bad_call("the object is not a timeline group"));
        }
        Ok(i)
    }

    fn group_data(&self, index: u64) -> (Vec<u64>, bool) {
        match self.state.entry(index).map(|e| &e.data) {
            Some(EntryData::Group {
                members, collapsed, ..
            }) => (members.clone(), *collapsed),
            _ => (Vec::new(), false),
        }
    }

    /// `TimelineGroup.isCollapsed`.
    ///
    /// # Errors
    /// Code 3 for a stale group.
    pub fn is_collapsed(&self, key: EntryKey) -> DesignResult<bool> {
        api(|| {
            let g = self.group_index(key)?;
            Ok(self.group_data(g).1)
        })
    }

    /// `TimelineGroup.isCollapsed` setter: the current state returns true without a
    /// transaction.
    ///
    /// # Errors
    /// Code 3 for a stale group.
    pub fn set_collapsed(&mut self, key: EntryKey, collapsed: bool) -> DesignResult<bool> {
        api(|| {
            let g = self.group_index(key)?;
            if self.group_data(g).1 == collapsed {
                return Ok(true);
            }
            let label = if collapsed {
                "collapse group"
            } else {
                "expand group"
            };
            self.commit(label, true, vec![Op::SetGroupCollapsed(g, collapsed)])?;
            Ok(true)
        })
    }

    /// `TimelineGroup.count`: the entries the group collected.
    ///
    /// # Errors
    /// Code 3 for a stale group.
    pub fn group_count(&self, key: EntryKey) -> DesignResult<usize> {
        api(|| {
            let g = self.group_index(key)?;
            Ok(self.group_data(g).0.len())
        })
    }

    /// `TimelineGroup.item(index)`; `None` out of range.
    ///
    /// # Errors
    /// Code 3 for a stale group.
    pub fn group_item(&self, key: EntryKey, index: usize) -> DesignResult<Option<EntryKey>> {
        api(|| {
            let g = self.group_index(key)?;
            Ok(self
                .group_data(g)
                .0
                .get(index)
                .map(|m| self.state.entry_key(*m)))
        })
    }

    /// `TimelineGroup.deleteMe(deleteGroupAndContents)`: only a collapsed group can be
    /// deleted. True deletes the group and its contents in one request; false removes the
    /// group and leaves the contents, ungrouped, in place.
    ///
    /// # Errors
    /// Code 2 for an expanded group; code 3 for a stale group.
    pub fn delete_group(&mut self, key: EntryKey, contents: bool) -> DesignResult<bool> {
        api(|| {
            let g = self.group_index(key)?;
            let (members, collapsed) = self.group_data(g);
            if !collapsed {
                return Err(DesignError::internal(
                    "only a collapsed group can be deleted",
                ));
            }
            if contents {
                let mut doomed: Vec<u64> = members
                    .into_iter()
                    .filter(|m| self.state.entry(*m).is_some())
                    .collect();
                doomed.push(g);
                self.commit("delete", true, vec![Op::DeleteEntries(doomed)])?;
            } else {
                // A configured group hands its suppression column to its members.
                let mut ops = self.ungroup_configuration_ops(g);
                ops.push(Op::Ungroup(g));
                self.commit("ungroup", true, ops)?;
            }
            Ok(true)
        })
    }

    // -------------------------------------------------------------- snapshots

    /// `Snapshots.hasPendingSnapshot`: there are position changes to capture.
    #[must_use]
    pub fn has_pending_snapshot(&self) -> bool {
        self.state.parametric() && self.state.has_pending()
    }

    /// `Snapshots.add`: captures the pending position changes in a snapshot entry at
    /// the marker.
    ///
    /// # Errors
    /// Code 3 without a pending change or in a direct design.
    pub fn add_snapshot(&mut self) -> DesignResult<EntryKey> {
        api(|| {
            self.timeline_check()?;
            if !self.state.has_pending() {
                return Err(DesignError::bad_call(
                    "there are no position changes to capture",
                ));
            }
            let before = self.state.next_index;
            self.commit("snapshot", true, vec![Op::AddSnapshot])?;
            Ok(self.state.entry_key(before))
        })
    }

    /// `Snapshots.revertPendingSnapshot`: discards the pending position changes.
    ///
    /// # Errors
    /// Code 3 without a pending change.
    pub fn revert_pending_snapshot(&mut self) -> DesignResult<bool> {
        api(|| {
            if !self.has_pending_snapshot() {
                return Err(DesignError::bad_call(
                    "there are no position changes to revert",
                ));
            }
            self.commit("revert positions", true, vec![Op::RevertPendingSnapshot])?;
            Ok(true)
        })
    }

    /// `Snapshot.deleteMe`.
    ///
    /// # Errors
    /// Code 3 for a stale object or an entry that is not a snapshot.
    pub fn delete_snapshot(&mut self, key: EntryKey) -> DesignResult<bool> {
        api(|| {
            let i = self.entry_index(key)?;
            if !matches!(
                self.state.entry(i).map(|e| &e.data),
                Some(EntryData::Snapshot { .. })
            ) {
                return Err(DesignError::bad_call("the object is not a snapshot"));
            }
            self.commit("delete snapshot", true, vec![Op::DeleteEntries(vec![i])])?;
            Ok(true)
        })
    }

    // -------------------------------------------------------------- occurrences

    /// The occurrences that exist at the current marker, in creation order.
    #[must_use]
    pub fn occurrences(&self) -> Vec<OccurrenceKey> {
        self.state
            .occurrences
            .keys()
            .filter(|i| self.state.occurrence_live(**i))
            .map(|i| self.state.occurrence_key(*i))
            .collect()
    }

    /// The occurrence's name (`<component>:1`).
    ///
    /// # Errors
    /// Code 3 for a stale or foreign occurrence.
    pub fn occurrence_name(&self, key: OccurrenceKey) -> DesignResult<String> {
        api(|| {
            let i = self.occurrence_index(key)?;
            self.state
                .occurrence_name(i)
                .ok_or_else(|| DesignError::internal("the occurrence has no component"))
        })
    }

    /// The occurrence's placement: a pending move, or the placement the live snapshots
    /// give.
    ///
    /// # Errors
    /// Code 3 for a stale or foreign occurrence.
    pub fn occurrence_transform(&self, key: OccurrenceKey) -> DesignResult<Transform> {
        api(|| {
            let i = self.occurrence_index(key)?;
            let o = &self.state.occurrences[&i];
            Ok(o.pending
                .or_else(|| self.state.computed_transform(i))
                .unwrap_or(o.base))
        })
    }

    /// Moves an occurrence. In a parametric design the move is pending until a snapshot
    /// captures it.
    ///
    /// # Errors
    /// Code 3 for a stale occurrence, one the marker rolls back, or a non-finite
    /// placement.
    pub fn set_occurrence_transform(
        &mut self,
        key: OccurrenceKey,
        transform: Transform,
    ) -> DesignResult<bool> {
        api(|| {
            let i = self.occurrence_index(key)?;
            if transform.iter().any(|v| !v.is_finite()) {
                return Err(DesignError::bad_call("the placement must be finite"));
            }
            if !self.state.occurrence_live(i) {
                return Err(DesignError::bad_call("the occurrence is rolled back"));
            }
            self.commit("move", true, vec![Op::SetOccurrenceTransform(i, transform)])?;
            Ok(true)
        })
    }

    /// `isLightBulbOn` of an occurrence or a sketch.
    ///
    /// # Errors
    /// Code 3 for an entity without a light bulb.
    pub fn is_light_bulb_on(&self, entity: Entity) -> DesignResult<bool> {
        api(|| {
            let target = self.bulb_target(entity)?;
            self.state
                .bulb(target)
                .ok_or_else(|| DesignError::bad_call("the entity has no light bulb"))
        })
    }

    fn bulb_target(&self, entity: Entity) -> DesignResult<BulbTarget> {
        match entity {
            Entity::Occurrence(o) => Ok(BulbTarget::Occurrence(self.occurrence_index(o)?)),
            Entity::TimelineObject(k) | Entity::Feature(k) => {
                let i = self.entry_index(k)?;
                match self.state.entry(i).map(|e| &e.data) {
                    Some(EntryData::Sketch { .. }) => Ok(BulbTarget::Sketch(i)),
                    Some(EntryData::Construction { .. }) => Ok(BulbTarget::Construction(i)),
                    _ => Err(DesignError::bad_call("the entity has no light bulb")),
                }
            }
            Entity::Body(b) => {
                if b.design != self.state.uid
                    || !self
                        .state
                        .member_live(crate::journal::GroupMember::Body(b.source, b.ordinal))
                {
                    return Err(DesignError::bad_call("the body no longer exists"));
                }
                Ok(BulbTarget::Body(b.source, b.ordinal))
            }
            Entity::BrowserGroup(g) => {
                if g.design != self.state.uid || !self.state.group_live(g.index) {
                    return Err(DesignError::bad_call("the group no longer exists"));
                }
                Ok(BulbTarget::Group(g.index))
            }
            Entity::Parameter(_) => Err(DesignError::bad_call("the entity has no light bulb")),
        }
    }

    /// `Design.setLightBulbOn(entities, on)`: all-or-nothing (any entity without a light
    /// bulb or from another design changes nothing), entities already in the state are
    /// skipped, one undo step for the rest.
    ///
    /// # Errors
    /// Code 3 as above.
    pub fn set_light_bulb_on(&mut self, entities: &[Entity], on: bool) -> DesignResult<bool> {
        api(|| {
            let mut items = Vec::new();
            for e in entities {
                let t = self.bulb_target(*e)?;
                if self.state.bulb(t) != Some(on) && !items.iter().any(|(x, _)| *x == t) {
                    items.push((t, on));
                }
            }
            if items.is_empty() {
                return Ok(true);
            }
            self.commit("change visibility", true, vec![Op::SetLightBulbs(items)])?;
            Ok(true)
        })
    }

    /// `Design.setSuppressed(entities, suppressed)`: features, timeline objects (a group
    /// suppresses every entry in it) and occurrences (through the entry that created
    /// them); parametric only; all-or-nothing; unchanged entities are skipped; one
    /// recompute.
    ///
    /// # Errors
    /// Code 3 in a direct design or for an entity that cannot be suppressed.
    pub fn set_suppressed(&mut self, entities: &[Entity], suppressed: bool) -> DesignResult<bool> {
        api(|| {
            if !self.state.parametric() {
                return Err(DesignError::bad_call(
                    "suppression needs a parametric design",
                ));
            }
            let mut targets: Vec<u64> = Vec::new();
            for e in entities {
                let entries = match e {
                    Entity::TimelineObject(k) | Entity::Feature(k) => {
                        let i = self.entry_index(*k)?;
                        match self.state.entry(i).map(|e| &e.data) {
                            Some(EntryData::Group { members, .. }) => members.clone(),
                            _ => vec![i],
                        }
                    }
                    Entity::Occurrence(o) => {
                        let i = self.occurrence_index(*o)?;
                        vec![self.state.occurrences[&i].entry.ok_or_else(|| {
                            DesignError::bad_call("the occurrence has no timeline entry")
                        })?]
                    }
                    Entity::Parameter(_) => {
                        return Err(DesignError::bad_call("a parameter cannot be suppressed"));
                    }
                    Entity::Body(_) | Entity::BrowserGroup(_) => {
                        return Err(DesignError::bad_call("the entity cannot be suppressed"));
                    }
                };
                for t in entries {
                    if self
                        .state
                        .entry(t)
                        .is_some_and(|e| e.suppressed != suppressed)
                        && !targets.contains(&t)
                    {
                        targets.push(t);
                    }
                }
            }
            if targets.is_empty() {
                return Ok(true);
            }
            let label = if suppressed { "suppress" } else { "unsuppress" };
            self.commit(label, true, vec![Op::SetSuppressed(targets, suppressed)])?;
            Ok(true)
        })
    }

    // =================================================================== compute

    /// `Design.computeAll`: recomputes the whole design. True when the compute finished
    /// (it says nothing about the entries' health); false, without an error, when the
    /// dependencies form a cycle.
    ///
    /// # Errors
    /// None: the result is always `Ok`.
    pub fn compute_all(&mut self) -> DesignResult<bool> {
        api(|| {
            let mut events = Vec::new();
            let r = compute_all(&mut self.state, self.computer.as_mut(), &mut events);
            self.events.deliver(&events);
            Ok(r)
        })
    }

    /// The minimum compute: recomputes the nodes still flagged edited and everything
    /// that depends on them. A direct design clears the flags and computes nothing.
    ///
    /// # Errors
    /// A dependency cycle among the entries to compute.
    pub fn compute_minimum(&mut self) -> DesignResult<()> {
        let mut events = Vec::new();
        let result = compute_minimum(&mut self.state, self.computer.as_mut(), &mut events);
        self.events.deliver(&events);
        result
    }

    /// The nodes still flagged for recompute: timeline entries and parameters, entries
    /// first in timeline order, then parameters.
    #[must_use]
    pub fn edited_nodes(&self) -> Vec<EditedNode> {
        let mut entries = Vec::new();
        let mut params = Vec::new();
        for node in &self.state.edited {
            match node {
                Node::Entry(index) => entries.push(EditedNode::Entry(self.state.entry_key(*index))),
                Node::Param(index) => {
                    params.push(EditedNode::Parameter(self.state.param_key(*index)))
                }
            }
        }
        entries.extend(params);
        entries
    }

    /// Whether the dependency sort of the entries is current: the entries sort without
    /// a cycle.
    #[must_use]
    pub fn sort_is_current(&self) -> bool {
        sort_entries(&self.state).is_ok()
    }

    /// The seconds the last compute of the entry took; `None` before its first compute.
    ///
    /// # Errors
    /// A stale or foreign key.
    pub fn entry_compute_time(&self, key: EntryKey) -> DesignResult<Option<f64>> {
        let index = self.entry_index(key)?;
        Ok(self
            .state
            .results
            .get(&index)
            .filter(|r| r.computations > 0)
            .map(|r| r.compute_seconds))
    }

    /// The entries the last compute computed, in compute order.
    #[must_use]
    pub fn last_computed_entries(&self) -> Vec<EntryKey> {
        self.state
            .last_computed
            .iter()
            .filter(|i| self.state.entry(**i).is_some())
            .map(|i| self.state.entry_key(*i))
            .collect()
    }

    /// The predicted serial and parallel compute times in seconds with `cores` workers,
    /// from the last compute times; `None` for a direct design. Nothing is computed.
    #[must_use]
    pub fn compute_time_in_theory(&self, cores: usize) -> Option<(f64, f64)> {
        compute_time_in_theory(&self.state, cores)
    }

    /// Whether nodes that project faces are computed as early as their inputs allow.
    #[must_use]
    pub const fn compute_earliest_for_project_face(&self) -> bool {
        self.state.compute_earliest_for_project_face
    }

    /// Sets whether nodes that project faces are computed as early as their inputs allow.
    pub fn set_compute_earliest_for_project_face(&mut self, on: bool) {
        self.state.compute_earliest_for_project_face = on;
    }

    /// `Design.findEntityByToken`: the entries whose `entityToken` is the token — a
    /// feature's own token, or the token of a sketch, construction or other entry.
    ///
    /// # Errors
    /// Code 3 for a null or empty token.
    pub fn find_entity_by_token(&self, token: Option<&str>) -> DesignResult<Vec<EntryKey>> {
        api(|| {
            let token = token
                .filter(|t| !t.is_empty())
                .ok_or_else(|| DesignError::bad_call("invalid argument entityToken"))?;
            Ok(self
                .state
                .entries
                .iter()
                .filter(|e| match e.data {
                    EntryData::Feature { fid, .. } => self
                        .state
                        .component
                        .feature(fid)
                        .is_some_and(|f| f.entity_token() == token),
                    _ => entry_token_of(e.index) == token,
                })
                .map(|e| self.state.entry_key(e.index))
                .collect())
        })
    }

    /// `entityToken` of any timeline entry: a feature's own token, or for a sketch,
    /// construction or other entry a token naming the entry. `None` for a stale handle.
    #[must_use]
    pub fn entry_token(&self, key: EntryKey) -> Option<String> {
        if let Some(token) = self.entity_token(key) {
            return Some(token);
        }
        self.entry_index(key).ok().map(entry_token_of)
    }

    /// `Component.entityToken`. `None` for a component that no longer exists.
    #[must_use]
    pub fn component_token(&self, component: ComponentKey) -> Option<String> {
        self.component_index(component)
            .ok()
            .map(|index| format!("component-{index}"))
    }

    /// Whether `token` names a live design entity: a timeline entry, a component or a
    /// profile of a placed sketch. B-rep tokens are not the design's to answer.
    #[must_use]
    pub fn is_design_token_live(&self, token: &str) -> bool {
        if !self
            .find_entity_by_token(Some(token))
            .unwrap_or_default()
            .is_empty()
        {
            return true;
        }
        if self
            .all_components()
            .into_iter()
            .any(|c| self.component_token(c).as_deref() == Some(token))
        {
            return true;
        }
        let Some((sketch, index)) = token.rsplit_once("/profile-") else {
            return false;
        };
        let Ok(index) = index.parse::<usize>() else {
            return false;
        };
        self.find_entity_by_token(Some(sketch))
            .unwrap_or_default()
            .into_iter()
            .any(|key| {
                self.sketch_profile_count(key)
                    .is_ok_and(|count| index < count)
                    && self.sketch_profile_token(key, index).as_deref() == Some(token)
            })
    }

    /// `Profile.entityToken` of the sketch's profile at `index`. `None` for a stale
    /// sketch handle.
    #[must_use]
    pub fn sketch_profile_token(&self, sketch: EntryKey, index: usize) -> Option<String> {
        self.entry_token(sketch)
            .map(|token| format!("{token}/profile-{index}"))
    }

    /// The entity token of a feature entry.
    #[must_use]
    pub fn entity_token(&self, key: EntryKey) -> Option<String> {
        let fid = self.feature_id(key)?;
        self.state
            .component
            .feature(fid)
            .map(|f| f.entity_token().to_owned())
    }

    // =================================================================== parameters

    pub(crate) fn params(&self) -> &ParamStore {
        &self.state.params
    }

    /// `Design.userParameters`, in creation order.
    #[must_use]
    pub fn user_parameters(&self) -> Vec<ParamKey> {
        self.params()
            .indices()
            .filter(|i| {
                matches!(
                    self.params().record(*i).map(|r| &r.owner),
                    Some(ParamOwner::User)
                )
            })
            .map(|i| self.state.param_key(i))
            .collect()
    }

    /// The model parameters of the root component, in creation order.
    #[must_use]
    pub fn model_parameters(&self) -> Vec<ParamKey> {
        self.params()
            .indices()
            .filter(|i| {
                matches!(
                    self.params().record(*i).map(|r| &r.owner),
                    Some(ParamOwner::Model { .. })
                )
            })
            .map(|i| self.state.param_key(i))
            .collect()
    }

    /// `Design.allParameters`: user and model parameters, in creation order.
    #[must_use]
    pub fn all_parameters(&self) -> Vec<ParamKey> {
        self.params()
            .indices()
            .map(|i| self.state.param_key(i))
            .collect()
    }

    fn by_name(&self, name: Option<&str>, user: bool) -> DesignResult<Option<ParamKey>> {
        let name = name
            .filter(|n| !n.is_empty())
            .ok_or_else(|| DesignError::bad_call("invalid argument name"))?;
        Ok(self
            .params()
            .index_by_name(name)
            .filter(|i| {
                matches!(
                    self.params().record(*i).map(|r| &r.owner),
                    Some(ParamOwner::User)
                ) == user
            })
            .map(|i| self.state.param_key(i)))
    }

    /// `UserParameters.itemByName`.
    ///
    /// # Errors
    /// Code 3 for a null or empty name.
    pub fn user_parameter_by_name(&self, name: Option<&str>) -> DesignResult<Option<ParamKey>> {
        api(|| self.by_name(name, true))
    }

    /// `ModelParameters.itemByName`.
    ///
    /// # Errors
    /// Code 3 for a null or empty name.
    pub fn model_parameter_by_name(&self, name: Option<&str>) -> DesignResult<Option<ParamKey>> {
        api(|| self.by_name(name, false))
    }

    /// `UserParameters.add(name, value, units, comment)`: a real value is in the internal
    /// unit of the unit's type; a string is standardized as an expression with bare
    /// numbers in `units` (the default length unit when `units` is empty); `""` makes a
    /// unitless parameter and `Text` a text parameter. The name allocation consumes one
    /// parameter number.
    ///
    /// # Errors
    /// Code 3 for a boolean value, an invalid or duplicate name, a bad unit, or an
    /// expression that does not standardize or does not fit the unit.
    pub fn add_user_parameter(
        &mut self,
        name: &str,
        value: &ValueInput,
        units: &str,
        comment: &str,
    ) -> DesignResult<ParamKey> {
        api(|| {
            if !is_valid_parameter_name(name) {
                return Err(DesignError::bad_call("invalid parameter name"));
            }
            if self.params().index_by_name(name).is_some() {
                return Err(DesignError::bad_call("parameter name already used"));
            }
            let source = match value {
                ValueInput::Boolean(_) => {
                    return Err(DesignError::bad_call("a boolean value is not supported"));
                }
                ValueInput::Real(v) => UserParamSource::Value(*v),
                // Empty units: the text is passed on as typed, neither parsed nor evaluated
                // here; the new parameter reads it as a unitless value.
                ValueInput::Expression(text) if units.is_empty() => {
                    UserParamSource::Expression(text.clone())
                }
                // With units, the text is standardized in them (parsed, then evaluated); a
                // failure of either step is an expression error.
                ValueInput::Expression(text) => {
                    let standardized = cw_expr::standardize_expression(
                        text,
                        units,
                        &self.state.units.context(),
                        self.params().table(),
                    )
                    .map_err(|e| {
                        let code = if text.is_empty() {
                            ErrorCode::BadApiCall
                        } else {
                            ErrorCode::Expression
                        };
                        DesignError::new(code, e.to_string())
                    })?;
                    UserParamSource::Expression(standardized)
                }
            };
            // Dry run, so the request's failure is reported without a history rebuild.
            let mut probe = self.params().clone();
            probe
                .add_user(u64::MAX, 0, name, &source, units, comment)
                .map_err(|e| {
                    let code = ErrorCode::from_value(e.add_api_code(units));
                    DesignError::new(code, e.to_string())
                })?;
            let before = self.state.next_index;
            self.commit(
                "add parameter",
                true,
                vec![Op::AddUserParameter {
                    name: name.to_owned(),
                    source,
                    unit: units.to_owned(),
                    comment: comment.to_owned(),
                }],
            )?;
            Ok(self.state.param_key(before))
        })
    }

    /// Commits a single-parameter edit after a dry run that reports the setter's code.
    fn edit_parameter(&mut self, index: u64, edit: ParamEdit, label: &str) -> DesignResult<bool> {
        let mut probe = self.params().clone();
        probe
            .modify(&[(index, edit.clone())])
            .map_err(|e| request_error(&e))?;
        self.state.check_sketch_dimension(index, &probe)?;
        self.commit(label, true, vec![Op::ModifyParameters(vec![(index, edit)])])?;
        Ok(true)
    }

    /// `Parameter.name`.
    ///
    /// # Errors
    /// Code 3 for a stale parameter.
    pub fn parameter_name(&self, key: ParamKey) -> DesignResult<String> {
        api(|| {
            let i = self.param_index(key)?;
            Ok(self
                .params()
                .param(i)
                .map(|p| p.name().to_owned())
                .unwrap_or_default())
        })
    }

    /// `Parameter.name` setter: unique among all parameters of the design; references
    /// follow the rename. An invalid or duplicate name is skipped: the call returns true
    /// without an error and the name stays.
    ///
    /// # Errors
    /// Code 3 for a stale parameter.
    pub fn set_parameter_name(&mut self, key: ParamKey, name: &str) -> DesignResult<bool> {
        api(|| {
            let i = self.param_index(key)?;
            let mut probe = self.params().clone();
            if probe.rename(i, name).is_err() {
                return Ok(true);
            }
            self.commit(
                "rename parameter",
                true,
                vec![Op::RenameParameter(i, name.to_owned())],
            )?;
            Ok(true)
        })
    }

    /// `Parameter.expression`.
    ///
    /// # Errors
    /// Code 3 for a stale parameter.
    pub fn parameter_expression(&self, key: ParamKey) -> DesignResult<String> {
        api(|| {
            let i = self.param_index(key)?;
            Ok(self
                .params()
                .param(i)
                .map(|p| p.expression().to_owned())
                .unwrap_or_default())
        })
    }

    /// `Parameter.expression` setter; dependents recompute. The text is only parsed here: text
    /// that parses but does not evaluate (a division by zero, a value outside a function's
    /// domain) is accepted, and the parameter keeps its last good value until it evaluates.
    ///
    /// # Errors
    /// Code 3 for an expression that does not parse, has the wrong unit, names an unknown
    /// parameter or refers back to the parameter, and for a stale parameter. Nothing changes
    /// on failure.
    pub fn set_parameter_expression(
        &mut self,
        key: ParamKey,
        expression: &str,
    ) -> DesignResult<bool> {
        api(|| {
            let i = self.param_index(key)?;
            self.edit_parameter(
                i,
                ParamEdit::Expression(expression.to_owned()),
                "edit parameter",
            )
        })
    }

    /// `Parameter.value` (internal units).
    ///
    /// # Errors
    /// Code 3 for a text or stale parameter.
    pub fn parameter_value(&self, key: ParamKey) -> DesignResult<f64> {
        api(|| {
            let i = self.param_index(key)?;
            self.params()
                .value(i)
                .ok_or_else(|| DesignError::bad_call("a text parameter has no numeric value"))
        })
    }

    /// `Parameter.value` setter: the expression becomes the value in the parameter's unit.
    ///
    /// # Errors
    /// Code 3 for a text parameter, a non-finite value or a stale parameter.
    pub fn set_parameter_value(&mut self, key: ParamKey, value: f64) -> DesignResult<bool> {
        api(|| {
            let i = self.param_index(key)?;
            if !value.is_finite() {
                return Err(DesignError::bad_call("the value must be finite"));
            }
            self.edit_parameter(i, ParamEdit::Value(value), "edit parameter")
        })
    }

    /// `Parameter.textValue`: the plain text of a text parameter.
    ///
    /// # Errors
    /// Code 3 for a numeric or stale parameter.
    pub fn parameter_text_value(&self, key: ParamKey) -> DesignResult<String> {
        api(|| {
            let i = self.param_index(key)?;
            let id = self
                .params()
                .record(i)
                .map(|r| r.table_id)
                .unwrap_or(u32::MAX);
            self.params()
                .table()
                .text_value(id)
                .map(str::to_owned)
                .map_err(|e| DesignError::bad_call(e.to_string()))
        })
    }

    /// `Parameter.textValue` setter: the expression becomes the quoted literal.
    ///
    /// # Errors
    /// Code 3 for a numeric or stale parameter.
    pub fn set_parameter_text_value(&mut self, key: ParamKey, text: &str) -> DesignResult<bool> {
        api(|| {
            let i = self.param_index(key)?;
            self.edit_parameter(i, ParamEdit::Text(text.to_owned()), "edit parameter")
        })
    }

    /// `Parameter.unit`: empty for a unitless parameter.
    ///
    /// # Errors
    /// Code 3 for a stale parameter.
    pub fn parameter_unit(&self, key: ParamKey) -> DesignResult<String> {
        api(|| {
            let i = self.param_index(key)?;
            Ok(self.params().unit_text(i).unwrap_or_default())
        })
    }

    /// `Parameter.valueType`.
    ///
    /// # Errors
    /// Code 3 for a stale parameter.
    pub fn parameter_value_type(&self, key: ParamKey) -> DesignResult<ParameterValueType> {
        api(|| {
            let i = self.param_index(key)?;
            Ok(if self.params().param(i).is_some_and(is_text) {
                ParameterValueType::Text
            } else {
                ParameterValueType::Numeric
            })
        })
    }

    /// `Parameter.comment`.
    ///
    /// # Errors
    /// Code 3 for a stale parameter.
    pub fn parameter_comment(&self, key: ParamKey) -> DesignResult<String> {
        api(|| {
            let i = self.param_index(key)?;
            Ok(self
                .params()
                .param(i)
                .map(|p| p.comment().to_owned())
                .unwrap_or_default())
        })
    }

    /// `Parameter.comment` setter.
    ///
    /// # Errors
    /// Code 3 for a stale parameter.
    pub fn set_parameter_comment(&mut self, key: ParamKey, comment: &str) -> DesignResult<bool> {
        api(|| {
            let i = self.param_index(key)?;
            self.commit(
                "edit parameter",
                true,
                vec![Op::SetParameterComment(i, comment.to_owned())],
            )?;
            Ok(true)
        })
    }

    /// `Parameter.isFavorite`.
    ///
    /// # Errors
    /// Code 3 for a stale parameter.
    pub fn parameter_is_favorite(&self, key: ParamKey) -> DesignResult<bool> {
        api(|| {
            let i = self.param_index(key)?;
            Ok(self
                .params()
                .param(i)
                .is_some_and(cw_expr::Parameter::is_favorite))
        })
    }

    /// `Parameter.isFavorite` setter.
    ///
    /// # Errors
    /// Code 3 for a stale parameter.
    pub fn set_parameter_favorite(&mut self, key: ParamKey, favorite: bool) -> DesignResult<bool> {
        api(|| {
            let i = self.param_index(key)?;
            self.commit(
                "edit parameter",
                true,
                vec![Op::SetParameterFavorite(i, favorite)],
            )?;
            Ok(true)
        })
    }

    /// Whether a configuration table drives the parameter.
    ///
    /// # Errors
    /// Code 3 for a stale parameter.
    pub fn parameter_is_configured(&self, key: ParamKey) -> DesignResult<bool> {
        api(|| {
            let i = self.param_index(key)?;
            Ok(self
                .params()
                .param(i)
                .is_some_and(cw_expr::Parameter::is_configured))
        })
    }

    /// `ModelParameter.role`: `None` for a user parameter.
    ///
    /// # Errors
    /// Code 3 for a stale parameter.
    pub fn parameter_role(&self, key: ParamKey) -> DesignResult<Option<String>> {
        api(|| {
            let i = self.param_index(key)?;
            Ok(match self.params().record(i).map(|r| &r.owner) {
                Some(ParamOwner::Model { role, .. }) => Some(role.clone()),
                _ => None,
            })
        })
    }

    /// `ModelParameter.createdBy`: the owning entry (`None` for a user parameter or once
    /// the owner was deleted).
    ///
    /// # Errors
    /// Code 3 for a stale parameter.
    pub fn parameter_created_by(&self, key: ParamKey) -> DesignResult<Option<EntryKey>> {
        api(|| {
            let i = self.param_index(key)?;
            Ok(self
                .state
                .param_owner_entry(i)
                .map(|e| self.state.entry_key(e)))
        })
    }

    /// Whether the parameter is a user parameter.
    ///
    /// # Errors
    /// Code 3 for a stale parameter.
    pub fn is_user_parameter(&self, key: ParamKey) -> DesignResult<bool> {
        api(|| {
            let i = self.param_index(key)?;
            Ok(matches!(
                self.params().record(i).map(|r| &r.owner),
                Some(ParamOwner::User)
            ))
        })
    }

    /// `Parameter.dependentParameters`: the parameters that reference this one.
    ///
    /// # Errors
    /// Code 3 for a stale parameter.
    pub fn dependent_parameters(&self, key: ParamKey) -> DesignResult<Vec<ParamKey>> {
        api(|| {
            let i = self.param_index(key)?;
            Ok(self
                .params()
                .dependents(i)
                .into_iter()
                .map(|p| self.state.param_key(p))
                .collect())
        })
    }

    /// `Parameter.dependencyParameters`: the parameters this one references.
    ///
    /// # Errors
    /// Code 3 for a stale parameter.
    pub fn dependency_parameters(&self, key: ParamKey) -> DesignResult<Vec<ParamKey>> {
        api(|| {
            let i = self.param_index(key)?;
            Ok(self
                .params()
                .dependencies(i)
                .into_iter()
                .map(|p| self.state.param_key(p))
                .collect())
        })
    }

    /// `Parameter.isDeletable`: nothing references it, and a model parameter's owner is
    /// gone.
    ///
    /// # Errors
    /// Code 3 for a stale parameter.
    pub fn parameter_is_deletable(&self, key: ParamKey) -> DesignResult<bool> {
        api(|| {
            let i = self.param_index(key)?;
            Ok(self.param_deletable(i))
        })
    }

    fn param_deletable(&self, index: u64) -> bool {
        let owner_gone = match self.params().record(index).map(|r| &r.owner) {
            Some(ParamOwner::Model { entry, .. }) => entry.is_none(),
            Some(ParamOwner::User) => true,
            None => false,
        };
        owner_gone && self.params().is_unreferenced(index)
    }

    /// `UserParameter.deleteMe` / `ModelParameter.deleteMe`. A user parameter that other
    /// parameters reference is not deleted: the call returns false without an error. A
    /// model parameter is deleted only when it is deletable.
    ///
    /// # Errors
    /// Code 3 for a model parameter that is not deletable or a stale parameter.
    pub fn delete_parameter(&mut self, key: ParamKey) -> DesignResult<bool> {
        api(|| {
            let i = self.param_index(key)?;
            let user = matches!(
                self.params().record(i).map(|r| &r.owner),
                Some(ParamOwner::User)
            );
            if !self.param_deletable(i) {
                if user {
                    return Ok(false);
                }
                return Err(DesignError::bad_call("the parameter cannot be deleted"));
            }
            self.commit("delete parameter", true, vec![Op::DeleteParameter(i)])?;
            Ok(true)
        })
    }

    /// `Design.modifyParameters(parameters, values)`: element `i` of `values` applies to
    /// parameter `i`; strings edit the expression, reals set a value in internal units.
    /// All-or-nothing with one recompute. Check order: unequal lengths (3); then per
    /// element a null parameter (3), a parameter of another design or a deleted one (2),
    /// a null value (3). Two empty arrays still run one recompute and one undo step and
    /// return true.
    ///
    /// # Errors
    /// As above. Every expression is checked before anything changes: one that does not
    /// standardize in its parameter's unit is code 6, one that then does not evaluate is code
    /// 3; a failing batch request is code 3.
    pub fn modify_parameters(
        &mut self,
        parameters: &[Option<ParamKey>],
        values: &[Option<ValueInput>],
    ) -> DesignResult<bool> {
        api(|| {
            if parameters.len() != values.len() {
                return Err(DesignError::bad_call(
                    "the parameter and value arrays differ in length",
                ));
            }
            let mut edits = Vec::with_capacity(parameters.len());
            for (p, v) in parameters.iter().zip(values) {
                let p = p.ok_or_else(|| DesignError::bad_call("null parameter"))?;
                if p.design != self.state.uid || self.params().record(p.index).is_none() {
                    return Err(DesignError::internal("the parameter is not in this design"));
                }
                let v = v
                    .as_ref()
                    .ok_or_else(|| DesignError::bad_call("null value"))?;
                let text = self.params().param(p.index).is_some_and(is_text);
                let edit = match v {
                    ValueInput::Expression(e) if !text => {
                        ParamEdit::Expression(self.checked_batch_expression(p.index, e)?)
                    }
                    ValueInput::Expression(e) => ParamEdit::Expression(e.clone()),
                    ValueInput::Real(r) if text => ParamEdit::Text(format!("{r}")),
                    ValueInput::Real(r) => ParamEdit::Value(*r),
                    ValueInput::Boolean(_) => {
                        return Err(DesignError::bad_call("a boolean value is not supported"));
                    }
                };
                edits.push((p.index, edit));
            }
            let mut probe = self.params().clone();
            probe.modify(&edits).map_err(|e| request_error(&e))?;
            self.commit("modify parameters", true, vec![Op::ModifyParameters(edits)])?;
            Ok(true)
        })
    }

    /// The up-front check of one numeric expression edit of a batch, before anything changes:
    /// with a unit text, the text is standardized in that unit (parsed and evaluated; a
    /// failure is an expression error, 6); with an empty unit text it passes unchanged. The
    /// resulting text is then evaluated in the unit (no expected unit when it is empty; a
    /// failure is a bad call, 3). Returns the resulting text.
    fn checked_batch_expression(&self, index: u64, text: &str) -> DesignResult<String> {
        let units = self.params().unit_text(index).unwrap_or_default();
        let context = self.state.units.context();
        let table = self.params().table();
        let expected = if units.is_empty() {
            cw_expr::Expected::Any
        } else {
            cw_expr::expected_from_units(&units, &context)
                .map_err(|e| DesignError::new(ErrorCode::Expression, e.to_string()))?
        };
        let opts = cw_expr::CompileOptions {
            context,
            expected,
            ..cw_expr::CompileOptions::default()
        };
        let standardized = if units.is_empty() {
            text.to_owned()
        } else {
            cw_expr::Expression::compile(text, &opts, table)
                .and_then(|e| e.evaluate_value(table).map(|_| e.standardized()))
                .map_err(|e| DesignError::new(ErrorCode::Expression, e.to_string()))?
        };
        cw_expr::Expression::compile(&standardized, &opts, table)
            .and_then(|e| e.evaluate_value(table))
            .map_err(|e| DesignError::bad_call(e.to_string()))?;
        Ok(standardized)
    }

    /// Commits operations built by another module of the crate (CSV import).
    pub(crate) fn commit_ops(&mut self, label: &str, ops: Vec<Op>) -> DesignResult<()> {
        self.commit(label, true, ops)
    }

    /// The parameter store (crate-internal).
    pub(crate) fn param_store(&self) -> &ParamStore {
        &self.state.params
    }

    /// The state (crate-internal).
    pub(crate) const fn state(&self) -> &State {
        &self.state
    }

    /// The parameter-counter number a parameter's name allocation consumed.
    #[must_use]
    pub fn parameter_number(&self, key: ParamKey) -> Option<u64> {
        if key.design != self.state.uid {
            return None;
        }
        self.state.params.record(key.index).map(|r| r.number)
    }
}

/// A node still flagged for recompute.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum EditedNode {
    /// A timeline entry.
    Entry(EntryKey),
    /// A parameter.
    Parameter(ParamKey),
}

/// The `entityToken` of a non-feature timeline entry: it names the entry.
fn entry_token_of(index: u64) -> String {
    format!("entry-{index}")
}
