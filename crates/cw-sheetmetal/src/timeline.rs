//! The timeline the sheet-metal features sit in, the bodies it computes, and the roll-back
//! edit gate (§1.4, §1.10).
//!
//! Every sheet-metal collection records its features in a [`Timeline`]. A collection made
//! with `new()` owns a timeline of its own; `with_timeline` makes several collections share
//! one, the way the features of one design share its history. A created feature gets a
//! [`TimelineObject`] (`feature.timeline_object()`), whose `roll_to` moves the marker.
//!
//! **Bodies.** Each feature node carries the geometric step that feature applies. The
//! timeline's bodies are the result of running, in order, the steps of every node before
//! the marker that is not suppressed; they are recomputed whenever the marker moves, a
//! node is suppressed or unsuppressed, or a feature is added. A step that fails leaves the
//! bodies as they were before it and marks its feature unhealthy; later steps still run.
//! Bodies are numbered in the order the steps create them, and every body's faces, edges
//! and vertices are numbered in a fixed generation order, so a replay of unchanged
//! features reproduces the same references.
//!
//! **Adding.** A feature is added at the marker and the marker moves past it, so the new
//! feature is computed at once. When its step fails the feature is not kept: the node is
//! removed, the bodies are recomputed, and `add` fails with the step's error.
//!
//! **Editing.** A member that edits an existing feature first checks that the marker
//! sits immediately before the feature. At the end of the timeline (the state right after
//! `add`) or with the marker anywhere else, the edit fails with code 3 and changes nothing;
//! a rolled-back but suppressed feature fails with code 3 too.

use std::cell::RefCell;
use std::fmt;
use std::rc::Rc;
use std::sync::atomic::{AtomicU64, Ordering};

use cw_features::RollBackState;

use crate::body::{BodyKey, EdgeRef, FaceRef, SheetBody, VertexRef};
use crate::error::SheetMetalError;
use crate::parameters::{Owner, ParameterStore, Scope, SheetMetalParameter};

/// The guard message of an edit whose feature is not rolled back to (§1.4).
pub(crate) const CANNOT_BE_EDITED_MSG: &str =
    "roll the timeline back to just before this feature to edit it";
/// The guard message of an edit whose feature is rolled back to but suppressed.
pub(crate) const SUPPRESSED_MSG: &str = "a suppressed feature cannot be edited";

static NEXT_DESIGN: AtomicU64 = AtomicU64::new(1);

/// The bodies a replay builds, and the numbering of new bodies.
#[derive(Debug, Default)]
pub struct BodySet {
    design: u64,
    next_index: u32,
    bodies: Vec<SheetBody>,
}

impl BodySet {
    /// The key the next new body gets.
    pub(crate) fn new_key(&mut self) -> BodyKey {
        let key = BodyKey {
            design: self.design,
            index: self.next_index,
        };
        self.next_index += 1;
        key
    }

    /// Publishes a new body (generating its solid).
    pub(crate) fn insert(&mut self, mut body: SheetBody) -> Result<BodyKey, SheetMetalError> {
        body.build().map_err(|e| SheetMetalError::Compute(e.0))?;
        let key = body.key();
        self.bodies.push(body);
        Ok(key)
    }

    /// The body with `key`.
    pub(crate) fn get(&self, key: BodyKey) -> Option<&SheetBody> {
        self.bodies.iter().find(|b| b.key() == key)
    }

    /// A copy of the body with `key`, for a step to edit and put back with
    /// [`replace`](Self::replace).
    pub(crate) fn take_copy(&self, key: BodyKey) -> Option<SheetBody> {
        self.get(key).cloned()
    }

    /// Replaces the body with the same key (regenerating its solid).
    pub(crate) fn replace(&mut self, mut body: SheetBody) -> Result<(), SheetMetalError> {
        body.invalidate();
        body.build().map_err(|e| SheetMetalError::Compute(e.0))?;
        let key = body.key();
        let slot = self
            .bodies
            .iter_mut()
            .find(|b| b.key() == key)
            .ok_or(SheetMetalError::Compute("the body is gone"))?;
        *slot = body;
        Ok(())
    }

    /// Removes the body with `key`.
    pub(crate) fn remove(&mut self, key: BodyKey) {
        self.bodies.retain(|b| b.key() != key);
    }

    /// The body that owns `face`.
    pub(crate) fn body_of_face(&self, face: FaceRef) -> Option<&SheetBody> {
        self.get(face.body).filter(|b| b.face_kind(face).is_some())
    }

    /// The body that owns `edge`.
    pub(crate) fn body_of_edge(&self, edge: EdgeRef) -> Option<&SheetBody> {
        self.get(edge.body).filter(|b| b.edge_kind(edge).is_some())
    }

    /// The body that owns `vertex`.
    pub(crate) fn body_of_vertex(&self, vertex: VertexRef) -> Option<&SheetBody> {
        self.get(vertex.body)
            .filter(|b| b.vertex_point(vertex).is_some())
    }

    /// The bodies, in creation order.
    pub(crate) fn all(&self) -> &[SheetBody] {
        &self.bodies
    }
}

/// The geometric step of a feature node.
pub(crate) trait ComputeStep {
    /// Applies the feature to `bodies`, evaluating its values against the design's
    /// `parameters`; on failure `bodies` may be partly edited (the timeline restores them).
    fn compute(
        &self,
        bodies: &mut BodySet,
        parameters: &ParameterStore,
    ) -> Result<(), SheetMetalError>;
}

struct Node {
    suppressed: bool,
    step: Option<Rc<dyn ComputeStep>>,
    /// The error of the node's last compute; `None` when it computed (or has no step).
    failure: Option<SheetMetalError>,
    deleted: bool,
}

impl fmt::Debug for Node {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Node")
            .field("suppressed", &self.suppressed)
            .field("has_step", &self.step.is_some())
            .field("failure", &self.failure)
            .field("deleted", &self.deleted)
            .finish()
    }
}

#[derive(Debug)]
struct TimelineState {
    /// Entry ids in timeline order.
    order: Vec<usize>,
    /// The nodes, by entry id.
    nodes: Vec<Node>,
    /// The marker: `Some(m)` sits before the node at position `m`; `None` is the end.
    marker: Option<usize>,
    /// The bodies at the marker.
    bodies: BodySet,
    /// The last number each naming class gave out.
    name_numbers: [u32; NameClass::COUNT],
    /// The design's model parameters.
    parameters: ParameterStore,
}

/// The classes of feature whose default names count together: a design numbers each
/// class on its own. Base, contour, edge and lofted flanges and hems are one class.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum NameClass {
    Flange,
    Rip,
    Corner,
    Join,
    Fold,
    Unfold,
    Refold,
    FlatPattern,
    CosmeticBend,
    Fillet,
    Chamfer,
}

impl NameClass {
    const COUNT: usize = 11;
}

impl Default for TimelineState {
    fn default() -> Self {
        Self {
            order: Vec::new(),
            nodes: Vec::new(),
            marker: None,
            bodies: BodySet {
                design: NEXT_DESIGN.fetch_add(1, Ordering::Relaxed),
                ..BodySet::default()
            },
            name_numbers: [0; NameClass::COUNT],
            parameters: ParameterStore::default(),
        }
    }
}

impl TimelineState {
    fn position(&self, entry: usize) -> Option<usize> {
        self.order.iter().position(|&id| id == entry)
    }

    /// Replays every unsuppressed node before the marker.
    fn recompute(&mut self) {
        let end = self
            .marker
            .unwrap_or(self.order.len())
            .min(self.order.len());
        let mut bodies = BodySet {
            design: self.bodies.design,
            next_index: 0,
            bodies: Vec::new(),
        };
        for position in 0..end {
            let entry = self.order[position];
            let node = &self.nodes[entry];
            if node.suppressed {
                continue;
            }
            let Some(step) = node.step.clone() else {
                continue;
            };
            let before_bodies = bodies.bodies.clone();
            let before_next = bodies.next_index;
            let failure = step.compute(&mut bodies, &self.parameters).err();
            if failure.is_some() {
                bodies.bodies = before_bodies;
                bodies.next_index = before_next;
            }
            self.nodes[entry].failure = failure;
        }
        self.bodies = bodies;
    }
}

/// A timeline: the ordered feature nodes, the marker and the bodies at the marker.
/// Cloning gives another handle to the same timeline.
#[derive(Clone, Debug, Default)]
pub struct Timeline {
    state: Rc<RefCell<TimelineState>>,
}

// The design history handles sheet splits. A detached panel keeps its bend
// graph and placement, but references on it belong to an independent timeline.
struct SheetSeed(SheetBody);

impl ComputeStep for SheetSeed {
    fn compute(&self, bodies: &mut BodySet, _: &ParameterStore) -> Result<(), SheetMetalError> {
        let key = bodies.new_key();
        bodies.insert(self.0.clone().into_timeline(key))?;
        Ok(())
    }
}

impl Timeline {
    /// An empty timeline with the marker at the end.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// Begin a new part history from a separated sheet, retaining its material,
    /// bend graph and model-space placement. All entity references are local to
    /// the new history.
    ///
    /// # Errors
    /// Rebuilding the detached part failed.
    pub fn from_sheet(body: SheetBody) -> Result<Self, SheetMetalError> {
        let history = Self::new();
        history.add_sheet(body)?;
        Ok(history)
    }

    /// Import one more independent bent sheet into this timeline. An
    /// imported body receives its own key before any references are issued.
    ///
    /// # Errors
    /// Rebuilding the incoming part failed.
    pub fn add_sheet(&self, body: SheetBody) -> Result<TimelineObject, SheetMetalError> {
        self.add_step(Rc::new(SheetSeed(body)))
    }

    /// The number of nodes.
    #[must_use]
    pub fn count(&self) -> usize {
        self.state.borrow().order.len()
    }

    /// The marker position: `Some(m)` when it sits before the node at position `m`,
    /// `None` at the end.
    #[must_use]
    pub fn marker_position(&self) -> Option<usize> {
        self.state.borrow().marker
    }

    /// Moves the marker to the end of the timeline (nothing rolled back).
    pub fn move_to_end(&self) {
        let mut state = self.state.borrow_mut();
        state.marker = None;
        state.recompute();
    }

    /// Whether two handles name the same timeline.
    #[must_use]
    pub fn ptr_eq(&self, other: &Self) -> bool {
        Rc::ptr_eq(&self.state, &other.state)
    }

    /// The bodies at the marker, in creation order.
    #[must_use]
    pub fn bodies(&self) -> Vec<SheetBody> {
        self.state.borrow().bodies.all().to_vec()
    }

    /// The body with `key` at the marker.
    #[must_use]
    pub fn body(&self, key: BodyKey) -> Option<SheetBody> {
        self.state.borrow().bodies.get(key).cloned()
    }

    /// Runs `read` on the bodies at the marker.
    pub(crate) fn with_bodies<R>(&self, read: impl FnOnce(&BodySet) -> R) -> R {
        read(&self.state.borrow().bodies)
    }

    /// Gives out the next number of `class` for a default name: one more than the last
    /// one, starting at 1. A feature takes its number only once its add has succeeded, so
    /// a failed add leaves the number to the next one.
    pub(crate) fn take_name_number(&self, class: NameClass) -> u32 {
        let mut state = self.state.borrow_mut();
        state.name_numbers[class as usize] += 1;
        state.name_numbers[class as usize]
    }

    /// Notes that the design uses the rule `key` with thickness `expression` (`value` in
    /// cm): the rule's hidden `Thickness` parameter takes a number the first time, and
    /// `Thickness` in an expression evaluates to `value` from now on.
    pub(crate) fn use_rule(&self, key: usize, expression: &str, value: f64) {
        let mut state = self.state.borrow_mut();
        state.parameters.rule_parameter(key, expression);
        state.parameters.set_thickness(value);
    }

    /// The scope a value is evaluated in: the design's parameters, and `Thickness` set to
    /// `thickness` (cm) — or, when `None`, to the thickness of the rule the design last used.
    pub(crate) fn scope(&self, thickness: Option<f64>) -> Scope {
        self.state.borrow().parameters.scope(thickness)
    }

    /// Runs `edit` on the design's parameters.
    pub(crate) fn with_parameters<R>(&self, edit: impl FnOnce(&mut ParameterStore) -> R) -> R {
        edit(&mut self.state.borrow_mut().parameters)
    }

    /// `Design.allParameters` for the sheet-metal features: the listed parameters of every
    /// feature, in timeline order, each feature's in its own listing order.
    #[must_use]
    pub fn all_parameters(&self) -> Vec<SheetMetalParameter> {
        let state = self.state.borrow();
        state
            .order
            .iter()
            .flat_map(|&entry| state.parameters.listed(entry))
            .map(|number| SheetMetalParameter::new(self.clone(), number))
            .collect()
    }

    /// The feature parameter named `name` (exact case), listed or not; `None` when no
    /// live parameter has that name.
    #[must_use]
    pub fn parameter_by_name(&self, name: &str) -> Option<SheetMetalParameter> {
        let number = crate::parameters::parameter_number(name)?;
        let state = self.state.borrow();
        let entry = state.parameters.get(number)?;
        matches!(entry.owner, Owner::Node(_))
            .then(|| SheetMetalParameter::new(self.clone(), number))
    }

    /// Adds a node with no geometric step at the marker; the marker moves past it (the
    /// timeline tests use it to arrange nodes).
    #[cfg(test)]
    pub(crate) fn insert(&self) -> TimelineObject {
        self.insert_node(None)
    }

    fn insert_node(&self, step: Option<Rc<dyn ComputeStep>>) -> TimelineObject {
        let mut state = self.state.borrow_mut();
        let entry = state.nodes.len();
        state.nodes.push(Node {
            suppressed: false,
            step,
            failure: None,
            deleted: false,
        });
        match state.marker {
            Some(m) if m < state.order.len() => {
                state.order.insert(m, entry);
                state.marker = Some(m + 1);
            }
            _ => state.order.push(entry),
        }
        TimelineObject {
            timeline: self.clone(),
            entry,
        }
    }

    /// Adds a feature node whose geometry is `step` at the marker and computes it. When
    /// the step fails the node is taken out again and its error returned.
    pub(crate) fn add_step(
        &self,
        step: Rc<dyn ComputeStep>,
    ) -> Result<TimelineObject, SheetMetalError> {
        let object = self.insert_node(Some(step));
        let mut state = self.state.borrow_mut();
        state.recompute();
        if let Some(error) = state.nodes[object.entry].failure.clone() {
            let position = state
                .position(object.entry)
                .expect("the node was just inserted");
            state.order.remove(position);
            state.nodes[object.entry].deleted = true;
            if let Some(m) = state.marker {
                state.marker = Some(m - 1);
            }
            state.recompute();
            return Err(error);
        }
        Ok(object)
    }

    /// Recomputes the bodies (after an edit of a feature before the marker).
    pub(crate) fn recompute(&self) {
        self.state.borrow_mut().recompute();
    }
}

/// A feature's node in its timeline (`timelineObject`).
#[derive(Clone, Debug)]
pub struct TimelineObject {
    timeline: Timeline,
    entry: usize,
}

impl PartialEq for TimelineObject {
    fn eq(&self, other: &Self) -> bool {
        self.timeline.ptr_eq(&other.timeline) && self.entry == other.entry
    }
}

impl TimelineObject {
    /// The timeline the node sits in.
    #[must_use]
    pub fn timeline(&self) -> Timeline {
        self.timeline.clone()
    }

    /// `index`: the node's position in the timeline, `None` once it was deleted.
    #[must_use]
    pub fn index(&self) -> usize {
        self.timeline
            .state
            .borrow()
            .position(self.entry)
            .unwrap_or(usize::MAX)
    }

    /// Whether the node is still in its timeline.
    #[must_use]
    pub fn is_valid(&self) -> bool {
        !self.timeline.state.borrow().nodes[self.entry].deleted
    }

    /// `rollTo(rollBefore)`: moves the marker immediately before the node (`true`) or
    /// immediately after it (`false`; after the last node is the end), and recomputes.
    pub fn roll_to(&self, roll_before: bool) -> bool {
        let mut state = self.timeline.state.borrow_mut();
        let Some(position) = state.position(self.entry) else {
            return false;
        };
        let target = if roll_before { position } else { position + 1 };
        state.marker = (target < state.order.len()).then_some(target);
        state.recompute();
        true
    }

    /// `isSuppressed`.
    #[must_use]
    pub fn is_suppressed(&self) -> bool {
        self.timeline.state.borrow().nodes[self.entry].suppressed
    }

    /// `isSuppressed(value)`: suppresses or unsuppresses the node and recomputes.
    pub fn set_suppressed(&self, suppressed: bool) -> bool {
        let mut state = self.timeline.state.borrow_mut();
        if state.nodes[self.entry].deleted {
            return false;
        }
        state.nodes[self.entry].suppressed = suppressed;
        state.recompute();
        true
    }

    /// Removes the node from its timeline, deletes its parameters and recomputes.
    pub fn delete_me(&self) -> bool {
        let mut state = self.timeline.state.borrow_mut();
        let Some(position) = state.position(self.entry) else {
            return false;
        };
        state.order.remove(position);
        state.nodes[self.entry].deleted = true;
        state.parameters.remove_owned_by(Owner::Node(self.entry));
        if let Some(m) = state.marker
            && m > position
        {
            state.marker = Some(m - 1);
        }
        if state.marker.is_some_and(|m| m >= state.order.len()) {
            state.marker = None;
        }
        state.recompute();
        true
    }

    /// The error the feature's last compute reported; `None` when it is healthy (or was
    /// not computed because it is past the marker or suppressed).
    #[must_use]
    pub fn compute_error(&self) -> Option<SheetMetalError> {
        self.timeline.state.borrow().nodes[self.entry]
            .failure
            .clone()
    }

    /// The node's id within its timeline (the owner of its parameters).
    pub(crate) const fn entry(&self) -> usize {
        self.entry
    }

    /// The roll-back state of the node (the edit gate's input).
    #[must_use]
    pub fn rollback_state(&self) -> RollBackState {
        let state = self.timeline.state.borrow();
        let Some(position) = state.position(self.entry) else {
            return RollBackState::Missing;
        };
        match state.marker {
            Some(m) if m == position => {
                if state.nodes[self.entry].suppressed {
                    RollBackState::RolledBackSuppressed
                } else {
                    RollBackState::RolledBack
                }
            }
            Some(m) if m < position => RollBackState::PastMarker,
            _ => RollBackState::NotRolledBack,
        }
    }

    /// Whether an edit may run: the marker sits immediately before the node and the
    /// feature is not suppressed.
    #[must_use]
    pub fn can_be_edited(&self) -> bool {
        self.rollback_state() == RollBackState::RolledBack
    }

    /// The edit gate (§1.4, §1.10): `Ok` when the feature is rolled back to and not
    /// suppressed; otherwise code 3 with `not_rolled_back` (the member's own guard
    /// message) or the suppressed message, before anything changes.
    pub(crate) fn edit_gate(&self, not_rolled_back: &'static str) -> Result<(), SheetMetalError> {
        match self.rollback_state() {
            RollBackState::RolledBack => Ok(()),
            RollBackState::RolledBackSuppressed => Err(SheetMetalError::BadApi(SUPPRESSED_MSG)),
            RollBackState::Missing => Err(SheetMetalError::Deleted),
            RollBackState::PastMarker | RollBackState::NotRolledBack | RollBackState::Direct => {
                Err(SheetMetalError::BadApi(not_rolled_back))
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use cw_features::FeatureErrorCode;

    #[test]
    fn a_detached_sheet_preserves_bend_geometry_and_gets_new_selection_handles() {
        let original = crate::testing::flanged_plate();
        let body = original.bodies().pop().unwrap();
        let prior = body.key();
        let timeline = Timeline::from_sheet(body.clone()).unwrap();
        let detached = timeline.bodies().pop().unwrap();
        assert_ne!(detached.key(), prior);
        assert_eq!(detached.bounding_box(), body.bounding_box());
        assert_eq!(detached.flat_area(), body.flat_area());
        assert!(timeline.body(prior).is_none());
        assert!(detached.edge_ends(body.edges()[0]).is_none());
        assert_eq!(
            body.edge_ends(body.edges()[0]),
            detached.edge_ends(detached.edges()[0])
        );
        assert_eq!(body.flat_area(), original.bodies()[0].flat_area());
    }

    #[test]
    fn the_gate_needs_the_marker_immediately_before_the_feature() {
        let timeline = Timeline::new();
        let first = timeline.insert();
        let second = timeline.insert();
        // At the end nothing can be edited.
        assert_eq!(first.rollback_state(), RollBackState::NotRolledBack);
        let err = first.edit_gate(CANNOT_BE_EDITED_MSG).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(err.message(), CANNOT_BE_EDITED_MSG);
        // Rolled to the first: the first passes, the second is behind the marker.
        assert!(first.roll_to(true));
        assert!(first.edit_gate(CANNOT_BE_EDITED_MSG).is_ok());
        assert_eq!(second.rollback_state(), RollBackState::PastMarker);
        assert!(second.edit_gate(CANNOT_BE_EDITED_MSG).is_err());
        // Rolled after the first is immediately before the second.
        assert!(first.roll_to(false));
        assert!(second.can_be_edited());
        assert!(!first.can_be_edited());
        // After the last node is the end.
        assert!(second.roll_to(false));
        assert_eq!(timeline.marker_position(), None);
        // A suppressed feature fails even when rolled back to.
        assert!(second.roll_to(true));
        assert!(second.set_suppressed(true));
        assert_eq!(
            second
                .edit_gate(CANNOT_BE_EDITED_MSG)
                .unwrap_err()
                .message(),
            SUPPRESSED_MSG
        );
    }

    #[test]
    fn a_node_added_while_rolled_back_goes_in_at_the_marker_and_the_marker_passes_it() {
        let timeline = Timeline::new();
        let first = timeline.insert();
        let second = timeline.insert();
        first.roll_to(false);
        let inserted = timeline.insert();
        assert_eq!(inserted.index(), 1);
        assert_eq!(second.index(), 2);
        assert_eq!(timeline.marker_position(), Some(2));
        assert!(second.can_be_edited());
        assert!(!inserted.can_be_edited());
        inserted.roll_to(true);
        assert!(inserted.can_be_edited());
        timeline.move_to_end();
        assert!(!inserted.can_be_edited());
        assert_eq!(timeline.count(), 3);
    }

    struct Fails;
    impl ComputeStep for Fails {
        fn compute(&self, _: &mut BodySet, _: &ParameterStore) -> Result<(), SheetMetalError> {
            Err(SheetMetalError::Compute("always fails"))
        }
    }

    #[test]
    fn a_failing_step_is_not_kept() {
        let timeline = Timeline::new();
        timeline.insert();
        let err = timeline.add_step(Rc::new(Fails)).unwrap_err();
        assert_eq!(err, SheetMetalError::Compute("always fails"));
        assert_eq!(timeline.count(), 1);
    }

    #[test]
    fn deleting_a_node_takes_it_out_of_the_order() {
        let timeline = Timeline::new();
        let first = timeline.insert();
        let second = timeline.insert();
        assert!(first.delete_me());
        assert!(!first.is_valid());
        assert_eq!(second.index(), 0);
        assert!(!first.delete_me());
    }
}
