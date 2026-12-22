//! The timeline the sheet-metal features sit in, and the roll-back edit gate (§1.4, §1.10).
//!
//! Every sheet-metal collection records its features in a [`Timeline`]. A collection made
//! with `new()` owns a timeline of its own; `with_timeline` makes several collections share
//! one, the way a design's features share the design timeline. A created feature gets a
//! [`TimelineObject`] (`feature.timeline_object()`), whose `roll_to` moves the marker.
//!
//! The edit pattern of §1.10: a member that edits an existing feature first checks that
//! the timeline marker sits **immediately before** the feature. At the end of the timeline
//! (the state right after `add`) or with the marker anywhere else, the edit fails with
//! code 3 and changes nothing; a rolled-back but suppressed feature fails with code 3 too.
//! The states are the workspace's [`RollBackState`].
//!
//! A feature added while the timeline is rolled back goes in at the marker, so it is the
//! node immediately after the marker (the workspace's insertion rule).

use std::cell::RefCell;
use std::rc::Rc;

use cw_features::RollBackState;

use crate::error::SheetMetalError;

/// The guard message of an edit whose feature is not rolled back to (§1.4).
pub(crate) const CANNOT_BE_EDITED_MSG: &str = "The feature cannot be edited";
/// The guard message of an edit whose feature is rolled back to but suppressed.
pub(crate) const SUPPRESSED_MSG: &str = "Feature is suppressed; unsuppress it first";

#[derive(Debug, Default)]
struct TimelineState {
    /// Entry ids in timeline order.
    order: Vec<usize>,
    /// The suppression flag per entry id.
    suppressed: Vec<bool>,
    /// The marker: `Some(m)` sits before the node at position `m`; `None` is the end.
    marker: Option<usize>,
}

impl TimelineState {
    fn position(&self, entry: usize) -> Option<usize> {
        self.order.iter().position(|&id| id == entry)
    }
}

/// A timeline: the ordered feature nodes and the marker. Cloning gives another handle to
/// the same timeline.
#[derive(Clone, Debug, Default)]
pub struct Timeline {
    state: Rc<RefCell<TimelineState>>,
}

impl Timeline {
    /// An empty timeline with the marker at the end.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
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
        self.state.borrow_mut().marker = None;
    }

    /// Whether two handles name the same timeline.
    #[must_use]
    pub fn ptr_eq(&self, other: &Self) -> bool {
        Rc::ptr_eq(&self.state, &other.state)
    }

    /// Adds a node at the marker (at the end when nothing is rolled back) and returns its
    /// timeline object.
    pub(crate) fn insert(&self) -> TimelineObject {
        let mut state = self.state.borrow_mut();
        let entry = state.suppressed.len();
        state.suppressed.push(false);
        match state.marker {
            Some(m) if m < state.order.len() => state.order.insert(m, entry),
            _ => state.order.push(entry),
        }
        TimelineObject {
            timeline: self.clone(),
            entry,
        }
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

    /// `index`: the node's position in the timeline.
    #[must_use]
    pub fn index(&self) -> usize {
        self.timeline
            .state
            .borrow()
            .position(self.entry)
            .expect("a timeline object's node stays in its timeline")
    }

    /// `rollTo(rollBefore)`: moves the marker immediately before the node (`true`) or
    /// immediately after it (`false`; after the last node is the end).
    pub fn roll_to(&self, roll_before: bool) -> bool {
        let position = self.index();
        let mut state = self.timeline.state.borrow_mut();
        let target = if roll_before { position } else { position + 1 };
        state.marker = (target < state.order.len()).then_some(target);
        true
    }

    /// `isSuppressed`.
    #[must_use]
    pub fn is_suppressed(&self) -> bool {
        self.timeline.state.borrow().suppressed[self.entry]
    }

    /// `isSuppressed(value)`.
    pub fn set_suppressed(&self, suppressed: bool) -> bool {
        self.timeline.state.borrow_mut().suppressed[self.entry] = suppressed;
        true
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
                if state.suppressed[self.entry] {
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
    fn a_node_added_while_rolled_back_goes_in_at_the_marker() {
        let timeline = Timeline::new();
        let first = timeline.insert();
        let second = timeline.insert();
        first.roll_to(false);
        let inserted = timeline.insert();
        assert_eq!(inserted.index(), 1);
        assert_eq!(second.index(), 2);
        assert!(inserted.can_be_edited());
        assert_eq!(second.rollback_state(), RollBackState::PastMarker);
        timeline.move_to_end();
        assert!(!inserted.can_be_edited());
        assert_eq!(timeline.count(), 3);
    }
}
