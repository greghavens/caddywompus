//! The timeline bar of a parametric design (core-app-ui.md §10).
//!
//! The bar shows the design's represented timeline items in order and the marker between
//! them. A collapsed group shows as one item; an expanded group shows its members, each
//! naming the group (the bar draws the group's bracket over them). A new group starts
//! collapsed. Every action is the design's own timeline member, so each is one
//! undo step and follows the design's rules (a direct design has no timeline: the bar is
//! empty and actions fail with code 3).

use cw_design::{Design, EntryKey, EntryKind, HealthState};

use crate::error::{AppResult, api};

/// One item of the bar.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Item {
    /// The timeline object.
    pub key: EntryKey,
    /// The item name.
    pub name: String,
    /// What the item is (`None` for an entry the design no longer knows).
    pub kind: Option<EntryKind>,
    /// Whether the item is a group.
    pub is_group: bool,
    /// Whether a group is collapsed.
    pub is_collapsed: bool,
    /// The group holding the item.
    pub parent_group: Option<EntryKey>,
    /// Whether the item is suppressed.
    pub is_suppressed: bool,
    /// Whether the item is after the marker.
    pub is_rolled_back: bool,
    /// The health shown on the item.
    pub health: HealthState,
    /// The error or warning text.
    pub message: String,
}

/// The state of the bar.
#[derive(Clone, Debug, PartialEq, Eq, Default)]
pub struct Bar {
    /// The items in order.
    pub items: Vec<Item>,
    /// How many items are before the marker.
    pub marker: usize,
}

/// Reads the bar of a design; a direct design gives an empty bar.
#[must_use]
pub fn bar(design: &Design) -> Bar {
    let Ok(count) = design.timeline_count() else {
        return Bar::default();
    };
    let items = (0..count)
        .filter_map(|i| design.timeline_item(i).ok().flatten())
        .map(|key| Item {
            key,
            name: design.entry_name(key).unwrap_or_default(),
            kind: design.entry_kind(key),
            is_group: design.is_group(key).unwrap_or(false),
            is_collapsed: design.is_collapsed(key).unwrap_or(false),
            parent_group: design.parent_group(key).ok().flatten(),
            is_suppressed: design.is_suppressed(key).unwrap_or(false),
            is_rolled_back: design.is_rolled_back(key).unwrap_or(false),
            health: design
                .health_state(key)
                .unwrap_or(HealthState::UnknownFeatureHealthState),
            message: design.error_or_warning_message(key).unwrap_or_default(),
        })
        .collect();
    Bar {
        items,
        marker: design.marker_position().unwrap_or(0),
    }
}

/// An action on the bar.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Action {
    /// Drag the marker to a position (0..=count).
    SetMarker(usize),
    /// Move the marker to the beginning.
    ToBeginning,
    /// Step the marker back one item.
    StepBack,
    /// Step the marker forward one item.
    StepForward,
    /// Move the marker to the end.
    ToEnd,
    /// Roll to just before (true) or after (false) an item.
    RollTo(EntryKey, bool),
    /// Drag an item before the item at an index (the count means the end).
    Reorder(EntryKey, usize),
    /// Suppress or unsuppress an item.
    Suppress(EntryKey, bool),
    /// Delete an item.
    Delete(EntryKey),
    /// Group the items from the first index through the second.
    Group(usize, usize),
    /// Ungroup a collapsed group, keeping its members (the bar offers it on collapsed
    /// groups only, the items the design can ungroup).
    Ungroup(EntryKey),
    /// Collapse or expand a group.
    Collapse(EntryKey, bool),
    /// Rename an item.
    Rename(EntryKey, String),
}

fn index(i: usize) -> i64 {
    i64::try_from(i).unwrap_or(i64::MAX)
}

/// Applies an action.
///
/// # Errors
/// The design's failure (code 3 in a direct design, for a stale item or a move the
/// dependencies do not allow).
pub fn apply(design: &mut Design, action: &Action) -> AppResult<bool> {
    api(|| {
        Ok(match action {
            Action::SetMarker(p) => design.set_marker_position(index(*p))?,
            Action::ToBeginning => design.move_to_beginning()?,
            Action::StepBack => design.move_to_previous_step()?,
            Action::StepForward => design.move_to_next_step()?,
            Action::ToEnd => design.move_to_end()?,
            Action::RollTo(k, before) => design.roll_to(*k, *before)?,
            Action::Reorder(k, before) => design.reorder(*k, index(*before))?,
            Action::Suppress(k, on) => design.set_entry_suppressed(*k, *on)?,
            Action::Delete(k) => design.delete_object(*k)?,
            Action::Group(a, b) => {
                design.add_timeline_group(index(*a), index(*b))?;
                true
            }
            Action::Ungroup(k) => design.delete_group(*k, false)?,
            Action::Collapse(k, on) => design.set_collapsed(*k, *on)?,
            Action::Rename(k, name) => design.set_entry_name(*k, name)?,
        })
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn bar_follows_the_design() {
        let mut d = Design::new_parametric();
        let a = d.add_sketch(None).unwrap();
        let b = d.add_sketch(None).unwrap();
        let c = d.add_sketch(None).unwrap();
        let t = bar(&d);
        assert_eq!(t.items.len(), 3);
        assert_eq!(t.marker, 3);
        assert_eq!(t.items[0].kind, Some(EntryKind::Sketch));
        assert!(apply(&mut d, &Action::RollTo(b, true)).unwrap());
        let t = bar(&d);
        assert_eq!(t.marker, 1);
        assert!(t.items[1].is_rolled_back && t.items[2].is_rolled_back);
        assert!(apply(&mut d, &Action::ToEnd).unwrap());
        assert!(apply(&mut d, &Action::StepBack).unwrap());
        assert_eq!(bar(&d).marker, 2);
        assert!(apply(&mut d, &Action::ToEnd).unwrap());
        assert!(apply(&mut d, &Action::Suppress(a, true)).unwrap());
        assert!(bar(&d).items[0].is_suppressed);
        assert!(apply(&mut d, &Action::Rename(c, "Last".to_owned())).unwrap());
        assert_eq!(bar(&d).items[2].name, "Last");
        assert!(apply(&mut d, &Action::Group(0, 1)).unwrap());
        let t = bar(&d);
        assert_eq!(t.items.len(), 2);
        assert!(t.items[0].is_group && t.items[0].is_collapsed);
        let g = t.items[0].key;
        assert!(apply(&mut d, &Action::Collapse(g, false)).unwrap());
        let t = bar(&d);
        assert_eq!(t.items.len(), 3);
        assert_eq!(t.items[0].parent_group, Some(g));
        assert_eq!(t.items[2].parent_group, None);
        assert!(apply(&mut d, &Action::Ungroup(g)).is_err());
        assert!(apply(&mut d, &Action::Collapse(g, true)).unwrap());
        assert!(apply(&mut d, &Action::Ungroup(g)).unwrap());
        assert_eq!(bar(&d).items.len(), 3);
        assert!(apply(&mut d, &Action::Delete(c)).unwrap());
        assert_eq!(bar(&d).items.len(), 2);
    }

    #[test]
    fn direct_design_has_no_bar() {
        let mut d = Design::new_direct();
        assert_eq!(bar(&d), Bar::default());
        assert!(apply(&mut d, &Action::ToEnd).is_err());
        assert_eq!(crate::error::last_error().0, 3);
    }
}
