//! Timeline behaviour (design-structure.md §5): the represented items, the marker,
//! groups, reorder, deletion, snapshots and the edit gate.

mod common;

use common::{feature, item_names};
use cw_design::types::{IDENTITY, translation};
use cw_design::{Design, EntryKey, EntryKind, OccurrenceKey, last_error};
use cw_features::FeatureClass;

/// Four independent occurrences and a group over items 1 and 2 (the group fixture).
fn four_with_group() -> (Design, Vec<OccurrenceKey>, EntryKey) {
    let mut d = Design::new_parametric();
    let occ: Vec<OccurrenceKey> = (0..4)
        .map(|_| d.add_occurrence(None, IDENTITY).unwrap())
        .collect();
    let g = d.add_timeline_group(1, 2).unwrap();
    (d, occ, g)
}

fn creation_entry(d: &Design, i: usize) -> EntryKey {
    d.entries()
        .into_iter()
        .filter(|k| d.entry_kind(*k) == Some(EntryKind::Occurrence))
        .nth(i)
        .unwrap()
}

#[test]
fn a_new_group_is_collapsed_and_is_one_item() {
    let (d, _, g) = four_with_group();
    assert!(d.is_collapsed(g).unwrap());
    assert_eq!(d.timeline_count().unwrap(), 3);
    assert_eq!(item_names(&d), ["Component1:1", "Group1", "Component4:1"]);
    assert_eq!(d.entry_item_index(g).unwrap(), 1);
    assert_eq!(d.group_count(g).unwrap(), 2);
    let child = creation_entry(&d, 1);
    assert_eq!(d.entry_item_index(child).unwrap(), -1);
    assert_eq!(d.parent_group(child).unwrap(), Some(g));
    assert_eq!(d.group_item(g, 0).unwrap(), Some(child));
    assert_eq!(d.timeline_groups_count().unwrap(), 1);
    assert_eq!(d.timeline_groups_by_name(Some("Group1")).unwrap(), vec![g]);
    assert!(d.timeline_groups_by_name(Some("")).unwrap().is_empty());
    assert_eq!(
        d.timeline_groups_by_name(None).unwrap_err().code().value(),
        3
    );
}

#[test]
fn group_children_roll_as_a_unit_only_while_collapsed() {
    let (mut d, _, g) = four_with_group();
    let (c1, c2) = (creation_entry(&d, 1), creation_entry(&d, 2));
    let live = |d: &Design| {
        (
            !d.is_rolled_back(c1).unwrap(),
            !d.is_rolled_back(c2).unwrap(),
        )
    };
    // Collapsed: three items.
    for (pos, expected) in [
        (0, (false, false)),
        (1, (false, false)),
        (2, (true, true)),
        (3, (true, true)),
    ] {
        d.set_marker_position(pos).unwrap();
        assert_eq!(d.marker_position().unwrap(), pos as usize);
        assert_eq!(live(&d), expected, "collapsed, marker {pos}");
    }
    // Expanded: four items, the children separate.
    d.set_collapsed(g, false).unwrap();
    assert_eq!(d.timeline_count().unwrap(), 4);
    assert_eq!(d.entry_item_index(g).unwrap(), -1);
    for (pos, expected) in [
        (0, (false, false)),
        (1, (false, false)),
        (2, (true, false)),
        (3, (true, true)),
        (4, (true, true)),
    ] {
        d.set_marker_position(pos).unwrap();
        assert_eq!(live(&d), expected, "expanded, marker {pos}");
    }
}

#[test]
fn marker_setter_checks() {
    let (mut d, _, _) = four_with_group();
    assert_eq!(d.set_marker_position(-1).unwrap_err().code().value(), 3);
    assert_eq!(d.set_marker_position(4).unwrap_err().code().value(), 3);
    let undo = d.undo_labels().len();
    assert!(d.set_marker_position(3).unwrap());
    assert_eq!(
        d.undo_labels().len(),
        undo,
        "the current position is a no-op"
    );
    assert!(d.move_to_previous_step().unwrap());
    assert_eq!(d.marker_position().unwrap(), 2);
    assert!(d.move_to_beginning().unwrap());
    // Stepping past the beginning is true, with no change, no error and no undo step.
    let undo = d.undo_labels().len();
    assert!(d.move_to_previous_step().unwrap());
    assert_eq!(cw_design::last_error().0, 0);
    assert_eq!(d.marker_position().unwrap(), 0);
    assert_eq!(d.undo_labels().len(), undo);
    assert!(d.move_to_next_step().unwrap());
    assert_eq!(d.marker_position().unwrap(), 1);
    // Play rolls to the beginning first, then one undo step per item.
    let undo = d.undo_labels().len();
    assert!(d.play().unwrap());
    assert_eq!(d.marker_position().unwrap(), 3);
    assert_eq!(d.undo_labels().len(), undo + 4);
    assert!(
        d.undo_labels()[undo..]
            .iter()
            .all(|l| l == cw_design::ROLL_LABEL)
    );
    // Stepping past the end is true, with no change and no undo step.
    let undo = d.undo_labels().len();
    assert!(d.move_to_next_step().unwrap());
    assert_eq!(cw_design::last_error().0, 0);
    assert_eq!(d.marker_position().unwrap(), 3);
    assert_eq!(d.undo_labels().len(), undo);
}

#[test]
fn can_reorder_without_dependencies_accepts_every_index() {
    let (d, _, g) = four_with_group();
    let first = creation_entry(&d, 0);
    for k in -1..=3 {
        assert!(d.can_reorder(first, k).unwrap(), "before {k}");
        assert!(d.can_reorder(g, k).unwrap(), "group before {k}");
    }
    assert!(!d.can_reorder(first, 4).unwrap());
    assert!(!d.can_reorder(first, -2).unwrap());
}

#[test]
fn grouping_rules() {
    let (mut d, _, g) = four_with_group();
    // The whole collapsed range includes a group item: code 2.
    assert_eq!(d.add_timeline_group(0, 2).unwrap_err().code().value(), 2);
    assert_eq!(last_error().0, 2);
    assert_eq!(d.add_timeline_group(-1, 1).unwrap_err().code().value(), 3);
    assert_eq!(d.add_timeline_group(2, 1).unwrap_err().code().value(), 3);
    assert_eq!(d.add_timeline_group(2, 7).unwrap_err().code().value(), 2);
    assert_eq!(d.add_timeline_group(2, 2).unwrap_err().code().value(), 3);
    // Expanded, the same range succeeds; members already grouped keep their group.
    d.set_collapsed(g, false).unwrap();
    let g2 = d.add_timeline_group(0, 3).unwrap();
    assert_eq!(d.timeline_groups_count().unwrap(), 2);
    assert_eq!(d.timeline_count().unwrap(), 3);
    assert_eq!(d.entry_name(g2).unwrap(), "Group2");
    assert_eq!(d.group_count(g2).unwrap(), 4);
    // Rolled-back items cannot be grouped.
    d.move_to_beginning().unwrap();
    assert_eq!(d.add_timeline_group(1, 2).unwrap_err().code().value(), 3);
}

#[test]
fn collapse_setter_and_group_deletion() {
    let (mut d, _, g) = four_with_group();
    let n = d.undo_labels().len();
    assert!(d.set_collapsed(g, true).unwrap());
    assert_eq!(
        d.undo_labels().len(),
        n,
        "no transaction for the current state"
    );
    d.set_collapsed(g, false).unwrap();
    assert_eq!(d.delete_group(g, false).unwrap_err().code().value(), 2);
    d.set_collapsed(g, true).unwrap();
    // Ungroup: the contents stay.
    assert!(d.delete_group(g, false).unwrap());
    assert_eq!(d.timeline_count().unwrap(), 4);
    assert_eq!(d.is_group(g).unwrap_err().code().value(), 3, "stale handle");
    // Group and contents.
    let g = d.add_timeline_group(1, 2).unwrap();
    assert!(d.delete_group(g, true).unwrap());
    assert_eq!(item_names(&d), ["Component1:1", "Component4:1"]);
    assert_eq!(d.occurrences().len(), 2);
}

#[test]
fn delete_object_refuses_quietly() {
    let (mut d, occ, g) = four_with_group();
    let child = creation_entry(&d, 1);
    assert!(!d.delete_object(g).unwrap(), "a group's own object");
    assert_eq!(last_error().0, 0);
    // A hidden group child is not excluded.
    assert!(d.is_deletable(child).unwrap());
    let first = creation_entry(&d, 0);
    assert!(d.is_deletable(first).unwrap());
    assert!(d.delete_object(first).unwrap());
    assert_eq!(d.occurrences().len(), 3);
    assert_eq!(d.occurrence_name(occ[0]).unwrap_err().code().value(), 3);

    // An entry another entry consumes is deletable; the consumer stays and fails.
    let mut d = Design::new_parametric();
    let a = feature(&mut d, FeatureClass::Extrude, &["10"]);
    let b = feature(&mut d, FeatureClass::Fillet, &[]);
    d.add_dependency(a, b).unwrap();
    assert!(d.is_deletable(a).unwrap());
    assert!(d.delete_object(a).unwrap());
    assert_eq!(d.timeline_count().unwrap(), 1);
    assert_eq!(
        d.health_state(b).unwrap(),
        cw_design::HealthState::ErrorFeatureHealthState
    );
    assert!(d.delete_object(b).unwrap());
    assert_eq!(d.timeline_count().unwrap(), 0);
}

#[test]
fn reorder_respects_dependencies_and_keeps_the_marker_with_its_entry() {
    let mut d = Design::new_parametric();
    let a = feature(&mut d, FeatureClass::Extrude, &["10"]);
    let b = feature(&mut d, FeatureClass::Extrude, &["d1 * 2"]);
    let c = feature(&mut d, FeatureClass::Chamfer, &[]);
    // b consumes a through its parameter: a cannot move after b (code 2); the window's
    // lower end includes the supplier's own index.
    assert!(!d.can_reorder(a, 2).unwrap());
    assert_eq!(d.reorder(a, 2).unwrap_err().code().value(), 2);
    assert!(d.can_reorder(b, 0).unwrap());
    assert!(d.can_reorder(a, 1).unwrap(), "before b is where it is");
    assert!(d.reorder(c, 0).unwrap());
    assert_eq!(item_names(&d), ["Chamfer1", "Extrude1", "Extrude2"]);
    // Roll back before b and move c just before it: the marker stays before b.
    d.roll_to(b, true).unwrap();
    assert_eq!(d.marker_position().unwrap(), 2);
    assert!(d.reorder(c, 2).unwrap());
    assert_eq!(item_names(&d), ["Extrude1", "Chamfer1", "Extrude2"]);
    assert_eq!(d.marker_position().unwrap(), 2);
    assert!(d.is_rolled_back(b).unwrap());
    assert!(!d.is_rolled_back(a).unwrap());
    assert!(!d.is_rolled_back(c).unwrap());
    // The feature layer follows the order.
    let comp = d.root_component();
    let slot = |k| {
        comp.feature(d.feature_id(k).unwrap())
            .unwrap()
            .timeline_object()
    };
    assert_eq!([slot(a), slot(c), slot(b)], [Some(0), Some(1), Some(2)]);
    // An expanded group's own object cannot be reordered.
    d.move_to_end().unwrap();
    let g = d.add_timeline_group(0, 1).unwrap();
    d.set_collapsed(g, false).unwrap();
    assert_eq!(d.can_reorder(g, 0).unwrap_err().code().value(), 3);
    assert_eq!(d.reorder(g, 0).unwrap_err().code().value(), 3);
}

#[test]
fn insertion_while_rolled_back_lands_at_the_marker_and_is_live() {
    let mut d = Design::new_parametric();
    let a = feature(&mut d, FeatureClass::Extrude, &["10"]);
    let b = feature(&mut d, FeatureClass::Extrude, &["20"]);
    d.roll_to(b, true).unwrap();
    let c = feature(&mut d, FeatureClass::Hole, &[]);
    assert_eq!(item_names(&d), ["Extrude1", "Hole1", "Extrude2"]);
    assert_eq!(d.marker_position().unwrap(), 2);
    assert!(!d.is_rolled_back(c).unwrap());
    assert!(d.is_rolled_back(b).unwrap());
    assert!(!d.is_rolled_back(a).unwrap());
}

#[test]
fn delete_all_after_marker() {
    let mut d = Design::new_parametric();
    feature(&mut d, FeatureClass::Extrude, &["10"]);
    feature(&mut d, FeatureClass::Extrude, &["20"]);
    feature(&mut d, FeatureClass::Extrude, &["30"]);
    d.set_marker_position(1).unwrap();
    assert!(d.delete_all_after_marker().unwrap());
    assert_eq!(item_names(&d), ["Extrude1"]);
    assert_eq!(d.marker_position().unwrap(), 1);
    // Their parameters went with them.
    assert_eq!(d.model_parameters().len(), 2);
}

#[test]
fn renaming_entries() {
    let mut d = Design::new_parametric();
    let a = feature(&mut d, FeatureClass::Extrude, &["10"]);
    let b = feature(&mut d, FeatureClass::Extrude, &["10"]);
    d.set_entry_name(a, "Base").unwrap();
    assert_eq!(d.entry_name(a).unwrap(), "Base");
    assert_eq!(d.set_entry_name(a, "").unwrap_err().code().value(), 3);
    // A taken feature name is replaced by a unique one.
    d.set_entry_name(b, "Base").unwrap();
    assert_ne!(d.entry_name(b).unwrap(), "Base");
}

#[test]
fn snapshots_capture_pending_moves() {
    let (mut d, occ, _) = four_with_group();
    assert!(!d.has_pending_snapshot());
    assert_eq!(d.add_snapshot().unwrap_err().code().value(), 3);
    assert_eq!(d.revert_pending_snapshot().unwrap_err().code().value(), 3);
    let moved = translation(1.0, 2.0, 3.0);
    d.set_occurrence_transform(occ[0], moved).unwrap();
    assert!(d.has_pending_snapshot());
    assert!(d.revert_pending_snapshot().unwrap());
    assert_eq!(d.occurrence_transform(occ[0]).unwrap(), IDENTITY);
    d.set_occurrence_transform(occ[0], moved).unwrap();
    let s = d.add_snapshot().unwrap();
    assert!(!d.has_pending_snapshot());
    assert_eq!(d.entry_kind(s), Some(EntryKind::Snapshot));
    assert_eq!(d.entry_name(s).unwrap(), "Position1");
    assert_eq!(d.occurrence_transform(occ[0]).unwrap(), moved);
    // Rolling back before the snapshot restores the earlier placement.
    d.roll_to(s, true).unwrap();
    assert_eq!(d.occurrence_transform(occ[0]).unwrap(), IDENTITY);
    d.move_to_end().unwrap();
    // A snapshot is removed with its own member, not as a timeline object.
    assert!(!d.delete_object(s).unwrap());
    assert!(d.delete_snapshot(s).unwrap());
    assert_eq!(d.occurrence_transform(occ[0]).unwrap(), IDENTITY);
}

#[test]
fn edit_gate() {
    let mut d = Design::new_parametric();
    let a = feature(&mut d, FeatureClass::Extrude, &["10"]);
    assert_eq!(
        d.edit_gate(a).unwrap_err().code().value(),
        3,
        "live: roll back first"
    );
    d.roll_to(a, true).unwrap();
    assert!(d.edit_gate(a).is_ok());
    d.move_to_end().unwrap();
    d.set_entry_suppressed(a, true).unwrap();
    d.roll_to(a, true).unwrap();
    assert_eq!(d.edit_gate(a).unwrap_err().code().value(), 3, "suppressed");
    let direct = Design::new_direct();
    assert_eq!(direct.edit_gate(a).unwrap_err().code().value(), 2);
}

#[test]
fn a_direct_design_has_no_timeline() {
    let mut d = Design::new_direct();
    assert_eq!(d.timeline_count().unwrap_err().code().value(), 3);
    assert_eq!(d.marker_position().unwrap_err().code().value(), 3);
    assert_eq!(d.add_feature(FeatureClass::Box, &[]).unwrap(), None);
    assert!(d.has_bodies());
    assert_eq!(d.add_sketch(None).unwrap_err().code().value(), 3);
}
