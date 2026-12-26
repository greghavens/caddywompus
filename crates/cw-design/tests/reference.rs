//! Behaviour settled against the reference application: new-design defaults, timeline
//! marker, groups, reorder and deletion rules, parameter edge cases, default names, the
//! local event order, the recompute rules, dependency bits and the `.f3d` export layout.

mod common;

use std::cell::RefCell;
use std::rc::Rc;

use common::{feature, item_names, scratch_dir};
use cw_design::preferences::{AutoLookAtSketch, ProductPreferences};
use cw_design::recompute::{
    DEP_INPUT, DEP_ORDER_ONLY, DEP_TOOL_BODY, REORDER_SELECTOR, supported_dependencies,
};
use cw_design::types::{IDENTITY, translation};
use cw_design::{
    ComputeInput, ComputeOutput, DEFAULT_NEW_DESIGN_INTENT, DefaultComputer, Design, DesignEvent,
    DesignIntent, DesignType, EntryKey, EntryKind, FeatureComputer, HealthState, ROLL_LABEL,
    RowStatus, SketchDimensionKind, ValueInput, VisibilityFlag, last_error,
};
use cw_features::FeatureClass;
use cw_units::UnitSystem;

fn boxes(d: &mut Design, n: usize) -> Vec<EntryKey> {
    (0..n).map(|_| feature(d, FeatureClass::Box, &[])).collect()
}

fn order(d: &Design) -> Vec<EntryKey> {
    (0..d.timeline_count().unwrap())
        .map(|i| d.timeline_item(i).unwrap().unwrap())
        .collect()
}

// ------------------------------------------------------------------ new designs

#[test]
fn a_new_design_is_millimeter_gram() {
    let d = Design::new_parametric();
    assert_eq!(d.unit_system(), UnitSystem::MillimeterGram);
    assert_eq!(d.unit_system().api_value(), 1);
    assert_eq!(
        cw_design::units::DefaultUnitsPreferences::default().default_unit_system(),
        UnitSystem::MillimeterGram
    );
}

#[test]
fn a_new_design_is_hybrid_and_setting_hybrid_is_a_no_op() {
    assert_eq!(DEFAULT_NEW_DESIGN_INTENT, DesignIntent::Hybrid);
    let mut d = Design::new_parametric();
    assert_eq!(d.design_intent(), DesignIntent::Hybrid);
    let undo = d.undo_labels().len();
    assert!(d.set_design_intent(2).unwrap());
    assert_eq!(d.undo_labels().len(), undo);
    assert!(d.set_design_intent(0).unwrap());
    assert_eq!(d.design_intent(), DesignIntent::Part);
    assert_eq!(d.undo_labels().len(), undo + 1);
}

#[test]
fn product_preference_defaults() {
    let p = ProductPreferences::default();
    assert_eq!(p.auto_look_at_sketch, AutoLookAtSketch::AlwaysOrthographic);
    assert_eq!(p.auto_look_at_sketch as i32, 2);
    assert!(p.is_auto_look_at_sketch());
    assert!(!p.is_3d_sketching_allowed);
    assert!(p.is_first_component_ground_to_parent);
}

// ------------------------------------------------------------------ marker

#[test]
fn an_entry_created_while_rolled_back_lands_at_the_marker_and_is_live() {
    let mut d = Design::new_parametric();
    let a = feature(&mut d, FeatureClass::Extrude, &[]);
    let b = feature(&mut d, FeatureClass::Extrude, &[]);
    d.roll_to(b, true).unwrap();
    let c = feature(&mut d, FeatureClass::Fillet, &[]);
    assert_eq!(order(&d), [a, c, b]);
    assert_eq!(d.marker_position().unwrap(), 2);
    assert!(!d.is_rolled_back(c).unwrap());
    assert!(d.is_rolled_back(b).unwrap());
    assert_eq!(last_error().0, 0);
    // The feature layer's own marker follows.
    assert_eq!(
        d.root_component().rollback_state(d.feature_id(b).unwrap()),
        cw_features::RollBackState::RolledBack
    );
}

#[test]
fn every_marker_move_is_one_undo_step_under_one_label() {
    let mut d = Design::new_parametric();
    let k = boxes(&mut d, 2);
    let undo = d.undo_labels().len();
    d.set_marker_position(0).unwrap();
    assert_eq!(d.undo_labels().len(), undo + 1);
    assert_eq!(d.undo_labels().last().unwrap(), ROLL_LABEL);
    d.undo().unwrap();
    assert_eq!(d.marker_position().unwrap(), 2);
    // The current position is not a step.
    d.set_marker_position(2).unwrap();
    assert_eq!(d.undo_labels().len(), undo);
    // rollTo and the step members share the label.
    d.roll_to(k[1], true).unwrap();
    d.move_to_previous_step().unwrap();
    d.move_to_end().unwrap();
    let labels = d.undo_labels();
    assert_eq!(labels.len(), undo + 3);
    assert!(labels[undo..].iter().all(|l| l == ROLL_LABEL));
}

#[test]
fn stepping_past_either_end_is_true_without_a_change() {
    let mut d = Design::new_parametric();
    feature(&mut d, FeatureClass::Extrude, &[]);
    let undo = d.undo_labels().len();
    assert!(d.move_to_next_step().unwrap());
    assert_eq!(last_error().0, 0);
    assert_eq!(d.marker_position().unwrap(), 1);
    assert_eq!(d.undo_labels().len(), undo);
    d.move_to_beginning().unwrap();
    let undo = d.undo_labels().len();
    assert!(d.move_to_previous_step().unwrap());
    assert_eq!(last_error().0, 0);
    assert_eq!(d.marker_position().unwrap(), 0);
    assert_eq!(d.undo_labels().len(), undo);
    // An empty timeline too.
    let mut e = Design::new_parametric();
    assert!(e.move_to_next_step().unwrap());
    assert!(e.move_to_previous_step().unwrap());
}

#[test]
fn roll_to_a_hidden_group_child_is_code_3() {
    let mut d = Design::new_parametric();
    let ks = boxes(&mut d, 3);
    d.add_timeline_group(0, 1).unwrap();
    let marker = d.marker_position().unwrap();
    assert_eq!(d.roll_to(ks[0], true).unwrap_err().code().value(), 3);
    assert_eq!(d.marker_position().unwrap(), marker);
}

// ------------------------------------------------------------------ groups

#[test]
fn group_names_count_up_are_not_reused_and_undo_rolls_the_counter_back() {
    let mut d = Design::new_parametric();
    boxes(&mut d, 4);
    let g1 = d.add_timeline_group(0, 1).unwrap();
    assert_eq!(d.entry_name(g1).unwrap(), "Group1");
    d.delete_group(g1, false).unwrap();
    let g2 = d.add_timeline_group(2, 3).unwrap();
    assert_eq!(d.entry_name(g2).unwrap(), "Group2");
    d.undo().unwrap();
    let again = d.add_timeline_group(2, 3).unwrap();
    assert_eq!(d.entry_name(again).unwrap(), "Group2");
}

#[test]
fn overlapping_groups_keep_the_first_parent() {
    let mut d = Design::new_parametric();
    let ks = boxes(&mut d, 4);
    let g1 = d.add_timeline_group(1, 2).unwrap();
    d.set_collapsed(g1, false).unwrap();
    let g2 = d.add_timeline_group(0, 3).unwrap();
    assert_eq!(d.parent_group(ks[1]).unwrap(), Some(g1));
    assert_eq!(d.parent_group(ks[0]).unwrap(), Some(g2));
    assert_eq!(d.group_count(g2).unwrap(), 4);
    assert_eq!(d.timeline_groups_count().unwrap(), 2);
    assert_eq!(d.timeline_count().unwrap(), 3);
}

#[test]
fn collapsing_with_the_marker_inside_a_group_keeps_the_group_live() {
    let mut d = Design::new_parametric();
    let ks = boxes(&mut d, 4);
    let g = d.add_timeline_group(1, 2).unwrap();
    d.set_collapsed(g, false).unwrap();
    d.set_marker_position(2).unwrap();
    d.set_collapsed(g, true).unwrap();
    assert_eq!(d.marker_position().unwrap(), 2);
    assert!(!d.is_rolled_back(g).unwrap());
    assert!(!d.is_rolled_back(ks[1]).unwrap());
    assert!(d.is_rolled_back(ks[2]).unwrap());
    assert_eq!(d.timeline_count().unwrap(), 3);
}

// ------------------------------------------------------------------ reorder

#[test]
fn a_reordered_member_stays_in_its_group() {
    let mut d = Design::new_parametric();
    let ks = boxes(&mut d, 5);
    let g = d.add_timeline_group(1, 2).unwrap();
    d.set_collapsed(g, false).unwrap();
    assert!(d.reorder(ks[2], 4).unwrap());
    assert_eq!(order(&d), [ks[0], ks[1], ks[3], ks[2], ks[4]]);
    assert_eq!(d.parent_group(ks[2]).unwrap(), Some(g));
    assert_eq!(d.parent_group(ks[3]).unwrap(), None);
    assert_eq!(d.group_count(g).unwrap(), 2);
}

#[test]
fn an_entry_moved_between_two_members_joins_their_group() {
    let mut d = Design::new_parametric();
    let ks = boxes(&mut d, 4);
    let g = d.add_timeline_group(1, 2).unwrap();
    d.set_collapsed(g, false).unwrap();
    assert!(d.reorder(ks[3], 2).unwrap());
    assert_eq!(order(&d), [ks[0], ks[1], ks[3], ks[2]]);
    assert_eq!(d.parent_group(ks[3]).unwrap(), Some(g));
    assert_eq!(d.group_count(g).unwrap(), 3);
    assert_eq!(d.group_item(g, 1).unwrap(), Some(ks[3]));
}

#[test]
fn the_marker_stays_before_the_same_entry_after_a_reorder() {
    let mut d = Design::new_parametric();
    let ks = boxes(&mut d, 4);
    d.roll_to(ks[3], true).unwrap();
    assert!(d.reorder(ks[0], 3).unwrap());
    assert_eq!(order(&d), [ks[1], ks[2], ks[0], ks[3]]);
    assert_eq!(d.marker_position().unwrap(), 3);
    assert!(d.is_rolled_back(ks[3]).unwrap());
    assert!(!d.is_rolled_back(ks[0]).unwrap());
}

#[test]
fn reorder_to_the_end_is_code_2_unless_already_last() {
    let mut d = Design::new_parametric();
    let ks = boxes(&mut d, 4);
    assert!(d.can_reorder(ks[0], -1).unwrap());
    assert_eq!(d.reorder(ks[0], -1).unwrap_err().code().value(), 2);
    assert_eq!(order(&d), ks);
    let undo = d.undo_labels().len();
    assert!(d.reorder(ks[3], -1).unwrap());
    assert_eq!(d.undo_labels().len(), undo, "already last: no step");
    // Its own index and the one after it are no-ops.
    assert!(d.reorder(ks[1], 1).unwrap());
    assert!(d.reorder(ks[1], 2).unwrap());
    assert_eq!(d.undo_labels().len(), undo);
    assert_eq!(order(&d), ks);
}

#[test]
fn nothing_goes_after_a_rolled_back_item() {
    let mut d = Design::new_parametric();
    let ks = boxes(&mut d, 4);
    d.roll_to(ks[2], true).unwrap();
    assert!(!d.can_reorder(ks[0], 3).unwrap());
    assert_eq!(last_error().0, 0);
    assert_eq!(d.reorder(ks[0], 3).unwrap_err().code().value(), 2);
    // Before the first rolled-back item is still fine.
    assert!(d.can_reorder(ks[0], 2).unwrap());
    assert!(d.can_reorder(ks[3], 0).unwrap());
}

#[test]
fn reorder_windows_at_group_boundaries() {
    let mut d = Design::new_parametric();
    let a = feature(&mut d, FeatureClass::Box, &[]);
    let b = feature(&mut d, FeatureClass::Box, &[]);
    let c = feature(&mut d, FeatureClass::Box, &[]);
    let e = feature(&mut d, FeatureClass::Box, &[]);
    d.add_dependency(a, c).unwrap();
    d.add_dependency(b, e).unwrap();
    let g = d.add_timeline_group(1, 2).unwrap();
    assert_eq!(item_names(&d), ["BoxPrimitive1", "Group1", "BoxPrimitive4"]);
    for (index, legal) in [(0, true), (1, true), (2, true), (3, false), (-1, false)] {
        assert_eq!(d.can_reorder(g, index).unwrap(), legal, "before {index}");
    }
    assert!(d.reorder(g, 0).unwrap());
    assert_eq!(item_names(&d), ["Group1", "BoxPrimitive1", "BoxPrimitive4"]);
}

#[test]
fn reorder_before_the_item_ahead_of_a_supplier_is_refused() {
    let mut d = Design::new_parametric();
    let ks = boxes(&mut d, 3);
    d.add_dependency(ks[1], ks[2]).unwrap();
    assert!(!d.can_reorder(ks[2], 0).unwrap());
    assert_eq!(d.reorder(ks[2], 0).unwrap_err().code().value(), 2);
    // The window includes the supplier's own index.
    assert!(d.can_reorder(ks[2], 1).unwrap());
}

// ------------------------------------------------------------------ deletion

/// The status identifiers of each compute, in compute order.
type StatusLog = Rc<RefCell<Vec<(EntryKey, Vec<String>)>>>;

/// Records the statuses of every compute.
#[derive(Debug, Default)]
struct Statuses(StatusLog);

impl FeatureComputer for Statuses {
    fn compute(&mut self, input: &ComputeInput<'_>) -> ComputeOutput {
        DefaultComputer.compute(input)
    }

    fn post_compute(&mut self, entry: EntryKey, output: &ComputeOutput) {
        self.0.borrow_mut().push((
            entry,
            output
                .statuses
                .iter()
                .map(|s| s.identifier.clone())
                .collect(),
        ));
    }
}

fn last_statuses(log: &StatusLog, k: EntryKey) -> Vec<String> {
    log.borrow()
        .iter()
        .rev()
        .find(|(e, _)| *e == k)
        .map(|(_, s)| s.clone())
        .unwrap_or_default()
}

#[test]
fn delete_object_deletes_a_consumed_entry_and_its_consumers_fail() {
    let mut d = Design::new_parametric();
    let log = Rc::new(RefCell::new(Vec::new()));
    d.set_computer(Box::new(Statuses(Rc::clone(&log))));
    let sketch = d.add_sketch(None).unwrap();
    let a = feature(&mut d, FeatureClass::Extrude, &[]);
    let tool = feature(&mut d, FeatureClass::Extrude, &[]);
    let b = feature(&mut d, FeatureClass::Fillet, &[]);
    d.add_dependency(sketch, a).unwrap();
    d.add_dependency(a, b).unwrap();
    d.add_dependency_with_bits(tool, b, DEP_TOOL_BODY).unwrap();
    assert!(d.is_deletable(a).unwrap());
    assert!(d.delete_object(a).unwrap());
    assert_eq!(last_error().0, 0);
    assert_eq!(d.timeline_count().unwrap(), 3);
    assert_eq!(
        d.health_state(b).unwrap(),
        HealthState::ErrorFeatureHealthState
    );
    assert_eq!(last_statuses(&log, b), ["ENTITY_REFERENCE_LOST"]);
    assert!(d.delete_object(tool).unwrap());
    assert_eq!(
        last_statuses(&log, b),
        ["ENTITY_REFERENCE_LOST", "BODY_REFERENCE_LOST"]
    );
    // A lost sketch is a lost profile.
    let c = feature(&mut d, FeatureClass::Extrude, &[]);
    d.add_dependency(sketch, c).unwrap();
    assert!(d.delete_object(sketch).unwrap());
    assert_eq!(last_statuses(&log, c), ["PROFILE_REFERENCE_LOST"]);
    // Undo brings the supplier back and the consumer recovers.
    d.undo().unwrap();
    assert_eq!(
        d.health_state(c).unwrap(),
        HealthState::HealthyFeatureHealthState
    );
}

#[test]
fn snapshots_and_groups_are_not_deletable_without_an_error() {
    let mut d = Design::new_parametric();
    let o = d.add_occurrence(None, IDENTITY).unwrap();
    d.set_occurrence_transform(o, translation(1.0, 0.0, 0.0))
        .unwrap();
    let s = d.add_snapshot().unwrap();
    assert!(!d.is_deletable(s).unwrap());
    assert!(!d.delete_object(s).unwrap());
    assert_eq!(last_error().0, 0);
    boxes(&mut d, 2);
    let g = d.add_timeline_group(2, 3).unwrap();
    assert!(!d.delete_object(g).unwrap());
    assert_eq!(last_error().0, 0);
}

// ------------------------------------------------------------------ parameters

#[test]
fn a_string_user_parameter_with_empty_units_is_kept_as_typed() {
    let mut d = Design::new_parametric();
    let a = d
        .add_user_parameter("a", &ValueInput::Expression("3".into()), "", "")
        .unwrap();
    assert_eq!(last_error().0, 0);
    assert_eq!(d.parameter_unit(a).unwrap(), "");
    assert_eq!(d.parameter_expression(a).unwrap(), "3");
    assert_eq!(d.parameter_value(a).unwrap(), 3.0);
    let b = d
        .add_user_parameter("b", &ValueInput::Expression("true".into()), "", "")
        .unwrap();
    assert_eq!(d.parameter_value(b).unwrap(), 1.0);
    assert_eq!(d.parameter_unit(b).unwrap(), "");
}

#[test]
fn direct_design_features_create_no_parameters() {
    let mut d = Design::new_direct();
    d.add_feature(FeatureClass::Box, &[]).unwrap();
    assert!(d.model_parameters().is_empty());
    let p = d
        .add_user_parameter("p", &ValueInput::Real(1.0), "mm", "")
        .unwrap();
    assert_eq!(d.parameter_number(p), Some(1));
    d.set_design_type(DesignType::Parametric).unwrap();
    let e = feature(&mut d, FeatureClass::Extrude, &[]);
    let first = d.entry_parameters(e)[0];
    assert_eq!(d.parameter_number(first), Some(2));
    assert_eq!(d.parameter_name(first).unwrap(), "d2");
    // Without the user parameter the first model parameter is d1.
    let mut d = Design::new_direct();
    d.add_feature(FeatureClass::Box, &[]).unwrap();
    d.set_design_type(DesignType::Parametric).unwrap();
    let e = feature(&mut d, FeatureClass::Extrude, &[]);
    assert_eq!(d.parameter_name(d.entry_parameters(e)[0]).unwrap(), "d1");
}

#[test]
fn the_parameter_counter_survives_a_type_switch() {
    let mut d = Design::new_parametric();
    feature(&mut d, FeatureClass::Box, &[]);
    d.set_design_type(DesignType::Direct).unwrap();
    d.set_design_type(DesignType::Parametric).unwrap();
    let e = feature(&mut d, FeatureClass::Extrude, &[]);
    let first = d.entry_parameters(e)[0];
    assert!(d.parameter_number(first).unwrap() > 5);
}

#[test]
fn a_failing_evaluation_keeps_the_last_good_value_everywhere() {
    let mut d = Design::new_parametric();
    let count = d.user_parameters().len();
    // Creation with a unit evaluates the text: a division by zero is an expression error.
    let err = d
        .add_user_parameter("p", &ValueInput::Expression("1 mm / 0".into()), "mm", "")
        .unwrap_err();
    assert_eq!(err.code().value(), 6);
    assert_eq!(d.user_parameters().len(), count);
    let p = d
        .add_user_parameter("p", &ValueInput::Real(2.0), "", "")
        .unwrap();
    let expression = d.parameter_expression(p).unwrap();
    let q = d
        .add_user_parameter("q", &ValueInput::Expression("10 mm / p".into()), "mm", "")
        .unwrap();
    assert!((d.parameter_value(q).unwrap() - 0.5).abs() < 1e-12);
    // The expression setter only parses: a division by zero is accepted, the text reads
    // back, and the value stays the last good one.
    assert!(d.set_parameter_expression(p, "1 / 0").unwrap());
    assert_eq!(d.parameter_expression(p).unwrap(), "1 / 0");
    assert_eq!(d.parameter_value(p).unwrap(), 2.0);
    assert!((d.parameter_value(q).unwrap() - 0.5).abs() < 1e-12);
    assert!(d.undo().unwrap());
    assert_eq!(d.parameter_expression(p).unwrap(), expression);
    let e = feature(&mut d, FeatureClass::Extrude, &["q"]);
    // An edit that leaves a dependent without a finite value succeeds; the dependent
    // keeps its last value and the feature stays healthy.
    assert!(d.set_parameter_expression(p, "0").unwrap());
    assert!((d.parameter_value(q).unwrap() - 0.5).abs() < 1e-12);
    assert_eq!(d.parameter_expression(q).unwrap(), "10 mm / p");
    assert_eq!(
        d.health_state(e).unwrap(),
        HealthState::HealthyFeatureHealthState
    );
    // The dependent recovers once it evaluates again.
    assert!(d.set_parameter_expression(p, "4").unwrap());
    assert!((d.parameter_value(q).unwrap() - 0.25).abs() < 1e-12);
}

#[test]
fn parameter_setters_report_code_3_and_skip_refused_renames() {
    let mut d = Design::new_parametric();
    let a = d
        .add_user_parameter("a", &ValueInput::Expression("1 mm".into()), "mm", "")
        .unwrap();
    let b = d
        .add_user_parameter("b", &ValueInput::Expression("a * 2".into()), "mm", "")
        .unwrap();
    // A cycle is code 3 and leaves the expression.
    assert_eq!(
        d.set_parameter_expression(a, "b + 1 mm")
            .unwrap_err()
            .code()
            .value(),
        3
    );
    assert_eq!(d.parameter_expression(a).unwrap(), "1 mm");
    // A wrong unit is code 3 too.
    assert_eq!(
        d.set_parameter_expression(a, "1 deg")
            .unwrap_err()
            .code()
            .value(),
        3
    );
    // An invalid or duplicate name is skipped without an error.
    assert!(d.set_parameter_name(a, "b").unwrap());
    assert!(d.set_parameter_name(a, "1x").unwrap());
    assert_eq!(last_error().0, 0);
    assert_eq!(d.parameter_name(a).unwrap(), "a");
    // A referenced user parameter is not deleted: false without an error.
    assert!(!d.delete_parameter(a).unwrap());
    assert_eq!(last_error().0, 0);
    assert!(d.user_parameter_by_name(Some("a")).unwrap().is_some());
    assert!(d.delete_parameter(b).unwrap());
    assert!(d.delete_parameter(a).unwrap());
}

#[test]
fn sketch_dimension_roles_count_per_kind() {
    let mut d = Design::new_parametric();
    let s = d.add_sketch(None).unwrap();
    let p = d.add_sketch_dimension(s, "4").unwrap();
    assert_eq!(
        d.parameter_role(p).unwrap().as_deref(),
        Some("Linear Dimension-2")
    );
    assert_eq!(d.parameter_unit(p).unwrap(), "mm");
    assert_eq!(d.parameter_created_by(p).unwrap(), Some(s));
    let q = d.add_sketch_dimension(s, "5").unwrap();
    assert_eq!(
        d.parameter_role(q).unwrap().as_deref(),
        Some("Linear Dimension-3")
    );
    let r = d
        .add_sketch_dimension_of_kind(s, SketchDimensionKind::Angular, "30")
        .unwrap();
    assert_eq!(
        d.parameter_role(r).unwrap().as_deref(),
        Some("Angular Dimension-2")
    );
    assert_eq!(d.parameter_unit(r).unwrap(), "deg");
    assert!((d.parameter_value(r).unwrap() - 30f64.to_radians()).abs() < 1e-12);
    // Each sketch counts its own dimensions.
    let t = d.add_sketch(None).unwrap();
    let u = d
        .add_sketch_dimension_of_kind(t, SketchDimensionKind::Diameter, "2")
        .unwrap();
    assert_eq!(
        d.parameter_role(u).unwrap().as_deref(),
        Some("Diameter Dimension-2")
    );
}

#[test]
fn user_parameter_csv_details() {
    let dir = scratch_dir("csv-reference");
    let path = dir.join("p.csv");
    // An empty favourite is not a favourite; a renamed row's references in the file still
    // resolve by the written name (to the existing parameter); a favourite that is not a
    // boolean word skips the row.
    std::fs::write(
        &path,
        "Name,Unit,Expression,Value,Comments,Favorite\na,mm,2,,,\nb,mm,a * 3,,,\nc,mm,1,,,maybe\n",
    )
    .unwrap();
    let mut d = Design::new_parametric();
    d.add_user_parameter("a", &ValueInput::Expression("10".into()), "mm", "")
        .unwrap();
    let report = d.import_user_parameters(&path).unwrap();
    assert_eq!(report.rows[0], (RowStatus::Imported, "a_1".into()));
    let b = d.user_parameter_by_name(Some("b")).unwrap().unwrap();
    assert!((d.parameter_value(b).unwrap() - 3.0).abs() < 1e-12);
    assert!(!d.parameter_is_favorite(b).unwrap());
    let a1 = d.user_parameter_by_name(Some("a_1")).unwrap().unwrap();
    assert!(!d.parameter_is_favorite(a1).unwrap());
    assert!(d.user_parameter_by_name(Some("c")).unwrap().is_none());
    // The export header's fifth title is plural.
    let out = dir.join("out.csv");
    d.export_user_parameters(&[b], &out).unwrap();
    let text = std::fs::read_to_string(&out).unwrap();
    assert!(text.starts_with("Name,Unit,Expression,Value,Comments,Favorite\n"));
    let _ = std::fs::remove_dir_all(&dir);
}

// ------------------------------------------------------------------ names

#[test]
fn new_components_are_numbered() {
    let mut d = Design::new_parametric();
    let a = d.add_occurrence(None, IDENTITY).unwrap();
    let b = d.add_occurrence(None, IDENTITY).unwrap();
    assert_eq!(d.occurrence_name(a).unwrap(), "Component1:1");
    assert_eq!(d.occurrence_name(b).unwrap(), "Component2:1");
}

#[test]
fn snapshots_are_named_position_and_numbers_are_not_reused() {
    let mut d = Design::new_parametric();
    let o = d.add_occurrence(None, IDENTITY).unwrap();
    d.set_occurrence_transform(o, translation(1.0, 0.0, 0.0))
        .unwrap();
    let s = d.add_snapshot().unwrap();
    assert_eq!(d.entry_name(s).unwrap(), "Position1");
    d.set_occurrence_transform(o, translation(2.0, 0.0, 0.0))
        .unwrap();
    let s2 = d.add_snapshot().unwrap();
    assert_eq!(d.entry_name(s2).unwrap(), "Position2");
    d.delete_snapshot(s2).unwrap();
    d.set_occurrence_transform(o, translation(3.0, 0.0, 0.0))
        .unwrap();
    let s3 = d.add_snapshot().unwrap();
    assert_eq!(d.entry_name(s3).unwrap(), "Position3");
}

// ------------------------------------------------------------------ events and compute

#[test]
fn change_events_come_before_compute_events_and_failures_emit_nothing() {
    let mut d = Design::new_parametric();
    let log = Rc::new(RefCell::new(Vec::new()));
    let sink = Rc::clone(&log);
    d.subscribe(move |e| sink.borrow_mut().push(e.clone()));
    feature(&mut d, FeatureClass::Box, &[]);
    {
        let seen = log.borrow();
        let started = seen
            .iter()
            .position(|e| matches!(e, DesignEvent::ComputeStarted))
            .unwrap();
        let finished = seen
            .iter()
            .position(|e| matches!(e, DesignEvent::ComputeFinished))
            .unwrap();
        assert!(matches!(seen[0], DesignEvent::EntryAdded { .. }));
        assert!(
            seen[..started]
                .iter()
                .all(|e| !matches!(e, DesignEvent::EntryComputed { .. }))
        );
        assert!(
            seen[finished..]
                .iter()
                .all(|e| !matches!(e, DesignEvent::EntryComputed { .. }))
        );
        assert!(matches!(
            seen.last(),
            Some(DesignEvent::TransactionCommitted { .. })
        ));
    }
    log.borrow_mut().clear();
    let p = d
        .add_user_parameter("p", &ValueInput::Expression("1 mm".into()), "mm", "")
        .unwrap();
    log.borrow_mut().clear();
    // A unit failure is refused before anything changes.
    assert!(d.set_parameter_expression(p, "1 kg").is_err());
    assert!(log.borrow().is_empty());
}

#[derive(Debug, Default)]
struct Kinds(Rc<RefCell<Vec<EntryKind>>>);

impl FeatureComputer for Kinds {
    fn compute(&mut self, input: &ComputeInput<'_>) -> ComputeOutput {
        self.0.borrow_mut().push(input.kind);
        ComputeOutput::default()
    }
}

#[test]
fn every_entry_kind_uses_the_same_compute_hooks() {
    let mut d = Design::new_parametric();
    let seen = Rc::new(RefCell::new(Vec::new()));
    d.set_computer(Box::new(Kinds(Rc::clone(&seen))));
    d.add_sketch(None).unwrap();
    let o = d.add_occurrence(None, IDENTITY).unwrap();
    assert_eq!(*seen.borrow(), [EntryKind::Sketch, EntryKind::Occurrence]);
    d.set_occurrence_transform(o, translation(1.0, 0.0, 0.0))
        .unwrap();
    d.add_snapshot().unwrap();
    assert_eq!(seen.borrow().last(), Some(&EntryKind::Snapshot));
}

#[test]
fn a_parameter_edit_does_not_move_the_marker() {
    let mut d = Design::new_parametric();
    let a = feature(&mut d, FeatureClass::Extrude, &["10"]);
    let b = feature(&mut d, FeatureClass::Extrude, &["20"]);
    let d1 = d.model_parameter_by_name(Some("d1")).unwrap().unwrap();
    d.set_parameter_expression(d1, "11").unwrap();
    assert_eq!(d.marker_position().unwrap(), 2);
    assert_eq!(
        d.health_state(a).unwrap(),
        HealthState::HealthyFeatureHealthState
    );
    // A rolled-back entry's edit waits for the marker.
    d.roll_to(b, true).unwrap();
    let pb = d.entry_parameters(b)[0];
    let (_, computed) = d.computed_values(b).unwrap();
    assert!(d.set_parameter_expression(pb, "21").unwrap());
    assert_eq!(d.marker_position().unwrap(), 1);
    assert!(d.is_rolled_back(b).unwrap());
    assert_eq!(d.computed_values(b).unwrap().1, computed);
    d.move_to_end().unwrap();
    let (values, after) = d.computed_values(b).unwrap();
    assert_eq!(after, computed + 1);
    assert!((values[0].1 - 2.1).abs() < 1e-12);
}

#[test]
fn base_features_hold_their_bodies() {
    // An empty base feature adds no body.
    let mut d = Design::new_parametric();
    feature(&mut d, FeatureClass::BaseFeature, &[]);
    assert!(!d.has_bodies());
    // The base feature of a converted direct design holds the direct bodies.
    let mut d = Design::new_direct();
    d.add_feature(FeatureClass::Box, &[]).unwrap();
    d.set_design_type(DesignType::Parametric).unwrap();
    assert!(d.has_bodies());
    let base = d.timeline_item(0).unwrap().unwrap();
    assert_eq!(
        d.entry_kind(base),
        Some(EntryKind::Feature(FeatureClass::BaseFeature))
    );
}

// ------------------------------------------------------------------ dependencies

#[test]
fn dependency_bits_and_their_passes() {
    assert_eq!(DEP_INPUT, 0x0001);
    assert_eq!(DEP_ORDER_ONLY, 0x0002);
    assert_eq!(supported_dependencies(REORDER_SELECTOR) & DEP_ORDER_ONLY, 0);
    assert_ne!(supported_dependencies(6) & DEP_ORDER_ONLY, 0);
    let mut d = Design::new_parametric();
    feature(&mut d, FeatureClass::Box, &[]);
    let a = feature(&mut d, FeatureClass::Extrude, &["10"]);
    let ordered = feature(&mut d, FeatureClass::Fillet, &[]);
    let essential = feature(&mut d, FeatureClass::Fillet, &[]);
    d.add_dependency_with_bits(a, ordered, DEP_ORDER_ONLY)
        .unwrap();
    d.add_dependency(a, essential).unwrap();
    // The reorder window ignores the ordering-only edge.
    assert!(d.can_reorder(ordered, 0).unwrap());
    assert!(!d.can_reorder(essential, 0).unwrap());
    // Edit propagation follows both.
    let before = (
        d.computed_values(ordered).unwrap().1,
        d.computed_values(essential).unwrap().1,
    );
    let pa = d.entry_parameters(a)[0];
    d.set_parameter_expression(pa, "12").unwrap();
    assert_eq!(d.computed_values(ordered).unwrap().1, before.0 + 1);
    assert_eq!(d.computed_values(essential).unwrap().1, before.1 + 1);
}

#[test]
fn cycles_are_refused_and_compute_all_completes() {
    let mut d = Design::new_parametric();
    let a = feature(&mut d, FeatureClass::Box, &[]);
    let b = feature(&mut d, FeatureClass::Box, &[]);
    d.add_dependency(a, b).unwrap();
    assert_eq!(d.add_dependency(b, a).unwrap_err().code().value(), 3);
    assert!(d.compute_all().unwrap());
    assert_eq!(last_error().0, 0);
}

// ------------------------------------------------------------------ display settings

#[test]
fn visibility_and_ground_plane_are_not_undo_steps() {
    let mut d = Design::new_parametric();
    assert!(d.is_adaptive_ground_plane());
    d.set_visible(VisibilityFlag::ALL[1], false).unwrap();
    d.set_ground_plane_offset(0.0).unwrap();
    assert!(d.is_adaptive_ground_plane(), "a zero offset stays adaptive");
    d.set_ground_plane_offset(1.0).unwrap();
    assert!(!d.is_adaptive_ground_plane());
    d.set_ground_plane_offset(0.1).unwrap();
    assert_eq!(d.ground_plane_offset(), f64::from(1.0f32 + 0.1f32));
    assert_eq!(
        d.set_adaptive_ground_plane(false)
            .unwrap_err()
            .code()
            .value(),
        3
    );
    assert!(d.set_adaptive_ground_plane(true).unwrap());
    assert_eq!(d.ground_plane_offset(), 0.0);
    // The argument is not checked.
    assert!(d.set_ground_plane_offset(f64::NAN).unwrap());
    assert!(d.ground_plane_offset().is_nan());
    assert!(d.undo_labels().is_empty());
}

// ------------------------------------------------------------------ .f3d export

#[test]
fn f3d_export_uses_only_private_records_in_the_current_grammar() {
    let mut d = Design::new_parametric();
    feature(&mut d, FeatureClass::Box, &[]);
    let bytes = cw_design::document::export_f3d_bytes(&d).unwrap();
    let doc = cw_f3d::F3dDocument::open(&bytes).unwrap();
    assert!(doc.check().is_empty());
    let manifest = doc.manifest().unwrap();
    assert_eq!(manifest.format_constant, 20);
    assert_eq!(manifest.build_stamp, 1234);
    assert_eq!(
        manifest.build_version,
        Some(cw_f3d::meta::BUILD_VERSION_2707)
    );
    let active = doc.active_sub_asset().unwrap();
    let sub = active.manifest().unwrap();
    assert_eq!(sub.format_constant, 20);
    assert_eq!(sub.segments.len(), 1);
    assert_eq!(sub.segment_folders(), ["FusionDesignSegmentType1"]);
    let design = active.design_in("FusionDesignSegmentType1").unwrap();
    for t in design.types() {
        assert_ne!(t.id.to_string(), cw_f3d::meta::BASE_ENTITY_TYPE);
    }
    let roots: Vec<Vec<u8>> = design
        .roots()
        .map(|r| r.header.root_name.to_vec())
        .collect();
    assert_eq!(roots, [b"CaddywompusDesign".to_vec()]);
    assert!(design.records().all(|r| r.section.is_none()));
    let refs = design.blob_references();
    assert_eq!(refs.len(), 1);
    assert!(refs[0].name.starts_with("CWDESIGN."));
    // The crate reads its own export back.
    let back = cw_design::document::import_f3d_bytes(&bytes).unwrap();
    assert_eq!(back.history(), d.history());
}
