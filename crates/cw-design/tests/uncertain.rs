//! Pins for the open questions registered in `UNCERTAIN.md`. Each test asserts the
//! behaviour this crate chose; it is ignored until a differential run against the
//! reference confirms or corrects it. Run with `cargo test -p cw-design -- --ignored`.

mod common;

use std::cell::RefCell;
use std::rc::Rc;

use common::{feature, item_names, scratch_dir};
use cw_design::preferences::ProductPreferences;
use cw_design::recompute::{DEP_GEOMETRY, DEP_PARAMETER};
use cw_design::types::{IDENTITY, translation};
use cw_design::{
    ComputeInput, ComputeOutput, DEFAULT_NEW_DESIGN_INTENT, DefaultComputer, Design, DesignEvent,
    DesignIntent, DesignType, EntryKey, EntryKind, FeatureComputer, HealthState, RowStatus,
    ValueInput, VisibilityFlag,
};
use cw_features::FeatureClass;
use cw_units::UnitSystem;

const WHY: &str = "needs differential confirmation";

#[test]
#[ignore = "needs differential confirmation"]
fn u_des_1_new_design_units_are_millimeter_gram() {
    let d = Design::new_parametric();
    assert_eq!(d.unit_system(), UnitSystem::MillimeterGram, "{WHY}");
}

#[test]
#[ignore = "needs differential confirmation"]
fn u_des_2_new_design_intent_is_hybrid() {
    assert_eq!(DEFAULT_NEW_DESIGN_INTENT, DesignIntent::Hybrid);
    assert_eq!(
        Design::new_parametric().design_intent(),
        DesignIntent::Hybrid
    );
}

#[test]
#[ignore = "needs differential confirmation"]
fn u_des_3_insertion_while_rolled_back_is_live_and_advances_the_marker() {
    let mut d = Design::new_parametric();
    feature(&mut d, FeatureClass::Extrude, &[]);
    let b = feature(&mut d, FeatureClass::Extrude, &[]);
    d.roll_to(b, true).unwrap();
    let c = feature(&mut d, FeatureClass::Fillet, &[]);
    assert_eq!(d.marker_position().unwrap(), 2);
    assert!(!d.is_rolled_back(c).unwrap());
    // The feature layer's own marker follows: one feature before it is rolled back.
    let comp = d.root_component();
    assert_eq!(
        comp.rollback_state(d.feature_id(b).unwrap()),
        cw_features::RollBackState::RolledBack
    );
}

#[test]
#[ignore = "needs differential confirmation"]
fn u_des_4_marker_moves_are_undo_steps() {
    let mut d = Design::new_parametric();
    feature(&mut d, FeatureClass::Extrude, &[]);
    d.set_marker_position(0).unwrap();
    assert_eq!(
        d.undo_labels().last().map(String::as_str),
        Some("roll timeline")
    );
    d.undo().unwrap();
    assert_eq!(d.marker_position().unwrap(), 1);
}

#[test]
#[ignore = "needs differential confirmation"]
fn u_des_5_group_names_count_up_and_are_not_reused() {
    let mut d = Design::new_parametric();
    for _ in 0..4 {
        feature(&mut d, FeatureClass::Box, &[]);
    }
    let g1 = d.add_timeline_group(0, 1).unwrap();
    assert_eq!(d.entry_name(g1).unwrap(), "Group1");
    d.delete_group(g1, false).unwrap();
    let g2 = d.add_timeline_group(2, 3).unwrap();
    assert_eq!(d.entry_name(g2).unwrap(), "Group2");
}

#[test]
#[ignore = "needs differential confirmation"]
fn u_des_6_reorder_out_of_a_group_leaves_it_and_the_marker_stays_with_its_entry() {
    let mut d = Design::new_parametric();
    let ks: Vec<EntryKey> = (0..4)
        .map(|_| feature(&mut d, FeatureClass::Box, &[]))
        .collect();
    let g = d.add_timeline_group(1, 2).unwrap();
    d.set_collapsed(g, false).unwrap();
    // Move the second member to the end: it leaves the group.
    assert!(d.reorder(ks[2], -1).unwrap());
    assert_eq!(d.parent_group(ks[2]).unwrap(), None);
    assert_eq!(d.group_count(g).unwrap(), 1);
    // The marker sits before the same entry after a reorder of another one.
    d.roll_to(ks[3], true).unwrap();
    assert!(d.reorder(ks[0], -1).unwrap());
    assert!(d.is_rolled_back(ks[3]).unwrap());
    assert!(!d.is_rolled_back(ks[1]).unwrap());
}

#[test]
#[ignore = "needs differential confirmation"]
fn u_des_7_delete_object_with_dependents_is_false_without_error() {
    let mut d = Design::new_parametric();
    let a = feature(&mut d, FeatureClass::Extrude, &[]);
    let b = feature(&mut d, FeatureClass::Extrude, &["d1"]);
    assert!(!d.delete_object(a).unwrap());
    assert_eq!(cw_design::last_error().0, 0);
    let _ = b;
}

#[test]
#[ignore = "needs differential confirmation"]
fn u_des_8_stepping_past_either_end_is_false_without_error() {
    let mut d = Design::new_parametric();
    feature(&mut d, FeatureClass::Extrude, &[]);
    assert!(!d.move_to_next_step().unwrap());
    d.move_to_beginning().unwrap();
    assert!(!d.move_to_previous_step().unwrap());
    assert_eq!(cw_design::last_error().0, 0);
}

#[test]
#[ignore = "needs differential confirmation"]
fn u_des_9_roll_to_a_hidden_group_child_is_code_3() {
    let mut d = Design::new_parametric();
    let ks: Vec<EntryKey> = (0..3)
        .map(|_| feature(&mut d, FeatureClass::Box, &[]))
        .collect();
    d.add_timeline_group(0, 1).unwrap();
    assert_eq!(d.roll_to(ks[0], true).unwrap_err().code().value(), 3);
}

#[test]
#[ignore = "needs differential confirmation"]
fn u_des_10_a_string_user_parameter_with_empty_units_reads_bare_numbers_as_lengths() {
    let mut d = Design::new_parametric();
    let err = d
        .add_user_parameter("a", &ValueInput::Expression("3".into()), "", "")
        .unwrap_err();
    assert_eq!(err.code().value(), 3);
    // Without a bare number there is nothing to standardize.
    let b = d
        .add_user_parameter("b", &ValueInput::Expression("true".into()), "", "")
        .unwrap();
    assert_eq!(d.parameter_value(b).unwrap(), 1.0);
}

#[test]
#[ignore = "needs differential confirmation"]
fn u_des_11_direct_design_features_have_no_model_parameters() {
    let mut d = Design::new_direct();
    d.add_feature(FeatureClass::Box, &[]).unwrap();
    assert!(d.model_parameters().is_empty());
    // They still consume parameter numbers.
    let p = d
        .add_user_parameter("p", &ValueInput::Real(1.0), "mm", "")
        .unwrap();
    assert_eq!(d.parameter_number(p), Some(6));
}

#[test]
#[ignore = "needs differential confirmation"]
fn u_des_12_the_parameter_counter_survives_a_type_switch() {
    let mut d = Design::new_parametric();
    feature(&mut d, FeatureClass::Box, &[]);
    d.set_design_type(DesignType::Direct).unwrap();
    d.set_design_type(DesignType::Parametric).unwrap();
    let e = feature(&mut d, FeatureClass::Extrude, &[]);
    let first = d.entry_parameters(e)[0];
    assert!(d.parameter_number(first).unwrap() > 5);
}

#[test]
#[ignore = "needs differential confirmation"]
fn u_des_13_body_creating_classes() {
    let component = cw_features::Component::new();
    let mut d = Design::new_parametric();
    let k = feature(&mut d, FeatureClass::Box, &[]);
    let bodies = |class| {
        DefaultComputer
            .compute(&ComputeInput {
                entry: k,
                kind: EntryKind::Feature(class),
                name: "x",
                parameters: &[],
                component: &component,
                feature: None,
            })
            .bodies
    };
    for class in [
        FeatureClass::BaseFeature,
        FeatureClass::Box,
        FeatureClass::Cylinder,
        FeatureClass::Sphere,
        FeatureClass::Torus,
        FeatureClass::Coil,
        FeatureClass::Extrude,
        FeatureClass::Revolve,
        FeatureClass::Sweep,
        FeatureClass::Loft,
        FeatureClass::Pipe,
        FeatureClass::Form,
    ] {
        assert_eq!(bodies(class), 1, "{class:?}");
    }
    for class in [
        FeatureClass::Fillet,
        FeatureClass::Hole,
        FeatureClass::Chamfer,
    ] {
        assert_eq!(bodies(class), 0, "{class:?}");
    }
}

#[test]
#[ignore = "needs differential confirmation"]
fn u_des_14_a_non_finite_parameter_reports_its_own_error_identifier() {
    let component = cw_features::Component::new();
    let mut d = Design::new_parametric();
    let k = feature(&mut d, FeatureClass::Box, &[]);
    let out = DefaultComputer.compute(&ComputeInput {
        entry: k,
        kind: EntryKind::Feature(FeatureClass::Box),
        name: "Box1",
        parameters: &[("DistanceX".to_owned(), f64::INFINITY)],
        component: &component,
        feature: None,
    });
    assert_eq!(out.statuses[0].identifier, "PARAMETER_VALUE_NOT_FINITE");
}

#[test]
#[ignore = "needs differential confirmation"]
fn u_des_15_sketch_dimensions_are_length_model_parameters() {
    let mut d = Design::new_parametric();
    let s = d.add_sketch(None).unwrap();
    let p = d.add_sketch_dimension(s, "4").unwrap();
    assert_eq!(
        d.parameter_role(p).unwrap().as_deref(),
        Some("SketchDimension")
    );
    assert_eq!(d.parameter_unit(p).unwrap(), "mm");
    assert_eq!(d.parameter_created_by(p).unwrap(), Some(s));
}

#[test]
#[ignore = "needs differential confirmation"]
fn u_des_16_new_components_are_numbered() {
    let mut d = Design::new_parametric();
    let a = d.add_occurrence(None, IDENTITY).unwrap();
    let b = d.add_occurrence(None, IDENTITY).unwrap();
    assert_eq!(d.occurrence_name(a).unwrap(), "Component1:1");
    assert_eq!(d.occurrence_name(b).unwrap(), "Component2:1");
}

#[test]
#[ignore = "needs differential confirmation"]
fn u_des_17_snapshots_are_numbered() {
    let mut d = Design::new_parametric();
    let o = d.add_occurrence(None, IDENTITY).unwrap();
    d.set_occurrence_transform(o, translation(1.0, 0.0, 0.0))
        .unwrap();
    let s = d.add_snapshot().unwrap();
    assert_eq!(d.entry_name(s).unwrap(), "Snapshot1");
}

#[test]
#[ignore = "needs differential confirmation"]
fn u_des_18_preference_defaults() {
    let p = ProductPreferences::default();
    assert!(p.is_auto_look_at_sketch());
    assert!(!p.is_3d_sketching_allowed);
    assert!(p.is_first_component_ground_to_parent);
}

#[test]
#[ignore = "needs differential confirmation"]
fn u_des_19_csv_details() {
    let dir = scratch_dir("csv-pin");
    let path = dir.join("p.csv");
    // An empty favourite is not a favourite; a renamed row's references in the file still
    // resolve by the written name (to the existing parameter).
    std::fs::write(
        &path,
        "Name,Unit,Expression,Value,Comment,Favorite\na,mm,2,,,\nb,mm,a * 3,,,\n",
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
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
#[ignore = "needs differential confirmation"]
fn u_des_20_change_events_come_before_compute_events() {
    let mut d = Design::new_parametric();
    let log = Rc::new(RefCell::new(Vec::new()));
    let sink = Rc::clone(&log);
    d.subscribe(move |e| sink.borrow_mut().push(e.clone()));
    feature(&mut d, FeatureClass::Box, &[]);
    let seen = log.borrow();
    let started = seen
        .iter()
        .position(|e| matches!(e, DesignEvent::ComputeStarted))
        .unwrap();
    assert!(
        seen[..started]
            .iter()
            .all(|e| !matches!(e, DesignEvent::EntryComputed { .. }))
    );
    assert!(matches!(
        seen.last(),
        Some(DesignEvent::TransactionCommitted { .. })
    ));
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
#[ignore = "needs differential confirmation"]
fn u_rec_2_non_feature_entries_use_the_same_compute_hooks() {
    let mut d = Design::new_parametric();
    let seen = Rc::new(RefCell::new(Vec::new()));
    d.set_computer(Box::new(Kinds(Rc::clone(&seen))));
    d.add_sketch(None).unwrap();
    d.add_occurrence(None, IDENTITY).unwrap();
    assert_eq!(*seen.borrow(), [EntryKind::Sketch, EntryKind::Occurrence]);
}

#[test]
#[ignore = "needs differential confirmation"]
fn u_rec_4_compute_minimum_does_not_roll_to_a_target() {
    let mut d = Design::new_parametric();
    let a = feature(&mut d, FeatureClass::Extrude, &["10"]);
    feature(&mut d, FeatureClass::Extrude, &["20"]);
    let d1 = d.model_parameter_by_name(Some("d1")).unwrap().unwrap();
    d.set_parameter_expression(d1, "11").unwrap();
    assert_eq!(d.marker_position().unwrap(), 2);
    assert_eq!(
        d.health_state(a).unwrap(),
        HealthState::HealthyFeatureHealthState
    );
}

#[test]
#[ignore = "needs differential confirmation"]
fn ds_u12_reorder_windows_at_group_boundaries() {
    let mut d = Design::new_parametric();
    let a = feature(&mut d, FeatureClass::Box, &[]);
    let b = feature(&mut d, FeatureClass::Box, &[]);
    let c = feature(&mut d, FeatureClass::Box, &[]);
    let e = feature(&mut d, FeatureClass::Box, &[]);
    d.add_dependency(a, c).unwrap();
    d.add_dependency(b, e).unwrap();
    let g = d.add_timeline_group(1, 2).unwrap();
    assert_eq!(item_names(&d), ["Box1", "Group1", "Box4"]);
    assert!(!d.can_reorder(g, 0).unwrap());
    assert!(d.can_reorder(g, 1).unwrap());
    assert!(d.can_reorder(g, 2).unwrap());
    assert!(!d.can_reorder(g, 3).unwrap());
    assert!(!d.can_reorder(g, -1).unwrap());
}

#[test]
#[ignore = "needs differential confirmation"]
fn ds_u43_f3d_export_layout() {
    let mut d = Design::new_parametric();
    feature(&mut d, FeatureClass::Box, &[]);
    let bytes = cw_design::document::export_f3d_bytes(&d).unwrap();
    let doc = cw_f3d::F3dDocument::open(&bytes).unwrap();
    assert!(doc.check().is_empty());
    let active = doc.active_sub_asset().unwrap();
    let design = active.design().unwrap();
    assert!(design.root("CaddywompusDesign").is_some());
    let refs = design.blob_references();
    assert_eq!(refs.len(), 1);
    assert!(refs[0].name.starts_with("CWDESIGN."));
    assert!(refs[0].name.ends_with(".json"));
}

#[test]
#[ignore = "needs differential confirmation"]
fn overlapping_groups_keep_the_first_parent() {
    let mut d = Design::new_parametric();
    let ks: Vec<EntryKey> = (0..4)
        .map(|_| feature(&mut d, FeatureClass::Box, &[]))
        .collect();
    let g1 = d.add_timeline_group(1, 2).unwrap();
    d.set_collapsed(g1, false).unwrap();
    let g2 = d.add_timeline_group(0, 3).unwrap();
    assert_eq!(d.parent_group(ks[1]).unwrap(), Some(g1));
    assert_eq!(d.parent_group(ks[0]).unwrap(), Some(g2));
    assert_eq!(d.group_count(g2).unwrap(), 4);
}

#[test]
#[ignore = "needs differential confirmation"]
fn collapsing_with_the_marker_inside_a_group() {
    let mut d = Design::new_parametric();
    let ks: Vec<EntryKey> = (0..4)
        .map(|_| feature(&mut d, FeatureClass::Box, &[]))
        .collect();
    let g = d.add_timeline_group(1, 2).unwrap();
    d.set_collapsed(g, false).unwrap();
    d.set_marker_position(2).unwrap();
    d.set_collapsed(g, true).unwrap();
    assert_eq!(d.marker_position().unwrap(), 1);
    assert!(!d.is_rolled_back(ks[1]).unwrap());
    assert!(d.is_rolled_back(ks[2]).unwrap());
}

#[test]
#[ignore = "needs differential confirmation"]
fn a_dependency_cycle_is_refused_when_recorded() {
    let mut d = Design::new_parametric();
    let a = feature(&mut d, FeatureClass::Box, &[]);
    let b = feature(&mut d, FeatureClass::Box, &[]);
    d.add_dependency(a, b).unwrap();
    assert_eq!(d.add_dependency(b, a).unwrap_err().code().value(), 3);
    assert!(d.compute_all().unwrap());
}

#[test]
#[ignore = "needs differential confirmation"]
fn visibility_and_ground_plane_are_not_undo_steps() {
    let mut d = Design::new_parametric();
    d.set_visible(VisibilityFlag::ALL[1], false).unwrap();
    d.set_ground_plane_offset(1.0).unwrap();
    assert!(d.undo_labels().is_empty());
}

#[test]
#[ignore = "needs differential confirmation"]
fn dependency_bit_meanings() {
    assert_eq!(DEP_PARAMETER, 0x0001);
    assert_eq!(DEP_GEOMETRY, 0x0002);
}
