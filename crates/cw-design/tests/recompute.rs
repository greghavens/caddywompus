//! The recompute engine: edit propagation, dependency order, compute-all, health and
//! the pluggable compute.

mod common;

use std::cell::RefCell;
use std::rc::Rc;

use common::feature;
use cw_design::health::ComputeStatus;
use cw_design::recompute::{DEP_INPUT, supported_dependencies};
use cw_design::{
    ComputeInput, ComputeOutput, DefaultComputer, Design, EntryKey, FeatureComputer, HealthState,
};
use cw_features::FeatureClass;

fn count(d: &Design, k: EntryKey) -> u64 {
    d.computed_values(k).map_or(0, |v| v.1)
}

#[test]
fn an_edit_recomputes_only_what_depends_on_it() {
    let mut d = Design::new_parametric();
    let a = feature(&mut d, FeatureClass::Extrude, &["10"]);
    let b = feature(&mut d, FeatureClass::Extrude, &["d1 + 1 mm"]);
    let c = feature(&mut d, FeatureClass::Extrude, &["30"]);
    let e = feature(&mut d, FeatureClass::Fillet, &[]);
    d.add_dependency(b, e).unwrap();
    let before = [count(&d, a), count(&d, b), count(&d, c), count(&d, e)];
    // d1 feeds a; a's parameter feeds b; b feeds e through a recorded dependency.
    let d1 = d.model_parameter_by_name(Some("d1")).unwrap().unwrap();
    d.set_parameter_expression(d1, "12").unwrap();
    let after = [count(&d, a), count(&d, b), count(&d, c), count(&d, e)];
    assert_eq!(
        after,
        [before[0] + 1, before[1] + 1, before[2], before[3] + 1]
    );
}

#[test]
fn dependency_bits_outside_the_propagation_mask_do_not_propagate() {
    let mut d = Design::new_parametric();
    let a = feature(&mut d, FeatureClass::Extrude, &["10"]);
    let b = feature(&mut d, FeatureClass::Fillet, &[]);
    let mask = supported_dependencies(6);
    assert_eq!(0x1000 & mask, 0);
    d.add_dependency_with_bits(a, b, 0x1000).unwrap();
    let nb = count(&d, b);
    let d1 = d.model_parameter_by_name(Some("d1")).unwrap().unwrap();
    d.set_parameter_expression(d1, "11").unwrap();
    assert_eq!(count(&d, b), nb);
    // The same pair with the default bit propagates.
    let c = feature(&mut d, FeatureClass::Fillet, &[]);
    d.add_dependency_with_bits(a, c, DEP_INPUT).unwrap();
    let nc = count(&d, c);
    d.set_parameter_expression(d1, "12").unwrap();
    assert_eq!(count(&d, c), nc + 1);
    // Zero bits and cycles are refused.
    assert_eq!(
        d.add_dependency_with_bits(a, b, 0)
            .unwrap_err()
            .code()
            .value(),
        3
    );
    assert_eq!(d.add_dependency(c, a).unwrap_err().code().value(), 3);
    assert_eq!(d.add_dependency(a, a).unwrap_err().code().value(), 3);
}

/// Records the compute order and fails entries named in `fail`.
#[derive(Debug, Default)]
struct Recorder {
    order: Rc<RefCell<Vec<String>>>,
    fail: Vec<String>,
}

impl FeatureComputer for Recorder {
    fn compute(&mut self, input: &ComputeInput<'_>) -> ComputeOutput {
        self.order.borrow_mut().push(input.name.to_owned());
        let mut out = ComputeOutput::default();
        if self.fail.iter().any(|f| f == input.name) {
            out.statuses
                .push(ComputeStatus::error("EXTRUDE_ZERO_DISTANCE_ERROR"));
        } else if input.name.starts_with("Fillet") {
            out.statuses
                .push(ComputeStatus::warning("GenericModelingError"));
        }
        out
    }

    fn pre_compute(&mut self, _entry: EntryKey) {
        self.order.borrow_mut().push("pre".into());
    }

    fn post_compute(&mut self, _entry: EntryKey, _output: &ComputeOutput) {
        self.order.borrow_mut().push("post".into());
    }
}

#[test]
fn compute_all_runs_in_dependency_order_with_hooks_and_reports_health() {
    let mut d = Design::new_parametric();
    let a = feature(&mut d, FeatureClass::Extrude, &["10"]);
    let f = feature(&mut d, FeatureClass::Fillet, &[]);
    let b = feature(&mut d, FeatureClass::Extrude, &["20"]);
    d.add_dependency(a, f).unwrap();
    let order = Rc::new(RefCell::new(Vec::new()));
    d.set_computer(Box::new(Recorder {
        order: Rc::clone(&order),
        fail: vec!["Extrude2".into()],
    }));
    order.borrow_mut().clear();
    assert!(d.compute_all().unwrap(), "completion, whatever the health");
    assert_eq!(
        *order.borrow(),
        [
            "pre", "Extrude1", "post", "pre", "Fillet1", "post", "pre", "Extrude2", "post"
        ]
    );
    assert_eq!(
        d.health_state(a).unwrap(),
        HealthState::HealthyFeatureHealthState
    );
    assert_eq!(
        d.health_state(f).unwrap(),
        HealthState::WarningFeatureHealthState
    );
    assert_eq!(
        d.health_state(b).unwrap(),
        HealthState::ErrorFeatureHealthState
    );
    assert!(!d.error_or_warning_message(b).unwrap().is_empty());
    assert!(!d.error_or_warning_message(f).unwrap().is_empty());
    assert_eq!(d.error_or_warning_message(a).unwrap(), "");
    // Rolled-back entries are not computed.
    d.roll_to(b, true).unwrap();
    order.borrow_mut().clear();
    d.compute_all().unwrap();
    assert!(!order.borrow().iter().any(|n| n == "Extrude2"));
    assert_eq!(
        d.health_state(b).unwrap(),
        HealthState::RolledBackFeatureHealthState
    );
}

#[test]
fn reorder_changes_the_compute_order_within_dependencies() {
    let mut d = Design::new_parametric();
    let _a = feature(&mut d, FeatureClass::Extrude, &["10"]);
    let b = feature(&mut d, FeatureClass::Extrude, &["20"]);
    let order = Rc::new(RefCell::new(Vec::new()));
    d.set_computer(Box::new(Recorder {
        order: Rc::clone(&order),
        fail: Vec::new(),
    }));
    d.reorder(b, 0).unwrap();
    order.borrow_mut().clear();
    d.compute_all().unwrap();
    let names: Vec<String> = order
        .borrow()
        .iter()
        .filter(|n| !matches!(n.as_str(), "pre" | "post"))
        .cloned()
        .collect();
    assert_eq!(names, ["Extrude2", "Extrude1"]);
}

#[test]
fn the_default_compute_reports_bodies_by_class_and_held_bodies() {
    let mut d = Design::new_parametric();
    let a = feature(&mut d, FeatureClass::Box, &[]);
    let component = cw_features::Component::new();
    let values = [("AlongDistance".to_owned(), 1.0)];
    let input = ComputeInput {
        entry: a,
        kind: cw_design::EntryKind::Feature(FeatureClass::Extrude),
        name: "Extrude1",
        parameters: &values,
        component: &component,
        feature: None,
        held_bodies: 0,
        lost_references: &[],
    };
    let bodies = |class| {
        DefaultComputer
            .compute(&ComputeInput {
                kind: cw_design::EntryKind::Feature(class),
                ..input
            })
            .bodies
    };
    for class in [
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
        FeatureClass::Thicken,
        FeatureClass::BoundaryFill,
        FeatureClass::Patch,
        FeatureClass::Offset,
        FeatureClass::CopyPasteBodies,
    ] {
        assert_eq!(bodies(class), 1, "{class:?}");
    }
    for class in [
        FeatureClass::Fillet,
        FeatureClass::Hole,
        FeatureClass::Chamfer,
        FeatureClass::Draft,
        FeatureClass::Thread,
        FeatureClass::OffsetFaces,
        FeatureClass::ReplaceFace,
        FeatureClass::DeleteFace,
        FeatureClass::ReverseNormal,
        FeatureClass::BaseFeature,
    ] {
        assert_eq!(bodies(class), 0, "{class:?}");
    }
    // A base feature reports the bodies it holds; no status either way.
    let out = DefaultComputer.compute(&ComputeInput {
        kind: cw_design::EntryKind::Feature(FeatureClass::BaseFeature),
        held_bodies: 3,
        ..input
    });
    assert_eq!(out.bodies, 3);
    assert!(out.statuses.is_empty());
    // A non-feature entry adds no body.
    let out = DefaultComputer.compute(&ComputeInput {
        kind: cw_design::EntryKind::Sketch,
        ..input
    });
    assert_eq!(out.bodies, 0);
}

#[test]
fn suppression_skips_the_compute_and_unsuppression_recomputes() {
    let mut d = Design::new_parametric();
    let a = feature(&mut d, FeatureClass::Extrude, &["10"]);
    let n = count(&d, a);
    d.set_entry_suppressed(a, true).unwrap();
    assert_eq!(count(&d, a), n);
    let d1 = d.model_parameter_by_name(Some("d1")).unwrap().unwrap();
    d.set_parameter_expression(d1, "11").unwrap();
    assert_eq!(count(&d, a), n);
    d.set_entry_suppressed(a, false).unwrap();
    assert_eq!(count(&d, a), n + 1);
    assert!(
        !d.has_bodies() || d.health_state(a).unwrap() == HealthState::HealthyFeatureHealthState
    );
}

#[test]
fn a_direct_design_skips_compute_all() {
    let mut d = Design::new_direct();
    assert!(d.compute_all().unwrap());
}

#[test]
fn compute_times_feed_the_estimate_and_the_last_computed_list() {
    let mut d = Design::new_parametric();
    let a = feature(&mut d, FeatureClass::Extrude, &["10"]);
    let b = feature(&mut d, FeatureClass::Extrude, &["20"]);
    assert!(d.compute_all().unwrap());
    assert_eq!(d.last_computed_entries(), vec![a, b]);
    let ta = d.entry_compute_time(a).unwrap().unwrap();
    let tb = d.entry_compute_time(b).unwrap().unwrap();
    // One cluster: the root component's entries, at least 0.0001 s.
    let (serial, parallel) = d.compute_time_in_theory(8).unwrap();
    assert!((serial - (ta + tb).max(0.0001)).abs() < 1e-12);
    assert_eq!(serial, parallel);
    assert_eq!(d.compute_time_in_theory(1), Some((serial, serial)));
    // A committed edit recomputes at once, so nothing stays flagged.
    assert!(d.edited_nodes().is_empty());
    assert!(d.sort_is_current());
    d.compute_minimum().unwrap();
    assert!(d.last_computed_entries().is_empty());
    d.set_compute_earliest_for_project_face(true);
    assert!(d.compute_earliest_for_project_face());
}
