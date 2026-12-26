//! The design product (design-structure.md §4): type and intent, units, object
//! visibility, the ground plane, bulk light-bulb and suppression edits, entity tokens,
//! undo labels and events.

mod common;

use std::cell::RefCell;
use std::rc::Rc;

use common::{feature, item_names};
use cw_design::types::IDENTITY;
use cw_design::units::DefaultUnitsPreferences;
use cw_design::{
    DEFAULT_NEW_DESIGN_INTENT, Design, DesignEvent, DesignIntent, DesignType, Entity, EntryKind,
    HealthState, NewDesignOptions, VisibilityFlag, last_error,
};
use cw_features::FeatureClass;
use cw_units::{DistanceUnits, MassUnits, UnitSystem};

#[test]
fn intent_writes_and_rules() {
    let mut d = Design::new_parametric();
    assert_eq!(d.design_intent(), DEFAULT_NEW_DESIGN_INTENT);
    for v in [0, 1, 1, 2, 0, 2, 1, 0] {
        assert!(d.set_design_intent(v).unwrap(), "write {v}");
        assert_eq!(d.design_intent().api_value(), v);
    }
    assert_eq!(d.set_design_intent(3).unwrap_err().code().value(), 3);
    assert_eq!(d.set_design_intent(-1).unwrap_err().code().value(), 3);
    // The current value adds no undo step.
    let n = d.undo_labels().len();
    d.set_design_intent(0).unwrap();
    assert_eq!(d.undo_labels().len(), n);
    // Modeling in assembly is only for assembly designs.
    assert_eq!(
        d.is_modeling_in_assembly_enabled()
            .unwrap_err()
            .code()
            .value(),
        3
    );
    assert_eq!(
        d.set_modeling_in_assembly_enabled(true)
            .unwrap_err()
            .code()
            .value(),
        3
    );
}

#[test]
fn part_to_assembly_keeps_modeling_with_bodies() {
    let mut d = Design::new_parametric();
    d.set_design_intent(0).unwrap();
    feature(&mut d, FeatureClass::Box, &[]);
    d.set_design_intent(1).unwrap();
    assert!(d.is_modeling_in_assembly_enabled().unwrap());
    // Without bodies, modeling starts disabled.
    let mut e = Design::new_parametric();
    e.set_design_intent(0).unwrap();
    e.set_design_intent(1).unwrap();
    assert!(!e.is_modeling_in_assembly_enabled().unwrap());
    // Hybrid to assembly: disabled even with bodies.
    let mut h = Design::new_parametric();
    feature(&mut h, FeatureClass::Box, &[]);
    h.set_design_intent(1).unwrap();
    assert!(!h.is_modeling_in_assembly_enabled().unwrap());
    // The setter records a step even for the current value.
    let n = h.undo_labels().len();
    h.set_modeling_in_assembly_enabled(false).unwrap();
    assert_eq!(h.undo_labels().len(), n + 1);
    h.set_modeling_in_assembly_enabled(true).unwrap();
    assert!(h.is_modeling_in_assembly_enabled().unwrap());
}

#[test]
fn child_components_block_the_part_intent() {
    let mut d = Design::new_parametric();
    d.add_occurrence(None, IDENTITY).unwrap();
    assert_eq!(d.set_design_intent(0).unwrap_err().code().value(), 3);
    assert_eq!(last_error().0, 3);
    d.set_design_intent(1).unwrap();
    assert_eq!(d.set_design_intent(0).unwrap_err().code().value(), 3);
}

#[test]
fn design_type_switches() {
    // Parametric to direct deletes the history but keeps the bodies.
    let mut d = Design::new_parametric();
    feature(&mut d, FeatureClass::Box, &[]);
    d.add_sketch(None).unwrap();
    d.set_design_type(DesignType::Direct).unwrap();
    assert_eq!(d.design_type(), DesignType::Direct);
    assert!(d.entries().is_empty());
    assert!(d.has_bodies());
    assert!(d.model_parameters().is_empty());
    // Back to parametric: one base feature holds the bodies.
    d.set_design_type(DesignType::Parametric).unwrap();
    assert_eq!(item_names(&d), ["Base Feature1"]);
    assert_eq!(
        d.entry_kind(d.entries()[0]),
        Some(EntryKind::Feature(FeatureClass::BaseFeature))
    );
    // An empty direct design starts an empty timeline.
    let mut e = Design::new_direct();
    e.set_design_type(DesignType::Parametric).unwrap();
    assert_eq!(e.timeline_count().unwrap(), 0);
    // Undo restores the history.
    assert!(d.undo().unwrap());
    assert_eq!(d.design_type(), DesignType::Direct);
    assert!(d.undo().unwrap());
    assert_eq!(item_names(&d), ["BoxPrimitive1", "Sketch1"]);
}

#[test]
fn occurrence_placements_bake_into_a_direct_design() {
    let mut d = Design::new_parametric();
    let o = d.add_occurrence(Some("Bracket"), IDENTITY).unwrap();
    assert_eq!(d.occurrence_name(o).unwrap(), "Bracket:1");
    let moved = cw_design::types::translation(4.0, 0.0, 0.0);
    d.set_occurrence_transform(o, moved).unwrap();
    d.set_design_type(DesignType::Direct).unwrap();
    assert_eq!(d.occurrence_transform(o).unwrap(), moved);
    assert!(!d.has_pending_snapshot());
    // A direct move is immediate.
    d.set_occurrence_transform(o, IDENTITY).unwrap();
    assert_eq!(d.occurrence_transform(o).unwrap(), IDENTITY);
}

#[test]
fn units_manager() {
    let mut d = Design::new_parametric();
    assert_eq!(d.unit_system(), UnitSystem::MillimeterGram);
    assert_eq!(d.set_unit_system(6).unwrap_err().code().value(), 3);
    assert_eq!(d.set_unit_system(-1).unwrap_err().code().value(), 3);
    // Choosing Custom before a custom system exists is two steps.
    let n = d.undo_labels().len();
    d.set_unit_system(UnitSystem::Custom.api_value()).unwrap();
    assert_eq!(d.undo_labels().len(), n + 2);
    // A display-unit change switches to Custom and keeps the other unit.
    d.set_unit_system(UnitSystem::InchOunce.api_value())
        .unwrap();
    d.set_distance_display_units(DistanceUnits::Millimeter as i32)
        .unwrap();
    assert_eq!(d.unit_system(), UnitSystem::Custom);
    assert_eq!(d.distance_display_units(), DistanceUnits::Millimeter);
    assert_eq!(d.mass_display_units(), MassUnits::Ounce);
    assert_eq!(d.set_mass_display_units(99).unwrap_err().code().value(), 3);
    // Setting the active system still runs.
    let n = d.undo_labels().len();
    d.set_unit_system(UnitSystem::Custom.api_value()).unwrap();
    assert_eq!(d.undo_labels().len(), n + 1);
}

#[test]
fn new_design_options() {
    let mut prefs = DefaultUnitsPreferences::default();
    prefs.set_default_unit_system(UnitSystem::InchOunce);
    let d = Design::new(NewDesignOptions {
        design_type: DesignType::Parametric,
        intent: DesignIntent::Part,
        units: prefs,
    });
    assert_eq!(d.unit_system(), UnitSystem::InchOunce);
    assert_eq!(d.design_intent(), DesignIntent::Part);
}

#[test]
fn visibility_and_ground_plane() {
    let mut d = Design::new_parametric();
    assert!(d.is_all_objects_visible());
    d.set_visible(VisibilityFlag::ALL[0], false).unwrap();
    assert!(!d.is_all_objects_visible());
    assert!(!d.is_visible(VisibilityFlag::ALL[0]));
    d.set_all_objects_visible(true).unwrap();
    assert!(d.is_all_objects_visible());
    d.set_adaptive_ground_plane(true).unwrap();
    d.set_ground_plane_offset(2.0).unwrap();
    d.set_ground_plane_offset(1.0).unwrap();
    assert_eq!(d.ground_plane_offset(), 3.0);
    assert!(!d.is_adaptive_ground_plane());
    // Display settings are not undo steps.
    assert!(d.undo_labels().is_empty());
    assert!(!d.undo().unwrap());
    assert_eq!(d.ground_plane_offset(), 3.0);
    // The offset is not checked: an infinite offset is stored as such.
    assert!(d.set_ground_plane_offset(f64::INFINITY).unwrap());
    assert_eq!(d.ground_plane_offset(), f64::INFINITY);
}

#[test]
fn bulk_light_bulbs() {
    let mut d = Design::new_parametric();
    let s = d.add_sketch(None).unwrap();
    let o = d.add_occurrence(None, IDENTITY).unwrap();
    let f = feature(&mut d, FeatureClass::Extrude, &[]);
    // All-or-nothing: a feature has no light bulb.
    assert_eq!(
        d.set_light_bulb_on(&[Entity::TimelineObject(s), Entity::Feature(f)], false)
            .unwrap_err()
            .code()
            .value(),
        3
    );
    assert!(d.is_light_bulb_on(Entity::TimelineObject(s)).unwrap());
    let n = d.undo_labels().len();
    d.set_light_bulb_on(&[Entity::TimelineObject(s), Entity::Occurrence(o)], false)
        .unwrap();
    assert_eq!(d.undo_labels().len(), n + 1);
    assert!(!d.is_light_bulb_on(Entity::Occurrence(o)).unwrap());
    // Nothing to change: no step.
    d.set_light_bulb_on(&[Entity::Occurrence(o)], false)
        .unwrap();
    assert_eq!(d.undo_labels().len(), n + 1);
}

#[test]
fn bulk_suppression() {
    let mut d = Design::new_parametric();
    let a = feature(&mut d, FeatureClass::Box, &[]);
    let b = feature(&mut d, FeatureClass::Box, &[]);
    let c = feature(&mut d, FeatureClass::Box, &[]);
    let o = d.add_occurrence(None, IDENTITY).unwrap();
    let g = d.add_timeline_group(1, 2).unwrap();
    d.set_suppressed(&[Entity::TimelineObject(g), Entity::Occurrence(o)], true)
        .unwrap();
    for k in [b, c] {
        assert!(d.is_suppressed(k).unwrap());
        assert_eq!(
            d.health_state(k).unwrap(),
            HealthState::SuppressedFeatureHealthState
        );
    }
    assert!(!d.is_suppressed(a).unwrap());
    assert_eq!(
        d.health_state(g).unwrap(),
        HealthState::UnknownFeatureHealthState
    );
    d.set_suppressed(&[Entity::Feature(b)], false).unwrap();
    assert_eq!(
        d.health_state(b).unwrap(),
        HealthState::HealthyFeatureHealthState
    );
    let p = d.all_parameters()[0];
    assert_eq!(
        d.set_suppressed(&[Entity::Parameter(p)], true)
            .unwrap_err()
            .code()
            .value(),
        3
    );
    let mut direct = Design::new_direct();
    assert_eq!(
        direct.set_suppressed(&[], true).unwrap_err().code().value(),
        3
    );
}

#[test]
fn entity_tokens() {
    let mut d = Design::new_parametric();
    let a = feature(&mut d, FeatureClass::Box, &[]);
    let token = d.entity_token(a).unwrap();
    assert_eq!(d.find_entity_by_token(Some(&token)).unwrap(), vec![a]);
    assert!(d.find_entity_by_token(Some("nothing")).unwrap().is_empty());
    assert_eq!(
        d.find_entity_by_token(Some("")).unwrap_err().code().value(),
        3
    );
    assert_eq!(d.find_entity_by_token(None).unwrap_err().code().value(), 3);
}

#[test]
fn events_in_delivery_order() {
    let mut d = Design::new_parametric();
    let log = Rc::new(RefCell::new(Vec::new()));
    let sink = Rc::clone(&log);
    let id = d.subscribe(move |e| sink.borrow_mut().push(e.clone()));
    let a = feature(&mut d, FeatureClass::Extrude, &["10"]);
    {
        let seen = log.borrow();
        assert!(matches!(seen[0], DesignEvent::EntryAdded { entry, .. } if entry == a));
        assert!(matches!(seen[1], DesignEvent::ParameterAdded { .. }));
        assert!(matches!(
            seen[3],
            DesignEvent::MarkerMoved { from: 0, to: 1 }
        ));
        assert!(matches!(seen[4], DesignEvent::ComputeStarted));
        assert!(matches!(seen[5], DesignEvent::EntryComputed { entry, .. } if entry == a));
        assert!(matches!(seen[6], DesignEvent::ComputeFinished));
        assert!(
            matches!(&seen[7], DesignEvent::TransactionCommitted { label } if label == "create Extrude")
        );
        assert_eq!(seen.len(), 8);
    }
    log.borrow_mut().clear();
    d.undo().unwrap();
    assert_eq!(
        *log.borrow(),
        vec![DesignEvent::Undone {
            label: "create Extrude".into()
        }]
    );
    assert!(d.unsubscribe(id));
    assert!(!d.unsubscribe(id));
    d.redo().unwrap();
    assert_eq!(log.borrow().len(), 1);
}

#[test]
fn a_failed_request_leaves_nothing_behind() {
    let mut d = Design::new_parametric();
    feature(&mut d, FeatureClass::Extrude, &["10"]);
    let n = d.history().len();
    assert_eq!(
        d.add_feature(FeatureClass::Extrude, &["1 kg"])
            .unwrap_err()
            .code()
            .value(),
        3
    );
    assert_eq!(d.history().len(), n);
    assert_eq!(item_names(&d), ["Extrude1"]);
    // The counter did not advance either: the next feature gets d3.
    let b = feature(&mut d, FeatureClass::Extrude, &[]);
    assert_eq!(d.parameter_name(d.entry_parameters(b)[0]).unwrap(), "d3");
}

#[test]
fn a_transaction_group_is_one_undo_step_and_an_abort_withdraws_it() {
    let mut d = Design::new_parametric();
    let base = d.undo_labels().len();
    d.begin_transaction("Group");
    d.add_sketch(None).unwrap();
    feature(&mut d, FeatureClass::Box, &["1 cm", "1 cm", "1 cm"]);
    assert!(d.commit_transaction());
    assert_eq!(d.undo_labels().len(), base + 1);
    assert_eq!(d.undo_labels().last().map(String::as_str), Some("Group"));
    assert_eq!(item_names(&d), ["Sketch1", "BoxPrimitive1"]);
    assert!(d.undo().unwrap());
    assert!(item_names(&d).is_empty());
    assert!(d.redo().unwrap());
    assert_eq!(item_names(&d), ["Sketch1", "BoxPrimitive1"]);

    // An aborted group leaves the design and the redo history as they were.
    assert!(d.undo().unwrap());
    d.begin_transaction("Aborted");
    d.add_sketch(None).unwrap();
    assert!(d.abort_transaction().unwrap());
    assert!(item_names(&d).is_empty());
    assert!(d.redo().unwrap());
    assert_eq!(item_names(&d), ["Sketch1", "BoxPrimitive1"]);
}
