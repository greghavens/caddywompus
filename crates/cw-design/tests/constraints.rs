//! Assembly constraint sets and constraints (design-structure.md §13).

use cw_design::assemblies::constraint::{ConstraintDefinition, ConstraintType};
use cw_design::assemblies::constraint_api::ConstraintKey;
use cw_design::construction::{ConstructionEntity, OriginItem};
use cw_design::types::{OccurrencePath, translation};
use cw_design::{ComponentKey, Design, DesignResult, ValueInput};

fn code<T: std::fmt::Debug>(r: DesignResult<T>) -> i32 {
    r.expect_err("the call should fail").code().value()
}

fn root(d: &Design) -> ComponentKey {
    d.root_component_key()
}

fn occurrence(d: &mut Design, x: f64) -> OccurrencePath {
    let r = root(d);
    d.add_new_component(r, translation(x, 0.0, 0.0))
        .expect("occurrence")
        .into()
}

/// An origin item of an occurrence's component, seen through the occurrence.
fn origin(d: &Design, o: &OccurrencePath, item: OriginItem) -> ConstructionEntity {
    let c = d.occurrence_component(o.clone()).expect("component");
    let k = d.origin_construction(c, item).expect("origin");
    ConstructionEntity::Construction(
        d.construction_create_for_assembly_context(&k, o)
            .expect("proxy"),
    )
}

/// A held first occurrence, then a free A at 0 and a grounded B at 10.
fn two(d: &mut Design) -> (OccurrencePath, OccurrencePath) {
    occurrence(d, -50.0);
    let a = occurrence(d, 0.0);
    let b = occurrence(d, 10.0);
    d.set_occurrence_grounded(b.clone(), true).expect("ground");
    (a, b)
}

fn transform(d: &Design, o: &OccurrencePath) -> [f64; 16] {
    d.occurrence_transform2(o.clone()).expect("transform")
}

fn one_align(
    d: &mut Design,
    e1: &ConstructionEntity,
    e2: &ConstructionEntity,
    offset: f64,
) -> DesignResult<cw_design::assemblies::api::AssemblyKey> {
    let mut input = d.create_constraint_set_input();
    input
        .definitions
        .add_align(Some(e1), Some(e2), Some(&ValueInput::Real(offset)))?;
    let r = root(d);
    d.add_constraint_set(r, Some(&input))
}

#[test]
fn aligning_two_origin_points_brings_the_free_occurrence_over() {
    let mut d = Design::new_parametric();
    let (a, b) = two(&mut d);
    let (pa, pb) = (
        origin(&d, &a, OriginItem::Point),
        origin(&d, &b, OriginItem::Point),
    );
    let set = one_align(&mut d, &pa, &pb, 0.0).unwrap();
    assert!((transform(&d, &a)[3] - 10.0).abs() < 1e-7);
    assert_eq!(d.assembly_name(&set).unwrap(), "Constraint 1");
    let cs: Vec<ConstraintKey> = d.constraint_set_constraints(&set).unwrap();
    assert_eq!(d.constraint_name(cs[0]).unwrap(), "Constraint 1");
    assert_eq!(d.constraint_set_primary_occurrence(&set).unwrap(), Some(a));
    assert_eq!(
        d.constraint_set_secondary_occurrences(&set).unwrap(),
        vec![b]
    );
    assert_eq!(d.constraint_sets(root(&d)).unwrap(), vec![set]);
    let view = d.constraint_definition(cs[0]).unwrap();
    assert_eq!(view.constraint_type, ConstraintType::Align);
    let p = view.value.expect("offset parameter");
    assert_eq!(d.parameter_role(p).unwrap().as_deref(), Some("Offset"));
}

#[test]
fn two_planes_align_opposed_at_the_offset_along_entity_twos_normal() {
    let mut d = Design::new_parametric();
    let (a, b) = two(&mut d);
    let (xa, xb) = (
        origin(&d, &a, OriginItem::XyPlane),
        origin(&d, &b, OriginItem::XyPlane),
    );
    one_align(&mut d, &xa, &xb, 1.0).unwrap();
    let t = transform(&d, &a);
    // A's Z now points down and its XY plane sits 1 cm above B's.
    assert!((t[10] + 1.0).abs() < 1e-7, "{t:?}");
    assert!((t[11] - 1.0).abs() < 1e-7, "{t:?}");
}

#[test]
fn refused_definitions_create_nothing() {
    let mut d = Design::new_parametric();
    let (a, b) = two(&mut d);
    let r = root(&d);
    assert_eq!(code(d.add_constraint_set(r, None)), 3);
    let empty = d.create_constraint_set_input();
    assert_eq!(code(d.add_constraint_set(r, Some(&empty))), 3);
    let (pa, pa2) = (
        origin(&d, &a, OriginItem::Point),
        origin(&d, &a, OriginItem::XyPlane),
    );
    // Both entities on one occurrence.
    assert_eq!(code(one_align(&mut d, &pa, &pa2, 0.0)), 3);
    // Two points cannot be flipped.
    let pb = origin(&d, &b, OriginItem::Point);
    let mut flipped =
        ConstraintDefinition::align(Some(&pa), Some(&pb), Some(&ValueInput::Real(0.0))).unwrap();
    flipped.flipped = true;
    let mut input = d.create_constraint_set_input();
    input
        .definitions
        .add_align(Some(&pa), Some(&pb), Some(&ValueInput::Real(0.0)))
        .unwrap();
    *input.definitions.item_mut(0).unwrap() = flipped;
    assert_eq!(code(d.add_constraint_set(r, Some(&input))), 3);
    // A bad offset expression.
    let mut input = d.create_constraint_set_input();
    input
        .definitions
        .add_align(
            Some(&pa),
            Some(&pb),
            Some(&ValueInput::expression("nonsense +")),
        )
        .unwrap();
    assert_eq!(code(d.add_constraint_set(r, Some(&input))), 3);
    assert!(d.constraint_sets(r).unwrap().is_empty());
}

#[test]
fn a_set_of_several_constraints_takes_a_set_name_and_lists_each_secondary_once() {
    let mut d = Design::new_parametric();
    let (a, b) = two(&mut d);
    let c = occurrence(&mut d, 20.0);
    d.set_occurrence_grounded(c.clone(), true).unwrap();
    let pa = origin(&d, &a, OriginItem::Point);
    let (xa, xb) = (
        origin(&d, &a, OriginItem::XAxis),
        origin(&d, &b, OriginItem::XAxis),
    );
    let za = origin(&d, &a, OriginItem::ZAxis);
    let zc = origin(&d, &c, OriginItem::ZAxis);
    let mut input = d.create_constraint_set_input();
    input
        .definitions
        .add_align(Some(&xa), Some(&xb), Some(&ValueInput::Real(0.0)))
        .unwrap();
    input
        .definitions
        .add_angle(Some(&za), Some(&zc), Some(&ValueInput::Real(0.0)))
        .unwrap();
    let r = root(&d);
    let set = d.add_constraint_set(r, Some(&input)).unwrap();
    assert!(
        d.assembly_name(&set)
            .unwrap()
            .starts_with("Constraint Set ")
    );
    let names: Vec<String> = d
        .constraint_set_constraints(&set)
        .unwrap()
        .into_iter()
        .map(|k| d.constraint_name(k).unwrap())
        .collect();
    assert_eq!(names, ["Constraint 1", "Constraint 2"]);
    assert_eq!(d.constraint_set_primary_occurrence(&set).unwrap(), Some(a));
    assert_eq!(
        d.constraint_set_secondary_occurrences(&set).unwrap(),
        vec![b, c]
    );
    let _ = pa;
}

#[test]
fn existing_constraints_refuse_value_inputs_and_unrolled_edits() {
    let mut d = Design::new_parametric();
    let (a, b) = two(&mut d);
    let (za, zb) = (
        origin(&d, &a, OriginItem::ZAxis),
        origin(&d, &b, OriginItem::ZAxis),
    );
    let mut input = d.create_constraint_set_input();
    input
        .definitions
        .add_angle(Some(&za), Some(&zb), Some(&ValueInput::Real(0.0)))
        .unwrap();
    let r = root(&d);
    let set = d.add_constraint_set(r, Some(&input)).unwrap();
    let c = d.constraint_set_constraints(&set).unwrap()[0];
    assert_eq!(code(d.set_constraint_is_flipped(c, true)), 3);
    assert_eq!(
        code(d.set_constraint_value_input(c, &ValueInput::Real(1.0))),
        3
    );
    let entry = d.assembly_timeline_object(&set).unwrap().unwrap();
    d.roll_to(entry, true).unwrap();
    assert!(d.set_constraint_is_flipped(c, true).unwrap());
    assert!(d.constraint_definition(c).unwrap().is_flipped);
    // The set's name can change without rolling back.
    d.move_to_end().unwrap();
    assert!(d.set_constraint_set_name(&set, Some("Hinge")).unwrap());
    assert_eq!(code(d.set_constraint_set_name(&set, None)), 3);
}

#[test]
fn a_direct_design_solves_a_constraint_at_once_without_an_entry() {
    let mut d = Design::new_direct();
    let (a, b) = two(&mut d);
    let (pa, pb) = (
        origin(&d, &a, OriginItem::Point),
        origin(&d, &b, OriginItem::Point),
    );
    let set = one_align(&mut d, &pa, &pb, 0.0).unwrap();
    assert!(d.assembly_timeline_object(&set).unwrap().is_none());
    assert!((transform(&d, &a)[3] - 10.0).abs() < 1e-7);
}
