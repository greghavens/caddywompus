//! Components, occurrences and browser groups (design-structure.md §7-§9).

mod common;

use common::{feature, item_names, scratch_dir};
use cw_design::types::{IDENTITY, translation};
use cw_design::{
    Color, ComponentFolder, ComponentKey, Design, DesignResult, Document, Entity, GroupCollection,
    GroupFamily, GroupItem, InsertMode, NewComponentKind, OccurrenceKey, OccurrencePath, Transform,
};
use cw_features::FeatureClass;

fn code<T: std::fmt::Debug>(r: DesignResult<T>) -> i32 {
    r.expect_err("the call should fail").code().value()
}

fn add(d: &mut Design, parent: ComponentKey) -> OccurrenceKey {
    d.add_new_component(parent, IDENTITY)
        .expect("new component")
}

fn comp(d: &Design, o: impl Into<OccurrencePath>) -> ComponentKey {
    d.occurrence_component(o).expect("component")
}

fn name(d: &Design, c: ComponentKey) -> String {
    d.component_name(c).expect("name")
}

fn close(a: &Transform, b: &Transform) -> bool {
    a.iter().zip(b).all(|(x, y)| (x - y).abs() < 1e-9)
}

fn rot_z90() -> Transform {
    [
        0.0, -1.0, 0.0, 0.0, //
        1.0, 0.0, 0.0, 0.0, //
        0.0, 0.0, 1.0, 0.0, //
        0.0, 0.0, 0.0, 1.0,
    ]
}

// ======================================================================= naming

#[test]
fn default_names_count_up_and_undo_reuses_the_number() {
    let mut d = Design::new_parametric();
    let root = d.root_component_key();
    let a = add(&mut d, root);
    let b = add(&mut d, root);
    assert_eq!(name(&d, comp(&d, a)), "Component1");
    assert_eq!(name(&d, comp(&d, b)), "Component2");
    assert_eq!(d.occurrence_name(b).unwrap(), "Component2:1");
    // Deleting never lowers the counter.
    d.delete_occurrence(a).unwrap();
    let c = add(&mut d, root);
    assert_eq!(name(&d, comp(&d, c)), "Component3");
    // Undoing a creation rolls the counter back.
    d.undo().unwrap();
    let c = add(&mut d, root);
    assert_eq!(name(&d, comp(&d, c)), "Component3");
}

#[test]
fn a_clashing_default_name_takes_a_suffix() {
    let mut d = Design::new_parametric();
    let root = d.root_component_key();
    let occ: Vec<_> = (0..4).map(|_| add(&mut d, root)).collect();
    d.set_component_name(comp(&d, occ[1]), "Component5")
        .unwrap();
    let fifth = add(&mut d, root);
    assert_eq!(name(&d, comp(&d, fifth)), "Component5 (1)");
    let sixth = add(&mut d, root);
    assert_eq!(name(&d, comp(&d, sixth)), "Component6");
}

#[test]
fn renaming_checks_and_makes_names_unique() {
    let mut d = Design::new_parametric();
    let root = d.root_component_key();
    let a = add(&mut d, root);
    let b = add(&mut d, root);
    let (ca, cb) = (comp(&d, a), comp(&d, b));
    assert_eq!(code(d.set_component_name(root, "x")), 3);
    assert_eq!(code(d.set_component_name(ca, "")), 3);
    d.set_component_name(ca, "Component2").unwrap();
    assert_eq!(name(&d, ca), "Component2 (1)");
    assert_eq!(d.occurrence_name(a).unwrap(), "Component2 (1):1");
    // The comparison is exact.
    d.set_component_name(cb, "component2 (1)").unwrap();
    assert_eq!(name(&d, cb), "component2 (1)");
    // The own name changes nothing and adds no undo step.
    let steps = d.undo_labels().len();
    d.set_component_name(cb, "component2 (1)").unwrap();
    assert_eq!(d.undo_labels().len(), steps);
    // Spaces only are accepted; renaming makes no timeline entry.
    let count = d.timeline_count().unwrap();
    d.set_component_name(cb, "   ").unwrap();
    assert_eq!(name(&d, cb), "   ");
    assert_eq!(d.timeline_count().unwrap(), count);
}

#[test]
fn the_root_is_named_after_its_file() {
    let mut d = Design::new_parametric();
    assert_eq!(name(&d, d.root_component_key()), "Unsaved design");
    let root = d.root_component_key();
    add(&mut d, root);
    let dir = scratch_dir("root-name");
    let mut doc = Document::new(d);
    doc.save_as(&dir.join("Bracket v3.c3d"), "first").unwrap();
    let root = doc.design().root_component_key();
    assert_eq!(name(doc.design(), root), "Bracket");
    assert_eq!(doc.design().component_part_number(root).unwrap(), "Bracket");
    drop(doc);
    let reopened = Document::open(&dir.join("Bracket v3.c3d")).unwrap();
    let root = reopened.design().root_component_key();
    assert_eq!(name(reopened.design(), root), "Bracket");
}

#[test]
fn part_numbers_follow_the_name_until_set() {
    let mut d = Design::new_parametric();
    let root = d.root_component_key();
    let o = add(&mut d, root);
    let c = comp(&d, o);
    assert_eq!(d.component_part_number(c).unwrap(), "Component1");
    d.set_component_name(c, "Bolt").unwrap();
    assert_eq!(d.component_part_number(c).unwrap(), "Bolt");
    // An empty part number is stored and no longer follows the name.
    d.set_component_part_number(c, "").unwrap();
    d.set_component_name(c, "Nut").unwrap();
    assert_eq!(d.component_part_number(c).unwrap(), "");
    // Every set is an undo step, even with the same value.
    let steps = d.undo_labels().len();
    d.set_component_part_number(c, "").unwrap();
    assert_eq!(d.undo_labels().len(), steps + 1);
    assert_eq!(d.component_description(c).unwrap(), "");
    d.set_component_description(c, "hex").unwrap();
    assert_eq!(d.component_description(c).unwrap(), "hex");
    d.set_component_name(c, "Washer").unwrap();
    assert_eq!(d.component_description(c).unwrap(), "hex");
}

// ======================================================================= ids and colours

fn is_uuid(s: &str) -> bool {
    let parts: Vec<&str> = s.split('-').collect();
    parts.iter().map(|p| p.len()).collect::<Vec<_>>() == [8, 4, 4, 4, 12]
        && s.chars()
            .all(|c| c == '-' || c.is_ascii_digit() || ('a'..='f').contains(&c))
}

#[test]
fn ids_survive_edits_and_revisions_change_with_them() {
    let mut d = Design::new_parametric();
    let root = d.root_component_key();
    let a = add(&mut d, root);
    let c = comp(&d, a);
    let id = d.component_id(c).unwrap();
    assert!(is_uuid(&id), "{id}");
    let rev = d.component_revision_id(c).unwrap();
    assert!(is_uuid(&rev), "{rev}");
    d.set_component_name(c, "Plate").unwrap();
    let rev2 = d.component_revision_id(c).unwrap();
    assert_ne!(rev, rev2);
    assert_eq!(d.component_id(c).unwrap(), id);
    d.undo().unwrap();
    assert_eq!(d.component_revision_id(c).unwrap(), rev);
    // A different change after the undo gives yet another revision.
    d.set_component_description(c, "x").unwrap();
    let rev3 = d.component_revision_id(c).unwrap();
    assert_ne!(rev3, rev);
    assert_ne!(rev3, rev2);
    assert_eq!(d.component_by_id(&id), Some(c));
    // A new instance shares the component; a copy has its own id.
    let b = d.add_existing_component(root, c, IDENTITY).unwrap();
    assert_eq!(comp(&d, b), c);
    let copy = d.add_new_component_copy(root, c, IDENTITY).unwrap();
    let cc = comp(&d, copy);
    assert_ne!(cc, c);
    assert_ne!(d.component_id(cc).unwrap(), id);
}

#[test]
fn colours_are_shared_by_instances_and_set_explicitly() {
    let mut d = Design::new_parametric();
    let root = d.root_component_key();
    let a = add(&mut d, root);
    let c = comp(&d, a);
    let colour = d.component_color(c).unwrap();
    assert!(cw_design::components::COLOR_CYCLE.contains(&colour));
    let own = Color::rgb(1, 2, 3);
    d.set_component_color(c, Some(own)).unwrap();
    assert_eq!(d.component_color(c).unwrap(), own);
    d.set_component_color(c, None).unwrap();
    let cycled = d.component_color(c).unwrap();
    assert_ne!(cycled, own);
    assert!(cw_design::components::COLOR_CYCLE.contains(&cycled));
    // The root, created without a colour, takes one when first asked and keeps it.
    let r = d.component_color(root).unwrap();
    assert_eq!(d.component_color(root).unwrap(), r);
}

#[test]
fn opacity_is_single_precision_and_unclamped() {
    let mut d = Design::new_parametric();
    let root = d.root_component_key();
    let o = add(&mut d, root);
    let c = comp(&d, o);
    d.set_component_opacity(c, 0.3).unwrap();
    assert_eq!(d.component_opacity(c).unwrap(), f64::from(0.3_f32));
    d.set_component_opacity(c, 1.5).unwrap();
    assert_eq!(d.component_opacity(c).unwrap(), 1.5);
    d.set_component_opacity(root, -0.2).unwrap();
    assert_eq!(d.component_opacity(root).unwrap(), f64::from(-0.2_f32));
}

#[test]
fn folder_bulbs_are_per_component_and_skip_unchanged_values() {
    let mut d = Design::new_parametric();
    let root = d.root_component_key();
    let o = add(&mut d, root);
    let c = comp(&d, o);
    for f in ComponentFolder::ALL {
        assert!(d.component_folder_light_bulb(c, f).unwrap());
    }
    let steps = d.undo_labels().len();
    let count = d.timeline_count().unwrap();
    d.set_component_folder_light_bulb(c, ComponentFolder::Bodies, false)
        .unwrap();
    assert_eq!(d.undo_labels().len(), steps + 1);
    d.set_component_folder_light_bulb(c, ComponentFolder::Bodies, false)
        .unwrap();
    assert_eq!(d.undo_labels().len(), steps + 1);
    assert_eq!(d.timeline_count().unwrap(), count);
    assert!(
        !d.component_folder_light_bulb(c, ComponentFolder::Bodies)
            .unwrap()
    );
    assert!(
        d.component_folder_light_bulb(root, ComponentFolder::Bodies)
            .unwrap()
    );
}

// ======================================================================= instances

#[test]
fn instance_numbers_only_go_up() {
    let mut d = Design::new_parametric();
    let root = d.root_component_key();
    let a = add(&mut d, root);
    let c = comp(&d, a);
    let b = d.add_existing_component(root, c, IDENTITY).unwrap();
    assert_eq!(d.occurrence_name(b).unwrap(), "Component1:2");
    d.delete_occurrence(a).unwrap();
    let e = d.add_existing_component(root, c, IDENTITY).unwrap();
    assert_eq!(d.occurrence_name(e).unwrap(), "Component1:3");
    // Undoing the creation gives the number back.
    d.undo().unwrap();
    let e = d.add_existing_component(root, c, IDENTITY).unwrap();
    assert_eq!(d.occurrence_name(e).unwrap(), "Component1:3");
    // Deleting the last occurrence deletes the component.
    d.delete_occurrence(b).unwrap();
    d.delete_occurrence(e).unwrap();
    assert_eq!(code(d.component_name(c)), 2);
    assert_eq!(d.all_components(), vec![root]);
}

#[test]
fn deleting_the_last_occurrence_takes_the_components_entries() {
    let mut d = Design::new_parametric();
    let root = d.root_component_key();
    let a = add(&mut d, root);
    let c = comp(&d, a);
    d.activate_occurrence(a).unwrap();
    feature(&mut d, FeatureClass::Box, &[]);
    d.add_sketch(None).unwrap();
    d.activate_root_component().unwrap();
    assert_eq!(d.timeline_count().unwrap(), 3);
    assert_eq!(d.component_bodies(c).unwrap().len(), 1);
    // A second instance keeps the component and its entries.
    let b = d.add_existing_component(root, c, IDENTITY).unwrap();
    assert_eq!(d.timeline_count().unwrap(), 4);
    d.delete_occurrence(b).unwrap();
    assert_eq!(d.timeline_count().unwrap(), 3);
    let steps = d.undo_labels().len();
    d.delete_occurrence(a).unwrap();
    assert_eq!(d.undo_labels().len(), steps + 1);
    assert_eq!(d.timeline_count().unwrap(), 0);
    d.undo().unwrap();
    assert_eq!(d.timeline_count().unwrap(), 3);
    assert_eq!(name(&d, c), "Component1");
}

#[test]
fn deleting_a_proxy_deletes_the_native_occurrence() {
    let mut d = Design::new_parametric();
    let root = d.root_component_key();
    let a = add(&mut d, root);
    let ca = comp(&d, a);
    let a2 = d.add_existing_component(root, ca, IDENTITY).unwrap();
    let b = add(&mut d, ca);
    let p = d.create_occurrence_for_assembly_context(b, a).unwrap();
    d.delete_occurrence(p).unwrap();
    assert!(d.occurrence_child_occurrences(a2).unwrap().is_empty());
    assert!(d.occurrence_child_occurrences(a).unwrap().is_empty());
}

#[test]
fn deleting_in_a_direct_design_makes_no_entry() {
    let mut d = Design::new_direct();
    let root = d.root_component_key();
    let a = add(&mut d, root);
    let c = comp(&d, a);
    d.delete_occurrence(a).unwrap();
    assert_eq!(code(d.component_name(c)), 2);
}

// ======================================================================= creation

#[test]
fn creation_refuses_bad_components_and_placements() {
    let mut d = Design::new_parametric();
    let root = d.root_component_key();
    let a = add(&mut d, root);
    let ca = comp(&d, a);
    let b = add(&mut d, ca);
    let cb = comp(&d, b);
    let mut scaled = IDENTITY;
    scaled[0] = 2.0;
    assert_eq!(code(d.add_new_component(root, scaled)), 3);
    assert_eq!(code(d.add_existing_component(root, root, IDENTITY)), 3);
    assert_eq!(code(d.add_existing_component(root, ca, scaled)), 3);
    assert_eq!(code(d.add_existing_component(ca, ca, IDENTITY)), 3);
    assert_eq!(code(d.add_new_component_copy(ca, ca, IDENTITY)), 3);
    // A component cannot hold one of its ancestors.
    assert_eq!(code(d.add_existing_component(cb, ca, IDENTITY)), 3);
    let other = Design::new_parametric();
    assert_eq!(
        code(d.add_existing_component(root, other.root_component_key(), IDENTITY)),
        3
    );
}

#[test]
fn a_part_design_holds_no_other_components() {
    let mut d = Design::new_parametric();
    d.set_design_intent(0).unwrap();
    let root = d.root_component_key();
    assert_eq!(code(d.add_new_component(root, IDENTITY)), 3);
    assert_eq!(code(d.add_new_sheet_metal_component(root, IDENTITY)), 3);
    d.set_design_intent(1).unwrap();
    let o = d.add_new_sheet_metal_component(root, IDENTITY).unwrap();
    assert_eq!(
        d.component_kind(comp(&d, o)).unwrap(),
        NewComponentKind::SheetMetal
    );
}

#[test]
fn occurrences_of_a_sub_component_are_native_and_shared_by_its_instances() {
    let mut d = Design::new_parametric();
    let root = d.root_component_key();
    let a = add(&mut d, root);
    let ca = comp(&d, a);
    let a2 = d.add_existing_component(root, ca, IDENTITY).unwrap();
    let b = add(&mut d, ca);
    assert_eq!(d.component_occurrences(ca).unwrap(), vec![b]);
    for parent in [a, a2] {
        let kids = d.occurrence_child_occurrences(parent).unwrap();
        assert_eq!(kids.len(), 1);
        assert_eq!(kids[0].leaf(), b);
    }
    // Every path in the root's context, depth first.
    let all = d.component_all_occurrences(root).unwrap();
    assert_eq!(all.len(), 4);
    let of_b = d
        .component_all_occurrences_by_component(root, comp(&d, b))
        .unwrap();
    assert_eq!(of_b.len(), 2);
    assert_eq!(
        d.component_occurrences_by_component(root, ca).unwrap(),
        vec![a, a2]
    );
}

#[test]
fn paste_new_names_copies_and_copies_the_tree() {
    let mut d = Design::new_parametric();
    let root = d.root_component_key();
    let a = add(&mut d, root);
    let ca = comp(&d, a);
    let b = add(&mut d, ca);
    d.set_component_name(ca, "Foo").unwrap();
    let c1 = d.add_new_component_copy(root, ca, IDENTITY).unwrap();
    assert_eq!(name(&d, comp(&d, c1)), "Foo (1)");
    assert_eq!(d.occurrence_name(c1).unwrap(), "Foo (1):1");
    let c2 = d.add_new_component_copy(root, ca, IDENTITY).unwrap();
    assert_eq!(name(&d, comp(&d, c2)), "Foo (2)");
    // The child is an independent copy.
    let kids = d.occurrence_child_occurrences(c1).unwrap();
    assert_eq!(kids.len(), 1);
    assert_ne!(comp(&d, kids[0].clone()), comp(&d, b));
    // A default-named source gives the next default name.
    let cb = comp(&d, b);
    let c3 = d.add_new_component_copy(root, cb, IDENTITY).unwrap();
    assert!(name(&d, comp(&d, c3)).starts_with("Component"));
    assert_ne!(name(&d, comp(&d, c3)), name(&d, cb));
    // A placement other than the identity is a second undo step.
    let steps = d.undo_labels().len();
    let c4 = d
        .add_new_component_copy(root, ca, translation(1.0, 0.0, 0.0))
        .unwrap();
    assert_eq!(d.undo_labels().len(), steps + 2);
    assert!(close(
        &d.occurrence_transform2(c4).unwrap(),
        &translation(1.0, 0.0, 0.0)
    ));
}

#[test]
fn external_components_are_written_on_save() {
    let dir = scratch_dir("external");
    let mut d = Design::new_parametric();
    let root = d.root_component_key();
    assert_eq!(
        code(d.add_new_external_component(root, "", &dir, IDENTITY, false)),
        3
    );
    assert_eq!(
        code(d.add_new_external_component(root, "Ext", &dir.join("missing"), IDENTITY, false)),
        2
    );
    let count = d.timeline_count().unwrap();
    let o = d
        .add_new_external_component(root, "Ext", &dir, IDENTITY, false)
        .unwrap();
    assert_eq!(d.timeline_count().unwrap(), count + 1);
    assert_eq!(name(&d, comp(&d, o)), "Ext");
    d.activate_occurrence(o).unwrap();
    feature(&mut d, FeatureClass::Box, &[]);
    let mut doc = Document::new(d);
    doc.save_as(&dir.join("main.c3d"), "save").unwrap();
    let ext = Document::open(&dir.join("Ext.c3d")).unwrap();
    assert_eq!(name(ext.design(), ext.design().root_component_key()), "Ext");
    assert_eq!(
        ext.design()
            .component_bodies(ext.design().root_component_key())
            .unwrap()
            .len(),
        1
    );
}

#[test]
fn inserting_a_design_embeds_or_references_it() {
    let dir = scratch_dir("insert");
    let mut src = Design::new_parametric();
    feature(&mut src, FeatureClass::Box, &[]);
    let sroot = src.root_component_key();
    add(&mut src, sroot);
    let path = dir.join("Bracket v2.c3d");
    Document::new(src).save_as(&path, "v").unwrap();

    let mut d = Design::new_parametric();
    let root = d.root_component_key();
    let count = d.timeline_count().unwrap();
    let e = d
        .add_by_insert(root, &path, IDENTITY, InsertMode::Embedded)
        .unwrap();
    let ce = comp(&d, e);
    assert_eq!(name(&d, ce), "Bracket");
    assert_eq!(d.component_bodies(ce).unwrap().len(), 1);
    assert_eq!(d.occurrence_child_occurrences(e).unwrap().len(), 1);
    assert!(d.timeline_count().unwrap() > count + 1);
    d.set_component_name(ce, "Mine").unwrap();

    let r = d
        .add_by_insert(root, &path, IDENTITY, InsertMode::Referenced)
        .unwrap();
    let cr = comp(&d, r);
    assert!(d.occurrence_is_referenced(r).unwrap());
    assert_eq!(d.component_bodies(cr).unwrap().len(), 1);
    assert_eq!(code(d.set_component_name(cr, "x")), 3);
    assert_eq!(code(d.add_new_component(cr, IDENTITY)), 3);
    assert_eq!(
        code(d.add_by_insert(root, &dir.join("none.c3d"), IDENTITY, InsertMode::Embedded)),
        3
    );
    // A parametric design cannot be embedded in a direct one.
    let mut direct = Design::new_direct();
    let droot = direct.root_component_key();
    assert_eq!(
        code(direct.add_by_insert(droot, &path, IDENTITY, InsertMode::Embedded)),
        3
    );
}

// ======================================================================= placement

#[test]
fn transform2_moves_one_path_only() {
    let mut d = Design::new_direct();
    let root = d.root_component_key();
    let a = add(&mut d, root);
    let ca = comp(&d, a);
    let a2 = d
        .add_existing_component(root, ca, translation(10.0, 0.0, 0.0))
        .unwrap();
    let b = add(&mut d, ca);
    let mut scaled = IDENTITY;
    scaled[5] = 3.0;
    assert_eq!(code(d.set_occurrence_transform2(a, scaled)), 3);
    // A native occurrence seen in its own component is not in the root's context.
    assert_eq!(code(d.set_occurrence_transform2(b, IDENTITY)), 3);
    let p = d.create_occurrence_for_assembly_context(b, a).unwrap();
    let p2 = d.create_occurrence_for_assembly_context(b, a2).unwrap();
    let want = translation(0.0, 5.0, 0.0);
    d.set_occurrence_transform2(p.clone(), want).unwrap();
    assert!(close(&d.occurrence_transform2(p.clone()).unwrap(), &want));
    assert!(close(
        &d.occurrence_transform2(p2.clone()).unwrap(),
        &translation(10.0, 0.0, 0.0)
    ));
    // Overrides combine with the one already held.
    let twist = translation(1.0, 2.0, 3.0);
    d.set_occurrence_transform2(p.clone(), twist).unwrap();
    assert!(close(&d.occurrence_transform2(p.clone()).unwrap(), &twist));
    // Moving the parent carries the override path along.
    d.set_occurrence_transform2(a, rot_z90()).unwrap();
    assert!(close(&d.occurrence_transform2(a).unwrap(), &rot_z90()));
}

#[test]
fn the_retired_setter_works_relative_to_the_parent() {
    let mut d = Design::new_direct();
    let root = d.root_component_key();
    let a = d
        .add_new_component(root, translation(0.0, 0.0, 4.0))
        .unwrap();
    let ca = comp(&d, a);
    let a2 = d.add_existing_component(root, ca, IDENTITY).unwrap();
    let b = add(&mut d, ca);
    let p = d.create_occurrence_for_assembly_context(b, a).unwrap();
    let p2 = d.create_occurrence_for_assembly_context(b, a2).unwrap();
    // On a proxy only that path moves.
    let t = translation(2.0, 0.0, 0.0);
    d.set_occurrence_parent_relative_transform(p.clone(), t)
        .unwrap();
    assert!(close(
        &d.occurrence_parent_relative_transform(p.clone()).unwrap(),
        &t
    ));
    assert!(close(
        &d.occurrence_parent_relative_transform(p2.clone()).unwrap(),
        &IDENTITY
    ));
    // On the native occurrence every instance moves.
    let u = translation(0.0, 3.0, 0.0);
    d.set_occurrence_parent_relative_transform(b, u).unwrap();
    assert!(close(
        &d.occurrence_parent_relative_transform(p2).unwrap(),
        &u
    ));
}

#[test]
fn a_parametric_path_move_is_pending_until_captured() {
    let mut d = Design::new_parametric();
    let root = d.root_component_key();
    let a = add(&mut d, root);
    let count = d.timeline_count().unwrap();
    d.set_occurrence_transform2(a, translation(1.0, 1.0, 1.0))
        .unwrap();
    assert_eq!(d.timeline_count().unwrap(), count);
    assert!(d.has_pending_snapshot());
    d.add_snapshot().unwrap();
    assert!(!d.has_pending_snapshot());
    assert!(close(
        &d.occurrence_transform2(a).unwrap(),
        &translation(1.0, 1.0, 1.0)
    ));
    d.set_occurrence_transform2(a, IDENTITY).unwrap();
    d.revert_pending_snapshot().unwrap();
    assert!(close(
        &d.occurrence_transform2(a).unwrap(),
        &translation(1.0, 1.0, 1.0)
    ));
}

#[test]
fn transform_occurrences_is_root_only_and_one_step() {
    let mut d = Design::new_direct();
    let root = d.root_component_key();
    let a = add(&mut d, root);
    let b = add(&mut d, root);
    let ca = comp(&d, a);
    let paths: Vec<OccurrencePath> = vec![a.into(), b.into()];
    let ts = [translation(1.0, 0.0, 0.0), translation(0.0, 2.0, 0.0)];
    assert_eq!(code(d.transform_occurrences(ca, &paths, &ts)), 3);
    assert_eq!(code(d.transform_occurrences(root, &paths, &ts[..1])), 3);
    let steps = d.undo_labels().len();
    d.transform_occurrences(root, &paths, &ts).unwrap();
    assert_eq!(d.undo_labels().len(), steps + 1);
    assert!(close(&d.occurrence_transform2(a).unwrap(), &ts[0]));
    assert!(close(&d.occurrence_transform2(b).unwrap(), &ts[1]));
}

// ======================================================================= assembly state

#[test]
fn grounding_records_pin_entries() {
    let mut d = Design::new_parametric();
    let root = d.root_component_key();
    let a = add(&mut d, root);
    let ca = comp(&d, a);
    let b = add(&mut d, ca);
    assert!(!d.occurrence_is_grounded(a).unwrap());
    d.set_occurrence_grounded(a, true).unwrap();
    d.set_occurrence_grounded(a, false).unwrap();
    d.set_occurrence_grounded(a, true).unwrap();
    assert!(d.occurrence_is_grounded(a).unwrap());
    let names = item_names(&d);
    assert_eq!(&names[names.len() - 3..], ["Pin1", "Unpin2", "Pin3"]);
    // The same value is no change.
    let count = d.timeline_count().unwrap();
    d.set_occurrence_grounded(a, true).unwrap();
    assert_eq!(d.timeline_count().unwrap(), count);
    // Only occurrences held directly by the root.
    let p = d.create_occurrence_for_assembly_context(b, a).unwrap();
    assert_eq!(code(d.set_occurrence_grounded(p, true)), 3);
    assert_eq!(code(d.set_occurrence_grounded(b, true)), 3);
    // Rolling the marker back before the last entry ungrounds it.
    d.undo().unwrap();
    assert!(!d.occurrence_is_grounded(a).unwrap());
}

#[test]
fn grounding_a_direct_design_makes_no_entry() {
    let mut d = Design::new_direct();
    let root = d.root_component_key();
    let a = add(&mut d, root);
    d.set_occurrence_grounded(a, true).unwrap();
    assert!(d.occurrence_is_grounded(a).unwrap());
    // The only occurrence of its parent starts grounded to it (the default preference).
    assert!(d.occurrence_is_ground_to_parent(a).unwrap());
    d.set_occurrence_ground_to_parent(a, false).unwrap();
    assert!(!d.occurrence_is_ground_to_parent(a).unwrap());
    d.set_occurrence_ground_to_parent(a, true).unwrap();
    assert!(d.occurrence_is_ground_to_parent(a).unwrap());
}

#[test]
fn only_the_sole_new_occurrence_of_a_parent_is_grounded_to_it() {
    let mut d = Design::new_parametric();
    let root = d.root_component_key();
    let a = add(&mut d, root);
    let b = add(&mut d, root);
    assert!(d.occurrence_is_ground_to_parent(a).unwrap());
    assert!(!d.occurrence_is_ground_to_parent(b).unwrap());
    // Inside a new component the first child is grounded again.
    let ca = comp(&d, a);
    let c = add(&mut d, ca);
    assert!(d.occurrence_is_ground_to_parent(c).unwrap());
    // With the preference off nothing is.
    let mut off = Design::new_parametric();
    let prefs = cw_design::preferences::ProductPreferences {
        is_first_component_ground_to_parent: false,
        ..Default::default()
    };
    off.set_product_preferences(&prefs);
    let root = off.root_component_key();
    let x = add(&mut off, root);
    assert!(!off.occurrence_is_ground_to_parent(x).unwrap());
}

#[test]
fn selectability_is_per_path() {
    let mut d = Design::new_parametric();
    let root = d.root_component_key();
    let a = add(&mut d, root);
    let ca = comp(&d, a);
    let a2 = d.add_existing_component(root, ca, IDENTITY).unwrap();
    let b = add(&mut d, ca);
    let p = d.create_occurrence_for_assembly_context(b, a).unwrap();
    let p2 = d.create_occurrence_for_assembly_context(b, a2).unwrap();
    assert!(d.occurrence_is_selectable(p.clone()).unwrap());
    let count = d.timeline_count().unwrap();
    d.set_occurrence_selectable(p.clone(), false).unwrap();
    assert!(!d.occurrence_is_selectable(p).unwrap());
    assert!(d.occurrence_is_selectable(p2).unwrap());
    assert_eq!(d.timeline_count().unwrap(), count);
}

#[test]
fn one_path_is_isolated_at_a_time() {
    let mut d = Design::new_parametric();
    let root = d.root_component_key();
    let a = add(&mut d, root);
    let b = add(&mut d, root);
    d.set_occurrence_isolated(a, true).unwrap();
    assert!(d.occurrence_is_isolated(a).unwrap());
    assert!(d.occurrence_is_visible(a).unwrap());
    assert!(!d.occurrence_is_visible(b).unwrap());
    d.set_occurrence_isolated(b, true).unwrap();
    assert!(!d.occurrence_is_isolated(a).unwrap());
    // False on a path that is not isolated does nothing.
    let steps = d.undo_labels().len();
    d.set_occurrence_isolated(a, false).unwrap();
    assert_eq!(d.undo_labels().len(), steps);
    assert!(d.occurrence_is_isolated(b).unwrap());
    d.set_occurrence_isolated(b, false).unwrap();
    assert!(d.occurrence_is_visible(a).unwrap());
    assert!(d.occurrence_is_visible(b).unwrap());
}

#[test]
fn isolation_switches_bulbs_and_clearing_restores_them() {
    let mut d = Design::new_parametric();
    let root = d.root_component_key();
    let a = add(&mut d, root);
    let b = add(&mut d, root);
    let c = add(&mut d, root);
    let ca = comp(&d, a);
    let inner = add(&mut d, ca);
    d.set_occurrence_light_bulb(c, false).unwrap();
    d.set_occurrence_light_bulb(a, false).unwrap();
    d.set_occurrence_isolated(a, true).unwrap();
    // The isolated occurrence is switched on, the others off.
    assert!(d.occurrence_light_bulb(a).unwrap());
    assert!(!d.occurrence_light_bulb(b).unwrap());
    let p = d.create_occurrence_for_assembly_context(inner, a).unwrap();
    assert!(d.occurrence_is_visible(p).unwrap());
    d.set_occurrence_isolated(a, false).unwrap();
    assert!(d.occurrence_light_bulb(a).unwrap());
    assert!(d.occurrence_light_bulb(b).unwrap());
    assert!(!d.occurrence_light_bulb(c).unwrap());
    // Deleting the isolated occurrence keeps the others off; undo brings it back
    // isolated.
    d.set_occurrence_isolated(b, true).unwrap();
    d.delete_occurrence(b).unwrap();
    assert!(!d.occurrence_light_bulb(a).unwrap());
    d.undo().unwrap();
    assert!(d.occurrence_is_isolated(b).unwrap());
}

#[test]
fn proxy_bulb_records_apply_to_every_path_ending_in_them() {
    let mut d = Design::new_parametric();
    let root = d.root_component_key();
    let a = add(&mut d, root);
    let ca = comp(&d, a);
    let b = add(&mut d, ca);
    let cb = comp(&d, b);
    let inner = add(&mut d, cb);
    // A record held in the sub-component's context: seen through every instance.
    let sub = d.create_occurrence_for_assembly_context(inner, b).unwrap();
    d.set_occurrence_light_bulb(sub, false).unwrap();
    let pb = d.create_occurrence_for_assembly_context(b, a).unwrap();
    let full = d
        .create_occurrence_for_assembly_context(inner, pb.clone())
        .unwrap();
    assert!(!d.occurrence_light_bulb(full.clone()).unwrap());
    // A record for the longer path wins.
    d.set_occurrence_light_bulb(full.clone(), true).unwrap();
    assert!(d.occurrence_light_bulb(full).unwrap());
    assert!(d.occurrence_light_bulb(inner).unwrap());
}

#[test]
fn bodies_and_sketches_are_seen_through_their_first_path() {
    let mut d = Design::new_parametric();
    let root = d.root_component_key();
    let a = add(&mut d, root);
    let ca = comp(&d, a);
    let a2 = d.add_existing_component(root, ca, IDENTITY).unwrap();
    d.activate_occurrence(a).unwrap();
    feature(&mut d, FeatureClass::Box, &[]);
    let sketch = d.add_sketch(None).unwrap();
    d.activate_root_component().unwrap();
    let body = d.component_bodies(ca).unwrap()[0];
    assert!(d.body_is_visible(body).unwrap());
    assert!(d.sketch_is_visible(sketch).unwrap());
    // Hiding the second instance changes nothing; hiding the first hides both.
    d.set_occurrence_light_bulb(a2, false).unwrap();
    assert!(d.body_is_visible(body).unwrap());
    d.set_occurrence_light_bulb(a2, true).unwrap();
    d.set_occurrence_light_bulb(a, false).unwrap();
    assert!(!d.body_is_visible(body).unwrap());
    assert!(!d.sketch_is_visible(sketch).unwrap());
    d.set_occurrence_light_bulb(a, true).unwrap();
    // Folder and group bulbs, and the design's sketch display filter.
    d.set_visible(cw_design::VisibilityFlag::Sketches, false)
        .unwrap();
    assert!(d.sketch_is_visible(sketch).unwrap());
    let g = d
        .add_browser_group(
            GroupCollection::Component(ca, GroupFamily::Sketch),
            "",
            &[GroupItem::Sketch(sketch)],
        )
        .unwrap();
    d.set_browser_group_light_bulb(g, false).unwrap();
    assert!(!d.sketch_is_visible(sketch).unwrap());
    d.set_component_folder_light_bulb(ca, ComponentFolder::Bodies, false)
        .unwrap();
    assert!(!d.body_is_visible(body).unwrap());
    assert!(d.is_light_bulb_on(Entity::Body(body)).unwrap());
}

#[test]
fn activation_targets_root_relative_paths() {
    let mut d = Design::new_parametric();
    let root = d.root_component_key();
    let a = add(&mut d, root);
    let ca = comp(&d, a);
    let b = add(&mut d, ca);
    assert_eq!(d.active_component(), root);
    d.activate_occurrence(a).unwrap();
    assert!(d.occurrence_is_active(a).unwrap());
    assert_eq!(d.active_component(), ca);
    let p = d.create_occurrence_for_assembly_context(b, a).unwrap();
    d.activate_occurrence(p.clone()).unwrap();
    assert!(d.occurrence_is_active(p).unwrap());
    assert!(!d.occurrence_is_active(a).unwrap());
    // The native object of a nested occurrence activates the root.
    d.activate_occurrence(b).unwrap();
    assert_eq!(d.active_occurrence(), None);
    assert!(!d.occurrence_is_active(b).unwrap());
    assert_eq!(d.active_component(), root);
}

#[test]
fn moving_into_a_component_replaces_the_occurrence() {
    let mut d = Design::new_parametric();
    let root = d.root_component_key();
    let a = add(&mut d, root);
    let b = d
        .add_new_component(root, translation(0.0, 0.0, 7.0))
        .unwrap();
    let ca = comp(&d, a);
    let cb = comp(&d, b);
    d.set_occurrence_transform2(a, translation(5.0, 0.0, 0.0))
        .unwrap();
    d.add_snapshot().unwrap();
    assert_eq!(code(d.move_occurrence_to_component(a, a)), 3);
    let moved = d.move_occurrence_to_component(b, a).unwrap();
    assert_eq!(moved.depth(), 2);
    assert_eq!(comp(&d, moved.clone()), cb);
    assert_eq!(
        d.occurrence_name(moved.leaf()).unwrap(),
        name(&d, cb) + ":2"
    );
    assert!(close(
        &d.occurrence_transform2(moved.clone()).unwrap(),
        &translation(0.0, 0.0, 7.0)
    ));
    assert_eq!(item_names(&d).last().unwrap(), "CutPaste1");
    assert_eq!(code(d.occurrence_component(b)), 2);
    assert_eq!(d.component_occurrences(ca).unwrap(), vec![moved.leaf()]);
    // The target's component inside the moved one is refused.
    let c = add(&mut d, root);
    assert_eq!(code(d.move_occurrence_to_component(a, moved)), 3);
    // Moving back is a new occurrence again.
    let back = d.move_occurrence_to_component(c, a).unwrap();
    assert_eq!(item_names(&d).last().unwrap(), "CutPaste2");
    d.undo().unwrap();
    assert_eq!(code(d.occurrence_component(back)), 3);
    assert!(d.occurrence_component(c).is_ok());
}

#[test]
fn visibility_follows_bulbs_and_suppression() {
    let mut d = Design::new_parametric();
    let root = d.root_component_key();
    let a = add(&mut d, root);
    let ca = comp(&d, a);
    let a2 = d.add_existing_component(root, ca, IDENTITY).unwrap();
    let b = add(&mut d, ca);
    let p = d.create_occurrence_for_assembly_context(b, a).unwrap();
    let p2 = d.create_occurrence_for_assembly_context(b, a2).unwrap();
    d.set_occurrence_light_bulb(p.clone(), false).unwrap();
    assert!(!d.occurrence_light_bulb(p.clone()).unwrap());
    assert!(!d.occurrence_is_visible(p.clone()).unwrap());
    assert!(d.occurrence_is_visible(p2.clone()).unwrap());
    d.set_occurrence_light_bulb(p.clone(), true).unwrap();
    d.set_occurrence_light_bulb(a2, false).unwrap();
    assert!(!d.occurrence_is_visible(p2.clone()).unwrap());
    assert!(d.occurrence_is_visible(p.clone()).unwrap());
    // Folder bulbs of the parent do not hide occurrences.
    d.set_component_folder_light_bulb(ca, ComponentFolder::Bodies, false)
        .unwrap();
    assert!(d.occurrence_is_visible(p.clone()).unwrap());
    // A suppressed creation entry removes the occurrence: it is no longer listed and
    // its path no longer resolves.
    d.set_suppressed(&[Entity::Occurrence(a)], true).unwrap();
    assert_eq!(code(d.occurrence_is_visible(a)), 2);
    assert_eq!(code(d.occurrence_is_visible(p.clone())), 2);
    assert_eq!(d.component_occurrences(root).unwrap(), vec![a2]);
    d.set_suppressed(&[Entity::Occurrence(a)], false).unwrap();
    assert!(d.occurrence_is_visible(p).unwrap());
    // Opacity multiplies along the path, from the root.
    d.set_component_opacity(root, 0.5).unwrap();
    d.set_component_opacity(ca, 0.5).unwrap();
    assert_eq!(d.occurrence_visible_opacity(p2).unwrap(), 0.25);
}

// ======================================================================= browser groups

fn body_items(d: &Design) -> Vec<GroupItem> {
    d.component_bodies(d.root_component_key())
        .unwrap()
        .into_iter()
        .map(GroupItem::Body)
        .collect()
}

#[test]
fn groups_list_child_groups_before_items() {
    let mut d = Design::new_parametric();
    feature(&mut d, FeatureClass::Box, &[]);
    feature(&mut d, FeatureClass::Box, &[]);
    let root = d.root_component_key();
    let bodies = body_items(&d);
    let top = GroupCollection::Component(root, GroupFamily::Body);
    let count = d.timeline_count().unwrap();
    let g = d.add_browser_group(top, "", &[]).unwrap();
    assert_eq!(d.browser_group_name(g).unwrap(), "Group1");
    d.browser_group_add(g, bodies[0]).unwrap();
    let n = d
        .add_browser_group(GroupCollection::Group(g), "", &[])
        .unwrap();
    assert_eq!(d.browser_group_name(n).unwrap(), "Group2");
    d.browser_group_add(g, bodies[1]).unwrap();
    let listed: Vec<GroupItem> = (0..d.browser_group_count(g).unwrap())
        .map(|i| d.browser_group_item(g, i).unwrap())
        .collect();
    assert_eq!(listed, vec![GroupItem::Group(n), bodies[0], bodies[1]]);
    assert_eq!(code(d.browser_group_item(g, 3)), 3);
    // An item already in the group moves to the end of its section.
    d.browser_group_add(g, bodies[0]).unwrap();
    assert_eq!(d.browser_group_item(g, 2).unwrap(), bodies[0]);
    // Groups make no timeline entries.
    assert_eq!(d.timeline_count().unwrap(), count);
    assert_eq!(d.browser_groups(top).unwrap(), vec![g]);
    assert_eq!(
        d.browser_groups(GroupCollection::Group(g)).unwrap(),
        vec![n]
    );
}

#[test]
fn group_numbers_are_per_family_and_never_reused() {
    let mut d = Design::new_parametric();
    let root = d.root_component_key();
    let bodies = GroupCollection::Component(root, GroupFamily::Body);
    let sketches = GroupCollection::Component(root, GroupFamily::Sketch);
    let g1 = d.add_browser_group(bodies, "", &[]).unwrap();
    let g2 = d.add_browser_group(bodies, "", &[]).unwrap();
    let s1 = d.add_browser_group(sketches, "", &[]).unwrap();
    assert_eq!(d.browser_group_name(s1).unwrap(), "Group1");
    d.delete_browser_group(g2).unwrap();
    let g4 = d.add_browser_group(bodies, "", &[]).unwrap();
    assert_eq!(d.browser_group_name(g4).unwrap(), "Group3");
    d.undo().unwrap();
    let g4 = d.add_browser_group(bodies, "Named", &[]).unwrap();
    assert_eq!(d.browser_group_name(g4).unwrap(), "Named");
    let again = d.add_browser_group(bodies, "", &[]).unwrap();
    assert_eq!(d.browser_group_name(again).unwrap(), "Group4");
    assert_eq!(code(d.browser_group_name(g2)), 4);
    assert_eq!(
        d.browser_groups_by_name(bodies, "Group1").unwrap(),
        vec![g1]
    );
    assert_eq!(code(d.browser_groups_by_name(bodies, "")), 3);
    d.set_browser_group_name(g1, "Named").unwrap();
    assert_eq!(
        d.browser_groups_by_name(bodies, "Named").unwrap(),
        vec![g1, g4]
    );
}

#[test]
fn group_moves_check_family_and_nesting() {
    let mut d = Design::new_parametric();
    feature(&mut d, FeatureClass::Box, &[]);
    let sketch = d.add_sketch(None).unwrap();
    let root = d.root_component_key();
    let bodies = body_items(&d);
    let top = GroupCollection::Component(root, GroupFamily::Body);
    let g = d.add_browser_group(top, "", &bodies).unwrap();
    let n = d
        .add_browser_group(GroupCollection::Group(g), "", &[])
        .unwrap();
    assert_eq!(code(d.browser_group_add(g, GroupItem::Sketch(sketch))), 3);
    assert_eq!(code(d.browser_group_add(n, GroupItem::Group(g))), 3);
    assert_eq!(code(d.browser_group_add(g, GroupItem::Group(g))), 3);
    // Creation checks every item before anything changes.
    let before = d.browser_groups(top).unwrap();
    assert_eq!(
        code(d.add_browser_group(top, "", &[bodies[0], GroupItem::Sketch(sketch)])),
        3
    );
    assert_eq!(
        code(d.add_browser_group(GroupCollection::Group(n), "", &[GroupItem::Group(g)])),
        3
    );
    assert_eq!(d.browser_groups(top).unwrap(), before);
    let sg = d
        .add_browser_group(
            GroupCollection::Component(root, GroupFamily::Sketch),
            "",
            &[GroupItem::Sketch(sketch)],
        )
        .unwrap();
    assert_eq!(
        d.browser_item_group(GroupItem::Sketch(sketch)).unwrap(),
        Some(sg)
    );
    assert_eq!(d.browser_item_group(bodies[0]).unwrap(), Some(g));
}

#[test]
fn deleting_a_group_moves_its_contents_up() {
    let mut d = Design::new_parametric();
    feature(&mut d, FeatureClass::Box, &[]);
    feature(&mut d, FeatureClass::Box, &[]);
    let root = d.root_component_key();
    let bodies = body_items(&d);
    let top = GroupCollection::Component(root, GroupFamily::Body);
    let parent = d.add_browser_group(top, "P", &[]).unwrap();
    let inside = GroupCollection::Group(parent);
    let a = d.add_browser_group(inside, "A", &[]).unwrap();
    let g = d.add_browser_group(inside, "G", &[]).unwrap();
    let b = d.add_browser_group(inside, "B", &[]).unwrap();
    d.browser_group_add(parent, bodies[0]).unwrap();
    let n = d
        .add_browser_group(GroupCollection::Group(g), "N", &[])
        .unwrap();
    d.browser_group_add(g, bodies[1]).unwrap();
    d.delete_browser_group(g).unwrap();
    let listed: Vec<GroupItem> = (0..d.browser_group_count(parent).unwrap())
        .map(|i| d.browser_group_item(parent, i).unwrap())
        .collect();
    assert_eq!(
        listed,
        vec![
            GroupItem::Group(a),
            GroupItem::Group(b),
            GroupItem::Group(n),
            bodies[0],
            bodies[1]
        ]
    );
    // A top-level group's items return to the component.
    d.delete_browser_group(parent).unwrap();
    assert_eq!(d.browser_groups(top).unwrap(), vec![a, b, n]);
    assert_eq!(d.browser_item_group(bodies[0]).unwrap(), None);
}

#[test]
fn group_bulbs_are_their_own_flag() {
    let mut d = Design::new_parametric();
    feature(&mut d, FeatureClass::Box, &[]);
    let root = d.root_component_key();
    let bodies = body_items(&d);
    let GroupItem::Body(body) = bodies[0] else {
        unreachable!()
    };
    let top = GroupCollection::Component(root, GroupFamily::Body);
    let g = d.add_browser_group(top, "", &bodies).unwrap();
    assert!(d.browser_group_light_bulb(g).unwrap());
    let steps = d.undo_labels().len();
    d.set_browser_group_light_bulb(g, true).unwrap();
    assert_eq!(d.undo_labels().len(), steps);
    d.set_browser_group_light_bulb(g, false).unwrap();
    assert_eq!(d.undo_labels().len(), steps + 1);
    assert!(!d.browser_group_light_bulb(g).unwrap());
    // The body's own bulb is untouched.
    assert!(d.is_light_bulb_on(Entity::Body(body)).unwrap());
    assert!(!d.is_light_bulb_on(Entity::BrowserGroup(g)).unwrap());
}

#[test]
fn the_component_tree_survives_save_and_reload() {
    let dir = scratch_dir("components-reload");
    let mut d = Design::new_parametric();
    let root = d.root_component_key();
    let a = add(&mut d, root);
    let ca = comp(&d, a);
    d.set_component_name(ca, "Frame").unwrap();
    d.set_component_part_number(ca, "F-1").unwrap();
    let b = d
        .add_existing_component(root, ca, translation(3.0, 0.0, 0.0))
        .unwrap();
    d.set_occurrence_grounded(b, true).unwrap();
    let g = d
        .add_browser_group(
            GroupCollection::Component(ca, GroupFamily::Body),
            "Kit",
            &[],
        )
        .unwrap();
    d.set_browser_group_light_bulb(g, false).unwrap();
    let id = d.component_id(ca).unwrap();
    let rev = d.component_revision_id(ca).unwrap();
    let path = dir.join("Assembly.c3d");
    Document::new(d).save_as(&path, "v1").unwrap();
    let doc = Document::open(&path).unwrap();
    let d = doc.design();
    let ca = d.component_by_name("Frame").unwrap();
    assert_eq!(d.component_id(ca).unwrap(), id);
    assert_eq!(d.component_revision_id(ca).unwrap(), rev);
    assert_eq!(d.component_part_number(ca).unwrap(), "F-1");
    let occ = d.component_occurrences(d.root_component_key()).unwrap();
    assert_eq!(occ.len(), 2);
    assert_eq!(d.occurrence_name(occ[1]).unwrap(), "Frame:2");
    assert!(d.occurrence_is_grounded(occ[1]).unwrap());
    assert!(close(
        &d.occurrence_transform2(occ[1]).unwrap(),
        &translation(3.0, 0.0, 0.0)
    ));
    let groups = d
        .browser_groups(GroupCollection::Component(ca, GroupFamily::Body))
        .unwrap();
    assert_eq!(groups.len(), 1);
    assert_eq!(d.browser_group_name(groups[0]).unwrap(), "Kit");
    assert!(!d.browser_group_light_bulb(groups[0]).unwrap());
}

#[test]
fn each_design_has_its_own_root_id_kept_by_its_file() {
    let a = Design::new_parametric();
    let b = Design::new_parametric();
    let ida = a.component_id(a.root_component_key()).unwrap();
    assert!(is_uuid(&ida));
    assert_ne!(ida, b.component_id(b.root_component_key()).unwrap());
    let dir = scratch_dir("root-id");
    let mut doc = Document::new(a);
    let root = doc.design().root_component_key();
    doc.design_mut().add_new_component(root, IDENTITY).unwrap();
    // Undo rebuilds the design and keeps the id.
    doc.design_mut().undo().unwrap();
    assert_eq!(doc.design().component_id(root).unwrap(), ida);
    doc.save_as(&dir.join("r.c3d"), "v").unwrap();
    drop(doc);
    let back = Document::open(&dir.join("r.c3d")).unwrap();
    let root = back.design().root_component_key();
    assert_eq!(back.design().component_id(root).unwrap(), ida);
}
