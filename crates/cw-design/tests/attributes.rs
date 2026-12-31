//! Attributes on design objects: upsert, lookups, editing, undo, search patterns,
//! orphaned attributes and persistence.

mod common;

use common::{feature, scratch_dir};
use cw_design::attributes::AttributeTarget;
use cw_design::recompute::{ComputeInput, ComputeOutput, EntityNaming, FeatureComputer};
use cw_design::{Design, DesignResult, Document, EntryKind};
use cw_features::FeatureClass;

fn code<T: std::fmt::Debug>(r: DesignResult<T>) -> i32 {
    r.expect_err("the call should fail").code().value()
}

#[test]
fn attributes_upsert_search_and_survive_a_save() {
    let mut d = Design::new_parametric();
    let e = feature(&mut d, FeatureClass::Extrude, &["10", "0"]);
    let root = AttributeTarget::Component(d.root_component_key());
    let ext = AttributeTarget::Entry(e);

    let a = d.add_attribute(&root, "alpha", "k", "1").unwrap();
    // Adding the same group and name replaces the value and returns the same attribute.
    assert_eq!(d.add_attribute(&root, "alpha", "k", "2").unwrap(), a);
    assert_eq!(d.attribute_value(a).unwrap(), "2");
    d.add_attribute(&root, "aaaa", "k", "x").unwrap();
    d.add_attribute(&root, "re:alpha", "k", "y").unwrap();
    d.add_attribute(&ext, "alpha", "other", "z").unwrap();
    d.add_attribute(&AttributeTarget::Design, "alpha", "k", "on design")
        .unwrap();
    assert_eq!(code(d.add_attribute(&root, "", "k", "v")), 3);
    assert_eq!(code(d.add_attribute(&root, "g", "", "v")), 3);

    assert_eq!(d.attributes(&root).unwrap().len(), 3);
    assert_eq!(
        d.attribute_group_names(&root).unwrap(),
        ["aaaa", "alpha", "re:alpha"]
    );
    assert_eq!(d.attribute_by_name(&root, "alpha", "k").unwrap(), Some(a));
    assert!(d.attributes_by_group(&root, "").unwrap().is_empty());
    assert_eq!(code(d.attribute_item(&root, 3)), 3);

    let groups = |d: &Design, g: &str, n: &str| -> Vec<String> {
        d.find_attributes(g, n)
            .unwrap()
            .into_iter()
            .map(|k| d.attribute_group_name(k).unwrap())
            .collect()
    };
    // The design's own attributes are not searched; results go by group, then name.
    assert_eq!(groups(&d, "", "k"), ["aaaa", "alpha", "re:alpha"]);
    assert!(groups(&d, "re:alp", "").is_empty());
    assert_eq!(groups(&d, "re:alpha", ""), ["alpha", "alpha"]);
    assert_eq!(groups(&d, "\\re:alpha", ""), ["re:alpha"]);
    assert_eq!(groups(&d, "re:(aa)\\1", ""), ["aaaa"]);
    assert_eq!(groups(&d, "re:(?=a).*", "k"), ["aaaa", "alpha"]);
    assert_eq!(code(d.find_attributes("re:(?<=a)b", "")), 3);
    assert_eq!(code(d.find_attributes("re:[a", "")), 3);

    // Editing and deleting are undoable steps.
    assert!(d.set_attribute_value(a, "3").unwrap());
    assert!(d.undo().unwrap());
    assert_eq!(d.attribute_value(a).unwrap(), "2");
    let other = d
        .attribute_by_name(&ext, "alpha", "other")
        .unwrap()
        .unwrap();
    assert!(d.delete_attribute(other).unwrap());
    assert_eq!(code(d.attribute_value(other)), 3);
    assert!(d.undo().unwrap());
    assert_eq!(d.attribute_parent(other).unwrap(), Some(ext.clone()));

    // The attribute outlives its owner, with no parent.
    assert!(d.delete_object(e).unwrap());
    assert_eq!(d.attribute_parent(other).unwrap(), None);
    assert_eq!(code(d.attributes(&ext)), 3);
    assert!(d.undo().unwrap());

    let dir = scratch_dir("attributes");
    let path = dir.join("a.c3d");
    let mut doc = Document::new(d);
    doc.save_as(&path, "s").unwrap();
    drop(doc);
    let doc = Document::open(&path).unwrap();
    let d = doc.design();
    let root = AttributeTarget::Component(d.root_component_key());
    let a = d.attribute_by_name(&root, "alpha", "k").unwrap().unwrap();
    assert_eq!(d.attribute_value(a).unwrap(), "2");
    assert_eq!(d.find_attributes("", "").unwrap().len(), 4);
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn faces_and_edges_carry_attributes_by_their_naming() {
    let mut d = Design::new_parametric();
    let b = feature(&mut d, FeatureClass::Box, &["1 cm", "1 cm", "1 cm"]);
    let body = d.feature_bodies(b).unwrap()[0];
    let face = AttributeTarget::Face { body, id: 2 };
    let edge = AttributeTarget::Edge { body, id: 2 };
    let a = d.add_attribute(&face, "g", "n", "face").unwrap();
    d.add_attribute(&edge, "g", "n", "edge").unwrap();
    // A face and an edge with the same id are different owners.
    assert_eq!(d.attributes(&face).unwrap(), [a]);
    assert_eq!(d.attribute_parent(a).unwrap(), Some(face.clone()));
    assert_eq!(d.find_attributes("g", "n").unwrap().len(), 2);

    let dir = scratch_dir("face-attributes");
    let path = dir.join("f.c3d");
    let mut doc = Document::new(d);
    doc.save_as(&path, "s").unwrap();
    drop(doc);
    let mut doc = Document::open(&path).unwrap();
    let d = doc.design_mut();
    let body = d.component_bodies(d.root_component_key()).unwrap()[0];
    let face = AttributeTarget::Face { body, id: 2 };
    let a = d.attribute_by_name(&face, "g", "n").unwrap().unwrap();
    assert_eq!(d.attribute_value(a).unwrap(), "face");
    // Without its body the face is gone: the attribute stays, with no parent.
    let entry = d.timeline_item(0).unwrap().unwrap();
    assert!(d.delete_object(entry).unwrap());
    assert_eq!(d.attribute_parent(a).unwrap(), None);
    let _ = std::fs::remove_dir_all(&dir);
}

/// A one-body compute whose faces carry naming tags: two faces, then the first split in
/// two, then the second merged into the first, each stage made by the tag rules; at stage
/// 3 the first face's tag names it as before in other bytes.
struct Tracking(std::rc::Rc<std::cell::Cell<u8>>);

fn naming(primary: &[u8]) -> cw_pim::tags::GenericTagAttribDef {
    let mut tag = cw_pim::tags::GenericTagAttribDef {
        tag_info: vec![cw_pim::tags::TagData {
            primary_id_len: primary.len() as i32,
            primary_id: primary.to_vec(),
            operation_ids: vec![1],
            ..cw_pim::tags::TagData::default()
        }]
        .into(),
        ..cw_pim::tags::GenericTagAttribDef::default()
    };
    tag.generate_shared_string();
    tag
}

impl FeatureComputer for Tracking {
    fn compute(&mut self, input: &ComputeInput<'_>) -> ComputeOutput {
        use cw_pim::tags::CustomAttribute;
        use cw_pim::topology::{AttributeSet, Duplication, NamingMergeMode};
        let mut out = ComputeOutput::default();
        if input.kind != EntryKind::Feature(FeatureClass::Box) {
            return out;
        }
        let set = |tag| AttributeSet {
            attributes: vec![CustomAttribute::GenericTag(tag)],
            ..AttributeSet::default()
        };
        let (mut first, mut second) = (set(naming(b"side")), set(naming(b"top")));
        let mut faces = vec![(1, first.clone()), (2, second.clone())];
        match self.0.get() {
            1 => faces.push((7, first.split_owner(1, 7, Duplication::Split, None))),
            2 => {
                second.merge_owner_into(&mut first, 1, true, NamingMergeMode::Plain, None);
                faces = vec![(1, first)];
            }
            3 => {
                let mut tag = naming(b"side");
                let mut info = tag.tag_info.to_vec();
                info[0].primary_id_len += 3;
                tag.tag_info = info.into();
                tag.generate_shared_string();
                faces[0] = (1, set(tag));
            }
            _ => {}
        }
        out.bodies = 1;
        out.naming = vec![
            faces
                .into_iter()
                .map(|(id, s)| EntityNaming {
                    edge: false,
                    id,
                    tag: s.naming().unwrap().clone(),
                })
                .collect(),
        ];
        out
    }
}

#[test]
fn face_attributes_follow_a_split_and_are_lost_in_a_merge() {
    let stage = std::rc::Rc::new(std::cell::Cell::new(0));
    let mut d = Design::new_parametric();
    d.set_computer(Box::new(Tracking(stage.clone())));
    let b = feature(&mut d, FeatureClass::Box, &["1 cm", "1 cm", "1 cm"]);
    let body = d.feature_bodies(b).unwrap()[0];
    let face = |id| AttributeTarget::Face { body, id };
    let a = d.add_attribute(&face(1), "g", "n", "v").unwrap();
    assert_eq!(d.attribute_parent(a).unwrap(), Some(face(1)));
    assert!(d.attribute_other_parents(a).unwrap().is_empty());
    assert!(d.attributes(&face(2)).unwrap().is_empty());

    // Split: both pieces carry the attribute; the first is the parent.
    stage.set(1);
    d.compute_all().unwrap();
    assert_eq!(d.attribute_parent(a).unwrap(), Some(face(1)));
    assert_eq!(d.attribute_other_parents(a).unwrap(), [face(7)]);
    assert_eq!(d.attributes(&face(7)).unwrap(), [a]);

    // Merge: the merged face is named by both tags and is neither owner.
    stage.set(2);
    d.compute_all().unwrap();
    assert_eq!(d.attribute_parent(a).unwrap(), None);
    assert!(d.attributes(&face(1)).unwrap().is_empty());
}

#[test]
fn entity_values_are_kept_apart_from_attributes_and_undo() {
    let mut d = Design::new_parametric();
    let b = feature(&mut d, FeatureClass::Box, &["1 cm", "1 cm", "1 cm"]);
    let body = d.feature_bodies(b).unwrap()[0];
    let root = AttributeTarget::Component(d.root_component_key());
    let face = AttributeTarget::Face { body, id: 2 };
    let solid = AttributeTarget::Body(body);

    assert_eq!(d.entity_value(&root, "k").unwrap(), None);
    d.set_entity_value("Set", &root, "k", Some("{}")).unwrap();
    d.set_entity_value("Set", &face, "mark", Some("")).unwrap();
    d.set_entity_value("Set", &solid, "mark", Some("")).unwrap();
    assert_eq!(d.entity_value(&root, "k").unwrap().as_deref(), Some("{}"));
    assert_eq!(d.entity_value(&face, "mark").unwrap().as_deref(), Some(""));
    assert_eq!(
        d.entity_value(&AttributeTarget::Edge { body, id: 2 }, "mark")
            .unwrap(),
        None
    );
    // not attributes
    assert!(d.attributes(&root).unwrap().is_empty());
    assert!(d.find_attributes("", "").unwrap().is_empty());
    assert_eq!(
        d.entity_value_holders("mark"),
        [face.clone(), solid.clone()]
    );
    assert_eq!(code(d.set_entity_value("Set", &root, "", Some("x"))), 3);

    // each change is an undo step; an unchanged value commits nothing
    d.set_entity_value("Set", &root, "k", Some("{\"a\":1}"))
        .unwrap();
    d.set_entity_value("Set", &root, "k", Some("{\"a\":1}"))
        .unwrap();
    assert!(d.undo().unwrap());
    assert_eq!(d.entity_value(&root, "k").unwrap().as_deref(), Some("{}"));
    d.set_entity_value("Set", &face, "mark", None).unwrap();
    assert_eq!(d.entity_value_holders("mark"), std::slice::from_ref(&solid));
    assert!(d.undo().unwrap());
    assert_eq!(
        d.entity_value_holders("mark"),
        [face.clone(), solid.clone()]
    );

    let dir = scratch_dir("entity-values");
    let path = dir.join("v.c3d");
    let mut doc = Document::new(d);
    doc.save_as(&path, "s").unwrap();
    drop(doc);
    let mut doc = Document::open(&path).unwrap();
    let d = doc.design_mut();
    let root = AttributeTarget::Component(d.root_component_key());
    let body = d.component_bodies(d.root_component_key()).unwrap()[0];
    assert_eq!(d.entity_value(&root, "k").unwrap().as_deref(), Some("{}"));
    assert_eq!(
        d.entity_value_holders("mark"),
        [
            AttributeTarget::Face { body, id: 2 },
            AttributeTarget::Body(body)
        ]
    );
    // without its body the face and the body hold nothing
    let entry = d.timeline_item(0).unwrap().unwrap();
    assert!(d.delete_object(entry).unwrap());
    assert!(d.entity_value_holders("mark").is_empty());
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn a_split_face_holds_its_entity_value_in_every_piece() {
    let stage = std::rc::Rc::new(std::cell::Cell::new(0));
    let mut d = Design::new_parametric();
    d.set_computer(Box::new(Tracking(stage.clone())));
    let b = feature(&mut d, FeatureClass::Box, &["1 cm", "1 cm", "1 cm"]);
    let body = d.feature_bodies(b).unwrap()[0];
    let face = |id| AttributeTarget::Face { body, id };
    d.set_entity_value("Set", &face(1), "mark", Some(""))
        .unwrap();
    stage.set(1);
    d.compute_all().unwrap();
    assert_eq!(d.entity_value_holders("mark"), [face(1), face(7)]);
    assert_eq!(
        d.entity_value(&face(7), "mark").unwrap().as_deref(),
        Some("")
    );
    // set through a piece, the value stays the one record
    d.set_entity_value("Set", &face(7), "mark", Some("x"))
        .unwrap();
    assert_eq!(
        d.entity_value(&face(1), "mark").unwrap().as_deref(),
        Some("x")
    );
    stage.set(2);
    d.compute_all().unwrap();
    assert!(d.entity_value_holders("mark").is_empty());
    // a tag that names the face in other bytes reaches the same record
    stage.set(3);
    d.compute_all().unwrap();
    assert_eq!(
        d.entity_value(&face(1), "mark").unwrap().as_deref(),
        Some("x")
    );
    d.set_entity_value("Set", &face(1), "mark", Some("y"))
        .unwrap();
    stage.set(0);
    d.compute_all().unwrap();
    assert_eq!(
        d.entity_value(&face(1), "mark").unwrap().as_deref(),
        Some("y")
    );
    d.set_entity_value("Set", &face(1), "mark", None).unwrap();
    stage.set(3);
    d.compute_all().unwrap();
    assert_eq!(d.entity_value(&face(1), "mark").unwrap(), None);
}
