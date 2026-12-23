//! Attributes on design objects: upsert, lookups, editing, undo, search patterns,
//! orphaned attributes and persistence.

mod common;

use common::{feature, scratch_dir};
use cw_design::attributes::AttributeTarget;
use cw_design::{Design, DesignResult, Document};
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
