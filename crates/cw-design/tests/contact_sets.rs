//! Contact sets and the design contact flags (design-structure.md §12.5).

use cw_design::assemblies::contact::ContactMember;
use cw_design::types::{OccurrencePath, translation};
use cw_design::{Design, DesignResult};
use cw_features::FeatureClass;

fn code<T: std::fmt::Debug>(r: DesignResult<T>) -> i32 {
    r.expect_err("the call should fail").code().value()
}

fn occurrence(d: &mut Design, x: f64) -> OccurrencePath {
    let r = d.root_component_key();
    d.add_new_component(r, translation(x, 0.0, 0.0))
        .unwrap()
        .into()
}

#[test]
fn contact_sets_need_two_occurrence_paths_and_number_their_names() {
    let mut d = Design::new_parametric();
    let a = occurrence(&mut d, 0.0);
    let b = occurrence(&mut d, 5.0);
    assert_eq!(code(d.add_contact_set(&[])), 3);
    assert_eq!(
        code(d.add_contact_set(&[ContactMember::Occurrence(a.clone())])),
        3
    );
    let s1 = d
        .add_contact_set(&[
            ContactMember::Occurrence(a.clone()),
            ContactMember::Occurrence(b.clone()),
        ])
        .unwrap();
    let s2 = d
        .add_contact_set(&[
            ContactMember::Occurrence(b.clone()),
            ContactMember::Occurrence(a.clone()),
        ])
        .unwrap();
    assert_eq!(d.contact_set_name(s1).unwrap(), "ContactSet1");
    assert_eq!(d.contact_set_name(s2).unwrap(), "ContactSet2");
    d.delete_contact_set(s2).unwrap();
    let s3 = d
        .add_contact_set(&[ContactMember::Occurrence(a), ContactMember::Occurrence(b)])
        .unwrap();
    // Numbers are not reused.
    assert_eq!(d.contact_set_name(s3).unwrap(), "ContactSet3");
    // A used name gets a suffix; an empty one is refused.
    d.set_contact_set_name(s3, "ContactSet1").unwrap();
    assert_eq!(d.contact_set_name(s3).unwrap(), "ContactSet1 (1)");
    assert_eq!(code(d.set_contact_set_name(s3, "")), 3);
    assert_eq!(d.contact_set_by_name("nothing"), None);
}

#[test]
fn root_bodies_count_as_one_member() {
    let mut d = Design::new_parametric();
    for _ in 0..2 {
        d.add_feature(FeatureClass::Box, &["1 cm", "1 cm", "1 cm"])
            .unwrap();
    }
    let bodies = d.component_bodies(d.root_component_key()).unwrap();
    assert_eq!(bodies.len(), 2);
    let members: Vec<ContactMember> = bodies
        .iter()
        .map(|b| ContactMember::Body {
            body: *b,
            context: None,
        })
        .collect();
    assert_eq!(code(d.add_contact_set(&members)), 3);
}

#[test]
fn the_contact_flags_start_off_and_enabling_selects_contact_sets() {
    let mut d = Design::new_parametric();
    assert!(!d.is_contact_analysis_enabled());
    assert!(!d.is_contact_set_analysis());
    assert_eq!(code(d.set_contact_set_analysis(true)), 3);
    d.set_contact_analysis_enabled(true).unwrap();
    assert!(d.is_contact_set_analysis());
    d.set_contact_set_analysis(false).unwrap();
    assert!(!d.is_contact_set_analysis());
    let steps = d.undo_labels().len();
    // The contact-set flag runs a transaction even when unchanged.
    d.set_contact_set_analysis(false).unwrap();
    assert_eq!(d.undo_labels().len(), steps + 1);
    let steps = d.undo_labels().len();
    d.set_contact_analysis_enabled(true).unwrap();
    assert_eq!(d.undo_labels().len(), steps);
}
