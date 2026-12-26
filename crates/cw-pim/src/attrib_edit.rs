//! Edits made through a naming-tag attribute: each works on the attribute's naming
//! information and puts the changed definition back on the attribute. Every function
//! answers `false` when the attribute is not a naming tag.

use std::collections::{BTreeMap, BTreeSet};

use crate::tags::{CustomAttribute, GenericTagAttribDef, TagData};

fn naming(attr: &CustomAttribute) -> Option<&GenericTagAttribDef> {
    match attr {
        CustomAttribute::GenericTag(def) => Some(def),
        _ => None,
    }
}

fn naming_mut(attr: &mut CustomAttribute) -> Option<&mut GenericTagAttribDef> {
    match attr {
        CustomAttribute::GenericTag(def) => Some(def),
        _ => None,
    }
}

/// Adds every operation id of the attribute's naming information to `out`.
pub fn get_operation_ids_from_attrib_set(attr: &CustomAttribute, out: &mut BTreeSet<i32>) -> bool {
    match naming(attr) {
        Some(def) => {
            def.tag_info.get_all_operation_ids_set(out);
            true
        }
        None => false,
    }
}

/// Adds the operation ids of the attribute's naming information to `out`, in order.
pub fn get_operation_ids_from_attrib(attr: &CustomAttribute, out: &mut Vec<i32>) -> bool {
    match naming(attr) {
        Some(def) => {
            def.tag_info.get_all_operation_ids(out);
            true
        }
        None => false,
    }
}

/// Adds `id` (negated with `negate`) at the end of every entry's operation ids. Nothing
/// is added unless `id` is positive; the answer is still `true` for a naming tag.
pub fn prepend_operation_id_for_attrib(attr: &mut CustomAttribute, id: i32, negate: bool) -> bool {
    let Some(def) = naming_mut(attr) else {
        return false;
    };
    if id > 0 {
        def.tag_info
            .prepend_operation_id(if negate { -id } else { id });
    }
    true
}

/// Moves each of `ids` (negated with `negate`) to the end of every entry's operation ids.
/// `true` for any naming tag, even when `ids` is empty.
pub fn prepend_operation_ids_for_attrib(
    attr: &mut CustomAttribute,
    ids: &[i32],
    negate: bool,
) -> bool {
    let Some(def) = naming_mut(attr) else {
        return false;
    };
    def.prepend_operation_ids(ids, negate);
    true
}

/// Adds `entry` to the naming information unless an equal entry is present.
pub fn prepend_tag_data_for_attrib(attr: &mut CustomAttribute, entry: &TagData) -> bool {
    let Some(def) = naming_mut(attr) else {
        return false;
    };
    def.tag_info.add_tag_data(entry.clone(), true);
    true
}

/// Applies `edit` to every entry; `false` without entries.
fn edit_entries(attr: &mut CustomAttribute, mut edit: impl FnMut(&mut TagData)) -> bool {
    let Some(def) = naming_mut(attr) else {
        return false;
    };
    let mut entries = def.tag_info.get_tag_data_list();
    if entries.is_empty() {
        return false;
    }
    def.tag_info.empty_tag_data();
    for mut e in entries.drain(..) {
        edit(&mut e);
        def.tag_info.add_tag_data(e, false);
    }
    true
}

/// Applies `edit` to the first entry only; `false` without entries.
fn edit_first_entry(attr: &mut CustomAttribute, edit: impl FnOnce(&mut TagData)) -> bool {
    let mut edit = Some(edit);
    edit_entries(attr, |e| {
        if let Some(f) = edit.take() {
            f(e);
        }
    })
}

/// Replaces operation id `from` with `to` in every entry.
pub fn update_operation_id_for_attrib(attr: &mut CustomAttribute, from: i32, to: i32) -> bool {
    edit_entries(attr, |e| e.update_operation_id(from, to))
}

/// Maps every entry's operation ids by `map`.
pub fn update_operation_ids_for_attrib(
    attr: &mut CustomAttribute,
    map: &BTreeMap<i32, i32>,
) -> bool {
    edit_entries(attr, |e| e.update_operation_ids(map))
}

/// Sets the first entry's primary id.
pub fn update_primary_id_for_attrib(attr: &mut CustomAttribute, id: &[u8]) -> bool {
    edit_first_entry(attr, |e| e.set_primary_id(id))
}

/// Sets the first entry's secondary id.
pub fn update_secondary_id_for_attrib(attr: &mut CustomAttribute, id: i32) -> bool {
    edit_first_entry(attr, |e| e.set_secondary_id(id))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::tag_info::TagInfo;
    use crate::tags::MaterialAttribDef;

    fn naming_attr(entries: Vec<TagData>) -> CustomAttribute {
        CustomAttribute::GenericTag(GenericTagAttribDef {
            tag_info: TagInfo::from(entries),
            ..GenericTagAttribDef::default()
        })
    }

    fn entries(attr: &CustomAttribute) -> Vec<TagData> {
        naming(attr).unwrap().tag_info.get_tag_data_list()
    }

    fn material() -> CustomAttribute {
        CustomAttribute::Material(MaterialAttribDef::new(b"g"))
    }

    #[test]
    fn other_attributes_are_refused() {
        let mut m = material();
        assert!(!get_operation_ids_from_attrib(&m, &mut Vec::new()));
        assert!(!get_operation_ids_from_attrib_set(&m, &mut BTreeSet::new()));
        assert!(!prepend_operation_id_for_attrib(&mut m, 3, false));
        assert!(!prepend_operation_ids_for_attrib(&mut m, &[3], false));
        assert!(!prepend_tag_data_for_attrib(
            &mut m,
            &TagData::new(b"1", 0, vec![], 0)
        ));
        assert!(!update_operation_id_for_attrib(&mut m, 1, 2));
        assert!(!update_operation_ids_for_attrib(&mut m, &BTreeMap::new()));
        assert!(!update_primary_id_for_attrib(&mut m, b"9"));
        assert!(!update_secondary_id_for_attrib(&mut m, 9));
    }

    #[test]
    fn prepending_one_id_needs_a_positive_id() {
        let mut a = naming_attr(vec![TagData::new(b"1", 0, vec![5], 0)]);
        assert!(prepend_operation_id_for_attrib(&mut a, 0, false));
        assert!(prepend_operation_id_for_attrib(&mut a, -4, false));
        assert_eq!(entries(&a)[0].operation_ids, vec![5]);
        assert!(prepend_operation_id_for_attrib(&mut a, 7, true));
        assert!(prepend_operation_id_for_attrib(&mut a, 8, false));
        assert_eq!(entries(&a)[0].operation_ids, vec![5, -7, 8]);
    }

    #[test]
    fn prepending_ids_moves_them_and_negates_on_request() {
        let mut a = naming_attr(vec![TagData::new(b"1", 0, vec![-2, 5], 0)]);
        assert!(prepend_operation_ids_for_attrib(&mut a, &[], false));
        assert!(prepend_operation_ids_for_attrib(&mut a, &[2], true));
        assert_eq!(entries(&a)[0].operation_ids, vec![5, -2]);
        let mut ids = Vec::new();
        assert!(get_operation_ids_from_attrib(&a, &mut ids));
        assert_eq!(ids, vec![5, -2]);
    }

    #[test]
    fn prepending_an_entry_skips_an_equal_one() {
        let e = TagData::new(b"1", 0, vec![1], 0);
        let mut a = naming_attr(vec![e.clone()]);
        assert!(prepend_tag_data_for_attrib(&mut a, &e));
        assert_eq!(entries(&a).len(), 1);
        assert!(prepend_tag_data_for_attrib(
            &mut a,
            &TagData::new(b"2", 0, vec![], 0)
        ));
        assert_eq!(entries(&a).len(), 2);
    }

    #[test]
    fn updates_need_entries_and_ids_touch_only_the_first() {
        let mut empty = naming_attr(vec![]);
        assert!(!update_operation_id_for_attrib(&mut empty, 1, 2));
        assert!(!update_primary_id_for_attrib(&mut empty, b"9"));
        assert!(!update_secondary_id_for_attrib(&mut empty, 9));
        let mut a = naming_attr(vec![
            TagData::new(b"1", 0, vec![1, -1], 0),
            TagData::new(b"2", 0, vec![1], 0),
        ]);
        assert!(update_operation_id_for_attrib(&mut a, 1, 6));
        assert_eq!(entries(&a)[0].operation_ids, vec![6, -1]);
        assert_eq!(entries(&a)[1].operation_ids, vec![6]);
        assert!(update_operation_ids_for_attrib(
            &mut a,
            &BTreeMap::from([(1, 3)])
        ));
        assert_eq!(entries(&a)[0].operation_ids, vec![6, -3]);
        assert!(update_primary_id_for_attrib(&mut a, b"77"));
        assert!(update_secondary_id_for_attrib(&mut a, 4));
        let e = entries(&a);
        assert_eq!(
            (e[0].primary_id.as_slice(), e[0].secondary_id),
            (&b"77"[..], 4)
        );
        assert_eq!(
            (e[1].primary_id.as_slice(), e[1].secondary_id),
            (&b"2"[..], 0)
        );
    }
}
