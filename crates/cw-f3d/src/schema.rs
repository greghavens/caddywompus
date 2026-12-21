//! Rules that tie the type table to the records: record tags and the secondary (base-section)
//! index.

use crate::meta::{TypeEntry, TypeHierarchy};

/// Record tags are this value plus the zero-based index of the type in the type table.
pub const TAG_BASE: u32 = 256;

/// The record tag of type number `type_index`, when it fits in 32 bits (tags are read as
/// 32-bit numbers, so a table can have at most `u32::MAX - TAG_BASE + 1` types).
#[must_use]
pub const fn tag_for_type(type_index: u32) -> Option<u32> {
    TAG_BASE.checked_add(type_index)
}

/// Whether `tag` is the tag of type number `type_index`.
#[must_use]
pub fn tag_names_type(tag: u32, type_index: usize) -> bool {
    type_for_tag(tag).is_some_and(|t| t as usize == type_index)
}

/// The type index a record tag names, when the tag is not below [`TAG_BASE`].
#[must_use]
pub const fn type_for_tag(tag: u32) -> Option<u32> {
    tag.checked_sub(TAG_BASE)
}

/// Application modules: their objects carry the data of a core-module ancestor type in an
/// embedded base section that the secondary index points to.
pub const APPLICATION_MODULES: [&str; 3] = ["Fusion", "MSketch", "Animation"];

/// Core modules: the modules whose base data an application object embeds.
pub const CORE_MODULES: [&str; 8] = [
    "CommonData",
    "Geometry",
    "Dimension",
    "EntityTracking",
    "Component",
    "Body",
    "Scene",
    "DataModel",
];

/// Whether `module` is one of the [`APPLICATION_MODULES`].
#[must_use]
pub fn is_application_module(module: &[u8]) -> bool {
    APPLICATION_MODULES.iter().any(|m| m.as_bytes() == module)
}

/// Whether `module` is one of the [`CORE_MODULES`].
#[must_use]
pub fn is_core_module(module: &[u8]) -> bool {
    CORE_MODULES.iter().any(|m| m.as_bytes() == module)
}

/// The type whose embedded base section an object of concrete type `type_index` carries, and
/// so whether the object has a secondary-index entry.
///
/// The rule (it holds for every object of every sample, without exception): an object has a
/// base section, and a secondary entry pointing at it, exactly when its concrete type belongs to
/// an application module and has an ancestor in a core module; the section is that of the
/// nearest such ancestor. Objects of core-module types never have one, even when an ancestor is
/// in another core module. Modules outside both lists (none seen) are treated as neither.
#[must_use]
pub fn base_section_type(
    types: &[TypeEntry],
    hierarchy: &TypeHierarchy,
    type_index: usize,
) -> Option<usize> {
    let ty = types.get(type_index)?;
    if !is_application_module(ty.module.as_bytes()) {
        return None;
    }
    hierarchy
        .ancestors(type_index)
        .find(|&a| is_core_module(types[a].module.as_bytes()))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn ty(id: &str, parent: &str, module: &str) -> TypeEntry {
        TypeEntry {
            id: id.into(),
            parent: parent.into(),
            module: module.into(),
            ..TypeEntry::default()
        }
    }

    #[test]
    fn tags_are_offset_indexes() {
        assert_eq!(tag_for_type(129), Some(385));
        assert_eq!(tag_for_type(u32::MAX), None);
        assert!(tag_names_type(385, 129));
        assert!(!tag_names_type(255, usize::MAX));
        assert_eq!(type_for_tag(385), Some(129));
        assert_eq!(type_for_tag(255), None);
    }

    #[test]
    fn secondary_rule() {
        let types = vec![
            ty("root", "", ""),
            ty("common", "root", "CommonData"),
            ty("geom", "common", "Geometry"),
            ty("data", "geom", "DataModel"),
            ty("app-base", "data", "Fusion"),
            ty("app", "app-base", "Fusion"),
            ty("sketch", "app", "MSketch"),
            ty("orphan", "root", "Fusion"),
            ty("other", "common", "CAM"),
        ];
        let h = TypeHierarchy::new(&types).unwrap();
        // Core types never carry a section.
        assert_eq!(base_section_type(&types, &h, 1), None);
        assert_eq!(base_section_type(&types, &h, 2), None);
        assert_eq!(base_section_type(&types, &h, 3), None);
        // Application types carry their nearest core ancestor's section, including when that
        // ancestor is in the DataModel module.
        assert_eq!(base_section_type(&types, &h, 4), Some(3));
        assert_eq!(base_section_type(&types, &h, 5), Some(3));
        assert_eq!(base_section_type(&types, &h, 6), Some(3));
        // No core ancestor, or a module outside both lists: none.
        assert_eq!(base_section_type(&types, &h, 7), None);
        assert_eq!(base_section_type(&types, &h, 8), None);
    }
}
