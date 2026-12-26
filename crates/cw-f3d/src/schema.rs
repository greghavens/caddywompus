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

/// Core modules: the add-ins whose own manifests declare them core. A type whose module is
/// one of these never carries a base section of its own; it is the type whose data the
/// objects of other (non-core) modules embed. Matching is byte for byte, case included.
pub const CORE_MODULES: [&str; 29] = [
    "ACT",
    "AppUtils",
    "ASMInterface",
    "Body",
    "CommonData",
    "Component",
    "CustomTags",
    "DataModel",
    "DataPlugin",
    "Dimension",
    "EntityTracking",
    "FremontJs",
    "FusionConsumer",
    "Geometry",
    "JobManager",
    "NaAutomationAPI",
    "NeutronConsumer",
    "NeutronListener",
    "NeutronProducer",
    "NsBrowser",
    "PIM",
    "Scene",
    "TypeScript_Cam",
    "TypeScript_Core",
    "TypeScript_Drawing",
    "TypeScript_Electron",
    "TypeScript_Fusion",
    "TypeScript_Sim",
    "TypeScript_Volume",
];

/// Whether `module` is one of the [`CORE_MODULES`] (byte-exact).
#[must_use]
pub fn is_core_module(module: &[u8]) -> bool {
    CORE_MODULES.iter().any(|m| m.as_bytes() == module)
}

/// The type whose embedded base section an object of concrete type `type_index` carries, and
/// so whether the object has a secondary-index entry.
///
/// An object has a base section, and a secondary entry pointing at it, exactly when its
/// concrete type's module is not core ([`is_core_module`]: application modules such as
/// `Fusion`, `MSketch` and `Animation`, other add-ins such as CAM or simulation, the empty
/// module and unknown modules alike) and some ancestor's module is core; the section is that
/// of the nearest core ancestor. Objects of core-module types never have one, even when an
/// ancestor is in another core module.
#[must_use]
pub fn base_section_type(
    types: &[TypeEntry],
    hierarchy: &TypeHierarchy,
    type_index: usize,
) -> Option<usize> {
    let ty = types.get(type_index)?;
    if is_core_module(ty.module.as_bytes()) {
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
            ty("act", "root", "ACT"),
            ty("on-act", "act", "Fusion"),
            ty("browser", "data", "BrowserAddInIdentifier"),
            ty("on-browser", "browser", "Fusion"),
            ty("unnamed", "common", ""),
            ty("lower", "common", "commondata"),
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
        // No core ancestor: none.
        assert_eq!(base_section_type(&types, &h, 7), None);
        // Any non-core module carries a section: other add-ins, the empty module, and modules
        // matched case-sensitively.
        assert_eq!(base_section_type(&types, &h, 8), Some(1));
        assert_eq!(base_section_type(&types, &h, 13), Some(1));
        assert_eq!(base_section_type(&types, &h, 14), Some(1));
        // ACT is core: its types carry none, and types below it carry its section.
        assert_eq!(base_section_type(&types, &h, 9), None);
        assert_eq!(base_section_type(&types, &h, 10), Some(9));
        // A module naming no add-in is non-core, so the search passes it to the core
        // ancestor above.
        assert_eq!(base_section_type(&types, &h, 11), Some(3));
        assert_eq!(base_section_type(&types, &h, 12), Some(3));
    }
}
