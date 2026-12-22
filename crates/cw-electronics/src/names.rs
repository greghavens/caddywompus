//! The §2.4 name rules and the §2.5 lookup case rules.
//!
//! §2.4 gives, per object kind: the storage case, the forbidden characters and the
//! uniqueness rule. This module holds the syntax half as pure predicates plus the
//! storage-case helpers; the collections turn a refusal into an [`EcadError`](crate::error::EcadError)
//! with code 3 (caller error). Uniqueness (the third column) is enforced by the
//! collections themselves, at the case sensitivity §2.5 prescribes.
//!
//! §2.5: `itemByName` compares case-insensitively for Elements, Instances, Parts, Nets,
//! DeviceSets, Devices, Packages, Symbols, Pins, Pads, Smds, Gates, Technologies,
//! Modules (a trailing `.mod` is ignored), ModuleInstances, Ports, Classes, VariantDefs,
//! Variants, InstancePins, ContactRefs and MetaAttributes; it compares exactly
//! (case-sensitive) for Layers, Signals, Sheets, `Board.contactRefByName`,
//! IndexedAttributes, `LibraryQueryResult.columnIndex` and
//! `IndexedDevice.refForTechnology`.

/// The §2.4 table's storage case for the "a–z uppercased" kinds: ASCII upper case.
/// Non-ASCII characters pass through unchanged (the kinds that forbid non-ASCII do so
/// in their own predicate).
#[must_use]
pub fn store_upper(name: &str) -> String {
    name.to_ascii_uppercase()
}

/// DeviceSet, Package and Symbol names (§2.4): uppercased on store; forbidden: empty,
/// space, `;`, `(`, `)`, `@`. Uniqueness: per kind in the library, case-insensitive;
/// the same name across kinds is allowed.
#[must_use]
pub fn device_set_package_symbol_name_ok(name: &str) -> bool {
    !name.is_empty() && !name.contains([' ', ';', '(', ')', '@'])
}

/// Device names (§2.4): uppercased on store; forbidden: space, `;`. Empty is allowed.
/// Uniqueness: per device set.
#[must_use]
pub fn device_name_ok(name: &str) -> bool {
    !name.contains([' ', ';'])
}

/// Technology names (§2.4): stored upper case; forbidden: space, `;`, `*`, `?`, DEL
/// (0x7F), control chars and any non-ASCII character. `""` is the default technology
/// and is allowed. Uniqueness: per device, case-insensitive.
#[must_use]
pub fn technology_name_ok(name: &str) -> bool {
    name.chars().all(|c| {
        c.is_ascii() && !matches!(c, ' ' | ';' | '*' | '?' | '\u{7F}' | '\u{00}'..='\u{1F}')
    })
}

/// DeviceSet/Module/Instance prefixes (§2.4): uppercased on store; forbidden: space,
/// `;`, `:`, `&`.
#[must_use]
pub fn prefix_ok(name: &str) -> bool {
    !name.contains([' ', ';', ':', '&'])
}

/// Gate, Pin, Pad and SMD names (§2.4): uppercased on store; forbidden: empty, space,
/// `;`. Uniqueness: per device set / symbol / package; pads and SMDs share one
/// namespace.
#[must_use]
pub fn gate_pin_pad_smd_name_ok(name: &str) -> bool {
    !name.is_empty() && !name.contains([' ', ';'])
}

/// Part, instance and module-instance names (§2.4): uppercased on store; forbidden:
/// space, `;`, `:`, `&`. Uniqueness: across parts, module instances and groups of the
/// same schematic or module. (Empty is not listed as forbidden here, but the creators
/// treat `""` as "generate a name" — §8, §10 — so an explicitly empty name never
/// reaches this predicate.)
#[must_use]
pub fn part_instance_module_instance_name_ok(name: &str) -> bool {
    !name.contains([' ', ';', ':', '&'])
}

/// Module names (§2.4): uppercased on store; forbidden: empty, space, `;`, `:`, `&`.
/// Uniqueness: per schematic.
#[must_use]
pub fn module_name_ok(name: &str) -> bool {
    !name.is_empty() && !name.contains([' ', ';', ':', '&'])
}

/// Port names (§2.4): uppercased on store; forbidden: empty, space, `;`, `:`; the bus
/// syntax must be valid (see [`bus_spec_ok`]). Uniqueness: per module. Note the `:`
/// ban rules out the `ALIAS:` bus prefix on ports.
#[must_use]
pub fn port_name_ok(name: &str) -> bool {
    !name.is_empty() && !name.contains([' ', ';', ':']) && bus_spec_ok(name)
}

/// Signal names (§2.4): stored as given (no case change); forbidden: empty, space,
/// `;` — and `:` on a linked board when the signal has a schematic net. Uniqueness:
/// exact, case-sensitive.
#[must_use]
pub fn signal_name_ok(name: &str, linked_board_with_schematic_net: bool) -> bool {
    if name.is_empty() || name.contains([' ', ';']) {
        return false;
    }
    !linked_board_with_schematic_net || !name.contains(':')
}

/// The §2.4 net-class name normalisation: whitespace normalised (trimmed, runs of
/// internal whitespace collapsed to a single space).
#[must_use]
pub fn normalize_net_class_name(name: &str) -> String {
    let mut out = String::with_capacity(name.len());
    let mut in_space = false;
    for c in name.chars() {
        if c.is_whitespace() {
            in_space = true;
        } else {
            if in_space && !out.is_empty() {
                out.push(' ');
            }
            in_space = false;
            out.push(c);
        }
    }
    out
}

/// Net class names (§2.4): whitespace normalised; forbidden: empty, and a whole
/// number like `7` or `-7`. Uniqueness: case-insensitive.
#[must_use]
pub fn net_class_name_ok(name: &str) -> bool {
    let normalized = normalize_net_class_name(name);
    !normalized.is_empty() && normalized.parse::<i64>().is_err()
}

/// Layer names (§2.4): stored as given; forbidden: empty, any whitespace.
/// Uniqueness: case-sensitive.
#[must_use]
pub fn layer_name_ok(name: &str) -> bool {
    !name.is_empty() && !name.chars().any(char::is_whitespace)
}

/// The §2.4/§15.1 reserved attribute names: refused in any case. Eighteen names,
/// listed alphabetically by the spec.
pub const RESERVED_ATTRIBUTE_NAMES: [&str; 18] = [
    "ASSEMBLY_VARIANT",
    "CONTACT_XREF",
    "DRAWING_NAME",
    "GATE",
    "LAST_DATE_TIME",
    "MODULE",
    "NAME",
    "PART",
    "PLOT_DATE_TIME",
    "SHEET",
    "SHEET_HEADLINE",
    "SHEET_TOTAL",
    "SHEETNR",
    "SHEETNR_TOTAL",
    "SHEETS",
    "SHEETS_TOTAL",
    "VALUE",
    "XREF",
];

/// True when `name` is one of the 18 reserved attribute names (§15.1), any case.
#[must_use]
pub fn reserved_attribute_name(name: &str) -> bool {
    let upper = store_upper(name);
    RESERVED_ATTRIBUTE_NAMES.contains(&upper.as_str())
}

/// Attribute names (§2.4, §15.1): stored upper case; forbidden: empty; only ASCII
/// letters, digits, `_`, `-`, `#`; may not start with `-`; reserved names refused in
/// any case. Uniqueness: case-insensitive (for document/part owners no case-insensitive
/// clash with any name in the collection; for a part the device-provided names count).
#[must_use]
pub fn attribute_name_ok(name: &str) -> bool {
    if name.is_empty() || name.starts_with('-') || reserved_attribute_name(name) {
        return false;
    }
    name.chars()
        .all(|c| c.is_ascii_alphanumeric() || matches!(c, '_' | '-' | '#'))
}

/// Assembly variant names (§2.4): trimmed on store; forbidden: empty and the exact
/// text `Base Variant`. Uniqueness: case-insensitive per schematic/module.
#[must_use]
pub fn variant_name_ok(name: &str) -> bool {
    let trimmed = name.trim();
    !trimmed.is_empty() && trimmed != "Base Variant"
}

/// The trimmed storage form of a variant name (§2.4).
#[must_use]
pub fn store_variant_name(name: &str) -> String {
    name.trim().to_owned()
}

/// Sheet names (§2.4): any text; uniqueness is not required. Always valid.
#[must_use]
pub fn sheet_name_ok(_name: &str) -> bool {
    true
}

/// The drawn pin name (§2.4): characters from `@` onward are not drawn, so `GND@1`
/// and `GND@2` both show `GND`. A name without `@` shows in full.
#[must_use]
pub fn pin_display_name(name: &str) -> &str {
    match name.find('@') {
        Some(i) => &name[..i],
        None => name,
    }
}

/// The case an `itemByName` lookup of §2.5 uses for a collection.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum LookupCase {
    /// Case-insensitive comparison (the §2.5 list of collections).
    CaseInsensitive,
    /// Exact, case-sensitive comparison (the §2.5 exception list).
    Exact,
}

/// The §2.5 collections whose `itemByName` compares case-insensitively. Modules also
/// ignore a trailing `.mod` (see [`strip_module_suffix`]).
pub const CASE_INSENSITIVE_COLLECTIONS: [&str; 22] = [
    "Elements",
    "Instances",
    "Parts",
    "Nets",
    "DeviceSets",
    "Devices",
    "Packages",
    "Symbols",
    "Pins",
    "Pads",
    "Smds",
    "Gates",
    "Technologies",
    "Modules",
    "ModuleInstances",
    "Ports",
    "Classes",
    "VariantDefs",
    "Variants",
    "InstancePins",
    "ContactRefs",
    "MetaAttributes",
];

/// The §2.5 collections whose `itemByName` compares exactly (case-sensitive).
pub const EXACT_COLLECTIONS: [&str; 7] = [
    "Layers",
    "Signals",
    "Sheets",
    "Board.contactRefByName",
    "IndexedAttributes",
    "LibraryQueryResult.columnIndex",
    "IndexedDevice.refForTechnology",
];

/// The lookup case §2.5 prescribes for a collection name; unknown collections default
/// to case-insensitive (the §2.5 list is the general rule, the exceptions listed).
#[must_use]
pub fn lookup_case(collection: &str) -> LookupCase {
    if EXACT_COLLECTIONS.contains(&collection) {
        LookupCase::Exact
    } else {
        LookupCase::CaseInsensitive
    }
}

/// The comparison §2.5 prescribes: case-insensitive equality, or exact equality.
#[must_use]
pub fn name_matches(case: LookupCase, stored: &str, query: &str) -> bool {
    match case {
        LookupCase::CaseInsensitive => stored.eq_ignore_ascii_case(query),
        LookupCase::Exact => stored == query,
    }
}

/// Modules' `itemByName` ignores a trailing `.mod`, any case (§2.5): `AMP.mod` finds
/// `AMP`.
#[must_use]
pub fn strip_module_suffix(name: &str) -> &str {
    if has_module_suffix(name) {
        &name[..name.len() - 4]
    } else {
        name
    }
}

/// True when `name` ends in `.mod` (any case).
#[must_use]
pub fn has_module_suffix(name: &str) -> bool {
    name.len() >= 4
        && name.is_char_boundary(name.len() - 4)
        && name[name.len() - 4..].eq_ignore_ascii_case(".mod")
}

/// True when `spec` is a valid bus specification (§9.3; the grammar is
/// [`BusSpec::parse`](crate::bus::BusSpec::parse)).
#[must_use]
pub fn bus_spec_ok(spec: &str) -> bool {
    crate::bus::BusSpec::parse(spec).is_ok()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn library_kind_names() {
        assert!(device_set_package_symbol_name_ok("7400"));
        assert!(!device_set_package_symbol_name_ok(""));
        assert!(!device_set_package_symbol_name_ok("A B"));
        assert!(!device_set_package_symbol_name_ok("A;B"));
        assert!(!device_set_package_symbol_name_ok("A(B)"));
        assert!(!device_set_package_symbol_name_ok("A@B"));
        assert!(device_name_ok(""));
        assert!(device_name_ok("7400"));
        assert!(!device_name_ok("74 00"));
        assert!(!device_name_ok("74;00"));
    }

    #[test]
    fn technology_names_forbid_the_documented_set() {
        assert!(technology_name_ok(""));
        assert!(technology_name_ok("TTL54"));
        assert!(!technology_name_ok("TTL 54"));
        assert!(!technology_name_ok("TTL;54"));
        assert!(!technology_name_ok("TTL*"));
        assert!(!technology_name_ok("TTL?"));
        assert!(!technology_name_ok("TTL\u{7F}"));
        assert!(!technology_name_ok("TTL\u{1}"));
        assert!(!technology_name_ok("TTLé"));
    }

    #[test]
    fn prefix_and_part_names() {
        assert!(prefix_ok("74_"));
        assert!(!prefix_ok("74 "));
        assert!(!prefix_ok("74;"));
        assert!(!prefix_ok("74:"));
        assert!(!prefix_ok("74&"));
        assert!(part_instance_module_instance_name_ok("R1"));
        assert!(!part_instance_module_instance_name_ok("R 1"));
        assert!(!module_name_ok(""));
        assert!(module_name_ok("AMP"));
        assert!(!module_name_ok("AM P"));
    }

    #[test]
    fn port_names_allow_bus_syntax_but_no_colon() {
        assert!(port_name_ok("D[0..7]"));
        assert!(port_name_ok("A,B,C"));
        assert!(port_name_ok("D0"));
        assert!(!port_name_ok(""));
        assert!(!port_name_ok("D 0"));
        assert!(!port_name_ok("D;0"));
        assert!(!port_name_ok("ALIAS:D[0..7]"));
        assert!(!port_name_ok("D[0.."));
    }

    #[test]
    fn signal_names_depend_on_the_linked_board_flag() {
        assert!(signal_name_ok("GND", false));
        assert!(signal_name_ok("GND:1", false));
        assert!(!signal_name_ok("GND:1", true));
        assert!(!signal_name_ok("", false));
        assert!(!signal_name_ok("G ND", false));
        assert!(!signal_name_ok("G;ND", false));
    }

    #[test]
    fn net_class_names_normalise_whitespace_and_refuse_whole_numbers() {
        assert!(net_class_name_ok("Default"));
        assert!(net_class_name_ok("  Power   Rail  "));
        assert_eq!(normalize_net_class_name("  Power   Rail  "), "Power Rail");
        assert!(!net_class_name_ok("7"));
        assert!(!net_class_name_ok("-7"));
        assert!(!net_class_name_ok("  "));
        // A number glued to text is fine.
        assert!(net_class_name_ok("7Power"));
    }

    #[test]
    fn layer_names_are_case_sensitive_and_whitespace_free() {
        assert!(layer_name_ok("Top"));
        assert!(!layer_name_ok(""));
        assert!(!layer_name_ok("Inner 1"));
        assert!(!layer_name_ok("\t"));
        assert_eq!(lookup_case("Layers"), LookupCase::Exact);
        assert_eq!(lookup_case("Top"), LookupCase::CaseInsensitive);
    }

    #[test]
    fn attribute_names_follow_the_syntax_and_reserved_list() {
        assert!(attribute_name_ok("SPICE_PREFIX"));
        assert!(attribute_name_ok("MY-ATTR#1"));
        assert!(!attribute_name_ok(""));
        assert!(!attribute_name_ok("-LEADING"));
        assert!(!attribute_name_ok("HAS SPACE"));
        assert!(!attribute_name_ok("HAS.SLASH"));
        assert!(reserved_attribute_name("gate"));
        assert!(reserved_attribute_name("XREF"));
        assert!(!attribute_name_ok("gate"));
        assert!(!attribute_name_ok("value"));
        assert!(attribute_name_ok("GATES"));
    }

    #[test]
    fn variant_and_sheet_names() {
        assert!(variant_name_ok("RevA"));
        assert_eq!(store_variant_name("  RevA  "), "RevA");
        assert!(!variant_name_ok("  "));
        assert!(!variant_name_ok("Base Variant"));
        assert!(variant_name_ok("Base Variants"));
        assert!(sheet_name_ok("anything at all"));
        assert!(sheet_name_ok(""));
    }

    #[test]
    fn pin_display_drops_everything_from_at_onward() {
        assert_eq!(pin_display_name("GND@1"), "GND");
        assert_eq!(pin_display_name("GND@2"), "GND");
        assert_eq!(pin_display_name("GND"), "GND");
        assert_eq!(pin_display_name("@1"), "");
    }

    #[test]
    fn lookup_cases_follow_the_two_lists() {
        assert_eq!(lookup_case("Elements"), LookupCase::CaseInsensitive);
        assert_eq!(lookup_case("ModuleInstances"), LookupCase::CaseInsensitive);
        assert_eq!(lookup_case("Signals"), LookupCase::Exact);
        assert_eq!(lookup_case("Sheets"), LookupCase::Exact);
        assert_eq!(
            lookup_case("LibraryQueryResult.columnIndex"),
            LookupCase::Exact
        );
        assert!(name_matches(LookupCase::CaseInsensitive, "GND", "gnd"));
        assert!(!name_matches(LookupCase::Exact, "GND", "gnd"));
        assert!(name_matches(LookupCase::Exact, "GND", "GND"));
    }

    #[test]
    fn module_lookup_ignores_the_trailing_mod_suffix() {
        assert_eq!(strip_module_suffix("AMP.mod"), "AMP");
        assert_eq!(strip_module_suffix("AMP.MOD"), "AMP");
        assert_eq!(strip_module_suffix("AMP"), "AMP");
        assert_eq!(strip_module_suffix(".mod"), "");
        assert!(has_module_suffix("AMP.mod"));
        assert!(has_module_suffix(".mod"));
        assert!(!has_module_suffix("AM"));
    }

    #[test]
    fn module_suffix_is_char_safe() {
        assert_eq!(strip_module_suffix("ampé"), "ampé");
        assert_eq!(strip_module_suffix("éé.mod"), "éé");
        assert!(!has_module_suffix("aé"));
    }

    #[test]
    fn bus_specs_follow_the_bus_grammar() {
        assert!(bus_spec_ok("D[0..7]"));
        assert!(bus_spec_ok("A,B,C"));
        assert!(bus_spec_ok("D[0..3],E[4..7]"));
        assert!(bus_spec_ok("D[3]"));
        assert!(bus_spec_ok("ALIAS:D[0..7]"));
        assert!(!bus_spec_ok("D[7..0]"), "descending ranges are refused");
        assert!(!bus_spec_ok("D[0..x]"));
        assert!(!bus_spec_ok("D[]"));
        assert!(!bus_spec_ok("D[0..7"));
        assert!(bus_spec_ok("A,,B"), "empty items are skipped");
        assert!(!bus_spec_ok(""));
        assert!(!bus_spec_ok(":D[0..7]"));
    }
}
