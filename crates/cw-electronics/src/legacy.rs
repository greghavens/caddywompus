//! Legacy design-rule parameters and the built-in rules that hold them.
//!
//! A legacy rule set names its values by parameter (`mdWireWire = 8mil` in a text
//! rule file, `<param name=... value=.../>` in an XML one). The engine keeps a fixed
//! table from each built-in rule identity to the parameters it holds, each with a
//! kind: a length (the rule's main value), a factor (the matched-lengths gap
//! factor), or a sizing parameter (annular ring, solder mask, stencil).
//!
//! [`set_rule_value_by_name`] applies one parameter to every built-in rule that
//! holds it, as the engine does when it reads a legacy rule file:
//!
//! * **Length:** read with [`parse_length`], a bare number in inches. An unreadable
//!   value fails. A value equal to the rule's main value (0 when unset) changes
//!   nothing. A value of 0 or more becomes the main value and clears the rule's
//!   priority to -1; for every rule but matched lengths (identity 20) it also
//!   becomes the preferred value.
//! * **Factor:** read as a decimal number; only a matched-lengths rule takes it, and
//!   an unreadable value is ignored without failing.
//! * **Sizing:** by parameter prefix. Annular ring: `rlMin` minimum, `rlMax`
//!   maximum, `rv` fraction, `useDiameter` (the inner pad ring follows the outer one
//!   when bit 2 is set, the inner via ring when bit 16 is set; the whole value is
//!   also kept as the design's `useDiameter`), `removeAnnularRing` (non-zero removes
//!   non-functional pads). Solder mask and stencil: `mlMin` minimum, `mlMax`
//!   maximum, `mv` fraction; the solder mask's other parameter is its via tenting
//!   limit. Lengths read as above, fractions as decimals, flags as whole numbers;
//!   anything unreadable fails.
//!
//! Once one rule fails, the later rules holding the same parameter are not tried.
//! A `skip` mask leaves kinds alone: 1 lengths and factors, 2 annular rings,
//! 4 solder masks, 8 stencils.
//!
//! Writing a rule file back goes the other way for lengths and the gap factor
//! only ([`legacy_params`]): lengths carry their unit, so they read back as
//! written; sizing parameters live in the rules themselves and are not written.

use crate::rule::{Rule, RuleSet, Sizing};
use crate::scope::{LengthUnit, format_length, parse_length};
use crate::stackup::DesignRules;

/// How a legacy parameter is held by its rule.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ParamKind {
    /// A length: the rule's main value.
    Length,
    /// The matched-lengths gap factor.
    Factor,
    /// A sizing parameter of an annular ring, solder mask or stencil rule.
    Sizing,
}

use ParamKind::{Factor, Length, Sizing as Sz};

/// Each built-in rule identity with the legacy parameters it holds, in the engine's
/// order.
pub const LEGACY_PARAMS: [(u8, &[(&str, ParamKind)]); 24] = [
    (0, &[("mdWireWire", Length)]),
    (1, &[("mdWirePad", Length)]),
    (2, &[("mdWireVia", Length)]),
    (3, &[("mdPadPad", Length)]),
    (4, &[("mdPadVia", Length)]),
    (5, &[("mdViaVia", Length)]),
    (6, &[("mdSmdPad", Length)]),
    (7, &[("mdSmdVia", Length)]),
    (8, &[("mdSmdSmd", Length)]),
    (9, &[("mdCopperDimension", Length)]),
    (12, &[("mdDrill", Length)]),
    (14, &[("msWidth", Length)]),
    (15, &[("msDrill", Length)]),
    (
        20,
        &[("dpMaxLengthDifference", Length), ("dpGapFactor", Factor)],
    ),
    (
        26,
        &[("rlMinPadTop", Sz), ("rlMaxPadTop", Sz), ("rvPadTop", Sz)],
    ),
    (
        27,
        &[
            ("rlMinPadBottom", Sz),
            ("rlMaxPadBottom", Sz),
            ("rvPadBottom", Sz),
        ],
    ),
    (
        28,
        &[
            ("rlMinPadInner", Sz),
            ("rlMaxPadInner", Sz),
            ("rvPadInner", Sz),
            ("useDiameter", Sz),
        ],
    ),
    (
        29,
        &[
            ("rlMinViaOuter", Sz),
            ("rlMaxViaOuter", Sz),
            ("rvViaOuter", Sz),
        ],
    ),
    (
        30,
        &[
            ("rlMinViaInner", Sz),
            ("rlMaxViaInner", Sz),
            ("rvViaInner", Sz),
            ("useDiameter", Sz),
        ],
    ),
    (
        31,
        &[
            ("rlMinMicroViaOuter", Sz),
            ("rlMaxMicroViaOuter", Sz),
            ("rvMicroViaOuter", Sz),
        ],
    ),
    (
        32,
        &[
            ("rlMinMicroViaInner", Sz),
            ("rlMaxMicroViaInner", Sz),
            ("rvMicroViaInner", Sz),
        ],
    ),
    (33, &[("removeAnnularRing", Sz)]),
    (
        34,
        &[
            ("mlMinStopFrame", Sz),
            ("mlMaxStopFrame", Sz),
            ("mvStopFrame", Sz),
            ("mlViaStopLimit", Sz),
        ],
    ),
    (
        35,
        &[
            ("mlMinCreamFrame", Sz),
            ("mlMaxCreamFrame", Sz),
            ("mvCreamFrame", Sz),
        ],
    ),
];

/// The matched-lengths built-in identity, whose length is not a preferred value.
const MATCHED_LENGTHS: u8 = 20;

/// The (identity, kind) entries holding a parameter, in table order.
#[must_use]
pub fn holders(name: &str) -> Vec<(u8, ParamKind)> {
    LEGACY_PARAMS
        .iter()
        .filter_map(|(id, ps)| ps.iter().find(|p| p.0 == name).map(|p| (*id, p.1)))
        .collect()
}

fn length(v: &str) -> Option<i32> {
    parse_length(v, LengthUnit::Inch)
}

fn whole(v: &str) -> Option<i32> {
    v.trim().parse::<i32>().ok()
}

fn decimal(v: &str) -> Option<f64> {
    v.trim().parse::<f64>().ok()
}

fn set_length_or_factor(rule: &mut Rule, id: u8, kind: ParamKind, value: &str) -> bool {
    match kind {
        Length => {
            let Some(v) = length(value) else {
                return false;
            };
            if rule.value.unwrap_or(0) == v {
                return true;
            }
            if v >= 0 {
                rule.value = Some(v);
                rule.priority = -1;
                if id != MATCHED_LENGTHS {
                    rule.preferred = Some(v);
                }
            }
            true
        }
        Factor => {
            if let Some(g) = decimal(value)
                && id == MATCHED_LENGTHS
            {
                rule.gap_factor = Some(g);
            }
            true
        }
        Sz => false,
    }
}

fn set_sizing(rule: &mut Rule, id: u8, name: &str, value: &str, design: &mut DesignRules) -> bool {
    let s = rule.sizing.get_or_insert_with(Sizing::default);
    let ring = (26..=33).contains(&id);
    let (min, max, frac) = if ring {
        ("rlMin", "rlMax", "rv")
    } else {
        ("mlMin", "mlMax", "mv")
    };
    if name.starts_with(min) {
        return length(value).map(|v| s.minimum = v).is_some();
    }
    if name.starts_with(max) {
        return length(value).map(|v| s.maximum = v).is_some();
    }
    if name.starts_with(frac) {
        return decimal(value).map(|f| s.percentage = f).is_some();
    }
    match (ring, id, name) {
        (true, _, "useDiameter") => {
            let Some(n) = whole(value) else {
                return false;
            };
            design.set("useDiameter", &(n & 0xff).to_string());
            match id {
                28 => s.match_outer = Some(n & 2 != 0),
                30 => s.match_outer = Some(n & 16 != 0),
                _ => return false,
            }
            true
        }
        (true, 33, "removeAnnularRing") => whole(value)
            .map(|n| s.remove_nf_pads = Some(n != 0))
            .is_some(),
        (false, 34, _) => length(value).map(|v| s.tent_vias = Some(v)).is_some(),
        _ => false,
    }
}

/// Applies one legacy parameter to the built-in rules holding it.
///
/// Returns `None` when no built-in rule holds the parameter, otherwise whether
/// every rule tried took it. A holder missing from the rule set is passed over.
pub fn set_rule_value_by_name(
    set: &mut RuleSet,
    design: &mut DesignRules,
    name: &str,
    value: &str,
    skip: u32,
) -> Option<bool> {
    let entries = holders(name);
    if entries.is_empty() {
        return None;
    }
    let mut ok = true;
    for (id, kind) in entries {
        let Some(rule) = set.builtin_mut(id) else {
            continue;
        };
        let skipped = match kind {
            Length | Factor => skip & 1 != 0,
            Sz => match id {
                26..=33 => skip & 2 != 0,
                34 => skip & 4 != 0,
                _ => skip & 8 != 0,
            },
        };
        if skipped {
            continue;
        }
        if !ok {
            continue;
        }
        ok = match kind {
            Sz => set_sizing(rule, id, name, value, design),
            _ => set_length_or_factor(rule, id, kind, value),
        };
    }
    Some(ok)
}

/// The built-in identities whose legacy parameters are written back, in the order
/// a rule file writes them. Sizing parameters are never written back.
pub const WRITE_ORDER: [u8; 18] = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 12, 14, 15, 20, 22, 23, 24, 25];

/// A legacy parameter value as a rule file writes it.
#[derive(Clone, Debug, PartialEq)]
pub enum LegacyValue {
    /// A length in internal units (an unset main value is 0).
    Length(i32),
    /// The matched-lengths gap factor.
    Factor(f64),
}

/// The legacy parameters the built-in rules hold, in write order: each length
/// parameter of a present built-in rule, and the gap factor of a matched-lengths
/// rule that has one.
#[must_use]
pub fn legacy_params(set: &RuleSet) -> Vec<(&'static str, LegacyValue)> {
    let mut out = Vec::new();
    for id in WRITE_ORDER {
        let Some(rule) = set.builtin(id) else {
            continue;
        };
        let Some((_, params)) = LEGACY_PARAMS.iter().find(|(i, _)| *i == id) else {
            continue;
        };
        for (name, kind) in *params {
            match kind {
                Length => out.push((*name, LegacyValue::Length(rule.value.unwrap_or(0)))),
                Factor if rule.kind.0 == 12 => {
                    if let Some(g) = rule.gap_factor {
                        out.push((*name, LegacyValue::Factor(g)));
                    }
                }
                _ => {}
            }
        }
    }
    out
}

/// The legacy parameter lines of a text rule file: `name = value`, lengths in
/// millimetres or mils as [`format_length`] writes them, the gap factor with six
/// decimals.
#[must_use]
pub fn write_text_params(set: &RuleSet) -> String {
    legacy_params(set)
        .into_iter()
        .map(|(n, v)| match v {
            LegacyValue::Length(l) => format!("{n} = {}\n", format_length(l)),
            LegacyValue::Factor(g) => format!("{n} = {g:.6}\n"),
        })
        .collect()
}

/// The legacy `<param>` entries of an XML rule file; the gap factor is written with
/// six decimals and its trailing zeros (and a bare point) dropped.
#[must_use]
pub fn write_xml_params(set: &RuleSet) -> String {
    legacy_params(set)
        .into_iter()
        .map(|(n, v)| {
            let value = match v {
                LegacyValue::Length(l) => format_length(l),
                LegacyValue::Factor(g) => trim_decimals(&format!("{g:.6}")),
            };
            format!("<param name=\"{n}\" value=\"{value}\"/>\n")
        })
        .collect()
}

fn trim_decimals(s: &str) -> String {
    match s.rfind('.') {
        Some(dot) => {
            let t = s.trim_end_matches('0');
            if t.len() == dot + 1 {
                s[..dot].to_owned()
            } else {
                t.to_owned()
            }
        }
        None => s.to_owned(),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::rule::RuleKind;

    fn builtin(kind: i32, id: u8) -> Rule {
        let mut r = Rule::new(RuleKind(kind), RuleKind(kind).is_unary());
        r.builtin = Some(id);
        r.priority = 3;
        r
    }

    fn set_with(ids: &[(i32, u8)]) -> RuleSet {
        let mut s = RuleSet::default();
        for &(k, id) in ids {
            s.push(builtin(k, id));
        }
        s
    }

    #[test]
    fn lengths_set_main_and_preferred_values_and_clear_the_priority() {
        let mut set = set_with(&[(0, 3), (12, 20)]);
        let mut d = DesignRules::new();
        assert_eq!(
            set_rule_value_by_name(&mut set, &mut d, "mdPadPad", "8mil", 0),
            Some(true)
        );
        let r = set.builtin(3).unwrap();
        assert_eq!(
            (r.value, r.preferred, r.priority),
            (Some(65_024), Some(65_024), -1)
        );
        // A bare number is inches; matched lengths takes no preferred value.
        assert_eq!(
            set_rule_value_by_name(&mut set, &mut d, "dpMaxLengthDifference", "0.5", 0),
            Some(true)
        );
        let m = set.builtin(20).unwrap();
        assert_eq!((m.value, m.preferred), (Some(4_064_000), None));
    }

    #[test]
    fn an_equal_or_negative_length_changes_nothing_and_a_bad_one_fails() {
        let mut set = set_with(&[(0, 0)]);
        let mut d = DesignRules::new();
        // Equal to the unset value (0): nothing changes, priority kept.
        assert_eq!(
            set_rule_value_by_name(&mut set, &mut d, "mdWireWire", "0", 0),
            Some(true)
        );
        assert_eq!(set.builtin(0).unwrap().priority, 3);
        assert_eq!(
            set_rule_value_by_name(&mut set, &mut d, "mdWireWire", "-1mm", 0),
            Some(true)
        );
        assert_eq!(set.builtin(0).unwrap().value, None);
        assert_eq!(
            set_rule_value_by_name(&mut set, &mut d, "mdWireWire", "lots", 0),
            Some(false)
        );
        assert_eq!(
            set_rule_value_by_name(&mut set, &mut d, "mdWireWire", "3furlong", 0),
            Some(false)
        );
        assert_eq!(
            set_rule_value_by_name(&mut set, &mut d, "noSuchParam", "1", 0),
            None
        );
    }

    #[test]
    fn the_gap_factor_ignores_an_unreadable_value() {
        let mut set = set_with(&[(12, 20)]);
        let mut d = DesignRules::new();
        assert_eq!(
            set_rule_value_by_name(&mut set, &mut d, "dpGapFactor", "x", 0),
            Some(true)
        );
        assert_eq!(set.builtin(20).unwrap().gap_factor, None);
        assert_eq!(
            set_rule_value_by_name(&mut set, &mut d, "dpGapFactor", "2.5", 0),
            Some(true)
        );
        assert_eq!(set.builtin(20).unwrap().gap_factor, Some(2.5));
    }

    #[test]
    fn sizing_parameters_land_by_prefix() {
        let mut set = set_with(&[(15, 28), (15, 30), (15, 33), (16, 34), (17, 35)]);
        let mut d = DesignRules::new();
        for (n, v) in [
            ("rlMinViaInner", "8mil"),
            ("rlMaxViaInner", "20mil"),
            ("rvViaInner", "0.25"),
            ("mlViaStopLimit", "100mil"),
            ("mvCreamFrame", "0.1"),
            ("removeAnnularRing", "1"),
        ] {
            assert_eq!(
                set_rule_value_by_name(&mut set, &mut d, n, v, 0),
                Some(true),
                "{n}"
            );
        }
        let ring = set.builtin(30).unwrap().sizing.clone().unwrap();
        assert_eq!((ring.minimum, ring.maximum), (65_024, 162_560));
        assert!((ring.percentage - 0.25).abs() < 1e-12);
        let mask = set.builtin(34).unwrap().sizing.clone().unwrap();
        assert_eq!(mask.tent_vias, Some(812_800));
        let cream = set.builtin(35).unwrap().sizing.clone().unwrap();
        assert!((cream.percentage - 0.1).abs() < 1e-12);
        assert_eq!(
            set.builtin(33)
                .unwrap()
                .sizing
                .as_ref()
                .unwrap()
                .remove_nf_pads,
            Some(true)
        );
        assert_eq!(
            set_rule_value_by_name(&mut set, &mut d, "rvViaInner", "x", 0),
            Some(false)
        );
    }

    #[test]
    fn use_diameter_sets_the_inner_rings_by_bit_and_the_design_value() {
        let mut set = set_with(&[(15, 28), (15, 30)]);
        let mut d = DesignRules::new();
        assert_eq!(
            set_rule_value_by_name(&mut set, &mut d, "useDiameter", "13", 0),
            Some(true)
        );
        // 13 = 0b1101: bit 2 clear, bit 16 clear.
        let pad = set.builtin(28).unwrap().sizing.clone().unwrap();
        let via = set.builtin(30).unwrap().sizing.clone().unwrap();
        assert_eq!(
            (pad.match_outer, via.match_outer),
            (Some(false), Some(false))
        );
        assert_eq!(d.get("useDiameter"), Some("13"));
        assert_eq!(
            set_rule_value_by_name(&mut set, &mut d, "useDiameter", "18", 0),
            Some(true)
        );
        let pad = set.builtin(28).unwrap().sizing.clone().unwrap();
        let via = set.builtin(30).unwrap().sizing.clone().unwrap();
        assert_eq!((pad.match_outer, via.match_outer), (Some(true), Some(true)));
    }

    #[test]
    fn skip_masks_and_a_failure_stop_later_holders() {
        let mut set = set_with(&[(15, 28), (15, 30)]);
        let mut d = DesignRules::new();
        assert_eq!(
            set_rule_value_by_name(&mut set, &mut d, "rlMinPadInner", "1mm", 2),
            Some(true)
        );
        assert_eq!(
            set.builtin(28).unwrap().sizing,
            crate::rule::Sizing::for_kind(crate::rule::RuleKind(15))
        );
        // A bad useDiameter fails at the first holder; the second is not tried.
        assert_eq!(
            set_rule_value_by_name(&mut set, &mut d, "useDiameter", "x", 0),
            Some(false)
        );
        assert_eq!(
            set.builtin(30).unwrap().sizing,
            crate::rule::Sizing::for_kind(RuleKind(15))
        );
    }

    #[test]
    fn write_back_lists_lengths_and_the_gap_factor_in_order() {
        let mut set = set_with(&[(12, 20), (0, 3), (0, 0), (15, 30)]);
        let mut d = DesignRules::new();
        set_rule_value_by_name(&mut set, &mut d, "mdPadPad", "8mil", 0);
        set_rule_value_by_name(&mut set, &mut d, "dpMaxLengthDifference", "10mm", 0);
        set_rule_value_by_name(&mut set, &mut d, "dpGapFactor", "2.5", 0);
        assert_eq!(
            write_text_params(&set),
            "mdWireWire = 0mil\nmdPadPad = 8mil\ndpMaxLengthDifference = 10mm\ndpGapFactor = 2.500000\n"
        );
        assert_eq!(
            write_xml_params(&set),
            "<param name=\"mdWireWire\" value=\"0mil\"/>\n\
             <param name=\"mdPadPad\" value=\"8mil\"/>\n\
             <param name=\"dpMaxLengthDifference\" value=\"10mm\"/>\n\
             <param name=\"dpGapFactor\" value=\"2.5\"/>\n"
        );
        assert_eq!(trim_decimals("3.000000"), "3");
        // What is written reads back to the same values.
        let mut again = set_with(&[(12, 20), (0, 3), (0, 0)]);
        for line in write_text_params(&set).lines() {
            let (n, v) = line.split_once(" = ").unwrap();
            assert_eq!(
                set_rule_value_by_name(&mut again, &mut d, n, v, 0),
                Some(true)
            );
        }
        assert_eq!(again.builtin(3).unwrap().value, Some(65_024));
        assert_eq!(again.builtin(20).unwrap().gap_factor, Some(2.5));
    }
}
