//! The built-in design rules a new board starts with.
//!
//! There are 36 built-in rules, identities 0 to 35. Identities follow the order
//! the rules are made, kind by kind: nine copper clearance rules (0–8), then one
//! rule each for dimension (9), restrict (10), solder-mask (11), drill distance
//! (12), keepout (13), copper width (14), drill size (15), acute angle (16), wire
//! stub (17), small gap (18), air-wire (19), matched lengths (20) and via restrict
//! (21), then four teardrop rules (22–25), eight annular ring rules (26–33), the
//! solder mask rule (34) and the stencil rule (35).
//!
//! Lengths are internal units (1 mil = 8128). Parameters this crate does not model
//! as fields yet (the annular ring, solder mask and stencil sizing) are kept as
//! their key and text in [`BuiltinRule::params`].

use crate::rule::{RingVariant, Rule, RuleKind, RuleSet, Sizing, SizingType};
use crate::rules::RuleOption;
use crate::scope::{LengthUnit, parse_length, parse_scope};

/// One built-in rule.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BuiltinRule {
    /// The built-in identity.
    pub id: u8,
    /// The kind.
    pub kind: i32,
    /// The name.
    pub name: &'static str,
    /// The priority within its kind.
    pub priority: i32,
    /// Whether it starts enabled.
    pub enabled: bool,
    /// The first scope, as script text.
    pub scope1: Option<&'static str>,
    /// The second scope, as script text.
    pub scope2: Option<&'static str>,
    /// The minimum value.
    pub value: Option<i32>,
    /// The preferred value.
    pub preferred: Option<i32>,
    /// Option bits besides the enabled bit.
    pub options: u32,
    /// The teardrop length and width ratios.
    pub ratios: Option<(f64, f64)>,
    /// The matched-lengths tolerance (kept as the main value) and gap factor.
    pub matched: Option<(i32, f64)>,
    /// Further parameters, key and text.
    pub params: &'static [(&'static str, &'static str)],
}

const MIL: i32 = 8128;

const fn clr(
    id: u8,
    a: &'static str,
    b: &'static str,
    same: bool,
    name: &'static str,
) -> BuiltinRule {
    BuiltinRule {
        id,
        kind: 0,
        name,
        priority: id as i32,
        enabled: true,
        scope1: Some(a),
        scope2: Some(b),
        value: Some(6 * MIL),
        preferred: Some(6 * MIL),
        options: if same { RuleOption::SAME_SIGNAL.0 } else { 0 },
        ratios: None,
        matched: None,
        params: &[],
    }
}

const fn one(
    id: u8,
    kind: i32,
    enabled: bool,
    value: Option<i32>,
    options: u32,
    name: &'static str,
) -> BuiltinRule {
    BuiltinRule {
        id,
        kind,
        name,
        priority: 0,
        enabled,
        scope1: None,
        scope2: None,
        value,
        preferred: value,
        options,
        ratios: None,
        matched: None,
        params: &[],
    }
}

const fn tear(
    id: u8,
    priority: i32,
    scope: &'static str,
    l: f64,
    w: f64,
    name: &'static str,
) -> BuiltinRule {
    BuiltinRule {
        id,
        kind: 14,
        name,
        priority,
        enabled: true,
        scope1: Some(scope),
        scope2: None,
        value: None,
        preferred: None,
        options: RuleOption::OMIT_VIOLATORS.0,
        ratios: Some((l, w)),
        matched: None,
        params: &[],
    }
}

const fn ring(
    id: u8,
    priority: i32,
    scope: &'static str,
    params: &'static [(&'static str, &'static str)],
    name: &'static str,
) -> BuiltinRule {
    BuiltinRule {
        id,
        kind: 15,
        name,
        priority,
        enabled: true,
        scope1: Some(scope),
        scope2: None,
        value: None,
        preferred: None,
        options: 0,
        ratios: None,
        matched: None,
        params,
    }
}

const fn pth(variant: &'static str) -> [(&'static str, &'static str); 7] {
    [
        ("rule_variant", variant),
        ("parameter_type", "calculated"),
        ("absolute", "10mil"),
        ("percentage", "0.25"),
        ("minimum", "10mil"),
        ("maximum", "20mil"),
        ("auto_resize", "no"),
    ]
}
const RING_TOP: [(&str, &str); 7] = pth("top_pth_pad");
const RING_BOTTOM: [(&str, &str); 7] = pth("bottom_pth_pad");
const RING_INNER: [(&str, &str); 8] = {
    let p = pth("inner_pth_pad");
    [
        p[0],
        p[1],
        p[2],
        p[3],
        p[4],
        p[5],
        p[6],
        ("match_outer", "no"),
    ]
};

/// The built-in rules in identity order.
pub const BUILTIN_RULES: [BuiltinRule; 36] = [
    clr(
        0,
        "is_wire_polygon",
        "is_wire_polygon",
        false,
        "copper-clearance-1",
    ),
    clr(
        1,
        "is_wire_polygon",
        "is_pad_smd",
        false,
        "copper-clearance-2",
    ),
    clr(2, "is_wire_polygon", "is_via", false, "copper-clearance-3"),
    clr(3, "is_pad_smd", "is_pad_smd", false, "copper-clearance-4"),
    clr(4, "is_pad_smd", "is_via", false, "copper-clearance-5"),
    clr(5, "is_via", "is_via", false, "copper-clearance-6"),
    clr(6, "is_smd", "is_pad", true, "copper-clearance-7"),
    clr(7, "is_smd", "is_via", true, "copper-clearance-8"),
    clr(8, "is_smd", "is_smd", true, "copper-clearance-9"),
    one(9, 3, true, Some(40 * MIL), 0, "dimension-clearance-1"),
    one(10, 5, true, Some(0), 0, "restrict-clearance-1"),
    one(
        11,
        2,
        false,
        Some(0),
        RuleOption::CHECK_NAME.0,
        "solder-mask-clearance-1",
    ),
    one(12, 4, true, Some(6 * MIL), 0, "drill-distance-1"),
    one(13, 1, true, Some(0), 0, "keepout-clearance-1"),
    one(14, 7, true, Some(6 * MIL), 0, "minimum-copper-width-1"),
    one(15, 6, true, Some(112_000), 0, "minimum-drill-size-1"),
    one(16, 8, false, None, 0, "acute-angle-1"),
    one(17, 11, true, None, 0, "wire-stub-1"),
    one(18, 10, true, None, 0, "small-gap-1"),
    one(19, 9, true, None, 0, "air-wire-1"),
    BuiltinRule {
        matched: Some((3_200_000, 2.5)),
        ..one(20, 12, true, None, 0, "matched-lengths-1")
    },
    one(21, 13, true, Some(0), 0, "via-restrict-clearance-1"),
    tear(22, 0, "is_via", 0.3, 0.7, "teardrop-1"),
    tear(23, 1, "is_pad", 0.3, 0.7, "teardrop-2"),
    tear(24, 2, "is_smd", 1.0, 2.0, "teardrop-3"),
    tear(25, 3, "is_wire_polygon", 0.3, 0.7, "teardrop-4"),
    ring(26, 0, "is_pad", &RING_TOP, "PTH Pads Top Annular Ring"),
    ring(
        27,
        1,
        "is_pad",
        &RING_BOTTOM,
        "PTH Pads Bottom Annular Ring",
    ),
    ring(28, 2, "is_pad", &RING_INNER, "PTH Pads Inner Annular Ring"),
    ring(
        29,
        3,
        "is_via",
        &[
            ("rule_variant", "outer_via"),
            ("parameter_type", "calculated"),
            ("absolute", "8mil"),
            ("percentage", "0.25"),
            ("minimum", "8mil"),
            ("maximum", "20mil"),
            ("auto_resize", "no"),
        ],
        "Vias Outer Annular Ring",
    ),
    ring(
        30,
        4,
        "is_via",
        &[
            ("rule_variant", "inner_via"),
            ("parameter_type", "calculated"),
            ("absolute", "8mil"),
            ("percentage", "0.25"),
            ("minimum", "8mil"),
            ("maximum", "20mil"),
            ("auto_resize", "no"),
            ("match_outer", "no"),
        ],
        "Vias Inner Annular Ring",
    ),
    ring(
        31,
        5,
        "is_via",
        &[
            ("rule_variant", "outer_micro_via"),
            ("parameter_type", "calculated"),
            ("absolute", "4mil"),
            ("percentage", "0.25"),
            ("minimum", "4mil"),
            ("maximum", "20mil"),
            ("auto_resize", "no"),
        ],
        "Micro Vias Outer Annular Ring",
    ),
    ring(
        32,
        6,
        "is_via",
        &[
            ("rule_variant", "inner_micro_via"),
            ("parameter_type", "calculated"),
            ("absolute", "4mil"),
            ("percentage", "0.25"),
            ("minimum", "4mil"),
            ("maximum", "20mil"),
            ("auto_resize", "no"),
            ("match_outer", "no"),
        ],
        "Micro Vias Inner Annular Ring",
    ),
    ring(
        33,
        7,
        "is_pad",
        &[
            ("rule_variant", "non_functional_pad"),
            ("remove_nf_pads", "no"),
        ],
        "Non-Functional Pads",
    ),
    BuiltinRule {
        kind: 16,
        params: &[
            ("parameter_type", "calculated"),
            ("absolute", "4mil"),
            ("percentage", "1"),
            ("minimum", "4mil"),
            ("maximum", "4mil"),
            ("auto_resize", "no"),
            ("auto_tent", "yes"),
            ("tent_vias", "32mil"),
        ],
        ..ring(34, 0, "is_pad_via", &[], "Solder Mask")
    },
    BuiltinRule {
        kind: 17,
        params: &[
            ("parameter_type", "calculated"),
            ("absolute", "0mil"),
            ("percentage", "0"),
            ("minimum", "0mil"),
            ("maximum", "0mil"),
            ("auto_resize", "no"),
        ],
        ..ring(35, 1, "is_smd", &[], "SMD Stencil")
    },
];

impl BuiltinRule {
    /// The rule this entry describes.
    #[must_use]
    pub fn to_rule(&self) -> Rule {
        let kind = RuleKind(self.kind);
        let mut r = Rule::new(kind, kind.is_unary());
        r.builtin = Some(self.id);
        r.name = self.name.to_owned();
        r.priority = self.priority;
        r.options = self.options | u32::from(self.enabled);
        r.scope1 = self.scope1.and_then(parse_scope);
        r.scope2 = self.scope2.and_then(parse_scope);
        r.value = self.value;
        r.preferred = self.preferred;
        if let Some((l, w)) = self.ratios {
            let base = if self.id == crate::rule::TRACE_TEARDROP_BUILTIN {
                2
            } else {
                0
            };
            r.teardrop[base] = Some(l);
            r.teardrop[base + 1] = Some(w);
        }
        if let Some((tol, g)) = self.matched {
            r.value = Some(tol);
            r.gap_factor = Some(g);
        }
        r.sizing = sizing(self.params);
        r
    }
}

/// The sizing parameters of a rule entry, or `None` when it has none.
fn sizing(params: &[(&str, &str)]) -> Option<Sizing> {
    if params.is_empty() {
        return None;
    }
    let len = |v: &str| parse_length(v, LengthUnit::Inch).unwrap_or(0);
    let yes = |v: &str| v == "yes";
    let mut s = Sizing::default();
    for &(k, v) in params {
        match k {
            "rule_variant" => s.variant = RingVariant::from_keyword(v),
            "parameter_type" => {
                s.parameter_type = match v {
                    "absolute" => SizingType::Absolute,
                    "calculated" => SizingType::Calculated,
                    _ => SizingType::Undefined,
                }
            }
            "absolute" => s.absolute = len(v),
            "percentage" => s.percentage = v.parse().unwrap_or(0.0),
            "minimum" => s.minimum = len(v),
            "maximum" => s.maximum = len(v),
            "auto_resize" => s.auto_resize = yes(v),
            "auto_tent" => s.auto_tent = yes(v),
            "tent_vias" => s.tent_vias = Some(len(v)),
            "match_outer" => s.match_outer = Some(yes(v)),
            "remove_nf_pads" => s.remove_nf_pads = Some(yes(v)),
            _ => {}
        }
    }
    Some(s)
}

/// The built-in rule set of a new board: each kind's rules in priority order.
#[must_use]
pub fn builtin_rule_set() -> RuleSet {
    let mut set = RuleSet::default();
    let mut rules: Vec<&BuiltinRule> = BUILTIN_RULES.iter().collect();
    rules.sort_by_key(|r| (r.kind, r.priority));
    for b in rules {
        set.push(b.to_rule());
    }
    set
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn identities_run_in_order_and_every_kind_has_a_rule() {
        for (i, b) in BUILTIN_RULES.iter().enumerate() {
            assert_eq!(usize::from(b.id), i);
        }
        let set = builtin_rule_set();
        for k in 0..18 {
            assert!(!set.rules(RuleKind(k)).is_empty(), "kind {k}");
        }
        let cc = set.rules(RuleKind(0));
        assert_eq!(cc.len(), 9);
        assert_eq!(cc[6].name, "copper-clearance-7");
        assert_ne!(cc[6].options & RuleOption::SAME_SIGNAL.0, 0);
        assert_eq!(cc[0].value, Some(48_768));
        assert_eq!(set.rules(RuleKind(15)).len(), 8);
    }

    #[test]
    fn built_in_rules_cannot_be_deleted_and_start_as_shipped() {
        let mut set = builtin_rule_set();
        assert_eq!(
            set.delete_by_name(RuleKind(0), "copper-clearance-1"),
            crate::rule::DeleteResult::BuiltinOnly
        );
        assert_eq!(set.rules(RuleKind(8))[0].options & 1, 0);
        assert_eq!(set.rules(RuleKind(2))[0].options & 1, 0);
        let t = &set.rules(RuleKind(14))[2];
        assert_eq!(t.teardrop, [None, None, Some(1.0), Some(2.0)]);
        let m = &set.rules(RuleKind(12))[0];
        assert_eq!(m.gap_factor, Some(2.5));
    }

    #[test]
    fn sizing_parameters_become_fields() {
        let set = builtin_rule_set();
        let via = set.builtin(30).and_then(|r| r.sizing.clone()).unwrap();
        assert_eq!(via.variant, Some(RingVariant::InnerVia));
        assert_eq!(via.parameter_type, SizingType::Calculated);
        assert_eq!(
            (via.absolute, via.minimum, via.maximum),
            (65_024, 65_024, 162_560)
        );
        assert!((via.percentage - 0.25).abs() < 1e-12);
        assert_eq!(via.match_outer, Some(false));
        let nf = set.builtin(33).and_then(|r| r.sizing.clone()).unwrap();
        assert_eq!(nf.remove_nf_pads, Some(false));
        let mask = set.builtin(34).and_then(|r| r.sizing.clone()).unwrap();
        assert!(mask.auto_tent);
        assert_eq!(mask.tent_vias, Some(260_096));
        assert!(set.builtin(0).unwrap().sizing.is_none());
    }
}
