//! Annular ring sizing: the copper diameter a pad or via has on one layer.
//!
//! The engine sizes a ring from the object's drill, its own diameter and one
//! annular ring rule:
//!
//! 1. **Rule:** the given rule, or the built-in one for the object and layer.
//!    * Via: an outer layer (the stack-up's top or bottom copper layer, or the
//!      `tStop`/`bStop` layers 29 and 30) takes rule 29, any other layer rule 30;
//!      a micro via takes 31 and 32 instead.
//!    * Pad: the top copper layer or `tStop` takes rule 26, the bottom copper layer
//!      or `bStop` rule 27, any other layer rule 28.
//! 2. **Exact pads:** a pad sized in exact mode with a diameter of its own keeps
//!    that diameter.
//! 3. **Non-functional pads:** when they are removed, any layer other than the
//!    stack-up's top and bottom copper layers gets the drill itself (no ring), as
//!    rule 33's result.
//! 4. **Own diameter:** an inner-ring rule that does not match the outer ring
//!    ignores the object's own diameter.
//! 5. **Ring:** the rule's absolute length, or the drill times the rule's fraction
//!    (rounded half away from zero) clamped first to the minimum, then to the
//!    maximum. The ring diameter is the drill plus twice the ring.
//! 6. **Result:** with no own diameter, the ring diameter. An own diameter at least
//!    as large as the ring diameter is kept. A smaller one is kept and reported too
//!    small, unless the rule resizes automatically, which takes the ring diameter.

use crate::rule::{Rule, RuleSet, Sizing};

/// The `tStop` layer, an outer layer for ring sizing.
const T_STOP: i32 = 29;
/// The `bStop` layer.
const B_STOP: i32 = 30;
/// The non-functional pad rule's identity.
const NF_RULE: u8 = 33;

/// The object a ring belongs to.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RingObject {
    /// A via; `micro` when the stack-up makes it a micro via.
    Via {
        /// Whether the via is a micro via.
        micro: bool,
    },
    /// A plated pad; `exact` when the document sizes pads by their own diameter
    /// alone.
    Pad {
        /// Whether a pad's own diameter is used as it is.
        exact: bool,
    },
}

/// What a ring sizing is asked for.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct RingInput {
    /// The pad or via.
    pub object: RingObject,
    /// The drill diameter.
    pub drill: i32,
    /// The object's own diameter, 0 when it has none.
    pub diameter: i32,
    /// Whether non-functional pads are removed; `None` takes rule 33's setting.
    pub remove_nf: Option<bool>,
}

/// How a ring diameter came about.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RingStatus {
    /// The object's own diameter, which is large enough (or exact).
    Own = 0,
    /// The ring diameter the rule computes.
    Computed = 1,
    /// A removed non-functional pad: the drill alone.
    Removed = 2,
    /// The object's own diameter, smaller than the rule asks for.
    TooSmall = 3,
}

/// A ring sizing's result.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct RingSize {
    /// How the diameter came about.
    pub status: RingStatus,
    /// The ring width the rule asks for.
    pub ring: i32,
    /// The drill plus twice the ring.
    pub ring_diameter: i32,
    /// The object's own diameter as the rule sees it (0 when ignored).
    pub own: i32,
    /// The resulting diameter.
    pub diameter: i32,
    /// Whether the rule matches the outer ring.
    pub match_outer: bool,
    /// The identity of the rule that sized it.
    pub rule: Option<u8>,
}

/// Sizes the ring of `input` on `layer`. `top` and `bottom` are the stack-up's
/// outer copper layers; `rule` overrides the built-in rule. `None` when the
/// built-in rule is missing.
#[must_use]
pub fn ring_size(
    rules: &RuleSet,
    top: i32,
    bottom: i32,
    layer: i32,
    input: RingInput,
    rule: Option<&Rule>,
) -> Option<RingSize> {
    let rule = match rule {
        Some(r) => r,
        None => rules.builtin(builtin_rule(input.object, top, bottom, layer))?,
    };
    let mut out = RingSize {
        status: RingStatus::Own,
        ring: 0,
        ring_diameter: 0,
        own: input.diameter,
        diameter: 0,
        match_outer: false,
        rule: rule.builtin,
    };
    if matches!(input.object, RingObject::Pad { exact: true }) && input.diameter > 0 {
        out.diameter = input.diameter;
        return Some(out);
    }
    let remove_nf = input.remove_nf.unwrap_or_else(|| {
        rules
            .builtin(NF_RULE)
            .and_then(|r| r.sizing.as_ref())
            .and_then(|s| s.remove_nf_pads)
            .unwrap_or(false)
    });
    if remove_nf && layer != top && layer != bottom {
        out.diameter = input.drill;
        out.status = RingStatus::Removed;
        out.rule = Some(NF_RULE);
        return Some(out);
    }
    let default = Sizing::default();
    let s = rule.sizing.as_ref().unwrap_or(&default);
    if s.match_outer == Some(true) {
        out.match_outer = true;
    } else if s.variant.is_some_and(|v| v.is_inner()) {
        out.own = 0;
    }
    let ring = if s.parameter_type != crate::rule::SizingType::Absolute {
        crate::outline::round(f64::from(input.drill) * s.percentage)
            .max(s.minimum)
            .min(s.maximum)
    } else {
        s.absolute
    };
    out.ring = ring;
    out.ring_diameter = input.drill.wrapping_add(ring.wrapping_mul(2));
    out.diameter = out.ring_diameter;
    out.status = RingStatus::Computed;
    if out.own != 0 && (out.ring_diameter <= out.own || !s.auto_resize) {
        out.status = if out.ring_diameter <= out.own {
            RingStatus::Own
        } else {
            RingStatus::TooSmall
        };
        out.diameter = out.own;
    }
    Some(out)
}

/// The `Vias` layer, on which a via has its own diameter.
const VIAS: i32 = 18;

/// The diameter of a via on `layer`. On the `Vias` layer it is the via's own
/// diameter. Elsewhere it is the ring sizing's result, with the via a removed
/// non-functional pad on an `inner` layer when rule 33 removes them and the via
/// is not `connected` to copper of its signal there.
#[must_use]
#[allow(clippy::too_many_arguments)]
pub fn via_diameter(
    rules: &RuleSet,
    top: i32,
    bottom: i32,
    layer: i32,
    drill: i32,
    diameter: i32,
    micro: bool,
    inner: bool,
    connected: bool,
) -> i32 {
    if layer == VIAS {
        return diameter;
    }
    let removes = rules
        .builtin(NF_RULE)
        .and_then(|r| r.sizing.as_ref())
        .and_then(|s| s.remove_nf_pads)
        .unwrap_or(false);
    let input = RingInput {
        object: RingObject::Via { micro },
        drill,
        diameter,
        remove_nf: Some(inner && removes && !connected),
    };
    ring_size(rules, top, bottom, layer, input, None).map_or(0, |r| r.diameter)
}

/// The diameter of a pad on `layer`. On the `Pads` layer it is the pad's own
/// diameter. Elsewhere it is the ring sizing's result, exact in a `library`, and
/// a removed non-functional pad on an `inner` layer when rule 33 removes them and
/// the pad is not `connected` to copper of its signal there.
#[must_use]
#[allow(clippy::too_many_arguments)]
pub fn pad_diameter(
    rules: &RuleSet,
    top: i32,
    bottom: i32,
    layer: i32,
    drill: i32,
    diameter: i32,
    library: bool,
    inner: bool,
    connected: bool,
) -> i32 {
    if layer == crate::outline::PADS_LAYER {
        return diameter;
    }
    let removes = rules
        .builtin(NF_RULE)
        .and_then(|r| r.sizing.as_ref())
        .and_then(|s| s.remove_nf_pads)
        .unwrap_or(false);
    let input = RingInput {
        object: RingObject::Pad { exact: library },
        drill,
        diameter,
        remove_nf: Some(inner && removes && !connected),
    };
    ring_size(rules, top, bottom, layer, input, None).map_or(0, |r| r.diameter)
}

/// The built-in annular ring rule for an object on a layer.
fn builtin_rule(object: RingObject, top: i32, bottom: i32, layer: i32) -> u8 {
    match object {
        RingObject::Via { micro } => {
            let outer = layer == top || layer == bottom || layer == T_STOP || layer == B_STOP;
            match (micro, outer) {
                (false, true) => 29,
                (false, false) => 30,
                (true, true) => 31,
                (true, false) => 32,
            }
        }
        RingObject::Pad { .. } => {
            if layer == top || layer == T_STOP {
                26
            } else if layer == bottom || layer == B_STOP {
                27
            } else {
                28
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::builtin::builtin_rule_set;

    const MIL: i32 = 8128;

    fn via(drill: i32, diameter: i32) -> RingInput {
        RingInput {
            object: RingObject::Via { micro: false },
            drill,
            diameter,
            remove_nf: None,
        }
    }

    #[test]
    fn the_layer_and_object_pick_the_built_in_rule() {
        assert_eq!(builtin_rule(RingObject::Via { micro: false }, 1, 16, 1), 29);
        assert_eq!(
            builtin_rule(RingObject::Via { micro: false }, 1, 16, 30),
            29
        );
        assert_eq!(builtin_rule(RingObject::Via { micro: false }, 1, 16, 2), 30);
        assert_eq!(builtin_rule(RingObject::Via { micro: true }, 1, 16, 16), 31);
        assert_eq!(builtin_rule(RingObject::Via { micro: true }, 1, 16, 3), 32);
        let pad = RingObject::Pad { exact: false };
        assert_eq!(builtin_rule(pad, 1, 16, 29), 26);
        assert_eq!(builtin_rule(pad, 1, 16, 16), 27);
        assert_eq!(builtin_rule(pad, 1, 16, 2), 28);
    }

    #[test]
    fn a_calculated_ring_is_clamped_and_compared_with_the_own_diameter() {
        let set = builtin_rule_set();
        // Rule 29: 25 % of the drill, 8 to 20 mil. A 40 mil drill: 10 mil ring.
        let r = ring_size(&set, 1, 16, 1, via(40 * MIL, 0), None).unwrap();
        assert_eq!(
            (r.ring, r.ring_diameter, r.diameter),
            (10 * MIL, 60 * MIL, 60 * MIL)
        );
        assert_eq!((r.status, r.rule), (RingStatus::Computed, Some(29)));
        // A 20 mil drill: 5 mil, raised to the 8 mil minimum.
        let r = ring_size(&set, 1, 16, 1, via(20 * MIL, 0), None).unwrap();
        assert_eq!(r.ring, 8 * MIL);
        // A 100 mil drill: 25 mil, lowered to the 20 mil maximum.
        let r = ring_size(&set, 1, 16, 1, via(100 * MIL, 0), None).unwrap();
        assert_eq!(r.ring, 20 * MIL);
        // A larger own diameter is kept; a smaller one is kept and too small.
        let r = ring_size(&set, 1, 16, 1, via(40 * MIL, 70 * MIL), None).unwrap();
        assert_eq!((r.status, r.diameter), (RingStatus::Own, 70 * MIL));
        let r = ring_size(&set, 1, 16, 1, via(40 * MIL, 50 * MIL), None).unwrap();
        assert_eq!((r.status, r.diameter), (RingStatus::TooSmall, 50 * MIL));
    }

    #[test]
    fn auto_resize_takes_the_ring_and_inner_rules_ignore_the_own_diameter() {
        let mut set = builtin_rule_set();
        set.builtin_mut(29)
            .unwrap()
            .sizing
            .as_mut()
            .unwrap()
            .auto_resize = true;
        let r = ring_size(&set, 1, 16, 1, via(40 * MIL, 50 * MIL), None).unwrap();
        assert_eq!((r.status, r.diameter), (RingStatus::Computed, 60 * MIL));
        // Rule 30 (inner, not matching the outer ring) ignores the 70 mil.
        let r = ring_size(&set, 1, 16, 2, via(40 * MIL, 70 * MIL), None).unwrap();
        assert_eq!((r.own, r.diameter, r.match_outer), (0, 60 * MIL, false));
        set.builtin_mut(30)
            .unwrap()
            .sizing
            .as_mut()
            .unwrap()
            .match_outer = Some(true);
        let r = ring_size(&set, 1, 16, 2, via(40 * MIL, 70 * MIL), None).unwrap();
        assert_eq!((r.diameter, r.match_outer), (70 * MIL, true));
    }

    #[test]
    fn removed_non_functional_pads_and_exact_pads() {
        let mut set = builtin_rule_set();
        let mut i = via(40 * MIL, 0);
        i.remove_nf = Some(true);
        let r = ring_size(&set, 1, 16, 2, i, None).unwrap();
        assert_eq!(
            (r.status, r.diameter, r.rule),
            (RingStatus::Removed, 40 * MIL, Some(33))
        );
        // The stop layers are not the outer copper layers for this test.
        let r = ring_size(&set, 1, 16, 29, i, None).unwrap();
        assert_eq!(r.status, RingStatus::Removed);
        let r = ring_size(&set, 1, 16, 16, i, None).unwrap();
        assert_eq!(r.status, RingStatus::Computed);
        // Unset, rule 33's setting decides.
        set.builtin_mut(33)
            .unwrap()
            .sizing
            .as_mut()
            .unwrap()
            .remove_nf_pads = Some(true);
        let r = ring_size(&set, 1, 16, 2, via(40 * MIL, 0), None).unwrap();
        assert_eq!(r.status, RingStatus::Removed);
        // An exact pad keeps its diameter before any of that.
        let pad = RingInput {
            object: RingObject::Pad { exact: true },
            drill: 40 * MIL,
            diameter: 45 * MIL,
            remove_nf: None,
        };
        let r = ring_size(&set, 1, 16, 2, pad, None).unwrap();
        assert_eq!(
            (r.status, r.diameter, r.rule),
            (RingStatus::Own, 45 * MIL, Some(28))
        );
    }

    #[test]
    fn a_via_is_non_functional_only_where_unconnected() {
        let mut set = builtin_rule_set();
        let d = |set: &RuleSet, layer, inner, connected| {
            via_diameter(set, 1, 16, layer, 40 * MIL, 0, false, inner, connected)
        };
        assert_eq!(d(&set, 18, false, false), 0);
        assert_eq!(d(&set, 2, true, false), 60 * MIL);
        set.builtin_mut(33)
            .unwrap()
            .sizing
            .as_mut()
            .unwrap()
            .remove_nf_pads = Some(true);
        assert_eq!(d(&set, 2, true, false), 40 * MIL);
        assert_eq!(d(&set, 2, true, true), 60 * MIL);
        assert_eq!(d(&set, 1, false, false), 60 * MIL);
    }

    #[test]
    fn a_pad_uses_its_own_diameter_on_the_pads_layer_and_in_a_library() {
        let set = builtin_rule_set();
        let d = |layer, library| {
            pad_diameter(&set, 1, 16, layer, 40 * MIL, 70 * MIL, library, false, true)
        };
        assert_eq!(d(17, false), 70 * MIL);
        assert_eq!(d(1, true), 70 * MIL);
        // Rule 26: 25 % of 40 mil = 10 mil, 60 mil < 70 mil, so the own is kept.
        assert_eq!(d(1, false), 70 * MIL);
        // Rule 28 (inner) ignores the own diameter.
        assert_eq!(d(2, false), 60 * MIL);
    }

    #[test]
    fn an_undefined_sizing_type_sizes_as_calculated() {
        let mut set = builtin_rule_set();
        let s = set.builtin_mut(29).unwrap().sizing.as_mut().unwrap();
        s.parameter_type = crate::rule::SizingType::Undefined;
        s.absolute = 1;
        let r = ring_size(&set, 1, 16, 1, via(40 * MIL, 0), None).unwrap();
        assert_eq!(r.ring, 10 * MIL);
    }

    #[test]
    fn an_absolute_ring_ignores_the_drill() {
        let mut set = builtin_rule_set();
        let s = set.builtin_mut(26).unwrap().sizing.as_mut().unwrap();
        s.parameter_type = crate::rule::SizingType::Absolute;
        s.absolute = 12 * MIL;
        let pad = RingInput {
            object: RingObject::Pad { exact: false },
            drill: 30 * MIL,
            diameter: 0,
            remove_nf: Some(false),
        };
        let r = ring_size(&set, 1, 16, 1, pad, None).unwrap();
        assert_eq!((r.ring, r.diameter, r.rule), (12 * MIL, 54 * MIL, Some(26)));
    }
}
