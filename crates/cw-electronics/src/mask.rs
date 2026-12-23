//! Solder mask and stencil sizing, and via tenting.
//!
//! A mask rule turns a reference size into a mask growth per side, the engine's
//! two ways:
//!
//! * **From a size** (a pad or via diameter): the base is the rule's absolute
//!   length, or the size times the rule's fraction rounded half away from zero.
//!   An absolute rule gives the larger of its length and the base (the length
//!   itself); a calculated rule limits the base to its maximum, and below that
//!   raises it to its minimum.
//! * **From an object's own mask:** the same limits are applied to the own value.
//!   Without automatic resizing the own value is used and a limited value that
//!   differs is reported (code 31); with it the limited value is used, and a change
//!   is reported as a resize (code 34).
//!
//! A via on a stop layer has an opening only when it reaches that side's copper
//! layer, and by its mask mode: never when tented, always with its own mask, and
//! automatically unless the solder mask rule tents vias whose drill is below its
//! tenting limit.

use crate::rule::{Rule, SizingType};

/// The report of a mask kept smaller or larger than its rule asks.
pub const MASK_DIFFERS: u8 = 31;
/// The report of a mask resized to its rule.
pub const MASK_RESIZED: u8 = 34;

/// A mask sizing's result.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct MaskSize {
    /// The base: the rule's computed value, or the own value.
    pub base: i32,
    /// The growth per side that is used.
    pub value: i32,
    /// The growth the rule's limits give.
    pub limited: i32,
    /// A report, [`MASK_DIFFERS`] or [`MASK_RESIZED`], when the own value and the
    /// limited value differ.
    pub report: Option<u8>,
}

/// The rule's limits applied to a growth.
#[must_use]
pub fn limit(rule: &Rule, v: i32) -> i32 {
    let Some(s) = rule.sizing.as_ref() else {
        return v;
    };
    match s.parameter_type {
        SizingType::Calculated => {
            if v > s.maximum {
                s.maximum
            } else {
                v.max(s.minimum)
            }
        }
        SizingType::Absolute => s.absolute.max(v),
        SizingType::Undefined => v,
    }
}

/// The growth a mask rule gives a reference `size`.
#[must_use]
pub fn mask_from_size(rule: &Rule, size: i32) -> MaskSize {
    let base = match rule.sizing.as_ref() {
        Some(s) => match s.parameter_type {
            SizingType::Calculated => crate::outline::round(f64::from(size) * s.percentage),
            SizingType::Absolute => s.absolute,
            SizingType::Undefined => 0,
        },
        None => 0,
    };
    let v = limit(rule, base);
    MaskSize {
        base,
        value: v,
        limited: v,
        report: None,
    }
}

/// The growth a mask rule gives an object's own mask value `own`.
#[must_use]
pub fn mask_from_own(rule: &Rule, own: i32) -> MaskSize {
    let limited = limit(rule, own);
    let resize = rule.sizing.as_ref().is_some_and(|s| s.auto_resize);
    MaskSize {
        base: own,
        value: if resize { limited } else { own },
        limited,
        report: (limited != own).then_some(if resize { MASK_RESIZED } else { MASK_DIFFERS }),
    }
}

/// How a via's solder mask opening is decided.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ViaMask {
    /// Tented (mode 0): no opening.
    Tented,
    /// By the solder mask rule (mode 1).
    Auto,
    /// With the via's own mask growth (mode 2).
    Own(i32),
}

/// Whether the solder mask rule tents a via of `drill` automatically.
#[must_use]
pub fn auto_tented(mask_rule: &Rule, drill: i32) -> bool {
    mask_rule
        .sizing
        .as_ref()
        .is_some_and(|s| s.auto_tent && s.tent_vias.is_some_and(|t| drill < t))
}

/// The mask growth of a via on one stop layer: `None` with no opening. `reaches`
/// says whether the via reaches that side's copper layer, `diameter` is its
/// diameter there.
#[must_use]
pub fn via_stop(
    mask_rule: &Rule,
    mode: ViaMask,
    drill: i32,
    reaches: bool,
    diameter: i32,
) -> Option<i32> {
    if !reaches {
        return None;
    }
    match mode {
        ViaMask::Tented => None,
        ViaMask::Auto if auto_tented(mask_rule, drill) => None,
        ViaMask::Auto => Some(mask_from_size(mask_rule, diameter).value),
        ViaMask::Own(own) => Some(mask_from_own(mask_rule, own).value),
    }
}

/// How a pad's solder mask growth is decided.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PadMask {
    /// By the solder mask rule from the pad's copper diameter.
    Auto,
    /// The pad's own growth: as it is in a library, through the rule's limits on a
    /// board.
    Own(i32),
}

/// The mask growth of a pad on one stop layer: `None` when the pad has no stop
/// opening. `diameter` is its diameter on that side's copper layer (for an SMD
/// the shorter of its sides). `on_board` is whether the document's first open
/// drawing is a board: only there does an own growth pass through the rule's
/// limits; in a library or schematic it is used as it is.
#[must_use]
pub fn pad_stop(
    mask_rule: &Rule,
    stop: bool,
    mode: PadMask,
    on_board: bool,
    diameter: i32,
) -> Option<i32> {
    if !stop {
        return None;
    }
    Some(match mode {
        PadMask::Auto => mask_from_size(mask_rule, diameter).value,
        PadMask::Own(own) if on_board => mask_from_own(mask_rule, own).value,
        PadMask::Own(own) => own,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::builtin::builtin_rule_set;

    const MIL: i32 = 8128;

    fn mask_rule() -> Rule {
        builtin_rule_set().builtin(34).unwrap().clone()
    }

    #[test]
    fn a_size_gives_the_clamped_fraction() {
        // The built-in rule: 100 % clamped to 4..4 mil.
        let r = mask_rule();
        let m = mask_from_size(&r, 60 * MIL);
        assert_eq!((m.base, m.value), (60 * MIL, 4 * MIL));
        let mut r = r;
        let s = r.sizing.as_mut().unwrap();
        s.percentage = 0.1;
        s.minimum = 2 * MIL;
        s.maximum = 8 * MIL;
        assert_eq!(mask_from_size(&r, 50 * MIL).value, 5 * MIL);
        assert_eq!(mask_from_size(&r, 10 * MIL).value, 2 * MIL);
        assert_eq!(mask_from_size(&r, 100 * MIL).value, 8 * MIL);
        // A minimum above the maximum wins below the maximum.
        let s = r.sizing.as_mut().unwrap();
        s.minimum = 9 * MIL;
        assert_eq!(mask_from_size(&r, 50 * MIL).value, 9 * MIL);
        assert_eq!(mask_from_size(&r, 100 * MIL).value, 8 * MIL);
        // Absolute: the length.
        let s = r.sizing.as_mut().unwrap();
        s.parameter_type = SizingType::Absolute;
        s.absolute = 3 * MIL;
        assert_eq!(mask_from_size(&r, 100 * MIL).value, 3 * MIL);
        // Undefined: no size from a reference, an own value kept.
        r.sizing.as_mut().unwrap().parameter_type = SizingType::Undefined;
        assert_eq!(mask_from_size(&r, 100 * MIL).value, 0);
        assert_eq!(mask_from_own(&r, 7 * MIL).value, 7 * MIL);
    }

    #[test]
    fn an_own_value_is_kept_or_resized() {
        let mut r = mask_rule();
        let m = mask_from_own(&r, 6 * MIL);
        assert_eq!(
            (m.value, m.limited, m.report),
            (6 * MIL, 4 * MIL, Some(MASK_DIFFERS))
        );
        assert_eq!(mask_from_own(&r, 4 * MIL).report, None);
        r.sizing.as_mut().unwrap().auto_resize = true;
        let m = mask_from_own(&r, 6 * MIL);
        assert_eq!((m.value, m.report), (4 * MIL, Some(MASK_RESIZED)));
    }

    #[test]
    fn pads_open_by_their_stop_flag() {
        let r = mask_rule();
        assert_eq!(pad_stop(&r, false, PadMask::Auto, true, 60 * MIL), None);
        assert_eq!(
            pad_stop(&r, true, PadMask::Auto, true, 60 * MIL),
            Some(4 * MIL)
        );
        assert_eq!(
            pad_stop(&r, true, PadMask::Own(6 * MIL), false, 0),
            Some(6 * MIL)
        );
        let mut r = r;
        r.sizing.as_mut().unwrap().auto_resize = true;
        assert_eq!(
            pad_stop(&r, true, PadMask::Own(6 * MIL), true, 0),
            Some(4 * MIL)
        );
    }

    #[test]
    fn vias_are_tented_by_mode_side_and_drill() {
        let r = mask_rule();
        // The built-in rule tents vias below 32 mil.
        assert_eq!(via_stop(&r, ViaMask::Auto, 20 * MIL, true, 40 * MIL), None);
        assert_eq!(
            via_stop(&r, ViaMask::Auto, 32 * MIL, true, 50 * MIL),
            Some(4 * MIL)
        );
        assert_eq!(via_stop(&r, ViaMask::Auto, 40 * MIL, false, 60 * MIL), None);
        assert_eq!(
            via_stop(&r, ViaMask::Tented, 40 * MIL, true, 60 * MIL),
            None
        );
        assert_eq!(
            via_stop(&r, ViaMask::Own(6 * MIL), 10 * MIL, true, 30 * MIL),
            Some(6 * MIL)
        );
    }
}
