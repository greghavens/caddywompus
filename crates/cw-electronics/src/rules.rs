//! The design-rule engine's vocabulary: rule types, rule option flags and the
//! notes a teardrop rule attaches to its findings.
//!
//! # Rule types
//!
//! A rule type is identified by its number, which is also the `code` of every
//! finding the rule produces and the index into [`crate::drcpoly::RULE_TYPES`].
//! Numbers 1 through 35 name real rules; 0 and 36 are the unnamed sentinel and the
//! "Undefined" catch-all.
//!
//! # Option flags
//!
//! A rule carries a bit set of options. Each option has a fixed bit and a display
//! name; a bit with no option behind it has no display name (see
//! [`RuleOption::display_name`]). The "Net Classes Scope" option has a display name
//! but cannot be chosen as a keyword: [`RuleOption::from_keyword`] does not know it.

use crate::drcpoly::RULE_TYPES;

/// A rule type number with its name.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct RuleType(pub i32);

impl RuleType {
    /// Drill below the minimum.
    pub const DRILL_SIZE: Self = Self(1);
    /// Drills too close.
    pub const DRILL_CLEARANCE: Self = Self(2);
    /// Copper narrower than the minimum.
    pub const COPPER_WIDTH: Self = Self(3);
    /// Copper too close to the board outline.
    pub const BOARD_OUTLINE_CLEARANCE: Self = Self(4);
    /// Copper of two signals too close.
    pub const COPPER_CLEARANCE: Self = Self(5);
    /// Copper inside a restrict area.
    pub const COPPER_RESTRICT_CLEARANCE: Self = Self(6);
    /// A component inside an exclude area.
    pub const COMPONENT_EXCLUDE_CLEARANCE: Self = Self(7);
    /// Two wires meeting at an acute angle.
    pub const ACUTE_ANGLE: Self = Self(8);
    /// An object off the grid.
    pub const OFF_GRID: Self = Self(9);
    /// A wire with a dash style on copper.
    pub const WIRE_STYLE: Self = Self(10);
    /// A text not in the vector font.
    pub const NO_VECTOR_FONT: Self = Self(11);
    /// A text that would not come out in the vector font.
    pub const NO_REAL_VECTOR_FONT: Self = Self(12);
    /// An object on a layer it does not belong on.
    pub const LAYER_ABUSE: Self = Self(13);
    /// A layer the stack-up does not allow.
    pub const LAYER_SETUP: Self = Self(14);
    /// A blind or micro via deeper than the aspect ratio allows.
    pub const BLIND_VIA_RATIO: Self = Self(15);
    /// A micro via below the minimum.
    pub const MICRO_VIA_SIZE: Self = Self(16);
    /// A pour whose outline is not a valid polygon.
    pub const INVALID_POLYGON: Self = Self(17);
    /// Solder mask and silkscreen too close.
    pub const SOLDERMASK_SILKSCREEN_CLEARANCE: Self = Self(18);
    /// Copper of two signals touching.
    pub const OVERLAP: Self = Self(19);
    /// Two pours of the same rank too close.
    pub const SAME_RANK_POLYGON_CLEARANCE: Self = Self(20);
    /// An unrouted connection.
    pub const AIR_WIRE: Self = Self(21);
    /// A wire not connected to anything.
    pub const UNCONNECTED_LINES: Self = Self(22);
    /// A wire end connected on one side only.
    pub const WIRE_STUB: Self = Self(23);
    /// A pour on a layer it may not be on.
    pub const POLYGON_LAYER: Self = Self(24);
    /// A pour with no signal.
    pub const POLYGON_SIGNAL: Self = Self(25);
    /// A pour whose fill is out of date.
    pub const POLYGON_STALE_FILL: Self = Self(26);
    /// Matched signals of different lengths.
    pub const MATCHED_SIGNAL_LENGTHS: Self = Self(27);
    /// A via inside a restrict area.
    pub const VIA_RESTRICT_CLEARANCE: Self = Self(28);
    /// A teardrop that could not be drawn as asked.
    pub const TEARDROP: Self = Self(29);
    /// An annular ring below the minimum.
    pub const ANNULAR_RING: Self = Self(30);
    /// A solder mask opening that breaks a rule.
    pub const SOLDER_MASK: Self = Self(31);
    /// A stencil opening that breaks a rule.
    pub const STENCIL: Self = Self(32);
    /// The warning form of [`Self::ANNULAR_RING`].
    pub const ANNULAR_RING_WARNING: Self = Self(33);
    /// The warning form of [`Self::SOLDER_MASK`].
    pub const SOLDER_MASK_WARNING: Self = Self(34);
    /// The warning form of [`Self::STENCIL`].
    pub const STENCIL_WARNING: Self = Self(35);
    /// The catch-all for numbers outside the table.
    pub const UNDEFINED: Self = Self(36);

    /// The rule type's name; numbers outside the table are "Undefined".
    #[must_use]
    pub fn name(self) -> &'static str {
        usize::try_from(self.0)
            .ok()
            .and_then(|i| RULE_TYPES.get(i))
            .map_or("Undefined", |n| {
                if self == Self::UNDEFINED {
                    "Undefined"
                } else {
                    n
                }
            })
    }

    /// Whether the number names one of the 35 real rules.
    #[must_use]
    pub fn is_real(self) -> bool {
        (1..=35).contains(&self.0)
    }
}

/// One rule option flag.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct RuleOption(pub u32);

impl RuleOption {
    /// Check element name texts.
    pub const CHECK_NAME: Self = Self(0x2);
    /// Check element value texts.
    pub const CHECK_VALUE: Self = Self(0x4);
    /// Check the width of pour outlines.
    pub const CHECK_POLYGON_WIDTH: Self = Self(0x8);
    /// Apply between objects of the same signal.
    pub const SAME_SIGNAL: Self = Self(0x10);
    /// Restrict the rule to one net class.
    pub const NET_CLASS_SCOPE: Self = Self(0x20);
    /// Restrict the rule to a pair of net classes.
    pub const NET_CLASSES_SCOPE: Self = Self(0x40);
    /// Generate the shapes the rule asks for.
    pub const AUTO_GENERATE: Self = Self(0x80);
    /// Draw generated shapes with curved sides.
    pub const CURVED_SIDES: Self = Self(0x100);
    /// Skip objects that would violate other rules.
    pub const OMIT_VIOLATORS: Self = Self(0x200);
    /// Shrink generated shapes to the space available.
    pub const FIT_TO_SPACE: Self = Self(0x4000);
    /// Apply to texts in TrueType fonts too.
    pub const APPLY_TO_TRUETYPE: Self = Self(0x8000);

    /// Every option in display order.
    pub const ALL: [Self; 11] = [
        Self::SAME_SIGNAL,
        Self::CHECK_NAME,
        Self::CHECK_VALUE,
        Self::CHECK_POLYGON_WIDTH,
        Self::NET_CLASS_SCOPE,
        Self::NET_CLASSES_SCOPE,
        Self::AUTO_GENERATE,
        Self::CURVED_SIDES,
        Self::OMIT_VIOLATORS,
        Self::FIT_TO_SPACE,
        Self::APPLY_TO_TRUETYPE,
    ];

    /// The option's display name, or "Undefined display name" for a bit with no
    /// option.
    #[must_use]
    pub fn display_name(self) -> &'static str {
        match self.0 {
            0x10 => "Same Signal",
            0x2 => "Check Name",
            0x4 => "Check Value",
            0x8 => "Check Polygon Width",
            0x20 => "Net Class Scope",
            0x40 => "Net Classes Scope",
            0x80 => "Auto-Generate",
            0x100 => "Curved Sides",
            0x200 => "Omit Violators",
            0x4000 => "Fit To Space",
            0x8000 => "Apply To TrueType Font Text",
            _ => "Undefined display name",
        }
    }

    /// The option a keyword names; "Net Classes Scope" is not a keyword.
    #[must_use]
    pub fn from_keyword(keyword: &str) -> Option<Self> {
        Self::ALL
            .into_iter()
            .filter(|o| *o != Self::NET_CLASSES_SCOPE)
            .find(|o| o.display_name() == keyword)
    }
}

/// The notes a teardrop finding carries, by note number; 0 is no note.
pub const TEARDROP_NOTES: [&str; 7] = [
    "",
    "teardrop skipped due to a copper clearance violation.",
    "teardrop skipped due to limited available space.",
    "adjust teardrop length to available space.",
    "adjust teardrop width to available space.",
    "teardrop size adjusted to fit the available space.",
    "curved teardrop shape wasn't safely drawable here; drawn as straight instead.",
];

/// The messages of the rule command.
pub mod messages {
    /// A rule parameter left empty.
    pub const EMPTY_PARAMETER: &str = "Empty rule parameter is not allowed.";
    /// A delete target that is none of the accepted forms.
    pub const INVALID_DELETE: &str = "Invalid rule delete command parameter. Valid values: FIR / FIRST, LAS / LAST, ALL, integer value (0 - max priority) or rule name.";
    /// An enabled flag that is not a flag; `%1` is the value given.
    pub const INVALID_ENABLED: &str = "Invalid rule enabled flag value '%1'.";
    /// A second instance of a built-in-only rule; `%1` is the rule type.
    pub const BUILTIN_ONLY_ADD: &str =
        "Unable to add '%1' rule, only the built-in instance is allowed.";
    /// Deleting the only instance of a built-in-only rule; `%1` is the rule type.
    pub const BUILTIN_ONLY_DELETE: &str =
        "Rule type '%1' cannot be deleted, only 1 built-in instance is available.";
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rule_type_names_follow_the_table() {
        assert_eq!(RuleType::DRILL_SIZE.name(), "Drill Size");
        assert_eq!(RuleType::ACUTE_ANGLE.name(), "Acute Angle");
        assert_eq!(RuleType::STENCIL_WARNING.name(), "Stencil Warning");
        assert_eq!(RuleType::UNDEFINED.name(), "Undefined");
        assert_eq!(RuleType(99).name(), "Undefined");
        assert_eq!(RuleType(-1).name(), "Undefined");
        assert!(RuleType::TEARDROP.is_real());
        assert!(!RuleType(0).is_real());
        assert!(!RuleType::UNDEFINED.is_real());
    }

    #[test]
    fn option_bits_have_fixed_names() {
        assert_eq!(RuleOption::SAME_SIGNAL.display_name(), "Same Signal");
        assert_eq!(RuleOption(0x4000).display_name(), "Fit To Space");
        assert_eq!(RuleOption(0x1).display_name(), "Undefined display name");
        assert_eq!(RuleOption(0x400).display_name(), "Undefined display name");
    }

    #[test]
    fn net_classes_scope_is_not_a_keyword() {
        assert_eq!(
            RuleOption::from_keyword("Net Class Scope"),
            Some(RuleOption::NET_CLASS_SCOPE)
        );
        assert_eq!(RuleOption::from_keyword("Net Classes Scope"), None);
        assert_eq!(RuleOption::from_keyword("same signal"), None);
    }

    #[test]
    fn teardrop_notes_are_numbered_from_one() {
        assert_eq!(TEARDROP_NOTES[0], "");
        assert!(TEARDROP_NOTES[1].contains("clearance"));
        assert!(TEARDROP_NOTES[6].starts_with("curved"));
    }
}
