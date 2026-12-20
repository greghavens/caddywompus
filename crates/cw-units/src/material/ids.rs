//! Unit, group and symbol ids of the material engine, and the id predicates.
//!
//! The three predicates are deliberately independent and none validates the others: they
//! reproduce exact bit tests, so for example `is_unit(0x1)` is true although no group 0 exists.

use super::{DimTag, table};

/// A group id: the 1-based group index shifted left by 12 (`Dimensionless` = 0x1000).
pub type GroupId = u32;

/// A symbol id: `(kind << 20) | unit_id`.
pub type SymbolId = u32;

/// The special `Unitless` unit (group `Dimensionless`, unit 1).
pub const UNITLESS: u32 = 0x1001;

/// True when `id & 0xff000` is non-zero and `id & 0xff00fff` is zero.
#[inline]
#[must_use]
pub const fn is_group(id: u32) -> bool {
    (id & 0xff000) != 0 && (id & 0x0ff0_0fff) == 0
}

/// True when `id & 0xfff` is non-zero and `id & 0xff00000` is zero. The group bits are not
/// checked.
#[inline]
#[must_use]
pub const fn is_unit(id: u32) -> bool {
    (id & 0xfff) != 0 && (id & 0x0ff0_0000) == 0
}

/// False when `id & 0xff00000` is zero; otherwise true only when the symbol catalog lists a
/// symbol for exactly this id.
#[must_use]
pub fn is_unit_symbol(id: u32) -> bool {
    if id & 0x0ff0_0000 == 0 {
        return false;
    }
    super::symbol_text(id).is_some()
}

/// The group part of an id (`id & 0xff000`).
#[inline]
#[must_use]
pub const fn group_of(id: u32) -> GroupId {
    id & 0xff000
}

/// Number of groups.
#[inline]
#[must_use]
pub const fn group_count() -> usize {
    table::GROUP_COUNT
}

/// Number of units.
#[inline]
#[must_use]
pub const fn unit_count() -> usize {
    table::UNIT_COUNT
}

/// Looks a dimension tag up among the registered group tags.
///
/// Returns the group id when exactly one group registered the tag. When several groups
/// registered the same tag the later registration overwrote the stored id with 0, and when no
/// group registered it the lookup misses: both return 0, and callers cannot tell them apart.
#[must_use]
pub fn find_unit_group(tag: &DimTag) -> GroupId {
    let mut found: GroupId = 0;
    let mut hits = 0u32;
    for (i, g) in table::GROUPS.iter().enumerate() {
        if g.registered_tag == *tag {
            hits += 1;
            found = ((i as u32) + 1) << 12;
        }
    }
    if hits == 1 { found } else { 0 }
}
