//! Material-property unit engine.
//!
//! This is the second, independent unit engine of the crate. It serves physical and
//! appearance material properties (density, thermal, optical and carbon-footprint values) and
//! does not share tables with the parameter unit system of the crate root.
//!
//! Units are addressed by 32-bit ids (see [`ids`]): bits 12 to 19 hold the 1-based group index,
//! bits 0 to 11 the 1-based unit index inside the group, and bits 20 and up select one of the
//! unit's symbols. There are 79 groups and 835 units. Every unit converts to SI through a
//! factor (and, for Celsius and Fahrenheit, an offset) and carries a 7-int dimension tag
//! (length, mass, time, electric current, temperature, amount of substance, luminous
//! intensity). Conversion succeeds only between units whose tags are equal.

pub mod converter;
pub mod formatter;
pub mod ids;
pub mod math;
pub mod number;
mod patterns;
mod table;

pub use converter::{Converter, ErrorCode, UnitsConverter};
pub use formatter::UnitsFormatter;
pub use ids::{
    GroupId, SymbolId, UNITLESS, find_unit_group, group_count, group_of, is_group, is_unit,
    is_unit_symbol, unit_count,
};
pub use number::NumberFormat;
pub use table::{GROUP_COUNT, UNIT_COUNT};

/// Number of display symbols over all units: the catalog symbols plus one kind-1 long-name
/// symbol for every unit whose catalog lists no kind-1 text (every unit but the 28 carbon units
/// and the metric ton, which has no symbols).
pub const SYMBOL_COUNT: usize = table::SYMBOL_COUNT + 806;

/// A 7-int dimension tag: exponents of length, mass, time, electric current, temperature,
/// amount of substance and luminous intensity, in that order.
pub type DimTag = [i8; 7];

/// The all-zero dimension tag.
pub const DIMENSIONLESS_TAG: DimTag = [0; 7];

/// One row of the static group table.
#[derive(Debug, Clone, Copy)]
pub(crate) struct GroupRow {
    /// Global name of the group.
    pub name: &'static str,
    /// Tag the group registers for [`find_unit_group`].
    pub registered_tag: DimTag,
    /// Index of the group's first unit in the flat unit table.
    pub first_unit: u16,
    /// Number of units in the group.
    pub unit_count: u16,
}

/// One row of the static unit table.
#[derive(Debug, Clone, Copy)]
pub(crate) struct UnitRow {
    /// Unit id (no symbol bits).
    pub id: u32,
    /// Global name.
    pub name: &'static str,
    /// Factor to SI.
    pub factor: f64,
    /// Offset to SI; `Some` only for linear (offset) converters.
    pub offset: Option<f64>,
    /// Converter dimension tag.
    pub tag: DimTag,
    /// First symbol in the flat symbol table.
    pub sym_start: u16,
    /// Number of symbols listed for the unit.
    pub sym_len: u8,
}

/// Text of a display symbol.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SymText {
    /// Plain en-US symbol text, used to display and to parse the symbol.
    Text(&'static str),
    /// Legacy catalog key.
    Key(&'static str),
    /// Legacy placeholder for a missing translation.
    Untranslated(&'static str),
    /// A symbol shown as nothing but parsed from the given text (the kind-1 symbol of the
    /// unitless unit, parsed from its long name).
    Hidden(&'static str),
    /// A formatting pattern (feet-inch, degree-minute-second); `x` marks a number slot.
    Pattern(&'static str),
}

impl SymText {
    /// The string used to display the symbol (and, except for [`SymText::Hidden`], to parse
    /// it).
    #[inline]
    #[must_use]
    pub const fn as_str(&self) -> &'static str {
        match *self {
            SymText::Key(s) | SymText::Untranslated(s) | SymText::Text(s) | SymText::Pattern(s) => {
                s
            }
            SymText::Hidden(_) => "",
        }
    }

    /// The string the parser matches for the symbol.
    #[inline]
    #[must_use]
    pub const fn parse_str(&self) -> &'static str {
        match *self {
            SymText::Key(s)
            | SymText::Untranslated(s)
            | SymText::Text(s)
            | SymText::Hidden(s)
            | SymText::Pattern(s) => s,
        }
    }

    /// Whether the symbol is a literal token (not a formatting pattern).
    #[inline]
    #[must_use]
    pub const fn is_literal(&self) -> bool {
        !matches!(self, SymText::Pattern(_))
    }
}

/// One row of the static symbol table.
#[derive(Debug, Clone, Copy)]
pub(crate) struct SymbolRow {
    /// Index of the owning unit in the flat unit table.
    pub unit: u16,
    /// Symbol kind (bits 20 and up of a symbol id).
    pub kind: u8,
    /// Symbol text.
    pub text: SymText,
}

/// Read-only view of one unit of the material engine.
#[derive(Debug, Clone, Copy)]
pub struct UnitInfo {
    row: &'static UnitRow,
}

impl UnitInfo {
    /// The unit id (group and unit bits only).
    #[inline]
    #[must_use]
    pub fn id(&self) -> u32 {
        self.row.id
    }

    /// The unit's global name (for example `Meter`, `DegreeCelsius`).
    #[inline]
    #[must_use]
    pub fn global_name(&self) -> &'static str {
        self.row.name
    }

    /// Factor from this unit to SI.
    #[inline]
    #[must_use]
    pub fn factor(&self) -> f64 {
        self.row.factor
    }

    /// Offset to SI for linear (offset) converters, `None` for plain factor converters.
    #[inline]
    #[must_use]
    pub fn offset(&self) -> Option<f64> {
        self.row.offset
    }

    /// The converter's dimension tag (may differ from the group's registered tag).
    #[inline]
    #[must_use]
    pub fn tag(&self) -> DimTag {
        self.row.tag
    }

    /// The group id (`id & 0xff000`).
    #[inline]
    #[must_use]
    pub fn group(&self) -> GroupId {
        self.row.id & 0xff000
    }

    /// The converter of this unit.
    #[inline]
    #[must_use]
    pub fn converter(&self) -> Converter {
        Converter::from_row(self.row)
    }

    /// Number of symbol kinds of the unit: the highest listed kind, 0 when it has none.
    /// Symbol ids for kinds `1..=symbol_count()` are reported for the unit.
    #[must_use]
    pub fn symbol_count(&self) -> u32 {
        self.symbols().map(|(k, _)| k).max().unwrap_or(0)
    }

    /// The listed symbols as `(kind, text)` pairs, in kind order. Kind 1 is the unit's long
    /// name unless the catalog lists a kind-1 text of its own.
    pub fn symbols(&self) -> impl Iterator<Item = (u32, SymText)> + use<> {
        let c = catalog();
        let i = unit_index(self.row.id).map_or(0, usize::from);
        c.rows[c.start[i] as usize..c.start[i + 1] as usize]
            .iter()
            .map(|s| (u32::from(s.kind), s.text))
    }

    /// The symbol of the given kind, if the catalog lists one.
    #[must_use]
    pub fn symbol(&self, kind: u32) -> Option<SymText> {
        self.symbols().find(|&(k, _)| k == kind).map(|(_, t)| t)
    }
}

/// Read-only view of one unit group of the material engine.
#[derive(Debug, Clone, Copy)]
pub struct GroupInfo {
    index: usize,
}

impl GroupInfo {
    /// The group id (`group_index << 12`, 1-based index).
    #[inline]
    #[must_use]
    pub fn id(&self) -> GroupId {
        ((self.index as u32) + 1) << 12
    }

    /// The group's global name (for example `Length`).
    #[inline]
    #[must_use]
    pub fn global_name(&self) -> &'static str {
        table::GROUPS[self.index].name
    }

    /// The tag the group registers for [`find_unit_group`].
    #[inline]
    #[must_use]
    pub fn registered_tag(&self) -> DimTag {
        table::GROUPS[self.index].registered_tag
    }

    /// Number of units in the group.
    #[inline]
    #[must_use]
    pub fn unit_count(&self) -> u32 {
        u32::from(table::GROUPS[self.index].unit_count)
    }

    /// The units of the group, in id order.
    pub fn units(&self) -> impl Iterator<Item = UnitInfo> + use<> {
        let g = &table::GROUPS[self.index];
        let start = g.first_unit as usize;
        let end = start + g.unit_count as usize;
        table::UNITS[start..end].iter().map(|row| UnitInfo { row })
    }
}

/// Looks up a unit by id with the bounds checks of the converter lookup: group =
/// `(id >> 12) & 0xff`, unit = `id & 0xfff`, both 1-based. Symbol bits are ignored.
#[inline]
#[must_use]
pub fn unit(id: u32) -> Option<UnitInfo> {
    unit_row(id).map(|row| UnitInfo { row })
}

#[inline]
pub(crate) fn unit_row(id: u32) -> Option<&'static UnitRow> {
    unit_index(id).map(|i| &table::UNITS[i as usize])
}

/// Index of a unit id in the flat unit table, with the converter lookup's bounds checks.
#[inline]
pub(crate) fn unit_index(id: u32) -> Option<u16> {
    let g = ((id >> 12) & 0xff) as usize;
    let u = (id & 0xfff) as usize;
    if g == 0 || u == 0 || g > table::GROUPS.len() {
        return None;
    }
    let group = &table::GROUPS[g - 1];
    if u > group.unit_count as usize {
        return None;
    }
    Some(group.first_unit + (u - 1) as u16)
}

/// Looks up a group by its id (`group << 12`). Returns `None` for anything that is not a valid
/// group id.
#[must_use]
pub fn group(id: GroupId) -> Option<GroupInfo> {
    if !is_group(id) {
        return None;
    }
    let g = ((id >> 12) & 0xff) as usize;
    (g >= 1 && g <= table::GROUPS.len()).then_some(GroupInfo { index: g - 1 })
}

/// All groups in id order.
pub fn groups() -> impl Iterator<Item = GroupInfo> {
    (0..table::GROUPS.len()).map(|index| GroupInfo { index })
}

/// All units in id order.
pub fn units() -> impl Iterator<Item = UnitInfo> {
    table::UNITS.iter().map(|row| UnitInfo { row })
}

/// Finds a unit by its global name (exact, case-sensitive).
#[must_use]
pub fn unit_by_global_name(name: &str) -> Option<UnitInfo> {
    table::UNITS
        .iter()
        .find(|r| r.name == name)
        .map(|row| UnitInfo { row })
}

/// Finds a group by its global name (exact, case-sensitive).
#[must_use]
pub fn group_by_global_name(name: &str) -> Option<GroupInfo> {
    table::GROUPS
        .iter()
        .position(|g| g.name == name)
        .map(|index| GroupInfo { index })
}

/// The symbol ids reported for a unit: `(kind << 20) | unit` for kinds `1..=symbol_count`.
/// Returns an empty iterator for an unknown unit.
pub fn unit_symbols(unit_id: u32) -> impl Iterator<Item = SymbolId> {
    let base = unit_id & 0xfffff;
    let count = unit(base).map_or(0, |u| u.symbol_count());
    (1..=count).map(move |k| (k << 20) | base)
}

/// The display text of a symbol id (`(kind << 20) | unit`), when the catalog lists it.
#[must_use]
pub fn symbol_text(symbol_id: SymbolId) -> Option<SymText> {
    let kind = symbol_id >> 20;
    unit(symbol_id & 0xfffff)?.symbol(kind)
}

pub(crate) fn symbol_rows() -> &'static [SymbolRow] {
    &catalog().rows
}

pub(crate) fn unit_rows() -> &'static [UnitRow] {
    &table::UNITS
}

/// Every display symbol, grouped by unit in unit-table order and by kind within a unit.
struct SymbolCatalog {
    rows: Vec<SymbolRow>,
    /// `start[i]..start[i + 1]` are the rows of unit `i`.
    start: Vec<u32>,
}

fn catalog() -> &'static SymbolCatalog {
    static CATALOG: std::sync::OnceLock<SymbolCatalog> = std::sync::OnceLock::new();
    CATALOG.get_or_init(|| {
        let mut rows = Vec::with_capacity(SYMBOL_COUNT);
        let mut start = Vec::with_capacity(table::UNITS.len() + 1);
        for (i, u) in table::UNITS.iter().enumerate() {
            start.push(rows.len() as u32);
            let listed = &table::SYMBOLS[u.sym_start as usize..][..u.sym_len as usize];
            let long = formatter::lookup_display_name(&formatter::UNIT_DISPLAY_NAMES, u.id);
            if !long.is_empty() && !listed.iter().any(|s| s.kind == 1) {
                // The unitless unit shows nothing; its long name only parses.
                let text = if u.id == UNITLESS {
                    SymText::Hidden(long)
                } else {
                    SymText::Text(long)
                };
                rows.push(SymbolRow {
                    unit: i as u16,
                    kind: 1,
                    text,
                });
            }
            rows.extend_from_slice(listed);
        }
        start.push(rows.len() as u32);
        SymbolCatalog { rows, start }
    })
}
