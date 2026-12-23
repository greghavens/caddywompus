//! The configuration table model (design-structure.md §17).
//!
//! A configured design has one top table whose rows are the configurations and whose
//! columns each control one aspect of the design. Columns can be grouped into custom theme
//! tables, and four built-in theme tables (appearance, physical material, plastic rule and
//! sheet-metal rule) hold their own kinds of column; a theme column in the top table picks
//! which row of its theme table applies. This module holds the stored data and the pure
//! table algorithms (naming, row deletion, theme grouping and column moves); the design
//! applies the values to the model.

use serde::{Deserialize, Serialize};

/// The id of the top table.
pub const TOP_TABLE_ID: &str = "1";
/// The id of the appearance theme table.
pub const APPEARANCE_TABLE_ID: &str = "2";
/// The id of the physical-material theme table.
pub const MATERIAL_TABLE_ID: &str = "3";
/// The id of the sheet-metal-rule theme table.
pub const SHEET_METAL_TABLE_ID: &str = "4";
/// The id of the plastic-rule theme table.
pub const PLASTIC_TABLE_ID: &str = "5";

/// The name of the top table.
pub const TOP_TABLE_NAME: &str = "Configurations";
/// The base of default top-table row names.
pub const ROW_BASE: &str = "Configuration";
/// The base of default theme-table row names.
pub const THEME_ROW_BASE: &str = "Theme";
/// The base of default custom theme table names.
pub const THEME_TABLE_BASE: &str = "Theme Table";
/// The default name of a snap added with an empty name.
pub const NEW_SNAP_NAME: &str = "New Snap";
/// The most rows a table holds.
pub const MAX_ROWS: usize = 500;

/// The kind of a table.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum TableKind {
    /// The top table.
    Top,
    /// A user-created theme table.
    CustomTheme,
    /// The appearance theme table.
    Appearance,
    /// The physical-material theme table.
    Material,
    /// The plastic-rule theme table.
    PlasticRule,
    /// The sheet-metal-rule theme table.
    SheetMetalRule,
}

impl TableKind {
    /// The fixed id and name of a built-in theme table.
    #[must_use]
    pub const fn builtin(self) -> Option<(&'static str, &'static str)> {
        match self {
            Self::Appearance => Some((APPEARANCE_TABLE_ID, "Appearance Themes")),
            Self::Material => Some((MATERIAL_TABLE_ID, "Physical Material Themes")),
            Self::PlasticRule => Some((PLASTIC_TABLE_ID, "Plastic Rule Themes")),
            Self::SheetMetalRule => Some((SHEET_METAL_TABLE_ID, "Sheet Metal Rule Themes")),
            Self::Top | Self::CustomTheme => None,
        }
    }

    /// Whether the kind is one of the four built-in theme tables.
    #[must_use]
    pub const fn is_builtin(self) -> bool {
        self.builtin().is_some()
    }
}

/// `ConfigurationFeatureAspectTypes`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize)]
#[repr(i32)]
pub enum FeatureAspect {
    /// The thread type.
    ThreadType = 0,
    /// The thread size.
    ThreadSize = 1,
    /// The thread designation.
    ThreadDesignation = 2,
    /// The thread class.
    ThreadClass = 3,
    /// Whether the thread is modeled.
    ThreadModeled = 4,
    /// Whether the thread runs the full length.
    ThreadFullLength = 5,
    /// Whether the thread is right-handed.
    ThreadIsRightHanded = 6,
    /// A joint's alignment flip.
    JointFlip = 7,
    /// A joint's first snap.
    JointSnapOne = 8,
    /// A joint's second snap.
    JointSnapTwo = 9,
    /// A clearance hole's standard.
    ClearanceHoleStandard = 10,
    /// A clearance hole's fastener type.
    ClearanceHoleType = 11,
    /// A clearance hole's size.
    ClearanceHoleSize = 12,
    /// A clearance hole's fit.
    ClearanceHoleFit = 13,
}

impl FeatureAspect {
    /// Every aspect in ordinal order.
    pub const ALL: [Self; 14] = [
        Self::ThreadType,
        Self::ThreadSize,
        Self::ThreadDesignation,
        Self::ThreadClass,
        Self::ThreadModeled,
        Self::ThreadFullLength,
        Self::ThreadIsRightHanded,
        Self::JointFlip,
        Self::JointSnapOne,
        Self::JointSnapTwo,
        Self::ClearanceHoleStandard,
        Self::ClearanceHoleType,
        Self::ClearanceHoleSize,
        Self::ClearanceHoleFit,
    ];

    /// The aspect with an ordinal.
    #[must_use]
    pub fn from_ordinal(v: i32) -> Option<Self> {
        usize::try_from(v)
            .ok()
            .and_then(|i| Self::ALL.get(i).copied())
    }

    /// The aspect's display name (a column title is `<feature name> <aspect name>`).
    #[must_use]
    pub const fn display_name(self) -> &'static str {
        match self {
            Self::ThreadType => "Thread Type",
            Self::ThreadSize | Self::ClearanceHoleSize => "Size",
            Self::ThreadDesignation => "Designation",
            Self::ThreadClass => "Class",
            Self::ThreadModeled => "Modeled",
            Self::ThreadFullLength => "Full Length",
            Self::ThreadIsRightHanded => "Right Handed",
            Self::JointFlip => "Flip",
            Self::JointSnapOne => "Snap 1",
            Self::JointSnapTwo => "Snap 2",
            Self::ClearanceHoleStandard => "Standard",
            Self::ClearanceHoleType => "Fastener Type",
            Self::ClearanceHoleFit => "Fit",
        }
    }

    /// Whether the aspect's cells are boolean cells.
    #[must_use]
    pub const fn is_boolean(self) -> bool {
        matches!(
            self,
            Self::ThreadModeled
                | Self::ThreadFullLength
                | Self::ThreadIsRightHanded
                | Self::JointFlip
        )
    }

    /// Whether the aspect's column is a joint snap column.
    #[must_use]
    pub const fn is_snap(self) -> bool {
        matches!(self, Self::JointSnapOne | Self::JointSnapTwo)
    }

    /// Whether the aspect belongs to a joint.
    #[must_use]
    pub const fn is_joint(self) -> bool {
        matches!(
            self,
            Self::JointFlip | Self::JointSnapOne | Self::JointSnapTwo
        )
    }

    /// The aspects that drive this one (a change to any of them recommends new values
    /// for it): within a thread family each of type, size and designation drives the
    /// ones after it, and within a clearance hole the standard drives the fastener type
    /// and both drive the size.
    #[must_use]
    pub const fn driving(self) -> &'static [Self] {
        match self {
            Self::ThreadSize => &[Self::ThreadType],
            Self::ThreadDesignation => &[Self::ThreadType, Self::ThreadSize],
            Self::ThreadClass => &[
                Self::ThreadType,
                Self::ThreadSize,
                Self::ThreadDesignation,
            ],
            Self::ClearanceHoleType => &[Self::ClearanceHoleStandard],
            Self::ClearanceHoleSize => {
                &[Self::ClearanceHoleStandard, Self::ClearanceHoleType]
            }
            _ => &[],
        }
    }

    /// Whether the aspect belongs to a thread (a thread feature or a tapped hole).
    #[must_use]
    pub const fn is_thread(self) -> bool {
        (self as i32) <= 6
    }

    /// Whether the aspect belongs to a clearance hole.
    #[must_use]
    pub const fn is_clearance(self) -> bool {
        (self as i32) >= 10
    }
}

/// A component property a property column targets.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum PropertyKind {
    /// `Component.partNumber`.
    PartNumber,
    /// `Component.description`.
    Description,
}

impl PropertyKind {
    /// The property's display name.
    #[must_use]
    pub const fn display_name(self) -> &'static str {
        match self {
            Self::PartNumber => "Part Number",
            Self::Description => "Description",
        }
    }
}

/// What a visibility column switches.
#[derive(Clone, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum VisTarget {
    /// An occurrence path from the root.
    Occurrence(Vec<u64>),
    /// A body by its source entry and ordinal.
    Body(u64, u32),
    /// A sketch entry.
    Sketch(u64),
    /// A construction entry.
    Construction(u64),
}

/// What an appearance or material column assigns to.
#[derive(Clone, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum AssetTarget {
    /// The root component (an appearance column: the root occurrence).
    Root,
    /// An occurrence path from the root.
    Occurrence(Vec<u64>),
    /// A body by its source entry and ordinal.
    Body(u64, u32),
}

/// What a column controls.
#[derive(Clone, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum Target {
    /// A parameter, by index.
    Parameter(u64),
    /// A timeline feature or group, by entry index.
    Suppress(u64),
    /// An entity's light bulb.
    Visibility(VisTarget),
    /// A component property.
    Property(u64, PropertyKind),
    /// A feature aspect of a timeline entry.
    Aspect(u64, FeatureAspect),
    /// The configuration of a referenced configured design (an occurrence path).
    Insert(Vec<u64>),
    /// The design a referenced occurrence places (an occurrence path).
    InsertStandard(Vec<u64>),
    /// The row of a theme table, by the table's id.
    Theme(String),
    /// An appearance.
    Appearance(AssetTarget),
    /// A physical material.
    Material(AssetTarget),
    /// A component's plastic rule.
    PlasticRule(u64),
    /// A component's sheet-metal rule.
    SheetMetalRule(u64),
}

/// A cell value.
#[derive(Clone, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum Cell {
    /// A parameter expression.
    Expression(String),
    /// A boolean: suppression columns store `isSuppressed`, visibility columns the light
    /// bulb, boolean aspects their value.
    Bool(bool),
    /// A string: a property or a string aspect.
    Text(String),
    /// A row id: a theme cell's theme row, an insert cell's configuration.
    Row(String),
    /// A joint snap id.
    Snap(String),
    /// A replace-design id; `None` keeps the original design.
    Replace(Option<String>),
    /// An appearance, material or rule name; `None` inherits.
    Asset(Option<String>),
}

/// A row.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct Row {
    /// The stable id.
    pub id: String,
    /// The name.
    pub name: String,
    /// Whether this is the hidden test row.
    pub test: bool,
}

/// A joint snap of a snap column.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Snap {
    /// The stable id.
    pub id: String,
    /// The name.
    pub name: String,
    /// The joint side the snap puts in place.
    pub side: crate::assemblies::store::SideSpec,
}

/// A replace design of an insert-standard-design column.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct ReplaceDesign {
    /// The stable id.
    pub id: String,
    /// The name.
    pub name: String,
    /// The design file.
    pub path: String,
}

/// A column.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Column {
    /// The stable id.
    pub id: String,
    /// The title set by the user; `None` derives it from the target.
    pub title: Option<String>,
    /// What the column controls.
    pub target: Target,
    /// One cell per row of the table, in row order (the test row included).
    pub cells: Vec<Cell>,
    /// The snaps of a joint snap column.
    pub snaps: Vec<Snap>,
    /// The replace designs of an insert-standard-design column.
    pub replaces: Vec<ReplaceDesign>,
    /// The design file an insert-standard-design column's occurrence placed when the
    /// column was made.
    #[serde(default)]
    pub original: Option<String>,
}

/// A table.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Table {
    /// The id.
    pub id: String,
    /// The name.
    pub name: String,
    /// The kind.
    pub kind: TableKind,
    /// The rows in order (the test row last).
    pub rows: Vec<Row>,
    /// The columns in order.
    pub columns: Vec<Column>,
    /// How many rows were deleted (default names never reuse a number).
    pub deleted: u64,
}

/// Why a table edit was refused.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum TableError {
    /// An argument problem (code 3).
    Invalid(&'static str),
    /// An argument problem reported with code 5.
    Unsupported(&'static str),
    /// An internal inconsistency (code 2).
    Internal(&'static str),
}

/// Whether a row or theme-table name is acceptable: not empty, not only white space, and
/// free of the characters `" : > < | ? * / [ \ ]`.
#[must_use]
pub fn valid_name(name: &str) -> bool {
    !name.trim().is_empty()
        && !name.contains(['"', ':', '>', '<', '|', '?', '*', '/', '[', '\\', ']'])
}

/// `name` itself when free, otherwise the first free `name (n)` from 1.
#[must_use]
pub fn suffixed(name: &str, taken: impl Fn(&str) -> bool) -> String {
    if !taken(name) {
        return name.to_owned();
    }
    (1u64..)
        .map(|n| format!("{name} ({n})"))
        .find(|n| !taken(n))
        .unwrap_or_default()
}

impl Table {
    /// A new empty table.
    #[must_use]
    pub fn new(id: &str, name: &str, kind: TableKind) -> Self {
        Self {
            id: id.to_owned(),
            name: name.to_owned(),
            kind,
            rows: Vec::new(),
            columns: Vec::new(),
            deleted: 0,
        }
    }

    /// The rows the API shows (the test row excluded).
    pub fn visible(&self) -> impl Iterator<Item = &Row> {
        self.rows.iter().filter(|r| !r.test)
    }

    /// The number of visible rows.
    #[must_use]
    pub fn count(&self) -> usize {
        self.visible().count()
    }

    /// The position of a row (test row included) by id.
    #[must_use]
    pub fn row_pos(&self, id: &str) -> Option<usize> {
        self.rows.iter().position(|r| r.id == id)
    }

    /// The position of a column by id.
    #[must_use]
    pub fn column_pos(&self, id: &str) -> Option<usize> {
        self.columns.iter().position(|c| c.id == id)
    }

    /// The visible row at an index.
    #[must_use]
    pub fn visible_at(&self, i: usize) -> Option<&Row> {
        self.visible().nth(i)
    }

    /// The visible index of a row.
    #[must_use]
    pub fn visible_index(&self, id: &str) -> Option<usize> {
        self.visible().position(|r| r.id == id)
    }

    /// Whether a visible row has a name.
    #[must_use]
    pub fn has_name(&self, name: &str, except: Option<&str>) -> bool {
        self.visible()
            .any(|r| r.name == name && Some(r.id.as_str()) != except)
    }

    /// The default name of a new row: the base and the first number, starting from the
    /// row count plus the rows deleted so far, that no row uses.
    #[must_use]
    pub fn default_row_name(&self) -> String {
        let base = if self.kind == TableKind::Top {
            ROW_BASE
        } else {
            THEME_ROW_BASE
        };
        let start = self.count() as u64 + self.deleted;
        (start.max(1)..)
            .map(|n| format!("{base} {n}"))
            .find(|n| !self.has_name(n, None))
            .unwrap_or_default()
    }

    /// The name a row copy gets: an empty name means the source's name; either way a
    /// name in use gets the first free ` (n)` suffix.
    #[must_use]
    pub fn copy_name(&self, source: &str, name: &str) -> String {
        let base = if name.is_empty() { source } else { name };
        suffixed(base, |n| self.has_name(n, None))
    }

    /// Appends a row whose cells are copied from the row at `from`.
    pub fn push_row(&mut self, row: Row, from: usize) {
        let at = self
            .rows
            .iter()
            .position(|r| r.test)
            .unwrap_or(self.rows.len());
        self.insert_row(at, row, from);
    }

    /// Inserts a row at a position, its cells copied from the row at `from` (a position
    /// before the insertion).
    pub fn insert_row(&mut self, at: usize, row: Row, from: usize) {
        for c in &mut self.columns {
            let cell = c
                .cells
                .get(from)
                .cloned()
                .or_else(|| c.cells.last().cloned());
            if let Some(cell) = cell {
                c.cells.insert(at.min(c.cells.len()), cell);
            }
        }
        self.rows.insert(at, row);
    }

    /// Removes a row and its cells.
    pub fn remove_row(&mut self, pos: usize) {
        self.rows.remove(pos);
        for c in &mut self.columns {
            if pos < c.cells.len() {
                c.cells.remove(pos);
            }
        }
        self.deleted += 1;
    }

    /// The visible row that takes over from a deleted one: the top table prefers the
    /// next row below and falls back to the nearest above; a theme table prefers the row
    /// above and takes the row below only when the deleted row was the first.
    #[must_use]
    pub fn successor(&self, id: &str) -> Option<String> {
        let rows: Vec<&Row> = self.visible().collect();
        let i = rows.iter().position(|r| r.id == id)?;
        let below = rows.get(i + 1).map(|r| r.id.clone());
        let above = i.checked_sub(1).map(|j| rows[j].id.clone());
        if self.kind == TableKind::Top {
            below.or(above)
        } else {
            above.or(below)
        }
    }
}

/// The configuration data of a design.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct ConfigStore {
    /// The tables: the top table first, then theme tables in creation order.
    pub tables: Vec<Table>,
    /// The id of the active top-table row.
    pub active: String,
    /// Whether a default property column was edited (it makes the design configured).
    pub property_edited: bool,
    /// Whether the table was loaded from a saved file (it makes the design configured).
    pub loaded: bool,
    /// While set, model edits are the table's own and are not echoed into the cells.
    pub applying: bool,
    /// What design files give for configurations, as recorded in the history.
    pub prepared:
        std::collections::BTreeMap<(String, Option<String>), crate::journal::ComponentTree>,
    /// The configuration row each referenced component of a configured design shows.
    pub reference_rows: std::collections::BTreeMap<u64, String>,
    /// The configuration rules, in order, in their descriptor JSON.
    pub rules: Vec<String>,
    /// The last number used for minted rule and block ids.
    pub rules_counter: u64,
    /// The statuses of the last rule run.
    pub statuses: Vec<super::rules::engine::RuleStatus>,
    /// The ids of the top-table columns whose values a custom configuration may set.
    pub customized: std::collections::BTreeSet<String>,
}

impl ConfigStore {
    /// The top table.
    #[must_use]
    pub fn top(&self) -> Option<&Table> {
        self.tables.first().filter(|t| t.kind == TableKind::Top)
    }

    /// A table by id.
    #[must_use]
    pub fn table(&self, id: &str) -> Option<&Table> {
        self.tables.iter().find(|t| t.id == id)
    }

    /// A table by id, mutably.
    pub fn table_mut(&mut self, id: &str) -> Option<&mut Table> {
        self.tables.iter_mut().find(|t| t.id == id)
    }

    /// The table and position of a column by id.
    #[must_use]
    pub fn find_column(&self, id: &str) -> Option<(usize, usize)> {
        self.tables
            .iter()
            .enumerate()
            .find_map(|(t, table)| table.column_pos(id).map(|c| (t, c)))
    }

    /// The table holding a column that targets `target`, searching the top table and
    /// the custom theme tables.
    #[must_use]
    pub fn column_for(&self, target: &Target) -> Option<(usize, usize)> {
        self.tables.iter().enumerate().find_map(|(t, table)| {
            if matches!(table.kind, TableKind::Top | TableKind::CustomTheme) {
                table
                    .columns
                    .iter()
                    .position(|c| c.target == *target)
                    .map(|c| (t, c))
            } else {
                None
            }
        })
    }

    /// The position of the top table's theme column for a theme table.
    #[must_use]
    pub fn theme_column(&self, table_id: &str) -> Option<usize> {
        self.top()?
            .columns
            .iter()
            .position(|c| c.target == Target::Theme(table_id.to_owned()))
    }

    /// The row of a table that applies for a top-table row: the row itself for the top
    /// table, the referenced theme row for a theme table.
    #[must_use]
    pub fn row_for(&self, table_id: &str, top_row: &str) -> Option<String> {
        let top = self.top()?;
        if table_id == top.id {
            return Some(top_row.to_owned());
        }
        let c = self.theme_column(table_id)?;
        let p = top.row_pos(top_row)?;
        match top.columns[c].cells.get(p)? {
            Cell::Row(r) => Some(r.clone()),
            _ => None,
        }
    }

    /// The cell of a column (in any table) that applies for a top-table row.
    #[must_use]
    pub fn effective(&self, t: usize, c: usize, top_row: &str) -> Option<&Cell> {
        let table = &self.tables[t];
        let row = self.row_for(&table.id, top_row)?;
        let p = table.row_pos(&row)?;
        table.columns[c].cells.get(p)
    }

    /// The name of a new custom theme table: `Theme Table n` with the lowest free `n`.
    #[must_use]
    pub fn theme_table_name(&self) -> String {
        (1u64..)
            .map(|n| format!("{THEME_TABLE_BASE} {n}"))
            .find(|n| !self.tables.iter().any(|t| t.name == *n))
            .unwrap_or_default()
    }

    /// Groups top-table columns into a theme table. `columns` are positions in the top
    /// table; the theme table gets one row per distinct combination of their values, in
    /// order of first appearance down the top table, and a theme column replaces them at
    /// the position of the leftmost one. `ids` supplies fresh ids (rows first, then the
    /// theme column); `theme_id` is the new table's id.
    ///
    /// # Errors
    /// [`TableError::Internal`] without a top table or when the ids run out.
    pub fn make_theme(
        &mut self,
        theme_id: &str,
        name: &str,
        columns: &[usize],
        ids: &mut impl Iterator<Item = String>,
    ) -> Result<(), TableError> {
        let top_pos = 0;
        if self.top().is_none() {
            return Err(TableError::Internal("there is no top table"));
        }
        let mut sorted = columns.to_vec();
        sorted.sort_unstable();
        let leftmost = *sorted.first().ok_or(TableError::Invalid("no columns"))?;
        let top = &self.tables[top_pos];
        let mut theme = Table::new(theme_id, name, TableKind::CustomTheme);
        let mut combos: Vec<Vec<Cell>> = Vec::new();
        let mut row_of: Vec<String> = Vec::new();
        for (p, _) in top.rows.iter().enumerate() {
            let combo: Vec<Cell> = sorted
                .iter()
                .map(|&c| top.columns[c].cells[p].clone())
                .collect();
            let k = if let Some(k) = combos.iter().position(|x| *x == combo) {
                k
            } else {
                combos.push(combo);
                theme.rows.push(Row {
                    id: ids.next().ok_or(TableError::Internal("out of ids"))?,
                    name: format!("{THEME_ROW_BASE} {}", combos.len()),
                    test: false,
                });
                combos.len() - 1
            };
            row_of.push(theme.rows[k].id.clone());
        }
        let column_id = ids.next().ok_or(TableError::Internal("out of ids"))?;
        let top = &mut self.tables[top_pos];
        for (i, &c) in sorted.iter().enumerate() {
            let mut col = top.columns[c].clone();
            col.cells = combos.iter().map(|combo| combo[i].clone()).collect();
            theme.columns.push(col);
        }
        for &c in sorted.iter().rev() {
            top.columns.remove(c);
        }
        top.columns.insert(
            leftmost.min(top.columns.len()),
            Column {
                id: column_id,
                title: None,
                target: Target::Theme(theme_id.to_owned()),
                cells: row_of.into_iter().map(Cell::Row).collect(),
                snaps: Vec::new(),
                replaces: Vec::new(),
                original: None,
            },
        );
        self.tables.push(theme);
        Ok(())
    }

    /// For every top-table row, the cells of `columns` of table `from` that apply to it.
    fn values_per_top_row(&self, from: usize, columns: &[usize]) -> Vec<Vec<Cell>> {
        let top = &self.tables[0];
        let source = &self.tables[from];
        top.rows
            .iter()
            .map(|r| {
                let row = self.row_for(&source.id, &r.id).unwrap_or_default();
                let p = source.row_pos(&row).unwrap_or(0);
                columns
                    .iter()
                    .map(|&c| {
                        source.columns[c]
                            .cells
                            .get(p)
                            .cloned()
                            .unwrap_or(Cell::Bool(false))
                    })
                    .collect()
            })
            .collect()
    }

    /// Moves columns (positions in table `from`) to table `to`, keeping every top-table
    /// row's effective values. Into the top table the columns are appended; into a theme
    /// table, theme rows are split where the moved values now differ (a theme row keeps
    /// its first combination; each further combination gets a new `Theme n` row copied
    /// from it) and the top table's theme cells are re-pointed. `ids` supplies new row
    /// ids.
    ///
    /// # Errors
    /// [`TableError::Internal`] when a table is missing or the ids run out.
    pub fn move_columns(
        &mut self,
        from: usize,
        columns: &[usize],
        to: usize,
        ids: &mut impl Iterator<Item = String>,
    ) -> Result<(), TableError> {
        let mut sorted = columns.to_vec();
        sorted.sort_unstable();
        let values = self.values_per_top_row(from, &sorted);
        let moved: Vec<Column> = sorted
            .iter()
            .map(|&c| self.tables[from].columns[c].clone())
            .collect();
        for &c in sorted.iter().rev() {
            self.tables[from].columns.remove(c);
        }
        if to == 0 {
            let top = &mut self.tables[0];
            for (i, mut col) in moved.into_iter().enumerate() {
                col.cells = values.iter().map(|v| v[i].clone()).collect();
                top.columns.push(col);
            }
            return Ok(());
        }
        let theme_id = self.tables[to].id.clone();
        let theme_col = self
            .theme_column(&theme_id)
            .ok_or(TableError::Internal("the theme table has no theme column"))?;
        let top_rows: Vec<String> = self.tables[0].rows.iter().map(|r| r.id.clone()).collect();
        let current: Vec<String> = top_rows
            .iter()
            .map(|r| self.row_for(&theme_id, r).unwrap_or_default())
            .collect();
        let first_values: Vec<Cell> = values.first().cloned().unwrap_or_default();
        let theme = &mut self.tables[to];
        let base_rows = theme.rows.len();
        // Every theme row starts with the values of the first top row that uses it, or
        // of the first top row when none does.
        let mut keys: Vec<(String, Vec<Cell>, String)> = Vec::new();
        let mut new_cells: Vec<Vec<Cell>> = vec![first_values; base_rows];
        let mut claimed = vec![false; base_rows];
        let mut pointer = Vec::new();
        for (p, theme_row) in current.iter().enumerate() {
            let v = &values[p];
            if let Some((_, _, id)) = keys.iter().find(|(r, x, _)| r == theme_row && x == v) {
                pointer.push(id.clone());
                continue;
            }
            let Some(rp) = theme.row_pos(theme_row) else {
                return Err(TableError::Internal("a theme cell points nowhere"));
            };
            let id = if rp < claimed.len() && !claimed[rp] {
                claimed[rp] = true;
                new_cells[rp].clone_from(v);
                theme_row.clone()
            } else {
                let id = ids.next().ok_or(TableError::Internal("out of ids"))?;
                let name = theme.default_row_name();
                theme.insert_row(
                    theme.rows.len(),
                    Row {
                        id: id.clone(),
                        name,
                        test: false,
                    },
                    rp,
                );
                new_cells.push(v.clone());
                id
            };
            keys.push((theme_row.clone(), v.clone(), id.clone()));
            pointer.push(id);
        }
        for (i, mut col) in moved.into_iter().enumerate() {
            col.cells = new_cells.iter().map(|v| v[i].clone()).collect();
            theme.columns.push(col);
        }
        let top = &mut self.tables[0];
        for (p, id) in pointer.into_iter().enumerate() {
            top.columns[theme_col].cells[p] = Cell::Row(id);
        }
        Ok(())
    }

    /// Removes a theme table and its theme column; with `keep_columns` its columns are
    /// first moved back to the end of the top table with each row's effective values.
    pub fn remove_theme(&mut self, theme: usize, keep_columns: bool) {
        if keep_columns {
            let all: Vec<usize> = (0..self.tables[theme].columns.len()).collect();
            let _ = self.move_columns(theme, &all, 0, &mut std::iter::empty());
        }
        let id = self.tables[theme].id.clone();
        if let Some(c) = self.theme_column(&id) {
            self.tables[0].columns.remove(c);
        }
        self.tables.remove(theme);
    }

    /// Deletes a theme-table row: the top table's theme cells that pointed at it move to
    /// the successor row; a theme table left without rows is removed with its theme
    /// column.
    pub fn delete_theme_row(&mut self, theme: usize, row: &str) {
        let table = &self.tables[theme];
        let successor = table.successor(row);
        let id = table.id.clone();
        let Some(pos) = table.row_pos(row) else {
            return;
        };
        self.tables[theme].remove_row(pos);
        match successor {
            Some(s) => {
                if let Some(c) = self.theme_column(&id) {
                    for cell in &mut self.tables[0].columns[c].cells {
                        if *cell == Cell::Row(row.to_owned()) {
                            *cell = Cell::Row(s.clone());
                        }
                    }
                }
            }
            None => self.remove_theme(theme, false),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn row(id: &str, name: &str) -> Row {
        Row {
            id: id.to_owned(),
            name: name.to_owned(),
            test: false,
        }
    }

    fn col(id: &str, cells: &[Cell]) -> Column {
        Column {
            id: id.to_owned(),
            title: None,
            target: Target::Parameter(id.len() as u64),
            cells: cells.to_vec(),
            snaps: Vec::new(),
            replaces: Vec::new(),
            original: None,
        }
    }

    fn text(s: &str) -> Cell {
        Cell::Text(s.to_owned())
    }

    fn store(rows: &[&str], columns: Vec<Column>) -> ConfigStore {
        let mut top = Table::new(TOP_TABLE_ID, TOP_TABLE_NAME, TableKind::Top);
        top.rows = rows.iter().map(|r| row(r, r)).collect();
        top.columns = columns;
        ConfigStore {
            tables: vec![top],
            active: rows[0].to_owned(),
            ..ConfigStore::default()
        }
    }

    fn ids() -> impl Iterator<Item = String> {
        (100..).map(|n| format!("id{n}"))
    }

    #[test]
    fn names_follow_the_count_plus_deletions() {
        let mut t = Table::new("1", "T", TableKind::Top);
        t.rows = vec![row("a", "Configuration 1"), row("b", "Configuration 2")];
        assert_eq!(t.default_row_name(), "Configuration 3");
        t.remove_row(1);
        // One row and one deletion: "Configuration 2" is free again but the count says 2.
        assert_eq!(t.default_row_name(), "Configuration 2");
        t.rows.push(row("c", "Configuration 2"));
        assert_eq!(t.default_row_name(), "Configuration 3");
        let theme = Table::new("x", "Theme Table 1", TableKind::CustomTheme);
        assert_eq!(theme.default_row_name(), "Theme 1");
    }

    #[test]
    fn copies_and_renames_take_a_counter() {
        let mut t = Table::new("1", "T", TableKind::Top);
        t.rows = vec![row("a", "Large"), row("b", "Large (1)")];
        assert_eq!(t.copy_name("Large", ""), "Large (2)");
        assert_eq!(t.copy_name("Large", "Small"), "Small");
        assert_eq!(t.copy_name("Large", "Large (1)"), "Large (1) (1)");
    }

    #[test]
    fn names_reject_blank_and_reserved_characters() {
        assert!(valid_name("Small-2"));
        for bad in [
            "", "   ", "a:b", "a/b", "a[b", "a]b", "a\\b", "a?b", "a*b", "a\"b", "a|b", "a<b",
        ] {
            assert!(!valid_name(bad), "{bad}");
        }
    }

    #[test]
    fn deleting_prefers_below_in_the_top_table_and_above_in_themes() {
        let mut t = Table::new("1", "T", TableKind::Top);
        t.rows = vec![row("a", "A"), row("b", "B"), row("c", "C")];
        assert_eq!(t.successor("b").as_deref(), Some("c"));
        assert_eq!(t.successor("c").as_deref(), Some("b"));
        t.kind = TableKind::CustomTheme;
        assert_eq!(t.successor("b").as_deref(), Some("a"));
        assert_eq!(t.successor("a").as_deref(), Some("b"));
    }

    #[test]
    fn a_theme_holds_one_row_per_distinct_combination() {
        let mut s = store(
            &["r1", "r2", "r3"],
            vec![
                col("p", &[text("1"), text("2"), text("1")]),
                col("q", &[text("x"), text("y"), text("x")]),
                col("w", &[text("k"), text("k"), text("m")]),
            ],
        );
        s.make_theme("t1", "Theme Table 1", &[1, 0], &mut ids())
            .unwrap();
        let top = &s.tables[0];
        assert_eq!(top.columns.len(), 2);
        assert_eq!(top.columns[0].target, Target::Theme("t1".into()));
        assert_eq!(top.columns[1].id, "w");
        let theme = &s.tables[1];
        assert_eq!(
            theme
                .rows
                .iter()
                .map(|r| r.name.as_str())
                .collect::<Vec<_>>(),
            ["Theme 1", "Theme 2"]
        );
        assert_eq!(theme.columns[0].cells, [text("1"), text("2")]);
        assert_eq!(theme.columns[1].cells, [text("x"), text("y")]);
        assert_eq!(
            top.columns[0].cells,
            [
                Cell::Row("id100".into()),
                Cell::Row("id101".into()),
                Cell::Row("id100".into())
            ]
        );
        let (t, c) = s.find_column("q").unwrap();
        assert_eq!(s.effective(t, c, "r2"), Some(&text("y")));
    }

    #[test]
    fn moving_into_a_theme_splits_rows_and_back_restores_values() {
        let mut s = store(
            &["r1", "r2", "r3"],
            vec![
                col("p", &[text("1"), text("1"), text("2")]),
                col("w", &[text("k"), text("m"), text("k")]),
            ],
        );
        s.make_theme("t1", "Theme Table 1", &[0], &mut ids())
            .unwrap();
        assert_eq!(s.tables[1].rows.len(), 2);
        // Move w (now at position 1 of the top table) into the theme.
        s.move_columns(0, &[1], 1, &mut (200..).map(|n| format!("n{n}")))
            .unwrap();
        let theme = &s.tables[1];
        assert_eq!(theme.rows.len(), 3);
        assert_eq!(theme.rows[2].name, "Theme 3");
        for (r, (p, w)) in ["r1", "r2", "r3"]
            .iter()
            .zip([("1", "k"), ("1", "m"), ("2", "k")])
        {
            let (t, c) = s.find_column("p").unwrap();
            assert_eq!(s.effective(t, c, r), Some(&text(p)));
            let (t, c) = s.find_column("w").unwrap();
            assert_eq!(s.effective(t, c, r), Some(&text(w)));
        }
        s.remove_theme(1, true);
        assert_eq!(s.tables.len(), 1);
        let top = &s.tables[0];
        assert_eq!(
            top.columns
                .iter()
                .map(|c| c.id.as_str())
                .collect::<Vec<_>>(),
            ["p", "w"]
        );
        assert_eq!(top.columns[1].cells, [text("k"), text("m"), text("k")]);
    }

    #[test]
    fn deleting_theme_rows_repoints_and_the_last_removes_the_table() {
        let mut s = store(&["r1", "r2"], vec![col("p", &[text("1"), text("2")])]);
        s.make_theme("t1", "Theme Table 1", &[0], &mut ids())
            .unwrap();
        s.delete_theme_row(1, "id101");
        assert_eq!(
            s.tables[0].columns[0].cells,
            [Cell::Row("id100".into()), Cell::Row("id100".into())]
        );
        s.delete_theme_row(1, "id100");
        assert_eq!(s.tables.len(), 1);
        assert!(s.tables[0].columns.is_empty());
    }
}
