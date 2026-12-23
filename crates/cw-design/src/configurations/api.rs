//! The configured-design API (design-structure.md §17): the top table, rows, columns,
//! cells and custom theme tables.
//!
//! Tables, rows and columns are named by stable ids. A column handle names its table too:
//! moving a column to another table returns a new handle with the same id, and the old
//! handle reports the column as deleted (code 4).

use super::apply::ConfigOp;
use super::table::{
    Cell, ConfigStore, FeatureAspect, MAX_ROWS, PropertyKind, TOP_TABLE_ID, Table, TableKind,
    Target, VisTarget, suffixed, valid_name,
};
use crate::components::ROOT;
use crate::design::Design;
use crate::document::random_guid;
use crate::error::{DesignError, DesignResult, ErrorCode, api};
use crate::journal::{Op, ParamEdit};
use crate::state::EntryData;
use crate::types::{Entity, ParamKey, ParameterValueType};

/// A configuration table (the top table, a custom theme table or a built-in theme table).
#[derive(Clone, Debug, PartialEq, Eq, Hash)]
pub struct ConfigTableKey {
    pub(crate) design: u64,
    pub(crate) id: String,
}

/// A row of a configuration table.
#[derive(Clone, Debug, PartialEq, Eq, Hash)]
pub struct ConfigRowKey {
    pub(crate) design: u64,
    pub(crate) table: String,
    pub(crate) id: String,
}

/// A column of a configuration table.
#[derive(Clone, Debug, PartialEq, Eq, Hash)]
pub struct ConfigColumnKey {
    pub(crate) design: u64,
    pub(crate) table: String,
    pub(crate) id: String,
}

/// A cell: a column and a row of the column's table.
#[derive(Clone, Debug, PartialEq, Eq, Hash)]
pub struct ConfigCellKey {
    pub(crate) column: ConfigColumnKey,
    pub(crate) row: String,
}

/// The kind of a column (its typed API class).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum ColumnKind {
    /// `ConfigurationParameterColumn`.
    Parameter,
    /// `ConfigurationSuppressColumn`.
    Suppress,
    /// `ConfigurationVisibilityColumn`.
    Visibility,
    /// `ConfigurationInsertColumn`.
    Insert,
    /// `ConfigurationInsertStandardDesignColumn`.
    InsertStandardDesign,
    /// `ConfigurationPropertyColumn`.
    Property,
    /// `ConfigurationFeatureAspectColumn`.
    FeatureAspect,
    /// `ConfigurationJointSnapColumn`.
    JointSnap,
    /// `ConfigurationThemeColumn`.
    Theme,
    /// `ConfigurationAppearanceColumn`.
    Appearance,
    /// `ConfigurationMaterialColumn`.
    Material,
    /// `ConfigurationPlasticRuleColumn`.
    PlasticRule,
    /// `ConfigurationSheetMetalRuleColumn`.
    SheetMetalRule,
}

impl ColumnKind {
    fn of(target: &Target) -> Self {
        match target {
            Target::Parameter(_) => Self::Parameter,
            Target::Suppress(_) => Self::Suppress,
            Target::Visibility(_) => Self::Visibility,
            Target::Insert(_) => Self::Insert,
            Target::InsertStandard(_) => Self::InsertStandardDesign,
            Target::Property(..) => Self::Property,
            Target::Aspect(_, a) if a.is_snap() => Self::JointSnap,
            Target::Aspect(..) => Self::FeatureAspect,
            Target::Theme(_) => Self::Theme,
            Target::Appearance(_) => Self::Appearance,
            Target::Material(_) => Self::Material,
            Target::PlasticRule(_) => Self::PlasticRule,
            Target::SheetMetalRule(_) => Self::SheetMetalRule,
        }
    }
}

fn invalid(message: &str) -> DesignError {
    DesignError::bad_call(message)
}

/// The dependency selector suppression follows.
const SUPPRESSION_SELECTOR: u32 = 3;

impl Design {
    /// Whether any table has a suppress column for an entry.
    fn suppression_configured(&self, entry: u64) -> bool {
        self.configs()
            .tables
            .iter()
            .flat_map(|t| &t.columns)
            .any(|c| c.target == Target::Suppress(entry))
    }

    /// The group an entry belongs to.
    fn group_of_entry(&self, entry: u64) -> Option<u64> {
        self.state().entries.iter().find_map(|e| match &e.data {
            EntryData::Group { members, .. } if members.contains(&entry) => Some(e.index),
            _ => None,
        })
    }

    /// Whether an entry belongs to a group whose suppression is configured.
    fn in_configured_group(&self, entry: u64) -> Option<u64> {
        self.group_of_entry(entry)
            .filter(|g| self.suppression_configured(*g))
    }

    /// The entries reached from `entry` through suppression dependencies, forward
    /// (consumers) or backward (suppliers), transitively; `entry` itself is left out.
    fn suppression_closure(&self, entry: u64, forward: bool) -> std::collections::BTreeSet<u64> {
        let mask = crate::recompute::supported_dependencies(SUPPRESSION_SELECTOR);
        let mut seen = std::collections::BTreeSet::new();
        let mut stack = vec![entry];
        while let Some(x) = stack.pop() {
            let next = if forward {
                self.state().consumers_with(x, mask)
            } else {
                self.state().suppliers_with(x, mask)
            };
            for n in next {
                if n != entry && seen.insert(n) {
                    stack.push(n);
                }
            }
        }
        seen
    }

    /// The configuration edits that go with removing a group but keeping its contents:
    /// when the group's suppression is configured, each member whose suppression can be
    /// configured gets a suppress column in the same table carrying the group column's
    /// cells, and the group's column goes.
    pub(crate) fn ungroup_configuration_ops(&self, group: u64) -> Vec<Op> {
        let Some((ti, ci)) = self.configs().column_for(&Target::Suppress(group)) else {
            return Vec::new();
        };
        let table = &self.configs().tables[ti];
        let column = &table.columns[ci];
        let Some(EntryData::Group { members, .. }) = self.state().entry(group).map(|e| &e.data)
        else {
            return Vec::new();
        };
        let mut ops = Vec::new();
        for m in members {
            let configurable = matches!(
                self.state().entry(*m).map(|e| &e.data),
                Some(
                    EntryData::Feature { .. }
                        | EntryData::Construction { .. }
                        | EntryData::Ucs
                        | EntryData::Assembly { .. }
                )
            );
            if !configurable || self.configs().column_for(&Target::Suppress(*m)).is_some() {
                continue;
            }
            let id = random_guid();
            ops.push(Op::Config(ConfigOp::AddColumn {
                table: table.id.clone(),
                id: id.clone(),
                target: Target::Suppress(*m),
                snaps: Vec::new(),
                original: None,
            }));
            for (row, cell) in table.rows.iter().zip(&column.cells) {
                ops.push(Op::Config(ConfigOp::SetCell {
                    column: id.clone(),
                    row: row.id.clone(),
                    cell: cell.clone(),
                }));
            }
        }
        ops.push(Op::Config(ConfigOp::DeleteColumn(column.id.clone())));
        ops
    }

    /// Why an entry's suppression cannot be configured, if it cannot.
    ///
    /// A feature is blocked when its own group's suppression is configured, or when a
    /// feature that depends on it sits in a group whose suppression is configured. A
    /// group is blocked when a feature depending on one of its members sits in another
    /// configured group, or when a feature one of its members depends on (outside the
    /// group) has configured suppression of its own or through its group.
    fn suppression_blocked(&self, entry: u64) -> Option<&'static str> {
        let members = match self.state().entry(entry).map(|e| &e.data) {
            Some(EntryData::Group { members, .. }) => members.clone(),
            _ => {
                if self.in_configured_group(entry).is_some() {
                    return Some(
                        "the feature's suppression follows its group, whose suppression is configured",
                    );
                }
                if self
                    .suppression_closure(entry, true)
                    .into_iter()
                    .any(|s| self.in_configured_group(s).is_some())
                {
                    return Some("a group that depends on this feature has configured suppression");
                }
                return None;
            }
        };
        for m in &members {
            for s in self.suppression_closure(*m, true) {
                if self.in_configured_group(s).is_some_and(|g| g != entry) {
                    return Some(
                        "another group that depends on this group has configured suppression",
                    );
                }
            }
        }
        for m in &members {
            for p in self.suppression_closure(*m, false) {
                let group = self.group_of_entry(p);
                if self.suppression_configured(p) {
                    if group == Some(entry) {
                        continue;
                    }
                    return Some("a feature this group depends on has configured suppression");
                }
                if group.is_some_and(|g| g != entry && self.suppression_configured(g)) {
                    return Some("a group this group depends on has configured suppression");
                }
            }
        }
        None
    }

    // ------------------------------------------------------------------ resolution

    pub(crate) fn configs(&self) -> &ConfigStore {
        &self.state().configs
    }

    fn table_key(&self, id: &str) -> ConfigTableKey {
        ConfigTableKey {
            design: self.state().uid,
            id: id.to_owned(),
        }
    }

    fn row_key(&self, table: &str, id: &str) -> ConfigRowKey {
        ConfigRowKey {
            design: self.state().uid,
            table: table.to_owned(),
            id: id.to_owned(),
        }
    }

    fn column_key(&self, table: &str, id: &str) -> ConfigColumnKey {
        ConfigColumnKey {
            design: self.state().uid,
            table: table.to_owned(),
            id: id.to_owned(),
        }
    }

    /// A table; a built-in theme table not created yet reads as an empty table.
    pub(crate) fn config_table(
        &self,
        k: &ConfigTableKey,
    ) -> DesignResult<std::borrow::Cow<'_, Table>> {
        if k.design != self.state().uid {
            return Err(invalid("the table belongs to another design"));
        }
        if let Some(t) = self.configs().table(&k.id) {
            return Ok(std::borrow::Cow::Borrowed(t));
        }
        if self.configs().top().is_some() {
            for kind in [
                TableKind::Appearance,
                TableKind::Material,
                TableKind::PlasticRule,
                TableKind::SheetMetalRule,
            ] {
                if let Some((id, name)) = kind.builtin()
                    && id == k.id
                {
                    return Ok(std::borrow::Cow::Owned(Table::new(id, name, kind)));
                }
            }
        }
        Err(DesignError::deleted("the configuration table was deleted"))
    }

    fn config_row<'a>(&'a self, k: &ConfigRowKey) -> DesignResult<(&'a Table, usize)> {
        if k.design != self.state().uid {
            return Err(invalid("the row belongs to another design"));
        }
        let t = self
            .configs()
            .table(&k.table)
            .ok_or_else(|| DesignError::deleted("the row was deleted"))?;
        let p = t
            .row_pos(&k.id)
            .ok_or_else(|| DesignError::deleted("the row was deleted"))?;
        Ok((t, p))
    }

    pub(crate) fn config_column<'a>(
        &'a self,
        k: &ConfigColumnKey,
    ) -> DesignResult<(&'a Table, usize)> {
        if k.design != self.state().uid {
            return Err(invalid("the column belongs to another design"));
        }
        let t = self
            .configs()
            .table(&k.table)
            .ok_or_else(|| DesignError::deleted("the column was deleted"))?;
        let c = t
            .column_pos(&k.id)
            .ok_or_else(|| DesignError::deleted("the column was deleted"))?;
        Ok((t, c))
    }

    fn top_or_fail(&self) -> DesignResult<&Table> {
        self.configs()
            .top()
            .ok_or_else(|| invalid("the design has no configuration table"))
    }

    fn commit_config(&mut self, label: &str, undoable: bool, op: ConfigOp) -> DesignResult<()> {
        let mut ops = self.prepare_references(Some(&op))?;
        ops.push(Op::Config(op));
        self.commit(label, undoable, ops)
    }

    /// Commits configuration steps (undoable), after recording the referenced designs
    /// the insert columns name.
    pub(crate) fn commit_config_ops(&mut self, label: &str, ops: Vec<Op>) -> DesignResult<()> {
        let mut all = self.prepare_references(None)?;
        all.extend(ops);
        self.commit(label, true, all)
    }

    // ------------------------------------------------------------------ the design

    /// `Design.createConfiguredDesign()`: creates the top table (one row,
    /// `Configuration 1`, active, with a generated part number in the root component's
    /// part-number column) or returns the existing one. Creating the table cannot be undone.
    ///
    /// # Errors
    /// Code 2 when the creation fails.
    pub fn create_configured_design(&mut self) -> DesignResult<ConfigTableKey> {
        api(|| {
            if self.configs().top().is_none() {
                let part_number = super::part_number::generate();
                self.commit_config(
                    "configure design",
                    false,
                    ConfigOp::Create {
                        row: random_guid(),
                        column: random_guid(),
                        part_number,
                    },
                )?;
            }
            Ok(self.table_key(TOP_TABLE_ID))
        })
    }

    /// `Design.isConfiguredDesign`.
    #[must_use]
    pub fn is_configured_design(&self) -> bool {
        self.state().is_configured(self.config_loaded)
    }

    /// `Design.configurationTopTable` (`None` for a design without one).
    #[must_use]
    pub fn configuration_top_table(&self) -> Option<ConfigTableKey> {
        self.configs().top().map(|_| self.table_key(TOP_TABLE_ID))
    }

    /// `Design.isConfiguration`: a design built here is never a generated configuration.
    #[must_use]
    pub const fn is_configuration(&self) -> bool {
        false
    }

    /// `Design.configurationRowId`: empty unless the design is a generated
    /// configuration.
    #[must_use]
    pub fn configuration_row_id(&self) -> String {
        String::new()
    }

    // ------------------------------------------------------------------ tables

    /// `ConfigurationTable.id`.
    ///
    /// # Errors
    /// Code 4 for a deleted table.
    pub fn config_table_id(&self, k: &ConfigTableKey) -> DesignResult<String> {
        api(|| Ok(self.config_table(k)?.id.clone()))
    }

    /// The name of a table (`ConfigurationTopTable.name`, theme tables' `name`).
    ///
    /// # Errors
    /// Code 4 for a deleted table.
    pub fn config_table_name(&self, k: &ConfigTableKey) -> DesignResult<String> {
        api(|| Ok(self.config_table(k)?.name.clone()))
    }

    /// The kind of a table.
    ///
    /// # Errors
    /// Code 4 for a deleted table.
    pub fn config_table_kind(&self, k: &ConfigTableKey) -> DesignResult<TableKind> {
        api(|| Ok(self.config_table(k)?.kind))
    }

    /// `ConfigurationTable.rows` (the test row excluded).
    ///
    /// # Errors
    /// Code 4 for a deleted table.
    pub fn config_rows(&self, k: &ConfigTableKey) -> DesignResult<Vec<ConfigRowKey>> {
        api(|| {
            let t = self.config_table(k)?;
            Ok(t.visible().map(|r| self.row_key(&t.id, &r.id)).collect())
        })
    }

    /// `ConfigurationRows.item(index)`.
    ///
    /// # Errors
    /// Code 3 out of range; code 4 for a deleted table.
    pub fn config_row_item(&self, k: &ConfigTableKey, index: usize) -> DesignResult<ConfigRowKey> {
        api(|| {
            let t = self.config_table(k)?;
            t.visible_at(index)
                .map(|r| self.row_key(&t.id, &r.id))
                .ok_or_else(|| invalid("the index is out of range"))
        })
    }

    /// `ConfigurationColumns.item(index)`.
    ///
    /// # Errors
    /// Code 3 out of range; code 4 for a deleted table.
    pub fn config_column_item(
        &self,
        k: &ConfigTableKey,
        index: usize,
    ) -> DesignResult<ConfigColumnKey> {
        api(|| {
            let t = self.config_table(k)?;
            t.columns
                .get(index)
                .map(|c| self.column_key(&t.id, &c.id))
                .ok_or_else(|| invalid("the index is out of range"))
        })
    }

    /// `ConfigurationRows.itemById`.
    ///
    /// # Errors
    /// Code 3 for an empty id; code 4 for a deleted table.
    pub fn config_row_by_id(
        &self,
        k: &ConfigTableKey,
        id: &str,
    ) -> DesignResult<Option<ConfigRowKey>> {
        api(|| {
            if id.is_empty() {
                return Err(invalid("the id is empty"));
            }
            let t = self.config_table(k)?;
            Ok(t.visible()
                .find(|r| r.id == id)
                .map(|r| self.row_key(&t.id, &r.id)))
        })
    }

    /// `ConfigurationRows.itemByName`.
    ///
    /// # Errors
    /// Code 3 for an empty name; code 4 for a deleted table.
    pub fn config_row_by_name(
        &self,
        k: &ConfigTableKey,
        name: &str,
    ) -> DesignResult<Option<ConfigRowKey>> {
        api(|| {
            if name.is_empty() {
                return Err(invalid("the name is empty"));
            }
            let t = self.config_table(k)?;
            Ok(t.visible()
                .find(|r| r.name == name)
                .map(|r| self.row_key(&t.id, &r.id)))
        })
    }

    /// `ConfigurationTopTable.activeRow`.
    ///
    /// # Errors
    /// Code 3 without a top table.
    pub fn config_active_row(&self) -> DesignResult<ConfigRowKey> {
        api(|| {
            self.top_or_fail()?;
            Ok(self.row_key(TOP_TABLE_ID, &self.configs().active))
        })
    }

    /// `ConfigurationTopTable.testRow`: the hidden test row (a local design has none).
    ///
    /// # Errors
    /// Code 3 without a top table.
    pub fn config_test_row(&self) -> DesignResult<Option<ConfigRowKey>> {
        api(|| {
            let top = self.top_or_fail()?;
            Ok(top
                .rows
                .iter()
                .find(|r| r.test)
                .map(|r| self.row_key(TOP_TABLE_ID, &r.id)))
        })
    }

    /// `ConfigurationTable.hasCustomColumns`: only the top table can have custom columns.
    ///
    /// # Errors
    /// Code 4 for a deleted table.
    pub fn config_table_has_custom_columns(&self, k: &ConfigTableKey) -> DesignResult<bool> {
        api(|| Ok(self.config_table(k)?.kind == TableKind::Top))
    }

    /// `ConfigurationTopTable.customThemeTables`.
    ///
    /// # Errors
    /// Code 3 without a top table.
    pub fn config_custom_theme_tables(&self) -> DesignResult<Vec<ConfigTableKey>> {
        api(|| {
            self.top_or_fail()?;
            Ok(self
                .configs()
                .tables
                .iter()
                .filter(|t| t.kind == TableKind::CustomTheme)
                .map(|t| self.table_key(&t.id))
                .collect())
        })
    }

    /// A built-in theme table of the top table (`appearanceTable`, `materialTable`,
    /// `plasticRuleTable`, `sheetMetalRuleTable`); an empty one has no columns.
    ///
    /// # Errors
    /// Code 3 without a top table or for a kind that is not built in.
    pub fn config_builtin_table(&self, kind: TableKind) -> DesignResult<ConfigTableKey> {
        api(|| {
            self.top_or_fail()?;
            let (id, _) = kind
                .builtin()
                .ok_or_else(|| invalid("not a built-in theme table"))?;
            Ok(self.table_key(id))
        })
    }

    /// `ConfigurationTable.columns` (`ConfigurationColumns`, the Name column excluded).
    ///
    /// # Errors
    /// Code 4 for a deleted table.
    pub fn config_columns(&self, k: &ConfigTableKey) -> DesignResult<Vec<ConfigColumnKey>> {
        api(|| {
            let t = self.config_table(k)?;
            Ok(t.columns
                .iter()
                .map(|c| self.column_key(&t.id, &c.id))
                .collect())
        })
    }

    /// `ConfigurationColumns.itemById`.
    ///
    /// # Errors
    /// Code 3 for an empty id; code 4 for a deleted table.
    pub fn config_column_by_id(
        &self,
        k: &ConfigTableKey,
        id: &str,
    ) -> DesignResult<Option<ConfigColumnKey>> {
        api(|| {
            if id.is_empty() {
                return Err(invalid("the id is empty"));
            }
            let t = self.config_table(k)?;
            Ok(t.column_pos(id).map(|_| self.column_key(&t.id, id)))
        })
    }

    /// `ConfigurationTable.getCell(columnIndex, rowIndex)` (0-based, Name column and
    /// header row excluded).
    ///
    /// # Errors
    /// Code 3 out of range; code 4 for a deleted table.
    pub fn config_table_cell(
        &self,
        k: &ConfigTableKey,
        column: usize,
        row: usize,
    ) -> DesignResult<ConfigCellKey> {
        api(|| {
            let t = self.config_table(k)?;
            let (Some(c), Some(r)) = (t.columns.get(column), t.visible_at(row)) else {
                return Err(invalid("the index is out of range"));
            };
            Ok(ConfigCellKey {
                column: self.column_key(&t.id, &c.id),
                row: r.id.clone(),
            })
        })
    }

    // ------------------------------------------------------------------ rows

    fn generated_part_number(&self) -> Option<String> {
        self.configs().top().and_then(|t| {
            t.columns
                .iter()
                .any(|c| c.target == Target::Property(ROOT, PropertyKind::PartNumber))
                .then(super::part_number::generate)
        })
    }

    /// `ConfigurationRows.add(name)`: appends a row with the active row's values. An
    /// empty name takes the next default name (`Configuration n` / `Theme n`); a name a
    /// row already has returns that row and creates nothing. A new top-table row gets a
    /// fresh part number and becomes the active row.
    ///
    /// # Errors
    /// Code 3 at the row limit; code 4 for a deleted table.
    pub fn add_config_row(&mut self, k: &ConfigTableKey, name: &str) -> DesignResult<ConfigRowKey> {
        api(|| {
            let t = self.config_table(k)?.into_owned();
            if !name.is_empty()
                && let Some(r) = t.visible().find(|r| r.name == name)
            {
                return Ok(self.row_key(&t.id, &r.id));
            }
            if t.count() >= MAX_ROWS {
                return Err(invalid("the table holds the most rows it can"));
            }
            if self.configs().table(&t.id).is_none() {
                return Err(invalid("the theme table has no columns"));
            }
            let name = if name.is_empty() {
                t.default_row_name()
            } else {
                name.to_owned()
            };
            let id = random_guid();
            let part_number = if t.kind == TableKind::Top {
                self.generated_part_number()
            } else {
                None
            };
            self.commit_config(
                "add configuration",
                true,
                ConfigOp::AddRow {
                    table: t.id.clone(),
                    id: id.clone(),
                    name,
                    part_number,
                },
            )?;
            Ok(self.row_key(&t.id, &id))
        })
    }

    /// `ConfigurationRow.name`.
    ///
    /// # Errors
    /// Code 4 for a deleted row.
    pub fn config_row_name(&self, k: &ConfigRowKey) -> DesignResult<String> {
        api(|| {
            let (t, p) = self.config_row(k)?;
            Ok(t.rows[p].name.clone())
        })
    }

    /// `ConfigurationRow.id`.
    ///
    /// # Errors
    /// Code 4 for a deleted row.
    pub fn config_row_id(&self, k: &ConfigRowKey) -> DesignResult<String> {
        api(|| {
            let (t, p) = self.config_row(k)?;
            Ok(t.rows[p].id.clone())
        })
    }

    /// `ConfigurationRow.index` (the test row: its position after the visible rows).
    ///
    /// # Errors
    /// Code 4 for a deleted row.
    pub fn config_row_index(&self, k: &ConfigRowKey) -> DesignResult<usize> {
        api(|| {
            let (t, p) = self.config_row(k)?;
            Ok(t.visible_index(&k.id).unwrap_or(p))
        })
    }

    /// `ConfigurationRow.isTestRow`.
    ///
    /// # Errors
    /// Code 4 for a deleted row.
    pub fn config_row_is_test(&self, k: &ConfigRowKey) -> DesignResult<bool> {
        api(|| {
            let (t, p) = self.config_row(k)?;
            Ok(t.rows[p].test)
        })
    }

    /// `ConfigurationRow.parentRow`: the row a custom configuration row was made from.
    /// Custom configurations are off, so no row has one.
    ///
    /// # Errors
    /// Code 4 for a deleted row.
    pub fn config_row_parent(&self, k: &ConfigRowKey) -> DesignResult<Option<ConfigRowKey>> {
        api(|| {
            self.config_row(k)?;
            Ok(None)
        })
    }

    /// `ConfigurationRow.childRows`: the custom configuration rows made from a row.
    /// Custom configurations are off, so the list is empty.
    ///
    /// # Errors
    /// Code 4 for a deleted row.
    pub fn config_row_children(&self, k: &ConfigRowKey) -> DesignResult<Vec<ConfigRowKey>> {
        api(|| {
            self.config_row(k)?;
            Ok(Vec::new())
        })
    }

    /// `ConfigurationRow.parentTable`.
    ///
    /// # Errors
    /// Code 4 for a deleted row.
    pub fn config_row_table(&self, k: &ConfigRowKey) -> DesignResult<ConfigTableKey> {
        api(|| {
            let (t, _) = self.config_row(k)?;
            Ok(self.table_key(&t.id))
        })
    }

    /// `ConfigurationRow.name` setter: a name another row uses gets the first free
    /// ` (n)` suffix; renaming cannot be undone.
    ///
    /// # Errors
    /// Code 3 for an empty or white-space name, a name with one of
    /// `" : > < | ? * / [ \ ]`, or the test row; code 4 for a deleted row.
    pub fn set_config_row_name(&mut self, k: &ConfigRowKey, name: &str) -> DesignResult<bool> {
        api(|| {
            let (t, p) = self.config_row(k)?;
            if t.rows[p].test {
                return Err(invalid("the test row cannot be renamed"));
            }
            if !valid_name(name) {
                return Err(invalid("the row name is not valid"));
            }
            if t.rows[p].name == name {
                return Ok(true);
            }
            let unique = suffixed(name, |n| t.has_name(n, Some(&k.id)));
            self.commit_config(
                "rename configuration",
                false,
                ConfigOp::RenameRow {
                    table: k.table.clone(),
                    row: k.id.clone(),
                    name: unique,
                },
            )?;
            Ok(true)
        })
    }

    /// `ConfigurationRow.deleteMe()`. Deleting the active row activates the next row
    /// below (or the nearest above); deleting a theme row re-points the top table's cells
    /// to its neighbour, and deleting a theme table's last row removes the theme table.
    ///
    /// # Errors
    /// Code 3 for the test row or the top table's first row; code 4 for a deleted row.
    pub fn delete_config_row(&mut self, k: &ConfigRowKey) -> DesignResult<bool> {
        api(|| {
            let (t, p) = self.config_row(k)?;
            if t.rows[p].test {
                return Err(invalid("the test row cannot be deleted"));
            }
            if t.kind == TableKind::Top && t.visible_index(&k.id) == Some(0) {
                return Err(invalid("the first configuration cannot be deleted"));
            }
            self.commit_config(
                "delete configuration",
                true,
                ConfigOp::DeleteRow {
                    table: k.table.clone(),
                    row: k.id.clone(),
                },
            )?;
            Ok(true)
        })
    }

    /// `ConfigurationRow.activate()`: makes a top-table row the active configuration and
    /// recomputes the design with its values (one undo step); an active row returns true
    /// at once.
    ///
    /// # Errors
    /// Code 3 for a theme-table row or the test row; code 4 for a deleted row.
    pub fn activate_config_row(&mut self, k: &ConfigRowKey) -> DesignResult<bool> {
        api(|| {
            let (t, p) = self.config_row(k)?;
            if t.kind != TableKind::Top || t.rows[p].test {
                return Err(invalid(
                    "only a configuration of the top table can be activated",
                ));
            }
            if self.configs().active == k.id {
                return Ok(true);
            }
            self.commit_config(
                "activate configuration",
                true,
                ConfigOp::Activate(k.id.clone()),
            )
            .map_err(|e| DesignError::internal(e.message()))?;
            Ok(true)
        })
    }

    /// `ConfigurationRow.copy(name)`: inserts a copy directly after the row; an empty
    /// name takes the source's name, and a name in use gets the first free ` (n)` suffix.
    /// The copy is not activated.
    ///
    /// # Errors
    /// Code 3 for the test row or at the row limit; code 4 for a deleted row.
    pub fn copy_config_row(&mut self, k: &ConfigRowKey, name: &str) -> DesignResult<ConfigRowKey> {
        api(|| {
            let (t, p) = self.config_row(k)?;
            if t.rows[p].test {
                return Err(invalid("the test row cannot be copied"));
            }
            if t.count() >= MAX_ROWS {
                return Err(invalid("the table holds the most rows it can"));
            }
            let name = t.copy_name(&t.rows[p].name, name);
            let id = random_guid();
            self.commit_config(
                "copy configuration",
                true,
                ConfigOp::CopyRow {
                    table: k.table.clone(),
                    source: k.id.clone(),
                    id: id.clone(),
                    name,
                },
            )?;
            Ok(self.row_key(&k.table, &id))
        })
    }

    /// `ConfigurationRow.getCellByColumnIndex`.
    ///
    /// # Errors
    /// Code 3 out of range; code 4 for a deleted row.
    pub fn config_row_cell(&self, k: &ConfigRowKey, column: usize) -> DesignResult<ConfigCellKey> {
        api(|| {
            let (t, _) = self.config_row(k)?;
            t.columns
                .get(column)
                .map(|c| ConfigCellKey {
                    column: self.column_key(&t.id, &c.id),
                    row: k.id.clone(),
                })
                .ok_or_else(|| invalid("the index is out of range"))
        })
    }

    /// `ConfigurationRow.getCellByColumnId` (`None` for an unknown id).
    ///
    /// # Errors
    /// Code 3 for an empty id; code 4 for a deleted row.
    pub fn config_row_cell_by_id(
        &self,
        k: &ConfigRowKey,
        column: &str,
    ) -> DesignResult<Option<ConfigCellKey>> {
        api(|| {
            if column.is_empty() {
                return Err(invalid("the id is empty"));
            }
            let (t, _) = self.config_row(k)?;
            Ok(t.column_pos(column).map(|_| ConfigCellKey {
                column: self.column_key(&t.id, column),
                row: k.id.clone(),
            }))
        })
    }

    // ------------------------------------------------------------------ columns

    /// Adds a column for a target to a table of any kind, or returns the column that
    /// already controls the target (in any table). Only property columns are limited to
    /// the top table, by their own adder.
    fn add_config_column(
        &mut self,
        k: &ConfigTableKey,
        target: Target,
    ) -> DesignResult<ConfigColumnKey> {
        self.add_config_column_with(k, target, None)
    }

    /// As [`Design::add_config_column`], recording the original design file of an
    /// insert-standard-design column.
    pub(crate) fn add_config_column_with(
        &mut self,
        k: &ConfigTableKey,
        target: Target,
        original: Option<String>,
    ) -> DesignResult<ConfigColumnKey> {
        self.config_table(k)?;
        if let Some((ti, ci)) = self.configs().column_for(&target) {
            let table = &self.configs().tables[ti];
            return Ok(self.column_key(&table.id, &table.columns[ci].id));
        }
        let id = random_guid();
        let snaps = match &target {
            Target::Aspect(j, a) if a.is_snap() => self.default_snaps(*j, *a)?,
            _ => Vec::new(),
        };
        self.commit_config(
            "configure",
            true,
            ConfigOp::AddColumn {
                table: k.id.clone(),
                id: id.clone(),
                target,
                snaps,
                original,
            },
        )?;
        Ok(self.column_key(&k.id, &id))
    }

    /// `ConfigurationColumns.addParameterColumn(parameter)`: user and model parameters,
    /// numeric or text.
    ///
    /// # Errors
    /// Code 3 for a stale parameter or a table that cannot hold it; code 4 for a deleted
    /// table.
    pub fn add_config_parameter_column(
        &mut self,
        k: &ConfigTableKey,
        parameter: ParamKey,
    ) -> DesignResult<ConfigColumnKey> {
        api(|| {
            if parameter.design != self.state().uid
                || self.state().params.record(parameter.index).is_none()
            {
                return Err(invalid("the parameter is not valid"));
            }
            self.add_config_column(k, Target::Parameter(parameter.index))
        })
    }

    /// `ConfigurationColumns.addSuppressColumn(feature)`: a timeline feature or group
    /// (features, construction geometry, coordinate systems, assembly objects, groups).
    ///
    /// # Errors
    /// Code 3 for any other entity (a sketch, an occurrence creation, a snapshot) or a
    /// feature inside a group whose suppression is configured; code 4 for a deleted
    /// table.
    pub fn add_config_suppress_column(
        &mut self,
        k: &ConfigTableKey,
        feature: Entity,
    ) -> DesignResult<ConfigColumnKey> {
        api(|| {
            let (Entity::Feature(e) | Entity::TimelineObject(e)) = feature else {
                return Err(invalid("the entity is not a timeline feature"));
            };
            let i = self.entry_index(e)?;
            let data = &self
                .state()
                .entry(i)
                .ok_or_else(|| invalid("the feature no longer exists"))?
                .data;
            if !matches!(
                data,
                EntryData::Feature { .. }
                    | EntryData::Construction { .. }
                    | EntryData::Ucs
                    | EntryData::Assembly { .. }
                    | EntryData::Group { .. }
            ) {
                return Err(invalid("the entity is not a timeline feature"));
            }
            if let Some(why) = self.suppression_blocked(i) {
                return Err(invalid(why));
            }
            self.add_config_column(k, Target::Suppress(i))
        })
    }

    /// `ConfigurationColumns.addVisibilityColumn(entity)`: occurrences, bodies, sketches,
    /// construction planes and axes.
    ///
    /// # Errors
    /// Code 3 for any other entity (construction points, joints, ...); code 4 for a
    /// deleted table.
    pub fn add_config_visibility_column(
        &mut self,
        k: &ConfigTableKey,
        entity: Entity,
    ) -> DesignResult<ConfigColumnKey> {
        api(|| {
            let target = match entity {
                Entity::Occurrence(o) => {
                    let i = self.occurrence_index(o)?;
                    VisTarget::Occurrence(vec![i])
                }
                Entity::Body(b) => {
                    if b.design != self.state().uid
                        || self
                            .state()
                            .bulb(crate::journal::BulbTarget::Body(b.source, b.ordinal))
                            .is_none()
                    {
                        return Err(invalid("the body no longer exists"));
                    }
                    VisTarget::Body(b.source, b.ordinal)
                }
                Entity::Feature(e) | Entity::TimelineObject(e) => {
                    let i = self.entry_index(e)?;
                    match self.state().entry(i).map(|x| &x.data) {
                        Some(EntryData::Sketch { .. }) => VisTarget::Sketch(i),
                        Some(EntryData::Construction { kind })
                            if *kind != crate::construction::ConstructionKind::Point =>
                        {
                            VisTarget::Construction(i)
                        }
                        _ => return Err(invalid("the entity has no configurable visibility")),
                    }
                }
                Entity::Parameter(_) | Entity::BrowserGroup(_) => {
                    return Err(invalid("the entity has no configurable visibility"));
                }
            };
            self.add_config_column(k, Target::Visibility(target))
        })
    }

    /// `ConfigurationColumns.addVisibilityColumn` for an occurrence seen through a path.
    ///
    /// # Errors
    /// As [`Design::path_indices`]; code 4 for a deleted table.
    pub fn add_config_path_visibility_column(
        &mut self,
        k: &ConfigTableKey,
        occurrence: &crate::types::OccurrencePath,
    ) -> DesignResult<ConfigColumnKey> {
        api(|| {
            let path = self.path_indices(occurrence)?;
            self.add_config_column(k, Target::Visibility(VisTarget::Occurrence(path)))
        })
    }

    /// `ConfigurationColumns.addPropertyColumn(property)`: the part number of a
    /// component other than the root (whose column exists from the start); top table
    /// only.
    ///
    /// # Errors
    /// Code 3 for the root component, a property other than the part number, a theme
    /// table or a stale component.
    pub fn add_config_property_column(
        &mut self,
        k: &ConfigTableKey,
        component: crate::types::ComponentKey,
        property: PropertyKind,
    ) -> DesignResult<ConfigColumnKey> {
        api(|| {
            if self.config_table(k)?.kind != TableKind::Top {
                return Err(invalid("property columns belong in the top table"));
            }
            let c = self.component_index(component)?;
            if c == ROOT {
                return Err(invalid(
                    "the root component's property columns already exist",
                ));
            }
            if property != PropertyKind::PartNumber {
                return Err(invalid("the property cannot be configured"));
            }
            self.add_config_column(k, Target::Property(c, property))
        })
    }

    /// `ConfigurationColumns.addFeatureAspectColumn(feature, aspectType)` for a joint or
    /// an as-built joint: `JointFlip`, and for a joint `JointSnapOne` / `JointSnapTwo`.
    ///
    /// # Errors
    /// Code 3 for another kind of assembly object or an aspect the joint does not have;
    /// code 4 for a deleted table.
    pub fn add_config_joint_aspect_column(
        &mut self,
        k: &ConfigTableKey,
        joint: &crate::assemblies::api::AssemblyKey,
        aspect: FeatureAspect,
    ) -> DesignResult<ConfigColumnKey> {
        api(|| {
            use crate::assemblies::store::AssemblyKind;
            let i =
                self.assembly_index(joint, &[AssemblyKind::Joint, AssemblyKind::AsBuiltJoint])?;
            let as_built = self
                .state()
                .assemblies
                .joints
                .get(&i)
                .is_none_or(|j| j.as_built);
            if !aspect.is_joint() || (as_built && aspect != FeatureAspect::JointFlip) {
                return Err(invalid("the joint does not have that aspect"));
            }
            self.add_config_column(k, Target::Aspect(i, aspect))
        })
    }

    /// `ConfigurationColumns.addFeatureAspectColumn(feature, aspectType)` for a timeline
    /// feature: thread aspects need a thread feature or tapped hole and clearance aspects
    /// a clearance hole, with their thread or hole data. Features held by this design
    /// layer carry no thread or hole data, so every feature is refused; joints go through
    /// [`Design::add_config_joint_aspect_column`].
    ///
    /// # Errors
    /// Code 3 for a stale entry, a feature without aspect support, or a joint aspect.
    pub fn add_config_aspect_column(
        &mut self,
        k: &ConfigTableKey,
        feature: crate::types::EntryKey,
        aspect: FeatureAspect,
    ) -> DesignResult<ConfigColumnKey> {
        api(|| {
            self.config_table(k)?;
            let i = self.entry_index(feature)?;
            if aspect.is_joint() || self.state().assemblies.joints.contains_key(&i) {
                return Err(invalid("joint aspects are added through the joint"));
            }
            Err(invalid(
                "the feature has no thread or hole data to configure",
            ))
        })
    }

    /// `ConfigurationColumns.addThreadTypeColumns(threadFeature, threadColumns)`.
    ///
    /// # Errors
    /// Code 3 for a selector outside 0–6, a stale entry, or a feature without thread
    /// data (every feature this design layer holds).
    pub fn add_config_thread_columns(
        &mut self,
        k: &ConfigTableKey,
        feature: crate::types::EntryKey,
        selector: i32,
    ) -> DesignResult<Vec<ConfigColumnKey>> {
        api(|| {
            self.config_table(k)?;
            self.entry_index(feature)?;
            if !(0..=6).contains(&selector) {
                return Err(invalid("the thread column selection is not valid"));
            }
            Err(invalid("the feature has no thread data to configure"))
        })
    }

    /// `ConfigurationColumns.addClearanceTypeColumns(holeFeature, holeClearanceColumns)`.
    ///
    /// # Errors
    /// Code 3 for a selector outside 0–2, a stale entry, or a feature without
    /// clearance-hole data (every feature this design layer holds).
    pub fn add_config_clearance_columns(
        &mut self,
        k: &ConfigTableKey,
        feature: crate::types::EntryKey,
        selector: i32,
    ) -> DesignResult<Vec<ConfigColumnKey>> {
        api(|| {
            self.config_table(k)?;
            self.entry_index(feature)?;
            if !(0..=2).contains(&selector) {
                return Err(invalid("the clearance column selection is not valid"));
            }
            Err(invalid(
                "the feature has no clearance-hole data to configure",
            ))
        })
    }

    /// The snaps a new snap column starts with: one snap holding the joint's current
    /// geometry on that side.
    fn default_snaps(
        &self,
        joint: u64,
        aspect: FeatureAspect,
    ) -> DesignResult<Vec<super::table::Snap>> {
        let j = self
            .state()
            .assemblies
            .joints
            .get(&joint)
            .ok_or_else(|| invalid("the joint no longer exists"))?;
        let side = if aspect == FeatureAspect::JointSnapOne {
            j.one.clone()
        } else {
            j.two.clone()
        };
        let side = side.ok_or_else(|| invalid("the joint side has no geometry"))?;
        Ok(vec![super::table::Snap {
            id: random_guid(),
            name: String::new(),
            side,
        }])
    }

    /// `ConfigurationColumn.id`.
    ///
    /// # Errors
    /// Code 4 for a deleted or moved column.
    pub fn config_column_id(&self, k: &ConfigColumnKey) -> DesignResult<String> {
        api(|| {
            let (t, c) = self.config_column(k)?;
            Ok(t.columns[c].id.clone())
        })
    }

    /// `ConfigurationColumn.index` (0-based, Name column excluded).
    ///
    /// # Errors
    /// Code 4 for a deleted or moved column.
    pub fn config_column_index(&self, k: &ConfigColumnKey) -> DesignResult<usize> {
        api(|| Ok(self.config_column(k)?.1))
    }

    /// `ConfigurationColumn.rowCount`.
    ///
    /// # Errors
    /// Code 4 for a deleted or moved column.
    pub fn config_column_row_count(&self, k: &ConfigColumnKey) -> DesignResult<usize> {
        api(|| Ok(self.config_column(k)?.0.count()))
    }

    /// `ConfigurationColumn.isCustomized`: whether a custom configuration may set the
    /// column's value.
    ///
    /// # Errors
    /// Code 4 for a deleted or moved column.
    pub fn config_column_is_customized(&self, k: &ConfigColumnKey) -> DesignResult<bool> {
        api(|| {
            let (t, c) = self.config_column(k)?;
            Ok(self.configs().customized.contains(&t.columns[c].id))
        })
    }

    /// Sets `ConfigurationColumn.isCustomized`. Theme columns can be customized; parameter
    /// columns only with custom parameters, which are off. Setting the current value
    /// changes nothing; a column outside the top table is left as it is (the change
    /// applies to top-table columns only).
    ///
    /// # Errors
    /// Code 3 for another kind of column; code 4 for a deleted or moved column.
    pub fn set_config_column_is_customized(
        &mut self,
        k: &ConfigColumnKey,
        customized: bool,
    ) -> DesignResult<bool> {
        api(|| {
            let (t, c) = self.config_column(k)?;
            let col = &t.columns[c];
            if !matches!(col.target, Target::Theme(_)) {
                return Err(invalid("only theme columns can be customized"));
            }
            let id = col.id.clone();
            if self.configs().customized.contains(&id) == customized || t.kind != TableKind::Top {
                return Ok(true);
            }
            self.commit_config(
                "customize column",
                true,
                ConfigOp::SetCustomized(id, customized),
            )?;
            Ok(true)
        })
    }

    /// `ConfigurationColumn.getCell`: the column's cell in the row at an index (as
    /// `ConfigurationRows.item`).
    ///
    /// # Errors
    /// Code 3 for an index at or past the row count; code 4 for a deleted or moved
    /// column.
    pub fn config_column_cell(
        &self,
        k: &ConfigColumnKey,
        row: usize,
    ) -> DesignResult<ConfigCellKey> {
        api(|| {
            let (t, c) = self.config_column(k)?;
            let r = t
                .visible_at(row)
                .ok_or_else(|| invalid("the index is out of range"))?;
            Ok(ConfigCellKey {
                column: self.column_key(&t.id, &t.columns[c].id),
                row: r.id.clone(),
            })
        })
    }

    /// `ConfigurationColumn.getCellByRowName` (`None` when no row has the name).
    ///
    /// # Errors
    /// Code 3 for an empty name; code 4 for a deleted or moved column.
    pub fn config_column_cell_by_row_name(
        &self,
        k: &ConfigColumnKey,
        name: &str,
    ) -> DesignResult<Option<ConfigCellKey>> {
        self.config_column_cell_where(k, name, "the name is empty", |r| r.name == name)
    }

    /// `ConfigurationColumn.getCellByRowId` (`None` when no row has the id).
    ///
    /// # Errors
    /// Code 3 for an empty id; code 4 for a deleted or moved column.
    pub fn config_column_cell_by_row_id(
        &self,
        k: &ConfigColumnKey,
        id: &str,
    ) -> DesignResult<Option<ConfigCellKey>> {
        self.config_column_cell_where(k, id, "the id is empty", |r| r.id == id)
    }

    fn config_column_cell_where(
        &self,
        k: &ConfigColumnKey,
        arg: &str,
        empty: &str,
        matches: impl Fn(&super::table::Row) -> bool,
    ) -> DesignResult<Option<ConfigCellKey>> {
        api(|| {
            if arg.is_empty() {
                return Err(invalid(empty));
            }
            let (t, c) = self.config_column(k)?;
            Ok(t.visible().find(|r| matches(r)).map(|r| ConfigCellKey {
                column: self.column_key(&t.id, &t.columns[c].id),
                row: r.id.clone(),
            }))
        })
    }

    /// The kind of a column.
    ///
    /// # Errors
    /// Code 4 for a deleted or moved column.
    pub fn config_column_kind(&self, k: &ConfigColumnKey) -> DesignResult<ColumnKind> {
        api(|| {
            let (t, c) = self.config_column(k)?;
            Ok(ColumnKind::of(&t.columns[c].target))
        })
    }

    /// The column's parent table.
    ///
    /// # Errors
    /// Code 4 for a deleted or moved column.
    pub fn config_column_table(&self, k: &ConfigColumnKey) -> DesignResult<ConfigTableKey> {
        api(|| {
            let (t, _) = self.config_column(k)?;
            Ok(self.table_key(&t.id))
        })
    }

    /// `ConfigurationParameterColumn.parameter`.
    ///
    /// # Errors
    /// Code 3 for another kind of column; code 4 for a deleted or moved column.
    pub fn config_column_parameter(&self, k: &ConfigColumnKey) -> DesignResult<ParamKey> {
        api(|| {
            let (t, c) = self.config_column(k)?;
            match t.columns[c].target {
                Target::Parameter(i) => Ok(self.state().param_key(i)),
                _ => Err(invalid("not a parameter column")),
            }
        })
    }

    /// The timeline entry a suppression or feature-aspect column targets.
    ///
    /// # Errors
    /// Code 3 for another kind of column; code 4 for a deleted or moved column.
    pub fn config_column_feature(
        &self,
        k: &ConfigColumnKey,
    ) -> DesignResult<crate::types::EntryKey> {
        api(|| {
            let (t, c) = self.config_column(k)?;
            match t.columns[c].target {
                Target::Suppress(i) | Target::Aspect(i, _) => Ok(self.state().entry_key(i)),
                _ => Err(invalid("not a feature column")),
            }
        })
    }

    /// `ConfigurationFeatureAspectColumn.aspectType`.
    ///
    /// # Errors
    /// Code 3 for another kind of column; code 4 for a deleted or moved column.
    pub fn config_column_aspect(&self, k: &ConfigColumnKey) -> DesignResult<FeatureAspect> {
        api(|| {
            let (t, c) = self.config_column(k)?;
            match t.columns[c].target {
                Target::Aspect(_, a) => Ok(a),
                _ => Err(invalid("not a feature-aspect column")),
            }
        })
    }

    /// `ConfigurationThemeColumn.referencedTable`.
    ///
    /// # Errors
    /// Code 3 for another kind of column; code 4 for a deleted or moved column.
    pub fn config_column_referenced_table(
        &self,
        k: &ConfigColumnKey,
    ) -> DesignResult<ConfigTableKey> {
        api(|| {
            let (t, c) = self.config_column(k)?;
            match &t.columns[c].target {
                Target::Theme(id) => Ok(self.table_key(id)),
                _ => Err(invalid("not a theme column")),
            }
        })
    }

    /// The title a column shows when none was set: the parameter, feature or entity
    /// name, `<feature> <aspect>`, the property name (`<component>: <property>` for a
    /// component other than the root) or the theme table's name.
    fn derived_title(&self, target: &Target) -> String {
        let s = self.state();
        let entry_name = |i: u64| s.entry(i).map(|e| s.entry_name(e)).unwrap_or_default();
        match target {
            Target::Parameter(i) => s
                .params
                .param(*i)
                .map(|p| p.name().to_owned())
                .unwrap_or_default(),
            Target::Suppress(i) => entry_name(*i),
            Target::Visibility(v) => match v {
                VisTarget::Occurrence(path) => path
                    .last()
                    .and_then(|o| s.occurrence_name(*o))
                    .unwrap_or_default(),
                VisTarget::Body(source, ordinal) => {
                    let component = s
                        .bodies()
                        .into_iter()
                        .find(|b| b.source == *source && b.ordinal == *ordinal)
                        .map(|b| b.component);
                    let n = s
                        .bodies()
                        .into_iter()
                        .filter(|b| Some(b.component) == component)
                        .position(|b| b.source == *source && b.ordinal == *ordinal)
                        .map_or(0, |p| p + 1);
                    format!("Body{n}")
                }
                VisTarget::Sketch(i) | VisTarget::Construction(i) => entry_name(*i),
            },
            Target::Property(c, kind) => {
                if *c == ROOT {
                    kind.display_name().to_owned()
                } else {
                    format!("{}: {}", s.component_name(*c), kind.display_name())
                }
            }
            Target::Aspect(i, a) => format!("{} {}", entry_name(*i), a.display_name()),
            Target::Theme(id) => self
                .configs()
                .table(id)
                .map(|t| t.name.clone())
                .unwrap_or_default(),
            Target::Insert(path) | Target::InsertStandard(path) => path
                .last()
                .and_then(|o| s.occurrence_name(*o))
                .unwrap_or_default(),
            Target::Appearance(a) | Target::Material(a) => match a {
                super::table::AssetTarget::Root => s.component_name(ROOT),
                super::table::AssetTarget::Occurrence(path) => path
                    .last()
                    .and_then(|o| s.occurrence_name(*o))
                    .unwrap_or_default(),
                super::table::AssetTarget::Body(..) => String::new(),
            },
            Target::PlasticRule(c) | Target::SheetMetalRule(c) => s.component_name(*c),
        }
    }

    /// `ConfigurationColumn.title`.
    ///
    /// # Errors
    /// Code 4 for a deleted or moved column.
    pub fn config_column_title(&self, k: &ConfigColumnKey) -> DesignResult<String> {
        api(|| {
            let (t, c) = self.config_column(k)?;
            let col = &t.columns[c];
            Ok(col
                .title
                .clone()
                .unwrap_or_else(|| self.derived_title(&col.target)))
        })
    }

    /// `ConfigurationColumn.title` setter. A parameter column's title is the parameter's
    /// name (setting it renames the parameter); a custom theme column's title is its
    /// table's name.
    ///
    /// # Errors
    /// Code 3 for an empty title, a property, insert or built-in theme column, the root
    /// column of a built-in theme table, an invalid parameter name, or a theme name that
    /// is not valid or already used; code 4 for a deleted or moved column.
    pub fn set_config_column_title(
        &mut self,
        k: &ConfigColumnKey,
        title: &str,
    ) -> DesignResult<bool> {
        api(|| {
            if title.is_empty() {
                return Err(invalid("the title is empty"));
            }
            let (t, c) = self.config_column(k)?;
            let col = t.columns[c].clone();
            let current = col
                .title
                .clone()
                .unwrap_or_else(|| self.derived_title(&col.target));
            if current == title {
                return Ok(true);
            }
            match &col.target {
                Target::Property(..) | Target::Insert(_) | Target::InsertStandard(_) => {
                    Err(invalid("the column's title cannot be changed"))
                }
                Target::Appearance(super::table::AssetTarget::Root)
                | Target::Material(super::table::AssetTarget::Root) => {
                    Err(invalid("the column's title cannot be changed"))
                }
                Target::Theme(id) => {
                    let kind = self.configs().table(id).map(|t| t.kind);
                    if kind != Some(TableKind::CustomTheme) {
                        return Err(invalid("the column's title cannot be changed"));
                    }
                    let id = id.clone();
                    self.rename_theme_table(&id, title)
                }
                Target::Parameter(i) => {
                    let i = *i;
                    let mut probe = self.params().clone();
                    if probe.rename(i, title).is_err() {
                        return Err(invalid("the title is not a valid parameter name"));
                    }
                    self.commit(
                        "rename parameter",
                        true,
                        vec![Op::RenameParameter(i, title.to_owned())],
                    )?;
                    Ok(true)
                }
                _ => {
                    self.commit_config(
                        "rename column",
                        true,
                        ConfigOp::SetTitle(k.id.clone(), title.to_owned()),
                    )?;
                    Ok(true)
                }
            }
        })
    }

    /// `ConfigurationColumn.deleteMe()`. Deleting a theme column deletes its theme table
    /// and the table's columns. The model keeps the active row's values.
    ///
    /// # Errors
    /// Code 2 for a property column; code 3 for the root column of a built-in theme table
    /// that has other columns, or an aspect column while a column of an aspect that drives
    /// it (of the same feature, in the same table) remains; code 4 for a deleted or moved
    /// column.
    pub fn delete_config_column(&mut self, k: &ConfigColumnKey) -> DesignResult<bool> {
        api(|| {
            let (t, c) = self.config_column(k)?;
            let col = &t.columns[c];
            let ids = vec![col.id.clone()];
            match &col.target {
                Target::Property(..) => {
                    return Err(DesignError::internal(
                        "a property column cannot be deleted",
                    ));
                }
                Target::Appearance(super::table::AssetTarget::Root)
                | Target::Material(super::table::AssetTarget::Root)
                    if t.columns.len() > 1 =>
                {
                    return Err(invalid("the root column goes last"));
                }
                Target::Aspect(feature, aspect) => {
                    let driven = aspect.driving().iter().any(|d| {
                        t.columns
                            .iter()
                            .any(|x| x.target == Target::Aspect(*feature, *d))
                    });
                    if driven {
                        return Err(invalid(
                            "the column is driven by other columns and cannot be deleted",
                        ));
                    }
                }
                _ => {}
            }
            let ops = ids
                .into_iter()
                .map(|id| Op::Config(ConfigOp::DeleteColumn(id)))
                .collect();
            self.commit("delete column", true, ops)?;
            Ok(true)
        })
    }

    // ------------------------------------------------------------------ cells

    fn config_cell(&self, k: &ConfigCellKey) -> DesignResult<(&Table, usize, usize)> {
        let (t, c) = self.config_column(&k.column)?;
        let p = t
            .row_pos(&k.row)
            .ok_or_else(|| DesignError::deleted("the row was deleted"))?;
        Ok((t, c, p))
    }

    fn cell_value(&self, k: &ConfigCellKey) -> DesignResult<(Target, Cell)> {
        let (t, c, p) = self.config_cell(k)?;
        let col = &t.columns[c];
        Ok((col.target.clone(), col.cells[p].clone()))
    }

    pub(crate) fn set_config_cell(&mut self, k: &ConfigCellKey, cell: Cell) -> DesignResult<bool> {
        let (_, current) = self.cell_value(k)?;
        if current == cell {
            return Ok(true);
        }
        self.commit_config(
            "edit configuration",
            true,
            ConfigOp::SetCell {
                column: k.column.id.clone(),
                row: k.row.clone(),
                cell,
            },
        )?;
        Ok(true)
    }

    /// `ConfigurationCell.parentRow`.
    ///
    /// # Errors
    /// Code 4 for a deleted row or column.
    pub fn config_cell_row(&self, k: &ConfigCellKey) -> DesignResult<ConfigRowKey> {
        api(|| {
            let (t, _, _) = self.config_cell(k)?;
            Ok(self.row_key(&t.id, &k.row))
        })
    }

    /// The cell's `parentColumn`.
    ///
    /// # Errors
    /// Code 4 for a deleted row or column.
    pub fn config_cell_column(&self, k: &ConfigCellKey) -> DesignResult<ConfigColumnKey> {
        api(|| {
            self.config_cell(k)?;
            Ok(k.column.clone())
        })
    }

    fn param_cell(&self, k: &ConfigCellKey) -> DesignResult<(u64, String)> {
        match self.cell_value(k)? {
            (Target::Parameter(i), Cell::Expression(e)) => Ok((i, e)),
            _ => Err(invalid("not a parameter cell")),
        }
    }

    /// The parameter table with one parameter's expression replaced (`None` when the
    /// edit does not apply).
    fn probe_param(&self, i: u64, edit: ParamEdit) -> Option<crate::params::ParamStore> {
        let mut probe = self.params().clone();
        probe.modify(&[(i, edit)]).ok()?;
        Some(probe)
    }

    /// `ConfigurationParameterCell.expression`.
    ///
    /// # Errors
    /// Code 3 for another kind of cell; code 4 for a deleted row or column.
    pub fn config_cell_expression(&self, k: &ConfigCellKey) -> DesignResult<String> {
        api(|| Ok(self.param_cell(k)?.1))
    }

    /// `ConfigurationParameterCell.expression` setter.
    ///
    /// # Errors
    /// Code 3 for an empty expression, one that does not evaluate for the parameter's
    /// unit or type, or another kind of cell; code 4 for a deleted row or column.
    pub fn set_config_cell_expression(
        &mut self,
        k: &ConfigCellKey,
        expression: &str,
    ) -> DesignResult<bool> {
        api(|| {
            let (i, current) = self.param_cell(k)?;
            if expression.is_empty() {
                return Err(invalid("the expression is empty"));
            }
            // An unchanged expression succeeds before it is checked.
            if current == expression {
                return Ok(true);
            }
            if self
                .probe_param(i, ParamEdit::Expression(expression.to_owned()))
                .is_none()
            {
                return Err(invalid("the expression is not valid for the parameter"));
            }
            self.set_config_cell(k, Cell::Expression(expression.to_owned()))
        })
    }

    fn is_text_param(&self, i: u64) -> bool {
        self.params().param(i).is_some_and(crate::params::is_text)
    }

    /// `ConfigurationParameterCell.value`: the expression's value in internal units.
    ///
    /// # Errors
    /// Code 3 for a text parameter or another kind of cell; code 4 for a deleted row or
    /// column.
    pub fn config_cell_value(&self, k: &ConfigCellKey) -> DesignResult<f64> {
        api(|| {
            let (i, e) = self.param_cell(k)?;
            if self.is_text_param(i) {
                return Err(invalid("a text parameter has no numeric value"));
            }
            self.probe_param(i, ParamEdit::Expression(e))
                .and_then(|p| p.value(i))
                .ok_or_else(|| DesignError::internal("the expression does not evaluate"))
        })
    }

    /// `ConfigurationParameterCell.value` setter: rewrites the expression from a value
    /// in internal units.
    ///
    /// # Errors
    /// Code 3 for a text parameter or another kind of cell; code 4 for a deleted row or
    /// column.
    pub fn set_config_cell_value(&mut self, k: &ConfigCellKey, value: f64) -> DesignResult<bool> {
        api(|| {
            let (i, _) = self.param_cell(k)?;
            if self.is_text_param(i) || !value.is_finite() {
                return Err(invalid("the value cannot be set on this parameter"));
            }
            let probe = self
                .probe_param(i, ParamEdit::Value(value))
                .ok_or_else(|| invalid("the value cannot be set on this parameter"))?;
            let e = probe
                .param(i)
                .map(|p| p.expression().to_owned())
                .unwrap_or_default();
            self.set_config_cell(k, Cell::Expression(e))
        })
    }

    /// `ConfigurationParameterCell.textValue`.
    ///
    /// # Errors
    /// Code 2 for a numeric parameter (its cell holds no text); code 3 for another kind
    /// of cell; code 4 for a deleted row or column.
    pub fn config_cell_text_value(&self, k: &ConfigCellKey) -> DesignResult<String> {
        api(|| {
            let (i, e) = self.param_cell(k)?;
            if !self.is_text_param(i) {
                return Err(DesignError::internal("the cell holds no text"));
            }
            let probe = self
                .probe_param(i, ParamEdit::Expression(e.clone()))
                .ok_or_else(|| DesignError::internal("the expression does not evaluate"))?;
            let id = probe.record(i).map_or(u32::MAX, |r| r.table_id);
            probe
                .table()
                .text_value(id)
                .map(str::to_owned)
                .map_err(|e| DesignError::bad_call(e.to_string()))
        })
    }

    /// `ConfigurationParameterCell.textValue` setter.
    ///
    /// # Errors
    /// Code 3 for a numeric parameter or another kind of cell; code 4 for a deleted row
    /// or column.
    pub fn set_config_cell_text_value(
        &mut self,
        k: &ConfigCellKey,
        text: &str,
    ) -> DesignResult<bool> {
        api(|| {
            let (i, _) = self.param_cell(k)?;
            if !self.is_text_param(i) {
                return Err(invalid("the parameter is not a text parameter"));
            }
            let probe = self
                .probe_param(i, ParamEdit::Text(text.to_owned()))
                .ok_or_else(|| invalid("the text cannot be set"))?;
            let e = probe
                .param(i)
                .map(|p| p.expression().to_owned())
                .unwrap_or_default();
            self.set_config_cell(k, Cell::Expression(e))
        })
    }

    /// `ConfigurationParameterCell.valueType`.
    ///
    /// # Errors
    /// Code 3 for another kind of cell; code 4 for a deleted row or column.
    pub fn config_cell_value_type(&self, k: &ConfigCellKey) -> DesignResult<ParameterValueType> {
        api(|| {
            let (i, _) = self.param_cell(k)?;
            Ok(if self.is_text_param(i) {
                ParameterValueType::Text
            } else {
                ParameterValueType::Numeric
            })
        })
    }

    fn bool_cell(&self, k: &ConfigCellKey, want: fn(&Target) -> bool) -> DesignResult<bool> {
        match self.cell_value(k)? {
            (t, Cell::Bool(b)) if want(&t) => Ok(b),
            _ => Err(invalid("the cell is of another kind")),
        }
    }

    fn set_bool_cell(
        &mut self,
        k: &ConfigCellKey,
        want: fn(&Target) -> bool,
        v: bool,
    ) -> DesignResult<bool> {
        self.bool_cell(k, want)?;
        self.set_config_cell(k, Cell::Bool(v))
    }

    /// `ConfigurationSuppressCell.isSuppressed`.
    ///
    /// # Errors
    /// Code 3 for another kind of cell; code 4 for a deleted row or column.
    pub fn config_cell_is_suppressed(&self, k: &ConfigCellKey) -> DesignResult<bool> {
        api(|| self.bool_cell(k, |t| matches!(t, Target::Suppress(_))))
    }

    /// `ConfigurationSuppressCell.isSuppressed` setter.
    ///
    /// # Errors
    /// Code 3 for another kind of cell; code 4 for a deleted row or column.
    pub fn set_config_cell_is_suppressed(
        &mut self,
        k: &ConfigCellKey,
        suppressed: bool,
    ) -> DesignResult<bool> {
        api(|| self.set_bool_cell(k, |t| matches!(t, Target::Suppress(_)), suppressed))
    }

    /// `ConfigurationSuppressCell.isEffectivelySuppressed`: suppressed here, or by a
    /// configured group that holds the feature in the same configuration.
    ///
    /// # Errors
    /// Code 3 for another kind of cell; code 4 for a deleted row or column.
    pub fn config_cell_is_effectively_suppressed(&self, k: &ConfigCellKey) -> DesignResult<bool> {
        api(|| {
            if self.bool_cell(k, |t| matches!(t, Target::Suppress(_)))? {
                return Ok(true);
            }
            let (Target::Suppress(entry), _) = self.cell_value(k)? else {
                return Ok(false);
            };
            let (t, _, _) = self.config_cell(k)?;
            let top_rows: Vec<String> = if t.kind == TableKind::Top {
                vec![k.row.clone()]
            } else {
                self.configs()
                    .top()
                    .map(|top| {
                        top.rows
                            .iter()
                            .filter(|r| {
                                self.configs().row_for(&t.id, &r.id).as_deref()
                                    == Some(k.row.as_str())
                            })
                            .map(|r| r.id.clone())
                            .collect()
                    })
                    .unwrap_or_default()
            };
            let configs = self.configs();
            for (ti, table) in configs.tables.iter().enumerate() {
                for (ci, col) in table.columns.iter().enumerate() {
                    let Target::Suppress(g) = col.target else {
                        continue;
                    };
                    let holds = matches!(
                        self.state().entry(g).map(|x| &x.data),
                        Some(EntryData::Group { members, .. }) if members.contains(&entry)
                    );
                    if holds
                        && top_rows
                            .iter()
                            .any(|r| configs.effective(ti, ci, r) == Some(&Cell::Bool(true)))
                    {
                        return Ok(true);
                    }
                }
            }
            Ok(false)
        })
    }

    /// `ConfigurationVisibilityCell.isVisible`.
    ///
    /// # Errors
    /// Code 3 for another kind of cell; code 4 for a deleted row or column.
    pub fn config_cell_is_visible(&self, k: &ConfigCellKey) -> DesignResult<bool> {
        api(|| self.bool_cell(k, |t| matches!(t, Target::Visibility(_))))
    }

    /// `ConfigurationVisibilityCell.isVisible` setter.
    ///
    /// # Errors
    /// Code 3 for another kind of cell; code 4 for a deleted row or column.
    pub fn set_config_cell_is_visible(
        &mut self,
        k: &ConfigCellKey,
        visible: bool,
    ) -> DesignResult<bool> {
        api(|| self.set_bool_cell(k, |t| matches!(t, Target::Visibility(_)), visible))
    }

    /// `ConfigurationFeatureAspectBooleanCell.value`.
    ///
    /// # Errors
    /// Code 3 for another kind of cell; code 4 for a deleted row or column.
    pub fn config_cell_aspect_bool(&self, k: &ConfigCellKey) -> DesignResult<bool> {
        api(|| self.bool_cell(k, |t| matches!(t, Target::Aspect(_, a) if a.is_boolean())))
    }

    /// `ConfigurationFeatureAspectBooleanCell.value` setter.
    ///
    /// # Errors
    /// Code 3 for another kind of cell; code 4 for a deleted row or column.
    pub fn set_config_cell_aspect_bool(
        &mut self,
        k: &ConfigCellKey,
        value: bool,
    ) -> DesignResult<bool> {
        api(|| {
            self.set_bool_cell(
                k,
                |t| matches!(t, Target::Aspect(_, a) if a.is_boolean()),
                value,
            )
        })
    }

    /// `ConfigurationPropertyCell.value`.
    ///
    /// # Errors
    /// Code 3 for another kind of cell; code 4 for a deleted row or column.
    pub fn config_cell_property(&self, k: &ConfigCellKey) -> DesignResult<String> {
        api(|| match self.cell_value(k)? {
            (Target::Property(..), Cell::Text(s)) => Ok(s),
            _ => Err(invalid("not a property cell")),
        })
    }

    /// `ConfigurationPropertyCell.value` setter.
    ///
    /// # Errors
    /// Code 3 for another kind of cell; code 4 for a deleted row or column.
    pub fn set_config_cell_property(
        &mut self,
        k: &ConfigCellKey,
        value: &str,
    ) -> DesignResult<bool> {
        api(|| {
            self.config_cell_property(k)?;
            self.set_config_cell(k, Cell::Text(value.to_owned()))
        })
    }

    /// `ConfigurationThemeCell.referencedTableRow`.
    ///
    /// # Errors
    /// Code 3 for another kind of cell; code 4 for a deleted row or column.
    pub fn config_cell_theme_row(&self, k: &ConfigCellKey) -> DesignResult<ConfigRowKey> {
        api(|| match self.cell_value(k)? {
            (Target::Theme(t), Cell::Row(r)) => Ok(self.row_key(&t, &r)),
            _ => Err(invalid("not a theme cell")),
        })
    }

    /// `ConfigurationThemeCell.referencedTableRow` setter.
    ///
    /// # Errors
    /// Code 3 for a row of another table or another kind of cell; code 4 for a deleted
    /// row or column.
    pub fn set_config_cell_theme_row(
        &mut self,
        k: &ConfigCellKey,
        row: &ConfigRowKey,
    ) -> DesignResult<bool> {
        api(|| {
            let (Target::Theme(t), _) = self.cell_value(k)? else {
                return Err(invalid("not a theme cell"));
            };
            let (table, p) = self.config_row(row)?;
            if table.id != t || table.rows[p].test {
                return Err(invalid("the row does not belong to the referenced table"));
            }
            self.set_config_cell(k, Cell::Row(row.id.clone()))
        })
    }

    // ------------------------------------------------------------------ theme tables

    /// `ConfigurationCustomThemeTables.add(columns)`: moves top-table columns into a new
    /// theme table (`Theme Table n`, lowest free `n`) with one row per distinct
    /// combination of their values; a theme column naming it takes the place of the
    /// leftmost moved column.
    ///
    /// # Errors
    /// Code 3 for an empty list, a repeated column or one not in the top table; code 5
    /// for a theme, property, appearance, material, plastic-rule or sheet-metal-rule
    /// column; code 4 for a deleted column.
    pub fn add_custom_theme_table(
        &mut self,
        columns: &[ConfigColumnKey],
    ) -> DesignResult<ConfigTableKey> {
        api(|| {
            let top = self.top_or_fail()?;
            if columns.is_empty() {
                return Err(invalid("no columns"));
            }
            let mut ids: Vec<String> = Vec::new();
            for k in columns {
                let (t, c) = self.config_column(k)?;
                if ids.contains(&k.id) {
                    return Err(invalid("a column is listed twice"));
                }
                if matches!(
                    t.columns[c].target,
                    Target::Theme(_)
                        | Target::Property(..)
                        | Target::Appearance(_)
                        | Target::Material(_)
                        | Target::PlasticRule(_)
                        | Target::SheetMetalRule(_)
                ) {
                    return Err(DesignError::new(
                        ErrorCode::OperationFailed,
                        "the column cannot go into a theme table",
                    ));
                }
                if t.id != top.id {
                    return Err(invalid("the column is not in the top table"));
                }
                ids.push(k.id.clone());
            }
            let id = random_guid();
            let fresh: Vec<String> = (0..=top.rows.len()).map(|_| random_guid()).collect();
            self.commit_config(
                "add theme table",
                true,
                ConfigOp::AddTheme {
                    id: id.clone(),
                    columns: ids,
                    ids: fresh,
                },
            )?;
            Ok(self.table_key(&id))
        })
    }

    fn rename_theme_table(&mut self, id: &str, name: &str) -> DesignResult<bool> {
        if !valid_name(name) {
            return Err(invalid("the theme table name is not valid"));
        }
        if self
            .configs()
            .tables
            .iter()
            .any(|t| t.id != id && t.name == name)
        {
            return Err(invalid("another table has that name"));
        }
        self.commit_config(
            "rename theme table",
            true,
            ConfigOp::RenameTheme(id.to_owned(), name.to_owned()),
        )?;
        Ok(true)
    }

    /// `ConfigurationCustomThemeTable.name` setter (the theme column's title follows).
    ///
    /// # Errors
    /// Code 3 for a blank name, one with a reserved character or one another table uses,
    /// or a table that is not a custom theme table; code 4 for a deleted table.
    pub fn set_custom_theme_table_name(
        &mut self,
        k: &ConfigTableKey,
        name: &str,
    ) -> DesignResult<bool> {
        api(|| {
            let t = self.config_table(k)?;
            if t.kind != TableKind::CustomTheme {
                return Err(invalid("not a custom theme table"));
            }
            if t.name == name {
                return Ok(true);
            }
            self.rename_theme_table(&k.id, name)
        })
    }

    /// `parentTableColumn` of a theme table: the top table's column referencing it.
    ///
    /// # Errors
    /// Code 4 for a deleted table.
    pub fn config_theme_parent_column(
        &self,
        k: &ConfigTableKey,
    ) -> DesignResult<Option<ConfigColumnKey>> {
        api(|| {
            self.config_table(k)?;
            Ok(self.configs().theme_column(&k.id).and_then(|c| {
                self.configs()
                    .top()
                    .map(|t| self.column_key(&t.id, &t.columns[c].id))
            }))
        })
    }

    /// `ConfigurationCustomThemeTable.deleteMe(deleteColumns)`: removes the table and its
    /// theme column; its columns are deleted, or moved back to the end of the top table
    /// with each configuration's values.
    ///
    /// # Errors
    /// Code 3 for a table that is not a custom theme table; code 4 for a deleted table.
    pub fn delete_custom_theme_table(
        &mut self,
        k: &ConfigTableKey,
        delete_columns: bool,
    ) -> DesignResult<bool> {
        api(|| {
            if self.config_table(k)?.kind != TableKind::CustomTheme {
                return Err(invalid("not a custom theme table"));
            }
            self.commit_config(
                "delete theme table",
                true,
                ConfigOp::DeleteTheme {
                    table: k.id.clone(),
                    delete_columns,
                },
            )?;
            Ok(true)
        })
    }

    /// `moveColumns(columns, targetTable)` of the top table or a custom theme table:
    /// moves columns between the top table and custom theme tables, keeping every
    /// configuration's values. Returns the moved columns' new handles (same ids); the old
    /// handles become invalid.
    ///
    /// # Errors
    /// Code 3 for an empty list, a column not in `from`, a repeated column, a theme or
    /// property column, the same table on both ends, or a target that is not the top
    /// table or a custom theme table; code 4 for a deleted table or column.
    pub fn move_config_columns(
        &mut self,
        from: &ConfigTableKey,
        columns: &[ConfigColumnKey],
        to: &ConfigTableKey,
    ) -> DesignResult<Vec<ConfigColumnKey>> {
        api(|| {
            let source = self.config_table(from)?.into_owned();
            let target = self.config_table(to)?.into_owned();
            let movable = |k: TableKind| matches!(k, TableKind::Top | TableKind::CustomTheme);
            if !movable(source.kind) || !movable(target.kind) || source.id == target.id {
                return Err(invalid("the columns cannot move between these tables"));
            }
            if columns.is_empty() {
                return Err(invalid("no columns"));
            }
            let mut ids: Vec<String> = Vec::new();
            for k in columns {
                if k.table != source.id || source.column_pos(&k.id).is_none() {
                    return Err(invalid("the column is not in the table"));
                }
                let (t, c) = self.config_column(k)?;
                if matches!(t.columns[c].target, Target::Theme(_) | Target::Property(..)) {
                    return Err(invalid("the column cannot be moved"));
                }
                if ids.contains(&k.id) {
                    return Err(invalid("a column is listed twice"));
                }
                ids.push(k.id.clone());
            }
            let rows = self.configs().top().map_or(0, |t| t.rows.len());
            let fresh: Vec<String> = (0..rows).map(|_| random_guid()).collect();
            self.commit_config(
                "move columns",
                true,
                ConfigOp::MoveColumns {
                    columns: ids.clone(),
                    to: target.id.clone(),
                    ids: fresh,
                },
            )?;
            Ok(ids
                .iter()
                .map(|id| self.column_key(&target.id, id))
                .collect())
        })
    }
}
