//! Applying configuration-table operations to the design state (design-structure.md §17).
//!
//! The model always shows the active row: activating a row writes every column whose
//! value differs from the previously active row; editing a cell of the active row writes
//! it at once; and a direct model edit of a configured target is echoed into the active
//! row's cell (the table follows the model). Writes made by the table itself are not
//! echoed.

use serde::{Deserialize, Serialize};

use super::table::{
    Cell, Column, ConfigStore, PropertyKind, Row, Snap, TOP_TABLE_ID, TOP_TABLE_NAME, Table,
    TableKind, Target, VisTarget,
};
use crate::components::ROOT;
use crate::error::{DesignError, DesignResult};
use crate::events::DesignEvent;
use crate::journal::{BulbTarget, Op, ParamEdit};
use crate::state::State;

/// The configuration operations of the history. Every fresh id is chosen by the caller
/// so that replaying the history gives the same ids.
#[allow(clippy::large_enum_variant)]
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum ConfigOp {
    /// Creates the top table with its first row and the root component's part-number
    /// column.
    Create {
        /// The first row's id.
        row: String,
        /// The property column's id.
        column: String,
        /// The first row's part number.
        part_number: String,
    },
    /// Appends a row copied from the active row (top table: it becomes active and gets
    /// `part_number` in the root part-number column).
    AddRow {
        /// The table.
        table: String,
        /// The new row's id.
        id: String,
        /// The name.
        name: String,
        /// The generated part number of a new top-table row.
        part_number: Option<String>,
    },
    /// Inserts a copy of a row directly after it.
    CopyRow {
        /// The table.
        table: String,
        /// The source row.
        source: String,
        /// The new row's id.
        id: String,
        /// The name.
        name: String,
    },
    /// Renames a row.
    RenameRow {
        /// The table.
        table: String,
        /// The row.
        row: String,
        /// The name.
        name: String,
    },
    /// Deletes a row.
    DeleteRow {
        /// The table.
        table: String,
        /// The row.
        row: String,
    },
    /// Makes a top-table row the active configuration.
    Activate(String),
    /// Appends a column whose cells take the model's current value.
    AddColumn {
        /// The table.
        table: String,
        /// The column id.
        id: String,
        /// The target.
        target: Target,
        /// The initial snaps of a joint snap column.
        snaps: Vec<Snap>,
        /// The original design file of an insert-standard-design column.
        #[serde(default)]
        original: Option<String>,
    },
    /// Deletes a column.
    DeleteColumn(String),
    /// Sets a column's title.
    SetTitle(String, String),
    /// Sets one cell.
    SetCell {
        /// The column.
        column: String,
        /// The row of the column's table.
        row: String,
        /// The value.
        cell: Cell,
    },
    /// Groups top-table columns into a new custom theme table.
    AddTheme {
        /// The new table's id.
        id: String,
        /// The columns.
        columns: Vec<String>,
        /// Fresh ids for the theme rows and the theme column.
        ids: Vec<String>,
    },
    /// Renames a custom theme table.
    RenameTheme(String, String),
    /// Moves columns to another table.
    MoveColumns {
        /// The columns (all in one table).
        columns: Vec<String>,
        /// The target table.
        to: String,
        /// Fresh row ids.
        ids: Vec<String>,
    },
    /// Creates a built-in theme table with its `Theme 1` row and its theme column at
    /// the end of the top table.
    AddBuiltin {
        /// The table kind.
        kind: TableKind,
        /// The first row's id.
        row: String,
        /// The theme column's id.
        column: String,
    },
    /// Deletes a built-in theme table's columns and its theme column.
    ClearBuiltin(TableKind),
    /// A reference (configured or replaced design) operation.
    Reference(super::insert::ReferenceOp),
    /// Replaces the configuration rules (descriptor JSON, in order) and the id counter.
    Rules {
        /// The rules.
        rules: Vec<String>,
        /// The last minted id number.
        counter: u64,
    },
    /// Replaces the statuses of the last rule run.
    Statuses(Vec<super::rules::engine::RuleStatus>),
    /// A joint snap operation.
    Snap(super::snaps::SnapOp),
    /// Deletes a custom theme table, deleting its columns or moving them back.
    DeleteTheme {
        /// The table.
        table: String,
        /// Whether its columns are deleted too.
        delete_columns: bool,
    },
    /// Marks a top-table column as customized (a custom configuration may set its
    /// value) or not.
    SetCustomized(String, bool),
}

impl State {
    /// Whether the design is a configured design: a top table exists and it has a column
    /// other than the root component's default property columns, an edited default
    /// property column, more than one row, or it was loaded from a file.
    pub(crate) fn is_configured(&self, loaded: bool) -> bool {
        let Some(top) = self.configs.top() else {
            return false;
        };
        loaded
            || self.configs.property_edited
            || top.count() > 1
            || top
                .columns
                .iter()
                .any(|c| !matches!(c.target, Target::Property(ROOT, _)))
    }

    /// The model's current value for a column target; `None` when the target no longer
    /// resolves.
    pub(crate) fn config_model_cell(&self, target: &Target) -> Option<Cell> {
        match target {
            Target::Parameter(i) => self
                .params
                .param(*i)
                .map(|p| Cell::Expression(p.expression().to_owned())),
            Target::Suppress(e) => self.entry(*e).map(|x| Cell::Bool(x.suppressed)),
            Target::Visibility(v) => match v {
                VisTarget::Occurrence(path) => self
                    .path_context(path)
                    .map(|_| Cell::Bool(self.path_bulb(path))),
                VisTarget::Body(s, o) => self.bulb(BulbTarget::Body(*s, *o)).map(Cell::Bool),
                VisTarget::Sketch(e) => self.bulb(BulbTarget::Sketch(*e)).map(Cell::Bool),
                VisTarget::Construction(e) => {
                    self.bulb(BulbTarget::Construction(*e)).map(Cell::Bool)
                }
            },
            Target::Property(c, kind) => self.components.get(c).map(|data| match kind {
                PropertyKind::PartNumber => Cell::Text(self.part_number(*c)),
                PropertyKind::Description => Cell::Text(data.description.clone()),
            }),
            Target::Theme(_) => None,
            Target::Aspect(..)
            | Target::Insert(_)
            | Target::InsertStandard(_)
            | Target::Appearance(_)
            | Target::Material(_)
            | Target::PlasticRule(_)
            | Target::SheetMetalRule(_) => self.config_model_extra(target),
        }
    }

    /// Writes a cell value into the model. A target that no longer resolves is skipped.
    fn config_write(
        &mut self,
        target: &Target,
        cell: &Cell,
        events: &mut Vec<DesignEvent>,
    ) -> DesignResult<()> {
        if self.config_model_cell(target).as_ref() == Some(cell) {
            return Ok(());
        }
        let op = match (target, cell) {
            (Target::Parameter(i), Cell::Expression(e)) => {
                if self.params.param(*i).is_none() {
                    return Ok(());
                }
                Op::ModifyParameters(vec![(*i, ParamEdit::Expression(e.clone()))])
            }
            (Target::Suppress(e), Cell::Bool(b)) => {
                if self.entry(*e).is_none() {
                    return Ok(());
                }
                Op::SetSuppressed(vec![*e], *b)
            }
            (Target::Visibility(v), Cell::Bool(b)) => match v {
                VisTarget::Occurrence(path) => Op::SetPathBulb(path.clone(), *b),
                VisTarget::Body(s, o) => Op::SetLightBulbs(vec![(BulbTarget::Body(*s, *o), *b)]),
                VisTarget::Sketch(e) => Op::SetLightBulbs(vec![(BulbTarget::Sketch(*e), *b)]),
                VisTarget::Construction(e) => {
                    Op::SetLightBulbs(vec![(BulbTarget::Construction(*e), *b)])
                }
            },
            (Target::Property(c, PropertyKind::PartNumber), Cell::Text(t)) => {
                Op::SetPartNumber(*c, t.clone())
            }
            (Target::Property(c, PropertyKind::Description), Cell::Text(t)) => {
                Op::SetDescription(*c, t.clone())
            }
            (Target::Theme(_), _) => return Ok(()),
            _ => return self.config_write_extra(target, cell, events),
        };
        events.extend(self.apply(&op)?);
        Ok(())
    }

    /// Writes the effective values of a top-table row for every column whose value
    /// differs from `previous` (every column when `previous` is `None`).
    fn config_write_row(
        &mut self,
        row: &str,
        previous: Option<&str>,
        events: &mut Vec<DesignEvent>,
    ) -> DesignResult<()> {
        let mut writes = Vec::new();
        for (t, table) in self.configs.tables.iter().enumerate() {
            for (c, column) in table.columns.iter().enumerate() {
                let Some(new) = self.configs.effective(t, c, row) else {
                    continue;
                };
                if previous.is_some_and(|p| self.configs.effective(t, c, p) == Some(new)) {
                    continue;
                }
                writes.push((column.target.clone(), new.clone()));
            }
        }
        self.configs.applying = true;
        let mut result = Ok(());
        for (target, cell) in writes {
            result = self.config_write(&target, &cell, events);
            if result.is_err() {
                break;
            }
        }
        self.configs.applying = false;
        result
    }

    /// Echoes model edits into the active row: every column whose target's current
    /// value differs from the cell that applies for the active row takes the model's
    /// value (in a theme table, the active theme row's cell).
    pub(crate) fn config_echo(&mut self) {
        if self.configs.applying || self.configs.top().is_none() {
            return;
        }
        let active = self.configs.active.clone();
        let mut updates = Vec::new();
        for (t, table) in self.configs.tables.iter().enumerate() {
            let Some(row) = self.configs.row_for(&table.id, &active) else {
                continue;
            };
            let Some(p) = table.row_pos(&row) else {
                continue;
            };
            for (c, column) in table.columns.iter().enumerate() {
                if let Some(model) = self.config_model_cell(&column.target)
                    && column.cells.get(p) != Some(&model)
                {
                    updates.push((t, c, p, model));
                }
            }
        }
        for (t, c, p, model) in updates {
            self.configs.tables[t].columns[c].cells[p] = model;
        }
    }

    fn config_table_index(&self, id: &str) -> DesignResult<usize> {
        self.configs
            .tables
            .iter()
            .position(|t| t.id == id)
            .ok_or_else(|| DesignError::internal("the configuration table does not exist"))
    }

    /// A new column on a table whose cells all take the model's current value.
    fn config_new_column(&self, table: usize, id: &str, target: &Target, snaps: &[Snap]) -> Column {
        let rows = self.configs.tables[table].rows.len();
        let cell = match target {
            Target::Aspect(_, a) if a.is_snap() => snaps
                .last()
                .map_or_else(|| Cell::Snap(String::new()), |s| Cell::Snap(s.id.clone())),
            _ => self
                .config_model_cell(target)
                .unwrap_or_else(|| Cell::Text(String::new())),
        };
        Column {
            id: id.to_owned(),
            title: None,
            target: target.clone(),
            cells: vec![cell; rows],
            snaps: snaps.to_vec(),
            replaces: Vec::new(),
            original: None,
        }
    }

    pub(crate) fn apply_config(
        &mut self,
        op: &ConfigOp,
        events: &mut Vec<DesignEvent>,
    ) -> DesignResult<()> {
        let missing = |what: &str| DesignError::internal(format!("the {what} does not exist"));
        match op {
            ConfigOp::Create {
                row,
                column,
                part_number,
            } => {
                if self.configs.top().is_some() {
                    return Err(DesignError::internal("the design already has a top table"));
                }
                let mut top = Table::new(TOP_TABLE_ID, TOP_TABLE_NAME, TableKind::Top);
                top.rows.push(Row {
                    id: row.clone(),
                    name: format!("{} 1", super::table::ROW_BASE),
                    test: false,
                });
                top.columns.push(Column {
                    id: column.clone(),
                    title: None,
                    target: Target::Property(ROOT, PropertyKind::PartNumber),
                    cells: vec![Cell::Text(part_number.clone())],
                    snaps: Vec::new(),
                    replaces: Vec::new(),
                    original: None,
                });
                // What referenced designs show stays: it belongs to the inserts.
                let prepared = std::mem::take(&mut self.configs.prepared);
                let reference_rows = std::mem::take(&mut self.configs.reference_rows);
                self.configs = ConfigStore {
                    tables: vec![top],
                    active: row.clone(),
                    prepared,
                    reference_rows,
                    ..ConfigStore::default()
                };
                self.config_write_row(row, None, events)?;
            }
            ConfigOp::AddRow {
                table,
                id,
                name,
                part_number,
            } => {
                let t = self.config_table_index(table)?;
                let is_top = t == 0;
                let active = self.configs.active.clone();
                let from_id = self
                    .configs
                    .row_for(table, &active)
                    .ok_or_else(|| missing("active row"))?;
                let tab = &mut self.configs.tables[t];
                let from = tab.row_pos(&from_id).ok_or_else(|| missing("active row"))?;
                tab.push_row(
                    Row {
                        id: id.clone(),
                        name: name.clone(),
                        test: false,
                    },
                    from,
                );
                if is_top {
                    if let Some(pn) = part_number {
                        let p = tab.row_pos(id).ok_or_else(|| missing("row"))?;
                        for c in &mut tab.columns {
                            if c.target == Target::Property(ROOT, PropertyKind::PartNumber) {
                                c.cells[p] = Cell::Text(pn.clone());
                            }
                        }
                    }
                    self.configs.active.clone_from(id);
                    self.config_write_row(id, Some(&active), events)?;
                }
            }
            ConfigOp::CopyRow {
                table,
                source,
                id,
                name,
            } => {
                let t = self.config_table_index(table)?;
                let tab = &mut self.configs.tables[t];
                let from = tab.row_pos(source).ok_or_else(|| missing("row"))?;
                tab.insert_row(
                    from + 1,
                    Row {
                        id: id.clone(),
                        name: name.clone(),
                        test: false,
                    },
                    from,
                );
            }
            ConfigOp::RenameRow { table, row, name } => {
                let t = self.config_table_index(table)?;
                let tab = &mut self.configs.tables[t];
                let p = tab.row_pos(row).ok_or_else(|| missing("row"))?;
                tab.rows[p].name.clone_from(name);
            }
            ConfigOp::DeleteRow { table, row } => {
                let t = self.config_table_index(table)?;
                if t == 0 {
                    let tab = &self.configs.tables[0];
                    let successor = tab.successor(row);
                    let p = tab.row_pos(row).ok_or_else(|| missing("row"))?;
                    if self.configs.active == *row {
                        let next = successor.ok_or_else(|| missing("successor row"))?;
                        self.configs.active.clone_from(&next);
                        self.configs.tables[0].remove_row(p);
                        // The removed row's values are gone: write the new row in full.
                        self.config_write_row(&next, None, events)?;
                    } else {
                        self.configs.tables[0].remove_row(p);
                    }
                } else {
                    let before = self.configs.active.clone();
                    let old: Vec<(Target, Option<Cell>)> = self.config_effective_all(&before);
                    self.configs.delete_theme_row(t, row);
                    self.config_write_changed(&old, events)?;
                }
            }
            ConfigOp::Activate(row) => {
                let previous = std::mem::replace(&mut self.configs.active, row.clone());
                self.config_write_row(row, Some(&previous), events)?;
            }
            ConfigOp::AddColumn {
                table,
                id,
                target,
                snaps,
                original,
            } => {
                let t = self.config_table_index(table)?;
                let mut column = self.config_new_column(t, id, target, snaps);
                column.original.clone_from(original);
                if let Target::InsertStandard(_) = target {
                    column.cells.fill(Cell::Replace(None));
                }
                self.configs.tables[t].columns.push(column);
            }
            ConfigOp::DeleteColumn(id) => {
                let (t, c) = self
                    .configs
                    .find_column(id)
                    .ok_or_else(|| missing("column"))?;
                let column = self.configs.tables[t].columns.remove(c);
                if let Target::Theme(theme) = column.target
                    && let Ok(i) = self.config_table_index(&theme)
                {
                    self.configs.tables.remove(i);
                }
            }
            ConfigOp::SetCustomized(id, on) => {
                if *on {
                    self.configs.customized.insert(id.clone());
                } else {
                    self.configs.customized.remove(id);
                }
            }
            ConfigOp::SetTitle(id, title) => {
                let (t, c) = self
                    .configs
                    .find_column(id)
                    .ok_or_else(|| missing("column"))?;
                self.configs.tables[t].columns[c].title = Some(title.clone());
            }
            ConfigOp::SetCell { column, row, cell } => {
                let (t, c) = self
                    .configs
                    .find_column(column)
                    .ok_or_else(|| missing("column"))?;
                let before = self.configs.active.clone();
                let old = self.config_effective_all(&before);
                let tab = &mut self.configs.tables[t];
                let p = tab.row_pos(row).ok_or_else(|| missing("row"))?;
                if matches!(tab.columns[c].target, Target::Property(ROOT, _)) && t == 0 {
                    self.configs.property_edited = true;
                }
                self.configs.tables[t].columns[c].cells[p] = cell.clone();
                self.config_write_changed(&old, events)?;
            }
            ConfigOp::AddTheme { id, columns, ids } => {
                let positions = columns
                    .iter()
                    .map(|c| {
                        self.configs.tables[0]
                            .column_pos(c)
                            .ok_or_else(|| missing("column"))
                    })
                    .collect::<DesignResult<Vec<usize>>>()?;
                let name = self.configs.theme_table_name();
                self.configs
                    .make_theme(id, &name, &positions, &mut ids.iter().cloned())
                    .map_err(|_| DesignError::internal("the theme table could not be made"))?;
            }
            ConfigOp::Snap(s) => self.apply_snap(s)?,
            ConfigOp::Reference(r) => self.apply_reference(r, events)?,
            ConfigOp::Rules { rules, counter } => {
                self.configs.rules.clone_from(rules);
                self.configs.rules_counter = *counter;
            }
            ConfigOp::Statuses(s) => self.configs.statuses.clone_from(s),
            ConfigOp::AddBuiltin { kind, row, column } => {
                let (id, name) = kind
                    .builtin()
                    .ok_or_else(|| DesignError::internal("not a built-in table"))?;
                if self.configs.table(id).is_some() || self.configs.top().is_none() {
                    return Err(DesignError::internal("the built-in table cannot be made"));
                }
                let mut table = Table::new(id, name, *kind);
                table.rows.push(Row {
                    id: row.clone(),
                    name: format!("{} 1", super::table::THEME_ROW_BASE),
                    test: false,
                });
                self.configs.tables.push(table);
                let top = &mut self.configs.tables[0];
                let rows = top.rows.len();
                top.columns.push(Column {
                    id: column.clone(),
                    title: None,
                    target: Target::Theme(id.to_owned()),
                    cells: vec![Cell::Row(row.clone()); rows],
                    snaps: Vec::new(),
                    replaces: Vec::new(),
                    original: None,
                });
            }
            ConfigOp::ClearBuiltin(kind) => {
                let (id, _) = kind
                    .builtin()
                    .ok_or_else(|| DesignError::internal("not a built-in table"))?;
                let t = self.config_table_index(id)?;
                self.configs.remove_theme(t, false);
            }
            ConfigOp::RenameTheme(id, name) => {
                let t = self.config_table_index(id)?;
                self.configs.tables[t].name.clone_from(name);
            }
            ConfigOp::MoveColumns { columns, to, ids } => {
                let first = columns.first().ok_or_else(|| missing("column"))?;
                let (from, _) = self
                    .configs
                    .find_column(first)
                    .ok_or_else(|| missing("column"))?;
                let positions = columns
                    .iter()
                    .map(|c| {
                        self.configs.tables[from]
                            .column_pos(c)
                            .ok_or_else(|| missing("column"))
                    })
                    .collect::<DesignResult<Vec<usize>>>()?;
                let to = self.config_table_index(to)?;
                self.configs
                    .move_columns(from, &positions, to, &mut ids.iter().cloned())
                    .map_err(|_| DesignError::internal("the columns could not be moved"))?;
            }
            ConfigOp::DeleteTheme {
                table,
                delete_columns,
            } => {
                let t = self.config_table_index(table)?;
                self.configs.remove_theme(t, !delete_columns);
            }
        }
        Ok(())
    }

    /// Every column's target with the value that applies for a top-table row.
    fn config_effective_all(&self, row: &str) -> Vec<(Target, Option<Cell>)> {
        let mut out = Vec::new();
        for (t, table) in self.configs.tables.iter().enumerate() {
            for (c, column) in table.columns.iter().enumerate() {
                out.push((
                    column.target.clone(),
                    self.configs.effective(t, c, row).cloned(),
                ));
            }
        }
        out
    }

    /// Writes every column whose value for the active row differs from `old`.
    fn config_write_changed(
        &mut self,
        old: &[(Target, Option<Cell>)],
        events: &mut Vec<DesignEvent>,
    ) -> DesignResult<()> {
        let active = self.configs.active.clone();
        let now = self.config_effective_all(&active);
        let writes: Vec<(Target, Cell)> = now
            .into_iter()
            .filter_map(|(target, cell)| {
                let cell = cell?;
                let before = old
                    .iter()
                    .find(|(t, _)| *t == target)
                    .and_then(|(_, c)| c.as_ref());
                (before != Some(&cell)).then_some((target, cell))
            })
            .collect();
        self.configs.applying = true;
        let mut result = Ok(());
        for (target, cell) in writes {
            result = self.config_write(&target, &cell, events);
            if result.is_err() {
                break;
            }
        }
        self.configs.applying = false;
        result
    }
}
