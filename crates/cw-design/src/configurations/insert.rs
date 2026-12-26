//! Occurrences of configured designs and the insert columns (design-structure.md §17.4,
//! §17.7, §17.9).
//!
//! An occurrence that references a configured design shows one of its configurations:
//! the referenced component is the configured design's root component as that row makes
//! it. Every configuration in use is materialised locally from the design file into its
//! own referenced component; switching an occurrence to another configuration re-points
//! it to that component (made on first use) and drops a component no occurrence places
//! any more. An insert-standard-design column replaces a referenced standard design by
//! one of its replace designs the same way.
//!
//! What a file gives for a configuration is read when the edit is made and recorded in
//! the history, so replaying the history does not read the files again.

use std::path::Path;

use serde::{Deserialize, Serialize};

use super::api::{ConfigCellKey, ConfigColumnKey, ConfigTableKey};
use super::apply::ConfigOp;
use super::table::{Cell, ReplaceDesign, Target};
use crate::assembly::open_design_file;
use crate::components::{NewComponentKind, ROOT, next_cycle_color, strip_version_suffix};
use crate::design::Design;
use crate::document::random_guid;
use crate::error::{DesignError, DesignResult, api};
use crate::events::DesignEvent;
use crate::journal::{ComponentTree, Op, PasteMode};
use crate::state::State;
use crate::types::OccurrencePath;

/// A replace design of an insert-standard-design column.
#[derive(Clone, Debug, PartialEq, Eq, Hash)]
pub struct ReplaceDesignKey {
    pub(crate) column: ConfigColumnKey,
    pub(crate) id: String,
}

/// The reference operations of the history.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum ReferenceOp {
    /// Records what a design file gives for a configuration (`None`: the file as saved).
    Prepare {
        /// The file.
        path: String,
        /// The configuration row.
        row: Option<String>,
        /// The root component's content.
        tree: Box<ComponentTree>,
    },
    /// Marks a referenced component as showing a configuration.
    Row {
        /// The component.
        component: u64,
        /// The row id.
        row: String,
    },
    /// Re-points an occurrence to the component of a file and configuration.
    Switch {
        /// The occurrence.
        occurrence: u64,
        /// The file.
        path: String,
        /// The configuration row.
        row: Option<String>,
    },
    /// Adds a replace design to a column.
    AddReplace {
        /// The column.
        column: String,
        /// The replace design.
        replace: ReplaceDesign,
    },
    /// Deletes a replace design.
    DeleteReplace {
        /// The column.
        column: String,
        /// The replace design's id.
        id: String,
    },
}

impl State {
    /// The file a referenced component places.
    pub(crate) fn reference_path(&self, component: u64) -> Option<String> {
        match &self.components.get(&component)?.kind {
            NewComponentKind::Reference { path } => Some(path.clone()),
            _ => None,
        }
    }

    /// The component an occurrence path ends at.
    fn path_component(&self, path: &[u64]) -> Option<u64> {
        self.path_context(path)?;
        path.last()
            .and_then(|o| self.occurrences.get(o))
            .map(|o| o.component)
    }

    /// The model value of an insert target: the configuration the occurrence shows.
    pub(crate) fn insert_model_cell(&self, target: &Target) -> Option<Cell> {
        match target {
            Target::Insert(path) => {
                let c = self.path_component(path)?;
                self.configs
                    .reference_rows
                    .get(&c)
                    .map(|r| Cell::Row(plain_row(r).to_owned()))
            }
            Target::InsertStandard(path) => {
                let c = self.path_component(path)?;
                let file = self.reference_path(c)?;
                let column = self
                    .configs
                    .tables
                    .iter()
                    .find_map(|t| t.columns.iter().find(|c| c.target == *target))?;
                if column.original.as_deref() == Some(file.as_str()) {
                    return Some(Cell::Replace(None));
                }
                column
                    .replaces
                    .iter()
                    .find(|r| r.path == file)
                    .map(|r| Cell::Replace(Some(r.id.clone())))
            }
            _ => None,
        }
    }

    /// Writes an insert cell: switches the occurrence to the cell's configuration or
    /// replace design.
    pub(crate) fn insert_write(
        &mut self,
        target: &Target,
        cell: &Cell,
        events: &mut Vec<DesignEvent>,
    ) -> DesignResult<()> {
        let (path, file, row) = match (target, cell) {
            (Target::Insert(path), Cell::Row(row)) => {
                let Some(c) = self.path_component(path) else {
                    return Ok(());
                };
                let Some(file) = self.reference_path(c) else {
                    return Ok(());
                };
                (path.clone(), file, Some(row.clone()))
            }
            (Target::InsertStandard(path), Cell::Replace(r)) => {
                let Some(column) = self
                    .configs
                    .tables
                    .iter()
                    .find_map(|t| t.columns.iter().find(|c| c.target == *target))
                else {
                    return Ok(());
                };
                let file = match r {
                    None => column.original.clone(),
                    Some(id) => column
                        .replaces
                        .iter()
                        .find(|x| x.id == *id)
                        .map(|x| x.path.clone()),
                };
                let Some(file) = file else {
                    return Ok(());
                };
                (path.clone(), file, None)
            }
            _ => return Ok(()),
        };
        let Some(&occurrence) = path.last() else {
            return Ok(());
        };
        self.switch_reference(occurrence, &file, row.as_ref(), events)
    }

    pub(crate) fn apply_reference(
        &mut self,
        op: &ReferenceOp,
        events: &mut Vec<DesignEvent>,
    ) -> DesignResult<()> {
        let missing = || DesignError::internal("the column does not exist");
        match op {
            ReferenceOp::Prepare { path, row, tree } => {
                self.configs
                    .prepared
                    .insert((path.clone(), row.clone()), (**tree).clone());
            }
            ReferenceOp::Row { component, row } => {
                self.configs.reference_rows.insert(*component, row.clone());
            }
            ReferenceOp::Switch {
                occurrence,
                path,
                row,
            } => self.switch_reference(*occurrence, path, row.as_ref(), events)?,
            ReferenceOp::AddReplace { column, replace } => {
                let (t, c) = self.configs.find_column(column).ok_or_else(missing)?;
                self.configs.tables[t].columns[c]
                    .replaces
                    .push(replace.clone());
            }
            ReferenceOp::DeleteReplace { column, id } => {
                let (t, c) = self.configs.find_column(column).ok_or_else(missing)?;
                self.configs.tables[t].columns[c]
                    .replaces
                    .retain(|r| r.id != *id);
            }
        }
        Ok(())
    }

    /// Re-points an occurrence to the referenced component of a file and configuration,
    /// making it from the prepared content on first use, and removes the previous
    /// component when no occurrence places it any more.
    fn switch_reference(
        &mut self,
        occurrence: u64,
        path: &str,
        row: Option<&String>,
        events: &mut Vec<DesignEvent>,
    ) -> DesignResult<()> {
        let old = self
            .occurrences
            .get(&occurrence)
            .map(|o| o.component)
            .ok_or_else(|| DesignError::internal("switch of an unknown occurrence"))?;
        let same = |s: &Self, c: u64| {
            s.reference_path(c).as_deref() == Some(path) && s.configs.reference_rows.get(&c) == row
        };
        if same(self, old) {
            return Ok(());
        }
        let existing = self
            .components
            .keys()
            .copied()
            .find(|c| *c != old && same(self, *c) && self.component_live(*c));
        let component = if let Some(c) = existing {
            c
        } else {
            let tree = self
                .configs
                .prepared
                .get(&(path.to_owned(), row.cloned()))
                .cloned()
                .ok_or_else(|| DesignError::internal("the configuration was not prepared"))?;
            let c = self.alloc();
            self.new_component(
                c,
                tree.name.clone(),
                tree.id.clone(),
                tree.color,
                NewComponentKind::Reference {
                    path: path.to_owned(),
                },
            );
            if let Some(r) = row {
                self.configs.reference_rows.insert(c, r.clone());
            }
            self.write_contents(
                c,
                &tree,
                &PasteMode::Reference {
                    path: path.to_owned(),
                },
                events,
            )?;
            c
        };
        let instance = self.take_instance(component);
        if let Some(o) = self.occurrences.get_mut(&occurrence) {
            o.component = component;
            o.instance = instance;
            let parent = o.parent;
            self.touch(parent);
        }
        if old != ROOT && !self.occurrences.values().any(|o| o.component == old) {
            self.configs.reference_rows.remove(&old);
            self.release_component(old, events)?;
        }
        Ok(())
    }
}

/// The content a design file gives for a configuration (`None`: the file as saved).
pub(crate) fn materialise(file: &str, row: Option<&str>) -> DesignResult<ComponentTree> {
    let mut source = open_design_file(Path::new(file))
        .map_err(|e| DesignError::bad_call(format!("cannot read the design: {}", e.message())))?;
    if let Some(row) = row {
        // A custom configuration: the row id, then its overrides.
        let (row, custom) = match row.split_once(CUSTOM_SEP) {
            Some((r, c)) => (r, Some(c)),
            None => (row, None),
        };
        let top = source
            .configuration_top_table()
            .ok_or_else(|| DesignError::bad_call("the design is not a configured design"))?;
        let key = source
            .config_row_by_id(&top, row)?
            .ok_or_else(|| DesignError::bad_call("the row is not a configuration of the design"))?;
        source.activate_config_row(&key)?;
        if let Some(custom) = custom {
            let values: Vec<(String, String)> = serde_json::from_str(custom)
                .map_err(|_| DesignError::internal("the custom values do not decode"))?;
            for (column, value) in values {
                source.apply_custom_value(&top, &key, &column, &value)?;
            }
        }
    }
    let mut tree = source
        .state()
        .component_tree(ROOT, true, true, true, &mut |_| {
            (random_guid(), Some(next_cycle_color()))
        });
    tree.name = Path::new(file)
        .file_stem()
        .map(|s| strip_version_suffix(&s.to_string_lossy()).to_owned());
    Ok(tree)
}

/// Separates a row id from the overrides of a custom configuration in a reference key.
pub(crate) const CUSTOM_SEP: char = '\u{1f}';

/// The row id of a reference key (without custom overrides).
pub(crate) fn plain_row(key: &str) -> &str {
    key.split_once(CUSTOM_SEP).map_or(key, |(r, _)| r)
}

impl Design {
    /// Writes one custom value into a row: a parameter expression, `true` / `false` for
    /// yes/no columns, a row id for theme and insert columns, the text otherwise.
    fn apply_custom_value(
        &mut self,
        top: &ConfigTableKey,
        row: &super::api::ConfigRowKey,
        column: &str,
        value: &str,
    ) -> DesignResult<()> {
        use super::api::ColumnKind as K;
        let bad = || {
            DesignError::bad_call(format!(
                "the custom value of column {column} cannot be applied"
            ))
        };
        let col = self.config_column_by_id(top, column)?.ok_or_else(bad)?;
        let index = self.config_column_index(&col)?;
        let cell = self.config_row_cell(row, index)?;
        let flag = || match value {
            "true" | "True" | "1" => Ok(true),
            "false" | "False" | "0" => Ok(false),
            _ => Err(bad()),
        };
        match self.config_column_kind(&col)? {
            K::Parameter => self.set_config_cell_expression(&cell, value),
            K::Suppress => self.set_config_cell_is_suppressed(&cell, flag()?),
            K::Visibility => self.set_config_cell_is_visible(&cell, flag()?),
            K::FeatureAspect => match flag() {
                Ok(b) => self.set_config_cell_aspect_bool(&cell, b),
                Err(_) => self.set_config_cell_text_value(&cell, value),
            },
            K::Property => self.set_config_cell_property(&cell, value),
            K::Insert => self.set_config_cell_insert_row(&cell, value),
            K::Theme => {
                let theme = self.config_column_referenced_table(&col)?;
                let r = self.config_row_by_id(&theme, value)?.ok_or_else(bad)?;
                self.set_config_cell_theme_row(&cell, &r)
            }
            _ => Err(bad()),
        }
        .map_err(|_| bad())?;
        Ok(())
    }

    /// `Occurrence.switchToCustomConfiguration(newRow, customValues)`: shows a
    /// configuration of the same configured design with column overrides.
    ///
    /// # Errors
    /// Code 3 for an occurrence that is not a configuration, a row of another design or
    /// an override that cannot be applied.
    pub fn switch_to_custom_configuration(
        &mut self,
        occurrence: &OccurrencePath,
        row: &str,
        values: &super::limit::CustomConfigurationValues,
    ) -> DesignResult<bool> {
        api(|| {
            let (path, c, file) = self.reference_occurrence(occurrence)?;
            if !self.configs().reference_rows.contains_key(&c) || !Self::file_has_row(&file, row)? {
                return Err(DesignError::bad_call(
                    "the row must be from the configured design the occurrence shows",
                ));
            }
            let overrides: Vec<(String, String)> = values
                .values()
                .iter()
                .map(|(k, v)| (k.clone(), v.clone()))
                .collect();
            let key = if overrides.is_empty() {
                row.to_owned()
            } else {
                format!(
                    "{row}{CUSTOM_SEP}{}",
                    serde_json::to_string(&overrides)
                        .map_err(|_| DesignError::internal("encode"))?
                )
            };
            let mut ops = Vec::new();
            if !self
                .configs()
                .prepared
                .contains_key(&(file.clone(), Some(key.clone())))
            {
                ops.push(Op::Config(ConfigOp::Reference(ReferenceOp::Prepare {
                    path: file.clone(),
                    row: Some(key.clone()),
                    tree: Box::new(materialise(&file, Some(&key))?),
                })));
            }
            ops.push(Op::Config(ConfigOp::Reference(ReferenceOp::Switch {
                occurrence: path[path.len() - 1],
                path: file,
                row: Some(key),
            })));
            self.commit("change configuration", true, ops)?;
            Ok(true)
        })
    }

    /// The history steps that record, for every insert column, what each file and
    /// configuration its cells name gives, when not recorded yet.
    pub(crate) fn prepare_references(&self, op: Option<&ConfigOp>) -> DesignResult<Vec<Op>> {
        let mut wanted: Vec<(String, Option<String>)> = Vec::new();
        // What every referenced configured design shows now, so it can be shown again.
        for (c, r) in &self.configs().reference_rows {
            if let Some(file) = self.state().reference_path(*c) {
                wanted.push((file, Some(r.clone())));
            }
        }
        // The configuration a cell edit is about to name.
        if let Some(ConfigOp::SetCell {
            column,
            cell: Cell::Row(r),
            ..
        }) = op
            && let Some((t, c)) = self.configs().find_column(column)
            && let Target::Insert(path) = &self.configs().tables[t].columns[c].target
            && let Some(file) = path
                .last()
                .and_then(|o| self.state().occurrences.get(o))
                .and_then(|o| self.state().reference_path(o.component))
        {
            wanted.push((file, Some(r.clone())));
        }
        for table in &self.configs().tables {
            for col in &table.columns {
                match &col.target {
                    Target::Insert(path) => {
                        let Some(file) = path
                            .last()
                            .and_then(|o| self.state().occurrences.get(o))
                            .and_then(|o| self.state().reference_path(o.component))
                        else {
                            continue;
                        };
                        for cell in &col.cells {
                            if let Cell::Row(r) = cell {
                                wanted.push((file.clone(), Some(r.clone())));
                            }
                        }
                    }
                    Target::InsertStandard(_) => {
                        if let Some(o) = &col.original {
                            wanted.push((o.clone(), None));
                        }
                        for r in &col.replaces {
                            wanted.push((r.path.clone(), None));
                        }
                    }
                    _ => {}
                }
            }
        }
        let mut ops = Vec::new();
        for (file, row) in wanted {
            let key = (file.clone(), row.clone());
            if self.configs().prepared.contains_key(&key)
                || ops.iter().any(|o| matches!(o, Op::Config(ConfigOp::Reference(ReferenceOp::Prepare { path, row: r, .. })) if *path == key.0 && *r == key.1))
            {
                continue;
            }
            let tree = materialise(&file, row.as_deref())?;
            ops.push(Op::Config(ConfigOp::Reference(ReferenceOp::Prepare {
                path: file,
                row,
                tree: Box::new(tree),
            })));
        }
        Ok(ops)
    }

    fn reference_occurrence(
        &self,
        occurrence: &OccurrencePath,
    ) -> DesignResult<(Vec<u64>, u64, String)> {
        let path = self.path_indices(occurrence)?;
        let c = self.state().occurrences[&path[path.len() - 1]].component;
        let file = self
            .state()
            .reference_path(c)
            .ok_or_else(|| DesignError::bad_call("the occurrence does not reference a design"))?;
        Ok((path, c, file))
    }

    /// `Occurrence.isConfiguration`.
    ///
    /// # Errors
    /// As [`Design::path_indices`].
    pub fn occurrence_is_configuration(&self, occurrence: &OccurrencePath) -> DesignResult<bool> {
        api(|| {
            let path = self.path_indices(occurrence)?;
            let c = self.state().occurrences[&path[path.len() - 1]].component;
            Ok(self.configs().reference_rows.contains_key(&c))
        })
    }

    /// `Occurrence.configurationRow`: the id of the row the occurrence shows (`None`
    /// when it is not a configuration).
    ///
    /// # Errors
    /// As [`Design::path_indices`].
    pub fn occurrence_configuration_row(
        &self,
        occurrence: &OccurrencePath,
    ) -> DesignResult<Option<String>> {
        api(|| {
            let path = self.path_indices(occurrence)?;
            let c = self.state().occurrences[&path[path.len() - 1]].component;
            Ok(self
                .configs()
                .reference_rows
                .get(&c)
                .map(|r| plain_row(r).to_owned()))
        })
    }

    /// `Occurrence.configuredDataFile`: the configured design file (`None` when the
    /// occurrence is not a configuration).
    ///
    /// # Errors
    /// As [`Design::path_indices`].
    pub fn occurrence_configured_file(
        &self,
        occurrence: &OccurrencePath,
    ) -> DesignResult<Option<String>> {
        api(|| {
            let path = self.path_indices(occurrence)?;
            let c = self.state().occurrences[&path[path.len() - 1]].component;
            Ok(if self.configs().reference_rows.contains_key(&c) {
                self.state().reference_path(c)
            } else {
                None
            })
        })
    }

    /// Whether a row id is a configuration of a configured design file.
    fn file_has_row(file: &str, row: &str) -> DesignResult<bool> {
        let source = open_design_file(Path::new(file)).map_err(|e| {
            DesignError::bad_call(format!("cannot read the design: {}", e.message()))
        })?;
        let Some(top) = source.configuration_top_table() else {
            return Ok(false);
        };
        Ok(!row.is_empty() && source.config_row_by_id(&top, row)?.is_some())
    }

    /// `Occurrence.switchConfiguration(row)`: shows another configuration of the same
    /// configured design.
    ///
    /// # Errors
    /// Code 3 for an occurrence that is not a configuration or a row of another design.
    pub fn switch_configuration(
        &mut self,
        occurrence: &OccurrencePath,
        row: &str,
    ) -> DesignResult<bool> {
        api(|| {
            let (path, c, file) = self.reference_occurrence(occurrence)?;
            if !self.configs().reference_rows.contains_key(&c) {
                return Err(DesignError::bad_call(
                    "the occurrence is not a configuration",
                ));
            }
            if !Self::file_has_row(&file, row)? {
                return Err(DesignError::bad_call("the row belongs to another design"));
            }
            if self.configs().reference_rows.get(&c).map(String::as_str) == Some(row) {
                return Ok(true);
            }
            let key = (file.clone(), Some(row.to_owned()));
            let mut ops = Vec::new();
            if !self.configs().prepared.contains_key(&key) {
                ops.push(Op::Config(ConfigOp::Reference(ReferenceOp::Prepare {
                    path: file.clone(),
                    row: Some(row.to_owned()),
                    tree: Box::new(materialise(&file, Some(row))?),
                })));
            }
            ops.push(Op::Config(ConfigOp::Reference(ReferenceOp::Switch {
                occurrence: path[path.len() - 1],
                path: file,
                row: Some(row.to_owned()),
            })));
            self.commit("change configuration", true, ops)?;
            Ok(true)
        })
    }

    /// `ConfigurationColumns.addInsertColumn(occurrence)`: an occurrence showing a
    /// configuration of a configured design.
    ///
    /// # Errors
    /// Code 3 for any other occurrence; code 4 for a deleted table.
    pub fn add_config_insert_column(
        &mut self,
        k: &ConfigTableKey,
        occurrence: &OccurrencePath,
    ) -> DesignResult<ConfigColumnKey> {
        api(|| {
            let (path, c, _) = self.reference_occurrence(occurrence)?;
            if !self.configs().reference_rows.contains_key(&c) {
                return Err(DesignError::bad_call(
                    "the occurrence is not a configuration",
                ));
            }
            self.add_config_column_with(k, Target::Insert(path), None)
        })
    }

    /// `ConfigurationColumns.addInsertStandardDesignColumn(occurrence)`: an occurrence
    /// referencing a standard design; its cells start on the original design.
    ///
    /// # Errors
    /// Code 3 for an occurrence that does not reference a design or references a
    /// configured one; code 4 for a deleted table.
    pub fn add_config_insert_standard_column(
        &mut self,
        k: &ConfigTableKey,
        occurrence: &OccurrencePath,
    ) -> DesignResult<ConfigColumnKey> {
        api(|| {
            let (path, c, file) = self.reference_occurrence(occurrence)?;
            if self.configs().reference_rows.contains_key(&c) {
                return Err(DesignError::bad_call(
                    "the occurrence references a configured design",
                ));
            }
            self.add_config_column_with(k, Target::InsertStandard(path), Some(file))
        })
    }

    /// The occurrence of an insert column.
    ///
    /// # Errors
    /// Code 3 for another kind of column; code 4 for a deleted column.
    pub fn config_column_occurrence(&self, k: &ConfigColumnKey) -> DesignResult<OccurrencePath> {
        api(|| {
            let (t, c) = self.config_column(k)?;
            match &t.columns[c].target {
                Target::Insert(p)
                | Target::InsertStandard(p)
                | Target::Visibility(super::table::VisTarget::Occurrence(p)) => {
                    Ok(OccurrencePath {
                        design: self.state().uid,
                        path: p.clone(),
                    })
                }
                _ => Err(DesignError::bad_call("not an occurrence column")),
            }
        })
    }

    /// `ConfigurationInsertCell.row`: the id of the configuration of the referenced
    /// design.
    ///
    /// # Errors
    /// Code 3 for another kind of cell; code 4 for a deleted row or column.
    pub fn config_cell_insert_row(&self, k: &ConfigCellKey) -> DesignResult<String> {
        api(|| {
            let (t, c) = self.config_column(&k.column)?;
            let p = t
                .row_pos(&k.row)
                .ok_or_else(|| DesignError::deleted("the row was deleted"))?;
            match (&t.columns[c].target, &t.columns[c].cells[p]) {
                (Target::Insert(_), Cell::Row(r)) => Ok(r.clone()),
                _ => Err(DesignError::bad_call("not an insert cell")),
            }
        })
    }

    /// `ConfigurationInsertCell.row` setter: a configuration of the referenced design.
    ///
    /// # Errors
    /// Code 3 for a row of another design or another kind of cell; code 4 for a deleted
    /// row or column.
    pub fn set_config_cell_insert_row(
        &mut self,
        k: &ConfigCellKey,
        row: &str,
    ) -> DesignResult<bool> {
        api(|| {
            self.config_cell_insert_row(k)?;
            let (t, c) = self.config_column(&k.column)?;
            let Target::Insert(path) = t.columns[c].target.clone() else {
                return Err(DesignError::bad_call("not an insert cell"));
            };
            let file = path
                .last()
                .and_then(|o| self.state().occurrences.get(o))
                .and_then(|o| self.state().reference_path(o.component))
                .ok_or_else(|| {
                    DesignError::bad_call("the occurrence no longer references a design")
                })?;
            if !Self::file_has_row(&file, row)? {
                return Err(DesignError::bad_call("the row belongs to another design"));
            }
            self.set_config_cell(k, Cell::Row(row.to_owned()))
        })
    }

    fn replace_column(&self, k: &ConfigColumnKey) -> DesignResult<Vec<ReplaceDesign>> {
        let (t, c) = self.config_column(k)?;
        match t.columns[c].target {
            Target::InsertStandard(_) => Ok(t.columns[c].replaces.clone()),
            _ => Err(DesignError::bad_call(
                "not an insert-standard-design column",
            )),
        }
    }

    fn replace_record(&self, k: &ReplaceDesignKey) -> DesignResult<ReplaceDesign> {
        self.replace_column(&k.column)?
            .into_iter()
            .find(|r| r.id == k.id)
            .ok_or_else(|| DesignError::deleted("the replace design was deleted"))
    }

    /// `ConfigurationInsertStandardDesignColumn.replaceDesigns`.
    ///
    /// # Errors
    /// Code 3 for another kind of column; code 4 for a deleted column.
    pub fn config_replace_designs(
        &self,
        k: &ConfigColumnKey,
    ) -> DesignResult<Vec<ReplaceDesignKey>> {
        api(|| {
            Ok(self
                .replace_column(k)?
                .into_iter()
                .map(|r| ReplaceDesignKey {
                    column: k.clone(),
                    id: r.id,
                })
                .collect())
        })
    }

    /// `ConfigurationReplaceDesigns.itemById(id)`: `None` when no replace design of the
    /// column has the id.
    ///
    /// # Errors
    /// Code 3 for an empty id or another kind of column; code 4 for a deleted column.
    pub fn config_replace_design_by_id(
        &self,
        k: &ConfigColumnKey,
        id: &str,
    ) -> DesignResult<Option<ReplaceDesignKey>> {
        api(|| {
            if id.is_empty() {
                return Err(DesignError::bad_call("the id is empty"));
            }
            Ok(self
                .replace_column(k)?
                .into_iter()
                .find(|r| r.id == id)
                .map(|r| ReplaceDesignKey {
                    column: k.clone(),
                    id: r.id,
                }))
        })
    }

    /// `ConfigurationReplaceDesigns.add(name, dataFile)`: a standard design file; an
    /// empty name takes the file's name.
    ///
    /// # Errors
    /// Code 3 for a file that cannot be read as a design, a configured design, a file
    /// the column already offers (or places originally), or another kind of column.
    pub fn add_config_replace_design(
        &mut self,
        k: &ConfigColumnKey,
        name: &str,
        file: &Path,
    ) -> DesignResult<ReplaceDesignKey> {
        api(|| {
            let replaces = self.replace_column(k)?;
            let (t, c) = self.config_column(k)?;
            let original = t.columns[c].original.clone();
            let path = file.to_string_lossy().into_owned();
            if replaces.iter().any(|r| r.path == path) || original.as_deref() == Some(path.as_str())
            {
                return Err(DesignError::bad_call(
                    "the column already offers that design",
                ));
            }
            let source = open_design_file(file).map_err(|e| {
                DesignError::bad_call(format!("cannot read the design: {}", e.message()))
            })?;
            if source.configuration_top_table().is_some() {
                return Err(DesignError::bad_call(
                    "a replace design must be a standard design",
                ));
            }
            let name = if name.is_empty() {
                file.file_stem()
                    .map(|s| strip_version_suffix(&s.to_string_lossy()).to_owned())
                    .unwrap_or_default()
            } else {
                name.to_owned()
            };
            let id = random_guid();
            self.commit_config_ops(
                "add replace design",
                vec![Op::Config(ConfigOp::Reference(ReferenceOp::AddReplace {
                    column: k.id.clone(),
                    replace: ReplaceDesign {
                        id: id.clone(),
                        name,
                        path,
                    },
                }))],
            )?;
            Ok(ReplaceDesignKey {
                column: k.clone(),
                id,
            })
        })
    }

    /// `ConfigurationReplaceDesign.name`.
    ///
    /// # Errors
    /// Code 4 for a deleted replace design.
    pub fn config_replace_design_name(&self, k: &ReplaceDesignKey) -> DesignResult<String> {
        api(|| Ok(self.replace_record(k)?.name))
    }

    /// `ConfigurationReplaceDesign.dataFile`.
    ///
    /// # Errors
    /// Code 4 for a deleted replace design.
    pub fn config_replace_design_file(&self, k: &ReplaceDesignKey) -> DesignResult<String> {
        api(|| Ok(self.replace_record(k)?.path))
    }

    /// `ConfigurationReplaceDesign.id`.
    ///
    /// # Errors
    /// Code 4 for a deleted replace design.
    pub fn config_replace_design_id(&self, k: &ReplaceDesignKey) -> DesignResult<String> {
        api(|| Ok(self.replace_record(k)?.id))
    }

    /// `ConfigurationReplaceDesign.deleteMe()`.
    ///
    /// # Errors
    /// Code 3 while a row's cell uses it; code 4 for a deleted replace design.
    pub fn delete_config_replace_design(&mut self, k: &ReplaceDesignKey) -> DesignResult<bool> {
        api(|| {
            self.replace_record(k)?;
            let (t, c) = self.config_column(&k.column)?;
            if t.columns[c]
                .cells
                .contains(&Cell::Replace(Some(k.id.clone())))
            {
                return Err(DesignError::bad_call(
                    "a configuration uses the replace design",
                ));
            }
            self.commit_config_ops(
                "delete replace design",
                vec![Op::Config(ConfigOp::Reference(
                    ReferenceOp::DeleteReplace {
                        column: k.column.id.clone(),
                        id: k.id.clone(),
                    },
                ))],
            )?;
            Ok(true)
        })
    }

    /// `ConfigurationInsertStandardDesignCell.replaceDesign` (`None`: the original
    /// design).
    ///
    /// # Errors
    /// Code 3 for another kind of cell; code 4 for a deleted row or column.
    pub fn config_cell_replace_design(
        &self,
        k: &ConfigCellKey,
    ) -> DesignResult<Option<ReplaceDesignKey>> {
        api(|| {
            let (t, c) = self.config_column(&k.column)?;
            let p = t
                .row_pos(&k.row)
                .ok_or_else(|| DesignError::deleted("the row was deleted"))?;
            match &t.columns[c].cells[p] {
                Cell::Replace(r) => Ok(r.as_ref().map(|id| ReplaceDesignKey {
                    column: k.column.clone(),
                    id: id.clone(),
                })),
                _ => Err(DesignError::bad_call("not an insert-standard-design cell")),
            }
        })
    }

    /// `ConfigurationInsertStandardDesignCell.replaceDesign` setter: a replace design of
    /// the cell's column, or `None` for the original design.
    ///
    /// # Errors
    /// Code 3 for a replace design of another column or another kind of cell; code 4
    /// for a deleted row, column or replace design.
    pub fn set_config_cell_replace_design(
        &mut self,
        k: &ConfigCellKey,
        replace: Option<&ReplaceDesignKey>,
    ) -> DesignResult<bool> {
        api(|| {
            self.config_cell_replace_design(k)?;
            if let Some(r) = replace {
                if r.column != k.column {
                    return Err(DesignError::bad_call(
                        "the replace design belongs to another column",
                    ));
                }
                self.replace_record(r)?;
            }
            self.set_config_cell(k, Cell::Replace(replace.map(|r| r.id.clone())))
        })
    }
}
