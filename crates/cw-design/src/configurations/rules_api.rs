//! The configuration rules of a design (design-structure.md §18): the rules manager
//! members, the statuses, and the rule run that follows every change of a configured
//! design that has rules.

use std::path::Path;

use super::apply::ConfigOp;
use super::rules::engine::{Aspect, AspectValue, RowData, RuleStatus, StatusSeverity, run_row};
use super::rules::manager::{
    ColumnCatalog, ColumnLeaf, ModifyInput, RulesFatal, RulesIssue, RulesResult, RulesWorkspace,
};
use super::rules::model::Rule;
use super::table::{Cell, Target};
use crate::assembly::open_design_file;
use crate::design::Design;
use crate::error::{DesignError, DesignResult, api};
use crate::journal::{Op, ParamEdit};
use crate::params::ParamStore;

/// `ConfigurationRuleStatusesResult`.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct RuleStatusesResult {
    /// The statuses (no guaranteed order).
    pub statuses: Vec<RuleStatus>,
    /// The number of errors.
    pub error_count: usize,
    /// The number of warnings.
    pub warning_count: usize,
    /// The number of information statuses.
    pub info_count: usize,
}

impl RuleStatusesResult {
    fn of(statuses: Vec<RuleStatus>) -> Self {
        let count = |s: StatusSeverity| statuses.iter().filter(|x| x.severity == s).count();
        Self {
            error_count: count(StatusSeverity::Error),
            warning_count: count(StatusSeverity::Warning),
            info_count: count(StatusSeverity::Information),
            statuses,
        }
    }
}

/// The top-table columns, for the rule validator.
struct Catalog<'a>(&'a Design);

impl ColumnCatalog for Catalog<'_> {
    fn column_leaf(&self, column_id: &str) -> Option<ColumnLeaf> {
        let d = self.0;
        let col = d
            .configs()
            .top()?
            .columns
            .iter()
            .find(|c| c.id == column_id)?;
        let first = col.cells.first();
        let options = d.rule_options(col).map(|o| {
            o.into_iter()
                .filter_map(|v| match v {
                    AspectValue::Text(t) => Some(t),
                    _ => None,
                })
                .collect()
        });
        if let Some(options) = options {
            return Some(ColumnLeaf::Dropdown(options));
        }
        match (&col.target, first) {
            (Target::Parameter(i), _) => Some(
                if d.params().param(*i).is_some_and(crate::params::is_text) {
                    ColumnLeaf::Text
                } else {
                    ColumnLeaf::Number
                },
            ),
            (Target::Suppress(_) | Target::Visibility(_), _)
            | (Target::Aspect(..), Some(Cell::Bool(_))) => Some(ColumnLeaf::Boolean),
            (Target::Aspect(..), Some(Cell::Text(_))) => Some(ColumnLeaf::Text),
            _ => None,
        }
    }

    fn has_column(&self, column_id: &str) -> bool {
        self.0
            .configs()
            .top()
            .is_some_and(|t| t.columns.iter().any(|c| c.id == column_id))
    }
}

fn probe(params: &ParamStore, i: u64, edit: ParamEdit) -> Option<ParamStore> {
    let mut p = params.clone();
    p.modify(&[(i, edit)]).ok()?;
    Some(p)
}

fn probe_text(p: &ParamStore, i: u64) -> Option<String> {
    let id = p.record(i)?.table_id;
    p.table().text_value(id).ok().map(str::to_owned)
}

/// The configuration ids a configured design file offers.
fn file_rows(file: &str) -> Option<Vec<String>> {
    let source = open_design_file(Path::new(file)).ok()?;
    let top = source.configuration_top_table()?;
    let rows = source.config_rows(&top).ok()?;
    Some(
        rows.iter()
            .filter_map(|r| source.config_row_id(r).ok())
            .collect(),
    )
}

fn fatal(e: &RulesFatal) -> DesignError {
    DesignError::bad_call(e.message())
}

impl Design {
    fn rules_workspace(&self) -> RulesWorkspace {
        let c = self.configs();
        RulesWorkspace {
            rules: c.rules.iter().filter_map(|j| Rule::from_json(j)).collect(),
            counter: c.rules_counter,
        }
    }

    fn rules_guard(&self) -> DesignResult<()> {
        if self.is_configured_design() {
            Ok(())
        } else {
            Err(DesignError::bad_call(
                "the design is not a configured design",
            ))
        }
    }

    fn store_rules(&mut self, before: &RulesWorkspace, after: &RulesWorkspace) -> DesignResult<()> {
        if before == after {
            return Ok(());
        }
        self.commit(
            "modify rules",
            true,
            vec![Op::Config(ConfigOp::Rules {
                rules: after.rules.iter().map(Rule::to_json).collect(),
                counter: after.counter,
            })],
        )
    }

    /// Removes the rules data (rules and statuses) from the design, as a step that cannot
    /// be undone: what a Save As without the rules does to the open document.
    pub(crate) fn drop_config_rules(&mut self) -> DesignResult<()> {
        let c = self.configs();
        if c.rules.is_empty() && c.statuses.is_empty() {
            return Ok(());
        }
        let counter = c.rules_counter;
        self.commit(
            "drop rules",
            false,
            vec![
                Op::Config(ConfigOp::Rules {
                    rules: Vec::new(),
                    counter,
                }),
                Op::Config(ConfigOp::Statuses(Vec::new())),
            ],
        )
    }

    /// `Design.configurationRulesManager` is available: the design is configured.
    #[must_use]
    pub fn has_configuration_rules_manager(&self) -> bool {
        self.is_configured_design()
    }

    /// `ConfigurationRulesManager.getRules()`.
    ///
    /// # Errors
    /// Code 3 when the design is not configured.
    pub fn get_config_rules(&self) -> DesignResult<RulesResult> {
        api(|| {
            self.rules_guard()?;
            Ok(self.rules_workspace().get_rules())
        })
    }

    /// `ConfigurationRulesManager.itemById(id)`.
    ///
    /// # Errors
    /// Code 3 when the design is not configured, or the id is empty or names no rule.
    pub fn config_rule_by_id(&self, id: &str) -> DesignResult<Rule> {
        api(|| {
            self.rules_guard()?;
            self.rules_workspace().item_by_id(id).map_err(|e| fatal(&e))
        })
    }

    /// `ConfigurationRulesManager.itemByIds(ids)`: an empty list gives every rule; unknown
    /// ids are `RULE_NOT_FOUND` issues.
    ///
    /// # Errors
    /// Code 3 when the design is not configured.
    pub fn config_rules_by_ids(&self, ids: &[String]) -> DesignResult<RulesResult> {
        api(|| {
            self.rules_guard()?;
            Ok(self.rules_workspace().item_by_ids(ids))
        })
    }

    /// `ConfigurationRulesManager.modifyRules(input)`: deletes, then the reorder, then
    /// adds and updates, as one undoable step; the rules then run on every configuration.
    ///
    /// # Errors
    /// Code 3 when the design is not configured or on a fatal error (nothing changes).
    pub fn modify_config_rules(&mut self, input: &ModifyInput) -> DesignResult<RulesResult> {
        api(|| {
            self.rules_guard()?;
            let before = self.rules_workspace();
            let mut ws = before.clone();
            let result = ws.modify(input, &Catalog(self)).map_err(|e| fatal(&e))?;
            self.store_rules(&before, &ws)?;
            Ok(result)
        })
    }

    /// `ConfigurationRulesManager.addRule(name)`: one new active rule with an empty body.
    ///
    /// # Errors
    /// Code 3 when the design is not configured or the name is empty.
    pub fn add_config_rule(&mut self, name: &str) -> DesignResult<(Rule, Vec<RulesIssue>)> {
        api(|| {
            self.rules_guard()?;
            if name.is_empty() {
                return Err(DesignError::bad_call("the rule name is empty"));
            }
            let before = self.rules_workspace();
            let mut ws = before.clone();
            let r = ws.add_rule(name, &Catalog(self)).map_err(|e| fatal(&e))?;
            self.store_rules(&before, &ws)?;
            Ok(r)
        })
    }

    /// `ConfigurationRulesManager.deleteRule(id)`: false when no rule has the id.
    ///
    /// # Errors
    /// Code 3 when the design is not configured or the id is empty.
    pub fn delete_config_rule(&mut self, id: &str) -> DesignResult<bool> {
        api(|| {
            self.rules_guard()?;
            if id.is_empty() {
                return Err(DesignError::bad_call("the rule id is empty"));
            }
            let before = self.rules_workspace();
            let mut ws = before.clone();
            let deleted = ws.delete_rule(id);
            self.store_rules(&before, &ws)?;
            Ok(deleted)
        })
    }

    /// `ConfigurationRulesManager.getStatuses()`: every status of the last run.
    ///
    /// # Errors
    /// Code 3 when the design is not configured.
    pub fn config_rule_statuses(&self) -> DesignResult<RuleStatusesResult> {
        api(|| {
            self.rules_guard()?;
            Ok(RuleStatusesResult::of(self.configs().statuses.clone()))
        })
    }

    /// `getStatusesByRuleId(ruleId)`: `None` when no active rule has the id.
    ///
    /// # Errors
    /// Code 3 when the design is not configured or the id is empty.
    pub fn config_rule_statuses_by_rule(
        &self,
        rule_id: &str,
    ) -> DesignResult<Option<RuleStatusesResult>> {
        api(|| {
            self.rules_guard()?;
            if rule_id.is_empty() {
                return Err(DesignError::bad_call("the rule id is empty"));
            }
            if !self
                .rules_workspace()
                .rule(rule_id)
                .is_some_and(|r| r.is_active)
            {
                return Ok(None);
            }
            Ok(Some(RuleStatusesResult::of(
                self.configs()
                    .statuses
                    .iter()
                    .filter(|s| s.rule_id == rule_id)
                    .cloned()
                    .collect(),
            )))
        })
    }

    /// `getStatusesByConfigurationId(configurationId)`: `None` when the id is not a row
    /// of the top table; rule-wide statuses are included.
    ///
    /// # Errors
    /// Code 3 when the design is not configured or the id is empty.
    pub fn config_rule_statuses_by_configuration(
        &self,
        configuration_id: &str,
    ) -> DesignResult<Option<RuleStatusesResult>> {
        api(|| {
            self.rules_guard()?;
            if configuration_id.is_empty() {
                return Err(DesignError::bad_call("the configuration id is empty"));
            }
            let known = self
                .configs()
                .top()
                .is_some_and(|t| t.visible().any(|r| r.id == configuration_id));
            if !known {
                return Ok(None);
            }
            Ok(Some(RuleStatusesResult::of(
                self.configs()
                    .statuses
                    .iter()
                    .filter(|s| {
                        s.configuration_id == configuration_id || s.configuration_id.is_empty()
                    })
                    .cloned()
                    .collect(),
            )))
        })
    }

    /// The option keys of an option column (`None` for other columns).
    pub(crate) fn rule_options(&self, column: &super::table::Column) -> Option<Vec<AspectValue>> {
        let text = |v: Vec<String>| v.into_iter().map(AspectValue::Text).collect();
        match &column.target {
            Target::Theme(t) => self
                .configs()
                .table(t)
                .map(|t| text(t.visible().map(|r| r.id.clone()).collect())),
            Target::Insert(path) => {
                let state = self.state();
                let c = state.occurrences.get(path.last()?)?.component;
                file_rows(&state.reference_path(c)?).map(text)
            }
            Target::InsertStandard(_) => {
                let mut keys = vec![String::new()];
                keys.extend(column.replaces.iter().map(|r| r.id.clone()));
                Some(text(keys))
            }
            Target::Aspect(..) if !column.snaps.is_empty() => {
                Some(text(column.snaps.iter().map(|s| s.id.clone()).collect()))
            }
            _ => None,
        }
    }

    /// A cell as the rules see it. Property and appearance, material and rule columns
    /// are not part of the rules input (`None`).
    fn rule_aspect(&self, column: &super::table::Column, cell: &Cell) -> Option<Aspect> {
        let value = match (&column.target, cell) {
            (Target::Property(..) | Target::Appearance(_) | Target::Material(_), _)
            | (Target::PlasticRule(_) | Target::SheetMetalRule(_), _) => return None,
            (Target::Parameter(i), Cell::Expression(e)) => {
                let p = probe(self.params(), *i, ParamEdit::Expression(e.clone()))?;
                if p.param(*i).is_some_and(crate::params::is_text) {
                    AspectValue::Text(probe_text(&p, *i)?)
                } else {
                    AspectValue::Number(p.value(*i)?)
                }
            }
            // Suppression cells store isSuppressed; rules see presence.
            (Target::Suppress(_), Cell::Bool(s)) => AspectValue::Bool(!s),
            (_, Cell::Bool(b)) => AspectValue::Bool(*b),
            (_, Cell::Text(t)) => AspectValue::Text(t.clone()),
            (_, Cell::Row(r) | Cell::Snap(r)) => AspectValue::Text(r.clone()),
            (_, Cell::Replace(r)) => AspectValue::Text(r.clone().unwrap_or_default()),
            _ => return None,
        };
        Some(match self.rule_options(column) {
            Some(options) => Aspect::options(value, options),
            None => Aspect::of(value),
        })
    }

    /// The cell a rule result writes.
    fn rule_cell_of(&self, target: &Target, value: &AspectValue) -> Option<Cell> {
        Some(match (target, value) {
            (Target::Parameter(i), AspectValue::Number(v)) => {
                let p = probe(self.params(), *i, ParamEdit::Value(*v))?;
                Cell::Expression(p.param(*i)?.expression().to_owned())
            }
            (Target::Parameter(i), AspectValue::Text(t)) => {
                let p = probe(self.params(), *i, ParamEdit::Text(t.clone()))?;
                Cell::Expression(p.param(*i)?.expression().to_owned())
            }
            (Target::Suppress(_), AspectValue::Bool(b)) => Cell::Bool(!b),
            (_, AspectValue::Bool(b)) => Cell::Bool(*b),
            (Target::Theme(_) | Target::Insert(_), AspectValue::Text(k)) => Cell::Row(k.clone()),
            (Target::InsertStandard(_), AspectValue::Text(k)) => {
                Cell::Replace((!k.is_empty()).then(|| k.clone()))
            }
            (Target::Aspect(..), AspectValue::Text(k)) => Cell::Snap(k.clone()),
            _ => return None,
        })
    }

    /// The history steps that bring the table in line with the rules: the cells the
    /// rules change on every configuration, and the new statuses. Empty when nothing
    /// changes.
    pub(crate) fn rules_follow_up(&self) -> Vec<Op> {
        let configs = self.configs();
        let Some(top) = configs.top() else {
            return Vec::new();
        };
        if configs.rules.is_empty() && configs.statuses.is_empty() {
            return Vec::new();
        }
        let rules = self.rules_workspace().rules;
        let mut ops = Vec::new();
        let mut statuses = Vec::new();
        for (p, row) in top.rows.iter().enumerate() {
            if row.test {
                continue;
            }
            let mut input = RowData::new();
            for col in &top.columns {
                if let Some(a) = col.cells.get(p).and_then(|c| self.rule_aspect(col, c)) {
                    input.insert(col.id.clone(), a);
                }
            }
            let outcome = run_row(&rules, &row.id, &input);
            statuses.extend(outcome.statuses);
            for col in &top.columns {
                let Some(new) = outcome.changed.get(&col.id).and_then(|a| a.value.as_ref()) else {
                    continue;
                };
                if input.get(&col.id).and_then(|a| a.value.as_ref()) == Some(new) {
                    continue;
                }
                if let Some(cell) = self.rule_cell_of(&col.target, new) {
                    ops.push(Op::Config(ConfigOp::SetCell {
                        column: col.id.clone(),
                        row: row.id.clone(),
                        cell,
                    }));
                }
            }
        }
        if statuses != configs.statuses {
            ops.push(Op::Config(ConfigOp::Statuses(statuses)));
        }
        ops
    }
}
