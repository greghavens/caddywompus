//! The configuration rules of a design (design-structure.md §18): the rules manager
//! members, the statuses, and the rule run that follows every change of a configured
//! design that has rules.

use std::collections::BTreeMap;
use std::path::Path;

use super::apply::ConfigOp;
use super::rules::engine::{RowEnv, RuleCell, RuleStatus, StatusSeverity, run_row};
use super::rules::manager::{
    ColumnCatalog, ColumnRole, ModifyInput, RulesFatal, RulesIssue, RulesResult, RulesWorkspace,
};
use super::rules::model::Rule;
use super::table::{Cell, ConfigStore, Target};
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

/// What a set block may do with a column of a target kind: feature-aspect and property
/// columns can only be read.
fn role_of(target: &Target) -> ColumnRole {
    match target {
        Target::Property(..) | Target::Aspect(..) => ColumnRole::ReadOnly,
        _ => ColumnRole::Settable,
    }
}

/// The top-table columns, for the rule validator.
struct Catalog<'a>(&'a ConfigStore);

impl ColumnCatalog for Catalog<'_> {
    fn column_role(&self, column_id: &str) -> Option<ColumnRole> {
        let top = self.0.top()?;
        top.columns
            .iter()
            .find(|c| c.id == column_id)
            .map(|c| role_of(&c.target))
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
    Some(rows.iter().filter_map(|r| source.config_row_id(r).ok()).collect())
}

fn fatal(e: &RulesFatal) -> DesignError {
    DesignError::bad_call(e.message())
}

/// The rule run's view of the design: columns by id.
struct Env<'a> {
    design: &'a Design,
}

impl Env<'_> {
    fn target(&self, column: &str) -> Option<Target> {
        let top = self.design.configs().top()?;
        top.columns
            .iter()
            .find(|c| c.id == column)
            .map(|c| c.target.clone())
    }
}

impl RowEnv for Env<'_> {
    fn evaluate(&self, column: &str, expression: &str) -> Option<RuleCell> {
        let Some(Target::Parameter(i)) = self.target(column) else {
            return None;
        };
        let params = self.design.params();
        let p = probe(params, i, ParamEdit::Expression(expression.to_owned()))?;
        if p.param(i).is_some_and(crate::params::is_text) {
            probe_text(&p, i).map(RuleCell::Text)
        } else {
            p.value(i).map(RuleCell::Number)
        }
    }

    fn options(&self, column: &str) -> Option<Vec<String>> {
        let configs = self.design.configs();
        match self.target(column)? {
            Target::Theme(t) => configs
                .table(&t)
                .map(|t| t.visible().map(|r| r.id.clone()).collect()),
            Target::Insert(path) => {
                let state = self.design.state();
                let c = state.occurrences.get(path.last()?)?.component;
                file_rows(&state.reference_path(c)?)
            }
            Target::InsertStandard(_) => {
                let top = configs.top()?;
                let col = top.columns.iter().find(|c| c.id == column)?;
                Some(col.replaces.iter().map(|r| r.id.clone()).collect())
            }
            _ => None,
        }
    }

    fn settable(&self, column: &str) -> bool {
        self.target(column)
            .is_some_and(|t| role_of(&t) == ColumnRole::Settable)
    }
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
            Err(DesignError::bad_call("the design is not a configured design"))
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
            let result = ws
                .modify(input, &Catalog(self.configs()))
                .map_err(|e| fatal(&e))?;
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
            let r = ws
                .add_rule(name, &Catalog(self.configs()))
                .map_err(|e| fatal(&e))?;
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
    pub fn config_rule_statuses_by_rule(&self, rule_id: &str) -> DesignResult<Option<RuleStatusesResult>> {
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
                    .filter(|s| s.configuration_id == configuration_id || s.configuration_id.is_empty())
                    .cloned()
                    .collect(),
            )))
        })
    }

    /// A cell as the rules see it (`None` for a value they cannot read).
    fn rule_cell(&self, target: &Target, cell: &Cell) -> Option<RuleCell> {
        Some(match (target, cell) {
            (Target::Parameter(i), Cell::Expression(e)) => {
                let p = probe(self.params(), *i, ParamEdit::Expression(e.clone()))?;
                if p.param(*i).is_some_and(crate::params::is_text) {
                    RuleCell::Text(probe_text(&p, *i)?)
                } else {
                    RuleCell::Number(p.value(*i)?)
                }
            }
            // Suppression cells store isSuppressed; rules see presence.
            (Target::Suppress(_), Cell::Bool(s)) => RuleCell::Bool(!s),
            (_, Cell::Bool(b)) => RuleCell::Bool(*b),
            (_, Cell::Text(t)) => RuleCell::Text(t.clone()),
            (_, Cell::Row(r) | Cell::Snap(r)) => RuleCell::Key(r.clone()),
            (_, Cell::Replace(r) | Cell::Asset(r)) => RuleCell::Key(r.clone().unwrap_or_default()),
            (_, Cell::Expression(_)) => return None,
        })
    }

    /// The cell a rule result writes.
    fn cell_of(&self, target: &Target, value: &RuleCell) -> Option<Cell> {
        Some(match (target, value) {
            (Target::Parameter(i), RuleCell::Number(v)) => {
                let p = probe(self.params(), *i, ParamEdit::Value(*v))?;
                Cell::Expression(p.param(*i)?.expression().to_owned())
            }
            (Target::Parameter(i), RuleCell::Text(t)) => {
                let p = probe(self.params(), *i, ParamEdit::Text(t.clone()))?;
                Cell::Expression(p.param(*i)?.expression().to_owned())
            }
            (Target::Suppress(_), RuleCell::Bool(b)) => Cell::Bool(!b),
            (_, RuleCell::Bool(b)) => Cell::Bool(*b),
            (Target::Theme(_) | Target::Insert(_), RuleCell::Key(k)) => Cell::Row(k.clone()),
            (Target::InsertStandard(_), RuleCell::Key(k)) => {
                Cell::Replace((!k.is_empty()).then(|| k.clone()))
            }
            (
                Target::Appearance(_)
                | Target::Material(_)
                | Target::PlasticRule(_)
                | Target::SheetMetalRule(_),
                RuleCell::Key(k),
            ) => Cell::Asset((!k.is_empty()).then(|| k.clone())),
            _ => return None,
        })
    }

    /// The history steps that bring the table in line with the rules: the cells the
    /// rules correct on every configuration, and the new statuses. Empty when nothing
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
        let env = Env { design: self };
        let mut ops = Vec::new();
        let mut statuses = Vec::new();
        for (p, row) in top.rows.iter().enumerate() {
            if row.test {
                continue;
            }
            let mut values = BTreeMap::new();
            for col in &top.columns {
                if let Some(v) = col.cells.get(p).and_then(|c| self.rule_cell(&col.target, c)) {
                    values.insert(col.id.clone(), v);
                }
            }
            let before = values.clone();
            statuses.extend(run_row(&rules, &row.id, &mut values, &env));
            for col in &top.columns {
                let (Some(new), Some(old)) = (values.get(&col.id), before.get(&col.id)) else {
                    continue;
                };
                if new == old {
                    continue;
                }
                if let Some(cell) = self.cell_of(&col.target, new) {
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
