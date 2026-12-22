//! Running configuration rules over the rows of the top table (design-structure.md §18
//! item 3): for each row, every active rule in rule order reads cells through get blocks
//! and corrects cells through set blocks; problems become statuses.
//!
//! The run is deterministic and local. A rule that reports an error on a row is turned
//! off for that row: its changes to that row are discarded.

use std::collections::{BTreeMap, BTreeSet};

use serde::{Deserialize, Serialize};

use super::model::{
    ColumnBlock, Condition, GetOperator, NumberSelectionEntry, RangeBound, Rule, RuleValue,
    SetOperator, SetRangeValue, Statement,
};

/// `ConfigurationRuleStatusSeverities`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
pub enum StatusSeverity {
    /// Applied; advice.
    Information = 0,
    /// Applied; the result may be unpredictable.
    Warning = 1,
    /// The rule is turned off for that configuration until fixed.
    Error = 2,
}

/// Status code: a value was moved inside the limits a set block gives.
pub const INFO_CONSTRAIN: &str = "INFO_CONSTRAIN";
/// Status code: the limits a set block gives cannot be met.
pub const ERR_CONSTRAIN: &str = "ERR_CONSTRAIN";
/// Status code: a block's value does not suit its column.
pub const ERR_INVALID_INPUT: &str = "ERR_INVALID_INPUT";
/// Status code: an expression of a block does not evaluate.
pub const ERR_EXPRESSION_INVALID: &str = "ERR_EXPRESSION_INVALID";
/// Status code: a block is not configured (placeholder).
pub const WARN_INCOMPLETE: &str = "WARN_INCOMPLETE";
/// Status code: a rule changed a column that an earlier rule had already read.
pub const INFO_CYCLE: &str = "INFO_CYCLE";

/// `ConfigurationRuleStatus`.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct RuleStatus {
    /// The severity.
    pub severity: StatusSeverity,
    /// The status code.
    pub code: String,
    /// The message.
    pub message: String,
    /// The rule.
    pub rule_id: String,
    /// The configuration (row id); empty when rule-wide.
    pub configuration_id: String,
    /// The block; empty when rule-wide.
    pub block_id: String,
}

/// The value of one cell of a row, as rules see it.
#[derive(Clone, Debug, PartialEq)]
pub enum RuleCell {
    /// A number in internal units.
    Number(f64),
    /// A text.
    Text(String),
    /// A boolean: true means present (visible, not suppressed).
    Bool(bool),
    /// A dropdown option key.
    Key(String),
}

/// What the run needs from the design.
pub trait RowEnv {
    /// Evaluates an expression for a column (in its parameter's unit); `None` when it does
    /// not evaluate.
    fn evaluate(&self, column: &str, expression: &str) -> Option<RuleCell>;
    /// The option keys of a dropdown column; `None` when any non-empty key is accepted.
    fn options(&self, column: &str) -> Option<Vec<String>>;
    /// Whether a set block may write the column.
    fn settable(&self, column: &str) -> bool;
}

/// Why a block failed: the status code and message.
struct Fail(&'static str, String);

fn fail(code: &'static str, message: impl Into<String>) -> Fail {
    Fail(code, message.into())
}

fn same(a: f64, b: f64) -> bool {
    (a - b).abs() <= 1e-9 * a.abs().max(b.abs()).max(1.0)
}

/// One rule run on one row.
struct Run<'a> {
    env: &'a dyn RowEnv,
    rule: &'a Rule,
    row: &'a str,
    values: BTreeMap<String, RuleCell>,
    /// Columns read by earlier rules on this row.
    read_before: &'a BTreeSet<String>,
    /// Columns read by this rule.
    read: BTreeSet<String>,
    statuses: Vec<RuleStatus>,
    /// The block a failure came from.
    failed_block: String,
}

impl Run<'_> {
    fn status(&mut self, severity: StatusSeverity, code: &str, block: &str, message: String) {
        self.statuses.push(RuleStatus {
            severity,
            code: code.to_owned(),
            message,
            rule_id: self.rule.id.clone(),
            configuration_id: self.row.to_owned(),
            block_id: block.to_owned(),
        });
    }

    fn incomplete(&mut self, block: &str) {
        self.status(
            StatusSeverity::Warning,
            WARN_INCOMPLETE,
            block,
            "this block is not finished and is skipped".to_owned(),
        );
    }

    fn number(&self, column: &str, v: &RuleValue) -> Result<f64, Fail> {
        match v {
            RuleValue::Number(n) => Ok(*n),
            RuleValue::Expression(e) => self.expression_number(column, e),
            _ => Err(fail(ERR_INVALID_INPUT, "the value is not a number")),
        }
    }

    fn expression_number(&self, column: &str, e: &str) -> Result<f64, Fail> {
        match self.env.evaluate(column, e) {
            Some(RuleCell::Number(n)) if !e.is_empty() => Ok(n),
            Some(_) => Err(fail(ERR_INVALID_INPUT, "the expression does not give a number")),
            None => Err(fail(
                ERR_EXPRESSION_INVALID,
                format!("the expression '{e}' cannot be evaluated"),
            )),
        }
    }

    fn bound(&self, column: &str, b: Option<RangeBound>) -> Result<Option<f64>, Fail> {
        match b {
            None => Ok(None),
            Some(RangeBound::Number(n)) => Ok(Some(n)),
            Some(RangeBound::Expression(e)) => self.expression_number(column, &e).map(Some),
        }
    }

    // ---------------------------------------------------------------- conditions

    fn condition(&mut self, c: Option<&Condition>) -> Result<bool, Fail> {
        let Some(c) = c else {
            return Ok(false);
        };
        match c {
            Condition::Get(b) => self.get(b),
            Condition::And { left, right, .. } => {
                let l = self.condition(left.as_deref())?;
                let r = self.condition(right.as_deref())?;
                Ok(l && r)
            }
            Condition::Or { left, right, .. } => {
                let l = self.condition(left.as_deref())?;
                let r = self.condition(right.as_deref())?;
                Ok(l || r)
            }
            Condition::Not { operand, .. } => Ok(!self.condition(operand.as_deref())?),
            Condition::Raw(_) => {
                self.incomplete(&c.block_id());
                Ok(false)
            }
        }
    }

    fn get(&mut self, b: &ColumnBlock) -> Result<bool, Fail> {
        let op = b.get_operator();
        let (Some(cell), Some(value), false) = (
            self.values.get(&b.column_id).cloned(),
            b.value.as_ref(),
            op == GetOperator::Unknown,
        ) else {
            self.incomplete(&b.block_id);
            return Ok(false);
        };
        self.read.insert(b.column_id.clone());
        self.compare(&b.column_id, &cell, op, value)
            .map_err(|Fail(code, m)| self.tag(code, &b.block_id, m))
    }

    /// Records the block of a failure in its message (the block id goes on the status).
    fn tag(&mut self, code: &'static str, block: &str, m: String) -> Fail {
        self.failed_block = block.to_owned();
        Fail(code, m)
    }

    fn compare(
        &self,
        column: &str,
        cell: &RuleCell,
        op: GetOperator,
        value: &RuleValue,
    ) -> Result<bool, Fail> {
        use GetOperator as G;
        match cell {
            RuleCell::Number(x) => {
                let x = *x;
                match (op, value) {
                    (G::Range, RuleValue::GetRange(r)) => {
                        let lo = self.bound(column, r.min_bound())?;
                        let hi = self.bound(column, r.max_bound())?;
                        Ok(lo.is_none_or(|l| x >= l || same(x, l))
                            && hi.is_none_or(|h| x <= h || same(x, h)))
                    }
                    (G::AnyOf | G::NoneOf, RuleValue::NumberSelection(entries)) => {
                        let hit = entries.iter().any(|e| e.is_selected && same(e.value, x));
                        Ok(if op == G::AnyOf { hit } else { !hit })
                    }
                    (
                        G::Equals
                        | G::NotEquals
                        | G::GreaterThan
                        | G::GreaterThanOrEqual
                        | G::LessThan
                        | G::LessThanOrEqual,
                        RuleValue::Number(_) | RuleValue::Expression(_),
                    ) => {
                        let v = self.number(column, value)?;
                        Ok(match op {
                            G::Equals => same(x, v),
                            G::NotEquals => !same(x, v),
                            G::GreaterThan => x > v && !same(x, v),
                            G::GreaterThanOrEqual => x >= v || same(x, v),
                            G::LessThan => x < v && !same(x, v),
                            _ => x <= v || same(x, v),
                        })
                    }
                    _ => Err(fail(ERR_INVALID_INPUT, "the comparison does not suit a number column")),
                }
            }
            RuleCell::Text(x) => {
                let v = match value {
                    RuleValue::String(s) => s.clone(),
                    RuleValue::Expression(e) => match self.env.evaluate(column, e) {
                        Some(RuleCell::Text(t)) => t,
                        Some(_) => {
                            return Err(fail(ERR_INVALID_INPUT, "the expression does not give a text"));
                        }
                        None => {
                            return Err(fail(
                                ERR_EXPRESSION_INVALID,
                                format!("the expression '{e}' cannot be evaluated"),
                            ));
                        }
                    },
                    _ => return Err(fail(ERR_INVALID_INPUT, "the value is not a text")),
                };
                let contains = || x.to_lowercase().contains(&v.to_lowercase());
                match op {
                    G::Equals => Ok(*x == v),
                    G::NotEquals => Ok(*x != v),
                    G::Contains => Ok(contains()),
                    G::NotContains => Ok(!contains()),
                    _ => Err(fail(ERR_INVALID_INPUT, "the comparison does not suit a text column")),
                }
            }
            RuleCell::Bool(x) => match (op, value) {
                (G::Equals, RuleValue::Boolean(v)) => Ok(x == v),
                (G::NotEquals, RuleValue::Boolean(v)) => Ok(x != v),
                _ => Err(fail(ERR_INVALID_INPUT, "the comparison does not suit a yes/no column")),
            },
            RuleCell::Key(x) => {
                let listed = match value {
                    RuleValue::String(s) => vec![s.clone()],
                    RuleValue::StringList(l) => l.clone(),
                    _ => return Err(fail(ERR_INVALID_INPUT, "the value is not an option")),
                };
                let hit = listed.iter().any(|k| k == x);
                match op {
                    G::Equals | G::AnyOf => Ok(hit),
                    G::NotEquals | G::NoneOf => Ok(!hit),
                    _ => Err(fail(ERR_INVALID_INPUT, "the comparison does not suit an option column")),
                }
            }
        }
    }

    // ---------------------------------------------------------------- statements

    fn statements(&mut self, list: &[Statement]) -> Result<(), Fail> {
        for s in list {
            self.statement(s)?;
        }
        Ok(())
    }

    fn statement(&mut self, s: &Statement) -> Result<(), Fail> {
        match s {
            Statement::Set(b) => self.set(b),
            Statement::If(b) => {
                if self
                    .condition(b.condition.as_ref())
                    .inspect_err(|_| self.note_block(&b.block_id))?
                {
                    return self.statements(&b.then_blocks);
                }
                for br in &b.else_if_branches {
                    if self.condition(br.condition.as_ref())? {
                        return self.statements(&br.then_blocks);
                    }
                }
                self.statements(&b.else_blocks)
            }
            Statement::Comment { .. } => Ok(()),
            Statement::Raw(_) => {
                self.incomplete(&s.block_id());
                Ok(())
            }
        }
    }

    fn note_block(&mut self, block: &str) {
        if self.failed_block.is_empty() {
            self.failed_block = block.to_owned();
        }
    }

    fn set(&mut self, b: &ColumnBlock) -> Result<(), Fail> {
        let op = b.set_operator();
        let (Some(cell), Some(value), false) = (
            self.values.get(&b.column_id).cloned(),
            b.value.as_ref(),
            op == SetOperator::Unknown,
        ) else {
            self.incomplete(&b.block_id);
            return Ok(());
        };
        if !self.env.settable(&b.column_id) {
            return Err(self.tag(
                ERR_INVALID_INPUT,
                &b.block_id,
                "the column cannot be set by a rule".to_owned(),
            ));
        }
        let (new, constrained) = self
            .assign(&b.column_id, &cell, op, value)
            .map_err(|Fail(code, m)| self.tag(code, &b.block_id, m))?;
        if new != cell {
            if self.read_before.contains(&b.column_id) {
                self.status(
                    StatusSeverity::Information,
                    INFO_CYCLE,
                    &b.block_id,
                    "this rule changes a column an earlier rule has already read".to_owned(),
                );
            }
            if constrained {
                self.status(
                    StatusSeverity::Information,
                    INFO_CONSTRAIN,
                    &b.block_id,
                    "the value was moved to meet the rule".to_owned(),
                );
            }
            self.values.insert(b.column_id.clone(), new);
        }
        Ok(())
    }

    /// The cell after a set block, and whether it was a correction (not a plain
    /// assignment).
    fn assign(
        &self,
        column: &str,
        cell: &RuleCell,
        op: SetOperator,
        value: &RuleValue,
    ) -> Result<(RuleCell, bool), Fail> {
        use SetOperator as S;
        match cell {
            RuleCell::Number(x) => {
                let x = *x;
                match (op, value) {
                    (S::Equals, RuleValue::Number(_) | RuleValue::Expression(_)) => {
                        Ok((RuleCell::Number(self.number(column, value)?), false))
                    }
                    (S::Minimum, RuleValue::Number(_) | RuleValue::Expression(_)) => {
                        let v = self.number(column, value)?;
                        Ok((RuleCell::Number(if x < v && !same(x, v) { v } else { x }), true))
                    }
                    (S::Maximum, RuleValue::Number(_) | RuleValue::Expression(_)) => {
                        let v = self.number(column, value)?;
                        Ok((RuleCell::Number(if x > v && !same(x, v) { v } else { x }), true))
                    }
                    (S::Range, RuleValue::SetRange(r)) => {
                        Ok((RuleCell::Number(constrain_range(x, r)?), true))
                    }
                    (S::AnyOf, RuleValue::NumberSelection(entries)) => {
                        Ok((RuleCell::Number(nearest_selected(x, entries)?), true))
                    }
                    _ => Err(fail(ERR_INVALID_INPUT, "the assignment does not suit a number column")),
                }
            }
            RuleCell::Text(_) => match (op, value) {
                (S::Equals, RuleValue::String(s)) => Ok((RuleCell::Text(s.clone()), false)),
                (S::Equals, RuleValue::Expression(e)) => match self.env.evaluate(column, e) {
                    Some(RuleCell::Text(t)) if !e.is_empty() => Ok((RuleCell::Text(t), false)),
                    Some(_) => Err(fail(ERR_INVALID_INPUT, "the expression does not give a text")),
                    None => Err(fail(
                        ERR_EXPRESSION_INVALID,
                        format!("the expression '{e}' cannot be evaluated"),
                    )),
                },
                _ => Err(fail(ERR_INVALID_INPUT, "the assignment does not suit a text column")),
            },
            RuleCell::Bool(_) => match (op, value) {
                (S::Equals, RuleValue::Boolean(v)) => Ok((RuleCell::Bool(*v), false)),
                (S::NotEquals, RuleValue::Boolean(v)) => Ok((RuleCell::Bool(!v), false)),
                _ => Err(fail(ERR_INVALID_INPUT, "the assignment does not suit a yes/no column")),
            },
            RuleCell::Key(x) => {
                let listed = match value {
                    RuleValue::String(s) => vec![s.clone()],
                    RuleValue::StringList(l) => l.clone(),
                    _ => return Err(fail(ERR_INVALID_INPUT, "the value is not an option")),
                };
                let options = self.env.options(column);
                let offered = |k: &str| {
                    !k.is_empty() && options.as_ref().is_none_or(|o| o.iter().any(|x| x == k))
                };
                match op {
                    S::Equals => match listed.as_slice() {
                        [k] if offered(k) => Ok((RuleCell::Key(k.clone()), false)),
                        [_] => Err(fail(ERR_CONSTRAIN, "the option does not exist in the column")),
                        _ => Err(fail(ERR_INVALID_INPUT, "one option is expected")),
                    },
                    S::AnyOf => {
                        if listed.iter().any(|k| k == x) {
                            return Ok((RuleCell::Key(x.clone()), true));
                        }
                        listed
                            .iter()
                            .find(|k| offered(k))
                            .map(|k| (RuleCell::Key(k.clone()), true))
                            .ok_or_else(|| fail(ERR_CONSTRAIN, "none of the options exists in the column"))
                    }
                    S::NotEquals => {
                        if !listed.iter().any(|k| k == x) {
                            return Ok((RuleCell::Key(x.clone()), true));
                        }
                        options
                            .unwrap_or_default()
                            .into_iter()
                            .find(|k| !listed.contains(k))
                            .map(|k| (RuleCell::Key(k), true))
                            .ok_or_else(|| fail(ERR_CONSTRAIN, "every option of the column is excluded"))
                    }
                    _ => Err(fail(ERR_INVALID_INPUT, "the assignment does not suit an option column")),
                }
            }
        }
    }
}

/// Moves a number into a set range: clamped to the bounds, then onto the step grid that
/// starts at the lower bound (or at zero without one), rounding to the nearest step and
/// staying inside the bounds.
fn constrain_range(x: f64, r: &SetRangeValue) -> Result<f64, Fail> {
    let lo = r.has_min().then(|| r.min());
    let hi = r.has_max().then(|| r.max());
    if let (Some(l), Some(h)) = (lo, hi)
        && l > h
    {
        return Err(fail(ERR_CONSTRAIN, "the minimum is greater than the maximum"));
    }
    let step = r.has_increment().then(|| r.increment());
    if step.is_some_and(|s| s <= 0.0 || !s.is_finite()) {
        return Err(fail(ERR_CONSTRAIN, "the step must be greater than zero"));
    }
    let mut v = x;
    if let Some(l) = lo {
        v = v.max(l);
    }
    if let Some(h) = hi {
        v = v.min(h);
    }
    if let Some(s) = step {
        let base = lo.unwrap_or(0.0);
        let k = ((v - base) / s).round();
        let mut snapped = base + k * s;
        if hi.is_some_and(|h| snapped > h && !same(snapped, h)) {
            snapped -= s;
        }
        if lo.is_some_and(|l| snapped < l && !same(snapped, l)) {
            return Err(fail(ERR_CONSTRAIN, "no step value lies between the minimum and the maximum"));
        }
        v = snapped;
    }
    Ok(if same(v, x) { x } else { v })
}

/// The selected value nearest to a number (the smaller one on a tie); the number itself
/// when it is selected.
fn nearest_selected(x: f64, entries: &[NumberSelectionEntry]) -> Result<f64, Fail> {
    let selected: Vec<f64> = entries.iter().filter(|e| e.is_selected).map(|e| e.value).collect();
    if selected.iter().any(|v| same(*v, x)) {
        return Ok(x);
    }
    selected
        .into_iter()
        .min_by(|a, b| {
            (a - x)
                .abs()
                .total_cmp(&(b - x).abs())
                .then(a.total_cmp(b))
        })
        .ok_or_else(|| fail(ERR_CONSTRAIN, "no value is selected"))
}

/// Runs every active rule, in order, on one row. `values` holds the row's cells by
/// column id and receives the corrections. Returns the statuses of the row.
pub fn run_row(
    rules: &[Rule],
    row: &str,
    values: &mut BTreeMap<String, RuleCell>,
    env: &dyn RowEnv,
) -> Vec<RuleStatus> {
    let mut statuses = Vec::new();
    let mut read_before = BTreeSet::new();
    for rule in rules.iter().filter(|r| r.is_active) {
        let mut run = Run {
            env,
            rule,
            row,
            values: values.clone(),
            read_before: &read_before,
            read: BTreeSet::new(),
            statuses: Vec::new(),
            failed_block: String::new(),
        };
        match run.statements(&rule.body) {
            Ok(()) => {
                *values = run.values;
                statuses.append(&mut run.statuses);
            }
            Err(Fail(code, message)) => {
                // The rule is off for this row: its changes are dropped.
                let block = std::mem::take(&mut run.failed_block);
                statuses.append(&mut run.statuses);
                statuses.push(RuleStatus {
                    severity: StatusSeverity::Error,
                    code: code.to_owned(),
                    message,
                    rule_id: rule.id.clone(),
                    configuration_id: row.to_owned(),
                    block_id: block,
                });
            }
        }
        read_before.extend(run.read);
    }
    statuses
}

#[cfg(test)]
mod tests {
    use super::super::model::{ColumnBlock, IfBlock};
    use super::*;

    struct Env;
    impl RowEnv for Env {
        fn evaluate(&self, _column: &str, expression: &str) -> Option<RuleCell> {
            expression
                .strip_suffix(" mm")
                .and_then(|n| n.parse::<f64>().ok())
                .map(|n| RuleCell::Number(n / 10.0))
        }
        fn options(&self, column: &str) -> Option<Vec<String>> {
            (column == "theme").then(|| vec!["a".into(), "b".into(), "c".into()])
        }
        fn settable(&self, column: &str) -> bool {
            column != "prop"
        }
    }

    fn block(id: &str, column: &str, op: &str, value: RuleValue) -> ColumnBlock {
        ColumnBlock {
            block_id: id.into(),
            column_id: column.into(),
            op_code: op.into(),
            value: Some(value),
        }
    }

    fn set(id: &str, column: &str, op: SetOperator, value: RuleValue) -> Statement {
        let mut b = block(id, column, "", value);
        b.set_set_operator(op);
        Statement::Set(b)
    }

    fn get(id: &str, column: &str, op: GetOperator, value: RuleValue) -> Condition {
        let mut b = block(id, column, "", value);
        b.set_get_operator(op);
        Condition::Get(b)
    }

    fn rule(id: &str, body: Vec<Statement>) -> Rule {
        let mut r = Rule::create();
        r.id = id.into();
        r.body = body;
        r
    }

    fn row() -> BTreeMap<String, RuleCell> {
        [
            ("len".to_owned(), RuleCell::Number(2.0)),
            ("shown".to_owned(), RuleCell::Bool(true)),
            ("theme".to_owned(), RuleCell::Key("a".into())),
            ("prop".to_owned(), RuleCell::Text("PN-1".into())),
        ]
        .into_iter()
        .collect()
    }

    #[test]
    fn equals_assigns_and_later_blocks_see_it() {
        let rules = [rule(
            "r1",
            vec![
                set("b1", "len", SetOperator::Equals, RuleValue::Expression("50 mm".into())),
                Statement::If(Box::new(IfBlock {
                    block_id: "b2".into(),
                    condition: Some(get("b3", "len", GetOperator::Equals, RuleValue::Number(5.0))),
                    then_blocks: vec![set("b4", "shown", SetOperator::Equals, RuleValue::Boolean(false))],
                    else_if_branches: Vec::new(),
                    else_blocks: Vec::new(),
                })),
            ],
        )];
        let mut v = row();
        let s = run_row(&rules, "row1", &mut v, &Env);
        assert!(s.is_empty());
        assert_eq!(v["len"], RuleCell::Number(5.0));
        assert_eq!(v["shown"], RuleCell::Bool(false));
    }

    #[test]
    fn limits_clamp_and_report_information() {
        let range = SetRangeValue::create(true, 1.0, true, 1.75, true, 0.5).unwrap();
        let rules = [rule("r1", vec![set("b1", "len", SetOperator::Range, RuleValue::SetRange(range))])];
        let mut v = row();
        let s = run_row(&rules, "row1", &mut v, &Env);
        // 2 clamps to 1.75, then the 0.5 grid from 1 gives 1.5.
        assert_eq!(v["len"], RuleCell::Number(1.5));
        assert_eq!(s.len(), 1);
        assert_eq!(s[0].code, INFO_CONSTRAIN);
        assert_eq!(s[0].severity, StatusSeverity::Information);
        assert_eq!(s[0].block_id, "b1");
        assert_eq!(s[0].configuration_id, "row1");
        // A value already inside the limits gives no status.
        let rules = [rule("r1", vec![set("b1", "len", SetOperator::Minimum, RuleValue::Number(1.0))])];
        let mut v = row();
        assert!(run_row(&rules, "row1", &mut v, &Env).is_empty());
        let sel = vec![NumberSelectionEntry::create(1.0, true), NumberSelectionEntry::create(3.0, true)];
        let rules = [rule("r1", vec![set("b1", "len", SetOperator::AnyOf, RuleValue::NumberSelection(sel))])];
        let mut v = row();
        run_row(&rules, "row1", &mut v, &Env);
        // 2 is as near to 1 as to 3: the smaller wins.
        assert_eq!(v["len"], RuleCell::Number(1.0));
    }

    #[test]
    fn an_error_turns_the_rule_off_for_the_row() {
        let rules = [
            rule(
                "r1",
                vec![
                    set("b1", "shown", SetOperator::Equals, RuleValue::Boolean(false)),
                    set("b2", "len", SetOperator::Equals, RuleValue::Expression("oops".into())),
                ],
            ),
            rule("r2", vec![set("b3", "theme", SetOperator::Equals, RuleValue::String("c".into()))]),
        ];
        let mut v = row();
        let s = run_row(&rules, "row1", &mut v, &Env);
        assert_eq!(s.len(), 1);
        assert_eq!(s[0].code, ERR_EXPRESSION_INVALID);
        assert_eq!(s[0].severity, StatusSeverity::Error);
        assert_eq!(s[0].rule_id, "r1");
        assert_eq!(s[0].block_id, "b2");
        // The first rule's change is dropped; the second rule still runs.
        assert_eq!(v["shown"], RuleCell::Bool(true));
        assert_eq!(v["theme"], RuleCell::Key("c".into()));
    }

    #[test]
    fn options_read_only_columns_and_placeholders() {
        let rules = [rule("r1", vec![set("b1", "theme", SetOperator::Equals, RuleValue::String("z".into()))])];
        let mut v = row();
        assert_eq!(run_row(&rules, "row1", &mut v, &Env)[0].code, ERR_CONSTRAIN);
        let rules = [rule("r1", vec![set("b1", "theme", SetOperator::NotEquals, RuleValue::String("a".into()))])];
        let mut v = row();
        run_row(&rules, "row1", &mut v, &Env);
        assert_eq!(v["theme"], RuleCell::Key("b".into()));
        let rules = [rule("r1", vec![set("b1", "prop", SetOperator::Equals, RuleValue::String("x".into()))])];
        let mut v = row();
        assert_eq!(run_row(&rules, "row1", &mut v, &Env)[0].code, ERR_INVALID_INPUT);
        let mut placeholder = block("b1", "len", "", RuleValue::Number(1.0));
        placeholder.value = None;
        let rules = [rule("r1", vec![Statement::Set(placeholder)])];
        let mut v = row();
        let s = run_row(&rules, "row1", &mut v, &Env);
        assert_eq!(s[0].code, WARN_INCOMPLETE);
        assert_eq!(s[0].severity, StatusSeverity::Warning);
        // Inactive rules do not run.
        let mut off = rule("r1", vec![set("b1", "len", SetOperator::Equals, RuleValue::Number(9.0))]);
        off.is_active = false;
        let mut v = row();
        assert!(run_row(&[off], "row1", &mut v, &Env).is_empty());
        assert_eq!(v["len"], RuleCell::Number(2.0));
    }

    #[test]
    fn a_later_rule_changing_a_read_column_is_a_cycle() {
        let read = Statement::If(Box::new(IfBlock {
            block_id: "b1".into(),
            condition: Some(get("b2", "len", GetOperator::GreaterThan, RuleValue::Number(1.0))),
            then_blocks: Vec::new(),
            else_if_branches: Vec::new(),
            else_blocks: Vec::new(),
        }));
        let rules = [
            rule("r1", vec![read]),
            rule("r2", vec![set("b3", "len", SetOperator::Equals, RuleValue::Number(4.0))]),
        ];
        let mut v = row();
        let s = run_row(&rules, "row1", &mut v, &Env);
        assert_eq!(s.len(), 1);
        assert_eq!(s[0].code, INFO_CYCLE);
        assert_eq!(s[0].rule_id, "r2");
    }
}
