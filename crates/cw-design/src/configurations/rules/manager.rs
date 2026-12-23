//! The rules workspace and the `modifyRules` algorithm (design-structure.md §18.1, §18.4,
//! §18.6).
//!
//! A batch runs in three phases inside one undo group: **deletes**, then **reorder**, then
//! **adds/updates** in input order. Per-rule problems become issues and the rest of the
//! batch still applies; a fatal error undoes every change the batch made. The result
//! lists every rule in its new order when a reorder was applied, otherwise the added
//! rules (input order) followed by the updated rules (input order).

use std::collections::BTreeSet;

use super::model::{ColumnBlock, Condition, Rule, RuleValue, SetOperator, Statement};

/// `ConfigurationRulesIssue`.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct RulesIssue {
    /// The code (`VALIDATION_FAILED`, `RULE_NOT_FOUND`, … or an opaque future code).
    pub code: String,
    /// The location in the request (`rules[1].body[3].condition.right`), or empty.
    pub path: String,
    /// The developer message.
    pub message: String,
    /// The rule id (empty when request-wide).
    pub rule_id: String,
    /// The 0-based index of the rule in the request.
    pub rule_index: Option<usize>,
    /// The column id, when the issue is about a column.
    pub column_id: String,
}

impl RulesIssue {
    fn new(code: &str, path: String, message: impl Into<String>) -> Self {
        Self {
            code: code.to_owned(),
            path,
            message: message.into(),
            rule_id: String::new(),
            rule_index: None,
            column_id: String::new(),
        }
    }

    /// `hasRuleIndex`.
    #[must_use]
    pub const fn has_rule_index(&self) -> bool {
        self.rule_index.is_some()
    }

    /// `ruleIndex` (−1 when absent).
    #[must_use]
    pub fn rule_index_value(&self) -> i64 {
        self.rule_index.map_or(-1, |i| i as i64)
    }
}

/// A fatal error of a rules call: it is reported as a failure and undoes the batch.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum RulesFatal {
    /// The request shape is invalid.
    DescriptorInvalid(String),
    /// An update id names a block that is not a rule.
    NotARule(String),
    /// An id argument is empty.
    EmptyId,
    /// The id names no rule.
    UnknownRule(String),
}

impl RulesFatal {
    /// The developer message.
    #[must_use]
    pub fn message(&self) -> String {
        match self {
            Self::DescriptorInvalid(m) => format!("invalid rules request: {m}"),
            Self::NotARule(id) => format!("the id {id} names a block that is not a rule"),
            Self::EmptyId => "the rule id is empty".to_owned(),
            Self::UnknownRule(id) => format!("there is no rule with the id {id}"),
        }
    }
}

/// `ConfigurationRulesModifyInput`.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct ModifyInput {
    /// Rules to add (empty id) or update (non-empty id).
    pub rules: Vec<Rule>,
    /// Rule ids to delete.
    pub delete_rule_ids: Vec<String>,
    /// The complete new order of the surviving rules (empty = keep the order).
    pub ordered_rule_ids: Vec<String>,
}

impl ModifyInput {
    /// `ConfigurationRulesModifyInput.create()`.
    #[must_use]
    pub fn create() -> Self {
        Self::default()
    }
}

/// `ConfigurationRulesResult`.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct RulesResult {
    /// The rules.
    pub rules: Vec<Rule>,
    /// The non-fatal issues.
    pub issues: Vec<RulesIssue>,
}

/// What the rules see of a column: the kind of its values.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum ColumnLeaf {
    /// Numbers (internal units).
    Number,
    /// Texts.
    Text,
    /// Yes/no values.
    Boolean,
    /// One of a list of option keys.
    Dropdown(Vec<String>),
}

/// The columns the validator knows, by id.
pub trait ColumnCatalog {
    /// The kind of a column the rules support; `None` otherwise.
    fn column_leaf(&self, column_id: &str) -> Option<ColumnLeaf>;
    /// Whether the design has the column at all (supported or not).
    fn has_column(&self, column_id: &str) -> bool;
}

/// The rule store of a configured design.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct RulesWorkspace {
    /// The rules, in order.
    pub rules: Vec<Rule>,
    /// The last number used for minted rule and block ids.
    pub counter: u64,
}

/// Mints an id that no block or rule uses.
fn mint(counter: &mut u64, taken: &BTreeSet<String>, prefix: &str) -> String {
    loop {
        *counter += 1;
        let id = format!("{prefix}{counter}");
        if !taken.contains(&id) {
            return id;
        }
    }
}

fn collect_statement_ids(s: &Statement, out: &mut Vec<String>) {
    let id = s.block_id();
    if !id.is_empty() {
        out.push(id);
    }
    if let Statement::If(b) = s {
        if let Some(c) = &b.condition {
            collect_condition_ids(c, out);
        }
        for t in &b.then_blocks {
            collect_statement_ids(t, out);
        }
        for br in &b.else_if_branches {
            if let Some(c) = &br.condition {
                collect_condition_ids(c, out);
            }
            for t in &br.then_blocks {
                collect_statement_ids(t, out);
            }
        }
        for t in &b.else_blocks {
            collect_statement_ids(t, out);
        }
    }
}

fn collect_condition_ids(c: &Condition, out: &mut Vec<String>) {
    let id = c.block_id();
    if !id.is_empty() {
        out.push(id);
    }
    match c {
        Condition::And { left, right, .. } | Condition::Or { left, right, .. } => {
            for x in [left, right].into_iter().flatten() {
                collect_condition_ids(x, out);
            }
        }
        Condition::Not {
            operand: Some(x), ..
        } => collect_condition_ids(x, out),
        _ => {}
    }
}

/// Every block id in a rule, in document order.
#[must_use]
pub fn rule_block_ids(rule: &Rule) -> Vec<String> {
    let mut out = Vec::new();
    for s in &rule.body {
        collect_statement_ids(s, &mut out);
    }
    out
}

/// Keeps the option values a dropdown column offers: `(value, dropped, emptied)`.
fn filter_options(leaf: &ColumnLeaf, value: RuleValue) -> (Option<RuleValue>, Vec<String>, bool) {
    let ColumnLeaf::Dropdown(options) = leaf else {
        return (Some(value), Vec::new(), false);
    };
    if options.is_empty() {
        return (Some(value), Vec::new(), false);
    }
    match value {
        RuleValue::String(s) => {
            if options.contains(&s) {
                (Some(RuleValue::String(s)), Vec::new(), false)
            } else {
                (None, vec![s], true)
            }
        }
        RuleValue::StringList(l) => {
            let (kept, dropped): (Vec<String>, Vec<String>) =
                l.into_iter().partition(|x| options.contains(x));
            if dropped.is_empty() {
                (Some(RuleValue::StringList(kept)), dropped, false)
            } else if kept.is_empty() {
                (None, dropped, true)
            } else {
                (Some(RuleValue::StringList(kept)), dropped, false)
            }
        }
        other => (Some(other), Vec::new(), false),
    }
}

/// Whether a value matches a column kind for equality (`Ybe`).
fn value_matches(leaf: &ColumnLeaf, v: &RuleValue) -> bool {
    match v {
        RuleValue::StringList(_) => matches!(leaf, ColumnLeaf::Dropdown(_)),
        RuleValue::Number(_) => *leaf == ColumnLeaf::Number,
        RuleValue::Boolean(_) => *leaf == ColumnLeaf::Boolean,
        RuleValue::String(_) => matches!(leaf, ColumnLeaf::Dropdown(_) | ColumnLeaf::Text),
        _ => false,
    }
}

/// The operator and value check of a set block; `Err` with the reason.
fn check_set(leaf: &ColumnLeaf, op_code: &str, value: Option<&RuleValue>) -> Result<(), String> {
    let number = *leaf == ColumnLeaf::Number;
    let only_numbers = |name: &str| format!("operator {name} applies to number columns only");
    match SetOperator::from_wire(op_code) {
        SetOperator::Equals => match value {
            None | Some(RuleValue::Number(_)) if value.is_none() || number => Ok(()),
            Some(v) if value_matches(leaf, v) => Ok(()),
            _ => Err("the value does not match the column".to_owned()),
        },
        SetOperator::AnyOf => {
            if !number {
                return Err(only_numbers("ANY_OF"));
            }
            match value {
                None | Some(RuleValue::NumberSelection(_)) => Ok(()),
                _ => Err("ANY_OF needs a list of numbers".to_owned()),
            }
        }
        op @ (SetOperator::Minimum | SetOperator::Maximum) => {
            if !number {
                return Err(only_numbers(op.wire().unwrap_or_default()));
            }
            match value {
                None | Some(RuleValue::Number(_)) => Ok(()),
                _ => Err("the operator needs a number".to_owned()),
            }
        }
        SetOperator::Range => {
            if !number {
                return Err(only_numbers("RANGE"));
            }
            match value {
                None => Ok(()),
                Some(RuleValue::SetRange(r)) => {
                    if !(r.has_min() || r.has_max() || r.has_increment()) {
                        Err("RANGE needs a minimum, a maximum or an increment".to_owned())
                    } else if r.has_min() && r.has_max() && r.min() > r.max() {
                        Err("RANGE needs the minimum below the maximum".to_owned())
                    } else {
                        Ok(())
                    }
                }
                _ => Err("RANGE needs a range".to_owned()),
            }
        }
        SetOperator::NotEquals => {
            if matches!(leaf, ColumnLeaf::Number | ColumnLeaf::Text) {
                return Err("NOT_EQUALS cannot set number or text columns".to_owned());
            }
            match value {
                None => Ok(()),
                Some(v) if value_matches(leaf, v) => Ok(()),
                _ => Err("the value does not match the column".to_owned()),
            }
        }
        SetOperator::Unknown => Err(format!("unknown operator {op_code} for set blocks")),
    }
}

/// The operator and value check of a get block; `Err` with the reason.
fn check_get(leaf: &ColumnLeaf, op_code: &str, value: Option<&RuleValue>) -> Result<(), String> {
    use super::model::GetOperator as G;
    let number = *leaf == ColumnLeaf::Number;
    match G::from_wire(op_code) {
        G::Equals | G::NotEquals => match value {
            None => Ok(()),
            Some(RuleValue::Number(_)) if number => Ok(()),
            Some(v) if value_matches(leaf, v) => Ok(()),
            _ => Err("the value does not match the column".to_owned()),
        },
        G::AnyOf | G::NoneOf => {
            if !number {
                return Err("the operator applies to number columns only".to_owned());
            }
            match value {
                None | Some(RuleValue::NumberSelection(_)) => Ok(()),
                _ => Err("the operator needs a list of numbers".to_owned()),
            }
        }
        G::GreaterThan | G::GreaterThanOrEqual | G::LessThan | G::LessThanOrEqual => {
            if !number {
                return Err("the operator applies to number columns only".to_owned());
            }
            match value {
                None | Some(RuleValue::Number(_)) => Ok(()),
                _ => Err("the operator needs a number".to_owned()),
            }
        }
        G::Range => {
            if !number {
                return Err("RANGE applies to number columns only".to_owned());
            }
            match value {
                None => Ok(()),
                Some(RuleValue::GetRange(r)) => {
                    if r.has_min()
                        && r.has_max()
                        && r.min_expression().is_empty()
                        && r.max_expression().is_empty()
                        && r.min() > r.max()
                    {
                        Err("RANGE needs the minimum below the maximum".to_owned())
                    } else if !r.min_expression().is_empty() || !r.max_expression().is_empty() {
                        Err("the column does not take expressions".to_owned())
                    } else {
                        Ok(())
                    }
                }
                _ => Err("RANGE needs a range".to_owned()),
            }
        }
        G::Contains | G::NotContains => {
            if *leaf != ColumnLeaf::Text {
                return Err("the operator applies to text columns only".to_owned());
            }
            match value {
                None | Some(RuleValue::String(_)) => Ok(()),
                _ => Err("the operator needs a text".to_owned()),
            }
        }
        G::Unknown => Err(format!("unknown operator {op_code} for get blocks")),
    }
}

/// Validates and filters one column block in place. A block on a column the rules do
/// not know becomes an empty placeholder (`VALIDATION_FAILED`, or `COLUMN_NOT_SUPPORTED`
/// for a column of an unsupported kind); option values a dropdown column does not offer
/// are dropped (`VALUE_DROPPED`, or `VALIDATION_FAILED` and a placeholder when none is
/// left); an operator or value that does not suit the column empties the block too. A
/// block without an operator is kept as it is.
fn validate_column_block(
    b: &mut ColumnBlock,
    set: bool,
    path: &str,
    columns: &dyn ColumnCatalog,
    issues: &mut Vec<RulesIssue>,
) {
    let column = b.column_id.clone();
    let fail = |b: &mut ColumnBlock, issues: &mut Vec<RulesIssue>, code: &str, message: String| {
        let mut issue = RulesIssue::new(code, path.to_owned(), message);
        issue.column_id.clone_from(&column);
        issues.push(issue);
        b.column_id.clear();
        b.op_code.clear();
        b.value = None;
    };
    let Some(leaf) = columns.column_leaf(&b.column_id) else {
        if columns.has_column(&b.column_id) {
            fail(
                b,
                issues,
                "COLUMN_NOT_SUPPORTED",
                format!("column {column} is not supported for rules"),
            );
        } else {
            fail(
                b,
                issues,
                "VALIDATION_FAILED",
                format!("column {column} not found"),
            );
        }
        return;
    };
    if let Some(v) = b.value.take() {
        let (kept, dropped, emptied) = filter_options(&leaf, v);
        if emptied {
            fail(
                b,
                issues,
                "VALIDATION_FAILED",
                format!(
                    "no applicable value remained for column {column} (removed: {})",
                    dropped.join(", ")
                ),
            );
            return;
        }
        for d in dropped {
            let mut issue = RulesIssue::new(
                "VALUE_DROPPED",
                path.to_owned(),
                format!("value {d} does not apply to column {column} and was removed"),
            );
            issue.column_id.clone_from(&column);
            issues.push(issue);
        }
        b.value = kept;
    }
    if b.op_code.is_empty() {
        return;
    }
    let checked = if set {
        check_set(&leaf, &b.op_code, b.value.as_ref())
    } else {
        check_get(&leaf, &b.op_code, b.value.as_ref())
    };
    if let Err(message) = checked {
        fail(b, issues, "VALIDATION_FAILED", message);
    }
}

fn validate_statements(
    list: &mut [Statement],
    path: &str,
    columns: &dyn ColumnCatalog,
    issues: &mut Vec<RulesIssue>,
) {
    for (i, s) in list.iter_mut().enumerate() {
        let p = format!("{path}[{i}]");
        match s {
            Statement::Set(b) => validate_column_block(b, true, &p, columns, issues),
            Statement::If(b) => {
                if let Some(c) = &mut b.condition {
                    validate_condition(c, &format!("{p}.condition"), columns, issues);
                }
                validate_statements(&mut b.then_blocks, &format!("{p}.then"), columns, issues);
                for (k, br) in b.else_if_branches.iter_mut().enumerate() {
                    let bp = format!("{p}.elseIf[{k}]");
                    if let Some(c) = &mut br.condition {
                        validate_condition(c, &format!("{bp}.condition"), columns, issues);
                    }
                    validate_statements(
                        &mut br.then_blocks,
                        &format!("{bp}.then"),
                        columns,
                        issues,
                    );
                }
                validate_statements(&mut b.else_blocks, &format!("{p}.else"), columns, issues);
            }
            Statement::Comment { .. } | Statement::Raw(_) => {}
        }
    }
}

fn validate_condition(
    c: &mut Condition,
    path: &str,
    columns: &dyn ColumnCatalog,
    issues: &mut Vec<RulesIssue>,
) {
    match c {
        Condition::Get(b) => validate_column_block(b, false, path, columns, issues),
        Condition::And { left, right, .. } | Condition::Or { left, right, .. } => {
            if let Some(l) = left {
                validate_condition(l, &format!("{path}.left"), columns, issues);
            }
            if let Some(r) = right {
                validate_condition(r, &format!("{path}.right"), columns, issues);
            }
        }
        Condition::Not { operand, .. } => {
            if let Some(o) = operand {
                validate_condition(o, &format!("{path}.operand"), columns, issues);
            }
        }
        Condition::Raw(_) => {}
    }
}

/// Assigns block ids: an empty id is minted; a requested id already taken by a block
/// outside the rule being written (or earlier in it) is replaced by a fresh id and
/// reported as `BLOCK_ID_CONFLICT`.
struct IdAssigner<'a> {
    taken: BTreeSet<String>,
    counter: &'a mut u64,
    issues: Vec<(String, String)>,
}

impl IdAssigner<'_> {
    fn assign(&mut self, id: &mut String) {
        if id.is_empty() {
            *id = mint(self.counter, &self.taken, "b");
        } else if self.taken.contains(id.as_str()) {
            let fresh = mint(self.counter, &self.taken, "b");
            self.issues.push((id.clone(), fresh.clone()));
            *id = fresh;
        }
        self.taken.insert(id.clone());
    }

    fn statements(&mut self, list: &mut [Statement]) {
        for s in list {
            match s {
                Statement::Set(b) => self.assign(&mut b.block_id),
                Statement::Comment { block_id, .. } => self.assign(block_id),
                Statement::If(b) => {
                    self.assign(&mut b.block_id);
                    if let Some(c) = &mut b.condition {
                        self.condition(c);
                    }
                    self.statements(&mut b.then_blocks);
                    for br in &mut b.else_if_branches {
                        if let Some(c) = &mut br.condition {
                            self.condition(c);
                        }
                        self.statements(&mut br.then_blocks);
                    }
                    self.statements(&mut b.else_blocks);
                }
                Statement::Raw(j) => self.raw(j),
            }
        }
    }

    fn condition(&mut self, c: &mut Condition) {
        match c {
            Condition::Get(b) => self.assign(&mut b.block_id),
            Condition::And {
                block_id,
                left,
                right,
            }
            | Condition::Or {
                block_id,
                left,
                right,
            } => {
                self.assign(block_id);
                for x in [left, right].into_iter().flatten() {
                    self.condition(x);
                }
            }
            Condition::Not { block_id, operand } => {
                self.assign(block_id);
                if let Some(x) = operand {
                    self.condition(x);
                }
            }
            Condition::Raw(j) => self.raw(j),
        }
    }

    fn raw(&mut self, j: &mut serde_json::Value) {
        if let Some(o) = j.as_object_mut() {
            let mut id = o
                .get("id")
                .and_then(serde_json::Value::as_str)
                .unwrap_or_default()
                .to_owned();
            self.assign(&mut id);
            o.insert("id".into(), serde_json::Value::String(id));
        }
    }
}

impl RulesWorkspace {
    /// The rule with an id.
    #[must_use]
    pub fn rule(&self, id: &str) -> Option<&Rule> {
        self.rules.iter().find(|r| r.id == id)
    }

    /// Whether any block of any rule other than `except` has this id.
    fn block_ids_except(&self, except: Option<&str>) -> BTreeSet<String> {
        let mut out = BTreeSet::new();
        for r in &self.rules {
            if Some(r.id.as_str()) == except {
                continue;
            }
            out.insert(r.id.clone());
            out.extend(rule_block_ids(r));
        }
        out
    }

    fn unique_name(&self, name: &str, except: Option<&str>) -> String {
        let used = |n: &str| {
            self.rules
                .iter()
                .any(|r| Some(r.id.as_str()) != except && r.name == n)
        };
        if name.is_empty() || !used(name) {
            return name.to_owned();
        }
        (2u64..)
            .map(|k| format!("{name} {k}"))
            .find(|n| !used(n))
            .unwrap_or_default()
    }

    /// `getRules()`.
    #[must_use]
    pub fn get_rules(&self) -> RulesResult {
        RulesResult {
            rules: self.rules.clone(),
            issues: Vec::new(),
        }
    }

    /// `itemById(id)`.
    ///
    /// # Errors
    /// An empty id or an id that names no rule.
    pub fn item_by_id(&self, id: &str) -> Result<Rule, RulesFatal> {
        if id.is_empty() {
            return Err(RulesFatal::EmptyId);
        }
        self.rule(id)
            .cloned()
            .ok_or_else(|| RulesFatal::UnknownRule(id.to_owned()))
    }

    /// `itemByIds(ids)`: an empty list means every rule; unknown ids are issues and
    /// omitted.
    #[must_use]
    pub fn item_by_ids(&self, ids: &[String]) -> RulesResult {
        if ids.is_empty() {
            return self.get_rules();
        }
        let mut out = RulesResult::default();
        for (i, id) in ids.iter().enumerate() {
            match self.rule(id) {
                Some(r) => out.rules.push(r.clone()),
                None => {
                    let mut issue = RulesIssue::new(
                        "RULE_NOT_FOUND",
                        format!("ids[{i}]"),
                        format!("no rule has the id {id}"),
                    );
                    issue.rule_id.clone_from(id);
                    out.issues.push(issue);
                }
            }
        }
        out
    }

    /// `modifyRules(input)`.
    ///
    /// # Errors
    /// A fatal error, after which the workspace is unchanged.
    pub fn modify(
        &mut self,
        input: &ModifyInput,
        columns: &dyn ColumnCatalog,
    ) -> Result<RulesResult, RulesFatal> {
        let saved = self.clone();
        let result = self.modify_inner(input, columns);
        if result.is_err() {
            *self = saved;
        }
        result
    }

    fn modify_inner(
        &mut self,
        input: &ModifyInput,
        columns: &dyn ColumnCatalog,
    ) -> Result<RulesResult, RulesFatal> {
        let mut issues = Vec::new();
        // 2. Deletes, in list order.
        // Every id requested for deletion, found or not: the reorder ignores those that
        // no longer name a rule.
        let requested_deletes: BTreeSet<&String> = input.delete_rule_ids.iter().collect();
        for (i, id) in input.delete_rule_ids.iter().enumerate() {
            if let Some(pos) = self.rules.iter().position(|r| &r.id == id) {
                self.rules.remove(pos);
            } else {
                let mut issue = RulesIssue::new(
                    "RULE_NOT_FOUND",
                    format!("deleteRuleIds[{i}]"),
                    format!("no rule has the id {id}"),
                );
                issue.rule_id.clone_from(id);
                issues.push(issue);
            }
        }
        // 3. Reorder.
        let mut reordered = false;
        if !input.ordered_rule_ids.is_empty() {
            let mut seen = BTreeSet::new();
            let mut order = Vec::new();
            let mut bad = false;
            for (i, id) in input.ordered_rule_ids.iter().enumerate() {
                if requested_deletes.contains(id) && self.rule(id).is_none() {
                    continue;
                }
                if seen.contains(id) {
                    bad = true;
                    let mut issue = RulesIssue::new(
                        "REORDER_UNKNOWN_ID",
                        format!("orderedRuleIds[{i}]"),
                        format!("the id {id} is listed more than once"),
                    );
                    issue.rule_id.clone_from(id);
                    issues.push(issue);
                    continue;
                }
                if self.rule(id).is_none() {
                    bad = true;
                    let mut issue = RulesIssue::new(
                        "REORDER_UNKNOWN_ID",
                        format!("orderedRuleIds[{i}]"),
                        format!("the id {id} is not a rule"),
                    );
                    issue.rule_id.clone_from(id);
                    issues.push(issue);
                    seen.insert(id.clone());
                    continue;
                }
                seen.insert(id.clone());
                order.push(id.clone());
            }
            let missing: Vec<String> = self
                .rules
                .iter()
                .filter(|r| !seen.contains(&r.id))
                .map(|r| r.id.clone())
                .collect();
            if !missing.is_empty() {
                bad = true;
                issues.push(RulesIssue::new(
                    "REORDER_COUNT_MISMATCH",
                    "orderedRuleIds".to_owned(),
                    format!(
                        "{} rule(s) missing from the order: {}",
                        missing.len(),
                        missing.join(", ")
                    ),
                ));
            }
            if !bad {
                let mut new_rules = Vec::with_capacity(self.rules.len());
                for id in &order {
                    if let Some(r) = self.rule(id) {
                        new_rules.push(r.clone());
                    }
                }
                self.rules = new_rules;
                reordered = true;
            }
        }
        // 4. Adds and updates, in input order.
        let mut added = Vec::new();
        let mut updated = Vec::new();
        for (i, requested) in input.rules.iter().enumerate() {
            let mut rule = requested.clone();
            let mut rule_issues = Vec::new();
            validate_statements(
                &mut rule.body,
                &format!("rules[{i}].body"),
                columns,
                &mut rule_issues,
            );
            let existing = (!rule.id.is_empty())
                .then(|| self.rules.iter().position(|r| r.id == rule.id))
                .flatten();
            let id_for_issues;
            if let Some(pos) = existing {
                // A typed rule carries every field: name, comment and active state are
                // taken from it and its body replaces the whole body, under the same id
                // and position.
                rule.name = self.unique_name(&rule.name, Some(&rule.id));
                let wanted = rule_block_ids(&rule);
                let mut assigner = IdAssigner {
                    taken: self.block_ids_except(Some(&rule.id)),
                    counter: &mut self.counter,
                    issues: Vec::new(),
                };
                assigner.statements(&mut rule.body);
                let conflicts = assigner.issues;
                self.report_ids(i, &rule, &wanted, &conflicts, &mut rule_issues);
                id_for_issues = rule.id.clone();
                self.rules[pos] = rule.clone();
                updated.push(rule);
            } else {
                if rule.id.is_empty() {
                    let taken = self.block_ids_except(None);
                    rule.id = mint(&mut self.counter, &taken, "r");
                } else if self.block_ids_except(None).contains(&rule.id) {
                    return Err(RulesFatal::NotARule(rule.id.clone()));
                }
                rule.name = self.unique_name(&rule.name, None);
                let wanted = rule_block_ids(&rule);
                let mut taken = self.block_ids_except(None);
                taken.insert(rule.id.clone());
                let mut assigner = IdAssigner {
                    taken,
                    counter: &mut self.counter,
                    issues: Vec::new(),
                };
                assigner.statements(&mut rule.body);
                let conflicts = assigner.issues;
                self.report_ids(i, &rule, &wanted, &conflicts, &mut rule_issues);
                id_for_issues = rule.id.clone();
                self.rules.push(rule.clone());
                added.push(rule);
            }
            for mut issue in rule_issues {
                issue.rule_index = Some(i);
                issue.rule_id.clone_from(&id_for_issues);
                issues.push(issue);
            }
        }
        let rules = if reordered {
            self.rules.clone()
        } else {
            added.into_iter().chain(updated).collect()
        };
        Ok(RulesResult { rules, issues })
    }

    fn report_ids(
        &self,
        index: usize,
        rule: &Rule,
        wanted: &[String],
        conflicts: &[(String, String)],
        issues: &mut Vec<RulesIssue>,
    ) {
        let _ = self;
        for (old, fresh) in conflicts {
            issues.push(RulesIssue::new(
                "BLOCK_ID_CONFLICT",
                format!("rules[{index}]"),
                format!("block id {old} is taken; {fresh} was used"),
            ));
        }
        let now: BTreeSet<String> = rule_block_ids(rule).into_iter().collect();
        for id in wanted {
            if !now.contains(id) {
                issues.push(RulesIssue::new(
                    "BLOCK_ID_NOT_PRESERVED",
                    format!("rules[{index}]"),
                    format!("block id {id} was not preserved"),
                ));
            }
        }
    }

    /// `addRule(name)`: one new active rule with an empty body and comment.
    ///
    /// # Errors
    /// As [`RulesWorkspace::modify`].
    pub fn add_rule(
        &mut self,
        name: &str,
        columns: &dyn ColumnCatalog,
    ) -> Result<(Rule, Vec<RulesIssue>), RulesFatal> {
        let mut rule = Rule::create();
        rule.name = name.to_owned();
        let r = self.modify(
            &ModifyInput {
                rules: vec![rule],
                ..ModifyInput::default()
            },
            columns,
        )?;
        let rule = r.rules.into_iter().next().unwrap_or_default();
        Ok((rule, r.issues))
    }

    /// `deleteRule(id)`: true when a rule was deleted.
    pub fn delete_rule(&mut self, id: &str) -> bool {
        let before = self.rules.len();
        self.rules.retain(|r| r.id != id);
        self.rules.len() != before
    }
}

#[cfg(test)]
mod tests {
    use super::super::model::{ColumnBlock, Statement};
    use super::*;

    struct Cols;
    impl ColumnCatalog for Cols {
        fn column_leaf(&self, id: &str) -> Option<ColumnLeaf> {
            matches!(id, "p" | "q").then_some(ColumnLeaf::Number)
        }
        fn has_column(&self, id: &str) -> bool {
            matches!(id, "p" | "q" | "prop")
        }
    }

    fn set(col: &str, op: SetOperator, v: f64) -> Statement {
        let mut b = ColumnBlock {
            column_id: col.into(),
            value: Some(RuleValue::Number(v)),
            ..ColumnBlock::default()
        };
        b.set_set_operator(op);
        Statement::Set(b)
    }

    fn named(name: &str, body: Vec<Statement>) -> Rule {
        Rule {
            name: name.into(),
            body,
            ..Rule::create()
        }
    }

    #[test]
    fn adds_mint_ids_and_deduplicate_names() {
        let mut w = RulesWorkspace::default();
        let r = w
            .modify(
                &ModifyInput {
                    rules: vec![
                        named("Gearbox", vec![set("p", SetOperator::Equals, 1.0)]),
                        named("Gearbox", vec![]),
                    ],
                    ..ModifyInput::default()
                },
                &Cols,
            )
            .unwrap();
        assert_eq!(r.rules.len(), 2);
        assert_eq!(r.rules[1].name, "Gearbox 2");
        assert!(!r.rules[0].id.is_empty());
        assert!(!rule_block_ids(&r.rules[0])[0].is_empty());
        assert!(r.issues.is_empty());
        let (third, _) = w.add_rule("Gearbox", &Cols).unwrap();
        assert_eq!(third.name, "Gearbox 3");
        assert!(third.is_active && third.body.is_empty());
    }

    #[test]
    fn validation_issues_keep_the_rule() {
        let mut w = RulesWorkspace::default();
        let r = w
            .modify(
                &ModifyInput {
                    rules: vec![named(
                        "A",
                        vec![
                            set("nope", SetOperator::Equals, 1.0),
                            set("prop", SetOperator::Equals, 1.0),
                            {
                                let mut s = set("p", SetOperator::Equals, 1.0);
                                if let Statement::Set(b) = &mut s {
                                    b.op_code = "BOGUS".into();
                                }
                                s
                            },
                        ],
                    )],
                    ..ModifyInput::default()
                },
                &Cols,
            )
            .unwrap();
        let codes: Vec<_> = r
            .issues
            .iter()
            .map(|i| (i.code.as_str(), i.path.as_str()))
            .collect();
        assert_eq!(
            codes,
            vec![
                ("VALIDATION_FAILED", "rules[0].body[0]"),
                ("COLUMN_NOT_SUPPORTED", "rules[0].body[1]"),
                ("VALIDATION_FAILED", "rules[0].body[2]"),
            ]
        );
        assert_eq!(r.issues[0].rule_index, Some(0));
        assert_eq!(w.rules.len(), 1);
    }

    #[test]
    fn deletes_then_reorder_then_updates() {
        let mut w = RulesWorkspace::default();
        let r = w
            .modify(
                &ModifyInput {
                    rules: vec![named("A", vec![]), named("B", vec![]), named("C", vec![])],
                    ..ModifyInput::default()
                },
                &Cols,
            )
            .unwrap();
        let ids: Vec<String> = r.rules.iter().map(|r| r.id.clone()).collect();
        // Delete B and an unknown id; reorder C, A.
        let r = w
            .modify(
                &ModifyInput {
                    delete_rule_ids: vec![ids[1].clone(), "zz".into()],
                    ordered_rule_ids: vec![ids[2].clone(), ids[1].clone(), ids[0].clone()],
                    ..ModifyInput::default()
                },
                &Cols,
            )
            .unwrap();
        assert_eq!(r.issues.len(), 1);
        assert_eq!(r.issues[0].code, "RULE_NOT_FOUND");
        assert_eq!(r.issues[0].path, "deleteRuleIds[1]");
        assert_eq!(
            r.rules.iter().map(|r| r.name.as_str()).collect::<Vec<_>>(),
            vec!["C", "A"]
        );
        // A partial order is a count mismatch; the reorder is skipped, updates apply.
        let mut upd = w.rule(&ids[0]).unwrap().clone();
        upd.comment = "new".into();
        let r = w
            .modify(
                &ModifyInput {
                    rules: vec![upd],
                    ordered_rule_ids: vec![ids[0].clone(), ids[0].clone()],
                    ..ModifyInput::default()
                },
                &Cols,
            )
            .unwrap();
        let codes: Vec<_> = r.issues.iter().map(|i| i.code.as_str()).collect();
        assert_eq!(codes, vec!["REORDER_UNKNOWN_ID", "REORDER_COUNT_MISMATCH"]);
        assert_eq!(r.rules.len(), 1);
        assert_eq!(w.rule(&ids[0]).unwrap().comment, "new");
        assert_eq!(w.rules[0].name, "C");
    }

    #[test]
    fn an_update_naming_a_block_is_fatal_and_undoes_the_batch() {
        let mut w = RulesWorkspace::default();
        let r = w
            .modify(
                &ModifyInput {
                    rules: vec![named("A", vec![set("p", SetOperator::Equals, 1.0)])],
                    ..ModifyInput::default()
                },
                &Cols,
            )
            .unwrap();
        let block = rule_block_ids(&r.rules[0])[0].clone();
        let before = w.clone();
        let mut bad = named("X", vec![]);
        bad.id = block;
        let e = w
            .modify(
                &ModifyInput {
                    rules: vec![named("Y", vec![]), bad],
                    ..ModifyInput::default()
                },
                &Cols,
            )
            .unwrap_err();
        assert!(matches!(e, RulesFatal::NotARule(_)));
        assert_eq!(w, before);
    }

    #[test]
    fn resubmitting_a_copy_conflicts_on_block_ids() {
        let mut w = RulesWorkspace::default();
        let r = w
            .modify(
                &ModifyInput {
                    rules: vec![named("A", vec![set("p", SetOperator::Equals, 1.0)])],
                    ..ModifyInput::default()
                },
                &Cols,
            )
            .unwrap();
        let copy = r.rules[0].cloned_copy();
        let r2 = w
            .modify(
                &ModifyInput {
                    rules: vec![copy],
                    ..ModifyInput::default()
                },
                &Cols,
            )
            .unwrap();
        let codes: Vec<_> = r2.issues.iter().map(|i| i.code.as_str()).collect();
        assert_eq!(codes, vec!["BLOCK_ID_CONFLICT", "BLOCK_ID_NOT_PRESERVED"]);
        assert_eq!(r2.rules[0].name, "A 2");
        // A new rule may take an unused id from the request.
        let mut named_id = named("Z", vec![]);
        named_id.id = "custom".into();
        let r3 = w
            .modify(
                &ModifyInput {
                    rules: vec![named_id],
                    ..ModifyInput::default()
                },
                &Cols,
            )
            .unwrap();
        assert_eq!(r3.rules[0].id, "custom");
        assert!(w.delete_rule("custom"));
        assert!(!w.delete_rule("custom"));
        assert!(matches!(w.item_by_id(""), Err(RulesFatal::EmptyId)));
        assert_eq!(
            w.item_by_ids(&["nope".into()]).issues[0].code,
            "RULE_NOT_FOUND"
        );
    }
}
