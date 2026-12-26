//! Running configuration rules over a row of the top table (design-structure.md §18
//! item 3).
//!
//! Each column the rules can see is an *aspect*: its current value, plus the limits that
//! set blocks have put on it so far (`min`, `max`, `step`, the allowed `values`) and which
//! rules put them there. Rules run in order on the same aspects, so limits accumulate:
//! a later rule that contradicts an earlier one fails with `ERR_CONSTRAIN`, and one that
//! only narrows or repeats it reports `INFO_CONSTRAIN`. A rule that fails is turned off
//! for the row: the aspects go back to what they were before it ran. The result is the
//! final state of every aspect a successful rule changed, and the statuses of each rule.

use std::collections::{BTreeMap, BTreeSet};

use serde::{Deserialize, Serialize};

use super::model::{ColumnBlock, Condition, GetOperator, Rule, RuleValue, SetOperator, Statement};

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

/// A set block contradicts a limit an earlier block set.
pub const ERR_CONSTRAIN: &str = "ERR_CONSTRAIN";
/// A block names a column the rules cannot read.
pub const ERR_INVALID_INPUT: &str = "ERR_INVALID_INPUT";
/// A block failed in another way.
pub const ERR_UNHANDLED: &str = "ERR_UNHANDLED";
/// A set block narrowed or repeated a limit.
pub const INFO_CONSTRAIN: &str = "INFO_CONSTRAIN";
/// A set block would change a value the configuration fixes; it was ignored.
pub const WARN_CUSTOM_CONSTRAIN: &str = "WARN_CUSTOM_CONSTRAIN";

/// Equality tolerance of number comparisons in get blocks (internal units).
const ABS_TOL: f64 = 1e-8;

/// One value of an aspect.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum AspectValue {
    /// A number (internal units).
    Number(f64),
    /// A text or an option key.
    Text(String),
    /// A yes/no value: true means present (visible, not suppressed).
    Bool(bool),
}

impl AspectValue {
    fn num(&self) -> Option<f64> {
        match self {
            Self::Number(n) => Some(*n),
            // A yes/no value counts as 0 or 1 in arithmetic comparisons.
            Self::Bool(b) => Some(f64::from(u8::from(*b))),
            Self::Text(_) => None,
        }
    }
}

/// Which limit of an aspect a status talks about.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
pub enum LimitKey {
    /// The value itself.
    Value,
    /// The allowed values.
    Values,
    /// The lower bound.
    Min,
    /// The upper bound.
    Max,
    /// The step.
    Step,
}

/// A side of a constraint conflict: one limit and its content.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum LimitData {
    /// A value.
    One(AspectValue),
    /// A list of values.
    List(Vec<AspectValue>),
    /// A bound or step.
    Number(f64),
}

/// The extra data of a constraint status: what was in place and what was asked for.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct ConstraintData {
    /// The limits in place.
    pub initial: Vec<(LimitKey, LimitData)>,
    /// The limits requested.
    pub requested: Vec<(LimitKey, LimitData)>,
    /// The rules that set the limit in conflict.
    pub constrained_by: Option<(LimitKey, Vec<String>)>,
}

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
    /// The limits involved, for constraint statuses.
    pub data: Option<ConstraintData>,
}

/// The state of one column during a run.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Aspect {
    /// The current value.
    pub value: Option<AspectValue>,
    /// The allowed values (option columns start with every option).
    pub values: Option<Vec<AspectValue>>,
    original_values: Option<Vec<AspectValue>>,
    /// The lower bound.
    pub min: Option<f64>,
    /// The upper bound.
    pub max: Option<f64>,
    /// The step.
    pub step: Option<f64>,
    /// Which rules set each limit, in order.
    constrained_by: BTreeMap<LimitKey, Vec<String>>,
    /// Option values a not-equals constraint excluded.
    pub exclude: Option<Vec<AspectValue>>,
    has_equals_constraint: bool,
    /// The value is fixed by a custom configuration: set blocks that change it are
    /// ignored with a warning.
    pub custom_constrained: bool,
}

impl Aspect {
    /// An aspect with a value.
    #[must_use]
    pub fn of(value: AspectValue) -> Self {
        Self {
            value: Some(value),
            ..Self::default()
        }
    }

    /// An option aspect: its value and every option.
    #[must_use]
    pub fn options(value: AspectValue, options: Vec<AspectValue>) -> Self {
        Self {
            value: Some(value),
            values: Some(options),
            ..Self::default()
        }
    }

    fn by(&self, k: LimitKey) -> &[String] {
        self.constrained_by.get(&k).map_or(&[], Vec::as_slice)
    }

    fn track(&mut self, k: LimitKey, rule: &str) {
        let list = self.constrained_by.entry(k).or_default();
        if !list.iter().any(|r| r == rule) {
            list.push(rule.to_owned());
        }
    }
}

/// The aspects of a row, by column id.
pub type RowData = BTreeMap<String, Aspect>;

/// Why a rule stopped.
enum Stop {
    /// A limit conflict at a block.
    Constrain(String, ConstraintData),
    /// A column the input does not have.
    InvalidInput(String),
    /// Any other failure.
    Unhandled(String),
}

fn isclose(a: f64, b: f64) -> bool {
    (a - b).abs() <= ABS_TOL
}

fn one(v: &AspectValue) -> LimitData {
    LimitData::One(v.clone())
}

fn list(v: &[AspectValue]) -> LimitData {
    LimitData::List(v.to_vec())
}

/// One rule run on one row.
struct Run<'a> {
    rule: &'a Rule,
    input: RowData,
    changed: BTreeSet<String>,
    /// `info` and `warning` statuses of the rule, in order.
    statuses: Vec<(StatusSeverity, String, String, Option<ConstraintData>)>,
    current_block: String,
}

/// Snaps a number to `base + n * step`, rounding half up, kept within the bounds.
fn snap_value_to_step(
    current: f64,
    step: f64,
    base: f64,
    min: Option<f64>,
    max: Option<f64>,
) -> f64 {
    if step == 0.0 {
        return base;
    }
    if step > 0.0 {
        let mut current = current;
        if let Some(m) = max {
            current = current.min(m);
        }
        if let Some(m) = min {
            current = current.max(m);
        }
        let n = ((current - base) / step + 0.5 + 1e-9).floor();
        let mut snapped = base + n * step;
        if max.is_some_and(|m| snapped > m + 1e-9) {
            snapped = base + (n - 1.0) * step;
        }
        if min.is_some_and(|m| snapped < m - 1e-9) {
            snapped = base + (n + 1.0) * step;
        }
        return snapped;
    }
    current
}

fn on_step(v: f64, base: f64, step: f64) -> bool {
    if step == 0.0 {
        v == base
    } else {
        let n = (v - base) / step;
        (n - n.round()).abs() < 1e-9
    }
}

impl Run<'_> {
    fn aspect(&mut self, key: &str) -> Result<&mut Aspect, Stop> {
        let block = self.current_block.clone();
        self.input.get_mut(key).ok_or(Stop::InvalidInput(block))
    }

    fn data(
        &self,
        key: &str,
        initial: Vec<(LimitKey, LimitData)>,
        requested: Vec<(LimitKey, LimitData)>,
        constrain_key: Option<LimitKey>,
    ) -> ConstraintData {
        let constrained_by = constrain_key.and_then(|k| {
            let a = self.input.get(key)?;
            if a.constrained_by.is_empty() {
                return None;
            }
            Some((k, a.constrained_by.get(&k).cloned().unwrap_or_default()))
        });
        ConstraintData {
            initial,
            requested,
            constrained_by,
        }
    }

    fn throw(
        &self,
        key: &str,
        block: &str,
        initial: Vec<(LimitKey, LimitData)>,
        requested: Vec<(LimitKey, LimitData)>,
        constrain_key: LimitKey,
    ) -> Stop {
        Stop::Constrain(
            block.to_owned(),
            self.data(key, initial, requested, Some(constrain_key)),
        )
    }

    fn info(
        &mut self,
        key: &str,
        block: &str,
        initial: Vec<(LimitKey, LimitData)>,
        requested: Vec<(LimitKey, LimitData)>,
        constrain_key: LimitKey,
    ) {
        let d = self.data(key, initial, requested, Some(constrain_key));
        self.statuses.push((
            StatusSeverity::Information,
            INFO_CONSTRAIN.to_owned(),
            block.to_owned(),
            Some(d),
        ));
    }

    fn warn_custom(&mut self, block: &str) {
        self.statuses.push((
            StatusSeverity::Warning,
            WARN_CUSTOM_CONSTRAIN.to_owned(),
            block.to_owned(),
            None,
        ));
    }

    fn finish(&mut self, key: &str, k: LimitKey, block: &str) {
        let rule = self.rule.id.clone();
        if let Some(a) = self.input.get_mut(key) {
            a.track(k, &rule);
        }
        let _ = block;
        self.changed.insert(key.to_owned());
    }

    // ---------------------------------------------------------------- conditions

    fn condition(&mut self, c: Option<&Condition>) -> Result<bool, Stop> {
        let Some(c) = c else {
            return Ok(false);
        };
        match c {
            Condition::Get(b) => self.get(b),
            // Python's `and` / `or`: the right side runs only when needed.
            Condition::And { left, right, .. } => {
                Ok(self.condition(left.as_deref())? && self.condition(right.as_deref())?)
            }
            Condition::Or { left, right, .. } => {
                Ok(self.condition(left.as_deref())? || self.condition(right.as_deref())?)
            }
            Condition::Not { operand, .. } => Ok(!self.condition(operand.as_deref())?),
            Condition::Raw(_) => Ok(false),
        }
    }

    fn get(&mut self, b: &ColumnBlock) -> Result<bool, Stop> {
        let op = b.get_operator();
        let Some(value) = b.value.as_ref().filter(|_| op != GetOperator::Unknown) else {
            self.current_block.clone_from(&b.block_id);
            return Ok(false);
        };
        // The comparison is evaluated before the block becomes current.
        let cell = self
            .input
            .get(&b.column_id)
            .ok_or_else(|| Stop::InvalidInput(self.current_block.clone()))?
            .value
            .clone();
        let r = self.compare(cell.as_ref(), op, value);
        let r = r.map_err(|()| Stop::Unhandled(self.current_block.clone()))?;
        self.current_block.clone_from(&b.block_id);
        Ok(r)
    }

    /// A get comparison; `Err` where the comparison itself fails.
    fn compare(
        &self,
        cell: Option<&AspectValue>,
        op: GetOperator,
        value: &RuleValue,
    ) -> Result<bool, ()> {
        use GetOperator as G;
        let cell = cell.ok_or(())?;
        let num = |v: &AspectValue| v.num().ok_or(());
        match value {
            RuleValue::GetRange(r) => {
                if op != G::Range {
                    return Err(());
                }
                let x = num(cell)?;
                let bound = |b| match b {
                    Some(super::model::RangeBound::Number(n)) => Ok(Some(n)),
                    Some(super::model::RangeBound::Expression(_)) => Err(()),
                    None => Ok(None),
                };
                let lo = bound(r.min_bound())?;
                let hi = bound(r.max_bound())?;
                Ok(
                    (lo.unwrap_or(f64::NEG_INFINITY) <= x && x <= hi.unwrap_or(f64::INFINITY))
                        || lo.is_some_and(|l| isclose(x, l))
                        || hi.is_some_and(|h| isclose(x, h)),
                )
            }
            RuleValue::NumberSelection(entries) => {
                let x = num(cell)?;
                let hit = entries
                    .iter()
                    .filter(|e| e.is_selected)
                    .any(|e| isclose(x, e.value));
                match op {
                    G::AnyOf => Ok(hit),
                    G::NoneOf => Ok(!hit),
                    _ => Err(()),
                }
            }
            RuleValue::Number(v) => {
                let x = num(cell)?;
                Ok(match op {
                    G::Equals => isclose(x, *v),
                    G::NotEquals => !isclose(x, *v),
                    G::GreaterThanOrEqual => x >= *v || isclose(x, *v),
                    G::LessThanOrEqual => x <= *v || isclose(x, *v),
                    G::GreaterThan => x > *v && !isclose(x, *v),
                    G::LessThan => x < *v && !isclose(x, *v),
                    _ => return Err(()),
                })
            }
            RuleValue::Boolean(v) => match op {
                G::Equals => Ok(*cell == AspectValue::Bool(*v)),
                G::NotEquals => Ok(*cell != AspectValue::Bool(*v)),
                _ => Err(()),
            },
            RuleValue::String(s) => {
                // Text comparisons ignore case.
                let AspectValue::Text(x) = cell else {
                    return Err(());
                };
                let (x, s) = (x.to_lowercase(), s.to_lowercase());
                match op {
                    G::Equals => Ok(x == s),
                    G::NotEquals => Ok(x != s),
                    G::Contains => Ok(x.contains(&s)),
                    G::NotContains => Ok(!x.contains(&s)),
                    _ => Err(()),
                }
            }
            RuleValue::StringList(l) => {
                let hit = l.iter().any(|k| *cell == AspectValue::Text(k.clone()));
                match op {
                    G::Equals => Ok(hit),
                    G::NotEquals => Ok(!hit),
                    _ => Err(()),
                }
            }
            // Values the rule code cannot express fail when the block runs.
            RuleValue::Expression(_) | RuleValue::SetRange(_) | RuleValue::Unknown(_) => Err(()),
        }
    }

    // ---------------------------------------------------------------- statements

    fn statements(&mut self, list: &[Statement]) -> Result<(), Stop> {
        for s in list {
            match s {
                Statement::Set(b) => self.set(b)?,
                Statement::If(b) => {
                    if self.condition(b.condition.as_ref())? {
                        self.statements(&b.then_blocks)?;
                        continue;
                    }
                    let mut done = false;
                    for br in &b.else_if_branches {
                        if self.condition(br.condition.as_ref())? {
                            self.statements(&br.then_blocks)?;
                            done = true;
                            break;
                        }
                    }
                    if !done {
                        self.statements(&b.else_blocks)?;
                    }
                }
                Statement::Comment { .. } | Statement::Raw(_) => {}
            }
        }
        Ok(())
    }

    fn set(&mut self, b: &ColumnBlock) -> Result<(), Stop> {
        let op = b.set_operator();
        let (Some(value), false) = (b.value.as_ref(), op == SetOperator::Unknown) else {
            return Ok(());
        };
        let key = b.column_id.as_str();
        let block = b.block_id.as_str();
        match (op, value) {
            (SetOperator::Equals | SetOperator::NotEquals, RuleValue::StringList(l)) => {
                let values = l.iter().cloned().map(AspectValue::Text).collect();
                self.set_dropdown(key, values, op != SetOperator::Equals, block)
            }
            (SetOperator::Equals | SetOperator::NotEquals, RuleValue::String(s))
                if self.is_options(key) =>
            {
                self.set_dropdown(
                    key,
                    vec![AspectValue::Text(s.clone())],
                    op != SetOperator::Equals,
                    block,
                )
            }
            (SetOperator::Equals, RuleValue::Boolean(v)) => {
                self.set_value(key, AspectValue::Bool(*v), block)
            }
            (SetOperator::NotEquals, RuleValue::Boolean(v)) => {
                self.set_value(key, AspectValue::Bool(!*v), block)
            }
            (SetOperator::Equals, RuleValue::Number(v)) => self.set_number(key, *v, block),
            (SetOperator::Minimum, RuleValue::Number(v)) => {
                self.set_bound(key, *v, true, None, block)
            }
            (SetOperator::Maximum, RuleValue::Number(v)) => {
                self.set_bound(key, *v, false, None, block)
            }
            (SetOperator::AnyOf, RuleValue::NumberSelection(entries)) => {
                let values: Vec<f64> = entries
                    .iter()
                    .filter(|e| e.is_selected)
                    .map(|e| e.value)
                    .collect();
                if values.is_empty() {
                    return Ok(());
                }
                self.set_number_list(key, values, block)
            }
            (SetOperator::Range, RuleValue::SetRange(r)) => {
                let min = r.has_min().then(|| r.min());
                let max = r.has_max().then(|| r.max());
                if let Some(v) = min {
                    self.set_bound(key, v, true, None, block)?;
                }
                if let Some(v) = max {
                    self.set_bound(key, v, false, None, block)?;
                }
                if r.has_increment() {
                    self.set_step(key, r.increment(), min, max, block)?;
                }
                Ok(())
            }
            // A text column takes the text (an expression is taken as its text).
            (SetOperator::Equals, RuleValue::String(s) | RuleValue::Expression(s)) => {
                self.set_value(key, AspectValue::Text(s.clone()), block)
            }
            // The rule code has no form for any other combination: the block does nothing.
            _ => Ok(()),
        }
    }

    fn is_options(&self, key: &str) -> bool {
        self.input
            .get(key)
            .is_some_and(|a| a.values.is_some() && matches!(a.value, Some(AspectValue::Text(_))))
    }

    /// Fixes a yes/no or text value (`set_boolean`, `set_text`).
    fn set_value(&mut self, key: &str, v: AspectValue, block: &str) -> Result<(), Stop> {
        self.current_block = block.to_owned();
        let a = self.aspect(key)?.clone();
        if a.custom_constrained && a.value.as_ref().is_some_and(|x| *x != v) {
            self.warn_custom(block);
            return Ok(());
        }
        if !a.by(LimitKey::Value).is_empty() && a.value.as_ref() != Some(&v) {
            let cur = a.value.clone().unwrap_or(AspectValue::Bool(false));
            return Err(self.throw(
                key,
                block,
                vec![(LimitKey::Value, one(&cur))],
                vec![(LimitKey::Value, one(&v))],
                LimitKey::Value,
            ));
        }
        self.aspect(key)?.value = Some(v);
        self.finish(key, LimitKey::Value, block);
        Ok(())
    }

    /// `set_number`.
    fn set_number(&mut self, key: &str, v: f64, block: &str) -> Result<(), Stop> {
        self.current_block = block.to_owned();
        let a = self.aspect(key)?.clone();
        let req = vec![(LimitKey::Value, one(&AspectValue::Number(v)))];
        if a.custom_constrained
            && a.value
                .as_ref()
                .is_some_and(|x| *x != AspectValue::Number(v))
        {
            self.warn_custom(block);
            return Ok(());
        }
        let cur = a.value.clone().unwrap_or(AspectValue::Number(0.0));
        if !a.by(LimitKey::Value).is_empty() && cur != AspectValue::Number(v) {
            return Err(self.throw(
                key,
                block,
                vec![(LimitKey::Value, one(&cur))],
                req,
                LimitKey::Value,
            ));
        }
        if let Some(m) = a.min
            && v < m
        {
            return Err(self.throw(
                key,
                block,
                vec![(LimitKey::Min, LimitData::Number(m))],
                req,
                LimitKey::Min,
            ));
        }
        if let Some(m) = a.max
            && v > m
        {
            return Err(self.throw(
                key,
                block,
                vec![(LimitKey::Max, LimitData::Number(m))],
                req,
                LimitKey::Max,
            ));
        }
        if let Some(step) = a.step {
            let base = a.min.unwrap_or(0.0);
            if !on_step(v, base, step) {
                let shown = a.value.clone().unwrap_or(AspectValue::Number(0.0));
                return Err(self.throw(
                    key,
                    block,
                    vec![
                        (LimitKey::Step, LimitData::Number(step)),
                        (LimitKey::Value, one(&shown)),
                    ],
                    req,
                    LimitKey::Step,
                ));
            }
        }
        if let Some(values) = &a.values
            && !values.contains(&AspectValue::Number(v))
        {
            return Err(self.throw(
                key,
                block,
                vec![(LimitKey::Values, list(values))],
                req,
                LimitKey::Values,
            ));
        }
        let rule = self.rule.id.clone();
        let a = self.aspect(key)?;
        a.value = Some(AspectValue::Number(v));
        a.track(LimitKey::Value, &rule);
        a.min = None;
        a.max = None;
        if a.step.take().is_some() {
            a.constrained_by.remove(&LimitKey::Step);
        }
        if a.values.take().is_some() {
            a.constrained_by.remove(&LimitKey::Values);
        }
        self.changed.insert(key.to_owned());
        Ok(())
    }

    /// `set_min_value` (`is_min`) and `set_max_value`.
    fn set_bound(
        &mut self,
        key: &str,
        v: f64,
        is_min: bool,
        _unused: Option<()>,
        block: &str,
    ) -> Result<(), Stop> {
        self.current_block = block.to_owned();
        let (own, other) = if is_min {
            (LimitKey::Min, LimitKey::Max)
        } else {
            (LimitKey::Max, LimitKey::Min)
        };
        let a = self.aspect(key)?.clone();
        let req = vec![(own, LimitData::Number(v))];
        let value = a.value.as_ref().and_then(AspectValue::num);
        if a.custom_constrained && value.is_some_and(|x| if is_min { v > x } else { v < x }) {
            self.warn_custom(block);
            return Ok(());
        }
        if let Some(allowed) = &a.values {
            let valid = allowed.iter().any(|x| {
                x.num()
                    .is_some_and(|n| if is_min { n >= v } else { n <= v })
            });
            if !valid {
                return Err(self.throw(
                    key,
                    block,
                    vec![(LimitKey::Values, list(allowed))],
                    req,
                    LimitKey::Values,
                ));
            }
        }
        let own_now = if is_min { a.min } else { a.max };
        let other_now = if is_min { a.max } else { a.min };
        if let Some(m) = own_now
            && (if is_min { v < m } else { v > m })
        {
            return Err(self.throw(key, block, vec![(own, LimitData::Number(m))], req, own));
        }
        if let Some(m) = other_now
            && (if is_min { v > m } else { v < m })
        {
            return Err(self.throw(key, block, vec![(other, LimitData::Number(m))], req, other));
        }
        if let Some(m) = own_now
            && (if is_min { v > m } else { v < m })
        {
            self.info(
                key,
                block,
                vec![(own, LimitData::Number(m))],
                req.clone(),
                own,
            );
        }
        if !a.by(LimitKey::Value).is_empty() {
            let cur = a.value.clone().unwrap_or(AspectValue::Number(0.0));
            let init = vec![(LimitKey::Value, one(&cur))];
            let x = cur.num().unwrap_or(0.0);
            if if is_min { x < v } else { x > v } {
                return Err(self.throw(key, block, init, req, LimitKey::Value));
            }
            self.info(key, block, init, req, LimitKey::Value);
            return Ok(());
        }
        let a = self.aspect(key)?;
        if let Some(x) = a.value.as_ref().and_then(AspectValue::num) {
            if is_min && x < v {
                a.value = Some(AspectValue::Number(v));
            } else if !is_min && x > v {
                let snapped = match a.step {
                    Some(step) => snap_value_to_step(x, step, a.min.unwrap_or(0.0), a.min, Some(v)),
                    None => v,
                };
                a.value = Some(AspectValue::Number(snapped));
            }
        }
        if is_min {
            a.min = Some(v);
            // A new lower bound is the base of the step grid.
            if let (Some(step), Some(x)) = (a.step, a.value.as_ref().and_then(AspectValue::num)) {
                a.value = Some(AspectValue::Number(snap_value_to_step(
                    x,
                    step,
                    v,
                    Some(v),
                    a.max,
                )));
            }
        } else {
            a.max = Some(v);
        }
        if let Some(step) = a.step {
            let (lo, hi) = (a.min, a.max);
            self.check_step_single_increment(key, block, step, lo, hi);
        }
        self.finish(key, own, block);
        Ok(())
    }

    fn check_step_single_increment(
        &mut self,
        key: &str,
        block: &str,
        step: f64,
        lo: Option<f64>,
        hi: Option<f64>,
    ) {
        if let (Some(lo), Some(hi)) = (lo, hi)
            && (hi - lo).abs() < step.abs()
        {
            self.info(
                key,
                block,
                vec![
                    (LimitKey::Min, LimitData::Number(lo)),
                    (LimitKey::Max, LimitData::Number(hi)),
                    (LimitKey::Step, LimitData::Number(step)),
                ],
                vec![(LimitKey::Step, LimitData::Number(step))],
                LimitKey::Step,
            );
        }
    }

    /// `set_step_value`; `min_being_set` / `max_being_set` are the bounds of the same
    /// range block.
    fn set_step(
        &mut self,
        key: &str,
        step: f64,
        min_being_set: Option<f64>,
        max_being_set: Option<f64>,
        block: &str,
    ) -> Result<(), Stop> {
        self.current_block = block.to_owned();
        let a = self.aspect(key)?.clone();
        let req = vec![(LimitKey::Step, LimitData::Number(step))];
        let value = a.value.as_ref().and_then(AspectValue::num);
        if a.custom_constrained
            && let Some(x) = value
        {
            let base = a.min.unwrap_or(0.0);
            if (snap_value_to_step(x, step, base, a.min, a.max) - x).abs() > 1e-9 {
                self.warn_custom(block);
                return Ok(());
            }
        }
        if let Some(allowed) = &a.values {
            let base = a.min.unwrap_or(0.0);
            let valid = allowed
                .iter()
                .any(|x| x.num().is_some_and(|n| on_step(n, base, step)));
            if !valid {
                return Err(self.throw(
                    key,
                    block,
                    vec![(LimitKey::Values, list(allowed))],
                    req,
                    LimitKey::Values,
                ));
            }
        }
        if !a.by(LimitKey::Step).is_empty() && a.step != Some(step) {
            let cur = a.step.unwrap_or(0.0);
            return Err(self.throw(
                key,
                block,
                vec![(LimitKey::Step, LimitData::Number(cur))],
                req,
                LimitKey::Step,
            ));
        }
        if !a.by(LimitKey::Value).is_empty()
            && let Some(cur) = a.value.clone()
        {
            let x = cur.num().unwrap_or(0.0);
            let base = a.min.unwrap_or(0.0);
            let init = vec![(LimitKey::Value, one(&cur))];
            if (snap_value_to_step(x, step, base, a.min, a.max) - x).abs() > 1e-9 {
                return Err(self.throw(key, block, init, req, LimitKey::Value));
            }
            self.info(key, block, init, req, LimitKey::Value);
            return Ok(());
        }
        self.check_step_single_increment(key, block, step, a.min, a.max);
        let a = self.aspect(key)?;
        a.step = Some(step);
        if let Some(x) = a.value.as_ref().and_then(AspectValue::num) {
            let base = min_being_set.or(a.min).unwrap_or(0.0);
            let lo = min_being_set.or(a.min);
            let hi = max_being_set.or(a.max);
            a.value = Some(AspectValue::Number(snap_value_to_step(
                x, step, base, lo, hi,
            )));
        }
        self.finish(key, LimitKey::Step, block);
        Ok(())
    }

    /// `set_number_list` (any of).
    fn set_number_list(&mut self, key: &str, values: Vec<f64>, block: &str) -> Result<(), Stop> {
        self.current_block = block.to_owned();
        let a = self.aspect(key)?.clone();
        let asked: Vec<AspectValue> = values.iter().map(|v| AspectValue::Number(*v)).collect();
        let req = vec![(LimitKey::Values, list(&asked))];
        if let Some(fixed) = a.value.clone() {
            if !a.by(LimitKey::Value).is_empty() {
                let init = vec![(LimitKey::Value, one(&fixed))];
                if !asked.contains(&fixed) {
                    return Err(self.throw(key, block, init, req, LimitKey::Value));
                }
                self.info(key, block, init, req, LimitKey::Value);
                return Ok(());
            }
            if a.custom_constrained && !asked.contains(&fixed) {
                self.warn_custom(block);
                return Ok(());
            }
        }
        let mut candidate = values.clone();
        let mut filter = |run: &mut Self,
                          keep: &dyn Fn(f64) -> bool,
                          k: LimitKey,
                          init: LimitData|
         -> Result<(), Stop> {
            let before = candidate.len();
            candidate.retain(|v| keep(*v));
            let init = vec![(k, init)];
            if candidate.is_empty() {
                return Err(run.throw(key, block, init, req.clone(), k));
            }
            if candidate.len() != before {
                run.info(key, block, init, req.clone(), k);
            }
            Ok(())
        };
        if let Some(m) = a.min {
            filter(self, &|v| v >= m, LimitKey::Min, LimitData::Number(m))?;
        }
        if let Some(m) = a.max {
            filter(self, &|v| v <= m, LimitKey::Max, LimitData::Number(m))?;
        }
        if let Some(step) = a.step {
            let base = a.min.unwrap_or(0.0);
            filter(
                self,
                &|v| on_step(v, base, step),
                LimitKey::Step,
                LimitData::Number(step),
            )?;
        }
        if let Some(existing) = &a.values {
            let ex = existing.clone();
            filter(
                self,
                &|v| ex.contains(&AspectValue::Number(v)),
                LimitKey::Values,
                list(existing),
            )?;
        }
        let candidate: Vec<AspectValue> = candidate.into_iter().map(AspectValue::Number).collect();
        let a = self.aspect(key)?;
        if !a.value.as_ref().is_some_and(|v| candidate.contains(v)) {
            a.value = candidate.first().cloned();
        }
        a.values = Some(candidate);
        self.finish(key, LimitKey::Values, block);
        Ok(())
    }

    /// `set_dropdown`: equals (`exclude` false) or not equals.
    fn set_dropdown(
        &mut self,
        key: &str,
        asked: Vec<AspectValue>,
        exclude: bool,
        block: &str,
    ) -> Result<(), Stop> {
        self.current_block = block.to_owned();
        let block_id = block.to_owned();
        let a = self.aspect(key)?;
        // An option aspect without an option list fails like a missing column.
        if a.values.is_none() || a.value.is_none() {
            return Err(Stop::InvalidInput(block_id));
        }
        if a.original_values.is_none() {
            a.original_values = Some(a.values.clone().unwrap_or_default());
        }
        let a = a.clone();
        let excluded = if exclude { asked.clone() } else { Vec::new() };
        let aspect_values: Vec<AspectValue> = if exclude {
            a.original_values
                .clone()
                .unwrap_or_default()
                .into_iter()
                .filter(|x| !asked.contains(x))
                .collect()
        } else {
            asked
        };
        let current = a.values.clone().unwrap_or_default();
        let selected: Vec<AspectValue> = current
            .iter()
            .filter(|x| aspect_values.contains(x))
            .cloned()
            .collect();
        if selected.is_empty() {
            if a.custom_constrained {
                self.warn_custom(block);
                return Ok(());
            }
            return Err(self.throw(
                key,
                block,
                vec![(LimitKey::Values, list(&current))],
                vec![(LimitKey::Values, list(&aspect_values))],
                LimitKey::Values,
            ));
        }
        let new_value = if a.value.as_ref().is_some_and(|v| selected.contains(v)) {
            a.value.clone()
        } else {
            selected.first().cloned()
        };
        if aspect_values.iter().any(|v| !current.contains(v)) {
            self.info(
                key,
                block,
                vec![(LimitKey::Values, list(&current))],
                vec![(LimitKey::Values, list(&aspect_values))],
                LimitKey::Values,
            );
        }
        let rule = self.rule.id.clone();
        let a = self.aspect(key)?;
        a.value = new_value;
        a.values = Some(selected);
        a.track(LimitKey::Values, &rule);
        if exclude {
            if !a.has_equals_constraint {
                let ex = a.exclude.get_or_insert_with(Vec::new);
                for v in excluded {
                    if !ex.contains(&v) {
                        ex.push(v);
                    }
                }
            }
        } else {
            a.has_equals_constraint = true;
            a.exclude = None;
        }
        self.changed.insert(key.to_owned());
        Ok(())
    }
}

/// The outcome of running the rules on a row.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct RowOutcome {
    /// The final state of every aspect a successful rule changed.
    pub changed: BTreeMap<String, Aspect>,
    /// The statuses of the row.
    pub statuses: Vec<RuleStatus>,
}

fn status_message(code: &str, data: Option<&ConstraintData>) -> String {
    let name = |k: LimitKey| match k {
        LimitKey::Value => "value",
        LimitKey::Values => "allowed values",
        LimitKey::Min => "minimum",
        LimitKey::Max => "maximum",
        LimitKey::Step => "increment",
    };
    let keys = |side: &[(LimitKey, LimitData)]| {
        side.iter()
            .map(|(k, _)| name(*k))
            .collect::<Vec<_>>()
            .join(" and ")
    };
    match (code, data) {
        (ERR_CONSTRAIN, Some(d)) => format!(
            "The requested {} conflicts with the {} an earlier block set; the rule is off for this configuration.",
            keys(&d.requested),
            keys(&d.initial)
        ),
        (INFO_CONSTRAIN, Some(d)) => format!(
            "The requested {} was combined with the {} already in place.",
            keys(&d.requested),
            keys(&d.initial)
        ),
        (WARN_CUSTOM_CONSTRAIN, _) => {
            "The configuration fixes this value; the block was ignored.".to_owned()
        }
        (ERR_INVALID_INPUT, _) => {
            "The block uses a column the rules cannot read; the rule is off for this configuration."
                .to_owned()
        }
        _ => "The rule failed; it is off for this configuration.".to_owned(),
    }
}

/// Runs every active rule, in order, on one row's aspects.
#[must_use]
pub fn run_row(rules: &[Rule], row: &str, input: &RowData) -> RowOutcome {
    let mut data = input.clone();
    let mut changed: BTreeSet<String> = BTreeSet::new();
    let mut statuses = Vec::new();
    for rule in rules.iter().filter(|r| r.is_active) {
        let mut run = Run {
            rule,
            input: data.clone(),
            changed: BTreeSet::new(),
            statuses: Vec::new(),
            current_block: rule.id.clone(),
        };
        let result = run.statements(&rule.body);
        let mut push = |severity, code: &str, block: String, d: Option<ConstraintData>| {
            statuses.push(RuleStatus {
                severity,
                code: code.to_owned(),
                message: status_message(code, d.as_ref()),
                rule_id: rule.id.clone(),
                configuration_id: row.to_owned(),
                block_id: block,
                data: d,
            });
        };
        match result {
            Ok(()) => {
                for (sev, code, block, d) in run.statuses {
                    push(sev, &code, block, d);
                }
                data = run.input;
                changed.extend(run.changed);
            }
            Err(stop) => {
                // The rule is off for this row: the aspects return to what they were.
                match stop {
                    Stop::Constrain(block, d) => {
                        for (sev, code, b, x) in run.statuses {
                            push(sev, &code, b, x);
                        }
                        push(StatusSeverity::Error, ERR_CONSTRAIN, block, Some(d));
                    }
                    Stop::InvalidInput(block) => {
                        push(StatusSeverity::Error, ERR_INVALID_INPUT, block, None);
                    }
                    Stop::Unhandled(block) => {
                        push(StatusSeverity::Error, ERR_UNHANDLED, block, None)
                    }
                }
            }
        }
    }
    RowOutcome {
        changed: changed
            .into_iter()
            .filter_map(|k| data.get(&k).cloned().map(|a| (k, a)))
            .collect(),
        statuses,
    }
}
