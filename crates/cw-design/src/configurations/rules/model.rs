//! The configuration-rule object model (design-structure.md §18.2, §18.3): rules,
//! statement and condition blocks, values and operators.
//!
//! Everything here is a detached value: rules and blocks do nothing until they are
//! submitted through the rules manager.

use serde_json::Value as Json;

/// `ConfigurationRuleGetOperators`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum GetOperator {
    /// An operator this version does not know, or none.
    Unknown = 0,
    /// Equal.
    Equals = 1,
    /// Not equal.
    NotEquals = 2,
    /// Greater than.
    GreaterThan = 3,
    /// Greater than or equal.
    GreaterThanOrEqual = 4,
    /// Less than.
    LessThan = 5,
    /// Less than or equal.
    LessThanOrEqual = 6,
    /// Inside a range.
    Range = 7,
    /// Contains a substring (case-insensitive).
    Contains = 8,
    /// Does not contain a substring.
    NotContains = 9,
    /// One of the selected numbers.
    AnyOf = 10,
    /// None of the selected numbers.
    NoneOf = 11,
}

/// `ConfigurationRuleSetOperators`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum SetOperator {
    /// An operator this version does not know, or none.
    Unknown = 0,
    /// Assign.
    Equals = 1,
    /// Exclude (boolean and dropdown columns only).
    NotEquals = 2,
    /// At least.
    Minimum = 3,
    /// At most.
    Maximum = 4,
    /// Inside a range with an optional step.
    Range = 5,
    /// One of the selected numbers.
    AnyOf = 6,
}

impl GetOperator {
    /// Every operator with its wire code.
    pub const WIRE: [(Self, &'static str); 11] = [
        (Self::Equals, "EQUALS"),
        (Self::NotEquals, "NOT_EQUALS"),
        (Self::GreaterThan, "GREATER_THAN"),
        (Self::GreaterThanOrEqual, "GREATER_THAN_OR_EQUAL"),
        (Self::LessThan, "LESS_THAN"),
        (Self::LessThanOrEqual, "LESS_THAN_OR_EQUAL"),
        (Self::Range, "RANGE"),
        (Self::Contains, "CONTAINS"),
        (Self::NotContains, "NOT_CONTAINS"),
        (Self::AnyOf, "ANY_OF"),
        (Self::NoneOf, "NONE_OF"),
    ];

    /// The operator a wire code names (Unknown for any other code).
    #[must_use]
    pub fn from_wire(code: &str) -> Self {
        Self::WIRE
            .iter()
            .find(|(_, c)| *c == code)
            .map_or(Self::Unknown, |(o, _)| *o)
    }

    /// The wire code (`None` for Unknown).
    #[must_use]
    pub fn wire(self) -> Option<&'static str> {
        Self::WIRE.iter().find(|(o, _)| *o == self).map(|(_, c)| *c)
    }

    /// The operator of an API value.
    #[must_use]
    pub fn from_api(value: i32) -> Option<Self> {
        if value == 0 {
            return Some(Self::Unknown);
        }
        Self::WIRE
            .iter()
            .find(|(o, _)| *o as i32 == value)
            .map(|(o, _)| *o)
    }
}

impl SetOperator {
    /// Every operator with its wire code.
    pub const WIRE: [(Self, &'static str); 6] = [
        (Self::Equals, "EQUALS"),
        (Self::NotEquals, "NOT_EQUALS"),
        (Self::Minimum, "MINIMUM"),
        (Self::Maximum, "MAXIMUM"),
        (Self::Range, "RANGE"),
        (Self::AnyOf, "ANY_OF"),
    ];

    /// The operator a wire code names (Unknown for any other code).
    #[must_use]
    pub fn from_wire(code: &str) -> Self {
        Self::WIRE
            .iter()
            .find(|(_, c)| *c == code)
            .map_or(Self::Unknown, |(o, _)| *o)
    }

    /// The wire code (`None` for Unknown).
    #[must_use]
    pub fn wire(self) -> Option<&'static str> {
        Self::WIRE.iter().find(|(o, _)| *o == self).map(|(_, c)| *c)
    }

    /// The operator of an API value.
    #[must_use]
    pub fn from_api(value: i32) -> Option<Self> {
        if value == 0 {
            return Some(Self::Unknown);
        }
        Self::WIRE
            .iter()
            .find(|(o, _)| *o as i32 == value)
            .map(|(o, _)| *o)
    }
}

/// One entry of a number selection.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct NumberSelectionEntry {
    /// The number (internal units).
    pub value: f64,
    /// Whether it is selected.
    pub is_selected: bool,
}

impl NumberSelectionEntry {
    /// `ConfigurationRuleNumberSelectionEntry.create(value, isSelected)`.
    #[must_use]
    pub const fn create(value: f64, is_selected: bool) -> Self {
        Self { value, is_selected }
    }
}

/// One bound of a get range: a literal number or an expression.
#[derive(Clone, Debug, PartialEq)]
pub enum RangeBound {
    /// A number in internal units.
    Number(f64),
    /// A parameter expression.
    Expression(String),
}

/// `ConfigurationRuleGetRangeValue`: each bound inclusive when present, open when absent.
#[derive(Clone, Debug, PartialEq)]
pub struct GetRangeValue {
    has_min: bool,
    min: f64,
    min_expression: String,
    has_max: bool,
    max: f64,
    max_expression: String,
}

impl GetRangeValue {
    /// `create(hasMin, min, hasMax, max)`: a bound whose flag is false is stored as zero.
    #[must_use]
    pub fn create(has_min: bool, min: f64, has_max: bool, max: f64) -> Self {
        Self {
            has_min,
            min: if has_min { min } else { 0.0 },
            min_expression: String::new(),
            has_max,
            max: if has_max { max } else { 0.0 },
            max_expression: String::new(),
        }
    }

    /// `hasMin`.
    #[must_use]
    pub const fn has_min(&self) -> bool {
        self.has_min
    }

    /// Setting `hasMin`: clearing it zeroes `min` and empties `minExpression`.
    pub fn set_has_min(&mut self, value: bool) {
        self.has_min = value;
        if !value {
            self.min = 0.0;
            self.min_expression.clear();
        }
    }

    /// `min`.
    #[must_use]
    pub const fn min(&self) -> f64 {
        self.min
    }

    /// Setting `min`: turns `hasMin` on and clears `minExpression`.
    pub fn set_min(&mut self, value: f64) {
        self.min = value;
        self.has_min = true;
        self.min_expression.clear();
    }

    /// `minExpression`.
    #[must_use]
    pub fn min_expression(&self) -> &str {
        &self.min_expression
    }

    /// Setting `minExpression`: a non-empty text turns `hasMin` on and sets `min` to 0;
    /// an empty text changes nothing else.
    pub fn set_min_expression(&mut self, text: &str) {
        self.min_expression = text.to_owned();
        if !text.is_empty() {
            self.has_min = true;
            self.min = 0.0;
        }
    }

    /// `hasMax`.
    #[must_use]
    pub const fn has_max(&self) -> bool {
        self.has_max
    }

    /// Setting `hasMax` (as `hasMin`).
    pub fn set_has_max(&mut self, value: bool) {
        self.has_max = value;
        if !value {
            self.max = 0.0;
            self.max_expression.clear();
        }
    }

    /// `max`.
    #[must_use]
    pub const fn max(&self) -> f64 {
        self.max
    }

    /// Setting `max` (as `min`).
    pub fn set_max(&mut self, value: f64) {
        self.max = value;
        self.has_max = true;
        self.max_expression.clear();
    }

    /// `maxExpression`.
    #[must_use]
    pub fn max_expression(&self) -> &str {
        &self.max_expression
    }

    /// Setting `maxExpression` (as `minExpression`).
    pub fn set_max_expression(&mut self, text: &str) {
        self.max_expression = text.to_owned();
        if !text.is_empty() {
            self.has_max = true;
            self.max = 0.0;
        }
    }

    /// The lower bound, when present.
    #[must_use]
    pub fn min_bound(&self) -> Option<RangeBound> {
        self.has_min.then(|| {
            if self.min_expression.is_empty() {
                RangeBound::Number(self.min)
            } else {
                RangeBound::Expression(self.min_expression.clone())
            }
        })
    }

    /// The upper bound, when present.
    #[must_use]
    pub fn max_bound(&self) -> Option<RangeBound> {
        self.has_max.then(|| {
            if self.max_expression.is_empty() {
                RangeBound::Number(self.max)
            } else {
                RangeBound::Expression(self.max_expression.clone())
            }
        })
    }

    /// A range from decoded bounds.
    #[must_use]
    pub fn from_bounds(min: Option<RangeBound>, max: Option<RangeBound>) -> Self {
        let mut r = Self::create(false, 0.0, false, 0.0);
        match min {
            Some(RangeBound::Number(v)) => r.set_min(v),
            Some(RangeBound::Expression(e)) => r.set_min_expression(&e),
            None => {}
        }
        match max {
            Some(RangeBound::Number(v)) => r.set_max(v),
            Some(RangeBound::Expression(e)) => r.set_max_expression(&e),
            None => {}
        }
        r
    }
}

/// `ConfigurationRuleSetRangeValue`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SetRangeValue {
    has_min: bool,
    min: f64,
    has_max: bool,
    max: f64,
    has_increment: bool,
    increment: f64,
}

impl SetRangeValue {
    /// `create(hasMin, min, hasMax, max, hasIncrement, increment)`: a value whose flag is
    /// false is stored as zero. `None` when no flag is set or both bounds are present
    /// with `min > max`.
    #[must_use]
    pub fn create(
        has_min: bool,
        min: f64,
        has_max: bool,
        max: f64,
        has_increment: bool,
        increment: f64,
    ) -> Option<Self> {
        if !(has_min || has_max || has_increment) || (has_min && has_max && min > max) {
            return None;
        }
        Some(Self {
            has_min,
            min: if has_min { min } else { 0.0 },
            has_max,
            max: if has_max { max } else { 0.0 },
            has_increment,
            increment: if has_increment { increment } else { 0.0 },
        })
    }

    /// A range decoded from the wire (no validation).
    #[must_use]
    pub(crate) fn decoded(min: Option<f64>, max: Option<f64>, increment: Option<f64>) -> Self {
        Self {
            has_min: min.is_some(),
            min: min.unwrap_or(0.0),
            has_max: max.is_some(),
            max: max.unwrap_or(0.0),
            has_increment: increment.is_some(),
            increment: increment.unwrap_or(0.0),
        }
    }

    /// `hasMin`.
    #[must_use]
    pub const fn has_min(&self) -> bool {
        self.has_min
    }

    /// Setting `hasMin`: clearing it zeroes `min`.
    pub fn set_has_min(&mut self, value: bool) {
        self.has_min = value;
        if !value {
            self.min = 0.0;
        }
    }

    /// `min`.
    #[must_use]
    pub const fn min(&self) -> f64 {
        self.min
    }

    /// Setting `min` turns `hasMin` on.
    pub fn set_min(&mut self, value: f64) {
        self.min = value;
        self.has_min = true;
    }

    /// `hasMax`.
    #[must_use]
    pub const fn has_max(&self) -> bool {
        self.has_max
    }

    /// Setting `hasMax`: clearing it zeroes `max`.
    pub fn set_has_max(&mut self, value: bool) {
        self.has_max = value;
        if !value {
            self.max = 0.0;
        }
    }

    /// `max`.
    #[must_use]
    pub const fn max(&self) -> f64 {
        self.max
    }

    /// Setting `max` turns `hasMax` on.
    pub fn set_max(&mut self, value: f64) {
        self.max = value;
        self.has_max = true;
    }

    /// `hasIncrement`.
    #[must_use]
    pub const fn has_increment(&self) -> bool {
        self.has_increment
    }

    /// Setting `hasIncrement`: clearing it zeroes `increment`.
    pub fn set_has_increment(&mut self, value: bool) {
        self.has_increment = value;
        if !value {
            self.increment = 0.0;
        }
    }

    /// `increment`.
    #[must_use]
    pub const fn increment(&self) -> f64 {
        self.increment
    }

    /// Setting `increment` turns `hasIncrement` on.
    pub fn set_increment(&mut self, value: f64) {
        self.increment = value;
        self.has_increment = true;
    }
}

/// A value of a get or set block.
#[derive(Clone, Debug, PartialEq)]
pub enum RuleValue {
    /// `ConfigurationRuleBooleanValue`: true means present (visible, not suppressed).
    Boolean(bool),
    /// `ConfigurationRuleNumberValue` (internal units).
    Number(f64),
    /// `ConfigurationRuleStringValue`.
    String(String),
    /// `ConfigurationRuleStringListValue` (dropdown option keys).
    StringList(Vec<String>),
    /// `ConfigurationRuleExpressionValue`.
    Expression(String),
    /// `ConfigurationRuleNumberSelectionValue`.
    NumberSelection(Vec<NumberSelectionEntry>),
    /// `ConfigurationRuleGetRangeValue`.
    GetRange(GetRangeValue),
    /// `ConfigurationRuleSetRangeValue`.
    SetRange(SetRangeValue),
    /// A value of a shape this version does not decode, kept verbatim.
    Unknown(Json),
}

/// `ConfigurationRuleGetBlock` (a condition) and `ConfigurationRuleSetBlock` (a
/// statement) share this shape; the operator is kept as its wire code so a code this
/// version does not know survives a round trip.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct ColumnBlock {
    /// The block id (empty until minted).
    pub block_id: String,
    /// The column the block reads or writes.
    pub column_id: String,
    /// The wire operator code (empty for none).
    pub op_code: String,
    /// The value.
    pub value: Option<RuleValue>,
}

impl ColumnBlock {
    /// The get operator.
    #[must_use]
    pub fn get_operator(&self) -> GetOperator {
        GetOperator::from_wire(&self.op_code)
    }

    /// The set operator.
    #[must_use]
    pub fn set_operator(&self) -> SetOperator {
        SetOperator::from_wire(&self.op_code)
    }

    /// Sets a get operator (Unknown clears the code).
    pub fn set_get_operator(&mut self, op: GetOperator) {
        self.op_code = op.wire().unwrap_or_default().to_owned();
    }

    /// Sets a set operator (Unknown clears the code).
    pub fn set_set_operator(&mut self, op: SetOperator) {
        self.op_code = op.wire().unwrap_or_default().to_owned();
    }
}

/// `ConfigurationRuleIfBranch`.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct IfBranch {
    /// The condition (`None` is a placeholder).
    pub condition: Option<Condition>,
    /// The statements run when it holds.
    pub then_blocks: Vec<Statement>,
}

/// `ConfigurationRuleIfBlock`.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct IfBlock {
    /// The block id.
    pub block_id: String,
    /// The condition (`None` is a placeholder).
    pub condition: Option<Condition>,
    /// The statements run when the condition holds.
    pub then_blocks: Vec<Statement>,
    /// The else-if branches, tested in order.
    pub else_if_branches: Vec<IfBranch>,
    /// The statements run when nothing above held.
    pub else_blocks: Vec<Statement>,
}

/// A statement: legal in a rule body and in the statement lists of if blocks.
#[derive(Clone, Debug, PartialEq)]
pub enum Statement {
    /// `ConfigurationRuleSetBlock`.
    Set(ColumnBlock),
    /// `ConfigurationRuleIfBlock`.
    If(Box<IfBlock>),
    /// `ConfigurationRuleCommentBlock`.
    Comment {
        /// The block id.
        block_id: String,
        /// The comment text.
        comment: String,
    },
    /// `ConfigurationRuleRawStatement`: a block of a kind this version does not know.
    Raw(Json),
}

/// A condition: legal only as an if condition and inside and/or/not.
#[derive(Clone, Debug, PartialEq)]
pub enum Condition {
    /// `ConfigurationRuleGetBlock`.
    Get(ColumnBlock),
    /// `ConfigurationRuleAndBlock`.
    And {
        /// The block id.
        block_id: String,
        /// The left operand (unset evaluates as false).
        left: Option<Box<Condition>>,
        /// The right operand.
        right: Option<Box<Condition>>,
    },
    /// `ConfigurationRuleOrBlock`.
    Or {
        /// The block id.
        block_id: String,
        /// The left operand.
        left: Option<Box<Condition>>,
        /// The right operand.
        right: Option<Box<Condition>>,
    },
    /// `ConfigurationRuleNotBlock`.
    Not {
        /// The block id.
        block_id: String,
        /// The operand.
        operand: Option<Box<Condition>>,
    },
    /// `ConfigurationRuleRawCondition`.
    Raw(Json),
}

impl Statement {
    /// The block id (a raw block's `id` key).
    #[must_use]
    pub fn block_id(&self) -> String {
        match self {
            Self::Set(b) => b.block_id.clone(),
            Self::If(b) => b.block_id.clone(),
            Self::Comment { block_id, .. } => block_id.clone(),
            Self::Raw(j) => raw_id(j),
        }
    }
}

impl Condition {
    /// The block id.
    #[must_use]
    pub fn block_id(&self) -> String {
        match self {
            Self::Get(b) => b.block_id.clone(),
            Self::And { block_id, .. } | Self::Or { block_id, .. } | Self::Not { block_id, .. } => {
                block_id.clone()
            }
            Self::Raw(j) => raw_id(j),
        }
    }
}

fn raw_id(j: &Json) -> String {
    j.get("id")
        .and_then(Json::as_str)
        .unwrap_or_default()
        .to_owned()
}

/// `ConfigurationRule`.
#[derive(Clone, Debug, PartialEq)]
pub struct Rule {
    /// The id (empty until submitted).
    pub id: String,
    /// The name.
    pub name: String,
    /// The comment.
    pub comment: String,
    /// Whether the engine runs the rule.
    pub is_active: bool,
    /// The statements, evaluated top to bottom.
    pub body: Vec<Statement>,
}

impl Default for Rule {
    fn default() -> Self {
        Self::create()
    }
}

impl Rule {
    /// `ConfigurationRule.create()`: empty fields, active.
    #[must_use]
    pub const fn create() -> Self {
        Self {
            id: String::new(),
            name: String::new(),
            comment: String::new(),
            is_active: true,
            body: Vec::new(),
        }
    }

    /// `clearId()`: clears the rule id only; block ids stay.
    pub fn clear_id(&mut self) {
        self.id.clear();
    }

    /// The copy a clone makes: the rule id cleared, the body deep-copied with its block
    /// ids.
    #[must_use]
    pub fn cloned_copy(&self) -> Self {
        let mut r = self.clone();
        r.clear_id();
        r
    }
}
