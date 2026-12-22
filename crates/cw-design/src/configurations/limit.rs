//! `ConfigurationRuleLimit` and `CustomConfigurationValues` (design-structure.md §17.8).
//!
//! A rule limit is a detached value that carries no meaning of its own: nothing checks
//! that a string is a valid option or that a range fits a column. The factories check the
//! value type of each argument they read (a wrong type fails with code 3); the range
//! factories do not require either bound.

use std::collections::BTreeMap;

use crate::error::{DesignError, DesignResult, api};

/// `ConfigurationRuleLimitValueTypes`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum RuleLimitValueType {
    /// A literal string.
    String = 0,
    /// A real in internal units.
    Real = 1,
    /// A boolean.
    Boolean = 2,
    /// An integer.
    Integer = 3,
    /// A real range.
    RealRange = 4,
    /// An integer range.
    IntegerRange = 5,
    /// A string array.
    StringArray = 6,
    /// A real array.
    RealArray = 7,
    /// A parameter expression.
    Expression = 8,
}

/// A tagged factory argument, as the factory map carries it.
#[derive(Clone, Debug, PartialEq)]
pub enum LimitArgument {
    /// A boolean.
    Bool(bool),
    /// A double.
    Double(f64),
    /// An integer.
    Int(i64),
    /// A string.
    String(String),
    /// A string array.
    Strings(Vec<String>),
    /// A double array.
    Doubles(Vec<f64>),
}

/// `ConfigurationRuleLimit`.
#[derive(Clone, Debug, PartialEq)]
pub struct RuleLimit {
    value_type: RuleLimitValueType,
    string_value: String,
    real_value: f64,
    bool_value: bool,
    int_value: i64,
    has_min: bool,
    min: f64,
    has_max: bool,
    max: f64,
    has_increment: bool,
    increment: f64,
    strings: Vec<String>,
    reals: Vec<f64>,
    is_inclusive: bool,
}

fn bad(name: &str) -> DesignError {
    DesignError::bad_call(format!("the argument {name} has the wrong type"))
}

fn arg_bool(a: &LimitArgument, name: &str) -> DesignResult<bool> {
    match a {
        LimitArgument::Bool(b) => Ok(*b),
        _ => Err(bad(name)),
    }
}

fn arg_double(a: &LimitArgument, name: &str) -> DesignResult<f64> {
    match a {
        LimitArgument::Double(v) => Ok(*v),
        _ => Err(bad(name)),
    }
}

fn arg_int(a: &LimitArgument, name: &str) -> DesignResult<i64> {
    match a {
        LimitArgument::Int(v) => Ok(*v),
        _ => Err(bad(name)),
    }
}

impl RuleLimit {
    fn blank(value_type: RuleLimitValueType) -> Self {
        Self {
            value_type,
            string_value: String::new(),
            real_value: 0.0,
            bool_value: false,
            int_value: 0,
            has_min: false,
            min: 0.0,
            has_max: false,
            max: 0.0,
            has_increment: false,
            increment: 0.0,
            strings: Vec::new(),
            reals: Vec::new(),
            is_inclusive: true,
        }
    }

    /// The registered factory: reads the arguments by key and checks each one's type.
    ///
    /// # Errors
    /// Code 3 when an argument has the wrong type or no factory key is present.
    pub fn factory(args: &[(&str, LimitArgument)]) -> DesignResult<Self> {
        api(|| {
            let get = |k: &str| args.iter().find(|(n, _)| *n == k).map(|(_, v)| v);
            if let Some(v) = get("real") {
                let mut l = Self::blank(RuleLimitValueType::Real);
                l.real_value = arg_double(v, "real")?;
                return Ok(l);
            }
            if let Some(v) = get("string") {
                let LimitArgument::String(s) = v else {
                    return Err(bad("string"));
                };
                let mut l = Self::blank(RuleLimitValueType::String);
                l.string_value.clone_from(s);
                return Ok(l);
            }
            if let Some(v) = get("expression") {
                let LimitArgument::String(s) = v else {
                    return Err(bad("expression"));
                };
                let mut l = Self::blank(RuleLimitValueType::Expression);
                l.string_value.clone_from(s);
                return Ok(l);
            }
            if let Some(v) = get("bool") {
                let mut l = Self::blank(RuleLimitValueType::Boolean);
                l.bool_value = arg_bool(v, "bool")?;
                return Ok(l);
            }
            if let Some(v) = get("int") {
                let mut l = Self::blank(RuleLimitValueType::Integer);
                l.int_value = arg_int(v, "int")?;
                return Ok(l);
            }
            if let Some(v) = get("strings") {
                let LimitArgument::Strings(s) = v else {
                    return Err(bad("strings"));
                };
                let mut l = Self::blank(RuleLimitValueType::StringArray);
                l.strings.clone_from(s);
                return Ok(l);
            }
            if let Some(v) = get("reals") {
                let LimitArgument::Doubles(s) = v else {
                    return Err(bad("reals"));
                };
                let mut l = Self::blank(RuleLimitValueType::RealArray);
                l.reals.clone_from(s);
                return Ok(l);
            }
            if get("hasMinValue").is_some() {
                let mut l = Self::blank(RuleLimitValueType::RealRange);
                let need = |k: &str| get(k).ok_or_else(|| bad(k));
                l.has_min = arg_bool(need("hasMinValue")?, "hasMinValue")?;
                let min = arg_double(need("minValue")?, "minValue")?;
                l.has_max = arg_bool(need("hasMaxValue")?, "hasMaxValue")?;
                let max = arg_double(need("maxValue")?, "maxValue")?;
                let inc = arg_double(need("increment")?, "increment")?;
                l.min = if l.has_min { min } else { 0.0 };
                l.max = if l.has_max { max } else { 0.0 };
                // Zero, negative and near-zero increments are absent.
                if inc > 1e-9 {
                    l.has_increment = true;
                    l.increment = inc;
                }
                return Ok(l);
            }
            if get("hasMinInt").is_some() {
                let mut l = Self::blank(RuleLimitValueType::IntegerRange);
                let need = |k: &str| get(k).ok_or_else(|| bad(k));
                l.has_min = arg_bool(need("hasMinInt")?, "hasMinInt")?;
                let min = arg_int(need("minIntValue")?, "minIntValue")?;
                l.has_max = arg_bool(need("hasMaxInt")?, "hasMaxInt")?;
                let max = arg_int(need("maxIntValue")?, "maxIntValue")?;
                let inc = arg_int(need("intIncrement")?, "intIncrement")?;
                l.min = if l.has_min { min as f64 } else { 0.0 };
                l.max = if l.has_max { max as f64 } else { 0.0 };
                // Only a zero increment is absent; a negative one is kept.
                if inc != 0 {
                    l.has_increment = true;
                    l.increment = inc as f64;
                }
                return Ok(l);
            }
            Err(DesignError::bad_call("no limit value was given"))
        })
    }

    /// `createByReal`.
    #[must_use]
    pub fn create_by_real(value: f64) -> Self {
        let mut l = Self::blank(RuleLimitValueType::Real);
        l.real_value = value;
        l
    }

    /// `createByString` (a literal).
    #[must_use]
    pub fn create_by_string(value: &str) -> Self {
        let mut l = Self::blank(RuleLimitValueType::String);
        l.string_value = value.to_owned();
        l
    }

    /// `createByExpression`.
    #[must_use]
    pub fn create_by_expression(expression: &str) -> Self {
        let mut l = Self::blank(RuleLimitValueType::Expression);
        l.string_value = expression.to_owned();
        l
    }

    /// `createByBoolean`.
    #[must_use]
    pub fn create_by_boolean(value: bool) -> Self {
        let mut l = Self::blank(RuleLimitValueType::Boolean);
        l.bool_value = value;
        l
    }

    /// `createByInteger`.
    #[must_use]
    pub fn create_by_integer(value: i64) -> Self {
        let mut l = Self::blank(RuleLimitValueType::Integer);
        l.int_value = value;
        l
    }

    /// `createByRealRange`: no bound is required.
    ///
    /// # Errors
    /// None in practice (every argument has the right type).
    pub fn create_by_real_range(
        has_min: bool,
        min: f64,
        has_max: bool,
        max: f64,
        increment: f64,
    ) -> DesignResult<Self> {
        Self::factory(&[
            ("hasMinValue", LimitArgument::Bool(has_min)),
            ("minValue", LimitArgument::Double(min)),
            ("hasMaxValue", LimitArgument::Bool(has_max)),
            ("maxValue", LimitArgument::Double(max)),
            ("increment", LimitArgument::Double(increment)),
        ])
    }

    /// `createByIntegerRange`.
    ///
    /// # Errors
    /// None in practice.
    pub fn create_by_integer_range(
        has_min: bool,
        min: i64,
        has_max: bool,
        max: i64,
        increment: i64,
    ) -> DesignResult<Self> {
        Self::factory(&[
            ("hasMinInt", LimitArgument::Bool(has_min)),
            ("minIntValue", LimitArgument::Int(min)),
            ("hasMaxInt", LimitArgument::Bool(has_max)),
            ("maxIntValue", LimitArgument::Int(max)),
            ("intIncrement", LimitArgument::Int(increment)),
        ])
    }

    /// `createByStringArray`.
    #[must_use]
    pub fn create_by_string_array(values: &[String]) -> Self {
        let mut l = Self::blank(RuleLimitValueType::StringArray);
        l.strings = values.to_vec();
        l
    }

    /// `createByRealArray`.
    #[must_use]
    pub fn create_by_real_array(values: &[f64]) -> Self {
        let mut l = Self::blank(RuleLimitValueType::RealArray);
        l.reals = values.to_vec();
        l
    }

    /// `valueType`.
    #[must_use]
    pub const fn value_type(&self) -> RuleLimitValueType {
        self.value_type
    }

    /// `stringValue` (string and expression limits).
    #[must_use]
    pub fn string_value(&self) -> &str {
        &self.string_value
    }

    /// `realValue`.
    #[must_use]
    pub const fn real_value(&self) -> f64 {
        self.real_value
    }

    /// `booleanValue`.
    #[must_use]
    pub const fn boolean_value(&self) -> bool {
        self.bool_value
    }

    /// `integerValue`.
    #[must_use]
    pub const fn integer_value(&self) -> i64 {
        self.int_value
    }

    /// `hasMinValue`.
    #[must_use]
    pub const fn has_min_value(&self) -> bool {
        self.has_min
    }

    /// `minValue` (doubles, integer ranges included).
    #[must_use]
    pub const fn min_value(&self) -> f64 {
        self.min
    }

    /// Setting `minValue` (stored as given).
    pub fn set_min_value(&mut self, v: f64) {
        self.min = v;
    }

    /// `hasMaxValue`.
    #[must_use]
    pub const fn has_max_value(&self) -> bool {
        self.has_max
    }

    /// `maxValue`.
    #[must_use]
    pub const fn max_value(&self) -> f64 {
        self.max
    }

    /// Setting `maxValue`.
    pub fn set_max_value(&mut self, v: f64) {
        self.max = v;
    }

    /// `hasIncrement`.
    #[must_use]
    pub const fn has_increment(&self) -> bool {
        self.has_increment
    }

    /// `increment`.
    #[must_use]
    pub const fn increment(&self) -> f64 {
        self.increment
    }

    /// Setting `increment`.
    pub fn set_increment(&mut self, v: f64) {
        self.increment = v;
    }

    /// `stringValues`.
    #[must_use]
    pub fn string_values(&self) -> &[String] {
        &self.strings
    }

    /// `realValues`.
    #[must_use]
    pub fn real_values(&self) -> &[f64] {
        &self.reals
    }

    /// `isInclusive` (true for every new limit).
    #[must_use]
    pub const fn is_inclusive(&self) -> bool {
        self.is_inclusive
    }

    /// Setting `isInclusive`.
    pub fn set_is_inclusive(&mut self, v: bool) {
        self.is_inclusive = v;
    }
}

/// `CustomConfigurationValues`: per-column overrides for a custom configuration.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct CustomConfigurationValues {
    /// The custom name (empty = none).
    pub name: String,
    values: BTreeMap<String, String>,
}

impl CustomConfigurationValues {
    /// `create()`.
    #[must_use]
    pub fn create() -> Self {
        Self::default()
    }

    /// `setColumnValue(columnId, value)`: false for an empty column id.
    pub fn set_column_value(&mut self, column_id: &str, value: &str) -> bool {
        if column_id.is_empty() {
            return false;
        }
        self.values.insert(column_id.to_owned(), value.to_owned());
        true
    }

    /// `getColumnValue(columnId)`: the empty string when unset.
    #[must_use]
    pub fn column_value(&self, column_id: &str) -> String {
        self.values.get(column_id).cloned().unwrap_or_default()
    }

    /// Every override, by column id.
    #[must_use]
    pub fn values(&self) -> &BTreeMap<String, String> {
        &self.values
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ranges_need_no_bound_and_drop_small_increments() {
        let r = RuleLimit::create_by_real_range(false, 5.0, false, 7.0, 0.0).unwrap();
        assert_eq!(r.value_type(), RuleLimitValueType::RealRange);
        assert!(!r.has_min_value() && !r.has_max_value() && !r.has_increment());
        assert_eq!(r.min_value(), 0.0);
        assert!(r.is_inclusive());
        let r = RuleLimit::create_by_real_range(true, 1.0, true, 2.0, -0.5).unwrap();
        assert!(!r.has_increment());
        let r = RuleLimit::create_by_real_range(true, 1.0, true, 2.0, 1e-10).unwrap();
        assert!(!r.has_increment());
        let r = RuleLimit::create_by_real_range(true, 1.0, true, 2.0, 0.25).unwrap();
        assert_eq!((r.has_increment(), r.increment()), (true, 0.25));
        // A negative integer increment is kept; integers are stored as doubles.
        let r = RuleLimit::create_by_integer_range(true, 2, false, 9, -1).unwrap();
        assert_eq!(
            (r.min_value(), r.has_increment(), r.increment()),
            (2.0, true, -1.0)
        );
        let r = RuleLimit::create_by_integer_range(true, 2, true, 9, 0).unwrap();
        assert!(!r.has_increment());
    }

    #[test]
    fn the_factory_checks_argument_types() {
        let e = RuleLimit::factory(&[("real", LimitArgument::String("x".into()))]).unwrap_err();
        assert_eq!(e.code().value(), 3);
        let e = RuleLimit::factory(&[
            ("hasMinValue", LimitArgument::Int(1)),
            ("minValue", LimitArgument::Double(1.0)),
            ("hasMaxValue", LimitArgument::Bool(false)),
            ("maxValue", LimitArgument::Double(1.0)),
            ("increment", LimitArgument::Double(0.0)),
        ])
        .unwrap_err();
        assert_eq!(e.code().value(), 3);
        let l =
            RuleLimit::factory(&[("expression", LimitArgument::String("3 mm".into()))]).unwrap();
        assert_eq!(l.value_type(), RuleLimitValueType::Expression);
        assert_eq!(l.string_value(), "3 mm");
    }

    #[test]
    fn custom_values_default_to_empty() {
        let mut v = CustomConfigurationValues::create();
        assert_eq!(v.column_value("c1"), "");
        assert!(v.set_column_value("c1", "5 mm"));
        assert!(!v.set_column_value("", "x"));
        assert_eq!(v.column_value("c1"), "5 mm");
    }
}
