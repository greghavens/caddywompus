//! Values and error codes of the CAM expression language.

use std::fmt;

/// Error codes of the expression language. Codes 0-2 are success.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum ExprCode {
    /// 0: valid, constant expression.
    Constant,
    /// 1: valid.
    Valid,
    /// 2: valid, a variable name.
    ValidVariableName,
    /// 3: uninitialized.
    Uninitialized,
    /// 4: internal error (also a unit on a non-number).
    Internal,
    /// 5: type error.
    Type,
    /// 6: syntax error.
    SyntaxError,
    /// 7: class already exists.
    SyntaxClassExists,
    /// 8: unknown name.
    SyntaxVariable,
    /// 9: bad string literal.
    SyntaxString,
    /// 10: bracket mismatch, empty brackets, `?` without `:`.
    SyntaxBracket,
    /// 11: list separator misuse.
    SyntaxList,
    /// 12: empty or incomplete expression.
    SyntaxExpression,
    /// 13: variable already exists.
    VariableExists,
    /// 14: unit exists (also the unknown-unit result).
    UnitExists,
    /// 15: method already exists.
    MethodExists,
    /// 16: circular dependency.
    Circular,
    /// 17: incompatible units.
    IncompatibleUnits,
    /// 18: incompatible types.
    IncompatibleTypes,
    /// 19: invalid value data.
    InvalidValueData,
    /// 20: no expression.
    NoExpression,
}

impl ExprCode {
    /// Numeric code.
    #[must_use]
    pub const fn value(self) -> u32 {
        match self {
            ExprCode::Constant => 0,
            ExprCode::Valid => 1,
            ExprCode::ValidVariableName => 2,
            ExprCode::Uninitialized => 3,
            ExprCode::Internal => 4,
            ExprCode::Type => 5,
            ExprCode::SyntaxError => 6,
            ExprCode::SyntaxClassExists => 7,
            ExprCode::SyntaxVariable => 8,
            ExprCode::SyntaxString => 9,
            ExprCode::SyntaxBracket => 10,
            ExprCode::SyntaxList => 11,
            ExprCode::SyntaxExpression => 12,
            ExprCode::VariableExists => 13,
            ExprCode::UnitExists => 14,
            ExprCode::MethodExists => 15,
            ExprCode::Circular => 16,
            ExprCode::IncompatibleUnits => 17,
            ExprCode::IncompatibleTypes => 18,
            ExprCode::InvalidValueData => 19,
            ExprCode::NoExpression => 20,
        }
    }

    /// True for codes 0-2.
    #[must_use]
    pub const fn is_success(self) -> bool {
        self.value() <= 2
    }

    /// Symbolic name of a numeric code (`UNKNOWN_ERROR` for anything outside 0-20).
    #[must_use]
    pub fn name_of(code: u32) -> &'static str {
        const NAMES: [&str; 21] = [
            "CONSTANT",
            "VALID",
            "VALID_VARIABLE_NAME",
            "UNINITIALIZED",
            "INTERNAL",
            "TYPE",
            "SYNTAX_ERROR",
            "SYNTAX_CLASS_EXISTS",
            "SYNTAX_VARIABLE",
            "SYNTAX_STRING",
            "SYNTAX_BRACKET",
            "SYNTAX_LIST",
            "SYNTAX_EXPRESSION",
            "VARIABLE_EXISTS",
            "UNIT_EXISTS",
            "METHOD_EXISTS",
            "CIRCULAR",
            "INCOMPATIBLE_UNITS",
            "INCOMPATIBLE_TYPES",
            "INVALID_VALUE_DATA",
            "NO_EXPRESSION",
        ];
        NAMES.get(code as usize).copied().unwrap_or("UNKNOWN_ERROR")
    }

    /// Symbolic name of this code.
    #[must_use]
    pub fn name(self) -> &'static str {
        Self::name_of(self.value())
    }
}

impl fmt::Display for ExprCode {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(self.name())
    }
}

/// An evaluated value. `Empty` (tag 0) and `Circular` (tag 1) are the "not valid" values.
#[derive(Clone, Debug, PartialEq)]
pub enum Value {
    /// Tag 0: no valid value; carries an error code and, for an unknown name, the name.
    Empty {
        /// Error code.
        code: ExprCode,
        /// Missing symbol for an unknown name.
        missing_symbol: Option<String>,
    },
    /// Tag 1: circular dependency marker with the names on the cycle.
    Circular(Vec<String>),
    /// Tag 2: string.
    Str(String),
    /// Tag 3: bool.
    Bool(bool),
    /// Tag 4: 32-bit signed integer.
    Int(i32),
    /// Tag 5: double.
    Double(f64),
    /// Tag 8: reference to a host object (`Math`, `Util`).
    Object(String),
    /// A list value (lists themselves evaluate to an invalid value; see `evaluate`).
    List(Vec<Value>),
}

impl Default for Value {
    /// A default value is empty with code 19 `INVALID_VALUE_DATA`.
    fn default() -> Self {
        Value::error(ExprCode::InvalidValueData)
    }
}

impl Value {
    /// An empty value with an error code.
    #[must_use]
    pub fn error(code: ExprCode) -> Value {
        Value::Empty {
            code,
            missing_symbol: None,
        }
    }

    /// An empty value for an unknown name.
    #[must_use]
    pub fn missing(name: &str) -> Value {
        Value::Empty {
            code: ExprCode::VariableExists,
            missing_symbol: Some(name.to_string()),
        }
    }

    /// An unknown method: code 8 carrying the called name.
    #[must_use]
    pub fn missing_method(name: &str) -> Value {
        Value::Empty {
            code: ExprCode::SyntaxVariable,
            missing_symbol: Some(name.to_string()),
        }
    }

    /// The value's type tag.
    #[must_use]
    pub fn tag(&self) -> u32 {
        match self {
            Value::Empty { .. } => 0,
            Value::Circular(_) => 1,
            Value::Str(_) => 2,
            Value::Bool(_) => 3,
            Value::Int(_) => 4,
            Value::Double(_) => 5,
            Value::Object(_) => 8,
            Value::List(_) => 9,
        }
    }

    /// True for tags 0 and 1.
    #[must_use]
    pub fn is_not_valid(&self) -> bool {
        matches!(self, Value::Empty { .. } | Value::Circular(_))
    }

    /// The error code: the stored code for an empty value, 16 for the circular marker, `None`
    /// for a valid value.
    #[must_use]
    pub fn error_code(&self) -> Option<ExprCode> {
        match self {
            Value::Empty { code, .. } => Some(*code),
            Value::Circular(_) => Some(ExprCode::Circular),
            _ => None,
        }
    }

    /// The names on a circular dependency.
    #[must_use]
    pub fn circular_dependencies(&self) -> &[String] {
        match self {
            Value::Circular(names) => names,
            _ => &[],
        }
    }

    /// The missing symbol of an unknown-name error.
    #[must_use]
    pub fn missing_symbol_name(&self) -> Option<&str> {
        match self {
            Value::Empty { missing_symbol, .. } => missing_symbol.as_deref(),
            _ => None,
        }
    }

    /// Numeric view (int or double) as a double.
    #[must_use]
    pub fn as_f64(&self) -> Option<f64> {
        match self {
            Value::Int(i) => Some(f64::from(*i)),
            Value::Double(d) => Some(*d),
            _ => None,
        }
    }

    /// Bool view.
    #[must_use]
    pub fn as_bool(&self) -> Option<bool> {
        match self {
            Value::Bool(b) => Some(*b),
            _ => None,
        }
    }

    /// String view.
    #[must_use]
    pub fn as_str(&self) -> Option<&str> {
        match self {
            Value::Str(s) => Some(s),
            _ => None,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn default_value_is_invalid_value_data() {
        let v = Value::default();
        assert_eq!(v.tag(), 0);
        assert_eq!(v.error_code(), Some(ExprCode::InvalidValueData));
        assert_eq!(
            Value::Circular(vec!["a".into()]).error_code(),
            Some(ExprCode::Circular)
        );
        assert_eq!(Value::Int(1).error_code(), None);
    }

    #[test]
    fn code_names() {
        assert_eq!(ExprCode::name_of(14), "UNIT_EXISTS");
        assert_eq!(ExprCode::name_of(21), "UNKNOWN_ERROR");
        assert_eq!(ExprCode::NoExpression.value(), 20);
        assert!(ExprCode::ValidVariableName.is_success());
        assert!(!ExprCode::Uninitialized.is_success());
    }
}
