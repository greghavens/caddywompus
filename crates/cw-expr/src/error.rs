//! Parse and evaluation results of the expression language.

use core::fmt;

/// The kind of a failed parse or evaluation, in the order of the reference implementation's
/// result table.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum ErrorKind {
    /// The text is empty or blank.
    ExpressionIsEmpty,
    /// The input ended inside a construct (an open parenthesis, function call or quote).
    AbruptTermination,
    /// A syntax error at a character index.
    FailedToParse,
    /// The evaluated unit is not equivalent to the expected unit.
    UnitMismatch,
    /// Unit arithmetic is impossible (for example `1 mm + 1 kg`), or a value of the wrong type
    /// (text, boolean) is used where a number of some unit is needed.
    UnitsDontEval,
    /// The expected-unit argument itself does not parse.
    BadUnitString,
    /// A name that is neither a known parameter nor a unit.
    InvalidVariable,
    /// A parameter depends on itself through other parameters.
    CyclicDependentVariable,
    /// A parameter references itself directly.
    SameVariableUsed,
    /// An operator without an operand.
    IncompleteExpression,
    /// A parameter driven by a configuration table is referenced where that is not allowed.
    ConfiguredVariableUsed,
    /// The result is not a finite number (division by zero, a function outside its domain).
    NonFiniteResult,
}

impl ErrorKind {
    /// All kinds, in result-table order.
    pub const ALL: [ErrorKind; 12] = [
        ErrorKind::ExpressionIsEmpty,
        ErrorKind::AbruptTermination,
        ErrorKind::FailedToParse,
        ErrorKind::UnitMismatch,
        ErrorKind::UnitsDontEval,
        ErrorKind::BadUnitString,
        ErrorKind::InvalidVariable,
        ErrorKind::CyclicDependentVariable,
        ErrorKind::SameVariableUsed,
        ErrorKind::IncompleteExpression,
        ErrorKind::ConfiguredVariableUsed,
        ErrorKind::NonFiniteResult,
    ];

    /// The numeric result value: 0 is success, then the kinds in table order from 1. The
    /// reference values are not confirmed (see `UNCERTAIN.md`).
    #[must_use]
    pub const fn code(self) -> u32 {
        crate::policy::result_code(self)
    }

    /// A short English description.
    #[must_use]
    pub const fn description(self) -> &'static str {
        match self {
            ErrorKind::ExpressionIsEmpty => "the expression is empty",
            ErrorKind::AbruptTermination => "the expression ends unexpectedly",
            ErrorKind::FailedToParse => "the expression cannot be parsed",
            ErrorKind::UnitMismatch => "the expression's unit does not match the expected unit",
            ErrorKind::UnitsDontEval => "the units of the expression cannot be combined",
            ErrorKind::BadUnitString => "the unit string is not valid",
            ErrorKind::InvalidVariable => "unknown parameter or unit",
            ErrorKind::CyclicDependentVariable => "cyclic parameter reference",
            ErrorKind::SameVariableUsed => "a parameter cannot reference itself",
            ErrorKind::IncompleteExpression => "an operator is missing an operand",
            ErrorKind::ConfiguredVariableUsed => {
                "a configured parameter cannot be referenced here"
            }
            ErrorKind::NonFiniteResult => "the result is not a finite number",
        }
    }
}

/// A failed parse or evaluation: the first failure found, with the character index where it
/// was found and, for name errors, the name.
#[derive(Debug, Clone, PartialEq, Eq, Hash)]
pub struct ExprError {
    /// What went wrong.
    pub kind: ErrorKind,
    /// Character (Unicode scalar) index in the expression text; 0 when not positional.
    pub position: usize,
    /// The parameter name involved, for name errors.
    pub name: Option<Box<str>>,
}

impl ExprError {
    /// An error without position or name.
    #[must_use]
    pub const fn new(kind: ErrorKind) -> Self {
        Self {
            kind,
            position: 0,
            name: None,
        }
    }

    /// An error at a character index.
    #[must_use]
    pub const fn at(kind: ErrorKind, position: usize) -> Self {
        Self {
            kind,
            position,
            name: None,
        }
    }

    /// An error naming a parameter.
    #[must_use]
    pub fn named(kind: ErrorKind, position: usize, name: &str) -> Self {
        Self {
            kind,
            position,
            name: Some(name.into()),
        }
    }

    /// The API error code a failed `evaluateExpression`, `isValidExpression` or
    /// `standardizeExpression` reports with this error (`ExpressionError`, 6).
    #[must_use]
    pub const fn api_code(&self) -> i32 {
        cw_units::EXPRESSION_ERROR_CODE
    }
}

impl fmt::Display for ExprError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(self.kind.description())?;
        if let Some(n) = &self.name {
            write!(f, " ({n})")?;
        }
        write!(f, " at character {}", self.position)
    }
}

impl std::error::Error for ExprError {}

/// Error code of a cyclic parameter reference reported by a parameter setter
/// (`CyclicParameterReferenceError`).
pub const CYCLIC_PARAMETER_REFERENCE_ERROR: i32 = 200;

/// Error code of a parameter deletion refused because other parameters reference it
/// (`ParameterReferencedByOtherParameterError`).
pub const PARAMETER_REFERENCED_BY_OTHER_PARAMETER_ERROR: i32 = 200;

/// Error code `standardizeExpression` reports for a null or empty expression (a bad API call).
pub const STANDARDIZE_EMPTY_ERROR_CODE: i32 = 3;
