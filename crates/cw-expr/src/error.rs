//! Parse and evaluation results of the expression language.

use core::fmt;

/// The kind of a failed parse or evaluation.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum ErrorKind {
    /// The text is empty or blank.
    ExpressionIsEmpty,
    /// The input ended inside a construct. The parser of the current expression versions
    /// reports every dead end as [`ErrorKind::FailedToParse`] at a token instead, so this kind
    /// is kept for callers that classify results but is not produced by this crate.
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
    /// A syntax error at a character index where the text ends right after an operator-like
    /// token (`2 (`; in legacy expressions also `1 +`).
    IncompleteExpression,
    /// A parameter driven by a configuration table is referenced where that is not allowed.
    ConfiguredVariableUsed,
    /// A value is not a finite number (`sqrt(-1)`, `ln(0)`, `7 % 0`), intermediate values
    /// included.
    NonFiniteResult,
    /// The text has more than one token left after a complete expression (`1 ft 2 in`): no
    /// result and no error position. Not a success.
    NoResult,
    /// A value of the wrong type met an operation at evaluation (`-true`, `1 == true`).
    TypeMismatch,
    /// A divisor's internal value is within 1e-8 of zero.
    DivisionByZero,
    /// A function argument is outside the function's domain (`asin(2)`, `acosh(0)`).
    OutsideDomain,
}

impl ErrorKind {
    /// All kinds, in result-code order.
    pub const ALL: [ErrorKind; 16] = [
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
        ErrorKind::NoResult,
        ErrorKind::TypeMismatch,
        ErrorKind::DivisionByZero,
        ErrorKind::OutsideDomain,
    ];

    /// The numeric result value: 0 is success, then the kinds in declaration order from 1.
    /// The numbering is this crate's own: the reference exposes no status number to scripts,
    /// only success or the expression error class ([`ExprError::api_code`]).
    #[must_use]
    pub const fn code(self) -> u32 {
        crate::policy::result_code(self)
    }

    /// Whether errors of this kind carry a character position (only syntax errors do; every
    /// other kind reports position 0).
    #[must_use]
    pub const fn is_positional(self) -> bool {
        matches!(
            self,
            ErrorKind::FailedToParse | ErrorKind::IncompleteExpression
        )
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
            ErrorKind::IncompleteExpression => "the expression ends after an incomplete part",
            ErrorKind::ConfiguredVariableUsed => "a configured parameter cannot be referenced here",
            ErrorKind::NonFiniteResult => "a value is not a finite number",
            ErrorKind::NoResult => "the expression has unread parts and gives no result",
            ErrorKind::TypeMismatch => "a value of the wrong type is used",
            ErrorKind::DivisionByZero => "division by zero",
            ErrorKind::OutsideDomain => "a function argument is outside its domain",
        }
    }
}

/// A failed parse or evaluation: the first failure found, with, for syntax errors, the index
/// (in UTF-16 code units) where it was found and, for name errors, the name.
#[derive(Debug, Clone, PartialEq, Eq, Hash)]
pub struct ExprError {
    /// What went wrong.
    pub kind: ErrorKind,
    /// Index in UTF-16 code units in the expression text for [`ErrorKind::FailedToParse`] and
    /// [`ErrorKind::IncompleteExpression`]; 0 for every other kind.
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

    /// An error at an index (kept only for the positional kinds).
    #[must_use]
    pub const fn at(kind: ErrorKind, position: usize) -> Self {
        Self {
            kind,
            position: if kind.is_positional() { position } else { 0 },
            name: None,
        }
    }

    /// An error naming a parameter (name errors carry no position).
    #[must_use]
    pub fn named(kind: ErrorKind, name: &str) -> Self {
        Self {
            kind,
            position: 0,
            name: Some(name.into()),
        }
    }

    /// The API error code a failed evaluation, validity check or standardization reports
    /// with this error (the reference's expression-error class, 6).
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
        if self.kind.is_positional() {
            write!(f, " at index {}", self.position)?;
        }
        Ok(())
    }
}

impl std::error::Error for ExprError {}

/// Error code of a cyclic parameter reference reported by a parameter setter.
pub const CYCLIC_PARAMETER_REFERENCE_ERROR: i32 = 200;

/// Error code of a parameter deletion refused because other parameters reference it.
pub const PARAMETER_REFERENCED_BY_OTHER_PARAMETER_ERROR: i32 = 200;

/// Error code the standardization entry reports for a null or empty expression (a bad API call).
pub const STANDARDIZE_EMPTY_ERROR_CODE: i32 = 3;
