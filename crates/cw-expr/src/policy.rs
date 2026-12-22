//! Named constants and small rules of the expression language, kept in one place.

use cw_units::{ComplexUnit, UnitContext};

use crate::error::ErrorKind;

// ---------------------------------------------------------------------------------------------
// Versions
// ---------------------------------------------------------------------------------------------

/// The expression-language version of new parameters and of every parse that names none.
pub const CURRENT_VERSION: u32 = 6;

/// The version of parameters loaded from a file that stores no version: the legacy parser.
pub const LEGACY_VERSION: u32 = 0;

/// Whether a version parses with the legacy parser (`^` groups left to right, no unary plus,
/// a failed operand records no error).
#[inline]
#[must_use]
pub const fn uses_legacy_parser(version: u32) -> bool {
    version == 0
}

/// Whether, in a version, a parameter name written right after a number lends the parameter's
/// unit to the number (`5 d1` with `d1` in inches is five inches).
#[inline]
#[must_use]
pub const fn parameter_lends_unit(version: u32) -> bool {
    version <= 2
}

// ---------------------------------------------------------------------------------------------
// Grammar
// ---------------------------------------------------------------------------------------------

/// Escape character inside single-quoted text (`\'`, `\\`, `\n`, `\t`).
pub const ESCAPE_CHAR: char = '\\';

/// Characters that count as name characters although they are punctuation.
const NAME_PUNCTUATION: [char; 5] = ['_', '°', '$', 'µ', '"'];

/// Whether a character is punctuation for the name rules: ASCII punctuation, and any other
/// visible character that is neither a letter nor a digit, except `_`, `°`, `$`, `µ` and `"`.
#[inline]
#[must_use]
pub fn is_punctuation(c: char) -> bool {
    if NAME_PUNCTUATION.contains(&c) {
        return false;
    }
    if c.is_ascii() {
        c.is_ascii_punctuation()
    } else {
        !c.is_alphanumeric() && !c.is_whitespace() && !c.is_control()
    }
}

/// Whether a character may start a name: not a blank, a digit or punctuation.
#[inline]
#[must_use]
pub fn is_name_start(c: char) -> bool {
    !c.is_whitespace() && !c.is_ascii_digit() && !is_punctuation(c)
}

/// Whether a character may continue a name: not a blank or punctuation.
#[inline]
#[must_use]
pub fn is_name_continue(c: char) -> bool {
    !c.is_whitespace() && !is_punctuation(c)
}

/// Maximum nesting depth of parentheses, calls, signs and powers; deeper input fails to parse.
pub const MAX_NESTING: u32 = 256;

/// Maximum height of the syntax tree (a chain of `n` binary operators is `n + 1` high); taller
/// input fails to parse. This bounds the recursion of every later pass over the tree; the
/// bound keeps an unoptimized build within a 2 MiB thread stack.
pub const MAX_TREE_DEPTH: u32 = 384;

// ---------------------------------------------------------------------------------------------
// Evaluation
// ---------------------------------------------------------------------------------------------

/// Absolute tolerance of the zero test of conditions, `and`, `or`, the equality and ordering
/// comparisons (from version 6) and of the divisor check of `/`.
pub const ZERO_TOLERANCE: f64 = 1e-8;

/// Whether comparisons, `and` and `or` use [`ZERO_TOLERANCE`] in a version (from 6; exact
/// before).
#[inline]
#[must_use]
pub const fn comparisons_use_tolerance(version: u32) -> bool {
    version >= 6
}

/// The tolerance `t` of `floor(x + t)` and `ceil(x - t)`: 1e-8 from version 2, ten machine
/// epsilons before.
#[inline]
#[must_use]
pub const fn floor_ceil_tolerance(version: u32) -> f64 {
    if version >= 2 {
        1e-8
    } else {
        10.0 * f64::EPSILON
    }
}

/// The window around one half within which `round` treats a value as a tie: 1e-8 from
/// version 2, 1e-11 before.
#[inline]
#[must_use]
pub const fn round_tie_window(version: u32) -> f64 {
    if version >= 2 { 1e-8 } else { 1e-11 }
}

/// Whether `round` steps away from the truncated value in the direction of the value's sign
/// (from version 5) rather than of the truncated value's sign (so `round(-0.5)` is -1 from 5
/// and 1 before).
#[inline]
#[must_use]
pub const fn round_steps_with_value_sign(version: u32) -> bool {
    version >= 5
}

/// Whether, in a version, a unitless argument of `floor`, `ceil` and `round` goes through its
/// own unit too (before version 2 every argument does; from 2 only a dimensioned one).
#[inline]
#[must_use]
pub const fn rounding_converts_unitless(version: u32) -> bool {
    version < 2
}

/// The largest value of the random generator; `random()` is a draw from 0 to this divided by
/// it, so the result lies in `[0, 1]`, both ends included.
pub const RANDOM_MAX: u32 = 32767;

/// The angle unit a unitless argument of a forward trigonometric function is read in: radians
/// when the expected unit (when it is a simple angle unit) or else the document angle unit is
/// radians, degrees otherwise.
#[must_use]
pub fn trig_argument_unit(expected: Option<&ComplexUnit>, ctx: &UnitContext) -> ComplexUnit {
    let radian = ComplexUnit::simple(cw_units::SimpleUnit::Radian);
    let degree = ComplexUnit::simple(cw_units::SimpleUnit::Degree);
    let decide = match expected {
        Some(u) if u.is_simple_unit() && u.dimensions().is_angle() => *u,
        _ => ctx.angle,
    };
    match decide.as_simple() {
        Some(f) if f.unit == cw_units::SimpleUnit::Radian && f.prefix.is_none() => radian,
        _ => degree,
    }
}

// ---------------------------------------------------------------------------------------------
// Results and text
// ---------------------------------------------------------------------------------------------

/// The numeric value of a result kind: success is 0, then the kinds in declaration order.
#[must_use]
pub const fn result_code(kind: ErrorKind) -> u32 {
    match kind {
        ErrorKind::ExpressionIsEmpty => 1,
        ErrorKind::AbruptTermination => 2,
        ErrorKind::FailedToParse => 3,
        ErrorKind::UnitMismatch => 4,
        ErrorKind::UnitsDontEval => 5,
        ErrorKind::BadUnitString => 6,
        ErrorKind::InvalidVariable => 7,
        ErrorKind::CyclicDependentVariable => 8,
        ErrorKind::SameVariableUsed => 9,
        ErrorKind::IncompleteExpression => 10,
        ErrorKind::ConfiguredVariableUsed => 11,
        ErrorKind::NonFiniteResult => 12,
        ErrorKind::NoResult => 13,
        ErrorKind::TypeMismatch => 14,
        ErrorKind::DivisionByZero => 15,
        ErrorKind::OutsideDomain => 16,
    }
}

/// Decimals of a value written into a parameter's expression by the value setter and by the
/// add-from-value entry (trailing zeros hidden).
pub const VALUE_TEXT_PRECISION: u32 = 7;

/// Separator between function arguments in rebuilt text.
pub const STANDARD_ARG_SEPARATOR: &str = "; ";

/// Text quote used when writing text literals.
pub const STANDARD_QUOTE: char = '\'';

// ---------------------------------------------------------------------------------------------
// Parameters
// ---------------------------------------------------------------------------------------------

/// The unit a bare number is read in when a model parameter's expression is set: a simple unit
/// is replaced by the document's active unit of the same kind; any other unit stays. A user
/// parameter reads bare numbers in its own unit.
#[must_use]
pub fn model_bare_number_unit(parameter_unit: &ComplexUnit, ctx: &UnitContext) -> ComplexUnit {
    if parameter_unit.is_simple_unit() {
        ctx.default_for(&parameter_unit.dimensions())
            .unwrap_or(*parameter_unit)
    } else {
        *parameter_unit
    }
}

/// The unit text that makes a parameter a text parameter.
pub const TEXT_UNIT: &str = "Text";
