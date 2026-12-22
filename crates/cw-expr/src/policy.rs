//! Behaviors chosen without confirmation against Fusion.
//!
//! Every choice that a differential run still has to confirm lives here, behind one named
//! constant or function, so that changing it is a one-line edit. `UNCERTAIN.md` in the crate
//! root lists them in plain words and `tests/uncertain.rs` holds one ignored test per item that
//! states what to compare.

use cw_units::{ComplexUnit, SimpleUnit, UnitContext};

use crate::error::ErrorKind;

// ---------------------------------------------------------------------------------------------
// Grammar
// ---------------------------------------------------------------------------------------------

/// Whether unary minus binds tighter than `^`, so `-2^2` is `(-2)^2 = 4`. The precedence,
/// highest first, is: unary minus; `^` (left-associative, folded left by Fusion's power level
/// — the fold shape is recorded at registry r2 item 1);
/// `*` `/` `%`; `+` `-`; comparisons; `and`; `or`.
pub const UNARY_MINUS_ABOVE_POWER: bool = true;

/// Whether a leading `+` is accepted (and dropped). There is no unary-plus node; when this is
/// false a unary `+` is a syntax error. Fusion rejects a leading `+` at its atom level — no
/// grammar level consumes a leading `+` (the atom dispatch's missing unary-plus case is
/// recorded in the private registry) — so a leading `+` fails to parse there; this matches that.
pub const UNARY_PLUS_ACCEPTED: bool = false;

/// Whether `,` is accepted as a function-argument separator. The comma is not a token of the
/// language, so it is a syntax error; arguments are separated by `;`.
pub const COMMA_ACCEPTED: bool = false;

/// Whether a `%` written right after a number is the percent unit rather than the modulo
/// operator. It is the unit only when no operand follows it (`50%`, `50% + 1`); with an operand
/// after it (`7 % 3`) it is the modulo operator.
#[inline]
#[must_use]
pub const fn percent_sign_is_unit(follows_number: bool, operand_follows: bool) -> bool {
    follows_number && !operand_follows
}

/// Whether a `"` is the inch symbol rather than the start of a quoted text: it is the inch
/// when it follows a number (`5"`, `5 "`).
#[inline]
#[must_use]
pub const fn double_quote_is_inch(follows_number: bool) -> bool {
    follows_number
}

/// Whether quantities written side by side (`1 ft 2 in`) are added. Each quantity after the
/// first must carry its own unit.
pub const JUXTAPOSED_QUANTITIES_ADD: bool = true;

/// Escape character inside quoted text and curly-brace text (`\'`, `\{`, `\}`, `\\`).
pub const ESCAPE_CHAR: char = '\\';

/// Whether a character may start a parameter name: a letter or `_`.
#[inline]
#[must_use]
pub fn is_name_start(c: char) -> bool {
    c.is_alphabetic() || c == '_'
}

/// Whether a character may continue a parameter name: a letter, digit or `_`.
#[inline]
#[must_use]
pub fn is_name_continue(c: char) -> bool {
    c.is_alphanumeric() || c == '_'
}

/// Maximum nesting depth of parentheses, calls, signs and powers; deeper input fails to parse.
pub const MAX_NESTING: u32 = 256;

/// Maximum height of the syntax tree (a chain of `n` binary operators is `n + 1` high); taller
/// input fails to parse. This bounds the recursion of every later pass over the tree; the
/// bound keeps an unoptimized build within a 2 MiB thread stack.
pub const MAX_TREE_DEPTH: u32 = 384;

// ---------------------------------------------------------------------------------------------
// Functions and units
// ---------------------------------------------------------------------------------------------

/// The unit a dimensionless argument of a trigonometric function is read in: the context's
/// angle unit (degrees in every predefined unit system).
#[inline]
#[must_use]
pub fn trig_default_angle_unit(ctx: &UnitContext) -> ComplexUnit {
    ctx.angle
}

/// The unit attached to the result of an inverse trigonometric function: radians (the value is
/// always internal radians; this only decides display and the unit a bare sibling number
/// takes).
#[inline]
#[must_use]
pub const fn inverse_trig_result_unit() -> ComplexUnit {
    ComplexUnit::simple(SimpleUnit::Radian)
}

/// Base of `log`.
pub const LOG_BASE: f64 = 10.0;

/// `round`: halves round away from zero.
#[inline]
#[must_use]
pub fn round_half(x: f64) -> f64 {
    x.round()
}

/// `%`: the remainder takes the sign of the dividend (C `fmod`).
#[inline]
#[must_use]
pub fn modulo(a: f64, b: f64) -> f64 {
    a % b
}

/// Fewest arguments `max` and `min` accept.
pub const MIN_VARIADIC_ARGS: usize = 1;

/// Number of arguments of `random` (it returns a uniform value in `[0, 1)`).
pub const RANDOM_ARITY: usize = 0;

/// Whether a dimensionless result is read in the expected unit when one is given (`2 * 3`
/// expected in mm gives 6 mm; also a ratio such as `10 mm / 2 mm` gives 5 mm).
pub const DIMENSIONLESS_RESULT_TAKES_EXPECTED_UNIT: bool = true;

/// Whether a boolean may be used as the number 1 or 0.
pub const BOOLEANS_AS_NUMBERS: bool = true;

/// Whether a dimensionless number may be used as a condition (non-zero is true).
pub const NUMBERS_AS_CONDITIONS: bool = true;

/// Whether text `+` a number concatenates the number formatted in its unit with the display
/// settings, and text `+` a boolean concatenates `true` or `false` (this is what the
/// curly-brace text form `Width {d1}` relies on).
pub const TEXT_CONCAT_FORMATS_NUMBERS: bool = true;

/// Equality of two numbers in `==` and `<>`: exact.
#[inline]
#[must_use]
pub fn values_equal(a: f64, b: f64) -> bool {
    a == b
}

/// Whether a non-finite value (infinity, NaN) is an error. Every intermediate value is
/// checked, not only the result, so `max(1; sqrt(-1))` and `if(sqrt(-1) > 0; 1; 2)` fail too
/// (a branch of `if` that is not taken is not evaluated).
pub const NON_FINITE_IS_ERROR: bool = true;

/// Whether an `if` evaluates only the chosen branch (so an error in the other branch, such as a
/// division by zero, does not fail the expression).
pub const IF_EVALUATES_CHOSEN_BRANCH_ONLY: bool = true;

/// Whether an implicit unit with an offset (Celsius, Fahrenheit) applies to a whole bare
/// sub-expression at once instead of to each bare number in it: `20 + 5` expected in Celsius
/// is 25 °C rather than the sum of two absolute temperatures.
#[inline]
#[must_use]
pub fn offset_unit_reads_whole_value(unit: &ComplexUnit) -> bool {
    unit.offset() != 0.0
}

/// Whether a number written in an offset unit (Celsius, Fahrenheit) that is multiplied or
/// divided by a dimensioned operand is read as a temperature difference, so that `10 C / s`
/// is 10 K/s (a compound unit carries no offset) rather than 283.15 K/s.
pub const OFFSET_LITERAL_IN_COMPOUND_IS_DIFFERENCE: bool = true;

/// Relative distance, in units of `f64::EPSILON`, within which a value converted to the
/// rounding unit is snapped to the nearest multiple of one half before `floor`, `ceil` or
/// `round` act. Converting `43 mm` to internal centimetres and back gives
/// `42.99999999999999`; without the snap `floor(43 mm)` would be 42 mm and `round(2.5 mm)`
/// would be 2 mm.
pub const ROUNDING_SNAP_EPSILONS: f64 = 8.0;

/// Removes the conversion noise from a value about to be rounded (see
/// [`ROUNDING_SNAP_EPSILONS`]).
#[inline]
#[must_use]
pub fn snap_for_rounding(v: f64) -> f64 {
    let half = (v * 2.0).round() * 0.5;
    if (v - half).abs() <= ROUNDING_SNAP_EPSILONS * f64::EPSILON * v.abs().max(1.0) {
        half
    } else {
        v
    }
}

/// Display unit in which `floor`, `ceil`, `round` and `sign` act: the argument's own unit.
#[inline]
#[must_use]
pub fn rounding_unit(argument_unit: &ComplexUnit) -> ComplexUnit {
    *argument_unit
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
    }
}

/// Decimals of numbers re-printed by the standardized expression text (trailing zeros hidden).
pub const STANDARD_PRECISION: u32 = 7;

/// Text between the operands of a binary operator in standardized text.
#[inline]
#[must_use]
pub const fn binary_operator_spacing() -> &'static str {
    " "
}

/// Separator between function arguments in standardized text.
pub const STANDARD_ARG_SEPARATOR: &str = "; ";

/// Separator between a name and its expression in an equation (`d1 = 10 mm`).
pub const EQUATION_SEPARATOR: &str = " = ";

/// Text quote used when writing text literals.
pub const STANDARD_QUOTE: char = '\'';

// ---------------------------------------------------------------------------------------------
// Parameters
// ---------------------------------------------------------------------------------------------

/// The unit a bare number is read in when a parameter's expression is edited: the document's
/// default unit of the parameter's unit type (as when an expression is typed into any value
/// field), falling back to the parameter's own unit when the document has no default unit of
/// that type. A parameter being created reads bare numbers in its own unit instead.
#[must_use]
pub fn edited_bare_number_unit(parameter_unit: &ComplexUnit, ctx: &UnitContext) -> ComplexUnit {
    let dims = parameter_unit.dimensions();
    ctx.default_for(&dims)
        .or_else(|| crate::compile::unit_from_base_defaults(&dims, ctx))
        .unwrap_or(*parameter_unit)
}

/// The expression written when a parameter's value is set from an internal value: the value
/// in the parameter's unit, printed with the shortest text that reads back to the same number,
/// a space, and the canonical unit text (no unit text for a unitless parameter).
pub fn value_expression(internal: f64, unit: &ComplexUnit, out: &mut String) {
    use core::fmt::Write as _;
    let v = unit.from_internal(internal);
    let _ = write!(out, "{v}");
    crate::format::write_unit_after_number(out, unit);
}

/// The unit text that makes a parameter a text parameter.
pub const TEXT_UNIT: &str = "Text";
