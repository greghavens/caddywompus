//! The units-manager calls built on the expression language: expression evaluation, the
//! validity check and standardization.
//!
//! A failed units-manager API call returns [`cw_units::API_FAILURE_VALUE`] (or an empty string)
//! and records [`ExprError::api_code`] as the application's last error; these functions return
//! the error instead and leave that mapping to the API layer.

use cw_units::{UnitContext, UnitSpec, resolve_units};

use crate::compile::{CompileOptions, Expected, Expression, ResultType, VariableResolver};
use crate::error::{ErrorKind, ExprError};
use crate::vm::VariableValues;

/// Resolves a units argument (the internal-units sentinel, the default-distance sentinel,
/// a unit string, empty for unitless, `Text` for a text result) to the expected result.
///
/// # Errors
/// [`ErrorKind::BadUnitString`] when the string is not a unit.
pub fn expected_from_units(units: &str, context: &UnitContext) -> Result<Expected, ExprError> {
    if units == crate::policy::TEXT_UNIT {
        return Ok(Expected::Text);
    }
    match resolve_units(units, Some(context)) {
        Ok(UnitSpec::Internal) => Ok(Expected::Internal),
        Ok(UnitSpec::Units(u)) => Ok(Expected::Unit(u)),
        Err(_) => Err(ExprError::new(ErrorKind::BadUnitString)),
    }
}

/// The expected result of a units-manager call's units argument: as
/// [`expected_from_units`], except that the internal-units sentinel is not a unit string
/// there.
fn api_expected(units: &str, context: &UnitContext) -> Result<Expected, ExprError> {
    if units == cw_units::INTERNAL_UNITS {
        return Err(ExprError::new(ErrorKind::BadUnitString));
    }
    expected_from_units(units, context)
}

fn compile_for<S: VariableResolver + ?Sized>(
    expression: &str,
    units: &str,
    context: &UnitContext,
    scope: &S,
) -> Result<Expression, ExprError> {
    let expected = api_expected(units, context)?;
    compile_expecting(expression, expected, context, scope)
}

fn compile_expecting<S: VariableResolver + ?Sized>(
    expression: &str,
    expected: Expected,
    context: &UnitContext,
    scope: &S,
) -> Result<Expression, ExprError> {
    // The units manager reads an expression in a context made for the expected unit alone,
    // without the document's unit system.
    let opts = CompileOptions {
        context: context.clone().without_system(),
        expected,
        ..CompileOptions::default()
    };
    Expression::compile(expression, &opts, scope)
}

/// Evaluates an expression to a value in internal units (the reference's evaluation entry).
/// A bare number
/// is read in `units` (`"1"` with `"mm"` gives 0.1); `"1cm + 1in"` gives 3.54.
///
/// # Errors
/// [`ErrorKind::BadUnitString`] for a bad `units` (the internal-units sentinel included),
/// any parse or compile error, [`ErrorKind::UnitMismatch`] when the result does not fit
/// `units`, evaluation errors.
pub fn evaluate_expression<S: VariableResolver + VariableValues + ?Sized>(
    expression: &str,
    units: &str,
    context: &UnitContext,
    scope: &S,
) -> Result<f64, ExprError> {
    // Empty units leave the result unconstrained; `DefaultDistance` asks for the default
    // length unit.
    let e = if units.is_empty() {
        compile_expecting(expression, Expected::Any, context, scope)?
    } else {
        compile_for(expression, units, context, scope)?
    };
    if e.result_type() == ResultType::Text {
        return Err(ExprError::new(ErrorKind::UnitMismatch));
    }
    e.evaluate(scope)
}

/// Whether the expression evaluates and its dimension matches `units` (the reference's
/// validity check). Empty units stand for the default length unit here, so `"1 mm"` and
/// `"2 + 3"` are valid with them and `"1 deg"` is not.
///
/// # Errors
/// [`ErrorKind::BadUnitString`] when `units` is not a unit string. Neither sentinel is one
/// here: `internalUnits` and `DefaultDistance` are both refused.
pub fn is_valid_expression<S: VariableResolver + VariableValues + ?Sized>(
    expression: &str,
    units: &str,
    context: &UnitContext,
    scope: &S,
) -> Result<bool, ExprError> {
    let units = if units.is_empty() {
        cw_units::DEFAULT_DISTANCE
    } else if units == cw_units::DEFAULT_DISTANCE {
        return Err(ExprError::new(ErrorKind::BadUnitString));
    } else {
        api_expected(units, context)?;
        units
    };
    Ok(evaluate_expression(expression, units, context, scope).is_ok())
}

/// The rebuilt text of an expression (the units-manager standardization entry; see
/// [`Expression::write_standardized_with`]), with the default display settings.
///
/// # Errors
/// [`ErrorKind::ExpressionIsEmpty`] for empty text (the API reports
/// [`crate::STANDARDIZE_EMPTY_ERROR_CODE`] for it), any parse, compile or evaluation error.
pub fn standardize_expression<S: VariableResolver + VariableValues + ?Sized>(
    expression: &str,
    units: &str,
    context: &UnitContext,
    scope: &S,
) -> Result<String, ExprError> {
    // Empty text is refused before anything else, units included.
    if expression.is_empty() {
        return Err(ExprError::new(ErrorKind::ExpressionIsEmpty));
    }
    // Empty units leave the result unconstrained; text is read with any units.
    let expected = if units.is_empty() {
        Expected::Any
    } else {
        match api_expected(units, context)? {
            Expected::Unit(u) => Expected::UnitOrText(u),
            other => other,
        }
    };
    let e = compile_expecting(expression, expected, context, scope)?;
    // An expression that does not evaluate fails, text expressions included.
    e.evaluate_value(scope)?;
    Ok(e.standardized())
}

/// The API error code of a failed [`evaluate_expression`] or [`standardize_expression`] call:
/// 3 (a bad API call) for empty text, 6 (the reference's expression-error class) for every
/// other failure, blank text included (blank text reaches the parser, which fails on it).
#[must_use]
pub fn standardize_error_code(expression: &str, error: &ExprError) -> i32 {
    if expression.is_empty() {
        crate::error::STANDARDIZE_EMPTY_ERROR_CODE
    } else {
        error.api_code()
    }
}
