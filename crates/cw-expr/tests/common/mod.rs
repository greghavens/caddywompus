//! Shared helpers for the integration tests.

#![allow(dead_code)]

use cw_expr::{
    CompileOptions, ErrorKind, Expected, ExprError, Expression, NoVariables, evaluate_expression,
};
use cw_units::{ComplexUnit, UnitContext, UnitSystem, parse_unit};

/// A millimetre-gram document (angles in degrees).
pub fn mm() -> UnitContext {
    UnitContext::for_system(UnitSystem::MillimeterGram)
}

/// A centimetre-gram document.
pub fn cm() -> UnitContext {
    UnitContext::for_system(UnitSystem::CentimeterGram)
}

/// Evaluates with `units` in a millimetre document, no parameters.
pub fn ev(expr: &str, units: &str) -> Result<f64, ExprError> {
    evaluate_expression(expr, units, &mm(), &NoVariables)
}

/// Evaluates in internal units with nothing implicit.
pub fn ev_any(expr: &str) -> f64 {
    compile_any(expr).evaluate(&NoVariables).unwrap()
}

/// Compiles expecting any result.
pub fn compile_any(expr: &str) -> Expression {
    Expression::compile(
        expr,
        &CompileOptions::expecting(Expected::Any).with_context(mm()),
        &NoVariables,
    )
    .unwrap()
}

/// The error kind of an evaluation.
pub fn kind(expr: &str, units: &str) -> ErrorKind {
    ev(expr, units).unwrap_err().kind
}

/// A parsed unit.
pub fn u(s: &str) -> ComplexUnit {
    parse_unit(s).unwrap()
}

/// Asserts closeness within a relative tolerance of 1e-12.
#[track_caller]
pub fn close(a: f64, b: f64) {
    let tol = 1e-12 * a.abs().max(b.abs()).max(1.0);
    assert!((a - b).abs() <= tol, "{a} != {b}");
}
