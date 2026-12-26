//! The expression language's rules, one test per rule: grammar, literals, units, functions,
//! comparisons, text, rebuilt text and parameters. Positions are 0-based UTF-16 indexes.

mod common;

use common::{close, compile_any, ev, kind, mm, u};
use cw_expr::{
    CompileOptions, EquationContext, ErrorKind, Expected, ExprError, Expression, NoVariables,
    ParameterTable, ResultType, evaluate_curly_braces, policy, standardize_expression,
};

const DEG: f64 = core::f64::consts::PI / 180.0;

/// The error kind and position of an evaluation in a millimetre document.
fn err(expr: &str, units: &str) -> (ErrorKind, usize) {
    let e: ExprError = ev(expr, units).unwrap_err();
    (e.kind, e.position)
}

/// Compiles with a version and an expected unit.
fn compile_v(expr: &str, units: &str, version: u32) -> Result<Expression, ExprError> {
    let opts = CompileOptions {
        context: mm(),
        expected: Expected::Unit(u(units)),
        version,
        ..CompileOptions::default()
    };
    Expression::compile(expr, &opts, &NoVariables)
}

fn ev_v(expr: &str, version: u32) -> Result<f64, ExprError> {
    compile_v(expr, "", version)?.evaluate(&NoVariables)
}

#[test]
fn precedence_of_unary_minus_and_power() {
    // Unary minus binds tighter than `^`; `^` is right-associative.
    assert_eq!(ev("-2^2", "").unwrap(), 4.0);
    assert_eq!(ev("2^-2", "").unwrap(), 0.25);
    assert_eq!(ev("2^3^2", "").unwrap(), 512.0);
    // Ordering comparisons take numbers only.
    assert_eq!(kind("1 < 2 < 3", ""), ErrorKind::TypeMismatch);
    assert_eq!(ev("true or false and false", "").unwrap(), 1.0);
    // The legacy parser folds `^` to the left.
    assert_eq!(ev_v("2^3^2", policy::LEGACY_VERSION).unwrap(), 64.0);
}

#[test]
fn unary_plus() {
    assert_eq!(ev("+2", "").unwrap(), 2.0);
    assert_eq!(ev("+ 2 + 3", "").unwrap(), 5.0);
    // The legacy parser has no unary plus.
    let legacy = |s| {
        let e = ev_v(s, policy::LEGACY_VERSION).unwrap_err();
        (e.kind, e.position)
    };
    assert_eq!(legacy("+2"), (ErrorKind::FailedToParse, 1));
    assert_eq!(legacy("+ 2 + 3"), (ErrorKind::FailedToParse, 2));
}

#[test]
fn comma_is_a_decimal_separator() {
    assert_eq!(ev("1,5", "").unwrap(), 1.5);
    close(ev("1,5 mm", "mm").unwrap(), 0.15);
    assert_eq!(ev("1,", "").unwrap(), 1.0);
    assert_eq!(ev(",5", "").unwrap(), 0.5);
    assert_eq!(ev("max(1,5;2)", "").unwrap(), 2.0);
    for (s, at) in [
        ("1,5,3", 3),
        ("1.5,3", 3),
        ("1.5.3", 3),
        ("1 ,5", 2),
        ("max(1, 2)", 7),
        ("max(1,2)", 7),
    ] {
        assert_eq!(err(s, ""), (ErrorKind::FailedToParse, at), "{s}");
    }
}

#[test]
fn percent_sign_is_modulo() {
    assert_eq!(err("50%", ""), (ErrorKind::FailedToParse, 3));
    assert_eq!(ev("50% + 1", "").unwrap(), 0.0);
    assert_eq!(ev("7 % -3", "").unwrap(), 1.0);
    assert_eq!(ev("7 % (-3)", "").unwrap(), 1.0);
    assert_eq!(ev("7 % 3", "").unwrap(), 1.0);
}

#[test]
fn double_quote_is_the_inch() {
    close(ev("5\"", "in").unwrap(), 12.7);
    close(ev("5 \"", "in").unwrap(), 12.7);
    close(ev("1.5\"", "in").unwrap(), 1.5 * 2.54);
    close(ev("\"", "in").unwrap(), 2.54);
    // `"` is a name character: `"abc"` is one unknown name.
    assert_eq!(kind("\"abc\"", ""), ErrorKind::InvalidVariable);
    assert_eq!(kind("1 + \"a\"", ""), ErrorKind::InvalidVariable);
    // Text is single-quoted; an unterminated quote fails at the quote.
    assert_eq!(compile_any("'abc'").result_type(), ResultType::Text);
    assert_eq!(err("1 + 'abc", ""), (ErrorKind::FailedToParse, 4));
}

#[test]
fn side_by_side_quantities_and_the_feet_inch_form() {
    // Two leftover tokens: no result and no error.
    assert_eq!(kind("1 ft 2 in", "in"), ErrorKind::NoResult);
    assert_eq!(err("1 ft 2", "in"), (ErrorKind::FailedToParse, 5));
    for s in ["1' 2\"", "1'2\"", "1'-2\"", "1' - 2\""] {
        close(ev(s, "in").unwrap(), 14.0 * 2.54);
    }
    close(ev("1'", "in").unwrap(), 12.0 * 2.54);
    assert_eq!(err("1' 2", "in"), (ErrorKind::FailedToParse, 3));
    assert_eq!(err("1.5'", "in"), (ErrorKind::FailedToParse, 3));
    close(ev("1/2\"", "in").unwrap(), 1.27);
}

#[test]
fn whole_plus_fraction_numbers() {
    assert_eq!(ev("1 1/2", "").unwrap(), 1.5);
    assert_eq!(ev("1 3/2", "").unwrap(), 2.5);
    assert_eq!(ev("2 3 / 4", "").unwrap(), 2.75);
    for s in ["1 1/2\"", "1 1/2in", "1 1/2 inch"] {
        close(ev(s, "in").unwrap(), 1.5 * 2.54);
    }
    // Not a power-of-two denominator: tokens 1, 1, /, 3.
    assert_eq!(kind("1 1/3", ""), ErrorKind::NoResult);
    // A lone N/D is a division when lengths are not displayed as fractions.
    close(
        compile_any("3/4 in").evaluate(&NoVariables).unwrap(),
        0.75 / 2.54,
    );
}

#[test]
fn escapes_and_curly_brace_text() {
    assert_eq!(policy::ESCAPE_CHAR, '\\');
    let curly = |s: &str| evaluate_curly_braces(s, &mm(), &NoVariables);
    assert_eq!(curly("a{1+1}b").unwrap(), "a2b");
    assert_eq!(curly("a}b").unwrap(), "a}b");
    assert_eq!(curly("a{}b").unwrap(), "ab");
    let at = |s: &str| {
        let e = curly(s).unwrap_err();
        (e.kind, e.position)
    };
    assert_eq!(at("a\\{b\\}"), (ErrorKind::FailedToParse, 2));
    assert_eq!(at("{"), (ErrorKind::FailedToParse, 0));
    assert_eq!(at("{1+1"), (ErrorKind::FailedToParse, 4));
    assert_eq!(at("a{'b"), (ErrorKind::FailedToParse, 2));
    assert_eq!(curly("{}").unwrap_err().kind, ErrorKind::ExpressionIsEmpty);
    // Escapes in single-quoted text: \' \\ \n \t; any other pair stays as written.
    let mut t = ParameterTable::new(mm());
    let id = t.add("label", r"'it\'s \\ \x'", "Text", "").unwrap();
    assert_eq!(t.text_value(id).unwrap(), r"it's \ \x");
}

#[test]
fn parameter_name_rules() {
    let ok = cw_expr::is_valid_parameter_name;
    for name in [
        "Länge", "_x1", "true", "false", "xor", "And", "andy", "orb", "a°$µ\"",
    ] {
        assert!(ok(name), "{name}");
    }
    for name in [
        "",
        "1x",
        "a.b",
        "a b",
        "mm",
        "min",
        "s",
        "in",
        "not",
        "if",
        "max",
        "random",
        "and",
        "or",
        "PI",
        "E",
        "Gravity",
        "SpeedOfLight",
    ] {
        assert!(!ok(name), "{name}");
    }
}

#[test]
fn number_literal_forms() {
    assert_eq!(ev(".5", "").unwrap(), 0.5);
    assert_eq!(ev("5.", "").unwrap(), 5.0);
    assert_eq!(ev("1e3", "").unwrap(), 1000.0);
    assert_eq!(ev("1E-3", "").unwrap(), 0.001);
    assert_eq!(ev("1.e3", "").unwrap(), 1000.0);
    close(ev("1e3mm", "mm").unwrap(), 100.0);
    close(ev("1 Em", "m").unwrap(), 1e20);
    for (s, at) in [
        ("1Em", 0),
        ("1em", 0),
        ("1e", 0),
        ("2E", 0),
        ("1e+", 3),
        ("1e-", 3),
        ("1e+x", 0),
        ("1e+ ", 0),
        ("2 + 1e", 4),
        ("(1e+)", 1),
    ] {
        assert_eq!(err(s, ""), (ErrorKind::FailedToParse, at), "{s}");
    }
}

#[test]
fn trigonometric_argument_unit() {
    // A bare argument is read in the document angle unit (degrees here).
    close(ev("sin(30)", "").unwrap(), 0.5);
    close(ev("sin(30 deg)", "").unwrap(), 0.5);
    close(ev("sinh(30)", "").unwrap(), (30.0 * DEG).sinh());
    close(ev("sin(30 + 1 deg)", "").unwrap(), (31.0 * DEG).sin());
    // An expected radian unit makes bare arguments radians.
    close(ev("sin(30)", "rad").unwrap(), 30f64.sin());
    // A non-angle expected unit: the document angle unit, then the root takes the unit.
    close(ev("sin(30)", "mm").unwrap(), 0.05);
    assert_eq!(kind("sin(1 mm)", ""), ErrorKind::UnitsDontEval);
    assert_eq!(
        compile_any("sin(30)").unit(),
        Some(cw_units::ComplexUnit::UNITLESS)
    );
    assert_eq!(policy::trig_argument_unit(None, &mm()), u("deg"));
}

#[test]
fn inverse_trigonometric_result_unit() {
    close(ev("asin(1)", "deg").unwrap(), core::f64::consts::FRAC_PI_2);
    assert_eq!(kind("asin(1)", "mm"), ErrorKind::UnitMismatch);
    // The bare 1 takes an angle unit by the sibling rule (degrees in this document).
    close(
        ev("asin(1) + 1", "deg").unwrap(),
        core::f64::consts::FRAC_PI_2 + DEG,
    );
    assert_eq!(compile_any("asinh(1)").unit(), Some(u("rad")));
    // The raw internal value, no unit check.
    close(
        compile_any("asin(0.5 mm)").evaluate(&NoVariables).unwrap(),
        0.05f64.asin(),
    );
    let fail = |s: &str| compile_any(s).evaluate(&NoVariables).unwrap_err().kind;
    assert_eq!(fail("asin(2)"), ErrorKind::OutsideDomain);
    assert_eq!(fail("acosh(0.5)"), ErrorKind::OutsideDomain);
    assert_eq!(fail("atanh(1)"), ErrorKind::NonFiniteResult);
    assert_eq!(kind("sqrt(-1)", ""), ErrorKind::NonFiniteResult);
    assert_eq!(kind("ln(0)", ""), ErrorKind::NonFiniteResult);
}

#[test]
fn function_result_units() {
    close(ev("sqrt(4 mm^2)", "mm").unwrap(), 0.2);
    assert_eq!(kind("sqrt(4 mm)", ""), ErrorKind::UnitsDontEval);
    close(ev("abs(-2 in)", "in").unwrap(), 2.0 * 2.54);
    close(ev("floor(1.5 in)", "in").unwrap(), 2.54);
    close(ev("(8 mm^3)^(1/3)", "mm").unwrap(), 0.2);
    assert_eq!(kind("(2 mm)^0.5", ""), ErrorKind::UnitsDontEval);
    assert_eq!(kind("sqrt(4 cm * 1 mm)", ""), ErrorKind::UnitsDontEval);
}

#[test]
fn log_base() {
    assert_eq!(ev("log(100)", "").unwrap(), 2.0);
}

#[test]
fn rounding_rules() {
    assert_eq!(ev("round(2.5)", "").unwrap(), 3.0);
    assert_eq!(ev("round(-2.5)", "").unwrap(), -3.0);
    assert_eq!(ev("round(0.5)", "").unwrap(), 1.0);
    assert_eq!(ev("round(-0.5)", "").unwrap(), -1.0);
    assert_eq!(ev("round(-1.5)", "").unwrap(), -2.0);
    assert_eq!(ev("floor(-0.5)", "").unwrap(), -1.0);
    close(ev("floor(1.5 in)", "in").unwrap(), 2.54);
    // sign is 1 above zero and 0 otherwise, unitless.
    assert_eq!(ev("sign(-2 in)", "").unwrap(), 0.0);
    assert_eq!(ev("sign(2 in)", "").unwrap(), 1.0);
    assert_eq!(ev("sign(0)", "").unwrap(), 0.0);
    // Below version 5 round steps with the sign of the truncated value.
    assert_eq!(ev_v("round(-0.5)", 4).unwrap(), 1.0);
    assert_eq!(ev_v("round(-0.7)", 4).unwrap(), 1.0);
}

#[test]
fn rounding_tolerance_window() {
    close(ev("floor(43 mm)", "mm").unwrap(), 4.3);
    close(ev("ceil(3 mm)", "mm").unwrap(), 0.3);
    close(ev("round(2.5 mm)", "mm").unwrap(), 0.3);
    assert_eq!(ev("floor(0.7 in)", "in").unwrap(), 0.0);
    assert_eq!(ev("ceil(5.0000000000001)", "").unwrap(), 5.0);
    assert_eq!(ev("floor(4.9999999999999)", "").unwrap(), 5.0);
    assert_eq!(ev("round(2.499999999)", "").unwrap(), 3.0);
    assert_eq!(ev("round(2.4999999999)", "").unwrap(), 3.0);
}

#[test]
fn modulo_rules() {
    assert_eq!(ev("-7 % 3", "").unwrap(), -1.0);
    // No sibling-unit adoption: a dimensioned and a bare operand do not combine.
    assert_eq!(kind("7 in % 2", "in"), ErrorKind::UnitsDontEval);
    close(ev("7 in % 2 in", "in").unwrap(), 2.54);
    // Internal values; the result takes the left operand's unit.
    close(ev("7 in % 2 mm", "in").unwrap(), 17.78 % 0.2);
    assert_eq!(compile_any("7 in % 2 mm").unit(), Some(u("in")));
    assert_eq!(kind("7 % 0", ""), ErrorKind::NonFiniteResult);
}

#[test]
fn max_min_arity_and_unit() {
    close(ev("max(2 in; 3 mm)", "in").unwrap(), 5.08);
    assert_eq!(compile_any("max(2 in; 3 mm)").unit(), Some(u("in")));
    close(ev("max(1; 2 in)", "mm").unwrap(), 5.08);
    assert_eq!(err("max(4)", ""), (ErrorKind::FailedToParse, 5));
    assert_eq!(err("max()", ""), (ErrorKind::FailedToParse, 4));
    assert_eq!(err("max(2 in)", ""), (ErrorKind::FailedToParse, 8));
    assert_eq!(
        err("max(1; 2 in; 3 mm)", ""),
        (ErrorKind::FailedToParse, 11)
    );
}

#[test]
fn random_form() {
    assert_eq!(err("random(1)", ""), (ErrorKind::FailedToParse, 7));
    for _ in 0..100 {
        let v = ev("random()", "").unwrap();
        assert!((0.0..=1.0).contains(&v));
    }
    assert_eq!(policy::RANDOM_MAX, 32767);
}

#[test]
fn dimensionless_result_takes_expected_unit() {
    close(ev("2 * 3", "mm").unwrap(), 0.6);
    close(ev("10 mm / 2 mm", "mm").unwrap(), 0.5);
}

#[test]
fn booleans_and_conditions() {
    assert_eq!(kind("true + 1", ""), ErrorKind::UnitsDontEval);
    assert_eq!(kind("1 + true", ""), ErrorKind::UnitsDontEval);
    assert_eq!(ev("true * 2", "").unwrap(), 2.0);
    assert_eq!(kind("-true", ""), ErrorKind::TypeMismatch);
    assert_eq!(err("not 1", ""), (ErrorKind::FailedToParse, 4));
    assert_eq!(ev("not(1)", "").unwrap(), 0.0);
    assert_eq!(ev("not(0)", "").unwrap(), 1.0);
    assert_eq!(ev("if(2;1;0)", "").unwrap(), 1.0);
    close(ev("if(true; 1 mm; 2)", "mm").unwrap(), 0.1);
    assert_eq!(kind("not('a')", ""), ErrorKind::UnitsDontEval);
    assert_eq!(kind("sqrt(true)", ""), ErrorKind::TypeMismatch);
    assert_eq!(kind("1 == true", ""), ErrorKind::TypeMismatch);
}

#[test]
fn text_concatenation_of_numbers() {
    let mut t = ParameterTable::new(mm());
    let mut text = |s: &str| {
        let name = format!("t{}", t.len());
        let id = t.add(&name, s, "Text", "").unwrap();
        t.text_value(id).unwrap().to_owned()
    };
    assert_eq!(text("'w = ' + 10 mm"), "w = 10 mm");
    assert_eq!(text("'a' + 1.5"), "a1.5");
    assert_eq!(text("1 + 'a'"), "1a");
    assert_eq!(text("'a' + 'b'"), "ab");
    assert_eq!(text("'a' + 1/3"), "a0.333");
    assert_eq!(text("'a' + 123456"), "a1.235E+05");
    assert_eq!(text("'a' + 0.00001"), "a1.000E-05");
    assert_eq!(text("'a' + 0"), "a0");
    assert_eq!(text("'a' + 30.25 deg"), "a30.3 deg");
    assert_eq!(text("'a' + 10 m/s"), "a10 m / s");
    assert_eq!(kind("'a' + true", "Text"), ErrorKind::UnitsDontEval);
    assert_eq!(kind("'a' - 'b'", "Text"), ErrorKind::UnitsDontEval);
}

#[test]
fn equality_with_tolerance() {
    assert_eq!(ev("0.1 + 0.2 == 0.3", "").unwrap(), 1.0);
    assert_eq!(ev("1 == 1 + 1e-9", "").unwrap(), 1.0);
    assert_eq!(ev("1 <> 1 + 1e-9", "").unwrap(), 0.0);
    assert_eq!(ev("1 + 1e-9 > 1", "").unwrap(), 0.0);
    assert_eq!(ev("1 >= 1 + 1e-9", "").unwrap(), 1.0);
    // Below version 6 comparisons are exact.
    assert_eq!(ev_v("0.1 + 0.2 == 0.3", 5).unwrap(), 0.0);
}

#[test]
fn non_finite_results() {
    assert_eq!(kind("1 / 0", ""), ErrorKind::DivisionByZero);
    assert_eq!(kind("1 / 1e-9", ""), ErrorKind::DivisionByZero);
    assert_eq!(ev("if(true; 1; 1/0)", "").unwrap(), 1.0);
}

#[test]
fn result_code_values() {
    // Parse statuses first, in order, then the evaluation statuses.
    let codes: Vec<u32> = ErrorKind::ALL.iter().map(|k| k.code()).collect();
    assert_eq!(codes, (1..=16).collect::<Vec<_>>());
}

#[test]
fn standardized_layout() {
    let s = |e: &str, units: &str| standardize_expression(e, units, &mm(), &NoVariables).unwrap();
    assert_eq!(s("2*3", "mm"), "( 2 * 3 ) * 1 mm");
    assert_eq!(s("max(1;2)", "mm"), "( max(1; 2) ) * 1 mm");
    assert_eq!(s("2 m*m*m/s", "m^3/s"), "2 m^3 / s");
    assert_eq!(s("10 m/s", "m/s"), "10 m / s");
    assert_eq!(s("1.123456789", ""), "1.123456789");
    assert_eq!(s("2 + 3", "mm"), "2 mm + 3 mm");
    assert_eq!(s("5", "Hz"), "5 Hz");
    assert_eq!(s("2^3^2", ""), "2 ^ 3 ^ 2");
    assert_eq!(s("-2", "mm"), "-2 mm");
    assert_eq!(s("PI", "mm"), "( PI ) * 1 mm");
    assert_eq!(s("1.50", ""), "1.50");
    assert_eq!(s("1e-3", ""), "1E-03");
    assert_eq!(s("1,5", ""), "1.5");
    assert_eq!(s("1 kg m/s^2", "N"), "1 kg m / s^2");
}

#[test]
fn equation_form() {
    let mut t = ParameterTable::new(mm());
    t.add("d1", "5", "mm", "").unwrap();
    let opts = CompileOptions {
        context: mm(),
        expected: Expected::Unit(u("mm")),
        ..CompileOptions::default()
    };
    let e = Expression::compile("d1 + 10 mm", &opts, &t).unwrap();
    let driven = |_: &str| true;
    let ctx = EquationContext {
        fixed: &[],
        negated: &[],
        constants_as_values: false,
        parenthesize_negatives: false,
        driven: &driven,
    };
    assert_eq!(e.construct_equation(&t, &ctx), "d1 + 1.0");
    let negated = EquationContext {
        negated: &["d1"],
        ..ctx
    };
    assert_eq!(e.construct_equation(&t, &negated), "(-d1) + 1.0");
    let fixed = EquationContext {
        fixed: &["d1"],
        ..ctx
    };
    assert_eq!(e.construct_equation(&t, &fixed), "1.5");
}

#[test]
fn parameter_bare_number_unit() {
    let mut t = ParameterTable::new(mm());
    let id = t.add("a", "5", "in", "").unwrap();
    close(t.value(id).unwrap(), 12.7);
    assert_eq!(t.get(id).unwrap().expression(), "5 in");
    // A bare number in a user parameter's expression is read in the parameter's unit.
    t.set_expression(id, "5").unwrap();
    close(t.value(id).unwrap(), 12.7);
    assert_eq!(t.get(id).unwrap().expression(), "5 in");
    t.set_expression(id, "2*3").unwrap();
    assert_eq!(t.get(id).unwrap().expression(), "( 2 * 3 ) * 1 in");
    // An empty unit stays unitless.
    let n = t.add("n", "5", "", "").unwrap();
    assert_eq!(t.value(n).unwrap(), 5.0);
    assert_eq!(t.get(n).unwrap().expression(), "5");
    let e = t.set_expression(n, "5 mm").unwrap_err();
    assert_eq!(e.api_code(), 3);
    // A unitless parameter is created even when its text does not parse; it is in error.
    let bad = t.add("bad", "1 +", "", "").unwrap();
    assert_eq!(t.value(bad).unwrap(), 0.0);
    assert_eq!(t.get(bad).unwrap().expression(), "1 +");
    assert!(t.get(bad).unwrap().error().is_some());
    // With a unit, a failure is an expression error.
    let e = t.add("c1", "1 +", "mm", "").unwrap_err();
    assert_eq!(e.add_api_code("mm"), 6);
}

#[test]
fn value_setter_expression_text() {
    let mut t = ParameterTable::new(mm());
    let a = t.add("a", "1", "in", "").unwrap();
    let b = t.add("b", "1", "mm", "").unwrap();
    let r = t.add("rate", "1", "Hz", "").unwrap();
    let n = t.add("n", "1", "", "").unwrap();
    t.set_value(a, 2.54).unwrap();
    t.set_value(b, 2.54).unwrap();
    t.set_value(r, 5.0).unwrap();
    t.set_value(n, 2.54).unwrap();
    assert_eq!(t.get(a).unwrap().expression(), "1 in");
    assert_eq!(t.get(b).unwrap().expression(), "25.4 mm");
    assert_eq!(t.get(r).unwrap().expression(), "5 Hz");
    assert_eq!(t.get(n).unwrap().expression(), "2.54");
    t.set_value(b, 1.0 / 30.0).unwrap();
    assert_eq!(t.get(b).unwrap().expression(), "0.3333333 mm");
    t.set_value(b, 0.000001234).unwrap();
    assert_eq!(t.get(b).unwrap().expression(), "0.0000123 mm");
    let s = t.add("label", "'x'", "Text", "").unwrap();
    assert_eq!(t.set_value(s, 1.0).unwrap_err().api_code(), 3);
}

#[test]
fn unit_power_binds_to_unit() {
    close(ev("10 mm^2", "mm^2").unwrap(), 0.1);
    close(ev("10 mm^2^2", "mm^4").unwrap(), 0.01);
    for s in ["10 mm^-2", "10 mm^2.5", "10 mm^(2)", "10 mm^0"] {
        assert_eq!(err(s, ""), (ErrorKind::FailedToParse, 5), "{s}");
    }
}

#[test]
fn standalone_units() {
    close(ev("10 m / s", "m/s").unwrap(), 1000.0);
    close(ev("mm", "mm").unwrap(), 0.1);
}

#[test]
fn error_kinds_of_syntax_errors() {
    for (s, at) in [
        ("1 +", 3),
        ("1 + ", 4),
        ("1 2", 2),
        ("(1 + 2", 6),
        ("(1", 2),
        ("(", 1),
        ("1 + )", 4),
        ("*2", 0),
        ("pow(2)", 5),
        ("sin", 3),
        ("(1 2)", 3),
        ("max(1 2)", 6),
        ("1 &", 2),
    ] {
        assert_eq!(err(s, ""), (ErrorKind::FailedToParse, at), "{s}");
    }
    assert_eq!(err("2 (", ""), (ErrorKind::IncompleteExpression, 2));
    assert_eq!(kind("Sin(1)", ""), ErrorKind::InvalidVariable);
    assert_eq!(kind("", ""), ErrorKind::ExpressionIsEmpty);
    assert_eq!(kind("   ", ""), ErrorKind::ExpressionIsEmpty);
    assert_eq!(kind("1 2 &", ""), ErrorKind::NoResult);
    // The legacy parser.
    let legacy = |s| {
        let e = ev_v(s, policy::LEGACY_VERSION).unwrap_err();
        (e.kind, e.position)
    };
    assert_eq!(legacy("1 +"), (ErrorKind::IncompleteExpression, 2));
    assert_eq!(legacy("1 -"), (ErrorKind::IncompleteExpression, 2));
    assert_eq!(legacy("*2"), (ErrorKind::FailedToParse, 1));
    assert_eq!(legacy("max(4)"), (ErrorKind::FailedToParse, 3));
    assert_eq!(legacy("1 max"), (ErrorKind::FailedToParse, 2));
}

#[test]
fn unitless_parameter_next_to_length() {
    let mut t = ParameterTable::new(mm());
    t.add("n", "3", "", "").unwrap();
    let e = t.add("a", "n + 1 mm", "mm", "").unwrap_err();
    assert_eq!(
        e,
        cw_expr::ParameterError::Expression(ExprError::new(ErrorKind::UnitsDontEval))
    );
    let id = t.add("b", "n * 1 mm", "mm", "").unwrap();
    close(t.value(id).unwrap(), 0.3);
}

#[test]
fn a_change_that_breaks_a_dependent_is_accepted() {
    let mut t = ParameterTable::new(mm());
    let n = t.add("n", "2", "", "").unwrap();
    let a = t.add("a", "(3 mm)^n", "mm^2", "").unwrap();
    let b = t.add("b", "1 / (n - 3)", "", "").unwrap();
    close(t.value(a).unwrap(), 0.09);
    // Units are judged when a text is compiled: the dependent re-evaluates with the new value.
    t.set_expression(n, "3").unwrap();
    assert_eq!(t.get(a).unwrap().expression(), "( 3 mm ) ^ n");
    assert!(t.get(a).unwrap().error().is_none());
    close(t.value(a).unwrap(), 0.027);
    // A dependent that no longer evaluates keeps its text and last good value, in error.
    assert_eq!(t.get(b).unwrap().expression(), "1 / ( n - 3 )");
    assert_eq!(t.value(b).unwrap(), -1.0);
    assert_eq!(
        t.get(b).unwrap().error().unwrap().kind,
        ErrorKind::DivisionByZero
    );
    // It recovers with the next change.
    t.set_expression(n, "4").unwrap();
    assert!(t.get(b).unwrap().error().is_none());
    assert_eq!(t.value(b).unwrap(), 1.0);
}

#[test]
fn temperatures_are_absolute() {
    close(ev("-20 C", "K").unwrap(), 253.15);
    close(ev("20 C + 5 C", "K").unwrap(), 571.3);
    // The implicit unit applies once to the whole bare result.
    close(ev("20 + 5", "C").unwrap(), 298.15);
    close(ev("20", "C").unwrap(), 293.15);
}

#[test]
fn text_comparisons() {
    assert_eq!(ev("if('a' == 'a'; 1; 2)", "").unwrap(), 1.0);
    assert_eq!(kind("'a' < 'b'", ""), ErrorKind::UnitsDontEval);
}

#[test]
fn offset_literal_in_a_compound_unit() {
    close(ev("10 C / s", "C/s").unwrap(), 10.0);
    close(ev("-10 C / s", "C/s").unwrap(), -10.0);
    close(ev("2 * 10 C", "C").unwrap(), 2.0 * 283.15);
}

#[test]
fn non_finite_intermediate_values() {
    assert_eq!(kind("max(1; sqrt(-1))", ""), ErrorKind::NonFiniteResult);
    assert_eq!(
        kind("if(sqrt(-1) > 0; 1; 2)", ""),
        ErrorKind::NonFiniteResult
    );
    assert_eq!(kind("sign(1 / 0)", ""), ErrorKind::DivisionByZero);
}

#[test]
fn comparisons_do_not_check_dimensions() {
    assert_eq!(
        compile_any("1 mm < 1 s").evaluate(&NoVariables).unwrap(),
        1.0
    );
    // Empty units leave the result unconstrained: the comparison's unit is mm / s.
    assert_eq!(ev("1 mm < 1 s", "").unwrap(), 1.0);
    assert_eq!(
        compile_any("1 mm == 1 kg").evaluate(&NoVariables).unwrap(),
        0.0
    );
    assert_eq!(kind("'a' == 1", ""), ErrorKind::UnitsDontEval);
    close(ev("1 < 2", "mm").unwrap(), 0.1);
}

#[test]
fn sibling_rule() {
    close(ev("1 cm + 1", "cm").unwrap(), 2.0);
    close(ev("1 cm + 1", "mm").unwrap(), 1.1);
    // With empty units there is no expected unit and no unit system to lend the bare number
    // a length (recorded: `1 in + 1` does not evaluate).
    assert_eq!(kind("1 cm + 1", ""), ErrorKind::UnitsDontEval);
    close(compile_any("1 cm + 1").evaluate(&NoVariables).unwrap(), 1.1);
    close(
        compile_any("1 in + 2").evaluate(&NoVariables).unwrap(),
        2.74,
    );
    close(
        compile_any("1 cm + (2 * 3)")
            .evaluate(&NoVariables)
            .unwrap(),
        1.6,
    );
}
