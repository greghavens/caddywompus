//! Text values, curly-brace text and rebuilt expression text.

mod common;

use common::{mm, u};
use cw_expr::{
    CompileOptions, ErrorKind, Expected, Expression, NoVariables, ParameterTable, TextPart,
    Value, compile_curly_braces, curly_braces_to_expression, evaluate_curly_braces,
    expression_to_curly_braces, expression_to_literal_text, literal_text_to_expression,
    split_curly_braces, standardize_expression,
};
use cw_units::DisplaySettings;

fn text(expr: &str) -> String {
    Expression::compile(
        expr,
        &CompileOptions::expecting(Expected::Text).with_context(mm()),
        &NoVariables,
    )
    .unwrap()
    .evaluate_text(&NoVariables)
    .unwrap()
}

fn std(expr: &str, units: &str) -> String {
    standardize_expression(expr, units, &mm(), &NoVariables).unwrap()
}

#[test]
fn quoted_text() {
    assert_eq!(text("'Hello'"), "Hello");
    assert_eq!(text("''"), "");
    assert_eq!(text("'it\\'s'"), "it's");
    assert_eq!(text("'a\\\\b'"), "a\\b");
    assert_eq!(text("'a\\nb\\tc'"), "a\nb\tc");
    assert_eq!(text("'a' + 'b'"), "ab");
    assert_eq!(text("if(1 > 2; 'yes'; 'no')"), "no");
    assert_eq!(text("'n = ' + 3"), "n = 3");
    assert_eq!(text("'w = ' + 10 mm"), "w = 10 mm");
}

#[test]
fn text_comparisons() {
    let e = Expression::compile("'a' == 'a'", &CompileOptions::default(), &NoVariables).unwrap();
    assert_eq!(e.evaluate(&NoVariables).unwrap(), 1.0);
    assert!(!e.is_bytecode());
    let e = Expression::compile(
        "if('a' <> 'b'; 1; 2)",
        &CompileOptions::default(),
        &NoVariables,
    )
    .unwrap();
    assert_eq!(e.evaluate(&NoVariables).unwrap(), 1.0);
    assert_eq!(
        Expression::compile("'a' > 'b'", &CompileOptions::default(), &NoVariables)
            .unwrap_err()
            .kind,
        ErrorKind::UnitsDontEval
    );
}

#[test]
fn evaluate_value_kinds() {
    let any = CompileOptions::default();
    let v = |x: &str| {
        Expression::compile(x, &any, &NoVariables)
            .unwrap()
            .evaluate_value(&NoVariables)
            .unwrap()
    };
    assert_eq!(v("'a'"), Value::Text("a".into()));
    assert_eq!(v("1 > 0"), Value::Boolean(true));
    assert_eq!(v("2 cm"), Value::Number(2.0));
}

#[test]
fn curly_braces() {
    assert_eq!(
        split_curly_braces("W: {d1} mm"),
        [
            TextPart::Literal("W: ".into()),
            TextPart::Expression("d1".into()),
            TextPart::Literal(" mm".into())
        ]
    );
    assert_eq!(
        curly_braces_to_expression("W: {d1} mm"),
        "'W: ' + d1 + ' mm'"
    );
    assert_eq!(curly_braces_to_expression("{d1}"), "d1");
    assert_eq!(curly_braces_to_expression("{1 + 1}"), "(1 + 1)");
    assert_eq!(curly_braces_to_expression("a}b"), "'a}b'");
    assert_eq!(curly_braces_to_expression("{'}'}"), "'}'");
    assert_eq!(
        evaluate_curly_braces("L = {10 mm + 1 cm}", &mm(), &NoVariables).unwrap(),
        "L = 20 mm"
    );
}

#[test]
fn expression_to_curly_brace_text() {
    let mut t = ParameterTable::new(mm());
    t.add("d1", "1", "mm", "").unwrap();
    let curly = |s: &str| {
        let e = Expression::compile(s, &CompileOptions::default().with_context(mm()), &t).unwrap();
        expression_to_curly_braces(&e)
    };
    assert_eq!(curly("'W: ' + d1 + ' mm'"), "W: {d1} mm");
    assert_eq!(curly("'ab' + (1 + 1)"), "ab{1 + 1}");
    assert_eq!(curly("'w=' + 10 mm"), "w={10 mm}");
    assert_eq!(curly("1 + 2"), "{1}{2}");
    assert_eq!(curly("'a{b}'"), "a{'{'}b}");
    assert_eq!(curly("d1 * 2"), "{d1 * 2}");
    let e = compile_curly_braces("a{'{'}b}", &mm(), &NoVariables).unwrap();
    assert_eq!(e.evaluate_text(&NoVariables).unwrap(), "a{b}");
}

#[test]
fn literal_text_conversion() {
    assert_eq!(literal_text_to_expression("it's"), "'it\\'s'");
    assert_eq!(literal_text_to_expression("a\tb\n"), "'a\\tb\\n'");
    assert_eq!(
        expression_to_literal_text("'it\\'s'").as_deref(),
        Some("it's")
    );
    assert_eq!(expression_to_literal_text("'a' + 'b'"), None);
}

#[test]
fn standardized_text() {
    assert_eq!(std("1cm+1centimeter", "cm"), "1 cm + 1 cm");
    assert_eq!(std("1", "mm"), "1 mm");
    assert_eq!(std("2*3", "mm"), "( 2 * 3 ) * 1 mm");
    assert_eq!(std("1 cm + 1", "mm"), "1 cm + 1 mm");
    assert_eq!(std("5\"", "in"), "5\"");
    assert_eq!(std("5 inch", "in"), "5 in");
    assert_eq!(std("30°", "deg"), "30 deg");
    assert_eq!(std("10 millimeter", "mm"), "10 mm");
    assert_eq!(std("1.50000 inch", "in"), "1.50000 in");
    assert_eq!(std("1.23456789 mm", "mm"), "1.23456789 mm");
    assert_eq!(std("2 m*m*m/s", "m^3/s"), "2 m^3 / s");
    assert_eq!(std("3 m^3", "m^3"), "3 m^3");
    assert_eq!(std("-2 mm", "mm"), "-2 mm");
    assert_eq!(std("-(2*3)", "mm"), "-( ( 2 * 3 ) * 1 mm )");
    assert_eq!(std("+2", "mm"), "2 mm");
    assert_eq!(std("max(1;2) + 1", "mm"), "( max(1; 2) ) * 1 mm + 1 mm");
    assert_eq!(std("(2 mm)^2", "mm^2"), "( 2 mm ) ^ 2");
    assert_eq!(std("5.", ""), "5");
    assert_eq!(std("1.5e3", ""), "1.5E+03");
    assert_eq!(std("10 mm / 2 mm", "mm"), "( 10 mm / 2 mm ) * 1 mm");
    assert_eq!(std("20 + 5", "C"), "20 C + 5 C");
    assert_eq!(std("sin(30)", "deg"), "( sin(30 deg) ) * 1 deg");
    assert_eq!(std("1 m kg", "m*kg"), "1 m kg");
    assert_eq!(std("1 m N", "m*N"), "1 N m");
    assert_eq!(std("'a' + 'b'", "Text"), "'a' + 'b'");
    assert_eq!(std("'it\\'s'", "Text"), "'it\\'s'");
    assert_eq!(std("if(1 > 0; true; false)", ""), "if(1 > 0; true; false)");
    assert_eq!(
        standardize_expression("", "mm", &mm(), &NoVariables)
            .unwrap_err()
            .kind,
        ErrorKind::ExpressionIsEmpty
    );
    assert_eq!(cw_expr::STANDARDIZE_EMPTY_ERROR_CODE, 3);
    // An evaluation failure fails standardization (API code 6), text expressions included.
    for (e, units) in [
        ("'x' + (1 / 0)", "Text"),
        ("1 / 0", "mm"),
        ("1 > 1 / 0", ""),
    ] {
        let err = standardize_expression(e, units, &mm(), &NoVariables).unwrap_err();
        assert_eq!(err.kind, ErrorKind::DivisionByZero, "{e}");
        assert_eq!(cw_expr::standardize_error_code(e, &err), 6);
    }
}

#[test]
fn standardized_decimal_comma() {
    let e = Expression::compile(
        "max(1,5;2)",
        &CompileOptions::default().with_context(mm()),
        &NoVariables,
    )
    .unwrap();
    let comma = DisplaySettings {
        decimal_point_is_full_stop: false,
        ..DisplaySettings::default()
    };
    let mut s = String::new();
    e.write_standardized_with(&mut s, &comma);
    assert_eq!(s, "max(1,5; 2)");
    assert_eq!(e.standardized(), "max(1.5; 2)");
}

#[test]
fn formatted_value() {
    let e = Expression::compile(
        "1 in + 1",
        &CompileOptions::default().with_context(mm()),
        &NoVariables,
    )
    .unwrap();
    let mut s = String::new();
    e.write_formatted_value(&NoVariables, &DisplaySettings::default(), &mut s)
        .unwrap();
    assert_eq!(s, "1.039 in");
    assert_eq!(e.unit(), Some(u("in")));
}

#[test]
fn curly_brace_inch_marks() {
    let expr = |s: &str| TextPart::Expression(s.to_owned());
    let lit = |s: &str| TextPart::Literal(s.to_owned());
    assert_eq!(
        split_curly_braces("w {5\"} h"),
        vec![lit("w "), expr("5\""), lit(" h")]
    );
    assert_eq!(split_curly_braces("{2 \"}"), vec![expr("2 \"")]);
    // A `}` inside single-quoted text does not close the brace.
    assert_eq!(
        split_curly_braces("{'5' + '}'}"),
        vec![expr("'5' + '}'")]
    );
    // Many quoted fragments split in linear time.
    let long = format!("{{{}'x'}}", "'x' + ".repeat(50_000));
    assert_eq!(split_curly_braces(&long).len(), 1);
}

#[test]
fn curly_brace_error_positions_point_into_the_text() {
    let ev = |s: &str| evaluate_curly_braces(s, &mm(), &NoVariables).unwrap_err();
    let e = ev("x {  foo }");
    assert_eq!((e.kind, e.name.as_deref()), (ErrorKind::InvalidVariable, Some("foo")));
    // An error at an inserted parenthesis is at 0.
    let e = ev("ab{1+}");
    assert_eq!((e.kind, e.position), (ErrorKind::FailedToParse, 0));
    let e = ev("ab{1 2}");
    assert_eq!((e.kind, e.position), (ErrorKind::FailedToParse, 5));
    let e = ev("ab{#}");
    assert_eq!((e.kind, e.position), (ErrorKind::FailedToParse, 2));
    let e = ev("{1} and {2 mm + 1 kg}");
    assert_eq!(e.kind, ErrorKind::UnitsDontEval);
}
