//! Text values, curly-brace text and canonical expression text.

mod common;

use common::{mm, u};
use cw_expr::{
    CompileOptions, ErrorKind, Expected, Expression, NoVariables, TextPart, Value,
    curly_braces_to_expression, evaluate_curly_braces, expression_to_curly_braces,
    expression_to_literal_text, literal_text_to_expression, split_curly_braces,
    standardize_expression,
};
use cw_units::DisplaySettings;

fn text(expr: &str) -> String {
    Expression::compile(
        expr,
        &CompileOptions::expecting(Expected::Text).with_context(mm()),
        &NoVariables,
    )
    .unwrap()
    .evaluate_text(&NoVariables, &DisplaySettings::default())
    .unwrap()
}

fn std(expr: &str, units: &str) -> String {
    standardize_expression(expr, units, &mm(), &NoVariables).unwrap()
}

#[test]
fn quoted_text() {
    assert_eq!(text("'Hello'"), "Hello");
    assert_eq!(text("\"Hello\""), "Hello");
    assert_eq!(text("''"), "");
    assert_eq!(text("'it\\'s'"), "it's");
    assert_eq!(text("'a\\\\b'"), "a\\b");
    assert_eq!(text("'a' + 'b'"), "ab");
    assert_eq!(text("if(1 > 2; 'yes'; 'no')"), "no");
    assert_eq!(text("'n = ' + 3"), "n = 3.000");
    assert_eq!(text("'w = ' + 10 mm"), "w = 10.000 mm");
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
    let s = DisplaySettings::default();
    let any = CompileOptions::default();
    let v = |x: &str| {
        Expression::compile(x, &any, &NoVariables)
            .unwrap()
            .evaluate_value(&NoVariables, &s)
            .unwrap()
    };
    assert_eq!(v("'a'"), Value::Text("a".into()));
    assert_eq!(v("1 > 0"), Value::Boolean(true));
    assert_eq!(v("2 cm"), Value::Number(2.0));
}

#[test]
fn curly_braces() {
    assert_eq!(
        split_curly_braces("W: {d1} mm").unwrap(),
        [
            TextPart::Literal("W: ".into()),
            TextPart::Expression("d1".into()),
            TextPart::Literal(" mm".into())
        ]
    );
    assert_eq!(
        curly_braces_to_expression("W: {d1} mm").unwrap(),
        "'W: ' + (d1) + ' mm'"
    );
    assert_eq!(curly_braces_to_expression("{d1}").unwrap(), "'' + (d1)");
    assert_eq!(curly_braces_to_expression("").unwrap(), "''");
    assert_eq!(curly_braces_to_expression("a\\{b\\}").unwrap(), "'a{b}'");
    assert_eq!(curly_braces_to_expression("{'}'}").unwrap(), "'' + ('}')");
    assert_eq!(
        expression_to_curly_braces("'W: ' + (d1) + ' mm'").unwrap(),
        "W: {d1} mm"
    );
    assert_eq!(expression_to_curly_braces("'' + (d1)").unwrap(), "{d1}");
    assert_eq!(expression_to_curly_braces("'a{b}'").unwrap(), "a\\{b\\}");
    assert_eq!(expression_to_curly_braces("d1 * 2").unwrap(), "{d1 * 2}");
    // Numbers added before the first text stay one braced part.
    assert_eq!(
        expression_to_curly_braces("1 + 2 + 'a'").unwrap(),
        "{1 + 2}a"
    );
    assert_eq!(
        split_curly_braces("{a").unwrap_err().kind,
        ErrorKind::AbruptTermination
    );
    let e = split_curly_braces("a}").unwrap_err();
    assert_eq!((e.kind, e.position), (ErrorKind::FailedToParse, 1));
    assert_eq!(
        split_curly_braces("{ }").unwrap_err().kind,
        ErrorKind::FailedToParse
    );
    assert_eq!(
        evaluate_curly_braces(
            "L = {10 mm + 1 cm} ({2 > 1})",
            &mm(),
            &NoVariables,
            &DisplaySettings::default()
        )
        .unwrap(),
        "L = 20.000 mm (true)"
    );
}

#[test]
fn literal_text_conversion() {
    assert_eq!(literal_text_to_expression("it's"), "'it\\'s'");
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
    assert_eq!(std("2*3", "mm"), "2 mm * 3");
    assert_eq!(std("1 cm + 1", "mm"), "1 cm + 1 cm");
    assert_eq!(std("5\"", "in"), "5 in");
    assert_eq!(std("30°", "deg"), "30 deg");
    assert_eq!(std("1.50000 inch", "in"), "1.5 in");
    assert_eq!(std("1.23456789 mm", "mm"), "1.2345679 mm");
    assert_eq!(std("2 m*m*m/s", "m^3/s"), "2 m * m * m / s");
    assert_eq!(std("3 m^3", "m^3"), "3 m^3");
    assert_eq!(std("max(1;2 mm)", "mm"), "max(1 mm; 2 mm)");
    assert_eq!(std("( 1+2 )*3", "mm"), "(1 mm + 2 mm) * 3");
    assert_eq!(std("-2 mm", "mm"), "-2 mm");
    assert_eq!(std("sin(30)", ""), "sin(30 deg)");
    assert_eq!(std("1 ft 2 in", "in"), "1 ft 2 in");
    assert_eq!(std("'a' + 'b'", "Text"), "'a' + 'b'");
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
        assert_eq!(err.kind, ErrorKind::NonFiniteResult, "{e}");
        assert_eq!(cw_expr::standardize_error_code(e, &err), 6);
    }
}

#[test]
fn formatted_value() {
    let e = Expression::compile(
        "1 in + 1",
        &CompileOptions::expecting(Expected::Unit(u("mm"))).with_context(mm()),
        &NoVariables,
    )
    .unwrap();
    let mut s = String::new();
    e.write_formatted_value(&NoVariables, &DisplaySettings::default(), &mut s)
        .unwrap();
    assert_eq!(s, "2.000 in");
}

#[test]
fn curly_brace_inch_marks() {
    let expr = |s: &str| TextPart::Expression(s.to_owned());
    let lit = |s: &str| TextPart::Literal(s.to_owned());
    // `"` right after a number (blanks allowed) is the inch mark and does not start text.
    assert_eq!(
        split_curly_braces("w {5\"} h").unwrap(),
        vec![lit("w "), expr("5\""), lit(" h")]
    );
    assert_eq!(split_curly_braces("{2 \"}").unwrap(), vec![expr("2 \"")]);
    assert_eq!(split_curly_braces("{.5\"}").unwrap(), vec![expr(".5\"")]);
    assert_eq!(
        split_curly_braces("{1e-3\" + 1e2\"}").unwrap(),
        vec![expr("1e-3\" + 1e2\"")]
    );
    // After a name, a unit or quoted text, `"` starts text, whose braces are literal.
    assert_eq!(
        split_curly_braces("{'5' + \"}\"}").unwrap(),
        vec![expr("'5' + \"}\"")]
    );
    assert_eq!(
        split_curly_braces("{1mm + \"}\"}").unwrap(),
        vec![expr("1mm + \"}\"")]
    );
    assert_eq!(
        split_curly_braces("{x1\"}").unwrap_err().kind,
        ErrorKind::AbruptTermination
    );
    // Many quoted fragments split in linear time.
    let long = format!("{{{}'x'}}", "\"x\" + ".repeat(50_000));
    assert_eq!(split_curly_braces(&long).unwrap().len(), 1);
}

#[test]
fn curly_brace_error_positions_point_into_the_text() {
    let ev = |s: &str| {
        evaluate_curly_braces(s, &mm(), &NoVariables, &DisplaySettings::default()).unwrap_err()
    };
    let e = ev("° {µm}");
    assert_eq!((e.kind, e.position), (ErrorKind::InvalidVariable, 3));
    let e = ev("x {  foo }");
    assert_eq!((e.kind, e.position), (ErrorKind::InvalidVariable, 5));
    let e = ev("ab {1 +}");
    assert_eq!((e.kind, e.position), (ErrorKind::IncompleteExpression, 7));
    let e = ev("{1} and {2 mm + 1 kg}");
    assert_eq!((e.kind, e.position), (ErrorKind::UnitsDontEval, 16));
}
