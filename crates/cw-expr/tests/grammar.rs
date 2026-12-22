//! Lexer and parser: number formats, precedence, associativity, and syntax errors.

mod common;

use common::{close, ev, ev_any, kind};
use cw_expr::{ErrorKind, Lookup, NodeKind, ParseOptions, parse, parse_value_input};

#[test]
fn number_formats() {
    assert_eq!(ev_any("12"), 12.0);
    assert_eq!(ev_any("1.5"), 1.5);
    assert_eq!(ev_any(".5"), 0.5);
    assert_eq!(ev_any("5."), 5.0);
    assert_eq!(ev_any("1e3"), 1000.0);
    assert_eq!(ev_any("1E3"), 1000.0);
    assert_eq!(ev_any("2.5e-3"), 0.0025);
    assert_eq!(ev_any("2.5E+2"), 250.0);
    // An exponent needs digits: `1Em` fails; with a blank, `E` is the exa prefix.
    assert_eq!(kind("1Em", ""), ErrorKind::FailedToParse);
    assert_eq!(ev_any("1 Em"), 1e20);
}

#[test]
fn numeric_details_are_kept() {
    let a = parse("1.250").unwrap();
    match a.node(a.root()).kind {
        NodeKind::Number { details, .. } => {
            assert_eq!(details.precision, 3);
            assert!(!details.is_scientific());
        }
        _ => panic!("not a number"),
    }
    let a = parse("1.5e3").unwrap();
    match a.node(a.root()).kind {
        NodeKind::Number { details, .. } => {
            assert_eq!(details.precision, 1);
            assert!(details.is_scientific());
        }
        _ => panic!("not a number"),
    }
}

#[test]
fn precedence_and_associativity() {
    assert_eq!(ev_any("2+3*4"), 14.0);
    assert_eq!(ev_any("(2+3)*4"), 20.0);
    // `^` is right-associative.
    assert_eq!(ev_any("2^3^2"), 512.0);
    assert_eq!(ev_any("10-4-3"), 3.0);
    assert_eq!(ev_any("8/4/2"), 1.0);
    assert_eq!(ev_any("7%3"), 1.0);
    assert_eq!(ev_any("2*3%4"), 2.0);
    assert_eq!(ev_any("2*3^2"), 18.0);
    assert_eq!(ev_any("2^-1"), 0.5);
    assert_eq!(ev_any("--2"), 2.0);
    // A unary plus is dropped.
    assert_eq!(ev_any("+2"), 2.0);
    assert_eq!(ev_any("2 * +3"), 6.0);
    assert_eq!(ev_any("3 - -2"), 5.0);
    // Comparisons bind looser than arithmetic, `and` tighter than `or`.
    assert_eq!(ev_any("1 + 1 == 2"), 1.0);
    assert_eq!(ev_any("1 > 2 or 2 > 1 and 3 > 2"), 1.0);
    assert_eq!(ev_any("(1 > 2 or 2 > 1) and 1 > 3"), 0.0);
    assert_eq!(ev_any("1 <> 2"), 1.0);
    assert_eq!(ev_any("2 >= 2"), 1.0);
    assert_eq!(ev_any("2 <= 1"), 0.0);
    assert_eq!(ev_any("2 < 1"), 0.0);
}

#[test]
fn whitespace_is_insignificant() {
    assert_eq!(ev_any("  1+\t2 *\n3 "), 7.0);
    close(ev("10mm", "mm").unwrap(), ev(" 10 mm ", "mm").unwrap());
}

#[test]
fn empty_expression() {
    assert_eq!(kind("", "mm"), ErrorKind::ExpressionIsEmpty);
    assert_eq!(kind("   ", "mm"), ErrorKind::ExpressionIsEmpty);
}

#[test]
fn unclosed_groups_fail_at_the_end() {
    // Every dead end is a syntax error at a token; an unclosed group fails at the end.
    let at = |s: &str, units: &str| {
        let e = ev(s, units).unwrap_err();
        (e.kind, e.position)
    };
    assert_eq!(at("(1 + 2", "mm"), (ErrorKind::FailedToParse, 6));
    assert_eq!(at("max(1; 2", "mm"), (ErrorKind::FailedToParse, 8));
    assert_eq!(at("max(1;", "mm"), (ErrorKind::FailedToParse, 6));
    // An unterminated quote is not text: it fails at the quote.
    assert_eq!(at("'abc", "Text"), (ErrorKind::FailedToParse, 0));
}

#[test]
fn missing_operands() {
    let at = |s: &str| {
        let e = ev(s, "mm").unwrap_err();
        (e.kind, e.position)
    };
    assert_eq!(at("1 +"), (ErrorKind::FailedToParse, 3));
    assert_eq!(at("* 2"), (ErrorKind::FailedToParse, 0));
    assert_eq!(at("1 + * 2"), (ErrorKind::FailedToParse, 4));
    assert_eq!(at("1 and"), (ErrorKind::FailedToParse, 5));
    assert_eq!(at("(1 +)"), (ErrorKind::FailedToParse, 4));
    assert_eq!(at("max(1 +; 2)"), (ErrorKind::FailedToParse, 7));
    assert_eq!(at("1 + )"), (ErrorKind::FailedToParse, 4));
    assert_eq!(at("()"), (ErrorKind::FailedToParse, 1));
    assert_eq!(at("max(;2)"), (ErrorKind::FailedToParse, 4));
    // A lone `(` left over is the one incomplete expression.
    assert_eq!(at("2 ("), (ErrorKind::IncompleteExpression, 2));
}

#[test]
fn failed_to_parse_positions() {
    let e = ev("1 2", "mm").unwrap_err();
    assert_eq!((e.kind, e.position), (ErrorKind::FailedToParse, 2));
    let e = ev("(1))", "mm").unwrap_err();
    assert_eq!((e.kind, e.position), (ErrorKind::FailedToParse, 3));
    let e = ev("1 # 2", "mm").unwrap_err();
    assert_eq!((e.kind, e.position), (ErrorKind::FailedToParse, 2));
    // Character, not byte, positions.
    let e = ev("'é' 1", "Text").unwrap_err();
    assert_eq!((e.kind, e.position), (ErrorKind::FailedToParse, 4));
    // `=` is only the assignment of a value input: two leftover tokens leave no result.
    assert_eq!(kind("1 = 1", "mm"), ErrorKind::NoResult);
    // `!=` and `!` are not operators: the rest of the text is one unknown token.
    let e = ev("1 != 2", "").unwrap_err();
    assert_eq!((e.kind, e.position), (ErrorKind::FailedToParse, 2));
    // Braces are not grouping.
    let e = ev("{1}", "mm").unwrap_err();
    assert_eq!((e.kind, e.position), (ErrorKind::FailedToParse, 0));
    // Wrong argument counts.
    assert_eq!(kind("pow(2)", ""), ErrorKind::FailedToParse);
    assert_eq!(kind("sin(1; 2)", ""), ErrorKind::FailedToParse);
    assert_eq!(kind("if(1; 2)", ""), ErrorKind::FailedToParse);
    assert_eq!(kind("max()", ""), ErrorKind::FailedToParse);
    assert_eq!(kind("random(1)", ""), ErrorKind::FailedToParse);
    // A side-by-side quantity needs its own unit.
    assert_eq!(kind("1 ft 2", "in"), ErrorKind::FailedToParse);
    // A name that is not a unit cannot follow a number.
    let e = ev("2 PI", "").unwrap_err();
    assert_eq!((e.kind, e.position), (ErrorKind::FailedToParse, 2));
}

#[test]
fn comma_is_not_a_separator() {
    // `1,` is the number 1; then `;` was required.
    let e = ev("max(1, 2)", "").unwrap_err();
    assert_eq!((e.kind, e.position), (ErrorKind::FailedToParse, 7));
}

#[test]
fn deep_nesting_fails_cleanly() {
    let s = format!("{}1{}", "(".repeat(5000), ")".repeat(5000));
    assert_eq!(kind(&s, ""), ErrorKind::FailedToParse);
    let s = format!("{}1{}", "(".repeat(100), ")".repeat(100));
    assert_eq!(ev(&s, "").unwrap(), 1.0);
}

#[test]
fn function_names_need_parentheses() {
    let e = ev("sin", "").unwrap_err();
    assert_eq!((e.kind, e.position), (ErrorKind::FailedToParse, 3));
    // `min` without parentheses after a number is the minute.
    assert_eq!(ev("2 min", "s").unwrap(), 120.0);
    assert_eq!(ev("min(2 min; 3 s)", "s").unwrap(), 3.0);
}

#[test]
fn keywords_are_case_sensitive() {
    assert_eq!(kind("TRUE", ""), ErrorKind::InvalidVariable);
    // Function names are case-sensitive: `Sin` is an unknown name.
    assert_eq!(kind("Sin(1)", ""), ErrorKind::InvalidVariable);
    assert_eq!(kind("pi", ""), ErrorKind::InvalidVariable);
}

#[test]
fn value_inputs_naming_a_new_parameter() {
    let opts = ParseOptions::default();
    let new = |n: &str| n == "d1";
    let mut lookup = |_: &str| Ok(Lookup::Unchecked);
    let (name, ast) = parse_value_input("d1 = 10 mm + 2", &opts, &new, &mut lookup).unwrap();
    assert_eq!(name.as_deref(), Some("d1"));
    assert_eq!(ast.source().trim(), "10 mm + 2");
    let e = parse_value_input("d2 = 2", &opts, &new, &mut lookup).unwrap_err();
    assert_eq!((e.kind, e.position), (ErrorKind::FailedToParse, 0));
    let e = parse_value_input("= 5", &opts, &new, &mut lookup).unwrap_err();
    assert_eq!(e.kind, ErrorKind::ExpressionIsEmpty);
    let (name, _) = parse_value_input("10 mm", &opts, &new, &mut lookup).unwrap();
    assert_eq!(name, None);
}

#[test]
fn ast_names() {
    // A unit standing alone (`s`) is a unit, not a name.
    let a = parse("width * 2 + height / s + width").unwrap();
    assert_eq!(a.names(), ["width", "height"]);
    assert_eq!(a.parameter_names(), ["width", "height"]);
}
