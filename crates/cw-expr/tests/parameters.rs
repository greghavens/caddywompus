//! Parameter references, dependency extraction, cycle detection and the parameter table.

mod common;

use common::{close, mm};
use cw_expr::{
    CompileOptions, ErrorKind, Expected, Expression, ParameterEdit, ParameterError, ParameterTable,
    ParameterUnit, Variable, VariableKind, VariableResolver, is_valid_parameter_name,
};
use cw_units::parse_unit;

fn table() -> ParameterTable {
    ParameterTable::new(mm())
}

fn expr_err(r: Result<impl core::fmt::Debug, ParameterError>) -> ErrorKind {
    match r.unwrap_err() {
        ParameterError::Expression(e) => e.kind,
        other => panic!("not an expression error: {other:?}"),
    }
}

#[test]
fn names() {
    for ok in [
        "d1", "width", "_x", "Länge", "a_b_2", "true", "false", "xor",
    ] {
        assert!(is_valid_parameter_name(ok), "{ok}");
    }
    for bad in [
        "", "1d", "a b", "a-b", "a.b", "and", "or", "not", "PI", "E", "Gravity", "sin", "max",
        "mm", "in", "ft", "deg", "km", "min", "s",
    ] {
        assert!(!is_valid_parameter_name(bad), "{bad}");
    }
}

#[test]
fn references_and_values() {
    let mut t = table();
    let w = t.add("width", "20", "mm", "").unwrap();
    let h = t.add("height", "width / 2", "mm", "half").unwrap();
    close(t.value(w).unwrap(), 2.0);
    close(t.value(h).unwrap(), 1.0);
    assert_eq!(t.get(h).unwrap().dependencies(), [w]);
    assert_eq!(t.dependents(w), [h]);
    assert_eq!(t.get(h).unwrap().comment(), "half");
    // A bare number in a parameter takes the parameter's unit.
    let a = t.add("a", "2", "in", "").unwrap();
    close(t.value(a).unwrap(), 5.08);
    // A bare number added to a length keeps its own default unit, the parameter's (mm).
    let b = t.add("b", "a + 1", "mm", "").unwrap();
    close(t.value(b).unwrap(), 5.18);
}

#[test]
fn edits_propagate_in_order() {
    let mut t = table();
    let a = t.add("a", "10", "mm", "").unwrap();
    let b = t.add("b", "a * 2", "mm", "").unwrap();
    let c = t.add("c1", "a + b", "mm", "").unwrap();
    t.set_expression(a, "1 cm").unwrap();
    close(t.value(b).unwrap(), 2.0);
    close(t.value(c).unwrap(), 3.0);
    assert_eq!(t.get(a).unwrap().expression(), "1 cm");
    t.set_value(a, 0.5).unwrap();
    assert_eq!(t.get(a).unwrap().expression(), "5 mm");
    close(t.value(c).unwrap(), 1.5);
    assert_eq!(t.transitive_dependents(a), [b, c]);
}

#[test]
fn self_reference_and_cycles() {
    let mut t = table();
    let a = t.add("a", "10", "mm", "").unwrap();
    let b = t.add("b", "a + 1", "mm", "").unwrap();
    assert_eq!(
        expr_err(t.set_expression(a, "a + 1")),
        ErrorKind::SameVariableUsed
    );
    // A new parameter cannot reference its own name either.
    assert_eq!(
        expr_err(t.add("c1", "c1 * 2", "mm", "")),
        ErrorKind::SameVariableUsed
    );
    let err = t.set_expression(a, "b * 2").unwrap_err();
    // The setter reports a cycle as a bad API call like any other refusal.
    assert_eq!(err.api_code(), 3);
    match err {
        ParameterError::Expression(e) => {
            assert_eq!(e.kind, ErrorKind::CyclicDependentVariable);
            assert_eq!(e.name.as_deref(), Some("a"));
        }
        other => panic!("{other:?}"),
    }
    // Nothing changed.
    assert_eq!(t.get(a).unwrap().expression(), "10 mm");
    close(t.value(b).unwrap(), 1.1);
    // In a batch, the error names the parameter on the cycle, not one downstream of it.
    let d = t.add("d", "1", "mm", "").unwrap();
    let r = t.modify(&[
        (d, cw_expr::ParameterEdit::Expression("a".into())),
        (a, cw_expr::ParameterEdit::Expression("b".into())),
    ]);
    match r.unwrap_err() {
        ParameterError::Expression(e) => assert_eq!(e.name.as_deref(), Some("a")),
        other => panic!("{other:?}"),
    }
    // A longer cycle through three parameters.
    let c = t.add("c1", "b", "mm", "").unwrap();
    assert_eq!(
        expr_err(t.set_expression(a, "c1")),
        ErrorKind::CyclicDependentVariable
    );
    let _ = c;
}

#[test]
fn batch_edits_are_all_or_nothing() {
    let mut t = table();
    let a = t.add("a", "1", "mm", "").unwrap();
    let b = t.add("b", "2", "mm", "").unwrap();
    // Two edits that together form a cycle.
    let r = t.modify(&[
        (a, ParameterEdit::Expression("b".into())),
        (b, ParameterEdit::Expression("a".into())),
    ]);
    assert_eq!(expr_err(r), ErrorKind::CyclicDependentVariable);
    // A later failing edit leaves the earlier unchanged.
    let r = t.modify(&[
        (a, ParameterEdit::Expression("5".into())),
        (b, ParameterEdit::Expression("1 kg".into())),
    ]);
    assert_eq!(expr_err(r), ErrorKind::UnitMismatch);
    close(t.value(a).unwrap(), 0.1);
    // A valid batch.
    t.modify(&[
        (a, ParameterEdit::Expression("b + 1".into())),
        (b, ParameterEdit::Value(1.0)),
    ])
    .unwrap();
    close(t.value(a).unwrap(), 1.1);
    // A new parameter with a unit must evaluate.
    let c = t.add("c1", "1 mm / (a - 1.1 cm)", "mm", "");
    assert_eq!(expr_err(c), ErrorKind::DivisionByZero);
}

#[test]
fn unit_errors_in_parameters() {
    let mut t = table();
    assert_eq!(
        expr_err(t.add("a", "1 kg", "mm", "")),
        ErrorKind::UnitMismatch
    );
    assert_eq!(
        t.add("a", "1", "furlong", "").unwrap_err(),
        ParameterError::BadUnit
    );
    assert_eq!(
        t.add("1a", "1", "mm", "").unwrap_err(),
        ParameterError::InvalidName
    );
    t.add("a", "1", "mm", "").unwrap();
    assert_eq!(
        t.add("a", "1", "mm", "").unwrap_err(),
        ParameterError::DuplicateName
    );
    assert_eq!(
        expr_err(t.add("b", "zz", "mm", "")),
        ErrorKind::InvalidVariable
    );
    let e = match t.add("b", "a + zz", "mm", "").unwrap_err() {
        ParameterError::Expression(e) => e,
        other => panic!("{other:?}"),
    };
    // A name error carries the name and no position.
    assert_eq!((e.position, e.name.as_deref()), (0, Some("zz")));
}

#[test]
fn unitless_and_boolean_like() {
    let mut t = table();
    let n = t.add("n", "3", "", "").unwrap();
    assert_eq!(t.value(n).unwrap(), 3.0);
    let f = t.add("flag", "true", "", "").unwrap();
    assert_eq!(t.value(f).unwrap(), 1.0);
    let w = t.add("w", "if(flag; 10; 20) * n", "mm", "").unwrap();
    close(t.value(w).unwrap(), 3.0);
    t.set_expression(f, "false").unwrap();
    close(t.value(w).unwrap(), 6.0);
}

#[test]
fn text_parameters() {
    let mut t = table();
    let w = t.add("w", "10", "mm", "").unwrap();
    let s = t.add("label", "'W = ' + w", "Text", "").unwrap();
    assert_eq!(t.get(s).unwrap().unit(), ParameterUnit::Text);
    assert_eq!(t.text_value(s).unwrap(), "W = 10 mm");
    assert_eq!(t.value(s).unwrap_err(), ParameterError::NotNumeric);
    assert_eq!(t.text_value(w).unwrap_err(), ParameterError::NotText);
    t.set_expression(w, "12").unwrap();
    assert_eq!(t.text_value(s).unwrap(), "W = 12 mm");
    t.set_text_value(s, "it's").unwrap();
    assert_eq!(t.get(s).unwrap().expression(), "'it\\'s'");
    assert_eq!(t.text_value(s).unwrap(), "it's");
    assert_eq!(
        expr_err(t.add("bad", "plain", "Text", "")),
        ErrorKind::InvalidVariable
    );
    assert_eq!(
        expr_err(t.add("bad", "5", "Text", "")),
        ErrorKind::UnitMismatch
    );
    assert_eq!(t.set_value(s, 1.0).unwrap_err(), ParameterError::NotNumeric);
    let a = t.add("a2", "'x'", "Text", "").unwrap();
    let b = t.add("b2", "a2 + 'y'", "Text", "").unwrap();
    assert_eq!(t.text_value(b).unwrap(), "xy");
    let _ = a;
}

#[test]
fn rename_rewrites_references() {
    let mut t = table();
    let a = t.add("a", "10", "mm", "").unwrap();
    let b = t.add("b", "a * 2 + a", "mm", "").unwrap();
    t.rename(a, "length").unwrap();
    assert_eq!(t.get(b).unwrap().expression(), "length * 2 + length");
    assert_eq!(t.id_by_name("length"), Some(a));
    assert_eq!(t.id_by_name("a"), None);
    t.set_expression(a, "1").unwrap();
    close(t.value(b).unwrap(), 0.3);
    assert_eq!(t.rename(a, "b").unwrap_err(), ParameterError::DuplicateName);
    assert_eq!(t.rename(a, "mm").unwrap_err(), ParameterError::InvalidName);
}

#[test]
fn delete_rules() {
    let mut t = table();
    let a = t.add("a", "10", "mm", "").unwrap();
    let b = t.add("b", "a", "mm", "").unwrap();
    assert!(!t.is_deletable(a));
    let err = t.delete(a).unwrap_err();
    assert_eq!(err, ParameterError::Referenced);
    assert_eq!(err.api_code(), 200);
    t.delete(b).unwrap();
    assert!(t.is_deletable(a));
    t.delete(a).unwrap();
    assert!(t.is_empty());
    assert_eq!(t.delete(a).unwrap_err(), ParameterError::NotFound);
    // Ids are not reused.
    let c = t.add("a", "1", "mm", "").unwrap();
    assert_eq!(c, 2);
}

#[test]
fn recompute_all_matches_incremental() {
    let mut t = table();
    let mut prev = t.add("p0", "1", "mm", "").unwrap();
    for i in 1..200 {
        prev = t
            .add(&format!("p{i}"), &format!("p{} + 1", i - 1), "mm", "")
            .unwrap();
    }
    close(t.value(prev).unwrap(), 20.0);
    assert_eq!(t.recompute_all(), 0);
    close(t.value(prev).unwrap(), 20.0);
    assert_eq!(t.evaluation_order().len(), 200);
}

#[test]
fn add_from_internal_value() {
    let mut t = table();
    // The value is written in the unit with 7 decimals, trailing zeros hidden, whatever the
    // display precision: 5 cm is 1.9685039 in (so the stored value is rounded).
    let a = t.add_value("a", 5.0, "in", "").unwrap();
    assert_eq!(t.get(a).unwrap().expression(), "1.9685039 in");
    close(t.value(a).unwrap(), 1.9685039 * 2.54);
    let b = t.add_value("b", 2.54, "in", "").unwrap();
    assert_eq!(t.get(b).unwrap().expression(), "1 in");
    // A unitless value is written with 17 significant digits.
    let n = t.add_value("n", 0.1, "", "").unwrap();
    assert_eq!(t.get(n).unwrap().expression(), "0.10000000000000001");
    assert_eq!(t.value(n).unwrap(), 0.1);
    let r = t.add_value("rate", 2.5, "Hz", "").unwrap();
    assert_eq!(t.get(r).unwrap().expression(), "2.5 Hz");
    let d = t
        .add_value("ang", core::f64::consts::PI, "deg", "")
        .unwrap();
    close(t.value(d).unwrap(), core::f64::consts::PI);
    assert_eq!(t.get(d).unwrap().expression(), "180 deg");
}

#[test]
fn configured_variables() {
    struct Scope;
    impl VariableResolver for Scope {
        fn resolve(&self, name: &str) -> Option<Variable> {
            (name == "cfg").then_some(Variable {
                id: 0,
                kind: VariableKind::Number(parse_unit("mm").unwrap()),
                configured: true,
                value: Some(1.0),
            })
        }
    }
    let mut o = CompileOptions::expecting(Expected::Any);
    assert!(Expression::compile("cfg * 2", &o, &Scope).is_ok());
    o.allow_configured = false;
    let e = Expression::compile("cfg * 2", &o, &Scope).unwrap_err();
    assert_eq!(e.kind, ErrorKind::ConfiguredVariableUsed);
    assert_eq!(e.name.as_deref(), Some("cfg"));
}

#[test]
fn compiled_variables_and_values() {
    let mut t = table();
    let a = t.add("a", "3", "mm", "").unwrap();
    let b = t.add("b", "4", "mm", "").unwrap();
    let e = Expression::compile(
        "sqrt(a^2 + b^2) + a",
        &CompileOptions::expecting(Expected::Unit(parse_unit("mm").unwrap())),
        &t,
    )
    .unwrap();
    let names: Vec<_> = e.variables().iter().map(|v| (&*v.name, v.id)).collect();
    assert_eq!(names, [("a", a), ("b", b)]);
    assert!(e.references(a));
    close(e.evaluate(&t).unwrap(), 0.8);
    close(e.evaluate(t.values()).unwrap(), 0.8);
}

#[test]
fn variable_exponent_follows_its_value() {
    let mut t = table();
    let n = t.add("n", "2", "", "").unwrap();
    let a = t.add("a", "(3 mm)^n", "mm^2", "").unwrap();
    close(t.value(a).unwrap(), 0.09);
    // The unit was judged when the text was compiled; a new exponent is evaluated as it is.
    t.set_expression(n, "3").unwrap();
    close(t.value(a).unwrap(), 0.027);
    assert!(t.get(a).unwrap().error().is_none());
    // Compiling the text again judges the unit with the new value: it no longer fits.
    assert_eq!(
        expr_err(t.add("b", "(3 mm)^n", "mm^2", "")),
        ErrorKind::UnitMismatch
    );
}

#[test]
fn bare_numbers_are_read_in_the_parameter_unit() {
    // mm document. Creating "5" in inches stores the rebuilt `5 in` (12.7 cm).
    let mut t = table();
    let w = t.add("width", "5", "in", "").unwrap();
    assert_eq!(t.get(w).unwrap().expression(), "5 in");
    close(t.value(w).unwrap(), 12.7);
    let h = t.add("h", "2 * 3 + width", "in", "").unwrap();
    assert_eq!(t.get(h).unwrap().expression(), "( 2 * 3 ) * 1 in + width");
    close(t.value(h).unwrap(), 6.0 * 2.54 + 12.7);
    // Editing a user parameter reads a bare number in its own unit too.
    t.set_expression(w, "5").unwrap();
    assert_eq!(t.get(w).unwrap().expression(), "5 in");
    close(t.value(w).unwrap(), 12.7);
    // Explicit units still win.
    t.set_expression(w, "1 mm").unwrap();
    close(t.value(w).unwrap(), 0.1);
    assert_eq!(t.get(w).unwrap().expression(), "1 mm");
    let a = t.add("a", "1", "rad", "").unwrap();
    t.set_expression(a, "2").unwrap();
    close(t.value(a).unwrap(), 2.0);
    let n = t.add("n", "3", "", "").unwrap();
    t.set_expression(n, "4").unwrap();
    assert_eq!(t.value(n).unwrap(), 4.0);
    // A model parameter reads a bare number in the document's unit of the same kind.
    let m = t
        .add_with_kind(cw_expr::ParameterKind::Model, "d1", "1", "in", "")
        .unwrap();
    close(t.value(m).unwrap(), 0.1);
    let g = t
        .add_with_kind(cw_expr::ParameterKind::Model, "d2", "90", "rad", "")
        .unwrap();
    close(t.value(g).unwrap(), core::f64::consts::FRAC_PI_2);
    // A later full recompute keeps each expression's meaning.
    assert_eq!(t.recompute_all(), 0);
    close(t.value(w).unwrap(), 0.1);
    close(t.value(m).unwrap(), 0.1);
}

#[test]
fn api_codes_of_parameter_failures() {
    let mut t = table();
    // Creation with a unit fails with an expression error (6) for an expression that does
    // not evaluate; an empty expression is a bad API call (3).
    let e = t.add("bad", "1 / 0", "mm", "").unwrap_err();
    assert_eq!(e.add_api_code("mm"), 6);
    assert_eq!(t.id_by_name("bad"), None);
    let e = t.add("bad", "", "mm", "").unwrap_err();
    assert_eq!(e.add_api_code("mm"), 3);
    // A unitless parameter is created in error instead.
    let bad = t.add("bad", "1 / 0", "", "").unwrap();
    assert_eq!(
        t.get(bad).unwrap().error().unwrap().kind,
        ErrorKind::DivisionByZero
    );
    // The setter reports every refusal as a bad API call (3), self references included.
    let w = t.add("w", "1", "mm", "").unwrap();
    let e = t.set_expression(w, "w + 1").unwrap_err();
    assert_eq!(
        expr_err(Err::<(), _>(e.clone())),
        ErrorKind::SameVariableUsed
    );
    assert_eq!(e.api_code(), 3);
    let e = t.set_expression(w, "1 kg").unwrap_err();
    assert_eq!(e.api_code(), 3);
}

#[test]
fn repeated_edits_of_one_parameter_apply_in_order() {
    let mut t = table();
    let w = t.add("w", "1", "mm", "").unwrap();
    let d = t.add("d", "w * 2", "mm", "").unwrap();
    // A refused edit is not hidden by a later edit of the same parameter.
    let e = t.modify(&[
        (w, ParameterEdit::Expression("1 kg".into())),
        (w, ParameterEdit::Expression("2".into())),
    ]);
    assert!(e.is_err());
    assert_eq!(t.get(w).unwrap().expression(), "1 mm");
    // Neither is an intermediate cycle.
    let e = t
        .modify(&[
            (w, ParameterEdit::Expression("d".into())),
            (w, ParameterEdit::Expression("3".into())),
        ])
        .unwrap_err();
    assert_eq!(
        expr_err(Err::<(), _>(e)),
        ErrorKind::CyclicDependentVariable
    );
    assert_eq!(t.get(w).unwrap().expression(), "1 mm");
    close(t.value(d).unwrap(), 0.2);
    // Valid repeated edits: the last one stays, and the others in the batch apply too.
    t.modify(&[
        (w, ParameterEdit::Expression("3".into())),
        (d, ParameterEdit::Expression("w * 3".into())),
        (w, ParameterEdit::Value(0.4)),
    ])
    .unwrap();
    assert_eq!(t.get(w).unwrap().expression(), "4 mm");
    close(t.value(d).unwrap(), 1.2);
}

#[test]
fn batches_with_text_parameters() {
    let mut t = table();
    let label = t.add("label", "'a'", "Text", "").unwrap();
    let k = t.add("k", "if(label == 'b'; 2; 1)", "", "").unwrap();
    let full = t.add("full", "label + '-' + k", "Text", "").unwrap();
    assert_eq!(t.text_value(full).unwrap(), "a-1");
    t.modify(&[(label, ParameterEdit::TextValue("b".into()))])
        .unwrap();
    assert_eq!(t.value(k).unwrap(), 2.0);
    assert_eq!(t.text_value(full).unwrap(), "b-2");
    // A refused batch leaves the text values as they were.
    let e = t.modify(&[
        (label, ParameterEdit::TextValue("a".into())),
        (
            k,
            ParameterEdit::Expression("if(label == 'a'; 1 mm; 1)".into()),
        ),
    ]);
    assert!(e.is_err());
    assert_eq!(t.text_value(label).unwrap(), "b");
    assert_eq!(t.text_value(full).unwrap(), "b-2");
}

#[test]
fn failing_parameters_keep_their_previous_values() {
    let mut t = table();
    let p = t.add("p", "2", "", "").unwrap();
    let q = t.add("q", "10 mm / p", "mm", "").unwrap();
    let r = t.add("r1", "q * 2", "mm", "").unwrap();
    close(t.value(q).unwrap(), 0.5);
    // An edit that leaves a dependent without a value is accepted; the dependents keep their
    // values and expressions.
    t.modify(&[(p, ParameterEdit::Expression("0".into()))])
        .unwrap();
    assert_eq!(t.value(p).unwrap(), 0.0);
    close(t.value(q).unwrap(), 0.5);
    close(t.value(r).unwrap(), 1.0);
    assert_eq!(t.get(q).unwrap().expression(), "10 mm / p");
    assert!(t.get(q).unwrap().error().is_some());
    // A valid value brings them back.
    t.modify_keeping_failed_dependents(&[(p, ParameterEdit::Expression("4".into()))])
        .unwrap();
    close(t.value(q).unwrap(), 0.25);
    close(t.value(r).unwrap(), 0.5);
    assert!(t.get(q).unwrap().error().is_none());
    // The edited parameter itself may fail to evaluate: it keeps its value, in error, with
    // its new text.
    t.modify(&[(p, ParameterEdit::Expression("1 / 0".into()))])
        .unwrap();
    assert_eq!(t.value(p).unwrap(), 4.0);
    assert_eq!(t.get(p).unwrap().expression(), "1 / 0");
    assert_eq!(
        t.get(p).unwrap().error().unwrap().kind,
        ErrorKind::DivisionByZero
    );
}
