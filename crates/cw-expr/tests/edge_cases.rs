//! Edge cases: input size limits, unit corner cases, rounding at unit boundaries, non-finite
//! intermediates, curly-brace inches, and parameter-table consistency under batches, renames
//! and full recomputes.

mod common;

use common::{close, compile_any, ev, kind, mm};
use cw_expr::{
    Constant, ErrorKind, NoVariables, ParameterEdit, ParameterError, ParameterTable, parse,
    standardize_error_code, standardize_expression,
};

/// Runs `f` on a thread with a 2 MiB stack (the default for spawned threads and tests).
fn on_small_stack(f: impl FnOnce() + Send + 'static) {
    std::thread::Builder::new()
        .stack_size(2 << 20)
        .spawn(f)
        .unwrap()
        .join()
        .unwrap();
}

#[test]
fn long_operator_chains_fail_cleanly() {
    on_small_stack(|| {
        // Far too long: a syntax error, not a stack overflow.
        let s = "1+".repeat(100_000) + "1";
        assert_eq!(kind(&s, ""), ErrorKind::FailedToParse);
        let s = "1 ft ".repeat(100_000);
        assert_eq!(kind(&s, "ft"), ErrorKind::NoResult);
        // The longest accepted chain compiles, evaluates both ways and formats.
        let n = cw_expr::policy::MAX_TREE_DEPTH as usize;
        let s = "1+".repeat(n - 1) + "1";
        let e = compile_any(&s);
        assert_eq!(e.evaluate(&NoVariables).unwrap(), n as f64);
        assert_eq!(e.evaluate_tree(&NoVariables).unwrap(), n as f64);
        assert_eq!(e.standardized().len(), 4 * n - 3);
        // One more operator is refused.
        let s = "1+".repeat(n) + "1";
        assert!(parse(&s).is_err());
    });
}

#[test]
fn nested_max_stays_on_the_inline_stack() {
    // max takes exactly two arguments; 100 values need nested calls.
    let mut s = String::from("1");
    for i in 2..=100 {
        s = format!("max({s};{i})");
    }
    let e = compile_any(&s);
    assert_eq!(e.evaluate(&NoVariables).unwrap(), 100.0);
    assert_eq!(kind("max(1;2;3)", ""), ErrorKind::FailedToParse);
}

#[test]
fn unit_power_limits() {
    // Recorded: powers have no small limit; a value past the largest double does not
    // evaluate.
    assert_eq!(
        ev("1 m^127 * 1 m", "").unwrap().to_bits(),
        0x7515_4fdd_7f73_bf3a
    );
    assert!(ev("1 m^200", "").is_err());
    assert!(ev("(1 m)^200", "").is_err());
    // A unit power is a whole number from 1.
    assert_eq!(kind("1 cm^-1", ""), ErrorKind::FailedToParse);
    // 150 is not 127: exponents are compared exactly.
    assert_eq!(kind("1 cm^100 * 1 m^50", "cm^127"), ErrorKind::UnitMismatch);
}

#[test]
fn square_root_of_mixed_prefixes() {
    // A root needs each identical unit, prefix included, a multiple of the root's index:
    // cm * mm has no square root, nor has m * in.
    assert_eq!(kind("sqrt(4 cm * 1 mm)", ""), ErrorKind::UnitsDontEval);
    assert_eq!(kind("sqrt(1 m * 1 in)", ""), ErrorKind::UnitsDontEval);
    assert_eq!(kind("sqrt(1 cm * 1 kg)", ""), ErrorKind::UnitsDontEval);
    assert_eq!(kind("sqrt(1 m^3 / 1 m)", ""), ErrorKind::UnitsDontEval);
    // The copies need not be adjacent.
    close(ev("sqrt(4 m s m s)", "m*s").unwrap(), 200.0);
    close(ev("pow(4 m^2 kg^2; 0.5)", "m*kg").unwrap(), 200.0);
}

#[test]
fn reciprocal_units_are_not_unit_strings() {
    // A unit string starts with a unit, so `1/s` names no unit; the hertz does.
    assert_eq!(kind("5", "1/s"), ErrorKind::BadUnitString);
    let mut t = ParameterTable::new(mm());
    assert!(t.add_value("rate", 5.0, "1/s", "").is_err());
    let r = t.add_value("rate", 5.0, "Hz", "").unwrap();
    assert_eq!(t.get(r).unwrap().expression(), "5 Hz");
    assert_eq!(t.value(r).unwrap(), 5.0);
    t.set_value(r, 2.5).unwrap();
    assert_eq!(t.value(r).unwrap(), 2.5);
}

#[test]
fn temperature_rates_round_trip() {
    // A real value set on a C/s parameter reads back unchanged.
    let mut t = ParameterTable::new(mm());
    let r = t.add_value("heating", 10.0, "C/s", "").unwrap();
    assert_eq!(t.get(r).unwrap().expression(), "10 C / s");
    assert_eq!(t.value(r).unwrap(), 10.0);
}

#[test]
fn rounding_on_exact_unit_values() {
    close(ev("floor(43 mm)", "mm").unwrap(), 4.3);
    close(ev("ceil(3 mm)", "mm").unwrap(), 0.3);
    close(ev("round(2.5 mm)", "mm").unwrap(), 0.3);
    close(ev("round(-2.5 mm)", "mm").unwrap(), -0.3);
    close(ev("floor(2.7 mm)", "mm").unwrap(), 0.2);
    close(ev("ceil(2.1 mm)", "mm").unwrap(), 0.3);
    // Unitless values are rounded as they are, within the fixed tolerance.
    assert_eq!(ev("floor(2.9999999999999996)", "").unwrap(), 3.0);
    assert_eq!(ev("floor(2.99999)", "").unwrap(), 2.0);
}

#[test]
fn non_finite_intermediates_fail() {
    assert_eq!(kind("max(1; sqrt(-1))", ""), ErrorKind::NonFiniteResult);
    assert_eq!(kind("min(1; ln(0))", ""), ErrorKind::NonFiniteResult);
    assert_eq!(
        kind("if(sqrt(-1) > 0; 1; 2)", ""),
        ErrorKind::NonFiniteResult
    );
    assert_eq!(kind("not(1 / 0)", ""), ErrorKind::DivisionByZero);
    assert_eq!(kind("atan(1 / 0)", "rad"), ErrorKind::DivisionByZero);
    // The tree walker agrees.
    let e = compile_any("max(1; sqrt(-1))");
    assert_eq!(
        e.evaluate_tree(&NoVariables).unwrap_err().kind,
        ErrorKind::NonFiniteResult
    );
    // The branch not taken is not evaluated.
    assert_eq!(ev("if(false; sqrt(-1); 2)", "").unwrap(), 2.0);
}

#[test]
fn three_side_by_side_quantities() {
    // Quantities are not added by juxtaposition: two or more leftover tokens leave no
    // result and no error.
    assert_eq!(kind("1 ft 2 in 3 in", "cm"), ErrorKind::NoResult);
    assert_eq!(
        standardize_expression("1ft 2in 3in", "cm", &mm(), &NoVariables)
            .unwrap_err()
            .kind,
        ErrorKind::NoResult
    );
}

#[test]
fn percent_before_a_logical_operator() {
    // `%` is always modulo, so `and` is its missing right operand.
    let e = ev("50% and true", "").unwrap_err();
    assert_eq!((e.kind, e.position), (ErrorKind::FailedToParse, 4));
}

#[test]
fn inch_symbol_inside_curly_braces() {
    let s = cw_expr::evaluate_curly_braces("Width {5\"}", &mm(), &NoVariables).unwrap();
    assert_eq!(s, "Width 5 in");
    // Quoted text inside braces is single-quoted; a `}` inside it does not close the brace.
    let s = cw_expr::evaluate_curly_braces("{'a}b'}", &mm(), &NoVariables).unwrap();
    assert_eq!(s, "a}b");
}

#[test]
fn value_input_error_positions_are_in_the_whole_text() {
    // Both errors are at character 6 of the text.
    let at = |s: &str| {
        cw_expr::parse_value_input(
            s,
            &cw_expr::ParseOptions::default(),
            &|n| n == "é",
            &mut |_| Ok(cw_expr::Lookup::Unchecked),
        )
        .unwrap_err()
        .position
    };
    assert_eq!(at("é = 1 2"), 6);
    assert_eq!(at("é = 1 @"), 6);
}

#[test]
fn standardize_codes() {
    let empty = standardize_expression("", "not a unit", &mm(), &NoVariables).unwrap_err();
    assert_eq!(empty.kind, ErrorKind::ExpressionIsEmpty);
    assert_eq!(standardize_error_code("", &empty), 3);
    let blank = standardize_expression("  ", "mm", &mm(), &NoVariables).unwrap_err();
    assert_eq!(standardize_error_code("  ", &blank), 6);
    let bad = standardize_expression("1 +", "mm", &mm(), &NoVariables).unwrap_err();
    assert_eq!(standardize_error_code("1 +", &bad), 6);
}

#[test]
fn constants_are_exact_through_expressions() {
    assert_eq!(ev("Gravity", "cm/s^2").unwrap(), 980.665);
    assert_eq!(ev("SpeedOfLight", "cm/s").unwrap(), 29_979_245_800.0);
    // The exact doubles 3.141592653589793 and 2.718281828459045, by bit pattern.
    assert_eq!(ev("PI", "").unwrap().to_bits(), 0x4009_21FB_5444_2D18);
    assert_eq!(ev("E", "").unwrap().to_bits(), 0x4005_BF0A_8B14_5769);
    assert_eq!(Constant::E.value().to_bits(), 0x4005_BF0A_8B14_5769);
}

#[test]
fn full_recompute_keeps_numbers_computed_from_text() {
    let mut t = ParameterTable::new(mm());
    t.add("label", "'yes'", "Text", "").unwrap();
    let n = t.add("n", "if(label == 'yes'; 1; 2)", "", "").unwrap();
    assert_eq!(t.value(n).unwrap(), 1.0);
    assert_eq!(t.recompute_all(), 0);
    assert_eq!(t.value(n).unwrap(), 1.0);
}

#[test]
fn batch_sees_new_exponent_values() {
    let mut t = ParameterTable::new(mm());
    let n = t.add("n", "1", "", "").unwrap();
    let a = t.add("area", "1 cm^2", "cm^2", "").unwrap();
    t.modify(&[
        (n, ParameterEdit::Expression("2".into())),
        (a, ParameterEdit::Expression("(3 cm)^n".into())),
    ])
    .unwrap();
    assert_eq!(t.value(a).unwrap(), 9.0);
    assert_eq!(t.get(a).unwrap().dependencies(), [n]);
}

#[test]
fn batch_self_reference_and_cycle() {
    let mut t = ParameterTable::new(mm());
    let a = t.add("a", "1", "mm", "").unwrap();
    let b = t.add("b", "a", "mm", "").unwrap();
    let e = t
        .modify(&[(a, ParameterEdit::Expression("2 + a".into()))])
        .unwrap_err();
    match e {
        ParameterError::Expression(e) => {
            assert_eq!(
                (e.kind, e.name.as_deref()),
                (ErrorKind::SameVariableUsed, Some("a"))
            );
        }
        other => panic!("{other:?}"),
    }
    let e = t
        .modify(&[(a, ParameterEdit::Expression("b".into()))])
        .unwrap_err();
    assert_eq!(e.api_code(), 3);
    assert_eq!(e.batch_api_code(), 3);
    assert_eq!(t.get(a).unwrap().expression(), "1 mm");
    assert_eq!(t.get(b).unwrap().expression(), "a");
}

#[test]
fn batch_keeps_a_failed_dependent_in_error() {
    let mut t = ParameterTable::new(mm());
    let a = t.add("a", "2", "", "").unwrap();
    let b = t.add("b", "1 / a", "", "").unwrap();
    let c = t.add("c1", "5", "mm", "").unwrap();
    // `a` becomes 0, so the existing `b` no longer evaluates: the batch is accepted and `b`
    // keeps its text and last value, in error.
    t.modify(&[
        (c, ParameterEdit::Expression("7".into())),
        (a, ParameterEdit::Expression("0".into())),
    ])
    .unwrap();
    assert_eq!(t.value(a).unwrap(), 0.0);
    assert_eq!(t.get(b).unwrap().expression(), "1 / a");
    assert_eq!(t.value(b).unwrap(), 0.5);
    assert_eq!(
        t.get(b).unwrap().error().unwrap().kind,
        ErrorKind::DivisionByZero
    );
    assert_eq!(t.get(c).unwrap().expression(), "7 mm");
    close(t.value(c).unwrap(), 0.7);
    // It recovers with the next change that makes it evaluate.
    t.set_expression(a, "4").unwrap();
    assert!(t.get(b).unwrap().error().is_none());
    assert_eq!(t.value(b).unwrap(), 0.25);
}

#[test]
fn empty_batch_succeeds_and_recomputes() {
    let mut t = ParameterTable::new(mm());
    let r = t.add("r1", "random()", "", "").unwrap();
    let before = t.value(r).unwrap();
    // Each empty batch recomputes, so the value is drawn again (two equal draws in a row
    // are possible, three are not seen in practice).
    let changed = (0..3).any(|_| {
        t.modify(&[]).unwrap();
        t.value(r).unwrap() != before
    });
    assert!(changed);
}

#[test]
fn failed_rename_changes_nothing() {
    // `area`'s unit depends on `n`'s value. A full recompute that moves `n` to 3 (a random
    // value) re-evaluates `area`'s stored program (units are not checked again); renaming
    // `n` recompiles `area`, which no longer fits its unit, so the rename fails and must
    // leave every name and expression as it was.
    let mut t = ParameterTable::new(mm());
    let (n, area) = loop {
        let n = t.add("n", "if(random() > 0.5; 2; 3)", "", "").unwrap();
        if t.value(n).unwrap() == 2.0 {
            let area = t.add("area", "(3 cm)^n", "cm^2", "").unwrap();
            break (n, area);
        }
        t.delete(n).unwrap();
    };
    while t.value(n).unwrap() != 3.0 {
        assert_eq!(t.recompute_all(), 0);
    }
    close(t.value(area).unwrap(), 27.0);
    assert!(t.rename(n, "exponent").is_err());
    assert_eq!(t.id_by_name("n"), Some(n));
    assert_eq!(t.id_by_name("exponent"), None);
    assert_eq!(t.get(n).unwrap().name(), "n");
    assert_eq!(t.get(area).unwrap().expression(), "( 3 cm ) ^ n");
}

#[test]
fn successful_rename_rewrites_references() {
    let mut t = ParameterTable::new(mm());
    let w = t.add("w", "10", "mm", "").unwrap();
    let h = t.add("h", "w * 2 + max(w; 1)", "mm", "").unwrap();
    t.rename(w, "width").unwrap();
    assert_eq!(
        t.get(h).unwrap().expression(),
        "width * 2 + max(width; 1 mm)"
    );
    t.set_expression(w, "20").unwrap();
    close(t.value(h).unwrap(), 6.0);
}

#[test]
fn bare_number_with_a_compound_expected_unit() {
    // The expected unit is written in power notation after the bare number.
    let s = standardize_expression("2", "m*m*m/s", &mm(), &NoVariables).unwrap();
    assert_eq!(s, "2 m^3 / s");
    close(ev(&s, "m^3/s").unwrap(), 2.0e6);
}

#[test]
fn a_separate_temperature_literal_keeps_its_offset() {
    // `10 C / s` is one quantity in the compound unit C/s (no offset); a temperature literal
    // on its own, parentheses around it included, is an absolute temperature.
    close(ev("10 C / s", "C/s").unwrap(), 10.0);
    close(ev("(10 C) / s", "C/s").unwrap(), 283.15);
    close(ev("((10 C)) / s", "C/s").unwrap(), 283.15);
    close(ev("(-10 C) / s", "C/s").unwrap(), 263.15);
    close(ev("1 / s * (10 C)", "C/s").unwrap(), 283.15);
}

#[test]
fn standardized_text_reads_back_the_same_value() {
    let cases = [
        ("2 mm ^ 2.0", "mm^2", "2 mm^2"),
        ("-2 mm ^ 2.0", "mm^2", "-2 mm^2"),
        ("2 mm ^ 1e1", "mm^10", "2 mm^10"),
        ("(2 mm) ^ 2.0", "mm^2", "( 2 mm ) ^ 2.0"),
        ("1' 2\" ^ 2", "in^2", "1'-2\" ^ 2"),
        ("(1' 2\") ^ 2", "in^2", "( 1'-2\" ) ^ 2"),
        ("7 % 3", "m/s", "( 7 % 3 ) * 1 m / s"),
        ("10 % 4", "Hz", "( 10 % 4 ) * 1 Hz"),
        ("PI * 2", "mm", "( PI * 2 ) * 1 mm"),
        ("2 * PI", "mm", "( 2 * PI ) * 1 mm"),
        ("10 mm^2", "mm^2", "10 mm^2"),
    ];
    for (src, units, want) in cases {
        let s = standardize_expression(src, units, &mm(), &NoVariables).unwrap();
        assert_eq!(s, want, "{src}");
        let a = ev(src, units).unwrap();
        // The standardized text carries its units: it reads back the same with no expected
        // unit.
        close(ev(&s, "").unwrap(), a);
        close(ev(&s, units).unwrap(), a);
    }
}

#[test]
fn full_recompute_recompiles_a_unit_that_moved_with_a_value() {
    // `ratio` is unitless whatever `n` is; when a full recompute moves `n` from 2 to 3 the
    // ratio follows (9 to 27) instead of keeping a stale value.
    let mut t = ParameterTable::new(mm());
    let (n, ratio) = loop {
        let n = t.add("n", "if(random() > 0.5; 2; 3)", "", "").unwrap();
        if t.value(n).unwrap() == 2.0 {
            let ratio = t.add("ratio", "(3 cm)^n / (1 cm)^n", "", "").unwrap();
            break (n, ratio);
        }
        t.delete(n).unwrap();
    };
    close(t.value(ratio).unwrap(), 9.0);
    while t.value(n).unwrap() == 2.0 {
        assert_eq!(t.recompute_all(), 0);
    }
    close(t.value(ratio).unwrap(), 27.0);
    // The recompiled program is kept: the next recompute with n = 3 is plain evaluation.
    close(
        t.get(ratio)
            .unwrap()
            .compiled()
            .unwrap()
            .evaluate(t.values())
            .unwrap(),
        27.0,
    );
}

#[test]
fn many_distinct_names_compile_in_linear_time() {
    // 20000 distinct parameters in one balanced tree of `max` calls: names, references and
    // dependencies are collected without quadratic de-duplication.
    fn balanced(lo: usize, hi: usize) -> String {
        if hi - lo == 1 {
            format!("q_{lo}")
        } else {
            let mid = (lo + hi) / 2;
            format!("max({};{})", balanced(lo, mid), balanced(mid, hi))
        }
    }
    let mut t = ParameterTable::new(mm());
    let n = 20_000;
    for i in 0..n {
        t.add(&format!("q_{i}"), &format!("{i}"), "mm", "").unwrap();
    }
    let text = balanced(0, n);
    assert_eq!(parse(&text).unwrap().names().len(), n);
    let id = t.add("biggest", &text, "mm", "").unwrap();
    assert_eq!(t.get(id).unwrap().dependencies().len(), n);
    close(t.value(id).unwrap(), (n - 1) as f64 / 10.0);
}
