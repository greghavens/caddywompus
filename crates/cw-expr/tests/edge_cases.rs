//! Edge cases: input size limits, unit corner cases, rounding at unit boundaries, non-finite
//! intermediates, curly-brace inches, and parameter-table consistency under batches, renames
//! and full recomputes.

mod common;

use common::{close, compile_any, ev, kind, mm};
use cw_expr::{
    Constant, ErrorKind, NoVariables, ParameterEdit, ParameterError, ParameterTable, parse,
    set_random_seed, standardize_error_code, standardize_expression,
};
use cw_units::DisplaySettings;

/// Runs `f` on a thread with a 2 MiB stack (the default for spawned threads and tests).
fn on_small_stack(f: impl FnOnce() + Send + 'static) {
    std::thread::Builder::new()
        .stack_size(2 << 20)
        .spawn(f)
        .unwrap()
        .join()
        .unwrap();
}

/// The generator behind `random()` is process-global (`set_random_seed` stores into one
/// process-wide state), and the tests of one binary run in parallel threads. The three tests
/// here that seed it take this lock, so one test's seed and draws cannot interleave with
/// another seeded test's (a re-seed landing mid-test makes the draws repeat or change).
static RNG_TEST_LOCK: std::sync::Mutex<()> = std::sync::Mutex::new(());

fn lock_rng_test() -> std::sync::MutexGuard<'static, ()> {
    RNG_TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner())
}

#[test]
fn long_operator_chains_fail_cleanly() {
    on_small_stack(|| {
        // Far too long: a syntax error, not a stack overflow.
        let s = "1+".repeat(100_000) + "1";
        assert_eq!(kind(&s, ""), ErrorKind::FailedToParse);
        let s = "1 ft ".repeat(100_000);
        assert_eq!(kind(&s, "ft"), ErrorKind::FailedToParse);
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
fn many_max_arguments_stay_on_the_inline_stack() {
    // 200 arguments: reduced pairwise, so the result is exact and needs no heap stack.
    let args: Vec<String> = (1..=200).map(|i| i.to_string()).collect();
    let e = compile_any(&format!("max({})", args.join(";")));
    assert_eq!(e.evaluate(&NoVariables).unwrap(), 200.0);
    let e = compile_any(&format!("min({})", args.join(";")));
    assert_eq!(e.evaluate(&NoVariables).unwrap(), 1.0);
}

#[test]
fn unit_power_limits() {
    // A power past the largest representable exponent is a units error, never a panic.
    assert_eq!(
        kind("1 / (1 cm^-127 * 1 cm^-1)", "internalUnits"),
        ErrorKind::UnitsDontEval
    );
    // 150 is not 127: exponents are compared exactly.
    assert_eq!(kind("1 cm^100 * 1 m^50", "cm^127"), ErrorKind::UnitMismatch);
}

#[test]
fn square_root_of_mixed_prefixes() {
    // cm * mm is a square length: the root is a length.
    close(ev("sqrt(4 cm * 1 mm)", "cm").unwrap(), 0.4f64.sqrt());
    // m * in has no common unit; the root is still a length (in the document's unit).
    close(ev("sqrt(1 m * 1 in)", "cm").unwrap(), 254.0f64.sqrt());
    assert_eq!(kind("sqrt(1 cm * 1 kg)", ""), ErrorKind::UnitsDontEval);
    // A compound result with no single default unit is built from the base defaults:
    // sqrt(1 m * 1 in / s^2) is sqrt(254) cm/s, in mm/s in a millimetre document.
    close(
        ev("sqrt(1 m * 1 in / s^2)", "m/s").unwrap(),
        254.0f64.sqrt(),
    );
    let e = compile_any("sqrt(1 m * 1 in / s^2)");
    assert!(e.unit().unwrap().is_identical(&common::u("mm/s")));
    close(
        ev("pow(1 m * 1 in * 1 kg^2; 0.5)", "m*kg").unwrap(),
        254.0f64.sqrt(),
    );
}

#[test]
fn reciprocal_units_after_a_number() {
    let s = standardize_expression("5", "1/s", &mm(), &NoVariables).unwrap();
    assert_eq!(s, "5 / s");
    assert_eq!(ev(&s, "1/s").unwrap(), 5.0);
    let mut t = ParameterTable::new(mm());
    let r = t.add_value("rate", 5.0, "1/s", "").unwrap();
    assert_eq!(t.get(r).unwrap().expression(), "5 / s");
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
    // Unitless values are rounded as they are.
    assert_eq!(ev("floor(2.9999999999999996)", "").unwrap(), 2.0);
}

#[test]
fn non_finite_intermediates_fail() {
    assert_eq!(kind("max(1; sqrt(-1))", ""), ErrorKind::NonFiniteResult);
    assert_eq!(kind("min(1; ln(0))", ""), ErrorKind::NonFiniteResult);
    assert_eq!(
        kind("if(sqrt(-1) > 0; 1; 2)", ""),
        ErrorKind::NonFiniteResult
    );
    assert_eq!(kind("not(1 / 0)", ""), ErrorKind::NonFiniteResult);
    assert_eq!(kind("atan(1 / 0)", "rad"), ErrorKind::NonFiniteResult);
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
    close(ev("1 ft 2 in 3 in", "cm").unwrap(), 43.18);
    let s = standardize_expression("1ft 2in 3in", "cm", &mm(), &NoVariables).unwrap();
    assert_eq!(s, "1 ft 2 in 3 in");
}

#[test]
fn percent_before_a_logical_operator() {
    // `%` before `and` / `or` is the percent unit, which is not a condition.
    let e = ev("50% and true", "").unwrap_err();
    assert_eq!((e.kind, e.position), (ErrorKind::UnitsDontEval, 0));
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
            assert_eq!((e.kind, e.position), (ErrorKind::SameVariableUsed, 4));
        }
        other => panic!("{other:?}"),
    }
    let e = t
        .modify(&[(a, ParameterEdit::Expression("b".into()))])
        .unwrap_err();
    assert_eq!(e.api_code(), 200);
    assert_eq!(e.batch_api_code(), 3);
    assert_eq!(t.get(a).unwrap().expression(), "1 mm");
    assert_eq!(t.get(b).unwrap().expression(), "a");
}

#[test]
fn batch_rolls_back_when_an_existing_dependent_fails() {
    let mut t = ParameterTable::new(mm());
    let a = t.add("a", "2", "", "").unwrap();
    let b = t.add("b", "1 / a", "", "").unwrap();
    let c = t.add("c", "5", "mm", "").unwrap();
    // `a` becomes 0, so the existing `b` no longer evaluates: nothing changes.
    let e = t
        .modify(&[
            (c, ParameterEdit::Expression("7".into())),
            (a, ParameterEdit::Expression("0".into())),
        ])
        .unwrap_err();
    assert_eq!(e.batch_api_code(), 3);
    assert_eq!(t.get(a).unwrap().expression(), "2");
    assert_eq!(t.value(a).unwrap(), 2.0);
    assert_eq!(t.get(b).unwrap().expression(), "1 / a");
    assert_eq!(t.value(b).unwrap(), 0.5);
    assert_eq!(t.get(c).unwrap().expression(), "5 mm");
    close(t.value(c).unwrap(), 0.5);
}

#[test]
fn empty_batch_succeeds_and_recomputes() {
    let _rng = lock_rng_test();
    let mut t = ParameterTable::new(mm());
    set_random_seed(7);
    let r = t.add("r", "random()", "", "").unwrap();
    let before = t.value(r).unwrap();
    t.modify(&[]).unwrap();
    assert_ne!(t.value(r).unwrap(), before);
}

#[test]
fn failed_rename_changes_nothing() {
    let _rng = lock_rng_test();
    // `area`'s unit depends on `n`'s value. Moving `n` to 3 in a full recompute (a random
    // value) makes `area` a volume, which fails to recompile, so `area` keeps its value;
    // renaming `n` then fails to recompile `area` and must leave every name and expression as
    // it was.
    let mut t = ParameterTable::new(mm());
    let mut seed = 0;
    let (n, area) = loop {
        set_random_seed(seed);
        let n = t.add("n", "if(random() > 0.5; 2; 3)", "", "").unwrap();
        if t.value(n).unwrap() == 2.0 {
            let area = t.add("area", "(3 cm)^n", "cm^2", "").unwrap();
            break (n, area);
        }
        t.delete(n).unwrap();
        seed += 1;
    };
    loop {
        let failures = t.recompute_all();
        if t.value(n).unwrap() == 3.0 {
            assert_eq!(failures, 1);
            break;
        }
    }
    close(t.value(area).unwrap(), 9.0);
    assert!(t.rename(n, "exponent").is_err());
    assert_eq!(t.id_by_name("n"), Some(n));
    assert_eq!(t.id_by_name("exponent"), None);
    assert_eq!(t.get(n).unwrap().name(), "n");
    assert_eq!(t.get(area).unwrap().expression(), "(3 cm) ^ n");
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
fn parentheses_do_not_change_a_compound_temperature() {
    // Whatever the offset rule is, writing the literal in parentheses must not change it.
    close(
        ev("(10 C) / s", "C/s").unwrap(),
        ev("10 C / s", "C/s").unwrap(),
    );
    close(
        ev("((10 C)) / s", "C/s").unwrap(),
        ev("10 C / s", "C/s").unwrap(),
    );
    close(
        ev("(-10 C) / s", "C/s").unwrap(),
        ev("-10 C / s", "C/s").unwrap(),
    );
    close(
        ev("1 / s * (10 C)", "C/s").unwrap(),
        ev("1 / s * 10 C", "C/s").unwrap(),
    );
}

#[test]
fn standardized_text_reads_back_the_same_value() {
    let cases = [
        ("2 mm ^ 2.0", "mm^2", "(2 mm) ^ 2"),
        ("-2 mm ^ 2.0", "mm^2", "(-2 mm) ^ 2"),
        ("2 mm ^ 1e1", "mm^10", "(2 mm) ^ 10"),
        ("1 ft 2 in ^ 2.0", "in^2", "(1 ft 2 in) ^ 2"),
        ("7 % 3", "m/s", "7 m / s % (3 m / s)"),
        ("10 % 4", "1/s", "10 / s % (4 / s)"),
        ("PI * 2", "mm", "PI * 2 mm"),
        ("2 * PI", "mm", "2 mm * PI"),
        ("10 mm^2", "mm^2", "10 mm^2"),
    ];
    for (src, units, want) in cases {
        let s = standardize_expression(src, units, &mm(), &NoVariables).unwrap();
        assert_eq!(s, want, "{src}");
        let a = ev(src, units).unwrap();
        // The standardized text carries its units: it reads back the same in internal units.
        close(ev(&s, "internalUnits").unwrap(), a);
        close(ev(&s, units).unwrap(), a);
    }
}

#[test]
fn full_recompute_recompiles_a_unit_that_moved_with_a_value() {
    let _rng = lock_rng_test();
    // `ratio` is unitless whatever `n` is; when a full recompute moves `n` from 2 to 3 the
    // ratio follows (9 to 27) instead of keeping a stale value.
    let mut t = ParameterTable::new(mm());
    let mut seed = 0;
    let (n, ratio) = loop {
        set_random_seed(seed);
        let n = t.add("n", "if(random() > 0.5; 2; 3)", "", "").unwrap();
        if t.value(n).unwrap() == 2.0 {
            let ratio = t.add("ratio", "(3 cm)^n / (1 cm)^n", "", "").unwrap();
            break (n, ratio);
        }
        t.delete(n).unwrap();
        seed += 1;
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
    // 20000 distinct parameters in one `max`: names, references and dependencies are
    // collected without quadratic de-duplication.
    let mut t = ParameterTable::new(mm());
    let n = 20_000;
    for i in 0..n {
        t.add(&format!("q_{i}"), &format!("{i}"), "mm", "").unwrap();
    }
    let args: Vec<String> = (0..n).map(|i| format!("q_{i}")).collect();
    let text = format!("max({})", args.join(";"));
    assert_eq!(parse(&text).unwrap().names().len(), n);
    let id = t.add("biggest", &text, "mm", "").unwrap();
    assert_eq!(t.get(id).unwrap().dependencies().len(), n);
    close(t.value(id).unwrap(), (n - 1) as f64 / 10.0);
}
