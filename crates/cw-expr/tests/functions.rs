//! Every built-in function, with and without units.

mod common;

use common::{close, compile_any, ev, kind};
use cw_expr::{ErrorKind, Function, NoVariables};

const DEG: f64 = core::f64::consts::PI / 180.0;

#[test]
fn function_table() {
    let names: Vec<_> = Function::ALL.iter().map(|f| f.name()).collect();
    assert_eq!(
        names,
        [
            "cos", "acos", "cosh", "acosh", "sin", "asin", "sinh", "asinh", "tan", "atan", "tanh",
            "atanh", "sqrt", "exp", "pow", "ln", "log", "floor", "ceil", "round", "abs", "sign",
            "max", "min", "if", "not", "random"
        ]
    );
    for f in Function::ALL {
        assert_eq!(Function::from_name(f.name()), Some(f));
    }
}

#[test]
fn trigonometry_reads_bare_numbers_in_degrees() {
    close(ev("sin(30)", "").unwrap(), (30.0 * DEG).sin());
    close(ev("cos(60)", "").unwrap(), (60.0 * DEG).cos());
    close(ev("tan(45)", "").unwrap(), (45.0 * DEG).tan());
    close(ev("sin(PI / 2 * 1 rad)", "").unwrap(), 1.0);
    // `PI/2 rad` is PI divided by two radians, not an angle.
    assert_eq!(kind("sin(PI/2 rad)", ""), ErrorKind::UnitsDontEval);
    close(ev("sin(1 rad)", "").unwrap(), 1f64.sin());
    close(ev("cos(90 deg)", "").unwrap(), (90.0 * DEG).cos());
    close(ev("sinh(1 rad)", "").unwrap(), 1f64.sinh());
    close(ev("cosh(1 rad)", "").unwrap(), 1f64.cosh());
    close(ev("tanh(1 rad)", "").unwrap(), 1f64.tanh());
    // A unitless trig result times a length.
    close(
        ev("10 mm * sin(30)", "mm").unwrap(),
        1.0 * (30.0 * DEG).sin(),
    );
    close(ev("10 * sin(30)", "mm").unwrap(), 1.0 * (30.0 * DEG).sin());
}

#[test]
fn inverse_trigonometry_returns_angles() {
    close(ev("asin(1)", "deg").unwrap(), core::f64::consts::FRAC_PI_2);
    close(ev("acos(0)", "rad").unwrap(), core::f64::consts::FRAC_PI_2);
    close(ev("atan(1)", "deg").unwrap(), core::f64::consts::FRAC_PI_4);
    close(ev("asinh(1)", "rad").unwrap(), 1f64.asinh());
    close(ev("acosh(2)", "rad").unwrap(), 2f64.acosh());
    close(ev("atanh(0.5)", "rad").unwrap(), 0.5f64.atanh());
    close(ev("asin(1 mm / 2 mm)", "deg").unwrap(), 0.5f64.asin());
    assert_eq!(kind("asin(1)", "mm"), ErrorKind::UnitMismatch);
    // Outside the domain.
    assert_eq!(kind("asin(2)", "deg"), ErrorKind::OutsideDomain);
    assert_eq!(kind("acos(-1.5)", "deg"), ErrorKind::OutsideDomain);
    assert_eq!(kind("acosh(0)", "rad"), ErrorKind::OutsideDomain);
    assert_eq!(kind("atanh(2)", "rad"), ErrorKind::OutsideDomain);
    assert_eq!(kind("atanh(1)", "rad"), ErrorKind::NonFiniteResult);
}

#[test]
fn exponentials_and_logarithms() {
    close(ev("exp(1)", "").unwrap(), core::f64::consts::E);
    close(ev("ln(E)", "").unwrap(), 1.0);
    close(ev("log(1000)", "").unwrap(), 3.0);
    close(ev("log(2 mm / 1 mm)", "").unwrap(), 2f64.log10());
    assert_eq!(kind("ln(0)", ""), ErrorKind::NonFiniteResult);
    assert_eq!(kind("ln(-1)", ""), ErrorKind::NonFiniteResult);
    assert_eq!(kind("log(1 mm)", ""), ErrorKind::UnitsDontEval);
}

#[test]
fn sqrt_and_pow() {
    assert_eq!(ev("sqrt(16)", "").unwrap(), 4.0);
    assert_eq!(ev("pow(2; 10)", "").unwrap(), 1024.0);
    assert_eq!(ev("pow(4; 0.5)", "").unwrap(), 2.0);
    assert_eq!(kind("sqrt(-1)", ""), ErrorKind::NonFiniteResult);
    assert_eq!(kind("pow(2; 1 mm)", ""), ErrorKind::UnitsDontEval);
}

#[test]
fn rounding_acts_in_the_value_unit() {
    assert_eq!(ev("floor(2.7)", "").unwrap(), 2.0);
    assert_eq!(ev("ceil(2.1)", "").unwrap(), 3.0);
    assert_eq!(ev("round(2.5)", "").unwrap(), 3.0);
    assert_eq!(ev("round(-2.5)", "").unwrap(), -3.0);
    assert_eq!(ev("floor(-2.5)", "").unwrap(), -3.0);
    // 1.5 in is 3.81 cm: rounding in inches gives 1 in, not 3 cm.
    close(ev("floor(1.5 in)", "in").unwrap(), 2.54);
    close(ev("ceil(1.5 in)", "in").unwrap(), 5.08);
    close(ev("round(1.4 in)", "in").unwrap(), 2.54);
    // A bare argument takes the expected unit, then rounds in it.
    close(ev("floor(2.7)", "mm").unwrap(), 0.2);
    close(ev("round(12.5 mm)", "mm").unwrap(), 1.3);
}

#[test]
fn abs_keeps_the_unit_and_sign_is_unitless() {
    close(ev("abs(-3 mm)", "mm").unwrap(), 0.3);
    assert_eq!(ev("abs(-3)", "").unwrap(), 3.0);
    // sign is 1 above zero, else 0, with no unit.
    assert_eq!(ev("sign(-3 mm)", "").unwrap(), 0.0);
    assert_eq!(ev("sign(3 in)", "").unwrap(), 1.0);
    assert_eq!(ev("sign(0)", "").unwrap(), 0.0);
    assert_eq!(
        compile_any("sign(3 in)").unit(),
        Some(cw_units::ComplexUnit::UNITLESS)
    );
}

#[test]
fn max_and_min() {
    assert_eq!(ev("max(1; 5)", "").unwrap(), 5.0);
    assert_eq!(ev("min(1; 5)", "").unwrap(), 1.0);
    // Exactly two arguments.
    assert_eq!(kind("max(1; 5; 3)", ""), ErrorKind::FailedToParse);
    assert_eq!(kind("max(4)", ""), ErrorKind::FailedToParse);
    close(ev("max(1 in; 30 mm)", "mm").unwrap(), 3.0);
    close(ev("min(1 in; 30 mm)", "mm").unwrap(), 2.54);
    assert_eq!(
        compile_any("max(1 in; 30 mm)").unit(),
        Some(common::u("in"))
    );
    assert_eq!(kind("max(1 in; 1 kg)", "mm"), ErrorKind::UnitsDontEval);
}

#[test]
fn if_and_logic() {
    assert_eq!(ev("if(1 > 0; 10; 20)", "").unwrap(), 10.0);
    assert_eq!(ev("if(1 < 0; 10; 20)", "").unwrap(), 20.0);
    assert_eq!(ev("if(true and false; 1; 2)", "").unwrap(), 2.0);
    assert_eq!(ev("if(true or false; 1; 2)", "").unwrap(), 1.0);
    assert_eq!(ev("if(not(false); 1; 2)", "").unwrap(), 1.0);
    // Only the chosen branch is evaluated.
    assert_eq!(ev("if(true; 1; 1 / 0)", "").unwrap(), 1.0);
    assert_eq!(kind("if(false; 1; 1 / 0)", ""), ErrorKind::DivisionByZero);
    // Branches must have equivalent units; a bare branch takes its own default unit when it
    // is a length (here the expected millimetre).
    close(ev("if(true; 1; 2 in)", "mm").unwrap(), 0.1);
    close(ev("if(false; 1; 2 in)", "mm").unwrap(), 5.08);
    // Numbers as conditions: non-zero is true.
    assert_eq!(ev("if(2; 1; 0)", "").unwrap(), 1.0);
    assert_eq!(ev("if(0; 1; 0)", "").unwrap(), 0.0);
    // Nested.
    assert_eq!(ev("if(1 > 2; 1; if(2 > 1; 2; 3))", "").unwrap(), 2.0);
}

/// The C runtime generator's draws from a seed: the state steps as `state * 214013 +
/// 2531011` and each draw is bits 16 to 30 of the new state, over 32767.
fn crt_draws(seed: u32, n: usize) -> Vec<f64> {
    let mut state = seed;
    (0..n)
        .map(|_| {
            state = state.wrapping_mul(214_013).wrapping_add(2_531_011);
            f64::from((state >> 16) & 0x7fff) / 32767.0
        })
        .collect()
}

#[test]
fn random_is_in_unit_interval() {
    // A fresh thread seeds its generator from the clock (whole seconds) on its first draw.
    let (before, draws, after) = std::thread::spawn(|| {
        let secs = || {
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap()
                .as_secs()
        };
        let e = compile_any("random()");
        assert!(e.uses_random());
        let before = secs();
        let draws: Vec<f64> = (0..10_000)
            .map(|_| e.evaluate(&NoVariables).unwrap())
            .collect();
        (before, draws, secs())
    })
    .join()
    .unwrap();
    // The sequence is the C runtime generator's from the seed of that second.
    assert!(
        (before..=after).any(|s| crt_draws(s as u32, draws.len()) == draws),
        "the draws follow no clock seed between {before} and {after}"
    );
    // A whole number from 0 to 32767 over 32767: the interval is closed.
    assert!(draws.iter().all(|v| (0.0..=1.0).contains(v)));
    assert!(
        draws
            .iter()
            .all(|v| (v * 32767.0 - (v * 32767.0).round()).abs() < 1e-6)
    );
    // Spread over the interval: every tenth of it is hit about equally.
    let mut buckets = [0usize; 10];
    for v in &draws {
        buckets[((v * 10.0) as usize).min(9)] += 1;
    }
    assert!(
        buckets.iter().all(|&n| (800..1200).contains(&n)),
        "{buckets:?}"
    );
    let mean = draws.iter().sum::<f64>() / draws.len() as f64;
    assert!((mean - 0.5).abs() < 0.02, "{mean}");
    assert!(!compile_any("1 + 2").uses_random());
}

#[test]
fn division_by_zero() {
    // A divisor within 1e-8 of zero is a division by zero; modulo by zero is non-finite.
    assert_eq!(kind("1 / 0", ""), ErrorKind::DivisionByZero);
    assert_eq!(kind("1 / 1e-9", ""), ErrorKind::DivisionByZero);
    assert_eq!(ev("1 / 1e-7", "").unwrap(), 1e7);
    assert_eq!(kind("1 % 0", ""), ErrorKind::NonFiniteResult);
}
