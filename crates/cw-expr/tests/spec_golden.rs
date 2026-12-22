//! Golden values for the documented language items: tokens, unit spellings recognized before
//! prefixes, magnitude prefixes, constants, operator set and argument separator.

mod common;

use common::{close, ev, kind};
use cw_expr::ErrorKind;

#[test]
fn inequality_and_negation_spellings() {
    // Inequality is `<>`; there is no `!=` and no `!` (negation is the function `not`).
    assert_eq!(ev("1 <> 2", "").unwrap(), 1.0);
    assert_eq!(ev("1 <> 1", "").unwrap(), 0.0);
    let e = ev("1 != 2", "").unwrap_err();
    assert_eq!((e.kind, e.position), (ErrorKind::FailedToParse, 2));
    let e = ev("!1", "").unwrap_err();
    assert_eq!((e.kind, e.position), (ErrorKind::FailedToParse, 0));
    assert_eq!(ev("not(1 > 2)", "").unwrap(), 1.0);
    // A single `=` is not a comparison.
    assert_eq!(kind("1 = 1", ""), ErrorKind::FailedToParse);
}

#[test]
fn unit_spellings_recognized_before_prefixes() {
    // `in` and `ft` are never split into a prefix and a unit (`ft` is not femtotesla).
    close(ev("1 in", "cm").unwrap(), 2.54);
    close(ev("1 inch", "cm").unwrap(), 2.54);
    close(ev("1 ft", "cm").unwrap(), 30.48);
    close(ev("1 foot", "cm").unwrap(), 30.48);
    close(ev("1 deg", "rad").unwrap(), core::f64::consts::PI / 180.0);
    close(
        ev("1 degree", "rad").unwrap(),
        core::f64::consts::PI / 180.0,
    );
    close(ev("1°", "rad").unwrap(), core::f64::consts::PI / 180.0);
    assert_eq!(ev("1 $", "$").unwrap(), 1.0);
    // Femtotesla is written `fT`.
    close(ev("1 fT", "T").unwrap(), 1e-15);
    // Prefixes apply to SI-style units only.
    for s in ["1 kin", "1 kft", "1 kdeg", "1 Ein"] {
        assert_eq!(kind(s, ""), ErrorKind::FailedToParse, "{s}");
    }
}

#[test]
fn magnitude_prefixes_long_and_short() {
    // Each prefix has a long and a short form with the same value (internal unit: cm for
    // length, so 1 km is 1e5 cm).
    let table: [(&str, &str, f64); 16] = [
        ("exa", "E", 1e18),
        ("peta", "P", 1e15),
        ("tera", "T", 1e12),
        ("giga", "G", 1e9),
        ("mega", "M", 1e6),
        ("kilo", "k", 1e3),
        ("hecto", "h", 1e2),
        ("deca", "da", 1e1),
        ("deci", "d", 1e-1),
        ("centi", "c", 1e-2),
        ("milli", "m", 1e-3),
        ("micro", "", 1e-6),
        ("nano", "n", 1e-9),
        ("pico", "p", 1e-12),
        ("femto", "f", 1e-15),
        ("atto", "a", 1e-18),
    ];
    for (long, short, v) in table {
        let want = v * 100.0;
        for text in [format!("1 {long}meter"), format!("1 {short}m")] {
            if text != "1 m" {
                let v = ev(&text, "m").unwrap_or_else(|e| panic!("{text}: {e}"));
                close(v, want);
            }
        }
    }
    // `micro` has no short form: `um` and `µm` are not prefixed metres.
    assert_eq!(kind("1 um", "m"), ErrorKind::FailedToParse);
    assert_eq!(kind("1 µm", "m"), ErrorKind::FailedToParse);
    // Prefixes are case-sensitive: `Mm` is a megametre, `mM` is nothing.
    close(ev("1 Mm", "m").unwrap(), 1e8);
    assert_eq!(kind("1 mM", "m"), ErrorKind::FailedToParse);
}

#[test]
fn constant_e_versus_exa_prefix() {
    // `E` alone is the constant; `E` followed by a unit is the exa prefix.
    assert_eq!(ev("E", "").unwrap(), core::f64::consts::E);
    assert_eq!(ev("2 * E", "").unwrap(), 2.0 * core::f64::consts::E);
    close(ev("1 Em", "m").unwrap(), 1e20);
    close(ev("1Em", "m").unwrap(), 1e20);
    // A number literal's exponent needs digits: `1E3` is 1000, `1Em` one exametre.
    assert_eq!(ev("1E3", "").unwrap(), 1000.0);
    // The constant cannot follow a number like a unit.
    assert_eq!(kind("2 E", ""), ErrorKind::FailedToParse);
}

#[test]
// The literals are the exact documented values, compared bit for bit.
#[allow(clippy::approx_constant)]
fn constants_exact_values_and_units() {
    assert_eq!(ev("PI", "").unwrap(), 3.141592653589793);
    assert_eq!(ev("E", "").unwrap(), 2.718281828459045);
    assert_eq!(ev("Gravity", "m/s^2").unwrap(), 980.665);
    assert_eq!(ev("SpeedOfLight", "m/s").unwrap(), 29979245800.0);
    // Gravity is an acceleration and the speed of light a speed.
    assert_eq!(kind("Gravity", "m/s"), ErrorKind::UnitMismatch);
    assert_eq!(kind("SpeedOfLight", "m/s^2"), ErrorKind::UnitMismatch);
    assert_eq!(ev("true", "").unwrap(), 1.0);
    assert_eq!(ev("false", "").unwrap(), 0.0);
}

#[test]
fn operator_precedence_and_associativity() {
    // Highest first: unary minus, `^` (left-associative), `* / %`, `+ -`, comparisons,
    // `and`, `or`. Fusion's power level folds left (recorded at registry r2 item 1), so
    // `2^3^2` is `(2^3)^2`.
    assert_eq!(ev("2 ^ 3 ^ 2", "").unwrap(), 64.0);
    assert_eq!(ev("2 ^ -1", "").unwrap(), 0.5);
    assert_eq!(ev("10 - 2 - 3", "").unwrap(), 5.0);
    assert_eq!(ev("12 / 3 / 2", "").unwrap(), 2.0);
    assert_eq!(ev("2 + 3 * 4 ^ 2", "").unwrap(), 50.0);
    assert_eq!(ev("7 % 4 * 2", "").unwrap(), 6.0);
    assert_eq!(ev("1 + 2 > 2", "").unwrap(), 1.0);
    assert_eq!(ev("1 or 0 and 0", "").unwrap(), 1.0);
    assert_eq!(ev("(1 or 0) and 0", "").unwrap(), 0.0);
    assert_eq!(ev("1 > 2 or 3 > 2 and 2 > 1", "").unwrap(), 1.0);
}

#[test]
fn argument_separator() {
    assert_eq!(ev("pow(2; 10)", "").unwrap(), 1024.0);
    assert_eq!(ev("max(1; 5; 3)", "").unwrap(), 5.0);
    assert_eq!(kind("pow(2, 10)", ""), ErrorKind::FailedToParse);
    // Wrong argument counts fail at the function name.
    for s in [
        "pow(2)",
        "if(1; 2)",
        "sin()",
        "max()",
        "random(1)",
        "not(1; 2)",
    ] {
        let e = ev(s, "").unwrap_err();
        assert_eq!((e.kind, e.position), (ErrorKind::FailedToParse, 0), "{s}");
    }
}

#[test]
fn function_values() {
    let pi = core::f64::consts::PI;
    // Trigonometric functions read a bare number in the document's angle unit (degrees).
    close(ev("sin(90)", "").unwrap(), 1.0);
    close(ev("cos(60)", "").unwrap(), 0.5);
    close(ev("tan(45 deg)", "").unwrap(), 1.0);
    close(ev(&format!("sin({} rad)", pi / 6.0), "").unwrap(), 0.5);
    // Inverse functions return an angle (internally radians).
    close(ev("asin(1)", "deg").unwrap(), pi / 2.0);
    close(ev("acos(0.5)", "deg").unwrap(), pi / 3.0);
    close(ev("atan(1)", "rad").unwrap(), pi / 4.0);
    assert_eq!(kind("asin(1)", "mm"), ErrorKind::UnitMismatch);
    assert_eq!(kind("asin(1 mm)", "deg"), ErrorKind::UnitsDontEval);
    // exp, ln, log (base 10), sqrt, pow.
    close(ev("exp(1)", "").unwrap(), core::f64::consts::E);
    close(ev("ln(E)", "").unwrap(), 1.0);
    close(ev("log(1000)", "").unwrap(), 3.0);
    assert_eq!(kind("ln(1 mm)", ""), ErrorKind::UnitsDontEval);
    close(ev("sqrt(16 mm^2)", "mm").unwrap(), 0.4);
    close(ev("pow(3 mm; 2)", "mm^2").unwrap(), 0.09);
    assert_eq!(kind("pow(2; 1 mm)", ""), ErrorKind::UnitsDontEval);
    // Rounding keeps the unit and rounds in it.
    assert_eq!(ev("floor(-2.5)", "").unwrap(), -3.0);
    assert_eq!(ev("ceil(-2.5)", "").unwrap(), -2.0);
    assert_eq!(ev("round(2.5)", "").unwrap(), 3.0);
    close(ev("floor(2.7 in)", "in").unwrap(), 2.0 * 2.54);
    close(ev("abs(-3 mm)", "mm").unwrap(), 0.3);
    close(ev("sign(-3 mm)", "mm").unwrap(), -0.1);
    // max / min keep the unit; arguments must be equivalent.
    close(ev("max(1 mm; 2 in; 3 cm)", "mm").unwrap(), 5.08);
    close(ev("min(1 mm; 2 in; 3 cm)", "mm").unwrap(), 0.1);
    assert_eq!(kind("max(1 mm; 1 kg)", ""), ErrorKind::UnitsDontEval);
    // if picks a branch; branches must be equivalent.
    close(ev("if(1 > 2; 1 mm; 2 in)", "mm").unwrap(), 5.08);
    assert_eq!(kind("if(1 > 2; 1 mm; 1 kg)", ""), ErrorKind::UnitsDontEval);
}

#[test]
fn documented_api_examples() {
    // "1" with millimetres is 0.1 cm; "1cm + 1in" is 3.54 cm.
    assert_eq!(ev("1", "mm").unwrap(), 0.1);
    close(ev("1cm + 1in", "cm").unwrap(), 3.54);
    close(ev("1cm + 1in", "DefaultDistance").unwrap(), 3.54);
    close(ev("1 cm + 1", "internalUnits").unwrap(), 2.0);
    // A unit argument that is not a unit.
    assert_eq!(
        kind("1", "furlongs per fortnight"),
        ErrorKind::BadUnitString
    );
}
