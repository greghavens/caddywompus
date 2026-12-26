//! Unit arithmetic, implicit units and dimension checking.

mod common;

use common::{close, compile_any, ev, kind, mm, u};
use cw_expr::{
    CompileOptions, Constant, ErrorKind, Expected, Expression, NoVariables, ResultType,
    evaluate_expression,
};
use cw_units::{UnitContext, UnitSystem};

#[test]
fn bare_number_takes_expected_unit() {
    assert_eq!(ev("1", "mm").unwrap(), 0.1);
    assert_eq!(ev("2", "in").unwrap(), 5.08);
    // The internal-units sentinel is not a unit string for the units manager's calls.
    assert_eq!(kind("1", "internalUnits"), ErrorKind::BadUnitString);
    assert_eq!(ev("1", "").unwrap(), 1.0);
    // DefaultDistance is the document length unit.
    assert_eq!(ev("10", "DefaultDistance").unwrap(), 1.0);
    let inch = UnitContext::for_system(UnitSystem::InchOunce);
    assert_eq!(
        evaluate_expression("1", "DefaultDistance", &inch, &NoVariables).unwrap(),
        2.54
    );
}

#[test]
fn documented_examples() {
    close(ev("1cm + 1in", "cm").unwrap(), 3.54);
    close(ev("1cm + 1in", "DefaultDistance").unwrap(), 3.54);
    assert_eq!(ev("18 in", "ft").unwrap(), 45.72);
}

#[test]
fn bare_sibling_keeps_its_own_default_unit() {
    // A bare number next to a length keeps its own default unit (the expected mm) when that
    // is a length: `1 cm + 1` is 1.1 cm when mm are expected, 2 cm when cm are.
    close(ev("1 cm + 1", "mm").unwrap(), 1.1);
    close(ev("1 cm + 1", "cm").unwrap(), 2.0);
    close(ev("1 + 1 in", "mm").unwrap(), 2.64);
    close(ev("1 in - 1", "mm").unwrap(), 2.44);
    // Without an expected length the units manager's calls carry no unit system, so the
    // bare number has no unit to take.
    assert_eq!(kind("1 cm + 1", ""), ErrorKind::UnitsDontEval);
    assert_eq!(kind("1 cm + 1", "kg"), ErrorKind::UnitsDontEval);
    // In a context that carries the document's system (parameters), an expected unit of
    // another kind gives the bare number the document's unit for the dimension.
    let e = Expression::compile(
        "1 cm + 1",
        &CompileOptions::expecting(Expected::Internal).with_context(mm()),
        &NoVariables,
    )
    .unwrap();
    close(e.evaluate(&NoVariables).unwrap(), 1.1);
    // Modulo adopts nothing.
    assert_eq!(kind("7 in % 2", "mm"), ErrorKind::UnitsDontEval);
    // Comparisons read the bare side in its own default unit when that fits, else in the
    // other side's exact unit.
    assert_eq!(ev("if(1 in > 0.5; 1; 2)", "mm").unwrap(), 0.1);
    assert_eq!(ev("if(1 in > 30; 1; 2)", "mm").unwrap(), 0.2);
    assert_eq!(
        compile_any("1 s > 2")
            .evaluate(&cw_expr::NoVariables)
            .unwrap(),
        0.0
    );
    close(ev("max(1; 0.1 in)", "mm").unwrap(), 0.254);
}

#[test]
fn multiplication_keeps_scalars_unitless() {
    // A product of bare numbers takes the expected unit once.
    close(ev("2 * 3", "mm").unwrap(), 0.6);
    close(ev("10 / 4", "mm").unwrap(), 0.25);
    close(ev("10 mm * 2", "mm").unwrap(), 2.0);
    close(ev("2 * 10 mm", "mm").unwrap(), 2.0);
    close(ev("10 mm / 2", "mm").unwrap(), 0.5);
    // A ratio of lengths is dimensionless, then read in the expected unit.
    close(ev("10 mm / 2 mm", "mm").unwrap(), 0.5);
}

#[test]
fn unit_products_and_quotients() {
    close(ev("2 mm * 3 mm", "mm^2").unwrap(), 0.06);
    close(ev("2 mm * 3 mm", "cm*cm").unwrap(), 0.06);
    close(ev("6 mm^2 / 2 mm", "mm").unwrap(), 0.3);
    close(ev("10 m / 2 s", "m/s").unwrap(), 500.0);
    close(ev("10 m/s", "m/s").unwrap(), 1000.0);
    close(ev("1 / 2 s", "Hz").unwrap(), 0.5);
    close(ev("3 kg * 2 m / s^2", "N").unwrap(), 600.0);
    close(ev("1 N", "").unwrap(), 100.0);
    close(ev("1 mm^3", "").unwrap(), 0.001);
    // A unit string has no numbers and does not start with an operator, so an inverse unit
    // has no spelling: the unit string is checked before the expression.
    close(ev("1 / 1 mm", "").unwrap(), 10.0);
    assert_eq!(kind("1 / 1 mm", "1/cm"), ErrorKind::BadUnitString);
    assert_eq!(kind("1 / 1 mm", "/mm"), ErrorKind::BadUnitString);
    // A unit power is a whole number from 1.
    let e = ev("1 mm^-1", "mm").unwrap_err();
    assert_eq!((e.kind, e.position), (ErrorKind::FailedToParse, 4));
}

#[test]
fn unit_spellings() {
    close(ev("5\"", "in").unwrap(), 12.7);
    close(ev("5 \"", "in").unwrap(), 12.7);
    close(ev("90°", "deg").unwrap(), core::f64::consts::FRAC_PI_2);
    close(ev("90 deg", "rad").unwrap(), core::f64::consts::FRAC_PI_2);
    close(ev("1 inch + 1 in", "in").unwrap(), 5.08);
    close(ev("1 foot", "in").unwrap(), 30.48);
    close(ev("1 ft", "in").unwrap(), 30.48);
    close(ev("1 millimeter", "mm").unwrap(), 0.1);
    close(ev("2 km", "m").unwrap(), 200000.0);
    close(ev("1 kN", "N").unwrap(), 100000.0);
    close(ev("1 MPa", "Pa").unwrap(), 10000.0);
    close(ev("5 $", "dol").unwrap(), 5.0);
}

#[test]
fn micro_has_no_short_prefix() {
    assert_eq!(kind("1 um", "mm"), ErrorKind::FailedToParse);
    close(ev("1 micrometer", "mm").unwrap(), 1e-4);
    close(ev("1 micron", "mm").unwrap(), 1e-4);
}

#[test]
fn feet_and_inches() {
    // Quantities side by side are not added; the feet-inch form is one number.
    assert_eq!(kind("1 ft 2 in", "in"), ErrorKind::NoResult);
    close(ev("1' 2\"", "in").unwrap(), 35.56);
    close(ev("1'-2 1/2\"", "in").unwrap(), 36.83);
    close(ev("-1' 2\"", "in").unwrap(), -35.56);
    close(ev("1' 2\" * 2", "in").unwrap(), 71.12);
    // Degrees, minutes and seconds.
    close(ev("30° 15'", "deg").unwrap(), 30.25f64.to_radians());
    close(ev("30deg 15' 36\"", "deg").unwrap(), 30.26f64.to_radians());
    assert_eq!(kind("10 deg 30 deg", "deg"), ErrorKind::NoResult);
}

#[test]
fn percent_sign_is_modulo() {
    assert_eq!(ev("7 % 3", "").unwrap(), 1.0);
    assert_eq!(ev("-7 % 3", "").unwrap(), -1.0);
    assert_eq!(ev("7.5 % 2", "").unwrap(), 1.5);
    let e = ev("50%", "").unwrap_err();
    assert_eq!((e.kind, e.position), (ErrorKind::FailedToParse, 3));
}

#[test]
fn negative_literal_with_offset_unit() {
    // Minus twenty degrees Celsius, not minus (twenty degrees Celsius).
    close(ev("-20 C", "K").unwrap(), 253.15);
    close(ev("20 C", "K").unwrap(), 293.15);
    close(ev("-(20 C)", "K").unwrap(), -293.15);
    close(ev("32 F", "C").unwrap(), 273.15);
    // A bare number read in Celsius takes the offset, once for a whole bare sum.
    close(ev("25", "C").unwrap(), 298.15);
    close(ev("20 + 5", "C").unwrap(), 298.15);
    close(ev("-(25)", "C").unwrap(), 248.15);
}

#[test]
fn units_dont_eval() {
    assert_eq!(kind("1 mm + 1 kg", "mm"), ErrorKind::UnitsDontEval);
    // Comparisons do not check dimensions; the result's unit is the quotient of the sides.
    assert_eq!(ev("1 mm > 1 s", "").unwrap(), 0.0);
    assert_eq!(ev("1 mm > 1 s", "m/s").unwrap(), 0.0);
    assert_eq!(kind("1 mm > 1 s", "mm"), ErrorKind::UnitMismatch);
    assert_eq!(kind("max(1 mm; 1 s)", "mm"), ErrorKind::UnitsDontEval);
    assert_eq!(kind("if(1 > 0; 1 mm; 1 s)", "mm"), ErrorKind::UnitsDontEval);
    assert_eq!(kind("2 ^ (1 mm)", ""), ErrorKind::UnitsDontEval);
    assert_eq!(kind("(1 mm) ^ 0.5", ""), ErrorKind::UnitsDontEval);
    assert_eq!(kind("sqrt(1 mm)", "mm"), ErrorKind::UnitsDontEval);
    assert_eq!(kind("sin(1 mm)", ""), ErrorKind::UnitsDontEval);
    // Inverse functions take the raw internal value.
    close(
        ev("asin(1 deg)", "deg").unwrap(),
        (1f64.to_radians()).asin(),
    );
    assert_eq!(kind("exp(1 mm)", ""), ErrorKind::UnitsDontEval);
    assert_eq!(kind("'a' * 2", ""), ErrorKind::UnitsDontEval);
    // Logic does not check dimensions either: the bare 1 takes mm, and a length is a
    // condition (non-zero is true).
    assert_eq!(ev("1 mm and 1", "").unwrap(), 1.0);
    assert_eq!(ev("if(1 mm; 1; 2)", "").unwrap(), 1.0);
    assert_eq!(kind("'a' and true", ""), ErrorKind::UnitsDontEval);
    // A unit holds any number of distinct factors (recorded with 17 and 18), in a literal's
    // unit and in a product of quantities alike.
    let factors = [
        "m", "ft", "in", "yd", "mi", "s", "hr", "min", "g", "lbmass", "K", "N", "Pa", "J", "W",
        "V", "Hz", "ohm",
    ];
    for (n, bits) in [(17, 0x4522_7769_d444_b433_u64), (18, 0x45f6_8ac4_af9d_ddf8)] {
        let f = &factors[..n];
        let literal = format!("1 {}", f.join("*"));
        assert_eq!(ev(&literal, "").unwrap().to_bits(), bits, "{literal}");
        let product = format!("1 {}", f.join(" * 1 "));
        assert_eq!(ev(&product, "").unwrap().to_bits(), bits, "{product}");
    }
}

#[test]
fn unit_mismatch_against_expected() {
    let e = ev("1 kg", "mm").unwrap_err();
    assert_eq!(e.kind, ErrorKind::UnitMismatch);
    // Empty units leave the result unconstrained.
    close(ev("1 mm", "").unwrap(), 0.1);
    assert_eq!(kind("1 mm * 1 mm", "mm"), ErrorKind::UnitMismatch);
    assert_eq!(kind("'text'", "mm"), ErrorKind::UnitMismatch);
    assert_eq!(kind("1", "Text"), ErrorKind::UnitMismatch);
    assert_eq!(kind("'text'", ""), ErrorKind::UnitMismatch);
}

#[test]
fn bad_unit_string() {
    assert_eq!(kind("1", "furlong"), ErrorKind::BadUnitString);
    assert_eq!(kind("1", "1/mm"), ErrorKind::BadUnitString);
    // A unit string is read up to its first error, so a trailing operator is ignored.
    close(ev("1", "mm/").unwrap(), 0.1);
    close(ev("1", "mm^2^2").unwrap(), 0.01);
}

#[test]
fn powers_and_roots() {
    close(ev("(2 mm)^2", "mm^2").unwrap(), 0.04);
    close(ev("pow(2 mm; 3)", "mm^3").unwrap(), 0.008);
    close(ev("sqrt(16 mm^2)", "mm").unwrap(), 0.4);
    close(ev("sqrt(4 m^2 / 1 s^2)", "m/s").unwrap(), 200.0);
    close(ev("(4 mm^2)^0.5", "mm").unwrap(), 0.2);
    close(ev("(2 mm)^(1+1)", "mm^2").unwrap(), 0.04);
    close(ev("(2 mm)^-1", "").unwrap(), 5.0);
    close(ev("(2 mm)^0", "").unwrap(), 1.0);
    assert_eq!(ev("2^10", "").unwrap(), 1024.0);
}

#[test]
fn constants() {
    assert_eq!(Constant::Pi.value(), core::f64::consts::PI);
    assert_eq!(Constant::Pi.value().to_bits(), 0x400921FB54442D18);
    assert_eq!(Constant::E.value().to_bits(), 0x4005BF0A8B145769);
    assert_eq!(Constant::Gravity.value(), 980.665);
    assert_eq!(Constant::SpeedOfLight.value(), 29979245800.0);
    assert_eq!(ev("PI", "").unwrap(), core::f64::consts::PI);
    assert_eq!(ev("E", "").unwrap(), core::f64::consts::E);
    close(ev("Gravity", "m/s^2").unwrap(), 980.665);
    close(ev("SpeedOfLight", "m/s").unwrap(), 29979245800.0);
    assert_eq!(kind("Gravity", "mm"), ErrorKind::UnitMismatch);
    // A unitless constant next to a length takes its unit.
    close(
        ev("PI + 1 mm", "mm").unwrap(),
        (core::f64::consts::PI + 1.0) * 0.1,
    );
    close(
        ev("2 * PI", "mm").unwrap(),
        2.0 * core::f64::consts::PI * 0.1,
    );
    close(ev("Gravity * 2 s", "m/s").unwrap(), 1961.33);
    let e = compile_any("Gravity");
    assert_eq!(e.result_type(), ResultType::Number(u("cm/s^2")));
}

#[test]
fn booleans() {
    assert_eq!(ev("true", "").unwrap(), 1.0);
    assert_eq!(ev("false", "").unwrap(), 0.0);
    assert_eq!(compile_any("1 > 0").result_type(), ResultType::Boolean);
    assert_eq!(kind("true + 1", ""), ErrorKind::UnitsDontEval);
    assert_eq!(ev("true * 2", "").unwrap(), 2.0);
    assert_eq!(ev("not(1 > 2)", "").unwrap(), 1.0);
    assert_eq!(ev("true == false", "").unwrap(), 0.0);
}

#[test]
fn standalone_unit_names() {
    // A unit standing alone is one of that unit.
    close(ev("10 m / s", "m/s").unwrap(), 1000.0);
    close(ev("mm", "mm").unwrap(), 0.1);
}

#[test]
fn result_units() {
    assert_eq!(compile_any("10 mm").unit(), Some(u("mm")));
    assert_eq!(compile_any("1 mm + 1 in").unit(), Some(u("mm")));
    assert_eq!(compile_any("1 in + 1 mm").unit(), Some(u("in")));
    assert_eq!(compile_any("2 mm * 3 in").unit(), Some(u("mm*in")));
    assert_eq!(compile_any("3").unit(), Some(u("")));
    assert_eq!(compile_any("asin(1)").unit(), Some(u("rad")));
    assert_eq!(compile_any("'a'").result_type(), ResultType::Text);
    let e = Expression::compile(
        "3",
        &CompileOptions::expecting(Expected::Unit(u("in"))).with_context(mm()),
        &NoVariables,
    )
    .unwrap();
    assert_eq!(e.unit(), Some(u("in")));
    assert_eq!(e.evaluate(&NoVariables).unwrap(), 7.62);
}
