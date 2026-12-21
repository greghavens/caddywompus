//! Behaviors chosen without confirmation against Fusion. Each test states what the port does
//! today and what to compare in a differential run; see `UNCERTAIN.md`.

use cw_units::simple::names;
use cw_units::{Dimensions, SimpleUnit, convert, format_units, parse_unit};

#[test]
#[ignore = "needs differential confirmation"]
fn unconfirmed_unit_spellings() {
    // evaluateExpression("1 <spelling>", "internalUnits") for each spelling below must succeed
    // with the listed unit; also try the unit-name strings reported by the units manager.
    assert_eq!(names::CIRCULAR_MIL, ("circularmil", "cmil"));
    assert_eq!(names::NAUTICAL_MILE, ("nauticalmile", "nmi"));
    assert_eq!(names::FAHRENHEIT_NAME, "fahrenheit");
    assert_eq!(names::HORSEPOWER_NAME, "horsepower");
    assert_eq!(names::STERADIAN_NAME, "steradian");
    assert_eq!(names::OUNCE_MASS, "ouncemass");
    assert_eq!(names::TON_FORCE, "tonforce");
    assert!(parse_unit("nmi").is_ok());
    // The degree sign is accepted as an alternative spelling of the degree.
    assert_eq!(parse_unit("°").unwrap().to_string(), "deg");
}

#[test]
#[ignore = "needs differential confirmation"]
fn magnitude_prefix_support_set() {
    // For every simple unit, evaluate "1 k<symbol>" and "1 m<symbol>": the set that parses
    // must equal the units marked as accepting prefixes here.
    let with: Vec<_> = SimpleUnit::ALL
        .iter()
        .filter(|u| u.def().supports_magnitude)
        .map(|u| u.abbreviation())
        .collect();
    assert_eq!(
        with,
        [
            "A", "cd", "coulomb", "farad", "g", "H", "Hz", "J", "K", "l", "lm", "lx", "m", "mole",
            "N", "ohm", "Pa", "rad", "s", "S", "sr", "T", "V", "W", "Wb"
        ]
    );
}

#[test]
#[ignore = "needs differential confirmation"]
fn case_plural_and_juxtaposition_rules() {
    // Compare: "1 MM" (case), "2 inches" (plural), "1 N m" (juxtaposed units) and
    // "1 kilom" (long prefix with a symbol).
    assert!(parse_unit("MM").is_err());
    assert!(parse_unit("inches").is_err());
    assert!(parse_unit("N m").is_err());
    assert!(parse_unit("kilom").is_err());
}

#[test]
#[ignore = "needs differential confirmation"]
fn canonical_spacing_matches_format_units() {
    // formatUnits("kg/(m*s)") and formatUnits("N*s/m^2") under Fusion.
    let mut s = String::new();
    format_units("kg/(m*s)", &mut s).unwrap();
    assert_eq!(s, "kg / (m * s)");
}

#[test]
#[ignore = "needs differential confirmation"]
fn temperature_offset_in_compound_units() {
    // convert(1, "C/s", "K/s") must be 1 (difference semantics) and convert(1, "C^1", "K") must
    // be 274.15 if a lone unit to the first power keeps its offset.
    assert_eq!(convert(1.0, "C/s", "K/s", None).unwrap(), 1.0);
    assert_eq!(convert(1.0, "C", "K", None).unwrap(), 274.15);
}

#[test]
#[ignore = "needs differential confirmation"]
fn independent_dimensions() {
    // Check whether percent, pieces, currency and angle are compatible with a plain number
    // (evaluateExpression("50 %", "") and ("1 rad", "")). Here they are independent.
    let pct = parse_unit("%").unwrap().dimensions();
    assert_eq!(pct.0[Dimensions::PERCENTAGE], 1);
    assert!(convert(1.0, "%", "", None).is_err());
    assert!(convert(1.0, "rad", "", None).is_err());
    // The exposure value is grouped with luminous intensity.
    assert!(
        parse_unit("EV")
            .unwrap()
            .is_dimensionally_equivalent(&parse_unit("cd").unwrap())
    );
}

#[test]
#[ignore = "needs differential confirmation"]
fn prefixed_factor_rounding() {
    // convert(1, "mm", "internalUnits") must be bit-identical to 0.1, and
    // convert(1, "in^3", "internalUnits") to 2.54*2.54*2.54 computed left to right.
    assert_eq!(convert(1.0, "mm", "internalUnits", None).unwrap(), 0.1);
    assert_eq!(
        convert(1.0, "in^3", "internalUnits", None).unwrap(),
        2.54 * 2.54 * 2.54
    );
}
