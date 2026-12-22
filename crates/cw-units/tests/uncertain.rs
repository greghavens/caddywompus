//! Behaviors chosen without confirmation against Fusion. Each test states what the port does
//! today and what to compare in a differential run; see `UNCERTAIN.md`.

use cw_units::simple::names;
use cw_units::{Dimensions, SimpleUnit, convert, format_units, parse_unit};

#[test]
#[ignore = "needs differential confirmation"]
fn unconfirmed_unit_spellings() {
    // Decoded reference: corroborated only by a GNU substitution map (registry); its scope of
    // application is not decoded. The spellings below are this port's choice. evaluateExpression
    // ("1 <spelling>", "internalUnits") for each spelling must succeed with the listed unit;
    // also try the unit-name strings reported by the units manager.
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
    // Decoded mechanism: onSupportsMagnitude is a per-class virtual hosted by export thunks that
    // also host unrelated methods (addresses in the registry), so the per-class true/false split
    // is not readable from the export table. The expectation is SI-style units only (not inch/foot/degree), which is the
    // set below. For every simple unit, evaluate "1 k<symbol>" and "1 m<symbol>": the set that
    // parses must equal the units marked as accepting prefixes here.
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
    // Decoded contract: the search matches the complete input first, then feeds leading
    // characters into the prefix table one at a time with the residual matched against all four
    // tables (step order in the registry); there is NO binding rule between a prefix form
    // (long/short) and a unit form (name/symbol). A second fallback that uppercases the whole
    // spelling via a locale facet parses "INCH" and "FT" (units without magnitudes) but not
    // "MM". So the reference parses "kilom" (long prefix + symbol), where this port rejects it:
    // the assertion below records that known divergence. MM, inches and "N m" failures are confirmed.
    assert!(parse_unit("MM").is_err());
    assert!(parse_unit("inches").is_err());
    assert!(parse_unit("N m").is_err());
    assert!(parse_unit("kilom").is_err());
}

#[test]
#[ignore = "needs differential confirmation"]
fn canonical_spacing_matches_format_units() {
    // The " * " / " / " spacing and the |power| exponent rule are confirmed by recorded
    // formatUnits outputs (see parse_convert.rs::canonical_spacing_recorded_format_units_outputs;
    // reconstruction-routine details in the registry). Unrecorded: the paren form for a
    // multi-factor denominator and the empty-numerator form. formatUnits("kg/(m*s)") and
    // formatUnits("1/s") under Fusion.
    let mut s = String::new();
    format_units("kg/(m*s)", &mut s).unwrap();
    assert_eq!(s, "kg / (m * s)");
    s.clear();
    format_units("1/s", &mut s).unwrap();
    assert_eq!(s, "1 / s");
}

#[test]
fn temperature_offset_in_compound_units() {
    // Confirmed: the offset path is taken only when the numerator is a single factor to the
    // first power and the denominator is empty; otherwise the conversion is a product chain of
    // the no-offset factors starting at 1.0 (operation order in the registry), so C/s converts
    // by difference while a lone unprefixed C keeps its offset.
    assert_eq!(convert(1.0, "C/s", "K/s", None).unwrap(), 1.0);
    assert_eq!(convert(1.0, "C", "K", None).unwrap(), 274.15);
}

#[test]
#[ignore = "needs differential confirmation"]
fn independent_dimensions() {
    // Confirmed: angle, solid angle, currency, percentage and pieces are separate unit types, so
    // % and rad are not compatible with a plain number. Unconfirmed: the exposure value's
    // quantity assignment (its class entry shows conversion 1.0 / offset 0 only, and its symbol
    // sits next to cd in the spelling pool; pool layout in the registry). Check whether percent, pieces, currency and angle
    // are compatible with a plain number (evaluateExpression("50 %", "") and ("1 rad", "")) and
    // where EV sits. Here they are independent.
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
fn prefixed_factor_rounding() {
    // Confirmed: a unit's base factor is the product of its conversion value raised to its power
    // times the prefix factor; the expression factor is a chain starting at 1.0 that multiplies
    // numerator factors and divides denominator factors in written order (power expansion in the
    // registry), without cancelling equal factors first. So 1 mm is bit-identical to 0.1
    // internal units, and in^3 is 2.54 multiplied three times left to right.
    assert_eq!(convert(1.0, "mm", "internalUnits", None).unwrap(), 0.1);
    assert_eq!(
        convert(1.0, "in^3", "internalUnits", None).unwrap(),
        2.54 * 2.54 * 2.54
    );
}
