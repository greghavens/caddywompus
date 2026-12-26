//! Unit-system rules confirmed against recorded reference results (`formatUnits`,
//! `evaluateExpression` and `isValidExpression` over every unit spelling with and without
//! prefixes).

use cw_units::{Dimensions, SimpleUnit, UnitError, convert, format_units, parse_unit};

fn fmt(s: &str) -> Result<String, UnitError> {
    let mut out = String::new();
    format_units(s, &mut out).map(|()| out)
}

#[test]
fn unit_spellings() {
    // Recorded: each spelling formats to the abbreviation shown.
    for (spelling, canonical) in [
        ("circular_mil", "circular_mil"),
        ("nauticalMile", "nauticalMile"),
        ("farenheit", "F"),
        ("horsepower", "hp"),
        ("steradian", "sr"),
        ("ouncemass", "ouncemass"),
        ("tonforce", "tonforce"),
        ("Atmospheres", "atm"),
        ("FluidOunce", "fl_oz"),
        ("ouncevolume", "fl_oz"),
        ("°", "deg"),
        ("\"", "in"),
        ("$", "dol"),
    ] {
        assert_eq!(fmt(spelling).as_deref(), Ok(canonical), "{spelling}");
    }
    // Recorded failures: these are not spellings of any unit.
    for s in [
        "cmil",
        "nmi",
        "circularmil",
        "fahrenheit",
        "inches",
        "%",
        "1/s",
    ] {
        assert!(fmt(s).is_err(), "{s}");
    }
    // Empty text is a bad argument (code 3), not a unit string.
    assert_eq!(fmt(""), Err(UnitError::InvalidArgument));
}

#[test]
fn magnitude_prefix_support_set() {
    // Recorded: `k<abbreviation>` formats for exactly these units.
    let with: Vec<_> = SimpleUnit::ALL
        .iter()
        .filter(|u| u.def().supports_magnitude)
        .map(|u| u.abbreviation())
        .collect();
    assert_eq!(
        with,
        [
            "A", "bar", "CCS", "CFM", "CIS", "CMH", "cd", "coulomb", "EV", "farad", "GPM", "g",
            "H", "Hz", "J", "K", "LPH", "l", "lm", "lx", "m", "mps", "mho", "mole", "N", "oersted",
            "ohm", "Pa", "poise", "rpm", "s", "S", "sr", "T", "V", "W", "Wb", "mH2O"
        ]
    );
    for u in SimpleUnit::ALL {
        let short = format!("k{}", u.abbreviation());
        let long = format!("kilo{}", u.abbreviation());
        let ok = u.def().supports_magnitude;
        assert_eq!(fmt(&short).is_ok(), ok, "{short}");
        assert_eq!(fmt(&long).is_ok(), ok, "{long}");
    }
}

#[test]
fn case_prefix_and_juxtaposition_rules() {
    // Recorded: a long prefix goes with an abbreviation and a short one with a name; micro
    // has no short form; the case-insensitive fallback takes units without prefixes only.
    assert_eq!(fmt("kilom").as_deref(), Ok("km"));
    assert_eq!(fmt("kmeter").as_deref(), Ok("km"));
    assert_eq!(fmt("microm").as_deref(), Ok("microm"));
    assert!(fmt("um").is_err());
    assert!(fmt("µm").is_err());
    assert_eq!(fmt("INCH").as_deref(), Ok("in"));
    assert_eq!(fmt("Grad").as_deref(), Ok("grad"));
    assert_eq!(fmt("hR").as_deref(), Ok("hr"));
    assert_eq!(fmt("nauticalmile").as_deref(), Ok("nauticalMile"));
    assert!(fmt("MM").is_err());
    assert!(fmt("kdeg").is_err());
    assert!(fmt("krad").is_err());
    // Juxtaposed units multiply.
    assert_eq!(fmt("N m").as_deref(), Ok("N m"));
    assert_eq!(fmt("N*m").as_deref(), Ok("N m"));
    // Parsing stops at the first token the grammar cannot take.
    assert_eq!(fmt("km/h").as_deref(), Ok("km"));
}

#[test]
fn a_prefixed_unit_once_read_joins_the_lookup() {
    // Recorded: after `fT` (femtotesla) has been read, `FT` matches it and the foot
    // case-insensitively and resolves to nothing.
    assert_eq!(fmt("fT").as_deref(), Ok("fT"));
    assert!(fmt("FT").is_err());
    // Its long-prefixed name is now a spelling of its own.
    assert_eq!(fmt("femtotesla").as_deref(), Ok("fT"));
    // A prefix in front of a prefixed unit gives nothing.
    assert!(fmt("kfT").is_err());
}

#[test]
fn canonical_spacing_matches_format_units() {
    // Recorded: units joined by blanks, derived units before base units, repeats collapsed to
    // a power, a denominator of several units in parentheses.
    for (input, canonical) in [
        ("kg/(m*s)", "kg / (m s)"),
        ("kg/m/s", "kg / (m s)"),
        ("kg*m", "kg m"),
        ("kg/m^3", "kg / m^3"),
        ("m*N", "N m"),
        ("m*m*kg", "m^2 kg"),
    ] {
        assert_eq!(fmt(input).as_deref(), Ok(canonical), "{input}");
    }
}

#[test]
fn temperature_offset_in_compound_units() {
    // In this crate the offset applies only to a lone unprefixed unit, so C/s converts by
    // difference while a lone unprefixed C keeps its offset. Recorded results:
    // 1.0 C/s converts to 1.0 K/s; 1.0 C converts to 274.15 K.
    assert_eq!(convert(1.0, "C/s", "K/s", None).unwrap(), 1.0);
    assert_eq!(convert(1.0, "C", "K", None).unwrap(), 274.15);
}

#[test]
fn independent_dimensions() {
    // Recorded: percent, angle and exposure value are not plain numbers (`50 %`, `1 rad` and
    // `1 EV` are not valid where a length or a plain number is expected), and `EV` formats as
    // a unit of its own.
    let pct = parse_unit("%");
    assert!(pct.is_err());
    assert!(convert(1.0, "rad", "", None).is_err());
    assert!(convert(1.0, "EV", "", None).is_err());
    assert_eq!(fmt("EV").as_deref(), Ok("EV"));
    let ev = parse_unit("EV").unwrap().dimensions();
    assert_ne!(ev, Dimensions::default());
}

#[test]
fn prefixed_factor_rounding() {
    // Confirmed: in this crate a unit's base factor is the product of its conversion value
    // raised to its power times the prefix factor. Recorded results: 1 mm is bit-identical to
    // 0.1 internal units, and in^3 is 2.54 multiplied three times.
    assert_eq!(convert(1.0, "mm", "internalUnits", None).unwrap(), 0.1);
    assert_eq!(
        convert(1.0, "in^3", "internalUnits", None).unwrap(),
        2.54 * 2.54 * 2.54
    );
}
