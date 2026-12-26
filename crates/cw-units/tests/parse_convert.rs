//! Unit-string parsing and conversion of the parameter unit system.

use cw_units::{
    ComplexUnit, Conversion, DistanceUnits, ForceUnits, MassUnits, Prefix, SimpleUnit, UnitContext,
    UnitError, UnitSpec, UnitSystem, convert, convert_difference, convert_units, format_units,
    parse_unit, resolve_units,
};

fn fmt_units(s: &str) -> String {
    let mut out = String::new();
    format_units(s, &mut out).unwrap();
    out
}

#[test]
fn api_conversion_vectors() {
    assert_eq!(convert(18.0, "in", "ft", None).unwrap(), 1.5);
    assert_eq!(convert(2.0, "in", "internalUnits", None).unwrap(), 5.08);
    assert_eq!(convert(1.0, "cm", "internalUnits", None).unwrap(), 1.0);
    assert_eq!(convert(5.08, "internalUnits", "in", None).unwrap(), 2.0);
    assert_eq!(
        convert(7.0, "internalUnits", "internalUnits", None).unwrap(),
        7.0
    );
    assert_eq!(
        convert(1.0, "mm", "deg", None),
        Err(UnitError::UnitMismatch)
    );
}

#[test]
fn force_unit_round_trip() {
    let n = convert(1.0, "lbforce", "N", None).unwrap();
    assert!((n - 4.44822).abs() < 1e-5, "{n}");
    let lb = convert(1.0, "N", "lbforce", None).unwrap();
    assert!((lb - 0.22481).abs() < 1e-5, "{lb}");
}

#[test]
fn temperature_offsets_apply_to_lone_units() {
    assert_eq!(convert(100.0, "C", "internalUnits", None).unwrap(), 373.15);
    let f = convert(100.0, "C", "F", None).unwrap();
    assert!((f - 212.0).abs() < 1e-12, "{f}");
    let c = convert(32.0, "F", "C", None).unwrap();
    assert!(c.abs() < 1e-12, "{c}");
    // In a compound unit the offset does not apply.
    let rate = convert(1.0, "C/s", "K/s", None).unwrap();
    assert_eq!(rate, 1.0);
    // Differences ignore offsets.
    let d = convert_difference(10.0, &parse_unit("C").unwrap(), &parse_unit("F").unwrap()).unwrap();
    assert!((d - 18.0).abs() < 1e-12, "{d}");
}

#[test]
fn conversion_formula_order() {
    // out = ((v * fA + oA) - oB) / fB, exactly.
    let v = 12.345;
    let got = convert(v, "C", "F", None).unwrap();
    let want = ((v * 1.0 + 273.15) - 255.3722222222222) / 0.5555555555555556;
    assert_eq!(got.to_bits(), want.to_bits());
    let got = convert(v, "in", "mm", None).unwrap();
    let want = ((v * 2.54 + 0.0) - 0.0) / (100.0 * 1e-3);
    assert_eq!(got.to_bits(), want.to_bits());
}

#[test]
fn compound_unit_strings() {
    for s in [
        "cm",
        "in",
        "inch",
        "cm^3",
        "cm*cm*cm",
        "mph",
        "mps",
        "m/s",
        "N*s/m^2",
        "lbforce*s/ft^2",
        "ft/s^2",
        "Btu/s",
        "MPa",
        "CMH",
        "CFM",
        "deg",
        "kg",
        "g",
        "lbmass",
        "ouncemass",
        "K",
        "F",
        "psi",
    ] {
        assert!(parse_unit(s).is_ok(), "{s}");
    }
    let a = parse_unit("cm^3").unwrap();
    let b = parse_unit("cm*cm*cm").unwrap();
    assert!(a.is_equivalent(&b));
    assert!(a.is_identical(&b));
    assert_eq!(a.conversion_factor(), 1.0);
    let v = convert(1.0, "m/s", "mph", None).unwrap();
    assert!((v - 2.2369362920544).abs() < 1e-12, "{v}");
    let accel = convert(1.0, "ft/s^2", "m/s^2", None).unwrap();
    assert!((accel - 0.3048).abs() < 1e-15, "{accel}");
}

#[test]
fn whitespace_parentheses_and_exponents() {
    let a = parse_unit("  N * s / m ^ 2 ").unwrap();
    let b = parse_unit("N*s/m^2").unwrap();
    assert!(a.is_identical(&b));
    let c = parse_unit("kg/(m*s)").unwrap();
    assert!(c.is_dimensionally_equivalent(&parse_unit("poise").unwrap()));
    // A power must be a whole number above zero; otherwise reading stops before the `^`.
    for s in ["s^-1", "m^(2)", "m^0", "m^", "m^0.5", "m^-128"] {
        assert_eq!(parse_unit(s).unwrap().to_string(), s[..1], "{s}");
    }
    // A unit string starts with a unit.
    assert!(parse_unit("1/s").is_err());
}

#[test]
fn malformed_unit_strings() {
    // Only text that does not start with a unit fails; anything after the part the grammar
    // reads is ignored.
    for s in ["foo", "(m", ")", "   ", "1/(m^-128)"] {
        assert_eq!(
            parse_unit(s),
            Err(UnitError::BadUnitString { position: 0 }),
            "{s}"
        );
    }
    for s in ["m/foo", "m*", "m%"] {
        assert_eq!(parse_unit(s).unwrap().to_string(), "m", "{s}");
    }
    // Case matters, except in the fallback for units without prefixes.
    assert!(parse_unit("MM").is_err());
    assert_eq!(parse_unit("Inch").unwrap().to_string(), "in");
    assert_eq!(
        parse_unit("Mm").unwrap().factors()[0].prefix,
        Some(Prefix::Mega)
    );
    // Plurals are not unit names.
    assert!(parse_unit("inches").is_err());
    // Units without magnitude support take no prefix.
    assert!(parse_unit("kin").is_err());
    assert!(parse_unit("mdeg").is_err());
    assert!(parse_unit("kC").is_err());
}

#[test]
fn empty_unit_string_is_unitless() {
    assert!(parse_unit("").unwrap().is_unitless());
    assert!(parse_unit("   ").is_err());
    for (a, b) in [("", ""), ("", "m"), ("m", "")] {
        assert_eq!(convert(3., a, b, None), Err(UnitError::InvalidArgument));
    }
}

#[test]
fn factor_lists_have_no_limit() {
    // Recorded: twenty distinct factors all stay, derived units printed first.
    let twenty = "m*ft*in*yd*mi*s*hr*min*g*lbmass*K*N*Pa*J*W*V*Hz*ohm*farad*T";
    let u = parse_unit(twenty).unwrap();
    assert_eq!(u.factors().len(), 20);
    assert_eq!(
        u.to_string(),
        "N Pa J W V Hz ohm farad T m ft in yd mi s hr min g lbmass K"
    );
}

#[test]
fn powers_are_32_bit_and_print_narrowed_to_16() {
    // Recorded: large powers are accepted; the text prints the power as a 16-bit number.
    assert_eq!(parse_unit("m^128").unwrap().to_string(), "m^128");
    assert_eq!(parse_unit("m^1000").unwrap().to_string(), "m^1000");
    assert_eq!(parse_unit("m^127*m").unwrap().to_string(), "m^128");
    assert_eq!(parse_unit("(m^2)^64").unwrap().to_string(), "m^128");
    assert_eq!(parse_unit("m^200*m^200").unwrap().to_string(), "m^400");
    assert_eq!(parse_unit("m^32767").unwrap().to_string(), "m^32767");
    assert_eq!(parse_unit("m^32768").unwrap().to_string(), "m^-32768");
    assert_eq!(parse_unit("m^65536").unwrap().to_string(), "m^0");
    // The unit keeps its whole power: 1 m^65536 is far past the largest double.
    assert_eq!(
        parse_unit("m^65536").unwrap().to_internal(1.0),
        f64::INFINITY
    );
    // A negative power is a read error, so the unit stops before it.
    assert_eq!(parse_unit("s^-200").unwrap().to_string(), "s");
    // Past the 32-bit range the power cannot be held.
    assert_eq!(parse_unit("(m^2)^2147483647"), Err(UnitError::TooComplex));
    assert_eq!(parse_unit("m^99999999999"), Err(UnitError::TooComplex));
}

#[test]
fn failed_operations_leave_the_unit_unchanged() {
    let mut u = parse_unit("m^2147483647").unwrap();
    let before = u.clone();
    assert_eq!(
        u.multiply_by(&parse_unit("m").unwrap()),
        Err(UnitError::TooComplex)
    );
    assert_eq!(u, before);
    assert_eq!(u.powi(2), Err(UnitError::TooComplex));
    assert_eq!(u, before);
}

#[test]
fn large_exponents_never_alias_dimensions() {
    // Length powers 128 and 127 differ although each factor fits.
    assert_eq!(
        convert(1.0, "cm^127*mm", "cm^127", None),
        Err(UnitError::UnitMismatch)
    );
    assert!(convert(1.0, "cm^127*mm", "cm^127*m", None).is_ok());
}

#[test]
fn default_distance_needs_context() {
    assert_eq!(
        resolve_units("DefaultDistance", None),
        Err(UnitError::NoContext)
    );
    let ctx = UnitContext::for_system(UnitSystem::MillimeterGram);
    assert_eq!(
        convert(1.0, "DefaultDistance", "internalUnits", Some(&ctx))
            .unwrap_err()
            .api_code(),
        6
    );
    assert_eq!(resolve_units("internalUnits", None), Ok(UnitSpec::Internal));
}

#[test]
fn canonical_unit_text() {
    assert_eq!(fmt_units("meter"), "m");
    assert_eq!(fmt_units("cm*cm*cm/s"), "cm^3 / s");
    assert_eq!(fmt_units("m*m*m/s"), "m^3 / s");
    assert_eq!(fmt_units("inch"), "in");
    assert_eq!(fmt_units("millimeter"), "mm");
    assert_eq!(fmt_units("N*s/m^2"), "N s / m^2");
    assert_eq!(fmt_units("kg/(m*s)"), "kg / (m s)");
    assert_eq!(fmt_units("micrometer"), "microm");
    // Canonical text parses back to the same unit.
    for s in [
        "micrometer",
        "kilonewton*meter/second^2",
        "millimeter^3",
        "MPa",
        "Hz/microsecond",
    ] {
        let canonical = fmt_units(s);
        assert!(
            parse_unit(&canonical)
                .unwrap()
                .is_equivalent(&parse_unit(s).unwrap()),
            "{s} -> {canonical}"
        );
    }
    let mut out = String::new();
    assert_eq!(format_units("", &mut out), Err(UnitError::InvalidArgument));
    assert!(format_units("bogus", &mut out).is_err());
}

#[test]
fn canonical_spacing_recorded_format_units_outputs() {
    // Recorded formatUnits outputs (run 20261221T143714Z): canonical text separates numerator
    // and denominator with " / ", prints a power as ^n with the exponent omitted when 1, and
    // unknown unit strings raise 6.
    assert_eq!(fmt_units("cm*cm*cm/s"), "cm^3 / s");
    assert_eq!(fmt_units("m^3/s"), "m^3 / s");
    assert_eq!(fmt_units("mm / s"), "mm / s");
    assert_eq!(fmt_units("in*in"), "in^2");
    assert_eq!(fmt_units("m/s^2"), "m / s^2");
    let mut out = String::new();
    assert_eq!(format_units("meters", &mut out).unwrap_err().api_code(), 6);
    assert_eq!(format_units("badxx", &mut out).unwrap_err().api_code(), 6);
}

#[test]
fn numerator_and_denominator_are_kept_apart() {
    let u = parse_unit("m*s/s").unwrap();
    assert_eq!(u.factors().len(), 3);
    assert_eq!(u.to_string(), "m s / s");
    assert!(u.is_dimensionally_equivalent(&parse_unit("m").unwrap()));
    assert!(u.is_equivalent(&parse_unit("m").unwrap()));
    assert!(!u.is_identical(&parse_unit("m").unwrap()));
}

#[test]
fn unit_systems() {
    let cases = [
        (UnitSystem::Custom, 0, "Custom", None),
        (UnitSystem::MillimeterGram, 1, "MmMKS", Some((0.1, 0.001))),
        (UnitSystem::CentimeterGram, 2, "CmMKS", Some((1.0, 0.001))),
        (UnitSystem::MeterKilogram, 3, "MMKS", Some((100.0, 1.0))),
        (
            UnitSystem::InchOunce,
            4,
            "InchImperial",
            Some((2.54, 0.028349523125)),
        ),
        (
            UnitSystem::FootPound,
            5,
            "Imperial",
            Some((30.48, 0.45359237)),
        ),
    ];
    for (sys, api, id, factors) in cases {
        assert_eq!(sys.api_value(), api);
        assert_eq!(UnitSystem::from_api(api), Some(sys));
        assert_eq!(sys.id(), id);
        assert_eq!(UnitSystem::from_id(id), Some(sys));
        let got = sys
            .length_unit()
            .zip(sys.mass_unit())
            .map(|(l, m)| (l.conversion_factor(), m.conversion_factor()));
        assert_eq!(got, factors);
    }
    assert_eq!(UnitSystem::from_api(6), None);
    let ctx = UnitContext::for_system(UnitSystem::FootPound);
    assert_eq!(ctx.temperature, ComplexUnit::simple(SimpleUnit::Fahrenheit));
    let ctx = UnitContext::for_system(UnitSystem::MeterKilogram);
    assert_eq!(ctx.temperature, ComplexUnit::simple(SimpleUnit::Celsius));
    assert_eq!(
        ctx.default_for(&parse_unit("ft").unwrap().dimensions()),
        Some(ctx.length)
    );
}

#[test]
fn api_unit_enums() {
    let lengths = [
        0.1, 1.0, 100.0, 2.54, 30.48, 91.44, 0.0001, 10000.0, 160934.4, 0.00254, 185200.0,
    ];
    for (i, f) in lengths.iter().enumerate() {
        let u = DistanceUnits::from_api(i as i32).unwrap().unit();
        assert_eq!(u.conversion_factor(), *f, "distance {i}");
    }
    assert_eq!(DistanceUnits::from_api(11), None);
    let masses = [
        0.001,
        1.0,
        0.45359237,
        0.028349523125,
        907.18474,
        14.5939029372,
    ];
    for (i, f) in masses.iter().enumerate() {
        assert_eq!(
            MassUnits::from_api(i as i32)
                .unwrap()
                .unit()
                .conversion_factor(),
            *f,
            "mass {i}"
        );
    }
    let forces = [
        None,
        None,
        Some("N"),
        Some("dyne"),
        Some("lbforce"),
        Some("ounceforce"),
        Some("tonforce"),
    ];
    for (i, s) in forces.iter().enumerate() {
        assert_eq!(
            ForceUnits::from_api(i as i32).unwrap().unit_string(),
            *s,
            "force {i}"
        );
    }
    assert_eq!(ForceUnits::from_api(7), None);
}

#[test]
fn force_unit_string_resolves_the_default() {
    use cw_units::force_unit_string;
    assert_eq!(force_unit_string(0, Some(ForceUnits::Newton)), Ok("N"));
    assert_eq!(force_unit_string(0, Some(ForceUnits::Pound)), Ok("lbforce"));
    assert_eq!(force_unit_string(5, None), Ok("ounceforce"));
    for bad in [
        force_unit_string(0, None),
        force_unit_string(1, Some(ForceUnits::Newton)),
        force_unit_string(7, None),
        force_unit_string(-1, None),
    ] {
        assert_eq!(bad.unwrap_err().api_code(), 2);
    }
}

#[test]
fn api_error_codes() {
    assert_eq!(
        convert(1.0, "mm", "deg", None).unwrap_err().api_code(),
        cw_units::EXPRESSION_ERROR_CODE
    );
    assert_eq!(convert(1.0, "bogus", "mm", None).unwrap_err().api_code(), 6);
    let mut out = String::new();
    assert_eq!(format_units("bogus", &mut out).unwrap_err().api_code(), 6);
}

#[test]
fn prepared_conversion_matches_convert() {
    let from = parse_unit("in").unwrap();
    let to = parse_unit("mm").unwrap();
    let c = Conversion::new(&from, &to).unwrap();
    let mut v = [1.0, 2.0, -3.5];
    c.apply_slice(&mut v);
    for (x, orig) in v.iter().zip([1.0, 2.0, -3.5]) {
        assert_eq!(*x, convert_units(orig, &from, &to).unwrap());
    }
    assert_eq!(
        Conversion::new(&from, &parse_unit("kg").unwrap()),
        Err(UnitError::UnitMismatch)
    );
}

#[test]
fn simple_unit_helpers() {
    assert_eq!(SimpleUnit::Celsius.to_internal(0.0), 273.15);
    assert_eq!(SimpleUnit::Celsius.from_internal(273.15), 0.0);
    assert_eq!(SimpleUnit::Celsius.to_internal_no_offset(5.0), 5.0);
    assert_eq!(SimpleUnit::Inch.from_internal_no_offset(5.08), 2.0);
    assert_eq!(SimpleUnit::Newton.name(), "newton");
    assert_eq!(SimpleUnit::Newton.abbreviation(), "N");
}

#[test]
fn complex_unit_operations() {
    let mut u = parse_unit("m").unwrap();
    u.multiply_by(&parse_unit("m").unwrap()).unwrap();
    assert_eq!(u.to_string(), "m^2");
    u.divide_by(&parse_unit("s").unwrap()).unwrap();
    assert_eq!(u.to_string(), "m^2 / s");
    u.invert();
    assert_eq!(u.to_string(), "s / m^2");
    u.powi(-1).unwrap();
    assert_eq!(u.to_string(), "m^2 / s");
    assert_eq!(u.numerator().count(), 1);
    assert_eq!(u.denominator().count(), 1);
    assert!(!u.is_simple_unit());
    assert!(parse_unit("mm").unwrap().is_simple_unit());
    let mut big = parse_unit("m").unwrap();
    big.powi(1000).unwrap();
    assert_eq!(big.to_string(), "m^1000");
}

#[test]
fn unit_text_forms() {
    use cw_units::{DisplaySettings, format_units_with};
    let with = |s: &str, settings: &DisplaySettings| {
        let mut out = String::new();
        format_units_with(s, settings, None, &mut out).unwrap();
        out
    };
    let named = DisplaySettings {
        display_abbreviated: false,
        ..DisplaySettings::default()
    };
    let symbols = DisplaySettings {
        display_symbol: true,
        ..DisplaySettings::default()
    };
    let uncompressed = DisplaySettings {
        compress_units: false,
        ..DisplaySettings::default()
    };
    for (s, name, symbol) in [
        ("in", "inch", "\""),
        ("in^2", "inch^2", "\"^2"),
        ("deg/s", "degree / second", "° / s"),
        ("mm", "millimeter", "mm"),
        ("kg/(m*s)", "kilogram / (meter second)", "kg / (m s)"),
    ] {
        assert_eq!(with(s, &named), name, "{s}");
        assert_eq!(with(s, &symbols), symbol, "{s}");
    }
    assert_eq!(with("m*m/s", &uncompressed), "m m / s");
    assert_eq!(with("m^2", &uncompressed), "m m");
    assert_eq!(with("m/s/s", &uncompressed), "m / (s s)");
}

#[test]
fn display_context_and_conversion_aliases() {
    let ctx = UnitContext::for_system(UnitSystem::MillimeterGram);
    let settings = cw_units::DisplaySettings {
        compress_units: false,
        ..Default::default()
    };
    let mut s = String::new();
    cw_units::format_units_with("DEFAULTLENGTH", &settings, Some(&ctx), &mut s).unwrap();
    assert_eq!(s, "mm");
    s.clear();
    cw_units::format_units_with("m^2147483647", &settings, None, &mut s).unwrap();
    assert_eq!(s, "m^-1");
    assert_eq!(
        convert(1.0, "defaultlength", "INTERNALUNITS", Some(&ctx)).unwrap(),
        0.1
    );
    assert_eq!(
        convert(3.0, "Text", "internalUnits", Some(&ctx)).unwrap(),
        3.
    );
    assert_eq!(format_units("TEXT", &mut s), Err(UnitError::Internal));
    assert_eq!(
        format_units("DefaultLength", &mut s),
        Err(UnitError::NoContext)
    );
}

#[test]
fn ordered_product_powers() {
    for (source, squared) in [
        ("m*s", "m s m s"),
        ("m*s*m", "m s m^2 s m"),
        ("kg/(m*s)", "kg^2 / (m s m s)"),
    ] {
        let mut u = parse_unit(source).unwrap();
        u.powi(2).unwrap();
        assert_eq!(u.to_string(), squared);
        assert_eq!(parse_unit(&format!("({source})^2")).unwrap(), u);
        u.invert();
        let mut inverse = parse_unit(source).unwrap();
        inverse.powi(-2).unwrap();
        assert_eq!(inverse, u);
    }
    let mut product = parse_unit("m*s").unwrap();
    let before = product.clone();
    assert_eq!(product.powi(i32::MIN), Err(UnitError::TooComplex));
    assert_eq!(product, before);
    assert_eq!(parse_unit("(m*s)^2147483647"), Err(UnitError::TooComplex));
    assert_eq!(
        parse_unit("(m/s)^2147483647").unwrap().factors()[0].power,
        i32::MAX
    );
}
