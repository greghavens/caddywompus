//! Golden values of the parameter unit system's simple units and prefixes.

use cw_units::{
    ComplexUnit, Prefix, Quantity, SIMPLE_UNITS, SimpleUnit, Spelling, convert, lookup_spelling,
    parse_unit, resolve_name,
};

/// `(abbreviation, conversion, offset)` for all 93 simple units, exact doubles.
const GOLDEN: [(&str, f64, f64); 93] = [
    ("acre", 40468564.224, 0.0),
    ("A", 1.0, 0.0),
    ("atm", 1013.25, 0.0),
    ("Btu", 10550558.5262, 0.0),
    ("bar", 1000.0, 0.0),
    ("CCS", 1.0, 0.0),
    ("CFM", 471.9474432, 0.0),
    ("CIS", 16.387064, 0.0),
    ("CMH", 277.77777777777777, 0.0),
    ("calorie", 41840.0, 0.0),
    ("cd", 1.0, 0.0),
    ("C", 1.0, 273.15),
    ("circular_mil", 5.067074791e-06, 0.0),
    ("coulomb", 1.0, 0.0),
    ("cup", 236.5882365, 0.0),
    ("deg", 0.017453292519943295, 0.0),
    ("dol", 1.0, 0.0),
    ("dyne", 0.001, 0.0),
    ("erg", 0.001, 0.0),
    ("EV", 1.0, 0.0),
    ("farad", 0.0001, 0.0),
    ("F", 0.5555555555555556, 255.3722222222222),
    ("fps", 30.48, 0.0),
    ("ft", 30.48, 0.0),
    ("ftH2O", 29.8906692, 0.0),
    ("ftpm", 0.508, 0.0),
    ("GPM", 63.090196399999996, 0.0),
    ("gal", 3785.411784, 0.0),
    ("gamma", 1e-09, 0.0),
    ("gauss", 0.0001, 0.0),
    ("grad", 0.015707963267948967, 0.0),
    ("g", 0.001, 0.0),
    ("H", 10000.0, 0.0),
    ("Hz", 1.0, 0.0),
    ("hp", 7456998.71582, 0.0),
    ("hr", 3600.0, 0.0),
    ("inH2O", 2.4908891, 0.0),
    ("inHg", 33.86388, 0.0),
    ("inpm", 0.042333333333333334, 0.0),
    ("in", 2.54, 0.0),
    ("J", 10000.0, 0.0),
    ("ksi", 68947.57293178, 0.0),
    ("K", 1.0, 0.0),
    ("knots", 51.44444444444444, 0.0),
    ("LPH", 0.2777777777777778, 0.0),
    ("lbforce", 444.82216152605, 0.0),
    ("l", 1000.0, 0.0),
    ("lm", 1.0, 0.0),
    ("lx", 0.0001, 0.0),
    ("mmpm", 0.0016666666666666668, 0.0),
    ("mpm", 1.6666666666666667, 0.0),
    ("maxwell", 0.0001, 0.0),
    ("m", 100.0, 0.0),
    ("mps", 100.0, 0.0),
    ("mho", 0.0001, 0.0),
    ("micron", 0.0001, 0.0),
    ("mil", 0.00254, 0.0),
    ("mi", 160934.4, 0.0),
    ("mph", 44.704, 0.0),
    ("min", 60.0, 0.0),
    ("mole", 1.0, 0.0),
    ("nauticalMile", 185200.0, 0.0),
    ("N", 100.0, 0.0),
    ("oersted", 0.79577472, 0.0),
    ("ohm", 10000.0, 0.0),
    ("ounceforce", 27.801385095, 0.0),
    ("ouncemass", 0.028349523125, 0.0),
    ("fl_oz", 29.5735295625, 0.0),
    ("psf", 0.47880259, 0.0),
    ("psi", 68.94757293178, 0.0),
    ("Pa", 0.01, 0.0),
    ("%", 0.01, 0.0),
    ("pcs", 1.0, 0.0),
    ("pt", 473.176473, 0.0),
    ("poise", 0.001, 0.0),
    ("lbmass", 0.45359237, 0.0),
    ("qt", 946.352946, 0.0),
    ("rad", 1.0, 0.0),
    ("R", 0.5555555555555556, 0.0),
    ("rpm", 0.10471975511965977, 0.0),
    ("s", 1.0, 0.0),
    ("S", 0.0001, 0.0),
    ("slug", 14.5939029372, 0.0),
    ("sr", 1.0, 0.0),
    ("T", 1.0, 0.0),
    ("tonforce", 889644.3230521, 0.0),
    ("tonmass", 907.18474, 0.0),
    ("V", 10000.0, 0.0),
    ("W", 10000.0, 0.0),
    ("Wb", 10000.0, 0.0),
    ("yd", 91.44, 0.0),
    ("mH2O", 98.0665, 0.0),
    ("mmHg", 1.33322387415, 0.0),
];

#[test]
fn there_are_93_simple_units() {
    assert_eq!(SIMPLE_UNITS.len(), 93);
    assert_eq!(SimpleUnit::ALL.len(), 93);
}

#[test]
fn conversion_values_are_bit_exact() {
    for (i, (sym, conv, off)) in GOLDEN.iter().enumerate() {
        let def = &SIMPLE_UNITS[i];
        assert_eq!(def.abbreviation, *sym, "row {i}");
        assert_eq!(def.conversion.to_bits(), conv.to_bits(), "{sym}");
        assert_eq!(def.offset.to_bits(), off.to_bits(), "{sym}");
        // convert(1, unit, internalUnits) equals conversion + offset bit for bit (`%` is the
        // modulo operator in unit text, never a unit there).
        if *sym == "%" {
            assert!(convert(1.0, sym, "internalUnits", None).is_err());
            continue;
        }
        let v = convert(1.0, sym, "internalUnits", None).unwrap();
        assert_eq!(v.to_bits(), (conv + off).to_bits(), "{sym}");
    }
}

#[test]
fn only_celsius_and_fahrenheit_have_offsets() {
    let with_offset: Vec<_> = SimpleUnit::ALL
        .iter()
        .filter(|u| u.offset() != 0.0)
        .collect();
    assert_eq!(with_offset, [&SimpleUnit::Celsius, &SimpleUnit::Fahrenheit]);
    // 459.67 * 5/9
    assert_eq!(SimpleUnit::Fahrenheit.offset(), 255.3722222222222);
}

#[test]
fn internal_units_of_derived_quantities() {
    assert_eq!(convert(1.0, "N", "internalUnits", None).unwrap(), 100.0);
    assert_eq!(convert(1.0, "Pa", "internalUnits", None).unwrap(), 0.01);
    assert_eq!(convert(1.0, "J", "internalUnits", None).unwrap(), 10000.0);
    assert_eq!(convert(1.0, "W", "internalUnits", None).unwrap(), 10000.0);
    assert_eq!(convert(1.0, "l", "internalUnits", None).unwrap(), 1000.0);
    assert_eq!(convert(1.0, "m/s", "internalUnits", None).unwrap(), 100.0);
    assert_eq!(convert(1.0, "kg", "internalUnits", None).unwrap(), 1.0);
    assert_eq!(convert(1.0, "K", "internalUnits", None).unwrap(), 1.0);
    assert_eq!(convert(1.0, "rad", "internalUnits", None).unwrap(), 1.0);
}

#[test]
fn derived_units_are_consistent_with_base_units() {
    // Same dimension as the product form, and factors agree to rounding.
    let pairs = [
        ("N", "kg*m/s^2"),
        ("Pa", "N/m^2"),
        ("J", "N*m"),
        ("W", "J/s"),
        ("mps", "m/s"),
        ("CMH", "m^3/hr"),
        ("CCS", "cm^3/s"),
        ("psi", "lbforce/in^2"),
        ("lx", "lm/m^2"),
        ("poise", "dyne*s/cm^2"),
    ];
    for (a, b) in pairs {
        let ua = parse_unit(a).unwrap();
        let ub = parse_unit(b).unwrap();
        assert!(ua.is_dimensionally_equivalent(&ub), "{a} vs {b}");
        let r = ua.conversion_factor() / ub.conversion_factor();
        assert!((r - 1.0).abs() < 1e-9, "{a} vs {b}: {r}");
    }
    // A unit string cannot start with `1/`: the hertz is compared with the inverted second.
    let mut per_second = parse_unit("s").unwrap();
    per_second.invert();
    let hz = parse_unit("Hz").unwrap();
    assert!(hz.is_dimensionally_equivalent(&per_second));
    assert_eq!(hz.conversion_factor(), per_second.conversion_factor());
}

#[test]
fn prefix_values() {
    let expected = [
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
        ("micro", "micro", 1e-6),
        ("nano", "n", 1e-9),
        ("pico", "p", 1e-12),
        ("femto", "f", 1e-15),
        ("atto", "a", 1e-18),
    ];
    for (p, (l, s, v)) in Prefix::ALL.iter().zip(expected) {
        assert_eq!(p.long(), l);
        assert_eq!(p.short(), s);
        assert_eq!(p.value(), v);
    }
}

#[test]
fn prefixed_units_resolve() {
    let mm = resolve_name("mm").unwrap();
    assert_eq!(
        (mm.unit, mm.prefix),
        (SimpleUnit::Meter, Some(Prefix::Milli))
    );
    assert_eq!(mm.base_factor(), 0.1);
    let km = resolve_name("km").unwrap();
    assert_eq!(km.base_factor(), 100000.0);
    assert_eq!(resolve_name("kN").unwrap().prefix, Some(Prefix::Kilo));
    assert_eq!(resolve_name("MPa").unwrap().unit, SimpleUnit::Pascal);
    assert_eq!(resolve_name("dam").unwrap().prefix, Some(Prefix::Deca));
    assert_eq!(resolve_name("kg").unwrap().base_factor(), 1.0);
    let mil = resolve_name("millimeter").unwrap();
    assert_eq!(
        (mil.unit, mil.prefix, mil.spelling),
        (SimpleUnit::Meter, Some(Prefix::Milli), Spelling::Name)
    );
    assert_eq!(
        resolve_name("micrometer").unwrap().prefix,
        Some(Prefix::Micro)
    );
    assert_eq!(resolve_name("Em").unwrap().prefix, Some(Prefix::Exa));
}

#[test]
fn lexer_unit_spellings_never_split() {
    // `in` and `ft` are units, never prefix + unit; `min` is the minute, `mi` the mile.
    assert_eq!(resolve_name("in").unwrap().unit, SimpleUnit::Inch);
    assert_eq!(resolve_name("ft").unwrap().unit, SimpleUnit::Foot);
    assert_eq!(resolve_name("min").unwrap().unit, SimpleUnit::Minute);
    assert_eq!(resolve_name("mi").unwrap().unit, SimpleUnit::Mile);
    assert_eq!(resolve_name("Pa").unwrap().prefix, None);
    assert_eq!(resolve_name("cd").unwrap().unit, SimpleUnit::Candela);
    assert_eq!(resolve_name("°").unwrap().unit, SimpleUnit::Degree);
    assert_eq!(resolve_name("\"").unwrap().unit, SimpleUnit::Inch);
    assert_eq!(resolve_name("$").unwrap().unit, SimpleUnit::Dollar);
}

#[test]
fn micro_has_no_short_form() {
    assert!(resolve_name("um").is_none());
    assert!(resolve_name("µm").is_none());
    assert!(resolve_name("micron").is_some());
    // In the Rust implementation the short slot of micro holds `micro` again, so the
    // canonical text `microm` parses.
    let f = resolve_name("microm").unwrap();
    assert_eq!((f.unit, f.prefix), (SimpleUnit::Meter, Some(Prefix::Micro)));
    assert!(resolve_name("micros").is_some());
}

#[test]
fn every_spelling_finds_its_unit() {
    let mut seen = std::collections::HashSet::new();
    for u in SimpleUnit::ALL {
        let d = u.def();
        assert_eq!(
            lookup_spelling(d.name),
            Some((u, Spelling::Name)),
            "{}",
            d.name
        );
        // Units whose abbreviation equals their name are found by the name first.
        let abbr = lookup_spelling(d.abbreviation).unwrap();
        assert_eq!(abbr.0, u, "{}", d.abbreviation);
        if let Some(s) = d.symbol {
            assert_eq!(lookup_spelling(s).map(|x| x.0), Some(u), "{s}");
            // No unit with a display symbol takes prefixes.
            assert!(!d.supports_magnitude, "{s}");
        }
        if let Some(a) = d.alternative {
            assert_eq!(lookup_spelling(a).map(|x| x.0), Some(u), "{a}");
        }
        for s in [Some(d.name), Some(d.abbreviation), d.symbol, d.alternative]
            .into_iter()
            .flatten()
        {
            seen.insert((s, u));
        }
    }
    // No spelling names two units.
    let mut by_spelling = std::collections::HashMap::new();
    for (s, u) in seen {
        assert!(by_spelling.insert(s, u).is_none_or(|v| v == u), "{s}");
    }
}

#[test]
fn quantities_match_internal_units() {
    assert_eq!(SimpleUnit::Rpm.quantity(), Quantity::AngularVelocity);
    assert_eq!(SimpleUnit::Oersted.quantity(), Quantity::MagnetizingField);
    assert!(
        ComplexUnit::simple(SimpleUnit::Degree)
            .dimensions()
            .is_angle()
    );
    assert!(
        ComplexUnit::simple(SimpleUnit::Mil)
            .dimensions()
            .is_length()
    );
}
