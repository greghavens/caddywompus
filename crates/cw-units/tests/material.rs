//! Material-property unit engine: tables, ids, conversion, rounding, formatting and parsing.

use cw_units::material::{
    self, Converter, ErrorCode, NumberFormat, SymText, UNITLESS, UnitsConverter, UnitsFormatter,
    converter::INVALID_ID, find_unit_group, is_group, is_unit, is_unit_symbol, math,
};

const METER: u32 = 0x2001;
const CENTIMETER: u32 = 0x200d;
const INCH: u32 = 0x2016;
const FOOT: u32 = 0x2017;
const KELVIN: u32 = 0x2a001;
const CELSIUS: u32 = 0x2a002;
const FAHRENHEIT: u32 = 0x2a003;
const RANKINE: u32 = 0x2a004;
const RADIAN: u32 = 0x8001;
const DEGREE: u32 = 0x8002;

#[test]
fn table_sizes() {
    assert_eq!(material::GROUP_COUNT, 79);
    assert_eq!(material::UNIT_COUNT, 835);
    assert_eq!(material::groups().count(), 79);
    assert_eq!(material::units().count(), 835);
    let no_symbol = material::units()
        .filter(|u| u.symbols().next().is_none())
        .count();
    assert_eq!(no_symbol, 130);
    let total: u32 = material::groups().map(|g| g.unit_count()).sum();
    assert_eq!(total, 835);
}

#[test]
fn group_ids_and_names() {
    let first = material::groups().next().unwrap();
    assert_eq!((first.id(), first.global_name()), (0x1000, "Dimensionless"));
    let last = material::groups().last().unwrap();
    assert_eq!(
        (last.id(), last.global_name()),
        (0x4f000, "CarbonDioxidePerItem")
    );
    for (i, g) in material::groups().enumerate() {
        assert_eq!(g.id(), ((i as u32) + 1) << 12);
        for (j, u) in g.units().enumerate() {
            assert_eq!(u.id(), g.id() | ((j as u32) + 1));
            assert_eq!(u.group(), g.id());
        }
    }
    assert_eq!(
        material::group_by_global_name("Length")
            .unwrap()
            .unit_count(),
        66
    );
    assert_eq!(material::unit_by_global_name("Inch").unwrap().id(), INCH);
}

#[test]
fn golden_factors() {
    let cases: [(u32, &str, f64, Option<f64>); 12] = [
        (0x1001, "Unitless", 1.0, None),
        (METER, "Meter", 1.0, None),
        (INCH, "Inch", 0.025400000000000002, None),
        (FOOT, "Foot", 0.3048, None),
        (0x2024, "Mile_Nautical_Int", 1852.0, None),
        (0x1b001, "Gauss", 9.999999999999999e-05, None),
        (0x1c002, "Maxwell", 1e-08, None),
        (CELSIUS, "DegreeCelsius", 1.0, Some(273.15)),
        (
            FAHRENHEIT,
            "DegreeFahrenheit",
            0.5555555555555556,
            Some(255.3722222222222),
        ),
        (RANKINE, "Rankine", 0.5555555555555556, None),
        (
            0x1d003,
            "Horsepower_European_Electrical",
            333616.6211445375,
            None,
        ),
        (0x4d002, "kgCO2ePerMegaWattHour", 3600.0, None),
    ];
    for (id, name, factor, offset) in cases {
        let u = material::unit(id).unwrap();
        assert_eq!(u.global_name(), name);
        assert_eq!(u.factor().to_bits(), factor.to_bits(), "{name}");
        assert_eq!(u.offset(), offset, "{name}");
    }
    // Only Celsius and Fahrenheit carry an offset (linear converters).
    let linear: Vec<_> = material::units()
        .filter(|u| u.offset().is_some())
        .map(|u| u.id())
        .collect();
    assert_eq!(linear, [CELSIUS, FAHRENHEIT]);
}

#[test]
fn symbols() {
    let inch = material::unit(INCH).unwrap();
    assert_eq!(inch.symbol_count(), 10);
    assert_eq!(inch.symbol(2), Some(SymText::Text("in")));
    assert_eq!(inch.symbol(4), Some(SymText::Text("″")));
    assert_eq!(inch.symbol(5), Some(SymText::Pattern("x′x″")));
    assert_eq!(inch.symbol(1), None);
    let ids: Vec<_> = material::unit_symbols(INCH).collect();
    assert_eq!(ids.len(), 10);
    assert_eq!(ids[0], (1 << 20) | INCH);
    assert_eq!(ids[9], (10 << 20) | INCH);
    // CO2 units start at kind 1.
    let co2 = material::unit(0x4a001).unwrap();
    assert_eq!(co2.symbol(1), Some(SymText::Text("kgCO₂e/m")));
    // Keys without en-US text.
    assert_eq!(
        material::unit(DEGREE).unwrap().symbol(2),
        Some(SymText::Untranslated("degree_sym"))
    );
    assert_eq!(
        material::unit(0x21015).unwrap().symbol(2),
        Some(SymText::Untranslated("torr_sym"))
    );
    assert_eq!(
        material::unit(0x2036).unwrap().symbol(3),
        Some(SymText::Untranslated("mil_sweden_norway"))
    );
    // The survey-foot symbol row carries the crate-owned identifier of its display text.
    assert_eq!(
        material::unit(0x201c).unwrap().symbol(2),
        Some(SymText::Key("ft_us_survey"))
    );
    assert_eq!(
        material::symbol_text((2 << 20) | METER),
        Some(SymText::Text("m"))
    );
    // No symbol at all.
    assert_eq!(material::unit(0x202b).unwrap().symbol_count(), 0);
    assert_eq!(material::unit_symbols(0x202b).count(), 0);
}

#[test]
fn id_predicates_are_exact_bit_tests() {
    assert!(is_group(0x1000));
    assert!(is_group(0x4f000));
    assert!(is_group(0xff000)); // no range check
    assert!(!is_group(0x1001));
    assert!(!is_group(0x0));
    assert!(!is_group(0x101000));

    assert!(is_unit(0x2001));
    assert!(is_unit(0x00001)); // group bits are not checked
    assert!(is_unit(0x50fff));
    assert!(!is_unit(0x2000));
    assert!(!is_unit(0x102001));

    assert!(!is_unit_symbol(0x2001));
    assert!(is_unit_symbol((2 << 20) | METER));
    assert!(!is_unit_symbol((1 << 20) | METER)); // kind 1 is not in the catalog for the metre
    assert!(is_unit_symbol((1 << 20) | 0x4a001));
    assert!(is_unit_symbol((10 << 20) | INCH));
    assert!(!is_unit_symbol((11 << 20) | INCH));
    assert!(!is_unit_symbol((2 << 20) | 0x202b));
}

#[test]
fn find_unit_group_shared_and_unique_tags() {
    let shared: [[i8; 7]; 14] = [
        [0, 0, 0, 0, 0, 0, 0],
        [0, 0, 0, 0, 0, 0, 1],
        [0, 0, -1, 0, 0, 0, 0],
        [1, 0, -1, 0, 0, 0, 0],
        [-1, 1, 0, 0, 0, 0, 0],
        [1, 1, -2, 0, 0, 0, 0],
        [1, -1, 2, 0, 0, 0, 0],
        [-2, 0, 0, 0, 0, 0, 1],
        [-2, 1, 0, 0, 0, 0, 0],
        [2, 1, -2, 0, 0, 0, 0],
        [-2, 1, -2, 0, 0, 0, 0],
        [2, 1, -3, -1, 0, 0, 0],
        [3, 0, 0, 0, 0, 0, 0],
        [-3, 1, 0, 0, 0, 0, 0],
    ];
    for t in &shared {
        assert_eq!(find_unit_group(t), 0, "{t:?}");
    }
    let mut unique = 0;
    for g in material::groups() {
        let t = g.registered_tag();
        if shared.contains(&t) {
            assert_eq!(find_unit_group(&t), 0);
        } else {
            unique += 1;
            assert_eq!(find_unit_group(&t), g.id(), "{}", g.global_name());
        }
    }
    assert_eq!(unique, 42);
    assert_eq!(find_unit_group(&[1, 0, 0, 0, 0, 0, 0]), 0x2000);
    // Absent tags (including the defective converter tags) give 0.
    assert_eq!(find_unit_group(&[2, 1, -4, -1, 0, 0, 0]), 0);
    assert_eq!(find_unit_group(&[9, 9, 9, 9, 9, 9, 9]), 0);
}

#[test]
fn defective_converter_tags_are_preserved() {
    for id in [0x1a001u32, 0x1a004] {
        assert_eq!(material::unit(id).unwrap().tag(), [2, 1, -4, -2, 0, 0, 0]);
    }
    assert_eq!(
        material::unit(0x1b003).unwrap().tag(),
        [0, 1, -4, -1, 0, 0, 0]
    );
    assert_eq!(
        material::unit(0x1c001).unwrap().tag(),
        [2, 1, -4, -1, 0, 0, 0]
    );
    assert_eq!(
        material::unit(0x4f001).unwrap().tag(),
        [0, 0, 0, 0, 0, 1, 0]
    );
    assert_eq!(
        material::group(0x4f000).unwrap().registered_tag(),
        [0, 1, 0, 0, 0, -1, 0]
    );
    // Weber to Maxwell and Tesla to Gauss still convert.
    assert_eq!(
        UnitsConverter::convert(1.0, 0x1c001, 0x1c002, true).unwrap(),
        1e8
    );
    let g = UnitsConverter::convert(1.0, 0x1b003, 0x1b001, true).unwrap();
    assert!((g - 10000.0).abs() < 1e-9, "{g}");
    // The per-MWh unit cannot convert to the per-kWh unit.
    assert_eq!(
        UnitsConverter::convert(1.0, 0x4d002, 0x4d001, true),
        Err(ErrorCode::Incompatible)
    );
    assert_eq!(
        UnitsConverter::convert_raw(5.0, 0x4d002, 0x4d001, true),
        (ErrorCode::Incompatible, 0.0)
    );
    assert!(UnitsConverter::convert(1.0, 0x4d001, 0x4d006, true).is_ok());
}

#[test]
fn carbon_per_energy_tag_split() {
    let odd: Vec<u32> = material::group(0x4d000)
        .unwrap()
        .units()
        .filter(|u| u.tag() == [2, 2, -2, 0, 0, 0, 0])
        .map(|u| u.id() & 0xfff)
        .collect();
    assert_eq!(odd, [2, 4, 5, 7, 9, 10]);
}

#[test]
fn conversions() {
    assert_eq!(
        UnitsConverter::convert(1.0, FOOT, INCH, true).unwrap(),
        0.3048 / 0.025400000000000002
    );
    assert_eq!(
        UnitsConverter::convert(2.0, METER, CENTIMETER, true).unwrap(),
        2.0 / 0.01
    );
    // Celsius to Fahrenheit through Kelvin: (v*fA + oA - oB) / fB.
    let f = UnitsConverter::convert(100.0, CELSIUS, FAHRENHEIT, true).unwrap();
    assert_eq!(
        f,
        ((100.0 * 1.0 + 273.15) - 255.3722222222222) / 0.5555555555555556
    );
    assert!((f - 212.0).abs() < 1e-9);
    let k = UnitsConverter::convert(0.0, CELSIUS, KELVIN, true).unwrap();
    assert_eq!(k, 273.15);
    let r = UnitsConverter::convert(0.0, FAHRENHEIT, RANKINE, true).unwrap();
    assert!((r - 459.67).abs() < 1e-9, "{r}");
    // Equal tags across groups convert (angle to unitless).
    assert_eq!(
        UnitsConverter::convert(2.0, RADIAN, 0x9001, true).unwrap(),
        2.0
    );
    assert_eq!(
        UnitsConverter::convert(1.0, DEGREE, 0x1001, false).unwrap(),
        0.017453292519943295
    );
    // Energy to torque share a tag.
    assert!(UnitsConverter::convert(1.0, 0x13001, 0x2d001, true).is_ok());
    // Incompatible.
    assert_eq!(
        UnitsConverter::convert(1.0, METER, KELVIN, true),
        Err(ErrorCode::Incompatible)
    );
}

#[test]
fn identity_and_unitless_rules() {
    // Equal ids are identity even when they name nothing.
    assert_eq!(UnitsConverter::convert(5.0, 0, 0, false).unwrap(), 5.0);
    assert_eq!(
        UnitsConverter::convert(5.0, 0x7777777, 0x7777777, false).unwrap(),
        5.0
    );
    // Unitless is identity only when allowed.
    assert_eq!(
        UnitsConverter::convert(5.0, UNITLESS, METER, true).unwrap(),
        5.0
    );
    assert_eq!(
        UnitsConverter::convert(5.0, UNITLESS, METER, false),
        Err(ErrorCode::Incompatible)
    );
    // Missing converters.
    assert_eq!(
        UnitsConverter::convert(1.0, 0x0001, METER, true),
        Err(ErrorCode::Incompatible)
    );
    assert_eq!(
        UnitsConverter::convert(1.0, 0x2000, METER, true),
        Err(ErrorCode::Incompatible)
    );
    assert_eq!(
        UnitsConverter::convert(1.0, 0x2043, METER, true),
        Err(ErrorCode::Incompatible)
    );
    assert_eq!(
        UnitsConverter::convert(1.0, 0x50001, METER, true),
        Err(ErrorCode::Incompatible)
    );
    // Symbol-variant ids convert like their unit.
    assert_eq!(
        UnitsConverter::convert(1.0, (2 << 20) | FOOT, INCH, true).unwrap(),
        0.3048 / 0.025400000000000002
    );
}

#[test]
fn instance_converter() {
    let c = UnitsConverter::new(FOOT, INCH);
    assert_eq!(c.convert_value(1.0), 0.3048 / 0.025400000000000002);
    assert_eq!(
        UnitsConverter::new((2 << 20) | METER, METER).convert_value(3.0),
        3.0
    );
    assert_eq!(UnitsConverter::new(METER, UNITLESS).convert_value(3.0), 3.0);
    assert_eq!(UnitsConverter::new(METER, KELVIN).convert_value(3.0), 0.0);

    let mut c = UnitsConverter::new(METER, FOOT);
    assert_eq!(c.set_unit(0, INCH), ErrorCode::Ok);
    assert_eq!((c.from_id(), c.to_id()), (METER, INCH));
    assert_eq!(c.set_unit(KELVIN, 0), ErrorCode::Incompatible);
    assert_eq!((c.from_id(), c.to_id()), (INVALID_ID, INVALID_ID));
    let mut c = UnitsConverter::new(METER, METER);
    assert_eq!(c.set_unit(UNITLESS, 0), ErrorCode::Ok);
}

#[test]
fn factors() {
    assert_eq!(UnitsConverter::factor(INVALID_ID, METER), 0.0);
    assert_eq!(UnitsConverter::factor(METER, INVALID_ID), 0.0);
    assert_eq!(UnitsConverter::factor(0x123, 0x123), 1.0);
    assert_eq!(
        UnitsConverter::factor(FOOT, INCH),
        0.3048 / 0.025400000000000002
    );
    assert_eq!(UnitsConverter::factor(METER, KELVIN), 0.0);
    assert_eq!(UnitsConverter::factor(CELSIUS, FAHRENHEIT), 0.0); // offsets differ
    assert_eq!(UnitsConverter::factor(CELSIUS, KELVIN), 0.0); // converter kinds differ
    assert_eq!(UnitsConverter::factor(CELSIUS, CELSIUS | (2 << 20)), 1.0);
    assert_eq!(UnitsConverter::factor(METER, 0x9999), 0.0);
    let a = material::unit(CELSIUS).unwrap().converter();
    assert_eq!(a.factor_to(&a), Ok(1.0));
    assert!(matches!(a, Converter::Linear { .. }));
}

#[test]
fn raw_tag_conversions() {
    let length = [1, 0, 0, 0, 0, 0, 0];
    assert_eq!(
        UnitsConverter::convert_from_tag(0.3048, &length, FOOT).unwrap(),
        1.0
    );
    assert_eq!(
        UnitsConverter::convert_to_tag(1.0, FOOT, &length).unwrap(),
        0.3048
    );
    assert_eq!(
        UnitsConverter::convert_to_tag(1.0, FOOT, &[0; 7]),
        Err(ErrorCode::Incompatible)
    );
    assert_eq!(
        UnitsConverter::convert_from_tag(1.0, &length, 0x0),
        Err(ErrorCode::Incompatible)
    );
}

#[test]
fn rounding() {
    assert_eq!(math::round_to_int(2.5), 3);
    assert_eq!(math::round_to_int(-2.5), -2);
    assert_eq!(math::round_to_int(2.4), 2);
    assert_eq!(math::round_to_int(-2.6), -3);
    assert_eq!(math::round_to_step(7.3, 0.0, 0), 7.3);
    assert_eq!(math::round_to_step(7.5, 1.0, 0), 8.0);
    assert_eq!(math::round_to_step(-7.5, 1.0, 0), -7.0);
    assert_eq!(math::round_to_step(7.25, 0.5, 0), 7.5);
    assert_eq!(math::round_to_step(7.1, 0.5, 1), 7.5);
    assert_eq!(math::round_to_step(7.4, 0.5, 2), 7.0);
    // Any other type returns the quotient itself.
    assert_eq!(math::round_to_step(7.0, 0.5, 3), 14.0);
    assert_eq!(math::round_to_step(7.0, 0.5, -1), 14.0);
    assert_eq!(math::QUANTITY_TOLERANCE, 0.0);
}

#[test]
fn number_format_ids() {
    let names = [
        "Exponential",
        "exponential",
        "FixedPoint",
        "General",
        "general",
        "Number",
        "Fraction",
    ];
    for (i, n) in names.iter().enumerate() {
        let f = NumberFormat::from_id(i as i32).unwrap();
        assert_eq!(f.global_name(), *n);
        assert_eq!(f.id(), i as i32);
    }
    assert_eq!(NumberFormat::from_id(7), None);
    assert_eq!(NumberFormat::from_id(-1), None);
}

fn fmt(f: &UnitsFormatter, v: f64) -> String {
    let mut s = String::new();
    f.format_number(v, 0, &mut s).unwrap();
    s
}

#[test]
fn formatter_defaults() {
    let f = UnitsFormatter::new("de-DE");
    assert_eq!(f.positive_sign(), "");
    assert_eq!(f.negative_sign(), "-");
    assert_eq!(f.number_group_separator(), ",");
    assert_eq!(f.number_decimal_separator(), ".");
    assert_eq!(f.numeric_format(), NumberFormat::Number);
    assert_eq!(f.number_decimal_precision(), 2);
    assert_eq!(f.number_group_sizes(), &[3]);
    assert_eq!(
        f.native_digits(),
        ['0', '1', '2', '3', '4', '5', '6', '7', '8', '9']
    );
    assert!(f.allow_two_digit_exponent());
    assert!(f.include_positive_sign_in_number());
    assert!(f.include_negative_sign_in_number());
    assert!(!f.include_positive_sign_in_exponent());
    assert!(f.include_negative_sign_in_exponent());
    assert_eq!(f.locale(), "de-DE");
}

#[test]
fn number_formatting() {
    let mut f = UnitsFormatter::default();
    assert_eq!(fmt(&f, 1234567.891), "1,234,567.89");
    assert_eq!(fmt(&f, -1234.5), "-1,234.50");
    assert_eq!(fmt(&f, -0.0), "0.00");
    assert_eq!(fmt(&f, 0.125), "0.12"); // exact binary tie rounds to even
    let mut s = String::new();
    f.format_number(2.5, 1, &mut s).unwrap();
    assert_eq!(s, "2"); // flag bit 0: zero decimals
    f.set_numeric_format(NumberFormat::FixedPoint);
    assert_eq!(fmt(&f, 1234567.891), "1234567.89");
    f.set_numeric_format(NumberFormat::Exponential);
    assert_eq!(fmt(&f, 12345.678), "1.23E04");
    assert_eq!(fmt(&f, 0.00012345), "1.23E-04");
    f.set_numeric_format(NumberFormat::ExponentialLower);
    assert_eq!(fmt(&f, 12345.678), "1.23e04");
    f.set_allow_two_digit_exponent(false);
    assert_eq!(fmt(&f, 12345.678), "1.23e004");
    f.set_allow_two_digit_exponent(true);
    f.set_include_positive_sign_in_exponent(true);
    f.set_positive_sign("+");
    assert_eq!(fmt(&f, 12345.678), "+1.23e+04");
    f.set_include_positive_sign_in_number(false);
    assert_eq!(fmt(&f, 12345.678), "1.23e+04");
    let mut f = UnitsFormatter::default();
    f.set_numeric_format(NumberFormat::General);
    assert_eq!(fmt(&f, 1234.5), "1.2E03");
    assert_eq!(fmt(&f, 12.5), "12"); // %.2G, exact tie to even
    assert_eq!(fmt(&f, 0.5), "0.5");
    f.set_number_decimal_precision(6);
    assert_eq!(fmt(&f, 1234.5), "1234.5");
    assert_eq!(fmt(&f, 0.00001234), "1.234E-05");
    f.set_numeric_format(NumberFormat::GeneralLower);
    assert_eq!(fmt(&f, 0.00001234), "1.234e-05");
}

#[test]
fn separators_grouping_and_native_digits() {
    let mut f = UnitsFormatter::default();
    f.set_number_group_separator(".");
    f.set_number_decimal_separator(",");
    assert_eq!(fmt(&f, 1234567.891), "1.234.567,89");
    f.set_number_group_sizes(&[3, 2]);
    assert_eq!(fmt(&f, 123456789.0), "12.34.56.789,00");
    f.set_number_group_sizes(&[3, 0]);
    assert_eq!(fmt(&f, 123456789.0), "123456.789,00");
    let mut f = UnitsFormatter::default();
    f.set_native_digits(['٠', '١', '٢', '٣', '٤', '٥', '٦', '٧', '٨', '٩']);
    assert_eq!(fmt(&f, 1234.5), "١,٢٣٤.٥٠");
    assert_eq!(f.parse("١٢.٥ m", METER).unwrap(), 12.5);
}

#[test]
fn bounded_buffer() {
    let f = UnitsFormatter::default();
    let mut buf = [0u8; 5];
    assert_eq!(f.format_number_bounded(1.5, 0, &mut buf), Some(4));
    assert_eq!(&buf[..4], b"1.50");
    let mut small = [0u8; 4];
    assert_eq!(f.format_number_bounded(1.5, 0, &mut small), None);
}

#[test]
fn unit_formatting() {
    let mut f = UnitsFormatter::default();
    let mut s = String::new();
    f.set_default_symbol(METER, (2 << 20) | METER);
    f.format(12.5, METER, 0, &mut s).unwrap();
    assert_eq!(s, "12.50 m");
    s.clear();
    f.format(1.0, 0x4a001, 0, &mut s).unwrap();
    assert_eq!(s, "1.00 kgCO₂e/m");
    s.clear();
    f.set_symbol_formatting_string((2 << 20) | METER, "metres");
    f.format(1.0, METER, 0, &mut s).unwrap();
    assert_eq!(s, "1.00 metres");
    s.clear();
    assert_eq!(f.format(1.0, 0x9999, 0, &mut s), Err(ErrorCode::NotFound));
    assert_eq!(
        f.symbol_formatting_string((9 << 20) | METER),
        Err(ErrorCode::NotFound)
    );
}

#[test]
fn parse_basic() {
    let f = UnitsFormatter::default();
    assert_eq!(f.parse("12.5 mm", METER).unwrap(), 12.5 * 0.001);
    assert_eq!(f.parse("12.5mm", METER).unwrap(), 12.5 * 0.001);
    assert_eq!(
        f.parse("1 ft", INCH).unwrap(),
        0.3048 / 0.025400000000000002
    );
    assert_eq!(f.parse("1,234.5 m", METER).unwrap(), 1234.5);
    assert_eq!(f.parse("-2 m", METER).unwrap(), -2.0);
    assert_eq!(f.parse("1e3 m", METER).unwrap(), 1000.0);
    assert_eq!(f.parse("1E-3 m", METER).unwrap(), 0.001);
    // `Em` (exametre) wins over the exponent marker by longest match.
    assert_eq!(f.parse("1Em", METER).unwrap(), 1e18);
    assert_eq!(f.parse("2 kg/m³", 0x11001).unwrap(), 2.0);
    assert_eq!(f.parse("100 °C", CELSIUS).unwrap(), 100.0);
    assert_eq!(f.parse("100 °C", KELVIN).unwrap(), 373.15);
}

#[test]
fn parse_failures_are_code_2() {
    let f = UnitsFormatter::default();
    assert_eq!(f.parse("", METER), Err(ErrorCode::ParseFailure));
    assert_eq!(f.parse("abc", METER), Err(ErrorCode::ParseFailure));
    assert_eq!(f.parse("1 K", METER), Err(ErrorCode::ParseFailure));
    assert_eq!(f.parse("1 m", 0x9999), Err(ErrorCode::ParseFailure));
    assert_eq!(f.parse("m", METER), Err(ErrorCode::ParseFailure));
    assert_eq!(f.parse("1 2", METER), Err(ErrorCode::ParseFailure));
}

#[test]
fn parse_bare_numbers() {
    let mut f = UnitsFormatter::default();
    // Unit 1 of the target group is the default: metres for a length.
    assert_eq!(f.parse("5", CENTIMETER).unwrap(), 500.0);
    // Kelvin is unit 1 of the temperature group.
    let c = f.parse("20", CELSIUS).unwrap();
    assert_eq!(c, (20.0 - 273.15) / 1.0);
    // An all-zero target tag takes the number as an SI value.
    let d = f.parse("1", DEGREE).unwrap();
    assert_eq!(d, 1.0 / 0.017453292519943295);
    // A default unit for the group changes the bare-number unit.
    f.set_default_unit(0x2000, INCH);
    assert_eq!(f.parse("1", METER).unwrap(), 0.025400000000000002);
    assert_eq!(f.default_unit(0x2000), Some(INCH));
    // SI path with a raw tag: `find_unit_group` on a unique tag.
    let g = UnitsFormatter::default();
    assert_eq!(g.parse_si("3", &[1, 0, 0, 0, 0, 0, 0]).unwrap(), 3.0);
    // Shared tag: group 0, unit 1 of group 0 does not exist.
    assert_eq!(
        g.parse_si("3", &[3, 0, 0, 0, 0, 0, 0]),
        Err(ErrorCode::ParseFailure)
    );
}

#[test]
fn parse_feet_inches_and_angles() {
    let f = UnitsFormatter::default();
    let v = f.parse("5′3″", INCH).unwrap();
    assert!((v - 63.0).abs() < 1e-12, "{v}");
    let v = f.parse("5′3 1/2″", INCH).unwrap();
    assert!((v - 63.5).abs() < 1e-12, "{v}");
    let v = f.parse("5′–3″", INCH).unwrap();
    assert!((v - 63.0).abs() < 1e-12, "{v}");
    let v = f.parse("3-1/2″", INCH).unwrap();
    assert!((v - 3.5).abs() < 1e-12, "{v}");
    let v = f.parse("1/2 in", INCH).unwrap();
    assert!((v - 0.5).abs() < 1e-12, "{v}");
    let v = f.parse("-5′3″", INCH).unwrap();
    assert!((v + 63.0).abs() < 1e-12, "{v}");
    let v = f.parse("45°30′", DEGREE).unwrap();
    assert!((v - 45.5).abs() < 1e-12, "{v}");
    let v = f.parse("10′", 0x2c001).unwrap(); // minutes for a time target
    assert!((v - 600.0).abs() < 1e-12, "{v}");
}

#[test]
fn parse_string_override() {
    let mut f = UnitsFormatter::default();
    f.set_symbol_parsing_string((2 << 20) | METER, "metre");
    assert_eq!(f.parse("2 metre", METER).unwrap(), 2.0);
    assert_eq!(f.parse("2 m", METER), Err(ErrorCode::ParseFailure));
    assert_eq!(f.symbol_parsing_string((2 << 20) | METER), Ok("metre"));
    assert_eq!(f.symbol_parsing_string((2 << 20) | FOOT), Ok("ft"));
}

#[test]
fn pattern_formatting() {
    let mut f = UnitsFormatter::default();
    let mut s = String::new();
    f.set_default_symbol(INCH, (5 << 20) | INCH);
    f.format(63.25, INCH, 0, &mut s).unwrap();
    assert_eq!(s, "5′3.25″");
    s.clear();
    f.set_default_symbol(INCH, (7 << 20) | INCH);
    f.format(63.25, INCH, 0, &mut s).unwrap();
    assert_eq!(s, "5′3 1/4″");
    s.clear();
    f.set_default_symbol(INCH, (10 << 20) | INCH);
    f.format(3.5, INCH, 0, &mut s).unwrap();
    assert_eq!(s, "3-1/2″");
    s.clear();
    f.set_default_symbol(DEGREE, (4 << 20) | DEGREE);
    f.format(45.5, DEGREE, 0, &mut s).unwrap();
    assert_eq!(s, "45°30′0.00″");
    s.clear();
    f.set_default_symbol(DEGREE, (5 << 20) | DEGREE);
    f.format(135.0, DEGREE, 0, &mut s).unwrap();
    assert_eq!(s, "S 45°0′0.00″ E");
    s.clear();
    f.set_numeric_format(NumberFormat::Fraction);
    f.format_number(-2.375, 0, &mut s).unwrap();
    assert_eq!(s, "-2 1/2"); // precision 2 -> quarters, ties up
}

#[test]
#[ignore = "needs differential confirmation"]
fn kind_one_symbol_display_matches_fusion() {
    // In this crate, on the parse side, a bare number parses to a value (recorded parse
    // statuses and values), and a failing parse-symbol check makes the parser fail.
    // The display fallback to the global name for units whose catalog starts at kind 2 is not
    // established. Format a metre value with no default symbol set; this port shows the global name
    // for the kind-1 symbol. Compare with the reference formatter's output in a harness.
    let f = UnitsFormatter::default();
    let mut s = String::new();
    f.format(1.0, METER, 0, &mut s).unwrap();
    assert_eq!(s, "1.00 Meter");
}

#[test]
fn carbon_per_energy_tags_match_fusion() {
    // Confirmed by the unit catalog: six units (per MWh, per thousand BTU and per million BTU of
    // both the kgCO2e and tCO2e variants) carry the tag 2,2,-2,0,0,0,0 and the four per-kWh and
    // per-BTU units carry -2,0,2,0,0,0,0; conversion succeeds only between equal converter
    // tags, so 0x4d005 -> 0x4d001 fails with code 4.
    assert_eq!(
        UnitsConverter::convert(1.0, 0x4d005, 0x4d001, true),
        Err(ErrorCode::Incompatible)
    );
}

#[test]
fn number_post_processing_matches_fusion() {
    // The asserted case follows from the formatter's fixed defaults
    // (precision 2, positive sign not included in the exponent, two-digit exponents): the
    // Exponential format renders "1.23E04". The remaining sign and exponent
    // edge cases stay an open question in the reference.
    let mut f = UnitsFormatter::default();
    f.set_numeric_format(NumberFormat::Exponential);
    assert_eq!(fmt(&f, 12345.678), "1.23E04");
}

#[test]
#[ignore = "needs differential confirmation"]
fn parse_edge_cases_match_fusion() {
    // Empty text fails with the parse error; a bare number parses to a value
    // (recorded parse statuses and values); ambiguous symbols
    // resolve dimension-driven. The first-in-table-order fallback, sign-at-start-only,
    // segment summing and whitespace trim remain unconfirmed.
    // Parse with empty text, a bare negative number and ambiguous symbols (″ for inch, arc
    // second and second), and record the status and out value.
    let f = UnitsFormatter::default();
    assert_eq!(f.parse("", METER), Err(ErrorCode::ParseFailure));
    assert_eq!(f.parse("-5", METER).unwrap(), -5.0);
}

#[test]
#[ignore = "needs differential confirmation"]
fn missing_symbol_text_display() {
    // Four catalog keys have no en-US text (degree_sym kind 2 of 0x8002, torr_sym kind 2 of
    // 0x21015, mil_sweden_norway kind 3 of 0x2036 and k_omega_one_char kind 3 of 0x26002).
    // The reference's display for these four is open. This port displays and parses
    // a crate-owned identifier for each. Record the reference's formatting and parsing of these
    // units in a harness.
    let f = UnitsFormatter::default();
    assert_eq!(
        f.symbol_formatting_string((2 << 20) | DEGREE).unwrap(),
        "degree_sym"
    );
    assert_eq!(
        f.symbol_formatting_string((2 << 20) | 0x21015).unwrap(),
        "torr_sym"
    );
    assert_eq!(
        f.symbol_formatting_string((3 << 20) | 0x2036).unwrap(),
        "mil_sweden_norway"
    );
    assert_eq!(
        f.symbol_formatting_string((3 << 20) | 0x26002).unwrap(),
        "k_omega_one_char"
    );
}

#[test]
fn carbon_per_energy_conversion_partition() {
    // Within each tag class every pair converts; across the classes every pair fails with 4.
    let units: Vec<(u32, [i8; 7])> = material::group(0x4d000)
        .unwrap()
        .units()
        .map(|u| (u.id(), u.tag()))
        .collect();
    assert_eq!(units.len(), 10);
    for &(a, ta) in &units {
        for &(b, tb) in &units {
            let r = UnitsConverter::convert_raw(1.0, a, b, true);
            if ta == tb {
                assert_eq!(r.0, ErrorCode::Ok, "{a:#x} -> {b:#x}");
            } else {
                assert_eq!(r, (ErrorCode::Incompatible, 0.0), "{a:#x} -> {b:#x}");
            }
        }
    }
}

#[test]
fn configured_positive_sign_round_trips() {
    let mut f = UnitsFormatter::default();
    f.set_positive_sign("+");
    f.set_default_symbol(METER, (2 << 20) | METER);
    let mut s = String::new();
    f.format(2.0, METER, 0, &mut s).unwrap();
    assert_eq!(s, "+2.00 m");
    assert_eq!(f.parse(&s, METER).unwrap(), 2.0);
    assert_eq!(f.parse("+1.5e+2 m", METER).unwrap(), 150.0);
}

#[test]
fn general_format_with_large_precision() {
    let mut f = UnitsFormatter::default();
    f.set_numeric_format(NumberFormat::GeneralLower);
    f.set_number_decimal_precision(80);
    // `%g` picks the exponent form when the exponent is below -4.
    assert_eq!(fmt(&f, 2f64.powi(-20)), "9.5367431640625e-07");
    f.set_number_decimal_precision(100);
    // 100 significant digits of the exact double nearest 1e-100, exponent form.
    assert_eq!(
        fmt(&f, 1e-100),
        "1.00000000000000001999189980260288361964776078853415942018260300593659569925554346761767628861329299e-100"
    );
}

#[test]
fn explicit_default_symbol_must_be_a_parse_symbol() {
    let mut f = UnitsFormatter::default();
    assert_eq!(f.parse("5", METER).unwrap(), 5.0);
    // Kind 99 of the metre does not exist.
    f.set_default_symbol(METER, (99 << 20) | METER);
    assert_eq!(f.parse("5", METER), Err(ErrorCode::ParseFailure));
    // An override makes it a parse symbol.
    f.set_symbol_parsing_string((99 << 20) | METER, "mtr");
    assert_eq!(f.parse("5", METER).unwrap(), 5.0);
}

#[test]
fn parsed_dimensions_never_saturate() {
    let f = UnitsFormatter::default();
    // Length power 16*8 - 9*14 = 2 is an area, not a length.
    assert_eq!(
        f.parse("1 (m^16)^8/(m^9)^14", METER),
        Err(ErrorCode::ParseFailure)
    );
    assert_eq!(f.parse("1 (m^16)^8/(m^9)^14", 0x3001).unwrap(), 1.0);
}

#[test]
fn long_numbers_parse() {
    let f = UnitsFormatter::default();
    let text = format!("{}1 m", "0".repeat(300));
    assert_eq!(f.parse(&text, METER).unwrap(), 1.0);
}

#[test]
fn bounded_buffer_has_no_hidden_cap() {
    let mut f = UnitsFormatter::default();
    f.set_positive_sign(&"+".repeat(1100));
    let mut buf = [0u8; 1200];
    assert_eq!(f.format_number_bounded(1.0, 0, &mut buf), Some(1104));
    assert_eq!(buf[1104], 0);
    let mut exact = [0u8; 1105];
    assert_eq!(f.format_number_bounded(1.0, 0, &mut exact), Some(1104));
    let mut short = [0u8; 1104];
    assert_eq!(f.format_number_bounded(1.0, 0, &mut short), None);
}

#[test]
fn catalog_key_symbols_display_and_parse_as_their_key() {
    let mut f = UnitsFormatter::default();
    let survey_foot = 0x201c;
    let sym = (2 << 20) | survey_foot;
    f.set_default_symbol(survey_foot, sym);
    let mut s = String::new();
    f.format(1.0, survey_foot, 0, &mut s).unwrap();
    assert_eq!(s, "1.00 ft_us_survey");
    assert_eq!(f.parse(&s, survey_foot).unwrap(), 1.0);
}

/// The text up to the first NUL code unit, as the display-name writers terminate their output.
fn wide(buf: &[u16]) -> String {
    let end = buf.iter().position(|&c| c == 0).unwrap_or(buf.len());
    String::from_utf16_lossy(&buf[..end])
}

#[test]
fn display_names_use_the_catalog_strings() {
    let f = UnitsFormatter::default();
    // Group branch: the catalogue's spaced name, not the concatenated global name.
    let mut buf = [0u16; 16];
    f.display_name(0x1000, &mut buf).unwrap();
    assert_eq!(wide(&buf), "Dimensionless");
    // The one catalogue name carrying a non-ASCII codepoint (U+2010).
    let mut buf = [0u16; 16];
    f.display_name(0xc000, &mut buf).unwrap();
    assert_eq!(wide(&buf), "Parts\u{2010}per");
    // Unit branch.
    let mut buf = [0u16; 8];
    f.display_name(0x2001, &mut buf).unwrap();
    assert_eq!(wide(&buf), "meter");
    // Length rule: UTF-16 code-unit count, plus one for the terminator when non-empty.
    assert_eq!(f.display_name_length(0x1000).unwrap(), 14);
    assert_eq!(f.display_name_length(0xc000).unwrap(), 10);
    assert_eq!(f.display_name_length(0x2001).unwrap(), 6);
}

#[test]
fn display_name_miss_reads_empty_and_truncates() {
    let f = UnitsFormatter::default();
    // MetricTon (0x502c) is absent from the catalogue: a miss reads as an empty name and
    // still succeeds.
    let mut buf = [0xabcd_u16; 4];
    f.display_name(0x502c, &mut buf).unwrap();
    assert_eq!(buf[0], 0);
    assert_eq!(f.display_name_length(0x502c).unwrap(), 0);
    // Truncation: capacity-1 code units plus the terminator, silently successful.
    let mut buf = [0u16; 3];
    f.display_name(0x2001, &mut buf).unwrap();
    assert_eq!(wide(&buf), "me");
    // An exactly-fitting buffer keeps the terminator.
    let mut buf = [0u16; 6];
    f.display_name(0x2001, &mut buf).unwrap();
    assert_eq!(wide(&buf), "meter");
}

#[test]
fn display_name_symbol_branch_requires_a_fitting_catalog_text() {
    let f = UnitsFormatter::default();
    // A symbol with catalog text: kind 2 of meter is "m".
    let mut buf = [0u16; 4];
    f.display_name((2 << 20) | METER, &mut buf).unwrap();
    assert_eq!(wide(&buf), "m");
    assert_eq!(f.display_name_length((2 << 20) | METER).unwrap(), 2);
    // The text plus the terminator must fit: a buffer the length of the text fails.
    let mut buf = [0u16; 1];
    assert_eq!(
        f.display_name((2 << 20) | METER, &mut buf),
        Err(ErrorCode::NotFound)
    );
    // A unit with no symbol at all fails.
    let mut buf = [0u16; 4];
    assert_eq!(
        f.display_name((2 << 20) | 0x202b, &mut buf),
        Err(ErrorCode::NotFound)
    );
    assert_eq!(
        f.display_name_length((2 << 20) | 0x202b),
        Err(ErrorCode::NotFound)
    );
}

#[test]
fn number_format_display_names_report_fit() {
    let f = UnitsFormatter::default();
    // "Exponential" is 11 code units; a 12-unit buffer fits it with the terminator.
    let mut buf = [0u16; 12];
    assert!(!f.number_format_display_name(NumberFormat::Exponential, &mut buf));
    assert_eq!(wide(&buf), "Exponential");
    // An 11-unit buffer truncates to capacity-1 and the flag reports it.
    let mut buf = [0u16; 11];
    assert!(f.number_format_display_name(NumberFormat::Exponential, &mut buf));
    assert_eq!(wide(&buf), "Exponentia");
    assert_eq!(
        f.number_format_display_name_length(NumberFormat::Exponential),
        12
    );
    assert_eq!(
        f.number_format_display_name_length(NumberFormat::Fraction),
        9
    );
}
