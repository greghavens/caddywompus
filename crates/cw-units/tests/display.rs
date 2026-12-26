//! Value display of the parameter unit system.

use cw_units::{
    DegreeDisplay, DisplaySettings, FootAndInchDisplay, FormatOptions, UnitContext, UnitSystem,
    default_length_units, format_internal_value, format_value,
};

fn example_settings() -> DisplaySettings {
    DisplaySettings {
        general_precision: 4,
        angular_precision: 1,
        hide_trailing_zeros: true,
        minimum_precision: 2,
        ..DisplaySettings::default()
    }
}

fn fv(
    value: f64,
    units: &str,
    opts: FormatOptions,
    settings: &DisplaySettings,
    ctx: &UnitContext,
) -> String {
    let mut s = String::new();
    format_value(value, units, &opts, settings, ctx, &mut s).unwrap();
    s
}

#[test]
fn api_format_value_examples() {
    let s = example_settings();
    let ctx = UnitContext::for_system(UnitSystem::InchOunce);
    assert_eq!(
        fv(1.5, "DefaultDistance", FormatOptions::default(), &s, &ctx),
        "0.5906 in"
    );
    assert_eq!(
        fv(
            core::f64::consts::FRAC_PI_4,
            "deg",
            FormatOptions::default(),
            &s,
            &ctx
        ),
        "45.0 deg"
    );
    let opts = FormatOptions {
        precision: 8,
        show_trailing_zeros: Some(true),
        minimum_precision: 0,
        show_units: true,
    };
    assert_eq!(fv(1.5, "mm", opts, &s, &ctx), "15.00000000 mm");
}

#[test]
fn precision_clamps() {
    let s = DisplaySettings::default();
    let ctx = UnitContext::default();
    let opts = FormatOptions {
        precision: 12,
        show_trailing_zeros: Some(true),
        ..FormatOptions::default()
    };
    assert_eq!(fv(1.0, "cm", opts, &s, &ctx), "1.000000000 cm");
    let hide = DisplaySettings {
        hide_trailing_zeros: true,
        ..s
    };
    let opts = FormatOptions {
        precision: 9,
        minimum_precision: 20,
        ..FormatOptions::default()
    };
    assert_eq!(fv(1.0, "cm", opts, &hide, &ctx), "1.00000000 cm");
}

#[test]
fn trailing_zero_rules() {
    let ctx = UnitContext::default();
    let hide = DisplaySettings {
        hide_trailing_zeros: true,
        minimum_precision: 0,
        ..DisplaySettings::default()
    };
    assert_eq!(fv(2.0, "cm", FormatOptions::default(), &hide, &ctx), "2 cm");
    assert_eq!(
        fv(2.5, "cm", FormatOptions::default(), &hide, &ctx),
        "2.5 cm"
    );
    let opts = FormatOptions {
        show_trailing_zeros: Some(true),
        ..FormatOptions::default()
    };
    assert_eq!(fv(2.5, "cm", opts, &hide, &ctx), "2.500 cm");
    // minimum precision only matters when zeros are hidden
    let opts = FormatOptions {
        show_trailing_zeros: Some(false),
        minimum_precision: 1,
        ..FormatOptions::default()
    };
    assert_eq!(
        fv(2.0, "cm", opts, &DisplaySettings::default(), &ctx),
        "2.0 cm"
    );
}

#[test]
fn show_units_and_negative_zero() {
    let ctx = UnitContext::default();
    let s = DisplaySettings::default();
    let opts = FormatOptions {
        show_units: false,
        ..FormatOptions::default()
    };
    assert_eq!(fv(1.25, "cm", opts, &s, &ctx), "1.25");
    assert_eq!(
        fv(-0.0001, "cm", FormatOptions::default(), &s, &ctx),
        "0.00 cm"
    );
    assert_eq!(
        fv(-1.0, "cm", FormatOptions::default(), &s, &ctx),
        "-1.00 cm"
    );
}

#[test]
fn bad_units_fail() {
    let mut out = String::new();
    let r = format_value(
        1.0,
        "nope",
        &FormatOptions::default(),
        &DisplaySettings::default(),
        &UnitContext::default(),
        &mut out,
    );
    assert!(r.is_err());
    assert!(out.is_empty());
}

#[test]
fn decimal_comma_and_leading_zero() {
    let ctx = UnitContext::default();
    let s = DisplaySettings {
        decimal_point_is_full_stop: false,
        ..DisplaySettings::default()
    };
    assert_eq!(fv(0.5, "cm", FormatOptions::default(), &s, &ctx), "0,50 cm");
    let s = DisplaySettings {
        hide_leading_zeros: true,
        ..DisplaySettings::default()
    };
    assert_eq!(fv(0.5, "cm", FormatOptions::default(), &s, &ctx), ".50 cm");
    assert_eq!(
        fv(-0.5, "cm", FormatOptions::default(), &s, &ctx),
        "-.50 cm"
    );
}

#[test]
fn default_length_units_follow_display_preferences() {
    let ctx = UnitContext::for_system(UnitSystem::InchOunce);
    let abbr = DisplaySettings::default();
    assert_eq!(default_length_units(&ctx, &abbr).unwrap(), "in");
    let named = DisplaySettings {
        display_abbreviated: false,
        ..abbr
    };
    assert_eq!(default_length_units(&ctx, &named).unwrap(), "inch");
    let sym = DisplaySettings {
        display_symbol: true,
        ..abbr
    };
    assert_eq!(default_length_units(&ctx, &sym).unwrap(), "\"");
    let mm = UnitContext::for_system(UnitSystem::MillimeterGram);
    assert_eq!(default_length_units(&mm, &abbr).unwrap(), "mm");
    assert_eq!(default_length_units(&mm, &named).unwrap(), "millimeter");
    assert_eq!(default_length_units(&mm, &sym).unwrap(), "mm");
}

#[test]
fn internal_units_and_compound_display() {
    let ctx = UnitContext::default();
    let s = DisplaySettings::default();
    assert_eq!(fv(2., "", FormatOptions::default(), &s, &ctx), "2.00");
    for (name, code) in [
        ("internalUnits", 6),
        ("INTERNALUNITS", 6),
        ("defaultdistance", 6),
        ("Text", 2),
    ] {
        let mut out = String::new();
        assert_eq!(
            format_value(2., name, &FormatOptions::default(), &s, &ctx, &mut out)
                .unwrap_err()
                .api_code(),
            code
        );
        assert_eq!(
            format_internal_value(2., name, true, &s, &ctx, &mut out)
                .unwrap_err()
                .api_code(),
            code
        );
        assert!(out.is_empty());
    }
    assert_eq!(
        fv(100.0, "m/s", FormatOptions::default(), &s, &ctx),
        "1.00 m / s"
    );
    let named = DisplaySettings {
        display_abbreviated: false,
        ..s
    };
    assert_eq!(
        fv(100.0, "m/s", FormatOptions::default(), &named, &ctx),
        "1.00 meter / second"
    );
}

#[test]
fn format_internal_value_ignores_precision_preferences() {
    let ctx = UnitContext::for_system(UnitSystem::InchOunce);
    let user = DisplaySettings {
        general_precision: 6,
        minimum_precision: 0,
        ..DisplaySettings::default()
    };
    let mut out = String::new();
    // General precision forced to 7, trailing zeros hidden.
    format_internal_value(2.54, "in", true, &user, &ctx, &mut out).unwrap();
    assert_eq!(out, "1 in");
    out.clear();
    format_internal_value(2.54, "in", false, &user, &ctx, &mut out).unwrap();
    assert_eq!(out, "1");
    out.clear();
    format_internal_value(1.0, "in", true, &user, &ctx, &mut out).unwrap();
    assert_eq!(out, "0.3937008 in");
    out.clear();
    // The minimum precision preference still applies once zeros are hidden.
    let min2 = DisplaySettings {
        minimum_precision: 2,
        ..user
    };
    format_internal_value(2.54, "mm", true, &min2, &ctx, &mut out).unwrap();
    assert_eq!(out, "25.40 mm");
    out.clear();
    format_internal_value(2.54, "DefaultDistance", true, &user, &ctx, &mut out).unwrap();
    assert_eq!(out, "1 in");
    out.clear();
    assert!(format_internal_value(2.54, "zz", true, &user, &ctx, &mut out).is_err());
}

#[test]
fn format_internal_value_empty_units_prints_bare_number() {
    let ctx = UnitContext::for_system(UnitSystem::MillimeterGram);
    let s = DisplaySettings::default();
    let bare = |v: f64| {
        let mut out = String::new();
        format_internal_value(v, "", true, &s, &ctx, &mut out).unwrap();
        out
    };
    // C `%.17g`.
    assert_eq!(bare(0.1), "0.10000000000000001");
    assert_eq!(bare(2.54), "2.54");
    assert_eq!(bare(-1.5), "-1.5");
    assert_eq!(bare(0.0), "0");
    assert_eq!(bare(1e20), "1e+20");
    assert_eq!(bare(1.0 / 3.0), "0.33333333333333331");
    assert_eq!(bare(123456789012345678.0), "1.2345678901234568e+17");
    assert_eq!(bare(1e-5), "1.0000000000000001e-05");
    assert_eq!(bare(f64::NAN), "nan");
    assert_eq!(bare(-f64::NAN), "-nan");
    assert_eq!(bare(f64::INFINITY), "inf");
    assert_eq!(bare(f64::NEG_INFINITY), "-inf");
}

#[test]
fn format_internal_value_angle_precision_matches_fusion() {
    // In this crate formatInternalValue forces the general precision (7) with trailing zeros
    // hidden and keeps the angular precision; the call replaces only the
    // general-precision and trailing-zeros settings.
    // Recorded rendering: formatInternalValue(0.5, "deg") with angular precision 1 gives
    // "28.6 deg"; a forced
    // precision 7 would give "28.6478898 deg".
    let ctx = UnitContext::for_system(UnitSystem::MillimeterGram);
    let mut out = String::new();
    format_internal_value(
        0.5,
        "deg",
        true,
        &DisplaySettings::default(),
        &ctx,
        &mut out,
    )
    .unwrap();
    assert_eq!(out, "28.6 deg");
}

#[test]
fn format_value_rejects_precision_below_minus_one() {
    let ctx = UnitContext::default();
    let s = DisplaySettings::default();
    let mut out = String::new();
    for opts in [
        FormatOptions {
            precision: -2,
            ..FormatOptions::default()
        },
        FormatOptions {
            minimum_precision: -2,
            ..FormatOptions::default()
        },
    ] {
        let e = format_value(1.0, "cm", &opts, &s, &ctx, &mut out).unwrap_err();
        assert_eq!(e, cw_units::UnitError::InvalidArgument);
        assert_eq!(e.api_code(), 3);
        assert!(out.is_empty());
    }
}

#[test]
fn explicit_precision_replaces_general_precision_only() {
    let ctx = UnitContext::default();
    let s = DisplaySettings {
        general_precision: 4,
        angular_precision: 1,
        ..DisplaySettings::default()
    };
    let opts = FormatOptions {
        precision: 3,
        ..FormatOptions::default()
    };
    assert_eq!(fv(1.0, "cm", opts, &s, &ctx), "1.00 cm");
    assert_eq!(
        fv(core::f64::consts::FRAC_PI_4, "deg", opts, &s, &ctx),
        "45.0 deg"
    );
}

#[test]
fn explicit_precision_on_angles_matches_fusion() {
    // Confirmed: formatValue keeps the angular precision; in this crate the explicit precision
    // replaces only the general precision of the display settings, and an explicit
    // precision does not reach angles. Recorded proof:
    // formatValue of pi/4 "deg" with general
    // precision 4 and angular precision 1 gives "45.0 deg", not "45.000 deg".
    let s = DisplaySettings {
        angular_precision: 1,
        ..DisplaySettings::default()
    };
    let opts = FormatOptions {
        precision: 3,
        ..FormatOptions::default()
    };
    assert_eq!(
        fv(
            core::f64::consts::FRAC_PI_4,
            "deg",
            opts,
            &s,
            &UnitContext::default()
        ),
        "45.0 deg"
    );
}

#[test]
fn scientific_thresholds() {
    use cw_units::display::uses_scientific;
    let on = DisplaySettings::default();
    assert!(on.scientific_notation);
    // Strictly above 99999.9999 or strictly below 0.0001, but never at or below 1e-10.
    assert!(uses_scientific(100000.0, &on));
    assert!(!uses_scientific(99999.9999, &on));
    assert!(uses_scientific(0.00009, &on));
    assert!(!uses_scientific(0.0001, &on));
    assert!(!uses_scientific(1e-10, &on));
    assert!(!uses_scientific(0.0, &on));
    // From 2147483646 on, values are always scientific, even with the preference off.
    let off = DisplaySettings {
        scientific_notation: false,
        ..on
    };
    assert!(!uses_scientific(2147483645.0, &off));
    assert!(uses_scientific(2147483646.0, &off));
    assert!(uses_scientific(f64::NEG_INFINITY, &off));
    assert!(!uses_scientific(f64::NAN, &off));
}

#[test]
fn default_length_units_needs_a_length_unit() {
    let ctx = UnitContext {
        length: cw_units::ComplexUnit::UNITLESS,
        ..UnitContext::default()
    };
    let e = default_length_units(&ctx, &DisplaySettings::default()).unwrap_err();
    assert_eq!(e.api_code(), 2);
}

#[test]
fn scientific_notation() {
    let ctx = UnitContext::default();
    let s = DisplaySettings {
        scientific_notation: true,
        ..DisplaySettings::default()
    };
    assert_eq!(
        fv(1234567.0, "cm", FormatOptions::default(), &s, &ctx),
        "1.235E+06 cm"
    );
    assert_eq!(
        fv(0.00001234, "cm", FormatOptions::default(), &s, &ctx),
        "1.234E-05 cm"
    );
    assert_eq!(
        fv(123.0, "cm", FormatOptions::default(), &s, &ctx),
        "123.00 cm"
    );
}

#[test]
fn default_display_preferences() {
    let d = DisplaySettings::default();
    assert_eq!(
        (
            d.general_precision,
            d.angular_precision,
            d.minimum_precision
        ),
        (3, 1, 2)
    );
    assert!(d.hide_trailing_zeros && !d.hide_leading_zeros);
    assert!(d.scientific_notation);
    assert_eq!(
        (
            d.scientific_precision,
            d.scientific_above_digits,
            d.scientific_below_digits
        ),
        (3, 5, 4)
    );
    assert!(d.decimal_point_is_full_stop && d.display_abbreviated && !d.display_symbol);

    assert_eq!(d.degree_display, DegreeDisplay::Decimal);
    assert_eq!(d.length_display, FootAndInchDisplay::Decimal);
    let ctx = UnitContext::for_system(UnitSystem::MillimeterGram);
    let s = DisplaySettings::default();
    assert_eq!(
        fv(1.0, "mm", FormatOptions::default(), &s, &ctx),
        "10.00 mm"
    );
}

#[test]
fn fixed_point_rounding() {
    let ctx = UnitContext::default();
    let s = DisplaySettings::default();
    let n = |v: f64| {
        let opts = FormatOptions {
            show_units: false,
            ..FormatOptions::default()
        };
        fv(v, "cm", opts, &s, &ctx)
    };
    assert_eq!(n(1.5), "1.50");
    assert_eq!(n(0.0005), "0.001");
    assert_eq!(n(-0.0004), "0.00");
    assert_eq!(n(2.0005), "2.001");
    assert_eq!(n(1.9999999), "2.00");
    assert_eq!(n(-0.5), "-0.50");
    assert_eq!(n(99999.9999), "100000.00");
    assert_eq!(n(f64::NAN), "-2147483647.n");
    let p0 = FormatOptions {
        precision: 0,
        show_units: false,
        ..FormatOptions::default()
    };
    assert_eq!(fv(f64::NAN, "cm", p0, &s, &ctx), "-2147483647");
    assert_eq!(fv(2.5, "cm", p0, &s, &ctx), "3");
}

#[test]
fn scientific_layout() {
    let ctx = UnitContext::default();
    let s = DisplaySettings::default();
    let n = |v: f64| {
        let opts = FormatOptions {
            show_units: false,
            ..FormatOptions::default()
        };
        fv(v, "cm", opts, &s, &ctx)
    };
    assert_eq!(n(1234567.0), "1.235E+06");
    assert_eq!(n(123456.0), "1.235E+05");
    assert_eq!(n(99999.0), "99999.00");
    assert_eq!(n(100000.0), "1.000E+05");
    assert_eq!(n(99999.99995), "1.000E+05");
    assert_eq!(n(0.00001234), "1.234E-05");
    assert_eq!(n(-1234567.0), "-1.235E+06");
    assert_eq!(n(1e100), "1.000E+100");
    assert_eq!(n(f64::INFINITY), "INF");
    assert_eq!(n(f64::NEG_INFINITY), "-INF");
    // The mantissa keeps its zeros and its full stop.
    let comma = DisplaySettings {
        decimal_point_is_full_stop: false,
        ..s
    };
    assert_eq!(
        fv(2e6, "cm", FormatOptions::default(), &comma, &ctx),
        "2.000E+06 cm"
    );
    // Angles take the same path.
    assert_eq!(
        fv(
            1e7_f64.to_radians(),
            "deg",
            FormatOptions::default(),
            &s,
            &ctx
        ),
        "1.000E+07 deg"
    );
}

#[test]
fn symbols_follow_the_value_after_a_space() {
    let ctx = UnitContext::default();
    let s = DisplaySettings {
        display_symbol: true,
        ..DisplaySettings::default()
    };
    let o = FormatOptions::default();
    assert_eq!(fv(1.5 * 2.54, "in", o, &s, &ctx), "1.50 \"");
    assert_eq!(fv(45f64.to_radians(), "deg", o, &s, &ctx), "45.0 °");
    assert_eq!(fv(5.0, "$", o, &s, &ctx), "5.00 $");
    assert_eq!(fv(0.0001, "micron", o, &s, &ctx), "1.00 µ");
    assert_eq!(fv(30.48, "ft", o, &s, &ctx), "1.00 ft");
    // A unit whose dimensions cancel prints no unit text and no separator.
    assert_eq!(fv(1.0, "m/m", o, &s, &ctx), "1.00");
}

fn dms(deg: f64, angular_precision: u32, settings: DisplaySettings) -> String {
    let s = DisplaySettings {
        degree_display: DegreeDisplay::MinutesAndSeconds,
        angular_precision,
        ..settings
    };
    fv(
        deg.to_radians(),
        "deg",
        FormatOptions::default(),
        &s,
        &UnitContext::default(),
    )
}

#[test]
fn degree_minute_second_layout() {
    let d = DisplaySettings::default();
    let keep = DisplaySettings {
        hide_trailing_zeros: false,
        ..d
    };
    assert_eq!(dms(45.5, 1, d), "45deg 30'");
    assert_eq!(dms(45.504166, 1, d), "45deg 30'");
    assert_eq!(dms(45.504166, 3, d), "45deg 30' 15\"");
    assert_eq!(dms(45.504166, 3, keep), "45deg 30' 15.0\"");
    assert_eq!(dms(45.5, 0, d), "46deg");
    assert_eq!(dms(45.5, 2, d), "45deg 30' 0\"");
    assert_eq!(dms(-45.5, 1, d), "-45deg 30'");
    assert_eq!(dms(45.0833333, 2, d), "45deg 5' 0\"");
    let comma = DisplaySettings {
        decimal_point_is_full_stop: false,
        ..d
    };
    assert_eq!(dms(45.0 + 15.5 / 3600.0, 3, comma), "45deg 0' 15,5\"");
    let sym = DisplaySettings {
        display_symbol: true,
        ..d
    };
    assert_eq!(dms(45.5, 1, sym), "45° 30'");
    let named = DisplaySettings {
        display_abbreviated: false,
        ..d
    };
    assert_eq!(dms(45.5, 1, named), "45degree 30'");
    // The marks stay when units are hidden.
    let s = DisplaySettings {
        degree_display: DegreeDisplay::MinutesAndSeconds,
        ..d
    };
    let hidden = FormatOptions {
        show_units: false,
        ..FormatOptions::default()
    };
    assert_eq!(
        fv(
            45.5f64.to_radians(),
            "deg",
            hidden,
            &s,
            &UnitContext::default()
        ),
        "45deg 30'"
    );
}

#[test]
fn degree_minute_second_non_finite() {
    let d = DisplaySettings::default();
    let s = DisplaySettings {
        degree_display: DegreeDisplay::MinutesAndSeconds,
        ..d
    };
    let at = |v: f64, p: u32| {
        let s = DisplaySettings {
            angular_precision: p,
            ..s
        };
        fv(
            v,
            "deg",
            FormatOptions::default(),
            &s,
            &UnitContext::default(),
        )
    };
    assert_eq!(at(f64::INFINITY, 1), "-2147483648deg -2147483648'");
    assert_eq!(
        at(f64::INFINITY, 2),
        "-2147483648deg -2147483648' -2147483648\""
    );
    assert_eq!(
        at(f64::INFINITY, 3),
        "-2147483648deg -2147483648' -2147483647.an(ind)\""
    );
    assert_eq!(at(f64::NEG_INFINITY, 1), "--2147483648deg -2147483648'");
    assert_eq!(
        at(f64::NAN, 3),
        "-2147483648deg -2147483648' -2147483647.n\""
    );
}

#[test]
fn fractional_layout() {
    let ctx = UnitContext::for_system(UnitSystem::InchOunce);
    let frac = DisplaySettings {
        length_display: FootAndInchDisplay::Fractional,
        ..DisplaySettings::default()
    };
    let o = FormatOptions::default();
    let inch = |v: f64| fv(v * 2.54, "in", o, &frac, &ctx);
    // The inch mark is attached whatever the symbol preference.
    assert_eq!(inch(1.5), "1 1/2\"");
    assert_eq!(inch(0.25), "1/4\"");
    assert_eq!(inch(0.1), "13/128\"");
    assert_eq!(inch(2.0), "2\"");
    assert_eq!(inch(0.0), "0\"");
    assert_eq!(inch(0.003), "0\"");
    assert_eq!(inch(0.004), "1/128\"");
    assert_eq!(inch(5.002), "5\"");
    assert_eq!(inch(-1.5), "-1 1/2\"");
    assert_eq!(inch(-0.25), "- 1/4\"");
    assert_eq!(inch(-0.001), "-0\"");
    assert_eq!(inch(f64::INFINITY), "\"");
    assert_eq!(inch(f64::NAN), "\"");
    assert_eq!(inch(f64::NEG_INFINITY), "-\"");
    let foot = |v: f64, s: &DisplaySettings| fv(v * 30.48, "ft", o, s, &ctx);
    assert_eq!(foot(1.5, &frac), "1 1/2 ft");
    assert_eq!(foot(f64::INFINITY, &frac), " ft");
    assert_eq!(foot(f64::NEG_INFINITY, &frac), "- ft");
    let named = DisplaySettings {
        display_abbreviated: false,
        ..frac
    };
    assert_eq!(foot(1.5, &named), "1 1/2 foot");
    let hidden = FormatOptions {
        show_units: false,
        ..o
    };
    assert_eq!(fv(1.5 * 2.54, "in", hidden, &frac, &ctx), "1 1/2");
    assert_eq!(fv(1.5 * 30.48, "ft", hidden, &frac, &ctx), "1 1/2");
    // Other length units keep the decimal layout.
    assert_eq!(fv(1.5 * 91.44, "yd", o, &frac, &ctx), "1.50 yd");
    assert_eq!(fv(1.0, "mm", o, &frac, &ctx), "10.00 mm");
}

#[test]
fn architectural_layout() {
    let ctx = UnitContext::for_system(UnitSystem::FootPound);
    let hide = DisplaySettings {
        length_display: FootAndInchDisplay::Architectural,
        ..DisplaySettings::default()
    };
    let keep = DisplaySettings {
        hide_trailing_zeros: false,
        ..hide
    };
    let o = FormatOptions::default();
    let arch = |inches: f64, s: &DisplaySettings| fv(inches * 2.54, "in", o, s, &ctx);
    assert_eq!(arch(63.5, &hide), "5'-3 1/2\"");
    assert_eq!(fv(63.5 * 2.54, "ft", o, &hide, &ctx), "5'-3 1/2\"");
    assert_eq!(arch(0.5, &hide), "0'- 1/2\"");
    assert_eq!(arch(0.5, &keep), "0'-0 1/2\"");
    assert_eq!(arch(12.0, &hide), "1'");
    assert_eq!(arch(12.0, &keep), "1'-0\"");
    assert_eq!(arch(-63.5, &hide), "-5'-3 1/2\"");
    assert_eq!(arch(11.999, &hide), "1'");
    assert_eq!(arch(11.999, &keep), "1'-0\"");
    assert_eq!(arch(f64::INFINITY, &hide), "-2147483648'-\"");
    assert_eq!(arch(f64::NAN, &keep), "-2147483648'--2147483648\"");
    assert_eq!(arch(f64::NEG_INFINITY, &hide), "--2147483648'-\"");
    let hidden = FormatOptions {
        show_units: false,
        ..o
    };
    assert_eq!(fv(63.5 * 2.54, "in", hidden, &hide, &ctx), "5'-3 1/2\"");
}

#[test]
fn huge_scientific_thresholds_do_not_overflow() {
    let s = DisplaySettings {
        scientific_notation: true,
        scientific_below_digits: u32::MAX,
        ..DisplaySettings::default()
    };
    assert!(!cw_units::display::uses_scientific(0.5, &s));
    let s = DisplaySettings {
        scientific_below_digits: 2_147_483_648,
        ..s
    };
    assert!(!cw_units::display::uses_scientific(0.5, &s));
}
