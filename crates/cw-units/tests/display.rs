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
    assert_eq!(fv(1.25, "cm", opts, &s, &ctx), "1.250");
    assert_eq!(
        fv(-0.0001, "cm", FormatOptions::default(), &s, &ctx),
        "0.000 cm"
    );
    assert_eq!(
        fv(-1.0, "cm", FormatOptions::default(), &s, &ctx),
        "-1.000 cm"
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
    assert_eq!(
        fv(0.5, "cm", FormatOptions::default(), &s, &ctx),
        "0,500 cm"
    );
    let s = DisplaySettings {
        hide_leading_zeros: true,
        ..DisplaySettings::default()
    };
    assert_eq!(fv(0.5, "cm", FormatOptions::default(), &s, &ctx), ".500 cm");
    assert_eq!(
        fv(-0.5, "cm", FormatOptions::default(), &s, &ctx),
        "-.500 cm"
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
    assert_eq!(
        fv(2.0, "internalUnits", FormatOptions::default(), &s, &ctx),
        "2.000"
    );
    assert_eq!(
        fv(100.0, "m/s", FormatOptions::default(), &s, &ctx),
        "1.000 m / s"
    );
    let named = DisplaySettings {
        display_abbreviated: false,
        ..s
    };
    assert_eq!(
        fv(100.0, "m/s", FormatOptions::default(), &named, &ctx),
        "1.000 meter / second"
    );
}

#[test]
fn format_internal_value_ignores_precision_preferences() {
    let ctx = UnitContext::for_system(UnitSystem::InchOunce);
    let user = DisplaySettings {
        general_precision: 6,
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
    // Confirmed: formatInternalValue forces the general precision (7) with trailing zeros hidden
    // and keeps the angular precision; in this crate the call replaces only the
    // general-precision and trailing-zeros settings (recorded in the registry).
    // formatInternalValue(0.5, "deg") with angular precision 1 gives "28.6 deg"; a forced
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
    assert_eq!(fv(1.0, "cm", opts, &s, &ctx), "1.000 cm");
    assert_eq!(
        fv(core::f64::consts::FRAC_PI_4, "deg", opts, &s, &ctx),
        "45.0 deg"
    );
}

#[test]
fn explicit_precision_on_angles_matches_fusion() {
    // Confirmed: formatValue keeps the angular precision; in this crate the explicit precision
    // replaces only the general precision of the display settings (recorded in the registry), and an explicit
    // precision does not reach angles. Recorded proof: formatValue of pi/4 "deg" with general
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
fn non_finite_values_skip_special_layouts() {
    let ctx = UnitContext::for_system(UnitSystem::InchOunce);
    let frac = DisplaySettings {
        length_display: FootAndInchDisplay::Fractional,
        ..DisplaySettings::default()
    };
    assert_eq!(
        fv(f64::INFINITY, "in", FormatOptions::default(), &frac, &ctx),
        "inf in"
    );
    let arch = DisplaySettings {
        length_display: FootAndInchDisplay::Architectural,
        ..DisplaySettings::default()
    };
    assert_eq!(
        fv(f64::NAN, "in", FormatOptions::default(), &arch, &ctx),
        "NaN in"
    );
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
fn degree_minute_second_display() {
    let ctx = UnitContext::default();
    let s = DisplaySettings {
        degree_display: DegreeDisplay::MinutesAndSeconds,
        ..DisplaySettings::default()
    };
    let v = (45.0 + 30.0 / 60.0 + 15.0 / 3600.0_f64).to_radians();
    assert_eq!(
        fv(v, "deg", FormatOptions::default(), &s, &ctx),
        "45° 30' 15.0\""
    );
}

#[test]
#[ignore = "needs differential confirmation"]
fn degree_minute_second_layout_matches_fusion() {
    // The formatter roles are confirmed, but the exact rounding and the degree-minute-second,
    // fractional and architectural denominators remain an open question in the decoded
    // reference. Compare
    // formatValue of 45.504166 deg with the minutes-and-seconds preference (spacing, marks,
    // seconds precision) against Fusion.
    let ctx = UnitContext::default();
    let s = DisplaySettings {
        degree_display: DegreeDisplay::MinutesAndSeconds,
        ..DisplaySettings::default()
    };
    assert_eq!(
        fv(
            45.5_f64.to_radians(),
            "deg",
            FormatOptions::default(),
            &s,
            &ctx
        ),
        "45° 30' 0.0\""
    );
}

#[test]
fn foot_and_inch_displays() {
    let ctx = UnitContext::for_system(UnitSystem::InchOunce);
    let frac = DisplaySettings {
        length_display: FootAndInchDisplay::Fractional,
        ..DisplaySettings::default()
    };
    // precision 3 -> eighths
    assert_eq!(
        fv(1.5 * 2.54, "in", FormatOptions::default(), &frac, &ctx),
        "1 1/2 in"
    );
    assert_eq!(
        fv(0.25 * 2.54, "in", FormatOptions::default(), &frac, &ctx),
        "1/4 in"
    );
    let arch = DisplaySettings {
        length_display: FootAndInchDisplay::Architectural,
        ..DisplaySettings::default()
    };
    assert_eq!(
        fv(63.5 * 2.54, "in", FormatOptions::default(), &arch, &ctx),
        "5' 3 1/2\""
    );
    // millimetres are not affected
    assert_eq!(
        fv(1.0, "mm", FormatOptions::default(), &arch, &ctx),
        "10.000 mm"
    );
}

#[test]
#[ignore = "needs differential confirmation"]
fn fractional_and_architectural_layout_matches_fusion() {
    // The formatter roles are confirmed, but the exact rounding and the fractional and
    // architectural denominators remain an open question in the decoded reference. Compare the fractional and
    // architectural displays (denominator per precision, spacing, dash between feet and inches)
    // against Fusion's formatValue.
    let ctx = UnitContext::for_system(UnitSystem::FootPound);
    let arch = DisplaySettings {
        length_display: FootAndInchDisplay::Architectural,
        ..DisplaySettings::default()
    };
    assert_eq!(
        fv(63.5 * 2.54, "ft", FormatOptions::default(), &arch, &ctx),
        "5' 3 1/2\""
    );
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
        "123.000 cm"
    );
}

#[test]
#[ignore = "needs differential confirmation"]
fn scientific_layout_matches_fusion() {
    // The threshold fields are confirmed, but the units-manager scientific display is a
    // different engine from the decoded number formatter, and its layout was never recorded.
    // Compare thresholds (whole digits above, zero decimals below) and the mantissa/exponent
    // layout of scientific display against Fusion.
    let ctx = UnitContext::default();
    let s = DisplaySettings {
        scientific_notation: true,
        ..DisplaySettings::default()
    };
    assert_eq!(
        fv(1234567.0, "cm", FormatOptions::default(), &s, &ctx),
        "1.235E+06 cm"
    );
}

#[test]
#[ignore = "needs differential confirmation"]
fn default_display_preferences_match_fusion() {
    // The settings fields and the 0..9 precision range are confirmed (recorded in the
    // registry), but no default values are recorded anywhere: the reference's defaults are an open question. Read the Unit and Value
    // Display preferences of a fresh profile and compare.
    let d = DisplaySettings::default();
    assert_eq!(
        (
            d.general_precision,
            d.angular_precision,
            d.minimum_precision
        ),
        (3, 1, 0)
    );
}
