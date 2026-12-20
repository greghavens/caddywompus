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
    assert_eq!(default_length_units(&ctx, &abbr), "in");
    let named = DisplaySettings {
        display_abbreviated: false,
        ..abbr
    };
    assert_eq!(default_length_units(&ctx, &named), "inch");
    let sym = DisplaySettings {
        display_symbol: true,
        ..abbr
    };
    assert_eq!(default_length_units(&ctx, &sym), "\"");
    let mm = UnitContext::for_system(UnitSystem::MillimeterGram);
    assert_eq!(default_length_units(&mm, &abbr), "mm");
    assert_eq!(default_length_units(&mm, &named), "millimeter");
    assert_eq!(default_length_units(&mm, &sym), "mm");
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
    format_internal_value(2.54, "in", true, &user, &ctx, &mut out).unwrap();
    assert_eq!(out, "1.000 in");
    out.clear();
    format_internal_value(2.54, "in", false, &user, &ctx, &mut out).unwrap();
    assert_eq!(out, "1.000");
    out.clear();
    assert!(format_internal_value(2.54, "zz", true, &user, &ctx, &mut out).is_err());
}

#[test]
#[ignore = "needs differential confirmation"]
fn format_internal_value_precision_matches_fusion() {
    // Record formatInternalValue(2.54, "in"), (2.54, "mm") and (2.54) in a millimetre design,
    // with and without units, and compare with the fixed precision used here.
    let ctx = UnitContext::for_system(UnitSystem::MillimeterGram);
    let mut out = String::new();
    format_internal_value(
        2.54,
        "DefaultDistance",
        true,
        &DisplaySettings::default(),
        &ctx,
        &mut out,
    )
    .unwrap();
    assert_eq!(out, "25.400 mm");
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
    // Compare formatValue of 45.504166 deg with the minutes-and-seconds preference (spacing,
    // marks, seconds precision) against Fusion.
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
    // Compare the fractional and architectural displays (denominator per precision, spacing,
    // dash between feet and inches) against Fusion's formatValue.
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
    // Read the Unit and Value Display preferences of a fresh profile and compare.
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
