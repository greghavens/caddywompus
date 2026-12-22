//! The colour a photometric light emits, as the renderer receives it.
//!
//! In RGB mode the stored colour is used as is. In kelvin mode the temperature comes from
//! the lamp preset (or the stored temperature for the custom preset), is optionally dimmed
//! by the incandescent colour shift, and is converted to linear RGB through the black-body
//! spectrum integrated against the renderer's colour-matching table, normalised to
//! unit luminance, transformed to linear sRGB/Rec.709 (D65) and encoded with the sRGB
//! transfer curve in single precision. This colour is internal: the API getters return the
//! stored preset, temperature and shift, not this result.

/// Second radiation constant `c2` in nm·K.
pub const C2_NM_K: f64 = 14_387_751.358_740_89;

/// Temperature used in place of exactly 0 K.
pub const ZERO_KELVIN_REPLACEMENT: f64 = 6500.0;

/// Exponent of the incandescent dimming shift.
pub const DIMMING_EXPONENT: f64 = 0.42;

/// The renderer's colour-matching table, 380..780 nm in 10 nm steps: (x̄, ȳ, z̄, λ in nm).
/// Close to the CIE 1931 2° observer, but with its own values (the z̄ column carries a
/// 1e-9 offset and the red tail differs), so it is kept exactly as the renderer has it.
pub const COLOUR_MATCHING: [[f64; 4]; 41] = [
    [0.001368, 3.9e-05, 0.006450001, 380.0],
    [0.004243, 0.00012, 0.02005001, 390.0],
    [0.01431, 0.000396, 0.06785001, 400.0],
    [0.04351, 0.00121, 0.2074, 410.0],
    [0.13438, 0.004, 0.6456, 420.0],
    [0.2839, 0.0116, 1.3856, 430.0],
    [0.34828, 0.023, 1.74706, 440.0],
    [0.3362, 0.038, 1.77211, 450.0],
    [0.2908, 0.06, 1.6692, 460.0],
    [0.19536, 0.09098, 1.28764, 470.0],
    [0.09564, 0.13902, 0.8129501, 480.0],
    [0.03201, 0.20802, 0.46518, 490.0],
    [0.0049, 0.323, 0.272, 500.0],
    [0.0093, 0.503, 0.1582, 510.0],
    [0.06327, 0.71, 0.07824999, 520.0],
    [0.1655, 0.862, 0.04216, 530.0],
    [0.2904, 0.954, 0.0203, 540.0],
    [0.4334499, 0.9949501, 0.008749999, 550.0],
    [0.5945, 0.995, 0.0039, 560.0],
    [0.7621, 0.952, 0.0021, 570.0],
    [0.9163, 0.87, 0.001650001, 580.0],
    [1.0263, 0.757, 0.0011, 590.0],
    [1.0622, 0.631, 0.0008, 600.0],
    [1.0026, 0.503, 0.00034, 610.0],
    [0.8544499, 0.381, 0.00019, 620.0],
    [0.6424, 0.265, 4.999999e-05, 630.0],
    [0.4479, 0.175, 2e-05, 640.0],
    [0.2835, 0.107, 0.0, 650.0],
    [0.1649, 0.061, 0.0, 660.0],
    [0.0874, 0.032, 0.0, 670.0],
    [0.04677, 0.017, 0.0, 680.0],
    [0.0227, 0.00821, 0.0, 690.0],
    [0.01135916, 0.004102, 0.0, 700.0],
    [0.005790346, 0.002091, 0.0, 710.0],
    [0.002899327, 0.001047, 0.0, 720.0],
    [0.001439971, 0.00052, 0.0, 730.0],
    [0.0006900786, 0.0002492, 0.0, 740.0],
    [0.0003323011, 0.00012, 0.0, 750.0],
    [0.0001661505, 6e-05, 0.0, 760.0],
    [8.307527e-05, 3e-05, 0.0, 770.0],
    [4.150994e-05, 1.499e-05, 0.0, 780.0],
];

/// First radiation constant used in the spectral radiance.
pub const C1: f64 = 119.104_275_908_663_44;

/// XYZ → linear RGB (sRGB/Rec.709 primaries, D65), single precision.
pub const XYZ_TO_RGB: [[f32; 3]; 3] = [
    [3.240_479, -1.537_15, -0.498_535],
    [-0.969_256, 1.875_992, 0.041_556],
    [0.055_648, -0.204_043, 1.057_311],
];

/// Lamp temperature (K) of each colour preset 1..20; index 0 is unused (custom).
pub const PRESET_KELVIN: [f64; 21] = [
    0.0, 2800.0, 3200.0, 4200.0, 2800.0, 2940.0, 4230.0, 3450.0, 6430.0, 4150.0, 3000.0, 4200.0,
    3200.0, 4000.0, 6000.0, 3900.0, 6000.0, 2100.0, 1800.0, 6500.0, 5000.0,
];

/// Planck's spectral radiance at a table wavelength, as the renderer computes it:
/// `(r⁵·c1) / (exp(r·c2·(1/T)) − 1)` with `r = 1/λ`.
fn radiance(lambda: f64, inv_t: f64) -> f64 {
    let r = 1.0 / lambda;
    (r * r * r * r * r * C1) / ((r * C2_NM_K * inv_t).exp() - 1.0)
}

/// Black-body XYZ of a temperature (0 K reads as 6500 K): the radiance weighted by the
/// colour-matching table with the trapezoidal rule (end rows halved), summed in the
/// renderer's order: rows 1..39 three at a time, x and y as `((a + acc) + b) + c`, z as
/// `((c + b) + a) + acc`.
#[must_use]
pub fn black_body_xyz(kelvin: f64) -> [f64; 3] {
    let t = if kelvin == 0.0 {
        ZERO_KELVIN_REPLACEMENT
    } else {
        kelvin
    };
    let inv_t = 1.0 / t;
    let first = &COLOUR_MATCHING[0];
    let half = radiance(first[3], inv_t) * 0.5;
    let (mut x, mut y, mut z) = (half * first[0], half * first[1], half * first[2]);
    for rows in COLOUR_MATCHING[1..40].chunks_exact(3) {
        let [a, b, c] = [&rows[0], &rows[1], &rows[2]];
        let (ra, rb, rc) = (
            radiance(a[3], inv_t),
            radiance(b[3], inv_t),
            radiance(c[3], inv_t),
        );
        z = rc * c[2] + rb * b[2] + ra * a[2] + z;
        x = ra * a[0] + x + rb * b[0] + rc * c[0];
        y = ra * a[1] + y + rb * b[1] + rc * c[1];
    }
    let last = &COLOUR_MATCHING[40];
    let half = radiance(last[3], inv_t) * 0.5;
    [half * last[0] + x, half * last[1] + y, half * last[2] + z]
}

/// Linear RGB of a temperature at intensity `intensity` (0 means 1): XYZ normalised so the
/// luminance is the intensity (each component computed as `(X·I)/Y`, also the middle one,
/// so a zero or non-finite Y gives NaN), transformed to linear RGB, components below 1e-6
/// raised to 1e-6, stored as floats. No clamp to 1.
#[must_use]
pub fn kelvin_to_linear_rgb(kelvin: f64, intensity: f64) -> [f32; 3] {
    let t = if kelvin == 0.0 {
        ZERO_KELVIN_REPLACEMENT
    } else {
        kelvin
    };
    let i = if intensity == 0.0 { 1.0 } else { intensity };
    let [x, y, z] = black_body_xyz(t);
    let n = [(x * i) / y, (y * i) / y, (z * i) / y];
    let mut out = [0.0f32; 3];
    for (r, row) in XYZ_TO_RGB.iter().enumerate() {
        let v = f64::from(row[0]) * n[0] + f64::from(row[1]) * n[1] + f64::from(row[2]) * n[2];
        let v = if v < 1e-6 { 1e-6 } else { v };
        out[r] = v as f32;
    }
    out
}

/// The sRGB transfer curve in single precision: `x > 0.0031308` → `1.055·x^(1/2.4) − 0.055`,
/// otherwise (including the threshold itself and NaN) `12.92·x`.
#[must_use]
pub fn srgb_encode(x: f32) -> f32 {
    if x > 0.003_130_8 {
        1.055 * x.powf(0.416_666_66) - 0.055
    } else {
        12.92 * x
    }
}

/// The inputs of the computed colour of a photometric light.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PhotometricColorInputs {
    /// Colour unit: 1 = RGB mode, anything else = kelvin mode.
    pub color_unit: i32,
    /// The stored RGB colour (RGB mode).
    pub rgb: [f32; 3],
    /// Colour preset (0 = custom).
    pub preset: i32,
    /// Stored temperature (K).
    pub temperature: f64,
    /// Colour shift (1 = incandescent dimming).
    pub color_shift: i32,
    /// The light's multiplier.
    pub multiplier: f64,
}

/// The temperature the kelvin path uses: preset 1..20 from the table, otherwise the stored
/// temperature; with the incandescent shift and a multiplier below 1, scaled by
/// `multiplier^0.42`.
#[must_use]
pub fn effective_temperature(c: &PhotometricColorInputs) -> f64 {
    let mut t = if (1..=20).contains(&c.preset) {
        PRESET_KELVIN[c.preset as usize]
    } else {
        c.temperature
    };
    if c.color_shift == 1 && c.multiplier < 1.0 {
        t *= c.multiplier.powf(DIMMING_EXPONENT);
    }
    t
}

/// The computed emission colour (RGBA, alpha 1): the stored RGB in RGB mode, otherwise the
/// sRGB-encoded black-body colour of [`effective_temperature`].
#[must_use]
pub fn computed_light_color(c: &PhotometricColorInputs) -> [f32; 4] {
    if c.color_unit == 1 {
        return [c.rgb[0], c.rgb[1], c.rgb[2], 1.0];
    }
    let lin = kelvin_to_linear_rgb(effective_temperature(c), 1.0);
    [
        srgb_encode(lin[0]),
        srgb_encode(lin[1]),
        srgb_encode(lin[2]),
        1.0,
    ]
}

#[cfg(test)]
mod tests {
    use super::*;

    fn kelvin(preset: i32, temperature: f64) -> PhotometricColorInputs {
        PhotometricColorInputs {
            color_unit: 0,
            rgb: [0.0; 3],
            preset,
            temperature,
            color_shift: 0,
            multiplier: 1500.0,
        }
    }

    #[test]
    fn d65_is_close_to_white() {
        // 6500 K black body is near the D65 white point: roughly equal channels.
        let c = computed_light_color(&kelvin(19, 0.0));
        for ch in &c[..3] {
            assert!((ch - c[1]).abs() < 0.08, "{c:?}");
        }
    }

    #[test]
    fn warm_light_is_red_heavy_and_unclamped() {
        let lin = kelvin_to_linear_rgb(1800.0, 1.0);
        assert!(lin[0] > lin[1] && lin[1] > lin[2]);
        assert!(lin[0] > 1.0);
        assert!(lin[2] >= 1e-6);
    }

    #[test]
    fn luminance_is_normalised_to_the_intensity() {
        let [x, y, z] = black_body_xyz(4000.0);
        assert!(x > 0.0 && y > 0.0 && z > 0.0);
        let lin = kelvin_to_linear_rgb(4000.0, 1.0);
        // Y of the linear RGB is 1 (Rec.709 luminance weights).
        let yy =
            0.2126 * f64::from(lin[0]) + 0.7152 * f64::from(lin[1]) + 0.0722 * f64::from(lin[2]);
        assert!((yy - 1.0).abs() < 2e-3, "{yy}");
    }

    #[test]
    fn zero_kelvin_reads_as_6500() {
        assert_eq!(
            kelvin_to_linear_rgb(0.0, 1.0),
            kelvin_to_linear_rgb(6500.0, 1.0)
        );
        assert_eq!(
            kelvin_to_linear_rgb(6500.0, 0.0),
            kelvin_to_linear_rgb(6500.0, 1.0)
        );
    }

    #[test]
    fn very_low_temperature_underflows_to_nan() {
        let lin = kelvin_to_linear_rgb(1.0, 1.0);
        assert!(lin.iter().all(|v| v.is_nan()));
        // NaN passes the sRGB curve's linear branch.
        assert!(srgb_encode(f32::NAN).is_nan());
    }

    #[test]
    fn presets_and_dimming() {
        assert_eq!(effective_temperature(&kelvin(18, 9999.0)), 1800.0);
        assert_eq!(effective_temperature(&kelvin(0, 4321.0)), 4321.0);
        assert_eq!(effective_temperature(&kelvin(21, 4321.0)), 4321.0);
        let mut dim = kelvin(0, 3000.0);
        dim.color_shift = 1;
        dim.multiplier = 0.5;
        assert!((effective_temperature(&dim) - 3000.0 * 0.5f64.powf(0.42)).abs() < 1e-9);
        dim.multiplier = 1.0;
        assert_eq!(effective_temperature(&dim), 3000.0);
    }

    #[test]
    fn rgb_mode_passes_the_stored_colour() {
        let mut c = kelvin(0, 0.0);
        c.color_unit = 1;
        c.rgb = [0.2, 0.4, 0.6];
        assert_eq!(computed_light_color(&c), [0.2, 0.4, 0.6, 1.0]);
    }

    #[test]
    fn srgb_branches() {
        assert_eq!(srgb_encode(0.003_130_8), 12.92 * 0.003_130_8);
        assert!((srgb_encode(1.0) - 1.0).abs() < 1e-6);
        assert_eq!(srgb_encode(0.0), 0.0);
    }

    #[test]
    fn colour_matching_table_and_matrix_are_the_renderers() {
        assert_eq!(COLOUR_MATCHING[0], [0.001368, 3.9e-05, 0.006450001, 380.0]);
        assert_eq!(COLOUR_MATCHING[40], [4.150994e-05, 1.499e-05, 0.0, 780.0]);
        for (i, row) in COLOUR_MATCHING.iter().enumerate() {
            assert_eq!(row[3], 380.0 + 10.0 * i as f64);
        }
        let bits: Vec<u32> = XYZ_TO_RGB.iter().flatten().map(|v| v.to_bits()).collect();
        assert_eq!(
            bits,
            [
                0x404f_6402,
                0xbfc4_c155,
                0xbeff_3ffb,
                0xbf78_2129,
                0x3ff0_2081,
                0x3d2a_36a0,
                0x3d63_ef28,
                0xbe50_f0a6,
                0x3f87_55f8,
            ]
        );
    }
}
