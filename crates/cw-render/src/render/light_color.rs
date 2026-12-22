//! The colour a photometric light emits, as the renderer receives it.
//!
//! In RGB mode the stored colour is used as is. In kelvin mode the temperature comes from
//! the lamp preset (or the stored temperature for the custom preset), is optionally dimmed
//! by the incandescent colour shift, and is converted to linear RGB through the black-body
//! spectrum integrated against the CIE 1931 2° colour-matching functions, normalised to
//! unit luminance, transformed to linear sRGB/Rec.709 (D65) and encoded with the sRGB
//! transfer curve in single precision. This colour is internal: the API getters return the
//! stored preset, temperature and shift, not this result.

/// Second radiation constant `c2` in nm·K.
pub const C2_NM_K: f64 = 14_387_751.358_740_89;

/// Temperature used in place of exactly 0 K.
pub const ZERO_KELVIN_REPLACEMENT: f64 = 6500.0;

/// Exponent of the incandescent dimming shift.
pub const DIMMING_EXPONENT: f64 = 0.42;

/// CIE 1931 2° standard observer colour-matching functions, 380..780 nm in 10 nm steps
/// (x̄, ȳ, z̄).
pub const CIE_1931_2DEG: [[f64; 3]; 41] = [
    [0.001368, 0.000039, 0.006450],
    [0.004243, 0.000120, 0.020050],
    [0.014310, 0.000396, 0.067850],
    [0.043510, 0.001210, 0.207400],
    [0.134380, 0.004000, 0.645600],
    [0.283900, 0.011600, 1.385600],
    [0.348280, 0.023000, 1.747060],
    [0.336200, 0.038000, 1.772110],
    [0.290800, 0.060000, 1.669200],
    [0.195360, 0.090980, 1.287640],
    [0.095640, 0.139020, 0.812950],
    [0.032010, 0.208020, 0.465180],
    [0.004900, 0.323000, 0.272000],
    [0.009300, 0.503000, 0.158200],
    [0.063270, 0.710000, 0.078250],
    [0.165500, 0.862000, 0.042160],
    [0.290400, 0.954000, 0.020300],
    [0.433450, 0.994950, 0.008750],
    [0.594500, 0.995000, 0.003900],
    [0.762100, 0.952000, 0.002100],
    [0.916300, 0.870000, 0.001650],
    [1.026300, 0.757000, 0.001100],
    [1.062200, 0.631000, 0.000800],
    [1.002600, 0.503000, 0.000340],
    [0.854450, 0.381000, 0.000190],
    [0.642400, 0.265000, 0.000050],
    [0.447900, 0.175000, 0.000020],
    [0.283500, 0.107000, 0.000000],
    [0.164900, 0.061000, 0.000000],
    [0.087400, 0.032000, 0.000000],
    [0.046770, 0.017000, 0.000000],
    [0.022700, 0.008210, 0.000000],
    [0.011359, 0.004102, 0.000000],
    [0.005790, 0.002091, 0.000000],
    [0.002899, 0.001047, 0.000000],
    [0.001440, 0.000520, 0.000000],
    [0.000690, 0.000249, 0.000000],
    [0.000332, 0.000120, 0.000000],
    [0.000166, 0.000060, 0.000000],
    [0.000083, 0.000030, 0.000000],
    [0.000042, 0.000015, 0.000000],
];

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

/// Black-body XYZ of a temperature: Planck's spectral radiance λ⁻⁵ / (exp(c2/(λT)) − 1)
/// (λ in nm, the first radiation constant omitted because it cancels) weighted by the CIE
/// table with the trapezoidal rule (end samples halved, step factor omitted).
#[must_use]
pub fn black_body_xyz(kelvin: f64) -> [f64; 3] {
    let mut xyz = [0.0f64; 3];
    for (i, cmf) in CIE_1931_2DEG.iter().enumerate() {
        let lambda = 380.0 + 10.0 * i as f64;
        let radiance = lambda.powi(-5) / ((C2_NM_K / (lambda * kelvin)).exp() - 1.0);
        let w = if i == 0 || i == CIE_1931_2DEG.len() - 1 {
            0.5
        } else {
            1.0
        };
        for c in 0..3 {
            xyz[c] += w * radiance * cmf[c];
        }
    }
    xyz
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
    #[ignore = "needs differential confirmation"]
    fn colour_matching_table_matches_the_shipped_constants() {
        // U-RND-REN-CIE: the table above is the standard CIE 1931 2° table at 10 nm; the
        // original reads its own copy. Pins the current values of two samples until a
        // capture confirms the shipped constants bit for bit.
        assert_eq!(CIE_1931_2DEG[0], [0.001368, 0.000039, 0.006450]);
        assert_eq!(CIE_1931_2DEG[40], [0.000042, 0.000015, 0.0]);
    }
}
