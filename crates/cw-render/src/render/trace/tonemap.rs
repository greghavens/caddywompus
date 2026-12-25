//! Tone mapping of the rendered radiance to display values.
//!
//! The renderer uses a camera-curve tone mapper. Radiance `L` is first scaled by the exposure
//! factor `e = 2^EV` and divided by the 18 % grey point, then taken to `log10` and normalised
//! over the curve's range [−2.1525, 1.1638]; a polynomial in that position (clamped to [0, 1])
//! gives the display value. The backdrop and ground shaders turn a display colour back into
//! radiance through a pair of rational cubics fitted to the curve's inverse.
//!
//! The colour-preserving variant caps each channel at 3, tone maps the luminance with the
//! sigmoid `T(x) = a − b / (1 + c·x^d)`, scales the colour by the luminance ratio and applies
//! a 2.2 gamma.
//!
//! Logarithms and powers of two go through the renderer's own fast approximations
//! ([`approx_log2`], [`approx_exp2`]) so that the display values come out the same.

// The curve constants are kept exactly as the curve was published, digit for digit.
#![allow(clippy::excessive_precision)]

use super::vec::V3;

/// Lower end of the curve's log10 range.
pub const LOG_MIN: f64 = -2.152_529_302_052_785_809;
/// Upper end of the curve's log10 range.
pub const LOG_MAX: f64 = 1.163_792_197_947_214_113;
/// Where the inverse switches from its low to its high piece.
pub const LOW_HIGH_BREAK: f32 = 0.9932;
/// The grey point.
pub const SHIFT: f32 = 0.18;

fn rational(x: f32, c: [f32; 8]) -> f32 {
    let [a, t1, t2, t3, d0, d1, d2, d3] = c;
    let x2 = x * x;
    let x3 = x2 * x;
    a * (t1 * x + t2 * x2 + t3 * x3) / (d0 + d1 * x + d2 * x2 + d3 * x3)
}

const LOW: [f32; 8] = [
    0.244_925_773,
    -0.631_960_243,
    -4.251_792_105,
    3.841_721_426,
    -0.005_002_772,
    -0.525_010_335,
    -0.885_018_509,
    1.153_153_531,
];
const HIGH: [f32; 8] = [
    0.514_397_858,
    -0.553_266_341,
    -2.677_674_970,
    2.903_543_727,
    -0.005_057_344,
    -0.804_910_686,
    -1.427_186_761,
    2.068_910_419,
];

/// The inverse curve: display value → normalised log position.
#[must_use]
pub fn reverse_curve(y: f32) -> f32 {
    if y < LOW_HIGH_BREAK {
        rational(y, LOW)
    } else {
        rational(y, HIGH)
    }
}

/// The renderer's fast base-2 logarithm (of `|x|`): the exponent plus a polynomial in the
/// mantissa.
#[must_use]
pub fn approx_log2(x: f32) -> f32 {
    let bits = x.to_bits() & 0x7fff_ffff;
    let m = f32::from_bits(bits & 0x007f_ffff | 0x3f80_0000);
    #[allow(clippy::cast_possible_wrap, clippy::cast_precision_loss)]
    let e = (((bits & 0x7f80_0000) >> 23) as i32 - 127) as f32;
    let p = ((((-0.034_436_006 * m + 0.318_213_37) * m - 1.231_530_3) * m + 2.598_845_2) * m
        - 3.324_199)
        * m
        + 3.115_79;
    p * (m - 1.0) + e
}

/// The renderer's fast power of two (argument clamped to ±127): a polynomial in the fraction
/// times the power of the nearest lower integer.
#[must_use]
pub fn approx_exp2(x: f32) -> f32 {
    let x = x.clamp(-127.0, 127.0);
    #[allow(clippy::cast_possible_truncation)]
    let i = (x - 0.5).round_ties_even() as i32;
    #[allow(clippy::cast_precision_loss)]
    let f = x - i as f32;
    let p = ((((0.001_877_576_7 * f + 0.008_989_34) * f + 0.055_826_318) * f + 0.240_153_61) * f
        + 0.693_153_1)
        * f
        + 0.999_999_94;
    #[allow(clippy::cast_sign_loss)]
    let scale = f32::from_bits(((i + 127).clamp(0, 255) as u32) << 23);
    p * scale
}

/// The camera curve: normalised log position (clamped to [0, 1]) → display value in [0, 1].
#[must_use]
pub fn curve(s: f32) -> f32 {
    let s = s.clamp(0.0, 1.0);
    let s2 = s * s;
    let s4 = s2 * s2;
    let y = (2.907_698_4 - s * 14.690_442) * s2
        + (0.001 - s * 0.145_852_54)
        + (35.017_517 - s * 25.128_168) * s4
        + s4 * s4 * 3.041_410_7;
    y.clamp(0.0, 1.0)
}

/// The tone mapper's settings.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ToneMap {
    /// Exposure value: radiance is multiplied by `2^ev`.
    pub ev: f32,
    /// The colour-preserving variant.
    pub color_preserving: bool,
}

/// The sigmoid of the colour-preserving variant.
#[must_use]
pub fn sigmoid(x: f32) -> f32 {
    const A: f32 = 1.0592;
    const B: f32 = 1.0631;
    const C: f32 = 4.5805;
    const D: f32 = 1.5823;
    A - B / (1.0 + C * x.max(0.0).powf(D))
}

/// The inverse of [`sigmoid`] (input clamped to [0, 1]).
#[must_use]
pub fn sigmoid_inverse(y: f32) -> f32 {
    const A: f32 = 1.0592;
    const B: f32 = 1.0631;
    const C: f32 = 4.5805;
    const D: f32 = 1.5823;
    let y = y.clamp(0.0, 1.0);
    ((B / (A - y) - 1.0) / C).max(0.0).powf(1.0 / D)
}

/// The radiance a scene writer stores for an 8-bit display colour (the ground's solid
/// colour): the colour-preserving reverse tone mapping at exposure `ev`, whatever tone mapper
/// the render uses. A luminance below 1e-4 gives black.
#[must_use]
pub fn display_to_scene_radiance(rgb: [u8; 3], ev: f32) -> V3 {
    let c = V3::new(f32::from(rgb[0]), f32::from(rgb[1]), f32::from(rgb[2]))
        .map(|v| (v / 255.0).clamp(0.0, 1.0).powf(2.2));
    let lum = 0.2126 * c.x + 0.7152 * c.y + 0.0722 * c.z;
    if lum < 1.0e-4 {
        return V3::ZERO;
    }
    c * (sigmoid_inverse(lum.min(1.0)) / (lum * ev.exp2()))
}

impl ToneMap {
    /// The exposure factor.
    #[must_use]
    pub fn factor(&self) -> f32 {
        approx_exp2(self.ev)
    }

    /// Radiance → display value (each channel in [0, 1]).
    #[must_use]
    pub fn apply(&self, l: V3) -> V3 {
        let e = self.factor();
        if self.color_preserving {
            // Each channel at most 3, the sigmoid on the luminance, the channels scaled by its
            // ratio, then gamma 2.2.
            let c = (l * e).map(|v| v.min(3.0));
            let lum = 0.2126 * c.x + 0.7152 * c.y + 0.0722 * c.z;
            let y = (1.0592 - 1.0631 / (approx_exp2(approx_log2(lum) * 1.5823) * 4.5805 + 1.0))
                .clamp(0.0, 1.0);
            let k = y / (lum + f32::EPSILON);
            return (c * k).map(|v| approx_exp2(approx_log2(v.clamp(0.0, 1.0)) * (1.0 / 2.2)));
        }
        // The constants as the renderer has them: 1 / grey, log10 2, −(low end), 1 / range.
        l.map(|v| {
            let x = v * e * 5.555_555_3;
            if x <= 0.0 {
                return 0.0;
            }
            #[allow(clippy::approx_constant)]
            curve((approx_log2(x) * 0.301_03 + 2.152_529_2) * 0.301_538_94)
        })
    }

    /// Display value → the radiance [`apply`](Self::apply) maps to it, to within a few parts
    /// in a million (each channel found by bisection over its logarithm; the
    /// colour-preserving variant uses its analytic reverse). Values at or below the curve's
    /// floor give 0, values at or above 1 the curve's white point. The renderer composites
    /// the solid background and the matte ground in display space; this turns the composite
    /// back into radiance for the denoiser and the final tone mapping.
    #[must_use]
    pub fn inverse(&self, display: V3) -> V3 {
        if self.color_preserving {
            return self.reverse(display);
        }
        let plain = ToneMap {
            ev: self.ev,
            color_preserving: false,
        };
        let channel = |y: f32| {
            let one = |v: f32| plain.apply(V3::splat(v)).x;
            if y <= curve(0.0) {
                return 0.0;
            }
            // The curve saturates at 1 from the top of its range: the lowest radiance there.
            #[allow(clippy::cast_possible_truncation)]
            let white = 10f32.powf(LOG_MAX as f32) * SHIFT / self.factor();
            let y = y.min(one(white));
            let (mut lo, mut hi) = ((white * 1.0e-6).log2(), white.log2());
            for _ in 0..48 {
                let mid = 0.5 * (lo + hi);
                if one(mid.exp2()) < y {
                    lo = mid;
                } else {
                    hi = mid;
                }
            }
            (0.5 * (lo + hi)).exp2()
        };
        display.map(channel)
    }

    /// Display value → the radiance that maps to it (the backdrop and ground shaders'
    /// reverse tone mapping).
    #[must_use]
    pub fn reverse(&self, display: V3) -> V3 {
        let e = self.factor();
        if self.color_preserving {
            let c = display.map(|v| v.max(0.0).powf(2.2));
            let lum = 0.2126 * c.x + 0.7152 * c.y + 0.0722 * c.z;
            let c = if lum > 0.001 {
                c * (sigmoid_inverse(lum) / lum)
            } else {
                c
            };
            return c / e;
        }
        #[allow(clippy::cast_possible_truncation)]
        let span = (LOG_MAX - LOG_MIN) as f32;
        #[allow(clippy::cast_possible_truncation)]
        let lo = LOG_MIN as f32;
        display.map(|y| {
            let s = reverse_curve(y).clamp(0.0, 1.0);
            10f32.powf(s * span + lo) / e * SHIFT
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fast_log_and_power_are_close() {
        for x in [1.0e-6f32, 0.18, 1.0, 3.7, 1234.5] {
            assert!((approx_log2(x) - x.log2()).abs() < 2.0e-4, "{x}");
        }
        for x in [-20.0f32, -9.0, -0.3, 0.0, 0.7, 12.0] {
            assert!((approx_exp2(x) / x.exp2() - 1.0).abs() < 1.0e-4, "{x}");
        }
    }

    #[test]
    fn reverse_curve_fits_the_curve() {
        // The shaders' reverse is a fit: within 1.5% of the display range.
        for y in [0.05f32, 0.2, 0.5, 0.698, 0.9, 0.99] {
            let s = reverse_curve(y);
            assert!((curve(s) - y).abs() < 0.015, "{y}: {}", curve(s));
        }
        assert!((curve(0.0) - 0.001).abs() < 1.0e-7);
        assert_eq!(curve(2.0), 1.0);
    }

    #[test]
    fn inverse_undoes_the_tone_mapping() {
        for color_preserving in [false, true] {
            for ev in [-8.974f32, -13.474, 0.0] {
                let tm = ToneMap {
                    ev,
                    color_preserving,
                };
                for c in [
                    [40u8, 90, 200],
                    [178, 178, 178],
                    [230, 30, 30],
                    [3, 250, 128],
                ] {
                    let d = V3::new(
                        f32::from(c[0]) / 255.0,
                        f32::from(c[1]) / 255.0,
                        f32::from(c[2]) / 255.0,
                    );
                    let back = tm.apply(tm.inverse(d));
                    assert!(
                        (back - d).max_component().abs() < 0.5 / 255.0
                            && (d - back).max_component() < 0.5 / 255.0,
                        "{c:?} at {ev} ({color_preserving}): {:?}",
                        back * 255.0
                    );
                }
            }
        }
    }

    #[test]
    fn written_ground_colour_shows_as_its_grey() {
        // The ground radiance a scene writer stores for grey 178 at exposure −8.974 shows as
        // 178 (as the far ground does in the renderer's image).
        let tm = ToneMap {
            ev: -8.974,
            color_preserving: false,
        };
        let l = display_to_scene_radiance([178; 3], -8.974);
        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
        let byte = (tm.apply(l).x * 255.0 + 0.5) as u8;
        assert_eq!(byte, 178);
    }

    #[test]
    fn scene_radiance_of_a_display_grey() {
        // Grey 178 at exposures −8.974 and −9.0.
        let a = display_to_scene_radiance([178; 3], -8.974);
        let b = display_to_scene_radiance([178; 3], -9.0);
        assert!((a.x / 160.926_45 - 1.0).abs() < 1.0e-5, "{a:?}");
        assert!((b.y / 163.852_94 - 1.0).abs() < 1.0e-5, "{b:?}");
        assert_eq!(display_to_scene_radiance([0; 3], 0.0), V3::ZERO);
    }

    #[test]
    fn sigmoid_inverse_is_inverse() {
        for x in [0.2f32, 0.7, 1.5] {
            let y = sigmoid(x);
            if y <= 1.0 {
                assert!((sigmoid_inverse(y) - x).abs() < 1.0e-3, "{x}");
            }
        }
    }
}
