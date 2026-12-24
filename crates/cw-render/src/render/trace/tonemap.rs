//! Tone mapping of the rendered radiance to display values.
//!
//! The renderer uses a camera-curve tone mapper. Radiance `L` is first scaled by the exposure
//! factor `e = 2^EV` and divided by the 18 % grey point, then taken to `log10` and normalised
//! over the curve's range [−2.1525, 1.1638]; the curve maps that position to the display value.
//! The curve is given by its inverse, a pair of rational cubics that the backdrop and ground
//! shaders also use to turn a display colour back into radiance (so a solid background shows
//! exactly the colour asked for). The forward curve is that inverse inverted numerically.
//!
//! The colour-preserving variant tone maps the luminance with the sigmoid
//! `T(x) = a − b / (1 + c·x^d)` and scales the colour by the luminance ratio, then applies a
//! 2.2 gamma.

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

/// The forward curve: normalised log position (clamped to [0, 1]) → display value in [0, 1].
#[must_use]
pub fn curve(s: f32) -> f32 {
    // The inverse rises from 0 at y = 0 to about 1.001 at y = 1.
    if s <= 0.0 {
        return 0.0;
    }
    if s >= reverse_curve(1.0) {
        return 1.0;
    }
    let (mut lo, mut hi) = (0.0f32, 1.0f32);
    for _ in 0..40 {
        let mid = 0.5 * (lo + hi);
        if reverse_curve(mid) < s {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    0.5 * (lo + hi)
}

/// A precomputed table of the forward curve for speed.
#[derive(Clone, Debug)]
pub struct CurveTable {
    values: Vec<f32>,
}

const CURVE_STEPS: usize = 4096;

impl Default for CurveTable {
    fn default() -> Self {
        Self::new()
    }
}

impl CurveTable {
    /// Tabulates the curve.
    #[must_use]
    pub fn new() -> Self {
        let values = (0..=CURVE_STEPS)
            .map(|i| {
                #[allow(clippy::cast_precision_loss)]
                let s = i as f32 / CURVE_STEPS as f32;
                curve(s)
            })
            .collect();
        Self { values }
    }

    /// The curve at `s` (linear between table points).
    #[must_use]
    pub fn at(&self, s: f32) -> f32 {
        #[allow(clippy::cast_precision_loss)]
        let f = s.clamp(0.0, 1.0) * CURVE_STEPS as f32;
        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
        let i = (f as usize).min(CURVE_STEPS - 1);
        #[allow(clippy::cast_precision_loss)]
        let t = f - i as f32;
        self.values[i] * (1.0 - t) + self.values[i + 1] * t
    }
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
        self.ev.exp2()
    }

    /// Radiance → display value (each channel in [0, 1]).
    #[must_use]
    pub fn apply(&self, table: &CurveTable, l: V3) -> V3 {
        let e = self.factor();
        if self.color_preserving {
            let c = l * e;
            let lum = 0.2126 * c.x + 0.7152 * c.y + 0.0722 * c.z;
            let c = if lum > 0.0 {
                c * (sigmoid(lum).max(0.0) / lum)
            } else {
                V3::ZERO
            };
            return c.map(|v| v.clamp(0.0, 1.0).powf(1.0 / 2.2));
        }
        #[allow(clippy::cast_possible_truncation)]
        let span = (LOG_MAX - LOG_MIN) as f32;
        #[allow(clippy::cast_possible_truncation)]
        let lo = LOG_MIN as f32;
        l.map(|v| {
            let x = v * e / SHIFT;
            if x <= 0.0 {
                return 0.0;
            }
            table.at((x.log10() - lo) / span)
        })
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
    fn curve_inverts_the_reverse_curve() {
        for y in [0.05f32, 0.2, 0.5, 0.698, 0.9, 0.99, 0.995] {
            let s = reverse_curve(y);
            assert!((curve(s) - y).abs() < 1.0e-5, "{y}");
        }
        assert_eq!(curve(0.0), 0.0);
        assert_eq!(curve(2.0), 1.0);
    }

    #[test]
    fn background_round_trips_to_its_byte() {
        // A solid background of 178 shows as 178 after the forward mapping.
        let tm = ToneMap {
            ev: -9.0,
            color_preserving: false,
        };
        let table = CurveTable::new();
        let c = V3::splat(178.0 / 255.0);
        let l = tm.reverse(c);
        let back = tm.apply(&table, l);
        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
        let byte = (back.x * 255.0 + 0.5) as u8;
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
