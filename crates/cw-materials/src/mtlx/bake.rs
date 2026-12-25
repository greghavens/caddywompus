//! Baking of procedural bump textures into images (materials-and-appearances.md §13.4).
//!
//! When a gradient texture drives a bump, the converter evaluates the gradient into a square
//! one-channel float image of the bake resolution, then turns that height image into a
//! three-channel normal image. Every computation is single precision, in the order given
//! here, so the pixels match the reference bit for bit.
//!
//! Pixel coordinates: for a pixel at column `x` and row `y` of a `w` x `h` image,
//! `u = x / w` and `v = 1 - y / h` (row 0 is the top, so `v` grows upwards).

use crate::schema::gradient_type_identifier;

/// One gradient shape the baker can draw. Only these eight gradient types are baked; every
/// other type (linear, lighting, mapped, normal) is not supported by the baker.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GradientType {
    /// `gradient_type_box`: concentric squares.
    Box,
    /// `gradient_type_4corner`.
    FourCorner,
    /// `gradient_type_diagonal`.
    Diagonal,
    /// `gradient_type_pong`.
    Pong,
    /// `gradient_type_radial`: concentric circles.
    Radial,
    /// `gradient_type_spiral`: one turn around the centre.
    Spiral,
    /// `gradient_type_sweep`: a quarter turn around the lower left corner.
    Sweep,
    /// `gradient_type_tartan`.
    Tartan,
}

impl GradientType {
    /// The type for a `gradient_type` choice identifier, compared case-insensitively;
    /// `None` for the types the baker does not draw.
    #[must_use]
    pub fn from_identifier(id: &str) -> Option<Self> {
        const TYPES: [(&str, GradientType); 8] = [
            ("gradient_type_box", GradientType::Box),
            ("gradient_type_4corner", GradientType::FourCorner),
            ("gradient_type_diagonal", GradientType::Diagonal),
            ("gradient_type_pong", GradientType::Pong),
            ("gradient_type_radial", GradientType::Radial),
            ("gradient_type_spiral", GradientType::Spiral),
            ("gradient_type_sweep", GradientType::Sweep),
            ("gradient_type_tartan", GradientType::Tartan),
        ];
        TYPES
            .iter()
            .find(|(name, _)| name.eq_ignore_ascii_case(id))
            .map(|&(_, t)| t)
    }

    /// The type for a stored `gradient_type` code, through its choice identifier.
    #[must_use]
    pub fn from_code(code: i64) -> Option<Self> {
        gradient_type_identifier(code).and_then(Self::from_identifier)
    }

    /// The gradient value at `(u, v)`; `y_down` is the unflipped row fraction `y / h`,
    /// which the radial gradient uses in place of `v`.
    fn value(self, u: f32, v: f32, y_down: f32) -> f32 {
        match self {
            Self::Box => {
                let du = ((u - 0.5).abs()) * 2.0;
                let dv = ((v - 0.5).abs()) * 2.0;
                let m = if du <= dv { dv } else { du };
                if m <= 1.0 { m } else { 1.0 }
            }
            Self::FourCorner => {
                if 0.0 < u {
                    ((v * v) / u) * u
                } else {
                    v
                }
            }
            Self::Diagonal => {
                let a = v - u;
                let b = u - v;
                let sum = b * b + a * a;
                if TINY <= sum {
                    sum.sqrt()
                } else {
                    let (b, a) = (b.abs(), a.abs());
                    let m = if a <= b { b } else { a };
                    if m == 0.0 {
                        0.0
                    } else {
                        ((a / m) * (a / m) + (b / m) * (b / m)).sqrt() * m
                    }
                }
            }
            Self::Pong => {
                let mut r = u;
                if 0.0 < u {
                    r = v / u;
                    if 1.0 < r {
                        r = if v <= 0.0 { 0.0 } else { u / v };
                    }
                }
                if r <= 1.0 { r } else { 1.0 }
            }
            Self::Radial => {
                let dy = y_down - 0.5;
                let dx = u - 0.5;
                let sum = dx * dx + dy * dy;
                let d = if TINY <= sum {
                    sum.sqrt()
                } else {
                    let (ay, ax) = (dy.abs(), dx.abs());
                    let m = if ax <= ay { ay } else { ax };
                    if m == 0.0 {
                        0.0
                    } else {
                        ((ax / m) * (ax / m) + (ay / m) * (ay / m)).sqrt() * m
                    }
                };
                if d + d <= 1.0 { d + d } else { 1.0 }
            }
            Self::Spiral => {
                let x = u - 0.5;
                let mut y = v - 0.5;
                let len = length(x, y);
                if len != 0.0 {
                    y /= len;
                }
                let mut a = y.acos();
                if 0.0 < x {
                    a = TWO_PI - a;
                }
                if a / TWO_PI <= 1.0 { a / TWO_PI } else { 1.0 }
            }
            Self::Sweep => {
                let mut y = v;
                let len = length(u, y);
                if len != 0.0 {
                    y /= len;
                }
                let a = y.acos();
                if a / HALF_PI <= 1.0 { a / HALF_PI } else { 1.0 }
            }
            Self::Tartan => {
                let dv = ((v - 0.5).abs()) * 2.0;
                let du = ((u - 0.5).abs()) * 2.0;
                let m = if dv <= du { dv } else { du };
                let m = if m <= 1.0 { m } else { 1.0 };
                1.0 - m
            }
        }
    }
}

/// The smallest normal single-precision value: below it a squared length is rescaled before
/// the square root.
const TINY: f32 = 2.350_988_7e-38;
const TWO_PI: f32 = 6.283_185_5;
const HALF_PI: f32 = 1.570_796_4;

/// The length of `(x, y)`, rescaling tiny squared lengths.
fn length(x: f32, y: f32) -> f32 {
    let sum = y * y + x * x;
    if TINY <= sum {
        return sum.sqrt();
    }
    let (ay, ax) = (y.abs(), x.abs());
    let m = if ay <= ax { ax } else { ay };
    if m == 0.0 {
        return 0.0;
    }
    ((ay / m) * (ay / m) + (ax / m) * (ax / m)).sqrt() * m
}

/// A float image, channels interleaved, rows from the top.
#[derive(Debug, Clone, PartialEq)]
pub struct FloatImage {
    /// Width in pixels.
    pub width: u32,
    /// Height in pixels.
    pub height: u32,
    /// Channels per pixel.
    pub channels: u32,
    /// `width * height * channels` values.
    pub data: Vec<f32>,
}

impl FloatImage {
    /// The value of channel `c` at `(x, y)`, with coordinates clamped to the image.
    fn clamped(&self, x: i64, y: i64, c: u32) -> f32 {
        let x = x.clamp(0, i64::from(self.width) - 1) as usize;
        let y = y.clamp(0, i64::from(self.height) - 1) as usize;
        let ch = self.channels as usize;
        self.data[(y * self.width as usize + x) * ch + c as usize]
    }
}

/// The square one-channel gradient image of side `size`.
#[must_use]
pub fn gradient_image(kind: GradientType, size: u32) -> FloatImage {
    let (w, h) = (size, size);
    let mut data = Vec::with_capacity(w as usize * h as usize);
    for y in 0..h {
        for x in 0..w {
            let u = x as f32 / w as f32;
            let y_down = y as f32 / h as f32;
            let v = 1.0 - y_down;
            data.push(kind.value(u, v, y_down));
        }
    }
    FloatImage {
        width: w,
        height: h,
        channels: 1,
        data,
    }
}

/// The 3x3 horizontal and vertical Sobel kernels, rows from the top.
const SOBEL_X: [f32; 9] = [-1.0, 0.0, 1.0, -2.0, 0.0, 2.0, -1.0, 0.0, 1.0];
const SOBEL_Y: [f32; 9] = [-1.0, -2.0, -1.0, 0.0, 0.0, 0.0, 1.0, 2.0, 1.0];

/// The normal image of a one-channel height image.
///
/// The slopes are the Sobel responses over the 3x3 neighbourhood (edge pixels repeated).
/// With `bump_amount` non-zero the slope scale per axis is
/// `(side * bump_amount / real_world_scale) * bump_scale`, otherwise 1. The normal
/// `(-sx * gx, sy * gy, 4)` is normalised and stored as `n * 0.5 + 0.5` in three channels.
#[must_use]
pub fn normal_from_height(
    height: &FloatImage,
    bump_amount: f32,
    real_world_scale: [f32; 2],
    bump_scale: [f32; 2],
) -> FloatImage {
    let (w, h) = (height.width, height.height);
    let mut scale = [1.0f32, 1.0f32];
    if bump_amount != 0.0 {
        scale[0] = ((w as f32 * bump_amount) / real_world_scale[0]) * bump_scale[0];
        scale[1] = ((h as f32 * bump_amount) / real_world_scale[1]) * bump_scale[1];
    }
    let mut data = Vec::with_capacity(w as usize * h as usize * 3);
    for y in 0..i64::from(h) {
        for x in 0..i64::from(w) {
            let (mut gx, mut gy) = (0.0f32, 0.0f32);
            let mut k = 0;
            for j in -1..=1 {
                for i in -1..=1 {
                    let p = height.clamped(x + i, y + j, 0);
                    gx += p * SOBEL_X[k];
                    gy += p * SOBEL_Y[k];
                    k += 1;
                }
            }
            let mut nx = -scale[0] * gx;
            let mut ny = gy * scale[1];
            let mut nz = 4.0f32;
            let sum = ny * ny + nx * nx + 16.0;
            let len = if TINY <= sum {
                sum.sqrt()
            } else {
                let (ax, ay) = (nx.abs(), ny.abs());
                let m = if ay <= ax { ax } else { ay };
                let m = if 4.0 <= m { m } else { 4.0 };
                ((ay / m) * (ay / m) + (ax / m) * (ax / m) + (4.0 / m) * (4.0 / m)).sqrt() * m
            };
            if len != 0.0 {
                nx /= len;
                ny /= len;
                nz = 4.0 / len;
            }
            data.push(nx * 0.5 + 0.5);
            data.push(ny * 0.5 + 0.5);
            data.push(nz * 0.5 + 0.5);
        }
    }
    FloatImage {
        width: w,
        height: h,
        channels: 3,
        data,
    }
}

/// The normal image of a gradient bump: the gradient of side `size`, converted with the
/// bump amount and the gradient's real-world scale (`gradient_RealWorldScaleX/Y`), with a
/// bump scale of 1.
#[must_use]
pub fn gradient_normal_map(
    kind: GradientType,
    size: u32,
    bump_amount: f32,
    real_world_scale: [f32; 2],
) -> FloatImage {
    normal_from_height(
        &gradient_image(kind, size),
        bump_amount,
        real_world_scale,
        [1.0, 1.0],
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    fn at(img: &FloatImage, x: u32, y: u32) -> f32 {
        img.data[(y * img.width + x) as usize]
    }

    #[test]
    fn identifiers_and_codes() {
        assert_eq!(
            GradientType::from_identifier("GRADIENT_TYPE_Box"),
            Some(GradientType::Box)
        );
        assert_eq!(GradientType::from_identifier("gradient_type_linear"), None);
        // 4 linear, 3 lighting, 5 mapped and 6 normal are not baked.
        for code in [3, 4, 5, 6, 12, -1] {
            assert_eq!(GradientType::from_code(code), None, "{code}");
        }
        assert_eq!(GradientType::from_code(0), Some(GradientType::FourCorner));
        assert_eq!(GradientType::from_code(11), Some(GradientType::Tartan));
    }

    #[test]
    fn gradient_values() {
        let s = 4;
        // Box: centre pixel (2, 2) has u = 0.5, v = 0.5.
        let b = gradient_image(GradientType::Box, s);
        assert_eq!(at(&b, 2, 2), 0.0);
        assert_eq!(at(&b, 0, 0), 1.0);
        // Tartan is the complement of the smaller distance.
        let t = gradient_image(GradientType::Tartan, s);
        assert_eq!(at(&t, 0, 2), 1.0);
        assert_eq!(at(&t, 0, 0), 0.0);
        // Four corners: v at u = 0, v * v otherwise (here exactly).
        let f = gradient_image(GradientType::FourCorner, s);
        assert_eq!(at(&f, 0, 1), 0.75);
        assert_eq!(at(&f, 2, 1), ((0.75f32 * 0.75) / 0.5) * 0.5);
        // Radial measures from the centre with the unflipped row.
        let r = gradient_image(GradientType::Radial, s);
        assert_eq!(at(&r, 2, 2), 0.0);
        assert_eq!(at(&r, 2, 0), 1.0);
        // Sweep at u = 0 is straight up: angle 0.
        let w = gradient_image(GradientType::Sweep, s);
        assert_eq!(at(&w, 0, 1), 0.0);
        // Spiral at the centre: zero vector, acos(0) / 2pi = 0.25.
        let p = gradient_image(GradientType::Spiral, s);
        assert_eq!(at(&p, 2, 2), HALF_PI / TWO_PI);
        // Pong: u = 0 keeps u; v / u above 1 folds to u / v.
        let g = gradient_image(GradientType::Pong, s);
        assert_eq!(at(&g, 0, 0), 0.0);
        assert_eq!(at(&g, 1, 0), 0.25 / 1.0);
        // Diagonal: |u - v| * sqrt 2.
        let d = gradient_image(GradientType::Diagonal, s);
        assert_eq!(at(&d, 2, 2), 0.0);
        assert_eq!(at(&d, 0, 0), 2.0f32.sqrt());
    }

    #[test]
    fn flat_height_gives_straight_up_normals() {
        let flat = FloatImage {
            width: 3,
            height: 3,
            channels: 1,
            data: vec![0.5; 9],
        };
        let n = normal_from_height(&flat, 2.0, [1.0, 1.0], [1.0, 1.0]);
        assert_eq!(n.channels, 3);
        for px in n.data.chunks(3) {
            assert_eq!(px, [0.5, 0.5, 1.0]);
        }
    }

    #[test]
    fn slopes_follow_the_sobel_kernels() {
        // Height rising to the right by 1 per pixel: gx = 8 inside, gy = 0.
        let w = 4;
        let data = (0..w * w).map(|i| (i % w) as f32).collect();
        let ramp = FloatImage {
            width: w,
            height: w,
            channels: 1,
            data,
        };
        let n = normal_from_height(&ramp, 0.0, [1.0, 1.0], [1.0, 1.0]);
        let px = &n.data[((w + 1) * 3) as usize..((w + 1) * 3 + 3) as usize];
        let len = (64.0f32 + 16.0).sqrt();
        assert_eq!(
            px,
            [
                (-8.0 / len) * 0.5 + 0.5,
                0.0 * 0.5 + 0.5,
                (4.0 / len) * 0.5 + 0.5
            ]
        );
        // With a bump amount the slope scales by side * amount / real-world scale.
        let s = normal_from_height(&ramp, 0.5, [2.0, 2.0], [1.0, 1.0]);
        let k = ((4.0f32 * 0.5) / 2.0) * 1.0;
        let len = ((-k * 8.0) * (-k * 8.0) + 16.0).sqrt();
        let px = &s.data[((w + 1) * 3) as usize..((w + 1) * 3) as usize + 1];
        assert_eq!(px[0], ((-k * 8.0) / len) * 0.5 + 0.5);
    }

    #[test]
    fn gradient_normal_map_is_square_rgb() {
        let n = gradient_normal_map(GradientType::Radial, 8, 1.0, [10.0, 10.0]);
        assert_eq!((n.width, n.height, n.channels), (8, 8, 3));
        assert_eq!(n.data.len(), 8 * 8 * 3);
    }
}
