//! Image-based lighting: a latitude-longitude radiance map, its lookup and its importance
//! sampling, and the readers of the environment files.
//!
//! The map is indexed as the environment shader does: for a direction `d` in the map's own
//! frame (y up), `u = (π + atan2(d.x, d.z)) / 2π` and `v = acos(d.y) / π`, with `v = 0` the
//! top row. Lookups are bilinear and wrap around horizontally.
//!
//! The library environments are stored as `.cwenv` files: the eight bytes `CWENV1\0\0`, the
//! width and height as little-endian `u32`, then a zstd stream of the half-precision texels,
//! rows from the top, laid out for compression: the red, green and blue planes one after the
//! other, and of those `3·w·h` half floats first every high byte, then every low byte.

use std::f32::consts::PI;
use std::path::Path;

use super::vec::V3;

/// A latitude-longitude radiance map.
#[derive(Clone, Debug)]
pub struct LatLong {
    /// Width in texels.
    pub width: usize,
    /// Height in texels.
    pub height: usize,
    /// Linear RGB, rows from the top.
    pub texels: Vec<V3>,
}

/// An environment file that could not be read.
#[derive(Debug)]
pub enum EnvError {
    /// The file could not be read.
    Io(std::io::Error),
    /// The data is not in a supported format.
    Format(String),
}

impl std::fmt::Display for EnvError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Io(e) => write!(f, "{e}"),
            Self::Format(m) => f.write_str(m),
        }
    }
}

impl std::error::Error for EnvError {}

impl From<std::io::Error> for EnvError {
    fn from(e: std::io::Error) -> Self {
        Self::Io(e)
    }
}

/// Half to single precision.
#[must_use]
pub fn f16_to_f32(h: u16) -> f32 {
    let sign = u32::from(h >> 15) << 31;
    let exp = u32::from((h >> 10) & 0x1f);
    let man = u32::from(h & 0x3ff);
    let bits = match (exp, man) {
        (0, 0) => sign,
        (0, m) => {
            // Subnormal: normalise.
            let mut e = 127 - 15 + 1;
            let mut m = m;
            while m & 0x400 == 0 {
                m <<= 1;
                e -= 1;
            }
            sign | (e << 23) | ((m & 0x3ff) << 13)
        }
        (0x1f, 0) => sign | 0x7f80_0000,
        (0x1f, m) => sign | 0x7f80_0000 | (m << 13),
        (e, m) => sign | ((e + 127 - 15) << 23) | (m << 13),
    };
    f32::from_bits(bits)
}

/// Single to half precision, rounding to nearest even.
#[must_use]
pub fn f32_to_f16(f: f32) -> u16 {
    let bits = f.to_bits();
    #[allow(clippy::cast_possible_truncation)]
    let sign = ((bits >> 16) & 0x8000) as u16;
    let exp = ((bits >> 23) & 0xff) as i32;
    let man = bits & 0x7f_ffff;
    if exp == 0xff {
        return sign | 0x7c00 | if man != 0 { 0x200 } else { 0 };
    }
    let e = exp - 127 + 15;
    if e >= 0x1f {
        return sign | 0x7c00;
    }
    if e <= 0 {
        if e < -10 {
            return sign;
        }
        let m = man | 0x80_0000;
        let shift = u32::try_from(14 - e).unwrap_or(31);
        let half = 1u32 << (shift - 1);
        let rest = m & ((1 << shift) - 1);
        let mut r = m >> shift;
        if rest > half || (rest == half && r & 1 == 1) {
            r += 1;
        }
        #[allow(clippy::cast_possible_truncation)]
        return sign | r as u16;
    }
    let rest = man & 0x1fff;
    #[allow(clippy::cast_sign_loss)]
    let mut r = ((e as u32) << 10) | (man >> 13);
    if rest > 0x1000 || (rest == 0x1000 && r & 1 == 1) {
        r += 1;
    }
    #[allow(clippy::cast_possible_truncation)]
    let out = sign | r as u16;
    out
}

impl LatLong {
    /// A map of one colour.
    #[must_use]
    pub fn constant(c: V3) -> Self {
        Self {
            width: 1,
            height: 1,
            texels: vec![c],
        }
    }

    /// Reads a `.cwenv` file's bytes.
    ///
    /// # Errors
    /// Bad magic, sizes or data.
    pub fn from_cwenv(bytes: &[u8]) -> Result<Self, EnvError> {
        if bytes.len() < 16 || &bytes[..8] != b"CWENV1\0\0" {
            return Err(EnvError::Format("not an environment map".into()));
        }
        let w = u32::from_le_bytes([bytes[8], bytes[9], bytes[10], bytes[11]]) as usize;
        let h = u32::from_le_bytes([bytes[12], bytes[13], bytes[14], bytes[15]]) as usize;
        let raw = zstd::decode_all(&bytes[16..]).map_err(EnvError::Io)?;
        let n = w * h;
        if w == 0 || h == 0 || raw.len() != n * 6 {
            return Err(EnvError::Format("environment map size mismatch".into()));
        }
        let (high, low) = raw.split_at(n * 3);
        let half = |i: usize| f16_to_f32(u16::from_le_bytes([low[i], high[i]]));
        let texels = (0..n)
            .map(|i| V3::new(half(i), half(n + i), half(2 * n + i)))
            .collect();
        Ok(Self {
            width: w,
            height: h,
            texels,
        })
    }

    /// Writes the map as a `.cwenv` file's bytes.
    ///
    /// # Errors
    /// Compression failure.
    pub fn to_cwenv(&self, level: i32) -> Result<Vec<u8>, EnvError> {
        let n = self.texels.len();
        let mut raw = vec![0u8; n * 6];
        let (high, low) = raw.split_at_mut(n * 3);
        for (i, t) in self.texels.iter().enumerate() {
            for (k, c) in [t.x, t.y, t.z].into_iter().enumerate() {
                let [lo, hi] = f32_to_f16(c).to_le_bytes();
                high[k * n + i] = hi;
                low[k * n + i] = lo;
            }
        }
        let mut out = b"CWENV1\0\0".to_vec();
        out.extend_from_slice(&u32::try_from(self.width).unwrap_or(0).to_le_bytes());
        out.extend_from_slice(&u32::try_from(self.height).unwrap_or(0).to_le_bytes());
        out.extend(zstd::encode_all(raw.as_slice(), level).map_err(EnvError::Io)?);
        Ok(out)
    }

    /// Reads a Radiance RGBE (`.hdr`) file's bytes.
    ///
    /// # Errors
    /// A malformed header or scanline.
    pub fn from_hdr(bytes: &[u8]) -> Result<Self, EnvError> {
        let bad = |m: &str| EnvError::Format(format!("HDR: {m}"));
        // Header lines up to an empty line, then the resolution line.
        let mut pos = 0;
        let line = |pos: &mut usize| -> Option<String> {
            let start = *pos;
            while *pos < bytes.len() && bytes[*pos] != b'\n' {
                *pos += 1;
            }
            let s = String::from_utf8_lossy(&bytes[start..*pos]).into_owned();
            if *pos < bytes.len() {
                *pos += 1;
                Some(s)
            } else {
                None
            }
        };
        let first = line(&mut pos).ok_or_else(|| bad("empty file"))?;
        if !first.starts_with("#?") {
            return Err(bad("missing signature"));
        }
        loop {
            let l = line(&mut pos).ok_or_else(|| bad("truncated header"))?;
            if l.trim().is_empty() {
                break;
            }
            if let Some(f) = l.strip_prefix("FORMAT=")
                && f.trim() != "32-bit_rle_rgbe"
            {
                return Err(bad("unsupported pixel format"));
            }
        }
        let res = line(&mut pos).ok_or_else(|| bad("missing resolution"))?;
        let parts: Vec<&str> = res.split_whitespace().collect();
        if parts.len() != 4 {
            return Err(bad("bad resolution line"));
        }
        let (ya, h, xa, w) = (parts[0], parts[1], parts[2], parts[3]);
        let h: usize = h.parse().map_err(|_| bad("bad height"))?;
        let w: usize = w.parse().map_err(|_| bad("bad width"))?;
        let flip_y = match ya {
            "-Y" => false,
            "+Y" => true,
            _ => return Err(bad("unsupported orientation")),
        };
        let flip_x = match xa {
            "+X" => false,
            "-X" => true,
            _ => return Err(bad("unsupported orientation")),
        };
        if w == 0 || h == 0 {
            return Err(bad("empty image"));
        }
        let mut rgbe = vec![[0u8; 4]; w * h];
        for y in 0..h {
            let row = &mut rgbe[y * w..(y + 1) * w];
            let p = bytes
                .get(pos..pos + 4)
                .ok_or_else(|| bad("truncated data"))?;
            if (8..0x8000).contains(&w) && p[0] == 2 && p[1] == 2 && p[2] & 0x80 == 0 {
                let len = (usize::from(p[2]) << 8) | usize::from(p[3]);
                if len != w {
                    return Err(bad("scanline width mismatch"));
                }
                pos += 4;
                for c in 0..4 {
                    let mut x = 0;
                    while x < w {
                        let n = *bytes.get(pos).ok_or_else(|| bad("truncated run"))?;
                        pos += 1;
                        if n > 128 {
                            let count = usize::from(n - 128);
                            let v = *bytes.get(pos).ok_or_else(|| bad("truncated run"))?;
                            pos += 1;
                            if x + count > w {
                                return Err(bad("run overflows scanline"));
                            }
                            for px in &mut row[x..x + count] {
                                px[c] = v;
                            }
                            x += count;
                        } else {
                            let count = usize::from(n);
                            if count == 0 || x + count > w {
                                return Err(bad("bad literal run"));
                            }
                            let src = bytes
                                .get(pos..pos + count)
                                .ok_or_else(|| bad("truncated run"))?;
                            for (px, v) in row[x..x + count].iter_mut().zip(src) {
                                px[c] = *v;
                            }
                            pos += count;
                            x += count;
                        }
                    }
                }
            } else {
                // Flat (or old-style run-length) pixels.
                let mut x = 0;
                let mut shift = 0;
                while x < w {
                    let p = bytes
                        .get(pos..pos + 4)
                        .ok_or_else(|| bad("truncated pixels"))?;
                    pos += 4;
                    if p[0] == 1 && p[1] == 1 && p[2] == 1 {
                        if x == 0 {
                            return Err(bad("run at scanline start"));
                        }
                        let count = usize::from(p[3]) << shift;
                        let prev = row[x - 1];
                        if x + count > w {
                            return Err(bad("run overflows scanline"));
                        }
                        for px in &mut row[x..x + count] {
                            *px = prev;
                        }
                        x += count;
                        shift += 8;
                    } else {
                        row[x] = [p[0], p[1], p[2], p[3]];
                        x += 1;
                        shift = 0;
                    }
                }
            }
        }
        let mut texels = vec![V3::ZERO; w * h];
        for y in 0..h {
            for x in 0..w {
                let p = rgbe[y * w + x];
                let c = if p[3] == 0 {
                    V3::ZERO
                } else {
                    let f = (f32::from(p[3]) - 136.0).exp2();
                    V3::new(
                        (f32::from(p[0]) + 0.5) * f,
                        (f32::from(p[1]) + 0.5) * f,
                        (f32::from(p[2]) + 0.5) * f,
                    )
                };
                let ty = if flip_y { h - 1 - y } else { y };
                let tx = if flip_x { w - 1 - x } else { x };
                texels[ty * w + tx] = c;
            }
        }
        Ok(Self {
            width: w,
            height: h,
            texels,
        })
    }

    /// Reads an OpenEXR file (the first RGB layer).
    ///
    /// # Errors
    /// A file the decoder does not accept.
    pub fn from_exr(path: &Path) -> Result<Self, EnvError> {
        use exr::prelude::*;
        let image = read_first_rgba_layer_from_file(
            path,
            |res, _| {
                let w = res.width();
                let h = res.height();
                (w, h, vec![V3::ZERO; w * h])
            },
            |(w, _, px): &mut (usize, usize, Vec<V3>), pos, (r, g, b, _a): (f32, f32, f32, f32)| {
                px[pos.y() * *w + pos.x()] = V3::new(r, g, b);
            },
        )
        .map_err(|e| EnvError::Format(format!("EXR: {e}")))?;
        let (w, h, texels) = image.layer_data.channel_data.pixels;
        Ok(Self {
            width: w,
            height: h,
            texels,
        })
    }

    /// Reads an environment file by its extension (`.hdr`, `.exr` or `.cwenv`).
    ///
    /// # Errors
    /// Unreadable file or unsupported extension.
    pub fn load(path: &Path) -> Result<Self, EnvError> {
        let ext = path
            .extension()
            .and_then(|e| e.to_str())
            .map(str::to_ascii_lowercase)
            .unwrap_or_default();
        match ext.as_str() {
            "hdr" => Self::from_hdr(&std::fs::read(path)?),
            "exr" => Self::from_exr(path),
            "cwenv" => Self::from_cwenv(&std::fs::read(path)?),
            _ => Err(EnvError::Format(format!(
                "unsupported environment file {ext}"
            ))),
        }
    }

    fn texel(&self, x: isize, y: isize) -> V3 {
        #[allow(clippy::cast_possible_wrap)]
        let (w, h) = (self.width as isize, self.height as isize);
        let x = x.rem_euclid(w);
        let y = y.clamp(0, h - 1);
        #[allow(clippy::cast_sign_loss)]
        self.texels[(y * w + x) as usize]
    }

    /// The bilinear lookup at texture coordinates (u, v) in [0, 1].
    #[must_use]
    pub fn lookup_uv(&self, u: f32, v: f32) -> V3 {
        #[allow(clippy::cast_precision_loss)]
        let fx = u * self.width as f32 - 0.5;
        #[allow(clippy::cast_precision_loss)]
        let fy = v * self.height as f32 - 0.5;
        let x0 = fx.floor();
        let y0 = fy.floor();
        let tx = fx - x0;
        let ty = fy - y0;
        #[allow(clippy::cast_possible_truncation)]
        let (x0, y0) = (x0 as isize, y0 as isize);
        let a = self.texel(x0, y0).lerp(self.texel(x0 + 1, y0), tx);
        let b = self.texel(x0, y0 + 1).lerp(self.texel(x0 + 1, y0 + 1), tx);
        a.lerp(b, ty)
    }

    /// The texture coordinates of a direction in the map's frame.
    #[must_use]
    pub fn coords(dir: V3) -> (f32, f32) {
        let v = dir.y.clamp(-1.0, 1.0).acos() / PI;
        let u = (PI + dir.x.atan2(dir.z)) / (2.0 * PI);
        (u, v)
    }

    /// The direction of texture coordinates (u, v).
    #[must_use]
    pub fn direction(u: f32, v: f32) -> V3 {
        let theta = v * PI;
        let phi = u * 2.0 * PI - PI;
        let s = theta.sin();
        V3::new(s * phi.sin(), theta.cos(), s * phi.cos())
    }

    /// The radiance in direction `dir` (map frame).
    #[must_use]
    pub fn lookup(&self, dir: V3) -> V3 {
        let (u, v) = Self::coords(dir);
        self.lookup_uv(u, v)
    }

    /// The cosine-weighted mean radiance of the upper hemisphere (map +y): the sky's
    /// irradiance divided by π. Each row of the upper half weighs `cos(lat) · sin(lat)` at its
    /// centre latitude; the sums are taken in double precision.
    #[must_use]
    pub fn sky_color(&self) -> V3 {
        let h = self.height;
        let mut sum = [0.0f64; 3];
        let mut weight = 0.0f64;
        for r in 0..h / 2 {
            #[allow(clippy::cast_precision_loss)]
            let lat = ((r as f64 + 0.5) / h as f64 - 0.5) * std::f64::consts::PI;
            let w = lat.cos() * (std::f64::consts::FRAC_PI_2 - lat).cos();
            for t in &self.texels[r * self.width..(r + 1) * self.width] {
                sum[0] += f64::from(t.x) * w;
                sum[1] += f64::from(t.y) * w;
                sum[2] += f64::from(t.z) * w;
                weight += w;
            }
        }
        if weight == 0.0 {
            return V3::ZERO;
        }
        #[allow(clippy::cast_possible_truncation)]
        let c = sum.map(|s| (s / weight) as f32);
        V3::new(c[0], c[1], c[2])
    }

    /// The gain that makes the sky give `illuminance` on a level surface: `illuminance` over π
    /// times the sky colour's luminance, at least 1e-6; 1 for a negative illuminance or a
    /// black sky.
    #[must_use]
    pub fn illuminance_gain(&self, illuminance: f32) -> f32 {
        let s = self.sky_color();
        let lum = 0.212_671 * s.x + 0.715_16 * s.y + 0.072_169 * s.z;
        if illuminance < 0.0 || lum <= 0.0 {
            return 1.0;
        }
        (illuminance / (lum * PI)).max(1.0e-6)
    }
}

/// Importance sampling of a latitude-longitude map in proportion to luminance × sinθ.
#[derive(Clone, Debug)]
pub struct EnvSampler {
    width: usize,
    height: usize,
    /// Per row: cumulative weights of its texels (last = the row total).
    cond: Vec<f32>,
    /// Cumulative row totals.
    marginal: Vec<f32>,
    total: f32,
}

fn lum(c: V3) -> f32 {
    0.2126 * c.x + 0.7152 * c.y + 0.0722 * c.z
}

fn search(cdf: &[f32], target: f32) -> usize {
    cdf.partition_point(|&c| c <= target).min(cdf.len() - 1)
}

impl EnvSampler {
    /// Builds the sampling tables of `map`.
    #[must_use]
    pub fn new(map: &LatLong) -> Self {
        let (w, h) = (map.width, map.height);
        let mut cond = vec![0.0f32; w * h];
        let mut marginal = vec![0.0f32; h];
        let mut acc_rows = 0.0f32;
        for y in 0..h {
            #[allow(clippy::cast_precision_loss)]
            let sin_t = ((y as f32 + 0.5) / h as f32 * PI).sin();
            let mut acc = 0.0f32;
            for x in 0..w {
                // A floor keeps every direction reachable.
                acc += (lum(map.texels[y * w + x]).max(0.0) + 1.0e-6) * sin_t;
                cond[y * w + x] = acc;
            }
            acc_rows += acc;
            marginal[y] = acc_rows;
        }
        Self {
            width: w,
            height: h,
            cond,
            marginal,
            total: acc_rows,
        }
    }

    /// Draws texture coordinates; returns (u, v, density over the sphere).
    #[must_use]
    pub fn sample(&self, a: f32, b: f32) -> (f32, f32, f32) {
        let y = search(&self.marginal, a * self.total);
        let row = &self.cond[y * self.width..(y + 1) * self.width];
        let row_total = row[self.width - 1];
        let x = search(row, b * row_total);
        // Uniform inside the texel.
        let lo_y = if y == 0 { 0.0 } else { self.marginal[y - 1] };
        let fy = ((a * self.total - lo_y) / (self.marginal[y] - lo_y)).clamp(0.0, 1.0);
        let lo_x = if x == 0 { 0.0 } else { row[x - 1] };
        let fx = ((b * row_total - lo_x) / (row[x] - lo_x)).clamp(0.0, 1.0);
        #[allow(clippy::cast_precision_loss)]
        let u = (x as f32 + fx) / self.width as f32;
        #[allow(clippy::cast_precision_loss)]
        let v = (y as f32 + fy) / self.height as f32;
        (u, v, self.pdf(u, v))
    }

    /// The density over the sphere of the direction at (u, v).
    #[must_use]
    pub fn pdf(&self, u: f32, v: f32) -> f32 {
        #[allow(
            clippy::cast_precision_loss,
            clippy::cast_possible_truncation,
            clippy::cast_sign_loss
        )]
        let x = ((u * self.width as f32) as usize).min(self.width - 1);
        #[allow(
            clippy::cast_precision_loss,
            clippy::cast_possible_truncation,
            clippy::cast_sign_loss
        )]
        let y = ((v * self.height as f32) as usize).min(self.height - 1);
        let row = &self.cond[y * self.width..(y + 1) * self.width];
        let wx = row[x] - if x == 0 { 0.0 } else { row[x - 1] };
        let sin_t = (v * PI).sin();
        if sin_t <= 0.0 || self.total <= 0.0 {
            return 0.0;
        }
        // Density over (u, v) is wx·W·H/total; dω = 2π²·sinθ du dv.
        #[allow(clippy::cast_precision_loss)]
        let p_uv = wx * (self.width * self.height) as f32 / self.total;
        p_uv / (2.0 * PI * PI * sin_t)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn half_round_trip() {
        for v in [0.0f32, 1.0, -2.5, 65504.0, 6.1e-5, 1.0e-7, 0.1, 2.5625] {
            let h = f32_to_f16(v);
            let back = f16_to_f32(h);
            assert!((back - v).abs() <= v.abs() * 1.0e-3 + 6.0e-8, "{v} {back}");
            assert_eq!(f32_to_f16(back), h);
        }
        assert_eq!(f32_to_f16(1.0e6), 0x7c00);
    }

    #[test]
    fn coords_and_direction_agree() {
        for (u, v) in [(0.1, 0.2), (0.5, 0.5), (0.9, 0.8), (0.25, 0.75)] {
            let d = LatLong::direction(u, v);
            let (u2, v2) = LatLong::coords(d);
            assert!((u - u2).abs() < 1.0e-5 && (v - v2).abs() < 1.0e-5);
        }
        // Up is the top row.
        assert!(LatLong::coords(V3::new(0.0, 1.0, 0.0)).1 < 1.0e-6);
    }

    #[test]
    fn cwenv_round_trip() {
        let m = LatLong {
            width: 4,
            height: 2,
            texels: (0..8)
                .map(|i| {
                    #[allow(clippy::cast_precision_loss)]
                    let f = i as f32;
                    V3::new(f, f * 0.5, 0.25)
                })
                .collect(),
        };
        let bytes = m.to_cwenv(3).unwrap();
        let back = LatLong::from_cwenv(&bytes).unwrap();
        assert_eq!(back.texels, m.texels);
    }

    #[test]
    fn hdr_flat_and_rle() {
        // A 8x2 image: the first row run-length encoded, the second flat.
        let mut f = b"#?RADIANCE\nFORMAT=32-bit_rle_rgbe\n\n-Y 2 +X 8\n".to_vec();
        f.extend_from_slice(&[2, 2, 0, 8]);
        for c in [128u8, 64, 0, 129] {
            f.extend_from_slice(&[128 + 8, c]);
        }
        for _ in 0..8 {
            f.extend_from_slice(&[128, 128, 128, 128]);
        }
        let m = LatLong::from_hdr(&f).unwrap();
        assert_eq!((m.width, m.height), (8, 2));
        // 128.5 · 2^(129−136) and 64.5 · 2^-7.
        assert!((m.texels[0].x - 128.5 / 128.0).abs() < 1.0e-6);
        assert!((m.texels[0].y - 64.5 / 128.0).abs() < 1.0e-6);
        assert!((m.texels[8].x - 128.5 / 256.0).abs() < 1.0e-6);
    }

    #[test]
    fn sampler_density_integrates_to_one() {
        let m = LatLong {
            width: 16,
            height: 8,
            texels: (0..128)
                .map(|i| {
                    #[allow(clippy::cast_precision_loss)]
                    let f = (i % 7) as f32 + 0.5;
                    V3::splat(f)
                })
                .collect(),
        };
        let s = EnvSampler::new(&m);
        // ∫ pdf dω over the sphere by a fine grid.
        let n = 400;
        let mut sum = 0.0f64;
        for j in 0..n {
            for i in 0..n {
                #[allow(clippy::cast_precision_loss)]
                let (u, v) = ((i as f32 + 0.5) / n as f32, (j as f32 + 0.5) / n as f32);
                let dw = 2.0 * PI * PI * (v * PI).sin() / (n * n) as f32;
                sum += f64::from(s.pdf(u, v) * dw);
            }
        }
        assert!((sum - 1.0).abs() < 0.01, "{sum}");
        let (u, v, p) = s.sample(0.3, 0.7);
        assert!((0.0..=1.0).contains(&u) && (0.0..=1.0).contains(&v) && p > 0.0);
        assert!((s.pdf(u, v) - p).abs() < 1.0e-3 * p);
    }

    #[test]
    fn constant_map_sky_color_and_gain() {
        let m = LatLong {
            width: 64,
            height: 32,
            texels: vec![V3::splat(2.0); 64 * 32],
        };
        let e = m.sky_color();
        assert!((e.x - 2.0).abs() < 1.0e-5, "{e:?}");
        // 1000 lx from a sky of luminance 2.
        assert!((m.illuminance_gain(1000.0) - 1000.0 / (2.0 * PI)).abs() < 1.0e-2);
        assert_eq!(m.illuminance_gain(-1.0), 1.0);
    }
}
