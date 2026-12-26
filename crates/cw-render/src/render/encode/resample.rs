//! Lanczos-3 resampling of 8-bit images, as the render process builds its preview and
//! thumbnail.
//!
//! Each output sample is a weighted sum (in double precision, in source order) of the
//! source samples under a Lanczos-3 window centred on it, stretched by the reduction
//! factor when shrinking; weights are normalised to sum to one and trailing zero weights
//! are dropped. The result is rounded half up and clamped to 0..255. The image is filtered
//! horizontally first when the width shrinks or stays, else vertically first.

use super::Dib;

/// The window of one output sample: first source index and weights.
struct Contribution {
    left: usize,
    weights: Vec<f64>,
}

fn lanczos3(x: f64) -> f64 {
    let sinc = |v: f64| {
        if v == 0.0 {
            1.0
        } else {
            let v = v * std::f64::consts::PI;
            v.sin() / v
        }
    };
    let x = x.abs();
    if x < 3.0 {
        sinc(x) * sinc(x / 3.0)
    } else {
        0.0
    }
}

fn weights(dst: usize, src: usize) -> Vec<Contribution> {
    let filter_width = 3.0;
    let scale = dst as f64 / src as f64;
    let (width, fscale) = if scale < 1.0 {
        (filter_width / scale, scale)
    } else {
        (filter_width, 1.0)
    };
    let offset = 0.5 / scale;
    (0..dst)
        .map(|u| {
            let center = u as f64 / scale + offset;
            let left = ((center - width + 0.5) as i64).max(0) as usize;
            let right = ((center + width + 0.5) as i64).min(src as i64).max(0) as usize;
            let mut w: Vec<f64> = (left..right)
                .map(|i| fscale * lanczos3(fscale * (i as f64 + 0.5 - center)))
                .collect();
            let total: f64 = w.iter().sum();
            if total > 0.0 && total != 1.0 {
                for v in &mut w {
                    *v /= total;
                }
            }
            while w.last() == Some(&0.0) {
                w.pop();
            }
            Contribution { left, weights: w }
        })
        .collect()
}

fn to_byte(v: f64) -> u8 {
    ((v + 0.5) as i32).clamp(0, 255) as u8
}

/// A channel-interleaved plane in stored (bottom-up) row order.
struct Plane {
    width: usize,
    height: usize,
    channels: usize,
    data: Vec<u8>,
}

impl Plane {
    fn horizontal(&self, dst_w: usize) -> Self {
        let table = weights(dst_w, self.width);
        let c = self.channels;
        let mut data = vec![0u8; dst_w * self.height * c];
        for y in 0..self.height {
            let src = &self.data[y * self.width * c..(y + 1) * self.width * c];
            for (x, t) in table.iter().enumerate() {
                for ch in 0..c {
                    let mut acc = 0.0;
                    for (k, w) in t.weights.iter().enumerate() {
                        acc += w * f64::from(src[(t.left + k) * c + ch]);
                    }
                    data[(y * dst_w + x) * c + ch] = to_byte(acc);
                }
            }
        }
        Self {
            width: dst_w,
            height: self.height,
            channels: c,
            data,
        }
    }

    fn vertical(&self, dst_h: usize) -> Self {
        let table = weights(dst_h, self.height);
        let c = self.channels;
        let w = self.width;
        let mut data = vec![0u8; w * dst_h * c];
        for x in 0..w {
            for (y, t) in table.iter().enumerate() {
                for ch in 0..c {
                    let mut acc = 0.0;
                    for (k, wt) in t.weights.iter().enumerate() {
                        acc += wt * f64::from(self.data[((t.left + k) * w + x) * c + ch]);
                    }
                    data[(y * w + x) * c + ch] = to_byte(acc);
                }
            }
        }
        Self {
            width: w,
            height: dst_h,
            channels: c,
            data,
        }
    }
}

/// Resamples the rectangle (`left`, `top`, `width`, `height`) of `src` (`top` counted from
/// the top row) to `dst_w × dst_h`. A rectangle already of the target size is copied.
#[must_use]
pub fn rescale(src: &Dib, rect: (usize, usize, usize, usize), dst_w: usize, dst_h: usize) -> Dib {
    let (left, top, w, h) = rect;
    let c = src.channels();
    let bottom = src.height as usize - h - top;
    let mut data = Vec::with_capacity(w * h * c);
    for y in bottom..bottom + h {
        data.extend_from_slice(&src.row(y)[left * c..(left + w) * c]);
    }
    let mut p = Plane {
        width: w,
        height: h,
        channels: c,
        data,
    };
    if (w, h) != (dst_w, dst_h) {
        if dst_w <= w {
            if w != dst_w {
                p = p.horizontal(dst_w);
            }
            if h != dst_h {
                p = p.vertical(dst_h);
            }
        } else {
            if h != dst_h {
                p = p.vertical(dst_h);
            }
            if w != dst_w {
                p = p.horizontal(dst_w);
            }
        }
    }
    Dib {
        width: u32::try_from(dst_w).unwrap_or(0),
        height: u32::try_from(dst_h).unwrap_or(0),
        alpha: src.alpha,
        bits: p.data,
    }
}
