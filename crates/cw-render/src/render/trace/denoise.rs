//! The feature-aware noise filter applied to the final frame.
//!
//! Each pixel is replaced by a weighted mean of its neighbours. A neighbour's weight falls off
//! with the difference of the two pixels' colours measured against their estimated noise, and
//! with the differences of the surface features the path tracer recorded at the first
//! diffuse hit (albedo, normal and distance), so edges and texture survive while noise is
//! averaged away. Colours are filtered divided by their albedo and multiplied back.

use super::vec::V3;

/// The filter's inputs, one entry per pixel.
#[derive(Clone, Debug, Default)]
pub struct Features {
    /// Width.
    pub width: usize,
    /// Height.
    pub height: usize,
    /// Mean colour.
    pub color: Vec<V3>,
    /// Variance of the mean colour (per channel).
    pub variance: Vec<V3>,
    /// Albedo.
    pub albedo: Vec<V3>,
    /// Normal.
    pub normal: Vec<V3>,
    /// Distance from the camera.
    pub depth: Vec<f32>,
}

/// Window half size.
pub const RADIUS: isize = 7;
/// Patch half size.
pub const PATCH: isize = 1;
/// Colour weight scale.
const K_COLOR: f32 = 0.45;
/// Normal tolerance.
const SIGMA_NORMAL: f32 = 0.2;
/// Albedo tolerance.
const SIGMA_ALBEDO: f32 = 0.1;
/// Relative depth tolerance.
const SIGMA_DEPTH: f32 = 0.05;

fn safe_div(a: V3, b: V3) -> V3 {
    let d = |x: f32, y: f32| if y > 1.0e-3 { x / y } else { x };
    V3::new(d(a.x, b.x), d(a.y, b.y), d(a.z, b.z))
}

fn safe_mul(a: V3, b: V3) -> V3 {
    let m = |x: f32, y: f32| if y > 1.0e-3 { x * y } else { x };
    V3::new(m(a.x, b.x), m(a.y, b.y), m(a.z, b.z))
}

/// Filters the image; `strength` in [0, 1] blends the filtered result over the input.
#[must_use]
pub fn filter(f: &Features, strength: f32) -> Vec<V3> {
    filter_until(f, strength, &|| false)
}

/// As [`filter`], but the rest is left black once `stop` says so.
pub(super) fn filter_until(
    f: &Features,
    strength: f32,
    stop: &(dyn Fn() -> bool + Sync),
) -> Vec<V3> {
    use rayon::prelude::*;
    let (w, h) = (f.width, f.height);
    if w == 0 || h == 0 || strength <= 0.0 {
        return f.color.clone();
    }
    let demod: Vec<V3> = f
        .color
        .iter()
        .zip(&f.albedo)
        .map(|(c, a)| safe_div(*c, *a))
        .collect();
    let var: Vec<V3> = f
        .variance
        .iter()
        .zip(&f.albedo)
        .map(|(v, a)| safe_div(safe_div(*v, *a), *a))
        .collect();
    (0..w * h)
        .into_par_iter()
        .map(|i| {
            if stop() {
                return V3::ZERO;
            }
            #[allow(clippy::cast_possible_wrap)]
            let (x, y) = ((i % w) as isize, (i / w) as isize);
            let (np, ap, dp) = (f.normal[i], f.albedo[i], f.depth[i]);
            let mut sum = V3::ZERO;
            let mut wsum = 0.0f32;
            for dy in -RADIUS..=RADIUS {
                for dx in -RADIUS..=RADIUS {
                    let (qx, qy) = (x + dx, y + dy);
                    #[allow(clippy::cast_possible_wrap)]
                    if qx < 0 || qy < 0 || qx >= w as isize || qy >= h as isize {
                        continue;
                    }
                    #[allow(clippy::cast_sign_loss)]
                    let j = qy as usize * w + qx as usize;
                    let cq = demod[j];
                    // Patch distance relative to the noise (non-local means): the expected
                    // noise is subtracted, so two equal but noisy patches are near zero apart.
                    let mut dc = 0.0f32;
                    let mut taps = 0.0f32;
                    for py in -PATCH..=PATCH {
                        for px in -PATCH..=PATCH {
                            let (ax, ay) = (x + px, y + py);
                            let (bx, by) = (qx + px, qy + py);
                            #[allow(clippy::cast_possible_wrap)]
                            let inside = |u: isize, v: isize| {
                                u >= 0 && v >= 0 && u < w as isize && v < h as isize
                            };
                            if !inside(ax, ay) || !inside(bx, by) {
                                continue;
                            }
                            #[allow(clippy::cast_sign_loss)]
                            let (a, b) =
                                (ay as usize * w + ax as usize, by as usize * w + bx as usize);
                            let d = demod[a] - demod[b];
                            let (va, vb) = (var[a], var[b]);
                            let chan = |d: f32, p: f32, q: f32| {
                                (d * d - (p + p.min(q))) / (1.0e-4 + K_COLOR * K_COLOR * (p + q))
                            };
                            dc += (chan(d.x, va.x, vb.x)
                                + chan(d.y, va.y, vb.y)
                                + chan(d.z, va.z, vb.z))
                                / 3.0;
                            taps += 1.0;
                        }
                    }
                    let dc = dc / taps.max(1.0);
                    let dn =
                        (np - f.normal[j]).dot(np - f.normal[j]) / (SIGMA_NORMAL * SIGMA_NORMAL);
                    let da =
                        (ap - f.albedo[j]).dot(ap - f.albedo[j]) / (SIGMA_ALBEDO * SIGMA_ALBEDO);
                    let dd = if dp > 0.0 {
                        let r = (dp - f.depth[j]) / (SIGMA_DEPTH * dp);
                        r * r
                    } else {
                        if f.depth[j] > 0.0 { 1.0e6 } else { 0.0 }
                    };
                    let wgt = (-(dc.max(0.0) + dn + da + dd) * 0.5).exp();
                    sum += cq * wgt;
                    wsum += wgt;
                }
            }
            let filtered = safe_mul(sum / wsum.max(1.0e-12), ap);
            f.color[i].lerp(filtered, strength.clamp(0.0, 1.0))
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::render::trace::rng::Rng;

    #[test]
    fn reduces_noise_and_keeps_an_edge() {
        let (w, h) = (32, 16);
        let mut rng = Rng::new(1, 2);
        let mut f = Features {
            width: w,
            height: h,
            ..Features::default()
        };
        for y in 0..h {
            for x in 0..w {
                let _ = y;
                let base = if x < w / 2 { 0.2 } else { 0.8 };
                let albedo = if x < w / 2 {
                    V3::splat(0.3)
                } else {
                    V3::splat(0.9)
                };
                let noise = (rng.next_f32() - 0.5) * 0.1;
                f.color.push(V3::splat(base + noise));
                f.variance.push(V3::splat(0.1 * 0.1 / 12.0));
                f.albedo.push(albedo);
                f.normal.push(V3::new(0.0, 0.0, 1.0));
                f.depth.push(10.0);
            }
        }
        let out = filter(&f, 1.0);
        let err = |img: &[V3]| -> f32 {
            img.iter()
                .enumerate()
                .map(|(i, c)| {
                    let base = if i % w < w / 2 { 0.2 } else { 0.8 };
                    (c.x - base).abs()
                })
                .sum::<f32>()
        };
        assert!(
            err(&out) < 0.5 * err(&f.color),
            "{} {}",
            err(&out),
            err(&f.color)
        );
        // The edge stays sharp.
        assert!((out[w / 2 - 1].x - 0.2).abs() < 0.05);
        assert!((out[w / 2].x - 0.8).abs() < 0.05);
    }
}
