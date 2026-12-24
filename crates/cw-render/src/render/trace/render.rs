//! The progressive render loop: whole-image passes of one sample per pixel until the image
//! reaches the quality target or the sample limit, then the noise filter and tone mapping.
//!
//! Quality is a target peak noise ratio in dB. A quality percent `q` (the API's 25..100)
//! asks for `q / 100 × 20 + 20` dB. The sample limit per pixel is `(int) 2^(0.28 × target)`
//! and the outlier clamp level is `max((target − 25) × 1.6 / 9 + 1.4, 1.2)` times the radiance
//! the tone mapper shows as white. Noise is measured by splitting the samples into two
//! independent halves: the mean squared difference of the two tone-mapped half images is four
//! times the noise of the whole, and its ratio to a full-scale signal is the noise ratio.

use std::time::{Duration, Instant};

use rayon::prelude::*;

use super::denoise::{self, Features};
use super::integrator::{self, Sample};
use super::rng::Rng;
use super::scene::Scene;
use super::tonemap::{CurveTable, LOG_MAX, SHIFT};
use super::vec::V3;

/// Render options.
#[derive(Clone, Debug, PartialEq)]
pub struct Options {
    /// Image width.
    pub width: usize,
    /// Image height.
    pub height: usize,
    /// Target noise ratio (dB).
    pub target_pnr: f32,
    /// Noise reduction strength in [0, 1] (0 off).
    pub noise_reduction: f32,
    /// Stop after this long.
    pub max_runtime: Option<Duration>,
    /// Random seed.
    pub seed: u64,
}

/// The target noise ratio of a quality percent.
#[must_use]
pub fn pnr_from_percent(percent: f64) -> f32 {
    #[allow(clippy::cast_possible_truncation)]
    let q = (percent / 100.0) as f32;
    q * 20.0 + 20.0
}

/// The sample limit per pixel of a target.
#[must_use]
pub fn max_samples(target: f32) -> u32 {
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    let n = 2f64.powf(f64::from(target) * 0.28) as u32;
    n.max(1)
}

/// The outlier clamp level of a target.
#[must_use]
pub fn outlier_clamp(target: f32) -> f32 {
    ((target - 25.0) * 1.6 / 9.0 + 1.4).max(1.2)
}

/// Where a render stands.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Progress {
    /// Completed passes (samples per pixel).
    pub iterations: u32,
    /// Measured noise ratio (dB; 0 before two passes).
    pub pnr: f32,
    /// Fraction done in [0, 1].
    pub fraction: f32,
    /// Time since the start.
    pub elapsed: Duration,
}

/// A finished image: display values in [0, 1], RGBA, rows from the top.
#[derive(Clone, Debug, PartialEq)]
pub struct Image {
    /// Width.
    pub width: usize,
    /// Height.
    pub height: usize,
    /// RGBA per pixel.
    pub rgba: Vec<[f32; 4]>,
}

struct Accum {
    half: [Vec<V3>; 2],
    count: [u32; 2],
    alpha: Vec<f32>,
    albedo: Vec<V3>,
    normal: Vec<V3>,
    depth: Vec<f32>,
    sq: Vec<V3>,
}

fn noise_ratio(a: &[V3], b: &[V3], na: u32, nb: u32, tone: impl Fn(V3) -> V3 + Sync) -> f32 {
    if na == 0 || nb == 0 {
        return 0.0;
    }
    #[allow(clippy::cast_precision_loss)]
    let (ka, kb) = (1.0 / na as f32, 1.0 / nb as f32);
    let mse: f64 = a
        .par_iter()
        .zip(b.par_iter())
        .map(|(x, y)| {
            let d = tone(*x * ka) - tone(*y * kb);
            f64::from(d.dot(d)) / 3.0
        })
        .sum::<f64>()
        / a.len().max(1) as f64;
    let noise = mse / 4.0;
    if noise <= 0.0 {
        return 100.0;
    }
    #[allow(clippy::cast_possible_truncation)]
    let r = (10.0 * (1.0 / noise).log10()) as f32;
    r
}

/// Renders `scene`. `report` is called after every pass; returning `false` stops the render
/// (the image so far is finished and returned).
pub fn render(scene: &Scene, opts: &Options, report: &mut dyn FnMut(&Progress) -> bool) -> Image {
    let start = Instant::now();
    let (w, h) = (opts.width, opts.height);
    let n = w * h;
    let table = CurveTable::new();
    let tone = |c: V3| scene.tone.apply(&table, c);
    let white = 10f32.powf(LOG_MAX as f32) * SHIFT / scene.tone.factor();
    let clamp = outlier_clamp(opts.target_pnr) * white;
    let limit = max_samples(opts.target_pnr);
    let mut acc = Accum {
        half: [vec![V3::ZERO; n], vec![V3::ZERO; n]],
        count: [0, 0],
        alpha: vec![0.0; n],
        albedo: vec![V3::ZERO; n],
        normal: vec![V3::ZERO; n],
        depth: vec![0.0; n],
        sq: vec![V3::ZERO; n],
    };
    #[allow(clippy::cast_precision_loss)]
    let (wf, hf) = (w as f32, h as f32);
    let mut pass = 0u32;
    let mut pnr = 0.0;
    loop {
        let samples: Vec<Sample> = (0..n)
            .into_par_iter()
            .map(|i| {
                let mut rng = Rng::for_sample(opts.seed, i as u64, u64::from(pass));
                #[allow(clippy::cast_precision_loss)]
                let (x, y) = ((i % w) as f32, (i / w) as f32);
                let (jx, jy) = rng.next_2d();
                let lens = rng.next_2d();
                let ray = scene.camera.ray(x + jx, y + jy, wf, hf, lens);
                integrator::radiance(scene, ray, &mut rng, clamp)
            })
            .collect();
        let slot = (pass % 2) as usize;
        for (i, s) in samples.iter().enumerate() {
            let r =
                if s.radiance.x.is_finite() && s.radiance.y.is_finite() && s.radiance.z.is_finite()
                {
                    s.radiance
                } else {
                    V3::ZERO
                };
            acc.half[slot][i] += r;
            acc.sq[i] += r * r;
            acc.alpha[i] += s.alpha;
            acc.albedo[i] += s.albedo;
            acc.normal[i] += s.normal;
            acc.depth[i] += s.depth;
        }
        acc.count[slot] += 1;
        pass += 1;
        if pass >= 2 {
            pnr = noise_ratio(&acc.half[0], &acc.half[1], acc.count[0], acc.count[1], tone);
        }
        let by_samples = pass as f32 / limit as f32;
        let by_noise = if pass >= 2 {
            10f32.powf((pnr - opts.target_pnr) / 10.0)
        } else {
            0.0
        };
        let done = pass >= limit || (pass >= 2 && pnr >= opts.target_pnr);
        let timed_out = opts.max_runtime.is_some_and(|t| start.elapsed() >= t);
        let progress = Progress {
            iterations: pass,
            pnr,
            fraction: if done {
                1.0
            } else {
                by_samples.max(by_noise).min(0.999)
            },
            elapsed: start.elapsed(),
        };
        let go_on = report(&progress);
        if done || timed_out || !go_on {
            break;
        }
    }
    // Mean colour and its variance.
    #[allow(clippy::cast_precision_loss)]
    let total = pass.max(1) as f32;
    let mean: Vec<V3> = (0..n)
        .map(|i| (acc.half[0][i] + acc.half[1][i]) / total)
        .collect();
    let variance: Vec<V3> = (0..n)
        .map(|i| {
            let m = mean[i];
            let v = acc.sq[i] / total - m * m;
            v.map(|x| x.max(0.0)) / total
        })
        .collect();
    let features = Features {
        width: w,
        height: h,
        color: mean,
        variance,
        albedo: acc.albedo.iter().map(|a| *a / total).collect(),
        normal: acc.normal.iter().map(|a| a.normalize()).collect(),
        depth: acc.depth.iter().map(|d| d / total).collect(),
    };
    let color = if opts.noise_reduction > 0.0 {
        denoise::filter(&features, opts.noise_reduction)
    } else {
        features.color
    };
    let rgba = color
        .iter()
        .zip(&acc.alpha)
        .map(|(c, a)| {
            let d = tone(*c);
            [d.x, d.y, d.z, (a / total).clamp(0.0, 1.0)]
        })
        .collect();
    Image {
        width: w,
        height: h,
        rgba,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn quality_mapping_matches_the_render_process() {
        // Percent 25 → 25 dB → 128 samples, clamp 1.4.
        assert_eq!(pnr_from_percent(25.0), 25.0);
        assert_eq!(max_samples(25.0), 128);
        assert!((outlier_clamp(25.0) - 1.4).abs() < 1.0e-6);
        assert_eq!(pnr_from_percent(100.0), 40.0);
        assert_eq!(max_samples(40.0), 2f64.powf(11.2) as u32);
        assert!((outlier_clamp(20.0) - 1.2).abs() < 1.0e-6);
    }
}
