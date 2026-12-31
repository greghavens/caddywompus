//! The progressive render loop: iterations over 4 × 4 pixel tiles, the noisier tiles taking
//! more samples, until the image reaches the quality target or the sample limit, then the
//! noise filter and tone mapping.
//!
//! Quality is a target peak noise ratio in dB. The local render quality `q` (the API's
//! 25..100) is placed on the knots 0, 0.25, 0.5, 0.75, 1 of `q / 100`, whose targets are 0, 20,
//! 28, 33 and 37 dB; between two knots the noise amplitude `10^(−dB / 20)` is interpolated
//! linearly. A quality percent (the other job key) asks for `q / 100 × 20 + 20` dB instead.
//! With noise reduction on, a target above 15 dB is lowered by 3 dB times the reduction
//! fraction, but not below 15 dB. The sample limit per pixel is `(int) 2^(0.28 × target)` and
//! the outlier clamp level is `max((target − 25) × 1.6 / 9 + 1.4, 1.2)` times the radiance the
//! tone mapper shows as white. Noise is measured per tile by splitting its samples into two
//! halves (see [`render`]); the image's noise ratio combines the tiles' average with their
//! worst 0.25%.

use std::sync::atomic::{AtomicBool, Ordering};
use std::time::{Duration, Instant};

use rayon::prelude::*;

use super::denoise::{self, Features};
use super::integrator::{self, Sample};
use super::rng::Rng;
use super::scene::{Background, Scene};
use super::tonemap::{LOG_MAX, SHIFT, approx_exp2, approx_log2};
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
    /// Goes on past the target and the sample limit, until it is told to stop.
    pub endless: bool,
}

/// The target noise ratio of a quality percent.
#[must_use]
pub fn pnr_from_percent(percent: f64) -> f32 {
    #[allow(clippy::cast_possible_truncation)]
    let q = (percent / 100.0) as f32;
    q * 20.0 + 20.0
}

/// Quality knots of the local render quality (fractions of 100).
const QUALITY_KNOTS: [f32; 5] = [0.0, 0.25, 0.5, 0.75, 1.0];
/// Target noise ratio (dB) at each knot.
const QUALITY_PNR: [f32; 5] = [0.0, 20.0, 28.0, 33.0, 37.0];

/// The target noise ratio of a local render quality (the API's render quality).
#[must_use]
pub fn pnr_from_local_quality(quality: f64) -> f32 {
    #[allow(clippy::cast_possible_truncation)]
    let f = quality as f32 / 100.0;
    if f <= QUALITY_KNOTS[0] {
        return 0.0;
    }
    // The first knot at or above `f`.
    let Some(i) = (1..QUALITY_KNOTS.len()).find(|&i| QUALITY_KNOTS[i] >= f) else {
        return QUALITY_PNR[QUALITY_PNR.len() - 1];
    };
    let (q0, q1) = (QUALITY_KNOTS[i - 1], QUALITY_KNOTS[i]);
    let a0 = 10f32.powf(-QUALITY_PNR[i - 1] / 20.0);
    let a1 = 10f32.powf(-QUALITY_PNR[i] / 20.0);
    -20.0 * (((a1 - a0) * f + a0 * q1 - a1 * q0) / (q1 - q0)).log10()
}

/// The target after noise reduction `fraction` (0..1; outside, clamped as the job loader
/// does: a non-positive value is 0, a value of 1 or more is 1).
#[must_use]
pub fn pnr_with_noise_reduction(target: f32, fraction: f32) -> f32 {
    let nr = if fraction <= 0.0 {
        0.0
    } else {
        fraction.min(1.0)
    };
    if target > 15.0 {
        (target - nr * 3.0).max(15.0)
    } else {
        target
    }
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
    /// Completed iterations.
    pub iterations: u32,
    /// Mean samples per pixel so far.
    pub samples_per_pixel: f32,
    /// The convergence noise ratio (dB; 0 until measured).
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

/// Tile edge in pixels.
pub const TILE: usize = 4;
/// Number of 1 dB noise-ratio bins.
pub const BINS: usize = 64;
/// Squared full scale of an 8-bit RGB pixel (3 × 255²).
const FULL_SCALE: f32 = 195_075.0;
/// The fraction of tiles the worst-tile noise ratio covers.
const WORST_FRACTION: f32 = 0.0025;
/// Iterations in which every tile takes one sample.
const WARM_UP: u32 = 5;
/// Most samples a tile takes in one iteration.
const MAX_PER_ITERATION: i32 = 16;

/// The display value (0..255) of radiance `x` at exposure `s` for the noise measure.
fn measure_display(x: f32, s: f32) -> f32 {
    let l = approx_log2(s * x) * (1.0 / 2.2);
    (approx_exp2(l) * 255.0).min(255.0)
}

/// A tile's noise ratio from the means of its two sample halves, `a` and `b` (one per
/// pixel), at exposure scale `s`: the mean squared difference over six exposures (`s / 8` to
/// `4 s`) of the measuring display values, as a ratio to full scale. 64 when they agree.
#[must_use]
pub fn tile_pnr(a: &[V3], b: &[V3], s: f32) -> f32 {
    let scales = [s * 0.125, s * 0.25, s * 0.5, s, s * 2.0, s * 4.0];
    let mut sum = 0.0f32;
    for e in scales {
        for (x, y) in a.iter().zip(b) {
            for (u, v) in [(x.x, y.x), (x.y, y.y), (x.z, y.z)] {
                let d = measure_display(v, e) - measure_display(u, e);
                sum += d * d;
            }
        }
    }
    #[allow(clippy::cast_precision_loss)]
    let mse = sum / (a.len().max(1) * scales.len()) as f32;
    if mse == 0.0 {
        return 64.0;
    }
    let r = FULL_SCALE / mse;
    if r <= 0.0 { 0.0 } else { 10.0 * r.log10() }
}

/// The geometric mean luminance of `pixels` (those above 1e-5); 0 when none is.
#[must_use]
pub fn geometric_mean_luminance(pixels: &[V3]) -> f32 {
    let mut sum = 0.0f32;
    let mut n = 0u32;
    for p in pixels {
        let l = 0.2126 * p.x + 0.7152 * p.y + 0.0722 * p.z;
        if l > 1.0e-5 {
            sum += approx_log2(l + 1.0e-5);
            n += 1;
        }
    }
    if n == 0 {
        return 0.0;
    }
    #[allow(clippy::cast_precision_loss)]
    let m = (sum / n as f32).clamp(-127.0, 127.0);
    approx_exp2(m)
}

/// The exposure key of the tiles' geometric mean luminances: their log-luminances in 1024
/// bins of 1/32 stop over ±16 stops, averaged between the bins where 2% of the counted tiles
/// lie below and above (the low bound searched among the first 64 bins only, 64 otherwise),
/// divided by the number of all tiles.
#[must_use]
pub fn exposure_key(tiles: &[f32]) -> f32 {
    let mut hist = [0i32; 1024];
    let mut counted = 0i32;
    for &v in tiles {
        if v > 1.0e-5 {
            counted += 1;
            let l = approx_log2(v + 1.0e-5);
            #[allow(clippy::cast_possible_truncation)]
            let bin = if l < -16.0 {
                0
            } else {
                (l.min(16.0) * 32.0 + 512.0) as i32
            };
            hist[bin.clamp(0, 1023) as usize] += 1;
        }
    }
    #[allow(clippy::cast_possible_truncation, clippy::cast_precision_loss)]
    let cut = (counted as f32 * 0.02) as i32;
    let mut low = 64usize;
    let mut acc = 0;
    for (i, h) in hist.iter().enumerate().take(64) {
        acc += h;
        if acc >= cut {
            low = i;
            break;
        }
    }
    let mut high = 1023usize;
    let mut acc = 0;
    while high >= low {
        acc += hist[high];
        if acc >= cut || high == 0 {
            break;
        }
        high -= 1;
    }
    let mut sum = 0.0f32;
    if low <= high {
        for (i, h) in hist.iter().enumerate().take(high + 1).skip(low) {
            #[allow(clippy::cast_precision_loss)]
            let centre = ((i as f32 + 0.5) * 0.03125 - 16.0).clamp(-16.0, 16.0);
            #[allow(clippy::cast_precision_loss)]
            let w = *h as f32;
            sum += w * centre;
        }
    }
    #[allow(clippy::cast_precision_loss)]
    let mean = sum / tiles.len().max(1) as f32;
    approx_exp2(mean)
}

/// Samples per tile for the next iteration by noise-ratio bin, from the fraction of measured
/// tiles in each bin and the pixel count: bins below the worst measured one take one sample;
/// from the worst up, each bin gets `max(budget / 4, 1) / tiles` samples (1..16), drawn from a
/// budget of one sample per pixel; the best measured bin and those past the budget take none.
#[must_use]
pub fn samples_per_bin(fractions: &[f32; BINS], pixels: i32) -> [i32; BINS] {
    let mut out = [0i32; BINS];
    let first = fractions.iter().position(|&f| f > 0.0).unwrap_or(BINS);
    // The best measured bin (bin 63 is not considered).
    let mut last = 0usize;
    for i in (1..=62).rev() {
        if fractions[i] > 0.0 {
            last = i;
            break;
        }
    }
    for o in out.iter_mut().take(first) {
        *o = 1;
    }
    let mut budget = pixels;
    for k in first..last {
        if budget < 1 {
            break;
        }
        #[allow(clippy::cast_possible_truncation, clippy::cast_precision_loss)]
        let tiles = ((pixels as f32) * fractions[k] - 0.5).round_ties_even() as i32;
        out[k] = if tiles == 0 {
            1
        } else {
            let n = ((budget / 4).max(1) / tiles).clamp(1, MAX_PER_ITERATION);
            budget -= n * tiles;
            n
        };
    }
    out
}

/// The convergence state: the best average and worst-tile noise ratios seen so far.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Convergence {
    /// Average noise ratio (dB; −1 before any).
    pub average: f32,
    /// Noise ratio of the worst 0.25% of tiles (dB; −1 before any).
    pub worst: f32,
    /// The combined noise ratio (dB).
    pub combined: f32,
    /// The combined noise amplitude (fraction of full scale).
    pub noise: f32,
}

impl Default for Convergence {
    fn default() -> Self {
        Self {
            average: -1.0,
            worst: -1.0,
            combined: 0.0,
            noise: 0.0,
        }
    }
}

/// The mean squared error fraction of bin `i` (its centre, `i + 0.5` dB).
fn bin_error(i: usize) -> f32 {
    #[allow(clippy::cast_precision_loss)]
    let e = -0.05 - i as f32 * 0.1;
    10f32.powf(e)
}

impl Convergence {
    /// Takes the fractions of tiles per noise-ratio bin.
    pub fn update(&mut self, fractions: &[f32; BINS]) {
        let total: f32 = (0..BINS)
            .map(|i| bin_error(i) * fractions[i] * FULL_SCALE)
            .sum();
        let average = if total <= 0.0 {
            64.0
        } else {
            10.0 * (FULL_SCALE / total).log10()
        };
        if total <= 0.0 || average > 0.0 {
            self.average = self.average.max(average);
        }
        let mut covered = 0.0f32;
        let mut error = 0.0f32;
        for (i, &f) in fractions.iter().enumerate() {
            if f <= 0.0 {
                continue;
            }
            let e = bin_error(i) * FULL_SCALE;
            if covered + f > WORST_FRACTION {
                error += e * (WORST_FRACTION - covered);
                covered = WORST_FRACTION;
                break;
            }
            error += e * f;
            covered += f;
        }
        if error > 0.0 {
            let r = FULL_SCALE / (error / covered);
            let worst = if r <= 0.0 { 0.0 } else { 10.0 * r.log10() };
            self.worst = self.worst.max(worst);
        }
        let rms = |pnr: f32| (10f32.powf(pnr * -0.1) * 65_025.0).max(0.0).sqrt();
        let noise = (rms(self.average) * rms(self.worst) / 65_025.0)
            .max(0.0)
            .sqrt();
        self.noise = noise;
        self.combined = if noise > 0.0 {
            -20.0 * noise.log10()
        } else {
            0.0
        };
    }

    /// The fraction of the way to `target` dB (1 or more: reached).
    #[must_use]
    pub fn progress(&self, target: f32) -> f32 {
        let t = 10f32.powf(target * -0.05);
        if self.noise <= 0.0 {
            1.0
        } else if self.noise <= t {
            t / self.noise
        } else {
            t * t / (self.noise * self.noise)
        }
    }
}

/// `a / b` per channel; 1 where `b` is not positive (no light to shadow).
fn ratio(a: V3, b: V3) -> V3 {
    let one = |x: f32, y: f32| if y > 0.0 { x / y } else { 1.0 };
    V3::new(one(a.x, b.x), one(a.y, b.y), one(a.z, b.z))
}

/// A pixel's running sums.
#[derive(Clone, Copy, Debug, Default)]
struct PixelAcc {
    /// Sum of the samples' radiance with the background composite counted in radiance (the
    /// noise estimates use it).
    sum: V3,
    /// Sum of the samples' own radiance (without the background composite).
    model: V3,
    /// Sums of the display-space background factors' numerators and denominators, and how
    /// many samples had one.
    matte_num: V3,
    matte_den: V3,
    matte_n: u32,
    sq: V3,
    /// Mean of the samples taken at even tile counts.
    half: V3,
    alpha: f32,
    albedo: V3,
    normal: V3,
    depth: f32,
    n: u32,
}

/// A tile of pixels and its noise state.
#[derive(Clone, Debug)]
struct Tile {
    x0: usize,
    y0: usize,
    w: usize,
    h: usize,
    /// Samples taken (per pixel).
    count: u32,
    /// Samples in the half mean.
    halves: u32,
    /// Noise ratio (dB; 0 until measured).
    pnr: f32,
    /// Geometric mean luminance of the pixel means.
    luminance: f32,
    px: Vec<PixelAcc>,
}

impl Tile {
    /// Adds one sample to every pixel; every second one updates the half means and, from the
    /// fourth on, the noise ratio.
    fn sample(&mut self, scene: &Scene, opts: &Options, clamp: f32, scale: f32, bg: V3) {
        let (w, h) = (opts.width, opts.height);
        #[allow(clippy::cast_precision_loss)]
        let (wf, hf) = (w as f32, h as f32);
        let mut current = [V3::ZERO; TILE * TILE];
        for ty in 0..self.h {
            for tx in 0..self.w {
                let (x, y) = (self.x0 + tx, self.y0 + ty);
                let p = &mut self.px[ty * self.w + tx];
                let mut rng = Rng::for_sample(opts.seed, (y * w + x) as u64, u64::from(p.n));
                let (jx, jy) = rng.next_2d();
                let lens = rng.next_2d();
                #[allow(clippy::cast_precision_loss)]
                let ray = scene.camera.ray(x as f32 + jx, y as f32 + jy, wf, hf, lens);
                let s: Sample = integrator::radiance(scene, ray, &mut rng, clamp);
                let finite = |c: V3| c.x.is_finite() && c.y.is_finite() && c.z.is_finite();
                let own = if finite(s.radiance) {
                    s.radiance
                } else {
                    V3::ZERO
                };
                let mut r = own;
                if let Some((num, den)) = s.matte.filter(|(a, b)| finite(*a) && finite(*b)) {
                    p.matte_num += num;
                    p.matte_den += den;
                    p.matte_n += 1;
                    // For the noise estimates only: this sample's factor against the
                    // pixel's running denominator.
                    #[allow(clippy::cast_precision_loss)]
                    let mean_den = p.matte_den / p.matte_n as f32;
                    r += bg * ratio(num, mean_den);
                }
                p.model += own;
                p.sum += r;
                p.sq += r * r;
                p.alpha += s.alpha;
                p.albedo += s.albedo;
                p.normal += s.normal;
                p.depth += s.depth;
                p.n += 1;
                current[ty * self.w + tx] = r;
            }
        }
        self.count += 1;
        if !self.count.is_multiple_of(2) {
            return;
        }
        #[allow(clippy::cast_precision_loss)]
        let k = 1.0 / (self.halves + 1) as f32;
        #[allow(clippy::cast_precision_loss)]
        let keep = self.halves as f32 * k;
        let n = self.w * self.h;
        let mut a = [V3::ZERO; TILE * TILE];
        let mut b = [V3::ZERO; TILE * TILE];
        let mut mean = [V3::ZERO; TILE * TILE];
        for i in 0..n {
            let p = &mut self.px[i];
            p.half = current[i] * k + p.half * keep;
            #[allow(clippy::cast_precision_loss)]
            let m = p.sum / p.n.max(1) as f32;
            a[i] = p.half;
            b[i] = m * 2.0 - p.half;
            mean[i] = m;
        }
        self.halves += 1;
        self.pnr = if self.count < 3 {
            0.0
        } else {
            tile_pnr(&a[..n], &b[..n], scale)
        };
        self.luminance = geometric_mean_luminance(&mean[..n]);
    }
}

/// Renders `scene`. `report` is called after every iteration; returning `false` stops the
/// render (the image so far is finished and returned).
///
/// Each iteration samples the image in 4 × 4 pixel tiles. The first five give every tile one
/// sample; after that the tiles are binned by their noise ratio and the noisier bins take more
/// samples ([`samples_per_bin`]). Each tile keeps the mean of every second sample beside the
/// mean of all; the two halves' difference gives its noise ratio ([`tile_pnr`]) at an exposure
/// scale of 0.18 over the key of the tiles' luminances ([`exposure_key`]). The render ends when
/// the combined noise ratio ([`Convergence`]) reaches the target, the mean samples per pixel
/// reach the limit, or time runs out, whichever comes first.
pub fn render(scene: &Scene, opts: &Options, report: &mut dyn FnMut(&Progress) -> bool) -> Image {
    let tiles = trace(scene, opts, None, &mut |p, _| report(p));
    picture(
        &tiles,
        scene,
        (opts.width, opts.height),
        opts.noise_reduction,
    )
}

/// What a trace reports to: where it stands and what makes its picture so far, with a share
/// of noise reduction; `false` ends it.
pub type Watch<'a> = dyn FnMut(&Progress, &dyn Fn(f32) -> Image) -> bool + 'a;

/// As [`render`], for a window that watches: `report` also gets a function that makes the
/// picture so far with a share of noise reduction, and setting `cancel` ends the trace within
/// a few pixels. `None` when it was cancelled or `report` ended it.
pub fn render_watched(
    scene: &Scene,
    opts: &Options,
    cancel: &AtomicBool,
    report: &mut Watch<'_>,
) -> Option<Image> {
    let mut stopped = false;
    let tiles = trace(scene, opts, Some(cancel), &mut |p, picture| {
        let go_on = !cancel.load(Ordering::Relaxed) && report(p, picture);
        stopped |= !go_on;
        go_on
    });
    if stopped || cancel.load(Ordering::Relaxed) {
        return None;
    }
    let size = (opts.width, opts.height);
    let image = picture_until(&tiles, scene, size, opts.noise_reduction, cancel);
    (!cancel.load(Ordering::Relaxed)).then_some(image)
}

/// The samples of a render, tile by tile.
fn trace(
    scene: &Scene,
    opts: &Options,
    cancel: Option<&AtomicBool>,
    report: &mut Watch<'_>,
) -> Vec<Tile> {
    let start = Instant::now();
    let (w, h) = (opts.width, opts.height);
    let n = w * h;
    #[allow(clippy::cast_possible_truncation)]
    let white = 10f32.powf(LOG_MAX as f32) * SHIFT / scene.tone.factor();
    let clamp = outlier_clamp(opts.target_pnr) * white;
    // The solid background's display colour, and the radiance it tone maps from.
    let bg_display = match scene.background {
        Background::Color(c) => c,
        Background::Environment => V3::ZERO,
    };
    let bg_radiance = scene.tone.inverse(bg_display);
    let limit = max_samples(opts.target_pnr);
    let mut tiles: Vec<Tile> = Vec::new();
    for y0 in (0..h).step_by(TILE) {
        for x0 in (0..w).step_by(TILE) {
            let (tw, th) = (TILE.min(w - x0), TILE.min(h - y0));
            tiles.push(Tile {
                x0,
                y0,
                w: tw,
                h: th,
                count: 0,
                halves: 0,
                pnr: 0.0,
                luminance: 0.0,
                px: vec![PixelAcc::default(); tw * th],
            });
        }
    }
    let pixels = i32::try_from(n).unwrap_or(i32::MAX);
    let mut conv = Convergence::default();
    let mut iteration = 0u32;
    loop {
        let key = if iteration > 2 {
            exposure_key(&tiles.iter().map(|t| t.luminance).collect::<Vec<_>>())
        } else {
            1.0
        };
        let scale = 0.18 / key;
        let (mut per_bin, spp) = if iteration < WARM_UP {
            #[allow(clippy::cast_precision_loss)]
            let spp = (iteration + 1) as f32;
            ([1i32; BINS], spp)
        } else {
            let mut fractions = [0.0f32; BINS];
            let mut measured = 0u32;
            for t in &tiles {
                #[allow(clippy::cast_possible_truncation)]
                let bin = t.pnr as i32;
                if bin > 0 {
                    fractions[bin.min(63) as usize] += 1.0;
                    measured += 1;
                }
            }
            if measured > 0 {
                #[allow(clippy::cast_precision_loss)]
                let inv = 1.0 / measured as f32;
                for f in &mut fractions {
                    *f *= inv;
                }
            }
            #[allow(clippy::cast_precision_loss)]
            let spp = tiles.iter().map(|t| t.count as f32).sum::<f32>() / tiles.len().max(1) as f32;
            conv.update(&fractions);
            (samples_per_bin(&fractions, pixels), spp)
        };
        if opts.endless {
            // Also a tile without noise takes its sample, so that a pass always does something.
            for times in &mut per_bin {
                *times = (*times).max(1);
            }
        }
        let rendered: u32 = tiles
            .par_iter_mut()
            .map(|t| {
                #[allow(clippy::cast_possible_truncation)]
                let bin = (t.pnr as i32).clamp(0, 63) as usize;
                let times = u32::try_from(per_bin[bin].max(0)).unwrap_or(0);
                for _ in 0..times {
                    if cancel.is_some_and(|c| c.load(Ordering::Relaxed)) {
                        break;
                    }
                    t.sample(scene, opts, clamp, scale, bg_radiance);
                }
                times
            })
            .sum();
        iteration += 1;
        #[allow(clippy::cast_precision_loss)]
        let by_samples = spp / limit as f32;
        let by_noise = if iteration > WARM_UP {
            conv.progress(opts.target_pnr)
        } else {
            0.0
        };
        let by_time = opts.max_runtime.map_or(0.0, |t| {
            start.elapsed().as_secs_f32() / t.as_secs_f32().max(1.0e-6)
        });
        let fraction = by_noise.max(by_samples).max(by_time);
        let done = !opts.endless && (fraction >= 1.0 || rendered == 0);
        let progress = Progress {
            iterations: iteration,
            samples_per_pixel: spp,
            pnr: conv.combined,
            fraction: fraction.min(1.0),
            elapsed: start.elapsed(),
        };
        let go_on = report(&progress, &|noise| match cancel {
            Some(c) => picture_until(&tiles, scene, (w, h), noise, c),
            None => picture(&tiles, scene, (w, h), noise),
        });
        if done || !go_on {
            break;
        }
    }
    tiles
}

/// The image the tiles' samples make, with noise reduction by the given share.
fn picture(tiles: &[Tile], scene: &Scene, size: (usize, usize), noise_reduction: f32) -> Image {
    picture_until(tiles, scene, size, noise_reduction, &AtomicBool::new(false))
}

/// As [`picture`], left unfinished once `cancel` is set.
fn picture_until(
    tiles: &[Tile],
    scene: &Scene,
    (w, h): (usize, usize),
    noise_reduction: f32,
    cancel: &AtomicBool,
) -> Image {
    let cancelled = || cancel.load(Ordering::Relaxed);
    if cancelled() {
        return Image {
            width: w,
            height: h,
            rgba: vec![[0.0; 4]; w * h],
        };
    }
    let n = w * h;
    let tone = |c: V3| scene.tone.apply(c);
    let bg_display = match scene.background {
        Background::Color(c) => c,
        Background::Environment => V3::ZERO,
    };
    // Back to image order.
    let mut acc = vec![PixelAcc::default(); n];
    for t in tiles {
        for ty in 0..t.h {
            for tx in 0..t.w {
                acc[(t.y0 + ty) * w + t.x0 + tx] = t.px[ty * t.w + tx];
            }
        }
    }
    #[allow(clippy::cast_precision_loss)]
    let count = |p: &PixelAcc| p.n.max(1) as f32;
    let mean: Vec<V3> = acc.iter().map(|p| p.sum / count(p)).collect();
    // The pixel colours: the samples' own radiance plus the background composited in display
    // space (its mean factor times the background colour), turned back into radiance.
    #[allow(clippy::cast_precision_loss)]
    let composite: Vec<V3> = acc
        .iter()
        .map(|p| {
            let k = count(p);
            let mut c = p.model / k;
            if p.matte_n > 0 {
                let n = p.matte_n as f32;
                c += scene
                    .tone
                    .inverse(bg_display * ratio(p.matte_num, p.matte_den))
                    * (n / k);
            }
            c
        })
        .collect();
    let variance: Vec<V3> = acc
        .iter()
        .zip(&mean)
        .map(|(p, m)| {
            let k = count(p);
            let v = p.sq / k - *m * *m;
            v.map(|x| x.max(0.0)) / k
        })
        .collect();
    let features = Features {
        width: w,
        height: h,
        color: composite,
        variance,
        albedo: acc.iter().map(|p| p.albedo / count(p)).collect(),
        normal: acc.iter().map(|p| p.normal.normalize()).collect(),
        depth: acc.iter().map(|p| p.depth / count(p)).collect(),
    };
    let color = if noise_reduction > 0.0 {
        denoise::filter_until(&features, noise_reduction, &cancelled)
    } else {
        features.color
    };
    let rgba = color
        .iter()
        .zip(&acc)
        .map(|(c, p)| {
            let d = tone(*c);
            [d.x, d.y, d.z, (p.alpha / count(p)).clamp(0.0, 1.0)]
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
        // Local quality 25, 50 and 100 with full noise reduction give 17, 25 and 34 dB:
        // 27, 128 and 734 samples, clamps 1.2, 1.4 and 3.
        let t = |q| pnr_with_noise_reduction(pnr_from_local_quality(q), 1.0);
        assert!((t(25.0) - 17.0).abs() < 1.0e-4);
        assert!((t(50.0) - 25.0).abs() < 1.0e-4);
        assert!((t(100.0) - 34.0).abs() < 1.0e-4);
        assert_eq!(max_samples(t(25.0)), 27);
        assert_eq!(max_samples(t(50.0)), 128);
        assert_eq!(max_samples(t(100.0)), 734);
        assert!((outlier_clamp(t(100.0)) - 3.0).abs() < 1.0e-4);
        assert!((outlier_clamp(t(25.0)) - 1.2).abs() < 1.0e-6);
        assert_eq!(pnr_from_local_quality(0.0), 0.0);
        assert_eq!(pnr_from_local_quality(150.0), 37.0);
        assert_eq!(pnr_with_noise_reduction(14.0, 1.0), 14.0);
        assert_eq!(pnr_with_noise_reduction(16.0, 1.0), 15.0);
        assert_eq!(pnr_from_percent(25.0), 25.0);
        assert_eq!(max_samples(25.0), 128);
        assert!((outlier_clamp(25.0) - 1.4).abs() < 1.0e-6);
        assert_eq!(pnr_from_percent(100.0), 40.0);
        assert_eq!(max_samples(40.0), 2f64.powf(11.2) as u32);
        assert!((outlier_clamp(20.0) - 1.2).abs() < 1.0e-6);
    }
}
