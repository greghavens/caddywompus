//! The node library evaluated: the maths of every node whose value needs only the node's
//! inputs and properties. The graph evaluator ([`crate::evaluator`]) reads the properties,
//! checks their usability and calls these functions.
//!
//! The sign convention for SDF outputs is negative inside, positive outside. Lengths are in
//! centimetres; the `TransformCoords` rotation is in degrees.

pub mod sdf;

pub use sdf::{BoxSdf, CapStyle, CylinderSdf, PlaneSdf, SphereSdf, TorusSdf};

use cw_math::Matrix4;

use crate::error::VolumeError;
use crate::formula::{self, FormulaEnv};
use crate::properties::ControlPointMap;
use crate::types::{Color, Point3D, Vector3D};

/// `1/π`.
const INV_PI: f64 = std::f64::consts::FRAC_1_PI;

/// Divides a vector by its length; a zero vector stays zero.
fn normalize(v: Vector3D) -> Vector3D {
    let len = v.length();
    if len == 0.0 { v } else { v / len }
}

// ---------------------------------------------------------------- noise ----------------------------------------------------------------

/// The fractional part of `|v · 43785.1123|`, truncated through a 32-bit integer.
fn fract_scaled(v: f64) -> f64 {
    let a = (v * 43_785.112_3).abs();
    a - f64::from(a as i32)
}

/// The noise hash: three values in `[0, 1)` for the point `(x, y, z)` and the octave seed
/// `s`, built from sines and cosines of the shifted coordinates.
#[must_use]
pub fn noise_hash(x: f64, y: f64, z: f64, s: f64) -> [f64; 3] {
    let c = 213.0 * s.cos();
    let a = (x + s).sin();
    let b = (y + s).sin();
    let zz = (z + s).sin();
    let r0 = fract_scaled(((((311.0 * (y + s).cos()) + 10_007.0 * a) + 1711.0 * zz) + c).sin());
    let r1 = fract_scaled(((((311.0 * (z + s).cos()) + 10_007.0 * b) + 1711.0 * a) + c).sin());
    let r2 = fract_scaled(((((311.0 * (x + s).cos()) + 10_007.0 * zz) + 1711.0 * b) + c).sin());
    [r0, r1, r2]
}

/// The unit gradient at a lattice point: the hash minus 0.5, divided by its length unless
/// that is 0.
fn gradient(q: [f64; 3], s: f64) -> [f64; 3] {
    let h = noise_hash(q[0], q[1], q[2], s);
    let g = [h[0] - 0.5, h[1] - 0.5, h[2] - 0.5];
    let len = ((g[1] * g[1] + g[0] * g[0]) + g[2] * g[2]).sqrt();
    if len == 0.0 {
        g
    } else {
        [g[0] / len, g[1] / len, g[2] / len]
    }
}

/// The cubic blend `a + (b − a)·(3 − 2t)·t²`.
fn blend(a: f64, b: f64, t: f64) -> f64 {
    a + (b - a) * (3.0 - 2.0 * t) * t * t
}

/// Blends eight corner values (indexed `ix·4 + iy·2 + iz`) along z, then y, then x.
fn blend_corners(c: [f64; 8], f: [f64; 3]) -> f64 {
    let z = |i: usize| blend(c[i], c[i + 1], f[2]);
    let (c00, c01, c10, c11) = (z(0), z(2), z(4), z(6));
    let y0 = blend(c00, c01, f[1]);
    let y1 = blend(c10, c11, f[1]);
    blend(y0, y1, f[0])
}

/// The octave seeds and weights: octave `i` uses the seed `Seed + i` (32-bit) and the weight
/// `(2·Persistence)^i`; the octave values are summed and scaled by the amplitude. A depth
/// of 0 or less gives 0.
fn fractal_sum(
    amplitude: f64,
    seed: i64,
    depth: i64,
    persistence: f64,
    mut octave: impl FnMut(i32, f64) -> f64,
) -> f64 {
    let mut sum = 0.0;
    for i in 0..depth.max(0) {
        let i = i as i32;
        let s = f64::from((seed as i32).wrapping_add(i));
        sum += octave(i, s) * (persistence + persistence).powi(i);
    }
    amplitude * sum
}

/// The properties of `PerlinNoise`.
#[derive(Clone, Debug, PartialEq)]
pub struct PerlinParams {
    /// `AmplitudeScalar` (default 1).
    pub amplitude: f64,
    /// `Stride`: the lattice size per axis at octave 0 (default (0.5, 0.5, 0.5)).
    pub stride: Vector3D,
    /// `Seed` (default 0).
    pub seed: i64,
    /// `FractalDepth`: the octave count (default 1).
    pub fractal_depth: i64,
    /// `Persistence` (default 0.35).
    pub persistence: f64,
}

impl Default for PerlinParams {
    fn default() -> Self {
        Self {
            amplitude: 1.0,
            stride: Vector3D::new(0.5, 0.5, 0.5),
            seed: 0,
            fractal_depth: 1,
            persistence: 0.35,
        }
    }
}

/// `PerlinNoise`: gradient noise. Octave `i` uses the lattice size `c = Stride·2⁻ⁱ`; each of
/// the eight lattice corners `q` around `p` contributes `(p − q)·g(q)` (world units, `g` the
/// unit gradient of the hash), and the corner values are blended with `(3 − 2t)·t²`. The
/// value is 0 at the lattice points.
#[must_use]
pub fn perlin_noise(p: Point3D, prm: &PerlinParams) -> f64 {
    let pa = [p.x, p.y, p.z];
    let stride = [prm.stride.x, prm.stride.y, prm.stride.z];
    fractal_sum(
        prm.amplitude,
        prm.seed,
        prm.fractal_depth,
        prm.persistence,
        |i, s| {
            let scale = 1.0 / 2f64.powi(i);
            let mut c = [0.0; 3];
            let mut b = [0.0; 3];
            let mut f = [0.0; 3];
            for k in 0..3 {
                c[k] = stride[k] * scale;
                b[k] = f64::from((pa[k] / c[k]).floor() as i32) * c[k];
                f[k] = (pa[k] - b[k]) / c[k];
            }
            let mut corners = [0.0; 8];
            for (idx, corner) in corners.iter_mut().enumerate() {
                let o = [(idx >> 2) & 1, (idx >> 1) & 1, idx & 1];
                let q = [
                    b[0] + o[0] as f64 * c[0],
                    b[1] + o[1] as f64 * c[1],
                    b[2] + o[2] as f64 * c[2],
                ];
                let g = gradient(q, s);
                *corner = ((pa[1] - q[1]) * g[1] + (pa[0] - q[0]) * g[0]) + (pa[2] - q[2]) * g[2];
            }
            blend_corners(corners, f)
        },
    )
}

/// The properties of the `*NoiseCell` variants: unit-periodic noise with `CountX`/`CountY`/
/// `CountZ` cells per unit at octave 0.
#[derive(Clone, Debug, PartialEq)]
pub struct CellNoiseParams {
    /// `AmplitudeScalar` (default 1).
    pub amplitude: f64,
    /// `Seed` (default 0).
    pub seed: i64,
    /// `FractalDepth` (default 1).
    pub fractal_depth: i64,
    /// `Persistence` (default 0.35).
    pub persistence: f64,
    /// `CountX` cells per unit on x (default 3).
    pub count_x: i64,
    /// `CountY` cells per unit on y (default 3).
    pub count_y: i64,
    /// `CountZ` cells per unit on z (default 3).
    pub count_z: i64,
    /// `FNumber` (Voronoi only): the rank of the feature distance (default 1).
    pub f_number: i64,
    /// `Manhattan` (Voronoi only): measure with the L1 norm (default false).
    pub manhattan: bool,
}

impl Default for CellNoiseParams {
    fn default() -> Self {
        Self {
            amplitude: 1.0,
            seed: 0,
            fractal_depth: 1,
            persistence: 0.35,
            count_x: 3,
            count_y: 3,
            count_z: 3,
            f_number: 1,
            manhattan: false,
        }
    }
}

/// One axis of a unit-periodic cell lattice at one octave: the fractional coordinate `f`,
/// the cell size `h`, the cell count `n` and the clamped cell index `k`.
#[derive(Clone, Copy)]
struct CellAxis {
    f: f64,
    h: f64,
    n: i32,
    k: i32,
}

impl CellAxis {
    fn new(p: f64, count: i64, octave: i32) -> Self {
        let f = p - p.floor();
        let count = count as f64;
        let h = (1.0 / count) * (1.0 / 2f64.powi(octave));
        let n = (2f64.powi(octave) * count) as i32;
        let mut k = (f / h).floor() as i32;
        if k == n {
            k = n - 1;
        }
        Self { f, h, n, k }
    }

    /// The wrapped lattice position and its period offset for cell index `c`.
    fn wrap(self, c: i32) -> (f64, f64) {
        if c < 0 {
            (1.0 - self.h, -1.0)
        } else if c == self.n {
            (0.0, 1.0)
        } else {
            (f64::from(c) * self.h, 0.0)
        }
    }
}

fn cell_axes(p: Point3D, prm: &CellNoiseParams, octave: i32) -> [CellAxis; 3] {
    [
        CellAxis::new(p.x, prm.count_x, octave),
        CellAxis::new(p.y, prm.count_y, octave),
        CellAxis::new(p.z, prm.count_z, octave),
    ]
}

/// `PerlinNoiseCell`: gradient noise with period 1 on every axis. The lattice of octave `i`
/// has `Count·2ⁱ` cells per unit; corner positions wrap at the period, so the field tiles.
#[must_use]
pub fn perlin_noise_cell(p: Point3D, prm: &CellNoiseParams) -> f64 {
    fractal_sum(
        prm.amplitude,
        prm.seed,
        prm.fractal_depth,
        prm.persistence,
        |i, s| {
            let ax = cell_axes(p, prm, i);
            let u = ax.map(|a| (a.f - f64::from(a.k) * a.h) / a.h);
            let mut corners = [0.0; 8];
            for (idx, corner) in corners.iter_mut().enumerate() {
                let o = [(idx >> 2) & 1, (idx >> 1) & 1, idx & 1];
                let w: [(f64, f64); 3] = std::array::from_fn(|k| ax[k].wrap(ax[k].k + o[k] as i32));
                let g = gradient([w[0].0, w[1].0, w[2].0], s);
                *corner = (g[0] * (ax[0].f - (w[0].0 + w[0].1))
                    + g[1] * (ax[1].f - (w[1].0 + w[1].1)))
                    + g[2] * (ax[2].f - (w[2].0 + w[2].1));
            }
            blend_corners(corners, u)
        },
    )
}

/// The properties of `VoronoiNoise`.
#[derive(Clone, Debug, PartialEq)]
pub struct VoronoiParams {
    /// `AmplitudeScalar` (default 1).
    pub amplitude: f64,
    /// `Stride`: the cell size per axis at octave 0 (default (1, 1, 1)).
    pub stride: Vector3D,
    /// `FNumber`: which feature distance, by rank (1 = the nearest; default 1).
    pub f_number: i64,
    /// `Seed` (default 0).
    pub seed: i64,
    /// `FractalDepth` (default 1).
    pub fractal_depth: i64,
    /// `Persistence` (default 0.35).
    pub persistence: f64,
    /// `Manhattan`: measure with the L1 norm instead of the Euclidean one (default false).
    pub manhattan: bool,
}

impl Default for VoronoiParams {
    fn default() -> Self {
        Self {
            amplitude: 1.0,
            stride: Vector3D::new(1.0, 1.0, 1.0),
            f_number: 1,
            seed: 0,
            fractal_depth: 1,
            persistence: 0.35,
            manhattan: false,
        }
    }
}

/// The distance of rank `f_number` (clamped to 1..=27) among 27 feature distances: the
/// squared Euclidean distances (rooted after the pick) or the L1 distances.
fn ranked_distance(mut d: Vec<f64>, f_number: i64, manhattan: bool) -> f64 {
    d.sort_by(f64::total_cmp);
    let v = d[(f_number.clamp(1, 27) - 1) as usize];
    if manhattan { v } else { v.sqrt() }
}

/// `VoronoiNoise`: cellular noise. Octave `i` uses cells of size `c = Stride/2ⁱ`; each of the
/// 27 cells around `p` holds one feature point at `origin + hash(origin)·c`, and the octave
/// value is the `FNumber`-th smallest distance from `p` to them (Euclidean, or L1 when
/// `Manhattan`). The value is never negative.
#[must_use]
pub fn voronoi_noise(p: Point3D, prm: &VoronoiParams) -> f64 {
    let pa = [p.x, p.y, p.z];
    let stride = [prm.stride.x, prm.stride.y, prm.stride.z];
    fractal_sum(
        prm.amplitude,
        prm.seed,
        prm.fractal_depth,
        prm.persistence,
        |i, s| {
            let scale = 2f64.powi(i);
            let c: [f64; 3] = std::array::from_fn(|k| stride[k] / scale);
            let k: [i32; 3] = std::array::from_fn(|a| (pa[a] / c[a]).floor() as i32);
            let mut dists = Vec::with_capacity(27);
            for dx in -1..=1 {
                for dy in -1..=1 {
                    for dz in -1..=1 {
                        let off = [dx, dy, dz];
                        let o: [f64; 3] = std::array::from_fn(|a| {
                            f64::from(off[a]) * c[a] + f64::from(k[a]) * c[a]
                        });
                        let r = noise_hash(o[0], o[1], o[2], s);
                        let d: [f64; 3] = std::array::from_fn(|a| pa[a] - (o[a] + r[a] * c[a]));
                        dists.push(if prm.manhattan {
                            (d[2].abs() + d[1].abs()) + d[0].abs()
                        } else {
                            (d[2] * d[2] + d[1] * d[1]) + d[0] * d[0]
                        });
                    }
                }
            }
            ranked_distance(dists, prm.f_number, prm.manhattan)
        },
    )
}

/// `VoronoiNoiseCell`: cellular noise with period 1 on every axis, `Count·2ⁱ` cells per unit
/// at octave `i`; neighbour cells wrap at the period.
#[must_use]
pub fn voronoi_noise_cell(p: Point3D, prm: &CellNoiseParams) -> f64 {
    fractal_sum(
        prm.amplitude,
        prm.seed,
        prm.fractal_depth,
        prm.persistence,
        |i, s| {
            let ax = cell_axes(p, prm, i);
            let mut dists = Vec::with_capacity(27);
            for dx in -1..=1 {
                for dy in -1..=1 {
                    for dz in -1..=1 {
                        let wx = ax[0].wrap(ax[0].k + dx);
                        let wy = ax[1].wrap(ax[1].k + dy);
                        let wz = ax[2].wrap(ax[2].k + dz);
                        let r = noise_hash(wx.0, wy.0, wz.0, s);
                        let d = [
                            ax[0].f - (r[0] * ax[0].h + (wx.0 + wx.1)),
                            ax[1].f - ((r[1] * ax[1].h + wy.0) + wy.1),
                            ax[2].f - ((r[2] * ax[2].h + wz.0) + wz.1),
                        ];
                        dists.push(if prm.manhattan {
                            (d[0].abs() + d[1].abs()) + d[2].abs()
                        } else {
                            (d[0] * d[0] + d[1] * d[1]) + d[2] * d[2]
                        });
                    }
                }
            }
            ranked_distance(dists, prm.f_number, prm.manhattan)
        },
    )
}

// ---------------------------------------------------------------- smooth minimum ----------------------------------------------------------------

/// The smoothing kinds of `SmoothMinimum`'s `type` property, in table order.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SmoothKind {
    /// `root`: `0.5·(a + b − sqrt((2k)² + (b − a)²))`.
    Root,
    /// `exponential`: `−k·log2(2^(−a/k) + 2^(−b/k))`.
    Exponential,
    /// `quadratic_polynomial`: the quadratic blend over a width of `4k`.
    QuadraticPolynomial,
    /// `circular`: the circular-arc blend of radius `k/(1 − √0.5)`.
    Circular,
    /// `circular_geometrical`: the geometric circular blend of the same radius.
    CircularGeometrical,
    /// `sigmoid`: the logistic blend.
    Sigmoid,
}

impl SmoothKind {
    /// The kind for a `type` name, matched exactly; `None` for any other name.
    #[must_use]
    pub fn from_name(name: &str) -> Option<Self> {
        Some(match name {
            "root" => Self::Root,
            "exponential" => Self::Exponential,
            "quadratic_polynomial" => Self::QuadraticPolynomial,
            "circular" => Self::Circular,
            "circular_geometrical" => Self::CircularGeometrical,
            "sigmoid" => Self::Sigmoid,
            _ => return None,
        })
    }

    fn min(self, a: f64, b: f64, k: f64) -> f64 {
        match self {
            Self::Root => {
                let d = b - a;
                0.5 * (a + b - ((2.0 * k) * (2.0 * k) + d * d).sqrt())
            }
            Self::Exponential => -k * ((-a / k).exp2() + (-b / k).exp2()).log2(),
            Self::QuadraticPolynomial => {
                let w = 4.0 * k;
                let h = (w - (a - b).abs()).max(0.0) / w;
                a.min(b) - h * h * w * 0.25
            }
            Self::Circular => {
                let r = k / (1.0 - 0.5f64.sqrt());
                let h = (r - (a - b).abs()).max(0.0) / r;
                a.min(b) - (r * 0.5) * (1.0 + h - (1.0 - (h - 2.0) * h).sqrt())
            }
            Self::CircularGeometrical => {
                let r = k / (1.0 - 0.5f64.sqrt());
                let m = if a <= b { a } else { b };
                let ua = (r - a).max(0.0);
                let ub = (r - b).max(0.0);
                m.max(r) - (ua * ua + ub * ub).sqrt()
            }
            Self::Sigmoid => {
                let e = ((b - a) / (std::f64::consts::LN_2 * k)).exp2();
                if (1.0 - e).abs() < 1e-12 {
                    a - k
                } else {
                    a + (b - a) / (1.0 - e)
                }
            }
        }
    }
}

/// `SmoothMinimum` (properties `type`, `tolerance`, `maximum`): the smooth minimum of the
/// two inputs with blend width `tolerance`; with `maximum` set, the smooth maximum
/// `−f(−a, −b)`.
#[must_use]
pub fn smooth_minimum(a: f64, b: f64, kind: SmoothKind, tolerance: f64, maximum: bool) -> f64 {
    let s = if maximum { -1.0 } else { 1.0 };
    s * kind.min(s * a, s * b, tolerance)
}

/// `ShellSDF` (input `sdf`, factor inputs `offset_factor` `fo` and `thickness_factor` `ft`,
/// properties `offset`, `inner thickness`, `outer thickness`): the slab
/// `|sdf − fo·offset − ft·(outer − inner)/2| − ft·(outer + inner)/2`, which is negative between
/// `ft·inner` inside and `ft·outer` outside the offset surface.
#[must_use]
pub fn shell_sdf(
    sdf: f64,
    offset: f64,
    inner: f64,
    outer: f64,
    offset_factor: f64,
    thickness_factor: f64,
) -> f64 {
    ((sdf - offset_factor * offset) - thickness_factor * (outer - inner) / 2.0).abs()
        - thickness_factor * (outer + inner) / 2.0
}

// ---------------------------------------------------------------- coordinate mappers ----------------------------------------------------------------

/// `SphereUVW` (properties `radius`, `center`, `inverse`). Forward, with `d = p − center` and
/// `r = |d|`: `(atan2(d.y, d.x)/π, asin(d.z/r)/π, r − radius)`. Inverse, with
/// `ρ = w − radius`: `(cos(πu)·ρ·cos(πv), sin(πu)·ρ·cos(πv), sin(πv)·ρ) + center`.
#[must_use]
pub fn sphere_uvw(p: Point3D, radius: f64, center: Point3D, inverse: bool) -> Point3D {
    use std::f64::consts::PI;
    if inverse {
        let rho = p.z - radius;
        let (u, v) = (PI * p.x, PI * p.y);
        Point3D::new(
            u.cos() * rho * v.cos() + center.x,
            u.sin() * rho * v.cos() + center.y,
            v.sin() * rho + center.z,
        )
    } else {
        let d = p - center;
        let r = d.length();
        Point3D::new(
            d.y.atan2(d.x) * INV_PI,
            (d.z / r).asin() * INV_PI,
            r - radius,
        )
    }
}

/// `TorusUVW` (properties `center`, `ring radius`, `tube radius`), about the local Z axis:
/// with `q = sqrt(dx² + dy²) − ring`, `(atan2(dy, dx)/π, atan2(dz, q)/π, sqrt(q² + dz²) − tube)`.
#[must_use]
pub fn torus_uvw(p: Point3D, center: Point3D, ring: f64, tube: f64) -> Point3D {
    let d = p - center;
    let q = (d.x * d.x + d.y * d.y).sqrt() - ring;
    Point3D::new(
        d.y.atan2(d.x) / std::f64::consts::PI,
        d.z.atan2(q) / std::f64::consts::PI,
        (q * q + d.z * d.z).sqrt() - tube,
    )
}

/// `CylinderUVW` (properties `start point`, `end point`, `start radius`, `end radius`).
///
/// With `L = |end − start|`, the unit axis `u`, `d = p − start`, the axial length `t = d·u`
/// and `s = t/L`: the output is `(t, angle, w)`. The angle is measured about the axis in the
/// frame `e1 = normalize(h × u)`, `e2 = normalize(u × e1)` with the helper `h = (0, 0, 1)`
/// unless `|u.z| > 0.9` (or `L = 0`), where `h = (0, 1, 0)`. `w` is the distance to the axis
/// segment — to the start point when `s < 0` (or NaN), to the end point when `s > 1`,
/// otherwise radial — minus the blended radius `(1 − s)·start radius + s·end radius`
/// (`s` not clamped). A degenerate axis gives `(0, NaN, NaN)`.
#[must_use]
pub fn cylinder_uvw(
    p: Point3D,
    start: Point3D,
    end: Point3D,
    start_radius: f64,
    end_radius: f64,
) -> Point3D {
    let a = end - start;
    let len = a.length();
    let u = if len == 0.0 { Vector3D::ZERO } else { a / len };
    let h = if len == 0.0 || u.z.abs() > 0.9 {
        Vector3D::new(0.0, 1.0, 0.0)
    } else {
        Vector3D::new(0.0, 0.0, 1.0)
    };
    let e1 = normalize(h.cross(u));
    let e2 = normalize(u.cross(e1));
    let d = p - start;
    let t = d.dot(u);
    let s = t / len;
    // The twist is 0 for nodes built through the API, but a NaN `s` still propagates.
    let angle = d.dot(e2).atan2(d.dot(e1)) + s * 0.0;
    #[allow(clippy::neg_cmp_op_on_partial_ord)]
    let dist = if !(s >= 0.0) {
        (p - start).length()
    } else if s > 1.0 {
        (p - end).length()
    } else {
        (d - u * t).length()
    };
    let w = dist - ((1.0 - s) * start_radius + s * end_radius);
    Point3D::new(t, angle, w)
}

/// The `TransformCoords` matrix `M = T·Rx·Ry·Rz·S` (column vectors: scale, then rotate about
/// Z, Y and X, then translate), the rotation angles in degrees; with `inverse` set, `M⁻¹`.
/// A matrix with a NaN entry makes the node unusable (code 22).
#[must_use]
pub fn transform_coords_matrix(
    translation: Vector3D,
    rotation: Vector3D,
    scaling: Vector3D,
    inverse: bool,
) -> Matrix4 {
    const DEG: f64 = 0.017_453_292_519_943_295;
    let (sx, cx) = (rotation.x * DEG).sin_cos();
    let (sy, cy) = (rotation.y * DEG).sin_cos();
    let (sz, cz) = (rotation.z * DEG).sin_cos();
    let rx = Matrix4::from_rows([
        [1.0, 0.0, 0.0, 0.0],
        [0.0, cx, -sx, 0.0],
        [0.0, sx, cx, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ]);
    let ry = Matrix4::from_rows([
        [cy, 0.0, sy, 0.0],
        [0.0, 1.0, 0.0, 0.0],
        [-sy, 0.0, cy, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ]);
    let rz = Matrix4::from_rows([
        [cz, -sz, 0.0, 0.0],
        [sz, cz, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ]);
    // T·R·S written out entry by entry: the rotation columns scaled, the translation in the
    // last column. Multiplying the factors would turn an infinite translation into NaN
    // through 0·∞.
    let r = rx * (ry * rz);
    let s = [scaling.x, scaling.y, scaling.z];
    let t = [translation.x, translation.y, translation.z];
    let mut rows = [[0.0, 0.0, 0.0, 1.0]; 4];
    for (i, row) in rows.iter_mut().take(3).enumerate() {
        for j in 0..3 {
            row[j] = r.m[i][j] * s[j];
        }
        row[3] = t[i];
    }
    let m = Matrix4::from_rows(rows);
    if inverse { m.inverse() } else { m }
}

/// Whether any entry of the matrix is NaN.
#[must_use]
pub fn matrix_has_nan(m: &Matrix4) -> bool {
    m.m.iter().flatten().any(|v| v.is_nan())
}

/// `TransformCoords` (properties `translation`, `rotation` in degrees, `scaling`, `inverse`,
/// default true): the point mapped by [`transform_coords_matrix`].
#[must_use]
pub fn transform_coords(
    p: Point3D,
    translation: Vector3D,
    rotation: Vector3D,
    scaling: Vector3D,
    inverse: bool,
) -> Point3D {
    transform_coords_matrix(translation, rotation, scaling, inverse).transform_point(p)
}

// ---------------------------------------------------------------- functions ----------------------------------------------------------------

/// A formula that does not compile makes the node unusable (outcome 22).
fn formula_error(_: formula::FormulaError) -> VolumeError {
    VolumeError::BadProperty
}

/// `FunctionScalarToScalar` (input `x`, property `function`).
pub fn function_scalar_to_scalar(x: f64, function: &str) -> Result<f64, VolumeError> {
    let mut env = FormulaEnv::new();
    env.bind("x", x);
    formula::evaluate(function, &env).map_err(formula_error)
}

/// `FunctionBinaryScalar` (inputs `x`, `y`, property `function`).
pub fn function_binary_scalar(x: f64, y: f64, function: &str) -> Result<f64, VolumeError> {
    let mut env = FormulaEnv::new();
    env.bind("x", x);
    env.bind("y", y);
    formula::evaluate(function, &env).map_err(formula_error)
}

/// The environment binding `x`, `y`, `z` to the components of a point.
fn xyz_env(p: Point3D) -> FormulaEnv {
    let mut env = FormulaEnv::new();
    env.bind("x", p.x);
    env.bind("y", p.y);
    env.bind("z", p.z);
    env
}

/// `FunctionVectorToScalar` (input `xyz`, property `function`): binds `x`, `y`, `z`.
pub fn function_vector_to_scalar(p: Point3D, function: &str) -> Result<f64, VolumeError> {
    formula::evaluate(function, &xyz_env(p)).map_err(formula_error)
}

/// `FunctionVectorToVector` (input `xyz`, properties `x`, `y`, `z`): each formula binds
/// `x`, `y`, `z`.
pub fn function_vector_to_vector(
    p: Point3D,
    fx: &str,
    fy: &str,
    fz: &str,
) -> Result<Point3D, VolumeError> {
    let env = xyz_env(p);
    let f = |s: &str| formula::evaluate(s, &env).map_err(formula_error);
    Ok(Point3D::new(f(fx)?, f(fy)?, f(fz)?))
}

/// `FunctionVectorToColor` (input `xyz`, properties `r`, `g`, `b`, `a`): each formula binds
/// `x`, `y`, `z`.
pub fn function_vector_to_color(
    p: Point3D,
    fr: &str,
    fg: &str,
    fb: &str,
    fa: &str,
) -> Result<Color, VolumeError> {
    formula::evaluate_color(fr, fg, fb, fa, &xyz_env(p)).map_err(formula_error)
}

/// `FunctionBinaryVectorScalar` (inputs `xyz` and `t`, properties `x`, `y`, `z`): each
/// formula binds `x`, `y`, `z` and `t`.
pub fn function_binary_vector_scalar(
    p: Point3D,
    t: f64,
    fx: &str,
    fy: &str,
    fz: &str,
) -> Result<Point3D, VolumeError> {
    let mut env = xyz_env(p);
    env.bind("t", t);
    let f = |s: &str| formula::evaluate(s, &env).map_err(formula_error);
    Ok(Point3D::new(f(fx)?, f(fy)?, f(fz)?))
}

// ---------------------------------------------------------------- operators ----------------------------------------------------------------

/// The operations of the `BinaryOperator*` nodes' `op` property.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BinaryOp {
    /// `add`: `a′ + b′`.
    Add,
    /// `subtract`: `a′ − b′`.
    Subtract,
    /// `multiply`: `a′·b′`.
    Multiply,
    /// `minimum`: `b′` when `a′ > b′`, otherwise `a′`.
    Minimum,
    /// `maximum`: `b′` when `b′ > a′`, otherwise `a′`.
    Maximum,
}

impl BinaryOp {
    /// The operation for an `op` name, matched exactly.
    #[must_use]
    pub fn from_name(name: &str) -> Option<Self> {
        Some(match name {
            "add" => Self::Add,
            "subtract" => Self::Subtract,
            "multiply" => Self::Multiply,
            "minimum" => Self::Minimum,
            "maximum" => Self::Maximum,
            _ => return None,
        })
    }

    fn apply(self, a: f64, b: f64) -> f64 {
        match self {
            Self::Add => a + b,
            Self::Subtract => a - b,
            Self::Multiply => a * b,
            Self::Minimum => {
                if a > b {
                    b
                } else {
                    a
                }
            }
            Self::Maximum => {
                if b > a {
                    b
                } else {
                    a
                }
            }
        }
    }
}

/// `BinaryOperatorScalar`: `op(strengthA·a, strengthB·b)`.
#[must_use]
pub fn binary_operator_scalar(
    a: f64,
    b: f64,
    op: BinaryOp,
    strength_a: f64,
    strength_b: f64,
) -> f64 {
    op.apply(strength_a * a, strength_b * b)
}

/// `BinaryOperatorVector`: the scalar operation per component.
#[must_use]
pub fn binary_operator_vector(
    a: Vector3D,
    b: Vector3D,
    op: BinaryOp,
    strength_a: f64,
    strength_b: f64,
) -> Vector3D {
    let f = |x: f64, y: f64| binary_operator_scalar(x, y, op, strength_a, strength_b);
    Vector3D::new(f(a.x, b.x), f(a.y, b.y), f(a.z, b.z))
}

/// `BinaryOperatorColor`: the scalar operation per channel.
#[must_use]
pub fn binary_operator_color(
    a: Color,
    b: Color,
    op: BinaryOp,
    strength_a: f64,
    strength_b: f64,
) -> Color {
    let f = |x: f64, y: f64| binary_operator_scalar(x, y, op, strength_a, strength_b);
    Color::new(f(a.r, b.r), f(a.g, b.g), f(a.b, b.b), f(a.a, b.a))
}

/// `MultiplyScalar`: `a · b`.
#[must_use]
pub fn multiply_scalar(a: f64, b: f64) -> f64 {
    a * b
}

/// `MultiplyVector`: the vector scaled by the scalar `b`.
#[must_use]
pub fn multiply_vector(a: Vector3D, b: f64) -> Vector3D {
    Vector3D::new(a.x * b, a.y * b, a.z * b)
}

/// `MultiplyColor`: the four channels scaled by the scalar `b`.
#[must_use]
pub fn multiply_color(a: Color, b: f64) -> Color {
    Color::new(a.r * b, a.g * b, a.b * b, a.a * b)
}

// ---------------------------------------------------------------- constants / combine / split ----------------------------------------------------------------

/// `ConstantScalar` / `ConstantVector` / `ConstantColor`: the value property passes
/// through unchanged.
#[must_use]
pub fn constant_scalar(value: f64) -> f64 {
    value
}

/// `CombineScalarsToVector`.
#[must_use]
pub fn combine_scalars_to_vector(x: f64, y: f64, z: f64) -> Point3D {
    Point3D::new(x, y, z)
}

/// `CombineScalarsToColor`.
#[must_use]
pub fn combine_scalars_to_color(r: f64, g: f64, b: f64, a: f64) -> Color {
    Color::new(r, g, b, a)
}

/// `SplitVectorToScalars`: `(x, y, z)`.
#[must_use]
pub fn split_vector_to_scalars(p: Point3D) -> (f64, f64, f64) {
    (p.x, p.y, p.z)
}

/// `SplitColorToScalars`: `(r, g, b, a)`.
#[must_use]
pub fn split_color_to_scalars(c: Color) -> (f64, f64, f64, f64) {
    (c.r, c.g, c.b, c.a)
}

// ---------------------------------------------------------------- mapping ----------------------------------------------------------------

/// `ControlPointMapScalarToScalar`: evaluates the stored scalar map at the input.
#[must_use]
pub fn control_point_map_scalar_to_scalar(map: &ControlPointMap<f64>, input: f64) -> f64 {
    map.evaluate(input)
}

/// `ControlPointMapScalarToColor`: evaluates the stored colour map at the input.
#[must_use]
pub fn control_point_map_scalar_to_color(map: &ControlPointMap<Color>, input: f64) -> Color {
    map.evaluate(input)
}

/// The shapes of `FalloffMapping`'s `shape` property, each a function of the normalised
/// distance `x` that is 1 at `x ≤ 0`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FalloffShape {
    /// `linear`: `1 − x`.
    Linear,
    /// `cosine`: `0.5·cos(πx) + 0.5` on `(0, 1)`.
    Cosine,
    /// `gaussian`: `exp(−5x²)` for `x > 0`.
    Gaussian,
    /// `bump`: `exp(1 − 1/(1 − x²))` on `(0, 1)`.
    Bump,
    /// `logistic`: `1/(1 + exp(50(x − 0.5)))`.
    Logistic,
    /// `polynomial 3`: `2x³ − 3x² + 1` on `(0, 1)`.
    Polynomial3,
    /// `step`: 1 below `x = 1`, otherwise 0.
    Step,
    /// `inverse`: `1/(1 + |50x|)` for `x ≥ 0`.
    Inverse,
    /// `inverse square`: `1/(1 + (20x)²)` for `x ≥ 0`.
    InverseSquare,
    /// `arc`: `sqrt(1 − x²)` on `(0, 1)`.
    Arc,
    /// `quadric`: `(1 − x²)²` on `(0, 1)`.
    Quadric,
    /// `identity`: `x`.
    Identity,
    /// `zero`: 0.
    Zero,
    /// `one`: 1.
    One,
}

impl FalloffShape {
    /// The shape for a `shape` name, matched exactly.
    #[must_use]
    pub fn from_name(name: &str) -> Option<Self> {
        Some(match name {
            "linear" => Self::Linear,
            "cosine" => Self::Cosine,
            "gaussian" => Self::Gaussian,
            "bump" => Self::Bump,
            "logistic" => Self::Logistic,
            "polynomial 3" => Self::Polynomial3,
            "step" => Self::Step,
            "inverse" => Self::Inverse,
            "inverse square" => Self::InverseSquare,
            "arc" => Self::Arc,
            "quadric" => Self::Quadric,
            "identity" => Self::Identity,
            "zero" => Self::Zero,
            "one" => Self::One,
            _ => return None,
        })
    }

    fn value(self, x: f64) -> f64 {
        let unit = |f: fn(f64) -> f64| {
            if x <= 0.0 {
                1.0
            } else if x >= 1.0 {
                0.0
            } else {
                f(x)
            }
        };
        match self {
            Self::Linear => 1.0 - x,
            Self::Cosine => unit(|x| 0.5 * (std::f64::consts::PI * x).cos() + 0.5),
            Self::Gaussian => {
                if x <= 0.0 {
                    1.0
                } else {
                    (-5.0 * x * x).exp()
                }
            }
            Self::Bump => unit(|x| (1.0 - 1.0 / (1.0 - x * x)).exp()),
            Self::Logistic => 1.0 / (1.0 + (50.0 * (x - 0.5)).exp()),
            Self::Polynomial3 => unit(|x| ((2.0 * x) * x - 3.0 * x) * x + 1.0),
            Self::Step => {
                if x < 1.0 {
                    1.0
                } else {
                    0.0
                }
            }
            Self::Inverse => {
                if x < 0.0 {
                    1.0
                } else {
                    1.0 / (1.0 + (50.0 * x).abs())
                }
            }
            Self::InverseSquare => {
                if x < 0.0 {
                    1.0
                } else {
                    1.0 / (1.0 + (20.0 * x) * (20.0 * x))
                }
            }
            Self::Arc => unit(|x| (1.0 - x * x).sqrt()),
            Self::Quadric => unit(|x| {
                let u = 1.0 - x * x;
                u * u
            }),
            Self::Identity => x,
            Self::Zero => 0.0,
            Self::One => 1.0,
        }
    }
}

/// `FalloffMapping` (properties `range`, `offset`, `peak density`, `base density`,
/// `hollow`, `shape`): `x = (input − offset)/range` (0 when `range` is 0), made symmetric
/// (`|x|`) when `hollow`; the shape value clamped to `[0, 1]` (NaN counts as 1) maps to
/// `base + v·(peak − base)`.
#[must_use]
pub fn falloff_mapping(
    input: f64,
    range: f64,
    offset: f64,
    peak: f64,
    base: f64,
    hollow: bool,
    shape: FalloffShape,
) -> f64 {
    let inv = if range == 0.0 { 0.0 } else { 1.0 / range };
    let mut x = (input - offset) * inv;
    if hollow {
        x = x.abs();
    }
    let v = shape.value(x).clamp(0.0, 1.0);
    let v = if v.is_nan() { 1.0 } else { v };
    v * (peak - base) + base
}

/// `SineWaveVectorScalar` (properties `direction`, `amplitude`, `wavelength`, `shift`,
/// `cosine`): `amplitude·sin(2π·(p·n − shift′)/wavelength)` with `n` the normalised direction
/// and `shift′ = shift − wavelength/4` when `cosine` is set (which turns the sine into a
/// cosine), otherwise `shift`. A zero wavelength or direction makes the node unusable
/// (code 22).
#[must_use]
pub fn sine_wave_vector_scalar(
    p: Point3D,
    direction: Vector3D,
    amplitude: f64,
    wavelength: f64,
    shift: f64,
    cosine: bool,
) -> f64 {
    let n = normalize(direction);
    let shift = if cosine {
        shift - wavelength / 4.0
    } else {
        shift
    };
    amplitude
        * ((((p.y * n.y + p.x * n.x) + p.z * n.z) - shift) * std::f64::consts::TAU / wavelength)
            .sin()
}

// ---------------------------------------------------------------- referenced geometry ----------------------------------------------------------------

/// The point a referenced-geometry node queries: `(T_target⁻¹ · T_source) · p`, an unset
/// source counting as the identity and an unset target skipping its inverse.
#[must_use]
pub fn referenced_point(p: Point3D, source: Option<&Matrix4>, target: Option<&Matrix4>) -> Point3D {
    let q = source.map_or(p, |m| m.transform_point(p));
    target.map_or(q, |m| m.inverse().transform_point(q))
}

/// The `distance type` of `ReferencedGeometrySDF` applied to a signed distance: 0 the
/// distance, 1 its magnitude, 2 its positive part (NaN stays NaN); any other type gives no
/// value.
#[must_use]
pub fn apply_distance_type(d: f64, distance_type: i64) -> Option<f64> {
    match distance_type {
        0 => Some(d),
        1 => Some(d.abs()),
        2 => Some(if d.is_nan() { d } else { d.max(0.0) }),
        _ => None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn close(a: f64, b: f64, tol: f64) -> bool {
        (a - b).abs() <= tol
    }

    #[test]
    fn noise_hash_reference_values() {
        assert_eq!(noise_hash(0.0, 0.0, 0.0, 0.0), [0.5778846002358478; 3]);
        let h = noise_hash(1.0, 2.0, 3.0, 0.0);
        assert!(close(h[0], 0.9494795518112369, 1e-12), "{h:?}");
        assert!(close(h[1], 0.3399223427986726, 1e-12), "{h:?}");
        assert!(close(h[2], 0.44318489055785903, 1e-12), "{h:?}");
        let h = noise_hash(0.5, 0.5, 0.5, 1.0);
        assert!(
            h.iter().all(|v| close(*v, 0.3323718353785807, 1e-12)),
            "{h:?}"
        );
    }

    #[test]
    fn perlin_noise_values() {
        let d = PerlinParams::default();
        let cases = [
            ((0.1, 0.2, 0.3), 0.0015891161266556597),
            ((0.25, 0.25, 0.25), 0.06777225443605531),
            ((1.3, -0.7, 2.2), 0.06304187977971774),
            ((0.0, 0.0, 0.0), 0.0),
            ((0.5, 0.5, 0.5), 0.0),
        ];
        for ((x, y, z), want) in cases {
            let v = perlin_noise(Point3D::new(x, y, z), &d);
            assert!(close(v, want, 1e-9), "({x},{y},{z}): {v}");
        }
        let deep = PerlinParams {
            fractal_depth: 3,
            ..d.clone()
        };
        let v = perlin_noise(Point3D::new(1.3, -0.7, 2.2), &deep);
        assert!(close(v, 0.08303094575262857, 1e-9), "{v}");
        let custom = PerlinParams {
            amplitude: 2.0,
            stride: Vector3D::new(1.0, 1.0, 1.0),
            seed: 7,
            fractal_depth: 2,
            persistence: 0.5,
        };
        let v = perlin_noise(Point3D::new(0.1, 0.2, 0.3), &custom);
        assert!(close(v, -0.5395202937612191, 1e-9), "{v}");
        // No octaves, no value.
        let none = PerlinParams {
            fractal_depth: 0,
            ..d
        };
        assert_eq!(perlin_noise(Point3D::new(0.1, 0.2, 0.3), &none), 0.0);
    }

    #[test]
    fn perlin_noise_cell_values() {
        let d = CellNoiseParams::default();
        let cases = [
            ((0.1, 0.2, 0.3), -0.041330406366098),
            ((0.5, 0.5, 0.5), 0.029634105158462244),
            ((1.1, -0.2, 0.3), 0.12541585313642514),
            ((0.9, 0.95, 0.99), -0.017925624805857132),
        ];
        for ((x, y, z), want) in cases {
            let v = perlin_noise_cell(Point3D::new(x, y, z), &d);
            assert!(close(v, want, 1e-9), "({x},{y},{z}): {v}");
        }
        let deep = CellNoiseParams {
            fractal_depth: 2,
            ..d.clone()
        };
        let v = perlin_noise_cell(Point3D::new(0.1, 0.2, 0.3), &deep);
        assert!(close(v, -0.04761001844090837, 1e-9), "{v}");
        let counts = CellNoiseParams {
            count_x: 1,
            count_y: 2,
            count_z: 4,
            seed: 5,
            ..d
        };
        let v = perlin_noise_cell(Point3D::new(0.1, 0.2, 0.3), &counts);
        assert!(close(v, 0.05543388685941181, 1e-9), "{v}");
    }

    #[test]
    fn voronoi_noise_values() {
        let d = VoronoiParams::default();
        let f2 = VoronoiParams {
            f_number: 2,
            ..d.clone()
        };
        let l1 = VoronoiParams {
            manhattan: true,
            ..d.clone()
        };
        let cases = [
            (
                (0.1, 0.2, 0.3),
                [0.3782647256172775, 0.669619528752126, 0.6076615899815806],
            ),
            (
                (0.5, 0.5, 0.5),
                [0.13490008473567927, 0.8017290940888477, 0.23365380070754327],
            ),
            (
                (1.3, -0.7, 2.2),
                [0.7339768419363747, 0.8460951578156758, 1.0957592391234354],
            ),
        ];
        for ((x, y, z), want) in cases {
            let p = Point3D::new(x, y, z);
            for (prm, w) in [&d, &f2, &l1].into_iter().zip(want) {
                let v = voronoi_noise(p, prm);
                assert!(close(v, w, 1e-9), "({x},{y},{z}) {prm:?}: {v}");
            }
        }
        let deep = VoronoiParams {
            fractal_depth: 2,
            ..d.clone()
        };
        let v = voronoi_noise(Point3D::new(1.3, -0.7, 2.2), &deep);
        assert!(close(v, 0.9517859671398732, 1e-9), "{v}");
        let f0 = VoronoiParams {
            f_number: 0,
            ..d.clone()
        };
        let v = voronoi_noise(Point3D::new(0.1, 0.2, 0.3), &f0);
        assert!(close(v, 0.3782647256172775, 1e-9), "{v}");
        let stretched = VoronoiParams {
            stride: Vector3D::new(0.5, 1.0, 2.0),
            seed: 3,
            ..d
        };
        let v = voronoi_noise(Point3D::new(0.1, 0.2, 0.3), &stretched);
        assert!(close(v, 0.4962328621544413, 1e-9), "{v}");
    }

    #[test]
    fn voronoi_noise_cell_values() {
        let d = CellNoiseParams::default();
        let f2 = CellNoiseParams {
            f_number: 2,
            ..d.clone()
        };
        let l1 = CellNoiseParams {
            manhattan: true,
            ..d.clone()
        };
        let cases = [
            (
                (0.1, 0.2, 0.3),
                [0.14199658553022587, 0.2039249191304951, 0.20737179992138408],
            ),
            (
                (0.5, 0.5, 0.5),
                [
                    0.0022278334506307066,
                    0.35700684819891404,
                    0.003858720727293874,
                ],
            ),
            (
                (1.1, -0.2, 0.3),
                [0.22737360712891258, 0.2710361058759943, 0.33403690455803997],
            ),
        ];
        for ((x, y, z), want) in cases {
            let p = Point3D::new(x, y, z);
            for (prm, w) in [&d, &f2, &l1].into_iter().zip(want) {
                let v = voronoi_noise_cell(p, prm);
                assert!(close(v, w, 1e-9), "({x},{y},{z}) {prm:?}: {v}");
            }
        }
        let deep = CellNoiseParams {
            fractal_depth: 2,
            ..d
        };
        let v = voronoi_noise_cell(Point3D::new(0.1, 0.2, 0.3), &deep);
        assert!(close(v, 0.18235840957659613, 1e-9), "{v}");
    }

    #[test]
    fn smooth_minimum_kinds() {
        use SmoothKind::*;
        let kinds = [
            Root,
            Exponential,
            QuadraticPolynomial,
            Circular,
            CircularGeometrical,
            Sigmoid,
        ];
        let min_03_05 = [
            0.25857864376269046,
            0.2678071905112637,
            0.275,
            0.2783154664562525,
            0.3,
            0.26869647145006686,
        ];
        let max_03_05 = [
            0.5414213562373096,
            0.5321928094887363,
            0.525,
            0.5216845335437476,
            0.7166009757432319,
            0.5313035285499331,
        ];
        let equal = [-0.1, -0.1, -0.1, -0.1, -0.14142135623730956, -0.1];
        let apart = [
            -1.0307764064044151,
            -1.0014061372984695,
            -1.0,
            -1.0,
            -1.0,
            -1.0006711504016823,
        ];
        for (i, k) in kinds.into_iter().enumerate() {
            let v = smooth_minimum(0.3, 0.5, k, 0.1, false);
            assert!(close(v, min_03_05[i], 1e-12), "{k:?} min {v}");
            let v = smooth_minimum(0.3, 0.5, k, 0.1, true);
            assert!(close(v, max_03_05[i], 1e-12), "{k:?} max {v}");
            let v = smooth_minimum(0.0, 0.0, k, 0.1, false);
            assert!(close(v, equal[i], 1e-12), "{k:?} equal {v}");
            let v = smooth_minimum(1.0, -1.0, k, 0.25, false);
            assert!(close(v, apart[i], 1e-12), "{k:?} apart {v}");
        }
        assert_eq!(
            smooth_minimum(0.3, 0.5, Root, 0.0, false),
            0.30000000000000004
        );
        assert!(smooth_minimum(0.3, 0.5, Exponential, 0.0, false).is_nan());
        assert!(smooth_minimum(0.3, 0.3, Sigmoid, 0.0, false).is_nan());
        assert_eq!(SmoothKind::from_name("root"), Some(Root));
        assert_eq!(SmoothKind::from_name("Root"), None);
        assert_eq!(SmoothKind::from_name(""), None);
    }

    #[test]
    fn shell_slab_values() {
        assert!(close(
            shell_sdf(0.2, 0.1, 0.05, 0.02, 1.0, 1.0),
            0.08,
            1e-15
        ));
        assert!(close(shell_sdf(0.2, 0.1, 0.05, 0.02, 1.0, 0.0), 0.1, 1e-15));
        assert!(close(
            shell_sdf(0.2, 0.1, 0.05, 0.02, 2.0, 1.0),
            -0.02,
            1e-15
        ));
        // Default properties: offset 0, inner 0.1, outer 0.
        assert!(close(
            shell_sdf(-0.05, 0.0, 0.1, 0.0, 1.0, 1.0),
            -0.05,
            1e-15
        ));
        assert_eq!(shell_sdf(0.0, 0.0, 0.1, 0.0, 1.0, 1.0), 0.0);
    }

    fn close_p(p: Point3D, want: (f64, f64, f64), tol: f64) -> bool {
        close(p.x, want.0, tol) && close(p.y, want.1, tol) && close(p.z, want.2, tol)
    }

    #[test]
    fn sphere_and_torus_uvw() {
        let o = Point3D::ORIGIN;
        assert!(close_p(
            sphere_uvw(Point3D::new(0.0, 2.0, 0.0), 1.0, o, false),
            (0.5, 0.0, 1.0),
            1e-15
        ));
        let v = sphere_uvw(Point3D::new(1.0, 1.0, 1.0), 1.0, o, false);
        assert!(
            close_p(v, (0.25, 0.1959132760153037, 0.7320508075688772), 1e-15),
            "{v:?}"
        );
        let v = sphere_uvw(Point3D::new(0.5, 0.25, 2.0), 1.0, o, true);
        assert!(
            close_p(
                v,
                (
                    4.33e-17,
                    std::f64::consts::FRAC_1_SQRT_2,
                    0.7071067811865475
                ),
                1e-15
            ),
            "{v:?}"
        );
        let v = sphere_uvw(
            Point3D::new(0.5, 0.25, 3.0),
            1.0,
            Point3D::new(1.0, 1.0, 1.0),
            true,
        );
        assert!(
            close_p(v, (1.0, 2.414213562373095, 2.414213562373095), 1e-15),
            "{v:?}"
        );
        assert!(sphere_uvw(o, 1.0, o, false).y.is_nan());
        let v = torus_uvw(Point3D::new(0.0, 0.5, 0.1), o, 0.4, 0.1);
        assert!(
            close_p(v, (0.5, 0.25000000000000006, 0.0414213562373095), 1e-15),
            "{v:?}"
        );
        assert!(close_p(
            torus_uvw(Point3D::new(0.4, 0.0, 0.0), o, 0.4, 0.1),
            (0.0, 0.0, -0.1),
            1e-15
        ));
        assert!(close_p(
            torus_uvw(Point3D::new(-1.0, 0.0, 0.0), o, 0.4, 0.1),
            (1.0, 0.0, 0.5),
            1e-15
        ));
    }

    #[test]
    fn cylinder_uvw_values() {
        let s = Point3D::ORIGIN;
        let e = Point3D::new(0.0, 0.0, 1.0);
        let cases = [
            ((0.3, 0.0, 0.5), (0.5, 0.0, 0.2)),
            ((0.0, 0.2, 0.5), (0.5, std::f64::consts::FRAC_PI_2, 0.1)),
            (
                (0.1, 0.1, 1.5),
                (1.5, std::f64::consts::FRAC_PI_4, 0.4196152422706632),
            ),
            ((0.2, 0.0, -0.5), (-0.5, 0.0, 0.43851648071345045)),
        ];
        for ((x, y, z), want) in cases {
            let v = cylinder_uvw(Point3D::new(x, y, z), s, e, 0.1, 0.1);
            assert!(close_p(v, want, 1e-12), "({x},{y},{z}): {v:?}");
        }
        let v = cylinder_uvw(
            Point3D::new(1.0, 0.5, 0.25),
            s,
            Point3D::new(2.0, 0.0, 0.0),
            0.1,
            0.1,
        );
        assert!(
            close_p(v, (1.0, 0.4636476090008061, 0.4590169943749475), 1e-12),
            "{v:?}"
        );
        let v = cylinder_uvw(
            Point3D::new(0.5, 1.0, 1.0),
            Point3D::new(1.0, 1.0, 1.0),
            Point3D::new(1.0, 3.0, 1.0),
            0.2,
            0.4,
        );
        assert!(close_p(v, (0.0, 0.0, 0.3), 1e-12), "{v:?}");
        let deg = cylinder_uvw(Point3D::new(1.0, 0.0, 0.0), s, s, 0.1, 0.1);
        assert_eq!(deg.x, 0.0);
        assert!(deg.y.is_nan() && deg.z.is_nan());
    }

    #[test]
    fn transform_coords_degrees_and_order() {
        let one = Vector3D::new(1.0, 1.0, 1.0);
        let z90 = transform_coords(
            Point3D::new(1.0, 0.0, 0.0),
            Vector3D::ZERO,
            Vector3D::new(0.0, 0.0, 90.0),
            one,
            false,
        );
        assert!(close_p(z90, (0.0, 1.0, 0.0), 1e-15), "{z90:?}");
        let x90 = transform_coords(
            Point3D::new(0.0, 1.0, 0.0),
            Vector3D::ZERO,
            Vector3D::new(90.0, 0.0, 0.0),
            one,
            false,
        );
        assert!(close_p(x90, (0.0, 0.0, 1.0), 1e-15), "{x90:?}");
        // Z first, then X: +X → +Y → +Z.
        let zx = transform_coords(
            Point3D::new(1.0, 0.0, 0.0),
            Vector3D::ZERO,
            Vector3D::new(90.0, 0.0, 90.0),
            one,
            false,
        );
        assert!(close_p(zx, (0.0, 0.0, 1.0), 1e-15), "{zx:?}");
        let t = Vector3D::new(10.0, 20.0, 30.0);
        let r = Vector3D::new(30.0, 45.0, 60.0);
        let s = Vector3D::new(2.0, 3.0, 4.0);
        let p = Point3D::new(1.0, 2.0, 3.0);
        let fwd = transform_coords(p, t, r, s, false);
        assert!(
            close_p(
                fwd,
                (15.51815354125035, 18.371871607739923, 42.28410271177764),
                1e-12
            ),
            "{fwd:?}"
        );
        let inv = transform_coords(p, t, r, s, true);
        assert!(
            close_p(
                inv,
                (-11.644138049937808, -5.946812370187745, -4.133513940946614),
                1e-12
            ),
            "{inv:?}"
        );
        let shifted = transform_coords(p, Vector3D::new(1.0, 0.0, 0.0), Vector3D::ZERO, one, true);
        assert!(close_p(shifted, (0.0, 2.0, 3.0), 1e-15));
    }

    #[test]
    fn transform_coords_nan_matrices() {
        let z = Vector3D::ZERO;
        let m = |t: Vector3D, r: Vector3D, s: Vector3D, inv: bool| {
            matrix_has_nan(&transform_coords_matrix(t, r, s, inv))
        };
        let one = Vector3D::new(1.0, 1.0, 1.0);
        assert!(!m(z, z, one, true));
        assert!(m(z, z, Vector3D::new(0.0, 1.0, 1.0), true));
        assert!(m(z, z, Vector3D::ZERO, true));
        assert!(m(z, z, Vector3D::new(1e-200, 1e-200, 1e-200), true));
        assert!(!m(z, z, Vector3D::new(1e-300, 1.0, 1.0), true));
        assert!(!m(z, z, Vector3D::new(0.0, 1.0, 1.0), false));
        assert!(m(Vector3D::new(f64::NAN, 0.0, 0.0), z, one, false));
        assert!(!m(Vector3D::new(f64::INFINITY, 0.0, 0.0), z, one, false));
        assert!(m(Vector3D::new(f64::INFINITY, 0.0, 0.0), z, one, true));
        assert!(m(z, Vector3D::new(f64::INFINITY, 0.0, 0.0), one, false));
    }

    #[test]
    fn function_nodes_bind_their_variables() {
        assert_eq!(function_scalar_to_scalar(3.0, "x + 1").unwrap(), 4.0);
        assert_eq!(function_binary_scalar(3.0, 4.0, "x * y").unwrap(), 12.0);
        let p = Point3D::new(1.0, 2.0, 3.0);
        assert_eq!(function_vector_to_scalar(p, "x + y + z").unwrap(), 6.0);
        assert_eq!(function_vector_to_vector(p, "x", "y", "z").unwrap(), p);
        let c = function_vector_to_color(p, "x", "y", "z", "1").unwrap();
        assert_eq!(c, Color::new(1.0, 2.0, 3.0, 1.0));
        assert_eq!(
            function_binary_vector_scalar(p, 10.0, "x + t", "y", "z").unwrap(),
            Point3D::new(11.0, 2.0, 3.0)
        );
        // A formula that does not compile is outcome 22.
        let err = function_scalar_to_scalar(0.0, "").unwrap_err();
        assert_eq!(err, VolumeError::BadProperty);
    }

    #[test]
    fn operators_apply_the_strengths() {
        let ops = [
            (BinaryOp::Add, 7.0),
            (BinaryOp::Subtract, -5.0),
            (BinaryOp::Multiply, 6.0),
            (BinaryOp::Minimum, 1.0),
            (BinaryOp::Maximum, 6.0),
        ];
        for (op, want) in ops {
            assert_eq!(
                binary_operator_scalar(2.0, 3.0, op, 0.5, 2.0),
                want,
                "{op:?}"
            );
        }
        assert_eq!(
            binary_operator_vector(
                Vector3D::new(2.0, 1.0, 0.0),
                Vector3D::new(3.0, 1.0, 0.0),
                BinaryOp::Add,
                0.5,
                2.0
            ),
            Vector3D::new(7.0, 2.5, 0.0)
        );
        assert_eq!(
            binary_operator_color(
                Color::new(2.0, 2.0, 2.0, 2.0),
                Color::new(3.0, 3.0, 3.0, 3.0),
                BinaryOp::Maximum,
                0.5,
                2.0
            ),
            Color::new(6.0, 6.0, 6.0, 6.0)
        );
        // A tie or a NaN gives a′.
        assert_eq!(
            binary_operator_scalar(1.0, 1.0, BinaryOp::Minimum, 1.0, 1.0),
            1.0
        );
        assert!(binary_operator_scalar(f64::NAN, 1.0, BinaryOp::Minimum, 1.0, 1.0).is_nan());
        assert_eq!(BinaryOp::from_name("min"), None);
        assert_eq!(BinaryOp::from_name("Add"), None);
        assert_eq!(
            multiply_vector(Vector3D::new(1.0, 2.0, 3.0), 2.0),
            Vector3D::new(2.0, 4.0, 6.0)
        );
        assert_eq!(
            multiply_color(Color::new(0.5, 1.0, 0.25, 1.0), 2.0),
            Color::new(1.0, 2.0, 0.5, 2.0)
        );
    }

    #[test]
    fn combine_split_and_constants_round_trip() {
        assert_eq!(
            split_vector_to_scalars(combine_scalars_to_vector(1.0, 2.0, 3.0)),
            (1.0, 2.0, 3.0)
        );
        let c = combine_scalars_to_color(0.25, 0.5, 0.75, 1.0);
        assert_eq!(split_color_to_scalars(c), (0.25, 0.5, 0.75, 1.0));
        assert_eq!(constant_scalar(7.0), 7.0);
    }

    #[test]
    fn falloff_shapes() {
        use FalloffShape::*;
        let inputs = [-0.05, 0.0, 0.025, 0.05, 0.1];
        let table: [(FalloffShape, [f64; 5], f64); 12] = [
            (Quadric, [1.0, 1.0, 0.87890625, 0.5625, 0.0], 0.5625),
            (Linear, [1.0, 1.0, 0.75, 0.5, 0.0], 0.5),
            (Cosine, [1.0, 1.0, 0.853553390593274, 0.5, 0.0], 0.5),
            (
                Gaussian,
                [
                    1.0,
                    1.0,
                    0.731615628946642,
                    0.28650479686019,
                    0.006737946999085,
                ],
                0.28650479686019,
            ),
            (
                Bump,
                [1.0, 1.0, 0.935506985031618, 0.716531310573789, 0.0],
                0.716531310573789,
            ),
            (
                Logistic,
                [1.0, 0.999999999986112, 0.999996273360716, 0.5, 1.3888e-11],
                0.5,
            ),
            (Polynomial3, [1.0, 1.0, 0.84375, 0.5, 0.0], 0.5),
            (Step, [1.0, 1.0, 1.0, 1.0, 0.0], 1.0),
            (
                Inverse,
                [
                    1.0,
                    1.0,
                    0.074074074074074,
                    0.038461538461538,
                    0.019607843137255,
                ],
                0.038461538461538,
            ),
            (
                InverseSquare,
                [
                    1.0,
                    1.0,
                    0.038461538461538,
                    0.00990099009901,
                    0.002493765586035,
                ],
                0.00990099009901,
            ),
            (
                Arc,
                [1.0, 1.0, 0.968245836551854, 0.866025403784439, 0.0],
                0.866025403784439,
            ),
            (Identity, [0.0, 0.0, 0.25, 0.5, 1.0], 0.5),
        ];
        for (shape, outs, hollow) in table {
            for (input, want) in inputs.into_iter().zip(outs) {
                let v = falloff_mapping(input, 0.1, 0.0, 1.0, 0.0, false, shape);
                assert!(close(v, want, 1e-12), "{shape:?} {input}: {v}");
            }
            let v = falloff_mapping(-0.05, 0.1, 0.0, 1.0, 0.0, true, shape);
            assert!(close(v, hollow, 1e-12), "{shape:?} hollow: {v}");
        }
        assert_eq!(falloff_mapping(0.3, 0.1, 0.0, 0.8, 0.2, false, Zero), 0.2);
        assert_eq!(falloff_mapping(0.3, 0.1, 0.0, 0.8, 0.2, false, One), 0.8);
        let v = falloff_mapping(0.7, 0.5, 0.5, 0.8, 0.2, false, Quadric);
        assert!(close(v, 0.62336, 1e-12), "{v}");
        assert_eq!(
            falloff_mapping(0.3, 0.5, 0.5, 0.8, 0.2, false, Quadric),
            0.8
        );
        let v = falloff_mapping(0.3, 0.5, 0.5, 0.8, 0.2, true, Quadric);
        assert!(close(v, 0.62336, 1e-12), "{v}");
        assert_eq!(falloff_mapping(0.3, 0.0, 0.5, 1.0, 0.0, false, Linear), 1.0);
        assert_eq!(FalloffShape::from_name("Quadric"), None);
        assert_eq!(
            FalloffShape::from_name("inverse square"),
            Some(InverseSquare)
        );
    }

    #[test]
    fn sine_wave_values() {
        let x = Vector3D::new(1.0, 0.0, 0.0);
        let p = Point3D::new(0.3, 0.0, 0.0);
        assert!(close(
            sine_wave_vector_scalar(p, x, 1.0, 1.0, 0.0, false),
            0.9510565162951536,
            1e-15
        ));
        assert!(close(
            sine_wave_vector_scalar(p, x, 1.0, 1.0, 0.0, true),
            -0.30901699437494773,
            1e-15
        ));
        let q = Point3D::new(0.1, 0.2, 0.3);
        let y2 = Vector3D::new(0.0, 2.0, 0.0);
        assert!(close(
            sine_wave_vector_scalar(q, y2, 2.5, 0.8, 0.05, false),
            2.309698831278217,
            1e-12
        ));
        assert!(close(
            sine_wave_vector_scalar(q, y2, 2.5, 0.8, 0.05, true),
            0.9567085809127247,
            1e-12
        ));
        let d = Vector3D::new(1.0, 1.0, 1.0);
        assert!(close(
            sine_wave_vector_scalar(q, d, 1.0, 2.0, 0.1, false),
            0.6990873665253899,
            1e-12
        ));
        assert!(close(
            sine_wave_vector_scalar(q, d, 1.0, 2.0, 0.1, true),
            0.715036260594241,
            1e-12
        ));
    }

    #[test]
    fn referenced_point_and_distance_types() {
        let src = Matrix4::from_translation(Vector3D::new(1.0, 0.0, 0.0));
        let tgt = Matrix4::from_translation(Vector3D::new(0.0, 2.0, 0.0));
        let o = Point3D::ORIGIN;
        assert_eq!(referenced_point(o, None, None), o);
        assert_eq!(
            referenced_point(o, Some(&src), None),
            Point3D::new(1.0, 0.0, 0.0)
        );
        assert_eq!(
            referenced_point(o, Some(&src), Some(&tgt)),
            Point3D::new(1.0, -2.0, 0.0)
        );
        assert_eq!(apply_distance_type(-1.0, 0), Some(-1.0));
        assert_eq!(apply_distance_type(-1.0, 1), Some(1.0));
        assert_eq!(apply_distance_type(-1.0, 2), Some(0.0));
        assert!(apply_distance_type(f64::NAN, 2).unwrap().is_nan());
        assert_eq!(apply_distance_type(1.0, 3), None);
    }
}
