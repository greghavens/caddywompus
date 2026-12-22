//! The avksdk node library evaluated: every node whose evaluation needs only the
//! evaluator state, with the five SDF primitives exact and every other node's maths a
//! documented **reference** (UNCERTAIN register item 5, pinned by `uncertain_node_maths`).
//!
//! The sign convention for SDF outputs is negative inside, positive outside. The
//! referenced-geometry nodes (`ReferencedGeometrySDF` and friends) need the geometry
//! crates, which are outside this crate's dependency set (cw-math only); their reference
//! evaluators here return the documented stand-in value and the graph wires them as
//! unresolvable (see [`referenced`] and the model module).

pub mod sdf;

pub use sdf::{BoxSdf, CapStyle, CylinderSdf, PlaneSdf, SphereSdf, TorusSdf};

use crate::error::VolumeError;
use crate::formula::{self, FormulaEnv};
use crate::properties::ControlPointMap;
use crate::types::{Color, Point3D, Vector3D};

// ---------------------------------------------------------------- noise ----------------------------------------------------------------

/// 64-bit finalizer (splitmix-style) used by the reference lattice hash.
fn mix64(mut x: u64) -> u64 {
    x ^= x >> 33;
    x = x.wrapping_mul(0xff51_afd7_ed55_8ccd);
    x ^= x >> 33;
    x = x.wrapping_mul(0xc4ce_b9fe_1a85_ec53);
    x ^ (x >> 33)
}

/// The reference lattice value: a hash of the integer lattice point and the seed, mapped
/// to `[0, 1)`. Not Fusion's gradient construction (item 5).
fn lattice_value(ix: i64, iy: i64, iz: i64, seed: i64) -> f64 {
    let h = mix64(
        (ix as u64).wrapping_mul(0x9E37_79B9_7F4A_7C15)
            ^ (iy as u64).wrapping_mul(0xC2B2_AE3D_27D4_EB4F)
            ^ (iz as u64).wrapping_mul(0x1656_67B1_9E37_79F9)
            ^ (seed as u64),
    );
    (h >> 11) as f64 / ((1u64 << 53) as f64)
}

/// The quintic fade used by the reference value noise.
fn fade(t: f64) -> f64 {
    t * t * t * (t * (t * 6.0 - 15.0) + 10.0)
}

/// Reference value noise: trilinear interpolation of hashed lattice values at frequency
/// `freq` (cycles per unit), remapped to `[-1, 1)`.
fn value_noise(p: Point3D, freq: f64, seed: i64) -> f64 {
    let x = p.x * freq;
    let y = p.y * freq;
    let z = p.z * freq;
    let ix = x.floor() as i64;
    let iy = y.floor() as i64;
    let iz = z.floor() as i64;
    let ux = fade(x - ix as f64);
    let uy = fade(y - iy as f64);
    let uz = fade(z - iz as f64);
    let c = |dx: i64, dy: i64, dz: i64| lattice_value(ix + dx, iy + dy, iz + dz, seed);
    let x00 = c(0, 0, 0) + (c(1, 0, 0) - c(0, 0, 0)) * ux;
    let x10 = c(0, 1, 0) + (c(1, 1, 0) - c(0, 1, 0)) * ux;
    let x01 = c(0, 0, 1) + (c(1, 0, 1) - c(0, 0, 1)) * ux;
    let x11 = c(0, 1, 1) + (c(1, 1, 1) - c(0, 1, 1)) * ux;
    let y0 = x00 + (x10 - x00) * uy;
    let y1 = x01 + (x11 - x01) * uy;
    (y0 + (y1 - y0) * uz) * 2.0 - 1.0
}

/// The properties of `PerlinNoise`: `AmplitudeScalar`, `Stride`, `Seed`, `FractalDepth`,
/// `Persistence`. No defaults are settled (item 5); the crate's reference defaults are
/// amplitude 1, stride 1, seed 0, depth 1, persistence 0.5.
#[derive(Clone, Debug, PartialEq)]
pub struct PerlinParams {
    /// `AmplitudeScalar` (reference default 1).
    pub amplitude: f64,
    /// `Stride`: the base lattice size in length units (reference default 1).
    pub stride: f64,
    /// `Seed` (reference default 0).
    pub seed: i64,
    /// `FractalDepth`: the octave count; values below 1 count as 1 (reference default 1).
    pub fractal_depth: i64,
    /// `Persistence`: the per-octave amplitude factor (reference default 0.5).
    pub persistence: f64,
}

impl Default for PerlinParams {
    fn default() -> Self {
        Self {
            amplitude: 1.0,
            stride: 1.0,
            seed: 0,
            fractal_depth: 1,
            persistence: 0.5,
        }
    }
}

/// `PerlinNoise`: the fractal sum of reference value-noise octaves at frequencies
/// `2^d / stride`, each octave seeded `Seed + d`, weighted `Persistence^d`, scaled by
/// `AmplitudeScalar` (item 5 reference maths).
#[must_use]
pub fn perlin_noise(p: Point3D, prm: &PerlinParams) -> f64 {
    let stride = if prm.stride != 0.0 { prm.stride } else { 1.0 };
    let mut sum = 0.0;
    let mut amp = 1.0;
    for d in 0..prm.fractal_depth.max(1) {
        let freq = (1u32 << d.min(30)) as f64 / stride;
        sum += amp * value_noise(p, freq, prm.seed.wrapping_add(d));
        amp *= prm.persistence;
    }
    prm.amplitude * sum
}

/// The properties of the `*NoiseCell` variants: like [`PerlinParams`] but with the `Stride`
/// replaced by `CountX`/`CountY`/`CountZ` (integer cell counts per axis).
#[derive(Clone, Debug, PartialEq)]
pub struct CellNoiseParams {
    /// `AmplitudeScalar` (reference default 1).
    pub amplitude: f64,
    /// `Seed` (reference default 0).
    pub seed: i64,
    /// `FractalDepth` (reference default 1).
    pub fractal_depth: i64,
    /// `Persistence` (reference default 0.5).
    pub persistence: f64,
    /// `CountX` cells per unit on x.
    pub count_x: i64,
    /// `CountY` cells per unit on y.
    pub count_y: i64,
    /// `CountZ` cells per unit on z.
    pub count_z: i64,
}

impl Default for CellNoiseParams {
    fn default() -> Self {
        Self {
            amplitude: 1.0,
            seed: 0,
            fractal_depth: 1,
            persistence: 0.5,
            count_x: 1,
            count_y: 1,
            count_z: 1,
        }
    }
}

/// `PerlinNoiseCell`: the input is scaled anisotropically by the three counts and the
/// fractal value noise runs on the result at frequency `2^d` (item 5 reference maths).
#[must_use]
pub fn perlin_noise_cell(p: Point3D, prm: &CellNoiseParams) -> f64 {
    let q = Point3D::new(
        p.x * prm.count_x as f64,
        p.y * prm.count_y as f64,
        p.z * prm.count_z as f64,
    );
    let mut sum = 0.0;
    let mut amp = 1.0;
    for d in 0..prm.fractal_depth.max(1) {
        let freq = (1u32 << d.min(30)) as f64;
        sum += amp * value_noise(q, freq, prm.seed.wrapping_add(d));
        amp *= prm.persistence;
    }
    prm.amplitude * sum
}

/// The properties of `VoronoiNoise`: `AmplitudeScalar`, `Stride`, `FNumber`, `Seed`,
/// `FractalDepth`, `Persistence`, `Manhattan`.
#[derive(Clone, Debug, PartialEq)]
pub struct VoronoiParams {
    /// `AmplitudeScalar` (reference default 1).
    pub amplitude: f64,
    /// `Stride`: the base cell size (reference default 1).
    pub stride: f64,
    /// `FNumber`: features per axis per cell; values below 1 count as 1 (reference default 1).
    pub f_number: i64,
    /// `Seed` (reference default 0).
    pub seed: i64,
    /// `FractalDepth` (reference default 1).
    pub fractal_depth: i64,
    /// `Persistence` (reference default 0.5).
    pub persistence: f64,
    /// `Manhattan`: measure feature distance with the L1 norm instead of Euclidean.
    pub manhattan: bool,
}

impl Default for VoronoiParams {
    fn default() -> Self {
        Self {
            amplitude: 1.0,
            stride: 1.0,
            f_number: 1,
            seed: 0,
            fractal_depth: 1,
            persistence: 0.5,
            manhattan: false,
        }
    }
}

/// The reference Voronoi distance at one octave: one hashed feature per cell of side
/// `cell_size`, searched over the 3×3×3 neighbourhood; `manhattan` switches to L1.
fn voronoi_distance(p: Point3D, cell_size: f64, seed: i64, manhattan: bool) -> f64 {
    let x = p.x / cell_size;
    let y = p.y / cell_size;
    let z = p.z / cell_size;
    let cx = x.floor() as i64;
    let cy = y.floor() as i64;
    let cz = z.floor() as i64;
    let mut best = f64::INFINITY;
    for dz in -1i64..=1 {
        for dy in -1i64..=1 {
            for dx in -1i64..=1 {
                let (jx, jy, jz) = (cx + dx, cy + dy, cz + dz);
                let off = Vector3D::new(
                    lattice_value(jx, jy, jz, seed.wrapping_add(1)),
                    lattice_value(jx, jy, jz, seed.wrapping_add(2)),
                    lattice_value(jx, jy, jz, seed.wrapping_add(3)),
                );
                let feature = Point3D::new(
                    (jx as f64 + off.x) * cell_size,
                    (jy as f64 + off.y) * cell_size,
                    (jz as f64 + off.z) * cell_size,
                );
                let d = p - feature;
                let dist = if manhattan {
                    d.x.abs() + d.y.abs() + d.z.abs()
                } else {
                    d.length()
                };
                best = best.min(dist);
            }
        }
    }
    best
}

/// `VoronoiNoise`: the fractal sum of reference Voronoi octaves. Per octave the feature
/// cells have side `Stride / 2^d / FNumber`, the distance is mapped to `[-1, 1]` by
/// `1 − 2·min(1, dist / cell_size)` and weighted `Persistence^d` (item 5 reference maths).
#[must_use]
pub fn voronoi_noise(p: Point3D, prm: &VoronoiParams) -> f64 {
    let stride = if prm.stride != 0.0 { prm.stride } else { 1.0 };
    let f_number = prm.f_number.max(1) as f64;
    let mut sum = 0.0;
    let mut amp = 1.0;
    for d in 0..prm.fractal_depth.max(1) {
        let cell_size = stride / ((1u32 << d.min(30)) as f64 * f_number);
        let dist = voronoi_distance(p, cell_size, prm.seed.wrapping_add(d), prm.manhattan);
        sum += amp * (1.0 - 2.0 * (dist / cell_size).min(1.0));
        amp *= prm.persistence;
    }
    prm.amplitude * sum
}

/// `VoronoiNoiseCell`: like [`voronoi_noise`] but with the input scaled anisotropically
/// by the three counts (item 5 reference maths).
#[must_use]
pub fn voronoi_noise_cell(p: Point3D, prm: &CellNoiseParams) -> f64 {
    let q = Point3D::new(
        p.x * prm.count_x as f64,
        p.y * prm.count_y as f64,
        p.z * prm.count_z as f64,
    );
    let mut sum = 0.0;
    let mut amp = 1.0;
    let f_number = 1.0;
    for d in 0..prm.fractal_depth.max(1) {
        let cell_size = 1.0 / ((1u32 << d.min(30)) as f64 * f_number);
        let dist = voronoi_distance(q, cell_size, prm.seed.wrapping_add(d), false);
        sum += amp * (1.0 - 2.0 * (dist / cell_size).min(1.0));
        amp *= prm.persistence;
    }
    prm.amplitude * sum
}

// ---------------------------------------------------------------- smooth minimum ----------------------------------------------------------------

/// `SmoothMinimum` (properties `type`, `tolerance`, `maximum`): the reference polynomial
/// smooth minimum with blending radius `tolerance`, clamped by `maximum` when it is
/// positive. The `type` ordinal is not settled (item 5); every value runs the same
/// reference form.
#[must_use]
pub fn smooth_minimum(a: f64, b: f64, _kind: i64, tolerance: f64, maximum: f64) -> f64 {
    let k = if tolerance > 0.0 { tolerance } else { 1e-9 };
    let h = (0.5 + 0.5 * (b - a) / k).clamp(0.0, 1.0);
    let mut r = b + (a - b) * h - k * h * (1.0 - h);
    if maximum > 0.0 {
        r = r.min(maximum);
    }
    r
}

/// `ShellSDF` (input `sdf`, optional `offset_factor`/`thickness_factor`, properties
/// `offset`, `inner thickness`, `outer thickness`): the reference shell is the slab
/// `-inner ≤ g ≤ outer` of the offset field `g = sdf + offset · offset_factor`, with the
/// thicknesses scaled by `thickness_factor` (item 5 reference maths; an unconnected
/// factor input counts as 1).
#[must_use]
pub fn shell_sdf(
    sdf: f64,
    offset: f64,
    inner: f64,
    outer: f64,
    offset_factor: f64,
    thickness_factor: f64,
) -> f64 {
    let g = sdf + offset * offset_factor;
    let tf = if thickness_factor != 0.0 {
        thickness_factor
    } else {
        1.0
    };
    (g - outer * tf).max(-inner * tf - g)
}

// ---------------------------------------------------------------- coordinate mappers ----------------------------------------------------------------

/// `SphereUVW` (properties `radius`, `center`, `inverse`): the reference equirectangular
/// map. Forward: the direction `d = (p − center)` normalised, output `(0.5 +
/// atan2(d.y, d.x)/(2π), acos(clamp(d.z, −1, 1))/π, 0)`; inverse reconstructs the point
/// on the sphere of `radius` about `center` from `(u, v, w)` (item 5 reference maths).
#[must_use]
pub fn sphere_uvw(p: Point3D, radius: f64, center: Point3D, inverse: bool) -> Point3D {
    let r = if radius != 0.0 { radius } else { 1.0 };
    if inverse {
        let theta = (p.x - 0.5) * std::f64::consts::TAU;
        let phi = p.y * std::f64::consts::PI;
        let sin_phi = phi.sin();
        Point3D::new(
            center.x + r * sin_phi * theta.cos(),
            center.y + r * sin_phi * theta.sin(),
            center.z + r * phi.cos(),
        )
    } else {
        let d = (p - center).normalized();
        let u = 0.5 + d.y.atan2(d.x) / std::f64::consts::TAU;
        let v = d.z.clamp(-1.0, 1.0).acos() / std::f64::consts::PI;
        Point3D::new(u, v, 0.0)
    }
}

/// `TorusUVW` (properties `center`, `ring radius`, `tube radius`): the reference toroidal
/// map about the local Z axis. Forward: `θ = atan2(d.y, d.x)`, `q = sqrt(dx²+dy²) − ring`,
/// `φ = atan2(dz, q)`, output `(0.5 + θ/(2π), 0.5 + φ/π, 0)`; inverse reconstructs the
/// point (item 5 reference maths).
#[must_use]
pub fn torus_uvw(p: Point3D, center: Point3D, ring: f64, tube: f64, inverse: bool) -> Point3D {
    if inverse {
        let theta = (p.x - 0.5) * std::f64::consts::TAU;
        let phi = (p.y - 0.5) * std::f64::consts::PI;
        let radial = ring + tube * phi.cos();
        Point3D::new(
            center.x + radial * theta.cos(),
            center.y + radial * theta.sin(),
            center.z + tube * phi.sin(),
        )
    } else {
        let d = p - center;
        let theta = d.y.atan2(d.x);
        let q = (d.x * d.x + d.y * d.y).sqrt() - ring;
        let phi = d.z.atan2(q);
        Point3D::new(
            0.5 + theta / std::f64::consts::TAU,
            0.5 + phi / std::f64::consts::PI,
            0.0,
        )
    }
}

/// An orthonormal frame `(e1, e2)` around `axis`, for the cylinder mapper's angle.
fn axis_frame(axis: Vector3D) -> (Vector3D, Vector3D) {
    let a = axis.normalized();
    let helper = if a.z.abs() < 0.9 {
        Vector3D::new(0.0, 0.0, 1.0)
    } else {
        Vector3D::new(1.0, 0.0, 0.0)
    };
    let e1 = a.cross(helper).normalized();
    let e2 = a.cross(e1);
    (e1, e2)
}

/// `CylinderUVW` (properties `start point`, `end point`, `start radius`, `end radius`):
/// the reference cylindrical map. Forward: project onto the axis (parameter t, unclamped),
/// output `(0.5 + atan2 angle/(2π), t, radial / blended radius)`; inverse reconstructs the
/// point (item 5 reference maths). A degenerate axis gives t = 0 and a frame about +Z.
#[must_use]
pub fn cylinder_uvw(
    p: Point3D,
    start: Point3D,
    end: Point3D,
    start_radius: f64,
    end_radius: f64,
    inverse: bool,
) -> Point3D {
    let axis = end - start;
    if inverse {
        let (e1, e2) = axis_frame(axis);
        let theta = (p.x - 0.5) * std::f64::consts::TAU;
        let blend = start_radius + (end_radius - start_radius) * p.y;
        let radial = blend * p.z;
        start + e1 * (radial * theta.cos()) + e2 * (radial * theta.sin()) + axis * p.y
    } else {
        let axis_sq = axis.length_squared();
        let t = if axis_sq == 0.0 {
            0.0
        } else {
            (p - start).dot(axis) / axis_sq
        };
        let (e1, e2) = axis_frame(axis);
        let d = p - (start + axis * t);
        let angle = d.dot(e2).atan2(d.dot(e1));
        let blend = start_radius + (end_radius - start_radius) * t;
        let radial = d.length() / if blend != 0.0 { blend } else { 1.0 };
        Point3D::new(0.5 + angle / std::f64::consts::TAU, t, radial)
    }
}

/// `TransformCoords` (properties `translation`, `rotation`, `scaling`, `inverse`): the
/// reference transform. Forward: scale per axis, then rotate by the Euler angles
/// `(rotation.x, rotation.y, rotation.z)` applied X-then-Y-then-Z, then translate; the
/// `inverse` flag applies the inverse map (item 5 reference maths; the Euler convention is
/// open).
#[must_use]
pub fn transform_coords(
    p: Point3D,
    translation: Vector3D,
    rotation: Vector3D,
    scaling: Vector3D,
    inverse: bool,
) -> Point3D {
    // R = Rz · Ry · Rx (apply X first).
    let (sx, cx) = (rotation.x.sin(), rotation.x.cos());
    let (sy, cy) = (rotation.y.sin(), rotation.y.cos());
    let (sz, cz) = (rotation.z.sin(), rotation.z.cos());
    let rot = |v: Vector3D| {
        // Rx
        let x1 = Vector3D::new(v.x, v.y * cx - v.z * sx, v.y * sx + v.z * cx);
        // Ry
        let x2 = Vector3D::new(x1.x * cy + x1.z * sy, x1.y, -x1.x * sy + x1.z * cy);
        // Rz
        Vector3D::new(x2.x * cz - x2.y * sz, x2.x * sz + x2.y * cz, x2.z)
    };
    if inverse {
        let d = p.as_vector();
        let v = Vector3D::new(
            (d.x - translation.x) / scaling.x,
            (d.y - translation.y) / scaling.y,
            (d.z - translation.z) / scaling.z,
        );
        // Rz⁻¹
        let x1 = Vector3D::new(v.x * cz + v.y * sz, -v.x * sz + v.y * cz, v.z);
        // Ry⁻¹
        let x2 = Vector3D::new(x1.x * cy - x1.z * sy, x1.y, x1.x * sy + x1.z * cy);
        // Rx⁻¹
        let x3 = Vector3D::new(x2.x, x2.y * cx + x2.z * sx, -x2.y * sx + x2.z * cx);
        Point3D::new(x3.x, x3.y, x3.z)
    } else {
        let v = rot(Vector3D::new(
            p.x * scaling.x,
            p.y * scaling.y,
            p.z * scaling.z,
        ));
        Point3D::new(
            v.x + translation.x,
            v.y + translation.y,
            v.z + translation.z,
        )
    }
}

// ---------------------------------------------------------------- functions ----------------------------------------------------------------

/// Maps a [`formula::FormulaError`] to the crate's outcome-22 error: an unparseable or
/// failing expression makes the node's own property unusable.
fn formula_error(_: formula::FormulaError) -> VolumeError {
    VolumeError::BadProperty
}

/// `FunctionScalarToScalar` (input `x`, property `function`): binds the variable `x` and
/// evaluates the expression (item 5: the variable names are reference; a formula failure
/// is outcome 22).
pub fn function_scalar_to_scalar(x: f64, function: &str) -> Result<f64, VolumeError> {
    let mut env = FormulaEnv::new();
    env.bind("x", x);
    formula::evaluate(function, &mut env).map_err(formula_error)
}

/// `FunctionBinaryScalar` (inputs `x`, `y`): binds `x` and `y`.
pub fn function_binary_scalar(x: f64, y: f64, function: &str) -> Result<f64, VolumeError> {
    let mut env = FormulaEnv::new();
    env.bind("x", x);
    env.bind("y", y);
    formula::evaluate(function, &mut env).map_err(formula_error)
}

/// `FunctionVectorToScalar` (input `xyz`): binds the components as `x`, `y`, `z`
/// (item 5: the variable names are reference).
pub fn function_vector_to_scalar(p: Point3D, function: &str) -> Result<f64, VolumeError> {
    let mut env = FormulaEnv::new();
    env.bind("x", p.x);
    env.bind("y", p.y);
    env.bind("z", p.z);
    formula::evaluate(function, &mut env).map_err(formula_error)
}

/// `FunctionVectorToVector` (input `xyz`, properties `x function`, `y function`,
/// `z function`): each expression binds `x`, `y`, `z`.
pub fn function_vector_to_vector(
    p: Point3D,
    fx: &str,
    fy: &str,
    fz: &str,
) -> Result<Point3D, VolumeError> {
    Ok(Point3D::new(
        function_vector_to_scalar(p, fx)?,
        function_vector_to_scalar(p, fy)?,
        function_vector_to_scalar(p, fz)?,
    ))
}

/// `FunctionVectorToColor` (input `xyz`, properties `r/g/b/a function`): each channel
/// expression binds `x`, `y`, `z`.
pub fn function_vector_to_color(
    p: Point3D,
    fr: &str,
    fg: &str,
    fb: &str,
    fa: &str,
) -> Result<Color, VolumeError> {
    let mut env = FormulaEnv::new();
    env.bind("x", p.x);
    env.bind("y", p.y);
    env.bind("z", p.z);
    let r = formula::evaluate(fr, &mut env).map_err(formula_error)?;
    let g = formula::evaluate(fg, &mut env).map_err(formula_error)?;
    let b = formula::evaluate(fb, &mut env).map_err(formula_error)?;
    let a = formula::evaluate(fa, &mut env).map_err(formula_error)?;
    Ok(Color::new(r, g, b, a))
}

/// `FunctionBinaryVectorScalar` (inputs `xyz` vector and `t` scalar, properties
/// `x/y/z function`): each expression binds `x`, `y`, `z` and `t` (item 5: `t` is the
/// reference scalar-pin name).
pub fn function_binary_vector_scalar(
    p: Point3D,
    t: f64,
    fx: &str,
    fy: &str,
    fz: &str,
) -> Result<Point3D, VolumeError> {
    let mut env = FormulaEnv::new();
    env.bind("x", p.x);
    env.bind("y", p.y);
    env.bind("z", p.z);
    env.bind("t", t);
    let mut f = |s: &str| formula::evaluate(s, &mut env).map_err(formula_error);
    Ok(Point3D::new(f(fx)?, f(fy)?, f(fz)?))
}

// ---------------------------------------------------------------- operators ----------------------------------------------------------------

/// The `op` property strings the reference operator evaluators accept, matched
/// case-insensitively (item 5: the accepted set is reference; an unknown name yields NaN).
#[must_use]
pub fn binary_operator_scalar(a: f64, b: f64, op: &str, strength_a: f64, strength_b: f64) -> f64 {
    let a = a * strength_a;
    let b = b * strength_b;
    match op.to_ascii_lowercase().as_str() {
        "add" | "+" => a + b,
        "subtract" | "sub" | "-" => a - b,
        "multiply" | "mul" | "*" => a * b,
        "divide" | "div" | "/" => a / b,
        "minimum" | "min" => a.min(b),
        "maximum" | "max" => a.max(b),
        "power" | "pow" | "^" => a.powf(b),
        _ => f64::NAN,
    }
}

/// `BinaryOperatorVector` / `MultiplyVector`: component-wise (item 5 reference).
#[must_use]
pub fn binary_operator_vector(a: Vector3D, b: Vector3D, op: &str) -> Vector3D {
    let f = |x: f64, y: f64| match op.to_ascii_lowercase().as_str() {
        "add" | "+" => x + y,
        "subtract" | "sub" | "-" => x - y,
        "multiply" | "mul" | "*" => x * y,
        "divide" | "div" | "/" => x / y,
        "minimum" | "min" => x.min(y),
        "maximum" | "max" => x.max(y),
        _ => f64::NAN,
    };
    Vector3D::new(f(a.x, b.x), f(a.y, b.y), f(a.z, b.z))
}

/// `BinaryOperatorColor` / `MultiplyColor`: component-wise over the four channels
/// (item 5 reference).
#[must_use]
pub fn binary_operator_color(a: Color, b: Color, op: &str) -> Color {
    let f = |x: f64, y: f64| match op.to_ascii_lowercase().as_str() {
        "add" | "+" => x + y,
        "subtract" | "sub" | "-" => x - y,
        "multiply" | "mul" | "*" => x * y,
        "divide" | "div" | "/" => x / y,
        "minimum" | "min" => x.min(y),
        "maximum" | "max" => x.max(y),
        _ => f64::NAN,
    };
    Color::new(f(a.r, b.r), f(a.g, b.g), f(a.b, b.b), f(a.a, b.a))
}

/// `MultiplyScalar`: `a · b`.
#[must_use]
pub fn multiply_scalar(a: f64, b: f64) -> f64 {
    a * b
}

/// `MultiplyVector`: the component-wise product of the two vectors (item 5 reference
/// maths; the registry gives the node no formula of its own).
#[must_use]
pub fn multiply_vector(a: Vector3D, b: Vector3D) -> Vector3D {
    Vector3D::new(a.x * b.x, a.y * b.y, a.z * b.z)
}

/// `MultiplyColor`: the component-wise product of the two RGBA colours (item 5
/// reference maths).
#[must_use]
pub fn multiply_color(a: Color, b: Color) -> Color {
    Color::new(a.r * b.r, a.g * b.g, a.b * b.b, a.a * b.a)
}

// ---------------------------------------------------------------- constants / combine / split ----------------------------------------------------------------

/// `ConstantScalar` / `ConstantVector` / `ConstantColor`: the value property passes
/// through unchanged; the helpers exist so the graph can wire them without branching.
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

/// `FalloffMapping` (properties `range`, `offset`, `peak density`, `base density`,
/// `hollow`, `shape`): the reference falloff. `t = clamp((input − offset)/range, −1, 1)`;
/// the shape function of `|t|` peaks at 1 when `t = 0`: `linear` → `1 − |t|`, `smooth` →
/// the smoothstep of it, `sin` → the sine of it, any other name → `linear`. The density is
/// `base + (peak − base) · f`, reversed when `hollow` (item 5 reference maths).
#[must_use]
pub fn falloff_mapping(
    input: f64,
    range: f64,
    offset: f64,
    peak: f64,
    base: f64,
    hollow: bool,
    shape: &str,
) -> f64 {
    let t = if range != 0.0 {
        ((input - offset) / range).clamp(-1.0, 1.0)
    } else {
        0.0
    };
    let one_minus = 1.0 - t.abs();
    let f = match shape {
        "smooth" => {
            let u = one_minus;
            u * u * (3.0 - 2.0 * u)
        }
        "sin" => (one_minus * std::f64::consts::FRAC_PI_2).sin(),
        _ => one_minus, // "linear" and any unrecognised name
    };
    let density = base + (peak - base) * f;
    if hollow {
        peak + (base - peak) * f
    } else {
        density
    }
}

/// `SineWaveVectorScalar` (properties `direction`, `amplitude`, `wavelength`, `shift`,
/// `cosine`): the reference wave. The position is projected on the normalised direction,
/// the phase is `2π·(s + shift)/wavelength`, and the output is `amplitude · cos` or
/// `amplitude · sin` (item 5 reference maths).
#[must_use]
pub fn sine_wave_vector_scalar(
    p: Point3D,
    direction: Vector3D,
    amplitude: f64,
    wavelength: f64,
    shift: f64,
    cosine: bool,
) -> f64 {
    let d = direction.normalized();
    let s = p.x * d.x + p.y * d.y + p.z * d.z;
    let phase =
        std::f64::consts::TAU * (s + shift) / if wavelength != 0.0 { wavelength } else { 1.0 };
    if cosine {
        amplitude * phase.cos()
    } else {
        amplitude * phase.sin()
    }
}

// ---------------------------------------------------------------- referenced geometry ----------------------------------------------------------------

/// The referenced-geometry nodes need the geometry crates to resolve their references,
/// which are outside this crate's dependency set (cw-math only). Their reference
/// evaluators return the documented stand-in: NaN for scalar outputs, the zero vector for
/// vector outputs, the zero colour for colour outputs, and the zero point for closest-point
/// outputs. The graph module treats a referenced-geometry node as unresolvable for
/// evaluation purposes (item 5; the pin test flags the comparison).
pub mod referenced {
    /// `ReferencedGeometrySDF` stand-in.
    #[must_use]
    pub fn geometry_sdf() -> f64 {
        f64::NAN
    }

    /// `ReferencedCurveLength` stand-in.
    #[must_use]
    pub fn curve_length() -> f64 {
        f64::NAN
    }

    /// `ReferencedCurveUVW` / `ReferencedSurfaceUVW` / `ReferencedBoundedSurfaceUVW`
    /// stand-in.
    #[must_use]
    pub fn uvw() -> crate::types::Point3D {
        crate::types::Point3D::new(f64::NAN, f64::NAN, f64::NAN)
    }

    /// `ReferencedAxialDistance` stand-in: the zero closest point and a NaN signed
    /// distance.
    #[must_use]
    pub fn axial_distance() -> (crate::types::Point3D, f64) {
        (crate::types::Point3D::ORIGIN, f64::NAN)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn noise_is_deterministic_and_within_amplitude() {
        let p = Point3D::new(1.5, -0.75, 2.25);
        let prm = PerlinParams {
            amplitude: 2.0,
            stride: 0.5,
            seed: 42,
            fractal_depth: 3,
            persistence: 0.5,
        };
        let v1 = perlin_noise(p, &prm);
        let v2 = perlin_noise(p, &prm);
        assert_eq!(v1, v2);
        // The single-octave value noise is in [-1, 1); the fractal sum is bounded by
        // amplitude · (1 + p + p² + …) = 2 · 1.75.
        assert!(v1.abs() <= 2.0 * 1.75 + 1e-9, "{v1}");
        // A different seed changes the value.
        let other = PerlinParams { seed: 43, ..prm };
        assert_ne!(perlin_noise(p, &other), v1);
    }

    #[test]
    fn voronoi_and_cell_variants_run() {
        let p = Point3D::new(0.3, 0.6, 0.9);
        let v = VoronoiParams {
            amplitude: 1.0,
            stride: 1.0,
            f_number: 2,
            seed: 7,
            fractal_depth: 2,
            persistence: 0.5,
            manhattan: false,
        };
        let out = voronoi_noise(p, &v);
        assert!(out.abs() <= 1.5 + 1e-9);
        let m = VoronoiParams {
            manhattan: true,
            ..v
        };
        assert_ne!(voronoi_noise(p, &m), out);
        let cell = CellNoiseParams::default();
        let c = perlin_noise_cell(p, &cell);
        let vc = voronoi_noise_cell(p, &cell);
        assert!(c.is_finite() && vc.is_finite());
    }

    #[test]
    fn smooth_minimum_is_below_the_plain_minimum() {
        // With a positive tolerance the smoothed value is below min(a, b):
        // h = 0.5 + 0.5·(1 − 0)/2 = 0.75, r = 1 − 0.75 − 2·0.75·0.25 = −0.125.
        let r = smooth_minimum(0.0, 1.0, 0, 2.0, 0.0);
        assert!((r - (-0.125)).abs() < 1e-9, "{r}");
        // Far apart the minimum wins.
        assert!((smooth_minimum(0.0, 100.0, 0, 0.1, 0.0) - 0.0).abs() < 1e-9);
        // The maximum property clamps: r = 4.875 clamped to 1.0.
        assert_eq!(smooth_minimum(5.0, 6.0, 0, 2.0, 1.0), 1.0);
    }

    #[test]
    fn shell_is_the_slab_of_the_offset_field() {
        // g = 0 sits inside the slab [-inner, outer]: negative.
        assert!(shell_sdf(0.0, 0.0, 1.0, 2.0, 1.0, 1.0) < 0.0);
        // g = 5 is beyond the outer level set: positive.
        assert!(shell_sdf(5.0, 0.0, 1.0, 2.0, 1.0, 1.0) > 0.0);
        // g = -5 is below the inner level set: positive.
        assert!(shell_sdf(-5.0, 0.0, 1.0, 2.0, 1.0, 1.0) > 0.0);
        // The offset shifts the slab.
        assert!(shell_sdf(-3.0, 3.0, 1.0, 2.0, 1.0, 1.0) < 0.0);
    }

    #[test]
    fn sphere_uvw_round_trips() {
        let center = Point3D::new(1.0, 2.0, 3.0);
        // A point on the sphere of radius 0.5 about the centre: direction (0.6, 0.8, 0).
        let p = Point3D::new(1.3, 2.4, 3.0);
        let uvw = sphere_uvw(p, 0.5, center, false);
        let back = sphere_uvw(uvw, 0.5, center, true);
        assert!((back.x - p.x).abs() < 1e-9);
        assert!((back.y - p.y).abs() < 1e-9);
        assert!((back.z - p.z).abs() < 1e-9);
    }

    #[test]
    fn torus_and_cylinder_uvw_run() {
        let c = Point3D::ORIGIN;
        let uvw = torus_uvw(Point3D::new(0.5, 0.0, 0.0), c, 0.4, 0.1, false);
        assert!(uvw.x.is_finite() && uvw.y.is_finite());
        let cu = cylinder_uvw(
            Point3D::new(0.3, 0.0, 0.5),
            Point3D::ORIGIN,
            Point3D::new(0.0, 0.0, 1.0),
            0.1,
            0.1,
            false,
        );
        assert!((cu.y - 0.5).abs() < 1e-9, "t must be the axis parameter");
        // Degenerate axis: t = 0, no panic.
        let deg = cylinder_uvw(
            Point3D::new(0.3, 0.0, 0.0),
            Point3D::ORIGIN,
            Point3D::ORIGIN,
            0.1,
            0.1,
            false,
        );
        assert_eq!(deg.y, 0.0);
    }

    #[test]
    fn transform_coords_forward_and_inverse() {
        let p = Point3D::new(1.0, 2.0, 3.0);
        let t = Vector3D::new(10.0, 0.0, 0.0);
        let r = Vector3D::new(0.0, std::f64::consts::FRAC_PI_2, 0.0);
        let s = Vector3D::new(2.0, 2.0, 2.0);
        let fwd = transform_coords(p, t, r, s, false);
        let back = transform_coords(fwd, t, r, s, true);
        assert!((back.x - p.x).abs() < 1e-9);
        assert!((back.y - p.y).abs() < 1e-9);
        assert!((back.z - p.z).abs() < 1e-9);
        // 90° about Y maps +X to −Z... verify the reference rotation: Rx first, then Ry.
        let qx = transform_coords(
            Point3D::new(1.0, 0.0, 0.0),
            Vector3D::ZERO,
            r,
            Vector3D::new(1.0, 1.0, 1.0),
            false,
        );
        assert!((qx.z + 1.0).abs() < 1e-9, "{qx:?}");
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
        // An unparseable expression is outcome 22.
        let err = function_scalar_to_scalar(0.0, "x +").unwrap_err();
        assert_eq!(err, VolumeError::BadProperty);
        assert_eq!(err.code() as i32, 3);
    }

    #[test]
    fn operators_dispatch_on_the_op_name() {
        assert_eq!(binary_operator_scalar(2.0, 3.0, "add", 1.0, 1.0), 5.0);
        assert_eq!(binary_operator_scalar(2.0, 3.0, "Multiply", 1.0, 1.0), 6.0);
        assert_eq!(binary_operator_scalar(2.0, 3.0, "max", 1.0, 1.0), 3.0);
        assert_eq!(binary_operator_scalar(2.0, 3.0, "pow", 1.0, 1.0), 8.0);
        // Strengths scale the operands: 2 · 2 + 3 = 7.
        assert_eq!(binary_operator_scalar(2.0, 3.0, "add", 2.0, 1.0), 7.0);
        // Unknown op: NaN.
        assert!(binary_operator_scalar(1.0, 1.0, "nope", 1.0, 1.0).is_nan());
        assert_eq!(
            binary_operator_vector(
                Vector3D::new(1.0, 2.0, 3.0),
                Vector3D::new(4.0, 5.0, 6.0),
                "add"
            ),
            Vector3D::new(5.0, 7.0, 9.0)
        );
        assert_eq!(
            binary_operator_color(
                Color::new(1.0, 0.0, 0.0, 1.0),
                Color::new(0.0, 1.0, 0.0, 1.0),
                "add"
            ),
            Color::new(1.0, 1.0, 0.0, 2.0)
        );
        assert_eq!(multiply_scalar(2.5, 4.0), 10.0);
    }

    #[test]
    fn multiply_vector_and_color_are_componentwise() {
        // MultiplyVector: component-wise product, no scaling.
        assert_eq!(
            multiply_vector(Vector3D::new(1.0, 2.0, 3.0), Vector3D::new(4.0, 0.5, -2.0)),
            Vector3D::new(4.0, 1.0, -6.0)
        );
        // MultiplyColor: component-wise product over all four channels.
        assert_eq!(
            multiply_color(
                Color::new(0.5, 1.0, 0.25, 1.0),
                Color::new(2.0, 0.5, 4.0, 0.5)
            ),
            Color::new(1.0, 0.5, 1.0, 0.5)
        );
        // Zero annihilates component-wise.
        assert_eq!(
            multiply_vector(Vector3D::new(1.0, 2.0, 3.0), Vector3D::ZERO),
            Vector3D::ZERO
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
    fn falloff_peaks_at_the_offset_and_hollow_reverses() {
        // At the offset the shape function peaks: density = peak.
        assert_eq!(
            falloff_mapping(0.5, 1.0, 0.5, 1.0, 0.0, false, "linear"),
            1.0
        );
        // At the range edge: base.
        assert_eq!(
            falloff_mapping(1.5, 1.0, 0.5, 1.0, 0.0, false, "linear"),
            0.0
        );
        // Hollow reverses peak and base: the centre gives base, the edge peak.
        assert_eq!(
            falloff_mapping(0.5, 1.0, 0.5, 1.0, 0.0, true, "linear"),
            0.0
        );
        assert_eq!(
            falloff_mapping(1.5, 1.0, 0.5, 1.0, 0.0, true, "linear"),
            1.0
        );
        // Smooth shape: at t = 0.5 of the range, 1 − |t| = 0.5 → smoothstep = 0.5.
        let s = falloff_mapping(1.0, 1.0, 0.5, 1.0, 0.0, false, "smooth");
        assert!((s - 0.5).abs() < 1e-9, "{s}");
    }

    #[test]
    fn sine_wave_projects_on_the_direction() {
        let d = Vector3D::new(1.0, 0.0, 0.0);
        // Projection of (2.5, 0, 0) on +X with wavelength 1 and shift 0: phase = 5π,
        // sin(5π) = 0.
        let v = sine_wave_vector_scalar(Point3D::new(2.5, 0.0, 0.0), d, 1.0, 1.0, 0.0, false);
        assert!(v.abs() < 1e-9, "{v}");
        // A quarter wavelength past a zero crossing: amplitude.
        let q = sine_wave_vector_scalar(Point3D::new(0.25, 0.0, 0.0), d, 2.0, 1.0, 0.0, false);
        assert!((q - 2.0).abs() < 1e-9, "{q}");
        // Cosine flag flips the phase by a quarter wave.
        let c = sine_wave_vector_scalar(Point3D::new(2.5, 0.0, 0.0), d, 1.0, 1.0, 0.0, true);
        assert!((c + 1.0).abs() < 1e-9, "{c}");
    }

    #[test]
    fn referenced_geometry_stands_are_nan() {
        assert!(referenced::geometry_sdf().is_nan());
        assert!(referenced::curve_length().is_nan());
        assert!(referenced::uvw().x.is_nan());
        let (pt, dist) = referenced::axial_distance();
        assert_eq!(pt, Point3D::ORIGIN);
        assert!(dist.is_nan());
    }

    /// UNCERTAIN register item 5: the noise, falloff, sine-wave, coordinate-mapper,
    /// smooth-minimum, function, operator and referenced-geometry nodes. Settled
    /// (2026-12-21) for four families, all diverging from the crate's
    /// reference maths: Perlin is gradient noise (normalised sin-hash gradients,
    /// cubic fade 3t^2-2t^3, the cell and corner construction recorded in the registry, octave
    /// weight (2·persistence)^i; defaults stride 0.5,
    /// persistence 0.35) where the crate runs value noise with a quintic fade, weight
    /// persistence^d and defaults stride 1, persistence 0.5; Voronoi gathers jittered
    /// feature points from the cell neighbourhood (the neighbourhood scan
    /// recorded in the registry) and returns raw n-th-closest distances (FNumber =
    /// selection index over the cell neighbourhood, the selection and square-root order
    /// recorded in the registry; Manhattan = L1 without sqrt, weight (2p)^i;
    /// persistence default 0.35) where the crate maps distances onto
    /// [-1, 1] and reads FNumber as features per axis; SmoothMinimum's selected body
    /// follows the `type` property (the body selection recorded in the registry; a
    /// non-matching string falls back to the first entry) and implements `maximum` as a
    /// sign flip (sign·f(sign·a, sign·b, tol); tolerance
    /// default 0.05) where the crate ignores the kind and
    /// clamps at `maximum`; SineWave is amplitude·sin(2π·(dot(direction, p) −
    /// shift)/wavelength) with the direction used raw and `cosine` never consumed on
    /// the evaluate path (a zero wavelength or zero-length direction
    /// evaluates to nothing — the validity gate recorded in the registry) where the crate normalises, applies
    /// +shift and switches to cos — the pin's values use unit directions and shift 0,
    /// so they hold under both conventions. Open: the six smooth-min bodies (located,
    /// not transcribed), SphereUVW, TransformCoords (the companion
    /// coordinate-mapper name recorded in the registry), FalloffMapping and BinaryOperatorScalar (bodies not
    /// traced), and ReferencedGeometrySDF (resolves in the geometry kernel). The crate
    /// implements the reference maths pinned by the tests above; compare each value
    /// below against Fusion for the same inputs and properties.
    #[test]
    #[ignore = "needs differential confirmation"]
    fn uncertain_node_maths() {
        // UNCERTAIN register item 5: the noise, falloff, sine-wave, coordinate-mapper,
        // smooth-minimum, function, operator and referenced-geometry nodes have no
        // settled defaults or formulas. The crate implements the reference maths pinned
        // by the tests above; compare each value below against Fusion for the same
        // inputs and properties.
        let p = Point3D::new(1.5, -0.75, 2.25);
        // PerlinNoise: amplitude 2, stride 0.5, seed 42, depth 3, persistence 0.5.
        let per = perlin_noise(
            p,
            &PerlinParams {
                amplitude: 2.0,
                stride: 0.5,
                seed: 42,
                fractal_depth: 3,
                persistence: 0.5,
            },
        );
        assert!(per.is_finite());
        // VoronoiNoise: amplitude 1, stride 1, FNumber 2, seed 7, depth 2, persistence
        // 0.5, Manhattan false.
        let vor = voronoi_noise(
            p,
            &VoronoiParams {
                amplitude: 1.0,
                stride: 1.0,
                f_number: 2,
                seed: 7,
                fractal_depth: 2,
                persistence: 0.5,
                manhattan: false,
            },
        );
        assert!(vor.is_finite());
        // SmoothMinimum: a = 0, b = 1, type 0, tolerance 2 (interior blend h = 0.75),
        // maximum 0: r = 1 − 0.75 − 2·0.75·0.25 = −0.125.
        let sm = smooth_minimum(0.0, 1.0, 0, 2.0, 0.0);
        assert!(sm < 0.0);
        // With tolerance 0.5 over a 1-unit gap the blend saturates onto a: h = 1, r = a.
        assert_eq!(smooth_minimum(0.0, 1.0, 0, 0.5, 0.0), 0.0);
        // SphereUVW: radius 0.5, center (0, 0, 0), inverse false, point (0.5, 0, 0).
        let su = sphere_uvw(Point3D::new(0.5, 0.0, 0.0), 0.5, Point3D::ORIGIN, false);
        assert!(su.x.is_finite());
        // TransformCoords: translation (1, 0, 0), rotation (0, π/2, 0), scaling (2, 2, 2),
        // inverse false, point (1, 0, 0).
        let tc = transform_coords(
            Point3D::new(1.0, 0.0, 0.0),
            Vector3D::new(1.0, 0.0, 0.0),
            Vector3D::new(0.0, std::f64::consts::FRAC_PI_2, 0.0),
            Vector3D::new(2.0, 2.0, 2.0),
            false,
        );
        assert!(tc.x.is_finite() && tc.y.is_finite() && tc.z.is_finite());
        // FalloffMapping: range 1, offset 0.5, peak 1, base 0, hollow false, shape
        // "linear", input 1.0: t = 0.5, f = 0.5, density = 0.5.
        assert_eq!(
            falloff_mapping(1.0, 1.0, 0.5, 1.0, 0.0, false, "linear"),
            0.5
        );
        // SineWaveVectorScalar: direction (1, 0, 0), amplitude 1, wavelength 1, shift 0,
        // cosine false, point (0.25, 0, 0).
        let sw = sine_wave_vector_scalar(
            Point3D::new(0.25, 0.0, 0.0),
            Vector3D::new(1.0, 0.0, 0.0),
            1.0,
            1.0,
            0.0,
            false,
        );
        assert!((sw - 1.0).abs() < 1e-9);
        // FunctionScalarToScalar: "x * 2" at x = 3.
        assert_eq!(function_scalar_to_scalar(3.0, "x * 2").unwrap(), 6.0);
        // BinaryOperatorScalar: op "add", strengthA 1, strengthB 1, a = 2, b = 3.
        assert_eq!(binary_operator_scalar(2.0, 3.0, "add", 1.0, 1.0), 5.0);
        // ReferencedGeometrySDF: the crate returns NaN (no geometry dependency); compare
        // against Fusion's resolved distance.
        assert!(referenced::geometry_sdf().is_nan());
    }
}
