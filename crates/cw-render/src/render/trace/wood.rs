//! The procedural wood appearance: growth rings, early and late wood colours, pores, rays,
//! fibre distortions and the fibre highlight, evaluated in the virtual tree's frame.
//!
//! The noise primitives are gradient noise (`woodnoise1`, in [−1, 1]) and an integer hash
//! (`burtlenoise`, in [−1, 1]).

use std::f32::consts::PI;

use super::bsdf::{Bsdf, Closure, Microfacet};
use super::material::{MapSlot, Shaded, ShadingPoint, Surface, user_roughness_to_lobe};
use super::vec::V3;

const TWO_PI: f32 = 2.0 * PI;

/// Pores in both early and late wood.
pub const PORE_BOTH: i32 = 0;
/// Pores in early wood.
pub const PORE_EARLY: i32 = 1;
/// Pores in late wood.
pub const PORE_LATE: i32 = 2;

/// A noise profile: up to 16 bands of (frequency, weight).
#[derive(Clone, Debug, PartialEq)]
pub struct Profile {
    /// Whether the profile is on.
    pub enabled: bool,
    /// The bands.
    pub bands: Vec<(f32, f32)>,
}

impl Profile {
    /// An off profile with one band.
    #[must_use]
    pub fn off(frequency: f32, weight: f32) -> Self {
        Self {
            enabled: false,
            bands: vec![(frequency, weight)],
        }
    }

    fn noise1(&self, x: f32) -> f32 {
        self.bands.iter().map(|&(f, w)| w * noise1(f * x)).sum()
    }

    fn noise3(&self, p: V3) -> f32 {
        self.bands.iter().map(|&(f, w)| w * noise3(p * f)).sum()
    }
}

/// Wood parameters.
#[derive(Clone, Debug, PartialEq)]
pub struct WoodParams {
    /// Shared surface parameters (the finish).
    pub surface: Surface,
    /// Object space → tree space (4 × 4 row-major).
    pub tree_transform: [f32; 16],
    /// Tree directions → object space (4 × 4 row-major).
    pub inverse_tree_direction_transform: [f32; 16],
    /// Ring thickness.
    pub ring_thickness: f32,
    /// Latewood share of a ring.
    pub latewood_ratio: f32,
    /// Earlywood edge sharpness.
    pub earlywood_sharpness: f32,
    /// Latewood edge sharpness.
    pub latewood_sharpness: f32,
    /// Earlywood colour.
    pub early_color: V3,
    /// Latewood colour exponent.
    pub late_color_power: f32,
    /// Fibre highlight colour exponent.
    pub secondary_color_power: f32,
    /// A manual latewood colour.
    pub manual_late_color: Option<V3>,
    /// Pores on.
    pub use_pores: bool,
    /// Where the pores are.
    pub pore_type: i32,
    /// Pore cell size.
    pub pore_cell_dim: f32,
    /// Pore radius.
    pub pore_radius: f32,
    /// Pore darkening exponent.
    pub pore_color_power: f32,
    /// Pore depth (bump).
    pub pore_depth: f32,
    /// Rays on.
    pub use_rays: bool,
    /// Ray darkening exponent.
    pub ray_color_power: f32,
    /// Ray segment length along the tree.
    pub ray_seg_length_z: f32,
    /// Ray slices around the tree.
    pub ray_num_slices: i32,
    /// Ray ellipse radius.
    pub ray_ellipse_radius_x: f32,
    /// Ray ellipse stretch along the tree.
    pub ray_ellipse_z2x: f32,
    /// Fibre highlight roughness.
    pub fiber_roughness: f32,
    /// Weight of the diffuse lobe against the fibre highlight.
    pub diffuse_lobe_weight: f32,
    /// Latewood bump on, with its depth.
    pub latewood_bump: Option<f32>,
    /// Groove roughness on, with its value.
    pub groove_roughness: Option<f32>,
    /// Curly distortion on.
    pub curly_enabled: bool,
    /// Curly distortion map.
    pub curly_map: Option<MapSlot>,
    /// Curly distortion scale.
    pub curly_scale: f32,
    /// Fibre Perlin distortion, with its z scale.
    pub fiber_perlin: Profile,
    /// Fibre Perlin z scale.
    pub fiber_perlin_scale_z: f32,
    /// Fibre cosine distortion.
    pub fiber_cosine: Profile,
    /// Growth noise.
    pub growth_perlin: Profile,
    /// Diffuse colour noise.
    pub diffuse_perlin: Profile,
    /// Diffuse noise z scale.
    pub diffuse_perlin_scale_z: f32,
    /// Fibre highlight colour noise.
    pub secondary_perlin: Profile,
    /// Secondary noise z scale.
    pub secondary_perlin_scale_z: f32,
    /// Earlywood colour noise.
    pub earlycolor_perlin: Profile,
    /// Latewood colour noise.
    pub latecolor_perlin: Profile,
}

impl Default for WoodParams {
    fn default() -> Self {
        let id = [
            1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0,
        ];
        Self {
            surface: Surface::default(),
            tree_transform: id,
            inverse_tree_direction_transform: id,
            ring_thickness: 1.0,
            latewood_ratio: 0.4,
            earlywood_sharpness: 1.0,
            latewood_sharpness: 1.0,
            early_color: V3::new(0.5, 0.3, 0.01),
            late_color_power: 1.5,
            secondary_color_power: 0.3,
            manual_late_color: None,
            use_pores: false,
            pore_type: PORE_BOTH,
            pore_cell_dim: 0.2,
            pore_radius: 0.05,
            pore_color_power: 1.5,
            pore_depth: 0.05,
            use_rays: false,
            ray_color_power: 1.25,
            ray_seg_length_z: 5.0,
            ray_num_slices: 30,
            ray_ellipse_radius_x: 0.5,
            ray_ellipse_z2x: 10.0,
            fiber_roughness: 0.05,
            diffuse_lobe_weight: 0.85,
            latewood_bump: None,
            groove_roughness: None,
            curly_enabled: false,
            curly_map: None,
            curly_scale: 0.25,
            fiber_perlin: Profile::off(1.0 / 2.0, 0.2),
            fiber_perlin_scale_z: 0.1,
            fiber_cosine: Profile::off(1.0 / TWO_PI, 0.1),
            growth_perlin: Profile::off(1.0 / 0.5, 0.5),
            diffuse_perlin: Profile::off(1.0 / 0.1, 0.5),
            diffuse_perlin_scale_z: 0.1,
            secondary_perlin: Profile::off(1.0 / 0.1, 0.5),
            secondary_perlin_scale_z: 0.1,
            earlycolor_perlin: Profile::off(1.0 / 12.0, 0.5),
            latecolor_perlin: Profile::off(1.0 / 12.0, 0.5),
        }
    }
}

// ---------------------------------------------------------------- noise primitives

/// Bob Jenkins' final mix of three words.
fn jenkins_final(mut a: u32, mut b: u32, mut c: u32) -> u32 {
    c ^= b;
    c = c.wrapping_sub(b.rotate_left(14));
    a ^= c;
    a = a.wrapping_sub(c.rotate_left(11));
    b ^= a;
    b = b.wrapping_sub(a.rotate_left(25));
    c ^= b;
    c = c.wrapping_sub(b.rotate_left(16));
    a ^= c;
    a = a.wrapping_sub(c.rotate_left(4));
    b ^= a;
    b = b.wrapping_sub(a.rotate_left(14));
    c ^= b;
    c = c.wrapping_sub(b.rotate_left(24));
    c
}

fn hash(words: &[i32]) -> u32 {
    #[allow(clippy::cast_possible_truncation)]
    let init = 0xdead_beef_u32
        .wrapping_add((words.len() as u32) << 2)
        .wrapping_add(13);
    let (mut a, mut b, mut c) = (init, init, init);
    #[allow(clippy::cast_sign_loss)]
    {
        if let Some(&w) = words.first() {
            a = a.wrapping_add(w as u32);
        }
        if let Some(&w) = words.get(1) {
            b = b.wrapping_add(w as u32);
        }
        if let Some(&w) = words.get(2) {
            c = c.wrapping_add(w as u32);
        }
    }
    jenkins_final(a, b, c)
}

fn to_signed_unit(h: u32) -> f32 {
    #[allow(clippy::cast_precision_loss)]
    let f = (h >> 8) as f32 / 16_777_216.0;
    2.0 * f - 1.0
}

/// `burtlenoise1(i)`: a hash of one integer in [−1, 1].
#[must_use]
pub fn burtlenoise1(i: i32) -> f32 {
    to_signed_unit(hash(&[i]))
}

/// `burtlenoise2(i, j)`: two hashes of an integer pair in [−1, 1].
#[must_use]
pub fn burtlenoise2(i: i32, j: i32) -> (f32, f32) {
    (
        to_signed_unit(hash(&[i, j, 0])),
        to_signed_unit(hash(&[i, j, 1])),
    )
}

fn fade(t: f32) -> f32 {
    t * t * t * (t * (t * 6.0 - 15.0) + 10.0)
}

fn grad1(i: i32, x: f32) -> f32 {
    // A gradient in [−1, 1] from the hash.
    to_signed_unit(hash(&[i, 17])) * x
}

/// `woodnoise1(x)`: one-dimensional gradient noise in [−1, 1].
#[must_use]
pub fn noise1(x: f32) -> f32 {
    let x0 = x.floor();
    let t = x - x0;
    #[allow(clippy::cast_possible_truncation)]
    let i = x0 as i32;
    let a = grad1(i, t);
    let b = grad1(i.wrapping_add(1), t - 1.0);
    // The extreme of the 1D gradient noise is 0.5; scale to [−1, 1].
    2.0 * (a + (b - a) * fade(t))
}

const GRADS: [[f32; 3]; 12] = [
    [1.0, 1.0, 0.0],
    [-1.0, 1.0, 0.0],
    [1.0, -1.0, 0.0],
    [-1.0, -1.0, 0.0],
    [1.0, 0.0, 1.0],
    [-1.0, 0.0, 1.0],
    [1.0, 0.0, -1.0],
    [-1.0, 0.0, -1.0],
    [0.0, 1.0, 1.0],
    [0.0, -1.0, 1.0],
    [0.0, 1.0, -1.0],
    [0.0, -1.0, -1.0],
];

fn grad3(i: i32, j: i32, k: i32, d: V3) -> f32 {
    let g = GRADS[(hash(&[i, j, k]) % 12) as usize];
    g[0] * d.x + g[1] * d.y + g[2] * d.z
}

/// `woodnoise1(p)`: three-dimensional gradient noise in about [−1, 1].
#[must_use]
pub fn noise3(p: V3) -> f32 {
    let (fx, fy, fz) = (p.x.floor(), p.y.floor(), p.z.floor());
    #[allow(clippy::cast_possible_truncation)]
    let (i, j, k) = (fx as i32, fy as i32, fz as i32);
    let d = V3::new(p.x - fx, p.y - fy, p.z - fz);
    let (u, v, w) = (fade(d.x), fade(d.y), fade(d.z));
    let c = |a: i32, b: i32, e: i32| {
        #[allow(clippy::cast_precision_loss)]
        let off = V3::new(a as f32, b as f32, e as f32);
        grad3(
            i.wrapping_add(a),
            j.wrapping_add(b),
            k.wrapping_add(e),
            d - off,
        )
    };
    let lerp = |a: f32, b: f32, t: f32| a + (b - a) * t;
    let x00 = lerp(c(0, 0, 0), c(1, 0, 0), u);
    let x10 = lerp(c(0, 1, 0), c(1, 1, 0), u);
    let x01 = lerp(c(0, 0, 1), c(1, 0, 1), u);
    let x11 = lerp(c(0, 1, 1), c(1, 1, 1), u);
    lerp(lerp(x00, x10, v), lerp(x01, x11, v), w)
}

// ---------------------------------------------------------------- shader

fn partial_smoothstep(min: f32, max: f32, x: f32) -> f32 {
    let t = ((x - min) / (max - min)).clamp(0.0, 1.0);
    if t < 0.5 { t } else { t * t * (3.0 - 2.0 * t) }
}

fn wyvill(r: f32) -> f32 {
    let t = 1.0 - r * r;
    if r >= 1.0 { 0.0 } else { t * t * t }
}

fn wyvillsq(rsq: f32) -> f32 {
    let t = 1.0 - rsq;
    if rsq >= 1.0 { 0.0 } else { t * t * t }
}

fn frac(x: f32) -> f32 {
    x - x.floor()
}

fn xform_point(m: &[f32; 16], p: V3) -> V3 {
    V3::new(
        m[0] * p.x + m[1] * p.y + m[2] * p.z + m[3],
        m[4] * p.x + m[5] * p.y + m[6] * p.z + m[7],
        m[8] * p.x + m[9] * p.y + m[10] * p.z + m[11],
    )
}

fn xform_dir(m: &[f32; 16], d: V3) -> V3 {
    V3::new(
        m[0] * d.x + m[1] * d.y + m[2] * d.z,
        m[4] * d.x + m[5] * d.y + m[6] * d.z,
        m[8] * d.x + m[9] * d.y + m[10] * d.z,
    )
}

fn powv(c: V3, e: f32) -> V3 {
    c.map(|v| v.max(0.0).powf(e))
}

impl WoodParams {
    fn local_to_tree(&self, p: V3) -> V3 {
        xform_point(&self.tree_transform, p)
    }

    fn tree_to_local_direction(&self, d: V3) -> V3 {
        xform_dir(&self.inverse_tree_direction_transform, d)
    }

    fn earlywood_ratio(&self, p: V3) -> (f32, f32) {
        let mut radius = (p.x * p.x + p.y * p.y).sqrt();
        if self.growth_perlin.enabled {
            radius += self.growth_perlin.noise1(radius);
            if radius < 0.0 {
                radius = 0.0;
            }
        }
        let fraction = frac(radius / self.ring_thickness);
        let fall_to_latewood = 1.0 - self.latewood_ratio;
        let earlywood_to_fall = fall_to_latewood * self.earlywood_sharpness;
        let latewood_to_rise = fall_to_latewood + self.latewood_ratio * self.latewood_sharpness;
        let r = if fraction <= earlywood_to_fall {
            1.0
        } else if fraction <= fall_to_latewood {
            let w = fall_to_latewood - earlywood_to_fall;
            1.0 - (fraction - earlywood_to_fall) / w
        } else if fraction <= latewood_to_rise {
            0.0
        } else {
            let w = 1.0 - latewood_to_rise;
            (fraction - latewood_to_rise) / w
        };
        (r, radius)
    }

    fn ray_impulses(&self, p: V3) -> f32 {
        #[allow(clippy::cast_possible_truncation)]
        let seg0 = (p.z / self.ray_seg_length_z).floor() as i32;
        #[allow(clippy::cast_precision_loss)]
        let factor = p.z / self.ray_seg_length_z - seg0 as f32;
        let seg1 = if factor > 0.5 { seg0 + 1 } else { seg0 - 1 };
        let theta = p.y.atan2(p.x);
        #[allow(clippy::cast_precision_loss, clippy::cast_possible_truncation)]
        let mut slice = ((theta + PI) / TWO_PI * self.ray_num_slices as f32).floor() as i32;
        if slice == self.ray_num_slices {
            slice -= 1;
        }
        let mut weight = 0.0;
        for seg in [seg0, seg1] {
            let (hx, hy) = burtlenoise2(slice, seg);
            let (hx, hy) = (0.5 * hx + 0.5, 0.5 * hy + 0.5);
            const BASE_RADIAL_OFFSET: f32 = 5.0;
            if (p.x * p.x + p.y * p.y).sqrt() < BASE_RADIAL_OFFSET * hx {
                continue;
            }
            #[allow(clippy::cast_precision_loss)]
            let ray_theta = (slice as f32 + hx) / self.ray_num_slices as f32 * TWO_PI - PI;
            #[allow(clippy::cast_precision_loss)]
            let ray_z = (seg as f32 + hy) * self.ray_seg_length_z;
            let dir = V3::new(ray_theta.cos(), ray_theta.sin(), 0.0);
            let mut q = p;
            q.z = (q.z - ray_z) / self.ray_ellipse_z2x;
            let dist = dir.cross(q).length() / dir.length();
            weight += wyvill(dist / self.ray_ellipse_radius_x);
        }
        weight
    }

    fn pore_impulses(&self, p: V3, wood_weight: f32) -> f32 {
        if wood_weight <= 0.0 {
            return 0.0;
        }
        let r = self.pore_radius * wood_weight;
        let c = self.pore_cell_dim;
        #[allow(clippy::cast_possible_truncation)]
        let (xl, xr, yl, yr) = (
            ((p.x - r) / c).floor() as i32,
            ((p.x + r) / c).floor() as i32,
            ((p.y - r) / c).floor() as i32,
            ((p.y + r) / c).floor() as i32,
        );
        let inv = 1.0 / (r * r);
        let mut weight = 0.0;
        for j in yl..=yr {
            for i in xl..=xr {
                let (ox, oy) = burtlenoise2(i, j);
                #[allow(clippy::cast_precision_loss)]
                let px = (0.5 * ox + 0.5 + i as f32) * c;
                #[allow(clippy::cast_precision_loss)]
                let py = (0.5 * oy + 0.5 + j as f32) * c;
                let (dx, dy) = (px - p.x, py - p.y);
                weight += wyvillsq((dx * dx + dy * dy) * inv);
            }
        }
        weight
    }

    fn pore_weight_for(&self, earlywood: f32) -> f32 {
        match self.pore_type {
            PORE_EARLY => earlywood,
            PORE_LATE => 1.0 - earlywood,
            _ => 1.0,
        }
    }

    fn diffuse_color(&self, p: V3, earlywood: f32, radius: f32) -> V3 {
        let mut early = self.early_color;
        if self.earlycolor_perlin.enabled {
            early = powv(early, 1.0 + self.earlycolor_perlin.noise1(radius));
        }
        let mut late = powv(early, self.late_color_power);
        if let Some(m) = self.manual_late_color {
            late = m;
        }
        if self.latecolor_perlin.enabled {
            late = powv(late, 1.0 + self.latecolor_perlin.noise1(radius));
        }
        let mut c = early * earlywood + late * (1.0 - earlywood);
        if self.diffuse_perlin.enabled {
            let mut q = p;
            q.z *= self.diffuse_perlin_scale_z;
            c = powv(c, 1.0 + self.diffuse_perlin.noise3(q));
        }
        if self.use_pores {
            let w = self.pore_impulses(p, self.pore_weight_for(earlywood));
            c = powv(c, (self.pore_color_power - 1.0) * w + 1.0);
        }
        if self.use_rays {
            let w = self.ray_impulses(p);
            c = powv(c, (self.ray_color_power - 1.0) * w + 1.0);
        }
        c
    }

    fn secondary_color(&self, p: V3, diffuse: V3) -> V3 {
        let mut c = powv(diffuse, self.secondary_color_power);
        if self.secondary_perlin.enabled {
            let mut q = p;
            q.z *= self.secondary_perlin_scale_z;
            c = c * (1.0 + self.secondary_perlin.noise3(q)).max(0.0);
        }
        c
    }

    fn curly(&self, mut p: V3) -> V3 {
        let mut radius = (p.x * p.x + p.y * p.y).sqrt();
        if radius < 0.00001 {
            return p;
        }
        let mut shift = 0.0;
        if let Some(map) = &self.curly_map {
            const INTERVAL: f32 = 45.0;
            const SECTIONS: f32 = 360.0 / INTERVAL;
            let mut theta = p.y.atan2(p.x);
            if theta < 0.0 {
                theta += TWO_PI;
            }
            let index = 180.0 * theta / (INTERVAL * PI);
            const MAX_OFFSET: f32 = 50.0;
            #[allow(clippy::cast_possible_truncation)]
            let i0 = (index.floor() % SECTIONS) as i32;
            let s0 = map.r([p.z + burtlenoise1(i0) * MAX_OFFSET, radius]);
            #[allow(clippy::cast_possible_truncation)]
            let i1 = (index.ceil() % SECTIONS) as i32;
            let s1 = map.r([p.z + burtlenoise1(i1) * MAX_OFFSET, radius]);
            shift = s0 + (s1 - s0) * frac(index);
        }
        const MIN_RADIUS: f32 = 0.5;
        let adjust = partial_smoothstep(0.0, 1.0, radius / MIN_RADIUS);
        radius -= self.curly_scale * shift * adjust;
        let theta = p.y.atan2(p.x);
        p.x = radius * theta.cos();
        p.y = radius * theta.sin();
        p
    }

    fn cosine_radial(&self, mut p: V3) -> V3 {
        let radius = (p.x * p.x + p.y * p.y).sqrt();
        if radius < 0.00001 {
            return p;
        }
        let (c, s) = (p.x / radius, p.y / radius);
        let shift: f32 = self
            .fiber_cosine
            .bands
            .iter()
            .map(|&(f, w)| w * (f * p.z).cos())
            .sum();
        let k = partial_smoothstep(0.0, 1.5, radius) * shift;
        p.x += c * k;
        p.y += s * k;
        p
    }

    fn distort(&self, mut p: V3) -> V3 {
        if self.curly_enabled {
            p = self.curly(p);
        }
        if self.fiber_cosine.enabled {
            p = self.cosine_radial(p);
        }
        if self.fiber_perlin.enabled {
            let mut q = p;
            q.z *= self.fiber_perlin_scale_z;
            let shift = self.fiber_perlin.noise3(q);
            p.x += shift;
            p.y += shift;
        }
        p
    }

    fn fiber_direction(&self, p: V3, distorted: V3) -> V3 {
        const E: f32 = 0.001;
        let cols = [
            (self.distort(V3::new(p.x + E, p.y, p.z)) - distorted) / E,
            (self.distort(V3::new(p.x, p.y + E, p.z)) - distorted) / E,
            (self.distort(V3::new(p.x, p.y, p.z + E)) - distorted) / E,
        ];
        // jacobian[c][r] = cols[c][r]; its inverse's third column (index 2).
        let m = [
            [cols[0].x, cols[0].y, cols[0].z],
            [cols[1].x, cols[1].y, cols[1].z],
            [cols[2].x, cols[2].y, cols[2].z],
        ];
        let inv = invert3(m).unwrap_or([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]);
        let dir = V3::new(inv[2][0], inv[2][1], inv[2][2]);
        self.tree_to_local_direction(dir).normalize()
    }

    fn height(&self, p: V3) -> f32 {
        let (early, _) = self.earlywood_ratio(p);
        let mut h = 0.0;
        if self.use_pores {
            h -= self.pore_impulses(p, self.pore_weight_for(early)) * self.pore_depth;
        }
        if let Some(depth) = self.latewood_bump {
            h += (1.0 - early) * depth;
        }
        h
    }

    fn bump_frame(&self, position: V3, distorted: V3, basis: [V3; 3]) -> [V3; 3] {
        const E: f32 = 0.001;
        let h = self.height(distorted);
        let right = self.distort(self.local_to_tree(position + basis[0] * E));
        let x_local = V3::new(E, 0.0, self.height(right) - h);
        let x = (basis[0] * x_local.x + basis[1] * x_local.y + basis[2] * x_local.z).normalize();
        let front = self.distort(self.local_to_tree(position + basis[1] * E));
        let y_local = V3::new(0.0, E, self.height(front) - h);
        let y = (basis[0] * y_local.x + basis[1] * y_local.y + basis[2] * y_local.z).normalize();
        let z = x.cross(y).normalize();
        orthonormalize([x, y, z])
    }
}

/// The wood shader's `basisOrthonormalize` (normal first, then tangent, bitangent by cross).
fn orthonormalize(mut b: [V3; 3]) -> [V3; 3] {
    b[2] = b[2].normalize();
    b[0] = (b[0] - b[2] * b[0].dot(b[2])).normalize();
    b[1] = b[2].cross(b[0]);
    b
}

/// The inverse of a 3 × 3 matrix given as `m[col][row]`, in the same layout.
fn invert3(m: [[f32; 3]; 3]) -> Option<[[f32; 3]; 3]> {
    // Work on rows a[r][c] = m[c][r].
    let a = |r: usize, c: usize| m[c][r];
    let det = a(0, 0) * (a(1, 1) * a(2, 2) - a(1, 2) * a(2, 1))
        - a(0, 1) * (a(1, 0) * a(2, 2) - a(1, 2) * a(2, 0))
        + a(0, 2) * (a(1, 0) * a(2, 1) - a(1, 1) * a(2, 0));
    if det.abs() < 1.0e-20 {
        return None;
    }
    let inv_det = 1.0 / det;
    let mut out = [[0.0f32; 3]; 3];
    #[allow(clippy::needless_range_loop)]
    for r in 0..3 {
        for c in 0..3 {
            // Inverse row r, column c = cofactor(c, r) / det.
            let (r1, r2) = ((c + 1) % 3, (c + 2) % 3);
            let (c1, c2) = ((r + 1) % 3, (r + 2) % 3);
            let cof = a(r1, c1) * a(r2, c2) - a(r1, c2) * a(r2, c1);
            out[c][r] = cof * inv_det;
        }
    }
    Some(out)
}

/// The wood shader.
#[must_use]
pub fn shade(w: &WoodParams, sp: &ShadingPoint) -> Shaded {
    let uv = sp.uvs.first().copied().unwrap_or([0.0, 0.0]);
    let s = &w.surface;
    let anisotropy = s.anisotropy.at(uv);
    // The shader works in object space; normals and positions here are already the
    // object-space ones placed into the world by a rigid transform, so world space serves.
    let shading_normal = sp.ns;
    let mut basis = orthonormalize([sp.tangent, shading_normal.cross(sp.tangent), shading_normal]);
    let mut local_shading_normal = shading_normal;
    if let Some(nm) = &s.normal_map {
        let handedness = if basis[1].dot(sp.bitangent) > 0.0 {
            1.0
        } else {
            -1.0
        };
        let t = nm.map.raw(uv);
        let mut bump = if nm.is_gradient {
            V3::new(
                -nm.gradient_factors[0] * t[0],
                -nm.gradient_factors[1] * t[1],
                1.0,
            )
        } else {
            V3::new(
                (2.0 * t[0] - 1.0) * nm.scale,
                (2.0 * t[1] - 1.0) * nm.scale,
                2.0 * t[2] - 1.0,
            )
        };
        bump.y *= handedness;
        basis[2] = (basis[0] * bump.x + basis[1] * bump.y + basis[2] * bump.z).normalize();
        local_shading_normal = basis[2];
    }
    let correct = |basis: &mut [V3; 3]| {
        if basis[2].dot(sp.ray_dir) > 0.0 {
            basis[2] = shading_normal;
        }
        *basis = orthonormalize(*basis);
        basis[2]
    };
    if local_shading_normal != shading_normal {
        local_shading_normal = correct(&mut basis);
    }
    let shading_normal_out = local_shading_normal;
    let tree_position = w.local_to_tree(sp.p_object);
    let tree_distorted = w.distort(tree_position);
    let pore_bumps = w.use_pores && w.pore_depth > 0.0;
    let latewood_bump = w.latewood_bump.is_some_and(|d| d > 0.0);
    let mut local_normal = local_shading_normal;
    if pore_bumps || latewood_bump {
        basis = w.bump_frame(sp.p_object, tree_distorted, basis);
        local_normal = basis[2];
    }
    if local_normal != shading_normal {
        local_normal = correct(&mut basis);
    }
    let normal = local_normal;
    let mut roughness = s.roughness.at(uv);
    let (earlywood, radius) = w.earlywood_ratio(tree_distorted);
    if let Some(groove) = w.groove_roughness {
        roughness = earlywood * groove + (1.0 - earlywood) * roughness;
    }
    let lobe = user_roughness_to_lobe(roughness);
    let wood_f0 = V3::splat(0.04);
    let diffuse_color = w.diffuse_color(tree_distorted, earlywood, radius);
    let diffuse = Bsdf::single(
        diffuse_color,
        Closure::DiffuseFresnel {
            n: normal,
            f0: wood_f0,
            alpha: lobe,
            ndf: s.ndf,
        },
    );
    let mut wood = diffuse.clone();
    if w.diffuse_lobe_weight < 1.0 {
        let secondary = w.secondary_color(tree_distorted, diffuse_color);
        let fiber = w.fiber_direction(tree_position, tree_distorted);
        let fiber_bsdf = Bsdf::single(
            secondary,
            Closure::WoodFiber {
                n: shading_normal_out,
                fiber,
                roughness: w.fiber_roughness,
            },
        );
        wood = Bsdf::mix(w.diffuse_lobe_weight, fiber_bsdf, diffuse);
    }
    let albedo = s.albedo.at(uv);
    let mf = if anisotropy == 0.0 {
        Microfacet::isotropic(normal, lobe, s.ndf)
    } else {
        let rv = (1.0 - anisotropy).clamp(0.001, 1.0) * roughness;
        let rot = s.rotation.at(uv);
        if rot > 0.0 {
            let (sn, cs) = rot.sin_cos();
            let x = basis[0] * cs + basis[1] * sn;
            let y = basis[0] * -sn + basis[1] * cs;
            basis[0] = x;
            basis[1] = y;
        }
        Microfacet::anisotropic(normal, basis[0], lobe, user_roughness_to_lobe(rv), s.ndf)
    };
    let surface = Bsdf::single(
        albedo,
        Closure::MicrofacetReflection {
            mf,
            f0: wood_f0,
            bottom_f0: None,
        },
    );
    Shaded {
        bsdf: wood.merged(surface),
        ..Shaded::default()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn noise_ranges() {
        let mut lo = f32::MAX;
        let mut hi = f32::MIN;
        for i in 0..20_000 {
            #[allow(clippy::cast_precision_loss)]
            let x = i as f32 * 0.0173 - 50.0;
            let n = noise1(x);
            lo = lo.min(n);
            hi = hi.max(n);
            let m = noise3(V3::new(x, x * 0.37 + 1.0, -x * 0.71));
            assert!(m.abs() <= 1.5);
        }
        assert!(lo >= -1.0001 && hi <= 1.0001 && lo < -0.3 && hi > 0.3);
        // Integer lattice points are zero.
        assert_eq!(noise1(3.0), 0.0);
        for i in -5..5 {
            let (a, b) = burtlenoise2(i, 7);
            assert!((-1.0..=1.0).contains(&a) && (-1.0..=1.0).contains(&b));
            assert!((-1.0..=1.0).contains(&burtlenoise1(i)));
        }
    }

    #[test]
    fn earlywood_ratio_profile() {
        let w = WoodParams::default();
        // Ring 1 cm, latewood 40 %: early at the start, late in the middle of the late band.
        assert_eq!(w.earlywood_ratio(V3::new(0.1, 0.0, 0.0)).0, 1.0);
        assert_eq!(w.earlywood_ratio(V3::new(0.8, 0.0, 0.0)).0, 0.0);
    }

    #[test]
    fn invert3_inverts() {
        let m = [[2.0, 0.0, 1.0], [0.0, 3.0, 0.0], [1.0, 0.0, 1.0]];
        let inv = invert3(m).unwrap();
        // m · inv = I (both column-major).
        #[allow(clippy::needless_range_loop)]
        for r in 0..3 {
            for c in 0..3 {
                let v: f32 = (0..3).map(|k| m[k][r] * inv[c][k]).sum();
                let want = if r == c { 1.0 } else { 0.0 };
                assert!((v - want).abs() < 1.0e-5);
            }
        }
    }
}
