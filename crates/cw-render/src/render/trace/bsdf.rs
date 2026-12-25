//! Scattering closures of the ray tracer and their combination into one BSDF.
//!
//! A material shader builds its BSDF from closures — Lambert, Fresnel-weighted diffuse,
//! microfacet reflection (isotropic or anisotropic, GGX or Beckmann, optionally under a
//! coating), perfect mirror, straight transmission, smooth and rough dielectrics and thin-sheet
//! rough transmission — scaled and summed with `mix` and `add`. Directions point away from
//! the surface: `wo` towards the viewer, `wi` towards the light.
//!
//! Sampling picks one closure in proportion to its estimated reflectance and samples it; the
//! value and density returned cover every non-singular closure, so light sampling and BSDF
//! sampling combine by multiple importance sampling.

use std::f32::consts::PI;
use std::sync::OnceLock;

use super::vec::V3;

/// The microfacet normal distribution.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Ndf {
    /// Beckmann (`ndf_type` 0).
    Beckmann,
    /// GGX / Trowbridge-Reitz (`ndf_type` 1).
    Ggx,
}

impl Ndf {
    /// From the shaders' `ndf_type` (0 Beckmann, anything else GGX).
    #[must_use]
    pub fn from_type(t: i32) -> Self {
        if t == 0 { Self::Beckmann } else { Self::Ggx }
    }
}

/// The smallest lobe width the microfacet closures use; narrower lobes are clamped.
pub const MIN_ALPHA: f32 = 1.0e-4;

/// An orthonormal frame: tangent, bitangent, normal.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Frame {
    /// Tangent.
    pub t: V3,
    /// Bitangent.
    pub b: V3,
    /// Normal.
    pub n: V3,
}

impl Frame {
    /// A frame around `n` with an arbitrary tangent.
    #[must_use]
    pub fn from_normal(n: V3) -> Self {
        // Duff et al., "Building an orthonormal basis, revisited".
        let sign = 1.0f32.copysign(n.z);
        let a = -1.0 / (sign + n.z);
        let b = n.x * n.y * a;
        let t = V3::new(1.0 + sign * n.x * n.x * a, sign * b, -sign * n.x);
        let bt = V3::new(b, sign + n.y * n.y * a, -n.y);
        Self { t, b: bt, n }
    }

    /// A frame around `n` whose tangent follows `t` (made perpendicular to `n`).
    #[must_use]
    pub fn from_normal_tangent(n: V3, t: V3) -> Self {
        let t = (t - n * t.dot(n)).normalize();
        if t.length() < 0.5 || !t.x.is_finite() {
            return Self::from_normal(n);
        }
        Self {
            t,
            b: n.cross(t),
            n,
        }
    }

    /// World to local.
    #[must_use]
    pub fn to_local(&self, v: V3) -> V3 {
        V3::new(v.dot(self.t), v.dot(self.b), v.dot(self.n))
    }

    /// Local to world.
    #[must_use]
    pub fn to_world(&self, v: V3) -> V3 {
        self.t * v.x + self.b * v.y + self.n * v.z
    }
}

/// Schlick's Fresnel with a coloured reflectance at normal incidence.
#[must_use]
pub fn schlick(f0: V3, cos: f32) -> V3 {
    let m = (1.0 - cos.clamp(0.0, 1.0)).powi(5);
    f0 * (1.0 - m) + V3::splat(m)
}

/// Schlick's Fresnel with a scalar reflectance at normal incidence.
#[must_use]
pub fn schlick1(f0: f32, cos: f32) -> f32 {
    let m = (1.0 - cos.clamp(0.0, 1.0)).powi(5);
    f0 * (1.0 - m) + m
}

/// The exact Fresnel reflectance of a dielectric interface for unpolarised light; `eta` is
/// the ratio of the indices (transmitted side over incident side). 1 under total internal
/// reflection.
#[must_use]
pub fn fresnel_dielectric(cos_i: f32, eta: f32) -> f32 {
    let cos_i = cos_i.clamp(-1.0, 1.0).abs();
    let sin2_t = (1.0 - cos_i * cos_i) / (eta * eta);
    if sin2_t >= 1.0 {
        return 1.0;
    }
    let cos_t = (1.0 - sin2_t).sqrt();
    let rs = (cos_i - eta * cos_t) / (cos_i + eta * cos_t);
    let rp = (eta * cos_i - cos_t) / (eta * cos_i + cos_t);
    0.5 * (rs * rs + rp * rp)
}

fn reflect(v: V3, n: V3) -> V3 {
    n * (2.0 * v.dot(n)) - v
}

/// `v` (pointing away from the surface on the side of `n`) refracted through the interface
/// with index ratio `eta` = transmitted / incident; `None` under total internal reflection.
fn refract(v: V3, n: V3, eta: f32) -> Option<V3> {
    let cos_i = v.dot(n);
    let sin2_t = (1.0 - cos_i * cos_i).max(0.0) / (eta * eta);
    if sin2_t >= 1.0 {
        return None;
    }
    let cos_t = (1.0 - sin2_t).sqrt();
    Some(-v / eta + n * (cos_i / eta - cos_t))
}

/// A microfacet distribution with its widths along the frame's tangent and bitangent.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Microfacet {
    /// The frame.
    pub frame: Frame,
    /// Width along the tangent.
    pub ax: f32,
    /// Width along the bitangent.
    pub ay: f32,
    /// Distribution.
    pub ndf: Ndf,
}

impl Microfacet {
    /// An isotropic distribution around `n`.
    #[must_use]
    pub fn isotropic(n: V3, alpha: f32, ndf: Ndf) -> Self {
        let a = alpha.max(MIN_ALPHA);
        Self {
            frame: Frame::from_normal(n),
            ax: a,
            ay: a,
            ndf,
        }
    }

    /// An anisotropic distribution around `n` with its first width along `t`.
    #[must_use]
    pub fn anisotropic(n: V3, t: V3, ax: f32, ay: f32, ndf: Ndf) -> Self {
        Self {
            frame: Frame::from_normal_tangent(n, t),
            ax: ax.max(MIN_ALPHA),
            ay: ay.max(MIN_ALPHA),
            ndf,
        }
    }

    /// The density of microfacet normals `h` (local coordinates, z up).
    #[must_use]
    pub fn d(&self, h: V3) -> f32 {
        if h.z <= 0.0 {
            return 0.0;
        }
        let cos2 = h.z * h.z;
        let tx = h.x / self.ax;
        let ty = h.y / self.ay;
        match self.ndf {
            Ndf::Ggx => {
                let k = tx * tx + ty * ty + cos2;
                1.0 / (PI * self.ax * self.ay * k * k)
            }
            Ndf::Beckmann => {
                let tan2 = (tx * tx + ty * ty) / cos2;
                (-tan2).exp() / (PI * self.ax * self.ay * cos2 * cos2)
            }
        }
    }

    /// Smith's Λ for direction `v` (local).
    fn lambda(&self, v: V3) -> f32 {
        let cos2 = v.z * v.z;
        if cos2 >= 1.0 {
            return 0.0;
        }
        let a2 = (v.x * self.ax).powi(2) + (v.y * self.ay).powi(2);
        let tan2_a2 = a2 / cos2.max(1.0e-12);
        match self.ndf {
            Ndf::Ggx => 0.5 * (-1.0 + (1.0 + tan2_a2).sqrt()),
            Ndf::Beckmann => {
                let a = 1.0 / tan2_a2.sqrt().max(1.0e-12);
                if a >= 1.6 {
                    0.0
                } else {
                    (1.0 - 1.259 * a + 0.396 * a * a) / (3.535 * a + 2.181 * a * a)
                }
            }
        }
    }

    /// Smith's masking of one direction.
    #[must_use]
    pub fn g1(&self, v: V3) -> f32 {
        1.0 / (1.0 + self.lambda(v))
    }

    /// Smith's height-correlated masking-shadowing of a pair.
    #[must_use]
    pub fn g2(&self, a: V3, b: V3) -> f32 {
        1.0 / (1.0 + self.lambda(a) + self.lambda(b))
    }

    /// A microfacet normal drawn in proportion to `D(h) cos(h)` (local).
    #[must_use]
    pub fn sample_h(&self, u: f32, v: f32) -> V3 {
        let phi0 = 2.0 * PI * v;
        // Anisotropic azimuth: stretch the circle by the two widths.
        let (sp, cp) = phi0.sin_cos();
        let dir = V3::new(self.ax * cp, self.ay * sp, 0.0);
        let len = (dir.x * dir.x + dir.y * dir.y).sqrt();
        let (cphi, sphi) = (dir.x / len, dir.y / len);
        let inv_a2 = (cphi / self.ax).powi(2) + (sphi / self.ay).powi(2);
        let tan2 = match self.ndf {
            Ndf::Ggx => u / ((1.0 - u).max(1.0e-12) * inv_a2),
            Ndf::Beckmann => -(1.0 - u).max(1.0e-12).ln() / inv_a2,
        };
        let cos = 1.0 / (1.0 + tan2).sqrt();
        let sin = (1.0 - cos * cos).max(0.0).sqrt();
        V3::new(sin * cphi, sin * sphi, cos)
    }
}

/// Directional albedo tables of the microfacet lobe, used by the Fresnel-weighted diffuse
/// closure: for Schlick's Fresnel, E(μ, α, f0) = f0·A(μ, α) + B(μ, α).
struct AlbedoTable {
    a: Vec<f32>,
    b: Vec<f32>,
    /// Hemispherical averages of A and B per α.
    avg_a: Vec<f32>,
    avg_b: Vec<f32>,
}

const TABLE_N: usize = 32;

fn table_coords(x: f32) -> (usize, usize, f32) {
    #[allow(clippy::cast_precision_loss)]
    let f = x.clamp(0.0, 1.0) * (TABLE_N - 1) as f32;
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    let i = (f as usize).min(TABLE_N - 2);
    #[allow(clippy::cast_precision_loss)]
    (i, i + 1, f - i as f32)
}

impl AlbedoTable {
    fn build(ndf: Ndf) -> Self {
        let mut a = vec![0.0; TABLE_N * TABLE_N];
        let mut b = vec![0.0; TABLE_N * TABLE_N];
        let mut avg_a = vec![0.0; TABLE_N];
        let mut avg_b = vec![0.0; TABLE_N];
        // A fixed stratified grid over the half-vector distribution.
        const S: usize = 48;
        for ai in 0..TABLE_N {
            // The table runs over the user roughness r; the lobe width is r².
            #[allow(clippy::cast_precision_loss)]
            let r = ai as f32 / (TABLE_N - 1) as f32;
            let alpha = (r * r).max(MIN_ALPHA * 10.0);
            let mf = Microfacet::isotropic(V3::new(0.0, 0.0, 1.0), alpha, ndf);
            let mut sum_a = 0.0;
            let mut sum_b = 0.0;
            for mi in 0..TABLE_N {
                #[allow(clippy::cast_precision_loss)]
                let mu = (mi as f32 / (TABLE_N - 1) as f32).max(1.0e-3);
                let wo = V3::new((1.0 - mu * mu).sqrt(), 0.0, mu);
                let (mut ea, mut eb) = (0.0f32, 0.0f32);
                for i in 0..S {
                    for j in 0..S {
                        #[allow(clippy::cast_precision_loss)]
                        let (u, v) = ((i as f32 + 0.5) / S as f32, (j as f32 + 0.5) / S as f32);
                        let h = mf.sample_h(u, v);
                        let wi = reflect(wo, h);
                        if wi.z <= 0.0 {
                            continue;
                        }
                        let oh = wo.dot(h).max(0.0);
                        // weight = f·cos/pdf = G2·(o·h) / (cos_o·cos_h).
                        let w = mf.g2(wo, wi) * oh / (wo.z * h.z);
                        let m = (1.0 - oh).powi(5);
                        ea += w * (1.0 - m);
                        eb += w * m;
                    }
                }
                #[allow(clippy::cast_precision_loss)]
                let n = (S * S) as f32;
                a[ai * TABLE_N + mi] = ea / n;
                b[ai * TABLE_N + mi] = eb / n;
                // Average over the cosine-weighted hemisphere: 2∫E(μ)μ dμ.
                #[allow(clippy::cast_precision_loss)]
                let dmu = 1.0 / (TABLE_N - 1) as f32;
                let wgt = if mi == 0 || mi == TABLE_N - 1 {
                    0.5
                } else {
                    1.0
                };
                sum_a += 2.0 * ea / n * mu * dmu * wgt;
                sum_b += 2.0 * eb / n * mu * dmu * wgt;
            }
            avg_a[ai] = sum_a;
            avg_b[ai] = sum_b;
        }
        Self { a, b, avg_a, avg_b }
    }

    fn lookup(&self, mu: f32, alpha: f32) -> (f32, f32) {
        let (a0, a1, fa) = table_coords(alpha);
        let (m0, m1, fm) = table_coords(mu);
        let at = |t: &[f32], ai: usize, mi: usize| t[ai * TABLE_N + mi];
        let bil = |t: &[f32]| {
            let lo = at(t, a0, m0) * (1.0 - fm) + at(t, a0, m1) * fm;
            let hi = at(t, a1, m0) * (1.0 - fm) + at(t, a1, m1) * fm;
            lo * (1.0 - fa) + hi * fa
        };
        (bil(&self.a), bil(&self.b))
    }

    fn average(&self, alpha: f32) -> (f32, f32) {
        let (a0, a1, fa) = table_coords(alpha);
        (
            self.avg_a[a0] * (1.0 - fa) + self.avg_a[a1] * fa,
            self.avg_b[a0] * (1.0 - fa) + self.avg_b[a1] * fa,
        )
    }
}

fn albedo_table(ndf: Ndf) -> &'static AlbedoTable {
    static GGX: OnceLock<AlbedoTable> = OnceLock::new();
    static BECKMANN: OnceLock<AlbedoTable> = OnceLock::new();
    match ndf {
        Ndf::Ggx => GGX.get_or_init(|| AlbedoTable::build(Ndf::Ggx)),
        Ndf::Beckmann => BECKMANN.get_or_init(|| AlbedoTable::build(Ndf::Beckmann)),
    }
}

/// The directional albedo of a microfacet reflection lobe with Schlick reflectance `f0`.
#[must_use]
pub fn microfacet_albedo(f0: V3, mu: f32, alpha: f32, ndf: Ndf) -> V3 {
    let (a, b) = albedo_table(ndf).lookup(mu, alpha.sqrt());
    (f0 * a + V3::splat(b)).map(|v| v.clamp(0.0, 1.0))
}

fn microfacet_average(f0: V3, alpha: f32, ndf: Ndf) -> V3 {
    let (a, b) = albedo_table(ndf).average(alpha.sqrt());
    (f0 * a + V3::splat(b)).map(|v| v.clamp(0.0, 1.0))
}

/// One closure.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Closure {
    /// `lambert(albedo, n)`: ideal diffuse reflection.
    Lambert {
        /// Normal.
        n: V3,
        /// Whether light may arrive from behind the geometric surface (`false` for the
        /// ground, which never shades its underside).
        two_sided: bool,
    },
    /// `diffuse_fresnel(albedo, n, f0, roughness, ndf)`: diffuse reflection under a
    /// microfacet interface, losing the energy the interface reflects on the way in and out.
    DiffuseFresnel {
        /// Normal.
        n: V3,
        /// Reflectance of the interface at normal incidence.
        f0: V3,
        /// Lobe width of the interface.
        alpha: f32,
        /// Distribution of the interface.
        ndf: Ndf,
    },
    /// `microfacet_reflection(albedo, n, [t,] f0, [bottom_f0,] αu, [αv,] ndf)`.
    MicrofacetReflection {
        /// The distribution.
        mf: Microfacet,
        /// Reflectance at normal incidence.
        f0: V3,
        /// The reflectance under a coating whose reflectance is `f0` (layered materials): the
        /// lobe then reflects with `bottom_f0` and loses what the coating reflects.
        bottom_f0: Option<V3>,
    },
    /// `reflection(albedo, n)`: perfect mirror.
    Mirror {
        /// Normal.
        n: V3,
    },
    /// `transparent(color)`: light continues in a straight line.
    Transparent,
    /// `refraction(albedo, n, ior)`: perfect refraction with no reflection.
    Refraction {
        /// Normal (on the incident side).
        n: V3,
        /// Index of refraction.
        ior: f32,
    },
    /// `dielectric(albedo, n, ior)`: smooth glass, mirror and refraction split by Fresnel.
    Dielectric {
        /// Normal.
        n: V3,
        /// Index of refraction.
        ior: f32,
    },
    /// `microfacet(albedo, n, [t,] αu, [αv,] ior, ndf)`: rough glass.
    RoughDielectric {
        /// The distribution.
        mf: Microfacet,
        /// Index of refraction.
        ior: f32,
    },
    /// `microfacet_transmission(color, n, αt, f0, αr, ndf)`: a thin sheet that lets light
    /// through, spread by a rough lobe around the straight-through direction.
    ThinTransmission {
        /// The transmission distribution.
        mf: Microfacet,
        /// Reflectance of the sheet's surface.
        f0: V3,
        /// Lobe width of the sheet's reflection (isotropic equivalent).
        alpha_r: f32,
        /// Distribution of the sheet's reflection.
        ndf_r: Ndf,
    },
    /// The way into a translucent body (`bssrdf_diffuse_fresnel`): light crosses a rough
    /// Fresnel interface diffusely into the body, where the medium takes over.
    SubsurfaceEntry {
        /// Outward normal.
        n: V3,
        /// Reflectance of the interface.
        f0: V3,
        /// Lobe width of the interface.
        alpha: f32,
        /// Distribution of the interface.
        ndf: Ndf,
    },
    /// `wood_fiber(color, n, roughness, fiber)`: the highlight of a surface of parallel
    /// fibres — a cone around the mirror direction with respect to the fibre axis, with a
    /// Gaussian longitudinal width `roughness` (radians) and a uniform azimuth.
    WoodFiber {
        /// Surface normal.
        n: V3,
        /// Fibre direction.
        fiber: V3,
        /// Longitudinal width.
        roughness: f32,
    },
}

impl Closure {
    /// Whether the closure is singular (sampled only).
    #[must_use]
    pub fn is_delta(&self) -> bool {
        matches!(
            self,
            Self::Mirror { .. }
                | Self::Transparent
                | Self::Refraction { .. }
                | Self::Dielectric { .. }
        )
    }
}

/// A closure with its colour weight.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Lobe {
    /// Colour weight (albedo times the mix factors).
    pub weight: V3,
    /// The closure.
    pub closure: Closure,
}

/// A BSDF: weighted closures.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Bsdf {
    /// The lobes.
    pub lobes: Vec<Lobe>,
}

/// A sampled direction.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BsdfSample {
    /// The new direction.
    pub wi: V3,
    /// BSDF value × |cos| / pdf, the path throughput factor.
    pub weight: V3,
    /// The density (0 for singular closures).
    pub pdf: f32,
    /// Whether a singular closure was sampled.
    pub delta: bool,
    /// Whether the direction crosses the surface.
    pub transmitted: bool,
    /// For a refracting closure, the index ratio crossed (outside over inside on entry).
    pub eta: Option<f32>,
}

fn lum(c: V3) -> f32 {
    0.2126 * c.x + 0.7152 * c.y + 0.0722 * c.z
}

fn cosine_hemisphere(u: f32, v: f32) -> V3 {
    let r = u.sqrt();
    let phi = 2.0 * PI * v;
    V3::new(r * phi.cos(), r * phi.sin(), (1.0 - u).max(0.0).sqrt())
}

impl Bsdf {
    /// A BSDF of one closure with weight `w`.
    #[must_use]
    pub fn single(weight: V3, closure: Closure) -> Self {
        Self {
            lobes: vec![Lobe { weight, closure }],
        }
    }

    /// The sum of two BSDFs: every lobe of both.
    #[must_use]
    pub fn merged(mut self, b: Self) -> Self {
        self.lobes.extend(b.lobes);
        self
    }

    /// `mix(w, a, b)` = (1 − w)·a + w·b.
    #[must_use]
    pub fn mix(w: f32, a: Self, b: Self) -> Self {
        a.scaled(V3::splat(1.0 - w)).merged(b.scaled(V3::splat(w)))
    }

    /// `mix(w, a, b)` with a colour weight.
    #[must_use]
    pub fn mix3(w: V3, a: Self, b: Self) -> Self {
        a.scaled(V3::ONE - w).merged(b.scaled(w))
    }

    /// Every lobe scaled by `s`.
    #[must_use]
    pub fn scaled(mut self, s: V3) -> Self {
        for l in &mut self.lobes {
            l.weight *= s;
        }
        self
    }

    /// Whether every lobe is singular.
    #[must_use]
    pub fn all_delta(&self) -> bool {
        self.lobes.iter().all(|l| l.closure.is_delta())
    }

    /// The rough sampling weight of each lobe as seen from `wo`.
    fn pick_weights(&self, wo: V3) -> Vec<f32> {
        self.lobes
            .iter()
            .map(|l| {
                let est = match l.closure {
                    Closure::DiffuseFresnel { n, f0, alpha, ndf } => {
                        V3::ONE - microfacet_albedo(f0, wo.dot(n).abs(), alpha, ndf)
                    }
                    Closure::MicrofacetReflection { mf, f0, bottom_f0 } => {
                        let mu = wo.dot(mf.frame.n).abs();
                        match bottom_f0 {
                            None => microfacet_albedo(f0, mu, (mf.ax * mf.ay).sqrt(), mf.ndf),
                            Some(b) => microfacet_albedo(b, mu, (mf.ax * mf.ay).sqrt(), mf.ndf),
                        }
                    }
                    _ => V3::ONE,
                };
                lum(l.weight * est).max(0.0)
            })
            .collect()
    }

    /// The value (BSDF × |cos wi|, summed over non-singular lobes) and the combined density.
    #[must_use]
    pub fn eval(&self, wo: V3, wi: V3, ng: V3) -> (V3, f32) {
        let w = self.pick_weights(wo);
        let total: f32 = w.iter().sum();
        if total <= 0.0 {
            return (V3::ZERO, 0.0);
        }
        let mut f = V3::ZERO;
        let mut pdf = 0.0;
        for (l, pw) in self.lobes.iter().zip(&w) {
            let (v, p) = eval_closure(&l.closure, wo, wi, ng);
            f += l.weight * v;
            pdf += pw / total * p;
        }
        (f, pdf)
    }

    /// Samples a direction.
    #[must_use]
    pub fn sample(&self, wo: V3, ng: V3, pick: f32, u: f32, v: f32) -> Option<BsdfSample> {
        let w = self.pick_weights(wo);
        let total: f32 = w.iter().sum();
        if total <= 0.0 {
            return None;
        }
        let mut acc = 0.0;
        let mut chosen = self.lobes.len() - 1;
        let target = pick * total;
        for (i, pw) in w.iter().enumerate() {
            acc += pw;
            if target < acc {
                chosen = i;
                break;
            }
        }
        let lobe = &self.lobes[chosen];
        let p_choice = w[chosen] / total;
        if p_choice <= 0.0 {
            return None;
        }
        // The remapped first number decides branches inside a singular closure.
        let sub = ((target - (acc - w[chosen])) / w[chosen]).clamp(0.0, 0.999_999);
        if lobe.closure.is_delta() {
            let (wi, value, transmitted, eta) = sample_delta(&lobe.closure, wo, sub)?;
            return Some(BsdfSample {
                wi,
                weight: lobe.weight * value / p_choice,
                pdf: 0.0,
                delta: true,
                transmitted,
                eta,
            });
        }
        let (wi, eta) = sample_closure(&lobe.closure, wo, ng, sub, u, v)?;
        let (f, pdf) = self.eval(wo, wi, ng);
        if pdf <= 0.0 {
            return None;
        }
        Some(BsdfSample {
            wi,
            weight: f / pdf,
            pdf,
            delta: false,
            transmitted: wi.dot(ng) * wo.dot(ng) < 0.0,
            eta,
        })
    }

    /// The colour a ray continuing straight through keeps (the `transparent` closures), used
    /// by shadow rays.
    #[must_use]
    pub fn straight_through(&self) -> V3 {
        let mut c = V3::ZERO;
        for l in &self.lobes {
            if matches!(l.closure, Closure::Transparent)
                || matches!(l.closure, Closure::Refraction { ior, .. } if (ior - 1.0).abs() < 1.0e-6)
            {
                c += l.weight;
            }
        }
        c
    }
}

/// Value × |cos wi| and density of one non-singular closure.
fn eval_closure(c: &Closure, wo: V3, wi: V3, ng: V3) -> (V3, f32) {
    match *c {
        Closure::Lambert { n, two_sided } => {
            let n = if wo.dot(n) < 0.0 && two_sided { -n } else { n };
            let ci = wi.dot(n);
            let co = wo.dot(n);
            if ci <= 0.0 || co <= 0.0 || (!two_sided && wi.dot(ng) * wo.dot(ng) <= 0.0) {
                return (V3::ZERO, 0.0);
            }
            (V3::splat(ci / PI), ci / PI)
        }
        Closure::DiffuseFresnel { n, f0, alpha, ndf } => {
            let ci = wi.dot(n);
            let co = wo.dot(n);
            if ci <= 0.0 || co <= 0.0 {
                return (V3::ZERO, 0.0);
            }
            let eo = microfacet_albedo(f0, co, alpha, ndf);
            let ei = microfacet_albedo(f0, ci, alpha, ndf);
            let avg = microfacet_average(f0, alpha, ndf);
            let norm = (V3::ONE - avg).map(|x| x.max(1.0e-4));
            let k = (V3::ONE - eo) * (V3::ONE - ei);
            let k = V3::new(k.x / norm.x, k.y / norm.y, k.z / norm.z);
            (k * (ci / PI), ci / PI)
        }
        Closure::MicrofacetReflection { mf, f0, bottom_f0 } => {
            let o = mf.frame.to_local(wo);
            let i = mf.frame.to_local(wi);
            if o.z <= 0.0 || i.z <= 0.0 {
                return (V3::ZERO, 0.0);
            }
            let h = (o + i).normalize();
            let d = mf.d(h);
            let oh = o.dot(h).max(0.0);
            let g = mf.g2(o, i);
            let fr = match bottom_f0 {
                None => schlick(f0, oh),
                Some(b) => {
                    schlick(b, oh) * (V3::ONE - schlick(f0, o.z)) * (V3::ONE - schlick(f0, i.z))
                }
            };
            let value = fr * (d * g / (4.0 * o.z));
            let pdf = d * h.z / (4.0 * oh.max(1.0e-8));
            (value, pdf)
        }
        Closure::RoughDielectric { mf, ior } => rough_dielectric_eval(&mf, ior, wo, wi),
        Closure::ThinTransmission {
            mf,
            f0,
            alpha_r,
            ndf_r,
        } => {
            let o = mf.frame.to_local(wo);
            let mut i = mf.frame.to_local(wi);
            if o.z <= 0.0 || i.z >= 0.0 {
                return (V3::ZERO, 0.0);
            }
            // Mirror the transmitted direction through the sheet and treat it as a
            // reflection about the straight-through direction.
            i.z = -i.z;
            let h = (o + i).normalize();
            let d = mf.d(h);
            let oh = o.dot(h).max(0.0);
            let g = mf.g2(o, i);
            // The energy the reflection takes on the way in and out is lost, as for the
            // Fresnel-weighted diffuse closure.
            let eo = microfacet_albedo(f0, o.z, alpha_r, ndf_r);
            let ei = microfacet_albedo(f0, i.z, alpha_r, ndf_r);
            let avg = microfacet_average(f0, alpha_r, ndf_r);
            let k = (V3::ONE - eo) * (V3::ONE - ei);
            let t = V3::new(
                k.x / (1.0 - avg.x).max(1.0e-4),
                k.y / (1.0 - avg.y).max(1.0e-4),
                k.z / (1.0 - avg.z).max(1.0e-4),
            );
            let value = t * (d * g / (4.0 * o.z));
            let pdf = d * h.z / (4.0 * oh.max(1.0e-8));
            (value, pdf)
        }
        Closure::SubsurfaceEntry { n, f0, alpha, ndf } => {
            let co = wo.dot(n);
            let ci = -wi.dot(n);
            if co <= 0.0 || ci <= 0.0 {
                return (V3::ZERO, 0.0);
            }
            let t = V3::ONE - microfacet_albedo(f0, co, alpha, ndf);
            (t * (ci / PI), ci / PI)
        }
        Closure::WoodFiber {
            n,
            fiber,
            roughness,
        } => {
            let ci = wi.dot(n);
            if ci <= 0.0 || wo.dot(n) <= 0.0 {
                return (V3::ZERO, 0.0);
            }
            let theta_i = wi.dot(fiber).clamp(-1.0, 1.0).asin();
            let theta_o = wo.dot(fiber).clamp(-1.0, 1.0).asin();
            let pdf = fiber_density(theta_i + theta_o, roughness, theta_i);
            (V3::splat(pdf * ci), pdf)
        }
        Closure::Mirror { .. }
        | Closure::Transparent
        | Closure::Refraction { .. }
        | Closure::Dielectric { .. } => (V3::ZERO, 0.0),
    }
}

/// The fibre lobe's density over directions: a Gaussian in θi + θo times a uniform azimuth,
/// divided by cos θi (the solid angle element is cos θ dθ dφ).
fn fiber_density(sum: f32, beta: f32, theta_i: f32) -> f32 {
    let beta = beta.max(1.0e-3);
    let g = (-(sum * sum) / (2.0 * beta * beta)).exp() / (beta * (2.0 * PI).sqrt());
    let c = theta_i.cos().max(1.0e-4);
    g / (2.0 * PI * c)
}

fn rough_dielectric_eval(mf: &Microfacet, ior: f32, wo: V3, wi: V3) -> (V3, f32) {
    let mut o = mf.frame.to_local(wo);
    let mut i = mf.frame.to_local(wi);
    if o.z == 0.0 || i.z == 0.0 {
        return (V3::ZERO, 0.0);
    }
    // Work as if the viewer were outside: flip both when it is inside.
    let entering = o.z > 0.0;
    let eta = if entering { ior } else { 1.0 / ior };
    if !entering {
        o = -o;
        i = -i;
    }
    if i.z > 0.0 {
        // Reflection.
        let h = (o + i).normalize();
        let d = mf.d(h);
        let oh = o.dot(h);
        if oh <= 0.0 {
            return (V3::ZERO, 0.0);
        }
        let f = fresnel_dielectric(oh, eta);
        let g = mf.g2(o, i);
        let value = f * d * g / (4.0 * o.z);
        let pdf = f * d * h.z / (4.0 * oh);
        (V3::splat(value), pdf)
    } else {
        // Transmission: the half vector of Walter et al.
        let mut h = -(o + i * eta);
        h = h.normalize();
        if h.z < 0.0 {
            h = -h;
        }
        let oh = o.dot(h);
        let ih = i.dot(h);
        if oh <= 0.0 || ih >= 0.0 {
            return (V3::ZERO, 0.0);
        }
        let f = fresnel_dielectric(oh, eta);
        let d = mf.d(h);
        let g = mf.g2(o, -i);
        let denom = (oh + eta * ih).powi(2);
        // Radiance is scaled by 1/eta² crossing the interface.
        let value = (1.0 - f) * d * g * oh * ih.abs() / (o.z * denom) / (eta * eta);
        let pdf = (1.0 - f) * d * h.z * eta * eta * ih.abs() / denom;
        (V3::splat(value), pdf)
    }
}

/// Draws a direction from a non-singular closure; returns it with the index ratio crossed.
fn sample_closure(
    c: &Closure,
    wo: V3,
    ng: V3,
    sub: f32,
    u: f32,
    v: f32,
) -> Option<(V3, Option<f32>)> {
    match *c {
        Closure::Lambert { n, two_sided } => {
            let n = if wo.dot(n) < 0.0 && two_sided { -n } else { n };
            let f = Frame::from_normal(n);
            let _ = ng;
            Some((f.to_world(cosine_hemisphere(u, v)), None))
        }
        Closure::DiffuseFresnel { n, .. } => {
            let f = Frame::from_normal(n);
            Some((f.to_world(cosine_hemisphere(u, v)), None))
        }
        Closure::MicrofacetReflection { mf, .. } => {
            let o = mf.frame.to_local(wo);
            if o.z <= 0.0 {
                return None;
            }
            let h = mf.sample_h(u, v);
            let i = reflect(o, h);
            (i.z > 0.0).then(|| (mf.frame.to_world(i), None))
        }
        Closure::ThinTransmission { mf, .. } => {
            let o = mf.frame.to_local(wo);
            if o.z <= 0.0 {
                return None;
            }
            let h = mf.sample_h(u, v);
            let mut i = reflect(o, h);
            if i.z <= 0.0 {
                return None;
            }
            i.z = -i.z;
            Some((mf.frame.to_world(i), None))
        }
        Closure::RoughDielectric { mf, ior } => {
            let mut o = mf.frame.to_local(wo);
            let entering = o.z > 0.0;
            let eta = if entering { ior } else { 1.0 / ior };
            if !entering {
                o = -o;
            }
            let h = mf.sample_h(u, v);
            let oh = o.dot(h);
            if oh <= 0.0 {
                return None;
            }
            let f = fresnel_dielectric(oh, eta);
            let mut i = if sub < f {
                reflect(o, h)
            } else {
                refract(o, h, eta)?
            };
            let crossed = i.z < 0.0;
            if !entering {
                i = -i;
            }
            Some((mf.frame.to_world(i), crossed.then_some(eta)))
        }
        Closure::SubsurfaceEntry { n, .. } => {
            let f = Frame::from_normal(-n);
            Some((f.to_world(cosine_hemisphere(u, v)), None))
        }
        Closure::WoodFiber {
            n,
            fiber,
            roughness,
        } => {
            let theta_o = wo.dot(fiber).clamp(-1.0, 1.0).asin();
            // Box-Muller for the Gaussian offset.
            let g = (-2.0 * (1.0 - u).max(1.0e-12).ln()).sqrt() * (2.0 * PI * sub).cos();
            let theta_i = (-theta_o + g * roughness.max(1.0e-3)).clamp(-PI / 2.0, PI / 2.0);
            let phi = 2.0 * PI * v;
            let f = Frame::from_normal(fiber);
            let (st, ct) = theta_i.sin_cos();
            let wi = fiber * st + (f.t * phi.cos() + f.b * phi.sin()) * ct;
            (wi.dot(n) > 0.0).then_some((wi, None))
        }
        Closure::Mirror { .. }
        | Closure::Transparent
        | Closure::Refraction { .. }
        | Closure::Dielectric { .. } => None,
    }
}

/// Samples a singular closure: direction, weight (without the lobe weight), whether it
/// crosses the surface and the index ratio crossed.
fn sample_delta(c: &Closure, wo: V3, sub: f32) -> Option<(V3, V3, bool, Option<f32>)> {
    match *c {
        Closure::Mirror { n } => {
            let n = if wo.dot(n) < 0.0 { -n } else { n };
            Some((reflect(wo, n), V3::ONE, false, None))
        }
        Closure::Transparent => Some((-wo, V3::ONE, true, None)),
        Closure::Refraction { n, ior } => {
            let entering = wo.dot(n) > 0.0;
            let (n, eta) = if entering { (n, ior) } else { (-n, 1.0 / ior) };
            if (eta - 1.0).abs() < 1.0e-6 {
                return Some((-wo, V3::ONE, true, None));
            }
            let t = refract(wo, n, eta)?;
            Some((t, V3::splat(1.0 / (eta * eta)), true, Some(eta)))
        }
        Closure::Dielectric { n, ior } => {
            let entering = wo.dot(n) > 0.0;
            let (n, eta) = if entering { (n, ior) } else { (-n, 1.0 / ior) };
            let f = fresnel_dielectric(wo.dot(n), eta);
            if sub < f {
                Some((reflect(wo, n), V3::ONE, false, None))
            } else {
                let t = refract(wo, n, eta)?;
                Some((t, V3::splat(1.0 / (eta * eta)), true, Some(eta)))
            }
        }
        _ => None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::render::trace::rng::Rng;

    fn furnace(b: &Bsdf, wo: V3, n: usize) -> V3 {
        let mut r = Rng::new(3, 9);
        let mut acc = V3::ZERO;
        let ng = V3::new(0.0, 0.0, 1.0);
        for _ in 0..n {
            if let Some(s) = b.sample(wo, ng, r.next_f32(), r.next_f32(), r.next_f32()) {
                acc += s.weight;
            }
        }
        #[allow(clippy::cast_precision_loss)]
        let k = 1.0 / n as f32;
        acc * k
    }

    #[test]
    fn lambert_conserves_energy() {
        let n = V3::new(0.0, 0.0, 1.0);
        let b = Bsdf::single(
            V3::ONE,
            Closure::Lambert {
                n,
                two_sided: false,
            },
        );
        let e = furnace(&b, V3::new(0.3, 0.1, 0.9).normalize(), 20_000);
        assert!((e.x - 1.0).abs() < 1.0e-3, "{e:?}");
    }

    #[test]
    fn white_microfacet_loses_little_energy() {
        // With f0 = 1 the only loss is single-scattering masking.
        for ndf in [Ndf::Ggx, Ndf::Beckmann] {
            let mf = Microfacet::isotropic(V3::new(0.0, 0.0, 1.0), 0.04, ndf);
            let b = Bsdf::single(
                V3::ONE,
                Closure::MicrofacetReflection {
                    mf,
                    f0: V3::ONE,
                    bottom_f0: None,
                },
            );
            let e = furnace(&b, V3::new(0.0, 0.0, 1.0), 50_000);
            assert!(e.x > 0.95 && e.x <= 1.01, "{ndf:?} {e:?}");
            let table = microfacet_albedo(V3::ONE, 1.0, 0.04, ndf);
            assert!((table.x - e.x).abs() < 0.02, "{ndf:?} {table:?} {e:?}");
        }
    }

    #[test]
    fn diffuse_fresnel_plus_specular_is_below_one() {
        let n = V3::new(0.0, 0.0, 1.0);
        let alpha = 0.09;
        let spec = Bsdf::single(
            V3::ONE,
            Closure::MicrofacetReflection {
                mf: Microfacet::isotropic(n, alpha, Ndf::Ggx),
                f0: V3::splat(0.04),
                bottom_f0: None,
            },
        );
        let diff = Bsdf::single(
            V3::ONE,
            Closure::DiffuseFresnel {
                n,
                f0: V3::splat(0.04),
                alpha,
                ndf: Ndf::Ggx,
            },
        );
        let b = diff.merged(spec);
        for wo in [V3::new(0.0, 0.0, 1.0), V3::new(0.8, 0.0, 0.6)] {
            let e = furnace(&b, wo, 40_000);
            assert!(e.x > 0.85 && e.x < 1.03, "{wo:?} {e:?}");
        }
    }

    #[test]
    fn smooth_glass_is_lossless_outside_in() {
        let n = V3::new(0.0, 0.0, 1.0);
        let b = Bsdf::single(V3::ONE, Closure::Dielectric { n, ior: 1.5 });
        let wo = V3::new(0.0, 0.0, 1.0);
        // Fresnel at normal incidence is 0.04.
        assert!((fresnel_dielectric(1.0, 1.5) - 0.04).abs() < 1.0e-6);
        let s = b.sample(wo, n, 0.5, 0.0, 0.0).unwrap();
        assert!(s.transmitted && s.delta);
        assert!((s.wi.z + 1.0).abs() < 1.0e-6);
    }

    #[test]
    fn eval_matches_sampling_density() {
        // The density reported by eval integrates to about one over the sphere.
        let n = V3::new(0.0, 0.0, 1.0);
        let mf = Microfacet::anisotropic(n, V3::new(1.0, 0.0, 0.0), 0.3, 0.1, Ndf::Ggx);
        let b = Bsdf::single(
            V3::ONE,
            Closure::MicrofacetReflection {
                mf,
                f0: V3::splat(0.5),
                bottom_f0: None,
            },
        );
        let wo = V3::new(0.3, 0.2, 0.9).normalize();
        let mut r = Rng::new(5, 5);
        let mut sum = 0.0f64;
        let count = 200_000;
        for _ in 0..count {
            // Uniform sphere directions.
            let z = 1.0 - 2.0 * r.next_f32();
            let phi = 2.0 * PI * r.next_f32();
            let s = (1.0 - z * z).max(0.0).sqrt();
            let wi = V3::new(s * phi.cos(), s * phi.sin(), z);
            let (_, pdf) = b.eval(wo, wi, n);
            sum += f64::from(pdf) * 4.0 * std::f64::consts::PI;
        }
        let integral = sum / f64::from(count);
        assert!(integral > 0.9 && integral < 1.05, "{integral}");
    }
}
