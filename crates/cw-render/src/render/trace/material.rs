//! Material shaders of the ray tracer: the physically based appearance families (opaque,
//! metal, layered, transparent, glazing, wood), decals and the ground.
//!
//! Each shader turns its parameters and the shading point into a BSDF, an emission and a cull
//! decision, as the appearance's shader does: roughness below [`PERFECT_SPECULAR_ROUGHNESS`]
//! switches to singular closures, the user roughness is squared into the lobe width, the
//! anisotropic lobe's second width is `clamp(1 − anisotropy, 0.001, 1) × roughness`, maps
//! replace a value by `amount × lookup(transform × uv)`, and cut-out maps cull stochastically.

use std::sync::Arc;

use super::bsdf::{Bsdf, Closure, Microfacet, Ndf};
use super::subsurface::Medium;
use super::tonemap::ToneMap;
use super::vec::V3;
use super::wood::WoodParams;

/// Below this user roughness a lobe is a perfect mirror (or perfect refraction).
pub const PERFECT_SPECULAR_ROUGHNESS: f32 = 0.05;

/// The user roughness squared: the lobe width.
#[must_use]
pub fn user_roughness_to_lobe(r: f32) -> f32 {
    r * r
}

/// An 8-bit colour-bitmap channel to the linear value the renderer uses: the sRGB curve.
#[must_use]
pub fn srgb_decode(c: u8) -> f32 {
    let x = f64::from(c) / 255.0;
    let l = if x <= 0.04045 {
        x / 12.92
    } else {
        ((x + 0.055) / 1.055).powf(2.4)
    };
    #[allow(clippy::cast_possible_truncation)]
    {
        l as f32
    }
}

/// An RGBA texture with bilinear, repeating lookups.
#[derive(Clone, Debug, PartialEq)]
pub struct Texture {
    /// Width.
    pub width: usize,
    /// Height.
    pub height: usize,
    /// Texels (linear RGBA), rows from the top; texture coordinate v = 0 is the bottom row.
    pub texels: Vec<[f32; 4]>,
}

impl Texture {
    /// A texture of one colour.
    #[must_use]
    pub fn constant(c: [f32; 4]) -> Self {
        Self {
            width: 1,
            height: 1,
            texels: vec![c],
        }
    }

    /// A colour bitmap from 8-bit RGBA rows (top row first). The renderer decodes a colour
    /// bitmap's channels with the sRGB curve ([`srgb_decode`]), not the 2.2 power it applies
    /// to stored colours; alpha stays linear. Scalar maps (roughness, bump) are not covered.
    #[must_use]
    pub fn from_srgb8(width: usize, height: usize, rgba: &[u8]) -> Self {
        let lut: Vec<f32> = (0..=255u8).map(srgb_decode).collect();
        let texels = rgba
            .as_chunks::<4>()
            .0
            .iter()
            .take(width * height)
            .map(|p| {
                [
                    lut[usize::from(p[0])],
                    lut[usize::from(p[1])],
                    lut[usize::from(p[2])],
                    f32::from(p[3]) / 255.0,
                ]
            })
            .collect();
        Self {
            width,
            height,
            texels,
        }
    }

    /// A colour bitmap read from an image file (PNG, JPEG, TIFF or BMP); see
    /// [`Texture::from_srgb8`].
    ///
    /// # Errors
    /// The file cannot be read or decoded.
    pub fn load_color_bitmap(path: &std::path::Path) -> Result<Self, image::ImageError> {
        let img = image::open(path)?.to_rgba8();
        let (w, h) = img.dimensions();
        Ok(Self::from_srgb8(w as usize, h as usize, img.as_raw()))
    }

    /// A bitmap from 8-bit RGBA rows (top row first) whose channels are taken as stored,
    /// over 255: the renderer reads the bitmaps of scalar and unencoded colour slots
    /// (roughness, f0, fraction, rotation, normal maps, the mean-free-path modifier) without
    /// a decode curve.
    #[must_use]
    pub fn from_linear8(width: usize, height: usize, rgba: &[u8]) -> Self {
        let texels = rgba
            .as_chunks::<4>()
            .0
            .iter()
            .take(width * height)
            .map(|p| p.map(|c| f32::from(c) / 255.0))
            .collect();
        Self {
            width,
            height,
            texels,
        }
    }

    /// A bitmap read from an image file; see [`Texture::decode_bitmap`].
    ///
    /// # Errors
    /// The file cannot be read or decoded.
    pub fn load_bitmap(
        path: &std::path::Path,
        srgb: bool,
        invert: bool,
    ) -> Result<Self, image::ImageError> {
        Ok(Self::decode_bitmap(&image::open(path)?, srgb, invert))
    }

    /// A bitmap from a decoded image. With `invert` set, the stored bytes of the colour
    /// channels are inverted (`255 - c`) first (a grey image's one channel, then spread
    /// over red, green and blue), alpha kept; then the channels are decoded with the sRGB
    /// curve when `srgb` is set ([`Texture::from_srgb8`]) and taken as stored otherwise
    /// ([`Texture::from_linear8`]).
    #[must_use]
    pub fn decode_bitmap(img: &image::DynamicImage, srgb: bool, invert: bool) -> Self {
        let colour_channels = if img.color().has_color() { 3 } else { 1 };
        let mut rgba = img.to_rgba8();
        if invert {
            for p in rgba.pixels_mut() {
                for c in &mut p.0[..colour_channels] {
                    *c = !*c;
                }
                if colour_channels == 1 {
                    p.0[1] = p.0[0];
                    p.0[2] = p.0[0];
                }
            }
        }
        let (w, h) = rgba.dimensions();
        if srgb {
            Self::from_srgb8(w as usize, h as usize, rgba.as_raw())
        } else {
            Self::from_linear8(w as usize, h as usize, rgba.as_raw())
        }
    }

    fn texel(&self, x: isize, y: isize, repeat: [bool; 2]) -> [f32; 4] {
        #[allow(clippy::cast_possible_wrap)]
        let (w, h) = (self.width as isize, self.height as isize);
        let x = if repeat[0] {
            x.rem_euclid(w)
        } else {
            x.clamp(0, w - 1)
        };
        let y = if repeat[1] {
            y.rem_euclid(h)
        } else {
            y.clamp(0, h - 1)
        };
        #[allow(clippy::cast_sign_loss)]
        self.texels[(y * w + x) as usize]
    }

    /// The bilinear lookup at (u, v), repeating outside [0, 1].
    #[must_use]
    pub fn lookup(&self, uv: [f32; 2]) -> [f32; 4] {
        self.lookup_wrapped(uv, [true, true])
    }

    /// The bilinear lookup at (u, v), each direction repeating outside [0, 1] or held at
    /// its edge texels.
    #[must_use]
    pub fn lookup_wrapped(&self, uv: [f32; 2], repeat: [bool; 2]) -> [f32; 4] {
        if self.texels.is_empty() {
            return [0.0; 4];
        }
        #[allow(clippy::cast_precision_loss)]
        let fx = uv[0] * self.width as f32 - 0.5;
        // v runs up the image.
        #[allow(clippy::cast_precision_loss)]
        let fy = (1.0 - uv[1]) * self.height as f32 - 0.5;
        let (x0, y0) = (fx.floor(), fy.floor());
        let (tx, ty) = (fx - x0, fy - y0);
        #[allow(clippy::cast_possible_truncation)]
        let (x0, y0) = (x0 as isize, y0 as isize);
        let a = self.texel(x0, y0, repeat);
        let b = self.texel(x0 + 1, y0, repeat);
        let c = self.texel(x0, y0 + 1, repeat);
        let d = self.texel(x0 + 1, y0 + 1, repeat);
        let mut out = [0.0; 4];
        for k in 0..4 {
            let top = a[k] + (b[k] - a[k]) * tx;
            let bot = c[k] + (d[k] - c[k]) * tx;
            out[k] = top + (bot - top) * ty;
        }
        out
    }
}

/// A texture with its uv transform (3 × 3, row-major, applied to (u, v, 1)) and amount.
#[derive(Clone, Debug, PartialEq)]
pub struct MapSlot {
    /// The texture.
    pub texture: Arc<Texture>,
    /// The uv transform.
    pub transform: [f32; 9],
    /// The amount the lookup is scaled by.
    pub amount: f32,
    /// Whether the texture repeats along u and along v; a direction that does not repeat
    /// holds its edge texels.
    pub repeat: [bool; 2],
}

impl MapSlot {
    /// A map with the identity transform and amount 1.
    #[must_use]
    pub fn plain(texture: Arc<Texture>) -> Self {
        Self {
            texture,
            transform: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
            amount: 1.0,
            repeat: [true, true],
        }
    }

    /// The transformed coordinates (`textureMapping`).
    #[must_use]
    pub fn map_uv(&self, uv: [f32; 2]) -> [f32; 2] {
        let m = &self.transform;
        [
            m[0] * uv[0] + m[1] * uv[1] + m[2],
            m[3] * uv[0] + m[4] * uv[1] + m[5],
        ]
    }

    /// The raw lookup at the transformed coordinates.
    #[must_use]
    pub fn raw(&self, uv: [f32; 2]) -> [f32; 4] {
        self.texture.lookup_wrapped(self.map_uv(uv), self.repeat)
    }

    /// `amount × lookup.rgb`.
    #[must_use]
    pub fn rgb(&self, uv: [f32; 2]) -> V3 {
        let t = self.raw(uv);
        V3::new(t[0], t[1], t[2]) * self.amount
    }

    /// `amount × lookup.r`.
    #[must_use]
    pub fn r(&self, uv: [f32; 2]) -> f32 {
        self.raw(uv)[0] * self.amount
    }
}

/// A colour with an optional map.
#[derive(Clone, Debug, PartialEq)]
pub struct Color {
    /// The value.
    pub value: V3,
    /// The map replacing it.
    pub map: Option<MapSlot>,
}

impl Color {
    /// A plain colour.
    #[must_use]
    pub fn of(value: V3) -> Self {
        Self { value, map: None }
    }

    /// The value at `uv`.
    #[must_use]
    pub fn at(&self, uv: [f32; 2]) -> V3 {
        self.map.as_ref().map_or(self.value, |m| m.rgb(uv))
    }
}

/// A scalar with an optional map.
#[derive(Clone, Debug, PartialEq)]
pub struct Scalar {
    /// The value.
    pub value: f32,
    /// The map replacing it.
    pub map: Option<MapSlot>,
}

impl Scalar {
    /// A plain value.
    #[must_use]
    pub fn of(value: f32) -> Self {
        Self { value, map: None }
    }

    /// The value at `uv`.
    #[must_use]
    pub fn at(&self, uv: [f32; 2]) -> f32 {
        self.map.as_ref().map_or(self.value, |m| m.r(uv))
    }
}

/// A normal (or height-gradient) map.
#[derive(Clone, Debug, PartialEq)]
pub struct NormalMap {
    /// The map (its amount is unused).
    pub map: MapSlot,
    /// Whether it holds gradients made from a height map rather than normals.
    pub is_gradient: bool,
    /// Gradient scale factors (gradient maps).
    pub gradient_factors: [f32; 2],
    /// Normal scale (normal maps).
    pub scale: f32,
}

/// The parameters every physically based appearance shares.
#[derive(Clone, Debug, PartialEq)]
pub struct Surface {
    /// Albedo tint of the specular lobes.
    pub albedo: Color,
    /// Normal map.
    pub normal_map: Option<NormalMap>,
    /// Cut-out map.
    pub cutout: Option<MapSlot>,
    /// Roughness (user scale, 0..1).
    pub roughness: Scalar,
    /// Anisotropy (0 isotropic).
    pub anisotropy: Scalar,
    /// Rotation of the anisotropic frame (radians).
    pub rotation: Scalar,
    /// Normal distribution.
    pub ndf: Ndf,
    /// Use the smooth bump-normal adjustment instead of falling back to the shading normal.
    pub bump_adjust: bool,
}

impl Default for Surface {
    fn default() -> Self {
        Self {
            albedo: Color::of(V3::ONE),
            normal_map: None,
            cutout: None,
            roughness: Scalar::of(0.2),
            anisotropy: Scalar::of(0.0),
            rotation: Scalar::of(0.0),
            ndf: Ndf::Ggx,
            bump_adjust: false,
        }
    }
}

/// Opaque appearance parameters.
#[derive(Clone, Debug, PartialEq)]
pub struct Opaque {
    /// Shared surface parameters.
    pub surface: Surface,
    /// Diffuse albedo (a map is clamped to [0, 1]).
    pub albedo: Color,
    /// Reflectance at normal incidence.
    pub f0: Scalar,
    /// Translucency: mean free path scale and its colour modifier, when on.
    pub translucency: Option<(f32, Color)>,
    /// Emission: luminance and its colour modifier, when on.
    pub emission: Option<(f32, Color)>,
}

/// Metal appearance parameters.
#[derive(Clone, Debug, PartialEq)]
pub struct Metal {
    /// Shared surface parameters.
    pub surface: Surface,
    /// Reflectance at normal incidence (the metal's colour).
    pub f0: Color,
}

/// Layered appearance parameters (paint over a base).
#[derive(Clone, Debug, PartialEq)]
pub struct Layered {
    /// Shared surface parameters (the top coat).
    pub surface: Surface,
    /// Diffuse colour of the base.
    pub diffuse: Color,
    /// Reflectance of the base's flakes.
    pub bottom_f0: Color,
    /// Reflectance of the top coat.
    pub f0: Scalar,
    /// Roughness of the base's flakes.
    pub roughness: Scalar,
    /// Fraction of flakes.
    pub fraction: f32,
    /// Distribution of the base.
    pub ndf: Ndf,
    /// Normal map of the base.
    pub normal_map: Option<NormalMap>,
    /// Anisotropy of the base.
    pub anisotropy: Scalar,
    /// Rotation of the base's anisotropic frame.
    pub rotation: Scalar,
}

/// Transparent appearance parameters.
#[derive(Clone, Debug, PartialEq)]
pub struct Transparent {
    /// Shared surface parameters.
    pub surface: Surface,
    /// Index of refraction.
    pub ior: f32,
    /// Absorption coefficient of the medium (per cm).
    pub absorption: V3,
}

/// Glazing appearance parameters.
#[derive(Clone, Debug, PartialEq)]
pub struct Glazing {
    /// Shared surface parameters.
    pub surface: Surface,
    /// Transmission colour (a map replaces the surface albedo, as the shader does).
    pub transmission_color: Color,
    /// Transmission roughness.
    pub transmission_roughness: Scalar,
    /// Reflectance at normal incidence.
    pub f0: Color,
    /// Cull back faces.
    pub backface_culling: bool,
}

/// Decal parameters.
#[derive(Clone, Debug, PartialEq)]
pub struct Decal {
    /// Specular albedo.
    pub surface_albedo: V3,
    /// Roughness.
    pub roughness: f32,
    /// Distribution.
    pub ndf: Ndf,
    /// Reflectance.
    pub f0: f32,
    /// Opacity.
    pub opacity: f32,
    /// The uv set the image uses.
    pub uv_channel: usize,
    /// The image (with its amount); none culls the decal everywhere.
    pub albedo_map: Option<(Arc<Texture>, f32)>,
}

/// How the ground derives its diffuse albedo.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum GroundShading {
    /// De-lit environment: the environment's colour in the projected direction over the sky
    /// colour.
    Delighting,
    /// A display colour turned back into radiance through the tone mapper.
    SolidColorLdr(V3),
    /// A radiance colour.
    SolidColorHdr(V3),
}

/// The ground's parameters.
#[derive(Clone, Debug, PartialEq)]
pub struct Ground {
    /// Cull the underside.
    pub cull_backface: bool,
    /// Albedo source.
    pub shading: GroundShading,
    /// Reflections on.
    pub reflections: bool,
    /// Reflectance.
    pub f0: f32,
    /// Roughness (user scale).
    pub roughness: f32,
    /// Distribution.
    pub ndf: Ndf,
    /// Fade out with distance.
    pub fade: bool,
    /// Environment projection: pivot position for a projected (flattened) ground.
    pub pivot: Option<V3>,
    /// The scene centre projected on the ground.
    pub center: V3,
    /// The scene radius.
    pub radius: f32,
    /// The environment's mean radiance over the upper hemisphere (irradiance / π).
    pub sky_color: V3,
    /// Environment gain.
    pub env_gain: f32,
    /// Fade start, end and cull distances as multiples of the radius.
    pub fade_scales: [f32; 3],
    /// The tone mapper (for the LDR colour).
    pub tone: ToneMap,
    /// A matte object: seen by camera rays only (the solid-colour ground).
    pub matte: bool,
}

/// A material.
#[derive(Clone, Debug, PartialEq)]
pub enum Material {
    /// Opaque.
    Opaque(Opaque),
    /// Metal.
    Metal(Metal),
    /// Layered.
    Layered(Layered),
    /// Transparent.
    Transparent(Transparent),
    /// Glazing.
    Glazing(Glazing),
    /// Procedural wood.
    Wood(Box<WoodParams>),
    /// Decal.
    Decal(Decal),
    /// The ground.
    Ground(Box<Ground>),
    /// A checker used for geometry without an appearance.
    Default(V3),
}

/// What a shader sees at a hit.
#[derive(Clone, Debug)]
pub struct ShadingPoint {
    /// Position.
    pub p: V3,
    /// Geometric normal facing the ray's origin.
    pub ng: V3,
    /// Interpolated shading normal facing the ray's origin.
    pub ns: V3,
    /// Whether the ray hit the outside of the surface.
    pub front_facing: bool,
    /// Tangent (world).
    pub tangent: V3,
    /// Bitangent (world).
    pub bitangent: V3,
    /// Texture coordinate sets (0 = `uv`).
    pub uvs: Vec<[f32; 2]>,
    /// The ray direction (unit, towards the surface).
    pub ray_dir: V3,
    /// The ray origin.
    pub ray_origin: V3,
    /// Position in object space (procedural textures).
    pub p_object: V3,
}

impl ShadingPoint {
    fn uv(&self) -> [f32; 2] {
        self.uvs.first().copied().unwrap_or([0.0, 0.0])
    }

    /// The tangent basis around the shading normal (`calcTangentBasis`).
    #[must_use]
    pub fn basis(&self) -> [V3; 3] {
        let n = self.ns;
        let t = (self.tangent - n * self.tangent.dot(n)).normalize();
        let t = if t.length() < 0.5 {
            super::bsdf::Frame::from_normal(n).t
        } else {
            t
        };
        [t, n.cross(t).normalize(), n]
    }
}

/// `anisoRotateFrame`.
fn aniso_rotate(basis: &mut [V3; 3], rotation: f32) {
    if rotation != 0.0 {
        let (s, c) = rotation.sin_cos();
        let x = basis[0] * c + basis[1] * s;
        let y = basis[0] * -s + basis[1] * c;
        basis[0] = x;
        basis[1] = y;
    }
}

/// `adjustBumpedNormal`: pushes a bumped normal so it does not face away from the viewer.
#[must_use]
pub fn adjust_bumped_normal(ray_inv_dir: V3, ori: V3, bump: V3) -> V3 {
    use std::f32::consts::PI;
    if ori.dot(bump) < PI / 90.0 {
        return bump;
    }
    let cos_theta = ray_inv_dir.dot(ori);
    let cos_alpha = ray_inv_dir.dot(bump);
    if cos_alpha >= cos_theta {
        return bump;
    }
    let alpha = cos_alpha.clamp(-1.0, 1.0).acos();
    let theta = cos_theta.clamp(-1.0, 1.0).acos();
    let alpha2 = (cos_theta * (alpha - theta) + theta).clamp(0.0, 1.553_343);
    let (x, y) = if alpha.abs() < 0.08 {
        (cos_theta, 1.0 - cos_theta)
    } else {
        let x = alpha2.sin() / alpha.sin();
        (x, alpha2.cos() - x * cos_alpha)
    };
    (bump * x + ray_inv_dir * y).normalize()
}

/// `normalMapPerturb`: the bumped normal; updates the basis.
fn normal_map_perturb(sp: &ShadingPoint, basis: &mut [V3; 3], nm: &NormalMap, adjust: bool) -> V3 {
    let uv = nm.map.map_uv(sp.uv());
    let inv_dir = -sp.ray_dir;
    let handedness = if basis[1].dot(sp.bitangent) > 0.0 {
        1.0
    } else {
        -1.0
    };
    let t = nm.map.texture.lookup(uv);
    let mut bump = if nm.is_gradient {
        V3::new(
            -nm.gradient_factors[0] * t[0],
            -nm.gradient_factors[1] * t[1],
            1.0,
        )
    } else {
        let b = V3::new(2.0 * t[0] - 1.0, 2.0 * t[1] - 1.0, 2.0 * t[2] - 1.0);
        V3::new(b.x * nm.scale, b.y * nm.scale, b.z)
    };
    bump.y *= handedness;
    let original = basis[2];
    basis[2] = (basis[0] * bump.x + basis[1] * bump.y + basis[2] * bump.z).normalize();
    if adjust {
        basis[2] = adjust_bumped_normal(inv_dir, original, basis[2]);
    }
    if basis[2].dot(inv_dir) < 0.0 {
        if adjust {
            let perp = inv_dir.cross(basis[2]).normalize();
            let perp = inv_dir.cross(perp).normalize();
            basis[2] = (perp + inv_dir * 0.01).normalize();
        } else {
            basis[2] = original;
            return basis[2];
        }
    }
    basis[0] = (basis[0] - basis[2] * basis[0].dot(basis[2])).normalize();
    basis[1] = basis[2].cross(basis[0]).normalize();
    basis[2]
}

/// Schlick with a scalar reflectance seen along `ray_dir` (`fresnelSchlick`).
fn fresnel_schlick(f0: f32, n: V3, ray_dir: V3) -> f32 {
    let m = (1.0 - (-ray_dir).dot(n)).powi(5);
    f0 * (1.0 - m) + m
}

/// The shared front half of the surface shaders: the normal, the basis and the anisotropy.
struct Prepared {
    normal: V3,
    basis: [V3; 3],
    anisotropy: f32,
}

fn prepare(sp: &ShadingPoint, s: &Surface) -> Prepared {
    let uv = sp.uv();
    let anisotropy = s.anisotropy.at(uv);
    let mut basis = sp.basis();
    let normal = match &s.normal_map {
        Some(nm) => normal_map_perturb(sp, &mut basis, nm, s.bump_adjust),
        None => sp.ns,
    };
    Prepared {
        normal,
        basis,
        anisotropy,
    }
}

/// The specular lobe shared by the opaque, metal and layered shaders.
#[allow(clippy::too_many_arguments)]
fn specular_lobe(
    albedo: V3,
    normal: V3,
    basis: &mut [V3; 3],
    f0: V3,
    roughness: f32,
    anisotropy: f32,
    rotation: &Scalar,
    uv: [f32; 2],
    ndf: Ndf,
    bottom_f0: Option<V3>,
) -> Bsdf {
    let mf = if anisotropy == 0.0 {
        Microfacet::isotropic(normal, user_roughness_to_lobe(roughness), ndf)
    } else {
        let rv = (1.0 - anisotropy).clamp(0.001, 1.0) * roughness;
        let rot = rotation.at(uv);
        if rot > 0.0 {
            aniso_rotate(basis, rot);
        }
        Microfacet::anisotropic(
            normal,
            basis[0],
            user_roughness_to_lobe(roughness),
            user_roughness_to_lobe(rv),
            ndf,
        )
    };
    Bsdf::single(albedo, Closure::MicrofacetReflection { mf, f0, bottom_f0 })
}

/// Linear RGB of a cut-out test: whether the point is culled.
fn cut(cutout: Option<&MapSlot>, uv: [f32; 2], xi: f32) -> bool {
    cutout.is_some_and(|m| m.raw(uv)[0] < xi)
}

/// What a material gives at a shading point.
#[derive(Clone, Debug, Default)]
pub struct Shaded {
    /// The BSDF.
    pub bsdf: Bsdf,
    /// Emitted radiance.
    pub emission: V3,
    /// The medium inside the body, entered on transmission.
    pub medium: Option<Medium>,
}

impl Material {
    /// Whether the point is culled (`cull()`); `xi` is the shader's `sample1()`.
    #[must_use]
    pub fn cull(&self, sp: &ShadingPoint, xi: f32) -> bool {
        let uv = sp.uv();
        match self {
            Self::Opaque(m) => cut(m.surface.cutout.as_ref(), uv, xi),
            Self::Metal(m) => cut(m.surface.cutout.as_ref(), uv, xi),
            Self::Layered(m) => cut(m.surface.cutout.as_ref(), uv, xi),
            Self::Wood(m) => cut(m.surface.cutout.as_ref(), uv, xi),
            Self::Transparent(_) | Self::Default(_) => false,
            Self::Glazing(m) => {
                (m.backface_culling && !sp.front_facing) || cut(m.surface.cutout.as_ref(), uv, xi)
            }
            Self::Decal(d) => {
                let uv = sp.uvs.get(d.uv_channel).copied().unwrap_or(uv);
                match &d.albedo_map {
                    None => true,
                    Some((tex, _)) => {
                        if uv == [0.0, 0.0]
                            || !(0.0..=1.0).contains(&uv[0])
                            || !(0.0..=1.0).contains(&uv[1])
                        {
                            return true;
                        }
                        let a = tex.lookup(uv)[3];
                        d.opacity.clamp(0.0, 1.0) * a < xi
                    }
                }
            }
            Self::Ground(g) => {
                let dist = (sp.p - g.center).length();
                let bound = if g.fade {
                    g.fade_scales[2]
                } else {
                    g.fade_scales[1]
                };
                (g.cull_backface && !sp.front_facing) || dist > bound * g.radius
            }
        }
    }

    /// The BSDF, emission and medium at a point (`scattering()`, `emission()`, `medium()`).
    #[must_use]
    pub fn shade(&self, sp: &ShadingPoint, sample_env: &dyn Fn(V3) -> V3) -> Shaded {
        match self {
            Self::Opaque(m) => opaque(m, sp),
            Self::Metal(m) => metal(m, sp),
            Self::Layered(m) => layered(m, sp),
            Self::Transparent(m) => transparent(m, sp),
            Self::Glazing(m) => glazing(m, sp),
            Self::Wood(m) => super::wood::shade(m, sp),
            Self::Decal(d) => decal(d, sp),
            Self::Ground(g) => ground(g, sp, sample_env),
            Self::Default(c) => {
                let p = sp.p;
                let index = p.x.floor() + p.y.floor() + p.z.floor();
                let color = if index.rem_euclid(2.0) == 0.0 {
                    *c
                } else {
                    V3::ZERO
                };
                Shaded {
                    bsdf: Bsdf::single(
                        color,
                        Closure::Lambert {
                            n: sp.ns,
                            two_sided: true,
                        },
                    ),
                    ..Shaded::default()
                }
            }
        }
    }

    /// Whether this is a matte object (the solid-colour ground): the camera sees it as the
    /// background colour, darkened where the model shadows it.
    #[must_use]
    pub fn is_matte(&self) -> bool {
        matches!(self, Self::Ground(g) if g.matte)
    }

    /// Whether the material may let light straight through (shadow rays test it).
    #[must_use]
    pub fn transparent_hint(&self) -> bool {
        matches!(self, Self::Glazing(_) | Self::Decal(_))
    }
}

fn opaque(m: &Opaque, sp: &ShadingPoint) -> Shaded {
    let uv = sp.uv();
    let s = &m.surface;
    let Prepared {
        normal,
        mut basis,
        anisotropy,
    } = prepare(sp, s);
    let roughness = s.roughness.at(uv);
    let surface_albedo = s.albedo.at(uv);
    let f0 = m.f0.at(uv);
    let mut mfp = V3::ZERO;
    let mut translucency = m.translucency.is_some();
    if let Some((scale, modifier)) = &m.translucency {
        mfp = match &modifier.map {
            Some(map) => (map.rgb(uv) * *scale).map(|v| v.clamp(0.0, 1.0)),
            None => modifier.value * *scale,
        };
        if mfp.x < 1.0e-7 && mfp.y < 1.0e-7 && mfp.z < 1.0e-7 {
            translucency = false;
        }
    }
    let albedo = match &m.albedo.map {
        Some(map) => map.rgb(uv).map(|v| v.clamp(0.0, 1.0)),
        None => m.albedo.value,
    };
    let mut medium = None;
    let bsdf = if roughness < PERFECT_SPECULAR_ROUGHNESS && !translucency {
        let specular = Bsdf::single(surface_albedo, Closure::Mirror { n: normal });
        let diffuse = Bsdf::single(
            albedo,
            Closure::Lambert {
                n: normal,
                two_sided: true,
            },
        );
        Bsdf::mix(fresnel_schlick(f0, normal, sp.ray_dir), diffuse, specular)
    } else {
        let lobe = user_roughness_to_lobe(roughness);
        let specular = specular_lobe(
            surface_albedo,
            normal,
            &mut basis,
            V3::splat(f0),
            roughness,
            anisotropy,
            &s.rotation,
            uv,
            s.ndf,
            None,
        );
        let diffuse = if translucency {
            let (b, m) = super::subsurface::translucent(
                albedo,
                outward(sp, normal),
                V3::splat(f0),
                lobe,
                s.ndf,
                mfp,
            );
            medium = Some(m);
            b
        } else {
            Bsdf::single(
                albedo,
                Closure::DiffuseFresnel {
                    n: normal,
                    f0: V3::splat(f0),
                    alpha: lobe,
                    ndf: s.ndf,
                },
            )
        };
        diffuse.merged(specular)
    };
    let emission = m
        .emission
        .as_ref()
        .map_or(V3::ZERO, |(luminance, modifier)| {
            modifier.at(uv) * *luminance
        });
    Shaded {
        bsdf,
        emission,
        medium,
    }
}

fn metal(m: &Metal, sp: &ShadingPoint) -> Shaded {
    let uv = sp.uv();
    let s = &m.surface;
    let Prepared {
        normal,
        mut basis,
        anisotropy,
    } = prepare(sp, s);
    let f0 = m.f0.at(uv);
    let roughness = s.roughness.at(uv);
    let albedo = s.albedo.at(uv);
    let bsdf = specular_lobe(
        albedo,
        normal,
        &mut basis,
        f0,
        roughness,
        anisotropy,
        &s.rotation,
        uv,
        s.ndf,
        None,
    );
    Shaded {
        bsdf,
        ..Shaded::default()
    }
}

fn layered(m: &Layered, sp: &ShadingPoint) -> Shaded {
    let uv = sp.uv();
    let s = &m.surface;
    let surface_anisotropy = s.anisotropy.at(uv);
    let layered_anisotropy = m.anisotropy.at(uv);
    let mut surface_basis = sp.basis();
    let mut layered_basis = surface_basis;
    let surface_normal = match &s.normal_map {
        Some(nm) => normal_map_perturb(sp, &mut surface_basis, nm, s.bump_adjust),
        None => sp.ns,
    };
    let layered_normal = match &m.normal_map {
        Some(nm) => normal_map_perturb(sp, &mut layered_basis, nm, s.bump_adjust),
        None => sp.ns,
    };
    let f0 = m.f0.at(uv);
    let surface_roughness = s.roughness.at(uv);
    let layered_roughness = m.roughness.at(uv);
    let bottom_f0 = m.bottom_f0.at(uv);
    let diffuse = m.diffuse.at(uv);
    let surface_albedo = s.albedo.at(uv);
    let surface = specular_lobe(
        surface_albedo,
        surface_normal,
        &mut surface_basis,
        V3::splat(f0),
        surface_roughness,
        surface_anisotropy,
        &s.rotation,
        uv,
        s.ndf,
        None,
    );
    let bottom = specular_lobe(
        V3::ONE,
        layered_normal,
        &mut layered_basis,
        V3::splat(f0),
        layered_roughness,
        layered_anisotropy,
        &m.rotation,
        uv,
        m.ndf,
        Some(bottom_f0),
    );
    let diffuse = Bsdf::single(
        diffuse,
        Closure::DiffuseFresnel {
            n: sp.ns,
            f0: V3::splat(f0),
            alpha: 0.0,
            ndf: m.ndf,
        },
    );
    let base = Bsdf::mix(m.fraction, diffuse, bottom);
    Shaded {
        bsdf: base.merged(surface),
        ..Shaded::default()
    }
}

/// The outward normal of a refracting surface (the shading normal faces the ray).
fn outward(sp: &ShadingPoint, n: V3) -> V3 {
    if sp.front_facing { n } else { -n }
}

fn transparent(m: &Transparent, sp: &ShadingPoint) -> Shaded {
    let uv = sp.uv();
    let s = &m.surface;
    let Prepared {
        normal,
        mut basis,
        anisotropy,
    } = prepare(sp, s);
    let roughness = s.roughness.at(uv);
    let albedo = s.albedo.at(uv);
    let n = outward(sp, normal);
    let bsdf = if roughness < PERFECT_SPECULAR_ROUGHNESS {
        Bsdf::single(albedo, Closure::Dielectric { n, ior: m.ior })
    } else if anisotropy == 0.0 {
        Bsdf::single(
            albedo,
            Closure::RoughDielectric {
                mf: Microfacet::isotropic(n, user_roughness_to_lobe(roughness), s.ndf),
                ior: m.ior,
            },
        )
    } else {
        let rv = (1.0 - anisotropy).clamp(0.001, 1.0) * roughness;
        let rot = s.rotation.at(uv);
        if rot > 0.0 {
            aniso_rotate(&mut basis, rot);
        }
        Bsdf::single(
            albedo,
            Closure::RoughDielectric {
                mf: Microfacet::anisotropic(
                    n,
                    basis[0],
                    user_roughness_to_lobe(roughness),
                    user_roughness_to_lobe(rv),
                    s.ndf,
                ),
                ior: m.ior,
            },
        )
    };
    Shaded {
        bsdf,
        emission: V3::ZERO,
        medium: Some(Medium::Absorbing {
            sigma_a: m.absorption,
            ior: m.ior,
        }),
    }
}

fn glazing(m: &Glazing, sp: &ShadingPoint) -> Shaded {
    let uv = sp.uv();
    let s = &m.surface;
    let Prepared {
        normal,
        mut basis,
        anisotropy,
    } = prepare(sp, s);
    let f0 = m.f0.at(uv);
    let surface_roughness = s.roughness.at(uv);
    let mut surface_albedo = s.albedo.at(uv);
    let transmission_color = m.transmission_color.value;
    if let Some(map) = &m.transmission_color.map {
        // The transmission colour map feeds the surface albedo.
        surface_albedo = map.rgb(uv);
    }
    let roughness = m.transmission_roughness.at(uv);
    let mut transmission = V3::new(
        transmission_color.x.clamp(0.0, 1.0 - f0.x),
        transmission_color.y.clamp(0.0, 1.0 - f0.y),
        transmission_color.z.clamp(0.0, 1.0 - f0.z),
    );
    if surface_roughness < PERFECT_SPECULAR_ROUGHNESS && roughness < PERFECT_SPECULAR_ROUGHNESS {
        let w = (1.0 - normal.dot(-sp.ray_dir)).powi(5);
        let reflective = surface_albedo * f0.lerp(V3::ONE, w);
        let reflection = Bsdf::single(reflective, Closure::Mirror { n: normal });
        transmission = transmission * (1.0 - w);
        let through = Bsdf::single(transmission, Closure::Transparent);
        return Shaded {
            bsdf: reflection.merged(through),
            ..Shaded::default()
        };
    }
    transmission = V3::new(
        (transmission.x / (1.0 - f0.x + 0.0001)).clamp(0.0, 1.0),
        (transmission.y / (1.0 - f0.y + 0.0001)).clamp(0.0, 1.0),
        (transmission.z / (1.0 - f0.z + 0.0001)).clamp(0.0, 1.0),
    );
    let (refl_mf, trans_mf, alpha_r) = if anisotropy == 0.0 {
        let ar = user_roughness_to_lobe(surface_roughness);
        (
            Microfacet::isotropic(normal, ar, s.ndf),
            Microfacet::isotropic(normal, user_roughness_to_lobe(roughness), s.ndf),
            ar,
        )
    } else {
        let k = (1.0 - anisotropy).clamp(0.001, 1.0);
        let rot = s.rotation.at(uv);
        if rot > 0.0 {
            aniso_rotate(&mut basis, rot);
        }
        let (ru, rv) = (
            user_roughness_to_lobe(surface_roughness),
            user_roughness_to_lobe(k * surface_roughness),
        );
        let (tu, tv) = (
            user_roughness_to_lobe(roughness),
            user_roughness_to_lobe(k * roughness),
        );
        (
            Microfacet::anisotropic(normal, basis[0], ru, rv, s.ndf),
            Microfacet::anisotropic(normal, basis[0], tu, tv, s.ndf),
            (ru * rv).sqrt(),
        )
    };
    let reflection = Bsdf::single(
        surface_albedo,
        Closure::MicrofacetReflection {
            mf: refl_mf,
            f0,
            bottom_f0: None,
        },
    );
    let through = Bsdf::single(
        transmission,
        Closure::ThinTransmission {
            mf: trans_mf,
            f0,
            alpha_r,
            ndf_r: s.ndf,
        },
    );
    Shaded {
        bsdf: reflection.merged(through),
        ..Shaded::default()
    }
}

fn decal(d: &Decal, sp: &ShadingPoint) -> Shaded {
    let normal = sp.ns;
    let uv = sp.uvs.get(d.uv_channel).copied().unwrap_or_else(|| sp.uv());
    let albedo = d.albedo_map.as_ref().map_or(V3::ZERO, |(tex, amount)| {
        let t = tex.lookup(uv);
        (V3::new(t[0], t[1], t[2]) * *amount).map(|v| v.clamp(0.0, 1.0))
    });
    let bsdf = if d.roughness < PERFECT_SPECULAR_ROUGHNESS {
        let specular = Bsdf::single(d.surface_albedo, Closure::Mirror { n: normal });
        let diffuse = Bsdf::single(
            albedo,
            Closure::Lambert {
                n: normal,
                two_sided: true,
            },
        );
        Bsdf::mix(fresnel_schlick(d.f0, normal, sp.ray_dir), diffuse, specular)
    } else {
        let lobe = user_roughness_to_lobe(d.roughness);
        let specular = Bsdf::single(
            d.surface_albedo,
            Closure::MicrofacetReflection {
                mf: Microfacet::isotropic(normal, lobe, d.ndf),
                f0: V3::splat(d.f0),
                bottom_f0: None,
            },
        );
        let diffuse = Bsdf::single(
            albedo,
            Closure::DiffuseFresnel {
                n: normal,
                f0: V3::splat(d.f0),
                alpha: lobe,
                ndf: d.ndf,
            },
        );
        diffuse.merged(specular)
    };
    Shaded {
        bsdf,
        ..Shaded::default()
    }
}

/// The ground's diffuse albedo at a point (`computeDiffuseAlbedo`).
fn ground_albedo(g: &Ground, sp: &ShadingPoint, sample_env: &dyn Fn(V3) -> V3) -> V3 {
    // The environment direction: the ray's own, or from the pivot when projected.
    let dir = match g.pivot {
        Some(pivot) => -(pivot - sp.p).normalize(),
        None => sp.ray_dir,
    };
    let albedo = match g.shading {
        GroundShading::Delighting => {
            let e = sample_env(dir);
            V3::new(
                e.x / g.sky_color.x.max(1.0e-8),
                e.y / g.sky_color.y.max(1.0e-8),
                e.z / g.sky_color.z.max(1.0e-8),
            )
        }
        GroundShading::SolidColorLdr(_) | GroundShading::SolidColorHdr(_) => {
            let backdrop = match g.shading {
                GroundShading::SolidColorLdr(c) => g.tone.reverse(c),
                GroundShading::SolidColorHdr(c) => c,
                GroundShading::Delighting => V3::ZERO,
            };
            if g.env_gain > 0.0 {
                let d = g.sky_color * g.env_gain;
                V3::new(
                    (backdrop.x / d.x).clamp(0.0, 1.0),
                    (backdrop.y / d.y).clamp(0.0, 1.0),
                    (backdrop.z / d.z).clamp(0.0, 1.0),
                )
            } else {
                V3::ONE
            }
        }
    };
    let max = albedo.max_component();
    if max == 0.0 {
        V3::splat(0.01)
    } else {
        albedo.max(V3::splat(0.01 * max))
    }
}

fn ground(g: &Ground, sp: &ShadingPoint, sample_env: &dyn Fn(V3) -> V3) -> Shaded {
    let albedo = ground_albedo(g, sp, sample_env);
    let n = sp.ns;
    let mut bsdf = if g.reflections && g.roughness < PERFECT_SPECULAR_ROUGHNESS {
        let specular = Bsdf::single(V3::ONE, Closure::Mirror { n });
        let diffuse = Bsdf::single(
            albedo,
            Closure::Lambert {
                n,
                two_sided: false,
            },
        );
        Bsdf::mix(fresnel_schlick(g.f0, n, sp.ray_dir), diffuse, specular)
    } else if g.reflections {
        let alpha = g.roughness * g.roughness;
        let specular = Bsdf::single(
            V3::ONE,
            Closure::MicrofacetReflection {
                mf: Microfacet::isotropic(n, alpha, g.ndf),
                f0: V3::splat(g.f0),
                bottom_f0: None,
            },
        );
        let diffuse = Bsdf::single(
            albedo,
            Closure::DiffuseFresnel {
                n,
                f0: V3::splat(g.f0),
                alpha,
                ndf: g.ndf,
            },
        );
        diffuse.merged(specular)
    } else {
        Bsdf::single(
            albedo,
            Closure::Lambert {
                n,
                two_sided: false,
            },
        )
    };
    if g.fade {
        let dist = (sp.p - g.center).length();
        let start = g.fade_scales[0] * g.radius;
        let end = g.fade_scales[1] * g.radius;
        let t = ((dist - start) / (end - start)).clamp(0.0, 1.0);
        let fade = t * t * (3.0 - 2.0 * t);
        bsdf = Bsdf::mix(
            fade,
            bsdf,
            Bsdf::single(V3::ONE, Closure::Refraction { n, ior: 1.0 }),
        );
    }
    Shaded {
        bsdf,
        ..Shaded::default()
    }
}

#[cfg(test)]
mod tests {
    use super::{Texture, srgb_decode};

    /// Uniform colour bitmaps rendered beside solid colours of the same 8-bit value in the
    /// reference's local renderer: the solid boxes (stored colour, 2.2 power) calibrate pixel
    /// against linear value, and each bitmap box read back through that calibration gives the
    /// linear value its bitmap decoded to. Values 40–200, where the calibration is fine enough.
    const MEASURED: [(u8, f64); 6] = [
        (40, 0.02127),
        (64, 0.05181),
        (96, 0.11683),
        (128, 0.21631),
        (160, 0.35196),
        (200, 0.57777),
    ];

    #[test]
    fn colour_bitmaps_decode_with_the_srgb_curve() {
        for (v, linear) in MEASURED {
            let ours = f64::from(srgb_decode(v));
            assert!(
                (ours - linear).abs() < 2e-3,
                "{v}: {ours} vs measured {linear}"
            );
            // The stored-colour power lies further away wherever the two curves differ.
            let power = (f64::from(v) / 255.0).powf(2.2);
            assert!(
                (ours - linear).abs() <= (power - linear).abs() + 1e-3,
                "{v}"
            );
        }
        // The dark end, where the curves differ most: bitmap 12 measured 0.0045 (sRGB 0.0037,
        // power 0.0012).
        assert!((f64::from(srgb_decode(12)) - 0.003_677).abs() < 1e-5);
        assert_eq!(srgb_decode(0), 0.0);
        assert_eq!(srgb_decode(255), 1.0);
    }

    #[test]
    fn bitmaps_become_linear_texels_with_linear_alpha() {
        let t = Texture::from_srgb8(2, 1, &[128, 64, 0, 255, 255, 255, 255, 51]);
        assert_eq!(t.width, 2);
        assert_eq!(t.texels[0], [srgb_decode(128), srgb_decode(64), 0.0, 1.0]);
        assert_eq!(t.texels[1], [1.0, 1.0, 1.0, 0.2]);
    }
}
