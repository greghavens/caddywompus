//! A stored appearance read as the tracer's material.
//!
//! [`StoredAppearance`] answers the material converter's property reads
//! ([`super::trace::prism::Properties`]) from an appearance asset of a content store and
//! the texture assets its properties connect to, the way the renderer's shader interface
//! reads them:
//!
//! - a stored length is given in millimetres, the unit the converter takes;
//! - a property connected to a bitmap texture (`UnifiedBitmapSchema`) samples the
//!   texture's image through the texture's placement ([`bitmap_transform`]), scaled by its
//!   `unifiedbitmap_RGBAmount` and by the slot's own factor ([`slot_factor`]); the image
//!   of a colour slot is decoded with the sRGB curve, any other slot's is taken as stored
//!   ([`is_color_slot`]); `unifiedbitmap_Invert` inverts the stored bytes, and
//!   `texture_URepeat` / `texture_VRepeat` choose between repeating and holding the edge;
//! - a normal slot (`surface_normal`, `layered_normal`) connected to a bump texture
//!   (`BumpMapSchema`) samples its image through the bump placement ([`bump_transform`])
//!   and answers `<slot>_type` (`bumpmap_Type`), `<slot>_depth` (`bumpmap_Depth`, in
//!   centimetres) and `<slot>_scale` (`bumpmap_NormalScale`).
//!
//! Texture placements work in centimetres, the unit of the render mesh's texture
//! coordinates (a face's own surface parameters).

use std::sync::Arc;

use cw_materials::store::{StoreAsset, StoreValue};
use cw_units::material::UnitsConverter;

use super::trace::material::{MapSlot, Texture};
use super::trace::prism::{Properties, Value};

/// The unit code of the centimetre.
pub const CENTIMETRE: u32 = 0x200d;
/// The unit code of the millimetre.
pub const MILLIMETRE: u32 = 0x200e;

/// Finds a texture image: its stored path, whether it is decoded with the sRGB curve and
/// whether its colour bytes are inverted.
pub type ImageSource<'a> = dyn Fn(&str, bool, bool) -> Option<Arc<Texture>> + 'a;

/// Finds a connected asset by its stored name.
pub type AssetSource<'a> = dyn Fn(&str) -> Option<&'a StoreAsset> + 'a;

/// An appearance asset with the means to follow its connections.
pub struct StoredAppearance<'a> {
    asset: &'a StoreAsset,
    assets: &'a AssetSource<'a>,
    images: &'a ImageSource<'a>,
}

impl std::fmt::Debug for StoredAppearance<'_> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("StoredAppearance")
            .field("asset", &self.asset.id)
            .finish_non_exhaustive()
    }
}

impl<'a> StoredAppearance<'a> {
    /// The appearance `asset`, its connected assets found through `assets` and their
    /// images through `images`.
    #[must_use]
    pub fn new(
        asset: &'a StoreAsset,
        assets: &'a AssetSource<'a>,
        images: &'a ImageSource<'a>,
    ) -> Self {
        Self {
            asset,
            assets,
            images,
        }
    }

    /// The texture connected to property `id`, if its connection is enabled.
    fn connected(&self, id: &str) -> Option<&'a StoreAsset> {
        let c = self.asset.property(id)?.connection.as_ref()?;
        if c.enabled == 0 {
            return None;
        }
        (self.assets)(c.assets.first()?)
    }
}

/// The slots whose bitmaps the renderer decodes with the sRGB curve.
const COLOR_SLOTS: [&str; 8] = [
    "surface_albedo",
    "opaque_albedo",
    "opaque_luminance_modifier",
    "metal_f0",
    "layered_diffuse",
    "layered_bottom_f0",
    "glazing_f0",
    "glazing_transmission_color",
];

/// Whether the renderer decodes the bitmap of slot `id` with the sRGB curve; the other
/// slots (scalars, `opaque_mfp_modifier`, normal maps) take the stored values.
#[must_use]
pub fn is_color_slot(id: &str) -> bool {
    COLOR_SLOTS.contains(&id)
}

/// The factor the renderer scales slot `id`'s bitmap by, on top of the bitmap's own
/// amount: 0.08 for the f0 scalars, π for the rotations (a bitmap value of 1 is half a
/// turn), 1 otherwise.
#[must_use]
pub fn slot_factor(id: &str) -> f32 {
    match id {
        "opaque_f0" | "layered_f0" => 0.08,
        "surface_rotation" | "layered_rotation" => std::f32::consts::PI,
        _ => 1.0,
    }
}

/// A stored number with its unit code (0 when it has none).
fn number(asset: &StoreAsset, id: &str) -> Option<(f64, u32)> {
    match asset.property(id)?.value.as_ref()? {
        StoreValue::Number(v) => Some((*v, 0)),
        StoreValue::Measured { unit, value } => Some((*value, *unit)),
        StoreValue::Int(v) => Some((f64::from(*v), 0)),
        _ => None,
    }
}

/// A stored number in centimetres, single precision: a value with a unit is converted
/// (and kept as stored when the conversion fails), one without is taken as it is.
#[allow(clippy::cast_possible_truncation)]
fn centimetres(asset: &StoreAsset, id: &str) -> Option<f32> {
    let (v, unit) = number(asset, id)?;
    if unit == 0 || unit == CENTIMETRE {
        return Some(v as f32);
    }
    Some(
        UnitsConverter::convert(f64::from(v as f32), unit, CENTIMETRE, false)
            .map_or(v as f32, |c| c as f32),
    )
}

fn flag(asset: &StoreAsset, id: &str) -> Option<bool> {
    match asset.property(id)?.value.as_ref()? {
        StoreValue::Bool(b) => Some(*b != 0),
        StoreValue::Int(v) => Some(*v != 0),
        _ => None,
    }
}

fn text_path(asset: &StoreAsset, id: &str) -> Option<String> {
    match asset.property(id)?.value.as_ref()? {
        StoreValue::TextList(v) | StoreValue::PackageTexture(v) => v.first().cloned(),
        StoreValue::Text(t) => Some(t.clone()),
        _ => None,
    }
}

/// The rotation the renderer builds from three angles in radians, row-major: the matrix
/// applied to the texture offset.
fn offset_rotation(a: [f32; 3]) -> [f32; 9] {
    let (cu, cv, cw) = (a[0].cos(), a[1].cos(), a[2].cos());
    let (su, sv, sw) = (a[0].sin(), a[1].sin(), a[2].sin());
    [
        cw * cv,
        sv * su * cw - sw * cu,
        sw * su + sv * cu * cw,
        sw * cv,
        sv * su * sw + cw * cu,
        sv * cu * sw - su * cw,
        -sv,
        su * cv,
        cv * cu,
    ]
}

/// The texture-coordinate transform of a placement: u' = s_u (r00 u + r01 v) + t_u and
/// v' = s_v (r10 u + r11 v) + t_v with r the rotation by the three angles (degrees),
/// as the renderer composes it (rotation, then scale, then translation).
fn placement(scale: [f32; 2], translation: [f32; 2], angles_deg: [f32; 3]) -> [f32; 9] {
    let a = angles_deg.map(|d| d * 0.017_453_292);
    let r = offset_rotation(a);
    // The renderer's 4 × 4 rotation is the transpose of the offset rotation, and its
    // texture rows are the first two columns of that.
    [
        r[0] * scale[0],
        r[1] * scale[0],
        translation[0],
        r[3] * scale[1],
        r[4] * scale[1],
        translation[1],
        0.0,
        0.0,
        1.0,
    ]
}

/// The placement of a bitmap texture (`UnifiedBitmapSchema`), from its scale, offset and
/// angles: s = (`texture_UScale` / `texture_RealWorldScaleX`, `texture_VScale` /
/// `texture_RealWorldScaleY`) with a zero real-world size read as 1, offset
/// o = (`texture_RealWorldOffsetX` + `texture_UOffset`, `texture_RealWorldOffsetY` +
/// `texture_VOffset`), lengths in centimetres; then uv' = s ⊙ r (u, v, 0) − s ⊙ r (o, 1),
/// r the rotation by `texture_UAngle`, `texture_VAngle` and `texture_WAngle`.
#[must_use]
pub fn bitmap_transform(t: &StoreAsset) -> [f32; 9] {
    let get = |id: &str, d: f32| centimetres(t, id).unwrap_or(d);
    let angles = [
        get("texture_UAngle", 0.0),
        get("texture_VAngle", 0.0),
        get("texture_WAngle", 0.0),
    ];
    let offset = [
        get("texture_RealWorldOffsetX", 0.0) + get("texture_UOffset", 0.0),
        get("texture_RealWorldOffsetY", 0.0) + get("texture_VOffset", 0.0),
    ];
    let (mut wx, mut wy) = match centimetres(t, "texture_RealWorldScale") {
        Some(s) => (s, s),
        None => (
            get("texture_RealWorldScaleX", 1.0),
            get("texture_RealWorldScaleY", 1.0),
        ),
    };
    if wx == 0.0 {
        wx = 1.0;
    }
    if wy == 0.0 {
        wy = 1.0;
    }
    let scale = [
        get("texture_UScale", 1.0) / wx,
        get("texture_VScale", 1.0) / wy,
    ];
    let r = offset_rotation(angles.map(|d| d * 0.017_453_292));
    let moved = [
        scale[0] * r[0] * offset[0] + scale[0] * r[1] * offset[1] + scale[0] * r[2],
        scale[1] * r[3] * offset[0] + scale[1] * r[4] * offset[1] + scale[1] * r[5],
    ];
    placement(scale, [-moved[0], -moved[1]], angles)
}

/// The placement of a bump texture (`BumpMapSchema`): s = (`UScale` / `RealWorldScaleX`,
/// `VScale` / `RealWorldScaleY`), offset (`RealWorldOffsetX` / `RealWorldScaleX` +
/// `UOffset`, `RealWorldOffsetY` / `RealWorldScaleY` + `VOffset`) taken off after the
/// scale, rotation by `WAngle` only; lengths in centimetres.
#[must_use]
pub fn bump_transform(t: &StoreAsset) -> [f32; 9] {
    let get = |id: &str, d: f32| centimetres(t, id).unwrap_or(d);
    let (wx, wy) = (
        get("texture_RealWorldScaleX", 1.0),
        get("texture_RealWorldScaleY", 1.0),
    );
    let scale = [
        get("texture_UScale", 1.0) / wx,
        get("texture_VScale", 1.0) / wy,
    ];
    let offset = [
        get("texture_RealWorldOffsetX", 0.0) / wx + get("texture_UOffset", 0.0),
        get("texture_RealWorldOffsetY", 0.0) / wy + get("texture_VOffset", 0.0),
    ];
    placement(
        scale,
        [-offset[0], -offset[1]],
        [0.0, 0.0, get("texture_WAngle", 0.0)],
    )
}

fn repeat(t: &StoreAsset) -> [bool; 2] {
    [
        flag(t, "texture_URepeat").unwrap_or(true),
        flag(t, "texture_VRepeat").unwrap_or(true),
    ]
}

impl Properties for StoredAppearance<'_> {
    fn value(&self, id: &str) -> Option<Value> {
        for slot in ["surface_normal", "layered_normal"] {
            if let Some(field) = id.strip_prefix(slot).and_then(|s| s.strip_prefix('_')) {
                let bump = self
                    .connected(slot)
                    .filter(|b| b.base_schema == "BumpMapSchema")?;
                return match field {
                    "type" => number(bump, "bumpmap_Type").map(|(v, _)| {
                        #[allow(clippy::cast_possible_truncation)]
                        Value::Int(v as i64)
                    }),
                    "depth" => centimetres(bump, "bumpmap_Depth").map(|v| Value::Float(v.into())),
                    "scale" => number(bump, "bumpmap_NormalScale").map(|(v, _)| Value::Float(v)),
                    _ => None,
                };
            }
        }
        Some(match self.asset.property(id)?.value.as_ref()? {
            StoreValue::Number(v) => Value::Float(*v),
            StoreValue::Measured { unit, value } => Value::Float(
                UnitsConverter::convert(*value, *unit, MILLIMETRE, false).unwrap_or(*value),
            ),
            StoreValue::Int(v) => Value::Int(i64::from(*v)),
            StoreValue::Bool(b) => Value::Bool(*b != 0),
            StoreValue::Color(c) => Value::Color(*c),
            StoreValue::Vector(v) => Value::Floats(v.to_vec()),
            StoreValue::Multi(items) => Value::Floats(
                items
                    .iter()
                    .filter_map(|i| match i {
                        StoreValue::Number(v) | StoreValue::Measured { value: v, .. } => Some(*v),
                        StoreValue::Int(v) => Some(f64::from(*v)),
                        _ => None,
                    })
                    .collect(),
            ),
            _ => return None,
        })
    }

    fn map(&self, id: &str) -> Option<MapSlot> {
        let t = self.connected(id)?;
        match t.base_schema.as_str() {
            "UnifiedBitmapSchema" => {
                let path = text_path(t, "unifiedbitmap_Bitmap")?;
                let invert = flag(t, "unifiedbitmap_Invert").unwrap_or(false);
                let texture = (self.images)(&path, is_color_slot(id), invert)?;
                #[allow(clippy::cast_possible_truncation)]
                let amount = number(t, "unifiedbitmap_RGBAmount").map_or(1.0, |(v, _)| v as f32);
                Some(MapSlot {
                    texture,
                    transform: bitmap_transform(t),
                    amount: amount * slot_factor(id),
                    repeat: repeat(t),
                })
            }
            "BumpMapSchema" => {
                let path = text_path(t, "bumpmap_Bitmap")?;
                let texture = (self.images)(&path, false, false)?;
                Some(MapSlot {
                    texture,
                    transform: bump_transform(t),
                    amount: 1.0,
                    repeat: repeat(t),
                })
            }
            _ => None,
        }
    }
}

/// A library texture image by stored path, decoded as asked; `None` for a path the
/// library does not hold or an image that does not decode.
#[must_use]
pub fn library_image(path: &str, srgb: bool, invert: bool) -> Option<Arc<Texture>> {
    let k = super::library_textures::IMAGES
        .binary_search_by(|(p, _)| p.cmp(&path))
        .ok()?;
    let img = image::load_from_memory(super::library_textures::IMAGES[k].1).ok()?;
    Some(Arc::new(Texture::decode_bitmap(&img, srgb, invert)))
}

/// The appearance library's store (the advanced appearance store of the native
/// catalogue), read once.
#[must_use]
pub fn library_store() -> Option<&'static cw_materials::store::Store> {
    static STORE: std::sync::OnceLock<Option<cw_materials::store::Store>> =
        std::sync::OnceLock::new();
    STORE
        .get_or_init(|| {
            cw_materials::native::native_catalog()
                .ok()?
                .stores
                .into_iter()
                .find(|s| s.name == "advancedappearance")
                .map(|s| s.store)
        })
        .as_ref()
}

/// The tracer's material of library appearance `id` (for example `Prism-001`), its
/// textures from the library's images; `None` for an id the library does not hold or an
/// appearance the renderer has no shader for.
#[must_use]
pub fn library_material(id: &str) -> Option<super::trace::material::Material> {
    let store = library_store()?;
    let asset = store.asset(id)?;
    let assets = |name: &str| store.asset(name);
    let images = |path: &str, srgb: bool, invert: bool| library_image(path, srgb, invert);
    super::trace::prism::material(&StoredAppearance::new(asset, &assets, &images))
}

#[cfg(test)]
mod tests {
    use super::*;
    use cw_materials::store::StoreProperty;

    fn texture(schema: &str, props: Vec<(&str, StoreValue)>) -> StoreAsset {
        StoreAsset {
            id: "t".into(),
            base_schema: schema.into(),
            ui_name: String::new(),
            keywords: Vec::new(),
            categories: Vec::new(),
            description: String::new(),
            thumbnails: Vec::new(),
            version_guid: String::new(),
            hidden: 0,
            properties: props
                .into_iter()
                .map(|(id, v)| StoreProperty {
                    id: id.into(),
                    value: Some(v),
                    connection: None,
                })
                .collect(),
        }
    }

    const INCH: u32 = 0x2016;

    fn apply(m: &[f32; 9], u: f32, v: f32) -> [f32; 2] {
        [m[0] * u + m[1] * v + m[2], m[3] * u + m[4] * v + m[5]]
    }

    /// A 2 × 1 inch bitmap offset by 1 inch: one repeat per 5.08 cm along u, 2.54 cm
    /// along v, starting 2.54 cm along u.
    #[test]
    fn a_bitmap_repeats_over_its_real_world_size_from_its_offset() {
        let t = texture(
            "UnifiedBitmapSchema",
            vec![
                (
                    "texture_RealWorldScaleX",
                    StoreValue::Measured {
                        unit: INCH,
                        value: 2.0,
                    },
                ),
                (
                    "texture_RealWorldScaleY",
                    StoreValue::Measured {
                        unit: INCH,
                        value: 1.0,
                    },
                ),
                (
                    "texture_RealWorldOffsetX",
                    StoreValue::Measured {
                        unit: INCH,
                        value: 1.0,
                    },
                ),
                ("texture_UScale", StoreValue::Number(1.0)),
                ("texture_VScale", StoreValue::Number(1.0)),
                ("texture_WAngle", StoreValue::Number(0.0)),
            ],
        );
        let m = bitmap_transform(&t);
        let at = |u, v| apply(&m, u, v);
        let p = at(2.54, 0.0);
        assert!(p[0].abs() < 1e-6 && p[1].abs() < 1e-6, "{p:?}");
        let p = at(2.54 + 5.08, 2.54);
        assert!(
            (p[0] - 1.0).abs() < 1e-6 && (p[1] - 1.0).abs() < 1e-6,
            "{p:?}"
        );
    }

    /// A quarter turn: the offset is rotated with the coordinates, so the offset point
    /// still maps to the texture's origin, and moving along u moves along the texture's v.
    #[test]
    fn a_rotated_bitmap_turns_about_its_offset() {
        let t = texture(
            "UnifiedBitmapSchema",
            vec![
                ("texture_RealWorldScaleX", StoreValue::Number(2.0)),
                ("texture_RealWorldScaleY", StoreValue::Number(2.0)),
                ("texture_RealWorldOffsetX", StoreValue::Number(1.0)),
                ("texture_RealWorldOffsetY", StoreValue::Number(0.5)),
                ("texture_WAngle", StoreValue::Number(90.0)),
            ],
        );
        let m = bitmap_transform(&t);
        let p = apply(&m, 1.0, 0.5);
        assert!(p[0].abs() < 1e-6 && p[1].abs() < 1e-6, "{p:?}");
        let p = apply(&m, 3.0, 0.5);
        assert!(p[0].abs() < 1e-6 && (p[1] - 1.0).abs() < 1e-6, "{p:?}");
    }

    /// A bump texture's offset is in repeats after the scale, not turned by the angle.
    #[test]
    fn a_bump_offset_is_taken_off_after_the_scale() {
        let t = texture(
            "BumpMapSchema",
            vec![
                ("texture_RealWorldScaleX", StoreValue::Number(2.0)),
                ("texture_RealWorldScaleY", StoreValue::Number(4.0)),
                ("texture_RealWorldOffsetX", StoreValue::Number(1.0)),
                ("texture_UOffset", StoreValue::Number(0.25)),
                ("texture_WAngle", StoreValue::Number(90.0)),
            ],
        );
        let m = bump_transform(&t);
        // u' = 0.5 (cos 90 u - sin 90 v) - (1 / 2 + 0.25), v' = 0.25 (sin 90 u + cos 90 v).
        let p = apply(&m, 0.0, 2.0);
        assert!((p[0] + 1.75).abs() < 1e-6 && p[1].abs() < 1e-6, "{p:?}");
    }

    #[test]
    fn slots_decode_and_scale_as_the_renderer_does() {
        assert!(is_color_slot("opaque_albedo") && is_color_slot("layered_bottom_f0"));
        assert!(!is_color_slot("opaque_mfp_modifier") && !is_color_slot("surface_roughness"));
        assert_eq!(slot_factor("opaque_f0"), 0.08);
        assert_eq!(slot_factor("layered_rotation"), std::f32::consts::PI);
        assert_eq!(slot_factor("surface_roughness"), 1.0);
    }

    /// A scalar slot's bitmap gives its grey value over 255, as the reference renderer does:
    /// a cast steel plate with a grey roughness bitmap renders like the scalar roughness
    /// v / 255 for every grey tried (40 like 0.151, 128 like 0.501, 200 like 0.788), where
    /// the sRGB curve would give 0.021, 0.216 and 0.578.
    #[test]
    fn a_scalar_bitmap_gives_its_grey_over_255() {
        for v in [12u8, 40, 128, 200, 240] {
            let img = image::DynamicImage::ImageRgb8(image::RgbImage::from_pixel(
                2,
                2,
                image::Rgb([v; 3]),
            ));
            let t = Texture::decode_bitmap(&img, is_color_slot("surface_roughness"), false);
            let got = t.lookup([0.25, 0.25])[0];
            assert!((got - f32::from(v) / 255.0).abs() < 1.0e-6, "{v}: {got}");
        }
    }

    /// A library appearance with a bitmap and a normal map: the layered carbon fibre's
    /// bottom f0 bitmap (0.33 inch repeats) and its normal map are both connected.
    #[test]
    fn a_library_appearance_gets_its_textures() {
        use super::super::trace::material::Material;
        let Some(Material::Layered(l)) = library_material("Prism-001") else {
            panic!("Prism-001 is a layered appearance");
        };
        let f0 = l.bottom_f0.map.expect("bottom f0 bitmap");
        let s = 1.0 / (0.33f32 * 2.54);
        assert!((f0.transform[0] - s).abs() < 1e-4, "{:?}", f0.transform);
        assert!(l.normal_map.is_some());
        assert!(library_image("1/Mats/carbon_fiber_plain_spec.png", false, false).is_some());
        assert!(library_image("1/Mats/no_such.png", false, false).is_none());
    }
}
