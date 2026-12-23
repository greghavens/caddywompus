//! Built-in property tables: the three starter appearances new design appearances are copied
//! from (opaque `Prism-1169`, metallic `Prism-1171`, transparent `Prism-1170`) and the two
//! image-texture templates (`UnifiedBitmap`, `BumpMap`).
//!
//! They are used when the appearance store cannot supply them. Labels default to the
//! property ids; the current language's labels come with the store.

use super::asset::{ApiAsset, ApiProperty, AssetKind, PropKind, PropValue};
use super::starter::SurfaceType;

/// `surface_ndf_type` choices.
pub const NDF_CHOICES: &[(&str, i64)] = &[("surface_ndf_beckmann", 0), ("surface_ndf_ggx", 1)];
/// The `*_colorspace` choices of the starters.
pub const COLORSPACE_CHOICES: &[(&str, i64)] = &[
    ("colorspace_not_specified", 0),
    ("colorspace_sRGB_gamma24", 1),
    ("colorspace_linear", 2),
];
/// `bumpmap_Type` choices.
pub const BUMP_TYPE_CHOICES: &[(&str, i64)] =
    &[("bumpmap_height_map", 0), ("bumpmap_normal_map", 1)];
/// `common_Shared_Asset` choices.
pub const SHARED_CHOICES: &[(&str, i64)] = &[("common_shared", 0), ("common_independent", 1)];
/// `common_Tint_color_colorspace` choices.
pub const TINT_COLORSPACE_CHOICES: &[(&str, i64)] = &[
    ("common_colorspace_not_specified", 0),
    ("common_colorspace_sRGB_gamma24", 1),
    ("common_colorspace_linear", 2),
];

const LINEAR: i64 = 2;
const SRGB: i64 = 1;

fn float(id: &str, v: f64) -> ApiProperty {
    ApiProperty::new(id, PropKind::Float, PropValue::Floats(vec![v]))
}
fn int(id: &str, v: i64) -> ApiProperty {
    ApiProperty::new(id, PropKind::Integer, PropValue::Ints(vec![v]))
}
fn boolean(id: &str, v: bool) -> ApiProperty {
    ApiProperty::new(id, PropKind::Boolean, PropValue::Bool(v))
}
fn string(id: &str) -> ApiProperty {
    ApiProperty::new(id, PropKind::String, PropValue::Str(String::new()))
}
fn color(id: &str, c: [f64; 4]) -> ApiProperty {
    ApiProperty::new(id, PropKind::Color, PropValue::Colors(vec![c]))
}
fn choice(id: &str, list: &[(&str, i64)], v: i64) -> ApiProperty {
    ApiProperty::new(id, PropKind::Choice, PropValue::Choice(v)).with_choices(list)
}
fn slot(id: &str) -> ApiProperty {
    ApiProperty::new(id, PropKind::Texture, PropValue::None).connectable()
}

/// The 14 `surface_*` properties shared by the starters.
fn surface(albedo_colorspace: i64, roughness: f64) -> Vec<ApiProperty> {
    vec![
        color("surface_albedo", [1.0, 1.0, 1.0, 1.0]).connectable(),
        choice(
            "surface_albedo_colorspace",
            COLORSPACE_CHOICES,
            albedo_colorspace,
        ),
        string("surface_albedo_urn"),
        float("surface_anisotropy", 0.0).connectable(),
        string("surface_anisotropy_urn"),
        slot("surface_cutout"),
        string("surface_cutout_urn"),
        choice("surface_ndf_type", NDF_CHOICES, 1),
        slot("surface_normal"),
        string("surface_normal_urn"),
        float("surface_rotation", 0.0).connectable(),
        string("surface_rotation_urn"),
        float("surface_roughness", roughness).connectable(),
        string("surface_roughness_urn"),
    ]
}

/// The starter appearance of a surface type.
#[must_use]
pub fn starter(surface_type: SurfaceType) -> ApiAsset {
    let (id, mut props) = match surface_type {
        SurfaceType::Opaque => (
            "Prism-1169",
            vec![
                int("interior_model", 0),
                color("opaque_albedo", [0.2176, 0.2176, 0.2176, 1.0]).connectable(),
                choice("opaque_albedo_colorspace", COLORSPACE_CHOICES, LINEAR),
                string("opaque_albedo_urn"),
                boolean("opaque_emission", false),
                float("opaque_f0", 0.05).connectable(),
                string("opaque_f0_urn"),
                float("opaque_luminance", 0.0).with_unit("CandelasPerSquareMeter"),
                color("opaque_luminance_modifier", [1.0, 1.0, 1.0, 1.0]).connectable(),
                choice(
                    "opaque_luminance_modifier_colorspace",
                    COLORSPACE_CHOICES,
                    LINEAR,
                ),
                string("opaque_luminance_modifier_urn"),
                float("opaque_mfp", 0.5).with_unit("MilliMeter"),
                color("opaque_mfp_modifier", [1.0, 1.0, 1.0, 1.0]).connectable(),
                choice("opaque_mfp_modifier_colorspace", COLORSPACE_CHOICES, LINEAR),
                string("opaque_mfp_modifier_urn"),
                boolean("opaque_translucency", false),
            ],
        ),
        SurfaceType::Metallic => (
            "Prism-1171",
            vec![
                int("interior_model", 1),
                color("metal_f0", [0.911, 0.9163, 0.9223, 1.0]).connectable(),
                choice("metal_f0_colorspace", COLORSPACE_CHOICES, SRGB),
                string("metal_f0_urn"),
            ],
        ),
        SurfaceType::Transparent => ("Prism-1170", vec![int("interior_model", 3)]),
    };
    let (albedo_cs, roughness) = match surface_type {
        SurfaceType::Opaque => (LINEAR, 0.1225),
        SurfaceType::Metallic => (SRGB, 0.0775),
        SurfaceType::Transparent => (SRGB, 0.0),
    };
    props.extend(surface(albedo_cs, roughness));
    if surface_type == SurfaceType::Transparent {
        props.push(color("transparent_color", [0.45, 0.45, 0.45, 1.0]));
        props.push(choice(
            "transparent_color_colorspace",
            COLORSPACE_CHOICES,
            SRGB,
        ));
        props.push(float("transparent_distance", 1000.0).with_unit("MilliMeter"));
        props.push(float("transparent_ior", 1.5));
    }
    let mut a = ApiAsset::new(AssetKind::Appearance, surface_type.schema(), id, id);
    a.properties = props;
    a
}

/// The `common_*` and `texture_*` properties shared by both templates.
fn texture_common(scale: f64) -> Vec<ApiProperty> {
    let distance = |id: &str, v: f64| float(id, v).with_unit("Inch");
    vec![
        choice("common_Shared_Asset", SHARED_CHOICES, 0),
        color("common_Tint_color", [0.315, 0.315, 0.315, 1.0]),
        choice("common_Tint_color_colorspace", TINT_COLORSPACE_CHOICES, 2),
        boolean("common_Tint_toggle", false),
        boolean("texture_LinkTextureTransforms", false),
        int("texture_MapChannel", 1),
        int("texture_MapChannel_ID_Advanced", 1),
        int("texture_MapChannel_UVWSource_Advanced", 0),
        boolean("texture_OffsetLock", false),
        distance("texture_RealWorldOffsetX", 0.0),
        distance("texture_RealWorldOffsetY", 0.0),
        distance("texture_RealWorldScaleX", scale).with_limits(0.01, f64::INFINITY),
        distance("texture_RealWorldScaleY", scale).with_limits(0.01, f64::INFINITY),
        boolean("texture_ScaleLock", true),
        float("texture_UOffset", 0.0),
        boolean("texture_URepeat", true),
        float("texture_UScale", 1.0),
        float("texture_UVScale", 1.0),
        float("texture_VOffset", 0.0),
        boolean("texture_VRepeat", true),
        float("texture_VScale", 1.0),
        float("texture_WAngle", 0.0).with_limits(0.0, 360.0),
    ]
}

fn bitmap_path(id: &str) -> ApiProperty {
    ApiProperty::new(id, PropKind::Filename, PropValue::Str(String::new()))
}

/// The `UnifiedBitmap` template (colour and roughness textures).
#[must_use]
pub fn bitmap_template() -> ApiAsset {
    let mut t = ApiAsset::new(
        AssetKind::Texture,
        "UnifiedBitmap",
        "UnifiedBitmap",
        "UnifiedBitmap",
    );
    t.properties = texture_common(12.0);
    t.properties.push(bitmap_path("unifiedbitmap_Bitmap"));
    t.properties.push(string("unifiedbitmap_Bitmap_urn"));
    t.properties
        .push(float("unifiedbitmap_Blur", 0.01).with_limits(0.01, 100.0));
    t.properties
        .push(float("unifiedbitmap_Blur_Offset", 0.0).with_limits(0.0, 1.0));
    t.properties.push(int("unifiedbitmap_Filtering", 0));
    t.properties.push(boolean("unifiedbitmap_Invert", false));
    let mut amount = float("unifiedbitmap_RGBAmount", 1.0).with_limits(0.0, 1.0);
    amount.percentage = true;
    t.properties.push(amount);
    t
}

/// The `BumpMap` template (normal textures).
#[must_use]
pub fn bump_template() -> ApiAsset {
    let mut t = ApiAsset::new(AssetKind::Texture, "BumpMap", "BumpMap", "BumpMap");
    t.properties = vec![
        bitmap_path("bumpmap_Bitmap"),
        string("bumpmap_Bitmap_urn"),
        float("bumpmap_Depth", 1.0).with_unit("Inch"),
        float("bumpmap_NormalScale", 1.0),
        choice("bumpmap_Type", BUMP_TYPE_CHOICES, 0),
    ];
    t.properties.extend(texture_common(1.0));
    t
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::api::appearance;
    use crate::api::properties;

    #[test]
    fn starter_counts_and_values() {
        let o = starter(SurfaceType::Opaque);
        assert_eq!(properties::count(&o), 30);
        assert_eq!(appearance::color(&o), [55, 55, 55, 255]);
        assert_eq!(appearance::roughness(&o), 0.1225);
        let mfp = o.property("opaque_mfp").unwrap();
        assert_eq!(
            (mfp.float(), properties::units(mfp)),
            (Some(0.5), Ok("MilliMeter"))
        );
        assert_eq!(
            properties::units(o.property("surface_roughness").unwrap()),
            Err(crate::api::error::ApiError::Internal)
        );
        let m = starter(SurfaceType::Metallic);
        assert_eq!(properties::count(&m), 18);
        assert_eq!(appearance::color(&m), [232, 233, 235, 255]);
        assert_eq!(appearance::roughness(&m), 0.0775);
        let t = starter(SurfaceType::Transparent);
        assert_eq!(properties::count(&t), 19);
        assert_eq!(appearance::color(&t), [114, 114, 114, 255]);
        assert_eq!(appearance::roughness(&t), 0.0);
        assert!(
            t.property("transparent_color")
                .unwrap()
                .connection
                .is_none()
        );
        let ndf = o.property("surface_ndf_type").unwrap();
        assert_eq!(properties::choice_value(ndf), Ok("surface_ndf_ggx"));
    }

    #[test]
    fn templates() {
        let b = bitmap_template();
        assert_eq!(properties::count(&b), 29);
        let tint = b.property("common_Tint_color").unwrap();
        assert_eq!(
            appearance::color(&ApiAsset::new(AssetKind::Appearance, "X", "X", "X")),
            [0, 0, 0, 255]
        );
        assert_eq!(properties::color_value(tint), Ok(Some([80, 80, 80, 255])));
        let n = bump_template();
        assert_eq!(properties::count(&n), 27);
        assert_eq!(
            n.property("texture_RealWorldScaleX").unwrap().float(),
            Some(1.0)
        );
    }
}
