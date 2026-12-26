//! Appearance members that work on the asset itself: the main colour, roughness, the three
//! image-texture slots, the texture wrappers and `hasTexture`.
//!
//! The functions here change an asset in memory; the caller checks the read-only rule where
//! the member requires it and commits the change (one design transaction, or an immediate
//! write of the favourites library).

use super::asset::{ApiAsset, ApiProperty, Connection, PropKind, PropValue};
use super::error::{ApiError, ApiResult};

/// The property ids of the slots an image texture can be connected to.
pub mod slots {
    /// Main colour of opaque (and every non-metal, non-transparent) appearance.
    pub const OPAQUE_ALBEDO: &str = "opaque_albedo";
    /// Main colour of a metallic appearance.
    pub const METAL_F0: &str = "metal_f0";
    /// Main colour of a transparent appearance.
    pub const TRANSPARENT_COLOR: &str = "transparent_color";
    /// Normal map slot.
    pub const SURFACE_NORMAL: &str = "surface_normal";
    /// Roughness value and its texture slot.
    pub const SURFACE_ROUGHNESS: &str = "surface_roughness";
}

/// Property ids of the image-texture sub-assets.
pub mod texture_props {
    /// Image path of a colour/roughness texture.
    pub const UNIFIED_BITMAP: &str = "unifiedbitmap_Bitmap";
    /// Image path of a normal/bump texture.
    pub const BUMP_BITMAP: &str = "bumpmap_Bitmap";
    /// Bump map kind.
    pub const BUMP_TYPE: &str = "bumpmap_Type";
    /// Real-world scale, X.
    pub const SCALE_X: &str = "texture_RealWorldScaleX";
    /// Real-world scale, Y.
    pub const SCALE_Y: &str = "texture_RealWorldScaleY";
    /// The three lock/link flags cleared on a new texture.
    pub const LOCKS: [&str; 3] = [
        "texture_LinkTextureTransforms",
        "texture_ScaleLock",
        "texture_OffsetLock",
    ];
}

/// The stored value of `bumpmap_Type` for a normal map.
pub const BUMP_TYPE_NORMAL_MAP: i64 = 1;

/// The order in which the other slots are checked for a texture whose scale a new texture
/// takes over.
pub const SCALE_DONOR_ORDER: [&str; 5] = [
    slots::OPAQUE_ALBEDO,
    slots::METAL_F0,
    slots::TRANSPARENT_COLOR,
    slots::SURFACE_NORMAL,
    slots::SURFACE_ROUGHNESS,
];

/// Which image slot a texture member addresses.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ImageSlot {
    /// The main colour slot of the appearance's surface type.
    Color,
    /// The normal map slot.
    Normal,
    /// The roughness slot.
    Roughness,
}

/// The texture templates new image textures are copied from.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct TextureTemplates {
    /// Template for colour and roughness textures (`UnifiedBitmap`).
    pub bitmap: Option<ApiAsset>,
    /// Template for normal textures (`BumpMap`).
    pub bump: Option<ApiAsset>,
}

/// The texture kinds reported by `textureType`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TextureType {
    /// Any other schema, including normal/bump maps.
    Unknown = 0,
    /// `UnifiedBitmap`.
    Image = 1,
    /// `Checker`.
    Checker = 2,
    /// `Gradient`.
    Gradient = 3,
    /// `Marble`.
    Marble = 4,
    /// `Noise`.
    Noise = 5,
    /// `Speckle`.
    Speckle = 6,
    /// `Tile`.
    Tile = 7,
    /// `Wave`.
    Wave = 8,
    /// `Wood`.
    Wood = 9,
}

/// `textureType` of a texture asset, by exact schema name.
#[must_use]
pub fn texture_type(schema: &str) -> TextureType {
    match schema {
        "UnifiedBitmap" => TextureType::Image,
        "Checker" => TextureType::Checker,
        "Gradient" => TextureType::Gradient,
        "Marble" => TextureType::Marble,
        "Noise" => TextureType::Noise,
        "Speckle" => TextureType::Speckle,
        "Tile" => TextureType::Tile,
        "Wave" => TextureType::Wave,
        "Wood" => TextureType::Wood,
        _ => TextureType::Unknown,
    }
}

/// The main colour property of an appearance schema.
#[must_use]
pub fn color_slot(schema: &str) -> &'static str {
    match schema {
        "PrismMetal" => slots::METAL_F0,
        "PrismTransparent" => slots::TRANSPARENT_COLOR,
        _ => slots::OPAQUE_ALBEDO,
    }
}

fn slot_id(asset: &ApiAsset, slot: ImageSlot) -> &'static str {
    match slot {
        ImageSlot::Color => color_slot(&asset.schema),
        ImageSlot::Normal => slots::SURFACE_NORMAL,
        ImageSlot::Roughness => slots::SURFACE_ROUGHNESS,
    }
}

/// `color` getter: the stored main colour (also while a texture drives it), each channel the
/// integer part of value × 255; (0, 0, 0, 255) when the appearance has no such property.
#[must_use]
pub fn color(asset: &ApiAsset) -> [u8; 4] {
    asset
        .property(color_slot(&asset.schema))
        .and_then(ApiProperty::color)
        .map_or([0, 0, 0, 255], |c| {
            // Truncation; `as` saturates values outside 0..1.
            #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
            c.map(|v| (v * 255.0) as u8)
        })
}

/// `color` setter on the asset: each channel is written as value ÷ 255 and a connected
/// texture stays connected. Alpha is stored; it does not change the translucency switch.
/// When the appearance has no main colour property nothing changes (the member still
/// commits and succeeds).
pub fn set_color(asset: &mut ApiAsset, rgba: [u8; 4]) {
    let id = color_slot(&asset.schema);
    if let Some(p) = asset.property_mut(id) {
        let value = rgba.map(|c| f64::from(c) / 255.0);
        match &mut p.value {
            PropValue::Colors(v) if !v.is_empty() => v[0] = value,
            PropValue::Colors(v) => v.push(value),
            _ => {}
        }
    }
}

/// `roughness` getter: `surface_roughness`, or 0 when absent.
#[must_use]
pub fn roughness(asset: &ApiAsset) -> f64 {
    asset
        .property(slots::SURFACE_ROUGHNESS)
        .and_then(ApiProperty::float)
        .unwrap_or(0.0)
}

/// `roughness` setter on the asset: written as given (no clamping). False when the
/// appearance has no roughness property.
pub fn set_roughness(asset: &mut ApiAsset, value: f64) -> bool {
    match asset
        .property_mut(slots::SURFACE_ROUGHNESS)
        .map(|p| &mut p.value)
    {
        Some(PropValue::Floats(v)) => {
            if v.is_empty() {
                v.push(value);
            } else {
                v[0] = value;
            }
            true
        }
        _ => false,
    }
}

/// True when the appearance has no scalar roughness property to write.
#[must_use]
pub fn roughness_property_missing(asset: &ApiAsset) -> bool {
    !matches!(
        asset.property(slots::SURFACE_ROUGHNESS).map(|p| &p.value),
        Some(PropValue::Floats(_))
    )
}

/// `hasTexture`: some scalar, colour or slot property has an enabled connection with at
/// least one asset.
#[must_use]
pub fn has_texture(asset: &ApiAsset) -> bool {
    asset.properties.iter().any(|p| {
        matches!(
            p.kind,
            PropKind::Float | PropKind::Color | PropKind::Texture
        ) && p.has_active_connection()
    })
}

/// The image path of a texture asset: `bumpmap_Bitmap` when present, otherwise
/// `unifiedbitmap_Bitmap`.
#[must_use]
pub fn bitmap_path(texture: &ApiAsset) -> Option<&str> {
    texture
        .property(texture_props::BUMP_BITMAP)
        .or_else(|| texture.property(texture_props::UNIFIED_BITMAP))
        .and_then(ApiProperty::text)
}

/// The texture getters: the stored image path of the slot's connected texture when the slot
/// exists and its connection is enabled; "" otherwise, also for a procedural texture.
#[must_use]
pub fn texture_path(asset: &ApiAsset, slot: ImageSlot) -> String {
    asset
        .property(slot_id(asset, slot))
        .and_then(|p| p.connection.as_ref())
        .filter(|c| c.is_active())
        .and_then(|c| c.assets.first())
        .and_then(bitmap_path)
        .unwrap_or_default()
        .to_string()
}

fn scale_of(texture: &ApiAsset) -> Option<(PropValue, PropValue)> {
    let x = texture.property(texture_props::SCALE_X)?;
    let y = texture.property(texture_props::SCALE_Y)?;
    Some((x.value.clone(), y.value.clone()))
}

/// The scale a new texture takes over: from the first other slot, in
/// [`SCALE_DONOR_ORDER`], that exists, is enabled, has a connected texture, and whose
/// texture has both real-world scale values. Only the two raw numbers are taken; units are
/// not converted.
#[must_use]
pub fn scale_donor(asset: &ApiAsset, target: &str) -> Option<(PropValue, PropValue)> {
    SCALE_DONOR_ORDER
        .iter()
        .filter(|id| **id != target)
        .find_map(|id| {
            let c = asset.property(id)?.connection.as_ref()?;
            if !c.is_active() {
                return None;
            }
            scale_of(c.assets.first()?)
        })
}

/// What a texture setter did.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TextureChange {
    /// The appearance has no such slot: the member returns false without an error.
    NoSlot,
    /// The slot's connection was turned off (empty path).
    Disconnected,
    /// A new texture was connected.
    Connected,
}

fn set_flag(texture: &mut ApiAsset, id: &str, value: bool) {
    if let Some(p) = texture.property_mut(id)
        && let PropValue::Bool(b) = &mut p.value
    {
        *b = value;
    }
}

/// The texture setters (`colorTexture`, `normalTexture`, `roughnessTexture`) on the asset.
///
/// - A null path fails with [`ApiError::Invalid`]; a missing slot gives
///   [`TextureChange::NoSlot`].
/// - An empty path turns the slot's connection off and keeps the texture attached (even
///   when nothing was connected).
/// - Any other path is stored as given — no file or image check — in a fresh copy of the
///   template (bump template for the normal slot, bitmap template otherwise) whose lock
///   flags are cleared and whose real-world scale is taken from [`scale_donor`] when one
///   qualifies. A normal texture is set to the normal-map kind. The texture becomes the
///   slot's only connected asset and the connection is enabled.
///
/// The roughness rule (the scalar becomes 1.0 after a roughness texture is connected) is a
/// second edit the caller makes.
///
/// # Errors
/// [`ApiError::Invalid`] for a null path; [`ApiError::Internal`] when the template is missing.
pub fn set_texture(
    asset: &mut ApiAsset,
    slot: ImageSlot,
    path: Option<&str>,
    templates: &TextureTemplates,
) -> ApiResult<TextureChange> {
    let path = path.ok_or(ApiError::Invalid)?;
    let id = slot_id(asset, slot);
    if asset.property(id).is_none() {
        return Ok(TextureChange::NoSlot);
    }
    if path.is_empty() {
        let p = asset.property_mut(id).ok_or(ApiError::Internal)?;
        p.connection.get_or_insert_with(Connection::default).enabled = false;
        return Ok(TextureChange::Disconnected);
    }
    let (template, path_prop) = match slot {
        ImageSlot::Normal => (templates.bump.as_ref(), texture_props::BUMP_BITMAP),
        _ => (templates.bitmap.as_ref(), texture_props::UNIFIED_BITMAP),
    };
    let mut texture = template.cloned().ok_or(ApiError::Internal)?;
    match texture.property_mut(path_prop) {
        Some(p) => p.value = PropValue::Str(path.to_string()),
        None => texture.properties.push(ApiProperty::new(
            path_prop,
            PropKind::Filename,
            PropValue::Str(path.to_string()),
        )),
    }
    for lock in texture_props::LOCKS {
        set_flag(&mut texture, lock, false);
    }
    if let Some((x, y)) = scale_donor(asset, id) {
        if let Some(p) = texture.property_mut(texture_props::SCALE_X) {
            p.value = x;
        }
        if let Some(p) = texture.property_mut(texture_props::SCALE_Y) {
            p.value = y;
        }
    }
    if slot == ImageSlot::Normal
        && let Some(p) = texture.property_mut(texture_props::BUMP_TYPE)
    {
        p.value = PropValue::Choice(BUMP_TYPE_NORMAL_MAP);
    }
    let p = asset.property_mut(id).ok_or(ApiError::Internal)?;
    p.connection = Some(Connection {
        enabled: true,
        assets: vec![texture],
    });
    Ok(TextureChange::Connected)
}

/// `AppearanceTextureProperty.isUsed`: a connected texture with the connection enabled.
#[must_use]
pub fn texture_property_is_used(p: &ApiProperty) -> bool {
    p.has_active_connection()
}

/// `AppearanceTextureProperty.value` getter: the first connected texture when used.
#[must_use]
pub fn texture_property_value(p: &ApiProperty) -> Option<&ApiAsset> {
    p.connection
        .as_ref()
        .filter(|c| c.is_active())
        .and_then(|c| c.assets.first())
}

/// `AppearanceTextureProperty.value` setter: enable the connection and attach the source
/// texture as the only connected asset.
///
/// # Errors
/// [`ApiError::Invalid`] for a null texture or a read-only property; [`ApiError::Internal`]
/// when the property cannot be connected.
pub fn set_texture_property_value(
    p: &mut ApiProperty,
    owner_read_only: bool,
    texture: Option<&ApiAsset>,
) -> ApiResult<()> {
    let texture = texture.ok_or(ApiError::Invalid)?;
    if owner_read_only || p.read_only {
        return Err(ApiError::Invalid);
    }
    let c = p.connection.as_mut().ok_or(ApiError::Internal)?;
    c.enabled = true;
    c.assets = vec![texture.clone()];
    Ok(())
}

/// `AppearanceTexture.changeTextureImage` on the texture asset: write the image path into
/// `bumpmap_Bitmap` when present, otherwise `unifiedbitmap_Bitmap`. Empty text is allowed
/// and the file is not checked.
///
/// # Errors
/// [`ApiError::Invalid`] for a null path, a read-only texture, or a texture with neither
/// image property (procedural textures).
pub fn change_texture_image(
    texture: &mut ApiAsset,
    read_only: bool,
    path: Option<&str>,
) -> ApiResult<()> {
    let path = path.ok_or(ApiError::Invalid)?;
    if read_only {
        return Err(ApiError::Invalid);
    }
    let id = if texture.property(texture_props::BUMP_BITMAP).is_some() {
        texture_props::BUMP_BITMAP
    } else if texture.property(texture_props::UNIFIED_BITMAP).is_some() {
        texture_props::UNIFIED_BITMAP
    } else {
        return Err(ApiError::Invalid);
    };
    let p = texture.property_mut(id).ok_or(ApiError::Internal)?;
    p.value = PropValue::Str(path.to_string());
    Ok(())
}

/// Clear the three lock/link flags of a texture.
pub fn clear_locks(texture: &mut ApiAsset) {
    for lock in texture_props::LOCKS {
        set_flag(texture, lock, false);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::api::asset::AssetKind;

    fn texture(schema: &str, path_prop: &str, scale: f64) -> ApiAsset {
        let mut t = ApiAsset::new(AssetKind::Texture, schema, schema, schema);
        t.properties.push(ApiProperty::new(
            path_prop,
            PropKind::Filename,
            PropValue::Str(String::new()),
        ));
        t.properties.push(
            ApiProperty::new(
                texture_props::SCALE_X,
                PropKind::Float,
                PropValue::Floats(vec![scale]),
            )
            .with_unit("inch"),
        );
        t.properties.push(
            ApiProperty::new(
                texture_props::SCALE_Y,
                PropKind::Float,
                PropValue::Floats(vec![scale]),
            )
            .with_unit("inch"),
        );
        for lock in texture_props::LOCKS {
            t.properties.push(ApiProperty::new(
                lock,
                PropKind::Boolean,
                PropValue::Bool(true),
            ));
        }
        if schema == "BumpMap" {
            t.properties.push(
                ApiProperty::new(
                    texture_props::BUMP_TYPE,
                    PropKind::Choice,
                    PropValue::Choice(0),
                )
                .with_choices(&[("bumpmap_height_map", 0), ("bumpmap_normal_map", 1)]),
            );
        }
        t
    }

    fn templates() -> TextureTemplates {
        TextureTemplates {
            bitmap: Some(texture(
                "UnifiedBitmap",
                texture_props::UNIFIED_BITMAP,
                12.0,
            )),
            bump: Some(texture("BumpMap", texture_props::BUMP_BITMAP, 1.0)),
        }
    }

    fn opaque() -> ApiAsset {
        let mut a = ApiAsset::new(AssetKind::Appearance, "PrismOpaque", "Prism-1169", "A");
        a.properties.push(
            ApiProperty::new(
                slots::OPAQUE_ALBEDO,
                PropKind::Color,
                PropValue::Colors(vec![[0.2176, 0.2176, 0.2176, 1.0]]),
            )
            .connectable(),
        );
        a.properties.push(ApiProperty::new(
            "opaque_translucency",
            PropKind::Boolean,
            PropValue::Bool(false),
        ));
        a.properties.push(
            ApiProperty::new(slots::SURFACE_NORMAL, PropKind::Texture, PropValue::None)
                .connectable(),
        );
        a.properties.push(
            ApiProperty::new(
                slots::SURFACE_ROUGHNESS,
                PropKind::Float,
                PropValue::Floats(vec![0.1225]),
            )
            .connectable(),
        );
        a
    }

    fn scale(a: &ApiAsset, slot: &str) -> PropValue {
        a.property(slot)
            .unwrap()
            .connection
            .as_ref()
            .unwrap()
            .assets[0]
            .property(texture_props::SCALE_X)
            .unwrap()
            .value
            .clone()
    }

    #[test]
    fn colour_truncates_and_keeps_translucency() {
        let mut a = opaque();
        assert_eq!(color(&a), [55, 55, 55, 255]);
        set_color(&mut a, [10, 20, 30, 128]);
        assert_eq!(color(&a), [10, 20, 30, 128]);
        assert_eq!(
            a.property("opaque_translucency").unwrap().value,
            PropValue::Bool(false)
        );
        let generic = ApiAsset::new(AssetKind::Appearance, "Generic", "G", "G");
        assert_eq!(color(&generic), [0, 0, 0, 255]);
        assert_eq!(color_slot("PrismMetal"), "metal_f0");
        assert_eq!(color_slot("PrismTransparent"), "transparent_color");
        assert_eq!(color_slot("PrismLayered"), "opaque_albedo");
    }

    #[test]
    fn roughness_unclamped() {
        let mut a = opaque();
        for v in [-1.0, 0.0, 0.5, 1.0, 2.0] {
            assert!(set_roughness(&mut a, v));
            assert_eq!(roughness(&a), v);
        }
        let mut generic = ApiAsset::new(AssetKind::Appearance, "Generic", "G", "G");
        assert!(!set_roughness(&mut generic, 0.5));
        assert_eq!(roughness(&generic), 0.0);
    }

    #[test]
    fn texture_connect_disconnect_and_getter() {
        let mut a = opaque();
        let t = templates();
        assert_eq!(
            set_texture(&mut a, ImageSlot::Color, None, &t),
            Err(ApiError::Invalid)
        );
        assert_eq!(texture_path(&a, ImageSlot::Color), "");
        assert_eq!(
            set_texture(&mut a, ImageSlot::Color, Some(""), &t),
            Ok(TextureChange::Disconnected)
        );
        assert_eq!(
            set_texture(&mut a, ImageSlot::Color, Some("does/not/exist.txt"), &t),
            Ok(TextureChange::Connected)
        );
        assert_eq!(texture_path(&a, ImageSlot::Color), "does/not/exist.txt");
        assert!(has_texture(&a));
        let tex = &a
            .property(slots::OPAQUE_ALBEDO)
            .unwrap()
            .connection
            .as_ref()
            .unwrap()
            .assets[0];
        for lock in texture_props::LOCKS {
            assert_eq!(tex.property(lock).unwrap().value, PropValue::Bool(false));
        }
        set_texture(&mut a, ImageSlot::Color, Some(""), &t).unwrap();
        assert_eq!(texture_path(&a, ImageSlot::Color), "");
        assert!(!has_texture(&a));
        let generic = &mut ApiAsset::new(AssetKind::Appearance, "Generic", "G", "G");
        assert_eq!(
            set_texture(generic, ImageSlot::Normal, Some("x"), &t),
            Ok(TextureChange::NoSlot)
        );
        let mut no_templates = opaque();
        assert_eq!(
            set_texture(
                &mut no_templates,
                ImageSlot::Color,
                Some("x"),
                &TextureTemplates::default()
            ),
            Err(ApiError::Internal)
        );
    }

    #[test]
    fn scale_follows_the_donor_order() {
        let t = templates();
        let mut a = opaque();
        set_texture(&mut a, ImageSlot::Normal, Some("n.png"), &t).unwrap();
        set_texture(&mut a, ImageSlot::Color, Some("c.png"), &t).unwrap();
        assert_eq!(
            scale(&a, slots::SURFACE_NORMAL),
            PropValue::Floats(vec![1.0])
        );
        assert_eq!(
            scale(&a, slots::OPAQUE_ALBEDO),
            PropValue::Floats(vec![1.0])
        );
        let mut b = opaque();
        set_texture(&mut b, ImageSlot::Color, Some("c.png"), &t).unwrap();
        set_texture(&mut b, ImageSlot::Normal, Some("n.png"), &t).unwrap();
        assert_eq!(
            scale(&b, slots::OPAQUE_ALBEDO),
            PropValue::Floats(vec![12.0])
        );
        assert_eq!(
            scale(&b, slots::SURFACE_NORMAL),
            PropValue::Floats(vec![12.0])
        );
        // The normal texture is a normal map.
        let n = &b
            .property(slots::SURFACE_NORMAL)
            .unwrap()
            .connection
            .as_ref()
            .unwrap()
            .assets[0];
        assert_eq!(
            n.property(texture_props::BUMP_TYPE).unwrap().value,
            PropValue::Choice(1)
        );
        assert_eq!(texture_type(&n.schema), TextureType::Unknown);
        assert_eq!(texture_type("UnifiedBitmap"), TextureType::Image);
        assert_eq!(texture_type("Wood") as i32, 9);
    }

    #[test]
    fn change_image_and_texture_property() {
        let mut t = texture("UnifiedBitmap", texture_props::UNIFIED_BITMAP, 12.0);
        assert_eq!(
            change_texture_image(&mut t, false, None),
            Err(ApiError::Invalid)
        );
        assert_eq!(
            change_texture_image(&mut t, true, Some("a")),
            Err(ApiError::Invalid)
        );
        change_texture_image(&mut t, false, Some("")).unwrap();
        assert_eq!(bitmap_path(&t), Some(""));
        let mut noise = ApiAsset::new(AssetKind::Texture, "Noise", "N", "N");
        assert_eq!(
            change_texture_image(&mut noise, false, Some("a")),
            Err(ApiError::Invalid)
        );
        let mut slot = ApiProperty::new(slots::SURFACE_NORMAL, PropKind::Texture, PropValue::None)
            .connectable();
        assert!(!texture_property_is_used(&slot));
        assert!(texture_property_value(&slot).is_none());
        assert_eq!(
            set_texture_property_value(&mut slot, false, None),
            Err(ApiError::Invalid)
        );
        assert_eq!(
            set_texture_property_value(&mut slot, true, Some(&t)),
            Err(ApiError::Invalid)
        );
        set_texture_property_value(&mut slot, false, Some(&t)).unwrap();
        assert!(texture_property_is_used(&slot));
        assert_eq!(
            texture_property_value(&slot).unwrap().schema,
            "UnifiedBitmap"
        );
    }
}
