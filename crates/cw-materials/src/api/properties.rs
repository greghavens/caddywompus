//! The property list of an appearance, material or texture, and the typed getters and
//! setters of each property class.
//!
//! The list is the asset's own properties followed, for a material, by those of its
//! Structural, Thermal and Fatigue parts, each part in ascending id order (UTF-16 code
//! units). Count, index and name lookups see only public properties; lookup by id also finds
//! non-public ones. Hidden value kinds and the library-id property are never found. Values are read and written raw, in the property's own stored unit,
//! without conversion or clamping.
//!
//! Every setter checks the read-only state first: a property is read-only when its owner is
//! (a library asset outside the favourites library) or when it is declared read-only. The
//! caller commits a successful change as one edit of the owning asset.

use super::asset::{ApiAsset, ApiProperty, PropKind, PropValue, str_order};
use super::error::{ApiError, ApiResult};

/// The id of the property that records the source library; never listed.
pub const LIBRARY_ID_PROPERTY: &str = "AssetLibID";

/// The property class a property is exposed as.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PropertyClass {
    /// Plain text.
    String,
    /// File reference.
    Filename,
    /// True/false.
    Boolean,
    /// Integer.
    Integer,
    /// Scalar.
    Float,
    /// Colour.
    Color,
    /// Connection slot holding a texture.
    AppearanceTexture,
    /// Choice list.
    Choice,
}

/// Where a listed property lives: in the asset itself (`part` is `None`) or in one of a
/// material's parts.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PropertyRef {
    /// Index of the material part, or `None` for the asset's own table.
    pub part: Option<usize>,
    /// Index in that table.
    pub index: usize,
}

fn findable(p: &ApiProperty) -> bool {
    p.kind != PropKind::Hidden && p.id != LIBRARY_ID_PROPERTY
}

fn part_refs(props: &[ApiProperty], part: Option<usize>, public_only: bool) -> Vec<PropertyRef> {
    let mut refs: Vec<(usize, &ApiProperty)> = props
        .iter()
        .enumerate()
        .filter(|(_, p)| findable(p) && (p.public || !public_only))
        .collect();
    refs.sort_by(|a, b| str_order(&a.1.id, &b.1.id));
    refs.into_iter()
        .map(|(index, _)| PropertyRef { part, index })
        .collect()
}

fn ordered(asset: &ApiAsset, public_only: bool) -> Vec<PropertyRef> {
    let mut out = part_refs(&asset.properties, None, public_only);
    for (pi, part) in asset.parts.iter().enumerate() {
        out.extend(part_refs(&part.properties, Some(pi), public_only));
    }
    out
}

/// The listed (public) properties in order.
#[must_use]
pub fn list(asset: &ApiAsset) -> Vec<PropertyRef> {
    ordered(asset, true)
}

/// The property a reference points to.
#[must_use]
pub fn get(asset: &ApiAsset, r: PropertyRef) -> Option<&ApiProperty> {
    match r.part {
        None => asset.properties.get(r.index),
        Some(p) => asset.parts.get(p)?.properties.get(r.index),
    }
}

/// The property a reference points to, mutably.
pub fn get_mut(asset: &mut ApiAsset, r: PropertyRef) -> Option<&mut ApiProperty> {
    match r.part {
        None => asset.properties.get_mut(r.index),
        Some(p) => asset.parts.get_mut(p)?.properties.get_mut(r.index),
    }
}

/// The class a listed property is exposed as.
#[must_use]
pub fn class(p: &ApiProperty) -> Option<PropertyClass> {
    Some(match p.kind {
        PropKind::String => PropertyClass::String,
        PropKind::Filename => PropertyClass::Filename,
        PropKind::Boolean => PropertyClass::Boolean,
        PropKind::Integer => PropertyClass::Integer,
        PropKind::Float => PropertyClass::Float,
        PropKind::Color => PropertyClass::Color,
        PropKind::Texture => PropertyClass::AppearanceTexture,
        PropKind::Choice => PropertyClass::Choice,
        PropKind::Hidden => return None,
    })
}

/// Number of listed properties.
#[must_use]
pub fn count(asset: &ApiAsset) -> usize {
    list(asset).len()
}

/// Find by id: the asset's own table first, then the parts in order. Non-public properties
/// are found too; hidden value kinds are not.
///
/// # Errors
/// [`ApiError::Invalid`] for a null or empty id.
pub fn item_by_id(asset: &ApiAsset, id: Option<&str>) -> ApiResult<Option<PropertyRef>> {
    let id = id.filter(|s| !s.is_empty()).ok_or(ApiError::Invalid)?;
    Ok(ordered(asset, false)
        .into_iter()
        .find(|r| get(asset, *r).is_some_and(|p| p.id == id)))
}

/// The `index`-th listed property. The entry is resolved again through its id, so when a
/// part has a property with the same id as the asset itself, the asset's own one is returned.
///
/// # Errors
/// [`ApiError::Invalid`] for a negative index, [`ApiError::Internal`] for an index past the
/// end.
pub fn item(asset: &ApiAsset, index: i64) -> ApiResult<PropertyRef> {
    if index < 0 {
        return Err(ApiError::Invalid);
    }
    let all = list(asset);
    let r = usize::try_from(index)
        .ok()
        .and_then(|i| all.get(i).copied())
        .ok_or(ApiError::Internal)?;
    let id = get(asset, r).map(|p| p.id.clone()).unwrap_or_default();
    item_by_id(asset, Some(&id))?.ok_or(ApiError::Internal)
}

/// Find by the label in the current language: exact, case-sensitive, first match.
///
/// # Errors
/// [`ApiError::Invalid`] for a null or empty name.
pub fn item_by_name(asset: &ApiAsset, name: Option<&str>) -> ApiResult<Option<PropertyRef>> {
    let name = name.filter(|s| !s.is_empty()).ok_or(ApiError::Invalid)?;
    Ok(list(asset)
        .into_iter()
        .find(|r| get(asset, *r).is_some_and(|p| p.label == name)))
}

/// Whether the property is read-only: its owner is, or it is declared so.
#[must_use]
pub fn is_read_only(p: &ApiProperty, owner_read_only: bool) -> bool {
    owner_read_only || p.read_only
}

fn writable(p: &mut ApiProperty, owner_read_only: bool) -> ApiResult<&mut ApiProperty> {
    if is_read_only(p, owner_read_only) {
        Err(ApiError::Invalid)
    } else {
        Ok(p)
    }
}

/// A scalar or integer property's first value, raw.
///
/// # Errors
/// [`ApiError::Internal`] when the property holds no number.
pub fn number(p: &ApiProperty) -> ApiResult<f64> {
    match &p.value {
        PropValue::Floats(v) => v.first().copied().ok_or(ApiError::Internal),
        #[allow(clippy::cast_precision_loss)]
        PropValue::Ints(v) => v.first().map(|i| *i as f64).ok_or(ApiError::Internal),
        _ => Err(ApiError::Internal),
    }
}

/// Set a scalar property's first value, raw: no conversion, no clamping, and a connected
/// texture stays connected.
///
/// # Errors
/// [`ApiError::Invalid`] when read-only; [`ApiError::Internal`] when the property holds no
/// scalar.
pub fn set_float(p: &mut ApiProperty, owner_read_only: bool, value: f64) -> ApiResult<()> {
    let p = writable(p, owner_read_only)?;
    match &mut p.value {
        PropValue::Floats(v) if !v.is_empty() => {
            v[0] = value;
            Ok(())
        }
        PropValue::Floats(v) => {
            v.push(value);
            Ok(())
        }
        _ => Err(ApiError::Internal),
    }
}

/// Set an integer property's first value.
///
/// # Errors
/// As [`set_float`].
pub fn set_integer(p: &mut ApiProperty, owner_read_only: bool, value: i64) -> ApiResult<()> {
    let p = writable(p, owner_read_only)?;
    match &mut p.value {
        PropValue::Ints(v) if !v.is_empty() => {
            v[0] = value;
            Ok(())
        }
        PropValue::Ints(v) => {
            v.push(value);
            Ok(())
        }
        _ => Err(ApiError::Internal),
    }
}

/// Set every value of a multi-valued scalar property: each index is written, and indexes
/// past the stored count are ignored.
///
/// # Errors
/// [`ApiError::Invalid`] for an empty (or null) list or a read-only property.
pub fn set_floats(
    p: &mut ApiProperty,
    owner_read_only: bool,
    values: Option<&[f64]>,
) -> ApiResult<()> {
    let values = values.filter(|v| !v.is_empty()).ok_or(ApiError::Invalid)?;
    let p = writable(p, owner_read_only)?;
    if let PropValue::Floats(stored) = &mut p.value {
        for (slot, value) in stored.iter_mut().zip(values) {
            *slot = *value;
        }
    }
    Ok(())
}

/// The stored unit name of a scalar property (empty for a unit without a known name).
///
/// # Errors
/// [`ApiError::Internal`] for a property without a unit.
pub fn units(p: &ApiProperty) -> ApiResult<&str> {
    p.unit.as_deref().ok_or(ApiError::Internal)
}

/// True when the property holds more than one value.
#[must_use]
pub fn has_multiple_values(p: &ApiProperty) -> bool {
    match &p.value {
        PropValue::Floats(v) => v.len() > 1,
        PropValue::Ints(v) => v.len() > 1,
        PropValue::Colors(v) => v.len() > 1,
        _ => false,
    }
}

/// `hasConnectedTexture` getter: a texture is connected and the connection is enabled.
#[must_use]
pub fn has_connected_texture(p: &ApiProperty) -> bool {
    p.has_active_connection()
}

/// `hasConnectedTexture` setter: only flips the connection flag; the connected assets are
/// kept, so turning it back on restores the earlier texture.
///
/// # Errors
/// [`ApiError::Invalid`] when read-only; [`ApiError::Internal`] when the property cannot be
/// connected.
pub fn set_has_connected_texture(
    p: &mut ApiProperty,
    owner_read_only: bool,
    enabled: bool,
) -> ApiResult<()> {
    let p = writable(p, owner_read_only)?;
    let connection = p.connection.as_mut().ok_or(ApiError::Internal)?;
    connection.enabled = enabled;
    Ok(())
}

fn channel_to_int(v: f64) -> ApiResult<u8> {
    if !(0.0..=1.0).contains(&v) {
        return Err(ApiError::Internal);
    }
    // Round to nearest by truncating value * 255 + 0.5; 0..=1 keeps the result in 0..=255.
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    Ok((v * 255.0 + 0.5) as u8)
}

/// A colour property's value as 0–255 channels, rounded to nearest. `None` while an enabled
/// texture drives the colour.
///
/// # Errors
/// [`ApiError::Internal`] when a stored channel lies outside 0..1 or no colour is stored.
pub fn color_value(p: &ApiProperty) -> ApiResult<Option<[u8; 4]>> {
    if p.has_active_connection() {
        return Ok(None);
    }
    let c = p.color().ok_or(ApiError::Internal)?;
    Ok(Some([
        channel_to_int(c[0])?,
        channel_to_int(c[1])?,
        channel_to_int(c[2])?,
        channel_to_int(c[3])?,
    ]))
}

/// All colour values as 0–255 channels.
///
/// # Errors
/// As [`color_value`].
pub fn color_values(p: &ApiProperty) -> ApiResult<Vec<[u8; 4]>> {
    match &p.value {
        PropValue::Colors(v) => v
            .iter()
            .map(|c| {
                Ok([
                    channel_to_int(c[0])?,
                    channel_to_int(c[1])?,
                    channel_to_int(c[2])?,
                    channel_to_int(c[3])?,
                ])
            })
            .collect(),
        _ => Err(ApiError::Internal),
    }
}

/// Set a colour property from 0–255 channels (each written as channel ÷ 255). An enabled
/// texture is disabled but stays attached.
///
/// # Errors
/// [`ApiError::Invalid`] for a null colour or a read-only property; [`ApiError::Internal`]
/// when the property holds no colour.
pub fn set_color(
    p: &mut ApiProperty,
    owner_read_only: bool,
    rgba: Option<[u8; 4]>,
) -> ApiResult<()> {
    let rgba = rgba.ok_or(ApiError::Invalid)?;
    let p = writable(p, owner_read_only)?;
    let value = rgba.map(|c| f64::from(c) / 255.0);
    match &mut p.value {
        PropValue::Colors(v) if !v.is_empty() => v[0] = value,
        PropValue::Colors(v) => v.push(value),
        _ => return Err(ApiError::Internal),
    }
    if let Some(connection) = p.connection.as_mut() {
        connection.enabled = false;
    }
    Ok(())
}

/// Set every colour value from 0–255 channels; indexes past the stored count are ignored.
///
/// # Errors
/// [`ApiError::Invalid`] for an empty list or a read-only property.
pub fn set_color_values(
    p: &mut ApiProperty,
    owner_read_only: bool,
    values: Option<&[[u8; 4]]>,
) -> ApiResult<()> {
    let values = values.filter(|v| !v.is_empty()).ok_or(ApiError::Invalid)?;
    let p = writable(p, owner_read_only)?;
    if let PropValue::Colors(stored) = &mut p.value {
        for (slot, rgba) in stored.iter_mut().zip(values) {
            *slot = rgba.map(|c| f64::from(c) / 255.0);
        }
    }
    if let Some(connection) = p.connection.as_mut() {
        connection.enabled = false;
    }
    Ok(())
}

/// The choice list as (labels, identifiers), in list order.
#[must_use]
pub fn choices(p: &ApiProperty) -> (Vec<String>, Vec<String>) {
    (
        p.choices.iter().map(|c| c.label.clone()).collect(),
        p.choices.iter().map(|c| c.identifier.clone()).collect(),
    )
}

/// A choice property's value: the stored integer used as an index into the list.
///
/// # Errors
/// [`ApiError::Internal`] for an empty list or an index outside it.
pub fn choice_value(p: &ApiProperty) -> ApiResult<&str> {
    let PropValue::Choice(stored) = p.value else {
        return Err(ApiError::Internal);
    };
    usize::try_from(stored)
        .ok()
        .and_then(|i| p.choices.get(i))
        .map(|c| c.identifier.as_str())
        .ok_or(ApiError::Internal)
}

/// Set a choice property by identifier (exact match); the choice's stored integer is written.
///
/// # Errors
/// [`ApiError::Invalid`] for a null identifier or a read-only property;
/// [`ApiError::Internal`] when no choice has the identifier.
pub fn set_choice(
    p: &mut ApiProperty,
    owner_read_only: bool,
    identifier: Option<&str>,
) -> ApiResult<()> {
    let identifier = identifier.ok_or(ApiError::Invalid)?;
    let p = writable(p, owner_read_only)?;
    let stored = p
        .choices
        .iter()
        .find(|c| c.identifier == identifier)
        .map(|c| c.stored)
        .ok_or(ApiError::Internal)?;
    p.value = PropValue::Choice(stored);
    Ok(())
}

/// Set a boolean property.
///
/// # Errors
/// [`ApiError::Invalid`] when read-only; [`ApiError::Internal`] when not boolean.
pub fn set_boolean(p: &mut ApiProperty, owner_read_only: bool, value: bool) -> ApiResult<()> {
    let p = writable(p, owner_read_only)?;
    match &mut p.value {
        PropValue::Bool(b) => {
            *b = value;
            Ok(())
        }
        _ => Err(ApiError::Internal),
    }
}

/// Set a string or filename property. Empty text is allowed; a file name is not checked.
///
/// # Errors
/// [`ApiError::Invalid`] for null text or a read-only property; [`ApiError::Internal`] when
/// the property holds no text.
pub fn set_text(p: &mut ApiProperty, owner_read_only: bool, value: Option<&str>) -> ApiResult<()> {
    let value = value.ok_or(ApiError::Invalid)?;
    let p = writable(p, owner_read_only)?;
    match &mut p.value {
        PropValue::Str(s) => {
            *s = value.to_string();
            Ok(())
        }
        _ => Err(ApiError::Internal),
    }
}

/// A filename property's value: the stored text resolved through the library's file
/// resolver, or the stored text itself when the resolver gives nothing.
#[must_use]
pub fn filename_value(p: &ApiProperty, resolve: &dyn Fn(&str) -> Option<String>) -> String {
    let raw = p.text().unwrap_or_default();
    resolve(raw).unwrap_or_else(|| raw.to_string())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::api::asset::{AssetKind, Connection};

    fn material() -> ApiAsset {
        let mut m = ApiAsset::new(AssetKind::Material, "PhysMat", "M-1", "Steel");
        m.properties.push(
            ApiProperty::new("density", PropKind::Float, PropValue::Floats(vec![7850.0]))
                .with_unit("kg/m^3"),
        );
        m.properties.push(ApiProperty::new(
            LIBRARY_ID_PROPERTY,
            PropKind::String,
            PropValue::Str("L".into()),
        ));
        m.properties
            .push(ApiProperty::new("blob", PropKind::Hidden, PropValue::None));
        let mut structural = ApiAsset::new(AssetKind::Material, "StructuralBasic", "S", "S");
        structural.properties.push(ApiProperty::new(
            "density",
            PropKind::Float,
            PropValue::Floats(vec![1.0]),
        ));
        structural.properties.push(ApiProperty::new(
            "structural_poisson",
            PropKind::Float,
            PropValue::Floats(vec![0.3]),
        ));
        m.parts.push(structural);
        m
    }

    #[test]
    fn listing_order_and_filtering() {
        let mut m = material();
        m.properties.push(
            ApiProperty::new("UIName", PropKind::String, PropValue::Str("Steel".into())).private(),
        );
        assert_eq!(count(&m), 3);
        assert!(item_by_id(&m, Some("UIName")).unwrap().is_some());
        let ids: Vec<_> = list(&m)
            .into_iter()
            .map(|r| get(&m, r).unwrap().id.clone())
            .collect();
        assert_eq!(ids, ["density", "density", "structural_poisson"]);
        assert_eq!(item_by_id(&m, Some("blob")), Ok(None));
        assert_eq!(item_by_id(&m, Some(LIBRARY_ID_PROPERTY)), Ok(None));
        assert_eq!(item_by_id(&m, Some("")), Err(ApiError::Invalid));
        assert_eq!(item_by_id(&m, None), Err(ApiError::Invalid));
    }

    #[test]
    fn part_order_is_ascending_id() {
        let mut a = ApiAsset::new(AssetKind::Appearance, "X", "X", "X");
        for id in ["surface_x", "a_b", "aB", "Zeta", "a", "ab"] {
            a.properties.push(ApiProperty::new(
                id,
                PropKind::Boolean,
                PropValue::Bool(true),
            ));
        }
        let ids: Vec<_> = list(&a)
            .into_iter()
            .map(|r| get(&a, r).unwrap().id.clone())
            .collect();
        assert_eq!(ids, ["Zeta", "a", "aB", "a_b", "ab", "surface_x"]);
    }

    #[test]
    fn item_resolves_through_the_id() {
        let m = material();
        // The part's `density` (index 1) resolves to the asset's own one.
        assert_eq!(
            item(&m, 1),
            Ok(PropertyRef {
                part: None,
                index: 0
            })
        );
        assert_eq!(
            item(&m, 2),
            Ok(PropertyRef {
                part: Some(0),
                index: 1
            })
        );
        assert_eq!(item(&m, -1), Err(ApiError::Invalid));
        assert_eq!(item(&m, 3), Err(ApiError::Internal));
    }

    #[test]
    fn float_raw_values_and_units() {
        let mut m = material();
        let p = &mut m.properties[0];
        assert_eq!(units(p), Ok("kg/m^3"));
        set_float(p, false, -5.0).unwrap();
        assert_eq!(number(p), Ok(-5.0));
        assert_eq!(set_float(p, true, 1.0), Err(ApiError::Invalid));
        let mut q = ApiProperty::new("x", PropKind::Float, PropValue::Floats(vec![1.0]));
        assert_eq!(units(&q), Err(ApiError::Internal));
        q.read_only = true;
        assert_eq!(set_float(&mut q, false, 2.0), Err(ApiError::Invalid));
        let mut r = ApiProperty::new("x", PropKind::Float, PropValue::Floats(vec![1.0, 2.0]));
        assert!(has_multiple_values(&r));
        assert_eq!(set_floats(&mut r, false, Some(&[])), Err(ApiError::Invalid));
        assert_eq!(set_floats(&mut r, false, None), Err(ApiError::Invalid));
        set_floats(&mut r, false, Some(&[5.0, 6.0, 7.0])).unwrap();
        assert_eq!(r.value, PropValue::Floats(vec![5.0, 6.0]));
    }

    #[test]
    fn float_setter_keeps_texture() {
        let mut p =
            ApiProperty::new("r", PropKind::Float, PropValue::Floats(vec![0.2])).connectable();
        p.connection = Some(Connection {
            enabled: true,
            assets: vec![ApiAsset::new(AssetKind::Texture, "UnifiedBitmap", "T", "T")],
        });
        set_float(&mut p, false, 0.7).unwrap();
        assert!(has_connected_texture(&p));
        set_has_connected_texture(&mut p, false, false).unwrap();
        assert!(!has_connected_texture(&p));
        assert_eq!(p.connection.as_ref().unwrap().assets.len(), 1);
        set_has_connected_texture(&mut p, false, true).unwrap();
        assert!(has_connected_texture(&p));
    }

    #[test]
    fn color_rounding_and_texture_disable() {
        let mut p = ApiProperty::new(
            "c",
            PropKind::Color,
            PropValue::Colors(vec![[0.2176, 0.2176, 0.2176, 1.0]]),
        )
        .connectable();
        // Nearest: 0.2176 * 255 = 55.49 -> 55.
        assert_eq!(color_value(&p), Ok(Some([55, 55, 55, 255])));
        p.connection.as_mut().unwrap().enabled = true;
        p.connection.as_mut().unwrap().assets.push(ApiAsset::new(
            AssetKind::Texture,
            "UnifiedBitmap",
            "T",
            "T",
        ));
        assert_eq!(color_value(&p), Ok(None));
        set_color(&mut p, false, Some([10, 20, 30, 128])).unwrap();
        assert!(!p.has_active_connection());
        assert_eq!(p.connection.as_ref().unwrap().assets.len(), 1);
        assert_eq!(color_value(&p), Ok(Some([10, 20, 30, 128])));
        assert_eq!(set_color(&mut p, false, None), Err(ApiError::Invalid));
        let bad = ApiProperty::new(
            "c",
            PropKind::Color,
            PropValue::Colors(vec![[1.5, 0.0, 0.0, 1.0]]),
        );
        assert_eq!(color_value(&bad), Err(ApiError::Internal));
    }

    #[test]
    fn choice_index_and_identifier() {
        let mut p = ApiProperty::new("surface_ndf_type", PropKind::Choice, PropValue::Choice(1))
            .with_choices(&[("surface_ndf_beckmann", 0), ("surface_ndf_ggx", 1)]);
        assert_eq!(choice_value(&p), Ok("surface_ndf_ggx"));
        assert_eq!(
            set_choice(&mut p, false, Some("nope")),
            Err(ApiError::Internal)
        );
        assert_eq!(set_choice(&mut p, false, None), Err(ApiError::Invalid));
        set_choice(&mut p, false, Some("surface_ndf_beckmann")).unwrap();
        assert_eq!(p.value, PropValue::Choice(0));
        p.value = PropValue::Choice(5);
        assert_eq!(choice_value(&p), Err(ApiError::Internal));
    }

    #[test]
    fn text_and_filename() {
        let mut p = ApiProperty::new(
            "unifiedbitmap_Bitmap",
            PropKind::Filename,
            PropValue::Str(String::new()),
        );
        assert_eq!(set_text(&mut p, false, None), Err(ApiError::Invalid));
        set_text(&mut p, false, Some("a.png")).unwrap();
        assert_eq!(filename_value(&p, &|_| None), "a.png");
        assert_eq!(
            filename_value(&p, &|s| Some(format!("/root/{s}"))),
            "/root/a.png"
        );
    }
}
