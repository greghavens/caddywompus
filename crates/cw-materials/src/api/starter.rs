//! The starter appearance a new design appearance (`Appearances.add`) is copied from.
//!
//! The starter is picked once per session from the appearance store, per surface type:
//! the candidates of the surface type's schema are walked in ascending display-name order
//! (UTF-16), each is scored, and the highest score wins (a tie keeps the earlier candidate).
//! Without any candidate the fixed fallback id is used.

use super::asset::{ApiAsset, ApiProperty, AssetKind, name_order};
use super::error::{ApiError, ApiResult};
use super::wide::Wide;

/// The surface type argument of `Appearances.add`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum SurfaceType {
    /// Plastics, paint, ceramics, rubber (value 0, and every unrecognised value).
    Opaque,
    /// Metals (value 1).
    Metallic,
    /// Glass and other transparent materials (value 2).
    Transparent,
}

impl SurfaceType {
    /// The surface type for an API value. The value is never rejected: 1 is metallic, 2 is
    /// transparent, everything else is opaque.
    #[must_use]
    pub const fn from_api(value: i64) -> Self {
        match value {
            1 => Self::Metallic,
            2 => Self::Transparent,
            _ => Self::Opaque,
        }
    }

    /// The schema of the candidates.
    #[must_use]
    pub const fn schema(self) -> &'static str {
        match self {
            Self::Opaque => "PrismOpaque",
            Self::Metallic => "PrismMetal",
            Self::Transparent => "PrismTransparent",
        }
    }

    /// The colour property whose greyness counts in the score.
    #[must_use]
    pub const fn color_property(self) -> &'static str {
        match self {
            Self::Opaque => "opaque_albedo",
            Self::Metallic => "metal_f0",
            Self::Transparent => "transparent_color",
        }
    }

    /// The asset id used when the store has no candidate of the schema.
    #[must_use]
    pub const fn fallback_id(self) -> &'static str {
        match self {
            Self::Opaque => "Prism-116",
            Self::Metallic => "Prism-028",
            Self::Transparent => "Prism-1170",
        }
    }
}

/// The name part of the score: a case-sensitive substring test on the display name.
#[must_use]
pub fn name_score(name: &Wide) -> i64 {
    let has = |word: &str| name.contains(&Wide::from(word));
    if has("Generic") {
        1000
    } else if has("Base Material") {
        800
    } else if has("Default") {
        500
    } else {
        0
    }
}

/// The greyness part of the score: g = max(0, 1 − Σ|channel − mean|) over R, G, B, and the
/// integer part of 80·g is added.
#[must_use]
pub fn greyness_score(rgb: [f64; 3]) -> i64 {
    let mean = (rgb[0] + rgb[1] + rgb[2]) / 3.0;
    let spread: f64 = rgb.iter().map(|c| (c - mean).abs()).sum();
    let g = (1.0 - spread).max(0.0);
    // 0 <= 80·g <= 80.
    #[allow(clippy::cast_possible_truncation)]
    let part = (80.0 * g) as i64;
    part
}

fn flag_off(asset: &ApiAsset, id: &str) -> bool {
    asset.property(id).and_then(ApiProperty::boolean) == Some(false)
}

fn is_zero(asset: &ApiAsset, id: &str) -> bool {
    asset.property(id).and_then(ApiProperty::float) == Some(0.0)
}

/// The score of one candidate for a surface type.
#[must_use]
pub fn score(asset: &ApiAsset, surface: SurfaceType) -> i64 {
    let mut s = name_score(&asset.name);
    match surface {
        SurfaceType::Opaque => {
            if flag_off(asset, "opaque_emission") {
                s += 50;
            }
            if flag_off(asset, "opaque_translucency") {
                s += 50;
            }
            if is_zero(asset, "surface_anisotropy") {
                s += 30;
            }
        }
        SurfaceType::Metallic => {
            if is_zero(asset, "surface_anisotropy") {
                s += 30;
            }
        }
        SurfaceType::Transparent => {}
    }
    if let Some(c) = asset
        .property(surface.color_property())
        .and_then(ApiProperty::color)
    {
        s += greyness_score([c[0], c[1], c[2]]);
    }
    s
}

/// Pick the starter for a surface type from the appearance store's assets.
///
/// # Errors
/// [`ApiError::Internal`] when the store has no candidate and no asset with the fallback id.
pub fn pick(store: &[ApiAsset], surface: SurfaceType) -> ApiResult<&ApiAsset> {
    let mut candidates: Vec<&ApiAsset> = store
        .iter()
        .filter(|a| a.kind == AssetKind::Appearance && a.schema == surface.schema())
        .collect();
    candidates.sort_by(|a, b| name_order(&a.name, &b.name));
    let mut best: Option<(&ApiAsset, i64)> = None;
    for c in candidates {
        let s = score(c, surface);
        if best.is_none_or(|(_, b)| s > b) {
            best = Some((c, s));
        }
    }
    match best {
        Some((a, _)) => Ok(a),
        None => store
            .iter()
            .find(|a| a.id == surface.fallback_id())
            .ok_or(ApiError::Internal),
    }
}

/// Build a new design appearance from the starter: a deep copy under `name`, keeping the
/// starter's id, description, keywords and category.
#[must_use]
pub fn instantiate(starter: &ApiAsset, name: &str) -> ApiAsset {
    let mut a = starter.clone();
    a.name = Wide::from(name);
    a
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::api::asset::{PropKind, PropValue};

    fn cand(id: &str, name: &str, schema: &str, rgb: [f64; 3], emission: bool) -> ApiAsset {
        let mut a = ApiAsset::new(AssetKind::Appearance, schema, id, name);
        let colour = if schema == "PrismMetal" {
            "metal_f0"
        } else {
            "opaque_albedo"
        };
        a.properties.push(ApiProperty::new(
            colour,
            PropKind::Color,
            PropValue::Colors(vec![[rgb[0], rgb[1], rgb[2], 1.0]]),
        ));
        a.properties.push(ApiProperty::new(
            "opaque_emission",
            PropKind::Boolean,
            PropValue::Bool(emission),
        ));
        a.properties.push(ApiProperty::new(
            "opaque_translucency",
            PropKind::Boolean,
            PropValue::Bool(false),
        ));
        a.properties.push(ApiProperty::new(
            "surface_anisotropy",
            PropKind::Float,
            PropValue::Floats(vec![0.0]),
        ));
        a
    }

    #[test]
    fn surface_values() {
        assert_eq!(SurfaceType::from_api(0), SurfaceType::Opaque);
        assert_eq!(SurfaceType::from_api(1), SurfaceType::Metallic);
        assert_eq!(SurfaceType::from_api(2), SurfaceType::Transparent);
        assert_eq!(SurfaceType::from_api(3), SurfaceType::Opaque);
        assert_eq!(SurfaceType::from_api(-1), SurfaceType::Opaque);
    }

    #[test]
    fn scores() {
        assert_eq!(name_score(&Wide::from("a Generic one")), 1000);
        assert_eq!(name_score(&Wide::from("generic")), 0);
        assert_eq!(name_score(&Wide::from("Base Material - Opaque")), 800);
        assert_eq!(name_score(&Wide::from("Default x")), 500);
        assert_eq!(greyness_score([0.5, 0.5, 0.5]), 80);
        assert_eq!(greyness_score([1.0, 0.0, 0.0]), 0);
        // mean 0.5, spread 0.25 + 0 + 0.25 = 0.5 -> g = 0.5 -> 40.
        assert_eq!(greyness_score([0.75, 0.5, 0.25]), 40);
    }

    #[test]
    fn pick_highest_with_ties_keeping_the_earlier_name() {
        let store = vec![
            cand("B", "b grey", "PrismOpaque", [0.5, 0.5, 0.5], false),
            cand("A", "a grey", "PrismOpaque", [0.5, 0.5, 0.5], false),
            cand("C", "c red", "PrismOpaque", [1.0, 0.0, 0.0], false),
            cand("D", "d emissive", "PrismOpaque", [0.5, 0.5, 0.5], true),
            cand("M", "metal", "PrismMetal", [0.9, 0.9, 0.9], false),
        ];
        assert_eq!(pick(&store, SurfaceType::Opaque).unwrap().id, "A");
        assert_eq!(pick(&store, SurfaceType::Metallic).unwrap().id, "M");
        assert_eq!(
            pick(&store, SurfaceType::Transparent),
            Err(ApiError::Internal)
        );
        let mut with_fallback = store.clone();
        with_fallback.push(ApiAsset::new(
            AssetKind::Appearance,
            "Other",
            "Prism-1170",
            "t",
        ));
        assert_eq!(
            pick(&with_fallback, SurfaceType::Transparent).unwrap().id,
            "Prism-1170"
        );
        let made = instantiate(&store[0], "New");
        assert_eq!(made.id, "B");
        assert_eq!(made.name, "New");
    }
}
