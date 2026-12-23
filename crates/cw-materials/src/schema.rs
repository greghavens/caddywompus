//! Schema knowledge from the observed libraries (spec sections 3.5, 4, 5, 6).
//!
//! Static tables: the 22 class-template records, common appearance metadata, the Prism lobe
//! models, the texture sub-asset schema and the MaterialX choice-identifier maps.

/// The 22 classes with a template record in `library.spdc` (section 3.5): a record whose asset
/// name equals the class name, carrying only `category`, `keyword`, `version` and `revision`.
pub const TEMPLATE_CLASSES: &[&str] = &[
    "Ceramic",
    "Concrete",
    "Decal",
    "DecalAppearance",
    "Generic",
    "Glazing",
    "Hardwood",
    "MasonryCMU",
    "Metal",
    "MetallicPaint",
    "Mirror",
    "PlasticVinyl",
    "PrismGlazing",
    "PrismLayered",
    "PrismMetal",
    "PrismOpaque",
    "PrismTransparent",
    "PrismWood",
    "SolidGlass",
    "Stone",
    "WallPaint",
    "Water",
];

/// Classes for which the template record is the only record (section 3.5).
pub const TEMPLATE_ONLY_CLASSES: &[&str] = &["Decal", "DecalAppearance", "PrismWood"];

/// True when `class` is one of the 22 template classes.
#[must_use]
pub fn is_template_class(class: &str) -> bool {
    TEMPLATE_CLASSES.contains(&class)
}

/// Texture sub-asset classes reached only through a link (section 2): `UnifiedBitmap`,
/// `BumpMap`, `Noise`, `Tile`, plus the MaterialX-only classes.
pub const TEXTURE_CLASSES: &[&str] = &[
    "UnifiedBitmap",
    "BumpMap",
    "Noise",
    "Tile",
    "Checker",
    "Gradient",
    "Marble",
    "Speckle",
    "Wave",
    "Wood",
];

/// Classes observed as texture sub-assets in the shipped libraries.
pub const OBSERVED_TEXTURE_CLASSES: &[&str] = &["UnifiedBitmap", "BumpMap", "Noise", "Tile"];

/// True when `class` is a texture sub-asset class (not an appearance).
#[must_use]
pub fn is_texture_class(class: &str) -> bool {
    TEXTURE_CLASSES.contains(&class)
}

/// Sub-asset names are built as `<owner name>_<property id>`, nested as
/// `<owner>_<property id>_<property id>` (section 2; observed for every one of the 3,447
/// sub-assets in `library.spdc`).
#[must_use]
pub fn sub_asset_name(owner: &str, property_id: &str) -> String {
    format!("{owner}_{property_id}")
}

/// Common metadata properties of appearances (section 4.3): `category`, `keyword`, `version`,
/// `revision`, plus the optional `common_Shared_Asset`, `common_Tint_toggle` and `mode`.
pub const COMMON_METADATA_PROPERTIES: &[&str] = &[
    "category",
    "keyword",
    "version",
    "revision",
    "common_Shared_Asset",
    "common_Tint_toggle",
    "mode",
];

/// Template records carry only these four properties (section 3.5).
pub const TEMPLATE_PROPERTIES: &[&str] = &["category", "keyword", "version", "revision"];

/// Prism lobe selection: `interior_model` selects the lobe set (section 5). The valid
/// stored domain is 0..=5; value 4 is the wood lobe set (`wood_*`), which no shipped
/// sample stores.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum InteriorModel {
    /// 0: opaque (`opaque_*`).
    Opaque,
    /// 1: metal (`metal_f0`).
    Metal,
    /// 2: layered (`layered_*`).
    Layered,
    /// 3: transparent (`transparent_*`).
    Transparent,
    /// 4: wood (`wood_*`); not stored by any shipped sample.
    Wood,
    /// 5: glazing (`glazing_*`).
    Glazing,
    /// Any other stored integer.
    Other(i64),
}

impl InteriorModel {
    /// Decode the stored integer.
    #[must_use]
    pub fn from_i64(value: i64) -> Self {
        match value {
            0 => Self::Opaque,
            1 => Self::Metal,
            2 => Self::Layered,
            3 => Self::Transparent,
            4 => Self::Wood,
            5 => Self::Glazing,
            other => Self::Other(other),
        }
    }

    /// The prefix of the lobe parameters this model carries.
    #[must_use]
    pub const fn property_prefix(self) -> &'static str {
        match self {
            Self::Opaque => "opaque_",
            Self::Metal => "metal_",
            Self::Layered => "layered_",
            Self::Transparent => "transparent_",
            Self::Wood => "wood_",
            Self::Other(_) => "",
            Self::Glazing => "glazing_",
        }
    }
}

/// The nine observed `swatch` values of `prism_library.spdc` `MaterialAsset` records
/// (section 5); `swatch` names the preview geometry.
pub const SWATCHES: &[&str] = &[
    "torus",
    "planes",
    "realsphere",
    "screen",
    "chair",
    "floor",
    "micro",
    "torusbig",
    "tire",
];

/// Shared texture-placement properties of `UnifiedBitmap` and `BumpMap` (section 6.3).
pub const TEXTURE_PLACEMENT_PROPERTIES: &[&str] = &[
    "texture_RealWorldScaleX",
    "texture_RealWorldScaleY",
    "texture_RealWorldOffsetX",
    "texture_RealWorldOffsetY",
    "texture_UScale",
    "texture_VScale",
    "texture_UVScale",
    "texture_UOffset",
    "texture_VOffset",
    "texture_WAngle",
    "texture_URepeat",
    "texture_VRepeat",
    "texture_ScaleLock",
    "texture_OffsetLock",
    "texture_LinkTextureTransforms",
    "texture_MapChannel",
    "texture_MapChannel_ID_Advanced",
    "texture_MapChannel_UVWSource_Advanced",
];

/// `UnifiedBitmap`-specific properties (section 6.3).
pub const UNIFIED_BITMAP_PROPERTIES: &[&str] = &[
    "unifiedbitmap_Bitmap",
    "unifiedbitmap_RGBAmount",
    "unifiedbitmap_Invert",
    "unifiedbitmap_Blur",
    "unifiedbitmap_Blur_Offset",
    "unifiedbitmap_Filtering",
];

/// `BumpMap`-specific properties (section 6.3).
pub const BUMP_MAP_PROPERTIES: &[&str] = &[
    "bumpmap_Bitmap",
    "bumpmap_Type",
    "bumpmap_Depth",
    "bumpmap_NormalScale",
];

/// Reduced `UnifiedBitmap` placement names used in `prism_library.spdc` (section 6.3).
pub const PRISM_UNIFIED_BITMAP_PROPERTIES: &[&str] = &[
    "unifiedbitmap_RealWorldScaleX",
    "unifiedbitmap_RealWorldScaleY",
    "unifiedbitmap_URepeat",
    "unifiedbitmap_VRepeat",
];

/// Texture placement maths (section 6.4): with `S = realworld_scale / uv_scale` and
/// `O = realworld_offset + uv_offset` (component-wise), the image is sampled at
/// `uv' = rotate2d(uv − O, −rotation_angle) / S`.
#[must_use]
pub fn sampled_uv(
    u: f64,
    v: f64,
    offset_u: f64,
    offset_v: f64,
    scale: f64,
    uv_scale: f64,
    angle_degrees: f64,
) -> (f64, f64) {
    let s = if uv_scale == 0.0 {
        f64::INFINITY
    } else {
        scale / uv_scale
    };
    let o_u = offset_u;
    let o_v = offset_v;
    let du = u - o_u;
    let dv = v - o_v;
    let radians = -angle_degrees.to_radians();
    let (cos, sin) = (radians.cos(), radians.sin());
    let ru = du * cos - dv * sin;
    let rv = du * sin + dv * cos;
    (ru / s, rv / s)
}

/// One entry of a MaterialX choice map (section 6.2): the choice identifier string and the
/// integer written into the MaterialX `legacy_*` input. The emitted integer is not in general
/// the position in the list.
pub type ChoiceEntry = (&'static str, i64);

/// The MaterialX choice maps (section 6.2), one per property. The conversion reads the
/// property as a choice identifier string and looks it up in the map for the property.
pub const CHOICE_MAPS: &[(&str, &[ChoiceEntry])] = &[
    (
        "ceramic_type",
        &[("ceramic_ceramic", 0), ("ceramic_porcelain", 1)],
    ),
    (
        "ceramic_application",
        &[
            ("ceramic_high_glossy", 0),
            ("ceramic_satin", 1),
            ("ceramic_matte", 2),
        ],
    ),
    (
        "ceramic_bump",
        &[
            ("ceramic_none", 0),
            ("ceramic_wavy", 0),
            ("ceramic_custom", 1),
        ],
    ),
    (
        "ceramic_pattern",
        &[("ceramic_none", 0), ("ceramic_custom", 0)],
    ),
    (
        "metal_type",
        &[
            ("metal_aluminum", 0),
            ("metal_galvanized_alu", 1),
            ("metal_chrome", 2),
            ("metal_copper", 3),
            ("metal_brass", 4),
            ("metal_bronze", 5),
            ("metal_stainless_steel", 6),
            ("metal_zinc", 7),
        ],
    ),
    (
        "metal_finish",
        &[
            ("metal_polished", 0),
            ("metal_semi_polished", 1),
            ("metal_satin", 2),
            ("metal_brushed", 1),
        ],
    ),
    (
        "metal_pattern",
        &[
            ("metal_none", 0),
            ("metal_knurl", 0),
            ("metal_diamond_plate", 1),
            ("metal_checker_plate", 2),
            ("metal_custom", 3),
        ],
    ),
    (
        "metal_perforations",
        &[
            ("metal_perf_none", 0),
            ("metal_perf_circles_staggered", 1),
            ("metal_perf_circles_straight", 0),
            ("metal_perf_squares", 2),
            ("metal_perf_grecian", 5),
            ("metal_perf_cloverleaf", 6),
            ("metal_perf_hexagon", 4),
            ("metal_perf_custom", 7),
        ],
    ),
    (
        "metallicpaint_topcoat",
        &[
            ("metallicpaint_topcoat_carpaint", 0),
            ("metallicpaint_topcoat_chrome", 1),
            ("metallicpaint_topcoat_matte", 2),
            ("metallicpaint_topcoat_custom", 3),
        ],
    ),
    (
        "metallicpaint_finish",
        &[
            ("metallicpaint_finish_smooth", 0),
            ("metallicpaint_finish_peeling", 1),
        ],
    ),
    (
        "plasticvinyl_type",
        &[
            ("plasticvinyl_plasticsolid", 0),
            ("plasticvinyl_plastictransparent", 1),
            ("plasticvinyl_vinyl", 2),
        ],
    ),
    (
        "plasticvinyl_application",
        &[
            ("plasticvinyl_polished", 0),
            ("plasticvinyl_glossy", 1),
            ("plasticvinyl_matte", 3),
        ],
    ),
    (
        "masonrycmu_type",
        &[("masonrycmu_cmu", 1), ("masonrycmu_masonry", 0)],
    ),
    (
        "masonrycmu_application",
        &[
            ("masonrycmu_glossy", 0),
            ("masonrycmu_matte", 1),
            ("masonrycmu_unfinished", 2),
        ],
    ),
    (
        "glazing_transmittance_color",
        &[
            ("glazing_clear", 0),
            ("glazing_green", 1),
            ("glazing_gray", 2),
            ("glazing_blue", 3),
            ("glazing_bluegreen", 4),
            ("glazing_bronze", 5),
            ("glazing_custom", 6),
        ],
    ),
    (
        "solidglass_transmittance",
        &[
            ("solidglass_clear", 0),
            ("solidglass_green", 1),
            ("solidglass_gray", 2),
            ("solidglass_blue", 3),
            ("solidglass_bluegreen", 4),
            ("solidglass_bronze", 5),
            ("solidglass_custom", 6),
        ],
    ),
    (
        "solidglass_bump_enable",
        &[
            ("solidglass_none", 0),
            ("solidglass_rippled", 0),
            ("solidglass_wavy", 1),
            ("solidglass_custom", 2),
        ],
    ),
    (
        "water_type",
        &[
            ("water_swimming_pool", 0),
            ("water_reflecting_pool", 1),
            ("water_river", 2),
            ("water_lake", 3),
            ("water_ocean", 4),
        ],
    ),
    (
        "water_tint_enable",
        &[
            ("water_tropical", 0),
            ("water_algae", 1),
            ("water_murky", 2),
            ("water_reflecting_pool", 3),
            ("water_river", 4),
            ("water_lake", 5),
            ("water_ocean", 6),
            ("water_custom", 7),
        ],
    ),
    (
        "wallpaint_finish",
        &[
            ("wallpaint_flat", 0),
            ("wallpaint_eggshell", 1),
            ("wallpaint_platinum", 2),
            ("wallpaint_pearl", 3),
            ("wallpaint_semigloss", 4),
            ("wallpaint_gloss", 5),
        ],
    ),
    (
        "wallpaint_application",
        &[
            ("wallpaint_roller", 0),
            ("wallpaint_brush", 1),
            ("wallpaint_spray", 2),
        ],
    ),
    (
        "stone_application",
        &[
            ("stone_polished", 0),
            ("stone_glossy", 1),
            ("stone_matte", 3),
            ("stone_unfinished", 4),
        ],
    ),
    (
        "stone_bump",
        &[
            ("stone_none", 0),
            ("stone_polishedgranite", 0),
            ("stone_stonewall", 1),
            ("stone_glossymarble", 3),
            ("stone_custom", 4),
        ],
    ),
    (
        "concrete_finish",
        &[
            ("concrete_straight", 0),
            ("concrete_curved", 1),
            ("concrete_smooth", 2),
            ("concrete_polished", 3),
            ("concrete_custom", 4),
        ],
    ),
    (
        "concrete_sealant",
        &[
            ("concrete_none", 0),
            ("concrete_epoxy", 1),
            ("concrete_acrylic", 2),
        ],
    ),
    (
        "concrete_brightmode",
        &[
            ("concrete_none", 0),
            ("concrete_automatic", 0),
            ("concrete_custom", 1),
        ],
    ),
    (
        "hardwood_tint_enabled",
        &[("hardwood_no_color", 0), ("hardwood_color_choice", 0)],
    ),
    (
        "hardwood_finish",
        &[
            ("hardwood_gloss", 0),
            ("hardwood_semigloss", 1),
            ("hardwood_satin", 2),
            ("hardwood_unfinished", 3),
        ],
    ),
    (
        "hardwood_application",
        &[("hardwood_flooring", 0), ("hardwood_furniture", 1)],
    ),
    (
        "hardwood_imperfections",
        &[
            ("hardwood_none", 0),
            ("hardwood_automatic", 0),
            ("hardwood_custom", 1),
        ],
    ),
];

/// Look up the MaterialX output integer for one property and choice identifier (section 6.2).
/// `None` when the property has no map (`plasticvinyl_bump`, `plasticvinyl_pattern`,
/// `bumpmap_Type`, `noise_Type` are identifier comparisons, not maps) or the identifier is not
/// in the map — an identifier that is not in the property's map adds no input, so the node
/// keeps its nodedef default.
#[must_use]
pub fn choice_to_integer(property: &str, identifier: &str) -> Option<i64> {
    let (_, map) = CHOICE_MAPS.iter().find(|(name, _)| *name == property)?;
    map.iter()
        .find(|entry| entry.0 == identifier)
        .map(|entry| entry.1)
}

/// Stored integer to choice identifier for `gradient_type`: the mapping is the
/// `ChoiceValue` declaration order of the appearance store's `GradientSchema.xml`
/// (§6.2), whose `Choice` default is `gradient_type_linear` (code 4). All twelve
/// declared codes are recorded: 0 is 4corner, 1 box, 2 diagonal, 3 lighting,
/// 4 linear, 5 mapped, 6 normal, 7 pong, 8 radial, 9 spiral, 10 sweep, 11 tartan.
/// Codes outside 0..=11 have no identifier. The eight identifiers the baker can
/// emit are a separate concern and are not filtered here.
#[must_use]
pub fn gradient_type_identifier(code: i64) -> Option<&'static str> {
    match code {
        0 => Some("gradient_type_4corner"),
        1 => Some("gradient_type_box"),
        2 => Some("gradient_type_diagonal"),
        3 => Some("gradient_type_lighting"),
        4 => Some("gradient_type_linear"),
        5 => Some("gradient_type_mapped"),
        6 => Some("gradient_type_normal"),
        7 => Some("gradient_type_pong"),
        8 => Some("gradient_type_radial"),
        9 => Some("gradient_type_spiral"),
        10 => Some("gradient_type_sweep"),
        11 => Some("gradient_type_tartan"),
        _ => None,
    }
}

/// The `legacy_gradient` node's `type` input (the ten shader modes, 0 Linear Horiz, 1 Linear
/// Vert, 2 Four Corners, 3 Box, 4 Diagonal, 5 Pong, 6 Radial, 7 Spiral, 8 Sweep, 9 Tartan)
/// for a stored `gradient_type` code: the mode that draws the gradient the way the
/// renderer evaluates that code. The renderer has formulas for the eight drawable codes
/// (4corner, box, diagonal, pong, radial, spiral, sweep, tartan); every other code —
/// linear (4, the default), lighting (3), mapped (5), normal (6) and any value outside
/// 0..=11 — evaluates as the plain U coordinate, a horizontal linear ramp. Linear Vert is
/// never produced.
#[must_use]
pub fn legacy_gradient_mode(code: i64) -> u8 {
    match code {
        0 => 2,  // 4corner -> Four Corners
        1 => 3,  // box -> Box
        2 => 4,  // diagonal -> Diagonal
        7 => 5,  // pong -> Pong
        8 => 6,  // radial -> Radial
        9 => 7,  // spiral -> Spiral
        10 => 8, // sweep -> Sweep
        11 => 9, // tartan -> Tartan
        _ => 0,  // linear, lighting, mapped, normal, out of range -> Linear Horiz
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn legacy_gradient_mode_follows_the_renderer() {
        let table = [
            (0, 2),
            (1, 3),
            (2, 4),
            (3, 0),
            (4, 0),
            (5, 0),
            (6, 0),
            (7, 5),
            (8, 6),
            (9, 7),
            (10, 8),
            (11, 9),
        ];
        for (code, mode) in table {
            assert_eq!(legacy_gradient_mode(code), mode, "gradient_type {code}");
        }
        // Out-of-range codes draw as the horizontal ramp too.
        for code in [-1, 12, 99, i64::MIN, i64::MAX] {
            assert_eq!(legacy_gradient_mode(code), 0, "gradient_type {code}");
        }
        // Linear Vert (1) is never produced.
        assert!((-1..=12).all(|code| legacy_gradient_mode(code) != 1));
    }

    #[test]
    fn template_classes() {
        assert_eq!(TEMPLATE_CLASSES.len(), 22);
        assert!(is_template_class("Generic"));
        assert!(!is_template_class("UnifiedBitmap"));
        assert!(TEMPLATE_ONLY_CLASSES.contains(&"PrismWood"));
    }

    #[test]
    fn choice_maps_pin_section_62() {
        assert_eq!(choice_to_integer("metal_type", "metal_zinc"), Some(7));
        // The emitted integer is not in general the position in the list.
        assert_eq!(choice_to_integer("metal_finish", "metal_brushed"), Some(1));
        assert_eq!(
            choice_to_integer("plasticvinyl_application", "plasticvinyl_matte"),
            Some(3)
        );
        assert_eq!(
            choice_to_integer("stone_application", "stone_matte"),
            Some(3)
        );
        assert_eq!(
            choice_to_integer("masonrycmu_type", "masonrycmu_cmu"),
            Some(1)
        );
        // No map for these: identifier comparisons.
        assert_eq!(
            choice_to_integer("plasticvinyl_bump", "plasticvinyl_custom"),
            None
        );
        assert_eq!(choice_to_integer("metal_type", "metal_unknown"), None);
    }

    #[test]
    fn gradient_type_identifier_matches_the_declaration() {
        // The appearance store's GradientSchema.xml declares the ChoiceValue order; the
        // Choice default is gradient_type_linear (code 4). Code 4 must not be radial (the
        // old baker-list mapping got it wrong), and codes outside 0..=11 have no identifier.
        let declared: &[(i64, &str)] = &[
            (0, "gradient_type_4corner"),
            (1, "gradient_type_box"),
            (2, "gradient_type_diagonal"),
            (3, "gradient_type_lighting"),
            (4, "gradient_type_linear"),
            (5, "gradient_type_mapped"),
            (6, "gradient_type_normal"),
            (7, "gradient_type_pong"),
            (8, "gradient_type_radial"),
            (9, "gradient_type_spiral"),
            (10, "gradient_type_sweep"),
            (11, "gradient_type_tartan"),
        ];
        for &(code, identifier) in declared {
            assert_eq!(
                gradient_type_identifier(code),
                Some(identifier),
                "code {code}"
            );
        }
        assert_eq!(gradient_type_identifier(12), None);
        assert_eq!(gradient_type_identifier(-1), None);
    }

    #[test]
    fn interior_models() {
        assert_eq!(InteriorModel::from_i64(0), InteriorModel::Opaque);
        assert_eq!(InteriorModel::from_i64(5), InteriorModel::Glazing);
        assert_eq!(InteriorModel::from_i64(4), InteriorModel::Wood);
        assert_eq!(InteriorModel::Wood.property_prefix(), "wood_");
        assert_eq!(InteriorModel::Opaque.property_prefix(), "opaque_");
    }

    #[test]
    fn placement_semantics() {
        // Section 6.4: S = scale/uv_scale, O = offset; uv' = rotate2d(uv - O, -angle) / S.
        let (u, v) = sampled_uv(2.0, 1.0, 0.5, 0.5, 2.0, 1.0, 0.0);
        assert_eq!((u, v), (0.75, 0.25));
        let (u, v) = sampled_uv(1.0, 0.0, 0.0, 0.0, 1.0, 1.0, 90.0);
        // rotate2d((1,0), -90deg) = (0, -1)... rotate by -90: (x cos + y sin, -x sin + y cos)
        assert!((u - 0.0).abs() < 1e-12 && (v + 1.0).abs() < 1e-12);
    }
}
