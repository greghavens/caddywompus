//! The material and appearance libraries the application offers, read from `cw-materials`'
//! native catalogue: the Fusion Material Library is the advanced physical store's
//! materials and the Fusion Appearance Library the advanced appearance store's appearances,
//! each with its English name, its first category and a display colour. A physical
//! material's appearance is the appearance aspect it is connected to.

use std::sync::OnceLock;

use cw_materials::store::{Record, StoreAsset, StoreValue};

/// The physical library id the Material preference stores.
pub const MATERIAL_LIBRARY: &str = "Fusion_Material_Library";
/// The appearance library id.
pub const APPEARANCE_LIBRARY: &str = "Fusion_Appearance_Library";

/// One library entry.
#[derive(Clone, Debug, PartialEq)]
pub struct Entry {
    /// The asset id (for example `PrismMaterial-018`).
    pub id: String,
    /// The English name the lists show and designs store.
    pub name: String,
    /// The category (`Metal`, `Metal/Steel`, …).
    pub category: String,
    /// The display colour (linear r, g, b).
    pub color: [f32; 3],
    /// For a physical material: its appearance's name.
    pub appearance: Option<String>,
}

/// The two libraries.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Libraries {
    /// Physical materials, in stored order.
    pub materials: Vec<Entry>,
    /// Appearances, in stored order.
    pub appearances: Vec<Entry>,
}

/// The colour properties an appearance's look is read from, most telling first.
const COLOR_PROPERTIES: [&str; 8] = [
    "opaque_albedo",
    "metal_f0",
    "layered_diffuse",
    "transparent_color",
    "glazing_transmission_color",
    "wood_early_color",
    "surface_albedo",
    "generic_diffuse",
];

fn color_of(asset: &StoreAsset) -> [f32; 3] {
    for id in COLOR_PROPERTIES {
        if let Some(StoreValue::Color(c)) = asset.property(id).and_then(|p| p.value.as_ref()) {
            #[allow(clippy::cast_possible_truncation)]
            return [c[0] as f32, c[1] as f32, c[2] as f32];
        }
    }
    [0.6, 0.6, 0.6]
}

fn first_category(asset: &StoreAsset) -> String {
    asset
        .categories
        .iter()
        .find(|c| *c != "Default" && !c.ends_with("material"))
        .cloned()
        .unwrap_or_default()
}

fn read() -> Libraries {
    let Ok(native) = cw_materials::native::native_catalog() else {
        return Libraries::default();
    };
    let mut out = Libraries::default();
    let assets = |name: &str| -> Vec<&StoreAsset> {
        native
            .store(name)
            .map(|s| {
                s.store
                    .records
                    .iter()
                    .filter_map(|r| match r {
                        Record::Asset(a) => Some(a),
                        _ => None,
                    })
                    .collect()
            })
            .unwrap_or_default()
    };
    let english = |store: &str, ui: &str| -> Option<String> {
        native
            .store(store)
            .and_then(|s| s.localization("eng"))
            .and_then(|l| l.get(ui))
            .map(str::to_owned)
    };
    for a in assets("advancedappearance") {
        if a.hidden != 0 || !a.base_schema.starts_with("Prism") || a.id.contains('_') {
            continue;
        }
        let Some(name) = english("advancedappearance", &a.ui_name) else {
            continue;
        };
        out.appearances.push(Entry {
            id: a.id.clone(),
            name,
            category: first_category(a),
            color: color_of(a),
            appearance: None,
        });
    }
    let physical = assets("advancedphysical");
    for a in &physical {
        if a.hidden != 0 || a.base_schema != "PhysMatSchema" {
            continue;
        }
        let Some(name) = english("advancedphysical", &a.ui_name) else {
            continue;
        };
        let look = a
            .property("physmat_aspects")
            .and_then(|p| p.connection.as_ref())
            .and_then(|c| {
                c.assets.iter().find_map(|id| {
                    physical
                        .iter()
                        .find(|x| &x.id == id && x.base_schema.starts_with("Prism"))
                })
            });
        out.materials.push(Entry {
            id: a.id.clone(),
            name,
            category: first_category(a),
            color: look.map_or([0.6, 0.6, 0.6], |l| color_of(l)),
            appearance: look.and_then(|l| english("advancedphysical", &l.ui_name)),
        });
    }
    out
}

/// The libraries, read once.
#[must_use]
pub fn libraries() -> &'static Libraries {
    static LIBS: OnceLock<Libraries> = OnceLock::new();
    LIBS.get_or_init(read)
}

/// The categories of `entries`, in first-seen order.
#[must_use]
pub fn categories(entries: &[Entry]) -> Vec<&str> {
    let mut out: Vec<&str> = Vec::new();
    for e in entries {
        if !out.contains(&e.category.as_str()) {
            out.push(&e.category);
        }
    }
    out
}

impl Libraries {
    /// The physical material named `name`.
    #[must_use]
    pub fn material(&self, name: &str) -> Option<&Entry> {
        self.materials.iter().find(|e| e.name == name)
    }

    /// The appearance named `name`, from either library.
    #[must_use]
    pub fn appearance(&self, name: &str) -> Option<&Entry> {
        self.appearances.iter().find(|e| e.name == name)
    }

    /// The display colour of a body with this material and appearance override.
    #[must_use]
    pub fn body_color(&self, material: &str, appearance: Option<&str>) -> Option<[f32; 3]> {
        if let Some(a) = appearance.and_then(|a| self.appearance(a)) {
            return Some(a.color);
        }
        let m = self.material(material)?;
        if let Some(a) = m.appearance.as_deref().and_then(|a| self.appearance(a)) {
            return Some(a.color);
        }
        Some(m.color)
    }
}

/// Linear RGB and straight alpha for a recipe's eight-digit sRGB appearance.
pub(crate) fn recipe_color(name: &str) -> Option<([f32; 3], u8)> {
    let hex = name.strip_prefix('#')?;
    if hex.len() != 8 || !hex.bytes().all(|v| v.is_ascii_hexdigit()) {
        return None;
    }
    let [r, g, b, a] = u32::from_str_radix(hex, 16).ok()?.to_be_bytes();
    Some((
        [r, g, b].map(cw_render::render::trace::material::srgb_decode),
        a,
    ))
}
