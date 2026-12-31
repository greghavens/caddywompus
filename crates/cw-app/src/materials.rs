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

/// Convert the assigned isotropic material from catalogue units to kg, cm and s.
pub(crate) fn simulation_material(name: &str) -> Option<cw_simulation::Material> {
    let meta = libraries().material(name)?;
    let catalog = cw_materials::native::native_catalog().ok()?;
    let store = &catalog.store("advancedphysical")?.store;
    let links = &store
        .asset(&meta.id)?
        .property("physmat_aspects")?
        .connection
        .as_ref()?
        .assets;
    let physical = links
        .iter()
        .filter_map(|id| store.asset(id))
        .find(|a| a.property("structural_Density").is_some())?;
    let read = |key, code| match physical.property(key)?.value.as_ref()? {
        StoreValue::Measured { unit, value } if *unit == code => Some(*value),
        StoreValue::Number(v) if code == 4097 => Some(*v),
        _ => None,
    };
    let mut m = cw_simulation::Material::new(
        meta.name.clone(),
        meta.category.clone(),
        read("structural_Density", 69633)? * 1e-6,
        read("structural_Young_modulus", 135176)? * 10.,
        read("structural_Minimum_yield_stress", 135176).unwrap_or(0.) * 10.,
        read("structural_Minimum_tensile_strength", 135176).unwrap_or(0.) * 10.,
    );
    if let Some(v) = read("structural_Poisson_ratio", 4097) {
        m = m.with_poisson_ratio(v);
    }
    if let Some(k) = read("structural_Thermal_conductivity", 282625) {
        m = m.with_thermal_conductivity(k * 100.);
    }
    if let Some(v) = read("structural_Thermal_expansion_coefficient", 274435) {
        m = m.with_thermal_expansion(v * 1e-6);
    }
    if let Some(c) = read("structural_Specific_heat", 286721) {
        m = m.with_specific_heat(c * 1e7);
    }
    m.is_valid_for_simulation().then_some(m)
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

/// Linear RGB and straight alpha of an appearance that is a plain sRGB colour: a recipe's
/// eight digits, or an imported body's `Opaque(red,green,blue)`.
pub(crate) fn recipe_color(name: &str) -> Option<([f32; 3], u8)> {
    if let Some(list) = name
        .strip_prefix("Opaque(")
        .and_then(|n| n.strip_suffix(')'))
    {
        let parts: Vec<u8> = list
            .split(',')
            .map(str::parse)
            .collect::<Result<_, _>>()
            .ok()?;
        let rgb: [u8; 3] = parts.try_into().ok()?;
        return Some((
            rgb.map(cw_render::render::trace::material::srgb_decode),
            255,
        ));
    }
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
