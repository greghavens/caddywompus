//! The native libraries of the Materials API, built from the embedded native catalogue
//! ([`crate::native`]): the material and appearance libraries (content stores
//! `advancedphysical` and `advancedappearance`), the two base stores (opened, never listed)
//! and the additive and nonlinear libraries (library packages).
//!
//! Asset conversion:
//!
//! - assets of type `physicalmaterial` are materials and `materialappearance` assets are
//!   appearances; both are listed. Other assets are reached only through links: a material's
//!   `physmat_aspects` connections give its appearance and its Structural, Thermal and
//!   Fatigue parts (in that order); connections of other properties give texture assets;
//! - the name is the stored UI name translated through the language's table; the
//!   description is the stored text; keywords and categories are the stored lists, in stored
//!   order;
//! - the schema is the stored schema name without its `Schema` suffix;
//! - properties are every declaration of the schema chain except the header fields, in byte
//!   order of their ids, with the stored value, or the declared default for a property that
//!   is not stored (read-only ones); `AssetLibID`, `Uuid`, `Vector3`, `ui`,
//!   `implementation` and non-texture `Reference` declarations are of the hidden kind;
//! - a stored unit code is named by the unit engine ([`cw_units::material`]).

use std::collections::BTreeMap;

use super::asset::{
    ApiAsset, ApiProperty, Aspect, AssetKind, Choice, Connection, PropKind, PropValue,
};
use super::library::{LibraryContent, MaterialLibraries, ids};
use super::wide::Wide;
use crate::error::Result;
use crate::libpackage::PackageAsset;
use crate::localization::Localization;
use crate::native::{NativeCatalog, NativePackage, NativeStore};
use crate::store::{
    HEADER_FIELDS, Record, Schema, SchemaProperty, StoreAsset, StoreProperty, StoreValue, UNSTORED,
    chain_properties,
};

/// The product name used in the native library names.
pub const PRODUCT: &str = "caddywompus";

/// The English display names of the listed native libraries.
pub mod names {
    /// The physical material library.
    pub const MATERIAL: &str = "caddywompus Material Library";
    /// The appearance library.
    pub const APPEARANCE: &str = "caddywompus Appearance Library";
    /// The additive manufacturing material library.
    pub const ADDITIVE: &str = "caddywompus Additive Material Library";
    /// The nonlinear material library.
    pub const NONLINEAR: &str = "caddywompus Nonlinear Material Library";
    /// The per-user private visual library.
    pub const PRIVATE_VISUAL: &str = "Private Visual Library";
}

/// The stores and packages behind the native libraries: (source name, library id, display
/// name, hidden).
pub const NATIVE_SOURCES: [(&str, &str, &str, bool); 7] = [
    ("advancedphysical", ids::MATERIAL, names::MATERIAL, false),
    (
        "advancedappearance",
        ids::APPEARANCE,
        names::APPEARANCE,
        false,
    ),
    ("physical", ids::BASE_PHYSICAL, "physical", true),
    ("appearance", ids::BASE_APPEARANCE, "appearance", true),
    ("Additive", ids::ADDITIVE, names::ADDITIVE, false),
    (
        "Nonlinear Material Library",
        ids::NONLINEAR,
        names::NONLINEAR,
        false,
    ),
    ("private", ids::PRIVATE_VISUAL, names::PRIVATE_VISUAL, false),
];

/// One asset ready for conversion: its schema, stored header and properties.
struct Source<'a> {
    id: &'a str,
    schema: &'a str,
    ui_name: &'a str,
    description: &'a str,
    keywords: &'a [String],
    categories: &'a [String],
    version_guid: &'a str,
    properties: Vec<&'a StoreProperty>,
    thumbnail: Option<&'a [u8]>,
    thumbnail_paths: &'a [String],
    hidden: bool,
}

struct Converter<'a> {
    library_id: &'a str,
    schemas: &'a BTreeMap<String, Schema>,
    assets: BTreeMap<&'a str, Source<'a>>,
    types: BTreeMap<&'a str, String>,
    language: Option<&'a Localization>,
}

pub(crate) fn schema_type(schemas: &BTreeMap<String, Schema>, name: &str) -> String {
    let mut next = Some(name.to_owned());
    while let Some(n) = next.take() {
        let Some(s) = schemas.get(&n) else { break };
        let root = crate::xmlmini::parse_document(&s.source).ok();
        if let Some(t) = root
            .as_ref()
            .and_then(|r| r.children_named("type").next())
            .and_then(|t| t.attr("val"))
            .filter(|t| !t.is_empty())
        {
            return t.to_owned();
        }
        next.clone_from(&s.base);
    }
    String::new()
}

fn parse_f64(s: &str) -> f64 {
    s.trim().parse().unwrap_or(0.0)
}

fn unit_name(code: u32) -> Option<String> {
    cw_units::material::unit(code).map(|u| u.global_name().to_owned())
}

fn choices(p: &SchemaProperty, language: Option<&Localization>) -> Vec<Choice> {
    p.children
        .iter()
        .filter(|c| c.name == "ChoiceValue")
        .map(|c| {
            let label = c.attr("label").unwrap_or("");
            Choice {
                identifier: c.attr("id").unwrap_or("").to_owned(),
                label: language.map_or(label, |l| l.translate(label)).to_owned(),
                stored: c.attr("val").map_or(0, |v| v.trim().parse().unwrap_or(0)),
            }
        })
        .collect()
}

fn kind_of(p: &SchemaProperty) -> PropKind {
    if p.id == "AssetLibID" {
        return PropKind::Hidden;
    }
    match p.kind.as_str() {
        "String" => PropKind::String,
        "URL" | "TextureURI" => PropKind::Filename,
        "Boolean" => PropKind::Boolean,
        "Integer" => PropKind::Integer,
        "Float" | "Distance" => PropKind::Float,
        "Color" => PropKind::Color,
        "Choice" => PropKind::Choice,
        "Reference" if p.attr("type") == Some("texture") => PropKind::Texture,
        _ => PropKind::Hidden,
    }
}

fn default_value(p: &SchemaProperty, choices: &[Choice]) -> PropValue {
    let val = p.attr("val").unwrap_or("");
    match p.kind.as_str() {
        "String" | "URL" | "TextureURI" | "Uuid" | "ui" | "implementation" => {
            PropValue::Str(val.to_owned())
        }
        "Boolean" => PropValue::Bool(val == "true"),
        "Integer" => PropValue::Ints(vec![val.trim().parse().unwrap_or(0)]),
        "Float" | "Distance" => PropValue::Floats(vec![parse_f64(val)]),
        "Color" => PropValue::Colors(vec![[
            parse_f64(p.attr("valR").unwrap_or("0")),
            parse_f64(p.attr("valG").unwrap_or("0")),
            parse_f64(p.attr("valB").unwrap_or("0")),
            parse_f64(p.attr("valA").unwrap_or("1")),
        ]]),
        "Choice" => PropValue::Choice(
            choices
                .iter()
                .find(|c| c.identifier == val)
                .map_or(0, |c| c.stored),
        ),
        _ => PropValue::None,
    }
}

fn stored_value(v: &StoreValue, kind: PropKind) -> (PropValue, Option<String>) {
    fn flat(v: &StoreValue, out: &mut Vec<StoreValue>) {
        match v {
            StoreValue::Multi(l) => l.iter().for_each(|x| flat(x, out)),
            x => out.push(x.clone()),
        }
    }
    let mut items = Vec::new();
    flat(v, &mut items);
    let mut unit = None;
    let mut floats = Vec::new();
    let mut ints = Vec::new();
    let mut colors = Vec::new();
    let mut vectors = Vec::new();
    let mut text = None;
    let mut boolean = None;
    for x in &items {
        match x {
            StoreValue::Text(s) => {
                text.get_or_insert_with(|| s.clone());
            }
            StoreValue::TextList(l) | StoreValue::PackageTexture(l) => {
                text.get_or_insert_with(|| l.first().cloned().unwrap_or_default());
            }
            StoreValue::Int(i) => ints.push(i64::from(*i)),
            StoreValue::Bool(b) => {
                boolean.get_or_insert(*b != 0);
            }
            StoreValue::Number(f) => floats.push(*f),
            StoreValue::Measured { unit: u, value } => {
                if unit.is_none() {
                    unit = unit_name(*u);
                }
                floats.push(*value);
            }
            StoreValue::Color(c) => colors.push(*c),
            StoreValue::Vector(v) => vectors.push(*v),
            StoreValue::Multi(_) => {}
        }
    }
    let value = match kind {
        PropKind::String | PropKind::Filename => PropValue::Str(text.unwrap_or_default()),
        PropKind::Boolean => PropValue::Bool(boolean.unwrap_or(false)),
        PropKind::Integer => PropValue::Ints(ints),
        PropKind::Choice => PropValue::Choice(ints.first().copied().unwrap_or(0)),
        PropKind::Float => PropValue::Floats(floats),
        PropKind::Color => PropValue::Colors(colors),
        PropKind::Texture | PropKind::Hidden => match text {
            Some(t) => PropValue::Str(t),
            None if !vectors.is_empty() => PropValue::Vectors(vectors),
            None => PropValue::None,
        },
    };
    (value, unit)
}

fn limits(p: &SchemaProperty) -> (Option<(f64, f64)>, bool) {
    let Some(b) = p.children.iter().find(|c| c.name == "Bounds") else {
        return (None, false);
    };
    let percentage = b.attr("percentage") == Some("true");
    let min = b.attr("minimum").map(parse_f64);
    let max = b.attr("maximum").map(parse_f64);
    if min.is_none() && max.is_none() {
        return (None, percentage);
    }
    (
        Some((
            min.unwrap_or(f64::NEG_INFINITY),
            max.unwrap_or(f64::INFINITY),
        )),
        percentage,
    )
}

impl<'a> Converter<'a> {
    fn translate(&self, text: &'a str) -> &'a str {
        match self.language {
            Some(l) => l.translate(text),
            None => text,
        }
    }

    fn convert(&self, id: &str, kind: AssetKind, depth: usize) -> Option<ApiAsset> {
        let src = self.assets.get(id)?;
        let mut a = ApiAsset::new(
            kind,
            src.schema.strip_suffix("Schema").unwrap_or(src.schema),
            src.id,
            "",
        );
        a.name = Wide::from(self.translate(src.ui_name));
        a.description = src.description.to_owned();
        a.keywords = src.keywords.to_vec();
        a.categories = src.categories.to_vec();
        a.version_guid = src.version_guid.to_owned();
        a.library_id = self.library_id.to_owned();
        a.thumbnail = src.thumbnail.map(<[u8]>::to_vec);
        a.thumbnail_paths = src.thumbnail_paths.to_vec();
        a.hidden = src.hidden;
        let stored: BTreeMap<&str, &StoreProperty> =
            src.properties.iter().map(|p| (p.id.as_str(), *p)).collect();
        let decls = chain_properties(self.schemas, src.schema).unwrap_or_default();
        let mut aspects = Vec::new();
        for p in decls {
            if HEADER_FIELDS.contains(&p.id.as_str()) || UNSTORED.contains(&p.id.as_str()) {
                continue;
            }
            let pkind = kind_of(p);
            let choices = choices(p, self.language);
            let (value, unit) = match stored.get(p.id.as_str()).and_then(|s| s.value.as_ref()) {
                Some(v) => stored_value(v, pkind),
                None => (default_value(p, &choices), None),
            };
            let unit = unit.or_else(|| p.attr("unit").map(str::to_owned));
            match (p.id.as_str(), &value) {
                ("version", PropValue::Ints(v)) => {
                    a.version = v.first().and_then(|x| u32::try_from(*x).ok()).unwrap_or(1);
                }
                ("revision", PropValue::Ints(v)) => {
                    a.revision = v.first().and_then(|x| u32::try_from(*x).ok()).unwrap_or(1);
                }
                _ => {}
            }
            let connection = if p.allows_connections() {
                let c = stored
                    .get(p.id.as_str())
                    .and_then(|s| s.connection.as_ref());
                let names: &[String] = c.map_or(&[], |c| c.assets.as_slice());
                if p.id == "physmat_aspects" {
                    aspects.extend(names.iter().cloned());
                    None
                } else {
                    let assets = if depth < 8 {
                        names
                            .iter()
                            .filter_map(|n| self.convert(n, AssetKind::Texture, depth + 1))
                            .collect()
                    } else {
                        Vec::new()
                    };
                    Some(Connection {
                        enabled: c.is_some_and(|c| c.enabled != 0),
                        assets,
                    })
                }
            } else {
                None
            };
            let (limits, percentage) = limits(p);
            let label = p.attr("label").unwrap_or(&p.id);
            a.properties.push(ApiProperty {
                id: p.id.clone(),
                label: self.translate(label).to_owned(),
                kind: pkind,
                value,
                unit,
                public: p.attr("public") != Some("false"),
                read_only: p.is_read_only(),
                limits,
                percentage,
                choices,
                connection,
            });
        }
        if kind == AssetKind::Material && depth < 8 {
            let typed = |t: &str| {
                aspects
                    .iter()
                    .filter(|n| self.types.get(n.as_str()).is_some_and(|x| x == t))
                    .collect::<Vec<_>>()
            };
            let mut used: Vec<(&String, Aspect)> = Vec::new();
            if let Some(n) = typed("materialappearance").first() {
                a.appearance = self
                    .convert(n, AssetKind::Appearance, depth + 1)
                    .map(Box::new);
                if a.appearance.is_some() {
                    used.push((n, Aspect::Appearance));
                }
            }
            for t in ["Structural", "Thermal", "Fatigue"] {
                if let Some(n) = typed(t).first()
                    && let Some(part) = self.convert(n, AssetKind::Material, depth + 1)
                {
                    used.push((n, Aspect::Part(a.parts.len())));
                    a.parts.push(part);
                }
            }
            // The links in their stored order; the rest are kept as other aspects.
            let mut order = Vec::new();
            for n in &aspects {
                if let Some((_, x)) = used.iter().find(|(u, _)| std::ptr::eq(*u, n)) {
                    order.push(*x);
                } else if let Some(o) = self.convert(n, AssetKind::Material, depth + 1) {
                    order.push(Aspect::Other(a.other_aspects.len()));
                    a.other_aspects.push(o);
                }
            }
            a.aspects = order;
        }
        Some(a)
    }

    fn content(&self, order: &[&'a str], display_name: &str) -> LibraryContent {
        let assets = order
            .iter()
            .filter_map(|id| {
                let kind = match self.types.get(id).map(String::as_str) {
                    Some("physicalmaterial") => AssetKind::Material,
                    Some("materialappearance") => AssetKind::Appearance,
                    _ => return None,
                };
                self.convert(id, kind, 0)
            })
            .collect();
        LibraryContent {
            id: self.library_id.to_owned(),
            display_name: display_name.to_owned(),
            assets,
        }
    }
}

fn store_source(a: &StoreAsset) -> Source<'_> {
    Source {
        id: &a.id,
        schema: &a.base_schema,
        ui_name: &a.ui_name,
        description: &a.description,
        keywords: &a.keywords,
        categories: &a.categories,
        version_guid: &a.version_guid,
        properties: a.properties.iter().collect(),
        thumbnail: None,
        thumbnail_paths: &a.thumbnails,
        hidden: a.hidden != 0,
    }
}

fn text_of<'a>(a: &'a PackageAsset, id: &str) -> &'a str {
    a.text(id).unwrap_or("")
}

fn list_of<'a>(a: &'a PackageAsset, id: &str) -> &'a [String] {
    match a.property(id).and_then(|p| p.value.as_ref()) {
        Some(StoreValue::Multi(l)) if l.is_empty() => &[],
        Some(StoreValue::TextList(l)) => l,
        _ => &[],
    }
}

fn with_store<R>(
    store: &NativeStore,
    library_id: &str,
    language: &str,
    f: impl FnOnce(&Converter<'_>, &[&str]) -> R,
) -> R {
    let schemas: BTreeMap<String, Schema> = store
        .store
        .schemas()
        .map(|s| (s.uid.clone(), s.clone()))
        .collect();
    let mut assets = BTreeMap::new();
    let mut types = BTreeMap::new();
    let mut order = Vec::new();
    for r in &store.store.records {
        if let Record::Asset(a) = r {
            types.insert(a.id.as_str(), schema_type(&schemas, &a.base_schema));
            assets.insert(a.id.as_str(), store_source(a));
            order.push(a.id.as_str());
        }
    }
    let c = Converter {
        library_id,
        schemas: &schemas,
        assets,
        types,
        language: store.localization(language),
    };
    f(&c, &order)
}

/// Build the content of one content store.
#[must_use]
pub fn store_content(
    store: &NativeStore,
    library_id: &str,
    display_name: &str,
    language: &str,
) -> LibraryContent {
    with_store(store, library_id, language, |c, order| {
        c.content(order, display_name)
    })
}

/// One asset of a content store, converted as a texture: used for the image-texture
/// templates (`UnifiedBitmap`, `BumpMap`) new textures are copied from. `None` when the
/// store has no asset with that id.
#[must_use]
pub fn store_texture(
    store: &NativeStore,
    library_id: &str,
    language: &str,
    id: &str,
) -> Option<ApiAsset> {
    with_store(store, library_id, language, |c, _| {
        c.convert(id, AssetKind::Texture, 0)
    })
}

/// Build the content of one library package.
#[must_use]
pub fn package_content(pkg: &NativePackage, display_name: &str) -> LibraryContent {
    let lib = &pkg.library;
    // Keywords, categories and thumbnails are multi-valued text: gather them per asset so
    // the borrowed lists outlive the sources.
    let lists: Vec<[Vec<String>; 3]> = lib
        .assets
        .iter()
        .map(|a| {
            ["keyword", "category", "thumbnail"].map(|k| {
                match a.property(k).and_then(|p| p.value.as_ref()) {
                    Some(StoreValue::Multi(l)) => l
                        .iter()
                        .filter_map(|x| match x {
                            StoreValue::Text(s) => Some(s.clone()),
                            _ => None,
                        })
                        .collect(),
                    _ => list_of(a, k).to_vec(),
                }
            })
        })
        .collect();
    let mut assets = BTreeMap::new();
    let mut types = BTreeMap::new();
    let mut order = Vec::new();
    for (a, l) in lib.assets.iter().zip(&lists) {
        let thumb_prefix = format!("{}/thumbnail/0/", a.entry.id);
        let thumbnail = pkg
            .resources
            .iter()
            .find(|(n, _)| n.starts_with(&thumb_prefix))
            .map(|(_, d)| d.as_slice());
        types.insert(a.entry.id.as_str(), a.entry.kind.clone());
        assets.insert(
            a.entry.id.as_str(),
            Source {
                id: &a.entry.id,
                schema: &a.entry.schema,
                ui_name: text_of(a, "UIName"),
                description: text_of(a, "description"),
                keywords: &l[0],
                categories: &l[1],
                version_guid: text_of(a, "VersionGUID"),
                properties: a.instance.iter().collect(),
                thumbnail,
                thumbnail_paths: &l[2],
                hidden: matches!(
                    a.property("Hidden").and_then(|p| p.value.as_ref()),
                    Some(StoreValue::Bool(b)) if *b != 0
                ),
            },
        );
        order.push(a.entry.id.as_str());
    }
    let c = Converter {
        library_id: &lib.library_id,
        schemas: &lib.schemas,
        assets,
        types,
        language: None,
    };
    c.content(&order, display_name)
}

/// Open every native library of the catalogue into `libraries`, in [`NATIVE_SOURCES`]
/// order. `language` is the localisation code (`eng` for English).
pub fn add_native_libraries(
    libraries: &mut MaterialLibraries,
    catalog: &NativeCatalog,
    language: &str,
) {
    for (source, id, name, hidden) in NATIVE_SOURCES {
        let content = if let Some(s) = catalog.store(source) {
            store_content(s, id, name, language)
        } else if let Some(p) = catalog.package(source) {
            package_content(p, name)
        } else {
            continue;
        };
        libraries.add_native(content, None, hidden);
    }
}

/// The native libraries of the embedded catalogue.
///
/// # Errors
/// The embedded catalogue is malformed (a build defect).
pub fn native_libraries(language: &str) -> Result<MaterialLibraries> {
    let catalog = crate::native::native_catalog()?;
    let mut libraries = MaterialLibraries::new();
    add_native_libraries(&mut libraries, &catalog, language);
    Ok(libraries)
}

/// A Materials API state on the native libraries of the embedded catalogue, with the
/// starter appearances chosen from the appearance library's assets.
///
/// # Errors
/// The embedded catalogue is malformed (a build defect).
pub fn native_api(
    design: super::design::DesignMaterials,
    favorites: Box<dyn super::context::FavoritesStore>,
    language: &str,
) -> Result<super::context::MaterialsApi> {
    let catalog = crate::native::native_catalog()?;
    let mut libraries = MaterialLibraries::new();
    add_native_libraries(&mut libraries, &catalog, language);
    let starters: Vec<ApiAsset> = libraries
        .assets(ids::APPEARANCE, AssetKind::Appearance)
        .into_iter()
        .cloned()
        .collect();
    let mut api = super::context::MaterialsApi::new(libraries, design, favorites);
    api.starter_store = starters;
    // New image textures copy the appearance store's own `UnifiedBitmap` and `BumpMap`
    // assets.
    if let Some(s) = catalog.store("advancedappearance") {
        api.templates = super::appearance::TextureTemplates {
            bitmap: store_texture(s, ids::APPEARANCE, language, "UnifiedBitmap"),
            bump: store_texture(s, ids::APPEARANCE, language, "BumpMap"),
        };
    }
    Ok(api)
}
