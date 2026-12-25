//! Appearance to MaterialX conversion (materials-and-appearances.md §13).
//!
//! [`MaterialXConverter::translate`] turns one appearance asset into a MaterialX document:
//! a surface shader node of the node library (the `cw:` Prism nodes, or a `legacy_*` node for
//! the legacy classes), wrapped in a `surfacematerial` named from the asset. Connected
//! properties become texture nodes (`cw:bitmap`, `cw:height_map`, `cw:normal_map`) in a node
//! graph whose outputs feed the shader. Texture image files are listed so the caller can copy
//! them next to the written `.mtlx`.
//!
//! The dispatch is by schema (the asset class, compared case-insensitively): the five Prism
//! classes, `Generic`, the thirteen legacy classes, and the two texture classes; procedural
//! texture classes are recognised but carry no image of their own here. Legacy choice
//! properties are mapped through the choice maps of [`crate::schema`]; an identifier missing
//! from a map leaves the input at its nodedef default.

use std::sync::OnceLock;

use super::document::{Document, ElemId, create_valid_name};
use super::library;
use super::value::format_float;
use super::{MtlxError, Result};
use crate::model::{Asset, Property, ValueType};
use crate::schema::choice_to_integer;

/// The converter options and their defaults.
#[derive(Debug, Clone, PartialEq)]
pub struct ConverterOptions {
    /// The directory the document and its textures are written to (empty: the temporary
    /// directory).
    pub output_directory: String,
    /// The side length in pixels of baked procedural images.
    pub bake_resolution: u64,
    /// Reserved flags (0).
    pub flags: u32,
    /// Add a look assigning the material to all geometry (`material_assign_default`).
    pub assign_look: bool,
    /// The distance unit index of texture placement values (§13.6 table; 2 = millimeter).
    pub texture_unit: i32,
    /// The distance unit index of baked placement values (2 = millimeter).
    pub bake_unit: i32,
    /// The output mode. [`MaterialXConverter::translate`] builds the node-library shader
    /// nodes, the output the USD export writes; [`super::stdsurf::translate`] builds the
    /// `standard_surface` output.
    pub reserved: i32,
    /// The colour mode of the `standard_surface` output: 1 and 2 linearise untextured
    /// colours (exponent 2.2 and 2.4) and, like any other value but 3 and 4, mark colours
    /// `lin_rec709`; 3 marks them `g22_rec709`, 4 `rec709_display`.
    pub colour_mode: i32,
    /// The roughness mode of the `standard_surface` output: 2 takes `1 - glossiness`, any
    /// other value the glossiness table.
    pub roughness_mode: i32,
}

impl Default for ConverterOptions {
    fn default() -> Self {
        Self {
            output_directory: String::new(),
            bake_resolution: 1024,
            flags: 0,
            assign_look: false,
            texture_unit: 2,
            bake_unit: 2,
            reserved: 0,
            colour_mode: 2,
            roughness_mode: 2,
        }
    }
}

/// The distance unit names by index (0 nanometer … 9 mile); any other index is the
/// centimetre.
#[must_use]
pub fn distance_unit(index: i32) -> &'static str {
    match index {
        0 => "nanometer",
        1 => "micron",
        2 => "millimeter",
        3 => "centimeter",
        4 => "inch",
        5 => "foot",
        6 => "yard",
        7 => "meter",
        8 => "kilometer",
        9 => "mile",
        _ => "centimeter",
    }
}

/// The distance unit index of a library unit token.
#[must_use]
pub fn distance_unit_index(token: &str) -> Option<i32> {
    match token {
        "nanometer" => Some(0),
        "micron" => Some(1),
        "millimeter" | "mm" => Some(2),
        "centimeter" | "cm" => Some(3),
        "inch" | "in" => Some(4),
        "foot" | "ft" => Some(5),
        "yard" | "yd" => Some(6),
        "meter" | "m" => Some(7),
        "kilometer" | "km" => Some(8),
        "mile" | "mi" => Some(9),
        _ => None,
    }
}

/// The colour space a texture asset's version string names: `srgb_texture` for
/// `colorspace_sRGB_gamma24`, `lin_rec709` for `colorspace_linear`, `None` otherwise
/// (`colorspace_not_specified`).
#[must_use]
pub fn texture_colorspace(version: &str) -> Option<&'static str> {
    if version.contains("colorspace_sRGB_gamma24") {
        Some("srgb_texture")
    } else if version.contains("colorspace_linear") {
        Some("lin_rec709")
    } else {
        None
    }
}

/// How the converter handles a schema.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SchemaKind {
    /// A Prism class, converted to the `cw:` node of that name.
    Prism(&'static str),
    /// `Generic` and the legacy classes, converted to their `legacy_*` node.
    Legacy(&'static str),
    /// A texture class (bitmap or bump map).
    Texture,
    /// A procedural texture class.
    Procedural,
}

/// The schemas the converter handles (compared case-insensitively, with or without the
/// `Schema` suffix); `None` is an unhandled schema.
#[must_use]
pub fn schema_kind(class: &str) -> Option<SchemaKind> {
    let c = class.strip_suffix("Schema").unwrap_or(class);
    let lower = c.to_ascii_lowercase();
    Some(match lower.as_str() {
        "prismmetal" => SchemaKind::Prism("cw:metal"),
        "prismopaque" => SchemaKind::Prism("cw:opaque"),
        "prismtransparent" => SchemaKind::Prism("cw:transparent"),
        "prismlayered" => SchemaKind::Prism("cw:layered"),
        "prismglazing" => SchemaKind::Prism("cw:glazing"),
        "generic" => SchemaKind::Legacy("legacy_generic"),
        "ceramic" => SchemaKind::Legacy("legacy_ceramic"),
        "concrete" => SchemaKind::Legacy("legacy_concrete"),
        "glazing" => SchemaKind::Legacy("legacy_glazing"),
        "hardwood" => SchemaKind::Legacy("legacy_hardwood"),
        "masonrycmu" => SchemaKind::Legacy("legacy_masonry"),
        "metal" => SchemaKind::Legacy("legacy_metal"),
        "metallicpaint" => SchemaKind::Legacy("legacy_metallicpaint"),
        "mirror" => SchemaKind::Legacy("legacy_mirror"),
        "plasticvinyl" => SchemaKind::Legacy("legacy_plastic"),
        "solidglass" => SchemaKind::Legacy("legacy_glass"),
        "stone" => SchemaKind::Legacy("legacy_stone"),
        "wallpaint" => SchemaKind::Legacy("legacy_wallpaint"),
        "water" => SchemaKind::Legacy("legacy_water"),
        "unifiedbitmap" | "bumpmap" => SchemaKind::Texture,
        "checker" | "gradient" | "marble" | "noise" | "speckle" | "tile" | "wave" | "wood" => {
            SchemaKind::Procedural
        }
        _ => return None,
    })
}

/// The Prism lobe properties each `cw:` node takes, with their MaterialX types, in the order
/// the converter writes them.
fn prism_inputs(node: &str) -> &'static [(&'static str, &'static str)] {
    const SURFACE: [(&str, &str); 6] = [
        ("surface_albedo", "color3"),
        ("surface_roughness", "float"),
        ("surface_anisotropy", "float"),
        ("surface_rotation", "float"),
        ("surface_normal", "vector3"),
        ("surface_cutout", "color3"),
    ];
    match node {
        "cw:metal" => &[
            ("metal_f0", "color3"),
            SURFACE[0],
            SURFACE[1],
            SURFACE[2],
            SURFACE[3],
            SURFACE[4],
            SURFACE[5],
        ],
        "cw:opaque" => &[
            SURFACE[4],
            SURFACE[5],
            SURFACE[0],
            ("opaque_albedo", "color3"),
            SURFACE[1],
            SURFACE[2],
            SURFACE[3],
            ("opaque_f0", "float"),
            ("opaque_translucency", "boolean"),
            ("opaque_mfp_modifier", "color3"),
            ("opaque_mfp", "float"),
            ("opaque_emission", "boolean"),
            ("opaque_luminance", "float"),
            ("opaque_luminance_modifier", "color3"),
        ],
        "cw:transparent" => &[
            SURFACE[0],
            SURFACE[1],
            SURFACE[2],
            SURFACE[3],
            SURFACE[4],
            SURFACE[5],
            ("transparent_ior", "float"),
            ("transparent_color", "color3"),
            ("transparent_distance", "float"),
        ],
        "cw:layered" => &[
            SURFACE[0],
            SURFACE[1],
            SURFACE[2],
            SURFACE[3],
            SURFACE[4],
            SURFACE[5],
            ("layered_f0", "float"),
            ("layered_roughness", "float"),
            ("layered_anisotropy", "float"),
            ("layered_rotation", "float"),
            ("layered_diffuse", "color3"),
            ("layered_bottom_f0", "color3"),
            ("layered_fraction", "float"),
            ("layered_fraction_invert", "boolean"),
            ("layered_normal", "vector3"),
        ],
        "cw:glazing" => &[
            SURFACE[0],
            SURFACE[1],
            SURFACE[2],
            SURFACE[3],
            SURFACE[4],
            SURFACE[5],
            ("glazing_transmission_color", "color3"),
            ("glazing_transmission_roughness", "float"),
            ("glazing_f0", "color3"),
            ("glazing_backface_culling", "boolean"),
        ],
        _ => &[],
    }
}

/// The Prism colour properties whose values are display-referred when their colour space
/// choice names neither space.
const DISPLAY_COLORS: [&str; 9] = [
    "surface_albedo",
    "opaque_albedo",
    "opaque_luminance_modifier",
    "metal_f0",
    "transparent_color",
    "layered_bottom_f0",
    "layered_diffuse",
    "glazing_transmission_color",
    "glazing_f0",
];

/// The colour space of a colour value: from the property's `<id>_colorspace` choice, else
/// `rec709_display` for the display-referred colour properties and `lin_rec709` for the
/// cutout and scattering colours.
fn value_colorspace(asset: &Asset, id: &str) -> Option<&'static str> {
    let choice = plain(asset, &format!("{id}_colorspace")).map(|p| p.value.as_str());
    match choice {
        Some(c) if c.contains("colorspace_sRGB_gamma24") => Some("rec709_display"),
        Some(c) if c.contains("colorspace_linear") => Some("lin_rec709"),
        _ if DISPLAY_COLORS.contains(&id) => Some("rec709_display"),
        _ if matches!(id, "surface_cutout" | "opaque_mfp_modifier") => Some("lin_rec709"),
        _ => None,
    }
}

/// The UI name of a material: the asset's `UIName` (its English name) or its name, keeping
/// only ASCII letters and digits.
fn ui_name(asset: &Asset) -> String {
    let source = plain(asset, "UIName").map_or(asset.name.as_str(), |p| p.value.as_str());
    source.chars().filter(char::is_ascii_alphanumeric).collect()
}

/// A texture image the document refers to: where it comes from and the name it is written
/// under next to the document.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct TextureFile {
    /// The source path as the texture asset stores it.
    pub source: String,
    /// The file name the document's `file` input names.
    pub name: String,
}

/// The result of one conversion.
#[derive(Debug, Clone)]
pub struct Conversion {
    /// The material name (the valid-name form of the asset name).
    pub name: String,
    /// The MaterialX document.
    pub document: Document,
    /// The texture files to copy next to the written document.
    pub textures: Vec<TextureFile>,
    /// Messages for properties that could not be converted.
    pub messages: Vec<String>,
}

/// Resolves a connected property (a `link` value) to its texture asset.
pub type TextureResolver<'a> = dyn Fn(&Property) -> Option<Asset> + 'a;

/// The node library the converter types its inputs from, loaded once.
fn node_library() -> Result<&'static Document> {
    static LIB: OnceLock<std::result::Result<Document, MtlxError>> = OnceLock::new();
    LIB.get_or_init(library::load_libraries)
        .as_ref()
        .map_err(Clone::clone)
}

/// The appearance-to-MaterialX converter.
#[derive(Debug, Clone, Default)]
pub struct MaterialXConverter {
    /// The options.
    pub options: ConverterOptions,
}

/// The value written for a property, by MaterialX type.
fn value_string(p: &Property, ty: &str) -> Option<String> {
    let f = |x: f64| format_float(x as f32);
    match ty {
        "color3" | "vector3" => {
            let c = match p.value_type {
                ValueType::Vec4f => {
                    let ch = p.vec4f_channels()?;
                    [ch[0]?, ch[1]?, ch[2]?]
                }
                ValueType::Double3 => p.double3_channels()?,
                _ => {
                    let x = p.as_f64()?;
                    [x, x, x]
                }
            };
            Some(format!("{}, {}, {}", f(c[0]), f(c[1]), f(c[2])))
        }
        "float" => p.as_f64().map(f),
        "integer" => p.as_f64().map(|x| (x as i64).to_string()),
        "boolean" => match p.value.trim() {
            "true" | "1" => Some("true".into()),
            "false" | "0" => Some("false".into()),
            _ => None,
        },
        "string" => Some(p.value.clone()),
        _ => None,
    }
}

/// The plain (unconnected) property of an id.
fn plain<'a>(asset: &'a Asset, id: &str) -> Option<&'a Property> {
    asset.all_of(id).find(|p| p.value_type != ValueType::Link)
}

/// The connection of a property id.
fn link<'a>(asset: &'a Asset, id: &str) -> Option<&'a Property> {
    asset.all_of(id).find(|p| p.value_type == ValueType::Link)
}

/// The choice identifier of a property (its plain value).
fn choice<'a>(asset: &'a Asset, id: &str) -> Option<&'a str> {
    plain(asset, id).map(|p| p.value.trim())
}

/// One conversion in progress.
struct Run<'a> {
    asset: &'a Asset,
    resolve: &'a TextureResolver<'a>,
    options: &'a ConverterOptions,
    lib: &'static Document,
    doc: Document,
    name: String,
    shader: ElemId,
    nodedef: Option<ElemId>,
    graph: Option<ElemId>,
    textures: Vec<TextureFile>,
    messages: Vec<String>,
}

impl Run<'_> {
    /// The type of a shader input from the nodedef, or `fallback`.
    fn input_type(&self, input: &str, fallback: &str) -> String {
        self.nodedef
            .and_then(|nd| self.lib.input(nd, input))
            .map_or_else(
                || fallback.to_string(),
                |i| self.lib.attribute(i, "type").to_string(),
            )
    }

    /// Sets (or replaces) a value input of the shader.
    fn set_value(&mut self, input: &str, ty: &str, value: &str) -> Result<()> {
        let i = match self.doc.input(self.shader, input) {
            Some(i) => i,
            None => self.doc.add_input(self.shader, input, ty)?,
        };
        self.doc.set_attribute(i, "type", ty);
        self.doc.set_attribute(i, "value", value);
        Ok(())
    }

    /// Copies a property's value to an input (typed from the nodedef); absent or
    /// unreadable values leave the nodedef default.
    fn copy(&mut self, input: &str, id: &str, fallback: &str) -> Result<()> {
        let ty = self.input_type(input, fallback);
        if let Some(v) = plain(self.asset, id).and_then(|p| value_string(p, &ty)) {
            self.set_value(input, &ty, &v)?;
        }
        Ok(())
    }

    /// An integer constant.
    fn int(&mut self, input: &str, v: i64) -> Result<()> {
        let ty = self.input_type(input, "integer");
        self.set_value(input, &ty, &v.to_string())
    }

    /// A boolean constant.
    fn boolean(&mut self, input: &str, v: bool) -> Result<()> {
        self.set_value(input, "boolean", if v { "true" } else { "false" })
    }

    /// A choice property mapped through its choice map; identifiers missing from the map
    /// leave the default. Returns the emitted value.
    fn choice(&mut self, input: &str, id: &str) -> Result<Option<i64>> {
        let Some(v) = choice(self.asset, id).and_then(|c| choice_to_integer(id, c)) else {
            return Ok(None);
        };
        self.int(input, v)?;
        Ok(Some(v))
    }

    /// The node graph holding the texture nodes, made on first use.
    fn graph(&mut self) -> Result<ElemId> {
        if let Some(g) = self.graph {
            return Ok(g);
        }
        let root = self.doc.root();
        let g = self
            .doc
            .add_child(root, "nodegraph", &format!("{}_inputGraph", self.name))?;
        self.graph = Some(g);
        Ok(g)
    }

    /// Connects a shader input to a graph output.
    fn connect(&mut self, input: &str, ty: &str, output: &str) -> Result<()> {
        let g = self.graph()?;
        let gname = self.doc.name(g).to_string();
        let i = match self.doc.input(self.shader, input) {
            Some(i) => i,
            None => self.doc.add_input(self.shader, input, ty)?,
        };
        self.doc.set_attribute(i, "type", ty);
        self.doc.remove_attribute(i, "value");
        self.doc.set_attribute(i, "output", output);
        self.doc.set_attribute(i, "nodegraph", &gname);
        Ok(())
    }

    /// A vector2 placement input with the distance unit.
    fn placement(
        &mut self,
        node: ElemId,
        input: &str,
        tex: &Asset,
        ids: (&str, &str),
        unit: bool,
    ) -> Result<()> {
        let (a, b) = (plain(tex, ids.0), plain(tex, ids.1));
        if a.is_none() && b.is_none() {
            return Ok(());
        }
        let x = a.and_then(Property::as_f64).unwrap_or(0.0);
        let y = b.and_then(Property::as_f64).unwrap_or(0.0);
        let i = self.doc.add_input(node, input, "vector2")?;
        self.doc.set_attribute(
            i,
            "value",
            &format!("{}, {}", format_float(x as f32), format_float(y as f32)),
        );
        if unit {
            let index = a
                .or(b)
                .and_then(|p| p.unit_token.as_deref())
                .and_then(distance_unit_index)
                .unwrap_or(self.options.texture_unit);
            self.doc.set_attribute(i, "unit", distance_unit(index));
            self.doc.set_attribute(i, "unittype", "distance");
        }
        Ok(())
    }

    /// The image file input of a texture node, with its colour space; the file is listed
    /// for copying and named by its file name.
    fn file(&mut self, node: ElemId, tex: &Asset, id: &str, node_ty: &str) -> Result<()> {
        let Some(path) = plain(tex, id).map(|p| p.value.clone()) else {
            return Ok(());
        };
        let path = path.split('|').next().unwrap_or_default().to_string();
        let name = path
            .rsplit(['/', '\\'])
            .next()
            .unwrap_or_default()
            .to_string();
        let dir = self.options.output_directory.replace('\\', "/");
        let value = if dir.is_empty() {
            name.clone()
        } else {
            format!("{}/{name}", dir.trim_end_matches('/'))
        };
        let i = self.doc.add_input(node, "file", "filename")?;
        self.doc.set_attribute(i, "value", &value);
        let version = plain(tex, &format!("{id}_colorspace"))
            .map(|p| p.value.clone())
            .unwrap_or_default();
        let cs = texture_colorspace(&version).unwrap_or(if node_ty == "color3" {
            "srgb_texture"
        } else {
            "lin_rec709"
        });
        self.doc.set_attribute(i, "colorspace", cs);
        if !self.textures.iter().any(|t| t.source == path) {
            self.textures.push(TextureFile { source: path, name });
        }
        Ok(())
    }

    /// The placement inputs shared by bitmap and bump nodes.
    fn texture_placement(&mut self, node: ElemId, tex: &Asset) -> Result<()> {
        self.placement(
            node,
            "realworld_offset",
            tex,
            ("texture_RealWorldOffsetX", "texture_RealWorldOffsetY"),
            true,
        )?;
        self.placement(
            node,
            "realworld_scale",
            tex,
            ("texture_RealWorldScaleX", "texture_RealWorldScaleY"),
            true,
        )?;
        self.placement(
            node,
            "uv_offset",
            tex,
            ("texture_UOffset", "texture_VOffset"),
            false,
        )?;
        self.placement(
            node,
            "uv_scale",
            tex,
            ("texture_UScale", "texture_VScale"),
            false,
        )?;
        for (input, id) in [
            ("uaddressmode", "texture_URepeat"),
            ("vaddressmode", "texture_VRepeat"),
        ] {
            if let Some(p) = plain(tex, id) {
                let repeat = matches!(p.value.trim(), "true" | "1");
                let i = self.doc.add_input(node, input, "string")?;
                self.doc
                    .set_attribute(i, "value", if repeat { "periodic" } else { "clamp" });
            }
        }
        if let Some(v) = plain(tex, "texture_WAngle").and_then(Property::as_f64) {
            let i = self.doc.add_input(node, "rotation_angle", "float")?;
            self.doc.set_attribute(i, "value", &format_float(v as f32));
        }
        Ok(())
    }

    /// The texture node for a connected input, in the node graph, with its output; returns
    /// the output name. `amount` is the strength of a bump map (height-map depth or
    /// normal-map scale; `None` reads the bump asset's own).
    fn texture(
        &mut self,
        input: &str,
        ty: &str,
        id: &str,
        amount: Option<f64>,
    ) -> Result<Option<String>> {
        let Some(tex) = link(self.asset, id).and_then(|p| (self.resolve)(p)) else {
            return Ok(None);
        };
        let class = tex
            .class
            .strip_suffix("Schema")
            .unwrap_or(&tex.class)
            .to_ascii_lowercase();
        let g = self.graph()?;
        let (category, node_ty, node_name) = match class.as_str() {
            "unifiedbitmap" => (
                "cw:bitmap",
                if ty == "float" { "float" } else { "color3" },
                input.to_string(),
            ),
            "bumpmap" => {
                let normal = choice(&tex, "bumpmap_Type")
                    .is_some_and(|c| c == "bumpmap_normal_map" || c == "1");
                if normal {
                    ("cw:normal_map", "vector3", input.to_string())
                } else {
                    ("cw:height_map", "vector3", input.to_string())
                }
            }
            _ => {
                self.messages
                    .push(format!("{id}: the {} texture has no image", tex.class));
                return Ok(None);
            }
        };
        let node = self.doc.add_child(g, category, &node_name)?;
        self.doc.set_attribute(node, "type", node_ty);
        match category {
            "cw:bitmap" => {
                self.file(node, &tex, "unifiedbitmap_Bitmap", node_ty)?;
                self.texture_placement(node, &tex)?;
                if let Some(v) = plain(&tex, "unifiedbitmap_RGBAmount").and_then(Property::as_f64) {
                    let i = self.doc.add_input(node, "rgbamount", "float")?;
                    self.doc.set_attribute(i, "value", &format_float(v as f32));
                }
                if let Some(p) = plain(&tex, "unifiedbitmap_Invert") {
                    let i = self.doc.add_input(node, "invert", "boolean")?;
                    let v = matches!(p.value.trim(), "true" | "1");
                    self.doc
                        .set_attribute(i, "value", if v { "true" } else { "false" });
                }
            }
            "cw:height_map" => {
                self.file(node, &tex, "bumpmap_Bitmap", node_ty)?;
                self.texture_placement(node, &tex)?;
                let stored = plain(&tex, "bumpmap_Depth");
                let depth = amount.or_else(|| stored.and_then(Property::as_f64));
                if let Some(d) = depth {
                    let i = self.doc.add_input(node, "depth", "float")?;
                    self.doc.set_attribute(i, "value", &format_float(d as f32));
                    if let Some(u) = stored
                        .and_then(|p| p.unit_token.as_deref())
                        .filter(|u| distance_unit_index(u).is_some())
                    {
                        self.doc.set_attribute(i, "unit", u);
                        self.doc.set_attribute(i, "unittype", "distance");
                    }
                }
            }
            _ => {
                self.file(node, &tex, "bumpmap_Bitmap", node_ty)?;
                self.texture_placement(node, &tex)?;
                let scale = amount
                    .or_else(|| plain(&tex, "bumpmap_NormalScale").and_then(Property::as_f64));
                if let Some(s) = scale {
                    let i = self.doc.add_input(node, "normal_scale", "float")?;
                    self.doc.set_attribute(i, "value", &format_float(s as f32));
                }
            }
        }
        let out_name = format!("{input}_output");
        let out = self.doc.add_child(g, "output", &out_name)?;
        self.doc.set_attribute(out, "type", node_ty);
        self.doc.set_attribute(out, "nodename", &node_name);
        Ok(Some(out_name))
    }

    /// A property that is a value or a texture: the texture wins when connected.
    fn value_or_texture(&mut self, input: &str, id: &str, fallback: &str) -> Result<()> {
        let ty = self.input_type(input, fallback);
        if let Some(out) = self.texture(input, &ty, id, None)? {
            return self.connect(input, &ty, &out);
        }
        self.copy(input, id, fallback)
    }

    /// A normal input built from a bump texture scaled by an amount property (0 when the
    /// amount is absent).
    fn bump(&mut self, input: &str, map: &str, amount: &str) -> Result<()> {
        let a = plain(self.asset, amount)
            .and_then(Property::as_f64)
            .unwrap_or(0.0);
        let ty = self.input_type(input, "vector3");
        if let Some(out) = self.texture(input, &ty, map, Some(a))? {
            self.connect(input, &ty, &out)?;
        }
        Ok(())
    }

    /// The Prism lobe properties, one to one.
    fn prism(&mut self, node: &str) -> Result<()> {
        for &(id, ty) in prism_inputs(node) {
            if self.asset.get(id).is_none() {
                continue;
            }
            let ty = self.input_type(id, ty);
            if let Some(out) = self.texture(id, &ty, id, None)? {
                self.connect(id, &ty, &out)?;
                if id == "layered_fraction" {
                    self.boolean("layered_fraction_invert", false)?;
                }
                continue;
            }
            let Some(p) = plain(self.asset, id) else {
                continue;
            };
            let Some(v) = value_string(p, &ty) else {
                continue;
            };
            self.set_value(id, &ty, &v)?;
            let i = self.doc.input(self.shader, id).unwrap_or(self.shader);
            if ty == "color3"
                && let Some(cs) = value_colorspace(self.asset, id)
            {
                self.doc.set_attribute(i, "colorspace", cs);
            }
            if let Some(unit) = p
                .unit_token
                .as_deref()
                .filter(|u| distance_unit_index(u).is_some())
            {
                self.doc.set_attribute(i, "unit", unit);
                self.doc.set_attribute(i, "unittype", "distance");
            }
            if id == "layered_fraction" {
                self.boolean("layered_fraction_invert", true)?;
            }
        }
        Ok(())
    }

    /// The legacy class mapping (§13.5).
    #[allow(clippy::too_many_lines)]
    fn legacy(&mut self, node: &str) -> Result<()> {
        let a = self.asset;
        let not_none = |id: &str, none: &str| choice(a, id).map(|c| c != none);
        match node {
            "legacy_generic" => {
                self.value_or_texture("diffuse_color", "generic_diffuse", "color3")?;
                self.copy("diffuse_image_fade", "generic_diffuse_image_fade", "float")?;
                self.boolean("reflectivity_enable", true)?;
                self.copy("reflectivity", "generic_reflectivity_at_90deg", "float")?;
                self.copy("glossiness", "generic_glossiness", "float")?;
                self.copy("metallic_highlights", "generic_is_metal", "boolean")?;
                self.boolean("transparency_enable", true)?;
                self.copy("transparency_amount", "generic_transparency", "float")?;
                self.copy(
                    "transparency_image_fade",
                    "generic_transparency_image_fade",
                    "float",
                )?;
                self.int("refraction", 6)?;
                self.copy("custom_refraction", "generic_refraction_index", "float")?;
                self.copy(
                    "translucency",
                    "generic_refraction_translucency_weight",
                    "float",
                )?;
                self.boolean("cutout_enable", false)?;
                self.boolean("emission_enable", false)?;
                self.int("luminance", 10)?;
                self.copy("custom_luminance", "generic_self_illum_luminance", "float")?;
                self.value_or_texture("emission_color", "generic_self_illum_filter_map", "color3")?;
                self.int("color_temperature", 8)?;
                self.copy(
                    "custom_color_temperature",
                    "generic_self_illum_color_temperature",
                    "float",
                )?;
                self.boolean("bump_enable", false)?;
            }
            "legacy_ceramic" => {
                self.choice("type", "ceramic_type")?;
                self.value_or_texture("color", "ceramic_color", "color3")?;
                self.choice("finish", "ceramic_application")?;
                if let Some(on) = not_none("ceramic_bump", "ceramic_none") {
                    self.boolean("finish_bump_enable", on)?;
                }
                self.choice("finish_bump", "ceramic_bump")?;
                self.bump(
                    "normal_custom_finish",
                    "ceramic_bump_map",
                    "ceramic_bump_amount",
                )?;
                if let Some(on) = not_none("ceramic_pattern", "ceramic_none") {
                    self.boolean("relief_pattern_enable", on)?;
                }
                self.bump(
                    "normal_relief_pattern",
                    "ceramic_pattern_map",
                    "ceramic_pattern_amount",
                )?;
            }
            "legacy_metal" => {
                let ty = self.choice("type", "metal_type")?;
                self.value_or_texture("custom_color", "metal_color", "color3")?;
                if self.choice("finish", "metal_finish")?.is_some() && matches!(ty, Some(1 | 7)) {
                    self.int("finish", 2)?;
                }
                self.copy("patina", "metal_patina", "float")?;
                let pattern = choice(a, "metal_pattern").map(str::to_string);
                if let Some(p) = &pattern {
                    self.boolean("relief_enable", p != "metal_none")?;
                }
                self.choice("relief", "metal_pattern")?;
                match pattern.as_deref() {
                    Some("metal_knurl") => self.knurl()?,
                    Some("metal_diamond_plate") => {
                        self.bump(
                            "normal_diamondplate",
                            "bump_diamond_map",
                            "metal_pattern_height",
                        )?;
                    }
                    Some("metal_checker_plate") => {
                        self.bump(
                            "normal_checkerplate",
                            "bump_checker_map",
                            "metal_pattern_height",
                        )?;
                    }
                    _ => self.bump(
                        "normal_custom_relief",
                        "metal_pattern_shader",
                        "metal_pattern_height",
                    )?,
                }
                if let Some(on) = not_none("metal_perforations", "metal_perf_none") {
                    self.boolean("cutout_enable", on)?;
                }
                self.choice("cutout", "metal_perforations")?;
                let ty = self.input_type("custom_cutout", "color3");
                if let Some(out) =
                    self.texture("custom_cutout", &ty, "metal_perforations_shader", None)?
                {
                    self.connect("custom_cutout", &ty, &out)?;
                }
                self.copy("cutout_size", "metal_perforations_size", "float")?;
                self.copy("cutout_spacing", "metal_perforations_center", "float")?;
            }
            "legacy_metallicpaint" => {
                self.value_or_texture("color", "metallicpaint_base_color", "color3")?;
                self.copy(
                    "highlight_spread",
                    "metallicpaint_base_highlightspread",
                    "float",
                )?;
                self.choice("coat_type", "metallicpaint_topcoat")?;
                self.copy(
                    "coat_custom_glossiness",
                    "metallicpaint_topcoat_glossy",
                    "float",
                )?;
                self.choice("coat_finish", "metallicpaint_finish")?;
            }
            "legacy_plastic" => {
                self.choice("type", "plasticvinyl_type")?;
                self.value_or_texture("color", "plasticvinyl_color", "color3")?;
                self.choice("finish", "plasticvinyl_application")?;
                if let Some(c) = choice(a, "plasticvinyl_bump") {
                    self.boolean("finish_bump_enable", c == "plasticvinyl_custom")?;
                }
                self.bump(
                    "normal_finish_bump",
                    "plasticvinyl_bump_map",
                    "plasticvinyl_bump_amount",
                )?;
                if let Some(c) = choice(a, "plasticvinyl_pattern") {
                    self.boolean("relief_pattern_enable", c == "plasticvinyl_custom")?;
                }
                self.bump(
                    "normal_relief_pattern",
                    "plasticvinyl_pattern_map",
                    "plasticvinyl_pattern_amount",
                )?;
            }
            "legacy_masonry" => {
                self.choice("type", "masonrycmu_type")?;
                self.value_or_texture("color", "masonrycmu_color", "color3")?;
                self.choice("finish", "masonrycmu_application")?;
                if let Some(c) = choice(a, "masonrycmu_pattern") {
                    self.boolean("relief_enable", c == "masonrycmu_custom")?;
                }
                self.bump(
                    "normal_relief",
                    "masonrycmu_pattern_map",
                    "masonrycmu_pattern_height",
                )?;
            }
            "legacy_glazing" => {
                self.choice("color", "glazing_transmittance_color")?;
                self.value_or_texture("custom_color", "glazing_transmittance_map", "color3")?;
                self.copy("sheets_of_glass", "glazing_no_levels", "integer")?;
                self.copy("reflectance", "glazing_reflectance", "float")?;
            }
            "legacy_glass" => {
                self.choice("color", "solidglass_transmittance")?;
                self.value_or_texture(
                    "custom_color",
                    "solidglass_transmittance_custom_color",
                    "color3",
                )?;
                self.copy("reflectance", "solidglass_reflectance", "float")?;
                self.int("refraction_ior", 6)?;
                self.copy("custom_ior", "solidglass_refr_ior", "float")?;
                self.copy("roughness", "solidglass_glossiness", "float")?;
                if let Some(c) = choice(a, "solidglass_bump_enable").map(str::to_string)
                    && let Some(v) = choice_to_integer("solidglass_bump_enable", &c)
                {
                    if c == "solidglass_none" {
                        self.boolean("relief_enable", false)?;
                    } else {
                        self.boolean("relief_enable", true)?;
                        self.int("relief_type", v)?;
                        if c == "solidglass_custom" {
                            self.bump(
                                "normal_custom_relief",
                                "solidglass_bump_map",
                                "solidglass_bump_amount",
                            )?;
                        }
                    }
                }
            }
            "legacy_water" => {
                self.choice("type", "water_type")?;
                self.choice("secondary_color", "water_tint_enable")?;
                self.value_or_texture("custom_color", "water_tint_color", "color3")?;
                self.copy("bump_amount", "water_bump_amount", "float")?;
            }
            "legacy_wallpaint" => {
                self.value_or_texture("color", "wallpaint_color", "color3")?;
                self.choice("finish", "wallpaint_finish")?;
                self.choice("application", "wallpaint_application")?;
            }
            "legacy_stone" => {
                self.value_or_texture("color", "stone_color", "color3")?;
                self.choice("finish", "stone_application")?;
                if let Some(on) = not_none("stone_bump", "stone_none") {
                    self.boolean("finish_bump_enable", on)?;
                }
                self.choice("finish_bump", "stone_bump")?;
                self.bump(
                    "normal_custom_finish",
                    "stone_bump_map",
                    "stone_bump_amount",
                )?;
            }
            "legacy_concrete" => {
                self.value_or_texture("color", "concrete_color", "color3")?;
                self.choice("finish_bump", "concrete_finish")?;
                self.bump("normal_custom", "concrete_bump_map", "concrete_bump_amount")?;
                self.choice("sealant", "concrete_sealant")?;
                if let Some(on) = not_none("concrete_brightmode", "concrete_none") {
                    self.boolean("weathering_enable", on)?;
                }
                self.choice("weathering_type", "concrete_brightmode")?;
                let ty = self.input_type("weathering_custom", "color3");
                if let Some(out) =
                    self.texture("weathering_custom", &ty, "concrete_bm_map", None)?
                {
                    self.connect("weathering_custom", &ty, &out)?;
                }
            }
            "legacy_hardwood" => {
                self.value_or_texture("color", "hardwood_color", "color3")?;
                if let Some(on) = not_none("hardwood_tint_enabled", "hardwood_no_color") {
                    self.boolean("stain_enable", on)?;
                }
                self.copy("stain_color", "hardwood_tint_color", "color3")?;
                self.choice("finish", "hardwood_finish")?;
                self.choice("used_for", "hardwood_application")?;
                if let Some(on) = not_none("hardwood_imperfections", "hardwood_none") {
                    self.boolean("relief_pattern_enable", on)?;
                }
                self.choice("relief_pattern_type", "hardwood_imperfections")?;
                let ty = self.input_type("normal_pattern_custom", "vector3");
                if let Some(out) = self.texture(
                    "normal_pattern_custom",
                    &ty,
                    "hardwood_imperfections_shader",
                    None,
                )? {
                    self.connect("normal_pattern_custom", &ty, &out)?;
                }
            }
            "legacy_mirror" => {
                self.copy("tint_enable", "common_Tint_toggle", "boolean")?;
                self.copy("tint_color", "mirror_tintcolor", "color3")?;
                return Ok(());
            }
            _ => {}
        }
        self.copy("tint_enable", "common_Tint_toggle", "boolean")?;
        self.copy("tint_color", "common_Tint_color", "color3")
    }

    /// The knurl pattern: a `legacy_knurl` node scaled by the pattern scale and height,
    /// whose vector output feeds `normal_knurl`.
    fn knurl(&mut self) -> Result<()> {
        let g = self.graph()?;
        let node = self.doc.add_child(g, "legacy_knurl", "knurl_pattern")?;
        self.doc.set_attribute(node, "type", "vector3");
        if let Some(s) = plain(self.asset, "metal_pattern_scale").and_then(Property::as_f64) {
            let i = self.doc.add_input(node, "realworld_scale", "float")?;
            self.doc.set_attribute(i, "value", &format_float(s as f32));
        }
        if let Some(h) = plain(self.asset, "metal_pattern_height").and_then(Property::as_f64) {
            let i = self.doc.add_input(node, "amount", "float")?;
            self.doc.set_attribute(i, "value", &format_float(h as f32));
        }
        let out = self.doc.add_child(g, "output", "normal_knurl_output")?;
        self.doc.set_attribute(out, "type", "vector3");
        self.doc.set_attribute(out, "nodename", "knurl_pattern");
        self.doc.set_attribute(out, "output", "out_vec3");
        self.connect("normal_knurl", "vector3", "normal_knurl_output")
    }
}

impl MaterialXConverter {
    /// A converter with the given options.
    #[must_use]
    pub fn new(options: ConverterOptions) -> Self {
        Self { options }
    }

    /// Every asset can be submitted; unhandled schemas fail in [`Self::translate`].
    #[must_use]
    pub fn supports_conversion(&self, _asset: &Asset) -> bool {
        true
    }

    /// Whether the asset is of a Prism class.
    #[must_use]
    pub fn is_prism(asset: &Asset) -> bool {
        matches!(schema_kind(&asset.class), Some(SchemaKind::Prism(_)))
    }

    /// The material name of an asset: its name made a valid element name.
    #[must_use]
    pub fn material_name(asset: &Asset) -> String {
        create_valid_name(&asset.name)
    }

    /// Converts one appearance into a MaterialX document.
    ///
    /// # Errors
    /// An unhandled schema, a texture or procedural class given as an appearance, or a
    /// node library that fails to load.
    pub fn translate(&self, asset: &Asset, resolve: &TextureResolver<'_>) -> Result<Conversion> {
        let lib = node_library()?;
        let node = match schema_kind(&asset.class) {
            Some(SchemaKind::Prism(n) | SchemaKind::Legacy(n)) => n,
            _ => {
                return Err(MtlxError::Exception(format!(
                    "Unhandled Schema {}",
                    asset.class
                )));
            }
        };
        let name = Self::material_name(asset);
        let mut doc = Document::new();
        let root = doc.root();
        let shader = doc.add_child(root, node, &format!("{name}_shader"))?;
        doc.set_attribute(shader, "type", "surfaceshader");
        let material = doc.add_child(root, "surfacematerial", &name)?;
        doc.set_attribute(material, "type", "material");
        let i = doc.add_input(material, "surfaceshader", "surfaceshader")?;
        doc.set_attribute(i, "nodename", &format!("{name}_shader"));
        doc.set_attribute(material, "uiname", &ui_name(asset));
        if self.options.assign_look {
            let look = doc.add_child(root, "look", "default")?;
            let assign = doc.add_child(look, "materialassign", "material_assign_default")?;
            doc.set_attribute(assign, "material", &name);
            doc.set_attribute(assign, "geom", "*");
        }
        let nodedef = library::matching_nodedefs(lib, node).into_iter().next();
        let mut run = Run {
            asset,
            resolve,
            options: &self.options,
            lib,
            doc,
            name: name.clone(),
            shader,
            nodedef,
            graph: None,
            textures: Vec::new(),
            messages: Vec::new(),
        };
        if node.starts_with("cw:") {
            run.prism(node)?;
        } else {
            run.legacy(node)?;
        }
        let doc = run.doc;
        Ok(Conversion {
            name,
            document: doc,
            textures: run.textures,
            messages: run.messages,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::Unit;

    fn prop(id: &str, ty: ValueType, value: &str) -> Property {
        Property::new(id, ty, None, value)
    }

    /// Every input the converter writes on a shader exists on its nodedef.
    fn inputs_exist(c: &Conversion, node: &str) {
        let lib = node_library().unwrap();
        let nd = library::matching_nodedefs(lib, node)[0];
        let doc = &c.document;
        let shader = doc
            .child(doc.root(), &format!("{}_shader", c.name))
            .unwrap();
        for i in doc.children_of(shader, "input") {
            assert!(
                lib.input(nd, doc.name(i)).is_some(),
                "{node} has no input {}",
                doc.name(i)
            );
        }
    }

    #[test]
    fn prism_opaque_values_and_bitmap() {
        let mut a = Asset::new("PrismOpaqueSchema", "Paint - Enamel Glossy (Red)");
        a.push(prop("opaque_albedo", ValueType::Vec4f, "0.8 0.1 0.1 1.0"));
        a.push(prop("surface_roughness", ValueType::Double, "0.2"));
        a.push(prop("opaque_translucency", ValueType::Boolean, "false"));
        a.push(prop("surface_albedo", ValueType::Link, "#tex1"));
        let mut tex = Asset::new("UnifiedBitmapSchema", "tex1");
        tex.push(prop(
            "unifiedbitmap_Bitmap",
            ValueType::String,
            "Mats/Paint/red.png",
        ));
        tex.push(Property::new(
            "texture_RealWorldScaleX",
            ValueType::Double,
            Some(Unit::Inch),
            "12",
        ));
        tex.push(prop("texture_URepeat", ValueType::Boolean, "false"));
        let resolve = |p: &Property| (p.value == "#tex1").then(|| tex.clone());
        let c = MaterialXConverter::default()
            .translate(&a, &resolve)
            .unwrap();
        assert_eq!(c.name, "Paint___Enamel_Glossy__Red_");
        let text = c.document.write(false);
        assert!(text.contains(
            "<cw:opaque name=\"Paint___Enamel_Glossy__Red__shader\" type=\"surfaceshader\">"
        ));
        assert!(text.contains("name=\"opaque_albedo\" type=\"color3\" value=\"0.8, 0.1, 0.1\""));
        assert!(text.contains("name=\"surface_roughness\" type=\"float\" value=\"0.2\""));
        assert!(text.contains("<cw:bitmap name=\"surface_albedo\" type=\"color3\">"));
        assert!(text.contains("value=\"red.png\""));
        assert!(text.contains("unit=\"inch\" unittype=\"distance\""));
        assert!(text.contains("name=\"uaddressmode\" type=\"string\" value=\"clamp\""));
        assert!(text.contains(
            "<surfacematerial name=\"Paint___Enamel_Glossy__Red_\" type=\"material\" \
                 uiname=\"PaintEnamelGlossyRed\">"
        ));
        assert_eq!(c.textures[0].source, "Mats/Paint/red.png");
        inputs_exist(&c, "cw:opaque");
    }

    #[test]
    fn legacy_classes_use_the_choice_maps() {
        let mut a = Asset::new("MetalSchema", "Aluminum");
        a.push(prop(
            "metal_type",
            ValueType::String,
            "metal_galvanized_alu",
        ));
        a.push(prop("metal_finish", ValueType::String, "metal_polished"));
        a.push(prop("metal_pattern", ValueType::String, "metal_none"));
        a.push(prop(
            "metal_perforations",
            ValueType::String,
            "metal_perf_none",
        ));
        a.push(prop("common_Tint_toggle", ValueType::Boolean, "true"));
        let c = MaterialXConverter::default()
            .translate(&a, &|_: &Property| None)
            .unwrap();
        let doc = &c.document;
        let shader = doc.child(doc.root(), "Aluminum_shader").unwrap();
        let v = |n: &str| {
            doc.attribute(doc.input(shader, n).unwrap(), "value")
                .to_string()
        };
        assert_eq!(
            v("type"),
            choice_to_integer("metal_type", "metal_galvanized_alu")
                .unwrap()
                .to_string()
        );
        // Galvanised aluminium forces finish 2.
        assert_eq!(v("finish"), "2");
        assert_eq!(v("relief_enable"), "false");
        assert_eq!(v("cutout_enable"), "false");
        assert_eq!(v("tint_enable"), "true");
        inputs_exist(&c, "legacy_metal");
        // An unknown identifier leaves the default.
        let mut b = Asset::new("Ceramic", "C");
        b.push(prop("ceramic_type", ValueType::String, "ceramic_unknown"));
        let c = MaterialXConverter::default()
            .translate(&b, &|_: &Property| None)
            .unwrap();
        let shader = c.document.child(c.document.root(), "C_shader").unwrap();
        assert!(c.document.input(shader, "type").is_none());
    }

    #[test]
    fn generic_constants_and_every_legacy_input_exists() {
        let mut a = Asset::new("Generic", "G");
        a.push(prop("generic_diffuse", ValueType::Vec4f, "0.5 0.5 0.5 1"));
        a.push(prop("generic_glossiness", ValueType::Float, "0.3"));
        let c = MaterialXConverter::default()
            .translate(&a, &|_: &Property| None)
            .unwrap();
        inputs_exist(&c, "legacy_generic");
        let text = c.document.write(false);
        assert!(text.contains("name=\"refraction\" type=\"integer\" value=\"6\""));
        assert!(text.contains("name=\"luminance\" type=\"integer\" value=\"10\""));
        for class in [
            "Ceramic",
            "Concrete",
            "Glazing",
            "Hardwood",
            "MasonryCMU",
            "MetallicPaint",
            "Mirror",
            "PlasticVinyl",
            "SolidGlass",
            "Stone",
            "WallPaint",
            "Water",
        ] {
            let c = MaterialXConverter::default()
                .translate(&Asset::new(class, "x"), &|_: &Property| None)
                .unwrap();
            let Some(SchemaKind::Legacy(node)) = schema_kind(class) else {
                panic!("{class}")
            };
            inputs_exist(&c, node);
        }
        assert!(
            MaterialXConverter::default()
                .translate(&Asset::new("Foo", "x"), &|_: &Property| None)
                .is_err()
        );
    }

    #[test]
    fn units_and_colour_spaces() {
        assert_eq!(distance_unit(2), "millimeter");
        assert_eq!(distance_unit(9), "mile");
        assert_eq!(distance_unit(12), "centimeter");
        assert_eq!(
            texture_colorspace("x colorspace_sRGB_gamma24"),
            Some("srgb_texture")
        );
        assert_eq!(texture_colorspace("colorspace_linear"), Some("lin_rec709"));
        assert_eq!(texture_colorspace("colorspace_not_specified"), None);
        let o = ConverterOptions::default();
        assert_eq!(
            (o.bake_resolution, o.texture_unit, o.bake_unit),
            (1024, 2, 2)
        );
    }
}
