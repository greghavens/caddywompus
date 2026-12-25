//! The `standard_surface` output mode of the MaterialX converter.
//!
//! A Generic appearance is read into a block of `standard_surface` parameters and a map of
//! textures keyed by the input they drive; a few appearance classes then adjust the block;
//! optionally the untextured colours are linearised; finally the block is written as one
//! `standard_surface` shader, its material, and a node graph holding the texture nodes.
//!
//! Property reads go through [`Props`], so a property the schema does not declare fails the
//! whole conversion, as the reference does.

use std::collections::BTreeMap;
use std::path::Path;

use super::bake::{
    FloatImage, GradientType, NoiseSettings, NoiseType, gradient_normal_map, noise_image,
    normal_from_height,
};
use super::convert::{
    Conversion, ConverterOptions, MaterialXConverter, TextureResolver, distance_unit,
    distance_unit_index,
};
use super::document::{Document, ElemId};
use super::props::Props;
use super::value::format_float;
use super::{MtlxError, Result};
use crate::model::{Asset, Property};

/// The glossiness-to-roughness table (21 entries, one per 0.05 of `1 - glossiness`).
const ROUGHNESS_TABLE: [f32; 21] = [
    0.0, 0.0125, 0.025, 0.0375, 0.05, 0.065, 0.08, 0.0975, 0.115, 0.134, 0.155, 0.1775, 0.2, 0.23,
    0.26, 0.3, 0.35, 0.41, 0.5, 0.66, 1.0,
];

/// The `standard_surface` parameters the converter sets, with their starting values.
#[derive(Debug, Clone, PartialEq)]
pub struct Block {
    /// `base`.
    pub base: f32,
    /// `base_color`.
    pub base_color: [f32; 3],
    /// `diffuse_roughness`.
    pub diffuse_roughness: f32,
    /// `metalness`.
    pub metalness: f32,
    /// `specular`.
    pub specular: f32,
    /// `specular_roughness`.
    pub specular_roughness: f32,
    /// `specular_IOR`.
    pub specular_ior: f32,
    /// `transmission`.
    pub transmission: f32,
    /// `transmission_color`.
    pub transmission_color: [f32; 3],
    /// `subsurface`.
    pub subsurface: f32,
    /// `coat`.
    pub coat: f32,
    /// `coat_roughness`.
    pub coat_roughness: f32,
    /// `coat_IOR`.
    pub coat_ior: f32,
    /// `emission`.
    pub emission: f32,
    /// `emission_color`.
    pub emission_color: [f32; 3],
    /// `thin_walled`.
    pub thin_walled: bool,
}

impl Default for Block {
    fn default() -> Self {
        Self {
            base: 1.0,
            base_color: [0.8; 3],
            diffuse_roughness: 0.0,
            metalness: 0.0,
            specular: 1.0,
            specular_roughness: 0.2,
            specular_ior: 1.5,
            transmission: 0.0,
            transmission_color: [1.0; 3],
            subsurface: 0.0,
            coat: 0.0,
            coat_roughness: 0.1,
            coat_ior: 1.5,
            emission: 0.0,
            emission_color: [1.0; 3],
            thin_walled: false,
        }
    }
}

/// An appearance read into `standard_surface` form.
#[derive(Debug, Clone)]
pub struct Surface {
    /// The parameter block.
    pub block: Block,
    /// The textures by the input key they drive (`base_color`, `specular`,
    /// `specular_roughness`, `transmission`, `transmission_color`, `opacity`,
    /// `emission_color`, `normal`).
    pub maps: BTreeMap<&'static str, Asset>,
    /// The bump amount (`generic_bump_amount`), 0 when absent.
    pub bump: f32,
    /// The hardwood tint colour, when the tint is enabled.
    pub tint: Option<[f32; 3]>,
}

/// The roughness of a glossiness value: `1 - g` in roughness mode 2, otherwise the table,
/// interpolated and clamped to 1.
#[must_use]
pub fn roughness_from_glossiness(g: f32, mode: i32) -> f32 {
    if g <= 0.0 {
        return 1.0;
    }
    if g >= 1.0 {
        return 0.0;
    }
    let r = 1.0 - g;
    if mode == 2 {
        return r;
    }
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    let i = ((r * 20.0) as usize).min(19);
    let f = (r - i as f32 * 0.05) * 20.0;
    let v = ROUGHNESS_TABLE[i] + (ROUGHNESS_TABLE[i + 1] - ROUGHNESS_TABLE[i]) * f;
    v.min(1.0)
}

/// The metalness of a facing reflectivity.
#[must_use]
pub fn metalness_from_reflectivity(r: f32) -> f32 {
    if r <= 0.15 {
        0.0
    } else if r < 0.7 {
        (r - 0.15) / 0.549_999_95
    } else {
        1.0
    }
}

/// The linear value of a display-encoded component, with the exponent of colour mode 1
/// (2.2) or 2 (2.4).
#[must_use]
pub fn linearise(x: f32, exponent: f32) -> f32 {
    if x <= 0.0 {
        0.0
    } else if x <= 0.040_45 {
        x / 12.92
    } else if x >= 1.0 {
        1.0
    } else {
        ((x + 0.055) / 1.055).abs().powf(exponent)
    }
}

/// The colour space a colour mode writes on colour values.
#[must_use]
pub fn colour_mode_space(mode: i32) -> &'static str {
    match mode {
        3 => "g22_rec709",
        4 => "rec709_display",
        _ => "lin_rec709",
    }
}

/// Whether a bump texture class can drive the normal: a gradient of a type the baker
/// draws, a noise, or a bitmap.
fn bump_usable(tex: &Asset) -> bool {
    match tex.class.as_str() {
        "GradientSchema" => Props::new(tex)
            .choice("gradient_type")
            .ok()
            .and_then(|c| GradientType::from_identifier(&c))
            .is_some(),
        "NoiseSchema" | "UnifiedBitmapSchema" => true,
        _ => false,
    }
}

/// Reads a Generic appearance into `standard_surface` form.
///
/// # Errors
/// A property the Generic schema does not declare, or one of the wrong type.
pub fn read_generic(
    asset: &Asset,
    resolve: &TextureResolver<'_>,
    roughness_mode: i32,
) -> Result<Surface> {
    let p = Props::new(asset);
    let tex = |id: &str| p.link(id).and_then(resolve);
    let mut b = Block::default();
    let mut maps = BTreeMap::new();

    // Transparency, translucency and refraction.
    let mut t = 0.0;
    if p.has("generic_transparency") {
        let fade = p.float("generic_transparency_image_fade")?;
        match tex("generic_transparency") {
            Some(tx) if fade > 0.0 => {
                maps.insert("transmission", tx);
            }
            _ => {
                t = p.float("generic_transparency")?;
                b.transmission = t;
            }
        }
    }
    if t > 0.0 || maps.contains_key("transmission") {
        if p.has("generic_refraction_translucency_weight") {
            match tex("generic_refraction_translucency_weight") {
                Some(tx) => {
                    maps.insert("transmission_color", tx);
                }
                None => b.subsurface = p.float("generic_refraction_translucency_weight")?,
            }
        }
        if b.subsurface > 0.0 || maps.contains_key("transmission_color") {
            b.thin_walled = true;
        }
        if p.has("generic_refraction_index") {
            b.specular_ior = p.float("generic_refraction_index")?;
        }
    }

    // Diffuse.
    b.base_color = if p.has("color_by_object") && p.boolean("color_by_object")? {
        [0.5; 3]
    } else if p.has("generic_diffuse") {
        p.color("generic_diffuse")?
    } else {
        [0.0; 3]
    };
    let fade_on =
        !p.has("generic_diffuse_image_fade") || p.float("generic_diffuse_image_fade")? > 0.0;
    if fade_on && let Some(tx) = tex("generic_diffuse") {
        maps.insert("base_color", tx);
    }

    // Reflectivity.
    if p.has("generic_reflectivity_at_0deg") {
        if let Some(tx) = tex("generic_reflectivity_at_0deg") {
            maps.insert("specular", tx);
        } else {
            let r = p.float("generic_reflectivity_at_0deg")?;
            let metal = p.has("generic_is_metal") && p.boolean("generic_is_metal")?;
            if r == 0.0 {
                b.metalness = 0.0;
                b.specular = 0.0;
            } else {
                b.specular = 1.0;
                b.specular_roughness = if metal && r >= 0.7 { 0.15 } else { 0.25 };
                if metal {
                    b.metalness = metalness_from_reflectivity(r);
                }
            }
        }
    }

    // Glossiness.
    if p.has("generic_glossiness") {
        if let Some(tx) = tex("generic_glossiness") {
            maps.insert("specular_roughness", tx);
        } else {
            let r = roughness_from_glossiness(p.float("generic_glossiness")?, roughness_mode);
            b.diffuse_roughness = r;
            b.specular_roughness = r;
        }
    }

    if let Some(tx) = tex("generic_cutout_opacity") {
        maps.insert("opacity", tx);
    }

    // Self illumination.
    if p.has("generic_self_illum_luminance") {
        let l = p.float("generic_self_illum_luminance")?;
        if l > 0.0 {
            b.emission = l / 1000.0;
            if let Some(tx) = tex("generic_self_illum_filter_map") {
                maps.insert("emission_color", tx);
            } else if p.has("generic_self_illum_filter_map") {
                b.emission_color = p.color("generic_self_illum_filter_map")?;
            }
        }
    }

    // Bump.
    let mut bump = 0.0;
    if p.has("generic_bump_amount") {
        bump = p.float("generic_bump_amount")?;
        if let Some(tx) = tex("generic_bump_map").filter(bump_usable) {
            maps.insert("normal", tx);
        }
    }

    Ok(Surface {
        block: b,
        maps,
        bump,
        tint: None,
    })
}

/// Swaps the base and transmission colours, values and textures.
fn swap_base_and_transmission(s: &mut Surface) {
    std::mem::swap(&mut s.block.base_color, &mut s.block.transmission_color);
    let base = s.maps.remove("base_color");
    let trans = s.maps.remove("transmission_color");
    if let Some(t) = trans {
        s.maps.insert("base_color", t);
    }
    if let Some(b) = base {
        s.maps.insert("transmission_color", b);
    }
}

/// The adjustments a class makes to the block read from its Generic form, reading the
/// appearance's own properties.
///
/// # Errors
/// A property of the class that cannot be read.
pub fn adjust_for_class(asset: &Asset, s: &mut Surface) -> Result<()> {
    let p = Props::new(asset);
    match asset.class.as_str() {
        "GlazingSchema" => {
            s.block.thin_walled = true;
            s.block.transmission = 1.0;
            s.block.specular_ior = 1.52;
            swap_base_and_transmission(s);
            let r = p.float("glazing_reflectance")?;
            if r > 0.1 {
                s.block.metalness = (r - 0.1) * 1.111_111_2;
            }
        }
        "MetalSchema" => {
            if p.choice("metal_type")? == "metal_galvanized_alu" {
                s.block.specular_roughness = 0.7;
                s.maps.remove("specular");
            }
        }
        "MetallicPaintSchema" => {
            s.block.metalness = 0.75;
            s.block.specular = 1.0;
            s.block.specular_roughness = 0.66;
            s.block.specular_ior = 1.5;
            s.block.coat = 1.0;
            s.block.coat_roughness = 0.1;
            s.block.coat_ior = 1.5;
        }
        "SolidGlassSchema" => {
            swap_base_and_transmission(s);
            s.block.thin_walled = false;
            s.block.transmission = 1.0;
        }
        "WaterSchema" => {
            swap_base_and_transmission(s);
            s.block.thin_walled = false;
            if p.has("water_type") {
                match p.choice("water_type")?.as_str() {
                    "water_type_swimming_pool" | "water_type_reflecting_pool" => {
                        s.block.transmission = 0.98;
                    }
                    "water_type_river" => s.block.transmission = 0.95,
                    "water_type_lake" => s.block.transmission = 0.82,
                    "water_type_ocean" => s.block.transmission = 0.75,
                    _ => {}
                }
                s.block.base_color = s.block.transmission_color;
                if let Some(t) = s.maps.get("transmission_color").cloned() {
                    s.maps.insert("base_color", t);
                }
            }
        }
        "HardwoodSchema"
            if p.has("hardwood_tint_enabled")
                && p.choice("hardwood_tint_enabled")? == "hardwood_color_choice" =>
        {
            s.tint = Some(p.color("hardwood_tint_color")?);
        }
        _ => {}
    }
    Ok(())
}

/// Linearises the untextured base, transmission and emission colours (colour modes 1 and 2).
pub fn linearise_colours(s: &mut Surface, mode: i32) {
    let exponent = match mode {
        1 => 2.2,
        2 => 2.4,
        _ => return,
    };
    let lin = |c: [f32; 3]| c.map(|x| linearise(x, exponent));
    if !s.maps.contains_key("base_color") {
        s.block.base_color = lin(s.block.base_color);
    }
    if !s.maps.contains_key("transmission_color") {
        s.block.transmission_color = lin(s.block.transmission_color);
    }
    if !s.maps.contains_key("emission_color") {
        s.block.emission_color = lin(s.block.emission_color);
    }
}

fn color_text(c: [f32; 3]) -> String {
    format!(
        "{}, {}, {}",
        format_float(c[0]),
        format_float(c[1]),
        format_float(c[2])
    )
}

fn forward_slashes(p: &str) -> String {
    p.replace('\\', "/")
}

/// One binary node of the tint graph: category, name stem, and its two inputs, each a
/// node name and whether it is shared by the three channels (`-`).
type Step<'a> = (&'a str, &'a str, (&'a str, &'a str), (&'a str, &'a str));

/// A baked image the conversion wrote.
#[derive(Debug, Clone, PartialEq)]
pub struct BakedImage {
    /// The path written.
    pub path: String,
}

struct Writer<'a> {
    options: &'a ConverterOptions,
    doc: Document,
    name: String,
    shader: ElemId,
    graph: Option<ElemId>,
    baked: Vec<BakedImage>,
    messages: Vec<String>,
}

impl Writer<'_> {
    fn input(&mut self, node: ElemId, name: &str, ty: &str, value: &str) -> Result<ElemId> {
        let i = self.doc.add_input(node, name, ty)?;
        self.doc.set_attribute(i, "value", value);
        Ok(i)
    }

    fn float(&mut self, name: &str, v: f32) -> Result<()> {
        self.input(self.shader, name, "float", &format_float(v))?;
        Ok(())
    }

    fn colour(&mut self, name: &str, c: [f32; 3]) -> Result<()> {
        let i = self.input(self.shader, name, "color3", &color_text(c))?;
        self.doc
            .set_attribute(i, "colorspace", colour_mode_space(self.options.colour_mode));
        Ok(())
    }

    fn graph(&mut self) -> Result<ElemId> {
        if let Some(g) = self.graph {
            return Ok(g);
        }
        let root = self.doc.root();
        let g = self
            .doc
            .add_child(root, "nodegraph", &format!("{}_nodegraph", self.name))?;
        self.graph = Some(g);
        Ok(g)
    }

    fn connect(&mut self, input: &str, ty: &str, graph: &str, output: &str) -> Result<()> {
        let i = self.doc.add_input(self.shader, input, ty)?;
        self.doc.set_attribute(i, "nodegraph", graph);
        self.doc.set_attribute(i, "output", output);
        Ok(())
    }

    fn vector2(
        &mut self,
        node: ElemId,
        name: &str,
        p: &Props<'_>,
        ids: (&str, &str),
    ) -> Result<()> {
        if !p.has(ids.0) && !p.has(ids.1) {
            return Ok(());
        }
        let x = p.measured(ids.0)?;
        let y = p.float(ids.1)?;
        let i = self.input(
            node,
            name,
            "vector2",
            &format!("{}, {}", format_float(x.value as f32), format_float(y)),
        )?;
        if let Some(index) = x.unit.as_deref().and_then(distance_unit_index) {
            self.doc.set_attribute(i, "unit", distance_unit(index));
            self.doc.set_attribute(i, "unittype", "distance");
        }
        Ok(())
    }

    fn address_modes(&mut self, node: ElemId, p: &Props<'_>) -> Result<()> {
        for (input, id) in [
            ("uaddressmode", "texture_URepeat"),
            ("vaddressmode", "texture_VRepeat"),
        ] {
            if p.has(id) {
                let mode = if p.boolean(id)? { "periodic" } else { "clamp" };
                self.input(node, input, "string", mode)?;
            }
        }
        Ok(())
    }

    /// A bitmap texture node in the graph, with its output; `None` when the texture has no
    /// image file.
    fn bitmap(&mut self, node_name: &str, ty: &str, tex: &Asset) -> Result<Option<String>> {
        let p = Props::new(tex);
        let file = p.text("unifiedbitmap_Bitmap").unwrap_or_default();
        let file = file.split('|').next().unwrap_or_default().to_string();
        if file.is_empty() {
            return Ok(None);
        }
        let g = self.graph()?;
        let node = self.doc.add_child(g, "cw:bitmap", node_name)?;
        self.doc.set_attribute(node, "type", ty);
        let i = self.input(node, "file", "filename", &forward_slashes(&file))?;
        self.doc.set_attribute(i, "colorspace", "srgb_texture");
        self.placement(node, &p)?;
        if p.has("unifiedbitmap_RGBAmount") {
            let v = p.float("unifiedbitmap_RGBAmount")?;
            self.input(node, "rgbamount", "float", &format_float(v))?;
        }
        if p.has("unifiedbitmap_Invert") {
            let v = p.boolean("unifiedbitmap_Invert")?;
            self.input(node, "invert", "boolean", if v { "true" } else { "false" })?;
        }
        let out = format!("{node_name}_output");
        let o = self.doc.add_child(g, "output", &out)?;
        self.doc.set_attribute(o, "type", ty);
        self.doc.set_attribute(o, "nodename", node_name);
        Ok(Some(out))
    }

    fn placement(&mut self, node: ElemId, p: &Props<'_>) -> Result<()> {
        self.vector2(
            node,
            "realworld_offset",
            p,
            ("texture_RealWorldOffsetX", "texture_RealWorldOffsetY"),
        )?;
        self.vector2(
            node,
            "realworld_scale",
            p,
            ("texture_RealWorldScaleX", "texture_RealWorldScaleY"),
        )?;
        self.vector2(node, "uv_offset", p, ("texture_UOffset", "texture_VOffset"))?;
        self.vector2(node, "uv_scale", p, ("texture_UScale", "texture_VScale"))?;
        self.address_modes(node, p)?;
        if p.has("texture_WAngle") {
            let a = p.measured("texture_WAngle")?;
            let i = self.input(
                node,
                "rotation_angle",
                "float",
                &format_float(a.value as f32),
            )?;
            if let Some(u) = a.unit.as_deref() {
                let unit = if u.starts_with("rad") {
                    "radians"
                } else {
                    "degrees"
                };
                self.doc.set_attribute(i, "unit", unit);
                self.doc.set_attribute(i, "unittype", "angle");
            }
        }
        Ok(())
    }

    /// A value input, or the texture driving it.
    fn value_or_texture(
        &mut self,
        input: &str,
        node_name: &str,
        ty: &str,
        tex: Option<&Asset>,
        value: impl FnOnce(&mut Self) -> Result<()>,
    ) -> Result<()> {
        if let Some(t) = tex
            && let Some(out) = self.bitmap(node_name, ty, t)?
        {
            let g = format!("{}_nodegraph", self.name);
            return self.connect(input, ty, &g, &out);
        }
        value(self)
    }

    /// The gradient bump: the normal image baked into the output directory and a normal-map
    /// node reading it.
    fn gradient_normal(&mut self, tex: &Asset, amount: f32) -> Result<Option<String>> {
        let p = Props::new(tex);
        let type_id = p.choice("gradient_type")?;
        let Some(kind) = GradientType::from_identifier(&type_id) else {
            return Ok(None);
        };
        let scale = [
            p.float("texture_RealWorldScaleX")?,
            p.float("texture_RealWorldScaleY")?,
        ];
        let res = u32::try_from(self.options.bake_resolution).unwrap_or(u32::MAX);
        let image = gradient_normal_map(kind, res, amount, scale);
        let dir = forward_slashes(&self.options.output_directory);
        let path = format!(
            "{}/{type_id}_{res}normal_map.png",
            dir.trim_end_matches('/')
        );
        write_png16(&image, Path::new(&path))?;
        self.baked.push(BakedImage { path: path.clone() });
        let g = self.graph()?;
        let node = self.doc.add_child(g, "cw:normal_map", "normal_map")?;
        self.doc.set_attribute(node, "type", "vector3");
        let i = self.input(node, "file", "filename", &path)?;
        self.doc.set_attribute(i, "colorspace", "lin_rec709");
        self.vector2(
            node,
            "realworld_offset",
            &p,
            ("texture_RealWorldOffsetX", "texture_RealWorldOffsetY"),
        )?;
        self.vector2(
            node,
            "realworld_scale",
            &p,
            ("texture_RealWorldScaleX", "texture_RealWorldScaleY"),
        )?;
        self.vector2(
            node,
            "uv_offset",
            &p,
            ("texture_UOffset", "texture_VOffset"),
        )?;
        if p.has("texture_UVScale") {
            let s = format_float(p.float("texture_UVScale")?);
            self.input(node, "uv_scale", "vector2", &format!("{s}, {s}"))?;
        }
        self.address_modes(node, &p)?;
        let o = self.doc.add_child(g, "output", "normal_map_output")?;
        self.doc.set_attribute(o, "type", "vector3");
        self.doc.set_attribute(o, "nodename", "normal_map");
        Ok(Some("normal_map_output".into()))
    }

    /// The bitmap bump: the bitmap read at its own size, its first channel converted to a
    /// normal image with a slope scale of 1, written as `<bitmap stem>_normalmap.png`, and a
    /// normal-map node with the bitmap's placement and the bump amount as `normal_scale`.
    fn bitmap_normal(&mut self, tex: &Asset, amount: f32) -> Result<Option<String>> {
        let p = Props::new(tex);
        let file = p.text("unifiedbitmap_Bitmap").unwrap_or_default();
        let file = file.split('|').next().unwrap_or_default().to_string();
        if file.is_empty() {
            return Ok(None);
        }
        let Some(height) = read_bitmap(Path::new(&file)) else {
            self.messages
                .push(format!("normal: the bump bitmap {file} could not be read"));
            return Ok(None);
        };
        let image = normal_from_height(&height, 0.0, [1.0, 1.0], [1.0, 1.0]);
        let stem = Path::new(&forward_slashes(&file))
            .file_stem()
            .map(|s| s.to_string_lossy().into_owned())
            .unwrap_or_default();
        let dir = forward_slashes(&self.options.output_directory);
        let path = format!("{}/{stem}_normalmap.png", dir.trim_end_matches('/'));
        write_png16(&image, Path::new(&path))?;
        self.baked.push(BakedImage { path: path.clone() });
        let g = self.graph()?;
        let node = self.doc.add_child(g, "cw:normal_map", "normal_map")?;
        self.doc.set_attribute(node, "type", "vector3");
        let i = self.input(node, "file", "filename", &path)?;
        self.doc.set_attribute(i, "colorspace", "lin_rec709");
        self.placement(node, &p)?;
        self.input(node, "normal_scale", "float", &format_float(amount))?;
        let o = self.doc.add_child(g, "output", "normal_map_output")?;
        self.doc.set_attribute(o, "type", "vector3");
        self.doc.set_attribute(o, "nodename", "normal_map");
        Ok(Some("normal_map_output".into()))
    }

    /// The noise bump: the noise image baked to a normal image in the output directory
    /// (real-world scale 1 x 1 for the bake) and a normal-map node reading it.
    fn noise_normal(&mut self, tex: &Asset, amount: f32) -> Result<Option<String>> {
        let p = Props::new(tex);
        let type_id = p.choice("noise_Type")?;
        let Some(kind) = NoiseType::from_identifier(&type_id) else {
            return Ok(None);
        };
        let float = |id: &str| -> Result<f32> { if p.has(id) { p.float(id) } else { Ok(0.0) } };
        let (mut color1, mut color2) = ([0.0; 3], [1.0; 3]);
        if p.has("noise_Color1") && p.has("noise_Color2") {
            color1 = p.color("noise_Color1")?;
            color2 = p.color("noise_Color2")?;
        }
        let settings = NoiseSettings {
            kind,
            color1,
            color2,
            size: float("noise_Size")?,
            low: float("noise_ThresholdLow")?,
            high: float("noise_ThresholdHigh")?,
            levels: float("noise_Levels")?,
            phase: float("noise_Phase")?,
        };
        let res = u32::try_from(self.options.bake_resolution).unwrap_or(u32::MAX);
        let image =
            normal_from_height(&noise_image(&settings, res), amount, [1.0, 1.0], [1.0, 1.0]);
        let dir = forward_slashes(&self.options.output_directory);
        let path = format!(
            "{}/{type_id}_{res}normal_map.png",
            dir.trim_end_matches('/')
        );
        write_png16(&image, Path::new(&path))?;
        self.baked.push(BakedImage { path: path.clone() });
        let g = self.graph()?;
        let node = self.doc.add_child(g, "cw:normal_map", "normal_map")?;
        self.doc.set_attribute(node, "type", "vector3");
        let i = self.input(node, "file", "filename", &path)?;
        self.doc.set_attribute(i, "colorspace", "lin_rec709");
        if p.has("texture_RealWorldScaleX") || p.has("texture_RealWorldScaleY") {
            self.vector2(
                node,
                "realworld_scale",
                &p,
                ("texture_RealWorldScaleX", "texture_RealWorldScaleY"),
            )?;
        } else {
            self.input(node, "realworld_scale", "vector2", "1, 1")?;
        }
        let o = self.doc.add_child(g, "output", "normal_map_output")?;
        self.doc.set_attribute(o, "type", "vector3");
        self.doc.set_attribute(o, "nodename", "normal_map");
        Ok(Some("normal_map_output".into()))
    }

    /// The hardwood tint graph: an overlay blend of the diffuse texture with the tint
    /// colour, per channel.
    fn tint_graph(&mut self, tint: [f32; 3], diffuse_out: &str) -> Result<()> {
        let root = self.doc.root();
        let g = self
            .doc
            .add_child(root, "nodegraph", "hardWoodTint_nodegraph")?;
        let gd = self.doc.add_input(g, "generic_diffuse", "color3")?;
        self.doc
            .set_attribute(gd, "nodegraph", &format!("{}_nodegraph", self.name));
        self.doc.set_attribute(gd, "output", diffuse_out);
        self.input(g, "tint_color", "color3", &color_text(tint))?;
        for (name, v) in [("valueTwo", "2"), ("valueOne", "1")] {
            let n = self.doc.add_child(g, "constant", name)?;
            self.doc.set_attribute(n, "type", "float");
            self.input(n, "value", "float", v)?;
        }
        let node = |w: &mut Self, cat: &str, name: &str, ty: &str| -> Result<ElemId> {
            let n = w.doc.add_child(g, cat, name)?;
            w.doc.set_attribute(n, "type", ty);
            Ok(n)
        };
        let link = |w: &mut Self, n: ElemId, input: &str, ty: &str, key: &str, target: &str| {
            let i = w.doc.add_input(n, input, ty)?;
            w.doc.set_attribute(i, key, target);
            Ok::<_, MtlxError>(())
        };
        for (index, c) in ["r", "g", "b"].iter().enumerate() {
            for (src, iface) in [
                ("extract_src", "generic_diffuse"),
                ("extract_tint", "tint_color"),
            ] {
                let n = node(self, "extract", &format!("{src}{c}"), "float")?;
                link(self, n, "in", "color3", "interfacename", iface)?;
                self.input(n, "index", "integer", &index.to_string())?;
            }
            let steps: [Step<'_>; 6] = [
                (
                    "multiply",
                    "source_multiply_tint",
                    ("extract_tint", ""),
                    ("extract_src", ""),
                ),
                (
                    "multiply",
                    "under_result",
                    ("source_multiply_tint", ""),
                    ("valueTwo", "-"),
                ),
                (
                    "subtract",
                    "one_minus_src",
                    ("valueOne", "-"),
                    ("extract_src", ""),
                ),
                (
                    "subtract",
                    "one_minus_tint",
                    ("valueOne", "-"),
                    ("extract_tint", ""),
                ),
                (
                    "multiply",
                    "minSrc_mul_minTint",
                    ("one_minus_src", ""),
                    ("one_minus_tint", ""),
                ),
                (
                    "multiply",
                    "double_minSrc_mul_minTint",
                    ("valueTwo", "-"),
                    ("minSrc_mul_minTint", ""),
                ),
            ];
            let target = |(base, shared): (&str, &str)| {
                if shared == "-" {
                    base.to_string()
                } else {
                    format!("{base}{c}")
                }
            };
            for (cat, name, in1, in2) in steps {
                let n = node(self, cat, &format!("{name}{c}"), "float")?;
                link(self, n, "in1", "float", "nodename", &target(in1))?;
                link(self, n, "in2", "float", "nodename", &target(in2))?;
            }
            let n = node(self, "subtract", &format!("over_result{c}"), "float")?;
            link(self, n, "in1", "float", "nodename", "valueOne")?;
            link(
                self,
                n,
                "in2",
                "float",
                "nodename",
                &format!("double_minSrc_mul_minTint{c}"),
            )?;
            let n = node(
                self,
                "ifgreater",
                &format!("ifgreater_than_factor{c}"),
                "float",
            )?;
            link(
                self,
                n,
                "value1",
                "float",
                "nodename",
                &format!("extract_src{c}"),
            )?;
            self.input(n, "value2", "float", "0.5")?;
            link(
                self,
                n,
                "in1",
                "float",
                "nodename",
                &format!("over_result{c}"),
            )?;
            link(
                self,
                n,
                "in2",
                "float",
                "nodename",
                &format!("under_result{c}"),
            )?;
        }
        let n = node(self, "combine3", "combine_color3", "color3")?;
        for (i, c) in ["r", "g", "b"].iter().enumerate() {
            link(
                self,
                n,
                &format!("in{}", i + 1),
                "float",
                "nodename",
                &format!("ifgreater_than_factor{c}"),
            )?;
        }
        let n = node(self, "mix", "src_mix_res", "color3")?;
        link(self, n, "fg", "color3", "interfacename", "generic_diffuse")?;
        link(self, n, "bg", "color3", "nodename", "combine_color3")?;
        self.input(n, "mix", "float", "0")?;
        let n = node(self, "multiply", "tint_res_multiply", "color3")?;
        link(self, n, "in1", "color3", "nodename", "src_mix_res")?;
        link(self, n, "in2", "color3", "interfacename", "tint_color")?;
        let n = node(self, "mix", "second_mix", "color3")?;
        link(self, n, "fg", "color3", "nodename", "src_mix_res")?;
        link(self, n, "bg", "color3", "nodename", "tint_res_multiply")?;
        self.input(n, "mix", "float", "0")?;
        let o = self.doc.add_child(g, "output", "tint_color_result")?;
        self.doc.set_attribute(o, "type", "color3");
        self.doc.set_attribute(o, "nodename", "second_mix");
        self.connect(
            "base_color",
            "color3",
            "hardWoodTint_nodegraph",
            "tint_color_result",
        )
    }
}

/// A bitmap as a three-channel float image. Integer samples are scaled the way the reference
/// image library converts them: the sample times `1 / max` (both in single precision).
fn read_bitmap(path: &Path) -> Option<FloatImage> {
    let img = image::ImageReader::open(path)
        .ok()?
        .with_guessed_format()
        .ok()?
        .decode()
        .ok()?;
    let (width, height) = (img.width(), img.height());
    let data: Vec<f32> = match img {
        image::DynamicImage::ImageRgb32F(_) | image::DynamicImage::ImageRgba32F(_) => {
            img.into_rgb32f().into_raw()
        }
        image::DynamicImage::ImageLuma16(_)
        | image::DynamicImage::ImageLumaA16(_)
        | image::DynamicImage::ImageRgb16(_)
        | image::DynamicImage::ImageRgba16(_) => {
            let scale = 1.0f32 / 65535.0;
            img.into_rgb16()
                .into_raw()
                .into_iter()
                .map(|v| f32::from(v) * scale)
                .collect()
        }
        _ => {
            let scale = 1.0f32 / 255.0;
            img.into_rgb8()
                .into_raw()
                .into_iter()
                .map(|v| f32::from(v) * scale)
                .collect()
        }
    };
    Some(FloatImage {
        width,
        height,
        channels: 3,
        data,
    })
}

pub fn write_png16(image: &FloatImage, path: &Path) -> Result<()> {
    let io = |e: &dyn std::fmt::Display| MtlxError::Exception(format!("{}: {e}", path.display()));
    let file = std::fs::File::create(path).map_err(|e| io(&e))?;
    let mut enc = png::Encoder::new(std::io::BufWriter::new(file), image.width, image.height);
    enc.set_color(match image.channels {
        1 => png::ColorType::Grayscale,
        2 => png::ColorType::GrayscaleAlpha,
        4 => png::ColorType::Rgba,
        _ => png::ColorType::Rgb,
    });
    enc.set_depth(png::BitDepth::Sixteen);
    let mut w = enc.write_header().map_err(|e| io(&e))?;
    let mut bytes = Vec::with_capacity(image.data.len() * 2);
    for &v in &image.data {
        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
        let q = (v.clamp(0.0, 1.0) * 65535.0).round() as u16;
        bytes.extend_from_slice(&q.to_be_bytes());
    }
    w.write_image_data(&bytes).map_err(|e| io(&e))?;
    Ok(())
}

/// Converts an appearance in the `standard_surface` mode.
///
/// # Errors
/// A class other than Generic (its Generic form is not evaluated yet), an unreadable
/// property, or a baked image that cannot be written.
pub fn translate(
    options: &ConverterOptions,
    asset: &Asset,
    resolve: &TextureResolver<'_>,
) -> Result<(Conversion, Vec<BakedImage>)> {
    let Some(form) = super::generic_form::generic_form(asset, resolve) else {
        return Err(MtlxError::Exception(format!(
            "the Generic form of {} is not available",
            asset.class
        )));
    };
    let combined = |p: &Property| {
        p.link_target()
            .and_then(|(_, name)| form.created.iter().find(|a| a.name == name).cloned())
            .or_else(|| resolve(p))
    };
    let mut s = read_generic(&form.generic, &combined, options.roughness_mode)?;
    adjust_for_class(asset, &mut s)?;
    linearise_colours(&mut s, options.colour_mode);
    let (mut c, baked) = write(options, asset, &s)?;
    c.messages.extend(form.messages);
    Ok((c, baked))
}

/// Writes a surface as a `standard_surface` document.
///
/// # Errors
/// A baked image that cannot be written, or a texture property that cannot be read.
pub fn write(
    options: &ConverterOptions,
    asset: &Asset,
    s: &Surface,
) -> Result<(Conversion, Vec<BakedImage>)> {
    let name = MaterialXConverter::material_name(asset);
    let mut doc = Document::new();
    let root = doc.root();
    doc.set_attribute(root, "colorspace", "lin_rec709");
    let shader = doc.add_child(root, "standard_surface", &format!("{name}_shader"))?;
    doc.set_attribute(shader, "type", "surfaceshader");
    let material = doc.add_child(root, "surfacematerial", &name)?;
    doc.set_attribute(material, "type", "material");
    let i = doc.add_input(material, "surfaceshader", "surfaceshader")?;
    doc.set_attribute(i, "nodename", &format!("{name}_shader"));
    if options.assign_look {
        let look = doc.add_child(root, "look", "default")?;
        let assign = doc.add_child(look, "materialassign", "material_assign_default")?;
        doc.set_attribute(assign, "material", &name);
        doc.set_attribute(assign, "geom", "*");
    }
    let mut w = Writer {
        options,
        doc,
        name,
        shader,
        graph: None,
        baked: Vec::new(),
        messages: Vec::new(),
    };
    let b = &s.block;
    w.float("base", b.base)?;
    w.float("metalness", b.metalness)?;
    if !s.maps.is_empty() {
        w.graph()?;
    }
    match (s.maps.get("base_color"), s.tint) {
        (Some(t), Some(tint)) => match w.bitmap("generic_diffuse", "color3", t)? {
            Some(out) => w.tint_graph(tint, &out)?,
            None => w.colour("base_color", b.base_color)?,
        },
        (t, _) => w.value_or_texture("base_color", "generic_diffuse", "color3", t, |w| {
            w.colour("base_color", b.base_color)
        })?,
    }
    w.value_or_texture(
        "specular",
        "specular",
        "float",
        s.maps.get("specular"),
        |w| w.float("specular", b.specular),
    )?;
    w.float("specular_roughness", b.specular_roughness)?;
    w.float("specular_IOR", b.specular_ior)?;
    if b.transmission > 0.0 || s.maps.contains_key("transmission") {
        w.value_or_texture(
            "transmission",
            "transmission",
            "float",
            s.maps.get("transmission"),
            |w| w.float("transmission", b.transmission),
        )?;
        w.value_or_texture(
            "transmission_color",
            "transmission_color",
            "color3",
            s.maps.get("transmission_color"),
            |w| {
                w.colour("transmission_color", b.transmission_color)?;
                w.float("subsurface", b.subsurface)
            },
        )?;
    }
    if b.coat > 0.0 {
        w.float("coat", b.coat)?;
        w.float("coat_IOR", b.coat_ior)?;
        w.float("coat_roughness", b.coat_roughness)?;
    }
    if let Some(t) = s.maps.get("opacity")
        && let Some(out) = w.bitmap("opacity", "color3", t)?
    {
        let g = format!("{}_nodegraph", w.name);
        w.connect("opacity", "color3", &g, &out)?;
    }
    if b.emission > 0.0 {
        w.float("emission", b.emission)?;
        w.value_or_texture(
            "emission_color",
            "emission_color",
            "color3",
            s.maps.get("emission_color"),
            |w| w.colour("emission_color", b.emission_color),
        )?;
    }
    if s.bump > 0.0
        && let Some(t) = s.maps.get("normal")
    {
        let out = match t.class.as_str() {
            "GradientSchema" => w.gradient_normal(t, s.bump)?,
            "NoiseSchema" => w.noise_normal(t, s.bump)?,
            "UnifiedBitmapSchema" => w.bitmap_normal(t, s.bump)?,
            other => {
                w.messages.push(format!(
                    "normal: baking a {other} bump is not supported yet"
                ));
                None
            }
        };
        if let Some(out) = out {
            let g = format!("{}_nodegraph", w.name);
            w.connect("normal", "vector3", &g, &out)?;
        }
    }
    let thin = if b.thin_walled { "true" } else { "false" };
    w.input(w.shader, "thin_walled", "boolean", thin)?;
    let conversion = Conversion {
        name: w.name,
        document: w.doc,
        textures: Vec::new(),
        messages: w.messages,
    };
    Ok((conversion, w.baked))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::{Property, ValueType};

    fn prop(id: &str, ty: ValueType, value: &str) -> Property {
        Property::new(id, ty, None, value)
    }

    fn none(_: &Property) -> Option<Asset> {
        None
    }

    #[test]
    fn glossiness_table_and_modes() {
        assert_eq!(roughness_from_glossiness(0.0, 0), 1.0);
        assert_eq!(roughness_from_glossiness(1.0, 0), 0.0);
        assert_eq!(roughness_from_glossiness(0.25, 2), 0.75);
        // 1 - 0.5 = 0.5 is entry 10 exactly.
        assert_eq!(roughness_from_glossiness(0.5, 0), 0.155);
        // Halfway between entries 18 (0.5) and 19 (0.66).
        let r = roughness_from_glossiness(1.0 - 0.925, 0);
        assert!((r - 0.58).abs() < 1e-5, "{r}");
    }

    #[test]
    fn metalness_and_linearisation() {
        assert_eq!(metalness_from_reflectivity(0.15), 0.0);
        assert_eq!(metalness_from_reflectivity(0.7), 1.0);
        assert!((metalness_from_reflectivity(0.425) - 0.5).abs() < 1e-6);
        assert_eq!(linearise(-1.0, 2.4), 0.0);
        assert_eq!(linearise(0.04, 2.4), 0.04 / 12.92);
        assert_eq!(linearise(1.5, 2.4), 1.0);
        assert!((linearise(0.5, 2.4) - 0.214_041_14).abs() < 1e-6);
        assert_eq!(colour_mode_space(3), "g22_rec709");
        assert_eq!(colour_mode_space(4), "rec709_display");
        assert_eq!(colour_mode_space(2), "lin_rec709");
    }

    fn metal_generic() -> Asset {
        let mut a = Asset::new("GenericSchema", "Polished Steel");
        a.push(prop("generic_diffuse", ValueType::Vec4f, "0.5 0.5 0.5 1"));
        a.push(prop(
            "generic_reflectivity_at_0deg",
            ValueType::Double,
            "0.8",
        ));
        a.push(prop("generic_is_metal", ValueType::Boolean, "true"));
        a.push(prop("generic_glossiness", ValueType::Double, "0.75"));
        a.push(prop("generic_transparency", ValueType::Double, "0"));
        a
    }

    #[test]
    fn a_generic_metal_reads_into_the_block() {
        let s = read_generic(&metal_generic(), &none, 2).unwrap();
        assert_eq!(s.block.base_color, [0.5; 3]);
        assert_eq!(s.block.metalness, 1.0);
        assert_eq!(s.block.specular, 1.0);
        // Glossiness, read after reflectivity, sets both roughnesses.
        assert_eq!(s.block.specular_roughness, 0.25);
        assert_eq!(s.block.diffuse_roughness, 0.25);
        assert_eq!(s.block.transmission, 0.0);
        assert!(s.maps.is_empty());
    }

    #[test]
    fn transparency_turns_on_transmission_and_refraction() {
        let mut a = Asset::new("GenericSchema", "Water Glass");
        a.push(prop("generic_transparency", ValueType::Double, "0.6"));
        a.push(prop(
            "generic_refraction_translucency_weight",
            ValueType::Double,
            "0.3",
        ));
        a.push(prop("generic_refraction_index", ValueType::Double, "1.33"));
        let s = read_generic(&a, &none, 2).unwrap();
        assert!((s.block.transmission - 0.6).abs() < 1e-6);
        assert!((s.block.subsurface - 0.3).abs() < 1e-6);
        assert!(s.block.thin_walled);
        assert!((s.block.specular_ior - 1.33).abs() < 1e-6);
    }

    #[test]
    fn an_undeclared_property_fails_the_read() {
        let a = metal_generic();
        let p = Props::new(&a);
        assert!(p.float("generic_no_such_property").is_err());
    }

    #[test]
    fn glazing_swaps_colours_and_sets_its_constants() {
        let mut s = Surface {
            block: Block {
                base_color: [0.1, 0.2, 0.3],
                ..Block::default()
            },
            maps: BTreeMap::new(),
            bump: 0.0,
            tint: None,
        };
        let mut a = Asset::new("GlazingSchema", "Glass");
        a.push(prop("glazing_reflectance", ValueType::Double, "0.55"));
        adjust_for_class(&a, &mut s).unwrap();
        assert!(s.block.thin_walled);
        assert_eq!(s.block.transmission, 1.0);
        assert_eq!(s.block.specular_ior, 1.52);
        assert_eq!(s.block.transmission_color, [0.1, 0.2, 0.3]);
        assert_eq!(s.block.base_color, [1.0; 3]);
        assert!((s.block.metalness - 0.5).abs() < 1e-6);
    }

    #[test]
    fn the_document_has_the_shader_material_and_values() {
        let a = metal_generic();
        let (c, baked) = translate(&ConverterOptions::default(), &a, &none).unwrap();
        assert!(baked.is_empty());
        let text = c.document.write(false);
        assert!(text.contains("colorspace=\"lin_rec709\""));
        assert!(text.contains(&format!(
            "<standard_surface name=\"{}_shader\" type=\"surfaceshader\">",
            c.name
        )));
        assert!(text.contains("name=\"metalness\" type=\"float\" value=\"1\""));
        // Colour mode 2 linearises the untextured base colour with exponent 2.4.
        assert!(
            text.contains(
                "name=\"base_color\" type=\"color3\" value=\"0.214041, 0.214041, 0.214041\""
            ),
            "{text}"
        );
        assert!(text.contains("name=\"thin_walled\" type=\"boolean\" value=\"false\""));
        assert!(!text.contains("transmission"));
        assert!(!text.contains("nodegraph"));
    }

    #[test]
    fn a_diffuse_bitmap_becomes_a_graph_node() {
        let mut a = metal_generic();
        a.push(prop("generic_diffuse", ValueType::Link, "#tex"));
        let mut tex = Asset::new("UnifiedBitmapSchema", "tex");
        tex.push(prop(
            "unifiedbitmap_Bitmap",
            ValueType::String,
            "C:\\Maps\\wood.png",
        ));
        tex.push(prop("texture_URepeat", ValueType::Boolean, "true"));
        let resolve = |p: &Property| (p.value == "#tex").then(|| tex.clone());
        let (c, _) = translate(&ConverterOptions::default(), &a, &resolve).unwrap();
        let text = c.document.write(false);
        let n = &c.name;
        assert!(text.contains(&format!("<nodegraph name=\"{n}_nodegraph\">")));
        assert!(text.contains("<cw:bitmap name=\"generic_diffuse\" type=\"color3\">"));
        assert!(text.contains("value=\"C:/Maps/wood.png\" colorspace=\"srgb_texture\""));
        assert!(text.contains("name=\"uaddressmode\" type=\"string\" value=\"periodic\""));
        assert!(text.contains(&format!(
            "name=\"base_color\" type=\"color3\" nodegraph=\"{n}_nodegraph\" output=\"generic_diffuse_output\""
        )));
    }

    #[test]
    fn a_gradient_bump_is_baked_to_a_sixteen_bit_png() {
        let dir = std::env::temp_dir().join(format!("cw-stdsurf-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let mut a = metal_generic();
        a.push(prop("generic_bump_amount", ValueType::Double, "0.5"));
        a.push(prop("generic_bump_map", ValueType::Link, "#grad"));
        let mut g = Asset::new("GradientSchema", "grad");
        g.push(prop(
            "gradient_type",
            ValueType::String,
            "gradient_type_radial",
        ));
        let resolve = |p: &Property| (p.value == "#grad").then(|| g.clone());
        let options = ConverterOptions {
            output_directory: dir.to_string_lossy().into_owned(),
            bake_resolution: 16,
            ..ConverterOptions::default()
        };
        let (c, baked) = translate(&options, &a, &resolve).unwrap();
        assert_eq!(baked.len(), 1);
        assert!(
            baked[0]
                .path
                .ends_with("/gradient_type_radial_16normal_map.png")
        );
        let decoder = png::Decoder::new(std::io::BufReader::new(
            std::fs::File::open(&baked[0].path).unwrap(),
        ));
        let reader = decoder.read_info().unwrap();
        let info = reader.info();
        assert_eq!((info.width, info.height), (16, 16));
        assert_eq!(info.bit_depth, png::BitDepth::Sixteen);
        assert_eq!(info.color_type, png::ColorType::Rgb);
        let text = c.document.write(false);
        assert!(text.contains("<cw:normal_map name=\"normal_map\" type=\"vector3\">"));
        assert!(text.contains("output=\"normal_map_output\""));
        std::fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn a_noise_bump_is_baked_with_its_type_in_the_file_name() {
        let dir = std::env::temp_dir().join(format!("cw-stdsurf-noise-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let mut a = metal_generic();
        a.push(prop("generic_bump_amount", ValueType::Double, "0.3"));
        a.push(prop("generic_bump_map", ValueType::Link, "#noise"));
        let mut n = Asset::new("NoiseSchema", "noise");
        n.push(prop("noise_Type", ValueType::String, "noise_fractal"));
        n.push(prop("noise_Size", ValueType::Double, "2"));
        n.push(prop("noise_ThresholdHigh", ValueType::Double, "1"));
        n.push(prop("noise_Levels", ValueType::Double, "3"));
        let resolve = |p: &Property| (p.value == "#noise").then(|| n.clone());
        let options = ConverterOptions {
            output_directory: dir.to_string_lossy().into_owned(),
            bake_resolution: 16,
            ..ConverterOptions::default()
        };
        let (c, baked) = translate(&options, &a, &resolve).unwrap();
        assert_eq!(baked.len(), 1);
        assert!(baked[0].path.ends_with("/noise_fractal_16normal_map.png"));
        assert!(std::path::Path::new(&baked[0].path).exists());
        let text = c.document.write(false);
        assert!(text.contains("<cw:normal_map name=\"normal_map\" type=\"vector3\">"));
        assert!(text.contains("name=\"realworld_scale\" type=\"vector2\" value=\"1, 1\""));
        assert!(!c.messages.iter().any(|m| m.contains("not supported")));
        std::fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn a_bitmap_bump_is_baked_at_the_bitmap_size() {
        let dir = std::env::temp_dir().join(format!("cw-stdsurf-bmp-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let src = dir.join("bumps.png");
        let mut ramp = image::RgbImage::new(5, 3);
        for (x, _, px) in ramp.enumerate_pixels_mut() {
            let v = u8::try_from(x * 60).unwrap();
            *px = image::Rgb([v, v, v]);
        }
        ramp.save(&src).unwrap();
        let mut a = metal_generic();
        a.push(prop("generic_bump_amount", ValueType::Double, "0.4"));
        a.push(prop("generic_bump_map", ValueType::Link, "#bmp"));
        let mut b = Asset::new("UnifiedBitmapSchema", "bmp");
        b.push(prop(
            "unifiedbitmap_Bitmap",
            ValueType::String,
            &src.to_string_lossy(),
        ));
        let resolve = |p: &Property| (p.value == "#bmp").then(|| b.clone());
        let options = ConverterOptions {
            output_directory: dir.to_string_lossy().into_owned(),
            ..ConverterOptions::default()
        };
        let (c, baked) = translate(&options, &a, &resolve).unwrap();
        assert_eq!(baked.len(), 1);
        assert!(baked[0].path.ends_with("/bumps_normalmap.png"));
        let decoder = png::Decoder::new(std::io::BufReader::new(
            std::fs::File::open(&baked[0].path).unwrap(),
        ));
        let reader = decoder.read_info().unwrap();
        assert_eq!((reader.info().width, reader.info().height), (5, 3));
        let text = c.document.write(false);
        assert!(text.contains("name=\"normal_scale\" type=\"float\" value=\"0.4\""));
        assert!(!c.messages.iter().any(|m| m.contains("not supported")));
        std::fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn the_hardwood_tint_graph_blends_per_channel() {
        let mut tex = Asset::new("UnifiedBitmapSchema", "tex");
        tex.push(prop(
            "unifiedbitmap_Bitmap",
            ValueType::String,
            "/maps/oak.png",
        ));
        let s = Surface {
            block: Block::default(),
            maps: BTreeMap::from([("base_color", tex)]),
            bump: 0.0,
            tint: Some([0.9, 0.6, 0.3]),
        };
        let a = Asset::new("HardwoodSchema", "Oak");
        let (c, _) = write(&ConverterOptions::default(), &a, &s).unwrap();
        let text = c.document.write(false);
        assert!(text.contains("<nodegraph name=\"hardWoodTint_nodegraph\">"));
        for c in ["r", "g", "b"] {
            assert!(text.contains(&format!("name=\"ifgreater_than_factor{c}\"")));
            assert!(text.contains(&format!("name=\"double_minSrc_mul_minTint{c}\"")));
        }
        assert!(text.contains(
            "name=\"base_color\" type=\"color3\" nodegraph=\"hardWoodTint_nodegraph\" output=\"tint_color_result\""
        ));
    }

    #[test]
    fn a_ceramic_appearance_converts_through_its_generic_form() {
        let mut a = Asset::new("CeramicSchema", "Tile");
        a.push(prop("ceramic_color", ValueType::Double3, "0.2 0.4 0.6"));
        let (c, _) = translate(&ConverterOptions::default(), &a, &none).unwrap();
        assert!(c.document.write(false).contains("standard_surface"));
    }

    #[test]
    fn a_metal_appearance_converts_through_its_generic_form() {
        let mut a = Asset::new("MetalSchema", "Steel");
        a.push(prop("metal_type", ValueType::Integer, "2"));
        a.push(prop("metal_finish", ValueType::Integer, "0"));
        let (c, _) = translate(&ConverterOptions::default(), &a, &none).unwrap();
        assert!(c.document.write(false).contains("standard_surface"));
    }
}
