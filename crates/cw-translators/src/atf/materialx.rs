//! MaterialX standard surfaces carried by neutral style nodes.
//! The extension identifier is local to this pipeline. Its payload is plain XML.
use super::{ExtensionDataContent, RenderStyle, Rgba};
use cw_materials::mtlx::{
    MtlxError, Result,
    document::{Document, ElemId, ReadOptions},
};
use std::collections::BTreeMap;

pub const TYPE_ID: &str = "cw.materialx.document";
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum Channel {
    Diffuse,
    Specular,
    Emission,
    Opacity,
    Normal,
    Bump,
}
impl Channel {
    fn names(self) -> (&'static str, &'static str) {
        match self {
            Self::Diffuse => ("base_color", "generic_diffuse"),
            Self::Specular => ("specular_color", "generic_specular"),
            Self::Emission => ("emission_color", "generic_emission"),
            Self::Opacity => ("opacity", "generic_opacity"),
            Self::Normal | Self::Bump => ("normal", "generic_normal"),
        }
    }
}
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Address {
    Clamp,
    Mirror,
    #[default]
    Periodic,
}
impl Address {
    pub fn name(self) -> &'static str {
        match self {
            Self::Clamp => "clamp",
            Self::Mirror => "mirror",
            Self::Periodic => "periodic",
        }
    }
    fn parse(v: &str) -> Self {
        match v {
            "clamp" => Self::Clamp,
            "mirror" => Self::Mirror,
            _ => Self::Periodic,
        }
    }
}
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Texture {
    pub file: String,
    pub u: Address,
    pub v: Address,
}
#[derive(Clone, Debug, PartialEq)]
pub struct Surface {
    pub diffuse: [f32; 3],
    pub specular_color: [f32; 3],
    pub specular: f32,
    pub glossiness: Option<f32>,
    pub emission: [f32; 3],
    pub opacity: [f32; 3],
    pub transmission: f32,
    pub textures: BTreeMap<Channel, Texture>,
}
impl From<&RenderStyle> for Surface {
    fn from(style: &RenderStyle) -> Self {
        let [r, g, b, a] = style.color.to_unit().map(|c| c as f32);
        let mut textures = BTreeMap::new();
        if let Some(file) = &style.texture {
            textures.insert(
                Channel::Diffuse,
                Texture {
                    file: file.clone(),
                    ..Default::default()
                },
            );
        }
        Self {
            diffuse: [r, g, b],
            specular_color: [1.; 3],
            specular: 0.,
            glossiness: None,
            emission: [0.; 3],
            opacity: [a; 3],
            transmission: 0.,
            textures,
        }
    }
}
fn node(d: &mut Document, category: &str, name: &str, ty: &str) -> Result<ElemId> {
    let id = d.add_child(d.root(), category, name)?;
    d.set_attribute(id, "type", ty);
    Ok(id)
}
fn literal(d: &mut Document, parent: ElemId, name: &str, ty: &str, v: &str) -> Result<()> {
    let input = d.add_input(parent, name, ty)?;
    d.set_attribute(input, "value", v);
    Ok(())
}
fn link(d: &mut Document, parent: ElemId, name: &str, ty: &str, source: ElemId) -> Result<()> {
    let input = d.add_input(parent, name, ty)?;
    let key = d.name(source).to_owned();
    d.set_attribute(input, "nodename", &key);
    Ok(())
}
fn image(d: &mut Document, channel: Channel, texture: &Texture) -> Result<ElemId> {
    let ty = match channel {
        Channel::Bump => "float",
        Channel::Normal => "vector3",
        _ => "color3",
    };
    let id = node(d, "image", channel.names().1, ty)?;
    literal(d, id, "file", "filename", &texture.file)?;
    literal(d, id, "uaddressmode", "string", texture.u.name())?;
    literal(d, id, "vaddressmode", "string", texture.v.name())?;
    Ok(id)
}
fn bytes(rgb: [f32; 3]) -> [u8; 3] {
    rgb.map(|v| (v.clamp(0., 1.) * 255.).round() as u8)
}
impl Surface {
    pub fn style(&self) -> RenderStyle {
        let [r, g, b] = bytes(self.diffuse);
        let alpha = self.opacity.iter().sum::<f32>() / 3. * (1. - self.transmission);
        RenderStyle {
            color: Rgba {
                r,
                g,
                b,
                a: bytes([alpha; 3])[0],
            },
            texture: self.textures.get(&Channel::Diffuse).map(|t| t.file.clone()),
        }
    }
    pub fn document(&self) -> Result<Document> {
        let mut d = Document::new();
        d.set_attribute(d.root(), "colorspace", "lin_rec709");
        let shader = node(&mut d, "standard_surface", "surface", "surfaceshader")?;
        for (name, v) in [
            ("specular", Some(self.specular)),
            ("specular_roughness", self.glossiness.map(|g| 1. - g)),
            ("emission", Some(1.)),
            (
                "transmission",
                (self.transmission != 0.).then_some(self.transmission),
            ),
        ] {
            if let Some(v) = v {
                literal(&mut d, shader, name, "float", &v.to_string())?;
            }
        }
        for (channel, rgb) in [
            (Channel::Diffuse, self.diffuse),
            (Channel::Specular, self.specular_color),
            (Channel::Opacity, self.opacity),
            (Channel::Emission, self.emission),
        ] {
            let name = channel.names().0;
            if let Some(texture) = self.textures.get(&channel).filter(|t| !t.file.is_empty()) {
                let src = image(&mut d, channel, texture)?;
                link(&mut d, shader, name, "color3", src)?;
            } else {
                literal(
                    &mut d,
                    shader,
                    name,
                    "color3",
                    &rgb.map(|c| c.to_string()).join(", "),
                )?;
            }
        }
        for channel in [Channel::Normal, Channel::Bump] {
            let Some(texture) = self.textures.get(&channel).filter(|t| !t.file.is_empty()) else {
                continue;
            };
            let mut src = image(&mut d, channel, texture)?;
            if channel == Channel::Bump {
                let height = node(&mut d, "heighttonormal", "bump_normal", "vector3")?;
                link(&mut d, height, "in", "float", src)?;
                src = height;
            }
            let normal = node(&mut d, "normalmap", "generic_normal_output", "vector3")?;
            link(&mut d, normal, "in", "vector3", src)?;
            link(&mut d, shader, "normal", "vector3", normal)?;
            break;
        }
        let Rgba { r, g, b, a } = self.style().color;
        let material = node(
            &mut d,
            "surfacematerial",
            &format!("RGBMaterial_{r}_{g}_{b}_{a}"),
            "material",
        )?;
        link(&mut d, material, "surfaceshader", "surfaceshader", shader)?;
        Ok(d)
    }
    pub fn content(&self) -> Result<ExtensionDataContent> {
        let mut content =
            ExtensionDataContent::new(TYPE_ID, self.document()?.write(false).into_bytes());
        content.file_references = self.textures.values().map(|v| v.file.clone()).collect();
        Ok(content)
    }
    pub fn read(data: &[u8]) -> Result<Self> {
        let d = Document::read(data, &ReadOptions::default())?;
        let input = |node, name| {
            d.input(node, name)
                .map_or("", |id| d.attribute(id, "value"))
        };
        let source = |node, name| d.node(d.root(), d.attribute(d.input(node, name)?, "nodename"));
        let shader = d
            .children_of(d.root(), "surfacematerial")
            .iter()
            .find_map(|&m| source(m, "surfaceshader"))
            .filter(|&n| d.category(n) == "standard_surface")
            .or_else(|| d.children_of(d.root(), "standard_surface").first().copied())
            .ok_or_else(|| MtlxError::Exception("missing standard surface".into()))?;
        let scalar = |name| {
            input(shader, name)
                .trim()
                .parse::<f32>()
                .ok()
                .filter(|v| v.is_finite())
        };
        let mut textures = BTreeMap::new();
        let mut color = |channel: Channel, fallback: [f32; 3]| {
            let name = channel.names().0;
            if let Some(src) = source(shader, name)
                && let Some(t) = read_image(&d, src)
            {
                textures.insert(channel, t);
            }
            let values: Vec<_> = input(shader, name)
                .split(',')
                .map(|s| s.trim().parse::<f32>())
                .collect::<std::result::Result<_, _>>()
                .unwrap_or_default();
            match values.as_slice() {
                [r, g, b] if values.iter().all(|v| v.is_finite()) => [*r, *g, *b],
                [v] if v.is_finite() => [*v; 3],
                _ => fallback,
            }
        };
        let diffuse = color(Channel::Diffuse, [1.; 3]);
        let specular_color = color(Channel::Specular, [1.; 3]);
        let opacity = color(Channel::Opacity, [1.; 3]);
        let emission =
            color(Channel::Emission, [0.; 3]).map(|v| v * scalar("emission").unwrap_or(1.));
        if let Some(mut src) = source(shader, "normal") {
            let mut channel = Channel::Normal;
            if d.category(src) == "normalmap" {
                src = source(src, "in").unwrap_or(src);
            }
            if d.category(src) == "heighttonormal" {
                channel = Channel::Bump;
                src = source(src, "in").unwrap_or(src);
            }
            if let Some(t) = read_image(&d, src) {
                textures.insert(channel, t);
            }
        }
        Ok(Self {
            diffuse,
            specular_color,
            opacity,
            emission,
            specular: scalar("specular").unwrap_or_default(),
            glossiness: scalar("specular_roughness").map(|v| 1. - v),
            transmission: scalar("transmission").unwrap_or_default(),
            textures,
        })
    }
}
fn read_image(d: &Document, id: ElemId) -> Option<Texture> {
    if d.category(id) != "image" {
        return None;
    }
    let get = |name| d.input(id, name).map_or("", |i| d.attribute(i, "value"));
    let file = get("file");
    (!file.is_empty()).then(|| Texture {
        file: file.into(),
        u: Address::parse(get("uaddressmode")),
        v: Address::parse(get("vaddressmode")),
    })
}
