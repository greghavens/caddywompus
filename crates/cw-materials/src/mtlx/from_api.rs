//! Appearances of the Materials API as converter input: an [`ApiAsset`] becomes the asset
//! record [`super::convert::MaterialXConverter::translate`] reads, its connected textures
//! become link properties, and [`ApiTextures`] resolves those links.

use std::collections::BTreeMap;

use super::convert::TextureResolver;
use crate::api::asset::{ApiAsset, PropValue};
use crate::model::{Asset, Property, Unit, ValueType};

/// The textures connected to a converted appearance, by the link value that names them.
#[derive(Debug, Clone, Default)]
pub struct ApiTextures {
    by_link: BTreeMap<String, Asset>,
}

impl ApiTextures {
    /// The resolver the converter calls for a link property.
    pub fn resolver(&self) -> Box<TextureResolver<'_>> {
        Box::new(move |p: &Property| self.by_link.get(&p.value).cloned())
    }
}

fn number(x: f64) -> String {
    format!("{x:?}")
}

fn plain(id: &str, value_type: ValueType, value: String, unit: Option<&str>) -> Property {
    Property {
        id: id.to_owned(),
        value_type,
        unit: unit.and_then(Unit::from_token),
        unit_token: unit.map(str::to_owned),
        value,
    }
}

fn convert(a: &ApiAsset, textures: &mut ApiTextures, prefix: &str) -> Asset {
    let mut out = Asset::new(a.schema.clone(), a.id.clone());
    for p in &a.properties {
        let unit_token = p.unit.as_deref().map(str::to_ascii_lowercase);
        let unit = unit_token.as_deref();
        let value = match &p.value {
            PropValue::Str(s) => Some((ValueType::String, s.clone())),
            PropValue::Bool(b) => Some((ValueType::Boolean, b.to_string())),
            PropValue::Ints(v) if v.len() == 1 => Some((ValueType::Integer, v[0].to_string())),
            PropValue::Floats(v) if v.len() == 1 => Some((ValueType::Double, number(v[0]))),
            PropValue::Colors(v) if v.len() == 1 => {
                let c = v[0];
                Some((
                    ValueType::Vec4f,
                    format!(
                        "{} {} {} {}",
                        number(c[0]),
                        number(c[1]),
                        number(c[2]),
                        number(c[3])
                    ),
                ))
            }
            PropValue::Choice(i) => {
                let id = p
                    .choices
                    .iter()
                    .find(|c| c.stored == *i)
                    .map_or_else(|| i.to_string(), |c| c.identifier.clone());
                Some((ValueType::String, id))
            }
            _ => None,
        };
        if let Some((t, v)) = value {
            out.push(plain(&p.id, t, v, unit));
        }
        if let Some(c) = p.connection.as_ref().filter(|c| c.is_active()) {
            let tex = &c.assets[0];
            let link = format!("#{prefix}{}", p.id);
            let child = convert(tex, textures, &format!("{prefix}{}/", p.id));
            textures.by_link.insert(link.clone(), child);
            out.push(plain(&p.id, ValueType::Link, link, None));
        }
    }
    out
}

/// The asset record of an appearance, named `name`, with its connected textures.
#[must_use]
pub fn appearance_asset(a: &ApiAsset, name: &str) -> (Asset, ApiTextures) {
    let mut textures = ApiTextures::default();
    let mut asset = convert(a, &mut textures, "");
    name.clone_into(&mut asset.name);
    let ui = a.name.to_string_lossy();
    asset.push(plain("UIName", ValueType::String, ui, None));
    (asset, textures)
}
