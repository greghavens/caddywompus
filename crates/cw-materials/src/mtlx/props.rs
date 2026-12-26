//! A read view of an asset as the converter sees it: every property its schema chain
//! declares exists, with the declared default when the asset does not store a value, and
//! choice properties read as their identifiers.
//!
//! The typed getters fail with `Invalid property specified` when the property does not
//! exist or does not hold a value of the asked type, so a conversion that reads a property
//! the schema does not declare fails as a whole.

use std::collections::BTreeMap;
use std::sync::OnceLock;

use super::{MtlxError, Result};
use crate::model::{Asset, Property, ValueType};
use crate::native::native_catalog;
use crate::store::{Schema, SchemaProperty, chain_properties};

/// The message of a failed property read.
pub const INVALID_PROPERTY: &str = "Invalid property specified";

fn invalid() -> MtlxError {
    MtlxError::Exception(INVALID_PROPERTY.into())
}

/// The appearance schemas by uid, loaded once from the embedded native catalogue.
#[must_use]
pub fn appearance_schemas() -> &'static BTreeMap<String, Schema> {
    static SCHEMAS: OnceLock<BTreeMap<String, Schema>> = OnceLock::new();
    SCHEMAS.get_or_init(|| {
        let mut out = BTreeMap::new();
        if let Ok(catalog) = native_catalog() {
            for store in &catalog.stores {
                for s in store.store.schemas() {
                    out.entry(s.uid.clone()).or_insert_with(|| s.clone());
                }
            }
        }
        out
    })
}

/// The schema uid of an asset class: the class with a `Schema` suffix.
#[must_use]
pub fn schema_uid(class: &str) -> String {
    if class.ends_with("Schema") {
        class.to_string()
    } else {
        format!("{class}Schema")
    }
}

/// A unit-bearing value: the stored unit token, or the schema's unit.
#[derive(Debug, Clone, PartialEq)]
pub struct Measured {
    /// The value.
    pub value: f64,
    /// The unit token (`inch`, `ft`, ...), when the property has one.
    pub unit: Option<String>,
}

/// The view of one asset.
#[derive(Debug, Clone)]
pub struct Props<'a> {
    /// The asset.
    pub asset: &'a Asset,
    decls: BTreeMap<&'a str, &'a SchemaProperty>,
}

fn color_default(d: &SchemaProperty) -> Option<[f64; 4]> {
    let c = |k: &str| d.attr(k).and_then(|v| v.trim().parse::<f64>().ok());
    Some([c("valR")?, c("valG")?, c("valB")?, c("valA").unwrap_or(1.0)])
}

impl<'a> Props<'a> {
    /// The view of an asset with its class's schema chain (no defaults when the class has no
    /// known schema).
    #[must_use]
    pub fn new(asset: &'a Asset) -> Self {
        Self::with_schemas(asset, appearance_schemas())
    }

    /// The view of an asset with a given schema table.
    #[must_use]
    pub fn with_schemas(asset: &'a Asset, schemas: &'a BTreeMap<String, Schema>) -> Self {
        let decls = chain_properties(schemas, &schema_uid(&asset.class))
            .map(|v| v.into_iter().map(|p| (p.id.as_str(), p)).collect())
            .unwrap_or_default();
        Self { asset, decls }
    }

    /// The schema uid of the asset (`GradientSchema`, ...).
    #[must_use]
    pub fn schema(&self) -> String {
        schema_uid(&self.asset.class)
    }

    /// The declaration of a property in the schema chain.
    #[must_use]
    pub fn decl(&self, id: &str) -> Option<&'a SchemaProperty> {
        self.decls.get(id).copied()
    }

    /// The stored plain value of a property.
    #[must_use]
    pub fn plain(&self, id: &str) -> Option<&'a Property> {
        self.asset
            .all_of(id)
            .find(|p| p.value_type != ValueType::Link)
    }

    /// The stored connection of a property.
    #[must_use]
    pub fn link(&self, id: &str) -> Option<&'a Property> {
        self.asset
            .all_of(id)
            .find(|p| p.value_type == ValueType::Link)
    }

    /// Whether the property exists with a usable value: declared by the schema or stored;
    /// a text property must be non-empty.
    #[must_use]
    pub fn has(&self, id: &str) -> bool {
        let text_kind = |k: &str| matches!(k, "String" | "TextureURI" | "Reference");
        if let Some(p) = self.plain(id) {
            let text = matches!(p.value_type, ValueType::String)
                || self.decl(id).is_some_and(|d| text_kind(&d.kind));
            return !text || !p.value.is_empty();
        }
        if self.link(id).is_some() {
            return true;
        }
        match self.decl(id) {
            Some(d) if text_kind(&d.kind) => d.attr("val").is_some_and(|v| !v.is_empty()),
            Some(_) => true,
            None => false,
        }
    }

    /// A number (float, double, integer, distance).
    ///
    /// # Errors
    /// The property does not exist or is not a number.
    pub fn float(&self, id: &str) -> Result<f32> {
        Ok(self.measured(id)?.value as f32)
    }

    /// A number with its unit.
    ///
    /// # Errors
    /// The property does not exist or is not a number.
    pub fn measured(&self, id: &str) -> Result<Measured> {
        if let Some(p) = self.plain(id) {
            let v = p.as_f64().ok_or_else(invalid)?;
            let unit = p.unit_token.clone().or_else(|| {
                self.decl(id)
                    .and_then(|d| d.attr("unit"))
                    .map(str::to_string)
            });
            return Ok(Measured { value: v, unit });
        }
        let d = self.decl(id).ok_or_else(invalid)?;
        if !matches!(d.kind.as_str(), "Float" | "Double" | "Integer" | "Distance") {
            return Err(invalid());
        }
        let v = d
            .attr("val")
            .and_then(|v| v.trim().parse().ok())
            .ok_or_else(invalid)?;
        Ok(Measured {
            value: v,
            unit: d.attr("unit").map(str::to_string),
        })
    }

    /// Whether a number carries a unit.
    #[must_use]
    pub fn has_unit(&self, id: &str) -> bool {
        self.measured(id).is_ok_and(|m| m.unit.is_some())
    }

    /// A colour (its first three channels).
    ///
    /// # Errors
    /// The property does not exist or is not a colour.
    pub fn color(&self, id: &str) -> Result<[f32; 3]> {
        if let Some(p) = self.plain(id) {
            let c = match p.value_type {
                ValueType::Vec4f => {
                    let ch = p.vec4f_channels().ok_or_else(invalid)?;
                    [ch[0], ch[1], ch[2]]
                }
                ValueType::Double3 => p.double3_channels().ok_or_else(invalid)?.map(Some),
                _ => return Err(invalid()),
            };
            return Ok(c.map(|x| x.unwrap_or(0.0) as f32));
        }
        let d = self.decl(id).ok_or_else(invalid)?;
        if d.kind != "Color" {
            return Err(invalid());
        }
        let c = color_default(d).ok_or_else(invalid)?;
        Ok([c[0] as f32, c[1] as f32, c[2] as f32])
    }

    /// A boolean.
    ///
    /// # Errors
    /// The property does not exist or is not a boolean.
    pub fn boolean(&self, id: &str) -> Result<bool> {
        let text = match self.plain(id) {
            Some(p) => p.value.trim().to_string(),
            None => {
                let d = self.decl(id).ok_or_else(invalid)?;
                if d.kind != "Boolean" {
                    return Err(invalid());
                }
                d.attr("val").unwrap_or_default().trim().to_string()
            }
        };
        match text.as_str() {
            "true" | "1" => Ok(true),
            "false" | "0" => Ok(false),
            _ => Err(invalid()),
        }
    }

    /// An integer: the stored value, or the declared default (a choice identifier given as
    /// the default is turned into its value).
    ///
    /// # Errors
    /// The property does not exist or is not an integer.
    pub fn integer(&self, id: &str) -> Result<i64> {
        if let Some(p) = self.plain(id) {
            return p.value.trim().parse().map_err(|_| invalid());
        }
        let d = self.decl(id).ok_or_else(invalid)?;
        let v = d.attr("val").unwrap_or_default().trim();
        if let Ok(n) = v.parse() {
            return Ok(n);
        }
        d.children
            .iter()
            .find(|c| c.name == "ChoiceValue" && c.attr("id") == Some(v))
            .and_then(|c| c.attr("val"))
            .and_then(|x| x.trim().parse().ok())
            .ok_or_else(invalid)
    }

    /// A text value.
    ///
    /// # Errors
    /// The property does not exist.
    pub fn text(&self, id: &str) -> Result<String> {
        if let Some(p) = self.plain(id) {
            return Ok(p.value.clone());
        }
        let d = self.decl(id).ok_or_else(invalid)?;
        Ok(d.attr("val").unwrap_or_default().to_string())
    }

    /// A choice as its identifier: a stored integer is matched with the declaration's
    /// `ChoiceValue` entries; a stored identifier is returned as it is.
    ///
    /// # Errors
    /// The property does not exist.
    pub fn choice(&self, id: &str) -> Result<String> {
        let Some(p) = self.plain(id) else {
            let d = self.decl(id).ok_or_else(invalid)?;
            return Ok(d.attr("val").unwrap_or_default().to_string());
        };
        let raw = p.value.trim();
        if let Ok(code) = raw.parse::<i64>()
            && let Some(d) = self.decl(id)
            && let Some(c) = d.children.iter().find(|c| {
                c.name == "ChoiceValue"
                    && c.attr("val").and_then(|v| v.trim().parse::<i64>().ok()) == Some(code)
            })
        {
            return Ok(c.attr("id").unwrap_or_default().to_string());
        }
        Ok(raw.to_string())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::Unit;

    #[test]
    fn defaults_choices_and_units() {
        let mut a = Asset::new("Water", "W");
        a.push(Property::new("water_type", ValueType::Integer, None, "2"));
        let p = Props::new(&a);
        assert_eq!(p.choice("water_type").unwrap(), "water_river");
        assert!(p.has("water_type"));
        assert!(!p.has("no_such_property"));
        assert_eq!(
            p.float("no_such_property").unwrap_err().to_string(),
            INVALID_PROPERTY
        );

        let g = Asset::new("Generic", "G");
        let p = Props::new(&g);
        assert_eq!(p.color("generic_diffuse").unwrap(), [0.315; 3]);
        assert_eq!(p.float("generic_glossiness").unwrap(), 0.5);
        assert!(!p.boolean("generic_is_metal").unwrap());

        let mut t = Asset::new("UnifiedBitmap", "T");
        t.push(Property::new(
            "texture_RealWorldScaleX",
            ValueType::Double,
            Some(Unit::Ft),
            "2",
        ));
        let p = Props::new(&t);
        let m = p.measured("texture_RealWorldScaleX").unwrap();
        assert_eq!((m.value, m.unit.as_deref()), (2.0, Some("ft")));
        let m = p.measured("texture_RealWorldScaleY").unwrap();
        assert_eq!((m.value, m.unit.as_deref()), (12.0, Some("Inch")));
        assert!(!p.has_unit("texture_WAngle"));
        assert!(!p.has("unifiedbitmap_Bitmap"));
    }
}
