//! Product-data asset JSON: an asset with string attributes and typed components.
//!
//! The full form is an object with, in order, `id`, `revisionId`, `type`, `attributes` (an
//! object of string values) and `components` (an array of `{name, type, properties}`, where
//! `properties` maps each property name to `{type, value}`). The compact form is only the
//! components array, each component reduced to its properties with bare values: an integer
//! for `Int32` properties, a string otherwise. Reading accepts the full form plus the
//! optional `createdBy` and `collectionId` keys. Key order is kept in both directions.

use std::fmt;

use serde::Deserialize;
use serde::de::{MapAccess, Visitor};

/// The property type whose compact value is an integer.
pub const INT32_TYPE: &str = "Int32";

/// A map that keeps its keys in document order.
#[derive(Clone, Debug, PartialEq)]
pub struct OrderedMap<V>(pub Vec<(String, V)>);

impl<V> Default for OrderedMap<V> {
    fn default() -> Self {
        Self(Vec::new())
    }
}

impl<V> OrderedMap<V> {
    /// The value of a key.
    pub fn get(&self, key: &str) -> Option<&V> {
        self.0.iter().find(|(k, _)| k == key).map(|(_, v)| v)
    }

    /// Sets a key, replacing an existing value in place or appending a new key.
    pub fn insert(&mut self, key: &str, value: V) {
        match self.0.iter_mut().find(|(k, _)| k == key) {
            Some(slot) => slot.1 = value,
            None => self.0.push((key.to_string(), value)),
        }
    }
}

impl<'de, V: Deserialize<'de>> Deserialize<'de> for OrderedMap<V> {
    fn deserialize<D: serde::Deserializer<'de>>(deserializer: D) -> Result<Self, D::Error> {
        struct OrderedVisitor<V>(std::marker::PhantomData<V>);
        impl<'de, V: Deserialize<'de>> Visitor<'de> for OrderedVisitor<V> {
            type Value = OrderedMap<V>;
            fn expecting(&self, f: &mut fmt::Formatter) -> fmt::Result {
                f.write_str("an object")
            }
            fn visit_map<A: MapAccess<'de>>(self, mut map: A) -> Result<Self::Value, A::Error> {
                let mut out = Vec::new();
                while let Some((k, v)) = map.next_entry::<String, V>()? {
                    out.push((k, v));
                }
                Ok(OrderedMap(out))
            }
        }
        deserializer.deserialize_map(OrderedVisitor(std::marker::PhantomData))
    }
}

/// One typed property value.
#[derive(Clone, Debug, PartialEq, Deserialize)]
pub struct ForgeProperty {
    /// The property type id.
    #[serde(rename = "type")]
    pub type_id: String,
    /// The stored value.
    pub value: serde_json::Value,
}

/// One component of an asset.
#[derive(Clone, Debug, PartialEq, Deserialize)]
pub struct ForgeComponent {
    /// The component name.
    pub name: String,
    /// The component type id.
    #[serde(rename = "type")]
    pub type_id: String,
    /// The properties by name.
    #[serde(default)]
    pub properties: OrderedMap<ForgeProperty>,
}

/// A product-data asset.
#[derive(Clone, Debug, Default, PartialEq, Deserialize)]
pub struct ForgeAsset {
    /// The asset id.
    #[serde(default)]
    pub id: String,
    /// The revision id.
    #[serde(default, rename = "revisionId")]
    pub revision_id: String,
    /// The asset type id.
    #[serde(default, rename = "type")]
    pub type_id: String,
    /// Who created the asset (read only; never written).
    #[serde(default, rename = "createdBy")]
    pub created_by: Option<String>,
    /// The collection the asset belongs to (read only; never written).
    #[serde(default, rename = "collectionId")]
    pub collection_id: Option<String>,
    /// String attributes by name.
    #[serde(default)]
    pub attributes: OrderedMap<String>,
    /// The components.
    #[serde(default)]
    pub components: Vec<ForgeComponent>,
}

fn quoted(text: &str) -> String {
    serde_json::to_string(text).unwrap_or_else(|_| "\"\"".into())
}

fn object<'a>(entries: impl Iterator<Item = (&'a str, String)>) -> String {
    let body: Vec<String> = entries.map(|(k, v)| format!("{}:{v}", quoted(k))).collect();
    format!("{{{}}}", body.join(","))
}

impl ForgeProperty {
    fn full_json(&self) -> String {
        object(
            [
                ("type", quoted(&self.type_id)),
                ("value", self.value.to_string()),
            ]
            .into_iter(),
        )
    }

    /// The compact value: an integer for `Int32`, otherwise a string (a string value as is,
    /// any other value as its JSON text).
    pub fn compact_value(&self) -> serde_json::Value {
        if self.type_id == INT32_TYPE
            && let Some(i) = self.value.as_i64()
        {
            return serde_json::Value::from(i);
        }
        match &self.value {
            serde_json::Value::String(s) => serde_json::Value::String(s.clone()),
            other => serde_json::Value::String(other.to_string()),
        }
    }
}

impl ForgeComponent {
    fn full_json(&self) -> String {
        let props = object(
            self.properties
                .0
                .iter()
                .map(|(k, p)| (k.as_str(), p.full_json())),
        );
        object(
            [
                ("name", quoted(&self.name)),
                ("type", quoted(&self.type_id)),
                ("properties", props),
            ]
            .into_iter(),
        )
    }

    fn compact_json(&self) -> String {
        object(
            self.properties
                .0
                .iter()
                .map(|(k, p)| (k.as_str(), p.compact_value().to_string())),
        )
    }
}

impl ForgeAsset {
    /// Reads an asset from its JSON text.
    pub fn from_json(text: &str) -> Result<Self, serde_json::Error> {
        serde_json::from_str(text)
    }

    /// The full JSON form.
    pub fn to_json(&self) -> String {
        let attributes = object(
            self.attributes
                .0
                .iter()
                .map(|(k, v)| (k.as_str(), quoted(v))),
        );
        let components: Vec<String> = self.components.iter().map(|c| c.full_json()).collect();
        object(
            [
                ("id", quoted(&self.id)),
                ("revisionId", quoted(&self.revision_id)),
                ("type", quoted(&self.type_id)),
                ("attributes", attributes),
                ("components", format!("[{}]", components.join(","))),
            ]
            .into_iter(),
        )
    }

    /// The compact JSON form: the components array with bare property values.
    pub fn to_compact_json(&self) -> String {
        let components: Vec<String> = self.components.iter().map(|c| c.compact_json()).collect();
        format!("[{}]", components.join(","))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const SAMPLE: &str = r#"{
        "id": "a1", "revisionId": "r7", "type": "autodesk.product:asset-1.0.0",
        "createdBy": "someone", "collectionId": "c3",
        "attributes": {"zName": "Bracket", "aKind": "part"},
        "components": [
            {"name": "props", "type": "autodesk.product:components.props-1.0.0",
             "properties": {
                "quantity": {"type": "Int32", "value": 4},
                "partNumber": {"type": "String", "value": "PN-1"},
                "mass": {"type": "Float64", "value": 1.25}
             }}
        ]
    }"#;

    #[test]
    fn reads_and_writes_the_full_form_in_order() {
        let asset = ForgeAsset::from_json(SAMPLE).unwrap();
        assert_eq!(asset.created_by.as_deref(), Some("someone"));
        assert_eq!(
            asset.attributes.get("aKind").map(String::as_str),
            Some("part")
        );
        assert_eq!(
            asset.to_json(),
            concat!(
                r#"{"id":"a1","revisionId":"r7","type":"autodesk.product:asset-1.0.0","#,
                r#""attributes":{"zName":"Bracket","aKind":"part"},"components":[{"name":"props","#,
                r#""type":"autodesk.product:components.props-1.0.0","properties":{"#,
                r#""quantity":{"type":"Int32","value":4},"partNumber":{"type":"String","value":"PN-1"},"#,
                r#""mass":{"type":"Float64","value":1.25}}}]}"#
            )
        );
        assert_eq!(
            ForgeAsset::from_json(&asset.to_json()).unwrap().components,
            asset.components
        );
    }

    #[test]
    fn compact_form_has_bare_values() {
        let asset = ForgeAsset::from_json(SAMPLE).unwrap();
        assert_eq!(
            asset.to_compact_json(),
            r#"[{"quantity":4,"partNumber":"PN-1","mass":"1.25"}]"#
        );
    }

    #[test]
    fn missing_sections_default_to_empty_and_insert_keeps_order() {
        let mut asset = ForgeAsset::from_json(r#"{"type":"t"}"#).unwrap();
        asset.attributes.insert("b", "1".into());
        asset.attributes.insert("a", "2".into());
        asset.attributes.insert("b", "3".into());
        assert_eq!(
            asset.to_json(),
            r#"{"id":"","revisionId":"","type":"t","attributes":{"b":"3","a":"2"},"components":[]}"#
        );
        assert!(ForgeAsset::from_json("[1]").is_err());
    }
}
