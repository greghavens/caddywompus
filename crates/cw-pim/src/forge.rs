//! Product-data asset JSON: an asset with string attributes and typed components, read and
//! written as the original does through its cJSON layer ([`crate::cjson`]).
//!
//! Reading never fails on valid JSON: every key is looked up ignoring ASCII case, first
//! match winning, and a missing or non-string field reads as empty. Attributes, components
//! (keyed by their `name`) and properties go into sorted maps keyed by exact bytes, where a
//! repeated key keeps the last value. `createdBy`, `lastModifiedBy`, `space` and
//! `collectionId` are read but never written.
//!
//! The full form is an object with `id`, `revisionId`, `type`, `attributes` (an object of
//! strings) and `components` (an array of `{name, type, properties}`, where `properties`
//! maps each property name to `{type, value}`), each map in ascending byte order. Entries
//! are set through case-insensitive lookups, so keys that differ only in case merge into
//! the first spelling with the last value. The compact form keeps only the components named
//! `deleted`, `rowDefinition` and `tableDefinition`, each reduced to its `id`, `rowName`
//! and `tableName` values, the deleted one marked `"deleted": true`.

use std::collections::BTreeMap;

use crate::cjson::{CJson, eq_ignore_case};

/// The property type whose compact value is an integer.
pub const INT32_TYPE: &str = "Int32";

/// The components kept by the compact form.
pub const COMPACT_COMPONENTS: [&str; 3] = ["deleted", "rowDefinition", "tableDefinition"];

/// The properties kept by the compact form, in written order.
pub const COMPACT_PROPERTIES: [&str; 3] = ["id", "rowName", "tableName"];

/// A user stamp: `{userId, date, serviceId}`.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
#[allow(missing_docs)]
pub struct UserStamp {
    pub user_id: Vec<u8>,
    pub date: Vec<u8>,
    pub service_id: Vec<u8>,
}

/// One typed property value.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct ForgeProperty {
    /// The property type id.
    pub type_id: Vec<u8>,
    /// The stored value; `None` when the record has none.
    pub value: Option<CJson>,
}

/// One component of an asset.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct ForgeComponent {
    /// The component type id.
    pub type_id: Vec<u8>,
    /// The properties by name.
    pub properties: BTreeMap<Vec<u8>, ForgeProperty>,
}

/// A product-data asset.
#[derive(Clone, Debug, Default, PartialEq)]
#[allow(missing_docs)]
pub struct ForgeAsset {
    pub id: Vec<u8>,
    pub revision_id: Vec<u8>,
    pub type_id: Vec<u8>,
    /// Read only; never written.
    pub collection_id: Vec<u8>,
    /// Read only; never written.
    pub created_by: UserStamp,
    /// Read only; never written.
    pub last_modified_by: UserStamp,
    /// The space id; read only, never written.
    pub space_id: Vec<u8>,
    /// String attributes by name.
    pub attributes: BTreeMap<Vec<u8>, Vec<u8>>,
    /// The components by name.
    pub components: BTreeMap<Vec<u8>, ForgeComponent>,
}

fn text(v: Option<&CJson>) -> Vec<u8> {
    v.and_then(CJson::as_bytes).unwrap_or_default().to_vec()
}

fn stamp(v: Option<&CJson>) -> UserStamp {
    match v {
        Some(s) => UserStamp {
            user_id: text(s.get("userId")),
            date: text(s.get("date")),
            service_id: text(s.get("serviceId")),
        },
        None => UserStamp::default(),
    }
}

fn members(v: Option<&CJson>) -> &[(Vec<u8>, CJson)] {
    match v {
        Some(CJson::Object(m)) => m,
        _ => &[],
    }
}

/// Sets `key` in an object being written: an existing key equal ignoring ASCII case keeps
/// its spelling and place and takes the new value.
fn set_ci(out: &mut Vec<(Vec<u8>, CJson)>, key: &[u8], value: CJson) {
    match out.iter_mut().find(|(k, _)| eq_ignore_case(k, key)) {
        Some(slot) => slot.1 = value,
        None => out.push((key.to_vec(), value)),
    }
}

impl ForgeProperty {
    fn full_json(&self) -> CJson {
        let mut m = vec![(b"type".to_vec(), CJson::Str(self.type_id.clone()))];
        if let Some(v) = &self.value {
            m.push((b"value".to_vec(), v.clone()));
        }
        CJson::Object(m)
    }

    /// The compact value. `Int32`: a number without a fractional part, clamped to the
    /// 32-bit range; anything else 0. Other types: the value when it is a string, else
    /// empty.
    pub fn compact_value(&self) -> CJson {
        if self.type_id == INT32_TYPE.as_bytes() {
            let n = match self.value {
                Some(CJson::Number(d)) if d.is_finite() && d.fract() == 0.0 => {
                    d.clamp(f64::from(i32::MIN), f64::from(i32::MAX))
                }
                _ => 0.0,
            };
            return CJson::Number(n);
        }
        match &self.value {
            Some(CJson::Str(s)) => CJson::Str(s.clone()),
            _ => CJson::Str(Vec::new()),
        }
    }
}

impl ForgeAsset {
    /// Reads an asset; `None` only when the text is not valid JSON.
    pub fn from_json(bytes: &[u8]) -> Option<Self> {
        let root = CJson::parse(bytes)?;
        let mut asset = ForgeAsset {
            id: text(root.get("id")),
            revision_id: text(root.get("revisionId")),
            type_id: text(root.get("type")),
            collection_id: text(root.get("collectionId")),
            created_by: stamp(root.get("createdBy")),
            last_modified_by: stamp(root.get("lastModifiedBy")),
            space_id: root
                .get("space")
                .map(|s| text(s.get("id")))
                .unwrap_or_default(),
            ..Default::default()
        };
        for (k, v) in members(root.get("attributes")) {
            asset
                .attributes
                .insert(k.clone(), v.as_bytes().unwrap_or_default().to_vec());
        }
        if let Some(CJson::Array(items)) = root.get("components") {
            for c in items {
                let mut component = ForgeComponent {
                    type_id: text(c.get("type")),
                    properties: BTreeMap::new(),
                };
                for (k, p) in members(c.get("properties")) {
                    component.properties.insert(
                        k.clone(),
                        ForgeProperty {
                            type_id: text(p.get("type")),
                            value: p.get("value").cloned(),
                        },
                    );
                }
                asset.components.insert(text(c.get("name")), component);
            }
        }
        Some(asset)
    }

    /// The full form.
    pub fn to_json(&self) -> Vec<u8> {
        let mut attributes = Vec::new();
        for (k, v) in &self.attributes {
            set_ci(&mut attributes, k, CJson::Str(v.clone()));
        }
        let components = self
            .components
            .iter()
            .map(|(name, c)| {
                let mut props = Vec::new();
                for (k, p) in &c.properties {
                    set_ci(&mut props, k, p.full_json());
                }
                CJson::Object(vec![
                    (b"name".to_vec(), CJson::Str(name.clone())),
                    (b"type".to_vec(), CJson::Str(c.type_id.clone())),
                    (b"properties".to_vec(), CJson::Object(props)),
                ])
            })
            .collect();
        CJson::Object(vec![
            (b"id".to_vec(), CJson::Str(self.id.clone())),
            (b"revisionId".to_vec(), CJson::Str(self.revision_id.clone())),
            (b"type".to_vec(), CJson::Str(self.type_id.clone())),
            (b"attributes".to_vec(), CJson::Object(attributes)),
            (b"components".to_vec(), CJson::Array(components)),
        ])
        .print()
    }

    /// The compact form.
    pub fn to_compact_json(&self) -> Vec<u8> {
        let items = self
            .components
            .iter()
            .filter(|(name, _)| COMPACT_COMPONENTS.iter().any(|n| n.as_bytes() == *name))
            .map(|(name, c)| {
                let mut m: Vec<(Vec<u8>, CJson)> = COMPACT_PROPERTIES
                    .iter()
                    .filter_map(|p| {
                        c.properties
                            .get(p.as_bytes())
                            .map(|prop| (p.as_bytes().to_vec(), prop.compact_value()))
                    })
                    .collect();
                if name == b"deleted" {
                    m.push((b"deleted".to_vec(), CJson::Bool(true)));
                }
                CJson::Object(m)
            })
            .collect();
        CJson::Array(items).print()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const SAMPLE: &str = r#"{
        "ID": "a1", "revisionId": "r7", "type": "autodesk.product:asset-1.0.0",
        "createdBy": {"userId": "u1", "date": 5, "serviceId": "s"},
        "space": {"id": "sp"}, "collectionId": "c3", "id": "ignored",
        "attributes": {"zName": "Bracket", "aKind": "part", "n": 3, "zName": "Arm"},
        "components": [
            {"name": "props", "type": "autodesk.product:components.props-1.0.0",
             "properties": {
                "quantity": {"type": "Int32", "value": 4},
                "partNumber": {"TYPE": "String", "value": "PN-1"},
                "mass": {"type": "Float64", "value": 1.25},
                "noValue": {"type": "String"}
             }},
            {"name": "rowDefinition", "type": "t", "properties": {
                "rowName": {"type": "String", "value": "Small"},
                "id": {"type": "Int32", "value": 4.0},
                "other": {"type": "String", "value": "x"}}},
            {"name": "deleted", "type": "t", "properties": {
                "id": {"type": "Int32", "value": 1e12}}},
            {"name": "tableDefinition", "type": "t", "properties": {
                "tableName": {"type": "String", "value": 7}}}
        ]
    }"#;

    #[test]
    fn reads_leniently_case_insensitively_and_into_sorted_maps() {
        let a = ForgeAsset::from_json(SAMPLE.as_bytes()).unwrap();
        assert_eq!(a.id, b"a1");
        assert_eq!(a.created_by.user_id, b"u1");
        assert_eq!(a.created_by.date, b"");
        assert_eq!(a.space_id, b"sp");
        assert_eq!(a.attributes.get(&b"zName"[..]), Some(&b"Arm".to_vec()));
        assert_eq!(a.attributes.get(&b"n"[..]), Some(&Vec::new()));
        let props = &a.components[&b"props"[..]].properties;
        assert_eq!(props[&b"partNumber"[..]].type_id, b"String");
        assert_eq!(props[&b"noValue"[..]].value, None);
        assert!(ForgeAsset::from_json(b"[1]").is_some());
        assert!(ForgeAsset::from_json(b"{").is_none());
    }

    #[test]
    fn full_form_is_sorted_and_omits_read_only_keys() {
        let a = ForgeAsset::from_json(SAMPLE.as_bytes()).unwrap();
        let text = String::from_utf8(a.to_json()).unwrap();
        assert!(text.starts_with(
            r#"{"id":"a1","revisionId":"r7","type":"autodesk.product:asset-1.0.0","attributes":{"aKind":"part","n":"","zName":"Arm"},"components":[{"name":"deleted","#
        ), "{text}");
        assert!(text.contains(
            r#"{"name":"props","type":"autodesk.product:components.props-1.0.0","properties":{"mass":{"type":"Float64","value":1.25},"noValue":{"type":"String"},"partNumber":{"type":"String","value":"PN-1"},"quantity":{"type":"Int32","value":4}}}"#
        ), "{text}");
        assert!(!text.contains("createdBy") && !text.contains("collectionId"));
        assert_eq!(
            ForgeAsset::from_json(text.as_bytes()).unwrap().components,
            a.components
        );
    }

    #[test]
    fn case_variants_merge_on_write() {
        let mut a = ForgeAsset::default();
        a.attributes.insert(b"A".to_vec(), b"1".to_vec());
        a.attributes.insert(b"a".to_vec(), b"2".to_vec());
        let text = String::from_utf8(a.to_json()).unwrap();
        assert!(text.contains(r#""attributes":{"A":"2"}"#), "{text}");
    }

    #[test]
    fn compact_form_keeps_only_table_components_and_properties() {
        let a = ForgeAsset::from_json(SAMPLE.as_bytes()).unwrap();
        assert_eq!(
            String::from_utf8(a.to_compact_json()).unwrap(),
            r#"[{"id":2147483647,"deleted":true},{"id":4,"rowName":"Small"},{"tableName":""}]"#
        );
    }

    #[test]
    fn int32_compact_values() {
        let p = |v: Option<CJson>| ForgeProperty {
            type_id: INT32_TYPE.as_bytes().to_vec(),
            value: v,
        };
        assert_eq!(
            p(Some(CJson::Number(-1e12))).compact_value(),
            CJson::Number(f64::from(i32::MIN))
        );
        assert_eq!(
            p(Some(CJson::Number(2.5))).compact_value(),
            CJson::Number(0.0)
        );
        assert_eq!(
            p(Some(CJson::Str(b"4".to_vec()))).compact_value(),
            CJson::Number(0.0)
        );
        assert_eq!(p(None).compact_value(), CJson::Number(0.0));
        let s = ForgeProperty {
            type_id: b"int32".to_vec(),
            value: Some(CJson::Number(3.0)),
        };
        assert_eq!(s.compact_value(), CJson::Str(Vec::new()));
    }
}
