//! `Properties.dat` (document properties) and `ComponentReferenceData.json` (external component
//! references).

use std::fmt;

use serde::de::{self, Deserializer, MapAccess, Visitor};
use serde_json::Value;

use crate::codec::{Reader, put_count};
use crate::error::{F3dError, Result};

const PROPERTIES: &str = "Properties.dat";
const REFERENCES: &str = "ComponentReferenceData.json";

/// The JSON text an empty properties object is written as.
pub const EMPTY_PROPERTIES_JSON: &[u8] = b"{}";

/// Document properties: a `u32` byte count followed by that many bytes of UTF-8 JSON.
///
/// Two forms occur and both round-trip: an empty JSON object (`{}`) and no JSON at all (a count
/// of 0). Which keys a non-empty object can carry is not known, so the JSON is kept as text.
#[derive(Clone, Debug, PartialEq, Eq, Hash)]
pub struct Properties {
    /// The JSON text; empty for the form without JSON.
    pub json: Vec<u8>,
}

impl Default for Properties {
    /// The form written for a document without properties; see [`default_properties_json`].
    fn default() -> Self {
        Self {
            json: default_properties_json().to_vec(),
        }
    }
}

/// The JSON text a new document without properties gets: the empty object `{}`.
///
/// Both an empty object and no JSON at all occur in saved documents (212 against 9 of the
/// samples, the latter including the oldest); the empty object is the common form. Which form
/// the current build writes is not confirmed.
#[must_use]
pub const fn default_properties_json() -> &'static [u8] {
    EMPTY_PROPERTIES_JSON
}

impl Properties {
    /// Parse a whole `Properties.dat`.
    ///
    /// # Errors
    ///
    /// [`F3dError::Truncated`] or [`F3dError::TrailingData`].
    pub fn parse(data: &[u8]) -> Result<Self> {
        let mut r = Reader::new(data, PROPERTIES);
        let n = r.u32()? as usize;
        let json = r.bytes(n)?.to_vec();
        r.finish()?;
        Ok(Self { json })
    }

    /// Append the encoded properties to `out`.
    ///
    /// # Errors
    ///
    /// [`F3dError::Invalid`] when the text is longer than `u32::MAX` bytes.
    pub fn write(&self, out: &mut Vec<u8>) -> Result<()> {
        put_count(out, self.json.len(), PROPERTIES)?;
        out.extend_from_slice(&self.json);
        Ok(())
    }

    /// The encoded properties.
    ///
    /// # Errors
    ///
    /// As [`Self::write`].
    pub fn to_vec(&self) -> Result<Vec<u8>> {
        let mut out = Vec::with_capacity(4 + self.json.len());
        self.write(&mut out)?;
        Ok(out)
    }

    /// True for the form without JSON.
    #[must_use]
    pub fn is_absent(&self) -> bool {
        self.json.is_empty()
    }

    /// The JSON text, when it is valid UTF-8.
    #[must_use]
    pub fn as_str(&self) -> Option<&str> {
        std::str::from_utf8(&self.json).ok()
    }

    /// The parsed JSON value; `None` for the form without JSON.
    ///
    /// # Errors
    ///
    /// [`F3dError::Json`] when the text is not valid JSON.
    pub fn value(&self) -> Result<Option<Value>> {
        if self.json.is_empty() {
            return Ok(None);
        }
        serde_json::from_slice(&self.json)
            .map(Some)
            .map_err(|e| F3dError::Json(format!("{PROPERTIES}: {e}")))
    }
}

/// One external component reference.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct ComponentReference {
    /// The key: the referencing component's object id, as text.
    pub entity_id: String,
    /// `lineageURN`, when present.
    pub lineage_urn: Option<String>,
    /// `versionURN`, when present.
    pub version_urn: Option<String>,
    /// `versionNumber`, when present.
    pub version_number: Option<String>,
    /// `filetype`, when present.
    pub file_type: Option<String>,
    /// Any other members, in stored order.
    pub other: Vec<(String, Value)>,
}

impl ComponentReference {
    /// The key read as an object id, when it is a decimal number.
    #[must_use]
    pub fn object_id(&self) -> Option<u64> {
        self.entity_id.parse().ok()
    }

    /// Whether the entry is usable: Fusion only uses entries that carry a lineage URN.
    #[must_use]
    pub fn is_usable(&self) -> bool {
        self.lineage_urn.is_some()
    }
}

/// `ComponentReferenceData.json`: the document's external component references, kept as the
/// exact JSON text so that it round-trips byte for byte.
#[derive(Clone, Debug, PartialEq, Eq, Hash)]
pub struct ComponentReferenceData {
    /// The JSON text.
    pub json: Vec<u8>,
}

impl Default for ComponentReferenceData {
    /// No references: `{}`.
    fn default() -> Self {
        Self {
            json: b"{}".to_vec(),
        }
    }
}

/// Members of a reference entry that have their own fields, in the order
/// [`ComponentReferenceData::from_references`] writes them.
pub const REFERENCE_MEMBERS: [&str; 4] = ["lineageURN", "versionURN", "versionNumber", "filetype"];

impl ComponentReferenceData {
    /// Take the member's bytes as they are.
    #[must_use]
    pub fn parse(data: &[u8]) -> Self {
        Self {
            json: data.to_vec(),
        }
    }

    /// The encoded member (the JSON text).
    #[must_use]
    pub fn to_vec(&self) -> Vec<u8> {
        self.json.clone()
    }

    /// The references, in stored order.
    ///
    /// # Errors
    ///
    /// [`F3dError::Json`] when the text is not a JSON object of objects with string members.
    pub fn references(&self) -> Result<Vec<ComponentReference>> {
        let mut de = serde_json::Deserializer::from_slice(&self.json);
        let refs = de
            .deserialize_map(ReferencesVisitor)
            .and_then(|r| de.end().map(|()| r))
            .map_err(|e| F3dError::Json(format!("{REFERENCES}: {e}")))?;
        Ok(refs)
    }

    /// Encode `references` as compact JSON: one member per reference keyed by its entity id,
    /// each an object with the present [`REFERENCE_MEMBERS`] in that order followed by the
    /// other members. With no references the text is `{}`, as Fusion writes it.
    ///
    /// The formatting Fusion uses for a non-empty object (member order, whitespace) is not
    /// confirmed; see [`reference_json`].
    #[must_use]
    pub fn from_references(references: &[ComponentReference]) -> Self {
        Self {
            json: reference_json(references).into_bytes(),
        }
    }
}

/// The JSON text written for `references`: compact, entries in the given order, members in
/// [`REFERENCE_MEMBERS`] order then the others. Only the empty form (`{}`) is confirmed.
#[must_use]
pub fn reference_json(references: &[ComponentReference]) -> String {
    let mut out = String::from("{");
    for (i, r) in references.iter().enumerate() {
        if i > 0 {
            out.push(',');
        }
        out.push_str(&Value::String(r.entity_id.clone()).to_string());
        out.push_str(":{");
        let fixed = [
            &r.lineage_urn,
            &r.version_urn,
            &r.version_number,
            &r.file_type,
        ];
        let mut first = true;
        let mut member = |out: &mut String, key: &str, value: &Value| {
            if !first {
                out.push(',');
            }
            first = false;
            out.push_str(&Value::String(key.to_owned()).to_string());
            out.push(':');
            out.push_str(&value.to_string());
        };
        for (key, value) in REFERENCE_MEMBERS.iter().zip(fixed) {
            if let Some(v) = value {
                member(&mut out, key, &Value::String(v.clone()));
            }
        }
        for (key, value) in &r.other {
            member(&mut out, key, value);
        }
        out.push('}');
    }
    out.push('}');
    out
}

struct ReferencesVisitor;

impl<'de> Visitor<'de> for ReferencesVisitor {
    type Value = Vec<ComponentReference>;

    fn expecting(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str("an object of component reference objects")
    }

    fn visit_map<A: MapAccess<'de>>(self, mut map: A) -> Result<Self::Value, A::Error> {
        let mut out = Vec::new();
        while let Some(entity_id) = map.next_key::<String>()? {
            let mut r = map.next_value_seed(EntrySeed)?;
            r.entity_id = entity_id;
            out.push(r);
        }
        Ok(out)
    }
}

struct EntrySeed;

impl<'de> de::DeserializeSeed<'de> for EntrySeed {
    type Value = ComponentReference;

    fn deserialize<D: Deserializer<'de>>(self, d: D) -> Result<Self::Value, D::Error> {
        d.deserialize_map(self)
    }
}

impl<'de> Visitor<'de> for EntrySeed {
    type Value = ComponentReference;

    fn expecting(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str("a component reference object")
    }

    fn visit_map<A: MapAccess<'de>>(self, mut map: A) -> Result<Self::Value, A::Error> {
        let mut r = ComponentReference::default();
        while let Some(key) = map.next_key::<String>()? {
            let value: Value = map.next_value()?;
            let slot = match key.as_str() {
                "lineageURN" => &mut r.lineage_urn,
                "versionURN" => &mut r.version_urn,
                "versionNumber" => &mut r.version_number,
                "filetype" => &mut r.file_type,
                _ => {
                    r.other.push((key, value));
                    continue;
                }
            };
            match value {
                Value::String(s) => *slot = Some(s),
                other => {
                    return Err(de::Error::custom(format!(
                        "member {key:?} is not a string: {other}"
                    )));
                }
            }
        }
        Ok(r)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn both_property_forms_round_trip() {
        for bytes in [&b"\x02\0\0\0{}"[..], b"\0\0\0\0"] {
            let p = Properties::parse(bytes).unwrap();
            assert_eq!(p.to_vec().unwrap(), bytes);
        }
        assert!(Properties::parse(b"\0\0\0\0").unwrap().is_absent());
        assert_eq!(
            Properties::parse(b"\x02\0\0\0{}").unwrap().value().unwrap(),
            Some(serde_json::json!({}))
        );
        assert!(Properties::parse(b"\x03\0\0\0{}").is_err());
        assert!(Properties::parse(b"\x01\0\0\0{}").is_err());
        assert_eq!(Properties::default().to_vec().unwrap(), b"\x02\0\0\0{}");
    }

    #[test]
    fn references_parse_in_order_and_re_encode() {
        let text = br#"{"42":{"lineageURN":"urn:a","versionURN":"urn:b","versionNumber":"3","filetype":"design"},"7":{"versionURN":"x","extra":1}}"#;
        let data = ComponentReferenceData::parse(text);
        let refs = data.references().unwrap();
        assert_eq!(refs.len(), 2);
        assert_eq!(refs[0].object_id(), Some(42));
        assert!(refs[0].is_usable());
        assert!(!refs[1].is_usable());
        assert_eq!(refs[1].other, [("extra".to_owned(), serde_json::json!(1))]);
        assert_eq!(ComponentReferenceData::from_references(&refs).json, text);
        assert_eq!(ComponentReferenceData::from_references(&[]).json, b"{}");
        assert!(ComponentReferenceData::parse(b"[]").references().is_err());
        assert!(
            ComponentReferenceData::parse(br#"{"1":{"lineageURN":2}}"#)
                .references()
                .is_err()
        );
    }
}
