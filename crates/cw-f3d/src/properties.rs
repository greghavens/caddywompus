//! `Properties.dat` (document properties) and `ComponentReferenceData.json` (external component
//! references).

use std::collections::HashSet;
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
/// A document saved by the application stores the empty object; the export path stores no
/// JSON at all (an empty length-prefixed text), which is why both forms occur in saved
/// documents. Reading and rewriting keep whichever form is stored.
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

    /// Whether the entry is usable: cw-f3d's check for the presence of a lineage URN.
    #[must_use]
    pub fn is_usable(&self) -> bool {
        self.lineage_urn.is_some()
    }
}

/// `ComponentReferenceData.json`: the document's external component references, kept as the
/// JSON text read from the member. Writing re-serialises it compactly in stored order
/// ([`Self::to_vec`]), as the application does on every save.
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
pub const REFERENCE_MEMBERS: [&str; 4] = ["versionURN", "versionNumber", "lineageURN", "filetype"];

impl ComponentReferenceData {
    /// Take the member's bytes as they are.
    #[must_use]
    pub fn parse(data: &[u8]) -> Self {
        Self {
            json: data.to_vec(),
        }
    }

    /// The encoded member: the JSON text re-serialised compactly with its member order kept
    /// ([`compact_json`]), so whitespace is dropped and escapes are normalised. Text that is
    /// not valid JSON (which [`crate::F3dDocument::check`] reports) is written as it is.
    #[must_use]
    pub fn to_vec(&self) -> Vec<u8> {
        compact_json(&self.json).unwrap_or_else(|_| self.json.clone())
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
    /// other members. With no references the text is `{}`.
    ///
    /// # Errors
    ///
    /// As [`reference_json`].
    pub fn from_references(references: &[ComponentReference]) -> Result<Self> {
        Ok(Self {
            json: reference_json(references)?.into_bytes(),
        })
    }
}

/// The JSON text written for `references`: compact (no whitespace), entries in the given
/// order keyed by the entity id, members in [`REFERENCE_MEMBERS`] order (`versionURN`,
/// `versionNumber`, `lineageURN`, `filetype`, each only when present) then the others. Strings
/// escape quote, backslash and control characters and keep `/` and non-ASCII text as they are.
///
/// # Errors
///
/// [`F3dError::Json`] when two references have the same entity id, or a reference repeats a
/// member name (an `other` member named like one of [`REFERENCE_MEMBERS`] or like another
/// `other` member): JSON object keys must be unique.
pub fn reference_json(references: &[ComponentReference]) -> Result<String> {
    let duplicate = |what: String| Err(F3dError::Json(format!("{REFERENCES}: duplicate {what}")));
    let mut ids = HashSet::new();
    for r in references {
        if !ids.insert(r.entity_id.as_str()) {
            return duplicate(format!("entity id {:?}", r.entity_id));
        }
        let mut keys: HashSet<&str> = REFERENCE_MEMBERS.into_iter().collect();
        if let Some((key, _)) = r.other.iter().find(|(key, _)| !keys.insert(key)) {
            return duplicate(format!("member {key:?} of entity {:?}", r.entity_id));
        }
    }
    let mut out = String::from("{");
    for (i, r) in references.iter().enumerate() {
        if i > 0 {
            out.push(',');
        }
        out.push_str(&Value::String(r.entity_id.clone()).to_string());
        out.push_str(":{");
        let fixed = [
            &r.version_urn,
            &r.version_number,
            &r.lineage_urn,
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
    Ok(out)
}

/// Re-serialise the JSON text `json` compactly, keeping member order: no whitespace between
/// tokens, strings escaped as [`reference_json`] escapes them (quote, backslash and control
/// characters; `/` and non-ASCII text as they are).
///
/// # Errors
///
/// [`F3dError::Json`] when `json` is not one valid JSON value.
pub fn compact_json(json: &[u8]) -> Result<Vec<u8>> {
    let mut out = String::new();
    let mut de = serde_json::Deserializer::from_slice(json);
    de::DeserializeSeed::deserialize(Compact(&mut out), &mut de)
        .and_then(|()| de.end())
        .map_err(|e| F3dError::Json(format!("{REFERENCES}: {e}")))?;
    Ok(out.into_bytes())
}

/// Writes the value it deserialises to the string, compactly and in input order.
struct Compact<'s>(&'s mut String);

impl Compact<'_> {
    fn push_json<T: serde::Serialize, E: de::Error>(&mut self, value: &T) -> Result<(), E> {
        let text = serde_json::to_string(value).map_err(E::custom)?;
        self.0.push_str(&text);
        Ok(())
    }
}

impl<'de> de::DeserializeSeed<'de> for Compact<'_> {
    type Value = ();

    fn deserialize<D: Deserializer<'de>>(self, d: D) -> Result<(), D::Error> {
        d.deserialize_any(self)
    }
}

impl<'de> Visitor<'de> for Compact<'_> {
    type Value = ();

    fn expecting(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str("a JSON value")
    }

    fn visit_unit<E: de::Error>(self) -> Result<(), E> {
        self.0.push_str("null");
        Ok(())
    }

    fn visit_bool<E: de::Error>(self, v: bool) -> Result<(), E> {
        self.0.push_str(if v { "true" } else { "false" });
        Ok(())
    }

    fn visit_i64<E: de::Error>(mut self, v: i64) -> Result<(), E> {
        self.push_json(&v)
    }

    fn visit_u64<E: de::Error>(mut self, v: u64) -> Result<(), E> {
        self.push_json(&v)
    }

    fn visit_f64<E: de::Error>(mut self, v: f64) -> Result<(), E> {
        self.push_json(&v)
    }

    fn visit_str<E: de::Error>(mut self, v: &str) -> Result<(), E> {
        self.push_json(&v)
    }

    fn visit_seq<A: de::SeqAccess<'de>>(self, mut seq: A) -> Result<(), A::Error> {
        self.0.push('[');
        let mut first = true;
        while seq
            .next_element_seed(Separated(&mut *self.0, &mut first))?
            .is_some()
        {}
        self.0.push(']');
        Ok(())
    }

    fn visit_map<A: MapAccess<'de>>(mut self, mut map: A) -> Result<(), A::Error> {
        self.0.push('{');
        let mut first = true;
        while let Some(key) = map.next_key::<String>()? {
            if !first {
                self.0.push(',');
            }
            first = false;
            self.push_json(&key)?;
            self.0.push(':');
            map.next_value_seed(Compact(&mut *self.0))?;
        }
        self.0.push('}');
        Ok(())
    }
}

/// An array element: a comma before every element but the first, then the element.
struct Separated<'s, 'f>(&'s mut String, &'f mut bool);

impl<'de> de::DeserializeSeed<'de> for Separated<'_, '_> {
    type Value = ();

    fn deserialize<D: Deserializer<'de>>(self, d: D) -> Result<(), D::Error> {
        if !*self.1 {
            self.0.push(',');
        }
        *self.1 = false;
        d.deserialize_any(Compact(self.0))
    }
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
    fn stored_references_are_written_compactly_in_stored_order() {
        let stored = ComponentReferenceData::parse(
            b"{ \"1\" : {},\n \"2\": {\"filetype\": \"a\\/b\", \"versionURN\" : [1, 2.5, true, null, \"\\u00e9\"]}}",
        );
        assert_eq!(
            stored.to_vec(),
            r#"{"1":{},"2":{"filetype":"a/b","versionURN":[1,2.5,true,null,"é"]}}"#.as_bytes()
        );
        // Control characters, quotes and backslashes stay escaped.
        assert_eq!(
            compact_json(br#"{"k":"a\"b\\c\n"}"#).unwrap(),
            br#"{"k":"a\"b\\c\n"}"#
        );
        assert!(compact_json(b"{").is_err());
        assert!(compact_json(b"{} {}").is_err());
        // Text that is not JSON is written as it is.
        assert_eq!(ComponentReferenceData::parse(b"{").to_vec(), b"{");
    }

    #[test]
    fn references_parse_in_order_and_re_encode() {
        let text = br#"{"42":{"versionURN":"urn:b","versionNumber":"3","lineageURN":"urn:a","filetype":"design"},"7":{"versionURN":"x","extra":1}}"#;
        let data = ComponentReferenceData::parse(text);
        let refs = data.references().unwrap();
        assert_eq!(refs.len(), 2);
        assert_eq!(refs[0].object_id(), Some(42));
        assert!(refs[0].is_usable());
        assert!(!refs[1].is_usable());
        assert_eq!(refs[1].other, [("extra".to_owned(), serde_json::json!(1))]);
        assert_eq!(
            ComponentReferenceData::from_references(&refs).unwrap().json,
            text
        );
        assert_eq!(
            ComponentReferenceData::from_references(&[]).unwrap().json,
            b"{}"
        );
        // Keys must be unique.
        let twice = [refs[0].clone(), refs[0].clone()];
        assert!(ComponentReferenceData::from_references(&twice).is_err());
        let mut clash = refs[1].clone();
        clash
            .other
            .push(("lineageURN".into(), serde_json::json!("x")));
        assert!(ComponentReferenceData::from_references(&[clash]).is_err());
        let mut repeated = refs[1].clone();
        repeated.other.push(("extra".into(), serde_json::json!(2)));
        assert!(ComponentReferenceData::from_references(&[repeated]).is_err());
        assert!(ComponentReferenceData::parse(b"[]").references().is_err());
        assert!(
            ComponentReferenceData::parse(br#"{"1":{"lineageURN":2}}"#)
                .references()
                .is_err()
        );
    }
}
