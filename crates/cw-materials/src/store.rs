//! The content store behind a native library (`slib/content/<store>/data`).
//!
//! The `data` file is a flat run of records, each a length-prefixed key followed by a
//! length-prefixed value (lengths are little-endian `u32`). Three kinds of key occur:
//!
//! - `schema/<name>.xml`: an asset schema as an XML document;
//! - `asset/<id>`: one serialised asset;
//! - `libinfo`: the library GUID as a length-prefixed string.
//!
//! An asset value starts with eight header fields in a fixed order (base schema, UI name,
//! keyword list, category list, description, thumbnail list, version GUID, hidden flag).
//! The remaining properties of the schema chain follow in byte order of their ids, leaving
//! out the header fields, read-only properties and the two map-channel properties that are
//! never stored. A property declared with connected assets is followed by its connection:
//! an enabled byte and a list of connected asset names. A `Reference` property stores only
//! its connection.
//!
//! [`Store::to_bytes`] writes the same layout, so a store reads back byte for byte.

use std::collections::BTreeMap;

use crate::error::{MaterialsError, Result};
use crate::xmlmini::{self, Node};

/// The eight header fields every asset stores first, in stored order.
pub const HEADER_FIELDS: [&str; 8] = [
    "BaseSchema",
    "UIName",
    "keyword",
    "category",
    "description",
    "thumbnail",
    "VersionGUID",
    "Hidden",
];

/// Properties that are never stored, whatever their schema says.
pub const UNSTORED: [&str; 2] = ["texture_MapChannel", "unifiedbitmap_MapChannel"];

/// One property declaration of a schema.
#[derive(Debug, Clone, PartialEq)]
pub struct SchemaProperty {
    /// The property id.
    pub id: String,
    /// The element name: `String`, `Float`, `Choice`, `Reference`, ...
    pub kind: String,
    /// The declaration's attributes, in document order.
    pub attrs: Vec<(String, String)>,
    /// Child elements (`ChoiceValue` entries, `Bounds`), in document order.
    pub children: Vec<Node>,
}

impl SchemaProperty {
    /// An attribute of the declaration.
    #[must_use]
    pub fn attr(&self, key: &str) -> Option<&str> {
        self.attrs
            .iter()
            .find(|(k, _)| k == key)
            .map(|(_, v)| v.as_str())
    }

    /// Whether the property is read-only (and so never stored).
    #[must_use]
    pub fn is_read_only(&self) -> bool {
        self.attr("readonly") == Some("true")
    }

    /// Whether the property can carry connected assets.
    #[must_use]
    pub fn allows_connections(&self) -> bool {
        self.attr("allowconnectedassets").is_some()
    }

    /// Whether the property holds several values.
    #[must_use]
    pub fn is_multiple(&self) -> bool {
        self.attr("allowmultiplevalues") == Some("true")
    }

    /// Whether the property belongs to the definition data (the header fields).
    #[must_use]
    pub fn is_definition_data(&self) -> bool {
        self.attr("definitionIteratorData") == Some("true")
    }

    /// Whether a numeric value is stored with a unit code.
    #[must_use]
    pub fn has_unit(&self) -> bool {
        self.attr("unit").is_some()
    }
}

/// A parsed schema document.
#[derive(Debug, Clone, PartialEq)]
pub struct Schema {
    /// The schema's own name (`UID`).
    pub uid: String,
    /// The schema it extends, if any (`Base`).
    pub base: Option<String>,
    /// Its own property declarations, in document order.
    pub properties: Vec<SchemaProperty>,
    /// Alternative names for properties (`alias`, then the property id), in document order.
    /// An alias is not stored.
    pub aliases: Vec<(String, String)>,
    /// The document as stored.
    pub source: Vec<u8>,
}

impl Schema {
    /// Parse a schema document.
    ///
    /// # Errors
    /// The document is not well-formed or has no `UID`.
    pub fn parse(source: &[u8]) -> Result<Self> {
        let root = xmlmini::parse_document(source)?;
        let val = |n: &Node| n.attr("val").unwrap_or("").to_owned();
        let uid = root
            .children_named("UID")
            .next()
            .map(val)
            .ok_or_else(|| MaterialsError::MalformedDocument("schema without UID".into()))?;
        let base = root.children_named("Base").next().map(val);
        let properties = root
            .children
            .iter()
            .filter(|c| c.name != "ChoiceValue" && c.name != "PropertyAlias")
            .filter_map(|c| {
                c.attr("id").map(|id| SchemaProperty {
                    id: id.to_owned(),
                    kind: c.name.clone(),
                    attrs: c.attrs.clone(),
                    children: c.children.clone(),
                })
            })
            .collect();
        let aliases = root
            .children_named("PropertyAlias")
            .map(|c| {
                (
                    c.attr("alias").unwrap_or("").to_owned(),
                    c.attr("id").unwrap_or("").to_owned(),
                )
            })
            .collect();
        Ok(Self {
            uid,
            base,
            properties,
            aliases,
            source: source.to_vec(),
        })
    }
}

/// One stored value.
#[derive(Debug, Clone, PartialEq)]
pub enum StoreValue {
    /// `String`, `Uuid`, `URL`, `ui` and `implementation` values.
    Text(String),
    /// A `TextureURI` value: a list of strings.
    TextList(Vec<String>),
    /// `Integer` and `Choice` values.
    Int(i32),
    /// A `Boolean` value, as the stored byte.
    Bool(u8),
    /// A `Float` or `Distance` value without a unit.
    Number(f64),
    /// A `Float` or `Distance` value with its unit code.
    Measured {
        /// The stored unit code.
        unit: u32,
        /// The value in that unit.
        value: f64,
    },
    /// A `Color` value (r, g, b, a).
    Color([f64; 4]),
    /// A `Vector3` value.
    Vector([f64; 3]),
    /// A multi-valued property.
    Multi(Vec<StoreValue>),
    /// A texture value in a library package: a one-byte count, then that many paths.
    PackageTexture(Vec<String>),
}

/// A property's connected assets.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Connection {
    /// The stored enabled byte.
    pub enabled: u8,
    /// Connected asset names, in stored order.
    pub assets: Vec<String>,
}

/// One stored property.
#[derive(Debug, Clone, PartialEq)]
pub struct StoreProperty {
    /// The property id.
    pub id: String,
    /// Its value; `None` for a `Reference`, which stores only its connection.
    pub value: Option<StoreValue>,
    /// Its connection, for properties that allow connected assets.
    pub connection: Option<Connection>,
}

/// One stored asset.
#[derive(Debug, Clone, PartialEq)]
pub struct StoreAsset {
    /// The asset id (the record key after `asset/`).
    pub id: String,
    /// The asset's schema.
    pub base_schema: String,
    /// The UI name.
    pub ui_name: String,
    /// Keywords.
    pub keywords: Vec<String>,
    /// Categories.
    pub categories: Vec<String>,
    /// Description.
    pub description: String,
    /// Thumbnail paths.
    pub thumbnails: Vec<String>,
    /// Version GUID.
    pub version_guid: String,
    /// The stored hidden byte.
    pub hidden: u8,
    /// The remaining properties, in stored order.
    pub properties: Vec<StoreProperty>,
}

impl StoreAsset {
    /// The stored property with this id.
    #[must_use]
    pub fn property(&self, id: &str) -> Option<&StoreProperty> {
        self.properties.iter().find(|p| p.id == id)
    }
}

/// One record of a store, in file order.
#[derive(Debug, Clone, PartialEq)]
pub enum Record {
    /// A schema document.
    Schema(Schema),
    /// An asset.
    Asset(StoreAsset),
    /// The library GUID.
    LibInfo(String),
}

/// A whole content store.
#[derive(Debug, Clone, PartialEq)]
pub struct Store {
    /// The records in file order.
    pub records: Vec<Record>,
}

pub(crate) struct Reader<'a> {
    pub(crate) data: &'a [u8],
    pub(crate) pos: usize,
}

impl<'a> Reader<'a> {
    pub(crate) fn take(&mut self, n: usize) -> Result<&'a [u8]> {
        let end = self
            .pos
            .checked_add(n)
            .filter(|&e| e <= self.data.len())
            .ok_or(MaterialsError::OutOfBounds {
                offset: self.pos as u64,
                field: "store record",
                length: n as u64,
                file_len: self.data.len() as u64,
            })?;
        let s = &self.data[self.pos..end];
        self.pos = end;
        Ok(s)
    }
    pub(crate) fn u8(&mut self) -> Result<u8> {
        Ok(self.take(1)?[0])
    }
    pub(crate) fn u32(&mut self) -> Result<u32> {
        let b = self.take(4)?;
        Ok(u32::from_le_bytes([b[0], b[1], b[2], b[3]]))
    }
    pub(crate) fn f64(&mut self) -> Result<f64> {
        let mut a = [0u8; 8];
        a.copy_from_slice(self.take(8)?);
        Ok(f64::from_le_bytes(a))
    }
    pub(crate) fn bytes(&mut self) -> Result<&'a [u8]> {
        let n = self.u32()? as usize;
        self.take(n)
    }
    pub(crate) fn string(&mut self) -> Result<String> {
        let b = self.bytes()?;
        String::from_utf8(b.to_vec())
            .map_err(|e| MaterialsError::MalformedDocument(format!("store text is not UTF-8: {e}")))
    }
    pub(crate) fn strings(&mut self) -> Result<Vec<String>> {
        let n = self.u32()?;
        (0..n).map(|_| self.string()).collect()
    }
    pub(crate) fn done(&self) -> bool {
        self.pos == self.data.len()
    }
}

#[derive(Default)]
pub(crate) struct Writer(pub(crate) Vec<u8>);

impl Writer {
    pub(crate) fn u32(&mut self, v: u32) {
        self.0.extend_from_slice(&v.to_le_bytes());
    }
    pub(crate) fn len(&mut self, n: usize) -> Result<()> {
        let n = u32::try_from(n)
            .map_err(|_| MaterialsError::MalformedDocument("store field too long".into()))?;
        self.u32(n);
        Ok(())
    }
    pub(crate) fn bytes(&mut self, b: &[u8]) -> Result<()> {
        self.len(b.len())?;
        self.0.extend_from_slice(b);
        Ok(())
    }
    pub(crate) fn strings(&mut self, v: &[String]) -> Result<()> {
        self.len(v.len())?;
        for s in v {
            self.bytes(s.as_bytes())?;
        }
        Ok(())
    }
    fn f64(&mut self, v: f64) {
        self.0.extend_from_slice(&v.to_le_bytes());
    }
}

/// The stored properties of a schema chain, in stored order.
///
/// # Errors
/// A schema of the chain is missing, or the chain loops.
pub fn stored_properties<'s>(
    schemas: &'s BTreeMap<String, Schema>,
    name: &str,
) -> Result<Vec<&'s SchemaProperty>> {
    Ok(chain_properties(schemas, name)?
        .into_iter()
        .filter(|p| {
            !HEADER_FIELDS.contains(&p.id.as_str())
                && !UNSTORED.contains(&p.id.as_str())
                && !p.is_read_only()
        })
        .collect())
}

/// Every property declaration of a schema chain, a derived declaration replacing the one
/// it extends, in byte order of the ids.
///
/// # Errors
/// A schema of the chain is missing, or the chain loops.
pub fn chain_properties<'s>(
    schemas: &'s BTreeMap<String, Schema>,
    name: &str,
) -> Result<Vec<&'s SchemaProperty>> {
    let mut chain = Vec::new();
    let mut next = Some(name.to_owned());
    while let Some(n) = next.take().filter(|n| !n.is_empty()) {
        let s = schemas
            .get(&n)
            .ok_or_else(|| MaterialsError::MalformedDocument(format!("unknown schema {n}")))?;
        if chain.iter().any(|c: &&Schema| c.uid == s.uid) {
            return Err(MaterialsError::MalformedDocument(format!(
                "schema loop at {n}"
            )));
        }
        chain.push(s);
        next.clone_from(&s.base);
    }
    // Later (derived) declarations replace earlier ones.
    let mut merged: BTreeMap<&[u8], &SchemaProperty> = BTreeMap::new();
    for s in chain.iter().rev() {
        for p in &s.properties {
            merged.insert(p.id.as_bytes(), p);
        }
    }
    Ok(merged.into_values().collect())
}

pub(crate) fn read_single(r: &mut Reader<'_>, p: &SchemaProperty) -> Result<StoreValue> {
    Ok(match p.kind.as_str() {
        "String" | "Uuid" | "URL" | "ui" | "implementation" => StoreValue::Text(r.string()?),
        "TextureURI" => StoreValue::TextList(r.strings()?),
        "Integer" | "Choice" => StoreValue::Int(r.u32()?.cast_signed()),
        "Boolean" => StoreValue::Bool(r.u8()?),
        "Float" | "Distance" if p.has_unit() => StoreValue::Measured {
            unit: r.u32()?,
            value: r.f64()?,
        },
        "Float" | "Distance" => StoreValue::Number(r.f64()?),
        "Color" => StoreValue::Color([r.f64()?, r.f64()?, r.f64()?, r.f64()?]),
        "Vector3" => StoreValue::Vector([r.f64()?, r.f64()?, r.f64()?]),
        k => {
            return Err(MaterialsError::MalformedDocument(format!(
                "unknown property kind {k}"
            )));
        }
    })
}

pub(crate) fn read_value(r: &mut Reader<'_>, p: &SchemaProperty) -> Result<StoreValue> {
    if p.is_multiple() && p.kind != "TextureURI" {
        let n = r.u32()?;
        Ok(StoreValue::Multi(
            (0..n).map(|_| read_single(r, p)).collect::<Result<_>>()?,
        ))
    } else {
        read_single(r, p)
    }
}

pub(crate) fn write_value(w: &mut Writer, v: &StoreValue) -> Result<()> {
    match v {
        StoreValue::Text(s) => w.bytes(s.as_bytes())?,
        StoreValue::TextList(l) => w.strings(l)?,
        StoreValue::Int(i) => w.u32(i.cast_unsigned()),
        StoreValue::Bool(b) => w.0.push(*b),
        StoreValue::Number(f) => w.f64(*f),
        StoreValue::Measured { unit, value } => {
            w.u32(*unit);
            w.f64(*value);
        }
        StoreValue::Color(c) => c.iter().for_each(|f| w.f64(*f)),
        StoreValue::Vector(c) => c.iter().for_each(|f| w.f64(*f)),
        StoreValue::PackageTexture(l) => {
            w.0.push(
                u8::try_from(l.len())
                    .map_err(|_| MaterialsError::MalformedDocument("too many paths".into()))?,
            );
            for s in l {
                w.bytes(s.as_bytes())?;
            }
        }
        StoreValue::Multi(l) => {
            w.len(l.len())?;
            for x in l {
                write_value(w, x)?;
            }
        }
    }
    Ok(())
}

fn read_asset(id: String, value: &[u8], schemas: &BTreeMap<String, Schema>) -> Result<StoreAsset> {
    let mut r = Reader {
        data: value,
        pos: 0,
    };
    let base_schema = r.string()?;
    let ui_name = r.string()?;
    let keywords = r.strings()?;
    let categories = r.strings()?;
    let description = r.string()?;
    let thumbnails = r.strings()?;
    let version_guid = r.string()?;
    let hidden = r.u8()?;
    let mut properties = Vec::new();
    for p in stored_properties(schemas, &base_schema)? {
        let value = if p.kind == "Reference" {
            None
        } else {
            Some(read_value(&mut r, p)?)
        };
        let connection = if p.allows_connections() {
            let enabled = r.u8()?;
            let assets = r.strings()?;
            Some(Connection { enabled, assets })
        } else {
            None
        };
        properties.push(StoreProperty {
            id: p.id.clone(),
            value,
            connection,
        });
    }
    if !r.done() {
        return Err(MaterialsError::MalformedDocument(format!(
            "asset {id}: {} bytes left over",
            value.len() - r.pos
        )));
    }
    Ok(StoreAsset {
        id,
        base_schema,
        ui_name,
        keywords,
        categories,
        description,
        thumbnails,
        version_guid,
        hidden,
        properties,
    })
}

fn write_asset(a: &StoreAsset) -> Result<Vec<u8>> {
    let mut w = Writer::default();
    w.bytes(a.base_schema.as_bytes())?;
    w.bytes(a.ui_name.as_bytes())?;
    w.strings(&a.keywords)?;
    w.strings(&a.categories)?;
    w.bytes(a.description.as_bytes())?;
    w.strings(&a.thumbnails)?;
    w.bytes(a.version_guid.as_bytes())?;
    w.0.push(a.hidden);
    for p in &a.properties {
        if let Some(v) = &p.value {
            write_value(&mut w, v)?;
        }
        if let Some(c) = &p.connection {
            w.0.push(c.enabled);
            w.strings(&c.assets)?;
        }
    }
    Ok(w.0)
}

impl Store {
    /// Read a whole `data` file. Schemas are collected first, so an asset may precede the
    /// schema it uses.
    ///
    /// # Errors
    /// A record is truncated, a schema is malformed, an asset uses an unknown schema, or an
    /// asset value does not end where its schema chain says.
    pub fn read(data: &[u8]) -> Result<Self> {
        let mut r = Reader { data, pos: 0 };
        let mut raw = Vec::new();
        while !r.done() {
            let key = r.string()?;
            let value = r.bytes()?;
            raw.push((key, value));
        }
        let mut schemas = BTreeMap::new();
        for (key, value) in &raw {
            if key.starts_with("schema/") {
                let s = Schema::parse(value)?;
                schemas.insert(s.uid.clone(), s);
            }
        }
        let mut records = Vec::with_capacity(raw.len());
        for (key, value) in raw {
            records.push(if key.starts_with("schema/") {
                let s = Schema::parse(value)?;
                Record::Schema(s)
            } else if let Some(id) = key.strip_prefix("asset/") {
                Record::Asset(read_asset(id.to_owned(), value, &schemas)?)
            } else if key == "libinfo" {
                let mut v = Reader {
                    data: value,
                    pos: 0,
                };
                let guid = v.string()?;
                if !v.done() {
                    return Err(MaterialsError::MalformedDocument(
                        "libinfo has extra bytes".into(),
                    ));
                }
                Record::LibInfo(guid)
            } else {
                return Err(MaterialsError::MalformedDocument(format!(
                    "unknown store record {key}"
                )));
            });
        }
        Ok(Self { records })
    }

    /// Write the store in the `data` layout.
    ///
    /// # Errors
    /// A field is longer than a `u32` length can describe.
    pub fn to_bytes(&self) -> Result<Vec<u8>> {
        let mut w = Writer::default();
        for rec in &self.records {
            match rec {
                Record::Schema(s) => {
                    w.bytes(format!("schema/{}.xml", s.uid).as_bytes())?;
                    w.bytes(&s.source)?;
                }
                Record::Asset(a) => {
                    w.bytes(format!("asset/{}", a.id).as_bytes())?;
                    w.bytes(&write_asset(a)?)?;
                }
                Record::LibInfo(g) => {
                    w.bytes(b"libinfo")?;
                    let mut v = Writer::default();
                    v.bytes(g.as_bytes())?;
                    w.bytes(&v.0)?;
                }
            }
        }
        Ok(w.0)
    }

    /// The library GUID.
    #[must_use]
    pub fn library_id(&self) -> Option<&str> {
        self.records.iter().find_map(|r| match r {
            Record::LibInfo(g) => Some(g.as_str()),
            _ => None,
        })
    }

    /// The assets, in file order.
    pub fn assets(&self) -> impl Iterator<Item = &StoreAsset> {
        self.records.iter().filter_map(|r| match r {
            Record::Asset(a) => Some(a),
            _ => None,
        })
    }

    /// The schemas, in file order.
    pub fn schemas(&self) -> impl Iterator<Item = &Schema> {
        self.records.iter().filter_map(|r| match r {
            Record::Schema(s) => Some(s),
            _ => None,
        })
    }

    /// The asset with this id.
    #[must_use]
    pub fn asset(&self, id: &str) -> Option<&StoreAsset> {
        self.assets().find(|a| a.id == id)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const SCHEMA: &[u8] = br#"<?xml version="1.0" encoding="utf-8"?><AssetSchema><UID val="S"/><String id="b_text" val=""/><Float id="a_num" unit="mm" val="0" allowconnectedassets="single"/><Integer id="c_ro" readonly="true" val="1"/><Reference id="d_ref" allowconnectedassets="single"/><String id="texture_MapChannel" val=""/></AssetSchema>"#;

    fn rec(w: &mut Writer, k: &str, v: &[u8]) {
        w.bytes(k.as_bytes()).unwrap();
        w.bytes(v).unwrap();
    }

    #[test]
    fn asset_layout_reads_and_writes_back() {
        let mut a = Writer::default();
        for s in ["S", "Name"] {
            a.bytes(s.as_bytes()).unwrap();
        }
        a.strings(&["k".into()]).unwrap();
        a.strings(&[]).unwrap();
        a.bytes(b"desc").unwrap();
        a.strings(&["t.png".into()]).unwrap();
        a.bytes(b"G").unwrap();
        a.0.push(0);
        // a_num (unit code, value, connection), b_text, d_ref (connection only).
        a.u32(7);
        a.f64(2.5);
        a.0.push(1);
        a.strings(&["Tex".into()]).unwrap();
        a.bytes(b"x").unwrap();
        a.0.push(0);
        a.strings(&[]).unwrap();
        let mut lib = Writer::default();
        lib.bytes(b"GUID").unwrap();
        let mut f = Writer::default();
        rec(&mut f, "asset/A", &a.0);
        rec(&mut f, "schema/S.xml", SCHEMA);
        rec(&mut f, "libinfo", &lib.0);
        let s = Store::read(&f.0).unwrap();
        let asset = s.asset("A").unwrap();
        let ids: Vec<_> = asset.properties.iter().map(|p| p.id.as_str()).collect();
        assert_eq!(ids, ["a_num", "b_text", "d_ref"]);
        assert_eq!(
            asset.property("a_num").unwrap().value,
            Some(StoreValue::Measured {
                unit: 7,
                value: 2.5
            })
        );
        assert_eq!(asset.property("d_ref").unwrap().value, None);
        assert_eq!(s.library_id(), Some("GUID"));
        assert_eq!(s.to_bytes().unwrap(), f.0);
    }

    #[test]
    fn leftover_bytes_are_rejected() {
        let mut a = Writer::default();
        a.bytes(b"S").unwrap();
        a.bytes(b"").unwrap();
        a.strings(&[]).unwrap();
        a.strings(&[]).unwrap();
        a.bytes(b"").unwrap();
        a.strings(&[]).unwrap();
        a.bytes(b"").unwrap();
        a.0.extend_from_slice(&[0; 40]);
        let mut f = Writer::default();
        rec(&mut f, "schema/S.xml", SCHEMA);
        rec(&mut f, "asset/A", &a.0);
        assert!(Store::read(&f.0).is_err());
    }
}
