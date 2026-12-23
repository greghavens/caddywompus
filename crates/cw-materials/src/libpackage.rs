//! The asset streams inside a library package (the `Additive` and `Nonlinear Material
//! Library` packages, and any library file in that layout).
//!
//! A package holds one folder named by the library GUID with `Schemas/<name>.xml` and
//! `AssetData/`:
//!
//! - `AssetTableOfContents.bin`: one entry per asset, each five fields with no count in
//!   front: asset id, asset type, the record's first block in the definition stream, its
//!   first block in the instance stream, schema name;
//! - `DefinitionIteratorProperties.bin` and `InstanceProperties.bin`: block streams. A
//!   16-byte header (block size, which must be 0x88; the free-list head and tail, both -1
//!   or neither; a reserved word that must be 0) is followed by blocks of the block size.
//!   Each block starts with the next block of its record (-1 for the last), the number of
//!   payload bytes used and a start flag (1 on a record's first block).
//!
//! A definition record holds the schema name and then the definition-data properties of the
//! schema chain except `BaseSchema`, in byte order of their ids. An instance record holds
//! the schema name, the asset id and then the remaining stored properties in the same order.
//! Values use the content store's encodings (see [`crate::store`]) except two:
//!
//! - a texture value is a one-byte count followed by that many paths;
//! - a connection is a presence byte; when it is non-zero the enabled byte and the list of
//!   connected asset names follow.

use std::collections::BTreeMap;

use crate::error::{MaterialsError, Result};
use crate::store::{
    Connection, Reader, Schema, SchemaProperty, StoreProperty, StoreValue, UNSTORED,
    chain_properties, read_single,
};

/// The only block size a stream may have.
pub const BLOCK_SIZE: u32 = 0x88;

/// The stream members of a package's `AssetData` folder.
pub mod members {
    /// The table of contents.
    pub const TABLE_OF_CONTENTS: &str = "AssetData/AssetTableOfContents.bin";
    /// The definition stream.
    pub const DEFINITIONS: &str = "AssetData/DefinitionIteratorProperties.bin";
    /// The instance stream.
    pub const INSTANCES: &str = "AssetData/InstanceProperties.bin";
    /// The stream version table.
    pub const VERSION_TABLE: &str = "AssetData/StreamVersionTable";
    /// The older name of the stream version table, read when the first is missing.
    pub const VERSION_TABLE_OLD: &str = "AssetData/StreamVersionTable.inf";
    /// The schema folder.
    pub const SCHEMAS: &str = "Schemas/";
}

fn bad(msg: &str) -> MaterialsError {
    MaterialsError::MalformedDocument(msg.to_owned())
}

/// The records of a block stream, by first block.
///
/// # Errors
/// The header is wrong, a chain runs out of the stream or loops.
pub fn stream_records(data: &[u8]) -> Result<BTreeMap<u32, Vec<u8>>> {
    let word = |o: usize| -> Result<u32> {
        data.get(o..o + 4)
            .map(|b| u32::from_le_bytes([b[0], b[1], b[2], b[3]]))
            .ok_or_else(|| bad("block stream is truncated"))
    };
    if word(0)? != BLOCK_SIZE {
        return Err(bad("incorrect block size"));
    }
    let (head, tail) = (word(4)?, word(8)?);
    if (head == u32::MAX) != (tail == u32::MAX) {
        return Err(bad("inconsistent free list"));
    }
    if word(12)? != 0 {
        return Err(bad("reserved header word is not zero"));
    }
    let size = BLOCK_SIZE as usize;
    let count = (data.len() - 16) / size;
    let block = |i: u32| -> Result<(u32, usize, u16)> {
        let i = i as usize;
        if i >= count {
            return Err(bad("block index out of range"));
        }
        let o = 16 + i * size;
        let next = word(o)?;
        let used = usize::from(u16::from_le_bytes([data[o + 4], data[o + 5]]));
        let flag = u16::from_le_bytes([data[o + 6], data[o + 7]]);
        if used > size - 8 {
            return Err(bad("block payload too long"));
        }
        Ok((next, used, flag))
    };
    let mut out = BTreeMap::new();
    for first in 0..u32::try_from(count).map_err(|_| bad("stream too long"))? {
        if block(first)?.2 != 1 {
            continue;
        }
        let mut bytes = Vec::new();
        let mut at = first;
        for _ in 0..=count {
            let (next, used, _) = block(at)?;
            let o = 16 + at as usize * size + 8;
            bytes.extend_from_slice(&data[o..o + used]);
            if next == u32::MAX {
                out.insert(first, bytes);
                break;
            }
            at = next;
        }
        if !out.contains_key(&first) {
            return Err(bad("block chain loops"));
        }
    }
    Ok(out)
}

/// One table-of-contents entry.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct TocEntry {
    /// The asset id.
    pub id: String,
    /// The asset type (`physicalmaterial`, `materialappearance`, `Structural`, ...).
    pub kind: String,
    /// The first block of the definition record.
    pub definition_block: u32,
    /// The first block of the instance record.
    pub instance_block: u32,
    /// The schema name.
    pub schema: String,
}

/// Parse the table of contents.
///
/// # Errors
/// An entry is truncated.
pub fn table_of_contents(data: &[u8]) -> Result<Vec<TocEntry>> {
    let mut r = Reader { data, pos: 0 };
    let mut out = Vec::new();
    while r.pos < data.len() {
        out.push(TocEntry {
            id: r.string()?,
            kind: r.string()?,
            definition_block: r.u32()?,
            instance_block: r.u32()?,
            schema: r.string()?,
        });
    }
    Ok(out)
}

/// One asset of a package.
#[derive(Debug, Clone, PartialEq)]
pub struct PackageAsset {
    /// The table-of-contents entry.
    pub entry: TocEntry,
    /// The definition-data properties, in stored order.
    pub definition: Vec<StoreProperty>,
    /// The instance properties, in stored order.
    pub instance: Vec<StoreProperty>,
}

impl PackageAsset {
    /// The property with this id, definition data first.
    #[must_use]
    pub fn property(&self, id: &str) -> Option<&StoreProperty> {
        self.definition
            .iter()
            .chain(&self.instance)
            .find(|p| p.id == id)
    }

    /// A text property's value.
    #[must_use]
    pub fn text(&self, id: &str) -> Option<&str> {
        match self.property(id)?.value.as_ref()? {
            StoreValue::Text(s) => Some(s),
            _ => None,
        }
    }
}

fn package_value(r: &mut Reader<'_>, p: &SchemaProperty) -> Result<StoreValue> {
    let single = |r: &mut Reader<'_>| -> Result<StoreValue> {
        if p.kind == "TextureURI" {
            let n = r.u8()?;
            Ok(StoreValue::PackageTexture(
                (0..n).map(|_| r.string()).collect::<Result<_>>()?,
            ))
        } else {
            read_single(r, p)
        }
    };
    if p.is_multiple() && p.kind != "TextureURI" {
        let n = r.u32()?;
        Ok(StoreValue::Multi(
            (0..n).map(|_| single(r)).collect::<Result<_>>()?,
        ))
    } else {
        single(r)
    }
}

fn read_properties(r: &mut Reader<'_>, props: &[&SchemaProperty]) -> Result<Vec<StoreProperty>> {
    let mut out = Vec::new();
    for p in props {
        let value = if p.kind == "Reference" {
            None
        } else {
            Some(package_value(r, p)?)
        };
        let connection = if p.allows_connections() && r.u8()? != 0 {
            let enabled = r.u8()?;
            let assets = r.strings()?;
            Some(Connection { enabled, assets })
        } else {
            None
        };
        out.push(StoreProperty {
            id: p.id.clone(),
            value,
            connection,
        });
    }
    Ok(out)
}

/// A decoded package library.
#[derive(Debug, Clone, PartialEq)]
pub struct PackageLibrary {
    /// The library GUID (the package's folder name).
    pub library_id: String,
    /// The schemas, by name.
    pub schemas: BTreeMap<String, Schema>,
    /// The assets, in table-of-contents order.
    pub assets: Vec<PackageAsset>,
    /// The stream version table text.
    pub version_table: String,
}

impl PackageLibrary {
    /// Decode a package from its members (names relative to the library folder).
    ///
    /// # Errors
    /// A stream or schema is missing or malformed, or a record does not end where its
    /// schema chain says.
    pub fn decode(library_id: &str, member: impl Fn(&str) -> Option<Vec<u8>>) -> Result<Self> {
        let need = |name: &str| member(name).ok_or_else(|| bad(&format!("no {name} member")));
        let toc = table_of_contents(&need(members::TABLE_OF_CONTENTS)?)?;
        let definitions = stream_records(&need(members::DEFINITIONS)?)?;
        let instances = stream_records(&need(members::INSTANCES)?)?;
        let version_table = String::from_utf8(
            member(members::VERSION_TABLE)
                .or_else(|| member(members::VERSION_TABLE_OLD))
                .ok_or_else(|| bad("no stream version table"))?,
        )
        .map_err(|_| bad("version table is not UTF-8"))?;
        let mut schemas = BTreeMap::new();
        for e in &toc {
            let mut next = Some(e.schema.clone());
            while let Some(name) = next.take().filter(|n| !n.is_empty()) {
                if schemas.contains_key(&name) {
                    break;
                }
                let s = Schema::parse(&need(&format!("{}{name}.xml", members::SCHEMAS))?)?;
                next.clone_from(&s.base);
                schemas.insert(name, s);
            }
        }
        let mut assets = Vec::new();
        for entry in toc {
            let chain = chain_properties(&schemas, &entry.schema)?;
            let def_props: Vec<_> = chain
                .iter()
                .copied()
                .filter(|p| p.is_definition_data() && p.id != "BaseSchema")
                .collect();
            let inst_props: Vec<_> = chain
                .iter()
                .copied()
                .filter(|p| {
                    !p.is_definition_data()
                        && !p.is_read_only()
                        && !UNSTORED.contains(&p.id.as_str())
                })
                .collect();
            let record = |map: &BTreeMap<u32, Vec<u8>>, at: u32| {
                map.get(&at)
                    .cloned()
                    .ok_or_else(|| bad(&format!("asset {}: no record at block {at}", entry.id)))
            };
            let d = record(&definitions, entry.definition_block)?;
            let mut r = Reader { data: &d, pos: 0 };
            if r.string()? != entry.schema {
                return Err(bad(&format!(
                    "asset {}: definition schema differs",
                    entry.id
                )));
            }
            let definition = read_properties(&mut r, &def_props)?;
            if r.pos != d.len() {
                return Err(bad(&format!(
                    "asset {}: definition bytes left over",
                    entry.id
                )));
            }
            let i = record(&instances, entry.instance_block)?;
            let mut r = Reader { data: &i, pos: 0 };
            if r.string()? != entry.schema || r.string()? != entry.id {
                return Err(bad(&format!("asset {}: instance header differs", entry.id)));
            }
            let instance = read_properties(&mut r, &inst_props)?;
            if r.pos != i.len() {
                return Err(bad(&format!(
                    "asset {}: instance bytes left over",
                    entry.id
                )));
            }
            assets.push(PackageAsset {
                entry,
                definition,
                instance,
            });
        }
        Ok(Self {
            library_id: library_id.to_owned(),
            schemas,
            assets,
            version_table,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn stream(records: &[(&[u8], &[u32])]) -> Vec<u8> {
        // Each record: its bytes and the blocks it occupies, in order.
        let blocks = records.iter().map(|(_, b)| b.len()).sum::<usize>();
        let mut d = vec![0u8; 16 + blocks * BLOCK_SIZE as usize];
        d[0..4].copy_from_slice(&BLOCK_SIZE.to_le_bytes());
        d[4..12].fill(0xff);
        for (bytes, chain) in records {
            for (k, (part, &b)) in bytes.chunks(0x80).zip(chain.iter()).enumerate() {
                let o = 16 + b as usize * BLOCK_SIZE as usize;
                let next = chain.get(k + 1).copied().unwrap_or(u32::MAX);
                d[o..o + 4].copy_from_slice(&next.to_le_bytes());
                d[o + 4..o + 6].copy_from_slice(&u16::try_from(part.len()).unwrap().to_le_bytes());
                d[o + 6] = u8::from(k == 0);
                d[o + 8..o + 8 + part.len()].copy_from_slice(part);
            }
        }
        d
    }

    #[test]
    fn records_follow_their_block_chains() {
        let long: Vec<u8> = (0..200u8).collect();
        let d = stream(&[(&long, &[0, 2]), (b"short", &[1])]);
        let r = stream_records(&d).unwrap();
        assert_eq!(r[&0], long);
        assert_eq!(r[&1], b"short");
        assert_eq!(r.len(), 2);
    }

    #[test]
    fn header_is_checked() {
        let mut d = stream(&[(b"x", &[0])]);
        d[0] = 0x80;
        assert!(stream_records(&d).is_err());
        let mut d = stream(&[(b"x", &[0])]);
        d[4..8].copy_from_slice(&0u32.to_le_bytes());
        assert!(stream_records(&d).is_err());
    }
}
