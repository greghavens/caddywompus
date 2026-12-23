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
use crate::package_meta::{
    LocalTime, PackageTree, file_fields, member_name, percent_decode, put_member,
};
use crate::store::{
    Connection, Reader, Schema, SchemaProperty, StoreProperty, StoreValue, UNSTORED, Writer,
    chain_properties, read_single, write_value,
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

/// Payload bytes per block.
const PAYLOAD: usize = 0x80;

/// A block stream being written: records are laid out in blocks of [`BLOCK_SIZE`] bytes.
///
/// A record of `n` bytes takes `ceil(n / 128)` consecutive blocks. Space comes from the first
/// free run (by start block) long enough to hold it, taken from the run's start; when none
/// is, the stream grows at its end. Freed runs merge with their neighbours.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct BlockStreamWriter {
    data: Vec<u8>,
    /// Free runs as `[start, end)` block ranges, ordered by start.
    free: Vec<(u32, u32)>,
}

impl Default for BlockStreamWriter {
    fn default() -> Self {
        Self::new()
    }
}

impl BlockStreamWriter {
    /// An empty stream: the header alone, with no free blocks.
    #[must_use]
    pub fn new() -> Self {
        let mut data = Vec::with_capacity(16);
        for w in [BLOCK_SIZE, u32::MAX, u32::MAX, 0] {
            data.extend_from_slice(&w.to_le_bytes());
        }
        Self {
            data,
            free: Vec::new(),
        }
    }

    fn blocks(&self) -> u32 {
        u32::try_from((self.data.len() - 16) / BLOCK_SIZE as usize).unwrap_or(u32::MAX)
    }

    /// Write a record and return its first block.
    ///
    /// # Panics
    /// The record is empty (the product never writes one).
    pub fn write(&mut self, record: &[u8]) -> u32 {
        assert!(!record.is_empty(), "empty block-stream record");
        let need = u32::try_from(record.len().div_ceil(PAYLOAD)).unwrap_or(u32::MAX);
        let first = if let Some(i) = self.free.iter().position(|(s, e)| e - s >= need) {
            let (s, e) = self.free[i];
            if s + need == e {
                self.free.remove(i);
            } else {
                self.free[i].0 = s + need;
            }
            s
        } else {
            let s = self.blocks();
            self.data
                .resize(self.data.len() + need as usize * BLOCK_SIZE as usize, 0);
            s
        };
        for (k, chunk) in record.chunks(PAYLOAD).enumerate() {
            let at = first + u32::try_from(k).unwrap_or(u32::MAX);
            let last = (k + 1) * PAYLOAD >= record.len();
            let o = 16 + at as usize * BLOCK_SIZE as usize;
            let next = if last { u32::MAX } else { at + 1 };
            let used = u16::try_from(chunk.len()).unwrap_or(u16::MAX);
            self.data[o..o + 4].copy_from_slice(&next.to_le_bytes());
            self.data[o + 4..o + 6].copy_from_slice(&used.to_le_bytes());
            self.data[o + 6..o + 8].copy_from_slice(&u16::from(k == 0).to_le_bytes());
            self.data[o + 8..o + 8 + chunk.len()].copy_from_slice(chunk);
        }
        first
    }

    /// Free the record starting at `first`, following its chain; each run of consecutive
    /// blocks is returned to the free set and merged with its neighbours.
    ///
    /// # Errors
    /// A block of the chain is out of range or the chain loops.
    pub fn free(&mut self, first: u32) -> Result<()> {
        let mut at = first;
        let mut run = first;
        for _ in 0..=self.blocks() {
            if at >= self.blocks() {
                return Err(bad("block index out of range"));
            }
            let o = 16 + at as usize * BLOCK_SIZE as usize;
            let next = u32::from_le_bytes([
                self.data[o],
                self.data[o + 1],
                self.data[o + 2],
                self.data[o + 3],
            ]);
            if next != at + 1 {
                self.release(run, at + 1);
                if next == u32::MAX {
                    return Ok(());
                }
                run = next;
            }
            at = next;
        }
        Err(bad("block chain loops"))
    }

    fn release(&mut self, start: u32, end: u32) {
        let i = self.free.partition_point(|(s, _)| *s < start);
        self.free.insert(i, (start, end));
        if i + 1 < self.free.len() && self.free[i].1 == self.free[i + 1].0 {
            self.free[i].1 = self.free[i + 1].1;
            self.free.remove(i + 1);
        }
        if i > 0 && self.free[i - 1].1 == self.free[i].0 {
            self.free[i - 1].1 = self.free[i].1;
            self.free.remove(i);
        }
    }

    /// The free runs, as `[start, end)` block ranges ordered by start.
    #[must_use]
    pub fn free_runs(&self) -> &[(u32, u32)] {
        &self.free
    }

    /// The stream bytes as they stand: the header's free-list words are only brought up to
    /// date by [`Self::finish`].
    #[must_use]
    pub fn bytes(&self) -> &[u8] {
        &self.data
    }

    /// Close the stream: chain every free block in ascending order (each free block's header
    /// becomes the next free block, or -1 for the last, with 0 bytes used and no start flag;
    /// its payload is left as it was) and write the header (block size, first free block,
    /// last free block, 0; both -1 when nothing is free).
    #[must_use]
    pub fn finish(mut self) -> Vec<u8> {
        let blocks: Vec<u32> = self.free.iter().flat_map(|&(s, e)| s..e).collect();
        for (k, &b) in blocks.iter().enumerate() {
            let next = blocks.get(k + 1).copied().unwrap_or(u32::MAX);
            let o = 16 + b as usize * BLOCK_SIZE as usize;
            self.data[o..o + 4].copy_from_slice(&next.to_le_bytes());
            self.data[o + 4..o + 8].fill(0);
        }
        let head = blocks.first().copied().unwrap_or(u32::MAX);
        let tail = blocks.last().copied().unwrap_or(u32::MAX);
        self.data[4..8].copy_from_slice(&head.to_le_bytes());
        self.data[8..12].copy_from_slice(&tail.to_le_bytes());
        self.data
    }

    /// Open an existing stream for writing: its free chain (from the header's first free
    /// block) becomes the free runs.
    ///
    /// # Errors
    /// The header is wrong, or the free chain runs out of the stream or repeats a block.
    pub fn open(data: Vec<u8>) -> Result<Self> {
        stream_records(&data)?;
        let mut w = Self {
            data,
            free: Vec::new(),
        };
        let word = |d: &[u8], o: usize| u32::from_le_bytes([d[o], d[o + 1], d[o + 2], d[o + 3]]);
        let mut at = word(&w.data, 4);
        let mut seen = std::collections::BTreeSet::new();
        while at != u32::MAX {
            if at >= w.blocks() || !seen.insert(at) {
                return Err(bad("free chain is broken"));
            }
            w.release(at, at + 1);
            at = word(&w.data, 16 + at as usize * BLOCK_SIZE as usize);
        }
        Ok(w)
    }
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

/// The declarations of a schema chain stored in a definition record and in an instance
/// record, in byte order of their ids.
///
/// # Errors
/// A schema of the chain is missing or loops.
pub fn record_properties<'s>(
    schemas: &'s BTreeMap<String, Schema>,
    schema: &str,
) -> Result<(Vec<&'s SchemaProperty>, Vec<&'s SchemaProperty>)> {
    let chain = chain_properties(schemas, schema)?;
    let def = chain
        .iter()
        .copied()
        .filter(|p| p.is_definition_data() && p.id != "BaseSchema")
        .collect();
    let inst = chain
        .iter()
        .copied()
        .filter(|p| {
            !p.is_definition_data() && !p.is_read_only() && !UNSTORED.contains(&p.id.as_str())
        })
        .collect();
    Ok((def, inst))
}

fn write_properties(
    w: &mut Writer,
    decls: &[&SchemaProperty],
    props: &[StoreProperty],
) -> Result<()> {
    if decls.len() != props.len() {
        return Err(bad("property list does not match the schema chain"));
    }
    for (d, p) in decls.iter().zip(props) {
        if d.id != p.id {
            return Err(bad(&format!("property {} out of place", p.id)));
        }
        if let Some(v) = &p.value {
            write_value(w, v)?;
        }
        if d.allows_connections() {
            match &p.connection {
                Some(c) => {
                    w.0.push(1);
                    w.0.push(c.enabled);
                    w.strings(&c.assets)?;
                }
                None => w.0.push(0),
            }
        }
    }
    Ok(())
}

impl PackageAsset {
    /// Encode the definition record (schema name, then the definition-data properties) and
    /// the instance record (schema name, asset id, then the other stored properties).
    ///
    /// # Errors
    /// The properties do not follow the schema chain, or a value is too long.
    pub fn encode(&self, schemas: &BTreeMap<String, Schema>) -> Result<(Vec<u8>, Vec<u8>)> {
        let (def, inst) = record_properties(schemas, &self.entry.schema)?;
        let mut d = Writer(Vec::new());
        d.bytes(self.entry.schema.as_bytes())?;
        write_properties(&mut d, &def, &self.definition)?;
        let mut i = Writer(Vec::new());
        i.bytes(self.entry.schema.as_bytes())?;
        i.bytes(self.entry.id.as_bytes())?;
        write_properties(&mut i, &inst, &self.instance)?;
        Ok((d.0, i.0))
    }
}

/// Encode a table of contents. Entries are written in byte order of their asset ids, each as
/// the id, the asset type, the definition block, the instance block and the schema name.
///
/// # Errors
/// A string is too long.
pub fn encode_table_of_contents(entries: &[TocEntry]) -> Result<Vec<u8>> {
    let mut sorted: Vec<&TocEntry> = entries.iter().collect();
    sorted.sort_by(|a, b| a.id.as_bytes().cmp(b.id.as_bytes()));
    let mut w = Writer(Vec::new());
    for e in sorted {
        w.bytes(e.id.as_bytes())?;
        w.bytes(e.kind.as_bytes())?;
        w.u32(e.definition_block);
        w.u32(e.instance_block);
        w.bytes(e.schema.as_bytes())?;
    }
    Ok(w.0)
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
            let (def_props, inst_props) = record_properties(&schemas, &entry.schema)?;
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

/// A library package opened for editing: its container, its folder tree, its schemas, its
/// two record streams and its table of contents.
///
/// Writing an asset frees its old definition and instance records (when it had them), then
/// writes the new definition record and the new instance record in that order, each into
/// the first free run long enough for it; the asset's schema chain is registered with the
/// package. Committing writes, in this order: every registered schema
/// (`CarbonSchema` only when embodied carbon is enabled), the two streams with their free
/// blocks chained, the table of contents in id byte order, the stream version table, and
/// then the folder metadata (see [`crate::package_meta`]). A member that exists keeps its
/// place; a new member is appended.
#[derive(Debug, Clone)]
pub struct PackageFile {
    container: crate::matlib::MatLib,
    library_id: String,
    definitions: BlockStreamWriter,
    instances: BlockStreamWriter,
    toc: BTreeMap<String, TocEntry>,
    tree: PackageTree,
    schemas: BTreeMap<String, Vec<u8>>,
    library_version: String,
    embodied_carbon: bool,
    new_package: bool,
}

/// The prefix of a value that names a file inside a package.
pub const PACKAGE_URI_PREFIX: &str = "adp:?asset=";

/// The `embed option` bit that turns resource embedding on.
pub const EMBED_RESOURCES: u32 = 1;
/// The `embed option` bit that limits embedding to `thumbnail` values.
pub const EMBED_THUMBNAILS_ONLY: u32 = 4;

/// The name a resource file gets inside a package: the file's name with `#` written as
/// `%23` and its extension joined with `_` instead of `.`.
#[must_use]
pub fn resource_file_name(path: &str) -> String {
    let file = path
        .rsplit(['/', '\\'])
        .next()
        .unwrap_or(path)
        .replace('#', "%23");
    match file.rsplit_once('.') {
        Some((stem, ext)) => format!("{stem}_{ext}"),
        None => format!("{file}_"),
    }
}

impl PackageFile {
    fn member_name(&self, m: &str) -> String {
        format!("{}/{m}", self.library_id)
    }

    /// Create a new, empty package: package root `package_id`, library folder `library_id`
    /// with the given `embed option`, and the two empty record streams written at once.
    #[must_use]
    pub fn create(
        package_id: &str,
        library_id: &str,
        embed_option: u32,
        embodied_carbon: bool,
        now: &LocalTime,
    ) -> Self {
        let mut f = Self {
            container: crate::matlib::MatLib {
                members: Vec::new(),
            },
            library_id: library_id.to_owned(),
            definitions: BlockStreamWriter::new(),
            instances: BlockStreamWriter::new(),
            toc: BTreeMap::new(),
            tree: PackageTree::new(package_id, library_id, embed_option, now),
            schemas: BTreeMap::new(),
            library_version: crate::matlib::ASSET_LIB_VERSION.to_owned(),
            embodied_carbon,
            new_package: true,
        };
        for m in [members::DEFINITIONS, members::INSTANCES] {
            f.write_data(m, BlockStreamWriter::new().finish(), now);
        }
        f
    }

    /// Open the package whose library folder is `library_id`.
    ///
    /// # Errors
    /// A stream, the table of contents or a metadata member is missing or malformed.
    pub fn open(
        container: crate::matlib::MatLib,
        library_id: &str,
        embodied_carbon: bool,
    ) -> Result<Self> {
        let get = |m: &str| {
            container
                .member(&format!("{library_id}/{m}"))
                .map(<[u8]>::to_vec)
                .ok_or_else(|| bad(&format!("no {m} member")))
        };
        let definitions = BlockStreamWriter::open(get(members::DEFINITIONS)?)?;
        let instances = BlockStreamWriter::open(get(members::INSTANCES)?)?;
        let toc = table_of_contents(&get(members::TABLE_OF_CONTENTS)?)?
            .into_iter()
            .map(|e| (e.id.clone(), e))
            .collect();
        let library_version = get(members::VERSION_TABLE)
            .or_else(|_| get(members::VERSION_TABLE_OLD))
            .ok()
            .and_then(|v| {
                String::from_utf8_lossy(&v)
                    .lines()
                    .find_map(|l| l.strip_prefix("AssetLibVersion:").map(str::to_owned))
            })
            .unwrap_or_else(|| crate::matlib::ASSET_LIB_VERSION.to_owned());
        let prefix = format!("{library_id}/{}", members::SCHEMAS);
        let schemas = container
            .members
            .iter()
            .filter_map(|m| {
                let name = percent_decode(m.name.strip_prefix(&prefix)?);
                let uid = name.strip_suffix(".xml")?.to_owned();
                (!uid.contains('/')).then(|| (uid, m.data.clone()))
            })
            .collect();
        let tree = PackageTree::read(&container)?;
        Ok(Self {
            container,
            library_id: library_id.to_owned(),
            definitions,
            instances,
            toc,
            tree,
            schemas,
            library_version,
            embodied_carbon,
            new_package: false,
        })
    }

    /// The library folder's `embed option`.
    #[must_use]
    pub fn embed_option(&self) -> u32 {
        match self
            .tree
            .folders
            .get(&self.library_id)
            .and_then(|f| f.fields.get("embed option"))
        {
            Some(crate::package_meta::Field::Uint32(n)) => *n,
            _ => 0,
        }
    }

    /// The table-of-contents entries, in id byte order.
    pub fn entries(&self) -> impl Iterator<Item = &TocEntry> {
        self.toc.values()
    }

    /// The folder tree.
    #[must_use]
    pub fn tree(&self) -> &PackageTree {
        &self.tree
    }

    /// Write a data file `name` (relative to the library folder, `/`-separated, not
    /// encoded) with its link fields.
    fn write_data(&mut self, name: &str, data: Vec<u8>, now: &LocalTime) {
        let full = self.member_name(name);
        let (folder, file) = full.rsplit_once('/').unwrap_or(("", full.as_str()));
        let fields = file_fields(file, now);
        put_member(&mut self.container, member_name(folder, file), data);
        let (folder, file) = (folder.to_owned(), file.to_owned());
        self.tree.add_file(&folder, &file, Some(fields), now);
    }

    /// Embed the file of every `thumbnail` value of `asset` that is not already inside a
    /// package, when the library's `embed option` turns embedding on: `resolve` gives the
    /// bytes of a local file (none when it does not exist). The file goes to
    /// `Resources/<asset id>/thumbnail/<value index>/<resource file name>` and the value
    /// becomes the package path of it.
    pub fn embed_thumbnails(
        &mut self,
        asset: &mut PackageAsset,
        resolve: &dyn Fn(&str) -> Option<Vec<u8>>,
        now: &LocalTime,
    ) {
        let flags = self.embed_option();
        if flags & EMBED_RESOURCES == 0 || flags & EMBED_THUMBNAILS_ONLY == 0 {
            return;
        }
        let id = asset.entry.id.clone();
        for p in asset
            .definition
            .iter_mut()
            .chain(asset.instance.iter_mut())
            .filter(|p| p.id == "thumbnail")
        {
            let values = match &mut p.value {
                Some(StoreValue::TextList(l) | StoreValue::PackageTexture(l)) => l,
                _ => continue,
            };
            for (i, v) in values.iter_mut().enumerate() {
                if v.is_empty() || v.starts_with(PACKAGE_URI_PREFIX) {
                    continue;
                }
                let source = if v.contains("file:///") {
                    v.get(8..).unwrap_or("").to_owned()
                } else {
                    v.clone()
                };
                let Some(bytes) = resolve(&source) else {
                    continue;
                };
                let folder = format!("{}/Resources/{id}/thumbnail/{i}", self.library_id);
                let file = resource_file_name(&source);
                put_member(&mut self.container, member_name(&folder, &file), bytes);
                self.tree.add_file(&folder, &file, None, now);
                *v = format!("{PACKAGE_URI_PREFIX}/{folder}/{file}");
            }
        }
    }

    /// Write `asset` (encoded with `schemas`), replacing any asset with the same id, and
    /// register its schema chain.
    ///
    /// # Errors
    /// The asset does not follow its schema chain, or an old record chain is broken.
    pub fn put(&mut self, asset: &PackageAsset, schemas: &BTreeMap<String, Schema>) -> Result<()> {
        let (d, i) = asset.encode(schemas)?;
        if let Some(old) = self.toc.get(&asset.entry.id) {
            let (od, oi) = (old.definition_block, old.instance_block);
            if od != u32::MAX {
                self.definitions.free(od)?;
            }
            if oi != u32::MAX {
                self.instances.free(oi)?;
            }
        }
        let mut entry = asset.entry.clone();
        entry.definition_block = self.definitions.write(&d);
        entry.instance_block = self.instances.write(&i);
        self.toc.insert(entry.id.clone(), entry);
        let mut next = Some(asset.entry.schema.clone());
        while let Some(name) = next.take() {
            let Some(s) = schemas.get(&name) else { break };
            self.schemas.entry(name).or_insert_with(|| s.source.clone());
            next.clone_from(&s.base);
        }
        Ok(())
    }

    /// Remove the asset `id`, freeing its records; false when there is none.
    ///
    /// # Errors
    /// A record chain is broken.
    pub fn remove(&mut self, id: &str) -> Result<bool> {
        let Some(old) = self.toc.remove(id) else {
            return Ok(false);
        };
        self.definitions.free(old.definition_block)?;
        self.instances.free(old.instance_block)?;
        Ok(true)
    }

    /// Commit the package and return the container.
    ///
    /// # Errors
    /// A table-of-contents string is too long, or the schemas or streams cannot be written.
    pub fn commit(mut self, now: &LocalTime) -> Result<crate::matlib::MatLib> {
        let schemas: Vec<(String, Vec<u8>)> = self
            .schemas
            .iter()
            .filter(|(n, _)| self.embodied_carbon || n.as_str() != "CarbonSchema")
            .map(|(n, d)| (n.clone(), d.clone()))
            .collect();
        for (name, data) in schemas {
            self.write_data(&format!("{}{name}.xml", members::SCHEMAS), data, now);
        }
        let entries: Vec<TocEntry> = self
            .toc
            .values()
            .filter(|e| self.embodied_carbon || e.schema != "CarbonSchema")
            .cloned()
            .collect();
        let toc = encode_table_of_contents(&entries)?;
        let definitions = std::mem::take(&mut self.definitions).finish();
        let instances = std::mem::take(&mut self.instances).finish();
        self.write_data(members::DEFINITIONS, definitions, now);
        self.write_data(members::INSTANCES, instances, now);
        self.write_data(members::TABLE_OF_CONTENTS, toc, now);
        let version = format!(
            "AssetTableOfContents:{}.1,\nDefinitionIteratorProperties:3.2,\nInstanceProperties:3.2,\nAssetLibVersion:{}\n",
            if self.embodied_carbon { 5 } else { 3 },
            self.library_version
        );
        self.write_data(members::VERSION_TABLE, version.into_bytes(), now);
        self.tree.write(&mut self.container, self.new_package);
        Ok(self.container)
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
    fn writer_lays_records_out_in_consecutive_blocks_and_reuses_freed_runs() {
        let mut w = BlockStreamWriter::new();
        let a: Vec<u8> = (0..=255u8).cycle().take(300).collect();
        let fa = w.write(&a);
        let fb = w.write(b"bb");
        let fc = w.write(&[7u8; 128]);
        assert_eq!((fa, fb, fc), (0, 3, 4));
        assert_eq!(w.bytes().len(), 16 + 5 * 0x88);
        let r = stream_records(w.bytes()).unwrap();
        assert_eq!(
            (&r[&0], &r[&3][..], &r[&4][..]),
            (&a, &b"bb"[..], &[7u8; 128][..])
        );
        // Block 2 holds the last 44 bytes of the first record.
        let o = 16 + 2 * 0x88;
        assert_eq!(&w.bytes()[o..o + 8], &[0xff, 0xff, 0xff, 0xff, 44, 0, 0, 0]);
        w.free(fb).unwrap();
        w.free(fa).unwrap();
        assert_eq!(w.free_runs(), &[(0, 4)]);
        // First fit, from the run's start.
        assert_eq!(w.write(b"x"), 0);
        assert_eq!(w.free_runs(), &[(1, 4)]);
        assert_eq!(w.write(&[1u8; 400]), 5);
    }

    #[test]
    fn closing_chains_the_free_blocks_and_opening_reads_them_back() {
        let mut w = BlockStreamWriter::new();
        let a = w.write(&[1u8; 200]);
        w.write(b"keep");
        let c = w.write(b"c");
        w.free(a).unwrap();
        w.free(c).unwrap();
        let d = w.finish();
        let word = |o: usize| u32::from_le_bytes([d[o], d[o + 1], d[o + 2], d[o + 3]]);
        assert_eq!((word(4), word(8)), (0, 3));
        let h = |b: usize| &d[16 + b * 0x88..16 + b * 0x88 + 8];
        assert_eq!(h(0), &[1, 0, 0, 0, 0, 0, 0, 0]);
        assert_eq!(h(1), &[3, 0, 0, 0, 0, 0, 0, 0]);
        assert_eq!(h(3), &[0xff, 0xff, 0xff, 0xff, 0, 0, 0, 0]);
        assert_eq!(stream_records(&d).unwrap().len(), 1);
        let w = BlockStreamWriter::open(d).unwrap();
        assert_eq!(w.free_runs(), &[(0, 2), (3, 4)]);
        assert_eq!(BlockStreamWriter::new().finish()[4..12], [0xff; 8]);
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

    const NOW: LocalTime = LocalTime {
        year: 2026,
        month: 12,
        day: 19,
        hour: 10,
        minute: 11,
        second: 10,
    };

    #[test]
    fn a_created_package_has_the_product_empty_favourites_members() {
        let c = PackageFile::create("P", "L", 5, false, &NOW)
            .commit(&NOW)
            .unwrap();
        let names: Vec<&str> = c.members.iter().map(|m| m.name.as_str()).collect();
        assert_eq!(
            names,
            [
                "L/AssetData/DefinitionIteratorProperties.bin",
                "L/AssetData/InstanceProperties.bin",
                "L/AssetData/AssetTableOfContents.bin",
                "L/AssetData/StreamVersionTable",
                "L/AssetData/cnx.xml",
                "L/cnx.xml",
                "cnx.xml",
                "[Content_Types].xml",
                "design-package.xml",
                "L/AssetData/core.xml",
                "L/Schemas/core.xml",
                "L/core.xml",
                "core.xml",
            ]
        );
        assert_eq!(
            c.member("L/AssetData/InstanceProperties.bin").unwrap(),
            crate::matlib::empty_property_stream()
        );
        assert!(
            c.member("L/AssetData/AssetTableOfContents.bin")
                .unwrap()
                .is_empty()
        );
        assert_eq!(
            c.member("L/AssetData/StreamVersionTable").unwrap(),
            b"AssetTableOfContents:3.1,\nDefinitionIteratorProperties:3.2,\nInstanceProperties:3.2,\nAssetLibVersion:1.0\n"
        );
        let cnx = String::from_utf8(c.member("L/AssetData/cnx.xml").unwrap().to_vec()).unwrap();
        let class = crate::package_meta::RESOURCE_CLASS;
        assert_eq!(
            cnx,
            format!(
                "<?xml version=\"1.0\" encoding=\"utf-8\" ?><root version=\"1\" name=\"root\"><group name=\"default\">{}</group></root>",
                [
                    ("AssetTableOfContents", "AssetTableOfContents.bin"),
                    ("DefinitionIteratorProperties", "DefinitionIteratorProperties.bin"),
                    ("InstanceProperties", "InstanceProperties.bin"),
                    ("StreamVersionTable", "StreamVersionTable"),
                ]
                .iter()
                .map(|(l, f)| format!("<link name=\"{l}\" class=\"{class}\"><time name=\"created\">2026-12-19T10:11:10Z</time><bool name=\"interop%20content\">0</bool><uri name=\"name\">{f}</uri><string name=\"type\">application/octet-stream</string></link>"))
                .collect::<String>()
            )
        );
    }

    #[test]
    fn thumbnails_are_embedded_under_the_asset_property_and_index() {
        let mut f = PackageFile::create("P", "L", 5, false, &NOW);
        let mut a = PackageAsset {
            entry: TocEntry {
                id: "A_x:1".into(),
                kind: "materialappearance".into(),
                definition_block: u32::MAX,
                instance_block: u32::MAX,
                schema: "S".into(),
            },
            definition: vec![StoreProperty {
                id: "thumbnail".into(),
                value: Some(StoreValue::TextList(vec![
                    "file:///C:/t/77ab Steel #2.png".into(),
                    "adp:?asset=/X/y".into(),
                    "/missing.png".into(),
                ])),
                connection: None,
            }],
            instance: Vec::new(),
        };
        let resolve = |p: &str| (p == "C:/t/77ab Steel #2.png").then(|| vec![1u8, 2]);
        f.embed_thumbnails(&mut a, &resolve, &NOW);
        let Some(StoreValue::TextList(v)) = &a.definition[0].value else {
            panic!()
        };
        assert_eq!(
            v,
            &[
                "adp:?asset=/L/Resources/A_x:1/thumbnail/0/77ab Steel %232_png",
                "adp:?asset=/X/y",
                "/missing.png"
            ]
        );
        let c = f.commit(&NOW).unwrap();
        let member = "L/Resources/A_x:1/thumbnail/0/77ab%20Steel%20%25232_png";
        assert_eq!(c.member(member).unwrap(), [1, 2]);
        let links = String::from_utf8(
            c.member("L/Resources/A_x:1/thumbnail/0/cnx.xml")
                .unwrap()
                .to_vec(),
        )
        .unwrap();
        assert!(links.contains("<link name=\"77ab%20Steel%20%25232_png\" class=\""));
        assert!(links.ends_with("\"></link></group></root>"));
        assert_eq!(c.members[2].name, member);
    }
}
