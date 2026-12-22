//! `MetaStream.dat`: the header, type table, root list, object indexes and next-id trailer of
//! one design segment.
//!
//! Old layout:
//!
//! 1. header ([`MetaHeader`]);
//! 2. type table: `u32` count, then per type its id, parent id, schema version, owning module
//!    and the ascending ids of its objects ([`TypeEntry`]);
//! 3. root objects: `u32` count, then ascending object ids;
//! 4. primary index: `u32` count, then (object id, offset of its record in `BulkStream.dat`)
//!    pairs sorted by id;
//! 5. secondary index: same form; for some objects, the offset of the embedded base section
//!    inside their record (see [`crate::schema`]);
//! 6. trailer: the next object id to allocate.
//!
//! The 2707 layout is the same except for the header, whose first constant is 8 instead of 4
//! and which carries two extra words after it plus a module word, a segment-number word, a
//! UUID count and that many UUIDs after the segment type, and a trailer table after the next
//! object id ([`MetaTrailer`]). The trailer table comes in two forms: the leading word `0`
//! stores the module table directly, the leading word `1` stores a [`TrailerBlock`] between
//! the leading word and the module table. The header constant selects the grammar; see
//! [`HEADER_CONSTANT_A`].

use std::collections::HashMap;

use crate::codec::{
    ModuleVersion, NarrowString, Reader, WideString, capacity_for, put_count, put_narrow, put_u32,
    put_u64, put_wide,
};
use crate::error::{F3dError, Result};
use crate::registry::registered_version;

const META: &str = "MetaStream.dat";

/// The nil GUID stored as the segment GUID of every design stream.
pub const NIL_GUID: &str = "00000000-0000-0000-0000-000000000000";
/// First header constant of the old grammar (4 in every known old stream; meaning not known).
pub const HEADER_CONSTANT_A: u32 = 4;
/// First header constant of the 2707 grammar (8 in every known 2707 stream; meaning not
/// known). It selects the grammar of the rest of the stream.
pub const HEADER_CONSTANT_A_2707: u32 = 8;
/// Second header constant (1 in every known old stream; meaning not known). The 2707 grammar
/// does not store it.
pub const HEADER_CONSTANT_B: u32 = 1;
/// Type id of the root of the type hierarchy, the base entity type.
pub const BASE_ENTITY_TYPE: &str = "98542EB9-A4F2-4137-A808-DBB5B3CD6159";

/// The highest `MetaStream.dat` revision ([`MetaHeader::constant_a`]) Fusion 2707 reads; a
/// higher one is [`F3dError::NewerSchema`].
pub const MAX_STREAM_REVISION: u32 = 8;

/// The one type whose older data Fusion 2707 refuses to migrate, and the stored version it
/// refuses (an internal test type; no product type is listed).
pub const NOT_MIGRATABLE_TYPE: (&str, u32) = ("64261DA6-5D63-407F-A43A-3A0D7DC9DBE2", 0);

/// Check a type-table entry against the registry ([`registered_version`]): a registered type
/// stored at a newer version than registered is [`F3dError::NewerSchema`], and one stored at
/// an older version whose migration is prohibited ([`NOT_MIGRATABLE_TYPE`]) is
/// [`F3dError::NotMigratable`]. Types that are not registered are not checked.
///
/// # Errors
///
/// As described.
pub fn check_type_version(id: &NarrowString, version: u32) -> Result<()> {
    let Some(registered) = registered_version(id.as_bytes()) else {
        return Ok(());
    };
    let name = String::from_utf8_lossy(id.as_bytes());
    if version > registered {
        return Err(F3dError::NewerSchema(format!(
            "type {name} is stored at version {version}, above the registered {registered}"
        )));
    }
    if version < registered
        && id.as_bytes() == NOT_MIGRATABLE_TYPE.0.as_bytes()
        && version == NOT_MIGRATABLE_TYPE.1
    {
        return Err(F3dError::NotMigratable(format!(
            "type {name} at version {version}"
        )));
    }
    Ok(())
}

/// The header of `MetaStream.dat`.
#[derive(Clone, Debug, PartialEq, Eq, Hash)]
pub struct MetaHeader {
    /// Segment name (`Design` for the design segment).
    pub segment_name: NarrowString,
    /// Reserved word after the name (0 in the old grammar; the segment index in the 2707
    /// grammar).
    pub reserved_a: u32,
    /// Segment GUID ([`NIL_GUID`] in every known stream).
    pub segment_guid: WideString,
    /// Build stamp of the saving application (same as the document manifest's).
    pub build_stamp: u32,
    /// [`HEADER_CONSTANT_A`] (old grammar) or [`HEADER_CONSTANT_A_2707`] (2707 grammar); it
    /// selects the grammar of the rest of the stream.
    pub constant_a: u32,
    /// The two words that follow the first constant in the 2707 grammar (`38` and
    /// `0x2A4C0040` in every known 2707 stream; meaning not known). The 2707 grammar always
    /// stores them; the old grammar never does, and the reader produces `None` for it.
    pub format_words: Option<[u32; 2]>,
    /// Segment type (`Design` in the old grammar; `FusionDesignSegmentType` and the other
    /// 2707 segment types in the 2707 grammar).
    pub segment_type: NarrowString,
    /// The module word that follows the segment type in the 2707 grammar (`Fusion` in every
    /// known 2707 stream; meaning not known). The 2707 grammar always stores it; the old
    /// grammar never does, and the reader produces `None` for it.
    pub module: Option<NarrowString>,
    /// The word that follows the module in the 2707 grammar (1 for the design segment, 5 for
    /// the ACT segment, 6 for the browser segment; meaning not known). The 2707 grammar always
    /// stores it; the old grammar never does, and the reader produces `None` for it.
    pub segment_number: Option<u32>,
    /// Reserved word (0). The old grammar stores it after the segment type; the 2707 grammar
    /// does not, and the reader produces 0 for it.
    pub reserved_b: u32,
    /// [`HEADER_CONSTANT_B`]. The old grammar stores it after [`Self::reserved_b`]; the 2707
    /// grammar does not, and the reader produces 0 for it.
    pub constant_b: u32,
    /// Reserved word (0). The old grammar stores it last; the 2707 grammar stores the UUID
    /// count there (see [`Self::uuids`]) and the reader produces 0 for it.
    pub reserved_c: u32,
    /// The segment's previously saved version ids, which the 2707 grammar stores between the
    /// segment number and the type table: a `u32` count followed by that many `WStr` UUIDs
    /// (empty in every known stream). The reader keeps each id in its canonical form
    /// ([`uuid_or_nil`]: one that is not a UUID becomes [`NIL_GUID`]); the writer stores the
    /// canonical form the same way. The 2707 grammar always stores the list; the old grammar never does, and the reader produces
    /// `None` for it.
    pub uuids: Option<Vec<WideString>>,
}

impl MetaHeader {
    /// The header of a design segment written with `build_stamp` in the old grammar.
    #[must_use]
    pub fn design(build_stamp: u32) -> Self {
        Self {
            segment_name: crate::manifest::DESIGN_SEGMENT.into(),
            reserved_a: 0,
            segment_guid: NIL_GUID.into(),
            build_stamp,
            constant_a: HEADER_CONSTANT_A,
            format_words: None,
            segment_type: crate::manifest::DESIGN_SEGMENT.into(),
            module: None,
            segment_number: None,
            reserved_b: 0,
            constant_b: HEADER_CONSTANT_B,
            reserved_c: 0,
            uuids: None,
        }
    }

    /// The header of a design segment written with `build_stamp` in the 2707 grammar: name
    /// [`crate::manifest::DESIGN_SEGMENT`], type [`crate::manifest::DESIGN_SEGMENT_TYPE`],
    /// module `Fusion` and segment number 1, as in the decoded 2707 samples.
    #[must_use]
    pub fn design_2707(build_stamp: u32) -> Self {
        Self {
            segment_name: crate::manifest::DESIGN_SEGMENT.into(),
            reserved_a: 0,
            segment_guid: NIL_GUID.into(),
            build_stamp,
            constant_a: HEADER_CONSTANT_A_2707,
            format_words: Some([38, 0x2A4C_0040]),
            segment_type: crate::manifest::DESIGN_SEGMENT_TYPE.into(),
            module: Some("Fusion".into()),
            segment_number: Some(1),
            reserved_b: 0,
            constant_b: 0,
            reserved_c: 0,
            // The 2707 grammar always stores the list; every known stream has an empty one.
            uuids: Some(Vec::new()),
        }
    }
}

/// One entry of the type table.
#[derive(Clone, Debug, Default, PartialEq, Eq, Hash)]
pub struct TypeEntry {
    /// Type id: GUID text kept byte for byte (case and malformations included).
    pub id: NarrowString,
    /// Parent type id; empty for a root of the hierarchy.
    pub parent: NarrowString,
    /// The schema version the writer used for this type.
    pub version: u32,
    /// Identifier of the module that owns the type (for example `Fusion`), or empty.
    pub module: NarrowString,
    /// Ids of the objects of this concrete type, strictly ascending.
    pub objects: Vec<u64>,
}

/// One entry of the primary or secondary index.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct IndexEntry {
    /// Object id.
    pub id: u64,
    /// Byte offset in `BulkStream.dat`.
    pub offset: u64,
}

/// The GUID block some 2707 trailer streams store between the leading word and the module
/// table. The block is delimited by two separator words that are `0` in every known block
/// trailer.
#[derive(Clone, Debug, Default, PartialEq, Eq, Hash)]
pub struct TrailerBlock {
    /// The first word after the leading word (meaning not known; it differs between streams).
    pub word_a: u32,
    /// The second word (meaning not known; it differs between streams).
    pub word_b: u32,
    /// The word between `word_b` and the first GUID (`0` in every known block trailer).
    pub sep_a: u32,
    /// The first GUID (meaning not known; the same value in every known block trailer).
    pub guid_a: WideString,
    /// The word between the first GUID and the second GUID (`0` in every known block
    /// trailer).
    pub sep_b: u32,
    /// The second GUID (meaning not known; an asset id of one of the document's sub-assets in
    /// every known block trailer).
    pub guid_b: WideString,
    /// The word between the second GUID and the module table count (meaning not known; `0` in
    /// every known block trailer except one, which stores `3`).
    pub word_x: u32,
}

/// The trailer table the 2707 grammar stores after the next object id. The old grammar ends
/// the stream at the next object id. The leading word selects the form: `0` stores the module
/// table directly after it, `1` stores a [`TrailerBlock`] between the leading word and the
/// module table.
#[derive(Clone, Debug, Default, PartialEq, Eq, Hash)]
pub struct MetaTrailer {
    /// The leading word (`0` for a plain trailer, `1` for a trailer carrying a
    /// [`TrailerBlock`]; meaning not known beyond selecting the form).
    pub leading: u32,
    /// The GUID block, `Some` when the leading word is `1`.
    pub block: Option<TrailerBlock>,
    /// The module versions this segment records, in stored order (`Application`, `Server` and
    /// possibly others; how they relate to the document's module table is not known).
    pub modules: Vec<ModuleVersion>,
}

/// A parsed `MetaStream.dat`.
#[derive(Clone, Debug, PartialEq, Eq, Hash)]
pub struct MetaStream {
    /// The header.
    pub header: MetaHeader,
    /// The type table. Record tags in `BulkStream.dat` are indexes into it, so its order
    /// matters.
    pub types: Vec<TypeEntry>,
    /// Ids of the root objects, ascending.
    pub roots: Vec<u64>,
    /// Where each object's record starts, sorted by id.
    pub primary: Vec<IndexEntry>,
    /// Where the embedded base section of some objects' records starts, sorted by id.
    pub secondary: Vec<IndexEntry>,
    /// The id the writer would allocate next.
    pub next_object_id: u64,
    /// The trailer table of the 2707 grammar. The 2707 grammar always stores it (a missing
    /// one is written as an empty table); the old grammar never does, and the reader produces
    /// `None` for it.
    pub trailer: Option<MetaTrailer>,
}

/// [`canonical_uuid`] of `text`, or [`NIL_GUID`] when `text` is not a UUID: a malformed
/// version id does not make a stream unreadable, it reads (and saves) as the all-zero UUID.
#[must_use]
pub fn uuid_or_nil(text: &str) -> String {
    canonical_uuid(text).unwrap_or_else(|| NIL_GUID.to_owned())
}

/// The canonical form of a version id in the 2707 header's UUID list: 36 lowercase characters
/// in the 8-4-4-4-12 dashed layout, or `None` when `text` is not a UUID.
///
/// Accepted forms (hexadecimal digits of either case): 32 digits without dashes, or the dashed
/// layout (a dash after the first eight digits requires all four dashes), either one optionally
/// wrapped in one pair of braces. Nothing may follow; an empty text is not a UUID.
#[must_use]
pub fn canonical_uuid(text: &str) -> Option<String> {
    let inner = match text.strip_prefix('{') {
        Some(rest) => rest.strip_suffix('}')?,
        None => text,
    };
    let b = inner.as_bytes();
    const DASHES: [usize; 4] = [8, 13, 18, 23];
    let digits: Vec<u8> = if b.len() == 36 && b[8] == b'-' {
        if DASHES.iter().any(|&i| b[i] != b'-') {
            return None;
        }
        b.iter()
            .enumerate()
            .filter(|(i, _)| !DASHES.contains(i))
            .map(|(_, &c)| c)
            .collect()
    } else if b.len() == 32 {
        b.to_vec()
    } else {
        return None;
    };
    if !digits.iter().all(u8::is_ascii_hexdigit) {
        return None;
    }
    let h = String::from_utf8(digits).ok()?.to_ascii_lowercase();
    Some(format!(
        "{}-{}-{}-{}-{}",
        &h[..8],
        &h[8..12],
        &h[12..16],
        &h[16..20],
        &h[20..]
    ))
}

fn read_index(r: &mut Reader<'_>) -> Result<Vec<IndexEntry>> {
    let n = r.count(16)?;
    let mut out = Vec::with_capacity(n);
    for _ in 0..n {
        out.push(IndexEntry {
            id: r.u64()?,
            offset: r.u64()?,
        });
    }
    Ok(out)
}

fn write_index(out: &mut Vec<u8>, index: &[IndexEntry]) -> Result<()> {
    put_count(out, index.len(), META)?;
    for e in index {
        put_u64(out, e.id);
        put_u64(out, e.offset);
    }
    Ok(())
}

impl MetaStream {
    /// Parse a whole `MetaStream.dat`. Only the encoding is checked here; see
    /// [`crate::Design::check`] for the consistency rules.
    ///
    /// # Errors
    ///
    /// [`F3dError::Truncated`], [`F3dError::TrailingData`] or [`F3dError::Invalid`] (an
    /// unsupported header constant); [`F3dError::NewerSchema`] for a revision above
    /// [`MAX_STREAM_REVISION`], and the errors of [`check_type_version`] for the first type
    /// entry that fails it.
    pub fn parse(data: &[u8]) -> Result<Self> {
        let mut r = Reader::new(data, META);
        let segment_name = r.narrow()?;
        let reserved_a = r.u32()?;
        let segment_guid = r.wide()?;
        let build_stamp = r.u32()?;
        let const_at = r.pos();
        let constant_a = r.u32()?;
        // The header constant selects the grammar of the rest of the stream.
        let (
            format_words,
            segment_type,
            module,
            segment_number,
            reserved_b,
            constant_b,
            reserved_c,
            uuids,
        ) = match constant_a {
            HEADER_CONSTANT_A => {
                let segment_type = r.narrow()?;
                let reserved_b = r.u32()?;
                let constant_b = r.u32()?;
                let reserved_c = r.u32()?;
                (
                    None,
                    segment_type,
                    None,
                    None,
                    reserved_b,
                    constant_b,
                    reserved_c,
                    None,
                )
            }
            HEADER_CONSTANT_A_2707 => {
                let w0 = r.u32()?;
                let w1 = r.u32()?;
                let segment_type = r.narrow()?;
                let module = r.narrow()?;
                let segment_number = r.u32()?;
                // The word after the segment number counts the segment's previously saved
                // version ids that follow, before the type table (none in every known stream).
                // Each is kept in its canonical form; one that is not a UUID becomes the nil UUID.
                let uuid_count = r.count(4)?;
                let mut uuids = Vec::with_capacity(capacity_for::<WideString>(uuid_count));
                for _ in 0..uuid_count {
                    let text = r.wide()?.to_string_lossy();
                    uuids.push(WideString::from(uuid_or_nil(&text).as_str()));
                }
                (
                    Some([w0, w1]),
                    segment_type,
                    Some(module),
                    Some(segment_number),
                    0,
                    0,
                    0,
                    Some(uuids),
                )
            }
            other if other > MAX_STREAM_REVISION => {
                return Err(F3dError::NewerSchema(format!(
                    "{META} revision {other} is above {MAX_STREAM_REVISION}"
                )));
            }
            other => {
                return Err(F3dError::invalid(
                    META,
                    Some(const_at),
                    format!(
                        "header constant {other} (expected {HEADER_CONSTANT_A} or {HEADER_CONSTANT_A_2707})"
                    ),
                ));
            }
        };
        let header = MetaHeader {
            segment_name,
            reserved_a,
            segment_guid,
            build_stamp,
            constant_a,
            format_words,
            segment_type,
            module,
            segment_number,
            reserved_b,
            constant_b,
            reserved_c,
            uuids,
        };
        let n = r.count(20)?;
        let mut types = Vec::with_capacity(capacity_for::<TypeEntry>(n));
        for _ in 0..n {
            let id = r.narrow()?;
            let parent = r.narrow()?;
            let version = r.u32()?;
            let module = r.narrow()?;
            // Each registered type is checked against its registered version as soon as its
            // entry's module is read, before its objects: the first failing entry ends the read.
            check_type_version(&id, version)?;
            let count = r.count(8)?;
            let mut objects = Vec::with_capacity(count);
            for _ in 0..count {
                objects.push(r.u64()?);
            }
            types.push(TypeEntry {
                id,
                parent,
                version,
                module,
                objects,
            });
        }
        let n = r.count(8)?;
        let mut roots = Vec::with_capacity(n);
        for _ in 0..n {
            roots.push(r.u64()?);
        }
        let primary = read_index(&mut r)?;
        let secondary = read_index(&mut r)?;
        let next_object_id = r.u64()?;
        // The 2707 grammar stores a trailer table after the next object id; the old grammar
        // ends the stream there. The leading word selects the form: `0` stores the module
        // table directly, `1` stores a GUID block ([`TrailerBlock`]) before it.
        let trailer = if constant_a == HEADER_CONSTANT_A_2707 {
            let leading_at = r.pos();
            let leading = r.u32()?;
            let block = match leading {
                0 => None,
                1 => {
                    let word_a = r.u32()?;
                    let word_b = r.u32()?;
                    // Two words separate the block's fields; they are `0` in every known
                    // block trailer and are stored as read.
                    let sep_a = r.u32()?;
                    let guid_a = r.wide()?;
                    let sep_b = r.u32()?;
                    let guid_b = r.wide()?;
                    let word_x = r.u32()?;
                    Some(TrailerBlock {
                        word_a,
                        word_b,
                        sep_a,
                        guid_a,
                        sep_b,
                        guid_b,
                        word_x,
                    })
                }
                other => {
                    return Err(F3dError::invalid(
                        META,
                        Some(leading_at),
                        format!("trailer leading word {other} (expected 0 or 1)"),
                    ));
                }
            };
            let n = r.count(8)?;
            let mut modules = Vec::with_capacity(capacity_for::<ModuleVersion>(n));
            for _ in 0..n {
                modules.push(ModuleVersion {
                    module: r.narrow()?,
                    version: r.u32()?,
                });
            }
            Some(MetaTrailer {
                leading,
                block,
                modules,
            })
        } else {
            None
        };
        r.finish()?;
        Ok(Self {
            header,
            types,
            roots,
            primary,
            secondary,
            next_object_id,
            trailer,
        })
    }

    /// Number of bytes [`Self::write`] produces.
    #[must_use]
    pub fn encoded_len(&self) -> usize {
        let h = &self.header;
        let header = h.segment_name.encoded_len()
            + h.segment_guid.encoded_len()
            + h.segment_type.encoded_len()
            + 4 * 6
            + match h.constant_a {
                // The 2707 grammar stores seven words (the extra two after the first constant
                // and the segment number, less the two old reserved words; the UUID count word
                // takes the place of the trailing reserved word) plus the module and the UUID
                // list.
                HEADER_CONSTANT_A_2707 => {
                    4 + h.module.as_ref().map_or(0, |m| m.encoded_len())
                        // Every id is written in its 36-character canonical form.
                        + h.uuids
                            .as_ref()
                            .map_or(0, |uuids| uuids.len() * (4 + 2 * 36))
                }
                _ => 0,
            };
        let types: usize = self
            .types
            .iter()
            .map(|t| {
                t.id.encoded_len()
                    + t.parent.encoded_len()
                    + t.module.encoded_len()
                    + 8
                    + 8 * t.objects.len()
            })
            .sum();
        let trailer = match &self.trailer {
            Some(t) if h.constant_a == HEADER_CONSTANT_A_2707 => {
                // Leading word and module count word, then the block's five words and two
                // GUIDs when it carries one.
                8 + t
                    .block
                    .as_ref()
                    .map_or(0, |b| 20 + b.guid_a.encoded_len() + b.guid_b.encoded_len())
                    + t.modules
                        .iter()
                        .map(|m| m.module.encoded_len() + 4)
                        .sum::<usize>()
            }
            // The 2707 grammar always stores the table; a missing one is written as an empty
            // table.
            None if h.constant_a == HEADER_CONSTANT_A_2707 => 8,
            _ => 0,
        };
        header
            + 4
            + types
            + 4
            + 8 * self.roots.len()
            + 4
            + 16 * self.primary.len()
            + 4
            + 16 * self.secondary.len()
            + 8
            + trailer
    }

    /// Append the encoded stream to `out`.
    ///
    /// # Errors
    ///
    /// [`F3dError::Invalid`] when a count does not fit in 32 bits, or when the trailer's
    /// leading word and GUID block disagree (the combinations the parser reads back are
    /// `0` with no block and `1` with one).
    pub fn write(&self, out: &mut Vec<u8>) -> Result<()> {
        out.reserve(self.encoded_len());
        let h = &self.header;
        put_narrow(out, &h.segment_name, META)?;
        put_u32(out, h.reserved_a);
        put_wide(out, &h.segment_guid, META)?;
        put_u32(out, h.build_stamp);
        put_u32(out, h.constant_a);
        if h.constant_a == HEADER_CONSTANT_A_2707 {
            // The 2707 grammar always stores the two words, the module and the segment
            // number; missing values are stored as zeroes or an empty string (no real stream
            // is known without them).
            let [w0, w1] = h.format_words.unwrap_or([0, 0]);
            put_u32(out, w0);
            put_u32(out, w1);
            put_narrow(out, &h.segment_type, META)?;
            match &h.module {
                Some(m) => put_narrow(out, m, META)?,
                None => put_narrow(out, &NarrowString::default(), META)?,
            }
            put_u32(out, h.segment_number.unwrap_or(0));
            match &h.uuids {
                Some(uuids) => {
                    put_count(out, uuids.len(), META)?;
                    for u in uuids {
                        let canonical = uuid_or_nil(&u.to_string_lossy());
                        put_wide(out, &WideString::from(canonical.as_str()), META)?;
                    }
                }
                // The 2707 grammar always stores the list; a missing one is stored as an
                // empty list (no real stream is known without one).
                None => put_count(out, 0, META)?,
            }
        } else {
            put_narrow(out, &h.segment_type, META)?;
            put_u32(out, h.reserved_b);
            put_u32(out, h.constant_b);
            put_u32(out, h.reserved_c);
        }
        put_count(out, self.types.len(), META)?;
        for t in &self.types {
            put_narrow(out, &t.id, META)?;
            put_narrow(out, &t.parent, META)?;
            put_u32(out, t.version);
            put_narrow(out, &t.module, META)?;
            put_count(out, t.objects.len(), META)?;
            for &id in &t.objects {
                put_u64(out, id);
            }
        }
        put_count(out, self.roots.len(), META)?;
        for &id in &self.roots {
            put_u64(out, id);
        }
        write_index(out, &self.primary)?;
        write_index(out, &self.secondary)?;
        put_u64(out, self.next_object_id);
        if h.constant_a == HEADER_CONSTANT_A_2707 {
            // The 2707 grammar always stores the trailer table; a missing one is stored as an
            // empty table (no real stream is known without one).
            match &self.trailer {
                Some(t) => {
                    // The combinations the parser reads back: `0` stores no block, `1`
                    // stores one; anything else selects no known form.
                    match (t.leading, t.block.is_some()) {
                        (0, false) | (1, true) => {}
                        (0, true) => {
                            return Err(F3dError::invalid(
                                META,
                                None,
                                "trailer leading word 0 with a GUID block",
                            ));
                        }
                        (1, false) => {
                            return Err(F3dError::invalid(
                                META,
                                None,
                                "trailer leading word 1 without a GUID block",
                            ));
                        }
                        (other, _) => {
                            return Err(F3dError::invalid(
                                META,
                                None,
                                format!("trailer leading word {other} (expected 0 or 1)"),
                            ));
                        }
                    }
                    put_u32(out, t.leading);
                    if let Some(b) = &t.block {
                        put_u32(out, b.word_a);
                        put_u32(out, b.word_b);
                        // The two words that separate the block's fields are stored as read.
                        put_u32(out, b.sep_a);
                        put_wide(out, &b.guid_a, META)?;
                        put_u32(out, b.sep_b);
                        put_wide(out, &b.guid_b, META)?;
                        put_u32(out, b.word_x);
                    }
                    put_count(out, t.modules.len(), META)?;
                    for m in &t.modules {
                        put_narrow(out, &m.module, META)?;
                        put_u32(out, m.version);
                    }
                }
                None => {
                    put_u32(out, 0);
                    put_count(out, 0, META)?;
                }
            }
        }
        Ok(())
    }

    /// The encoded stream.
    ///
    /// # Errors
    ///
    /// As [`Self::write`].
    pub fn to_vec(&self) -> Result<Vec<u8>> {
        let mut out = Vec::with_capacity(self.encoded_len());
        self.write(&mut out)?;
        Ok(out)
    }

    /// Index of the type with id `id` (byte comparison).
    #[must_use]
    pub fn type_index(&self, id: &[u8]) -> Option<usize> {
        self.types.iter().position(|t| t.id.as_bytes() == id)
    }

    /// The type hierarchy view of the table.
    ///
    /// # Errors
    ///
    /// [`F3dError::Invalid`] when a type id is listed twice.
    pub fn hierarchy(&self) -> Result<TypeHierarchy> {
        TypeHierarchy::new(&self.types)
    }

    /// The position of object `id` in the primary index.
    #[must_use]
    pub fn primary_position(&self, id: u64) -> Option<usize> {
        self.primary.binary_search_by_key(&id, |e| e.id).ok()
    }

    /// The secondary-index entry of object `id`.
    #[must_use]
    pub fn secondary_entry(&self, id: u64) -> Option<IndexEntry> {
        self.secondary
            .binary_search_by_key(&id, |e| e.id)
            .ok()
            .map(|i| self.secondary[i])
    }

    /// For every object id in the type table, the index of its type.
    ///
    /// # Errors
    ///
    /// [`F3dError::Invalid`] when an id is listed under two types.
    pub fn object_types(&self) -> Result<HashMap<u64, usize>> {
        let total = self.types.iter().map(|t| t.objects.len()).sum();
        let mut map = HashMap::with_capacity(total);
        for (i, t) in self.types.iter().enumerate() {
            for &id in &t.objects {
                if map.insert(id, i).is_some() {
                    return Err(F3dError::invalid(
                        META,
                        None,
                        format!("object {id} is listed under two types"),
                    ));
                }
            }
        }
        Ok(map)
    }
}

/// Parent links of a type table, resolved to indexes.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct TypeHierarchy {
    parents: Vec<Option<usize>>,
    dangling: Vec<usize>,
    cyclic: Vec<usize>,
}

/// The types whose chain of parents runs into a loop (in a loop or leading to one), ascending.
fn find_cyclic(parents: &[Option<usize>]) -> Vec<usize> {
    #[derive(Clone, Copy, PartialEq, Eq)]
    enum State {
        Unvisited,
        OnPath,
        Acyclic,
        Cyclic,
    }
    let mut state = vec![State::Unvisited; parents.len()];
    let mut path = Vec::new();
    for start in 0..parents.len() {
        let mut current = Some(start);
        // Walk up until reaching a type whose fate is known, the top, or the walk itself.
        let outcome = loop {
            let Some(i) = current else {
                break State::Acyclic;
            };
            match state[i] {
                State::Unvisited => {
                    state[i] = State::OnPath;
                    path.push(i);
                    current = parents[i];
                }
                State::OnPath => break State::Cyclic,
                known => break known,
            }
        };
        for i in path.drain(..) {
            state[i] = outcome;
        }
    }
    (0..parents.len())
        .filter(|&i| state[i] == State::Cyclic)
        .collect()
}

impl TypeHierarchy {
    /// Resolve the parent ids of `types`.
    ///
    /// # Errors
    ///
    /// [`F3dError::Invalid`] when a type id is listed twice.
    pub fn new(types: &[TypeEntry]) -> Result<Self> {
        let mut by_id: HashMap<&[u8], usize> = HashMap::with_capacity(types.len());
        for (i, t) in types.iter().enumerate() {
            if by_id.insert(t.id.as_bytes(), i).is_some() {
                return Err(F3dError::invalid(
                    META,
                    None,
                    format!("type {} is listed twice", t.id),
                ));
            }
        }
        let mut dangling = Vec::new();
        let parents = types
            .iter()
            .enumerate()
            .map(|(i, t)| {
                if t.parent.is_empty() {
                    return None;
                }
                let p = by_id.get(t.parent.as_bytes()).copied();
                if p.is_none() {
                    dangling.push(i);
                }
                p
            })
            .collect::<Vec<_>>();
        let cyclic = find_cyclic(&parents);
        Ok(Self {
            parents,
            dangling,
            cyclic,
        })
    }

    /// Types whose chain of parents loops (none in a well-formed table, whose chains all end
    /// at a type with an empty parent id), ascending.
    #[must_use]
    pub fn cyclic(&self) -> &[usize] {
        &self.cyclic
    }

    /// The parent of type `index`; `None` for a root or a parent missing from the table.
    #[must_use]
    pub fn parent(&self, index: usize) -> Option<usize> {
        self.parents.get(index).copied().flatten()
    }

    /// Types whose parent id is not in the table (none in a well-formed table, which is closed
    /// under "parent of").
    #[must_use]
    pub fn dangling(&self) -> &[usize] {
        &self.dangling
    }

    /// The ancestors of type `index`, nearest first. Stops at a cycle.
    pub fn ancestors(&self, index: usize) -> impl Iterator<Item = usize> + '_ {
        let mut current = index;
        let mut steps = 0;
        std::iter::from_fn(move || {
            steps += 1;
            if steps > self.parents.len() {
                return None;
            }
            current = self.parent(current)?;
            Some(current)
        })
    }

    /// Whether `ancestor` is a (strict) ancestor of `index`.
    #[must_use]
    pub fn is_ancestor(&self, ancestor: usize, index: usize) -> bool {
        self.ancestors(index).any(|a| a == ancestor)
    }
}

#[cfg(test)]
mod tests {
    use std::mem::size_of;

    use super::*;

    fn sample() -> MetaStream {
        MetaStream {
            header: MetaHeader::design(0x0800_FACE),
            types: vec![
                TypeEntry {
                    id: "B".into(),
                    parent: "A".into(),
                    version: 2,
                    module: "Fusion".into(),
                    objects: vec![0, 5],
                },
                TypeEntry {
                    id: BASE_ENTITY_TYPE.into(),
                    ..TypeEntry::default()
                },
                TypeEntry {
                    id: "A".into(),
                    parent: BASE_ENTITY_TYPE.into(),
                    version: 1,
                    module: "CommonData".into(),
                    objects: vec![3],
                },
            ],
            roots: vec![0],
            primary: vec![
                IndexEntry { id: 0, offset: 0 },
                IndexEntry { id: 3, offset: 40 },
                IndexEntry { id: 5, offset: 80 },
            ],
            secondary: vec![IndexEntry { id: 0, offset: 20 }],
            next_object_id: 6,
            trailer: None,
        }
    }

    fn sample_2707() -> MetaStream {
        let mut m = sample();
        m.header = MetaHeader::design_2707(1234);
        m.trailer = Some(MetaTrailer {
            leading: 0,
            block: None,
            modules: vec![
                ModuleVersion {
                    module: "Application".into(),
                    version: 10,
                },
                ModuleVersion {
                    module: "Server".into(),
                    version: 7,
                },
                ModuleVersion {
                    module: "VolField".into(),
                    version: 7,
                },
            ],
        });
        m
    }

    #[test]
    fn round_trip_2707_header_and_trailer() {
        let mut m = sample_2707();
        // The two format words round-trip whatever values the header carries; a synthetic
        // pair keeps the offsets under test without pinning the reference build's words
        // (the canonical pair lives in the constructor and in the corpus check).
        m.header.format_words = Some([7, 8]);
        let bytes = m.to_vec().unwrap();
        assert_eq!(bytes.len(), m.encoded_len());
        assert_eq!(MetaStream::parse(&bytes).unwrap(), m);
        // Build stamp at 0x5A, constant 8 at 0x5E, the two words after it; the header ends at
        // 0x97 (name, word, GUID, stamp, three words, segment type, module, segment number and
        // UUID count).
        assert_eq!(&bytes[0x5A..0x5E], &1234u32.to_le_bytes());
        assert_eq!(&bytes[0x5E..0x62], &HEADER_CONSTANT_A_2707.to_le_bytes());
        assert_eq!(&bytes[0x62..0x66], &7u32.to_le_bytes());
        assert_eq!(&bytes[0x66..0x6A], &8u32.to_le_bytes());
        assert_eq!(&bytes[0x6A..0x6E], &23u32.to_le_bytes()); // len("FusionDesignSegmentType")
        assert_eq!(&bytes[0x85..0x89], &6u32.to_le_bytes()); // len("Fusion")
        assert_eq!(&bytes[0x8F..0x93], &1u32.to_le_bytes()); // segment number
        assert_eq!(&bytes[0x93..0x97], &0u32.to_le_bytes()); // UUID count (empty list)
        // The trailer table follows the next object id and ends the stream: leading word,
        // entry count, then (module, version) pairs.
        let t = m.encoded_len() - 57;
        assert_eq!(&bytes[t..t + 4], &0u32.to_le_bytes());
        assert_eq!(&bytes[t + 4..t + 8], &3u32.to_le_bytes());
    }

    #[test]
    fn trailer_block_round_trips() {
        let mut m = sample_2707();
        m.trailer = Some(MetaTrailer {
            leading: 1,
            block: Some(TrailerBlock {
                word_a: 0x5FDF_1F50,
                word_b: 0x474E_FA52,
                sep_a: 0,
                guid_a: WideString::from("cb363240-9648-48d9-aa53-cbd211f3aa0f"),
                sep_b: 0,
                guid_b: WideString::from("035d3711-4b0e-4bc2-a8bc-950b4da0ea06"),
                word_x: 3,
            }),
            modules: vec![ModuleVersion {
                module: "Application".into(),
                version: 10,
            }],
        });
        let bytes = m.to_vec().unwrap();
        assert_eq!(bytes.len(), m.encoded_len());
        assert_eq!(MetaStream::parse(&bytes).unwrap(), m);
        // The block form: leading word, the two block words, a separator word, then the
        // first GUID's length. Trailer = 7 words + 2 GUIDs + module count word + one module.
        let t = m.encoded_len() - (4 * 7 + 2 * 76 + 19);
        assert_eq!(&bytes[t..t + 4], &1u32.to_le_bytes());
        assert_eq!(&bytes[t + 4..t + 8], &0x5FDF_1F50u32.to_le_bytes());
        assert_eq!(&bytes[t + 8..t + 12], &0x474E_FA52u32.to_le_bytes());
        assert_eq!(&bytes[t + 12..t + 16], &0u32.to_le_bytes());
        assert_eq!(&bytes[t + 16..t + 20], &36u32.to_le_bytes());
        // A leading word other than 0 or 1 selects no known form: the writer refuses it,
        // and the parser rejects a stream that carries one.
        let mut bad = m.clone();
        bad.trailer.as_mut().unwrap().leading = 2;
        assert!(matches!(bad.to_vec(), Err(F3dError::Invalid { .. })));
        let mut forged = bytes.clone();
        forged[t..t + 4].copy_from_slice(&2u32.to_le_bytes());
        assert!(matches!(
            MetaStream::parse(&forged),
            Err(F3dError::Invalid { .. })
        ));
    }

    #[test]
    fn trailer_separator_words_are_preserved() {
        // The two words that separate the block's fields are `0` in every known block
        // trailer, but a stream storing something else must round-trip unchanged.
        let mut m = sample_2707();
        m.trailer = Some(MetaTrailer {
            leading: 1,
            block: Some(TrailerBlock {
                word_a: 1,
                word_b: 2,
                sep_a: 7,
                guid_a: WideString::from("cb363240-9648-48d9-aa53-cbd211f3aa0f"),
                sep_b: 9,
                guid_b: WideString::from("035d3711-4b0e-4bc2-a8bc-950b4da0ea06"),
                word_x: 3,
            }),
            modules: Vec::new(),
        });
        let bytes = m.to_vec().unwrap();
        assert_eq!(MetaStream::parse(&bytes).unwrap(), m);
    }

    #[test]
    fn writer_rejects_inconsistent_trailers() {
        // The writer refuses the combinations its own parser cannot read back.
        let mut m = sample_2707();
        // Leading word 0 carries no block in every known stream.
        m.trailer.as_mut().unwrap().block = Some(TrailerBlock::default());
        assert!(matches!(m.to_vec(), Err(F3dError::Invalid { .. })));
        // Leading word 1 carries one.
        m.trailer.as_mut().unwrap().leading = 1;
        assert!(m.to_vec().is_ok());
        m.trailer.as_mut().unwrap().block = None;
        assert!(matches!(m.to_vec(), Err(F3dError::Invalid { .. })));
    }

    #[test]
    fn unknown_header_constants_are_rejected() {
        let mut m = sample_2707();
        m.header.constant_a = 5;
        assert!(matches!(
            MetaStream::parse(&m.to_vec().unwrap()),
            Err(F3dError::Invalid { .. })
        ));
    }

    #[test]
    fn meta_2707_uuid_list_is_read_before_the_type_table() {
        // The word after the segment number counts the UUID list that follows; a nonempty
        // list must be read before the type table instead of being skipped as a reserved
        // word (which shifted every later read).
        let mut m = sample_2707();
        m.header.uuids = Some(vec![
            WideString::from("035d3711-1234-5678-9abc-def012345678"),
            WideString::from("00000000-0000-0000-0000-000000000000"),
        ]);
        let bytes = m.to_vec().unwrap();
        assert_eq!(bytes.len(), m.encoded_len());
        // The count word follows the segment number word at 0x8F.
        assert_eq!(&bytes[0x93..0x97], &2u32.to_le_bytes());
        let p = MetaStream::parse(&bytes).unwrap();
        assert_eq!(p, m);
        assert_eq!(p.types, m.types);
        // A count that overruns the stream is rejected instead of misreading the table.
        let mut corrupt = bytes.clone();
        corrupt[0x93..0x97].copy_from_slice(&1_000_000u32.to_le_bytes());
        assert!(matches!(
            MetaStream::parse(&corrupt),
            Err(F3dError::Truncated { .. })
        ));
    }

    #[test]
    fn canonical_uuid_forms() {
        let want = Some("035d3711-1234-5678-9abc-def012345678".to_owned());
        for form in [
            "035D3711-1234-5678-9ABC-DEF012345678",
            "{035D3711-1234-5678-9ABC-DEF012345678}",
            "035d3711123456789abcdef012345678",
            "{035d3711123456789ABCDEF012345678}",
        ] {
            assert_eq!(canonical_uuid(form), want, "{form}");
        }
        for bad in [
            "",
            "035d3711-12345678-9abc-def012345678",
            "{035d3711-1234-5678-9abc-def012345678",
            "035d3711-1234-5678-9abc-def012345678}",
            "035d3711-1234-5678-9abc-def012345678x",
            "035d3711123456789abcdef01234567g",
        ] {
            assert_eq!(canonical_uuid(bad), None, "{bad}");
        }
    }

    #[test]
    fn capacity_for_clamps_before_overflow() {
        // A count decoded from an 8-byte wire entry is bounded by the stream, but the
        // in-memory entry is larger, so n * size_of can overflow the reservation on
        // 32-bit targets; the clamp must keep the product within the largest allocation
        // the allocator accepts (`isize::MAX` bytes).
        let clamped = capacity_for::<ModuleVersion>(usize::MAX);
        assert_eq!(clamped, isize::MAX as usize / size_of::<ModuleVersion>());
        assert!(clamped.checked_mul(size_of::<ModuleVersion>()).is_some());
        // Counts that fit are untouched.
        assert_eq!(capacity_for::<u64>(1024), 1024);
    }

    #[test]
    fn meta_2707_without_trailer_is_rejected() {
        let mut m = sample_2707();
        m.trailer = None;
        let bytes = m.to_vec().unwrap();
        // The writer stores an empty table; a stream with none is truncated.
        assert!(MetaStream::parse(&bytes[..bytes.len() - 8]).is_err());
    }

    #[test]
    fn round_trip_and_header_offsets() {
        let m = sample();
        let bytes = m.to_vec().unwrap();
        assert_eq!(bytes.len(), m.encoded_len());
        assert_eq!(MetaStream::parse(&bytes).unwrap(), m);
        // Build stamp at 0x5A, constant 4 at 0x5E, type count at 0x78.
        assert_eq!(&bytes[0x5A..0x5E], &0x0800_FACEu32.to_le_bytes());
        assert_eq!(&bytes[0x5E..0x62], &4u32.to_le_bytes());
        assert_eq!(&bytes[0x78..0x7C], &3u32.to_le_bytes());
        assert!(MetaStream::parse(&bytes[..bytes.len() - 1]).is_err());
    }

    #[test]
    fn hierarchy_resolves_parents() {
        let m = sample();
        let h = m.hierarchy().unwrap();
        assert_eq!(h.parent(0), Some(2));
        assert_eq!(h.ancestors(0).collect::<Vec<_>>(), [2, 1]);
        assert!(h.is_ancestor(1, 0));
        assert!(h.dangling().is_empty());
        assert!(h.cyclic().is_empty());
        assert_eq!(m.object_types().unwrap()[&3], 2);
        assert_eq!(m.secondary_entry(0).unwrap().offset, 20);
        assert_eq!(m.primary_position(5), Some(2));
    }

    #[test]
    fn parent_loops_are_found() {
        let t = |id: &str, parent: &str| TypeEntry {
            id: id.into(),
            parent: parent.into(),
            ..TypeEntry::default()
        };
        // 0 is a root, 1 and 2 form a loop, 3 hangs below the loop, 4 is its own parent.
        let types = [
            t("a", ""),
            t("b", "c"),
            t("c", "b"),
            t("d", "b"),
            t("e", "e"),
        ];
        let h = TypeHierarchy::new(&types).unwrap();
        assert_eq!(h.cyclic(), [1, 2, 3, 4]);
        assert!(h.ancestors(3).count() <= types.len());
    }
}
