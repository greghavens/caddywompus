//! One design segment: the `MetaStream.dat` / `BulkStream.dat` pair.
//!
//! `BulkStream.dat` is a sequence of object records laid out in object id order, each at the
//! offset the primary index gives. A record starts with a header:
//!
//! | field | encoding |
//! |---|---|
//! | tag | narrow string of decimal digits: [`TAG_BASE`] + index of the object's type |
//! | object id | `u64` |
//! | root name | narrow string, non-empty exactly for root objects |
//!
//! The body follows and runs to the next record. For objects with a secondary-index entry the
//! body is split: the application part comes first, then, at the secondary offset, an embedded
//! base section with its own header (the tag of the core ancestor type, the same id and root
//! name) followed by the core part. Bodies are kept as bytes and written back exactly;
//! [`crate::typed`] decodes them member by member.

use std::borrow::Cow;
use std::collections::HashSet;
use std::fmt;

use crate::blob::{BlobReference, scan_blob_references};
use crate::codec::{Reader, put_narrow_bytes, put_u64};
use crate::error::{F3dError, Result};
use crate::meta::{IndexEntry, MetaHeader, MetaStream, TypeEntry, TypeHierarchy};
use crate::schema::{TAG_BASE, base_section_type, tag_for_type, tag_names_type, type_for_tag};

const BULK: &str = "BulkStream.dat";

/// The decoded header of a record or of an embedded base section.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct RecordHeader<'d> {
    /// The tag's digits as stored.
    pub tag_text: &'d [u8],
    /// The tag's value; 0 for an empty tag, which names no type (Fusion skips such an
    /// object; [`Design::check`] reports it).
    pub tag: u32,
    /// Object id.
    pub id: u64,
    /// Root name (empty for objects that are not roots).
    pub root_name: &'d [u8],
    /// Encoded length of the header in bytes.
    pub len: usize,
}

impl<'d> RecordHeader<'d> {
    /// Decode a header at `offset` of `data`.
    ///
    /// # Errors
    ///
    /// [`F3dError::Truncated`], or [`F3dError::Invalid`] for a non-empty tag that is not a
    /// decimal number that fits in 32 bits (Fusion reports such a file as corrupt).
    pub fn parse(data: &'d [u8], offset: usize) -> Result<Self> {
        let mut r = Reader::at(data, offset, BULK);
        let tag_text = r.narrow_bytes()?;
        let tag = parse_tag(tag_text).ok_or_else(|| {
            F3dError::invalid(
                BULK,
                Some(offset),
                format!(
                    "record tag {:?} is not a decimal number",
                    String::from_utf8_lossy(tag_text)
                ),
            )
        })?;
        let id = r.u64()?;
        let root_name = r.narrow_bytes()?;
        Ok(Self {
            tag_text,
            tag,
            id,
            root_name,
            len: r.pos() - offset,
        })
    }

    /// The type index the tag names (`None` for a tag below [`TAG_BASE`]).
    #[must_use]
    pub const fn type_index(&self) -> Option<u32> {
        type_for_tag(self.tag)
    }

    /// Whether the tag is spelled the way the writer spells it (no leading zeros).
    #[must_use]
    pub fn tag_is_canonical(&self) -> bool {
        self.tag_text == self.tag.to_string().as_bytes()
    }
}

fn parse_tag(text: &[u8]) -> Option<u32> {
    if text.is_empty() {
        return Some(0);
    }
    if !text.iter().all(u8::is_ascii_digit) {
        return None;
    }
    std::str::from_utf8(text).ok()?.parse().ok()
}

fn write_header(out: &mut Vec<u8>, type_index: u32, id: u64, root_name: &[u8]) -> Result<()> {
    let tag = tag_for_type(type_index).ok_or_else(|| {
        F3dError::invalid(BULK, None, format!("type index {type_index} too large"))
    })?;
    put_narrow_bytes(out, tag.to_string().as_bytes(), BULK)?;
    put_u64(out, id);
    put_narrow_bytes(out, root_name, BULK)
}

/// An embedded base section inside a record.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct BaseSection<'d> {
    /// Byte offset of the section header in `BulkStream.dat` (the secondary-index offset).
    pub offset: u64,
    /// The section header.
    pub header: RecordHeader<'d>,
    /// The core part of the data, after the section header.
    pub data: &'d [u8],
}

/// One object record of `BulkStream.dat`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct Record<'d> {
    /// Byte offset of the record in `BulkStream.dat` (the primary-index offset).
    pub offset: u64,
    /// The whole record, header included.
    pub bytes: &'d [u8],
    /// The record header.
    pub header: RecordHeader<'d>,
    /// The body after the header: the application part when the record has a base section,
    /// otherwise the whole body.
    pub body: &'d [u8],
    /// The embedded base section, for objects with a secondary-index entry.
    pub section: Option<BaseSection<'d>>,
}

impl<'d> Record<'d> {
    /// Object id.
    #[must_use]
    pub const fn id(&self) -> u64 {
        self.header.id
    }

    /// Index of the object's type in the type table, as the tag names it.
    #[must_use]
    pub const fn type_index(&self) -> Option<u32> {
        self.header.type_index()
    }

    /// The root name, empty for objects that are not roots.
    #[must_use]
    pub const fn root_name(&self) -> &'d [u8] {
        self.header.root_name
    }

    /// The record as writable data, borrowing the bytes.
    ///
    /// # Errors
    ///
    /// [`F3dError::Invalid`] when a tag is below [`TAG_BASE`].
    pub fn to_data(&self) -> Result<RecordData<'d>> {
        let index = |h: &RecordHeader<'_>, at: u64| {
            h.type_index().ok_or_else(|| {
                F3dError::invalid(
                    BULK,
                    Some(at as usize),
                    format!("tag {} below {TAG_BASE}", h.tag),
                )
            })
        };
        Ok(RecordData {
            type_index: index(&self.header, self.offset)?,
            id: self.header.id,
            root_name: Cow::Borrowed(self.header.root_name),
            body: Cow::Borrowed(self.body),
            section: match &self.section {
                None => None,
                Some(s) => Some(SectionData {
                    type_index: index(&s.header, s.offset)?,
                    root_name: Cow::Borrowed(s.header.root_name),
                    data: Cow::Borrowed(s.data),
                }),
            },
        })
    }
}

/// The content of an embedded base section, for writing.
#[derive(Clone, Debug, PartialEq, Eq, Hash)]
pub struct SectionData<'d> {
    /// Index of the core ancestor type whose section this is.
    pub type_index: u32,
    /// Root name repeated in the section header (the record's root name).
    pub root_name: Cow<'d, [u8]>,
    /// The core part of the data.
    pub data: Cow<'d, [u8]>,
}

/// The content of one record, for writing.
#[derive(Clone, Debug, PartialEq, Eq, Hash)]
pub struct RecordData<'d> {
    /// Index of the object's concrete type in the type table.
    pub type_index: u32,
    /// Object id.
    pub id: u64,
    /// Root name; empty for objects that are not roots.
    pub root_name: Cow<'d, [u8]>,
    /// The body (the application part when there is a section).
    pub body: Cow<'d, [u8]>,
    /// The embedded base section.
    pub section: Option<SectionData<'d>>,
}

impl RecordData<'_> {
    /// Encoded length of the record.
    #[must_use]
    pub fn encoded_len(&self) -> usize {
        let header = |ty: u32, root: &[u8]| {
            4 + digits(u64::from(TAG_BASE) + u64::from(ty)) + 8 + 4 + root.len()
        };
        header(self.type_index, &self.root_name)
            + self.body.len()
            + self
                .section
                .as_ref()
                .map_or(0, |s| header(s.type_index, &s.root_name) + s.data.len())
    }

    /// A copy that owns its bytes.
    #[must_use]
    pub fn into_owned(self) -> RecordData<'static> {
        RecordData {
            type_index: self.type_index,
            id: self.id,
            root_name: Cow::Owned(self.root_name.into_owned()),
            body: Cow::Owned(self.body.into_owned()),
            section: self.section.map(|s| SectionData {
                type_index: s.type_index,
                root_name: Cow::Owned(s.root_name.into_owned()),
                data: Cow::Owned(s.data.into_owned()),
            }),
        }
    }
}

const fn digits(mut n: u64) -> usize {
    let mut d = 1;
    while n >= 10 {
        n /= 10;
        d += 1;
    }
    d
}

#[derive(Clone, Copy, Debug)]
struct Frame {
    start: usize,
    end: usize,
    header_len: usize,
    section: Option<(usize, usize)>,
}

/// A rule a design segment must satisfy; see [`Design::check`].
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub enum Rule {
    /// Every parent id in the type table names a listed type.
    ParentsListed,
    /// No chain of parent ids loops: every chain ends at a type with an empty parent id.
    HierarchyAcyclic,
    /// The segment has records, and the first (smallest) object id is 0, a root.
    FirstObject,
    /// The object ids of each type are strictly ascending.
    ObjectsAscending,
    /// Every object id is listed under exactly one type, and the ids listed in the type table
    /// are exactly those of the primary index.
    ObjectsMatchIndex,
    /// Root ids are ascending and each has a record.
    RootsIndexed,
    /// The trailer is greater than every object id.
    NextIdAbove,
    /// Each record header repeats its index entry's object id.
    RecordIds,
    /// Each tag is [`TAG_BASE`] plus the index of the object's type in the table, spelled in
    /// plain decimal.
    Tags,
    /// Root names are non-empty exactly for root objects.
    RootNames,
    /// The secondary index holds exactly the objects the module rule selects, each pointing at
    /// a section of the nearest core ancestor type with the record's id and root name.
    SecondaryIndex,
}

/// A violated rule, with a description of the first offending item.
#[derive(Clone, Debug, PartialEq, Eq, Hash)]
pub struct Issue {
    /// The rule.
    pub rule: Rule,
    /// What breaks it.
    pub detail: String,
}

impl fmt::Display for Issue {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{:?}: {}", self.rule, self.detail)
    }
}

/// A parsed design segment. The record framing is resolved when the segment is parsed; record
/// bodies are borrowed from the stream bytes, which are borrowed from the archive when the
/// member is Stored.
#[derive(Clone, Debug)]
pub struct Design<'a> {
    meta: MetaStream,
    hierarchy: TypeHierarchy,
    bulk: Cow<'a, [u8]>,
    frames: Vec<Frame>,
}

impl<'a> Design<'a> {
    /// Parse the two streams of a segment.
    ///
    /// # Errors
    ///
    /// Encoding errors of either stream, and [`F3dError::Invalid`] when the indexes cannot
    /// frame the records: primary offsets not starting at 0, not strictly increasing with id or
    /// beyond the stream; secondary entries not sorted, without a record, or not pointing inside
    /// their record's body at a readable section header; a type id listed twice.
    pub fn parse(meta: &[u8], bulk: Cow<'a, [u8]>) -> Result<Self> {
        Self::from_parts(MetaStream::parse(meta)?, bulk)
    }

    /// Parse the two streams of a segment in a sub-asset of `asset_type`, with that asset
    /// type's build refusals ([`MetaStream::parse_in`]).
    ///
    /// # Errors
    ///
    /// As [`Self::parse`].
    pub fn parse_in(meta: &[u8], bulk: Cow<'a, [u8]>, asset_type: &[u8]) -> Result<Self> {
        Self::from_parts(MetaStream::parse_in(meta, asset_type)?, bulk)
    }

    /// Combine a parsed `MetaStream.dat` with the `BulkStream.dat` bytes it indexes.
    ///
    /// # Errors
    ///
    /// As [`Self::parse`].
    pub fn from_parts(meta: MetaStream, bulk: Cow<'a, [u8]>) -> Result<Self> {
        let hierarchy = meta.hierarchy()?;
        let frames = frame_records(&meta, &bulk)?;
        Ok(Self {
            meta,
            hierarchy,
            bulk,
            frames,
        })
    }

    /// Write a segment from its records.
    ///
    /// Records must be in strictly ascending id order. The object lists of `types` are
    /// replaced by the ids of the records of each type; the root list holds the records with a
    /// root name; the primary and secondary indexes follow from the layout.
    ///
    /// # Errors
    ///
    /// [`F3dError::Invalid`] when the type table names an unlisted parent or has a parent
    /// loop, there are no records or the first is not object 0 with a root name, ids are not
    /// ascending, a type index is out of range, `next_object_id` is not above every id, or a
    /// record's base section disagrees with the module rule ([`base_section_type`]) or does not
    /// repeat the record's root name. A segment built without error satisfies [`Self::check`].
    pub fn build(
        header: MetaHeader,
        types: Vec<TypeEntry>,
        records: &[RecordData<'_>],
        next_object_id: u64,
    ) -> Result<Design<'static>> {
        Self::build_over(header, types, records, next_object_id, &[])
    }

    /// Write a segment from its records over the stream it was loaded from, as Fusion re-saves
    /// a loaded segment: the new stream is written into a buffer as long as `loaded`, so when
    /// the records are shorter the stream keeps that length, and the bytes past the records are
    /// those of `loaded` at the same offsets. Building over an empty stream is [`Self::build`].
    ///
    /// # Errors
    ///
    /// As [`Self::build`].
    pub fn build_over(
        header: MetaHeader,
        mut types: Vec<TypeEntry>,
        records: &[RecordData<'_>],
        next_object_id: u64,
        loaded: &[u8],
    ) -> Result<Design<'static>> {
        let invalid = |detail: String| F3dError::invalid(BULK, None, detail);
        let hierarchy = TypeHierarchy::new(&types)?;
        if let Some(&i) = hierarchy.dangling().first() {
            return Err(invalid(format!(
                "type {} names unlisted parent {}",
                types[i].id, types[i].parent
            )));
        }
        if let Some(&i) = hierarchy.cyclic().first() {
            return Err(invalid(format!(
                "the parent chain of type {} loops",
                types[i].id
            )));
        }
        match records.first() {
            Some(first) if first.id == 0 && !first.root_name.is_empty() => {}
            _ => {
                return Err(invalid(
                    "the first record must be object 0, a root".to_owned(),
                ));
            }
        }
        for t in &mut types {
            t.objects.clear();
        }
        let size: usize = records.iter().map(RecordData::encoded_len).sum();
        let mut bulk = Vec::with_capacity(size);
        let mut roots = Vec::new();
        let mut primary = Vec::with_capacity(records.len());
        let mut secondary = Vec::new();
        let mut previous: Option<u64> = None;
        for r in records {
            let bad = |detail: String| Err(F3dError::invalid(BULK, None, detail));
            if previous.is_some_and(|p| p >= r.id) {
                return bad(format!("record {} is not in ascending id order", r.id));
            }
            previous = Some(r.id);
            let ty = r.type_index as usize;
            if ty >= types.len() {
                return bad(format!("record {}: type index {ty} out of range", r.id));
            }
            let expected = base_section_type(&types, &hierarchy, ty);
            let actual = r.section.as_ref().map(|s| s.type_index as usize);
            if expected != actual {
                return bad(format!(
                    "record {}: base section of type {actual:?}, the module rule gives {expected:?}",
                    r.id
                ));
            }
            if r.section
                .as_ref()
                .is_some_and(|s| s.root_name != r.root_name)
            {
                return bad(format!(
                    "record {}: the base section does not repeat the root name",
                    r.id
                ));
            }
            types[ty].objects.push(r.id);
            if !r.root_name.is_empty() {
                roots.push(r.id);
            }
            primary.push(IndexEntry {
                id: r.id,
                offset: bulk.len() as u64,
            });
            write_header(&mut bulk, r.type_index, r.id, &r.root_name)?;
            bulk.extend_from_slice(&r.body);
            if let Some(s) = &r.section {
                secondary.push(IndexEntry {
                    id: r.id,
                    offset: bulk.len() as u64,
                });
                write_header(&mut bulk, s.type_index, r.id, &s.root_name)?;
                bulk.extend_from_slice(&s.data);
            }
        }
        if let Some(rest) = loaded.get(bulk.len()..) {
            bulk.extend_from_slice(rest);
        }
        if previous.is_some_and(|max| next_object_id <= max) {
            return Err(F3dError::invalid(
                BULK,
                None,
                format!("next object id {next_object_id} is not above every id"),
            ));
        }
        let meta = MetaStream {
            header,
            types,
            roots,
            primary,
            secondary,
            next_object_id,
            // Cross references and migrators are set via [`Design::meta_mut`] for a revision
            // that stores them.
            cross_references: Vec::new(),
            migrators: Vec::new(),
        };
        Design::from_parts(meta, Cow::Owned(bulk))
    }

    /// The parsed `MetaStream.dat`.
    #[must_use]
    pub const fn meta(&self) -> &MetaStream {
        &self.meta
    }

    /// The parsed `MetaStream.dat`, mutably. Changes to the type table are not reflected in
    /// [`Self::hierarchy`] until the design is rebuilt.
    #[must_use]
    pub const fn meta_mut(&mut self) -> &mut MetaStream {
        &mut self.meta
    }

    /// The `BulkStream.dat` bytes.
    #[must_use]
    pub fn bulk(&self) -> &[u8] {
        &self.bulk
    }

    /// The type table.
    #[must_use]
    pub fn types(&self) -> &[TypeEntry] {
        &self.meta.types
    }

    /// Parent links of the type table.
    #[must_use]
    pub const fn hierarchy(&self) -> &TypeHierarchy {
        &self.hierarchy
    }

    /// Number of records.
    #[must_use]
    pub fn len(&self) -> usize {
        self.frames.len()
    }

    /// True when the segment has no records.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.frames.is_empty()
    }

    /// The next object id to allocate (the trailer).
    #[must_use]
    pub const fn next_object_id(&self) -> u64 {
        self.meta.next_object_id
    }

    /// Allocate a new object id, continuing from the trailer.
    ///
    /// # Errors
    ///
    /// [`F3dError::Invalid`], leaving the trailer unchanged, when the trailer is not above
    /// every object id (allocating it could reuse an id) or the id space is exhausted.
    pub fn allocate_object_id(&mut self) -> Result<u64> {
        let id = self.meta.next_object_id;
        if let Some(max) = self.meta.primary.last().map(|e| e.id)
            && id <= max
        {
            return Err(F3dError::invalid(
                "MetaStream.dat",
                None,
                format!("next object id {id} is not above object {max}"),
            ));
        }
        self.meta.next_object_id = id
            .checked_add(1)
            .ok_or_else(|| F3dError::invalid("MetaStream.dat", None, "object ids are exhausted"))?;
        Ok(id)
    }

    /// Record number `index` (in id order).
    ///
    /// # Panics
    ///
    /// When `index` is out of range.
    #[must_use]
    pub fn record(&self, index: usize) -> Record<'_> {
        let f = self.frames[index];
        let data: &[u8] = &self.bulk;
        // Headers were decoded when the segment was parsed.
        let header = RecordHeader::parse(data, f.start).expect("framed record header");
        let body_end = f.section.map_or(f.end, |(at, _)| at);
        let section = f.section.map(|(at, len)| BaseSection {
            offset: at as u64,
            header: RecordHeader::parse(data, at).expect("framed section header"),
            data: &data[at + len..f.end],
        });
        Record {
            offset: f.start as u64,
            bytes: &data[f.start..f.end],
            header,
            body: &data[f.start + f.header_len..body_end],
            section,
        }
    }

    /// Every record, in id order.
    pub fn records(&self) -> impl ExactSizeIterator<Item = Record<'_>> + '_ {
        (0..self.frames.len()).map(|i| self.record(i))
    }

    /// The record of object `id`.
    #[must_use]
    pub fn record_by_id(&self, id: u64) -> Option<Record<'_>> {
        self.meta.primary_position(id).map(|i| self.record(i))
    }

    /// The record that contains byte `offset` of `BulkStream.dat`.
    #[must_use]
    pub fn record_at_offset(&self, offset: usize) -> Option<Record<'_>> {
        let i = self.frames.partition_point(|f| f.start <= offset);
        let f = self.frames.get(i.checked_sub(1)?)?;
        (offset < f.end).then(|| self.record(i - 1))
    }

    /// The type entry of object `id`, as its record's tag names it.
    #[must_use]
    pub fn type_of(&self, id: u64) -> Option<&TypeEntry> {
        let ty = self.record_by_id(id)?.type_index()?;
        self.meta.types.get(ty as usize)
    }

    /// The root objects, by name, in id order.
    pub fn roots(&self) -> impl Iterator<Item = Record<'_>> + '_ {
        self.meta
            .roots
            .iter()
            .filter_map(|&id| self.record_by_id(id))
    }

    /// The root object called `name`.
    #[must_use]
    pub fn root(&self, name: &str) -> Option<Record<'_>> {
        self.roots().find(|r| r.root_name() == name.as_bytes())
    }

    /// The records of objects of type number `type_index`, as the type table lists them.
    pub fn objects_of_type(&self, type_index: usize) -> impl Iterator<Item = Record<'_>> + '_ {
        self.meta
            .types
            .get(type_index)
            .map(|t| t.objects.as_slice())
            .unwrap_or_default()
            .iter()
            .filter_map(|&id| self.record_by_id(id))
    }

    /// Every blob part name stored in a record body, with the record holding it.
    #[must_use]
    pub fn blob_references(&self) -> Vec<BlobReference> {
        scan_blob_references(&self.bulk)
            .into_iter()
            .map(|(offset, name)| BlobReference {
                record_id: self.record_at_offset(offset).map(|r| r.id()),
                offset: offset as u64,
                name,
            })
            .collect()
    }

    /// The records as writable data, borrowing the bytes; [`Self::build`] turns them back into
    /// the same streams when the segment satisfies [`Self::check`].
    ///
    /// # Errors
    ///
    /// [`F3dError::Invalid`] when a tag is below [`TAG_BASE`].
    pub fn to_records(&self) -> Result<Vec<RecordData<'_>>> {
        self.records().map(|r| r.to_data()).collect()
    }

    /// The encoded `MetaStream.dat`.
    ///
    /// # Errors
    ///
    /// [`F3dError::Invalid`] when a count does not fit in 32 bits.
    pub fn meta_bytes(&self) -> Result<Vec<u8>> {
        self.meta.to_vec()
    }

    /// A copy that owns its bytes.
    #[must_use]
    pub fn into_owned(self) -> Design<'static> {
        Design {
            meta: self.meta,
            hierarchy: self.hierarchy,
            bulk: Cow::Owned(self.bulk.into_owned()),
            frames: self.frames,
        }
    }

    /// Check every consistency rule ([`Rule`]); an empty list means the segment is well
    /// formed. At most one issue per rule is reported.
    #[must_use]
    pub fn check(&self) -> Vec<Issue> {
        let mut issues = Vec::new();
        let mut seen = HashSet::new();
        let mut report = |rule: Rule, detail: String| {
            if seen.insert(rule) {
                issues.push(Issue { rule, detail });
            }
        };
        let meta = &self.meta;
        let types = &meta.types;
        if let Some(&i) = self.hierarchy.dangling().first() {
            report(
                Rule::ParentsListed,
                format!(
                    "type {} names unlisted parent {}",
                    types[i].id, types[i].parent
                ),
            );
        }
        if let Some(&i) = self.hierarchy.cyclic().first() {
            report(
                Rule::HierarchyAcyclic,
                format!("the parent chain of type {} loops", types[i].id),
            );
        }
        match meta.primary.first() {
            None => report(Rule::FirstObject, "the segment has no records".into()),
            Some(e) if e.id != 0 || meta.roots.first() != Some(&0) => report(
                Rule::FirstObject,
                format!(
                    "first object {}, first root {:?}; both must be object 0",
                    e.id,
                    meta.roots.first()
                ),
            ),
            Some(_) => {}
        }
        for t in types {
            if t.objects.windows(2).any(|w| w[0] >= w[1]) {
                report(
                    Rule::ObjectsAscending,
                    format!("objects of type {} are not strictly ascending", t.id),
                );
            }
        }
        match meta.object_types() {
            Err(e) => report(Rule::ObjectsMatchIndex, e.to_string()),
            Ok(map) => {
                if map.len() != meta.primary.len() {
                    report(
                        Rule::ObjectsMatchIndex,
                        format!(
                            "{} objects in the type table, {} in the primary index",
                            map.len(),
                            meta.primary.len()
                        ),
                    );
                }
                for (i, r) in self.records().enumerate() {
                    let entry = meta.primary[i];
                    if r.id() != entry.id {
                        report(
                            Rule::RecordIds,
                            format!(
                                "record at {} has id {}, index says {}",
                                r.offset,
                                r.id(),
                                entry.id
                            ),
                        );
                    }
                    let Some(&ty) = map.get(&entry.id) else {
                        report(
                            Rule::ObjectsMatchIndex,
                            format!("object {} has no type in the type table", entry.id),
                        );
                        continue;
                    };
                    if !tag_names_type(r.header.tag, ty) || !r.header.tag_is_canonical() {
                        report(
                            Rule::Tags,
                            format!(
                                "object {}: tag {:?}, type index {ty}",
                                entry.id,
                                String::from_utf8_lossy(r.header.tag_text)
                            ),
                        );
                    }
                    let is_root = meta.roots.binary_search(&entry.id).is_ok();
                    if is_root == r.root_name().is_empty() {
                        report(
                            Rule::RootNames,
                            format!(
                                "object {} (root: {is_root}) has root name {:?}",
                                entry.id,
                                String::from_utf8_lossy(r.root_name())
                            ),
                        );
                    }
                    self.check_section(&r, ty, &mut report);
                }
            }
        }
        if meta.roots.windows(2).any(|w| w[0] >= w[1]) {
            report(Rule::RootsIndexed, "root ids are not ascending".into());
        }
        if let Some(id) = meta
            .roots
            .iter()
            .find(|&&id| meta.primary_position(id).is_none())
        {
            report(Rule::RootsIndexed, format!("root {id} has no record"));
        }
        if let Some(max) = meta.primary.last().map(|e| e.id)
            && meta.next_object_id <= max
        {
            report(
                Rule::NextIdAbove,
                format!("next id {} is not above {max}", meta.next_object_id),
            );
        }
        issues
    }

    fn check_section(&self, r: &Record<'_>, ty: usize, report: &mut impl FnMut(Rule, String)) {
        let expected = base_section_type(&self.meta.types, &self.hierarchy, ty);
        match (expected, &r.section) {
            (None, None) => {}
            (Some(want), None) => report(
                Rule::SecondaryIndex,
                format!("object {} lacks a section of type index {want}", r.id()),
            ),
            (None, Some(_)) => report(
                Rule::SecondaryIndex,
                format!(
                    "object {} has a section the module rule does not give",
                    r.id()
                ),
            ),
            (Some(want), Some(s)) => {
                if !tag_names_type(s.header.tag, want)
                    || !s.header.tag_is_canonical()
                    || s.header.id != r.id()
                    || s.header.root_name != r.root_name()
                {
                    report(
                        Rule::SecondaryIndex,
                        format!(
                            "object {}: section tag {}, id {}, root {:?}; expected type index {}",
                            r.id(),
                            s.header.tag,
                            s.header.id,
                            String::from_utf8_lossy(s.header.root_name),
                            want
                        ),
                    );
                }
            }
        }
    }
}

/// Resolve record and section boundaries from the indexes.
fn frame_records(meta: &MetaStream, bulk: &[u8]) -> Result<Vec<Frame>> {
    let bad = |offset: Option<usize>, detail: String| Err(F3dError::invalid(BULK, offset, detail));
    let mut frames = Vec::with_capacity(meta.primary.len());
    for (i, e) in meta.primary.iter().enumerate() {
        let start = usize::try_from(e.offset).unwrap_or(usize::MAX);
        let end = match meta.primary.get(i + 1) {
            Some(next) => {
                if next.id <= e.id {
                    return bad(
                        None,
                        format!("primary index not sorted at object {}", next.id),
                    );
                }
                usize::try_from(next.offset).unwrap_or(usize::MAX)
            }
            None => bulk.len(),
        };
        if i == 0 && start != 0 {
            return bad(
                Some(start),
                "first record does not start at offset 0".into(),
            );
        }
        if start >= end || end > bulk.len() {
            return bad(
                Some(start),
                format!("record of object {} has no room (ends at {end})", e.id),
            );
        }
        let header = RecordHeader::parse(&bulk[..end], start)?;
        frames.push(Frame {
            start,
            end,
            header_len: header.len,
            section: None,
        });
    }
    if meta.primary.is_empty() && !bulk.is_empty() {
        return bad(Some(0), "records without index entries".into());
    }
    let mut previous: Option<u64> = None;
    for e in &meta.secondary {
        if previous.is_some_and(|p| p >= e.id) {
            return bad(
                None,
                format!("secondary index not sorted at object {}", e.id),
            );
        }
        previous = Some(e.id);
        let Some(i) = meta.primary_position(e.id) else {
            return bad(
                None,
                format!("secondary entry for object {} without a record", e.id),
            );
        };
        let f = &mut frames[i];
        let at = usize::try_from(e.offset).unwrap_or(usize::MAX);
        if at < f.start + f.header_len || at >= f.end {
            return bad(
                Some(at),
                format!(
                    "secondary offset of object {} is outside its record body",
                    e.id
                ),
            );
        }
        let header = RecordHeader::parse(&bulk[..f.end], at)?;
        f.section = Some((at, header.len));
    }
    Ok(frames)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// An empty tag reads as 0, naming no type, and is not the writer's spelling; a non-empty
    /// tag that is not decimal is refused.
    #[test]
    fn record_tags() {
        let header = |tag: &[u8]| {
            let mut out = Vec::new();
            out.extend_from_slice(&(tag.len() as u32).to_le_bytes());
            out.extend_from_slice(tag);
            out.extend_from_slice(&7u64.to_le_bytes());
            out.extend_from_slice(&0u32.to_le_bytes());
            out
        };
        let empty = header(b"");
        let h = RecordHeader::parse(&empty, 0).unwrap();
        assert_eq!((h.tag, h.id, h.type_index()), (0, 7, None));
        assert!(!h.tag_is_canonical());
        let ok = header(b"385");
        let h = RecordHeader::parse(&ok, 0).unwrap();
        assert_eq!((h.tag, h.type_index()), (385, Some(129)));
        assert!(h.tag_is_canonical());
        assert!(RecordHeader::parse(&header(b"38x"), 0).is_err());
        assert!(RecordHeader::parse(&header(b"99999999999"), 0).is_err());
    }

    fn types() -> Vec<TypeEntry> {
        let t = |id: &str, parent: &str, module: &str| TypeEntry {
            id: id.into(),
            parent: parent.into(),
            module: module.into(),
            version: 1,
            objects: Vec::new(),
        };
        vec![
            t("root", "", ""),
            t("common", "root", "CommonData"),
            t("app", "common", "Fusion"),
        ]
    }

    fn records() -> Vec<RecordData<'static>> {
        vec![
            RecordData {
                type_index: 1,
                id: 0,
                root_name: Cow::Borrowed(b"ComponentsRoot"),
                body: Cow::Borrowed(&[0, 1, 2]),
                section: None,
            },
            RecordData {
                type_index: 2,
                id: 4,
                root_name: Cow::Borrowed(b""),
                body: Cow::Borrowed(&[1]),
                section: Some(SectionData {
                    type_index: 1,
                    root_name: Cow::Borrowed(b""),
                    data: Cow::Borrowed(&[9, 9]),
                }),
            },
        ]
    }

    #[test]
    fn build_then_parse_round_trips() {
        let d = Design::build(MetaHeader::design(1), types(), &records(), 7).unwrap();
        assert!(d.check().is_empty(), "{:?}", d.check());
        assert_eq!(d.meta().roots, [0]);
        assert_eq!(d.meta().types[2].objects, [4]);
        assert_eq!(d.meta().secondary.len(), 1);
        assert_eq!(&d.bulk()[..7], b"\x03\0\0\x00257");
        let meta = d.meta_bytes().unwrap();
        let again = Design::parse(&meta, Cow::Borrowed(d.bulk())).unwrap();
        assert_eq!(again.to_records().unwrap(), records());
        let r = again.record_by_id(4).unwrap();
        assert_eq!(r.body, [1]);
        assert_eq!(r.section.unwrap().data, [9, 9]);
        assert_eq!(again.root("ComponentsRoot").unwrap().id(), 0);
        assert_eq!(again.type_of(4).unwrap().id, "app");
        assert_eq!(
            again.record_at_offset(r.offset as usize + 3).unwrap().id(),
            4
        );
    }

    #[test]
    fn building_over_a_longer_stream_keeps_its_length_and_tail() {
        let plain = Design::build(MetaHeader::design(1), types(), &records(), 7).unwrap();
        let n = plain.bulk().len();
        // A stream longer than the records: the rebuilt one keeps its length, and the bytes
        // past the records are the loaded stream's at the same offsets.
        let mut loaded = vec![0xEE; n];
        loaded.extend_from_slice(b"tail");
        let over =
            Design::build_over(MetaHeader::design(1), types(), &records(), 7, &loaded).unwrap();
        assert_eq!(&over.bulk()[..n], plain.bulk());
        assert_eq!(&over.bulk()[n..], b"tail");
        // The last record runs to the end of the stream, as the reader frames it.
        let last = over.records().last().unwrap();
        assert!(last.bytes.ends_with(b"tail"));
        // A shorter loaded stream changes nothing.
        let short = Design::build_over(MetaHeader::design(1), types(), &records(), 7, &loaded[..3])
            .unwrap();
        assert_eq!(short.bulk(), plain.bulk());
    }

    #[test]
    fn build_enforces_the_writer_rules() {
        let mut recs = records();
        recs.swap(0, 1);
        assert!(Design::build(MetaHeader::design(1), types(), &recs, 7).is_err());
        assert!(Design::build(MetaHeader::design(1), types(), &records(), 4).is_err());
        let mut recs = records();
        recs[1].section = None;
        assert!(Design::build(MetaHeader::design(1), types(), &recs, 7).is_err());
        // The section must repeat the record's root name.
        let mut recs = records();
        recs[1].section.as_mut().unwrap().root_name = Cow::Borrowed(b"X");
        assert!(Design::build(MetaHeader::design(1), types(), &recs, 7).is_err());
        // Object 0 must come first and be a root.
        assert!(Design::build(MetaHeader::design(1), types(), &[], 7).is_err());
        assert!(Design::build(MetaHeader::design(1), types(), &records()[1..], 7).is_err());
        let mut recs = records();
        recs[0].root_name = Cow::Borrowed(b"");
        assert!(Design::build(MetaHeader::design(1), types(), &recs, 7).is_err());
        // The type table must be closed under parents and free of loops.
        let mut t = types();
        t[0].parent = "missing".into();
        assert!(Design::build(MetaHeader::design(1), t, &records(), 7).is_err());
        let mut t = types();
        t[0].parent = "app".into();
        assert!(Design::build(MetaHeader::design(1), t, &records(), 7).is_err());
        // A type index whose tag would not fit in 32 bits is an error, not a panic.
        let mut recs = records();
        recs[1].type_index = u32::MAX;
        assert!(recs[1].encoded_len() > 0);
        assert!(Design::build(MetaHeader::design(1), types(), &recs, 7).is_err());
    }

    #[test]
    fn allocation_continues_from_the_trailer_and_never_reuses_ids() {
        let mut d = Design::build(MetaHeader::design(1), types(), &records(), 7).unwrap();
        assert_eq!(d.allocate_object_id().unwrap(), 7);
        assert_eq!(d.next_object_id(), 8);
        let mut meta = d.meta().clone();
        meta.next_object_id = 4;
        let mut stale = Design::from_parts(meta, Cow::Borrowed(d.bulk())).unwrap();
        assert!(stale.allocate_object_id().is_err());
        assert_eq!(stale.next_object_id(), 4);
        let mut meta = d.meta().clone();
        meta.next_object_id = u64::MAX;
        let mut full = Design::from_parts(meta, Cow::Borrowed(d.bulk())).unwrap();
        assert!(full.allocate_object_id().is_err());
        assert_eq!(full.next_object_id(), u64::MAX);
    }

    #[test]
    fn check_reports_loops_and_a_wrong_first_object() {
        let d = Design::build(MetaHeader::design(1), types(), &records(), 7).unwrap();
        let mut meta = d.meta().clone();
        meta.types[0].parent = "app".into();
        meta.roots = vec![4];
        let broken = Design::from_parts(meta, Cow::Borrowed(d.bulk())).unwrap();
        let rules: Vec<Rule> = broken.check().iter().map(|i| i.rule).collect();
        assert!(rules.contains(&Rule::HierarchyAcyclic), "{rules:?}");
        assert!(rules.contains(&Rule::FirstObject), "{rules:?}");
    }

    #[test]
    fn check_reports_broken_rules() {
        let d = Design::build(MetaHeader::design(1), types(), &records(), 7).unwrap();
        let mut meta = d.meta().clone();
        meta.roots.clear();
        meta.next_object_id = 2;
        meta.types[0].parent = "missing".into();
        let broken = Design::from_parts(meta, Cow::Borrowed(d.bulk())).unwrap();
        let rules: Vec<Rule> = broken.check().iter().map(|i| i.rule).collect();
        assert!(rules.contains(&Rule::RootNames));
        assert!(rules.contains(&Rule::NextIdAbove));
        assert!(rules.contains(&Rule::ParentsListed));
    }

    #[test]
    fn framing_rejects_bad_offsets() {
        let d = Design::build(MetaHeader::design(1), types(), &records(), 7).unwrap();
        let mut meta = d.meta().clone();
        meta.secondary[0].offset = 0;
        assert!(Design::from_parts(meta, Cow::Borrowed(d.bulk())).is_err());
        let mut meta = d.meta().clone();
        meta.primary[1].offset = 10_000;
        assert!(Design::from_parts(meta, Cow::Borrowed(d.bulk())).is_err());
    }
}
