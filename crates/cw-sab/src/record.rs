//! The entity-level view: records, section markers and the end marker.
//!
//! After the header, a stream is a sequence of items:
//!
//! * a **record**: a type name (zero or more sub-identifier tokens then one identifier token,
//!   for example `ATTRIB_CUSTOM` + `attrib`), its field tokens, and an end-of-record token;
//! * a **marker** opening or closing the modelling-history section
//!   (`Begin-of-ASM-History-Data`, `End-of-ASM-History-Section`), which is a type name alone,
//!   with no fields and no end-of-record token;
//! * the **end marker** `End-of-ASM-data`, also a bare name, which must be the last thing in
//!   the stream.
//!
//! Records outside the history section form one index space (counting from 0 at the first
//! record, `asmheader`); pointer tokens in them are indexes into it. Records inside the history
//! section are numbered in a space of their own — the crate's interpretation of the recovered
//! corpus (see [`HISTORY_HAS_OWN_INDEX_SPACE`]).

use std::fmt;

use crate::error::{ErrorKind, Result, SabError};
use crate::format::{Format, Magic};
use crate::header::Header;
use crate::read::{Tokenizer, int_value};
use crate::token::{Token, tag};
use crate::write::Writer;

/// The parts of the marker that ends every stream (`End-of-ASM-data`).
pub const END_MARKER: [&[u8]; 4] = [b"End", b"of", b"ASM", b"data"];

/// The parts of the marker that opens the history section (`Begin-of-ASM-History-Data`).
pub const BEGIN_HISTORY_MARKER: [&[u8]; 5] = [b"Begin", b"of", b"ASM", b"History", b"Data"];

/// The parts of the marker that closes the history section (`End-of-ASM-History-Section`).
pub const END_HISTORY_MARKER: [&[u8]; 5] = [b"End", b"of", b"ASM", b"History", b"Section"];

/// Whether records inside the history section are numbered from 0 in an index space of their
/// own, with the records after the section continuing the numbering of those before it — the
/// crate's interpretation of the recovered samples (UNCERTAIN item 5).
///
/// In the recovered samples, pointers in records outside the section stay below the number of
/// records outside it, and the largest pointer value in each member with history — wherever
/// it occurs — is exactly that number minus one.
pub const HISTORY_HAS_OWN_INDEX_SPACE: bool = true;

/// The word that names the product in the markers of a stream with `magic`: `ASM` for the
/// current magics and `ACIS` for the legacy one.
///
/// Only the current magics occur in the recovered corpus. This helper keys the word off the
/// magic; the native kernel's selection input is recorded in the registry (UNCERTAIN item 2).
pub const fn marker_word(magic: Magic) -> &'static [u8] {
    match magic {
        Magic::Asm(_) => b"ASM",
        Magic::Legacy => b"ACIS",
    }
}

/// A section marker.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Marker {
    /// `Begin-of-ASM-History-Data`: the records that follow are history records.
    BeginHistory,
    /// `End-of-ASM-History-Section`: the records that follow are entity records again.
    EndHistory,
}

impl Marker {
    /// The parts of this marker's name in a stream with `magic`.
    pub const fn parts(self, magic: Magic) -> [&'static [u8]; 5] {
        let word = marker_word(magic);
        match self {
            Self::BeginHistory => [b"Begin", b"of", word, b"History", b"Data"],
            Self::EndHistory => [b"End", b"of", word, b"History", b"Section"],
        }
    }
}

/// The parts of the end marker's name in a stream with `magic`.
pub const fn end_marker_parts(magic: Magic) -> [&'static [u8]; 4] {
    [b"End", b"of", marker_word(magic), b"data"]
}

/// Which index space a record belongs to.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Section {
    /// Model entities (everything outside the history section).
    Entities,
    /// Modelling-history records (between the history markers).
    History,
}

/// The type name of a record: the bytes of its sub-identifier and identifier tokens.
#[derive(Clone, Copy, PartialEq, Eq, Hash)]
pub struct TypeName<'a> {
    bytes: &'a [u8],
}

impl<'a> TypeName<'a> {
    /// The encoded name tokens.
    pub const fn bytes(&self) -> &'a [u8] {
        self.bytes
    }

    /// The parts, first to last (`ATTRIB_CUSTOM`, `attrib`).
    pub fn parts(&self) -> NameParts<'a> {
        NameParts { rest: self.bytes }
    }

    /// The last part (the identifier token), which names the base type (`attrib`).
    pub fn base(&self) -> &'a [u8] {
        self.parts().last().unwrap_or_default()
    }

    /// Whether the name, with its parts joined by `-`, equals `name`
    /// (`"ATTRIB_CUSTOM-attrib"`). Does not allocate.
    pub fn is(&self, name: &str) -> bool {
        let mut rest = name.as_bytes();
        let mut parts = self.parts().peekable();
        while let Some(part) = parts.next() {
            let Some(tail) = rest.strip_prefix(part) else {
                return false;
            };
            rest = tail;
            if parts.peek().is_some() {
                let Some(tail) = rest.strip_prefix(b"-") else {
                    return false;
                };
                rest = tail;
            }
        }
        rest.is_empty()
    }
}

impl fmt::Display for TypeName<'_> {
    /// The parts joined by `-`, non-ASCII bytes escaped.
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        for (i, part) in self.parts().enumerate() {
            if i > 0 {
                f.write_str("-")?;
            }
            write!(f, "{}", part.escape_ascii())?;
        }
        Ok(())
    }
}

impl fmt::Debug for TypeName<'_> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "TypeName({self})")
    }
}

/// Iterator over the parts of a [`TypeName`].
#[derive(Debug, Clone)]
pub struct NameParts<'a> {
    rest: &'a [u8],
}

impl<'a> Iterator for NameParts<'a> {
    type Item = &'a [u8];

    fn next(&mut self) -> Option<&'a [u8]> {
        // A `TypeName` only holds whole name tokens: tag, 1-byte length, bytes.
        let (&len, rest) = self.rest.get(1..)?.split_first()?;
        let (part, rest) = rest.split_at_checked(usize::from(len))?;
        self.rest = rest;
        Some(part)
    }
}

/// One record: its position, type name and field tokens, all borrowed from the stream.
#[derive(Debug, Clone, Copy)]
pub struct Record<'a> {
    /// Which index space the record is numbered in.
    pub section: Section,
    /// The record's index in its space: the value a pointer token uses to refer to it.
    pub index: usize,
    /// Byte offset of the record's first byte in the stream.
    pub offset: usize,
    bytes: &'a [u8],
    name_len: usize,
    format: Format,
}

impl<'a> Record<'a> {
    /// The type name.
    pub fn type_name(&self) -> TypeName<'a> {
        TypeName {
            bytes: &self.bytes[..self.name_len],
        }
    }

    /// The field tokens, without the name and the end-of-record token.
    pub fn fields(&self) -> Tokenizer<'a> {
        Tokenizer::new(self.field_bytes(), self.format)
    }

    /// The encoded field tokens.
    pub fn field_bytes(&self) -> &'a [u8] {
        &self.bytes[self.name_len..self.bytes.len() - 1]
    }

    /// The whole encoded record: name, fields and end-of-record token.
    pub const fn bytes(&self) -> &'a [u8] {
        self.bytes
    }

    /// The integer width and byte order of the field tokens.
    pub const fn format(&self) -> Format {
        self.format
    }
}

/// One item of the stream after the header.
#[derive(Debug, Clone, Copy)]
pub enum Item<'a> {
    /// A record.
    Record(Record<'a>),
    /// A history section marker, with its byte offset.
    Marker(Marker, usize),
    /// The end marker, with its byte offset. It is always the last item.
    End(usize),
}

/// The encoded form of a bare name (sub-identifiers then an identifier).
fn encoded_name<const N: usize>(parts: [&[u8]; N], out: &mut [u8]) -> usize {
    let mut n = 0;
    for (i, part) in parts.iter().enumerate() {
        out[n] = if i + 1 == N {
            tag::IDENT
        } else {
            tag::SUB_IDENT
        };
        out[n + 1] = part.len() as u8;
        out[n + 2..n + 2 + part.len()].copy_from_slice(part);
        n += 2 + part.len();
    }
    n
}

/// The encoded names of the three markers of one magic, for fast comparison.
#[derive(Clone, Copy)]
struct MarkerNames {
    buf: [u8; 96],
    end: (usize, usize),
    begin_history: (usize, usize),
    end_history: (usize, usize),
}

impl MarkerNames {
    fn new(magic: Magic) -> Self {
        let mut buf = [0; 96];
        let a = encoded_name(end_marker_parts(magic), &mut buf);
        let b = a + encoded_name(Marker::BeginHistory.parts(magic), &mut buf[a..]);
        let c = b + encoded_name(Marker::EndHistory.parts(magic), &mut buf[b..]);
        Self {
            buf,
            end: (0, a),
            begin_history: (a, b),
            end_history: (b, c),
        }
    }

    fn get(&self, r: (usize, usize)) -> &[u8] {
        &self.buf[r.0..r.1]
    }
}

impl fmt::Debug for MarkerNames {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str("MarkerNames")
    }
}

/// Iterator over the [`Item`]s of a stream. Yields an error once and then ends.
#[derive(Debug, Clone)]
pub struct Items<'a> {
    t: Tokenizer<'a>,
    markers: MarkerNames,
    section: Section,
    next_entity: usize,
    next_history: usize,
    /// The largest pointer value in an entity record so far, with its offset.
    max_pointer: (i64, usize),
    /// The smallest pointer value in an entity record so far, with its offset.
    min_pointer: (i64, usize),
    done: bool,
}

impl<'a> Items<'a> {
    /// Items of the stream `data` (header included), starting at byte `start` (the end of the
    /// header).
    pub fn new(data: &'a [u8], start: usize, magic: Magic, format: Format) -> Self {
        Self {
            t: Tokenizer::at(data, start, format),
            markers: MarkerNames::new(magic),
            section: Section::Entities,
            next_entity: 0,
            next_history: 0,
            max_pointer: (-1, 0),
            min_pointer: (-1, 0),
            done: false,
        }
    }

    /// Byte offset of the next item.
    pub const fn offset(&self) -> usize {
        self.t.offset()
    }

    fn next_item(&mut self) -> Result<Item<'a>> {
        let data = self.t.data();
        let start = self.t.offset();
        loop {
            match self.t.peek_tag() {
                Some(tag::SUB_IDENT) => {}
                Some(tag::IDENT) => {
                    self.t.skip_token()?;
                    break;
                }
                None => return Err(SabError::new(ErrorKind::UnexpectedEof, start)),
                Some(_) => return Err(SabError::new(ErrorKind::MissingTypeName, start)),
            }
            self.t.skip_token()?;
        }
        let name = &data[start..self.t.offset()];
        if name.first() == Some(&tag::SUB_IDENT) {
            let in_history = self.section == Section::History;
            let misplaced = |what| Err(SabError::new(ErrorKind::Misplaced(what), start));
            if name == self.markers.get(self.markers.end) {
                self.done = true;
                if in_history {
                    return misplaced("end marker inside the history section");
                }
                if !self.t.is_empty() {
                    return Err(SabError::new(ErrorKind::TrailingData, self.t.offset()));
                }
                return Ok(Item::End(start));
            }
            if name == self.markers.get(self.markers.begin_history) {
                if in_history {
                    return misplaced("history section opened inside the history section");
                }
                self.section = Section::History;
                return Ok(Item::Marker(Marker::BeginHistory, start));
            }
            if name == self.markers.get(self.markers.end_history) {
                if !in_history {
                    return misplaced("history section closed outside the history section");
                }
                self.section = Section::Entities;
                return Ok(Item::Marker(Marker::EndHistory, start));
            }
        }
        let name_len = name.len();
        // Subtype blocks nest inside one record; entity pointers are checked against the
        // final record count once the whole stream has been read.
        let entities = self.section == Section::Entities;
        let mut depth = 0u32;
        loop {
            let at = self.t.offset();
            match self.t.skip_token()? {
                Some(tag::END_RECORD) if depth == 0 => break,
                Some(tag::END_RECORD) => {
                    return Err(SabError::new(
                        ErrorKind::Misplaced("record ends inside a subtype block"),
                        at,
                    ));
                }
                Some(tag::SUBTYPE_OPEN) => depth += 1,
                Some(tag::SUBTYPE_CLOSE) => {
                    depth = depth.checked_sub(1).ok_or(SabError::new(
                        ErrorKind::Misplaced("subtype block closed but not open"),
                        at,
                    ))?;
                }
                Some(tag::POINTER) if entities => {
                    let p = int_value(&data[at + 1..self.t.offset()], self.t.format());
                    if p > self.max_pointer.0 {
                        self.max_pointer = (p, at);
                    }
                    if p < self.min_pointer.0 {
                        self.min_pointer = (p, at);
                    }
                }
                Some(_) => {}
                None => return Err(SabError::new(ErrorKind::UnexpectedEof, self.t.offset())),
            }
        }
        let counter = if self.section == Section::History && HISTORY_HAS_OWN_INDEX_SPACE {
            &mut self.next_history
        } else {
            &mut self.next_entity
        };
        let index = *counter;
        *counter += 1;
        Ok(Item::Record(Record {
            section: self.section,
            index,
            offset: start,
            bytes: &data[start..self.t.offset()],
            name_len,
            format: self.t.format(),
        }))
    }
}

impl<'a> Iterator for Items<'a> {
    type Item = Result<Item<'a>>;

    fn next(&mut self) -> Option<Self::Item> {
        if self.done {
            return None;
        }
        let item = self.next_item();
        if item.is_err() {
            self.done = true;
        }
        Some(item)
    }
}

impl std::iter::FusedIterator for Items<'_> {}

/// A whole stream, checked against the grammar: header, items, end marker, nothing after it.
///
/// Parsing walks every token once (without allocating) and records the counts; the items and
/// tokens can then be iterated again without errors from the stream structure.
#[derive(Debug, Clone, Copy)]
pub struct SabFile<'a> {
    data: &'a [u8],
    header: Header<'a>,
    body_start: usize,
    end_offset: usize,
    entity_records: usize,
    history_records: usize,
    has_history_section: bool,
}

impl<'a> SabFile<'a> {
    /// Parses and checks the stream in `data`: the header, then records, history markers and
    /// the end marker, with nothing after it. Subtype blocks must open and close inside one
    /// record, history markers must alternate (and the end marker must be outside the history
    /// section), and every pointer in an entity record must be -1 or the index of an entity
    /// record.
    pub fn parse(data: &'a [u8]) -> Result<Self> {
        let (header, body_start) = Header::parse(data)?;
        let format = header.format();
        let mut items = Items::new(data, body_start, header.magic, format);
        let mut has_history_section = false;
        let mut end_offset = None;
        for item in &mut items {
            match item? {
                Item::Record(_) => {}
                Item::Marker(Marker::BeginHistory, _) => has_history_section = true,
                Item::Marker(Marker::EndHistory, _) => {}
                Item::End(offset) => end_offset = Some(offset),
            }
        }
        let end_offset = end_offset.ok_or(SabError::new(ErrorKind::UnexpectedEof, data.len()))?;
        // Pointers in entity records are -1 (null) or the index of an entity record.
        let (max, max_at) = items.max_pointer;
        if usize::try_from(max).is_ok_and(|max| max >= items.next_entity) {
            return Err(SabError::new(ErrorKind::PointerOutOfRange(max), max_at));
        }
        let (min, min_at) = items.min_pointer;
        if min < -1 {
            return Err(SabError::new(ErrorKind::PointerOutOfRange(min), min_at));
        }
        Ok(Self {
            data,
            header,
            body_start,
            end_offset,
            entity_records: items.next_entity,
            history_records: items.next_history,
            has_history_section,
        })
    }

    /// The whole stream.
    pub const fn data(&self) -> &'a [u8] {
        self.data
    }

    /// The header.
    pub const fn header(&self) -> &Header<'a> {
        &self.header
    }

    /// Integer width and byte order.
    pub fn format(&self) -> Format {
        self.header.format()
    }

    /// Byte offset of the first item (the end of the header).
    pub const fn body_offset(&self) -> usize {
        self.body_start
    }

    /// Byte offset of the end marker.
    pub const fn end_marker_offset(&self) -> usize {
        self.end_offset
    }

    /// Number of records outside the history section.
    pub const fn entity_record_count(&self) -> usize {
        self.entity_records
    }

    /// Number of records inside the history section.
    pub const fn history_record_count(&self) -> usize {
        self.history_records
    }

    /// Whether the stream has a history section (normally matches
    /// [`Header::has_history`]).
    pub const fn has_history_section(&self) -> bool {
        self.has_history_section
    }

    /// Every token after the header, the end marker's included.
    pub fn tokens(&self) -> Tokenizer<'a> {
        Tokenizer::at(self.data, self.body_start, self.format())
    }

    /// Every item after the header.
    pub fn items(&self) -> Items<'a> {
        Items::new(self.data, self.body_start, self.header.magic, self.format())
    }

    /// Every record, in stream order (markers skipped).
    pub fn records(&self) -> impl Iterator<Item = Record<'a>> + 'a {
        // The stream was checked by `parse`, so no item is an error.
        self.items().filter_map(|item| match item {
            Ok(Item::Record(r)) => Some(r),
            _ => None,
        })
    }

    /// Byte offsets of every record, per index space, for lookup by pointer value.
    pub fn index(&self) -> RecordIndex<'a> {
        let mut entities = Vec::with_capacity(self.entity_records);
        let mut history = Vec::with_capacity(self.history_records);
        for r in self.records() {
            match r.section {
                Section::History if HISTORY_HAS_OWN_INDEX_SPACE => history.push(r),
                _ => entities.push(r),
            }
        }
        RecordIndex { entities, history }
    }

    /// Re-encodes the stream token by token. For a parsed stream the result equals
    /// [`SabFile::data`].
    pub fn to_vec(&self) -> Result<Vec<u8>> {
        let mut w = Writer::with_buffer(Vec::with_capacity(self.data.len()), self.format());
        w.header(&self.header)?;
        for token in self.tokens() {
            w.token(&token?)?;
        }
        Ok(w.into_inner())
    }
}

/// Records grouped by index space, so that pointer values can be resolved.
#[derive(Debug, Clone, Default)]
pub struct RecordIndex<'a> {
    /// Records outside the history section, by index.
    pub entities: Vec<Record<'a>>,
    /// Records inside the history section, by index.
    pub history: Vec<Record<'a>>,
}

impl<'a> RecordIndex<'a> {
    /// The entity record a pointer value refers to; `None` for -1 (null) or out of range.
    pub fn entity(&self, pointer: i64) -> Option<&Record<'a>> {
        self.entities.get(usize::try_from(pointer).ok()?)
    }

    /// The history record a pointer value refers to, looked up in the crate's history index;
    /// `None` for -1 (null) or out of range.
    pub fn history(&self, pointer: i64) -> Option<&Record<'a>> {
        self.history.get(usize::try_from(pointer).ok()?)
    }
}

impl Writer {
    /// Writes a record: its type name, its field tokens and the end-of-record token. The
    /// fields must not contain an end-of-record token. On error nothing is written.
    pub fn record<'n, 't, N, F>(&mut self, type_name: N, fields: F) -> Result<()>
    where
        N: IntoIterator<Item = &'n [u8]>,
        F: IntoIterator<Item = Token<'t>>,
    {
        let start = self.len();
        let result = self.record_inner(type_name, fields);
        if result.is_err() {
            self.truncate(start);
        }
        result
    }

    fn record_inner<'n, 't, N, F>(&mut self, type_name: N, fields: F) -> Result<()>
    where
        N: IntoIterator<Item = &'n [u8]>,
        F: IntoIterator<Item = Token<'t>>,
    {
        self.type_name(type_name)?;
        for field in fields {
            if matches!(field, Token::EndRecord) {
                return Err(SabError::new(
                    ErrorKind::Misplaced("end-of-record token among the fields"),
                    self.len(),
                ));
            }
            self.token(&field)?;
        }
        self.token(&Token::EndRecord)
    }

    /// Writes a history section marker for a stream with `magic`.
    pub fn marker(&mut self, marker: Marker, magic: Magic) -> Result<()> {
        self.type_name(marker.parts(magic))
    }

    /// Writes an item as it was read: a record's bytes are copied unchanged. The record must
    /// come from a stream of this writer's format.
    pub fn item(&mut self, item: &Item<'_>, magic: Magic) -> Result<()> {
        match item {
            Item::Record(r) if r.format() != self.format() => Err(SabError::new(
                ErrorKind::Misplaced("record of another integer width or byte order"),
                self.len(),
            )),
            Item::Record(r) => {
                self.raw(r.bytes());
                Ok(())
            }
            Item::Marker(m, _) => self.marker(*m, magic),
            Item::End(_) => self.end_marker(magic),
        }
    }
}
