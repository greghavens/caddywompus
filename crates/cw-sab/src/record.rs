//! The entity-level view: records, section markers and the end marker.
//!
//! After the header, a stream is a sequence of items:
//!
//! * a **record**: a type name (zero or more sub-identifier tokens then one identifier token,
//!   for example `ATTRIB_CUSTOM` + `attrib`), its field tokens, and an end-of-record token;
//! * a **marker** opening or closing the modelling-history section
//!   (`Begin-of-ASM-History-Data`, `End-of-ASM-History-Section`), which is a type name alone,
//!   with no fields and no end-of-record token;
//! * the **end marker** `End-of-ASM-data`, also a bare name, which ends the stream. A header
//!   with a record count instead ends the stream once that many entity records are read.
//!
//! Entity records (those outside the history section) form one index space, counting from 0
//! at the first record, `asmheader`; the records after the history section continue the
//! numbering of those before it. The history section holds only `history_stream` and
//! `delta_state` records, each kind numbered from 0 in a space of its own. Pointers in entity
//! records refer to entity records; the fields of the history records point into the space
//! their position names (see [`Section`]).

use std::fmt;

use crate::error::{ErrorKind, Result, SabError};
use crate::format::Format;
use crate::header::{ASM_MARKER_MIN_FULL_VERSION, Header};
use crate::read::{Tokenizer, int_value};
use crate::token::{Token, tag};
use crate::write::Writer;

/// The parts of the marker that ends every stream (`End-of-ASM-data`).
pub const END_MARKER: [&[u8]; 4] = [b"End", b"of", b"ASM", b"data"];

/// The parts of the marker that opens the history section (`Begin-of-ASM-History-Data`).
pub const BEGIN_HISTORY_MARKER: [&[u8]; 5] = [b"Begin", b"of", b"ASM", b"History", b"Data"];

/// The parts of the marker that closes the history section (`End-of-ASM-History-Section`).
pub const END_HISTORY_MARKER: [&[u8]; 5] = [b"End", b"of", b"ASM", b"History", b"Section"];

/// The type name of the history records that own a history.
pub const HISTORY_STREAM: &str = "history_stream";

/// The type name of the history records that hold one modelling step.
pub const DELTA_STATE: &str = "delta_state";

/// The type name of the entity record a `history_stream` record points to.
pub const HISTORY_ATTRIB: &str = "history-attrib";

/// From this full version on, `history_stream` records carry a fourth integer, and
/// `delta_state` records no longer name their bulletin boards and bulletins.
pub const NAMED_BULLETINS_MAX_FULL_VERSION: i64 = 69_999;

/// The entity array the kernel starts with when the header has no record count; it doubles
/// whenever it fills.
pub const INITIAL_ENTITY_CAPACITY: usize = 128;

/// The word that names the product in the markers of a stream with full version
/// `full_version`: `ASM` from [`ASM_MARKER_MIN_FULL_VERSION`] on, `ACIS` before. The reader
/// recognises only that word; the other one reads as an ordinary type name.
pub const fn marker_word(full_version: i64) -> &'static [u8] {
    if full_version >= ASM_MARKER_MIN_FULL_VERSION {
        b"ASM"
    } else {
        b"ACIS"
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
    /// The parts of this marker's name with the product `word` ([`marker_word`]).
    pub const fn parts(self, word: &[u8]) -> [&[u8]; 5] {
        match self {
            Self::BeginHistory => [b"Begin", b"of", word, b"History", b"Data"],
            Self::EndHistory => [b"End", b"of", word, b"History", b"Section"],
        }
    }
}

/// The parts of the end marker's name with the product `word` ([`marker_word`]).
pub const fn end_marker_parts(word: &[u8]) -> [&[u8]; 4] {
    [b"End", b"of", word, b"data"]
}

/// Which index space a record belongs to.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Section {
    /// Model entities (every record outside the history section).
    Entities,
    /// `history_stream` records in the history section.
    HistoryStreams,
    /// `delta_state` records in the history section.
    DeltaStates,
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

    /// The field tokens, without the name and the byte that ends the record.
    pub fn fields(&self) -> Tokenizer<'a> {
        Tokenizer::new(self.field_bytes(), self.format)
    }

    /// The encoded field tokens.
    pub fn field_bytes(&self) -> &'a [u8] {
        &self.bytes[self.name_len..self.bytes.len() - 1]
    }

    /// The whole encoded record: name, fields and the byte that ends it (the end-of-record
    /// token, or a byte that is no token tag).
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
    /// A bare name inside the history section that is neither a history record nor the
    /// section's end marker (the end marker's or a begin marker's name, for example), with its
    /// byte offset. The kernel reads and skips it; a name must follow it.
    Skipped(TypeName<'a>, usize),
    /// The end marker, with its byte offset. It is the last item; the bytes after it are
    /// never read.
    End(usize),
    /// Reading stops at this byte offset and everything from it on is ignored: the header's
    /// record count has been reached, or a second begin-history marker follows the history
    /// section. It is the last item.
    Stop(usize),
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

/// The encoded names of the three markers of one product word, for fast comparison.
#[derive(Clone, Copy)]
struct MarkerNames {
    buf: [u8; 96],
    end: (usize, usize),
    begin_history: (usize, usize),
    end_history: (usize, usize),
}

impl MarkerNames {
    fn new(word: &[u8]) -> Self {
        let mut buf = [0; 96];
        let a = encoded_name(end_marker_parts(word), &mut buf);
        let b = a + encoded_name(Marker::BeginHistory.parts(word), &mut buf[a..]);
        let c = b + encoded_name(Marker::EndHistory.parts(word), &mut buf[b..]);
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

/// The encoded name of a single-part type name.
fn single_name(name: &[u8]) -> Option<&[u8]> {
    match name {
        [tag::IDENT, len, rest @ ..] if usize::from(*len) == rest.len() => Some(rest),
        _ => None,
    }
}

/// Where the reader is in the stream.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Phase {
    /// Entity records before the history section.
    Before,
    /// Inside the history section.
    History,
    /// Entity records after the history section.
    After,
}

/// The largest value seen among some pointers, with its offset.
#[derive(Debug, Clone, Copy)]
struct MaxPointer(i64, usize);

impl MaxPointer {
    const NONE: Self = Self(-1, 0);

    fn see(&mut self, p: i64, at: usize) {
        if p > self.0 {
            *self = Self(p, at);
        }
    }

    /// Fails when the largest pointer is not below `bound`.
    fn check(self, bound: usize) -> Result<()> {
        if usize::try_from(self.0).is_ok_and(|p| p >= bound) {
            return Err(SabError::new(ErrorKind::PointerOutOfRange(self.0), self.1));
        }
        Ok(())
    }
}

/// Iterator over the [`Item`]s of a stream. Yields an error once and then ends.
///
/// It applies the kernel's rules while reading: entity pointers before the history section
/// must stay below the number of records before it (checked at the begin marker), history
/// records must follow their layouts, and reading stops at the header's record count. The
/// checks that need the whole stream are made by [`SabFile::parse`].
#[derive(Debug, Clone)]
pub struct Items<'a> {
    t: Tokenizer<'a>,
    markers: MarkerNames,
    full_version: i64,
    /// The header's record count, or 0.
    limit: usize,
    phase: Phase,
    next_entity: usize,
    next_stream: usize,
    next_delta: usize,
    /// Largest pointer in the entity records before the history section.
    before_max: MaxPointer,
    /// Largest pointer in the entity records after it, and in bulletins.
    after_max: MaxPointer,
    /// The entity pointer of every `history_stream` record, with its offset.
    stream_entities: Vec<(i64, usize)>,
    has_history_section: bool,
    done: bool,
}

impl<'a> Items<'a> {
    /// Items of the stream `data` with `header`, starting at byte `start` (the end of the
    /// header).
    pub fn new(data: &'a [u8], start: usize, header: &Header<'_>) -> Self {
        Self {
            t: Tokenizer::at(data, start, header.format()),
            markers: MarkerNames::new(header.marker_word()),
            full_version: header.full_version(),
            limit: usize::try_from(header.record_count).unwrap_or(0),
            phase: Phase::Before,
            next_entity: 0,
            next_stream: 0,
            next_delta: 0,
            before_max: MaxPointer::NONE,
            after_max: MaxPointer::NONE,
            stream_entities: Vec::new(),
            has_history_section: false,
            done: false,
        }
    }

    /// Byte offset of the next item.
    pub const fn offset(&self) -> usize {
        self.t.offset()
    }

    fn misplaced(what: &'static str, at: usize) -> SabError {
        SabError::new(ErrorKind::Misplaced(what), at)
    }

    /// Reads a type name; returns its bytes.
    fn name(&mut self) -> Result<&'a [u8]> {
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
        Ok(&data[start..self.t.offset()])
    }

    /// The next field token of a history record, with its offset.
    fn field(&mut self) -> Result<(Token<'a>, usize)> {
        let at = self.t.offset();
        match self.t.next_token()? {
            Some(token) => Ok((token, at)),
            None => Err(SabError::new(ErrorKind::UnexpectedEof, at)),
        }
    }

    fn int(&mut self) -> Result<i64> {
        match self.field()? {
            (Token::Int(v), _) => Ok(v),
            (_, at) => Err(Self::misplaced(
                "history record field is not an integer",
                at,
            )),
        }
    }

    fn pointer(&mut self) -> Result<(i64, usize)> {
        match self.field()? {
            (Token::Pointer(p), at) => Ok((p, at)),
            (_, at) => Err(Self::misplaced("history record field is not a pointer", at)),
        }
    }

    fn ident(&mut self, name: &[u8]) -> Result<()> {
        match self.field()? {
            (Token::Ident(n), _) if n == name => Ok(()),
            (_, at) => Err(Self::misplaced("history record lacks a bulletin name", at)),
        }
    }

    /// Whether this stream's history records use the layout from version 7.0 on.
    const fn modern(&self) -> bool {
        self.full_version > NAMED_BULLETINS_MAX_FULL_VERSION
    }

    /// The fields of a `history_stream` record: three integers (four from version 7.0 on),
    /// three pointers to `delta_state` records, a pointer to a history attribute, the end.
    fn history_stream(&mut self) -> Result<()> {
        for _ in 0..if self.modern() { 4 } else { 3 } {
            self.int()?;
        }
        for _ in 0..3 {
            self.pointer()?;
        }
        let entity = self.pointer()?;
        self.stream_entities.push(entity);
        self.end_of_record()
    }

    /// The fields of `delta_state` record `index`: three integers, four pointers to
    /// `delta_state` records, a pointer to a `history_stream` record, a logical with the
    /// state's name after it when true, the bulletin boards, a counted list of pointers to
    /// `delta_state` records, the end.
    fn delta_state(&mut self, index: usize) -> Result<()> {
        for _ in 0..3 {
            self.int()?;
        }
        for _ in 0..5 {
            self.pointer()?;
        }
        let named = match self.field()? {
            (Token::Bool(b), _) => b,
            (Token::Int(v), _) => v != 0,
            (_, at) => return Err(Self::misplaced("history record field is not a logical", at)),
        };
        if named && !matches!(self.field()?, (Token::Str(_), _)) {
            let at = self.t.offset();
            return Err(Self::misplaced("delta state name is not a string", at));
        }
        // Bulletin boards: each opened by a non-zero integer, the list closed by 0.
        while self.int()? != 0 {
            if !self.modern() {
                self.ident(b"bulletin_board")?;
            }
            let (owner, at) = self.pointer()?;
            if usize::try_from(owner) != Ok(index) {
                return Err(Self::misplaced(
                    "bulletin board belongs to another delta state",
                    at,
                ));
            }
            match self.field()? {
                (Token::Int(_) | Token::Enum(_), _) => {}
                (_, at) => {
                    return Err(Self::misplaced("bulletin board type is not an integer", at));
                }
            }
            while self.int()? != 0 {
                if !self.modern() {
                    self.ident(b"bulletin")?;
                }
                for _ in 0..2 {
                    let (p, at) = self.pointer()?;
                    self.after_max.see(p, at);
                }
            }
        }
        // A count then that many pointers; a negative count reads pointers until a token
        // that is not one.
        let mut n = self.int()?;
        while n != 0 {
            self.pointer()?;
            n -= 1;
        }
        self.end_of_record()
    }

    fn end_of_record(&mut self) -> Result<()> {
        match self.field()? {
            (Token::EndRecord, _) => Ok(()),
            (_, at) => Err(Self::misplaced("history record has extra fields", at)),
        }
    }

    fn record(&mut self, section: Section, start: usize, name_len: usize) -> Item<'a> {
        let counter = match section {
            Section::Entities => &mut self.next_entity,
            Section::HistoryStreams => &mut self.next_stream,
            Section::DeltaStates => &mut self.next_delta,
        };
        let index = *counter;
        *counter += 1;
        Item::Record(Record {
            section,
            index,
            offset: start,
            bytes: &self.t.data()[start..self.t.offset()],
            name_len,
            format: self.t.format(),
        })
    }

    fn next_item(&mut self) -> Result<Item<'a>> {
        let start = self.t.offset();
        if self.phase != Phase::History && self.limit > 0 && self.next_entity == self.limit {
            self.done = true;
            return Ok(Item::Stop(start));
        }
        let name = self.name()?;
        let name_len = name.len();
        if self.phase == Phase::History {
            if name == self.markers.get(self.markers.end_history) {
                self.phase = Phase::After;
                return Ok(Item::Marker(Marker::EndHistory, start));
            }
            let section = match single_name(name) {
                Some(n) if n == HISTORY_STREAM.as_bytes() => Section::HistoryStreams,
                Some(n) if n == DELTA_STATE.as_bytes() => Section::DeltaStates,
                _ => {
                    // Any other name is skipped, and a name must follow it.
                    return match self.t.peek_tag() {
                        Some(tag::SUB_IDENT | tag::IDENT) => {
                            Ok(Item::Skipped(TypeName { bytes: name }, start))
                        }
                        None => Err(SabError::new(ErrorKind::UnexpectedEof, self.t.offset())),
                        Some(_) => Err(Self::misplaced(
                            "unknown record in the history section",
                            self.t.offset(),
                        )),
                    };
                }
            };
            match section {
                Section::HistoryStreams => self.history_stream()?,
                _ => self.delta_state(self.next_delta)?,
            }
            return Ok(self.record(section, start, name_len));
        }
        if name == self.markers.get(self.markers.end) {
            if self.limit > 0 {
                return Err(Self::misplaced(
                    "end marker in a stream with a record count",
                    start,
                ));
            }
            // The kernel stops reading here: whatever follows is never read.
            self.done = true;
            return Ok(Item::End(start));
        }
        if name == self.markers.get(self.markers.begin_history) {
            if self.phase == Phase::After {
                // A second section is never read: reading stops at its marker.
                self.done = true;
                return Ok(Item::Stop(start));
            }
            // The records before the section are resolved here.
            self.before_max.check(self.next_entity)?;
            self.phase = Phase::History;
            self.has_history_section = true;
            return Ok(Item::Marker(Marker::BeginHistory, start));
        }
        if name == self.markers.get(self.markers.end_history) {
            return Err(Self::misplaced(
                "history section closed outside the history section",
                start,
            ));
        }
        if single_name(name)
            .is_some_and(|n| n == HISTORY_STREAM.as_bytes() || n == DELTA_STATE.as_bytes())
        {
            return Err(Self::misplaced(
                "history record outside the history section",
                start,
            ));
        }
        // The record ends at its first end-of-record token, or at a byte that is no token tag
        // (0x00, or 0x18 and above), which the kernel consumes as the record's end; it does not
        // check that subtype blocks balance. Entity pointers are checked against the record
        // count once the stream has been read.
        let data = self.t.data();
        loop {
            let at = self.t.offset();
            match self.t.skip_token()? {
                Some(t) if tag::ends_record(t) => break,
                // A subtype opens with its name: the kernel's id read takes only name tokens.
                Some(tag::SUBTYPE_OPEN) => match self.t.peek_tag() {
                    Some(tag::SUB_IDENT | tag::IDENT) => {}
                    Some(_) => {
                        return Err(SabError::new(ErrorKind::MissingTypeName, self.t.offset()));
                    }
                    None => return Err(SabError::new(ErrorKind::UnexpectedEof, self.t.offset())),
                },
                Some(tag::POINTER) => {
                    let p = int_value(&data[at + 1..self.t.offset()], self.t.format());
                    if self.phase == Phase::Before {
                        self.before_max.see(p, at);
                    } else {
                        self.after_max.see(p, at);
                    }
                }
                Some(_) => {}
                None => return Err(SabError::new(ErrorKind::UnexpectedEof, self.t.offset())),
            }
        }
        Ok(self.record(Section::Entities, start, name_len))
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

/// The size of the kernel's entity array once `entities` records are read: the header's
/// record count when it has one, otherwise the smallest [`INITIAL_ENTITY_CAPACITY`] × 2^k
/// above `entities`.
fn entity_capacity(record_count: usize, entities: usize) -> usize {
    if record_count > 0 {
        return record_count;
    }
    let mut capacity = INITIAL_ENTITY_CAPACITY;
    while capacity <= entities {
        capacity = capacity.saturating_mul(2);
    }
    capacity
}

/// How the items of a stream end.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum StreamEnd {
    /// The end marker, at this byte offset.
    Marker(usize),
    /// Reading stopped at this byte offset ([`Item::Stop`]); the bytes from it on are ignored.
    Stop(usize),
}

/// A whole stream, checked as the kernel reads it: header, items, and the end marker (or the
/// stop at the header's record count); the bytes after either are kept but never read.
///
/// Parsing walks every token once and records the counts; the items and tokens can then be
/// iterated again without errors from the stream structure.
#[derive(Debug, Clone, Copy)]
pub struct SabFile<'a> {
    data: &'a [u8],
    header: Header<'a>,
    body_start: usize,
    end: StreamEnd,
    body_end: usize,
    entity_records: usize,
    history_streams: usize,
    delta_states: usize,
    has_history_section: bool,
}

impl<'a> SabFile<'a> {
    /// Parses and checks the stream in `data` as the kernel reads it: the header, then
    /// records, history markers and the end marker; the bytes after it are not read. Subtype
    /// block tokens need not balance (the kernel does not check them) and history records must
    /// follow their layouts.
    /// A negative pointer is null. Pointers in entity records before the history section must
    /// be below the number of those records; other entity pointers (in later entity records
    /// and in bulletins) below the number of entity records. A `history_stream` record's
    /// entity pointer must name a history attribute, or lie past the last record but inside
    /// the kernel's entity array (it is then null).
    pub fn parse(data: &'a [u8]) -> Result<Self> {
        let (header, body_start) = Header::parse(data)?;
        let mut items = Items::new(data, body_start, &header);
        let mut end = None;
        let mut body_end = data.len();
        while let Some(item) = items.next() {
            match item? {
                Item::End(offset) => {
                    end = Some(StreamEnd::Marker(offset));
                    body_end = items.t.offset();
                }
                Item::Stop(offset) => {
                    end = Some(StreamEnd::Stop(offset));
                    body_end = offset;
                }
                Item::Record(_) | Item::Marker(..) | Item::Skipped(..) => {}
            }
        }
        let end = end.ok_or(SabError::new(ErrorKind::UnexpectedEof, data.len()))?;
        let entities = items.next_entity;
        items.before_max.check(entities)?;
        items.after_max.check(entities)?;
        let file = Self {
            data,
            header,
            body_start,
            end,
            body_end,
            entity_records: entities,
            history_streams: items.next_stream,
            delta_states: items.next_delta,
            has_history_section: items.has_history_section,
        };
        let capacity = entity_capacity(items.limit, entities);
        let mut targets = Vec::new();
        for &(p, at) in &items.stream_entities {
            let Ok(index) = usize::try_from(p) else {
                continue;
            };
            if index >= capacity {
                return Err(SabError::new(ErrorKind::PointerOutOfRange(p), at));
            }
            if index < entities {
                targets.push((index, at));
            }
        }
        if !targets.is_empty() {
            let index = file.index();
            for (i, at) in targets {
                if !is_history_attrib(index.entities[i].type_name()) {
                    return Err(SabError::new(
                        ErrorKind::Misplaced(
                            "history stream points to a record that is not a history attribute",
                        ),
                        at,
                    ));
                }
            }
        }
        Ok(file)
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
    pub const fn format(&self) -> Format {
        self.header.format()
    }

    /// Byte offset of the first item (the end of the header).
    pub const fn body_offset(&self) -> usize {
        self.body_start
    }

    /// How the items end.
    pub const fn end(&self) -> StreamEnd {
        self.end
    }

    /// Byte offset of the end marker, if the stream ends with one.
    pub const fn end_marker_offset(&self) -> Option<usize> {
        match self.end {
            StreamEnd::Marker(offset) => Some(offset),
            StreamEnd::Stop(_) => None,
        }
    }

    /// Byte offset where the items read end: just after the end marker, or the stop.
    pub const fn body_end(&self) -> usize {
        self.body_end
    }

    /// The bytes the kernel never reads: those after the end marker or from the stop on.
    pub fn ignored_tail(&self) -> &'a [u8] {
        &self.data[self.body_end()..]
    }

    /// Number of entity records (outside the history section).
    pub const fn entity_record_count(&self) -> usize {
        self.entity_records
    }

    /// Number of `history_stream` records.
    pub const fn history_stream_count(&self) -> usize {
        self.history_streams
    }

    /// Number of `delta_state` records.
    pub const fn delta_state_count(&self) -> usize {
        self.delta_states
    }

    /// Number of records inside the history section.
    pub const fn history_record_count(&self) -> usize {
        self.history_streams + self.delta_states
    }

    /// Whether the stream has a history section that was read (normally matches
    /// [`Header::has_history`]).
    pub const fn has_history_section(&self) -> bool {
        self.has_history_section
    }

    /// Every token after the header up to [`SabFile::body_end`], the end marker's included.
    pub fn tokens(&self) -> Tokenizer<'a> {
        Tokenizer::at(
            &self.data[..self.body_end()],
            self.body_start,
            self.format(),
        )
    }

    /// Every item after the header.
    pub fn items(&self) -> Items<'a> {
        Items::new(self.data, self.body_start, &self.header)
    }

    /// Every record, in stream order (markers skipped).
    pub fn records(&self) -> impl Iterator<Item = Record<'a>> + 'a {
        // The stream was checked by `parse`, so no item is an error.
        self.items().filter_map(|item| match item {
            Ok(Item::Record(r)) => Some(r),
            _ => None,
        })
    }

    /// Every record, per index space, for lookup by pointer value.
    pub fn index(&self) -> RecordIndex<'a> {
        let mut index = RecordIndex {
            entities: Vec::with_capacity(self.entity_records),
            history_streams: Vec::with_capacity(self.history_streams),
            delta_states: Vec::with_capacity(self.delta_states),
        };
        for r in self.records() {
            match r.section {
                Section::Entities => index.entities.push(r),
                Section::HistoryStreams => index.history_streams.push(r),
                Section::DeltaStates => index.delta_states.push(r),
            }
        }
        index
    }

    /// Copies the header bytes as read (a header may take values from a text block, which the
    /// writer does not produce), re-encodes the items token by token, then appends the ignored
    /// tail. For a parsed stream the result equals [`SabFile::data`].
    pub fn to_vec(&self) -> Result<Vec<u8>> {
        let mut w = Writer::with_buffer(Vec::with_capacity(self.data.len()), self.format());
        w.raw(&self.data[..self.body_start]);
        for token in self.tokens() {
            w.token(&token?)?;
        }
        w.raw(self.ignored_tail());
        Ok(w.into_inner())
    }
}

/// Whether a record of type `name` is a history attribute: its name ends with the parts
/// `history` and `attrib` (any further leading parts name a derived type).
fn is_history_attrib(name: TypeName<'_>) -> bool {
    let (derived, base) = name
        .parts()
        .fold((None, None), |(_, last), part| (last, Some(part)));
    base == Some(b"attrib") && derived == Some(b"history")
}

/// Records grouped by index space, so that pointer values can be resolved.
#[derive(Debug, Clone, Default)]
pub struct RecordIndex<'a> {
    /// Entity records (outside the history section), by index.
    pub entities: Vec<Record<'a>>,
    /// `history_stream` records, by index.
    pub history_streams: Vec<Record<'a>>,
    /// `delta_state` records, by index.
    pub delta_states: Vec<Record<'a>>,
}

impl<'a> RecordIndex<'a> {
    /// The entity record a pointer value refers to; `None` for a negative (null) or out of
    /// range value.
    pub fn entity(&self, pointer: i64) -> Option<&Record<'a>> {
        self.entities.get(usize::try_from(pointer).ok()?)
    }

    /// The `history_stream` record a pointer value refers to; `None` for a negative (null) or
    /// out of range value (which the kernel also reads as null).
    pub fn history_stream(&self, pointer: i64) -> Option<&Record<'a>> {
        self.history_streams.get(usize::try_from(pointer).ok()?)
    }

    /// The `delta_state` record a pointer value refers to; `None` for a negative (null) or
    /// out of range value (which the kernel also reads as null).
    pub fn delta_state(&self, pointer: i64) -> Option<&Record<'a>> {
        self.delta_states.get(usize::try_from(pointer).ok()?)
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
            if tag::ends_record(field.tag()) {
                return Err(SabError::new(
                    ErrorKind::Misplaced("a token that ends the record among the fields"),
                    self.len(),
                ));
            }
            self.token(&field)?;
        }
        self.token(&Token::EndRecord)
    }

    /// Writes a history section marker with the product `word` ([`Header::marker_word`]).
    pub fn marker(&mut self, marker: Marker, word: &[u8]) -> Result<()> {
        self.type_name(marker.parts(word))
    }

    /// Writes an item as it was read: a record's or skipped name's bytes are copied
    /// unchanged; a stop writes nothing (the ignored tail is the caller's). The record must
    /// come from a stream of this writer's format.
    pub fn item(&mut self, item: &Item<'_>, word: &[u8]) -> Result<()> {
        match item {
            Item::Record(r) if r.format() != self.format() => Err(SabError::new(
                ErrorKind::Misplaced("record of another integer width or byte order"),
                self.len(),
            )),
            Item::Record(r) => {
                self.raw(r.bytes());
                Ok(())
            }
            Item::Skipped(name, _) => {
                self.raw(name.bytes());
                Ok(())
            }
            Item::Marker(m, _) => self.marker(*m, word),
            Item::End(_) => self.end_marker(word),
            Item::Stop(_) => Ok(()),
        }
    }
}
