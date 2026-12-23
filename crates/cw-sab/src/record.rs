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
use crate::restore::{Problems, Restore, is_root_type};
use crate::token::{Token, tag};
use crate::typed::TypedReader;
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
    /// Records read past from the history section's begin marker on when the stream is read
    /// without history (history and entity records alike); nothing refers to them.
    Unread,
}

/// The type name of a record: the bytes of its sub-identifier and identifier tokens, with any
/// text blocks (holding only whitespace) between them.
///
/// The kernel works with the name as one text: the parts joined by `-`, ending at the first
/// zero byte. It splits that text at each `-` into [`TypeName::segments`]; the last segment
/// names the base type and the ones before it derived types, right to left.
#[derive(Clone, Copy, PartialEq, Eq, Hash)]
pub struct TypeName<'a> {
    bytes: &'a [u8],
    format: Format,
}

impl<'a> TypeName<'a> {
    /// The name whose encoded tokens are `bytes`, in a stream of `format`.
    pub const fn new(bytes: &'a [u8], format: Format) -> Self {
        Self { bytes, format }
    }

    /// The encoded name tokens.
    pub const fn bytes(&self) -> &'a [u8] {
        self.bytes
    }

    /// The parts as stored, first to last (`ATTRIB_CUSTOM`, `attrib`).
    pub fn parts(&self) -> NameParts<'a> {
        NameParts {
            rest: self.bytes,
            format: self.format,
        }
    }

    /// The segments of the kernel's name text: the parts joined by `-` up to the first zero
    /// byte, split at each `-` (`my-face` stored as one part gives `my`, `face`).
    pub fn segments(&self) -> Segments<'a> {
        Segments {
            parts: self.parts(),
            part: None,
            done: false,
        }
    }

    /// The last segment, which names the base type (`attrib`).
    pub fn base(&self) -> &'a [u8] {
        self.segments().last().unwrap_or_default()
    }

    /// Whether the kernel's name text equals `name` (`"ATTRIB_CUSTOM-attrib"`). Does not
    /// allocate.
    pub fn is(&self, name: &str) -> bool {
        self.segments().eq(name.as_bytes().split(|&b| b == b'-'))
    }

    /// Whether the kernel's name text is the parts of `parts` joined by `-`.
    pub fn is_parts(&self, parts: &[&[u8]]) -> bool {
        self.segments()
            .eq(parts.iter().flat_map(|p| p.split(|&b| b == b'-')))
    }
}

/// Iterator over the [`TypeName::segments`] of a name.
#[derive(Debug, Clone)]
pub struct Segments<'a> {
    parts: NameParts<'a>,
    /// What is left of the current part.
    part: Option<&'a [u8]>,
    done: bool,
}

impl<'a> Iterator for Segments<'a> {
    type Item = &'a [u8];

    fn next(&mut self) -> Option<&'a [u8]> {
        if self.done {
            return None;
        }
        let rest = match self.part.take() {
            Some(rest) => rest,
            None => self.parts.next()?,
        };
        let end = rest.iter().position(|&b| b == b'-' || b == 0);
        match end {
            Some(i) if rest[i] == b'-' => {
                self.part = Some(&rest[i + 1..]);
                Some(&rest[..i])
            }
            Some(i) => {
                // A zero byte ends the whole text.
                self.done = true;
                Some(&rest[..i])
            }
            None => Some(rest),
        }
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
    format: Format,
}

impl<'a> Iterator for NameParts<'a> {
    type Item = &'a [u8];

    fn next(&mut self) -> Option<&'a [u8]> {
        loop {
            // A `TypeName` holds whole name tokens (tag, 1-byte length, bytes) and text
            // blocks (tag, stream-width length, bytes), which are skipped.
            let (&t, rest) = self.rest.split_first()?;
            if t == tag::TEXT {
                let mut tk = Tokenizer::new(rest, self.format);
                let len = usize::try_from(tk.raw_int().ok()?).ok()?;
                self.rest = rest.get(tk.offset() + len..)?;
                continue;
            }
            let (&len, rest) = rest.split_first()?;
            let (part, rest) = rest.split_at_checked(usize::from(len))?;
            self.rest = rest;
            return Some(part);
        }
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
    /// Length of the token that ends the record.
    end_len: usize,
    restored: bool,
    format: Format,
    problems: Problems,
}

impl<'a> Record<'a> {
    /// The type name.
    pub fn type_name(&self) -> TypeName<'a> {
        TypeName {
            bytes: &self.bytes[..self.name_len],
            format: self.format,
        }
    }

    /// The field tokens, without the name and the token that ends the record, read with the
    /// problem choice of the restore that read the record.
    pub fn fields(&self) -> Tokenizer<'a> {
        Tokenizer::new(self.field_bytes(), self.format).with_problems(self.problems)
    }

    /// The encoded field tokens.
    pub fn field_bytes(&self) -> &'a [u8] {
        &self.bytes[self.name_len..self.bytes.len() - self.end_len]
    }

    /// The encoded token that ends the record: the end-of-record token or a byte that is no
    /// token tag, or for a history record any one token.
    pub fn end_bytes(&self) -> &'a [u8] {
        &self.bytes[self.bytes.len() - self.end_len..]
    }

    /// The whole encoded record: name, fields and the token that ends it.
    pub const fn bytes(&self) -> &'a [u8] {
        self.bytes
    }

    /// Whether the restore keeps the record: `false` for one it reads past (of an unknown
    /// type, or read without history after the history section begins).
    pub const fn is_restored(&self) -> bool {
        self.restored
    }

    /// The integer width and byte order of the field tokens.
    pub const fn format(&self) -> Format {
        self.format
    }
}

/// One item of the stream after the header.
#[derive(Debug, Clone, Copy)]
pub enum Item<'a> {
    /// A record the restore keeps.
    Record(Record<'a>),
    /// A record the restore reads past: one of a type the kernel does not know, when the
    /// restore carries on past problems (its index refers to nothing), or one read without
    /// history from the history section's begin marker on.
    Discarded(Record<'a>),
    /// A history section marker, with its byte offset.
    Marker(Marker, usize),
    /// A bare name inside the history section that is neither a history record nor the
    /// section's end marker (the end marker's or a begin marker's name, for example), with its
    /// byte offset. The kernel reads it alone; a name must follow it.
    Skipped(TypeName<'a>, usize),
    /// The end marker, with its byte offset. It is the last item; the bytes after it are
    /// never read.
    End(usize),
    /// Reading stops at this byte offset and everything from it on is ignored: the header's
    /// record count has been reached, or a second begin-history marker follows the history
    /// section. It is the last item.
    Stop(usize),
}

/// Where the reader is in the stream.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Phase {
    /// Entity records before the history section.
    Before,
    /// Inside the history section, read with history.
    History,
    /// Entity records after the history section, read with history.
    After,
    /// From the history section's begin marker on, read without history: every record is
    /// read past.
    Unread,
}

/// The pointers of a group of records that are checked against one bound, kept as the
/// values that rise above every earlier one, with their offsets: the first of them at or
/// above the bound is the first pointer in stream order that fails it.
#[derive(Debug, Clone, Default)]
struct Pointers {
    rising: Vec<(i64, usize)>,
}

impl Pointers {
    fn see(&mut self, p: i64, at: usize) {
        if self.rising.last().map_or(p >= 0, |&(max, _)| p > max) {
            self.rising.push((p, at));
        }
    }

    /// Fails at the first pointer that is not below `bound` (negative pointers are null).
    fn check(&self, bound: usize) -> Result<()> {
        match self
            .rising
            .iter()
            .find(|&&(p, _)| usize::try_from(p).is_ok_and(|p| p >= bound))
        {
            Some(&(p, at)) => Err(SabError::new(ErrorKind::PointerOutOfRange(p), at)),
            None => Ok(()),
        }
    }
}

/// A pointer field and its offset.
type Field = (i64, usize);

/// What the checks after reading need of a `delta_state` record.
#[derive(Debug, Clone)]
struct Delta {
    /// The second integer: non-zero for a state that heads a ring of partners.
    ring: bool,
    /// The four `delta_state` pointers, in stream order.
    links: [Field; 4],
    /// The `history_stream` pointer.
    stream: Field,
    boards: Vec<Board>,
}

/// What the checks after reading need of a bulletin board.
#[derive(Debug, Clone)]
struct Board {
    /// The owning `delta_state` pointer.
    owner: Field,
    /// The old and new entity pointers of each bulletin.
    bulletins: Vec<[Field; 2]>,
}

/// Iterator over the [`Item`]s of a stream, read as the kernel's restore reads them with the
/// given [`Restore`] choices. Yields an error once and then ends.
///
/// It applies the kernel's rules while reading: a record whose type the kernel does not know
/// stops the restore or is read past, entity pointers before the history section must stay
/// below the number of records before it (checked at its begin marker, before anything after
/// it is read), history records follow their layouts, and reading stops at the header's
/// record count. The checks that need the whole stream are made by [`SabFile::parse`].
#[derive(Debug, Clone)]
pub struct Items<'a> {
    r: TypedReader<'a>,
    restore: Restore,
    /// The product word of the stream's markers.
    word: &'static [u8],
    full_version: i64,
    /// The header's record count, or 0.
    limit: usize,
    phase: Phase,
    next_entity: usize,
    next_stream: usize,
    next_delta: usize,
    next_unread: usize,
    /// Pointers in the entity records before the history section.
    before: Pointers,
    /// Pointers in the entity records after it.
    after: Pointers,
    /// The entity pointer of every `history_stream` record.
    stream_entities: Vec<Field>,
    deltas: Vec<Delta>,
    has_history_section: bool,
    done: bool,
}

impl<'a> Items<'a> {
    /// Items of the stream `data` with `header`, starting at byte `start` (the end of the
    /// header), read with `restore`.
    pub fn new(data: &'a [u8], start: usize, header: &Header<'_>, restore: Restore) -> Self {
        let t = Tokenizer::at(data, start, header.format()).with_problems(restore.problems);
        Self {
            r: TypedReader::new(t),
            restore,
            word: header.marker_word(),
            full_version: header.full_version(),
            limit: usize::try_from(header.record_count).unwrap_or(0),
            phase: Phase::Before,
            next_entity: 0,
            next_stream: 0,
            next_delta: 0,
            next_unread: 0,
            before: Pointers::default(),
            after: Pointers::default(),
            stream_entities: Vec::new(),
            deltas: Vec::new(),
            has_history_section: false,
            done: false,
        }
    }

    /// Byte offset of the next item.
    pub const fn offset(&self) -> usize {
        self.r.offset()
    }

    /// Whether this stream's history records use the layout from version 7.0 on, and its
    /// records start with an integer after their first pointer.
    const fn modern(&self) -> bool {
        self.full_version > NAMED_BULLETINS_MAX_FULL_VERSION
    }

    /// A problem the restore cannot recover from: an error when problems stop the restore,
    /// recorded when it carries on.
    fn problem(&mut self, what: &'static str, at: usize) -> Result<()> {
        self.r.problem(false, what, at)
    }

    /// A pointer read as a typed field, with its offset.
    fn pointer(&mut self) -> Result<Field> {
        let at = self.r.offset();
        Ok((self.r.pointer()?, at))
    }

    /// A type name that must be exactly `name` (the names of old bulletin boards and
    /// bulletins).
    fn named(&mut self, name: &[u8]) -> Result<()> {
        let at = self.r.offset();
        let read = self.r.type_name()?;
        let read = self.name(read);
        if read.is_parts(&[name]) {
            Ok(())
        } else {
            Err(SabError::new(ErrorKind::BadBulletinName, at))
        }
    }

    /// The end of a history record: one token of any kind, read whole.
    fn one_token(&mut self) -> Result<usize> {
        let t = self.r.tokenizer_mut();
        let at = t.offset();
        match t.skip_token()? {
            Some(_) => Ok(t.offset() - at),
            None => Err(SabError::new(ErrorKind::UnexpectedEof, at)),
        }
    }

    /// The fields of a `history_stream` record: three integers (four from version 7.0 on),
    /// three pointers to `delta_state` records, a pointer to a history attribute, then one
    /// token of any kind. Returns the length of that last token.
    fn history_stream(&mut self) -> Result<usize> {
        for _ in 0..if self.modern() { 4 } else { 3 } {
            self.r.integer()?;
        }
        for _ in 0..3 {
            self.pointer()?;
        }
        let entity = self.pointer()?;
        self.stream_entities.push(entity);
        self.one_token()
    }

    /// The fields of a `delta_state` record: three integers, four pointers to `delta_state`
    /// records and one to a `history_stream` record, a logical (`F`/`T`) with the state's
    /// name after it when true, the bulletin boards, a counted list of pointers to
    /// `delta_state` records, then one token of any kind. Returns the length of that last
    /// token.
    fn delta_state(&mut self) -> Result<usize> {
        self.r.integer()?;
        let ring = self.r.integer()? != 0;
        self.r.integer()?;
        let links = [
            self.pointer()?,
            self.pointer()?,
            self.pointer()?,
            self.pointer()?,
        ];
        let stream = self.pointer()?;
        if self.r.logical_with(b"F", b"T")? {
            self.r.string()?;
        }
        // Bulletin boards: each opened by a non-zero integer, the list closed by 0.
        let mut boards = Vec::new();
        while self.r.integer()? != 0 {
            if !self.modern() {
                self.named(b"bulletin_board")?;
            }
            let owner = self.pointer()?;
            let at = self.r.offset();
            let state = self.r.enumeration()?;
            if !(0..=3).contains(&state) {
                self.problem("undefined bulletin board state", at)?;
            }
            let mut bulletins = Vec::new();
            while self.r.integer()? != 0 {
                if !self.modern() {
                    self.named(b"bulletin")?;
                }
                bulletins.push([self.pointer()?, self.pointer()?]);
            }
            boards.push(Board { owner, bulletins });
        }
        // A count then that many pointers; a negative count reads pointers until a read
        // fails.
        let mut n = self.r.integer()?;
        while n != 0 {
            self.r.pointer()?;
            n = n.wrapping_sub(1);
        }
        self.deltas.push(Delta {
            ring,
            links,
            stream,
            boards,
        });
        self.one_token()
    }

    /// The rest of a record, token by token: up to and including the first end-of-record
    /// token or byte that is no token tag (0x00, 0x18 and above). A subtype opens with its
    /// name; the kernel does not check that subtype tokens balance. With `pointers`, the
    /// pointer tokens are noted for the checks after reading.
    fn rest_of_record(&mut self, mut pointers: Option<&mut Pointers>) -> Result<()> {
        let t = self.r.tokenizer_mut();
        let data = t.data();
        loop {
            let at = t.offset();
            match t.skip_token()? {
                Some(tag) if tag::ends_record(tag) => return Ok(()),
                Some(tag::SUBTYPE_OPEN) => match t.peek_tag() {
                    Some(tag::SUB_IDENT | tag::IDENT) => {}
                    Some(_) => {
                        return Err(SabError::new(ErrorKind::MissingTypeName, t.offset()));
                    }
                    None => return Err(SabError::new(ErrorKind::UnexpectedEof, t.offset())),
                },
                Some(tag::POINTER) => {
                    if let Some(p) = pointers.as_deref_mut() {
                        p.see(int_value(&data[at + 1..t.offset()], t.format()), at);
                    }
                }
                Some(_) => {}
                None => return Err(SabError::new(ErrorKind::UnexpectedEof, t.offset())),
            }
        }
    }

    fn record(
        &mut self,
        section: Section,
        start: usize,
        name_len: usize,
        end_len: usize,
        restored: bool,
    ) -> Record<'a> {
        let counter = match section {
            Section::Entities => &mut self.next_entity,
            Section::HistoryStreams => &mut self.next_stream,
            Section::DeltaStates => &mut self.next_delta,
            Section::Unread => &mut self.next_unread,
        };
        let index = *counter;
        *counter += 1;
        Record {
            section,
            index,
            offset: start,
            bytes: &self.r.tokenizer().data()[start..self.r.offset()],
            name_len,
            end_len,
            restored,
            format: self.r.tokenizer().format(),
            problems: self.restore.problems,
        }
    }

    /// The name whose encoded tokens are `bytes`.
    fn name(&self, bytes: &'a [u8]) -> TypeName<'a> {
        TypeName::new(bytes, self.r.tokenizer().format())
    }

    /// The next item inside the history section.
    fn history_item(&mut self, start: usize, name: &'a [u8]) -> Result<Item<'a>> {
        if self
            .name(name)
            .is_parts(&Marker::EndHistory.parts(self.word))
        {
            self.phase = Phase::After;
            return Ok(Item::Marker(Marker::EndHistory, start));
        }
        let typed = self.name(name);
        let (section, end_len) = if typed.is(HISTORY_STREAM) {
            (Section::HistoryStreams, self.history_stream()?)
        } else if typed.is(DELTA_STATE) {
            (Section::DeltaStates, self.delta_state()?)
        } else {
            // Any other name is read alone; another name must follow it.
            return Ok(Item::Skipped(typed, start));
        };
        Ok(Item::Record(self.record(
            section,
            start,
            name.len(),
            end_len,
            true,
        )))
    }

    /// The next item from the history section's begin marker on, read without history.
    fn unread_item(&mut self, start: usize, name: &'a [u8]) -> Result<Item<'a>> {
        if self.name(name).is_parts(&end_marker_parts(self.word)) {
            self.done = true;
            return Ok(Item::End(start));
        }
        if self
            .name(name)
            .is_parts(&Marker::EndHistory.parts(self.word))
        {
            return Ok(Item::Marker(Marker::EndHistory, start));
        }
        // Any other name, a begin marker too, is read past with the rest of its record.
        self.rest_of_record(None)?;
        let r = self.record(Section::Unread, start, name.len(), 1, false);
        Ok(Item::Discarded(r))
    }

    fn next_item(&mut self) -> Result<Item<'a>> {
        let start = self.r.offset();
        let entities = matches!(self.phase, Phase::Before | Phase::After);
        if entities && self.limit > 0 && self.next_entity == self.limit {
            self.done = true;
            return Ok(Item::Stop(start));
        }
        let name = self.r.type_name()?;
        match self.phase {
            Phase::History => return self.history_item(start, name),
            Phase::Unread => return self.unread_item(start, name),
            Phase::Before | Phase::After => {}
        }
        // With a record count the end marker is not looked for: its name is an unknown type.
        if self.limit == 0 && self.name(name).is_parts(&end_marker_parts(self.word)) {
            // The kernel stops reading here: whatever follows is never read.
            self.done = true;
            return Ok(Item::End(start));
        }
        if self
            .name(name)
            .is_parts(&Marker::BeginHistory.parts(self.word))
        {
            if self.phase == Phase::After {
                // A second section is never read: reading stops at its marker.
                self.done = true;
                return Ok(Item::Stop(start));
            }
            // The records before the section are resolved here.
            self.before.check(self.next_entity)?;
            self.phase = if self.restore.history {
                Phase::History
            } else {
                Phase::Unread
            };
            self.has_history_section = true;
            return Ok(Item::Marker(Marker::BeginHistory, start));
        }
        let base = self.name(name).base();
        if !is_root_type(base) {
            // A record of an unknown type (a history record or a history section's end
            // marker outside the section too).
            if !self.restore.problems.carry_on() {
                return Err(SabError::new(ErrorKind::UnknownEntityType, start));
            }
            // Read past: the fields every entity starts with, then the rest; its index
            // refers to nothing and its pointers are never resolved.
            self.r.pointer()?;
            if self.modern() {
                self.r.integer()?;
            }
            self.rest_of_record(None)?;
            let r = self.record(Section::Entities, start, name.len(), 1, false);
            return Ok(Item::Discarded(r));
        }
        let mut pointers = if self.phase == Phase::Before {
            std::mem::take(&mut self.before)
        } else {
            std::mem::take(&mut self.after)
        };
        let read = self.rest_of_record(Some(&mut pointers));
        if self.phase == Phase::Before {
            self.before = pointers;
        } else {
            self.after = pointers;
        }
        read?;
        Ok(Item::Record(self.record(
            Section::Entities,
            start,
            name.len(),
            1,
            true,
        )))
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

/// A whole stream, checked as the kernel restores it with the given [`Restore`] choices:
/// header, items, and the end marker (or the stop at the header's record count); the bytes
/// after either are kept but not read.
///
/// Parsing walks every token once and records the counts; the items and tokens can then be
/// iterated again without errors from the stream structure.
#[derive(Debug, Clone, Copy)]
pub struct SabFile<'a> {
    data: &'a [u8],
    header: Header<'a>,
    restore: Restore,
    body_start: usize,
    end: StreamEnd,
    body_end: usize,
    entity_records: usize,
    history_streams: usize,
    delta_states: usize,
    has_history_section: bool,
}

/// The entity record slot a pointer value resolves to, if it names a restored record (a
/// negative pointer, or one to a record of an unknown type, resolves to nothing).
fn resolve(records: &[Option<TypeName<'_>>], p: i64) -> Option<usize> {
    let i = usize::try_from(p).ok()?;
    records.get(i)?.map(|_| i)
}

/// The index a pointer into a list of `len` records resolves to; out of range is null.
fn resolve_in(len: usize, p: i64) -> Option<usize> {
    usize::try_from(p).ok().filter(|&i| i < len)
}

impl<'a> SabFile<'a> {
    /// Parses and checks the stream at the start of `data` as the kernel restores it with
    /// `restore`.
    ///
    /// The header must pass the kernel's checks. Records are read in turn: a record of a type
    /// the kernel does not know stops the restore or, carrying on past problems, is read past
    /// and its index refers to nothing. Without history everything from the history section's
    /// begin marker to the end marker is read past; with it the history records are read
    /// field by field. Pointers are then resolved in the kernel's order, failing at the first
    /// that names no record: those of the entity records before the history section (when the
    /// section begins), those of the records after it, then, per `delta_state` record, its
    /// bulletins (whose old and new entities must be of one type, and whose boards must
    /// belong to it), then the rings of partner states, then the history each entity of a
    /// bulletin belongs to (one per entity), and last the entity of each `history_stream`
    /// record, which must be a history attribute or lie past the last record inside the
    /// kernel's entity array (it is then null).
    pub fn parse(data: &'a [u8], restore: Restore) -> Result<Self> {
        let (header, body_start) = Header::parse(data)?;
        let mut items = Items::new(data, body_start, &header, restore);
        let mut end = None;
        let mut body_end = data.len();
        // The type of each entity record by index, or `None` for one of an unknown type.
        let mut types: Vec<Option<TypeName<'a>>> = Vec::new();
        while let Some(item) = items.next() {
            match item? {
                Item::End(offset) => {
                    end = Some(StreamEnd::Marker(offset));
                    body_end = items.offset();
                }
                Item::Stop(offset) => {
                    end = Some(StreamEnd::Stop(offset));
                    body_end = offset;
                }
                Item::Record(r) if r.section == Section::Entities => {
                    types.push(Some(r.type_name()));
                }
                Item::Discarded(r) if r.section == Section::Entities => types.push(None),
                Item::Record(_) | Item::Discarded(_) | Item::Marker(..) | Item::Skipped(..) => {}
            }
        }
        let end = end.ok_or(SabError::new(ErrorKind::UnexpectedEof, data.len()))?;
        let entities = items.next_entity;
        if !items.has_history_section {
            items.before.check(entities)?;
        }
        items.after.check(entities)?;
        check_deltas(&mut items, &types)?;
        let capacity = entity_capacity(items.limit, entities);
        for &(p, at) in &items.stream_entities {
            let Ok(index) = usize::try_from(p) else {
                continue;
            };
            if index >= capacity {
                return Err(SabError::new(ErrorKind::PointerOutOfRange(p), at));
            }
            if types
                .get(index)
                .copied()
                .flatten()
                .is_some_and(|name| !is_history_attrib(name))
            {
                return Err(SabError::new(ErrorKind::WrongEntityType(p), at));
            }
        }
        Ok(Self {
            data,
            header,
            restore,
            body_start,
            end,
            body_end,
            entity_records: entities,
            history_streams: items.next_stream,
            delta_states: items.next_delta,
            has_history_section: items.has_history_section,
        })
    }

    /// Parses the streams of `data` as Fusion restores a file: one restore after another,
    /// each starting where the last one's items ended, until one fails. The first must
    /// succeed; a later one that fails ends the list and is dropped (the bytes from it on are
    /// the last stream's ignored tail). Each stream numbers its records from 0.
    pub fn parse_all(data: &'a [u8], restore: Restore) -> Result<Vec<Self>> {
        let mut files = vec![Self::parse(data, restore)?];
        let mut at = files[0].body_end;
        while let Ok(next) = Self::parse(&data[at..], restore) {
            at += next.body_end;
            files.push(next);
        }
        Ok(files)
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

    /// The choices the stream was restored with.
    pub const fn restore(&self) -> Restore {
        self.restore
    }

    /// Every token after the header up to [`SabFile::body_end`], the end marker's included.
    pub fn tokens(&self) -> Tokenizer<'a> {
        Tokenizer::at(
            &self.data[..self.body_end()],
            self.body_start,
            self.format(),
        )
        .with_problems(self.restore.problems)
    }

    /// Every item after the header.
    pub fn items(&self) -> Items<'a> {
        Items::new(self.data, self.body_start, &self.header, self.restore)
    }

    /// Every record the restore keeps, in stream order.
    pub fn records(&self) -> impl Iterator<Item = Record<'a>> + 'a {
        // The stream was checked by `parse`, so no item is an error.
        self.items().filter_map(|item| match item {
            Ok(Item::Record(r)) => Some(r),
            _ => None,
        })
    }

    /// Every record numbered in an index space (those of unknown types included, which
    /// pointers resolve to nothing), per space, for lookup by pointer value.
    pub fn index(&self) -> RecordIndex<'a> {
        let mut index = RecordIndex {
            entities: Vec::with_capacity(self.entity_records),
            history_streams: Vec::with_capacity(self.history_streams),
            delta_states: Vec::with_capacity(self.delta_states),
        };
        for item in self.items() {
            let (Ok(Item::Record(r)) | Ok(Item::Discarded(r))) = item else {
                continue;
            };
            match r.section {
                Section::Entities => index.entities.push(r),
                Section::HistoryStreams => index.history_streams.push(r),
                Section::DeltaStates => index.delta_states.push(r),
                Section::Unread => {}
            }
        }
        index
    }

    /// Copies the header bytes as read (a header may take values from a text block, which the
    /// writer does not produce), writes each item as it was read with [`Writer::item`], then
    /// appends the ignored tail. Markers are copied as read too: the kernel knows them by
    /// their joined name text, which one name token can also spell. Nothing is re-tokenized,
    /// since the kernel's typed reads accept forms a whole-token read refuses, so the result
    /// equals [`SabFile::data`] for every parsed stream.
    pub fn to_vec(&self) -> Result<Vec<u8>> {
        let mut w = Writer::with_buffer(Vec::with_capacity(self.data.len()), self.format());
        w.raw(&self.data[..self.body_start]);
        let mut items = self.items();
        let mut start = items.offset();
        while let Some(item) = items.next() {
            let item = item?;
            let end = items.offset();
            match item {
                Item::Marker(..) | Item::End(_) => w.raw(&self.data[start..end]),
                Item::Stop(_) => {}
                _ => w.item(&item, self.header.marker_word())?,
            }
            start = end;
        }
        w.raw(self.ignored_tail());
        Ok(w.into_inner())
    }
}

/// Whether a record of type `name` is a history attribute: its name text ends with the
/// segments `history` and `attrib` (any further leading segments name a derived type).
fn is_history_attrib(name: TypeName<'_>) -> bool {
    let (derived, base) = name
        .segments()
        .fold((None, None), |(_, last), part| (last, Some(part)));
    base == Some(b"attrib") && derived == Some(b"history")
}

/// The checks the kernel makes on the `delta_state` records once every record is read, in its
/// three passes over them: their bulletin boards and bulletins, the rings of partner states,
/// then the history each bulletin's entity belongs to.
fn check_deltas(items: &mut Items<'_>, types: &[Option<TypeName<'_>>]) -> Result<()> {
    let deltas = std::mem::take(&mut items.deltas);
    let deltas = &deltas;
    let next_stream = items.next_stream;
    let mut problem = |what, at| items.problem(what, at);
    // Bulletins: each entity must name a record; old and new entities of one type; each
    // board owned by its state.
    for (d, delta) in deltas.iter().enumerate() {
        for board in &delta.boards {
            for &[(old, old_at), (new, new_at)] in &board.bulletins {
                for (p, at) in [(old, old_at), (new, new_at)] {
                    if usize::try_from(p).is_ok_and(|p| p >= types.len()) {
                        return Err(SabError::new(ErrorKind::PointerOutOfRange(p), at));
                    }
                }
                if let (Some(o), Some(n)) = (resolve(types, old), resolve(types, new))
                    && types[o] != types[n]
                {
                    problem("bulletin links entities of different types", old_at)?;
                }
            }
            if resolve_in(deltas.len(), board.owner.0) != Some(d) {
                problem("bulletin board owned by another delta state", board.owner.1)?;
            }
        }
    }
    // Rings: from a state that heads one, following the third link must come back to it
    // through states not met before that share its first link.
    let link = |d: usize, k: usize| resolve_in(deltas.len(), deltas[d].links[k].0);
    for (start, delta) in deltas.iter().enumerate() {
        if !delta.ring {
            continue;
        }
        let broken = SabError::new(ErrorKind::BrokenHistory, delta.links[2].1);
        let mut met = Vec::new();
        let mut at = link(start, 2);
        loop {
            match at {
                Some(d) if d == start => break,
                Some(d) if !met.contains(&d) && link(d, 0) == link(start, 0) => {
                    met.push(d);
                    at = link(d, 2);
                }
                _ => return Err(broken),
            }
        }
    }
    // History links: each entity of a bulletin belongs to its state's history stream. An
    // entity starts with none; a bulletin with both entities makes the old one share the new
    // one's link from then on. Boards are visited last first.
    let mut block: Vec<usize> = (0..types.len()).collect();
    let mut owner: Vec<Option<usize>> = vec![None; types.len()];
    for delta in deltas {
        let stream = resolve_in(next_stream, delta.stream.0);
        for board in delta.boards.iter().rev() {
            for &[(old, old_at), (new, new_at)] in &board.bulletins {
                let (o, n) = (resolve(types, old), resolve(types, new));
                let (first, at) = match (o, n) {
                    (Some(o), _) => (o, old_at),
                    (None, Some(n)) => (n, new_at),
                    (None, None) => continue,
                };
                if owner[block[first]].is_some_and(|s| Some(s) != stream) {
                    problem("entity in the bulletins of two histories", at)?;
                }
                match (o, n) {
                    (Some(o), Some(n)) => {
                        owner[block[n]] = stream;
                        block[o] = block[n];
                    }
                    (Some(e), None) | (None, Some(e)) => owner[block[e]] = stream,
                    (None, None) => {}
                }
            }
        }
    }
    Ok(())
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
    /// range value, or one that names a record of an unknown type (the kernel's slot for it is
    /// null).
    pub fn entity(&self, pointer: i64) -> Option<&Record<'a>> {
        self.entities
            .get(usize::try_from(pointer).ok()?)
            .filter(|r| r.is_restored())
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
            Item::Record(r) | Item::Discarded(r) if r.format() != self.format() => {
                Err(SabError::new(
                    ErrorKind::Misplaced("record of another integer width or byte order"),
                    self.len(),
                ))
            }
            Item::Record(r) | Item::Discarded(r) => {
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
