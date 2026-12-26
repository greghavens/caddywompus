//! The kernel-interface tag values the entity-tracking layer is built on: the split
//! sequence of a sketch curve, the tag id of one sketch curve and the tag data of one
//! profile edge.
//!
//! These values travel in three forms. The record form goes through the body tag codec
//! ([`TagWriter`]/[`TagReader`]). The streamer form goes through a [`SketchTagStreamer`],
//! which the owning record supplies. The text form is one line per sketch tag id, headed
//! by [`SKETCH_TAG_ID_STREAM_HEADER`], with fields separated by single spaces and lines by
//! a line feed; it is read back with the number rules of a C++ input stream
//! ([`TextIn`]).

use std::cmp::Ordering;
use std::collections::BTreeSet;
use std::fmt::Write as _;

use crate::tags::{TagError, TagReader, TagWriter};

/// A text-form position past the end of the text.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct TextRangeError;

impl std::fmt::Display for TextRangeError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str("a text position lies past the end of the text")
    }
}

impl std::error::Error for TextRangeError {}

/// The token that heads the text form of a sketch tag id.
pub const SKETCH_TAG_ID_STREAM_HEADER: &str = "SKETCH_CURVE_TAG";

/// The version a sketch tag id is written with.
pub const SKETCH_TAG_ID_VERSION: i32 = 3;

/// The stream a sketch tag value is saved to and restored from.
///
/// Each read leaves its target unchanged when it fails.
pub trait SketchTagStreamer {
    /// Reads an unsigned 32-bit value.
    fn read_uint(&mut self, value: &mut u32);
    /// Writes an unsigned 32-bit value.
    fn write_uint(&mut self, value: u32);
    /// Reads a signed 32-bit value.
    fn read_int(&mut self, value: &mut i32);
    /// Writes a signed 32-bit value.
    fn write_int(&mut self, value: i32);
    /// Reads an unsigned 64-bit value.
    fn read_u64(&mut self, value: &mut u64);
    /// Writes an unsigned 64-bit value.
    fn write_u64(&mut self, value: u64);
}

// ---------------------------------------------------------------------------
// C++ input-stream number rules
// ---------------------------------------------------------------------------

/// A text reader with the extraction rules of a C++ input stream: leading whitespace is
/// skipped; a number may carry a sign; an unsigned target takes a negative value as its
/// wrapped negation; a value out of range stores the nearest limit and fails the stream;
/// text that is not a number stores 0 and fails the stream; once failed, every later
/// extraction leaves its target unchanged.
#[derive(Clone, Debug)]
pub struct TextIn<'a> {
    text: &'a [u8],
    pos: usize,
    failed: bool,
}

impl<'a> TextIn<'a> {
    /// A reader over a text.
    pub fn new(text: &'a str) -> Self {
        Self {
            text: text.as_bytes(),
            pos: 0,
            failed: false,
        }
    }

    /// A reader over raw bytes.
    pub fn from_bytes(text: &'a [u8]) -> Self {
        Self {
            text,
            pos: 0,
            failed: false,
        }
    }

    /// Extracts one byte after skipping whitespace; nothing left fails the stream and
    /// leaves the target unchanged.
    pub fn read_char(&mut self, target: &mut u8) {
        if self.failed {
            return;
        }
        self.skip_ws();
        match self.text.get(self.pos) {
            Some(&b) => {
                *target = b;
                self.pos += 1;
            }
            None => self.failed = true,
        }
    }

    /// Whether an extraction has failed.
    pub fn failed(&self) -> bool {
        self.failed
    }

    fn skip_ws(&mut self) {
        while self
            .text
            .get(self.pos)
            .is_some_and(|b| matches!(b, b' ' | b'\t' | b'\n' | b'\x0b' | b'\x0c' | b'\r'))
        {
            self.pos += 1;
        }
    }

    /// Reads one whitespace-delimited token; nothing left fails the stream.
    pub fn token(&mut self) -> Option<String> {
        if self.failed {
            return None;
        }
        self.skip_ws();
        let start = self.pos;
        while self
            .text
            .get(self.pos)
            .is_some_and(|b| !matches!(b, b' ' | b'\t' | b'\n' | b'\x0b' | b'\x0c' | b'\r'))
        {
            self.pos += 1;
        }
        if start == self.pos {
            self.failed = true;
            return None;
        }
        Some(String::from_utf8_lossy(&self.text[start..self.pos]).into_owned())
    }

    /// Reads a word into a fixed buffer of `capacity` bytes, as a C++ stream does for a
    /// character array: whitespace is skipped, then at most `capacity - 1` bytes are
    /// taken, stopping before whitespace or a zero byte. The rest of a longer word stays
    /// in the text. Taking nothing fails the stream.
    pub fn token_bounded(&mut self, capacity: usize) -> Option<Vec<u8>> {
        if self.failed {
            return None;
        }
        self.skip_ws();
        let start = self.pos;
        while self.pos - start + 1 < capacity
            && self
                .text
                .get(self.pos)
                .is_some_and(|b| !matches!(b, b' ' | b'\t' | b'\n' | b'\x0b' | b'\x0c' | b'\r' | 0))
        {
            self.pos += 1;
        }
        if start == self.pos {
            self.failed = true;
            return None;
        }
        Some(self.text[start..self.pos].to_vec())
    }

    /// Reads a sign and digits. `None`: no digits (the stream fails, target 0).
    fn number(&mut self) -> Option<(bool, u128)> {
        self.skip_ws();
        let mut negative = false;
        if let Some(&s) = self.text.get(self.pos)
            && (s == b'+' || s == b'-')
        {
            negative = s == b'-';
            self.pos += 1;
        }
        let start = self.pos;
        let mut magnitude: u128 = 0;
        while let Some(&d) = self.text.get(self.pos).filter(|b| b.is_ascii_digit()) {
            magnitude = magnitude
                .saturating_mul(10)
                .saturating_add(u128::from(d - b'0'));
            self.pos += 1;
        }
        if start == self.pos {
            return None;
        }
        Some((negative, magnitude))
    }

    /// Extracts an unsigned value of `bits` bits into `target`.
    fn unsigned(&mut self, bits: u32, target: &mut u64) {
        if self.failed {
            return;
        }
        let max = if bits == 64 {
            u64::MAX
        } else {
            (1u64 << bits) - 1
        };
        match self.number() {
            None => {
                *target = 0;
                self.failed = true;
            }
            Some((_, m)) if m > u128::from(max) => {
                *target = max;
                self.failed = true;
            }
            Some((negative, m)) => {
                let m = m as u64;
                *target = if negative { m.wrapping_neg() & max } else { m };
            }
        }
    }

    /// Extracts an unsigned 64-bit value.
    pub fn read_u64(&mut self, target: &mut u64) {
        self.unsigned(64, target);
    }

    /// Extracts an unsigned 32-bit value.
    pub fn read_u32(&mut self, target: &mut u32) {
        let mut v = u64::from(*target);
        self.unsigned(32, &mut v);
        *target = v as u32;
    }

    /// Extracts a signed 32-bit value.
    pub fn read_i32(&mut self, target: &mut i32) {
        if self.failed {
            return;
        }
        match self.number() {
            None => {
                *target = 0;
                self.failed = true;
            }
            Some((false, m)) if m > i32::MAX as u128 => {
                *target = i32::MAX;
                self.failed = true;
            }
            Some((true, m)) if m > (i32::MAX as u128) + 1 => {
                *target = i32::MIN;
                self.failed = true;
            }
            Some((negative, m)) => {
                let v = m as i64;
                *target = (if negative { -v } else { v }) as i32;
            }
        }
    }
}

// ---------------------------------------------------------------------------
// Split sequence
// ---------------------------------------------------------------------------

/// Where one piece of a split sketch curve sits: its number and the number of pieces.
/// An unsplit curve is 1 of 1.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct SplitSequenceId {
    sequence_id: u32,
    total_number: u32,
}

impl Default for SplitSequenceId {
    fn default() -> Self {
        Self::new(1, 1)
    }
}

impl SplitSequenceId {
    /// A piece number out of a total.
    pub fn new(sequence_id: u32, total_number: u32) -> Self {
        Self {
            sequence_id,
            total_number,
        }
    }

    /// The piece number.
    pub fn get_sequence_id(&self) -> u32 {
        self.sequence_id
    }

    /// Sets the piece number.
    pub fn set_sequence_id(&mut self, id: u32) {
        self.sequence_id = id;
    }

    /// The number of pieces.
    pub fn get_total_number(&self) -> u32 {
        self.total_number
    }

    /// Sets the number of pieces.
    pub fn set_total_number(&mut self, total: u32) {
        self.total_number = total;
    }

    fn is_unsplit(&self) -> bool {
        self.sequence_id == 1 && self.total_number == 1
    }

    /// Whether two pieces may be the same: either is unsplit, each is the last of its own
    /// split, or the piece numbers agree.
    pub fn match_(&self, other: &Self) -> bool {
        self.is_unsplit()
            || other.is_unsplit()
            || (self.sequence_id == self.total_number && other.sequence_id == other.total_number)
            || self.sequence_id == other.sequence_id
    }

    /// Writes both numbers as record integers.
    pub fn save(&self, writer: &mut TagWriter) {
        writer.write_int(self.sequence_id as i32);
        writer.write_int(self.total_number as i32);
    }

    /// Reads both numbers as record integers.
    pub fn restore(&mut self, reader: &mut TagReader<'_>) -> Result<(), TagError> {
        self.sequence_id = reader.read_int()? as u32;
        self.total_number = reader.read_int()? as u32;
        Ok(())
    }

    /// Writes both numbers to a streamer.
    pub fn save_stream(&self, streamer: &mut dyn SketchTagStreamer) {
        streamer.write_uint(self.sequence_id);
        streamer.write_uint(self.total_number);
    }

    /// Reads both numbers from a streamer.
    pub fn restore_stream(&mut self, streamer: &mut dyn SketchTagStreamer) {
        streamer.read_uint(&mut self.sequence_id);
        streamer.read_uint(&mut self.total_number);
    }

    /// A diagnostic description.
    pub fn debug(&self) -> String {
        format!(
            "  piece: {}\n  pieces in all: {}\n",
            self.sequence_id, self.total_number
        )
    }
}

// ---------------------------------------------------------------------------
// Sketch tag id
// ---------------------------------------------------------------------------

/// The flag bit every sheet-metal flag carries.
pub const SMF_APP: u64 = 0x400_0000;

/// The tag id of one sketch curve as a kernel operation sees it: the curve's id, a
/// secondary id, the direction it is used in, flags (the sheet-metal role bits among
/// them) and its split piece.
///
/// The direction is held as an unsigned value: 0 or 1, or `u32::MAX` for a direction
/// that may be either ("volatile").
#[derive(Clone, Copy, Debug)]
pub struct SketchTagId {
    version: i32,
    id: u64,
    secondary_id: u64,
    direction: u32,
    flags: u64,
    sequence: SplitSequenceId,
}

impl Default for SketchTagId {
    /// Id 0, forward direction.
    fn default() -> Self {
        Self::new(0, true)
    }
}

impl PartialEq for SketchTagId {
    /// Every field but the version.
    fn eq(&self, other: &Self) -> bool {
        self.id == other.id
            && self.secondary_id == other.secondary_id
            && self.sequence == other.sequence
            && self.direction == other.direction
            && self.flags == other.flags
    }
}

impl Eq for SketchTagId {}

impl SketchTagId {
    /// A tag id for a curve id and direction, unsplit, no secondary id or flags.
    pub fn new(id: u64, direction: bool) -> Self {
        Self {
            version: SKETCH_TAG_ID_VERSION,
            id,
            secondary_id: 0,
            direction: u32::from(direction),
            flags: 0,
            sequence: SplitSequenceId::default(),
        }
    }

    /// The curve id.
    pub fn id(&self) -> u64 {
        self.id
    }

    /// Sets the curve id.
    pub fn set_id(&mut self, id: u64) {
        self.id = id;
    }

    /// The secondary id.
    pub fn get_secondary_id(&self) -> u64 {
        self.secondary_id
    }

    /// Sets the secondary id.
    pub fn set_secondary_id(&mut self, id: u64) {
        self.secondary_id = id;
    }

    /// Whether the direction is not 0 (a volatile direction counts as set).
    pub fn get_direction(&self) -> bool {
        self.direction != 0
    }

    /// The raw direction value.
    pub fn direction_value(&self) -> u32 {
        self.direction
    }

    /// Sets the direction.
    pub fn set_direction(&mut self, direction: bool) {
        self.direction = u32::from(direction);
    }

    /// Whether the direction may be either.
    pub fn is_volatile_direction(&self) -> bool {
        self.direction == u32::MAX
    }

    /// Marks the direction as one that may be either.
    pub fn set_volatile_direction(&mut self) {
        self.direction = u32::MAX;
    }

    /// The flags.
    pub fn flags(&self) -> u64 {
        self.flags
    }

    /// The split piece.
    pub fn get_sequence_id(&self) -> SplitSequenceId {
        self.sequence
    }

    /// Sets the split piece.
    pub fn set_sequence_id(&mut self, sequence: SplitSequenceId) {
        self.sequence = sequence;
    }

    /// Whether the directions agree or either is volatile.
    pub fn compare_direction(&self, other: &Self) -> bool {
        self.direction == other.direction
            || self.direction == u32::MAX
            || other.direction == u32::MAX
    }

    /// Whether two tag ids name the same curve piece: ids and secondary ids equal, split
    /// pieces that may be the same, directions that agree, flags equal.
    pub fn exact_match(&self, other: &Self) -> bool {
        self.id == other.id
            && self.secondary_id == other.secondary_id
            && self.sequence.match_(&other.sequence)
            && self.compare_direction(other)
            && self.flags == other.flags
    }

    /// Whether `other` matches this tag id under relaxed rules: ids and flags must be
    /// equal; the secondary id unless `ignore_secondary`; the direction unless
    /// `ignore_direction`. With `ignore_sequence` the split piece is not compared; with
    /// `loose_sequence` the pieces need only be ones that may be the same; otherwise
    /// both piece numbers must be equal.
    pub fn match_(
        &self,
        other: &Self,
        ignore_direction: bool,
        ignore_secondary: bool,
        ignore_sequence: bool,
        loose_sequence: bool,
    ) -> bool {
        if other.id != self.id
            || other.flags != self.flags
            || (!ignore_secondary && other.secondary_id != self.secondary_id)
        {
            return false;
        }
        if !ignore_direction && !self.compare_direction(other) {
            return false;
        }
        if ignore_sequence {
            return true;
        }
        if loose_sequence {
            return self.sequence.match_(&other.sequence);
        }
        self.sequence == other.sequence
    }

    /// Whether any tag id of a list matches this one under the relaxed rules of
    /// [`SketchTagId::match_`], weighing split pieces across the whole list.
    ///
    /// With none of the relaxations an entry must be an [`exact_match`]. Otherwise the
    /// entries with the same id and flags that pass the secondary-id, direction and
    /// sequence rules are collected; with `loose_sequence` an entry whose pieces are equal
    /// to this one's matches at once. One collected entry matches unless it is unsplit
    /// (that one is weighed with the rest). Several, or one unsplit: when the same-id
    /// entries include a split one and a collected one is unsplit, or this tag id is
    /// itself unsplit, a collected entry with equal pieces is required; otherwise any
    /// collection matches.
    ///
    /// [`exact_match`]: SketchTagId::exact_match
    pub fn match_list(
        &self,
        list: &[SketchTagId],
        ignore_direction: bool,
        ignore_secondary: bool,
        ignore_sequence: bool,
        loose_sequence: bool,
    ) -> bool {
        if !ignore_secondary && !ignore_direction && !ignore_sequence {
            return list.iter().any(|e| e.exact_match(self));
        }
        let mut any_unsplit_collected = false;
        let mut any_split_same_id = false;
        let mut collected: Vec<&SketchTagId> = Vec::new();
        for e in list {
            if e.id != self.id || e.flags != self.flags {
                continue;
            }
            if any_split_same_id || !e.sequence.is_unsplit() {
                any_split_same_id = true;
            }
            if !ignore_secondary && e.secondary_id != self.secondary_id {
                continue;
            }
            if !ignore_direction && !self.compare_direction(e) {
                continue;
            }
            if !ignore_sequence {
                let ok = if loose_sequence {
                    e.sequence.match_(&self.sequence)
                } else {
                    self.sequence == e.sequence
                };
                if !ok {
                    continue;
                }
            }
            if !loose_sequence || self.sequence == e.sequence {
                return true;
            }
            collected.push(e);
            any_unsplit_collected = any_unsplit_collected || e.sequence.is_unsplit();
        }
        if collected.is_empty() {
            return false;
        }
        if collected.len() == 1 && !collected[0].sequence.is_unsplit() {
            return true;
        }
        let need_equal_pieces =
            (any_unsplit_collected && any_split_same_id) || self.sequence.is_unsplit();
        if !need_equal_pieces {
            return true;
        }
        collected.iter().any(|e| e.sequence == self.sequence)
    }

    /// Whether a flags value carries the sheet-metal bit.
    pub fn is_flag_sm_app(flags: u64) -> bool {
        flags & SMF_APP != 0
    }

    /// Whether a flags value marks a near side.
    pub fn is_flag_sm_near(flags: u64) -> bool {
        (flags as u32) & 0x400_0080 == 0x400_0080
    }

    fn has(&self, bits: u32) -> bool {
        (self.flags as u32) & bits == bits
    }

    /// Whether the sheet-metal bit is set.
    pub fn is_smf_app(&self) -> bool {
        (self.flags as u32 >> 26) & 1 != 0
    }

    /// Front side.
    pub fn is_smf_front(&self) -> bool {
        self.has(0x400_0008)
    }

    /// Back side.
    pub fn is_smf_back(&self) -> bool {
        self.has(0x400_0010)
    }

    /// Start.
    pub fn is_smf_start(&self) -> bool {
        self.has(0x400_0020)
    }

    /// End.
    pub fn is_smf_end(&self) -> bool {
        self.has(0x400_0040)
    }

    /// Near side.
    pub fn is_smf_near(&self) -> bool {
        self.has(0x400_0080)
    }

    /// Far side.
    pub fn is_smf_far(&self) -> bool {
        self.has(0x400_0100)
    }

    /// Bend.
    pub fn is_smf_bend(&self) -> bool {
        self.has(0x400_0200)
    }

    /// Corner.
    pub fn is_smf_corner(&self) -> bool {
        self.has(0x400_0400)
    }

    /// Corner relief.
    pub fn is_smf_corner_relief(&self) -> bool {
        self.has(0x400_0800)
    }

    /// Trim.
    pub fn is_smf_trim(&self) -> bool {
        self.has(0x400_1000)
    }

    fn set_with_id(&mut self, id: u64, flags: u64) {
        self.id = id;
        self.flags = flags;
    }

    fn add(&mut self, bits: u64) {
        self.flags |= bits;
    }

    /// Sets the curve id and makes it a back edge.
    pub fn set_smf_back_edge(&mut self, id: u64) {
        self.set_with_id(id, 0x400_0012);
    }

    /// Sets the curve id and makes it a back vertex.
    pub fn set_smf_back_vertex(&mut self, id: u64) {
        self.set_with_id(id, 0x400_0011);
    }

    /// Sets the curve id and makes it a trimmed edge.
    pub fn set_smf_edge_trim(&mut self, id: u64) {
        self.set_with_id(id, 0x400_1002);
    }

    /// Sets the curve id and makes it a trimmed end edge.
    pub fn set_smf_end_edge_trim(&mut self, id: u64) {
        self.set_with_id(id, 0x400_1042);
    }

    /// Sets the curve id and makes it an end vertex.
    pub fn set_smf_end_vertex(&mut self, id: u64) {
        self.set_with_id(id, 0x400_0041);
    }

    /// Sets the curve id and makes it a far edge.
    pub fn set_smf_far_edge(&mut self, id: u64) {
        self.set_with_id(id, 0x400_0102);
    }

    /// Sets the curve id and makes it a far vertex.
    pub fn set_smf_far_vertex(&mut self, id: u64) {
        self.set_with_id(id, 0x400_0101);
    }

    /// Sets the curve id and makes it a front edge.
    pub fn set_smf_front_edge(&mut self, id: u64) {
        self.set_with_id(id, 0x400_000a);
    }

    /// Sets the curve id and makes it a front vertex.
    pub fn set_smf_front_vertex(&mut self, id: u64) {
        self.set_with_id(id, 0x400_0009);
    }

    /// Sets the curve id and makes it a middle edge.
    pub fn set_smf_middle_edge(&mut self, id: u64) {
        self.set_with_id(id, 0x400_8002);
    }

    /// Sets the curve id and makes it a near edge.
    pub fn set_smf_near_edge(&mut self, id: u64) {
        self.set_with_id(id, 0x400_0082);
    }

    /// Sets the curve id and makes it a trimmed near edge.
    pub fn set_smf_near_edge_trim(&mut self, id: u64) {
        self.set_with_id(id, 0x400_1082);
    }

    /// Sets the curve id and makes it a near vertex.
    pub fn set_smf_near_vertex(&mut self, id: u64) {
        self.set_with_id(id, 0x400_0081);
    }

    /// Sets the curve id and makes it a trimmed start edge.
    pub fn set_smf_start_edge_trim(&mut self, id: u64) {
        self.set_with_id(id, 0x400_1022);
    }

    /// Sets the curve id and makes it a start vertex.
    pub fn set_smf_start_vertex(&mut self, id: u64) {
        self.set_with_id(id, 0x400_0021);
    }

    /// Adds the end-edge bits and sets the curve id.
    pub fn set_smf_end_edge(&mut self, id: u64) {
        self.add(0x400_0042);
        self.id = id;
    }

    /// Adds the start-edge bits and sets the curve id.
    pub fn set_smf_start_edge(&mut self, id: u64) {
        self.add(0x400_0022);
        self.id = id;
    }

    /// Adds the bend bits.
    pub fn set_smf_bend(&mut self) {
        self.add(0x400_0200);
    }

    /// Adds the corner bits.
    pub fn set_smf_corner(&mut self) {
        self.add(0x400_0400);
    }

    /// Adds the corner-relief bits.
    pub fn set_smf_corner_relief(&mut self) {
        self.add(0x400_0800);
    }

    /// Adds the end bits.
    pub fn set_smf_end(&mut self) {
        self.add(0x400_0040);
    }

    /// Adds the face-tag bits.
    pub fn set_smf_face_tag(&mut self) {
        self.add(0x400_0004);
    }

    /// Adds the far bits.
    pub fn set_smf_far(&mut self) {
        self.add(0x400_0100);
    }

    /// Adds the near bits.
    pub fn set_smf_near(&mut self) {
        self.add(0x400_0080);
    }

    /// Adds the relief bits.
    pub fn set_smf_relief(&mut self) {
        self.add(0x400_2000);
    }

    /// Adds the start bits.
    pub fn set_smf_start(&mut self) {
        self.add(0x400_0020);
    }

    /// The token that heads the text form.
    pub fn stream_header() -> String {
        SKETCH_TAG_ID_STREAM_HEADER.to_owned()
    }

    /// Whether a text is a sketch tag id: its first token is the stream header.
    pub fn is_sketch_curve_recipe_data(text: &str) -> bool {
        TextIn::new(text).token().as_deref() == Some(SKETCH_TAG_ID_STREAM_HEADER)
    }

    /// Writes the version as a record integer, then the fields as one record string:
    /// id, secondary id, direction, flags, piece number and piece count, separated by
    /// spaces.
    pub fn save(&self, writer: &mut TagWriter) -> Result<(), TagError> {
        writer.write_int(self.version);
        let text = format!(
            "{} {} {} {} {} {}",
            self.id,
            self.secondary_id,
            self.direction,
            self.flags,
            self.sequence.sequence_id,
            self.sequence.total_number
        );
        writer.write_str(text.as_bytes())
    }

    /// Reads the record form. Below version 3 the fields are record integers (the ids
    /// sign-extended; flags only from version 2); from version 3 they are one string read
    /// back with the text rules. The version read is not kept.
    pub fn restore(&mut self, reader: &mut TagReader<'_>) -> Result<(), TagError> {
        let version = reader.read_int()?;
        if version < 3 {
            self.id = i64::from(reader.read_int()?) as u64;
            self.secondary_id = i64::from(reader.read_int()?) as u64;
            self.direction = reader.read_int()? as u32;
            self.sequence.sequence_id = reader.read_int()? as u32;
            self.sequence.total_number = reader.read_int()? as u32;
            if version > 1 {
                self.flags = i64::from(reader.read_int()?) as u64;
            }
            return Ok(());
        }
        let bytes = reader.read_str()?;
        let text = String::from_utf8_lossy(&bytes);
        let mut t = TextIn::new(&text);
        t.read_u64(&mut self.id);
        t.read_u64(&mut self.secondary_id);
        t.read_u32(&mut self.direction);
        t.read_u64(&mut self.flags);
        t.read_u32(&mut self.sequence.sequence_id);
        t.read_u32(&mut self.sequence.total_number);
        Ok(())
    }

    /// Writes the streamer form: version, id, secondary id, direction, piece number,
    /// piece count, flags.
    pub fn save_stream(&self, streamer: &mut dyn SketchTagStreamer) {
        streamer.write_int(self.version);
        streamer.write_u64(self.id);
        streamer.write_u64(self.secondary_id);
        streamer.write_uint(self.direction);
        streamer.write_uint(self.sequence.sequence_id);
        streamer.write_uint(self.sequence.total_number);
        streamer.write_u64(self.flags);
    }

    /// Reads the streamer form; the flags only above version 1. The version read is not
    /// kept.
    pub fn restore_stream(&mut self, streamer: &mut dyn SketchTagStreamer) {
        let mut version = 0;
        streamer.read_int(&mut version);
        streamer.read_u64(&mut self.id);
        streamer.read_u64(&mut self.secondary_id);
        streamer.read_uint(&mut self.direction);
        streamer.read_uint(&mut self.sequence.sequence_id);
        streamer.read_uint(&mut self.sequence.total_number);
        if version > 1 {
            streamer.read_u64(&mut self.flags);
        }
    }

    /// The text form: the header and version, then id, secondary id and direction, the
    /// flags for versions 2 and 3, then the piece number and count, all separated by
    /// spaces. A version outside 0–3 gives an empty text.
    pub fn save_to_string(&self) -> String {
        let s = &self.sequence;
        match self.version {
            0 | 1 => format!(
                "{SKETCH_TAG_ID_STREAM_HEADER} {} {} {} {} {} {}",
                self.version,
                self.id,
                self.secondary_id,
                self.direction,
                s.sequence_id,
                s.total_number
            ),
            2 | 3 => format!(
                "{SKETCH_TAG_ID_STREAM_HEADER} {} {} {} {} {} {} {}",
                self.version,
                self.id,
                self.secondary_id,
                self.direction,
                self.flags,
                s.sequence_id,
                s.total_number
            ),
            _ => String::new(),
        }
    }

    /// The text form of a list: each tag id's text, joined by line feeds. An empty text
    /// so far takes the next one without a line feed.
    pub fn save_list_to_string(list: &[SketchTagId]) -> String {
        let mut out = String::new();
        for tag in list {
            let one = tag.save_to_string();
            if out.is_empty() {
                out = one;
            } else {
                out.push('\n');
                out.push_str(&one);
            }
        }
        out
    }

    /// Reads the text form. Fails when the first token is not the header or the version
    /// is outside 0–3; otherwise the fields are read (the flags only for versions 2 and
    /// 3) and the call succeeds even when a number cannot be read. The version is not
    /// kept.
    pub fn restore_from_string(&mut self, text: &str) -> bool {
        let mut t = TextIn::new(text);
        if t.token().as_deref() != Some(SKETCH_TAG_ID_STREAM_HEADER) {
            return false;
        }
        let mut version = 0;
        t.read_i32(&mut version);
        if !(0..=3).contains(&version) {
            return false;
        }
        t.read_u64(&mut self.id);
        t.read_u64(&mut self.secondary_id);
        t.read_u32(&mut self.direction);
        if version >= 2 {
            t.read_u64(&mut self.flags);
        }
        let (mut seq, mut total) = (0u32, 0u32);
        t.read_u32(&mut seq);
        t.read_u32(&mut total);
        self.sequence = SplitSequenceId::new(seq, total);
        true
    }

    /// Reads the text form of a list: line feeds and spaces are trimmed from both ends,
    /// the rest is split at runs of line feeds, and every line that reads back is kept,
    /// in order. Lines start from a forward tag id with id 0.
    pub fn restore_tag_ids_from_string(text: &str) -> Vec<SketchTagId> {
        let trimmed = text.trim_matches(|c| c == '\n' || c == ' ');
        if trimmed.is_empty() {
            return Vec::new();
        }
        trimmed
            .split('\n')
            .filter(|line| !line.is_empty())
            .filter_map(|line| {
                let mut tag = SketchTagId::default();
                tag.restore_from_string(line).then_some(tag)
            })
            .collect()
    }

    /// A diagnostic description.
    pub fn debug(&self) -> String {
        let mut out = String::new();
        let _ = writeln!(out, "  curve: {}", self.id);
        let _ = writeln!(out, "  secondary: {}", self.secondary_id);
        let _ = writeln!(out, "  direction: {}", self.direction);
        out.push_str(&self.sequence.debug());
        out
    }
}

impl PartialOrd for SketchTagId {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

impl Ord for SketchTagId {
    /// By id, secondary id, flags, direction, piece count, then piece number.
    fn cmp(&self, other: &Self) -> Ordering {
        self.id
            .cmp(&other.id)
            .then(self.secondary_id.cmp(&other.secondary_id))
            .then(self.flags.cmp(&other.flags))
            .then(self.direction.cmp(&other.direction))
            .then(self.sequence.total_number.cmp(&other.sequence.total_number))
            .then(self.sequence.sequence_id.cmp(&other.sequence.sequence_id))
    }
}

// ---------------------------------------------------------------------------
// Profile edge tag data
// ---------------------------------------------------------------------------

/// How closely two profile edges match.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum EMatchConfidence {
    /// No match.
    None = 0,
    /// Every tag id and both adjacent sets agree exactly.
    Exact = 1,
    /// A tag id agrees and one side has no adjacent curves at all.
    NoAdjacency = 2,
    /// A tag id agrees and the adjacent sets are equal, straight or crossed.
    SameAdjacency = 3,
    /// A tag id agrees and the adjacent sets overlap.
    SharedAdjacency = 4,
    /// A tag id agrees and the adjacent sets have nothing in common.
    DisjointAdjacency = 5,
}

/// The tag data of one profile edge: the tag ids of the sketch curves it comes from and
/// the ids of the curves adjacent at its start and at its end.
#[derive(Clone, Debug, Default)]
pub struct ProfileEdgeTagData {
    version: i32,
    tag_ids: Vec<SketchTagId>,
    start_adjacent: BTreeSet<u64>,
    end_adjacent: BTreeSet<u64>,
}

impl PartialEq for ProfileEdgeTagData {
    /// The tag ids and both adjacent sets; not the version.
    fn eq(&self, other: &Self) -> bool {
        self.tag_ids == other.tag_ids
            && self.start_adjacent == other.start_adjacent
            && self.end_adjacent == other.end_adjacent
    }
}

impl Eq for ProfileEdgeTagData {}

impl ProfileEdgeTagData {
    /// Tag data for curves, with no adjacent curves.
    pub fn new(tag_ids: Vec<SketchTagId>) -> Self {
        Self {
            version: 0,
            tag_ids,
            start_adjacent: BTreeSet::new(),
            end_adjacent: BTreeSet::new(),
        }
    }

    /// Tag data for curves and the curves adjacent at each end.
    pub fn with_adjacency(
        tag_ids: Vec<SketchTagId>,
        start_adjacent: BTreeSet<u64>,
        end_adjacent: BTreeSet<u64>,
    ) -> Self {
        Self {
            version: 0,
            tag_ids,
            start_adjacent,
            end_adjacent,
        }
    }

    /// The tag ids.
    pub fn tag_ids(&self) -> &[SketchTagId] {
        &self.tag_ids
    }

    /// The ids of the curves adjacent at the start.
    pub fn start_adjacent_crv_tags(&self) -> &BTreeSet<u64> {
        &self.start_adjacent
    }

    /// The ids of the curves adjacent at the end.
    pub fn end_adjacent_crv_tags(&self) -> &BTreeSet<u64> {
        &self.end_adjacent
    }

    fn tag_ids_exact(&self, other: &Self) -> bool {
        self.tag_ids.len() == other.tag_ids.len()
            && self
                .tag_ids
                .iter()
                .zip(&other.tag_ids)
                .all(|(a, b)| a.exact_match(b))
    }

    /// Whether every tag id matches exactly, pair by pair, and both adjacent sets are
    /// equal.
    pub fn exact_match(&self, other: &Self) -> bool {
        self.tag_ids_exact(other)
            && self.start_adjacent == other.start_adjacent
            && self.end_adjacent == other.end_adjacent
    }

    /// How closely `other` matches; `None` when no tag id of one has the id and flags of
    /// a tag id of the other.
    pub fn match_(&self, other: &Self) -> Option<EMatchConfidence> {
        if self.exact_match(other) {
            return Some(EMatchConfidence::Exact);
        }
        let shared = self.tag_ids.iter().any(|a| {
            other
                .tag_ids
                .iter()
                .any(|b| b.id == a.id && b.flags == a.flags)
        });
        if !shared {
            return None;
        }
        let empty = |d: &Self| d.start_adjacent.is_empty() && d.end_adjacent.is_empty();
        if empty(self) || empty(other) {
            return Some(EMatchConfidence::NoAdjacency);
        }
        let (s1, e1, s2, e2) = (
            &self.start_adjacent,
            &self.end_adjacent,
            &other.start_adjacent,
            &other.end_adjacent,
        );
        if (s1 == s2 && e1 == e2) || (s1 == e2 && e1 == s2) {
            return Some(EMatchConfidence::SameAdjacency);
        }
        let meet = |a: &BTreeSet<u64>, b: &BTreeSet<u64>| !a.is_disjoint(b);
        if !meet(s1, s2) && !meet(s1, e2) && !meet(e1, s2) && !meet(e1, e2) {
            return Some(EMatchConfidence::DisjointAdjacency);
        }
        Some(EMatchConfidence::SharedAdjacency)
    }

    /// Writes the streamer form: the version and the tag-id count as signed values, each
    /// tag id, then each adjacent set as an unsigned count and its ids.
    pub fn save_stream(&self, streamer: &mut dyn SketchTagStreamer) {
        streamer.write_int(self.version);
        streamer.write_int(self.tag_ids.len() as i32);
        for tag in &self.tag_ids {
            tag.save_stream(streamer);
        }
        for set in [&self.start_adjacent, &self.end_adjacent] {
            streamer.write_uint(set.len() as u32);
            for id in set {
                streamer.write_u64(*id);
            }
        }
    }

    /// The text form: the tag ids' text, then for version 0 the adjacency part
    /// ` AD <version> SA <id> … EA <id> …`, every adjacent id followed by a space.
    /// Other versions give the tag ids' text alone.
    pub fn save_to_string(&self) -> String {
        let mut out = SketchTagId::save_list_to_string(&self.tag_ids);
        if self.version == 0 {
            let _ = write!(out, " AD {} SA ", self.version);
            for id in &self.start_adjacent {
                let _ = write!(out, "{id} ");
            }
            out.push_str("EA ");
            for id in &self.end_adjacent {
                let _ = write!(out, "{id} ");
            }
        }
        out
    }

    /// Reads the text form, adding to what the data already holds.
    ///
    /// Data whose version is not 0 is left alone and the call succeeds. With no `AD`
    /// marker the whole text is read as tag ids. Otherwise the text before the marker is
    /// read as tag ids, and the call fails (keeping those tag ids) when `SA` or `EA` is
    /// missing. The version is read from the text between `AD ` and `SA`, the start ids
    /// from between `SA` and `EA` and the end ids from after `EA`; each id list has
    /// spaces trimmed from its ends and is split at runs of spaces. Every marker is
    /// searched for from the start of the text. A marker position past the end of the
    /// text is a range error.
    pub fn restore_from_string(&mut self, text: &str) -> Result<bool, TextRangeError> {
        if self.version != 0 {
            return Ok(true);
        }
        let bytes = text.as_bytes();
        let find = |marker: &str| text.find(marker);
        let Some(ad) = find("AD") else {
            self.tag_ids
                .extend(SketchTagId::restore_tag_ids_from_string(text));
            return Ok(true);
        };
        self.tag_ids
            .extend(SketchTagId::restore_tag_ids_from_string(&text[..ad]));
        let (Some(sa), Some(ea)) = (find("SA"), find("EA")) else {
            return Ok(false);
        };
        let piece = |start: usize, end: usize| -> Result<&str, TextRangeError> {
            if start > bytes.len() {
                return Err(TextRangeError);
            }
            let len = end.wrapping_sub(start).min(bytes.len() - start);
            Ok(std::str::from_utf8(&bytes[start..start + len]).unwrap_or(""))
        };
        let version_text = piece(ad + 3, sa)?;
        TextIn::new(version_text).read_i32(&mut self.version);
        let start_text = piece(sa + 2, ea)?;
        Self::read_ids(start_text, &mut self.start_adjacent);
        let end_text = piece(ea + 2, usize::MAX)?;
        Self::read_ids(end_text, &mut self.end_adjacent);
        Ok(true)
    }

    fn read_ids(text: &str, set: &mut BTreeSet<u64>) {
        let trimmed = text.trim_matches(' ');
        if trimmed.is_empty() {
            return;
        }
        for token in trimmed.split(' ').filter(|t| !t.is_empty()) {
            let mut id = 0u64;
            TextIn::new(token).read_u64(&mut id);
            set.insert(id);
        }
    }

    /// Reads the streamer form, adding to what the data already holds.
    pub fn restore_stream(&mut self, streamer: &mut dyn SketchTagStreamer) {
        streamer.read_int(&mut self.version);
        let mut count = 0u32;
        streamer.read_uint(&mut count);
        for _ in 0..count {
            let mut tag = SketchTagId {
                id: 0,
                secondary_id: 0,
                direction: 1,
                flags: 0,
                ..SketchTagId::default()
            };
            tag.restore_stream(streamer);
            self.tag_ids.push(tag);
        }
        for set in [&mut self.start_adjacent, &mut self.end_adjacent] {
            let mut n = 0u32;
            streamer.read_uint(&mut n);
            for _ in 0..n {
                let mut id = 0u64;
                streamer.read_u64(&mut id);
                set.insert(id);
            }
        }
    }
}

impl PartialOrd for ProfileEdgeTagData {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

impl Ord for ProfileEdgeTagData {
    /// By tag-id count, the tag ids in turn, the start set's size, then the start set and
    /// the end set lexicographically. The end set's size is not compared on its own.
    fn cmp(&self, other: &Self) -> Ordering {
        self.tag_ids
            .len()
            .cmp(&other.tag_ids.len())
            .then_with(|| self.tag_ids.cmp(&other.tag_ids))
            .then(self.start_adjacent.len().cmp(&other.start_adjacent.len()))
            .then_with(|| self.start_adjacent.iter().cmp(other.start_adjacent.iter()))
            .then_with(|| self.end_adjacent.iter().cmp(other.end_adjacent.iter()))
    }
}

/// The decimal text of `value` in the C locale, as kernel character bytes.
pub fn to_asm_bytes(value: i32) -> Vec<u8> {
    value.to_string().into_bytes()
}

/// Replaces `out` with the decimal text of `value` in the C locale.
pub fn to_byte_array(value: i32, out: &mut Vec<u8>) {
    out.clear();
    out.extend_from_slice(value.to_string().as_bytes());
}

#[cfg(test)]
mod tests {
    use super::*;

    #[derive(Default)]
    struct VecStream {
        items: Vec<u64>,
        pos: usize,
    }

    impl VecStream {
        fn next(&mut self) -> Option<u64> {
            let v = self.items.get(self.pos).copied();
            self.pos += 1;
            v
        }
    }

    impl SketchTagStreamer for VecStream {
        fn read_uint(&mut self, value: &mut u32) {
            if let Some(v) = self.next() {
                *value = v as u32;
            }
        }
        fn write_uint(&mut self, value: u32) {
            self.items.push(u64::from(value));
        }
        fn read_int(&mut self, value: &mut i32) {
            if let Some(v) = self.next() {
                *value = v as i32;
            }
        }
        fn write_int(&mut self, value: i32) {
            self.items.push(value as u32 as u64);
        }
        fn read_u64(&mut self, value: &mut u64) {
            if let Some(v) = self.next() {
                *value = v;
            }
        }
        fn write_u64(&mut self, value: u64) {
            self.items.push(value);
        }
    }

    #[test]
    fn a_bounded_word_stops_at_the_buffer_size_whitespace_or_a_zero_byte() {
        let mut t = TextIn::new("  abcdef next");
        assert_eq!(t.token_bounded(4).as_deref(), Some(&b"abc"[..]));
        assert_eq!(t.token_bounded(25).as_deref(), Some(&b"def"[..]));
        assert_eq!(t.token_bounded(25).as_deref(), Some(&b"next"[..]));
        assert!(t.token_bounded(25).is_none());
        assert!(t.failed());

        let mut z = TextIn::from_bytes(b"ab\0cd");
        assert_eq!(z.token_bounded(25).as_deref(), Some(&b"ab"[..]));
        assert!(z.token_bounded(25).is_none());
    }

    #[test]
    fn split_pieces_match_when_either_is_unsplit_both_are_last_or_numbers_agree() {
        let s = SplitSequenceId::new;
        assert!(s(1, 1).match_(&s(2, 5)));
        assert!(s(3, 3).match_(&s(4, 4)));
        assert!(s(2, 4).match_(&s(2, 7)));
        assert!(!s(2, 4).match_(&s(3, 4)));
        assert_eq!(SplitSequenceId::default(), s(1, 1));
    }

    #[test]
    fn a_new_tag_id_is_unsplit_with_no_secondary_id_or_flags() {
        let t = SketchTagId::new(9, false);
        assert_eq!(
            (t.id(), t.get_secondary_id(), t.direction_value(), t.flags()),
            (9, 0, 0, 0)
        );
        assert_eq!(t.get_sequence_id(), SplitSequenceId::new(1, 1));
        assert!(SketchTagId::default().get_direction());
    }

    #[test]
    fn volatile_directions_agree_with_any() {
        let mut a = SketchTagId::new(1, true);
        let b = SketchTagId::new(1, false);
        assert!(!a.compare_direction(&b));
        a.set_volatile_direction();
        assert!(a.is_volatile_direction() && a.get_direction());
        assert!(a.compare_direction(&b) && b.compare_direction(&a));
        assert_eq!(a.direction_value(), u32::MAX);
    }

    #[test]
    fn sheet_metal_flags() {
        let mut t = SketchTagId::new(0, true);
        t.set_smf_near_edge(5);
        assert_eq!((t.id(), t.flags()), (5, 0x400_0082));
        assert!(t.is_smf_near() && t.is_smf_app() && !t.is_smf_far());
        t.set_smf_bend();
        assert!(t.is_smf_bend() && t.is_smf_near());
        t.set_smf_start_edge(8);
        assert_eq!(t.flags(), 0x400_0082 | 0x400_0200 | 0x400_0022);
        t.set_smf_far_vertex(2);
        assert_eq!(t.flags(), 0x400_0101);
        assert!(SketchTagId::is_flag_sm_app(SMF_APP));
        assert!(SketchTagId::is_flag_sm_near(0x400_0080));
        assert!(!SketchTagId::is_flag_sm_near(0x80));
        let mut trim = SketchTagId::new(0, true);
        trim.set_smf_edge_trim(1);
        assert!(trim.is_smf_trim());
        for (set, flags) in [
            (
                SketchTagId::set_smf_back_edge as fn(&mut SketchTagId, u64),
                0x400_0012,
            ),
            (SketchTagId::set_smf_back_vertex, 0x400_0011),
            (SketchTagId::set_smf_end_edge_trim, 0x400_1042),
            (SketchTagId::set_smf_end_vertex, 0x400_0041),
            (SketchTagId::set_smf_far_edge, 0x400_0102),
            (SketchTagId::set_smf_front_edge, 0x400_000a),
            (SketchTagId::set_smf_front_vertex, 0x400_0009),
            (SketchTagId::set_smf_middle_edge, 0x400_8002),
            (SketchTagId::set_smf_near_edge_trim, 0x400_1082),
            (SketchTagId::set_smf_near_vertex, 0x400_0081),
            (SketchTagId::set_smf_start_edge_trim, 0x400_1022),
            (SketchTagId::set_smf_start_vertex, 0x400_0021),
        ] {
            let mut t = SketchTagId::new(0, true);
            t.set_smf_corner();
            set(&mut t, 3);
            assert_eq!((t.id(), t.flags()), (3, flags));
        }
    }

    #[test]
    fn equality_and_order_skip_the_version() {
        let mut a = SketchTagId::new(2, true);
        let b = a;
        a.version = 1;
        assert_eq!(a, b);
        let mut c = b;
        c.set_secondary_id(1);
        assert!(b < c);
        let mut d = b;
        d.set_sequence_id(SplitSequenceId::new(2, 1));
        let mut e = b;
        e.set_sequence_id(SplitSequenceId::new(1, 2));
        assert!(d < e, "the piece count orders before the piece number");
    }

    #[test]
    fn exact_and_relaxed_matches() {
        let a = SketchTagId::new(4, true);
        let mut b = a;
        b.set_sequence_id(SplitSequenceId::new(2, 3));
        assert!(a.exact_match(&b));
        assert!(!a.match_(&b, false, false, false, false));
        assert!(a.match_(&b, false, false, false, true));
        assert!(a.match_(&b, false, false, true, false));
        let mut c = a;
        c.set_secondary_id(7);
        c.set_direction(false);
        assert!(!a.match_(&c, false, true, true, false));
        assert!(a.match_(&c, true, true, true, false));
        let mut f = a;
        f.set_smf_face_tag();
        assert!(!a.match_(&f, true, true, true, true));
    }

    #[test]
    fn list_matches() {
        let me = SketchTagId::new(4, true);
        let mut piece = me;
        piece.set_sequence_id(SplitSequenceId::new(2, 3));
        assert!(me.match_list(&[piece], false, false, false, false));
        assert!(!me.match_list(&[SketchTagId::new(5, true)], false, false, false, false));
        // Loose pieces: one collected split piece is enough on its own.
        assert!(me.match_list(&[piece], true, false, false, true));
        // Two collected pieces with an unsplit tag id need one with equal pieces.
        let mut other = me;
        other.set_sequence_id(SplitSequenceId::new(3, 3));
        assert!(!me.match_list(&[piece, other], true, false, false, true));
        assert!(me.match_list(&[piece, me], true, false, false, true));
        let mut split_me = me;
        split_me.set_sequence_id(SplitSequenceId::new(2, 5));
        assert!(split_me.match_list(&[piece], true, false, false, true));
        assert!(me.match_list(&[piece], true, false, true, false));
    }

    #[test]
    fn text_forms_round_trip() {
        let mut t = SketchTagId::new(12, true);
        t.set_secondary_id(3);
        t.set_volatile_direction();
        t.set_smf_near();
        t.set_sequence_id(SplitSequenceId::new(2, 4));
        let text = t.save_to_string();
        assert_eq!(text, "SKETCH_CURVE_TAG 3 12 3 4294967295 67108992 2 4");
        assert!(SketchTagId::is_sketch_curve_recipe_data(&text));
        assert!(!SketchTagId::is_sketch_curve_recipe_data(" other 1"));
        let mut back = SketchTagId::new(0, true);
        assert!(back.restore_from_string(&text));
        assert_eq!(back, t);
        let mut old = SketchTagId::new(0, true);
        assert!(old.restore_from_string("SKETCH_CURVE_TAG 1 5 6 -1 3 3"));
        assert_eq!(
            (
                old.id(),
                old.get_secondary_id(),
                old.direction_value(),
                old.flags()
            ),
            (5, 6, u32::MAX, 0)
        );
        assert_eq!(old.get_sequence_id(), SplitSequenceId::new(3, 3));
        assert!(!old.restore_from_string("SKETCH_CURVE_TAG 4 1 1 1 1 1"));
        assert!(!old.restore_from_string("SKETCH 1 1 1 1 1 1"));
        let mut odd = t;
        odd.version = 7;
        assert_eq!(odd.save_to_string(), "");
    }

    #[test]
    fn unreadable_numbers_still_succeed() {
        let mut t = SketchTagId::new(1, true);
        assert!(t.restore_from_string("SKETCH_CURVE_TAG 3 x"));
        assert_eq!(t.id(), 0, "a failed number stores 0");
        assert_eq!(t.get_sequence_id(), SplitSequenceId::new(0, 0));
    }

    #[test]
    fn lists_join_with_line_feeds_and_read_back() {
        let a = SketchTagId::new(1, true);
        let b = SketchTagId::new(2, false);
        let text = SketchTagId::save_list_to_string(&[a, b]);
        assert_eq!(text.lines().count(), 2);
        let back =
            SketchTagId::restore_tag_ids_from_string(&format!("\n {text}\n\n\nnot a tag\n "));
        assert_eq!(back, vec![a, b]);
        assert!(SketchTagId::restore_tag_ids_from_string(" \n ").is_empty());
    }

    #[test]
    fn record_form_round_trips_and_reads_old_versions() {
        let mut t = SketchTagId::new(77, false);
        t.set_smf_far();
        let mut w = TagWriter::new();
        t.save(&mut w).unwrap();
        let bytes = w.into_bytes();
        let mut r = TagReader::new(&bytes);
        let mut back = SketchTagId::default();
        back.restore(&mut r).unwrap();
        assert_eq!(back, t);

        let mut w = TagWriter::new();
        for v in [2, -1, 4, 1, 2, 3, 9] {
            w.write_int(v);
        }
        let bytes = w.into_bytes();
        let mut old = SketchTagId::default();
        old.restore(&mut TagReader::new(&bytes)).unwrap();
        assert_eq!((old.id(), old.get_secondary_id()), (u64::MAX, 4));
        assert_eq!(old.get_sequence_id(), SplitSequenceId::new(2, 3));
        assert_eq!(old.flags(), 9);
    }

    #[test]
    fn stream_forms_round_trip() {
        let mut t = SketchTagId::new(3, true);
        t.set_smf_end();
        let data = ProfileEdgeTagData::with_adjacency(
            vec![t, SketchTagId::new(4, false)],
            [8, 2].into(),
            [5].into(),
        );
        let mut s = VecStream::default();
        data.save_stream(&mut s);
        let mut back = ProfileEdgeTagData::default();
        back.restore_stream(&mut s);
        assert_eq!(back, data);

        let mut old = VecStream {
            items: vec![1, 6, 7, 1, 1, 1, 99],
            pos: 0,
        };
        let mut piece = SketchTagId::default();
        piece.restore_stream(&mut old);
        assert_eq!(piece.flags(), 0, "version 1 has no flags");
    }

    #[test]
    fn profile_edges_match_with_a_confidence() {
        let t = SketchTagId::new(1, true);
        let a = ProfileEdgeTagData::with_adjacency(vec![t], [2].into(), [3].into());
        assert_eq!(a.match_(&a.clone()), Some(EMatchConfidence::Exact));
        let mut other = t;
        other.set_secondary_id(5);
        let with = |s: &[u64], e: &[u64]| {
            ProfileEdgeTagData::with_adjacency(
                vec![other],
                s.iter().copied().collect(),
                e.iter().copied().collect(),
            )
        };
        assert_eq!(
            a.match_(&with(&[], &[])),
            Some(EMatchConfidence::NoAdjacency)
        );
        assert_eq!(
            a.match_(&with(&[3], &[2])),
            Some(EMatchConfidence::SameAdjacency)
        );
        assert_eq!(
            a.match_(&with(&[2, 9], &[4])),
            Some(EMatchConfidence::SharedAdjacency)
        );
        assert_eq!(
            a.match_(&with(&[7], &[8])),
            Some(EMatchConfidence::DisjointAdjacency)
        );
        let unrelated = ProfileEdgeTagData::new(vec![SketchTagId::new(9, true)]);
        assert_eq!(a.match_(&unrelated), None);
    }

    #[test]
    fn profile_edges_order_by_count_tags_start_size_then_sets() {
        let t = |id| SketchTagId::new(id, true);
        let one = ProfileEdgeTagData::new(vec![t(5)]);
        let two = ProfileEdgeTagData::new(vec![t(1), t(1)]);
        assert!(one < two);
        let small = ProfileEdgeTagData::with_adjacency(vec![t(1)], [9].into(), [].into());
        let large = ProfileEdgeTagData::with_adjacency(vec![t(1)], [1, 2].into(), [].into());
        assert!(small < large, "the start set's size orders first");
        let e1 = ProfileEdgeTagData::with_adjacency(vec![t(1)], [1].into(), [1, 2].into());
        let e2 = ProfileEdgeTagData::with_adjacency(vec![t(1)], [1].into(), [3].into());
        assert!(e1 < e2, "the end set compares only lexicographically");
    }

    #[test]
    fn number_rules_follow_input_streams() {
        let mut t = TextIn::new(" -1 4294967296 7");
        let (mut a, mut b, mut c) = (0u32, 0u32, 5u32);
        t.read_u32(&mut a);
        t.read_u32(&mut b);
        t.read_u32(&mut c);
        assert_eq!((a, b, c), (u32::MAX, u32::MAX, 5));
        assert!(t.failed());
        let mut i = TextIn::new("+12 -2147483649");
        let (mut x, mut y) = (0, 0);
        i.read_i32(&mut x);
        i.read_i32(&mut y);
        assert_eq!((x, y), (12, i32::MIN));
    }

    #[test]
    fn profile_edge_text_form_round_trips_with_adjacency() {
        let tags = vec![SketchTagId::new(7, true), SketchTagId::new(9, false)];
        let data = ProfileEdgeTagData::with_adjacency(
            tags.clone(),
            BTreeSet::from([5, 3]),
            BTreeSet::from([11]),
        );
        let text = data.save_to_string();
        assert!(text.ends_with(" AD 0 SA 3 5 EA 11 "), "{text}");
        assert!(text.starts_with(&SketchTagId::save_list_to_string(&tags)));
        let mut back = ProfileEdgeTagData::default();
        assert_eq!(back.restore_from_string(&text), Ok(true));
        assert_eq!(back, data);
    }

    #[test]
    fn profile_edge_text_without_markers() {
        let tags = vec![SketchTagId::new(4, true)];
        let text = SketchTagId::save_list_to_string(&tags);
        let mut back = ProfileEdgeTagData::default();
        assert_eq!(back.restore_from_string(&text), Ok(true));
        assert_eq!(back.tag_ids(), &tags[..]);
        assert!(back.start_adjacent_crv_tags().is_empty());

        let mut partial = ProfileEdgeTagData::default();
        let half = format!("{text} AD 0 SA 1 ");
        assert_eq!(partial.restore_from_string(&half), Ok(false));
        assert_eq!(partial.tag_ids(), &tags[..]);
        assert!(partial.start_adjacent_crv_tags().is_empty());
    }

    #[test]
    fn profile_edge_text_compresses_spaces_and_appends() {
        let mut data = ProfileEdgeTagData::new(vec![SketchTagId::new(1, true)]);
        assert_eq!(data.restore_from_string(" AD 0 SA   2  2 8 EA"), Ok(true));
        assert_eq!(data.tag_ids().len(), 1);
        assert_eq!(data.start_adjacent_crv_tags(), &BTreeSet::from([2, 8]));
        assert!(data.end_adjacent_crv_tags().is_empty());
    }

    #[test]
    fn profile_edge_text_needs_version_zero_and_range() {
        let mut data = ProfileEdgeTagData::default();
        assert_eq!(data.restore_from_string("x AD 5 SA EA "), Ok(true));
        assert_eq!(data.save_to_string(), "");
        assert_eq!(data.restore_from_string("AD 1 SA 2 EA 3"), Ok(true));
        assert!(data.start_adjacent_crv_tags().is_empty());

        let mut late = ProfileEdgeTagData::default();
        assert_eq!(late.restore_from_string("SA EA AD"), Err(TextRangeError));
    }

    #[test]
    fn integers_become_their_decimal_text() {
        assert_eq!(to_asm_bytes(-1203), b"-1203");
        assert_eq!(to_asm_bytes(0), b"0");
        let mut out = b"stale bytes".to_vec();
        to_byte_array(i32::MIN, &mut out);
        assert_eq!(out, b"-2147483648");
    }
}
