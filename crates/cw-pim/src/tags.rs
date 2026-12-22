//! Tags and custom attributes persisted in body files: the binary item encoding, the four
//! attribute definitions Fusion bodies carry and the record framing that wraps them.
//!
//! Every custom attribute is stored as a custom-attribute entity record whose custom part
//! is: the definition type name, the definition version (the "outer" version), the
//! definition's own save stream, then the end-of-record byte. Readers of older layouts are
//! steered by that outer version, not by any version the definition stores itself.
//!
//! All lengths are in centimetres, the body files' model unit.

use cw_math::Point3;

/// 32-bit signed integer, 4 bytes little-endian.
pub const TAG_INT: u8 = 0x04;
/// Double, 8 bytes IEEE-754 little-endian.
pub const TAG_DOUBLE: u8 = 0x06;
/// Short string (length 0–254): 1 length byte, then the bytes, no terminator.
pub const TAG_SHORT_STR: u8 = 0x07;
/// Medium string (length 255–32766): 2-byte little-endian length, then the bytes.
pub const TAG_MEDIUM_STR: u8 = 0x08;
/// Long string (length 32767 and up): 4-byte little-endian length, then the bytes.
pub const TAG_LONG_STR: u8 = 0x09;
/// Entity pointer (an entity index), 4 bytes; [`ENTITY_PTR_NULL`] is null.
pub const TAG_ENTITY_PTR: u8 = 0x0c;
/// Identifier (an entity type token): 1 length byte, then the bytes.
pub const TAG_ID: u8 = 0x0d;
/// Sub-identifier (an entity type token): 1 length byte, then the bytes.
pub const TAG_SUB_ID: u8 = 0x0e;
/// End of record.
pub const TAG_END: u8 = 0x11;
/// Position: 3 doubles (24 bytes).
pub const TAG_POSITION: u8 = 0x13;
/// The null entity pointer.
pub const ENTITY_PTR_NULL: u32 = 0xffff_ffff;

/// Type name of the feature-face tag definition.
pub const FEATURE_ATTRIB_DEF: &str = "FDM_feature_attrib_def";
/// Type name of the pattern tag definition.
pub const PATTERN_ATTRIB_DEF: &str = "FDM_pattern_attrib_def";
/// Type name of the face material tag definition.
pub const MATERIAL_ATTRIB_DEF: &str = "NEUTRON_Material_attrib_def";
/// Type name of the persistent-naming tag definition.
pub const GENERIC_TAG_ATTRIB_DEF: &str = "generic_tag_attrib_def";

/// Current version of the feature-face tag definition.
pub const FEATURE_ATTRIB_DEF_VERSION: i32 = 2;
/// Current version of the feature-data payloads.
pub const FEATURE_PAYLOAD_VERSION: i32 = 3;
/// Current version of the thread-face payload.
pub const THREAD_FACE_PAYLOAD_VERSION: i32 = 3;
/// Current version of the naming tag definition.
pub const GENERIC_TAG_ATTRIB_DEF_VERSION: i32 = 3;
/// The outer version written for the material definition, which has no version of its own.
pub const MATERIAL_OUTER_VERSION: i32 = 1;
/// The version a pattern definition gets when the first pattern face is tagged.
pub const PATTERN_ATTRIB_DEF_NEW_VERSION: i32 = 1;

/// Payload type name of the plain feature-face payload.
pub const PAYLOAD_FEATURE_DATA: &str = "feature_data";
/// Payload type name of the whole-feature thread payload.
pub const PAYLOAD_THREAD_FEATURE_DATA: &str = "thread_feature_data";
/// Payload type name of the per-face thread payload.
pub const PAYLOAD_THREAD_FACE_DATA: &str = "thread_face_data";
/// Payload type name of the user-defined feature payload.
pub const PAYLOAD_USER_DEFINED_DATA: &str = "user_defined_data";

/// The shared string written by the naming tag base when none is set.
pub const TAG_BASE_SHARED_STRING: &str = "tag_attrib_def";
/// The shared string a naming tag gives itself before saving when it has none (the type
/// name followed by one space).
pub const GENERIC_TAG_SHARED_STRING: &str = "generic_tag_attrib_def ";

/// The string tag chosen by byte length: below 255 short, below 32767 medium, otherwise long.
pub const fn string_tag_for_len(len: usize) -> u8 {
    if len < 255 {
        TAG_SHORT_STR
    } else if len < 32767 {
        TAG_MEDIUM_STR
    } else {
        TAG_LONG_STR
    }
}

/// Errors of the tag codec.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum TagError {
    /// The stream ended inside an item.
    Truncated,
    /// The next tag byte is not the one the reader expected.
    UnexpectedTag {
        /// The tag byte the reader expected.
        expected: u8,
        /// The tag byte found.
        got: u8,
    },
    /// A byte that starts no known item.
    UnknownTag(u8),
    /// A string item is not valid UTF-8.
    InvalidUtf8,
    /// A feature-face tag names a payload type this reader does not know. The record is
    /// rejected rather than loaded with no payload.
    UnknownPayload(String),
    /// A string that must be written is absent (a material tag with no GUID). Saving such a
    /// body fails.
    MissingString,
    /// The record has no end-of-record byte.
    MissingEnd,
}

/// One item of the binary encoding, as kept for attributes this reader cannot interpret.
#[derive(Clone, Debug, PartialEq)]
pub enum TagItem {
    /// A 32-bit integer.
    Int(i32),
    /// A double.
    Double(f64),
    /// A string (any of the three length forms).
    Str(String),
    /// An entity pointer; a body writer remaps these when it renumbers entities.
    EntityPtr(u32),
    /// An identifier or sub-identifier token, with its tag byte.
    Token(u8, String),
    /// A position.
    Position(Point3),
}

/// A writer for the binary item encoding.
#[derive(Clone, Debug, Default)]
pub struct TagWriter {
    buf: Vec<u8>,
}

impl TagWriter {
    /// An empty writer.
    pub fn new() -> Self {
        Self::default()
    }

    /// The bytes written so far.
    pub fn as_slice(&self) -> &[u8] {
        &self.buf
    }

    /// Consumes the writer and returns its bytes.
    pub fn into_bytes(self) -> Vec<u8> {
        self.buf
    }

    /// Writes a 32-bit signed integer.
    pub fn write_int(&mut self, value: i32) {
        self.buf.push(TAG_INT);
        self.buf.extend_from_slice(&value.to_le_bytes());
    }

    /// Writes a double.
    pub fn write_double(&mut self, value: f64) {
        self.buf.push(TAG_DOUBLE);
        self.buf.extend_from_slice(&value.to_le_bytes());
    }

    /// Writes a string with the tag and length width chosen by its byte length.
    pub fn write_str(&mut self, value: &str) {
        let bytes = value.as_bytes();
        let tag = string_tag_for_len(bytes.len());
        self.buf.push(tag);
        match tag {
            TAG_SHORT_STR => self.buf.push(bytes.len() as u8),
            TAG_MEDIUM_STR => self
                .buf
                .extend_from_slice(&(bytes.len() as u16).to_le_bytes()),
            _ => self
                .buf
                .extend_from_slice(&(bytes.len() as u32).to_le_bytes()),
        }
        self.buf.extend_from_slice(bytes);
    }

    /// Writes a position.
    pub fn write_position(&mut self, point: Point3) {
        self.buf.push(TAG_POSITION);
        self.buf.extend_from_slice(&point.x.to_le_bytes());
        self.buf.extend_from_slice(&point.y.to_le_bytes());
        self.buf.extend_from_slice(&point.z.to_le_bytes());
    }

    /// Writes an entity pointer.
    pub fn write_entity_ptr(&mut self, index: u32) {
        self.buf.push(TAG_ENTITY_PTR);
        self.buf.extend_from_slice(&index.to_le_bytes());
    }

    /// Writes an identifier or sub-identifier token (at most 255 bytes).
    pub fn write_token(&mut self, tag: u8, value: &str) {
        let bytes = &value.as_bytes()[..value.len().min(255)];
        self.buf.push(tag);
        self.buf.push(bytes.len() as u8);
        self.buf.extend_from_slice(bytes);
    }

    /// Writes one preserved item.
    pub fn write_item(&mut self, item: &TagItem) {
        match item {
            TagItem::Int(v) => self.write_int(*v),
            TagItem::Double(v) => self.write_double(*v),
            TagItem::Str(s) => self.write_str(s),
            TagItem::EntityPtr(p) => self.write_entity_ptr(*p),
            TagItem::Token(tag, s) => self.write_token(*tag, s),
            TagItem::Position(p) => self.write_position(*p),
        }
    }

    /// Writes the end-of-record byte.
    pub fn end(&mut self) {
        self.buf.push(TAG_END);
    }
}

/// A reader for the binary item encoding. Strings are accepted in all three length forms.
#[derive(Clone, Debug)]
pub struct TagReader<'a> {
    buf: &'a [u8],
    pos: usize,
}

impl<'a> TagReader<'a> {
    /// A reader over `bytes`.
    pub fn new(bytes: &'a [u8]) -> Self {
        Self { buf: bytes, pos: 0 }
    }

    /// The bytes consumed so far.
    pub fn position(&self) -> usize {
        self.pos
    }

    /// The bytes not yet consumed.
    pub fn remaining(&self) -> usize {
        self.buf.len() - self.pos
    }

    /// The next tag byte without consuming it.
    pub fn peek_tag(&self) -> Option<u8> {
        self.buf.get(self.pos).copied()
    }

    fn take(&mut self, n: usize) -> Result<&'a [u8], TagError> {
        let end = self.pos.checked_add(n).ok_or(TagError::Truncated)?;
        if end > self.buf.len() {
            return Err(TagError::Truncated);
        }
        let slice = &self.buf[self.pos..end];
        self.pos = end;
        Ok(slice)
    }

    fn take_array<const N: usize>(&mut self) -> Result<[u8; N], TagError> {
        let mut out = [0u8; N];
        out.copy_from_slice(self.take(N)?);
        Ok(out)
    }

    fn expect_tag(&mut self, expected: u8) -> Result<(), TagError> {
        let got = self.peek_tag().ok_or(TagError::Truncated)?;
        if got != expected {
            return Err(TagError::UnexpectedTag { expected, got });
        }
        self.pos += 1;
        Ok(())
    }

    /// Reads a 32-bit signed integer.
    pub fn read_int(&mut self) -> Result<i32, TagError> {
        self.expect_tag(TAG_INT)?;
        Ok(i32::from_le_bytes(self.take_array()?))
    }

    /// Reads a double.
    pub fn read_double(&mut self) -> Result<f64, TagError> {
        self.expect_tag(TAG_DOUBLE)?;
        Ok(f64::from_le_bytes(self.take_array()?))
    }

    /// Reads a string in any of the three length forms.
    pub fn read_str(&mut self) -> Result<String, TagError> {
        let tag = self.peek_tag().ok_or(TagError::Truncated)?;
        let len = match tag {
            TAG_SHORT_STR => {
                self.pos += 1;
                self.take(1)?[0] as usize
            }
            TAG_MEDIUM_STR => {
                self.pos += 1;
                u16::from_le_bytes(self.take_array()?) as usize
            }
            TAG_LONG_STR => {
                self.pos += 1;
                u32::from_le_bytes(self.take_array()?) as usize
            }
            got => {
                return Err(TagError::UnexpectedTag {
                    expected: TAG_SHORT_STR,
                    got,
                });
            }
        };
        let bytes = self.take(len)?;
        String::from_utf8(bytes.to_vec()).map_err(|_| TagError::InvalidUtf8)
    }

    /// Reads a position.
    pub fn read_position(&mut self) -> Result<Point3, TagError> {
        self.expect_tag(TAG_POSITION)?;
        let x = f64::from_le_bytes(self.take_array()?);
        let y = f64::from_le_bytes(self.take_array()?);
        let z = f64::from_le_bytes(self.take_array()?);
        Ok(Point3 { x, y, z })
    }

    /// Reads an entity pointer.
    pub fn read_entity_ptr(&mut self) -> Result<u32, TagError> {
        self.expect_tag(TAG_ENTITY_PTR)?;
        Ok(u32::from_le_bytes(self.take_array()?))
    }

    /// Reads an identifier or sub-identifier token with the given tag byte.
    pub fn read_token(&mut self, tag: u8) -> Result<String, TagError> {
        self.expect_tag(tag)?;
        let len = self.take(1)?[0] as usize;
        let bytes = self.take(len)?;
        String::from_utf8(bytes.to_vec()).map_err(|_| TagError::InvalidUtf8)
    }

    /// Reads whatever item comes next.
    pub fn read_item(&mut self) -> Result<TagItem, TagError> {
        match self.peek_tag().ok_or(TagError::Truncated)? {
            TAG_INT => self.read_int().map(TagItem::Int),
            TAG_DOUBLE => self.read_double().map(TagItem::Double),
            TAG_SHORT_STR | TAG_MEDIUM_STR | TAG_LONG_STR => self.read_str().map(TagItem::Str),
            TAG_ENTITY_PTR => self.read_entity_ptr().map(TagItem::EntityPtr),
            tag @ (TAG_ID | TAG_SUB_ID) => self.read_token(tag).map(|s| TagItem::Token(tag, s)),
            TAG_POSITION => self.read_position().map(TagItem::Position),
            other => Err(TagError::UnknownTag(other)),
        }
    }

    /// Reads every item up to the end-of-record byte and consumes that byte.
    pub fn read_items_to_end(&mut self) -> Result<Vec<TagItem>, TagError> {
        let mut items = Vec::new();
        loop {
            match self.peek_tag() {
                None => return Err(TagError::MissingEnd),
                Some(TAG_END) => {
                    self.pos += 1;
                    return Ok(items);
                }
                Some(_) => items.push(self.read_item()?),
            }
        }
    }
}

// ---------------------------------------------------------------------------
// Feature-face payloads
// ---------------------------------------------------------------------------

/// The plain feature-face payload: which feature made the face and in what role.
///
/// Save always writes the current payload version, whatever version was loaded, and writes
/// the operation type before the face tag type.
#[derive(Clone, Debug, PartialEq)]
pub struct FeatureData {
    /// The payload version as loaded (writing ignores it).
    pub version: i32,
    /// Integer id of the creating feature; −1 when none.
    pub feature_id: i32,
    /// [`crate::enums::FeatureType`] code; 0 by default.
    pub feature_type: i32,
    /// [`crate::enums::FeatureFaceTagType`] code; 0 (general) by default.
    pub face_tag_type: i32,
    /// [`crate::enums::OperationType`] code; 6 (unspecified) by default.
    pub operation_type: i32,
}

impl Default for FeatureData {
    fn default() -> Self {
        Self {
            version: FEATURE_PAYLOAD_VERSION,
            feature_id: -1,
            feature_type: 0,
            face_tag_type: 0,
            operation_type: crate::enums::OperationType::Unspecified.code(),
        }
    }
}

impl FeatureData {
    /// A payload with the given values and the current version.
    pub fn new(
        feature_id: i32,
        feature_type: i32,
        face_tag_type: i32,
        operation_type: i32,
    ) -> Self {
        Self {
            version: FEATURE_PAYLOAD_VERSION,
            feature_id,
            feature_type,
            face_tag_type,
            operation_type,
        }
    }

    /// Whether the face is a lateral face (extrude, revolve or sweep side).
    pub fn is_lateral_face(&self) -> bool {
        crate::enums::FeatureFaceTagType::is_lateral_code(self.face_tag_type)
    }

    /// Writes the current payload version, the feature id, the feature type, the operation
    /// type and the face tag type.
    pub fn save(&self, writer: &mut TagWriter) {
        writer.write_int(FEATURE_PAYLOAD_VERSION);
        writer.write_int(self.feature_id);
        writer.write_int(self.feature_type);
        writer.write_int(self.operation_type);
        writer.write_int(self.face_tag_type);
    }

    /// Reads the payload. With an outer version below 2 there is no version item and the
    /// payload version is taken as 1; otherwise the version comes first.
    pub fn restore(
        &mut self,
        reader: &mut TagReader<'_>,
        outer_version: i32,
    ) -> Result<(), TagError> {
        self.version = if outer_version < 2 {
            1
        } else {
            reader.read_int()?
        };
        self.feature_id = reader.read_int()?;
        self.feature_type = reader.read_int()?;
        self.operation_type = reader.read_int()?;
        self.face_tag_type = reader.read_int()?;
        Ok(())
    }
}

/// The whole-feature thread payload, written by the thread feature when it tags its faces.
#[derive(Clone, Debug, PartialEq)]
pub struct ThreadFeatureData {
    /// The plain feature-face part (thread feature type; cosmetic or modeled thread face).
    pub base: FeatureData,
    /// Thread start point on the face's axis line.
    pub start_point: Point3,
    /// Thread end point: the start plus the thread length along the thread direction, not
    /// clipped to the face.
    pub end_point: Point3,
    /// Thread end point clipped to the face extent (equal to `end_point` when it fits).
    pub clipped_end_point: Point3,
    /// The thread runs the full length of the face.
    pub full_length: bool,
    /// The thread is external (false: internal).
    pub external: bool,
    /// Major diameter.
    pub major_diameter: f64,
    /// Pitch diameter.
    pub pitch_diameter: f64,
    /// Minor diameter.
    pub minor_diameter: f64,
    /// Taper angle (payload version 3 and later, as are the other taper values).
    pub taper_angle: f64,
    /// Tap drill diameter of a tapered thread.
    pub taper_tap_drill_diameter: f64,
    /// Useful thread length of a tapered thread.
    pub taper_useful_length: f64,
    /// Internal diameter at wrench make-up of a tapered thread.
    pub taper_wrench_makeup_diameter: f64,
    /// Thread height of a tapered thread.
    pub taper_thread_height: f64,
}

impl Default for ThreadFeatureData {
    fn default() -> Self {
        Self {
            base: FeatureData::default(),
            start_point: Point3::ORIGIN,
            end_point: Point3::ORIGIN,
            clipped_end_point: Point3::ORIGIN,
            full_length: true,
            external: true,
            major_diameter: 0.0,
            pitch_diameter: 0.0,
            minor_diameter: 0.0,
            taper_angle: 0.0,
            taper_tap_drill_diameter: 0.0,
            taper_useful_length: 0.0,
            taper_wrench_makeup_diameter: 0.0,
            taper_thread_height: 0.0,
        }
    }
}

impl ThreadFeatureData {
    /// Writes the plain part, the three points, the full-length then the external flag (as
    /// int 1/0), then the eight doubles.
    pub fn save(&self, writer: &mut TagWriter) {
        self.base.save(writer);
        writer.write_position(self.start_point);
        writer.write_position(self.end_point);
        writer.write_position(self.clipped_end_point);
        writer.write_int(i32::from(self.full_length));
        writer.write_int(i32::from(self.external));
        for value in self.doubles() {
            writer.write_double(value);
        }
    }

    fn doubles(&self) -> [f64; 8] {
        [
            self.major_diameter,
            self.pitch_diameter,
            self.minor_diameter,
            self.taper_angle,
            self.taper_tap_drill_diameter,
            self.taper_useful_length,
            self.taper_wrench_makeup_diameter,
            self.taper_thread_height,
        ]
    }

    /// Reads the same items. A flag is true only when its stored integer is exactly 1. The
    /// five taper values are present only from payload version 3.
    pub fn restore(
        &mut self,
        reader: &mut TagReader<'_>,
        outer_version: i32,
    ) -> Result<(), TagError> {
        self.base.restore(reader, outer_version)?;
        self.start_point = reader.read_position()?;
        self.end_point = reader.read_position()?;
        self.clipped_end_point = reader.read_position()?;
        self.full_length = reader.read_int()? == 1;
        self.external = reader.read_int()? == 1;
        self.major_diameter = reader.read_double()?;
        self.pitch_diameter = reader.read_double()?;
        self.minor_diameter = reader.read_double()?;
        if self.base.version >= 3 {
            self.taper_angle = reader.read_double()?;
            self.taper_tap_drill_diameter = reader.read_double()?;
            self.taper_useful_length = reader.read_double()?;
            self.taper_wrench_makeup_diameter = reader.read_double()?;
            self.taper_thread_height = reader.read_double()?;
        }
        Ok(())
    }
}

/// The per-face thread payload.
#[derive(Clone, Debug, PartialEq)]
pub struct ThreadFaceData {
    /// The plain feature-face part.
    pub base: FeatureData,
    /// Thread bottom point.
    pub bottom_point: Point3,
    /// Thread end point.
    pub end_point: Point3,
    /// The point the thread is offset from (payload version 3 and later).
    pub start_offset_point: Point3,
    /// Nonzero when the thread offset is measured locally on the face (payload version 3
    /// and later).
    pub local_offset_flag: i32,
}

impl Default for ThreadFaceData {
    fn default() -> Self {
        Self {
            base: FeatureData::default(),
            bottom_point: Point3::ORIGIN,
            end_point: Point3::ORIGIN,
            start_offset_point: Point3::ORIGIN,
            local_offset_flag: 0,
        }
    }
}

impl ThreadFaceData {
    /// Writes the plain part, the bottom, end and offset-start points, then the local-offset
    /// integer.
    pub fn save(&self, writer: &mut TagWriter) {
        self.base.save(writer);
        writer.write_position(self.bottom_point);
        writer.write_position(self.end_point);
        writer.write_position(self.start_offset_point);
        writer.write_int(self.local_offset_flag);
    }

    /// Reads the bottom and end points. Below payload version 3 it stops there and upgrades
    /// the version to the current one; otherwise it also reads the offset start and the
    /// local-offset integer.
    pub fn restore(
        &mut self,
        reader: &mut TagReader<'_>,
        outer_version: i32,
    ) -> Result<(), TagError> {
        self.base.restore(reader, outer_version)?;
        self.bottom_point = reader.read_position()?;
        self.end_point = reader.read_position()?;
        if self.base.version < 3 {
            self.base.version = THREAD_FACE_PAYLOAD_VERSION;
            return Ok(());
        }
        self.start_offset_point = reader.read_position()?;
        self.local_offset_flag = reader.read_int()?;
        Ok(())
    }
}

/// The user-defined feature payload: an optional user name.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct UserDefinedData {
    /// The stored user name.
    pub user_name: Option<String>,
}

impl UserDefinedData {
    /// Stores the name only when it is non-empty; an empty name leaves the field as it was.
    pub fn set_user_name(&mut self, name: &str) {
        if !name.is_empty() {
            self.user_name = Some(name.to_string());
        }
    }

    /// Writes int 1 and the name when one is present, int 0 alone otherwise.
    pub fn save(&self, writer: &mut TagWriter) {
        match &self.user_name {
            Some(name) => {
                writer.write_int(1);
                writer.write_str(name);
            }
            None => writer.write_int(0),
        }
    }

    /// Reads the flag: any nonzero flag is followed by a string that replaces the stored
    /// name; a zero flag reads nothing and leaves the stored name unchanged.
    pub fn restore(&mut self, reader: &mut TagReader<'_>) -> Result<(), TagError> {
        if reader.read_int()? != 0 {
            self.user_name = Some(reader.read_str()?);
        }
        Ok(())
    }
}

/// The payload of a feature-face tag.
#[derive(Clone, Debug, PartialEq)]
pub enum FeaturePayload {
    /// Plain feature-face data.
    Feature(FeatureData),
    /// Whole-feature thread data.
    ThreadFeature(ThreadFeatureData),
    /// Per-face thread data.
    ThreadFace(ThreadFaceData),
    /// User-defined feature data.
    UserDefined(UserDefinedData),
}

impl FeaturePayload {
    /// The payload type name written into the record.
    pub fn type_name(&self) -> &'static str {
        match self {
            Self::Feature(_) => PAYLOAD_FEATURE_DATA,
            Self::ThreadFeature(_) => PAYLOAD_THREAD_FEATURE_DATA,
            Self::ThreadFace(_) => PAYLOAD_THREAD_FACE_DATA,
            Self::UserDefined(_) => PAYLOAD_USER_DEFINED_DATA,
        }
    }

    /// An empty payload of the named type, or `None` for an unknown name.
    pub fn empty_of_type(type_name: &str) -> Option<Self> {
        Some(match type_name {
            PAYLOAD_FEATURE_DATA => Self::Feature(FeatureData::default()),
            PAYLOAD_THREAD_FEATURE_DATA => Self::ThreadFeature(ThreadFeatureData::default()),
            PAYLOAD_THREAD_FACE_DATA => Self::ThreadFace(ThreadFaceData::default()),
            PAYLOAD_USER_DEFINED_DATA => Self::UserDefined(UserDefinedData::default()),
            _ => return None,
        })
    }

    /// Writes the payload's own stream.
    pub fn save(&self, writer: &mut TagWriter) {
        match self {
            Self::Feature(d) => d.save(writer),
            Self::ThreadFeature(d) => d.save(writer),
            Self::ThreadFace(d) => d.save(writer),
            Self::UserDefined(d) => d.save(writer),
        }
    }

    /// Reads the payload's own stream, steered by the outer version.
    pub fn restore(
        &mut self,
        reader: &mut TagReader<'_>,
        outer_version: i32,
    ) -> Result<(), TagError> {
        match self {
            Self::Feature(d) => d.restore(reader, outer_version),
            Self::ThreadFeature(d) => d.restore(reader, outer_version),
            Self::ThreadFace(d) => d.restore(reader, outer_version),
            Self::UserDefined(d) => d.restore(reader),
        }
    }
}

/// The feature-face tag definition: a version and one payload.
#[derive(Clone, Debug, PartialEq)]
pub struct FeatureAttribDef {
    /// The definition version; the current version after construction or restore.
    pub version: i32,
    /// The payload.
    pub payload: FeaturePayload,
}

impl FeatureAttribDef {
    /// A definition at the current version holding `payload`.
    pub fn new(payload: FeaturePayload) -> Self {
        Self {
            version: FEATURE_ATTRIB_DEF_VERSION,
            payload,
        }
    }

    /// Writes the definition version, the payload type name, then the payload.
    pub fn save(&self, writer: &mut TagWriter) {
        writer.write_int(self.version);
        writer.write_str(self.payload.type_name());
        self.payload.save(writer);
    }

    /// Reads the stored definition version, the payload type name and the payload, then
    /// resets the version to the current one so the definition is written back in the
    /// current layout. The payload layout is chosen by the outer version, not by the stored
    /// definition version. An unknown payload type name rejects the record.
    pub fn restore(reader: &mut TagReader<'_>, outer_version: i32) -> Result<Self, TagError> {
        let _stored_version = reader.read_int()?;
        let type_name = reader.read_str()?;
        let mut payload =
            FeaturePayload::empty_of_type(&type_name).ok_or(TagError::UnknownPayload(type_name))?;
        payload.restore(reader, outer_version)?;
        Ok(Self::new(payload))
    }
}

// ---------------------------------------------------------------------------
// Pattern tags
// ---------------------------------------------------------------------------

/// One pattern entry of a pattern tag.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct PatternEntry {
    /// The pattern id.
    pub pattern_id: i32,
    /// The face association id.
    pub face_association_id: i32,
    /// The occurrence ids; may hold duplicates after a load.
    pub occurrence_ids: Vec<i32>,
}

impl PatternEntry {
    /// The first occurrence id; `None` for an empty list.
    pub fn occurrence_id(&self) -> Option<i32> {
        self.occurrence_ids.first().copied()
    }

    /// Replaces the whole list with the single id.
    pub fn set_occurrence_id(&mut self, id: i32) {
        self.occurrence_ids.clear();
        self.occurrence_ids.push(id);
    }

    /// Appends the id only when it is not already present.
    pub fn merge_occurrence_id(&mut self, id: i32) {
        if !self.occurrence_ids.contains(&id) {
            self.occurrence_ids.push(id);
        }
    }

    /// Whether the id is in the list.
    pub fn contains(&self, id: i32) -> bool {
        self.occurrence_ids.contains(&id)
    }

    /// Whether the list has more than one entry.
    pub fn multi_occurrences(&self) -> bool {
        self.occurrence_ids.len() > 1
    }

    /// Writes the pattern id, the face association id, the count, then each occurrence id.
    pub fn save(&self, writer: &mut TagWriter) {
        writer.write_int(self.pattern_id);
        writer.write_int(self.face_association_id);
        writer.write_int(self.occurrence_ids.len() as i32);
        for id in &self.occurrence_ids {
            writer.write_int(*id);
        }
    }

    /// Reads the same items, keeping the ids in stream order with duplicates. A count of
    /// zero or below reads no ids.
    pub fn restore(reader: &mut TagReader<'_>) -> Result<Self, TagError> {
        let pattern_id = reader.read_int()?;
        let face_association_id = reader.read_int()?;
        let count = reader.read_int()?;
        let mut occurrence_ids = Vec::new();
        for _ in 0..count.max(0) {
            occurrence_ids.push(reader.read_int()?);
        }
        Ok(Self {
            pattern_id,
            face_association_id,
            occurrence_ids,
        })
    }
}

/// The pattern tag definition: a version, a pattern type and entries keyed by pattern id.
///
/// Unlike the feature-face tag, restore keeps the version it read; that version is the one
/// written back.
#[derive(Clone, Debug, PartialEq)]
pub struct PatternAttribDef {
    /// The version.
    pub version: i32,
    /// The [`crate::enums::PatternType`] code; −1 until set.
    pub pattern_type: i32,
    entries: Vec<PatternEntry>,
}

impl PatternAttribDef {
    /// An empty definition with the given version and pattern type −1.
    pub fn new(version: i32) -> Self {
        Self {
            version,
            pattern_type: -1,
            entries: Vec::new(),
        }
    }

    /// The entries in ascending pattern-id order.
    pub fn entries(&self) -> &[PatternEntry] {
        &self.entries
    }

    /// Whether any entry exists.
    pub fn has_pattern_data(&self) -> bool {
        !self.entries.is_empty()
    }

    /// The entry for a pattern id.
    pub fn entry(&self, pattern_id: i32) -> Option<&PatternEntry> {
        self.entries.iter().find(|e| e.pattern_id == pattern_id)
    }

    /// The mutable entry for a pattern id.
    pub fn entry_mut(&mut self, pattern_id: i32) -> Option<&mut PatternEntry> {
        self.entries.iter_mut().find(|e| e.pattern_id == pattern_id)
    }

    /// The face association id of a pattern id's entry.
    pub fn face_association_id(&self, pattern_id: i32) -> Option<i32> {
        self.entry(pattern_id).map(|e| e.face_association_id)
    }

    /// Inserts an entry when its pattern id is not yet present; returns whether it was
    /// inserted (an existing entry wins).
    pub fn insert_if_absent(&mut self, entry: PatternEntry) -> bool {
        match self
            .entries
            .binary_search_by_key(&entry.pattern_id, |e| e.pattern_id)
        {
            Ok(_) => false,
            Err(at) => {
                self.entries.insert(at, entry);
                true
            }
        }
    }

    /// Removes the entry of a pattern id; returns whether one was removed.
    pub fn remove_entry(&mut self, pattern_id: i32) -> bool {
        let before = self.entries.len();
        self.entries.retain(|e| e.pattern_id != pattern_id);
        self.entries.len() != before
    }

    /// Writes the version, the pattern type, the entry count, then each entry in ascending
    /// pattern-id order.
    pub fn save(&self, writer: &mut TagWriter) {
        writer.write_int(self.version);
        writer.write_int(self.pattern_type);
        writer.write_int(self.entries.len() as i32);
        for entry in &self.entries {
            entry.save(writer);
        }
    }

    /// Reads the version, the pattern type and the entries. A later entry whose pattern id
    /// is already present is dropped: the first one wins.
    pub fn restore(reader: &mut TagReader<'_>) -> Result<Self, TagError> {
        let mut def = Self::new(reader.read_int()?);
        def.pattern_type = reader.read_int()?;
        let count = reader.read_int()?;
        for _ in 0..count.max(0) {
            def.insert_if_absent(PatternEntry::restore(reader)?);
        }
        Ok(def)
    }
}

// ---------------------------------------------------------------------------
// Material tags
// ---------------------------------------------------------------------------

/// The face material tag: the GUID of the material a face carries.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct MaterialAttribDef {
    /// The material GUID; `None` when cleared.
    pub guid: Option<String>,
}

impl MaterialAttribDef {
    /// A tag holding `guid`.
    pub fn new(guid: &str) -> Self {
        Self {
            guid: Some(guid.to_string()),
        }
    }

    /// Writes the GUID as one string. A cleared GUID cannot be written: saving fails.
    pub fn save(&self, writer: &mut TagWriter) -> Result<(), TagError> {
        let guid = self.guid.as_deref().ok_or(TagError::MissingString)?;
        writer.write_str(guid);
        Ok(())
    }

    /// Reads one string; an empty string is kept as an empty GUID, not cleared.
    pub fn restore(reader: &mut TagReader<'_>) -> Result<Self, TagError> {
        Ok(Self {
            guid: Some(reader.read_str()?),
        })
    }
}

// ---------------------------------------------------------------------------
// Naming tags
// ---------------------------------------------------------------------------

/// One naming entry of a naming tag.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct TagData {
    /// The name string.
    pub primary_id: String,
    /// The secondary id.
    pub secondary_id: i32,
    /// The ids of the operations that touched the entity.
    pub operation_ids: Vec<i32>,
    /// The approach id.
    pub approach_id: i32,
}

/// Converts the version-1 double form of a primary id to its integer: truncation toward
/// zero; values from 2⁶³ up to 2⁶⁴ wrap into the negative range as an unsigned 64-bit value
/// read as signed would. Non-finite values and larger magnitudes give 0.
pub fn double_to_primary_id(value: f64) -> i64 {
    const TWO_POW_63: f64 = 9_223_372_036_854_775_808.0;
    if !value.is_finite() {
        return 0;
    }
    let t = value.trunc();
    if (TWO_POW_63..TWO_POW_63 * 2.0).contains(&t) {
        ((t - TWO_POW_63) as i64).wrapping_add(i64::MIN)
    } else if (-TWO_POW_63..TWO_POW_63).contains(&t) {
        t as i64
    } else {
        0
    }
}

impl TagData {
    /// Writes the primary id length, the primary id, the secondary id, the operation-id
    /// count and ids, then the approach id.
    pub fn save(&self, writer: &mut TagWriter) {
        writer.write_int(self.primary_id.len() as i32);
        writer.write_str(&self.primary_id);
        writer.write_int(self.secondary_id);
        writer.write_int(self.operation_ids.len() as i32);
        for id in &self.operation_ids {
            writer.write_int(*id);
        }
        writer.write_int(self.approach_id);
    }

    /// Reads one entry, steered by the outer version:
    ///
    /// - outer version exactly 1: the primary id is a double, turned into decimal text by
    ///   [`double_to_primary_id`], and one extra integer after the operation ids is read and
    ///   dropped;
    /// - otherwise: a length and a string, of which only the first *length* bytes are kept;
    /// - the approach id is present only for outer versions above 2.
    pub fn restore(reader: &mut TagReader<'_>, outer_version: i32) -> Result<Self, TagError> {
        let mut tag = Self::default();
        if outer_version == 1 {
            tag.primary_id = double_to_primary_id(reader.read_double()?).to_string();
        } else {
            let len = reader.read_int()?.max(0) as usize;
            let mut full = reader.read_str()?;
            if len < full.len() {
                let mut cut = len;
                while !full.is_char_boundary(cut) {
                    cut -= 1;
                }
                full.truncate(cut);
            }
            tag.primary_id = full;
        }
        tag.secondary_id = reader.read_int()?;
        let count = reader.read_int()?;
        for _ in 0..count.max(0) {
            tag.operation_ids.push(reader.read_int()?);
        }
        if outer_version == 1 {
            reader.read_int()?;
        } else if outer_version > 2 {
            tag.approach_id = reader.read_int()?;
        }
        Ok(tag)
    }

    /// Writes the entry in the tracking-recipe form (not used in body files): the primary id
    /// as a length and that many raw bytes, the secondary id, the operation-id count and the
    /// ids as one raw block, then the approach id when the recipe version is above 2. Raw
    /// blocks are little-endian.
    pub fn save_recipe(&self, out: &mut Vec<u8>, recipe_version: i32) {
        out.extend_from_slice(&(self.primary_id.len() as i32).to_le_bytes());
        out.extend_from_slice(self.primary_id.as_bytes());
        out.extend_from_slice(&self.secondary_id.to_le_bytes());
        out.extend_from_slice(&(self.operation_ids.len() as i32).to_le_bytes());
        for id in &self.operation_ids {
            out.extend_from_slice(&id.to_le_bytes());
        }
        if recipe_version > 2 {
            out.extend_from_slice(&self.approach_id.to_le_bytes());
        }
    }

    /// Reads the tracking-recipe form; a primary id length of zero or below gives an empty
    /// id. Returns the entry and the bytes consumed.
    pub fn restore_recipe(bytes: &[u8], recipe_version: i32) -> Result<(Self, usize), TagError> {
        let mut pos = 0usize;
        let int = |pos: &mut usize| -> Result<i32, TagError> {
            let b = bytes.get(*pos..*pos + 4).ok_or(TagError::Truncated)?;
            *pos += 4;
            Ok(i32::from_le_bytes([b[0], b[1], b[2], b[3]]))
        };
        let len = int(&mut pos)?.max(0) as usize;
        let raw = bytes.get(pos..pos + len).ok_or(TagError::Truncated)?;
        pos += len;
        let primary_id = String::from_utf8(raw.to_vec()).map_err(|_| TagError::InvalidUtf8)?;
        let secondary_id = int(&mut pos)?;
        let count = int(&mut pos)?.max(0);
        let mut operation_ids = Vec::new();
        for _ in 0..count {
            operation_ids.push(int(&mut pos)?);
        }
        let approach_id = if recipe_version > 2 {
            int(&mut pos)?
        } else {
            0
        };
        Ok((
            Self {
                primary_id,
                secondary_id,
                operation_ids,
                approach_id,
            },
            pos,
        ))
    }
}

/// The persistent-naming tag, by far the most common attribute in bodies.
///
/// Its stream is the base part (the version field, the base tag id and the shared string)
/// followed by the naming entries.
#[derive(Clone, Debug, PartialEq)]
pub struct GenericTagAttribDef {
    /// The version field; the current version after construction or restore.
    pub version: i32,
    /// The base tag id; −1 by default.
    pub base_tag_id: i32,
    /// The shared string; `None` until set or generated.
    pub shared_string: Option<String>,
    /// The naming entries.
    pub tag_info: Vec<TagData>,
}

impl Default for GenericTagAttribDef {
    fn default() -> Self {
        Self {
            version: GENERIC_TAG_ATTRIB_DEF_VERSION,
            base_tag_id: -1,
            shared_string: None,
            tag_info: Vec::new(),
        }
    }
}

impl GenericTagAttribDef {
    /// Sets the shared string to [`GENERIC_TAG_SHARED_STRING`] when it is missing or empty;
    /// an existing shared string is kept.
    pub fn generate_shared_string(&mut self) {
        if self.shared_string.as_deref().is_none_or(str::is_empty) {
            self.shared_string = Some(GENERIC_TAG_SHARED_STRING.to_string());
        }
    }

    /// The shared string a save writes: the definition generates its own before saving, so
    /// a missing or empty one is written as [`GENERIC_TAG_SHARED_STRING`].
    pub fn shared_string_for_save(&self) -> &str {
        match self.shared_string.as_deref() {
            Some(s) if !s.is_empty() => s,
            _ => GENERIC_TAG_SHARED_STRING,
        }
    }

    /// Writes the version, the base tag id, the shared string, the entry count, then each
    /// entry.
    pub fn save(&self, writer: &mut TagWriter) {
        writer.write_int(self.version);
        writer.write_int(self.base_tag_id);
        writer.write_str(self.shared_string_for_save());
        writer.write_int(self.tag_info.len() as i32);
        for tag in &self.tag_info {
            tag.save(writer);
        }
    }

    /// Reads the base part and the entries, keeping the shared string exactly as stored
    /// (including the base literal [`TAG_BASE_SHARED_STRING`]), then sets the version to the
    /// current one.
    pub fn restore(reader: &mut TagReader<'_>, outer_version: i32) -> Result<Self, TagError> {
        let _stored_version = reader.read_int()?;
        let base_tag_id = reader.read_int()?;
        let shared_string = Some(reader.read_str()?);
        let count = reader.read_int()?;
        let mut tag_info = Vec::new();
        for _ in 0..count.max(0) {
            tag_info.push(TagData::restore(reader, outer_version)?);
        }
        Ok(Self {
            version: GENERIC_TAG_ATTRIB_DEF_VERSION,
            base_tag_id,
            shared_string,
            tag_info,
        })
    }
}

// ---------------------------------------------------------------------------
// Record framing
// ---------------------------------------------------------------------------

/// The custom part of one custom-attribute record.
#[derive(Clone, Debug, PartialEq)]
pub enum CustomAttribute {
    /// A feature-face tag.
    Feature(FeatureAttribDef),
    /// A pattern tag.
    Pattern(PatternAttribDef),
    /// A face material tag.
    Material(MaterialAttribDef),
    /// A persistent-naming tag.
    GenericTag(GenericTagAttribDef),
    /// An attribute whose type name has no reader here. Everything after the name (the
    /// outer version and the payload) is kept item by item and written back unchanged, so
    /// such records survive a load and save.
    Unregistered {
        /// The definition type name.
        name: String,
        /// The items between the name and the end-of-record byte.
        items: Vec<TagItem>,
    },
    /// A record written without a definition name (an integer 0 in place of the name);
    /// its remaining items are kept as for an unregistered attribute.
    Unnamed {
        /// The items between the 0 and the end-of-record byte.
        items: Vec<TagItem>,
    },
}

impl CustomAttribute {
    /// The definition type name, if the record has one.
    pub fn type_name(&self) -> Option<&str> {
        match self {
            Self::Feature(_) => Some(FEATURE_ATTRIB_DEF),
            Self::Pattern(_) => Some(PATTERN_ATTRIB_DEF),
            Self::Material(_) => Some(MATERIAL_ATTRIB_DEF),
            Self::GenericTag(_) => Some(GENERIC_TAG_ATTRIB_DEF),
            Self::Unregistered { name, .. } => Some(name),
            Self::Unnamed { .. } => None,
        }
    }

    /// The outer version written after the name: the definition's own version (1 for the
    /// material tag, which has none). `None` for preserved records, whose items carry it.
    pub fn outer_version(&self) -> Option<i32> {
        match self {
            Self::Feature(d) => Some(d.version),
            Self::Pattern(d) => Some(d.version),
            Self::Material(_) => Some(MATERIAL_OUTER_VERSION),
            Self::GenericTag(d) => Some(d.version),
            Self::Unregistered { .. } | Self::Unnamed { .. } => None,
        }
    }

    /// Writes the custom part: name, outer version, the definition stream, end-of-record.
    pub fn write(&self, writer: &mut TagWriter) -> Result<(), TagError> {
        let mut body = TagWriter::new();
        match self {
            Self::Unnamed { items } => {
                body.write_int(0);
                items.iter().for_each(|i| body.write_item(i));
            }
            Self::Unregistered { name, items } => {
                body.write_str(name);
                items.iter().for_each(|i| body.write_item(i));
            }
            registered => {
                body.write_str(registered.type_name().unwrap_or_default());
                body.write_int(registered.outer_version().unwrap_or_default());
                match registered {
                    Self::Feature(d) => d.save(&mut body),
                    Self::Pattern(d) => d.save(&mut body),
                    Self::Material(d) => d.save(&mut body)?,
                    Self::GenericTag(d) => d.save(&mut body),
                    Self::Unregistered { .. } | Self::Unnamed { .. } => {}
                }
            }
        }
        body.end();
        writer.buf.extend_from_slice(body.as_slice());
        Ok(())
    }

    /// The custom part as bytes.
    pub fn to_bytes(&self) -> Result<Vec<u8>, TagError> {
        let mut writer = TagWriter::new();
        self.write(&mut writer)?;
        Ok(writer.into_bytes())
    }

    /// Reads one custom part up to and including its end-of-record byte. Items a registered
    /// reader leaves unread before the end byte are read and dropped.
    pub fn read(reader: &mut TagReader<'_>) -> Result<Self, TagError> {
        if reader.peek_tag() == Some(TAG_INT) {
            reader.read_int()?;
            return Ok(Self::Unnamed {
                items: reader.read_items_to_end()?,
            });
        }
        let name = reader.read_str()?;
        let attribute = match name.as_str() {
            FEATURE_ATTRIB_DEF => {
                let outer = reader.read_int()?;
                Self::Feature(FeatureAttribDef::restore(reader, outer)?)
            }
            PATTERN_ATTRIB_DEF => {
                reader.read_int()?;
                Self::Pattern(PatternAttribDef::restore(reader)?)
            }
            MATERIAL_ATTRIB_DEF => {
                reader.read_int()?;
                Self::Material(MaterialAttribDef::restore(reader)?)
            }
            GENERIC_TAG_ATTRIB_DEF => {
                let outer = reader.read_int()?;
                Self::GenericTag(GenericTagAttribDef::restore(reader, outer)?)
            }
            _ => {
                return Ok(Self::Unregistered {
                    name,
                    items: reader.read_items_to_end()?,
                });
            }
        };
        reader.read_items_to_end()?;
        Ok(attribute)
    }

    /// Reads one custom part from bytes.
    pub fn from_bytes(bytes: &[u8]) -> Result<Self, TagError> {
        Self::read(&mut TagReader::new(bytes))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn ints(values: &[i32]) -> Vec<u8> {
        let mut w = TagWriter::new();
        values.iter().for_each(|v| w.write_int(*v));
        w.into_bytes()
    }

    #[test]
    fn string_tag_and_length_width_follow_the_byte_length() {
        for (len, tag, header) in [
            (0usize, TAG_SHORT_STR, 2usize),
            (254, TAG_SHORT_STR, 2),
            (255, TAG_MEDIUM_STR, 3),
            (32766, TAG_MEDIUM_STR, 3),
            (32767, TAG_LONG_STR, 5),
        ] {
            let mut w = TagWriter::new();
            let text = "g".repeat(len);
            w.write_str(&text);
            let bytes = w.into_bytes();
            assert_eq!(bytes[0], tag, "length {len}");
            assert_eq!(bytes.len(), header + len, "length {len}");
            assert_eq!(TagReader::new(&bytes).read_str().unwrap(), text);
        }
    }

    #[test]
    fn exact_bytes_of_the_basic_items() {
        let mut w = TagWriter::new();
        w.write_int(-2);
        w.write_str("ab");
        w.write_entity_ptr(ENTITY_PTR_NULL);
        w.end();
        assert_eq!(
            w.into_bytes(),
            vec![
                0x04, 0xfe, 0xff, 0xff, 0xff, 0x07, 2, b'a', b'b', 0x0c, 0xff, 0xff, 0xff, 0xff,
                0x11
            ]
        );
    }

    #[test]
    fn truncated_and_mistyped_items_are_errors() {
        let bytes = ints(&[7]);
        assert_eq!(
            TagReader::new(&bytes[..3]).read_int(),
            Err(TagError::Truncated)
        );
        assert_eq!(
            TagReader::new(&bytes).read_double(),
            Err(TagError::UnexpectedTag {
                expected: TAG_DOUBLE,
                got: TAG_INT
            })
        );
        assert_eq!(
            TagReader::new(&[0x42]).read_item(),
            Err(TagError::UnknownTag(0x42))
        );
    }

    fn thread_face_sample() -> CustomAttribute {
        CustomAttribute::Feature(FeatureAttribDef::new(FeaturePayload::ThreadFace(
            ThreadFaceData {
                base: FeatureData::new(303, 0x200000, 0x76d, 6),
                bottom_point: Point3::new(0.0, 0.0, 0.15),
                end_point: Point3::new(0.0, 0.0, -1.165),
                start_offset_point: Point3::ORIGIN,
                local_offset_flag: 0,
            },
        )))
    }

    #[test]
    fn feature_record_layout_writes_outer_then_inner_version() {
        let bytes = thread_face_sample().to_bytes().unwrap();
        let mut r = TagReader::new(&bytes);
        assert_eq!(r.read_str().unwrap(), FEATURE_ATTRIB_DEF);
        assert_eq!(r.read_int().unwrap(), 2);
        assert_eq!(r.read_int().unwrap(), 2);
        assert_eq!(r.read_str().unwrap(), PAYLOAD_THREAD_FACE_DATA);
        assert_eq!(r.read_int().unwrap(), 3);
        assert_eq!(r.read_int().unwrap(), 303);
        assert_eq!(r.read_int().unwrap(), 0x200000);
        // Operation type comes before face tag type.
        assert_eq!(r.read_int().unwrap(), 6);
        assert_eq!(r.read_int().unwrap(), 0x76d);
        assert_eq!(r.read_position().unwrap().z, 0.15);
        assert_eq!(r.read_position().unwrap().z, -1.165);
        r.read_position().unwrap();
        assert_eq!(r.read_int().unwrap(), 0);
        assert_eq!(r.peek_tag(), Some(TAG_END));
        assert_eq!(r.remaining(), 1);
    }

    #[test]
    fn records_round_trip_byte_for_byte() {
        let mut pattern = PatternAttribDef::new(5);
        pattern.pattern_type = 0x800;
        pattern.insert_if_absent(PatternEntry {
            pattern_id: 2,
            face_association_id: 7,
            occurrence_ids: vec![3, 3, 4],
        });
        let generic = GenericTagAttribDef {
            tag_info: vec![TagData {
                primary_id: "4".into(),
                secondary_id: 0,
                operation_ids: vec![313],
                approach_id: 0,
            }],
            ..Default::default()
        };
        let mut user = UserDefinedData::default();
        user.set_user_name("bracket");
        for attribute in [
            thread_face_sample(),
            CustomAttribute::Feature(FeatureAttribDef::new(FeaturePayload::ThreadFeature(
                ThreadFeatureData {
                    major_diameter: 0.6,
                    taper_angle: 0.03,
                    external: false,
                    ..Default::default()
                },
            ))),
            CustomAttribute::Feature(FeatureAttribDef::new(FeaturePayload::UserDefined(user))),
            CustomAttribute::Pattern(pattern),
            CustomAttribute::Material(MaterialAttribDef::new("PrismMaterial-018")),
            CustomAttribute::GenericTag(generic),
        ] {
            let bytes = attribute.to_bytes().unwrap();
            let back = CustomAttribute::from_bytes(&bytes).unwrap();
            assert_eq!(back.to_bytes().unwrap(), bytes);
        }
    }

    #[test]
    fn feature_payload_without_version_item_is_upgraded_on_rewrite() {
        // Outer version 1: no payload version item.
        let mut w = TagWriter::new();
        w.write_str(FEATURE_ATTRIB_DEF);
        w.write_int(1);
        w.write_int(1);
        w.write_str(PAYLOAD_FEATURE_DATA);
        w.write_raw_ints(&[12, 1, 1, 4]);
        w.end();
        let back = CustomAttribute::from_bytes(w.as_slice()).unwrap();
        let CustomAttribute::Feature(def) = &back else {
            panic!("not a feature tag")
        };
        assert_eq!(def.version, 2);
        let FeaturePayload::Feature(data) = &def.payload else {
            panic!("wrong payload")
        };
        assert_eq!(data.version, 1);
        assert_eq!(data.face_tag_type, 4);
        assert!(data.is_lateral_face());
        let rewritten = back.to_bytes().unwrap();
        let mut r = TagReader::new(&rewritten);
        r.read_str().unwrap();
        assert_eq!(r.read_int().unwrap(), 2);
        assert_eq!(r.read_int().unwrap(), 2);
        r.read_str().unwrap();
        assert_eq!(r.read_int().unwrap(), 3);
    }

    #[test]
    fn outer_version_not_inner_selects_the_payload_layout() {
        // Outer 2, inner 1: the payload version item is present.
        let mut w = TagWriter::new();
        w.write_str(FEATURE_ATTRIB_DEF);
        w.write_int(2);
        w.write_int(1);
        w.write_str(PAYLOAD_FEATURE_DATA);
        w.write_raw_ints(&[3, 9, 1, 2, 3]);
        w.end();
        let CustomAttribute::Feature(def) = CustomAttribute::from_bytes(w.as_slice()).unwrap()
        else {
            panic!()
        };
        let FeaturePayload::Feature(data) = def.payload else {
            panic!()
        };
        assert_eq!(
            (data.feature_id, data.operation_type, data.face_tag_type),
            (9, 2, 3)
        );
    }

    #[test]
    fn thread_face_below_version_3_stops_after_two_points() {
        let mut w = TagWriter::new();
        w.write_raw_ints(&[2, 303, 0x200000, 6, 0x76d]);
        w.write_position(Point3::new(0.0, 0.0, 0.15));
        w.write_position(Point3::new(0.0, 0.0, -1.165));
        let bytes = w.into_bytes();
        let mut d = ThreadFaceData::default();
        let mut r = TagReader::new(&bytes);
        d.restore(&mut r, 2).unwrap();
        assert_eq!(r.remaining(), 0);
        assert_eq!(d.base.version, 3);
        assert_eq!(d.end_point.z, -1.165);
    }

    #[test]
    fn thread_feature_flags_are_true_only_for_one_and_taper_needs_version_3() {
        let mut w = TagWriter::new();
        w.write_raw_ints(&[2, -1, 0x200000, 6, 0x76e]);
        for _ in 0..3 {
            w.write_position(Point3::ORIGIN);
        }
        w.write_raw_ints(&[1, 2]);
        for d in [0.6, 0.55, 0.5] {
            w.write_double(d);
        }
        let bytes = w.into_bytes();
        let mut d = ThreadFeatureData::default();
        let mut r = TagReader::new(&bytes);
        d.restore(&mut r, 2).unwrap();
        assert_eq!(r.remaining(), 0);
        assert!(d.full_length);
        assert!(!d.external);
        assert_eq!(d.minor_diameter, 0.5);
        assert_eq!(d.taper_angle, 0.0);
    }

    #[test]
    fn unknown_payload_type_rejects_the_record() {
        let mut w = TagWriter::new();
        w.write_str(FEATURE_ATTRIB_DEF);
        w.write_int(2);
        w.write_int(2);
        w.write_str("mystery_data");
        w.end();
        assert_eq!(
            CustomAttribute::from_bytes(w.as_slice()),
            Err(TagError::UnknownPayload("mystery_data".into()))
        );
    }

    #[test]
    fn user_name_flag_any_nonzero_reads_a_string_and_zero_keeps_the_name() {
        let mut w = TagWriter::new();
        w.write_int(2);
        w.write_str("bob");
        w.write_int(0);
        let bytes = w.into_bytes();
        let mut r = TagReader::new(&bytes);
        let mut d = UserDefinedData::default();
        d.restore(&mut r).unwrap();
        d.restore(&mut r).unwrap();
        assert_eq!(d.user_name.as_deref(), Some("bob"));
        d.set_user_name("");
        assert_eq!(d.user_name.as_deref(), Some("bob"));
    }

    #[test]
    fn pattern_restore_keeps_duplicate_ids_first_entry_wins_and_version_is_kept() {
        let mut w = TagWriter::new();
        w.write_raw_ints(&[5, 0x400, 3]);
        w.write_raw_ints(&[1, 10, 3, 1, 2, 1]);
        w.write_raw_ints(&[1, 20, 0]);
        w.write_raw_ints(&[0, 30, -1]);
        let bytes = w.into_bytes();
        let mut r = TagReader::new(&bytes);
        let def = PatternAttribDef::restore(&mut r).unwrap();
        assert_eq!(r.remaining(), 0);
        assert_eq!(def.version, 5);
        assert_eq!(def.face_association_id(1), Some(10));
        assert_eq!(def.entry(1).unwrap().occurrence_ids, vec![1, 2, 1]);
        assert!(def.entry(0).unwrap().occurrence_ids.is_empty());
        // Saved in ascending pattern-id order with the version as read.
        let mut out = TagWriter::new();
        def.save(&mut out);
        let mut r = TagReader::new(out.as_slice());
        assert_eq!(r.read_int().unwrap(), 5);
        r.read_int().unwrap();
        assert_eq!(r.read_int().unwrap(), 2);
        assert_eq!(r.read_int().unwrap(), 0);
    }

    #[test]
    fn material_tag_writes_outer_version_1_and_no_inner_version() {
        let bytes = CustomAttribute::Material(MaterialAttribDef::new("G"))
            .to_bytes()
            .unwrap();
        let mut r = TagReader::new(&bytes);
        assert_eq!(r.read_str().unwrap(), MATERIAL_ATTRIB_DEF);
        assert_eq!(r.read_int().unwrap(), 1);
        assert_eq!(r.read_str().unwrap(), "G");
        assert_eq!(r.remaining(), 1);
    }

    #[test]
    fn material_tag_without_guid_cannot_be_saved_and_empty_guid_is_kept() {
        assert_eq!(
            CustomAttribute::Material(MaterialAttribDef::default()).to_bytes(),
            Err(TagError::MissingString)
        );
        let bytes = CustomAttribute::Material(MaterialAttribDef::new(""))
            .to_bytes()
            .unwrap();
        let CustomAttribute::Material(m) = CustomAttribute::from_bytes(&bytes).unwrap() else {
            panic!()
        };
        assert_eq!(m.guid.as_deref(), Some(""));
    }

    #[test]
    fn naming_tag_sample_record_decodes() {
        let mut w = TagWriter::new();
        w.write_str(GENERIC_TAG_ATTRIB_DEF);
        w.write_int(3);
        w.write_int(3);
        w.write_int(-1);
        w.write_str(GENERIC_TAG_SHARED_STRING);
        w.write_raw_ints(&[1, 1]);
        w.write_str("4");
        w.write_raw_ints(&[0, 1, 313, 0]);
        w.end();
        let bytes = w.into_bytes();
        let back = CustomAttribute::from_bytes(&bytes).unwrap();
        let CustomAttribute::GenericTag(def) = &back else {
            panic!()
        };
        assert_eq!(def.base_tag_id, -1);
        assert_eq!(def.tag_info[0].primary_id, "4");
        assert_eq!(def.tag_info[0].operation_ids, vec![313]);
        assert_eq!(back.to_bytes().unwrap(), bytes);
    }

    #[test]
    fn naming_tag_keeps_the_base_literal_and_generates_only_when_missing() {
        let mut def = GenericTagAttribDef::default();
        assert_eq!(def.shared_string_for_save(), GENERIC_TAG_SHARED_STRING);
        def.shared_string = Some(TAG_BASE_SHARED_STRING.into());
        let bytes = CustomAttribute::GenericTag(def.clone()).to_bytes().unwrap();
        let CustomAttribute::GenericTag(back) = CustomAttribute::from_bytes(&bytes).unwrap() else {
            panic!()
        };
        assert_eq!(back.shared_string.as_deref(), Some(TAG_BASE_SHARED_STRING));
        def.shared_string = Some(String::new());
        def.generate_shared_string();
        assert_eq!(
            def.shared_string.as_deref(),
            Some(GENERIC_TAG_SHARED_STRING)
        );
    }

    #[test]
    fn naming_tag_version_1_double_primary_id_is_rewritten_as_text() {
        let mut w = TagWriter::new();
        w.write_str(GENERIC_TAG_ATTRIB_DEF);
        w.write_int(1);
        w.write_int(1);
        w.write_int(-1);
        w.write_str(TAG_BASE_SHARED_STRING);
        w.write_int(1);
        w.write_double(4.75);
        w.write_raw_ints(&[0, 1, 313, 99]);
        w.end();
        let back = CustomAttribute::from_bytes(w.as_slice()).unwrap();
        let CustomAttribute::GenericTag(def) = &back else {
            panic!()
        };
        assert_eq!(def.version, 3);
        assert_eq!(def.tag_info[0].primary_id, "4");
        assert_eq!(def.tag_info[0].approach_id, 0);
        let rewritten = back.to_bytes().unwrap();
        let mut r = TagReader::new(&rewritten);
        r.read_str().unwrap();
        assert_eq!(r.read_int().unwrap(), 3);
        r.read_int().unwrap();
        r.read_int().unwrap();
        r.read_str().unwrap();
        r.read_int().unwrap();
        assert_eq!(r.read_int().unwrap(), 1);
        assert_eq!(r.read_str().unwrap(), "4");
    }

    #[test]
    fn naming_tag_version_2_keeps_length_prefix_and_has_no_approach_id() {
        let mut w = TagWriter::new();
        w.write_int(2);
        w.write_str("abcdef");
        w.write_raw_ints(&[5, 0]);
        let bytes = w.into_bytes();
        let mut r = TagReader::new(&bytes);
        let tag = TagData::restore(&mut r, 2).unwrap();
        assert_eq!(r.remaining(), 0);
        assert_eq!(tag.primary_id, "ab");
        assert_eq!(tag.secondary_id, 5);
    }

    #[test]
    fn double_primary_id_conversion() {
        assert_eq!(double_to_primary_id(4.75), 4);
        assert_eq!(double_to_primary_id(-4.75), -4);
        let two_63 = 9_223_372_036_854_775_808.0;
        assert_eq!(double_to_primary_id(two_63), i64::MIN);
        assert_eq!(double_to_primary_id(two_63 * 1.5), i64::MIN + (1i64 << 62));
        assert_eq!(double_to_primary_id(f64::NAN), 0);
        assert_eq!(double_to_primary_id(f64::NEG_INFINITY), 0);
        assert_eq!(double_to_primary_id(two_63 * 4.0), 0);
    }

    #[test]
    fn recipe_form_round_trips_and_omits_approach_id_below_version_3() {
        let tag = TagData {
            primary_id: "17".into(),
            secondary_id: 2,
            operation_ids: vec![5, 6],
            approach_id: 9,
        };
        let mut v3 = Vec::new();
        tag.save_recipe(&mut v3, 3);
        assert_eq!(v3.len(), 4 + 2 + 4 + 4 + 8 + 4);
        assert_eq!(
            TagData::restore_recipe(&v3, 3).unwrap(),
            (tag.clone(), v3.len())
        );
        let mut v2 = Vec::new();
        tag.save_recipe(&mut v2, 2);
        let (back, used) = TagData::restore_recipe(&v2, 2).unwrap();
        assert_eq!(used, v2.len());
        assert_eq!(back.approach_id, 0);
        let negative = [0xffu8, 0xff, 0xff, 0xff, 1, 0, 0, 0, 0, 0, 0, 0];
        let (empty, _) = TagData::restore_recipe(&negative, 2).unwrap();
        assert_eq!(empty.primary_id, "");
    }

    #[test]
    fn unregistered_attribute_survives_load_and_save_unchanged() {
        let mut w = TagWriter::new();
        w.write_str("sketch_attrib_def");
        w.write_int(4);
        w.write_entity_ptr(12);
        w.write_str("payload");
        w.write_double(1.5);
        w.write_token(TAG_ID, "edge");
        w.end();
        let bytes = w.into_bytes();
        let back = CustomAttribute::from_bytes(&bytes).unwrap();
        assert_eq!(back.type_name(), Some("sketch_attrib_def"));
        assert_eq!(back.outer_version(), None);
        assert_eq!(back.to_bytes().unwrap(), bytes);
    }

    #[test]
    fn surplus_items_after_a_registered_reader_are_dropped() {
        let mut w = TagWriter::new();
        w.write_str(MATERIAL_ATTRIB_DEF);
        w.write_int(1);
        w.write_str("G");
        w.write_int(77);
        w.end();
        w.write_int(5);
        let bytes = w.into_bytes();
        let mut r = TagReader::new(&bytes);
        let back = CustomAttribute::read(&mut r).unwrap();
        assert_eq!(r.read_int().unwrap(), 5);
        assert_eq!(back, CustomAttribute::Material(MaterialAttribDef::new("G")));
    }

    #[test]
    fn unnamed_record_and_missing_end_byte() {
        let mut w = TagWriter::new();
        w.write_int(0);
        w.write_int(8);
        w.end();
        let bytes = w.into_bytes();
        let back = CustomAttribute::from_bytes(&bytes).unwrap();
        assert_eq!(back.type_name(), None);
        assert_eq!(back.to_bytes().unwrap(), bytes);
        assert_eq!(
            CustomAttribute::from_bytes(&bytes[..bytes.len() - 1]),
            Err(TagError::MissingEnd)
        );
    }

    impl TagWriter {
        fn write_raw_ints(&mut self, values: &[i32]) {
            values.iter().for_each(|v| self.write_int(*v));
        }
    }
}
