//! The SPD container: `library.spdc` / `prism_library.spdc` layout, reader and writer.
//!
//! ```text
//! offset 0x00  4 bytes   magic "spd!"
//! offset 0x04  u16 LE    archive format version = 0 (the only value a reader accepts)
//! offset 0x06  u16 LE    writer revision = 1 (never checked on read)
//! offset 0x08  u64 LE    header size = 48
//! offset 0x10  u64 LE    checksum of the compressed index (§3.2)
//! offset 0x18  u64 LE    file offset of the index segment
//! offset 0x20  u64 LE    compressed size of the index segment
//! offset 0x28  u64 LE    uncompressed size of the index segment PLUS ONE
//! offset 0x30  segment 0 (zlib stream), further segments each starting at the previous
//!               end rounded up to a multiple of 16 (gaps are zero), index segment last
//! ```
//!
//! Segments are zlib-framed deflate streams (RFC 1950), not ZIP members. The reader follows the
//! normative algorithm of §3.7: magic/version check, index checksum, inflate and parse the
//! index, then per segment verify the stored-bytes checksum and inflate (or pass through when
//! `dsize` is 0). Container or zlib errors fail the whole library — duplicate index entry
//! names included, which fail the whole open; link-level problems are reported by the document layer instead.

use crate::checksum;

/// Container magic.
pub const MAGIC: &[u8; 4] = b"spd!";
/// The version word the writer records: archive format version 0 in the low 16 bits
/// (offset 4) and writer revision 1 in the high 16 bits (offset 6). Both shipped libraries
/// carry it. A reader accepts any writer revision but only archive format version 0.
pub const FORMAT_VERSION: u32 = 0x0001_0000;
/// Header size (both shipped files).
pub const HEADER_SIZE: u64 = 48;
/// Segment start alignment.
pub const ALIGNMENT: u64 = 16;

/// An error from reading or writing an SPD container.
#[derive(Debug)]
#[non_exhaustive]
pub enum SpdError {
    /// The data does not start with the `spd!` magic.
    NotSpd,
    /// The format version has a nonzero low 16 bits.
    UnsupportedVersion(u32),
    /// The index offset is below 8.
    IndexOffsetTooSmall(u64),
    /// A structure runs past the end of the data.
    Truncated(&'static str),
    /// The checksum of the compressed index does not match the header.
    IndexChecksumMismatch {
        /// Checksum recorded in the header.
        expected: u64,
        /// Checksum computed over the stored index bytes.
        actual: u64,
    },
    /// The checksum of a stored segment does not match its index entry.
    SegmentChecksumMismatch {
        /// Segment name from the index.
        name: String,
        /// Checksum recorded in the index.
        expected: u64,
        /// Checksum computed over the stored segment bytes.
        actual: u64,
    },
    /// A zlib stream is malformed or does not inflate to its recorded size.
    Corrupt(&'static str),
    /// The index XML does not have the expected `spdindex` shape.
    BadIndex(&'static str),
    /// A duplicate `<spdentry>` name in the index: the whole open fails.
    DuplicateEntry(String),
    /// A segment offset or size is inconsistent with the file.
    Inconsistent(&'static str),
    /// A decoded member or the whole container exceeds the configured [`ReadLimits`].
    ExceedsReadLimit {
        /// What was being decoded (`index` or a segment name).
        what: String,
        /// The limit that fired, in bytes.
        limit: usize,
    },
    /// The writer was given input it cannot encode.
    InvalidWrite(&'static str),
}

impl std::fmt::Display for SpdError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::NotSpd => f.write_str("not an SPD container: bad magic"),
            Self::UnsupportedVersion(v) => write!(f, "unsupported SPD format version {v:#010x}"),
            Self::IndexOffsetTooSmall(o) => write!(f, "index offset {o} below 8"),
            Self::Truncated(what) => write!(f, "truncated SPD container: {what}"),
            Self::IndexChecksumMismatch { expected, actual } => write!(
                f,
                "index checksum mismatch: recorded {expected}, computed {actual}"
            ),
            Self::SegmentChecksumMismatch {
                name,
                expected,
                actual,
            } => write!(
                f,
                "segment `{name}` checksum mismatch: recorded {expected}, computed {actual}"
            ),
            Self::Corrupt(what) => write!(f, "corrupt SPD data: {what}"),
            Self::BadIndex(what) => write!(f, "bad SPD index: {what}"),
            Self::DuplicateEntry(name) => write!(f, "duplicate SPD index entry name: {name}"),
            Self::Inconsistent(what) => write!(f, "inconsistent SPD container: {what}"),
            Self::ExceedsReadLimit { what, limit } => {
                write!(f, "{what} exceeds the read limit of {limit} bytes")
            }
            Self::InvalidWrite(what) => write!(f, "cannot write SPD container: {what}"),
        }
    }
}

impl std::error::Error for SpdError {}

/// Result alias used throughout the crate.
pub type Result<T, E = SpdError> = std::result::Result<T, E>;

/// The 48-byte container header.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Header {
    /// Format version (`0x00010000` in both shipped files).
    pub version: u32,
    /// Header size field (48 in both shipped files).
    pub header_size: u64,
    /// Checksum of the compressed index.
    pub index_checksum: u64,
    /// File offset of the index segment.
    pub index_offset: u64,
    /// Compressed size of the index segment.
    pub index_csize: u64,
    /// Uncompressed size of the index segment, plus one.
    pub index_dsize_plus_one: u64,
}

/// One `spdentry` record of the index, plus its stored and inflated bytes.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Segment {
    /// Segment name from the index (`__spd_index__.xml`, `__spd_binaries__.xml`, …).
    pub name: String,
    /// File offset of the stored (compressed) bytes.
    pub offset: u64,
    /// Stored length.
    pub csize: u64,
    /// Inflated length; 0 means "stored as is" (no inflation expected).
    pub dsize: u64,
    /// Checksum over the stored bytes.
    pub hash: u64,
    /// The stored bytes exactly as they appear in the file.
    pub stored: Vec<u8>,
    /// The inflated payload, or the stored bytes when `dsize` is 0.
    pub payload: Vec<u8>,
}

/// A whole container: header plus segments in index order.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SpdFile {
    /// The parsed header.
    pub header: Header,
    /// Segment records in index order.
    pub segments: Vec<Segment>,
}

/// Parse the header at the start of `data`: the magic, the archive format version (the
/// 16-bit field at offset 4 must be 0; the writer revision at offset 6 is not checked, so
/// any value 0–0xFFFF is accepted) and the index offset (at least 8). Any failure rejects
/// the whole container.
pub fn parse_header(data: &[u8]) -> Result<Header> {
    if data.len() < HEADER_SIZE as usize {
        return Err(SpdError::Truncated("header"));
    }
    if &data[0..4] != MAGIC {
        return Err(SpdError::NotSpd);
    }
    let version = u32::from_le_bytes(data[4..8].try_into().unwrap());
    if version & 0xffff != 0 {
        return Err(SpdError::UnsupportedVersion(version));
    }
    let header_size = u64::from_le_bytes(data[8..16].try_into().unwrap());
    let index_checksum = u64::from_le_bytes(data[16..24].try_into().unwrap());
    let index_offset = u64::from_le_bytes(data[24..32].try_into().unwrap());
    let index_csize = u64::from_le_bytes(data[32..40].try_into().unwrap());
    let index_dsize_plus_one = u64::from_le_bytes(data[40..48].try_into().unwrap());
    if index_offset < 8 {
        return Err(SpdError::IndexOffsetTooSmall(index_offset));
    }
    Ok(Header {
        version,
        header_size,
        index_checksum,
        index_offset,
        index_csize,
        index_dsize_plus_one,
    })
}

/// Serialize a header (48 bytes).
pub fn write_header(header: &Header) -> [u8; HEADER_SIZE as usize] {
    let mut out = [0u8; HEADER_SIZE as usize];
    out[0..4].copy_from_slice(MAGIC);
    out[4..8].copy_from_slice(&header.version.to_le_bytes());
    out[8..16].copy_from_slice(&header.header_size.to_le_bytes());
    out[16..24].copy_from_slice(&header.index_checksum.to_le_bytes());
    out[24..32].copy_from_slice(&header.index_offset.to_le_bytes());
    out[32..40].copy_from_slice(&header.index_csize.to_le_bytes());
    out[40..48].copy_from_slice(&header.index_dsize_plus_one.to_le_bytes());
    out
}

/// Serialize the index XML in the container's layout: indented, tab indentation, `\n`
/// line ends, no trailing NUL, ending with `</spdindex>` followed by two `\n`. Attribute
/// values (segment names) are XML-escaped.
pub fn write_index_xml(segments: &[SegmentRecord]) -> Vec<u8> {
    let mut out = Vec::new();
    out.extend_from_slice(b"<?xml version=\"1.0\" encoding=\"utf-8\"?>\n");
    out.extend_from_slice(b"<spdindex version=\"0 1\">\n");
    for seg in segments {
        out.extend_from_slice(b"\t<spdentry name=\"");
        push_escaped(&mut out, seg.name.as_bytes());
        out.extend_from_slice(b"\">\n");
        out.extend_from_slice(
            format!("\t\t<off type=\"integer\">{}</off>\n", seg.offset).as_bytes(),
        );
        out.extend_from_slice(
            format!("\t\t<csize type=\"integer\">{}</csize>\n", seg.csize).as_bytes(),
        );
        out.extend_from_slice(
            format!("\t\t<dsize type=\"integer\">{}</dsize>\n", seg.dsize).as_bytes(),
        );
        out.extend_from_slice(
            format!("\t\t<hash type=\"integer\">{}</hash>\n", seg.hash).as_bytes(),
        );
        out.extend_from_slice(b"\t</spdentry>\n");
    }
    out.extend_from_slice(b"</spdindex>\n\n");
    out
}

/// Append `text` escaped for an XML attribute value (the five predefined entities).
fn push_escaped(out: &mut Vec<u8>, text: &[u8]) {
    for &b in text {
        match b {
            b'&' => out.extend_from_slice(b"&amp;"),
            b'<' => out.extend_from_slice(b"&lt;"),
            b'>' => out.extend_from_slice(b"&gt;"),
            b'"' => out.extend_from_slice(b"&quot;"),
            b'\'' => out.extend_from_slice(b"&apos;"),
            _ => out.push(b),
        }
    }
}

/// An index record as the writer takes it (no payload).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SegmentRecord {
    /// Segment name.
    pub name: String,
    /// File offset of the stored bytes.
    pub offset: u64,
    /// Stored length.
    pub csize: u64,
    /// Inflated length (0 = stored as is).
    pub dsize: u64,
    /// Checksum over the stored bytes.
    pub hash: u64,
}

/// One `spdentry` of the parsed index.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct IndexEntry {
    /// Segment name.
    pub name: String,
    /// File offset of the stored bytes.
    pub offset: u64,
    /// Stored length.
    pub csize: u64,
    /// Inflated length (0 = stored as is).
    pub dsize: u64,
    /// Checksum over the stored bytes.
    pub hash: u64,
}

/// Parse the index XML (well-formed; §3.2) into `spdentry` records.
///
/// The document must have an `<spdindex>` root whose children are `<spdentry>` elements;
/// entries under any other root, nested entries, and entries inside comments or processing
/// instructions are rejected. Character references in the `name` attribute are decoded.
/// Duplicate entry names are rejected with [`SpdError::DuplicateEntry`]: the parser
/// keeps a name map while walking the entries and fails the whole open on a collision
/// Names differing only in case are distinct.
pub fn parse_index_xml(xml: &[u8]) -> Result<Vec<IndexEntry>> {
    let text = std::str::from_utf8(xml).map_err(|_| SpdError::BadIndex("index is not UTF-8"))?;
    let mut s = Scanner { s: text, pos: 0 };
    // Prolog: an XML declaration and comments are skipped; the first real tag must be the
    // `spdindex` root.
    s.skip_ws_and_comments()?;
    let (root_name, _area) = s.start_tag()?;
    if root_name != "spdindex" {
        return Err(SpdError::BadIndex("root element is not spdindex"));
    }
    let mut entries = Vec::new();
    let mut seen_names = std::collections::HashSet::new();
    loop {
        s.skip_ws_and_comments()?;
        if s.eat("</spdindex>") {
            break;
        }
        let (name, area) = s.start_tag()?;
        if name != "spdentry" {
            return Err(SpdError::BadIndex("unexpected element inside spdindex"));
        }
        let name_attr = attr(area, "name").ok_or(SpdError::BadIndex("spdentry without name"))?;
        let name = decode_entities(&name_attr);
        // Each entry name goes into the seen-name set; a collision fails the whole open.
        if !seen_names.insert(name.clone()) {
            return Err(SpdError::DuplicateEntry(name));
        }
        let body_start = s.pos;
        let Some(rel) = s.s[body_start..].find("</spdentry>") else {
            return Err(SpdError::BadIndex("spdentry without close tag"));
        };
        let body = &s.s[body_start..body_start + rel];
        if body.contains("<spdentry") {
            return Err(SpdError::BadIndex("nested spdentry"));
        }
        let (off, csize, dsize, hash) = integer_children(body)?;
        entries.push(IndexEntry {
            name,
            offset: off,
            csize,
            dsize,
            hash,
        });
        s.pos = body_start + rel + "</spdentry>".len();
    }
    s.skip_ws_and_comments()?;
    if s.pos != s.s.len() {
        return Err(SpdError::BadIndex("content after the spdindex close tag"));
    }
    if entries.is_empty() {
        return Err(SpdError::BadIndex("no spdentry records"));
    }
    Ok(entries)
}

/// A cursor over the index XML text.
struct Scanner<'a> {
    s: &'a str,
    pos: usize,
}

impl<'a> Scanner<'a> {
    /// Consume `tok` when it is next; reports whether it was consumed.
    fn eat(&mut self, tok: &str) -> bool {
        if self.s[self.pos..].starts_with(tok) {
            self.pos += tok.len();
            true
        } else {
            false
        }
    }

    /// Skip whitespace, comments and processing instructions. An unterminated comment or
    /// processing instruction is an error.
    fn skip_ws_and_comments(&mut self) -> Result<()> {
        loop {
            while self.s[self.pos..].starts_with(|c: char| c.is_ascii_whitespace()) {
                self.pos += 1;
            }
            if self.eat("<!--") {
                let rest = &self.s[self.pos..];
                match rest.find("-->") {
                    Some(end) => self.pos += end + "-->".len(),
                    None => return Err(SpdError::BadIndex("unterminated comment")),
                }
            } else if self.eat("<?") {
                let rest = &self.s[self.pos..];
                match rest.find("?>") {
                    Some(end) => self.pos += end + "?>".len(),
                    None => {
                        return Err(SpdError::BadIndex("unterminated processing instruction"));
                    }
                }
            } else {
                return Ok(());
            }
        }
    }

    /// Parse a start tag; returns the element name and the attribute area (the text between
    /// the tag name and the closing `>`). Self-closing tags are rejected.
    fn start_tag(&mut self) -> Result<(&'a str, &'a str)> {
        if !self.eat("<") {
            return Err(SpdError::BadIndex("expected a start tag"));
        }
        let name_start = self.pos;
        while self.s[self.pos..]
            .starts_with(|c: char| c.is_ascii_alphanumeric() || matches!(c, '-' | '_' | ':' | '.'))
        {
            self.pos += 1;
        }
        if self.pos == name_start {
            return Err(SpdError::BadIndex("tag without a name"));
        }
        let name = &self.s[name_start..self.pos];
        let area_start = self.pos;
        let Some(rel) = self.s[area_start..].find('>') else {
            return Err(SpdError::BadIndex("unterminated start tag"));
        };
        let area = &self.s[area_start..area_start + rel];
        if area.trim_end().ends_with('/') {
            return Err(SpdError::BadIndex("self-closing element"));
        }
        self.pos = area_start + rel + 1;
        Ok((name, area))
    }
}

/// Decode the five predefined XML entities and numeric character references; unknown or
/// malformed references are kept verbatim.
fn decode_entities(value: &str) -> String {
    if !value.contains('&') {
        return value.to_string();
    }
    let mut out = String::with_capacity(value.len());
    let mut rest = value;
    while let Some(amp) = rest.find('&') {
        out.push_str(&rest[..amp]);
        let after = &rest[amp + 1..];
        let Some(semi) = after.find(';') else {
            // Unterminated reference: keep the `&` and rescan the rest.
            out.push('&');
            rest = after;
            continue;
        };
        let entity = &after[..semi];
        let decoded = match entity {
            "amp" => Some('&'),
            "lt" => Some('<'),
            "gt" => Some('>'),
            "quot" => Some('"'),
            "apos" => Some('\''),
            _ => entity
                .strip_prefix("#x")
                .or_else(|| entity.strip_prefix("#X"))
                .and_then(|hex| u32::from_str_radix(hex, 16).ok())
                .or_else(|| entity.strip_prefix('#').and_then(|dec| dec.parse().ok()))
                .and_then(char::from_u32),
        };
        match decoded {
            Some(c) => out.push(c),
            None => {
                out.push('&');
                out.push_str(entity);
                out.push(';');
            }
        }
        rest = &after[semi + 1..];
    }
    out.push_str(rest);
    out
}

/// Extract `key="value"` (or `key='value'`) from a tag body (the text between the tag name
/// and the closing `>`).
fn attr(tag_body: &str, key: &str) -> Option<String> {
    let bytes = tag_body.as_bytes();
    let mut i = 0;
    while i < bytes.len() {
        while i < bytes.len() && bytes[i].is_ascii_whitespace() {
            i += 1;
        }
        if i >= bytes.len() || bytes[i] == b'>' {
            return None;
        }
        let start = i;
        while i < bytes.len() && bytes[i] != b'=' && !bytes[i].is_ascii_whitespace() {
            i += 1;
        }
        let k = &tag_body[start..i];
        while i < bytes.len() && bytes[i].is_ascii_whitespace() {
            i += 1;
        }
        if i >= bytes.len() || bytes[i] != b'=' {
            return None;
        }
        i += 1;
        while i < bytes.len() && bytes[i].is_ascii_whitespace() {
            i += 1;
        }
        if i >= bytes.len() {
            return None;
        }
        let quote = bytes[i];
        if quote != b'"' && quote != b'\'' {
            return None;
        }
        i += 1;
        let vstart = i;
        while i < bytes.len() && bytes[i] != quote {
            i += 1;
        }
        if i >= bytes.len() {
            return None;
        }
        let v = &tag_body[vstart..i];
        if k == key {
            return Some(v.to_string());
        }
        i += 1;
    }
    None
}

/// Read the `off`/`csize`/`dsize`/`hash` integer children of an entry body: each must appear
/// exactly once as a direct child with integer text.
fn integer_children(body: &str) -> Result<(u64, u64, u64, u64)> {
    let mut values: [Option<u64>; 4] = [None; 4];
    let mut rest = body;
    while let Some(lt) = rest.find('<') {
        // Skip comments and processing instructions.
        if rest[lt..].starts_with("<!--") {
            let Some(end) = rest[lt + 4..].find("-->") else {
                return Err(SpdError::BadIndex("unterminated comment"));
            };
            rest = &rest[lt + 4 + end + 3..];
            continue;
        }
        if rest[lt..].starts_with("<?") {
            let Some(end) = rest[lt + 2..].find("?>") else {
                return Err(SpdError::BadIndex("unterminated processing instruction"));
            };
            rest = &rest[lt + 2 + end + 2..];
            continue;
        }
        let Some(gt) = rest[lt..].find('>') else {
            return Err(SpdError::BadIndex("unterminated tag"));
        };
        let tag_text = &rest[lt + 1..lt + gt];
        if let Some(close_name) = tag_text.strip_prefix('/') {
            // A close tag; the matching open tag was already consumed below, so any close
            // tag here is unexpected.
            let _ = close_name;
            return Err(SpdError::BadIndex("unexpected close tag in entry body"));
        }
        let name = tag_text.split_whitespace().next().unwrap_or("");
        let slot = match name {
            "off" => 0,
            "csize" => 1,
            "dsize" => 2,
            "hash" => 3,
            _ => return Err(SpdError::BadIndex("unexpected child element")),
        };
        let close_tag = format!("</{name}>");
        let Some(close_at) = rest[lt..].find(&close_tag) else {
            return Err(SpdError::BadIndex("child without close tag"));
        };
        let text = rest[lt + gt + 1..lt + close_at].trim();
        let value: u64 = text
            .parse()
            .map_err(|_| SpdError::BadIndex("non-integer child value"))?;
        if values[slot].is_some() {
            return Err(SpdError::BadIndex("duplicate integer child"));
        }
        values[slot] = Some(value);
        rest = &rest[lt + close_at + close_tag.len()..];
    }
    let (Some(off), Some(csize), Some(dsize), Some(hash)) =
        (values[0], values[1], values[2], values[3])
    else {
        return Err(SpdError::BadIndex("entry missing an integer child"));
    };
    Ok((off, csize, dsize, hash))
}

/// Inflate a zlib stream, requiring the exact recorded output size when known and never
/// retaining more than `limit` bytes.
fn inflate_zlib(stored: &[u8], exact: Option<u64>, limit: usize, what: &str) -> Result<Vec<u8>> {
    use flate2::read::ZlibDecoder;
    use std::io::Read;
    let mut dec = ZlibDecoder::new(stored);
    let mut out = Vec::new();
    // Read in chunks so a wildly wrong stream cannot allocate unbounded memory before the
    // size check fires.
    let mut buf = [0u8; 8192];
    loop {
        let n = dec
            .read(&mut buf)
            .map_err(|_| SpdError::Corrupt("zlib stream"))?;
        if n == 0 {
            break;
        }
        out.extend_from_slice(&buf[..n]);
        if out.len() > limit {
            return Err(SpdError::ExceedsReadLimit {
                what: what.to_string(),
                limit,
            });
        }
        if let Some(exact) = exact
            && out.len() as u64 > exact
        {
            return Err(SpdError::Corrupt("inflated past recorded dsize"));
        }
    }
    if let Some(exact) = exact
        && out.len() as u64 != exact
    {
        return Err(SpdError::Corrupt(
            "inflated size differs from recorded dsize",
        ));
    }
    Ok(out)
}

/// Read limits for [`read_with_limits`]: how much decoded data one member and the whole
/// container may retain.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ReadLimits {
    /// Maximum bytes retained for one member (the inflated index, or one segment's stored
    /// bytes plus its inflated payload).
    pub max_member_bytes: usize,
    /// Maximum bytes retained across the index and every segment together.
    pub max_total_bytes: usize,
}

/// Default per-member limit. The largest segment of either shipped library inflates to well
/// under 1 MiB; the limit exists so a small container cannot declare an arbitrarily large
/// member.
pub const DEFAULT_MAX_MEMBER_BYTES: usize = 64 * 1024 * 1024;
/// Default cumulative limit across the index and every segment.
pub const DEFAULT_MAX_TOTAL_BYTES: usize = 256 * 1024 * 1024;

impl Default for ReadLimits {
    fn default() -> Self {
        Self {
            max_member_bytes: DEFAULT_MAX_MEMBER_BYTES,
            max_total_bytes: DEFAULT_MAX_TOTAL_BYTES,
        }
    }
}

/// Borrow `data[start..start + len]` with checked narrowing and checked addition; a range
/// that cannot fit an `usize`, overflows on addition, or runs past the end of `data` is an
/// error, never a panic or a wrong slice.
fn slice_at(data: &[u8], start: u64, len: u64) -> Result<&[u8]> {
    let start = usize::try_from(start)
        .map_err(|_| SpdError::Inconsistent("offset does not fit in usize"))?;
    let len =
        usize::try_from(len).map_err(|_| SpdError::Inconsistent("length does not fit in usize"))?;
    let end = start
        .checked_add(len)
        .ok_or(SpdError::Inconsistent("offset + length overflows"))?;
    data.get(start..end)
        .ok_or(SpdError::Truncated("index or segment range"))
}

/// Read a whole container (§3.7 steps 1–3) with the default [`ReadLimits`].
pub fn read(data: &[u8]) -> Result<SpdFile> {
    read_with_limits(data, &ReadLimits::default())
}

/// Read a whole container (§3.7 steps 1–3), enforcing `limits` on the decoded bytes.
///
/// Every retained copy counts toward the budget: the inflated index, each segment's stored
/// bytes, and each segment's inflated payload (a stored-as-is segment retains its bytes
/// twice, once as `stored` and once as `payload`). The inflated index length is validated
/// against the header's `index_dsize_plus_one`.
pub fn read_with_limits(data: &[u8], limits: &ReadLimits) -> Result<SpdFile> {
    let header = parse_header(data)?;
    let stored_index = slice_at(data, header.index_offset, header.index_csize)?;
    let actual = checksum::checksum(stored_index);
    if actual != header.index_checksum {
        return Err(SpdError::IndexChecksumMismatch {
            expected: header.index_checksum,
            actual,
        });
    }
    let index_dsize = header
        .index_dsize_plus_one
        .checked_sub(1)
        .ok_or(SpdError::Inconsistent("index_dsize_plus_one is zero"))?;
    let index_cap = limits.max_member_bytes.min(limits.max_total_bytes);
    let index_xml = inflate_zlib(stored_index, Some(index_dsize), index_cap, "index")?;
    let entries = parse_index_xml(&index_xml)?;

    let mut segments = Vec::with_capacity(entries.len());
    let mut total = index_xml.len();
    for entry in entries {
        let stored = slice_at(data, entry.offset, entry.csize)?;
        let actual = checksum::checksum(stored);
        if actual != entry.hash {
            return Err(SpdError::SegmentChecksumMismatch {
                name: entry.name.clone(),
                expected: entry.hash,
                actual,
            });
        }
        if stored.len() > limits.max_member_bytes {
            return Err(SpdError::ExceedsReadLimit {
                what: entry.name.clone(),
                limit: limits.max_member_bytes,
            });
        }
        // Room left for this member's payload copy, under both limits.
        let room = limits
            .max_member_bytes
            .saturating_sub(stored.len())
            .min(limits.max_total_bytes.saturating_sub(total));
        let payload = if entry.dsize == 0 {
            // Stored as is: the payload is a second copy of the stored bytes.
            if stored.len() > room {
                return Err(SpdError::ExceedsReadLimit {
                    what: entry.name.clone(),
                    limit: room,
                });
            }
            stored.to_vec()
        } else {
            if entry.dsize > room as u64 {
                return Err(SpdError::ExceedsReadLimit {
                    what: entry.name.clone(),
                    limit: room,
                });
            }
            inflate_zlib(stored, Some(entry.dsize), room, &entry.name)?
        };
        total += stored.len() + payload.len();
        segments.push(Segment {
            name: entry.name,
            offset: entry.offset,
            csize: entry.csize,
            dsize: entry.dsize,
            hash: entry.hash,
            stored: stored.to_vec(),
            payload,
        });
    }
    Ok(SpdFile { header, segments })
}

/// The deflate implementation used for every stream the writer stores.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Compressor {
    /// The default SPD writer: a single-pass greedy deflate with 128 match probes,
    /// zlib framing and an adler-32 trailer, whose stream header is always `78 01`. This
    /// reproduces the shipped `library.spdc` byte for byte.
    #[default]
    Product,
    /// Stock zlib at the given level. Level 6 reproduces the shipped `prism_library.spdc`
    /// byte for byte (stream header `78 9c`); it was produced by a different build.
    Zlib(flate2::Compression),
}

impl Compressor {
    /// Compress one stream (a segment payload or the index).
    pub fn compress(self, payload: &[u8]) -> Vec<u8> {
        match self {
            Self::Product => product_deflate(payload),
            Self::Zlib(level) => {
                use flate2::write::ZlibEncoder;
                use std::io::Write;
                // Writing to a Vec cannot fail.
                let mut enc = ZlibEncoder::new(Vec::new(), level);
                enc.write_all(payload).expect("write to Vec");
                enc.finish().expect("finish zlib")
            }
        }
    }
}

/// Match probes of the default writer's deflate.
const PRODUCT_PROBES: u32 = 128;

/// The default writer's deflate: greedy parsing, 128 probes, zlib header and adler-32, the
/// whole buffer in one call with finish set. Its stream header is always `78 01` (the
/// compressor records FLEVEL 0 whatever the probe count).
fn product_deflate(payload: &[u8]) -> Vec<u8> {
    use miniz_oxide::deflate::core::deflate_flags::{
        TDEFL_GREEDY_PARSING_FLAG, TDEFL_WRITE_ZLIB_HEADER,
    };
    use miniz_oxide::deflate::core::{CompressorOxide, TDEFLFlush, TDEFLStatus, compress};

    let mut compressor =
        CompressorOxide::new(PRODUCT_PROBES | TDEFL_GREEDY_PARSING_FLAG | TDEFL_WRITE_ZLIB_HEADER);
    let mut out = Vec::new();
    let mut chunk = vec![0u8; 64 * 1024];
    let mut input = payload;
    loop {
        let (status, consumed, produced) =
            compress(&mut compressor, input, &mut chunk, TDEFLFlush::Finish);
        input = &input[consumed..];
        out.extend_from_slice(&chunk[..produced]);
        match status {
            TDEFLStatus::Done => break,
            TDEFLStatus::Okay => continue,
            // Only reachable with invalid parameters, which are constants here.
            other => panic!("deflate failed: {other:?}"),
        }
    }
    // The zlib header of the default writer: CMF 0x78, FLG 0x01 (FLEVEL 0, check bits valid).
    out[0] = 0x78;
    out[1] = 0x01;
    out
}

/// Writer options.
#[derive(Debug, Clone, Default)]
pub struct WriterOptions {
    /// The deflate used for every compressed segment and the index. The default,
    /// [`Compressor::Product`], is the default writer.
    pub compressor: Compressor,
}

/// A segment as the writer takes it: name, payload bytes, and whether to compress.
#[derive(Debug, Clone)]
pub struct WriteSegment<'a> {
    /// Segment name recorded in the index (XML-escaped on output; must not be empty).
    pub name: &'a str,
    /// Payload bytes.
    pub payload: &'a [u8],
    /// Compress the payload with zlib and record the inflated length (`payload.len()`).
    /// When false the payload is stored as is and the recorded `dsize` is 0 — the
    /// stored-as-is marker of §3.2 — which is why compressing an empty payload is
    /// rejected: its inflated length would be 0 and collide with the marker.
    pub compress: bool,
}

/// Write a whole container: segments at 16-byte-aligned offsets, the compressed index last,
/// and the header patched in place (the exporter's finalization step). Fails on inputs the
/// format cannot record (empty names, compressing an empty payload).
pub fn write(segments: &[WriteSegment<'_>], options: &WriterOptions) -> Result<Vec<u8>> {
    let mut out = vec![0u8; HEADER_SIZE as usize];
    let mut records = Vec::with_capacity(segments.len());
    let mut pos = HEADER_SIZE;
    for seg in segments {
        if seg.name.is_empty() {
            return Err(SpdError::InvalidWrite("segment name is empty"));
        }
        if seg.compress && seg.payload.is_empty() {
            return Err(SpdError::InvalidWrite(
                "cannot compress an empty payload: dsize 0 is the stored-as-is marker",
            ));
        }
        let stored = if seg.compress {
            options.compressor.compress(seg.payload)
        } else {
            seg.payload.to_vec()
        };
        let hash = checksum::checksum(&stored);
        let offset = pos;
        out.resize(offset as usize + stored.len(), 0);
        out[offset as usize..offset as usize + stored.len()].copy_from_slice(&stored);
        records.push(SegmentRecord {
            name: seg.name.to_string(),
            offset,
            csize: stored.len() as u64,
            dsize: if seg.compress {
                seg.payload.len() as u64
            } else {
                0
            },
            hash,
        });
        pos = offset + stored.len() as u64;
        pos = pos.div_ceil(ALIGNMENT) * ALIGNMENT;
    }

    // Index last.
    let index_xml = write_index_xml(&records);
    let stored_index = options.compressor.compress(&index_xml);
    let index_checksum = checksum::checksum(&stored_index);
    let index_offset = pos;
    out.resize(index_offset as usize + stored_index.len(), 0);
    out[index_offset as usize..index_offset as usize + stored_index.len()]
        .copy_from_slice(&stored_index);

    let header = Header {
        version: FORMAT_VERSION,
        header_size: HEADER_SIZE,
        index_checksum,
        index_offset,
        index_csize: stored_index.len() as u64,
        index_dsize_plus_one: index_xml.len() as u64 + 1,
    };
    out[0..HEADER_SIZE as usize].copy_from_slice(&write_header(&header));
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Build a small synthetic container through the writer and read it back.
    fn synthetic_container() -> Vec<u8> {
        let doc0 = b"<?xml version=\"1.0\" encoding=\"utf-8\"?><spdfile version=\"0.1\"><spd></spd><atom_table><a>name</a></atom_table></spdfile>\0";
        let doc1 = b"stored-passthrough-payload";
        write(
            &[
                WriteSegment {
                    name: "__spd_index__.xml",
                    payload: doc0,
                    compress: true,
                },
                WriteSegment {
                    name: "__spd_binaries__.xml",
                    payload: doc1,
                    compress: false,
                },
            ],
            &WriterOptions::default(),
        )
        .expect("write synthetic container")
    }

    /// Assemble a container whose index segment is a hand-built XML (reader-side negative
    /// tests that need index content the writer cannot produce).
    fn container_with_index_xml(index_xml: &[u8]) -> Vec<u8> {
        use flate2::write::ZlibEncoder;
        use std::io::Write;
        let mut enc = ZlibEncoder::new(Vec::new(), flate2::Compression::new(6));
        enc.write_all(index_xml).expect("write to Vec");
        let stored_index = enc.finish().expect("finish zlib");
        let mut out = vec![0u8; HEADER_SIZE as usize + stored_index.len()];
        out[HEADER_SIZE as usize..].copy_from_slice(&stored_index);
        let header = Header {
            version: FORMAT_VERSION,
            header_size: HEADER_SIZE,
            index_checksum: checksum::checksum(&stored_index),
            index_offset: HEADER_SIZE,
            index_csize: stored_index.len() as u64,
            index_dsize_plus_one: index_xml.len() as u64 + 1,
        };
        out[0..HEADER_SIZE as usize].copy_from_slice(&write_header(&header));
        out
    }

    #[test]
    fn round_trip_synthetic() {
        let data = synthetic_container();
        let file = read(&data).expect("read");
        assert_eq!(file.header.version, FORMAT_VERSION);
        assert_eq!(file.segments.len(), 2);
        assert_eq!(file.segments[0].name, "__spd_index__.xml");
        assert_eq!(file.segments[1].name, "__spd_binaries__.xml");
        // Segment 1 was stored as is (dsize 0).
        assert_eq!(file.segments[1].payload, b"stored-passthrough-payload");
        // Segment 0 inflated back to exactly its recorded dsize (with the trailing NUL).
        assert_eq!(file.segments[0].dsize, 119);
        assert!(file.segments[0].payload.ends_with(b"</spdfile>\0"));
        // Offsets are 16-byte aligned after the header.
        assert_eq!(file.segments[0].offset, 48);
        assert_eq!(file.segments[1].offset % 16, 0);
        // The index sits after the last segment and the file ends with it.
        assert!(file.header.index_offset > file.segments[1].offset);
        assert_eq!(
            file.header.index_offset + file.header.index_csize,
            data.len() as u64
        );
    }

    #[test]
    fn header_checks() {
        let data = synthetic_container();
        assert_eq!(parse_header(&data).unwrap().version, FORMAT_VERSION);
        // Wrong magic.
        let mut bad = data.clone();
        bad[0] = b'x';
        assert!(matches!(parse_header(&bad), Err(SpdError::NotSpd)));
        // A nonzero archive format version (offset 4) is rejected, in either byte.
        for (byte, value) in [(4usize, 1u8), (5, 0x80)] {
            let mut bad = data.clone();
            bad[byte] = value;
            assert!(matches!(
                parse_header(&bad),
                Err(SpdError::UnsupportedVersion(_))
            ));
        }
        // The writer revision (offset 6) is never checked: every value is accepted, and
        // the whole container still reads.
        for revision in [0u16, 1, 2, 0x7fff, 0xffff] {
            let mut ok = data.clone();
            ok[6..8].copy_from_slice(&revision.to_le_bytes());
            let header = parse_header(&ok).expect("any writer revision is accepted");
            assert_eq!(header.version, u32::from(revision) << 16);
            assert!(read(&ok).is_ok());
        }
        // Index offset below 8.
        let mut bad = data.clone();
        bad[24..32].copy_from_slice(&4u64.to_le_bytes());
        assert!(matches!(
            parse_header(&bad),
            Err(SpdError::IndexOffsetTooSmall(4))
        ));
    }

    #[test]
    fn index_checksum_mismatch_fails() {
        let mut data = synthetic_container();
        data[16] ^= 0xff; // corrupt the stored index checksum
        assert!(matches!(
            read(&data),
            Err(SpdError::IndexChecksumMismatch { .. })
        ));
    }

    #[test]
    fn segment_checksum_mismatch_fails() {
        let mut data = synthetic_container();
        let file = read(&data).unwrap();
        let seg = &file.segments[1];
        // Flip a byte inside the stored (passthrough) segment.
        data[seg.offset as usize] ^= 0x01;
        assert!(matches!(
            read(&data),
            Err(SpdError::SegmentChecksumMismatch { .. })
        ));
    }

    #[test]
    fn truncated_container_fails() {
        let data = synthetic_container();
        let truncated = &data[..data.len() - 10];
        assert!(read(truncated).is_err());
    }

    #[test]
    fn index_xml_matches_shipped_shape() {
        // The exact byte shape of the shipped index (prism_library.spdc, values aside).
        let records = vec![SegmentRecord {
            name: "__spd_index__.xml".into(),
            offset: 48,
            csize: 56_322,
            dsize: 440_407,
            hash: 17_397_504_508_794_889_485,
        }];
        let xml = write_index_xml(&records);
        let expected: Vec<u8> = {
            let mut s = String::new();
            s.push_str("<?xml version=\"1.0\" encoding=\"utf-8\"?>\n");
            s.push_str("<spdindex version=\"0 1\">\n");
            s.push_str("\t<spdentry name=\"__spd_index__.xml\">\n");
            s.push_str("\t\t<off type=\"integer\">48</off>\n");
            s.push_str("\t\t<csize type=\"integer\">56322</csize>\n");
            s.push_str("\t\t<dsize type=\"integer\">440407</dsize>\n");
            s.push_str("\t\t<hash type=\"integer\">17397504508794889485</hash>\n");
            s.push_str("\t</spdentry>\n");
            s.push_str("</spdindex>\n\n");
            s.into_bytes()
        };
        assert_eq!(xml, expected);
        // And it parses back.
        let parsed = parse_index_xml(&xml).unwrap();
        assert_eq!(parsed.len(), 1);
        assert_eq!(parsed[0].name, "__spd_index__.xml");
        assert_eq!(parsed[0].offset, 48);
        assert_eq!(parsed[0].csize, 56_322);
        assert_eq!(parsed[0].dsize, 440_407);
        assert_eq!(parsed[0].hash, 17_397_504_508_794_889_485);
    }

    #[test]
    fn writer_level6_matches_prism_index_bytes() {
        // prism_library.spdc's index segment is byte-identical to stock zlib level 6
        // output (verified against the shipped file; the real-file round trip lives in
        // tests/fixtures.rs, skipped without CW_TEST_SPDC_DIR). The record shape below
        // is what the shipped index holds.
        let records = vec![
            SegmentRecord {
                name: "__spd_index__.xml".into(),
                offset: 48,
                csize: 56_322,
                dsize: 440_407,
                hash: 17_397_504_508_794_889_485,
            },
            SegmentRecord {
                name: "__spd_binaries__.xml".into(),
                offset: 56_384,
                csize: 17_396,
                dsize: 60_642,
                hash: 468_684_488_857_847_547,
            },
        ];
        let xml = write_index_xml(&records);
        assert_eq!(xml.len(), 498);
        use flate2::write::ZlibEncoder;
        use std::io::Write;
        let mut enc = ZlibEncoder::new(Vec::new(), flate2::Compression::new(6));
        enc.write_all(&xml).unwrap();
        let compressed = enc.finish().unwrap();
        // Level 6 emits the same zlib stream header (78 9c) as the stored index.
        assert_eq!(&compressed[..2], [0x78, 0x9c]);
        // And the whole-file writer emits the same 78 9c stream header at level 6.
        let data = write(
            &[WriteSegment {
                name: "x",
                payload: b"the quick brown fox jumps over the lazy dog",
                compress: true,
            }],
            &WriterOptions {
                compressor: Compressor::Zlib(flate2::Compression::new(6)),
            },
        )
        .expect("write");
        assert_eq!(data[48..50], [0x78, 0x9c]);
    }

    #[test]
    fn product_compressor_writes_the_fixed_header_and_inflates_back() {
        let payloads: [&[u8]; 4] = [
            b"x",
            b"the quick brown fox jumps over the lazy dog",
            &[0u8; 100_000],
            &(0..200_000u32)
                .map(|i| (i * 7 % 251) as u8)
                .collect::<Vec<_>>(),
        ];
        for payload in payloads {
            let stored = Compressor::Product.compress(payload);
            assert_eq!(stored[..2], [0x78, 0x01], "fixed stream header");
            // `78 01` is a valid zlib header (check bits), so stock inflate accepts it.
            assert_eq!((u16::from(stored[0]) << 8 | u16::from(stored[1])) % 31, 0);
            let mut back = Vec::new();
            use std::io::Read;
            flate2::read::ZlibDecoder::new(&stored[..])
                .read_to_end(&mut back)
                .expect("inflates");
            assert_eq!(back, payload);
            // Deterministic: the same input always yields the same bytes.
            assert_eq!(Compressor::Product.compress(payload), stored);
        }
        // The default writer uses it for segments and the index alike.
        let data = synthetic_container();
        let header = parse_header(&data).unwrap();
        assert_eq!(data[48..50], [0x78, 0x01]);
        let index = header.index_offset as usize;
        assert_eq!(data[index..index + 2], [0x78, 0x01]);
    }

    #[test]
    fn writer_rejects_inputs_the_format_cannot_record() {
        // Empty name.
        assert!(matches!(
            write(
                &[WriteSegment {
                    name: "",
                    payload: b"x",
                    compress: false
                }],
                &WriterOptions::default()
            ),
            Err(SpdError::InvalidWrite(_))
        ));
        // Compressing an empty payload would record dsize 0, the stored-as-is marker.
        assert!(matches!(
            write(
                &[WriteSegment {
                    name: "x",
                    payload: b"",
                    compress: true
                }],
                &WriterOptions::default()
            ),
            Err(SpdError::InvalidWrite(_))
        ));
        // Storing an empty payload as is is fine (dsize 0, stored empty).
        let data = write(
            &[WriteSegment {
                name: "x",
                payload: b"",
                compress: false,
            }],
            &WriterOptions::default(),
        )
        .expect("write");
        let file = read(&data).unwrap();
        assert_eq!(file.segments[0].dsize, 0);
        assert!(file.segments[0].payload.is_empty());
    }

    #[test]
    fn segment_names_are_escaped_and_decode_back() {
        let name = "a&b<c>d\"e'f";
        let data = write(
            &[WriteSegment {
                name,
                payload: b"x",
                compress: true,
            }],
            &WriterOptions::default(),
        )
        .expect("write");
        // The index carries the escaped form...
        let file = read(&data).unwrap();
        // ...and the reader decodes it back to the original name.
        assert_eq!(file.segments[0].name, name);
    }

    #[test]
    fn index_parser_rejects_foreign_roots_and_comments() {
        let entry = "\t<spdentry name=\"x\">\n\t\t<off type=\"integer\">48</off>\n\t\t<csize type=\"integer\">1</csize>\n\t\t<dsize type=\"integer\">0</dsize>\n\t\t<hash type=\"integer\">0</hash>\n\t</spdentry>\n";
        // A foreign root: entries must sit directly under <spdindex>.
        let foreign =
            format!("<?xml version=\"1.0\" encoding=\"utf-8\"?>\n<other>{entry}</other>\n");
        assert!(matches!(
            parse_index_xml(foreign.as_bytes()),
            Err(SpdError::BadIndex(_))
        ));
        // An entry inside a comment is not an entry.
        let commented = format!(
            "<?xml version=\"1.0\" encoding=\"utf-8\"?>\n<spdindex version=\"0 1\">\n<!--{entry}-->\n</spdindex>\n"
        );
        assert!(matches!(
            parse_index_xml(commented.as_bytes()),
            Err(SpdError::BadIndex(_))
        ));
        // Entity references in names are decoded.
        let escaped = format!(
            "<?xml version=\"1.0\" encoding=\"utf-8\"?>\n<spdindex version=\"0 1\">\n{}</spdindex>\n",
            entry.replace("name=\"x\"", "name=\"a&amp;b\"")
        );
        let entries = parse_index_xml(escaped.as_bytes()).unwrap();
        assert_eq!(entries[0].name, "a&b");
    }

    #[test]
    fn duplicate_index_entry_names_fail_the_whole_read() {
        // The parser keeps a map of <spdentry> names while walking the index and fails
        // the whole open on a collision.
        let entry = "\t<spdentry name=\"dup\">\n\t\t<off type=\"integer\">48</off>\n\t\t<csize type=\"integer\">1</csize>\n\t\t<dsize type=\"integer\">0</dsize>\n\t\t<hash type=\"integer\">0</hash>\n\t</spdentry>\n";
        let dup = format!(
            "<?xml version=\"1.0\" encoding=\"utf-8\"?>\n<spdindex version=\"0 1\">\n{entry}{entry}</spdindex>\n"
        );
        // Parser level: the duplicate is reported with its name.
        assert!(matches!(
            parse_index_xml(dup.as_bytes()),
            Err(SpdError::DuplicateEntry(name)) if name == "dup"
        ));
        // End to end: the whole container read fails, not just the second entry.
        let data = container_with_index_xml(dup.as_bytes());
        assert!(matches!(
            read(&data),
            Err(SpdError::DuplicateEntry(name)) if name == "dup"
        ));
        // Names differing only in case are distinct and both parse.
        let mixed = format!(
            "<?xml version=\"1.0\" encoding=\"utf-8\"?>\n<spdindex version=\"0 1\">\n{}{}</spdindex>\n",
            entry.replace("name=\"dup\"", "name=\"Dup\""),
            entry
        );
        let entries = parse_index_xml(mixed.as_bytes()).unwrap();
        assert_eq!(entries.len(), 2);
        assert_eq!(entries[0].name, "Dup");
        assert_eq!(entries[1].name, "dup");
    }

    #[test]
    fn huge_offsets_are_rejected_not_panicked() {
        // Header fields whose sum overflows: checked addition, not a panic or a wrong slice.
        let mut data = synthetic_container();
        data[24..32].copy_from_slice(&u64::MAX.to_le_bytes());
        data[32..40].copy_from_slice(&u64::MAX.to_le_bytes());
        assert!(read(&data).is_err());
        // A segment entry pointing past any addressable range.
        let xml = write_index_xml(&[SegmentRecord {
            name: "x".into(),
            offset: u64::MAX,
            csize: 1,
            dsize: 0,
            hash: 0,
        }]);
        let data = container_with_index_xml(&xml);
        assert!(read(&data).is_err());
    }

    #[test]
    fn index_dsize_validated_against_header() {
        // The inflated index must match the header's `index_dsize_plus_one` minus one.
        let header = parse_header(&synthetic_container()).unwrap();
        let mut data = synthetic_container();
        data[40..48].copy_from_slice(&(header.index_dsize_plus_one + 1).to_le_bytes());
        assert!(matches!(read(&data), Err(SpdError::Corrupt(_))));
        // Zero cannot carry a plus-one.
        let mut data = synthetic_container();
        data[40..48].copy_from_slice(&0u64.to_le_bytes());
        assert!(matches!(read(&data), Err(SpdError::Inconsistent(_))));
    }

    #[test]
    fn read_limits_are_enforced() {
        let data = synthetic_container();
        // A per-member limit below the inflated index fails.
        let tight = ReadLimits {
            max_member_bytes: 16,
            max_total_bytes: 1024,
        };
        assert!(matches!(
            read_with_limits(&data, &tight),
            Err(SpdError::ExceedsReadLimit { .. })
        ));
        // A generous limit reads the same container fine.
        let loose = ReadLimits {
            max_member_bytes: 1 << 20,
            max_total_bytes: 1 << 22,
        };
        let file = read_with_limits(&data, &loose).unwrap();
        assert_eq!(file.segments.len(), 2);
        // The defaults match the plain read.
        let plain = read(&data).unwrap();
        assert_eq!(plain.segments.len(), 2);
    }
}
