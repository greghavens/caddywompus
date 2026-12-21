//! The SPD container: `library.spdc` / `prism_library.spdc` layout, reader and writer.
//!
//! ```text
//! offset 0x00  4 bytes   magic "spd!"
//! offset 0x04  u32 LE    format version = 0x00010000
//! offset 0x08  u64 LE    header size = 48
//! offset 0x10  u64 LE    checksum of the compressed index (§3.2)
//! offset 0x18  u64 LE    file offset of the index segment
//! offset 0x20  u64 LE    compressed size of the index segment
//! offset 0x28  u64 LE    uncompressed size of the index segment PLUS ONE
//! offset 0x30  segment 0 (zlib stream), further segments each starting at the previous
//!               end rounded up to a multiple of 16 (gaps are zero), index segment last
//! ```
//!
//! Segments are raw zlib streams (RFC 1950), not ZIP members. The reader follows the
//! normative algorithm of §3.7: magic/version check, index checksum, inflate and parse the
//! index, then per segment verify the stored-bytes checksum and inflate (or pass through when
//! `dsize` is 0). Container or zlib errors fail the whole library; link-level problems are
//! reported by the document layer instead (U-AL-28).

use crate::checksum;

/// Container magic.
pub const MAGIC: &[u8; 4] = b"spd!";
/// Format version of both shipped libraries.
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
    /// The format version has a nonzero low 16 bits (the translator rejects this).
    UnsupportedVersion(u32),
    /// The index offset is below 8 (the translator rejects this).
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

/// Parse the header at the start of `data` (magic, version, low-16 version bits, index
/// offset — the checks the translator's header readers make).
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

/// Serialize the index XML exactly as Fusion writes it: indented, tab indentation, `\n`
/// line ends, no trailing NUL, ending with `</spdindex>` followed by two `\n`. Attribute
/// values (segment names) are XML-escaped.
pub fn write_index_xml(segments: &[SegmentRecord]) -> Vec<u8> {
    let mut out = Vec::new();
    out.extend_from_slice(b"<?xml version=\"1.0\" encoding=\"utf-8\"?>\n");
    out.extend_from_slice(b"<spdindex version=\"0 1\">\n");
    for seg in segments {
        out.extend_from_slice(b"\t<spdentry name=\"");
        push_escaped(out, seg.name.as_bytes());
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
pub fn parse_index_xml(xml: &[u8]) -> Result<Vec<IndexEntry>> {
    let text = std::str::from_utf8(xml).map_err(|_| SpdError::BadIndex("index is not UTF-8"))?;
    let mut entries = Vec::new();
    let mut rest = text;
    while let Some(pos) = rest.find("<spdentry") {
        let after = &rest[pos + "<spdentry".len()..];
        let name = attr(after, "name").ok_or(SpdError::BadIndex("spdentry without name"))?;
        let Some(close) = after.find('>') else {
            return Err(SpdError::BadIndex("unterminated spdentry tag"));
        };
        let body = &after[close + 1..];
        let end = body
            .find("</spdentry>")
            .ok_or(SpdError::BadIndex("spdentry without close tag"))?;
        let (off, csize, dsize, hash) = integer_children(&body[..end])?;
        entries.push(IndexEntry {
            name,
            offset: off,
            csize,
            dsize,
            hash,
        });
        rest = &after[end + "</spdentry>".len()..];
    }
    if entries.is_empty() {
        return Err(SpdError::BadIndex("no spdentry records"));
    }
    Ok(entries)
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

/// Read the `off`/`csize`/`dsize`/`hash` integer children of an entry body.
fn integer_children(body: &str) -> Result<(u64, u64, u64, u64)> {
    let mut off = None;
    let mut csize = None;
    let mut dsize = None;
    let mut hash = None;
    for tag in ["off", "csize", "dsize", "hash"] {
        let open = format!("<{tag}");
        let Some(pos) = body.find(&open) else {
            return Err(SpdError::BadIndex("entry missing an integer child"));
        };
        let close = body[pos..]
            .find('>')
            .ok_or(SpdError::BadIndex("unterminated child tag"))?;
        let text_start = pos + close + 1;
        let text_end = body[text_start..]
            .find(&format!("</{tag}>"))
            .ok_or(SpdError::BadIndex("child without close tag"))?;
        let text = body[text_start..text_start + text_end].trim();
        let value: u64 = text
            .parse()
            .map_err(|_| SpdError::BadIndex("non-integer child value"))?;
        match tag {
            "off" => off = Some(value),
            "csize" => csize = Some(value),
            "dsize" => dsize = Some(value),
            _ => hash = Some(value),
        }
    }
    Ok((off.unwrap(), csize.unwrap(), dsize.unwrap(), hash.unwrap()))
}

/// Inflate a zlib stream, requiring the exact recorded output size when known.
fn inflate_zlib(stored: &[u8], exact: Option<u64>) -> Result<Vec<u8>> {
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
        if let Some(limit) = exact
            && out.len() as u64 > limit
        {
            return Err(SpdError::Corrupt("inflated past recorded dsize"));
        }
    }
    if let Some(limit) = exact
        && out.len() as u64 != limit
    {
        return Err(SpdError::Corrupt(
            "inflated size differs from recorded dsize",
        ));
    }
    Ok(out)
}

/// Read a whole container (§3.7 steps 1–3).
pub fn read(data: &[u8]) -> Result<SpdFile> {
    let header = parse_header(data)?;
    let off = header.index_offset as usize;
    let csize = header.index_csize as usize;
    if off + csize > data.len() {
        return Err(SpdError::Truncated("index segment"));
    }
    let stored_index = &data[off..off + csize];
    let actual = checksum::checksum(stored_index);
    if actual != header.index_checksum {
        return Err(SpdError::IndexChecksumMismatch {
            expected: header.index_checksum,
            actual,
        });
    }
    let index_xml = inflate_zlib(stored_index, None)?;
    let entries = parse_index_xml(&index_xml)?;

    let mut segments = Vec::with_capacity(entries.len());
    for entry in entries {
        let o = entry.offset as usize;
        let c = entry.csize as usize;
        if o + c > data.len() {
            return Err(SpdError::Truncated("segment"));
        }
        let stored = &data[o..o + c];
        let actual = checksum::checksum(stored);
        if actual != entry.hash {
            return Err(SpdError::SegmentChecksumMismatch {
                name: entry.name.clone(),
                expected: entry.hash,
                actual,
            });
        }
        let payload = if entry.dsize == 0 {
            stored.to_vec()
        } else {
            inflate_zlib(stored, Some(entry.dsize))?
        };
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

/// Writer options.
#[derive(Debug, Clone, Default)]
pub struct WriterOptions {
    /// zlib compression level for every segment and the index. The default level (6)
    /// reproduces the shipped `prism_library.spdc` byte-for-byte: a default-level rewrite
    /// of that file is identical to the original (verified 2026-12-21, both segments;
    /// only level 6 matches — other levels differ). The shipped `library.spdc` streams
    /// (header byte `78 01`) are not reproducible by this backend at any level — see
    /// UNCERTAIN.md U-SP-1.
    pub level: flate2::Compression,
}

/// A segment as the writer takes it: name, payload bytes, and whether to compress.
#[derive(Debug, Clone)]
pub struct WriteSegment<'a> {
    /// Segment name recorded in the index.
    pub name: &'a str,
    /// Payload bytes. When `dsize` is 0 the writer stores them as is; otherwise the writer
    /// compresses them and records the inflated length (including any trailing NUL the
    /// caller appended).
    pub payload: &'a [u8],
    /// Inflated length to record; 0 stores the payload as is.
    pub dsize: u64,
}

/// Write a whole container: segments at 16-byte-aligned offsets, the compressed index last,
/// and the header patched in place (the exporter's finalization step).
pub fn write(segments: &[WriteSegment<'_>], options: &WriterOptions) -> Vec<u8> {
    use flate2::write::ZlibEncoder;
    use std::io::Write;

    let mut out = vec![0u8; HEADER_SIZE as usize];
    let mut records = Vec::with_capacity(segments.len());
    let mut pos = HEADER_SIZE;
    for seg in segments {
        let stored = if seg.dsize == 0 {
            seg.payload.to_vec()
        } else {
            let mut enc = ZlibEncoder::new(Vec::new(), options.level);
            enc.write_all(seg.payload).expect("write to Vec");
            enc.finish().expect("finish zlib")
        };
        let hash = checksum::checksum(&stored);
        let offset = pos;
        out.resize(offset as usize + stored.len(), 0);
        out[offset as usize..offset as usize + stored.len()].copy_from_slice(&stored);
        records.push(SegmentRecord {
            name: seg.name.to_string(),
            offset,
            csize: stored.len() as u64,
            dsize: seg.dsize,
            hash,
        });
        pos = offset + stored.len() as u64;
        pos = pos.div_ceil(ALIGNMENT) * ALIGNMENT;
    }

    // Index last.
    let index_xml = write_index_xml(&records);
    let mut enc = ZlibEncoder::new(Vec::new(), options.level);
    enc.write_all(&index_xml).expect("write to Vec");
    let stored_index = enc.finish().expect("finish zlib");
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
    out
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
                    dsize: doc0.len() as u64,
                },
                WriteSegment {
                    name: "__spd_binaries__.xml",
                    payload: doc1,
                    dsize: 0,
                },
            ],
            &WriterOptions::default(),
        )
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
        // Nonzero low 16 version bits.
        let mut bad = data.clone();
        bad[4] |= 1;
        assert!(matches!(
            parse_header(&bad),
            Err(SpdError::UnsupportedVersion(_))
        ));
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
        // tests/fixtures.rs, skipped without CW_TEST_SPDC_DIR). The vector below is the
        // stored 221-byte compressed index of prism_library.spdc.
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
        const STORED_INDEX_HEX: &str = concat!(
            "789c8591d18ac32010459f9baf10dfb79a74d42998f45324db4c5aa1352566977",
            "6bf7e55d85d285df23020f71e8639680ff7eb857dd21cfd145a5e6f2567148ed3e",
            "0c3a9e51fcbf886fcd05536de5232d0fd0f95ace65db5c90d85657eb0d05fa9",
            "e5cea5c015d6b96d5a9ea18d9dc6912d8f5b027c58e84433ef00ad4871a98fd1",
            "7fd133a0f4ae69ac285da1865714800469ac187eb1731fcfcf546d767ba32428",
            "89660f8869941599cc0ee247e25fa1771ffad9535c714a2723ac68e553f4aa96",
            "961a9a352bd0a811920e2a83601498974ee55dbea4abaa6fdded9a93",
        );
        let expected: Vec<u8> = (0..STORED_INDEX_HEX.len())
            .step_by(2)
            .map(|i| u8::from_str_radix(&STORED_INDEX_HEX[i..i + 2], 16).unwrap())
            .collect();
        assert_eq!(compressed.len(), expected.len());
        assert_eq!(compressed, expected);
        // And the whole-file writer emits the same 78 9c stream header at level 6.
        let data = write(
            &[WriteSegment {
                name: "x",
                payload: b"the quick brown fox jumps over the lazy dog",
                dsize: 43,
            }],
            &WriterOptions {
                level: flate2::Compression::new(6),
            },
        );
        assert_eq!(data[48..50], [0x78, 0x9c]);
    }
}
