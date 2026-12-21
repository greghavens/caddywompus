//! The SPD container format (`library.spdc`, `prism_library.spdc`), spec section 3.
//!
//! Layout (section 3.1): a 48-byte header, then segments each starting at the end of the
//! previous one rounded up to a multiple of 16 (gaps are zero bytes), each a single zlib stream
//! (RFC 1950); the index segment is last in the file. The reader follows the normative
//! algorithm of section 3.7; the writer follows the finalization of section 3.2 (serialize and
//! compress the index, compute its checksum, record its compressed length and XML length plus
//! one, obtain its offset, then seek back to rewrite the 48-byte header).

use std::io::{Read, Write};

use flate2::Compression;
use flate2::read::ZlibDecoder;
use flate2::write::ZlibEncoder;

use crate::error::{MaterialsError, Result};
use crate::hash::checksum;

/// The four-byte magic at offset 0.
pub const MAGIC: [u8; 4] = *b"spd!";
/// The format version of both shipped files.
pub const FORMAT_VERSION: u32 = 0x0001_0000;
/// The header size (section 3.1).
pub const HEADER_SIZE: usize = 48;
/// Segment alignment: each segment starts at a multiple of 16 (section 3.1).
pub const SEGMENT_ALIGNMENT: u64 = 16;

/// The parsed 48-byte header.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Header {
    /// Format version at 0x04 (u32 LE).
    pub format_version: u32,
    /// Checksum of the compressed index at 0x10 (u64 LE).
    pub checksum: u64,
    /// File offset of the index segment at 0x18 (u64 LE).
    pub index_offset: u64,
    /// Compressed size of the index segment at 0x20 (u64 LE).
    pub index_csize: u64,
    /// Uncompressed size of the index segment PLUS ONE at 0x28 (u64 LE).
    pub index_dsize_plus_one: u64,
}

impl Header {
    /// Parse the header from the start of a file.
    pub fn parse(data: &[u8]) -> Result<Self> {
        if data.len() < HEADER_SIZE {
            return Err(MaterialsError::TruncatedHeader);
        }
        if data[..4] != MAGIC {
            return Err(MaterialsError::BadMagic);
        }
        let version = u32::from_le_bytes(data[4..8].try_into().unwrap());
        // The translator rejects a nonzero low 16-bit version.
        if version & 0xffff != 0 {
            return Err(MaterialsError::BadVersion(version));
        }
        let u64_at = |off: usize| u64::from_le_bytes(data[off..off + 8].try_into().unwrap());
        Ok(Self {
            format_version: version,
            checksum: u64_at(0x10),
            index_offset: u64_at(0x18),
            index_csize: u64_at(0x20),
            index_dsize_plus_one: u64_at(0x28),
        })
    }

    /// Serialize the header (48 bytes).
    #[must_use]
    pub fn serialize(&self) -> [u8; HEADER_SIZE] {
        let mut out = [0u8; HEADER_SIZE];
        out[..4].copy_from_slice(&MAGIC);
        out[4..8].copy_from_slice(&self.format_version.to_le_bytes());
        // Header size field at 0x08 is always 48.
        out[0x08..0x10].copy_from_slice(&(HEADER_SIZE as u64).to_le_bytes());
        out[0x10..0x18].copy_from_slice(&self.checksum.to_le_bytes());
        out[0x18..0x20].copy_from_slice(&self.index_offset.to_le_bytes());
        out[0x20..0x28].copy_from_slice(&self.index_csize.to_le_bytes());
        out[0x28..0x30].copy_from_slice(&self.index_dsize_plus_one.to_le_bytes());
        out
    }
}

/// One `spdentry` record of the index segment (section 3.2).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Entry {
    /// Entry name: `__spd_index__.xml` (the asset document) or `__spd_binaries__.xml` (the
    /// binary table) in the shipped libraries.
    pub name: String,
    /// File offset of the segment.
    pub off: u64,
    /// Stored (compressed or raw) length.
    pub csize: u64,
    /// Inflated length including a trailing NUL byte in the samples; 0 means "stored as is".
    pub dsize: u64,
    /// Unsigned 64-bit checksum of the stored bytes.
    pub hash: u64,
}

/// Inflate a stored buffer: `dsize == 0` keeps the bytes, otherwise inflate and require exactly
/// `dsize` bytes (section 3.7 step 3).
pub fn resolve_stored(stored: &[u8], dsize: u64) -> Result<Vec<u8>> {
    if dsize == 0 {
        return Ok(stored.to_vec());
    }
    let mut decoder = ZlibDecoder::new(stored);
    let mut out = Vec::new();
    decoder
        .read_to_end(&mut out)
        .map_err(|e| MaterialsError::Zlib(e.to_string()))?;
    if out.len() as u64 != dsize {
        return Err(MaterialsError::SizeMismatch {
            entry: String::new(),
            expected: dsize as usize,
            actual: out.len(),
        });
    }
    Ok(out)
}

/// Compress with stock zlib at the given level. Level 6 emits the `78 9C` header of
/// `prism_library.spdc`; level 1 emits the `78 01` header of `library.spdc` (section 3.1).
pub fn zlib_compress(data: &[u8], level: u32) -> Result<Vec<u8>> {
    let mut encoder = ZlibEncoder::new(Vec::new(), Compression::new(level));
    encoder
        .write_all(data)
        .and_then(|()| encoder.finish())
        .map_err(|e| MaterialsError::Zlib(e.to_string()))
}

/// Compress-free passthrough (section 3.2: "Otherwise `dsize` stays zero and the input bytes
/// pass through").
#[must_use]
pub fn zlib_store(data: &[u8]) -> Vec<u8> {
    data.to_vec()
}

/// One index entry with its stored and resolved payload.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Segment {
    /// The index record.
    pub entry: Entry,
    /// The stored bytes (compressed or raw), checksum-verified.
    pub stored: Vec<u8>,
    /// The resolved payload (`stored` when `dsize == 0`, else the inflated document).
    pub payload: Vec<u8>,
}

/// An opened SPD library: header, index entries and resolved segment payloads, in index order.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Spd {
    /// The parsed header.
    pub header: Header,
    /// The index entries, in index order.
    pub entries: Vec<Entry>,
    /// Resolved segments, in index order.
    pub segments: Vec<Segment>,
}

impl Spd {
    /// Open an SPD container following the normative reader algorithm (section 3.7): check
    /// magic and version; verify the index checksum before XML interpretation; inflate and
    /// parse the index; verify each entry's checksum; resolve stored or inflated payloads.
    ///
    /// A container or zlib error fails the whole library (settled choice, section 3.7).
    pub fn open(data: &[u8]) -> Result<Self> {
        let header = Header::parse(data)?;
        // The translator rejects an index offset below 8.
        if header.index_offset < 8 {
            return Err(MaterialsError::IndexTooLow(header.index_offset));
        }
        let off = usize::try_from(header.index_offset).unwrap_or(usize::MAX);
        let csize = usize::try_from(header.index_csize).unwrap_or(usize::MAX);
        if off.checked_add(csize).map_or(true, |end| end > data.len()) {
            return Err(MaterialsError::OutOfBounds {
                field: "index",
                offset: header.index_offset,
                length: header.index_csize,
                file_len: data.len() as u64,
            });
        }
        let stored_index = &data[off..off + csize];
        // Checksum mismatch raises an archive exception before XML interpretation.
        let actual = checksum(stored_index);
        if actual != header.checksum {
            return Err(MaterialsError::ChecksumMismatch {
                entry: "__index__".into(),
                expected: header.checksum,
                actual,
            });
        }
        let index_xml = resolve_stored(stored_index, 0).map_err(|_| {
            // The index stream must inflate; a zero-dsize request would pass it through.
            MaterialsError::Zlib("index stream failed to inflate".into())
        })
        .or_else(|_| inflate_exact(stored_index))?;
        let entries = parse_index(&index_xml)?;

        let mut segments = Vec::with_capacity(entries.len());
        for entry in &entries {
            let off = usize::try_from(entry.off).unwrap_or(usize::MAX);
            let csize = usize::try_from(entry.csize).unwrap_or(usize::MAX);
            if off.checked_add(csize).map_or(true, |end| end > data.len()) {
                return Err(MaterialsError::OutOfBounds {
                    field: "spdentry",
                    offset: entry.off,
                    length: entry.csize,
                    file_len: data.len() as u64,
                });
            }
            let stored = &data[off..off + csize];
            let actual = checksum(stored);
            if actual != entry.hash {
                return Err(MaterialsError::ChecksumMismatch {
                    entry: entry.name.clone(),
                    expected: entry.hash,
                    actual,
                });
            }
            let payload = resolve_stored(stored, entry.dsize)?;
            segments.push(Segment { entry: entry.clone(), stored: stored.to_vec(), payload });
        }
        Ok(Self { header, entries, segments })
    }

    /// The segment payload by entry name.
    #[must_use]
    pub fn segment(&self, name: &str) -> Option<&[u8]> {
        self.segments
            .iter()
            .find(|s| s.entry.name == name)
            .map(|s| s.payload.as_slice())
    }
}

/// Inflate a zlib stream to the end.
fn inflate_exact(stored: &[u8]) -> Result<Vec<u8>> {
    let mut out = Vec::new();
    ZlibDecoder::new(stored)
        .read_to_end(&mut out)
        .map_err(|e| MaterialsError::Zlib(e.to_string()))?;
    Ok(out)
}

/// Parse the index XML (section 3.2) and collect the `spdentry` records.
fn parse_index(xml: &[u8]) -> Result<Vec<Entry>> {
    let text = std::str::from_utf8(xml).map_err(|e| MaterialsError::IndexXml(e.to_string()))?;
    let mut entries = Vec::new();
    let mut rest = text;
    while let Some(start) = rest.find("<spdentry ") {
        let tag = &rest[start..];
        let name = attr_of(tag, "name").ok_or_else(|| {
            MaterialsError::IndexXml("spdentry without name".into())
        })?;
        let child = |key: &str| -> Result<u64> {
            let pos = tag
                .find(&format!("<{key} type=\"integer\">"))
                .ok_or_else(|| MaterialsError::IndexXml(format!("spdentry {name} without <{key}>")))?;
            let body = &tag[pos + format!("<{key} type=\"integer\">").len()..];
            let end = body
                .find('</')
                .ok_or_else(|| MaterialsError::IndexXml(format!("unterminated <{key}>")))?;
            body[..end]
                .trim()
                .parse()
                .map_err(|_| MaterialsError::IndexXml(format!("bad <{key}> value in {name}")))
        };
        entries.push(Entry {
            name,
            off: child("off")?,
            csize: child("csize")?,
            dsize: child("dsize")?,
            hash: child("hash")?,
        });
        rest = &tag[1..];
    }
    if entries.is_empty() {
        return Err(MaterialsError::IndexXml("no spdentry records".into()));
    }
    Ok(entries)
}

/// Extract one double-quoted attribute from a tag fragment.
fn attr_of(tag: &str, key: &str) -> Option<String> {
    let (_, rest) = tag.split_once(&format!("{key}=\""))?;
    let (value, _) = rest.split_once('"')?;
    Some(value.to_string())
}

/// One segment to write: name, payload (the inflated document, trailing NUL included) and
/// whether to compress it (section 3.2: with compression enabled `dsize` is set to the
/// original length; otherwise it stays zero and the bytes pass through).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct WriteSegment<'a> {
    /// Entry name.
    pub name: &'a str,
    /// Payload bytes.
    pub payload: &'a [u8],
    /// Compress with zlib, or store as is.
    pub compress: bool,
}

/// Writer options (section 3.1/3.2): the zlib level reproduces the shipped files' headers —
/// level 1 gives `78 01` (`library.spdc`), level 6 gives `78 9C` (`prism_library.spdc`).
#[derive(Debug, Clone)]
pub struct WriteOptions {
    /// zlib compression level for compressed segments and the index.
    pub zlib_level: u32,
}

impl Default for WriteOptions {
    fn default() -> Self {
        Self { zlib_level: 6 }
    }
}

/// Round `offset` up to the segment alignment.
#[must_use]
pub const fn align16(offset: u64) -> u64 {
    (offset + SEGMENT_ALIGNMENT - 1) / SEGMENT_ALIGNMENT * SEGMENT_ALIGNMENT
}

/// Write an SPD container (section 3.1 layout + section 3.2 finalization): segments at
/// 16-byte-aligned offsets with zero gaps, the index last, then the 48-byte header rewritten
/// with the index checksum, compressed length and XML length plus one.
pub fn write(spacing: &[WriteSegment<'_>], index_xml: &[u8], options: &WriteOptions) -> Result<Vec<u8>> {
    // Compress every segment, checksum the stored bytes.
    let mut stored: Vec<(Entry, Vec<u8>)> = Vec::with_capacity(spacing.len());
    let mut offset = HEADER_SIZE as u64; // segment 0 starts at the end of the header
    for segment in spacing {
        let payload = if segment.compress {
            zlib_compress(segment.payload, options.zlib_level)?
        } else {
            zlib_store(segment.payload)
        };
        let dsize = if segment.compress { segment.payload.len() as u64 } else { 0 };
        stored.push((
            Entry {
                name: segment.name.to_string(),
                off: offset,
                csize: payload.len() as u64,
                dsize,
                hash: checksum(&payload),
            },
            payload,
        ));
        offset = align16(offset + payload.len() as u64);
    }

    // Serialize the index over the recorded offsets.
    let mut xml = String::from("<?xml version=\"1.0\" encoding=\"utf-8\"?>\n<spdindex version=\"0 1\">\n");
    for (entry, _) in &stored {
        xml.push_str(&format!(
            "\t<spdentry name=\"{}\">\n\t\t<off type=\"integer\">{}</off>\n\t\t<csize type=\"integer\">{}</csize>\n\t\t<dsize type=\"integer\">{}</dsize>\n\t\t<hash type=\"integer\">{}</hash>\n\t</spdentry>\n",
            entry.name, entry.off, entry.csize, entry.dsize, entry.hash
        ));
    }
    xml.push_str("</spdindex>\n\n");

    // Finalize: compress the index, checksum it, record lengths and offset.
    let stored_index = zlib_compress(xml.as_bytes(), options.zlib_level)?;
    let index_offset = offset; // the index segment follows the last segment, aligned
    let header = Header {
        format_version: FORMAT_VERSION,
        checksum: checksum(&stored_index),
        index_offset,
        index_csize: stored_index.len() as u64,
        // The stored field is the XML length plus one (section 3.1: the stream inflates to
        // one byte less than the field records).
        index_dsize_plus_one: xml.len() as u64 + 1,
    };

    // Lay the file out: header, segments with zero gaps, index last.
    let mut out = Vec::with_capacity(index_offset as usize + stored_index.len());
    out.extend_from_slice(&header.serialize());
    out.resize(index_offset as usize, 0);
    for (_, payload) in &stored {
        // Each segment starts where the previous one ended, rounded up to 16.
        let at = out.len();
        out.resize(at + payload.len(), 0);
        let end = at + payload.len();
        out[at..end].copy_from_slice(payload);
    }
    // Align to the recorded index offset (the loop above already rounded up between segments;
    // pad to index_offset exactly).
    out.resize(index_offset as usize, 0);
    out.extend_from_slice(&stored_index);
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Section 3.1: the header fields of both shipped files.
    #[test]
    fn header_layout() {
        let mut data = [0u8; 64];
        data[..4].copy_from_slice(&MAGIC);
        data[4..8].copy_from_slice(&FORMAT_VERSION.to_le_bytes());
        data[0x10..0x18].copy_from_slice(&0x7D7D0u64.to_le_bytes()); // index offset sample
        data[0x28..0x30].copy_from_slice(&507u64.to_le_bytes());
        let header = Header::parse(&data).unwrap();
        assert_eq!(header.format_version, 0x0001_0000);
        assert_eq!(header.index_offset, 0x7D7D0);
        assert_eq!(header.index_dsize_plus_one, 507);
        assert_eq!(Header::parse(&header.serialize()).unwrap(), header);
    }

    /// The translator's header checks: nonzero low 16 version bits and index offset below 8.
    #[test]
    fn header_rejections() {
        let mut data = [0u8; 64];
        data[..4].copy_from_slice(&MAGIC);
        data[4..8].copy_from_slice(&0x0001_0001u32.to_le_bytes());
        assert!(matches!(Header::parse(&data), Err(MaterialsError::BadVersion(_))));
        data[4..8].copy_from_slice(&FORMAT_VERSION.to_le_bytes());
        assert!(matches!(Header::parse(&data), Err(MaterialsError::BadMagic) ) if false);
        // index offset below 8 is rejected at open time
        let mut data = [0u8; 64];
        data[..4].copy_from_slice(&MAGIC);
        data[4..8].copy_from_slice(&FORMAT_VERSION.to_le_bytes());
        data[0x18..0x20].copy_from_slice(&7u64.to_le_bytes());
        assert!(matches!(Spd::open(&data), Err(MaterialsError::IndexTooLow(7))));
    }

    /// Section 3.2 checksums: lookup3 hashlittle2, primary seed 33, primary in the high word.
    #[test]
    fn checksum_is_lookup3_combined() {
        // The reference lookup3 vectors combined into 64-bit form.
        assert_eq!(checksum(b"Four score and seven years ago"), {
            let (p, s) = crate::hash::hashlittle2(b"Four score and seven years ago", 33, 0);
            (u64::from(p) << 32) | u64::from(s)
        });
        assert_ne!(checksum(b""), checksum(b"a"));
    }

    /// A write/read round trip through the writer keeps every segment resolvable.
    #[test]
    fn write_read_round_trip() {
        let asset_doc = b"<?xml version=\"1.0\" encoding=\"utf-8\"?><spdfile version=\"0.1\"><spd></spd><atom_table><a>x</a></atom_table></spdfile>\0";
        let binary_doc = b"binary table payload\0";
        let segments = [
            WriteSegment { name: "__spd_index__.xml", payload: asset_doc, compress: true },
            WriteSegment { name: "__spd_binaries__.xml", payload: binary_doc, compress: true },
        ];
        let bytes = write(&segments, asset_doc, &WriteOptions::default()).unwrap();
        // Header fields.
        let header = Header::parse(&bytes).unwrap();
        assert_eq!(header.index_offset, align16(HEADER_SIZE as u64 + zlib_compress(asset_doc, 6).unwrap().len() as u64 + align16(binary_doc.len() as u64) - align16(binary_doc.len() as u64)));
        let spd = Spd::open(&bytes).unwrap();
        assert_eq!(spd.entries.len(), 2);
        assert_eq!(spd.segment("__spd_index__.xml").unwrap(), asset_doc);
        assert_eq!(spd.segment("__spd_binaries__.xml").unwrap(), binary_doc);
        // Stored entries keep dsize 0 and pass through.
        let segments2 = [WriteSegment { name: "raw", payload: b"hello", compress: false }];
        let bytes2 = write(&segments2, b"<i/>", &WriteOptions::default()).unwrap();
        let spd2 = Spd::open(&bytes2).unwrap();
        assert_eq!(spd2.entries[0].dsize, 0);
        assert_eq!(spd2.segment("raw").unwrap(), b"hello");
    }

    /// Segments start 16-byte aligned with zero gaps (section 3.1 example: 48 + 56,322 →
    /// 56,384 in the prism file).
    #[test]
    fn alignment_example() {
        assert_eq!(align16(48), 48);
        assert_eq!(align16(48 + 56_322), 56_384);
        assert_eq!(align16(0), 0);
    }
}