//! The TSS container: several TSM surfaces in one file (§5.1
//! `addByTSMFile` with a `.tss` file).
//!
//! A TSS file starts with the eight-byte tag [`TSS_TAG`], followed by a
//! sequence of blocks. Every integer is a 64-bit little-endian value; there
//! is no alignment, padding or checksum. A block is:
//!
//! * the marker [`BLOCK_MARKER`] (LF, `BLOCK:`, LF);
//! * an eight-byte name, eight reserved bytes (written as zero) and the data
//!   size `S`;
//! * `S` bytes of data;
//! * `S` again, as a trailer that must equal the header's size.
//!
//! A name of seven characters or fewer is padded with `-` to seven and ends
//! in LF (`TSM----\n`); a longer one is cut to its first eight characters
//! (`TSPLINES`). The blocks are:
//!
//! * `TSM` and `TSPLINES`: the data is one TSM text, which must start with
//!   the TSM tag;
//! * `TSMZ`: the data is the text's length `U` followed by a zlib stream of
//!   it; `U` above [`MAX_TSM_BYTES`] or a stream that does not inflate to
//!   exactly `U` bytes is refused;
//! * `CNW` and `CNWZ`: curve networks, never loaded as surfaces;
//! * `INDEX`: always the last block, an array of 24-byte entries (name,
//!   reserved, absolute offset of that block's marker) listing every block
//!   in file order, its own entry last.
//!
//! The reader scans the blocks from the tag on and loads every `TSM`,
//! `TSPLINES` and `TSMZ` block in file order; the stored index does not
//! drive the load. Damage is skipped: stray bytes before a marker, a block
//! that runs past the end of the file or whose trailer does not match its
//! size, and any entry that fails to read. The read fails only when the tag
//! is wrong or no surface loads.

use std::io::{Read, Write};

use flate2::Compression;
use flate2::read::ZlibDecoder;
use flate2::write::ZlibEncoder;

use crate::tsm::{MAX_TSM_BYTES, TSM_TAG, TsmError, TsmErrorKind, TsmSurface, read_tsm, write_tsm};

/// The tag a TSS file starts with.
pub const TSS_TAG: [u8; 8] = *b"#TSS0001";

/// The marker that opens every block.
pub const BLOCK_MARKER: [u8; 8] = *b"\nBLOCK:\n";

/// The size of a block's name, reserved field and size field.
const HEADER_BYTES: usize = 24;

/// The size of one index entry.
const INDEX_ENTRY_BYTES: usize = 24;

/// A block name as stored: up to seven characters padded with `-` and
/// ended by LF, or the first eight characters of a longer name.
#[must_use]
pub fn block_name(name: &str) -> [u8; 8] {
    let bytes = name.as_bytes();
    let mut out = [b'-'; 8];
    if bytes.len() <= 7 {
        out[..bytes.len()].copy_from_slice(bytes);
        out[7] = b'\n';
    } else {
        out.copy_from_slice(&bytes[..8]);
    }
    out
}

/// The name of a stored block name: the LF and the `-` padding removed.
fn stored_name(raw: &[u8]) -> String {
    let raw = raw.strip_suffix(b"\n").unwrap_or(raw);
    let end = raw.iter().rposition(|&b| b != b'-').map_or(0, |i| i + 1);
    String::from_utf8_lossy(&raw[..end]).into_owned()
}

fn u64_at(bytes: &[u8], at: usize) -> Option<u64> {
    let field = bytes.get(at..at.checked_add(8)?)?;
    Some(u64::from_le_bytes(field.try_into().expect("eight bytes")))
}

/// One block found by the scan: its name and its data.
struct Block<'a> {
    name: String,
    data: &'a [u8],
}

/// Scans the blocks after the tag in file order, skipping damage.
fn scan(bytes: &[u8]) -> Vec<Block<'_>> {
    let mut blocks = Vec::new();
    let mut at = TSS_TAG.len();
    while at < bytes.len() {
        // Stray bytes before the next marker are skipped.
        let Some(found) = bytes[at..]
            .windows(BLOCK_MARKER.len())
            .position(|w| w == BLOCK_MARKER)
        else {
            break;
        };
        let marker = at + found;
        let header = marker + BLOCK_MARKER.len();
        let data_start = header + HEADER_BYTES;
        let block = u64_at(bytes, header + 16).and_then(|size| {
            let size = usize::try_from(size).ok()?;
            let data_end = data_start.checked_add(size)?;
            let trailer = u64_at(bytes, data_end)?;
            (trailer == size as u64).then_some((size, data_end))
        });
        match block {
            Some((_, data_end)) => {
                blocks.push(Block {
                    name: stored_name(&bytes[header..header + 8]),
                    data: &bytes[data_start..data_end],
                });
                at = data_end + 8;
            }
            // A damaged block: look for the next marker after this one.
            None => at = marker + 1,
        }
    }
    blocks
}

/// The TSM text of a `TSMZ` block, or `None` when it does not inflate to
/// its stored length.
fn inflate(data: &[u8]) -> Option<String> {
    let length = usize::try_from(u64_at(data, 0)?).ok()?;
    if length > MAX_TSM_BYTES {
        return None;
    }
    let mut text = Vec::with_capacity(length);
    ZlibDecoder::new(&data[8..])
        .take(length as u64 + 1)
        .read_to_end(&mut text)
        .ok()?;
    if text.len() != length {
        return None;
    }
    String::from_utf8(text).ok()
}

/// Reads the surfaces of a TSS file's bytes, in file order (see the module
/// docs). A wrong tag is [`TsmErrorKind::BadTag`]; a container from which
/// no surface loads is [`TsmErrorKind::Malformed`].
pub fn read_tss(bytes: &[u8]) -> Result<Vec<TsmSurface>, TsmError> {
    if !bytes.starts_with(&TSS_TAG) {
        return Err(TsmError::new(
            TsmErrorKind::BadTag,
            "unrecognised TSS container tag",
        ));
    }
    let surfaces: Vec<TsmSurface> = scan(bytes)
        .into_iter()
        .filter_map(|block| {
            let text = match block.name.as_str() {
                "TSM" | "TSPLINES" => String::from_utf8(block.data.to_vec()).ok()?,
                "TSMZ" => inflate(block.data)?,
                _ => return None,
            };
            if !text.as_bytes().starts_with(&TSM_TAG) {
                return None;
            }
            read_tsm(&text).ok()
        })
        .collect();
    if surfaces.is_empty() {
        return Err(TsmError::new(
            TsmErrorKind::Malformed,
            "no surface could be loaded from the TSS container",
        ));
    }
    Ok(surfaces)
}

/// Reads a TSS file (see [`read_tss`]). A file that cannot be opened or
/// read is [`TsmErrorKind::Io`].
pub fn read_tss_file(path: &str) -> Result<Vec<TsmSurface>, TsmError> {
    let bytes = std::fs::read(path).map_err(|err| {
        TsmError::new(
            TsmErrorKind::Io,
            format!("the TSS file cannot be read: {err}"),
        )
    })?;
    read_tss(&bytes)
}

/// Writes surfaces as a TSS container: one `TSMZ` block per surface (its
/// TSM text, compressed at zlib level 9), in order, then the index block.
pub fn write_tss(surfaces: &[TsmSurface]) -> Vec<u8> {
    let mut out = TSS_TAG.to_vec();
    let mut index: Vec<([u8; 8], u64)> = Vec::new();
    for surface in surfaces {
        let text = write_tsm(surface);
        let mut data = (text.len() as u64).to_le_bytes().to_vec();
        let mut encoder = ZlibEncoder::new(&mut data, Compression::new(9));
        encoder
            .write_all(text.as_bytes())
            .expect("writing to memory");
        encoder.finish().expect("writing to memory");
        let name = block_name("TSMZ");
        index.push((name, out.len() as u64));
        push_block(&mut out, name, &data);
    }
    let name = block_name("INDEX");
    index.push((name, out.len() as u64));
    let mut data = Vec::with_capacity(index.len() * INDEX_ENTRY_BYTES);
    for (entry, offset) in &index {
        data.extend_from_slice(entry);
        data.extend_from_slice(&[0; 8]);
        data.extend_from_slice(&offset.to_le_bytes());
    }
    push_block(&mut out, name, &data);
    out
}

fn push_block(out: &mut Vec<u8>, name: [u8; 8], data: &[u8]) {
    out.extend_from_slice(&BLOCK_MARKER);
    out.extend_from_slice(&name);
    out.extend_from_slice(&[0; 8]);
    out.extend_from_slice(&(data.len() as u64).to_le_bytes());
    out.extend_from_slice(data);
    out.extend_from_slice(&(data.len() as u64).to_le_bytes());
}

#[cfg(test)]
mod tests {
    use super::*;

    fn surface(degree: u32) -> TsmSurface {
        let mut surface = TsmSurface::new();
        surface.degree = degree;
        surface
    }

    /// A container of uncompressed `TSM` blocks, built byte by byte.
    fn plain(texts: &[&str]) -> Vec<u8> {
        let mut out = TSS_TAG.to_vec();
        let mut index = Vec::new();
        for text in texts {
            index.push((block_name("TSM"), out.len() as u64));
            push_block(&mut out, block_name("TSM"), text.as_bytes());
        }
        index.push((block_name("INDEX"), out.len() as u64));
        let mut data = Vec::new();
        for (name, offset) in &index {
            data.extend_from_slice(name);
            data.extend_from_slice(&[0; 8]);
            data.extend_from_slice(&offset.to_le_bytes());
        }
        push_block(&mut out, block_name("INDEX"), &data);
        out
    }

    #[test]
    fn names_are_padded_or_cut() {
        assert_eq!(&block_name("TSM"), b"TSM----\n");
        assert_eq!(&block_name("INDEX"), b"INDEX--\n");
        assert_eq!(&block_name("TSPLINES"), b"TSPLINES");
        assert_eq!(stored_name(b"TSMZ---\n"), "TSMZ");
        assert_eq!(stored_name(b"TSPLINES"), "TSPLINES");
    }

    #[test]
    fn the_layout_of_two_plain_entries() {
        let (a, b) = (write_tsm(&surface(3)), write_tsm(&surface(1)));
        let bytes = plain(&[&a, &b]);
        let (d1, d2) = (a.len(), b.len());
        assert_eq!(bytes.len(), 0xC8 + d1 + d2);
        assert_eq!(&bytes[0x08..0x10], &BLOCK_MARKER);
        assert_eq!(&bytes[0x10..0x18], b"TSM----\n");
        assert_eq!(u64_at(&bytes, 0x20), Some(d1 as u64));
        assert_eq!(u64_at(&bytes, 0x28 + d1), Some(d1 as u64));
        let index = 0x58 + d1 + d2;
        assert_eq!(&bytes[index + 8..index + 16], b"INDEX--\n");
        assert_eq!(u64_at(&bytes, index + 24), Some(72));
        assert_eq!(u64_at(&bytes, index + 32 + 16), Some(8));
        assert_eq!(u64_at(&bytes, index + 32 + 40), Some(0x30 + d1 as u64));
        assert_eq!(u64_at(&bytes, index + 32 + 64), Some(index as u64));
        assert_eq!(u64_at(&bytes, bytes.len() - 8), Some(72));
        let surfaces = read_tss(&bytes).unwrap();
        assert_eq!(surfaces, [read_tsm(&a).unwrap(), read_tsm(&b).unwrap()]);
    }

    #[test]
    fn compressed_entries_round_trip() {
        let surfaces = [surface(3), surface(1)];
        let bytes = write_tss(&surfaces);
        let data = 8 + BLOCK_MARKER.len() + HEADER_BYTES;
        assert_eq!(&bytes[16..24], b"TSMZ---\n");
        // Level 9 gives the zlib header 78 DA after the length field.
        assert_eq!(&bytes[data + 8..data + 10], &[0x78, 0xDA]);
        let read = read_tss(&bytes).unwrap();
        let expected: Vec<TsmSurface> = surfaces
            .iter()
            .map(|s| read_tsm(&write_tsm(s)).unwrap())
            .collect();
        assert_eq!(read, expected);
    }

    #[test]
    fn damage_and_bad_entries_are_skipped() {
        let good = write_tsm(&surface(3));
        let mut bytes = plain(&["#TS0200\nf 1\n", "not a tsm", &good]);
        // Stray bytes before the index block.
        let at = bytes.len() - (BLOCK_MARKER.len() + HEADER_BYTES + 4 * 24 + 8);
        bytes.splice(at..at, *b"junk");
        assert_eq!(read_tss(&bytes).unwrap(), [read_tsm(&good).unwrap()]);
        // A trailer that does not match its size drops that block.
        let mut damaged = plain(&[&good, &good]);
        let trailer = 0x28 + good.len();
        damaged[trailer] ^= 1;
        assert_eq!(read_tss(&damaged).unwrap().len(), 1);
    }

    #[test]
    fn a_wrong_tag_or_nothing_loaded_fails() {
        assert_eq!(
            read_tss(b"#TS0200\n").unwrap_err().kind(),
            TsmErrorKind::BadTag
        );
        assert_eq!(
            read_tss(&plain(&["#TS0200\nf 1\n"])).unwrap_err().kind(),
            TsmErrorKind::Malformed
        );
        assert_eq!(
            read_tss(&TSS_TAG).unwrap_err().kind(),
            TsmErrorKind::Malformed
        );
    }
}
