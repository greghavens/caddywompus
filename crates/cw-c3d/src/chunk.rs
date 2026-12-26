//! Chunking rules and the per-chunk codec.
//!
//! The section id picks the chunking rule: `blob/*` sections split into
//! [`crate::BLOB_SUBCHUNK`] sub-chunks so a changed tail does not rewrite the whole blob,
//! `segment/*/records` sections split into [`crate::RECORD_GROUP`] record groups so an
//! append-only timeline changes only the last group, and every other (index) section is one
//! chunk. Chunks below [`crate::STORED_MAX`] bytes are stored uncompressed and flagged; a
//! caller can force that choice per chunk (see [`crate::Container::set_section_chunks`]).
//!
//! Splitting is by size only: the container sees opaque bytes and cannot detect record
//! boundaries. A mapping layer that needs record-aligned groups passes its own pieces through
//! [`crate::Container::set_section_chunks`], which stores them exactly as given and in order.

use crate::error::{Error, Result};
use crate::{
    BLOB_SUBCHUNK, FLAG_STORED, MAX_CHUNK_DECOMP, RECORD_GROUP, STORED_MAX, ZSTD_LEVEL,
    inflate_bound,
};

/// The chunk size a section splits into under its id's rule.
///
/// `blob/*` sections split into [`crate::BLOB_SUBCHUNK`] pieces, `segment/*/records` into
/// [`crate::RECORD_GROUP`] pieces, and every other section is one chunk (no split).
#[must_use]
pub fn split_step(id: &str) -> usize {
    if id.starts_with("blob/") {
        BLOB_SUBCHUNK
    } else if id.starts_with("segment/") && id.ends_with("/records") {
        RECORD_GROUP
    } else {
        usize::MAX
    }
}

/// Per-chunk codec choice for caller-supplied chunks
/// (see [`crate::Container::set_section_chunks`]).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum ChunkCodec {
    /// Default policy: stored below [`crate::STORED_MAX`] bytes, zstd at
    /// [`crate::ZSTD_LEVEL`] above.
    #[default]
    Default,
    /// Force the chunk to be stored uncompressed regardless of size.
    Stored,
}

/// The chunk pieces `data` splits into under the rule for section `id`.
///
/// Empty content yields no chunks; a section with no chunks has empty content.
#[must_use]
pub fn split_section<'a>(id: &str, data: &'a [u8]) -> Vec<&'a [u8]> {
    if data.is_empty() {
        return Vec::new();
    }
    data.chunks(split_step(id)).collect()
}

/// Compress one chunk with the default policy: stored when smaller than
/// [`crate::STORED_MAX`], zstd at [`crate::ZSTD_LEVEL`] otherwise. Returns the arena bytes
/// and the chunk flags.
///
/// # Errors
///
/// [`Error::Compress`] if the compressor reports an internal error (not expected in practice).
pub fn compress_chunk(data: &[u8]) -> Result<(Vec<u8>, u8)> {
    compress_chunk_with(data, false)
}

/// Compress one chunk with an explicit codec choice: `stored` forces the chunk to be kept
/// raw (flagged, arena bytes are the content) regardless of [`crate::STORED_MAX`]; otherwise
/// the default policy applies.
///
/// # Errors
///
/// [`Error::Compress`] if the compressor reports an internal error (not expected in practice).
pub fn compress_chunk_with(data: &[u8], stored: bool) -> Result<(Vec<u8>, u8)> {
    if stored || data.len() < STORED_MAX {
        return Ok((data.to_vec(), FLAG_STORED));
    }
    zstd::bulk::compress(data, ZSTD_LEVEL)
        .map(|comp| (comp, 0))
        .map_err(|_| Error::Compress)
}

/// Decompress and verify one chunk. `comp` is the arena slice the reference points at;
/// `uncomp_len`, `flags` and `hash` are the reference's declared values.
///
/// Decompression is bounded three ways: the declared length is checked against the absolute
/// per-chunk cap ([`crate::MAX_CHUNK_DECOMP`]) and against the provable expansion limit of
/// the compressed bytes, and decoding is capped at the checked declared length, so the
/// decoder never allocates or produces more than the reference declares. The decoded output
/// is verified against the declared length and the content hash.
///
/// # Errors
///
/// [`Error::TooMany`] if the declared length exceeds the absolute cap, [`Error::Corrupt`] if
/// the zstd data is malformed, exceeds the expansion bound, or produces more than declared,
/// [`Error::SizeMismatch`] if the decoded length differs from the declaration, and
/// [`Error::BadHash`] if the content does not hash to the declared value.
pub fn decompress_chunk(
    comp: &[u8],
    uncomp_len: u64,
    flags: u8,
    hash: &[u8; 32],
) -> Result<Vec<u8>> {
    if uncomp_len > MAX_CHUNK_DECOMP {
        return Err(Error::TooMany {
            what: "chunk content",
            found: uncomp_len,
            max: MAX_CHUNK_DECOMP,
        });
    }
    let out = if flags & FLAG_STORED != 0 {
        if comp.len() as u64 != uncomp_len {
            return Err(Error::SizeMismatch {
                expected: uncomp_len,
                actual: comp.len() as u64,
            });
        }
        comp.to_vec()
    } else {
        let bound = inflate_bound(comp.len());
        if uncomp_len > bound as u64 {
            return Err(Error::Corrupt(
                "declared size exceeds the decompression bound",
            ));
        }
        // Cap the decode at the checked declared length: a frame whose real content is
        // larger than declared fails here instead of allocating or growing past it.
        zstd::bulk::decompress(comp, uncomp_len as usize)
            .map_err(|_| Error::Corrupt("zstd chunk"))?
    };
    if out.len() as u64 != uncomp_len {
        return Err(Error::SizeMismatch {
            expected: uncomp_len,
            actual: out.len() as u64,
        });
    }
    if blake3::hash(&out).as_bytes() != hash {
        return Err(Error::BadHash("chunk content"));
    }
    Ok(out)
}
