//! Chunking rules and the per-chunk codec.
//!
//! The section id picks the chunking rule (design §5): `blob/*` sections split into
//! [`crate::BLOB_SUBCHUNK`] sub-chunks so a changed tail does not rewrite the whole blob,
//! `segment/*/records` sections split into [`crate::RECORD_GROUP`] record groups so an
//! append-only timeline changes only the last group, and every other (index) section is one
//! chunk. Chunks below [`crate::STORED_MAX`] bytes are stored uncompressed and flagged.
//!
//! Splitting is by size only: the container sees opaque bytes and cannot detect record
//! boundaries, so the "or N records, whichever first" alternative of the design is left to
//! the mapping layer (see `UNCERTAIN.md`).

use crate::error::{Error, Result};
use crate::{BLOB_SUBCHUNK, FLAG_STORED, RECORD_GROUP, STORED_MAX, ZSTD_LEVEL, inflate_bound};

/// The chunk pieces `data` splits into under the rule for section `id`.
///
/// Empty content yields no chunks; a section with no chunks has empty content.
#[must_use]
pub fn split_section<'a>(id: &str, data: &'a [u8]) -> Vec<&'a [u8]> {
    if data.is_empty() {
        return Vec::new();
    }
    let step = if id.starts_with("blob/") {
        BLOB_SUBCHUNK
    } else if id.starts_with("segment/") && id.ends_with("/records") {
        RECORD_GROUP
    } else {
        usize::MAX
    };
    data.chunks(step).collect()
}

/// Compress one chunk: stored when smaller than [`crate::STORED_MAX`], zstd at
/// [`crate::ZSTD_LEVEL`] otherwise. Returns the arena bytes and the chunk flags.
///
/// # Errors
///
/// [`Error::Compress`] if the compressor reports an internal error (not expected in practice).
pub fn compress_chunk(data: &[u8]) -> Result<(Vec<u8>, u8)> {
    if data.len() < STORED_MAX {
        return Ok((data.to_vec(), FLAG_STORED));
    }
    zstd::bulk::compress(data, ZSTD_LEVEL)
        .map(|comp| (comp, 0))
        .map_err(|_| Error::Compress)
}

/// Decompress and verify one chunk. `comp` is the arena slice the reference points at;
/// `uncomp_len`, `flags` and `hash` are the reference's declared values.
///
/// Decompression is bounded: the declared length is checked against the provable expansion
/// limit of the compressed bytes, and the decoded output is verified against the declared
/// length and the content hash (design §8).
///
/// # Errors
///
/// [`Error::Corrupt`] if the zstd data is malformed or the declared size exceeds the bound,
/// [`Error::SizeMismatch`] if the decoded length differs from the declaration, and
/// [`Error::BadHash`] if the content does not hash to the declared value.
pub fn decompress_chunk(
    comp: &[u8],
    uncomp_len: u64,
    flags: u8,
    hash: &[u8; 32],
) -> Result<Vec<u8>> {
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
        zstd::bulk::decompress(comp, bound).map_err(|_| Error::Corrupt("zstd chunk"))?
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
