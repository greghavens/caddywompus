//! The `.c3d` container: a chunked flat file with an append-only chunk arena, per-chunk zstd
//! compression, BLAKE3 content hashes (dedup and integrity), commit records with in-file
//! version history, non-destructive restore and explicit compaction.
//!
//! The container holds *sections*: ids mapped to ordered lists of opaque chunks. It never
//! interprets chunk contents; the mapping layer (`.f3d` ⇄ sections) lives outside this crate.
//!
//! # File shape
//!
//! ```text
//! +---------------------------+  offset 0
//! | Header (fixed 256 B)      |  magic, format version, sizes, hint to latest commit
//! +---------------------------+
//! | Chunk arena (append-only) |  compressed chunks, appended in commit order
//! | Commit records (appended) |  one per save; magic, sections + chunk references + |
//! |                             metadata, each closed by a BLAKE3 hash of its bytes   |
//! +---------------------------+
//! ```
//!
//! A save appends only the chunks whose content hash is new to the arena, then one commit
//! record, then updates the header hint — and syncs the append to stable storage before the
//! hint is written, so a crash can never publish a head whose record is incomplete. Every
//! commit record carries [`COMMIT_MAGIC`], which makes records independently discoverable:
//! if the hint is torn or points at an incomplete record, readers scan the arena for the
//! last commit whose hash verifies and recover from there. [`Container`] is the read-write
//! handle; [`FileView`] is a zero-copy read path over a byte slice (e.g. an mmap of the file).
//!
//! # Security
//!
//! Every offset and length in a commit record is checked against the actual file size before
//! any read or allocation; decompression is bounded by a provable expansion limit and an
//! absolute per-chunk cap; aggregate section materialisation is budgeted; counts and name
//! lengths are bounded on both the writer and the reader; malformed input returns [`Error`],
//! never a panic.

pub mod chunk;
pub mod container;
pub mod error;
pub mod layout;
pub mod place;

pub use container::{Container, FileView};
pub use error::{Error, Result};
pub use layout::{ChunkRef, Commit, Header, Section};

/// Magic at offset 0: `C3D` plus the format version byte and a zero pad (4+1 bytes).
pub const MAGIC: [u8; 5] = *b"C3D\x01\x00";
/// Magic prefix of every commit record: it makes records independently discoverable, so a
/// reader whose header hint is torn or stale can scan the arena for the last commit whose
/// hash verifies instead of failing.
pub const COMMIT_MAGIC: [u8; 8] = *b"C3DCMIT\x01";
/// The format version this crate reads and writes.
pub const FORMAT_VERSION: u32 = 1;
/// Size of the fixed header block.
pub const HEADER_SIZE: usize = 256;
/// Offset at which the chunk arena starts in files this crate writes: right after the header.
pub const ARENA_START: u64 = 256;

/// Large blobs (`blob/*` sections) split into sub-chunks of this size, so a changed tail does
/// not rewrite the whole blob.
pub const BLOB_SUBCHUNK: usize = 4 << 20;
/// Object-record streams (`segment/*/records` sections) split into record groups of this size.
pub const RECORD_GROUP: usize = 256 << 10;
/// Chunks whose uncompressed size is below this are stored uncompressed and flagged.
pub const STORED_MAX: usize = 64;
/// Compression level for chunks (the format's own choice, independent of `.f3d` parity).
pub const ZSTD_LEVEL: i32 = 3;

/// Chunk flag: the chunk is stored uncompressed (the arena bytes are the content).
pub const FLAG_STORED: u8 = 1;
/// Commit flag: the commit was produced by [`Container::compact`].
pub const COMMIT_FLAG_COMPACTED: u32 = 1;
/// Commit flag: the commit was produced by [`Container::restore`].
pub const COMMIT_FLAG_RESTORED: u32 = 1 << 1;

/// Longest section id accepted.
pub const MAX_SECTION_ID_LEN: usize = 512;
/// Longest tool/build stamp accepted.
pub const MAX_TOOL_LEN: usize = 255;
/// Longest save message accepted.
pub const MAX_MESSAGE_LEN: usize = 64 * 1024;
/// Most sections one commit may hold.
pub const MAX_SECTIONS: u32 = 1 << 16;
/// Most chunk references one section may hold.
pub const MAX_REFS_PER_SECTION: u32 = 1 << 20;
/// Most blob references one commit may hold.
pub const MAX_BLOB_REFS: u32 = 1 << 16;
/// Longest commit chain walked on open.
pub const MAX_COMMIT_DEPTH: usize = 1 << 20;
/// Absolute cap on one chunk's uncompressed size, enforced by the writer and the reader.
///
/// The expansion bound ([`inflate_bound`]) is a property of the compressed bytes; this cap is
/// a property of the format, so a forged reference declaring an enormous output is rejected
/// before any buffer is reserved, no matter how compressible the frame claims to be.
pub const MAX_CHUNK_DECOMP: u64 = 1 << 30;
/// Budget on the total uncompressed size one section materialisation may produce.
///
/// A section may hold up to [`MAX_REFS_PER_SECTION`] references, each declaring up to
/// [`MAX_CHUNK_DECOMP`] bytes; the sum of the declared lengths is checked before any chunk
/// is decoded. Legitimately larger sections are read chunk by chunk with
/// [`crate::Container::for_each_chunk`] instead.
pub const MAX_SECTION_CONTENT: u64 = 4 << 30;

/// Upper bound of the size `comp_len` bytes of zstd data can expand to.
///
/// The densest zstd blocks are run-length blocks: a four-byte block header and repeat content
/// encodes a full 128 KiB block, so no stream expands by more than 32768 times (plus slack for
/// the frame and block headers). Declared sizes are checked against this before decompressing,
/// and the decompression buffer never grows past the smaller of this bound and the checked
/// declared length.
#[must_use]
pub const fn inflate_bound(comp_len: usize) -> usize {
    comp_len.saturating_mul(32_768).saturating_add(1_024)
}
