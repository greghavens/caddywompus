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
//! | Commit records (appended) |  one per save; sections + chunk references + metadata,
//! |                             each closed by a BLAKE3 hash of its own bytes
//! +---------------------------+
//! ```
//!
//! A save appends only the chunks whose content hash is new to the arena, then one commit
//! record, then updates the header hint — so a torn final commit is detected by its hash and
//! ignored, and earlier versions stay valid. [`Container`] is the read-write handle;
//! [`FileView`] is a zero-copy read path over a byte slice (e.g. an mmap of the file).
//!
//! # Security
//!
//! Every offset and length in a commit record is checked against the actual file size before
//! any read or allocation; decompression is bounded by a provable expansion limit; counts and
//! name lengths are bounded; malformed input returns [`Error`], never a panic.

pub mod chunk;
pub mod container;
pub mod error;
pub mod layout;

pub use container::{Container, FileView};
pub use error::{Error, Result};
pub use layout::{ChunkRef, Commit, Header, Section};

/// Magic at offset 0: `C3D` plus the format version byte and a zero pad (4+1 bytes).
pub const MAGIC: [u8; 5] = *b"C3D\x01\x00";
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

/// Upper bound of the size `comp_len` bytes of zstd data can expand to.
///
/// The densest zstd blocks are run-length blocks: a four-byte block header and repeat content
/// encodes a full 128 KiB block, so no stream expands by more than 32768 times (plus slack for
/// the frame and block headers). Declared sizes are checked against this before decompressing,
/// and the decompression buffer never grows past it (design §8).
#[must_use]
pub const fn inflate_bound(comp_len: usize) -> usize {
    comp_len.saturating_mul(32_768).saturating_add(1_024)
}
