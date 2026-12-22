//! ZIP container support for Fusion design archives (`.f3d` and relatives).
//!
//! * Reading: [`ZipArchive`] parses an archive held in memory and hands out member data without
//!   copying (Stored members are borrowed; Deflated and zstd ones are inflated on demand, either
//!   whole or through a streaming [`EntryReader`]). [`SeekArchive`] does the same from any
//!   seekable source without loading member data. Both accept any entry order, host system, flag
//!   value and Stored/Deflate/zstd mix; sizes and CRC-32s are always checked.
//! * Writing: [`ZipWriter`] emits archives byte-identical to Fusion's: Unix host and version 4.6,
//!   version needed 1.0 for folders and 2.0 for files, no extra fields, no data descriptors,
//!   folders Stored, tiny files Stored and the rest deflated by stock zlib at level 6; zstd
//!   members (method 93) are available through [`ZipWriter::add_file_with_method`] at
//!   [`ZstdOptions`], whose default recompresses the sample zstd members byte for byte.
//!   [`ArchiveBuilder`] adds Fusion's member order (folders first, then top-level files, then
//!   sub-asset manifests, then the remaining files grouped by sub-asset).
//!
//! ```
//! use cw_zip::{ArchiveBuilder, DosDateTime, WriterOptions, ZipArchive};
//!
//! let mut builder = ArchiveBuilder::new();
//! builder.add_file("Design[Active]/Manifest.dat", b"sub-asset manifest").unwrap();
//! builder.add_file("Manifest.dat", b"top-level manifest").unwrap();
//! let options = WriterOptions {
//!     modified: DosDateTime::new(2026, 12, 20, 18, 30, 0).unwrap(),
//!     ..WriterOptions::default()
//! };
//! let bytes = builder.to_vec(options).unwrap();
//!
//! let archive = ZipArchive::new(&bytes).unwrap();
//! let names: Vec<_> = archive.entries().iter().map(|e| e.name().unwrap()).collect();
//! assert_eq!(names, ["Design[Active]/", "Manifest.dat", "Design[Active]/Manifest.dat"]);
//! let manifest = archive.by_name("Manifest.dat").unwrap();
//! assert_eq!(&*archive.read(manifest).unwrap(), b"top-level manifest");
//! ```

#![warn(missing_docs)]

pub mod deflate;
pub mod error;
pub mod format;
pub mod layout;
pub mod read;
pub mod seek;
pub mod write;
pub mod zstd;

pub use deflate::{DEFLATE_LEVEL, Deflater, Inflater, MEM_LEVEL, WINDOW_BITS, zlib_version};
pub use error::{Result, ZipError};
pub use format::{DosDateTime, Method};
pub use layout::{ArchiveBuilder, MemberClass, classify, member_order};
pub use read::{Entry, EntryReader, ZipArchive};
pub use seek::SeekArchive;
pub use write::{
    DEFAULT_FLAGS, MAX_ENTRIES, STORED_MAX_SIZE, WRITABLE_FLAGS, WriterOptions, ZipWriter,
    method_for_size,
};
pub use zstd::{
    ZSTD_LEVEL, ZSTD_WINDOW_LOG_MAX, ZstdDeflater, ZstdInflater, ZstdOptions, zstd_inflate_bound,
    zstd_version,
};
