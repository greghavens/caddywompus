//! ZIP container support for Fusion design archives (`.f3d` and relatives).
//!
//! * Reading: [`ZipArchive`] parses an archive held in memory and hands out member data without
//!   copying (Stored members are borrowed; Deflated and zstd ones are inflated on demand, either
//!   whole or through a streaming [`EntryReader`]). [`SeekArchive`] does the same from any
//!   seekable source without loading member data. Both accept any entry order, host system and
//!   Stored/Deflate/bzip2/zstd mix, and check like Fusion's reader: the local header must agree
//!   with the central directory, data descriptors are never read, a zstd member is read up to
//!   the end of its first frame, and sizes and CRC-32s are always checked.
//!   [`Entry::decoded_name`] decodes names as Fusion does, and [`Package`] rebuilds the folder
//!   tree Fusion's package reader makes of an archive.
//! * Writing: [`ZipWriter`] emits archives byte-identical to Fusion's: Unix host and version 4.6,
//!   version needed 1.0 for folders and 2.0 for files, no data descriptors, folders Stored,
//!   files under 5 bytes Stored and the rest compressed with the archive's method — stock zlib
//!   raw deflate at level 6, or zstd (method 93) at [`ZstdOptions`], the method for design
//!   files ([`archive_method_for_extension`]). [`ArchiveBuilder`] adds Fusion's member order:
//!   breadth first through the folder tree, folders before files, in creation order.
//!
//!
//! This crate is the ZIP layer only: what the members hold (manifests, streams, blobs,
//! previews and the design itself) is read and written by `cw-f3d`.
//!
//! ```
//! use cw_zip::{ArchiveBuilder, Clock, DosDateTime, WriterOptions, ZipArchive};
//!
//! let mut builder = ArchiveBuilder::new();
//! builder.add_file("Manifest.dat", b"top-level manifest").unwrap();
//! builder.add_file("Design[Active]/Manifest.dat", b"sub-asset manifest").unwrap();
//! let options = WriterOptions {
//!     clock: Clock::Fixed(DosDateTime::new(2026, 12, 20, 18, 30, 0).unwrap()),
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

pub mod casefold;
pub mod codepages;
mod decode;
pub mod deflate;
pub mod error;
pub mod format;
pub mod layout;
mod lowercase;
mod msvc_sort;
pub mod names;
pub mod package;
pub mod read;
pub mod seek;
pub mod write;
pub mod zstd;

pub use casefold::{CLocale, CaseFolding, Runtime};
pub use codepages::{CodePage, CodePages};
pub use deflate::{DEFLATE_LEVEL, Deflater, Inflater, MEM_LEVEL, WINDOW_BITS, zlib_version};
pub use error::{Result, ZipError};
pub use format::{DosDateTime, Method};
pub use layout::{ArchiveBuilder, member_order};
pub use package::{FileData, OpenOptions, Package, PackageFile, PackageMember};
pub use read::{Entry, EntryReader, ZipArchive};
pub use seek::SeekArchive;
pub use write::{
    Clock, FLAGS, MAX_ENTRIES, STORED_MAX_SIZE, WriterOptions, ZSTD_EXTENSIONS, ZipWriter,
    archive_method_for_extension, archive_method_for_path, method_for, method_for_size,
    path_extension, set_zstd_for_design_files, zstd_for_design_files,
};
pub use zstd::{
    ZSTD_LEVEL, ZSTD_WINDOW_LOG_MAX, ZstdDeflater, ZstdInflater, ZstdOptions, zstd_inflate_bound,
    zstd_version,
};
