//! Writing archives byte-identical to the ones Fusion saves.
//!
//! Every entry gets: "version made by" Unix / 4.6; "version needed" 1.0 for directories and 2.0
//! for files; the archive's general-purpose flags; the save time; CRC and sizes in the local
//! header (no data descriptor); no extra field; no comment; internal attributes 0; the Unix mode
//! in the high half of the external attributes, plus the MS-DOS directory bit on directories.
//! Directories are Stored with size 0 and CRC 0. Files are Stored or Deflated according to
//! [`method_for_size`]; deflate is zlib level 6 raw deflate. Zstandard members (method 93) are
//! written on request with [`ZipWriter::add_file_with_method`] at [`ZstdOptions`], whose default
//! is the parameter set the sample zstd members recompress byte-exactly with. The central directory
//! follows the last member and the end record has no comment.

use std::io::Write;

use crate::deflate::Deflater;
use crate::error::{Result, ZipError};
use crate::format::{
    CENTRAL_HEADER_LEN, CENTRAL_HEADER_SIGNATURE, DEFAULT_DIRECTORY_MODE, DEFAULT_FILE_MODE,
    DOS_DIRECTORY_ATTRIBUTE, DosDateTime, END_OF_CENTRAL_DIRECTORY_LEN,
    END_OF_CENTRAL_DIRECTORY_SIGNATURE, FLAG_UTF8, LOCAL_HEADER_LEN, LOCAL_HEADER_SIGNATURE,
    Method, VERSION_MADE_BY, VERSION_NEEDED_DIRECTORY, VERSION_NEEDED_FILE,
};
use crate::zstd::{ZstdDeflater, ZstdOptions};

/// Largest member size that is Stored rather than Deflated.
///
/// Fusion stores members of 2 and 4 bytes and deflates members of 6 bytes and more; the cut-off
/// for 5-byte members is not established. Not yet confirmed against the current build.
pub const STORED_MAX_SIZE: u64 = 4;

/// General-purpose flags written by default: 0 (no UTF-8 flag), as in the newer saves.
/// Not yet confirmed against the current build, which might set the UTF-8 flag (0x0800).
pub const DEFAULT_FLAGS: u16 = 0;

/// General-purpose flag bits the writer can honour: only the UTF-8 name flag. Every other bit
/// announces something the writer does not do (encryption, a data descriptor, deflate options,
/// ...), so options that set one are rejected.
pub const WRITABLE_FLAGS: u16 = FLAG_UTF8;

/// Most entries one archive can hold: an entry count of 65,535 in the end record marks a ZIP64
/// archive, which this crate neither writes nor reads.
pub const MAX_ENTRIES: usize = u16::MAX as usize - 1;

/// The compression method Fusion chooses for a file member of `size` bytes.
#[must_use]
pub const fn method_for_size(size: u64) -> Method {
    if size <= STORED_MAX_SIZE {
        Method::Stored
    } else {
        Method::Deflated
    }
}

/// Settings shared by every entry of one archive.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct WriterOptions {
    /// Save time, written on every entry.
    pub modified: DosDateTime,
    /// General-purpose flags, written on every entry. Only bits in [`WRITABLE_FLAGS`] are
    /// accepted.
    pub flags: u16,
    /// Unix mode of directory entries, including the file-type bits (for example `0o040775`).
    pub directory_mode: u32,
    /// Unix mode of file entries, including the file-type bits (for example `0o100664`).
    pub file_mode: u32,
}

impl Default for WriterOptions {
    /// The 1980 epoch, [`DEFAULT_FLAGS`], [`DEFAULT_DIRECTORY_MODE`] and [`DEFAULT_FILE_MODE`].
    fn default() -> Self {
        Self {
            modified: DosDateTime::default(),
            flags: DEFAULT_FLAGS,
            directory_mode: DEFAULT_DIRECTORY_MODE,
            file_mode: DEFAULT_FILE_MODE,
        }
    }
}

/// Fixed header fields of one entry.
struct Header {
    version_needed: u16,
    method: Method,
    crc32: u32,
    compressed_size: u32,
    size: u32,
    external_attributes: u32,
}

/// A streaming ZIP writer. Members are written in the order they are added; call
/// [`Self::finish`] to write the central directory.
///
/// Wrap unbuffered destinations in a [`std::io::BufWriter`]: headers are written in small
/// pieces.
///
/// After an error the archive written so far is incomplete; discard the writer.
#[derive(Debug)]
pub struct ZipWriter<W: Write> {
    out: W,
    options: WriterOptions,
    zstd_options: ZstdOptions,
    zstd_deflater: Option<ZstdDeflater>,
    offset: u64,
    entries: u16,
    central: Vec<u8>,
    deflater: Deflater,
    scratch: Vec<u8>,
}

impl<W: Write> ZipWriter<W> {
    /// A writer that emits to `out`.
    pub fn new(out: W, options: WriterOptions) -> Self {
        Self {
            out,
            options,
            zstd_options: ZstdOptions::default(),
            zstd_deflater: None,
            offset: 0,
            entries: 0,
            central: Vec::new(),
            deflater: Deflater::new(),
            scratch: Vec::new(),
        }
    }

    /// The options in use.
    #[must_use]
    pub const fn options(&self) -> &WriterOptions {
        &self.options
    }

    /// The zstd parameters used for members added with [`Method::Zstd`].
    #[must_use]
    pub const fn zstd_options(&self) -> &ZstdOptions {
        &self.zstd_options
    }

    /// Set the zstd parameters for members added from here on with [`Method::Zstd`]. The
    /// default is the parameter set the sample zstd members recompress byte-exactly with (see
    /// [`ZstdOptions::default`]).
    pub fn set_zstd_options(&mut self, options: ZstdOptions) {
        self.zstd_options = options;
        self.zstd_deflater = None;
    }

    /// Number of entries written so far.
    #[must_use]
    pub const fn len(&self) -> usize {
        self.entries as usize
    }

    /// True when no entry has been written yet.
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        self.entries == 0
    }

    /// Bytes written so far.
    #[must_use]
    pub const fn bytes_written(&self) -> u64 {
        self.offset
    }

    /// Add a directory entry. `name` must end with `/`.
    ///
    /// # Errors
    ///
    /// [`ZipError::InvalidName`], [`ZipError::TooLarge`] (sizes, offsets, or more than
    /// [`MAX_ENTRIES`] entries), [`ZipError::Unsupported`] for flags outside
    /// [`WRITABLE_FLAGS`], or [`ZipError::Io`].
    pub fn add_directory(&mut self, name: &str) -> Result<()> {
        self.check_room()?;
        check_name(name, true)?;
        let header = Header {
            version_needed: VERSION_NEEDED_DIRECTORY,
            method: Method::Stored,
            crc32: 0,
            compressed_size: 0,
            size: 0,
            external_attributes: (self.options.directory_mode << 16) | DOS_DIRECTORY_ATTRIBUTE,
        };
        self.write_entry(name, &header, &[])
    }

    /// Add a file, Stored or Deflated according to [`method_for_size`].
    ///
    /// # Errors
    ///
    /// As [`Self::add_directory`].
    pub fn add_file(&mut self, name: &str, data: &[u8]) -> Result<()> {
        self.add_file_with_method(name, data, method_for_size(data.len() as u64))
    }

    /// Add a file with an explicit method.
    ///
    /// # Errors
    ///
    /// As [`Self::add_file`].
    pub fn add_file_with_method(&mut self, name: &str, data: &[u8], method: Method) -> Result<()> {
        self.check_room()?;
        check_name(name, false)?;
        let size = to_u32(data.len() as u64, "member size")?;
        let crc32 = crc32fast::hash(data);
        let mut scratch = std::mem::take(&mut self.scratch);
        let stored: &[u8] = match method {
            Method::Stored => data,
            Method::Deflated => {
                scratch.clear();
                self.deflater.compress_into(data, &mut scratch)?;
                &scratch
            }
            Method::Zstd => {
                // The context is built once and reused; every frame re-initialises it at the
                // writer's zstd options, so each member gets the same bytes as a fresh
                // compressor would.
                let deflater = self
                    .zstd_deflater
                    .get_or_insert_with(|| ZstdDeflater::with_options(self.zstd_options));
                scratch.clear();
                deflater.compress_into(data, &mut scratch)?;
                &scratch
            }
        };
        let header = Header {
            version_needed: VERSION_NEEDED_FILE,
            method,
            crc32,
            compressed_size: to_u32(stored.len() as u64, "compressed member size")?,
            size,
            external_attributes: self.options.file_mode << 16,
        };
        let result = self.write_entry(name, &header, stored);
        self.scratch = scratch;
        result
    }

    /// Add a file whose data is already in its stored form (for example copied unchanged from
    /// another archive with [`crate::ZipArchive::raw_data`]). The caller vouches that `raw`
    /// is `method`-encoded data of `size` bytes with CRC-32 `crc32`.
    ///
    /// # Errors
    ///
    /// As [`Self::add_file`].
    pub fn add_raw_file(
        &mut self,
        name: &str,
        method: Method,
        crc32: u32,
        size: u64,
        raw: &[u8],
    ) -> Result<()> {
        self.check_room()?;
        check_name(name, false)?;
        let header = Header {
            version_needed: VERSION_NEEDED_FILE,
            method,
            crc32,
            compressed_size: to_u32(raw.len() as u64, "compressed member size")?,
            size: to_u32(size, "member size")?,
            external_attributes: self.options.file_mode << 16,
        };
        self.write_entry(name, &header, raw)
    }

    /// Check, before anything is compressed or written, that the options are writable and
    /// that one more entry fits.
    fn check_room(&self) -> Result<()> {
        if self.options.flags & !WRITABLE_FLAGS != 0 {
            return Err(ZipError::Unsupported(
                "general-purpose flags other than the UTF-8 flag",
            ));
        }
        if usize::from(self.entries) >= MAX_ENTRIES {
            return Err(ZipError::TooLarge(
                "more than 65,534 entries (65,535 marks ZIP64)",
            ));
        }
        Ok(())
    }

    fn write_entry(&mut self, name: &str, h: &Header, data: &[u8]) -> Result<()> {
        let local_offset = to_u32(self.offset, "local header offset")?;
        let name_len = name.len() as u16;
        let opts = &self.options;

        let mut local = [0u8; LOCAL_HEADER_LEN];
        put32(&mut local, 0, LOCAL_HEADER_SIGNATURE);
        put16(&mut local, 4, h.version_needed);
        put16(&mut local, 6, opts.flags);
        put16(&mut local, 8, h.method.code());
        put16(&mut local, 10, opts.modified.time);
        put16(&mut local, 12, opts.modified.date);
        put32(&mut local, 14, h.crc32);
        put32(&mut local, 18, h.compressed_size);
        put32(&mut local, 22, h.size);
        put16(&mut local, 26, name_len);
        // Extra field length (offset 28) stays 0.

        let mut central = [0u8; CENTRAL_HEADER_LEN];
        put32(&mut central, 0, CENTRAL_HEADER_SIGNATURE);
        put16(&mut central, 4, VERSION_MADE_BY);
        central[6..30].copy_from_slice(&local[4..28]);
        // Extra length, comment length, disk number, internal attributes stay 0.
        put32(&mut central, 38, h.external_attributes);
        put32(&mut central, 42, local_offset);

        self.out.write_all(&local)?;
        self.out.write_all(name.as_bytes())?;
        self.out.write_all(data)?;
        self.offset += (LOCAL_HEADER_LEN + name.len() + data.len()) as u64;
        self.central.extend_from_slice(&central);
        self.central.extend_from_slice(name.as_bytes());
        self.entries += 1;
        Ok(())
    }

    /// Write the central directory and the end record, flush, and return the destination.
    ///
    /// # Errors
    ///
    /// [`ZipError::TooLarge`] or [`ZipError::Io`].
    pub fn finish(mut self) -> Result<W> {
        let cd_offset = to_u32(self.offset, "central directory offset")?;
        let cd_size = to_u32(self.central.len() as u64, "central directory size")?;
        let mut end = [0u8; END_OF_CENTRAL_DIRECTORY_LEN];
        put32(&mut end, 0, END_OF_CENTRAL_DIRECTORY_SIGNATURE);
        put16(&mut end, 8, self.entries);
        put16(&mut end, 10, self.entries);
        put32(&mut end, 12, cd_size);
        put32(&mut end, 16, cd_offset);
        self.out.write_all(&self.central)?;
        self.out.write_all(&end)?;
        self.out.flush()?;
        Ok(self.out)
    }
}

/// Check a member name: non-empty, at most 65535 bytes, relative, `/` separators only, a
/// trailing `/` exactly for directories, and no empty, `.` or `..` path component.
pub(crate) fn check_name(name: &str, directory: bool) -> Result<()> {
    let invalid = |why: &str| Err(ZipError::InvalidName(format!("{name:?}: {why}")));
    if name.is_empty() {
        return invalid("empty");
    }
    if name.len() > usize::from(u16::MAX) {
        return invalid("longer than 65535 bytes");
    }
    if name.contains('\\') {
        return invalid("contains a backslash");
    }
    if name.ends_with('/') != directory {
        return invalid(if directory {
            "a directory name must end with '/'"
        } else {
            "a file name must not end with '/'"
        });
    }
    let body = name.strip_suffix('/').unwrap_or(name);
    if body
        .split('/')
        .any(|part| part.is_empty() || part == "." || part == "..")
    {
        return invalid("absolute path or empty, '.' or '..' component");
    }
    Ok(())
}

fn to_u32(value: u64, what: &'static str) -> Result<u32> {
    u32::try_from(value)
        .ok()
        .filter(|&v| v != u32::MAX)
        .ok_or(ZipError::TooLarge(what))
}

#[inline]
fn put16(buf: &mut [u8], at: usize, value: u16) {
    buf[at..at + 2].copy_from_slice(&value.to_le_bytes());
}

#[inline]
fn put32(buf: &mut [u8], at: usize, value: u32) {
    buf[at..at + 4].copy_from_slice(&value.to_le_bytes());
}
