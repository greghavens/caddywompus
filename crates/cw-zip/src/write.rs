//! Writing archives byte-identical to the ones Fusion saves.
//!
//! Every entry gets: "version made by" Unix / 4.6; "version needed" 1.0 for directories and 2.0
//! for files, whatever their method; general-purpose flags 0; the UTC time at which the entry
//! is written, read from the writer's [`Clock`] separately for every entry; CRC
//! and sizes in the local header (no data descriptor); no comment; internal attributes 0; the
//! Unix mode in the high half of the external attributes, plus the MS-DOS directory bit on
//! directories. Names are written as their UTF-8 bytes with backslashes turned into `/`; a
//! name outside ASCII also gets a Unicode Path extra field in both headers (see
//! [`crate::names`]), every other entry has no extra field.
//!
//! Directories are Stored with size 0 and CRC 0. Files of up to [`STORED_MAX_SIZE`] bytes are
//! Stored, larger ones are compressed with the archive's method ([`ZipWriter::set_method`]),
//! even when compression makes them larger: Deflate (zlib level 6 raw deflate) by default, or
//! Zstandard (method 93) at [`ZstdOptions`] (by default level 3 with a frame checksum, no
//! content size and no dictionary). [`archive_method_for_extension`] gives zstd for `.f3d`,
//! `.f2d` and `.f2t` files and Deflate for every other package, while the process-wide switch
//! [`set_zstd_for_design_files`] is on (the default); with it off every package is Deflate.
//! The central directory follows the last member and the end record has no comment. An archive
//! whose entry count reaches 65,535, or whose central directory no longer fits its 32-bit size
//! and offset fields, is written as ZIP64: a ZIP64 end record and its locator are written
//! between the central directory and the end record, whose fields are clamped to their maxima,
//! as Fusion's writer does. Individual members must still fit the classic fields.

use std::borrow::Cow;
use std::io::Write;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::SystemTime;

use crate::deflate::Deflater;
use crate::error::{Result, ZipError};
use crate::format::{
    CENTRAL_HEADER_LEN, CENTRAL_HEADER_SIGNATURE, DEFAULT_DIRECTORY_MODE, DEFAULT_FILE_MODE,
    DOS_DIRECTORY_ATTRIBUTE, DosDateTime, END_OF_CENTRAL_DIRECTORY_LEN,
    END_OF_CENTRAL_DIRECTORY_SIGNATURE, LOCAL_HEADER_LEN, LOCAL_HEADER_SIGNATURE, Method,
    VERSION_MADE_BY, VERSION_NEEDED_DIRECTORY, VERSION_NEEDED_FILE, ZIP64_END_LEN,
    ZIP64_END_SIGNATURE, ZIP64_LOCATOR_LEN, ZIP64_LOCATOR_SIGNATURE,
};
use crate::names::{UNICODE_PATH_OVERHEAD, unicode_path_extra};
use crate::zstd::{ZstdDeflater, ZstdOptions};

/// Largest file size that is Stored whatever the archive's method.
///
/// Fusion's writer stores every file shorter than 5 bytes, the empty file included, and
/// compresses every longer one with the archive's method, without checking whether that makes
/// it smaller. Member kind and folder play no part.
pub const STORED_MAX_SIZE: u64 = 4;

/// General-purpose flags written on every entry: 0. The UTF-8 flag is never set (names
/// outside ASCII get a Unicode Path extra field instead), there is no encryption, no data
/// descriptor and no deflate option bit.
pub const FLAGS: u16 = 0;

/// File extensions (lower case) whose packages Fusion compresses with zstd.
pub const ZSTD_EXTENSIONS: [&str; 3] = ["f3d", "f2d", "f2t"];

/// The method Fusion compresses a file of `size` bytes with in an archive whose method is
/// `archive_method`: Stored up to [`STORED_MAX_SIZE`] bytes, `archive_method` above.
#[must_use]
pub const fn method_for(size: u64, archive_method: Method) -> Method {
    if size <= STORED_MAX_SIZE {
        Method::Stored
    } else {
        archive_method
    }
}

/// The method Fusion chooses for a file of `size` bytes in a Deflate archive.
#[must_use]
pub const fn method_for_size(size: u64) -> Method {
    method_for(size, Method::Deflated)
}

/// The process-wide switch that gives design files zstd; on unless turned off.
static ZSTD_FOR_DESIGN_FILES: AtomicBool = AtomicBool::new(true);

/// The extension of the file a path names, as the archive method is chosen from it: the file
/// name is what follows the last `/` or `\` (and a drive prefix such as `C:`), and the
/// extension runs from its last `.` to its end, dot included — even a dot that starts the name.
/// A file name of `.` or `..`, or one without a dot, has no extension.
#[must_use]
pub fn path_extension(path: &str) -> &str {
    let path = match path.as_bytes() {
        [drive, b':', ..] if drive.is_ascii_alphabetic() => &path[2..],
        _ => path,
    };
    let name = path.rsplit(['/', '\\']).next().unwrap_or(path);
    if name == "." || name == ".." {
        return "";
    }
    name.rfind('.').map_or("", |dot| &name[dot..])
}

/// The method of an archive written to `path`: zstd when the extension of the file it names
/// ([`path_extension`], A–Z folded to lower case) is exactly `.f3d`, `.f2d` or `.f2t` and
/// [`zstd_for_design_files`] is on, Deflate otherwise. So `a.f3d.tmp`, `a.f3d.` and `a.f3d/b`
/// are Deflate, and a file named `.f3d` is zstd.
#[must_use]
pub fn archive_method_for_path(path: &str) -> Method {
    match path_extension(path).strip_prefix('.') {
        Some(extension) => archive_method_for_extension(extension),
        None => Method::Deflated,
    }
}

/// Turn the process-wide zstd switch on or off. While it is off,
/// [`archive_method_for_extension`] gives Deflate for every extension.
pub fn set_zstd_for_design_files(enabled: bool) {
    ZSTD_FOR_DESIGN_FILES.store(enabled, Ordering::Relaxed);
}

/// Whether the process-wide zstd switch is on (it is by default).
#[must_use]
pub fn zstd_for_design_files() -> bool {
    ZSTD_FOR_DESIGN_FILES.load(Ordering::Relaxed)
}

/// The method of an archive written to a file with extension `extension` (without the dot;
/// A–Z are folded to lower case, nothing else is): zstd for `f3d`, `f2d` and `f2t` while
/// [`zstd_for_design_files`] is on, Deflate for everything else.
#[must_use]
pub fn archive_method_for_extension(extension: &str) -> Method {
    if zstd_for_design_files()
        && ZSTD_EXTENSIONS
            .iter()
            .any(|e| e.eq_ignore_ascii_case(extension))
    {
        Method::Zstd
    } else {
        Method::Deflated
    }
}

/// Where the writer takes each entry's timestamp from. It is read once per entry, at the moment
/// the entry is written.
#[derive(Clone, Copy, Debug)]
pub enum Clock {
    /// The system clock, in UTC.
    System,
    /// The same timestamp on every entry (to reproduce an archive written earlier).
    Fixed(DosDateTime),
    /// A function returning the current UTC time, called once per entry.
    Custom(fn() -> SystemTime),
}

/// Two custom clocks are equal when they are the same function.
impl PartialEq for Clock {
    fn eq(&self, other: &Self) -> bool {
        match (self, other) {
            (Self::System, Self::System) => true,
            (Self::Fixed(a), Self::Fixed(b)) => a == b,
            (Self::Custom(a), Self::Custom(b)) => std::ptr::fn_addr_eq(*a, *b),
            _ => false,
        }
    }
}

impl Eq for Clock {}

impl Clock {
    /// The timestamp of an entry written now.
    #[must_use]
    pub fn now(self) -> DosDateTime {
        match self {
            Self::System => DosDateTime::from_system_time(SystemTime::now()),
            Self::Fixed(t) => t,
            Self::Custom(f) => DosDateTime::from_system_time(f()),
        }
    }
}

/// Settings shared by every entry of one archive.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct WriterOptions {
    /// Where each entry's timestamp comes from.
    pub clock: Clock,
    /// Unix mode of directory entries, including the file-type bits (for example `0o040775`).
    pub directory_mode: u32,
    /// Unix mode of file entries, including the file-type bits (for example `0o100664`).
    pub file_mode: u32,
}

impl Default for WriterOptions {
    /// The system clock, [`DEFAULT_DIRECTORY_MODE`] and [`DEFAULT_FILE_MODE`].
    fn default() -> Self {
        Self {
            clock: Clock::System,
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

/// What a saved package member is written as.
#[derive(Clone, Copy, Debug)]
pub(crate) enum PackageEntry<'d> {
    /// A file with its data.
    File(&'d [u8]),
    /// A folder entry: Stored and empty, with a folder's attributes, or with a file's when a
    /// file was written under a folder's name.
    Folder {
        /// True for a file's attributes.
        file_attributes: bool,
    },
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
    method: Method,
    offset: u64,
    entries: u64,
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
            method: Method::Deflated,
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
    /// default is level 3 with a frame checksum, no content size and no dictionary (see
    /// [`ZstdOptions::default`]).
    pub fn set_zstd_options(&mut self, options: ZstdOptions) {
        self.zstd_options = options;
        self.zstd_deflater = None;
    }

    /// The method files longer than [`STORED_MAX_SIZE`] bytes are compressed with by
    /// [`Self::add_file`]: Deflate unless set otherwise.
    #[must_use]
    pub const fn method(&self) -> Method {
        self.method
    }

    /// Set the archive's method for files added from here on with [`Self::add_file`]
    /// ([`archive_method_for_extension`] gives the method for a file extension).
    pub fn set_method(&mut self, method: Method) {
        self.method = method;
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
    /// [`ZipError::InvalidName`], [`ZipError::TooLarge`] (a size or offset), or
    /// [`ZipError::Io`].
    pub fn add_directory(&mut self, name: &str) -> Result<()> {
        let name = entry_name(name, true)?;
        let name = &*name;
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

    /// Add a file, Stored or compressed with the archive's method according to [`method_for`].
    ///
    /// # Errors
    ///
    /// As [`Self::add_directory`].
    pub fn add_file(&mut self, name: &str, data: &[u8]) -> Result<()> {
        self.add_file_with_method(name, data, method_for(data.len() as u64, self.method))
    }

    /// Add a file with an explicit method.
    ///
    /// # Errors
    ///
    /// As [`Self::add_file`], plus [`ZipError::Unsupported`] for [`Method::Bzip2`], which is
    /// read but never written.
    pub fn add_file_with_method(&mut self, name: &str, data: &[u8], method: Method) -> Result<()> {
        if method == Method::Bzip2 {
            return Err(ZipError::Unsupported("writing bzip2 members"));
        }
        let name = entry_name(name, false)?;
        self.write_file(&name, data, method)
    }

    /// Compress and write a file entry whose name is already in its final form.
    fn write_file(&mut self, name: &str, data: &[u8], method: Method) -> Result<()> {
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
            Method::Bzip2 => unreachable!("rejected above"),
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
        let name = entry_name(name, false)?;
        let name = &*name;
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

    /// Write one member of a saved package at timestamp `modified`. `name` is the stored name
    /// with `/` separators, unchecked: a package may hold names the public methods refuse.
    pub(crate) fn add_package_entry(
        &mut self,
        name: &str,
        kind: PackageEntry<'_>,
        modified: DosDateTime,
    ) -> Result<()> {
        if name.len() + UNICODE_PATH_OVERHEAD > usize::from(u16::MAX) {
            return Err(ZipError::InvalidName(format!("{name:?}: too long")));
        }
        let clock = std::mem::replace(&mut self.options.clock, Clock::Fixed(modified));
        let result = match kind {
            PackageEntry::File(data) => {
                self.write_file(name, data, method_for(data.len() as u64, self.method))
            }
            PackageEntry::Folder { file_attributes } => {
                let external_attributes = if file_attributes {
                    self.options.file_mode << 16
                } else {
                    (self.options.directory_mode << 16) | DOS_DIRECTORY_ATTRIBUTE
                };
                let header = Header {
                    version_needed: VERSION_NEEDED_DIRECTORY,
                    method: Method::Stored,
                    crc32: 0,
                    compressed_size: 0,
                    size: 0,
                    external_attributes,
                };
                self.write_entry(name, &header, &[])
            }
        };
        self.options.clock = clock;
        result
    }

    fn write_entry(&mut self, name: &str, h: &Header, data: &[u8]) -> Result<()> {
        let local_offset = to_u32(self.offset, "local header offset")?;
        let name_len = name.len() as u16;
        let modified = self.options.clock.now();

        let mut local = [0u8; LOCAL_HEADER_LEN];
        put32(&mut local, 0, LOCAL_HEADER_SIGNATURE);
        put16(&mut local, 4, h.version_needed);
        put16(&mut local, 6, FLAGS);
        put16(&mut local, 8, h.method.code());
        put16(&mut local, 10, modified.time);
        put16(&mut local, 12, modified.date);
        put32(&mut local, 14, h.crc32);
        put32(&mut local, 18, h.compressed_size);
        put32(&mut local, 22, h.size);
        put16(&mut local, 26, name_len);
        // A name outside ASCII gets the Unicode Path extra field in both headers; `entry_name`
        // checked that it fits the 16-bit length.
        let extra = unicode_path_extra(name);
        put16(&mut local, 28, extra.len() as u16);

        let mut central = [0u8; CENTRAL_HEADER_LEN];
        put32(&mut central, 0, CENTRAL_HEADER_SIGNATURE);
        put16(&mut central, 4, VERSION_MADE_BY);
        central[6..32].copy_from_slice(&local[4..30]);
        // Comment length, disk number, internal attributes stay 0.
        put32(&mut central, 38, h.external_attributes);
        put32(&mut central, 42, local_offset);

        let entry_len = (LOCAL_HEADER_LEN + name.len() + extra.len()) as u64 + data.len() as u64;
        let end = self
            .offset
            .checked_add(entry_len)
            .ok_or(ZipError::TooLarge("archive size"))?;
        self.out.write_all(&local)?;
        self.out.write_all(name.as_bytes())?;
        self.out.write_all(&extra)?;
        self.out.write_all(data)?;
        self.offset = end;
        self.central.extend_from_slice(&central);
        self.central.extend_from_slice(name.as_bytes());
        self.central.extend_from_slice(&extra);
        self.entries += 1;
        Ok(())
    }

    /// Write the central directory and the end record, flush, and return the destination.
    ///
    /// An archive whose entry count reaches 65,535, or whose central directory no longer fits
    /// the 32-bit size and offset fields, is written as ZIP64 (the checks Fusion makes are
    /// against the counts and sizes themselves reaching their maxima, and the disk-number
    /// fields they check are always 0 here): a ZIP64 end record and its locator are written
    /// between the central directory and the end record, whose 16- and 32-bit fields are
    /// clamped to their maxima.
    ///
    /// # Errors
    ///
    /// [`ZipError::TooLarge`] or [`ZipError::Io`].
    pub fn finish(mut self) -> Result<W> {
        let cd_offset = self.offset;
        let cd_size = self.central.len() as u64;
        let zip64 = self.entries >= u64::from(u16::MAX)
            || cd_size >= u32::MAX as u64
            || cd_offset >= u32::MAX as u64;
        self.out.write_all(&self.central)?;
        if zip64 {
            let zip64_offset = cd_offset
                .checked_add(cd_size)
                .ok_or(ZipError::TooLarge("archive size"))?;
            // The version fields are 4.5 with host code 0, as the product writes them; the
            // disk-number fields stay 0 for a single-stream archive.
            let mut end64 = [0u8; ZIP64_END_LEN];
            put32(&mut end64, 0, ZIP64_END_SIGNATURE);
            put64(&mut end64, 4, ZIP64_END_LEN as u64 - 12);
            put32(&mut end64, 12, 0x002D_002D);
            put64(&mut end64, 24, self.entries);
            put64(&mut end64, 32, self.entries);
            put64(&mut end64, 40, cd_size);
            put64(&mut end64, 48, cd_offset);
            let mut locator = [0u8; ZIP64_LOCATOR_LEN];
            put32(&mut locator, 0, ZIP64_LOCATOR_SIGNATURE);
            put64(&mut locator, 8, zip64_offset);
            put32(&mut locator, 16, 1);
            self.out.write_all(&end64)?;
            self.out.write_all(&locator)?;
        }
        let mut end = [0u8; END_OF_CENTRAL_DIRECTORY_LEN];
        put32(&mut end, 0, END_OF_CENTRAL_DIRECTORY_SIGNATURE);
        put16(&mut end, 8, u16::try_from(self.entries).unwrap_or(u16::MAX));
        put16(
            &mut end,
            10,
            u16::try_from(self.entries).unwrap_or(u16::MAX),
        );
        put32(&mut end, 12, u32::try_from(cd_size).unwrap_or(u32::MAX));
        put32(&mut end, 16, u32::try_from(cd_offset).unwrap_or(u32::MAX));
        self.out.write_all(&end)?;
        self.out.flush()?;
        Ok(self.out)
    }
}

/// The name written for `name`: backslashes turned into `/`, as Fusion's writer does, then
/// checked with [`check_name`].
pub(crate) fn entry_name(name: &str, directory: bool) -> Result<Cow<'_, str>> {
    let name = if name.contains('\\') {
        Cow::Owned(name.replace('\\', "/"))
    } else {
        Cow::Borrowed(name)
    };
    check_name(&name, directory)?;
    Ok(name)
}

/// Check a member name (after backslashes were turned into `/`): non-empty, at most 65535
/// bytes — fewer for a name outside ASCII, whose Unicode Path extra field must fit 65535
/// bytes too — relative, a trailing `/` exactly for directories, and no empty, `.` or `..`
/// path component.
pub(crate) fn check_name(name: &str, directory: bool) -> Result<()> {
    let invalid = |why: &str| Err(ZipError::InvalidName(format!("{name:?}: {why}")));
    if name.is_empty() {
        return invalid("empty");
    }
    if name.len() > usize::from(u16::MAX) {
        return invalid("longer than 65535 bytes");
    }
    if !name.is_ascii() && name.len() + UNICODE_PATH_OVERHEAD > usize::from(u16::MAX) {
        return invalid("too long for the Unicode Path extra field of a name outside ASCII");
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

#[inline]
fn put64(buf: &mut [u8], at: usize, value: u64) {
    buf[at..at + 8].copy_from_slice(&value.to_le_bytes());
}
