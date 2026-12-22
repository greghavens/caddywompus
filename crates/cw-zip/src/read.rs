//! Reading archives held in memory (for example a whole file or a memory map), without copying.

use std::borrow::Cow;
use std::collections::HashMap;
use std::io::{self, BufRead, Read};
use std::sync::OnceLock;

use flate2::bufread::DeflateDecoder;

use crate::codepages::CodePages;
use crate::deflate::Inflater;
use crate::error::{Result, ZipError};
use crate::format::{
    CENTRAL_HEADER_LEN, CENTRAL_HEADER_SIGNATURE, DATA_DESCRIPTOR_LEN, DATA_DESCRIPTOR_MAX_LEN,
    DATA_DESCRIPTOR_SIGNATURE, DosDateTime, END_OF_CENTRAL_DIRECTORY_LEN,
    END_OF_CENTRAL_DIRECTORY_SIGNATURE, FLAG_DATA_DESCRIPTOR, FLAG_ENCRYPTED, FLAG_UTF8, HOST_UNIX,
    LOCAL_FLAG_MASK, LOCAL_HEADER_LEN, LOCAL_HEADER_SIGNATURE, MAX_COMMENT_LEN, Method,
    ZIP64_LOCATOR_LEN, ZIP64_LOCATOR_SIGNATURE, u16_at, u32_at,
};
use crate::names::{decode_name, decode_name_with};
use crate::zstd::{ZstdInflater, ZstdSource};

/// One central directory entry, borrowing its name, extra field and comment from the archive.
///
/// All fields are exactly as recorded; nothing is normalised.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Entry<'a> {
    name: &'a [u8],
    extra: &'a [u8],
    comment: &'a [u8],
    version_made_by: u16,
    version_needed: u16,
    flags: u16,
    method: u16,
    modified: DosDateTime,
    crc32: u32,
    compressed_size: u32,
    size: u32,
    internal_attributes: u16,
    external_attributes: u32,
    local_header_offset: u32,
}

impl<'a> Entry<'a> {
    /// Parse the central directory record at the start of `rec`; returns the entry and the
    /// record length.
    pub(crate) fn parse(rec: &'a [u8], offset: u64) -> Result<(Self, usize)> {
        if rec.len() < CENTRAL_HEADER_LEN {
            return Err(ZipError::Truncated("central directory"));
        }
        if u32_at(rec, 0) != CENTRAL_HEADER_SIGNATURE {
            return Err(ZipError::BadSignature {
                what: "central directory header",
                offset,
            });
        }
        let name_len = usize::from(u16_at(rec, 28));
        let extra_len = usize::from(u16_at(rec, 30));
        let comment_len = usize::from(u16_at(rec, 32));
        let total = CENTRAL_HEADER_LEN + name_len + extra_len + comment_len;
        if rec.len() < total {
            return Err(ZipError::Truncated("central directory"));
        }
        if u16_at(rec, 34) != 0 {
            return Err(ZipError::Unsupported("multi-disk archive"));
        }
        let compressed_size = u32_at(rec, 20);
        let size = u32_at(rec, 24);
        let local_header_offset = u32_at(rec, 42);
        if compressed_size == u32::MAX || size == u32::MAX || local_header_offset == u32::MAX {
            return Err(ZipError::Unsupported("ZIP64 entry"));
        }
        let name_end = CENTRAL_HEADER_LEN + name_len;
        let extra_end = name_end + extra_len;
        let entry = Self {
            name: &rec[CENTRAL_HEADER_LEN..name_end],
            extra: &rec[name_end..extra_end],
            comment: &rec[extra_end..total],
            version_made_by: u16_at(rec, 4),
            version_needed: u16_at(rec, 6),
            flags: u16_at(rec, 8),
            method: u16_at(rec, 10),
            modified: DosDateTime::from_raw(u16_at(rec, 14), u16_at(rec, 12)),
            crc32: u32_at(rec, 16),
            compressed_size,
            size,
            internal_attributes: u16_at(rec, 36),
            external_attributes: u32_at(rec, 38),
            local_header_offset,
        };
        Ok((entry, total))
    }

    /// The member name as raw bytes.
    #[must_use]
    pub const fn name_bytes(&self) -> &'a [u8] {
        self.name
    }

    /// The member name, if it is valid UTF-8 (always so for ASCII names, whatever the UTF-8 flag
    /// says).
    #[must_use]
    pub fn name(&self) -> Option<&'a str> {
        std::str::from_utf8(self.name).ok()
    }

    /// The member name decoded as Fusion's reader decodes it: from a matching Unicode Path
    /// extra field, else as UTF-8 when the UTF-8 flag is set, else in the code page of the
    /// entry's host system (see [`crate::names`]).
    #[must_use]
    pub fn decoded_name(&self) -> Cow<'a, str> {
        decode_name(self.name, self.extra, self.flags, self.host_system())
    }

    /// The member name decoded as [`Self::decoded_name`] does, on a system whose ANSI and OEM
    /// code pages are `pages`.
    #[must_use]
    pub fn decoded_name_with(&self, pages: CodePages) -> Cow<'a, str> {
        decode_name_with(self.name, self.extra, self.flags, self.host_system(), pages)
    }

    /// True for a directory entry (name ending in `/`).
    #[must_use]
    pub fn is_dir(&self) -> bool {
        self.name.last() == Some(&b'/')
    }

    /// The compression method, or `None` for a method other than Stored and Deflate.
    #[must_use]
    pub const fn method(&self) -> Option<Method> {
        Method::from_code(self.method)
    }

    /// The raw compression method code.
    #[must_use]
    pub const fn method_code(&self) -> u16 {
        self.method
    }

    /// General-purpose bit flags.
    #[must_use]
    pub const fn flags(&self) -> u16 {
        self.flags
    }

    /// True when the UTF-8 name flag is set.
    #[must_use]
    pub const fn is_utf8(&self) -> bool {
        self.flags & FLAG_UTF8 != 0
    }

    /// True when the entry is encrypted.
    #[must_use]
    pub const fn is_encrypted(&self) -> bool {
        self.flags & FLAG_ENCRYPTED != 0
    }

    /// True when the entry's data is followed by a data descriptor.
    #[must_use]
    pub const fn has_data_descriptor(&self) -> bool {
        self.flags & FLAG_DATA_DESCRIPTOR != 0
    }

    /// The "version made by" field: host system in the high byte, specification version in the
    /// low byte.
    #[must_use]
    pub const fn version_made_by(&self) -> u16 {
        self.version_made_by
    }

    /// Host system code (high byte of "version made by"); 3 is Unix.
    #[must_use]
    pub const fn host_system(&self) -> u8 {
        (self.version_made_by >> 8) as u8
    }

    /// The "version needed to extract" field.
    #[must_use]
    pub const fn version_needed(&self) -> u16 {
        self.version_needed
    }

    /// Last-modified timestamp.
    #[must_use]
    pub const fn modified(&self) -> DosDateTime {
        self.modified
    }

    /// CRC-32 of the uncompressed data.
    #[must_use]
    pub const fn crc32(&self) -> u32 {
        self.crc32
    }

    /// Size of the stored (possibly compressed) data.
    #[must_use]
    pub const fn compressed_size(&self) -> u64 {
        self.compressed_size as u64
    }

    /// Uncompressed size.
    #[must_use]
    pub const fn size(&self) -> u64 {
        self.size as u64
    }

    /// Internal file attributes.
    #[must_use]
    pub const fn internal_attributes(&self) -> u16 {
        self.internal_attributes
    }

    /// External file attributes (host specific).
    #[must_use]
    pub const fn external_attributes(&self) -> u32 {
        self.external_attributes
    }

    /// Unix mode (file type and permission bits) when the host system is Unix.
    #[must_use]
    pub const fn unix_mode(&self) -> Option<u32> {
        if self.host_system() == HOST_UNIX {
            Some(self.external_attributes >> 16)
        } else {
            None
        }
    }

    /// Offset of the entry's local header from the start of the archive.
    #[must_use]
    pub const fn local_header_offset(&self) -> u64 {
        self.local_header_offset as u64
    }

    /// The central directory extra field (empty in Fusion archives).
    #[must_use]
    pub const fn extra(&self) -> &'a [u8] {
        self.extra
    }

    /// The file comment (empty in Fusion archives).
    #[must_use]
    pub const fn comment(&self) -> &'a [u8] {
        self.comment
    }

    /// The method, or an error when the entry cannot be extracted by this crate.
    pub(crate) fn extractable_method(&self) -> Result<Method> {
        if self.is_encrypted() {
            return Err(ZipError::Unsupported("encrypted entry"));
        }
        self.method().ok_or(ZipError::Unsupported(
            "compression method other than Stored, Deflate or Zstandard",
        ))
    }

    /// Check the fixed part of the entry's local header and return the length of its name.
    pub(crate) fn check_local_header(&self, fixed: &[u8]) -> Result<usize> {
        if fixed.len() < LOCAL_HEADER_LEN {
            return Err(ZipError::Truncated("local header"));
        }
        if u32_at(fixed, 0) != LOCAL_HEADER_SIGNATURE {
            return Err(ZipError::BadSignature {
                what: "local header",
                offset: self.local_header_offset(),
            });
        }
        if u16_at(fixed, 8) != self.method {
            return Err(ZipError::Inconsistent(
                "local header and central directory record different methods",
            ));
        }
        if u16_at(fixed, 6) & LOCAL_FLAG_MASK != self.flags & LOCAL_FLAG_MASK {
            return Err(ZipError::Inconsistent(
                "local header and central directory record different flags",
            ));
        }
        if !self.has_data_descriptor() {
            // Without a data descriptor the local header carries the CRC-32 and sizes; the
            // compressed size may be left 0.
            if u32_at(fixed, 14) != self.crc32 {
                return Err(ZipError::Inconsistent(
                    "local header and central directory record different CRC-32s",
                ));
            }
            let local_compressed = u32_at(fixed, 18);
            if u32_at(fixed, 22) != self.size
                || (local_compressed != 0 && local_compressed != self.compressed_size)
            {
                return Err(ZipError::Inconsistent(
                    "local header and central directory record different sizes",
                ));
            }
        }
        let name_len = usize::from(u16_at(fixed, 26));
        if name_len != self.name.len() {
            return Err(ZipError::Inconsistent(
                "local header and central directory record different names",
            ));
        }
        Ok(name_len)
    }

    /// The fields a data descriptor must repeat: CRC-32, compressed size and size.
    pub(crate) const fn descriptor_fields(&self) -> (u32, u32, u32) {
        (self.crc32, self.compressed_size, self.size)
    }

    /// Check the data descriptor at the start of `following` against this entry.
    pub(crate) fn check_data_descriptor(&self, following: &[u8]) -> Result<()> {
        check_data_descriptor(following, self.descriptor_fields())
    }

    /// Check the local name against the central one and return the offset of the data and of
    /// its end, given the local header's fixed part and name. The data must end at or before
    /// `limit`, the start of the central directory.
    pub(crate) fn data_range(
        &self,
        fixed: &[u8],
        local_name: &[u8],
        limit: u64,
    ) -> Result<(u64, u64)> {
        if local_name != self.name {
            return Err(ZipError::Inconsistent(
                "local header and central directory record different names",
            ));
        }
        let variable = u64::from(u16_at(fixed, 26)) + u64::from(u16_at(fixed, 28));
        let start = self.local_header_offset() + LOCAL_HEADER_LEN as u64 + variable;
        let end = start + self.compressed_size();
        if end > limit {
            return Err(ZipError::Truncated("entry data"));
        }
        Ok((start, end))
    }
}

/// The end-of-central-directory record.
#[derive(Clone, Copy, Debug)]
pub(crate) struct EndRecord {
    /// Offset of the record from the start of the archive.
    pub position: u64,
    pub entries: u16,
    pub cd_size: u32,
    pub cd_offset: u32,
    pub comment_len: u16,
}

/// Find and parse the end-of-central-directory record in `tail`, the last bytes of an archive
/// whose total length is `archive_len`.
pub(crate) fn find_end_record(tail: &[u8], archive_len: u64) -> Result<EndRecord> {
    if tail.len() < END_OF_CENTRAL_DIRECTORY_LEN {
        return Err(ZipError::NotZip);
    }
    let tail_start = archive_len - tail.len() as u64;
    let lowest = tail
        .len()
        .saturating_sub(END_OF_CENTRAL_DIRECTORY_LEN + MAX_COMMENT_LEN);
    let mut pos = tail.len() - END_OF_CENTRAL_DIRECTORY_LEN;
    loop {
        if u32_at(tail, pos) == END_OF_CENTRAL_DIRECTORY_SIGNATURE {
            let comment_len = u16_at(tail, pos + 20);
            // The comment must reach exactly to the end of the archive.
            if pos + END_OF_CENTRAL_DIRECTORY_LEN + usize::from(comment_len) == tail.len() {
                return parse_end_record(tail, pos, tail_start);
            }
        }
        if pos == lowest {
            return Err(ZipError::NotZip);
        }
        pos -= 1;
    }
}

fn parse_end_record(tail: &[u8], pos: usize, tail_start: u64) -> Result<EndRecord> {
    let r = &tail[pos..];
    if u16_at(r, 4) != 0 || u16_at(r, 6) != 0 || u16_at(r, 8) != u16_at(r, 10) {
        return Err(ZipError::Unsupported("multi-disk archive"));
    }
    let record = EndRecord {
        position: tail_start + pos as u64,
        entries: u16_at(r, 10),
        cd_size: u32_at(r, 12),
        cd_offset: u32_at(r, 16),
        comment_len: u16_at(r, 20),
    };
    let zip64_marker = record.entries == u16::MAX
        || record.cd_size == u32::MAX
        || record.cd_offset == u32::MAX
        || (pos >= ZIP64_LOCATOR_LEN
            && u32_at(tail, pos - ZIP64_LOCATOR_LEN) == ZIP64_LOCATOR_SIGNATURE);
    if zip64_marker {
        return Err(ZipError::Unsupported("ZIP64 archive"));
    }
    if u64::from(record.cd_offset) + u64::from(record.cd_size) > record.position {
        return Err(ZipError::Truncated("central directory"));
    }
    // Each record is 46 bytes plus at most three 65,535-byte variable fields: reject a size
    // that cannot hold the stated number of records before anything is allocated for it.
    let entries = u64::from(record.entries);
    let cd_size = u64::from(record.cd_size);
    let max_record = (CENTRAL_HEADER_LEN + 3 * usize::from(u16::MAX)) as u64;
    if cd_size < entries * CENTRAL_HEADER_LEN as u64 || cd_size > entries * max_record {
        return Err(ZipError::Corrupt(
            "central directory size disagrees with its entries",
        ));
    }
    Ok(record)
}

/// Visit the records of a central directory, calling `f` with each entry and the offset of its
/// record inside `cd`. Fails unless exactly `count` records fill `cd`.
pub(crate) fn walk_central_directory<'a>(
    cd: &'a [u8],
    cd_offset: u64,
    count: usize,
    mut f: impl FnMut(Entry<'a>, usize),
) -> Result<()> {
    let mut at = 0;
    for _ in 0..count {
        let (entry, len) = Entry::parse(&cd[at..], cd_offset + at as u64)?;
        f(entry, at);
        at += len;
    }
    if at != cd.len() {
        return Err(ZipError::Corrupt(
            "central directory size disagrees with its entries",
        ));
    }
    Ok(())
}

/// A ZIP archive held in memory. Parsing reads only the central directory; member data is read
/// on demand and never copied unless it must be inflated.
#[derive(Clone, Debug)]
pub struct ZipArchive<'a> {
    data: &'a [u8],
    entries: Vec<Entry<'a>>,
    comment: &'a [u8],
    cd_offset: u64,
    names: OnceLock<HashMap<&'a [u8], usize>>,
}

impl<'a> ZipArchive<'a> {
    /// Parse the archive in `data`. Accepts any entry order, host system, flag and method
    /// combination; only ZIP64, multi-disk archives are rejected here (encrypted entries and
    /// unknown methods are rejected when extracted).
    ///
    /// # Errors
    ///
    /// [`ZipError::NotZip`], [`ZipError::Truncated`], [`ZipError::BadSignature`],
    /// [`ZipError::Unsupported`] or [`ZipError::Corrupt`] for a malformed central directory.
    pub fn new(data: &'a [u8]) -> Result<Self> {
        let end = find_end_record(data, data.len() as u64)?;
        let cd_start = end.cd_offset as usize;
        let cd = &data[cd_start..cd_start + end.cd_size as usize];
        let mut entries = Vec::with_capacity(usize::from(end.entries));
        walk_central_directory(cd, cd_start as u64, usize::from(end.entries), |e, _| {
            entries.push(e);
        })?;
        let comment_start = end.position as usize + END_OF_CENTRAL_DIRECTORY_LEN;
        Ok(Self {
            data,
            entries,
            comment: &data[comment_start..comment_start + usize::from(end.comment_len)],
            cd_offset: u64::from(end.cd_offset),
            names: OnceLock::new(),
        })
    }

    /// The whole archive.
    #[must_use]
    pub const fn data(&self) -> &'a [u8] {
        self.data
    }

    /// The archive comment (empty in Fusion archives).
    #[must_use]
    pub const fn comment(&self) -> &'a [u8] {
        self.comment
    }

    /// Number of entries.
    #[must_use]
    pub fn len(&self) -> usize {
        self.entries.len()
    }

    /// True when the archive has no entries.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.entries.is_empty()
    }

    /// The entries in central directory order.
    #[must_use]
    pub fn entries(&self) -> &[Entry<'a>] {
        &self.entries
    }

    /// The first entry whose name is exactly `name` (byte comparison, case-sensitive).
    ///
    /// The first call builds a name index, so repeated lookups take constant time.
    #[must_use]
    pub fn by_name(&self, name: &str) -> Option<&Entry<'a>> {
        let names = self
            .names
            .get_or_init(|| name_index(self.entries.iter().map(|e| e.name)));
        names.get(name.as_bytes()).map(|&i| &self.entries[i])
    }

    /// The entry's stored bytes (compressed when the method is Deflate), borrowed from the
    /// archive.
    ///
    /// # Errors
    ///
    /// [`ZipError::BadSignature`] or [`ZipError::Truncated`] for a damaged local header or data
    /// (the data must end before the central directory), [`ZipError::Inconsistent`] when the
    /// local header records another name, method or flags than the central directory (or,
    /// without a data descriptor, another CRC-32 or size).
    pub fn raw_data(&self, entry: &Entry<'_>) -> Result<&'a [u8]> {
        let (start, end) = self.raw_range(entry)?;
        Ok(&self.data[start..end])
    }

    /// The bounds of the entry's stored bytes in the archive, after checking its local header.
    fn raw_range(&self, entry: &Entry<'_>) -> Result<(usize, usize)> {
        let truncated = || ZipError::Truncated("local header");
        let header_start = usize::try_from(entry.local_header_offset()).map_err(|_| truncated())?;
        let header = self.data.get(header_start..).ok_or_else(truncated)?;
        let name_len = entry.check_local_header(header)?;
        let name_end = LOCAL_HEADER_LEN + name_len;
        let local_name = header
            .get(LOCAL_HEADER_LEN..name_end)
            .ok_or_else(truncated)?;
        let (start, end) = entry.data_range(header, local_name, self.cd_offset)?;
        // Both bounds are below the central directory offset, which is inside `data`.
        Ok((start as usize, end as usize))
    }

    /// The bytes a data descriptor is read from when the reader stands at `at`.
    fn descriptor_bytes(&self, at: usize) -> &'a [u8] {
        let at = at.min(self.data.len());
        &self.data[at..(at + DATA_DESCRIPTOR_MAX_LEN).min(self.data.len())]
    }

    /// A streaming reader of the entry's uncompressed data. It checks the size and CRC-32 —
    /// and the data descriptor when the entry has one — when it reaches the end and reports a
    /// mismatch as an [`io::ErrorKind::InvalidData`] error.
    ///
    /// # Errors
    ///
    /// As [`Self::raw_data`], plus [`ZipError::Unsupported`] for encrypted entries and unknown
    /// methods.
    pub fn reader(&self, entry: &Entry<'_>) -> Result<EntryReader<&'a [u8]>> {
        let method = entry.extractable_method()?;
        let (start, end) = self.raw_range(entry)?;
        let descriptor = entry
            .has_data_descriptor()
            .then(|| self.descriptor_bytes(end).to_vec());
        EntryReader::new(&self.data[start..end], method, entry, descriptor)
    }

    /// The entry's uncompressed data, checked against the recorded size and CRC-32, and against
    /// the data descriptor when the entry has one. Stored entries are borrowed from the archive;
    /// deflated and zstd ones are inflated into a new buffer.
    ///
    /// # Errors
    ///
    /// As [`Self::reader`], plus [`ZipError::Corrupt`], [`ZipError::SizeMismatch`] and
    /// [`ZipError::CrcMismatch`].
    pub fn read(&self, entry: &Entry<'_>) -> Result<Cow<'a, [u8]>> {
        if entry.extractable_method()? == Method::Stored {
            let (start, end) = self.raw_range(entry)?;
            let data = &self.data[start..end];
            if data.len() as u64 != entry.size() {
                return Err(ZipError::SizeMismatch {
                    expected: entry.size(),
                    actual: data.len() as u64,
                });
            }
            check_crc(entry, data)?;
            if entry.has_data_descriptor() {
                entry.check_data_descriptor(self.descriptor_bytes(end))?;
            }
            return Ok(Cow::Borrowed(data));
        }
        let mut out = Vec::new();
        self.read_into(entry, &mut Inflater::new(), &mut out)?;
        Ok(Cow::Owned(out))
    }

    /// Append the entry's uncompressed data to `out`, reusing `inflater`, and check its size and
    /// CRC-32, and its data descriptor when it has one. On error `out` is left as it was.
    /// `inflater` is only used for deflate entries; zstd entries are inflated with their own
    /// context.
    ///
    /// # Errors
    ///
    /// As [`Self::read`].
    pub fn read_into(
        &self,
        entry: &Entry<'_>,
        inflater: &mut Inflater,
        out: &mut Vec<u8>,
    ) -> Result<()> {
        let start = out.len();
        let result = self.read_inner(entry, inflater, out);
        if result.is_err() {
            out.truncate(start);
        }
        result
    }

    fn read_inner(
        &self,
        entry: &Entry<'_>,
        inflater: &mut Inflater,
        out: &mut Vec<u8>,
    ) -> Result<()> {
        let method = entry.extractable_method()?;
        let (data_start, data_end) = self.raw_range(entry)?;
        let raw = &self.data[data_start..data_end];
        let start = out.len();
        // Where the reader stands once the data is read: after the member, except for a zstd
        // member whose frame ends before its last loaded piece.
        let mut after = data_end;
        match method {
            Method::Stored => {
                if raw.len() as u64 != entry.size() {
                    return Err(ZipError::SizeMismatch {
                        expected: entry.size(),
                        actual: raw.len() as u64,
                    });
                }
                out.extend_from_slice(raw);
            }
            Method::Deflated => inflater.inflate_into(raw, entry.size as usize, out)?,
            Method::Zstd => {
                let loaded = ZstdInflater::new().inflate_member(raw, entry.size as usize, out)?;
                after = data_start + loaded;
            }
        }
        check_crc(entry, &out[start..])?;
        if entry.has_data_descriptor() {
            entry.check_data_descriptor(self.descriptor_bytes(after))?;
        }
        Ok(())
    }
}

/// Index of the first entry of each name.
pub(crate) fn name_index<K: Eq + std::hash::Hash>(
    names: impl Iterator<Item = K>,
) -> HashMap<K, usize> {
    let mut index = HashMap::new();
    for (i, name) in names.enumerate() {
        index.entry(name).or_insert(i);
    }
    index
}

fn check_crc(entry: &Entry<'_>, data: &[u8]) -> Result<()> {
    let actual = crc32fast::hash(data);
    if actual == entry.crc32() {
        Ok(())
    } else {
        Err(ZipError::CrcMismatch {
            expected: entry.crc32(),
            actual,
        })
    }
}

/// Check the data descriptor at the start of `following`, the bytes where the reader stands once
/// it has read a member's data: an optional signature, then the CRC-32, compressed size and
/// size, which must equal `fields` (the central directory's).
pub(crate) fn check_data_descriptor(following: &[u8], fields: (u32, u32, u32)) -> Result<()> {
    let record = match following.get(..4) {
        Some(sig) if u32_at(sig, 0) == DATA_DESCRIPTOR_SIGNATURE => &following[4..],
        _ => following,
    };
    if record.len() < DATA_DESCRIPTOR_LEN {
        return Err(ZipError::Truncated("data descriptor"));
    }
    if (u32_at(record, 0), u32_at(record, 4), u32_at(record, 8)) != fields {
        return Err(ZipError::Inconsistent(
            "data descriptor and central directory disagree",
        ));
    }
    Ok(())
}

enum Source<R: BufRead> {
    Stored(R),
    Deflated(DeflateDecoder<R>),
    Zstd(Box<ZstdSource<R>>),
}

// `ZstdSource` does not implement Debug, so the variants are named without their contents.
impl<R: BufRead> std::fmt::Debug for Source<R> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Stored(_) => f.write_str("Stored"),
            Self::Deflated(_) => f.write_str("Deflated"),
            Self::Zstd(_) => f.write_str("Zstd"),
        }
    }
}

/// A streaming reader of one entry's uncompressed data.
///
/// `R` yields exactly the entry's stored bytes. At end of data the reader checks the size and
/// CRC-32 recorded in the central directory, and the data descriptor when the entry has one,
/// and fails with [`io::ErrorKind::InvalidData`] (the inner error is a [`ZipError`]) on a
/// mismatch.
#[derive(Debug)]
pub struct EntryReader<R: BufRead> {
    source: Source<R>,
    hasher: crc32fast::Hasher,
    expected_crc: u32,
    expected_size: u64,
    compressed_size: u64,
    produced: u64,
    verified: bool,
    /// For an entry with a data descriptor: the bytes following the member's data, up to
    /// [`DATA_DESCRIPTOR_MAX_LEN`]; `None` otherwise.
    descriptor: Option<Vec<u8>>,
    /// The entry's central directory fields the descriptor is checked against.
    descriptor_fields: (u32, u32, u32),
}

impl<R: BufRead> EntryReader<R> {
    pub(crate) fn new(
        raw: R,
        method: Method,
        entry: &Entry<'_>,
        descriptor: Option<Vec<u8>>,
    ) -> Result<Self> {
        let source = match method {
            Method::Stored => Source::Stored(raw),
            Method::Deflated => Source::Deflated(DeflateDecoder::new(raw)),
            // Read like the whole-member path: the first frame only, in 128 KiB pieces.
            Method::Zstd => Source::Zstd(Box::new(ZstdSource::new(raw))),
        };
        Ok(Self {
            source,
            hasher: crc32fast::Hasher::new(),
            expected_crc: entry.crc32(),
            expected_size: entry.size(),
            compressed_size: entry.compressed_size(),
            produced: 0,
            verified: false,
            descriptor,
            descriptor_fields: entry.descriptor_fields(),
        })
    }

    /// Uncompressed size recorded for the entry.
    #[must_use]
    pub const fn size(&self) -> u64 {
        self.expected_size
    }

    fn finish(&mut self) -> io::Result<()> {
        if self.verified {
            return Ok(());
        }
        if self.produced != self.expected_size {
            return Err(ZipError::SizeMismatch {
                expected: self.expected_size,
                actual: self.produced,
            }
            .into());
        }
        if let Source::Deflated(r) = &self.source
            && r.total_in() != self.compressed_size
        {
            // The stream ended before the recorded compressed size, or the recorded size
            // runs past the end of the data.
            return Err(ZipError::Corrupt("deflate stream does not fill the member").into());
        }
        let actual = self.hasher.clone().finalize();
        if actual != self.expected_crc {
            return Err(ZipError::CrcMismatch {
                expected: self.expected_crc,
                actual,
            }
            .into());
        }
        if let Some(following) = &self.descriptor {
            // A zstd member whose frame ended before its last loaded piece leaves the reader
            // inside the member: the descriptor is read from there.
            let mut at = Vec::with_capacity(DATA_DESCRIPTOR_MAX_LEN);
            if let Source::Zstd(r) = &mut self.source
                && r.loaded() < self.compressed_size
            {
                r.raw_mut()
                    .take(DATA_DESCRIPTOR_MAX_LEN as u64)
                    .read_to_end(&mut at)?;
            }
            let rest = DATA_DESCRIPTOR_MAX_LEN - at.len();
            at.extend_from_slice(&following[..rest.min(following.len())]);
            check_data_descriptor(&at, self.descriptor_fields)?;
        }
        self.verified = true;
        Ok(())
    }
}
impl<R: BufRead> Read for EntryReader<R> {
    fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
        if buf.is_empty() {
            return Ok(0);
        }
        let n = match &mut self.source {
            Source::Stored(r) => r.read(buf)?,
            Source::Deflated(r) => r.read(buf)?,
            Source::Zstd(r) => r.read(buf)?,
        };
        if n == 0 {
            self.finish()?;
            return Ok(0);
        }
        self.produced += n as u64;
        if self.produced > self.expected_size {
            return Err(ZipError::SizeMismatch {
                expected: self.expected_size,
                actual: self.produced,
            }
            .into());
        }
        self.hasher.update(&buf[..n]);
        Ok(n)
    }
}
