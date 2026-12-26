//! Reading archives held in memory (for example a whole file or a memory map), without copying.
//!
//! Opening follows Fusion's ZIP reader:
//!
//! * The end-of-central-directory record is the signature closest to the end of the last
//!   65,557 bytes (a signature inside the comment included). Its fixed part and its comment must
//!   lie inside the data; bytes after the comment are allowed.
//! * Its total entry count is used; "entries on this disk" and the central directory disk are
//!   not looked at. A "this disk" other than 0 marks a multi-volume archive, which is rejected.
//!   An entry count of 0 must go with a central directory size of 0, and the reverse.
//! * ZIP64: when a 16-bit field of the record is 0xFFFF, a 32-bit one 0xFFFFFFFF, or exactly 76
//!   bytes separate the end of the central directory from the record, the 20 bytes before the
//!   record are looked at for a ZIP64 locator. Without one the 32-bit values stand. With one,
//!   its disk count must be 0 or 1, the ZIP64 record must be at the offset it names, carry its
//!   signature and the disk number 0, and lie at or after the end of the central directory it
//!   describes; its start disk, entry count, size and offset replace the 32-bit ones.
//! * Otherwise the record must lie at or after the end of the central directory, and any bytes
//!   between the two are taken to be prepended to the archive (as in a self-extractor): that
//!   amount is added to the central directory offset and to every local header offset.
//! * Exactly "total entries" central records are read from the central directory offset; they
//!   may run past the recorded directory size, which is otherwise ignored. Each record needs its
//!   signature, must lie inside the data, and its extra field must be a sequence of whole items.
//!   A ZIP64 item gives, in order, the uncompressed size, compressed size, local header offset
//!   and start disk — each only when the header field holds 0xFFFFFFFF (0xFFFF for the disk);
//!   it must be long enough for them. Two records naming the same disk and local header offset
//!   are rejected.
//! * Entries are then ordered by start disk and local header offset.
//!
//! Reading a member checks, in order: the local header ([`Entry`] documents the checks), the
//! method (only Stored, Deflate, bzip2 and Zstandard are read: [`ZipError::UnsupportedMethod`]
//! otherwise), encryption ([`ZipError::Encrypted`]: no password is ever supplied), then the
//! data: the exact uncompressed size, and the CRC-32. A data descriptor is never read.
//!
//! The stored data is read in pieces of 128 KiB from the start of the member's data; a piece
//! that runs past the end of the archive cannot be read, so the readable input of a member is
//! its pieces that lie inside the archive.

use std::borrow::Cow;
use std::collections::HashMap;
use std::io::{self, BufRead, Read};
use std::sync::OnceLock;

use crate::codepages::CodePages;
use crate::decode::{Source, decode_member};
use crate::deflate::Inflater;
use crate::error::{Result, ZipError};
use crate::format::{
    AES_EXTRA_ID, CENTRAL_HEADER_LEN, CENTRAL_HEADER_SIGNATURE, DosDateTime,
    END_OF_CENTRAL_DIRECTORY_LEN, END_OF_CENTRAL_DIRECTORY_SIGNATURE, END_SEARCH_LEN,
    FLAG_DATA_DESCRIPTOR, FLAG_ENCRYPTED, FLAG_UTF8, HOST_UNIX, LOCAL_FLAG_MASK, LOCAL_HEADER_LEN,
    LOCAL_HEADER_SIGNATURE, METHOD_AES, Method, ZIP64_END_LEN, ZIP64_END_SIGNATURE, ZIP64_EXTRA_ID,
    ZIP64_LOCATOR_LEN, ZIP64_LOCATOR_SIGNATURE, u16_at, u32_at, u64_at,
};
use crate::names::{decode_name, decode_name_with};
use crate::zstd::INPUT_CHUNK;

/// Gap between the end of the central directory and the end record that holds exactly a ZIP64
/// end record and locator, and so makes the reader look for them.
const ZIP64_GAP: u64 = (ZIP64_END_LEN + ZIP64_LOCATOR_LEN) as u64;

/// Check that `extra` is a sequence of whole items: a 16-bit id, a 16-bit length, then that
/// many bytes.
pub(crate) fn check_extra(extra: &[u8]) -> Result<()> {
    let mut rest = extra;
    while !rest.is_empty() {
        if rest.len() < 4 {
            return Err(ZipError::Corrupt("extra field ends inside an item header"));
        }
        let len = 4 + usize::from(u16_at(rest, 2));
        if len > rest.len() {
            return Err(ZipError::Corrupt("extra field item runs past the field"));
        }
        rest = &rest[len..];
    }
    Ok(())
}

/// The data of the first item with header id `id` in an extra field checked by
/// [`check_extra`].
pub(crate) fn extra_item(extra: &[u8], id: u16) -> Option<&[u8]> {
    let mut rest = extra;
    while rest.len() >= 4 {
        let len = usize::from(u16_at(rest, 2));
        let data = rest.get(4..4 + len)?;
        if u16_at(rest, 0) == id {
            return Some(data);
        }
        rest = &rest[4 + len..];
    }
    None
}

/// The WinZip AES parameters of an entry.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Aes {
    /// AE-1 or AE-2.
    pub version: u16,
    /// Key strength: 1, 2 or 3 (128, 192 or 256 bits).
    pub strength: u8,
    /// The compression method of the encrypted data.
    pub method: u16,
}

impl Aes {
    /// The parameters in an AES extra item, when it is at least 7 bytes long, of version 1 or
    /// 2, vendor `AE` and strength 1 to 3.
    fn parse(item: &[u8]) -> Option<Self> {
        if item.len() < 7 {
            return None;
        }
        let version = u16_at(item, 0);
        let strength = item[4];
        ((1..=2).contains(&version) && &item[2..4] == b"AE" && (1..=3).contains(&strength)).then(
            || Self {
                version,
                strength,
                method: u16_at(item, 5),
            },
        )
    }
}

/// One central directory entry, borrowing its name, extra field and comment from the archive.
///
/// Sizes and the local header offset include ZIP64 values; the local header offset includes
/// any bytes prepended to the archive. Everything else is exactly as recorded.
///
/// Before its data is read, the entry's local header is checked against it, in this order: the
/// signature; general-purpose flag bits 0 to 3; the extra field, which must be a sequence of
/// whole items (a ZIP64 item of at least 16 bytes gives the local uncompressed and compressed
/// sizes); for an AES entry stored with method 99, the local AES item (as in the central
/// directory, with the same AE-2 setting and strength), whose method takes the place of 99;
/// the method; and, without a data descriptor flag, the CRC-32, the uncompressed size and the
/// compressed size (which may be 0). The local name, version and timestamp are not compared.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Entry<'a> {
    name: &'a [u8],
    extra: &'a [u8],
    comment: &'a [u8],
    version_made_by: u16,
    version_needed: u16,
    flags: u16,
    method: u16,
    aes: Option<Aes>,
    modified: DosDateTime,
    crc32: u32,
    compressed_size: u64,
    size: u64,
    disk_start: u32,
    internal_attributes: u16,
    external_attributes: u32,
    local_header_offset: u64,
}

impl<'a> Entry<'a> {
    /// Parse the central directory record at the start of `rec`, whose local header offset is
    /// shifted by `shift` prepended bytes; returns the entry and the record length.
    pub(crate) fn parse(rec: &'a [u8], offset: u64, shift: u64) -> Result<(Self, usize)> {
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
        let name_end = CENTRAL_HEADER_LEN + name_len;
        let extra_end = name_end + extra_len;
        let extra = &rec[name_end..extra_end];
        check_extra(extra)?;

        let mut size = u64::from(u32_at(rec, 24));
        let mut compressed_size = u64::from(u32_at(rec, 20));
        let mut local_header_offset = u64::from(u32_at(rec, 42));
        let mut disk_start = u32::from(u16_at(rec, 34));
        if let Some(item) = extra_item(extra, ZIP64_EXTRA_ID) {
            let wide = [size, compressed_size, local_header_offset].map(|v| v == 0xFFFF_FFFF);
            let wide_disk = disk_start == 0xFFFF;
            let needed = 8 * wide.iter().filter(|&&w| w).count() + if wide_disk { 4 } else { 0 };
            if item.len() < needed {
                return Err(ZipError::Corrupt("ZIP64 extra field too short"));
            }
            let mut at = 0;
            for (field, wide) in [&mut size, &mut compressed_size, &mut local_header_offset]
                .into_iter()
                .zip(wide)
            {
                if wide {
                    *field = u64_at(item, at);
                    at += 8;
                }
            }
            if wide_disk {
                disk_start = u32_at(item, at);
            }
        }
        let method = u16_at(rec, 10);
        let aes = if method == METHOD_AES {
            extra_item(extra, AES_EXTRA_ID).and_then(Aes::parse)
        } else {
            None
        };
        let local_header_offset = local_header_offset
            .checked_add(shift)
            .ok_or(ZipError::Corrupt("local header offset out of range"))?;
        let entry = Self {
            name: &rec[CENTRAL_HEADER_LEN..name_end],
            extra,
            comment: &rec[extra_end..total],
            version_made_by: u16_at(rec, 4),
            version_needed: u16_at(rec, 6),
            flags: u16_at(rec, 8),
            method,
            aes,
            modified: DosDateTime::from_raw(u16_at(rec, 14), u16_at(rec, 12)),
            crc32: u32_at(rec, 16),
            compressed_size,
            size,
            disk_start,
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

    /// The member name decoded as Fusion's reader decodes it on an English-language system:
    /// from a matching Unicode Path extra field, else as UTF-8 when the UTF-8 flag is set, else
    /// in the code page of the entry's host system (see [`crate::names`]).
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

    /// True when the name ends in `/`.
    #[must_use]
    pub fn is_dir(&self) -> bool {
        self.name.last() == Some(&b'/')
    }

    /// The compression method — for an AES entry, the method of the encrypted data — or `None`
    /// for a method this crate does not read.
    #[must_use]
    pub const fn method(&self) -> Option<Method> {
        Method::from_code(self.effective_method())
    }

    /// The raw method code of the headers (99 for an AES entry).
    #[must_use]
    pub const fn method_code(&self) -> u16 {
        self.method
    }

    /// The method code of the data: the AES item's for an AES entry, else the header's.
    const fn effective_method(&self) -> u16 {
        match self.aes {
            Some(aes) => aes.method,
            None => self.method,
        }
    }

    /// The AES parameters, for an entry of method 99 with a valid AES extra item.
    #[must_use]
    pub const fn aes(&self) -> Option<Aes> {
        self.aes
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

    /// True when the entry is encrypted (flag bit 0).
    #[must_use]
    pub const fn is_encrypted(&self) -> bool {
        self.flags & FLAG_ENCRYPTED != 0
    }

    /// True when the data descriptor flag is set (the descriptor itself is never read).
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
        self.compressed_size
    }

    /// Uncompressed size.
    #[must_use]
    pub const fn size(&self) -> u64 {
        self.size
    }

    /// The disk the entry starts on.
    #[must_use]
    pub const fn disk_start(&self) -> u32 {
        self.disk_start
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

    /// Position of the entry's local header in the archive.
    #[must_use]
    pub const fn local_header_offset(&self) -> u64 {
        self.local_header_offset
    }

    /// The central directory extra field.
    #[must_use]
    pub const fn extra(&self) -> &'a [u8] {
        self.extra
    }

    /// The file comment.
    #[must_use]
    pub const fn comment(&self) -> &'a [u8] {
        self.comment
    }

    /// Check the entry's local header — its fixed part `fixed` and its extra field `extra` —
    /// in the order the type documents.
    pub(crate) fn check_local_header(&self, fixed: &[u8], extra: &[u8]) -> Result<()> {
        if u32_at(fixed, 0) != LOCAL_HEADER_SIGNATURE {
            return Err(ZipError::BadSignature {
                what: "local header",
                offset: self.local_header_offset,
            });
        }
        if u16_at(fixed, 6) & LOCAL_FLAG_MASK != self.flags & LOCAL_FLAG_MASK {
            return Err(ZipError::Inconsistent(
                "local header and central directory record different flags",
            ));
        }
        check_extra(extra)?;
        let (mut size, mut compressed_size) =
            (u64::from(u32_at(fixed, 22)), u64::from(u32_at(fixed, 18)));
        if let Some(item) = extra_item(extra, ZIP64_EXTRA_ID)
            && item.len() >= 16
        {
            size = u64_at(item, 0);
            compressed_size = u64_at(item, 8);
        }
        let mut method = u16_at(fixed, 8);
        if method == METHOD_AES
            && let Some(central) = self.aes
            && let Some(item) = extra_item(extra, AES_EXTRA_ID)
        {
            let local =
                Aes::parse(item).ok_or(ZipError::Inconsistent("invalid local AES field"))?;
            if (local.version == 2) != (central.version == 2) || local.strength != central.strength
            {
                return Err(ZipError::Inconsistent(
                    "local and central AES fields disagree",
                ));
            }
            method = local.method;
        }
        if method != self.effective_method() {
            return Err(ZipError::Inconsistent(
                "local header and central directory record different methods",
            ));
        }
        if !self.has_data_descriptor() {
            if u32_at(fixed, 14) != self.crc32 {
                return Err(ZipError::Inconsistent(
                    "local header and central directory record different CRC-32s",
                ));
            }
            if size != self.size
                || (compressed_size != 0 && compressed_size != self.compressed_size)
            {
                return Err(ZipError::Inconsistent(
                    "local header and central directory record different sizes",
                ));
            }
        }
        Ok(())
    }

    /// After the local header: the method to decode with, or the error for an unsupported
    /// method or an encrypted entry, in that order.
    pub(crate) fn decodable_method(&self) -> Result<Method> {
        let method = self
            .method()
            .ok_or(ZipError::UnsupportedMethod(self.effective_method()))?;
        if self.is_encrypted() {
            return Err(ZipError::Encrypted);
        }
        Ok(method)
    }

    /// True when the CRC-32 is checked: always, except for AE-2 entries.
    pub(crate) fn checks_crc(&self) -> bool {
        !matches!(self.aes, Some(Aes { version: 2, .. }))
    }

    /// How many bytes of the member's data, starting at `data_start` in an archive of
    /// `archive_len` bytes, can be read in [`INPUT_CHUNK`]-byte pieces.
    pub(crate) fn readable_len(&self, data_start: u64, archive_len: u64) -> u64 {
        let available = archive_len.saturating_sub(data_start);
        if self.compressed_size <= available {
            self.compressed_size
        } else {
            available - available % INPUT_CHUNK as u64
        }
    }
}

/// Where an archive's central directory is, as found from its end record.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Directory {
    /// Position of the first central record (prepended bytes included).
    pub offset: u64,
    /// Number of central records.
    pub entries: u64,
    /// Bytes prepended to the archive, added to every local header offset.
    pub shift: u64,
    /// Position and length of the archive comment.
    pub comment: (u64, usize),
}

/// A source of archive bytes for [`find_directory`]: fills the buffer from the given position,
/// or fails with [`ZipError::Truncated`] when the data ends first.
pub(crate) type ReadAt<'r> = dyn FnMut(u64, &mut [u8]) -> Result<()> + 'r;

/// Find the central directory of an archive of `len` bytes (see the module docs).
pub(crate) fn find_directory(len: u64, read_at: &mut ReadAt<'_>) -> Result<Directory> {
    let search_len = len.min(END_SEARCH_LEN as u64);
    let search_start = len - search_len;
    let mut tail = vec![0; search_len as usize];
    read_at(search_start, &mut tail)?;
    let pos = (0..tail.len().saturating_sub(3))
        .rev()
        .find(|&p| u32_at(&tail, p) == END_OF_CENTRAL_DIRECTORY_SIGNATURE)
        .ok_or(ZipError::NotZip)?;
    let record = tail
        .get(pos..pos + END_OF_CENTRAL_DIRECTORY_LEN)
        .ok_or(ZipError::Truncated("end of central directory record"))?;
    let comment_len = usize::from(u16_at(record, 20));
    if pos + END_OF_CENTRAL_DIRECTORY_LEN + comment_len > tail.len() {
        return Err(ZipError::Truncated("archive comment"));
    }
    let position = search_start + pos as u64;
    let comment = (position + END_OF_CENTRAL_DIRECTORY_LEN as u64, comment_len);

    let this_disk = u16_at(record, 4);
    let mut entries = u64::from(u16_at(record, 10));
    let mut cd_size = u64::from(u32_at(record, 12));
    let mut cd_offset = u64::from(u32_at(record, 16));
    let wide = [4, 6, 8, 10].iter().any(|&at| u16_at(record, at) == 0xFFFF)
        || cd_size == 0xFFFF_FFFF
        || cd_offset == 0xFFFF_FFFF
        || position.checked_sub(cd_offset + cd_size) == Some(ZIP64_GAP);
    let mut zip64 = false;
    if wide && position >= ZIP64_LOCATOR_LEN as u64 {
        let mut locator = [0; ZIP64_LOCATOR_LEN];
        read_at(position - ZIP64_LOCATOR_LEN as u64, &mut locator)?;
        if u32_at(&locator, 0) == ZIP64_LOCATOR_SIGNATURE {
            zip64 = true;
            let disks = u32_at(&locator, 16).max(1);
            if disks > 1 {
                return Err(ZipError::Unsupported("multi-volume archive"));
            }
            let at = u64_at(&locator, 8);
            let mut end64 = [0; ZIP64_END_LEN];
            read_at(at, &mut end64)?;
            if u32_at(&end64, 0) != ZIP64_END_SIGNATURE {
                return Err(ZipError::BadSignature {
                    what: "ZIP64 end of central directory record",
                    offset: at,
                });
            }
            if u32_at(&end64, 16) != disks - 1 {
                return Err(ZipError::Unsupported("multi-volume archive"));
            }
            entries = u64_at(&end64, 32);
            cd_size = u64_at(&end64, 40);
            cd_offset = u64_at(&end64, 48);
            if cd_offset.checked_add(cd_size).is_none_or(|end| at < end) {
                return Err(ZipError::Truncated("central directory"));
            }
        }
    }
    if !zip64 && this_disk != 0 {
        return Err(ZipError::Unsupported("multi-volume archive"));
    }
    if (entries == 0) != (cd_size == 0) {
        return Err(ZipError::Corrupt(
            "central directory size disagrees with its entries",
        ));
    }
    let shift = if zip64 {
        0
    } else {
        position
            .checked_sub(cd_offset + cd_size)
            .ok_or(ZipError::Truncated("central directory"))?
    };
    Ok(Directory {
        offset: cd_offset + shift,
        entries,
        shift,
        comment,
    })
}

/// Visit the `count` central records at the start of `cd` (which may hold more data after
/// them), calling `f` with each entry and the position of its record in `cd`.
pub(crate) fn walk_central_directory<'a>(
    cd: &'a [u8],
    cd_offset: u64,
    count: u64,
    shift: u64,
    mut f: impl FnMut(Entry<'a>, usize),
) -> Result<()> {
    // Every record takes at least 46 bytes: a count the data cannot hold fails before anything
    // is visited.
    if count > (cd.len() / CENTRAL_HEADER_LEN) as u64 {
        return Err(ZipError::Truncated("central directory"));
    }
    let mut at = 0;
    for _ in 0..count {
        let (entry, len) = Entry::parse(&cd[at..], cd_offset + at as u64, shift)?;
        f(entry, at);
        at += len;
    }
    Ok(())
}

/// The order the reader indexes entries in: by start disk and local header offset. Fails when
/// two entries share both.
pub(crate) fn index_order(entries: &[Entry<'_>]) -> Result<Vec<usize>> {
    let key = |e: &Entry<'_>| (e.disk_start, e.local_header_offset);
    let mut order: Vec<usize> = (0..entries.len()).collect();
    order.sort_by_key(|&i| key(&entries[i]));
    if order
        .windows(2)
        .any(|w| key(&entries[w[0]]) == key(&entries[w[1]]))
    {
        return Err(ZipError::Corrupt("two entries share a local header"));
    }
    Ok(order)
}

/// A ZIP archive held in memory. Parsing reads only the central directory; member data is read
/// on demand and never copied unless it must be decompressed.
#[derive(Clone, Debug)]
pub struct ZipArchive<'a> {
    data: &'a [u8],
    entries: Vec<Entry<'a>>,
    comment: &'a [u8],
    names: OnceLock<HashMap<&'a [u8], usize>>,
}

impl<'a> ZipArchive<'a> {
    /// Parse the archive in `data` (see the module docs).
    ///
    /// # Errors
    ///
    /// [`ZipError::NotZip`], [`ZipError::Truncated`], [`ZipError::BadSignature`],
    /// [`ZipError::Unsupported`] for a multi-volume archive, or [`ZipError::Corrupt`].
    pub fn new(data: &'a [u8]) -> Result<Self> {
        let len = data.len() as u64;
        let dir = find_directory(len, &mut |at, buf: &mut [u8]| {
            let at = usize::try_from(at).map_err(|_| ZipError::Truncated("archive"))?;
            let src = data
                .get(at..)
                .and_then(|s| s.get(..buf.len()))
                .ok_or(ZipError::Truncated("archive"))?;
            buf.copy_from_slice(src);
            Ok(())
        })?;
        let cd = data
            .get(dir.offset as usize..)
            .ok_or(ZipError::Truncated("central directory"))?;
        let mut found = Vec::new();
        walk_central_directory(cd, dir.offset, dir.entries, dir.shift, |e, _| found.push(e))?;
        let entries = index_order(&found)?.into_iter().map(|i| found[i]).collect();
        let (comment_at, comment_len) = dir.comment;
        Ok(Self {
            data,
            entries,
            comment: &data[comment_at as usize..comment_at as usize + comment_len],
            names: OnceLock::new(),
        })
    }

    /// The whole archive.
    #[must_use]
    pub const fn data(&self) -> &'a [u8] {
        self.data
    }

    /// The archive comment.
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

    /// The entries in index order: by start disk and local header offset.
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

    /// The position of the entry's data, after checking its local header.
    fn data_start(&self, entry: &Entry<'_>) -> Result<usize> {
        let truncated = || ZipError::Truncated("local header");
        let at = usize::try_from(entry.local_header_offset()).map_err(|_| truncated())?;
        let fixed = self
            .data
            .get(at..)
            .and_then(|s| s.get(..LOCAL_HEADER_LEN))
            .ok_or_else(truncated)?;
        let name_len = usize::from(u16_at(fixed, 26));
        let extra_len = usize::from(u16_at(fixed, 28));
        let extra_start = at + LOCAL_HEADER_LEN + name_len;
        let extra = self
            .data
            .get(extra_start..)
            .and_then(|s| s.get(..extra_len))
            .ok_or_else(truncated)?;
        entry.check_local_header(fixed, extra)?;
        Ok(extra_start + extra_len)
    }

    /// The entry's readable stored bytes (see the module docs), borrowed from the archive,
    /// after checking its local header.
    ///
    /// # Errors
    ///
    /// [`ZipError::BadSignature`], [`ZipError::Truncated`], [`ZipError::Corrupt`] or
    /// [`ZipError::Inconsistent`] for a local header that fails its checks.
    pub fn raw_data(&self, entry: &Entry<'_>) -> Result<&'a [u8]> {
        let start = self.data_start(entry)?;
        let len = entry.readable_len(start as u64, self.data.len() as u64);
        Ok(&self.data[start..start + len as usize])
    }

    /// A streaming reader of the entry's uncompressed data. It checks the size and CRC-32 when
    /// it reaches the end and reports a mismatch as an [`io::ErrorKind::InvalidData`] error.
    ///
    /// # Errors
    ///
    /// As [`Self::raw_data`], then [`ZipError::UnsupportedMethod`] and
    /// [`ZipError::Encrypted`].
    pub fn reader(&self, entry: &Entry<'_>) -> Result<EntryReader<&'a [u8]>> {
        let start = self.data_start(entry)?;
        let method = entry.decodable_method()?;
        let len = entry.readable_len(start as u64, self.data.len() as u64);
        Ok(EntryReader::new(
            &self.data[start..start + len as usize],
            method,
            entry,
        ))
    }

    /// The entry's uncompressed data, checked against the recorded size and CRC-32. Stored
    /// entries are borrowed from the archive; the others are decompressed into a new buffer.
    ///
    /// # Errors
    ///
    /// As [`Self::reader`], plus [`ZipError::Corrupt`], [`ZipError::SizeMismatch`] and
    /// [`ZipError::CrcMismatch`].
    pub fn read(&self, entry: &Entry<'_>) -> Result<Cow<'a, [u8]>> {
        let start = self.data_start(entry)?;
        let method = entry.decodable_method()?;
        let len = entry.readable_len(start as u64, self.data.len() as u64);
        let raw = &self.data[start..start + len as usize];
        if method == Method::Stored {
            check_stored(entry, raw)?;
            check_crc(entry, raw)?;
            return Ok(Cow::Borrowed(raw));
        }
        let mut out = Vec::new();
        decode_member(
            method,
            raw,
            entry.compressed_size(),
            entry.size(),
            None,
            &mut out,
        )?;
        check_crc(entry, &out)?;
        Ok(Cow::Owned(out))
    }

    /// Append the entry's uncompressed data to `out`, reusing `inflater` for a Deflate member,
    /// and check its size and CRC-32. On error `out` is left as it was.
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
        let data_start = self.data_start(entry)?;
        let method = entry.decodable_method()?;
        let len = entry.readable_len(data_start as u64, self.data.len() as u64);
        let raw = &self.data[data_start..data_start + len as usize];
        let start = out.len();
        if method == Method::Stored {
            check_stored(entry, raw)?;
            out.extend_from_slice(raw);
        } else {
            decode_member(
                method,
                raw,
                entry.compressed_size(),
                entry.size(),
                Some(inflater),
                out,
            )?;
        }
        check_crc(entry, &out[start..])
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

/// A Stored member's readable data must be exactly its compressed size, which must equal its
/// uncompressed size.
fn check_stored(entry: &Entry<'_>, raw: &[u8]) -> Result<()> {
    if entry.compressed_size() != entry.size() {
        return Err(ZipError::SizeMismatch {
            expected: entry.size(),
            actual: entry.compressed_size(),
        });
    }
    if (raw.len() as u64) < entry.compressed_size() {
        return Err(ZipError::Truncated("entry data"));
    }
    Ok(())
}

fn check_crc(entry: &Entry<'_>, data: &[u8]) -> Result<()> {
    if !entry.checks_crc() {
        return Ok(());
    }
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

/// A streaming reader of one entry's uncompressed data.
///
/// `R` yields the entry's readable stored bytes. At end of data the reader checks the size and
/// CRC-32 recorded in the central directory and fails with [`io::ErrorKind::InvalidData`] (the
/// inner error is a [`ZipError`]) on a mismatch.
#[derive(Debug)]
pub struct EntryReader<R: BufRead> {
    source: Source<R>,
    hasher: crc32fast::Hasher,
    expected_crc: Option<u32>,
    expected_size: u64,
    produced: u64,
    verified: bool,
}

impl<R: BufRead> EntryReader<R> {
    pub(crate) fn new(raw: R, method: Method, entry: &Entry<'_>) -> Self {
        Self {
            source: Source::new(raw, method, entry.compressed_size(), entry.size()),
            hasher: crc32fast::Hasher::new(),
            expected_crc: entry.checks_crc().then_some(entry.crc32()),
            expected_size: entry.size(),
            produced: 0,
            verified: false,
        }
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
        if let Some(expected) = self.expected_crc {
            let actual = self.hasher.clone().finalize();
            if actual != expected {
                return Err(ZipError::CrcMismatch { expected, actual }.into());
            }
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
        let n = self.source.read(buf)?;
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
