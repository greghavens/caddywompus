//! Byte-level codecs for the container's records: the fixed header, chunk references and
//! commit records.
//!
//! Every decode is bounds-checked against the whole file image: offsets and lengths inside a
//! commit record are hints, the bytes actually present are the bound (design §8). All integers
//! are little-endian.

use std::collections::{BTreeMap, HashSet};

use crate::error::{Error, Result};
use crate::{
    ARENA_START, COMMIT_FLAG_COMPACTED, COMMIT_FLAG_RESTORED, FLAG_STORED, FORMAT_VERSION,
    HEADER_SIZE, MAGIC, MAX_BLOB_REFS, MAX_COMMIT_DEPTH, MAX_MESSAGE_LEN, MAX_REFS_PER_SECTION,
    MAX_SECTION_ID_LEN, MAX_SECTIONS,
};

/// The fixed 256-byte header.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Header {
    /// Format version; always [`crate::FORMAT_VERSION`] in files this crate writes.
    pub format_version: u32,
    /// Size of the header block; always [`crate::HEADER_SIZE`].
    pub header_size: u32,
    /// Offset at which the chunk arena starts; always [`crate::ARENA_START`] in v1.
    pub arena_start: u64,
    /// Offset of the latest verified commit record; 0 while the file holds no commits yet.
    pub latest_commit: u64,
    /// Commit count at the last save. Informational only: history is derived by walking the
    /// commit chain, so a stale value (a crash between the append and the header update) is
    /// harmless.
    pub commit_count: u32,
    /// Header flags; always 0 in v1.
    pub flags: u32,
}

/// One chunk's reference in a commit record: content hash plus where and how the compressed
/// bytes live in the arena.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ChunkRef {
    /// BLAKE3 hash of the uncompressed content (the dedup key and the integrity check).
    pub hash: [u8; 32],
    /// Offset of the compressed bytes in the file.
    pub offset: u64,
    /// Length of the compressed bytes in the arena.
    pub comp_len: u64,
    /// Length of the content after decompression.
    pub uncomp_len: u64,
    /// Chunk flags; bit 0 ([`crate::FLAG_STORED`]) marks a stored (uncompressed) chunk.
    pub flags: u8,
}

/// One section of a commit: the ordered list of chunks that make up its content.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Section {
    /// Chunk references in content order.
    pub refs: Vec<ChunkRef>,
}

/// One complete logical version: a decoded, hash-verified commit record.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Commit {
    /// 1-based position in the file's history, oldest first. `0` until an enumeration assigns
    /// it (decoding a record alone does not know its position).
    pub ordinal: usize,
    /// Offset of the record in the file.
    pub offset: u64,
    /// Offset just past the record's trailing hash.
    pub end: u64,
    /// BLAKE3 over the record's own bytes (everything before the trailing hash).
    pub hash: [u8; 32],
    /// Offset of the parent commit's record; 0 for the first commit of a history.
    pub parent: u64,
    /// Monotonic save counter; 1 for the first commit of a history.
    pub seq: u64,
    /// Wall time of the save in milliseconds since the Unix epoch.
    pub wall_ms: u64,
    /// Tool and build stamp of the saving process.
    pub tool: String,
    /// Free-text save message.
    pub message: String,
    /// Commit flags ([`crate::COMMIT_FLAG_COMPACTED`], [`crate::COMMIT_FLAG_RESTORED`]).
    pub flags: u32,
    /// The sections of this version, keyed by section id (sorted).
    pub sections: BTreeMap<String, Section>,
    /// Ids of the `blob/*` sections the commit's `segment/*/records` sections reference.
    pub blob_refs: Vec<String>,
}

/// A cursor over the file image with checked little-endian reads.
struct Reader<'a> {
    data: &'a [u8],
    pos: usize,
}

impl<'a> Reader<'a> {
    fn at(data: &'a [u8], pos: usize) -> Self {
        Self { data, pos }
    }

    fn bytes(&mut self, n: usize, what: &'static str) -> Result<&'a [u8]> {
        let end = self.pos.checked_add(n).ok_or(Error::Truncated(what))?;
        if end > self.data.len() {
            return Err(Error::Truncated(what));
        }
        let s = &self.data[self.pos..end];
        self.pos = end;
        Ok(s)
    }

    fn u8(&mut self, what: &'static str) -> Result<u8> {
        Ok(self.bytes(1, what)?[0])
    }

    fn u16(&mut self, what: &'static str) -> Result<u16> {
        let s = self.bytes(2, what)?;
        Ok(u16::from_le_bytes([s[0], s[1]]))
    }

    fn u32(&mut self, what: &'static str) -> Result<u32> {
        let s = self.bytes(4, what)?;
        Ok(u32::from_le_bytes([s[0], s[1], s[2], s[3]]))
    }

    fn u64(&mut self, what: &'static str) -> Result<u64> {
        let s = self.bytes(8, what)?;
        let mut a = [0u8; 8];
        a.copy_from_slice(s);
        Ok(u64::from_le_bytes(a))
    }
}

fn put_u32(out: &mut [u8], v: u32) {
    out[..4].copy_from_slice(&v.to_le_bytes());
}

fn put_u64(out: &mut [u8], v: u64) {
    out[..8].copy_from_slice(&v.to_le_bytes());
}

fn utf8(s: &[u8], what: &'static str) -> Result<String> {
    String::from_utf8(s.to_vec()).map_err(|_| Error::Corrupt(what))
}

/// Decode and check the fixed header at the start of `data`.
pub fn parse_header(data: &[u8]) -> Result<Header> {
    if data.len() < HEADER_SIZE {
        return Err(Error::Truncated("header"));
    }
    if data[..MAGIC.len()] != MAGIC {
        return Err(Error::InvalidMagic);
    }
    let mut r = Reader::at(data, MAGIC.len());
    let format_version = r.u32("format version")?;
    let header_size = r.u32("header size")?;
    let arena_start = r.u64("arena start")?;
    let latest_commit = r.u64("latest-commit offset")?;
    let commit_count = r.u32("commit count")?;
    let flags = r.u32("header flags")?;
    if format_version != FORMAT_VERSION {
        return Err(Error::UnsupportedVersion {
            found: format_version,
        });
    }
    if header_size != HEADER_SIZE as u32 {
        return Err(Error::BadHeader("header size"));
    }
    if arena_start != ARENA_START {
        return Err(Error::BadHeader("arena start"));
    }
    if flags != 0 {
        return Err(Error::BadFlags {
            what: "header",
            flags: u64::from(flags),
        });
    }
    if latest_commit != 0 {
        if latest_commit < ARENA_START {
            return Err(Error::BadHeader("latest-commit offset before the arena"));
        }
        if latest_commit >= data.len() as u64 {
            return Err(Error::OffsetOutOfRange {
                what: "latest-commit offset",
                offset: latest_commit,
                span: 1,
                file_len: data.len() as u64,
            });
        }
    }
    Ok(Header {
        format_version,
        header_size,
        arena_start,
        latest_commit,
        commit_count,
        flags,
    })
}

/// Encode `header` into `out` (at least [`crate::HEADER_SIZE`] bytes); the reserved region is
/// zeroed.
pub fn encode_header(header: &Header, out: &mut [u8]) {
    out[..MAGIC.len()].copy_from_slice(&MAGIC);
    let mut i = MAGIC.len();
    put_u32(&mut out[i..], header.format_version);
    i += 4;
    put_u32(&mut out[i..], header.header_size);
    i += 4;
    put_u64(&mut out[i..], header.arena_start);
    i += 8;
    put_u64(&mut out[i..], header.latest_commit);
    i += 8;
    put_u32(&mut out[i..], header.commit_count);
    i += 4;
    put_u32(&mut out[i..], header.flags);
    i += 4;
    out[i..HEADER_SIZE].fill(0);
}

/// Encode one chunk reference.
fn write_chunk_ref(out: &mut Vec<u8>, r: &ChunkRef) {
    out.extend_from_slice(&r.hash);
    out.extend_from_slice(&r.offset.to_le_bytes());
    out.extend_from_slice(&r.comp_len.to_le_bytes());
    out.extend_from_slice(&r.uncomp_len.to_le_bytes());
    out.push(r.flags);
}

/// Decode one chunk reference, checking it against the file image (`file_len` bytes).
fn read_chunk_ref(r: &mut Reader<'_>, file_len: u64) -> Result<ChunkRef> {
    let mut hash = [0u8; 32];
    hash.copy_from_slice(r.bytes(32, "chunk reference")?);
    let offset = r.u64("chunk offset")?;
    let comp_len = r.u64("compressed length")?;
    let uncomp_len = r.u64("uncompressed length")?;
    let flags = r.u8("chunk flags")?;
    if flags & !FLAG_STORED != 0 {
        return Err(Error::BadFlags {
            what: "chunk",
            flags: u64::from(flags),
        });
    }
    if flags & FLAG_STORED != 0 && comp_len != uncomp_len {
        return Err(Error::Corrupt("stored chunk lengths disagree"));
    }
    if offset < ARENA_START {
        return Err(Error::OffsetOutOfRange {
            what: "chunk offset",
            offset,
            span: comp_len,
            file_len,
        });
    }
    if offset
        .checked_add(comp_len)
        .is_none_or(|end| end > file_len)
    {
        return Err(Error::OffsetOutOfRange {
            what: "chunk",
            offset,
            span: comp_len,
            file_len,
        });
    }
    if uncomp_len > crate::inflate_bound(usize::try_from(comp_len).unwrap_or(usize::MAX)) as u64 {
        return Err(Error::Corrupt(
            "declared size exceeds the decompression bound",
        ));
    }
    Ok(ChunkRef {
        hash,
        offset,
        comp_len,
        uncomp_len,
        flags,
    })
}

/// Decode and hash-verify the commit record at `offset`. Returns the record and the offset
/// just past it.
pub fn parse_commit(data: &[u8], offset: u64) -> Result<(Commit, u64)> {
    let file_len = data.len() as u64;
    if offset >= file_len {
        return Err(Error::OffsetOutOfRange {
            what: "commit record",
            offset,
            span: 1,
            file_len,
        });
    }
    let mut r = Reader::at(data, offset as usize);
    let parent = r.u64("parent offset")?;
    let seq = r.u64("save counter")?;
    let wall_ms = r.u64("wall time")?;
    let tool_len = usize::from(r.u8("tool stamp length")?);
    let tool = utf8(r.bytes(tool_len, "tool stamp")?, "tool stamp is not UTF-8")?;
    let msg_len = usize::try_from(r.u32("message length")?).unwrap_or(usize::MAX);
    if msg_len > MAX_MESSAGE_LEN {
        return Err(Error::TooMany {
            what: "save message",
            found: msg_len as u64,
            max: MAX_MESSAGE_LEN as u64,
        });
    }
    let message = utf8(
        r.bytes(msg_len, "save message")?,
        "save message is not UTF-8",
    )?;
    let flags = r.u32("commit flags")?;
    if flags & !(COMMIT_FLAG_COMPACTED | COMMIT_FLAG_RESTORED) != 0 {
        return Err(Error::BadFlags {
            what: "commit",
            flags: u64::from(flags),
        });
    }
    let section_count = r.u32("section count")?;
    if section_count > MAX_SECTIONS {
        return Err(Error::TooMany {
            what: "sections",
            found: u64::from(section_count),
            max: u64::from(MAX_SECTIONS),
        });
    }
    let mut sections = BTreeMap::new();
    for _ in 0..section_count {
        let id_len = usize::from(r.u16("section id length")?);
        if id_len > MAX_SECTION_ID_LEN {
            return Err(Error::TooMany {
                what: "section id",
                found: id_len as u64,
                max: MAX_SECTION_ID_LEN as u64,
            });
        }
        let id = utf8(r.bytes(id_len, "section id")?, "section id is not UTF-8")?;
        if sections.contains_key(&id) {
            return Err(Error::DuplicateSection(id));
        }
        let ref_count = r.u32("chunk count")?;
        if ref_count > MAX_REFS_PER_SECTION {
            return Err(Error::TooMany {
                what: "chunk references",
                found: u64::from(ref_count),
                max: u64::from(MAX_REFS_PER_SECTION),
            });
        }
        let mut refs = Vec::with_capacity(ref_count.min(4096) as usize);
        for _ in 0..ref_count {
            refs.push(read_chunk_ref(&mut r, file_len)?);
        }
        sections.insert(id, Section { refs });
    }
    let blob_ref_count = r.u32("blob reference count")?;
    if blob_ref_count > MAX_BLOB_REFS {
        return Err(Error::TooMany {
            what: "blob references",
            found: u64::from(blob_ref_count),
            max: u64::from(MAX_BLOB_REFS),
        });
    }
    let mut blob_refs = Vec::with_capacity(blob_ref_count.min(4096) as usize);
    for _ in 0..blob_ref_count {
        let id_len = usize::from(r.u16("blob reference id length")?);
        if id_len > MAX_SECTION_ID_LEN {
            return Err(Error::TooMany {
                what: "blob reference id",
                found: id_len as u64,
                max: MAX_SECTION_ID_LEN as u64,
            });
        }
        let id = utf8(
            r.bytes(id_len, "blob reference id")?,
            "blob reference id is not UTF-8",
        )?;
        blob_refs.push(id);
    }
    let hash_at = r.pos;
    let mut hash = [0u8; 32];
    hash.copy_from_slice(r.bytes(32, "commit hash")?);
    if blake3::hash(&data[offset as usize..hash_at]).as_bytes() != &hash {
        return Err(Error::BadHash("commit record"));
    }
    Ok((
        Commit {
            ordinal: 0,
            offset,
            end: r.pos as u64,
            hash,
            parent,
            seq,
            wall_ms,
            tool,
            message,
            flags,
            sections,
            blob_refs,
        },
        r.pos as u64,
    ))
}

/// Encode a commit record, closing it with the BLAKE3 hash of its own bytes.
///
/// Length prefixes that cannot hold a field are truncated consistently with their bytes, so a
/// misconfigured caller still produces a well-aligned (if lossy) record; this crate's writer
/// keeps every field within the format's bounds.
pub fn encode_commit(commit: &Commit) -> Vec<u8> {
    let mut out = Vec::new();
    out.extend_from_slice(&commit.parent.to_le_bytes());
    out.extend_from_slice(&commit.seq.to_le_bytes());
    out.extend_from_slice(&commit.wall_ms.to_le_bytes());
    let tool_len = commit.tool.len().min(u8::MAX as usize);
    out.push(tool_len as u8);
    out.extend_from_slice(&commit.tool.as_bytes()[..tool_len]);
    let msg_len = commit.message.len().min(u32::MAX as usize);
    out.extend_from_slice(&(msg_len as u32).to_le_bytes());
    out.extend_from_slice(&commit.message.as_bytes()[..msg_len]);
    out.extend_from_slice(&commit.flags.to_le_bytes());
    out.extend_from_slice(&(commit.sections.len() as u32).to_le_bytes());
    for (id, section) in &commit.sections {
        let id_len = id.len().min(u16::MAX as usize);
        out.extend_from_slice(&(id_len as u16).to_le_bytes());
        out.extend_from_slice(&id.as_bytes()[..id_len]);
        out.extend_from_slice(&(section.refs.len() as u32).to_le_bytes());
        for r in &section.refs {
            write_chunk_ref(&mut out, r);
        }
    }
    out.extend_from_slice(&(commit.blob_refs.len() as u32).to_le_bytes());
    for id in &commit.blob_refs {
        let id_len = id.len().min(u16::MAX as usize);
        out.extend_from_slice(&(id_len as u16).to_le_bytes());
        out.extend_from_slice(&id.as_bytes()[..id_len]);
    }
    out.extend_from_slice(blake3::hash(&out).as_bytes());
    out
}

/// Walk the parent chain from `head` toward the root; returns record offsets, oldest first.
///
/// Catches cycles and chains longer than [`crate::MAX_COMMIT_DEPTH`].
pub fn chain_offsets(data: &[u8], head: u64) -> Result<Vec<u64>> {
    let mut offsets = Vec::new();
    let mut seen = HashSet::new();
    let mut cur = head;
    loop {
        if !seen.insert(cur) {
            return Err(Error::Corrupt("commit chain cycle"));
        }
        let (commit, _) = parse_commit(data, cur)?;
        offsets.push(cur);
        if offsets.len() > MAX_COMMIT_DEPTH {
            return Err(Error::TooMany {
                what: "commit depth",
                found: offsets.len() as u64,
                max: MAX_COMMIT_DEPTH as u64,
            });
        }
        if commit.parent == 0 {
            break;
        }
        cur = commit.parent;
    }
    offsets.reverse();
    Ok(offsets)
}
