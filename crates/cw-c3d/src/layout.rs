//! Byte-level codecs for the container's records: the fixed header, chunk references and
//! commit records.
//!
//! Every decode is bounds-checked against the whole file image: offsets and lengths inside a
//! commit record are hints, the bytes actually present are the bound. All integers are
//! little-endian. Every commit record starts with [`crate::COMMIT_MAGIC`] and is closed by a
//! BLAKE3 hash of its own bytes, which makes records independently discoverable: a reader
//! whose header hint is torn can scan the arena for the last commit whose hash verifies
//! (see [`open_chain`]).

use std::collections::{BTreeMap, HashSet};

use crate::error::{Error, Result};
use crate::{
    ARENA_START, COMMIT_FLAG_COMPACTED, COMMIT_FLAG_RESTORED, COMMIT_MAGIC, FLAG_STORED,
    FORMAT_VERSION, HEADER_SIZE, MAGIC, MAX_BLOB_REFS, MAX_COMMIT_DEPTH, MAX_MESSAGE_LEN,
    MAX_REFS_PER_SECTION, MAX_SECTION_ID_LEN, MAX_SECTIONS, MAX_TOOL_LEN,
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
#[derive(Clone, Debug, PartialEq, Eq, PartialOrd, Ord)]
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

/// Decode and check the fixed header at the start of `data`, including the range of the
/// latest-commit hint.
///
/// # Errors
///
/// [`Error::InvalidMagic`], [`Error::UnsupportedVersion`], [`Error::BadHeader`],
/// [`Error::BadFlags`] or [`Error::Truncated`] for a structurally wrong header;
/// [`Error::OffsetOutOfRange`] when the hint points past the end of `data`. A caller that
/// wants to recover from a torn hint uses [`parse_header_core`] plus [`open_chain`].
pub fn parse_header(data: &[u8]) -> Result<Header> {
    let header = parse_header_core(data)?;
    if header.latest_commit != 0 && header.latest_commit >= data.len() as u64 {
        return Err(Error::OffsetOutOfRange {
            what: "latest-commit offset",
            offset: header.latest_commit,
            span: 1,
            file_len: data.len() as u64,
        });
    }
    Ok(header)
}

/// Decode and check the fixed header, leaving the hint's range to the caller: the hint may
/// be torn, and [`open_chain`] recovers the head from the arena scan instead.
///
/// # Errors
///
/// As [`parse_header`], minus the hint range check.
pub(crate) fn parse_header_core(data: &[u8]) -> Result<Header> {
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
    if latest_commit != 0 && latest_commit < ARENA_START {
        return Err(Error::BadHeader("latest-commit offset before the arena"));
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

/// The error marker for "the arena holds no commit record": callers distinguish a fresh
/// file from a damaged one by this exact message.
pub(crate) const NO_COMMITS: &str = "no commit record found";

/// Decode and hash-verify the commit record at `offset`. Returns the record and the offset
/// just past it.
///
/// # Errors
///
/// [`Error::Truncated`] if the record does not fit, [`Error::BadHash`] if the trailing hash
/// does not verify, [`Error::Corrupt`] for a missing record magic or a zero save counter,
/// [`Error::BadHeader`]/[`Error::BadFlags`] for unknown flags, [`Error::TooMany`] for counts
/// past their bounds or past what the remaining bytes can hold, [`Error::OffsetOutOfRange`]
/// for a record inside the header or chunk references outside the file image.
pub fn parse_commit(data: &[u8], offset: u64) -> Result<(Commit, u64)> {
    let file_len = data.len() as u64;
    if offset < ARENA_START || offset >= file_len {
        return Err(Error::OffsetOutOfRange {
            what: "commit record",
            offset,
            span: 1,
            file_len,
        });
    }
    let mut r = Reader::at(data, offset as usize);
    if r.bytes(COMMIT_MAGIC.len(), "commit magic")? != COMMIT_MAGIC {
        return Err(Error::Corrupt("commit record magic"));
    }
    let parent = r.u64("parent offset")?;
    let seq = r.u64("save counter")?;
    if seq == 0 {
        return Err(Error::Corrupt("commit save counter is zero"));
    }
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
    // Every count is bounded twice: by the format's absolute bound and by what the bytes
    // still in the record can hold, so a forged count never reserves a vector larger than
    // the record itself can justify (each entry costs at least its fixed prefix).
    let room = |pos: usize, entry_min: u64| (file_len - pos as u64) / entry_min;
    let section_count = r.u32("section count")?;
    if section_count > MAX_SECTIONS {
        return Err(Error::TooMany {
            what: "sections",
            found: u64::from(section_count),
            max: u64::from(MAX_SECTIONS),
        });
    }
    if u64::from(section_count) > room(r.pos, 6) {
        return Err(Error::TooMany {
            what: "sections",
            found: u64::from(section_count),
            max: room(r.pos, 6),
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
        if u64::from(ref_count) > room(r.pos, 57) {
            return Err(Error::TooMany {
                what: "chunk references",
                found: u64::from(ref_count),
                max: room(r.pos, 57),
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
    if u64::from(blob_ref_count) > room(r.pos, 2) {
        return Err(Error::TooMany {
            what: "blob references",
            found: u64::from(blob_ref_count),
            max: room(r.pos, 2),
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

/// Encode a commit record: magic, body, then the BLAKE3 hash of everything before it.
/// Returns the record and its digest, so a writer never hashes the record twice.
///
/// The record is validated against the same limits the reader enforces (section, reference
/// and blob-reference counts, name lengths, flags and a non-zero save counter), so the
/// writer cannot produce a record its own reader would reject.
///
/// # Errors
///
/// [`Error::BadName`] for an over-long tool stamp, message, section id or blob id;
/// [`Error::TooMany`] for counts past [`crate::MAX_SECTIONS`], [`crate::MAX_REFS_PER_SECTION`]
/// or [`crate::MAX_BLOB_REFS`]; [`Error::BadFlags`] for unknown commit flags;
/// [`Error::Corrupt`] for a zero save counter.
pub fn encode_commit(commit: &Commit) -> Result<(Vec<u8>, [u8; 32])> {
    if commit.seq == 0 {
        return Err(Error::Corrupt("commit save counter is zero"));
    }
    if commit.tool.len() > MAX_TOOL_LEN {
        return Err(Error::BadName("tool stamp too long"));
    }
    if commit.message.len() > MAX_MESSAGE_LEN {
        return Err(Error::BadName("save message too long"));
    }
    if commit.flags & !(COMMIT_FLAG_COMPACTED | COMMIT_FLAG_RESTORED) != 0 {
        return Err(Error::BadFlags {
            what: "commit",
            flags: u64::from(commit.flags),
        });
    }
    if commit.sections.len() > MAX_SECTIONS as usize {
        return Err(Error::TooMany {
            what: "sections",
            found: commit.sections.len() as u64,
            max: u64::from(MAX_SECTIONS),
        });
    }
    for (id, section) in &commit.sections {
        if id.len() > MAX_SECTION_ID_LEN {
            return Err(Error::BadName("section id too long"));
        }
        if section.refs.len() > MAX_REFS_PER_SECTION as usize {
            return Err(Error::TooMany {
                what: "chunk references",
                found: section.refs.len() as u64,
                max: u64::from(MAX_REFS_PER_SECTION),
            });
        }
    }
    if commit.blob_refs.len() > MAX_BLOB_REFS as usize {
        return Err(Error::TooMany {
            what: "blob references",
            found: commit.blob_refs.len() as u64,
            max: u64::from(MAX_BLOB_REFS),
        });
    }
    for id in &commit.blob_refs {
        if id.len() > MAX_SECTION_ID_LEN {
            return Err(Error::BadName("blob reference id too long"));
        }
    }
    let mut out = Vec::new();
    out.extend_from_slice(&COMMIT_MAGIC);
    out.extend_from_slice(&commit.parent.to_le_bytes());
    out.extend_from_slice(&commit.seq.to_le_bytes());
    out.extend_from_slice(&commit.wall_ms.to_le_bytes());
    out.push(commit.tool.len() as u8);
    out.extend_from_slice(commit.tool.as_bytes());
    out.extend_from_slice(&(commit.message.len() as u32).to_le_bytes());
    out.extend_from_slice(commit.message.as_bytes());
    out.extend_from_slice(&commit.flags.to_le_bytes());
    out.extend_from_slice(&(commit.sections.len() as u32).to_le_bytes());
    for (id, section) in &commit.sections {
        out.extend_from_slice(&(id.len() as u16).to_le_bytes());
        out.extend_from_slice(id.as_bytes());
        out.extend_from_slice(&(section.refs.len() as u32).to_le_bytes());
        for r in &section.refs {
            write_chunk_ref(&mut out, r);
        }
    }
    out.extend_from_slice(&(commit.blob_refs.len() as u32).to_le_bytes());
    for id in &commit.blob_refs {
        out.extend_from_slice(&(id.len() as u16).to_le_bytes());
        out.extend_from_slice(id.as_bytes());
    }
    let digest = *blake3::hash(&out).as_bytes();
    out.extend_from_slice(&digest);
    Ok((out, digest))
}

/// Walk the parent chain from `head` toward the root, decoding each record exactly once.
/// Returns the commits oldest first, with ordinals assigned.
///
/// Catches cycles and chains longer than [`crate::MAX_COMMIT_DEPTH`], and validates the
/// append-order invariants a torn or forged file can violate: a parent must start inside the
/// arena and end before its child begins; the save counter must strictly increase from the
/// root to the head; and every chunk reference must end before the record that owns it
/// (chunks never live inside commit metadata).
///
/// # Errors
///
/// [`Error::Corrupt`] for a cycle or a non-monotonic save counter, [`Error::TooMany`] past
/// [`crate::MAX_COMMIT_DEPTH`], plus the errors of [`parse_commit`].
pub fn chain(data: &[u8], head: u64) -> Result<Vec<Commit>> {
    let mut commits = Vec::new();
    let mut seen = HashSet::new();
    let mut cur = head;
    loop {
        if !seen.insert(cur) {
            return Err(Error::Corrupt("commit chain cycle"));
        }
        let (commit, _) = parse_commit(data, cur)?;
        let next_parent = commit.parent;
        commits.push(commit);
        if commits.len() > MAX_COMMIT_DEPTH {
            return Err(Error::TooMany {
                what: "commit depth",
                found: commits.len() as u64,
                max: MAX_COMMIT_DEPTH as u64,
            });
        }
        if next_parent == 0 {
            break;
        }
        cur = next_parent;
    }
    commits.reverse();
    for (i, commit) in commits.iter().enumerate() {
        for section in commit.sections.values() {
            for r in &section.refs {
                if r.offset
                    .checked_add(r.comp_len)
                    .is_none_or(|end| end > commit.offset)
                {
                    return Err(Error::OffsetOutOfRange {
                        what: "chunk beyond the commit's arena extent",
                        offset: r.offset,
                        span: r.comp_len,
                        file_len: commit.offset,
                    });
                }
            }
        }
        if let Some(prev) = i.checked_sub(1).map(|j| &commits[j]) {
            if prev.end > commit.offset {
                return Err(Error::BadHeader("commit parent extends past its child"));
            }
            if prev.seq >= commit.seq {
                return Err(Error::Corrupt("commit save counter is not monotonic"));
            }
        }
    }
    for (i, commit) in commits.iter_mut().enumerate() {
        commit.ordinal = i + 1;
    }
    Ok(commits)
}

/// Walk the parent chain from `head` toward the root; returns record offsets, oldest first.
///
/// # Errors
///
/// As [`chain`].
pub fn chain_offsets(data: &[u8], head: u64) -> Result<Vec<u64>> {
    Ok(chain(data, head)?.into_iter().map(|c| c.offset).collect())
}

/// Resolve the file's head commit, recovering a torn or stale hint.
///
/// The hint is tried first: when it points at a record whose whole chain verifies, it is
/// the head and the scan is skipped. Otherwise the arena is scanned for
/// [`crate::COMMIT_MAGIC`]-framed records; the newest candidate whose whole chain verifies
/// (hash, bounds, append order) wins. Returns the head's offset and the full chain,
/// oldest first.
///
/// # Errors
///
/// The error of the hint's chain walk when the scan finds nothing better (a corrupt record
/// surfaces as its hash error); [`Error::BadHeader`] when no commit record exists.
pub fn open_chain(data: &[u8], hint: u64) -> Result<(u64, Vec<Commit>)> {
    let mut hint_err = None;
    if hint != 0 {
        match chain(data, hint) {
            Ok(commits) => return Ok((hint, commits)),
            Err(e) => hint_err = Some(e),
        }
    }
    let mut verified = Vec::new();
    let mut pos = ARENA_START as usize;
    while pos < data.len() {
        let Some(rel) = data[pos..]
            .windows(COMMIT_MAGIC.len())
            .position(|w| w == COMMIT_MAGIC)
        else {
            break;
        };
        pos += rel;
        if parse_commit(data, pos as u64).is_ok() {
            verified.push(pos as u64);
        }
        pos += COMMIT_MAGIC.len();
    }
    verified.sort_unstable();
    let mut last_err = None;
    for off in verified.into_iter().rev() {
        match chain(data, off) {
            Ok(commits) => return Ok((off, commits)),
            Err(e) => last_err = Some(e),
        }
    }
    Err(last_err
        .or(hint_err)
        .unwrap_or(Error::BadHeader(NO_COMMITS)))
}
