//! The container: a read-write handle over one `.c3d` file with append-only saves, in-file
//! history, non-destructive restore and explicit compaction — plus [`FileView`], a zero-copy
//! read path over a byte slice (typically an mmap) for readers.
//!
//! One writer per file is a caller convention in v1: design §9's advisory lock is not
//! implemented (see `UNCERTAIN.md`). Readers need no lock: commits are append-only and
//! hash-verified, so torn reads are detectable.

use std::collections::{BTreeMap, BTreeSet};
use std::fs::{self, OpenOptions};
use std::io::{Seek, SeekFrom, Write};
use std::path::{Path, PathBuf};
use std::time::{SystemTime, UNIX_EPOCH};

use crate::chunk;
use crate::error::{Error, Result};
use crate::layout::{self, ChunkRef, Commit, Header, Section};
use crate::{
    ARENA_START, COMMIT_FLAG_COMPACTED, COMMIT_FLAG_RESTORED, FORMAT_VERSION, HEADER_SIZE,
    MAX_MESSAGE_LEN, MAX_SECTION_ID_LEN,
};

/// The tool and build stamp written on every commit this crate appends.
pub const TOOL_STAMP: &str = concat!("cw-c3d/", env!("CARGO_PKG_VERSION"));

/// Wall time in milliseconds since the Unix epoch; 0 if the clock is before the epoch.
fn now_ms() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_millis().min(u64::MAX as u128) as u64)
        .unwrap_or(0)
}

fn validate_section_id(id: &str) -> Result<()> {
    if id.is_empty() || id.len() > MAX_SECTION_ID_LEN {
        return Err(Error::BadName("section id length"));
    }
    Ok(())
}

/// Where a chunk's compressed bytes live in the arena.
#[derive(Clone, Copy, Debug)]
struct ChunkLoc {
    offset: u64,
    comp_len: u64,
    flags: u8,
}

/// A section staged for the next commit.
#[derive(Debug)]
struct Staged {
    /// The uncompressed content; `None` until it is loaded from the head commit.
    data: Option<Vec<u8>>,
}

/// Read and verify one chunk from a file image.
fn read_chunk_from(data: &[u8], r: &ChunkRef) -> Result<Vec<u8>> {
    let end = r
        .offset
        .checked_add(r.comp_len)
        .and_then(|e| usize::try_from(e).ok())
        .unwrap_or(usize::MAX);
    if end > data.len() {
        return Err(Error::OffsetOutOfRange {
            what: "chunk",
            offset: r.offset,
            span: r.comp_len,
            file_len: data.len() as u64,
        });
    }
    chunk::decompress_chunk(
        &data[r.offset as usize..end],
        r.uncomp_len,
        r.flags,
        &r.hash,
    )
}

/// Read and verify the whole content of section `id` of `commit`.
fn read_section_from(data: &[u8], commit: &Commit, id: &str) -> Result<Vec<u8>> {
    let section = commit
        .sections
        .get(id)
        .ok_or_else(|| Error::NoSuchSection(id.to_string()))?;
    let mut out = Vec::new();
    for r in &section.refs {
        out.extend_from_slice(&read_chunk_from(data, r)?);
    }
    Ok(out)
}

/// A read-write handle over one `.c3d` file.
///
/// [`Container::open`] reads the header and walks the commit chain (verifying every record),
/// but chunk contents are loaded lazily: a save materialises every section it commits, and
/// unchanged sections are re-chunked to the same hashes, so dedup keeps them free.
#[derive(Debug)]
pub struct Container {
    path: PathBuf,
    bytes: Vec<u8>,
    index: BTreeMap<[u8; 32], ChunkLoc>,
    head: Option<Commit>,
    staged: BTreeMap<String, Staged>,
    staged_refs: BTreeSet<String>,
}

impl Container {
    /// Open the `.c3d` file at `path`, verifying the header and the whole commit chain.
    ///
    /// # Errors
    ///
    /// [`Error`] variants for an unreadable file and for any structural problem: bad magic,
    /// unsupported version, truncated records, hash mismatches, out-of-range offsets, unknown
    /// flags or counts past their bounds.
    pub fn open(path: impl AsRef<Path>) -> Result<Container> {
        let path = path.as_ref().to_path_buf();
        let bytes = fs::read(&path)?;
        let header = layout::parse_header(&bytes)?;
        let mut c = Container {
            path,
            bytes,
            index: BTreeMap::new(),
            head: None,
            staged: BTreeMap::new(),
            staged_refs: BTreeSet::new(),
        };
        if header.latest_commit != 0 {
            let offsets = layout::chain_offsets(&c.bytes, header.latest_commit)?;
            let mut commits = Vec::with_capacity(offsets.len());
            for (i, off) in offsets.iter().enumerate() {
                let (mut commit, _) = layout::parse_commit(&c.bytes, *off)?;
                commit.ordinal = i + 1;
                for section in commit.sections.values() {
                    for r in &section.refs {
                        // First occurrence in file order wins: the same content always
                        // compresses to the same bytes, so one location per hash is
                        // canonical.
                        c.index.entry(r.hash).or_insert(ChunkLoc {
                            offset: r.offset,
                            comp_len: r.comp_len,
                            flags: r.flags,
                        });
                    }
                }
                commits.push(commit);
            }
            if let Some(head) = commits.last() {
                for id in head.sections.keys() {
                    c.staged.insert(id.clone(), Staged { data: None });
                }
                c.staged_refs = head.blob_refs.iter().cloned().collect();
            }
            c.head = commits.pop();
        }
        Ok(c)
    }

    /// Create a new empty `.c3d` file at `path`: the header only, no commits yet.
    ///
    /// # Errors
    ///
    /// As [`Container::open`], plus any I/O error from writing the file.
    pub fn create(path: impl AsRef<Path>) -> Result<Container> {
        let path = path.as_ref().to_path_buf();
        let mut bytes = vec![0u8; HEADER_SIZE];
        layout::encode_header(
            &Header {
                format_version: FORMAT_VERSION,
                header_size: HEADER_SIZE as u32,
                arena_start: ARENA_START,
                latest_commit: 0,
                commit_count: 0,
                flags: 0,
            },
            &mut bytes,
        );
        fs::write(&path, &bytes)?;
        Container::open(&path)
    }

    /// The file's path.
    #[must_use]
    pub fn path(&self) -> &Path {
        &self.path
    }

    /// The file image currently held in memory; equal to the file on disk after a save.
    #[must_use]
    pub fn bytes(&self) -> &[u8] {
        &self.bytes
    }

    /// Length of the in-memory image.
    #[must_use]
    pub fn file_len(&self) -> u64 {
        self.bytes.len() as u64
    }

    /// The latest verified commit, or `None` while the file holds no commits.
    #[must_use]
    pub fn head(&self) -> Option<&Commit> {
        self.head.as_ref()
    }

    /// Stage the full content of section `id` for the next commit, replacing any previous
    /// staging.
    ///
    /// # Errors
    ///
    /// [`Error::BadName`] if the id is empty or longer than [`crate::MAX_SECTION_ID_LEN`].
    pub fn set_section(&mut self, id: &str, data: &[u8]) -> Result<()> {
        validate_section_id(id)?;
        self.staged.insert(
            id.to_string(),
            Staged {
                data: Some(data.to_vec()),
            },
        );
        Ok(())
    }

    /// Drop section `id` (and any blob reference to it) from the next commit. Its chunks stay
    /// in the arena until compaction.
    pub fn remove_section(&mut self, id: &str) {
        self.staged.remove(id);
        self.staged_refs.remove(id);
    }

    /// Declare that the commit's `segment/*/records` sections reference the blob section
    /// `id`. Every `blob/*` section of the next commit must be referenced, or the save is
    /// rejected (design §3); the mapping layer derives these from the record contents.
    ///
    /// # Errors
    ///
    /// [`Error::BadName`] if `id` is not a `blob/*` id or fails the id bounds.
    pub fn reference_blob(&mut self, id: &str) -> Result<()> {
        if !id.starts_with("blob/") {
            return Err(Error::BadName("reference_blob needs a blob/* section id"));
        }
        validate_section_id(id)?;
        self.staged_refs.insert(id.to_string());
        Ok(())
    }

    /// Commit the staged state: append the chunks whose content hash is new to the arena,
    /// append the commit record, update the header hint, and write it all to disk.
    ///
    /// A torn tail from an earlier failed save is truncated first. Sections that did not
    /// change are re-chunked to the same hashes, so dedup keeps them free.
    ///
    /// # Errors
    ///
    /// As [`Container::open`], plus [`Error::UnreferencedBlob`] for a `blob/*` section no
    /// records section references, and [`Error::BadName`] for a reference to a section that
    /// is not staged or is not a blob.
    pub fn save(&mut self, message: &str) -> Result<Commit> {
        self.save_inner(message, 0)
    }

    fn save_inner(&mut self, message: &str, flags: u32) -> Result<Commit> {
        if message.len() > MAX_MESSAGE_LEN {
            return Err(Error::BadName("save message too long"));
        }
        // Policy: every blob section must be referenced by the records sections.
        for id in self.staged.keys() {
            if id.starts_with("blob/") && !self.staged_refs.contains(id) {
                return Err(Error::UnreferencedBlob(id.clone()));
            }
        }
        for id in &self.staged_refs {
            if !id.starts_with("blob/") || !self.staged.contains_key(id) {
                return Err(Error::BadName(
                    "blob reference to a section that is not staged",
                ));
            }
        }
        // Materialise the lazy sections from the head commit.
        let head = self.head.clone();
        if let Some(head) = &head {
            for (id, st) in self.staged.iter_mut() {
                if st.data.is_none() {
                    st.data = Some(read_section_from(&self.bytes, head, id)?);
                }
            }
        }
        // Truncate a torn tail in memory: everything past the last verified commit.
        let tail_end = head
            .as_ref()
            .map_or(ARENA_START as usize, |h| h.end as usize);
        self.bytes.truncate(tail_end);
        // Chunk every staged section; write only chunks whose hash is new.
        let mut sections: BTreeMap<String, Section> = BTreeMap::new();
        for (id, st) in &self.staged {
            let Some(data) = st.data.as_ref() else {
                return Err(Error::BadHeader("section content not loaded"));
            };
            let mut refs = Vec::new();
            for piece in chunk::split_section(id, data) {
                let hash = *blake3::hash(piece).as_bytes();
                let loc = match self.index.get(&hash) {
                    Some(loc) => *loc,
                    None => {
                        let (comp, chunk_flags) = chunk::compress_chunk(piece)?;
                        let offset = self.bytes.len() as u64;
                        self.bytes.extend_from_slice(&comp);
                        let loc = ChunkLoc {
                            offset,
                            comp_len: comp.len() as u64,
                            flags: chunk_flags,
                        };
                        self.index.insert(hash, loc);
                        loc
                    }
                };
                refs.push(ChunkRef {
                    hash,
                    offset: loc.offset,
                    comp_len: loc.comp_len,
                    uncomp_len: piece.len() as u64,
                    flags: loc.flags,
                });
            }
            sections.insert(id.clone(), Section { refs });
        }
        // Encode and append the commit record.
        let mut commit = Commit {
            ordinal: head.as_ref().map_or(1, |h| h.ordinal + 1),
            offset: self.bytes.len() as u64,
            end: 0,
            hash: [0; 32],
            parent: head.as_ref().map_or(0, |h| h.offset),
            seq: head.as_ref().map_or(1, |h| h.seq + 1),
            wall_ms: now_ms(),
            tool: TOOL_STAMP.to_string(),
            message: message.to_string(),
            flags,
            sections,
            blob_refs: self.staged_refs.iter().cloned().collect(),
        };
        let record = layout::encode_commit(&commit);
        commit.hash = *blake3::hash(&record[..record.len() - 32]).as_bytes();
        commit.end = commit.offset + record.len() as u64;
        self.bytes.extend_from_slice(&record);
        // The header hint moves last: a crash before it lands leaves the previous head
        // valid and the partial tail ignored (design §7).
        let header = Header {
            format_version: FORMAT_VERSION,
            header_size: HEADER_SIZE as u32,
            arena_start: ARENA_START,
            latest_commit: commit.offset,
            commit_count: commit.ordinal as u32,
            flags: 0,
        };
        layout::encode_header(&header, &mut self.bytes[..HEADER_SIZE]);
        self.flush(tail_end)?;
        self.head = Some(commit.clone());
        Ok(commit)
    }

    /// Write the in-memory image to disk: truncate the torn tail, append the new range, then
    /// the header (in that order, so a crash leaves the previous head valid).
    fn flush(&self, tail_end: usize) -> Result<()> {
        let mut f = OpenOptions::new().read(true).write(true).open(&self.path)?;
        f.set_len(tail_end as u64)?;
        f.seek(SeekFrom::Start(tail_end as u64))?;
        f.write_all(&self.bytes[tail_end..])?;
        f.seek(SeekFrom::Start(0))?;
        f.write_all(&self.bytes[..HEADER_SIZE])?;
        f.flush()?;
        Ok(())
    }

    /// Make version `ordinal` the current head: append a commit that re-points at its
    /// sections. No data is rewritten and both versions stay in the history.
    ///
    /// # Errors
    ///
    /// [`Error::NoSuchVersion`] if the ordinal is not in the history, plus the errors of
    /// [`Self::save`].
    pub fn restore(&mut self, ordinal: usize) -> Result<Commit> {
        let target = self.commit_at(ordinal)?;
        self.staged.clear();
        self.staged_refs.clear();
        for id in target.sections.keys() {
            let data = read_section_from(&self.bytes, &target, id)?;
            self.staged.insert(id.clone(), Staged { data: Some(data) });
        }
        for id in &target.blob_refs {
            self.staged_refs.insert(id.clone());
        }
        self.save_inner("", COMMIT_FLAG_RESTORED)
    }

    /// Rewrite the file keeping only the chunks reachable from version `ordinal`, and append
    /// a commit marked as a compaction of that version. Versions before the cut are gone.
    ///
    /// The rewrite goes to a temporary file beside the original and is renamed over it, so a
    /// failed compaction leaves the original intact.
    ///
    /// # Errors
    ///
    /// [`Error::NoSuchVersion`] if the ordinal is not in the history, plus the errors of
    /// [`Self::open`].
    pub fn compact(&mut self, ordinal: usize) -> Result<Commit> {
        let target = self.commit_at(ordinal)?;
        // Reachable chunks, deduplicated by hash and kept in original arena order.
        let mut refs: Vec<&ChunkRef> = target
            .sections
            .values()
            .flat_map(|s| s.refs.iter())
            .collect();
        refs.sort_by_key(|r| r.offset);
        let mut kept_by_hash: BTreeMap<[u8; 32], u64> = BTreeMap::new();
        let mut keep: Vec<&ChunkRef> = Vec::new();
        for r in refs {
            if let std::collections::btree_map::Entry::Vacant(e) = kept_by_hash.entry(r.hash) {
                e.insert(r.offset);
                keep.push(r);
            }
        }
        // New image: header placeholder, the reachable chunks verbatim, then the commit.
        let mut bytes = vec![0u8; HEADER_SIZE];
        let mut remap: BTreeMap<u64, u64> = BTreeMap::new();
        for r in &keep {
            let end = match r.offset.checked_add(r.comp_len) {
                Some(end) if end as usize <= self.bytes.len() => end as usize,
                _ => {
                    return Err(Error::OffsetOutOfRange {
                        what: "chunk",
                        offset: r.offset,
                        span: r.comp_len,
                        file_len: self.bytes.len() as u64,
                    });
                }
            };
            remap.insert(r.offset, bytes.len() as u64);
            bytes.extend_from_slice(&self.bytes[r.offset as usize..end]);
        }
        let mut sections: BTreeMap<String, Section> = BTreeMap::new();
        for (id, section) in &target.sections {
            let refs = section
                .refs
                .iter()
                .map(|r| {
                    let kept = kept_by_hash[&r.hash];
                    ChunkRef {
                        hash: r.hash,
                        offset: remap[&kept],
                        comp_len: r.comp_len,
                        uncomp_len: r.uncomp_len,
                        flags: r.flags,
                    }
                })
                .collect();
            sections.insert(id.clone(), Section { refs });
        }
        let mut commit = Commit {
            ordinal: 1,
            offset: bytes.len() as u64,
            end: 0,
            hash: [0; 32],
            parent: 0,
            seq: 1,
            wall_ms: now_ms(),
            tool: TOOL_STAMP.to_string(),
            message: String::new(),
            flags: COMMIT_FLAG_COMPACTED,
            sections,
            blob_refs: target.blob_refs.clone(),
        };
        let record = layout::encode_commit(&commit);
        commit.hash = *blake3::hash(&record[..record.len() - 32]).as_bytes();
        commit.end = commit.offset + record.len() as u64;
        bytes.extend_from_slice(&record);
        let header = Header {
            format_version: FORMAT_VERSION,
            header_size: HEADER_SIZE as u32,
            arena_start: ARENA_START,
            latest_commit: commit.offset,
            commit_count: 1,
            flags: 0,
        };
        layout::encode_header(&header, &mut bytes[..HEADER_SIZE]);
        let file_name = self
            .path
            .file_name()
            .map(|n| n.to_string_lossy().into_owned())
            .unwrap_or_default();
        let tmp = self.path.with_file_name(format!("{file_name}.tmp"));
        fs::write(&tmp, &bytes)?;
        if let Err(e) = fs::rename(&tmp, &self.path) {
            let _ = fs::remove_file(&tmp);
            return Err(e.into());
        }
        let reopened = Container::open(&self.path)?;
        let head = reopened
            .head
            .clone()
            .ok_or(Error::BadHeader("compaction produced no commit"))?;
        *self = reopened;
        Ok(head)
    }

    /// Every version in the file's history, oldest first, with ordinals assigned.
    ///
    /// # Errors
    ///
    /// As [`Container::open`]; also [`Error::BadHeader`] while the file holds no commits.
    pub fn versions(&self) -> Result<Vec<Commit>> {
        let head = self
            .head
            .as_ref()
            .ok_or(Error::BadHeader("the file holds no commits"))?;
        let offsets = layout::chain_offsets(&self.bytes, head.offset)?;
        let mut out = Vec::with_capacity(offsets.len());
        for (i, off) in offsets.iter().enumerate() {
            let (mut commit, _) = layout::parse_commit(&self.bytes, *off)?;
            commit.ordinal = i + 1;
            out.push(commit);
        }
        Ok(out)
    }

    /// The commit with 1-based `ordinal`.
    ///
    /// # Errors
    ///
    /// [`Error::NoSuchVersion`] if the ordinal is not in the history, plus the errors of
    /// [`Self::versions`].
    pub fn commit_at(&self, ordinal: usize) -> Result<Commit> {
        if ordinal == 0 {
            return Err(Error::NoSuchVersion { ordinal });
        }
        self.versions()?
            .into_iter()
            .nth(ordinal - 1)
            .ok_or(Error::NoSuchVersion { ordinal })
    }

    /// Read and verify one chunk from the file image.
    pub fn read_chunk(&self, r: &ChunkRef) -> Result<Vec<u8>> {
        read_chunk_from(&self.bytes, r)
    }

    /// Read and verify the whole content of section `id` of `commit`.
    pub fn read_section(&self, commit: &Commit, id: &str) -> Result<Vec<u8>> {
        read_section_from(&self.bytes, commit, id)
    }

    /// Read every section of the head commit: the explicit full-file integrity check (design
    /// §6). Every read verifies the chunk hashes it touches; this walks all of them.
    ///
    /// # Errors
    ///
    /// As [`Self::read_section`], plus [`Error::BadHeader`] while the file holds no commits.
    pub fn verify_all(&self) -> Result<()> {
        let head = self
            .head
            .as_ref()
            .ok_or(Error::BadHeader("the file holds no commits"))?;
        for id in head.sections.keys() {
            self.read_section(head, id)?;
        }
        Ok(())
    }
}

/// A zero-copy read path over a `.c3d` file image: any byte slice, typically an mmap of the
/// file. A reader locates everything from the header with two u64 loads and never parses the
/// arena except for the chunks it reads (design §2).
#[derive(Debug)]
pub struct FileView<'a> {
    data: &'a [u8],
    header: Header,
}

impl<'a> FileView<'a> {
    /// Check the header and locate the latest-commit hint.
    ///
    /// # Errors
    ///
    /// As [`crate::layout::parse_header`].
    pub fn parse(data: &'a [u8]) -> Result<FileView<'a>> {
        let header = layout::parse_header(data)?;
        Ok(FileView { data, header })
    }

    /// The checked header.
    #[must_use]
    pub const fn header(&self) -> &Header {
        &self.header
    }

    /// The latest verified commit, with its ordinal assigned.
    ///
    /// # Errors
    ///
    /// [`Error::BadHeader`] while the file holds no commits, plus the errors of
    /// [`crate::layout::parse_commit`].
    pub fn latest(&self) -> Result<Commit> {
        if self.header.latest_commit == 0 {
            return Err(Error::BadHeader("the file holds no commits"));
        }
        let mut commit = self.commit(self.header.latest_commit)?;
        commit.ordinal = layout::chain_offsets(self.data, self.header.latest_commit)?.len();
        Ok(commit)
    }

    /// Decode and hash-verify the commit record at `offset`.
    ///
    /// # Errors
    ///
    /// As [`crate::layout::parse_commit`].
    pub fn commit(&self, offset: u64) -> Result<Commit> {
        let (commit, _) = layout::parse_commit(self.data, offset)?;
        Ok(commit)
    }

    /// Every version in the chain, oldest first, with ordinals assigned.
    ///
    /// # Errors
    ///
    /// As [`Self::latest`].
    pub fn versions(&self) -> Result<Vec<Commit>> {
        if self.header.latest_commit == 0 {
            return Err(Error::BadHeader("the file holds no commits"));
        }
        let offsets = layout::chain_offsets(self.data, self.header.latest_commit)?;
        let mut out = Vec::with_capacity(offsets.len());
        for (i, off) in offsets.iter().enumerate() {
            let (mut commit, _) = layout::parse_commit(self.data, *off)?;
            commit.ordinal = i + 1;
            out.push(commit);
        }
        Ok(out)
    }

    /// Read and verify one chunk.
    pub fn read_chunk(&self, r: &ChunkRef) -> Result<Vec<u8>> {
        read_chunk_from(self.data, r)
    }

    /// Read and verify the whole content of section `id` of `commit`.
    pub fn read_section(&self, commit: &Commit, id: &str) -> Result<Vec<u8>> {
        read_section_from(self.data, commit, id)
    }
}
