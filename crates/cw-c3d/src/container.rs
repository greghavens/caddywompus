//! The container: a read-write handle over one `.c3d` file with append-only saves, in-file
//! history, non-destructive restore and explicit compaction — plus [`FileView`], a zero-copy
//! read path over a byte slice (typically an mmap) for readers.
//!
//! One writer per file is enforced with an advisory exclusive lock held by the [`Container`]
//! handle: a second [`Container::open`] on the same path fails with [`Error::Locked`] while
//! the first handle lives, so a stale handle cannot publish over a newer one. Readers need
//! no lock: commits are append-only and hash-verified, so torn reads are detectable.

use std::collections::{BTreeMap, BTreeSet};
use std::fs::{self, File, OpenOptions, TryLockError};
use std::io::{ErrorKind, Read, Seek, SeekFrom, Write};
use std::path::{Path, PathBuf};
use std::time::{SystemTime, UNIX_EPOCH};

use crate::chunk::{self, ChunkCodec};
use crate::error::{Error, Result};
use crate::layout::{self, ChunkRef, Commit, Header, Section};
use crate::{
    ARENA_START, COMMIT_FLAG_COMPACTED, COMMIT_FLAG_RESTORED, FORMAT_VERSION, HEADER_SIZE,
    MAX_CHUNK_DECOMP, MAX_MESSAGE_LEN, MAX_SECTION_CONTENT, MAX_SECTION_ID_LEN,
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

/// Private helpers over the locked handle.
trait LockedFile {
    /// Take the advisory exclusive lock without blocking. Contention (another handle holds
    /// the lock) becomes [`Error::Locked`]; any other failure, such as a filesystem without
    /// lock support, stays an [`Error::Io`].
    fn try_lock_exclusive_or_locked(&self) -> Result<()>;

    /// Rewind to the start of the file and read it whole.
    fn rewind_and_read_to_end(&mut self, out: &mut Vec<u8>) -> Result<()>;
}

impl LockedFile for File {
    fn try_lock_exclusive_or_locked(&self) -> Result<()> {
        self.try_lock().map_err(|e| match e {
            TryLockError::WouldBlock => Error::Locked,
            TryLockError::Error(io) => Error::Io(io),
        })
    }

    fn rewind_and_read_to_end(&mut self, out: &mut Vec<u8>) -> Result<()> {
        self.seek(SeekFrom::Start(0))?;
        self.read_to_end(out)?;
        Ok(())
    }
}

/// Where a chunk's compressed bytes live in the arena.
#[derive(Clone, Copy, Debug)]
struct ChunkLoc {
    offset: u64,
    comp_len: u64,
    uncomp_len: u64,
    flags: u8,
    /// Whether the content at this location was verified (read and hash-checked) by this
    /// handle. Locations indexed from historical references start unverified; a save that
    /// reuses one verifies it first, and every chunk this handle writes is verified by
    /// construction.
    verified: bool,
}

/// A section staged for the next commit.
#[derive(Debug)]
enum Staged {
    /// Full content; chunked under the section's rule at save time.
    Data(Vec<u8>),
    /// Exact ordered chunk references, appended as-is (a restore re-points, and an untouched
    /// head section is carried forward without re-chunking).
    Refs(Vec<ChunkRef>),
    /// Caller-supplied ordered chunks with per-chunk codec choices.
    Chunks(Vec<(Vec<u8>, ChunkCodec)>),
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
///
/// The sum of the declared chunk lengths is checked against [`crate::MAX_SECTION_CONTENT`]
/// before any chunk is decoded, so a forged section cannot grow the output past the budget.
/// Legitimate sections larger than the budget are streamed with
/// [`Container::for_each_chunk`] instead.
fn read_section_from(data: &[u8], commit: &Commit, id: &str) -> Result<Vec<u8>> {
    let section = commit
        .sections
        .get(id)
        .ok_or_else(|| Error::NoSuchSection(id.to_string()))?;
    let total = section
        .refs
        .iter()
        .map(|r| r.uncomp_len)
        .try_fold(0u64, |acc, n| acc.checked_add(n))
        .ok_or(Error::TooMany {
            what: "section content",
            found: u64::MAX,
            max: MAX_SECTION_CONTENT,
        })?;
    if total > MAX_SECTION_CONTENT {
        return Err(Error::TooMany {
            what: "section content",
            found: total,
            max: MAX_SECTION_CONTENT,
        });
    }
    let mut out = Vec::with_capacity(usize::try_from(total).unwrap_or(0));
    for r in &section.refs {
        out.extend_from_slice(&read_chunk_from(data, r)?);
    }
    Ok(out)
}

/// A read-write handle over one `.c3d` file.
///
/// [`Container::open`] acquires an advisory exclusive lock (so a second handle on the same
/// path is rejected with [`Error::Locked`]), reads the header and resolves the commit chain
/// (verifying every record, recovering a torn hint by scanning the arena). Chunk contents
/// are loaded lazily: an untouched head section is staged by reference, so a save that does
/// not change it appends nothing for it.
#[derive(Debug)]
pub struct Container {
    path: PathBuf,
    /// The locked open handle; its existence for the handle's lifetime is what makes the
    /// path-scoped writer lock hold.
    lock: File,
    bytes: Vec<u8>,
    index: BTreeMap<[u8; 32], ChunkLoc>,
    /// Offsets of every retained commit record, oldest first; ordinals index this.
    commit_offsets: Vec<u64>,
    head: Option<Commit>,
    staged: BTreeMap<String, Staged>,
    staged_refs: BTreeSet<String>,
}

impl Drop for Container {
    fn drop(&mut self) {
        // Closing just this descriptor need not release the writer lock. On
        // Unix a concurrent fork can keep the open file description alive
        // until exec. End our ownership explicitly while the handle is valid.
        let _ = self.lock.unlock();
    }
}

impl Container {
    /// Open the `.c3d` file at `path`, taking the writer lock and verifying the header and
    /// the whole commit chain.
    ///
    /// A torn or stale hint does not fail the open: when the hint's chain does not verify,
    /// the arena is scanned for the newest commit whose whole chain verifies (see
    /// [`crate::layout::open_chain`]). A file with no hint and nothing appended past the
    /// header opens as an empty container; a file with no hint but arena bytes that hold no
    /// verifiable record is damaged and fails.
    ///
    /// # Errors
    ///
    /// [`Error::Locked`] if another handle holds the writer lock; [`Error`] variants for an
    /// unreadable file and for any structural problem: bad magic, unsupported version,
    /// truncated records, hash mismatches, out-of-range offsets, unknown flags, counts past
    /// their bounds, or a chain that violates append order.
    pub fn open(path: impl AsRef<Path>) -> Result<Container> {
        let path = path.as_ref().to_path_buf();
        let lock = OpenOptions::new().read(true).write(true).open(&path)?;
        lock.try_lock_exclusive_or_locked()?;
        let mut c = Container {
            path,
            lock,
            bytes: Vec::new(),
            index: BTreeMap::new(),
            commit_offsets: Vec::new(),
            head: None,
            staged: BTreeMap::new(),
            staged_refs: BTreeSet::new(),
        };
        c.lock.rewind_and_read_to_end(&mut c.bytes)?;
        let header = layout::parse_header_core(&c.bytes)?;
        let hint = header.latest_commit;
        let fresh = hint == 0 && c.bytes.len() == HEADER_SIZE;
        if !fresh {
            let (head_off, commits) = layout::open_chain(&c.bytes, hint)?;
            debug_assert!(commits.last().is_some_and(|h| h.offset == head_off));
            for commit in &commits {
                c.commit_offsets.push(commit.offset);
                for section in commit.sections.values() {
                    for r in &section.refs {
                        // First occurrence in file order wins: the same content always
                        // compresses to the same bytes, so one location per hash is
                        // canonical. Locations from historical references are unverified
                        // until a read or a save proves them.
                        c.index.entry(r.hash).or_insert(ChunkLoc {
                            offset: r.offset,
                            comp_len: r.comp_len,
                            uncomp_len: r.uncomp_len,
                            flags: r.flags,
                            verified: false,
                        });
                    }
                }
            }
            if let Some(head) = commits.last() {
                c.head = Some(head.clone());
                for (id, section) in &head.sections {
                    // Stage untouched head sections by reference: a save carries them
                    // forward without re-chunking or re-hashing.
                    c.staged
                        .insert(id.clone(), Staged::Refs(section.refs.clone()));
                }
                c.staged_refs = head.blob_refs.iter().cloned().collect();
            }
        }
        Ok(c)
    }

    /// Create a new empty `.c3d` file at `path`: the header only, no commits yet. The path
    /// must not exist: creating over an existing file would destroy its history.
    ///
    /// # Errors
    ///
    /// [`Error::AlreadyExists`] if the path is occupied; as [`Container::open`] for any I/O
    /// or structural problem.
    pub fn create(path: impl AsRef<Path>) -> Result<Container> {
        let path = path.as_ref().to_path_buf();
        let mut f = OpenOptions::new()
            .read(true)
            .write(true)
            .create_new(true)
            .open(&path)
            .map_err(|e| {
                if e.kind() == ErrorKind::AlreadyExists {
                    Error::AlreadyExists(path.clone())
                } else {
                    e.into()
                }
            })?;
        let mut bytes = [0u8; HEADER_SIZE];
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
        f.write_all(&bytes)?;
        f.sync_all()?;
        drop(f);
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
        if data.len() as u64 > MAX_SECTION_CONTENT {
            return Err(Error::TooMany {
                what: "section content",
                found: data.len() as u64,
                max: MAX_SECTION_CONTENT,
            });
        }
        self.staged
            .insert(id.to_string(), Staged::Data(data.to_vec()));
        Ok(())
    }

    /// Stage caller-supplied ordered chunks for section `id`, replacing any previous
    /// staging: the mapping layer supplies record-aligned chunks, and each chunk picks its
    /// codec ([`ChunkCodec::Stored` forces it uncompressed regardless of size]). Every
    /// chunk's content must fit the absolute per-chunk cap
    /// ([`crate::MAX_CHUNK_DECOMP`]).
    ///
    /// # Errors
    ///
    /// [`Error::BadName`] if the id is empty or too long; [`Error::TooMany`] if a chunk is
    /// larger than [`crate::MAX_CHUNK_DECOMP`].
    pub fn set_section_chunks(
        &mut self,
        id: &str,
        chunks: Vec<(Vec<u8>, ChunkCodec)>,
    ) -> Result<()> {
        validate_section_id(id)?;
        for (piece, _) in &chunks {
            if piece.len() as u64 > MAX_CHUNK_DECOMP {
                return Err(Error::TooMany {
                    what: "chunk content",
                    found: piece.len() as u64,
                    max: MAX_CHUNK_DECOMP,
                });
            }
        }
        self.staged.insert(id.to_string(), Staged::Chunks(chunks));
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
    /// rejected; the mapping layer derives these from the record contents.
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
    /// append the commit record, sync the append to stable storage, then move the header
    /// hint — in that order, so a crash can never publish a head whose record is
    /// incomplete.
    ///
    /// A torn tail from an earlier failed save is truncated first. Untouched head sections
    /// are staged by reference and carried forward without re-chunking; sections that did
    /// change are chunked, and only chunks whose hash is new are appended.
    ///
    /// The in-memory image, index and head are updated only after the disk publication
    /// succeeds. If it fails, the handle re-resolves the actual on-disk head before another
    /// write is permitted: reference-staged sections that no longer point inside the
    /// resolved history are dropped (content-staged sections survive).
    ///
    /// # Errors
    ///
    /// As [`Container::open`], plus [`Error::UnreferencedBlob`] for a `blob/*` section no
    /// records section references, [`Error::BadName`] for a reference to a section that
    /// is not staged or is not a blob, and [`Error::BadHeader`] if the save counter has
    /// reached [`u64::MAX`].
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
        // Truncate a torn tail in memory: everything past the last verified commit.
        let tail_end = self
            .head
            .as_ref()
            .map_or(ARENA_START as usize, |h| h.end as usize);
        self.bytes.truncate(tail_end);
        // Build the append (new chunks, then the commit record) and the index delta
        // separately; nothing in memory changes until the disk publication succeeds.
        let base = self.bytes.len() as u64;
        let mut addition: Vec<u8> = Vec::new();
        let mut index_delta: Vec<([u8; 32], ChunkLoc)> = Vec::new();
        let mut sections: BTreeMap<String, Section> = BTreeMap::new();
        for (id, st) in &self.staged {
            let refs = match st {
                // Untouched head section: carry the exact references forward.
                Staged::Refs(refs) => {
                    for r in refs {
                        if r.offset < ARENA_START
                            || r.offset
                                .checked_add(r.comp_len)
                                .is_none_or(|end| end > base)
                        {
                            return Err(Error::OffsetOutOfRange {
                                what: "staged chunk reference",
                                offset: r.offset,
                                span: r.comp_len,
                                file_len: base,
                            });
                        }
                    }
                    refs.clone()
                }
                Staged::Data(data) => {
                    let mut refs = Vec::new();
                    for piece in chunk::split_section(id, data) {
                        refs.push(self.chunk_ref(
                            piece,
                            false,
                            base,
                            &mut addition,
                            &mut index_delta,
                        )?);
                    }
                    refs
                }
                Staged::Chunks(chunks) => {
                    let mut refs = Vec::new();
                    for (piece, codec) in chunks {
                        refs.push(self.chunk_ref(
                            piece,
                            *codec == ChunkCodec::Stored,
                            base,
                            &mut addition,
                            &mut index_delta,
                        )?);
                    }
                    refs
                }
            };
            sections.insert(id.clone(), Section { refs });
        }
        // Encode and append the commit record. The counter arithmetic is checked: a file
        // whose head already holds the maximum counter cannot be saved.
        let seq = match self.head.as_ref() {
            Some(h) => h
                .seq
                .checked_add(1)
                .ok_or(Error::BadHeader("the save counter has reached its maximum"))?,
            None => 1,
        };
        let ordinal = match self.head.as_ref() {
            Some(h) => h
                .ordinal
                .checked_add(1)
                .ok_or(Error::BadHeader("the commit count has reached its maximum"))?,
            None => 1,
        };
        let mut commit = Commit {
            ordinal,
            offset: base + addition.len() as u64,
            end: 0,
            hash: [0; 32],
            parent: self.head.as_ref().map_or(0, |h| h.offset),
            seq,
            wall_ms: now_ms(),
            tool: TOOL_STAMP.to_string(),
            message: message.to_string(),
            flags,
            sections,
            blob_refs: self.staged_refs.iter().cloned().collect(),
        };
        let (record, digest) = layout::encode_commit(&commit)?;
        commit.hash = digest;
        commit.end = commit.offset + record.len() as u64;
        addition.extend_from_slice(&record);
        // The header hint moves last, and only after the append is synced: a crash before
        // it lands leaves the previous head valid and the partial tail ignored.
        let mut header_bytes = [0u8; HEADER_SIZE];
        layout::encode_header(
            &Header {
                format_version: FORMAT_VERSION,
                header_size: HEADER_SIZE as u32,
                arena_start: ARENA_START,
                latest_commit: commit.offset,
                commit_count: u32::try_from(commit.ordinal).unwrap_or(u32::MAX),
                flags: 0,
            },
            &mut header_bytes,
        );
        if let Err(e) = self.flush(tail_end, &addition, &header_bytes) {
            self.resync_after_failed_publish()?;
            return Err(e);
        }
        // Disk publication succeeded: publish the in-memory state. The header moves too:
        // `bytes()` must stay equal to the file on disk, and the next save's torn-tail
        // truncation reads the header back out of this image.
        self.bytes[..HEADER_SIZE].copy_from_slice(&header_bytes);
        self.bytes.extend_from_slice(&addition);
        for (hash, loc) in index_delta {
            self.index.insert(hash, loc);
        }
        self.commit_offsets.push(commit.offset);
        self.head = Some(commit.clone());
        // Stage the new head by reference: the next save carries it forward as-is.
        self.staged = commit
            .sections
            .iter()
            .map(|(id, s)| (id.clone(), Staged::Refs(s.refs.clone())))
            .collect();
        Ok(commit)
    }

    /// Turn one piece into a chunk reference: reuse the indexed location when the hash is
    /// known (verifying an unverified location first), otherwise compress the piece and
    /// append it to `addition`.
    fn chunk_ref(
        &self,
        piece: &[u8],
        force_stored: bool,
        base: u64,
        addition: &mut Vec<u8>,
        index_delta: &mut Vec<([u8; 32], ChunkLoc)>,
    ) -> Result<ChunkRef> {
        let hash = *blake3::hash(piece).as_bytes();
        let loc = match self.index.get(&hash) {
            Some(loc) => {
                if !loc.verified {
                    // Reuse of a location indexed from a historical reference: prove the
                    // content before pointing a new commit at it.
                    read_chunk_from(
                        &self.bytes,
                        &ChunkRef {
                            hash,
                            offset: loc.offset,
                            comp_len: loc.comp_len,
                            uncomp_len: loc.uncomp_len,
                            flags: loc.flags,
                        },
                    )?;
                    let loc = ChunkLoc {
                        verified: true,
                        ..*loc
                    };
                    // Publish the verification once the save succeeds.
                    index_delta.push((hash, loc));
                    loc
                } else {
                    *loc
                }
            }
            None => {
                // A chunk appended earlier in this same save is not in the index yet: two
                // staged sections with identical content must still share one location.
                if let Some((_, loc)) = index_delta.iter().find(|(h, _)| *h == hash) {
                    return Ok(ChunkRef {
                        hash,
                        offset: loc.offset,
                        comp_len: loc.comp_len,
                        uncomp_len: loc.uncomp_len,
                        flags: loc.flags,
                    });
                }
                let (comp, chunk_flags) = chunk::compress_chunk_with(piece, force_stored)?;
                let offset = base + addition.len() as u64;
                addition.extend_from_slice(&comp);
                let loc = ChunkLoc {
                    offset,
                    comp_len: comp.len() as u64,
                    uncomp_len: piece.len() as u64,
                    flags: chunk_flags,
                    // Written by this handle from known-good bytes: verified.
                    verified: true,
                };
                index_delta.push((hash, loc));
                loc
            }
        };
        Ok(ChunkRef {
            hash,
            offset: loc.offset,
            comp_len: loc.comp_len,
            uncomp_len: piece.len() as u64,
            flags: loc.flags,
        })
    }

    /// Write the append to disk and only then move the header hint, with a durability
    /// barrier (`sync_all`) between the two: truncate the torn tail, append, sync, write
    /// the header, sync. A crash at any point leaves either the previous head valid or the
    /// new head complete.
    fn flush(&self, tail_end: usize, addition: &[u8], header: &[u8]) -> Result<()> {
        let mut f = OpenOptions::new().read(true).write(true).open(&self.path)?;
        f.set_len(tail_end as u64)?;
        f.seek(SeekFrom::Start(tail_end as u64))?;
        f.write_all(addition)?;
        f.sync_all()?;
        f.seek(SeekFrom::Start(0))?;
        f.write_all(header)?;
        f.sync_all()?;
        Ok(())
    }

    /// Rebuild the in-memory state from the file on disk after a failed publication: the
    /// on-disk head (hint fast path, arena-scan fallback) becomes the truth again.
    /// Content-staged sections survive; reference-staged sections are dropped — they
    /// pointed inside the image that failed to publish.
    fn resync_after_failed_publish(&mut self) -> Result<()> {
        let mut bytes = Vec::new();
        self.lock.rewind_and_read_to_end(&mut bytes)?;
        let header = layout::parse_header_core(&bytes)?;
        let (head_off, commits) = layout::open_chain(&bytes, header.latest_commit)?;
        debug_assert!(commits.last().is_some_and(|h| h.offset == head_off));
        // Keep only the content-staged sections.
        let mut content: BTreeMap<String, Staged> = BTreeMap::new();
        for (id, st) in std::mem::take(&mut self.staged) {
            match st {
                Staged::Data(data) => {
                    content.insert(id, Staged::Data(data));
                }
                Staged::Chunks(chunks) => {
                    content.insert(id, Staged::Chunks(chunks));
                }
                Staged::Refs(_) => {}
            }
        }
        self.bytes = bytes;
        self.index = BTreeMap::new();
        self.commit_offsets = Vec::new();
        self.head = None;
        self.staged_refs = BTreeSet::new();
        for commit in &commits {
            self.commit_offsets.push(commit.offset);
            for section in commit.sections.values() {
                for r in &section.refs {
                    self.index.entry(r.hash).or_insert(ChunkLoc {
                        offset: r.offset,
                        comp_len: r.comp_len,
                        uncomp_len: r.uncomp_len,
                        flags: r.flags,
                        verified: false,
                    });
                }
            }
        }
        if let Some(head) = commits.last() {
            self.head = Some(head.clone());
            for (id, section) in &head.sections {
                self.staged
                    .insert(id.clone(), Staged::Refs(section.refs.clone()));
            }
            self.staged_refs = head.blob_refs.iter().cloned().collect();
        }
        // The surviving content-staged sections override the reference staging.
        for (id, st) in content {
            self.staged.insert(id, st);
        }
        Ok(())
    }

    /// Make version `ordinal` the current head: append a commit that re-points at the
    /// target's exact ordered chunk references. No data is rewritten and both versions stay
    /// in the history. Staging is updated only after the publication succeeds.
    ///
    /// # Errors
    ///
    /// [`Error::NoSuchVersion`] if the ordinal is not in the history, plus the errors of
    /// [`Self::save`].
    pub fn restore(&mut self, ordinal: usize) -> Result<Commit> {
        let target = self.commit_at(ordinal)?;
        // The target's references point inside the append-only arena, which is still
        // present: re-point at them exactly, without decoding or re-chunking.
        let mut sections: BTreeMap<String, Section> = BTreeMap::new();
        for (id, section) in &target.sections {
            sections.insert(
                id.clone(),
                Section {
                    refs: section.refs.clone(),
                },
            );
        }
        let blob_refs: Vec<String> = target.blob_refs.to_vec();
        let commit = self.publish(&sections, &blob_refs, "", COMMIT_FLAG_RESTORED)?;
        // Publication succeeded: staging now mirrors the restored head.
        self.staged = commit
            .sections
            .iter()
            .map(|(id, s)| (id.clone(), Staged::Refs(s.refs.clone())))
            .collect();
        self.staged_refs = blob_refs.into_iter().collect();
        Ok(commit)
    }

    /// Append a commit holding exactly `sections` (references as given) and `blob_refs`,
    /// with the standard append-then-hint publication. Used by [`Self::restore`].
    fn publish(
        &mut self,
        sections: &BTreeMap<String, Section>,
        blob_refs: &[String],
        message: &str,
        flags: u32,
    ) -> Result<Commit> {
        if message.len() > MAX_MESSAGE_LEN {
            return Err(Error::BadName("save message too long"));
        }
        let tail_end = self
            .head
            .as_ref()
            .map_or(ARENA_START as usize, |h| h.end as usize);
        self.bytes.truncate(tail_end);
        for section in sections.values() {
            for r in &section.refs {
                if r.offset < ARENA_START
                    || r.offset
                        .checked_add(r.comp_len)
                        .is_none_or(|end| end > tail_end as u64)
                {
                    return Err(Error::OffsetOutOfRange {
                        what: "restored chunk reference",
                        offset: r.offset,
                        span: r.comp_len,
                        file_len: tail_end as u64,
                    });
                }
            }
        }
        let seq = match self.head.as_ref() {
            Some(h) => h
                .seq
                .checked_add(1)
                .ok_or(Error::BadHeader("the save counter has reached its maximum"))?,
            None => 1,
        };
        let ordinal = match self.head.as_ref() {
            Some(h) => h
                .ordinal
                .checked_add(1)
                .ok_or(Error::BadHeader("the commit count has reached its maximum"))?,
            None => 1,
        };
        let mut commit = Commit {
            ordinal,
            offset: self.bytes.len() as u64,
            end: 0,
            hash: [0; 32],
            parent: self.head.as_ref().map_or(0, |h| h.offset),
            seq,
            wall_ms: now_ms(),
            tool: TOOL_STAMP.to_string(),
            message: message.to_string(),
            flags,
            sections: sections.clone(),
            blob_refs: blob_refs.to_vec(),
        };
        let (record, digest) = layout::encode_commit(&commit)?;
        commit.hash = digest;
        commit.end = commit.offset + record.len() as u64;
        let addition = record;
        let mut header_bytes = [0u8; HEADER_SIZE];
        layout::encode_header(
            &Header {
                format_version: FORMAT_VERSION,
                header_size: HEADER_SIZE as u32,
                arena_start: ARENA_START,
                latest_commit: commit.offset,
                commit_count: u32::try_from(commit.ordinal).unwrap_or(u32::MAX),
                flags: 0,
            },
            &mut header_bytes,
        );
        if let Err(e) = self.flush(tail_end, &addition, &header_bytes) {
            self.resync_after_failed_publish()?;
            return Err(e);
        }
        self.bytes[..HEADER_SIZE].copy_from_slice(&header_bytes);
        self.bytes.extend_from_slice(&addition);
        self.commit_offsets.push(commit.offset);
        self.head = Some(commit.clone());
        Ok(commit)
    }

    /// Rewrite the file keeping only the chunks reachable from version `ordinal`, and append
    /// a commit marked as a compaction of that version. Versions before the cut are gone.
    ///
    /// Every selected chunk is read and verified before it is copied, and the replacement
    /// reference is remapped in full (offset, compressed length, flags and declared length
    /// of the canonical location, not of the original reference). The rewrite goes to a
    /// uniquely named temporary file beside the original, created exclusively, synced,
    /// structurally validated, then renamed over the original and the containing directory
    /// synced: a failed compaction leaves the original intact.
    ///
    /// # Errors
    ///
    /// [`Error::NoSuchVersion`] if the ordinal is not in the history, any error from
    /// verifying or copying a selected chunk, plus the errors of [`Self::open`].
    pub fn compact(&mut self, ordinal: usize) -> Result<Commit> {
        let target = self.commit_at(ordinal)?;
        // Reachable chunks, deduplicated by hash; the first arena occurrence of each hash
        // is the canonical location and reference.
        let mut refs: Vec<&ChunkRef> = target
            .sections
            .values()
            .flat_map(|s| s.refs.iter())
            .collect();
        refs.sort_by_key(|r| r.offset);
        let mut canonical: BTreeMap<[u8; 32], &ChunkRef> = BTreeMap::new();
        for r in refs {
            canonical.entry(r.hash).or_insert(r);
        }
        // New image: header placeholder, then each canonical chunk verbatim — verified
        // before it is copied.
        let mut bytes = vec![0u8; HEADER_SIZE];
        let mut remap: BTreeMap<[u8; 32], ChunkRef> = BTreeMap::new();
        for (hash, r) in &canonical {
            // Verify the content before trusting the location.
            read_chunk_from(&self.bytes, r)?;
            let end = match r.offset.checked_add(r.comp_len) {
                Some(end) if (end as usize) <= self.bytes.len() => end as usize,
                _ => {
                    return Err(Error::OffsetOutOfRange {
                        what: "chunk",
                        offset: r.offset,
                        span: r.comp_len,
                        file_len: self.bytes.len() as u64,
                    });
                }
            };
            let offset = bytes.len() as u64;
            bytes.extend_from_slice(&self.bytes[r.offset as usize..end]);
            // Remap the complete canonical reference: the new offset, the canonical
            // encoding's lengths and flags.
            remap.insert(
                *hash,
                ChunkRef {
                    hash: r.hash,
                    offset,
                    comp_len: r.comp_len,
                    uncomp_len: r.uncomp_len,
                    flags: r.flags,
                },
            );
        }
        let mut sections: BTreeMap<String, Section> = BTreeMap::new();
        for (id, section) in &target.sections {
            let refs = section
                .refs
                .iter()
                .map(|r| remap[&r.hash].clone())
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
        let (record, digest) = layout::encode_commit(&commit)?;
        commit.hash = digest;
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
        let block = bytes
            .first_chunk_mut::<HEADER_SIZE>()
            .ok_or(Error::Truncated("header"))?;
        layout::encode_header(&header, block);
        // Validate the replacement before renaming it over the original.
        let _validated = layout::parse_header_core(&bytes)?;
        let (_, commits) = layout::open_chain(&bytes, commit.offset)?;
        debug_assert_eq!(commits.len(), 1);
        // Write to a uniquely named sibling, created exclusively: an existing file or a
        // symlink at the path can never be silently truncated or redirected.
        let file_name = self
            .path
            .file_name()
            .map(|n| n.to_string_lossy().into_owned())
            .unwrap_or_default();
        let tmp = self.path.with_file_name(format!(
            "{file_name}.tmp.{}.{}",
            std::process::id(),
            now_ms()
        ));
        let mut tmp_file = OpenOptions::new()
            .read(true)
            .write(true)
            .create_new(true)
            .open(&tmp)?;
        if let Err(e) = tmp_file.write_all(&bytes).and_then(|_| tmp_file.sync_all()) {
            let _ = fs::remove_file(&tmp);
            return Err(e.into());
        }
        drop(tmp_file);
        if let Err(e) = fs::rename(&tmp, &self.path) {
            let _ = fs::remove_file(&tmp);
            return Err(e.into());
        }
        // Sync the containing directory so the rename itself is durable.
        if let Some(dir) = self.path.parent()
            && let Ok(dir_file) = fs::File::open(dir)
        {
            let _ = dir_file.sync_all();
        }
        // The lock was on the old inode; reopen (and re-lock) the replaced file.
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
    /// The retained offset index decides which records exist; each record is decoded and
    /// hash-verified again on this call.
    ///
    /// # Errors
    ///
    /// As [`Container::open`]; also [`Error::BadHeader`] while the file holds no commits.
    pub fn versions(&self) -> Result<Vec<Commit>> {
        if self.head.is_none() {
            return Err(Error::BadHeader("the file holds no commits"));
        }
        let mut out = Vec::with_capacity(self.commit_offsets.len());
        for (i, off) in self.commit_offsets.iter().enumerate() {
            let (mut commit, _) = layout::parse_commit(&self.bytes, *off)?;
            commit.ordinal = i + 1;
            out.push(commit);
        }
        Ok(out)
    }

    /// The commit with 1-based `ordinal`: only that record is decoded (the retained offset
    /// index answers the position question without walking the chain).
    ///
    /// # Errors
    ///
    /// [`Error::NoSuchVersion`] if the ordinal is not in the history, plus the errors of
    /// [`Self::versions`].
    pub fn commit_at(&self, ordinal: usize) -> Result<Commit> {
        if ordinal == 0 || ordinal > self.commit_offsets.len() {
            return Err(Error::NoSuchVersion { ordinal });
        }
        let (mut commit, _) = layout::parse_commit(&self.bytes, self.commit_offsets[ordinal - 1])?;
        commit.ordinal = ordinal;
        Ok(commit)
    }

    /// Read and verify one chunk from the file image.
    pub fn read_chunk(&self, r: &ChunkRef) -> Result<Vec<u8>> {
        read_chunk_from(&self.bytes, r)
    }

    /// Read and verify the whole content of section `id` of `commit`.
    ///
    /// The sum of declared lengths is budgeted before any chunk is decoded
    /// ([`crate::MAX_SECTION_CONTENT`]); stream larger sections with
    /// [`Self::for_each_chunk`].
    pub fn read_section(&self, commit: &Commit, id: &str) -> Result<Vec<u8>> {
        read_section_from(&self.bytes, commit, id)
    }

    /// Stream every chunk of every section of `commit`, oldest section order: each chunk is
    /// decoded and hash-verified one at a time and handed to `f`; nothing is accumulated.
    /// This is the bounded read for legitimately large sections whose materialised size
    /// would exceed [`crate::MAX_SECTION_CONTENT`].
    ///
    /// # Errors
    ///
    /// [`Error::TooMany`] if a section's declared content exceeds the budget, plus the
    /// errors of [`Self::read_chunk`] and of `f`.
    pub fn for_each_chunk<F>(&self, commit: &Commit, mut f: F) -> Result<()>
    where
        F: FnMut(&ChunkRef, &[u8]) -> Result<()>,
    {
        for section in commit.sections.values() {
            let total = section
                .refs
                .iter()
                .map(|r| r.uncomp_len)
                .try_fold(0u64, |acc, n| acc.checked_add(n))
                .ok_or(Error::TooMany {
                    what: "section content",
                    found: u64::MAX,
                    max: MAX_SECTION_CONTENT,
                })?;
            if total > MAX_SECTION_CONTENT {
                return Err(Error::TooMany {
                    what: "section content",
                    found: total,
                    max: MAX_SECTION_CONTENT,
                });
            }
            for r in &section.refs {
                let content = read_chunk_from(&self.bytes, r)?;
                f(r, &content)?;
            }
        }
        Ok(())
    }

    /// The explicit full-file integrity check: verify every chunk reachable from every
    /// retained commit. Repeated references to the same full chunk descriptor (hash,
    /// location, encoding, declared length) are decoded once; the same content at a
    /// different location is checked separately, so alternate physical representations are
    /// all exercised.
    ///
    /// # Errors
    ///
    /// As [`Container::open`]; also [`Error::BadHeader`] while the file holds no commits.
    pub fn verify_all(&self) -> Result<()> {
        if self.head.is_none() {
            return Err(Error::BadHeader("the file holds no commits"));
        }
        let mut seen: BTreeSet<ChunkRef> = BTreeSet::new();
        for off in &self.commit_offsets {
            let (commit, _) = layout::parse_commit(&self.bytes, *off)?;
            for section in commit.sections.values() {
                for r in &section.refs {
                    if seen.insert(r.clone()) {
                        read_chunk_from(&self.bytes, r)?;
                    }
                }
            }
        }
        Ok(())
    }

    /// Open with the strict integrity scan: [`Self::open`], then [`Self::verify_all`] over
    /// every retained commit. Files that open but hold corrupt chunk content fail here.
    ///
    /// # Errors
    ///
    /// As [`Self::open`], plus the errors of [`Self::verify_all`].
    pub fn open_strict(path: impl AsRef<Path>) -> Result<Container> {
        let c = Container::open(path)?;
        c.verify_all()?;
        Ok(c)
    }
}

/// A zero-copy read path over a `.c3d` file image: any byte slice, typically an mmap of the
/// file. A reader locates everything from the header with two u64 loads and never parses the
/// arena except for the chunks it reads. A torn or stale hint is recovered the same way the
/// read-write handle recovers it: the arena is scanned for the last commit whose whole chain
/// verifies.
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

    /// The latest verified commit, with its ordinal assigned. A hint that points at a torn
    /// or stale record is recovered by the arena scan (see [`crate::layout::open_chain`]).
    ///
    /// # Errors
    ///
    /// [`Error::BadHeader`] while the file holds no commits, plus the errors of
    /// [`crate::layout::open_chain`].
    pub fn latest(&self) -> Result<Commit> {
        if self.header.latest_commit == 0 && self.data.len() == ARENA_START as usize {
            return Err(Error::BadHeader("the file holds no commits"));
        }
        let (_, commits) = layout::open_chain(self.data, self.header.latest_commit)?;
        commits
            .last()
            .cloned()
            .ok_or(Error::BadHeader("the file holds no commits"))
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

    /// Every version in the chain, oldest first, with ordinals assigned (torn-hint recovery
    /// as in [`Self::latest`]).
    ///
    /// # Errors
    ///
    /// As [`Self::latest`].
    pub fn versions(&self) -> Result<Vec<Commit>> {
        if self.header.latest_commit == 0 && self.data.len() == ARENA_START as usize {
            return Err(Error::BadHeader("the file holds no commits"));
        }
        let (_, commits) = layout::open_chain(self.data, self.header.latest_commit)?;
        Ok(commits)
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

#[cfg(all(test, unix))]
mod tests {
    use super::*;
    #[test]
    fn dropping_writer_unlocks_while_an_inherited_descriptor_survives() {
        // A child between fork and exec still holds a duplicate of the
        // parent's open file description, even with close-on-exec enabled.
        let path = std::env::temp_dir().join(format!(
            "cw-container-inherit-{}-{}.c3d",
            std::process::id(),
            now_ms()
        ));
        let doc = Container::create(&path).unwrap();
        let inherited = doc.lock.try_clone().unwrap();
        assert!(matches!(Container::open(&path), Err(Error::Locked)));
        drop(doc);
        let result = Container::open(&path);
        drop(inherited);
        std::fs::remove_file(&path).unwrap();
        assert!(result.is_ok(), "{result:?}");
    }
}
