//! Reading archives from a seekable source (for example a file) without loading the member data.

use std::collections::HashMap;
use std::io::{BufReader, Read, Seek, SeekFrom, Take};
use std::sync::OnceLock;

use crate::error::{Result, ZipError};
use crate::format::{
    DATA_DESCRIPTOR_MAX_LEN, END_OF_CENTRAL_DIRECTORY_LEN, LOCAL_HEADER_LEN, MAX_COMMENT_LEN,
    Method,
};
use crate::read::{Entry, EntryReader, find_end_record, name_index, walk_central_directory};
use crate::zstd::INITIAL_RESERVE;

/// A ZIP archive read from a seekable source. Opening reads the tail and the central directory
/// only; each member is streamed from the source when it is read.
#[derive(Debug)]
pub struct SeekArchive<R> {
    source: R,
    central_directory: Vec<u8>,
    cd_offset: u64,
    record_offsets: Vec<u32>,
    names: OnceLock<HashMap<Box<[u8]>, usize>>,
}

impl<R: Read + Seek> SeekArchive<R> {
    /// Open the archive in `source`.
    ///
    /// # Errors
    ///
    /// As [`crate::ZipArchive::new`], plus [`ZipError::Io`].
    pub fn new(mut source: R) -> Result<Self> {
        let len = source.seek(SeekFrom::End(0))?;
        let tail_len = len.min((END_OF_CENTRAL_DIRECTORY_LEN + MAX_COMMENT_LEN) as u64);
        source.seek(SeekFrom::Start(len - tail_len))?;
        let mut tail = vec![0; tail_len as usize];
        source.read_exact(&mut tail)?;
        let end = find_end_record(&tail, len)?;

        let cd_offset = u64::from(end.cd_offset);
        let cd_size = end.cd_size as usize;
        let mut central_directory = vec![0; cd_size];
        // Reuse the tail when it already holds the central directory.
        let tail_start = len - tail_len;
        if cd_offset >= tail_start {
            let at = (cd_offset - tail_start) as usize;
            central_directory.copy_from_slice(&tail[at..at + cd_size]);
        } else {
            source.seek(SeekFrom::Start(cd_offset))?;
            source.read_exact(&mut central_directory)?;
        }
        drop(tail);

        let mut record_offsets = Vec::with_capacity(usize::from(end.entries));
        walk_central_directory(
            &central_directory,
            cd_offset,
            usize::from(end.entries),
            |_, at| record_offsets.push(at as u32),
        )?;
        Ok(Self {
            source,
            central_directory,
            cd_offset,
            record_offsets,
            names: OnceLock::new(),
        })
    }

    /// Number of entries.
    #[must_use]
    pub fn len(&self) -> usize {
        self.record_offsets.len()
    }

    /// True when the archive has no entries.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.record_offsets.is_empty()
    }

    /// The entry at `index` in central directory order.
    ///
    /// # Panics
    ///
    /// If `index >= self.len()`.
    #[must_use]
    pub fn entry(&self, index: usize) -> Entry<'_> {
        let at = self.record_offsets[index] as usize;
        // The record was validated when the archive was opened.
        match Entry::parse(&self.central_directory[at..], self.cd_offset + at as u64) {
            Ok((entry, _)) => entry,
            Err(_) => unreachable!("central directory record validated at open"),
        }
    }

    /// The entries in central directory order.
    pub fn entries(&self) -> impl ExactSizeIterator<Item = Entry<'_>> + '_ {
        (0..self.len()).map(|i| self.entry(i))
    }

    /// Index of the first entry whose name is exactly `name`.
    ///
    /// The first call builds a name index, so repeated lookups take constant time.
    #[must_use]
    pub fn index_of(&self, name: &str) -> Option<usize> {
        let names = self
            .names
            .get_or_init(|| name_index(self.entries().map(|e| Box::from(e.name_bytes()))));
        names.get(name.as_bytes()).copied()
    }

    /// A streaming reader of the uncompressed data of the entry at `index`, reading from the
    /// source as it goes. Size, CRC-32 and any data descriptor are checked at the end, as for
    /// [`crate::ZipArchive::reader`].
    ///
    /// # Errors
    ///
    /// [`ZipError::Io`], a damaged local header or one that disagrees with the central
    /// directory ([`ZipError::Inconsistent`]), data that would run into the central directory,
    /// or [`ZipError::Unsupported`] for encrypted entries and unknown methods.
    ///
    /// # Panics
    ///
    /// If `index >= self.len()`.
    pub fn reader(&mut self, index: usize) -> Result<EntryReader<Take<BufReader<&mut R>>>> {
        let at = self.record_offsets[index] as usize;
        let (entry, _) = Entry::parse(&self.central_directory[at..], self.cd_offset + at as u64)?;
        let method = entry.extractable_method()?;
        self.source
            .seek(SeekFrom::Start(entry.local_header_offset()))?;
        let truncated = |e: std::io::Error| {
            if e.kind() == std::io::ErrorKind::UnexpectedEof {
                ZipError::Truncated("local header")
            } else {
                ZipError::Io(e)
            }
        };
        let mut header = [0u8; LOCAL_HEADER_LEN];
        self.source.read_exact(&mut header).map_err(truncated)?;
        // The central name has the same length (checked), so this is at most 65,535 bytes.
        let mut local_name = vec![0; entry.check_local_header(&header)?];
        self.source.read_exact(&mut local_name).map_err(truncated)?;
        let (data_offset, data_end) = entry.data_range(&header, &local_name, self.cd_offset)?;
        // The bytes after the member, where a data descriptor is read from.
        let descriptor = if entry.has_data_descriptor() {
            self.source.seek(SeekFrom::Start(data_end))?;
            let mut following = Vec::with_capacity(DATA_DESCRIPTOR_MAX_LEN);
            (&mut self.source)
                .take(DATA_DESCRIPTOR_MAX_LEN as u64)
                .read_to_end(&mut following)?;
            Some(following)
        } else {
            None
        };
        self.source.seek(SeekFrom::Start(data_offset))?;
        let raw = BufReader::new(&mut self.source).take(entry.compressed_size());
        EntryReader::new(raw, method, &entry, descriptor)
    }

    /// Read the whole uncompressed data of the entry at `index` and append it to `out`.
    ///
    /// # Errors
    ///
    /// As [`Self::reader`], plus [`ZipError::Corrupt`], [`ZipError::SizeMismatch`] and
    /// [`ZipError::CrcMismatch`].
    ///
    /// # Panics
    ///
    /// If `index >= self.len()`.
    pub fn read_into(&mut self, index: usize, out: &mut Vec<u8>) -> Result<()> {
        // The recorded size is untrusted. For a Stored member the stored data bounds the
        // output, so reserve at most that. The compressed methods expand by up to 32768:1
        // (zstd) or 1032:1 (deflate) of the stored size, so reserving their bound up front
        // would let a forged size drive a huge allocation; start small instead and let
        // `read_to_end` grow geometrically.
        let entry = self.entry(index);
        let stored = usize::try_from(entry.compressed_size()).unwrap_or(usize::MAX);
        let reserve = match entry.method() {
            Some(Method::Stored) => usize::try_from(entry.size())
                .unwrap_or(usize::MAX)
                .min(stored),
            _ => INITIAL_RESERVE,
        };
        let mut reader = self.reader(index)?;
        out.reserve(reserve);
        let start = out.len();
        if let Err(e) = reader.read_to_end(out) {
            out.truncate(start);
            return Err(e.into());
        }
        Ok(())
    }

    /// Give back the source.
    pub fn into_inner(self) -> R {
        self.source
    }
}
