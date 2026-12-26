//! Reading archives from a seekable source (for example a file) without loading the member data.
//!
//! The rules are those of [`crate::ZipArchive`] (see [`crate::read`]).

use std::collections::HashMap;
use std::io::{self, BufReader, Read, Seek, SeekFrom, Take};
use std::sync::OnceLock;

use crate::error::{Result, ZipError};
use crate::format::{CENTRAL_HEADER_LEN, LOCAL_HEADER_LEN, Method, u16_at};
use crate::read::{Entry, EntryReader, find_directory, index_order, name_index};
use crate::zstd::INITIAL_RESERVE;

/// Map a short read to [`ZipError::Truncated`].
fn short(what: &'static str) -> impl Fn(io::Error) -> ZipError {
    move |e| {
        if e.kind() == io::ErrorKind::UnexpectedEof {
            ZipError::Truncated(what)
        } else {
            ZipError::Io(e)
        }
    }
}

/// A ZIP archive read from a seekable source. Opening reads the tail and the central directory
/// only; each member is streamed from the source when it is read.
#[derive(Debug)]
pub struct SeekArchive<R> {
    source: R,
    len: u64,
    /// The central records, back to back.
    central_directory: Vec<u8>,
    /// Position of the central directory in the archive.
    cd_offset: u64,
    /// Bytes prepended to the archive.
    shift: u64,
    /// Position in `central_directory` of each entry's record, in index order.
    record_offsets: Vec<usize>,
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
        let dir = find_directory(len, &mut |at, buf: &mut [u8]| {
            source.seek(SeekFrom::Start(at))?;
            source.read_exact(buf).map_err(short("archive"))
        })?;
        // Every record takes at least 46 bytes: a count the data cannot hold fails before
        // anything is read.
        if dir.entries > len.saturating_sub(dir.offset) / CENTRAL_HEADER_LEN as u64 {
            return Err(ZipError::Truncated("central directory"));
        }
        source.seek(SeekFrom::Start(dir.offset))?;
        let mut reader = BufReader::new(&mut source);
        let mut central_directory = Vec::new();
        let mut starts = Vec::new();
        for _ in 0..dir.entries {
            let at = central_directory.len();
            starts.push(at);
            central_directory.resize(at + CENTRAL_HEADER_LEN, 0);
            reader
                .read_exact(&mut central_directory[at..])
                .map_err(short("central directory"))?;
            let fixed = &central_directory[at..];
            let variable = usize::from(u16_at(fixed, 28))
                + usize::from(u16_at(fixed, 30))
                + usize::from(u16_at(fixed, 32));
            let end = central_directory.len() + variable;
            let filled = central_directory.len();
            central_directory.resize(end, 0);
            reader
                .read_exact(&mut central_directory[filled..])
                .map_err(short("central directory"))?;
        }
        drop(reader);
        let mut entries = Vec::with_capacity(starts.len());
        for &at in &starts {
            let (entry, _) =
                Entry::parse(&central_directory[at..], dir.offset + at as u64, dir.shift)?;
            entries.push(entry);
        }
        let record_offsets = index_order(&entries)?
            .into_iter()
            .map(|i| starts[i])
            .collect();
        Ok(Self {
            source,
            len,
            central_directory,
            cd_offset: dir.offset,
            shift: dir.shift,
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

    /// The entry at `index` in index order (by start disk and local header offset).
    ///
    /// # Panics
    ///
    /// If `index >= self.len()`.
    #[must_use]
    pub fn entry(&self, index: usize) -> Entry<'_> {
        let at = self.record_offsets[index];
        // The record was validated when the archive was opened.
        match Entry::parse(
            &self.central_directory[at..],
            self.cd_offset + at as u64,
            self.shift,
        ) {
            Ok((entry, _)) => entry,
            Err(_) => unreachable!("central directory record validated at open"),
        }
    }

    /// The entries in index order.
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
    /// source as it goes. Size and CRC-32 are checked at the end, as for
    /// [`crate::ZipArchive::reader`].
    ///
    /// # Errors
    ///
    /// As [`crate::ZipArchive::reader`], plus [`ZipError::Io`].
    ///
    /// # Panics
    ///
    /// If `index >= self.len()`.
    pub fn reader(&mut self, index: usize) -> Result<EntryReader<Take<BufReader<&mut R>>>> {
        let at = self.record_offsets[index];
        let (entry, _) = Entry::parse(
            &self.central_directory[at..],
            self.cd_offset + at as u64,
            self.shift,
        )?;
        self.source
            .seek(SeekFrom::Start(entry.local_header_offset()))?;
        let mut fixed = [0u8; LOCAL_HEADER_LEN];
        self.source
            .read_exact(&mut fixed)
            .map_err(short("local header"))?;
        let name_len = usize::from(u16_at(&fixed, 26));
        let mut variable = vec![0; name_len + usize::from(u16_at(&fixed, 28))];
        self.source
            .read_exact(&mut variable)
            .map_err(short("local header"))?;
        entry.check_local_header(&fixed, &variable[name_len..])?;
        let method = entry.decodable_method()?;
        let data_start = entry.local_header_offset() + (LOCAL_HEADER_LEN + variable.len()) as u64;
        let readable = entry.readable_len(data_start, self.len);
        self.source.seek(SeekFrom::Start(data_start))?;
        let raw = BufReader::new(&mut self.source).take(readable);
        Ok(EntryReader::new(raw, method, &entry))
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
        // output, so reserve at most that; the compressed methods start small and grow.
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
