//! A design package opened from an archive, as Fusion's package layer rebuilds it: a folder
//! tree holding every file's data, which it saves again breadth first.
//!
//! Opening reads every entry in index order (local header order):
//!
//! * An entry is a folder when its attributes say so — hosts 0, 6, 11 and 15 by the DOS
//!   directory bit, host 3 by the Unix mode bit `0x4000` alone, hosts 7 and 20 by the DOS bit
//!   too — or when its decoded name ends in `/` or `\` and either its compressed size or its
//!   whole external attribute field is 0. Other hosts go by the name alone.
//! * Names are decoded ([`crate::names`]), `/` becomes `\`, and the name stops at its first
//!   NUL (after the folder test, which sees the whole name).
//! * Every file is read and checked; one bad file fails the whole open. A file whose method is
//!   not read keeps its declared size, as zeros. Folder entries are never read.
//!
//! The tree is then built from two lists in index order, folders and files:
//!
//! 1. The folders, by full name, are sorted once with `std::sort` as the Microsoft C++ library
//!    implements it, comparing names case-insensitively ([`CaseFolding`]).
//! 2. Each file joins the first folder whose name does not sort below its folder part (the name
//!    up to and including its last `\`), equal or not; when every folder sorts below it, a new
//!    folder with that name is added and the folders are sorted again. A file without `\` joins
//!    the root. Inside a folder a file is known by the rest of its name; a later file whose name
//!    matches an earlier one's case-insensitively is dropped.
//! 3. The folders, from the last in sorted order to the first, join their parents: a folder
//!    with no `\` before its last character joins the root, the others the first folder among
//!    the ones sorted before them whose name does not sort below their parent part. A folder's
//!    name loses its last character (taken to be the trailing slash). When no earlier folder
//!    qualifies, the folder is lost with everything in it. A folder whose name matches a
//!    sibling's case-insensitively is lost with everything in it too.
//!
//! Sibling folders therefore come out in descending order of their full names, and files in
//! archive order. A folder part of 260 or more UTF-16 units, and a folder name of fewer than
//! two, make Fusion stop the process; [`Package::open`] refuses such archives.

use std::borrow::Cow;
use std::collections::{HashSet, VecDeque};
use std::io::Write;

use crate::codepages::CodePages;
use crate::error::{Result, ZipError};
use crate::format::{DosDateTime, Method};
use crate::msvc_sort;
use crate::read::{Entry, ZipArchive};
use crate::write::{PackageEntry, WriterOptions, ZipWriter};

/// Folder parts (up to and including the last `\`) of this many UTF-16 units or more stop the
/// process.
pub const MAX_FOLDER_PART: usize = 260;

/// Longest member name a save writes, in UTF-16 units (a folder's trailing `\` included).
pub const MAX_NAME: usize = 259;

/// The original index of a folder created while opening: none.
const NO_ORIGIN: u32 = u32::MAX;

const BACKSLASH: u16 = b'\\' as u16;
const SLASH: u16 = b'/' as u16;
const DOS_DIRECTORY: u32 = 0x10;
const UNIX_DIRECTORY_BIT: u32 = 0x4000;

/// How names are compared without regard to case.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[non_exhaustive]
pub enum CaseFolding {
    /// The C runtime's default ("C") locale: only `A`–`Z` fold, to lower case.
    #[default]
    Ascii,
}

impl CaseFolding {
    /// One UTF-16 unit as the wide case-insensitive comparison folds it.
    fn wide(self, unit: u16) -> u16 {
        match self {
            Self::Ascii => ascii_lower(unit),
        }
    }

    /// One UTF-16 unit as the narrow `tolower` folds it for a folder's file lookup.
    fn narrow(self, unit: u16) -> u16 {
        match self {
            Self::Ascii => ascii_lower(unit),
        }
    }

    /// True when `a` sorts before `b`.
    fn less(self, a: &[u16], b: &[u16]) -> bool {
        a.iter()
            .map(|&u| self.wide(u))
            .lt(b.iter().map(|&u| self.wide(u)))
    }

    fn equal(self, a: &[u16], b: &[u16]) -> bool {
        a.len() == b.len() && a.iter().zip(b).all(|(&x, &y)| self.wide(x) == self.wide(y))
    }
}

const fn ascii_lower(unit: u16) -> u16 {
    if unit >= b'A' as u16 && unit <= b'Z' as u16 {
        unit + 32
    } else {
        unit
    }
}

/// Settings of the system a package is opened on.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct OpenOptions {
    /// The system ANSI and OEM code pages names are decoded with.
    pub pages: CodePages,
    /// How names are compared without regard to case.
    pub case: CaseFolding,
}

/// A file's contents.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum FileData<'a> {
    /// The member's checked data.
    Bytes(Cow<'a, [u8]>),
    /// A member whose method is not read: its declared size, as zeros.
    Zeros(u64),
}

impl FileData<'_> {
    /// Length in bytes.
    #[must_use]
    pub fn len(&self) -> u64 {
        match self {
            Self::Bytes(b) => b.len() as u64,
            Self::Zeros(n) => *n,
        }
    }

    /// True when the data is empty.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }
}

/// A folder of a package.
#[derive(Clone, Debug)]
pub struct Folder {
    /// Full name while the tree is built; its own name afterwards.
    name: Vec<u16>,
    folders: Vec<usize>,
    files: Vec<usize>,
    keys: HashSet<Vec<u16>>,
    /// Index of the entry it was read from, or [`NO_ORIGIN`].
    origin: u32,
}

impl Folder {
    fn new(name: Vec<u16>, origin: u32) -> Self {
        Self {
            name,
            origin,
            folders: Vec::new(),
            files: Vec::new(),
            keys: HashSet::new(),
        }
    }

    /// The folder's name (empty for the root).
    #[must_use]
    pub fn name(&self) -> String {
        String::from_utf16_lossy(&self.name)
    }

    /// The folder's own name as UTF-16 units.
    #[must_use]
    pub fn name_units(&self) -> &[u16] {
        &self.name
    }

    /// Child folders, as indices for [`Package::folder`], in order.
    #[must_use]
    pub fn folders(&self) -> &[usize] {
        &self.folders
    }

    /// Files, as indices for [`Package::file`], in order.
    #[must_use]
    pub fn files(&self) -> &[usize] {
        &self.files
    }
}

/// A file of a package.
#[derive(Clone, Debug)]
pub struct PackageFile<'a> {
    name: Vec<u16>,
    data: FileData<'a>,
    /// Index of the entry it was read from.
    origin: u32,
}

impl<'a> PackageFile<'a> {
    /// The file's name inside its folder.
    #[must_use]
    pub fn name(&self) -> String {
        String::from_utf16_lossy(&self.name)
    }

    /// The file's name as UTF-16 units.
    #[must_use]
    pub fn name_units(&self) -> &[u16] {
        &self.name
    }

    /// The file's contents.
    #[must_use]
    pub const fn data(&self) -> &FileData<'a> {
        &self.data
    }
}

/// One member of a package in save order.
#[derive(Clone, Debug)]
pub struct PackageMember<'p, 'a> {
    /// Path from the root as UTF-16 units, folders joined with `\`; a folder's path ends
    /// with `\`.
    pub path: Vec<u16>,
    /// The file, or `None` for a folder.
    pub file: Option<&'p PackageFile<'a>>,
}

/// A package opened from an archive (see the module docs).
#[derive(Clone, Debug)]
pub struct Package<'a> {
    folders: Vec<Folder>,
    files: Vec<PackageFile<'a>>,
    case: CaseFolding,
}

impl<'a> Package<'a> {
    /// Index of the root folder.
    pub const ROOT: usize = 0;

    /// Open the package in `archive` on an English-language system.
    ///
    /// # Errors
    ///
    /// As [`Self::open_with`].
    pub fn open(archive: &ZipArchive<'a>) -> Result<Self> {
        Self::open_with(archive, OpenOptions::default())
    }

    /// Open the package in `archive` on a system with `options`.
    ///
    /// # Errors
    ///
    /// Any error reading a file other than [`ZipError::UnsupportedMethod`], and
    /// [`ZipError::PackageRefused`] for the names Fusion stops on.
    pub fn open_with(archive: &ZipArchive<'a>, options: OpenOptions) -> Result<Self> {
        let case = options.case;
        let mut package = Self {
            folders: vec![Folder::new(Vec::new(), NO_ORIGIN)],
            files: Vec::new(),
            case,
        };
        let mut sorted = Vec::new();
        let mut files = Vec::new();
        for (index, entry) in archive.entries().iter().enumerate() {
            let origin = u32::try_from(index).unwrap_or(NO_ORIGIN);
            let mut name: Vec<u16> = entry
                .decoded_name_with(options.pages)
                .encode_utf16()
                .map(|u| if u == SLASH { BACKSLASH } else { u })
                .collect();
            let folder = is_folder(entry, &name);
            if let Some(nul) = name.iter().position(|&u| u == 0) {
                name.truncate(nul);
            }
            if folder {
                sorted.push(package.folders.len());
                package.folders.push(Folder::new(name, origin));
            } else {
                files.push((name, read(archive, entry)?, origin));
            }
        }
        let mut less =
            |a: &usize, b: &usize| case.less(&package.folders[*a].name, &package.folders[*b].name);
        msvc_sort::sort(&mut sorted, &mut less);

        for (name, data, origin) in files {
            let Some(k) = name.iter().rposition(|&u| u == BACKSLASH) else {
                package.add_file(Self::ROOT, name, data, origin);
                continue;
            };
            check_folder_part(k)?;
            let key = &name[..=k];
            let at = sorted.partition_point(|&f| case.less(&package.folders[f].name, key));
            let folder = if at == sorted.len() {
                let id = package.folders.len();
                package.folders.push(Folder::new(key.to_vec(), NO_ORIGIN));
                sorted.push(id);
                let mut less = |a: &usize, b: &usize| {
                    case.less(&package.folders[*a].name, &package.folders[*b].name)
                };
                msvc_sort::sort(&mut sorted, &mut less);
                id
            } else {
                sorted[at]
            };
            package.add_file(folder, name[k + 1..].to_vec(), data, origin);
        }

        for i in (0..sorted.len()).rev() {
            let id = sorted[i];
            let full = &package.folders[id].name;
            let len = full.len();
            if len < 2 {
                return Err(ZipError::PackageRefused(
                    "folder name shorter than two characters",
                ));
            }
            let parent = match full[..len - 1].iter().rposition(|&u| u == BACKSLASH) {
                None => Some((Self::ROOT, 0)),
                Some(k) => {
                    check_folder_part(k)?;
                    let key = &full[..=k];
                    let at =
                        sorted[..i].partition_point(|&f| case.less(&package.folders[f].name, key));
                    // A parent created here is never attached: the folder is lost.
                    (at < i).then(|| (sorted[at], k + 1))
                }
            };
            let Some((parent, start)) = parent else {
                continue;
            };
            let leaf = full[start..len - 1].to_vec();
            let taken = package.folders[parent]
                .folders
                .iter()
                .any(|&c| case.equal(&package.folders[c].name, &leaf));
            if !taken {
                package.folders[id].name = leaf;
                package.folders[parent].folders.push(id);
            }
        }
        Ok(package)
    }

    fn add_file(&mut self, folder: usize, name: Vec<u16>, data: FileData<'a>, origin: u32) {
        let key: Vec<u16> = name.iter().map(|&u| self.case.narrow(u)).collect();
        if self.folders[folder].keys.insert(key) {
            self.folders[folder].files.push(self.files.len());
            self.files.push(PackageFile { name, data, origin });
        }
    }

    /// The folder at `index` ([`Self::ROOT`] for the root).
    #[must_use]
    pub fn folder(&self, index: usize) -> &Folder {
        &self.folders[index]
    }

    /// The file at `index`.
    #[must_use]
    pub fn file(&self, index: usize) -> &PackageFile<'a> {
        &self.files[index]
    }

    /// Every folder (the root excluded) and file reachable from the root, in the order a save
    /// writes them: the folders breadth first, then the files of each folder in the same order.
    /// A path joins the names from the root down, each followed by `\` (a file's own name by
    /// nothing); an empty name adds nothing, not even its `\`.
    #[must_use]
    pub fn members(&self) -> Vec<PackageMember<'_, 'a>> {
        self.walk()
            .into_iter()
            .map(|(path, file, _)| PackageMember {
                path,
                file: file.map(|f| &self.files[f]),
            })
            .collect()
    }

    /// [`Self::members`] as `(path, file index, origin)`.
    fn walk(&self) -> Vec<(Vec<u16>, Option<usize>, u32)> {
        let mut levels = vec![(Self::ROOT, Vec::new())];
        let mut queue = VecDeque::from([(Self::ROOT, Vec::<u16>::new())]);
        let mut out = Vec::new();
        while let Some((id, path)) = queue.pop_front() {
            for &child in &self.folders[id].folders {
                let folder = &self.folders[child];
                let mut p = path.clone();
                if !folder.name.is_empty() {
                    p.extend_from_slice(&folder.name);
                    p.push(BACKSLASH);
                }
                out.push((p.clone(), None, folder.origin));
                levels.push((child, p.clone()));
                queue.push_back((child, p));
            }
        }
        for (id, path) in levels {
            for &f in &self.folders[id].files {
                let mut p = path.clone();
                p.extend_from_slice(&self.files[f].name);
                out.push((p, Some(f), self.files[f].origin));
            }
        }
        out
    }

    /// Save the package as Fusion does, compressing files longer than
    /// [`crate::STORED_MAX_SIZE`] bytes with `method` (see [`crate::archive_method_for_path`]).
    ///
    /// Members go in [`Self::members`] order, each timestamped when it is added. A path is
    /// written with `/` for `\`, without leading separators; then:
    ///
    /// * A member whose original entry index (its low 16 bits; a folder created while
    ///   opening has none, which reads as 65535) names a member already written whose name
    ///   matches its path without regard to case is not added again: a folder is skipped and a
    ///   file replaces that member's data in place.
    /// * A path longer than [`MAX_NAME`] UTF-16 units is written empty, unless such a member
    ///   is already written at its index, which stops Fusion ([`ZipError::PackageRefused`]).
    /// * An empty folder name is written as `/`, an empty file name as `file<N>`, `N` being
    ///   the member's index in the new archive.
    /// * A file whose path ends in `\` (its own name is empty) is written as a folder entry
    ///   with a file's attributes, without its data.
    ///
    /// # Errors
    ///
    /// [`ZipError::PackageRefused`], or any error writing the archive.
    pub fn write<W: Write>(&self, out: W, options: WriterOptions, method: Method) -> Result<W> {
        let mut planned: Vec<Planned<'_, 'a>> = Vec::new();
        for (path, file, origin) in self.walk() {
            let path = (path.len() <= MAX_NAME).then_some(path);
            let slot = usize::from(origin as u16);
            let mut replace = None;
            if let Some(existing) = planned.get(slot) {
                let Some(path) = &path else {
                    return Err(ZipError::PackageRefused(
                        "member name of 260 or more characters",
                    ));
                };
                if self.case.equal(&existing.name, path) {
                    if file.is_none() {
                        continue;
                    }
                    replace = Some(slot);
                }
            }
            let index = replace.unwrap_or(planned.len());
            let item = Planned::new(
                path.unwrap_or_default(),
                file.map(|f| &self.files[f].data),
                index,
                options.clock.now(),
            );
            match replace {
                Some(slot) => planned[slot] = item,
                None => planned.push(item),
            }
        }
        let mut writer = ZipWriter::new(out, options);
        writer.set_method(method);
        for item in &planned {
            let name = String::from_utf16_lossy(&item.name).replace('\\', "/");
            let zeros;
            let kind = match item.data {
                None => PackageEntry::Folder {
                    file_attributes: false,
                },
                Some(_) if item.name.last() == Some(&BACKSLASH) => PackageEntry::Folder {
                    file_attributes: true,
                },
                Some(FileData::Bytes(b)) => PackageEntry::File(b),
                Some(FileData::Zeros(n)) => {
                    let n = usize::try_from(*n).map_err(|_| ZipError::TooLarge("member size"))?;
                    zeros = vec![0; n];
                    PackageEntry::File(&zeros)
                }
            };
            writer.add_package_entry(&name, kind, item.modified)?;
        }
        writer.finish()
    }

    /// [`Self::write`] into a new buffer.
    ///
    /// # Errors
    ///
    /// As [`Self::write`].
    pub fn to_vec(&self, options: WriterOptions, method: Method) -> Result<Vec<u8>> {
        self.write(Vec::new(), options, method)
    }
}

/// One member of a package being saved.
struct Planned<'p, 'a> {
    /// The stored name, with `\` separators.
    name: Vec<u16>,
    /// The file's data, or `None` for a folder.
    data: Option<&'p FileData<'a>>,
    modified: DosDateTime,
}

impl<'p, 'a> Planned<'p, 'a> {
    /// The member for `path`, written at `index` of the new archive.
    fn new(
        mut name: Vec<u16>,
        data: Option<&'p FileData<'a>>,
        index: usize,
        modified: DosDateTime,
    ) -> Self {
        let folder = data.is_none();
        if !(folder && name == [BACKSLASH]) {
            let lead = name
                .iter()
                .take_while(|&&u| u == BACKSLASH || u == SLASH)
                .count();
            name.drain(..lead);
        }
        if name.is_empty() {
            name = if folder {
                vec![BACKSLASH]
            } else {
                format!("file{index}").encode_utf16().collect()
            };
        }
        Self {
            name,
            data,
            modified,
        }
    }
}

fn check_folder_part(separator: usize) -> Result<()> {
    if separator + 1 >= MAX_FOLDER_PART {
        Err(ZipError::PackageRefused(
            "folder part of 260 or more characters",
        ))
    } else {
        Ok(())
    }
}

/// True when the reader takes `entry`, whose decoded name is `name`, for a folder.
fn is_folder(entry: &Entry<'_>, name: &[u16]) -> bool {
    let attributes = entry.external_attributes();
    let by_name = matches!(name.last(), Some(&(SLASH | BACKSLASH)));
    let by_attributes = match entry.host_system() {
        0 | 6 | 7 | 11 | 15 | 20 => attributes & DOS_DIRECTORY != 0,
        3 => (attributes >> 16) & UNIX_DIRECTORY_BIT != 0,
        _ => return by_name,
    };
    by_attributes || (by_name && (entry.compressed_size() == 0 || attributes == 0))
}

fn read<'a>(archive: &ZipArchive<'a>, entry: &Entry<'_>) -> Result<FileData<'a>> {
    match archive.read(entry) {
        Ok(data) => Ok(FileData::Bytes(data)),
        Err(ZipError::UnsupportedMethod(_)) => Ok(FileData::Zeros(entry.size())),
        Err(e) => Err(e),
    }
}
