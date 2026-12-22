//! Member order of a design archive, and a builder that writes members in that order.
//!
//! Fusion keeps a package as a folder tree in memory. A folder or file joins its parent's list
//! when it is first created; creating it again keeps its place. On save the tree is written
//! breadth first, in two passes:
//!
//! 1. every folder entry, level by level: the top-level folders (the sub-assets), then all of
//!    their child folders, then the grandchildren, and so on, each folder's children in their
//!    list order;
//! 2. every file, walking the folders in the same order starting at the root: the top-level
//!    files first, then the files directly in each sub-asset (normally its `Manifest.dat`),
//!    then those of every second-level folder, and so on.
//!
//! So nothing is sorted on a new save: the order inside a folder is the order in which the
//! save created its members ([`member_order`]). Files deep in the tree — the `OGS.BlobFolder`
//! geometry cache, four levels down — come after every shallower file of every sub-asset.
//!
//! A package opened from an existing archive and saved again rebuilds its tree from the
//! archive instead ([`reopened_member_order`]): files keep the archive's order inside their
//! folder, while sibling folders end up in descending order of their full paths compared
//! without regard to case.

use std::borrow::Cow;
use std::collections::{HashMap, VecDeque};
use std::io::Write;

use crate::error::Result;
use crate::format::Method;
use crate::write::{WriterOptions, ZipWriter, entry_name};
use crate::zstd::ZstdOptions;

/// Initial capacity of [`ArchiveBuilder::to_vec`]'s output buffer. The buffer grows as the
/// archive is written; the cap keeps a handful of deeply nested names — whose auto-added parent
/// folders contribute header bytes growing with the sum of all their prefix lengths — from
/// pre-reserving a buffer far larger than the archive.
const START_CAPACITY: usize = 1 << 20;

/// The folder path (`A/B/`) of the folder holding the member called `name`, or `None` for a
/// top-level member.
fn parent_folder(name: &str) -> Option<&str> {
    let body = name.strip_suffix('/').unwrap_or(name);
    body.rfind('/').map(|i| &name[..=i])
}

/// A package's folder tree: each folder's child folders and files in list order, and the
/// indices of the names that are its own entries.
struct Tree<'n> {
    /// Folder path (`""` for the root) to node.
    ids: HashMap<&'n str, usize>,
    children: Vec<Vec<usize>>,
    files: Vec<Vec<usize>>,
    entries: Vec<Vec<usize>>,
}

impl<'n> Tree<'n> {
    fn new() -> Self {
        Self {
            ids: HashMap::from([("", 0)]),
            children: vec![Vec::new()],
            files: vec![Vec::new()],
            entries: vec![Vec::new()],
        }
    }

    /// The node of folder `path` (ending with `/`, or `""` for the root), created with its
    /// missing parents — each appended to its parent's list — when it does not exist yet.
    fn folder(&mut self, path: &'n str) -> usize {
        if let Some(&id) = self.ids.get(path) {
            return id;
        }
        let parent = self.folder(parent_folder(path).unwrap_or(""));
        let id = self.attach(path);
        self.children[parent].push(id);
        id
    }

    /// A new node for `path`, not yet in any parent's list.
    fn attach(&mut self, path: &'n str) -> usize {
        let id = self.children.len();
        self.ids.insert(path, id);
        self.children.push(Vec::new());
        self.files.push(Vec::new());
        self.entries.push(Vec::new());
        id
    }

    /// Add the member at `index` of `names`: a folder entry or a file of its folder.
    fn add(&mut self, index: usize, name: &'n str) {
        if name.ends_with('/') {
            let id = self.folder(name);
            self.entries[id].push(index);
        } else {
            let parent = self.folder(parent_folder(name).unwrap_or(""));
            self.files[parent].push(index);
        }
    }

    /// The breadth-first write order: every folder entry, then every file.
    fn order(&self, len: usize) -> Vec<usize> {
        let mut levels = Vec::with_capacity(self.children.len());
        let mut queue = VecDeque::from([0]);
        while let Some(id) = queue.pop_front() {
            levels.push(id);
            queue.extend(self.children[id].iter().copied());
        }
        let mut order = Vec::with_capacity(len);
        for &id in &levels {
            order.extend_from_slice(&self.entries[id]);
        }
        for &id in &levels {
            order.extend_from_slice(&self.files[id]);
        }
        order
    }
}

/// The order in which Fusion writes a new package whose members were created in the order of
/// `names` (folders end with `/`): a permutation of `0..names.len()`, giving for each output
/// position the index of the member to write there.
///
/// Folders a name implies but that have no entry of their own take their place in the tree
/// where they are first needed; Fusion writes an entry for every folder (as
/// [`ArchiveBuilder`] does). A name given twice keeps both entries, next to each other.
#[must_use]
pub fn member_order<S: AsRef<str>>(names: &[S]) -> Vec<usize> {
    let mut tree = Tree::new();
    for (i, name) in names.iter().enumerate() {
        tree.add(i, name.as_ref());
    }
    tree.order(names.len())
}

/// The order in which Fusion writes a package it opened from an archive holding `names` (in
/// archive order) and saved again: a permutation of `0..names.len()`.
///
/// Files keep their archive order inside their folder. Folders, the ones implied by names
/// included, are sorted by full path compared as lower case, then attached to their parents
/// from the last to the first, so sibling folders come out in descending order.
#[must_use]
pub fn reopened_member_order<S: AsRef<str>>(names: &[S]) -> Vec<usize> {
    let mut folders: Vec<&str> = Vec::new();
    let mut seen: HashMap<&str, ()> = HashMap::new();
    for name in names {
        let name = name.as_ref();
        let mut folder = if name.ends_with('/') {
            Some(name)
        } else {
            parent_folder(name)
        };
        while let Some(path) = folder {
            if seen.insert(path, ()).is_some() {
                break;
            }
            folders.push(path);
            folder = parent_folder(path);
        }
    }
    folders.sort_by_cached_key(|path| path.to_lowercase());
    let mut tree = Tree::new();
    let ids: Vec<usize> = folders.iter().map(|path| tree.attach(path)).collect();
    for (&path, &id) in folders.iter().zip(&ids).rev() {
        let parent = tree.ids[parent_folder(path).unwrap_or("")];
        tree.children[parent].push(id);
    }
    for (i, name) in names.iter().enumerate() {
        tree.add(i, name.as_ref());
    }
    tree.order(names.len())
}

#[derive(Clone, Debug)]
struct Member<'d> {
    name: Cow<'d, str>,
    data: Option<&'d [u8]>,
}

/// Collects the folders and files of a new package in creation order and writes them in
/// Fusion's order ([`member_order`]).
///
/// Data is borrowed, not copied. A member whose parent folders were not added gets them added
/// where they are first needed (Fusion writes an entry for every folder). Names are checked
/// when added, with backslashes turned into `/`.
#[derive(Clone, Debug)]
pub struct ArchiveBuilder<'d> {
    members: Vec<Member<'d>>,
    index: HashMap<Cow<'d, str>, usize>,
    method: Method,
    zstd_options: ZstdOptions,
}

impl Default for ArchiveBuilder<'_> {
    fn default() -> Self {
        Self {
            members: Vec::new(),
            index: HashMap::new(),
            method: Method::Deflated,
            zstd_options: ZstdOptions::default(),
        }
    }
}

impl<'d> ArchiveBuilder<'d> {
    /// An empty builder for a Deflate archive.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// The archive's method, used for files longer than
    /// [`STORED_MAX_SIZE`](crate::STORED_MAX_SIZE) bytes.
    #[must_use]
    pub const fn method(&self) -> Method {
        self.method
    }

    /// Set the archive's method ([`archive_method_for_extension`](crate::archive_method_for_extension)
    /// gives Fusion's choice for a file name).
    pub fn set_method(&mut self, method: Method) {
        self.method = method;
    }

    /// The zstd parameters [`write`](Self::write) passes to its writer.
    #[must_use]
    pub const fn zstd_options(&self) -> &ZstdOptions {
        &self.zstd_options
    }

    /// Set the zstd parameters passed to the writer by [`write`](Self::write).
    pub fn set_zstd_options(&mut self, options: ZstdOptions) {
        self.zstd_options = options;
    }

    /// Number of members, including folders added automatically.
    #[must_use]
    pub fn len(&self) -> usize {
        self.members.len()
    }

    /// True when nothing has been added.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.members.is_empty()
    }

    /// Add a folder (`name` ends with `/`), and any of its missing parent folders. Adding a
    /// folder that is already present (for example added automatically) keeps its place.
    ///
    /// # Errors
    ///
    /// [`ZipError::InvalidName`](crate::ZipError::InvalidName) for a malformed name.
    pub fn add_folder(&mut self, name: &'d str) -> Result<()> {
        let name = entry_name(name, true)?;
        self.add_parents(name.clone());
        if !self.index.contains_key(&name) {
            self.push(name, None);
        }
        Ok(())
    }

    /// Add a file and any of its missing parent folders. Adding a file that is already present
    /// replaces its data and keeps its place.
    ///
    /// # Errors
    ///
    /// [`ZipError::InvalidName`](crate::ZipError::InvalidName) for a malformed name.
    pub fn add_file(&mut self, name: &'d str, data: &'d [u8]) -> Result<()> {
        let name = entry_name(name, false)?;
        if let Some(&i) = self.index.get(&name) {
            self.members[i].data = Some(data);
            return Ok(());
        }
        self.add_parents(name.clone());
        self.push(name, Some(data));
        Ok(())
    }

    fn add_parents(&mut self, name: Cow<'d, str>) {
        // Every folder present already has all its parents, so only the missing tail of the
        // chain (deepest first, until a present folder) needs adding, shallowest first.
        let body = name.strip_suffix('/').unwrap_or(&name);
        let missing: Vec<usize> = body
            .rmatch_indices('/')
            .map(|(i, _)| i)
            .take_while(|&i| !self.index.contains_key(&name[..=i]))
            .collect();
        for &i in missing.iter().rev() {
            let parent = match &name {
                Cow::Borrowed(s) => Cow::Borrowed(&s[..=i]),
                Cow::Owned(s) => Cow::Owned(s[..=i].to_owned()),
            };
            self.push(parent, None);
        }
    }

    fn push(&mut self, name: Cow<'d, str>, data: Option<&'d [u8]>) {
        self.index.insert(name.clone(), self.members.len());
        self.members.push(Member { name, data });
    }

    /// Member names in the order they will be written.
    #[must_use]
    pub fn ordered_names(&self) -> Vec<&str> {
        let names: Vec<&str> = self.members.iter().map(|m| m.name.as_ref()).collect();
        member_order(&names).into_iter().map(|i| names[i]).collect()
    }

    /// Write the archive to `out` and return it.
    ///
    /// # Errors
    ///
    /// [`ZipError::TooLarge`](crate::ZipError::TooLarge) or
    /// [`ZipError::Io`](crate::ZipError::Io).
    pub fn write<W: Write>(&self, out: W, options: WriterOptions) -> Result<W> {
        let names: Vec<&str> = self.members.iter().map(|m| m.name.as_ref()).collect();
        let mut writer = ZipWriter::new(out, options);
        writer.set_method(self.method);
        writer.set_zstd_options(self.zstd_options);
        for i in member_order(&names) {
            let member = &self.members[i];
            match member.data {
                None => writer.add_directory(&member.name)?,
                Some(data) => writer.add_file(&member.name, data)?,
            }
        }
        writer.finish()
    }

    /// Write the archive into a new buffer. The buffer starts at a modest capacity (at most
    /// [`START_CAPACITY`]) and grows as the archive is written.
    ///
    /// # Errors
    ///
    /// [`ZipError::TooLarge`](crate::ZipError::TooLarge).
    pub fn to_vec(&self, options: WriterOptions) -> Result<Vec<u8>> {
        let capacity = self
            .members
            .iter()
            .map(|m| 76 + 2 * m.name.len() + m.data.map_or(0, <[u8]>::len))
            .fold(22, usize::saturating_add)
            .min(u32::MAX as usize)
            .min(START_CAPACITY);
        self.write(Vec::with_capacity(capacity), options)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn new_packages_are_written_breadth_first_in_creation_order() {
        let names = [
            "Z/",
            "Z/b/",
            "Z/b/c/",
            "Z/b/c/d/",
            "Z/b/c/d/deep.bin",
            "Z/Manifest.dat",
            "A/",
            "A/x/",
            "A/x/f.bin",
            "Manifest.dat",
            "Z/b/g.bin",
            "Properties.dat",
        ];
        let order: Vec<&str> = member_order(&names).into_iter().map(|i| names[i]).collect();
        assert_eq!(
            order,
            [
                "Z/",
                "A/",
                "Z/b/",
                "A/x/",
                "Z/b/c/",
                "Z/b/c/d/",
                "Manifest.dat",
                "Properties.dat",
                "Z/Manifest.dat",
                "Z/b/g.bin",
                "A/x/f.bin",
                "Z/b/c/d/deep.bin",
            ]
        );
    }

    #[test]
    fn implied_folders_take_their_place_where_first_needed() {
        // "A/q/" is implied by the first file before "A/p/" is added.
        let names = ["A/", "A/q/f", "A/p/", "A/p/g"];
        assert_eq!(member_order(&names), [0, 2, 1, 3]);
    }

    #[test]
    fn reopened_packages_list_sibling_folders_in_descending_order() {
        let names = [
            "S/", "S/B/", "S/d/", "S/A/", "S/B/1", "S/d/2", "S/A/3", "S/A/0",
        ];
        let order: Vec<&str> = reopened_member_order(&names)
            .into_iter()
            .map(|i| names[i])
            .collect();
        assert_eq!(
            order,
            [
                "S/", "S/d/", "S/B/", "S/A/", "S/d/2", "S/B/1", "S/A/3", "S/A/0"
            ]
        );
    }

    #[test]
    fn reopened_packages_sort_implied_folders_too() {
        // "T/" and "T/Previews/" exist only through the file names.
        let names = [
            "T/Previews/p.png",
            "T/Breps/b.smb",
            "T/Manifest.dat",
            "Manifest.dat",
        ];
        let order: Vec<&str> = reopened_member_order(&names)
            .into_iter()
            .map(|i| names[i])
            .collect();
        assert_eq!(
            order,
            [
                "Manifest.dat",
                "T/Manifest.dat",
                "T/Previews/p.png",
                "T/Breps/b.smb"
            ]
        );
    }
}
