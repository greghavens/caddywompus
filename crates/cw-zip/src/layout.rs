//! Member order of a design archive, and a builder that writes members in that order.
//!
//! Fusion writes, in this order:
//!
//! 1. the sub-asset folders (`<SubAsset>/`),
//! 2. the folders nested in them, grouped by sub-asset,
//! 3. the top-level files: `Manifest.dat`, `Properties.dat`, `ComponentReferenceData.json`,
//! 4. each sub-asset's `Manifest.dat`,
//! 5. the remaining files, grouped by sub-asset.
//!
//! Sub-assets appear in the same order in every group. Inside a group (nested folders of one
//! sub-asset, files of one sub-asset) Fusion's order varies between saves of similar documents
//! and follows no visible rule, so [`member_order`] keeps the caller's order there.
//!
//! One exception: members strictly inside an `OGS.BlobFolder` (the geometry cache) come last
//! in their class, after every other sub-asset's members. Every sample archive shows this,
//! including those where the OGS members belong to the first sub-asset; why Fusion writes them
//! last is not known.

use std::borrow::Cow;
use std::collections::{BTreeSet, HashMap, HashSet};
use std::io::Write;

use crate::error::{Result, ZipError};
use crate::write::{WriterOptions, ZipWriter, check_name};
use crate::zstd::ZstdOptions;

/// Top-level files in the order Fusion writes them; other top-level files follow them.
pub const TOP_LEVEL_FILE_ORDER: [&str; 3] = [
    "Manifest.dat",
    "Properties.dat",
    "ComponentReferenceData.json",
];

/// File name of the manifest of the archive and of each sub-asset.
pub const MANIFEST_NAME: &str = "Manifest.dat";

/// Initial capacity of [`ArchiveBuilder::to_vec`]'s output buffer. The buffer grows as the
/// archive is written; the cap keeps a handful of deeply nested names — whose auto-added parent
/// folders contribute header bytes growing with the sum of all their prefix lengths — from
/// pre-reserving a buffer far larger than the archive.
const START_CAPACITY: usize = 1 << 20;

/// The group a member belongs to in the archive order.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum MemberClass {
    /// A top-level folder: a sub-asset (`Name/`).
    SubAssetFolder,
    /// A folder inside a sub-asset (`Name/Child/`, or deeper).
    NestedFolder,
    /// A file at the top level (`Manifest.dat`).
    TopLevelFile,
    /// A sub-asset's own manifest (`Name/Manifest.dat`).
    SubAssetManifest,
    /// Any other file inside a sub-asset.
    SubAssetFile,
}

/// The group of the member called `name` (folders end with `/`).
#[must_use]
pub fn classify(name: &str) -> MemberClass {
    let is_dir = name.ends_with('/');
    let body = name.strip_suffix('/').unwrap_or(name);
    match (is_dir, body.split_once('/')) {
        (true, None) => MemberClass::SubAssetFolder,
        (true, Some(_)) => MemberClass::NestedFolder,
        (false, None) => MemberClass::TopLevelFile,
        (false, Some((_, MANIFEST_NAME))) => MemberClass::SubAssetManifest,
        (false, Some(_)) => MemberClass::SubAssetFile,
    }
}

fn first_component(name: &str) -> &str {
    name.split('/').next().unwrap_or(name)
}

const OGS_BLOB_FOLDER: &str = "/OGS.BlobFolder/";

/// True for members strictly inside an `OGS.BlobFolder` — the folder entry itself
/// (`X/OGS.BlobFolder/`) is not included. Fusion writes these last in their class.
fn inside_ogs_blob_folder(name: &str) -> bool {
    name.find(OGS_BLOB_FOLDER)
        .is_some_and(|i| !name[i + OGS_BLOB_FOLDER.len()..].is_empty())
}

/// The order in which Fusion writes the members called `names`: a permutation of
/// `0..names.len()`, giving for each output position the index of the member to write there.
///
/// Members are sorted by [`MemberClass`]; inside a class by sub-asset or, for top-level files,
/// by [`TOP_LEVEL_FILE_ORDER`]; members that tie keep their order in `names`. Sub-assets are
/// ranked by the order of their folder entries (`Name/`) in `names`; sub-assets without a folder
/// entry (never the case in Fusion archives) follow, by name. Members strictly inside an
/// `OGS.BlobFolder` sort last in their class (see the module docs). Applying the order twice
/// changes nothing.
#[must_use]
pub fn member_order<S: AsRef<str>>(names: &[S]) -> Vec<usize> {
    let mut ranks: HashMap<&str, usize> = HashMap::new();
    for name in names {
        let name = name.as_ref();
        if classify(name) == MemberClass::SubAssetFolder {
            let next = ranks.len();
            ranks.entry(first_component(name)).or_insert(next);
        }
    }
    let unfoldered: BTreeSet<&str> = names
        .iter()
        .map(AsRef::as_ref)
        .filter(|name| classify(name) != MemberClass::TopLevelFile)
        .map(first_component)
        .filter(|sub_asset| !ranks.contains_key(sub_asset))
        .collect();
    for sub_asset in unfoldered {
        let next = ranks.len();
        ranks.insert(sub_asset, next);
    }
    let keys: Vec<(MemberClass, bool, usize)> = names
        .iter()
        .map(|name| {
            let name = name.as_ref();
            let class = classify(name);
            let rank = if class == MemberClass::TopLevelFile {
                TOP_LEVEL_FILE_ORDER
                    .iter()
                    .position(|&n| n == name)
                    .unwrap_or(TOP_LEVEL_FILE_ORDER.len())
            } else {
                ranks[first_component(name)]
            };
            (class, inside_ogs_blob_folder(name), rank)
        })
        .collect();
    let mut order: Vec<usize> = (0..names.len()).collect();
    order.sort_by_key(|&i| keys[i]);
    order
}

#[derive(Clone, Debug)]
struct Member<'d> {
    name: Cow<'d, str>,
    data: Option<&'d [u8]>,
}

/// Collects the folders and files of a design archive and writes them in Fusion's order.
///
/// Data is borrowed, not copied. A file whose parent folders were not added gets them added
/// automatically (Fusion writes an entry for every folder). Names are checked when added.
#[derive(Clone, Debug, Default)]
pub struct ArchiveBuilder<'d> {
    members: Vec<Member<'d>>,
    names: HashSet<Cow<'d, str>>,
    zstd_options: ZstdOptions,
}

impl<'d> ArchiveBuilder<'d> {
    /// An empty builder.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// The zstd parameters [`write`](Self::write) passes to its writer. Files added here are
    /// always Stored or Deflated (see [`method_for_size`](crate::method_for_size)), so the
    /// parameters have no effect today; they are carried so the builder holds the writer's
    /// full configuration.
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
    /// folder that is already present (for example added automatically) does nothing.
    ///
    /// # Errors
    ///
    /// [`ZipError::InvalidName`] for a malformed name.
    pub fn add_folder(&mut self, name: &'d str) -> Result<()> {
        check_name(name, true)?;
        self.add_parents(name);
        if !self.names.contains(name) {
            self.push(Cow::Borrowed(name), None);
        }
        Ok(())
    }

    /// Add a file and any of its missing parent folders.
    ///
    /// # Errors
    ///
    /// [`ZipError::InvalidName`] for a malformed or duplicate name.
    pub fn add_file(&mut self, name: &'d str, data: &'d [u8]) -> Result<()> {
        check_name(name, false)?;
        if self.names.contains(name) {
            return Err(ZipError::InvalidName(format!("{name:?}: added twice")));
        }
        self.add_parents(name);
        self.push(Cow::Borrowed(name), Some(data));
        Ok(())
    }

    fn add_parents(&mut self, name: &'d str) {
        let body = name.strip_suffix('/').unwrap_or(name);
        // Every folder present already has all its parents, so only the missing tail of the
        // chain (deepest first, until a present folder) needs adding, shallowest first.
        let missing: Vec<usize> = body
            .rmatch_indices('/')
            .map(|(i, _)| i)
            .take_while(|&i| !self.names.contains(&name[..=i]))
            .collect();
        for &i in missing.iter().rev() {
            self.push(Cow::Borrowed(&name[..=i]), None);
        }
    }

    fn push(&mut self, name: Cow<'d, str>, data: Option<&'d [u8]>) {
        self.names.insert(name.clone());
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
    /// [`ZipError::TooLarge`] or [`ZipError::Io`].
    pub fn write<W: Write>(&self, out: W, options: WriterOptions) -> Result<W> {
        let names: Vec<&str> = self.members.iter().map(|m| m.name.as_ref()).collect();
        let mut writer = ZipWriter::new(out, options);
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
    /// [`ZipError::TooLarge`].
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
