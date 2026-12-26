//! [`F3dDocument`]: a design document opened from its archive bytes, with lazily parsed typed
//! parts, editing, invariant checking and saving.

use std::borrow::Cow;
use std::cell::OnceCell;
use std::collections::{HashMap, HashSet};
use std::fmt;
use std::io::{Read, Write};

use cw_sab::SabFile;
use cw_zip::{
    Clock, DosDateTime, Entry, Method, WriterOptions, ZipArchive, ZipWriter, member_order,
};

use crate::blob::{
    BODY_PREFIX, BlobKind, BlobName, PERSIST_MEMBERS_PHYSMAT, PROTEIN_PREFIX, image_name_matches,
    parse_body,
};
use crate::codec::{ModuleVersions, NarrowString};
use crate::design::{Design, Issue};
use crate::error::{F3dError, Result};
use crate::manifest::{ACTIVE_SUFFIX, Manifest, SubAssetManifest, asset_folder, segment_folder};
use crate::preview::{
    PREVIEWS_FOLDER, Png, PreviewPatterns, PreviewSize, SMALL_PREVIEW, select_preview,
};
use crate::properties::{ComponentReferenceData, Properties};

/// Name of the document manifest member.
pub const MANIFEST_MEMBER: &str = "Manifest.dat";
/// Name of the document properties member.
pub const PROPERTIES_MEMBER: &str = "Properties.dat";
/// Name of the component reference member.
pub const REFERENCES_MEMBER: &str = "ComponentReferenceData.json";
/// File name of a segment's index stream.
pub const META_STREAM: &str = "MetaStream.dat";
/// File name of a segment's record stream.
pub const BULK_STREAM: &str = "BulkStream.dat";

/// Which typed part a member holds.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum PartKind {
    Manifest,
    Properties,
    References,
    SubAssetManifest,
    /// A `MetaStream.dat`; the design is stored here and its `BulkStream.dat` follows it.
    Design,
    /// A `BulkStream.dat`; its content belongs to the design of the paired `MetaStream.dat`.
    Bulk,
}

fn part_kind(name: &str) -> Option<PartKind> {
    let parts: Vec<&str> = name.split('/').collect();
    match parts.as_slice() {
        [MANIFEST_MEMBER] => Some(PartKind::Manifest),
        [PROPERTIES_MEMBER] => Some(PartKind::Properties),
        [REFERENCES_MEMBER] => Some(PartKind::References),
        [_, MANIFEST_MEMBER] => Some(PartKind::SubAssetManifest),
        [_, _, META_STREAM] => Some(PartKind::Design),
        [_, _, BULK_STREAM] => Some(PartKind::Bulk),
        _ => None,
    }
}

#[derive(Debug)]
enum Part<'a> {
    Manifest(Manifest),
    Properties(Properties),
    References(ComponentReferenceData),
    SubAssetManifest(SubAssetManifest),
    Design(Box<Design<'a>>),
}

struct Member<'a> {
    name: String,
    /// Index of the archive entry, for members read from the archive and not replaced.
    entry: Option<usize>,
    /// Uncompressed data, once read (or as given, for replaced members).
    data: OnceCell<Cow<'a, [u8]>>,
    part: OnceCell<Part<'a>>,
    /// The typed part was (possibly) changed and must be re-encoded.
    dirty: bool,
    removed: bool,
    /// The bytes [`F3dDocument::save`] would write for a member with a pending typed edit,
    /// once asked for; cleared by every edit.
    encoded: OnceCell<Vec<u8>>,
    /// The compression method to write the member with instead of Fusion's rule, when set
    /// with [`F3dDocument::set_member_method`].
    method: Option<Method>,
}

impl<'a> Member<'a> {
    fn new(name: &str, entry: Option<usize>, data: OnceCell<Cow<'a, [u8]>>) -> Self {
        Self {
            name: name.to_owned(),
            entry,
            data,
            part: OnceCell::new(),
            dirty: entry.is_none(),
            removed: false,
            encoded: OnceCell::new(),
            method: None,
        }
    }

    fn is_dir(&self) -> bool {
        self.name.ends_with('/')
    }

    /// Whether the typed part holds edits that only saving encodes.
    fn pending(&self) -> bool {
        self.dirty && self.part.get().is_some()
    }
}

/// The time and Unix modes [`F3dDocument::save`] writes on every entry.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum SaveStamp {
    /// What Fusion writes: the current UTC time, read as each entry is written (to two
    /// seconds), and the modes `0100664` for files and `040775` for folders.
    #[default]
    Now,
    /// Fusion's modes with this save time on every entry.
    At(DosDateTime),
    /// The opened archive's time and modes, so that saving an unedited document reproduces it
    /// byte for byte (Fusion's modes and the 1980 epoch for a new document).
    Kept,
}

/// How [`F3dDocument::save`] writes the archive.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct SaveOptions {
    /// The time and modes written on every entry.
    pub stamp: SaveStamp,
    /// Re-encode every typed part from its parsed form and recompress every member, instead of
    /// copying unchanged members' compressed bytes.
    pub reencode: bool,
}

/// A rule a whole document must satisfy; see [`F3dDocument::check`].
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[non_exhaustive]
pub enum DocumentRule {
    /// A member could not be read or parsed.
    Readable,
    /// The sub-asset folders are exactly the manifest's asset names, the first with the
    /// `[Active]` suffix, and the active asset id is that sub-asset's id.
    SubAssets,
    /// Each sub-asset manifest names its folder.
    SubAssetNames,
    /// Each segment listed in a sub-asset manifest has both streams.
    Segments,
    /// Every design stream carries the document manifest's build stamp.
    BuildStamp,
    /// The version id is the last element of a non-empty version history.
    VersionHistory,
    /// A design segment breaks one of its own rules.
    Design(crate::design::Rule),
    /// Every blob part of a sub-asset is referenced exactly once from that sub-asset's records,
    /// and every reference names an existing part.
    BlobReferences,
    /// A stored preview has the preview PNG layout.
    PreviewLayout,
    /// `Properties.dat` holds valid JSON (or none), and `ComponentReferenceData.json` is an
    /// object of reference objects with string members.
    Json,
    /// A module version table names each module once.
    ModuleTable,
    /// Body parts are named `BREP.<lower-case GUID>.smb` or `.smbh` and carry modelling history
    /// exactly when they are `.smbh`; material packages are named
    /// `ProteinAsset.<GUID>.protein`.
    BlobNames,
}

/// A violated document rule.
#[derive(Clone, Debug, PartialEq, Eq, Hash)]
pub struct DocumentIssue {
    /// The rule.
    pub rule: DocumentRule,
    /// Where (member or folder name).
    pub location: String,
    /// What breaks it.
    pub detail: String,
}

impl fmt::Display for DocumentIssue {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{}: {:?}: {}", self.location, self.rule, self.detail)
    }
}

/// A design document (`.f3d`) opened from its archive bytes.
///
/// Opening reads only the ZIP central directory. Each typed part (manifests, properties,
/// design segments) is inflated and parsed the first time it is asked for and kept; Stored
/// members are borrowed from the archive bytes, and record bodies and blob parts are never
/// copied after inflation.
///
/// Parts can be edited through the `*_mut` and `set_*` methods; [`Self::save`] writes the
/// archive back, copying the compressed bytes of every unchanged member. Saving an unedited
/// document reproduces Fusion's archive byte for byte.
pub struct F3dDocument<'a> {
    archive: Option<ZipArchive<'a>>,
    options: WriterOptions,
    members: Vec<Member<'a>>,
    /// Position in `members` of each live member, by name (the first, for a name an opened
    /// archive repeats).
    by_name: HashMap<String, usize>,
    layout_changed: bool,
}

impl fmt::Debug for F3dDocument<'_> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("F3dDocument")
            .field("members", &self.member_names().collect::<Vec<_>>())
            .field("options", &self.options)
            .finish_non_exhaustive()
    }
}

impl Default for F3dDocument<'_> {
    fn default() -> Self {
        Self::new()
    }
}

/// The settings shared by the entries of `archive`, taken from its first directory and file
/// entries; the first entry's timestamp becomes a fixed clock.
fn archive_options(archive: &ZipArchive<'_>) -> WriterOptions {
    let entries = archive.entries();
    let defaults = WriterOptions::default();
    let mode = |dir: bool, default: u32| {
        entries
            .iter()
            .find(|e| e.is_dir() == dir)
            .and_then(Entry::unix_mode)
            .unwrap_or(default)
    };
    WriterOptions {
        clock: entries
            .first()
            .map_or(defaults.clock, |e| Clock::Fixed(e.modified())),
        directory_mode: mode(true, defaults.directory_mode),
        file_mode: mode(false, defaults.file_mode),
    }
}

impl<'a> F3dDocument<'a> {
    /// An empty document, to be filled with the `set_*` methods.
    #[must_use]
    pub fn new() -> Self {
        Self {
            archive: None,
            options: WriterOptions::default(),
            members: Vec::new(),
            by_name: HashMap::new(),
            layout_changed: true,
        }
    }

    /// Open the archive in `data`. Only the central directory is read.
    ///
    /// # Errors
    ///
    /// [`F3dError::Zip`] when the data is not a readable ZIP archive, [`F3dError::Invalid`]
    /// for a member name that is not UTF-8.
    pub fn open(data: &'a [u8]) -> Result<Self> {
        let archive = ZipArchive::new(data)?;
        let members = archive
            .entries()
            .iter()
            .enumerate()
            .map(|(i, e)| {
                let name = e.name().ok_or_else(|| {
                    F3dError::invalid("archive", None, "member name is not UTF-8")
                })?;
                Ok(Member::new(name, Some(i), OnceCell::new()))
            })
            .collect::<Result<Vec<Member<'a>>>>()?;
        let mut by_name = HashMap::with_capacity(members.len());
        for (i, m) in members.iter().enumerate() {
            by_name.entry(m.name.clone()).or_insert(i);
        }
        Ok(Self {
            options: archive_options(&archive),
            archive: Some(archive),
            members,
            by_name,
            layout_changed: false,
        })
    }

    /// The opened archive, when the document was opened from one.
    #[must_use]
    pub const fn archive(&self) -> Option<&ZipArchive<'a>> {
        self.archive.as_ref()
    }

    /// The ZIP settings [`Self::save`] uses (taken from the opened archive).
    #[must_use]
    pub const fn writer_options(&self) -> &WriterOptions {
        &self.options
    }

    /// Change the ZIP settings used by [`Self::save`].
    pub const fn set_writer_options(&mut self, options: WriterOptions) {
        self.options = options;
    }

    /// The names of every member (folders end with `/`), in archive order.
    pub fn member_names(&self) -> impl Iterator<Item = &str> + '_ {
        self.members
            .iter()
            .filter(|m| !m.removed)
            .map(|m| m.name.as_str())
    }

    fn index_of(&self, name: &str) -> Option<usize> {
        self.by_name.get(name).copied()
    }

    fn entry(&self, m: &Member<'a>) -> Option<&Entry<'a>> {
        Some(&self.archive.as_ref()?.entries()[m.entry?])
    }

    fn read_member(&self, i: usize) -> Result<Cow<'a, [u8]>> {
        let m = &self.members[i];
        if let Some(data) = m.data.get() {
            return Ok(match data {
                Cow::Borrowed(b) => Cow::Borrowed(b),
                Cow::Owned(v) => Cow::Owned(v.clone()),
            });
        }
        match (self.archive.as_ref(), m.entry) {
            (Some(archive), Some(e)) => Ok(archive.read(&archive.entries()[e])?),
            _ => Ok(Cow::Borrowed(&[])),
        }
    }

    fn data_at(&self, i: usize) -> Result<&[u8]> {
        let m = &self.members[i];
        if let Some(d) = m.data.get() {
            return Ok(d);
        }
        let d = self.read_member(i)?;
        Ok(m.data.get_or_init(|| d))
    }

    /// The uncompressed data of member `name` (read on first access, then kept): the bytes
    /// [`Self::save`] writes for it. For a typed part with pending edits these are its current
    /// encoding, made on first access after the edit.
    ///
    /// # Errors
    ///
    /// [`F3dError::MissingMember`], [`F3dError::Zip`] when the member cannot be extracted, or
    /// the encoding error of an edited part.
    pub fn member_data(&self, name: &str) -> Result<&[u8]> {
        let i = self
            .index_of(name)
            .ok_or_else(|| F3dError::MissingMember(name.to_owned()))?;
        let m = &self.members[i];
        if let Some(bytes) = m.encoded.get() {
            return Ok(bytes);
        }
        match self.encoded_part(i, false)? {
            Some(bytes) => Ok(m.encoded.get_or_init(|| bytes)),
            None => self.data_at(i),
        }
    }

    /// At most the first `n` bytes of member `name`, read without inflating (or keeping) the
    /// rest when the member is not held yet.
    fn member_prefix(&self, name: &str, n: usize) -> Result<Cow<'_, [u8]>> {
        let i = self
            .index_of(name)
            .ok_or_else(|| F3dError::MissingMember(name.to_owned()))?;
        let m = &self.members[i];
        if m.data.get().is_some() || m.encoded.get().is_some() || m.entry.is_none() {
            let all = self.member_data(name)?;
            return Ok(Cow::Borrowed(&all[..n.min(all.len())]));
        }
        let (Some(archive), Some(e)) = (self.archive.as_ref(), self.entry(m)) else {
            return Ok(Cow::Borrowed(&[]));
        };
        let mut out = Vec::with_capacity(n);
        archive
            .reader(e)?
            .take(n as u64)
            .read_to_end(&mut out)
            .map_err(|e| F3dError::invalid("archive", None, format!("{name}: {e}")))?;
        Ok(Cow::Owned(out))
    }

    /// Forget every cached encoding of pending edits (called by every edit).
    fn edited(&mut self) {
        for m in &mut self.members {
            m.encoded.take();
        }
    }

    fn load_part(&self, i: usize) -> Result<Part<'a>> {
        let name = &self.members[i].name;
        let kind = part_kind(name).ok_or_else(|| {
            F3dError::invalid("archive", None, format!("{name:?} is not a typed part"))
        })?;
        Ok(match kind {
            PartKind::Manifest => Part::Manifest(Manifest::parse(self.data_at(i)?)?),
            PartKind::Properties => Part::Properties(Properties::parse(self.data_at(i)?)?),
            PartKind::References => {
                Part::References(ComponentReferenceData::parse(self.data_at(i)?))
            }
            PartKind::SubAssetManifest => {
                Part::SubAssetManifest(SubAssetManifest::parse(self.data_at(i)?)?)
            }
            PartKind::Design => {
                let bulk_name = sibling(name, BULK_STREAM);
                let b = self
                    .index_of(&bulk_name)
                    .ok_or(F3dError::MissingMember(bulk_name))?;
                // The meta stream is parsed into owned values, so it is not kept; the bulk
                // stream's bytes move into the design.
                let meta = self.read_member(i)?;
                let bulk = self.read_member(b)?;
                // The asset type of the sub-asset the segment belongs to decides which saving
                // builds are refused; a sub-asset without a readable manifest refuses none.
                let asset_type = name
                    .split_once('/')
                    .and_then(|(folder, _)| self.index_of(&format!("{folder}/{MANIFEST_MEMBER}")))
                    .and_then(|m| self.sub_asset_manifest_at(m).ok())
                    .map(|m| m.asset_type.as_bytes().to_vec())
                    .unwrap_or_default();
                Part::Design(Box::new(Design::parse_in(&meta, bulk, &asset_type)?))
            }
            PartKind::Bulk => {
                return Err(F3dError::invalid(
                    "archive",
                    None,
                    format!("{name:?} belongs to the design of its MetaStream.dat"),
                ));
            }
        })
    }

    fn part(&self, i: usize) -> Result<&Part<'a>> {
        let cell = &self.members[i].part;
        if let Some(p) = cell.get() {
            return Ok(p);
        }
        let p = self.load_part(i)?;
        Ok(cell.get_or_init(|| p))
    }

    fn part_mut(&mut self, i: usize) -> Result<&mut Part<'a>> {
        self.part(i)?;
        self.edited();
        let m = &mut self.members[i];
        m.dirty = true;
        Ok(m.part.get_mut().expect("loaded above"))
    }

    fn require(&self, name: &str) -> Result<usize> {
        self.index_of(name)
            .ok_or_else(|| F3dError::MissingMember(name.to_owned()))
    }

    /// The document manifest.
    ///
    /// # Errors
    ///
    /// [`F3dError::MissingMember`] or the parse error.
    pub fn manifest(&self) -> Result<&Manifest> {
        match self.part(self.require(MANIFEST_MEMBER)?)? {
            Part::Manifest(m) => Ok(m),
            _ => unreachable!("member kind follows its name"),
        }
    }

    /// The document manifest, for editing.
    ///
    /// # Errors
    ///
    /// As [`Self::manifest`].
    pub fn manifest_mut(&mut self) -> Result<&mut Manifest> {
        match self.part_mut(self.require(MANIFEST_MEMBER)?)? {
            Part::Manifest(m) => Ok(m),
            _ => unreachable!("member kind follows its name"),
        }
    }

    /// The document properties.
    ///
    /// # Errors
    ///
    /// [`F3dError::MissingMember`] or the parse error.
    pub fn properties(&self) -> Result<&Properties> {
        match self.part(self.require(PROPERTIES_MEMBER)?)? {
            Part::Properties(p) => Ok(p),
            _ => unreachable!("member kind follows its name"),
        }
    }

    /// The document properties, for editing.
    ///
    /// # Errors
    ///
    /// As [`Self::properties`].
    pub fn properties_mut(&mut self) -> Result<&mut Properties> {
        match self.part_mut(self.require(PROPERTIES_MEMBER)?)? {
            Part::Properties(p) => Ok(p),
            _ => unreachable!("member kind follows its name"),
        }
    }

    /// The component reference data, when the document has that member.
    ///
    /// # Errors
    ///
    /// [`F3dError::Zip`] when the member cannot be extracted.
    pub fn component_reference_data(&self) -> Result<Option<&ComponentReferenceData>> {
        let Some(i) = self.index_of(REFERENCES_MEMBER) else {
            return Ok(None);
        };
        match self.part(i)? {
            Part::References(r) => Ok(Some(r)),
            _ => unreachable!("member kind follows its name"),
        }
    }

    /// The component reference data, for editing.
    ///
    /// # Errors
    ///
    /// As [`Self::component_reference_data`].
    pub fn component_reference_data_mut(&mut self) -> Result<Option<&mut ComponentReferenceData>> {
        let Some(i) = self.index_of(REFERENCES_MEMBER) else {
            return Ok(None);
        };
        match self.part_mut(i)? {
            Part::References(r) => Ok(Some(r)),
            _ => unreachable!("member kind follows its name"),
        }
    }

    /// The sub-assets, in the order their first member appears in the archive.
    #[must_use]
    pub fn sub_assets(&self) -> Vec<SubAsset<'_, 'a>> {
        let mut seen = HashSet::new();
        let mut out = Vec::new();
        for m in self.members.iter().filter(|m| !m.removed) {
            if let Some((folder, _)) = m.name.split_once('/')
                && seen.insert(folder)
            {
                out.push(SubAsset { doc: self, folder });
            }
        }
        out
    }

    /// The sub-asset stored in `folder`.
    #[must_use]
    pub fn sub_asset(&self, folder: &str) -> Option<SubAsset<'_, 'a>> {
        self.sub_assets().into_iter().find(|s| s.folder == folder)
    }

    /// The active sub-asset: the folder the manifest names (its first asset name with
    /// `[Active]` appended) when the manifest can be read and that folder exists, otherwise the
    /// first folder whose name ends with `[Active]`.
    #[must_use]
    pub fn active_sub_asset(&self) -> Option<SubAsset<'_, 'a>> {
        let sub_assets = self.sub_assets();
        let named = self
            .manifest()
            .ok()
            .and_then(Manifest::active_asset_name)
            .map(|name| asset_folder(&name.to_string_lossy(), true));
        if let Some(folder) = named
            && let Some(s) = sub_assets.iter().find(|s| s.folder == folder)
        {
            return Some(*s);
        }
        sub_assets.into_iter().find(SubAsset::is_active)
    }

    /// The thumbnail member a pattern set selects for `size` (see [`select_preview`]). A
    /// desktop shell uses [`PreviewPatterns::Shell`] with the size its requested width gives
    /// ([`PreviewSize::for_width`]); when that size is absent there is no thumbnail, the other
    /// size is never used instead.
    #[must_use]
    pub fn preview_member(&self, patterns: PreviewPatterns, size: PreviewSize) -> Option<&str> {
        let names: Vec<&str> = self.member_names().collect();
        select_preview(names.iter().copied(), patterns, size).map(|i| names[i])
    }

    /// The sub-asset whose thumbnail is the document's: the active one when the document has
    /// a single sub-asset; otherwise the first, in the manifest's asset order (archive order
    /// when the manifest cannot be read), whose sub-asset manifest names the design asset
    /// type ([`crate::manifest::DESIGN_ASSET_TYPE`], compared ignoring ASCII case).
    #[must_use]
    pub fn design_sub_asset(&self) -> Option<SubAsset<'_, 'a>> {
        let sub_assets = self.sub_assets();
        if sub_assets.len() == 1 {
            return self.active_sub_asset();
        }
        let ordered: Vec<SubAsset<'_, 'a>> = match self.manifest() {
            Ok(m) => m
                .asset_folders()
                .iter()
                .filter_map(|f| sub_assets.iter().find(|s| s.folder == f.as_str()).copied())
                .collect(),
            Err(_) => sub_assets,
        };
        ordered.into_iter().find(|s| {
            s.manifest().is_ok_and(|m| {
                m.asset_type
                    .as_bytes()
                    .eq_ignore_ascii_case(crate::manifest::DESIGN_ASSET_TYPE.as_bytes())
            })
        })
    }

    /// The bytes of the document thumbnail: the small preview (`Previews/small.png`, looked up
    /// by exact name) of [`Self::design_sub_asset`], if there is one.
    ///
    /// # Errors
    ///
    /// [`F3dError::Zip`] when the member cannot be extracted.
    pub fn preview(&self) -> Result<Option<&[u8]>> {
        match self.design_sub_asset() {
            Some(s) => s.preview(),
            None => Ok(None),
        }
    }

    fn sub_asset_manifest_at(&self, i: usize) -> Result<&SubAssetManifest> {
        match self.part(i)? {
            Part::SubAssetManifest(m) => Ok(m),
            _ => unreachable!("member kind follows its name"),
        }
    }

    fn design_at(&self, i: usize) -> Result<&Design<'a>> {
        match self.part(i)? {
            Part::Design(d) => Ok(d),
            _ => unreachable!("member kind follows its name"),
        }
    }

    /// The manifest of the sub-asset in `folder`, for editing.
    ///
    /// # Errors
    ///
    /// [`F3dError::MissingMember`] or the parse error.
    pub fn sub_asset_manifest_mut(&mut self, folder: &str) -> Result<&mut SubAssetManifest> {
        let i = self.require(&format!("{folder}/{MANIFEST_MEMBER}"))?;
        match self.part_mut(i)? {
            Part::SubAssetManifest(m) => Ok(m),
            _ => unreachable!("member kind follows its name"),
        }
    }

    /// The design segment stored in `folder/segment`, for editing (for example with
    /// [`Design::allocate_object_id`], or by replacing it with a [`Design::build`] result).
    ///
    /// # Errors
    ///
    /// [`F3dError::MissingMember`] or the parse error.
    pub fn design_mut(&mut self, folder: &str, segment: &str) -> Result<&mut Design<'a>> {
        let i = self.require(&format!("{folder}/{segment}/{META_STREAM}"))?;
        match self.part_mut(i)? {
            Part::Design(d) => Ok(d),
            _ => unreachable!("member kind follows its name"),
        }
    }

    fn insert_member(&mut self, name: &str) -> usize {
        if let Some(i) = self.index_of(name) {
            return i;
        }
        // Parent folders first: Fusion writes an entry for every folder.
        let mut end = 0;
        while let Some(pos) = name[end..].find('/') {
            end += pos + 1;
            if end < name.len() && self.index_of(&name[..end]).is_none() {
                self.push_member(&name[..end]);
            }
        }
        self.push_member(name)
    }

    fn push_member(&mut self, name: &str) -> usize {
        self.layout_changed = true;
        let i = self.members.len();
        self.members.push(Member::new(
            name,
            None,
            OnceCell::from(Cow::Owned(Vec::new())),
        ));
        self.by_name.insert(name.to_owned(), i);
        i
    }

    fn set_part(&mut self, name: &str, part: Part<'a>) {
        self.edited();
        let i = self.insert_member(name);
        let m = &mut self.members[i];
        m.part = OnceCell::from(part);
        m.dirty = true;
    }

    /// Before one stream of a segment is replaced or removed, store the current bytes of the
    /// other stream when they exist only in an edited design (so that no edit is lost and no
    /// placeholder is written), and drop the parsed design, which no longer matches.
    fn detach_design(&mut self, stream: &str) -> Result<()> {
        let kind = part_kind(stream);
        let meta_name = match kind {
            Some(PartKind::Design) => stream.to_owned(),
            Some(PartKind::Bulk) => sibling(stream, META_STREAM),
            _ => return Ok(()),
        };
        let Some(j) = self.index_of(&meta_name) else {
            return Ok(());
        };
        if self.members[j].pending() {
            if kind == Some(PartKind::Bulk) {
                let meta = self.encoded_part(j, false)?.unwrap_or_default();
                let m = &mut self.members[j];
                m.entry = None;
                m.data = OnceCell::from(Cow::Owned(meta));
            } else if let Some(b) = self.index_of(&sibling(stream, BULK_STREAM))
                && let Some(bulk) = self.encoded_part(b, false)?
            {
                let m = &mut self.members[b];
                m.entry = None;
                m.data = OnceCell::from(Cow::Owned(bulk));
            }
        }
        let m = &mut self.members[j];
        m.part = OnceCell::new();
        m.dirty = false;
        Ok(())
    }

    /// Set (or add) the document manifest.
    pub fn set_manifest(&mut self, manifest: Manifest) {
        self.set_part(MANIFEST_MEMBER, Part::Manifest(manifest));
    }

    /// Set (or add) the document properties.
    pub fn set_properties(&mut self, properties: Properties) {
        self.set_part(PROPERTIES_MEMBER, Part::Properties(properties));
    }

    /// Set (or add) the component reference data.
    pub fn set_component_reference_data(&mut self, data: ComponentReferenceData) {
        self.set_part(REFERENCES_MEMBER, Part::References(data));
    }

    /// Set (or add) the manifest of the sub-asset in `folder`.
    pub fn set_sub_asset_manifest(&mut self, folder: &str, manifest: SubAssetManifest) {
        self.set_part(
            &format!("{folder}/{MANIFEST_MEMBER}"),
            Part::SubAssetManifest(manifest),
        );
    }

    /// Set (or add) the design segment stored in `folder/segment` (for example
    /// `FusionAssetName[Active]` and `Design1`).
    pub fn set_design(&mut self, folder: &str, segment: &str, design: Design<'a>) {
        self.set_part(
            &format!("{folder}/{segment}/{META_STREAM}"),
            Part::Design(Box::new(design)),
        );
        self.insert_member(&format!("{folder}/{segment}/{BULK_STREAM}"));
    }

    /// Set (or add) member `name` with `data` as its content: a blob part, a preview or any
    /// other file. Missing parent folders are added. Setting a typed part's member replaces
    /// the parsed part.
    ///
    /// Setting one stream of a design segment keeps the other: if the design had pending edits
    /// (or was given with [`Self::set_design`]), the other stream is stored as those edits
    /// encode it, and the design is parsed again from the two streams on next access.
    ///
    /// # Errors
    ///
    /// The encoding error of an edited design whose other stream had to be stored.
    pub fn set_member(&mut self, name: &str, data: Vec<u8>) -> Result<()> {
        self.edited();
        self.detach_design(name)?;
        let i = self.insert_member(name);
        let m = &mut self.members[i];
        m.entry = None;
        m.data = OnceCell::from(Cow::Owned(data));
        m.part = OnceCell::new();
        m.dirty = false;
        m.method = None;
        Ok(())
    }

    /// The compression method member `name` is written with: the one set with
    /// [`Self::set_member_method`], else the opened archive's for a member read from it.
    /// `None` for a folder, a missing member, an unknown stored method, or a member
    /// [`Self::save`] compresses by Fusion's rule ([`Self::method_2707`]).
    #[must_use]
    pub fn member_method(&self, name: &str) -> Option<Method> {
        let m = &self.members[self.index_of(name)?];
        if m.is_dir() {
            return None;
        }
        m.method.or_else(|| self.entry(m).and_then(Entry::method))
    }

    /// Write member `name` with `method` instead of Fusion's rule (`None` restores the rule).
    /// Used to reproduce an archive whose members were compressed otherwise, such as the
    /// Deflated members of documents older builds saved. Returns whether the member exists
    /// (folders are never compressed and are left alone). Replacing the member's content with
    /// [`Self::set_member`] clears the setting.
    pub fn set_member_method(&mut self, name: &str, method: Option<Method>) -> bool {
        let Some(i) = self.index_of(name) else {
            return false;
        };
        let m = &mut self.members[i];
        if !m.is_dir() {
            m.method = method;
        }
        !m.is_dir()
    }

    /// Add a folder entry (`name` must end with `/`), with its missing parents.
    pub fn add_folder(&mut self, name: &str) {
        self.insert_member(name);
    }

    /// Remove member `name` (a folder entry removes only that entry). Returns whether it
    /// existed. Removing one stream of a design segment keeps the other as described for
    /// [`Self::set_member`].
    ///
    /// # Errors
    ///
    /// As [`Self::set_member`].
    pub fn remove_member(&mut self, name: &str) -> Result<bool> {
        let Some(i) = self.index_of(name) else {
            return Ok(false);
        };
        self.edited();
        self.detach_design(name)?;
        self.members[i].removed = true;
        self.layout_changed = true;
        self.by_name.remove(name);
        // A name an opened archive repeats stays visible through its next occurrence.
        if let Some(next) = (i + 1..self.members.len())
            .find(|&k| !self.members[k].removed && self.members[k].name == name)
        {
            self.by_name.insert(name.to_owned(), next);
        }
        Ok(true)
    }

    /// Check every document rule ([`DocumentRule`]), parsing every typed part. An empty list
    /// means the document is well formed.
    #[must_use]
    pub fn check(&self) -> Vec<DocumentIssue> {
        let mut issues = Vec::new();
        let mut report = |rule, location: &str, detail: String| {
            issues.push(DocumentIssue {
                rule,
                location: location.to_owned(),
                detail,
            });
        };
        let manifest = match self.manifest() {
            Ok(m) => Some(m),
            Err(e) => {
                report(DocumentRule::Readable, MANIFEST_MEMBER, e.to_string());
                None
            }
        };
        match self.properties() {
            Err(e) => report(DocumentRule::Readable, PROPERTIES_MEMBER, e.to_string()),
            Ok(p) => {
                if let Err(e) = p.value() {
                    report(DocumentRule::Json, PROPERTIES_MEMBER, e.to_string());
                }
            }
        }
        match self.component_reference_data() {
            Err(e) => report(DocumentRule::Readable, REFERENCES_MEMBER, e.to_string()),
            Ok(Some(r)) => {
                if let Err(e) = r.references() {
                    report(DocumentRule::Json, REFERENCES_MEMBER, e.to_string());
                }
            }
            Ok(None) => {}
        }
        if let Some(m) = manifest
            && let Some(module) = duplicate_module(&m.modules)
        {
            report(
                DocumentRule::ModuleTable,
                MANIFEST_MEMBER,
                format!("module {module} is listed twice"),
            );
        }
        let sub_assets = self.sub_assets();
        if let Some(m) = manifest {
            if !m.version_history.is_empty() && m.version_history.last() != Some(&m.version_id) {
                report(
                    DocumentRule::VersionHistory,
                    MANIFEST_MEMBER,
                    "version id is not the last history entry".into(),
                );
            }
            let expected: Vec<String> = m.asset_folders();
            let actual: Vec<&str> = sub_assets.iter().map(|s| s.folder).collect();
            let mut sorted_expected: Vec<&str> = expected.iter().map(String::as_str).collect();
            let mut sorted_actual = actual.clone();
            sorted_expected.sort_unstable();
            sorted_actual.sort_unstable();
            if sorted_expected != sorted_actual {
                report(
                    DocumentRule::SubAssets,
                    MANIFEST_MEMBER,
                    format!("asset folders {expected:?}, archive has {actual:?}"),
                );
            }
            if let Some(active) = self.active_sub_asset()
                && let Ok(sm) = active.manifest()
                && sm.asset_id != m.active_asset_id
            {
                report(
                    DocumentRule::SubAssets,
                    active.folder,
                    "asset id differs from the manifest's active asset id".into(),
                );
            }
        }
        for s in &sub_assets {
            s.check_into(manifest, &mut report);
        }
        issues
    }

    fn encoded_part(&self, i: usize, reencode: bool) -> Result<Option<Vec<u8>>> {
        let m = &self.members[i];
        let Some(kind) = part_kind(&m.name) else {
            return Ok(None);
        };
        let (owner, want) = if kind == PartKind::Bulk {
            match self.index_of(&sibling(&m.name, META_STREAM)) {
                Some(j) => (j, true),
                None => return Ok(None),
            }
        } else {
            (i, false)
        };
        let o = &self.members[owner];
        if !(reencode || o.dirty && o.part.get().is_some()) {
            return Ok(None);
        }
        let part = match self.part(owner) {
            Ok(p) => p,
            // A member that cannot be parsed is copied as it is.
            Err(_) if !o.dirty => return Ok(None),
            Err(e) => return Err(e),
        };
        Ok(Some(match part {
            Part::Manifest(p) => p.to_vec()?,
            Part::Properties(p) => p.to_vec()?,
            Part::References(p) => p.to_vec(),
            Part::SubAssetManifest(p) => p.to_vec()?,
            // An edit of the index alone (for example the next-id trailer) leaves the records
            // as stored; they are then copied rather than compressed again.
            Part::Design(d) if want && !reencode && self.stored_data_equals(i, d.bulk())? => {
                return Ok(None);
            }
            Part::Design(d) if want => d.bulk().to_vec(),
            Part::Design(d) => d.meta_bytes()?,
        }))
    }

    /// Whether member `i` is unchanged from the opened archive and holds exactly `data`.
    fn stored_data_equals(&self, i: usize, data: &[u8]) -> Result<bool> {
        let m = &self.members[i];
        match self.entry(m) {
            Some(e) if e.size() == data.len() as u64 && e.crc32() == crc32fast::hash(data) => {
                match (m.data.get(), self.archive.as_ref()) {
                    (Some(stored), _) => Ok(**stored == *data),
                    (None, Some(archive)) => Ok(*archive.read(e)? == *data),
                    (None, None) => Ok(false),
                }
            }
            _ => Ok(false),
        }
    }

    /// The compression method Fusion 2707 writes a member of `size` uncompressed bytes with,
    /// in any `.f3d` it saves: Stored for members of at most [`cw_zip::STORED_MAX_SIZE`] bytes, zstd for
    /// everything above (size is the only test: a member that grows when compressed stays
    /// compressed). No member of any 2707 sample is Deflated.
    pub const fn method_2707(size: u64) -> Method {
        if size <= cw_zip::STORED_MAX_SIZE {
            Method::Stored
        } else {
            Method::Zstd
        }
    }

    fn write_members<W: Write>(&self, out: W, options: &SaveOptions) -> Result<W> {
        let opts = match options.stamp {
            SaveStamp::Kept => self.options,
            SaveStamp::At(t) => WriterOptions {
                clock: Clock::Fixed(t),
                ..WriterOptions::default()
            },
            SaveStamp::Now => WriterOptions::default(),
        };
        // Image parts no record refers to are not written (see `SubAsset::unreferenced_images`).
        let dropped: HashSet<&str> = self
            .sub_assets()
            .iter()
            .flat_map(SubAsset::unreferenced_images)
            .collect();
        let live: Vec<usize> = (0..self.members.len())
            .filter(|&i| {
                !self.members[i].removed && !dropped.contains(self.members[i].name.as_str())
            })
            .collect();
        let names: Vec<&str> = live
            .iter()
            .map(|&i| self.members[i].name.as_str())
            .collect();
        let order: Vec<usize> = save_order(&names, self.layout_changed)
            .into_iter()
            .map(|k| live[k])
            .collect();
        // Fusion picks the method from the file extension alone, so every member this save
        // compresses is zstd above the stored size, whatever grammar the document is in (an
        // older document Fusion re-saves is never deflated).
        let method_of: fn(u64) -> Method = Self::method_2707;
        let mut writer = ZipWriter::new(out, opts);
        for i in order {
            let m = &self.members[i];
            if m.is_dir() {
                writer.add_directory(&m.name)?;
                continue;
            }
            if let Some(bytes) = self.encoded_part(i, options.reencode)? {
                let method = m.method.unwrap_or_else(|| method_of(bytes.len() as u64));
                writer.add_file_with_method(&m.name, &bytes, method)?;
                continue;
            }
            match (self.entry(m), self.archive.as_ref()) {
                (Some(e), Some(archive))
                    if !options.reencode && m.method.is_none_or(|k| e.method() == Some(k)) =>
                {
                    let method = e
                        .method()
                        .ok_or(F3dError::Zip(cw_zip::ZipError::Unsupported(
                            "compression method",
                        )))?;
                    let raw = archive.raw_data(e)?;
                    writer.add_raw_file(&m.name, method, e.crc32(), e.size(), raw)?;
                }
                _ => {
                    // Borrow the data when it is already held; otherwise read it without
                    // keeping it.
                    let data = match m.data.get() {
                        Some(d) => Cow::Borrowed(&**d),
                        None => self.read_member(i)?,
                    };
                    let method = m.method.unwrap_or_else(|| method_of(data.len() as u64));
                    writer.add_file_with_method(&m.name, &data, method)?;
                }
            }
        }
        Ok(writer.finish()?)
    }

    /// Write the document as an archive to `out`.
    ///
    /// Members keep the opened archive's order unless members were added or removed, in which
    /// case Fusion's grouping is applied ([`member_order`]). Unchanged members are copied
    /// compressed; changed typed parts are re-encoded and compressed as Fusion does.
    ///
    /// # Errors
    ///
    /// Parse errors of edited parts, encoding errors, and [`F3dError::Zip`] from the writer.
    pub fn save_to<W: Write>(&self, out: W, options: &SaveOptions) -> Result<W> {
        self.write_members(out, options)
    }

    /// The document as archive bytes; see [`Self::save_to`].
    ///
    /// # Errors
    ///
    /// As [`Self::save_to`].
    pub fn save(&self, options: &SaveOptions) -> Result<Vec<u8>> {
        let capacity = self.archive.as_ref().map_or(0, |a| a.data().len());
        self.write_members(Vec::with_capacity(capacity), options)
    }

    /// Parse every typed part (the JSON of the properties and component references
    /// included), every segment the sub-asset manifests list and every body part, and read
    /// every preview (kept as bytes, never decoded), reporting the first error. Useful to load a document completely up front.
    ///
    /// # Errors
    ///
    /// The first parse error.
    pub fn parse_all(&self) -> Result<()> {
        self.manifest()?;
        self.properties()?.value()?;
        if let Some(r) = self.component_reference_data()? {
            r.references()?;
        }
        for s in self.sub_assets() {
            // Every segment the manifest lists, and every stored one.
            for folder in s.manifest()?.segment_folders() {
                s.design_in(&folder)?;
            }
            for seg in s.segment_folders() {
                s.design_in(seg)?;
            }
            for b in s.blobs() {
                if b.kind.is_body() {
                    s.body(&b)?;
                }
            }
            // Previews are opaque: the product hands their bytes to the system image library
            // and never rejects a document for them, so only reading the member can fail.
            s.preview()?;
        }
        Ok(())
    }
}

/// How many leading bytes of a body part are read to check its header (more are read when the
/// header does not fit).
const BODY_HEADER_PREFIX: usize = 4096;

/// The order in which [`F3dDocument::save`] writes the members called `names` (given in the
/// document's order): a permutation of `0..names.len()`.
///
/// An opened document keeps its archive's order. Once members were added or removed
/// (`layout_changed`), Fusion's breadth-first order is applied ([`member_order`]) with the
/// members taken in the document's order, except that the top-level files are taken in the
/// order Fusion's save creates them: `Manifest.dat`, `Properties.dat`, any other, and
/// `ComponentReferenceData.json` last.
#[must_use]
pub fn save_order<S: AsRef<str>>(names: &[S], layout_changed: bool) -> Vec<usize> {
    if !layout_changed {
        return (0..names.len()).collect();
    }
    let rank = |name: &str| match name {
        MANIFEST_MEMBER => 0,
        PROPERTIES_MEMBER => 1,
        REFERENCES_MEMBER => 3,
        _ => 2,
    };
    // Reorder the top-level files among their own positions; every other member keeps its
    // place in the creation order.
    let top: Vec<usize> = (0..names.len())
        .filter(|&i| !names[i].as_ref().contains('/'))
        .collect();
    let mut sorted = top.clone();
    sorted.sort_by_key(|&i| rank(names[i].as_ref()));
    let mut created: Vec<usize> = (0..names.len()).collect();
    for (&at, &i) in top.iter().zip(&sorted) {
        created[at] = i;
    }
    let created_names: Vec<&str> = created.iter().map(|&i| names[i].as_ref()).collect();
    member_order(&created_names)
        .into_iter()
        .map(|k| created[k])
        .collect()
}

/// A module a version table lists more than once, if any.
fn duplicate_module(modules: &ModuleVersions) -> Option<&NarrowString> {
    let mut seen = HashSet::new();
    modules
        .0
        .iter()
        .map(|m| &m.module)
        .find(|&name| !seen.insert(name))
}

/// What is wrong with the name (or, for a body, the history flag) of blob part `b`, if
/// anything.
fn blob_name_issue(b: &BlobPart<'_>, data: &[u8]) -> Option<String> {
    let (prefix, lower_case) = match b.kind {
        BlobKind::Body | BlobKind::BodyHistory => (BODY_PREFIX, true),
        BlobKind::Protein => (PROTEIN_PREFIX, false),
        BlobKind::ParaMesh => ("ParaMeshGeometry", false),
        BlobKind::Physmat | BlobKind::Image | BlobKind::DesignConfiguration | BlobKind::Other => {
            return None;
        }
    };
    let name = BlobName::parse(b.file_name);
    if !name.is_some_and(|n| {
        n.prefix == prefix && (!lower_case || !n.guid.bytes().any(|c| c.is_ascii_uppercase()))
    }) {
        return Some(format!(
            "{} is not named {prefix}.<guid>.<extension>",
            b.file_name
        ));
    }
    if b.kind.is_body() {
        match cw_sab::Header::parse(data) {
            Err(e) => return Some(format!("body header: {e}")),
            Ok((h, _)) if h.has_history() != (b.kind == BlobKind::BodyHistory) => {
                return Some(format!(
                    "history flag {} does not match the extension",
                    h.has_history()
                ));
            }
            Ok(_) => {}
        }
    }
    None
}

fn sibling(name: &str, file: &str) -> String {
    match name.rsplit_once('/') {
        Some((dir, _)) => format!("{dir}/{file}"),
        None => file.to_owned(),
    }
}

/// A blob part member of a sub-asset.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct BlobPart<'d> {
    /// Full member name.
    pub path: &'d str,
    /// Blob folder name (for example `Breps.BlobParts`).
    pub folder: &'d str,
    /// File name without folder (the name records refer to).
    pub file_name: &'d str,
    /// What the part holds.
    pub kind: BlobKind,
}

/// A view of one sub-asset of a document.
#[derive(Clone, Copy)]
pub struct SubAsset<'d, 'a> {
    doc: &'d F3dDocument<'a>,
    folder: &'d str,
}

impl fmt::Debug for SubAsset<'_, '_> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("SubAsset")
            .field("folder", &self.folder)
            .finish()
    }
}

impl<'d, 'a> SubAsset<'d, 'a> {
    /// The folder name.
    #[must_use]
    pub const fn folder(&self) -> &'d str {
        self.folder
    }

    /// Whether this is the active sub-asset (its folder ends with `[Active]`).
    #[must_use]
    pub fn is_active(&self) -> bool {
        self.folder.ends_with(ACTIVE_SUFFIX)
    }

    /// The asset name (the folder name without `[Active]`).
    #[must_use]
    pub fn name(&self) -> &'d str {
        self.folder
            .strip_suffix(ACTIVE_SUFFIX)
            .unwrap_or(self.folder)
    }

    fn members(&self) -> impl Iterator<Item = (usize, &'d str)> + 'd {
        let prefix_len = self.folder.len() + 1;
        let folder = self.folder;
        self.doc
            .members
            .iter()
            .enumerate()
            .filter(move |(_, m)| {
                !m.removed
                    && m.name.len() > prefix_len
                    && m.name.starts_with(folder)
                    && m.name.as_bytes()[folder.len()] == b'/'
            })
            .map(|(i, m)| (i, m.name.as_str()))
    }

    /// The sub-asset manifest.
    ///
    /// # Errors
    ///
    /// [`F3dError::MissingMember`] or the parse error.
    pub fn manifest(&self) -> Result<&'d SubAssetManifest> {
        let i = self
            .doc
            .require(&format!("{}/{MANIFEST_MEMBER}", self.folder))?;
        self.doc.sub_asset_manifest_at(i)
    }

    /// The folders (inside this sub-asset) that hold a `MetaStream.dat`, in archive order.
    #[must_use]
    pub fn segment_folders(&self) -> Vec<&'d str> {
        let prefix = self.folder.len() + 1;
        self.members()
            .filter_map(|(_, name)| {
                let rest = &name[prefix..];
                let (seg, file) = rest.split_once('/')?;
                (file == META_STREAM).then_some(seg)
            })
            .collect()
    }

    /// The design segment stored in folder `segment` of this sub-asset.
    ///
    /// # Errors
    ///
    /// [`F3dError::MissingMember`] or the parse error.
    pub fn design_in(&self, segment: &str) -> Result<&'d Design<'a>> {
        let i = self
            .doc
            .require(&format!("{}/{segment}/{META_STREAM}", self.folder))?;
        self.doc.design_at(i)
    }

    /// The design segment: the folder of segment 0 of the sub-asset manifest. It is named
    /// `Design` in most documents (folder `Design1`), but some name it after its type
    /// (folder `FusionDesignSegmentType1`). A sub-asset whose manifest cannot be read or
    /// lists no segment 0 uses `Design1`.
    ///
    /// # Errors
    ///
    /// As [`Self::design_in`].
    pub fn design(&self) -> Result<&'d Design<'a>> {
        let folder = self
            .manifest()
            .ok()
            .and_then(|m| {
                let folders = m.segment_folders();
                m.segments
                    .iter()
                    .position(|s| s.index == 0)
                    .and_then(|i| folders.into_iter().nth(i))
            })
            .unwrap_or_else(|| segment_folder(crate::manifest::DESIGN_SEGMENT, 1));
        self.design_in(&folder)
    }

    /// The blob parts, in archive order.
    #[must_use]
    pub fn blobs(&self) -> Vec<BlobPart<'d>> {
        self.blob_parts().collect()
    }

    fn blob_parts(&self) -> impl Iterator<Item = BlobPart<'d>> + 'd {
        let prefix = self.folder.len() + 1;
        self.members().filter_map(move |(_, path)| {
            let (folder, file_name) = path[prefix..].split_once('/')?;
            if file_name.is_empty() || file_name.contains('/') {
                return None;
            }
            let kind = BlobKind::classify(folder, file_name)?;
            Some(BlobPart {
                path,
                folder,
                file_name,
                kind,
            })
        })
    }

    /// The blob part whose file name is `file_name`. Image parts are also found by a name
    /// that differs only in ASCII case ([`image_name_matches`]), as records refer to them.
    #[must_use]
    pub fn blob(&self, file_name: &str) -> Option<BlobPart<'d>> {
        self.blob_parts()
            .find(|b| b.file_name == file_name)
            .or_else(|| {
                self.blob_parts().find(|b| {
                    b.kind == BlobKind::Image && image_name_matches(b.file_name, file_name)
                })
            })
    }

    /// The paths of the image parts that no record of the sub-asset refers to (matching names
    /// ignoring ASCII case); saving drops them. Records are searched for blob names of the
    /// `<prefix>.<guid>.<extension>` form ([`BlobName::parse`]), so only image parts named that
    /// way are candidates: a part with another name is kept, since a reference to it could not
    /// be seen. Empty when a design segment cannot be read, so nothing is dropped on
    /// incomplete knowledge.
    #[must_use]
    pub fn unreferenced_images(&self) -> Vec<&'d str> {
        let images: Vec<BlobPart<'d>> = self
            .blob_parts()
            .filter(|b| b.kind == BlobKind::Image && BlobName::parse(b.file_name).is_some())
            .collect();
        if images.is_empty() {
            return Vec::new();
        }
        let mut names = Vec::new();
        for seg in self.segment_folders() {
            match self.design_in(seg) {
                Ok(design) => names.extend(design.blob_references().into_iter().map(|r| r.name)),
                Err(_) => return Vec::new(),
            }
        }
        images
            .into_iter()
            .filter(|b| !names.iter().any(|n| image_name_matches(b.file_name, n)))
            .map(|b| b.path)
            .collect()
    }

    /// The bytes of a blob part.
    ///
    /// # Errors
    ///
    /// [`F3dError::Zip`] when the member cannot be extracted.
    pub fn blob_data(&self, part: &BlobPart<'_>) -> Result<&'d [u8]> {
        self.doc.member_data(part.path)
    }

    /// A body part parsed with the binary body reader.
    ///
    /// # Errors
    ///
    /// Extraction or body format errors.
    pub fn body(&self, part: &BlobPart<'_>) -> Result<SabFile<'d>> {
        parse_body(self.blob_data(part)?, part.kind)
    }

    /// Decode the vertices and triangle indices of a ParaMesh blob.
    ///
    /// # Errors
    /// Extraction or mesh format errors.
    pub fn para_mesh(&self, part: &BlobPart<'_>) -> Result<crate::paramesh::ParaMesh> {
        crate::paramesh::ParaMesh::parse(self.blob_data(part)?)
    }

    /// Name of the stored small preview member, if present.
    #[must_use]
    pub fn preview_member(&self) -> Option<&'d str> {
        let want = format!("{}/{PREVIEWS_FOLDER}/{SMALL_PREVIEW}", self.folder);
        let i = self.doc.index_of(&want)?;
        Some(self.doc.members[i].name.as_str())
    }

    /// The bytes of the stored small preview, if present.
    ///
    /// # Errors
    ///
    /// [`F3dError::Zip`] when the member cannot be extracted.
    pub fn preview(&self) -> Result<Option<&'d [u8]>> {
        match self.preview_member() {
            Some(name) => self.doc.member_data(name).map(Some),
            None => Ok(None),
        }
    }

    fn check_into(
        &self,
        manifest: Option<&Manifest>,
        report: &mut impl FnMut(DocumentRule, &str, String),
    ) {
        let folder = self.folder;
        let sm = match self.manifest() {
            Ok(m) => Some(m),
            Err(e) => {
                report(DocumentRule::Readable, folder, e.to_string());
                None
            }
        };
        if let Some(sm) = sm {
            if sm.name != self.name() {
                report(
                    DocumentRule::SubAssetNames,
                    folder,
                    format!("manifest names the asset {}", sm.name),
                );
            }
            if let Some(module) = duplicate_module(&sm.modules) {
                report(
                    DocumentRule::ModuleTable,
                    folder,
                    format!("module {module} is listed twice"),
                );
            }
            for seg_folder in sm.segment_folders() {
                for file in [META_STREAM, BULK_STREAM] {
                    let path = format!("{folder}/{seg_folder}/{file}");
                    if self.doc.index_of(&path).is_none() {
                        report(DocumentRule::Segments, folder, format!("missing {path}"));
                    }
                }
            }
        }
        let mut references: HashMap<String, usize> = HashMap::new();
        for seg in self.segment_folders() {
            let location = format!("{folder}/{seg}");
            let design = match self.design_in(seg) {
                Ok(d) => d,
                Err(e) => {
                    report(DocumentRule::Readable, &location, e.to_string());
                    continue;
                }
            };
            for Issue { rule, detail } in design.check() {
                report(DocumentRule::Design(rule), &location, detail);
            }
            if let Some(m) = manifest
                && design.meta().header.build_stamp != m.build_stamp
            {
                report(
                    DocumentRule::BuildStamp,
                    &location,
                    format!(
                        "stamp {:#x}, manifest {:#x}",
                        design.meta().header.build_stamp,
                        m.build_stamp
                    ),
                );
            }
            for r in design.blob_references() {
                *references.entry(r.name).or_default() += 1;
            }
        }
        let blobs = self.blobs();
        let names: HashSet<&str> = blobs.iter().map(|b| b.file_name).collect();
        for b in &blobs {
            let n = if b.kind == BlobKind::Image {
                references
                    .iter()
                    .filter(|(name, _)| image_name_matches(b.file_name, name))
                    .map(|(_, n)| n)
                    .sum()
            } else {
                references.get(b.file_name).copied().unwrap_or(0)
            };
            // The physical-material member `PersistMembers.physmat` is referenced by no
            // known document, so the reference rule does not apply to it; any other
            // `.physmat` part is subject to the rule. An image part no record refers to is
            // dropped by the next save, so only a repeated reference breaks the rule.
            let exempt = (b.kind == BlobKind::Physmat && b.file_name == PERSIST_MEMBERS_PHYSMAT)
                || (b.kind == BlobKind::Image && n == 0);
            if !exempt && n != 1 {
                report(
                    DocumentRule::BlobReferences,
                    b.path,
                    format!("referenced {n} times"),
                );
            }
            let data = if b.kind.is_body() {
                match self.doc.member_prefix(b.path, BODY_HEADER_PREFIX) {
                    Ok(d) => d,
                    Err(e) => {
                        report(DocumentRule::Readable, b.path, e.to_string());
                        continue;
                    }
                }
            } else {
                Cow::Borrowed(&[][..])
            };
            let mut issue = blob_name_issue(b, &data);
            if issue.is_some() && data.len() == BODY_HEADER_PREFIX {
                // The header may be longer than the prefix read: decide on the whole part.
                match self.blob_data(b) {
                    Ok(all) => issue = blob_name_issue(b, all),
                    Err(e) => issue = Some(e.to_string()),
                }
            }
            if let Some(issue) = issue {
                report(DocumentRule::BlobNames, b.path, issue);
            }
        }
        for name in references.keys() {
            let image = blobs
                .iter()
                .any(|b| b.kind == BlobKind::Image && image_name_matches(b.file_name, name));
            if !image && !names.contains(name.as_str()) {
                report(
                    DocumentRule::BlobReferences,
                    folder,
                    format!("reference to missing part {name}"),
                );
            }
        }
        if let Some(name) = self.preview_member() {
            match self.doc.member_data(name).and_then(Png::parse) {
                Ok(png) => {
                    for issue in png.preview_layout_issues() {
                        report(DocumentRule::PreviewLayout, name, issue);
                    }
                }
                Err(e) => report(DocumentRule::PreviewLayout, name, e.to_string()),
            }
        }
    }
}
