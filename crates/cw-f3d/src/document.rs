//! [`F3dDocument`]: a design document opened from its archive bytes, with lazily parsed typed
//! parts, editing, invariant checking and saving.

use std::borrow::Cow;
use std::cell::OnceCell;
use std::collections::{HashMap, HashSet};
use std::fmt;
use std::io::Write;

use cw_sab::SabFile;
use cw_zip::{
    DosDateTime, Entry, Method, WRITABLE_FLAGS, WriterOptions, ZipArchive, ZipWriter, member_order,
};

use crate::blob::{BlobKind, parse_body};
use crate::design::{Design, Issue};
use crate::error::{F3dError, Result};
use crate::manifest::{ACTIVE_SUFFIX, Manifest, SubAssetManifest, segment_folder};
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
}

impl Member<'_> {
    fn is_dir(&self) -> bool {
        self.name.ends_with('/')
    }
}

/// How [`F3dDocument::save`] writes the archive.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct SaveOptions {
    /// The save time written on every entry; `None` keeps the opened archive's time (the
    /// 1980 epoch for a new document).
    pub modified: Option<DosDateTime>,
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
/// entries. Of the general-purpose flags only those the writer honours are kept: a flag such
/// as "data descriptor follows" describes how the input was written, not the output.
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
        modified: entries.first().map_or(defaults.modified, Entry::modified),
        flags: entries
            .first()
            .map_or(defaults.flags, |e| e.flags() & WRITABLE_FLAGS),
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
                Ok(Member {
                    name: name.to_owned(),
                    entry: Some(i),
                    data: OnceCell::new(),
                    part: OnceCell::new(),
                    dirty: false,
                    removed: false,
                })
            })
            .collect::<Result<Vec<_>>>()?;
        Ok(Self {
            options: archive_options(&archive),
            archive: Some(archive),
            members,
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
        self.members
            .iter()
            .position(|m| !m.removed && m.name == name)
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

    /// The compression method of member `name` in the opened archive (`None` for members
    /// that were added or replaced, and for unknown methods).
    #[must_use]
    pub fn member_method(&self, name: &str) -> Option<Method> {
        let i = self.index_of(name)?;
        self.entry(&self.members[i])?.method()
    }

    /// The uncompressed data of member `name` (read on first access, then kept).
    ///
    /// # Errors
    ///
    /// [`F3dError::MissingMember`], or [`F3dError::Zip`] when the member cannot be extracted.
    pub fn member_data(&self, name: &str) -> Result<&[u8]> {
        let i = self
            .index_of(name)
            .ok_or_else(|| F3dError::MissingMember(name.to_owned()))?;
        self.data_at(i)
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
                Part::Design(Box::new(Design::parse(&meta, bulk)?))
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

    /// The active sub-asset: the one whose folder name ends with `[Active]`.
    #[must_use]
    pub fn active_sub_asset(&self) -> Option<SubAsset<'_, 'a>> {
        self.sub_assets().into_iter().find(SubAsset::is_active)
    }

    /// The member Fusion shows as the document thumbnail, picked with `patterns` for `size`
    /// ([`select_preview`]).
    #[must_use]
    pub fn preview_member(&self, patterns: PreviewPatterns, size: PreviewSize) -> Option<&str> {
        let names: Vec<&str> = self.member_names().collect();
        select_preview(names.iter().copied(), patterns, size).map(|i| names[i])
    }

    /// The bytes of the document thumbnail picked by [`DEFAULT_PREVIEW`], if there is one.
    ///
    /// # Errors
    ///
    /// [`F3dError::Zip`] when the member cannot be extracted.
    pub fn preview(&self) -> Result<Option<&[u8]>> {
        let (patterns, size) = DEFAULT_PREVIEW;
        match self.preview_member(patterns, size) {
            Some(name) => self.member_data(name).map(Some),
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
        self.members.push(Member {
            name: name.to_owned(),
            entry: None,
            data: OnceCell::from(Cow::Owned(Vec::new())),
            part: OnceCell::new(),
            dirty: true,
            removed: false,
        });
        self.members.len() - 1
    }

    fn set_part(&mut self, name: &str, part: Part<'a>) {
        let i = self.insert_member(name);
        let m = &mut self.members[i];
        m.part = OnceCell::from(part);
        m.dirty = true;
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
    pub fn set_member(&mut self, name: &str, data: Vec<u8>) {
        let i = self.insert_member(name);
        let m = &mut self.members[i];
        m.entry = None;
        m.data = OnceCell::from(Cow::Owned(data));
        m.part = OnceCell::new();
        m.dirty = false;
        if part_kind(name) == Some(PartKind::Bulk) {
            let meta = sibling(name, META_STREAM);
            if let Some(j) = self.index_of(&meta) {
                // The design must be re-read with the new records.
                let m = &mut self.members[j];
                m.part = OnceCell::new();
                m.dirty = false;
            }
        }
    }

    /// Add a folder entry (`name` must end with `/`), with its missing parents.
    pub fn add_folder(&mut self, name: &str) {
        self.insert_member(name);
    }

    /// Remove member `name` (a folder entry removes only that entry). Returns whether it
    /// existed.
    pub fn remove_member(&mut self, name: &str) -> bool {
        match self.index_of(name) {
            Some(i) => {
                self.members[i].removed = true;
                self.layout_changed = true;
                true
            }
            None => false,
        }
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
        if let Err(e) = self.properties() {
            report(DocumentRule::Readable, PROPERTIES_MEMBER, e.to_string());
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
            Part::Design(d) if want => d.bulk().to_vec(),
            Part::Design(d) => d.meta_bytes()?,
        }))
    }

    fn write_members<W: Write>(&self, out: W, options: &SaveOptions) -> Result<W> {
        let mut opts = self.options;
        if let Some(t) = options.modified {
            opts.modified = t;
        }
        let live: Vec<usize> = (0..self.members.len())
            .filter(|&i| !self.members[i].removed)
            .collect();
        let names: Vec<&str> = live
            .iter()
            .map(|&i| self.members[i].name.as_str())
            .collect();
        let order: Vec<usize> = save_order(&names, self.layout_changed)
            .into_iter()
            .map(|k| live[k])
            .collect();
        let mut writer = ZipWriter::new(out, opts);
        for i in order {
            let m = &self.members[i];
            if m.is_dir() {
                writer.add_directory(&m.name)?;
                continue;
            }
            if let Some(bytes) = self.encoded_part(i, options.reencode)? {
                writer.add_file(&m.name, &bytes)?;
                continue;
            }
            match (self.entry(m), self.archive.as_ref()) {
                (Some(e), Some(archive)) if !options.reencode => {
                    let method = e
                        .method()
                        .ok_or(F3dError::Zip(cw_zip::ZipError::Unsupported(
                            "compression method",
                        )))?;
                    let raw = archive.raw_data(e)?;
                    writer.add_raw_file(&m.name, method, e.crc32(), e.size(), raw)?;
                }
                _ => {
                    let data = self.read_member(i)?;
                    writer.add_file(&m.name, &data)?;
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

    /// Parse every typed part, every body part and every preview, reporting the first error.
    /// Useful to load a document completely up front.
    ///
    /// # Errors
    ///
    /// The first parse error.
    pub fn parse_all(&self) -> Result<()> {
        self.manifest()?;
        self.properties()?;
        self.component_reference_data()?;
        for s in self.sub_assets() {
            s.manifest()?;
            for seg in s.segment_folders() {
                s.design_in(seg)?;
            }
            for b in s.blobs() {
                if b.kind.is_body() {
                    s.body(&b)?;
                }
            }
            if let Some(png) = s.preview()? {
                Png::parse(png)?;
            }
        }
        Ok(())
    }
}

/// The rule [`F3dDocument::preview`] uses: the application's own patterns, small size.
///
/// The desktop shell uses other patterns ([`PreviewPatterns::Shell`]), and which size it asks
/// for is not confirmed; only small previews occur in saved documents.
pub const DEFAULT_PREVIEW: (PreviewPatterns, PreviewSize) =
    (PreviewPatterns::InApp, PreviewSize::Small);

/// The order in which [`F3dDocument::save`] writes the members called `names` (given in the
/// document's order): a permutation of `0..names.len()`.
///
/// An opened document keeps its archive's order, because the order Fusion uses inside one
/// sub-asset follows no visible rule. Once members were added or removed
/// (`layout_changed`), Fusion's grouping is applied ([`member_order`]), which keeps the given
/// order inside each group. Not confirmed against Fusion's own saves of edited documents.
#[must_use]
pub fn save_order<S: AsRef<str>>(names: &[S], layout_changed: bool) -> Vec<usize> {
    if layout_changed {
        member_order(names)
    } else {
        (0..names.len()).collect()
    }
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

    /// The design segment (`Design1`, the folder of segment 0 named `Design`).
    ///
    /// # Errors
    ///
    /// As [`Self::design_in`].
    pub fn design(&self) -> Result<&'d Design<'a>> {
        self.design_in(&segment_folder(crate::manifest::DESIGN_SEGMENT, 0))
    }

    /// The blob parts, in archive order.
    #[must_use]
    pub fn blobs(&self) -> Vec<BlobPart<'d>> {
        let prefix = self.folder.len() + 1;
        self.members()
            .filter_map(|(_, path)| {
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
            .collect()
    }

    /// The blob part whose file name is `file_name`.
    #[must_use]
    pub fn blob(&self, file_name: &str) -> Option<BlobPart<'d>> {
        self.blobs().into_iter().find(|b| b.file_name == file_name)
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
        parse_body(self.blob_data(part)?)
    }

    /// Name of the stored small preview member, if present.
    #[must_use]
    pub fn preview_member(&self) -> Option<&'d str> {
        let want = format!("{}/{PREVIEWS_FOLDER}/{SMALL_PREVIEW}", self.folder);
        self.members()
            .find(|(_, name)| *name == want)
            .map(|(_, name)| name)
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
            for seg in &sm.segments {
                let seg_folder = seg.folder();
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
            let n = references.get(b.file_name).copied().unwrap_or(0);
            if n != 1 {
                report(
                    DocumentRule::BlobReferences,
                    b.path,
                    format!("referenced {n} times"),
                );
            }
        }
        for name in references.keys() {
            if !names.contains(name.as_str()) {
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
