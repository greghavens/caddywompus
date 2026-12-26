//! The folder behaviour shared by every CAM asset library (`CAMLibrary`): URL by location,
//! display names, listing, folder creation and deletion, and existence checks.
//!
//! A library maps root schemes (`user://`, `system://`, and for some kinds `network://` and
//! `linked://`) onto local folders. Cloud-backed locations (`cloud://`, `hub://`) keep their
//! URLs but are not folders of the library. A root URL always lists (an empty list when its
//! folder does not exist yet) and is never itself an existing path; any other URL must name an
//! existing folder to be listed. Asset listings include every folder below, subfolders first,
//! in the directory order of the reference platform; imports never go to the shipped library.

use std::path::{Path, PathBuf};

use super::url::LibraryUrl;
use crate::enums::LibraryLocations;
use crate::error::{CamError, CamResult};

/// The asset libraries of the library manager.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum LibraryKind {
    /// Machines (`.mch`, legacy `.machine`).
    Machine,
    /// Tool libraries (`.json`).
    Tool,
    /// CAM templates (`.f3dhsm-template`).
    Template,
    /// Additive print settings (`.printsetting`).
    PrintSetting,
    /// Post processors (`.cps`).
    Post,
    /// Stock materials (`.json`).
    StockMaterial,
}

/// Message of a location the library does not serve.
pub const MSG_LOCATION: &str =
    "the location is not available in this library; give a valid URL or location";
/// Message of a URL that is not an existing folder.
pub const MSG_NOT_FOLDER: &str = "the URL does not name an existing folder";
/// Message of a URL that is not an existing asset.
pub const MSG_NOT_ASSET: &str = "the URL does not name an asset; give a valid asset URL";
/// Message of an empty folder name.
pub const MSG_EMPTY_NAME: &str = "the new folder name is empty";
/// Message of an import into a location that takes none.
pub const MSG_NO_IMPORT: &str = "the URL does not take imported assets; give a writable URL";

impl LibraryKind {
    /// Every kind, in library-manager order.
    pub const ALL: [LibraryKind; 6] = [
        LibraryKind::Machine,
        LibraryKind::Tool,
        LibraryKind::Template,
        LibraryKind::PrintSetting,
        LibraryKind::Post,
        LibraryKind::StockMaterial,
    ];

    /// `assetTypeName`.
    #[must_use]
    pub fn asset_type_name(self) -> &'static str {
        match self {
            LibraryKind::Machine => "Machine-Asset",
            LibraryKind::Tool => "Tools-Asset",
            LibraryKind::Template => "CAMTemplate-Asset",
            LibraryKind::PrintSetting => "PrintSetting-Asset",
            LibraryKind::Post => "Post-Asset",
            LibraryKind::StockMaterial => "StockMaterial-Asset",
        }
    }

    /// The file extensions of the assets, lower case without the dot; the first one is the
    /// extension new assets are written with.
    #[must_use]
    pub fn extensions(self) -> &'static [&'static str] {
        match self {
            LibraryKind::Machine => &["mch", "machine"],
            LibraryKind::Tool | LibraryKind::StockMaterial => &["json"],
            LibraryKind::Template => &["f3dhsm-template"],
            LibraryKind::PrintSetting => &["printsetting"],
            LibraryKind::Post => &["cps"],
        }
    }

    /// The root URL of a location (`urlByLocation`), `None` when the library does not serve
    /// that location.
    #[must_use]
    pub fn url_by_location(self, location: LibraryLocations) -> Option<&'static str> {
        use LibraryLocations as L;
        if self == LibraryKind::Tool {
            return Some(match location {
                L::LocalLibraryLocation => "toollibraryroot://Local",
                L::CloudLibraryLocation => "cloud://",
                L::NetworkLibraryLocation | L::OnlineSamplesLibraryLocation => "",
                L::ExternalLibraryLocation => "custom://",
                L::Fusion360LibraryLocation => "systemlibraryroot://Samples",
                L::HubLibraryLocation => "hub://",
            });
        }
        let network = matches!(self, LibraryKind::Machine | LibraryKind::PrintSetting);
        match location {
            L::LocalLibraryLocation => Some("user://"),
            L::CloudLibraryLocation => Some("cloud://"),
            L::NetworkLibraryLocation if network => Some("network://"),
            L::NetworkLibraryLocation | L::OnlineSamplesLibraryLocation => None,
            L::ExternalLibraryLocation => Some("linked://"),
            L::Fusion360LibraryLocation => Some("system://"),
            L::HubLibraryLocation => Some("hub://"),
        }
    }

    /// The root schemes the library lists, with their display names. Locations whose URL is
    /// returned by [`Self::url_by_location`] but that are missing here are not folders of the
    /// library (listing them fails).
    #[must_use]
    pub fn root_schemes(self) -> &'static [(&'static str, &'static str)] {
        match self {
            LibraryKind::Machine => &[
                ("user", "Local"),
                ("system", "Built-in library"),
                ("linked", "Linked"),
                ("network", "Network"),
            ],
            LibraryKind::Post | LibraryKind::PrintSetting => &[
                ("user", "Local"),
                ("system", "Built-in library"),
                ("linked", "Linked"),
            ],
            LibraryKind::Template | LibraryKind::StockMaterial => {
                &[("user", "Local"), ("system", "Built-in library")]
            }
            LibraryKind::Tool => &[],
        }
    }

    /// Whether new assets may be imported below a root scheme (the shipped library is
    /// read-only for imports).
    #[must_use]
    pub fn is_importable_scheme(scheme: &str) -> bool {
        scheme != "system"
    }
}

/// Local folders behind the root schemes of one library. Cloud-backed locations (`cloud://`,
/// `hub://`) have no local folder and are not folders of the library.
#[derive(Clone, Debug, Default)]
pub struct LibraryRoots {
    /// `user://` (writable).
    pub user: Option<PathBuf>,
    /// `system://` (the shipped library; read-only through the folder operations of the API
    /// except where noted).
    pub system: Option<PathBuf>,
    /// `network://`.
    pub network: Option<PathBuf>,
    /// `linked://`.
    pub linked: Option<PathBuf>,
}

impl LibraryRoots {
    /// The folder of a root scheme.
    #[must_use]
    pub fn folder(&self, scheme: &str) -> Option<&Path> {
        match scheme {
            "user" => self.user.as_deref(),
            "system" => self.system.as_deref(),
            "network" => self.network.as_deref(),
            "linked" => self.linked.as_deref(),
            _ => None,
        }
    }
}

/// Display name of a shipped folder: its name with the first letter capitalised.
fn system_folder_display(name: &str) -> String {
    let mut c = name.chars();
    match c.next() {
        Some(f) => f.to_uppercase().collect::<String>() + c.as_str(),
        None => String::new(),
    }
}

/// Directory order of the reference platform: names compared after upper-casing, ties
/// broken by the exact name.
pub(crate) fn sort_names(names: &mut [String]) {
    names.sort_by(|a, b| {
        a.to_uppercase()
            .cmp(&b.to_uppercase())
            .then_with(|| a.cmp(b))
    });
}

/// One asset library over local folders.
#[derive(Clone, Debug)]
pub struct FolderLibrary {
    /// The asset kind.
    pub kind: LibraryKind,
    /// The folders behind the roots.
    pub roots: LibraryRoots,
}

/// What a URL resolves to.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Resolved {
    /// A root of the library; the folder (if the root has a local one).
    Root(Option<PathBuf>),
    /// A path inside a root with a local folder.
    Path(PathBuf),
    /// Not a location of this library.
    Invalid,
}

impl FolderLibrary {
    /// A library of `kind` over `roots`.
    #[must_use]
    pub fn new(kind: LibraryKind, roots: LibraryRoots) -> Self {
        FolderLibrary { kind, roots }
    }

    /// Resolves a URL.
    #[must_use]
    pub fn resolve(&self, url: &LibraryUrl) -> Resolved {
        if !url.has_scheme {
            return Resolved::Invalid;
        }
        if !self
            .kind
            .root_schemes()
            .iter()
            .any(|(s, _)| *s == url.scheme)
        {
            return Resolved::Invalid;
        }
        let folder = self.roots.folder(&url.scheme).map(Path::to_path_buf);
        if url.is_root() {
            return Resolved::Root(folder);
        }
        match folder {
            Some(base) => {
                let mut p = base;
                for c in url.components() {
                    if c == "." || c == ".." {
                        return Resolved::Invalid;
                    }
                    p.push(c);
                }
                Resolved::Path(p)
            }
            None => Resolved::Invalid,
        }
    }

    /// `urlByLocation`.
    ///
    /// # Errors
    /// Code 3 for a location the library does not serve.
    pub fn url_by_location(&self, location: LibraryLocations) -> CamResult<String> {
        self.kind
            .url_by_location(location)
            .map(str::to_string)
            .ok_or_else(|| CamError::bad_call(MSG_LOCATION))
    }

    /// Whether a file name is an asset of this library.
    #[must_use]
    pub fn is_asset_name(&self, name: &str) -> bool {
        let lower = name.to_lowercase();
        self.kind
            .extensions()
            .iter()
            .any(|e| lower.ends_with(&format!(".{e}")))
    }

    /// `displayName`: the root's name for a root, the folder name for a folder (shipped
    /// folders capitalised), empty for anything else.
    #[must_use]
    pub fn display_name(&self, url: &str) -> String {
        let u = LibraryUrl::parse(url);
        match self.resolve(&u) {
            Resolved::Root(_) => self
                .kind
                .root_schemes()
                .iter()
                .find(|(s, _)| *s == u.scheme)
                .map(|(_, d)| (*d).to_string())
                .unwrap_or_default(),
            Resolved::Path(p) if p.is_dir() => {
                if u.scheme == "system" {
                    system_folder_display(u.leaf())
                } else {
                    u.leaf().to_string()
                }
            }
            _ => String::new(),
        }
    }

    fn folder_of(&self, url: &str) -> CamResult<(LibraryUrl, Option<PathBuf>)> {
        let u = LibraryUrl::parse(url);
        match self.resolve(&u) {
            Resolved::Root(dir) => Ok((LibraryUrl::root(&u.scheme), dir)),
            Resolved::Path(p) if p.is_dir() => Ok((u, Some(p))),
            _ => Err(CamError::bad_call(MSG_NOT_FOLDER)),
        }
    }

    fn entries(dir: &Path) -> (Vec<String>, Vec<String>) {
        let mut folders = Vec::new();
        let mut files = Vec::new();
        if let Ok(rd) = std::fs::read_dir(dir) {
            for e in rd.flatten() {
                let Some(name) = e.file_name().to_str().map(str::to_string) else {
                    continue;
                };
                match e.file_type() {
                    Ok(t) if t.is_dir() => folders.push(name),
                    Ok(t) if t.is_file() => files.push(name),
                    _ => {}
                }
            }
        }
        sort_names(&mut folders);
        sort_names(&mut files);
        (folders, files)
    }

    /// `childFolderURLs`: the folders directly inside a folder.
    ///
    /// # Errors
    /// Code 3 when the URL is not a root or an existing folder.
    pub fn child_folder_urls(&self, url: &str) -> CamResult<Vec<String>> {
        let (u, dir) = self.folder_of(url)?;
        let Some(dir) = dir else {
            return Ok(Vec::new());
        };
        Ok(Self::entries(&dir)
            .0
            .into_iter()
            .map(|n| u.join(&n).to_string())
            .collect())
    }

    /// `childAssetURLs`: the assets inside a folder and, folder by folder in name order, inside
    /// every folder below it.
    ///
    /// # Errors
    /// Code 3 when the URL is not a root or an existing folder.
    pub fn child_asset_urls(&self, url: &str) -> CamResult<Vec<String>> {
        let (u, dir) = self.folder_of(url)?;
        let mut out = Vec::new();
        if let Some(dir) = dir {
            self.collect_assets(&u, &dir, &mut out);
        }
        Ok(out)
    }

    fn collect_assets(&self, u: &LibraryUrl, dir: &Path, out: &mut Vec<String>) {
        let (folders, files) = Self::entries(dir);
        for f in folders {
            self.collect_assets(&u.join(&f), &dir.join(&f), out);
        }
        for f in files {
            if self.is_asset_name(&f) {
                out.push(u.join(&f).to_string());
            }
        }
    }

    /// `doesPathExist`: an existing folder or asset below a root (a root itself is not a path).
    #[must_use]
    pub fn does_path_exist(&self, url: &str) -> bool {
        match self.resolve(&LibraryUrl::parse(url)) {
            Resolved::Path(p) => p.is_dir() || (p.is_file() && self.is_asset_name(&file_name(&p))),
            _ => false,
        }
    }

    /// The folder of a URL that exists or is a root with a local folder.
    fn local_folder(&self, url: &str) -> CamResult<(LibraryUrl, PathBuf)> {
        let (u, dir) = self.folder_of(url)?;
        dir.map(|d| (u, d))
            .ok_or_else(|| CamError::bad_call(MSG_NOT_FOLDER))
    }

    /// `createFolder`: creates `name` in a folder, with a counting suffix (` 2`, ` 3`, …) when
    /// the name is taken. A root folder that does not exist yet is created first.
    ///
    /// # Errors
    /// Code 3 for an empty name or a parent that is not a folder; code 1 when the file
    /// system refuses.
    pub fn create_folder(&self, parent: &str, name: &str) -> CamResult<String> {
        let (u, dir) = self.local_folder(parent)?;
        if name.is_empty() {
            return Err(CamError::bad_call(MSG_EMPTY_NAME));
        }
        let unique = unique_name(&dir, name, "");
        std::fs::create_dir_all(dir.join(&unique))
            .map_err(|e| CamError::unexpected(format!("cannot create the folder: {e}")))?;
        Ok(u.join(&unique).to_string())
    }

    /// `deleteFolder`: deletes a folder with everything in it.
    ///
    /// # Errors
    /// Code 3 when the URL is not an existing folder below a root, or is read-only.
    pub fn delete_folder(&self, url: &str) -> CamResult<bool> {
        let u = LibraryUrl::parse(url);
        let Resolved::Path(p) = self.resolve(&u) else {
            return Err(CamError::bad_call(MSG_NOT_FOLDER));
        };
        if !p.is_dir() {
            return Err(CamError::bad_call(MSG_NOT_FOLDER));
        }
        Ok(std::fs::remove_dir_all(&p).is_ok())
    }

    /// The file of an asset URL.
    ///
    /// # Errors
    /// Code 3 when the URL does not name an existing asset.
    pub fn asset_path(&self, url: &str) -> CamResult<PathBuf> {
        match self.resolve(&LibraryUrl::parse(url)) {
            Resolved::Path(p) if p.is_file() && self.is_asset_name(&file_name(&p)) => Ok(p),
            _ => Err(CamError::bad_call(MSG_NOT_ASSET)),
        }
    }

    /// `deleteAsset`.
    ///
    /// # Errors
    /// Code 3 when the URL does not name an existing asset.
    pub fn delete_asset(&self, url: &str) -> CamResult<bool> {
        let p = self.asset_path(url)?;
        Ok(std::fs::remove_file(p).is_ok())
    }

    /// Writes a new asset named `name` (extension added) into a folder, uniquifying the name;
    /// returns its URL.
    ///
    /// # Errors
    /// Code 3 when the folder is not a folder of the library or takes no imports; code 1
    /// when the file system refuses.
    pub fn write_new_asset(&self, folder: &str, name: &str, bytes: &[u8]) -> CamResult<String> {
        let (u, dir) = self.local_folder(folder)?;
        if !LibraryKind::is_importable_scheme(&u.scheme) {
            return Err(CamError::bad_call(MSG_NO_IMPORT));
        }
        let ext = format!(".{}", self.kind.extensions()[0]);
        let stem = name.strip_suffix(ext.as_str()).unwrap_or(name);
        let unique = unique_name(&dir, stem, &ext);
        std::fs::create_dir_all(&dir)
            .and_then(|()| std::fs::write(dir.join(&unique), bytes))
            .map_err(|e| CamError::unexpected(format!("cannot write the asset: {e}")))?;
        Ok(u.join(&unique).to_string())
    }

    /// Replaces the content of an existing asset.
    ///
    /// # Errors
    /// Code 3 when the URL does not name an existing asset.
    pub fn overwrite_asset(&self, url: &str, bytes: &[u8]) -> CamResult<PathBuf> {
        let p = self.asset_path(url)?;
        std::fs::write(&p, bytes)
            .map_err(|e| CamError::unexpected(format!("cannot write the asset: {e}")))?;
        Ok(p)
    }
}

/// The file name of a path as text.
pub(crate) fn file_name(p: &Path) -> String {
    p.file_name()
        .and_then(|n| n.to_str())
        .unwrap_or_default()
        .to_string()
}

/// `name + ext` when free in `dir`, otherwise `name 2 + ext`, `name 3 + ext`, …
pub(crate) fn unique_name(dir: &Path, name: &str, ext: &str) -> String {
    let taken = |n: &str| {
        let lower = n.to_lowercase();
        std::fs::read_dir(dir)
            .map(|rd| {
                rd.flatten().any(|e| {
                    e.file_name()
                        .to_str()
                        .is_some_and(|f| f.to_lowercase() == lower)
                })
            })
            .unwrap_or(false)
    };
    let first = format!("{name}{ext}");
    if !taken(&first) {
        return first;
    }
    (2u32..)
        .map(|k| format!("{name} {k}{ext}"))
        .find(|n| !taken(n))
        .unwrap_or(first)
}
