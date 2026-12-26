//! Tool libraries on the local file system (`ToolLibraries`) and tool queries (`ToolQuery`).
//!
//! Tool libraries follow their own URL rules, separate from the other asset libraries:
//!
//! - `toollibraryroot://<folder>/…` names the local library folders (`toollibraryroot://Local`
//!   is the local location) and `systemlibraryroot://<folder>/…` the shipped ones
//!   (`systemlibraryroot://Samples`); the bare roots list their top folders.
//! - Asset URLs name a library without its `.json` extension; a URL with the extension names
//!   the same library.
//! - Listing never fails: an unknown or missing folder lists nothing. The empty URL lists the
//!   virtual roots `all://`, `document://` and `vendor://`.
//! - A display name is the last component of the URL text, except for the named roots.
//! - New names are made unique with a counting suffix starting at 1 (` 1`, ` 2`, …).
//!
//! Vendor libraries (`vendor://<vendor>/`), cloud and hub libraries are remote catalogues and
//! list nothing here.

use std::path::{Path, PathBuf};

use super::folder::{file_name, sort_names};
use super::url::LibraryUrl;
use crate::enums::LibraryLocations;
use crate::error::{CamError, CamResult};
use crate::tool::{Tool, ToolLibrary, ToolType};

/// Local folders of the tool libraries.
#[derive(Clone, Debug, Default)]
pub struct ToolLibraryRoots {
    /// Folder behind `toollibraryroot://` (holds `Local` and any other user folders).
    pub user: Option<PathBuf>,
    /// Folder behind `systemlibraryroot://` (holds `Samples`).
    pub system: Option<PathBuf>,
    /// Whether deposition (directed-energy additive) tooling is enabled; when it is not,
    /// shipped libraries made only of deposition tools are not listed.
    pub deposition_enabled: bool,
}

/// The tool libraries (`ToolLibraries`).
#[derive(Clone, Debug)]
pub struct ToolLibraries {
    /// Folders behind the roots.
    pub roots: ToolLibraryRoots,
}

/// One match of a tool query (`ToolQueryResult`).
#[derive(Clone, Debug)]
pub struct ToolQueryResult {
    /// URL of the library holding the tool.
    pub tool_library_url: String,
    /// The library.
    pub tool_library: ToolLibrary,
    /// The tool.
    pub tool: Tool,
    /// Index of the tool in its library.
    pub tool_item_index: usize,
}

/// A tool query (`ToolQuery`).
#[derive(Clone, Debug, Default)]
pub struct ToolQuery {
    /// Vendor filter (case-insensitive; empty = all).
    pub vendor: String,
    url: String,
    location: Option<LibraryLocations>,
    /// Criteria (`name`, `name.min`, `name.max`).
    pub criteria: Vec<(String, serde_json::Value)>,
}

impl ToolQuery {
    /// The URL queried.
    #[must_use]
    pub fn url(&self) -> &str {
        &self.url
    }

    /// Sets the URL; the location follows it.
    pub fn set_url(&mut self, url: &str) {
        self.url = url.to_string();
        self.location = None;
    }

    /// The location queried.
    #[must_use]
    pub fn location(&self) -> Option<LibraryLocations> {
        self.location
    }

    /// Sets the location; the URL is cleared.
    pub fn set_location(&mut self, location: LibraryLocations) {
        self.location = Some(location);
        self.url.clear();
    }

    /// Matches inside one library (the URL and location are ignored).
    #[must_use]
    pub fn execute_in(&self, library: &ToolLibrary, library_url: &str) -> Vec<ToolQueryResult> {
        let crit: Vec<(&str, serde_json::Value)> = self
            .criteria
            .iter()
            .map(|(k, v)| (k.as_str(), v.clone()))
            .collect();
        library
            .query(&self.vendor, &crit)
            .into_iter()
            .filter_map(|i| {
                Some(ToolQueryResult {
                    tool_library_url: library_url.to_string(),
                    tool_library: library.clone(),
                    tool: library.item(i).ok()?.clone(),
                    tool_item_index: i,
                })
            })
            .collect()
    }
}

const VIRTUAL_ROOTS: [&str; 3] = ["all://", "document://", "vendor://"];

impl ToolLibraries {
    /// The libraries over `roots`.
    #[must_use]
    pub fn new(roots: ToolLibraryRoots) -> Self {
        ToolLibraries { roots }
    }

    /// `assetTypeName`.
    #[must_use]
    pub fn asset_type_name(&self) -> &'static str {
        "Tools-Asset"
    }

    /// `urlByLocation`.
    #[must_use]
    pub fn url_by_location(&self, location: LibraryLocations) -> String {
        super::folder::LibraryKind::Tool
            .url_by_location(location)
            .unwrap_or_default()
            .to_string()
    }

    fn base(&self, scheme: &str) -> Option<&Path> {
        match scheme {
            "toollibraryroot" => self.roots.user.as_deref(),
            "systemlibraryroot" => self.roots.system.as_deref(),
            _ => None,
        }
    }

    /// The local path of a URL (folder or library file stem) without checking existence.
    /// A trailing separator makes the URL name nothing.
    fn path_of(&self, url: &str) -> Option<(LibraryUrl, PathBuf)> {
        let u = LibraryUrl::parse(url);
        if !u.has_scheme || url.ends_with('/') && !u.path.is_empty() {
            return None;
        }
        let mut p = self.base(&u.scheme)?.to_path_buf();
        for c in u.components() {
            if c == "." || c == ".." {
                return None;
            }
            p.push(c);
        }
        Some((u, p))
    }

    /// `displayName`.
    #[must_use]
    pub fn display_name(&self, url: &str) -> String {
        match url {
            "toollibraryroot://Local" => return "Local".into(),
            "systemlibraryroot://Samples" => return "Built-in Library".into(),
            "document://" => return "Documents".into(),
            "vendor://" => return "Vendor".into(),
            "cloud://" => return "Cloud".into(),
            "hub://" => return "Hub Libraries".into(),
            _ => {}
        }
        let u = LibraryUrl::parse(url);
        if u.scheme == "file" {
            return String::new();
        }
        u.leaf().to_string()
    }

    /// `childFolderURLs` (never fails).
    #[must_use]
    pub fn child_folder_urls(&self, url: &str) -> Vec<String> {
        if url.is_empty() {
            return VIRTUAL_ROOTS.iter().map(|s| (*s).to_string()).collect();
        }
        let Some((u, dir)) = self.path_of(url) else {
            return Vec::new();
        };
        let (folders, _) = entries(&dir);
        folders
            .into_iter()
            .map(|f| u.join(&f).to_string())
            .collect()
    }

    /// `childAssetURLs`: the libraries directly in a folder in name order, named without
    /// extension (never fails).
    #[must_use]
    pub fn child_asset_urls(&self, url: &str) -> Vec<String> {
        let Some((u, dir)) = self.path_of(url) else {
            return Vec::new();
        };
        let (_, files) = entries(&dir);
        let mut stems: Vec<String> = files
            .iter()
            .filter_map(|f| f.strip_suffix(".json").map(str::to_string))
            .collect();
        sort_names(&mut stems);
        stems
            .into_iter()
            .map(|s| format!("{s}.json"))
            .filter_map(|f| {
                let stem = f.strip_suffix(".json")?;
                if u.scheme == "systemlibraryroot" && !self.roots.deposition_enabled {
                    let lib = load(&dir.join(&f)).ok()?;
                    if lib.count() > 0 && lib.tools().iter().all(|t| is_deposition(t.tool_type)) {
                        return None;
                    }
                }
                Some(u.join(stem).to_string())
            })
            .collect()
    }

    /// `doesPathExist`.
    #[must_use]
    pub fn does_path_exist(&self, url: &str) -> bool {
        if matches!(url, "all://" | "document://" | "vendor://") {
            return true;
        }
        let Some((u, p)) = self.path_of(url) else {
            return false;
        };
        if u.is_root() {
            return false;
        }
        p.is_dir() || library_file(&p).is_some()
    }

    /// `toolLibraryAtURL`: the library, or `None` when the URL names none.
    #[must_use]
    pub fn tool_library_at_url(&self, url: &str) -> Option<ToolLibrary> {
        let (_, p) = self.path_of(url)?;
        let file = library_file(&p)?;
        let mut lib = load(&file).ok()?;
        lib.url = Some(url.strip_suffix(".json").unwrap_or(url).to_string());
        Some(lib)
    }

    /// `createFolder`.
    ///
    /// # Errors
    /// Code 3 for an empty name or a parent that is not a folder; code 1 when the file
    /// system refuses.
    pub fn create_folder(&self, parent: &str, name: &str) -> CamResult<String> {
        if name.is_empty() {
            return Err(CamError::bad_call(super::folder::MSG_EMPTY_NAME));
        }
        let (u, dir) = self
            .path_of(parent)
            .filter(|(u, d)| {
                !u.is_root() && d.is_dir() || u.scheme == "toollibraryroot" && u.is_root()
            })
            .ok_or_else(|| CamError::bad_call(super::folder::MSG_NOT_FOLDER))?;
        let unique = unique_from_one(&dir, name, "");
        std::fs::create_dir_all(dir.join(&unique))
            .map_err(|e| CamError::unexpected(format!("cannot create the folder: {e}")))?;
        Ok(u.join(&unique).to_string())
    }

    /// `deleteFolder`.
    ///
    /// # Errors
    /// Code 3 when the URL is not an existing folder.
    pub fn delete_folder(&self, url: &str) -> CamResult<bool> {
        match self.path_of(url) {
            Some((u, p)) if !u.is_root() && p.is_dir() => Ok(std::fs::remove_dir_all(p).is_ok()),
            _ => Err(CamError::bad_call(format!(
                "the folder could not be deleted: no library at {url}"
            ))),
        }
    }

    /// `deleteAsset`.
    ///
    /// # Errors
    /// Code 3 when the URL does not name a library.
    pub fn delete_asset(&self, url: &str) -> CamResult<bool> {
        let file = self
            .path_of(url)
            .and_then(|(_, p)| library_file(&p))
            .ok_or_else(|| CamError::bad_call(super::folder::MSG_NOT_ASSET))?;
        Ok(std::fs::remove_file(file).is_ok())
    }

    /// `importToolLibrary`: writes the library as `<name>.json` in a local folder (unique
    /// name); returns its URL with the extension.
    ///
    /// # Errors
    /// Code 3 when the destination is not a writable local folder; code 1 when the file
    /// system refuses.
    pub fn import_tool_library(
        &self,
        library: &ToolLibrary,
        destination: &str,
        name: &str,
    ) -> CamResult<String> {
        let (u, dir) = self
            .path_of(destination)
            .filter(|(u, _)| u.scheme == "toollibraryroot")
            .ok_or_else(|| CamError::bad_call(super::folder::MSG_NO_IMPORT))?;
        let unique = unique_from_one(&dir, name, ".json");
        std::fs::create_dir_all(&dir)
            .and_then(|()| std::fs::write(dir.join(&unique), library.to_json_text()))
            .map_err(|e| CamError::unexpected(format!("cannot write the library: {e}")))?;
        Ok(u.join(&unique).to_string())
    }

    /// `updateToolLibrary`.
    ///
    /// # Errors
    /// Code 1 when the URL names no existing library.
    pub fn update_tool_library(&self, url: &str, library: &ToolLibrary) -> CamResult<bool> {
        let with_ext = if url.ends_with(".json") {
            url.to_string()
        } else {
            format!("{url}.json")
        };
        let file = self
            .path_of(url)
            .filter(|(u, _)| u.scheme == "toollibraryroot")
            .and_then(|(_, p)| library_file(&p))
            .ok_or_else(|| CamError::unexpected(format!("no tool library at {with_ext}")))?;
        std::fs::write(file, library.to_json_text())
            .map_err(|e| CamError::unexpected(format!("cannot write the library: {e}")))?;
        Ok(true)
    }

    /// `ToolQuery.execute` over a location or URL: every library below it, folder by folder.
    #[must_use]
    pub fn execute(&self, query: &ToolQuery) -> Vec<ToolQueryResult> {
        let root = match query.location {
            Some(l) => self.url_by_location(l),
            None => query.url.clone(),
        };
        let mut out = Vec::new();
        self.query_folder(query, &root, &mut out);
        out
    }

    fn query_folder(&self, query: &ToolQuery, url: &str, out: &mut Vec<ToolQueryResult>) {
        if let Some(lib) = self.tool_library_at_url(url) {
            out.extend(query.execute_in(&lib, url));
            return;
        }
        for a in self.child_asset_urls(url) {
            if let Some(lib) = self.tool_library_at_url(&a) {
                out.extend(query.execute_in(&lib, &a));
            }
        }
        for f in self.child_folder_urls(url) {
            self.query_folder(query, &f, out);
        }
    }
}

fn is_deposition(t: ToolType) -> bool {
    matches!(
        t,
        ToolType::LaserPowder | ToolType::LaserWire | ToolType::ElectricArcWire
    )
}

fn entries(dir: &Path) -> (Vec<String>, Vec<String>) {
    let mut folders = Vec::new();
    let mut files = Vec::new();
    if let Ok(rd) = std::fs::read_dir(dir) {
        for e in rd.flatten() {
            let name = file_name(&e.path());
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

/// The library file of a URL path: the path itself when it ends in `.json`, otherwise the
/// path with `.json` added.
fn library_file(p: &Path) -> Option<PathBuf> {
    let name = file_name(p);
    let file = if name.ends_with(".json") {
        p.to_path_buf()
    } else {
        p.with_file_name(format!("{name}.json"))
    };
    file.is_file().then_some(file)
}

fn load(p: &Path) -> CamResult<ToolLibrary> {
    let text = std::fs::read_to_string(p)
        .map_err(|e| CamError::unexpected(format!("cannot read the library: {e}")))?;
    ToolLibrary::from_json_text(&text)
}

/// `name + ext` when free (exact match), otherwise `name 1 + ext`, `name 2 + ext`, …
fn unique_from_one(dir: &Path, name: &str, ext: &str) -> String {
    let first = format!("{name}{ext}");
    if !dir.join(&first).exists() {
        return first;
    }
    (1u32..)
        .map(|k| format!("{name} {k}{ext}"))
        .find(|n| !dir.join(n).exists())
        .unwrap_or(first)
}
