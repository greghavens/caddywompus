//! Post configurations (`PostConfiguration`), post queries (`PostConfigurationQuery`) and the
//! post library (`PostLibrary`).
//!
//! A post configuration's metadata comes from interrogating the post: the post engine runs the
//! script in its metadata mode and reports the configuration globals (vendor, description,
//! capabilities, revision, extension, MIME type, keywords). Interrogations are cached per post
//! file, keyed by path and invalidated when the file changes.

use std::cell::RefCell;
use std::collections::BTreeMap;
use std::path::{Path, PathBuf};
use std::time::SystemTime;

use serde_json::Value as Json;

use super::folder::FolderLibrary;
use crate::enums::{LibraryLocations, post_capabilities};
use crate::error::{CamError, CamResult};

/// What interrogating a post reports (`--interrogate`).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Interrogation {
    /// The whole interrogation document.
    pub document: Json,
}

impl Interrogation {
    fn str_of(&self, key: &str) -> String {
        match self.document.get(key) {
            Some(Json::String(s)) => s.clone(),
            Some(Json::Object(o)) => o
                .get("value")
                .and_then(Json::as_str)
                .unwrap_or_default()
                .to_string(),
            _ => String::new(),
        }
    }
}

/// Runs a post in metadata mode.
pub trait PostInterrogator {
    /// Interrogates the post at `path`.
    ///
    /// # Errors
    /// When the post cannot be evaluated.
    fn interrogate(&self, path: &Path) -> CamResult<Interrogation>;
}

/// A post configuration (`PostConfiguration`).
#[derive(Clone, Debug, PartialEq)]
pub struct PostConfiguration {
    /// Library URL, or empty for a configuration made from content.
    pub url: String,
    /// Path of the `.cps` file.
    pub path: PathBuf,
    /// `vendor`.
    pub vendor: String,
    /// `description`.
    pub description: String,
    /// `capability` (API `PostCapabilities` bits).
    pub capability: u32,
    /// `version`: the `$Revision` of the script.
    pub version: String,
    /// `extension` (output file extension without the dot).
    pub extension: String,
    /// `mimetype`.
    pub mimetype: String,
    /// `keywords`.
    pub keywords: Vec<String>,
}

impl PostConfiguration {
    /// A configuration from an interrogation.
    #[must_use]
    pub fn from_interrogation(url: &str, path: &Path, i: &Interrogation) -> Self {
        let engine_caps = i
            .document
            .get("capabilities")
            .and_then(Json::as_u64)
            .unwrap_or(0);
        PostConfiguration {
            url: url.to_string(),
            path: path.to_path_buf(),
            vendor: i.str_of("vendor"),
            description: i.str_of("description"),
            capability: post_capabilities::from_engine(u32::try_from(engine_caps).unwrap_or(0)),
            version: i.str_of("revision"),
            extension: i.str_of("extension"),
            mimetype: i.str_of("mimetype"),
            keywords: i
                .str_of("keywords")
                .split_whitespace()
                .map(str::to_string)
                .collect(),
        }
    }
}

/// A post query (`PostConfigurationQuery`).
#[derive(Clone, Debug, Default)]
pub struct PostConfigurationQuery {
    /// Vendor filter (case-insensitive; empty = all).
    pub vendor: String,
    /// Capability filter (API bits; 0 = all).
    pub capability: u32,
    url: String,
    location: Option<LibraryLocations>,
}

impl PostConfigurationQuery {
    /// The URL queried.
    #[must_use]
    pub fn url(&self) -> &str {
        &self.url
    }

    /// Sets the URL; the location follows from it.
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
    pub fn set_location(&mut self, l: LibraryLocations) {
        self.location = Some(l);
        self.url.clear();
    }
}

/// The post library (`PostLibrary`).
pub struct PostLibrary {
    /// Folder behaviour.
    pub folders: FolderLibrary,
    interrogator: Box<dyn PostInterrogator>,
    cache: RefCell<BTreeMap<PathBuf, (Option<SystemTime>, Interrogation)>>,
}

impl std::fmt::Debug for PostLibrary {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("PostLibrary")
            .field("folders", &self.folders)
            .finish_non_exhaustive()
    }
}

impl PostLibrary {
    /// A post library interrogating with `interrogator`.
    #[must_use]
    pub fn new(folders: FolderLibrary, interrogator: Box<dyn PostInterrogator>) -> Self {
        PostLibrary {
            folders,
            interrogator,
            cache: RefCell::new(BTreeMap::new()),
        }
    }

    fn interrogate(&self, path: &Path) -> CamResult<Interrogation> {
        let stamp = std::fs::metadata(path).and_then(|m| m.modified()).ok();
        if let Some((s, i)) = self.cache.borrow().get(path)
            && *s == stamp
        {
            return Ok(i.clone());
        }
        let i = self.interrogator.interrogate(path)?;
        self.cache
            .borrow_mut()
            .insert(path.to_path_buf(), (stamp, i.clone()));
        Ok(i)
    }

    /// `createQuery(location)`.
    ///
    /// # Errors
    /// Code 3 for a location the library does not serve.
    pub fn create_query(&self, location: LibraryLocations) -> CamResult<PostConfigurationQuery> {
        self.folders.url_by_location(location)?;
        let mut q = PostConfigurationQuery::default();
        q.set_location(location);
        Ok(q)
    }

    /// `PostConfigurationQuery.execute`.
    #[must_use]
    pub fn execute(&self, q: &PostConfigurationQuery) -> Vec<PostConfiguration> {
        let root = match q.location {
            Some(l) => match self.folders.url_by_location(l) {
                Ok(u) => u,
                Err(_) => return Vec::new(),
            },
            None => q.url.clone(),
        };
        let Ok(assets) = self.folders.child_asset_urls(&root) else {
            return Vec::new();
        };
        assets
            .iter()
            .filter_map(|a| self.post_configuration_at_url(a))
            .filter(|p| q.vendor.is_empty() || p.vendor.eq_ignore_ascii_case(&q.vendor))
            .filter(|p| q.capability == 0 || p.capability & q.capability != 0)
            .collect()
    }

    /// `postConfigurationAtURL`.
    #[must_use]
    pub fn post_configuration_at_url(&self, url: &str) -> Option<PostConfiguration> {
        let path = self.folders.asset_path(url).ok()?;
        let i = self.interrogate(&path).ok()?;
        Some(PostConfiguration::from_interrogation(url, &path, &i))
    }

    /// `childPostConfigurations`: `None` for a URL that is not a folder.
    #[must_use]
    pub fn child_post_configurations(&self, url: &str) -> Option<Vec<PostConfiguration>> {
        let assets = self.folders.child_asset_urls(url).ok()?;
        Some(
            assets
                .iter()
                .filter_map(|a| self.post_configuration_at_url(a))
                .collect(),
        )
    }

    /// `importPostConfiguration`: copies the post's script into a folder as
    /// `<name>.cps` (unique name).
    ///
    /// # Errors
    /// Code 3 for a folder that takes no imports; code 1 when the script cannot be read.
    pub fn import_post_configuration(
        &self,
        post: &PostConfiguration,
        destination: &str,
        name: &str,
    ) -> CamResult<String> {
        let bytes = std::fs::read(&post.path)
            .map_err(|e| CamError::unexpected(format!("cannot read the post: {e}")))?;
        self.folders.write_new_asset(destination, name, &bytes)
    }

    /// `PostConfiguration.createFromContent`: writes the script to `scratch` and interrogates
    /// it.
    ///
    /// # Errors
    /// Code 1 when the script cannot be written; the interrogator's error when it does not
    /// evaluate.
    pub fn create_from_content(
        &self,
        content: &str,
        scratch: &Path,
    ) -> CamResult<PostConfiguration> {
        std::fs::create_dir_all(scratch)
            .and_then(|()| std::fs::write(scratch.join("post.cps"), content))
            .map_err(|e| CamError::unexpected(format!("cannot write the post: {e}")))?;
        let path = scratch.join("post.cps");
        let i = self.interrogator.interrogate(&path)?;
        Ok(PostConfiguration::from_interrogation("", &path, &i))
    }
}
