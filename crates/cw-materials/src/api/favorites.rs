//! The favourites library file: a library package that is created when missing and written
//! at once after every change.
//!
//! A new file is an empty package with a fresh package GUID and a fresh library GUID, and
//! `embed option` 5 (resources embedded, thumbnails only); a commit that finds the file gone
//! creates it again under the library's id. Each commit opens the file,
//! writes every favourites asset that is new or changed since the last commit (with the
//! assets it links) and commits the package; the thumbnails of the written assets are
//! embedded on the way.

use std::collections::BTreeMap;
use std::path::{Path, PathBuf};

use super::asset::ApiAsset;
use super::context::FavoritesStore;
use super::library::LibraryContent;
use crate::error::{MaterialsError, Result};
use crate::libpackage::{PackageFile, PackageLibrary};
use crate::matlib::MatLib;
use crate::native::{NativeCatalog, NativePackage};
use crate::package_meta::{LocalTime, PackageTree};
use crate::store::Schema;

/// The `embed option` of a new favourites file.
pub const FAVORITES_EMBED_OPTION: u32 = 5;

/// The display name of the favourites library.
pub const FAVORITES_NAME: &str = "Favorites Library";

/// A fresh GUID: upper case, hyphenated 8-4-4-4-12, no braces.
#[must_use]
pub fn new_guid() -> String {
    uuid::Uuid::new_v4().hyphenated().to_string().to_uppercase()
}

/// The local time now.
#[must_use]
pub fn local_now() -> LocalTime {
    use chrono::{Datelike, Timelike};
    let t = chrono::Local::now();
    LocalTime {
        year: t.year(),
        month: t.month(),
        day: t.day(),
        hour: t.hour(),
        minute: t.minute(),
        second: t.second(),
    }
}

/// Every schema of the catalogue's stores and packages, by name; the first of a name wins.
#[must_use]
pub fn catalog_schemas(catalog: &NativeCatalog) -> BTreeMap<String, Schema> {
    let mut out = BTreeMap::new();
    for s in &catalog.stores {
        for schema in s.store.schemas() {
            out.entry(schema.uid.clone())
                .or_insert_with(|| schema.clone());
        }
    }
    for p in &catalog.packages {
        for (name, schema) in &p.library.schemas {
            out.entry(name.clone()).or_insert_with(|| schema.clone());
        }
    }
    out
}

fn io(e: &std::io::Error) -> MaterialsError {
    MaterialsError::MatLib(format!("favourites file: {e}"))
}

/// The library folder of a package: the folder linked from the package root.
fn library_folder(container: &MatLib) -> Result<String> {
    let tree = PackageTree::read(container)?;
    tree.folders
        .get("")
        .and_then(|r| r.links.folders.iter().next().cloned())
        .ok_or_else(|| MaterialsError::MatLib("favourites file has no library folder".into()))
}

/// Gives the bytes of a local file, none when it does not exist.
pub type FileReader = Box<dyn Fn(&str) -> Option<Vec<u8>>>;

/// The favourites library file.
pub struct PackageFavorites {
    path: PathBuf,
    schemas: BTreeMap<String, Schema>,
    committed: BTreeMap<String, ApiAsset>,
    thumbnails: FileReader,
}

impl std::fmt::Debug for PackageFavorites {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("PackageFavorites")
            .field("path", &self.path)
            .finish_non_exhaustive()
    }
}

impl PackageFavorites {
    /// Open the favourites file at `path`, creating an empty one when it is missing, and
    /// return the store with the library's content. `schemas` encode the written assets;
    /// `thumbnails` gives the bytes of a thumbnail file to embed (none when it does not
    /// exist).
    ///
    /// # Errors
    /// The file cannot be read, written or decoded.
    pub fn open_or_create(
        path: &Path,
        schemas: BTreeMap<String, Schema>,
        thumbnails: FileReader,
    ) -> Result<(Self, LibraryContent)> {
        if !path.exists() {
            let now = local_now();
            let bytes = PackageFile::create(
                &new_guid(),
                &new_guid(),
                FAVORITES_EMBED_OPTION,
                false,
                &now,
            )
            .commit(&now)?
            .write()?;
            std::fs::write(path, bytes).map_err(|e| io(&e))?;
        }
        let container = MatLib::parse(&std::fs::read(path).map_err(|e| io(&e))?)?;
        let id = library_folder(&container)?;
        let library = PackageLibrary::decode(&id, |m| {
            container.member(&format!("{id}/{m}")).map(<[u8]>::to_vec)
        })?;
        let prefix = format!("{id}/Resources/");
        let resources = container
            .members
            .iter()
            .filter_map(|m| Some((m.name.strip_prefix(&prefix)?.to_owned(), m.data.clone())))
            .collect();
        let content = super::native::package_content(
            &NativePackage {
                name: "Favorites".into(),
                library,
                resources,
            },
            FAVORITES_NAME,
        );
        let committed = content
            .assets
            .iter()
            .map(|a| (a.id.clone(), a.clone()))
            .collect();
        Ok((
            Self {
                path: path.to_owned(),
                schemas,
                committed,
                thumbnails,
            },
            content,
        ))
    }

    fn write(&mut self, content: &LibraryContent) -> Result<()> {
        let now = local_now();
        if !self.path.exists() {
            let bytes = PackageFile::create(
                &new_guid(),
                &content.id,
                FAVORITES_EMBED_OPTION,
                false,
                &now,
            )
            .commit(&now)?
            .write()?;
            std::fs::write(&self.path, bytes).map_err(|e| io(&e))?;
            self.committed.clear();
        }
        let container = MatLib::parse(&std::fs::read(&self.path).map_err(|e| io(&e))?)?;
        let id = library_folder(&container)?;
        let mut file = PackageFile::open(container, &id, false)?;
        for a in &content.assets {
            if self.committed.get(&a.id) == Some(a) {
                continue;
            }
            for mut p in super::package_out::package_assets(a, &a.id, &self.schemas)? {
                file.embed_thumbnails(&mut p, &*self.thumbnails, &now);
                file.put(&p, &self.schemas)?;
            }
        }
        let bytes = file.commit(&now)?.write()?;
        std::fs::write(&self.path, bytes).map_err(|e| io(&e))?;
        self.committed = content
            .assets
            .iter()
            .map(|a| (a.id.clone(), a.clone()))
            .collect();
        Ok(())
    }
}

impl FavoritesStore for PackageFavorites {
    fn commit(&mut self, content: &LibraryContent) -> bool {
        self.write(content).is_ok()
    }

    fn new_id(&mut self) -> String {
        new_guid()
    }
}
