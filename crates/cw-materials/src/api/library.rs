//! The loaded material libraries: the native set, user libraries loaded from library
//! package files, their listing order, and the materials and appearances of one library.
//!
//! The listing is rebuilt on every call: the open, non-hidden libraries sorted by display
//! name in UTF-16 code-unit order (case-sensitive, upper case first, shorter prefix first).
//! It is not load order; user libraries are merged into the same name order. When two open
//! libraries have the same display name, only one is listed (a native one before a user
//! one; among user libraries the one whose absolute path sorts first); the other stays open
//! and remembered but hidden.
//!
//! Decoding the asset streams of a library file is the job of a [`LibraryOpener`]; this
//! module keeps the library state and applies the API rules.

use std::path::{Path, PathBuf};

use super::asset::{ApiAsset, AssetKind, name_order, str_order};
use super::error::{ApiError, ApiResult};

/// Library ids of the native libraries (data identifiers).
pub mod ids {
    /// The additive manufacturing material library (the `Additive` package).
    pub const ADDITIVE: &str = "37F4D96F-FA9A-42A9-B954-B4E6A53A2515";
    /// The appearance library (content store `slib/content/advancedappearance`).
    pub const APPEARANCE: &str = "BA5EE55E-9982-449B-9D66-9F036540E140";
    /// The physical material library (content store `slib/content/advancedphysical`).
    pub const MATERIAL: &str = "C1EEA57C-3F56-45FC-B8CB-A9EC46A9994C";
    /// The nonlinear material library (the `Nonlinear Material Library` package).
    pub const NONLINEAR: &str = "3C7662D2-1441-4D2C-8CF9-1EC6E8BBF2FB";
    /// The per-user private visual library (`user/<user>/content/private`).
    pub const PRIVATE_VISUAL: &str = "757412C0-C857-46D3-B3DA-5852AE542230";
    /// The base appearance store: opened, never listed.
    pub const BASE_APPEARANCE: &str = "314DE259-5443-4621-BFBD-1730C6CC9AE9";
    /// The base physical store: opened, never listed.
    pub const BASE_PHYSICAL: &str = "AD121259-C03E-4A1D-92D8-59A22B4807AD";
}

/// File names of the native library packages in the shared library folder.
pub mod files {
    /// The favourites library, created at startup when missing.
    pub const FAVORITES: &str = "Favorites.matlib";
    /// The additive library; listed only when present.
    pub const ADDITIVE: &str = "Additive.matlib";
    /// The nonlinear library; listed only when present.
    pub const NONLINEAR: &str = "Nonlinear Material Library.matlib";
}

/// The id of the placeholder asset of the physical material library that is never listed.
pub const PLACEHOLDER_MATERIAL_ID: &str = "PhysMat";

/// A library's decoded content.
#[derive(Debug, Clone, PartialEq)]
pub struct LibraryContent {
    /// The library id: for a content store the GUID of its library-info record, for a
    /// library package the name of the GUID folder inside the package.
    pub id: String,
    /// The display name in the current language.
    pub display_name: String,
    /// Assets in the library's own order.
    pub assets: Vec<ApiAsset>,
}

/// Opens a library file into its content.
pub trait LibraryOpener {
    /// Open the library at `path`; `None` when the file cannot be opened as a library
    /// (not a library, corrupt, a directory).
    fn open(&mut self, path: &Path) -> Option<LibraryContent>;
}

/// One open library.
#[derive(Debug, Clone, PartialEq)]
pub struct OpenLibrary {
    /// Decoded content.
    pub content: LibraryContent,
    /// Display name used for listing and lookup.
    pub name: String,
    /// The file it was opened from, when it is a file.
    pub path: Option<PathBuf>,
    /// Shipped with the product: cannot be unloaded.
    pub native: bool,
    /// Opened but never listed (the base stores).
    pub hidden: bool,
}

/// The set of open libraries.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct MaterialLibraries {
    open: Vec<OpenLibrary>,
    /// The remembered user libraries as (display name, absolute path), in load order.
    pub remembered: Vec<(String, PathBuf)>,
    /// The id of the favourites library, empty when there is none.
    pub favorites_id: String,
}

/// True when two paths name the same file (filesystem identity: another spelling, a
/// relative path or a link all match).
#[must_use]
pub fn same_file(a: &Path, b: &Path) -> bool {
    #[cfg(unix)]
    {
        use std::os::unix::fs::MetadataExt;
        match (std::fs::metadata(a), std::fs::metadata(b)) {
            (Ok(x), Ok(y)) => x.dev() == y.dev() && x.ino() == y.ino(),
            _ => false,
        }
    }
    #[cfg(not(unix))]
    {
        match (std::fs::canonicalize(a), std::fs::canonicalize(b)) {
            (Ok(x), Ok(y)) => x == y,
            _ => false,
        }
    }
}

impl MaterialLibraries {
    /// An empty set.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// Add a native library at startup.
    pub fn add_native(&mut self, content: LibraryContent, path: Option<PathBuf>, hidden: bool) {
        let name = content.display_name.clone();
        self.open.push(OpenLibrary {
            content,
            name,
            path,
            native: true,
            hidden,
        });
    }

    /// Add the favourites library at startup (native, listed) and remember its id.
    pub fn add_favorites(&mut self, content: LibraryContent, path: Option<PathBuf>) {
        self.favorites_id.clone_from(&content.id);
        self.add_native(content, path, false);
    }

    /// Reopen the remembered user libraries: each pair whose file exists is opened under its
    /// stored name; missing or unopenable files are skipped but stay remembered.
    pub fn restore(&mut self, remembered: Vec<(String, PathBuf)>, opener: &mut dyn LibraryOpener) {
        for (name, path) in &remembered {
            if path.as_os_str().is_empty() || !path.exists() {
                continue;
            }
            if let Some(content) = opener.open(path) {
                // The same file listed twice: the later pair wins, one entry results.
                if let Some(existing) = self
                    .open
                    .iter_mut()
                    .find(|l| !l.native && l.content.id == content.id)
                {
                    existing.name.clone_from(name);
                    existing.path = Some(path.clone());
                    continue;
                }
                if self.open.iter().any(|l| l.content.id == content.id) {
                    continue;
                }
                self.open.push(OpenLibrary {
                    content,
                    name: name.clone(),
                    path: Some(path.clone()),
                    native: false,
                    hidden: false,
                });
            }
        }
        self.remembered = remembered;
    }

    fn listing(&self) -> Vec<&OpenLibrary> {
        let mut visible: Vec<&OpenLibrary> = self.open.iter().filter(|l| !l.hidden).collect();
        visible.sort_by(|a, b| {
            str_order(&a.name, &b.name)
                .then(b.native.cmp(&a.native))
                .then_with(|| {
                    let pa = a.path.as_deref().map(Path::as_os_str);
                    let pb = b.path.as_deref().map(Path::as_os_str);
                    pa.cmp(&pb)
                })
        });
        let mut out: Vec<&OpenLibrary> = Vec::with_capacity(visible.len());
        for l in visible {
            if out.last().is_none_or(|prev| prev.name != l.name) {
                out.push(l);
            }
        }
        out
    }

    /// The listed libraries' ids, in listing order.
    #[must_use]
    pub fn list(&self) -> Vec<String> {
        self.listing()
            .iter()
            .map(|l| l.content.id.clone())
            .collect()
    }

    /// Number of listed libraries.
    #[must_use]
    pub fn count(&self) -> usize {
        self.listing().len()
    }

    /// The `index`-th listed library's id.
    ///
    /// # Errors
    /// [`ApiError::Invalid`] for a negative index or one past the end.
    pub fn item(&self, index: i64) -> ApiResult<String> {
        usize::try_from(index)
            .ok()
            .and_then(|i| self.listing().get(i).map(|l| l.content.id.clone()))
            .ok_or(ApiError::Invalid)
    }

    /// The listed library with this display name (exact, case-sensitive).
    ///
    /// # Errors
    /// [`ApiError::Invalid`] for a null or empty name.
    pub fn item_by_name(&self, name: Option<&str>) -> ApiResult<Option<String>> {
        let name = name.filter(|s| !s.is_empty()).ok_or(ApiError::Invalid)?;
        Ok(self
            .listing()
            .iter()
            .find(|l| l.name == name)
            .map(|l| l.content.id.clone()))
    }

    /// The listed library with this id (exact, case-sensitive).
    ///
    /// # Errors
    /// [`ApiError::Invalid`] for a null or empty id.
    pub fn item_by_id(&self, id: Option<&str>) -> ApiResult<Option<String>> {
        let id = id.filter(|s| !s.is_empty()).ok_or(ApiError::Invalid)?;
        Ok(self
            .listing()
            .iter()
            .find(|l| l.content.id == id)
            .map(|l| l.content.id.clone()))
    }

    /// The open library with this id, listed or not.
    #[must_use]
    pub fn get(&self, id: &str) -> Option<&OpenLibrary> {
        self.open.iter().find(|l| l.content.id == id)
    }

    /// The open library with this id, mutably.
    pub fn get_mut(&mut self, id: &str) -> Option<&mut OpenLibrary> {
        self.open.iter_mut().find(|l| l.content.id == id)
    }

    /// Whether a library with this id is still open.
    #[must_use]
    pub fn is_valid(&self, id: &str) -> bool {
        self.get(id).is_some()
    }

    /// A library's display name.
    ///
    /// # Errors
    /// [`ApiError::Internal`] once the library is no longer open, or when its name is empty.
    pub fn name(&self, id: &str) -> ApiResult<String> {
        self.get(id)
            .map(|l| l.name.clone())
            .filter(|n| !n.is_empty())
            .ok_or(ApiError::Internal)
    }

    /// Whether the library is one of the native ones (false once it is no longer open).
    #[must_use]
    pub fn is_native(&self, id: &str) -> bool {
        self.get(id).is_some_and(|l| l.native)
    }

    /// Load a user library file and return its id.
    ///
    /// 1. A null or empty path fails with [`ApiError::Invalid`].
    /// 2. Nothing at the path fails with [`ApiError::Internal`] (a directory passes).
    /// 3. The path is made absolute.
    /// 4. A file already loaded as a user library (same file by identity) returns that
    ///    library; nothing is reopened or remembered again.
    /// 5. The display name reuses the name of a listed library that is the same file, or
    ///    else the file stem; while the name is taken, a counter is appended cumulatively
    ///    (`stem`, `stem1`, `stem12`, …).
    /// 6. The opener reads the file; a failure, or a library id already open, fails with
    ///    [`ApiError::Internal`]. There is no extension check.
    /// 7. The library is added and (name, path) remembered unless the path already is.
    /// 8. The library is looked up by its name; an empty name (a file named only by its
    ///    extension) fails with [`ApiError::Invalid`] although the library stays open.
    ///
    /// # Errors
    /// As listed above.
    pub fn load(
        &mut self,
        path: Option<&Path>,
        opener: &mut dyn LibraryOpener,
    ) -> ApiResult<String> {
        let path = path
            .filter(|p| !p.as_os_str().is_empty())
            .ok_or(ApiError::Invalid)?;
        if !path.exists() {
            return Err(ApiError::Internal);
        }
        let path = std::path::absolute(path).map_err(|_| ApiError::Internal)?;
        if let Some(existing) = self
            .open
            .iter()
            .find(|l| !l.native && l.path.as_deref().is_some_and(|p| same_file(p, &path)))
        {
            return Ok(existing.content.id.clone());
        }
        let listed_same = self
            .listing()
            .iter()
            .find(|l| l.path.as_deref().is_some_and(|p| same_file(p, &path)))
            .map(|l| l.name.clone());
        // The file name up to its last dot (which may be the first character).
        let mut name = listed_same.unwrap_or_else(|| {
            let file = path
                .file_name()
                .map(|s| s.to_string_lossy().into_owned())
                .unwrap_or_default();
            match file.rsplit_once('.') {
                Some((stem, _)) => stem.to_string(),
                None => file,
            }
        });
        let mut counter = 1u64;
        while self.open.iter().any(|l| !l.hidden && l.name == name) {
            name.push_str(&counter.to_string());
            counter += 1;
        }
        let content = opener.open(&path).ok_or(ApiError::Internal)?;
        if self.open.iter().any(|l| l.content.id == content.id) {
            return Err(ApiError::Internal);
        }
        self.open.push(OpenLibrary {
            content,
            name: name.clone(),
            path: Some(path.clone()),
            native: false,
            hidden: false,
        });
        if !self.remembered.iter().any(|(_, p)| *p == path) {
            self.remembered.push((name.clone(), path));
        }
        // The final lookup by name: an empty name fails the argument check although the
        // library is now open and remembered.
        if name.is_empty() {
            return Err(ApiError::Invalid);
        }
        self.listing()
            .iter()
            .find(|l| l.name == name)
            .map(|l| l.content.id.clone())
            .ok_or(ApiError::Internal)
    }

    /// Unload a user library: false for a native library or one that is not open;
    /// otherwise the library is closed, its remembered entry removed, and true returned.
    pub fn unload(&mut self, id: &str) -> bool {
        let Some(pos) = self.open.iter().position(|l| l.content.id == id) else {
            return false;
        };
        if self.open[pos].native {
            return false;
        }
        let removed = self.open.remove(pos);
        if let Some(path) = removed.path {
            self.remembered
                .retain(|(_, p)| !(*p == path || same_file(p, &path)));
        }
        true
    }

    /// Whether assets of this library can be edited (only the favourites library).
    #[must_use]
    pub fn is_writable(&self, id: &str) -> bool {
        !self.favorites_id.is_empty() && id == self.favorites_id
    }

    /// The assets of one kind in a library, in listing order: sorted by display name in
    /// UTF-16 order, duplicates kept in library order. The placeholder material of the
    /// physical material library is left out.
    #[must_use]
    pub fn assets(&self, id: &str, kind: AssetKind) -> Vec<&ApiAsset> {
        let Some(lib) = self.get(id) else {
            return Vec::new();
        };
        let mut out: Vec<&ApiAsset> = lib
            .content
            .assets
            .iter()
            .filter(|a| a.kind == kind)
            .filter(|a| !(id == ids::MATERIAL && a.id == PLACEHOLDER_MATERIAL_ID))
            .collect();
        out.sort_by(|a, b| name_order(&a.name, &b.name));
        out
    }
}

/// The lookups of a library's materials or appearances collection.
pub mod collection {
    use super::{ApiAsset, ApiError, ApiResult, AssetKind, MaterialLibraries};

    /// The `index`-th asset id.
    ///
    /// # Errors
    /// [`ApiError::Invalid`] for a negative index or one past the end.
    pub fn item(
        libs: &MaterialLibraries,
        lib: &str,
        kind: AssetKind,
        index: i64,
    ) -> ApiResult<String> {
        let items = libs.assets(lib, kind);
        usize::try_from(index)
            .ok()
            .and_then(|i| items.get(i).map(|a| a.id.clone()))
            .ok_or(ApiError::Invalid)
    }

    /// The first asset with this display name (exact, case-sensitive). Not found is `None`
    /// for materials and [`ApiError::Invalid`] for appearances.
    ///
    /// # Errors
    /// [`ApiError::Invalid`] for a null or empty name, and for an appearance not found.
    pub fn item_by_name(
        libs: &MaterialLibraries,
        lib: &str,
        kind: AssetKind,
        name: Option<&str>,
    ) -> ApiResult<Option<String>> {
        let name = name.filter(|s| !s.is_empty()).ok_or(ApiError::Invalid)?;
        let found = libs
            .assets(lib, kind)
            .into_iter()
            .find(|a| a.name == name)
            .map(|a| a.id.clone());
        match (found, kind) {
            (None, AssetKind::Appearance) => Err(ApiError::Invalid),
            (found, _) => Ok(found),
        }
    }

    /// The first asset with this id in listing order; not found is `None`.
    ///
    /// # Errors
    /// [`ApiError::Invalid`] for a null or empty id.
    pub fn item_by_id(
        libs: &MaterialLibraries,
        lib: &str,
        kind: AssetKind,
        id: Option<&str>,
    ) -> ApiResult<Option<String>> {
        let id = id.filter(|s| !s.is_empty()).ok_or(ApiError::Invalid)?;
        Ok(libs
            .assets(lib, kind)
            .into_iter()
            .find(|a| a.id == id)
            .map(|a| a.id.clone()))
    }

    /// Resolve a library asset again by (library id, asset id): `None` once the library is
    /// unloaded or the asset is gone, which makes the wrapper invalid.
    #[must_use]
    pub fn resolve<'a>(
        libs: &'a MaterialLibraries,
        lib: &str,
        kind: AssetKind,
        id: &str,
    ) -> Option<&'a ApiAsset> {
        libs.assets(lib, kind).into_iter().find(|a| a.id == id)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::HashMap;

    struct Opener(HashMap<PathBuf, LibraryContent>);

    impl LibraryOpener for Opener {
        fn open(&mut self, path: &Path) -> Option<LibraryContent> {
            let key = std::fs::canonicalize(path).ok()?;
            self.0.get(&key).cloned()
        }
    }

    fn content(id: &str, name: &str, assets: &[(&str, &str, AssetKind)]) -> LibraryContent {
        LibraryContent {
            id: id.into(),
            display_name: name.into(),
            assets: assets
                .iter()
                .map(|(aid, n, k)| ApiAsset::new(*k, "X", aid, n))
                .collect(),
        }
    }

    fn scratch(tag: &str) -> PathBuf {
        let dir =
            std::env::temp_dir().join(format!("cw-materials-lib-{tag}-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        dir
    }

    fn natives() -> MaterialLibraries {
        let mut libs = MaterialLibraries::new();
        libs.add_favorites(content("FAV", "Favorites Library", &[]), None);
        libs.add_native(content(ids::ADDITIVE, "Additive", &[]), None, false);
        libs.add_native(content(ids::MATERIAL, "Materials", &[]), None, false);
        libs.add_native(content(ids::BASE_PHYSICAL, "base", &[]), None, true);
        libs
    }

    #[test]
    fn listing_is_utf16_name_order_without_hidden() {
        let libs = natives();
        assert_eq!(libs.list(), [ids::ADDITIVE, "FAV", ids::MATERIAL]);
        assert_eq!(libs.count(), 3);
        assert_eq!(libs.item(-1), Err(ApiError::Invalid));
        assert_eq!(libs.item(3), Err(ApiError::Invalid));
        assert_eq!(libs.item_by_name(Some("")), Err(ApiError::Invalid));
        assert_eq!(libs.item_by_name(Some("materials")), Ok(None));
        assert_eq!(libs.item_by_id(Some(ids::BASE_PHYSICAL)), Ok(None));
        assert!(libs.is_valid(ids::BASE_PHYSICAL));
    }

    #[test]
    fn load_rules() {
        let dir = scratch("load");
        let a = dir.join("Mine.matlib");
        let b = dir.join("sub").join("Mine.matlib");
        let c = dir.join("other").join("Mine.matlib");
        let bad = dir.join("x.txt");
        std::fs::create_dir_all(b.parent().unwrap()).unwrap();
        std::fs::create_dir_all(c.parent().unwrap()).unwrap();
        for p in [&a, &b, &c, &bad] {
            std::fs::write(p, b"x").unwrap();
        }
        let mut map = HashMap::new();
        map.insert(
            std::fs::canonicalize(&a).unwrap(),
            content("U1", "ignored", &[]),
        );
        map.insert(
            std::fs::canonicalize(&b).unwrap(),
            content("U2", "ignored", &[]),
        );
        map.insert(
            std::fs::canonicalize(&c).unwrap(),
            content("U3", "ignored", &[]),
        );
        let mut opener = Opener(map);
        let mut libs = natives();
        assert_eq!(libs.load(None, &mut opener), Err(ApiError::Invalid));
        assert_eq!(
            libs.load(Some(Path::new("")), &mut opener),
            Err(ApiError::Invalid)
        );
        assert_eq!(
            libs.load(Some(&dir.join("missing")), &mut opener),
            Err(ApiError::Internal)
        );
        assert_eq!(libs.load(Some(&bad), &mut opener), Err(ApiError::Internal));
        assert_eq!(libs.load(Some(&dir), &mut opener), Err(ApiError::Internal));
        assert_eq!(libs.load(Some(&a), &mut opener), Ok("U1".into()));
        assert_eq!(libs.name("U1"), Ok("Mine".into()));
        // Same file again, through another spelling.
        let again = dir.join("sub").join("..").join("Mine.matlib");
        assert_eq!(libs.load(Some(&again), &mut opener), Ok("U1".into()));
        assert_eq!(libs.remembered.len(), 1);
        // Clashing stems get cumulative counters.
        assert_eq!(libs.load(Some(&b), &mut opener), Ok("U2".into()));
        assert_eq!(libs.name("U2"), Ok("Mine1".into()));
        assert_eq!(libs.load(Some(&c), &mut opener), Ok("U3".into()));
        assert_eq!(libs.name("U3"), Ok("Mine12".into()));
        assert_eq!(libs.remembered.len(), 3);
        // A file whose content id is already open fails.
        let dup = dir.join("dup.matlib");
        std::fs::write(&dup, b"x").unwrap();
        opener.0.insert(
            std::fs::canonicalize(&dup).unwrap(),
            content(ids::ADDITIVE, "", &[]),
        );
        assert_eq!(libs.load(Some(&dup), &mut opener), Err(ApiError::Internal));
        // Unload.
        assert!(!libs.unload(ids::ADDITIVE));
        assert!(!libs.unload("FAV"));
        assert!(libs.unload("U2"));
        assert!(!libs.unload("U2"));
        assert!(!libs.is_valid("U2"));
        assert_eq!(libs.name("U2"), Err(ApiError::Internal));
        assert!(!libs.is_native("U2"));
        assert_eq!(libs.remembered.len(), 2);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn same_name_user_library_is_hidden_and_case_sorts() {
        let dir = scratch("names");
        let lo = dir.join("aaa.matlib");
        let hi = dir.join("AAA.matlib");
        std::fs::write(&lo, b"x").unwrap();
        std::fs::write(&hi, b"x").unwrap();
        let mut map = HashMap::new();
        map.insert(std::fs::canonicalize(&lo).unwrap(), content("LO", "", &[]));
        map.insert(std::fs::canonicalize(&hi).unwrap(), content("HI", "", &[]));
        let mut opener = Opener(map);
        let mut libs = natives();
        libs.load(Some(&lo), &mut opener).unwrap();
        libs.load(Some(&hi), &mut opener).unwrap();
        let list = libs.list();
        assert_eq!(list.first().map(String::as_str), Some("HI"));
        assert_eq!(list.last().map(String::as_str), Some("LO"));
        // A restored library with a name already listed stays open but hidden.
        let mut libs2 = natives();
        let other = dir.join("o.matlib");
        std::fs::write(&other, b"x").unwrap();
        opener.0.insert(
            std::fs::canonicalize(&other).unwrap(),
            content("O", "", &[]),
        );
        libs2.restore(
            vec![
                ("Materials".into(), other.clone()),
                ("gone".into(), dir.join("gone.matlib")),
            ],
            &mut opener,
        );
        assert!(libs2.is_valid("O"));
        assert!(!libs2.list().contains(&"O".to_string()));
        assert_eq!(libs2.remembered.len(), 2);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn empty_stem_and_native_names() {
        let dir = scratch("empty");
        let empty = dir.join(".matlib");
        let clash = dir.join("Materials.matlib");
        std::fs::write(&empty, b"x").unwrap();
        std::fs::write(&clash, b"x").unwrap();
        let mut map = HashMap::new();
        map.insert(
            std::fs::canonicalize(&empty).unwrap(),
            content("E", "", &[]),
        );
        map.insert(
            std::fs::canonicalize(&clash).unwrap(),
            content("C", "", &[]),
        );
        let mut opener = Opener(map);
        let mut libs = natives();
        assert_eq!(libs.load(Some(&empty), &mut opener), Err(ApiError::Invalid));
        assert!(libs.is_valid("E"));
        assert_eq!(libs.list().first().map(String::as_str), Some("E"));
        assert_eq!(libs.name("E"), Err(ApiError::Internal));
        assert_eq!(libs.remembered.len(), 1);
        // A stem equal to a native name is renamed, not hidden.
        assert_eq!(libs.load(Some(&clash), &mut opener), Ok("C".into()));
        assert_eq!(libs.name("C"), Ok("Materials1".into()));
        assert!(libs.unload("E"));
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn library_collections() {
        let mut libs = MaterialLibraries::new();
        libs.add_native(
            content(
                ids::MATERIAL,
                "M",
                &[
                    ("1", "b", AssetKind::Material),
                    ("2", "B", AssetKind::Material),
                    ("3", "a", AssetKind::Material),
                    ("4", "x", AssetKind::Material),
                    ("5", "x", AssetKind::Material),
                    (PLACEHOLDER_MATERIAL_ID, "PhysMat", AssetKind::Material),
                    ("6", "app", AssetKind::Appearance),
                ],
            ),
            None,
            false,
        );
        let order: Vec<_> = libs
            .assets(ids::MATERIAL, AssetKind::Material)
            .iter()
            .map(|a| a.id.clone())
            .collect();
        assert_eq!(order, ["2", "3", "1", "4", "5"]);
        let m = AssetKind::Material;
        assert_eq!(
            collection::item(&libs, ids::MATERIAL, m, -1),
            Err(ApiError::Invalid)
        );
        assert_eq!(
            collection::item(&libs, ids::MATERIAL, m, 5),
            Err(ApiError::Invalid)
        );
        assert_eq!(
            collection::item_by_name(&libs, ids::MATERIAL, m, Some("A")),
            Ok(None)
        );
        assert_eq!(
            collection::item_by_name(&libs, ids::MATERIAL, m, Some("x")),
            Ok(Some("4".into()))
        );
        let ap = AssetKind::Appearance;
        assert_eq!(
            collection::item_by_name(&libs, ids::MATERIAL, ap, Some("zz")),
            Err(ApiError::Invalid)
        );
        assert_eq!(
            collection::item_by_id(&libs, ids::MATERIAL, ap, Some("zz")),
            Ok(None)
        );
        assert_eq!(
            collection::item_by_id(&libs, ids::MATERIAL, ap, None),
            Err(ApiError::Invalid)
        );
    }
}
