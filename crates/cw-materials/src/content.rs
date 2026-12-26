//! Where the content an appearance library points at lives on disk: the two SPD library
//! files behind the library names used in link values, the material library folder, and
//! the mapping of binary (texture) property values to local files.
//!
//! The binary table of an SPD library (`__spd_binaries__.xml`) indexes the separately
//! packaged original content; its offsets are never used locally. A texture value is
//! instead mapped to a file under the material library's `assetlibrary_base.fbm` folder
//! (the search path registered for the base library), following [`map_texture`].
//!
//! Paths here are strings with `/` separators, normalised lexically (see [`normalize`]).

use std::path::Path;

/// The library name of `library.spdc` in link and binary values (`ProteinLibrary#…`).
pub const PROTEIN_LIBRARY: &str = "ProteinLibrary";
/// The library name of `prism_library.spdc`.
pub const PRISM_LIBRARY: &str = "PrismLibrary";

/// The file a library name stands for: a fixed two-entry table (the name is not stored in
/// the files themselves). `None` for any other name.
#[must_use]
pub fn library_file_name(name: &str) -> Option<&'static str> {
    match name {
        PROTEIN_LIBRARY => Some("library.spdc"),
        PRISM_LIBRARY => Some("prism_library.spdc"),
        _ => None,
    }
}

/// The library file for `name` in the application's own folder (where both files are
/// installed), or `None` for an unknown name.
#[must_use]
pub fn library_path(install_dir: &str, name: &str) -> Option<String> {
    library_file_name(name).map(|file| join(install_dir, file))
}

/// An error locating content.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum ContentError {
    /// The global (or per-user fallback) material library folder does not exist; the lookup
    /// stops there.
    MissingMaterialLibrary(String),
    /// A texture value has a `:` after its last `#` but no `.` to take an extension from.
    ColonWithoutExtension(String),
}

impl std::fmt::Display for ContentError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::MissingMaterialLibrary(path) => {
                write!(f, "material library folder {path} does not exist")
            }
            Self::ColonWithoutExtension(value) => {
                write!(f, "texture value {value} has a ':' but no extension")
            }
        }
    }
}

impl std::error::Error for ContentError {}

/// Lexical normalisation: `\` becomes `/`, empty and `.` segments are dropped, and `..`
/// removes the preceding normal segment (it is dropped at a root — `/` or a drive — and
/// kept at the start of a relative path). A leading `/` and a trailing `/` are kept.
#[must_use]
pub fn normalize(path: &str) -> String {
    let path = path.replace('\\', "/");
    let absolute = path.starts_with('/');
    let trailing = path.len() > 1 && path.ends_with('/');
    let mut parts: Vec<&str> = Vec::new();
    for segment in path.split('/') {
        match segment {
            "" | "." => {}
            ".." => match parts.last() {
                // `..` at a root (`/` or a drive) stays at the root.
                Some(&last) if parts.len() == 1 && last.ends_with(':') => {}
                Some(&last) if last != ".." => {
                    parts.pop();
                }
                _ if absolute && parts.is_empty() => {}
                _ => parts.push(".."),
            },
            other => parts.push(other),
        }
    }
    let mut out = String::new();
    if absolute {
        out.push('/');
    }
    out.push_str(&parts.join("/"));
    if trailing && !parts.is_empty() {
        out.push('/');
    }
    out
}

/// Join with a `/` only when neither side already supplies a separator.
#[must_use]
pub fn join(left: &str, right: &str) -> String {
    if left.is_empty() {
        return right.to_string();
    }
    if left.ends_with(['/', '\\']) || right.starts_with(['/', '\\']) {
        format!("{left}{right}")
    } else {
        format!("{left}/{right}")
    }
}

/// The inputs of the material library folder lookup.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct LibraryLocation<'a> {
    /// The application's own folder.
    pub exe_dir: &'a str,
    /// The core add-in folder.
    pub core_addin_dir: &'a str,
    /// The current tag of the library history (e.g. `5.0.0`).
    pub tag: &'a str,
    /// The product runs as a server edition.
    pub server_edition: bool,
    /// The `GlobalInstall` application option; on when non-empty and not exactly `0`.
    pub global_install: &'a str,
    /// The `InstallOrigin` option; `ODIS` adds the stream folder.
    pub install_origin: &'a str,
    /// The `InstallStream` option (`production` when empty).
    pub install_stream: &'a str,
    /// The server-type option; `STAGING` changes the writability probe file.
    pub server_type: &'a str,
    /// `%ALLUSERSPROFILE%`.
    pub all_users_profile: &'a str,
    /// `%LOCALAPPDATA%`.
    pub local_app_data: &'a str,
    /// The `_REDUCEDLIB` environment variable (empty when unset).
    pub reduced_lib: &'a str,
}

/// The material library folder, trying in order (every candidate normalised):
///
/// 1. `<exe dir>/Material Library`, if it exists;
/// 2. `<core add-in dir>/Material Library`, if it exists;
/// 3. for a server edition, or when `GlobalInstall` is off: `<exe
///    dir>/../../../Common/Material Library/<tag>` if it exists, otherwise `<_REDUCEDLIB>`
///    joined with `MaterialLibrary/Material Library`, returned without an existence check;
/// 4. otherwise the global folder `<ALLUSERSPROFILE>/caddywompus/Common[/<stream>]/Material
///    Library/<tag>` (the stream folder only for an `ODIS` install: the install stream, or
///    `production`). It must exist, else [`ContentError::MissingMaterialLibrary`]. When its
///    `adexmtsv_prod.cfg` (`adexmtsv.cfg` for the `STAGING` server type) opens for reading
///    and writing, it is the result; otherwise `<LOCALAPPDATA>/caddywompus/Common/Material
///    Library/<tag>`, which must exist as well.
///
/// `exists` tests for any file-system object; `opens_read_write` opens an existing file.
pub fn material_library_dir(
    loc: &LibraryLocation<'_>,
    exists: impl Fn(&str) -> bool,
    opens_read_write: impl Fn(&str) -> bool,
) -> Result<String, ContentError> {
    for base in [loc.exe_dir, loc.core_addin_dir] {
        let candidate = normalize(&join(base, "Material Library"));
        if exists(&candidate) {
            return Ok(candidate);
        }
    }
    let global = !loc.global_install.is_empty() && loc.global_install != "0";
    if loc.server_edition || !global {
        let relative = normalize(&join(
            &join(loc.exe_dir, "../../../Common/Material Library"),
            loc.tag,
        ));
        if exists(&relative) {
            return Ok(relative);
        }
        return Ok(normalize(&join(
            loc.reduced_lib,
            "MaterialLibrary/Material Library",
        )));
    }
    let mut common = join(
        &join(loc.all_users_profile, crate::interop::SHARED_FOLDER),
        "Common",
    );
    if loc.install_origin == "ODIS" {
        let stream = if loc.install_stream.is_empty() {
            "production"
        } else {
            loc.install_stream
        };
        common = join(&common, stream);
    }
    let global_dir = normalize(&join(&join(&common, "Material Library"), loc.tag));
    if !exists(&global_dir) {
        return Err(ContentError::MissingMaterialLibrary(global_dir));
    }
    let probe = if loc.server_type == "STAGING" {
        "adexmtsv.cfg"
    } else {
        "adexmtsv_prod.cfg"
    };
    if opens_read_write(&join(&global_dir, probe)) {
        return Ok(global_dir);
    }
    let local = normalize(&join(
        &join(
            &join(loc.local_app_data, crate::interop::SHARED_FOLDER),
            "Common/Material Library",
        ),
        loc.tag,
    ));
    if exists(&local) {
        Ok(local)
    } else {
        Err(ContentError::MissingMaterialLibrary(local))
    }
}

/// The texture root of a material library folder: `<dir>/assetlibrary_base.fbm`.
#[must_use]
pub fn texture_root(material_library_dir: &str) -> String {
    normalize(&join(material_library_dir, "assetlibrary_base.fbm"))
}

/// Resolves relative content paths against the registered search paths: for every loaded
/// library file, the sibling folder of the same name with the extension `.fbm`, when it is
/// a folder at load time.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct PathResolver {
    search_paths: Vec<String>,
}

impl PathResolver {
    /// A resolver with no search paths.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// Register the `.fbm` folder beside `library_file` when `is_dir` says it is a folder.
    /// Returns whether it was registered.
    pub fn load_library(&mut self, library_file: &str, is_dir: impl Fn(&str) -> bool) -> bool {
        let folder = fbm_folder(library_file);
        if is_dir(&folder) && !self.search_paths.contains(&folder) {
            self.search_paths.push(folder);
            true
        } else {
            false
        }
    }

    /// Unregister the `.fbm` folder of an unloaded library.
    pub fn unload_library(&mut self, library_file: &str) {
        let folder = fbm_folder(library_file);
        self.search_paths.retain(|p| *p != folder);
    }

    /// The registered search paths, in registration order.
    #[must_use]
    pub fn search_paths(&self) -> &[String] {
        &self.search_paths
    }

    /// Resolve `path`: empty fails; one trailing `/` or `\` is removed; an absolute path
    /// resolves to itself when it exists; a relative path is normalised and joined to each
    /// search path in turn, resolving to the first join that exists. No case folding.
    pub fn resolve(&self, path: &str, exists: impl Fn(&str) -> bool) -> Option<String> {
        if path.is_empty() {
            return None;
        }
        let path = path
            .strip_suffix('/')
            .or_else(|| path.strip_suffix('\\'))
            .unwrap_or(path);
        if is_absolute(path) {
            return exists(path).then(|| path.to_string());
        }
        let relative = normalize(path);
        self.search_paths
            .iter()
            .map(|base| join(base, &relative))
            .find(|candidate| exists(candidate))
    }
}

/// `<dir>/<stem>.fbm` for a library file path.
fn fbm_folder(library_file: &str) -> String {
    let file = library_file.replace('\\', "/");
    let (dir, name) = file.rsplit_once('/').unwrap_or(("", &file));
    let stem = name.rsplit_once('.').map_or(name, |(stem, _)| stem);
    normalize(&join(dir, &format!("{stem}.fbm")))
}

/// A `/`-rooted path or one with a drive (`C:`) or UNC (`\\`) prefix.
fn is_absolute(path: &str) -> bool {
    let bytes = path.as_bytes();
    path.starts_with(['/', '\\'])
        || (bytes.len() >= 2 && bytes[1] == b':' && bytes[0].is_ascii_alphabetic())
}

/// Which asset a binary property value belongs to: the mapping rules differ.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TextureOwner {
    /// Any binary property of a `Metal` asset.
    Metal,
    /// The `unifiedbitmap_Bitmap` property of a `UnifiedBitmap` asset.
    UnifiedBitmap,
    /// The `bumpmap_Bitmap` property of a `BumpMap` asset.
    BumpMap,
}

/// The three resolution tiers of the original content, tried 3, 2, 1.
const TIER_PREFIXES: [&str; 3] = [
    "materials/textures/3/mats/",
    "materials/textures/2/mats/",
    "materials/textures/1/mats/",
];
/// The legacy content prefix stripped for `Metal` values.
const FBM_PREFIX: &str = "materials/2012/assetlibrary_base.fbm/";
/// The single local tier folder every tier maps to.
const LOCAL_TIER: &str = "1/Mats/";

/// The first relative path a binary value maps to, before resolution; `Ok(None)` when the
/// value gets no mapping. Steps, in order:
///
/// 1. the value is cut at its first NUL and split at its last `#`; a `Metal` value without
///    `#` is skipped, the other owners use the whole value; an empty text is skipped;
/// 2. a text that already exists as written (`direct_exists`) gets no mapping;
/// 3. a text with a `:` maps to `cloud/resource/1/` + the part after the last `:` + the
///    part from the last `.` of the whole text (so the extension repeats when the dot
///    follows the colon); a `:` without any `.` is [`ContentError::ColonWithoutExtension`];
/// 4. otherwise a case-sensitive prefix `materials/textures/N/mats/` (N = 3, 2, 1) maps to
///    `1/Mats/` + the rest; for `Metal` the prefix `materials/2012/assetlibrary_base.fbm/`
///    is stripped and any other text is skipped; for the bitmap owners any other text maps
///    to `1/Mats/` + the whole text. Backslashes are not normalised first.
pub fn texture_candidate(
    owner: TextureOwner,
    value: &str,
    direct_exists: impl Fn(&str) -> bool,
) -> Result<Option<String>, ContentError> {
    let value = value.split('\0').next().unwrap_or_default();
    let text = match value.rsplit_once('#') {
        Some((_, after)) => after,
        None if owner == TextureOwner::Metal => return Ok(None),
        None => value,
    };
    if text.is_empty() || direct_exists(text) {
        return Ok(None);
    }
    if let Some(colon) = text.rfind(':') {
        let dot = text
            .rfind('.')
            .ok_or_else(|| ContentError::ColonWithoutExtension(value.to_string()))?;
        return Ok(Some(format!(
            "cloud/resource/1/{}{}",
            &text[colon + 1..],
            &text[dot..]
        )));
    }
    for prefix in TIER_PREFIXES {
        if let Some(rest) = text.strip_prefix(prefix) {
            return Ok(Some(format!("{LOCAL_TIER}{rest}")));
        }
    }
    Ok(match owner {
        TextureOwner::Metal => text.strip_prefix(FBM_PREFIX).map(str::to_string),
        TextureOwner::UnifiedBitmap | TextureOwner::BumpMap => Some(format!("{LOCAL_TIER}{text}")),
    })
}

/// Map a binary property value to a local file: the [`texture_candidate`] resolved through
/// `resolver`; for the bitmap owners, when that fails, the candidate without its `1/Mats/`
/// prefix is resolved once more (there is no signed-in user locally). Returns the resolved
/// path to record against the full original value, or `None` when no mapping is recorded.
pub fn map_texture(
    owner: TextureOwner,
    value: &str,
    resolver: &PathResolver,
    direct_exists: impl Fn(&str) -> bool,
    exists: impl Fn(&str) -> bool,
) -> Result<Option<String>, ContentError> {
    let Some(candidate) = texture_candidate(owner, value, direct_exists)? else {
        return Ok(None);
    };
    if let Some(found) = resolver.resolve(&candidate, &exists) {
        return Ok(Some(found));
    }
    if owner == TextureOwner::Metal {
        return Ok(None);
    }
    let rest = candidate.strip_prefix(LOCAL_TIER).unwrap_or(&candidate);
    Ok(resolver.resolve(rest, &exists))
}

/// The `file:///` URI of a resolved local path, as the render job records it.
#[must_use]
pub fn file_uri(path: &Path) -> String {
    let text = path.display().to_string().replace('\\', "/");
    format!("file:///{}", text.trim_start_matches('/'))
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::HashSet;

    #[test]
    fn library_names_are_a_fixed_table() {
        assert_eq!(library_file_name("ProteinLibrary"), Some("library.spdc"));
        assert_eq!(
            library_file_name("PrismLibrary"),
            Some("prism_library.spdc")
        );
        assert_eq!(library_file_name("proteinlibrary"), None);
        assert_eq!(library_file_name(""), None);
        assert_eq!(
            library_path("C:/App", PROTEIN_LIBRARY).as_deref(),
            Some("C:/App/library.spdc")
        );
        assert_eq!(
            library_path("C:/App/", PRISM_LIBRARY).as_deref(),
            Some("C:/App/prism_library.spdc")
        );
    }

    #[test]
    fn normalize_and_join() {
        assert_eq!(
            normalize("C:\\A\\B\\..\\..\\..\\Common\\.\\X"),
            "C:/Common/X"
        );
        assert_eq!(normalize("/a/b/../../../c"), "/c");
        assert_eq!(normalize("../a//b/"), "../a/b/");
        assert_eq!(
            normalize("MaterialLibrary/Material Library"),
            "MaterialLibrary/Material Library"
        );
        assert_eq!(join("a", "b"), "a/b");
        assert_eq!(join("a/", "b"), "a/b");
        assert_eq!(join("", "b"), "b");
    }

    fn set(paths: &[&str]) -> HashSet<String> {
        paths.iter().map(|p| p.to_string()).collect()
    }

    fn base_location() -> LibraryLocation<'static> {
        LibraryLocation {
            exe_dir: "C:/Apps/cad/bin",
            core_addin_dir: "C:/Apps/cad/bin/Addin",
            tag: "5.0.0",
            global_install: "1",
            all_users_profile: "C:/ProgramData",
            local_app_data: "C:/Users/u/AppData/Local",
            ..LibraryLocation::default()
        }
    }

    #[test]
    fn material_library_folder_order() {
        let loc = base_location();
        let global = "C:/ProgramData/caddywompus/Common/Material Library/5.0.0";
        let local = "C:/Users/u/AppData/Local/caddywompus/Common/Material Library/5.0.0";
        let probe = format!("{global}/adexmtsv_prod.cfg");
        let run = |loc: &LibraryLocation<'_>, present: &[&str], writable: &[&str]| {
            let present = set(present);
            let writable = set(writable);
            material_library_dir(loc, |p| present.contains(p), |p| writable.contains(p))
        };
        // 1 and 2: the folder beside the executable, then beside the core add-in.
        let beside = "C:/Apps/cad/bin/Material Library";
        let addin = "C:/Apps/cad/bin/Addin/Material Library";
        assert_eq!(run(&loc, &[beside, addin, global], &[]).unwrap(), beside);
        assert_eq!(run(&loc, &[addin, global], &[]).unwrap(), addin);
        // Global, writable.
        assert_eq!(run(&loc, &[global], &[&probe]).unwrap(), global);
        // Global, not writable: the per-user folder, which must exist.
        assert_eq!(run(&loc, &[global, local], &[]).unwrap(), local);
        assert_eq!(
            run(&loc, &[global], &[]),
            Err(ContentError::MissingMaterialLibrary(local.to_string()))
        );
        // Global missing: an error, nothing else tried.
        assert_eq!(
            run(&loc, &[local], &[]),
            Err(ContentError::MissingMaterialLibrary(global.to_string()))
        );
        // STAGING probes adexmtsv.cfg instead.
        let staging = LibraryLocation {
            server_type: "STAGING",
            ..base_location()
        };
        assert_eq!(run(&staging, &[global, local], &[&probe]).unwrap(), local);
        let staging_probe = format!("{global}/adexmtsv.cfg");
        assert_eq!(run(&staging, &[global], &[&staging_probe]).unwrap(), global);
        // ODIS adds the stream folder (production when empty) to the global path only.
        let odis = LibraryLocation {
            install_origin: "ODIS",
            ..base_location()
        };
        let odis_global = "C:/ProgramData/caddywompus/Common/production/Material Library/5.0.0";
        assert_eq!(
            run(
                &odis,
                &[odis_global],
                &[&format!("{odis_global}/adexmtsv_prod.cfg")]
            )
            .unwrap(),
            odis_global
        );
        let beta = LibraryLocation {
            install_origin: "ODIS",
            install_stream: "beta",
            ..base_location()
        };
        assert_eq!(
            run(&beta, &[], &[]),
            Err(ContentError::MissingMaterialLibrary(
                "C:/ProgramData/caddywompus/Common/beta/Material Library/5.0.0".to_string()
            ))
        );
        // GlobalInstall off ("" or "0") or a server edition: the install-relative folder,
        // else the _REDUCEDLIB fallback without an existence check.
        let relative = "C:/Common/Material Library/5.0.0";
        for off in [
            LibraryLocation {
                global_install: "",
                ..base_location()
            },
            LibraryLocation {
                global_install: "0",
                ..base_location()
            },
            LibraryLocation {
                server_edition: true,
                ..base_location()
            },
        ] {
            assert_eq!(run(&off, &[relative, global], &[]).unwrap(), relative);
            assert_eq!(
                run(&off, &[global], &[]).unwrap(),
                "MaterialLibrary/Material Library"
            );
            let reduced = LibraryLocation {
                reduced_lib: "D:/Reduced",
                ..off
            };
            assert_eq!(
                run(&reduced, &[], &[]).unwrap(),
                "D:/Reduced/MaterialLibrary/Material Library"
            );
        }
        assert_eq!(
            texture_root(global),
            format!("{global}/assetlibrary_base.fbm")
        );
    }

    #[test]
    fn resolver_search_paths() {
        let dirs = set(&["/ml/assetlibrary_base.fbm"]);
        let mut resolver = PathResolver::new();
        assert!(resolver.load_library("/ml/assetlibrary_base.matlib", |p| dirs.contains(p)));
        // A library without an .fbm folder registers nothing.
        assert!(!resolver.load_library("/ml/Favorites.matlib", |p| dirs.contains(p)));
        assert_eq!(resolver.search_paths(), ["/ml/assetlibrary_base.fbm"]);
        let files = set(&["/ml/assetlibrary_base.fbm/1/Mats/x.jpg", "/abs/y.png"]);
        let exists = |p: &str| files.contains(p);
        assert_eq!(
            resolver.resolve("1/Mats/x.jpg", exists).as_deref(),
            Some("/ml/assetlibrary_base.fbm/1/Mats/x.jpg")
        );
        assert_eq!(
            resolver.resolve("1\\Mats\\.\\x.jpg", exists).as_deref(),
            Some("/ml/assetlibrary_base.fbm/1/Mats/x.jpg")
        );
        // No case folding; empty fails; absolute paths resolve to themselves.
        assert_eq!(resolver.resolve("1/mats/x.jpg", exists), None);
        assert_eq!(resolver.resolve("", exists), None);
        assert_eq!(
            resolver.resolve("/abs/y.png/", exists).as_deref(),
            Some("/abs/y.png")
        );
        assert_eq!(resolver.resolve("/abs/z.png", exists), None);
        resolver.unload_library("/ml/assetlibrary_base.matlib");
        assert!(resolver.search_paths().is_empty());
        assert_eq!(resolver.resolve("1/Mats/x.jpg", exists), None);
    }

    #[test]
    fn texture_candidates() {
        use TextureOwner::*;
        let none = |_: &str| false;
        let c = |owner: TextureOwner, value: &str| -> Option<String> {
            texture_candidate(owner, value, none).unwrap()
        };
        // The tiers collapse to 1/Mats/, for every owner.
        for owner in [Metal, UnifiedBitmap, BumpMap] {
            for tier in 1..=3 {
                assert_eq!(
                    c(
                        owner,
                        &format!("ProteinLibrary#materials/textures/{tier}/mats/x.jpg")
                    )
                    .as_deref(),
                    Some("1/Mats/x.jpg")
                );
            }
        }
        // The legacy fbm prefix is stripped for Metal only; bitmaps prefix 1/Mats/.
        let fbm = "ProteinLibrary#materials/2012/assetlibrary_base.fbm/Mats/m.png";
        assert_eq!(c(Metal, fbm).as_deref(), Some("Mats/m.png"));
        assert_eq!(
            c(UnifiedBitmap, fbm).as_deref(),
            Some("1/Mats/materials/2012/assetlibrary_base.fbm/Mats/m.png")
        );
        // Other Metal values are skipped; other bitmap values get 1/Mats/.
        assert_eq!(c(Metal, "L#other/x.jpg"), None);
        assert_eq!(
            c(BumpMap, "L#other/x.jpg").as_deref(),
            Some("1/Mats/other/x.jpg")
        );
        // Without '#': Metal skips, bitmaps use the whole value.
        assert_eq!(c(Metal, "materials/textures/1/mats/x.jpg"), None);
        assert_eq!(
            c(UnifiedBitmap, "materials/textures/1/mats/x.jpg").as_deref(),
            Some("1/Mats/x.jpg")
        );
        // The split is at the last '#'; empty text and text after a NUL are skipped.
        assert_eq!(
            c(BumpMap, "A#B#materials/textures/2/mats/y.png").as_deref(),
            Some("1/Mats/y.png")
        );
        assert_eq!(c(BumpMap, "L#"), None);
        assert_eq!(c(BumpMap, "\0L#x"), None);
        // Case-sensitive, no backslash normalisation.
        assert_eq!(c(Metal, "L#MATERIALS/textures/1/mats/x.jpg"), None);
        assert_eq!(c(Metal, "L#materials\\textures\\1\\mats\\x.jpg"), None);
        // The colon case: last ':' and the extension from the last '.' of the whole text.
        assert_eq!(
            c(UnifiedBitmap, "L#abc:def.png").as_deref(),
            Some("cloud/resource/1/def.png.png")
        );
        assert_eq!(
            c(Metal, "L#a.b:c:dir/e").as_deref(),
            Some("cloud/resource/1/dir/e.b:c:dir/e")
        );
        assert_eq!(
            texture_candidate(UnifiedBitmap, "L#abc:def", none),
            Err(ContentError::ColonWithoutExtension("L#abc:def".to_string()))
        );
        // A text that exists as written gets no mapping at all.
        let direct = |p: &str| p == "materials/textures/1/mats/x.jpg";
        assert_eq!(
            texture_candidate(UnifiedBitmap, "L#materials/textures/1/mats/x.jpg", direct),
            Ok(None)
        );
    }

    #[test]
    fn map_texture_resolves_and_falls_back() {
        use TextureOwner::*;
        let dirs = set(&["/ml/assetlibrary_base.fbm"]);
        let mut resolver = PathResolver::new();
        resolver.load_library("/ml/assetlibrary_base.matlib", |p| dirs.contains(p));
        let files = set(&[
            "/ml/assetlibrary_base.fbm/1/Mats/x.jpg",
            "/ml/assetlibrary_base.fbm/loose.png",
            "/ml/assetlibrary_base.fbm/Mats/m.png",
        ]);
        let exists = |p: &str| files.contains(p);
        let none = |_: &str| false;
        let map = |owner: TextureOwner, value: &str| -> Option<String> {
            map_texture(owner, value, &resolver, none, exists).unwrap()
        };
        assert_eq!(
            map(
                UnifiedBitmap,
                "ProteinLibrary#materials/textures/2/mats/x.jpg"
            )
            .as_deref(),
            Some("/ml/assetlibrary_base.fbm/1/Mats/x.jpg")
        );
        // Bitmaps retry without the 1/Mats/ prefix; Metal does not.
        assert_eq!(
            map(BumpMap, "L#loose.png").as_deref(),
            Some("/ml/assetlibrary_base.fbm/loose.png")
        );
        assert_eq!(map(Metal, "L#materials/textures/1/mats/loose.png"), None);
        assert_eq!(
            map(Metal, "L#materials/2012/assetlibrary_base.fbm/Mats/m.png").as_deref(),
            Some("/ml/assetlibrary_base.fbm/Mats/m.png")
        );
        assert_eq!(map(UnifiedBitmap, "L#missing.png"), None);
        assert_eq!(
            file_uri(Path::new("/ml/assetlibrary_base.fbm/1/Mats/x.jpg")),
            "file:///ml/assetlibrary_base.fbm/1/Mats/x.jpg"
        );
    }
}
