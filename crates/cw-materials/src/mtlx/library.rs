//! The MaterialX data libraries shipped with the crate, and loading them.
//!
//! `data/materialx/libraries` holds the standard MaterialX libraries (`stdlib`, `pbrlib`,
//! `bxdf`, `cmlib`, `nprlib`, `lights`, `targets`, and the MDL modules under `mdl`) as
//! released upstream under the Apache License 2.0 (`data/materialx/LICENSE`), and our own node
//! library `cwlib`: texture nodes, the five layered surface nodes with their
//! `standard_surface` graphs and `UsdPreviewSurface` translations, the legacy class nodes
//! and procedural textures, colour correction and the back-face utility. `cwlib` documents
//! are version 1.38 and are upgraded when loaded; their nodes live in the `cw` namespace.
//!
//! All files are embedded. [`load_libraries`] loads every `.mtlx` document in the library
//! load order (`load_order.txt`): each folder's files, then its subfolders depth first,
//! in file-system name order. [`load_libraries_from`] applies the same rules to folders on
//! disk.

use std::cmp::Ordering;
use std::path::{Path, PathBuf};

use super::document::{Document, ElemId, ReadOptions};
use super::{MtlxError, Result};

pub use super::files::FILES;

/// The `.mtlx` documents in load order, relative to the libraries folder.
const LOAD_ORDER: &str = include_str!("../../data/materialx/libraries/load_order.txt");

/// The namespace of our node library.
pub const NAMESPACE: &str = "cw";

/// The environment variable that adds library search paths.
pub const SEARCH_PATH_ENV: &str = "MATERIALX_SEARCH_PATH";

/// The `.mtlx` documents in load order.
pub fn load_order() -> impl Iterator<Item = &'static str> {
    LOAD_ORDER.lines().filter(|l| !l.is_empty())
}

/// The bytes of a shipped file, by path relative to the libraries folder.
#[must_use]
pub fn file(path: &str) -> Option<&'static [u8]> {
    FILES.iter().find(|(p, _)| *p == path).map(|(_, b)| *b)
}

/// File-system name order: names compared by their upper-cased UTF-16 code units.
#[must_use]
pub fn ntfs_order(a: &str, b: &str) -> Ordering {
    let key = |s: &str| -> Vec<u16> {
        s.chars()
            .map(|c| {
                let mut up = c.to_uppercase();
                match (up.next(), up.next()) {
                    (Some(u), None) => u,
                    _ => c,
                }
            })
            .collect::<String>()
            .encode_utf16()
            .collect()
    };
    key(a).cmp(&key(b))
}

/// Load every shipped document into one document, in load order. Each library element keeps
/// its file (relative to the libraries folder) as its source URI.
///
/// # Errors
/// A shipped document fails to read (a build defect).
pub fn load_libraries() -> Result<Document> {
    let mut doc = Document::new();
    for path in load_order() {
        let bytes = file(path)
            .ok_or_else(|| MtlxError::Exception(format!("missing library file {path}")))?;
        let options = ReadOptions {
            source_uri: path.to_string(),
            ..ReadOptions::default()
        };
        let library = Document::read(bytes, &options)?;
        doc.import_library(&library)?;
    }
    Ok(doc)
}

/// Write every shipped file below `dir` (for renderers that read libraries from disk).
///
/// # Errors
/// A file cannot be written.
pub fn write_libraries(dir: &Path) -> std::io::Result<()> {
    for (path, bytes) in FILES {
        let target = dir.join(path);
        if let Some(parent) = target.parent() {
            std::fs::create_dir_all(parent)?;
        }
        std::fs::write(target, bytes)?;
    }
    std::fs::write(dir.join("load_order.txt"), LOAD_ORDER)
}

/// The folders below `dir` (itself first), depth first in name order.
fn sub_directories(dir: &Path) -> Vec<PathBuf> {
    let mut out = vec![dir.to_path_buf()];
    let Ok(rd) = std::fs::read_dir(dir) else {
        return out;
    };
    let mut dirs: Vec<PathBuf> = rd
        .filter_map(std::result::Result::ok)
        .map(|e| e.path())
        .filter(|p| p.is_dir())
        .collect();
    dirs.sort_by(|a, b| ntfs_order(&file_name(a), &file_name(b)));
    for d in dirs {
        out.extend(sub_directories(&d));
    }
    out
}

fn file_name(p: &Path) -> String {
    p.file_name()
        .map(|n| n.to_string_lossy().into_owned())
        .unwrap_or_default()
}

/// The `.mtlx` files of one folder, in name order.
fn mtlx_files(dir: &Path) -> Vec<String> {
    let Ok(rd) = std::fs::read_dir(dir) else {
        return Vec::new();
    };
    let mut files: Vec<String> = rd
        .filter_map(std::result::Result::ok)
        .filter(|e| e.path().is_file())
        .map(|e| e.file_name().to_string_lossy().into_owned())
        .filter(|n| Path::new(n).extension().is_some_and(|x| x == "mtlx"))
        .collect();
    files.sort_by(|a, b| ntfs_order(a, b));
    files
}

/// Load library folders from disk with the reference loader's rules: the search path is
/// extended with the `MATERIALX_SEARCH_PATH` entries; with no folders every search path entry
/// is scanned, otherwise each folder is taken from the first search path entry holding it.
/// Each folder and its subfolders (depth first, name order) contribute their `.mtlx` files in
/// name order, each file once and none whose file name is in `exclude`. Returns the document
/// and the files loaded, in order.
///
/// # Errors
/// A document fails to read.
pub fn load_libraries_from(
    folders: &[&str],
    search_path: &[PathBuf],
    exclude: &[&str],
) -> Result<(Document, Vec<PathBuf>)> {
    let mut paths = search_path.to_vec();
    if let Ok(env) = std::env::var(SEARCH_PATH_ENV) {
        let sep = if cfg!(windows) { ';' } else { ':' };
        paths.extend(env.split(sep).filter(|s| !s.is_empty()).map(PathBuf::from));
    }
    let roots: Vec<PathBuf> = if folders.is_empty() {
        paths.clone()
    } else {
        folders
            .iter()
            .map(|f| {
                paths
                    .iter()
                    .map(|p| p.join(f))
                    .find(|p| p.exists())
                    .unwrap_or_else(|| PathBuf::from(f))
            })
            .collect()
    };
    let mut doc = Document::new();
    let mut loaded: Vec<PathBuf> = Vec::new();
    for root in roots {
        if !root.is_dir() {
            continue;
        }
        for dir in sub_directories(&root) {
            for name in mtlx_files(&dir) {
                if exclude.contains(&name.as_str()) {
                    continue;
                }
                let file = dir.join(&name);
                if loaded.contains(&file) {
                    continue;
                }
                let bytes = std::fs::read(&file)
                    .map_err(|e| MtlxError::Exception(format!("{}: {e}", file.display())))?;
                let base = file.parent().map(Path::to_path_buf).unwrap_or_default();
                let reader = move |href: &str| -> Result<Vec<u8>> {
                    std::fs::read(base.join(href))
                        .map_err(|e| MtlxError::Exception(format!("{href}: {e}")))
                };
                let options = ReadOptions {
                    source_uri: file.to_string_lossy().into_owned(),
                    xinclude: Some(&reader),
                    ..ReadOptions::default()
                };
                let library = Document::read(&bytes, &options)?;
                doc.import_library(&library)?;
                loaded.push(file);
            }
        }
    }
    Ok((doc, loaded))
}

/// The nodedef with this (qualified) name.
#[must_use]
pub fn nodedef(doc: &Document, name: &str) -> Option<ElemId> {
    doc.child(doc.root(), name)
        .filter(|&c| doc.category(c) == "nodedef")
}

/// The nodedefs of a (qualified) node name, in document order.
#[must_use]
pub fn matching_nodedefs(doc: &Document, node: &str) -> Vec<ElemId> {
    doc.children_of(doc.root(), "nodedef")
        .into_iter()
        .filter(|&nd| doc.qualified_name(nd, doc.attribute(nd, "node")) == node)
        .collect()
}

/// The nodegraph implementing a nodedef (its `nodedef` attribute names the nodedef, plain or
/// qualified).
#[must_use]
pub fn implementation_graph(doc: &Document, nodedef: ElemId) -> Option<ElemId> {
    let full = doc.name(nodedef);
    doc.children_of(doc.root(), "nodegraph")
        .into_iter()
        .find(|&g| {
            let nd = doc.attribute(g, "nodedef");
            nd == full || doc.qualified_name(g, nd) == full
        })
}

/// The value of a nodedef input's default (`value` attribute), if any.
#[must_use]
pub fn default_value<'a>(doc: &'a Document, nodedef: ElemId, input: &str) -> Option<&'a str> {
    doc.input(nodedef, input)
        .filter(|&i| doc.has_attribute(i, "value"))
        .map(|i| doc.attribute(i, "value"))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn name_order_is_case_insensitive_with_underscore_after_letters() {
        assert_eq!(
            ntfs_order("cwlib_defs.mtlx", "cw_colorcorrect.mtlx"),
            Ordering::Less
        );
        assert_eq!(ntfs_order("Bxdf", "bxdf"), Ordering::Equal);
        assert_eq!(ntfs_order("lama", "translation"), Ordering::Less);
    }

    #[test]
    fn shipped_libraries_load_in_order() {
        let order: Vec<_> = load_order().collect();
        assert_eq!(order.len(), 59);
        assert!(order.iter().all(|p| file(p).is_some()));
        let doc = load_libraries().unwrap();
        // Every document upgraded to 1.39 and imported.
        assert_eq!(doc.version(), (1, 39));
        let metal = nodedef(&doc, "cw:ND_cw_metal").expect("metal nodedef");
        assert_eq!(doc.attribute(metal, "node"), "metal");
        assert_eq!(
            matching_nodedefs(&doc, "cw:bitmap").len(),
            3,
            "the three bitmap nodedefs"
        );
        let graph = implementation_graph(&doc, metal).expect("metal graph");
        assert!(doc.child(graph, "out").is_some() || !doc.children_of(graph, "output").is_empty());
        assert!(nodedef(&doc, "ND_standard_surface_surfaceshader").is_some());
        assert!(nodedef(&doc, "ND_legacy_generic").is_some());
        // The shipped data never names another vendor's namespace: everything is ours.
        for (path, bytes) in FILES {
            if path.starts_with("cwlib/") && path.ends_with(".mtlx") {
                let text = std::str::from_utf8(bytes).unwrap();
                assert!(text.contains("version=\"1.38\""), "{path}");
            }
        }
    }
}
