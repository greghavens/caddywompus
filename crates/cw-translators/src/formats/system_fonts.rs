//! TrueType fonts installed on the system, found by family and style, for embedding
//! drawing text in PDF output as real text.
//!
//! The usual font folders are scanned once (system, local and per-user). A family that is
//! not installed is looked up under its metric-compatible equivalents (the faces Linux
//! distributions ship in place of the common office fonts), then under the default sans
//! faces; within a family the requested weight and slant is preferred, then the regular
//! face, then any face. Only TrueType-outline fonts are taken, as PDF embeds them as they
//! are.

use std::collections::HashMap;
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex, OnceLock};

use super::ttf::TrueTypeFont;

/// One installed face.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct FontEntry {
    /// The file.
    pub path: PathBuf,
    /// The family name.
    pub family: String,
    /// Bold.
    pub bold: bool,
    /// Italic.
    pub italic: bool,
}

/// An index of installed faces.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct FontIndex {
    /// The faces in scan order.
    pub entries: Vec<FontEntry>,
}

/// Metric-compatible equivalents of common families.
const ALIASES: [(&str, &[&str]); 8] = [
    ("arial", &["Liberation Sans", "Arimo"]),
    ("helvetica", &["Liberation Sans", "Arimo"]),
    ("times new roman", &["Liberation Serif", "Tinos"]),
    ("times", &["Liberation Serif", "Tinos"]),
    ("courier new", &["Liberation Mono", "Cousine"]),
    ("courier", &["Liberation Mono", "Cousine"]),
    ("calibri", &["Carlito"]),
    ("cambria", &["Caladea"]),
];

/// The faces tried when nothing else matches.
const DEFAULT_FAMILIES: [&str; 4] = ["Liberation Sans", "Arimo", "DejaVu Sans", "Noto Sans"];

/// The folders scanned for fonts.
#[must_use]
pub fn font_dirs() -> Vec<PathBuf> {
    let mut dirs = vec![
        PathBuf::from("/usr/share/fonts"),
        PathBuf::from("/usr/local/share/fonts"),
    ];
    let home = std::env::var_os("HOME").map(PathBuf::from);
    match std::env::var_os("XDG_DATA_HOME") {
        Some(d) => dirs.push(PathBuf::from(d).join("fonts")),
        None => {
            if let Some(h) = &home {
                dirs.push(h.join(".local/share/fonts"));
            }
        }
    }
    if let Some(h) = home {
        dirs.push(h.join(".fonts"));
    }
    dirs
}

impl FontIndex {
    /// Scans folders (recursively) for `.ttf` files with TrueType outlines.
    #[must_use]
    pub fn scan(dirs: &[PathBuf]) -> Self {
        let mut entries = Vec::new();
        for d in dirs {
            walk(d, 0, &mut entries);
        }
        Self { entries }
    }

    /// The file of the best face for a family and style.
    #[must_use]
    pub fn find(&self, family: &str, bold: bool, italic: bool) -> Option<&Path> {
        let key = family.trim().to_lowercase();
        let mut candidates: Vec<String> = vec![key.clone()];
        if let Some((_, alts)) = ALIASES.iter().find(|(k, _)| *k == key) {
            candidates.extend(alts.iter().map(|a| a.to_lowercase()));
        }
        candidates.extend(DEFAULT_FAMILIES.iter().map(|a| a.to_lowercase()));
        for c in candidates {
            let faces: Vec<&FontEntry> = self
                .entries
                .iter()
                .filter(|e| e.family.to_lowercase() == c)
                .collect();
            let pick = faces
                .iter()
                .find(|e| e.bold == bold && e.italic == italic)
                .or_else(|| faces.iter().find(|e| !e.bold && !e.italic))
                .or_else(|| faces.first());
            if let Some(e) = pick {
                return Some(&e.path);
            }
        }
        None
    }
}

fn walk(dir: &Path, depth: usize, out: &mut Vec<FontEntry>) {
    if depth > 8 {
        return;
    }
    let Ok(rd) = std::fs::read_dir(dir) else {
        return;
    };
    let mut paths: Vec<PathBuf> = rd.filter_map(|e| e.ok().map(|e| e.path())).collect();
    paths.sort();
    for p in paths {
        if p.is_dir() {
            walk(&p, depth + 1, out);
        } else if p.extension().is_some_and(|x| x.eq_ignore_ascii_case("ttf"))
            && let Ok(data) = std::fs::read(&p)
            && let Ok(f) = TrueTypeFont::parse(data)
            && !f.family.is_empty()
        {
            out.push(FontEntry {
                path: p,
                family: f.family,
                bold: f.bold,
                italic: f.italic,
            });
        }
    }
}

type Cache = Mutex<HashMap<(String, bool, bool), Option<Arc<TrueTypeFont>>>>;

/// The installed face for a family and style, loaded once per process.
#[must_use]
pub fn system_font(family: &str, bold: bool, italic: bool) -> Option<Arc<TrueTypeFont>> {
    static INDEX: OnceLock<FontIndex> = OnceLock::new();
    static CACHE: OnceLock<Cache> = OnceLock::new();
    let key = (family.trim().to_lowercase(), bold, italic);
    let cache = CACHE.get_or_init(Cache::default);
    if let Ok(c) = cache.lock()
        && let Some(f) = c.get(&key)
    {
        return f.clone();
    }
    let index = INDEX.get_or_init(|| FontIndex::scan(&font_dirs()));
    let font = index
        .find(family, bold, italic)
        .and_then(|p| std::fs::read(p).ok())
        .and_then(|d| TrueTypeFont::parse(d).ok())
        .map(Arc::new);
    if let Ok(mut c) = cache.lock() {
        c.insert(key, font.clone());
    }
    font
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn scan_and_match() {
        let dir = std::env::temp_dir().join(format!("cw-fonts-{}", std::process::id()));
        let sub = dir.join("nested");
        std::fs::create_dir_all(&sub).unwrap();
        std::fs::write(
            sub.join("TestSans-Bold.ttf"),
            super::super::ttf::test_font(),
        )
        .unwrap();
        std::fs::write(dir.join("broken.ttf"), b"not a font").unwrap();
        std::fs::write(dir.join("notes.txt"), b"x").unwrap();
        let idx = FontIndex::scan(std::slice::from_ref(&dir));
        assert_eq!(idx.entries.len(), 1);
        let e = &idx.entries[0];
        assert_eq!(
            (e.family.as_str(), e.bold, e.italic),
            ("Test Sans", true, false)
        );
        // Case-insensitive family match; another style falls back to a face of the family.
        assert_eq!(idx.find("test sans", true, false), Some(e.path.as_path()));
        assert_eq!(idx.find("TEST SANS", false, true), Some(e.path.as_path()));
        // Unknown families with no installed equivalent or default face: nothing.
        assert_eq!(idx.find("Arial", false, false), None);
        // An alias resolves to its equivalent when that is installed.
        let mut aliased = idx.clone();
        aliased.entries[0].family = "Liberation Serif".into();
        assert_eq!(
            aliased.find("Times New Roman", true, false),
            Some(e.path.as_path())
        );
        std::fs::remove_dir_all(&dir).unwrap();
    }
}
