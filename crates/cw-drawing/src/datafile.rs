//! Local stand-in for a document file reference: a path on disk. Drawings, templates and
//! designs are files the user owns; nothing here talks to a cloud store.

use std::path::{Path, PathBuf};

/// A reference to a document file on disk.
#[derive(Clone, Debug, PartialEq, Eq, Hash, serde::Serialize, serde::Deserialize)]
pub struct DataFile {
    path: PathBuf,
}

impl DataFile {
    /// A reference to the file at `path`.
    #[must_use]
    pub fn new(path: impl Into<PathBuf>) -> Self {
        Self { path: path.into() }
    }

    /// The path.
    #[must_use]
    pub fn path(&self) -> &Path {
        &self.path
    }

    /// The file extension without the dot, exactly as written (`f3d`, `f2d`, `f2t`).
    #[must_use]
    pub fn file_extension(&self) -> String {
        self.path
            .extension()
            .map(|e| e.to_string_lossy().into_owned())
            .unwrap_or_default()
    }

    /// The file name without its extension.
    #[must_use]
    pub fn name(&self) -> String {
        self.path
            .file_stem()
            .map(|e| e.to_string_lossy().into_owned())
            .unwrap_or_default()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn extension_is_case_sensitive_text() {
        assert_eq!(DataFile::new("a/b.f2t").file_extension(), "f2t");
        assert_eq!(DataFile::new("a/b.F2T").file_extension(), "F2T");
        assert_eq!(DataFile::new("a/b").file_extension(), "");
        assert_eq!(DataFile::new("a/plate.f3d").name(), "plate");
    }
}
