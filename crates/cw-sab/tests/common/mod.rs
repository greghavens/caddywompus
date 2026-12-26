//! Locating the sample design archives used as black-box test data.
//!
//! The samples are never part of the repository: set `CW_TEST_F3D_DIR` to a directory that
//! contains `.f3d` files (searched recursively). Tests that need them skip when it is unset.

#![allow(dead_code)]

pub mod history;

use std::fs;
use std::path::{Path, PathBuf};

/// Environment variable naming the sample directory.
pub const SAMPLE_DIR_VAR: &str = "CW_TEST_F3D_DIR";

/// The sample root and every `.f3d` file under it, sorted; `None` (with a note on stderr) when
/// the variable is unset.
pub fn samples() -> Option<(PathBuf, Vec<PathBuf>)> {
    let Some(root) = std::env::var_os(SAMPLE_DIR_VAR) else {
        eprintln!("{SAMPLE_DIR_VAR} is not set: skipping sample-archive test");
        return None;
    };
    let root = PathBuf::from(root);
    let mut found = Vec::new();
    collect(&root, &mut found);
    found.sort();
    assert!(
        !found.is_empty(),
        "{SAMPLE_DIR_VAR} is set but contains no .f3d files"
    );
    Some((root, found))
}

fn collect(dir: &Path, out: &mut Vec<PathBuf>) {
    let entries =
        fs::read_dir(dir).unwrap_or_else(|e| panic!("cannot list {}: {e}", dir.display()));
    for entry in entries {
        let path = entry.expect("directory entry").path();
        if path.is_dir() {
            collect(&path, out);
        } else if path
            .extension()
            .is_some_and(|ext| ext.eq_ignore_ascii_case("f3d"))
        {
            out.push(path);
        }
    }
}

/// `path` relative to `root`, for messages.
pub fn short(root: &Path, path: &Path) -> String {
    path.strip_prefix(root)
        .unwrap_or(path)
        .display()
        .to_string()
}

/// One binary body member of a sample archive.
pub struct Member {
    /// `<archive relative to the sample root>:<member name>`, for messages.
    pub name: String,
    /// Whether the member name ends in `.smbh` (a body with modelling history).
    pub history: bool,
    /// The member's bytes.
    pub data: Vec<u8>,
}

/// Calls `f` with every `.smb` and `.smbh` member of every sample archive; returns the number
/// of archives, or `None` when the samples are not available.
pub fn for_each_member(mut f: impl FnMut(&Member)) -> Option<usize> {
    let (root, archives) = samples()?;
    for path in &archives {
        let bytes =
            fs::read(path).unwrap_or_else(|e| panic!("cannot read {}: {e}", path.display()));
        let archive = cw_zip::ZipArchive::new(&bytes)
            .unwrap_or_else(|e| panic!("{}: {e}", short(&root, path)));
        for entry in archive.entries() {
            let Some(name) = entry.name() else { continue };
            let history = name.ends_with(".smbh");
            if !history && !name.ends_with(".smb") {
                continue;
            }
            let data = archive
                .read(entry)
                .unwrap_or_else(|e| panic!("{}:{name}: {e}", short(&root, path)))
                .into_owned();
            f(&Member {
                name: format!("{}:{name}", short(&root, path)),
                history,
                data,
            });
        }
    }
    Some(archives.len())
}
