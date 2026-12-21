//! Locating the sample design archives used as black-box test data, and (in [`build`]) a
//! small document built in memory for tests that do not need them.
//!
//! The samples are never part of the repository: set `CW_TEST_F3D_DIR` to a directory that
//! contains `.f3d` files (searched recursively). The corpus tests fail loudly when the
//! variable is unset: a silent skip would read as a pass.
//!
//! Cargo runs test binaries from the package root, so a relative `CW_TEST_F3D_DIR` resolves
//! against it; when that path does not exist, the path is tried against the workspace root as
//! well, which is where sample directories usually live.

#![allow(dead_code)]

pub mod build;

use std::fs;
use std::path::{Path, PathBuf};

/// Environment variable naming the sample directory.
pub const SAMPLE_DIR_VAR: &str = "CW_TEST_F3D_DIR";

/// The sample root and every `.f3d` file under it, sorted. Fails when the variable is unset
/// or holds no `.f3d` files: the corpus test must never pass by skipping.
pub fn samples() -> (PathBuf, Vec<PathBuf>) {
    let Some(root) = std::env::var_os(SAMPLE_DIR_VAR) else {
        panic!(
            "{SAMPLE_DIR_VAR} is not set: the corpus test cannot run without the sample \
             .f3d files"
        );
    };
    let root = PathBuf::from(root);
    let root = if root.exists() {
        root
    } else {
        Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../..")
            .join(root)
    };
    let mut found = Vec::new();
    collect(&root, &mut found);
    found.sort();
    assert!(
        !found.is_empty(),
        "{SAMPLE_DIR_VAR} is set but contains no .f3d files"
    );
    (root, found)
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
