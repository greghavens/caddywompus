//! Locating the shipped SPD sample libraries used as black-box test data.
//!
//! The samples are never part of the repository: set `CW_TEST_SPDC_DIR` to a directory that
//! contains `.spdc` files (searched recursively). Tests that need them skip when it is unset.
//!
//! Cargo runs test binaries from the package root, so a relative `CW_TEST_SPDC_DIR` resolves
//! against it; when that path does not exist, the path is tried against the workspace root as
//! well, which is where sample directories usually live.

#![allow(dead_code)]

use std::fs;
use std::path::{Path, PathBuf};

/// Environment variable naming the sample directory.
pub const SAMPLE_DIR_VAR: &str = "CW_TEST_SPDC_DIR";

/// The sample root and every `.spdc` file under it, sorted; `None` (with a note on stderr) when
/// the variable is unset.
pub fn samples() -> Option<(PathBuf, Vec<PathBuf>)> {
    let Some(root) = std::env::var_os(SAMPLE_DIR_VAR) else {
        eprintln!("{SAMPLE_DIR_VAR} is not set: skipping SPD sample-library test");
        return None;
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
        "{SAMPLE_DIR_VAR} is set but contains no .spdc files"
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
            .is_some_and(|ext| ext.eq_ignore_ascii_case("spdc"))
        {
            out.push(path);
        }
    }
}

/// The basename of a path, for concise test output.
pub fn short(root: &Path, path: &Path) -> String {
    path.strip_prefix(root)
        .unwrap_or(path)
        .to_string_lossy()
        .into_owned()
}
