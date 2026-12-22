//! Locating the sample design archives used as black-box test data.
//!
//! The samples are never part of the repository: set `CW_TEST_F3D_DIR` to a directory that
//! contains `.f3d` files (searched recursively). Tests that need them skip when it is unset.
//!
//! Cargo runs test binaries from the package root, so a relative `CW_TEST_F3D_DIR` resolves
//! against it; when that path does not exist, the path is tried against the workspace root as
//! well, which is where sample directories usually live.

#![allow(dead_code)]

use std::fs;
use std::path::{Path, PathBuf};

/// Environment variable naming the sample directory.
pub const SAMPLE_DIR_VAR: &str = "CW_TEST_F3D_DIR";

/// Environment variable designating the 2707 verification run. Set (to any value) together
/// with `CW_TEST_F3D_DIR`, it requires the corpus to be the designated 2707 corpus: the
/// confirmed assertions then demand the exact coverage totals below.
pub const CORPUS_2707_VAR: &str = "CW_TEST_F3D_2707";

/// The expected coverage totals of the designated 2707 corpus — the 221 designs re-saved by
/// build 2707.1.38 (harness run `20261221T020350Z`): 6890 members, of which 3561 are
/// method-93 (zstd) and 442 are OGS members. The confirmed assertions in `uncertain.rs` were
/// measured against this corpus; a generic run against any other corpus skips them.
pub const EXPECTED_ARCHIVES_2707: usize = 221;
pub const EXPECTED_MEMBERS_2707: usize = 6_890;
pub const EXPECTED_ZSTD_MEMBERS_2707: usize = 3_561;
pub const EXPECTED_OGS_MEMBERS_2707: usize = 442;

/// The sample root and every `.f3d` file under it, sorted; `None` (with a note on stderr) when
/// the variable is unset.
pub fn samples() -> Option<(PathBuf, Vec<PathBuf>)> {
    let Some(root) = std::env::var_os(SAMPLE_DIR_VAR) else {
        eprintln!("{SAMPLE_DIR_VAR} is not set: skipping sample-archive test");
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
