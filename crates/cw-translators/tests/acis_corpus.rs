//! Reads every binary body (`.smb`, `.smbh`) of the sample design archives with the ACIS
//! reader and builds the bodies.
//!
//! The archives are never part of the repository: set `CW_TEST_F3D_DIR` to a directory
//! holding `.f3d` files (searched recursively). The test fails when the variable is unset,
//! so that a missing corpus never reads as a pass.
//!
//! Every body must either build, or be refused because it holds a record kind the
//! reader does not support; any other failure (a malformed stream, a supported body that
//! does not build) fails the test. The counts, and the refused record kinds, are printed.

use std::collections::BTreeMap;
use std::fs;
use std::path::{Path, PathBuf};

use cw_translators::error::ErrorKind;
use cw_translators::formats::acis;
use cw_translators::formats::exchange::to_body;

const SAMPLE_DIR_VAR: &str = "CW_TEST_F3D_DIR";

fn samples() -> Vec<PathBuf> {
    let Some(root) = std::env::var_os(SAMPLE_DIR_VAR) else {
        panic!(
            "{SAMPLE_DIR_VAR} is not set: the corpus test cannot run without the sample .f3d files"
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
    assert!(!found.is_empty(), "{SAMPLE_DIR_VAR} holds no .f3d files");
    found
}

fn collect(dir: &Path, out: &mut Vec<PathBuf>) {
    for entry in fs::read_dir(dir).unwrap_or_else(|e| panic!("cannot list {}: {e}", dir.display()))
    {
        let path = entry.expect("directory entry").path();
        if path.is_dir() {
            collect(&path, out);
        } else if path
            .extension()
            .is_some_and(|x| x.eq_ignore_ascii_case("f3d"))
        {
            out.push(path);
        }
    }
}

#[test]
fn corpus_bodies_build() {
    let mut streams = 0usize;
    let mut bodies = 0usize;
    let mut empty = 0usize;
    let mut built = 0usize;
    let mut closed = 0usize;
    let mut refused: BTreeMap<String, usize> = BTreeMap::new();
    let mut failures: Vec<String> = Vec::new();
    for path in samples() {
        let bytes = fs::read(&path).unwrap_or_else(|e| panic!("{}: {e}", path.display()));
        let archive =
            cw_zip::ZipArchive::new(&bytes).unwrap_or_else(|e| panic!("{}: {e}", path.display()));
        for entry in archive.entries() {
            let Some(name) = entry.name() else { continue };
            if !(name.ends_with(".smb") || name.ends_with(".smbh")) {
                continue;
            }
            let label = format!(
                "{}:{name}",
                path.file_name().unwrap_or_default().to_string_lossy()
            );
            let data = archive
                .read(entry)
                .unwrap_or_else(|e| panic!("{label}: {e}"));
            streams += 1;
            let decoded = match acis::decode(&data) {
                Ok(d) => d,
                Err(e) => {
                    failures.push(format!("{label}: {e}"));
                    continue;
                }
            };
            for x in acis::exchange_bodies(&decoded) {
                bodies += 1;
                match x {
                    Err(e) if e.kind == ErrorKind::Unsupported => {
                        *refused.entry(e.detail.clone()).or_default() += 1;
                    }
                    Err(e) => failures.push(format!("{label}: {e}")),
                    Ok(x) if x.lumps.is_empty() => empty += 1,
                    Ok(x) => match to_body(&x) {
                        Ok(_) => {
                            built += 1;
                            if x.is_solid() {
                                closed += 1;
                            }
                        }
                        Err(e) => failures.push(format!("{label}: build: {e}")),
                    },
                }
            }
        }
    }
    println!("streams read: {streams}");
    println!("body records: {bodies}");
    println!("bodies without faces: {empty}");
    println!("bodies built: {built} ({closed} closed)");
    for (why, n) in &refused {
        println!("refused {n}: {why}");
    }
    for f in failures.iter().take(40) {
        println!("FAILED {f}");
    }
    assert!(streams > 0, "no binary bodies in the samples");
    assert!(
        failures.is_empty(),
        "{} bodies failed (see the output)",
        failures.len()
    );
    assert!(built > 0);
}
