//! Black-box acceptance tests for the f3d <-> c3d mapping (see `src/c3d.rs` and
//! `private/DESIGN_C3D.md` §4).
//!
//! Every sample is mapped to a `.c3d` container and back: the rebuilt document saves byte
//! identically to the source archive, a re-saved container carries every section forward
//! unchanged, and the produced containers pass the full integrity check over their history.
//!
//! Like the other corpus tests these fail loudly when `CW_TEST_F3D_DIR` is unset: a silent
//! skip would read as a pass.

mod common;

use std::fs;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicUsize, Ordering};

use common::{samples, short};
use cw_c3d::Container;
use cw_f3d::{F3dDocument, SaveOptions, SaveStamp};

static SCRATCH: AtomicUsize = AtomicUsize::new(0);

/// A fresh scratch directory under the system temp dir, unique per call. The produced `.c3d`
/// files live there; `Container::create` refuses an existing path, so every sample gets its
/// own fresh file.
fn scratch_dir(tag: &str) -> PathBuf {
    let dir = std::env::temp_dir().join(format!(
        "cw-f3d-c3d-{}-{}-{}",
        std::process::id(),
        SCRATCH.fetch_add(1, Ordering::Relaxed),
        tag
    ));
    fs::create_dir_all(&dir).unwrap_or_else(|e| panic!("cannot create {}: {e}", dir.display()));
    dir
}

/// `.f3d` bytes -> `.c3d` at `c3d_path` -> rebuilt document -> saved bytes, compared with
/// the source. The rebuild replays member order, compression method and the stored DOS
/// timestamp, so the save reproduces the source archive exactly.
fn round_trip(c3d_path: &Path, f3d_bytes: &[u8]) -> Result<(), String> {
    let doc = F3dDocument::open(f3d_bytes).map_err(|e| e.to_string())?;
    cw_f3d::to_c3d(c3d_path, &doc, "cw-f3d round trip").map_err(|e| e.to_string())?;
    let rebuilt = cw_f3d::from_c3d(c3d_path).map_err(|e| e.to_string())?;
    let saved = rebuilt
        .save(&SaveOptions {
            stamp: SaveStamp::Kept,
            reencode: false,
        })
        .map_err(|e| e.to_string())?;
    match first_difference(f3d_bytes, &saved) {
        None => Ok(()),
        Some(diff) => Err(diff),
    }
}

/// `.f3d` bytes -> `.c3d` at `c3d_path`: the container passes the full integrity check, a
/// re-save grows the history by one commit while carrying every section forward unchanged
/// (equal sections mean equal chunk sets), and the rebuilt document from the grown history
/// still saves byte identically.
fn history_round_trip(c3d_path: &Path, f3d_bytes: &[u8]) -> Result<(), String> {
    let doc = F3dDocument::open(f3d_bytes).map_err(|e| e.to_string())?;
    cw_f3d::to_c3d(c3d_path, &doc, "first save").map_err(|e| e.to_string())?;
    // Open the produced container: the explicit full-file integrity check over every chunk
    // reachable from every retained commit.
    let container = Container::open(c3d_path).map_err(|e| e.to_string())?;
    container.verify_all().map_err(|e| e.to_string())?;
    let before = container
        .head()
        .cloned()
        .ok_or_else(|| "container holds no commits".to_owned())?;
    drop(container);
    // Re-open and re-save: the history grows by one commit; every section is staged by
    // reference and carried forward, so the section set must not change.
    let mut container = Container::open(c3d_path).map_err(|e| e.to_string())?;
    let after = container.save("resave").map_err(|e| e.to_string())?;
    drop(container);
    if before.sections != after.sections {
        return Err("re-save changed the section set".to_owned());
    }
    // The rebuilt document from the grown history still round-trips byte identically.
    let rebuilt = cw_f3d::from_c3d(c3d_path).map_err(|e| e.to_string())?;
    let saved = rebuilt
        .save(&SaveOptions {
            stamp: SaveStamp::Kept,
            reencode: false,
        })
        .map_err(|e| e.to_string())?;
    match first_difference(f3d_bytes, &saved) {
        None => Ok(()),
        Some(diff) => Err(diff),
    }
}

/// First differing byte, or `None` when the two are equal.
fn first_difference(a: &[u8], b: &[u8]) -> Option<String> {
    for (i, (x, y)) in a.iter().zip(b).enumerate() {
        if x != y {
            return Some(format!(
                "byte {i}: {:02x} != {:02x} (lengths {} vs {})",
                x,
                y,
                a.len(),
                b.len()
            ));
        }
    }
    (a.len() != b.len()).then(|| format!("length {} vs {}", a.len(), b.len()))
}

/// Every sample `.f3d` -> `.c3d` -> `.f3d'` is byte-identical (private/DESIGN_C3D.md §4).
#[test]
fn every_sample_round_trips_byte_identically() {
    let (root, paths) = samples();
    let dir = scratch_dir("round-trip");
    let mut failures = Vec::new();
    let mut checked = 0;
    for (i, path) in paths.iter().enumerate() {
        let bytes =
            fs::read(path).unwrap_or_else(|e| panic!("cannot read {}: {e}", path.display()));
        let name = short(&root, path);
        let c3d_path = dir.join(format!("{i:04}.c3d"));
        match round_trip(&c3d_path, &bytes) {
            Ok(()) => checked += 1,
            Err(e) => failures.push(format!("{name}: {e}")),
        }
    }
    fs::remove_dir_all(&dir).ok();
    for f in &failures {
        eprintln!("  {f}");
    }
    assert!(
        failures.is_empty(),
        "{} of {} samples failed the .f3d -> .c3d -> .f3d round trip",
        failures.len(),
        paths.len()
    );
    assert_eq!(checked, paths.len());
    eprintln!("checked {checked} samples: .f3d -> .c3d -> .f3d byte-identical");
}

/// Every produced container verifies over its whole history, and re-saving it carries every
/// section forward unchanged (sections equal => chunk sets equal).
#[test]
fn every_container_verifies_and_resaves_to_the_same_sections() {
    let (root, paths) = samples();
    let dir = scratch_dir("history");
    let mut failures = Vec::new();
    let mut checked = 0;
    for (i, path) in paths.iter().enumerate() {
        let bytes =
            fs::read(path).unwrap_or_else(|e| panic!("cannot read {}: {e}", path.display()));
        let name = short(&root, path);
        let c3d_path = dir.join(format!("{i:04}.c3d"));
        match history_round_trip(&c3d_path, &bytes) {
            Ok(()) => checked += 1,
            Err(e) => failures.push(format!("{name}: {e}")),
        }
    }
    fs::remove_dir_all(&dir).ok();
    for f in &failures {
        eprintln!("  {f}");
    }
    assert!(
        failures.is_empty(),
        "{} of {} samples failed the .c3d history round trip",
        failures.len(),
        paths.len()
    );
    assert_eq!(checked, paths.len());
    eprintln!("checked {checked} samples: verify_all green, re-save keeps every section");
}
