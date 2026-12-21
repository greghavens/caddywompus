//! Behaviors chosen without confirmation against the current Fusion build. Each test states
//! what the crate does today and what to compare in a differential run; see `UNCERTAIN.md`.

use cw_zip::format::{DEFAULT_DIRECTORY_MODE, DEFAULT_FILE_MODE};
use cw_zip::layout::TOP_LEVEL_FILE_ORDER;
use cw_zip::{
    ArchiveBuilder, DEFAULT_FLAGS, DEFLATE_LEVEL, MEM_LEVEL, Method, STORED_MAX_SIZE, WINDOW_BITS,
    method_for_size,
};

#[test]
#[ignore = "needs differential confirmation"]
fn general_purpose_flags() {
    // Save a design with the current build and read the flags of every entry: expected 0, not
    // the UTF-8 flag 0x0800 seen in one older sample.
    assert_eq!(DEFAULT_FLAGS, 0);
}

#[test]
#[ignore = "needs differential confirmation"]
fn stored_versus_deflate_threshold() {
    // Save designs whose Properties.dat (or another small member) is 0 to 8 bytes long and
    // record which sizes are Stored: expected exactly the sizes up to 4.
    assert_eq!(STORED_MAX_SIZE, 4);
    let stored: Vec<u64> = (0..=8)
        .filter(|&n| method_for_size(n) == Method::Stored)
        .collect();
    assert_eq!(stored, [0, 1, 2, 3, 4]);
}

#[test]
#[ignore = "needs differential confirmation"]
fn member_order_inside_groups() {
    // Save the same design several times and compare the member order. The crate keeps the
    // caller's order inside a sub-asset and ranks sub-assets by their folder order; Fusion's
    // own rule inside a sub-asset is unknown (it differs between similar documents).
    assert_eq!(
        TOP_LEVEL_FILE_ORDER,
        [
            "Manifest.dat",
            "Properties.dat",
            "ComponentReferenceData.json"
        ]
    );
    let mut b = ArchiveBuilder::new();
    b.add_folder("S[Active]/").unwrap();
    b.add_file("S[Active]/Breps.BlobParts/BREP.b.smbh", b"h")
        .unwrap();
    b.add_file("S[Active]/Breps.BlobParts/BREP.a.smb", b"s")
        .unwrap();
    b.add_folder("S[Active]/Design1/").unwrap();
    assert_eq!(
        b.ordered_names(),
        [
            "S[Active]/",
            "S[Active]/Breps.BlobParts/",
            "S[Active]/Design1/",
            "S[Active]/Breps.BlobParts/BREP.b.smbh",
            "S[Active]/Breps.BlobParts/BREP.a.smb",
        ]
    );
}

#[test]
#[ignore = "needs differential confirmation"]
fn deflate_parameters_of_the_current_build() {
    // Save a design with the current build and recompress each deflated member with this
    // crate's Deflater: every member must match byte for byte (it does for the shipped samples).
    assert_eq!((DEFLATE_LEVEL, WINDOW_BITS, MEM_LEVEL), (6, 15, 8));
}

#[test]
#[ignore = "needs differential confirmation"]
fn default_unix_modes() {
    // The modes follow the saving process's umask. Compare with a save under the target
    // environment: expected directories 040775 and files 100664 as in most samples.
    assert_eq!(DEFAULT_DIRECTORY_MODE, 0o040_775);
    assert_eq!(DEFAULT_FILE_MODE, 0o100_664);
}

#[test]
#[ignore = "needs differential confirmation"]
fn names_outside_ascii() {
    // Save a design whose name has non-ASCII letters and read its member names and flags. The
    // crate writes the name's UTF-8 bytes unchanged with the archive's flags (0 by default).
    let mut b = ArchiveBuilder::new();
    b.add_file("Bücher[Active]/Manifest.dat", b"m").unwrap();
    let bytes = b.to_vec(cw_zip::WriterOptions::default()).unwrap();
    let archive = cw_zip::ZipArchive::new(&bytes).unwrap();
    for e in archive.entries() {
        assert_eq!(e.flags(), DEFAULT_FLAGS);
        assert!(e.name().unwrap().starts_with("Bücher[Active]/"));
    }
}
