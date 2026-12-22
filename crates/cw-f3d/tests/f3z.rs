//! `.f3z` archives: the local open (extraction, root lookup, reference folder) and the writer.

use std::fs;
use std::path::{Path, PathBuf};

use cw_f3d::F3dError;
use cw_f3d::f3z::{
    DESCRIPTION_MEMBER, MANIFEST_MEMBER, XREF_FOLDER, extract_for_open, extraction_folder,
    safe_member_path, write_f3z,
};
use cw_zip::{Method, WriterOptions, ZipArchive, ZipWriter};

/// A fresh, empty folder for one test.
fn scratch(name: &str) -> PathBuf {
    let dir = Path::new(env!("CARGO_TARGET_TMPDIR"))
        .join("f3z")
        .join(name);
    let _ = fs::remove_dir_all(&dir);
    fs::create_dir_all(&dir).unwrap();
    dir
}

fn archive(members: &[(&str, &[u8])]) -> Vec<u8> {
    let mut w = ZipWriter::new(Vec::new(), WriterOptions::default());
    for (name, data) in members {
        w.add_file_with_method(name, data, Method::Stored).unwrap();
    }
    w.finish().unwrap()
}

/// Replace every occurrence of `from` in `bytes` with `to` (same length): member names the
/// writer refuses are written under a placeholder and patched in both of their headers.
fn rename(bytes: &mut [u8], from: &[u8], to: &[u8]) {
    assert_eq!(from.len(), to.len());
    let mut i = 0;
    let mut found = 0;
    while i + from.len() <= bytes.len() {
        if &bytes[i..i + from.len()] == from {
            bytes[i..i + from.len()].copy_from_slice(to);
            found += 1;
        }
        i += 1;
    }
    assert_eq!(found, 2, "{from:?} in the local and central headers");
}

#[test]
fn member_paths_follow_the_safe_path_rule() {
    assert_eq!(safe_member_path("A.f3d"), "A.f3d");
    assert_eq!(safe_member_path("sub/B.f3d"), "sub/B.f3d");
    assert_eq!(safe_member_path("../evil.txt"), "evil.txt");
    assert_eq!(safe_member_path("/abs.txt"), "abs.txt");
    assert_eq!(safe_member_path("x..\\y.txt"), "xy.txt");
    assert_eq!(safe_member_path("C:\\dir\\f.txt"), "dir/f.txt");
    assert_eq!(safe_member_path("a/../../b"), "a/b");
    // A trailing `..` with no separator after it stays.
    assert_eq!(safe_member_path("a/.."), "a/..");
}

#[test]
fn a_local_open_extracts_beside_the_archive_and_fills_the_reference_folder() {
    let dir = scratch("open");
    let path = dir.join("Pack.f3z");
    let mut bytes = archive(&[
        (MANIFEST_MEMBER, br#"{"root":"A.f3d"}"#),
        ("A.f3d", b"root design"),
        ("sub/B.f3d", b"child design"),
        ("p1_evil.txt", b"one"),
        ("p2ab.txt", b"two"),
        ("p3_y.txt_", b"three"),
        (DESCRIPTION_MEMBER, b"{}"),
    ]);
    rename(&mut bytes, b"p1_evil.txt", b"../evil.txt");
    rename(&mut bytes, b"p2ab.txt", b"/abs.txt");
    rename(&mut bytes, b"p3_y.txt_", b"x..\\y.txt");
    fs::write(&path, &bytes).unwrap();

    let root = extract_for_open(&path).unwrap();
    let folder = dir.join("Pack_1");
    assert_eq!(root, folder.join("A.f3d"));
    assert_eq!(fs::read(&root).unwrap(), b"root design");
    assert_eq!(fs::read(folder.join("evil.txt")).unwrap(), b"one");
    assert_eq!(fs::read(folder.join("abs.txt")).unwrap(), b"two");
    assert_eq!(fs::read(folder.join("xy.txt")).unwrap(), b"three");
    // The reference folder holds the whole tree, subfolders included.
    let xref = folder.join(XREF_FOLDER);
    assert_eq!(fs::read(xref.join("A.f3d")).unwrap(), b"root design");
    assert_eq!(
        fs::read(xref.join("sub").join("B.f3d")).unwrap(),
        b"child design"
    );

    // Opening again uses the next free folder.
    assert_eq!(extraction_folder(&path), dir.join("Pack_2"));
    assert_eq!(
        extract_for_open(&path).unwrap(),
        dir.join("Pack_2").join("A.f3d")
    );
}

#[test]
fn an_archive_without_a_root_opens_nothing() {
    let dir = scratch("no-root");
    for (name, manifest) in [
        ("missing", None),
        ("no-member", Some(&br#"{"other":"A.f3d"}"#[..])),
        ("empty", Some(&br#"{"root":""}"#[..])),
    ] {
        let path = dir.join(format!("{name}.f3z"));
        let mut members: Vec<(&str, &[u8])> = vec![("A.f3d", b"design")];
        if let Some(m) = manifest {
            members.push((MANIFEST_MEMBER, m));
        }
        fs::write(&path, archive(&members)).unwrap();
        assert!(
            matches!(extract_for_open(&path), Err(F3dError::MissingMember(_))),
            "{name}"
        );
    }
}

#[test]
fn a_corrupt_member_fails_the_whole_open_and_removes_the_folder() {
    let dir = scratch("corrupt");
    let path = dir.join("Bad.f3z");
    let mut bytes = archive(&[
        (MANIFEST_MEMBER, br#"{"root":"A.f3d"}"#),
        ("A.f3d", b"root design"),
        ("sub/B.f3d", b"child design"),
    ]);
    let at = bytes
        .windows(12)
        .position(|w| w == b"child design")
        .unwrap();
    bytes[at] ^= 0xFF;
    fs::write(&path, &bytes).unwrap();
    assert!(extract_for_open(&path).is_err());
    assert!(!dir.join("Bad_1").exists());
}

#[test]
fn the_writer_lays_out_root_children_manifest_and_description() {
    let dir = scratch("write");
    let root = dir.join("Root.f3d");
    fs::write(&root, b"root design bytes").unwrap();
    fs::create_dir_all(dir.join("parts")).unwrap();
    let child = dir.join("parts").join("Child.f3d");
    fs::write(&child, b"child").unwrap();
    let out = dir.join("Out.f3z");
    write_f3z(&out, &root, &[child], b"{\"d\":1}").unwrap();

    // The standalone root is removed once the archive is written.
    assert!(!root.exists());
    let bytes = fs::read(&out).unwrap();
    let zip = ZipArchive::new(&bytes).unwrap();
    let names: Vec<_> = zip
        .entries()
        .iter()
        .map(|e| e.decoded_name().into_owned())
        .collect();
    assert_eq!(
        names,
        [
            "Root.f3d",
            "parts/Child.f3d",
            MANIFEST_MEMBER,
            DESCRIPTION_MEMBER
        ]
    );
    let read = |n: &str| zip.read(zip.by_name(n).unwrap()).unwrap().into_owned();
    assert_eq!(read("Root.f3d"), b"root design bytes");
    assert_eq!(read("parts/Child.f3d"), b"child");
    assert_eq!(read(MANIFEST_MEMBER), br#"{"root":"Root.f3d"}"#);
    assert_eq!(read(DESCRIPTION_MEMBER), b"{\"d\":1}");
    // Deflate above 4 bytes; `.f3z` members are never zstd.
    for e in zip.entries() {
        assert_eq!(e.method(), Some(Method::Deflated), "{:?}", e.decoded_name());
    }
}
