//! Opening a package as Fusion's package reader does: folder detection, name handling, the
//! folder tree built from a sorted folder list, duplicates, lost folders and the names it
//! refuses.

use cw_zip::{CodePages, FileData, OpenOptions, Package, ZipArchive, ZipError};

/// One member of a hand-built archive, Stored.
struct M {
    name: Vec<u8>,
    host: u8,
    attributes: u32,
    method: u16,
    data: Vec<u8>,
}

/// A file on a Unix host.
fn file(name: &str, data: &[u8]) -> M {
    M {
        name: name.as_bytes().to_vec(),
        host: 3,
        attributes: 0o100_664 << 16,
        method: 0,
        data: data.to_vec(),
    }
}

/// A folder entry on a Unix host.
fn folder(name: &str) -> M {
    M {
        name: name.as_bytes().to_vec(),
        host: 3,
        attributes: (0o040_775 << 16) | 0x10,
        method: 0,
        data: Vec::new(),
    }
}

fn build(members: &[M]) -> Vec<u8> {
    let mut body = Vec::new();
    let mut offsets = Vec::new();
    for m in members {
        offsets.push(body.len() as u32);
        body.extend_from_slice(b"PK\x03\x04\x14\0\0\0");
        body.extend_from_slice(&m.method.to_le_bytes());
        body.extend_from_slice(&[0, 0, 0x21, 0]);
        body.extend_from_slice(&crc32fast::hash(&m.data).to_le_bytes());
        body.extend_from_slice(&(m.data.len() as u32).to_le_bytes());
        body.extend_from_slice(&(m.data.len() as u32).to_le_bytes());
        body.extend_from_slice(&(m.name.len() as u16).to_le_bytes());
        body.extend_from_slice(&[0, 0]);
        body.extend_from_slice(&m.name);
        body.extend_from_slice(&m.data);
    }
    let cd_start = body.len() as u32;
    for (m, offset) in members.iter().zip(&offsets) {
        body.extend_from_slice(b"PK\x01\x02\x2e");
        body.push(m.host);
        body.extend_from_slice(b"\x14\0\0\0");
        body.extend_from_slice(&m.method.to_le_bytes());
        body.extend_from_slice(&[0, 0, 0x21, 0]);
        body.extend_from_slice(&crc32fast::hash(&m.data).to_le_bytes());
        body.extend_from_slice(&(m.data.len() as u32).to_le_bytes());
        body.extend_from_slice(&(m.data.len() as u32).to_le_bytes());
        body.extend_from_slice(&(m.name.len() as u16).to_le_bytes());
        body.extend_from_slice(&[0; 8]);
        body.extend_from_slice(&m.attributes.to_le_bytes());
        body.extend_from_slice(&offset.to_le_bytes());
        body.extend_from_slice(&m.name);
    }
    let count = (members.len() as u16).to_le_bytes();
    let cd_size = body.len() as u32 - cd_start;
    body.extend_from_slice(b"PK\x05\x06\0\0\0\0");
    body.extend_from_slice(&count);
    body.extend_from_slice(&count);
    body.extend_from_slice(&cd_size.to_le_bytes());
    body.extend_from_slice(&cd_start.to_le_bytes());
    body.extend_from_slice(&[0, 0]);
    body
}

/// The package's members in save order, folders shown with a trailing `\`, files as
/// `path=data`.
fn open(members: &[M]) -> Result<Vec<String>, ZipError> {
    open_with(members, OpenOptions::default())
}

fn open_with(members: &[M], options: OpenOptions) -> Result<Vec<String>, ZipError> {
    let bytes = build(members);
    let archive = ZipArchive::new(&bytes)?;
    let package = Package::open_with(&archive, options)?;
    Ok(package
        .members()
        .into_iter()
        .map(|m| {
            let path = String::from_utf16(&m.path).unwrap();
            match m.file.map(|f| f.data()) {
                None => path,
                Some(FileData::Bytes(b)) => format!("{path}={}", String::from_utf8_lossy(b)),
                Some(FileData::Zeros(n)) => format!("{path}=<{n} zeros>"),
            }
        })
        .collect())
}

#[test]
fn fusion_packages_reopen_with_sibling_folders_in_descending_order() {
    let got = open(&[
        file("Manifest.dat", b"m"),
        folder("S/"),
        folder("S/B/"),
        folder("S/d/"),
        folder("S/A/"),
        file("S/B/1", b"1"),
        file("S/d/2", b"2"),
        file("S/A/3", b"3"),
        file("S/A/0", b"0"),
    ])
    .unwrap();
    assert_eq!(
        got,
        [
            "S\\",
            "S\\d\\",
            "S\\B\\",
            "S\\A\\",
            "Manifest.dat=m",
            "S\\d\\2=2",
            "S\\B\\1=1",
            "S\\A\\3=3",
            "S\\A\\0=0"
        ]
    );
}

#[test]
fn siblings_sort_with_a_to_z_folded_to_lower_case_and_compared_by_unit() {
    // Folded: "a b\" < "a\" (space below backslash) < "a_b\" (underscore above it) < "b\".
    let got = open(&[folder("a/"), folder("B/"), folder("a b/"), folder("a_b/")]).unwrap();
    assert_eq!(got, ["B\\", "a_b\\", "a\\", "a b\\"]);
}

#[test]
fn files_keep_local_header_order_within_their_folder() {
    let got = open(&[
        folder("f/"),
        file("f/B", b"1"),
        file("f/a", b"2"),
        file("f/b", b"3"),
    ])
    .unwrap();
    // The second "b" matches "B" without regard to case: the first one wins.
    assert_eq!(got, ["f\\", "f\\B=1", "f\\a=2"]);
}

#[test]
fn a_file_without_its_folder_entry_joins_the_first_folder_not_below_its_folder_part() {
    // "b\" is created for the first file; "a\" sorts below it, so "a/y" joins "b".
    assert_eq!(
        open(&[file("b/x", b"1"), file("a/y", b"2")]).unwrap(),
        ["b\\", "b\\x=1", "b\\y=2"]
    );
    // Only "P/" exists: "p/x" finds it.
    assert_eq!(
        open(&[folder("P/"), file("p/x", b"1")]).unwrap(),
        ["P\\", "P\\x=1"]
    );
    // Every folder sorts below "z\": a folder is created for it.
    assert_eq!(
        open(&[folder("a/"), file("z/x", b"1")]).unwrap(),
        ["z\\", "a\\", "z\\x=1"]
    );
}

#[test]
fn a_folder_without_its_parent_entry_nests_under_a_sibling_or_is_lost() {
    // "P\B\" finds "P\A\" as its parent; "P\A\" finds nothing sorted before it and is lost,
    // with "B" inside it.
    assert_eq!(
        open(&[folder("P/A/"), folder("P/B/"), file("P/B/f", b"1")]).unwrap(),
        Vec::<String>::new()
    );
    assert_eq!(
        open(&[folder("Q/A/"), file("Q/A/f", b"1")]).unwrap(),
        Vec::<String>::new()
    );
    // "P\A\" first finds "P\0\" sorted before it, which is then lost the same way.
    assert_eq!(
        open(&[folder("P/0/"), folder("P/A/"), file("P/A/f", b"1")]).unwrap(),
        Vec::<String>::new()
    );
    // With the parent present every folder finds it.
    assert_eq!(
        open(&[
            folder("P/"),
            folder("P/0/"),
            folder("P/A/"),
            file("P/A/f", b"1")
        ])
        .unwrap(),
        ["P\\", "P\\A\\", "P\\0\\", "P\\A\\f=1"]
    );
}

#[test]
fn of_two_folders_equal_but_for_case_the_later_survives_empty() {
    let got = open(&[
        folder("A/"),
        folder("a/"),
        file("A/x", b"1"),
        file("a/y", b"2"),
    ])
    .unwrap();
    assert_eq!(got, ["a\\"]);
}

#[test]
fn folder_detection_follows_the_host_and_attributes() {
    let unix = |name: &str, mode: u32| M {
        name: name.as_bytes().to_vec(),
        host: 3,
        attributes: mode << 16,
        method: 0,
        data: b"data".to_vec(),
    };
    // Any mode with bit 0x4000 is a folder, even a block device or a socket.
    for mode in [0o040_000, 0o060_000, 0o140_000] {
        assert_eq!(open(&[unix("d/", mode)]).unwrap(), ["d\\"], "{mode:o}");
    }
    assert_eq!(open(&[unix("d", 0o100_644)]).unwrap(), ["d=data"]);
    let dos = |name: &str, attributes: u32, data: &[u8], host: u8| M {
        name: name.as_bytes().to_vec(),
        host,
        attributes,
        method: 0,
        data: data.to_vec(),
    };
    // A trailing slash with data and attributes that are not a folder's: a file named "".
    assert_eq!(
        open(&[dos("x/", 0x20, b"12345", 0)]).unwrap(),
        ["x\\", "x\\=12345"]
    );
    assert_eq!(open(&[dos("x/", 0x20, b"", 0)]).unwrap(), ["x\\"]);
    assert_eq!(open(&[dos("x/", 0, b"12345", 0)]).unwrap(), ["x\\"]);
    // Hosts outside the list go by the name only.
    assert_eq!(open(&[dos("xy", 0x10, b"1", 10)]).unwrap(), ["xy=1"]);
    assert_eq!(open(&[dos("xy/", 0x20, b"1", 10)]).unwrap(), ["xy\\"]);
    // Hosts 7 and 20 read the DOS directory bit.
    assert_eq!(open(&[dos("xy/", 0x10, b"1", 20)]).unwrap(), ["xy\\"]);
    // A folder found by its attributes without a trailing slash loses its last character;
    // files under its full name never find it.
    assert_eq!(
        open(&[dos("abc", 0x10, b"", 0), file("abc/f", b"1")]).unwrap(),
        ["abc\\", "ab\\", "abc\\f=1"]
    );
}

#[test]
fn names_stop_at_a_nul_after_the_folder_test() {
    let mut f = file("d/ab", b"1");
    f.name = b"d/ab\0cd".to_vec();
    assert_eq!(open(&[folder("d/"), f]).unwrap(), ["d\\", "d\\ab=1"]);
    // "a\0/" ends in a slash, so it is a folder, named "a": a one-character folder name stops
    // Fusion.
    let mut g = folder("a/");
    g.name = b"a\0/".to_vec();
    g.attributes = 0;
    assert!(matches!(open(&[g]), Err(ZipError::PackageRefused(_))));
}

#[test]
fn empty_file_names_stay_at_the_root_once() {
    let got = open(&[file("", b"1"), file("", b"2"), file("k", b"3")]).unwrap();
    assert_eq!(got, ["=1", "k=3"]);
}

#[test]
fn folder_parts_of_260_units_and_one_character_folder_names_are_refused() {
    let long = |units: usize| format!("{}/f", "x".repeat(units - 1));
    let ok = long(259);
    assert_eq!(open(&[file(&ok, b"1")]).unwrap().len(), 2);
    let bad = long(260);
    assert!(matches!(
        open(&[file(&bad, b"1")]),
        Err(ZipError::PackageRefused(_))
    ));
    // A top-level folder name is not limited.
    let top = format!("{}/", "y".repeat(400));
    assert_eq!(open(&[folder(&top)]).unwrap().len(), 1);
    // A file under a leading slash with no folder sorting at or above "\" creates a folder
    // named "\".
    assert!(matches!(
        open(&[file("/x", b"1")]),
        Err(ZipError::PackageRefused(_))
    ));
    // With such a folder present the file joins it instead.
    assert_eq!(
        open(&[folder("a/"), file("/x", b"1")]).unwrap(),
        ["a\\", "a\\x=1"]
    );
}

#[test]
fn members_follow_local_header_order_not_the_central_directory() {
    let mut bytes = build(&[folder("d/"), file("d/A", b"1"), file("d/B", b"2")]);
    // Swap the two file records of the central directory.
    let cd = bytes.len() - 22 - (3 * 46 + 2 + 3 + 3);
    let first = cd + 46 + 2;
    let records = bytes[first..first + 2 * (46 + 3)].to_vec();
    bytes[first..first + 49].copy_from_slice(&records[49..]);
    bytes[first + 49..first + 98].copy_from_slice(&records[..49]);
    let archive = ZipArchive::new(&bytes).unwrap();
    let package = Package::open(&archive).unwrap();
    let names: Vec<String> = package
        .members()
        .iter()
        .map(|m| String::from_utf16(&m.path).unwrap())
        .collect();
    assert_eq!(names, ["d\\", "d\\A", "d\\B"]);
}

#[test]
fn unread_methods_give_zeros_and_bad_members_fail_the_open() {
    let mut m = file("x", b"abc");
    m.method = 14;
    assert_eq!(open(&[m]).unwrap(), ["x=<3 zeros>"]);
    let mut bytes = build(&[file("x", b"abc")]);
    let at = 30 + 1;
    bytes[at] ^= 1;
    let archive = ZipArchive::new(&bytes).unwrap();
    assert!(matches!(
        Package::open(&archive),
        Err(ZipError::CrcMismatch { .. })
    ));
}

#[test]
fn folder_entries_are_never_read() {
    let mut d = folder("d/");
    d.data = b"junk".to_vec();
    let mut bytes = build(&[d]);
    // Break the folder's data: its CRC no longer matches, but it is never checked.
    bytes[30 + 2] ^= 1;
    let archive = ZipArchive::new(&bytes).unwrap();
    assert_eq!(Package::open(&archive).unwrap().members().len(), 1);
}

#[test]
fn names_decode_with_the_system_code_pages() {
    let dos = M {
        name: vec![b'd', b'/', 0x81],
        host: 0,
        attributes: 0x20,
        method: 0,
        data: b"1".to_vec(),
    };
    let english = open(&[folder("d/"), dos]).unwrap();
    assert_eq!(english, ["d\\", "d\\\u{fc}=1"]);
    let dos = M {
        name: vec![b'd', b'/', 0x81],
        host: 0,
        attributes: 0x20,
        method: 0,
        data: b"1".to_vec(),
    };
    let russian = OpenOptions {
        pages: CodePages::new(1251, 866).unwrap(),
        ..OpenOptions::default()
    };
    assert_eq!(
        open_with(&[folder("d/"), dos], russian).unwrap(),
        ["d\\", "d\\\u{411}=1"]
    );
}
