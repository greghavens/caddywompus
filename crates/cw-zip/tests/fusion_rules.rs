//! Fusion's rules for writing and reading design archives: flags, modes, versions, the
//! Stored/compressed size rule, member order, names outside ASCII, zstd frames and windows,
//! data descriptors and empty members.
//!
//! The rules measured on saved designs re-check the corpus whenever `CW_TEST_F3D_DIR` is set:
//! they expect the designated 2707 corpus (see `common`), and `CW_TEST_F3D_2707` designates the
//! run that requires its exact coverage totals.

mod common;

use std::fs;
use std::io::{Cursor, Read, Write};
use std::path::PathBuf;

use common::{
    CORPUS_2707_VAR, EXPECTED_ARCHIVES_2707, EXPECTED_MEMBERS_2707, EXPECTED_OGS_MEMBERS_2707,
    EXPECTED_ZSTD_MEMBERS_2707, samples, short,
};
use cw_zip::format::{
    DEFAULT_DIRECTORY_MODE, DEFAULT_FILE_MODE, DOS_DIRECTORY_ATTRIBUTE, FLAG_DATA_DESCRIPTOR,
};
use cw_zip::names::UNICODE_PATH_EXTRA_ID;
use cw_zip::{
    ArchiveBuilder, Clock, DEFLATE_LEVEL, Deflater, DosDateTime, FLAGS, Inflater, MEM_LEVEL,
    Method, STORED_MAX_SIZE, SeekArchive, WINDOW_BITS, WriterOptions, ZSTD_WINDOW_LOG_MAX,
    ZipArchive, ZipError, ZipWriter, ZstdDeflater, archive_method_for_extension,
    archive_method_for_path, method_for, method_for_size, path_extension,
};

fn options() -> WriterOptions {
    WriterOptions {
        clock: Clock::Fixed(DosDateTime::new(2026, 12, 20, 18, 30, 0).unwrap()),
        ..WriterOptions::default()
    }
}

/// The corpus totals the designated 2707 corpus holds: (archives, members, method-93 members,
/// OGS members).
fn corpus_totals(paths: &[PathBuf]) -> (usize, usize, usize, usize) {
    let mut members = 0;
    let mut zstd = 0;
    let mut ogs = 0;
    for path in paths {
        let bytes = fs::read(path).unwrap();
        let archive = ZipArchive::new(&bytes).unwrap();
        for e in archive.entries() {
            members += 1;
            if e.method() == Some(Method::Zstd) {
                zstd += 1;
            }
            if !e.is_dir() && inside_ogs_blob_folder(e.name().unwrap()) {
                ogs += 1;
            }
        }
    }
    (paths.len(), members, zstd, ogs)
}

/// True when this run is the designated 2707 verification (`CW_TEST_F3D_2707` set).
fn designated_2707() -> bool {
    std::env::var_os(CORPUS_2707_VAR).is_some()
}

/// Re-checks a measured rule against every sample archive when `CW_TEST_F3D_DIR` is set (see
/// `common`); `check` verifies one archive and returns the number of members it checked. The
/// rules were measured on the designated 2707 corpus (totals in `common`): a designated run
/// requires those exact totals first, and a generic run against any other corpus reports the
/// rule as skipped instead of asserting on archives it was never measured on. A corpus holding
/// none of the checked kind of member reports the rule as skipped too.
fn recheck_corpus(rule: &str, check: impl Fn(&ZipArchive<'_>, &str) -> usize) {
    let Some((root, paths)) = samples() else {
        return;
    };
    let expected = (
        EXPECTED_ARCHIVES_2707,
        EXPECTED_MEMBERS_2707,
        EXPECTED_ZSTD_MEMBERS_2707,
        EXPECTED_OGS_MEMBERS_2707,
    );
    let totals = corpus_totals(&paths);
    if designated_2707() {
        assert_eq!(
            totals, expected,
            "the designated 2707 run requires the exact coverage totals"
        );
    } else if totals != expected {
        eprintln!(
            "{rule}: SKIPPED — {} sample archives are not the designated 2707 corpus \
             (totals {:?}, expected {:?})",
            paths.len(),
            totals,
            expected
        );
        return;
    }
    let mut checked = 0;
    for path in &paths {
        let bytes = fs::read(path).unwrap();
        let archive = ZipArchive::new(&bytes).unwrap();
        checked += check(&archive, &short(&root, path));
    }
    if checked == 0 {
        eprintln!("{rule}: SKIPPED — no members of the checked kind in the corpus");
    } else {
        eprintln!(
            "{rule}: verified on {checked} members of {} sample archives",
            paths.len()
        );
    }
}

/// An archive holding one file `m` whose stored bytes are `raw`.
fn one_member(raw: &[u8], method: Method, crc32: u32, size: u64) -> Vec<u8> {
    let mut w = ZipWriter::new(Vec::new(), options());
    w.add_raw_file("m", method, crc32, size, raw).unwrap();
    w.finish().unwrap()
}

/// The result of reading the first member of `bytes` on every read path: whole in memory, into
/// a buffer, streamed through 64-byte reads, and the same two from a seekable source.
fn read_every_way(bytes: &[u8]) -> Vec<Result<Vec<u8>, ZipError>> {
    let archive = ZipArchive::new(bytes).unwrap();
    let e = &archive.entries()[0];
    let mut results = vec![archive.read(e).map(|d| d.into_owned())];
    let mut out = Vec::new();
    results.push(
        archive
            .read_into(e, &mut Inflater::new(), &mut out)
            .map(|()| out),
    );
    let streamed = |reader: &mut dyn Read| -> Result<Vec<u8>, ZipError> {
        let mut out = Vec::new();
        let mut small = [0u8; 64];
        loop {
            let n = reader.read(&mut small).map_err(ZipError::from)?;
            if n == 0 {
                return Ok(out);
            }
            out.extend_from_slice(&small[..n]);
        }
    };
    results.push(archive.reader(e).and_then(|mut r| streamed(&mut r)));
    let mut seek = SeekArchive::new(Cursor::new(bytes)).unwrap();
    let mut out = Vec::new();
    results.push(seek.read_into(0, &mut out).map(|()| out));
    results.push(seek.reader(0).and_then(|mut r| streamed(&mut r)));
    results
}

/// Asserts every read path gives `expected`.
fn assert_reads(bytes: &[u8], expected: &[u8]) {
    for (path, result) in read_every_way(bytes).into_iter().enumerate() {
        match result {
            Ok(data) => assert_eq!(data, expected, "read path {path}"),
            Err(e) => panic!("read path {path}: {e:?}"),
        }
    }
}

/// Asserts every read path rejects the member.
fn assert_rejected(bytes: &[u8]) {
    for (path, result) in read_every_way(bytes).into_iter().enumerate() {
        assert!(result.is_err(), "read path {path} accepted the member");
    }
}

/// The frame Fusion writes for `plain`.
fn frame_of(plain: &[u8]) -> Vec<u8> {
    let mut out = Vec::new();
    ZstdDeflater::default()
        .compress_into(plain, &mut out)
        .unwrap();
    out
}

/// A skippable frame around `content` (RFC 8878 section 3.1.2).
fn skippable_frame(content: &[u8]) -> Vec<u8> {
    let mut out = Vec::new();
    out.extend_from_slice(&0x184D2A50u32.to_le_bytes());
    out.extend_from_slice(&(content.len() as u32).to_le_bytes());
    out.extend_from_slice(content);
    out
}

/// Bytes that do not compress well, so frames and members get large.
fn noise(len: usize) -> Vec<u8> {
    let mut state = 0x9E37_79B9u32;
    (0..len)
        .map(|_| {
            state ^= state << 13;
            state ^= state >> 17;
            state ^= state << 5;
            state as u8
        })
        .collect()
}

#[test]
fn general_purpose_flags() {
    // Fusion writes flags 0 on every entry: no UTF-8 flag, no data descriptor, and no deflate
    // option bits at level 6.
    assert_eq!(FLAGS, 0);
    let mut w = ZipWriter::new(Vec::new(), WriterOptions::default());
    w.add_directory("D/").unwrap();
    w.add_file("D/f", b"data").unwrap();
    w.add_file("D/deflated", &[b'x'; 100]).unwrap();
    w.add_file("D/é", b"data").unwrap();
    let bytes = w.finish().unwrap();
    let archive = ZipArchive::new(&bytes).unwrap();
    assert_eq!(archive.entries().len(), 4);
    assert_eq!(
        archive.by_name("D/deflated").unwrap().method(),
        Some(Method::Deflated)
    );
    for e in archive.entries() {
        assert_eq!(e.flags(), 0, "{}", e.name().unwrap());
    }
    recheck_corpus("general_purpose_flags: flags 0", |archive, at| {
        let mut members = 0;
        for e in archive.entries() {
            members += 1;
            assert_eq!(e.flags(), 0, "{at} {}", e.name().unwrap());
        }
        members
    });
}

#[test]
fn stored_versus_compressed_threshold() {
    // Files under 5 bytes are Stored, the empty file included; from 5 bytes on, the archive's
    // method, whatever the member.
    assert_eq!(STORED_MAX_SIZE, 4);
    for method in [Method::Deflated, Method::Zstd] {
        let stored: Vec<u64> = (0..=8)
            .filter(|&n| method_for(n, method) == Method::Stored)
            .collect();
        assert_eq!(stored, [0, 1, 2, 3, 4]);
        for n in [5, 6, 59, 60, 1 << 20] {
            assert_eq!(method_for(n, method), method);
        }
    }
    assert_eq!(method_for_size(5), Method::Deflated);

    // A 5-byte file is compressed even though that makes it larger.
    for method in [Method::Deflated, Method::Zstd] {
        let mut w = ZipWriter::new(Vec::new(), options());
        w.set_method(method);
        w.add_file("four", b"abcd").unwrap();
        w.add_file("five", b"abcde").unwrap();
        let bytes = w.finish().unwrap();
        let archive = ZipArchive::new(&bytes).unwrap();
        let four = archive.by_name("four").unwrap();
        let five = archive.by_name("five").unwrap();
        assert_eq!(four.method(), Some(Method::Stored));
        assert_eq!(five.method(), Some(method));
        assert!(five.compressed_size() > five.size(), "{method:?}");
        assert_eq!(&*archive.read(five).unwrap(), b"abcde");
    }
}

#[test]
fn the_archive_method_follows_the_file_extension() {
    for ext in ["f3d", "F3D", "f2d", "f2t", "F2t"] {
        assert_eq!(archive_method_for_extension(ext), Method::Zstd, "{ext}");
    }
    for ext in ["zip", "adsklib", "f3z", "", "protein"] {
        assert_eq!(archive_method_for_extension(ext), Method::Deflated, "{ext}");
    }
    let mut w = ZipWriter::new(Vec::new(), options());
    assert_eq!(w.method(), Method::Deflated);
    w.set_method(archive_method_for_extension("f3d"));
    assert_eq!(w.method(), Method::Zstd);
}

#[test]
fn the_archive_method_follows_the_written_path() {
    // The extension is taken from the file name after the last "/" or "\", from its last
    // dot (a leading one included); only A-Z are folded.
    for path in [
        "a/.F3D",
        "a\\B.F2T",
        "C:design.f3d",
        "C:\\Users\\x\\Part.f2d",
        "dir.zip/name.F3d",
    ] {
        assert_eq!(archive_method_for_path(path), Method::Zstd, "{path}");
    }
    for path in [
        "a.f3d/b",
        "dir.f3d\\name",
        "a.f3d.",
        "a.f3d/",
        "a.f3d.tmp",
        "design.f3d.tmp",
        "f3d",
        ".",
        "..",
        "a.f3z",
        "a.\u{ff26}3d",
    ] {
        assert_eq!(archive_method_for_path(path), Method::Deflated, "{path}");
    }
    assert_eq!(path_extension("a/.f3d"), ".f3d");
    assert_eq!(path_extension("x."), ".");
    assert_eq!(path_extension("dir.f3d\\name"), "");
    assert_eq!(path_extension("a.f3d/"), "");
    assert_eq!(path_extension("archive.tar.gz"), ".gz");
}

#[test]
fn members_are_written_breadth_first_in_creation_order() {
    // Nothing is sorted: folders level by level, then files level by level, each folder's
    // members in the order they were created. Re-creating a member keeps its place.
    let mut b = ArchiveBuilder::new();
    b.add_file("Manifest.dat", b"top").unwrap();
    b.add_file("Z[Active]/Manifest.dat", b"m").unwrap();
    b.add_file("Z[Active]/Previews/small.png", b"png").unwrap();
    b.add_file("Z[Active]/Design1/Deep/Deeper/x.dat", b"x")
        .unwrap();
    b.add_file("A/Manifest.dat", b"m").unwrap();
    b.add_file("A/Breps.BlobParts/b.smb", b"brep").unwrap();
    b.add_file("Properties.dat", b"props").unwrap();
    b.add_folder("Z[Active]/Images.BlobParts/").unwrap();
    b.add_file("ComponentReferenceData.json", b"{}").unwrap();
    // Re-created: data replaced, places kept.
    b.add_folder("Z[Active]/").unwrap();
    b.add_file("Manifest.dat", b"top, again").unwrap();
    let expected = [
        "Z[Active]/",
        "A/",
        "Z[Active]/Previews/",
        "Z[Active]/Design1/",
        "Z[Active]/Images.BlobParts/",
        "A/Breps.BlobParts/",
        "Z[Active]/Design1/Deep/",
        "Z[Active]/Design1/Deep/Deeper/",
        "Manifest.dat",
        "Properties.dat",
        "ComponentReferenceData.json",
        "Z[Active]/Manifest.dat",
        "A/Manifest.dat",
        "Z[Active]/Previews/small.png",
        "A/Breps.BlobParts/b.smb",
        "Z[Active]/Design1/Deep/Deeper/x.dat",
    ];
    assert_eq!(b.ordered_names(), expected);
    let bytes = b.to_vec(options()).unwrap();
    let archive = ZipArchive::new(&bytes).unwrap();
    let written: Vec<&str> = archive
        .entries()
        .iter()
        .map(|e| e.name().unwrap())
        .collect();
    assert_eq!(written, expected);
    assert_eq!(
        &*archive
            .read(archive.by_name("Manifest.dat").unwrap())
            .unwrap(),
        b"top, again"
    );
}

#[test]
fn deflate_parameters() {
    // The Deflate archives Fusion still writes use raw deflate at level 6, window 15 bits,
    // memLevel 8, default strategy: the same bytes as an independent level-6 raw deflate.
    assert_eq!((DEFLATE_LEVEL, WINDOW_BITS, MEM_LEVEL), (6, 15, 8));
    let data = b"Fusion design archive member, repeated. ".repeat(40);
    let mut ours = Vec::new();
    Deflater::new().compress_into(&data, &mut ours).unwrap();
    let mut reference = flate2::write::DeflateEncoder::new(Vec::new(), flate2::Compression::new(6));
    reference.write_all(&data).unwrap();
    assert_eq!(ours, reference.finish().unwrap());
    // And the member written with them carries flags 0.
    let mut w = ZipWriter::new(Vec::new(), options());
    w.add_file("m", &data).unwrap();
    let bytes = w.finish().unwrap();
    let archive = ZipArchive::new(&bytes).unwrap();
    let e = &archive.entries()[0];
    assert_eq!(
        (e.method(), e.flags(), e.compressed_size()),
        (Some(Method::Deflated), 0, ours.len() as u64)
    );
}

#[test]
fn default_unix_modes() {
    // Measured on the 2707 corpus: directories 040775 with the DOS directory bit, files 100664.
    assert_eq!(DEFAULT_DIRECTORY_MODE, 0o040_775);
    assert_eq!(DEFAULT_FILE_MODE, 0o100_664);
    let mut w = ZipWriter::new(Vec::new(), WriterOptions::default());
    w.add_directory("D/").unwrap();
    w.add_file("D/f", b"data").unwrap();
    let bytes = w.finish().unwrap();
    let archive = ZipArchive::new(&bytes).unwrap();
    let dir = archive.by_name("D/").unwrap();
    let file = archive.by_name("D/f").unwrap();
    assert_eq!(dir.external_attributes(), (0o040_775 << 16) | 0x10);
    assert_eq!(file.external_attributes(), 0o100_664 << 16);
    recheck_corpus(
        "default_unix_modes: 040775/0x10 folders, 100664/0 files",
        |archive, at| {
            let mut members = 0;
            for e in archive.entries() {
                members += 1;
                let ext = e.external_attributes();
                if e.is_dir() {
                    assert_eq!(
                        ext,
                        (0o040_775 << 16) | DOS_DIRECTORY_ATTRIBUTE,
                        "{at} {}",
                        e.name().unwrap()
                    );
                } else {
                    assert_eq!(ext, 0o100_664 << 16, "{at} {}", e.name().unwrap());
                }
            }
            members
        },
    );
}

#[test]
fn names_outside_ascii() {
    // The name is written as UTF-8 with flags 0, plus a Unicode Path extra field (version 1,
    // CRC-32 of the name bytes, the UTF-8 name) in both headers; ASCII names get no extra field.
    let mut b = ArchiveBuilder::new();
    b.add_file("Bücher[Active]/Manifest.dat", b"m").unwrap();
    b.add_file("Manifest.dat", b"m").unwrap();
    let bytes = b.to_vec(WriterOptions::default()).unwrap();
    let archive = ZipArchive::new(&bytes).unwrap();
    for e in archive.entries() {
        let name = e.name().unwrap();
        assert_eq!(e.flags(), FLAGS);
        assert_eq!(e.decoded_name(), name);
        if name.is_ascii() {
            assert!(e.extra().is_empty(), "{name}");
            continue;
        }
        let mut expected = Vec::new();
        expected.extend_from_slice(&UNICODE_PATH_EXTRA_ID.to_le_bytes());
        expected.extend_from_slice(&((name.len() + 5) as u16).to_le_bytes());
        expected.push(1);
        expected.extend_from_slice(&crc32fast::hash(name.as_bytes()).to_le_bytes());
        expected.extend_from_slice(name.as_bytes());
        assert_eq!(e.extra(), &expected[..], "{name}");
        // The local header carries the same field.
        let at = e.local_header_offset() as usize;
        let name_len = usize::from(u16::from_le_bytes([bytes[at + 26], bytes[at + 27]]));
        let extra_len = usize::from(u16::from_le_bytes([bytes[at + 28], bytes[at + 29]]));
        assert_eq!(&bytes[at + 30..at + 30 + name_len], name.as_bytes());
        assert_eq!(
            &bytes[at + 30 + name_len..at + 30 + name_len + extra_len],
            &expected[..]
        );
        if !e.is_dir() {
            assert_eq!(&*archive.read(e).unwrap(), b"m");
        }
    }
    assert_eq!(
        archive.by_name("Bücher[Active]/").unwrap().extra().len(),
        9 + "Bücher[Active]/".len()
    );

    // Backslashes are written as slashes.
    let mut w = ZipWriter::new(Vec::new(), options());
    w.add_file("A\\b.dat", b"data").unwrap();
    let bytes = w.finish().unwrap();
    assert!(
        ZipArchive::new(&bytes)
            .unwrap()
            .by_name("A/b.dat")
            .is_some()
    );

    // Reading: an entry from an MS-DOS host (host byte 0) without the flag and the field
    // decodes in the OEM code page; from a Unix host as UTF-8.
    let mut w = ZipWriter::new(Vec::new(), options());
    w.add_file("x", b"data").unwrap();
    let mut bytes = w.finish().unwrap();
    let n = bytes.len();
    let cd = u32::from_le_bytes(bytes[n - 6..n - 2].try_into().unwrap()) as usize;
    bytes[30] = 0x81;
    bytes[cd + 46] = 0x81;
    assert_eq!(
        ZipArchive::new(&bytes).unwrap().entries()[0].decoded_name(),
        "\u{fffd}"
    );
    bytes[cd + 5] = 0;
    let archive = ZipArchive::new(&bytes).unwrap();
    assert_eq!(archive.entries()[0].decoded_name(), "ü");
    assert_eq!(&*archive.read(&archive.entries()[0]).unwrap(), b"data");
}

#[test]
fn zstd_version_needed() {
    // Measured on the 2707 corpus: version needed 20 for zstd members, as for every file.
    let mut w = ZipWriter::new(Vec::new(), WriterOptions::default());
    w.add_file_with_method("m", b"data", Method::Zstd).unwrap();
    let bytes = w.finish().unwrap();
    let archive = ZipArchive::new(&bytes).unwrap();
    let e = &archive.entries()[0];
    assert_eq!(e.method().map(Method::code), Some(93));
    assert_eq!(e.version_needed(), 20);
    recheck_corpus("zstd_version_needed: version 20", |archive, at| {
        let mut zstd = 0;
        for e in archive.entries() {
            if e.method() == Some(Method::Zstd) {
                zstd += 1;
                assert_eq!(e.version_needed(), 20, "{at} {}", e.name().unwrap());
            }
        }
        zstd
    });
}

/// True for members strictly inside an `OGS.BlobFolder`.
fn inside_ogs_blob_folder(name: &str) -> bool {
    name.find("/OGS.BlobFolder/")
        .is_some_and(|i| !name[i + "/OGS.BlobFolder/".len()..].is_empty())
}

#[test]
fn ogs_members_come_last_through_their_depth() {
    // The geometry cache sits four levels down, so breadth-first writing puts its files after
    // every shallower file of every sub-asset, while its folder entries come with their level.
    let mut b = ArchiveBuilder::new();
    b.add_file("Manifest.dat", b"top").unwrap();
    b.add_file("A/Manifest.dat", b"m").unwrap();
    b.add_file("A/OGS.BlobFolder/OGS/DefaultScene/s.ogs", b"scene")
        .unwrap();
    b.add_file("A/Breps.BlobParts/b.smb", b"brep").unwrap();
    b.add_file("B/Manifest.dat", b"m").unwrap();
    b.add_file("B/Design1/d.dat", b"design").unwrap();
    assert_eq!(
        b.ordered_names(),
        [
            "A/",
            "B/",
            "A/OGS.BlobFolder/",
            "A/Breps.BlobParts/",
            "B/Design1/",
            "A/OGS.BlobFolder/OGS/",
            "A/OGS.BlobFolder/OGS/DefaultScene/",
            "Manifest.dat",
            "A/Manifest.dat",
            "B/Manifest.dat",
            "A/Breps.BlobParts/b.smb",
            "B/Design1/d.dat",
            "A/OGS.BlobFolder/OGS/DefaultScene/s.ogs",
        ]
    );
    recheck_corpus("ogs_member_order: OGS files last", |archive, at| {
        let entries = archive.entries();
        let last_other_file = entries
            .iter()
            .rposition(|e| !e.is_dir() && !inside_ogs_blob_folder(e.name().unwrap()));
        let mut ogs = 0;
        for (i, e) in entries.iter().enumerate() {
            if !e.is_dir() && inside_ogs_blob_folder(e.name().unwrap()) {
                ogs += 1;
                assert!(
                    last_other_file.is_none_or(|last| i > last),
                    "{at} {}: an OGS member does not follow every other file",
                    e.name().unwrap()
                );
            }
        }
        ogs
    });
}

#[test]
fn the_writer_emits_one_frame_per_member() {
    // Fed in 64 KiB pieces to 8 workers, a large member still becomes exactly one frame.
    let plain = noise(300 * 1024);
    let frame = frame_of(&plain);
    assert_eq!(
        zstd::zstd_safe::find_frame_compressed_size(&frame),
        Ok(frame.len())
    );
    assert_eq!(frame[4], 0x04, "checksum, no content size, no dictionary");
    assert_eq!(frame[5], (21 - 10) << 3, "a 2 MiB window");
    let bytes = one_member(
        &frame,
        Method::Zstd,
        crc32fast::hash(&plain),
        plain.len() as u64,
    );
    assert_reads(&bytes, &plain);
}

#[test]
fn only_the_first_zstd_frame_is_read() {
    let one = frame_of(b"one");
    let two = frame_of(b"two");
    let crc = crc32fast::hash(b"onetwo");

    // Two data frames: only the first is decoded, so the member falls short.
    let member = [one.clone(), two.clone()].concat();
    assert_rejected(&one_member(&member, Method::Zstd, crc, 6));
    // A leading skippable frame ends the read with nothing produced.
    let member = [skippable_frame(b"skip"), one.clone()].concat();
    assert_rejected(&one_member(
        &member,
        Method::Zstd,
        crc32fast::hash(b"one"),
        3,
    ));

    // A complete frame followed by a skippable frame, or by bytes that are no frame at all,
    // is accepted: what follows the first frame is never looked at.
    let member = [one.clone(), skippable_frame(b"skip")].concat();
    assert_reads(
        &one_member(&member, Method::Zstd, crc32fast::hash(b"one"), 3),
        b"one",
    );
    let member = [one.clone(), b"not a frame".to_vec()].concat();
    assert_reads(
        &one_member(&member, Method::Zstd, crc32fast::hash(b"one"), 3),
        b"one",
    );
    // Trailing bytes beyond the first 128 KiB piece are never even loaded.
    let member = [one, noise(300 * 1024)].concat();
    assert_reads(
        &one_member(&member, Method::Zstd, crc32fast::hash(b"one"), 3),
        b"one",
    );
    // An empty member holding only a skippable frame produces its zero bytes.
    assert_reads(&one_member(&skippable_frame(b"x"), Method::Zstd, 0, 0), b"");
}

/// An archive with one member `d` whose local header records `local` (CRC-32, compressed size,
/// size), whose central record records `central`, with `flags` in both headers and
/// `following` written right after the stored bytes `raw`.
fn described(
    raw: &[u8],
    method: u16,
    flags: u16,
    local: (u32, u32, u32),
    central: (u32, u32, u32),
    following: &[u8],
) -> Vec<u8> {
    let fixed = |(crc, csize, size): (u32, u32, u32)| {
        [
            &20u16.to_le_bytes()[..],
            &flags.to_le_bytes(),
            &method.to_le_bytes(),
            &0u16.to_le_bytes(),
            &0x21u16.to_le_bytes(),
            &crc.to_le_bytes(),
            &csize.to_le_bytes(),
            &size.to_le_bytes(),
            &1u16.to_le_bytes(),
            &0u16.to_le_bytes(),
        ]
        .concat()
    };
    let mut bytes = b"PK\x03\x04".to_vec();
    bytes.extend_from_slice(&fixed(local));
    bytes.push(b'd');
    bytes.extend_from_slice(raw);
    bytes.extend_from_slice(following);
    let cd_start = bytes.len() as u32;
    bytes.extend_from_slice(b"PK\x01\x02");
    bytes.extend_from_slice(&0x0314u16.to_le_bytes());
    bytes.extend_from_slice(&fixed(central));
    bytes.extend_from_slice(&[0; 6]);
    bytes.extend_from_slice(&0u32.to_le_bytes());
    bytes.extend_from_slice(&0u32.to_le_bytes());
    bytes.push(b'd');
    let cd_size = bytes.len() as u32 - cd_start;
    bytes.extend_from_slice(b"PK\x05\x06\0\0\0\0\x01\0\x01\0");
    bytes.extend_from_slice(&cd_size.to_le_bytes());
    bytes.extend_from_slice(&cd_start.to_le_bytes());
    bytes.extend_from_slice(&0u16.to_le_bytes());
    bytes
}

/// A data descriptor for `fields`, with or without its signature.
fn descriptor((crc, csize, size): (u32, u32, u32), signature: bool) -> Vec<u8> {
    let mut d = if signature {
        b"PK\x07\x08".to_vec()
    } else {
        Vec::new()
    };
    d.extend_from_slice(&crc.to_le_bytes());
    d.extend_from_slice(&csize.to_le_bytes());
    d.extend_from_slice(&size.to_le_bytes());
    d
}

#[test]
fn data_descriptors_are_never_read() {
    let data = b"described member";
    let fields = (crc32fast::hash(data), data.len() as u32, data.len() as u32);
    let bit3 = FLAG_DATA_DESCRIPTOR;
    // With bit 3 the local CRC-32 and sizes are not compared, and whatever follows the data —
    // a matching descriptor with or without its signature, nothing, or garbage — is not read.
    for local in [(0, 0, 0), (7, 9, 9)] {
        for following in [
            descriptor(fields, true),
            descriptor(fields, false),
            Vec::new(),
            descriptor((fields.0 ^ 1, fields.1 + 1, fields.2 + 1), true),
            b"garbage, not a descriptor".to_vec(),
        ] {
            assert_reads(&described(data, 0, bit3, local, fields, &following), data);
        }
    }
    // The CRC-32 is still checked against the central directory.
    let wrong = (fields.0 ^ 1, fields.1, fields.2);
    assert_rejected(&described(
        data,
        0,
        bit3,
        (0, 0, 0),
        wrong,
        &descriptor(wrong, true),
    ));

    // Without bit 3 the local header carries the fields: its CRC-32 and size must match, its
    // compressed size may be 0.
    assert_reads(&described(data, 0, 0, fields, fields, &[]), data);
    assert_reads(
        &described(data, 0, 0, (fields.0, 0, fields.2), fields, &[]),
        data,
    );
    assert_rejected(&described(
        data,
        0,
        0,
        (fields.0 ^ 1, fields.1, fields.2),
        fields,
        &[],
    ));
    assert_rejected(&described(
        data,
        0,
        0,
        (fields.0, fields.1, fields.2 + 1),
        fields,
        &[],
    ));
    assert_rejected(&described(
        data,
        0,
        0,
        (fields.0, fields.1 + 1, fields.2),
        fields,
        &[],
    ));
    // The low four flag bits must agree between the headers.
    let mut bytes = described(data, 0, 0, fields, fields, &[]);
    bytes[6] = 0x02;
    assert_rejected(&bytes);
}

#[test]
fn a_zstd_member_with_bit_3_ignores_what_follows_its_frame() {
    // Whether the frame ends inside the first 128 KiB piece or the stored bytes run past it,
    // nothing after the frame is read: no descriptor is looked for.
    let plain = b"zstd member".repeat(10);
    let frame = frame_of(&plain);
    let crc = crc32fast::hash(&plain);
    let size = plain.len() as u32;
    let bit3 = FLAG_DATA_DESCRIPTOR;
    for stored in [
        [frame.clone(), b"tail".to_vec()].concat(),
        [frame, noise(200 * 1024)].concat(),
    ] {
        let fields = (crc, stored.len() as u32, size);
        for following in [descriptor(fields, true), Vec::new()] {
            assert_reads(
                &described(&stored, 93, bit3, (0, 0, 0), fields, &following),
                &plain,
            );
        }
        assert_reads(&described(&stored, 93, 0, fields, fields, &[]), &plain);
    }
}

#[test]
fn empty_files_are_stored() {
    // An empty file is Stored with no data, CRC 0, version 20 and flags 0, whatever the
    // archive's method.
    for method in [Method::Deflated, Method::Zstd] {
        let mut b = ArchiveBuilder::new();
        b.set_method(method);
        b.add_file("D/empty", b"").unwrap();
        let bytes = b.to_vec(options()).unwrap();
        let archive = ZipArchive::new(&bytes).unwrap();
        let e = archive.by_name("D/empty").unwrap();
        assert_eq!(e.method(), Some(Method::Stored));
        assert_eq!((e.size(), e.compressed_size(), e.crc32()), (0, 0, 0));
        assert_eq!((e.version_needed(), e.flags()), (20, 0));
        assert!(archive.read(e).unwrap().is_empty());
    }
    // A zero-length zstd member holding an empty frame is read as empty.
    assert_reads(&one_member(&frame_of(b""), Method::Zstd, 0, 0), b"");
}

/// `frame` (written with the default options: no content size, the window descriptor at byte
/// 5) with its window descriptor replaced by `window_byte`, optionally declaring `content`
/// as its content size.
fn with_window(frame: &[u8], window_byte: u8, content: Option<u32>) -> Vec<u8> {
    assert_eq!(frame[4], 0x04);
    let mut out = frame[..4].to_vec();
    match content {
        None => out.extend_from_slice(&[0x04, window_byte]),
        Some(size) => {
            out.extend_from_slice(&[0x84, window_byte]);
            out.extend_from_slice(&size.to_le_bytes());
        }
    }
    out.extend_from_slice(&frame[6..]);
    out
}

#[test]
fn zstd_window_limit() {
    // libzstd's default limit: a 2^27-byte window decodes, anything larger is rejected when a
    // window has to be allocated, on every read path.
    assert_eq!(ZSTD_WINDOW_LOG_MAX, 27);
    let plain = vec![b'y'; 1000];
    let frame = frame_of(&plain);
    let member = |frame: &[u8], plain: &[u8]| {
        one_member(
            frame,
            Method::Zstd,
            crc32fast::hash(plain),
            plain.len() as u64,
        )
    };
    let log27 = (27 - 10) << 3;
    let log28 = (28 - 10) << 3;
    assert_reads(&member(&with_window(&frame, log27, None), &plain), &plain);
    assert_rejected(&member(&with_window(&frame, log27 | 1, None), &plain));
    assert_rejected(&member(&with_window(&frame, log28, None), &plain));

    // A frame declaring a content size that fits the 64 KiB output buffer is decoded in a
    // single pass without a window, so its declared window is never checked — on every path,
    // whatever buffer the caller reads into.
    assert_reads(
        &member(&with_window(&frame, log28, Some(1000)), &plain),
        &plain,
    );
    // Above 64 KiB of content the window is allocated and checked.
    let big = vec![b'z'; 70_000];
    let big_frame = frame_of(&big);
    assert_reads(
        &member(&with_window(&big_frame, log27, Some(70_000)), &big),
        &big,
    );
    assert_rejected(&member(&with_window(&big_frame, log28, Some(70_000)), &big));
}

/// Seconds since the Unix epoch of a UTC calendar time, for the timestamp tests.
fn unix(year: i64, month: i64, day: i64, hour: i64, minute: i64, second: i64) -> i64 {
    // Days from 1970-01-01, proleptic Gregorian (the same algorithm in the other direction
    // would test nothing: count days by walking the years instead).
    let leap = |y: i64| (y % 4 == 0 && y % 100 != 0) || y % 400 == 0;
    let mut days = 0;
    let (from, to, sign) = if year >= 1970 {
        (1970, year, 1)
    } else {
        (year, 1970, -1)
    };
    for y in from..to {
        days += sign * if leap(y) { 366 } else { 365 };
    }
    let lengths = [
        31,
        if leap(year) { 29 } else { 28 },
        31,
        30,
        31,
        30,
        31,
        31,
        30,
        31,
        30,
        31,
    ];
    days += lengths[..(month - 1) as usize].iter().sum::<i64>() + day - 1;
    days * 86_400 + hour * 3600 + minute * 60 + second
}

#[test]
fn timestamps_encode_utc_with_truncated_seconds_and_wrapping_years() {
    let t = DosDateTime::from_unix_seconds(unix(2026, 12, 22, 13, 45, 59));
    assert_eq!(
        (
            t.year(),
            t.month(),
            t.day(),
            t.hour(),
            t.minute(),
            t.second()
        ),
        (2026, 12, 22, 13, 45, 58)
    );
    assert_eq!(t.time & 0x1f, 29);
    // Up to and including 1980 the year field is 0; month, day and time are kept.
    let t = DosDateTime::from_unix_seconds(unix(1979, 6, 15, 8, 9, 10));
    assert_eq!((t.date >> 9, t.month(), t.day()), (0, 6, 15));
    assert_eq!((t.hour(), t.minute(), t.second()), (8, 9, 10));
    let t = DosDateTime::from_unix_seconds(unix(1969, 12, 31, 23, 59, 59));
    assert_eq!(
        (t.date >> 9, t.month(), t.day(), t.time & 0x1f),
        (0, 12, 31, 29)
    );
    let t = DosDateTime::from_unix_seconds(unix(1980, 3, 4, 0, 0, 0));
    assert_eq!((t.date >> 9, t.month(), t.day()), (0, 3, 4));
    // After 2107 the year wraps modulo 128, with no error.
    let t = DosDateTime::from_unix_seconds(unix(2107, 12, 31, 23, 59, 59));
    assert_eq!(t, DosDateTime::new(2107, 12, 31, 23, 59, 58).unwrap());
    let t = DosDateTime::from_unix_seconds(unix(2108, 1, 1, 0, 0, 0));
    assert_eq!((t.date >> 9, t.month(), t.day()), (0, 1, 1));
    let t = DosDateTime::from_unix_seconds(unix(2240, 2, 29, 1, 2, 3));
    assert_eq!((t.date >> 9, t.month(), t.day()), (4, 2, 29));
    // Fractions of a second are dropped.
    let at = std::time::UNIX_EPOCH + std::time::Duration::from_millis(1999);
    assert_eq!(DosDateTime::from_system_time(at).time & 0x1f, 0);
    let before = std::time::UNIX_EPOCH - std::time::Duration::from_millis(500);
    let t = DosDateTime::from_system_time(before);
    assert_eq!((t.month(), t.day(), t.time & 0x1f), (12, 31, 29));
}

fn save_time() -> std::time::SystemTime {
    std::time::UNIX_EPOCH
        + std::time::Duration::from_secs(u64::try_from(unix(2026, 12, 22, 13, 45, 59)).unwrap())
}

#[test]
fn every_entry_gets_the_clock_time_and_no_time_extra_field() {
    let options = WriterOptions {
        clock: Clock::Custom(save_time),
        ..WriterOptions::default()
    };
    let mut builder = ArchiveBuilder::new();
    builder.add_folder("Empty/").unwrap();
    builder.add_file("F/a.dat", &[b'a'; 64]).unwrap();
    builder.add_file("b", b"b").unwrap();
    let bytes = builder.to_vec(options).unwrap();
    let archive = ZipArchive::new(&bytes).unwrap();
    let expected = DosDateTime::from_system_time(save_time());
    assert_eq!(archive.len(), 4);
    for e in archive.entries() {
        assert_eq!(e.modified(), expected, "{}", e.name().unwrap());
        assert!(e.extra().is_empty());
        let local = e.local_header_offset() as usize;
        assert_eq!(
            u16::from_le_bytes([bytes[local + 10], bytes[local + 11]]),
            expected.time
        );
        assert_eq!(
            u16::from_le_bytes([bytes[local + 12], bytes[local + 13]]),
            expected.date
        );
        assert_eq!(
            u16::from_le_bytes([bytes[local + 28], bytes[local + 29]]),
            0
        );
    }
}

static TICKS: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);

/// A clock that moves two seconds on every reading.
fn ticking() -> std::time::SystemTime {
    let tick = TICKS.fetch_add(1, std::sync::atomic::Ordering::SeqCst);
    save_time() + std::time::Duration::from_secs(2 * tick)
}

#[test]
fn the_clock_is_read_for_every_entry() {
    let options = WriterOptions {
        clock: Clock::Custom(ticking),
        ..WriterOptions::default()
    };
    let mut w = ZipWriter::new(Vec::new(), options);
    w.add_directory("D/").unwrap();
    w.add_file("D/a", b"aaaaaaaa").unwrap();
    w.add_file("D/b", b"b").unwrap();
    let bytes = w.finish().unwrap();
    let archive = ZipArchive::new(&bytes).unwrap();
    let times: Vec<(u8, u8)> = archive
        .entries()
        .iter()
        .map(|e| (e.modified().minute(), e.modified().second()))
        .collect();
    // 13:45:59 stores 58; each later entry reads a clock two seconds on: 13:46:01, 13:46:03.
    assert_eq!(times, [(45, 58), (46, 0), (46, 2)]);
}

#[test]
fn the_default_clock_is_the_system_clock_in_utc() {
    let before = DosDateTime::from_system_time(std::time::SystemTime::now());
    let mut w = ZipWriter::new(Vec::new(), WriterOptions::default());
    w.add_file("f", b"data data").unwrap();
    let bytes = w.finish().unwrap();
    let after = DosDateTime::from_system_time(std::time::SystemTime::now());
    let written = ZipArchive::new(&bytes).unwrap().entries()[0].modified();
    assert!(
        before <= written && written <= after,
        "{before:?} {written:?} {after:?}"
    );
}
