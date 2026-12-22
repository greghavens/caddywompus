//! Reader and writer behaviour on hand-made archives.

use std::io::{Cursor, Read};

use cw_zip::format::{
    DEFAULT_DIRECTORY_MODE, DEFAULT_FILE_MODE, VERSION_MADE_BY, VERSION_NEEDED_DIRECTORY,
    VERSION_NEEDED_FILE,
};
use cw_zip::{
    ArchiveBuilder, Clock, DosDateTime, Method, SeekArchive, WriterOptions, ZipArchive, ZipError,
    ZipWriter, method_for_size,
};

fn options() -> WriterOptions {
    WriterOptions {
        clock: Clock::Fixed(DosDateTime::new(2020, 7, 9, 14, 7, 41).unwrap()),
        ..WriterOptions::default()
    }
}

fn sample_archive() -> Vec<u8> {
    let mut w = ZipWriter::new(Vec::new(), options());
    w.add_directory("A[Active]/").unwrap();
    w.add_directory("A[Active]/Design1/").unwrap();
    w.add_file("Manifest.dat", &b"manifest ".repeat(40))
        .unwrap();
    w.add_file("Properties.dat", b"\0\0\0\0").unwrap();
    w.add_file("A[Active]/Design1/BulkStream.dat", &[7u8; 1000])
        .unwrap();
    w.finish().unwrap()
}

#[test]
fn empty_archive_is_a_bare_end_record() {
    let bytes = ZipWriter::new(Vec::new(), options()).finish().unwrap();
    assert_eq!(
        bytes,
        [
            0x50, 0x4b, 5, 6, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        ]
    );
    let archive = ZipArchive::new(&bytes).unwrap();
    assert!(archive.is_empty());
}

#[test]
fn header_fields_match_fusion() {
    let bytes = sample_archive();
    let archive = ZipArchive::new(&bytes).unwrap();
    let Clock::Fixed(modified) = options().clock else {
        unreachable!()
    };
    assert_eq!(archive.len(), 5);
    for e in archive.entries() {
        assert_eq!(e.version_made_by(), VERSION_MADE_BY);
        assert_eq!(e.host_system(), 3);
        assert_eq!(e.flags(), 0);
        assert_eq!(e.modified(), modified);
        assert!(e.extra().is_empty() && e.comment().is_empty());
        assert_eq!(e.internal_attributes(), 0);
        if e.is_dir() {
            assert_eq!(e.version_needed(), VERSION_NEEDED_DIRECTORY);
            assert_eq!(e.method(), Some(Method::Stored));
            assert_eq!(e.unix_mode(), Some(DEFAULT_DIRECTORY_MODE));
            assert_eq!(
                e.external_attributes(),
                (DEFAULT_DIRECTORY_MODE << 16) | 0x10
            );
        } else {
            assert_eq!(e.version_needed(), VERSION_NEEDED_FILE);
            assert_eq!(e.unix_mode(), Some(DEFAULT_FILE_MODE));
            assert_eq!(e.external_attributes(), DEFAULT_FILE_MODE << 16);
            assert_eq!(e.method(), Some(method_for_size(e.size())));
        }
    }
    let props = archive.by_name("Properties.dat").unwrap();
    assert_eq!(props.method(), Some(Method::Stored));
    assert_eq!(props.version_needed(), VERSION_NEEDED_FILE);
    // Stored data is borrowed from the archive.
    assert!(matches!(
        archive.read(props).unwrap(),
        std::borrow::Cow::Borrowed(b"\0\0\0\0")
    ));
    // Local headers are contiguous: the second entry follows the first name directly.
    assert_eq!(archive.entries()[1].local_header_offset(), 30 + 10);
    // Odd seconds are rounded down.
    assert_eq!(modified.second(), 40);
}

#[test]
fn modes_come_from_options_and_flags_are_always_0() {
    let opts = WriterOptions {
        directory_mode: 0o040_755,
        file_mode: 0o100_644,
        ..options()
    };
    let mut w = ZipWriter::new(Vec::new(), opts);
    w.add_directory("F/").unwrap();
    w.add_file("F/x", b"123456").unwrap();
    let bytes = w.finish().unwrap();
    let archive = ZipArchive::new(&bytes).unwrap();
    let [dir, file] = archive.entries() else {
        panic!("two entries expected")
    };
    assert_eq!((dir.flags(), file.flags()), (0, 0));
    assert_eq!(dir.unix_mode(), Some(0o040_755));
    assert_eq!(file.unix_mode(), Some(0o100_644));
    assert_eq!(&bytes[6..8], &[0, 0]);
}

#[test]
fn stored_deflate_selection() {
    assert_eq!(method_for_size(0), Method::Stored);
    assert_eq!(method_for_size(2), Method::Stored);
    assert_eq!(method_for_size(4), Method::Stored);
    assert_eq!(method_for_size(6), Method::Deflated);
    assert_eq!(method_for_size(1 << 30), Method::Deflated);
}

#[test]
fn readers_agree_and_stream() {
    let bytes = sample_archive();
    let archive = ZipArchive::new(&bytes).unwrap();
    let mut seek = SeekArchive::new(Cursor::new(&bytes)).unwrap();
    assert_eq!(seek.len(), archive.len());
    for (i, e) in archive.entries().iter().enumerate() {
        assert_eq!(seek.entry(i), *e);
        let whole = archive.read(e).unwrap();
        let mut streamed = Vec::new();
        let mut reader = archive.reader(e).unwrap();
        let mut buf = [0u8; 7];
        loop {
            let n = reader.read(&mut buf).unwrap();
            if n == 0 {
                break;
            }
            streamed.extend_from_slice(&buf[..n]);
        }
        assert_eq!(streamed, *whole);
        let mut from_seek = Vec::new();
        seek.read_into(i, &mut from_seek).unwrap();
        assert_eq!(from_seek, *whole);
    }
    assert_eq!(seek.index_of("Properties.dat"), Some(3));
    assert_eq!(seek.index_of("missing"), None);
}

#[test]
fn raw_copy_reproduces_the_archive() {
    let bytes = sample_archive();
    let archive = ZipArchive::new(&bytes).unwrap();
    let mut w = ZipWriter::new(Vec::new(), options());
    for e in archive.entries() {
        let name = e.name().unwrap();
        if e.is_dir() {
            w.add_directory(name).unwrap();
        } else {
            let raw = archive.raw_data(e).unwrap();
            w.add_raw_file(name, e.method().unwrap(), e.crc32(), e.size(), raw)
                .unwrap();
        }
    }
    assert_eq!(w.finish().unwrap(), bytes);
}

#[test]
fn corrupt_data_is_detected() {
    let bytes = sample_archive();
    let archive = ZipArchive::new(&bytes).unwrap();
    let props = *archive.by_name("Properties.dat").unwrap();
    let bulk = *archive.by_name("A[Active]/Design1/BulkStream.dat").unwrap();

    // Flip a stored byte: CRC mismatch, both whole and streamed.
    let mut bad = bytes.clone();
    bad[props.local_header_offset() as usize + 30 + 14] ^= 1;
    let archive = ZipArchive::new(&bad).unwrap();
    let e = archive.by_name("Properties.dat").unwrap();
    assert!(matches!(archive.read(e), Err(ZipError::CrcMismatch { .. })));
    let mut sink = Vec::new();
    let err = archive
        .reader(e)
        .unwrap()
        .read_to_end(&mut sink)
        .unwrap_err();
    assert!(matches!(ZipError::from(err), ZipError::CrcMismatch { .. }));
    let mut seek = SeekArchive::new(Cursor::new(&bad)).unwrap();
    let mut out = Vec::new();
    assert!(matches!(
        seek.read_into(3, &mut out),
        Err(ZipError::CrcMismatch { .. })
    ));
    assert!(out.is_empty());

    // Damage a deflated member.
    let mut bad = bytes.clone();
    let at = bulk.local_header_offset() as usize + 30 + 32;
    bad[at..at + 4].copy_from_slice(&[0xff; 4]);
    let archive = ZipArchive::new(&bad).unwrap();
    let e = archive.by_name("A[Active]/Design1/BulkStream.dat").unwrap();
    assert!(archive.read(e).is_err());
    assert!(archive.reader(e).unwrap().read_to_end(&mut sink).is_err());

    // Break a local header signature.
    let mut bad = bytes.clone();
    bad[bulk.local_header_offset() as usize] = b'X';
    let archive = ZipArchive::new(&bad).unwrap();
    let e = archive.by_name("A[Active]/Design1/BulkStream.dat").unwrap();
    assert!(matches!(
        archive.raw_data(e),
        Err(ZipError::BadSignature { .. })
    ));
}

#[test]
fn malformed_archives_are_rejected() {
    assert!(matches!(ZipArchive::new(b""), Err(ZipError::NotZip)));
    assert!(matches!(
        ZipArchive::new(b"not a zip archive at all, just text"),
        Err(ZipError::NotZip)
    ));
    let bytes = sample_archive();
    // Cut off the end record.
    assert!(ZipArchive::new(&bytes[..bytes.len() - 1]).is_err());
    // Central directory offset pointing past the end record. 0xFFFFFFFF makes the reader look
    // for a ZIP64 locator; without one the 32-bit value stands and does not fit.
    let mut bad = bytes.clone();
    let n = bad.len();
    bad[n - 6..n - 2].copy_from_slice(&u32::MAX.to_le_bytes());
    assert!(matches!(ZipArchive::new(&bad), Err(ZipError::Truncated(_))));
    // An offset lower than the directory's position: the difference is taken for bytes
    // prepended to the archive, so the directory is still found, but every local header is
    // looked for that far from where it is.
    let mut bad = bytes.clone();
    bad[n - 6..n - 2].copy_from_slice(&1u32.to_le_bytes());
    let archive = ZipArchive::new(&bad).unwrap();
    assert_eq!(archive.len(), 5);
    assert!(
        archive
            .entries()
            .iter()
            .all(|e| archive.raw_data(e).is_err())
    );
    // A smaller entry count than the directory holds: only that many records are read, and the
    // rest of the directory is ignored.
    let mut bad = bytes.clone();
    bad[n - 12..n - 10].copy_from_slice(&4u16.to_le_bytes());
    bad[n - 14..n - 12].copy_from_slice(&4u16.to_le_bytes());
    assert_eq!(ZipArchive::new(&bad).unwrap().len(), 4);
    assert_eq!(SeekArchive::new(Cursor::new(&bad)).unwrap().len(), 4);
    // A larger one runs the records into the end record and past the end of the data.
    let mut bad = bytes.clone();
    bad[n - 12..n - 10].copy_from_slice(&6u16.to_le_bytes());
    assert!(matches!(
        ZipArchive::new(&bad),
        Err(ZipError::BadSignature { .. } | ZipError::Truncated(_))
    ));
    assert!(SeekArchive::new(Cursor::new(&bad)).is_err());
}

#[test]
fn archive_comment_and_foreign_entries_are_read() {
    // A comment after the end record, an unknown method, an encrypted entry and a data
    // descriptor flag: the archive opens, and each entry fails or succeeds on its own.
    // The data descriptor is never read.
    let mut w = ZipWriter::new(Vec::new(), options());
    w.add_file("plain", b"hello world").unwrap();
    w.add_file("odd", b"hello world").unwrap();
    w.add_file("secret", b"hello world").unwrap();
    w.add_file("described", b"hello world").unwrap();
    let mut bytes = w.finish().unwrap();
    let n = bytes.len();
    bytes[n - 2..].copy_from_slice(&5u16.to_le_bytes());
    bytes.extend_from_slice(b"note!");

    let archive = ZipArchive::new(&bytes).unwrap();
    let offsets: Vec<usize> = archive
        .entries()
        .iter()
        .map(|e| e.local_header_offset() as usize)
        .collect();
    let cd: Vec<usize> = {
        let start = n
            - 22
            - (archive
                .entries()
                .iter()
                .map(|e| 46 + e.name_bytes().len())
                .sum::<usize>());
        let mut at = start;
        archive
            .entries()
            .iter()
            .map(|e| {
                let here = at;
                at += 46 + e.name_bytes().len();
                here
            })
            .collect()
    };
    bytes[cd[1] + 10] = 14; // method 14 (LZMA) in the central directory
    bytes[offsets[1] + 8] = 14;
    bytes[cd[2] + 8] |= 1; // encrypted, in both headers
    bytes[offsets[2] + 6] |= 1;
    bytes[cd[3] + 8] |= 8; // data descriptor announced in both headers, but not written
    bytes[offsets[3] + 6] |= 8;

    let archive = ZipArchive::new(&bytes).unwrap();
    assert_eq!(archive.comment(), b"note!");
    let [plain, odd, secret, described] = archive.entries() else {
        panic!("four entries expected")
    };
    assert_eq!(&*archive.read(plain).unwrap(), b"hello world");
    assert_eq!(odd.method(), None);
    assert_eq!(odd.method_code(), 14);
    assert!(matches!(
        archive.read(odd),
        Err(ZipError::UnsupportedMethod(14))
    ));
    assert!(secret.is_encrypted());
    assert!(matches!(archive.read(secret), Err(ZipError::Encrypted)));
    assert!(described.has_data_descriptor());
    assert_eq!(&*archive.read(described).unwrap(), b"hello world");
    assert_eq!(
        SeekArchive::new(Cursor::new(&bytes)).unwrap().len(),
        archive.len()
    );
}

#[test]
fn writer_checks_names() {
    let mut w = ZipWriter::new(Vec::new(), options());
    for bad in ["", "/abs", "a//b", "./a", "a/../b", "dir/", "a\\\\b"] {
        assert!(
            matches!(w.add_file(bad, b"x"), Err(ZipError::InvalidName(_))),
            "{bad:?}"
        );
    }
    for bad in ["dir", "/", "a//", "../"] {
        assert!(
            matches!(w.add_directory(bad), Err(ZipError::InvalidName(_))),
            "{bad:?}"
        );
    }
    assert!(w.is_empty());
    w.add_directory("dir/").unwrap();
    w.add_file("dir/file.dat", b"").unwrap();
    // A backslash is written as a slash.
    w.add_file("dir\\other.dat", b"").unwrap();
    assert_eq!(w.len(), 3);
    assert!(w.bytes_written() > 0);
    let bytes = w.finish().unwrap();
    assert!(
        ZipArchive::new(&bytes)
            .unwrap()
            .by_name("dir/other.dat")
            .is_some()
    );
}

#[test]
fn dos_date_time() {
    let t = DosDateTime::new(2020, 7, 9, 14, 7, 40).unwrap();
    assert_eq!((t.year(), t.month(), t.day()), (2020, 7, 9));
    assert_eq!((t.hour(), t.minute(), t.second()), (14, 7, 40));
    assert_eq!(DosDateTime::from_raw(t.date, t.time), t);
    let epoch = DosDateTime::default();
    assert_eq!((epoch.year(), epoch.month(), epoch.day()), (1980, 1, 1));
    assert!(DosDateTime::new(2024, 2, 29, 0, 0, 0).is_ok());
    assert!(DosDateTime::new(2023, 2, 29, 0, 0, 0).is_err());
    assert!(DosDateTime::new(2100, 2, 29, 0, 0, 0).is_err());
    assert!(DosDateTime::new(2000, 2, 29, 0, 0, 0).is_ok());
    assert!(DosDateTime::new(1979, 12, 31, 0, 0, 0).is_err());
    assert!(DosDateTime::new(2108, 1, 1, 0, 0, 0).is_err());
    assert!(DosDateTime::new(2020, 4, 31, 0, 0, 0).is_err());
    assert!(DosDateTime::new(2020, 1, 1, 24, 0, 0).is_err());
    assert!(DosDateTime::new(2107, 12, 31, 23, 59, 59).is_ok());
}

#[test]
fn builder_orders_members_and_adds_parent_folders() {
    let mut b = ArchiveBuilder::new();
    b.add_file("B/Design1/MetaStream.dat", b"meta").unwrap();
    b.add_file("A[Active]/Previews/small.png", b"png").unwrap();
    b.add_file("ComponentReferenceData.json", b"{}").unwrap();
    b.add_file("B/Manifest.dat", b"m").unwrap();
    b.add_file("Properties.dat", b"\0\0\0\0").unwrap();
    b.add_folder("A[Active]/Images.BlobParts/").unwrap();
    b.add_file("A[Active]/Manifest.dat", b"m").unwrap();
    b.add_file("Manifest.dat", b"top").unwrap();
    b.add_folder("B/").unwrap(); // already present: no duplicate
    // Created again: the data is replaced and the member keeps its place.
    b.add_file("Manifest.dat", b"again").unwrap();
    assert_eq!(
        b.ordered_names(),
        [
            "B/",
            "A[Active]/",
            "B/Design1/",
            "A[Active]/Previews/",
            "A[Active]/Images.BlobParts/",
            "ComponentReferenceData.json",
            "Properties.dat",
            "Manifest.dat",
            "B/Manifest.dat",
            "A[Active]/Manifest.dat",
            "B/Design1/MetaStream.dat",
            "A[Active]/Previews/small.png",
        ]
    );
    let bytes = b.to_vec(options()).unwrap();
    let archive = ZipArchive::new(&bytes).unwrap();
    let names: Vec<&str> = archive
        .entries()
        .iter()
        .map(|e| e.name().unwrap())
        .collect();
    assert_eq!(names, b.ordered_names());
    assert_eq!(
        &*archive
            .read(archive.by_name("Manifest.dat").unwrap())
            .unwrap(),
        b"again"
    );
}
