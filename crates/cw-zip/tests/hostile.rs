//! Malformed and hostile archives, the writer's limits, and a new archive checked field by field
//! against bytes written out by hand.

use std::io::{Cursor, Read};

use cw_zip::format::FLAG_DATA_DESCRIPTOR;
use cw_zip::{
    ArchiveBuilder, Clock, Deflater, DosDateTime, Inflater, Method, SeekArchive, WriterOptions,
    ZipArchive, ZipError, ZipWriter, ZstdDeflater,
};

fn options() -> WriterOptions {
    WriterOptions {
        clock: Clock::Fixed(DosDateTime::new(2026, 12, 20, 18, 30, 0).unwrap()),
        ..WriterOptions::default()
    }
}

/// One entry: name, version needed, method, CRC-32, compressed size, size, external
/// attributes, stored data.
type Fields<'a> = (&'a [u8], u16, u16, u32, u32, u32, u32, &'a [u8]);

fn le16(v: u16) -> [u8; 2] {
    v.to_le_bytes()
}

fn le32(v: u32) -> [u8; 4] {
    v.to_le_bytes()
}

/// Offset of the central directory, read from the end record (no archive comment).
fn cd_offset(bytes: &[u8]) -> usize {
    let n = bytes.len();
    u32::from_le_bytes(bytes[n - 6..n - 2].try_into().unwrap()) as usize
}

/// An archive with one Deflated member `m` holding `data`.
fn one_deflated(data: &[u8]) -> Vec<u8> {
    let mut w = ZipWriter::new(Vec::new(), options());
    w.add_file("m", data).unwrap();
    w.finish().unwrap()
}

fn read_both(bytes: &[u8]) -> (Result<Vec<u8>, ZipError>, Result<Vec<u8>, ZipError>) {
    let archive = ZipArchive::new(bytes).unwrap();
    let in_memory = archive.read(&archive.entries()[0]).map(|d| d.to_vec());
    let mut seek = SeekArchive::new(Cursor::new(bytes)).unwrap();
    let mut out = Vec::new();
    let seeked = seek.read_into(0, &mut out).map(|()| out);
    (in_memory, seeked)
}

#[test]
fn new_archive_matches_hand_written_bytes() {
    // The deflated bytes of "Properties" are stock zlib's (see tests/zlib.rs).
    let deflated = [
        0x0b, 0x28, 0xca, 0x2f, 0x48, 0x2d, 0x2a, 0xc9, 0x4c, 0x2d, 0x06, 0x00,
    ];
    let (date, time) = (0x5d94, 0x93c0); // 2026-12-20 18:30:00
    let mut b = ArchiveBuilder::new();
    b.add_file("D[Active]/a", b"Properties").unwrap();
    b.add_file("Manifest.dat", b"ab").unwrap();
    let ours = b.to_vec(options()).unwrap();

    let members: [Fields<'_>; 3] = [
        (b"D[Active]/", 10, 0, 0, 0, 0, (0o040_775 << 16) | 0x10, b""),
        (
            b"Manifest.dat",
            20,
            0,
            0x9e83_486d,
            2,
            2,
            0o100_664 << 16,
            b"ab",
        ),
        (
            b"D[Active]/a",
            20,
            8,
            0xc89e_3217,
            12,
            10,
            0o100_664 << 16,
            &deflated,
        ),
    ];
    let mut expected = Vec::new();
    let mut central = Vec::new();
    for (name, needed, method, crc, csize, size, external, data) in members {
        let offset = expected.len() as u32;
        let common = [
            &le16(needed)[..],
            &le16(0), // flags
            &le16(method),
            &le16(time),
            &le16(date),
            &le32(crc),
            &le32(csize),
            &le32(size),
            &le16(name.len() as u16),
            &le16(0), // extra length
        ]
        .concat();
        expected.extend_from_slice(b"PK\x03\x04");
        expected.extend_from_slice(&common);
        expected.extend_from_slice(name);
        expected.extend_from_slice(data);
        central.extend_from_slice(b"PK\x01\x02");
        central.extend_from_slice(&le16(0x0300 | 46)); // Unix, 4.6
        central.extend_from_slice(&common);
        central.extend_from_slice(&le16(0)); // comment length
        central.extend_from_slice(&le16(0)); // disk
        central.extend_from_slice(&le16(0)); // internal attributes
        central.extend_from_slice(&le32(external));
        central.extend_from_slice(&le32(offset));
        central.extend_from_slice(name);
    }
    let cd_start = expected.len() as u32;
    expected.extend_from_slice(&central);
    expected.extend_from_slice(b"PK\x05\x06");
    expected.extend_from_slice(&[0, 0, 0, 0]);
    expected.extend_from_slice(&le16(3));
    expected.extend_from_slice(&le16(3));
    expected.extend_from_slice(&le32(central.len() as u32));
    expected.extend_from_slice(&le32(cd_start));
    expected.extend_from_slice(&le16(0));
    assert_eq!(ours, expected);
}

#[test]
fn recorded_size_does_not_drive_allocation() {
    let mut bytes = one_deflated(&[b'x'; 100]);
    let cd = cd_offset(&bytes);
    bytes[cd + 24..cd + 28].copy_from_slice(&le32(0xffff_fff0)); // central uncompressed size
    bytes[22..26].copy_from_slice(&le32(0xffff_fff0)); // and the local one, which must agree
    let archive = ZipArchive::new(&bytes).unwrap();
    let e = &archive.entries()[0];
    let mut out = Vec::new();
    let err = archive
        .read_into(e, &mut Inflater::new(), &mut out)
        .unwrap_err();
    assert!(matches!(err, ZipError::SizeMismatch { actual: 100, .. }));
    assert!(out.capacity() < 1 << 20, "reserved {}", out.capacity());

    let mut seek = SeekArchive::new(Cursor::new(&bytes)).unwrap();
    let mut out = Vec::new();
    assert!(matches!(
        seek.read_into(0, &mut out),
        Err(ZipError::SizeMismatch { .. })
    ));
    assert!(out.capacity() < 1 << 20, "reserved {}", out.capacity());

    let mut inflated = Vec::new();
    assert!(
        Inflater::new()
            .inflate_into(&[0x03, 0x00], usize::MAX, &mut inflated)
            .is_err()
    );
    assert!(inflated.capacity() < 1 << 20);
}

#[test]
fn data_after_the_deflate_stream_is_ignored() {
    let data = b"some text that deflates".repeat(4);
    let mut packed = Vec::new();
    Deflater::new().compress_into(&data, &mut packed).unwrap();
    packed.extend_from_slice(b"junk");
    let mut w = ZipWriter::new(Vec::new(), options());
    w.add_raw_file(
        "m",
        Method::Deflated,
        crc32(&data),
        data.len() as u64,
        &packed,
    )
    .unwrap();
    let bytes = w.finish().unwrap();
    let (in_memory, seeked) = read_both(&bytes);
    assert_eq!(in_memory.unwrap(), data);
    assert_eq!(seeked.unwrap(), data);

    let archive = ZipArchive::new(&bytes).unwrap();
    let mut streamed = Vec::new();
    archive
        .reader(&archive.entries()[0])
        .unwrap()
        .read_to_end(&mut streamed)
        .unwrap();
    assert_eq!(streamed, data);
}

fn crc32(data: &[u8]) -> u32 {
    // Recover the CRC the writer computes, without depending on a CRC crate here.
    let mut w = ZipWriter::new(Vec::new(), options());
    w.add_file("x", data).unwrap();
    let bytes = w.finish().unwrap();
    ZipArchive::new(&bytes).unwrap().entries()[0].crc32()
}

#[test]
fn member_data_is_read_up_to_the_end_of_its_stream() {
    // A compressed size reaching into the central directory: the stream ends before it, and
    // nothing compares the data's end with the directory.
    let mut bytes = one_deflated(&[b'y'; 50]);
    let cd = cd_offset(&bytes);
    let csize = u32::from_le_bytes(bytes[cd + 20..cd + 24].try_into().unwrap());
    bytes[cd + 20..cd + 24].copy_from_slice(&le32(csize + 8));
    bytes[18..22].copy_from_slice(&le32(csize + 8));
    let (in_memory, seeked) = read_both(&bytes);
    assert_eq!(in_memory.unwrap(), [b'y'; 50]);
    assert_eq!(seeked.unwrap(), [b'y'; 50]);
    // One running 1 MiB past the end of the file: the first piece read is 128 KiB, which runs
    // past the end of this small file, so it cannot be read.
    bytes[cd + 20..cd + 24].copy_from_slice(&le32(csize + (1 << 20)));
    bytes[18..22].copy_from_slice(&le32(csize + (1 << 20)));
    let (in_memory, seeked) = read_both(&bytes);
    assert!(matches!(in_memory, Err(ZipError::Truncated(_))));
    assert!(matches!(seeked, Err(ZipError::Truncated(_))));
}

#[test]
fn local_header_must_agree_with_the_central_directory() {
    let good = one_deflated(b"payload payload payload");
    // Another name of the same length: the local name is never compared.
    let mut bytes = good.clone();
    bytes[30] = b'n';
    let (in_memory, seeked) = read_both(&bytes);
    assert_eq!(in_memory.unwrap(), b"payload payload payload");
    assert_eq!(seeked.unwrap(), b"payload payload payload");
    // A name of another length moves the data, which then fails to decode.
    let mut bytes = good.clone();
    bytes[26] = 2;
    let (in_memory, seeked) = read_both(&bytes);
    assert!(in_memory.is_err() && seeked.is_err());
    // Another method.
    let mut bytes = good.clone();
    bytes[8] = 0;
    let (in_memory, seeked) = read_both(&bytes);
    assert!(matches!(in_memory, Err(ZipError::Inconsistent(_))));
    assert!(matches!(seeked, Err(ZipError::Inconsistent(_))));
    // Another flag among bits 0 to 3, here bit 1 (a deflate option).
    let mut bytes = good.clone();
    bytes[6] |= 2;
    let (in_memory, seeked) = read_both(&bytes);
    assert!(matches!(in_memory, Err(ZipError::Inconsistent(_))));
    assert!(matches!(seeked, Err(ZipError::Inconsistent(_))));
    // A flag above bit 3 is not compared.
    let mut bytes = good;
    bytes[7] |= 0x08;
    let (in_memory, seeked) = read_both(&bytes);
    assert!(in_memory.is_ok() && seeked.is_ok());
}

#[test]
fn entry_count_and_directory_size_must_agree_on_emptiness() {
    let bytes = one_deflated(b"payload payload payload");
    let n = bytes.len();
    // No entries but a non-empty directory.
    let mut bad = bytes.clone();
    bad[n - 14..n - 12].copy_from_slice(&le16(0));
    bad[n - 12..n - 10].copy_from_slice(&le16(0));
    assert!(matches!(ZipArchive::new(&bad), Err(ZipError::Corrupt(_))));
    assert!(matches!(
        SeekArchive::new(Cursor::new(&bad)),
        Err(ZipError::Corrupt(_))
    ));
    // Many entries, too few bytes for their fixed parts.
    let mut bad = bytes;
    bad[n - 14..n - 12].copy_from_slice(&le16(1000));
    bad[n - 12..n - 10].copy_from_slice(&le16(1000));
    assert!(matches!(ZipArchive::new(&bad), Err(ZipError::Truncated(_))));
    assert!(matches!(
        SeekArchive::new(Cursor::new(&bad)),
        Err(ZipError::Truncated(_))
    ));
}

#[test]
fn a_real_data_descriptor_is_read_through_the_central_directory() {
    let data = b"described";
    let crc = crc32(data);
    let size = data.len() as u32;
    let flags = FLAG_DATA_DESCRIPTOR;
    let common = |crc: u32, size: u32| {
        [
            &le16(20)[..],
            &le16(flags),
            &le16(0),
            &le16(0),
            &le16(0x21),
            &le32(crc),
            &le32(size),
            &le32(size),
            &le16(1),
            &le16(0),
        ]
        .concat()
    };
    let mut bytes = Vec::new();
    bytes.extend_from_slice(b"PK\x03\x04");
    bytes.extend_from_slice(&common(0, 0)); // sizes and CRC deferred to the descriptor
    bytes.push(b'd');
    bytes.extend_from_slice(data);
    bytes.extend_from_slice(b"PK\x07\x08");
    bytes.extend_from_slice(&le32(crc));
    bytes.extend_from_slice(&le32(size));
    bytes.extend_from_slice(&le32(size));
    let cd_start = bytes.len() as u32;
    bytes.extend_from_slice(b"PK\x01\x02");
    bytes.extend_from_slice(&le16(0x0314));
    bytes.extend_from_slice(&common(crc, size));
    bytes.extend_from_slice(&[0; 6]); // comment length, disk, internal attributes
    bytes.extend_from_slice(&le32(0));
    bytes.extend_from_slice(&le32(0));
    bytes.push(b'd');
    let cd_size = bytes.len() as u32 - cd_start;
    bytes.extend_from_slice(b"PK\x05\x06\0\0\0\0");
    bytes.extend_from_slice(&le16(1));
    bytes.extend_from_slice(&le16(1));
    bytes.extend_from_slice(&le32(cd_size));
    bytes.extend_from_slice(&le32(cd_start));
    bytes.extend_from_slice(&le16(0));

    let (in_memory, seeked) = read_both(&bytes);
    assert_eq!(in_memory.unwrap(), data);
    assert_eq!(seeked.unwrap(), data);
    let archive = ZipArchive::new(&bytes).unwrap();
    assert!(archive.entries()[0].has_data_descriptor());
}

#[test]
fn a_zstd_member_with_a_data_descriptor_is_read_through_the_central_directory() {
    let data = b"zstd-described member".repeat(3);
    let mut frame = Vec::new();
    ZstdDeflater::default()
        .compress_into(&data, &mut frame)
        .unwrap();
    let crc = crc32(&data);
    let size = data.len() as u32;
    let csize = frame.len() as u32;
    // Version 20 (zstd needs it), method 93, sizes and CRC deferred to the descriptor.
    let common = |crc: u32, csize: u32, size: u32| {
        [
            &le16(20)[..],
            &le16(FLAG_DATA_DESCRIPTOR),
            &le16(93),
            &le16(0x93c0),
            &le16(0x5d94),
            &le32(crc),
            &le32(csize),
            &le32(size),
            &le16(1),
            &le16(0),
        ]
        .concat()
    };
    let mut bytes = Vec::new();
    bytes.extend_from_slice(b"PK\x03\x04");
    bytes.extend_from_slice(&common(0, 0, 0));
    bytes.push(b'm');
    bytes.extend_from_slice(&frame);
    bytes.extend_from_slice(b"PK\x07\x08");
    bytes.extend_from_slice(&le32(crc));
    bytes.extend_from_slice(&le32(csize));
    bytes.extend_from_slice(&le32(size));
    let cd_start = bytes.len() as u32;
    bytes.extend_from_slice(b"PK\x01\x02");
    bytes.extend_from_slice(&le16(0x0314));
    bytes.extend_from_slice(&common(crc, csize, size));
    bytes.extend_from_slice(&[0; 6]);
    bytes.extend_from_slice(&le32(0));
    bytes.extend_from_slice(&le32(0));
    bytes.push(b'm');
    let cd_size = bytes.len() as u32 - cd_start;
    bytes.extend_from_slice(b"PK\x05\x06\0\0\0\0");
    bytes.extend_from_slice(&le16(1));
    bytes.extend_from_slice(&le16(1));
    bytes.extend_from_slice(&le32(cd_size));
    bytes.extend_from_slice(&le32(cd_start));
    bytes.extend_from_slice(&le16(0));

    let (in_memory, seeked) = read_both(&bytes);
    assert_eq!(in_memory.unwrap(), data);
    assert_eq!(seeked.unwrap(), data);
    let archive = ZipArchive::new(&bytes).unwrap();
    let entry = &archive.entries()[0];
    assert!(entry.has_data_descriptor());
    assert_eq!(entry.method(), Some(Method::Zstd));
}

#[test]
fn writer_upgrades_the_end_records_to_zip64_at_65535_entries() {
    let mut w = ZipWriter::new(Vec::new(), options());
    for i in 0..65_534 {
        w.add_directory(&format!("{i}/")).unwrap();
    }
    w.add_file("last", b"zip64").unwrap();
    assert_eq!(w.len(), 65_535);
    let bytes = w.finish().unwrap();

    // A 56-byte ZIP64 end record, then a 20-byte locator, then the 22-byte end record.
    let n = bytes.len();
    let end64 = &bytes[n - 98..n - 42];
    let locator = &bytes[n - 42..n - 22];
    let end = &bytes[n - 22..];
    let u64v = |b: &[u8], from: usize| u64::from_le_bytes(b[from..from + 8].try_into().unwrap());
    let u32v = |b: &[u8], from: usize| u32::from_le_bytes(b[from..from + 4].try_into().unwrap());
    let u16v = |b: &[u8], from: usize| u16::from_le_bytes(b[from..from + 2].try_into().unwrap());
    assert_eq!(u32v(end64, 0), 0x0606_4b50);
    assert_eq!(u64v(end64, 4), 44);
    assert_eq!(u32v(end64, 12), 0x002d_002d);
    assert_eq!(u32v(end64, 16), 0); // this disk
    assert_eq!(u32v(end64, 20), 0); // central directory start disk
    assert_eq!(u64v(end64, 24), 65_535);
    assert_eq!(u64v(end64, 32), 65_535);
    let cd_size = u64v(end64, 40);
    let cd_offset = u64v(end64, 48);
    assert_eq!(cd_offset + cd_size, (n - 98) as u64);
    assert_eq!(u32v(locator, 0), 0x0706_4b50);
    assert_eq!(u32v(locator, 4), 0); // disk the ZIP64 record is on
    assert_eq!(u64v(locator, 8), (n - 98) as u64);
    assert_eq!(u32v(locator, 16), 1); // one disk
    assert_eq!(u32v(end, 0), 0x0605_4b50);
    assert_eq!(u16v(end, 4), 0); // this disk
    assert_eq!(u16v(end, 6), 0); // central directory start disk
    assert_eq!(u16v(end, 8), 0xffff); // entry counts clamped to their maximum
    assert_eq!(u16v(end, 10), 0xffff);
    assert_eq!(u32v(end, 12), cd_size as u32);
    assert_eq!(u32v(end, 16), cd_offset as u32);
    assert_eq!(u16v(end, 20), 0); // comment length

    let archive = ZipArchive::new(&bytes).unwrap();
    assert_eq!(archive.len(), 65_535);
    let entry = archive.by_name("last").unwrap();
    assert_eq!(archive.read(entry).unwrap().as_ref(), b"zip64");
}

#[test]
fn writer_keeps_the_classic_end_record_below_65535_entries() {
    let mut w = ZipWriter::new(Vec::new(), options());
    for i in 0..65_534 {
        w.add_directory(&format!("{i}/")).unwrap();
    }
    let bytes = w.finish().unwrap();
    let n = bytes.len();
    let end = &bytes[n - 22..];
    let u16v = |from: usize| u16::from_le_bytes(end[from..from + 2].try_into().unwrap());
    assert_eq!(
        u32::from_le_bytes(end[0..4].try_into().unwrap()),
        0x0605_4b50
    );
    assert_eq!(u16v(8), 65_534);
    assert_eq!(u16v(10), 65_534);
    // No ZIP64 end record or locator before the end record: the 20 bytes before it are the
    // last central directory record's tail, not a locator signature.
    assert_ne!(
        u32::from_le_bytes(bytes[n - 42..n - 38].try_into().unwrap()),
        0x0706_4b50
    );
    let archive = ZipArchive::new(&bytes).unwrap();
    assert_eq!(archive.len(), 65_534);
}

#[test]
fn lookups_find_the_first_of_duplicate_names() {
    let mut w = ZipWriter::new(Vec::new(), options());
    w.add_file("a", b"first").unwrap();
    w.add_file("b", b"other").unwrap();
    w.add_file("a", b"second").unwrap();
    let bytes = w.finish().unwrap();
    let archive = ZipArchive::new(&bytes).unwrap();
    assert_eq!(
        &*archive.read(archive.by_name("a").unwrap()).unwrap(),
        b"first"
    );
    assert!(archive.by_name("c").is_none());
    let seek = SeekArchive::new(Cursor::new(&bytes)).unwrap();
    assert_eq!(seek.index_of("a"), Some(0));
    assert_eq!(seek.index_of("b"), Some(1));
    assert_eq!(seek.index_of("c"), None);
}

#[test]
fn deep_paths_get_each_parent_folder_once() {
    let folders = (0..2000)
        .map(|i| i.to_string())
        .collect::<Vec<_>>()
        .join("/");
    let (first, second) = (format!("{folders}/first"), format!("{folders}/second"));
    let mut b = ArchiveBuilder::new();
    b.add_file(&first, b"x").unwrap();
    assert_eq!(b.len(), 2001);
    b.add_file(&second, b"y").unwrap();
    assert_eq!(b.len(), 2002);
    let names = b.ordered_names();
    assert_eq!(names[0], "0/");
    assert_eq!(names[1], "0/1/");
    assert_eq!(names[1999], format!("{folders}/"));
    assert_eq!(&names[2000..], [first.as_str(), second.as_str()]);
}
