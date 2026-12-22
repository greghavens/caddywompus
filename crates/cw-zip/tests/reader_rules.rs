//! The reader's rules for opening an archive and reading a member, on archives built by hand:
//! finding the end record, prepended bytes, ZIP64, central and local extra fields, the order
//! of the local header checks, AES and encryption, bzip2, deflate and Stored edge cases, and
//! data that runs past the end of the file.

use std::io::{Cursor, Read, Write};

use cw_zip::{Deflater, Inflater, SeekArchive, ZipArchive, ZipError};

fn le16(v: u16) -> [u8; 2] {
    v.to_le_bytes()
}

fn le32(v: u32) -> [u8; 4] {
    v.to_le_bytes()
}

fn le64(v: u64) -> [u8; 8] {
    v.to_le_bytes()
}

/// One member of a hand-built archive.
#[derive(Clone)]
struct Member {
    name: Vec<u8>,
    flags: u16,
    method: u16,
    /// The method in the local header, when it differs.
    local_method: Option<u16>,
    crc: u32,
    csize: u32,
    size: u32,
    data: Vec<u8>,
    local_extra: Vec<u8>,
    central_extra: Vec<u8>,
}

impl Member {
    /// A member whose stored bytes `data` use `method` and expand to `plain`.
    fn new(name: &str, method: u16, data: Vec<u8>, plain: &[u8]) -> Self {
        Self {
            name: name.as_bytes().to_vec(),
            flags: 0,
            method,
            local_method: None,
            crc: crc32fast::hash(plain),
            csize: data.len() as u32,
            size: plain.len() as u32,
            data,
            local_extra: Vec::new(),
            central_extra: Vec::new(),
        }
    }

    fn stored(name: &str, plain: &[u8]) -> Self {
        Self::new(name, 0, plain.to_vec(), plain)
    }

    fn deflated(name: &str, plain: &[u8]) -> Self {
        let mut packed = Vec::new();
        Deflater::new().compress_into(plain, &mut packed).unwrap();
        Self::new(name, 8, packed, plain)
    }
}

/// An extra field item.
fn item(id: u16, data: &[u8]) -> Vec<u8> {
    [&le16(id)[..], &le16(data.len() as u16), data].concat()
}

/// The archive: `prepend`, the local records in order, the central records in `central_order`
/// (all of them, in member order, when `None`), then `between` and the end record. Offsets are
/// written relative to the end of `prepend`.
fn build(
    members: &[Member],
    prepend: &[u8],
    central_order: Option<&[usize]>,
    between: &[u8],
) -> Vec<u8> {
    let mut body = Vec::new();
    let mut offsets = Vec::new();
    for m in members {
        offsets.push(body.len() as u32);
        body.extend_from_slice(b"PK\x03\x04");
        body.extend_from_slice(&le16(20));
        body.extend_from_slice(&le16(m.flags));
        body.extend_from_slice(&le16(m.local_method.unwrap_or(m.method)));
        body.extend_from_slice(&[0, 0, 0x21, 0]);
        body.extend_from_slice(&le32(m.crc));
        body.extend_from_slice(&le32(m.csize));
        body.extend_from_slice(&le32(m.size));
        body.extend_from_slice(&le16(m.name.len() as u16));
        body.extend_from_slice(&le16(m.local_extra.len() as u16));
        body.extend_from_slice(&m.name);
        body.extend_from_slice(&m.local_extra);
        body.extend_from_slice(&m.data);
    }
    let cd_start = body.len() as u32;
    let all: Vec<usize> = (0..members.len()).collect();
    for &i in central_order.unwrap_or(&all) {
        let m = &members[i];
        body.extend_from_slice(b"PK\x01\x02");
        body.extend_from_slice(&le16(0x0314));
        body.extend_from_slice(&le16(20));
        body.extend_from_slice(&le16(m.flags));
        body.extend_from_slice(&le16(m.method));
        body.extend_from_slice(&[0, 0, 0x21, 0]);
        body.extend_from_slice(&le32(m.crc));
        body.extend_from_slice(&le32(m.csize));
        body.extend_from_slice(&le32(m.size));
        body.extend_from_slice(&le16(m.name.len() as u16));
        body.extend_from_slice(&le16(m.central_extra.len() as u16));
        body.extend_from_slice(&[0; 6]);
        body.extend_from_slice(&le32(0o100_664 << 16));
        body.extend_from_slice(&le32(offsets[i]));
        body.extend_from_slice(&m.name);
        body.extend_from_slice(&m.central_extra);
    }
    let count = central_order.map_or(members.len(), <[usize]>::len) as u16;
    let cd_size = body.len() as u32 - cd_start;
    body.extend_from_slice(between);
    body.extend_from_slice(b"PK\x05\x06\0\0\0\0");
    body.extend_from_slice(&le16(count));
    body.extend_from_slice(&le16(count));
    body.extend_from_slice(&le32(cd_size));
    body.extend_from_slice(&le32(cd_start));
    body.extend_from_slice(&le16(0));
    [prepend, &body].concat()
}

fn archive(members: &[Member]) -> Vec<u8> {
    build(members, &[], None, &[])
}

/// The first entry of `bytes` read whole in memory and from a seekable source; both must agree.
fn read_first(bytes: &[u8]) -> Result<Vec<u8>, ZipError> {
    read_nth(bytes, 0)
}

fn read_nth(bytes: &[u8], n: usize) -> Result<Vec<u8>, ZipError> {
    let archive = ZipArchive::new(bytes).unwrap();
    let in_memory = archive.read(&archive.entries()[n]).map(|d| d.to_vec());
    let mut seek = SeekArchive::new(Cursor::new(bytes)).unwrap();
    let mut out = Vec::new();
    let seeked = seek.read_into(n, &mut out).map(|()| out);
    let mut streamed = Vec::new();
    let streamed = archive
        .reader(&archive.entries()[n])
        .and_then(|mut r| r.read_to_end(&mut streamed).map_err(ZipError::from))
        .map(|_| streamed);
    assert_eq!(
        in_memory.is_ok(),
        seeked.is_ok(),
        "{in_memory:?} / {seeked:?}"
    );
    assert_eq!(
        in_memory.is_ok(),
        streamed.is_ok(),
        "{in_memory:?} / {streamed:?}"
    );
    if let (Ok(a), Ok(b), Ok(c)) = (&in_memory, &seeked, &streamed) {
        assert!(a == b && b == c);
    }
    in_memory
}

fn opens(bytes: &[u8]) -> bool {
    let memory = ZipArchive::new(bytes).is_ok();
    assert_eq!(memory, SeekArchive::new(Cursor::new(bytes)).is_ok());
    memory
}

#[test]
fn the_end_record_closest_to_the_end_wins() {
    let good = archive(&[Member::stored("a", b"alpha")]);
    // Bytes after the end record (with no comment) are allowed.
    let mut trailing = good.clone();
    trailing.extend_from_slice(b"trailing junk");
    assert!(opens(&trailing));
    assert_eq!(read_first(&trailing).unwrap(), b"alpha");
    // A signature after the real record is taken instead, and its comment runs past the end.
    let mut decoy = good.clone();
    decoy.extend_from_slice(b"PK\x05\x06");
    decoy.extend_from_slice(&[0xEE; 18]);
    assert!(!opens(&decoy));
    // One too short for its fixed part fails too: there is no fallback to an earlier record.
    let mut short = good.clone();
    short.extend_from_slice(b"PK\x05\x06\0\0");
    assert!(!opens(&short));
    // A signature inside the archive comment of the real record is the closest one.
    let mut commented = good.clone();
    let n = commented.len();
    commented[n - 2..].copy_from_slice(&le16(26));
    commented.extend_from_slice(b"PK\x05\x06");
    commented.extend_from_slice(&[0xEE; 22]);
    assert!(!opens(&commented));
    // A valid-looking empty record in the comment opens as an empty archive.
    let mut empty = good;
    let n = empty.len();
    empty[n - 2..].copy_from_slice(&le16(22));
    empty.extend_from_slice(b"PK\x05\x06");
    empty.extend_from_slice(&[0; 18]);
    assert_eq!(ZipArchive::new(&empty).unwrap().len(), 0);
}

#[test]
fn entry_count_zero_goes_with_an_empty_directory() {
    let mut bytes = archive(&[Member::stored("a", b"alpha")]);
    let n = bytes.len();
    bytes[n - 14..n - 10].copy_from_slice(&[0; 4]);
    assert!(matches!(ZipArchive::new(&bytes), Err(ZipError::Corrupt(_))));
    // "This disk" other than 0: a multi-volume archive.
    let mut bytes = archive(&[Member::stored("a", b"alpha")]);
    let n = bytes.len();
    bytes[n - 18] = 1;
    assert!(matches!(
        ZipArchive::new(&bytes),
        Err(ZipError::Unsupported(_))
    ));
    // The other disk fields and "entries on this disk" are not looked at.
    let mut bytes = archive(&[Member::stored("a", b"alpha")]);
    let n = bytes.len();
    bytes[n - 16] = 7;
    bytes[n - 14] = 9;
    assert_eq!(read_first(&bytes).unwrap(), b"alpha");
}

#[test]
fn prepended_bytes_shift_every_offset() {
    let members = [
        Member::stored("a", b"alpha"),
        Member::deflated("b", &[b'b'; 300]),
    ];
    let bytes = build(&members, b"#!/bin/sh self-extractor stub\n", None, &[]);
    assert!(opens(&bytes));
    assert_eq!(read_nth(&bytes, 0).unwrap(), b"alpha");
    assert_eq!(read_nth(&bytes, 1).unwrap(), [b'b'; 300]);
    // A gap between the directory and the end record counts as prepended bytes too, so the
    // directory is looked for that far after where it is.
    let bytes = build(&members, &[], None, &[0; 10]);
    assert!(matches!(
        ZipArchive::new(&bytes),
        Err(ZipError::BadSignature { .. })
    ));
    // So does a gap of exactly 76 bytes (the size of a ZIP64 record and locator) when no
    // locator precedes the end record.
    let bytes = build(&members, &[], None, &[0; 76]);
    assert!(matches!(
        ZipArchive::new(&bytes),
        Err(ZipError::BadSignature { .. })
    ));
}

/// A ZIP64 archive of one Stored member: the central record carries 0xFFFFFFFF sizes and
/// offset with their values in a ZIP64 item; a ZIP64 end record and locator precede the end
/// record. `edit` may change the ZIP64 end record and locator.
fn zip64_archive(plain: &[u8], edit: impl Fn(&mut Vec<u8>, &mut Vec<u8>)) -> Vec<u8> {
    let mut m = Member::stored("z", plain);
    let wide = [le64(plain.len() as u64), le64(plain.len() as u64), le64(0)].concat();
    m.central_extra = item(1, &wide);
    let mut bytes = archive(std::slice::from_ref(&m));
    // Drop the plain end record and patch the central record.
    bytes.truncate(bytes.len() - 22);
    let cd = 30 + 1 + plain.len();
    bytes[cd + 20..cd + 28].copy_from_slice(&[0xFF; 8]);
    bytes[cd + 42..cd + 46].copy_from_slice(&[0xFF; 4]);
    let cd_size = (bytes.len() - cd) as u64;
    let end64_at = bytes.len() as u64;
    let mut end64 = [
        &b"PK\x06\x06"[..],
        &le64(44),
        &le16(0x032D),
        &le16(45),
        &le32(0),
        &le32(0),
        &le64(1),
        &le64(1),
        &le64(cd_size),
        &le64(cd as u64),
    ]
    .concat();
    let mut locator = [&b"PK\x06\x07"[..], &le32(0), &le64(end64_at), &le32(1)].concat();
    edit(&mut end64, &mut locator);
    bytes.extend_from_slice(&end64);
    bytes.extend_from_slice(&locator);
    bytes.extend_from_slice(b"PK\x05\x06\0\0\0\0");
    bytes.extend_from_slice(&[0xFF; 4]);
    bytes.extend_from_slice(&[0xFF; 8]);
    bytes.extend_from_slice(&le16(0));
    bytes
}

#[test]
fn zip64_archives_are_read() {
    let bytes = zip64_archive(b"zip64 data", |_, _| {});
    let archive = ZipArchive::new(&bytes).unwrap();
    let e = &archive.entries()[0];
    assert_eq!(
        (e.size(), e.compressed_size(), e.local_header_offset()),
        (10, 10, 0)
    );
    assert_eq!(read_first(&bytes).unwrap(), b"zip64 data");
    // A disk count of 0 counts as 1.
    let bytes = zip64_archive(b"zip64 data", |_, loc| {
        loc[16..20].copy_from_slice(&le32(0))
    });
    assert_eq!(read_first(&bytes).unwrap(), b"zip64 data");
    // More than one disk, a ZIP64 record on disk 1, or no ZIP64 record where the locator
    // points: rejected.
    let bytes = zip64_archive(b"zip64 data", |_, loc| {
        loc[16..20].copy_from_slice(&le32(2))
    });
    assert!(!opens(&bytes));
    let bytes = zip64_archive(b"zip64 data", |end, _| {
        end[16..20].copy_from_slice(&le32(1))
    });
    assert!(!opens(&bytes));
    let bytes = zip64_archive(b"zip64 data", |end, _| end[0] = b'X');
    assert!(!opens(&bytes));
    // The record-size, version and extensible data are not looked at.
    let bytes = zip64_archive(b"zip64 data", |end, _| {
        end[4..16].copy_from_slice(&[0xAB; 12]);
    });
    assert_eq!(read_first(&bytes).unwrap(), b"zip64 data");
}

#[test]
fn zip64_extra_fields_fill_only_the_wide_header_fields() {
    // A ZIP64 item too short for the wide fields: rejected.
    let bytes = zip64_archive(b"zip64 data", |_, _| {});
    let cd = 30 + 1 + 10;
    let mut short = bytes.clone();
    // Shrink the item's length to 16 bytes (three fields are wide).
    short[cd + 46 + 1 + 2..cd + 46 + 1 + 4].copy_from_slice(&le16(16));
    assert!(!opens(&short));
    // An item on a record with no wide field is ignored.
    let mut m = Member::stored("a", b"alpha");
    m.central_extra = item(1, &le64(999));
    let bytes = archive(&[m]);
    let archive = ZipArchive::new(&bytes).unwrap();
    assert_eq!(archive.entries()[0].size(), 5);
    // A wide field with no item is taken literally.
    let mut m = Member::stored("a", b"alpha");
    m.csize = u32::MAX;
    let bytes = self::archive(&[m]);
    assert_eq!(
        ZipArchive::new(&bytes).unwrap().entries()[0].compressed_size(),
        u64::from(u32::MAX)
    );
}

#[test]
fn extra_fields_must_be_whole_items() {
    for extra in [
        vec![0x55],
        vec![1, 0, 9],
        item(0x5455, &[1; 5])[..8].to_vec(),
    ] {
        let mut m = Member::stored("a", b"alpha");
        m.central_extra = extra.clone();
        assert!(!opens(&archive(&[m])), "central {extra:?}");
        let mut m = Member::stored("a", b"alpha");
        m.local_extra = extra.clone();
        let bytes = archive(&[m]);
        assert!(opens(&bytes));
        assert!(
            matches!(read_first(&bytes), Err(ZipError::Corrupt(_))),
            "local {extra:?}"
        );
    }
    // Unknown items are fine.
    let mut m = Member::stored("a", b"alpha");
    m.central_extra = item(0x5455, &[1; 5]);
    m.local_extra = item(0x7875, &[1; 11]);
    assert_eq!(read_first(&archive(&[m])).unwrap(), b"alpha");
}

#[test]
fn a_local_zip64_item_gives_the_local_sizes() {
    let mut m = Member::stored("a", b"alpha");
    m.local_extra = item(1, &[le64(5), le64(5)].concat());
    // The 32-bit local fields disagree, but the item's values are compared.
    let mut bytes = archive(&[m.clone()]);
    bytes[18..26].copy_from_slice(&[0xFF; 8]);
    assert_eq!(read_first(&bytes).unwrap(), b"alpha");
    // An item shorter than 16 bytes leaves the 32-bit fields in use.
    m.local_extra = item(1, &le64(5));
    let mut bytes = archive(&[m]);
    bytes[22..26].copy_from_slice(&le32(6));
    assert!(matches!(read_first(&bytes), Err(ZipError::Inconsistent(_))));
}

#[test]
fn entries_are_indexed_in_local_header_order() {
    let members = [
        Member::stored("A", b"first"),
        Member::stored("B", b"second"),
    ];
    let bytes = build(&members, &[], Some(&[1, 0]), &[]);
    let archive = ZipArchive::new(&bytes).unwrap();
    let names: Vec<_> = archive
        .entries()
        .iter()
        .map(|e| e.name().unwrap())
        .collect();
    assert_eq!(names, ["A", "B"]);
    let seek = SeekArchive::new(Cursor::new(&bytes)).unwrap();
    let names: Vec<_> = seek
        .entries()
        .map(|e| e.name().unwrap().to_owned())
        .collect();
    assert_eq!(names, ["A", "B"]);
    // Two records naming the same local header: rejected.
    let bytes = build(&members, &[], Some(&[0, 0]), &[]);
    assert!(matches!(ZipArchive::new(&bytes), Err(ZipError::Corrupt(_))));
    assert!(SeekArchive::new(Cursor::new(&bytes)).is_err());
}

#[test]
fn local_header_checks_come_in_order() {
    // A bad signature is reported before a bad CRC-32.
    let mut m = Member::stored("a", b"alpha");
    m.crc ^= 1;
    let mut bytes = archive(&[m]);
    bytes[0] = b'X';
    assert!(matches!(
        read_first(&bytes),
        Err(ZipError::BadSignature { .. })
    ));
    // The local header is checked before the method: a bad one rejects even a member of an
    // unsupported method.
    let mut m = Member::new("a", 14, b"lzma?".to_vec(), b"alpha");
    m.local_method = Some(14);
    let mut bytes = archive(&[m.clone()]);
    assert!(matches!(
        read_first(&bytes),
        Err(ZipError::UnsupportedMethod(14))
    ));
    bytes[6] = 2;
    assert!(matches!(read_first(&bytes), Err(ZipError::Inconsistent(_))));
}

/// An AES item: version, vendor, strength, method.
fn aes(version: u16, vendor: &[u8; 2], strength: u8, method: u16) -> Vec<u8> {
    item(
        0x9901,
        &[&le16(version)[..], vendor, &[strength], &le16(method)].concat(),
    )
}

#[test]
fn aes_and_encrypted_entries() {
    let aes_member = |central: Vec<u8>, local: Vec<u8>| {
        let mut m = Member::new("s", 99, b"ciphertext".to_vec(), b"plain text");
        m.flags = 1;
        m.central_extra = central;
        m.local_extra = local;
        archive(&[m])
    };
    // An unsupported inner method: skipped before the encryption check.
    let bytes = aes_member(aes(2, b"AE", 3, 14), aes(2, b"AE", 3, 14));
    assert!(matches!(
        read_first(&bytes),
        Err(ZipError::UnsupportedMethod(14))
    ));
    assert_eq!(
        ZipArchive::new(&bytes).unwrap().entries()[0].method_code(),
        99
    );
    // A supported one: no password.
    for inner in [0, 8, 12, 93] {
        let bytes = aes_member(aes(1, b"AE", 1, inner), aes(1, b"AE", 1, inner));
        assert!(
            matches!(read_first(&bytes), Err(ZipError::Encrypted)),
            "{inner}"
        );
    }
    // The local item must match the central one's AE-2 setting and strength.
    let bytes = aes_member(aes(2, b"AE", 3, 8), aes(1, b"AE", 3, 8));
    assert!(matches!(read_first(&bytes), Err(ZipError::Inconsistent(_))));
    let bytes = aes_member(aes(2, b"AE", 3, 8), aes(2, b"AE", 2, 8));
    assert!(matches!(read_first(&bytes), Err(ZipError::Inconsistent(_))));
    // Without a local item, 99 is compared with the inner method.
    let bytes = aes_member(aes(2, b"AE", 3, 8), Vec::new());
    assert!(matches!(read_first(&bytes), Err(ZipError::Inconsistent(_))));
    // A central item that is not valid AES leaves method 99, which is skipped.
    for central in [
        aes(3, b"AE", 3, 8),
        aes(1, b"XY", 3, 8),
        aes(1, b"AE", 4, 8),
    ] {
        let bytes = aes_member(central, Vec::new());
        assert!(matches!(
            read_first(&bytes),
            Err(ZipError::UnsupportedMethod(99))
        ));
    }
    // Traditional encryption (bit 0 without AES) with a supported method: no password.
    let mut m = Member::stored("t", b"plain text");
    m.flags = 1;
    assert!(matches!(
        read_first(&archive(&[m])),
        Err(ZipError::Encrypted)
    ));
    // Bit 6 without bit 0 is not encryption.
    let mut m = Member::stored("t", b"plain text");
    m.flags = 0x40;
    assert_eq!(read_first(&archive(&[m])).unwrap(), b"plain text");
}

fn bzip2_stream(plain: &[u8]) -> Vec<u8> {
    let mut e = bzip2::write::BzEncoder::new(Vec::new(), bzip2::Compression::best());
    e.write_all(plain).unwrap();
    e.finish().unwrap()
}

#[test]
fn bzip2_reads_the_first_stream_only() {
    let plain = b"bzip2 member data ".repeat(50);
    let stream = bzip2_stream(&plain);
    assert_eq!(
        read_first(&archive(&[Member::new("b", 12, stream.clone(), &plain)])).unwrap(),
        plain
    );
    // Garbage after the stream is never read.
    let tailed = [stream.clone(), b"garbage".to_vec()].concat();
    assert_eq!(
        read_first(&archive(&[Member::new("b", 12, tailed, &plain)])).unwrap(),
        plain
    );
    // A second stream is never read either: recorded as the size of both, the member is short.
    let both = [stream.clone(), bzip2_stream(&plain)].concat();
    let twice = [plain.clone(), plain.clone()].concat();
    assert!(matches!(
        read_first(&archive(&[Member::new("b", 12, both.clone(), &twice)])),
        Err(ZipError::SizeMismatch { .. })
    ));
    let mut first_only = Member::new("b", 12, both, &plain);
    first_only.size = plain.len() as u32;
    assert_eq!(read_first(&archive(&[first_only])).unwrap(), plain);
    // A stream cut before its end marker, or one recorded as shorter than it is: rejected.
    let cut = stream[..stream.len() - 4].to_vec();
    assert!(read_first(&archive(&[Member::new("b", 12, cut, &plain)])).is_err());
    let mut long = Member::new("b", 12, stream, &plain);
    long.size -= 1;
    long.crc = crc32fast::hash(&plain[..plain.len() - 1]);
    assert!(read_first(&archive(&[long])).is_err());
}

/// A raw deflate stream of stored blocks: non-final blocks holding `plain`, then — unless
/// `finish` is false — a final empty stored block.
fn stored_blocks(plain: &[u8], block: usize, finish: bool) -> Vec<u8> {
    let mut out = Vec::new();
    for chunk in plain.chunks(block) {
        out.push(0);
        out.extend_from_slice(&le16(chunk.len() as u16));
        out.extend_from_slice(&le16(!(chunk.len() as u16)));
        out.extend_from_slice(chunk);
    }
    if finish {
        out.extend_from_slice(&[1, 0, 0, 0xFF, 0xFF]);
    }
    out
}

#[test]
fn deflate_may_end_in_the_next_piece_with_no_output_left() {
    // Two non-final blocks fill the first 128 KiB piece exactly; the final empty block, which
    // produces nothing, is in the second piece.
    let plain: Vec<u8> = (0..2 * 65531).map(|i| (i % 253) as u8).collect();
    let stream = stored_blocks(&plain, 65531, true);
    assert_eq!(stream.len(), 128 * 1024 + 5);
    let m = Member::new("d", 8, stream.clone(), &plain);
    assert_eq!(read_first(&archive(&[m])).unwrap(), plain);
    // Without the final block the stream never ends: rejected though every byte was produced.
    let unfinished = stored_blocks(&plain, 65531, false);
    assert!(read_first(&archive(&[Member::new("d", 8, unfinished, &plain)])).is_err());
    // A stream that would produce more than recorded: rejected.
    let mut long = Member::new("d", 8, stream.clone(), &plain);
    long.size -= 1;
    long.crc = crc32fast::hash(&plain[..plain.len() - 1]);
    assert!(read_first(&archive(&[long])).is_err());
    // And one that produces less.
    let mut short = Member::new("d", 8, stream, &plain);
    short.size += 1;
    assert!(matches!(
        read_first(&archive(&[short])),
        Err(ZipError::SizeMismatch { .. })
    ));
}

#[test]
fn data_past_the_end_of_the_file_fails_only_when_a_piece_needs_it() {
    let plain = b"short deflated member ".repeat(10);
    // A large Stored member after it keeps the first 128 KiB piece inside the file.
    let filler: Vec<u8> = (0..200 * 1024).map(|i| (i % 251) as u8).collect();
    let mut first = Member::deflated("a", &plain);
    first.csize = 4 << 20;
    let bytes = archive(&[first.clone(), Member::stored("filler", &filler)]);
    // Local and central compressed sizes agree (patched in both), and the stream ends inside
    // the first piece.
    assert_eq!(read_first(&bytes).unwrap(), plain);
    // A stream that needs the piece crossing the end of the file (here the second, the member
    // being last) is rejected.
    let big: Vec<u8> = (0..300 * 1024u32)
        .map(|i| (i.wrapping_mul(2_654_435_761) >> 13) as u8)
        .collect();
    let mut needs_more = Member::new("a", 8, stored_blocks(&big, 65535, true), &big);
    needs_more.data.truncate(150 * 1024);
    needs_more.csize = (big.len() + 64) as u32;
    let bytes = archive(&[needs_more]);
    assert!(matches!(read_first(&bytes), Err(ZipError::Truncated(_))));
    // A Stored member running past the end: rejected.
    let mut stored = Member::stored("s", &filler);
    stored.data.truncate(1000);
    let bytes = archive(&[stored]);
    assert!(read_first(&bytes).is_err());
    // A member of an unsupported method whose data runs past the end, with a valid local
    // header: only the method is reported, nothing is read.
    let mut odd = Member::new("o", 14, b"lzma".to_vec(), &filler);
    odd.csize = 1 << 30;
    let bytes = archive(&[odd]);
    assert!(matches!(
        read_first(&bytes),
        Err(ZipError::UnsupportedMethod(14))
    ));
}

#[test]
fn stored_sizes_must_agree() {
    let mut m = Member::stored("s", b"stored data");
    m.size = 5;
    m.crc = crc32fast::hash(b"store");
    assert!(read_first(&archive(&[m])).is_err());
    let mut inflater = Inflater::new();
    let bytes = archive(&[Member::stored("s", b"stored data")]);
    let archive = ZipArchive::new(&bytes).unwrap();
    let mut out = Vec::new();
    archive
        .read_into(&archive.entries()[0], &mut inflater, &mut out)
        .unwrap();
    assert_eq!(out, b"stored data");
}
