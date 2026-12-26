//! Regression tests for the reservation sizes of the whole-member read paths.
//!
//! A forged central-directory size drives the reservation: the zstd expansion bound is
//! 32768:1 of the compressed data, so a member of a few hundred stored bytes recorded as
//! 128 MiB long used to reserve megabytes before a single byte was decoded. Both
//! whole-member paths now start from a small reservation and grow geometrically; the
//! forged size still fails on the size check, with the output buffer restored.

use std::io::Cursor;

use cw_zip::{
    Clock, DosDateTime, Inflater, Method, SeekArchive, WriterOptions, ZipArchive, ZipError,
    ZipWriter,
};

fn options() -> WriterOptions {
    WriterOptions {
        clock: Clock::Fixed(DosDateTime::new(2026, 12, 20, 18, 30, 0).unwrap()),
        ..WriterOptions::default()
    }
}

/// Recover the CRC the writer computes for `data`, without depending on a CRC crate here.
fn crc32(data: &[u8]) -> u32 {
    let mut w = ZipWriter::new(Vec::new(), options());
    w.add_file("x", data).unwrap();
    let bytes = w.finish().unwrap();
    ZipArchive::new(&bytes).unwrap().entries()[0].crc32()
}

/// Compressible member data; the frame it produces is a few hundred bytes.
fn payload() -> Vec<u8> {
    b"reserve-probe".repeat(20).to_vec()
}

/// A zstd member of `data` whose central-directory uncompressed size is patched to
/// `recorded_size` in both headers — the kind of forgery an archive carries without failing any check
/// the reader makes before decompression.
fn forged_zstd_archive(data: &[u8], recorded_size: u32) -> Vec<u8> {
    let mut w = ZipWriter::new(Vec::new(), options());
    w.add_file_with_method("m", data, Method::Zstd).unwrap();
    let mut bytes = w.finish().unwrap();
    // The uncompressed size sits 24 bytes into the central directory record; the record's
    // offset is in the end-of-central-directory record at the very end (no comment).
    let n = bytes.len();
    let cd = u32::from_le_bytes(bytes[n - 6..n - 2].try_into().unwrap()) as usize;
    bytes[cd + 24..cd + 28].copy_from_slice(&recorded_size.to_le_bytes());
    // The local header (the first) must agree, so it carries the forged size too.
    bytes[22..26].copy_from_slice(&recorded_size.to_le_bytes());
    bytes
}

#[test]
fn forged_zstd_size_does_not_drive_a_large_reservation() {
    let bytes = forged_zstd_archive(&payload(), 128 << 20);
    let archive = ZipArchive::new(&bytes).unwrap();
    let e = &archive.entries()[0];
    let mut out = Vec::new();
    let err = archive
        .read_into(e, &mut Inflater::new(), &mut out)
        .unwrap_err();
    assert!(
        matches!(err, ZipError::SizeMismatch { actual: 260, .. }),
        "{err:?}"
    );
    assert!(
        out.capacity() < 1 << 20,
        "reserved {} bytes for a few-hundred-byte frame",
        out.capacity()
    );
}

#[test]
fn forged_zstd_size_stays_bounded_on_the_seek_path() {
    let bytes = forged_zstd_archive(&payload(), 128 << 20);
    let mut seek = SeekArchive::new(Cursor::new(&bytes)).unwrap();
    let mut out = Vec::new();
    let err = seek.read_into(0, &mut out).unwrap_err();
    assert!(matches!(err, ZipError::SizeMismatch { .. }), "{err:?}");
    assert!(
        out.capacity() < 1 << 20,
        "reserved {} bytes for a few-hundred-byte frame",
        out.capacity()
    );
}

/// A genuine large member still reads correctly: the small initial reservation only
/// bounds the *first* step, geometric growth still gets there.
#[test]
fn stored_member_round_trips_through_the_seek_path() {
    let data: Vec<u8> = (0..200_000u32).map(|i| (i % 251) as u8).collect();
    let mut w = ZipWriter::new(Vec::new(), options());
    w.add_raw_file(
        "data.bin",
        Method::Stored,
        crc32(&data),
        data.len() as u64,
        &data,
    )
    .unwrap();
    let bytes = w.finish().unwrap();

    let mut seek = SeekArchive::new(Cursor::new(&bytes)).unwrap();
    let mut out = Vec::new();
    seek.read_into(0, &mut out).unwrap();
    assert_eq!(out, data);
}
