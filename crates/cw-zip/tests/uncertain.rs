//! Behaviors chosen without confirmation against the current Fusion build. Each test states
//! what the crate does today and what to compare in a differential run; see `UNCERTAIN.md`.

use std::io::Read;

use cw_zip::format::{DEFAULT_DIRECTORY_MODE, DEFAULT_FILE_MODE};
use cw_zip::layout::TOP_LEVEL_FILE_ORDER;
use cw_zip::{
    ArchiveBuilder, DEFAULT_FLAGS, DEFLATE_LEVEL, Inflater, MEM_LEVEL, Method, STORED_MAX_SIZE,
    WINDOW_BITS, WriterOptions, ZipArchive, ZipError, ZipWriter, ZstdDeflater, method_for_size,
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

#[test]
#[ignore = "needs differential confirmation"]
fn zstd_version_needed() {
    // Save a design with the current build and read the version needed of its zstd members:
    // expected 20 as in every sample entry. APPNOTE's version-needed table does not list
    // Zstandard, so it does not pin a version for method 93.
    let mut w = cw_zip::ZipWriter::new(Vec::new(), cw_zip::WriterOptions::default());
    w.add_file_with_method("m", b"data", Method::Zstd).unwrap();
    let bytes = w.finish().unwrap();
    let archive = cw_zip::ZipArchive::new(&bytes).unwrap();
    assert_eq!(archive.entries()[0].version_needed(), 20);
}

#[test]
#[ignore = "needs differential confirmation"]
fn zstd_stored_cutoff() {
    // Save designs whose small members are 0 to 64 bytes and record which sizes come out
    // Stored and which zstd-compressed: the samples only bound the cut-off to (4, 60]. The
    // crate has no auto-zstd path, so method_for_size returns only Stored or Deflated.
    let stored: Vec<u64> = (0..=8)
        .filter(|&n| method_for_size(n) == Method::Stored)
        .collect();
    assert_eq!(stored, [0, 1, 2, 3, 4]);
    assert_ne!(method_for_size(60), Method::Zstd);
}

#[test]
#[ignore = "needs differential confirmation"]
fn ogs_member_order_rule() {
    // Save a design with an OGS.BlobFolder cache and compare the member order: expected the
    // OGS members last in their class, after every other sub-asset's members, as in all 221
    // sample archives. Why Fusion writes them last is not known.
    let mut b = ArchiveBuilder::new();
    b.add_file("A/OGS.BlobFolder/g.b", b"g").unwrap();
    b.add_file("B/data.b", b"d").unwrap();
    assert_eq!(
        b.ordered_names(),
        [
            "A/",
            "B/",
            "A/OGS.BlobFolder/",
            "B/data.b",
            "A/OGS.BlobFolder/g.b",
        ]
    );
}

#[test]
#[ignore = "needs differential confirmation"]
fn concatenated_frames_accepted() {
    // libzstd concatenates frames and skips skippable frames natively, and both read paths
    // mirror that; every sample member is a single frame. Confirm whether Fusion's readers
    // accept members with more than one frame or a skippable frame.
    let mut member = Vec::new();
    ZstdDeflater::default()
        .compress_into(b"one", &mut member)
        .unwrap();
    ZstdDeflater::default()
        .compress_into(b"two", &mut member)
        .unwrap();
    let mut w = ZipWriter::new(Vec::new(), WriterOptions::default());
    w.add_raw_file("m", Method::Zstd, crc32fast::hash(b"onetwo"), 6, &member)
        .unwrap();
    let bytes = w.finish().unwrap();
    let archive = ZipArchive::new(&bytes).unwrap();
    let mut out = Vec::new();
    archive
        .read_into(&archive.entries()[0], &mut Inflater::new(), &mut out)
        .unwrap();
    assert_eq!(out, b"onetwo");
}

#[test]
#[ignore = "needs differential confirmation"]
fn mandatory_data_descriptor() {
    // APPNOTE section 4.3.9.1 makes the data descriptor mandatory when bit 3 is set; the
    // readers never parse it and accept its absence while the central directory is
    // well-formed. Confirm whether Fusion's readers reject an entry whose descriptor is
    // missing.
    let mut w = ZipWriter::new(Vec::new(), WriterOptions::default());
    w.add_file("m", b"data").unwrap();
    let mut bytes = w.finish().unwrap();
    // Set bit 3 in the local header (fixed part, offset 6) and in the single entry's
    // central header (fixed part, offset 8); the descriptor itself is never written.
    bytes[6..8].copy_from_slice(&0x0008u16.to_le_bytes());
    let n = bytes.len();
    let cd = u32::from_le_bytes(bytes[n - 22 + 16..n - 22 + 20].try_into().unwrap()) as usize;
    bytes[cd + 8..cd + 10].copy_from_slice(&0x0008u16.to_le_bytes());
    let archive = ZipArchive::new(&bytes).unwrap();
    let e = &archive.entries()[0];
    assert!(e.has_data_descriptor());
    let mut out = Vec::new();
    archive
        .read_into(e, &mut Inflater::new(), &mut out)
        .unwrap();
    assert_eq!(out, b"data");
}

#[test]
#[ignore = "needs differential confirmation"]
fn empty_file_zstd_member() {
    // Explicitly compressed empty files get a zstd frame rather than stored zero bytes;
    // APPNOTE section 4.3.8 reads as forbidding file data for zero-byte entries. The
    // samples hold no empty files. Confirm what Fusion does with them.
    let mut w = ZipWriter::new(Vec::new(), WriterOptions::default());
    w.add_file_with_method("m", b"", Method::Zstd).unwrap();
    let bytes = w.finish().unwrap();
    let archive = ZipArchive::new(&bytes).unwrap();
    let e = &archive.entries()[0];
    assert_eq!(e.method(), Some(Method::Zstd));
    assert_eq!(e.size(), 0);
    assert!(
        e.compressed_size() > 0,
        "an empty frame, not stored zero bytes"
    );
    let mut out = Vec::new();
    archive
        .read_into(e, &mut Inflater::new(), &mut out)
        .unwrap();
    assert!(out.is_empty());
}

#[test]
#[ignore = "needs differential confirmation"]
fn streaming_window_cap() {
    // The whole-member inflater checks every frame's declared window before decoding; the
    // streaming reader's decode context relies on WindowLogMax alone, and libzstd's
    // single-pass shortcut allocates a frame declaring its content size without the cap
    // whenever the caller's buffer fits the declared size. Confirm what Fusion's readers
    // bound on a streaming read of such a frame.
    let plain = vec![b'y'; 1000];
    let real = {
        let mut out = Vec::new();
        ZstdDeflater::default()
            .compress_into(&plain, &mut out)
            .unwrap();
        out
    };
    assert_eq!(real[4] & 0x20, 0, "input must not be single-segment");
    // windowLog 28, above the 128 MiB cap, with an honest content-size field.
    let mut frame = vec![0x28, 0xB5, 0x2F, 0xFD, 0x84, 0x90];
    frame.extend_from_slice(&1000u32.to_le_bytes());
    frame.extend_from_slice(&real[6..]);

    let mut w = ZipWriter::new(Vec::new(), WriterOptions::default());
    w.add_raw_file(
        "m",
        Method::Zstd,
        crc32fast::hash(&plain),
        plain.len() as u64,
        &frame,
    )
    .unwrap();
    let bytes = w.finish().unwrap();
    let archive = ZipArchive::new(&bytes).unwrap();
    let e = &archive.entries()[0];

    // The whole-member path checks the header first and rejects it.
    let mut out = Vec::new();
    let err = archive
        .read_into(e, &mut Inflater::new(), &mut out)
        .unwrap_err();
    assert!(
        matches!(err, ZipError::Corrupt("invalid zstd data")),
        "{err:?}"
    );

    // A streaming read whose buffer is smaller than the declared content size cannot take
    // the shortcut: the context's cap applies and the frame is rejected.
    let mut reader = archive.reader(e).unwrap();
    let mut small = [0u8; 64];
    let mapped = ZipError::from(reader.read(&mut small).unwrap_err());
    assert!(matches!(mapped, ZipError::Io(_)), "{mapped:?}");

    // A buffer fitting the declared content size takes the shortcut: the window is
    // allocated from the frame header without the cap, and the frame decodes.
    let mut reader = archive.reader(e).unwrap();
    let mut big = vec![0u8; 4096];
    let n = reader.read(&mut big).unwrap();
    assert_eq!(&big[..n], &plain[..]);
}
