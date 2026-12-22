//! Behaviors behind the choices in `UNCERTAIN.md`. Items confirmed against the 2707 corpus run
//! normally and re-check the corpus whenever `CW_TEST_F3D_DIR` is set — the confirmed claims
//! expect the designated 2707 corpus (see `common`), and `CW_TEST_F3D_2707` designates the run
//! that requires its exact coverage totals; the rest await a differential run against the
//! current Fusion build and are `#[ignore]`d. Each test states what the crate does today and
//! what to compare; see `UNCERTAIN.md`.

mod common;

use std::fs;
use std::io::Read;
use std::path::PathBuf;

use common::{
    CORPUS_2707_VAR, EXPECTED_ARCHIVES_2707, EXPECTED_MEMBERS_2707, EXPECTED_OGS_MEMBERS_2707,
    EXPECTED_ZSTD_MEMBERS_2707, samples, short,
};
use cw_zip::format::{DEFAULT_DIRECTORY_MODE, DEFAULT_FILE_MODE, DOS_DIRECTORY_ATTRIBUTE};
use cw_zip::layout::TOP_LEVEL_FILE_ORDER;
use cw_zip::{
    ArchiveBuilder, DEFAULT_FLAGS, DEFLATE_LEVEL, Inflater, MEM_LEVEL, Method, STORED_MAX_SIZE,
    WINDOW_BITS, WriterOptions, ZipArchive, ZipError, ZipWriter, ZstdDeflater, method_for_size,
};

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

/// Re-checks a confirmed claim against every sample archive when `CW_TEST_F3D_DIR` is set (see
/// `common`); `check` verifies one archive and returns the number of members it checked. The
/// confirmed claims were measured against the designated 2707 corpus (totals in `common`): a
/// designated run requires those exact totals first, and a generic run against any other corpus
/// reports the claim as skipped instead of asserting on archives it was never confirmed
/// against. A corpus holding none of the checked kind of member reports the claim as skipped
/// too, never as "verified on 0 members".
fn recheck_confirmed(claim: &str, check: impl Fn(&ZipArchive<'_>, &str) -> usize) {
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
            "{claim}: SKIPPED — {} sample archives are not the designated 2707 corpus \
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
        eprintln!("{claim}: SKIPPED — no members of the checked kind in the corpus");
    } else {
        eprintln!(
            "{claim}: verified on {checked} members of {} sample archives",
            paths.len()
        );
    }
}

#[test]
fn general_purpose_flags() {
    // Confirmed 2026-12-21 against the 2707 corpus: all 6890 members of the 221 archives saved
    // by build 2707.1.38 carry flags 0 (raw central-directory bytes), not the UTF-8 flag 0x0800
    // seen in one older sample.
    assert_eq!(DEFAULT_FLAGS, 0);
    // The writer must emit those flags on every entry, not merely hold the constant.
    let mut w = ZipWriter::new(Vec::new(), WriterOptions::default());
    w.add_directory("D/").unwrap();
    w.add_file("D/f", b"data").unwrap();
    let bytes = w.finish().unwrap();
    let archive = ZipArchive::new(&bytes).unwrap();
    assert_eq!(archive.entries().len(), 2);
    for e in archive.entries() {
        assert_eq!(e.flags(), 0, "{}", e.name().unwrap());
    }
    recheck_confirmed("general_purpose_flags: flags 0", |archive, at| {
        let mut members = 0;
        for e in archive.entries() {
            members += 1;
            assert_eq!(e.flags(), 0, "{at} {}", e.name().unwrap());
        }
        members
    });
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
fn default_unix_modes() {
    // Confirmed 2026-12-21 against the 2707 corpus: the upper 16 bits (the Unix mode) of the
    // external attribute of every entry of the 221 archives saved by build 2707.1.38 is
    // 0x41fd (directories 040775) or 0x81b4 (files 100664), uniformly; folder entries carry
    // the DOS directory bit 0x10 in the low bits as well.
    assert_eq!(DEFAULT_DIRECTORY_MODE, 0o040_775);
    assert_eq!(DEFAULT_FILE_MODE, 0o100_664);
    // The writer must emit those modes in the upper 16 bits of the external attributes.
    let mut w = ZipWriter::new(Vec::new(), WriterOptions::default());
    w.add_directory("D/").unwrap();
    w.add_file("D/f", b"data").unwrap();
    let bytes = w.finish().unwrap();
    let archive = ZipArchive::new(&bytes).unwrap();
    let dir = archive.by_name("D/").unwrap();
    let file = archive.by_name("D/f").unwrap();
    assert_eq!(dir.external_attributes(), (0o040_775 << 16) | 0x10);
    assert_eq!(file.external_attributes(), 0o100_664 << 16);
    recheck_confirmed(
        "default_unix_modes: 040775/0x10 folders, 100664/0 files",
        |archive, at| {
            let mut members = 0;
            for e in archive.entries() {
                members += 1;
                let ext = e.external_attributes();
                if e.is_dir() {
                    assert_eq!(e.unix_mode(), Some(0o040_775), "{at} {}", e.name().unwrap());
                    assert_eq!(
                        ext,
                        (0o040_775 << 16) | DOS_DIRECTORY_ATTRIBUTE,
                        "{at} {}",
                        e.name().unwrap()
                    );
                } else {
                    assert_eq!(e.unix_mode(), Some(0o100_664), "{at} {}", e.name().unwrap());
                    assert_eq!(ext, 0o100_664 << 16, "{at} {}", e.name().unwrap());
                }
            }
            members
        },
    );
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
fn zstd_version_needed() {
    // Confirmed 2026-12-21 against the 2707 corpus: all 3561 zstd members of the 221 archives
    // saved by build 2707.1.38 record version needed 20 (raw central-directory bytes).
    // APPNOTE's version-needed table does not list Zstandard, so it does not pin a version
    // for method 93.
    let mut w = ZipWriter::new(Vec::new(), WriterOptions::default());
    w.add_file_with_method("m", b"data", Method::Zstd).unwrap();
    let bytes = w.finish().unwrap();
    let archive = ZipArchive::new(&bytes).unwrap();
    let e = &archive.entries()[0];
    // Every method uses version needed 20, so the version alone does not pin the method.
    assert_eq!(e.method(), Some(Method::Zstd));
    assert_eq!(e.method().map(Method::code), Some(93));
    assert_eq!(e.version_needed(), 20);
    recheck_confirmed("zstd_version_needed: version 20", |archive, at| {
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

/// True for members strictly inside an `OGS.BlobFolder`, mirroring `layout`'s rule.
fn inside_ogs_blob_folder(name: &str) -> bool {
    name.find("/OGS.BlobFolder/")
        .is_some_and(|i| !name[i + "/OGS.BlobFolder/".len()..].is_empty())
}

#[test]
fn ogs_member_order_rule() {
    // Confirmed 2026-12-21 against the 2707 corpus: in all 221 archives saved by build
    // 2707.1.38 every OGS.BlobFolder file follows every other file (zero order violations).
    // Why Fusion writes them last is not known.
    // The fixture holds an equally deep non-OGS file and a competing nested folder in the
    // same sub-asset, so the OGS file being last in its class is not trivially true: a
    // depth-only sort, or one that postpones the OGS folder entry itself, fails it.
    let mut b = ArchiveBuilder::new();
    b.add_file("A/OGS.BlobFolder/g.b", b"g").unwrap();
    b.add_file("A/Design1/deep.b", b"d").unwrap();
    b.add_file("B/data.b", b"d").unwrap();
    b.add_file("B/other.b", b"o").unwrap();
    assert_eq!(
        b.ordered_names(),
        [
            "A/",
            "B/",
            "A/OGS.BlobFolder/",
            "A/Design1/",
            "A/Design1/deep.b",
            "B/data.b",
            "B/other.b",
            "A/OGS.BlobFolder/g.b",
        ]
    );
    // The serialized central directory must hold the same order.
    let bytes = b.to_vec(WriterOptions::default()).unwrap();
    let archive = ZipArchive::new(&bytes).unwrap();
    let written: Vec<&str> = archive
        .entries()
        .iter()
        .map(|e| e.name().unwrap())
        .collect();
    assert_eq!(written, b.ordered_names());
    recheck_confirmed("ogs_member_order_rule: OGS files last", |archive, at| {
        let entries = archive.entries();
        let mut last_other_file = usize::MAX;
        let mut saw_other_file = false;
        for (i, e) in entries.iter().enumerate() {
            if !e.is_dir() && !inside_ogs_blob_folder(e.name().unwrap()) {
                last_other_file = i;
                saw_other_file = true;
            }
        }
        let mut ogs = 0;
        for (i, e) in entries.iter().enumerate() {
            if !e.is_dir() && inside_ogs_blob_folder(e.name().unwrap()) {
                ogs += 1;
                assert!(
                    !saw_other_file || i > last_other_file,
                    "{at} {}: an OGS member does not follow every other file",
                    e.name().unwrap()
                );
            }
        }
        ogs
    });
}

#[test]
#[ignore = "needs differential confirmation"]
fn concatenated_frames_accepted() {
    // libzstd concatenates frames and skips skippable frames by itself, and both read paths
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
    // streaming reader's decode context relies on WindowLogMax alone, and libzstd 1.5.7's
    // single-pass shortcut — which fires when a frame declares its content size and the
    // caller's buffer fits it — decodes into the caller's buffer before the window-sized
    // streaming allocation runs, so it accepts a declared window above the cap. Confirm what
    // Fusion's readers bound on a streaming read of such a frame.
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

    // A buffer fitting the declared content size takes the single-pass shortcut: the pinned
    // libzstd decodes into the caller's buffer before the window-sized streaming allocation,
    // so the oversized declared window is accepted and the frame decodes.
    let mut reader = archive.reader(e).unwrap();
    let mut big = vec![0u8; 4096];
    let n = reader.read(&mut big).unwrap();
    assert_eq!(&big[..n], &plain[..]);
}
