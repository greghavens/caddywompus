//! Save versions: the header fields new headers take from the target kernel, the kernel's
//! header checks, the integer-format detection of the magics that do not fix it, and what the
//! full version decides (header block, history bit, magic, marker word).

use cw_sab::format::MAGIC_LEN;
use cw_sab::header::{
    CURRENT_FORMAT_REVISION, FALLBACK_HISTORY_UNITS, HISTORY_FLAG, Header, REVISION_MASK,
    format_revision_for_major, format_revision_for_version, full_version, history_units,
    save_version,
};
use cw_sab::{Endian, ErrorKind, Format, Magic, Restore, SabFile, Token, Writer};

/// Writes the header `Header::fusion` builds for `kernel` and returns the serialized version,
/// flags and units fields, read straight from the bytes (`ASM BinaryFile4` layout: version at
/// 15, flags at 27, units the first of the three trailing double tokens).
fn serialized_fields(kernel: &str, history: bool) -> (i32, i32, f64) {
    let header = Header::fusion(kernel, "", 1, history).unwrap();
    let bytes = Writer::for_header(&header).unwrap().into_inner();
    assert_eq!(bytes.len(), header.encoded_len());
    let int_at = |at: usize| i32::from_le_bytes(bytes[at..at + 4].try_into().unwrap());
    let units_at = bytes.len() - 3 * 9;
    let units = f64::from_le_bytes(bytes[units_at + 1..units_at + 9].try_into().unwrap());
    (int_at(15), int_at(27), units)
}

#[test]
fn the_format_revision_comes_from_the_kernel_major() {
    for (version, revision) in [
        (20999, 0),
        (21000, 2),
        (21100, 5),
        (21200, 13),
        (21300, 9),
        (21400, 4),
        (21500, 12),
        (21600, 4),
        (21700, 2),
        (21800, 6),
        (21900, 4),
        (22000, 2),
        (22200, 2),
        (22300, 2),
        (22400, 1),
        (22500, 3),
        (22600, 2),
        (22700, 2),
        (22800, 1),
        (22910, 1),
        (23100, 1),
        (23200, 1),
    ] {
        assert_eq!(
            format_revision_for_version(version),
            Some(revision),
            "{version}"
        );
    }
    assert_eq!(format_revision_for_major(233), None);
    assert_eq!(format_revision_for_version(23300), None);
    assert_eq!(format_revision_for_version(-1), None);
}

/// Kernel 228.x has not been seen in a saved file; the kernel's table gives it revision 1,
/// the value of every later kernel: flags 2 without history and 3 with.
#[test]
fn revision_for_kernel_228() {
    let header = Header::fusion("ASM 228.0.0.65535 NT", "", 0, false).unwrap();
    assert_eq!(header.format_revision(), CURRENT_FORMAT_REVISION);
    let bytes = Writer::for_header(&header).unwrap().into_inner();
    assert_eq!(&bytes[..15], b"ASM BinaryFile4");
    assert_eq!(&bytes[15..19], &[0x10, 0x59, 0, 0]);
    assert_eq!(&bytes[19..23], &[0, 0, 0, 0]);
    assert_eq!(&bytes[27..31], &[2, 0, 0, 0]);
    assert_eq!(serialized_fields("ASM 228.7.0.65535 NT", true).1, 3);
}

#[test]
fn writer_header_fields_follow_the_target_kernel() {
    // The current build's kernel: flags 2 / 3, history units 80.0.
    assert_eq!(
        serialized_fields("ASM 232.8.1.65535 NT", false),
        (23200, 2, 10.0)
    );
    assert_eq!(
        serialized_fields("ASM 232.8.1.65535 NT", true),
        (23200, 3, 80.0)
    );
    // The sample corpus kernel: Fusion saves with minor 0, so 229.10 writes 22900.
    assert_eq!(
        serialized_fields("ASM 229.10.0.65535 NT", false),
        (22900, 2, 10.0)
    );
    assert_eq!(
        serialized_fields("ASM 229.10.0.65535 NT", true),
        (22900, 3, 100.0)
    );
    // The shipped samples' kernels: flags 4 / 5.
    assert_eq!(
        serialized_fields("ASM 227.3.1.65535 NT", false),
        (22700, 4, 10.0)
    );
    assert_eq!(
        serialized_fields("ASM 227.3.1.65535 NT", true),
        (22700, 5, 30.0)
    );
    assert_eq!(
        serialized_fields("ASM 227.2.0.65535 NT", true),
        (22700, 5, 20.0)
    );
    assert_eq!(
        serialized_fields("ASM 226.3.0.65535 OSX", true),
        (22600, 5, 30.0)
    );
    // 224 and 225 break the order of the table.
    assert_eq!(serialized_fields("ASM 224.1.0 NT", true).1, 3);
    assert_eq!(serialized_fields("ASM 225.1.0 NT", true).1, 7);

    // The history bit (bit 0) stays independent of the revision field.
    let with_history = Header::fusion("ASM 232.8.1.65535 NT", "", 0, true).unwrap();
    assert_eq!(with_history.format_revision(), CURRENT_FORMAT_REVISION);
    assert_eq!(with_history.flags & !REVISION_MASK, HISTORY_FLAG);
    assert_eq!(with_history.full_version(), 2_320_001);
}

#[test]
fn old_kernels_take_the_legacy_magic_and_drop_what_their_version_lacks() {
    // 210: version 21000 carries revision 2, but a save for it writes no revision bits (the
    // save version, 2,100,000, is not above the threshold); legacy magic, `ACIS` markers.
    let h = Header::fusion("ASM 210.4.0 NT", "", 1, true).unwrap();
    assert_eq!((h.magic, h.version, h.flags), (Magic::Legacy, 21000, 1));
    let plain = Header::fusion("ASM 210.0.0.0 NT", "", 1, false).unwrap();
    assert_eq!(plain.flags, 0);
    let bytes = Writer::for_header(&h).unwrap().into_inner();
    assert_eq!(&bytes[..15], b"ACIS BinaryFile");
    assert_eq!(&bytes[15..19], &[0x08, 0x52, 0, 0]);
    assert_eq!(&bytes[27..31], &[1, 0, 0, 0]);
    assert_eq!(h.marker_word(), b"ACIS");
    // 218: legacy magic but `ASM` markers; 219: the `ASM` magic.
    let h = Header::fusion("ASM 218.0.0 NT", "", 1, false).unwrap();
    assert_eq!(
        (h.magic, h.flags, h.marker_word()),
        (Magic::Legacy, 12, &b"ASM"[..])
    );
    let h = Header::fusion("ASM 219.0.0 NT", "", 1, false).unwrap();
    assert_eq!((h.magic, h.flags), (Magic::ASM4, 8));
    // 208: no revision, only the history bit.
    let h = Header::fusion("ASM 208.0.0 NT", "", 1, true).unwrap();
    assert_eq!(
        (h.version, h.flags, h.full_version()),
        (20800, 1, 2_080_000)
    );
    // 7.0: version 700, no revision; the history bit from full version 10700 on.
    let h = Header::fusion("ASM 7.0", "", 1, true).unwrap();
    assert_eq!((h.version, h.flags, h.full_version()), (700, 1, 70_000));
    // Version 1.5: no header block below full version 20000.
    let h = Header {
        version: 150,
        ..Header::fusion("ASM 7.0", "", 1, true).unwrap()
    };
    assert_eq!(h.full_version(), 15_000);
    assert!(!h.has_block());
    assert_eq!(h.encoded_len(), 15 + 16);
    let mut w = Writer::for_header(&h).unwrap();
    w.record([&b"body"[..]], [Token::Pointer(-1)]).unwrap();
    w.end_marker(h.marker_word()).unwrap();
    let bytes = w.into_inner();
    assert_eq!(
        bytes[31], 0x0d,
        "the first record follows the four integers"
    );
    let file = SabFile::parse(&bytes, Restore::FUSION_HISTORY).unwrap();
    assert!(!file.header().has_block());
    assert_eq!(file.header().product_id.bytes, b"");
    assert_eq!(file.to_vec().unwrap(), bytes);
    let h = Header::fusion("ASM 2.0", "", 1, true).unwrap();
    assert_eq!((h.flags, h.has_block()), (1, true));
}

#[test]
fn save_versions_follow_the_kernel_rules() {
    // Majors 220 to 222 store minor 0; from 223 a minor up to 8 is stored as 0, a larger one
    // is kept within the major's range.
    assert_eq!(save_version(220, 3), Ok(22000));
    assert_eq!(save_version(227, 8), Ok(22700));
    assert_eq!(save_version(229, 10), Ok(22910));
    assert_eq!(save_version(223, 23), Ok(22323));
    for (major, minor) in [(220, 4), (227, 9), (229, 11), (223, 24), (232, 9)] {
        assert_eq!(
            save_version(major, minor).unwrap_err().kind,
            ErrorKind::UnsupportedVersion(major * 100 + minor),
            "{major}.{minor}"
        );
    }
    // 208 to 219: no limit, minor kept; a minor of 100 or more spills into the major.
    assert_eq!(save_version(208, 0), Ok(20800));
    assert_eq!(save_version(215, 99), Ok(21599));
    assert_eq!(save_version(215, 100), Ok(21600));
    assert_eq!(format_revision_for_version(21599), Some(12));
    // 0.0 is the current kernel.
    assert_eq!(save_version(0, 0), Ok(23200));
    // Old kernels.
    assert_eq!(save_version(1, 5), Ok(105));
    assert_eq!(save_version(3, 1), Ok(301));
    assert_eq!(save_version(7, 0), Ok(700));
    for (major, minor) in [
        (0, 1),
        (1, 4),
        (1, 9),
        (3, 2),
        (7, 1),
        (8, 0),
        (207, 0),
        (233, 0),
    ] {
        assert!(save_version(major, minor).is_err(), "{major}.{minor}");
    }
    assert!(save_version(-1, 0).is_err() && save_version(227, -1).is_err());
}

#[test]
fn history_units_value() {
    assert_eq!(history_units(b"ASM 227.2.0.65535 NT"), 20.0);
    assert_eq!(history_units(b"ASM 227.3.1.65535 NT"), 30.0);
    assert_eq!(history_units(b"ASM 226.3.0.65535 OSX"), 30.0);
    assert_eq!(history_units(b"ASM 229.10.0.65535 NT"), 100.0);
    assert_eq!(history_units(b"ASM 232.8.1.65535 NT"), 80.0);
    for odd in [
        &b""[..],
        b"ASM 232",
        b"ASM 232.",
        b"ASM 232.x",
        b"ASM 232.8x.1",
        b"ACIS 232.8.1",
        b"ASM 232.1234567890.1",
    ] {
        assert_eq!(
            history_units(odd),
            FALLBACK_HISTORY_UNITS,
            "{}",
            odd.escape_ascii()
        );
    }
    assert_eq!(history_units(b"ASM 9.4"), 40.0);
    assert_eq!(history_units(b"ASM 232.8 NT"), 80.0);
}

#[test]
fn stored_header_fields_survive_a_round_trip() {
    for (kernel, flags, units) in [
        ("ASM 232.8.1.65535 NT", 3, 80.0),
        ("ASM 232.8.1.65535 NT", 5, 30.0),
        ("ASM 227.3.1.65535 NT", 3, 100.0),
        ("ASM 227.3.1.65535 NT", 5, 30.0),
    ] {
        let stored = Header {
            flags,
            units,
            ..Header::fusion(kernel, "", 1, true).unwrap()
        };
        let bytes = Writer::for_header(&stored).unwrap().into_inner();
        let (back, _) = Header::parse(&bytes).unwrap();
        assert!(back.bit_eq(&stored), "{kernel} flags {flags}");
        assert_eq!(
            Writer::for_header(&back).unwrap().into_inner(),
            bytes,
            "{kernel} flags {flags}"
        );
    }
}

/// A header: `magic` then the four integers in `format`, then a header block.
fn raw_header(magic: &[u8], format: Format, ints: [i64; 4]) -> Vec<u8> {
    let mut w = Writer::new(format);
    w.raw(magic);
    let mut out = w.into_inner();
    for v in ints {
        let b = match (format.width(), format.endian()) {
            (4, Endian::Little) => (v as i32).to_le_bytes().to_vec(),
            (4, Endian::Big) => (v as i32).to_be_bytes().to_vec(),
            (_, Endian::Little) => v.to_le_bytes().to_vec(),
            (_, Endian::Big) => v.to_be_bytes().to_vec(),
        };
        out.extend_from_slice(&b);
    }
    let mut w = Writer::with_buffer(out, format);
    for s in ["caddywompus", "ASM 227.3.1.65535 NT", ""] {
        w.token(&Token::Str(s.into())).unwrap();
    }
    for v in [10.0, 1e-6, 1e-10] {
        w.token(&Token::Double(v)).unwrap();
    }
    w.into_inner()
}

#[test]
fn the_header_integers_must_pass_the_kernel_checks() {
    let good = [22700, 0, 1, 4];
    Header::parse(&raw_header(b"ASM BinaryFile4", Format::LE4, good)).unwrap();
    for (ints, why) in [
        ([0, 0, 1, 4], "version"),
        ([32001, 0, 1, 4], "version"),
        ([22700, 0, 1, 200], "flags"),
        ([22700, 0, 1, -1], "flags"),
        ([22000, 0, 1, 1], "revision"),
        ([22700, 1 << 28, 1, 4], "count"),
        ([22700, 0, -1, 4], "count"),
    ] {
        let e = Header::parse(&raw_header(b"ASM BinaryFile4", Format::LE4, ints)).unwrap_err();
        assert!(matches!(e.kind, ErrorKind::BadHeader(_)), "{why}: {e:?}");
    }
    // Below version 22000 the flags need no revision.
    Header::parse(&raw_header(
        b"ASM BinaryFile4",
        Format::LE4,
        [21900, 0, 1, 1],
    ))
    .unwrap();
    // On 8-byte streams each integer must fit 32 bits, or the header fails.
    let e = Header::parse(&raw_header(
        b"ASM BinaryFile8",
        Format::LE8,
        [1 << 32, 0, 1, 4],
    ))
    .unwrap_err();
    assert_eq!(
        (e.kind, e.offset),
        (
            ErrorKind::BadHeader("header integer outside the 32-bit range"),
            MAGIC_LEN
        )
    );
    assert_eq!(e.kind.restore_code(), Some(58000));
}

#[test]
fn the_full_version_must_be_one_the_kernel_reads() {
    // Each failure has its own code: too old, then the old range the kernel does not read,
    // then newer than the kernel.
    for (ints, kind, code) in [
        (
            [23209, 0, 1, 4],
            ErrorKind::SaveVersionTooNew(2_320_902),
            65005,
        ),
        (
            [23300, 0, 1, 2],
            ErrorKind::SaveVersionTooNew(2_330_001),
            65005,
        ),
        (
            [800, 0, 1, 0],
            ErrorKind::IncompatibleSaveVersion(80_000),
            65006,
        ),
        (
            [20799, 0, 1, 0],
            ErrorKind::IncompatibleSaveVersion(2_079_900),
            65006,
        ),
        ([104, 0, 1, 0], ErrorKind::SaveVersionTooOld(10_400), 65003),
        ([1, 0, 1, 0], ErrorKind::SaveVersionTooOld(100), 65003),
        // Without a record count, 1.05 fails the header: it wrote no end marker.
        (
            [105, 0, 1, 0],
            ErrorKind::BadHeader("no record count before version 1.06"),
            58000,
        ),
    ] {
        let e = Header::parse(&raw_header(b"ASM BinaryFile4", Format::LE4, ints)).unwrap_err();
        assert_eq!(e.kind, kind, "{ints:?}");
        assert_eq!(e.kind.restore_code(), Some(code), "{ints:?}");
    }
    for ints in [
        [23200, 0, 1, 3],
        [20800, 0, 1, 0],
        [799, 0, 1, 0],
        [105, 3, 1, 0],
    ] {
        Header::parse(&raw_header(b"ASM BinaryFile4", Format::LE4, ints)).unwrap();
    }
    assert_eq!(full_version(20999, 4), 2_099_900);
    assert_eq!(full_version(21000, 4), 2_100_002);
}

#[test]
fn magics_without_a_digit_detect_their_integer_format() {
    let be4 = Format::new(4, Endian::Big).unwrap();
    let be8 = Format::new(8, Endian::Big).unwrap();
    let ints = [22700, 0, 1, 4];
    for magic in [
        &b"ACIS BinaryFile"[..],
        b"ASM BinaryFile7",
        b"ASM BinaryFile ",
    ] {
        for format in [Format::LE4, be4, Format::LE8, be8] {
            let bytes = raw_header(magic, format, ints);
            let (h, end) = Header::parse(&bytes).unwrap();
            assert_eq!(h.format, format, "{} {format:?}", magic.escape_ascii());
            assert_eq!(
                (h.version, h.record_count, h.entity_count, h.flags),
                (22700, 0, 1, 4)
            );
            assert_eq!(end, bytes.len());
            assert_eq!(Writer::for_header(&h).unwrap().into_inner(), bytes);
        }
    }
    // A 4-byte reading that also passes as 8-byte little-endian is taken as 8-byte when the
    // 8-byte header is valid: version 21900, 0 records, flags 0 read as 4-byte would be
    // (21900, 0, 1, 0), but as 8-byte the four values are (21900, 1, 3, 1).
    let mut tricky = b"ACIS BinaryFile".to_vec();
    for w in [21900u32, 0, 1, 0, 3, 0, 1, 0] {
        tricky.extend_from_slice(&w.to_le_bytes());
    }
    tricky.extend_from_slice(&raw_header(b"", Format::LE8, [0; 4])[32..]);
    let (h, end) = Header::parse(&tricky).unwrap();
    assert_eq!(h.format, Format::LE8);
    assert_eq!(
        (h.version, h.record_count, h.entity_count, h.flags),
        (21900, 1, 3, 1)
    );
    assert_eq!(end, tricky.len());
    // When the 8-byte reading fails its check, the 4-byte one stands: here the 8-byte flags
    // would be 300.
    let mut back = b"ACIS BinaryFile".to_vec();
    for w in [21900u32, 0, 1, 0, 3, 0, 300, 0] {
        back.extend_from_slice(&w.to_le_bytes());
    }
    let e = Header::parse(&back).unwrap_err();
    // 4-byte: (21900, 0, 1, 0), whose block then starts with the byte 3, the tag of a short
    // integer: the product id's string read fails with the integer mismatch.
    assert_eq!((e.kind, e.offset), (ErrorKind::MissingInteger, 31));
    // An 8-byte value whose high word is set reads as -1 and fails the check, so the 4-byte
    // reading stands here too.
    let mut high = b"ACIS BinaryFile".to_vec();
    for w in [21900u32, 0, 1, 0, 3, 1, 1, 0] {
        high.extend_from_slice(&w.to_le_bytes());
    }
    assert_eq!(Header::parse(&high).unwrap_err().offset, 31);
    // Nothing fits.
    let mut none = b"ASM BinaryFileX".to_vec();
    for w in [0xffff_ffffu32, 7, 7, 7] {
        none.extend_from_slice(&w.to_le_bytes());
    }
    assert!(matches!(
        Header::parse(&none).unwrap_err().kind,
        ErrorKind::BadHeader(_)
    ));
    assert_eq!(
        Header::parse(b"ACIS BinaryFile\x01\x02").unwrap_err().kind,
        ErrorKind::BadHeader("data ends inside the header")
    );
}

#[test]
fn resolutions_other_than_the_kernels_warn() {
    let h = Header::fusion("ASM 227.3.1.65535 NT", "", 1, false).unwrap();
    assert!(!h.tolerance_mismatch());
    // Exactly the limit away does not warn; more does, for either resolution.
    let limit = cw_sab::header::TOLERANCE_MISMATCH_LIMIT;
    for (resabs, resnor, warns) in [
        (h.resabs + 1e-12, h.resnor, false),
        (h.resabs + 2e-11, h.resnor, true),
        (h.resabs, h.resnor - 2e-11, true),
        (h.resabs, h.resnor + limit / 2.0, false),
    ] {
        let other = Header {
            resabs,
            resnor,
            ..h
        };
        assert_eq!(other.tolerance_mismatch(), warns, "{resabs:e} {resnor:e}");
    }
    assert_eq!(cw_sab::header::TOLERANCE_MISMATCH_CODE, 65014);
    // Without the block there is nothing to compare.
    let old = Header {
        version: 199,
        flags: 0,
        ..h
    };
    assert!(!old.has_block());
    assert!(!Header { resabs: 1.0, ..old }.tolerance_mismatch());
}

#[test]
fn save_dates_take_the_local_time_and_stop_after_the_year_3000() {
    use cw_sab::header::{LAST_DATED_TIME, save_date};
    assert_eq!(save_date(0, 0), "Thu Jan 01 00:00:00 1970");
    assert_eq!(save_date(951_782_400, 0), "Tue Feb 29 00:00:00 2000");
    assert_eq!(save_date(1_798_000_000, 0), "Wed Dec 23 04:26:40 2026");
    // Five hours west of UTC: the local time is earlier, the day changes.
    assert_eq!(
        save_date(1_798_000_000, -18_000),
        "Tue Dec 22 23:26:40 2026"
    );
    assert_eq!(save_date(LAST_DATED_TIME, 0), "Wed Dec 31 23:59:59 3000");
    assert_eq!(save_date(LAST_DATED_TIME, 0).len(), 24);
    // Times that cannot be formatted give an empty date.
    assert_eq!(save_date(-1, 0), "");
    assert_eq!(save_date(LAST_DATED_TIME + 1, 0), "");
}
