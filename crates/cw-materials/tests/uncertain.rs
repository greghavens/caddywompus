//! Ignored pins for the open items recorded in `UNCERTAIN.md`.
//!
//! Run with `cargo test -p cw-materials -- --ignored`. Pins backed by the shipped sample
//! libraries need `CW_TEST_SPDC_DIR` and skip (early return) when it is unset; the rest run
//! anywhere. Each pin encodes the current best understanding so a differential run against
//! Fusion, a different sample set, or a matching zlib backend confirms or refutes it.

mod common;

use cw_materials::spd;
use std::fs;

use common::{samples, short};

/// Recompress `payload` with the crate's zlib backend at the given level.
fn recompress(payload: &[u8], level: u32) -> Vec<u8> {
    use flate2::{Compression, write::ZlibEncoder};
    use std::io::Write;
    let mut enc = ZlibEncoder::new(Vec::new(), Compression::new(level));
    enc.write_all(payload).expect("write to Vec");
    enc.finish().expect("finish zlib")
}

/// Inflate a stored zlib stream.
fn reinflate(stored: &[u8]) -> Vec<u8> {
    use flate2::read::ZlibDecoder;
    use std::io::Read;
    let mut dec = ZlibDecoder::new(stored);
    let mut out = Vec::new();
    dec.read_to_end(&mut out).expect("inflate");
    out
}

/// U-SP-1 (compression variants): no stock zlib level reproduces any `library.spdc` stream.
///
/// Every stored stream carries CMF `78 01` (FLEVEL 0), unlike prism's `78 9c`, and recompressing
/// the inflated payload at any level 0–9 never yields the stored bytes. If a future backend or
/// sample set changes this, the differential run refutes the entry and the writer can claim
/// byte-exact reproduction of that file.
#[test]
#[ignore = "needs differential confirmation"]
fn library_spdc_streams_not_reproducible_by_stock_zlib() {
    let Some((root, paths)) = samples() else {
        return;
    };
    for path in &paths {
        let base = path.file_name().unwrap().to_string_lossy().into_owned();
        if base != "library.spdc" {
            continue;
        }
        let bytes = fs::read(path).unwrap();
        let file = spd::read(&bytes).unwrap();
        for seg in &file.segments {
            let where_ = short(&root, path);
            assert_eq!(
                seg.stored[0..2],
                [0x78, 0x01],
                "{where_}: {} CMF byte",
                seg.name
            );
            for level in 0u32..=9 {
                assert_ne!(
                    recompress(&seg.payload, level),
                    seg.stored,
                    "{where_}: {} reproduced by stock zlib level {level}",
                    seg.name
                );
            }
        }
    }
}

/// U-SP-2 (compression variants): `prism_library.spdc` is byte-reproducible only by the zlib
/// build that produced it (stock 1.3.x at level 6); with any other backend the streams differ
/// but the payloads must survive the cycle.
///
/// Holds for either backend: on a zlib 1.3.x backend the recompression equals the stored bytes;
/// on any other backend it differs, and the semantic equivalence (payload survives
/// recompress→reinflate) is asserted instead.
#[test]
#[ignore = "needs differential confirmation"]
fn prism_byte_identity_depends_on_linked_zlib() {
    let Some((root, paths)) = samples() else {
        return;
    };
    for path in &paths {
        let base = path.file_name().unwrap().to_string_lossy().into_owned();
        if base != "prism_library.spdc" {
            continue;
        }
        let bytes = fs::read(path).unwrap();
        let file = spd::read(&bytes).unwrap();
        for seg in &file.segments {
            let recompressed = recompress(&seg.payload, 6);
            if recompressed == seg.stored {
                // The linked zlib reproduces the file exactly (the stock 1.3.x case).
                continue;
            }
            // A different zlib build: the stored stream differs, but the payload must survive
            // the recompress→reinflate cycle unchanged.
            assert_eq!(
                reinflate(&recompressed),
                seg.payload,
                "{}: {} payload survives on a non-1.3.x backend",
                short(&root, path),
                seg.name
            );
        }
    }
}

/// U-SP-3 (schema version gap): `0x00010000` is the only observed container version, and the
/// translator's rejection rule (nonzero low 16 version bits) holds for synthetic containers.
#[test]
#[ignore = "needs differential confirmation"]
fn only_version_1_0_observed_and_low_bits_rejected() {
    // The rejection rule, on a synthetic container (no sample needed).
    let payload = b"low-bit-rejection-check";
    let mut data = spd::write(
        &[spd::WriteSegment {
            name: "__spd_binaries__.xml",
            payload,
            dsize: payload.len() as u64,
        }],
        &spd::WriterOptions::default(),
    );
    assert_eq!(spd::parse_header(&data).unwrap().version, 0x0001_0000);
    data[4] |= 1;
    assert!(matches!(
        spd::parse_header(&data),
        Err(spd::SpdError::UnsupportedVersion(_))
    ));

    // The observed versions: both shipped libraries are `0x00010000`.
    let Some((root, paths)) = samples() else {
        return;
    };
    for path in &paths {
        let bytes = fs::read(path).unwrap();
        let header = spd::parse_header(&bytes).unwrap();
        assert_eq!(
            header.version,
            0x0001_0000,
            "{}: container version",
            short(&root, path)
        );
    }
}
