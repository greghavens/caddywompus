//! The deflate output must be byte-identical to stock zlib at level 6, window 15, memLevel 8,
//! default strategy. The expected bytes below were produced by stock zlib 1.3.1; zlib-ng and
//! the pure-Rust deflaters produce different bytes for the large vector.

use cw_zip::{DEFLATE_LEVEL, Deflater, Inflater, MEM_LEVEL, WINDOW_BITS, zlib_version};

fn hex(s: &str) -> Vec<u8> {
    (0..s.len())
        .step_by(2)
        .map(|i| u8::from_str_radix(&s[i..i + 2], 16).unwrap())
        .collect()
}

fn deflate(input: &[u8]) -> Vec<u8> {
    let mut out = Vec::new();
    Deflater::new().compress_into(input, &mut out).unwrap();
    out
}

/// 20,000 lines of loosely repetitive text (526,683 bytes).
fn text_vector() -> Vec<u8> {
    let mut data = Vec::new();
    for i in 0..20_000usize {
        let tail = &"abcdefgh"[..i % 9];
        data.extend_from_slice(
            format!("line {i}: value {} {tail}\n", (i * 7919) % 1000).as_bytes(),
        );
    }
    data
}

#[test]
fn parameters_are_fusions() {
    assert_eq!((DEFLATE_LEVEL, WINDOW_BITS, MEM_LEVEL), (6, 15, 8));
}

#[test]
fn linked_zlib_is_stock_zlib() {
    let version = zlib_version();
    assert!(
        version.starts_with('1'),
        "unexpected zlib version {version}"
    );
    assert!(
        !version.contains("ng"),
        "zlib-ng is linked ({version}); its deflate output differs from stock zlib"
    );
}

#[test]
fn small_vectors_match_stock_zlib() {
    assert_eq!(deflate(b""), hex("0300"));
    assert_eq!(deflate(b"Properties"), hex("0b28ca2f482d2ac94c2d0600"));
    assert_eq!(
        deflate(&b"abcabcabcabcabcabcabcabcabcabc\n".repeat(3)),
        hex("4b4c4a4ec48db8f0c811210d00")
    );
}

#[test]
fn large_vector_matches_stock_zlib() {
    let data = text_vector();
    assert_eq!(data.len(), 526_683);
    assert_eq!(crc32fast::hash(&data), 0x5a7a_7787);
    let packed = deflate(&data);
    // Stock zlib: 75,259 bytes, CRC-32 a17a1e2a. zlib-ng would give 75,187 bytes.
    assert_eq!(packed.len(), 75_259);
    assert_eq!(crc32fast::hash(&packed), 0xa17a_1e2a);
}

#[test]
fn deflater_and_inflater_are_reusable() {
    let mut deflater = Deflater::new();
    let mut inflater = Inflater::new();
    let data = text_vector();
    let mut first = Vec::new();
    deflater.compress_into(&data, &mut first).unwrap();
    // Appends after existing content, and a reused compressor gives the same bytes.
    let mut second = b"prefix".to_vec();
    deflater.compress_into(&data, &mut second).unwrap();
    assert_eq!(&second[6..], &first[..]);
    for _ in 0..2 {
        let mut back = b"x".to_vec();
        inflater
            .inflate_into(&first, data.len(), &mut back)
            .unwrap();
        assert_eq!(&back[1..], &data[..]);
    }
}

#[test]
fn inflater_rejects_bad_streams() {
    let data = text_vector();
    let packed = deflate(&data);
    let mut inflater = Inflater::new();
    let mut out = b"keep".to_vec();
    assert!(
        inflater
            .inflate_into(&packed[..packed.len() / 2], data.len(), &mut out)
            .is_err()
    );
    assert!(
        inflater
            .inflate_into(&packed, data.len() - 1, &mut out)
            .is_err()
    );
    assert!(
        inflater
            .inflate_into(&packed, data.len() + 1, &mut out)
            .is_err()
    );
    assert!(inflater.inflate_into(&[0xff; 16], 10, &mut out).is_err());
    assert_eq!(out, b"keep");
}
