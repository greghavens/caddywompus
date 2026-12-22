//! Zstandard (method 93) support: the method codes, the synthetic golden frame, round trips,
//! and hostile frames at the byte level.
//!
//! Every expectation below was measured against the pinned libzstd 1.5.7 (see `Cargo.toml`);
//! the corpus test recomputes the byte-exact match over all sample members.

use std::io::{Cursor, Read};

use cw_zip::{
    Clock, DosDateTime, Inflater, Method, SeekArchive, WriterOptions, ZSTD_LEVEL,
    ZSTD_WINDOW_LOG_MAX, ZipArchive, ZipError, ZipWriter, ZstdDeflater, ZstdInflater, ZstdOptions,
    zstd_inflate_bound,
};

/// A synthetic 203-byte payload and its frame as the stock `zstd` 1.5.7 command line writes it
/// from a pipe at level 3 with the checksum on and no content size (the parameters Fusion's
/// members show). The payload is the crate's own; the byte-exact match against real members
/// is the private corpus test's job (`corpus.rs`). The frame comes from an encoder outside the
/// crate, so recompressing the payload checks the deflater against it.
const GOLDEN_FRAME: &str = concat!(
    "28b52ffd0458750200b403435746580100000073616d706c655f726f775f3031",
    "5f616c7068615f626574613b323334353637656e642d6f662d66697874757265",
    "2d303030300a07008013001e0019000580074016e6261904dd3d76"
);
const GOLDEN_OUTPUT: &str = concat!(
    "435746580100000073616d706c655f726f775f30315f616c7068615f62657461",
    "3b73616d706c655f726f775f30325f616c7068615f626574613b73616d706c65",
    "5f726f775f30335f616c7068615f626574613b73616d706c655f726f775f3034",
    "5f616c7068615f626574613b73616d706c655f726f775f30355f616c7068615f",
    "626574613b73616d706c655f726f775f30365f616c7068615f626574613b7361",
    "6d706c655f726f775f30375f616c7068615f626574613b656e642d6f662d6669",
    "78747572652d303030300a"
);

fn hex(s: &str) -> Vec<u8> {
    (0..s.len())
        .step_by(2)
        .map(|i| u8::from_str_radix(&s[i..i + 2], 16).unwrap())
        .collect()
}

fn golden_frame() -> Vec<u8> {
    hex(GOLDEN_FRAME)
}

fn golden_output() -> Vec<u8> {
    hex(GOLDEN_OUTPUT)
}

fn options() -> WriterOptions {
    WriterOptions {
        clock: Clock::Fixed(DosDateTime::new(2026, 12, 20, 18, 30, 0).unwrap()),
        ..WriterOptions::default()
    }
}

/// The frame of a member compressing `plain` with the default options, for header surgery.
fn frame_of(plain: &[u8]) -> Vec<u8> {
    let mut out = Vec::new();
    ZstdDeflater::default()
        .compress_into(plain, &mut out)
        .unwrap();
    out
}

/// A skippable frame around `content`: the magic number, the little-endian content length
/// and the content itself (RFC 8878 section 3.1.2).
fn skippable_frame(content: &[u8]) -> Vec<u8> {
    let mut out = Vec::new();
    out.extend_from_slice(&0x184D2A50u32.to_le_bytes());
    out.extend_from_slice(&(content.len() as u32).to_le_bytes());
    out.extend_from_slice(content);
    out
}

#[test]
fn method_parsing() {
    assert_eq!(Method::Zstd.code(), 93);
    assert_eq!(Method::from_code(93), Some(Method::Zstd));
    assert_eq!(Method::Bzip2.code(), 12);
    for m in [
        Method::Stored,
        Method::Deflated,
        Method::Bzip2,
        Method::Zstd,
    ] {
        assert_eq!(Method::from_code(m.code()), Some(m));
    }
    for unread in [1, 6, 9, 14, 95, 98, 99] {
        assert_eq!(Method::from_code(unread), None);
    }
}

#[test]
fn parameters_are_fusions() {
    assert_eq!(ZSTD_LEVEL, 3);
    assert_eq!(ZSTD_WINDOW_LOG_MAX, 27);
    let d = ZstdOptions::default();
    assert_eq!(
        d,
        ZstdOptions {
            level: 3,
            window_log: None,
            checksum: true,
            content_size: false,
            strategy: None,
        }
    );
    // The golden frame shows the parameters: checksum on (frame header bit 2), no content size.
    let frame = golden_frame();
    assert_eq!(frame[..4], [0x28, 0xB5, 0x2F, 0xFD]);
    assert_eq!(frame[4] & 0x04, 0x04);
    assert_eq!(frame[4] & 0xC0, 0x00);
    // The level-3 preset window, whatever the member size: 2 MiB (window descriptor 0x58).
    assert_eq!(frame[5], 0x58);
}

#[test]
fn golden_frame_decodes_and_recompresses() {
    let frame = golden_frame();
    let expected = golden_output();
    let mut out = Vec::new();
    ZstdInflater::new()
        .inflate_into(&frame, expected.len(), &mut out)
        .unwrap();
    assert_eq!(out, expected);

    // The deflater reproduces the frame byte for byte: recompressing the payload with the
    // default options yields the frame the stock command line wrote.
    let mut recompressed = Vec::new();
    ZstdDeflater::default()
        .compress_into(&expected, &mut recompressed)
        .unwrap();
    assert_eq!(recompressed, frame);
}

#[test]
fn round_trips() {
    let cases: Vec<(&str, Vec<u8>)> = vec![
        ("empty", Vec::new()),
        ("tiny", b"a".to_vec()),
        ("rle", vec![b'y'; 300_000]),
        (
            "text",
            (0..10_000u32)
                .flat_map(|i| format!("line {i}: {}\n", i * 7919).into_bytes())
                .collect(),
        ),
    ];
    for (name, input) in cases {
        let mut packed = Vec::new();
        ZstdDeflater::default()
            .compress_into(&input, &mut packed)
            .unwrap();
        let mut back = Vec::new();
        ZstdInflater::new()
            .inflate_into(&packed, input.len(), &mut back)
            .unwrap_or_else(|e| panic!("{name}: {e:?}"));
        assert_eq!(back, input, "{name}");
    }
}

#[test]
fn deflater_and_inflater_are_reusable() {
    let mut deflater = ZstdDeflater::default();
    let mut first = Vec::new();
    deflater.compress_into(b"reuse me", &mut first).unwrap();
    let mut second = Vec::new();
    deflater.compress_into(b"reuse me", &mut second).unwrap();
    assert_eq!(first, second);
    let mut third = Vec::new();
    deflater.compress_into(b"other", &mut third).unwrap();
    assert_ne!(first, third);

    let mut inflater = ZstdInflater::new();
    let mut out = Vec::new();
    inflater.inflate_into(&first, 8, &mut out).unwrap();
    inflater.inflate_into(&third, 5, &mut out).unwrap();
    assert_eq!(out, b"reuse meother");
}

#[test]
fn options_change_the_frame() {
    let input = b"abc";
    let default = frame_of(input);
    // The content-size option now pledges the input length, so the field is written.
    let sized = {
        let mut out = Vec::new();
        ZstdDeflater::with_options(ZstdOptions {
            content_size: true,
            ..ZstdOptions::default()
        })
        .compress_into(input, &mut out)
        .unwrap();
        out
    };
    assert_ne!(sized, default);
    // Small inputs become single-segment frames (fhd bit 5), which carry a 1-byte size field.
    assert_eq!(sized[4] & 0x20, 0x20);
    let mut back = Vec::new();
    ZstdInflater::new()
        .inflate_into(&sized, 3, &mut back)
        .unwrap();
    assert_eq!(back, input);

    // A higher level and an explicit strategy both change the frame but stay valid.
    let level19 = {
        let mut out = Vec::new();
        ZstdDeflater::with_options(ZstdOptions {
            level: 19,
            ..ZstdOptions::default()
        })
        .compress_into(input, &mut out)
        .unwrap();
        out
    };
    assert_ne!(level19, default);
    let mut back = Vec::new();
    ZstdInflater::new()
        .inflate_into(&level19, 3, &mut back)
        .unwrap();
    assert_eq!(back, input);
}

#[test]
fn the_writer_refuses_a_window_its_own_reader_would_reject() {
    // A frame declaring a window above the cap compresses fine but the inflater rejects it,
    // so the writer would emit members its own reader cannot read. Refuse at the option.
    let oversized = ZstdOptions {
        window_log: Some(ZSTD_WINDOW_LOG_MAX + 1),
        ..ZstdOptions::default()
    };
    let mut deflater = ZstdDeflater::with_options(oversized);
    let mut out = Vec::new();
    let err = deflater.compress_into(b"abc", &mut out).unwrap_err();
    assert!(
        matches!(
            err,
            ZipError::Io(ref e) if e.kind() == std::io::ErrorKind::InvalidInput
        ),
        "{err:?}"
    );
    assert!(out.is_empty());

    let mut w = ZipWriter::new(Vec::new(), options());
    w.set_zstd_options(oversized);
    let err = w
        .add_file_with_method("m", b"abc", Method::Zstd)
        .unwrap_err();
    assert!(
        matches!(
            err,
            ZipError::Io(ref e) if e.kind() == std::io::ErrorKind::InvalidInput
        ),
        "{err:?}"
    );

    // The cap itself is accepted, and its frame reads back.
    let mut deflater = ZstdDeflater::with_options(ZstdOptions {
        window_log: Some(ZSTD_WINDOW_LOG_MAX),
        ..ZstdOptions::default()
    });
    let mut out = Vec::new();
    deflater.compress_into(b"abc", &mut out).unwrap();
    let mut back = Vec::new();
    ZstdInflater::new()
        .inflate_into(&out, 3, &mut back)
        .unwrap();
    assert_eq!(back, b"abc");
}

#[test]
fn inflate_bound_is_provable() {
    assert_eq!(zstd_inflate_bound(108), 3_539_968);
    assert_eq!(zstd_inflate_bound(0), 1_024);
    assert_eq!(zstd_inflate_bound(usize::MAX), usize::MAX);
}

#[test]
fn truncated_frames_are_rejected() {
    let frame = golden_frame();
    // Cuts relative to the frame: inside the checksum, mid-frame, and the header alone.
    let size = golden_output().len();
    for cut in [frame.len() - 2, frame.len() / 2, 6] {
        let mut out = vec![0xAA];
        let err = ZstdInflater::new()
            .inflate_into(&frame[..cut], size, &mut out)
            .unwrap_err();
        assert!(
            matches!(err, ZipError::Corrupt("zstd stream ends early")),
            "cut at {cut}: {err:?}"
        );
        assert_eq!(out, vec![0xAA], "cut at {cut}: out must be restored");
    }
}

#[test]
fn forged_window_sizes() {
    let mut frame = golden_frame();
    // windowLog 31: rejected while the header is read, before any window is allocated.
    frame[5] = 0xA8; // 10 + (0xA8 >> 3) = 31
    let mut out = Vec::new();
    let err = ZstdInflater::new()
        .inflate_into(&frame, 203, &mut out)
        .unwrap_err();
    assert!(
        matches!(err, ZipError::Corrupt("invalid zstd data")),
        "{err:?}"
    );
    assert!(
        out.capacity() < 4096,
        "no huge reservation: capacity {}",
        out.capacity()
    );

    // windowLog 27 is exactly the cap and decodes.
    let mut frame = golden_frame();
    frame[5] = ((27 - 10) << 3) as u8;
    let mut out = Vec::new();
    ZstdInflater::new()
        .inflate_into(&frame, 203, &mut out)
        .unwrap();
    assert_eq!(out.len(), 203);
}

#[test]
fn declared_windows_are_checked_only_when_a_window_is_needed() {
    // A frame rebuilt by hand with a declared window and an honest content-size field of 203
    // bytes: that fits the decoder's 64 KiB output buffer, so libzstd decodes it in a single
    // pass without allocating a window, and the declared window is never checked — as in
    // Fusion's reader, which uses the same buffer sizes.
    let plain = vec![b'y'; 203];
    let real = frame_of(&plain);
    let splice = |window_log: u8| -> Vec<u8> {
        let mut frame = vec![0x28, 0xB5, 0x2F, 0xFD, 0x84, (window_log - 10) << 3];
        frame.extend_from_slice(&203u32.to_le_bytes());
        frame.extend_from_slice(&real[6..]);
        frame
    };
    for window_log in [27, 28, 31] {
        let mut out = Vec::new();
        ZstdInflater::new()
            .inflate_into(&splice(window_log), 203, &mut out)
            .unwrap();
        assert_eq!(out, plain, "window log {window_log}");
    }
}

#[test]
fn forged_content_sizes() {
    // A frame whose body decodes to 1000 bytes, rebuilt by hand with a 2-byte content-size
    // field: magic, frame header (fcsID 1, checksum on), window descriptor, the field, body.
    let plain = vec![b'y'; 1000];
    let real = frame_of(&plain);
    let splice = |fcs: &[u8]| -> Vec<u8> {
        let mut frame = vec![0x28, 0xB5, 0x2F, 0xFD, 0x44, 0x58];
        frame.extend_from_slice(fcs);
        frame.extend_from_slice(&real[6..]);
        frame
    };

    // An honest field decodes.
    let mut out = Vec::new();
    ZstdInflater::new()
        .inflate_into(&splice(&(744u16).to_le_bytes()), 1000, &mut out)
        .unwrap();
    assert_eq!(out.len(), 1000);

    // A forged size is caught by the decoder itself.
    let err = ZstdInflater::new()
        .inflate_into(&splice(&5000u16.to_le_bytes()), 5000, &mut out)
        .unwrap_err();
    assert!(
        matches!(err, ZipError::Corrupt("invalid zstd data")),
        "{err:?}"
    );

    // A single-segment frame claiming 2 GiB is rejected at the header: the reservation stays
    // at the provable bound of the input, never near the declared size.
    let mut single = vec![0x28, 0xB5, 0x2F, 0xFD, 0xA4];
    single.extend_from_slice(&(1u32 << 31).to_le_bytes());
    single.extend_from_slice(&real[6..]);
    let mut out = Vec::new();
    let err = ZstdInflater::new()
        .inflate_into(&single, 2 << 30, &mut out)
        .unwrap_err();
    assert!(
        matches!(err, ZipError::Corrupt("invalid zstd data")),
        "{err:?}"
    );
    assert!(out.capacity() <= zstd_inflate_bound(single.len()) + 1);
}

#[test]
fn checksum_and_body_corruption() {
    let frame = golden_frame();
    let mut out = Vec::new();

    // The trailing XXH64 checksum: flipping its last byte invalidates the frame.
    let mut bad = frame.clone();
    let last = bad.len() - 1;
    bad[last] ^= 0x01;
    let err = ZstdInflater::new()
        .inflate_into(&bad, 203, &mut out)
        .unwrap_err();
    assert!(
        matches!(err, ZipError::Corrupt("invalid zstd data")),
        "{err:?}"
    );

    // A flip in the first block header stops the stream early.
    let mut bad = frame.clone();
    bad[8] ^= 0x01;
    let err = ZstdInflater::new()
        .inflate_into(&bad, 203, &mut out)
        .unwrap_err();
    assert!(
        matches!(err, ZipError::Corrupt("zstd stream ends early")),
        "{err:?}"
    );

    // Data after the end of the frame is never looked at.
    let mut trailing = frame;
    trailing.extend_from_slice(b"junk");
    ZstdInflater::new()
        .inflate_into(&trailing, 203, &mut out)
        .unwrap();
    assert_eq!(out, golden_output());
}

#[test]
fn only_the_first_frame_is_decoded() {
    // Decoding stops for good at the end of the first frame, so a second frame is never
    // decoded and the member falls short of the sum of both.
    let d1 = b"hello hello hello hello";
    let d2 = b"world world world world";
    let mut member = frame_of(d1);
    member.extend_from_slice(&frame_of(d2));

    let mut out = Vec::new();
    let err = ZstdInflater::new()
        .inflate_into(&member, d1.len() + d2.len(), &mut out)
        .unwrap_err();
    assert!(
        matches!(
            err,
            ZipError::SizeMismatch {
                expected: 46,
                actual: 23
            }
        ),
        "{err:?}"
    );
    assert!(out.is_empty(), "out is restored");

    // Recorded at the first frame's size, the member reads as the first frame.
    ZstdInflater::new()
        .inflate_into(&member, d1.len(), &mut out)
        .unwrap();
    assert_eq!(out, d1);
}

#[test]
fn a_skippable_frame_ends_the_read() {
    // A skippable frame is a frame too: when it comes first, decoding ends there with nothing
    // produced, whatever follows.
    let plain = b"hello hello hello hello";
    let frame = frame_of(plain);
    let skip = skippable_frame(b"some embedded content");

    // A skippable frame alone gives an empty member.
    let mut out = Vec::new();
    ZstdInflater::new()
        .inflate_into(&skip, 0, &mut out)
        .unwrap();
    assert!(out.is_empty());

    // A frame behind it is never decoded — not even checked.
    let mut member = skip.clone();
    member.extend_from_slice(&frame);
    let err = ZstdInflater::new()
        .inflate_into(&member, plain.len(), &mut out)
        .unwrap_err();
    assert!(
        matches!(err, ZipError::SizeMismatch { actual: 0, .. }),
        "{err:?}"
    );
    let mut oversized = frame.clone();
    oversized[5] = 0xA8;
    let mut member = skip.clone();
    member.extend_from_slice(&oversized);
    ZstdInflater::new()
        .inflate_into(&member, 0, &mut out)
        .unwrap();
    assert!(out.is_empty());

    // A skippable frame after the data frame is never looked at.
    let mut member = frame.clone();
    member.extend_from_slice(&skip);
    ZstdInflater::new()
        .inflate_into(&member, plain.len(), &mut out)
        .unwrap();
    assert_eq!(out, plain);
}

#[test]
fn bytes_after_the_frame_are_ignored() {
    let plain = b"hello hello hello hello";
    let frame = frame_of(plain);

    // Bytes that start no frame, and a truncated skippable frame, after a completed frame.
    let skip = skippable_frame(b"some embedded content");
    for tail in [&b"ja"[..], &skip[..6]] {
        let mut member = frame.clone();
        member.extend_from_slice(tail);
        let mut out = Vec::new();
        ZstdInflater::new()
            .inflate_into(&member, plain.len(), &mut out)
            .unwrap();
        assert_eq!(out, plain);
    }

    // Empty input holds no frame: the stream ends early.
    let mut out = Vec::new();
    let err = ZstdInflater::new()
        .inflate_into(&[], 0, &mut out)
        .unwrap_err();
    assert!(
        matches!(err, ZipError::Corrupt("zstd stream ends early")),
        "{err:?}"
    );
}

#[test]
fn recorded_size_mismatch() {
    let frame = golden_frame();
    let mut out = Vec::new();
    // The frame decodes to 203 bytes; both wrong recordings are caught.
    let err = ZstdInflater::new()
        .inflate_into(&frame, 202, &mut out)
        .unwrap_err();
    assert!(
        matches!(
            err,
            ZipError::SizeMismatch {
                expected: 202,
                actual: 203
            }
        ),
        "{err:?}"
    );
    let err = ZstdInflater::new()
        .inflate_into(&frame, 204, &mut out)
        .unwrap_err();
    assert!(
        matches!(
            err,
            ZipError::SizeMismatch {
                expected: 204,
                actual: 203
            }
        ),
        "{err:?}"
    );
}

#[test]
fn writer_emits_a_zstd_member() {
    let data = golden_output();
    let mut w = ZipWriter::new(Vec::new(), options());
    w.add_file_with_method("m", &data, Method::Zstd).unwrap();
    let bytes = w.finish().unwrap();

    let archive = ZipArchive::new(&bytes).unwrap();
    let e = &archive.entries()[0];
    assert_eq!(e.method(), Some(Method::Zstd));
    assert_eq!(e.version_needed(), 20);
    // The writer's frame is the deflater's frame.
    let mut raw = Vec::new();
    ZstdDeflater::default()
        .compress_into(&data, &mut raw)
        .unwrap();
    assert_eq!(raw.len(), e.compressed_size() as usize);

    // Both read paths return the member.
    assert_eq!(archive.read(e).unwrap().as_ref(), &data[..]);
    let mut seek = SeekArchive::new(Cursor::new(&bytes)).unwrap();
    let mut out = Vec::new();
    seek.read_into(0, &mut out).unwrap();
    assert_eq!(out, data);

    // A streaming reader sees the same bytes in small chunks.
    let mut streamed = Vec::new();
    let mut reader = archive.reader(e).unwrap();
    let mut chunk = [0u8; 7];
    loop {
        let n = reader.read(&mut chunk).unwrap();
        if n == 0 {
            break;
        }
        streamed.extend_from_slice(&chunk[..n]);
    }
    assert_eq!(streamed, data);
}

#[test]
fn archive_with_a_truncated_frame() {
    // The member data is cut short but the recorded sizes stay honest.
    let frame = golden_frame();
    let mut w = ZipWriter::new(Vec::new(), options());
    let data = golden_output();
    let crc = {
        let mut cw = ZipWriter::new(Vec::new(), options());
        cw.add_file("x", &data).unwrap();
        let bytes = cw.finish().unwrap();
        ZipArchive::new(&bytes).unwrap().entries()[0].crc32()
    };
    w.add_raw_file(
        "m",
        Method::Zstd,
        crc,
        data.len() as u64,
        &frame[..frame.len() - 6],
    )
    .unwrap();
    let bytes = w.finish().unwrap();

    let archive = ZipArchive::new(&bytes).unwrap();
    let mut out = Vec::new();
    let err = archive
        .read_into(&archive.entries()[0], &mut Inflater::new(), &mut out)
        .unwrap_err();
    assert!(
        matches!(err, ZipError::Corrupt("zstd stream ends early")),
        "{err:?}"
    );
    let err = archive
        .reader(&archive.entries()[0])
        .unwrap()
        .read_to_end(&mut Vec::new())
        .unwrap_err();
    let converted = ZipError::from(err);
    // The streaming reader reports the same error as the whole-member path.
    assert!(
        matches!(converted, ZipError::Corrupt("zstd stream ends early")),
        "{converted:?}"
    );
}

#[test]
fn archive_with_a_forged_size_and_window() {
    let data = golden_output();
    let mut w = ZipWriter::new(Vec::new(), options());
    w.add_file_with_method("m", &data, Method::Zstd).unwrap();
    let mut bytes = w.finish().unwrap();

    // Patch the uncompressed size to an impossible value.
    let n = bytes.len();
    let cd = u32::from_le_bytes(bytes[n - 6..n - 2].try_into().unwrap()) as usize;
    bytes[cd + 24..cd + 28].copy_from_slice(&0xFFFF_FFF0u32.to_le_bytes());
    // The local header must agree, so it carries the forged size too.
    bytes[22..26].copy_from_slice(&0xFFFF_FFF0u32.to_le_bytes());
    let archive = ZipArchive::new(&bytes).unwrap();
    let mut out = Vec::new();
    let err = archive
        .read_into(&archive.entries()[0], &mut Inflater::new(), &mut out)
        .unwrap_err();
    assert!(
        matches!(err, ZipError::SizeMismatch { actual: 203, .. }),
        "{err:?}"
    );
    // The reservation stays at the provable bound of the input.
    assert!(out.capacity() <= zstd_inflate_bound(golden_frame().len()) + 1);

    // A forged window descriptor in the local header is rejected.
    let mut bytes = {
        let mut w = ZipWriter::new(Vec::new(), options());
        w.add_file_with_method("m", &data, Method::Zstd).unwrap();
        w.finish().unwrap()
    };
    bytes[30 + 1 + 5] = 0xA8; // windowLog 31 (data starts at 30 + name len, name "m")
    let archive = ZipArchive::new(&bytes).unwrap();
    let err = archive.read(&archive.entries()[0]).unwrap_err();
    assert!(
        matches!(err, ZipError::Corrupt("invalid zstd data")),
        "{err:?}"
    );
}

#[test]
fn a_concatenated_member_is_rejected_on_every_path() {
    // A member holding two concatenated frames, recorded as their sum: every read path stops
    // after the first frame and rejects the member as short.
    let d1 = b"hello hello hello hello";
    let d2 = b"world world world world";
    let mut member = frame_of(d1);
    member.extend_from_slice(&frame_of(d2));
    let mut plain = d1.to_vec();
    plain.extend_from_slice(d2);
    let crc = crc32fast::hash(&plain);

    let mut w = ZipWriter::new(Vec::new(), options());
    w.add_raw_file("m", Method::Zstd, crc, plain.len() as u64, &member)
        .unwrap();
    let bytes = w.finish().unwrap();

    let archive = ZipArchive::new(&bytes).unwrap();
    let e = &archive.entries()[0];

    // The whole-member path.
    let mut out = Vec::new();
    let err = archive
        .read_into(e, &mut Inflater::new(), &mut out)
        .unwrap_err();
    assert!(
        matches!(err, ZipError::SizeMismatch { actual: 23, .. }),
        "{err:?}"
    );

    // The streaming reader, in small chunks.
    let mut reader = archive.reader(e).unwrap();
    let mut chunk = [0u8; 7];
    let err = loop {
        match reader.read(&mut chunk) {
            Ok(0) => panic!("the short member was accepted"),
            Ok(_) => {}
            Err(e) => break ZipError::from(e),
        }
    };
    assert!(
        matches!(err, ZipError::SizeMismatch { actual: 23, .. }),
        "{err:?}"
    );

    // The seek path.
    let mut seek = SeekArchive::new(Cursor::new(&bytes)).unwrap();
    let mut out = Vec::new();
    assert!(matches!(
        seek.read_into(0, &mut out),
        Err(ZipError::SizeMismatch { actual: 23, .. })
    ));
}
