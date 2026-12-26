//! Benchmarks of tokenizing, parsing and writing binary body streams.
//!
//! The synthetic stream mimics a body (topology records full of pointers, geometry with
//! positions and vectors, custom attributes with strings). When `CW_TEST_F3D_DIR` is set, the
//! largest `.smb`/`.smbh` member of the sample archives under it is benchmarked as well.

use std::hint::black_box;
use std::path::{Path, PathBuf};

use criterion::{Criterion, Throughput, criterion_group, criterion_main};
use cw_sab::{Header, Item, Restore, SabFile, Token, Tokenizer, Writer};

/// A synthetic stream of about 1.5 MB.
fn synthetic() -> Vec<u8> {
    let header =
        Header::fusion("ASM 227.3.1.65535 NT", "Sun Dec 20 18:30:00 2026", 2, false).unwrap();
    let mut w = Writer::for_header(&header).unwrap();
    w.record(
        [&b"asmheader"[..]],
        [
            Token::Pointer(-1),
            Token::Int(-1),
            Token::Str("227.3.1.65535".into()),
        ],
    )
    .unwrap();
    for i in 0..10_000i64 {
        let p = |k: i64| Token::Pointer((i * 7 + k) % 10_000);
        w.record(
            [&b"coedge"[..]],
            [
                Token::Pointer(-1),
                Token::Int(-1),
                Token::Pointer(-1),
                p(1),
                p(2),
                p(3),
                p(4),
                Token::Bool(i % 2 == 0),
                p(5),
                Token::Pointer(-1),
            ],
        )
        .unwrap();
        w.record(
            [&b"straight"[..], b"curve"],
            [
                Token::Pointer(-1),
                Token::Int(-1),
                Token::Pointer(-1),
                Token::Position([i as f64, 0.5, -1.25]),
                Token::Vector([0.0, 0.0, 1.0]),
                Token::SubtypeOpen,
                Token::Ident(b"nullbs"),
                Token::SubtypeClose,
                Token::Double(1.0),
                Token::Bool(false),
            ],
        )
        .unwrap();
        if i % 4 == 0 {
            w.record(
                [&b"ATTRIB_CUSTOM"[..], b"attrib"],
                [
                    Token::Pointer(-1),
                    Token::Int(-1),
                    p(6),
                    Token::Pointer(-1),
                    p(7),
                    Token::Str("Timestamp_attrib_def".into()),
                    Token::Int(1),
                    Token::Double(1.6e15),
                ],
            )
            .unwrap();
        }
    }
    w.end_marker(header.marker_word()).unwrap();
    w.into_inner()
}

fn collect(dir: &Path, out: &mut Vec<PathBuf>) {
    let Ok(entries) = std::fs::read_dir(dir) else {
        return;
    };
    for entry in entries.flatten() {
        let path = entry.path();
        if path.is_dir() {
            collect(&path, out);
        } else if path
            .extension()
            .is_some_and(|e| e.eq_ignore_ascii_case("f3d"))
        {
            out.push(path);
        }
    }
}

/// The largest binary body member of the sample archives, if they are available.
fn largest_sample() -> Option<Vec<u8>> {
    let root = std::env::var_os("CW_TEST_F3D_DIR")?;
    let mut archives = Vec::new();
    collect(Path::new(&root), &mut archives);
    let mut best: Option<Vec<u8>> = None;
    for path in archives {
        let Ok(bytes) = std::fs::read(&path) else {
            continue;
        };
        let Ok(archive) = cw_zip::ZipArchive::new(&bytes) else {
            continue;
        };
        for entry in archive.entries() {
            let is_body = entry
                .name()
                .is_some_and(|n| n.ends_with(".smb") || n.ends_with(".smbh"));
            if is_body
                && best
                    .as_ref()
                    .is_none_or(|b| (b.len() as u64) < entry.size())
                && let Ok(data) = archive.read(entry)
            {
                best = Some(data.into_owned());
            }
        }
    }
    best
}

fn bench_stream(c: &mut Criterion, name: &str, data: &[u8]) {
    let file = SabFile::parse(data, Restore::FUSION_HISTORY).unwrap();
    let mut g = c.benchmark_group(name);
    g.throughput(Throughput::Bytes(data.len() as u64));

    g.bench_function("tokenize", |b| {
        b.iter(|| {
            let mut n = 0usize;
            for token in file.tokens() {
                black_box(token.unwrap());
                n += 1;
            }
            n
        });
    });
    g.bench_function("skip", |b| {
        b.iter(|| {
            let mut t = Tokenizer::at(data, file.body_offset(), file.format());
            let mut n = 0usize;
            while t.skip_token().unwrap().is_some() {
                n += 1;
            }
            n
        });
    });
    g.bench_function("parse", |b| {
        b.iter(|| SabFile::parse(black_box(data), Restore::FUSION_HISTORY).unwrap())
    });
    g.bench_function("records", |b| {
        b.iter(|| {
            let mut n = 0usize;
            for r in file.records() {
                black_box(r.type_name().base());
                for token in r.fields() {
                    black_box(token.unwrap());
                    n += 1;
                }
            }
            n
        });
    });

    let mut buf = Vec::with_capacity(data.len());
    g.bench_function("write_tokens", |b| {
        b.iter(|| {
            let mut w = Writer::with_buffer(std::mem::take(&mut buf), file.format());
            w.header(file.header()).unwrap();
            for token in file.tokens() {
                w.token(&token.unwrap()).unwrap();
            }
            buf = w.into_inner();
            assert_eq!(buf.len(), data.len());
            buf.clear();
        });
    });
    g.bench_function("write_records", |b| {
        let word = file.header().marker_word();
        b.iter(|| {
            let mut w = Writer::with_buffer(std::mem::take(&mut buf), file.format());
            w.header(file.header()).unwrap();
            for item in file.items() {
                match item.unwrap() {
                    Item::Record(r) | Item::Discarded(r) => w
                        .record(r.type_name().parts(), r.fields().map(Result::unwrap))
                        .unwrap(),
                    Item::Marker(m, _) => w.marker(m, word).unwrap(),
                    Item::End(_) => w.end_marker(word).unwrap(),
                    Item::Skipped(name, _) => w.raw(name.bytes()),
                    Item::Stop(_) => {}
                }
            }
            buf = w.into_inner();
            assert_eq!(buf.len(), data.len());
            buf.clear();
        });
    });
    g.bench_function("copy_items", |b| {
        let word = file.header().marker_word();
        b.iter(|| {
            let mut w = Writer::with_buffer(std::mem::take(&mut buf), file.format());
            w.header(file.header()).unwrap();
            for item in file.items() {
                w.item(&item.unwrap(), word).unwrap();
            }
            buf = w.into_inner();
            assert_eq!(buf.len(), data.len());
            buf.clear();
        });
    });
    g.finish();
}

fn benches(c: &mut Criterion) {
    bench_stream(c, "synthetic", &synthetic());
    if let Some(sample) = largest_sample() {
        bench_stream(c, "largest_sample", &sample);
    }
}

criterion_group!(group, benches);
criterion_main!(group);
