//! Benchmarks of reading and writing design archives.
//!
//! The synthetic archive mimics a design document (manifests, tiny properties, binary-ish
//! blobs, streams, a preview). When `CW_TEST_F3D_DIR` is set, the largest sample archive under
//! it is benchmarked as well.

use std::hint::black_box;
use std::io::{Cursor, Read};
use std::path::{Path, PathBuf};

use criterion::{Criterion, Throughput, criterion_group, criterion_main};
use cw_zip::{
    ArchiveBuilder, Clock, DosDateTime, Inflater, SeekArchive, WriterOptions, ZipArchive, ZipWriter,
};

/// Members of a synthetic design archive: (name, data); folders have no data.
fn synthetic_members() -> Vec<(String, Option<Vec<u8>>)> {
    let mut state = 0x2545_f491_4f6c_dd1du64;
    let mut noise = |len: usize, every: usize| -> Vec<u8> {
        (0..len)
            .map(|i| {
                if i % every == 0 {
                    state ^= state << 13;
                    state ^= state >> 7;
                    state ^= state << 17;
                    state as u8
                } else {
                    (i % 251) as u8
                }
            })
            .collect()
    };
    let mut members = Vec::new();
    for folder in [
        "Comp[Active]/",
        "Comp[Active]/Breps.BlobParts/",
        "Comp[Active]/Images.BlobParts/",
        "Comp[Active]/ProteinAssets.BlobParts/",
        "Comp[Active]/Design1/",
        "Comp[Active]/Previews/",
    ] {
        members.push((folder.to_owned(), None));
    }
    members.push(("Manifest.dat".to_owned(), Some(noise(540, 3))));
    members.push(("Properties.dat".to_owned(), Some(vec![0; 4])));
    members.push((
        "ComponentReferenceData.json".to_owned(),
        Some(b"{}".to_vec()),
    ));
    members.push(("Comp[Active]/Manifest.dat".to_owned(), Some(noise(310, 3))));
    for i in 0..6 {
        members.push((
            format!("Comp[Active]/Breps.BlobParts/BREP.{i:08x}-0000-0000-0000-000000000000.smb"),
            Some(noise(150_000 + i * 40_000, 5)),
        ));
    }
    members.push((
        "Comp[Active]/ProteinAssets.BlobParts/ProteinAsset.x.protein".to_owned(),
        Some(noise(15_000, 2)),
    ));
    members.push((
        "Comp[Active]/Design1/BulkStream.dat".to_owned(),
        Some(noise(340_000, 4)),
    ));
    members.push((
        "Comp[Active]/Design1/MetaStream.dat".to_owned(),
        Some(noise(83_000, 4)),
    ));
    members.push((
        "Comp[Active]/Previews/small.png".to_owned(),
        Some(noise(21_000, 1)),
    ));
    members
}

fn options() -> WriterOptions {
    WriterOptions {
        clock: Clock::Fixed(DosDateTime::new(2026, 12, 20, 12, 0, 0).unwrap()),
        ..WriterOptions::default()
    }
}

fn build(members: &[(String, Option<Vec<u8>>)]) -> Vec<u8> {
    let mut builder = ArchiveBuilder::new();
    for (name, data) in members {
        match data {
            Some(data) => builder.add_file(name, data).unwrap(),
            None => builder.add_folder(name).unwrap(),
        }
    }
    builder.to_vec(options()).unwrap()
}

fn largest_sample() -> Option<PathBuf> {
    fn walk(dir: &Path, best: &mut Option<(u64, PathBuf)>) {
        let Ok(entries) = std::fs::read_dir(dir) else {
            return;
        };
        for entry in entries.flatten() {
            let path = entry.path();
            if path.is_dir() {
                walk(&path, best);
            } else if path
                .extension()
                .is_some_and(|e| e.eq_ignore_ascii_case("f3d"))
            {
                let len = entry.metadata().map_or(0, |m| m.len());
                if best.as_ref().is_none_or(|(l, _)| len > *l) {
                    *best = Some((len, path));
                }
            }
        }
    }
    let root = std::env::var_os("CW_TEST_F3D_DIR")?;
    let mut best = None;
    walk(Path::new(&root), &mut best);
    best.map(|(_, p)| p)
}

fn uncompressed_size(archive: &ZipArchive<'_>) -> u64 {
    archive.entries().iter().map(cw_zip::Entry::size).sum()
}

fn bench_read_one(c: &mut Criterion, label: &str, bytes: &[u8]) {
    let archive = ZipArchive::new(bytes).unwrap();
    let mut group = c.benchmark_group(format!("read/{label}"));
    group.bench_function("open (central directory)", |b| {
        b.iter(|| ZipArchive::new(black_box(bytes)).unwrap())
    });
    group.throughput(Throughput::Bytes(uncompressed_size(&archive)));
    group.bench_function("extract all (reused buffer)", |b| {
        let mut inflater = Inflater::new();
        let mut out = Vec::new();
        b.iter(|| {
            for e in archive.entries() {
                out.clear();
                archive.read_into(e, &mut inflater, &mut out).unwrap();
                black_box(&out);
            }
        });
    });
    group.bench_function("extract all (streaming reader)", |b| {
        let mut buf = vec![0u8; 64 * 1024];
        b.iter(|| {
            for e in archive.entries() {
                let mut r = archive.reader(e).unwrap();
                while r.read(&mut buf).unwrap() != 0 {}
            }
        });
    });
    group.bench_function("extract all (seekable source)", |b| {
        let mut out = Vec::new();
        b.iter(|| {
            let mut seek = SeekArchive::new(Cursor::new(bytes)).unwrap();
            for i in 0..seek.len() {
                out.clear();
                seek.read_into(i, &mut out).unwrap();
            }
            black_box(&out);
        });
    });
    group.finish();
}

fn bench_write_one(c: &mut Criterion, label: &str, bytes: &[u8]) {
    let archive = ZipArchive::new(bytes).unwrap();
    let contents: Vec<_> = archive
        .entries()
        .iter()
        .map(|e| (e.name().unwrap(), e.is_dir(), archive.read(e).unwrap()))
        .collect();
    let mut group = c.benchmark_group(format!("write/{label}"));
    group.throughput(Throughput::Bytes(uncompressed_size(&archive)));
    group.bench_function("compress and write", |b| {
        b.iter(|| {
            let mut w = ZipWriter::new(Vec::with_capacity(bytes.len()), options());
            for (name, dir, data) in &contents {
                if *dir {
                    w.add_directory(name).unwrap();
                } else {
                    w.add_file(name, data).unwrap();
                }
            }
            black_box(w.finish().unwrap())
        });
    });
    group.bench_function("copy raw members", |b| {
        b.iter(|| {
            let mut w = ZipWriter::new(Vec::with_capacity(bytes.len()), options());
            for e in archive.entries() {
                let name = e.name().unwrap();
                if e.is_dir() {
                    w.add_directory(name).unwrap();
                } else {
                    let raw = archive.raw_data(e).unwrap();
                    w.add_raw_file(name, e.method().unwrap(), e.crc32(), e.size(), raw)
                        .unwrap();
                }
            }
            black_box(w.finish().unwrap())
        });
    });
    group.finish();
}

fn bench_read(c: &mut Criterion) {
    let synthetic = build(&synthetic_members());
    bench_read_one(c, "synthetic", &synthetic);
    if let Some(path) = largest_sample() {
        let bytes = std::fs::read(path).unwrap();
        bench_read_one(c, "largest sample", &bytes);
    }
}

fn bench_write(c: &mut Criterion) {
    let members = synthetic_members();
    let synthetic = build(&members);
    bench_write_one(c, "synthetic", &synthetic);
    c.bench_function("write/synthetic/builder (ordered)", |b| {
        b.iter(|| black_box(build(&members)))
    });
    if let Some(path) = largest_sample() {
        let bytes = std::fs::read(path).unwrap();
        bench_write_one(c, "largest sample", &bytes);
    }
}

criterion_group!(benches, bench_read, bench_write);
criterion_main!(benches);
