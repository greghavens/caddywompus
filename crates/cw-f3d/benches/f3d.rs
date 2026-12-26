//! Benchmarks of opening, fully parsing, checking and saving design documents.
//!
//! The synthetic document has one sub-asset with about 20,000 records (a fifth of them with
//! an embedded base section), a few body parts and a preview. When `CW_TEST_F3D_DIR` is set, the
//! largest `.f3d` under it is benchmarked as well.

use std::borrow::Cow;
use std::hint::black_box;
use std::path::{Path, PathBuf};

use criterion::{Criterion, Throughput, criterion_group, criterion_main};
use cw_f3d::preview::encode_rgba8;
use cw_f3d::{
    Design, F3dDocument, Manifest, MetaHeader, ModuleVersions, Properties, RecordData, SaveOptions,
    SectionData, Segment, SubAssetManifest, TypeEntry,
};
use cw_sab::{Header, Token, Writer};

const FOLDER: &str = "FusionAssetName[Active]";

fn wide(name: &str) -> Vec<u8> {
    let mut out = (name.len() as u32).to_le_bytes().to_vec();
    for u in name.encode_utf16() {
        out.extend_from_slice(&u.to_le_bytes());
    }
    out
}

/// A synthetic document of a few megabytes.
fn synthetic() -> Vec<u8> {
    let base = "98542EB9-A4F2-4137-A808-DBB5B3CD6159";
    let mut types = vec![TypeEntry {
        id: base.into(),
        ..TypeEntry::default()
    }];
    for (i, module) in [
        "CommonData",
        "Geometry",
        "Body",
        "Fusion",
        "Fusion",
        "MSketch",
    ]
    .iter()
    .enumerate()
    {
        let parent = if i < 3 {
            base.to_owned()
        } else {
            format!("T{}", i - 3)
        };
        types.push(TypeEntry {
            id: format!("T{i}").into(),
            parent: parent.into(),
            version: 1,
            module: (*module).into(),
            objects: Vec::new(),
        });
    }
    let bodies: Vec<String> = (0..4)
        .map(|i| format!("BREP.{i:08x}-0000-4000-8000-000000000000.smb"))
        .collect();
    let mut records = Vec::new();
    for id in 0..20_000u64 {
        let ty = 1 + (id % 6) as u32;
        let mut body = vec![(id % 2) as u8];
        body.extend((0..(id % 97) as u8).map(|b| b.wrapping_mul(31)));
        if (id as usize) < bodies.len() {
            body.extend_from_slice(&wide(&bodies[id as usize]));
        }
        let section = (ty >= 4).then(|| SectionData {
            type_index: ty - 3,
            root_name: Cow::Owned(Vec::new()),
            data: Cow::Owned(vec![1; (id % 40) as usize]),
        });
        records.push(RecordData {
            type_index: ty,
            id: id * 3,
            root_name: Cow::Owned(if id == 0 {
                b"ComponentsRoot".to_vec()
            } else {
                Vec::new()
            }),
            body: Cow::Owned(body),
            section,
        });
    }
    let design = Design::build(MetaHeader::design(0x0800_FACE), types, &records, 60_000).unwrap();
    let mut doc = F3dDocument::new();
    doc.set_manifest(Manifest::new_design(
        "7c06fbf2-a12d-407f-a4f0-9ffff1d7e657".into(),
        "c9e099db-bbb8-47b0-86c9-c9282211d1a7".into(),
        0x0800_FACE,
        ModuleVersions::default(),
        "e96ae757-a8f2-4ffe-a6d7-221e9b3491dc".into(),
        vec!["FusionAssetName".into()],
    ));
    doc.set_properties(Properties::default());
    doc.set_sub_asset_manifest(
        FOLDER,
        SubAssetManifest {
            name: "FusionAssetName".into(),
            asset_id: "e96ae757-a8f2-4ffe-a6d7-221e9b3491dc".into(),
            version_id: "53dc527a-7205-4c58-aa88-31c6ef34f14d".into(),
            asset_type: "FusionAssetType".into(),
            format_constant: 14,
            modules: ModuleVersions::default(),
            base_asset_type: "Neutron3DAssetType".into(),
            flag: 0,
            sub_type: "".into(),
            physical_change_guid: None,
            dependencies: Vec::new(),
            counter: 1,
            extended: None,
            counter2: None,
            segments: vec![Segment::design()],
        },
    );
    doc.set_design(FOLDER, "Design1", design);
    for name in &bodies {
        doc.set_member(&format!("{FOLDER}/Breps.BlobParts/{name}"), body_part())
            .unwrap();
    }
    let pixels: Vec<u8> = (0..256 * 256 * 4u32).map(|i| (i / 1024) as u8).collect();
    doc.set_member(
        &format!("{FOLDER}/Previews/small.png"),
        encode_rgba8(256, 256, &pixels).unwrap(),
    )
    .unwrap();
    doc.save(&SaveOptions::default()).unwrap()
}

/// A binary body part of about 200 kB.
fn body_part() -> Vec<u8> {
    let header = Header::fusion("ASM 227.0.0.0 SYNTH", "", 1, false).unwrap();
    let mut w = Writer::for_header(&header).unwrap();
    w.record(
        [&b"asmheader"[..]],
        [
            Token::Pointer(-1),
            Token::Int(-1),
            Token::Str("227.0.0.0".into()),
        ],
    )
    .unwrap();
    for i in 0..4_000i64 {
        w.record(
            [&b"point"[..]],
            [
                Token::Pointer(-1),
                Token::Int(-1),
                Token::Pointer(-1),
                Token::Position([i as f64, 0.5, -1.25]),
            ],
        )
        .unwrap();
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

/// The largest sample document, if the samples are available.
fn largest_sample() -> Option<Vec<u8>> {
    let root = std::env::var_os("CW_TEST_F3D_DIR")?;
    let mut paths = Vec::new();
    collect(Path::new(&root), &mut paths);
    let path = paths
        .into_iter()
        .max_by_key(|p| std::fs::metadata(p).map(|m| m.len()).unwrap_or(0))?;
    std::fs::read(path).ok()
}

/// A document opened and parsed completely, ready to be saved.
fn parsed(data: &[u8]) -> F3dDocument<'_> {
    let doc = F3dDocument::open(data).unwrap();
    doc.parse_all().unwrap();
    doc
}

fn bench_document(c: &mut Criterion, name: &str, data: &[u8]) {
    let mut g = c.benchmark_group(name);
    g.throughput(Throughput::Bytes(data.len() as u64));
    g.bench_function("open", |b| {
        b.iter(|| F3dDocument::open(black_box(data)).unwrap());
    });
    g.bench_function("open_active_design", |b| {
        b.iter(|| {
            let doc = F3dDocument::open(black_box(data)).unwrap();
            let n = doc.active_sub_asset().unwrap().design().unwrap().len();
            black_box(n)
        });
    });
    g.bench_function("full_parse", |b| {
        b.iter(|| parsed(black_box(data)));
    });
    let doc = parsed(data);
    g.bench_function("check", |b| {
        b.iter(|| assert!(doc.check().is_empty()));
    });
    g.bench_function("save_copy", |b| {
        b.iter(|| doc.save(&SaveOptions::default()).unwrap());
    });
    let reencode = SaveOptions {
        reencode: true,
        ..SaveOptions::default()
    };
    g.bench_function("save_reencode", |b| {
        b.iter(|| doc.save(&reencode).unwrap());
    });
    g.finish();
}

fn benches(c: &mut Criterion) {
    let data = synthetic();
    bench_document(c, "synthetic", &data);
    if let Some(sample) = largest_sample() {
        bench_document(c, "largest_sample", &sample);
    }
}

criterion_group!(group, benches);
criterion_main!(group);
