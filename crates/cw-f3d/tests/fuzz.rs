//! No input makes the reader, checker or writer panic: archives and their members are mutated
//! (bytes flipped, cut, inserted, length fields replaced by extreme values) and every entry
//! point is run on the result.
//!
//! The seeds are the smallest and the largest sample archive when `CW_TEST_F3D_DIR` is set (see
//! `common/mod.rs`), and a document built in memory otherwise.

mod common;

use common::build::document;
use cw_f3d::preview::{PreviewPatterns, PreviewSize};
use cw_f3d::{
    ComponentReferenceData, Design, F3dDocument, Manifest, MetaStream, Png, Properties,
    SaveOptions, SubAssetManifest,
};
use proptest::prelude::*;
use proptest::sample::Index;
use std::borrow::Cow;
use std::sync::OnceLock;

/// One archive and its members' uncompressed contents.
struct Seed {
    archive: Vec<u8>,
    members: Vec<(String, Vec<u8>)>,
}

fn seed_from(archive: Vec<u8>) -> Seed {
    let doc = F3dDocument::open(&archive).unwrap();
    let members = doc
        .member_names()
        .filter(|n| !n.ends_with('/'))
        .map(|n| (n.to_owned(), doc.member_data(n).unwrap().to_vec()))
        .collect();
    drop(doc);
    Seed { archive, members }
}

fn seeds() -> &'static [Seed] {
    static SEEDS: OnceLock<Vec<Seed>> = OnceLock::new();
    SEEDS.get_or_init(|| {
        // Unlike the corpus test, the fuzzer is not a corpus-parity test: it runs on the
        // smallest and largest samples when `CW_TEST_F3D_DIR` is set and on a document built
        // in memory otherwise, a weaker input rather than a silent skip.
        let archives = if std::env::var_os(common::SAMPLE_DIR_VAR).is_some() {
            let (_, paths) = common::samples();
            let mut sized: Vec<_> = paths
                .iter()
                .map(|p| (std::fs::metadata(p).unwrap().len(), p))
                .collect();
            sized.sort();
            let picks = [sized[0].1, sized[sized.len() - 1].1];
            picks.iter().map(|p| std::fs::read(p).unwrap()).collect()
        } else {
            vec![
                document(&[common::build::BODY])
                    .save(&SaveOptions::default())
                    .unwrap(),
            ]
        };
        archives.into_iter().map(seed_from).collect()
    })
}

/// One change to a byte string.
#[derive(Clone, Debug)]
enum Mutation {
    Flip(Index, u8),
    Cut(Index),
    Insert(Index, Vec<u8>),
    /// Overwrite four bytes with a value that makes a length or count field extreme.
    Word(Index, u32),
}

fn mutation() -> impl Strategy<Value = Mutation> {
    prop_oneof![
        (any::<Index>(), 1..=255u8).prop_map(|(i, x)| Mutation::Flip(i, x)),
        any::<Index>().prop_map(Mutation::Cut),
        (
            any::<Index>(),
            proptest::collection::vec(any::<u8>(), 1..16)
        )
            .prop_map(|(i, b)| Mutation::Insert(i, b)),
        (
            any::<Index>(),
            prop_oneof![
                Just(0u32),
                Just(1),
                Just(0xFF),
                Just(0x7FFF_FFFF),
                Just(0x8000_0000),
                Just(u32::MAX),
                Just(u32::MAX - 255),
                any::<u32>(),
            ]
        )
            .prop_map(|(i, w)| Mutation::Word(i, w)),
    ]
}

fn apply(data: &mut Vec<u8>, mutations: &[Mutation]) {
    for m in mutations {
        if data.is_empty() {
            data.push(0);
        }
        match m {
            Mutation::Flip(i, x) => {
                let i = i.index(data.len());
                data[i] ^= x;
            }
            Mutation::Cut(i) => data.truncate(i.index(data.len())),
            Mutation::Insert(i, bytes) => {
                let i = i.index(data.len() + 1);
                data.splice(i..i, bytes.iter().copied());
            }
            Mutation::Word(i, w) => {
                let i = i.index(data.len());
                let end = (i + 4).min(data.len());
                data[i..end].copy_from_slice(&w.to_le_bytes()[..end - i]);
            }
        }
    }
}

/// Run every entry point on `doc`; errors are fine, panics are not.
fn exercise(doc: &F3dDocument<'_>) {
    let _ = doc.parse_all();
    let _ = doc.check();
    let _ = doc.preview();
    for set in [PreviewPatterns::Shell, PreviewPatterns::InApp] {
        for size in [PreviewSize::Small, PreviewSize::Big] {
            let _ = doc.preview_member(set, size);
        }
    }
    let _ = doc.active_sub_asset();
    for s in doc.sub_assets() {
        if let Ok(d) = s.design() {
            exercise_design(d);
        }
        if let Ok(Some(png)) = s.preview() {
            exercise_png(png);
        }
        for b in s.blobs() {
            let _ = s.body(&b);
        }
    }
    for reencode in [false, true] {
        let _ = doc.save(&SaveOptions {
            reencode,
            ..SaveOptions::default()
        });
    }
}

fn exercise_design(d: &Design<'_>) {
    let _ = d.check();
    for r in d.records() {
        let _ = r.to_data();
    }
    let _ = d.roots().count();
    let _ = d.blob_references();
    for i in 0..d.types().len().min(8) {
        let _ = d.objects_of_type(i).count();
    }
    if let Ok(records) = d.to_records() {
        let _ = Design::build(
            d.meta().header.clone(),
            d.types().to_vec(),
            &records,
            d.next_object_id(),
        );
    }
    let mut copy = d.clone();
    let _ = copy.allocate_object_id();
    let _ = d.meta_bytes();
}

fn exercise_png(data: &[u8]) {
    if let Ok(png) = Png::parse(data) {
        let _ = png.preview_layout_issues();
        let _ = png.decode_rgba8();
        let _ = png.to_preview_layout();
    }
}

/// Feed `data` to the parser of the member called `name`.
fn parse_member(name: &str, data: &[u8], members: &[(String, Vec<u8>)]) {
    let file = name.rsplit('/').next().unwrap_or(name);
    let top = !name.contains('/');
    match file {
        "Manifest.dat" if top => {
            if let Ok(m) = Manifest::parse(data) {
                let _ = m.to_vec();
                let _ = m.asset_folders();
            }
        }
        "Manifest.dat" => {
            if let Ok(m) = SubAssetManifest::parse(data) {
                let _ = m.to_vec();
                let _ = m.segment_folders();
            }
        }
        "Properties.dat" => {
            if let Ok(p) = Properties::parse(data) {
                let _ = p.value();
            }
        }
        "ComponentReferenceData.json" => {
            if let Ok(refs) = ComponentReferenceData::parse(data).references() {
                let _ = ComponentReferenceData::from_references(&refs);
            }
        }
        "MetaStream.dat" | "BulkStream.dat" => {
            let sibling = |f: &str| {
                let path = format!("{}/{f}", name.rsplit_once('/').unwrap().0);
                members
                    .iter()
                    .find(|(n, _)| *n == path)
                    .map(|(_, d)| d.as_slice())
                    .unwrap_or_default()
            };
            let (meta, bulk) = if file == "MetaStream.dat" {
                (data, sibling("BulkStream.dat"))
            } else {
                (sibling("MetaStream.dat"), data)
            };
            if let Ok(m) = MetaStream::parse(meta) {
                let _ = m.hierarchy();
                let _ = m.object_types();
            }
            if let Ok(d) = Design::parse(meta, Cow::Borrowed(bulk)) {
                exercise_design(&d);
            }
        }
        f if f.ends_with(".png") => exercise_png(data),
        f if f.ends_with(".smb") => {
            let _ = cw_f3d::blob::parse_body(data, cw_f3d::blob::BlobKind::Body);
        }
        f if f.ends_with(".smbh") => {
            let _ = cw_f3d::blob::parse_body(data, cw_f3d::blob::BlobKind::BodyHistory);
        }
        _ => {}
    }
}

proptest! {
    #![proptest_config(ProptestConfig {
        cases: 128,
        failure_persistence: None,
        ..ProptestConfig::default()
    })]

    /// Mutated archive bytes.
    #[test]
    fn mutated_archives_never_panic(
        which in any::<Index>(),
        mutations in proptest::collection::vec(mutation(), 1..4),
    ) {
        let seed = &seeds()[which.index(seeds().len())];
        let mut bytes = seed.archive.clone();
        apply(&mut bytes, &mutations);
        if let Ok(doc) = F3dDocument::open(&bytes) {
            exercise(&doc);
        }
    }

    /// One mutated member: parsed directly, then stored in the archive, which is reopened and
    /// run through every entry point.
    #[test]
    fn mutated_members_never_panic(
        which in any::<Index>(),
        member in any::<Index>(),
        mutations in proptest::collection::vec(mutation(), 1..4),
    ) {
        let seed = &seeds()[which.index(seeds().len())];
        let (name, data) = &seed.members[member.index(seed.members.len())];
        let mut data = data.clone();
        apply(&mut data, &mutations);
        parse_member(name, &data, &seed.members);
        let mut doc = F3dDocument::open(&seed.archive).unwrap();
        if doc.set_member(name, data).is_ok() {
            exercise(&doc);
            if let Ok(bytes) = doc.save(&SaveOptions::default())
                && let Ok(reopened) = F3dDocument::open(&bytes)
            {
                exercise(&reopened);
            }
        }
    }
}
