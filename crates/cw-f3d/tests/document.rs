//! Building, editing, checking and saving documents in memory.

mod common;

use std::borrow::Cow;
use std::collections::{BTreeMap, BTreeSet, HashMap};

use common::build::{
    APP_TYPE, BODY, BUILD_STAMP, CORE_TYPE, FOLDER, body_part, design, document, types, wide,
};
use cw_f3d::design::RecordHeader;
use cw_f3d::preview::{PreviewPatterns, PreviewSize};
use cw_f3d::{
    Design, DocumentRule, F3dDocument, MetaHeader, MetaStream, RecordData, SaveOptions, SaveStamp,
    Segment, TypeEntry,
};
use cw_zip::{DosDateTime, Method, WriterOptions, ZipArchive, ZipWriter};

#[test]
fn a_built_document_is_well_formed_and_saved_in_fusion_order() {
    let doc = document(&[BODY]);
    assert!(doc.check().is_empty(), "{:?}", doc.check());
    let modified = DosDateTime::new(2026, 12, 20, 18, 30, 0).unwrap();
    let options = SaveOptions {
        stamp: SaveStamp::At(modified),
        reencode: false,
    };
    let bytes = doc.save(&options).unwrap();
    let archive = ZipArchive::new(&bytes).unwrap();
    let names: Vec<&str> = archive
        .entries()
        .iter()
        .map(|e| e.name().unwrap())
        .collect();
    assert_eq!(
        names,
        [
            "FusionAssetName[Active]/",
            "FusionAssetName[Active]/Design1/",
            "FusionAssetName[Active]/Breps.BlobParts/",
            "FusionAssetName[Active]/Previews/",
            "FusionAssetName[Active]/Images.BlobParts/",
            "Manifest.dat",
            "Properties.dat",
            "ComponentReferenceData.json",
            "FusionAssetName[Active]/Manifest.dat",
            "FusionAssetName[Active]/Design1/MetaStream.dat",
            "FusionAssetName[Active]/Design1/BulkStream.dat",
            "FusionAssetName[Active]/Breps.BlobParts/BREP.abe83f41-701b-4fd5-ae01-0e7ac62a11e2.smb",
            "FusionAssetName[Active]/Previews/small.png",
        ]
    );
    assert!(archive.entries().iter().all(|e| e.modified() == modified));

    let again = F3dDocument::open(&bytes).unwrap();
    assert!(again.check().is_empty());
    let kept = SaveOptions {
        stamp: SaveStamp::Kept,
        reencode: false,
    };
    assert_eq!(again.save(&kept).unwrap(), bytes);
    let reencoded = again
        .save(&SaveOptions {
            reencode: true,
            ..kept
        })
        .unwrap();
    assert_eq!(reencoded, bytes);

    let active = again.active_sub_asset().unwrap();
    assert_eq!(active.name(), "FusionAssetName");
    let blob = active.blob(BODY).unwrap();
    assert_eq!(active.blob_data(&blob).unwrap(), body_part(false));
    let refs = active.design().unwrap().blob_references();
    assert_eq!(refs.len(), 1);
    assert_eq!(refs[0].record_id, Some(0));
    assert_eq!(
        again.preview_member(PreviewPatterns::InApp, PreviewSize::Small),
        Some("FusionAssetName[Active]/Previews/small.png")
    );
    assert!(again.preview().unwrap().is_some());
}

#[test]
fn check_finds_unreferenced_and_dangling_blobs() {
    let missing = "BREP.00000000-1111-2222-3333-444444444444.smbh";
    let doc = document(&[missing]);
    let issues = doc.check();
    let blob_issues: Vec<_> = issues
        .iter()
        .filter(|i| i.rule == DocumentRule::BlobReferences)
        .collect();
    assert_eq!(blob_issues.len(), 2, "{issues:?}");
    let doc = document(&[BODY, BODY]);
    assert!(
        doc.check()
            .iter()
            .any(|i| i.rule == DocumentRule::BlobReferences && i.detail.contains("2 times"))
    );
}

#[test]
fn physmat_reference_exemption_is_narrow() {
    // The physical-material member `PersistMembers.physmat` — the only `.physmat` part of
    // any known document — is exempt from the reference rule; any other `.physmat` part is
    // subject to it.
    let mut doc = document(&[BODY]);
    doc.set_member(
        &format!("{FOLDER}/ProteinAssets.BlobParts/PersistMembers.physmat"),
        b"BMAP".to_vec(),
    )
    .unwrap();
    let issues = doc.check();
    assert!(
        !issues
            .iter()
            .any(|i| i.rule == DocumentRule::BlobReferences),
        "{issues:?}"
    );
    doc.set_member(
        &format!("{FOLDER}/ProteinAssets.BlobParts/Other.physmat"),
        b"BMAP".to_vec(),
    )
    .unwrap();
    let issues = doc.check();
    assert!(
        issues
            .iter()
            .any(|i| i.rule == DocumentRule::BlobReferences && i.location.contains("Other.physmat")),
        "{issues:?}"
    );
}

#[test]
fn check_finds_manifest_mismatches() {
    let mut doc = document(&[BODY]);
    doc.manifest_mut().unwrap().active_asset_id = "other".into();
    doc.manifest_mut().unwrap().build_stamp = 1;
    doc.manifest_mut().unwrap().version_history = vec!["x".into()];
    let rules: Vec<DocumentRule> = doc.check().iter().map(|i| i.rule).collect();
    assert!(rules.contains(&DocumentRule::SubAssets));
    assert!(rules.contains(&DocumentRule::BuildStamp));
    assert!(rules.contains(&DocumentRule::VersionHistory));
    doc.sub_asset_manifest_mut(FOLDER)
        .unwrap()
        .segments
        .push(Segment {
            index: 1,
            segment_type: "Browser".into(),
            name: "Browser".into(),
        });
    assert!(
        doc.check()
            .iter()
            .any(|i| i.rule == DocumentRule::Segments && i.detail.contains("Browser1"))
    );
}

#[test]
fn removing_and_replacing_members() {
    let mut doc = document(&[BODY]);
    let bytes = doc.save(&SaveOptions::default()).unwrap();
    let mut doc2 = F3dDocument::open(&bytes).unwrap();
    assert!(
        doc2.remove_member(&format!("{FOLDER}/Previews/small.png"))
            .unwrap()
    );
    assert!(!doc2.remove_member("nope").unwrap());
    let saved = doc2.save(&SaveOptions::default()).unwrap();
    let doc3 = F3dDocument::open(&saved).unwrap();
    assert!(
        doc3.active_sub_asset()
            .unwrap()
            .preview()
            .unwrap()
            .is_none()
    );
    assert!(doc3.preview().unwrap().is_none());

    // Replacing the bulk stream re-reads the design from the new bytes.
    let other = design(&[]);
    let mut meta = other.meta().clone();
    meta.next_object_id = 9;
    doc.set_member(
        &format!("{FOLDER}/Design1/MetaStream.dat"),
        meta.to_vec().unwrap(),
    )
    .unwrap();
    doc.set_member(
        &format!("{FOLDER}/Design1/BulkStream.dat"),
        other.bulk().to_vec(),
    )
    .unwrap();
    let d = doc.active_sub_asset().unwrap().design().unwrap();
    assert_eq!(d.next_object_id(), 9);
    assert!(d.blob_references().is_empty());
}

#[test]
fn missing_members_are_reported() {
    let doc = F3dDocument::new();
    assert!(doc.manifest().is_err());
    assert!(doc.component_reference_data().unwrap().is_none());
    assert!(doc.active_sub_asset().is_none());
    assert!(doc.check().iter().any(|i| i.rule == DocumentRule::Readable));
    assert!(F3dDocument::open(b"not a zip").is_err());
}

const SAVE_TIME: (u16, u8, u8, u8, u8, u8) = (2026, 12, 20, 18, 30, 0);

fn save_time() -> DosDateTime {
    let (y, mo, d, h, mi, s) = SAVE_TIME;
    DosDateTime::new(y, mo, d, h, mi, s).unwrap()
}

fn saved(doc: &F3dDocument<'_>) -> Vec<u8> {
    doc.save(&SaveOptions {
        stamp: SaveStamp::At(save_time()),
        reencode: false,
    })
    .unwrap()
}

/// The modules whose objects embed a core base section, and the core modules.
const APPLICATION: [&str; 3] = ["Fusion", "MSketch", "Animation"];
const CORE: [&str; 7] = [
    "CommonData",
    "Geometry",
    "Dimension",
    "EntityTracking",
    "Component",
    "Body",
    "Scene",
];

/// Check the archive-level writer rules on saved bytes, independently of the crate's own
/// checker: entry grouping, folder entries, compression, header constants and save time.
fn verify_archive(bytes: &[u8]) {
    let archive = ZipArchive::new(bytes).unwrap();
    let names: Vec<&str> = archive
        .entries()
        .iter()
        .map(|e| e.name().unwrap())
        .collect();
    // Grouping: folders, then the top-level files in their fixed order, then the sub-asset
    // manifests, then every other file.
    let group = |n: &str| match (n.ends_with('/'), n.split_once('/')) {
        (true, _) => 0,
        (false, None) => 1,
        (false, Some((_, "Manifest.dat"))) => 2,
        (false, Some(_)) => 3,
    };
    let groups: Vec<i32> = names.iter().map(|n| group(n)).collect();
    assert!(groups.is_sorted(), "{names:?}");
    let top: Vec<&str> = names.iter().copied().filter(|n| group(n) == 1).collect();
    let order = [
        "Manifest.dat",
        "Properties.dat",
        "ComponentReferenceData.json",
    ];
    assert!(top.iter().all(|n| order.contains(n)), "{top:?}");
    assert!(top.is_sorted_by_key(|n| order.iter().position(|o| o == n)));
    // Every parent folder has its own entry, before its members.
    for (i, name) in names.iter().enumerate() {
        let trimmed = name.trim_end_matches('/');
        let mut end = 0;
        while let Some(p) = trimmed[end..].find('/') {
            end += p + 1;
            let parent = &trimmed[..end];
            let at = names.iter().position(|n| *n == parent);
            assert!(at.is_some_and(|at| at < i), "{parent} missing for {name}");
        }
    }
    for e in archive.entries() {
        assert_eq!(e.modified(), save_time());
        assert_eq!(e.flags(), 0);
        assert_eq!(e.version_made_by(), 3 << 8 | 46);
        assert!(e.extra().is_empty() && e.comment().is_empty());
        if e.is_dir() {
            assert_eq!(e.method(), Some(Method::Stored));
            assert_eq!((e.size(), e.crc32(), e.version_needed()), (0, 0, 10));
        } else {
            // Fusion compresses by size alone, with zstd, whatever the grammar.
            let want = if e.size() <= 4 {
                Method::Stored
            } else {
                Method::Zstd
            };
            assert_eq!(e.method(), Some(want), "{:?}", e.name());
            assert_eq!(e.version_needed(), 20);
        }
    }
}

/// Check the segment rules on the raw `MetaStream.dat` and `BulkStream.dat`, independently of
/// [`Design::check`]: type table closure, object lists, roots, both indexes, record headers,
/// base sections and the trailer. Returns the object ids by type id.
fn verify_segment(meta: &[u8], bulk: &[u8]) -> BTreeMap<String, Vec<u64>> {
    let m = MetaStream::parse(meta).unwrap();
    let index: HashMap<&[u8], usize> = m
        .types
        .iter()
        .enumerate()
        .map(|(i, t)| (t.id.as_bytes(), i))
        .collect();
    assert_eq!(index.len(), m.types.len(), "type ids are unique");
    let parent = |i: usize| -> Option<usize> {
        let p = &m.types[i].parent;
        if p.is_empty() {
            None
        } else {
            Some(*index.get(p.as_bytes()).expect("parent is listed"))
        }
    };
    let mut owner = BTreeMap::new();
    for (i, t) in m.types.iter().enumerate() {
        // Closed under parents, without loops.
        let mut seen = BTreeSet::from([i]);
        let mut p = parent(i);
        while let Some(q) = p {
            assert!(seen.insert(q), "parent loop at {}", t.id);
            p = parent(q);
        }
        assert!(t.objects.is_sorted_by(|a, b| a < b));
        for &id in &t.objects {
            assert!(owner.insert(id, i).is_none(), "object {id} listed twice");
        }
    }
    // The primary index lists exactly the typed objects, by id, records laid out in id order.
    let ids: Vec<u64> = m.primary.iter().map(|e| e.id).collect();
    assert_eq!(ids, owner.keys().copied().collect::<Vec<_>>());
    assert_eq!((m.primary[0].id, m.primary[0].offset), (0, 0));
    assert!(m.primary.windows(2).all(|w| w[0].offset < w[1].offset));
    assert!(m.next_object_id > *ids.last().unwrap());
    assert_eq!(m.roots.first(), Some(&0));
    assert!(m.roots.is_sorted_by(|a, b| a < b));
    let mut secondary = Vec::new();
    for (k, e) in m.primary.iter().enumerate() {
        let start = e.offset as usize;
        let end = m
            .primary
            .get(k + 1)
            .map_or(bulk.len(), |n| n.offset as usize);
        let h = RecordHeader::parse(&bulk[..end], start).unwrap();
        let ty = owner[&e.id];
        assert_eq!(h.tag_text, (256 + ty).to_string().as_bytes());
        assert_eq!(h.id, e.id);
        assert_eq!(!h.root_name.is_empty(), m.roots.contains(&e.id));
        // The base section of the nearest core ancestor, for application objects only.
        let module = m.types[ty].module.as_bytes();
        let core = if APPLICATION.iter().any(|a| a.as_bytes() == module) {
            let mut p = parent(ty);
            loop {
                match p {
                    Some(q)
                        if CORE
                            .iter()
                            .any(|c| c.as_bytes() == m.types[q].module.as_bytes()) =>
                    {
                        break Some(q);
                    }
                    Some(q) => p = parent(q),
                    None => break None,
                }
            }
        } else {
            None
        };
        if let Some(core) = core {
            let at = m.secondary_entry(e.id).expect("secondary entry").offset as usize;
            assert!(at >= start + h.len && at < end);
            let s = RecordHeader::parse(&bulk[..end], at).unwrap();
            assert_eq!(s.tag_text, (256 + core).to_string().as_bytes());
            assert_eq!((s.id, s.root_name), (e.id, h.root_name));
            secondary.push(e.id);
        }
    }
    assert_eq!(
        m.secondary.iter().map(|e| e.id).collect::<Vec<_>>(),
        secondary
    );
    m.types
        .iter()
        .map(|t| (t.id.to_string(), t.objects.clone()))
        .collect()
}

/// Every blob member of the active sub-asset is named exactly once in the records, and every
/// named part exists.
fn verify_blobs(archive: &ZipArchive<'_>, bulk: &[u8]) {
    let prefix = format!("{FOLDER}/");
    let parts: BTreeSet<&str> = archive
        .entries()
        .iter()
        .filter_map(|e| e.name()?.strip_prefix(&prefix))
        .filter_map(|n| {
            let (folder, file) = n.split_once('/')?;
            (folder.ends_with(".BlobParts") && !file.is_empty()).then_some(file)
        })
        .collect();
    let mut named = BTreeMap::new();
    for part in &parts {
        let needle = wide(part);
        let count = bulk.windows(needle.len()).filter(|w| *w == needle).count();
        named.insert(*part, count);
    }
    assert!(named.values().all(|&n| n == 1), "{named:?}");
}

fn member<'a>(archive: &ZipArchive<'a>, name: &str) -> Cow<'a, [u8]> {
    archive.read(archive.by_name(name).unwrap()).unwrap()
}

#[test]
fn a_new_document_meets_every_writer_rule() {
    let bytes = saved(&document(&[BODY]));
    verify_archive(&bytes);
    let archive = ZipArchive::new(&bytes).unwrap();
    let meta = member(&archive, &format!("{FOLDER}/Design1/MetaStream.dat"));
    let bulk = member(&archive, &format!("{FOLDER}/Design1/BulkStream.dat"));
    let objects = verify_segment(&meta, &bulk);
    assert_eq!(objects[CORE_TYPE], [0, 2]);
    assert_eq!(objects[APP_TYPE], [5]);
    verify_blobs(&archive, &bulk);
    assert_eq!(&member(&archive, "Properties.dat")[..], b"\x02\0\0\0{}");
    assert_eq!(&member(&archive, "ComponentReferenceData.json")[..], b"{}");
}

#[test]
fn a_document_edited_record_by_record_meets_every_writer_rule() {
    let original = saved(&document(&[BODY]));
    let mut doc = F3dDocument::open(&original).unwrap();
    let new_body = "BREP.0f1e2d3c-4b5a-6978-8796-a5b4c3d2e1f0.smbh";

    // New types: an application type below the existing one, and a value type with no
    // objects (listed so that its version is recorded).
    let mut types = types();
    types.push(TypeEntry {
        id: "6F0D2B3A-1C4E-4A5B-9C8D-7E6F5A4B3C2D".into(),
        parent: APP_TYPE.into(),
        version: 4,
        module: "Fusion".into(),
        objects: Vec::new(),
    });
    types.push(TypeEntry {
        id: "0E9D8C7B-6A59-4837-2615-04F3E2D1C0B9".into(),
        version: 1,
        ..TypeEntry::default()
    });
    let (records, next) = {
        let design = doc.active_sub_asset().unwrap().design().unwrap();
        let mut records: Vec<RecordData<'static>> = design
            .to_records()
            .unwrap()
            .into_iter()
            .map(RecordData::into_owned)
            .collect();
        // Remove object 2, drop the old body's reference from the root, add two objects.
        records.retain(|r| r.id != 2);
        records[0].body = Cow::Owned(vec![0]);
        let mut body = vec![1];
        body.extend_from_slice(&wide(new_body));
        records.push(RecordData {
            type_index: 3,
            id: design.next_object_id(),
            root_name: Cow::Borrowed(b""),
            body: Cow::Owned(body),
            section: Some(cw_f3d::SectionData {
                type_index: 1,
                root_name: Cow::Borrowed(b""),
                data: Cow::Owned(vec![1, 2]),
            }),
        });
        records.push(RecordData {
            type_index: 1,
            id: design.next_object_id() + 1,
            root_name: Cow::Borrowed(b"BodiesRoot"),
            body: Cow::Owned(vec![0, 0, 0]),
            section: None,
        });
        (records, design.next_object_id() + 2)
    };
    let rebuilt = Design::build(MetaHeader::design(BUILD_STAMP), types, &records, next).unwrap();
    doc.set_design(FOLDER, "Design1", rebuilt);
    assert!(
        doc.remove_member(&format!("{FOLDER}/Breps.BlobParts/{BODY}"))
            .unwrap()
    );
    doc.set_member(
        &format!("{FOLDER}/Breps.BlobParts/{new_body}"),
        body_part(true),
    )
    .unwrap();
    assert!(doc.check().is_empty(), "{:?}", doc.check());

    let bytes = saved(&doc);
    verify_archive(&bytes);
    let archive = ZipArchive::new(&bytes).unwrap();
    let meta = member(&archive, &format!("{FOLDER}/Design1/MetaStream.dat"));
    let bulk = member(&archive, &format!("{FOLDER}/Design1/BulkStream.dat"));
    let objects = verify_segment(&meta, &bulk);
    assert_eq!(objects[CORE_TYPE], [0, 7]);
    assert_eq!(objects[APP_TYPE], [5]);
    assert_eq!(objects["6F0D2B3A-1C4E-4A5B-9C8D-7E6F5A4B3C2D"], [6]);
    assert!(objects["0E9D8C7B-6A59-4837-2615-04F3E2D1C0B9"].is_empty());
    let m = MetaStream::parse(&meta).unwrap();
    assert_eq!(m.roots, [0, 7]);
    assert_eq!(m.next_object_id, 8);
    assert_eq!(m.secondary.iter().map(|e| e.id).collect::<Vec<_>>(), [5, 6]);
    verify_blobs(&archive, &bulk);
    assert!(
        archive
            .by_name(&format!("{FOLDER}/Breps.BlobParts/{BODY}"))
            .is_none()
    );

    // Reopened, the document is well formed and saves to the same bytes.
    let again = F3dDocument::open(&bytes).unwrap();
    assert!(again.check().is_empty(), "{:?}", again.check());
    again.parse_all().unwrap();
    assert_eq!(saved(&again), bytes);
}

#[test]
fn replacing_one_stream_keeps_the_pending_edits_of_the_other() {
    let original = saved(&document(&[BODY]));
    let meta_name = format!("{FOLDER}/Design1/MetaStream.dat");
    let bulk_name = format!("{FOLDER}/Design1/BulkStream.dat");

    // An allocation (an edit of the index) survives replacing the records with equal bytes.
    let mut doc = F3dDocument::open(&original).unwrap();
    let bulk = doc.member_data(&bulk_name).unwrap().to_vec();
    let id = doc
        .design_mut(FOLDER, "Design1")
        .unwrap()
        .allocate_object_id()
        .unwrap();
    doc.set_member(&bulk_name, bulk).unwrap();
    let d = doc.active_sub_asset().unwrap().design().unwrap();
    assert_eq!(d.next_object_id(), id + 1);
    let resaved = saved(&doc);
    let reopened = F3dDocument::open(&resaved).unwrap();
    assert_eq!(
        reopened
            .active_sub_asset()
            .unwrap()
            .design()
            .unwrap()
            .next_object_id(),
        id + 1
    );

    // A design given whole and then one stream replaced: the other is the design's, not an
    // empty placeholder.
    for replaced in [&meta_name, &bulk_name] {
        let mut doc = document(&[BODY]);
        let given = design(&[BODY]);
        let keep = if replaced == &meta_name {
            given.bulk().to_vec()
        } else {
            given.meta_bytes().unwrap()
        };
        let other = if replaced == &meta_name {
            &bulk_name
        } else {
            &meta_name
        };
        let replacement = doc.member_data(replaced).unwrap().to_vec();
        doc.set_member(replaced, replacement).unwrap();
        assert_eq!(doc.member_data(other).unwrap(), keep);
        assert!(doc.check().is_empty(), "{:?}", doc.check());
    }
}

#[test]
fn member_data_shows_pending_edits() {
    let mut doc = document(&[BODY]);
    let meta_name = format!("{FOLDER}/Design1/MetaStream.dat");
    let bulk_name = format!("{FOLDER}/Design1/BulkStream.dat");
    // Parts given whole read back as they encode, not as empty placeholders.
    assert_eq!(
        doc.member_data(&meta_name).unwrap(),
        design(&[BODY]).meta_bytes().unwrap()
    );
    assert_eq!(doc.member_data(&bulk_name).unwrap(), design(&[BODY]).bulk());
    assert_eq!(doc.member_data("Properties.dat").unwrap(), b"\x02\0\0\0{}");
    // An edit is visible at once.
    doc.manifest_mut().unwrap().original_file_name = Some("x.f3d".into());
    let bytes = doc.member_data("Manifest.dat").unwrap();
    // The flag 0 (a file name follows), then the name as a wide string of 5 units.
    assert_eq!(bytes[bytes.len() - 15], 0);
    assert_eq!(bytes[bytes.len() - 14..], wide("x.f3d"));
    let next = doc
        .design_mut(FOLDER, "Design1")
        .unwrap()
        .allocate_object_id()
        .unwrap();
    let meta = MetaStream::parse(doc.member_data(&meta_name).unwrap()).unwrap();
    assert_eq!(meta.next_object_id, next + 1);
}

#[test]
fn an_index_only_edit_copies_the_stored_records() {
    let original = saved(&document(&[BODY]));
    let mut doc = F3dDocument::open(&original).unwrap();
    doc.design_mut(FOLDER, "Design1")
        .unwrap()
        .allocate_object_id()
        .unwrap();
    let bytes = saved(&doc);
    let raw = |data: &[u8]| {
        let a = ZipArchive::new(data).unwrap();
        let e = a
            .by_name(&format!("{FOLDER}/Design1/BulkStream.dat"))
            .unwrap();
        a.raw_data(e).unwrap().to_vec()
    };
    assert_eq!(raw(&bytes), raw(&original));
    assert_ne!(bytes, original);
}

#[test]
fn removing_a_stream_is_reported() {
    let original = saved(&document(&[BODY]));
    let mut doc = F3dDocument::open(&original).unwrap();
    // Parse the design first, so that a stale parsed copy could hide the removal.
    doc.active_sub_asset().unwrap().design().unwrap();
    assert!(
        doc.remove_member(&format!("{FOLDER}/Design1/BulkStream.dat"))
            .unwrap()
    );
    let rules: Vec<DocumentRule> = doc.check().iter().map(|i| i.rule).collect();
    assert!(rules.contains(&DocumentRule::Segments), "{rules:?}");
    assert!(doc.active_sub_asset().unwrap().design().is_err());
    assert!(doc.parse_all().is_err());
}

#[test]
fn the_active_sub_asset_is_the_one_the_manifest_names() {
    // A second folder with the suffix, listed first in the archive: the saved document is
    // copied behind a leading decoy folder entry, and opened as it is.
    let original = saved(&document(&[BODY]));
    let archive = ZipArchive::new(&original).unwrap();
    let mut writer = ZipWriter::new(Vec::new(), WriterOptions::default());
    writer.add_directory("Decoy[Active]/").unwrap();
    for e in archive.entries() {
        let name = e.name().unwrap();
        if e.is_dir() {
            writer.add_directory(name).unwrap();
        } else {
            let raw = archive.raw_data(e).unwrap();
            writer
                .add_raw_file(name, e.method().unwrap(), e.crc32(), e.size(), raw)
                .unwrap();
        }
    }
    let bytes = writer.finish().unwrap();
    let mut other = F3dDocument::new();
    other.add_folder("Decoy[Active]/");
    let doc = F3dDocument::open(&bytes).unwrap();
    assert_eq!(doc.sub_assets()[0].folder(), "Decoy[Active]");
    assert_eq!(doc.active_sub_asset().unwrap().folder(), FOLDER);
    assert!(
        doc.check()
            .iter()
            .any(|i| i.rule == DocumentRule::SubAssets)
    );
    // Without a readable manifest, the folder suffix decides.
    assert_eq!(other.active_sub_asset().unwrap().folder(), "Decoy[Active]");
}

#[test]
fn check_validates_json_module_tables_and_blob_names() {
    let rules = |doc: &F3dDocument<'_>| -> Vec<DocumentRule> {
        doc.check().iter().map(|i| i.rule).collect()
    };
    let mut doc = document(&[BODY]);
    doc.properties_mut().unwrap().json = b"{nope".to_vec();
    assert!(rules(&doc).contains(&DocumentRule::Json));
    let mut doc = document(&[BODY]);
    doc.set_component_reference_data(cw_f3d::ComponentReferenceData::parse(b"[1]"));
    assert!(rules(&doc).contains(&DocumentRule::Json));

    let mut doc = document(&[BODY]);
    doc.manifest_mut()
        .unwrap()
        .modules
        .0
        .push(cw_f3d::ModuleVersion {
            module: "Application".into(),
            version: 2,
        });
    assert!(rules(&doc).contains(&DocumentRule::ModuleTable));

    // An upper-case GUID in a body name, and a history flag that contradicts the extension.
    let upper = "BREP.ABE83F41-701B-4FD5-AE01-0E7AC62A11E2.smb";
    let mut doc = document(&[upper]);
    doc.remove_member(&format!("{FOLDER}/Breps.BlobParts/{BODY}"))
        .unwrap();
    doc.set_member(
        &format!("{FOLDER}/Breps.BlobParts/{upper}"),
        body_part(false),
    )
    .unwrap();
    assert_eq!(rules(&doc), [DocumentRule::BlobNames]);
    let mut doc = document(&[BODY]);
    doc.set_member(&format!("{FOLDER}/Breps.BlobParts/{BODY}"), body_part(true))
        .unwrap();
    assert_eq!(rules(&doc), [DocumentRule::BlobNames]);
}

#[test]
fn flags_the_writer_cannot_honour_are_not_carried_over() {
    let mut bytes = saved(&document(&[BODY]));
    // Set the "deflate option" bits on every local and central header, as another writer
    // might; the content is unchanged.
    let archive = ZipArchive::new(&bytes).unwrap();
    let locals: Vec<usize> = archive
        .entries()
        .iter()
        .map(|e| e.local_header_offset() as usize)
        .collect();
    drop(archive);
    for at in locals {
        bytes[at + 6] |= 0x02;
    }
    let mut p = 0;
    while let Some(k) = bytes[p..].windows(4).position(|w| w == b"PK\x01\x02") {
        bytes[p + k + 8] |= 0x02;
        p += k + 4;
    }
    let mut edited = F3dDocument::open(&bytes).unwrap();
    edited.manifest_mut().unwrap().flag = 0;
    let out = saved(&edited);
    assert!(
        ZipArchive::new(&out)
            .unwrap()
            .entries()
            .iter()
            .all(|e| e.flags() == 0)
    );
}

/// Previews are opaque bytes: any content, PNG or not, loads, is returned unchanged and is
/// saved unchanged; only the layout check reports a preview that is not the stored layout.
#[test]
fn previews_are_never_decoded_or_rejected() {
    let name = format!("{FOLDER}/Previews/small.png");
    for content in [
        b"not an image at all".to_vec(),
        // A truncated PNG: the signature and part of a header.
        b"\x89PNG\r\n\x1a\n\0\0\0\rIHDR\0\0".to_vec(),
    ] {
        let mut doc = document(&[BODY]);
        doc.set_member(&name, content.clone()).unwrap();
        let bytes = doc.save(&SaveOptions::default()).unwrap();
        let opened = F3dDocument::open(&bytes).unwrap();
        opened.parse_all().unwrap();
        assert_eq!(opened.preview().unwrap(), Some(&content[..]));
        assert!(
            opened
                .check()
                .iter()
                .any(|i| i.rule == DocumentRule::PreviewLayout)
        );
        let resaved = opened.save(&SaveOptions::default()).unwrap();
        let again = F3dDocument::open(&resaved).unwrap();
        assert_eq!(again.preview().unwrap(), Some(&content[..]));
    }
}

/// A save writes Fusion's archive metadata on every entry: the UTC save time, flags 0,
/// version made by Unix 4.6, version needed 2.0 for files and 1.0 for folders, internal
/// attributes 0, modes `0100664` and `040775` (with the MS-DOS directory bit), no extra field.
/// Members of at most 4 bytes are stored and larger ones are zstd frames with a checksum, no
/// content size and a 2 MiB window, also for a document in the older grammar.
#[test]
fn a_save_writes_fusions_archive_metadata() {
    let mut doc = document(&[BODY]);
    assert_ne!(doc.manifest().unwrap().format_constant, 0xFFFF_FFFF);
    doc.set_member("four.bin", b"1234".to_vec()).unwrap();
    doc.set_member("five.bin", b"12345".to_vec()).unwrap();
    let before = cw_f3d::document::dos_time_now();
    let bytes = doc.save(&SaveOptions::default()).unwrap();
    let after = cw_f3d::document::dos_time_now();
    let archive = ZipArchive::new(&bytes).unwrap();
    for e in archive.entries() {
        let name = e.decoded_name();
        assert_eq!(e.flags(), 0, "{name}");
        assert_eq!(e.version_made_by(), 0x032E, "{name}");
        assert_eq!(e.internal_attributes(), 0, "{name}");
        assert!(e.extra().is_empty(), "{name}");
        assert!(before <= e.modified() && e.modified() <= after, "{name}");
        if e.is_dir() {
            assert_eq!(e.version_needed(), 10, "{name}");
            assert_eq!(e.external_attributes(), 0x41FD_0010, "{name}");
            assert_eq!(e.method(), Some(Method::Stored), "{name}");
        } else {
            assert_eq!(e.version_needed(), 20, "{name}");
            assert_eq!(e.external_attributes(), 0x81B4_0000, "{name}");
            let want = if e.size() <= 4 {
                Method::Stored
            } else {
                Method::Zstd
            };
            assert_eq!(e.method(), Some(want), "{name}");
            if want == Method::Zstd {
                let raw = archive.raw_data(e).unwrap();
                assert_eq!(raw[..4], [0x28, 0xB5, 0x2F, 0xFD], "{name}");
                assert_eq!(raw[4], 0x04, "{name}: checksum, no content size");
                assert_eq!(raw[5], 0x58, "{name}: 2 MiB window");
            }
        }
    }
    assert_eq!(
        archive.by_name("four.bin").unwrap().method(),
        Some(Method::Stored)
    );
    assert_eq!(
        archive.by_name("five.bin").unwrap().method(),
        Some(Method::Zstd)
    );
}

/// Save times are UTC calendar fields packed as DOS timestamps, seconds rounded down to even.
#[test]
fn save_times_are_packed_utc() {
    use cw_f3d::document::dos_time_utc;
    // 2026-12-22 19:45:31 UTC.
    assert_eq!(
        dos_time_utc(1_797_968_731),
        DosDateTime::new(2026, 12, 22, 19, 45, 30).unwrap()
    );
    // A leap day, and the first second of 1980.
    assert_eq!(
        dos_time_utc(951_782_400),
        DosDateTime::new(2000, 2, 29, 0, 0, 0).unwrap()
    );
    assert_eq!(dos_time_utc(315_532_800), DosDateTime::default());
    // Before 1980 the year field is 0.
    assert_eq!(dos_time_utc(0).date >> 9, 0);
}

/// An explicit method replaces Fusion's rule for that member, and replacing the member's
/// content restores the rule.
#[test]
fn a_member_can_keep_another_compression_method() {
    let mut doc = document(&[BODY]);
    doc.set_member("data.bin", vec![7; 100]).unwrap();
    assert_eq!(doc.member_method("data.bin"), None);
    assert!(doc.set_member_method("data.bin", Some(Method::Deflated)));
    assert!(!doc.set_member_method("missing.bin", Some(Method::Deflated)));
    let bytes = doc.save(&SaveOptions::default()).unwrap();
    let opened = F3dDocument::open(&bytes).unwrap();
    assert_eq!(opened.member_method("data.bin"), Some(Method::Deflated));
    let archive = ZipArchive::new(&bytes).unwrap();
    assert_eq!(
        archive.read(archive.by_name("data.bin").unwrap()).unwrap()[..],
        [7; 100]
    );
    doc.set_member("data.bin", vec![8; 100]).unwrap();
    assert_eq!(doc.member_method("data.bin"), None);
    let bytes = doc.save(&SaveOptions::default()).unwrap();
    let archive = ZipArchive::new(&bytes).unwrap();
    assert_eq!(
        archive.by_name("data.bin").unwrap().method(),
        Some(Method::Zstd)
    );
}
