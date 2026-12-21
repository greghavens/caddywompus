//! Building, editing, checking and saving documents in memory.

use std::borrow::Cow;

use cw_f3d::preview::{PreviewPatterns, PreviewSize, encode_rgba8};
use cw_f3d::{
    ComponentReferenceData, Design, DocumentRule, F3dDocument, Manifest, MetaHeader,
    ModuleVersions, Properties, RecordData, SaveOptions, Segment, SubAssetManifest, TypeEntry,
};
use cw_zip::{DosDateTime, ZipArchive};

const FOLDER: &str = "FusionAssetName[Active]";
const ASSET_ID: &str = "e96ae757-a8f2-4ffe-a6d7-221e9b3491dc";
const BODY: &str = "BREP.abe83f41-701b-4fd5-ae01-0e7ac62a11e2.smb";

fn wide(name: &str) -> Vec<u8> {
    let mut out = (name.len() as u32).to_le_bytes().to_vec();
    for u in name.encode_utf16() {
        out.extend_from_slice(&u.to_le_bytes());
    }
    out
}

fn design(blob_refs: &[&str]) -> Design<'static> {
    let types = vec![
        TypeEntry {
            id: "98542EB9-A4F2-4137-A808-DBB5B3CD6159".into(),
            ..TypeEntry::default()
        },
        TypeEntry {
            id: "BC84911E-A581-4E51-ABE4-B0F681CFED06".into(),
            parent: "98542EB9-A4F2-4137-A808-DBB5B3CD6159".into(),
            version: 3,
            module: "CommonData".into(),
            objects: Vec::new(),
        },
    ];
    let mut body = vec![0u8];
    for name in blob_refs {
        body.extend_from_slice(&wide(name));
    }
    let records = [
        RecordData {
            type_index: 1,
            id: 0,
            root_name: Cow::Borrowed(b"ComponentsRoot"),
            body: Cow::Owned(body),
            section: None,
        },
        RecordData {
            type_index: 1,
            id: 2,
            root_name: Cow::Borrowed(b""),
            body: Cow::Borrowed(&[1, 2, 3]),
            section: None,
        },
    ];
    Design::build(MetaHeader::design(0x0800_2A36), types, &records, 3).unwrap()
}

fn document(blob_refs: &[&str]) -> F3dDocument<'static> {
    let mut doc = F3dDocument::new();
    // Deliberately added out of Fusion's order.
    doc.set_design(FOLDER, "Design1", design(blob_refs));
    doc.set_member(
        &format!("{FOLDER}/Breps.BlobParts/{BODY}"),
        b"opaque".to_vec(),
    );
    doc.set_component_reference_data(ComponentReferenceData::default());
    doc.set_properties(Properties::default());
    let mut modules = ModuleVersions::default();
    modules.set("Application", 1);
    doc.set_manifest(Manifest::new_design(
        "7c06fbf2-a12d-407f-a4f0-9ffff1d7e657".into(),
        "c9e099db-bbb8-47b0-86c9-c9282211d1a7".into(),
        0x0800_2A36,
        modules.clone(),
        ASSET_ID.into(),
        vec!["FusionAssetName".into()],
    ));
    doc.set_sub_asset_manifest(
        FOLDER,
        SubAssetManifest {
            name: "FusionAssetName".into(),
            asset_id: ASSET_ID.into(),
            version_id: "53dc527a-7205-4c58-aa88-31c6ef34f14d".into(),
            asset_type: "FusionAssetType".into(),
            format_constant: 14,
            modules,
            base_asset_type: "Neutron3DAssetType".into(),
            flag: 0,
            sub_type: "".into(),
            dependencies: Vec::new(),
            counter: 13,
            segments: vec![Segment::design()],
        },
    );
    let pixels = vec![200u8; 256 * 256 * 4];
    doc.set_member(
        &format!("{FOLDER}/Previews/small.png"),
        encode_rgba8(256, 256, &pixels).unwrap(),
    );
    doc.add_folder(&format!("{FOLDER}/Images.BlobParts/"));
    doc
}

#[test]
fn a_built_document_is_well_formed_and_saved_in_fusion_order() {
    let doc = document(&[BODY]);
    assert!(doc.check().is_empty(), "{:?}", doc.check());
    let options = SaveOptions {
        modified: Some(DosDateTime::new(2026, 12, 20, 18, 30, 0).unwrap()),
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
    assert!(
        archive
            .entries()
            .iter()
            .all(|e| e.modified() == options.modified.unwrap())
    );

    let again = F3dDocument::open(&bytes).unwrap();
    assert!(again.check().is_empty());
    assert_eq!(again.save(&SaveOptions::default()).unwrap(), bytes);
    let reencoded = again
        .save(&SaveOptions {
            reencode: true,
            ..SaveOptions::default()
        })
        .unwrap();
    assert_eq!(reencoded, bytes);

    let active = again.active_sub_asset().unwrap();
    assert_eq!(active.name(), "FusionAssetName");
    let blob = active.blob(BODY).unwrap();
    assert_eq!(active.blob_data(&blob).unwrap(), b"opaque");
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
            .any(|i| i.rule == DocumentRule::Segments && i.detail.contains("Browser2"))
    );
}

#[test]
fn removing_and_replacing_members() {
    let mut doc = document(&[BODY]);
    let bytes = doc.save(&SaveOptions::default()).unwrap();
    let mut doc2 = F3dDocument::open(&bytes).unwrap();
    assert!(doc2.remove_member(&format!("{FOLDER}/Previews/small.png")));
    assert!(!doc2.remove_member("nope"));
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
    );
    doc.set_member(
        &format!("{FOLDER}/Design1/BulkStream.dat"),
        other.bulk().to_vec(),
    );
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
