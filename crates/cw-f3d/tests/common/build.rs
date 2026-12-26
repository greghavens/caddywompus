//! A small, well-formed design document built in memory, for tests that must not depend on the
//! sample archives.

use std::borrow::Cow;

use cw_f3d::preview::encode_rgba8;
use cw_f3d::{
    ComponentReferenceData, Design, F3dDocument, Manifest, MetaHeader, ModuleVersions, Properties,
    RecordData, Segment, SubAssetManifest, TypeEntry,
};
use cw_sab::{Header, Token, Writer};

pub const FOLDER: &str = "FusionAssetName[Active]";
pub const ASSET_ID: &str = "e96ae757-a8f2-4ffe-a6d7-221e9b3491dc";
pub const BODY: &str = "BREP.abe83f41-701b-4fd5-ae01-0e7ac62a11e2.smb";
pub const BUILD_STAMP: u32 = 0x0800_FACE;

/// The base entity type, a core (`CommonData`) type and an application (`Fusion`) type below it.
pub const BASE_TYPE: &str = "98542EB9-A4F2-4137-A808-DBB5B3CD6159";
pub const CORE_TYPE: &str = "BC84911E-A581-4E51-ABE4-B0F681CFED06";
pub const APP_TYPE: &str = "C3423E04-7E85-4B44-8E31-A5FA9C100052";

/// `name` as a stored wide string.
pub fn wide(name: &str) -> Vec<u8> {
    let units: Vec<u16> = name.encode_utf16().collect();
    let mut out = (units.len() as u32).to_le_bytes().to_vec();
    for u in units {
        out.extend_from_slice(&u.to_le_bytes());
    }
    out
}

/// A valid binary body part, with or without the history flag.
pub fn body_part(history: bool) -> Vec<u8> {
    let header = Header::fusion("ASM 227.0.0.0 SYNTH", "", 1, history).unwrap();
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
    w.end_marker(header.marker_word()).unwrap();
    w.into_inner()
}

/// The type table: base, core, application.
pub fn types() -> Vec<TypeEntry> {
    let t = |id: &str, parent: &str, module: &str, version: u32| TypeEntry {
        id: id.into(),
        parent: parent.into(),
        version,
        module: module.into(),
        objects: Vec::new(),
    };
    vec![
        t(BASE_TYPE, "", "", 0),
        t(CORE_TYPE, BASE_TYPE, "CommonData", 1),
        t(APP_TYPE, CORE_TYPE, "Fusion", 2),
    ]
}

/// Two core records (object 0, a root whose body names `blob_refs`, and object 2) and one
/// application record with a base section (object 5).
pub fn records(blob_refs: &[&str]) -> Vec<RecordData<'static>> {
    let mut body = vec![0u8];
    for name in blob_refs {
        body.extend_from_slice(&wide(name));
    }
    vec![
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
        RecordData {
            type_index: 2,
            id: 5,
            root_name: Cow::Borrowed(b""),
            body: Cow::Borrowed(&[0, 7]),
            section: Some(cw_f3d::SectionData {
                type_index: 1,
                root_name: Cow::Borrowed(b""),
                data: Cow::Borrowed(&[1, 8, 8]),
            }),
        },
    ]
}

pub fn design(blob_refs: &[&str]) -> Design<'static> {
    Design::build(
        MetaHeader::design(BUILD_STAMP),
        types(),
        &records(blob_refs),
        6,
    )
    .unwrap()
}

pub fn sub_asset_manifest(modules: ModuleVersions) -> SubAssetManifest {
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
        physical_change_guid: None,
        dependencies: Vec::new(),
        counter: 13,
        extended: None,
        counter2: None,
        segments: vec![Segment::design()],
    }
}

/// A complete document: manifests, properties, references, one design segment whose root
/// record names `blob_refs`, the body part [`BODY`], a preview and the empty images folder.
/// Members are added out of Fusion's order on purpose.
pub fn document(blob_refs: &[&str]) -> F3dDocument<'static> {
    let mut doc = F3dDocument::new();
    doc.set_design(FOLDER, "Design1", design(blob_refs));
    doc.set_member(
        &format!("{FOLDER}/Breps.BlobParts/{BODY}"),
        body_part(false),
    )
    .unwrap();
    doc.set_component_reference_data(ComponentReferenceData::default());
    doc.set_properties(Properties::default());
    let mut modules = ModuleVersions::default();
    modules.set("Application", 1);
    doc.set_manifest(Manifest::new_design(
        "7c06fbf2-a12d-407f-a4f0-9ffff1d7e657".into(),
        "c9e099db-bbb8-47b0-86c9-c9282211d1a7".into(),
        BUILD_STAMP,
        modules.clone(),
        ASSET_ID.into(),
        vec!["FusionAssetName".into()],
    ));
    doc.set_sub_asset_manifest(FOLDER, sub_asset_manifest(modules));
    let pixels = vec![200u8; 256 * 256 * 4];
    doc.set_member(
        &format!("{FOLDER}/Previews/small.png"),
        encode_rgba8(256, 256, &pixels).unwrap(),
    )
    .unwrap();
    doc.add_folder(&format!("{FOLDER}/Images.BlobParts/"));
    doc
}
