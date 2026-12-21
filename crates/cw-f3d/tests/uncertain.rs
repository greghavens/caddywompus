//! Choices the samples support but Fusion's current behavior has not confirmed (see
//! `UNCERTAIN.md`). Each test pins the current choice and is ignored until a differential run
//! against Fusion confirms it.

use cw_f3d::blob::{BlobKind, BlobName, IMAGES_FOLDER};
use cw_f3d::document::{DEFAULT_PREVIEW, save_order};
use cw_f3d::manifest::{
    DOCUMENT_TYPE_DESCRIPTION, DOCUMENT_TYPE_NAME, container_version_supported, segment_folder,
};
use cw_f3d::meta::{MetaHeader, MetaStream, MetaTrailer};
use cw_f3d::preview::{PreviewPatterns, PreviewSize, choose_filter, preview_match_ignores_case};
use cw_f3d::properties::{ComponentReference, default_properties_json, reference_json};
use cw_f3d::schema::{APPLICATION_MODULES, CORE_MODULES};
use cw_f3d::{F3dDocument, Manifest, NarrowString, WideString};
use cw_zip::Method;

/// Compare: open in Fusion a document whose application add-in is unavailable (and one with a
/// type from another module, for example a CAM type deriving from a core type) and inspect
/// which objects carry a secondary-index entry when Fusion saves.
#[test]
#[ignore = "needs differential confirmation"]
fn secondary_index_module_lists() {
    assert_eq!(APPLICATION_MODULES, ["Fusion", "MSketch", "Animation"]);
    assert_eq!(
        CORE_MODULES,
        [
            "CommonData",
            "Geometry",
            "Dimension",
            "EntityTracking",
            "Component",
            "Body",
            "Scene",
            "DataModel"
        ]
    );
}

/// Compare: a document with a second persisted segment (if any segment type besides `Design`
/// is ever saved) and the folder name Fusion gives it. Every 2707 sample stores every segment
/// in a folder with the constant suffix `1`, whatever its index.
#[test]
#[ignore = "needs differential confirmation"]
fn segment_folder_naming() {
    assert_eq!(segment_folder("Design"), "Design1");
    assert_eq!(segment_folder("Browser"), "Browser1");
}

/// Compare: thumbnails of archives whose preview member names differ only in case
/// (`fusion/previews/SMALL.PNG`), in the shell and in the application.
#[test]
#[ignore = "needs differential confirmation"]
fn preview_matching_ignores_case() {
    const { assert!(preview_match_ignores_case()) };
}

/// Compare: an archive holding both a `small.png` and a visibly different `big.png`, shown by
/// the desktop shell and by the application.
#[test]
#[ignore = "needs differential confirmation"]
fn default_preview_rule() {
    assert_eq!(
        DEFAULT_PREVIEW,
        (PreviewPatterns::InApp, PreviewSize::Small)
    );
}

/// Compare: `Properties.dat` of a new, empty design saved by the current build.
#[test]
#[ignore = "needs differential confirmation"]
fn properties_form_of_new_documents() {
    assert_eq!(default_properties_json(), b"{}");
}

/// Compare: `ComponentReferenceData.json` of a design with an external component reference,
/// saved locally (member order, whitespace, key spelling).
#[test]
#[ignore = "needs differential confirmation"]
fn component_reference_formatting() {
    let r = ComponentReference {
        entity_id: "42".into(),
        lineage_urn: Some("l".into()),
        version_urn: Some("v".into()),
        version_number: Some("3".into()),
        file_type: Some("f".into()),
        other: Vec::new(),
    };
    assert_eq!(
        reference_json(&[r]).unwrap(),
        r#"{"42":{"lineageURN":"l","versionURN":"v","versionNumber":"3","filetype":"f"}}"#
    );
    assert_eq!(reference_json(&[]).unwrap(), "{}");
}

/// Compare: open in Fusion a document whose container version is not `3-2-0-0`.
#[test]
#[ignore = "needs differential confirmation"]
fn unknown_container_versions_are_accepted() {
    assert!(container_version_supported(&NarrowString::from("9-9-9-9")));
}

/// Compare: save an opened document after adding a body and after deleting one, and compare
/// the member order with Fusion's.
#[test]
#[ignore = "needs differential confirmation"]
fn member_order_of_edited_documents() {
    let names = ["A[Active]/x.dat", "A[Active]/", "Manifest.dat"];
    assert_eq!(save_order(&names, false), [0, 1, 2]);
    assert_eq!(save_order(&names, true), [1, 2, 0]);
}

/// Compare: a design with a canvas or decal image saved locally: the member name in
/// `Images.BlobParts/` and how its record refers to it.
#[test]
#[ignore = "needs differential confirmation"]
fn image_part_naming() {
    assert_eq!(
        BlobKind::classify(IMAGES_FOLDER, "anything.png"),
        Some(BlobKind::Image)
    );
    assert!(BlobName::parse("Image.0f8fad5b-d9cb-469f-a165-70867728950e.png").is_some());
}

/// Compare: the manifest written by a non-English Fusion.
#[test]
#[ignore = "needs differential confirmation"]
fn document_type_names() {
    assert_eq!(DOCUMENT_TYPE_NAME, "Fusion Document");
    assert_eq!(DOCUMENT_TYPE_DESCRIPTION, "A Fusion Document");
}

/// Compare: open in Fusion a manifest whose file-name flag byte is 2.
#[test]
#[ignore = "needs differential confirmation"]
fn file_name_flag_values() {
    let mut m = Manifest::new_design(
        "a".into(),
        "b".into(),
        0,
        Default::default(),
        "c".into(),
        Vec::new(),
    );
    m.original_file_name = None;
    let mut bytes = m.to_vec().unwrap();
    *bytes.last_mut().unwrap() = 2;
    assert!(Manifest::parse(&bytes).is_err());
}

/// Compare: decode a preview saved by the current build and inspect the filter type of each
/// row (pixels are not a byte-parity target, so this only affects size).
#[test]
#[ignore = "needs differential confirmation"]
fn preview_row_filter() {
    let zero = [0u8; 4];
    let small = [1u8; 4];
    assert_eq!(choose_filter([&small, &zero, &small, &small, &small]), 1);
    assert_eq!(choose_filter([&zero, &zero, &zero, &zero, &zero]), 0);
}

/// Compare: a 2707 stream whose header UUID count is nonzero. Every known stream has a zero
/// count; whether Fusion ever writes one, and what the UUIDs mean, is not known. The parser
/// reads the list into `MetaHeader::uuids` and the writer stores it back unchanged.
#[test]
#[ignore = "needs differential confirmation"]
fn meta_2707_uuid_list() {
    let mut header = MetaHeader::design_2707(0);
    header.uuids = Some(vec![WideString::from(
        "035D3711-1234-5678-9ABC-DEF012345678",
    )]);
    let m = MetaStream {
        header,
        types: vec![],
        roots: vec![],
        primary: vec![],
        secondary: vec![],
        next_object_id: 0,
        trailer: Some(MetaTrailer::default()),
    };
    let bytes = m.to_vec().unwrap();
    let p = MetaStream::parse(&bytes).unwrap();
    assert_eq!(
        p.header.uuids,
        Some(vec![WideString::from(
            "035D3711-1234-5678-9ABC-DEF012345678"
        )])
    );
    assert_eq!(p.header.reserved_c, 0);
}

/// Compare: a document Fusion saves with members of 5 through 59 bytes uncompressed and the
/// compression method of those members. The corpus has none: Stored is confirmed for members
/// of 2 and 4 bytes and zstd for 60 bytes and more, so the cut-off in between is not
/// established; every member above the stored size is written with zstd.
#[test]
#[ignore = "needs differential confirmation"]
fn compression_cutoff_2707() {
    assert_eq!(cw_zip::STORED_MAX_SIZE, 4);
    assert_eq!(F3dDocument::method_2707(4), Method::Stored);
    assert_eq!(F3dDocument::method_2707(5), Method::Zstd);
    assert_eq!(F3dDocument::method_2707(59), Method::Zstd);
    assert_eq!(F3dDocument::method_2707(60), Method::Zstd);
}
