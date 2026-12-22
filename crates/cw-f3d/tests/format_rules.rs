//! Format rules of the documents the application writes and reads, checked through the
//! crate's API: type-table sections, segment folders, previews, properties and component
//! references, manifests, images, the 2707 header and compression, and the `.c3d` mapping.

mod common;

use std::fs;
use std::path::PathBuf;
use std::sync::atomic::{AtomicUsize, Ordering};

use common::build;
use cw_c3d::Container;
use cw_f3d::blob::{BlobKind, BlobName, IMAGES_FOLDER, image_part_name};
use cw_f3d::document::save_order;
use cw_f3d::manifest::{
    DOCUMENT_TYPE_DESCRIPTION, DOCUMENT_TYPE_NAME, segment_folder, segment_folders,
};
use cw_f3d::meta::{MetaHeader, MetaStream, MetaTrailer, NIL_GUID};
use cw_f3d::preview::{PreviewPatterns, PreviewSize, choose_filter, preview_match_ignores_case};
use cw_f3d::properties::{
    ComponentReference, ComponentReferenceData, default_properties_json, reference_json,
};
use cw_f3d::schema::{CORE_MODULES, is_core_module};
use cw_f3d::{F3dDocument, Manifest, NarrowString, Segment, WideString};
use cw_zip::Method;

/// Core-ness is a per-module property: the core set holds the core add-ins and nothing else,
/// so application modules and other add-ins are non-core, matched case-sensitively.
#[test]
fn secondary_index_core_modules() {
    for core in [
        "CommonData",
        "Geometry",
        "DataModel",
        "ACT",
        "NsBrowser",
        "TypeScript_Core",
    ] {
        assert!(is_core_module(core.as_bytes()), "{core}");
    }
    for other in [
        "Fusion",
        "MSketch",
        "Animation",
        "CAM",
        "",
        "commondata",
        "BrowserAddInIdentifier",
    ] {
        assert!(!is_core_module(other.as_bytes()), "{other}");
    }
    assert_eq!(CORE_MODULES.len(), 29);
}

/// A segment's folder is its name plus the count of same-named segments up to it; the index
/// plays no part.
#[test]
fn segment_folder_naming() {
    let seg = |index, name: &str| Segment {
        index,
        name: name.into(),
        segment_type: name.into(),
    };
    assert_eq!(segment_folder("Design", 1), "Design1");
    assert_eq!(
        segment_folders(&[seg(0, "Design"), seg(5, "Browser"), seg(6, "Browser")]),
        ["Design1", "Browser1", "Browser2"]
    );
}

/// Preview member names are matched ignoring case, by both pattern sets.
#[test]
fn preview_matching_ignores_case() {
    const { assert!(preview_match_ignores_case()) };
    let mut doc = F3dDocument::new();
    let name = "fusionassetname[active]/PREVIEWS/SMALL.PNG";
    doc.set_member(name, vec![1, 2, 3]).unwrap();
    for set in [PreviewPatterns::InApp, PreviewPatterns::Shell] {
        assert_eq!(doc.preview_member(set, PreviewSize::Small), Some(name));
    }
}

/// The document thumbnail is the design sub-asset's small preview; the shell picks the size
/// from the requested width and never falls back to the other size.
#[test]
fn default_preview_rule() {
    let mut doc = build::document(&[build::BODY]);
    let small = doc
        .member_data(&format!("{}/Previews/small.png", build::FOLDER))
        .unwrap()
        .to_vec();
    let big_name = format!("{}/Previews/big.png", build::FOLDER);
    doc.set_member(&big_name, vec![9; 16]).unwrap();
    assert_eq!(doc.preview().unwrap(), Some(&small[..]));
    assert_eq!(PreviewSize::for_width(256), PreviewSize::Small);
    assert_eq!(PreviewSize::for_width(257), PreviewSize::Big);
    assert_eq!(
        doc.preview_member(PreviewPatterns::Shell, PreviewSize::for_width(1024)),
        Some(big_name.as_str())
    );
    doc.remove_member(&format!("{}/Previews/small.png", build::FOLDER))
        .unwrap();
    assert_eq!(
        doc.preview_member(PreviewPatterns::Shell, PreviewSize::Small),
        None
    );
    assert_eq!(doc.preview().unwrap(), None);
}

/// A design saved by the application stores the empty JSON object as its properties.
#[test]
fn properties_form_of_new_documents() {
    assert_eq!(default_properties_json(), b"{}");
}

/// Component references are compact JSON keyed by object id, members in the order
/// `versionURN`, `versionNumber`, `lineageURN`, `filetype`, each only when present; stored
/// text is re-written compactly in its own order.
#[test]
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
        r#"{"42":{"versionURN":"v","versionNumber":"3","lineageURN":"l","filetype":"f"}}"#
    );
    let local = ComponentReference {
        entity_id: "42".into(),
        file_type: Some("f".into()),
        ..ComponentReference::default()
    };
    assert_eq!(
        reference_json(&[local]).unwrap(),
        r#"{"42":{"filetype":"f"}}"#
    );
    assert_eq!(reference_json(&[]).unwrap(), "{}");
    assert_eq!(
        ComponentReferenceData::parse(br#"{ "1" : {} }"#).to_vec(),
        br#"{"1":{}}"#
    );
}

/// Any container version is accepted on read; the writer stores its own.
#[test]
fn unknown_container_versions_are_accepted() {
    let written = new_manifest().to_vec().unwrap();
    // The container version is the first field: a count, then the narrow text.
    let mut stored = written.clone();
    stored[4..11].copy_from_slice(b"9-9-9-9");
    let parsed = Manifest::parse(&stored).unwrap();
    assert_eq!(parsed.container_version, NarrowString::from("9-9-9-9"));
    assert_eq!(parsed.to_vec().unwrap(), written);
}

/// An opened document keeps its order; once members were added or removed the save walks the
/// folder tree breadth-first: every folder level by level, then the top-level files, then
/// each folder's files in the same folder order, creation order inside each folder.
#[test]
fn member_order_of_edited_documents() {
    let names = [
        "Manifest.dat",
        "A/",
        "A/x/",
        "A/x/f",
        "A/x/deep/",
        "A/x/deep/i",
        "A/y/",
        "A/y/g",
        "A/Manifest.dat",
        "B/",
        "B/x/",
        "B/x/h",
        "B/Manifest.dat",
    ];
    assert_eq!(
        save_order(&names, false),
        (0..names.len()).collect::<Vec<_>>()
    );
    let ordered: Vec<&str> = save_order(&names, true)
        .into_iter()
        .map(|i| names[i])
        .collect();
    assert_eq!(
        ordered,
        [
            "A/",
            "B/",
            "A/x/",
            "A/y/",
            "B/x/",
            "A/x/deep/",
            "Manifest.dat",
            "A/Manifest.dat",
            "B/Manifest.dat",
            "A/x/f",
            "A/y/g",
            "B/x/h",
            "A/x/deep/i",
        ]
    );
}

/// Image parts are named `Image.<lowercase guid>.<extension>`; records refer to them by file
/// name, matched ignoring case; a part no record refers to is dropped when saving.
#[test]
fn image_part_naming() {
    const GUID: &str = "0F8FAD5B-D9CB-469F-A165-70867728950E";
    assert_eq!(
        image_part_name(GUID, Some(".PNG")),
        "Image.0f8fad5b-d9cb-469f-a165-70867728950e.png"
    );
    assert!(image_part_name(GUID, Some("jpeg")).ends_with(".jpg"));
    assert!(image_part_name(GUID, Some("TIFF")).ends_with(".tif"));
    assert!(image_part_name(GUID, None).ends_with(".jpg"));
    assert!(image_part_name(GUID, Some("")).ends_with(".jpg"));
    let name = image_part_name(GUID, Some("png"));
    let parsed = BlobName::parse(&name).unwrap();
    assert_eq!((parsed.prefix, parsed.extension), ("Image", "png"));
    assert_eq!(
        BlobKind::classify(IMAGES_FOLDER, "anything.png"),
        Some(BlobKind::Image)
    );

    // The record names the part with an upper-case GUID; the stored name is lower case.
    let recorded = format!("Image.{GUID}.png");
    let mut doc = build::document(&[build::BODY, &recorded]);
    let kept = format!("{}/{IMAGES_FOLDER}/{name}", build::FOLDER);
    let unreferenced = format!(
        "{}/{IMAGES_FOLDER}/{}",
        build::FOLDER,
        image_part_name("6ba7b810-9dad-11d1-80b4-00c04fd430c8", Some("jpg"))
    );
    let other_name = format!("{}/{IMAGES_FOLDER}/picture.png", build::FOLDER);
    for path in [&kept, &unreferenced, &other_name] {
        doc.set_member(path, vec![1, 2, 3]).unwrap();
    }
    assert!(doc.check().is_empty(), "{:?}", doc.check());
    let sub = doc.active_sub_asset().unwrap();
    assert_eq!(sub.blob(&recorded).map(|b| b.path), Some(kept.as_str()));
    assert_eq!(sub.unreferenced_images(), [unreferenced.as_str()]);
    let saved = doc.save(&cw_f3d::SaveOptions::default()).unwrap();
    let reopened = F3dDocument::open(&saved).unwrap();
    let names: Vec<&str> = reopened.member_names().collect();
    assert!(names.contains(&kept.as_str()));
    assert!(names.contains(&other_name.as_str()));
    assert!(!names.contains(&unreferenced.as_str()));
    // An image referenced twice breaks the reference rule.
    let mut twice = build::document(&[build::BODY, &recorded, &recorded]);
    twice.set_member(&kept, vec![1]).unwrap();
    assert!(!twice.check().is_empty());
}

/// The type texts written are the English ones; texts in another language are read and
/// replaced by these when written.
#[test]
fn document_type_names() {
    assert_eq!(DOCUMENT_TYPE_NAME, "Fusion Document");
    assert_eq!(DOCUMENT_TYPE_DESCRIPTION, "A Fusion Document");
    // A manifest stored with a translated name of the same length.
    let written = new_manifest().to_vec().unwrap();
    let utf16 = |s: &str| -> Vec<u8> { s.encode_utf16().flat_map(u16::to_le_bytes).collect() };
    let english = utf16(DOCUMENT_TYPE_NAME);
    let at = written
        .windows(english.len())
        .position(|w| w == english.as_slice())
        .unwrap();
    let mut stored = written.clone();
    stored[at..at + english.len()].copy_from_slice(&utf16("Fusion-Dokument"));
    let parsed = Manifest::parse(&stored).unwrap();
    assert_eq!(parsed.type_name.to_string(), "Fusion-Dokument");
    assert_eq!(parsed.to_vec().unwrap(), written);
}

/// The file-name flag is a boolean: any nonzero byte means no file name follows, and the
/// writer stores 1.
#[test]
fn file_name_flag_values() {
    let m = new_manifest();
    let mut bytes = m.to_vec().unwrap();
    *bytes.last_mut().unwrap() = 2;
    let parsed = Manifest::parse(&bytes).unwrap();
    assert_eq!(parsed.original_file_name, None);
    assert_eq!(parsed.to_vec().unwrap(), m.to_vec().unwrap());
    assert_eq!(*m.to_vec().unwrap().last().unwrap(), 1);
}

fn new_manifest() -> Manifest {
    Manifest::new_design(
        "a".into(),
        "b".into(),
        0,
        Default::default(),
        "c".into(),
        Vec::new(),
    )
}

/// Each row takes the filter with the smallest sum of absolute signed-byte values; ties go to
/// the earlier filter, and bytes of 128 and above count by their signed magnitude.
#[test]
fn preview_row_filter() {
    let zero = [0u8; 4];
    let small = [1u8; 4];
    assert_eq!(choose_filter([&small, &zero, &small, &small, &small]), 1);
    assert_eq!(choose_filter([&zero, &zero, &zero, &zero, &zero]), 0);
    assert_eq!(choose_filter([&small, &small, &zero, &zero, &small]), 2);
    // 0xFF is -1: cost 4, cheaper than four 2s.
    let minus_one = [0xFFu8; 4];
    let two = [2u8; 4];
    assert_eq!(choose_filter([&two, &two, &two, &two, &minus_one]), 4);
}

/// The 2707 header's UUID list holds the segment's previously saved version ids: read in any
/// accepted UUID form, kept and written as canonical lowercase dashed text; a malformed entry
/// reads and writes as the nil GUID.
#[test]
fn meta_2707_uuid_list() {
    let mut header = MetaHeader::design_2707(0);
    header.uuids = Some(vec![WideString::from(
        "{035D3711-1234-5678-9ABC-DEF012345678}",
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
    let canonical = "035d3711-1234-5678-9abc-def012345678";
    let p = MetaStream::parse(&bytes).unwrap();
    assert_eq!(p.header.uuids, Some(vec![WideString::from(canonical)]));
    assert_eq!(p.header.reserved_c, 0);
    assert_eq!(p.to_vec().unwrap(), bytes);
    // A stored id that is not a UUID makes the stream unreadable.
    let utf16: Vec<u8> = canonical
        .encode_utf16()
        .flat_map(u16::to_le_bytes)
        .collect();
    let at = bytes
        .windows(utf16.len())
        .position(|w| w == utf16.as_slice())
        .unwrap();
    // A stored id that is not a UUID does not make the stream unreadable: it reads as the nil
    // GUID, and the writer stores the nil GUID for one.
    let mut bad = bytes.clone();
    bad[at] = b'g';
    let p = MetaStream::parse(&bad).unwrap();
    assert_eq!(p.header.uuids, Some(vec![WideString::from(NIL_GUID)]));
    let mut invalid = m;
    invalid.header.uuids = Some(vec![WideString::from("not-a-uuid")]);
    let written = MetaStream::parse(&invalid.to_vec().unwrap()).unwrap();
    assert_eq!(written.header.uuids, Some(vec![WideString::from(NIL_GUID)]));
}

/// 2707 stores members of at most 4 bytes and compresses every larger one with zstd, size
/// being the only test.
#[test]
fn compression_cutoff_2707() {
    assert_eq!(cw_zip::STORED_MAX_SIZE, 4);
    assert_eq!(F3dDocument::method_2707(0), Method::Stored);
    assert_eq!(F3dDocument::method_2707(4), Method::Stored);
    assert_eq!(F3dDocument::method_2707(5), Method::Zstd);
    assert_eq!(F3dDocument::method_2707(59), Method::Zstd);
    assert_eq!(F3dDocument::method_2707(60), Method::Zstd);
}

/// A fresh scratch directory under the system temp dir, unique per call.
fn scratch(tag: &str) -> PathBuf {
    static COUNTER: AtomicUsize = AtomicUsize::new(0);
    let dir = std::env::temp_dir().join(format!(
        "cw-f3d-format-rules-{}-{}-{}",
        std::process::id(),
        COUNTER.fetch_add(1, Ordering::Relaxed),
        tag
    ));
    fs::create_dir_all(&dir).unwrap();
    dir
}

/// The `.c3d` mapping references every `blob/*` section it stages, including the preview and
/// `PersistMembers.physmat` that no record references, so the container's set-membership
/// save policy holds.
#[test]
fn c3d_references_every_blob_section() {
    let mut doc = build::document(&[build::BODY]);
    // The physical-material member no known document references, and the preview (not a blob
    // part at all): neither is referenced from any record, yet both are staged as blobs.
    doc.set_member(
        &format!(
            "{}/ProteinAssets.BlobParts/PersistMembers.physmat",
            build::FOLDER
        ),
        vec![0, 1, 2, 3],
    )
    .unwrap();
    let dir = scratch("blob-refs");
    let path = dir.join("doc.c3d");
    cw_f3d::to_c3d(&path, &doc, "test").unwrap();
    let container = Container::open(&path).unwrap();
    let head = container.head().cloned().expect("head commit");
    let mut refs = head.blob_refs;
    refs.sort();
    let mut expected = vec![
        format!("blob/{}/Previews/small.png", build::FOLDER),
        format!("blob/{}/Breps.BlobParts/{}", build::FOLDER, build::BODY),
        format!(
            "blob/{}/ProteinAssets.BlobParts/PersistMembers.physmat",
            build::FOLDER
        ),
    ];
    expected.sort();
    assert_eq!(refs, expected);
    drop(container);
    fs::remove_dir_all(&dir).ok();
}

/// Besides the content sections the `.c3d` mapping stores `doc/layout` (the ordered member
/// list, folders included) and `doc/writer-options`, so the rebuild reproduces member order
/// and the uniform save time.
#[test]
fn c3d_extra_section_ids() {
    let doc = build::document(&[build::BODY]);
    let dir = scratch("section-ids");
    let path = dir.join("doc.c3d");
    cw_f3d::to_c3d(&path, &doc, "test").unwrap();
    let container = Container::open(&path).unwrap();
    let head = container.head().cloned().expect("head commit");
    assert!(head.sections.contains_key(cw_f3d::c3d::DOC_LAYOUT));
    assert!(head.sections.contains_key(cw_f3d::c3d::DOC_WRITER_OPTIONS));
    let layout = container
        .read_section(&head, cw_f3d::c3d::DOC_LAYOUT)
        .unwrap();
    let layout: Vec<String> = serde_json::from_slice(&layout).unwrap();
    let names: Vec<String> = doc.member_names().map(str::to_owned).collect();
    assert_eq!(layout, names);
    drop(container);
    fs::remove_dir_all(&dir).ok();
}

/// The `.c3d` mapping stores every member verbatim, so a section's content equals its
/// member's bytes exactly and the rebuilt archive is byte-identical.
#[test]
fn c3d_sections_are_verbatim() {
    let doc = build::document(&[build::BODY]);
    let dir = scratch("verbatim");
    let path = dir.join("doc.c3d");
    cw_f3d::to_c3d(&path, &doc, "test").unwrap();
    let container = Container::open(&path).unwrap();
    let head = container.head().cloned().expect("head commit");
    let meta = container
        .read_section(&head, cw_f3d::c3d::DOC_META)
        .unwrap();
    assert_eq!(meta, doc.member_data("Manifest.dat").unwrap());
    let body_path = format!("{}/Breps.BlobParts/{}", build::FOLDER, build::BODY);
    let body = container
        .read_section(&head, &format!("blob/{body_path}"))
        .unwrap();
    assert_eq!(body, doc.member_data(&body_path).unwrap());
    drop(container);
    fs::remove_dir_all(&dir).ok();
}
