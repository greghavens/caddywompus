//! Property-based invariants of the readers and writers.

use std::borrow::Cow;

use cw_f3d::blob::scan_blob_references;
use cw_f3d::preview::{IDAT_CHUNK_SIZE, ImageHeader, Pattern, write_png};
use cw_f3d::schema::base_section_type;
use cw_f3d::{
    Dependency, Design, Manifest, MetaHeader, MetaStream, ModuleVersion, ModuleVersions,
    NarrowString, Png, Properties, RecordData, SectionData, Segment, SubAssetExtended,
    SubAssetManifest, TypeEntry, TypeHierarchy, WideString,
};
use proptest::prelude::*;

fn narrow() -> impl Strategy<Value = NarrowString> {
    proptest::collection::vec(any::<u8>(), 0..24).prop_map(NarrowString::from_bytes)
}

fn wide() -> impl Strategy<Value = WideString> {
    proptest::collection::vec(any::<u16>(), 0..24).prop_map(WideString::from_units)
}

fn modules() -> impl Strategy<Value = ModuleVersions> {
    proptest::collection::vec((narrow(), any::<u32>()), 0..6).prop_map(|v| {
        ModuleVersions(
            v.into_iter()
                .map(|(module, version)| ModuleVersion { module, version })
                .collect(),
        )
    })
}

prop_compose! {
    fn manifest()(
        strings in proptest::collection::vec(wide(), 7),
        build_stamp in any::<u32>(),
        format_constant in proptest::sample::select(vec![
            cw_f3d::manifest::FORMAT_CONSTANT,
            cw_f3d::manifest::FORMAT_CONSTANT_2707,
        ]),
        modules in modules(),
        version_history in proptest::collection::vec(wide(), 0..5),
        flag in any::<u8>(),
        asset_names in proptest::collection::vec(wide(), 0..4),
        reserved in any::<u32>(),
        original_file_name in proptest::option::of(wide()),
        build_version in proptest::option::of(any::<u64>()),
        trailing_name in proptest::option::of(wide()),
    ) -> Manifest {
        // The writer always stores its own container version and type fields, so those are
        // fixed. The 2707 grammar always stores the build version and the trailing name; the old grammar
        // stores neither, which is what the reader produces for it.
        let is_2707 = format_constant == cw_f3d::manifest::FORMAT_CONSTANT_2707;
        Manifest {
            container_version: cw_f3d::manifest::CONTAINER_VERSION.into(),
            document_type: cw_f3d::manifest::DOCUMENT_TYPE.into(),
            extension: cw_f3d::manifest::EXTENSION.into(),
            type_name: cw_f3d::manifest::DOCUMENT_TYPE_NAME.into(),
            type_description: cw_f3d::manifest::DOCUMENT_TYPE_DESCRIPTION.into(),
            document_id: strings[3].clone(),
            version_id: strings[4].clone(),
            build_stamp,
            format_constant,
            build_version: if is_2707 {
                Some(build_version.unwrap_or(0))
            } else {
                None
            },
            modules,
            version_history,
            flag,
            active_asset_id: strings[5].clone(),
            asset_names,
            reserved,
            original_file_name,
            trailing_name: if is_2707 {
                Some(trailing_name.unwrap_or_default())
            } else {
                None
            },
        }
    }
}

prop_compose! {
    fn sub_manifest()(
        ids in proptest::collection::vec(wide(), 3),
        texts in proptest::collection::vec(narrow(), 3),
        format_constant in proptest::sample::select(vec![
            cw_f3d::manifest::FORMAT_CONSTANT,
            cw_f3d::manifest::FORMAT_CONSTANT_2707,
        ]),
        modules in modules(),
        flag in any::<u8>(),
        deps in proptest::collection::vec((any::<u32>(), wide(), wide(), any::<u32>(), any::<u32>()), 0..3),
        counter in any::<u32>(),
        ext in (any::<u32>(), wide(), wide(), any::<u32>(), any::<u32>(), wide()),
        counter2 in proptest::option::of(any::<u32>()),
        segments in proptest::collection::vec((any::<u32>(), narrow(), narrow()), 0..3),
    ) -> SubAssetManifest {
        let (zero, guid_a, guid_b, ext_flag, count, zero_guid) = ext;
        // The 2707 grammar always stores the second counter word; the reader produces
        // `None` for it in the old grammar.
        let is_2707 = format_constant == cw_f3d::manifest::FORMAT_CONSTANT_2707;
        SubAssetManifest {
            name: ids[0].clone(),
            asset_id: ids[1].clone(),
            version_id: ids[2].clone(),
            asset_type: texts[0].clone(),
            format_constant,
            modules,
            base_asset_type: texts[1].clone(),
            flag,
            sub_type: texts[2].clone(),
            physical_change_guid: None,
            dependencies: deps
                .into_iter()
                .map(|(kind, asset_id, version_id, flag, value)| Dependency {
                    kind,
                    asset_id,
                    version_id,
                    flag,
                    value,
                })
                .collect(),
            counter,
            // The reader produces the extended block exactly for a counter of `1` in the
            // 2707 grammar, so the strategy must store one there and nowhere else.
            extended: if is_2707 && counter == 1 {
                Some(SubAssetExtended {
                    zero,
                    guid_a,
                    guid_b,
                    flag: ext_flag,
                    count,
                    zero_guid,
                })
            } else {
                None
            },
            counter2: if is_2707 {
                Some(counter2.unwrap_or(0))
            } else {
                None
            },
            segments: segments
                .into_iter()
                .map(|(index, segment_type, name)| Segment { index, segment_type, name })
                .collect(),
        }
    }
}

/// A type table: a base type, then types with a random earlier parent and module.
fn types() -> impl Strategy<Value = Vec<TypeEntry>> {
    let modules = ["", "CommonData", "Geometry", "Fusion", "MSketch", "CAM"];
    proptest::collection::vec(
        (any::<prop::sample::Index>(), 0..modules.len(), any::<u32>()),
        1..12,
    )
    .prop_map(move |spec| {
        let mut types = vec![TypeEntry {
            id: "base".into(),
            ..TypeEntry::default()
        }];
        for (i, (parent, module, version)) in spec.into_iter().enumerate() {
            let parent = parent.index(types.len());
            types.push(TypeEntry {
                id: format!("type-{i}").into(),
                parent: types[parent].id.clone(),
                version,
                module: modules[module].into(),
                objects: Vec::new(),
            });
        }
        types
    })
}

/// A type table and records whose sections follow the module rule.
fn segment() -> impl Strategy<Value = (Vec<TypeEntry>, Vec<RecordData<'static>>, u64)> {
    types()
        .prop_flat_map(|types| {
            let n = types.len();
            let records = proptest::collection::btree_map(
                0u64..10_000,
                (
                    0..n,
                    proptest::option::of("[A-Za-z]{1,12}"),
                    proptest::collection::vec(any::<u8>(), 0..40),
                    proptest::collection::vec(any::<u8>(), 0..40),
                ),
                0..30,
            );
            (Just(types), records, 1u64..100)
        })
        .prop_map(|(types, mut records, extra)| {
            // Object 0 always exists and is a root.
            let first = records
                .entry(0)
                .or_insert_with(|| (0, None, Vec::new(), Vec::new()));
            first.1.get_or_insert_with(|| "AssetSettings".to_owned());
            let hierarchy = TypeHierarchy::new(&types).unwrap();
            let max = records.keys().last().copied().unwrap_or(0);
            let records = records
                .into_iter()
                .map(|(id, (ty, root, body, core))| {
                    let root: Vec<u8> = root.map(String::into_bytes).unwrap_or_default();
                    let section =
                        base_section_type(&types, &hierarchy, ty).map(|core_ty| SectionData {
                            type_index: core_ty as u32,
                            root_name: Cow::Owned(root.clone()),
                            data: Cow::Owned(core),
                        });
                    RecordData {
                        type_index: ty as u32,
                        id,
                        root_name: Cow::Owned(root),
                        body: Cow::Owned(body),
                        section,
                    }
                })
                .collect();
            (types, records, max + extra)
        })
}

proptest! {
    #[test]
    fn manifests_round_trip(m in manifest()) {
        prop_assert_eq!(Manifest::parse(&m.to_vec().unwrap()).unwrap(), m);
    }

    #[test]
    fn sub_asset_manifests_round_trip(m in sub_manifest()) {
        prop_assert_eq!(SubAssetManifest::parse(&m.to_vec().unwrap()).unwrap(), m);
    }

    #[test]
    fn truncated_manifests_are_rejected(m in manifest(), cut in any::<prop::sample::Index>()) {
        let bytes = m.to_vec().unwrap();
        let cut = cut.index(bytes.len());
        prop_assert!(Manifest::parse(&bytes[..cut]).is_err());
    }

    #[test]
    fn properties_round_trip(json in proptest::collection::vec(any::<u8>(), 0..64)) {
        let p = Properties { json };
        prop_assert_eq!(Properties::parse(&p.to_vec().unwrap()).unwrap(), p);
    }

    #[test]
    fn segments_build_parse_and_rebuild((types, records, next) in segment()) {
        let design = Design::build(MetaHeader::design(7), types.clone(), &records, next).unwrap();
        prop_assert!(design.check().is_empty(), "{:?}", design.check());
        let meta_bytes = design.meta_bytes().unwrap();
        let meta = MetaStream::parse(&meta_bytes).unwrap();
        prop_assert_eq!(&meta, design.meta());
        let parsed = Design::parse(&meta_bytes, Cow::Borrowed(design.bulk())).unwrap();
        let back = parsed.to_records().unwrap();
        prop_assert_eq!(&back, &records);
        let rebuilt = Design::build(meta.header.clone(), meta.types.clone(), &back, next).unwrap();
        prop_assert_eq!(rebuilt.bulk(), design.bulk());
        prop_assert_eq!(rebuilt.meta(), design.meta());
        // Every object is in exactly one type list and every root has a name.
        let total: usize = meta.types.iter().map(|t| t.objects.len()).sum();
        prop_assert_eq!(total, records.len());
        for r in parsed.roots() {
            prop_assert!(!r.root_name().is_empty());
        }
        for r in &records {
            prop_assert_eq!(parsed.record_by_id(r.id).unwrap().body, &*r.body);
        }
    }

    #[test]
    fn literal_patterns_match_themselves(text in "[A-Za-z0-9/._-]{0,30}") {
        let pattern = Pattern::new(&text).unwrap();
        prop_assert!(pattern.matches(&text, false));
        let wrapped = Pattern::new(&format!("*{text}*")).unwrap();
        let hit = wrapped.matches(&format!("x{text}y"), false);
        prop_assert!(hit);
    }

    #[test]
    fn png_layout_splits_by_chunk_size(data in proptest::collection::vec(any::<u8>(), 0..30_000)) {
        let png = write_png(ImageHeader::rgba8(256, 256), &data);
        let parsed = Png::parse(&png).unwrap();
        prop_assert_eq!(parsed.image_data(), data.clone());
        let sizes = parsed.idat_sizes();
        let (last, rest) = sizes.split_last().unwrap();
        prop_assert!(rest.iter().all(|&s| s == IDAT_CHUNK_SIZE));
        prop_assert!(*last <= IDAT_CHUNK_SIZE);
        prop_assert_eq!(parsed.to_preview_layout(), png);
    }

    #[test]
    fn scanner_finds_every_embedded_name(
        guids in proptest::collection::vec("[0-9a-f]{8}-[0-9a-f]{4}-[0-9a-f]{4}-[0-9a-f]{4}-[0-9a-f]{12}", 0..5),
        filler in proptest::collection::vec(proptest::collection::vec(any::<u8>(), 0..20), 6),
    ) {
        let mut bulk = Vec::new();
        let mut expected = Vec::new();
        for (i, guid) in guids.iter().enumerate() {
            // Filler made of bytes that cannot form a wide name.
            bulk.extend(filler[i].iter().map(|b| b | 0x80));
            let name = format!("BREP.{guid}.smb");
            expected.push((bulk.len(), name.clone()));
            bulk.extend_from_slice(&(name.len() as u32).to_le_bytes());
            for u in name.encode_utf16() {
                bulk.extend_from_slice(&u.to_le_bytes());
            }
        }
        bulk.extend(filler[5].iter().map(|b| b | 0x80));
        prop_assert_eq!(scan_blob_references(&bulk), expected);
    }
}
