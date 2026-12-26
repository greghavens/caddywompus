//! The four content stores read completely and write back byte for byte.
//!
//! Skipped (early return) when `CW_TEST_CONTENT_DIR` is unset; point it at the installed
//! `slib/content` folder holding `advancedphysical`, `advancedappearance`, `physical` and
//! `appearance`.

use cw_materials::store::Store;

const STORES: [(&str, usize, usize); 4] = [
    ("advancedphysical", 28, 2120),
    ("advancedappearance", 16, 266),
    ("physical", 19, 783),
    ("appearance", 51, 98),
];

#[test]
fn content_stores_round_trip() {
    let Some(dir) = std::env::var_os("CW_TEST_CONTENT_DIR") else {
        return;
    };
    let dir = std::path::PathBuf::from(dir);
    for (name, schemas, assets) in STORES {
        let data = std::fs::read(dir.join(name).join("data")).unwrap();
        let store = Store::read(&data).unwrap();
        assert_eq!(store.schemas().count(), schemas, "{name}");
        assert_eq!(store.assets().count(), assets, "{name}");
        assert!(store.library_id().is_some(), "{name}");
        assert!(
            store.to_bytes().unwrap() == data,
            "{name} does not write back"
        );
    }
}

#[test]
fn localization_tables_parse() {
    use cw_materials::localization::{LANGUAGE_CODES, Localization, find_table};
    let Some(dir) = std::env::var_os("CW_TEST_CONTENT_DIR") else {
        return;
    };
    let dir = std::path::PathBuf::from(dir);
    for (name, ..) in STORES {
        for code in LANGUAGE_CODES {
            let path = find_table(&dir.join(name).join("localization"), name, code)
                .unwrap()
                .unwrap();
            let table = Localization::parse(&std::fs::read(&path).unwrap()).unwrap();
            assert!(!table.is_empty(), "{}", path.display());
        }
    }
    let deu = Localization::parse(
        &std::fs::read(dir.join("advancedphysical/localization/advancedphysical-deu.xlf")).unwrap(),
    )
    .unwrap();
    assert_eq!(deu.get("Granite"), Some("Granit"));
}

#[test]
fn native_catalog_keeps_every_store_exactly() {
    use cw_materials::native::{NativeCatalog, NativeStore};
    let Some(dir) = std::env::var_os("CW_TEST_CONTENT_DIR") else {
        return;
    };
    let dir = std::path::PathBuf::from(dir);
    let mut catalog = NativeCatalog::default();
    let mut originals = Vec::new();
    for (name, ..) in STORES {
        let data = std::fs::read(dir.join(name).join("data")).unwrap();
        catalog.stores.push(NativeStore {
            name: name.to_owned(),
            store: Store::read(&data).unwrap(),
            info: cw_materials::native::InfoIndex::default(),
            localizations: Vec::new(),
        });
        originals.push(data);
    }
    let back = NativeCatalog::read(&catalog.write().unwrap()).unwrap();
    for (s, data) in back.stores.iter().zip(&originals) {
        assert!(s.store.to_bytes().unwrap() == *data, "{}", s.name);
    }
}

#[test]
fn embedded_native_catalog_loads() {
    let catalog = cw_materials::native::native_catalog().unwrap();
    let ids = [
        ("advancedphysical", "C1EEA57C-3F56-45FC-B8CB-A9EC46A9994C"),
        ("advancedappearance", "BA5EE55E-9982-449B-9D66-9F036540E140"),
        ("physical", "AD121259-C03E-4A1D-92D8-59A22B4807AD"),
        ("appearance", "314DE259-5443-4621-BFBD-1730C6CC9AE9"),
    ];
    for ((name, schemas, assets), (id_store, id)) in STORES.iter().zip(ids) {
        let s = catalog.store(name).unwrap();
        assert_eq!(*name, id_store);
        assert_eq!(s.store.schemas().count(), *schemas, "{name}");
        assert_eq!(s.store.assets().count(), *assets, "{name}");
        assert_eq!(s.store.library_id(), Some(id), "{name}");
        assert_eq!(s.localizations.len(), 15, "{name}");
    }
    let info = &catalog.store("advancedphysical").unwrap().info;
    assert_eq!((info.master.len(), info.detail.len()), (327, 90));
    for (name, id, assets) in [
        ("Additive", "37F4D96F-FA9A-42A9-B954-B4E6A53A2515", 100),
        (
            "Nonlinear Material Library",
            "3C7662D2-1441-4D2C-8CF9-1EC6E8BBF2FB",
            49,
        ),
    ] {
        let p = catalog.package(name).unwrap();
        assert_eq!(p.library.library_id, id);
        assert_eq!(p.library.assets.len(), assets, "{name}");
    }
}

#[test]
fn library_packages_decode() {
    use cw_materials::libpackage::PackageLibrary;
    use cw_materials::matlib::MatLib;
    let Some(dir) = std::env::var_os("CW_TEST_LIBRARY_PACKAGES") else {
        return;
    };
    let dir = std::path::PathBuf::from(dir);
    for (file, id, assets) in [
        ("Additive", "37F4D96F-FA9A-42A9-B954-B4E6A53A2515", 100),
        (
            "Nonlinear Material Library",
            "3C7662D2-1441-4D2C-8CF9-1EC6E8BBF2FB",
            49,
        ),
    ] {
        let zip = MatLib::parse(&std::fs::read(dir.join(file)).unwrap()).unwrap();
        let lib = PackageLibrary::decode(id, |name| {
            zip.member(&format!("{id}/{name}")).map(<[u8]>::to_vec)
        })
        .unwrap();
        assert_eq!(lib.assets.len(), assets, "{file}");
    }
}

#[test]
fn library_package_streams_close_back_to_their_bytes() {
    use cw_materials::libpackage::{BlockStreamWriter, members};
    use cw_materials::matlib::MatLib;
    let Some(dir) = std::env::var_os("CW_TEST_LIBRARY_PACKAGES") else {
        return;
    };
    let dir = std::path::PathBuf::from(dir);
    for (file, id) in [
        ("Additive", "37F4D96F-FA9A-42A9-B954-B4E6A53A2515"),
        (
            "Nonlinear Material Library",
            "3C7662D2-1441-4D2C-8CF9-1EC6E8BBF2FB",
        ),
    ] {
        let zip = MatLib::parse(&std::fs::read(dir.join(file)).unwrap()).unwrap();
        for m in [members::DEFINITIONS, members::INSTANCES] {
            let bytes = zip.member(&format!("{id}/{m}")).unwrap().to_vec();
            let w = BlockStreamWriter::open(bytes.clone()).unwrap();
            assert_eq!(w.finish(), bytes, "{file} {m}");
        }
    }
}

#[test]
fn library_package_records_and_contents_encode_to_their_bytes() {
    use cw_materials::libpackage::{
        PackageLibrary, encode_table_of_contents, members, stream_records,
    };
    use cw_materials::matlib::MatLib;
    let Some(dir) = std::env::var_os("CW_TEST_LIBRARY_PACKAGES") else {
        return;
    };
    let dir = std::path::PathBuf::from(dir);
    for (file, id) in [
        ("Additive", "37F4D96F-FA9A-42A9-B954-B4E6A53A2515"),
        (
            "Nonlinear Material Library",
            "3C7662D2-1441-4D2C-8CF9-1EC6E8BBF2FB",
        ),
    ] {
        let zip = MatLib::parse(&std::fs::read(dir.join(file)).unwrap()).unwrap();
        let member = |m: &str| zip.member(&format!("{id}/{m}")).map(<[u8]>::to_vec);
        let lib = PackageLibrary::decode(id, member).unwrap();
        let defs = stream_records(&member(members::DEFINITIONS).unwrap()).unwrap();
        let insts = stream_records(&member(members::INSTANCES).unwrap()).unwrap();
        for a in &lib.assets {
            let (d, i) = a.encode(&lib.schemas).unwrap();
            assert_eq!(d, defs[&a.entry.definition_block], "{file} {}", a.entry.id);
            assert_eq!(i, insts[&a.entry.instance_block], "{file} {}", a.entry.id);
        }
        let entries: Vec<_> = lib.assets.iter().map(|a| a.entry.clone()).collect();
        assert_eq!(
            encode_table_of_contents(&entries).unwrap(),
            member(members::TABLE_OF_CONTENTS).unwrap(),
            "{file}"
        );
    }
}

#[test]
fn library_packages_reopen_rewrite_and_decode_the_same() {
    use cw_materials::libpackage::{PackageFile, PackageLibrary};
    use cw_materials::matlib::MatLib;
    let Some(dir) = std::env::var_os("CW_TEST_LIBRARY_PACKAGES") else {
        return;
    };
    let dir = std::path::PathBuf::from(dir);
    let id = "3C7662D2-1441-4D2C-8CF9-1EC6E8BBF2FB";
    let zip =
        MatLib::parse(&std::fs::read(dir.join("Nonlinear Material Library")).unwrap()).unwrap();
    let now = cw_materials::package_meta::LocalTime {
        year: 2026,
        month: 1,
        day: 2,
        hour: 3,
        minute: 4,
        second: 5,
    };
    // Committing an untouched package keeps every member in place with the same streams,
    // appends the stream version table under its current name, and writes the link keys
    // read back from the file encoded once more.
    let same = PackageFile::open(zip.clone(), id, true)
        .unwrap()
        .commit(&now)
        .unwrap();
    for (i, m) in zip.members.iter().enumerate() {
        assert_eq!(same.members[i].name, m.name);
    }
    let added: Vec<&str> = same.members[zip.members.len()..]
        .iter()
        .map(|m| m.name.as_str())
        .collect();
    assert_eq!(added, [format!("{id}/AssetData/StreamVersionTable")]);
    for m in [
        "DefinitionIteratorProperties.bin",
        "InstanceProperties.bin",
        "AssetTableOfContents.bin",
    ] {
        let name = format!("{id}/AssetData/{m}");
        assert_eq!(same.member(&name), zip.member(&name), "{m}");
    }
    let cnx = String::from_utf8(
        same.member(&format!("{id}/AssetData/cnx.xml"))
            .unwrap()
            .to_vec(),
    )
    .unwrap();
    assert!(cnx.contains("<bool name=\"interop%20content\">0</bool><bool name=\"interop%2520content\">0</bool><bool name=\"interop%252520content\">0</bool><bool name=\"interop%25252520content\">0</bool><bool name=\"interop%2525252520content\">0</bool>"));
    let decode = |z: &MatLib| {
        PackageLibrary::decode(id, |m| z.member(&format!("{id}/{m}")).map(<[u8]>::to_vec)).unwrap()
    };
    let lib = decode(&zip);
    let mut file = PackageFile::open(zip, id, true).unwrap();
    for a in &lib.assets {
        file.put(a, &lib.schemas).unwrap();
    }
    let first = lib.assets[0].entry.id.clone();
    assert!(file.remove(&first).unwrap());
    let back = decode(&file.commit(&now).unwrap());
    assert_eq!(back.assets.len(), lib.assets.len() - 1);
    for (a, b) in lib.assets[1..].iter().zip(&back.assets) {
        assert_eq!(
            (&a.entry.id, &a.definition, &a.instance),
            (&b.entry.id, &b.definition, &b.instance)
        );
    }
}
