//! The favourites file: created when missing, written at once on every add and edit, and
//! read back with the entries it holds.

use cw_materials::api::asset::AssetKind;
use cw_materials::api::context::Handle;
use cw_materials::api::design::DesignMaterials;
use cw_materials::api::favorites::{PackageFavorites, catalog_schemas};
use cw_materials::api::library::ids;
use cw_materials::api::native::native_api;
use cw_materials::libpackage::PackageLibrary;
use cw_materials::matlib::MatLib;

fn is_guid(s: &str) -> bool {
    let parts: Vec<&str> = s.split('-').collect();
    parts.iter().map(|p| p.len()).collect::<Vec<_>>() == [8, 4, 4, 4, 12]
        && s.chars()
            .all(|c| c == '-' || c.is_ascii_digit() || ('A'..='F').contains(&c))
}

#[test]
fn favourites_file_is_created_written_on_add_and_read_back() {
    let dir = std::env::temp_dir().join(format!("cw-fav-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let path = dir.join("Favorites.matlib");
    let _ = std::fs::remove_file(&path);
    let catalog = cw_materials::native::native_catalog().unwrap();
    let schemas = catalog_schemas(&catalog);

    // Missing: an empty package is created and its library id is a fresh GUID.
    let (store, content) =
        PackageFavorites::open_or_create(&path, schemas.clone(), Box::new(|_| None)).unwrap();
    assert!(content.assets.is_empty());
    assert!(is_guid(&content.id), "{}", content.id);
    let created = MatLib::parse(&std::fs::read(&path).unwrap()).unwrap();
    assert_eq!(created.members.len(), 13);
    let fav_id = content.id.clone();

    let mut api = native_api(DesignMaterials::new(), Box::new(store), "eng").unwrap();
    api.libraries.add_favorites(content, Some(path.clone()));
    let src = Handle::Library {
        library: ids::APPEARANCE.into(),
        kind: AssetKind::Appearance,
        id: "Prism-1169".into(),
    };
    let f1 = api
        .favorites_add(AssetKind::Appearance, Some(&src))
        .unwrap();
    let Handle::Library { id: entry, .. } = &f1 else {
        panic!("{f1:?}")
    };
    assert!(is_guid(entry));
    api.set_name(&f1, Some("Fav")).unwrap();

    // The file holds the entry under its id, with the edit, without any document save.
    let zip = MatLib::parse(&std::fs::read(&path).unwrap()).unwrap();
    let lib = PackageLibrary::decode(&fav_id, |m| {
        zip.member(&format!("{fav_id}/{m}")).map(<[u8]>::to_vec)
    })
    .unwrap();
    let a = lib.assets.iter().find(|a| &a.entry.id == entry).unwrap();
    assert_eq!(a.text("UIName"), Some("Fav"));
    assert!(lib.schemas.contains_key(&a.entry.schema));

    // Reopening reads the entry back.
    let (_, again) = PackageFavorites::open_or_create(&path, schemas, Box::new(|_| None)).unwrap();
    assert_eq!(again.id, fav_id);
    let back = again.assets.iter().find(|a| &a.id == entry).unwrap();
    assert_eq!(back.name.to_string_lossy(), "Fav");
    std::fs::remove_dir_all(&dir).unwrap();
}
