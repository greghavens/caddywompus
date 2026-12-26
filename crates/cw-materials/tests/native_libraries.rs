//! The native libraries of the Materials API come from the embedded native catalogue.

use cw_materials::api::asset::AssetKind;
use cw_materials::api::library::ids;
use cw_materials::api::native::{names, native_libraries};

#[test]
fn native_libraries_are_listed_in_name_order_with_their_ids() {
    let mut libs = native_libraries("eng").unwrap();
    assert_eq!(
        libs.list(),
        // UTF-16 order: upper case before lower case.
        [
            ids::PRIVATE_VISUAL,
            ids::ADDITIVE,
            ids::APPEARANCE,
            ids::MATERIAL,
            ids::NONLINEAR
        ]
    );
    for (id, name) in [
        (ids::ADDITIVE, names::ADDITIVE),
        (ids::APPEARANCE, names::APPEARANCE),
        (ids::MATERIAL, names::MATERIAL),
        (ids::NONLINEAR, names::NONLINEAR),
        (ids::PRIVATE_VISUAL, names::PRIVATE_VISUAL),
    ] {
        assert_eq!(libs.name(id).unwrap(), name);
        assert!(libs.is_native(id));
        assert_eq!(libs.item_by_name(Some(name)).unwrap().as_deref(), Some(id));
        assert_eq!(libs.item_by_id(Some(id)).unwrap().as_deref(), Some(id));
    }
    // The base stores are open but never listed.
    assert!(libs.get(ids::BASE_PHYSICAL).is_some());
    assert!(libs.get(ids::BASE_APPEARANCE).is_some());
    assert_eq!(libs.count(), 5);
    // A native library is not unloaded.
    assert!(!libs.unload(ids::PRIVATE_VISUAL));
    assert!(libs.get(ids::PRIVATE_VISUAL).is_some());
}

#[test]
fn materials_carry_their_parts_and_appearance() {
    let libs = native_libraries("eng").unwrap();
    let materials = libs.assets(ids::MATERIAL, AssetKind::Material);
    assert!(materials.iter().all(|m| m.id != "PhysMat"));
    let linked = materials
        .iter()
        .filter(|m| m.appearance.is_some() && !m.parts.is_empty())
        .count();
    assert!(linked > 300, "{linked}");
    let appearances = libs.assets(ids::APPEARANCE, AssetKind::Appearance);
    assert_eq!(appearances.len(), 180);
    let nonlinear = libs.assets(ids::NONLINEAR, AssetKind::Material);
    assert_eq!(nonlinear.len(), 12);
    assert!(nonlinear.iter().all(|m| m.appearance.is_some()));
    let additive = libs.assets(ids::ADDITIVE, AssetKind::Material);
    assert_eq!(additive.len(), 21);
}

#[test]
fn localized_names_follow_the_language_table() {
    let eng = native_libraries("eng").unwrap();
    let deu = native_libraries("deu").unwrap();
    let find = |libs: &cw_materials::api::library::MaterialLibraries, id: &str| {
        libs.assets(ids::MATERIAL, AssetKind::Material)
            .into_iter()
            .find(|m| m.id == id)
            .map(|m| m.name.to_string_lossy())
    };
    assert_eq!(
        find(&deu, "Material-141").as_deref(),
        Some("Granit, geschnitten, poliert")
    );
    assert_ne!(find(&eng, "Material-141"), find(&deu, "Material-141"));
}

#[test]
fn starters_come_from_the_appearance_library() {
    use cw_materials::api::starter::{SurfaceType, pick};
    let libs = native_libraries("eng").unwrap();
    let store: Vec<_> = libs
        .assets(ids::APPEARANCE, AssetKind::Appearance)
        .into_iter()
        .cloned()
        .collect();
    let picked = [
        SurfaceType::Opaque,
        SurfaceType::Metallic,
        SurfaceType::Transparent,
    ]
    .map(|s| pick(&store, s).unwrap().id.clone());
    assert_eq!(picked, ["Prism-1169", "Prism-1171", "Prism-1170"]);
}

#[test]
fn texture_templates_come_from_the_appearance_store() {
    use cw_materials::api::context::FavoritesStore;
    use cw_materials::api::design::DesignMaterials;
    use cw_materials::api::library::LibraryContent;
    struct NoFavorites;
    impl FavoritesStore for NoFavorites {
        fn commit(&mut self, _: &LibraryContent) -> bool {
            false
        }
        fn new_id(&mut self) -> String {
            String::new()
        }
    }
    let api =
        cw_materials::api::native::native_api(DesignMaterials::new(), Box::new(NoFavorites), "eng")
            .unwrap();
    let scale = |t: &cw_materials::api::asset::ApiAsset| {
        t.property("texture_RealWorldScaleX")
            .and_then(|p| p.float())
    };
    let bitmap = api.templates.bitmap.as_ref().unwrap();
    let bump = api.templates.bump.as_ref().unwrap();
    assert_eq!(
        (bitmap.id.as_str(), bitmap.kind),
        ("UnifiedBitmap", AssetKind::Texture)
    );
    assert_eq!(
        (bump.id.as_str(), bump.kind),
        ("BumpMap", AssetKind::Texture)
    );
    assert_eq!((scale(bitmap), scale(bump)), (Some(12.0), Some(1.0)));
    assert!(bitmap.property("unifiedbitmap_Bitmap").is_some());
    assert!(bump.property("bumpmap_Type").is_some());
}

#[test]
fn package_assets_convert_back_to_their_stored_records() {
    use cw_materials::api::native::package_content;
    use cw_materials::api::package_out::package_assets;
    let catalog = cw_materials::native::native_catalog().unwrap();
    for name in ["Additive", "Nonlinear Material Library"] {
        let pkg = catalog.package(name).unwrap();
        let lib = &pkg.library;
        let content = package_content(pkg, name);
        let mut seen = 0;
        for a in content.assets.iter().filter(|a| !a.id.contains(':')) {
            for out in package_assets(a, &a.id, &lib.schemas).unwrap() {
                let orig = lib
                    .assets
                    .iter()
                    .find(|o| o.entry.id == out.entry.id)
                    .unwrap_or_else(|| panic!("{name}: no stored asset {}", out.entry.id));
                assert_eq!(
                    (&out.entry.kind, &out.entry.schema),
                    (&orig.entry.kind, &orig.entry.schema),
                    "{name} {}",
                    out.entry.id
                );
                assert_eq!(out.definition, orig.definition, "{name} {}", out.entry.id);
                assert_eq!(out.instance, orig.instance, "{name} {}", out.entry.id);
                seen += 1;
            }
        }
        assert!(seen > 0);
    }
}
