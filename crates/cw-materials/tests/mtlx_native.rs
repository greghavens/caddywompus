//! The appearance-to-MaterialX converter on library appearances of each Prism class,
//! against the documents the reference writes for them when exporting.

use cw_materials::api::asset::{ApiAsset, AssetKind};
use cw_materials::api::library::ids;
use cw_materials::api::native::native_libraries;
use cw_materials::mtlx::convert::{ConverterOptions, MaterialXConverter};
use cw_materials::mtlx::from_api::appearance_asset;

const CASES: [(&str, &str, &str); 7] = [
    (
        "Prism-001",
        "CarbonFiberPlain_material",
        include_str!("fixtures/mtlx_native/Prism-001.mtlx"),
    ),
    (
        "Prism-029",
        "AluminumAnodizedGlossyBlue_material",
        include_str!("fixtures/mtlx_native/Prism-029.mtlx"),
    ),
    (
        "Prism-231",
        "IronCast_material",
        include_str!("fixtures/mtlx_native/Prism-231.mtlx"),
    ),
    (
        "Prism-374",
        "ABSWhite_material",
        include_str!("fixtures/mtlx_native/Prism-374.mtlx"),
    ),
    (
        "Prism-169",
        "AcrylicClear_material",
        include_str!("fixtures/mtlx_native/Prism-169.mtlx"),
    ),
    (
        "Prism-256",
        "SteelSatin_material",
        include_str!("fixtures/mtlx_native/Prism-256.mtlx"),
    ),
    (
        "Prism-322",
        "BambooLightSemigloss_material",
        include_str!("fixtures/mtlx_native/Prism-322.mtlx"),
    ),
];

#[test]
fn prism_appearances_convert_as_the_reference_exports_them() {
    let libs = native_libraries("eng").unwrap();
    let mut all: Vec<&ApiAsset> = libs.assets(ids::APPEARANCE, AssetKind::Appearance);
    let materials = libs.assets(ids::MATERIAL, AssetKind::Material);
    all.extend(materials.iter().filter_map(|m| m.appearance.as_deref()));
    for (id, name, expected) in CASES {
        let appearance = all
            .iter()
            .find(|a| a.id == id)
            .unwrap_or_else(|| panic!("{id} is not in the native libraries"));
        let (asset, textures) = appearance_asset(appearance, name);
        let converter = MaterialXConverter::new(ConverterOptions {
            output_directory: format!("C:/textures/{name}"),
            ..ConverterOptions::default()
        });
        let resolve = textures.resolver();
        let conversion = converter.translate(&asset, &*resolve).unwrap();
        assert_eq!(conversion.document.write(false), expected, "{id}");
    }
}
