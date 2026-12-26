//! Black-box checks against the shipped section 8 XML side-cars and the material-dump
//! fixture, plus the §8.1 cross-check of visual ids against the SPD asset tables.
//!
//! Skipped (early return) when `CW_TEST_SPDC_DIR` is unset; point it at the sample mirror
//! that contains the side-car files listed in spec section 8.

mod common;

use cw_materials::{document, spd, xmlcars};
use std::collections::BTreeMap;
use std::fs;
use std::path::Path;

use common::{SAMPLE_DIR_VAR, samples};

/// Read a side-car under the sample root; `None` (with a note) when the mirror lacks it.
fn car(root: &Path, rel: &str) -> Option<Vec<u8>> {
    let path = root.join(rel);
    match fs::read(&path) {
        Ok(bytes) => Some(bytes),
        Err(e) => {
            eprintln!("{SAMPLE_DIR_VAR}: {rel} unavailable ({e}), check skipped");
            None
        }
    }
}

/// All asset names in an SPD file's asset document (top-level `<spd>` elements carry a
/// `name` attribute).
fn asset_names(spdc_name: &str) -> Option<Vec<String>> {
    let samples = samples()?;
    let path = samples.1.iter().find(|p| {
        p.file_name()
            .is_some_and(|n| n == std::ffi::OsStr::new(spdc_name))
    })?;
    let bytes = fs::read(path).ok()?;
    let file = spd::read(&bytes).ok()?;
    let doc = document::parse(&file.segments[0].payload).ok()?;
    Some(
        doc.spd
            .iter()
            .filter_map(|e| e.attr("name"))
            .map(str::to_string)
            .collect(),
    )
}

#[test]
fn visual_materials_sidecar_matches_documented_counts() {
    let Some((root, _)) = samples() else {
        return;
    };
    let Some(data) = car(&root, "VisualMaterials.xml") else {
        return;
    };
    // §8.1: UTF-16LE with BOM and an XML declaration; 99 entries.
    let map = xmlcars::parse_visual_materials(&data).unwrap();
    assert_eq!(map.len(), 99, "entry count");

    let mut non_empty_ids: Vec<&str> = Vec::new();
    let mut empty = 0;
    let mut bare_generic = 0;
    let mut prefixes: BTreeMap<&str, usize> = BTreeMap::new();
    let prefix_list = [
        "MetalPaint-",
        "Paint-",
        "InvGen-",
        "Metal-",
        "Plastic-",
        "Wood-",
        "ACADGen-",
        "Generic-",
        "InvMet-",
        "Mirror-",
    ];
    for (_, id) in map.iter() {
        if id.is_empty() {
            empty += 1;
        } else {
            non_empty_ids.push(id);
            if id == "Generic" {
                bare_generic += 1;
            } else {
                let hit = prefix_list
                    .iter()
                    .find(|p| id.starts_with(**p))
                    .expect("documented prefix");
                *prefixes.entry(hit).or_insert(0) += 1;
            }
        }
    }
    assert_eq!(empty, 1, "one empty-id entry");
    assert_eq!(bare_generic, 1, "one bare Generic template name");
    let expected: &[(&str, usize)] = &[
        ("MetalPaint-", 34),
        ("Paint-", 17),
        ("InvGen-", 14),
        ("Metal-", 12),
        ("Plastic-", 7),
        ("Wood-", 5),
        ("ACADGen-", 4),
        ("Generic-", 2),
        ("InvMet-", 1),
        ("Mirror-", 1),
    ];
    for &(prefix, count) in expected {
        assert_eq!(
            prefixes.get(prefix).copied().unwrap_or(0),
            count,
            "prefix {prefix}"
        );
    }
    // 90 distinct non-empty ids; several names share one id.
    let distinct: std::collections::BTreeSet<&&str> = non_empty_ids.iter().collect();
    assert_eq!(distinct.len(), 90, "distinct non-empty ids");

    // The `-none-` entry carries the empty id and is still a hit (§8).
    assert_eq!(map.get("-none-"), Some(""));
}

#[test]
fn visual_ids_are_library_asset_names() {
    // §8.1: every non-empty id is an asset name in library.spdc (all 90 checked); none is
    // in prism_library.spdc.
    let Some((root, _)) = samples() else {
        return;
    };
    let Some(data) = car(&root, "VisualMaterials.xml") else {
        return;
    };
    let library = asset_names("library.spdc");
    let prism = asset_names("prism_library.spdc");
    let (Some(library), Some(prism)) = (library, prism) else {
        return;
    };
    let map = xmlcars::parse_visual_materials(&data).unwrap();
    let mut distinct: std::collections::BTreeSet<&str> = std::collections::BTreeSet::new();
    for (_, id) in map.iter() {
        if id.is_empty() {
            continue;
        }
        assert!(
            library.iter().any(|n| n == id),
            "{id}: visual id is not a library.spdc asset name"
        );
        assert!(
            !prism.iter().any(|n| n == id),
            "{id}: visual id unexpectedly present in prism_library.spdc"
        );
        distinct.insert(id);
    }
    assert_eq!(
        distinct.len(),
        90,
        "distinct ids checked against the asset tables"
    );
}

#[test]
fn physical_materials_sidecar_matches_documented_counts() {
    let Some((root, _)) = samples() else {
        return;
    };
    let Some(data) = car(&root, "PhysicalMaterials.xml") else {
        return;
    };
    // §8.2: UTF-16LE with BOM, no declaration; 74 entries.
    let map = xmlcars::parse_physical_materials(&data).unwrap();
    assert_eq!(map.len(), 74, "entry count");

    let mut material_inv = 0;
    let mut material_dash = 0;
    let mut empty = 0;
    let mut distinct: Vec<&str> = Vec::new();
    for (_, id) in map.iter() {
        if id.is_empty() {
            empty += 1;
        } else if id.starts_with("MaterialInv_") {
            material_inv += 1;
            distinct.push(id);
        } else if id.starts_with("Material-") {
            material_dash += 1;
            distinct.push(id);
        } else {
            panic!("undocumented id prefix in {id}");
        }
    }
    assert_eq!(empty, 1, "one empty-id entry");
    assert_eq!(material_inv, 54, "MaterialInv_ entries");
    assert_eq!(material_dash, 19, "Material- entries");
    let mut sorted = distinct.clone();
    sorted.sort_unstable();
    sorted.dedup();
    assert_eq!(sorted.len(), 73, "distinct non-empty ids");
}

#[test]
fn sim_fatigue_sidecar_is_ascii_with_material_sim_ids() {
    let Some((root, _)) = samples() else {
        return;
    };
    let Some(data) = car(
        &root,
        "Applications/Simulation/Extensions/FEACSObjectsExt/SimFatigueMaterials.xml",
    ) else {
        return;
    };
    // §8.6: ASCII with CRLF, no declaration; same schema as §8.2.
    assert!(!data.starts_with(&[0xff, 0xfe]), "not UTF-16");
    let map = xmlcars::parse_physical_materials(&data).unwrap();
    assert_eq!(map.len(), 54, "entry count");
    for (_, id) in map.iter() {
        assert!(id.starts_with("MaterialSim-"), "unexpected id {id}");
        let n: u32 = id["MaterialSim-".len()..]
            .parse()
            .unwrap_or_else(|_| panic!("numeric suffix in {id}"));
        assert!((200..=253).contains(&n), "id out of documented range: {id}");
    }
}

#[test]
fn local_material_records_are_all_updated_zero() {
    let Some((root, _)) = samples() else {
        return;
    };
    let Some(data) = car(
        &root,
        "Neutron/Server/Types/Appearance/Materials/LocalMaterialRecords.xml",
    ) else {
        return;
    };
    let records = xmlcars::LocalMaterialRecords::parse(&data).unwrap();
    assert_eq!(records.updated, "0", "root Updated flag");
    assert_eq!(records.records.len(), 193, "record count");
    for record in &records.records {
        assert_eq!(record.updated, "0", "record {} Updated flag", record.id);
        // UUID shape: lowercase 8-4-4-4-12.
        let uuid: Vec<&str> = record.uuid.split('-').collect();
        assert_eq!(uuid.len(), 5, "UUID shape for {}", record.id);
        assert!(
            record
                .uuid
                .chars()
                .all(|c| c.is_ascii_lowercase() || c.is_ascii_digit() || c == '-')
        );
    }
}

#[test]
fn material_library_history_matches_documented_content() {
    let Some((root, _)) = samples() else {
        return;
    };
    let Some(data) = car(&root, "MaterialLibraryHistory.xml") else {
        return;
    };
    let history = xmlcars::MaterialLibraryHistory::parse(&data).unwrap();
    assert_eq!(history.current, "5.0.0", "current version tag");
    assert_eq!(history.legacy.len(), 44, "legacy entry count");
    // IDs are 0-based and contiguous.
    for (i, (id, _)) in history.legacy.iter().enumerate() {
        assert_eq!(id.as_str(), i.to_string(), "legacy id at position {i}");
    }
    // Tag shapes: YYMMDDnn (ids 0–35), YYYYMMDD-fyNN-x.y.z (ids 36–42), bare x.y.z (id 43).
    for (id, guid) in &history.legacy {
        let n: u32 = id.parse().unwrap();
        if n <= 35 {
            assert_eq!(guid.len(), 8, "YYMMDDnn tag {guid}");
            assert!(guid.chars().all(|c| c.is_ascii_digit()), "digits in {guid}");
        } else if n <= 42 {
            assert!(
                guid.contains("-fy") || guid.contains("-FY"),
                "fy tag {guid}"
            );
        } else {
            assert_eq!(n, 43);
            assert!(guid.contains('.') && !guid.contains('-'), "bare tag {guid}");
        }
    }
}

/// Names the material-dump sample to check (an absolute path); unset skips the check.
const MATERIAL_DUMP_VAR: &str = "CW_TEST_MATERIAL_DUMP";

#[test]
fn material_dump_fixture_parses() {
    let Some(path) = std::env::var_os(MATERIAL_DUMP_VAR) else {
        eprintln!("{MATERIAL_DUMP_VAR} unset, check skipped");
        return;
    };
    let data = fs::read(&path).unwrap();
    let dump = xmlcars::MaterialDump::parse(&data).unwrap();
    assert_eq!(dump.components.len(), 1, "component count");
    let component = &dump.components[0];
    assert!(!component.name.is_empty());
    assert_eq!(component.bodies.len(), 1, "body count");
    let body = &component.bodies[0];
    assert_eq!(body.name, "Body1");

    let physical = body.physical.as_ref().expect("physical material");
    assert_eq!(physical.protein_material_id, "PrismMaterial-003");
    assert_eq!(physical.density, "0.007866");
    assert_eq!(physical.poissons_ratio, "0.31");
    assert_eq!(physical.specific_heat, "3800000");
    assert_eq!(physical.thermal_conductivity, "11500");
    assert_eq!(physical.youngs_modulus, "970000000");
    assert_eq!(physical.yield_strength, "1250000");
    assert_eq!(physical.ultimate_tensile_strength, "3400000");
    assert_eq!(physical.linear_expansion, "0.0000205");

    let visual = body.visual.as_ref().expect("visual material");
    assert_eq!(visual.protein_material_id, "Prism-003");
    assert_eq!(visual.scale, "1");
    assert_eq!(visual.reflectance, "0.06027");
    assert_eq!(visual.roughness, "0.547723");
    assert_eq!(visual.rotation, "0");

    assert_eq!(
        body.texture.as_ref().expect("texture map").projection_type,
        "Automatic_ASM"
    );
}

#[test]
fn lookup_precedence_over_real_side_cars() {
    // §8: a name present in both the XML map and the live library resolves per getter.
    // The visual getter prefers the XML map, the physical getter prefers the library map;
    // both return the empty string on a total miss.
    let Some((root, _)) = samples() else {
        return;
    };
    let visual_data = car(&root, "VisualMaterials.xml");
    let physical_data = car(&root, "PhysicalMaterials.xml");
    let (Some(visual_data), Some(physical_data)) = (visual_data, physical_data) else {
        return;
    };
    let visual_xml = xmlcars::parse_visual_materials(&visual_data).unwrap();
    let physical_xml = xmlcars::parse_physical_materials(&physical_data).unwrap();

    // Take one name from each side-car and build a "library" map that disagrees with it.
    let visual_name = visual_xml.iter().next().map(|(n, _)| n.clone()).unwrap();
    let physical_name = physical_xml.iter().next().map(|(n, _)| n.clone()).unwrap();
    let disagree = |name: &str| {
        cw_materials::xmlcars::NameIdMap::parse(
            format!(
                "<VisualMaterials><VisualMaterial Name=\"{name}\" ProteinMaterialId=\"Lib\" /></VisualMaterials>"
            )
            .as_bytes(),
            "VisualMaterials",
            "VisualMaterial",
        )
        .unwrap()
    };

    let visual_lookup = xmlcars::VisualNameLookup {
        xml: visual_xml.clone(),
        library: disagree(&visual_name),
    };
    let xml_id = visual_xml.get(&visual_name).unwrap();
    assert_eq!(
        visual_lookup.get(&visual_name),
        xml_id,
        "visual getter prefers the XML map"
    );
    assert_eq!(visual_lookup.get("definitely-not-a-material"), "");

    let physical_library = cw_materials::xmlcars::NameIdMap::parse(
        format!(
            "<PhysicalMaterials><PhysicalMaterial Name=\"{physical_name}\" ProteinMaterialId=\"Lib\" /></PhysicalMaterials>"
        )
        .as_bytes(),
        "PhysicalMaterials",
        "PhysicalMaterial",
    )
    .unwrap();
    let physical_lookup = xmlcars::PhysicalNameLookup {
        library: physical_library,
        xml: physical_xml,
    };
    assert_eq!(
        physical_lookup.get(&physical_name),
        "Lib",
        "physical getter prefers the library map"
    );
    assert_eq!(physical_lookup.get("definitely-not-a-material"), "");
}
