//! Library behaviour against reference observations.

use std::path::PathBuf;

use super::post_library::{Interrogation, PostInterrogator};
use super::*;
use crate::enums::LibraryLocations as L;
use crate::error::ErrorCode;

struct Fixed;

impl PostInterrogator for Fixed {
    fn interrogate(&self, path: &std::path::Path) -> CamResult<Interrogation> {
        let text =
            std::fs::read_to_string(path).map_err(|e| CamError::unexpected(e.to_string()))?;
        let vendor = if text.contains("turn") {
            "Lathe Co"
        } else {
            "Mill Co"
        };
        let caps = if text.contains("turn") { 2 } else { 1 };
        Ok(Interrogation {
            document: serde_json::json!({
                "vendor": vendor, "description": "d", "capabilities": caps,
                "extension": "nc", "revision": "1", "keywords": "A B"
            }),
        })
    }
}

fn scratch(name: &str) -> PathBuf {
    let d = std::env::temp_dir().join(format!("cw-cam-lib-{name}-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&d);
    std::fs::create_dir_all(&d).unwrap();
    d
}

fn manager(name: &str) -> CamLibraryManager {
    let root = scratch(name);
    let system = root.join("system");
    std::fs::create_dir_all(system.join("templates/holes")).unwrap();
    std::fs::create_dir_all(system.join("templates/arrangements")).unwrap();
    std::fs::create_dir_all(system.join("stockmaterials")).unwrap();
    std::fs::create_dir_all(system.join("libraries/Samples")).unwrap();
    let t = crate::template::CamTemplate::empty_hole_template();
    std::fs::write(
        system.join("templates/holes/Drill.f3dhsm-template"),
        t.to_xml(),
    )
    .unwrap();
    std::fs::write(
        system.join("templates/arrangements/A.f3dhsm-template"),
        t.to_xml(),
    )
    .unwrap();
    std::fs::write(
        system.join("stockmaterials/Steel.json"),
        StockMaterial::new("Steel", "Metal").to_json(),
    )
    .unwrap();
    std::fs::write(
        system.join("libraries/Samples/Probes.json"),
        crate::tool::ToolLibrary::create_empty().to_json_text(),
    )
    .unwrap();
    CamLibraryManager::new(
        CamPaths {
            user_data: root.join("user"),
            system_data: system,
            post_engine: root.join("post"),
            deposition_enabled: false,
        },
        Box::new(Fixed),
    )
}

#[test]
fn urls_by_location_follow_the_reference_table() {
    let m = manager("urls");
    let f = |k: LibraryKind| -> Vec<Option<String>> {
        (0..7)
            .map(|v| {
                m.folders(k)
                    .unwrap()
                    .url_by_location(L::from_value(v).unwrap())
                    .ok()
            })
            .collect()
    };
    let s = |x: &str| Some(x.to_string());
    assert_eq!(
        f(LibraryKind::Machine),
        vec![
            s("user://"),
            s("cloud://"),
            s("network://"),
            None,
            s("linked://"),
            s("system://"),
            s("hub://")
        ]
    );
    assert_eq!(
        f(LibraryKind::Template),
        vec![
            s("user://"),
            s("cloud://"),
            None,
            None,
            s("linked://"),
            s("system://"),
            s("hub://")
        ]
    );
    let t: Vec<String> = (0..7)
        .map(|v| m.tool_libraries.url_by_location(L::from_value(v).unwrap()))
        .collect();
    assert_eq!(
        t,
        [
            "toollibraryroot://Local",
            "cloud://",
            "",
            "",
            "custom://",
            "systemlibraryroot://Samples",
            "hub://"
        ]
    );
    let e = m
        .folders(LibraryKind::Post)
        .unwrap()
        .url_by_location(L::NetworkLibraryLocation)
        .unwrap_err();
    assert_eq!(e.code, ErrorCode::BadApiCall);
}

#[test]
fn roots_listing_and_display() {
    let m = manager("roots");
    let t = &m.template_library.folders;
    assert_eq!(t.display_name("user://"), "Local");
    assert_eq!(t.display_name("system://"), "Built-in library");
    assert_eq!(t.display_name("system://holes"), "Holes");
    assert_eq!(t.display_name("linked://"), "");
    assert!(!t.does_path_exist("system://"));
    assert!(t.does_path_exist("system://holes"));
    assert_eq!(
        t.child_folder_urls("system://").unwrap(),
        ["system://arrangements", "system://holes"]
    );
    assert_eq!(
        t.child_asset_urls("system://").unwrap(),
        [
            "system://arrangements/A.f3dhsm-template",
            "system://holes/Drill.f3dhsm-template"
        ]
    );
    assert_eq!(t.child_asset_urls("user://").unwrap(), Vec::<String>::new());
    for bad in [
        "linked://",
        "cloud://",
        "nonsense://x",
        "user://nope",
        "",
        "user",
    ] {
        assert_eq!(
            t.child_folder_urls(bad).unwrap_err().code,
            ErrorCode::BadApiCall,
            "{bad}"
        );
        assert!(!t.does_path_exist(bad));
    }
    let mach = &m.machine_library.folders;
    assert_eq!(mach.display_name("linked://"), "Linked");
    assert_eq!(mach.display_name("network://"), "Network");
    assert!(mach.child_folder_urls("linked://").unwrap().is_empty());
    assert!(mach.child_folder_urls("cloud://").is_err());
}

#[test]
fn folders_and_imports_get_counting_suffixes() {
    let m = manager("folders");
    let t = &m.template_library.folders;
    assert_eq!(t.create_folder("user://", "pA").unwrap(), "user://pA");
    assert_eq!(t.create_folder("user://", "pA").unwrap(), "user://pA 2");
    assert_eq!(
        t.create_folder("user://pA", "sub b").unwrap(),
        "user://pA/sub b"
    );
    assert_eq!(
        t.create_folder("user://pA", "Sub B").unwrap(),
        "user://pA/Sub B 2"
    );
    assert_eq!(
        t.create_folder("user://", "").unwrap_err().code,
        ErrorCode::BadApiCall
    );
    assert_eq!(t.display_name("user://pA/sub b"), "sub b");
    assert_eq!(
        t.child_folder_urls("user://pA/").unwrap(),
        ["user://pA/sub b", "user://pA/Sub B 2"]
    );
    let mut tpl = crate::template::CamTemplate::empty_hole_template();
    tpl.name = "Probe Tmpl".into();
    let lib = &m.template_library;
    let a = lib.import_template(&tpl, "user://pA/sub b").unwrap();
    assert_eq!(a, "user://pA/sub b/Probe Tmpl.f3dhsm-template");
    assert_eq!(
        lib.import_template(&tpl, "user://pA/sub b").unwrap(),
        "user://pA/sub b/Probe Tmpl 2.f3dhsm-template"
    );
    assert_eq!(
        lib.import_template(&tpl, "system://").unwrap_err().code,
        ErrorCode::BadApiCall
    );
    assert!(t.does_path_exist(&a));
    assert_eq!(t.display_name(&a), "");
    assert!(t.child_folder_urls(&a).is_err());
    assert_eq!(t.delete_folder(&a).unwrap_err().code, ErrorCode::BadApiCall);
    tpl.name = "Renamed Tmpl".into();
    assert_eq!(
        lib.update_template(&tpl, &a).unwrap(),
        "user://pA/sub b/Renamed Tmpl.f3dhsm-template"
    );
    assert_eq!(
        t.child_asset_urls("user://pA").unwrap(),
        [
            "user://pA/sub b/Probe Tmpl 2.f3dhsm-template",
            "user://pA/sub b/Renamed Tmpl.f3dhsm-template"
        ]
    );
    assert_eq!(lib.child_templates("user://pA").unwrap().len(), 2);
    assert_eq!(
        t.delete_asset("user://pA").unwrap_err().code,
        ErrorCode::BadApiCall
    );
    assert!(t.delete_folder("user://pA").unwrap());
    assert!(t.delete_folder("user://pA").is_err());

    let s = &m.stock_material_library;
    let mats = s.child_stock_materials("system://").unwrap();
    assert_eq!(mats.len(), 1);
    assert_eq!(
        s.import_stock_material(&mats[0], "user://", "My Mat")
            .unwrap(),
        "user://My Mat.json"
    );
    assert_eq!(
        s.import_stock_material(&mats[0], "user://", "My Mat")
            .unwrap(),
        "user://My Mat 2.json"
    );
    assert_eq!(
        s.import_stock_material(&mats[0], "user://", "").unwrap(),
        "user://.json"
    );
    assert_eq!(s.child_stock_materials("user://").unwrap().len(), 3);
    assert_eq!(
        m.stock_material_library
            .folders
            .child_asset_urls("user://")
            .unwrap(),
        ["user://.json", "user://My Mat 2.json", "user://My Mat.json"]
    );
}

#[test]
fn tool_libraries_follow_their_own_rules() {
    let m = manager("tools");
    let t = &m.tool_libraries;
    assert_eq!(
        t.child_folder_urls(""),
        ["all://", "document://", "vendor://"]
    );
    assert_eq!(
        t.child_asset_urls("systemlibraryroot://Samples"),
        ["systemlibraryroot://Samples/Probes"]
    );
    assert_eq!(
        t.display_name("systemlibraryroot://Samples"),
        "Built-in Library"
    );
    assert_eq!(t.display_name("nonsense://x"), "x");
    assert_eq!(t.display_name("user"), "user");
    assert!(t.child_folder_urls("nonsense://x").is_empty());
    let lib = t
        .tool_library_at_url("systemlibraryroot://Samples/Probes")
        .unwrap();
    assert!(
        t.tool_library_at_url("systemlibraryroot://Samples/Probes.json")
            .is_some()
    );
    assert_eq!(
        t.import_tool_library(&lib, "toollibraryroot://Local", "Probe Lib")
            .unwrap(),
        "toollibraryroot://Local/Probe Lib.json"
    );
    assert_eq!(
        t.import_tool_library(&lib, "toollibraryroot://Local", "Probe Lib")
            .unwrap(),
        "toollibraryroot://Local/Probe Lib 1.json"
    );
    assert_eq!(
        t.child_asset_urls("toollibraryroot://Local"),
        [
            "toollibraryroot://Local/Probe Lib",
            "toollibraryroot://Local/Probe Lib 1"
        ]
    );
    assert!(t.does_path_exist("toollibraryroot://Local"));
    assert!(!t.does_path_exist("toollibraryroot://Local/"));
    assert_eq!(
        t.update_tool_library("toollibraryroot://Local/nope", &lib)
            .unwrap_err()
            .code,
        ErrorCode::Unexpected
    );
    assert!(
        t.update_tool_library("toollibraryroot://Local/Probe Lib", &lib)
            .unwrap()
    );
    assert!(t.delete_asset("toollibraryroot://Local/Probe Lib").unwrap());
}

#[test]
fn post_queries_filter_by_vendor_and_capability() {
    let m = manager("posts");
    let p = &m.post_library;
    std::fs::create_dir_all(m.paths.user_data.join("posts")).unwrap();
    std::fs::write(m.paths.user_data.join("posts/mill.cps"), "mill").unwrap();
    std::fs::write(m.paths.user_data.join("posts/lathe.cps"), "turn").unwrap();
    let mut q = p.create_query(L::LocalLibraryLocation).unwrap();
    assert_eq!(p.execute(&q).len(), 2);
    q.vendor = "lathe co".into();
    assert_eq!(p.execute(&q).len(), 1);
    q.vendor.clear();
    q.capability = crate::enums::post_capabilities::MILLING;
    let r = p.execute(&q);
    assert_eq!(r.len(), 1);
    assert_eq!(r[0].keywords, ["A", "B"]);
    assert_eq!(
        p.import_post_configuration(&r[0], "user://", "copy")
            .unwrap(),
        "user://copy.cps"
    );
}

#[test]
fn shipped_data_loads_through_the_libraries() {
    let root = scratch("shipped");
    let m = CamLibraryManager::new(
        CamPaths {
            user_data: root.join("user"),
            system_data: PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("data"),
            post_engine: root.join("post"),
            deposition_enabled: false,
        },
        Box::new(Fixed),
    );
    let t = &m.tool_libraries;
    let libs = t.child_asset_urls("systemlibraryroot://Samples");
    assert_eq!(libs.len(), 14);
    assert!(!libs.iter().any(|u| u.ends_with("Depositing Tools")));
    let counts: Vec<usize> = libs
        .iter()
        .map(|u| t.tool_library_at_url(u).unwrap().count())
        .collect();
    assert_eq!(
        counts,
        [3, 3, 30, 31, 11, 266, 258, 62, 66, 6, 11, 11, 20, 26]
    );
    assert_eq!(
        t.tool_library_at_url("systemlibraryroot://Samples/Depositing Tools")
            .unwrap()
            .count(),
        3
    );
    let mats = m
        .stock_material_library
        .child_stock_materials("system://")
        .unwrap();
    assert_eq!(mats.len(), 18);
    assert_eq!(mats[1].designators, ["ISO N1", "Aluminium Alloys"]);
}
