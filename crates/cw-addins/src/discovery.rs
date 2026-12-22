//! Discovery: finding programs in a scanned folder.
//!
//! A scan visits every entry of a root folder. A sub-folder found at the top level is
//! scanned once more one level down; deeper folders are not visited, so a program must sit
//! in a folder directly below a scanned root. A file is a candidate when its extension is
//! an entry kind (`py`, `dll`, `ts`, case-sensitive), its stem equals the name of the
//! folder that holds it, and the sibling `<stem>.manifest` parses as JSON with an
//! `product` key. The manifest reader then decides whether the program is
//! accepted. Sub-folders whose name ends in `.bundle` are store bundles read through their
//! `PackageContents.xml`.
//!
//! In the shipped sample roots a candidate lying directly in the root (not inside a
//! program folder) is deleted from disk and not registered. That rule applies only to the
//! installation's sample roots, never to user folders.

use std::path::{Path, PathBuf};

use serde_json::Value;
use xml::reader::{EventReader, XmlEvent};

use crate::enums::{LocationType, is_entry_extension};
use crate::manifest::{Manifest, ManifestRejection, is_product_accepted, keys, manifest_path_for};
use crate::paths::EntryPath;

/// A program the scan accepted.
#[derive(Clone, Debug, PartialEq)]
pub struct Found {
    /// The entry file.
    pub entry: EntryPath,
    /// Its manifest.
    pub manifest: Manifest,
    /// The location type of the scan.
    pub location: LocationType,
    /// The store bundle the program came from, if any.
    pub bundle: Option<BundleInfo>,
}

/// What a scan saw, in visiting order.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct ScanReport {
    /// Accepted programs.
    pub found: Vec<Found>,
    /// Candidates the manifest reader rejected.
    pub rejected: Vec<ManifestRejection>,
    /// Candidates deleted from a sample root.
    pub deleted: Vec<PathBuf>,
}

/// The data a store bundle's `PackageContents.xml` provides.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct BundleInfo {
    /// The bundle folder.
    pub folder: PathBuf,
    /// `UpgradeCode`.
    pub upgrade_code: String,
    /// `ProductCode`.
    pub product_code: String,
    /// `HelpFile`, kept only when it names an `.html` file.
    pub help_file: String,
    /// The `ModuleName` of every `Components/ComponentEntry`, in document order.
    pub modules: Vec<String>,
}

/// Whether the sibling manifest of an entry parses as JSON and carries `product`.
fn has_product_manifest(entry: &Path) -> bool {
    std::fs::read_to_string(manifest_path_for(entry))
        .ok()
        .and_then(|text| serde_json::from_str::<Value>(&text).ok())
        .is_some_and(|value| value.get(keys::PRODUCT).is_some())
}

/// Whether a file is a candidate entry: entry extension, stem equal to the holding
/// folder's name, and a product manifest beside it.
#[must_use]
pub fn is_candidate(file: &Path) -> bool {
    let Some(extension) = file.extension().and_then(|extension| extension.to_str()) else {
        return false;
    };
    if !is_entry_extension(extension) {
        return false;
    }
    let stem = file.file_stem();
    let folder_name = file.parent().and_then(Path::file_name);
    stem.is_some() && stem == folder_name && has_product_manifest(file)
}

fn sorted_entries(folder: &Path) -> Vec<PathBuf> {
    let Ok(read) = std::fs::read_dir(folder) else {
        return Vec::new();
    };
    let mut entries: Vec<PathBuf> = read.filter_map(|entry| Some(entry.ok()?.path())).collect();
    entries.sort();
    entries
}

/// Scans one root with its location type. `language` is the user's language id for
/// localised descriptions.
#[must_use]
pub fn scan_root(root: &Path, location: LocationType, language: &str) -> ScanReport {
    let mut report = ScanReport::default();
    scan_folder(root, false, location, language, &mut report);
    report
}

fn scan_folder(
    folder: &Path,
    nested: bool,
    location: LocationType,
    language: &str,
    report: &mut ScanReport,
) {
    for path in sorted_entries(folder) {
        if path.is_dir() {
            if nested {
                continue;
            }
            let is_bundle = path
                .file_name()
                .and_then(|name| name.to_str())
                .is_some_and(|name| name.ends_with(".bundle"));
            if is_bundle {
                scan_bundle(&path, language, report);
            } else {
                scan_folder(&path, true, location, language, report);
            }
            continue;
        }
        if !is_candidate(&path) {
            continue;
        }
        if location == LocationType::Samples && !nested {
            if std::fs::remove_file(&path).is_ok() || !path.exists() {
                report.deleted.push(path);
            }
            continue;
        }
        accept(&path, location, None, language, report);
    }
}

fn accept(
    entry: &Path,
    location: LocationType,
    bundle: Option<&BundleInfo>,
    language: &str,
    report: &mut ScanReport,
) {
    match Manifest::read_for_entry(entry, language) {
        Ok(manifest) => report.found.push(Found {
            entry: EntryPath::new(entry),
            manifest,
            location,
            bundle: bundle.cloned(),
        }),
        Err(rejection) => report.rejected.push(rejection),
    }
}

/// Reads a bundle's `PackageContents.xml`. `None` when the file is missing, malformed, or
/// names another product.
#[must_use]
pub fn read_bundle(bundle: &Path) -> Option<BundleInfo> {
    let file = std::fs::File::open(bundle.join("PackageContents.xml")).ok()?;
    let mut info = BundleInfo {
        folder: bundle.to_path_buf(),
        ..BundleInfo::default()
    };
    let mut depth = 0usize;
    let mut product_ok = false;
    let mut path: Vec<String> = Vec::new();
    for event in EventReader::new(std::io::BufReader::new(file)) {
        match event.ok()? {
            XmlEvent::StartElement {
                name, attributes, ..
            } => {
                let attribute = |key: &str| {
                    attributes
                        .iter()
                        .find(|attribute| attribute.name.local_name == key)
                        .map(|attribute| attribute.value.clone())
                };
                if depth == 0 {
                    product_ok = attribute("Product")
                        .is_some_and(|product| is_product_accepted(&product));
                    info.upgrade_code = attribute("UpgradeCode").unwrap_or_default();
                    info.product_code = attribute("ProductCode").unwrap_or_default();
                    info.help_file = attribute("HelpFile")
                        .filter(|file| file.ends_with(".html"))
                        .unwrap_or_default();
                }
                path.push(name.local_name.clone());
                if name.local_name == "ComponentEntry"
                    && path.iter().rev().nth(1).map(String::as_str) == Some("Components")
                    && let Some(module) = attribute("ModuleName")
                {
                    info.modules.push(module);
                }
                depth += 1;
            }
            XmlEvent::EndElement { .. } => {
                depth = depth.saturating_sub(1);
                path.pop();
            }
            _ => {}
        }
    }
    product_ok.then_some(info)
}

fn scan_bundle(bundle: &Path, language: &str, report: &mut ScanReport) {
    let Some(info) = read_bundle(bundle) else {
        return;
    };
    for module in &info.modules {
        let entry = bundle.join(module.trim_start_matches("./"));
        let entry = crate::permissions::normalize(&entry);
        if is_candidate(&entry) {
            accept(
                &entry,
                LocationType::BundleContent,
                Some(&info),
                language,
                report,
            );
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::enums::{HostType, ScriptKind};

    fn program(root: &Path, name: &str, extension: &str, manifest: &str) -> PathBuf {
        let folder = root.join(name);
        std::fs::create_dir_all(&folder).unwrap();
        let entry = folder.join(format!("{name}.{extension}"));
        std::fs::write(&entry, "entry").unwrap();
        std::fs::write(folder.join(format!("{name}.manifest")), manifest).unwrap();
        entry
    }

    const ADDIN: &str = r#"{"product": "Fusion", "type": "addin"}"#;

    #[test]
    fn programs_one_level_down_are_found() {
        let dir = tempfile::tempdir().unwrap();
        let root = dir.path();
        let py = program(root, "Alpha", "py", ADDIN);
        let ts = program(
            root,
            "Beta",
            "ts",
            r#"{"product": "fusion360", "type": "script"}"#,
        );
        let cpp = program(root, "Gamma", HostType::Cpp.entry_extension(), ADDIN);
        let report = scan_root(root, LocationType::User, "en-US");
        let found: Vec<&Path> = report
            .found
            .iter()
            .map(|found| found.entry.path())
            .collect();
        assert_eq!(found, [py.as_path(), ts.as_path(), cpp.as_path()]);
        assert_eq!(report.found[1].manifest.kind, ScriptKind::Script);
        assert!(
            report
                .found
                .iter()
                .all(|found| found.location == LocationType::User)
        );
        assert!(report.rejected.is_empty());
    }

    #[test]
    fn non_candidates_are_skipped() {
        let dir = tempfile::tempdir().unwrap();
        let root = dir.path();
        // A JavaScript file is never an entry.
        program(root, "Js", "js", ADDIN);
        // The stem differs from the folder name.
        let folder = root.join("Mismatch");
        std::fs::create_dir_all(&folder).unwrap();
        std::fs::write(folder.join("Other.py"), "x").unwrap();
        std::fs::write(folder.join("Other.manifest"), ADDIN).unwrap();
        // A manifest without the product key is not a candidate at all.
        program(root, "NoProduct", "py", r#"{"type": "addin"}"#);
        // Upper-case extension.
        program(root, "Upper", "PY", ADDIN);
        // Too deep.
        program(&root.join("Outer"), "Deep", "py", ADDIN);
        // A folder with a manifest and no entry file.
        let lonely = root.join("Lonely");
        std::fs::create_dir_all(&lonely).unwrap();
        std::fs::write(lonely.join("Lonely.manifest"), ADDIN).unwrap();
        let report = scan_root(root, LocationType::User, "en-US");
        assert!(report.found.is_empty(), "{:?}", report.found);
        assert!(report.rejected.is_empty());
    }

    #[test]
    fn rejected_products_are_reported() {
        let dir = tempfile::tempdir().unwrap();
        program(
            dir.path(),
            "Other",
            "py",
            r#"{"product": "Inventor"}"#,
        );
        let report = scan_root(dir.path(), LocationType::User, "en-US");
        assert!(report.found.is_empty());
        assert_eq!(
            report.rejected,
            [ManifestRejection::OtherProduct("Inventor".to_owned())]
        );
    }

    #[test]
    fn top_level_candidates_in_sample_roots_are_deleted() {
        let dir = tempfile::tempdir().unwrap();
        let root = dir.path().join("Samples");
        std::fs::create_dir_all(&root).unwrap();
        let stray = root.join("Samples.py");
        std::fs::write(&stray, "x").unwrap();
        std::fs::write(root.join("Samples.manifest"), ADDIN).unwrap();
        let kept = program(&root, "Bolt", "py", ADDIN);
        let report = scan_root(&root, LocationType::Samples, "en-US");
        assert_eq!(report.deleted, std::slice::from_ref(&stray));
        assert!(!stray.exists());
        assert_eq!(report.found.len(), 1);
        assert_eq!(report.found[0].entry.path(), kept.as_path());

        // The same layout in a user folder registers the top-level program.
        let user = dir.path().join("User");
        std::fs::create_dir_all(&user).unwrap();
        let top = user.join("User.py");
        std::fs::write(&top, "x").unwrap();
        std::fs::write(user.join("User.manifest"), ADDIN).unwrap();
        let report = scan_root(&user, LocationType::User, "en-US");
        assert!(report.deleted.is_empty());
        assert_eq!(report.found.len(), 1);
        assert!(top.exists());
    }

    #[test]
    fn bundles_are_read_through_package_contents() {
        let dir = tempfile::tempdir().unwrap();
        let bundle = dir.path().join("Store.bundle");
        let contents = bundle.join("Contents");
        let entry = program(&contents, "Tool", "py", ADDIN);
        std::fs::write(
            bundle.join("PackageContents.xml"),
            r#"<?xml version="1.0"?>
<ApplicationPackage Product="Fusion360" ProductCode="{P}" UpgradeCode="{U}" HelpFile="./Resources/Help.html">
  <CompanyDetails Name="x"/>
  <Components>
    <RuntimeRequirements OS="Win64|MacOS"/>
    <ComponentEntry ModuleName="./Contents/Tool/Tool.py"/>
    <ComponentEntry ModuleName="./Contents/Missing/Missing.py"/>
  </Components>
</ApplicationPackage>"#,
        )
        .unwrap();
        let info = read_bundle(&bundle).unwrap();
        assert_eq!(info.product_code, "{P}");
        assert_eq!(info.upgrade_code, "{U}");
        assert_eq!(info.help_file, "./Resources/Help.html");
        assert_eq!(
            info.modules,
            ["./Contents/Tool/Tool.py", "./Contents/Missing/Missing.py"]
        );
        let report = scan_root(dir.path(), LocationType::StandardInstalled, "en-US");
        assert_eq!(report.found.len(), 1);
        assert_eq!(report.found[0].entry.path(), entry.as_path());
        assert_eq!(report.found[0].location, LocationType::BundleContent);
        assert_eq!(report.found[0].bundle.as_ref(), Some(&info));

        std::fs::write(
            bundle.join("PackageContents.xml"),
            r#"<ApplicationPackage Product="Inventor"><Components><ComponentEntry ModuleName="./Contents/Tool/Tool.py"/></Components></ApplicationPackage>"#,
        )
        .unwrap();
        assert_eq!(read_bundle(&bundle), None);
        assert!(
            scan_root(dir.path(), LocationType::StandardInstalled, "en-US")
                .found
                .is_empty()
        );
    }
}
