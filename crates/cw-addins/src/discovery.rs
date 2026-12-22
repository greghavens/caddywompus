//! Discovery: finding programs in the scanned folders.
//!
//! A root scan visits every entry of the root. A sub-folder found at the top level is
//! scanned once more one level down; deeper folders are not visited, so a program must sit
//! in a folder directly below a scanned root. Symbolic links are followed. A file is a
//! candidate when its extension is an entry kind (`py`, `dll`, `ts`, case-sensitive), its
//! stem equals the name of the folder that holds it, and the sibling `<stem>.manifest`
//! parses as JSON with an `product` key. The manifest reader then decides whether
//! the program is accepted.
//!
//! In the shipped sample roots a candidate lying directly in the root (not inside a
//! program folder) is deleted from disk and not registered. That rule applies only to the
//! installation's sample roots, never to user folders.
//!
//! In the App Store root every sub-folder whose extension is exactly `.bundle` is a store
//! bundle: each `Components/ComponentEntry` of its `PackageContents.xml` names a manifest
//! (resolved against the bundle folder), and the entry beside it is the first entry
//! extension (`py`, `dll`, `ts`, in that order) that exists; there
//! is no stem check. Other sub-folders of that root are
//! scanned as ordinary program folders. Every program found there reports the App Store
//! location.
//!
//! A full build scans, each root only when it exists: the five sample roots (Python
//! scripts, Python add-ins, C++ scripts, C++ add-ins, TypeScript), the internal add-ins,
//! the fixed add-ins and scripts folders, the App Store root, the preference scripts and
//! add-ins folders, and the standard installed folder. A refresh skips the sample and
//! internal roots. With the first registration of an entry path winning, a program
//! reachable from two roots keeps the earlier root's location.

use std::path::{Path, PathBuf};

use serde_json::Value;
use xml::reader::{EventReader, XmlEvent};

use crate::enums::{ENTRY_EXTENSIONS, LocationType, is_entry_extension};
use crate::manifest::{
    Manifest, ManifestRejection, ReaderSettings, is_product_accepted, keys, manifest_path_for,
};
use crate::paths::{EntryPath, HostPaths};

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

impl ScanReport {
    /// Appends another report.
    pub fn extend(&mut self, other: Self) {
        self.found.extend(other.found);
        self.rejected.extend(other.rejected);
        self.deleted.extend(other.deleted);
    }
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

/// Everything a scan needs besides the folder.
#[derive(Clone, Copy, Debug)]
pub struct ScanContext<'a> {
    /// The host folders (for the add-in folder kind rule).
    pub paths: &'a HostPaths,
    /// The manifest reader settings.
    pub settings: &'a ReaderSettings,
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
    if !is_entry_extension(extension) || !file.is_file() {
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

/// Scans one ordinary root with its location type.
#[must_use]
pub fn scan_root(root: &Path, location: LocationType, context: ScanContext<'_>) -> ScanReport {
    let mut report = ScanReport::default();
    scan_folder(root, false, location, context, &mut report);
    report
}

fn scan_folder(
    folder: &Path,
    nested: bool,
    location: LocationType,
    context: ScanContext<'_>,
    report: &mut ScanReport,
) {
    for path in sorted_entries(folder) {
        if path.is_dir() {
            if !nested {
                scan_folder(&path, true, location, context, report);
            }
            continue;
        }
        if !is_candidate(&path) {
            continue;
        }
        if location == LocationType::SAMPLES && !nested {
            if std::fs::remove_file(&path).is_ok() || !path.exists() {
                report.deleted.push(path);
            }
            continue;
        }
        accept(&path, location, None, context, report);
    }
}

fn accept(
    entry: &Path,
    location: LocationType,
    bundle: Option<&BundleInfo>,
    context: ScanContext<'_>,
    report: &mut ScanReport,
) {
    let in_addin_folder = context.paths.is_in_addin_folder(entry);
    match Manifest::read(entry, context.settings, in_addin_folder) {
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
                if path.is_empty() {
                    product_ok = attribute("Product")
                        .is_some_and(|product| is_product_accepted(&product));
                    info.upgrade_code = attribute("UpgradeCode").unwrap_or_default();
                    info.product_code = attribute("ProductCode").unwrap_or_default();
                    info.help_file = attribute("HelpFile")
                        .filter(|file| file.ends_with(".html"))
                        .unwrap_or_default();
                }
                if name.local_name == "ComponentEntry"
                    && path.last().map(String::as_str) == Some("Components")
                    && let Some(module) = attribute("ModuleName")
                {
                    info.modules.push(module);
                }
                path.push(name.local_name);
            }
            XmlEvent::EndElement { .. } => {
                path.pop();
            }
            _ => {}
        }
    }
    product_ok.then_some(info)
}

/// The entry file a bundle component names: the `ModuleName` is a manifest path resolved
/// against the bundle (an absolute one stays); its extension must be exactly `.manifest`
/// and the file must exist; the entry is the first of the three entry extensions that
/// exists beside it.
#[must_use]
pub fn bundle_component_entry(bundle: &Path, module: &str) -> Option<PathBuf> {
    let manifest = crate::permissions::normalize(&bundle.join(module));
    if manifest
        .extension()
        .and_then(|extension| extension.to_str())
        != Some("manifest")
        || !manifest.is_file()
    {
        return None;
    }
    ENTRY_EXTENSIONS
        .iter()
        .map(|extension| manifest.with_extension(extension))
        .find(|entry| entry.is_file())
}

/// Scans the App Store root: bundles by their package contents, any other sub-folder as an
/// ordinary program folder; everything reports location type 1.
#[must_use]
pub fn scan_app_store(root: &Path, context: ScanContext<'_>) -> ScanReport {
    let mut report = ScanReport::default();
    for folder in sorted_entries(root) {
        if !folder.is_dir() {
            continue;
        }
        let is_bundle =
            folder.extension().and_then(|extension| extension.to_str()) == Some("bundle");
        if !is_bundle {
            scan_folder(
                &folder,
                true,
                LocationType::APP_STORE_BUNDLE,
                context,
                &mut report,
            );
            continue;
        }
        let Some(info) = read_bundle(&folder) else {
            continue;
        };
        for module in &info.modules {
            if let Some(entry) = bundle_component_entry(&folder, module) {
                accept(
                    &entry,
                    LocationType::APP_STORE_BUNDLE,
                    Some(&info),
                    context,
                    &mut report,
                );
            }
        }
    }
    report
}

/// Which roots a scan covers.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ScanScope {
    /// The first build: every root.
    Full,
    /// A refresh: the sample and internal roots are skipped.
    Refresh,
}

/// Scans every root in the fixed order, each only when it exists.
#[must_use]
pub fn scan_all(scope: ScanScope, context: ScanContext<'_>) -> ScanReport {
    let paths = context.paths;
    let mut report = ScanReport::default();
    let mut scan = |root: &Path, location: LocationType, report: &mut ScanReport| {
        if root.is_dir() {
            report.extend(scan_root(root, location, context));
        }
    };
    if scope == ScanScope::Full {
        for root in paths.samples.scan_order() {
            scan(root, LocationType::SAMPLES, &mut report);
        }
        scan(&paths.internal_addins, LocationType::INTERNAL, &mut report);
    }
    scan(&paths.fixed_addins(), LocationType::USER, &mut report);
    scan(&paths.fixed_scripts(), LocationType::USER, &mut report);
    if paths.app_store.is_dir() {
        report.extend(scan_app_store(&paths.app_store, context));
    }
    scan(&paths.user_scripts(), LocationType::USER, &mut report);
    scan(&paths.user_addins(), LocationType::USER, &mut report);
    scan(
        &paths.standard_installed,
        LocationType::STANDARD_INSTALLED,
        &mut report,
    );
    report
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

    struct Env {
        dir: tempfile::TempDir,
        paths: HostPaths,
        settings: ReaderSettings,
    }

    impl Env {
        fn new() -> Self {
            let dir = tempfile::tempdir().unwrap();
            let paths = HostPaths::under(dir.path());
            Self {
                dir,
                paths,
                settings: ReaderSettings::default(),
            }
        }

        fn context(&self) -> ScanContext<'_> {
            ScanContext {
                paths: &self.paths,
                settings: &self.settings,
            }
        }
    }

    #[test]
    fn programs_one_level_down_are_found() {
        let env = Env::new();
        let root = env.dir.path().join("root");
        let py = program(&root, "Alpha", "py", ADDIN);
        let ts = program(
            &root,
            "Beta",
            "ts",
            r#"{"product": "fusion360", "type": "script"}"#,
        );
        let cpp = program(&root, "Gamma", HostType::Cpp.entry_extension(), ADDIN);
        let report = scan_root(&root, LocationType::USER, env.context());
        let found: Vec<&Path> = report
            .found
            .iter()
            .map(|found| found.entry.path())
            .collect();
        assert_eq!(found, [py.as_path(), ts.as_path(), cpp.as_path()]);
        assert_eq!(report.found[0].manifest.kind, ScriptKind::AddIn);
        assert_eq!(report.found[1].manifest.kind, ScriptKind::Script);
        assert!(
            report
                .found
                .iter()
                .all(|found| found.location == LocationType::USER)
        );
        assert!(report.rejected.is_empty());
    }

    #[test]
    fn non_candidates_are_skipped() {
        let env = Env::new();
        let root = env.dir.path().join("root");
        // A JavaScript file is never an entry.
        program(&root, "Js", "js", ADDIN);
        // The stem differs from the folder name.
        let folder = root.join("Mismatch");
        std::fs::create_dir_all(&folder).unwrap();
        std::fs::write(folder.join("Other.py"), "x").unwrap();
        std::fs::write(folder.join("Other.manifest"), ADDIN).unwrap();
        // A manifest without the product key is not a candidate at all.
        program(&root, "NoProduct", "py", r#"{"type": "addin"}"#);
        // Upper-case extension.
        program(&root, "Upper", "PY", ADDIN);
        // Too deep.
        program(&root.join("Outer"), "Deep", "py", ADDIN);
        // A folder with a manifest and no entry file.
        let lonely = root.join("Lonely");
        std::fs::create_dir_all(&lonely).unwrap();
        std::fs::write(lonely.join("Lonely.manifest"), ADDIN).unwrap();
        let report = scan_root(&root, LocationType::USER, env.context());
        assert!(report.found.is_empty(), "{:?}", report.found);
        assert!(report.rejected.is_empty());
    }

    #[test]
    fn rejected_programs_are_reported() {
        let env = Env::new();
        let root = env.dir.path().join("root");
        program(&root, "Other", "py", r#"{"product": "Inventor"}"#);
        program(
            &root,
            "MacOnly",
            "py",
            r#"{"product": "Fusion", "supportedOS": "mac"}"#,
        );
        let report = scan_root(&root, LocationType::USER, env.context());
        assert!(report.found.is_empty());
        assert_eq!(
            report.rejected,
            [
                ManifestRejection::UnsupportedOs("mac".to_owned()),
                ManifestRejection::OtherProduct("Inventor".to_owned()),
            ]
        );
    }

    #[test]
    fn top_level_candidates_in_sample_roots_are_deleted() {
        let env = Env::new();
        let root = env.dir.path().join("Samples");
        std::fs::create_dir_all(&root).unwrap();
        let stray = root.join("Samples.py");
        std::fs::write(&stray, "x").unwrap();
        std::fs::write(root.join("Samples.manifest"), ADDIN).unwrap();
        let kept = program(&root, "Bolt", "py", ADDIN);
        let report = scan_root(&root, LocationType::SAMPLES, env.context());
        assert_eq!(report.deleted, std::slice::from_ref(&stray));
        assert!(!stray.exists());
        assert_eq!(report.found.len(), 1);
        assert_eq!(report.found[0].entry.path(), kept.as_path());

        // The same layout in a user folder registers the top-level program.
        let user = env.dir.path().join("User");
        std::fs::create_dir_all(&user).unwrap();
        let top = user.join("User.py");
        std::fs::write(&top, "x").unwrap();
        std::fs::write(user.join("User.manifest"), ADDIN).unwrap();
        let report = scan_root(&user, LocationType::USER, env.context());
        assert!(report.deleted.is_empty());
        assert_eq!(report.found.len(), 1);
        assert!(top.exists());
    }

    fn write_bundle(root: &Path, product: &str) -> (PathBuf, PathBuf) {
        let bundle = root.join("Store.bundle");
        let contents = bundle.join("Contents");
        std::fs::create_dir_all(&contents).unwrap();
        // The component's entry has a different stem from its folder: no stem check.
        let entry = contents.join("Tool.py");
        std::fs::write(&entry, "entry").unwrap();
        std::fs::write(contents.join("Tool.manifest"), ADDIN).unwrap();
        std::fs::write(
            bundle.join("PackageContents.xml"),
            format!(
                r#"<?xml version="1.0"?>
<ApplicationPackage Product="{product}" ProductCode="{{P}}" UpgradeCode="{{U}}" HelpFile="./Resources/Help.html">
  <CompanyDetails Name="x"/>
  <Components>
    <RuntimeRequirements OS="Win64|MacOS"/>
    <ComponentEntry ModuleName="./Contents/Tool.manifest"/>
    <ComponentEntry ModuleName="./Contents/Missing.manifest"/>
    <ComponentEntry ModuleName="./Contents/Tool.py"/>
  </Components>
</ApplicationPackage>"#
            ),
        )
        .unwrap();
        (bundle, entry)
    }

    #[test]
    fn bundles_name_manifests_and_find_entries_beside_them() {
        let env = Env::new();
        let store = env.paths.app_store.clone();
        let (bundle, entry) = write_bundle(&store, "Fusion360");
        let info = read_bundle(&bundle).unwrap();
        assert_eq!(info.product_code, "{P}");
        assert_eq!(info.upgrade_code, "{U}");
        assert_eq!(info.help_file, "./Resources/Help.html");
        assert_eq!(info.modules.len(), 3);
        assert_eq!(
            bundle_component_entry(&bundle, "./Contents/Tool.manifest"),
            Some(entry.clone())
        );
        assert_eq!(bundle_component_entry(&bundle, "./Contents/Tool.py"), None);
        let report = scan_app_store(&store, env.context());
        assert_eq!(report.found.len(), 1);
        assert_eq!(report.found[0].entry.path(), entry.as_path());
        assert_eq!(report.found[0].location, LocationType::APP_STORE_BUNDLE);
        assert_eq!(report.found[0].bundle.as_ref(), Some(&info));
    }

    #[test]
    fn app_store_plain_folders_and_foreign_bundles() {
        let env = Env::new();
        let store = env.paths.app_store.clone();
        let (bundle, _) = write_bundle(&store, "Inventor");
        assert_eq!(read_bundle(&bundle), None);
        let plain = program(&store, "Loose", "py", ADDIN);
        let report = scan_app_store(&store, env.context());
        assert_eq!(report.found.len(), 1);
        assert_eq!(report.found[0].entry.path(), plain.as_path());
        assert_eq!(report.found[0].location, LocationType::APP_STORE_BUNDLE);
        // Elsewhere a bundle folder is a plain folder.
        let elsewhere = env.dir.path().join("plain");
        write_bundle(&elsewhere, "Fusion");
        assert!(
            scan_root(&elsewhere, LocationType::USER, env.context())
                .found
                .is_empty()
        );
    }

    #[test]
    fn full_scan_order_and_refresh_scope() {
        let env = Env::new();
        let sample = program(&env.paths.samples.python_addins, "Sample", "py", ADDIN);
        let internal = program(
            &env.paths.internal_addins,
            "Inside",
            "py",
            r#"{"product": "Fusion"}"#,
        );
        let user = program(&env.paths.fixed_scripts(), "Mine", "py", ADDIN);
        let installed = program(&env.paths.standard_installed, "Bought", "py", ADDIN);
        let (_, bundled) = write_bundle(&env.paths.app_store, "Fusion");
        let report = scan_all(ScanScope::Full, env.context());
        let order: Vec<(&Path, LocationType)> = report
            .found
            .iter()
            .map(|found| (found.entry.path(), found.location))
            .collect();
        // The preference folders equal the fixed ones by default: their second scan finds
        // the same program again (the manager keeps the first registration).
        assert_eq!(
            order,
            [
                (sample.as_path(), LocationType::SAMPLES),
                (internal.as_path(), LocationType::INTERNAL),
                (user.as_path(), LocationType::USER),
                (bundled.as_path(), LocationType::APP_STORE_BUNDLE),
                (user.as_path(), LocationType::USER),
                (installed.as_path(), LocationType::STANDARD_INSTALLED),
            ]
        );
        // A program without `type` in the internal folder is an add-in.
        assert_eq!(report.found[1].manifest.kind, ScriptKind::AddIn);
        let refresh = scan_all(ScanScope::Refresh, env.context());
        assert_eq!(refresh.found.len(), 4);
        assert!(
            refresh
                .found
                .iter()
                .all(|found| found.location != LocationType::SAMPLES
                    && found.location != LocationType::INTERNAL)
        );
    }
}
