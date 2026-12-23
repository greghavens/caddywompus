//! Behavioural regressions for the migrator, the side-car readers and the content lookup,
//! plus sample-backed checks of the library link and binary contracts. Tests backed by the
//! shipped sample libraries need `CW_TEST_SPDC_DIR` and skip (early return) when it is
//! unset; the rest run anywhere.

mod common;

use cw_materials::{content, document, migrator, spd, xmlcars};
use std::collections::HashSet;
use std::fs;
use std::path::{Path, PathBuf};

use common::{samples, short};

/// A canned history for the migrator tests: current `5.0.0`, one legacy tag `16021701`.
const HISTORY_XML: &[u8] =
    b"<MaterialLibraryHistory><Current GUID=\"5.0.0\"/><Legacy ID=\"0\" GUID=\"16021701\"/></MaterialLibraryHistory>";

/// A minimal [`migrator::Env`]: canned answer sets plus the observed side effects, enough to
/// drive the texture probe, the favourites step, the state actions and the history-driven
/// dispatch.
struct ProbeEnv {
    existing: Vec<PathBuf>,
    stat_ok: Vec<PathBuf>,
    writable: Vec<PathBuf>,
    logs: Vec<String>,
    copies: Vec<(PathBuf, PathBuf)>,
    worker_code: Option<i32>,
    cleared_preferred: usize,
    cleared_opened: usize,
    unloaded: Vec<PathBuf>,
    /// Every platform action the dispatch drove, in call order.
    actions: Vec<migrator::PlatformAction>,
    /// Bytes returned for `ReducedLibraryContent.xml`; `None` makes the read fail.
    filter_data: Option<Vec<u8>>,
}

impl ProbeEnv {
    fn new() -> Self {
        Self {
            existing: Vec::new(),
            stat_ok: Vec::new(),
            writable: Vec::new(),
            logs: Vec::new(),
            copies: Vec::new(),
            worker_code: None,
            cleared_preferred: 0,
            cleared_opened: 0,
            unloaded: Vec::new(),
            actions: Vec::new(),
            filter_data: None,
        }
    }
}

impl migrator::Env for ProbeEnv {
    fn file_exists(&mut self, path: &Path) -> bool {
        self.existing.iter().any(|p| p == path)
    }
    fn read_file(&mut self, path: &Path) -> std::io::Result<Vec<u8>> {
        if path
            .file_name()
            .is_some_and(|n| n == migrator::files::REDUCED)
        {
            return match &self.filter_data {
                Some(data) => Ok(data.clone()),
                None => Err(std::io::Error::other("missing filter file")),
            };
        }
        Ok(HISTORY_XML.to_vec())
    }
    fn log(&mut self, message: &str) {
        self.logs.push(message.to_string());
    }
    fn spawn_worker(&mut self, _invocation: &migrator::WorkerInvocation) -> Option<i32> {
        self.worker_code
    }
    fn copy_favourites_file(&mut self, from: &Path, to: &Path) -> std::io::Result<()> {
        self.copies.push((from.to_path_buf(), to.to_path_buf()));
        Ok(())
    }
    fn sleep(&mut self, _secs: u64) {}
    fn terminate_hosts(&mut self) {}
    fn asset_library_manager_init(&mut self) -> bool {
        true
    }
    fn stat_ok(&mut self, path: &Path) -> bool {
        self.stat_ok.iter().any(|p| p == path)
    }
    fn open_for_writing(&mut self, path: &Path) -> bool {
        self.writable.iter().any(|p| p == path)
    }
    fn unload_library(&mut self, path: &Path) {
        self.unloaded.push(path.to_path_buf());
    }
    fn clear_preferred_textures(&mut self) {
        self.cleared_preferred += 1;
    }
    fn clear_opened_export_library(&mut self) {
        self.cleared_opened += 1;
    }
    fn creatable(&mut self, _folder: &Path) -> bool {
        false
    }
    fn platform_action(&mut self, action: migrator::PlatformAction) -> std::io::Result<()> {
        self.actions.push(action);
        Ok(())
    }
}

fn probe_paths() -> migrator::MigratorPaths<'static> {
    migrator::MigratorPaths {
        exe_dir: "/exe",
        history_path: Path::new("/addin/MaterialLibraryHistory.xml"),
    }
}

/// `<base>/<tag>/<name>` built with native joins, the way the migrator builds them.
fn under(base: &str, tag: &str, name: &str) -> PathBuf {
    Path::new(base).join(tag).join(name)
}

/// The texture probe order: working folder stat required; preferred Mats optional (clears
/// the preferred state on a miss and continues); fallback Mats required; both exported
/// files stat; both open, and a second-open failure unloads the first and clears the
/// opened-library state.
#[test]
fn texture_probe_order_holds() {
    let working = Path::new("/base").join("5.0.0");
    let preferred = working.join(migrator::files::TEXTURE_PREFERRED);
    let fallback = working.join(migrator::files::TEXTURE_FALLBACK);
    let physical = working.join(migrator::files::file(migrator::files::EXPORT_PHYSICAL));
    let base = working.join(migrator::files::file(migrator::files::EXPORT_BASE));

    // Working folder missing → fail immediately, nothing cleared.
    let mut env = ProbeEnv::new();
    assert!(!migrator::texture_probe(&working, &mut env));
    assert_eq!(env.cleared_preferred, 0);

    // Preferred missing, fallback missing → preferred cleared once, then fail.
    let mut env = ProbeEnv::new();
    env.stat_ok.push(working.clone());
    assert!(!migrator::texture_probe(&working, &mut env));
    assert_eq!(env.cleared_preferred, 1);

    // Full success: everything present, including the preferred texture folder.
    let mut env = ProbeEnv::new();
    env.stat_ok.push(working.clone());
    env.stat_ok.push(preferred.clone());
    env.stat_ok.push(fallback.clone());
    env.stat_ok.push(physical.clone());
    env.stat_ok.push(base.clone());
    env.writable.push(physical.clone());
    env.writable.push(base.clone());
    assert!(migrator::texture_probe(&working, &mut env));
    assert_eq!(env.cleared_preferred, 0, "preferred present, not cleared");

    // Preferred present, fallback missing → required, fail.
    let mut env = ProbeEnv::new();
    env.stat_ok.push(working.clone());
    env.stat_ok.push(preferred.clone());
    assert!(!migrator::texture_probe(&working, &mut env));
    assert_eq!(env.cleared_preferred, 0);

    // Second open fails → unload the first, clear the opened-library state, fail.
    let mut env = ProbeEnv::new();
    env.stat_ok.push(working.clone());
    env.stat_ok.push(fallback.clone());
    env.stat_ok.push(physical.clone());
    env.stat_ok.push(base.clone());
    env.writable.push(physical.clone());
    assert!(!migrator::texture_probe(&working, &mut env));
    assert_eq!(env.unloaded, vec![physical.clone()]);
    assert_eq!(env.cleared_opened, 1);
}

/// The favourites copy line: [`migrator::FAVOURITES_COPY_LABEL`], the quoted source, ` to `,
/// the quoted destination; `"` and `&` inside a path are preceded by `&`.
#[test]
fn fixed_log_templates() {
    // The favourites copy line, driven through the real favourites step. The fallback
    // search walks the compiled-in ids, so the source lives under the first of them. The
    // paths render as probed.
    let mut env = ProbeEnv::new();
    let source = under("/base", "15050701", "Favorites.matlib");
    env.existing.push(source.clone());
    assert_eq!(
        migrator::resolve_favourites(
            Path::new("/base"),
            "5.0.0",
            None,
            &migrator::default_fallback_ids(),
            &mut env
        ),
        migrator::FavouritesResult::Copied(source.clone())
    );
    let dest = under("/base", "5.0.0", "Favorites.matlib");
    assert_eq!(
        env.logs,
        vec![format!(
            "{}\"{}\" to \"{}\"",
            migrator::FAVOURITES_COPY_LABEL,
            source.display(),
            dest.display()
        )]
    );
    // Quote and ampersand inside a path are preceded by `&`.
    assert_eq!(
        migrator::quote_path(Some("C:\\A&B \"x\"\\f")),
        "\"C:\\A&&B &\"x&\"\\f\""
    );
}

/// The worker's exit code never changes the migrator's own exit code: `migratelib` exits 0
/// whenever the history was read, whatever the worker returned.
#[test]
fn worker_exit_code_never_changes_migrator_exit() {
    let mut env = ProbeEnv::new();
    env.existing
        .push(under("/base", "16021701", "adexmtsv.cfg"));
    env.existing
        .push(under("/base", "16021701", "Favorites.matlib"));
    env.worker_code = Some(7); // a divergent child result must not leak
    let argv: Vec<String> = vec![
        "MaterialLibraryMigrator".into(),
        "migratelib".into(),
        "/base".into(),
    ];
    assert_eq!(migrator::dispatch(&argv, &probe_paths(), &mut env), 0);
    // No banner: the source-path line comes first, then the favourites step runs.
    assert_eq!(
        env.logs.first(),
        Some(&format!(
            "{}\"{}\"",
            migrator::SOURCE_PATH_LABEL,
            under("/base", "16021701", "adexmtsv.cfg").display()
        ))
    );
    assert_eq!(env.copies.len(), 1);
}

/// `LocalMaterialRecords.xml` is an inert shipped file (nothing reads or writes it at run
/// time): the reader exposes `ID`, `UUID` and `Updated` verbatim and ignores `Status`, so
/// records differing only in `Status` parse identically.
#[test]
fn local_material_records_reader_ignores_status() {
    let parse = |status: &str| {
        xmlcars::LocalMaterialRecords::parse(
            format!(
                r#"<LocalMaterials Updated="0">
  <Material ID="ACADGen-082" UUID="a75ebeda-6075-41fa-8337-48999b076724" Updated="0" Status="{status}" />
</LocalMaterials>"#
            )
            .as_bytes(),
        )
        .unwrap()
    };
    let records = parse("1");
    assert_eq!(records.updated, "0");
    assert_eq!(records.records.len(), 1);
    assert_eq!(records.records[0].id, "ACADGen-082");
    assert_eq!(records.records[0].updated, "0");
    assert_eq!(records, parse("0"));
}

/// The export chain gate: the filter file is
/// `<base>/<current tag>/ReducedLibraryContent.xml`, read by the gate BEFORE any platform
/// action — a read/parse failure exits 1 with nothing done and logs
/// nothing. The gate also requires BOTH Mats folders of the current tag to stat (status >=
/// 2); the preferred folder is required here, unlike [`migrator::texture_probe`], which
/// treats it as optional. On the success path the export chain drives the four platform
/// operations in order and exits 0.
#[test]
fn export_gate_reads_filter_and_requires_both_mats() {
    let argv: Vec<String> = vec![
        "MaterialLibraryMigrator".into(),
        "export".into(),
        "/base".into(),
    ];
    let folder = Path::new("/base").join("5.0.0");

    // Success: filter readable, both Mats folders stat → the four operations, exit 0.
    let mut env = ProbeEnv::new();
    env.filter_data = Some(
        b"<ReducedLibraryContent><Material ID=\"A\"/><Material ID=\"B\"/></ReducedLibraryContent>"
            .to_vec(),
    );
    env.stat_ok
        .push(folder.join(migrator::files::TEXTURE_PREFERRED));
    env.stat_ok
        .push(folder.join(migrator::files::TEXTURE_FALLBACK));
    assert_eq!(migrator::dispatch(&argv, &probe_paths(), &mut env), 0);
    assert_eq!(
        env.actions,
        vec![
            migrator::PlatformAction::LoadOldLibraries {
                physical: folder.join(migrator::files::file(migrator::files::PHYSICAL)),
                base: folder.join(migrator::files::file(migrator::files::BASE)),
            },
            migrator::PlatformAction::CreateExportLibraries {
                physical: folder.join(migrator::files::file(migrator::files::EXPORT_PHYSICAL)),
                base: folder.join(migrator::files::file(migrator::files::EXPORT_BASE)),
            },
            migrator::PlatformAction::CopyDefinitionsById {
                ids: vec!["A".to_string(), "B".to_string(), "PhysMat".to_string()],
                from: folder.clone(),
                to: folder.clone(),
            },
            migrator::PlatformAction::CommitLibraries {
                physical: folder.join(migrator::files::file(migrator::files::EXPORT_PHYSICAL)),
                base: folder.join(migrator::files::file(migrator::files::EXPORT_BASE)),
            },
        ]
    );

    // Filter missing → the gate fails before any platform action; exit 1, nothing done.
    let mut env = ProbeEnv::new();
    assert_eq!(migrator::dispatch(&argv, &probe_paths(), &mut env), 1);
    assert!(env.actions.is_empty());
    assert!(env.logs.is_empty(), "the gate's failure paths are silent");

    // Filter readable but the fallback Mats folder missing → the gate still fails; exit 1.
    let mut env = ProbeEnv::new();
    env.filter_data = Some(b"<ReducedLibraryContent/>".to_vec());
    env.stat_ok
        .push(folder.join(migrator::files::TEXTURE_PREFERRED));
    assert_eq!(migrator::dispatch(&argv, &probe_paths(), &mut env), 1);
    assert!(env.actions.is_empty());
}

/// Binary values of the shipped libraries map to local texture candidates: every
/// `unifiedbitmap_Bitmap` / `bumpmap_Bitmap` value names its library by the fixed name of
/// `library.spdc` (or none), and its candidate lies under the single local tier folder.
#[test]
fn binary_values_map_to_local_tier_candidates() {
    let Some((root, paths)) = samples() else {
        return;
    };
    let mut mapped = 0usize;
    for path in &paths {
        let where_ = short(&root, path);
        let bytes = fs::read(path).unwrap();
        let file = spd::read(&bytes).unwrap();
        let segment = file
            .segments
            .iter()
            .find(|s| s.name == "__spd_index__.xml")
            .unwrap_or_else(|| panic!("{where_}: no library segment"));
        let (library, _) = document::parse(&segment.payload).unwrap().to_library();
        for asset in library.assets() {
            let (owner, id) = match asset.class.as_str() {
                "UnifiedBitmap" => (content::TextureOwner::UnifiedBitmap, "unifiedbitmap_Bitmap"),
                "BumpMap" => (content::TextureOwner::BumpMap, "bumpmap_Bitmap"),
                _ => continue,
            };
            for property in asset.all_of(id) {
                let value = property.value.as_str();
                if value.is_empty() {
                    continue;
                }
                if let Some((lib, _)) = value.rsplit_once('#')
                    && !lib.is_empty()
                {
                    assert_eq!(
                        content::library_file_name(lib),
                        Some("library.spdc"),
                        "{where_}: {value}"
                    );
                }
                let candidate = content::texture_candidate(owner, value, |_| false)
                    .unwrap_or_else(|e| panic!("{where_}: {e}"))
                    .unwrap_or_else(|| panic!("{where_}: {value} has no candidate"));
                assert!(
                    candidate.starts_with("1/Mats/") || candidate.starts_with("cloud/resource/1/"),
                    "{where_}: {value} -> {candidate}"
                );
                mapped += 1;
            }
        }
    }
    assert!(mapped > 0, "no bitmap values in the samples");
}

/// `ProteinLibrary` is the fixed name of `library.spdc`. Every cross-library link in
/// prism_library.spdc carries that name (945/945); no shipped file stores the name itself —
/// the literal occurs only inside link-typed values; all 344 protein_implementation links
/// are self-references whose target set equals the `Protein-…` MaterialAsset names in prism
/// exactly (none of those names exists in library.spdc, so they never resolve there); 596
/// of the 601 cross surface_normal/opaque_albedo targets name `library.spdc`
/// UnifiedBitmap assets and the other 5 name nothing shipped.
#[test]
fn protein_library_is_library_spdc() {
    assert_eq!(
        content::library_file_name(content::PROTEIN_LIBRARY),
        Some("library.spdc")
    );
    let Some((root, paths)) = samples() else {
        return;
    };
    let mut found_prism = false;
    let mut found_library = false;
    let mut prism_lib: Option<cw_materials::model::Library> = None;
    let mut library_lib: Option<cw_materials::model::Library> = None;
    for path in &paths {
        let base = path.file_name().unwrap().to_string_lossy().into_owned();
        let where_ = short(&root, path);
        let bytes = fs::read(path).unwrap();
        let file = spd::read(&bytes).unwrap();
        let segment = file
            .segments
            .iter()
            .find(|s| s.name == "__spd_index__.xml")
            .unwrap_or_else(|| panic!("{where_}: no library segment"));
        let doc = document::parse(&segment.payload).expect("library segment parses");

        // The literal occurs only inside link-typed values: no sample self-identifies as
        // ProteinLibrary through an element name, attribute key or attribute value, and
        // no non-link text carries it.
        let mut literal_positions = (0usize, 0usize, 0usize, 0usize, 0usize);
        fn walk(el: &document::Element, counts: &mut (usize, usize, usize, usize, usize)) {
            if el.name.contains("ProteinLibrary") {
                counts.0 += 1;
            }
            for (key, value) in &el.attrs {
                if key.contains("ProteinLibrary") {
                    counts.1 += 1;
                }
                if value.contains("ProteinLibrary") {
                    counts.2 += 1;
                }
            }
            if el.text.contains("ProteinLibrary") {
                if el.attr("type") == Some("link") {
                    counts.3 += 1;
                } else {
                    counts.4 += 1;
                }
            }
            for child in &el.children {
                walk(child, counts);
            }
        }
        for el in doc.spd.iter().chain(doc.metaspd.iter()) {
            walk(el, &mut literal_positions);
        }
        let (el_names, attr_keys, attr_values, link_texts, other_texts) = literal_positions;
        assert_eq!(
            (el_names, attr_keys, attr_values, other_texts),
            (0, 0, 0, 0),
            "{where_}: the literal occurs outside link-typed values"
        );

        let (library, diags) = doc.to_library();
        match base.as_str() {
            "prism_library.spdc" => {
                found_prism = true;
                // Every cross-library link names ProteinLibrary, and the literal count
                // matches the cross-library link count exactly.
                assert!(
                    diags.iter().all(|d| matches!(
                        d,
                        document::Diagnostic::CrossLibraryLink { library, .. }
                            if library == "ProteinLibrary"
                    )),
                    "{where_}: cross-library link libraries: {diags:?}"
                );
                assert_eq!(link_texts, 945, "{where_}: ProteinLibrary link values");
                // All 344 protein_implementation links are self-references; the target
                // set equals the Protein-… asset-name set exactly; none of those names
                // exists in library.spdc.
                let mut protein_assets: HashSet<&str> = HashSet::new();
                let mut targets: HashSet<&str> = HashSet::new();
                for asset in library.assets() {
                    if asset.class != "MaterialAsset" || !asset.name.starts_with("Protein-") {
                        continue;
                    }
                    let asset_name = asset.name.as_str();
                    protein_assets.insert(asset_name);
                    let (_, target) = asset
                        .all_of("protein_implementation")
                        .next()
                        .and_then(|p| p.link_target())
                        .expect("protein_implementation is a link");
                    assert_eq!(target, asset_name, "{where_}: {asset_name}: self-reference");
                    targets.insert(target);
                }
                assert_eq!(protein_assets.len(), 344, "{where_}: Protein-… assets");
                assert_eq!(targets, protein_assets, "{where_}: target set");
                prism_lib = Some(library);
            }
            "library.spdc" => {
                found_library = true;
                // The complementary profile: no cross-library link at all, and the
                // literal never occurs.
                assert!(diags.is_empty(), "{where_}: link diagnostics: {diags:?}");
                assert_eq!(link_texts, 0, "{where_}: ProteinLibrary link values");
                let names: HashSet<&str> =
                    library.assets().iter().map(|a| a.name.as_str()).collect();
                assert!(
                    !names.iter().any(|n| n.starts_with("Protein-")),
                    "{where_}: Protein-… names in library.spdc"
                );
                library_lib = Some(library);
            }
            _ => {}
        }
    }
    assert!(
        found_prism,
        "{} is set but prism_library.spdc is not among the samples: {:?}",
        common::SAMPLE_DIR_VAR,
        paths
    );
    assert!(
        found_library,
        "{} is set but library.spdc is not among the samples: {:?}",
        common::SAMPLE_DIR_VAR,
        paths
    );
    // The cross texture targets resolve against library.spdc's UnifiedBitmap names: 596 of
    // 601 hit, 5 name nothing shipped, and none names a prism asset.
    let prism_lib = prism_lib.expect("prism_library.spdc parsed");
    let library_lib = library_lib.expect("library.spdc parsed");
    let bitmap_names: HashSet<&str> = library_lib
        .assets()
        .iter()
        .filter(|a| a.class == "UnifiedBitmap")
        .map(|a| a.name.as_str())
        .collect();
    let prism_names: HashSet<&str> = prism_lib.assets().iter().map(|a| a.name.as_str()).collect();
    let mut hits = 0usize;
    let mut total = 0usize;
    let mut in_prism = 0usize;
    for asset in prism_lib.assets() {
        for property in &asset.properties {
            if property.id != "surface_normal" && property.id != "opaque_albedo" {
                continue;
            }
            let Some((library_part, target)) = property.link_target() else {
                continue;
            };
            if library_part != "ProteinLibrary" {
                continue;
            }
            total += 1;
            if prism_names.contains(target) {
                in_prism += 1;
            }
            if bitmap_names.contains(target) {
                hits += 1;
            }
        }
    }
    assert_eq!(total, 601, "prism_library.spdc: cross texture targets");
    assert_eq!(
        hits, 596,
        "prism_library.spdc: targets naming library.spdc bitmaps"
    );
    assert_eq!(
        in_prism, 0,
        "prism_library.spdc: targets naming a prism asset"
    );
}
