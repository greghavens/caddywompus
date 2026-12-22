//! Pins for the items recorded in `UNCERTAIN.md`: ignored while the item is open, kept as
//! active regressions (no `#[ignore]`) once the item is resolved.
//!
//! Run with `cargo test -p cw-materials -- --ignored`. Pins backed by the shipped sample
//! libraries need `CW_TEST_SPDC_DIR` and skip (early return) when it is unset; the rest run
//! anywhere. Each pin encodes the current best understanding so a differential run against
//! Fusion, a different sample set, or a matching zlib backend confirms or refutes it.

mod common;

use cw_materials::{document, migrator, spd, xmlcars};
use std::collections::HashSet;
use std::fs;
use std::path::{Path, PathBuf};

use common::{samples, short};

/// Recompress `payload` with the crate's zlib backend at the given level.
fn recompress(payload: &[u8], level: u32) -> Vec<u8> {
    use flate2::{Compression, write::ZlibEncoder};
    use std::io::Write;
    let mut enc = ZlibEncoder::new(Vec::new(), Compression::new(level));
    enc.write_all(payload).expect("write to Vec");
    enc.finish().expect("finish zlib")
}

/// U-SP-1 (compression variants): no stock zlib level reproduces any `library.spdc` stream,
/// the compressed index included.
///
/// Every stored stream — both data segments and the compressed index — carries CMF `78 01`
/// (FLEVEL 0), unlike prism's `78 9c`, and recompressing the inflated payload at any level
/// 0–9 never yields the stored bytes. If a future backend or sample set changes this, the
/// differential run refutes the entry and the writer can claim byte-exact reproduction of
/// that file. The named fixture is required once the sample directory is configured: the pin
/// must not pass by finding nothing to check.
#[test]
#[ignore = "needs differential confirmation"]
fn library_spdc_streams_not_reproducible_by_stock_zlib() {
    let Some((root, paths)) = samples() else {
        return;
    };
    let mut found = false;
    for path in &paths {
        let base = path.file_name().unwrap().to_string_lossy().into_owned();
        if base != "library.spdc" {
            continue;
        }
        found = true;
        let bytes = fs::read(path).unwrap();
        let file = spd::read(&bytes).unwrap();
        let where_ = short(&root, path);
        // The data segments: CMF byte and stock-zlib irreproducibility at every level.
        for seg in &file.segments {
            assert_eq!(
                seg.stored[0..2],
                [0x78, 0x01],
                "{where_}: {} CMF byte",
                seg.name
            );
            for level in 0u32..=9 {
                assert_ne!(
                    recompress(&seg.payload, level),
                    seg.stored,
                    "{where_}: {} reproduced by stock zlib level {level}",
                    seg.name
                );
            }
        }
        // The compressed index is a stream like any other (the registry entry describes
        // *all* streams): same CMF check, same irreproducibility, on the header's index
        // bytes inflated through the header's own size fields.
        let h = &file.header;
        let index = &bytes[h.index_offset as usize..(h.index_offset + h.index_csize) as usize];
        assert_eq!(index[0..2], [0x78, 0x01], "{where_}: index CMF byte");
        let mut dec = flate2::read::ZlibDecoder::new(index);
        let mut payload = Vec::new();
        use std::io::Read;
        dec.read_to_end(&mut payload).expect("index inflates");
        assert_eq!(
            payload.len() as u64 + 1,
            h.index_dsize_plus_one,
            "{where_}: index size field disagrees with the inflation"
        );
        for level in 0u32..=9 {
            assert_ne!(
                recompress(&payload, level),
                index,
                "{where_}: index reproduced by stock zlib level {level}"
            );
        }
    }
    assert!(
        found,
        "{} is set but library.spdc is not among the samples: {:?}",
        common::SAMPLE_DIR_VAR,
        paths
    );
}

/// U-SP-3 (schema version gap): `0x00010000` is the only observed container version, and the
/// translator's rejection rule (nonzero low 16 version bits) holds for synthetic containers.
#[test]
#[ignore = "needs differential confirmation"]
fn only_version_1_0_observed_and_low_bits_rejected() {
    // The rejection rule, on a synthetic container (no sample needed).
    let payload = b"low-bit-rejection-check";
    let mut data = spd::write(
        &[spd::WriteSegment {
            name: "__spd_binaries__.xml",
            payload,
            compress: true,
        }],
        &spd::WriterOptions::default(),
    )
    .expect("write synthetic container");
    assert_eq!(spd::parse_header(&data).unwrap().version, 0x0001_0000);
    data[4] |= 1;
    assert!(matches!(
        spd::parse_header(&data),
        Err(spd::SpdError::UnsupportedVersion(_))
    ));

    // The observed versions: both shipped libraries are `0x00010000`.
    let Some((root, paths)) = samples() else {
        return;
    };
    for path in &paths {
        let bytes = fs::read(path).unwrap();
        let header = spd::parse_header(&bytes).unwrap();
        assert_eq!(
            header.version,
            0x0001_0000,
            "{}: container version",
            short(&root, path)
        );
    }
}

/// A canned history for the migrator pins: current `5.0.0`, one legacy tag `16021701`.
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

/// U-MIG-4 (texture-folder semantics, RESOLVED 2026-12-22): the decoded order of
/// `FUN_140009670` holds — working folder stat required; preferred Mats optional (clears
/// the preferred global on a miss and continues); fallback Mats required; both exported
/// files stat; both open, and a second-open failure unloads the first and clears the
/// opened-library global. The stat check is type-classified (status >= 2: file, directory
/// or resolved symlink pass; not-found and unknown fail) — see UNCERTAIN.md U-MIG-4.
#[test]
fn texture_probe_decoded_order_holds() {
    let working = Path::new("/base").join("5.0.0");
    let preferred = working.join(migrator::files::TEXTURE_PREFERRED);
    let fallback = working.join(migrator::files::TEXTURE_FALLBACK);
    let physical = working.join(migrator::files::EXPORT_PHYSICAL);
    let base = working.join(migrator::files::EXPORT_BASE);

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

    // Second open fails → unload the first, clear the opened-library global, fail.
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

/// U-MIG-5 (T-MIG-1 fixed wording): only two log lines are verbatim from the binary — the
/// history failure line (typo included, 35 characters) and the favourites copy line
/// (`"Favorites Library: Copy from  "` + source + `"to"` + dest, two spaces after "from",
/// bare "to"). Every other message is this port's own wording.
#[test]
#[ignore = "needs differential confirmation"]
fn only_two_verbatim_log_lines_are_known() {
    assert_eq!(
        migrator::HISTORY_FAILURE_LINE,
        "Faild : GetMaterialLibraryHistory()"
    );
    assert_eq!(migrator::HISTORY_FAILURE_LINE.len(), 35);

    // The favourites copy line, driven through the real favourites step. The fallback
    // search walks the compiled-in ids, so the source lives under the first of them. The
    // template is verbatim; the port renders the native paths it actually probed.
    let mut env = ProbeEnv::new();
    let source = under("/base", "15050701", "Favorites.adsklib");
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
    let dest = under("/base", "5.0.0", "Favorites.adsklib");
    assert_eq!(
        env.logs,
        vec![format!(
            "Favorites Library: Copy from  {}to{}",
            source.display(),
            dest.display()
        )]
    );
}

/// U-AL-14 (resolved, migrator side): the worker's exit code never changes the migrator's
/// own exit code. `migratelib` exits 0 whenever the history was read, whatever
/// `cmenginebuilder.exe` returned. The worker side (conflict handling after dispatch) is
/// documented in UNCERTAIN.md §U-AL-14; this test is the regression guard for the
/// migrator-side contract.
#[test]
fn worker_exit_code_never_changes_migrator_exit() {
    let mut env = ProbeEnv::new();
    env.existing
        .push(under("/base", "16021701", "adexmtsv.cfg"));
    env.existing
        .push(under("/base", "16021701", "Favorites.adsklib"));
    env.worker_code = Some(7); // a divergent child result must not leak
    let argv: Vec<String> = vec![
        "MaterialLibraryMigrator".into(),
        "migratelib".into(),
        "/base".into(),
    ];
    assert_eq!(migrator::dispatch(&argv, &probe_paths(), &mut env), 0);
    // The history-driven branch starts logging (§9.5) and runs the favourites step.
    assert_eq!(
        env.logs.first().map(String::as_str),
        Some("Material Library Migrator started")
    );
    assert_eq!(env.copies.len(), 1);
}

/// U-AL-12: the sidecar reader exposes `ID`, `UUID` and `Updated` only — a `Status` attribute is silently ignored and no writer exists yet. Which process changes `Updated`
/// and `Status` is unconfirmed.
#[test]
#[ignore = "needs differential confirmation"]
fn local_material_records_reader_ignores_status() {
    let records = xmlcars::LocalMaterialRecords::parse(
        br#"<LocalMaterials Updated="0">
  <Material ID="ACADGen-082" UUID="a75ebeda-6075-41fa-8337-48999b076724" Updated="0" Status="1" />
</LocalMaterials>"#,
    )
    .unwrap();
    assert_eq!(records.updated, "0");
    assert_eq!(records.records.len(), 1);
    assert_eq!(records.records[0].id, "ACADGen-082");
    assert_eq!(records.records[0].updated, "0");
    // `Status="1"` parsed without error and is not exposed anywhere: the struct has no
    // status field. If a future differential run pins the mutation rule, this pin is the
    // place that changes.
}

/// U-MIG-6 (export chain gate, RESOLVED 2026-12-22): the filter file is
/// `<base>/<current tag>/ReducedLibraryContent.xml`, read by the gate (`FUN_140008de0`)
/// BEFORE any platform action — a read/parse failure exits 1 with nothing done and logs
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
                physical: folder.join(migrator::files::PHYSICAL),
                base: folder.join(migrator::files::BASE),
            },
            migrator::PlatformAction::CreateExportLibraries {
                physical: folder.join(migrator::files::EXPORT_PHYSICAL),
                base: folder.join(migrator::files::EXPORT_BASE),
            },
            migrator::PlatformAction::CopyDefinitionsById {
                ids: vec!["A".to_string(), "B".to_string(), "PhysMat".to_string()],
                from: folder.clone(),
                to: folder.clone(),
            },
            migrator::PlatformAction::CommitLibraries {
                physical: folder.join(migrator::files::EXPORT_PHYSICAL),
                base: folder.join(migrator::files::EXPORT_BASE),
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

/// U-AL-4 (content location, OPEN): the resolution mechanism is settled (UNCERTAIN.md
/// U-AL-4), but where the texture content lives on disk is environment-dependent. The
/// binary table is an index: the `off`/`csize` fields are offsets into the separately
/// installed content package — the entry sizes sum to far more than both shipped containers
/// — and the golden runtime prefix's material library root
/// (`%ALLUSERSPROFILE%\Common\Material Library\5.0.0\`) holds the `.adsklib` packages and
/// `ReducedLibraryContent.xml` but no `assetlibrary_base.fbm` and no image files. A
/// differential run that finds the content relative to the container, or at a fixed
/// install location, refutes this pin.
#[test]
#[ignore = "needs differential confirmation"]
fn binary_content_location_environment_dependent() {
    let Some((root, paths)) = samples() else {
        return;
    };
    let mut found = false;
    for path in &paths {
        let base = path.file_name().unwrap().to_string_lossy().into_owned();
        let where_ = short(&root, path);
        let bytes = fs::read(path).unwrap();
        let file = spd::read(&bytes).unwrap();
        let table_seg = file
            .segments
            .iter()
            .find(|s| s.name == "__spd_binaries__.xml")
            .unwrap_or_else(|| panic!("{where_}: no binaries segment"));
        let table = document::parse(&table_seg.payload).expect("binaries segment parses");
        let mut size_sum = 0u64;
        let mut max_off = 0u64;
        for el in &table.spd {
            if el.name != "binary" {
                continue;
            }
            if let Some(ch) = el.child("csize") {
                size_sum += ch.text.parse::<u64>().expect("csize is an integer");
            }
            if let Some(ch) = el.child("off") {
                max_off = max_off.max(ch.text.parse::<u64>().expect("off is an integer"));
            }
        }
        assert!(
            size_sum > 64 * bytes.len() as u64,
            "{where_}: {base}: entry sizes {size_sum} could fit the container {} bytes",
            bytes.len()
        );
        assert!(
            max_off > 64 * bytes.len() as u64,
            "{where_}: {base}: largest offset {max_off} inside the container"
        );
        found = true;
    }
    assert!(
        found,
        "{} is set but no samples were found: {:?}",
        common::SAMPLE_DIR_VAR,
        paths
    );
}

/// U-AL-5 (library identity, OPEN): the schema and identity of the `ProteinLibrary`
/// library are runtime state, not observable from the shipped artifacts. Current best
/// understanding, asserted below so a differential run can refute it: the writer side
/// spells the target library literally `ProteinLibrary` (NaSPDTranslator string
/// 1802c7a20, ProteinToSPD writer path, labelled "Protein Library parameter" /
/// "External Protein Library parameter" / "Found in Fusion Mat Lib/external, Not shown
/// in spdc"); every cross-library link in prism_library.spdc carries that prefix
/// (945/945 — the active fixture test pins the full profile); no shipped file
/// self-identifies as ProteinLibrary — the literal occurs only inside link-typed values
/// (zero element names, attribute keys, attribute values or other texts in either
/// sample), the prologue root `<spdfile version="0.1">` stores no library name and the
/// crate's `Library` has no name field; all 344 protein_implementation links are
/// self-references whose target set equals the `Protein-…` MaterialAsset names in prism
/// exactly, and none of those names exists in library.spdc; 596/601 cross
/// surface_normal/opaque_albedo targets name `library.spdc` UnifiedBitmap assets, but
/// that overlap does not establish identity (5 targets name nothing shipped, 0/601 name
/// any prism asset); and `GetLibraryByIdentifier` (NsTypes10, FUN_180099e10)
/// thin-delegates to a runtime vtable, so identity lives in runtime state. If a future
/// sample ships the ProteinLibrary library, or a differential run observes the identity
/// mechanism, this pin fails and the writer can carry the resolved schema.
#[test]
#[ignore = "needs differential confirmation"]
fn protein_library_identity_requires_runtime_observation() {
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
                    protein_assets.insert(asset.name.as_str());
                    let (_, target) = asset
                        .all_of("protein_implementation")
                        .next()
                        .and_then(|p| p.link_target())
                        .expect("protein_implementation is a link");
                    assert_eq!(
                        target,
                        asset.name.as_str(),
                        "{where_}: {asset.name}: self-reference"
                    );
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
    // The 596/601 overlap between the cross texture targets and library.spdc's
    // UnifiedBitmap names — evidence for the writer path, NOT an identity: 5 targets
    // name nothing shipped, and 0/601 name any prism asset.
    let prism_lib = prism_lib.expect("prism_library.spdc parsed");
    let library_lib = library_lib.expect("library.spdc parsed");
    let bitmap_names: HashSet<&str> = library_lib
        .assets()
        .iter()
        .filter(|a| a.class == "UnifiedBitmap")
        .map(|a| a.name.as_str())
        .collect();
    let prism_names: HashSet<&str> =
        prism_lib.assets().iter().map(|a| a.name.as_str()).collect();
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
    assert_eq!(hits, 596, "prism_library.spdc: targets naming library.spdc bitmaps");
    assert_eq!(in_prism, 0, "prism_library.spdc: targets naming a prism asset");
}
