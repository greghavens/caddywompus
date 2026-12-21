//! Ignored pins for the open items recorded in `UNCERTAIN.md`.
//!
//! Run with `cargo test -p cw-materials -- --ignored`. Pins backed by the shipped sample
//! libraries need `CW_TEST_SPDC_DIR` and skip (early return) when it is unset; the rest run
//! anywhere. Each pin encodes the current best understanding so a differential run against
//! Fusion, a different sample set, or a matching zlib backend confirms or refutes it.

mod common;

use cw_materials::{migrator, schema, spd, xmlcars};
use std::fs;

use common::{samples, short};

/// Recompress `payload` with the crate's zlib backend at the given level.
fn recompress(payload: &[u8], level: u32) -> Vec<u8> {
    use flate2::{Compression, write::ZlibEncoder};
    use std::io::Write;
    let mut enc = ZlibEncoder::new(Vec::new(), Compression::new(level));
    enc.write_all(payload).expect("write to Vec");
    enc.finish().expect("finish zlib")
}

/// U-SP-1 (compression variants): no stock zlib level reproduces any `library.spdc` stream.
///
/// Every stored stream carries CMF `78 01` (FLEVEL 0), unlike prism's `78 9c`, and recompressing
/// the inflated payload at any level 0–9 never yields the stored bytes. If a future backend or
/// sample set changes this, the differential run refutes the entry and the writer can claim
/// byte-exact reproduction of that file.
#[test]
#[ignore = "needs differential confirmation"]
fn library_spdc_streams_not_reproducible_by_stock_zlib() {
    let Some((root, paths)) = samples() else {
        return;
    };
    for path in &paths {
        let base = path.file_name().unwrap().to_string_lossy().into_owned();
        if base != "library.spdc" {
            continue;
        }
        let bytes = fs::read(path).unwrap();
        let file = spd::read(&bytes).unwrap();
        for seg in &file.segments {
            let where_ = short(&root, path);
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
    }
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
/// drive the texture probe, the favourites step and the history-driven dispatch.
struct ProbeEnv {
    existing: Vec<String>,
    stat_ok: Vec<String>,
    writable: Vec<String>,
    logs: Vec<String>,
    copies: Vec<(String, String)>,
    worker_code: Option<i32>,
    cleared_preferred: usize,
    cleared_opened: usize,
    unloaded: Vec<String>,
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
        }
    }
}

impl migrator::Env for ProbeEnv {
    fn file_exists(&mut self, path: &str) -> bool {
        self.existing.iter().any(|p| p == path)
    }
    fn read_file(&mut self, _path: &str) -> std::io::Result<Vec<u8>> {
        Ok(HISTORY_XML.to_vec())
    }
    fn log(&mut self, message: &str) {
        self.logs.push(message.to_string());
    }
    fn spawn_worker(&mut self, _invocation: &migrator::WorkerInvocation) -> Option<i32> {
        self.worker_code
    }
    fn copy_favourites_file(&mut self, from: &str, to: &str) -> std::io::Result<()> {
        self.copies.push((from.to_string(), to.to_string()));
        Ok(())
    }
    fn sleep(&mut self, _secs: u64) {}
    fn terminate_hosts(&mut self) {}
    fn asset_library_manager_init(&mut self) -> bool {
        true
    }
    fn stat_ok(&mut self, path: &str) -> bool {
        self.stat_ok.iter().any(|p| p == path)
    }
    fn open_for_writing(&mut self, path: &str) -> bool {
        self.writable.iter().any(|p| p == path)
    }
    fn unload_library(&mut self, path: &str) {
        self.unloaded.push(path.to_string());
    }
    fn clear_preferred_textures(&mut self) {
        self.cleared_preferred += 1;
    }
    fn clear_opened_export_library(&mut self) {
        self.cleared_opened += 1;
    }
    fn creatable(&mut self, _folder: &str) -> bool {
        false
    }
    fn platform_action(&mut self, _action: migrator::PlatformAction) -> std::io::Result<()> {
        Ok(())
    }
}

fn probe_paths() -> migrator::MigratorPaths<'static> {
    migrator::MigratorPaths {
        base: "/base",
        exe_dir: "/exe",
        history_path: "/addin/MaterialLibraryHistory.xml",
    }
}

/// U-MIG-1: the fallback loop bound global `DAT_14005c000` has no write site in the decoded
/// functions; the bound is presumed to equal the number of compiled-in fallback ids (21).
/// `FUN_140001010` assigns 21 identifiers (`15050701` + 20 forty-hex hashes); the feature map
/// §9.4 says 20 — the discrepancy is pinned here.
#[test]
#[ignore = "needs differential confirmation"]
fn fallback_loop_bound_assumed_to_equal_the_id_count() {
    let ids = migrator::default_fallback_ids();
    assert_eq!(ids.len(), 21, "FUN_140001010 assigns 21 ids");
    assert_eq!(migrator::FALLBACK_ID_COUNT, 21);
    assert_eq!(migrator::FALLBACK_FIRST_ID, "15050701");
    // The presumption: the loop bound equals the id count. A differential run that finds
    // the write site of `DAT_14005c000` confirms or refutes it.
    assert_eq!(ids.len(), migrator::FALLBACK_ID_COUNT);
}

/// U-MIG-4 (texture-folder semantics): the decoded order of `FUN_140009670` holds — working
/// folder stat required; preferred Mats optional (clears the preferred global on a miss and
/// continues); fallback Mats required; both exported files stat; both open, and a
/// second-open failure unloads the first and clears the opened-library global.
#[test]
#[ignore = "needs differential confirmation"]
fn texture_probe_decoded_order_holds() {
    let preferred = format!("/base\\5.0.0/{}", migrator::files::TEXTURE_PREFERRED);
    let fallback = format!("/base\\5.0.0/{}", migrator::files::TEXTURE_FALLBACK);
    let physical = format!("/base\\5.0.0\\{}", migrator::files::EXPORT_PHYSICAL);
    let base = format!("/base\\5.0.0\\{}", migrator::files::EXPORT_BASE);

    // Working folder missing → fail immediately, nothing cleared.
    let mut env = ProbeEnv::new();
    assert!(!migrator::texture_probe("/base\\5.0.0", &mut env));
    assert_eq!(env.cleared_preferred, 0);

    // Preferred missing, fallback missing → preferred cleared once, then fail.
    let mut env = ProbeEnv::new();
    env.stat_ok.push("/base\\5.0.0".into());
    assert!(!migrator::texture_probe("/base\\5.0.0", &mut env));
    assert_eq!(env.cleared_preferred, 1);

    // Full success: everything present, including the preferred texture folder.
    let mut env = ProbeEnv::new();
    env.stat_ok.push("/base\\5.0.0".into());
    env.stat_ok.push(preferred.clone());
    env.stat_ok.push(fallback.clone());
    env.stat_ok.push(physical.clone());
    env.stat_ok.push(base.clone());
    env.writable.push(physical.clone());
    env.writable.push(base.clone());
    assert!(migrator::texture_probe("/base\\5.0.0", &mut env));
    assert_eq!(env.cleared_preferred, 0, "preferred present, not cleared");

    // Preferred present, fallback missing → required, fail.
    let mut env = ProbeEnv::new();
    env.stat_ok.push("/base\\5.0.0".into());
    env.stat_ok.push(preferred.clone());
    assert!(!migrator::texture_probe("/base\\5.0.0", &mut env));
    assert_eq!(env.cleared_preferred, 0);

    // Second open fails → unload the first, clear the opened-library global, fail.
    let mut env = ProbeEnv::new();
    env.stat_ok.push("/base\\5.0.0".into());
    env.stat_ok.push(fallback.clone());
    env.stat_ok.push(physical.clone());
    env.stat_ok.push(base.clone());
    env.writable.push(physical.clone());
    assert!(!migrator::texture_probe("/base\\5.0.0", &mut env));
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
    // search walks the compiled-in ids, so the source lives under the first of them.
    let mut env = ProbeEnv::new();
    env.existing
        .push("/base\\15050701\\Favorites.adsklib".into());
    assert_eq!(
        migrator::resolve_favourites(
            "/base",
            "5.0.0",
            None,
            &migrator::default_fallback_ids(),
            &mut env
        ),
        migrator::FavouritesResult::Copied("/base\\15050701\\Favorites.adsklib".into())
    );
    assert_eq!(
        env.logs,
        vec![
            "Favorites Library: Copy from  /base\\15050701\\Favorites.adsklibto/base\\5.0.0\\Favorites.adsklib"
                .to_string()
        ]
    );
}

/// U-AL-14 (migrator side): the worker's exit code never changes the migrator's own exit
/// code. `migratelib` exits 0 whenever the history was read, whatever `cmenginebuilder.exe`
/// returned.
#[test]
#[ignore = "needs differential confirmation"]
fn worker_exit_code_never_changes_migrator_exit() {
    let mut env = ProbeEnv::new();
    env.existing.push("/base\\16021701\\adexmtsv.cfg".into());
    env.existing
        .push("/base\\16021701\\Favorites.adsklib".into());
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

/// U-AL-8: the settled stored-choice mapping holds (codes 0..=7 in declaration order, 10 is
/// sweep, 11 is tartan); codes 8 and 9 exist among the twelve codes but their identifier
/// spellings are not recorded, so the function returns `None` for them.
#[test]
#[ignore = "needs differential confirmation"]
fn gradient_type_identifiers_codes_8_and_9_unrecorded() {
    let settled: &[(i64, &str)] = &[
        (0, "gradient_type_box"),
        (1, "gradient_type_4corner"),
        (2, "gradient_type_diagonal"),
        (3, "gradient_type_pong"),
        (4, "gradient_type_radial"),
        (5, "gradient_type_spiral"),
        (6, "gradient_type_sweep"),
        (7, "gradient_type_tartan"),
        (10, "gradient_type_sweep"),
        (11, "gradient_type_tartan"),
    ];
    for &(code, identifier) in settled {
        assert_eq!(
            schema::gradient_type_identifier(code),
            Some(identifier),
            "code {code}"
        );
    }
    assert_eq!(schema::gradient_type_identifier(8), None);
    assert_eq!(schema::gradient_type_identifier(9), None);
}

/// U-AL-12: the sidecar reader exposes `ID`, `UUID` and `Updated` only — a `Status`
/// attribute is silently ignored and no writer exists yet. Which process changes `Updated`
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
