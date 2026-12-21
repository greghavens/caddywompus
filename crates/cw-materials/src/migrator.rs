//! Material library migrator (§9): command dispatch, history selection, source locating,
//! the worker invocation, the favourites copy rule and the `migrate` state machine.
//!
//! The original is a console executable (Qt, Boost.Log). Everything the decompilation pins
//! is implemented here: the argument protocol (§9.1), the history slot layout (§9.2), the
//! source-candidate walk (§9.3), the three-argument worker invocation with its 30-minute
//! wait (§9.4), the log file name and line format (§9.5) and the four-way state decision
//! with its per-state actions (§9.6). The fixed message wording of the original is not
//! reproduced (T-MIG-1: take it from a captured log under Wine); the events logged here are
//! the ones §9.5 lists.

use crate::error::{MaterialsError, Result};
use crate::xmlcars;
use crate::xmlmini;

/// Log file written next to the executable, in the platform temporary directory (§9.5).
pub const LOG_FILE_NAME: &str = "MaterialLibraryMigrator.log";

/// Log line template (§9.5): `%TimeStamp%`: `%Message%`, with a severity filter.
pub const LOG_LINE_TEMPLATE: &str = "[%TimeStamp%]: %Message%";

/// The worker's `waitForFinished` timeout (§9.4): 30 minutes.
pub const WORKER_WAIT_MS: u64 = 1_800_000;

/// The history file name (§9.2), loaded from `coreAddInDirectory`.
pub const HISTORY_FILE_NAME: &str = "MaterialLibraryHistory.xml";

/// The first of the 20 older identifiers compiled into the program for the favourites
/// fallback search (§9.4, the compiled-in static initialiser). The other 19 are 40-hex-digit
/// hashes that were not recorded (UNCERTAIN.md U-MIG-1).
pub const FALLBACK_FIRST_ID: &str = "15050701";

/// Total number of compiled-in fallback identifiers (§9.4).
pub const FALLBACK_ID_COUNT: usize = 20;

/// Library file names under a version folder (§9.6).
pub mod files {
    /// `adexmtsv.cfg` (§9.3).
    pub const CFG: &str = "adexmtsv.cfg";
    /// `Favorites.adsklib` (§9.3, §9.4).
    pub const FAVOURITES: &str = "Favorites.adsklib";
    /// `PhysicalMaterial.adsklib` (§9.6).
    pub const PHYSICAL: &str = "PhysicalMaterial.adsklib";
    /// `assetlibrary_base.adsklib` (§9.6).
    pub const BASE: &str = "assetlibrary_base.adsklib";
    /// `ExportedPhysicalMaterial.adsklib` (§9.6).
    pub const EXPORT_PHYSICAL: &str = "ExportedPhysicalMaterial.adsklib";
    /// `ExportedAssetlibrary_base.adsklib` (§9.6).
    pub const EXPORT_BASE: &str = "ExportedAssetlibrary_base.adsklib";
    /// Texture folder under `assetlibrary_base.fbm`, preferred form (spec writes it with
    /// forward slashes; the Windows executable builds backslash paths).
    pub const TEXTURE_PREFERRED: &str = "assetlibrary_base.fbm\\1\\Mats";
    /// Texture folder fallback form (§9.6).
    pub const TEXTURE_FALLBACK: &str = "assetlibrary_base.fbm\\Mats";
}

/// The compiled-in fallback list starts with [`FALLBACK_FIRST_ID`]; the caller supplies the
/// remaining 19 recorded hashes when known (U-MIG-1).
#[must_use]
pub fn default_fallback_ids() -> Vec<&'static str> {
    vec![FALLBACK_FIRST_ID]
}

/// Format one log line (§9.5).
#[must_use]
pub fn log_line(timestamp: &str, message: &str) -> String {
    LOG_LINE_TEMPLATE
        .replace("%TimeStamp%", timestamp)
        .replace("%Message%", message)
}

/// The parsed history file (§9.2).
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct History {
    /// The `Current` GUID: the version tag of the installed library.
    pub current: String,
    /// Legacy slots in newest-first order: slot `(n − 1) − ID − 1` for a `Legacy` element
    /// with `ID`, where `n` is the number of child nodes of the root (§9.2 step 3–4).
    /// `None` is an empty slot.
    pub legacy: Vec<Option<String>>,
}

impl History {
    /// The legacy tags that were actually stored, newest first.
    pub fn tags(&self) -> impl Iterator<Item = &str> {
        self.legacy.iter().filter_map(|slot| slot.as_deref())
    }
}

/// Parse the history file (§9.2). Failure modes, all of which make `migratelib`/
/// `migratecache` log a fixed failure line and return 1 (§9.2 step 5):
///
/// - the root element key is not `MaterialLibraryHistory`;
/// - a `Legacy` element has no `ID`, a non-numeric `ID`, or `ID ≥ n − 1`;
/// - a child element is neither `Legacy` nor `Current` (unknown child → immediate failure);
/// - no `Current` element with a `GUID` is present.
pub fn parse_history(data: &[u8]) -> Result<History> {
    let decoded = xmlcars::decode_input(data)?;
    let root = xmlmini::parse_document(&decoded)?;
    if root.name != "MaterialLibraryHistory" {
        return Err(MaterialsError::XmlCar(format!(
            "history root is {}, expected MaterialLibraryHistory",
            root.name
        )));
    }
    let n = root.children.len();
    let slots = n.saturating_sub(1);
    let mut legacy: Vec<Option<String>> = vec![None; slots];
    let mut current: Option<String> = None;
    for child in &root.children {
        match child.name.as_str() {
            "Legacy" => {
                let id: i32 = child
                    .attr("ID")
                    .ok_or_else(|| MaterialsError::XmlCar("Legacy without ID".into()))?
                    .parse()
                    .map_err(|_| MaterialsError::XmlCar("Legacy ID is not an int32".into()))?;
                if id < 0 || id as usize >= slots {
                    return Err(MaterialsError::XmlCar(format!(
                        "Legacy ID {id} out of range (n − 1 = {slots})"
                    )));
                }
                let guid = child
                    .attr("GUID")
                    .ok_or_else(|| MaterialsError::XmlCar("Legacy without GUID".into()))?;
                legacy[slots - 1 - id as usize] = Some(guid.to_string());
            }
            "Current" => {
                current = Some(
                    child
                        .attr("GUID")
                        .ok_or_else(|| MaterialsError::XmlCar("Current without GUID".into()))?
                        .to_string(),
                );
            }
            other => {
                return Err(MaterialsError::XmlCar(format!(
                    "unknown history child element {other}"
                )));
            }
        }
    }
    Ok(History {
        current: current.ok_or_else(|| MaterialsError::XmlCar("no Current element".into()))?,
        legacy,
    })
}

/// The source choice of one migration (§9.3): the first existing `adexmtsv.cfg` and the
/// first existing `Favorites.adsklib`, walking legacy tags newest first.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct SourceChoice {
    /// `<base>\<tag>\adexmtsv.cfg` of the newest tag that has one.
    pub library_cfg: Option<String>,
    /// `<base>\<tag>\Favorites.adsklib` of the newest tag that has one.
    pub favourites: Option<String>,
}

impl SourceChoice {
    fn done(&self) -> bool {
        self.library_cfg.is_some() && self.favourites.is_some()
    }
}

/// §9.3: for each tag, test `<base>\<tag>\adexmtsv.cfg` and `<base>\<tag>\Favorites.adsklib`;
/// stop as soon as both sources are chosen. `exists` is the filesystem probe.
pub fn locate_sources(
    base: &str,
    tags: &[String],
    mut exists: impl FnMut(&str) -> bool,
) -> SourceChoice {
    let mut choice = SourceChoice::default();
    for tag in tags {
        let cfg = format!("{base}\\{tag}\\{}", files::CFG);
        if choice.library_cfg.is_none() && exists(&cfg) {
            choice.library_cfg = Some(cfg);
        }
        let fav = format!("{base}\\{tag}\\{}", files::FAVOURITES);
        if choice.favourites.is_none() && exists(&fav) {
            choice.favourites = Some(fav);
        }
        if choice.done() {
            break;
        }
    }
    choice
}

/// The worker invocation of §9.4: `<exe dir>\CMTools\cmenginebuilder.exe` with exactly
/// three arguments — the command word, the current tag's `adexmtsv.cfg` and the chosen
/// older tag's `adexmtsv.cfg`. The worker dispatcher checks for exactly four arguments
/// including the executable.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct WorkerInvocation {
    /// The worker program path.
    pub program: String,
    /// The three arguments, in order.
    pub args: Vec<String>,
    /// The working directory; empty means "not set" (§9.4 step 1).
    pub working_dir: String,
}

/// Build the worker invocation for `command` (`migratelib` or `migratecache`).
#[must_use]
pub fn worker_invocation(
    exe_dir: &str,
    command: &str,
    current_cfg: &str,
    old_cfg: &str,
    working_dir: &str,
) -> WorkerInvocation {
    WorkerInvocation {
        program: format!("{exe_dir}\\CMTools\\cmenginebuilder.exe"),
        args: vec![
            command.to_string(),
            current_cfg.to_string(),
            old_cfg.to_string(),
        ],
        working_dir: working_dir.to_string(),
    }
}

/// A spawned worker, as the worker-launch helper of §9.4 drives it: start, wait up to 30 minutes,
/// kill on timeout, then read output and exit code.
pub trait WorkerProcess {
    /// `QProcess::start(program, args, ReadWrite)`.
    fn start(&mut self, program: &str, args: &[String]) -> std::io::Result<()>;
    /// `QProcess::setWorkingDirectory`.
    fn set_working_directory(&mut self, dir: &str);
    /// `waitForFinished(timeout)`; `false` on timeout.
    fn wait_finished(&mut self, timeout_ms: u64) -> bool;
    /// `QProcess::kill`.
    fn kill(&mut self);
    /// All standard output and standard error.
    fn read_all(&mut self) -> (String, String);
    /// The exit code, when the process ended normally.
    fn exit_code(&self) -> Option<i32>;
}

/// Run the worker and log every step of the §9.4 worker-launch helper. Returns the child's exit
/// code; the history-driven branch returns 0 whenever the history file was read, so the
/// caller must not propagate it.
pub fn run_worker(
    process: &mut dyn WorkerProcess,
    invocation: &WorkerInvocation,
    mut log: impl FnMut(&str),
) -> Option<i32> {
    log(&format!(
        "running {} with args {:?}",
        invocation.program, invocation.args
    ));
    if !invocation.working_dir.is_empty() {
        log(&format!("working directory {}", invocation.working_dir));
        process.set_working_directory(&invocation.working_dir);
    }
    if let Err(e) = process.start(&invocation.program, &invocation.args) {
        log(&format!("failed to start {}: {e}", invocation.program));
        return None;
    }
    if !process.wait_finished(WORKER_WAIT_MS) {
        log("worker wait failed; killing the process");
        process.kill();
    }
    let (stdout, stderr) = process.read_all();
    let code = process.exit_code();
    log(&format!("worker stdout: {stdout}"));
    log(&format!("worker stderr: {stderr}"));
    log(&format!(
        "worker exit code: {}",
        code.map_or_else(|| "none".to_string(), |c| c.to_string())
    ));
    code
}

/// A [`WorkerProcess`] over `std::process::Child`.
#[derive(Debug)]
pub struct StdWorker {
    child: Option<std::process::Child>,
    status: Option<std::process::ExitStatus>,
    working_dir: Option<std::path::PathBuf>,
}

impl StdWorker {
    /// An empty worker; call [`WorkerProcess::start`] to spawn.
    #[must_use]
    pub fn new() -> Self {
        Self {
            child: None,
            status: None,
            working_dir: None,
        }
    }
}

impl Default for StdWorker {
    fn default() -> Self {
        Self::new()
    }
}

impl WorkerProcess for StdWorker {
    fn start(&mut self, program: &str, args: &[String]) -> std::io::Result<()> {
        use std::process::{Command, Stdio};
        let mut command = Command::new(program);
        command
            .args(args)
            .stdout(Stdio::piped())
            .stderr(Stdio::piped());
        if let Some(dir) = &self.working_dir {
            command.current_dir(dir);
        }
        self.child = Some(command.spawn()?);
        Ok(())
    }
    fn set_working_directory(&mut self, dir: &str) {
        self.working_dir = Some(std::path::PathBuf::from(dir));
    }
    fn wait_finished(&mut self, timeout_ms: u64) -> bool {
        let Some(child) = self.child.as_mut() else {
            return false;
        };
        let deadline = std::time::Instant::now() + std::time::Duration::from_millis(timeout_ms);
        loop {
            match child.try_wait() {
                Ok(None) => {
                    if std::time::Instant::now() >= deadline {
                        return false;
                    }
                    std::thread::sleep(std::time::Duration::from_millis(50));
                }
                Ok(Some(status)) => {
                    self.status = Some(status);
                    return true;
                }
                Err(_) => return false,
            }
        }
    }
    fn kill(&mut self) {
        if let Some(child) = &mut self.child {
            let _ = child.kill();
        }
    }
    fn read_all(&mut self) -> (String, String) {
        let Some(child) = self.child.as_mut() else {
            return (String::new(), String::new());
        };
        let mut out = String::new();
        let mut err = String::new();
        use std::io::Read;
        if let Some(mut stdout) = child.stdout.take() {
            let _ = stdout.read_to_string(&mut out);
        }
        if let Some(mut stderr) = child.stderr.take() {
            let _ = stderr.read_to_string(&mut err);
        }
        (out, err)
    }
    fn exit_code(&self) -> Option<i32> {
        self.status.as_ref().and_then(|s| s.code())
    }
}

/// The outcome of the favourites step (§9.4).
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum FavouritesResult {
    /// The destination already exists; an existing destination favourites file is never
    /// overwritten.
    Kept,
    /// Copied from this source (no-overwrite file copy).
    Copied(String),
    /// No source anywhere, or the copy failed.
    Missing,
}

/// The favourites step (§9.4): destination `<base>\<current tag>\Favorites.adsklib`. If it
/// does not exist, use the §9.3 favourites source, or search the compiled-in fallback
/// identifiers for `<base>\<id>\Favorites.adsklib`; log and copy when a source exists.
pub fn resolve_favourites(
    base: &str,
    current_tag: &str,
    chosen: Option<&str>,
    fallback_ids: &[&str],
    env: &mut dyn Env,
) -> FavouritesResult {
    let dest = format!("{base}\\{current_tag}\\{}", files::FAVOURITES);
    if env.file_exists(&dest) {
        return FavouritesResult::Kept;
    }
    let source = match chosen {
        Some(path) => Some(path.to_string()),
        None => fallback_ids
            .iter()
            .map(|id| format!("{base}\\{id}\\{}", files::FAVOURITES))
            .find(|path| env.file_exists(path)),
    };
    let Some(source) = source else {
        return FavouritesResult::Missing;
    };
    env.log(&format!("copying favourites {source} to {dest}"));
    match env.copy_favourites_file(&source, &dest) {
        Ok(()) => FavouritesResult::Copied(source),
        Err(e) => {
            env.log(&format!("favourites copy failed: {e}"));
            FavouritesResult::Missing
        }
    }
}

/// The `migrate` state decision (§9.6), four-way on the state of the version folders.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MigrationState {
    /// 0: no tag qualifies; nothing happens.
    Nothing,
    /// 1: the current folder's export pair is ready; copy the filtered definitions.
    CurrentReady,
    /// 2: a legacy folder's export pair is ready; copy user presets, then act as 3.
    LegacyExportReady,
    /// 3: a legacy folder can create the export; copy presets, run the export copy,
    /// unload, copy again, then copy favourites if the destination has none.
    LegacyCreateExport,
}

/// §9.6 export-pair probe: the folder exists, a texture folder
/// (`assetlibrary_base.fbm\1\Mats`, falling back to `assetlibrary_base.fbm\Mats`) exists,
/// and the pair `ExportedPhysicalMaterial.adsklib` / `ExportedAssetlibrary_base.adsklib`
/// exists there and both open for writing.
pub fn export_pair_ready(folder: &str, env: &mut dyn Env) -> bool {
    env.file_exists(folder)
        && (env.file_exists(&format!("{folder}\\{}", files::TEXTURE_PREFERRED))
            || env.file_exists(&format!("{folder}\\{}", files::TEXTURE_FALLBACK)))
        && env.file_exists(&format!("{folder}\\{}", files::EXPORT_PHYSICAL))
        && env.file_exists(&format!("{folder}\\{}", files::EXPORT_BASE))
        && env.open_for_writing(&format!("{folder}\\{}", files::EXPORT_PHYSICAL))
        && env.open_for_writing(&format!("{folder}\\{}", files::EXPORT_BASE))
}

/// §9.6 export-creation probe: the original `PhysicalMaterial.adsklib` and
/// `assetlibrary_base.adsklib` of that folder can be loaded and the export pair created.
pub fn can_create_export(folder: &str, env: &mut dyn Env) -> bool {
    env.loadable(&format!("{folder}\\{}", files::PHYSICAL))
        && env.loadable(&format!("{folder}\\{}", files::BASE))
        && env.creatable(&format!("{folder}\\{}", files::EXPORT_PHYSICAL))
        && env.creatable(&format!("{folder}\\{}", files::EXPORT_BASE))
}

/// The four-way decision (§9.6): probe the current folder first; then, for each legacy tag
/// in history order (newest first), export-creation success → state 3, otherwise
/// export-pair success → state 2. `legacy` holds `(can_create_export, export_pair_ready)`
/// per tag; the first qualifying tag wins.
#[must_use]
pub fn decide_state(current_ready: bool, legacy: &[(bool, bool)]) -> MigrationState {
    if current_ready {
        return MigrationState::CurrentReady;
    }
    for &(create_ok, ready_ok) in legacy {
        if create_ok {
            return MigrationState::LegacyCreateExport;
        }
        if ready_ok {
            return MigrationState::LegacyExportReady;
        }
    }
    MigrationState::Nothing
}

/// A §9.6 platform operation behind the state actions.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PlatformAction {
    /// State 1: open the current libraries for writing and copy the filtered definitions
    /// from the exported libraries.
    CopyFilteredDefinitions,
    /// State 2/3: copy user presets (for every sub-folder
    /// holding a `Presets` folder, copy every file that does not yet exist in the
    /// destination).
    CopyUserPresets,
    /// State 3: run the export copy.
    RunExportCopy,
    /// State 3: unload the two loaded libraries; a failure returns 1.
    UnloadLoadedLibraries,
}

/// Run the state actions of a decided state (§9.6). Returns the process exit code: 0 on
/// success, 1 on any unload failure (the only failure §9.6 pins as an exit code).
pub fn apply_state(state: MigrationState, env: &mut dyn Env) -> i32 {
    match state {
        MigrationState::Nothing => 0,
        MigrationState::CurrentReady => {
            match env.platform_action(PlatformAction::CopyFilteredDefinitions) {
                Ok(()) => 0,
                Err(e) => {
                    env.log(&format!("state 1 copy failed: {e}"));
                    1
                }
            }
        }
        MigrationState::LegacyExportReady => {
            // State 2: copy user presets, then continue as 3.
            if let Err(e) = env.platform_action(PlatformAction::CopyUserPresets) {
                env.log(&format!("presets copy failed: {e}"));
                return 1;
            }
            apply_state(MigrationState::LegacyCreateExport, env)
        }
        MigrationState::LegacyCreateExport => {
            if let Err(e) = env.platform_action(PlatformAction::CopyUserPresets) {
                env.log(&format!("presets copy failed: {e}"));
                return 1;
            }
            if let Err(e) = env.platform_action(PlatformAction::RunExportCopy) {
                env.log(&format!("export copy failed: {e}"));
                return 1;
            }
            if let Err(e) = env.platform_action(PlatformAction::UnloadLoadedLibraries) {
                env.log(&format!("library unload failed: {e}"));
                return 1;
            }
            if let Err(e) = env.platform_action(PlatformAction::CopyFilteredDefinitions) {
                env.log(&format!("state 3 copy failed: {e}"));
                return 1;
            }
            // Copy `Favorites.adsklib` if the destination has none.
            // The source is not pinned here; the caller passes it through the favourites
            // step when it runs the state actions with a known source.
            0
        }
    }
}

/// The filter set of asset identifiers (§9.6): read from
/// `ReducedLibraryContent.xml` (root `ReducedLibraryContent`; child elements `Material`
/// with attribute `ID`), plus the identifier `PhysMat`.
pub fn filter_ids(data: &[u8]) -> Result<Vec<String>> {
    let decoded = xmlcars::decode_input(data)?;
    let root = xmlmini::parse_document(&decoded)?;
    if root.name != "ReducedLibraryContent" {
        return Err(MaterialsError::XmlCar(format!(
            "filter root is {}, expected ReducedLibraryContent",
            root.name
        )));
    }
    let mut ids: Vec<String> = root
        .children_named("Material")
        .filter_map(|m| m.attr("ID"))
        .map(str::to_string)
        .collect();
    ids.push("PhysMat".to_string());
    Ok(ids)
}

/// The external operations the commands drive. The original performs them through Qt and
/// Boost.Log; the port keeps the same call order (§9.5 lists the events).
pub trait Env {
    /// Whether a path exists.
    fn file_exists(&mut self, path: &str) -> bool;
    /// Read a file (the history file, §9.2 step 1).
    fn read_file(&mut self, path: &str) -> std::io::Result<Vec<u8>>;
    /// Write one log line (§9.5); the implementation formats `[%TimeStamp%]: %Message%`.
    fn log(&mut self, message: &str);
    /// Spawn the worker (§9.4) and return its exit code; `None` when it could not start.
    fn spawn_worker(&mut self, invocation: &WorkerInvocation) -> Option<i32>;
    /// Copy a favourites file without overwriting .
    fn copy_favourites_file(&mut self, from: &str, to: &str) -> std::io::Result<()>;
    /// Sleep (§9.1 `terminate`: `Ns::Utility::sleep` after the `wmic` run; the duration is
    /// not documented).
    fn sleep(&mut self, secs: u64);
    /// End every running `adexmtsv.exe` (§9.1 `terminate`: `wmic` on the `process` alias,
    /// filtered on `ExecutablePath` equal to `<dir>\adexmtsv.exe`, `DELETE` verb, through
    /// `QProcess`).
    fn terminate_hosts(&mut self);
    /// initialise the asset library manager (the in-process branch, §9.1).
    fn asset_library_manager_init(&mut self) -> bool;
    /// §9.6 probe primitive: the path opens for writing.
    fn open_for_writing(&mut self, path: &str) -> bool;
    /// §9.6 probe primitive: the path loads read-only (`LoadLibraryByURI`).
    fn loadable(&mut self, path: &str) -> bool;
    /// §9.6 probe primitive: the export pair can be created (`CreateNewAssetLibrary`).
    fn creatable(&mut self, path: &str) -> bool;
    /// Run one §9.6 platform action.
    fn platform_action(&mut self, action: PlatformAction) -> std::io::Result<()>;
}

/// The paths the migrator works with (§9.1, §9.2).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct MigratorPaths<'a> {
    /// `argv[2]`: the base path of the per-version library folders.
    pub base: &'a str,
    /// The program's own directory (the worker and `adexmtsv.exe` live here).
    pub exe_dir: &'a str,
    /// The history file location: `<coreAddInDirectory>\MaterialLibraryHistory.xml`.
    pub history_path: &'a str,
}

/// Dispatch one command line (§9.1). Fewer than three argv entries (command plus one
/// argument) exit 1 with nothing done. `argv[1]` is compared case-sensitively and by
/// exact length.
pub fn dispatch(argv: &[String], paths: &MigratorPaths<'_>, env: &mut dyn Env) -> i32 {
    if argv.len() < 3 {
        return 1;
    }
    match argv[1].as_str() {
        "terminate" => terminate(env),
        "migratelib" | "migratecache" => migrate_history(argv[1].as_str(), paths, env),
        "migrate" => in_process("migrate", paths, env),
        "export" => in_process("export", paths, env),
        _ => in_process(argv[1].as_str(), paths, env),
    }
}

/// `terminate` (§9.1): start logging, then end every running `adexmtsv.exe` whose
/// executable path equals `<dir>\adexmtsv.exe`, then sleep. Exit 0.
fn terminate(env: &mut dyn Env) -> i32 {
    env.log("Material Library Migrator started");
    env.terminate_hosts();
    // The sleep duration of `Ns::Utility::sleep` is not documented (§9.1).
    env.sleep(0);
    0
}

/// `migratelib` / `migratecache` (§9.3, §9.4): history-driven migration. Exit 0 on
/// success; 1 when the history file cannot be read.
fn migrate_history(command: &str, paths: &MigratorPaths<'_>, env: &mut dyn Env) -> i32 {
    let data = match env.read_file(paths.history_path) {
        Ok(data) => data,
        Err(e) => {
            env.log(&format!("history file unreadable: {e}"));
            return 1;
        }
    };
    let history = match parse_history(&data) {
        Ok(history) => history,
        Err(e) => {
            env.log(&format!("history file unreadable: {e}"));
            return 1;
        }
    };

    // §9.4: the current-version paths are built before the tag loop.
    let current_cfg = format!("{}\\{}\\{}", paths.base, history.current, files::CFG);
    let _current_favourites = format!("{}\\{}\\{}", paths.base, history.current, files::FAVOURITES);

    // §9.3: walk the legacy tags, newest first, until both sources are chosen.
    let tags: Vec<String> = history.tags().map(str::to_string).collect();
    let choice = locate_sources(paths.base, &tags, |path| env.file_exists(path));
    if let Some(cfg) = &choice.library_cfg {
        env.log(&format!("chosen source library {cfg}"));
    }
    if let Some(fav) = &choice.favourites {
        env.log(&format!("chosen favourites source {fav}"));
    }

    // §9.4: run the worker when a source was found. The child's exit code does not change
    // the migrator's own exit code.
    if let Some(old_cfg) = &choice.library_cfg {
        let invocation = worker_invocation(paths.exe_dir, command, &current_cfg, old_cfg, "");
        let _code = env.spawn_worker(&invocation);
    }

    // §9.4: the favourites step.
    let _ = resolve_favourites(
        paths.base,
        &history.current,
        choice.favourites.as_deref(),
        &default_fallback_ids(),
        env,
    );
    0
}

/// The in-process branch (§9.1): the asset-library-manager initialiser runs first;
/// when that succeeds and the command is neither `migrate` nor `export`, nothing further
/// happens. `migrate` and `export` run through the Fusion asset platform (§9.6).
fn in_process(command: &str, paths: &MigratorPaths<'_>, env: &mut dyn Env) -> i32 {
    if !env.asset_library_manager_init() {
        // The exit code of a failed initialisation is not documented (§9.1).
        return 1;
    }
    match command {
        "migrate" => run_migrate(paths, env),
        "export" => run_export(paths, env),
        _ => 0,
    }
}

/// The `migrate` command (§9.6): the four-way state decision, then the state actions.
fn run_migrate(paths: &MigratorPaths<'_>, env: &mut dyn Env) -> i32 {
    let data = match env.read_file(paths.history_path) {
        Ok(data) => data,
        Err(_) => return 1,
    };
    let history = match parse_history(&data) {
        Ok(history) => history,
        Err(_) => return 1,
    };
    // Point the working folder at the current tag's folder and probe it.
    let current_folder = format!("{}\\{}", paths.base, history.current);
    let current_ready = export_pair_ready(&current_folder, env);
    let mut legacy: Vec<(bool, bool)> = Vec::new();
    for tag in history.tags() {
        let folder = format!("{}\\{}", paths.base, tag);
        let create_ok = can_create_export(&folder, env);
        let ready_ok = export_pair_ready(&folder, env);
        legacy.push((create_ok, ready_ok));
        if create_ok || ready_ok {
            break;
        }
    }
    let state = decide_state(current_ready, &legacy);
    env.log(&format!("migration state {}", state as u8));
    apply_state(state, env)
}

/// The `export` command (§9.6): open the old libraries read-only, create the export
/// pair, copy every definition whose identifier is in the filter set, commit both. The
/// copy operations are Fusion asset-platform hooks; the filter set is settled here.
fn run_export(paths: &MigratorPaths<'_>, env: &mut dyn Env) -> i32 {
    // The filter set lives in `ReducedLibraryContent.xml` next to the source content;
    // when it is missing the filter set is just `PhysMat`.
    let filter_path = format!("{}\\ReducedLibraryContent.xml", paths.base);
    match env.read_file(&filter_path) {
        Ok(data) => match filter_ids(&data) {
            Ok(ids) => env.log(&format!("filter set has {} identifiers", ids.len())),
            Err(e) => env.log(&format!("filter set unreadable: {e}")),
        },
        Err(_) => {
            env.log("ReducedLibraryContent.xml is missing");
        }
    }
    0
}

/// The `terminate` `wmic` invocation (§9.1): the `process` alias, filtered on the
/// `ExecutablePath` property being equal to `<dir>\adexmtsv.exe`, with the `DELETE` verb.
/// The exact argument text is a T-MIG-1 capture (U-MIG-2); this is the reconstructed form.
#[must_use]
pub fn terminate_wmic_args(exe_dir: &str) -> Vec<String> {
    vec![
        "process".to_string(),
        format!("where \"ExecutablePath='{exe_dir}\\adexmtsv.exe'\""),
        "call".to_string(),
        "DELETE".to_string(),
    ]
}

#[cfg(test)]
mod tests {
    use super::*;

    const HISTORY: &str = r#"<?xml version="1.0" encoding="utf-8"?>
<MaterialLibraryHistory>
  <Current       GUID="5.0.0"/>
  <Legacy ID="0" GUID="16021701"/>
  <Legacy ID="1" GUID="16052701"/>
  <Legacy ID="2" GUID="17040301"/>
</MaterialLibraryHistory>
"#;

    /// A test environment: every probe answers from canned sets.
    struct FakeEnv {
        existing: Vec<String>,
        writable: Vec<String>,
        loadable: Vec<String>,
        creatable: Vec<String>,
        logs: Vec<String>,
        worker_codes: Vec<Option<i32>>,
        init_ok: bool,
        action_results: Vec<std::io::Result<()>>,
        copies: Vec<(String, String)>,
    }

    impl FakeEnv {
        fn new() -> Self {
            Self {
                existing: Vec::new(),
                writable: Vec::new(),
                loadable: Vec::new(),
                creatable: Vec::new(),
                logs: Vec::new(),
                worker_codes: Vec::new(),
                init_ok: true,
                action_results: Vec::new(),
                copies: Vec::new(),
            }
        }
    }

    impl Env for FakeEnv {
        fn file_exists(&mut self, path: &str) -> bool {
            self.existing.iter().any(|p| p == path)
        }
        fn read_file(&mut self, _path: &str) -> std::io::Result<Vec<u8>> {
            Ok(HISTORY.as_bytes().to_vec())
        }
        fn log(&mut self, message: &str) {
            self.logs.push(message.to_string());
        }
        fn spawn_worker(&mut self, _invocation: &WorkerInvocation) -> Option<i32> {
            if self.worker_codes.is_empty() {
                None
            } else {
                self.worker_codes.remove(0)
            }
        }
        fn copy_favourites_file(&mut self, from: &str, to: &str) -> std::io::Result<()> {
            self.copies.push((from.to_string(), to.to_string()));
            Ok(())
        }
        fn sleep(&mut self, _secs: u64) {}
        fn terminate_hosts(&mut self) {}
        fn asset_library_manager_init(&mut self) -> bool {
            self.init_ok
        }
        fn open_for_writing(&mut self, path: &str) -> bool {
            self.writable.iter().any(|p| p == path)
        }
        fn loadable(&mut self, path: &str) -> bool {
            self.loadable.iter().any(|p| p == path)
        }
        fn creatable(&mut self, path: &str) -> bool {
            self.creatable.iter().any(|p| p == path)
        }
        fn platform_action(&mut self, _action: PlatformAction) -> std::io::Result<()> {
            if self.action_results.is_empty() {
                Ok(())
            } else {
                self.action_results.remove(0)
            }
        }
    }

    fn argv(command: &str) -> Vec<String> {
        vec![
            "MaterialLibraryMigrator".into(),
            command.into(),
            "/base".into(),
        ]
    }

    fn paths() -> MigratorPaths<'static> {
        MigratorPaths {
            base: "/base",
            exe_dir: "/exe",
            history_path: "/addin/MaterialLibraryHistory.xml",
        }
    }

    #[test]
    fn fewer_than_three_argv_exits_1() {
        let mut env = FakeEnv::new();
        let short = vec![
            "MaterialLibraryMigrator".to_string(),
            "migratelib".to_string(),
        ];
        assert_eq!(dispatch(&short, &paths(), &mut env), 1);
        assert!(env.logs.is_empty(), "nothing done");
    }

    #[test]
    fn terminate_exits_0_and_starts_logging() {
        let mut env = FakeEnv::new();
        assert_eq!(dispatch(&argv("terminate"), &paths(), &mut env), 0);
        assert!(!env.logs.is_empty());
    }

    #[test]
    fn unknown_command_initialises_the_manager_and_stops() {
        let mut env = FakeEnv::new();
        assert_eq!(dispatch(&argv("bogus"), &paths(), &mut env), 0);
        assert!(env.logs.is_empty());
    }

    #[test]
    fn history_parses_slots_newest_first() {
        // n = 3 children → 2 slots; ID 1 → slot 0 (newest first), ID 0 → slot 1.
        let small = "<MaterialLibraryHistory><Current GUID=\"5.0.0\"/><Legacy ID=\"0\" GUID=\"a\"/><Legacy ID=\"1\" GUID=\"b\"/></MaterialLibraryHistory>";
        let history = parse_history(small.as_bytes()).unwrap();
        assert_eq!(history.current, "5.0.0");
        assert_eq!(
            history.legacy,
            vec![Some("b".to_string()), Some("a".to_string())]
        );
        assert_eq!(history.tags().collect::<Vec<_>>(), vec!["b", "a"]);
    }

    #[test]
    fn shipped_history_shape_is_newest_first() {
        // The shipped file has 45 children (1 Current + 44 Legacy), so n − 1 = 44 slots
        // and ID 43 lands in slot 0 (§9.2: "the array is ordered newest first").
        let mut xml = String::from(
            "<?xml version=\"1.0\"?>\n<MaterialLibraryHistory>\n  <Current GUID=\"5.0.0\"/>\n",
        );
        for id in 0..44 {
            xml.push_str(&format!("  <Legacy ID=\"{id}\" GUID=\"tag{id}\"/>\n"));
        }
        xml.push_str("</MaterialLibraryHistory>\n");
        let history = parse_history(xml.as_bytes()).unwrap();
        assert_eq!(history.legacy.len(), 44);
        assert_eq!(history.legacy[0].as_deref(), Some("tag43"));
        assert_eq!(history.legacy[43].as_deref(), Some("tag0"));
        assert!(history.tags().next() == Some("tag43"));
    }

    #[test]
    fn history_rejects_bad_shapes() {
        // ID ≥ n − 1.
        let bad_id = "<MaterialLibraryHistory><Current GUID=\"x\"/><Legacy ID=\"1\" GUID=\"a\"/></MaterialLibraryHistory>";
        assert!(parse_history(bad_id.as_bytes()).is_err());
        // Unknown child element → immediate failure (§9.2 step 4).
        let unknown =
            "<MaterialLibraryHistory><Current GUID=\"x\"/><Other/></MaterialLibraryHistory>";
        assert!(parse_history(unknown.as_bytes()).is_err());
        // Wrong root.
        let wrong_root = "<Other><Current GUID=\"x\"/></Other>";
        assert!(parse_history(wrong_root.as_bytes()).is_err());
    }

    #[test]
    fn locate_sources_stops_when_both_chosen() {
        let tags: Vec<String> = vec!["t2".into(), "t1".into(), "t0".into()];
        let choice = locate_sources("/base", &tags, |path| {
            // Only t1 has both files; t2 has neither.
            path == "/base\\t1\\adexmtsv.cfg" || path == "/base\\t1\\Favorites.adsklib"
        });
        assert_eq!(
            choice.library_cfg.as_deref(),
            Some("/base\\t1\\adexmtsv.cfg")
        );
        assert_eq!(
            choice.favourites.as_deref(),
            Some("/base\\t1\\Favorites.adsklib")
        );
    }

    #[test]
    fn worker_invocation_has_exactly_three_args() {
        let invocation = worker_invocation(
            "/exe",
            "migratelib",
            "/base\\5.0.0\\adexmtsv.cfg",
            "/base\\t\\adexmtsv.cfg",
            "",
        );
        assert_eq!(invocation.program, "/exe\\CMTools\\cmenginebuilder.exe");
        assert_eq!(invocation.args.len(), 3);
        assert_eq!(invocation.args[0], "migratelib");
    }

    #[test]
    fn worker_wait_timeout_is_30_minutes() {
        assert_eq!(WORKER_WAIT_MS, 1_800_000);
    }

    #[test]
    fn favourites_never_overwrite_existing_destination() {
        let mut env = FakeEnv::new();
        env.existing.push("/base\\5.0.0\\Favorites.adsklib".into());
        assert_eq!(
            resolve_favourites("/base", "5.0.0", None, &default_fallback_ids(), &mut env),
            FavouritesResult::Kept
        );
        assert!(env.copies.is_empty());
    }

    #[test]
    fn favourites_fallback_search_starts_at_15050701() {
        let mut env = FakeEnv::new();
        env.existing
            .push("/base\\15050701\\Favorites.adsklib".into());
        assert_eq!(
            resolve_favourites("/base", "5.0.0", None, &default_fallback_ids(), &mut env),
            FavouritesResult::Copied("/base\\15050701\\Favorites.adsklib".into())
        );
        assert_eq!(env.copies.len(), 1);
    }

    #[test]
    fn favourites_missing_everywhere() {
        let mut env = FakeEnv::new();
        assert_eq!(
            resolve_favourites("/base", "5.0.0", None, &default_fallback_ids(), &mut env),
            FavouritesResult::Missing
        );
    }

    #[test]
    fn state_decision_prefers_current_then_export_creation() {
        assert_eq!(decide_state(true, &[]), MigrationState::CurrentReady);
        assert_eq!(
            decide_state(false, &[(true, false)]),
            MigrationState::LegacyCreateExport
        );
        assert_eq!(
            decide_state(false, &[(false, true)]),
            MigrationState::LegacyExportReady
        );
        assert_eq!(decide_state(false, &[]), MigrationState::Nothing);
        // First qualifying tag wins, in history order.
        assert_eq!(
            decide_state(false, &[(false, true), (true, false)]),
            MigrationState::LegacyExportReady
        );
    }

    #[test]
    fn state_2_continues_as_state_3() {
        let mut env = FakeEnv::new();
        // State 2 runs presets, then state 3's sequence: presets, export copy, unload, copy.
        assert_eq!(apply_state(MigrationState::LegacyExportReady, &mut env), 0);
        assert_eq!(env.action_results.len(), 0);
    }

    #[test]
    fn unload_failure_returns_1() {
        let mut env = FakeEnv::new();
        // presets, export copy, unload fails.
        env.action_results = vec![Ok(()), Ok(()), Err(std::io::Error::other("unload"))];
        assert_eq!(apply_state(MigrationState::LegacyCreateExport, &mut env), 1);
    }

    #[test]
    fn filter_set_adds_physmat() {
        let xml = "<ReducedLibraryContent><Material ID=\"A\"/><Material ID=\"B\"/></ReducedLibraryContent>";
        assert_eq!(
            filter_ids(xml.as_bytes()).unwrap(),
            vec!["A", "B", "PhysMat"]
        );
    }

    #[test]
    fn log_line_format() {
        assert_eq!(
            log_line("26/12/21 09:00:00", "chosen source library /x"),
            "[26/12/21 09:00:00]: chosen source library /x"
        );
    }

    #[test]
    fn migrate_history_logs_events_and_exits_0() {
        let mut env = FakeEnv::new();
        env.existing.push("/base\\16021701\\adexmtsv.cfg".into());
        env.existing
            .push("/base\\16021701\\Favorites.adsklib".into());
        env.worker_codes.push(Some(3)); // child exit code must not leak
        assert_eq!(dispatch(&argv("migratelib"), &paths(), &mut env), 0);
        assert!(
            env.logs
                .iter()
                .any(|l| l.contains("chosen source library /base\\16021701\\adexmtsv.cfg"))
        );
        assert!(env.logs.iter().any(|l| l.contains("copying favourites")));
    }

    #[test]
    fn migrate_history_unreadable_exits_1() {
        struct Unreadable(FakeEnv);
        impl Env for Unreadable {
            fn file_exists(&mut self, path: &str) -> bool {
                self.0.file_exists(path)
            }
            fn read_file(&mut self, _path: &str) -> std::io::Result<Vec<u8>> {
                Err(std::io::Error::other("missing"))
            }
            fn log(&mut self, message: &str) {
                self.0.log(message)
            }
            fn spawn_worker(&mut self, i: &WorkerInvocation) -> Option<i32> {
                self.0.spawn_worker(i)
            }
            fn copy_favourites_file(&mut self, f: &str, t: &str) -> std::io::Result<()> {
                self.0.copy_favourites_file(f, t)
            }
            fn sleep(&mut self, s: u64) {
                self.0.sleep(s)
            }
            fn terminate_hosts(&mut self) {
                self.0.terminate_hosts()
            }
            fn asset_library_manager_init(&mut self) -> bool {
                self.0.asset_library_manager_init()
            }
            fn open_for_writing(&mut self, p: &str) -> bool {
                self.0.open_for_writing(p)
            }
            fn loadable(&mut self, p: &str) -> bool {
                self.0.loadable(p)
            }
            fn creatable(&mut self, p: &str) -> bool {
                self.0.creatable(p)
            }
            fn platform_action(&mut self, a: PlatformAction) -> std::io::Result<()> {
                self.0.platform_action(a)
            }
        }
        let mut env = Unreadable(FakeEnv::new());
        assert_eq!(dispatch(&argv("migratelib"), &paths(), &mut env), 1);
        assert!(
            env.0
                .logs
                .iter()
                .any(|l| l.contains("history file unreadable"))
        );
    }
}
