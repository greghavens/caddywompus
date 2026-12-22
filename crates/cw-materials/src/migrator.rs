//! Material library migrator (§9): command dispatch, history selection, source locating,
//! the worker invocation, the favourites copy rule and the `migrate` state machine.
//!
//! The original is a console executable (Qt, Boost.Log). Everything the binary decoding pins
//! is implemented here: the argument protocol (§9.1 — commands are matched case-sensitively
//! by exact length, e.g. `local_120 == 9 && memcmp(..., L"terminate", 9)`), the history slot
//! layout (§9.2), the source-candidate walk (§9.3), the three-argument worker invocation with
//! its 30-minute wait (§9.4), the log file name and line format (§9.5) and the four-way state
//! decision with its per-state actions (§9.6). Two log lines are reproduced verbatim from the
//! binary (`Faild : GetMaterialLibraryHistory()` and the favourites copy line); every other
//! log message is this port's own wording (T-MIG-1: capture the original's full wording from
//! a log under Wine).

use crate::error::{MaterialsError, Result};
use crate::xmlcars;
use crate::xmlmini;
use std::path::{Path, PathBuf};

/// Log file written in the platform temporary directory (§9.5:
/// `Ns::OS::platformGetTemporaryDirectory()`), **not** next to the executable.
pub const LOG_FILE_NAME: &str = "MaterialLibraryMigrator.log";

/// Log line template (§9.5): `%TimeStamp%`: `%Message%`, with a severity filter.
pub const LOG_LINE_TEMPLATE: &str = "[%TimeStamp%]: %Message%";

/// The worker's `waitForFinished` timeout (§9.4): 30 minutes.
pub const WORKER_WAIT_MS: u64 = 1_800_000;

/// The history file name (§9.2), loaded from `coreAddInDirectory`.
pub const HISTORY_FILE_NAME: &str = "MaterialLibraryHistory.xml";

/// The first of the 21 older identifiers compiled into the program for the favourites
/// fallback search (§9.4, `FUN_140001010`). The other 20 are 40-hex-digit hashes, all
/// recorded from the binary's static initialiser.
pub const FALLBACK_FIRST_ID: &str = "15050701";

/// Total number of compiled-in fallback identifiers. `FUN_140001010` assigns 21
/// (`15050701` + 20 hashes). Resolved (UNCERTAIN.md U-MIG-1): the native loop-bound global
/// is a static image initializer set to 21, so the bound equals the id count; the feature
/// map §9.4 "20" is a recorded divergence, the binary is authoritative.
pub const FALLBACK_ID_COUNT: usize = 21;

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
    /// `ReducedLibraryContent.xml` (§9.6 filter set), under the current version folder.
    pub const REDUCED: &str = "ReducedLibraryContent.xml";
    /// Texture folder under `assetlibrary_base.fbm`, preferred form. The binary builds these
    /// with forward slashes (`L"assetlibrary_base.fbm/1/Mats"`, 28 chars).
    pub const TEXTURE_PREFERRED: &str = "assetlibrary_base.fbm/1/Mats";
    /// Texture folder fallback form (§9.6), `L"assetlibrary_base.fbm/Mats"` (26 chars).
    pub const TEXTURE_FALLBACK: &str = "assetlibrary_base.fbm/Mats";
}

/// The compiled-in fallback list of §9.4 (`FUN_140001010`), in binary order: `15050701`
/// first, then the 20 recorded 40-hex-digit hashes.
#[must_use]
pub fn default_fallback_ids() -> Vec<&'static str> {
    vec![
        "15050701",
        "283a936d45100f043cc23fd731cd2f805a284ad8",
        "7afecb6a8a6872df70a37360f85a4091fff84198",
        "cb946f2c92ca1bb2c87ee8b1d24a78ed9bfbdf04",
        "d92e0103edef42a5f11e6d4a06da64461e4d5e57",
        "85c6070b5797a0b48764b820fc4d20cc1bd7c9c4",
        "735085a62d8739836f8c096ab6d35340631f41c7",
        "abf62c3d82fe6c3f373d7cd4ea8e1c5d05a6fb14",
        "72c89d9ebcc79badffa572eb7335b6140690f72f",
        "64682be4e186c10f39416daf4f1ac226902c7065",
        "327fbd98aa65bb230a606413679c2de15d4310d9",
        "4f3b7b9c1515e07cb468141ee02aeee51b873daf",
        "250f4528addcf47905729a657b7d76c7199a8d0e",
        "6ec8fbf38666b2515357461b6bb598eb31a5dd20",
        "394a8de44e5c271518b3f563b1736d4c9b90db26",
        "bdc65652418eb7db34318cc5633f37a387f1a65b",
        "992c40fc5fe2880a685de85dc2f33ab11e2312d2",
        "4961872364cf305f140f720fb9e96d9d19d73606",
        "0824d41320c41f8bdb54c050033d496a2ff11a82",
        "c4221dd6c715ce18a1ea8f2a9c7be6558a82fd17",
        "f4ffe93bf21d5702e1d5d4a5a762416069d604af",
    ]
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
    /// The legacy tags that were actually stored, newest first. These are the candidate
    /// tags the §9.6 state decision walks (`DAT_14005f640`/`DAT_14005f648`, filled from
    /// the history parse, newest first).
    pub fn tags(&self) -> impl Iterator<Item = &str> {
        self.legacy.iter().filter_map(|slot| slot.as_deref())
    }
}

/// Parse the history file (§9.2). Failure modes, all of which make `migratelib`/
/// `migratecache` log the verbatim `"Faild : GetMaterialLibraryHistory()"` line and return
/// 1 (§9.2 step 5, confirmed at the dispatch site):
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

/// The verbatim failure line the binary logs when the history file cannot be read or parsed
/// (§9.2 step 5; the typo "Faild" is the binary's own, 35 characters).
pub const HISTORY_FAILURE_LINE: &str = "Faild : GetMaterialLibraryHistory()";

/// The source choice of one migration (§9.3): the first existing `adexmtsv.cfg` and the
/// first existing `Favorites.adsklib`, walking legacy tags newest first. The paths are
/// native (`PathBuf`); the Windows-format rendering belongs to the worker adapter.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct SourceChoice {
    /// `<base>/<tag>/adexmtsv.cfg` of the newest tag that has one.
    pub library_cfg: Option<PathBuf>,
    /// `<base>/<tag>/Favorites.adsklib` of the newest tag that has one.
    pub favourites: Option<PathBuf>,
}

impl SourceChoice {
    fn done(&self) -> bool {
        self.library_cfg.is_some() && self.favourites.is_some()
    }
}

/// §9.3: for each tag, test `<base>/<tag>/adexmtsv.cfg` and `<base>/<tag>/Favorites.adsklib`;
/// stop as soon as both sources are chosen. `exists` is the filesystem probe; paths are built
/// with native joins.
pub fn locate_sources(
    base: &Path,
    tags: &[String],
    mut exists: impl FnMut(&Path) -> bool,
) -> SourceChoice {
    let mut choice = SourceChoice::default();
    for tag in tags {
        let cfg = base.join(tag).join(files::CFG);
        if choice.library_cfg.is_none() && exists(&cfg) {
            choice.library_cfg = Some(cfg);
        }
        let fav = base.join(tag).join(files::FAVOURITES);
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

/// Build the worker invocation for `command` (`migratelib` or `migratecache`). The cfg paths
/// are native; the adapter renders them in the Windows format the worker expects.
#[must_use]
pub fn worker_invocation(
    exe_dir: &str,
    command: &str,
    current_cfg: &Path,
    old_cfg: &Path,
    working_dir: &str,
) -> WorkerInvocation {
    WorkerInvocation {
        program: format!("{exe_dir}\\CMTools\\cmenginebuilder.exe"),
        args: vec![
            command.to_string(),
            windows_form(current_cfg),
            windows_form(old_cfg),
        ],
        working_dir: working_dir.to_string(),
    }
}

/// The worker adapter is the one place that speaks the Windows path format: the original
/// worker receives backslash-separated argument strings (§9.4). On Windows the main separator
/// already is the backslash, so the replacement is a no-op there.
fn windows_form(path: &Path) -> String {
    path.display()
        .to_string()
        .replace(std::path::MAIN_SEPARATOR, "\\")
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
    /// All standard output and standard error, bounded per stream by the implementation's
    /// capture limit.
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

/// Upper bound on the captured text kept per stream. Readers keep draining beyond this (so a
/// chatty child is never blocked on a full pipe buffer) but retain only the first bytes.
const MAX_CAPTURED_STREAM_BYTES: usize = 1024 * 1024;

/// Read a pipe to EOF on a background thread, retaining at most `cap` bytes. Draining past the
/// bound is what stops a chatty child from blocking on a full pipe buffer.
fn drain_pipe<R>(mut reader: R, cap: usize) -> std::thread::JoinHandle<String>
where
    R: std::io::Read + Send + 'static,
{
    std::thread::spawn(move || {
        let mut buf = [0u8; 8192];
        let mut captured: Vec<u8> = Vec::new();
        loop {
            match reader.read(&mut buf) {
                Ok(0) => break,
                Ok(n) => {
                    let take = n.min(cap.saturating_sub(captured.len()));
                    captured.extend_from_slice(&buf[..take]);
                }
                Err(_) => break,
            }
        }
        String::from_utf8_lossy(&captured).into_owned()
    })
}

/// A [`WorkerProcess`] over `std::process::Child`. Standard output and error are drained
/// concurrently by reader threads started in [`WorkerProcess::start`], so a worker that fills
/// either pipe buffer does not stall waiting for a reader; captured text is bounded per stream
/// (see [`MAX_CAPTURED_STREAM_BYTES`]). Each `start` finishes the previous invocation and
/// resets the exit status, and `kill` reaps the child so it cannot linger as a zombie.
#[derive(Debug)]
pub struct StdWorker {
    child: Option<std::process::Child>,
    status: Option<std::process::ExitStatus>,
    working_dir: Option<std::path::PathBuf>,
    stdout: Option<std::thread::JoinHandle<String>>,
    stderr: Option<std::thread::JoinHandle<String>>,
}

impl StdWorker {
    /// An empty worker; call [`WorkerProcess::start`] to spawn.
    #[must_use]
    pub fn new() -> Self {
        Self {
            child: None,
            status: None,
            working_dir: None,
            stdout: None,
            stderr: None,
        }
    }

    /// Finish the previous invocation so a reused wrapper starts from clean state: drop the
    /// previous capture handles (the detached drain threads exit once the previous child's
    /// pipes close) and reap the previous child. After a full [`run_worker`] the child was
    /// already waited, so the reap is an immediate no-op; this only matters when the wrapper is
    /// reused without a complete prior run.
    fn finish_previous(&mut self) {
        self.stdout = None;
        self.stderr = None;
        if let Some(mut child) = self.child.take() {
            let _ = child.wait();
        }
        self.status = None;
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
        // Reset the previous invocation so the exit status never leaks across reuses.
        self.finish_previous();
        let mut command = Command::new(program);
        command
            .args(args)
            .stdout(Stdio::piped())
            .stderr(Stdio::piped());
        if let Some(dir) = &self.working_dir {
            command.current_dir(dir);
        }
        let mut child = command.spawn()?;
        let stdout = child
            .stdout
            .take()
            .map(|pipe| drain_pipe(pipe, MAX_CAPTURED_STREAM_BYTES));
        let stderr = child
            .stderr
            .take()
            .map(|pipe| drain_pipe(pipe, MAX_CAPTURED_STREAM_BYTES));
        self.stdout = stdout;
        self.stderr = stderr;
        self.child = Some(child);
        self.status = None;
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
        let Some(child) = self.child.as_mut() else {
            return;
        };
        if child.kill().is_ok() {
            // Reap the killed child so it cannot linger as a zombie, and record its status.
            if let Ok(status) = child.wait() {
                self.status = Some(status);
            }
        }
    }
    fn read_all(&mut self) -> (String, String) {
        let stdout = self
            .stdout
            .take()
            .and_then(|handle| handle.join().ok())
            .unwrap_or_default();
        let stderr = self
            .stderr
            .take()
            .and_then(|handle| handle.join().ok())
            .unwrap_or_default();
        (stdout, stderr)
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
    Copied(PathBuf),
    /// No source anywhere, or the copy failed.
    Missing,
}

/// The favourites step (§9.4): destination `<base>/<current tag>/Favorites.adsklib`. If it
/// does not exist, use the §9.3 favourites source, or search the compiled-in fallback
/// identifiers for `<base>/<id>/Favorites.adsklib`; log and copy when a source exists.
pub fn resolve_favourites(
    base: &Path,
    current_tag: &str,
    chosen: Option<&Path>,
    fallback_ids: &[&str],
    env: &mut dyn Env,
) -> FavouritesResult {
    let dest = base.join(current_tag).join(files::FAVOURITES);
    if env.file_exists(&dest) {
        return FavouritesResult::Kept;
    }
    let source = match chosen {
        Some(path) => Some(path.to_path_buf()),
        None => fallback_ids
            .iter()
            .map(|id| base.join(id).join(files::FAVOURITES))
            .find(|path| env.file_exists(path)),
    };
    let Some(source) = source else {
        return FavouritesResult::Missing;
    };
    // Verbatim copy-log wording of the binary (lines 14023/14066): `"Favorites Library:
    // Copy from  "` + source + `"to"` + dest — two spaces after "from", bare "to". The
    // original rendered Windows separators; the port renders the native paths it actually
    // probed (divergence noted in UNCERTAIN.md U-MIG-5).
    env.log(&format!(
        "Favorites Library: Copy from  {}to{}",
        source.display(),
        dest.display()
    ));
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
    /// 2: a legacy folder's export pair is ready; copy user presets and finalise, then
    /// run the shared tail (open the current libraries, copy definitions and favourites).
    /// State 2 does NOT recurse into state 3.
    LegacyExportReady,
    /// 3: a legacy folder can create the export; copy presets, finalise, run the export
    /// copy and unload the two loaded libraries, then run the shared tail.
    LegacyCreateExport,
}

/// §9.6 texture/export probe (`FUN_140009670`), fully decoded from lines 7596–8038:
///
/// 1. the working folder must stat (fail otherwise);
/// 2. the preferred texture folder `<working>\assetlibrary_base.fbm/1/Mats` is OPTIONAL: on
///    a miss the preferred-texture global is cleared and the probe continues;
/// 3. the fallback texture folder `<working>\assetlibrary_base.fbm/Mats` is REQUIRED: on a
///    miss the probe fails;
/// 4. both `ExportedPhysicalMaterial.adsklib` and `ExportedAssetlibrary_base.adsklib` of
///    the working folder must stat (≥ 2 of 2);
/// 5. both open for writing; if the second open fails, the first is unloaded, the opened
///    library global is cleared and the probe fails; when both open the probe succeeds.
///
/// The stat check behind all five sites is the type-classified status of the stat hook
/// (`FUN_14001a330`, result word 0): 0 = unknown/error, 1 = not found, 2 = regular file,
/// 3 = directory, 4 = symlink/mount point (reopened following the link, so the final
/// status is the target's), 10 = sharing violation. Every site requires status >= 2 —
/// three sites test `< 2` to fail, the two export-file sites test `1 < status` to pass:
/// file, directory and resolved symlink all pass, directory-ness is never required, and
/// a sharing violation passes (10 >= 2). This port's `Env::stat_ok` bool models that
/// pass/fail outcome.
///
/// The return convention of the original is the low byte of the return value (fail paths
/// yield 0); this port returns the decoded bool directly.
pub fn texture_probe(working_folder: &Path, env: &mut dyn Env) -> bool {
    if !env.stat_ok(working_folder) {
        return false;
    }
    let preferred = working_folder.join(files::TEXTURE_PREFERRED);
    if !env.stat_ok(&preferred) {
        // Optional: clear the preferred-texture global and continue.
        env.clear_preferred_textures();
    }
    let fallback = working_folder.join(files::TEXTURE_FALLBACK);
    if !env.stat_ok(&fallback) {
        // Required: fail.
        return false;
    }
    let physical = working_folder.join(files::EXPORT_PHYSICAL);
    let base = working_folder.join(files::EXPORT_BASE);
    if !env.stat_ok(&physical) || !env.stat_ok(&base) {
        return false;
    }
    if !env.open_for_writing(&physical) {
        return false;
    }
    if !env.open_for_writing(&base) {
        // The second open failed: unload the first and clear the opened-library global.
        env.unload_library(&physical);
        env.clear_opened_export_library();
        return false;
    }
    true
}

/// §9.6 legacy-folder probe (`FUN_140009e50`): the folder can create the export. Kept as a
/// platform hook — the original's create path lives inside the asset platform, not in this
/// binary.
pub fn can_create_export(folder: &Path, env: &mut dyn Env) -> bool {
    env.creatable(folder)
}

/// The four-way decision (§9.6, `FUN_140007a10` lines 5991–6136): point the working folder
/// at the current tag's folder and run [`texture_probe`]; success → state 1. Otherwise walk
/// the legacy tags newest first: `FUN_140009e50` (export creation) success → state 3, else
/// [`texture_probe`] again; success → state 2. No tag qualifies → state 0.
///
/// `legacy` holds `(can_create_export, texture_probe)` per tag, in history order (newest
/// first); the first qualifying tag wins. The caller is responsible for the §9.6
/// short-circuits ([`run_migrate`]: no legacy probe at all once the current pair qualifies,
/// and no texture probe once the creation probe succeeded).
#[must_use]
pub fn decide_state(current_ready: bool, legacy: &[(bool, bool)]) -> MigrationState {
    if current_ready {
        return MigrationState::CurrentReady;
    }
    for &(create_ok, probe_ok) in legacy {
        if create_ok {
            return MigrationState::LegacyCreateExport;
        }
        if probe_ok {
            return MigrationState::LegacyExportReady;
        }
    }
    MigrationState::Nothing
}

/// A §9.6 platform operation. Every operation that identifies its source and destination
/// carries the paths it needs, so the action contract is self-contained (the review of the
/// first port found the enum-only contract could not identify them).
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum PlatformAction {
    /// State 1 and the state 2/3 tail: open the current libraries for writing
    /// (`FUN_1400091d0`) and copy the filtered definitions from the exported libraries
    /// (`FUN_140008930`). `from` is the folder holding the source exported libraries,
    /// `to` the folder holding the libraries opened for writing.
    CopyFilteredDefinitions { from: PathBuf, to: PathBuf },
    /// State 2/3 prefix (`FUN_1400068c0` + `FUN_140006a80`): for every sub-folder holding
    /// a `Presets` folder, copy every file that does not yet exist in the destination.
    /// `from` is the winning legacy folder, `to` the current folder.
    CopyUserPresets { from: PathBuf, to: PathBuf },
    /// State 3 only: run the export copy (`FUN_140007560`) from the winning legacy folder
    /// into the current folder.
    RunExportCopy { from: PathBuf, to: PathBuf },
    /// State 3 only: the two `UnloadLibraryForAssetLibManager` calls for the libraries
    /// loaded from `folder`; a failure returns 1.
    UnloadLoadedLibraries { folder: PathBuf },
    /// State 2/3 tail: copy `Favorites.adsklib` (`FUN_1400065e0`) from the winning legacy
    /// folder to the current folder, only when the destination has none (no-overwrite,
    /// the decoded contract). Runs after the definition copy.
    CopyFavourites { from: PathBuf, to: PathBuf },
    /// §9.6 export chain: open the old `PhysicalMaterial.adsklib` and
    /// `assetlibrary_base.adsklib` read-only (`LoadLibraryByURI`).
    LoadOldLibraries { physical: PathBuf, base: PathBuf },
    /// §9.6 export chain: create `ExportedPhysicalMaterial.adsklib` and
    /// `ExportedAssetlibrary_base.adsklib` (`CreateNewAssetLibrary`, 0x140006ef0).
    CreateExportLibraries { physical: PathBuf, base: PathBuf },
    /// §9.6 export chain: for every physical-material definition and then every
    /// appearance definition whose identifier is in `ids` (the filter set of
    /// [`filter_ids`]), `OverrideCopyDefinitionByLibrary` into the export library.
    CopyDefinitionsById {
        ids: Vec<String>,
        from: PathBuf,
        to: PathBuf,
    },
    /// §9.6 export chain: commit both libraries
    /// (`CommitLibraryForAssetLibManager`).
    CommitLibraries { physical: PathBuf, base: PathBuf },
}

/// The folders the state executor works with (§9.6): the current tag's folder and, when
/// a legacy tag qualified, the winning legacy folder the state actions read from.
/// [`run_migrate`] records the winning folder while walking the legacy tags.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct StateContext {
    /// The current tag's folder (`<base>/<current tag>`).
    pub current: PathBuf,
    /// The winning legacy folder (`<base>/<tag>`); set for states 2 and 3.
    pub legacy: Option<PathBuf>,
}

/// Run the state actions of a decided state (§9.6, `FUN_14000a670` lines 8498–8553) with
/// the folders [`StateContext`] identifies.
///
/// - State 0: return 0.
/// - State 1: open the current libraries writable (`CopyFilteredDefinitions`); success →
///   return 0, open failure → return 1.
/// - States 2 and 3 share a tail: open the current libraries writable
///   (`CopyFilteredDefinitions`) plus the favourites copy (`CopyFavourites`) from the
///   winning legacy folder; success → return 0, any failure → return 1. State 2 runs
///   `CopyUserPresets` first; state 3 runs `CopyUserPresets`, `RunExportCopy` and
///   `UnloadLoadedLibraries` before the shared tail. State 2 does NOT recurse into
///   state 3.
///
/// States 2 and 3 imply a winning legacy folder; called with a context that lacks one
/// they return 1 (the state cannot be decided without it, so this is unreachable from
/// [`run_migrate`]).
///
/// Returns the process exit code: 0 on success, 1 on any failure (the decoded structure
/// returns 1 on every action failure, not only unload).
pub fn apply_state(state: MigrationState, ctx: &StateContext, env: &mut dyn Env) -> i32 {
    match state {
        MigrationState::Nothing => 0,
        MigrationState::CurrentReady => {
            // State 1: the exported pair and the libraries being written both live in
            // the current folder.
            match env.platform_action(PlatformAction::CopyFilteredDefinitions {
                from: ctx.current.clone(),
                to: ctx.current.clone(),
            }) {
                Ok(()) => 0,
                Err(e) => {
                    env.log(&format!("state 1 open/copy failed: {e}"));
                    1
                }
            }
        }
        MigrationState::LegacyExportReady => {
            let Some(legacy) = ctx.legacy.clone() else {
                return 1;
            };
            // State 2: presets first, then the shared tail. No recursion into state 3.
            if let Err(e) = env.platform_action(PlatformAction::CopyUserPresets {
                from: legacy.clone(),
                to: ctx.current.clone(),
            }) {
                env.log(&format!("presets copy failed: {e}"));
                return 1;
            }
            shared_tail(&legacy, &ctx.current, env)
        }
        MigrationState::LegacyCreateExport => {
            let Some(legacy) = ctx.legacy.clone() else {
                return 1;
            };
            if let Err(e) = env.platform_action(PlatformAction::CopyUserPresets {
                from: legacy.clone(),
                to: ctx.current.clone(),
            }) {
                env.log(&format!("presets copy failed: {e}"));
                return 1;
            }
            if let Err(e) = env.platform_action(PlatformAction::RunExportCopy {
                from: legacy.clone(),
                to: ctx.current.clone(),
            }) {
                env.log(&format!("export copy failed: {e}"));
                return 1;
            }
            if let Err(e) = env.platform_action(PlatformAction::UnloadLoadedLibraries {
                folder: legacy.clone(),
            }) {
                env.log(&format!("library unload failed: {e}"));
                return 1;
            }
            shared_tail(&legacy, &ctx.current, env)
        }
    }
}

/// The state 2/3 shared tail: open the current libraries writable, copy the filtered
/// definitions from the winning legacy folder and then copy `Favorites.adsklib` from the
/// winning legacy folder into the current folder (no-overwrite, after the definition
/// copy).
fn shared_tail(legacy: &Path, current: &Path, env: &mut dyn Env) -> i32 {
    if let Err(e) = env.platform_action(PlatformAction::CopyFilteredDefinitions {
        from: legacy.to_path_buf(),
        to: current.to_path_buf(),
    }) {
        env.log(&format!("tail open/copy failed: {e}"));
        return 1;
    }
    if let Err(e) = env.platform_action(PlatformAction::CopyFavourites {
        from: legacy.join(files::FAVOURITES),
        to: current.join(files::FAVOURITES),
    }) {
        env.log(&format!("tail favourites copy failed: {e}"));
        return 1;
    }
    0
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
/// Boost.Log; the port keeps the same call order (§9.5 lists the events). Filesystem hooks
/// take native `Path`s so a Linux caller probes real files without translating separators;
/// Windows path formatting stays in the worker adapter ([`worker_invocation`],
/// [`terminate_wmic_args`]).
pub trait Env {
    /// Whether a path exists.
    fn file_exists(&mut self, path: &Path) -> bool;
    /// Read a file (the history file, §9.2 step 1).
    fn read_file(&mut self, path: &Path) -> std::io::Result<Vec<u8>>;
    /// Write one log line (§9.5); the implementation formats `[%TimeStamp%]: %Message%`.
    fn log(&mut self, message: &str);
    /// Spawn the worker (§9.4) and return its exit code; `None` when it could not start.
    fn spawn_worker(&mut self, invocation: &WorkerInvocation) -> Option<i32>;
    /// Copy a favourites file without overwriting .
    fn copy_favourites_file(&mut self, from: &Path, to: &Path) -> std::io::Result<()>;
    /// Sleep (§9.1 `terminate`: `Ns::Utility::sleep` after the `wmic` run; the
    /// duration is 2 seconds, decoded from the double at 0x1400451a8).
    fn sleep(&mut self, secs: u64);
    /// End every running `adexmtsv.exe` (§9.1 `terminate`: `wmic process WHERE
    /// ExecutablePath='<dir>\adexmtsv.exe' DELETE`, through `QProcess`; see
    /// [`terminate_wmic_args`] for the decoded argv).
    fn terminate_hosts(&mut self);
    /// initialise the asset library manager (the in-process branch, §9.1).
    fn asset_library_manager_init(&mut self) -> bool;
    /// §9.6 probe primitive: the path stats as an existing file/folder (the texture probe's
    /// "stat ≥ 2" checks).
    fn stat_ok(&mut self, path: &Path) -> bool;
    /// §9.6 probe primitive: the path opens for writing.
    fn open_for_writing(&mut self, path: &Path) -> bool;
    /// §9.6 probe primitive: unload a previously opened library.
    fn unload_library(&mut self, path: &Path);
    /// §9.6 probe primitive: clear the preferred-texture global (`DAT_14005c088`).
    fn clear_preferred_textures(&mut self);
    /// §9.6 probe primitive: clear the opened-export-library global (`DAT_14005f678`).
    fn clear_opened_export_library(&mut self);
    /// §9.6 probe primitive: the folder can create the export (`FUN_140009e50`).
    fn creatable(&mut self, folder: &Path) -> bool;
    /// Run one §9.6 platform action.
    fn platform_action(&mut self, action: PlatformAction) -> std::io::Result<()>;
}

/// The paths the migrator works with (§9.1, §9.2). The base path is **not** a field:
/// `argv[2]` is the single authoritative base and [`dispatch`] reads it from there.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct MigratorPaths<'a> {
    /// The program's own directory (the worker and `adexmtsv.exe` live here).
    pub exe_dir: &'a str,
    /// The history file location: `<coreAddInDirectory>/MaterialLibraryHistory.xml`.
    pub history_path: &'a Path,
}

/// Dispatch one command line (§9.1). Fewer than three argv entries (command plus one
/// argument) exit 1 with nothing done. `argv[1]` is compared case-sensitively and by
/// exact length (word-wise compare plus a length check, e.g. `local_120 == 9 && ...
/// L"terminate",9`). `argv[2]` is the authoritative base path of the per-version library
/// folders (§9.1). An unknown command still runs the [`gate`] (including the
/// asset-library-manager initialiser) and exits 1 even when the gate succeeds (the
/// dispatch default `uVar32 = 1` is never overwritten for unknown commands).
pub fn dispatch(argv: &[String], paths: &MigratorPaths<'_>, env: &mut dyn Env) -> i32 {
    if argv.len() < 3 {
        return 1;
    }
    let base = Path::new(&argv[2]);
    match argv[1].as_str() {
        "terminate" => terminate(env),
        "migratelib" | "migratecache" => migrate_history(argv[1].as_str(), base, paths, env),
        "migrate" => in_process("migrate", base, paths, env),
        "export" => in_process("export", base, paths, env),
        _ => in_process(argv[1].as_str(), base, paths, env),
    }
}

/// `terminate` (§9.1, lines 13248–13253): start logging, then `FUN_14000e4c0` (`wmic` kill
/// of `adexmtsv.exe` plus a sleep), then exit 0.
fn terminate(env: &mut dyn Env) -> i32 {
    env.log("Material Library Migrator started");
    env.terminate_hosts();
    // `Ns::Utility::sleep` runs for 2.0 seconds after the `wmic` run (§9.1,
    // decoded: the double at 0x1400451a8).
    env.sleep(2);
    0
}

/// `migratelib` / `migratecache` (§9.3, §9.4): history-driven migration. Every branch
/// starts logging first (§9.5). Exit 0 whenever the history was read; exit 1 with the
/// verbatim [`HISTORY_FAILURE_LINE`] when it cannot be read or parsed.
fn migrate_history(
    command: &str,
    base: &Path,
    paths: &MigratorPaths<'_>,
    env: &mut dyn Env,
) -> i32 {
    env.log("Material Library Migrator started");
    let data = match env.read_file(paths.history_path) {
        Ok(data) => data,
        Err(_) => {
            env.log(HISTORY_FAILURE_LINE);
            return 1;
        }
    };
    let history = match parse_history(&data) {
        Ok(history) => history,
        Err(_) => {
            env.log(HISTORY_FAILURE_LINE);
            return 1;
        }
    };

    // §9.4: the current-version paths are built before the tag loop.
    let current_cfg = base.join(&history.current).join(files::CFG);
    let _current_favourites = base.join(&history.current).join(files::FAVOURITES);

    // §9.3: walk the legacy tags, newest first, until both sources are chosen.
    let tags: Vec<String> = history.tags().map(str::to_string).collect();
    let choice = locate_sources(base, &tags, |path| env.file_exists(path));
    if let Some(cfg) = &choice.library_cfg {
        env.log(&format!("chosen source library {}", cfg.display()));
    }
    if let Some(fav) = &choice.favourites {
        env.log(&format!("chosen favourites source {}", fav.display()));
    }

    // §9.4: run the worker when a source was found. The child's exit code does not change
    // the migrator's own exit code.
    if let Some(old_cfg) = &choice.library_cfg {
        let invocation = worker_invocation(paths.exe_dir, command, &current_cfg, old_cfg, "");
        let _code = env.spawn_worker(&invocation);
    }

    // §9.4: the favourites step.
    let _ = resolve_favourites(
        base,
        &history.current,
        choice.favourites.as_deref(),
        &default_fallback_ids(),
        env,
    );
    0
}

/// The in-process branch (§9.1, dispatch lines 14155–14179): the default result is 1;
/// the gate [`gate`] runs first and every step must succeed, otherwise the result stays 1
/// and no platform action runs. When the gate succeeds, `migrate` → [`run_migrate`],
/// `export` → [`run_export`], any other command stays at 1.
fn in_process(command: &str, base: &Path, paths: &MigratorPaths<'_>, env: &mut dyn Env) -> i32 {
    match gate(base, paths, env) {
        Some((history, ids)) => match command {
            "migrate" => run_migrate(base, &history, env),
            "export" => run_export(base, &history, ids, env),
            _ => 1,
        },
        None => 1,
    }
}

/// The gate `FUN_140008de0` (§9.6, lines 7115–7336). Every step must succeed; the first
/// failure returns `None` (the original forces the low byte of the gate result to 0, so
/// the dispatch exits 1). The steps, in the original's order:
///
/// 1. read + parse the history file (lines 7148–7150, `FUN_140007d80`);
/// 2. initialise the asset-library manager (lines 7151–7160);
/// 3. read + parse `ReducedLibraryContent.xml` under the current tag's folder
///    (lines 7206–7207, `FUN_14000a770`) — the filter set;
/// 4. stat the preferred Mats folder `<current>\assetlibrary_base.fbm/1/Mats`
///    (lines 7213–7252, status >= 2 required);
/// 5. stat the fallback Mats folder `<current>\assetlibrary_base.fbm/Mats`
///    (lines 7258–7326, status >= 2 required).
///
/// Both Mats folders are REQUIRED here — unlike [`texture_probe`], which treats the
/// preferred folder as optional. On success the gate hands the parsed history and the
/// filter ids to the command body.
fn gate(
    base: &Path,
    paths: &MigratorPaths<'_>,
    env: &mut dyn Env,
) -> Option<(History, Vec<String>)> {
    let data = env.read_file(paths.history_path).ok()?;
    let history = parse_history(&data).ok()?;
    if !env.asset_library_manager_init() {
        return None;
    }
    let folder = base.join(&history.current);
    let ids = filter_ids(&env.read_file(&folder.join(files::REDUCED)).ok()?).ok()?;
    if !env.stat_ok(&folder.join(files::TEXTURE_PREFERRED)) {
        return None;
    }
    if !env.stat_ok(&folder.join(files::TEXTURE_FALLBACK)) {
        return None;
    }
    Some((history, ids))
}

/// The `migrate` command (§9.6): the four-way state decision, then the state actions.
/// The history is already parsed by [`gate`].
fn run_migrate(base: &Path, history: &History, env: &mut dyn Env) -> i32 {
    // Point the working folder at the current tag's folder and probe it.
    let current_folder = base.join(&history.current);
    let current_ready = texture_probe(&current_folder, env);
    // §9.6 short-circuits both probe orders: when the current export pair qualifies, no
    // legacy folder is probed at all; and for a legacy folder the creation probe wins —
    // when it succeeds, the texture probe never runs (the probes can create files or
    // acquire handles, so the extra calls would change the installation).
    let mut legacy: Vec<(bool, bool)> = Vec::new();
    let mut winning: Option<PathBuf> = None;
    if !current_ready {
        for tag in history.tags() {
            let folder = base.join(tag);
            let create_ok = can_create_export(&folder, env);
            let probe_ok = if create_ok {
                false
            } else {
                texture_probe(&folder, env)
            };
            legacy.push((create_ok, probe_ok));
            if create_ok || probe_ok {
                // Carry the winning folder into the state executor (§9.6 state actions
                // read the legacy folder and write the current one).
                winning = Some(folder);
                break;
            }
        }
    }
    let state = decide_state(current_ready, &legacy);
    env.log(&format!("migration state {}", state as u8));
    let ctx = StateContext {
        current: current_folder,
        legacy: winning,
    };
    apply_state(state, &ctx, env)
}

/// The `export` command (`FUN_140007420`, lines 5564–5647): drive the §9.6 export chain —
/// open the old pair read-only, create the export pair, copy the filtered definitions,
/// commit both. The paths and the filter set are decoded by [`gate`], which runs before
/// any platform action; the body itself only drives the operations. **Always return 0**,
/// whatever the operations decided (the decoded command never folds action failures into
/// its exit code); failures are logged instead. The operations are Fusion asset-platform
/// hooks.
fn run_export(base: &Path, history: &History, ids: Vec<String>, env: &mut dyn Env) -> i32 {
    let folder = base.join(&history.current);
    let old_physical = folder.join(files::PHYSICAL);
    let old_base = folder.join(files::BASE);
    let new_physical = folder.join(files::EXPORT_PHYSICAL);
    let new_base = folder.join(files::EXPORT_BASE);
    // §9.6 (FUN_140009e50 then FUN_140007560): the four platform operations, in order.
    // The creation operation is the probe — it succeeds only when the old pair loads and
    // the export pair can be created; a creation failure releases the first export
    // (§9.6), which the platform hook owns.
    if let Err(e) = env.platform_action(PlatformAction::LoadOldLibraries {
        physical: old_physical,
        base: old_base,
    }) {
        env.log(&format!("export: load old pair failed: {e}"));
        return 0;
    }
    if let Err(e) = env.platform_action(PlatformAction::CreateExportLibraries {
        physical: new_physical.clone(),
        base: new_base.clone(),
    }) {
        env.log(&format!("export: create export pair failed: {e}"));
        return 0;
    }
    // The filter set (§9.6, FUN_14000a770) was read and parsed by the gate; a failure
    // there exits 1 before any platform action runs.
    if let Err(e) = env.platform_action(PlatformAction::CopyDefinitionsById {
        ids,
        from: folder.clone(),
        to: folder.clone(),
    }) {
        env.log(&format!("export: filtered copy failed: {e}"));
        return 0;
    }
    if let Err(e) = env.platform_action(PlatformAction::CommitLibraries {
        physical: new_physical,
        base: new_base,
    }) {
        env.log(&format!("export: commit failed: {e}"));
    }
    0
}

/// The `terminate` `wmic` invocation (§9.1, decoded from `FUN_14000e4c0`): the argv
/// vector is exactly `process`, `WHERE`, `ExecutablePath='<escaped path>'`, `DELETE` —
/// the `wmic` program itself is passed separately to the spawn worker
/// (`QProcess::start`'s program), and there is no `call` token. The target path joins
/// `<dir>` and `adexmtsv.exe` with the native separator guarantee (FUN_1400133b0 /
/// FUN_140013440: one `\` unless the dir is empty or already ends in `/`, `\`, or
/// `:`), and every `\` is doubled (`QString::replace`, asm 0x14000e6e2–0x14000e6ff)
/// before the single-quote wrapping.
#[must_use]
pub fn terminate_wmic_args(exe_dir: &str) -> Vec<String> {
    // Separator guarantee: append `\` unless the dir is empty or ends `/`, `\`, `:`.
    let mut path = exe_dir.to_string();
    if !path.is_empty() && !path.ends_with('/') && !path.ends_with('\\') && !path.ends_with(':') {
        path.push('\\');
    }
    path.push_str("adexmtsv.exe");
    // Every `\` → `\\` on the full path, before the single-quote wrapping.
    let escaped = path.replace('\\', "\\\\");
    vec![
        "process".to_string(),
        "WHERE".to_string(),
        format!("ExecutablePath='{escaped}'"),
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
        existing: Vec<PathBuf>,
        stat_ok: Vec<PathBuf>,
        writable: Vec<PathBuf>,
        creatable: Vec<PathBuf>,
        logs: Vec<String>,
        worker_codes: Vec<Option<i32>>,
        init_ok: bool,
        action_results: Vec<std::io::Result<()>>,
        copies: Vec<(PathBuf, PathBuf)>,
        actions: Vec<PlatformAction>,
        cleared_preferred: usize,
        cleared_opened: usize,
        unloaded: Vec<PathBuf>,
        /// Every path the texture probe's stat checks saw, in call order.
        probes: Vec<PathBuf>,
        /// Bytes returned for `ReducedLibraryContent.xml`; `None` makes the read fail.
        filter_data: Option<Vec<u8>>,
    }

    impl FakeEnv {
        fn new() -> Self {
            Self {
                existing: Vec::new(),
                stat_ok: Vec::new(),
                writable: Vec::new(),
                creatable: Vec::new(),
                logs: Vec::new(),
                worker_codes: Vec::new(),
                init_ok: true,
                action_results: Vec::new(),
                copies: Vec::new(),
                actions: Vec::new(),
                cleared_preferred: 0,
                cleared_opened: 0,
                unloaded: Vec::new(),
                probes: Vec::new(),
                filter_data: None,
            }
        }
    }

    impl Env for FakeEnv {
        fn file_exists(&mut self, path: &Path) -> bool {
            self.existing.iter().any(|p| p == path)
        }
        fn read_file(&mut self, path: &Path) -> std::io::Result<Vec<u8>> {
            if path.file_name().is_some_and(|n| n == files::REDUCED) {
                return match &self.filter_data {
                    Some(data) => Ok(data.clone()),
                    None => Err(std::io::Error::other("missing filter file")),
                };
            }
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
        fn copy_favourites_file(&mut self, from: &Path, to: &Path) -> std::io::Result<()> {
            self.copies.push((from.to_path_buf(), to.to_path_buf()));
            Ok(())
        }
        fn sleep(&mut self, _secs: u64) {}
        fn terminate_hosts(&mut self) {}
        fn asset_library_manager_init(&mut self) -> bool {
            self.init_ok
        }
        fn stat_ok(&mut self, path: &Path) -> bool {
            self.probes.push(path.to_path_buf());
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
        fn creatable(&mut self, folder: &Path) -> bool {
            self.creatable.iter().any(|p| p == folder)
        }
        fn platform_action(&mut self, action: PlatformAction) -> std::io::Result<()> {
            self.actions.push(action);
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
            exe_dir: "/exe",
            history_path: Path::new("/addin/MaterialLibraryHistory.xml"),
        }
    }

    /// `<base>/<tag>/<name>` built with native joins, the way the migrator builds them.
    fn under(base: &str, tag: &str, name: &str) -> PathBuf {
        Path::new(base).join(tag).join(name)
    }

    /// Make the in-process [`gate`] pass for the current tag: a readable filter file plus
    /// both Mats folders stat-able. The gate stats Mats under `/base/5.0.0` (the test base
    /// and the history's current tag).
    fn gate_ready(env: &mut FakeEnv) {
        env.filter_data = Some(
            b"<ReducedLibraryContent><Material ID=\"A\"/><Material ID=\"B\"/></ReducedLibraryContent>"
                .to_vec(),
        );
        let folder = Path::new("/base").join("5.0.0");
        env.stat_ok.push(folder.join(files::TEXTURE_PREFERRED));
        env.stat_ok.push(folder.join(files::TEXTURE_FALLBACK));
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
    fn unknown_command_initialises_the_manager_and_exits_1() {
        // Dispatch default `uVar32 = 1`; unknown commands never overwrite it, even after
        // a fully successful gate — asset-library-manager init, filter read, both Mats
        // stats (lines 14155–14179).
        let mut env = FakeEnv::new();
        gate_ready(&mut env);
        assert_eq!(dispatch(&argv("bogus"), &paths(), &mut env), 1);
        assert!(env.logs.is_empty());
        // A failed initialisation also exits 1.
        let mut env = FakeEnv::new();
        env.init_ok = false;
        assert_eq!(dispatch(&argv("bogus"), &paths(), &mut env), 1);
    }

    #[test]
    fn fallback_ids_are_the_21_binary_entries() {
        let ids = default_fallback_ids();
        assert_eq!(ids.len(), FALLBACK_ID_COUNT);
        assert_eq!(FALLBACK_ID_COUNT, 21);
        assert_eq!(ids[0], FALLBACK_FIRST_ID);
        // Every recorded hash is 40 hex digits; the first entry is the short id.
        for id in &ids[1..] {
            assert_eq!(id.len(), 40, "{id}");
            assert!(id.chars().all(|c| c.is_ascii_hexdigit()), "{id}");
        }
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
        // Only t1 has both files; t2 has neither. The migrator builds the paths with
        // native joins, so the probe sees the same.
        let t1_cfg = under("/base", "t1", "adexmtsv.cfg");
        let t1_fav = under("/base", "t1", "Favorites.adsklib");
        let choice = locate_sources(Path::new("/base"), &tags, |path| {
            path == t1_cfg.as_path() || path == t1_fav.as_path()
        });
        assert_eq!(choice.library_cfg.as_deref(), Some(t1_cfg.as_path()));
        assert_eq!(choice.favourites.as_deref(), Some(t1_fav.as_path()));
    }

    #[test]
    fn worker_invocation_has_exactly_three_args() {
        let current = under("/base", "5.0.0", "adexmtsv.cfg");
        let old = under("/base", "t", "adexmtsv.cfg");
        let invocation = worker_invocation("/exe", "migratelib", &current, &old, "");
        assert_eq!(invocation.program, "/exe\\CMTools\\cmenginebuilder.exe");
        assert_eq!(invocation.args.len(), 3);
        assert_eq!(invocation.args[0], "migratelib");
        // The worker adapter renders the cfg paths in the Windows form the worker expects;
        // the same rendering holds on Windows, where the join already uses backslashes.
        assert_eq!(invocation.args[1], "\\base\\5.0.0\\adexmtsv.cfg");
        assert_eq!(invocation.args[2], "\\base\\t\\adexmtsv.cfg");
    }

    #[test]
    fn worker_wait_timeout_is_30_minutes() {
        assert_eq!(WORKER_WAIT_MS, 1_800_000);
    }

    #[test]
    fn favourites_never_overwrite_existing_destination() {
        let mut env = FakeEnv::new();
        env.existing
            .push(under("/base", "5.0.0", "Favorites.adsklib"));
        assert_eq!(
            resolve_favourites(
                Path::new("/base"),
                "5.0.0",
                None,
                &default_fallback_ids(),
                &mut env
            ),
            FavouritesResult::Kept
        );
        assert!(env.copies.is_empty());
    }

    #[test]
    fn favourites_fallback_search_starts_at_15050701() {
        let mut env = FakeEnv::new();
        let source = under("/base", "15050701", "Favorites.adsklib");
        env.existing.push(source.clone());
        assert_eq!(
            resolve_favourites(
                Path::new("/base"),
                "5.0.0",
                None,
                &default_fallback_ids(),
                &mut env
            ),
            FavouritesResult::Copied(source.clone())
        );
        assert_eq!(env.copies.len(), 1);
        // Verbatim copy-log wording of the binary; the port renders the native paths it
        // actually probed.
        let dest = under("/base", "5.0.0", "Favorites.adsklib");
        assert!(
            env.logs.iter().any(|l| l
                == &format!(
                    "Favorites Library: Copy from  {}to{}",
                    source.display(),
                    dest.display()
                )),
            "logs: {:?}",
            env.logs
        );
    }

    #[test]
    fn fallback_search_covers_the_whole_compiled_in_list() {
        // U-MIG-1 (resolved 2026-12-22): the native loop bound is a static image
        // initializer equal to the id count (21), so the search must reach the LAST
        // compiled-in id — a bound of 20 (the feature map §9.4 count) would miss it.
        let mut env = FakeEnv::new();
        let ids = default_fallback_ids();
        let source = under("/base", ids[ids.len() - 1], "Favorites.adsklib");
        env.existing.push(source.clone());
        assert_eq!(
            resolve_favourites(Path::new("/base"), "5.0.0", None, &ids, &mut env),
            FavouritesResult::Copied(source)
        );
        assert_eq!(env.copies.len(), 1);
    }

    #[test]
    fn terminate_wmic_args_matches_the_decoded_form() {
        // U-MIG-2 (resolved 2026-12-22): the native argv is exactly
        // [process, WHERE, ExecutablePath='<escaped>', DELETE] — no `call`
        // token, single-quoted filter, every `\` doubled before the quoting.
        let args = terminate_wmic_args("C:\\Program Files\\Autodesk");
        assert_eq!(
            args,
            vec![
                "process".to_string(),
                "WHERE".to_string(),
                "ExecutablePath='C:\\\\Program Files\\\\Autodesk\\\\adexmtsv.exe'".to_string(),
                "DELETE".to_string(),
            ]
        );
        // Separator guarantee: a dir already ending in `\` is not doubled; every
        // backslash of the FULL joined path is doubled before the quoting.
        assert_eq!(
            terminate_wmic_args("C:\\dir\\")[2],
            "ExecutablePath='C:\\\\dir\\\\adexmtsv.exe'"
        );
        // Empty dir and drive-colon dir: no separator appended.
        assert_eq!(terminate_wmic_args("")[2], "ExecutablePath='adexmtsv.exe'");
        assert_eq!(
            terminate_wmic_args("C:")[2],
            "ExecutablePath='C:adexmtsv.exe'"
        );
    }

    #[test]
    fn favourites_missing_everywhere() {
        let mut env = FakeEnv::new();
        assert_eq!(
            resolve_favourites(
                Path::new("/base"),
                "5.0.0",
                None,
                &default_fallback_ids(),
                &mut env
            ),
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

    /// The state-executor folders the action assertions use: the winning legacy folder
    /// and the current folder.
    fn state_ctx() -> StateContext {
        StateContext {
            current: Path::new("/base").join("5.0.0"),
            legacy: Some(Path::new("/base").join("16021701")),
        }
    }

    #[test]
    fn state_2_runs_presets_then_the_shared_tail_not_state_3() {
        let mut env = FakeEnv::new();
        let ctx = state_ctx();
        let legacy = Path::new("/base").join("16021701");
        // State 2: presets, then the shared tail (open/copy + favourites). It must NOT run
        // state 3's export copy or unloads. Every action carries its paths.
        assert_eq!(
            apply_state(MigrationState::LegacyExportReady, &ctx, &mut env),
            0
        );
        assert_eq!(
            env.actions,
            vec![
                PlatformAction::CopyUserPresets {
                    from: legacy.clone(),
                    to: ctx.current.clone(),
                },
                PlatformAction::CopyFilteredDefinitions {
                    from: legacy.clone(),
                    to: ctx.current.clone(),
                },
                PlatformAction::CopyFavourites {
                    from: legacy.join(files::FAVOURITES),
                    to: ctx.current.join(files::FAVOURITES),
                },
            ]
        );
    }

    #[test]
    fn state_3_runs_presets_export_copy_unloads_then_the_shared_tail() {
        let mut env = FakeEnv::new();
        let ctx = state_ctx();
        let legacy = Path::new("/base").join("16021701");
        assert_eq!(
            apply_state(MigrationState::LegacyCreateExport, &ctx, &mut env),
            0
        );
        assert_eq!(
            env.actions,
            vec![
                PlatformAction::CopyUserPresets {
                    from: legacy.clone(),
                    to: ctx.current.clone(),
                },
                PlatformAction::RunExportCopy {
                    from: legacy.clone(),
                    to: ctx.current.clone(),
                },
                PlatformAction::UnloadLoadedLibraries {
                    folder: legacy.clone(),
                },
                PlatformAction::CopyFilteredDefinitions {
                    from: legacy.clone(),
                    to: ctx.current.clone(),
                },
                PlatformAction::CopyFavourites {
                    from: legacy.join(files::FAVOURITES),
                    to: ctx.current.join(files::FAVOURITES),
                },
            ]
        );
    }

    #[test]
    fn state_1_open_failure_returns_1() {
        let mut env = FakeEnv::new();
        let ctx = state_ctx();
        env.action_results = vec![Err(std::io::Error::other("open"))];
        assert_eq!(apply_state(MigrationState::CurrentReady, &ctx, &mut env), 1);
        // State 1 identifies its folder: source and destination are the current folder.
        assert_eq!(
            env.actions,
            vec![PlatformAction::CopyFilteredDefinitions {
                from: ctx.current.clone(),
                to: ctx.current.clone(),
            }]
        );
    }

    #[test]
    fn unload_failure_returns_1() {
        let mut env = FakeEnv::new();
        let ctx = state_ctx();
        // presets ok, export copy ok, unload fails → 1 before the shared tail.
        env.action_results = vec![Ok(()), Ok(()), Err(std::io::Error::other("unload"))];
        assert_eq!(
            apply_state(MigrationState::LegacyCreateExport, &ctx, &mut env),
            1
        );
    }

    #[test]
    fn legacy_states_without_a_winning_folder_return_1() {
        let mut env = FakeEnv::new();
        // States 2/3 imply a winning legacy folder; a context without one fails loudly
        // instead of guessing a source.
        let ctx = StateContext {
            current: Path::new("/base").join("5.0.0"),
            legacy: None,
        };
        assert_eq!(
            apply_state(MigrationState::LegacyExportReady, &ctx, &mut env),
            1
        );
        assert_eq!(
            apply_state(MigrationState::LegacyCreateExport, &ctx, &mut env),
            1
        );
        assert!(env.actions.is_empty());
    }

    #[test]
    fn texture_probe_preferred_mats_is_optional_fallback_required() {
        let working = Path::new("/base").join("5.0.0");
        // Working folder missing → fail immediately, nothing cleared.
        let mut env = FakeEnv::new();
        assert!(!texture_probe(&working, &mut env));
        assert_eq!(env.cleared_preferred, 0, "folder stat failed first");

        let mut env = FakeEnv::new();
        env.stat_ok.push(working.clone()); // working folder
        assert!(!texture_probe(&working, &mut env));
        assert_eq!(
            env.cleared_preferred, 1,
            "preferred cleared, fallback missing"
        );

        // Full success: working folder, fallback mats, both exported files, both opens.
        let mut env = FakeEnv::new();
        env.stat_ok.push(working.clone());
        env.stat_ok.push(working.join(files::TEXTURE_FALLBACK));
        env.stat_ok.push(working.join(files::EXPORT_PHYSICAL));
        env.stat_ok.push(working.join(files::EXPORT_BASE));
        env.writable.push(working.join(files::EXPORT_PHYSICAL));
        env.writable.push(working.join(files::EXPORT_BASE));
        assert!(texture_probe(&working, &mut env));
        assert_eq!(env.cleared_preferred, 1);

        // Preferred mats present → no clear.
        let mut env = FakeEnv::new();
        env.stat_ok.push(working.clone());
        env.stat_ok.push(working.join(files::TEXTURE_PREFERRED));
        env.stat_ok.push(working.join(files::TEXTURE_FALLBACK));
        env.stat_ok.push(working.join(files::EXPORT_PHYSICAL));
        env.stat_ok.push(working.join(files::EXPORT_BASE));
        env.writable.push(working.join(files::EXPORT_PHYSICAL));
        env.writable.push(working.join(files::EXPORT_BASE));
        assert!(texture_probe(&working, &mut env));
        assert_eq!(env.cleared_preferred, 0);
    }

    #[test]
    fn texture_probe_second_open_failure_unloads_first() {
        let working = Path::new("/base").join("5.0.0");
        let mut env = FakeEnv::new();
        env.stat_ok.push(working.clone());
        env.stat_ok.push(working.join(files::TEXTURE_FALLBACK));
        env.stat_ok.push(working.join(files::EXPORT_PHYSICAL));
        env.stat_ok.push(working.join(files::EXPORT_BASE));
        env.writable.push(working.join(files::EXPORT_PHYSICAL));
        // Second open fails: unload the first, clear the global, fail.
        assert!(!texture_probe(&working, &mut env));
        assert_eq!(env.unloaded, vec![working.join(files::EXPORT_PHYSICAL)]);
        assert_eq!(env.cleared_opened, 1);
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
        env.existing
            .push(under("/base", "16021701", "adexmtsv.cfg"));
        env.existing
            .push(under("/base", "16021701", "Favorites.adsklib"));
        env.worker_codes.push(Some(3)); // child exit code must not leak
        assert_eq!(dispatch(&argv("migratelib"), &paths(), &mut env), 0);
        // Every branch starts logging (§9.5).
        assert_eq!(env.logs[0], "Material Library Migrator started");
        let chosen = under("/base", "16021701", "adexmtsv.cfg");
        assert!(
            env.logs
                .iter()
                .any(|l| l == &format!("chosen source library {}", chosen.display())),
            "logs: {:?}",
            env.logs
        );
        assert!(
            env.logs
                .iter()
                .any(|l| l.starts_with("Favorites Library: Copy from  ")),
            "logs: {:?}",
            env.logs
        );
    }

    #[test]
    fn run_migrate_skips_legacy_probes_when_current_pair_qualifies() {
        let mut env = FakeEnv::new();
        gate_ready(&mut env);
        // The current export pair fully qualifies: working folder, preferred mats,
        // fallback mats, both export files, both opens.
        let working = Path::new("/base").join("5.0.0");
        env.stat_ok.push(working.clone());
        env.stat_ok.push(working.join(files::TEXTURE_PREFERRED));
        env.stat_ok.push(working.join(files::TEXTURE_FALLBACK));
        env.stat_ok.push(working.join(files::EXPORT_PHYSICAL));
        env.stat_ok.push(working.join(files::EXPORT_BASE));
        env.writable.push(working.join(files::EXPORT_PHYSICAL));
        env.writable.push(working.join(files::EXPORT_BASE));
        // State 1; the state action succeeds → exit 0.
        assert_eq!(dispatch(&argv("migrate"), &paths(), &mut env), 0);
        // §9.6: no legacy folder is probed once the current pair qualifies.
        assert!(
            env.probes.iter().all(|p| p.starts_with("/base/5.0.0")),
            "probes: {:?}",
            env.probes
        );
        assert!(
            env.logs.iter().any(|l| l == "migration state 1"),
            "logs: {:?}",
            env.logs
        );
    }

    #[test]
    fn run_migrate_creation_probe_short_circuits_the_texture_probe() {
        let mut env = FakeEnv::new();
        // The gate passes (filter + both Mats), but the current pair still does not
        // qualify — the texture probe fails on the working folder — while the first
        // legacy tag's folder can create the export.
        gate_ready(&mut env);
        env.creatable.push(Path::new("/base").join("16021701"));
        // State 3; the state actions succeed → exit 0.
        assert_eq!(dispatch(&argv("migrate"), &paths(), &mut env), 0);
        // §9.6: the creation probe wins — the texture probe never runs for the folder
        // that could create the export (the earlier tags legitimately fail both probes
        // and keep the walk going).
        assert!(
            !env.probes
                .iter()
                .any(|p| p.to_string_lossy().contains("16021701")),
            "probes: {:?}",
            env.probes
        );
        assert!(
            env.logs.iter().any(|l| l == "migration state 3"),
            "logs: {:?}",
            env.logs
        );
    }

    #[test]
    fn export_chain_drives_the_four_operations() {
        let mut env = FakeEnv::new();
        gate_ready(&mut env);
        // The decoded command always exits 0 (U-MIG-3).
        assert_eq!(dispatch(&argv("export"), &paths(), &mut env), 0);
        let folder = Path::new("/base").join("5.0.0");
        assert_eq!(
            env.actions,
            vec![
                PlatformAction::LoadOldLibraries {
                    physical: folder.join(files::PHYSICAL),
                    base: folder.join(files::BASE),
                },
                PlatformAction::CreateExportLibraries {
                    physical: folder.join(files::EXPORT_PHYSICAL),
                    base: folder.join(files::EXPORT_BASE),
                },
                PlatformAction::CopyDefinitionsById {
                    ids: vec!["A".to_string(), "B".to_string(), "PhysMat".to_string()],
                    from: folder.clone(),
                    to: folder.clone(),
                },
                PlatformAction::CommitLibraries {
                    physical: folder.join(files::EXPORT_PHYSICAL),
                    base: folder.join(files::EXPORT_BASE),
                },
            ]
        );
    }

    #[test]
    fn export_gate_fails_before_any_action_when_the_filter_file_is_missing() {
        let mut env = FakeEnv::new();
        // filter_data stays None: the gate's filter read fails.
        assert_eq!(dispatch(&argv("export"), &paths(), &mut env), 1);
        // The gate fails before any platform action runs, and logs nothing (the gate's
        // failure paths are silent — U-MIG-6).
        assert!(env.actions.is_empty());
        assert!(env.logs.is_empty());
    }

    #[test]
    fn export_action_failures_never_change_the_exit_code() {
        let mut env = FakeEnv::new();
        gate_ready(&mut env);
        // Every operation would fail; the decoded contract keeps the exit code at 0.
        env.action_results = vec![
            Err(std::io::Error::other("load")),
            Err(std::io::Error::other("create")),
            Err(std::io::Error::other("copy")),
            Err(std::io::Error::other("commit")),
        ];
        assert_eq!(dispatch(&argv("export"), &paths(), &mut env), 0);
        // The chain aborts at the first failure: only the load ran.
        assert_eq!(env.actions.len(), 1);
    }

    #[test]
    fn migrate_history_unreadable_logs_verbatim_failure_and_exits_1() {
        struct Unreadable(FakeEnv);
        impl Env for Unreadable {
            fn file_exists(&mut self, path: &Path) -> bool {
                self.0.file_exists(path)
            }
            fn read_file(&mut self, _path: &Path) -> std::io::Result<Vec<u8>> {
                Err(std::io::Error::other("missing"))
            }
            fn log(&mut self, message: &str) {
                self.0.log(message)
            }
            fn spawn_worker(&mut self, i: &WorkerInvocation) -> Option<i32> {
                self.0.spawn_worker(i)
            }
            fn copy_favourites_file(&mut self, f: &Path, t: &Path) -> std::io::Result<()> {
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
            fn stat_ok(&mut self, p: &Path) -> bool {
                self.0.stat_ok(p)
            }
            fn open_for_writing(&mut self, p: &Path) -> bool {
                self.0.open_for_writing(p)
            }
            fn unload_library(&mut self, p: &Path) {
                self.0.unload_library(p)
            }
            fn clear_preferred_textures(&mut self) {
                self.0.clear_preferred_textures()
            }
            fn clear_opened_export_library(&mut self) {
                self.0.clear_opened_export_library()
            }
            fn creatable(&mut self, f: &Path) -> bool {
                self.0.creatable(f)
            }
            fn platform_action(&mut self, a: PlatformAction) -> std::io::Result<()> {
                self.0.platform_action(a)
            }
        }
        let mut env = Unreadable(FakeEnv::new());
        assert_eq!(dispatch(&argv("migratelib"), &paths(), &mut env), 1);
        // The verbatim line of the binary, including its "Faild" typo.
        assert!(
            env.0.logs.iter().any(|l| l == HISTORY_FAILURE_LINE),
            "logs: {:?}",
            env.0.logs
        );
        assert_eq!(HISTORY_FAILURE_LINE.len(), 35);
    }

    #[test]
    fn std_worker_drains_large_output_concurrently() {
        // A child that writes far more than the pipe buffer only completes if its output is
        // drained while the child is still running. Draining only after waiting (the old
        // behaviour) lets the child block on a full pipe and the wait time out instead.
        let script = "i=0; while [ $i -lt 14000 ]; do printf '0123456789abcdefghijklmnopqrstuvwxyz'; i=$((i+1)); done";
        let mut worker = StdWorker::new();
        worker
            .start("sh", &["-c".to_string(), script.to_string()])
            .expect("spawn sh");
        // 14000 * 36 bytes ≈ 504 KiB, past any pipe buffer, and under the capture bound.
        assert!(
            worker.wait_finished(10_000),
            "chatty child must not stall the wait"
        );
        let (stdout, _) = worker.read_all();
        assert_eq!(stdout.len(), 14000 * 36);
        assert_eq!(worker.exit_code(), Some(0));
    }

    #[test]
    fn std_worker_start_resets_previous_status() {
        let mut worker = StdWorker::new();
        worker
            .start("sh", &["-c".to_string(), "exit 0".to_string()])
            .expect("spawn");
        assert!(worker.wait_finished(10_000));
        worker.read_all();
        assert_eq!(worker.exit_code(), Some(0));
        // Reusing the wrapper must not carry the previous exit status into the next run.
        worker
            .start("sh", &["-c".to_string(), "exit 3".to_string()])
            .expect("spawn again");
        assert_eq!(worker.exit_code(), None, "status must reset on start");
        assert!(worker.wait_finished(10_000));
        worker.read_all();
        assert_eq!(worker.exit_code(), Some(3));
    }

    #[test]
    fn std_worker_kill_reaps_the_child() {
        let mut worker = StdWorker::new();
        worker
            .start("sh", &["-c".to_string(), "sleep 5".to_string()])
            .expect("spawn");
        // The child is still running, so a short wait times out.
        assert!(!worker.wait_finished(500));
        // Kill must not hang: it kills and reaps, so read_all returns and the wrapper can be
        // reused afterwards.
        worker.kill();
        let (_, _) = worker.read_all();
        worker
            .start("sh", &["-c".to_string(), "exit 0".to_string()])
            .expect("spawn after kill");
        assert!(worker.wait_finished(10_000));
        assert_eq!(worker.exit_code(), Some(0));
    }
}
