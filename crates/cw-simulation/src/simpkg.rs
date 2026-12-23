//! Simulation packages (ext §6.8): one archive that carries the working
//! models and studies a solve needs, and the runner that unpacks a package
//! and drives the solve phases over it.
//!
//! **Layout.** A package is a zip archive. At its root sits the manifest
//! ([`MANIFEST_FILE`]); each working model has a folder holding one archive
//! (named by the model's `file` entry) with the model file
//! ([`MODEL_ENTRY`]) and the study files.
//!
//! **Manifest.** Compact JSON (no whitespace, no trailing newline), UTF-8
//! without a byte-order mark, non-ASCII text written raw. Keys in this order:
//! `name`, `version` (the integer 1), `producer`, `workingModelFormat`
//! (`type`, `version`), `workingModels` (each: `uuid`, optional `studyUuid`,
//! `folder`, `file`, `pidScheme`, `name`, `studies` (each: `uuid`, `file`,
//! `name`, `type`)). The producer is [`PRODUCER_PREFIX`], a space and the
//! software version.
//!
//! **Writing** ([`write_package`]): the manifest first (a failure stops the
//! write), then each working model is written and zipped, its folder is
//! emptied except for the archive and the [`KEEP_ENTRY`] marker, and the
//! whole folder is zipped into the package.
//!
//! **Running** ([`run_package`]): the package is unpacked into the study's
//! folder inside the solve folder and the producer is logged; the solve
//! folder is cleaned (only the study folder, the volume and surface result
//! folders and entries whose name starts with [`DEBUG_PREFIX`] stay; every
//! delete is retried up to ten times and a final failure aborts); the phases
//! run in order (regularization, contact generation where supported,
//! meshing, solving, refinement); unless the run was interrupted the results
//! are packaged; the finalizer runs with a two-minute limit; and the study
//! folder is deleted unless the caller asked to keep it.

use std::fs;
use std::path::{Path, PathBuf};
use std::time::{Duration, Instant};

use cw_zip::ZipArchive;
use cw_zip::layout::ArchiveBuilder;
use cw_zip::write::WriterOptions;

use crate::error::{ErrorCode, SimError};
use crate::json::{self, Json};

/// The manifest's file name at the package root.
pub const MANIFEST_FILE: &str = "manifest.json";
/// The manifest's `name` value.
pub const MANIFEST_NAME: &str = "simulation-package";
/// The manifest format version.
pub const MANIFEST_VERSION: i64 = 1;
/// The producer prefix (the version string follows after a space).
pub const PRODUCER_PREFIX: &str = "caddywompus-simulation";
/// The only PID scheme a runnable package may use.
pub const GLOBAL_PID_SCHEME: &str = "global";
/// The model file inside a working model's archive.
pub const MODEL_ENTRY: &str = "model.bin";
/// The marker the writer leaves in each emptied working-model folder.
pub const KEEP_ENTRY: &str = ".keep";
/// The volume result folder in the solve folder.
pub const VOLUME_FOLDER: &str = "volume";
/// The surface result folder in the solve folder.
pub const SURFACE_FOLDER: &str = "surface";
/// The packaged volume results.
pub const VOLUME_ZIP: &str = "volume.zip";
/// The packaged surface (geometry) results.
pub const GEOMETRY_ZIP: &str = "geometry.zip";
/// Solve-folder entries with this prefix survive the cleaning.
pub const DEBUG_PREFIX: &str = "debug";
/// How often one delete is tried before the cleaning gives up.
pub const DELETE_ATTEMPTS: usize = 10;
/// How long the finalizer may run before it is stopped.
pub const FINALIZER_TIMEOUT: Duration = Duration::from_secs(120);
/// An interrupt younger than this is "recent" (cancellation state 1).
pub const RECENT_INTERRUPT: Duration = Duration::from_secs(60);

fn failed(message: impl Into<String>) -> SimError {
    SimError::new(ErrorCode::OperationFailed, message)
}

fn bad_input(message: impl Into<String>) -> SimError {
    SimError::new(ErrorCode::BadApiCall, message)
}

// -- the manifest -----------------------------------------------------------------------

/// One study of a working model.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct PackageStudy {
    /// The study id.
    pub uuid: String,
    /// The study file inside the model archive.
    pub file: String,
    /// The display name.
    pub name: String,
    /// The study type name.
    pub study_type: String,
}

/// One working model of the package.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct WorkingModel {
    /// The model id.
    pub uuid: String,
    /// The study the model was written for, when there is one.
    pub study_uuid: Option<String>,
    /// The model's folder in the package.
    pub folder: String,
    /// The model archive's file name inside the folder.
    pub file: String,
    /// How part ids are numbered ([`GLOBAL_PID_SCHEME`] to be runnable).
    pub pid_scheme: String,
    /// The display name.
    pub name: String,
    /// The studies of the model.
    pub studies: Vec<PackageStudy>,
}

/// The package manifest.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Manifest {
    /// The package name ([`MANIFEST_NAME`]).
    pub name: String,
    /// The format version ([`MANIFEST_VERSION`]).
    pub version: i64,
    /// [`PRODUCER_PREFIX`], a space and the software version.
    pub producer: String,
    /// The working-model format type.
    pub format_type: String,
    /// The working-model format version.
    pub format_version: i64,
    /// The working models.
    pub working_models: Vec<WorkingModel>,
}

impl Manifest {
    /// A manifest written by this software.
    #[must_use]
    pub fn new(format_type: &str, format_version: i64, working_models: Vec<WorkingModel>) -> Self {
        Self {
            name: MANIFEST_NAME.to_owned(),
            version: MANIFEST_VERSION,
            producer: format!("{PRODUCER_PREFIX} {}", env!("CARGO_PKG_VERSION")),
            format_type: format_type.to_owned(),
            format_version,
            working_models,
        }
    }

    /// The manifest text: compact JSON in the fixed key order.
    #[must_use]
    pub fn to_text(&self) -> String {
        let models = self
            .working_models
            .iter()
            .map(|m| {
                let mut members = vec![("uuid".to_owned(), Json::string(&m.uuid))];
                if let Some(study) = &m.study_uuid {
                    members.push(("studyUuid".to_owned(), Json::string(study)));
                }
                members.extend([
                    ("folder".to_owned(), Json::string(&m.folder)),
                    ("file".to_owned(), Json::string(&m.file)),
                    ("pidScheme".to_owned(), Json::string(&m.pid_scheme)),
                    ("name".to_owned(), Json::string(&m.name)),
                    (
                        "studies".to_owned(),
                        Json::Array(
                            m.studies
                                .iter()
                                .map(|s| {
                                    Json::Object(vec![
                                        ("uuid".to_owned(), Json::string(&s.uuid)),
                                        ("file".to_owned(), Json::string(&s.file)),
                                        ("name".to_owned(), Json::string(&s.name)),
                                        ("type".to_owned(), Json::string(&s.study_type)),
                                    ])
                                })
                                .collect(),
                        ),
                    ),
                ]);
                Json::Object(members)
            })
            .collect();
        json::to_text(&Json::Object(vec![
            ("name".to_owned(), Json::string(&self.name)),
            ("version".to_owned(), Json::integer(self.version)),
            ("producer".to_owned(), Json::string(&self.producer)),
            (
                "workingModelFormat".to_owned(),
                Json::Object(vec![
                    ("type".to_owned(), Json::string(&self.format_type)),
                    ("version".to_owned(), Json::integer(self.format_version)),
                ]),
            ),
            ("workingModels".to_owned(), Json::Array(models)),
        ]))
    }

    /// Parses and validates a manifest: every required key present with the
    /// right type and the version equal to [`MANIFEST_VERSION`].
    ///
    /// # Errors
    /// Code 3 when the text is not JSON or breaks the schema.
    pub fn parse(text: &str) -> Result<Self, SimError> {
        let root = json::parse(text.strip_prefix('\u{feff}').unwrap_or(text))
            .map_err(|_| bad_input("the package manifest is not valid JSON"))?;
        let text_of = |v: &Json, key: &str| -> Result<String, SimError> {
            v.get(key)
                .and_then(Json::text)
                .ok_or_else(|| bad_input(format!("the package manifest lacks the text \"{key}\"")))
        };
        let int_of = |v: &Json, key: &str| -> Result<i64, SimError> {
            v.get(key).and_then(Json::as_i64).ok_or_else(|| {
                bad_input(format!("the package manifest lacks the integer \"{key}\""))
            })
        };
        let version = int_of(&root, "version")?;
        if version != MANIFEST_VERSION {
            return Err(bad_input(format!(
                "package manifest version {version} is not supported"
            )));
        }
        let format = root
            .get("workingModelFormat")
            .ok_or_else(|| bad_input("the package manifest lacks the working-model format"))?;
        let models = root
            .get("workingModels")
            .and_then(Json::as_array)
            .ok_or_else(|| bad_input("the package manifest lacks the working models"))?;
        let mut working_models = Vec::with_capacity(models.len());
        for m in models {
            let studies = m
                .get("studies")
                .and_then(Json::as_array)
                .ok_or_else(|| bad_input("a working model lacks its studies"))?
                .iter()
                .map(|s| {
                    Ok(PackageStudy {
                        uuid: text_of(s, "uuid")?,
                        file: text_of(s, "file")?,
                        name: text_of(s, "name")?,
                        study_type: text_of(s, "type")?,
                    })
                })
                .collect::<Result<Vec<_>, SimError>>()?;
            let study_uuid = match m.get("studyUuid") {
                None => None,
                Some(v) => Some(
                    v.text()
                        .ok_or_else(|| bad_input("a working model's study id is not text"))?,
                ),
            };
            working_models.push(WorkingModel {
                uuid: text_of(m, "uuid")?,
                study_uuid,
                folder: text_of(m, "folder")?,
                file: text_of(m, "file")?,
                pid_scheme: text_of(m, "pidScheme")?,
                name: text_of(m, "name")?,
                studies,
            });
        }
        Ok(Self {
            name: text_of(&root, "name")?,
            version,
            producer: text_of(&root, "producer")?,
            format_type: text_of(format, "type")?,
            format_version: int_of(format, "version")?,
            working_models,
        })
    }

    /// The working model and study to run. A given study must be listed and
    /// its model must use the global PID scheme; without one the package must
    /// hold exactly one study.
    ///
    /// # Errors
    /// Code 3 when the study cannot be chosen.
    pub fn select_study(
        &self,
        study_uuid: Option<&str>,
    ) -> Result<(&WorkingModel, &PackageStudy), SimError> {
        let all = self
            .working_models
            .iter()
            .flat_map(|m| m.studies.iter().map(move |s| (m, s)));
        let chosen = match study_uuid {
            Some(uuid) => all
                .clone()
                .find(|(_, s)| s.uuid == uuid)
                .ok_or_else(|| bad_input(format!("study {uuid} is not in the package")))?,
            None => {
                let studies: Vec<_> = all.collect();
                match studies.as_slice() {
                    [one] => *one,
                    [] => return Err(bad_input("the package holds no study")),
                    _ => {
                        return Err(bad_input(
                            "the package holds several studies and none was chosen",
                        ));
                    }
                }
            }
        };
        if chosen.0.pid_scheme != GLOBAL_PID_SCHEME {
            return Err(bad_input(
                "the working model does not use the global PID scheme",
            ));
        }
        Ok(chosen)
    }
}

// -- writing ----------------------------------------------------------------------------

/// The content of one working model: the model file and the study files.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ModelContent {
    /// The model file bytes ([`MODEL_ENTRY`] in the archive).
    pub model: Vec<u8>,
    /// The study files, by the names the manifest lists.
    pub studies: Vec<(String, Vec<u8>)>,
}

/// Zips the files of `folder` (recursively, `/`-separated names relative to
/// the folder) into `target`.
fn zip_folder(folder: &Path, target: &Path) -> Result<(), SimError> {
    let mut files: Vec<(String, Vec<u8>)> = Vec::new();
    collect_files(folder, "", &mut files)?;
    let mut builder = ArchiveBuilder::new();
    for (name, data) in &files {
        builder
            .add_file(name, data)
            .map_err(|e| failed(format!("cannot add {name} to the archive: {e}")))?;
    }
    let bytes = builder
        .to_vec(WriterOptions::default())
        .map_err(|e| failed(format!("cannot build the archive: {e}")))?;
    fs::write(target, bytes).map_err(|e| failed(format!("cannot write {}: {e}", target.display())))
}

fn collect_files(
    dir: &Path,
    prefix: &str,
    out: &mut Vec<(String, Vec<u8>)>,
) -> Result<(), SimError> {
    let mut entries: Vec<_> = fs::read_dir(dir)
        .map_err(|e| failed(format!("cannot list {}: {e}", dir.display())))?
        .filter_map(Result::ok)
        .collect();
    entries.sort_by_key(fs::DirEntry::file_name);
    for entry in entries {
        let name = entry.file_name().to_string_lossy().into_owned();
        let path = entry.path();
        let relative = if prefix.is_empty() {
            name
        } else {
            format!("{prefix}/{name}")
        };
        if path.is_dir() {
            collect_files(&path, &relative, out)?;
        } else {
            let data = fs::read(&path)
                .map_err(|e| failed(format!("cannot read {}: {e}", path.display())))?;
            out.push((relative, data));
        }
    }
    Ok(())
}

/// Writes the package: the manifest, then each working model (written,
/// zipped, its folder emptied but for the archive and [`KEEP_ENTRY`]), then
/// the whole staging folder zipped into `package`.
///
/// # Errors
/// Code 3 when the contents do not match the manifest; code 5 when a file
/// cannot be written.
pub fn write_package(
    manifest: &Manifest,
    contents: &[ModelContent],
    staging: &Path,
    package: &Path,
) -> Result<(), SimError> {
    if contents.len() != manifest.working_models.len() {
        return Err(bad_input("every working model needs its content"));
    }
    fs::create_dir_all(staging)
        .map_err(|e| failed(format!("cannot create {}: {e}", staging.display())))?;
    fs::write(staging.join(MANIFEST_FILE), manifest.to_text())
        .map_err(|e| failed(format!("cannot write the package manifest: {e}")))?;
    for (model, content) in manifest.working_models.iter().zip(contents) {
        let folder = staging.join(&model.folder);
        let files = folder.join("files");
        fs::create_dir_all(&files)
            .map_err(|e| failed(format!("cannot create {}: {e}", files.display())))?;
        fs::write(files.join(MODEL_ENTRY), &content.model)
            .map_err(|e| failed(format!("cannot write the model file: {e}")))?;
        for (name, data) in &content.studies {
            fs::write(files.join(name), data)
                .map_err(|e| failed(format!("cannot write study file {name}: {e}")))?;
        }
        let archive = folder.join(&model.file);
        zip_folder(&files, &archive)?;
        for entry in fs::read_dir(&folder)
            .map_err(|e| failed(format!("cannot list {}: {e}", folder.display())))?
            .filter_map(Result::ok)
        {
            let path = entry.path();
            if path == archive {
                continue;
            }
            remove_path(&path)?;
        }
        fs::write(folder.join(KEEP_ENTRY), b"")
            .map_err(|e| failed(format!("cannot write the folder marker: {e}")))?;
    }
    zip_folder(staging, package)
}

fn remove_path(path: &Path) -> Result<(), SimError> {
    let result = if path.is_dir() {
        fs::remove_dir_all(path)
    } else {
        fs::remove_file(path)
    };
    result.map_err(|e| failed(format!("cannot delete {}: {e}", path.display())))
}

// -- running ----------------------------------------------------------------------------

/// The solve phases, in run order.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Phase {
    /// Geometry regularization.
    Regularization,
    /// Automatic contact generation.
    ContactGeneration,
    /// Meshing.
    Meshing,
    /// The solve.
    Solving,
    /// Adaptive refinement passes.
    Refinement,
}

impl Phase {
    /// The phases in run order.
    pub const ALL: [Self; 5] = [
        Self::Regularization,
        Self::ContactGeneration,
        Self::Meshing,
        Self::Solving,
        Self::Refinement,
    ];
}

/// Where a run failed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FailurePhase {
    /// Not known.
    Unknown,
    /// Not yet set.
    Default,
    /// The run succeeded.
    Success,
    /// Outside the phases.
    Other,
    /// In regularization.
    Regularization,
    /// In contact generation.
    ContactGeneration,
    /// In meshing.
    Meshing,
    /// The job was refused by a job limit.
    JobLimiter,
    /// In the solve.
    Solving,
    /// In refinement.
    Refinement,
    /// While packaging the results.
    ResultsPackaging,
}

impl From<Phase> for FailurePhase {
    fn from(p: Phase) -> Self {
        match p {
            Phase::Regularization => Self::Regularization,
            Phase::ContactGeneration => Self::ContactGeneration,
            Phase::Meshing => Self::Meshing,
            Phase::Solving => Self::Solving,
            Phase::Refinement => Self::Refinement,
        }
    }
}

/// How the finalizer ended.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FinalizerStatus {
    /// The run was cancelled.
    Cancelled,
    /// The run finished.
    Done,
    /// The run failed.
    Failed,
}

/// What one phase reports.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PhaseOutcome {
    /// The phase finished.
    Done,
    /// The phase failed; the solver exit code when it ran one.
    Failed(Option<i32>),
    /// The solver crashed.
    Crashed(Option<i32>),
}

/// The interrupt state of a run: an interrupt records its time, and an
/// automatic-cancellation alarm acts as an interrupt once it expires.
#[derive(Debug, Clone)]
pub struct Cancellation {
    started: Instant,
    interrupted_at: Option<Instant>,
    alarm: Option<Duration>,
}

impl Cancellation {
    /// A run started now with an alarm after `alarm_seconds` (0: no alarm).
    #[must_use]
    pub fn new(alarm_seconds: u32) -> Self {
        Self {
            started: Instant::now(),
            interrupted_at: None,
            alarm: (alarm_seconds != 0).then(|| Duration::from_secs(u64::from(alarm_seconds))),
        }
    }

    /// Records an interrupt (the first one counts).
    pub fn interrupt(&mut self) {
        self.interrupted_at.get_or_insert_with(Instant::now);
    }

    /// Whether the run is interrupted (by a call or by the alarm).
    #[must_use]
    pub fn is_interrupted(&self) -> bool {
        self.interrupted_at.is_some() || self.alarm.is_some_and(|a| self.started.elapsed() >= a)
    }

    /// The interrupt state: 0 none, 1 interrupted under a minute ago, 2
    /// interrupted earlier.
    #[must_use]
    pub fn state(&self) -> u8 {
        let at = match (self.interrupted_at, self.alarm) {
            (Some(at), _) => at,
            (None, Some(a)) if self.started.elapsed() >= a => self.started + a,
            _ => return 0,
        };
        if at.elapsed() < RECENT_INTERRUPT {
            1
        } else {
            2
        }
    }
}

/// The work a run delegates: the phases and the finalizer.
pub trait PackagePhases {
    /// Whether the study type generates contacts.
    fn supports_contacts(&self) -> bool;
    /// Runs one phase in the study folder.
    fn run(&mut self, phase: Phase, study_folder: &Path, cancel: &mut Cancellation)
    -> PhaseOutcome;
    /// Runs the finalizer for the given status; false when it failed or did
    /// not finish within `timeout` (it is then stopped).
    fn finalize(&mut self, status: FinalizerStatus, timeout: Duration) -> bool;
}

/// The run options.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct RunOptions {
    /// The study to run; required when the package holds several.
    pub study_uuid: Option<String>,
    /// Whether the results are packaged into the volume and geometry zips.
    pub zip_output: bool,
    /// Whether the finalizer runs.
    pub finalize: bool,
    /// The automatic-cancellation alarm in seconds (0: off).
    pub auto_cancel_seconds: u32,
    /// Whether the study folder is kept after the run.
    pub keep_study_folder: bool,
}

/// The outcome of a run.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ExecutionResult {
    /// Whether the run succeeded (a cancelled run counts as a success).
    pub success: bool,
    /// The assertions the solver reported.
    pub assert_count: u32,
    /// The bug alerts the solver reported.
    pub bug_alert_count: u32,
    /// How the finalizer ended (`None` when it did not run).
    pub finalizer: Option<FinalizerStatus>,
    /// Where the run failed ([`FailurePhase::Success`] on success).
    pub failure_phase: FailurePhase,
    /// Whether the solver crashed.
    pub crashed: bool,
    /// Whether the run was cancelled.
    pub cancelled: bool,
    /// The solver exit code, when a phase reported one.
    pub exit_code: Option<i32>,
    /// Whether the finalizer failed.
    pub finalizer_failed: bool,
    /// How long each phase that ran took.
    pub durations: Vec<(Phase, Duration)>,
}

/// The study folder a run unpacks into.
#[must_use]
pub fn study_folder(solve_folder: &Path, study_uuid: &str) -> PathBuf {
    solve_folder.join(study_uuid)
}

/// Deletes everything in the solve folder except the study folder, the
/// result folders and debug entries; each delete is tried up to
/// [`DELETE_ATTEMPTS`] times.
fn clean_solve_folder(solve_folder: &Path, study_entry: &str) -> Result<(), SimError> {
    let entries = fs::read_dir(solve_folder)
        .map_err(|e| failed(format!("cannot list {}: {e}", solve_folder.display())))?;
    for entry in entries.filter_map(Result::ok) {
        let name = entry.file_name().to_string_lossy().into_owned();
        if name == study_entry
            || name == VOLUME_FOLDER
            || name == SURFACE_FOLDER
            || name.starts_with(DEBUG_PREFIX)
        {
            continue;
        }
        let path = entry.path();
        let mut last = None;
        for _ in 0..DELETE_ATTEMPTS {
            match remove_path(&path) {
                Ok(()) => {
                    last = None;
                    break;
                }
                Err(e) => last = Some(e),
            }
        }
        if let Some(e) = last {
            return Err(e);
        }
    }
    Ok(())
}

/// Unpacks an archive into `target`.
fn unzip_into(bytes: &[u8], target: &Path) -> Result<(), SimError> {
    let archive =
        ZipArchive::new(bytes).map_err(|e| failed(format!("cannot read the archive: {e}")))?;
    for entry in archive.entries() {
        let name = entry.decoded_name().into_owned();
        if name.split('/').any(|part| part == "..") || name.starts_with('/') {
            return Err(failed(format!("archive entry {name} leaves its folder")));
        }
        let path = target.join(&name);
        if entry.is_dir() {
            fs::create_dir_all(&path)
                .map_err(|e| failed(format!("cannot create {}: {e}", path.display())))?;
            continue;
        }
        if let Some(parent) = path.parent() {
            fs::create_dir_all(parent)
                .map_err(|e| failed(format!("cannot create {}: {e}", parent.display())))?;
        }
        let data = archive
            .read(entry)
            .map_err(|e| failed(format!("cannot extract {name}: {e}")))?;
        fs::write(&path, &data)
            .map_err(|e| failed(format!("cannot write {}: {e}", path.display())))?;
    }
    Ok(())
}

/// Packages one result folder into a zip (an existing zip is deleted
/// first). Two files whose names differ only in case fail the packaging.
fn package_results(folder: &Path, target: &Path) -> Result<(), SimError> {
    if target.exists() {
        remove_path(target)?;
    }
    if !folder.is_dir() {
        return Ok(());
    }
    let mut files = Vec::new();
    collect_files(folder, "", &mut files)?;
    let mut seen = std::collections::BTreeSet::new();
    for (name, _) in &files {
        if !seen.insert(name.to_lowercase()) {
            return Err(failed(format!("result files collide by case: {name}")));
        }
    }
    zip_folder(folder, target)
}

/// Runs a package: unpack, clean, phases, packaging, finalizer, cleanup (see
/// the module notes). The log receives the producer line.
///
/// # Errors
/// Code 3 when the package or its manifest is unusable or the study cannot be
/// chosen; code 5 when the solve folder cannot be prepared. Phase failures are
/// reported in the result, not as errors.
pub fn run_package(
    package: &[u8],
    solve_folder: &Path,
    options: &RunOptions,
    phases: &mut dyn PackagePhases,
    log: &mut Vec<String>,
) -> Result<ExecutionResult, SimError> {
    let archive =
        ZipArchive::new(package).map_err(|_| bad_input("the package is not an archive"))?;
    let manifest_entry = archive
        .by_name(MANIFEST_FILE)
        .ok_or_else(|| bad_input("the package has no manifest"))?;
    let manifest_bytes = archive
        .read(manifest_entry)
        .map_err(|_| bad_input("the package manifest cannot be read"))?;
    let manifest_text = std::str::from_utf8(&manifest_bytes)
        .map_err(|_| bad_input("the package manifest is not UTF-8"))?;
    let manifest = Manifest::parse(manifest_text)?;
    let (model, study) = manifest.select_study(options.study_uuid.as_deref())?;
    let study_entry = study.uuid.clone();
    let folder = study_folder(solve_folder, &study_entry);
    fs::create_dir_all(&folder)
        .map_err(|e| failed(format!("cannot create {}: {e}", folder.display())))?;
    unzip_into(package, &folder)?;
    let model_archive = folder.join(&model.folder).join(&model.file);
    let model_bytes = fs::read(&model_archive).map_err(|_| {
        bad_input(format!(
            "the working model archive {} is missing",
            model.file
        ))
    })?;
    unzip_into(&model_bytes, &folder.join(&model.folder))?;
    log.push(format!("package producer: {}", manifest.producer));
    clean_solve_folder(solve_folder, &study_entry)?;

    let mut cancel = Cancellation::new(options.auto_cancel_seconds);
    let mut result = ExecutionResult {
        success: true,
        assert_count: 0,
        bug_alert_count: 0,
        finalizer: None,
        failure_phase: FailurePhase::Default,
        crashed: false,
        cancelled: false,
        exit_code: None,
        finalizer_failed: false,
        durations: Vec::new(),
    };
    for phase in Phase::ALL {
        if cancel.is_interrupted() {
            break;
        }
        if phase == Phase::ContactGeneration && !phases.supports_contacts() {
            continue;
        }
        let started = Instant::now();
        let outcome = phases.run(phase, &folder, &mut cancel);
        result.durations.push((phase, started.elapsed()));
        match outcome {
            PhaseOutcome::Done => {}
            PhaseOutcome::Failed(code) | PhaseOutcome::Crashed(code) => {
                result.success = false;
                result.crashed = matches!(outcome, PhaseOutcome::Crashed(_));
                result.exit_code = code;
                result.failure_phase = phase.into();
                break;
            }
        }
    }
    result.cancelled = cancel.is_interrupted();
    if result.cancelled {
        result.success = true;
    } else if result.success && options.zip_output {
        let packaged = package_results(
            &solve_folder.join(VOLUME_FOLDER),
            &solve_folder.join(VOLUME_ZIP),
        )
        .and_then(|()| {
            package_results(
                &solve_folder.join(SURFACE_FOLDER),
                &solve_folder.join(GEOMETRY_ZIP),
            )
        });
        if packaged.is_err() {
            result.success = false;
            result.failure_phase = FailurePhase::ResultsPackaging;
        }
    }
    if result.success && !result.cancelled {
        result.failure_phase = FailurePhase::Success;
    }
    if options.finalize {
        let status = if result.cancelled {
            FinalizerStatus::Cancelled
        } else if result.success {
            FinalizerStatus::Done
        } else {
            FinalizerStatus::Failed
        };
        result.finalizer = Some(status);
        result.finalizer_failed = !phases.finalize(status, FINALIZER_TIMEOUT);
    }
    if !options.keep_study_folder {
        let _ = fs::remove_dir_all(&folder);
    }
    Ok(result)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn scratch(name: &str) -> PathBuf {
        let dir = std::env::temp_dir().join(format!("cw-simpkg-{}-{name}", std::process::id()));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).unwrap();
        dir
    }

    fn manifest(studies: usize) -> Manifest {
        Manifest::new(
            "cw-model",
            3,
            vec![WorkingModel {
                uuid: "m1".to_owned(),
                study_uuid: Some("s1".to_owned()),
                folder: "model1".to_owned(),
                file: "model1.zip".to_owned(),
                pid_scheme: GLOBAL_PID_SCHEME.to_owned(),
                name: "Bracket ä".to_owned(),
                studies: (1..=studies)
                    .map(|i| PackageStudy {
                        uuid: format!("s{i}"),
                        file: format!("s{i}.json"),
                        name: format!("Study {i}"),
                        study_type: "staticStress".to_owned(),
                    })
                    .collect(),
            }],
        )
    }

    #[test]
    fn manifest_text_is_compact_ordered_and_raw_utf8() {
        let text = manifest(1).to_text();
        assert!(text.starts_with(&format!(
            "{{\"name\":\"{MANIFEST_NAME}\",\"version\":1,\"producer\":\"{PRODUCER_PREFIX} "
        )));
        assert!(text.contains(
            "\"workingModelFormat\":{\"type\":\"cw-model\",\"version\":3},\"workingModels\":[{\"uuid\":\"m1\",\"studyUuid\":\"s1\",\"folder\":\"model1\""
        ));
        assert!(text.contains("Bracket ä"));
        assert!(!text.contains(' ') || text.matches(' ').count() == 3);
        assert!(!text.ends_with('\n'));
        assert_eq!(Manifest::parse(&text).unwrap(), manifest(1));
    }

    #[test]
    fn manifest_schema_and_study_choice() {
        assert!(Manifest::parse("{").is_err());
        let wrong = manifest(1)
            .to_text()
            .replace("\"version\":1,", "\"version\":2,");
        assert!(Manifest::parse(&wrong).is_err());
        let m = manifest(2);
        assert!(m.select_study(None).is_err());
        assert_eq!(m.select_study(Some("s2")).unwrap().1.uuid, "s2");
        assert!(m.select_study(Some("s9")).is_err());
        let mut local = manifest(1);
        local.working_models[0].pid_scheme = "local".to_owned();
        assert!(local.select_study(None).is_err());
        assert_eq!(manifest(1).select_study(None).unwrap().1.uuid, "s1");
    }

    #[test]
    fn cancellation_states() {
        let mut c = Cancellation::new(0);
        assert_eq!(c.state(), 0);
        assert!(!c.is_interrupted());
        c.interrupt();
        assert!(c.is_interrupted());
        assert_eq!(c.state(), 1);
    }

    struct Script {
        contacts: bool,
        fail_at: Option<Phase>,
        interrupt_at: Option<Phase>,
        ran: Vec<Phase>,
        finalized: Option<FinalizerStatus>,
    }

    impl PackagePhases for Script {
        fn supports_contacts(&self) -> bool {
            self.contacts
        }
        fn run(&mut self, phase: Phase, folder: &Path, cancel: &mut Cancellation) -> PhaseOutcome {
            assert!(folder.join("model1").join(MODEL_ENTRY).is_file());
            self.ran.push(phase);
            if self.interrupt_at == Some(phase) {
                cancel.interrupt();
            }
            if self.fail_at == Some(phase) {
                PhaseOutcome::Failed(Some(4))
            } else {
                PhaseOutcome::Done
            }
        }
        fn finalize(&mut self, status: FinalizerStatus, _timeout: Duration) -> bool {
            self.finalized = Some(status);
            true
        }
    }

    fn package_bytes(dir: &Path) -> Vec<u8> {
        let content = ModelContent {
            model: b"model".to_vec(),
            studies: vec![("s1.json".to_owned(), b"{}".to_vec())],
        };
        let staging = dir.join("staging");
        let package = dir.join("job.pkg");
        write_package(&manifest(1), &[content], &staging, &package).unwrap();
        // The model folder keeps only the archive and the marker.
        let mut left: Vec<String> = fs::read_dir(staging.join("model1"))
            .unwrap()
            .map(|e| e.unwrap().file_name().to_string_lossy().into_owned())
            .collect();
        left.sort();
        assert_eq!(left, [KEEP_ENTRY, "model1.zip"]);
        fs::read(package).unwrap()
    }

    #[test]
    fn a_run_cleans_runs_the_phases_packages_and_finalizes() {
        let dir = scratch("run");
        let bytes = package_bytes(&dir);
        let solve = dir.join("solve");
        fs::create_dir_all(solve.join(VOLUME_FOLDER)).unwrap();
        fs::write(solve.join(VOLUME_FOLDER).join("u.dat"), b"1").unwrap();
        fs::write(solve.join("stale.log"), b"old").unwrap();
        fs::write(solve.join("debug-keep.txt"), b"keep").unwrap();
        let mut script = Script {
            contacts: false,
            fail_at: None,
            interrupt_at: None,
            ran: Vec::new(),
            finalized: None,
        };
        let options = RunOptions {
            zip_output: true,
            finalize: true,
            ..RunOptions::default()
        };
        let mut log = Vec::new();
        let result = run_package(&bytes, &solve, &options, &mut script, &mut log).unwrap();
        assert!(result.success);
        assert_eq!(result.failure_phase, FailurePhase::Success);
        assert_eq!(
            script.ran,
            [
                Phase::Regularization,
                Phase::Meshing,
                Phase::Solving,
                Phase::Refinement
            ]
        );
        assert_eq!(script.finalized, Some(FinalizerStatus::Done));
        assert!(log[0].starts_with("package producer: caddywompus-simulation "));
        assert!(!solve.join("stale.log").exists());
        assert!(solve.join("debug-keep.txt").exists());
        assert!(solve.join(VOLUME_ZIP).is_file());
        assert!(!study_folder(&solve, "s1").exists());
        fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn failures_and_interrupts() {
        let dir = scratch("fail");
        let bytes = package_bytes(&dir);
        let solve = dir.join("solve");
        fs::create_dir_all(&solve).unwrap();
        let mut script = Script {
            contacts: true,
            fail_at: Some(Phase::Meshing),
            interrupt_at: None,
            ran: Vec::new(),
            finalized: None,
        };
        let options = RunOptions {
            finalize: true,
            keep_study_folder: true,
            ..RunOptions::default()
        };
        let result = run_package(&bytes, &solve, &options, &mut script, &mut Vec::new()).unwrap();
        assert!(!result.success);
        assert_eq!(result.failure_phase, FailurePhase::Meshing);
        assert_eq!(result.exit_code, Some(4));
        assert_eq!(script.finalized, Some(FinalizerStatus::Failed));
        assert!(study_folder(&solve, "s1").exists());
        // An interrupt stops the phases and counts as a success.
        let mut script = Script {
            contacts: true,
            fail_at: None,
            interrupt_at: Some(Phase::Solving),
            ran: Vec::new(),
            finalized: None,
        };
        let result = run_package(&bytes, &solve, &options, &mut script, &mut Vec::new()).unwrap();
        assert!(result.success && result.cancelled);
        assert_eq!(script.ran.last(), Some(&Phase::Solving));
        assert_eq!(script.finalized, Some(FinalizerStatus::Cancelled));
        fs::remove_dir_all(&dir).unwrap();
    }
}
