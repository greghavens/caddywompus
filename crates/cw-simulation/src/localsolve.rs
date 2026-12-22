//! The local solve pipeline (§6): the solve folder, the job XML, the
//! command line, the solver spawn, the progress pipe, the error file and
//! the results attachment.
//!
//! [`Studies::solve`] and [`Studies::generate_mesh`] (§5.2) hand the study
//! to this module once the §5.2 checks pass and a [`LocalSolver`] is
//! configured: a fresh solve folder is created, the six job XML files of
//! the §6.1 controller are written by the writers of [`crate::jobxml`],
//! the command line is built per ext §6.2, the solver is spawned with
//! [`std::process::Command`], the progress pipe is read frame by frame
//! (ext §6.5) and the error file is parsed when present on exit
//! (ext §6.4). The outcome drives the study's result/mesh state, the solve
//! details and the last-solve time, and the §7.2 result files are attached
//! to the study's mesh database.
//!
//! # Port fixtures
//!
//! * The solve folder is created under [`std::env::temp_dir`], named by
//!   the process id and a per-process sequence (the spec fixes no location);
//!   it is kept after the run.
//! * `/ind:` carries the pipe's two file descriptors as the parent sees
//!   them, the write side second (ext §6.2 leaves which side writes open —
//!   U-15); the writer end is wired to the child's stdout, so the pipe
//!   reaches EOF when the child exits.
//! * Stage flags (ext §6.2 step 5 leaves the controller's set open): the
//!   solve run passes `/breps /contacts /meshes /results`, the meshing run
//!   `/breps /contacts /meshes`; both pass `/meshoutput:3` (step 9).
//! * Progress messages are the wide-string frames (ids 2, 11, 12, 16, 17 —
//!   ext §6.5 leaves the id meanings open), at log severity; a malformed
//!   frame stops the reading (advisory, non-fatal).
//! * Results attachment (§7.1/§7.2): `0.msh` becomes a mesh fragment blob,
//!   `0.res` a values fragment blob, `summary.xml` the solver summary and
//!   `meshManifest.xml` the mesh details; the light files and the other
//!   outputs are not attached (their layouts are open U-14).
//! * A failed run is recorded as the document's last error with code 5
//!   (OperationFailed) and the failure messages joined with "; "; the failed
//!   future carries the same text.
//! * The solve-details timestamp label is the empty string (the port has no
//!   locale or time-zone display).

use std::io::{BufReader, Read};
use std::os::fd::{AsFd, AsRawFd};
use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};
use std::sync::atomic::{AtomicU64, Ordering};

use crate::document::Simulations;
use crate::enums::{SolveDetailsMessageSeverities, StudyMeshStates, StudyResultStates};
use crate::errfile::{ErrorEntry, ErrorKind};
use crate::error::{ErrorCode, SimError};
use crate::jobxml;
use crate::progress::{self, Frame, PayloadShape};
use crate::study::{SolveDetails, SolveDetailsMessage, StudyFuture};

/// The error file name (ext §6.3/§6.4).
pub const ERROR_FILE: &str = "feacsErrors.xml";

/// The local solver configuration (§6.1): the executable the local solve
/// pipeline spawns. A document without one refuses [`Studies::solve`] and
/// [`Studies::generate_mesh`] with code 3 and changes nothing.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct LocalSolver {
    executable: PathBuf,
}

impl LocalSolver {
    /// A solver running the executable at `executable`.
    #[must_use]
    pub fn new(executable: impl Into<PathBuf>) -> Self {
        Self {
            executable: executable.into(),
        }
    }

    /// The solver executable.
    #[must_use]
    pub fn executable(&self) -> &Path {
        &self.executable
    }
}

/// Creates the next solve folder: a fresh directory under
/// [`std::env::temp_dir`], named by the process id and a per-process
/// sequence so concurrent runs never share one.
fn create_solve_folder() -> std::io::Result<PathBuf> {
    static SEQ: AtomicU64 = AtomicU64::new(0);
    let seq = SEQ.fetch_add(1, Ordering::Relaxed);
    let folder =
        std::env::temp_dir().join(format!("cw-simulation-solve-{}-{seq}", std::process::id()));
    std::fs::create_dir_all(&folder)?;
    Ok(folder)
}

/// Writes the six job XML files of the §6.1 controller into `folder`. The
/// file names are the literals of [`jobxml`]; `modelAttribs.xml` gets the
/// solve folder path as its `fileGUID` (the caller-owned identity of the
/// solve folder).
///
/// # Errors
/// A message when a writer refuses (code 3/4 of [`crate::jobxml`]) or a
/// file cannot be written.
fn write_job_files(sims: &Simulations, pos: usize, folder: &Path) -> Result<(), String> {
    let study = sims.study_at(pos);
    let write = |name: &str, body: String| -> Result<(), String> {
        std::fs::write(folder.join(name), body)
            .map_err(|e| format!("the job file {name} could not be written: {e}"))
    };
    write(
        jobxml::SOLVER_CONTACTS_FILE,
        jobxml::write_solver_contacts(study.contacts()),
    )?;
    write(
        jobxml::RESULTS_ATTRIBS_FILE,
        jobxml::write_analysis_setup(study).map_err(|e| e.message().to_string())?,
    )?;
    write(
        jobxml::CONTACTS_OUTPUT_FILE,
        jobxml::write_auto_contacts(study.contacts()),
    )?;
    write(
        jobxml::CONTACTS_SETTINGS_FILE,
        jobxml::write_contact_settings(),
    )?;
    write(
        jobxml::MESH_SETTINGS_FILE,
        jobxml::write_mesh_settings(study).map_err(|e| e.message().to_string())?,
    )?;
    write(
        jobxml::MODEL_ATTRIBS_FILE,
        jobxml::write_model_attributes(sims.registry(), &folder.to_string_lossy()),
    )
}

/// The stage flags the controller passes (ext §6.2 step 5): the solve run
/// drives breps, contacts, meshes and results; the meshing run stops at
/// meshes. `/meshoutput:3` is the controller's output mode (step 9).
fn stage_flags(mesh_only: bool) -> &'static [&'static str] {
    if mesh_only {
        &["/breps", "/contacts", "/meshes"]
    } else {
        &["/breps", "/contacts", "/meshes", "/results"]
    }
}

/// Builds the solver's arguments (ext §6.2): `/folder` with the solve
/// folder, `/ind:` with the progress pipe's two file descriptors (the
/// write side second, U-15) and the stage flags, then `/meshoutput:3`.
fn solver_args(folder: &Path, ind: (i32, i32), mesh_only: bool) -> Vec<String> {
    let (reader_fd, writer_fd) = ind;
    let mut args = vec![
        "/folder".to_string(),
        folder.to_string_lossy().into_owned(),
        format!("/ind:{reader_fd},{writer_fd}"),
    ];
    args.extend(
        stage_flags(mesh_only)
            .iter()
            .map(|flag| (*flag).to_string()),
    );
    args.push("/meshoutput:3".to_string());
    args
}

/// The outcome of one solver run.
enum PipelineOutcome {
    /// The solver exited 0 without error entries: the progress messages.
    Success(Vec<SolveDetailsMessage>),
    /// The run failed: the failure messages — the error file's
    /// descriptions, or the spawn/exit information.
    Failure(Vec<SolveDetailsMessage>),
}

/// Runs the local solve pipeline for the study at `pos` and returns the
/// completed job future. The caller has run the §5.2 checks, entered the
/// in-progress state and confirmed a configured [`LocalSolver`].
/// `mesh_only` selects the meshing stage flags and the mesh-state
/// transitions; the solve run additionally replaces the solve details and,
/// on success, records the last-solve time (§5.2). A failed run is recorded
/// as the document's last error with code 5; the failed future carries the
/// failure messages joined with "; ".
#[must_use]
pub(crate) fn run_local_pipeline(
    sims: &mut Simulations,
    pos: usize,
    mesh_only: bool,
) -> StudyFuture {
    let executable = sims
        .local_solver()
        .expect("the caller checks the solver before the pipeline")
        .executable()
        .to_path_buf();
    let outcome = run_pipeline(sims, pos, mesh_only, &executable);
    let (messages, failed) = match &outcome {
        PipelineOutcome::Success(messages) => (messages.clone(), false),
        PipelineOutcome::Failure(messages) => (messages.clone(), true),
    };
    apply_outcome(sims, pos, mesh_only, &messages, failed);
    let mut future = StudyFuture::new();
    if failed {
        let detail = messages
            .iter()
            .map(SolveDetailsMessage::message)
            .collect::<Vec<_>>()
            .join("; ");
        sims.record_last_error(SimError::new(ErrorCode::OperationFailed, detail.clone()));
        future.finish_failure(detail);
    } else {
        future.finish_success(100);
    }
    future
}

/// Commits the outcome to the study's state (§5.2): the mesh run ends in
/// `UpToDateMeshState`/`FailedMeshState`; the solve run additionally
/// replaces the solve details and, on success, records the last-solve time.
fn apply_outcome(
    sims: &mut Simulations,
    pos: usize,
    mesh_only: bool,
    messages: &[SolveDetailsMessage],
    failed: bool,
) {
    let study = sims.study_at_mut(pos);
    if mesh_only {
        study.set_mesh_state(if failed {
            StudyMeshStates::FailedMeshState
        } else {
            StudyMeshStates::UpToDateMeshState
        });
        return;
    }
    if failed {
        study.set_result_state(StudyResultStates::FailedResultState);
    } else {
        study.set_result_state(StudyResultStates::UpToDateResultState);
        study.set_last_solve_time_to_now();
    }
    study.set_solve_details(SolveDetails::new("", messages.to_vec()));
}

/// One full solver run: the solve folder, the job XML, the command line,
/// the spawn, the progress pipe, the wait and the error file. Every
/// internal failure becomes a [`PipelineOutcome::Failure`], so the study
/// never stays in the in-progress state.
fn run_pipeline(
    sims: &mut Simulations,
    pos: usize,
    mesh_only: bool,
    executable: &Path,
) -> PipelineOutcome {
    let failure = |message: String| {
        PipelineOutcome::Failure(vec![SolveDetailsMessage::new(
            SolveDetailsMessageSeverities::ErrorSolveDetailsMessageSeverity,
            message,
        )])
    };
    // 1. The solve folder (§6.3).
    let folder = match create_solve_folder() {
        Ok(folder) => folder,
        Err(e) => {
            return failure(format!("the solve folder could not be created: {e}"));
        }
    };
    // 2. The job XML (§6.1/§6.6).
    if let Err(message) = write_job_files(sims, pos, &folder) {
        return failure(message);
    }
    // 3. The progress pipe and the command line (ext §6.2).
    let (reader, writer) = match std::io::pipe() {
        Ok(pair) => pair,
        Err(e) => {
            return failure(format!("the progress pipe could not be created: {e}"));
        }
    };
    let ind = (reader.as_fd().as_raw_fd(), writer.as_fd().as_raw_fd());
    let args = solver_args(&folder, ind, mesh_only);
    let mut child = match Command::new(executable)
        .args(&args)
        .stdin(Stdio::null())
        .stdout(Stdio::from(writer))
        .stderr(Stdio::null())
        .spawn()
    {
        Ok(child) => child,
        Err(e) => {
            return failure(format!("the solver could not be started: {e}"));
        }
    };
    // 4. The progress pipe (ext §6.5): read to EOF — which arrives when the
    // child exits — then parse the frames. A malformed frame stops the
    // parsing (advisory, non-fatal); a pipe read error keeps the bytes read
    // so far.
    let mut raw = Vec::new();
    let _ = BufReader::new(reader).read_to_end(&mut raw);
    let frames = parse_frames(&raw);
    // 5. The exit.
    let status = match child.wait() {
        Ok(status) => status,
        Err(e) => return failure(format!("the solver could not be waited for: {e}")),
    };
    // 6. The error file (ext §6.4): present or not, parsed or not.
    let entries = read_error_file(&folder.join(ERROR_FILE));
    // 7. The outcome: exit 0 without error entries succeeds (warning entries
    // do not block); the study's results are attached on success (§7.2).
    let has_errors = entries.iter().any(|entry| entry.kind == ErrorKind::Error);
    if status.success() && !has_errors {
        match attach_results(sims, pos, &folder) {
            Ok(()) => return PipelineOutcome::Success(progress_messages(&frames)),
            Err(e) => return failure(e.message().to_string()),
        }
    }
    if entries.is_empty() {
        let detail = match status.code() {
            Some(code) => format!("the solver exited with code {code}"),
            None => "the solver was terminated by a signal".to_string(),
        };
        return failure(detail);
    }
    let messages = entries
        .iter()
        .map(|entry| {
            let severity = match entry.kind {
                ErrorKind::Error => SolveDetailsMessageSeverities::ErrorSolveDetailsMessageSeverity,
                ErrorKind::Warning => {
                    SolveDetailsMessageSeverities::WarningSolveDetailsMessageSeverity
                }
            };
            SolveDetailsMessage::new(severity, entry.description.clone())
        })
        .collect();
    PipelineOutcome::Failure(messages)
}

/// Parses the wire frames from the pipe bytes (ext §6.5 framing). A
/// malformed frame stops the parsing; the frames are advisory.
fn parse_frames(raw: &[u8]) -> Vec<Frame> {
    let mut frames = Vec::new();
    let mut rest = raw;
    while !rest.is_empty() {
        match progress::read_frame(rest) {
            Ok((frame, used)) => {
                frames.push(frame);
                rest = &rest[used..];
            }
            Err(_) => break,
        }
    }
    frames
}

/// The solver's messages (ext §6.5): the wide-string frames at log
/// severity; a payload that does not decode is skipped.
fn progress_messages(frames: &[Frame]) -> Vec<SolveDetailsMessage> {
    let mut messages = Vec::new();
    for frame in frames {
        if progress::shape_of(frame.id) == Some(PayloadShape::WideStr)
            && let Ok(text) = progress::read_wide_str(&frame.payload)
        {
            messages.push(SolveDetailsMessage::new(
                SolveDetailsMessageSeverities::LogSolveDetailsMessageSeverity,
                text,
            ));
        }
    }
    messages
}

/// Attaches the solver's result files to the study's mesh database
/// (§7.1/§7.2): `0.msh` becomes a mesh fragment blob, `0.res` a values
/// fragment blob, `summary.xml` the solver summary and `meshManifest.xml`
/// the mesh details. Files that are absent are skipped; a blob write that
/// fails fails the run.
///
/// # Errors
/// Code 5 when a fragment blob write fails (§7.2).
fn attach_results(sims: &mut Simulations, pos: usize, folder: &Path) -> Result<(), SimError> {
    if let Some(data) = read_if_present(&folder.join("0.msh")) {
        let db = sims.study_at_mut(pos).mesh_db_mut();
        let fragment = db.make_mesh_fragment();
        db.write_mesh_fragment_blob(fragment.id, &data)?;
    }
    if let Some(data) = read_if_present(&folder.join("0.res")) {
        let db = sims.study_at_mut(pos).mesh_db_mut();
        let fragment = db.make_values_fragment();
        db.write_values_fragment_blob(fragment.id, &data)?;
    }
    if let Some(data) = read_if_present(&folder.join("summary.xml")) {
        sims.study_at_mut(pos)
            .mesh_db_mut()
            .set_solver_data_summary(Some(data));
    }
    if let Some(data) = read_if_present(&folder.join("meshManifest.xml")) {
        sims.study_at_mut(pos)
            .mesh_db_mut()
            .set_solver_data_mesh_details(Some(data));
    }
    Ok(())
}

/// The file's bytes when it is present and readable, else `None`.
fn read_if_present(path: &Path) -> Option<Vec<u8>> {
    std::fs::read(path).ok()
}

/// Reads and parses [`ERROR_FILE`] when present (ext §6.4). A missing,
/// unreadable or malformed file yields no entries; the parser reads the
/// shape [`crate::errfile::write_errors_xml`] writes: self-closing `error`
/// elements with `code`, `type` and `description` attributes.
fn read_error_file(path: &Path) -> Vec<ErrorEntry> {
    let Ok(text) = std::fs::read_to_string(path) else {
        return Vec::new();
    };
    parse_error_entries(&text)
}

/// Parses the `error` elements of a `feacsErrors.xml` document. An element
/// without a parsable `code` is skipped; `type` defaults to `error`.
fn parse_error_entries(text: &str) -> Vec<ErrorEntry> {
    let mut entries = Vec::new();
    let mut rest = text;
    while let Some(start) = rest.find("<error") {
        let body = &rest[start + "<error".len()..];
        let Some(end) = body.find('>') else { break };
        let element = &body[..end];
        rest = &body[end + 1..];
        let mut code = None;
        let mut kind = ErrorKind::Error;
        let mut description = String::new();
        let mut attrs = element;
        while let Some(eq) = attrs.find('=') {
            let name = attrs[..eq].trim();
            let after = attrs[eq + 1..].trim_start();
            let Some(value) = after.strip_prefix('"') else {
                break;
            };
            let Some(close) = value.find('"') else { break };
            let raw = &value[..close];
            match name {
                "code" => code = raw.trim().parse::<u32>().ok(),
                "type" => {
                    kind = if raw == "warning" {
                        ErrorKind::Warning
                    } else {
                        ErrorKind::Error
                    }
                }
                "description" => description = unescape_attr(raw),
                _ => {}
            }
            attrs = &value[close + 1..];
        }
        if let Some(code) = code {
            entries.push(ErrorEntry::new(code, kind, description));
        }
    }
    entries
}

/// Unescapes the four entities [`crate::errfile::escape_attr`] writes.
fn unescape_attr(value: &str) -> String {
    if !value.contains('&') {
        return value.to_string();
    }
    let mut out = String::with_capacity(value.len());
    let mut rest = value;
    while let Some(amp) = rest.find('&') {
        out.push_str(&rest[..amp]);
        let after = &rest[amp..];
        if let Some(r) = after.strip_prefix("&amp;") {
            out.push('&');
            rest = r;
        } else if let Some(r) = after.strip_prefix("&lt;") {
            out.push('<');
            rest = r;
        } else if let Some(r) = after.strip_prefix("&gt;") {
            out.push('>');
            rest = r;
        } else if let Some(r) = after.strip_prefix("&quot;") {
            out.push('"');
            rest = r;
        } else {
            out.push('&');
            rest = &after[1..];
        }
    }
    out.push_str(rest);
    out
}
