//! The simulation package runner: running a simulation package (ext §6.8).
//!
//! The runner takes an execution setup (package file, solve folder, executable root,
//! study id, events and progress callbacks, environment entries, automatic cancellation,
//! output zipping and finalisation switches) and returns an execution result. The local
//! controller is its only caller.

use crate::error::{ErrorCode, SimError};

/// The file names the package runner reads or writes.
pub const PACKAGE_FILES: [&str; 7] = [
    "manifest.json",
    "geometry.zip",
    "volume.zip",
    "solver-messages.json",
    "Solver.log",
    "gewiz_adp.json",
    "7za.exe",
];

/// The archiver file name (overridable with `sevenZipPathOverride`).
pub const SEVEN_ZIP_FILE: &str = "7za.exe";

/// The events callback of an `ExecutionSetup`: the events object with
/// `elementStatistics(long, long)` and `midSurfaceStatistics(long, long)`.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct SolverEvents {
    /// The last `elementStatistics(long, long)` pair.
    pub element_statistics: Option<(i32, i32)>,
    /// The last `midSurfaceStatistics(long, long)` pair.
    pub mid_surface_statistics: Option<(i32, i32)>,
}

/// The `ExecutionSetup` builder fields (char and wchar overloads in the
/// product). The controller sets `cloud`, `executableRootFolder`,
/// `solveFolder`, `studyUuid`, `useSCM`, `useStdoutEcho`, `zipOutput`,
/// `finalize`, `feacsEvents`, `feacsProgressReport` and environment
/// variables.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct ExecutionSetup {
    /// the package file.
    pub package_file: Option<String>,
    /// `solveFolder`.
    pub solve_folder: Option<String>,
    /// `executableRootFolder`.
    pub executable_root_folder: Option<String>,
    /// `studyUuid`.
    pub study_uuid: Option<String>,
    /// `argcArgv`.
    pub argc_argv: Vec<String>,
    /// `addFEACSEnvironmentVariable` entries, in insertion order.
    pub feacs_environment_variables: Vec<(String, String)>,
    /// `feacsEvents`.
    pub solver_events: Option<SolverEvents>,
    /// `feacsProgressReport`.
    pub feacs_progress_report: bool,
    /// `automaticCancellationS(seconds)`; zero disables the timer.
    pub automatic_cancellation_seconds: u32,
    /// `cloud(bool)`; the controller passes false.
    pub cloud: bool,
    /// `useSCM(bool)`; sets the clock-selection flag.
    pub use_scm: bool,
    /// `useStdoutEcho(bool)`.
    pub use_stdout_echo: bool,
    /// `zipOutput(bool)`.
    pub zip_output: bool,
    /// `finalize(bool)`.
    pub finalize: bool,
    /// `sevenZipPathOverride`.
    pub seven_zip_path_override: Option<String>,
    /// `analyticsFamilyID`.
    pub analytics_family_id: Option<String>,
    /// `analyticsGroupID`.
    pub analytics_group_id: Option<String>,
}

impl ExecutionSetup {
    /// A new, empty setup.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// the package file.
    #[must_use]
    pub fn with_pkg_file(mut self, file: impl Into<String>) -> Self {
        self.package_file = Some(file.into());
        self
    }

    /// `studyUuid`.
    #[must_use]
    pub fn with_study_uuid(mut self, uuid: impl Into<String>) -> Self {
        self.study_uuid = Some(uuid.into());
        self
    }

    /// `solveFolder`.
    #[must_use]
    pub fn with_solve_folder(mut self, folder: impl Into<String>) -> Self {
        self.solve_folder = Some(folder.into());
        self
    }

    /// `executableRootFolder`.
    #[must_use]
    pub fn with_executable_root_folder(mut self, folder: impl Into<String>) -> Self {
        self.executable_root_folder = Some(folder.into());
        self
    }

    /// `cloud(bool)`.
    #[must_use]
    pub fn with_cloud(mut self, cloud: bool) -> Self {
        self.cloud = cloud;
        self
    }

    /// `useSCM(bool)`.
    #[must_use]
    pub fn with_use_scm(mut self, use_scm: bool) -> Self {
        self.use_scm = use_scm;
        self
    }

    /// `zipOutput(bool)`.
    #[must_use]
    pub fn with_zip_output(mut self, zip: bool) -> Self {
        self.zip_output = zip;
        self
    }

    /// `finalize(bool)`.
    #[must_use]
    pub fn with_finalize(mut self, finalize: bool) -> Self {
        self.finalize = finalize;
        self
    }

    /// `automaticCancellationS(seconds)`.
    #[must_use]
    pub fn with_automatic_cancellation(mut self, seconds: u32) -> Self {
        self.automatic_cancellation_seconds = seconds;
        self
    }

    /// `addFEACSEnvironmentVariable(key, value)`.
    #[must_use]
    pub fn with_env(mut self, key: impl Into<String>, value: impl Into<String>) -> Self {
        self.feacs_environment_variables
            .push((key.into(), value.into()));
        self
    }
}

/// The `ExecutionResult` of `execute`. The result/status fields are U-25;
/// the settled reading carries a status code only.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct ExecutionResult {
    /// The status code (the full field set is U-25).
    pub status: i32,
}

/// The ticks-per-second factor the cancellation deadline uses.
pub const TICKS_PER_SECOND: u64 = 10_000_000;

/// Whether the automatic-cancellation timer is enabled: zero seconds
/// disables it.
#[must_use]
pub const fn cancellation_timer_enabled(seconds: u32) -> bool {
    seconds != 0
}

/// The remaining-time source: the injected interface returns milliseconds,
/// truncated to seconds and multiplied by 10,000,000. A zero result (or no
/// source) falls back to the timer-setup base.
#[must_use]
pub const fn remaining_ticks_from_millis(millis: u64) -> u64 {
    (millis / 1000) * TICKS_PER_SECOND
}

/// The cancellation deadline: the base ticks plus the unsigned seconds
/// multiplied by 10,000,000.
#[must_use]
pub const fn deadline_ticks(base_ticks: u64, seconds: u32) -> u64 {
    base_ticks + seconds as u64 * TICKS_PER_SECOND
}

/// The clock-selection flag `execute` sets from the `useSCM` field.
#[must_use]
pub const fn clock_selection_flag(use_scm: bool) -> bool {
    use_scm
}

/// Execution rejects an unspecified study when the folder has multiple
/// studies.
#[must_use]
pub const fn rejects_unspecified_study(
    study_uuid: Option<&str>,
    folder_study_count: usize,
) -> bool {
    study_uuid.is_none() && folder_study_count > 1
}

/// Package extraction checks that the requested study is present in the
/// manifest and that the PID scheme is global; both are required.
#[must_use]
pub const fn extraction_allowed(study_in_manifest: bool, pid_scheme_global: bool) -> bool {
    study_in_manifest && pid_scheme_global
}

/// The environment entries the controller assembles for the package solver:
/// it forwards its environment entries and adds `AllowMfMesher=1`, then
/// `DebugFullReturn=1` only while the test manager is testing, then
/// `SCAResults=1` when the study overrule's `view-results-in-new-viewer flag` is true;
/// elsewhere it sets `FEACS_SCAResults=1` and `FEACS_AllowMfMesher=1`
/// directly.
#[must_use]
pub fn controller_env(
    forwarded: &[(String, String)],
    testing: bool,
    view_results_in_new_viewer: bool,
) -> Vec<(String, String)> {
    let mut env = forwarded.to_vec();
    env.push(("AllowMfMesher".to_owned(), "1".to_owned()));
    if testing {
        env.push(("DebugFullReturn".to_owned(), "1".to_owned()));
    }
    if view_results_in_new_viewer {
        env.push(("SCAResults".to_owned(), "1".to_owned()));
    } else {
        env.push(("FEACS_SCAResults".to_owned(), "1".to_owned()));
        env.push(("FEACS_AllowMfMesher".to_owned(), "1".to_owned()));
    }
    env
}

/// `the package runner's execute`: runs the settled precondition checks and
/// returns the result. The package-extraction checks run only when a package
/// file is present.
pub fn execute(
    setup: &ExecutionSetup,
    folder_study_count: usize,
    study_in_manifest: bool,
    pid_scheme_global: bool,
) -> Result<ExecutionResult, SimError> {
    if rejects_unspecified_study(setup.study_uuid.as_deref(), folder_study_count) {
        return Err(SimError::new(
            ErrorCode::BadApiCall,
            "the study is unspecified and the folder has multiple studies",
        ));
    }
    if setup.package_file.is_some() && !extraction_allowed(study_in_manifest, pid_scheme_global) {
        return Err(SimError::new(
            ErrorCode::BadApiCall,
            "package extraction requires the study in the manifest and a global PID scheme",
        ));
    }
    Ok(ExecutionResult { status: 0 })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn package_file_names() {
        assert_eq!(PACKAGE_FILES.len(), 7);
        assert!(PACKAGE_FILES.contains(&"manifest.json"));
        assert!(PACKAGE_FILES.contains(&"geometry.zip"));
        assert!(PACKAGE_FILES.contains(&"volume.zip"));
        assert!(PACKAGE_FILES.contains(&"solver-messages.json"));
        assert!(PACKAGE_FILES.contains(&"Solver.log"));
        assert!(PACKAGE_FILES.contains(&"gewiz_adp.json"));
        assert!(PACKAGE_FILES.contains(&"7za.exe"));
        assert_eq!(SEVEN_ZIP_FILE, "7za.exe");
    }

    #[test]
    fn builder_sets_fields() {
        let setup = ExecutionSetup::new()
            .with_pkg_file("pkg.simpkg")
            .with_study_uuid("uuid-1")
            .with_solve_folder("work")
            .with_executable_root_folder("root")
            .with_cloud(false)
            .with_use_scm(true)
            .with_zip_output(true)
            .with_finalize(true)
            .with_automatic_cancellation(30)
            .with_env("KEY", "value");
        assert_eq!(setup.package_file.as_deref(), Some("pkg.simpkg"));
        assert_eq!(setup.study_uuid.as_deref(), Some("uuid-1"));
        assert!(!setup.cloud);
        assert!(setup.use_scm);
        assert!(setup.zip_output && setup.finalize);
        assert_eq!(setup.automatic_cancellation_seconds, 30);
        assert_eq!(
            setup.feacs_environment_variables,
            vec![("KEY".to_owned(), "value".to_owned())]
        );
    }

    #[test]
    fn cancellation_timer_and_deadline() {
        // Zero seconds disables the timer.
        assert!(!cancellation_timer_enabled(0));
        assert!(cancellation_timer_enabled(1));
        // Milliseconds truncate to seconds then scale by 10,000,000.
        assert_eq!(remaining_ticks_from_millis(1500), 10_000_000);
        assert_eq!(remaining_ticks_from_millis(999), 0);
        // The deadline adds the seconds scaled by 10,000,000 to the base.
        assert_eq!(deadline_ticks(100, 30), 100 + 30 * TICKS_PER_SECOND);
    }

    #[test]
    fn clock_selection_follows_use_scm() {
        assert!(clock_selection_flag(true));
        assert!(!clock_selection_flag(false));
    }

    #[test]
    fn precondition_checks() {
        // An unspecified study is rejected only when the folder has several.
        assert!(rejects_unspecified_study(None, 2));
        assert!(!rejects_unspecified_study(None, 1));
        assert!(!rejects_unspecified_study(Some("uuid"), 5));
        // Extraction needs both the manifest entry and a global PID scheme.
        assert!(extraction_allowed(true, true));
        assert!(!extraction_allowed(true, false));
        assert!(!extraction_allowed(false, true));
    }

    #[test]
    fn controller_env_assembly() {
        let forwarded = vec![("INHERITED".to_owned(), "1".to_owned())];
        // Not testing, not the new-viewer flag: AllowMfMesher plus the direct
        // FEACS_ pair.
        let env = controller_env(&forwarded, false, false);
        assert!(env.contains(&("AllowMfMesher".to_owned(), "1".to_owned())));
        assert!(env.contains(&("FEACS_SCAResults".to_owned(), "1".to_owned())));
        assert!(env.contains(&("FEACS_AllowMfMesher".to_owned(), "1".to_owned())));
        assert!(!env.iter().any(|(k, _)| k == "DebugFullReturn"));
        assert!(env.contains(&("INHERITED".to_owned(), "1".to_owned())));
        // Testing adds DebugFullReturn.
        let env = controller_env(&forwarded, true, false);
        assert!(env.contains(&("DebugFullReturn".to_owned(), "1".to_owned())));
        // the new-viewer flag adds SCAResults instead of the direct pair.
        let env = controller_env(&forwarded, false, true);
        assert!(env.contains(&("SCAResults".to_owned(), "1".to_owned())));
        assert!(!env.iter().any(|(k, _)| k == "FEACS_SCAResults"));
    }

    #[test]
    fn execute_runs_preconditions() {
        // A specified study with a global PID scheme succeeds.
        let setup = ExecutionSetup::new()
            .with_pkg_file("pkg.simpkg")
            .with_study_uuid("uuid");
        let result = execute(&setup, 1, true, true).unwrap();
        assert_eq!(result.status, 0);
        // An unspecified study in a multi-study folder is rejected.
        let setup = ExecutionSetup::new().with_pkg_file("pkg.simpkg");
        assert!(execute(&setup, 2, true, true).is_err());
        // A package without a manifest entry or global PID scheme is rejected.
        let setup = ExecutionSetup::new()
            .with_pkg_file("pkg.simpkg")
            .with_study_uuid("u");
        assert!(execute(&setup, 1, false, true).is_err());
        assert!(execute(&setup, 1, true, false).is_err());
    }
}
