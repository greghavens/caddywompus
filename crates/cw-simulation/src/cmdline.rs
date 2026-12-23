//! The solver front end command-line parser (ext §6.2).
//!
//! The product copies the whole command line and lower-cases it per UTF-16
//! unit; an empty command line or one whose lower-cased copy contains the
//! substring `/automation` makes the process do nothing and exit with code 1.
//! Otherwise the startup settings run, then the parser recognises tokens by
//! **substring search** (case-sensitive; the lower-cased copy is consulted
//! only for `/automation`), so a path argument that happens to contain a
//! token — a folder named `x/results` — also enables that option. The argv
//! parser runs only when `/fusion` occurs and compares each argument
//! **exactly** (length and content).
//!
//! Environment writes are collected in emission order rather than performed
//! on the process, and the directory change is reported as an action, so the
//! parser is testable without touching the host process.

use crate::error::SimError;

/// The debug environment variables of the entry (§6.2): `CW_SOLVER_DEBUG_COMMANDLINE`
/// present with a value other than `0` shows a modal message box before
/// anything else; `CW_SOLVER_DEBUG_COMMANDLINE_ARGS` present appends the command
/// line followed by LF to `C:/temp/test2.log` when that file can be opened.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct DebugEnvEffects {
    /// The message-box aid fires.
    pub message_box: bool,
    /// The argument log append fires (the file open may still fail).
    pub log_append: bool,
}

/// The debug environment effects of the entry, from the two variables.
#[must_use]
pub fn debug_env_effects(debug_flag: Option<&str>, args_flag: Option<&str>) -> DebugEnvEffects {
    DebugEnvEffects {
        message_box: debug_flag.is_some_and(|v| v != "0"),
        log_append: args_flag.is_some(),
    }
}

/// The early exit of the entry (§6.2): the command line is empty, or the
/// lower-cased copy contains the substring `/automation`; the process does
/// nothing further and exits with code 1.
#[must_use]
pub fn early_exit(command_line: &str) -> bool {
    command_line.is_empty() || lowered_copy(command_line).contains("/automation")
}

/// The lower-cased copy of the command line (per-unit `tolower`). The port
/// lower-cases per `char`, which matches the product for every ASCII unit;
/// non-ASCII units can differ from the wide `tolower` in rare full-mapping
/// cases, which no token depends on.
#[must_use]
pub fn lowered_copy(command_line: &str) -> String {
    command_line
        .chars()
        .map(|c| c.to_lowercase().next().unwrap_or(c))
        .collect()
}

/// `std::stoi`-like signed stream extraction (ext §6.2, the registry switch
/// lookup): leading whitespace and an optional sign, then digits; a decimal
/// prefix with trailing text is accepted (end-of-input is not required) and
/// the value stops at the first non-digit. No digits at all is a failed
/// extraction, which leaves the value at zero (stream extraction zero-fills on
/// failure and the caller never checks the stream state). Overflow clamps to
/// the `i32` limits (the stream writes the limit value on overflow).
#[must_use]
pub fn stoi_prefix(raw: &str) -> i32 {
    let bytes = raw.as_bytes();
    let mut i = 0;
    while i < bytes.len() && bytes[i].is_ascii_whitespace() {
        i += 1;
    }
    let mut sign = 1i64;
    if i < bytes.len() && (bytes[i] == b'+' || bytes[i] == b'-') {
        if bytes[i] == b'-' {
            sign = -1;
        }
        i += 1;
    }
    let mut value: i64 = 0;
    let mut digits = 0;
    while i < bytes.len() && bytes[i].is_ascii_digit() {
        digits += 1;
        value = value
            .saturating_mul(10)
            .saturating_add((bytes[i] - b'0') as i64);
        i += 1;
    }
    if digits == 0 {
        return 0;
    }
    (sign * value).clamp(i32::MIN as i64, i32::MAX as i64) as i32
}

/// The registry-int reader (ext §6.2): the environment
/// variable `CW_SOLVER_<name>` is read first and, if present, parsed as a signed
/// integer through a wide string stream; otherwise the DWORD value `<name>`
/// under the product's registry key is used when it exists, otherwise the
/// default. The environment branch never retries the registry, so a failed
/// extraction yields zero (U-13 for empty/malformed values).
pub fn registry_int(
    name: &str,
    default: i32,
    env: &dyn Fn(&str) -> Option<String>,
    registry: &dyn Fn(&str) -> Option<i32>,
) -> i32 {
    let env_key = format!("CW_SOLVER_{name}");
    if let Some(raw) = env(&env_key) {
        return stoi_prefix(&raw);
    }
    registry(name).unwrap_or(default)
}
/// `ShowEdgeResults` is absent from the table: its default is "not
/// `/noedges`" and the parser reads it with that computed default.
pub const SWITCH_DEFAULTS: [(&str, i32); 12] = [
    ("ShowDebugMessageBoxes", 0),
    ("DebugInfo", 0),
    ("AutoMidSurface", 0),
    ("AutoMidSurfaceSolidContacts", 1),
    ("Standalone", 0),
    ("WriteOutVersion", 0),
    ("HostSim", 0),
    ("DataCollectorEnabled", 0),
    ("GhostWorker", 0),
    ("DebugFullReturn", 0),
    ("SCAResults", -1),
    ("VolMeshMode", -1),
];

/// The meshing dispatch of `VolMeshMode` (ext §6.2): 4 selects the unified
/// mesher, 5 AutoMesh, any other value the legacy volume mesher.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MeshDispatch {
    /// Mode 4: the unified mesher.
    Unified,
    /// Mode 5: AutoMesh.
    AutoMesh,
    /// Any other mode: the legacy volume mesher.
    Legacy,
}

/// The dispatch for a `VolMeshMode` value.
#[must_use]
pub const fn mesh_dispatch(mode: i32) -> MeshDispatch {
    match mode {
        4 => MeshDispatch::Unified,
        5 => MeshDispatch::AutoMesh,
        _ => MeshDispatch::Legacy,
    }
}

/// One environment variable write (`_putenv`), in emission order. An empty
/// value is the removal form: `putenv("KEY=")` removes an inherited value.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct EnvWrite {
    /// The variable name.
    pub key: String,
    /// The value; empty means the removal form.
    pub value: String,
}

impl EnvWrite {
    /// A write of `key=value`.
    #[must_use]
    pub fn set(key: &str, value: &str) -> Self {
        Self {
            key: key.to_owned(),
            value: value.to_owned(),
        }
    }

    /// The removal form `putenv("key=")`.
    #[must_use]
    pub fn remove(key: &str) -> Self {
        Self::set(key, "")
    }
}

/// The startup settings (ext §6.2, before the parser): the environment
/// writes plus the data-collector state. The `adp` collector is always
/// enabled; the `default` collector only when `DataCollectorEnabled` is 1;
/// `GhostWorker` (default 0) is recorded in the collector.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct StartupState {
    /// The environment writes, in order: `CW_SOLVER_CommandLine` when
    /// `HostSim` is 0, then `CW_SOLVER_VolMeshMode=4` when the `VolMeshMode`
    /// lookup is negative.
    pub env_writes: Vec<EnvWrite>,
    /// The `adp` collector (always on).
    pub adp_collector: bool,
    /// The `default` collector (on when `DataCollectorEnabled` is 1).
    pub default_collector: bool,
    /// The recorded `GhostWorker` value.
    pub ghost_worker: i32,
}

/// The startup settings for one command line. `lookup` is the
/// `GetRegistryInt(name, default)` closure (the switch table supplies the
/// defaults).
pub fn startup_state(command_line: &str, lookup: &dyn Fn(&str, i32) -> i32) -> StartupState {
    let mut env_writes = Vec::new();
    if lookup("HostSim", 0) == 0 {
        env_writes.push(EnvWrite::set("CW_SOLVER_CommandLine", command_line));
    }
    let vol_mesh_mode = lookup("VolMeshMode", -1);
    if vol_mesh_mode < 0 {
        env_writes.push(EnvWrite::set("CW_SOLVER_VolMeshMode", "4"));
    }
    StartupState {
        env_writes,
        adp_collector: true,
        default_collector: lookup("DataCollectorEnabled", 0) == 1,
        ghost_worker: lookup("GhostWorker", 0),
    }
}

/// The stage flags of parser step 5 (ext §6.2), each set iff its token
/// occurs, plus the `/noedges` flag.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct StageFlags {
    /// `/breps`.
    pub breps: bool,
    /// `/contacts`.
    pub contacts: bool,
    /// `/meshes`.
    pub meshes: bool,
    /// `/meshpreview`.
    pub meshpreview: bool,
    /// `/datacheck`.
    pub datacheck: bool,
    /// `/results` (cleared by `/export` or `/datacheck`).
    pub results: bool,
    /// `/refine`.
    pub refine: bool,
    /// `/surfacemeshonly`.
    pub surfacemeshonly: bool,
    /// `/couplethermalresults` (cleared by `/export` or `/datacheck`).
    pub couplethermalresults: bool,
    /// `/fatigue` (cleared by `/export` or `/datacheck`).
    pub fatigue: bool,
    /// `/mapresults`.
    pub mapresults: bool,
    /// `/dumpdeck`.
    pub dumpdeck: bool,
    /// `/noedges`: the "no edge results" flag.
    pub noedges: bool,
}

/// The file paths derived from the root folder (parser step 15, ext §6.2).
/// The product joins with the Windows separator; the port joins with `/` and
/// the names are literal.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct DerivedPaths {
    /// `<folder>/0.res`.
    pub res: String,
    /// `<folder>/0.res_light`.
    pub res_light: String,
    /// `<folder>/0.msh`, or `<folder>/project.json` when `/surfacemeshonly`
    /// is set.
    pub mesh: String,
    /// `<folder>/0.msh_light`.
    pub mesh_light: String,
    /// `<folder>/resultsAttribs.xml`.
    pub results_attribs: String,
}

/// The derived paths for a root folder; `surfacing` selects the
/// `project.json` mesh path.
#[must_use]
pub fn derived_paths(folder: &str, surfacing: bool) -> DerivedPaths {
    DerivedPaths {
        res: format!("{folder}/0.res"),
        res_light: format!("{folder}/0.res_light"),
        mesh: if surfacing {
            format!("{folder}/project.json")
        } else {
            format!("{folder}/0.msh")
        },
        mesh_light: format!("{folder}/0.msh_light"),
        results_attribs: format!("{folder}/resultsAttribs.xml"),
    }
}

/// The parsed command line: every parser effect as data.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct ParsedCommandLine {
    /// The `/fusion` session flag (set by the substring and re-set by the
    /// argv parser's exact argument).
    pub fusion_session: bool,
    /// The `--version` flag: `CW_SOLVER_WriteOutVersion=1` was written (step 2 or
    /// the argv parser).
    pub write_out_version: bool,
    /// The root folder: the `/folder` remainder after the separator skip and
    /// quote strip, or the argv parser's Scalaris folder when it set one
    /// (step 3 applies only when the argv parser did not set a folder).
    pub root_folder: Option<String>,
    /// The directory to change into: the root folder when it names an
    /// existing directory (a filesystem error throws out of [`parse`]).
    pub folder_chdir: Option<String>,
    /// The `/ind:` pair as stored: `(−2, −2)` when either scanned value is
    /// zero; otherwise the raw scanned pair.
    pub ind_pair: Option<(i32, i32)>,
    /// Whether the progress pipe is created on the two file descriptors
    /// (both stored values ≥ 0; which side writes is U-15).
    pub ind_pipe: bool,
    /// The stage flags (step 5, with the step 11 clearing applied).
    pub stage: StageFlags,
    /// The final edge-results flag: the `ShowEdgeResults` lookup with the
    /// computed default `!noedges`, taken as non-zero.
    pub show_edge_results: bool,
    /// The mesh-output mode (step 9): 1 when `/meshpreview` is set, else the
    /// single character after `/meshoutput:` parsed with base-10, else 0.
    pub mesh_output_mode: u32,
    /// The result-output mode (step 10): the single character after
    /// `/resultoutput:` parsed with base-10; cleared by step 11.
    pub result_output_mode: u32,
    /// The export flag (step 11: `/export` or `/datacheck`).
    pub export: bool,
    /// The map-source folder (step 8): the root folder when `/mapresults`
    /// is set, else empty.
    pub map_source_folder: Option<String>,
    /// Regularisation on (step 7): `/noregularize` absent **and** (`/regularize`
    /// or `/breps` present).
    pub regularize: bool,
    /// The `CW_SOLVER_Nastran` value (step 13): the single character after
    /// `/nastran:` parsed as an unsigned base-10 number.
    pub nastran: Option<u32>,
    /// The `/conforming` flag (step 14).
    pub conforming: bool,
    /// The `/muteasserts` flag (step 16); it also enables the product's
    /// automation-test mode.
    pub mute_asserts: bool,
    /// The argv parser's Scalaris study folder (sets the Scalaris mode).
    pub scalaris_folder: Option<String>,
    /// The argv parser's Scalaris mode flag.
    pub scalaris_mode: bool,
    /// The argv parser's log file.
    pub log_file: Option<String>,
    /// The argv parser's debug flag (`--debug`, `-d` or `--writeDebugData`).
    pub debug_flag: bool,
    /// The derived file paths (step 15), when a root folder is set.
    pub derived_paths: Option<DerivedPaths>,
    /// The surface and volume work folders `<folder>/surface` and
    /// `<folder>/volume` (the step 3 note), when a root folder is set.
    pub work_folders: Option<(String, String)>,
    /// The environment writes of the whole run, in emission order: the
    /// startup writes first, then the parser's steps 2, 6, 12, 13, 14.
    pub env_writes: Vec<EnvWrite>,
    /// The `default` data collector's main file path (step 17): the root
    /// folder, when set.
    pub default_collector_path: Option<String>,
}

/// The argv parser's outcome (ext §6.2, runs only when `/fusion` occurs):
/// each argument is compared **exactly** (length and content); anything else
/// is ignored.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct ArgvOutcome {
    /// The Scalaris study folder (`/scalaris <folder>`).
    pub scalaris_folder: Option<String>,
    /// The log file (`--log <file>` or `-l <file>`).
    pub log_file: Option<String>,
    /// The debug flag (`--debug`, `-d` or `--writeDebugData` — all three set
    /// the same flag).
    pub debug_flag: bool,
    /// The host-session flag (`/fusion`).
    pub fusion: bool,
    /// The `--version` flag (`CW_SOLVER_WriteOutVersion=1`, as in step 2).
    pub write_out_version: bool,
}

/// The argv parser (ext §6.2): walks the arguments and compares each
/// **exactly**. A token whose argument is missing throws.
pub fn parse_argv(args: &[String]) -> Result<ArgvOutcome, SimError> {
    let mut out = ArgvOutcome::default();
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "/scalaris" => {
                i += 1;
                let Some(folder) = args.get(i) else {
                    return Err(SimError::new(
                        crate::error::ErrorCode::BadApiCall,
                        "/scalaris is missing its folder argument",
                    ));
                };
                out.scalaris_folder = Some(folder.clone());
                i += 1;
                continue;
            }
            "--log" | "-l" => {
                i += 1;
                let Some(file) = args.get(i) else {
                    return Err(SimError::new(
                        crate::error::ErrorCode::BadApiCall,
                        "the log switch is missing its file argument",
                    ));
                };
                out.log_file = Some(file.clone());
                i += 1;
                continue;
            }
            "--debug" | "-d" | "--writeDebugData" => {
                out.debug_flag = true;
            }
            "/fusion" => {
                out.fusion = true;
            }
            "--version" => {
                out.write_out_version = true;
            }
            _ => {}
        }
        i += 1;
    }
    Ok(out)
}

/// Scan `"%d,%d"` at the first `/ind:` occurrence (parser step 4): two
/// decimal integers separated by a comma. Returns the scanned pair, or
/// `None` when the token or the scan is absent.
fn scan_ind(command_line: &str) -> Option<(i32, i32)> {
    let pos = command_line.find("/ind:")? + 5;
    let rest = &command_line[pos..];
    let (a, after) = scan_int(rest)?;
    let after = after.strip_prefix(',')?;
    let (b, _) = scan_int(after)?;
    Some((a, b))
}

/// One signed decimal integer at the start of `raw`: the sign, then digits;
/// trailing text is accepted (the `%d` scan stops at the first non-digit).
fn scan_int(raw: &str) -> Option<(i32, &str)> {
    let bytes = raw.as_bytes();
    let mut i = 0;
    let mut sign = 1i64;
    if i < bytes.len() && (bytes[i] == b'+' || bytes[i] == b'-') {
        if bytes[i] == b'-' {
            sign = -1;
        }
        i += 1;
    }
    let start = i;
    let mut value: i64 = 0;
    while i < bytes.len() && bytes[i].is_ascii_digit() {
        value = value
            .saturating_mul(10)
            .saturating_add((bytes[i] - b'0') as i64);
        i += 1;
    }
    if i == start {
        return None;
    }
    Some(((sign * value) as i32, &raw[i..]))
}

/// Parse one `/output:`-style token (parser steps 9, 10, 13): the **single
/// character** after the token is parsed as an unsigned base-10 number — a non-digit
/// gives 0 and extra digits are ignored (only the first character is read).
fn single_char_mode(command_line: &str, token: &str) -> Option<u32> {
    let pos = command_line.find(token)? + token.len();
    let c = command_line[pos..].chars().next()?;
    Some(c.to_digit(10).unwrap_or(0))
}

/// The text after `/clientdataversion:` up to the first space, tab, CR or LF
/// (parser step 12).
fn clientdataversion_text(command_line: &str) -> Option<String> {
    let pos = command_line.find("/clientdataversion:")? + "/clientdataversion:".len();
    let rest = &command_line[pos..];
    let end = rest.find([' ', '\t', '\r', '\n']).unwrap_or(rest.len());
    Some(rest[..end].to_owned())
}

/// The root folder from the `/folder` token (parser step 3): the remainder
/// of the command line after `/folder` plus one separator character (tokens
/// placed after `/folder` become part of the path); one more character is
/// skipped when the remainder starts with a space; leading and trailing `"`
/// are stripped. Returns the folder string, or `None` when the token is
/// absent.
fn folder_remainder(command_line: &str) -> Option<String> {
    let pos = command_line.find("/folder")?;
    // Skip the token plus one separator character (saturating at the end).
    let mut rest = &command_line[pos + "/folder".len()..];
    if !rest.is_empty() {
        rest = &rest[1..];
    }
    // One more skip when the remainder starts with a space.
    if let Some(stripped) = rest.strip_prefix(' ') {
        rest = stripped;
    }
    // Leading and trailing quote strip.
    let trimmed = rest.trim_matches('"');
    Some(trimmed.to_owned())
}

/// The full parse of one command line (ext §6.2). `lookup` is the
/// `GetRegistryInt(name, default)` closure; `argv` is `argv[1..]` (the argv
/// parser walks it only when `/fusion` occurs); `is_dir` decides the step 3
/// directory change (the default reading uses `Path::is_dir`).
///
/// A missing argv argument throws; a step 3 filesystem error throws.
pub fn parse(
    command_line: &str,
    argv: &[String],
    lookup: &dyn Fn(&str, i32) -> i32,
    is_dir: &dyn Fn(&str) -> bool,
) -> Result<ParsedCommandLine, SimError> {
    let mut out = ParsedCommandLine::default();
    let mut env_writes = Vec::new();

    // Startup settings, before the parsing (ext §6.2).
    let startup = startup_state(command_line, lookup);
    env_writes.extend(startup.env_writes);

    // Step 1: `/fusion` anywhere sets the session flag, and the argv parser
    // also runs (exact matching).
    if command_line.contains("/fusion") {
        out.fusion_session = true;
        let argv_out = parse_argv(argv)?;
        out.fusion_session |= argv_out.fusion;
        out.write_out_version |= argv_out.write_out_version;
        if argv_out.write_out_version {
            env_writes.push(EnvWrite::set("CW_SOLVER_WriteOutVersion", "1"));
        }
        out.scalaris_mode = argv_out.scalaris_folder.is_some();
        out.scalaris_folder = argv_out.scalaris_folder;
        out.log_file = argv_out.log_file;
        out.debug_flag = argv_out.debug_flag;
    }

    // Step 2: `--version` anywhere writes `CW_SOLVER_WriteOutVersion=1` and the
    // process does not exit here.
    if command_line.contains("--version") && !out.write_out_version {
        env_writes.push(EnvWrite::set("CW_SOLVER_WriteOutVersion", "1"));
    }
    out.write_out_version |= command_line.contains("--version");

    // Step 3: `/folder` — the remainder of the line, applied only when the
    // argv parser did not set a folder.
    let argv_set_folder = out.scalaris_folder.is_some();
    let folder_token = folder_remainder(command_line).filter(|_| !argv_set_folder);
    if let Some(folder) = folder_token {
        out.root_folder = Some(folder);
    }
    let folder_for_chdir = out
        .root_folder
        .clone()
        .or_else(|| out.scalaris_folder.clone())
        .filter(|f| !f.is_empty() && is_dir(f));
    out.folder_chdir = folder_for_chdir;

    // Step 4: `/ind:<a>,<b>`.
    if let Some((a, b)) = scan_ind(command_line) {
        if a == 0 || b == 0 {
            out.ind_pair = Some((-2, -2));
            out.ind_pipe = false;
        } else {
            out.ind_pipe = a >= 0 && b >= 0;
            out.ind_pair = Some((a, b));
        }
    }

    // Step 5: the stage flags, each set iff its token occurs.
    let mut stage = StageFlags {
        breps: command_line.contains("/breps"),
        contacts: command_line.contains("/contacts"),
        meshes: command_line.contains("/meshes"),
        meshpreview: command_line.contains("/meshpreview"),
        datacheck: command_line.contains("/datacheck"),
        results: command_line.contains("/results"),
        refine: command_line.contains("/refine"),
        surfacemeshonly: command_line.contains("/surfacemeshonly"),
        couplethermalresults: command_line.contains("/couplethermalresults"),
        fatigue: command_line.contains("/fatigue"),
        mapresults: command_line.contains("/mapresults"),
        dumpdeck: command_line.contains("/dumpdeck"),
        noedges: command_line.contains("/noedges"),
    };
    out.stage = stage.clone();

    // The final edge flag: the `ShowEdgeResults` lookup with the default
    // "not `/noedges`", taken as non-zero.
    out.show_edge_results = lookup("ShowEdgeResults", i32::from(!stage.noedges)) != 0;

    // Step 6: `/surfacemeshonly` additionally sets `CW_SOLVER_SurfaceMeshOnly=1`.
    if stage.surfacemeshonly {
        env_writes.push(EnvWrite::set("CW_SOLVER_SurfaceMeshOnly", "1"));
    }

    // Step 7: regularisation is on iff `/noregularize` is absent **and**
    // (`/regularize` or `/breps` is present).
    out.regularize = !command_line.contains("/noregularize")
        && (command_line.contains("/regularize") || stage.breps);

    // Step 8: `/mapresults` sets the map-source folder to the root folder.
    if stage.mapresults {
        out.map_source_folder = out.root_folder.clone();
    }

    // Steps 9–10: the output modes. `/meshpreview` forces the mesh-output
    // mode to 1; otherwise the single character after the token is parsed.
    if stage.meshpreview {
        out.mesh_output_mode = 1;
    } else if let Some(mode) = single_char_mode(command_line, "/meshoutput:") {
        out.mesh_output_mode = mode;
    }
    if let Some(mode) = single_char_mode(command_line, "/resultoutput:") {
        out.result_output_mode = mode;
    }

    // Step 11: `/export` (or `/datacheck`) sets the export flag and clears
    // the `/results`, `/couplethermalresults`, `/fatigue` flags and both
    // output modes.
    if command_line.contains("/export") || stage.datacheck {
        out.export = true;
        stage.results = false;
        stage.couplethermalresults = false;
        stage.fatigue = false;
        out.mesh_output_mode = 0;
        out.result_output_mode = 0;
        out.stage = stage.clone();
    }

    // Step 12: `/clientdataversion:` — the text up to the first space, tab,
    // CR or LF goes into the environment; when the token is absent the
    // process still removes any inherited value.
    match clientdataversion_text(command_line) {
        Some(text) => env_writes.push(EnvWrite::set("CW_SOLVER_CLIENTDATAVERSION", &text)),
        None => env_writes.push(EnvWrite::remove("CW_SOLVER_CLIENTDATAVERSION")),
    }

    // Step 13: `/nastran:` — the single character after the token, parsed
    // with `wcstoul`, exported as `CW_SOLVER_Nastran`.
    if let Some(n) = single_char_mode(command_line, "/nastran:") {
        out.nastran = Some(n);
        env_writes.push(EnvWrite::set("CW_SOLVER_Nastran", &n.to_string()));
    }

    // Step 14: `/conforming`.
    if command_line.contains("/conforming") {
        out.conforming = true;
        env_writes.push(EnvWrite::set("CW_SOLVER_ConformingMeshAtContacts", "1"));
    }

    // Steps 15–17: the derived paths and the collector file path, from the
    // root folder.
    if let Some(folder) = &out.root_folder {
        out.derived_paths = Some(derived_paths(folder, stage.surfacemeshonly));
        out.work_folders = Some((format!("{folder}/surface"), format!("{folder}/volume")));
        out.default_collector_path = Some(folder.clone());
    }

    // Step 16: `/muteasserts`.
    if command_line.contains("/muteasserts") {
        out.mute_asserts = true;
    }

    out.env_writes = env_writes;
    Ok(out)
}

/// The filesystem directory test the step 3 chdir uses.
#[must_use]
pub fn fs_is_dir(path: &str) -> bool {
    std::path::Path::new(path).is_dir()
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A lookup over a fixed map.
    fn map_lookup<'a>(
        map: &'a std::collections::HashMap<String, i32>,
    ) -> impl Fn(&str, i32) -> i32 + 'a {
        move |name, default| map.get(name).copied().unwrap_or(default)
    }

    /// The registry branch of `registry_int` over a fixed map.
    fn registry_lookup<'a>(
        map: &'a std::collections::HashMap<String, i32>,
    ) -> impl Fn(&str) -> Option<i32> + 'a {
        move |name| map.get(name).copied()
    }

    fn args(list: &[&str]) -> Vec<String> {
        list.iter().map(|s| (*s).to_owned()).collect()
    }

    // -- §6.2 entry and early exits -----------------------------------------

    #[test]
    fn early_exit_on_empty_or_automation() {
        assert!(early_exit(""));
        assert!(early_exit("/automation"));
        // The lower-cased copy is consulted: any case of the token exits.
        assert!(early_exit("run /AUTOMATION now"));
        // A run proceeds otherwise.
        assert!(!early_exit("/breps /folder work"));
    }

    #[test]
    fn lowered_copy_and_debug_env() {
        assert_eq!(lowered_copy("/Fusion /Automation"), "/fusion /automation");
        let fx = debug_env_effects(Some("1"), None);
        assert!(fx.message_box && !fx.log_append);
        // The value "0" does not fire the message box.
        assert!(!debug_env_effects(Some("0"), None).message_box);
        assert!(debug_env_effects(None, Some("")).log_append);
    }

    // -- §6.2 switch lookup ---------------------------------------------------

    #[test]
    fn registry_int_prefers_environment_then_registry() {
        let mut registry = std::collections::HashMap::new();
        registry.insert("ShowEdgeResults".to_owned(), 7);
        let env = |key: &str| match key {
            "CW_SOLVER_ShowEdgeResults" => Some("100abc".to_owned()),
            _ => None,
        };
        // The environment branch parses a decimal prefix with trailing text
        // and never retries the registry.
        assert_eq!(
            registry_int("ShowEdgeResults", 0, &env, &registry_lookup(&registry)),
            100
        );
        // A failed extraction (no digits) leaves zero, never the registry.
        let env2 = |key: &str| {
            if key == "CW_SOLVER_ShowEdgeResults" {
                Some(String::new())
            } else {
                None
            }
        };
        assert_eq!(
            registry_int("ShowEdgeResults", 0, &env2, &registry_lookup(&registry)),
            0
        );
        // Absent environment: the registry DWORD.
        let env3 = |_key: &str| None;
        assert_eq!(
            registry_int("ShowEdgeResults", 0, &env3, &registry_lookup(&registry)),
            7
        );
        // Absent everywhere: the default.
        let empty = std::collections::HashMap::new();
        assert_eq!(
            registry_int("ShowEdgeResults", 3, &env3, &registry_lookup(&empty)),
            3
        );
    }

    #[test]
    fn stoi_prefix_shapes() {
        assert_eq!(stoi_prefix("42"), 42);
        assert_eq!(stoi_prefix("  -17x"), -17);
        assert_eq!(stoi_prefix("12345678901234567890"), i32::MAX);
        assert_eq!(stoi_prefix("no digits"), 0);
    }

    #[test]
    fn switch_defaults_table() {
        // The twelve specified defaults (ext §6.2).
        assert_eq!(SWITCH_DEFAULTS.len(), 12);
        assert!(SWITCH_DEFAULTS.contains(&("SCAResults", -1)));
        assert!(SWITCH_DEFAULTS.contains(&("VolMeshMode", -1)));
        assert!(SWITCH_DEFAULTS.contains(&("AutoMidSurfaceSolidContacts", 1)));
        // The meshing dispatch.
        assert_eq!(mesh_dispatch(4), MeshDispatch::Unified);
        assert_eq!(mesh_dispatch(5), MeshDispatch::AutoMesh);
        assert_eq!(mesh_dispatch(-1), MeshDispatch::Legacy);
    }

    #[test]
    fn startup_settings() {
        let mut map = std::collections::HashMap::new();
        map.insert("DataCollectorEnabled".to_owned(), 1);
        map.insert("GhostWorker".to_owned(), 2);
        let state = startup_state("/breps", &map_lookup(&map));
        // HostSim defaults to 0: the command line is exported.
        assert!(
            state
                .env_writes
                .contains(&EnvWrite::set("CW_SOLVER_CommandLine", "/breps"))
        );
        // VolMeshMode defaults to −1 (negative): reset to 4.
        assert!(
            state
                .env_writes
                .contains(&EnvWrite::set("CW_SOLVER_VolMeshMode", "4"))
        );
        assert!(state.adp_collector && state.default_collector);
        assert_eq!(state.ghost_worker, 2);
        // HostSim 1 suppresses the command-line export.
        map.insert("HostSim".to_owned(), 1);
        let state = startup_state("/breps", &map_lookup(&map));
        assert!(
            !state
                .env_writes
                .iter()
                .any(|w| w.key == "CW_SOLVER_CommandLine")
        );
    }

    // -- §6.2 parser steps ------------------------------------------------------

    #[test]
    fn folder_remainder_of_the_line() {
        // Everything after `/folder` plus one separator, to the end: tokens
        // placed after `/folder` become part of the path.
        assert_eq!(
            folder_remainder("/folder /tmp/work /results").as_deref(),
            Some("/tmp/work /results")
        );
        // One more skip when the remainder starts with a space.
        assert_eq!(folder_remainder("/folder  work").as_deref(), Some("work"));
        // Leading and trailing quotes are stripped.
        assert_eq!(
            folder_remainder("/folder \"/tmp/work\"").as_deref(),
            Some("/tmp/work")
        );
        assert_eq!(folder_remainder("/breps").as_deref(), None);
    }

    #[test]
    fn ind_pair_semantics() {
        let map = std::collections::HashMap::new();
        let lookup = map_lookup(&map);
        let parse = |cl: &str| parse(cl, &[], &lookup, &|_: &str| false).unwrap();
        // Either zero: both stored as −2, no pipe.
        let p = parse("/ind:0,3");
        assert_eq!(p.ind_pair, Some((-2, -2)));
        assert!(!p.ind_pipe);
        // Both ≥ 0: the pipe is created on those descriptors.
        let p = parse("/ind:1,2");
        assert_eq!(p.ind_pair, Some((1, 2)));
        assert!(p.ind_pipe);
        // A negative other than the zero case leaves no pipe.
        let p = parse("/ind:-1,2");
        assert_eq!(p.ind_pair, Some((-1, 2)));
        assert!(!p.ind_pipe);
        // A failed scan leaves no ind state.
        let p = parse("/ind:abc");
        assert_eq!(p.ind_pair, None);
    }

    #[test]
    fn stage_flags_and_edge_default() {
        let map = std::collections::HashMap::new();
        let lookup = map_lookup(&map);
        let p = parse("/results /noedges /mapresults", &[], &lookup, &|_: &str| {
            false
        })
        .unwrap();
        assert!(p.stage.results && p.stage.noedges && p.stage.mapresults);
        // ShowEdgeResults defaults to "not /noedges" = 0 here.
        assert!(!p.show_edge_results);
        // Without /noedges the default is 1.
        let p = parse("/results", &[], &lookup, &|_: &str| false).unwrap();
        assert!(p.show_edge_results);
        // The registry can override either way.
        let mut overridden = std::collections::HashMap::new();
        overridden.insert("ShowEdgeResults".to_owned(), 0);
        let p = parse("/results", &[], &map_lookup(&overridden), &|_: &str| false).unwrap();
        assert!(!p.show_edge_results);
    }

    #[test]
    fn regularise_and_map_and_surfacing() {
        let map = std::collections::HashMap::new();
        let lookup = map_lookup(&map);
        let p = parse("/regularize", &[], &lookup, &|_: &str| false).unwrap();
        assert!(p.regularize);
        let p = parse("/breps", &[], &lookup, &|_: &str| false).unwrap();
        assert!(p.regularize);
        let p = parse("/regularize /noregularize", &[], &lookup, &|_: &str| false).unwrap();
        assert!(!p.regularize);
        let p = parse("/regularize", &[], &lookup, &|_: &str| false).unwrap();
        assert!(p.regularize);
        // /mapresults sets the map-source folder to the root folder.
        let p = parse("/mapresults /folder work", &[], &lookup, &|_: &str| false).unwrap();
        assert_eq!(p.map_source_folder.as_deref(), Some("work"));
        // /surfacemeshonly sets the env and the project.json mesh path.
        let p = parse("/surfacemeshonly /folder work", &[], &lookup, &|_: &str| {
            false
        })
        .unwrap();
        assert!(
            p.env_writes
                .contains(&EnvWrite::set("CW_SOLVER_SurfaceMeshOnly", "1"))
        );
        assert_eq!(
            p.derived_paths.unwrap().mesh,
            "work/project.json".to_owned()
        );
    }

    #[test]
    fn output_modes_and_export_clearing() {
        let map = std::collections::HashMap::new();
        let lookup = map_lookup(&map);
        // The controller passes /meshoutput:3.
        let p = parse("/meshoutput:3", &[], &lookup, &|_: &str| false).unwrap();
        assert_eq!(p.mesh_output_mode, 3);
        // A non-digit first character gives 0; extra digits are ignored.
        let p = parse("/meshoutput:x3", &[], &lookup, &|_: &str| false).unwrap();
        assert_eq!(p.mesh_output_mode, 0);
        // /meshpreview forces the mesh-output mode to 1.
        let p = parse("/meshpreview /meshoutput:3", &[], &lookup, &|_: &str| false).unwrap();
        assert_eq!(p.mesh_output_mode, 1);
        // /export clears the three result flags and both output modes.
        let p = parse(
            "/results /couplethermalresults /fatigue /meshoutput:3 /resultoutput:2 /export",
            &[],
            &lookup,
            &|_: &str| false,
        )
        .unwrap();
        assert!(p.export);
        assert!(!p.stage.results && !p.stage.couplethermalresults && !p.stage.fatigue);
        assert_eq!(p.mesh_output_mode, 0);
        assert_eq!(p.result_output_mode, 0);
        // /datacheck clears too.
        let p = parse(
            "/datacheck /results /resultoutput:1",
            &[],
            &lookup,
            &|_: &str| false,
        )
        .unwrap();
        assert!(p.export && !p.stage.results && p.result_output_mode == 0);
    }

    #[test]
    fn clientdataversion_and_nastran_and_conforming() {
        let map = std::collections::HashMap::new();
        let lookup = map_lookup(&map);
        // The text runs up to the first space, tab, CR or LF.
        let p = parse(
            "/clientdataversion:2024.1\tmore",
            &[],
            &lookup,
            &|_: &str| false,
        )
        .unwrap();
        assert!(
            p.env_writes
                .contains(&EnvWrite::set("CW_SOLVER_CLIENTDATAVERSION", "2024.1"))
        );
        // Absent token: the removal form still runs.
        let p = parse("/breps", &[], &lookup, &|_: &str| false).unwrap();
        assert!(
            p.env_writes
                .contains(&EnvWrite::remove("CW_SOLVER_CLIENTDATAVERSION"))
        );
        // /nastran: the single character, exported.
        let p = parse("/nastran:2", &[], &lookup, &|_: &str| false).unwrap();
        assert_eq!(p.nastran, Some(2));
        assert!(
            p.env_writes
                .contains(&EnvWrite::set("CW_SOLVER_Nastran", "2"))
        );
        // /conforming.
        let p = parse("/conforming", &[], &lookup, &|_: &str| false).unwrap();
        assert!(p.conforming);
        assert!(
            p.env_writes
                .contains(&EnvWrite::set("CW_SOLVER_ConformingMeshAtContacts", "1"))
        );
    }

    #[test]
    fn derived_paths_and_work_folders() {
        let map = std::collections::HashMap::new();
        let lookup = map_lookup(&map);
        let p = parse("/folder work", &[], &lookup, &|_: &str| false).unwrap();
        let paths = p.derived_paths.unwrap();
        assert_eq!(paths.res, "work/0.res");
        assert_eq!(paths.res_light, "work/0.res_light");
        assert_eq!(paths.mesh, "work/0.msh");
        assert_eq!(paths.mesh_light, "work/0.msh_light");
        assert_eq!(paths.results_attribs, "work/resultsAttribs.xml");
        let (surface, volume) = p.work_folders.unwrap();
        assert_eq!(surface, "work/surface");
        assert_eq!(volume, "work/volume");
        assert_eq!(p.default_collector_path.as_deref(), Some("work"));
    }

    #[test]
    fn folder_chdir_when_directory_exists() {
        let map = std::collections::HashMap::new();
        let lookup = map_lookup(&map);
        let p = parse("/folder work", &[], &lookup, &|path: &str| path == "work").unwrap();
        assert_eq!(p.root_folder.as_deref(), Some("work"));
        assert_eq!(p.folder_chdir.as_deref(), Some("work"));
        // A non-existent directory: no change.
        let p = parse("/folder work", &[], &lookup, &|_: &str| false).unwrap();
        assert_eq!(p.root_folder.as_deref(), Some("work"));
        assert_eq!(p.folder_chdir, None);
    }

    // -- §6.2 argv parser -------------------------------------------------------

    #[test]
    fn argv_exact_matches() {
        let out = parse_argv(&args(&["/scalaris", "study1", "--log", "run.log", "-d"])).unwrap();
        assert_eq!(out.scalaris_folder.as_deref(), Some("study1"));
        assert_eq!(out.log_file.as_deref(), Some("run.log"));
        assert!(out.debug_flag);
        // All three debug spellings set the same flag.
        assert!(parse_argv(&args(&["--debug"])).unwrap().debug_flag);
        assert!(parse_argv(&args(&["--writeDebugData"])).unwrap().debug_flag);
        // /fusion and --version.
        let out = parse_argv(&args(&["/fusion", "--version"])).unwrap();
        assert!(out.fusion && out.write_out_version);
        // Anything else is ignored.
        let out = parse_argv(&args(&["/unknown"])).unwrap();
        assert_eq!(out, ArgvOutcome::default());
    }

    #[test]
    fn argv_missing_argument_throws() {
        let err = parse_argv(&args(&["/scalaris"])).unwrap_err();
        assert_eq!(err.code(), crate::error::ErrorCode::BadApiCall);
        let err = parse_argv(&args(&["-l"])).unwrap_err();
        assert_eq!(err.code(), crate::error::ErrorCode::BadApiCall);
    }

    #[test]
    fn argv_parser_runs_only_with_fusion_substring() {
        let map = std::collections::HashMap::new();
        let lookup = map_lookup(&map);
        // Without /fusion the argv parser does not run: the scalaris folder
        // is not set even though the argument is present.
        let p = parse(
            "/breps",
            &args(&["/scalaris", "study1"]),
            &lookup,
            &|_: &str| false,
        )
        .unwrap();
        assert_eq!(p.scalaris_folder, None);
        // With /fusion the argv parser runs and its folder wins over the
        // /folder substring step (step 3 applies only when the argv parser
        // did not set a folder).
        let p = parse(
            "/fusion /folder substring",
            &args(&["/scalaris", "study1"]),
            &lookup,
            &|_: &str| false,
        )
        .unwrap();
        assert!(p.fusion_session);
        assert_eq!(p.scalaris_folder.as_deref(), Some("study1"));
        assert_eq!(p.root_folder, None);
    }

    #[test]
    fn substring_matching_catches_tokens_in_paths() {
        let map = std::collections::HashMap::new();
        let lookup = map_lookup(&map);
        // A path argument that happens to contain a token also enables that
        // option (ext §6.2: reproduce this).
        let p = parse("/folder x/results", &[], &lookup, &|_: &str| false).unwrap();
        assert!(p.stage.results);
        assert_eq!(p.root_folder.as_deref(), Some("x/results"));
    }
}
