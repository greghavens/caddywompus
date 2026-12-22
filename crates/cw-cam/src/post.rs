//! Post processing: the command line the CAM kernel builds for the post engine, the engine's
//! option parser and exit codes, post property precedence, and running a local post engine.

use std::collections::BTreeMap;
use std::path::{Path, PathBuf};

/// Every option the post engine knows, in its table order.
pub const OPTIONS: [&str; 47] = [
    "--help",
    "--noworkmapping",
    "--include",
    "--log",
    "--simpleLog",
    "--analytics",
    "--locale",
    "--progress",
    "--machine",
    "--format",
    "--lang",
    "--timeout",
    "--shorten",
    "--quiet",
    "--time",
    "--verbose",
    "--debug",
    "--debugentry",
    "--debugall",
    "--debugreallyall",
    "--warningsaserrors",
    "--noprogress",
    "--version",
    "--nointeraction",
    "--allowui",
    "--sandbox",
    "--chotay",
    "--noheader",
    "--nobackup",
    "--noeditor",
    "--novalidation",
    "--reorderbytools",
    "--interrogate",
    "--interrogationVersion",
    "--settings",
    "--merge",
    "--security",
    "--encrypt",
    "--decrypt",
    "--properties",
    "--property",
    "--cascadingProperty",
    "--cascade",
    "--postSettingsSpec",
    "--workdir",
    "--license",
    "--sim",
];

/// Number of operands an option takes.
#[must_use]
pub fn operand_count(option: &str) -> Option<usize> {
    Some(match option {
        "--property" | "--cascadingProperty" => 2,
        "--include" | "--log" | "--simpleLog" | "--analytics" | "--locale" | "--progress"
        | "--machine" | "--format" | "--lang" | "--timeout" | "--shorten" | "--security"
        | "--encrypt" | "--decrypt" | "--properties" | "--cascade" | "--postSettingsSpec"
        | "--workdir" | "--license" | "--sim" => 1,
        o if OPTIONS.contains(&o) => 0,
        _ => return None,
    })
}

/// Post engine exit codes.
pub mod exit {
    /// Success.
    pub const SUCCESS: i32 = 0;
    /// Unspecified failure.
    pub const FAILURE: i32 = 1;
    /// Corrupted executable.
    pub const CORRUPTED: i32 = 2;
    /// Configuration failed to load.
    pub const CONFIG_LOAD: i32 = 100;
    /// Configuration file empty.
    pub const CONFIG_EMPTY: i32 = 101;
    /// Initialisation failed.
    pub const INIT: i32 = 102;
    /// Configuration evaluation failed.
    pub const CONFIG_EVAL: i32 = 103;
    /// Invalid machine configuration.
    pub const MACHINE: i32 = 104;
    /// Intermediate file failed to load.
    pub const INPUT_LOAD: i32 = 200;
    /// Unknown intermediate format.
    pub const INPUT_FORMAT: i32 = 201;
    /// Output file failed to open.
    pub const OUTPUT_OPEN: i32 = 300;
    /// Log file failed to open.
    pub const LOG_OPEN: i32 = 400;
    /// Post processing failed.
    pub const POST_FAILED: i32 = 500;
    /// Post processing aborted.
    pub const ABORTED: i32 = 501;
    /// Post processing timed out.
    pub const TIMED_OUT: i32 = 502;
}

/// The message the kernel shows for an exit code (any other value is an unknown error).
#[must_use]
pub fn exit_code_message(code: i32) -> &'static str {
    match code {
        exit::FAILURE => "post processing failed for an unspecified reason",
        exit::CORRUPTED => "the post engine executable is corrupted",
        exit::CONFIG_LOAD => "the post configuration could not be loaded",
        exit::CONFIG_EMPTY => "the post configuration file is empty",
        exit::INIT => "the post engine could not be initialized",
        exit::CONFIG_EVAL => "the post configuration could not be evaluated",
        exit::MACHINE => "the machine configuration is not valid",
        exit::INPUT_LOAD => "the intermediate NC file could not be loaded",
        exit::INPUT_FORMAT => "the intermediate NC file has an unknown format",
        exit::OUTPUT_OPEN => "the output file could not be opened",
        exit::LOG_OPEN => "the log file could not be opened",
        exit::POST_FAILED => "post processing failed",
        exit::ABORTED => "post processing was aborted",
        exit::TIMED_OUT => "post processing timed out",
        _ => "post processing failed with an unknown error",
    }
}

/// Inputs of the kernel's command line (local options only: licensing, telemetry and hosted
/// session options are never passed).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct PostRunSettings {
    /// Locale file.
    pub locale: Option<PathBuf>,
    /// JSON property file, passed only when one already exists (see [`property_file_path`]);
    /// the kernel never writes it.
    pub properties_file: Option<PathBuf>,
    /// First `--property` collection: `programName`, `programComment`, `unit`, the recognised
    /// built-in overrides (prefix stripped) and model-image path and type (name, value as a
    /// script literal).
    pub builtin_properties: Vec<(String, String)>,
    /// Second `--property` collection: the user's post properties.
    pub user_properties: Vec<(String, String)>,
    /// Simulation stream output, when requested.
    pub sim_file: Option<PathBuf>,
    /// Cascading post.
    pub cascade: Option<PathBuf>,
    /// Language id.
    pub lang: Option<String>,
    /// Post-settings specification (passed when the machine carries post settings).
    pub post_settings_spec: Option<PathBuf>,
    /// Reduced log.
    pub simple_log: Option<PathBuf>,
    /// Run sandboxed.
    pub sandbox: bool,
    /// Progress file (only when it could be set up).
    pub progress: Option<PathBuf>,
    /// Post configuration.
    pub configuration: PathBuf,
    /// Intermediate NC file.
    pub input: PathBuf,
    /// Output file.
    pub output: PathBuf,
    /// Log file.
    pub log: PathBuf,
}

fn s(p: &Path) -> String {
    p.to_string_lossy().into_owned()
}

/// The argument list in the kernel's order: `--allowui`, locale, property file, the two
/// property collections, simulation stream, `--noeditor`, cascade, log, language, then the
/// post-settings specification, reduced log, sandbox and progress, then the three positional
/// paths.
#[must_use]
pub fn command_line(r: &PostRunSettings) -> Vec<String> {
    let mut a = vec!["--allowui".to_string()];
    if let Some(l) = &r.locale {
        a.extend(["--locale".into(), s(l)]);
    }
    if let Some(p) = &r.properties_file {
        a.extend(["--properties".into(), s(p)]);
    }
    for (n, v) in r.builtin_properties.iter().chain(&r.user_properties) {
        a.extend(["--property".into(), n.clone(), v.clone()]);
    }
    if let Some(sim) = &r.sim_file {
        a.extend(["--sim".into(), s(sim)]);
    }
    a.push("--noeditor".into());
    if let Some(c) = &r.cascade {
        a.extend(["--cascade".into(), s(c)]);
    }
    a.extend(["--log".into(), s(&r.log)]);
    if let Some(l) = r.lang.as_ref().filter(|l| !l.is_empty()) {
        a.extend(["--lang".into(), l.clone()]);
    }
    if let Some(p) = &r.post_settings_spec {
        a.extend(["--postSettingsSpec".into(), s(p)]);
    }
    if let Some(p) = &r.simple_log {
        a.extend(["--simpleLog".into(), s(p)]);
    }
    if r.sandbox {
        a.push("--sandbox".into());
    }
    if let Some(p) = &r.progress {
        a.extend(["--progress".into(), s(p)]);
    }
    a.extend([s(&r.configuration), s(&r.input), s(&r.output)]);
    a
}

/// Run mode selected by the mode switches (the last one given wins).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum RunMode {
    /// Post processing.
    #[default]
    Post,
    /// Print help.
    Help,
    /// Print the version.
    Version,
    /// Print the post's metadata as JSON.
    Interrogate,
    /// Print the interrogation schema version.
    InterrogationVersion,
    /// Write a merged post.
    Merge,
    /// Encrypt with a password.
    Encrypt,
    /// Decrypt with a password.
    Decrypt,
}

/// The engine's parsed command line.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct EngineArgs {
    /// Mode.
    pub mode: RunMode,
    /// Positional paths (configuration, intermediate file, output).
    pub positional: Vec<String>,
    /// Post properties (a later pair with the same name replaces an earlier one).
    pub properties: BTreeMap<String, String>,
    /// Properties for the cascaded post.
    pub cascading_properties: BTreeMap<String, String>,
    /// Property file.
    pub properties_file: Option<String>,
    /// Security level (`--sandbox` = 1000).
    pub security: u32,
    /// Verbosity (quiet 0, default 1, time 2, verbose 3, debug 4-7).
    pub verbosity: u8,
    /// Timeout in microseconds.
    pub timeout_us: Option<u64>,
    /// Maximum blocks per section.
    pub shorten: Option<u32>,
    /// Interaction allowed through the UI.
    pub allow_ui: bool,
    /// All interaction forbidden.
    pub no_interaction: bool,
    /// Password of encrypt/decrypt.
    pub password: Option<String>,
    /// Other single-operand options by name.
    pub values: BTreeMap<String, String>,
    /// Plain flags given.
    pub flags: Vec<String>,
}

impl EngineArgs {
    /// True when the UI interaction listener is installed (`--allowui` without
    /// `--nointeraction`).
    #[must_use]
    pub fn ui_interaction(&self) -> bool {
        self.allow_ui && !self.no_interaction
    }
}

/// Parses `--timeout`: ASCII digits accumulated in unsigned 32 bits; above 429496729 a digit is
/// refused only when adding it to the wrapped tenfold value overflows, otherwise the value
/// wraps. The result in microseconds is minutes × 60,000,000.
///
/// # Errors
/// Empty text, signs, fractions or other characters, or an overflowing final digit.
pub fn parse_timeout(text: &str) -> Result<u64, String> {
    if text.is_empty() || !text.bytes().all(|b| b.is_ascii_digit()) {
        return Err(format!("invalid timeout '{text}'"));
    }
    let mut v: u32 = 0;
    for b in text.bytes() {
        let d = u32::from(b - b'0');
        let ten = v.wrapping_mul(10);
        if v > 429_496_729 && ten.checked_add(d).is_none() {
            return Err(format!("timeout '{text}' is too large"));
        }
        v = ten.wrapping_add(d);
    }
    Ok(u64::from(v) * 60_000_000)
}

/// Parses the engine's command line (without the executable name).
///
/// # Errors
/// An unknown option, a missing operand, a bad number, or more than three positional paths.
pub fn parse_engine_args(args: &[String]) -> Result<EngineArgs, String> {
    let mut e = EngineArgs {
        verbosity: 1,
        ..EngineArgs::default()
    };
    let mut i = 0;
    while i < args.len() {
        let a = args[i].as_str();
        i += 1;
        if !a.starts_with("--") {
            if e.positional.len() == 3 {
                return Err(format!("unexpected argument '{a}'"));
            }
            e.positional.push(a.to_string());
            continue;
        }
        let n = operand_count(a).ok_or_else(|| format!("unknown option '{a}'"))?;
        if i + n > args.len() {
            return Err(format!("option '{a}' needs {n} value(s)"));
        }
        let ops = &args[i..i + n];
        i += n;
        match a {
            "--help" => e.mode = RunMode::Help,
            "--version" => e.mode = RunMode::Version,
            "--interrogate" => e.mode = RunMode::Interrogate,
            "--interrogationVersion" => e.mode = RunMode::InterrogationVersion,
            "--merge" => e.mode = RunMode::Merge,
            "--encrypt" | "--decrypt" => {
                e.mode = if a == "--encrypt" {
                    RunMode::Encrypt
                } else {
                    RunMode::Decrypt
                };
                e.password = Some(ops[0].clone());
            }
            "--property" => {
                e.properties.insert(ops[0].clone(), ops[1].clone());
            }
            "--cascadingProperty" => {
                e.cascading_properties
                    .insert(ops[0].clone(), ops[1].clone());
            }
            "--properties" => e.properties_file = Some(ops[0].clone()),
            "--sandbox" => e.security = 1000,
            "--security" => {
                e.security = ops[0]
                    .parse()
                    .map_err(|_| format!("invalid security level '{}'", ops[0]))?;
            }
            "--quiet" => e.verbosity = 0,
            "--time" => e.verbosity = 2,
            "--verbose" => e.verbosity = 3,
            "--debug" => e.verbosity = 4,
            "--debugentry" => e.verbosity = 5,
            "--debugall" => e.verbosity = 6,
            "--debugreallyall" => e.verbosity = 7,
            "--timeout" => e.timeout_us = Some(parse_timeout(&ops[0])?),
            "--shorten" => {
                e.shorten = Some(
                    ops[0]
                        .parse()
                        .map_err(|_| format!("invalid block count '{}'", ops[0]))?,
                );
            }
            "--allowui" => e.allow_ui = true,
            "--nointeraction" => e.no_interaction = true,
            "--format" => {
                if ops[0] != "CNC" && ops[0] != "APT" {
                    return Err(format!("unknown format '{}'", ops[0]));
                }
                e.values.insert(a.to_string(), ops[0].clone());
            }
            _ if n == 1 => {
                e.values.insert(a.to_string(), ops[0].clone());
            }
            _ => e.flags.push(a.to_string()),
        }
    }
    Ok(e)
}

/// Where a post's JSON property file lives: `<root>/Posts/<post description>.json`, where the
/// root is the output folder override or the application-data folder. Returns the path only
/// when the file exists.
#[must_use]
pub fn property_file_path(root: &Path, post_description: &str) -> Option<PathBuf> {
    let p = root.join("Posts").join(format!("{post_description}.json"));
    p.is_file().then_some(p)
}

/// The text a property-file value turns into before the engine evaluates it as a script
/// expression: booleans and numbers as written, strings raw (so a string must itself hold a
/// script literal, e.g. `"'abc'"`), and null, arrays and objects empty.
#[must_use]
pub fn property_file_value(v: &serde_json::Value) -> String {
    match v {
        serde_json::Value::Bool(_) | serde_json::Value::Number(_) => v.to_string(),
        serde_json::Value::String(s) => s.clone(),
        _ => String::new(),
    }
}

/// Checks merged property values: an empty value cannot be evaluated, which fails the
/// engine's initialisation.
///
/// # Errors
/// [`exit::INIT`] and the offending name.
pub fn check_property_values(props: &BTreeMap<String, String>) -> Result<(), (i32, String)> {
    match props.iter().find(|(_, v)| v.trim().is_empty()) {
        Some((k, _)) => Err((exit::INIT, k.clone())),
        None => Ok(()),
    }
}

/// Merges the property file's values under the explicit `--property` pairs: file entries are
/// added only for names not given explicitly; the `machineDefinedFor` key is skipped.
///
/// # Errors
/// The file is not a JSON object.
pub fn merge_property_file(
    explicit: &BTreeMap<String, String>,
    file_json: &str,
) -> Result<BTreeMap<String, String>, String> {
    let v: serde_json::Value = serde_json::from_str(file_json)
        .map_err(|e| format!("the property file does not parse: {e}"))?;
    let obj = v
        .as_object()
        .ok_or_else(|| "the property file must hold an object".to_string())?;
    let mut out = explicit.clone();
    for (k, val) in obj {
        if k == "machineDefinedFor" || out.contains_key(k) {
            continue;
        }
        out.insert(k.clone(), property_file_value(val));
    }
    Ok(out)
}

/// Formats a property value as the script literal the engine evaluates: strings quoted,
/// numbers and booleans as is.
#[must_use]
pub fn property_literal(v: &serde_json::Value) -> String {
    match v {
        serde_json::Value::String(s) => serde_json::Value::String(s.clone()).to_string(),
        other => other.to_string(),
    }
}

/// Whether the kernel reruns a post without the sandbox after the sandboxed run asked to
/// leave it: without asking when the remembered choice is already "no sandbox", otherwise only
/// on the user's "yes" answer (5). Without a UI host the answer is 1, so there is no rerun.
#[must_use]
pub fn rerun_without_sandbox(remembered_sandbox_on: bool, answer: i32) -> bool {
    !remembered_sandbox_on || answer == 5
}

/// A failure inside the post engine.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum EngineFailure {
    /// Applying the supplied machine configuration failed.
    InvalidMachine,
    /// The output file could not be opened.
    OutputOpen,
    /// The run was aborted.
    Aborted,
    /// No progress within the timeout (the stall watchdog raises the abort flag).
    TimedOut,
    /// Any other failure of the post script.
    Script,
}

/// The exit code the engine produces for a failure. Abort and timeout end as a plain post
/// failure (500): the dedicated codes 501 and 502 are listed but never produced.
#[must_use]
pub fn exit_code_for(f: EngineFailure) -> i32 {
    match f {
        EngineFailure::InvalidMachine => exit::MACHINE,
        EngineFailure::OutputOpen => exit::OUTPUT_OPEN,
        EngineFailure::Aborted | EngineFailure::TimedOut | EngineFailure::Script => {
            exit::POST_FAILED
        }
    }
}

/// Result of running a post engine.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct PostOutcome {
    /// Exit code.
    pub exit_code: i32,
    /// Message for a failure (empty on success).
    pub message: String,
}

/// Runs a local post engine executable with the kernel's command line.
///
/// # Errors
/// The engine could not be started.
pub fn run_engine(engine: &Path, settings: &PostRunSettings) -> std::io::Result<PostOutcome> {
    let status = std::process::Command::new(engine)
        .args(command_line(settings))
        .status()?;
    let code = status.code().unwrap_or(exit::FAILURE);
    Ok(PostOutcome {
        exit_code: code,
        message: if code == 0 {
            String::new()
        } else {
            exit_code_message(code).to_string()
        },
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn option_table() {
        assert_eq!(OPTIONS.len(), 47);
        assert_eq!(OPTIONS[0], "--help");
        assert_eq!(OPTIONS[46], "--sim");
        assert_eq!(operand_count("--property"), Some(2));
        assert_eq!(operand_count("--noeditor"), Some(0));
        assert_eq!(operand_count("--euro"), None);
    }

    #[test]
    fn kernel_command_line_order() {
        let r = PostRunSettings {
            locale: Some("loc.xml".into()),
            builtin_properties: vec![("programName".into(), "'1001'".into())],
            user_properties: vec![("a".into(), "1".into())],
            sim_file: Some("out/p.sim".into()),
            lang: Some("de".into()),
            sandbox: true,
            configuration: "post.cps".into(),
            input: "in.cnc".into(),
            output: "out.nc".into(),
            log: "post.log".into(),
            ..PostRunSettings::default()
        };
        assert_eq!(
            command_line(&r),
            [
                "--allowui",
                "--locale",
                "loc.xml",
                "--property",
                "programName",
                "'1001'",
                "--property",
                "a",
                "1",
                "--sim",
                "out/p.sim",
                "--noeditor",
                "--log",
                "post.log",
                "--lang",
                "de",
                "--sandbox",
                "post.cps",
                "in.cnc",
                "out.nc"
            ]
        );
    }

    fn args(v: &[&str]) -> Vec<String> {
        v.iter().map(|s| s.to_string()).collect()
    }

    #[test]
    fn engine_parser() {
        let e = parse_engine_args(&args(&[
            "--allowui",
            "--property",
            "x",
            "1",
            "--property",
            "x",
            "2",
            "--sandbox",
            "--verbose",
            "--interrogate",
            "--merge",
            "c.cps",
            "i.cnc",
            "o.nc",
        ]))
        .unwrap();
        assert_eq!(e.properties["x"], "2");
        assert_eq!(e.security, 1000);
        assert_eq!(e.verbosity, 3);
        assert_eq!(e.mode, RunMode::Merge);
        assert!(e.ui_interaction());
        assert_eq!(e.positional.len(), 3);
        assert!(parse_engine_args(&args(&["--euro"])).is_err());
        assert!(parse_engine_args(&args(&["--property", "x"])).is_err());
        assert!(parse_engine_args(&args(&["a", "b", "c", "d"])).is_err());
        assert!(parse_engine_args(&args(&["--format", "XML"])).is_err());
        let e = parse_engine_args(&args(&["--allowui", "--nointeraction"])).unwrap();
        assert!(!e.ui_interaction());
    }

    #[test]
    fn timeout_rules() {
        assert_eq!(parse_timeout("0"), Ok(0));
        assert_eq!(parse_timeout("2"), Ok(120_000_000));
        assert!(parse_timeout("").is_err());
        assert!(parse_timeout("-1").is_err());
        assert!(parse_timeout("1.5").is_err());
        assert_eq!(parse_timeout("4294967296"), Ok(0));
        assert_eq!(parse_timeout("4294967295"), Ok(4_294_967_295 * 60_000_000));
    }

    #[test]
    fn property_file_merge_and_literals() {
        let mut explicit = BTreeMap::new();
        explicit.insert("a".to_string(), "1".to_string());
        let m = merge_property_file(
            &explicit,
            r#"{"a": 5, "b": "'x'", "c": 2.5, "d": true, "e": null, "f": [1], "machineDefinedFor": "m"}"#,
        )
        .unwrap();
        assert_eq!(m["a"], "1");
        assert_eq!(m["b"], "'x'");
        assert_eq!(m["c"], "2.5");
        assert_eq!(m["d"], "true");
        assert_eq!(m["e"], "");
        assert_eq!(m["f"], "");
        assert!(!m.contains_key("machineDefinedFor"));
        assert_eq!(
            check_property_values(&m),
            Err((exit::INIT, "e".to_string()))
        );
        assert_eq!(check_property_values(&explicit), Ok(()));
        assert!(merge_property_file(&explicit, "[1]").is_err());
        assert_eq!(property_literal(&serde_json::json!("it's")), "\"it's\"");
        assert_eq!(property_literal(&serde_json::json!(true)), "true");
    }

    #[test]
    fn sandbox_rerun_and_failure_codes() {
        assert!(!rerun_without_sandbox(true, 1));
        assert!(rerun_without_sandbox(true, 5));
        assert!(rerun_without_sandbox(false, 1));
        assert_eq!(exit_code_for(EngineFailure::InvalidMachine), 104);
        assert_eq!(exit_code_for(EngineFailure::OutputOpen), 300);
        assert_eq!(exit_code_for(EngineFailure::Aborted), 500);
        assert_eq!(exit_code_for(EngineFailure::TimedOut), 500);
    }

    #[test]
    fn property_file_location() {
        let root = std::env::temp_dir().join(format!("cw-cam-post-{}", std::process::id()));
        std::fs::create_dir_all(root.join("Posts")).unwrap();
        assert_eq!(property_file_path(&root, "Generic Mill"), None);
        std::fs::write(root.join("Posts").join("Generic Mill.json"), "{}").unwrap();
        assert_eq!(
            property_file_path(&root, "Generic Mill"),
            Some(root.join("Posts").join("Generic Mill.json"))
        );
        std::fs::remove_dir_all(&root).unwrap();
    }

    #[test]
    fn exit_messages() {
        assert_eq!(
            exit_code_message(0),
            "post processing failed with an unknown error"
        );
        assert_eq!(exit_code_message(502), "post processing timed out");
        assert_eq!(exit_code_message(-3), exit_code_message(999));
    }
}
