//! Local additive process-simulation passes and line-oriented solver signals.
use super::fea_input::FeaOperationInput;
use crate::{
    error::{CamError, CamResult},
    extended_enums::AdditiveFEAGenerationType as Generation,
};
use serde_json::Value;
use std::{
    fs,
    io::{self, Write},
    path::{Path, PathBuf},
    process::Command,
};

/// One event. Unrecognized records retain their payload for newer solver versions.
#[derive(Clone, Debug, PartialEq)]
pub enum Signal {
    /// Percent complete.
    Progress(f64),
    /// Solver information such as timing, file completion and layer counts.
    Information(Value),
    /// Diagnostic with original type, code, tag and substitution variables.
    Message {
        /// Severity.
        kind: String,
        /// Message catalog code.
        code: i64,
        /// Optional diagnostic identifier.
        tag: Option<String>,
        /// Positional arguments.
        variables: Vec<Value>,
    },
    /// Other structured output, including input base and working directory.
    Other(Value),
}

/// Read a solver JSON-lines stream without modifying the raw log.
pub fn read_signals(text: &str) -> CamResult<Vec<Signal>> {
    let invalid = || CamError::unexpected("invalid process simulation signal file");
    let mut lines = text
        .lines()
        .filter(|l| !l.trim().is_empty())
        .map(|l| serde_json::from_str::<Value>(l).map_err(|_| invalid()));
    if lines
        .next()
        .ok_or_else(invalid)??
        .get("schema")
        .and_then(Value::as_str)
        != Some("simsignal-1.0")
    {
        return Err(invalid());
    }
    lines
        .map(|line| {
            let v = line?;
            if !v.is_object() {
                return Err(invalid());
            }
            Ok(if let Some(p) = v.get("progress") {
                Signal::Progress(p.as_f64().ok_or_else(invalid)?)
            } else if let Some(i) = v.get("information") {
                Signal::Information(i.clone())
            } else if let Some(m) = v.get("message") {
                Signal::Message {
                    code: m["code"].as_i64().ok_or_else(invalid)?,
                    kind: m["type"].as_str().ok_or_else(invalid)?.into(),
                    variables: match m.get("variables") {
                        Some(vars) => vars.as_array().ok_or_else(invalid)?.clone(),
                        None => Vec::new(),
                    },
                    tag: m["tag"].as_str().map(str::to_owned),
                }
            } else {
                Signal::Other(v)
            })
        })
        .collect()
}

/// One completed solver process, including error exits.
#[derive(Clone, Debug, PartialEq)]
pub struct Pass {
    /// Deck on disk.
    pub input: PathBuf,
    /// Exit code or None for a process killed by a signal.
    pub exit_code: Option<i32>,
    /// Standard output.
    pub stdout: Vec<u8>,
    /// Standard error.
    pub stderr: Vec<u8>,
    /// Structured events when produced by this run.
    pub signals: Vec<Signal>,
}
impl Pass {
    /// A nonzero exit or explicit solver error stops dependent work.
    pub fn succeeded(&self) -> bool {
        self.exit_code == Some(0)
            && !self
                .signals
                .iter()
                .any(|s| matches!(s,Signal::Message{kind,..} if kind.eq_ignore_ascii_case("error")))
    }
}

fn publish(input: &Path, text: &str) -> io::Result<()> {
    let temp = input.with_extension(uuid::Uuid::new_v4().to_string());
    let mut file = fs::File::create_new(&temp)?;
    let result = file.write_all(text.as_bytes());
    drop(file);
    let result = result.and_then(|()| fs::rename(&temp, input));
    if result.is_err() {
        let _ = fs::remove_file(temp);
    }
    result
}

impl FeaOperationInput {
    /// Run an explicitly supplied local solver on the applied deck, thermal pass first.
    /// For PRM generation supply the parameter generator executable instead.
    /// A study directory admits one writer at a time.
    pub fn run_local(&self, executable: &Path) -> CamResult<Vec<Pass>> {
        let generation = Generation::from_value(self.generation_type())
            .ok_or_else(|| CamError::bad_call("invalid generation type"))?;
        if self.text().is_empty() {
            return Err(CamError::bad_call("apply a deck before solving"));
        }
        let ioerr = |e: io::Error| CamError::unexpected(e.to_string());
        let exe = executable.canonicalize().map_err(ioerr)?;
        let dir = self.work_directory();
        fs::create_dir_all(dir).map_err(ioerr)?;
        struct Lock(PathBuf);
        impl Drop for Lock {
            fn drop(&mut self) {
                let _ = fs::remove_file(&self.0);
            }
        }
        let path = dir.join(".process.lock");
        fs::File::create_new(&path).map_err(ioerr)?;
        let _lock = Lock(path);
        let mut runs = Vec::new();
        let dependency = self
            .dependent_thermal_study()
            .zip(self.thermal_text())
            .filter(|_| generation == Generation::Result);
        for (name, deck) in dependency
            .into_iter()
            .chain([(self.study_file_name(), self.text())])
        {
            let input = dir.join(name);
            publish(&input, deck).map_err(ioerr)?;
            let signal = input.with_extension(if generation == Generation::PRM {
                "prmsimsignal"
            } else {
                "simsignal"
            });
            let before = fs::metadata(&signal).ok().and_then(|m| m.modified().ok());
            let output = Command::new(&exe)
                .current_dir(dir)
                .args((generation == Generation::MeshPreCheck).then_some("-m"))
                .arg(name)
                .output()
                .map_err(ioerr)?;
            let signals = match fs::metadata(&signal) {
                Ok(m) if before.is_none() || m.modified().ok() != before => {
                    read_signals(&fs::read_to_string(&signal).map_err(ioerr)?)?
                }
                Ok(_) => Vec::new(),
                Err(e) if e.kind() == io::ErrorKind::NotFound => Vec::new(),
                Err(e) => return Err(ioerr(e)),
            };
            let pass = Pass {
                input,
                exit_code: output.status.code(),
                stdout: output.stdout,
                stderr: output.stderr,
                signals,
            };
            let failed = !pass.succeeded();
            runs.push(pass);
            if failed {
                break;
            }
        }
        Ok(runs)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn read_progress_and_failures() {
        let signals=read_signals("{\"schema\":\"simsignal-1.0\"}\r\n{\"progress\":45.5}\n{\"message\":{\"type\":\"error\",\"code\":179,\"variables\":[\"test\"],\"tag\":\"A\"}}\r\n").unwrap();
        assert_eq!(signals[0], Signal::Progress(45.5));
        assert!(matches!(signals[1], Signal::Message { code: 179, .. }));
        assert!(
            !Pass {
                input: PathBuf::new(),
                signals,
                exit_code: Some(0),
                stdout: vec![],
                stderr: vec![]
            }
            .succeeded()
        );
        assert!(read_signals("{}").is_err());
    }
    #[cfg(unix)]
    #[test]
    fn staged_thermal_dependency_and_mesh_only() {
        use crate::additive::fea::DeckBuilder;
        use std::os::unix::fs::PermissionsExt;
        let dir = std::env::temp_dir().join(uuid::Uuid::new_v4().to_string());
        fs::create_dir(&dir).unwrap();
        let solver = dir.join("solve");
        fs::write(
            &solver,
            r#"#!/bin/sh
set -e
if [ "$1" = "-m" ]; then test "$2" = pan_mechanical.in && echo preview; exit; fi
if [ "$1" = pan_thermal.in ]; then
    grep -q '^2$' "$1"
    echo ok > dependency
else
    grep -q '^4$' "$1"
    test -f dependency
fi
"#,
        )
        .unwrap();
        fs::set_permissions(&solver, fs::Permissions::from_mode(0o700)).unwrap();
        let deck = DeckBuilder::create();
        deck.append(Some(&deck.create_generic_card("*ANTP", "24")))
            .unwrap();
        let mut input = FeaOperationInput::with_work_directory(dir.clone());
        input.apply_deck(Some(&deck)).unwrap();
        let failed = input.run_local(Path::new("/bin/false")).unwrap();
        assert_eq!(failed.len(), 1);
        assert!(!failed[0].succeeded());
        assert!(!dir.join("pan_mechanical.in").exists());
        let passes = input.run_local(&solver).unwrap();
        assert_eq!(passes.len(), 2);
        assert!(passes.iter().all(Pass::succeeded));
        input
            .set_generation_type(Generation::MeshPreCheck.value())
            .unwrap();
        let preview = input.run_local(&solver).unwrap();
        assert_eq!(preview.len(), 1);
        assert_eq!(preview[0].stdout, b"preview\n");
        fs::remove_dir_all(&dir).unwrap();
    }
}
