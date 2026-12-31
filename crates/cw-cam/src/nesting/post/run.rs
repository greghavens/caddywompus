use super::*;
use crate::nesting::{dxf::sanitize_sheet_label, model::ResultSheet};
use std::{
    io,
    path::Component,
    process::{Command, Stdio},
    time::{Duration, Instant},
};

/// Resolved host request. Arguments are a native command line, without
/// the executable. No shell interpolation is performed.
#[derive(Debug, Clone)]
pub struct Invocation {
    /// Program name or path.
    pub program: String,
    /// Working directory.
    pub directory: PathBuf,
    /// Processor arguments.
    pub arguments: String,
    /// Per-action environment assignments.
    pub environment: BTreeMap<String, String>,
}
/// Published result and log of a successful run.
#[derive(Debug)]
pub struct PostedSheet {
    /// Generated processor file.
    pub output: PathBuf,
    /// Action messages.
    pub log: String,
}

#[cfg(not(windows))]
fn words(input: &str) -> Result<Vec<String>, String> {
    let mut result = vec![];
    let mut word = String::new();
    let mut chars = input.chars().peekable();
    let (mut quote, mut started) = (false, false);
    while let Some(c) = chars.next() {
        if !quote && c.is_whitespace() {
            if started {
                result.push(std::mem::take(&mut word));
                started = false
            }
            continue;
        }
        started = true;
        if c == '"' {
            quote = !quote;
            continue;
        }
        if c == '\\' {
            let mut n = 1;
            while chars.next_if_eq(&'\\').is_some() {
                n += 1
            }
            if chars.next_if_eq(&'"').is_some() {
                word.extend(std::iter::repeat_n('\\', n / 2));
                if n % 2 == 0 {
                    quote = !quote
                } else {
                    word.push('"')
                }
            } else {
                word.extend(std::iter::repeat_n('\\', n))
            }
        } else {
            word.push(c)
        }
    }
    if quote {
        return Err("unclosed quote in arguments".into());
    }
    if started {
        result.push(word)
    }
    Ok(result)
}
impl Invocation {
    /// Launch a trusted local processor, with a thirty-second execution limit.
    /// Call only for configurations, parameter values and templates you trust.
    pub fn execute(&self) -> Result<String, String> {
        let mut cmd = Command::new(&self.program);
        cmd.current_dir(&self.directory).stdin(Stdio::null());
        if !self.environment.is_empty() {
            cmd.env_clear().envs(&self.environment);
        }
        #[cfg(windows)]
        {
            use std::os::windows::process::CommandExt;
            cmd.raw_arg(&self.arguments);
        }
        #[cfg(not(windows))]
        cmd.args(words(&self.arguments)?);
        let log = self
            .directory
            .join(format!(".{}.log", uuid::Uuid::new_v4()));
        let file = fs::File::create_new(&log).map_err(reason)?;
        cmd.stderr(file.try_clone().map_err(reason)?).stdout(file);
        let result = (|| {
            let mut child = cmd.spawn().map_err(reason)?;
            let start = Instant::now();
            loop {
                match child.try_wait() {
                    Ok(Some(status)) => {
                        let text =
                            String::from_utf8_lossy(&fs::read(&log).map_err(reason)?).into_owned();
                        if !status.success() {
                            return Err(format!("processor exited with {status}: {text}"));
                        }
                        return Ok(text);
                    }
                    Ok(None) if start.elapsed() < Duration::from_secs(30) => {
                        std::thread::sleep(Duration::from_millis(10))
                    }
                    other => {
                        let _ = child.kill();
                        let _ = child.wait();
                        return Err(other
                            .err()
                            .map(reason)
                            .unwrap_or_else(|| "processor timed out".into()));
                    }
                }
            }
        })();
        drop(cmd);
        let _ = fs::remove_file(log);
        result
    }
}
fn reason(e: io::Error) -> String {
    e.to_string()
}
struct Workspace(PathBuf);
impl Drop for Workspace {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.0);
    }
}
fn copy_template(root: &Path, target: &Path, skip: &Path) -> Result<(), String> {
    for entry in fs::read_dir(root).map_err(reason)? {
        let entry = entry.map_err(reason)?;
        if entry.path() == skip {
            continue;
        }
        let path = target.join(entry.file_name());
        let kind = entry.file_type().map_err(reason)?;
        if kind.is_dir() {
            fs::create_dir(&path).map_err(reason)?;
            copy_template(&entry.path(), &path, skip)?;
        } else if kind.is_file() {
            fs::copy(entry.path(), path).map_err(reason)?;
        } else {
            return Err("unsupported template entry".into());
        }
    }
    Ok(())
}
fn expand(s: &str, vars: &BTreeMap<String, String>) -> String {
    let mut out = String::new();
    let mut rest = s;
    while !rest.is_empty() {
        if let Some((key, value)) = vars
            .iter()
            .filter(|(k, _)| rest.starts_with(k.as_str()))
            .max_by_key(|(k, _)| k.len())
        {
            out.push_str(value);
            rest = &rest[key.len()..];
        } else {
            let c = rest.chars().next().unwrap();
            out.push(c);
            rest = &rest[c.len_utf8()..]
        }
    }
    out
}
fn local(work: &Path, text: &str) -> Result<PathBuf, String> {
    let file = Path::new(text);
    let relative = if file.is_absolute() {
        file.strip_prefix(work)
            .map_err(|_| "outside working directory")?
    } else {
        file
    };
    let mut path = work.to_owned();
    for part in relative.components() {
        if !matches!(part, Component::Normal(_)) {
            return Err("invalid replacement target".into());
        }
        path.push(part);
        if path.symlink_metadata().map_err(reason)?.is_symlink() {
            return Err("symbolic link in replacement target".into());
        }
    }
    Ok(path)
}
impl Configuration {
    /// Stage the stored sheet result and apply the configured actions in order.
    /// The host receives each Exec request. Pass [Invocation::execute] for a
    /// trusted local processor. The result file is published only on success.
    pub fn post_sheet(
        &self,
        sheet: &ResultSheet,
        output: Option<&Path>,
        host: impl FnMut(&Invocation) -> Result<String, String>,
    ) -> Result<PostedSheet, String> {
        self.stage(&sheet.label, sheet.result_file.as_bytes(), output, host)
    }

    /// Stage an unformatted part stream for a processor requiring binary MSI.
    pub fn post_msi(
        &self,
        label: &str,
        parts: &[msi::Part],
        output: Option<&Path>,
        host: impl FnMut(&Invocation) -> Result<String, String>,
    ) -> Result<PostedSheet, String> {
        self.stage(label, &msi::Part::write(parts)?, output, host)
    }

    fn stage(
        &self,
        label: &str,
        contents: &[u8],
        output: Option<&Path>,
        mut host: impl FnMut(&Invocation) -> Result<String, String>,
    ) -> Result<PostedSheet, String> {
        if contents.is_empty() {
            return Err("empty nest result".into());
        }
        let folder = output.unwrap_or(&self.default_output_dir);
        if folder.as_os_str().is_empty() {
            return Err("no output directory".into());
        }
        let name = sanitize_sheet_label(label).replace('.', "_");
        if name.is_empty() {
            return Err("missing sheet name".into());
        }
        fs::create_dir_all(folder).map_err(reason)?;
        let folder = folder.canonicalize().map_err(reason)?;
        let path = folder.join(uuid::Uuid::new_v4().to_string());
        fs::create_dir(&path).map_err(reason)?;
        let work = Workspace(path);
        if !self.template_dir.as_os_str().is_empty() {
            copy_template(
                &self.template_dir.canonicalize().map_err(reason)?,
                &work.0,
                &work.0,
            )?;
        }
        let input = work.0.join(format!("{name}.MSI"));
        let output_file = format!("{name}.{}", self.extension);
        let dest = folder.join(&output_file);
        let staged = work.0.join(&output_file);
        if self.extension.eq_ignore_ascii_case("msi")
            || self.extension.eq_ignore_ascii_case("log")
            || staged.exists()
        {
            return Err("output conflicts with a working file".into());
        }
        fs::write(&input, contents).map_err(reason)?;
        let dir = work.0.to_string_lossy().to_string();
        fs::write(work.0.join("workdir.DIR"), format!("{dir}\n1\n{dir}\n")).map_err(reason)?;
        let log_path = work.0.join(format!("{name}.log"));
        let path_text = |p: &Path| p.to_string_lossy().into_owned();
        let mut vars = BTreeMap::from([
            ("sheet-name".into(), name),
            ("input-file-path".into(), path_text(&input)),
            (
                "input-file-name".into(),
                path_text(Path::new(input.file_name().unwrap())),
            ),
            ("input-file-dir".into(), dir.clone()),
            ("output-file-path".into(), path_text(&staged)),
            ("output-file-name".into(), output_file.clone()),
            ("output-file-dir".into(), dir.clone()),
            ("working-dir".into(), dir),
            ("log-path".into(), path_text(&log_path)),
        ]);
        for (id, value) in &self.parameters {
            if vars
                .insert(id.clone(), value.render(&value.value)?)
                .is_some()
            {
                return Err("reserved parameter name".into());
            }
        }
        let mut log = String::new();
        for action in &self.actions {
            match action {
                Action::Replace { file, rules } => {
                    let path = local(&work.0, &expand(file, &vars))?;
                    let mut text = fs::read_to_string(&path).map_err(reason)?;
                    for (regex, key) in rules {
                        let replacement = vars
                            .get(key)
                            .ok_or_else(|| format!("unknown replacement parameter {key}"))?;
                        text = regex
                            .replace_all(&text, regex_lite::NoExpand(replacement))
                            .into_owned()
                    }
                    fs::write(path, text).map_err(reason)?;
                }
                Action::Exec {
                    program,
                    directory,
                    args,
                    env,
                } => {
                    let mut environment = BTreeMap::new();
                    for entry in env {
                        let (key, value) = entry.split_once('=').unwrap();
                        environment.insert(key.into(), expand(value, &vars));
                    }
                    let invocation = Invocation {
                        program: expand(program, &vars),
                        directory: work.0.join(expand(directory, &vars)),
                        arguments: expand(args, &vars),
                        environment,
                    };
                    log.push_str(&host(&invocation)?);
                }
            }
        }
        if !staged.symlink_metadata().is_ok_and(|m| m.is_file()) {
            return Err("processor did not create the expected file".into());
        }
        if log_path.is_file() {
            log.push_str(&fs::read_to_string(log_path).map_err(reason)?)
        }
        fs::rename(staged, &dest).map_err(reason)?;
        Ok(PostedSheet { output: dest, log })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;
    fn temp() -> Workspace {
        let p = std::env::temp_dir().join(format!("cw sheet {}", uuid::Uuid::new_v4()));
        fs::create_dir(&p).unwrap();
        Workspace(p)
    }
    fn sheet() -> ResultSheet {
        ResultSheet {
            label: "Nest.1".into(),
            packaging: String::new(),
            lower: (0., 0., 0.),
            upper: (100., 100., 1.),
            thickness: 1.,
            stack: 1,
            quantity: 1,
            costs: Default::default(),
            items: vec![],
            result_file: "[[[0,0],[1,0],[1,1]]]".into(),
            marks: Vec::new(),
            frame: None,
            pushed_to: None,
            working_model: None,
            model_by_command: false,
        }
    }
    fn config() -> Value {
        json!({"Label":"Test","OutputFileExtension":".nc","TemplateDir":"templates","DefaultOutputDir":"result","Parameters":[
 {"Id":"@speed","Type":"Integer","DefaultValue":100},
 {"Id":"@tool","Type":"Enumeration","EnumerationType":"String","Options":[{"Value":"X"},{"Value":"Y"}],"Value":"Y"},
 {"Id":"@length","Type":"Double","OutputUnit":"in","Magnitude":"Length","DefaultValue":25.4}],
 "Actions":[
 {"Type":"StringReplace","File":"header","RegexRules":[{"Regex":"F[0-9]+","Parameter":"@speed"}]},
 {"Type":"Exec","Executable":"test","WorkingDir":"working-dir","Arguments":"input-file-name output-file-name @tool","EnvironmentVars":["LEN=@length"]},
 {"Type":"StringReplace","File":"output-file-name","RegexRules":[{"Regex":"PART","Parameter":"sheet-name"}]}]})
    }
    #[test]
    fn replacement_and_execution() {
        let dir = temp();
        let path = dir.0.join("config.json");
        fs::create_dir(dir.0.join("templates")).unwrap();
        let header = dir.0.join("templates/header");
        fs::write(&header, "F20").unwrap();
        fs::write(&path, config().to_string()).unwrap();
        let mut c = Configuration::load(&path).unwrap();
        c.set("@speed", json!(120)).unwrap();
        assert!(c.set("@tool", json!("Z")).is_err());
        let output = c
            .post_sheet(&sheet(), None, |inv| {
                assert_eq!(inv.arguments, "Nest_1.MSI Nest_1.nc Y");
                assert!((inv.environment["LEN"].parse::<f64>().unwrap() - 1.).abs() < 1e-12);
                assert_eq!(
                    fs::read_to_string(inv.directory.join("header")).unwrap(),
                    "120"
                );
                assert_eq!(
                    fs::read_to_string(inv.directory.join("Nest_1.MSI")).unwrap(),
                    sheet().result_file
                );
                assert!(inv.directory.join("workdir.DIR").exists());
                fs::write(inv.directory.join("Nest_1.nc"), "PART").unwrap();
                Ok("ok".into())
            })
            .unwrap();
        assert_eq!(output.log, "ok");
        assert_eq!(fs::read_to_string(output.output).unwrap(), "Nest_1");
        assert_eq!(fs::read_to_string(header).unwrap(), "F20");
        assert_eq!(fs::read_dir(dir.0.join("result")).unwrap().count(), 1);
    }
    #[test]
    fn reject_invalid_and_stale_output() {
        let mut j = config();
        j["Parameters"][2]["OutputUnit"] = json!("deg");
        assert!(Configuration::parse(&j.to_string()).is_err());
        let dir = temp();
        let file = dir.0.join("Nest_1.nc");
        fs::write(&file, "previous").unwrap();
        let c=Configuration::parse(r#"{"Label":"test","OutputFileExtension":"nc","Parameters":[],"Actions":[{"Type":"Exec","Executable":"test"}]}"#).unwrap();
        assert!(
            c.post_sheet(&sheet(), Some(&dir.0), |_| Ok(String::new()))
                .is_err()
        );
        assert_eq!(fs::read_to_string(file).unwrap(), "previous");
        assert_eq!(fs::read_dir(&dir.0).unwrap().count(), 1);
    }
    #[cfg(unix)]
    #[test]
    fn local_host_handles_spaces_without_a_shell() {
        let dir = temp();
        let c=Configuration::parse(r#"{"Label":"copy","OutputFileExtension":"out","Parameters":[],"Actions":[{"Type":"Exec","Executable":"/bin/cp","Arguments":"\"input-file-path\" \"output-file-path\""}]}"#).unwrap();
        let posted = c
            .post_sheet(&sheet(), Some(&dir.0), Invocation::execute)
            .unwrap();
        assert_eq!(
            fs::read_to_string(posted.output).unwrap(),
            sheet().result_file
        );
    }

    #[test]
    fn binary_input_is_not_transcoded() {
        let dir = temp();
        let mut c = Configuration::parse(&config().to_string()).unwrap();
        let parts = [msi::example()];
        c.template_dir = dir.0.join("templates");
        fs::create_dir(&c.template_dir).unwrap();
        fs::write(c.template_dir.join("header"), "F20").unwrap();
        let out = c.post_msi("Nest.1", &parts, Some(&dir.0), |inv| {
            let bytes = fs::read(inv.directory.join("Nest_1.MSI")).unwrap();
            assert_eq!(msi::Part::read(&bytes)?, parts);
            fs::write(inv.directory.join("Nest_1.nc"), "PART").unwrap();
            Ok(String::new())
        });
        assert!(out.is_ok(), "{out:?}");
    }

    #[test]
    fn infeed_uses_board_dimensions_in_micrometres() {
        let mut result = sheet();
        result.upper = (254., 127., 2.);
        result.thickness = 1.2346;
        let data = result.saw_infeed("job").unwrap();
        assert!(data.contains("BoardColumnsize=00254000\r\n"));
        assert!(data.contains("BoardRowsize=00127000\r\n"));
        assert!(data.contains("Boardthickness=00001235\r\n"));
        assert!(result.saw_infeed("bad\nname").is_err());
    }
}
