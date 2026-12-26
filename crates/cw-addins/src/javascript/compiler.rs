//! Type checking and ES module emission in a short-lived compiler isolate.

use serde_json::Value;
use std::path::{Path, PathBuf};

const COMPILER: &str = include_str!(concat!(env!("OUT_DIR"), "/package/lib/typescript.js"));
const LIBS: &[(&str, &str)] = include!(concat!(env!("OUT_DIR"), "/libraries.rs"));

struct Root(PathBuf);

fn read(
    scope: &mut v8::PinScope,
    args: v8::FunctionCallbackArguments,
    mut rv: v8::ReturnValue<v8::Value>,
) {
    let name = args.get(0).to_rust_string_lossy(scope);
    let contents;
    let text = if let Some(lib) = name.strip_prefix("/lib/") {
        let Some((_, text)) = LIBS.iter().find(|(name, _)| *name == lib) else {
            return;
        };
        *text
    } else if let Some(file) = name.strip_prefix("/work/") {
        let Some(Root(root)) = scope.get_slot::<Root>() else {
            return;
        };
        let Ok(path) = root.join(file).canonicalize() else {
            return;
        };
        if !path.starts_with(root) || !path.is_file() {
            return;
        }
        let Ok(data) = std::fs::read_to_string(path) else {
            return;
        };
        contents = data;
        &contents
    } else {
        return;
    };
    if let Some(s) = v8::String::new(scope, text) {
        rv.set(s.into());
    }
}

#[derive(Default)]
pub(super) struct Output {
    pub errors: Vec<String>,
    pub sources: std::collections::HashMap<PathBuf, String>,
    pub links: std::collections::HashMap<PathBuf, std::collections::HashMap<String, PathBuf>>,
    maps: std::collections::HashMap<PathBuf, Vec<[usize; 4]>>,
}

pub(super) fn compile(entry: &Path) -> Output {
    let entry = entry.to_owned();
    let result = std::thread::Builder::new()
        .stack_size(8 * 1024 * 1024)
        .spawn(move || run(&entry, None))
        .map_err(|e| e.to_string())
        .and_then(|thread| {
            thread
                .join()
                .map_err(|_| "compiler thread failed".to_owned())?
        });
    result.unwrap_or_else(|error| Output {
        errors: vec![error],
        ..Default::default()
    })
}

pub(super) fn run(entry: &Path, worker: Option<&str>) -> Result<Output, String> {
    let parent = entry.parent().ok_or("missing script directory")?;
    let root = std::fs::canonicalize(if parent.as_os_str().is_empty() {
        Path::new(".")
    } else {
        parent
    })
    .map_err(|e| e.to_string())?;
    let name = entry
        .file_name()
        .ok_or("missing entry file")?
        .to_string_lossy();
    let data = driver(
        Some(root),
        include_str!("compiler.js"),
        &format!("/work/{name}"),
        worker,
    )?;
    let mut output = Output {
        errors: serde_json::from_value(data["errors"].clone()).map_err(|e| e.to_string())?,
        ..Default::default()
    };
    let local = |path: &str| path.strip_prefix("/work/").map(|s| parent.join(s));
    for (source, file) in data["files"].as_object().ok_or("invalid compiler output")? {
        let Some(path) = local(source) else { continue };
        if let Some(text) = file["code"].as_str() {
            output.sources.insert(path.clone(), text.to_owned());
        }
        if let Some(locations) = file.get("locations") {
            output.maps.insert(
                path.clone(),
                serde_json::from_value(locations.clone()).map_err(|e| e.to_string())?,
            );
        }
        if let Some(names) = data["links"][source].as_object() {
            output.links.insert(
                path,
                names
                    .iter()
                    .filter_map(|(name, resolved)| Some((name.clone(), local(resolved.as_str()?)?)))
                    .collect(),
            );
        }
    }
    Ok(output)
}

impl Output {
    pub(super) fn original(
        &self,
        path: &str,
        line: usize,
        column: usize,
    ) -> Option<(usize, usize)> {
        let mappings = self.maps.get(Path::new(path))?;
        let pos = mappings.partition_point(|m| (m[0], m[1]) <= (line, column));
        let &[generated, _, row, col] = mappings.get(pos.checked_sub(1)?)?;
        (generated == line).then_some((row, col))
    }

    pub(super) fn stack(&self, stack: &str) -> String {
        stack
            .lines()
            .map(|frame| {
                if !frame.trim_start().starts_with("at ") {
                    return frame.to_owned();
                }
                let (body, suffix) = frame
                    .strip_suffix(')')
                    .map_or((frame, ""), |value| (value, ")"));
                let mut parts = body.rsplitn(3, ':');
                let Some(column) = parts.next().and_then(|s| s.parse().ok()) else {
                    return frame.into();
                };
                let Some(line) = parts.next().and_then(|s| s.parse().ok()) else {
                    return frame.into();
                };
                let Some(prefix) = parts.next() else {
                    return frame.into();
                };
                let Some((row, col)) =
                    self.maps
                        .keys()
                        .filter_map(|p| p.to_str())
                        .find_map(|path| {
                            prefix
                                .strip_suffix(path)
                                .filter(|s| s.ends_with('(') || s.ends_with("at "))?;
                            self.original(path, line, column)
                        })
                else {
                    return frame.into();
                };
                format!("{prefix}:{row}:{col}{suffix}")
            })
            .collect::<Vec<String>>()
            .join("\n")
    }
}

fn driver(
    root: Option<PathBuf>,
    script: &str,
    name: &str,
    extra: Option<&str>,
) -> Result<Value, String> {
    super::initialize_platform();
    let mut isolate = v8::Isolate::new(v8::CreateParams::default());
    if let Some(root) = root {
        isolate.set_slot(Root(root));
    }
    v8::scope!(let scope,&mut isolate);
    let context = v8::Context::new(scope, v8::ContextOptions::default());
    let scope = &mut v8::ContextScope::new(scope, context);
    let catch = std::pin::pin!(v8::TryCatch::new(scope));
    let scope = &mut catch.init();
    let mut driver = None;
    for text in [COMPILER, script] {
        let code = v8::String::new(scope, text).ok_or("compiler input too large")?;
        driver = v8::Script::compile(scope, code, None).and_then(|script| script.run(scope));
        if driver.is_none() {
            return Err(super::describe_exception(scope, None));
        }
    }
    let function = v8::Local::<v8::Function>::try_from(driver.unwrap())
        .map_err(|_| "invalid compiler driver")?;
    let main = v8::String::new(scope, name).ok_or("invalid entry name")?;
    let reader = v8::Function::new(scope, read).ok_or("compiler file reader unavailable")?;
    let receiver = v8::undefined(scope);
    let input: v8::Local<v8::Value> = match extra {
        Some(text) => v8::String::new(scope, text)
            .ok_or("source too large")?
            .into(),
        None => receiver.into(),
    };
    let Some(result) = function.call(scope, receiver.into(), &[main.into(), reader.into(), input])
    else {
        return Err(super::describe_exception(scope, None));
    };
    let data: Value =
        serde_json::from_str(&result.to_rust_string_lossy(scope)).map_err(|e| e.to_string())?;
    Ok(data)
}

pub(super) fn prompt(history: String, chunk: String) -> Result<Value, String> {
    std::thread::Builder::new()
        .stack_size(8 * 1024 * 1024)
        .spawn(move || driver(None, include_str!("repl.js"), &history, Some(&chunk)))
        .map_err(|e| e.to_string())?
        .join()
        .map_err(|_| "prompt compiler failed".to_owned())?
}
