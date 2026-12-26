//! Configuration-driven post processing of a single nested sheet.
//! Parsing never launches a program. Execution takes an explicit action host.
pub mod msi;
pub mod saw;
use crate::expr::units::{conversion_factor, conversion_offset, to_unit};
use regex_lite::Regex;
use serde_json::Value;
use std::{
    collections::BTreeMap,
    fs,
    path::{Path, PathBuf},
};

/// Processor configuration with validated action and parameter types.
#[derive(Debug)]
pub struct Configuration {
    /// Display name.
    pub label: String,
    /// Processor description.
    pub description: String,
    /// Optional folder of working files.
    pub template_dir: PathBuf,
    /// Output directory when none is supplied.
    pub default_output_dir: PathBuf,
    extension: String,
    parameters: BTreeMap<String, Parameter>,
    actions: Vec<Action>,
}
#[derive(Debug)]
enum Action {
    Exec {
        program: String,
        directory: String,
        args: String,
        env: Vec<String>,
    },
    Replace {
        file: String,
        rules: Vec<(Regex, String)>,
    },
}
#[derive(Debug)]
struct Parameter {
    kind: String,
    choices: Vec<Value>,
    value: Value,
    scale: f64,
    offset: f64,
}
fn field<'a>(v: &'a Value, k: &str) -> Result<&'a str, String> {
    v[k].as_str()
        .filter(|s| !s.is_empty())
        .ok_or_else(|| format!("expected nonempty string for {k}"))
}
fn optional<'a>(v: &'a Value, k: &str) -> Result<&'a str, String> {
    match v.get(k) {
        None => Ok(""),
        Some(s) => s.as_str().ok_or_else(|| format!("expected string for {k}")),
    }
}
fn list<'a>(v: &'a Value, k: &str) -> Result<&'a [Value], String> {
    v[k].as_array()
        .map(Vec::as_slice)
        .ok_or_else(|| format!("expected array for {k}"))
}
impl Parameter {
    fn parse(v: &Value) -> Result<Self, String> {
        let mut kind = field(v, "Type")?;
        let mut choices = vec![];
        if kind == "Enumeration" {
            kind = field(v, "EnumerationType")?;
            for item in list(v, "Options")? {
                choices.push(item.get("Value").ok_or("missing option value")?.clone())
            }
            if choices.is_empty() {
                return Err("empty enumeration".into());
            }
        }
        let mut scale = 1.;
        let mut offset = 0.;
        if v.get("Magnitude").is_some() || v.get("OutputUnit").is_some() {
            let unit = to_unit(field(v, "OutputUnit")?).ok_or("unknown parameter unit")?;
            let quantity = unit.quantity();
            if !field(v, "Magnitude")?.eq_ignore_ascii_case(&format!("{quantity:?}"))
                || !matches!(kind, "Integer" | "Double")
            {
                return Err("parameter unit mismatch".into());
            }
            scale = conversion_factor(quantity.base_unit(), unit);
            offset = conversion_offset(unit);
            if !scale.is_finite() {
                return Err("unsupported output conversion".into());
            }
        }
        let value = v
            .get("Value")
            .or_else(|| v.get("DefaultValue"))
            .ok_or("missing parameter value")?
            .clone();
        let p = Self {
            kind: kind.into(),
            choices,
            value,
            scale,
            offset,
        };
        for choice in &p.choices {
            p.render(choice)?;
        }
        p.render(&p.value)?;
        Ok(p)
    }
    fn render(&self, v: &Value) -> Result<String, String> {
        if !self.choices.is_empty() && !self.choices.contains(v) {
            return Err("invalid enumeration choice".into());
        }
        match self.kind.as_str() {
            "Integer" if v.is_i64() && self.scale == 1. && self.offset == 0. => Ok(v.to_string()),
            "Double" | "Integer" if v.is_number() && (self.kind == "Double" || v.is_i64()) => {
                let n = v.as_f64().unwrap() * self.scale + self.offset;
                if !n.is_finite() {
                    return Err("parameter overflow".into());
                }
                Ok(n.to_string())
            }
            "Boolean" if v.is_boolean() => Ok(v.to_string()),
            "String" if v.is_string() => Ok(v.as_str().unwrap().to_string()),
            _ => Err(format!("invalid {} parameter", self.kind)),
        }
    }
}
impl Configuration {
    /// Read a configuration and resolve relative directories from the file's parent.
    pub fn load(path: &Path) -> Result<Self, String> {
        let dir = path.parent().unwrap_or(Path::new("."));
        let mut cfg = Self::parse(&fs::read_to_string(path).map_err(|e| e.to_string())?)?;
        for path in [&mut cfg.template_dir, &mut cfg.default_output_dir] {
            if !path.as_os_str().is_empty() && path.is_relative() {
                *path = dir.join(&*path)
            }
        }
        Ok(cfg)
    }
    /// Parse a post configuration without filesystem access.
    pub fn parse(text: &str) -> Result<Self, String> {
        let root: Value =
            serde_json::from_str(text.trim_start_matches('\u{feff}')).map_err(|e| e.to_string())?;
        let extension = field(&root, "OutputFileExtension")?.trim_start_matches('.');
        if extension.is_empty()
            || !extension
                .bytes()
                .all(|b| b.is_ascii_alphanumeric() || b == b'_')
        {
            return Err("invalid output extension".into());
        }
        let mut parameters = BTreeMap::new();
        for entry in list(&root, "Parameters")? {
            let id = field(entry, "Id")?;
            if parameters
                .insert(id.into(), Parameter::parse(entry)?)
                .is_some()
            {
                return Err(format!("duplicate parameter {id}"));
            }
        }
        let mut actions = vec![];
        for entry in list(&root, "Actions")? {
            actions.push(match field(entry, "Type")? {
                "Exec" => {
                    let mut env = vec![];
                    if entry.get("EnvironmentVars").is_some() {
                        for v in list(entry, "EnvironmentVars")? {
                            let s = v.as_str().ok_or("invalid environment entry")?;
                            if !s.split_once('=').is_some_and(|(key, _)| !key.is_empty()) {
                                return Err("expected environment assignment".into());
                            }
                            env.push(s.into())
                        }
                    }
                    Action::Exec {
                        program: field(entry, "Executable")?.into(),
                        directory: optional(entry, "WorkingDir")?.into(),
                        args: optional(entry, "Arguments")?.into(),
                        env,
                    }
                }
                "StringReplace" => {
                    let mut rules = vec![];
                    for rule in list(entry, "RegexRules")? {
                        rules.push((
                            Regex::new(field(rule, "Regex")?).map_err(|e| e.to_string())?,
                            field(rule, "Parameter")?.into(),
                        ));
                    }
                    Action::Replace {
                        file: field(entry, "File")?.into(),
                        rules,
                    }
                }
                other => return Err(format!("unknown action type {other}")),
            })
        }
        if actions.is_empty() {
            return Err("missing post actions".into());
        }
        Ok(Self {
            label: field(&root, "Label")?.into(),
            description: optional(&root, "Description")?.into(),
            template_dir: optional(&root, "TemplateDir")?.into(),
            default_output_dir: optional(&root, "DefaultOutputDir")?.into(),
            extension: extension.into(),
            parameters,
            actions,
        })
    }
    /// Change one typed parameter, keeping its previous value on failure.
    pub fn set(&mut self, id: &str, value: Value) -> Result<(), String> {
        let p = self.parameters.get_mut(id).ok_or("unknown parameter")?;
        p.render(&value)?;
        p.value = value;
        Ok(())
    }
}

mod run;
pub use run::{Invocation, PostedSheet};
