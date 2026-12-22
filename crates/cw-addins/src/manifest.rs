//! The program manifest (`<Name>.manifest`, JSON) and its reader.
//!
//! The reader works in a fixed order: the entry file must open; the manifest must read and
//! parse as JSON; `product` must be present and equal `Fusion` or `Fusion360`
//! compared without regard to case (same length, every UTF-16 unit equal after
//! upper-casing); then the optional keys are taken, each only when present and of the
//! expected JSON type; finally the entry extension must be one of the three entry kinds.
//! The `id` is kept verbatim and is never used as a key, so programs with empty, missing
//! or equal ids coexist.

use std::fmt;
use std::path::{Path, PathBuf};

use serde_json::{Map, Value};

use crate::enums::{ScriptKind, is_entry_extension};

/// Why a program was rejected by the manifest reader (the host logs it and skips the
/// program).
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum ManifestRejection {
    /// The entry file could not be opened.
    EntryUnreadable(PathBuf),
    /// The manifest file could not be read.
    ManifestUnreadable(PathBuf),
    /// The manifest is not valid JSON, or its top level is not an object.
    NotJson(PathBuf),
    /// `product` is missing.
    MissingProduct(PathBuf),
    /// `product` names another product.
    OtherProduct(String),
    /// The entry extension is not an entry kind.
    UnexpectedEntryType(PathBuf),
}

impl fmt::Display for ManifestRejection {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::EntryUnreadable(path) => {
                write!(f, "the entry file {} cannot be opened", path.display())
            }
            Self::ManifestUnreadable(path) => {
                write!(f, "the manifest {} cannot be read", path.display())
            }
            Self::NotJson(path) => {
                write!(f, "the manifest {} is not a JSON object", path.display())
            }
            Self::MissingProduct(path) => {
                write!(f, "the manifest {} names no product", path.display())
            }
            Self::OtherProduct(product) => {
                write!(f, "the manifest is for another product ({product})")
            }
            Self::UnexpectedEntryType(path) => {
                write!(f, "{} is not a script entry file", path.display())
            }
        }
    }
}

impl std::error::Error for ManifestRejection {}

/// The manifest keys the reader knows.
pub mod keys {
    /// Required product name.
    pub const PRODUCT: &str = "product";
    /// Program kind.
    pub const TYPE: &str = "type";
    /// Free-form id.
    pub const ID: &str = "id";
    /// Author.
    pub const AUTHOR: &str = "author";
    /// Description: a string or a locale map.
    pub const DESCRIPTION: &str = "description";
    /// Version text.
    pub const VERSION: &str = "version";
    /// Initial run-on-startup flag.
    pub const RUN_ON_STARTUP: &str = "runOnStartup";
    /// Supported operating systems, pipe separated.
    pub const SUPPORTED_OS: &str = "supportedOS";
    /// Whether the editor action is offered.
    pub const EDIT_ENABLED: &str = "editEnabled";
    /// Icon file, relative to the program folder.
    pub const ICON_FILENAME: &str = "iconFilename";
    /// Help page, relative to the program folder (`.html` only).
    pub const HELP_FILENAME: &str = "helpFilename";
    /// Library list.
    pub const LIBRARIES: &str = "libraries";
    /// Dynamic-load flag (JSON boolean only).
    pub const DYNAMIC_LOAD: &str = "dynamicLoad";
    /// Windows project source.
    pub const SOURCE_WINDOWS: &str = "sourcewindows";
    /// Generic source.
    pub const SOURCE: &str = "source";
    /// Mac project source (written for new C++ programs, never read).
    pub const SOURCE_MAC: &str = "sourcemac";
}

/// The product names a manifest may carry.
pub const PRODUCT_NAMES: [&str; 2] = ["Fusion", "Fusion360"];

/// Compares two texts the way the product check does: same number of UTF-16 units, and
/// every unit equal after upper-casing.
#[must_use]
pub fn equals_ignoring_case(a: &str, b: &str) -> bool {
    let a: Vec<u16> = a.encode_utf16().collect();
    let b: Vec<u16> = b.encode_utf16().collect();
    a.len() == b.len()
        && a.iter()
            .zip(&b)
            .all(|(&x, &y)| upper_unit(x) == upper_unit(y))
}

fn upper_unit(unit: u16) -> u16 {
    let Some(character) = char::from_u32(u32::from(unit)) else {
        return unit;
    };
    let mut upper = character.to_uppercase();
    match (upper.next(), upper.next()) {
        (Some(single), None) => u16::try_from(u32::from(single)).unwrap_or(unit),
        _ => unit,
    }
}

/// Whether a product name is accepted.
#[must_use]
pub fn is_product_accepted(product: &str) -> bool {
    PRODUCT_NAMES
        .iter()
        .any(|name| equals_ignoring_case(product, name))
}

/// A manifest as the reader keeps it.
#[derive(Clone, Debug, PartialEq)]
pub struct Manifest {
    /// The manifest's full text, unchanged (`Script.manifestContent`).
    pub content: String,
    /// The parsed top-level object.
    pub object: Map<String, Value>,
    /// The program kind from `type`.
    pub kind: ScriptKind,
    /// `id`, verbatim; empty when absent.
    pub id: String,
    /// `author`; empty when absent.
    pub author: String,
    /// `version`; empty when absent.
    pub version: String,
    /// The description for the reader's language.
    pub description: String,
    /// `runOnStartup`; false when absent.
    pub run_on_startup: bool,
    /// `supportedOS`, as written; empty when absent.
    pub supported_os: String,
    /// `editEnabled`; true when absent.
    pub edit_enabled: bool,
    /// `iconFilename` resolved against the program folder; empty when absent.
    pub icon_filename: String,
    /// `helpFilename` resolved against the program folder when it ends in `.html`;
    /// otherwise empty.
    pub help_filename: String,
    /// `libraries`, the string entries in order.
    pub libraries: Vec<String>,
    /// `dynamicLoad` when it is a JSON boolean.
    pub dynamic_load: Option<bool>,
    /// `sourcewindows` and `source`, joined with a TAB when both exist.
    pub extra_sources: String,
}

/// Picks the description: a string as is; a locale map gives the entry for `language`,
/// then the `""` entry; anything else is empty.
#[must_use]
pub fn localized_description(value: Option<&Value>, language: &str) -> String {
    match value {
        Some(Value::String(text)) => text.clone(),
        Some(Value::Object(map)) => map
            .get(language)
            .and_then(Value::as_str)
            .or_else(|| map.get("").and_then(Value::as_str))
            .unwrap_or_default()
            .to_owned(),
        _ => String::new(),
    }
}

fn string_key(object: &Map<String, Value>, key: &str) -> Option<String> {
    object.get(key).and_then(Value::as_str).map(str::to_owned)
}

fn bool_key(object: &Map<String, Value>, key: &str) -> Option<bool> {
    object.get(key).and_then(Value::as_bool)
}

fn resolve_in(folder: &Path, relative: &str) -> String {
    folder.join(relative).to_string_lossy().into_owned()
}

impl Manifest {
    /// Parses manifest text for a program in `folder`, for a user whose language id is
    /// `language`. Checks the product but not the entry file.
    pub fn parse(
        text: &str,
        folder: &Path,
        language: &str,
        manifest_path: &Path,
    ) -> Result<Self, ManifestRejection> {
        let Ok(Value::Object(object)) = serde_json::from_str::<Value>(text) else {
            return Err(ManifestRejection::NotJson(manifest_path.to_path_buf()));
        };
        let Some(product) = object.get(keys::PRODUCT) else {
            return Err(ManifestRejection::MissingProduct(
                manifest_path.to_path_buf(),
            ));
        };
        let product_text = product.as_str().unwrap_or_default();
        if !is_product_accepted(product_text) {
            return Err(ManifestRejection::OtherProduct(match product {
                Value::String(text) => text.clone(),
                other => other.to_string(),
            }));
        }
        let kind = ScriptKind::from_manifest_type(
            object
                .get(keys::TYPE)
                .map(|value| value.as_str().unwrap_or_default()),
        );
        let help_filename = string_key(&object, keys::HELP_FILENAME)
            .filter(|name| name.ends_with(".html"))
            .map(|name| resolve_in(folder, &name))
            .unwrap_or_default();
        let icon_filename = string_key(&object, keys::ICON_FILENAME)
            .map(|name| resolve_in(folder, &name))
            .unwrap_or_default();
        let libraries = object
            .get(keys::LIBRARIES)
            .and_then(Value::as_array)
            .map(|items| {
                items
                    .iter()
                    .filter_map(Value::as_str)
                    .map(str::to_owned)
                    .collect()
            })
            .unwrap_or_default();
        let extra_sources = match (
            string_key(&object, keys::SOURCE_WINDOWS),
            string_key(&object, keys::SOURCE),
        ) {
            (Some(windows), Some(source)) => format!("{windows}\t{source}"),
            (Some(one), None) | (None, Some(one)) => one,
            (None, None) => String::new(),
        };
        Ok(Self {
            content: text.to_owned(),
            kind,
            id: string_key(&object, keys::ID).unwrap_or_default(),
            author: string_key(&object, keys::AUTHOR).unwrap_or_default(),
            version: string_key(&object, keys::VERSION).unwrap_or_default(),
            description: localized_description(object.get(keys::DESCRIPTION), language),
            run_on_startup: bool_key(&object, keys::RUN_ON_STARTUP).unwrap_or(false),
            supported_os: string_key(&object, keys::SUPPORTED_OS).unwrap_or_default(),
            edit_enabled: bool_key(&object, keys::EDIT_ENABLED).unwrap_or(true),
            icon_filename,
            help_filename,
            libraries,
            dynamic_load: bool_key(&object, keys::DYNAMIC_LOAD),
            extra_sources,
            object,
        })
    }

    /// Reads the manifest of the program whose entry file is `entry`: the entry must open,
    /// `<stem>.manifest` beside it must read and parse, the product must be accepted, and
    /// the entry extension must be an entry kind.
    pub fn read_for_entry(entry: &Path, language: &str) -> Result<Self, ManifestRejection> {
        if std::fs::File::open(entry).is_err() {
            return Err(ManifestRejection::EntryUnreadable(entry.to_path_buf()));
        }
        let manifest_path = manifest_path_for(entry);
        let folder = entry.parent().unwrap_or_else(|| Path::new(""));
        let Ok(text) = std::fs::read_to_string(&manifest_path) else {
            return Err(ManifestRejection::ManifestUnreadable(manifest_path));
        };
        let manifest = Self::parse(&text, folder, language, &manifest_path)?;
        let extension = entry
            .extension()
            .and_then(|extension| extension.to_str())
            .unwrap_or_default();
        if !is_entry_extension(extension) {
            return Err(ManifestRejection::UnexpectedEntryType(entry.to_path_buf()));
        }
        Ok(manifest)
    }
}

/// `<folder>/<stem>.manifest` for an entry file.
#[must_use]
pub fn manifest_path_for(entry: &Path) -> PathBuf {
    let stem = entry.file_stem().unwrap_or_default();
    let mut name = stem.to_os_string();
    name.push(".manifest");
    entry.with_file_name(name)
}

/// The kind a manifest file declares, read on its own: unknown when the file cannot be
/// read or parsed or has no `type`.
#[must_use]
pub fn kind_of_manifest_file(manifest_path: &Path) -> ScriptKind {
    let Ok(text) = std::fs::read_to_string(manifest_path) else {
        return ScriptKind::Unknown;
    };
    let Ok(Value::Object(object)) = serde_json::from_str::<Value>(&text) else {
        return ScriptKind::Unknown;
    };
    ScriptKind::from_manifest_type(
        object
            .get(keys::TYPE)
            .map(|value| value.as_str().unwrap_or_default()),
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    fn parse(text: &str) -> Result<Manifest, ManifestRejection> {
        Manifest::parse(
            text,
            Path::new("/progs/Demo"),
            "de-DE",
            Path::new("/progs/Demo/Demo.manifest"),
        )
    }

    #[test]
    fn product_is_required_and_compared_without_case() {
        for accepted in ["Fusion", "Fusion360", "fusion360", "FUSION", "fUsIoN"] {
            let text = format!(r#"{{"product": "{accepted}"}}"#);
            assert!(parse(&text).is_ok(), "{accepted}");
        }
        assert_eq!(
            parse(r#"{"product": "Inventor"}"#),
            Err(ManifestRejection::OtherProduct("Inventor".to_owned()))
        );
        assert!(matches!(
            parse(r#"{"product": "Fusion 360"}"#),
            Err(ManifestRejection::OtherProduct(_))
        ));
        assert!(matches!(
            parse(r#"{"type": "addin"}"#),
            Err(ManifestRejection::MissingProduct(_))
        ));
        assert!(matches!(
            parse("not json"),
            Err(ManifestRejection::NotJson(_))
        ));
        assert!(matches!(parse("[1]"), Err(ManifestRejection::NotJson(_))));
        assert!(equals_ignoring_case("straße", "STRAßE"));
        assert!(!equals_ignoring_case("Fusion", "Fusio"));
    }

    #[test]
    fn defaults_for_a_minimal_manifest() {
        let manifest = parse(r#"{"product": "Fusion"}"#).unwrap();
        assert_eq!(manifest.kind, ScriptKind::Unknown);
        assert_eq!(manifest.id, "");
        assert_eq!(manifest.author, "");
        assert_eq!(manifest.version, "");
        assert_eq!(manifest.description, "");
        assert!(!manifest.run_on_startup);
        assert!(manifest.edit_enabled);
        assert_eq!(manifest.supported_os, "");
        assert_eq!(manifest.icon_filename, "");
        assert_eq!(manifest.help_filename, "");
        assert!(manifest.libraries.is_empty());
        assert_eq!(manifest.dynamic_load, None);
        assert_eq!(manifest.extra_sources, "");
    }

    #[test]
    fn full_manifest_fields() {
        let text = r#"{
            "product": "Fusion360",
            "type": "addin",
            "id": "6ab966cb-52d4-4448-b36d-b7e41d7e8756",
            "author": "Someone",
            "description": {"": "Default text", "de-DE": "Deutscher Text"},
            "version": "1.1.932",
            "runOnStartup": true,
            "supportedOS": "windows|mac|linux",
            "editEnabled": false,
            "iconFilename": "resources/icon.png",
            "helpFilename": "help/index.html",
            "libraries": ["a", 3, "b"],
            "dynamicLoad": true,
            "sourcewindows": "Demo.vcxproj",
            "source": "Demo.cpp",
            "custom": {"kept": true}
        }"#;
        let manifest = parse(text).unwrap();
        assert_eq!(manifest.content, text);
        assert_eq!(manifest.kind, ScriptKind::AddIn);
        assert_eq!(manifest.id, "6ab966cb-52d4-4448-b36d-b7e41d7e8756");
        assert_eq!(manifest.description, "Deutscher Text");
        assert!(manifest.run_on_startup);
        assert!(!manifest.edit_enabled);
        assert_eq!(manifest.supported_os, "windows|mac|linux");
        assert_eq!(manifest.icon_filename, "/progs/Demo/resources/icon.png");
        assert_eq!(manifest.help_filename, "/progs/Demo/help/index.html");
        assert_eq!(manifest.libraries, ["a", "b"]);
        assert_eq!(manifest.dynamic_load, Some(true));
        assert_eq!(manifest.extra_sources, "Demo.vcxproj\tDemo.cpp");
        assert!(manifest.object.contains_key("custom"));
    }

    #[test]
    fn description_falls_back_to_the_empty_key() {
        let map = serde_json::json!({"": "fallback", "fr-FR": "texte"});
        assert_eq!(localized_description(Some(&map), "en-US"), "fallback");
        assert_eq!(localized_description(Some(&map), "fr-FR"), "texte");
        let no_default = serde_json::json!({"fr-FR": "texte"});
        assert_eq!(localized_description(Some(&no_default), "en-US"), "");
        assert_eq!(localized_description(None, "en-US"), "");
    }

    #[test]
    fn help_needs_html_and_dynamic_load_needs_a_boolean() {
        let manifest = parse(
            r#"{"product": "Fusion", "helpFilename": "help.htm", "dynamicLoad": "yes",
                "sourcewindows": "only.vcxproj"}"#,
        )
        .unwrap();
        assert_eq!(manifest.help_filename, "");
        assert_eq!(manifest.dynamic_load, None);
        assert_eq!(manifest.extra_sources, "only.vcxproj");
    }

    #[test]
    fn type_values_decide_the_kind() {
        let script = parse(r#"{"product": "Fusion", "type": "script"}"#).unwrap();
        assert_eq!(script.kind, ScriptKind::Script);
        let addin = parse(r#"{"product": "Fusion", "type": ""}"#).unwrap();
        assert_eq!(addin.kind, ScriptKind::AddIn);
    }

    #[test]
    fn manifest_path_sits_beside_the_entry() {
        assert_eq!(
            manifest_path_for(Path::new("/a/Demo/Demo.py")),
            PathBuf::from("/a/Demo/Demo.manifest")
        );
    }
}
