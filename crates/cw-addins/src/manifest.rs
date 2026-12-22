//! The program manifest (`<Name>.manifest`, JSON) and its reader.
//!
//! The reader works in a fixed order: the entry file must open (a Python entry is also
//! scanned for legacy author and description lines); the manifest must read and parse as
//! JSON; `product` must be present and equal `Fusion` or `Fusion360` compared
//! without regard to case (same length, every UTF-16 unit equal after upper-casing); then
//! the optional keys are taken. A key of the wrong JSON type never rejects a program: it
//! reads as empty (strings) or false (flags). A non-empty `supportedOS` must contain the
//! host's operating-system word. Finally the entry extension must be one of the three
//! entry kinds. The `id` is kept verbatim and is never used as a key, so programs with
//! empty, missing or equal ids coexist.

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
    /// A non-empty `supportedOS` without the host's operating-system word.
    UnsupportedOs(String),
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
            Self::UnsupportedOs(text) => {
                write!(f, "the program supports other operating systems ({text})")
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

/// What the reader needs to know besides the files.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ReaderSettings {
    /// The user's language id: the key looked up in a description map (a decimal locale
    /// number such as `1033`).
    pub language: String,
    /// The operating-system word a non-empty `supportedOS` must contain. The host mirrors
    /// the reference build, whose word is `windows`, so the same programs are accepted.
    pub os_word: String,
}

impl Default for ReaderSettings {
    fn default() -> Self {
        Self {
            language: DEFAULT_LANGUAGE.to_owned(),
            os_word: DEFAULT_OS_WORD.to_owned(),
        }
    }
}

/// The default language id (US English).
pub const DEFAULT_LANGUAGE: &str = "1033";
/// The default operating-system word.
pub const DEFAULT_OS_WORD: &str = "windows";

/// A manifest as the reader keeps it.
#[derive(Clone, Debug, PartialEq)]
pub struct Manifest {
    /// The manifest's full text, unchanged (`Script.manifestContent`).
    pub content: String,
    /// The parsed top-level object.
    pub object: Map<String, Value>,
    /// The program kind (see [`ScriptKind::from_reader`]).
    pub kind: ScriptKind,
    /// `id`, verbatim; empty when absent or not a string.
    pub id: String,
    /// The author: a non-empty manifest string, else the legacy header's, else empty.
    pub author: String,
    /// `version`; empty when absent or not a string.
    pub version: String,
    /// The description (see [`Manifest::read`]).
    pub description: String,
    /// `runOnStartup`: true only for a JSON `true`.
    pub run_on_startup: bool,
    /// `supportedOS`, as written; empty when absent or not a string.
    pub supported_os: String,
    /// `editEnabled`: true when absent, otherwise true only for a JSON `true`.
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

/// The legacy metadata a Python entry file carries in its own lines.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct LegacyHeader {
    /// The author text, if a line carried one.
    pub author: Option<String>,
    /// The description text, if a line carried one.
    pub description: Option<String>,
}

/// The marker of a legacy author line.
pub const LEGACY_AUTHOR: &str = "Author-";
/// The marker of a legacy description line.
pub const LEGACY_DESCRIPTION: &str = "Description-";

/// Scans a Python entry file's bytes for legacy metadata. Lines are split on line feeds
/// only (a carriage return stays), and each byte becomes one character. A line holding the
/// author marker anywhere gives the author; otherwise a line holding the description
/// marker gives the description. The value is everything after the first `-` of the line,
/// untrimmed. A later hit overwrites an earlier one, and the scan stops after two hits.
#[must_use]
pub fn scan_legacy_header(bytes: &[u8]) -> LegacyHeader {
    let mut header = LegacyHeader::default();
    let mut hits = 0;
    for line in bytes.split(|&byte| byte == b'\n') {
        if hits == 2 {
            break;
        }
        let text: String = line.iter().map(|&byte| char::from(byte)).collect();
        let value = || {
            text.split_once('-')
                .map(|(_, rest)| rest.to_owned())
                .unwrap_or_default()
        };
        if text.contains(LEGACY_AUTHOR) {
            header.author = Some(value());
            hits += 1;
        } else if text.contains(LEGACY_DESCRIPTION) {
            header.description = Some(value());
            hits += 1;
        }
    }
    header
}

/// Picks the description from a `description` value. Only a locale map is read: when it
/// has the language key, that entry is used if it is a non-empty string (otherwise the
/// fallback stays and the `""` entry is not consulted); without the language key the `""`
/// entry is used under the same rule. Any other value leaves the fallback.
#[must_use]
pub fn localized_description(value: Option<&Value>, language: &str, fallback: &str) -> String {
    let Some(Value::Object(map)) = value else {
        return fallback.to_owned();
    };
    let chosen = if map.contains_key(language) {
        map.get(language)
    } else {
        map.get("")
    };
    match chosen {
        Some(Value::String(text)) if !text.is_empty() => text.clone(),
        _ => fallback.to_owned(),
    }
}

fn string_key(object: &Map<String, Value>, key: &str) -> Option<String> {
    object.get(key).and_then(Value::as_str).map(str::to_owned)
}

fn resolve_in(folder: &Path, relative: &str) -> String {
    folder.join(relative).to_string_lossy().into_owned()
}

impl Manifest {
    /// Parses manifest text for a program in `folder`. `in_addin_folder` decides the kind
    /// when `type` is absent; `header` is the legacy metadata of a Python entry.
    pub fn parse(
        text: &str,
        folder: &Path,
        manifest_path: &Path,
        settings: &ReaderSettings,
        in_addin_folder: bool,
        header: &LegacyHeader,
    ) -> Result<Self, ManifestRejection> {
        let Ok(Value::Object(object)) = serde_json::from_str::<Value>(text) else {
            return Err(ManifestRejection::NotJson(manifest_path.to_path_buf()));
        };
        let Some(product) = object.get(keys::PRODUCT) else {
            return Err(ManifestRejection::MissingProduct(
                manifest_path.to_path_buf(),
            ));
        };
        if !is_product_accepted(product.as_str().unwrap_or_default()) {
            return Err(ManifestRejection::OtherProduct(match product {
                Value::String(text) => text.clone(),
                other => other.to_string(),
            }));
        }
        let supported_os = string_key(&object, keys::SUPPORTED_OS).unwrap_or_default();
        if !supported_os.is_empty() && !supported_os.contains(settings.os_word.as_str()) {
            return Err(ManifestRejection::UnsupportedOs(supported_os));
        }
        let header_author = header.author.clone().unwrap_or_default();
        let author = match object.get(keys::AUTHOR) {
            Some(Value::String(text)) if !text.is_empty() => text.clone(),
            _ => header_author,
        };
        let header_description = header.description.clone().unwrap_or_default();
        let description = localized_description(
            object.get(keys::DESCRIPTION),
            &settings.language,
            &header_description,
        );
        let flag = |key: &str, absent: bool| match object.get(key) {
            None => absent,
            Some(value) => value.as_bool().unwrap_or(false),
        };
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
            kind: ScriptKind::from_reader(object.get(keys::TYPE), in_addin_folder),
            id: string_key(&object, keys::ID).unwrap_or_default(),
            author,
            version: string_key(&object, keys::VERSION).unwrap_or_default(),
            description,
            run_on_startup: flag(keys::RUN_ON_STARTUP, false),
            supported_os,
            edit_enabled: flag(keys::EDIT_ENABLED, true),
            icon_filename,
            help_filename,
            libraries,
            dynamic_load: object.get(keys::DYNAMIC_LOAD).and_then(Value::as_bool),
            extra_sources,
            object,
        })
    }

    /// Reads the manifest of the program whose entry file is `entry`, in the reader's
    /// order: the entry must open (a Python entry is scanned for legacy metadata); the
    /// manifest beside it must read and parse; the product must be accepted; the optional
    /// keys are taken (a non-empty `supportedOS` without the OS word rejects the
    /// program); the entry extension must be an entry kind.
    pub fn read(
        entry: &Path,
        settings: &ReaderSettings,
        in_addin_folder: bool,
    ) -> Result<Self, ManifestRejection> {
        let Ok(bytes) = std::fs::read(entry) else {
            return Err(ManifestRejection::EntryUnreadable(entry.to_path_buf()));
        };
        let extension = entry
            .extension()
            .and_then(|extension| extension.to_str())
            .unwrap_or_default();
        let header = if extension == "py" {
            scan_legacy_header(&bytes)
        } else {
            LegacyHeader::default()
        };
        let manifest_path = manifest_path_for(entry);
        let folder = entry.parent().unwrap_or_else(|| Path::new(""));
        let Ok(text) = std::fs::read_to_string(&manifest_path) else {
            return Err(ManifestRejection::ManifestUnreadable(manifest_path));
        };
        let manifest = Self::parse(
            &text,
            folder,
            &manifest_path,
            settings,
            in_addin_folder,
            &header,
        )?;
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

/// The stand-alone kind probe of a manifest file (see
/// [`ScriptKind::probe_manifest_type`]): unknown when the file cannot be read or parsed or
/// has no `type`.
#[must_use]
pub fn probe_manifest_file(manifest_path: &Path) -> ScriptKind {
    let Ok(text) = std::fs::read_to_string(manifest_path) else {
        return ScriptKind::Unknown;
    };
    let Ok(Value::Object(object)) = serde_json::from_str::<Value>(&text) else {
        return ScriptKind::Unknown;
    };
    ScriptKind::probe_manifest_type(
        object
            .get(keys::TYPE)
            .map(|value| value.as_str().unwrap_or_default()),
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    fn settings() -> ReaderSettings {
        ReaderSettings {
            language: "1031".to_owned(),
            os_word: "windows".to_owned(),
        }
    }

    fn parse(text: &str) -> Result<Manifest, ManifestRejection> {
        Manifest::parse(
            text,
            Path::new("/progs/Demo"),
            Path::new("/progs/Demo/Demo.manifest"),
            &settings(),
            false,
            &LegacyHeader::default(),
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
        assert_eq!(manifest.kind, ScriptKind::Script);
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
            "description": {"": "Default text", "1031": "Deutscher Text"},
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
        assert_eq!(manifest.author, "Someone");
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
    fn wrong_types_are_never_rejected() {
        let manifest = parse(
            r#"{"product": "Fusion", "type": 3, "id": 5, "version": 1.0,
                "runOnStartup": "true", "editEnabled": 1, "supportedOS": 3,
                "author": 7, "dynamicLoad": "yes"}"#,
        )
        .unwrap();
        assert_eq!(manifest.kind, ScriptKind::Script);
        assert_eq!(manifest.id, "");
        assert_eq!(manifest.version, "");
        assert!(!manifest.run_on_startup);
        assert!(!manifest.edit_enabled);
        assert_eq!(manifest.supported_os, "");
        assert_eq!(manifest.author, "");
        assert_eq!(manifest.dynamic_load, None);
    }

    #[test]
    fn supported_os_must_name_the_os_word_when_present() {
        assert!(parse(r#"{"product": "Fusion", "supportedOS": "windows|mac"}"#).is_ok());
        assert!(parse(r#"{"product": "Fusion", "supportedOS": ""}"#).is_ok());
        assert_eq!(
            parse(r#"{"product": "Fusion", "supportedOS": "mac"}"#),
            Err(ManifestRejection::UnsupportedOs("mac".to_owned()))
        );
        assert!(parse(r#"{"product": "Fusion", "supportedOS": "Windows"}"#).is_err());
    }

    #[test]
    fn description_rules() {
        let map = serde_json::json!({"": "fallback", "1036": "texte", "1031": ""});
        assert_eq!(localized_description(Some(&map), "1033", "h"), "fallback");
        assert_eq!(localized_description(Some(&map), "1036", "h"), "texte");
        // The language key exists but is empty: the fallback stays, "" is not consulted.
        assert_eq!(localized_description(Some(&map), "1031", "h"), "h");
        let no_default = serde_json::json!({"1036": "texte"});
        assert_eq!(localized_description(Some(&no_default), "1033", ""), "");
        // A plain string is not read.
        let plain = serde_json::json!("plain text");
        assert_eq!(localized_description(Some(&plain), "1033", "h"), "h");
        assert_eq!(localized_description(None, "1033", ""), "");
    }

    #[test]
    fn legacy_header_lines() {
        let header = scan_legacy_header(b"#Author-Jane Doe\r\n#Description-Does things\n");
        assert_eq!(header.author.as_deref(), Some("Jane Doe\r"));
        assert_eq!(header.description.as_deref(), Some("Does things"));
        // The value starts after the first '-' anywhere on the line.
        let header = scan_legacy_header(b"# my-tool Author-X\n");
        assert_eq!(header.author.as_deref(), Some("tool Author-X"));
        // A later hit overwrites; two hits end the scan.
        let header = scan_legacy_header(b"Author-A\nAuthor-B\nDescription-C\n");
        assert_eq!(header.author.as_deref(), Some("B"));
        assert_eq!(header.description, None);
        // Bytes widen one to one.
        let header = scan_legacy_header("Author-é".as_bytes());
        assert_eq!(header.author.as_deref(), Some("\u{c3}\u{a9}"));
    }

    #[test]
    fn manifest_overrides_the_header_only_with_non_empty_strings() {
        let header = LegacyHeader {
            author: Some("Header Author".to_owned()),
            description: Some("Header text".to_owned()),
        };
        let read = |text: &str| {
            Manifest::parse(
                text,
                Path::new("/p"),
                Path::new("/p/p.manifest"),
                &settings(),
                false,
                &header,
            )
            .unwrap()
        };
        let kept = read(r#"{"product": "Fusion", "author": "", "description": "x"}"#);
        assert_eq!(kept.author, "Header Author");
        assert_eq!(kept.description, "Header text");
        let replaced =
            read(r#"{"product": "Fusion", "author": "M", "description": {"": "D"}}"#);
        assert_eq!(replaced.author, "M");
        assert_eq!(replaced.description, "D");
    }

    #[test]
    fn kind_follows_the_reader_rule() {
        let in_addins = |text: &str| {
            Manifest::parse(
                text,
                Path::new("/p"),
                Path::new("/p/p.manifest"),
                &settings(),
                true,
                &LegacyHeader::default(),
            )
            .unwrap()
            .kind
        };
        assert_eq!(
            in_addins(r#"{"product": "Fusion"}"#),
            ScriptKind::AddIn
        );
        assert_eq!(
            in_addins(r#"{"product": "Fusion", "type": "AddIn"}"#),
            ScriptKind::Script
        );
        assert_eq!(
            parse(r#"{"product": "Fusion", "type": "addin"}"#)
                .unwrap()
                .kind,
            ScriptKind::AddIn
        );
    }

    #[test]
    fn read_checks_the_entry_and_scans_python_headers() {
        let dir = tempfile::tempdir().unwrap();
        let folder = dir.path().join("Old");
        std::fs::create_dir_all(&folder).unwrap();
        let entry = folder.join("Old.py");
        std::fs::write(&entry, "#Author-Legacy\n#Description-Old style\n").unwrap();
        std::fs::write(
            folder.join("Old.manifest"),
            r#"{"product": "Fusion"}"#,
        )
        .unwrap();
        let manifest = Manifest::read(&entry, &settings(), false).unwrap();
        assert_eq!(manifest.author, "Legacy");
        assert_eq!(manifest.description, "Old style");
        assert!(matches!(
            Manifest::read(&folder.join("Missing.py"), &settings(), false),
            Err(ManifestRejection::EntryUnreadable(_))
        ));
        let other = folder.join("Old.txt");
        std::fs::write(&other, "x").unwrap();
        std::fs::write(
            folder.join("Old.manifest"),
            r#"{"product": "Fusion"}"#,
        )
        .unwrap();
        assert!(matches!(
            Manifest::read(&other, &settings(), false),
            Err(ManifestRejection::UnexpectedEntryType(_))
        ));
        assert_eq!(
            probe_manifest_file(&folder.join("Old.manifest")),
            ScriptKind::Unknown
        );
        assert_eq!(
            probe_manifest_file(&folder.join("None.manifest")),
            ScriptKind::Unknown
        );
    }

    #[test]
    fn manifest_path_sits_beside_the_entry() {
        assert_eq!(
            manifest_path_for(Path::new("/a/Demo/Demo.py")),
            PathBuf::from("/a/Demo/Demo.manifest")
        );
    }
}
