//! The per-user program list and the start-up crash marker.
//!
//! **The program list** is the file `JSLoadedScriptsinfo` (no extension) in the per-user
//! data folder: an object whose only key is `loadedScripts`, holding one object per known
//! program (hidden ones included) in ascending entry-path order. Each object has, in this
//! order: `name` (the stored name), `path` (the entry path), `location` (the internal
//! location type), `isRemoved`, `isFavorite` and `runOnStartup`. It is written in the
//! layout of [`crate::json`]; the old file is deleted first, so a failed write leaves no
//! file.
//!
//! Paths of programs from the shipped folders are written relative to a placeholder token:
//! a location-4 path has the first occurrence of the internal add-ins folder's text
//! replaced by [`INTERNAL_TOKEN`]; a location-5 path has the C++ or the Python add-in
//! samples folder's text (chosen by the entry's host) replaced by its token. Everything
//! else (the TypeScript and script samples included) is written in full. On reading, a path
//! that starts with a token (tested in the order C++, Python, internal) has that token's
//! first occurrence replaced by the folder.
//!
//! Reading tolerates everything: a missing file, invalid JSON, or a missing or non-array
//! `loadedScripts` yields no entries; an element without a string `path` is skipped, and so
//! is one carrying the legacy `isSample: true`.
//!
//! **The crash marker** is the file `startingAddin` in the same folder. The start-up pass
//! reads its first line, deletes it, and then writes each program's entry path into it
//! (no newline) for exactly as long as that program's start-up run lasts.

use std::io;
use std::path::{Path, PathBuf};

use serde_json::Value;

use crate::enums::{HostType, LocationType};
use crate::json::{JsonObject, JsonValue, to_formatted};
use crate::paths::{EntryPath, HostPaths};

/// The program list's file name.
pub const STORE_FILE: &str = "JSLoadedScriptsinfo";
/// The crash marker's file name.
pub const MARKER_FILE: &str = "startingAddin";
/// The token for the internal add-ins folder.
pub const INTERNAL_TOKEN: &str = "_INTERNAL_ADDINS_PATH_";
/// The token for the C++ add-in samples folder.
pub const SAMPLE_CPP_TOKEN: &str = "_SAMPLE_CPP_ADDINS_PATH_";
/// The token for the Python add-in samples folder.
pub const SAMPLE_PYTHON_TOKEN: &str = "_SAMPLE_PYTHON_ADDINS_PATH_";

/// One program as the list stores it.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct StoreLine {
    /// The stored name.
    pub name: String,
    /// The entry path.
    pub entry: EntryPath,
    /// The internal location type.
    pub location: LocationType,
    /// The entry's host (it picks the samples token).
    pub host_type: HostType,
    /// The removed (hidden) flag.
    pub is_removed: bool,
    /// The favourite flag.
    pub is_favorite: bool,
    /// The run-on-startup flag.
    pub run_on_startup: bool,
}

/// One element read back from the list.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct StoredEntry {
    /// The entry path after token expansion.
    pub path: PathBuf,
    /// The location a token implies: 4 for the internal token, 5 for a samples token.
    pub token_location: Option<LocationType>,
    /// The stored `location`, when it is an integer.
    pub location: Option<i32>,
    /// The stored `name`.
    pub name: Option<String>,
    /// The stored `isRemoved`.
    pub is_removed: Option<bool>,
    /// The stored `isFavorite`.
    pub is_favorite: Option<bool>,
    /// The stored `runOnStartup`.
    pub run_on_startup: Option<bool>,
}

impl StoredEntry {
    /// The location a program restored from this element alone gets: the token's, else the
    /// stored one, else 0.
    #[must_use]
    pub fn restored_location(&self) -> LocationType {
        self.token_location
            .unwrap_or(LocationType(self.location.unwrap_or(0)))
    }
}

fn folder_text(folder: &Path) -> String {
    folder.to_string_lossy().into_owned()
}

fn replace_first(text: &str, from: &str, to: &str) -> Option<String> {
    if from.is_empty() {
        return None;
    }
    text.find(from)
        .map(|index| format!("{}{to}{}", &text[..index], &text[index + from.len()..]))
}

/// The path text the list stores for a program.
#[must_use]
pub fn stored_path(line: &StoreLine, paths: &HostPaths) -> String {
    let text = line.entry.as_str();
    let replacement = match line.location {
        LocationType::INTERNAL => Some((folder_text(&paths.internal_addins), INTERNAL_TOKEN)),
        LocationType::SAMPLES => match line.host_type {
            HostType::Cpp => Some((folder_text(&paths.samples.cpp_addins), SAMPLE_CPP_TOKEN)),
            HostType::Python => Some((
                folder_text(&paths.samples.python_addins),
                SAMPLE_PYTHON_TOKEN,
            )),
            HostType::TypeScript => None,
        },
        _ => None,
    };
    replacement
        .and_then(|(folder, token)| replace_first(text, &folder, token))
        .unwrap_or_else(|| text.to_owned())
}

/// Expands a stored path: a leading token is replaced by its folder; the result is made
/// absolute.
#[must_use]
pub fn expand_path(stored: &str, paths: &HostPaths) -> (PathBuf, Option<LocationType>) {
    let tokens = [
        (
            SAMPLE_CPP_TOKEN,
            &paths.samples.cpp_addins,
            LocationType::SAMPLES,
        ),
        (
            SAMPLE_PYTHON_TOKEN,
            &paths.samples.python_addins,
            LocationType::SAMPLES,
        ),
        (
            INTERNAL_TOKEN,
            &paths.internal_addins,
            LocationType::INTERNAL,
        ),
    ];
    for (token, folder, location) in tokens {
        if stored.starts_with(token) {
            let expanded = replace_first(stored, token, &folder_text(folder))
                .unwrap_or_else(|| stored.to_owned());
            return (PathBuf::from(expanded), Some(location));
        }
    }
    let path = PathBuf::from(stored);
    let absolute = std::path::absolute(&path).unwrap_or(path);
    (absolute, None)
}

/// The list's text for these programs (already in entry-path order).
#[must_use]
pub fn store_text(lines: &[StoreLine], paths: &HostPaths) -> String {
    let records = lines
        .iter()
        .map(|line| {
            JsonValue::Object(
                JsonObject::new()
                    .with("name", line.name.as_str())
                    .with("path", stored_path(line, paths))
                    .with("location", line.location.value())
                    .with("isRemoved", line.is_removed)
                    .with("isFavorite", line.is_favorite)
                    .with("runOnStartup", line.run_on_startup),
            )
        })
        .collect();
    to_formatted(
        &JsonObject::new()
            .with("loadedScripts", JsonValue::Array(records))
            .into(),
    )
}

/// The list file's path.
#[must_use]
pub fn store_path(paths: &HostPaths) -> PathBuf {
    paths.user_data.join(STORE_FILE)
}

/// Rewrites the list: the old file is deleted, then the new one written.
pub fn write_store(lines: &[StoreLine], paths: &HostPaths) -> io::Result<()> {
    let path = store_path(paths);
    match std::fs::remove_file(&path) {
        Ok(()) => {}
        Err(error) if error.kind() == io::ErrorKind::NotFound => {}
        Err(error) => return Err(error),
    }
    std::fs::write(&path, store_text(lines, paths))
}

/// Parses list text into its usable elements.
#[must_use]
pub fn parse_store(text: &str, paths: &HostPaths) -> Vec<StoredEntry> {
    let Ok(Value::Object(root)) = serde_json::from_str::<Value>(text) else {
        return Vec::new();
    };
    let Some(Value::Array(items)) = root.get("loadedScripts") else {
        return Vec::new();
    };
    items
        .iter()
        .filter_map(|item| {
            let item = item.as_object()?;
            let stored = item.get("path")?.as_str()?;
            if item.get("isSample").and_then(Value::as_bool) == Some(true) {
                return None;
            }
            let (path, token_location) = expand_path(stored, paths);
            Some(StoredEntry {
                path,
                token_location,
                location: item
                    .get("location")
                    .and_then(Value::as_i64)
                    .and_then(|value| i32::try_from(value).ok()),
                name: item.get("name").and_then(Value::as_str).map(str::to_owned),
                is_removed: item.get("isRemoved").and_then(Value::as_bool),
                is_favorite: item.get("isFavorite").and_then(Value::as_bool),
                run_on_startup: item.get("runOnStartup").and_then(Value::as_bool),
            })
        })
        .collect()
}

/// Reads the list; anything unreadable yields no entries.
#[must_use]
pub fn read_store(paths: &HostPaths) -> Vec<StoredEntry> {
    std::fs::read(store_path(paths))
        .map(|bytes| parse_store(&String::from_utf8_lossy(&bytes), paths))
        .unwrap_or_default()
}

/// The crash marker's path.
#[must_use]
pub fn marker_path(paths: &HostPaths) -> PathBuf {
    paths.user_data.join(MARKER_FILE)
}

/// Reads the marker's first line (up to the first line feed; `""` when the file is
/// missing or unreadable) and deletes the file.
#[must_use]
pub fn take_marker(paths: &HostPaths) -> String {
    let path = marker_path(paths);
    let text = std::fs::read(&path)
        .map(|bytes| {
            let line = bytes.split(|&byte| byte == b'\n').next().unwrap_or(&[]);
            String::from_utf8_lossy(line).into_owned()
        })
        .unwrap_or_default();
    let _ = std::fs::remove_file(&path);
    text
}

/// Writes an entry path into the marker (truncating, no newline).
pub fn write_marker(paths: &HostPaths, entry: &EntryPath) -> io::Result<()> {
    std::fs::write(marker_path(paths), entry.as_str())
}

/// Deletes the marker.
pub fn clear_marker(paths: &HostPaths) {
    let _ = std::fs::remove_file(marker_path(paths));
}

#[cfg(test)]
mod tests {
    use super::*;

    fn line(entry: &str, location: LocationType, host_type: HostType) -> StoreLine {
        let entry = EntryPath::new(entry);
        StoreLine {
            name: entry.name(),
            entry,
            location,
            host_type,
            is_removed: false,
            is_favorite: true,
            run_on_startup: false,
        }
    }

    #[test]
    fn empty_list_text() {
        let paths = HostPaths::under(Path::new("/r"));
        assert_eq!(store_text(&[], &paths), "{\n\t\"loadedScripts\":\t[]\n}");
    }

    #[test]
    fn record_layout_and_key_order() {
        let paths = HostPaths::under(Path::new("/r"));
        let text = store_text(
            &[line("/x/A/A.py", LocationType::LINKED, HostType::Python)],
            &paths,
        );
        assert_eq!(
            text,
            "{\n\t\"loadedScripts\":\t[{\n\t\t\t\"name\":\t\"A\",\n\t\t\t\"path\":\t\"/x/A/A.py\",\
             \n\t\t\t\"location\":\t6,\n\t\t\t\"isRemoved\":\tfalse,\n\t\t\t\"isFavorite\":\ttrue,\
             \n\t\t\t\"runOnStartup\":\tfalse\n\t\t}]\n}"
        );
    }

    #[test]
    fn shipped_paths_use_tokens() {
        let paths = HostPaths::under(Path::new("/r"));
        let internal = line(
            "/r/internal/I/I.py",
            LocationType::INTERNAL,
            HostType::Python,
        );
        assert_eq!(
            stored_path(&internal, &paths),
            "_INTERNAL_ADDINS_PATH_/I/I.py"
        );
        let cpp_entry = format!(
            "/r/samples/cpp-addins/C/C.{}",
            HostType::Cpp.entry_extension()
        );
        let cpp = line(&cpp_entry, LocationType::SAMPLES, HostType::Cpp);
        assert!(stored_path(&cpp, &paths).starts_with("_SAMPLE_CPP_ADDINS_PATH_/C/C."));
        let python = line(
            "/r/samples/python-addins/P/P.py",
            LocationType::SAMPLES,
            HostType::Python,
        );
        assert_eq!(
            stored_path(&python, &paths),
            "_SAMPLE_PYTHON_ADDINS_PATH_/P/P.py"
        );
        // Script samples and TypeScript samples are written in full.
        let script = line(
            "/r/samples/python-scripts/S/S.py",
            LocationType::SAMPLES,
            HostType::Python,
        );
        assert_eq!(
            stored_path(&script, &paths),
            "/r/samples/python-scripts/S/S.py"
        );
        let ts = line(
            "/r/samples/typescript/T/T.ts",
            LocationType::SAMPLES,
            HostType::TypeScript,
        );
        assert_eq!(stored_path(&ts, &paths), "/r/samples/typescript/T/T.ts");
        // A user program is never tokenised.
        let user = line("/r/internal/U/U.py", LocationType::USER, HostType::Python);
        assert_eq!(stored_path(&user, &paths), "/r/internal/U/U.py");
    }

    #[test]
    fn tokens_expand_on_read() {
        let paths = HostPaths::under(Path::new("/r"));
        assert_eq!(
            expand_path("_INTERNAL_ADDINS_PATH_/I/I.py", &paths),
            (
                PathBuf::from("/r/internal/I/I.py"),
                Some(LocationType::INTERNAL)
            )
        );
        assert_eq!(
            expand_path("_SAMPLE_PYTHON_ADDINS_PATH_/P/P.py", &paths),
            (
                PathBuf::from("/r/samples/python-addins/P/P.py"),
                Some(LocationType::SAMPLES)
            )
        );
        assert_eq!(
            expand_path("/x/_INTERNAL_ADDINS_PATH_/A.py", &paths),
            (PathBuf::from("/x/_INTERNAL_ADDINS_PATH_/A.py"), None)
        );
    }

    #[test]
    fn parsing_is_tolerant() {
        let paths = HostPaths::under(Path::new("/r"));
        for bad in ["", "not json", "[]", "{}", r#"{"loadedScripts": {}}"#] {
            assert!(parse_store(bad, &paths).is_empty(), "{bad}");
        }
        let text = r#"{"loadedScripts": [
            {"path": "/x/A/A.py", "name": "Alpha", "location": 6, "isRemoved": true,
             "isFavorite": false, "runOnStartup": true},
            {"name": "no path"},
            {"path": 5},
            {"path": "/x/S/S.py", "isSample": true},
            {"path": "/x/B/B.py", "runOnStartup": "yes"}
        ]}"#;
        let entries = parse_store(text, &paths);
        assert_eq!(entries.len(), 2);
        assert_eq!(entries[0].name.as_deref(), Some("Alpha"));
        assert_eq!(entries[0].restored_location(), LocationType::LINKED);
        assert_eq!(entries[0].is_removed, Some(true));
        assert_eq!(entries[0].run_on_startup, Some(true));
        assert_eq!(entries[1].run_on_startup, None);
        assert_eq!(entries[1].restored_location(), LocationType::UNSET);
    }

    #[test]
    fn write_then_read_round_trips() {
        let dir = tempfile::tempdir().unwrap();
        let paths = HostPaths::under(dir.path());
        std::fs::create_dir_all(&paths.user_data).unwrap();
        let internal_entry = paths.internal_addins.join("I/I.py");
        let lines = [line(
            &internal_entry.to_string_lossy(),
            LocationType::INTERNAL,
            HostType::Python,
        )];
        write_store(&lines, &paths).unwrap();
        let text = std::fs::read_to_string(store_path(&paths)).unwrap();
        assert!(text.contains(INTERNAL_TOKEN));
        assert!(!text.ends_with('\n'));
        let entries = read_store(&paths);
        assert_eq!(entries.len(), 1);
        assert_eq!(entries[0].path, internal_entry);
        assert_eq!(entries[0].token_location, Some(LocationType::INTERNAL));
        assert_eq!(entries[0].is_favorite, Some(true));
    }

    #[test]
    fn marker_first_line_and_deletion() {
        let dir = tempfile::tempdir().unwrap();
        let paths = HostPaths::under(dir.path());
        std::fs::create_dir_all(&paths.user_data).unwrap();
        assert_eq!(take_marker(&paths), "");
        let entry = EntryPath::new("/x/A/A.py");
        write_marker(&paths, &entry).unwrap();
        assert_eq!(
            std::fs::read_to_string(marker_path(&paths)).unwrap(),
            "/x/A/A.py"
        );
        assert_eq!(take_marker(&paths), "/x/A/A.py");
        assert!(!marker_path(&paths).exists());
        std::fs::write(marker_path(&paths), "/y/B/B.py\nrest").unwrap();
        assert_eq!(take_marker(&paths), "/y/B/B.py");
        write_marker(&paths, &entry).unwrap();
        clear_marker(&paths);
        assert!(!marker_path(&paths).exists());
    }
}
