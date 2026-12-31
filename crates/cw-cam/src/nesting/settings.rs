//! Nesting settings kept for the application across sessions: the values last written to
//! each engine property and the inventory quantities last entered in a study's packaging
//! table.

use std::path::{Path, PathBuf};
use std::sync::{Mutex, MutexGuard, PoisonError};

use serde::{Deserialize, Serialize};

use super::model::{UNLIMITED_INVENTORY, remembered_values};

/// How an unlimited inventory is shown and entered.
pub const UNLIMITED_TEXT: &str = "∞";

/// The most inventory quantities kept as recently entered.
const QUANTITY_MRU_SIZE: usize = 3;

/// The inventory quantities last entered, newest first, as text.
pub fn quantity_mru() -> MutexGuard<'static, Vec<String>> {
    static MRU: Mutex<Vec<String>> = Mutex::new(Vec::new());
    MRU.lock().unwrap_or_else(PoisonError::into_inner)
}

/// The choices an inventory cell offers: the recently entered quantities that read as
/// limited counts, then the cell's own quantity when it is limited and not among them, then
/// [`UNLIMITED_TEXT`].
#[must_use]
pub fn quantity_choices(current: i32) -> Vec<String> {
    let mut counts: Vec<i32> = quantity_mru()
        .iter()
        .filter_map(|t| t.parse::<i32>().ok())
        .filter(|&n| n != UNLIMITED_INVENTORY)
        .collect();
    if current != UNLIMITED_INVENTORY && !counts.contains(&current) {
        counts.push(current);
    }
    counts
        .iter()
        .map(i32::to_string)
        .chain(std::iter::once(UNLIMITED_TEXT.to_string()))
        .collect()
}

/// Reads an entered inventory quantity: [`UNLIMITED_TEXT`] is unlimited and a whole number
/// is that count, at least 1; anything else leaves the quantity as it was (`None`). A limited
/// count not already among the recently entered quantities becomes the newest of them, and
/// the settings are persisted.
#[must_use]
pub fn accept_quantity(text: &str) -> Option<i32> {
    if text == UNLIMITED_TEXT {
        return Some(UNLIMITED_INVENTORY);
    }
    let count = text.parse::<i32>().ok()?.max(1);
    if count != UNLIMITED_INVENTORY {
        let mut mru = quantity_mru();
        let entry = count.to_string();
        if !mru.contains(&entry) {
            if mru.len() >= QUANTITY_MRU_SIZE {
                mru.pop();
            }
            mru.insert(0, entry);
            drop(mru);
            persist();
        }
    }
    Some(count)
}

#[derive(Default, Serialize, Deserialize)]
struct Stored {
    #[serde(default)]
    values: std::collections::BTreeMap<String, f64>,
    #[serde(default, rename = "nestStudyQuantityMRU")]
    quantity_mru: Vec<String>,
}

fn read(path: &Path) -> Stored {
    std::fs::read_to_string(path)
        .ok()
        .and_then(|text| serde_json::from_str(&text).ok())
        .unwrap_or_default()
}

fn write(path: &Path, stored: &Stored) -> std::io::Result<()> {
    if let Some(dir) = path.parent() {
        std::fs::create_dir_all(dir)?;
    }
    let text = serde_json::to_string_pretty(stored).map_err(std::io::Error::other)?;
    std::fs::write(path, text)
}

fn file() -> MutexGuard<'static, Option<PathBuf>> {
    static FILE: Mutex<Option<PathBuf>> = Mutex::new(None);
    FILE.lock().unwrap_or_else(PoisonError::into_inner)
}

/// Keeps the settings in the file at `path` from now on, loading them from it; `None` keeps
/// them in memory only.
pub fn attach(path: Option<PathBuf>) {
    if let Some(p) = &path {
        load(p);
    }
    *file() = path;
}

/// Writes the settings to the attached file, if any; a write that fails leaves the file as
/// it was.
pub fn persist() {
    let path = file().clone();
    if let Some(p) = path {
        let _ = save(&p);
    }
}

/// Takes the settings stored at `path` (a missing or unreadable file holds none): each
/// stored value not already written in this session, and the stored quantities when none
/// have been entered yet.
pub fn load(path: &Path) {
    let stored = read(path);
    let mut values = remembered_values();
    for (key, value) in stored.values {
        values.entry(key).or_insert(value);
    }
    drop(values);
    let mut mru = quantity_mru();
    if mru.is_empty() {
        *mru = stored.quantity_mru;
    }
}

/// Stores the settings at `path`, creating its folder.
///
/// # Errors
/// When the folder or file cannot be written.
pub fn save(path: &Path) -> std::io::Result<()> {
    let stored = Stored {
        values: remembered_values().clone(),
        quantity_mru: quantity_mru().clone(),
    };
    write(path, &stored)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The quantities are process-wide; the tests that touch them run one at a time.
    fn guard() -> MutexGuard<'static, ()> {
        static LOCK: Mutex<()> = Mutex::new(());
        LOCK.lock().unwrap_or_else(PoisonError::into_inner)
    }

    #[test]
    fn entered_quantities_are_read_and_the_last_three_kept() {
        let _g = guard();
        quantity_mru().clear();
        assert_eq!(quantity_choices(UNLIMITED_INVENTORY), ["∞"]);
        assert_eq!(quantity_choices(7), ["7", "∞"]);
        assert_eq!(accept_quantity("∞"), Some(UNLIMITED_INVENTORY));
        assert_eq!(accept_quantity("x"), None);
        assert_eq!(accept_quantity(""), None);
        assert!(quantity_mru().is_empty());
        // below 1 reads as 1
        assert_eq!(accept_quantity("0"), Some(1));
        assert_eq!(accept_quantity("-4"), Some(1));
        assert_eq!(*quantity_mru(), ["1"]);
        assert_eq!(accept_quantity("5"), Some(5));
        assert_eq!(accept_quantity("1"), Some(1));
        assert_eq!(*quantity_mru(), ["5", "1"]);
        assert_eq!(accept_quantity("9"), Some(9));
        assert_eq!(accept_quantity("12"), Some(12));
        assert_eq!(*quantity_mru(), ["12", "9", "5"]);
        // the cell's own count joins the choices when it is not among them
        assert_eq!(quantity_choices(9), ["12", "9", "5", "∞"]);
        assert_eq!(quantity_choices(2), ["12", "9", "5", "2", "∞"]);
        // the largest count is unlimited and is not kept
        let max = UNLIMITED_INVENTORY.to_string();
        assert_eq!(accept_quantity(&max), Some(UNLIMITED_INVENTORY));
        assert_eq!(*quantity_mru(), ["12", "9", "5"]);
        // a stored entry that is not a limited count is not offered
        quantity_mru().push(max);
        quantity_mru().push("junk".into());
        assert_eq!(quantity_choices(UNLIMITED_INVENTORY), ["12", "9", "5", "∞"]);
        quantity_mru().clear();
    }

    #[test]
    fn settings_survive_a_write_and_read() {
        let dir = std::env::temp_dir().join(format!("cw-nest-settings-{}", std::process::id()));
        let path = dir.join("sub").join("nesting.json");
        let mut stored = Stored::default();
        stored
            .values
            .insert("MAGNestStudy.maxRunTime".into(), 123.0);
        stored.quantity_mru = vec!["4".into()];
        write(&path, &stored).unwrap();
        let back = read(&path);
        assert_eq!(back.values["MAGNestStudy.maxRunTime"], 123.0);
        assert_eq!(back.quantity_mru, ["4"]);
        let text = std::fs::read_to_string(&path).unwrap();
        assert!(text.contains("nestStudyQuantityMRU"));
        // a missing or unreadable file reads as empty
        assert!(read(&dir.join("missing.json")).values.is_empty());
        std::fs::write(&path, "not json").unwrap();
        assert!(read(&path).quantity_mru.is_empty());
        std::fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn an_attached_file_is_loaded_and_kept_up_to_date() {
        let _g = guard();
        let dir = std::env::temp_dir().join(format!("cw-nest-attach-{}", std::process::id()));
        let path = dir.join("nesting.json");
        let mut stored = Stored::default();
        stored.values.insert("SettingsTest.stored".into(), 7.0);
        stored.values.insert("SettingsTest.written".into(), 1.0);
        stored.quantity_mru = vec!["6".into()];
        write(&path, &stored).unwrap();
        // a value already written this session is newer than the stored one
        remembered_values().insert("SettingsTest.written".into(), 2.0);
        quantity_mru().clear();
        attach(Some(path.clone()));
        assert_eq!(remembered_values()["SettingsTest.stored"], 7.0);
        assert_eq!(remembered_values()["SettingsTest.written"], 2.0);
        assert_eq!(*quantity_mru(), ["6"]);
        // a property write and an entered quantity reach the file
        let mut props = std::collections::BTreeMap::new();
        super::super::model::write_double(&mut props, false, "SettingsTest", "live", 3.5);
        let back = read(&path);
        assert_eq!(back.values["SettingsTest.live"], 3.5);
        assert_eq!(back.values["SettingsTest.written"], 2.0);
        assert_eq!(accept_quantity("8"), Some(8));
        assert_eq!(read(&path).quantity_mru, ["8", "6"]);
        // a write while loading is not remembered
        super::super::model::write_double(&mut props, true, "SettingsTest", "loaded", 1.0);
        assert!(!read(&path).values.contains_key("SettingsTest.loaded"));
        // detached: nothing more is written
        attach(None);
        assert_eq!(accept_quantity("11"), Some(11));
        assert_eq!(read(&path).quantity_mru, ["8", "6"]);
        // quantities entered before the file is attached are kept over the stored ones
        attach(Some(path.clone()));
        assert_eq!(*quantity_mru(), ["11", "8", "6"]);
        attach(None);
        quantity_mru().clear();
        std::fs::remove_dir_all(&dir).unwrap();
    }
}
