//! Nesting settings kept for the application across sessions: the values last written to
//! each engine property, the inventory quantities last entered in a study's packaging
//! table and the folder a sheet was last exported to.

use std::path::{Path, PathBuf};
use std::sync::{Mutex, MutexGuard, PoisonError};

use serde::{Deserialize, Serialize};

use super::model::{UNLIMITED_INVENTORY, remembered_values, stored_class};

/// How an unlimited inventory is shown and entered.
pub const UNLIMITED_TEXT: &str = "∞";

/// The most inventory quantities kept as recently entered.
const QUANTITY_MRU_SIZE: usize = 3;

/// The inventory quantities last entered, newest first, as text.
pub fn quantity_mru() -> MutexGuard<'static, Vec<String>> {
    static MRU: Mutex<Vec<String>> = Mutex::new(Vec::new());
    MRU.lock().unwrap_or_else(PoisonError::into_inner)
}

/// The folder a sheet was last exported to (`None`: none yet).
pub fn last_export_folder() -> MutexGuard<'static, Option<PathBuf>> {
    static FOLDER: Mutex<Option<PathBuf>> = Mutex::new(None);
    FOLDER.lock().unwrap_or_else(PoisonError::into_inner)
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

/// How the inventory editor's validator judges a text. An edit that makes the text
/// [`Invalid`](QuantityInput::Invalid) is refused, and only an
/// [`Acceptable`](QuantityInput::Acceptable) text is complete.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum QuantityInput {
    /// Not the start of a quantity.
    Invalid,
    /// Could become a quantity.
    Intermediate,
    /// A quantity: [`UNLIMITED_TEXT`] or a whole number from 1 to `i32::MAX`.
    Acceptable,
}

/// Judges an inventory text as the editor's validator does: [`UNLIMITED_TEXT`] is
/// acceptable; any other text is judged as a whole number from 1 to `i32::MAX`. Such a
/// number may start with a sign and group its digits with commas, each after a digit; the
/// commas do not count as digits. A minus sign, or any other character, is invalid. A number
/// in range is acceptable when its commas group its digits by three; a number below 1 is
/// intermediate, as is one above the maximum unless it has more digits than the maximum.
#[must_use]
pub fn quantity_input(text: &str) -> QuantityInput {
    use QuantityInput::{Acceptable, Intermediate, Invalid};
    if text == UNLIMITED_TEXT {
        return Acceptable;
    }
    let mut number = String::new();
    let mut last = None;
    for c in text.chars() {
        match c {
            '0'..='9' => number.push(c),
            '+' | '-' if last.is_none() => number.push(c),
            ',' if last.is_some_and(|l: char| l.is_ascii_digit()) => {}
            _ => return Invalid,
        }
        last = Some(c);
    }
    if number.is_empty() {
        return Intermediate;
    }
    if number.starts_with('-') {
        return Invalid;
    }
    let digits = number.strip_prefix('+').unwrap_or(&number);
    if digits.is_empty() {
        return Intermediate;
    }
    let Ok(entered) = digits.parse::<i64>() else {
        return Invalid;
    };
    if (1..=i64::from(i32::MAX)).contains(&entered) {
        let whole = text.strip_prefix('+').unwrap_or(text);
        let mut groups = whole.split(',');
        let first = groups.next().unwrap_or_default().len();
        let grouped =
            !whole.contains(',') || ((1..=3).contains(&first) && groups.all(|g| g.len() == 3));
        return if grouped { Acceptable } else { Intermediate };
    }
    let max_digits = i32::MAX.to_string().len();
    if entered > i64::from(i32::MAX) && digits.len() > max_digits {
        Invalid
    } else {
        Intermediate
    }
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
    #[serde(default, rename = "lastExportedDir")]
    last_export_folder: Option<PathBuf>,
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
/// stored value not already written in this session, the stored quantities when none have
/// been entered yet, and the stored export folder when nothing has been exported yet.
pub fn load(path: &Path) {
    let stored = read(path);
    let mut values = remembered_values();
    for (key, value) in stored.values {
        let key = match key.split_once('.') {
            Some((class, name)) => format!("{}.{name}", stored_class(class)),
            None => key,
        };
        values.entry(key).or_insert(value);
    }
    drop(values);
    let mut mru = quantity_mru();
    if mru.is_empty() {
        *mru = stored.quantity_mru;
    }
    let mut folder = last_export_folder();
    if folder.is_none() {
        *folder = stored.last_export_folder;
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
        last_export_folder: last_export_folder().clone(),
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
    fn the_editor_judges_a_quantity_as_its_validator_does() {
        use QuantityInput::{Acceptable, Intermediate, Invalid};
        for (text, state) in [
            (UNLIMITED_TEXT, Acceptable),
            ("12", Acceptable),
            ("+12", Acceptable),
            ("2147483647", Acceptable),
            ("00012", Acceptable),
            ("1,000", Acceptable),
            ("12,345,678", Acceptable),
            ("", Intermediate),
            ("+", Intermediate),
            ("0", Intermediate),
            ("1,00", Intermediate),
            ("1234,567", Intermediate),
            ("2147483648", Intermediate),
            ("9999999999", Intermediate),
            ("00000000000", Intermediate),
            ("21474836480", Invalid),
            ("99999999999999999999", Invalid),
            ("1x2", Invalid),
            ("-1", Invalid),
            ("-", Invalid),
            ("1-", Invalid),
            ("++1", Invalid),
            (",1", Invalid),
            ("1,,000", Invalid),
            ("+,1", Invalid),
            (" 1", Invalid),
            ("1.0", Invalid),
            ("∞1", Invalid),
        ] {
            assert_eq!(quantity_input(text), state, "{text:?}");
        }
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
        stored.values.insert("NestStudy.maxRunTime".into(), 123.0);
        stored.quantity_mru = vec!["4".into()];
        stored.last_export_folder = Some(dir.clone());
        write(&path, &stored).unwrap();
        let back = read(&path);
        assert_eq!(back.values["NestStudy.maxRunTime"], 123.0);
        assert_eq!(back.quantity_mru, ["4"]);
        assert_eq!(back.last_export_folder.as_ref(), Some(&dir));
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
        // under the class's earlier name
        stored
            .values
            .insert("XYZNestStudy.settingsTest".into(), 4.0);
        stored.quantity_mru = vec!["6".into()];
        write(&path, &stored).unwrap();
        // a value already written this session is newer than the stored one
        remembered_values().insert("SettingsTest.written".into(), 2.0);
        quantity_mru().clear();
        attach(Some(path.clone()));
        assert_eq!(remembered_values()["SettingsTest.stored"], 7.0);
        assert_eq!(remembered_values()["NestStudy.settingsTest"], 4.0);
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
