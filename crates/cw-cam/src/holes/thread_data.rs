//! The thread data library behind thread signatures: per-category tables of thread
//! designations and classes read from `.csv` files in a folder the user supplies.
//!
//! A thread table file holds one record per line:
//!
//! ```text
//! Units,<Inch or anything else for millimetres>
//! Category,<category name>
//! <header line, ignored>
//! <designation>,<class>,<minor diameter low>,<minor diameter high>,<major diameter>,<pitch or threads per inch>[,<optional length>]
//! ```
//!
//! Values are converted to millimetres; in an inch table the fourth number is threads per inch
//! and becomes a pitch. Fields are split at every comma with no quoting or trimming. The first
//! row of a (designation, class) pair is kept; the first file of a category is kept.

use std::collections::BTreeMap;
use std::path::{Path, PathBuf};
use std::sync::{Mutex, OnceLock};

use super::dimension::stod;
use crate::sim::format::strtod_prefix;

/// Millimetres per inch.
const MM_PER_INCH: f64 = 25.4;

/// The comparison tolerance of thread data (`MfgThreadData::eps`).
pub const EPS: f64 = 1e-6;

/// A thread table could not be read.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum ThreadDataError {
    /// The optional seventh field of a row is not a number (`stod`).
    Number { file: PathBuf, line: String },
    /// The folder could not be listed.
    Folder(String),
}

impl std::fmt::Display for ThreadDataError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Number { file, line } => {
                write!(f, "invalid number in thread table {}: {line}", file.display())
            }
            Self::Folder(m) => write!(f, "thread table folder: {m}"),
        }
    }
}

/// One thread: a designation in one class (`MfgThreadData`). Lengths in millimetres.
#[derive(Debug, Clone, PartialEq)]
pub struct ThreadData {
    pub designation: String,
    pub thread_class: String,
    pub minor_diameter_low: f64,
    pub minor_diameter_high: f64,
    pub major_diameter: f64,
    pub pitch: f64,
    pub extra: Option<f64>,
}

/// The comma tokenizer of thread tables (`CsvLineParser`).
struct CsvLine<'a> {
    rest: Option<&'a str>,
}

impl<'a> CsvLine<'a> {
    fn new(line: &'a str) -> Self {
        Self { rest: Some(line) }
    }

    /// `readStringToken`: the text up to the next comma, or empty once the line is used up.
    fn string(&mut self) -> &'a str {
        let Some(rest) = self.rest else {
            return "";
        };
        match rest.find(',') {
            Some(i) => {
                self.rest = Some(&rest[i + 1..]);
                &rest[..i]
            }
            None => {
                self.rest = None;
                rest
            }
        }
    }

    /// `readDoubleToken`: the leading number of the token in the C locale, 0 when none.
    fn double(&mut self) -> f64 {
        let t = self.string();
        let (v, used) = strtod_prefix(t);
        if used == 0 { 0.0 } else { v }
    }
}

impl ThreadData {
    /// Reads a table row (`MfgThreadData(line, unit)`).
    pub fn from_row(line: &str, inch: bool) -> Result<Self, String> {
        let f = if inch { MM_PER_INCH } else { 1.0 };
        let mut p = CsvLine::new(line);
        let designation = p.string().to_string();
        let thread_class = p.string().to_string();
        let minor_diameter_low = p.double() * f;
        let minor_diameter_high = p.double() * f;
        let major_diameter = p.double() * f;
        let fourth = p.double();
        let pitch = if inch { 1.0 / fourth * f } else { fourth };
        let last = p.string();
        let extra = if last.is_empty() {
            None
        } else {
            Some(stod(last).map_err(|_| line.to_string())? * f)
        };
        Ok(Self {
            designation,
            thread_class,
            minor_diameter_low,
            minor_diameter_high,
            major_diameter,
            pitch,
            extra,
        })
    }

    /// The mean minor diameter (`getMinorDiameter`).
    #[must_use]
    pub fn minor_diameter(&self) -> f64 {
        (self.minor_diameter_high + self.minor_diameter_low) * 0.5
    }

    /// `matches`: whether a hole of `diameter` can carry this thread, with `tolerance`.
    #[must_use]
    pub fn matches(&self, diameter: f64, tolerance: f64) -> bool {
        let low = self.minor_diameter_low - tolerance;
        let low = if 0.0 <= low { low } else { 0.0 };
        low - EPS <= diameter && diameter <= tolerance + self.major_diameter + EPS
    }
}

/// The lines of a file as a text-mode wide stream reads them: bytes widened one to one,
/// CR LF taken as LF, Ctrl-Z ending the file.
fn read_lines(path: &Path) -> Vec<String> {
    let Ok(bytes) = std::fs::read(path) else {
        return Vec::new();
    };
    let end = bytes.iter().position(|&b| b == 0x1a).unwrap_or(bytes.len());
    let text: String = bytes[..end].iter().map(|&b| char::from(b)).collect();
    let text = text.replace("\r\n", "\n");
    let mut lines: Vec<String> = text.split('\n').map(str::to_string).collect();
    // A final newline ends the last line; it does not start an empty one.
    if lines.last().is_some_and(String::is_empty) {
        lines.pop();
    }
    lines
}

/// The threads of one category (`MfgThreadDataSet`), by designation in sorted order.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct ThreadDataSet {
    pub category: String,
    pub threads: BTreeMap<String, Vec<ThreadData>>,
}

impl ThreadDataSet {
    /// Reads a thread table file. A file that cannot be opened is an empty set.
    pub fn from_file(path: &Path) -> Result<Self, ThreadDataError> {
        let lines = read_lines(path);
        let mut it = lines.iter();
        let mut set = Self::default();
        let mut inch = false;
        if let Some(units) = it.next() {
            let mut p = CsvLine::new(units);
            p.string();
            inch = p.string() == "Inch";
        }
        if let Some(category) = it.next() {
            let mut p = CsvLine::new(category);
            p.string();
            set.category = p.string().to_string();
        }
        it.next();
        for line in it {
            let t = ThreadData::from_row(line, inch)
                .map_err(|line| ThreadDataError::Number { file: path.to_path_buf(), line })?;
            let entry = set.threads.entry(t.designation.clone()).or_default();
            if !entry.iter().any(|e| e.thread_class == t.thread_class) {
                entry.push(t);
            }
        }
        Ok(set)
    }

    /// `getAllThreadDesignations`, appended to `out`.
    pub fn all_designations(&self, out: &mut Vec<String>) {
        out.extend(self.threads.keys().cloned());
    }

    /// `getMatchingThreadData`: the first class of every designation that fits the diameter.
    #[must_use]
    pub fn matching(&self, diameter: f64, tolerance: f64) -> Vec<&ThreadData> {
        self.threads
            .values()
            .filter_map(|v| v.first())
            .filter(|t| t.matches(diameter, tolerance))
            .collect()
    }

    /// `getThreadClassesForDesignation`.
    #[must_use]
    pub fn classes_for(&self, designation: &str) -> Vec<String> {
        self.threads
            .get(designation)
            .map(|v| v.iter().map(|t| t.thread_class.clone()).collect())
            .unwrap_or_default()
    }

    /// `getThreadData`.
    #[must_use]
    pub fn thread_data(&self, designation: &str, thread_class: &str) -> Option<&ThreadData> {
        self.threads.get(designation)?.iter().find(|t| t.thread_class == thread_class)
    }
}

/// Every thread table of a folder (`MfgThreadDataUtil`), by category in sorted order.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct ThreadDataLibrary {
    pub sets: BTreeMap<String, ThreadDataSet>,
}

impl ThreadDataLibrary {
    /// `readThreadData`: every `.csv` file of the folder, in name order; the first file of a
    /// category is kept. A folder that cannot be listed gives an empty library.
    pub fn load_folder(folder: &Path) -> Result<Self, ThreadDataError> {
        let mut lib = Self::default();
        let Ok(dir) = std::fs::read_dir(folder) else {
            return Ok(lib);
        };
        let mut files: Vec<PathBuf> = dir
            .filter_map(Result::ok)
            .filter(|e| e.file_type().is_ok_and(|t| !t.is_dir()))
            .map(|e| e.path())
            .filter(|p| p.extension().is_some_and(|x| x.eq_ignore_ascii_case("csv")))
            .collect();
        files.sort_by_key(|p| p.file_name().map(|n| n.to_string_lossy().to_uppercase()));
        for f in files {
            let set = ThreadDataSet::from_file(&f)?;
            lib.sets.entry(set.category.clone()).or_insert(set);
        }
        Ok(lib)
    }

    /// `getAllCategoryNames`.
    #[must_use]
    pub fn all_category_names(&self) -> Vec<String> {
        self.sets.keys().cloned().collect()
    }

    /// `getAllThreadDesignations`: every designation of every category.
    #[must_use]
    pub fn all_designations(&self) -> Vec<String> {
        let mut out = Vec::new();
        for s in self.sets.values() {
            s.all_designations(&mut out);
        }
        out
    }

    /// `getCategoryNameFromThreadDesignation`: the first category holding the designation.
    #[must_use]
    pub fn category_of_designation(&self, designation: &str) -> String {
        self.sets
            .iter()
            .find(|(_, s)| s.threads.contains_key(designation))
            .map(|(k, _)| k.clone())
            .unwrap_or_default()
    }

    /// `getLocalizedCategoryName`: the display name of the two standard categories, empty
    /// for any other.
    #[must_use]
    pub fn localized_category_name(category: &str) -> String {
        match category {
            "ANSI Unified Screw Threads" => "ANSI unified screw threads".into(),
            "ISO Metric profile" => "ISO metric profile".into(),
            _ => String::new(),
        }
    }

    /// `getAllMatchingThreadData`: the matches of every category in turn.
    #[must_use]
    pub fn all_matching(&self, diameter: f64, tolerance: f64) -> Vec<&ThreadData> {
        self.sets.values().flat_map(|s| s.matching(diameter, tolerance)).collect()
    }

    /// `getAvailableThreadClasses`.
    #[must_use]
    pub fn available_classes(&self, category: &str, designation: &str) -> Vec<String> {
        self.sets.get(category).map(|s| s.classes_for(designation)).unwrap_or_default()
    }

    /// `getThreadData`.
    #[must_use]
    pub fn thread_data(&self, category: &str, designation: &str, thread_class: &str) -> Option<&ThreadData> {
        self.sets.get(category)?.thread_data(designation, thread_class)
    }
}

/// The folder the shared library is read from, and the library once read.
struct Shared {
    folder: Option<PathBuf>,
    library: Option<std::sync::Arc<ThreadDataLibrary>>,
}

fn shared() -> &'static Mutex<Shared> {
    static S: OnceLock<Mutex<Shared>> = OnceLock::new();
    S.get_or_init(|| Mutex::new(Shared { folder: None, library: None }))
}

/// Sets the folder of the shared thread data library; it is read again on next use.
pub fn set_thread_data_folder(folder: Option<PathBuf>) {
    let mut s = shared().lock().unwrap_or_else(std::sync::PoisonError::into_inner);
    s.folder = folder;
    s.library = None;
}

/// The shared thread data library (`MfgThreadDataUtil::get`), read on first use; empty when no
/// folder is set or the folder cannot be read.
#[must_use]
pub fn thread_data_library() -> std::sync::Arc<ThreadDataLibrary> {
    let mut s = shared().lock().unwrap_or_else(std::sync::PoisonError::into_inner);
    if s.library.is_none() {
        let lib = s
            .folder
            .as_deref()
            .and_then(|f| ThreadDataLibrary::load_folder(f).ok())
            .unwrap_or_default();
        s.library = Some(std::sync::Arc::new(lib));
    }
    s.library.clone().unwrap_or_default()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn write(dir: &Path, name: &str, text: &str) {
        std::fs::write(dir.join(name), text).unwrap();
    }

    #[test]
    fn reads_tables_and_keeps_the_first_category_file() {
        let dir = std::env::temp_dir().join(format!("cw-threads-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        write(
            &dir,
            "a.csv",
            "Units,mm\r\nCategory,Metric\r\nh\r\nM6x1,6H,4.917,5.153,6,1\r\nM6x1,6H,9,9,9,9\r\nM6x1,5H,4.9,5.1,6,1,12\r\n",
        );
        write(&dir, "b.csv", "Units,Inch\nCategory,Unified\nh\n1/4-20,2B,0.1887,0.2,0.25,20\n");
        write(&dir, "c.CSV", "Units,mm\nCategory,Metric\nh\nM8x1.25,6H,6.6,6.9,8,1.25\n");
        let lib = ThreadDataLibrary::load_folder(&dir).unwrap();
        std::fs::remove_dir_all(&dir).ok();
        assert_eq!(lib.all_category_names(), vec!["Metric".to_string(), "Unified".to_string()]);
        let m = &lib.sets["Metric"];
        assert_eq!(m.classes_for("M6x1"), vec!["6H".to_string(), "5H".to_string()]);
        assert_eq!(m.thread_data("M6x1", "5H").unwrap().extra, Some(12.0));
        let u = lib.thread_data("Unified", "1/4-20", "2B").unwrap();
        assert!((u.pitch - 25.4 / 20.0).abs() < 1e-12);
        assert!((u.major_diameter - 6.35).abs() < 1e-12);
        assert_eq!(lib.category_of_designation("1/4-20"), "Unified");
        let found: Vec<_> = lib.all_matching(5.0, 0.1).iter().map(|t| t.designation.clone()).collect();
        assert_eq!(found, vec!["M6x1".to_string(), "1/4-20".to_string()]);
    }
}
