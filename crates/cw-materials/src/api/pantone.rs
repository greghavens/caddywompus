//! Pantone colour libraries: the reader for the colour list files of the content service and
//! the colour search.
//!
//! A file is UTF-8: the first line is the library's display name, kept byte for byte
//! (including a trailing carriage return or space); each further row has ten comma-separated
//! fields without quoting: code, name (may be empty), L*, a*, b*, R, G, B, a 1-based ordinal
//! and the collection id (the library's internal name, the same on every row). Rows end in
//! CRLF except the last.
//!
//! The reader works like a character stream in which only comma, CR and LF count as
//! whitespace. The code and the name are read up to the next comma without skipping leading
//! whitespace, so every row after the first keeps the line break of the row before it at
//! the start of its code. A number that does not parse ends the file: that row and every
//! later one are lost.
//!
//! The colour data files themselves are licensed separately and are not part of this
//! repository; tests use synthetic files in the same format.

use std::collections::{BTreeMap, BTreeSet};
use std::path::Path;

/// One colour.
#[derive(Debug, Clone, PartialEq)]
pub struct PantoneItem {
    /// Colour code (with any leading line break carried over from the previous row).
    pub code: String,
    /// Colour name; may be empty.
    pub name: String,
    /// L*, a*, b*.
    pub lab: [f64; 3],
    /// R, G, B (0–255).
    pub rgb: [i32; 3],
    /// The 1-based ordinal field (unused).
    pub ordinal: i32,
    /// The collection id: the library's internal name.
    pub collection: String,
    /// The keyword keys of this item (lower-cased code and name).
    pub keys: Vec<String>,
}

impl PantoneItem {
    /// The text shown for an item: code, a space, name.
    #[must_use]
    pub fn text(&self) -> String {
        format!("{} {}", self.code, self.name)
    }
}

/// One colour library.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct PantoneLibrary {
    /// Display name: the first line, byte for byte up to the first LF.
    pub display_name: String,
    /// Internal name: the first item's collection id, empty without items.
    pub internal_name: String,
    /// Items in file order.
    pub items: Vec<PantoneItem>,
    /// Keyword key → row indices. Keys of a row that failed to parse point at an index equal
    /// to the item count and are ignored by search.
    pub keywords: BTreeMap<String, Vec<usize>>,
}

struct Stream<'a> {
    data: &'a [u8],
    pos: usize,
    fail: bool,
}

const fn is_ws(b: u8) -> bool {
    matches!(b, b',' | b'\r' | b'\n')
}

impl Stream<'_> {
    fn getline(&mut self, delim: u8) -> String {
        if self.fail {
            return String::new();
        }
        let start = self.pos;
        while self.pos < self.data.len() && self.data[self.pos] != delim {
            self.pos += 1;
        }
        let out = String::from_utf8_lossy(&self.data[start..self.pos]).into_owned();
        if self.pos < self.data.len() {
            self.pos += 1;
        } else if start == self.pos {
            self.fail = true;
        }
        out
    }

    fn skip_ws(&mut self) {
        while self.pos < self.data.len() && is_ws(self.data[self.pos]) {
            self.pos += 1;
        }
    }

    fn token(&mut self, allowed: impl Fn(u8) -> bool) -> Option<&str> {
        if self.fail {
            return None;
        }
        self.skip_ws();
        let start = self.pos;
        while self.pos < self.data.len() && allowed(self.data[self.pos]) {
            self.pos += 1;
        }
        if start == self.pos {
            self.fail = true;
            return None;
        }
        std::str::from_utf8(&self.data[start..self.pos]).ok()
    }

    fn double(&mut self) -> f64 {
        let parsed = self
            .token(|b| b.is_ascii_digit() || matches!(b, b'+' | b'-' | b'.' | b'e' | b'E'))
            .and_then(|t| t.parse::<f64>().ok());
        parsed.unwrap_or_else(|| {
            self.fail = true;
            0.0
        })
    }

    fn int(&mut self) -> i32 {
        let parsed = self
            .token(|b| b.is_ascii_digit() || matches!(b, b'+' | b'-'))
            .and_then(|t| t.parse::<i32>().ok());
        parsed.unwrap_or_else(|| {
            self.fail = true;
            0
        })
    }

    fn word(&mut self) -> String {
        if self.fail {
            return String::new();
        }
        self.skip_ws();
        let start = self.pos;
        while self.pos < self.data.len() && !is_ws(self.data[self.pos]) {
            self.pos += 1;
        }
        if start == self.pos {
            self.fail = true;
        }
        String::from_utf8_lossy(&self.data[start..self.pos]).into_owned()
    }
}

/// Lower-case ASCII letters only, per UTF-16 unit.
fn ascii_lower(s: &str) -> String {
    s.chars()
        .map(|c| {
            if c.is_ascii_uppercase() {
                c.to_ascii_lowercase()
            } else {
                c
            }
        })
        .collect()
}

/// Read one library file.
#[must_use]
pub fn parse(data: &[u8]) -> PantoneLibrary {
    let data = data.split(|b| *b == 0).next().unwrap_or_default();
    let mut s = Stream {
        data,
        pos: 0,
        fail: false,
    };
    let mut lib = PantoneLibrary {
        display_name: s.getline(b'\n'),
        ..PantoneLibrary::default()
    };
    let mut counter = 0usize;
    while !s.fail {
        let code = s.getline(b',');
        let name = s.getline(b',');
        let mut keys = Vec::new();
        for field in [&code, &name] {
            if !field.is_empty() {
                let key = ascii_lower(field);
                lib.keywords.entry(key.clone()).or_default().push(counter);
                keys.push(key);
            }
        }
        let lab = [s.double(), s.double(), s.double()];
        let rgb = [s.int(), s.int(), s.int()];
        let ordinal = s.int();
        let collection = s.word();
        if !s.fail {
            lib.items.push(PantoneItem {
                code,
                name,
                lab,
                rgb,
                ordinal,
                collection,
                keys,
            });
        }
        counter += 1;
    }
    lib.internal_name = lib
        .items
        .first()
        .map(|i| i.collection.clone())
        .unwrap_or_default();
    lib
}

/// Load every file of a folder (no extension filter), in case-insensitive name order.
///
/// # Errors
/// The folder cannot be listed or a file cannot be read.
pub fn load_folder(dir: &Path) -> std::io::Result<Vec<PantoneLibrary>> {
    let mut files: Vec<_> = std::fs::read_dir(dir)?
        .filter_map(std::result::Result::ok)
        .filter(|e| e.file_type().is_ok_and(|t| t.is_file()))
        .map(|e| e.path())
        .collect();
    files.sort_by_key(|p| {
        p.file_name()
            .map(|n| n.to_string_lossy().to_lowercase())
            .unwrap_or_default()
    });
    files
        .iter()
        .map(|p| std::fs::read(p).map(|d| parse(&d)))
        .collect()
}

/// Split a query: ASCII lower-cased, not trimmed, split on whitespace runs, keeping a leading
/// empty term (leading whitespace or an empty query) but no trailing one.
#[must_use]
pub fn query_terms(query: &str) -> Vec<String> {
    let q = ascii_lower(query);
    let mut terms = Vec::new();
    let mut cur = String::new();
    let mut in_ws = false;
    let mut started = false;
    for c in q.chars() {
        if c.is_whitespace() {
            if !in_ws {
                terms.push(std::mem::take(&mut cur));
                in_ws = true;
            }
        } else {
            in_ws = false;
            cur.push(c);
        }
        started = true;
    }
    if !in_ws || !started {
        terms.push(cur);
    }
    terms
}

/// A message of the colour search.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum PantoneMessage {
    /// Show the hit count.
    ShowCount(usize),
    /// Hide the hit count.
    HideCount,
}

/// The colour search over the loaded libraries.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct PantoneSearch {
    snapshot: Option<Vec<String>>,
    terms: Vec<String>,
    searching: bool,
    results: BTreeMap<String, BTreeSet<usize>>,
    /// Posted messages, oldest first.
    pub messages: Vec<PantoneMessage>,
}

impl PantoneSearch {
    /// Start a search; the first start ever snapshots the loaded libraries by internal name.
    /// No matching happens here. Always true.
    pub fn start(&mut self, libraries: &[PantoneLibrary], query: &str) -> bool {
        if self.snapshot.is_none() {
            self.snapshot = Some(libraries.iter().map(|l| l.internal_name.clone()).collect());
        }
        self.terms = query_terms(query);
        self.searching = true;
        self.results.clear();
        self.messages.push(PantoneMessage::ShowCount(0));
        true
    }

    /// Match: each key of each snapshot library matches when every non-empty term is a
    /// substring of it; its rows below the item count become results. Always false.
    pub fn continue_search(&mut self, libraries: &[PantoneLibrary]) -> bool {
        if !self.searching {
            return false;
        }
        let names = self.snapshot.clone().unwrap_or_default();
        for name in &names {
            let Some(lib) = libraries.iter().find(|l| l.internal_name == *name) else {
                continue;
            };
            let set = self.results.entry(name.clone()).or_default();
            for (key, rows) in &lib.keywords {
                if self
                    .terms
                    .iter()
                    .filter(|t| !t.is_empty())
                    .all(|t| key.contains(t.as_str()))
                {
                    set.extend(rows.iter().copied().filter(|r| *r < lib.items.len()));
                }
            }
        }
        self.searching = false;
        let total = self.count(None);
        self.messages.push(PantoneMessage::ShowCount(total));
        false
    }

    /// Whether a search is running.
    #[must_use]
    pub fn is_searching(&self) -> bool {
        self.searching
    }

    /// Stop: results are kept.
    pub fn stop(&mut self) {
        self.searching = false;
    }

    /// Clear: results gone, count hidden (the argument is ignored).
    pub fn clear(&mut self, _destroy: bool) {
        self.searching = false;
        self.results.clear();
        self.messages.push(PantoneMessage::HideCount);
    }

    /// Whether row `index` of an item is a hit, looked up in the result set of the library
    /// named by the item's own collection id.
    #[must_use]
    pub fn hit(&self, item: &PantoneItem, index: usize) -> bool {
        self.results
            .get(&item.collection)
            .is_some_and(|s| s.contains(&index))
    }

    /// The hit count: one library's, or the sum over all (`None`).
    #[must_use]
    pub fn count(&self, library: Option<&str>) -> usize {
        match library {
            Some(name) => self.results.get(name).map_or(0, BTreeSet::len),
            None => self.results.values().map(BTreeSet::len).sum(),
        }
    }

    /// The hits as (library internal name, row), in library then row order.
    #[must_use]
    pub fn results(&self, libraries: &[PantoneLibrary]) -> Vec<(String, usize)> {
        libraries
            .iter()
            .filter_map(|l| self.results.get(&l.internal_name).map(|s| (l, s)))
            .flat_map(|(l, s)| s.iter().map(move |r| (l.internal_name.clone(), *r)))
            .collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const SAMPLE: &[u8] = b"Test Colours \r\nT 100,Sky ,80.5,-3.25,-20,170,200,240,1,TEST\r\nT 200,,30,10,5,90,60,50,2,TEST\r\nT 300,Ash,50,0,0,119,119,119,3,TEST";

    #[test]
    fn parse_keeps_line_breaks_and_names() {
        let lib = parse(SAMPLE);
        assert_eq!(lib.display_name, "Test Colours \r");
        assert_eq!(lib.internal_name, "TEST");
        assert_eq!(lib.items.len(), 3);
        assert_eq!(lib.items[0].code, "T 100");
        assert_eq!(lib.items[0].name, "Sky ");
        assert_eq!(lib.items[0].lab, [80.5, -3.25, -20.0]);
        assert_eq!(lib.items[0].rgb, [170, 200, 240]);
        assert_eq!(lib.items[1].code, "\r\nT 200");
        assert_eq!(lib.items[1].name, "");
        assert_eq!(lib.items[2].ordinal, 3);
        assert_eq!(lib.items[0].text(), "T 100 Sky ");
        assert_eq!(lib.keywords.get("t 100"), Some(&vec![0]));
        assert_eq!(lib.keywords.get("sky "), Some(&vec![0]));
        assert_eq!(lib.keywords.get("\r\nt 200"), Some(&vec![1]));
    }

    #[test]
    fn a_bad_number_drops_the_rest() {
        let lib = parse(b"Lib\nA,x,1,2,3,4,5,6,1,C\nB,y,bad,2,3,4,5,6,2,C\nD,z,1,2,3,4,5,6,3,C");
        assert_eq!(lib.items.len(), 1);
        // The failed row's keys point past the items.
        assert_eq!(lib.keywords.get("\nb"), Some(&vec![1]));
        let lib = parse(b"Lib\nA,x,1,2,3,4,5,6,1,C\0B,y,1,2,3,4,5,6,2,C");
        assert_eq!(lib.items.len(), 1);
    }

    #[test]
    fn terms() {
        assert_eq!(query_terms("Sky"), ["sky"]);
        assert_eq!(query_terms(" sky  ash "), ["", "sky", "ash"]);
        assert_eq!(query_terms(""), [""]);
        assert_eq!(query_terms("ÄB"), ["Äb"]);
    }

    #[test]
    fn search() {
        let libs = vec![parse(SAMPLE)];
        let mut s = PantoneSearch::default();
        assert!(!s.continue_search(&libs));
        assert!(s.start(&libs, " T 1"));
        assert!(s.is_searching());
        assert!(!s.continue_search(&libs));
        assert_eq!(s.results(&libs), [("TEST".to_string(), 0)]);
        assert!(s.hit(&libs[0].items[0], 0));
        assert_eq!(s.count(None), 1);
        s.start(&libs, "t");
        s.continue_search(&libs);
        assert_eq!(s.count(Some("TEST")), 3);
        s.stop();
        assert_eq!(s.count(None), 3);
        s.clear(false);
        assert_eq!(s.count(None), 0);
        assert_eq!(s.messages.last(), Some(&PantoneMessage::HideCount));
    }

    /// Against installed colour files when `CW_TEST_PANTONE_DIR` names their folder.
    #[test]
    fn installed_files_when_available() {
        let Some(dir) = std::env::var_os("CW_TEST_PANTONE_DIR") else {
            return;
        };
        let libs = load_folder(Path::new(&dir)).unwrap();
        assert!(!libs.is_empty());
        for l in &libs {
            assert!(!l.items.is_empty());
            assert!(l.items.iter().all(|i| i.collection == l.internal_name));
        }
    }
}
