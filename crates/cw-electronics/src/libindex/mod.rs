//! The library index: a SQLite database of every library on this computer
//! (what the Libraries panel shows), its published views, read-only queries
//! over them, library search and lookups by reference.
//!
//! - [`index`]: the database and how library files are indexed;
//! - [`views`]: the published views a query may read;
//! - [`query`]: one guarded read-only query;
//! - [`search`]: search inputs, their SQL and result pages;
//! - [`quantity`]: quantities such as `4k7` and `100nF`;
//! - [`refs`]: component and package references.

pub mod index;
pub mod qtnum;
pub mod quantity;
pub mod query;
pub mod refs;
pub mod search;
pub mod views;

use std::path::{Path, PathBuf};

use query::{QueryResult, QueryValue, execute_query};
use search::{SearchInput, SearchPage, quote};
use views::{DesignLibraries, ViewScope};

/// Error codes of the library index.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LibraryErrorCode {
    /// An argument is out of range or inconsistent.
    InvalidArgument,
    /// The index is missing or unreadable.
    DatabaseUnavailable,
    /// The SQL is not valid or names unknown tables or functions.
    SyntaxError,
    /// The SQL does something other than read the published views.
    NotAllowed,
    /// The time limit passed, or the index stayed busy.
    Timeout,
    /// A reference no longer resolves.
    StaleRef,
}

impl LibraryErrorCode {
    /// The code's name.
    pub fn as_str(self) -> &'static str {
        match self {
            Self::InvalidArgument => "invalidArgument",
            Self::DatabaseUnavailable => "databaseUnavailable",
            Self::SyntaxError => "syntaxError",
            Self::NotAllowed => "notAllowed",
            Self::Timeout => "timeout",
            Self::StaleRef => "staleRef",
        }
    }
}

/// A failure with its code and message.
#[derive(Clone, Debug, PartialEq)]
pub struct LibraryError {
    /// The code.
    pub code: LibraryErrorCode,
    /// The message.
    pub message: String,
}

impl std::fmt::Display for LibraryError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "{}: {}", self.code.as_str(), self.message)
    }
}

impl std::error::Error for LibraryError {}

/// An indexed library.
#[derive(Clone, Debug, PartialEq)]
pub struct IndexedLibrary {
    /// Library id in the index.
    pub id: i64,
    /// Name.
    pub name: String,
    /// Description.
    pub description: String,
    /// `local`, `managed` or `hub`.
    pub kind: String,
    /// URN (managed and hub libraries).
    pub urn: String,
    /// Local path, or the downloaded copy.
    pub path: String,
    /// Folder of a managed library.
    pub folder: String,
    /// In use.
    pub is_active: bool,
    /// Public managed library.
    pub is_public: bool,
    /// A newer version exists.
    pub is_update_available: bool,
}

/// An attribute of an indexed device technology.
#[derive(Clone, Debug, PartialEq)]
pub struct IndexedAttribute {
    /// Name.
    pub name: String,
    /// Value text.
    pub value: String,
    /// Value as a quantity; NaN when it is not one.
    pub numeric_value: f64,
    /// Normalised unit; empty when none.
    pub unit: String,
}

/// One device (package variant and technology) of an indexed component.
#[derive(Clone, Debug, PartialEq)]
pub struct IndexedDevice {
    /// Component reference of this device and technology.
    pub reference: String,
    /// Device (package variant) name.
    pub name: String,
    /// Technology.
    pub technology: String,
    /// Technology id in the index.
    pub technology_id: Option<i64>,
    /// Technologies of this package variant, with their references.
    pub technologies: Vec<(String, String)>,
    /// Package reference.
    pub package_ref: Option<String>,
}

impl IndexedDevice {
    /// Number of technologies of this package variant.
    pub fn technology_count(&self) -> usize {
        self.technologies.len()
    }

    /// Technology `i`.
    pub fn technology_item(&self, i: usize) -> Option<&str> {
        self.technologies.get(i).map(|(t, _)| t.as_str())
    }

    /// The reference of technology `t` (exact); empty when absent.
    pub fn ref_for_technology(&self, t: &str) -> String {
        self.technologies
            .iter()
            .find(|(n, _)| n == t)
            .map(|(_, r)| r.clone())
            .unwrap_or_default()
    }
}

/// An indexed component (device set).
#[derive(Clone, Debug, PartialEq)]
pub struct IndexedComponent {
    /// Name.
    pub name: String,
    /// Description.
    pub description: String,
    /// Library id.
    pub library_id: i64,
    /// Devices: the referenced one first, then by device and technology.
    pub devices: Vec<IndexedDevice>,
    /// The value is set at placement.
    pub is_generic: bool,
}

/// An indexed package.
#[derive(Clone, Debug, PartialEq)]
pub struct IndexedPackage {
    /// Package reference.
    pub reference: String,
    /// Name.
    pub name: String,
    /// Description.
    pub description: String,
    /// Library id.
    pub library_id: i64,
    /// Has pads.
    pub has_pads: bool,
    /// Has SMDs.
    pub has_smds: bool,
    /// Has a 3D model.
    pub has_3d_model: bool,
}

/// Rows of a result as name → value lookups.
struct Rows<'a>(&'a QueryResult);

impl Rows<'_> {
    fn get<'b>(&'b self, row: &'b [QueryValue], name: &str) -> &'b QueryValue {
        self.0
            .columns
            .iter()
            .position(|c| c == name)
            .and_then(|i| row.get(i))
            .unwrap_or(&QueryValue::Null)
    }
    fn text(&self, row: &[QueryValue], name: &str) -> String {
        self.get(row, name).to_text()
    }
    fn opt(&self, row: &[QueryValue], name: &str) -> Option<String> {
        match self.get(row, name) {
            QueryValue::Null => None,
            v => Some(v.to_text()),
        }
    }
    fn int(&self, row: &[QueryValue], name: &str) -> i64 {
        self.get(row, name).to_double() as i64
    }
}

fn stale(what: &str) -> LibraryError {
    LibraryError {
        code: LibraryErrorCode::StaleRef,
        message: format!("{what} no longer exists or the reference is not valid."),
    }
}

/// The condition selecting the library a reference names; `None` for an
/// unknown library type.
fn library_where(libtype: &str, location: &str) -> Option<String> {
    let (kind, column) = match libtype {
        "ltLocalPath" => ("local", "path"),
        "ltOnlineId" => ("managed", "urn"),
        "ltWipId" => ("hub", "urn"),
        _ => return None,
    };
    Some(format!(
        "library_id IN (SELECT library_id FROM libraries_v1 WHERE type = {} AND {column} = {})",
        quote(kind),
        quote(location)
    ))
}

/// The library index of this computer and the scope its views apply.
#[derive(Clone, Debug)]
pub struct LibraryManager {
    db_path: Option<PathBuf>,
    /// The library filter of the views.
    pub scope: ViewScope,
}

/// Rows and timeout of the manager's own lookups.
const LOOKUP_ROWS: i32 = 10_000;
const LOOKUP_TIMEOUT: f64 = 2.0;

impl LibraryManager {
    /// A manager over the index at `db_path` (`None`: no index).
    pub fn new(db_path: Option<&Path>) -> Self {
        Self {
            db_path: db_path.map(Path::to_path_buf),
            scope: ViewScope::default(),
        }
    }

    /// The index file.
    pub fn db_path(&self) -> Option<&Path> {
        self.db_path.as_deref()
    }

    /// A new search input with the defaults.
    pub fn create_search_input(&self, text: &str) -> SearchInput {
        SearchInput::new(text)
    }

    /// Runs one read-only query over the published views.
    pub fn execute_query(
        &self,
        sql: &str,
        max_rows: i32,
        timeout_seconds: f64,
        design: Option<&DesignLibraries>,
    ) -> Result<QueryResult, LibraryError> {
        execute_query(
            self.db_path(),
            sql,
            max_rows,
            timeout_seconds,
            &self.scope,
            design,
        )
    }

    fn lookup(
        &self,
        sql: &str,
        design: Option<&DesignLibraries>,
    ) -> Result<QueryResult, LibraryError> {
        self.execute_query(sql, LOOKUP_ROWS, LOOKUP_TIMEOUT, design)
    }

    /// One page of search hits.
    pub fn search(&self, input: &SearchInput) -> Result<SearchPage, LibraryError> {
        search::search(self.db_path(), &self.scope, input)
    }

    /// The page after `page`; `None` on the last page.
    pub fn next_page(&self, page: &SearchPage) -> Option<Result<SearchPage, LibraryError>> {
        page.next_page_input().map(|i| self.search(&i))
    }

    /// The indexed libraries, by name.
    pub fn libraries(&self) -> Result<Vec<IndexedLibrary>, LibraryError> {
        let r = self.lookup(
            "SELECT * FROM libraries_v1 ORDER BY name COLLATE NOCASE",
            None,
        )?;
        let rows = Rows(&r);
        Ok(r.rows
            .iter()
            .map(|row| IndexedLibrary {
                id: rows.int(row, "library_id"),
                name: rows.text(row, "name"),
                description: rows.text(row, "description"),
                kind: rows.text(row, "type"),
                urn: rows.text(row, "urn"),
                path: rows.text(row, "path"),
                folder: rows.text(row, "folder"),
                is_active: rows.int(row, "is_active") != 0,
                is_public: rows.int(row, "is_public") != 0,
                is_update_available: rows.int(row, "update_available") != 0,
            })
            .collect())
    }

    /// The library with this id.
    pub fn library(&self, id: i64) -> Result<IndexedLibrary, LibraryError> {
        self.libraries()?
            .into_iter()
            .find(|l| l.id == id)
            .ok_or_else(|| stale("The library"))
    }

    /// The component a reference names, its device first.
    pub fn component_by_ref(
        &self,
        reference: &str,
        design: Option<&DesignLibraries>,
    ) -> Result<IndexedComponent, LibraryError> {
        let parts = refs::split_ref(reference, "c1:", 5).ok_or_else(|| stale("The component"))?;
        let lib = library_where(&parts[0], &parts[1]).ok_or_else(|| stale("The component"))?;
        let wh = format!("{lib} AND component = {}", quote(&parts[2]));
        let r = self.lookup(
            &format!("SELECT * FROM components_v1 WHERE {wh} ORDER BY device, technology"),
            design,
        )?;
        if r.rows.is_empty() {
            return Err(stale("The component"));
        }
        let rows = Rows(&r);
        let first = &r.rows[0];
        let mut devices: Vec<IndexedDevice> = r
            .rows
            .iter()
            .map(|row| {
                let name = rows.text(row, "device");
                let technologies = r
                    .rows
                    .iter()
                    .filter(|o| rows.text(o, "device") == name)
                    .map(|o| (rows.text(o, "technology"), rows.text(o, "ref")))
                    .collect();
                IndexedDevice {
                    reference: rows.text(row, "ref"),
                    name,
                    technology: rows.text(row, "technology"),
                    technology_id: rows
                        .opt(row, "technology_id")
                        .map(|_| rows.int(row, "technology_id")),
                    technologies,
                    package_ref: rows.opt(row, "package_ref"),
                }
            })
            .collect();
        if let Some(i) = devices
            .iter()
            .position(|d| d.name == parts[3] && d.technology == parts[4])
        {
            let d = devices.remove(i);
            devices.insert(0, d);
        }
        Ok(IndexedComponent {
            name: rows.text(first, "component"),
            description: rows.text(first, "description"),
            library_id: rows.int(first, "library_id"),
            devices,
            is_generic: rows.int(first, "is_generic") != 0,
        })
    }

    /// The package a reference names.
    pub fn package_by_ref(
        &self,
        reference: &str,
        design: Option<&DesignLibraries>,
    ) -> Result<IndexedPackage, LibraryError> {
        let parts = refs::split_ref(reference, "p1:", 3).ok_or_else(|| stale("The package"))?;
        let lib = library_where(&parts[0], &parts[1]).ok_or_else(|| stale("The package"))?;
        let r = self.lookup(
            &format!(
                "SELECT * FROM packages_v1 WHERE {lib} AND package = {} LIMIT 1",
                quote(&parts[2])
            ),
            design,
        )?;
        let row = r.rows.first().ok_or_else(|| stale("The package"))?;
        let rows = Rows(&r);
        Ok(IndexedPackage {
            reference: rows.text(row, "package_ref"),
            name: rows.text(row, "package"),
            description: rows.text(row, "description"),
            library_id: rows.int(row, "library_id"),
            has_pads: rows.int(row, "has_pads") != 0,
            has_smds: rows.int(row, "has_smds") != 0,
            has_3d_model: rows.int(row, "has_3d_model") != 0,
        })
    }

    /// The attributes of a device technology, by name.
    pub fn attributes(&self, technology_id: i64) -> Result<Vec<IndexedAttribute>, LibraryError> {
        let r = self.lookup(
            &format!(
                "SELECT name, value, value_num, value_unit FROM attributes_v1 WHERE technology_id = {technology_id} ORDER BY name COLLATE NOCASE"
            ),
            None,
        )?;
        let rows = Rows(&r);
        Ok(r.rows
            .iter()
            .map(|row| IndexedAttribute {
                name: rows.text(row, "name"),
                value: rows.text(row, "value"),
                numeric_value: match rows.get(row, "value_num") {
                    QueryValue::Null => f64::NAN,
                    v => v.to_double(),
                },
                unit: rows.text(row, "value_unit"),
            })
            .collect())
    }
}

#[cfg(test)]
mod tests;
