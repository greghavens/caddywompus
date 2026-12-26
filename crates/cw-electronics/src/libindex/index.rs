//! The library index database: one row per library, device set, device,
//! technology, attribute, package, 3D package and symbol of every indexed
//! library, written from the libraries' files.

use std::path::{Path, PathBuf};

use rusqlite::{Connection, OptionalExtension, params};

use crate::eagle::EagleFile;
use crate::eagle::xml::Element;

/// The schema version the index records.
pub const SCHEMA_VERSION: i64 = 115;

const SCHEMA: &str = "
CREATE TABLE IF NOT EXISTS Info (schemaversion INTEGER PRIMARY KEY, date TEXT);
CREATE TABLE IF NOT EXISTS Libraries (id INTEGER PRIMARY KEY ASC, name TEXT NOT NULL,
  description TEXT DEFAULT '', managedfolderid INTEGER DEFAULT NULL, teamhubid TEXT DEFAULT '',
  hasurns INTEGER DEFAULT 0, multiple INTEGER DEFAULT 0, frompath INTEGER DEFAULT 0,
  downloadfilename TEXT, normalizeddownloadfilename TEXT, author TEXT, userid TEXT,
  isused INTEGER DEFAULT 0, downloaded INTEGER DEFAULT 1, updateavailable INTEGER DEFAULT 0,
  libtype TEXT DEFAULT 'ltLocalPath' CHECK (libtype IN ('ltLocalPath', 'ltOnlineId', 'ltWipId')),
  assetid TEXT, path TEXT, urn TEXT, region TEXT DEFAULT '', version INTEGER DEFAULT -1,
  locallymodified INTEGER DEFAULT 0, publiclibrary INTEGER DEFAULT 0, linkedlibrary TEXT,
  linkedversion TEXT, lastrefreshdate TEXT DEFAULT '', isexample INTEGER DEFAULT 0,
  usage_updated_at TEXT DEFAULT '', lasteditdate TEXT DEFAULT '',
  FOREIGN KEY (managedfolderid) REFERENCES ManagedFolders(folderid) ON UPDATE CASCADE ON DELETE NO ACTION);
CREATE INDEX IF NOT EXISTS idx_libraries_urn ON Libraries(urn);
CREATE INDEX IF NOT EXISTS idx_libraries_path ON Libraries(path);
CREATE TABLE IF NOT EXISTS ManagedFolders (folderid INTEGER PRIMARY KEY, name TEXT,
  userismember INTEGER DEFAULT 0, userisowner INTEGER DEFAULT 0, region TEXT DEFAULT '');
CREATE TABLE IF NOT EXISTS DeviceSets (id INTEGER PRIMARY KEY ASC, name TEXT, description TEXT,
  urn TEXT, locallymodified INTEGER DEFAULT 0, library INTEGER NOT NULL,
  currentdevice INTEGER DEFAULT NULL, uservalue INTEGER DEFAULT 0,
  FOREIGN KEY (library) REFERENCES Libraries(id) ON UPDATE CASCADE ON DELETE CASCADE,
  FOREIGN KEY (currentdevice) REFERENCES Devices(id) ON UPDATE CASCADE ON DELETE SET NULL);
CREATE UNIQUE INDEX IF NOT EXISTS idx_devicesets_key ON DeviceSets(name, library);
CREATE TABLE IF NOT EXISTS Devices (id INTEGER PRIMARY KEY ASC, variantname TEXT,
  deviceset INTEGER NOT NULL REFERENCES DeviceSets(id) ON UPDATE CASCADE ON DELETE CASCADE,
  package INTEGER REFERENCES Packages(id) ON UPDATE CASCADE ON DELETE CASCADE,
  currenttechnology INTEGER DEFAULT NULL,
  FOREIGN KEY (currenttechnology) REFERENCES Technologies(id) ON UPDATE CASCADE ON DELETE SET NULL);
CREATE INDEX IF NOT EXISTS idx_devices_deviceset ON Devices(deviceset);
CREATE UNIQUE INDEX IF NOT EXISTS idx_devices_key ON Devices(variantname, deviceset);
CREATE TABLE IF NOT EXISTS Packages (id INTEGER PRIMARY KEY ASC, name TEXT, description TEXT,
  urn TEXT, locallymodified INTEGER DEFAULT 0, haspads INTEGER DEFAULT 0,
  hasSmds INTEGER DEFAULT 0, placeholder INTEGER DEFAULT -1, library INTEGER NOT NULL,
  FOREIGN KEY (library) REFERENCES Libraries(id) ON UPDATE CASCADE ON DELETE CASCADE);
CREATE UNIQUE INDEX IF NOT EXISTS idx_packages_key ON Packages(name, library);
CREATE TABLE IF NOT EXISTS Symbols (id INTEGER PRIMARY KEY ASC, name TEXT, description TEXT,
  urn TEXT, locallymodified INTEGER DEFAULT 0,
  library INTEGER NOT NULL REFERENCES Libraries(id) ON UPDATE CASCADE ON DELETE CASCADE);
CREATE UNIQUE INDEX IF NOT EXISTS idx_symbols_key ON Symbols(name, library);
CREATE TABLE IF NOT EXISTS Packages3d (id INTEGER PRIMARY KEY ASC, name TEXT, description TEXT,
  urn TEXT, wipurn TEXT, pactype TEXT, locallymodified INTEGER DEFAULT 0,
  haspackagereferences INTEGER DEFAULT 0, library INTEGER NOT NULL,
  FOREIGN KEY (library) REFERENCES Libraries(id) ON UPDATE CASCADE ON DELETE CASCADE);
CREATE UNIQUE INDEX IF NOT EXISTS idx_packages3d_key ON Packages3d(urn, wipurn, library);
CREATE TABLE IF NOT EXISTS PackagesInstances (packageid INTEGER NOT NULL, package3did INTEGER NOT NULL,
  FOREIGN KEY (packageid) REFERENCES Packages(id) ON DELETE CASCADE ON UPDATE CASCADE,
  FOREIGN KEY (package3did) REFERENCES Packages3d(id) ON DELETE CASCADE ON UPDATE CASCADE);
CREATE INDEX IF NOT EXISTS idx_pckinstances_packageid ON PackagesInstances(packageid);
CREATE INDEX IF NOT EXISTS idx_pckinstances_p3did ON PackagesInstances(package3did);
CREATE TABLE IF NOT EXISTS DevicePackages (deviceid INTEGER PRIMARY KEY, package3did INTEGER NOT NULL,
  FOREIGN KEY (deviceid) REFERENCES Devices(id) ON DELETE CASCADE ON UPDATE CASCADE,
  FOREIGN KEY (package3did) REFERENCES Packages3d(id) ON DELETE CASCADE ON UPDATE CASCADE);
CREATE INDEX IF NOT EXISTS idx_devpackage_p3did ON DevicePackages(package3did);
CREATE TABLE IF NOT EXISTS Technologies (id INTEGER PRIMARY KEY ASC, technology TEXT, fullname TEXT,
  device INTEGER NOT NULL REFERENCES Devices(id) ON UPDATE CASCADE ON DELETE CASCADE);
CREATE UNIQUE INDEX IF NOT EXISTS idx_technologies ON Technologies(device, technology);
CREATE TABLE IF NOT EXISTS DeviceAttributes (id INTEGER PRIMARY KEY ASC,
  technology INTEGER NOT NULL REFERENCES Technologies(id) ON DELETE CASCADE ON UPDATE CASCADE,
  name TEXT, value TEXT);
CREATE UNIQUE INDEX IF NOT EXISTS idx_deviceattributes ON DeviceAttributes(technology, name);
CREATE TABLE IF NOT EXISTS UserConfig (id INTEGER PRIMARY KEY ASC, key TEXT, value TEXT);
CREATE UNIQUE INDEX IF NOT EXISTS idx_userconfig ON UserConfig(key);
CREATE INDEX IF NOT EXISTS idx_devices_package ON Devices (package);
CREATE INDEX IF NOT EXISTS idx_symbols_libraries ON Symbols (library);
CREATE INDEX IF NOT EXISTS idx_packages3d_libraries ON Packages3d (library);
CREATE INDEX IF NOT EXISTS idx_devicesets_libraries ON DeviceSets (library);
CREATE INDEX IF NOT EXISTS idx_packages_libraries ON Packages (library);
";

/// Failure to write the index.
#[derive(Debug)]
pub enum IndexError {
    /// The database failed.
    Sql(rusqlite::Error),
    /// A library file could not be read.
    File(PathBuf, String),
}

impl std::fmt::Display for IndexError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Sql(e) => write!(f, "{e}"),
            Self::File(p, e) => write!(f, "{}: {e}", p.display()),
        }
    }
}

impl std::error::Error for IndexError {}

impl From<rusqlite::Error> for IndexError {
    fn from(e: rusqlite::Error) -> Self {
        Self::Sql(e)
    }
}

/// The full device name: the technology replaces `*` in the device-set name
/// (or is appended), then the device (package variant) replaces `?` (or is
/// appended).
pub fn full_device_name(deviceset: &str, device: &str, technology: &str) -> String {
    let with_tech = if deviceset.contains('*') {
        deviceset.replace('*', technology)
    } else {
        format!("{deviceset}{technology}")
    };
    if with_tech.contains('?') {
        with_tech.replace('?', device)
    } else {
        format!("{with_tech}{device}")
    }
}

/// The library index file.
#[derive(Debug)]
pub struct LibraryIndex {
    path: PathBuf,
}

fn description_text(e: &Element) -> String {
    e.child("description").map(|d| d.text()).unwrap_or_default()
}

fn yes(e: &Element, name: &str) -> i64 {
    i64::from(e.attr(name) == Some("yes"))
}

/// The location string of a local library: its path with `/` separators.
pub fn local_location(path: &Path) -> String {
    path.to_string_lossy().replace('\\', "/")
}

impl LibraryIndex {
    /// Opens (creating when absent) the index at `path`.
    pub fn open(path: &Path) -> Result<Self, IndexError> {
        let c = Connection::open(path)?;
        c.execute_batch(SCHEMA)?;
        let have: Option<i64> = c
            .query_row("SELECT schemaversion FROM Info", [], |r| r.get(0))
            .optional()?;
        if have != Some(SCHEMA_VERSION) {
            c.execute("DELETE FROM Info", [])?;
            c.execute(
                "INSERT INTO Info (schemaversion, date) VALUES (?1, strftime('%Y-%m-%d %H:%M:%S'))",
                [SCHEMA_VERSION],
            )?;
        }
        Ok(Self {
            path: path.to_path_buf(),
        })
    }

    /// The database file.
    pub fn path(&self) -> &Path {
        &self.path
    }

    /// Indexes a local library file (replacing what was indexed for the same
    /// path) and returns its library id. `active` is whether the library is in
    /// use.
    pub fn add_local_library(&self, file: &Path, active: bool) -> Result<i64, IndexError> {
        let lbr =
            EagleFile::load(file).map_err(|e| IndexError::File(file.into(), e.to_string()))?;
        let lib = lbr
            .library()
            .ok_or_else(|| IndexError::File(file.into(), "not a library".into()))?;
        let mut c = Connection::open(&self.path)?;
        c.execute_batch("PRAGMA foreign_keys = ON;")?;
        let tx = c.transaction()?;
        let location = local_location(file);
        let name = file
            .file_stem()
            .map(|s| s.to_string_lossy().into_owned())
            .unwrap_or_default();
        let existing: Option<i64> = tx
            .query_row(
                "SELECT id FROM Libraries WHERE libtype = 'ltLocalPath' AND path = ?1",
                [&location],
                |r| r.get(0),
            )
            .optional()?;
        let lib_id = match existing {
            Some(id) => {
                tx.execute("DELETE FROM DeviceSets WHERE library = ?1", [id])?;
                tx.execute("DELETE FROM Packages WHERE library = ?1", [id])?;
                tx.execute("DELETE FROM Packages3d WHERE library = ?1", [id])?;
                tx.execute("DELETE FROM Symbols WHERE library = ?1", [id])?;
                tx.execute(
                    "UPDATE Libraries SET name = ?1, isused = ?2 WHERE id = ?3",
                    params![name, i64::from(active), id],
                )?;
                id
            }
            None => {
                tx.execute(
                    "INSERT INTO Libraries (name, isused, libtype, path, isexample) VALUES (?1, ?2, 'ltLocalPath', ?3, 0)",
                    params![name, i64::from(active), location],
                )?;
                tx.last_insert_rowid()
            }
        };
        index_library_content(&tx, lib_id, lib)?;
        tx.commit()?;
        Ok(lib_id)
    }

    /// Removes a local library from the index.
    pub fn remove_local_library(&self, file: &Path) -> Result<(), IndexError> {
        let c = Connection::open(&self.path)?;
        c.execute_batch("PRAGMA foreign_keys = ON;")?;
        c.execute(
            "DELETE FROM Libraries WHERE libtype = 'ltLocalPath' AND path = ?1",
            [local_location(file)],
        )?;
        Ok(())
    }

    /// Marks a library as in use or not.
    pub fn set_active(&self, library_id: i64, active: bool) -> Result<(), IndexError> {
        let c = Connection::open(&self.path)?;
        c.execute(
            "UPDATE Libraries SET isused = ?1 WHERE id = ?2",
            params![i64::from(active), library_id],
        )?;
        Ok(())
    }
}

fn index_library_content(
    tx: &rusqlite::Transaction<'_>,
    lib_id: i64,
    lib: &Element,
) -> Result<(), IndexError> {
    // 3D packages first: packages and devices refer to them by URN.
    let mut p3d_by_urn: Vec<(String, i64)> = Vec::new();
    if let Some(list) = lib.child("packages3d") {
        for p in list.children_named("package3d") {
            let urn = p.attr("urn").unwrap_or("").to_string();
            tx.execute(
                "INSERT OR IGNORE INTO Packages3d (name, description, urn, wipurn, pactype, locallymodified, library) VALUES (?1, ?2, ?3, ?4, ?5, ?6, ?7)",
                params![
                    p.attr("name").unwrap_or(""),
                    description_text(p),
                    urn,
                    "",
                    p.attr("type").unwrap_or(""),
                    yes(p, "locally_modified"),
                    lib_id
                ],
            )?;
            let id: i64 = tx.query_row(
                "SELECT id FROM Packages3d WHERE urn = ?1 AND library = ?2",
                params![urn, lib_id],
                |r| r.get(0),
            )?;
            p3d_by_urn.push((urn, id));
        }
    }
    let p3d = |urn: &str| p3d_by_urn.iter().find(|(u, _)| u == urn).map(|(_, id)| *id);
    if let Some(list) = lib.child("symbols") {
        for s in list.children_named("symbol") {
            tx.execute(
                "INSERT OR IGNORE INTO Symbols (name, description, urn, locallymodified, library) VALUES (?1, ?2, ?3, ?4, ?5)",
                params![
                    s.attr("name").unwrap_or(""),
                    description_text(s),
                    s.attr("urn").unwrap_or(""),
                    yes(s, "locally_modified"),
                    lib_id
                ],
            )?;
        }
    }
    let mut packages: Vec<(String, i64)> = Vec::new();
    if let Some(list) = lib.child("packages") {
        for p in list.children_named("package") {
            let name = p.attr("name").unwrap_or("").to_string();
            let has_pads = i64::from(p.children_named("pad").next().is_some());
            let has_smds = i64::from(p.children_named("smd").next().is_some());
            let placeholder: i64 = match p.attr("use_placeholder") {
                Some("yes") => 1,
                Some(_) => 0,
                None => -1,
            };
            tx.execute(
                "INSERT OR IGNORE INTO Packages (name, description, urn, locallymodified, haspads, hasSmds, placeholder, library) VALUES (?1, ?2, ?3, ?4, ?5, ?6, ?7, ?8)",
                params![
                    name,
                    description_text(p),
                    p.attr("urn").unwrap_or(""),
                    yes(p, "locally_modified"),
                    has_pads,
                    has_smds,
                    placeholder,
                    lib_id
                ],
            )?;
            let id: i64 = tx.query_row(
                "SELECT id FROM Packages WHERE name = ?1 AND library = ?2",
                params![name, lib_id],
                |r| r.get(0),
            )?;
            if let Some(insts) = p.child("package3dinstances") {
                for i in insts.children_named("package3dinstance") {
                    if let Some(p3) = p3d(i.attr("package3d_urn").unwrap_or("")) {
                        tx.execute(
                            "INSERT INTO PackagesInstances (packageid, package3did) VALUES (?1, ?2)",
                            params![id, p3],
                        )?;
                    }
                }
            }
            packages.push((name, id));
        }
    }
    let package_id = |n: &str| packages.iter().find(|(p, _)| p == n).map(|(_, id)| *id);
    if let Some(list) = lib.child("devicesets") {
        for ds in list.children_named("deviceset") {
            let ds_name = ds.attr("name").unwrap_or("").to_string();
            tx.execute(
                "INSERT OR IGNORE INTO DeviceSets (name, description, urn, locallymodified, uservalue, library) VALUES (?1, ?2, ?3, ?4, ?5, ?6)",
                params![
                    ds_name,
                    description_text(ds),
                    ds.attr("urn").unwrap_or(""),
                    yes(ds, "locally_modified"),
                    yes(ds, "uservalue"),
                    lib_id
                ],
            )?;
            let ds_id: i64 = tx.query_row(
                "SELECT id FROM DeviceSets WHERE name = ?1 AND library = ?2",
                params![ds_name, lib_id],
                |r| r.get(0),
            )?;
            let Some(devices) = ds.child("devices") else {
                continue;
            };
            for d in devices.children_named("device") {
                let variant = d.attr("name").unwrap_or("");
                let pkg = d.attr("package").and_then(package_id);
                tx.execute(
                    "INSERT OR IGNORE INTO Devices (variantname, deviceset, package) VALUES (?1, ?2, ?3)",
                    params![variant, ds_id, pkg],
                )?;
                let dev_id: i64 = tx.query_row(
                    "SELECT id FROM Devices WHERE variantname = ?1 AND deviceset = ?2",
                    params![variant, ds_id],
                    |r| r.get(0),
                )?;
                if let Some(insts) = d.child("package3dinstances")
                    && let Some(p3) = insts
                        .children_named("package3dinstance")
                        .find_map(|i| p3d(i.attr("package3d_urn").unwrap_or("")))
                {
                    tx.execute(
                        "INSERT OR REPLACE INTO DevicePackages (deviceid, package3did) VALUES (?1, ?2)",
                        params![dev_id, p3],
                    )?;
                }
                let Some(techs) = d.child("technologies") else {
                    continue;
                };
                for t in techs.children_named("technology") {
                    let tech = t.attr("name").unwrap_or("");
                    tx.execute(
                        "INSERT OR IGNORE INTO Technologies (technology, fullname, device) VALUES (?1, ?2, ?3)",
                        params![tech, full_device_name(&ds_name, variant, tech), dev_id],
                    )?;
                    let tech_id: i64 = tx.query_row(
                        "SELECT id FROM Technologies WHERE device = ?1 AND technology = ?2",
                        params![dev_id, tech],
                        |r| r.get(0),
                    )?;
                    for a in t.children_named("attribute") {
                        tx.execute(
                            "INSERT OR REPLACE INTO DeviceAttributes (technology, name, value) VALUES (?1, ?2, ?3)",
                            params![
                                tech_id,
                                a.attr("name").unwrap_or(""),
                                a.attr("value").unwrap_or("")
                            ],
                        )?;
                    }
                }
            }
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn device_names() {
        assert_eq!(full_device_name("RPI_PICO", "", ""), "RPI_PICO");
        assert_eq!(full_device_name("R", "0603", "HV"), "RHV0603");
        assert_eq!(full_device_name("R?*", "0603", "HV"), "R0603HV");
        assert_eq!(full_device_name("74*00?", "N", "LS"), "74LS00N");
    }
}
