//! The default material catalogue: the physical materials and appearances the application
//! starts with, stored in our own `.matlib` catalogue layout and embedded in the crate.
//!
//! A catalogue is a material-library container ([`MatLib`]) holding these members:
//!
//! - `catalog.json`: `{"format":"cw-material-catalog","version":1,"libraries":[…]}`, the
//!   library names in load order;
//! - `libraries/<name>.json`: one library: `{"name":…,"assets":[…],"binaries":[…]}`. Each
//!   asset is `{"class":…,"name":…,"properties":[…]}` and each property
//!   `{"id":…,"type":…,"value":…}` plus `"unit":…` when the property carries one. Values are
//!   the stored text, byte for byte, and assets and properties keep their stored order.
//!   `binaries` lists the names of the texture entries the library refers to;
//! - `names/physical.json` and `names/visual.json`: the display-name to material-id tables,
//!   `[[name, id], …]` in stored order;
//! - `history.json`: `{"current":…,"legacy":[[id, tag], …]}`, the library version history
//!   the migrator walks.
//!
//! [`convert_spd`], [`Catalog::write`] and [`Catalog::read`] build, store and load a
//! catalogue; [`default_catalog`] loads the embedded one.

use crate::document;
use crate::error::{MaterialsError, Result};
use crate::matlib::{MatLib, Member};
use crate::model::{Asset, Library, Property, Unit, ValueType};
use crate::physical::json::{self, Json};
use crate::spd;
use crate::xmlcars::{MaterialLibraryHistory, NameIdMap};

/// The `format` value of `catalog.json`.
pub const FORMAT: &str = "cw-material-catalog";

/// The catalogue layout version this build writes and reads.
pub const VERSION: i64 = 1;

/// The catalogue members' names.
pub mod members {
    /// The catalogue header.
    pub const CATALOG: &str = "catalog.json";
    /// The folder of the library members.
    pub const LIBRARIES: &str = "libraries/";
    /// The physical-material name table.
    pub const PHYSICAL_NAMES: &str = "names/physical.json";
    /// The appearance name table.
    pub const VISUAL_NAMES: &str = "names/visual.json";
    /// The library version history.
    pub const HISTORY: &str = "history.json";
}

/// The embedded default catalogue.
pub const DEFAULT_CATALOG: &[u8] = include_bytes!("../data/default.matlib");

/// One library of a catalogue.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct CatalogLibrary {
    /// The library name that cross-library links use (`<name>#<asset>`).
    pub name: String,
    /// The assets, in stored order.
    pub library: Library,
    /// The names of the texture entries the library refers to, in stored order.
    pub binaries: Vec<String>,
}

/// A whole catalogue.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Catalog {
    /// Libraries in load order.
    pub libraries: Vec<CatalogLibrary>,
    /// Physical-material display name to material id.
    pub physical_names: NameIdMap,
    /// Appearance display name to material id.
    pub visual_names: NameIdMap,
    /// The library version history.
    pub history: MaterialLibraryHistory,
}

fn err(msg: &str) -> MaterialsError {
    MaterialsError::MatLib(format!("catalogue: {msg}"))
}

/// Convert one SPD library file into a catalogue library named `name`: the asset section of
/// its index segment and the entry names of its binaries segment.
pub fn convert_spd(name: &str, data: &[u8]) -> Result<CatalogLibrary> {
    let file = spd::read(data).map_err(|e| err(&format!("{name}: {e}")))?;
    let segment = |wanted: &str| {
        file.segments
            .iter()
            .find(|s| s.name == wanted)
            .ok_or_else(|| err(&format!("{name}: no {wanted} segment")))
    };
    let index = document::parse(&segment("__spd_index__.xml")?.payload)
        .map_err(|e| err(&format!("{name}: {e}")))?;
    let (library, _diagnostics) = index.to_library();
    let binaries_doc = document::parse(&segment("__spd_binaries__.xml")?.payload)
        .map_err(|e| err(&format!("{name}: {e}")))?;
    let binaries = binaries_doc
        .spd
        .iter()
        .filter(|e| e.name == "binary")
        .map(|entry| entry.attr("name").unwrap_or_default().to_string())
        .collect();
    Ok(CatalogLibrary {
        name: name.to_string(),
        library,
        binaries,
    })
}

fn push_key(out: &mut String, key: &str) {
    json::push_string(out, key);
    out.push(':');
}

fn push_list<T>(out: &mut String, items: &[T], mut f: impl FnMut(&mut String, &T)) {
    out.push('[');
    for (i, item) in items.iter().enumerate() {
        if i > 0 {
            out.push(',');
        }
        f(out, item);
    }
    out.push(']');
}

fn library_json(lib: &CatalogLibrary) -> String {
    let mut out = String::from("{");
    push_key(&mut out, "name");
    json::push_string(&mut out, &lib.name);
    out.push(',');
    push_key(&mut out, "assets");
    push_list(&mut out, lib.library.assets(), |o, a| {
        o.push('{');
        push_key(o, "class");
        json::push_string(o, &a.class);
        o.push(',');
        push_key(o, "name");
        json::push_string(o, &a.name);
        o.push(',');
        push_key(o, "properties");
        push_list(o, &a.properties, |o, p| {
            o.push('{');
            push_key(o, "id");
            json::push_string(o, &p.id);
            o.push(',');
            push_key(o, "type");
            json::push_string(o, &p.value_type.token());
            if let Some(unit) = &p.unit_token {
                o.push(',');
                push_key(o, "unit");
                json::push_string(o, unit);
            }
            o.push(',');
            push_key(o, "value");
            json::push_string(o, &p.value);
            o.push('}');
        });
        o.push('}');
    });
    out.push(',');
    push_key(&mut out, "binaries");
    push_list(&mut out, &lib.binaries, |o, b| json::push_string(o, b));
    out.push('}');
    out
}

fn pairs_json(pairs: &[(String, String)]) -> String {
    let mut out = String::new();
    push_list(&mut out, pairs, |o, (a, b)| {
        o.push('[');
        json::push_string(o, a);
        o.push(',');
        json::push_string(o, b);
        o.push(']');
    });
    out
}

fn str_of<'a>(j: &'a Json, key: &str) -> Result<&'a str> {
    j.get(key)
        .and_then(Json::as_str)
        .ok_or_else(|| err(&format!("{key} is missing or not text")))
}

fn arr_of<'a>(j: &'a Json, key: &str) -> Result<&'a [Json]> {
    match j.get(key) {
        Some(Json::Arr(items)) => Ok(items),
        _ => Err(err(&format!("{key} is missing or not a list"))),
    }
}

fn read_pairs(j: &Json) -> Result<Vec<(String, String)>> {
    let Json::Arr(items) = j else {
        return Err(err("a name table is not a list"));
    };
    items
        .iter()
        .map(|item| match item {
            Json::Arr(pair) if pair.len() == 2 => match (&pair[0], &pair[1]) {
                (Json::Str(a), Json::Str(b)) => Ok((a.clone(), b.clone())),
                _ => Err(err("a name table pair is not text")),
            },
            _ => Err(err("a name table entry is not a pair")),
        })
        .collect()
}

fn read_library(j: &Json) -> Result<CatalogLibrary> {
    let mut library = Library::new();
    for a in arr_of(j, "assets")? {
        let mut asset = Asset::new(str_of(a, "class")?, str_of(a, "name")?);
        for p in arr_of(a, "properties")? {
            let unit_token = p.get("unit").and_then(Json::as_str).map(str::to_string);
            asset.push(Property {
                id: str_of(p, "id")?.to_string(),
                value_type: ValueType::from_token(str_of(p, "type")?),
                unit: unit_token.as_deref().and_then(Unit::from_token),
                unit_token,
                value: str_of(p, "value")?.to_string(),
            });
        }
        library.push(asset);
    }
    let binaries = arr_of(j, "binaries")?
        .iter()
        .map(|b| {
            b.as_str()
                .map(str::to_string)
                .ok_or_else(|| err("a binary name is not text"))
        })
        .collect::<Result<_>>()?;
    Ok(CatalogLibrary {
        name: str_of(j, "name")?.to_string(),
        library,
        binaries,
    })
}

fn parse_member(container: &MatLib, name: &str) -> Result<Json> {
    let data = container
        .member(name)
        .ok_or_else(|| err(&format!("no {name} member")))?;
    let text = std::str::from_utf8(data).map_err(|_| err(&format!("{name} is not UTF-8")))?;
    json::parse(text)
}

impl Catalog {
    /// Store the catalogue as a `.matlib` container.
    pub fn write(&self) -> Result<Vec<u8>> {
        let mut header = String::from("{");
        push_key(&mut header, "format");
        json::push_string(&mut header, FORMAT);
        header.push(',');
        push_key(&mut header, "version");
        header.push_str(&VERSION.to_string());
        header.push(',');
        push_key(&mut header, "libraries");
        push_list(&mut header, &self.libraries, |o, l| {
            json::push_string(o, &l.name);
        });
        header.push('}');
        let mut out = vec![Member {
            name: members::CATALOG.to_string(),
            data: header.into_bytes(),
        }];
        for lib in &self.libraries {
            out.push(Member {
                name: format!("{}{}.json", members::LIBRARIES, lib.name),
                data: library_json(lib).into_bytes(),
            });
        }
        let physical: Vec<_> = self.physical_names.iter().cloned().collect();
        let visual: Vec<_> = self.visual_names.iter().cloned().collect();
        out.push(Member {
            name: members::PHYSICAL_NAMES.to_string(),
            data: pairs_json(&physical).into_bytes(),
        });
        out.push(Member {
            name: members::VISUAL_NAMES.to_string(),
            data: pairs_json(&visual).into_bytes(),
        });
        let mut history = String::from("{");
        push_key(&mut history, "current");
        json::push_string(&mut history, &self.history.current);
        history.push(',');
        push_key(&mut history, "legacy");
        history.push_str(&pairs_json(&self.history.legacy));
        history.push('}');
        out.push(Member {
            name: members::HISTORY.to_string(),
            data: history.into_bytes(),
        });
        MatLib { members: out }.write()
    }

    /// Load a catalogue from a `.matlib` container.
    ///
    /// # Errors
    /// A container that is not a catalogue, of another layout version, or with a missing or
    /// malformed member.
    pub fn read(data: &[u8]) -> Result<Self> {
        let container = MatLib::parse(data)?;
        let header = parse_member(&container, members::CATALOG)?;
        if str_of(&header, "format")? != FORMAT {
            return Err(err("not a material catalogue"));
        }
        match header.get("version") {
            Some(Json::Int(v)) if *v == VERSION => {}
            Some(Json::UInt(v)) if i64::try_from(*v) == Ok(VERSION) => {}
            _ => return Err(err("unsupported catalogue version")),
        }
        let mut libraries = Vec::new();
        for name in arr_of(&header, "libraries")? {
            let name = name
                .as_str()
                .ok_or_else(|| err("a library name is not text"))?;
            let member = format!("{}{name}.json", members::LIBRARIES);
            libraries.push(read_library(&parse_member(&container, &member)?)?);
        }
        let physical_names = NameIdMap::from_entries(read_pairs(&parse_member(
            &container,
            members::PHYSICAL_NAMES,
        )?)?);
        let visual_names = NameIdMap::from_entries(read_pairs(&parse_member(
            &container,
            members::VISUAL_NAMES,
        )?)?);
        let history_json = parse_member(&container, members::HISTORY)?;
        let legacy = read_pairs(
            history_json
                .get("legacy")
                .ok_or_else(|| err("legacy is missing"))?,
        )?;
        Ok(Self {
            libraries,
            physical_names,
            visual_names,
            history: MaterialLibraryHistory {
                current: str_of(&history_json, "current")?.to_string(),
                legacy,
            },
        })
    }

    /// Replace text everywhere in the catalogue: every asset name, property value and texture
    /// entry name, and both sides of the name tables. `pairs` are `(old, new)` substrings,
    /// applied in order.
    pub fn replace_text(&mut self, pairs: &[(String, String)]) {
        let fix = |text: &mut String| {
            for (old, new) in pairs {
                if !old.is_empty() && text.contains(old.as_str()) {
                    *text = text.replace(old.as_str(), new);
                }
            }
        };
        for lib in &mut self.libraries {
            let mut rebuilt = Library::new();
            for asset in lib.library.assets() {
                let mut asset = asset.clone();
                fix(&mut asset.name);
                for p in &mut asset.properties {
                    fix(&mut p.value);
                }
                rebuilt.push(asset);
            }
            lib.library = rebuilt;
            for b in &mut lib.binaries {
                fix(b);
            }
        }
        for map in [&mut self.physical_names, &mut self.visual_names] {
            let entries: Vec<(String, String)> = map
                .iter()
                .map(|(n, i)| {
                    let (mut n, mut i) = (n.clone(), i.clone());
                    fix(&mut n);
                    fix(&mut i);
                    (n, i)
                })
                .collect();
            *map = NameIdMap::from_entries(entries);
        }
    }

    /// The library with this name.
    #[must_use]
    pub fn library(&self, name: &str) -> Option<&CatalogLibrary> {
        self.libraries.iter().find(|l| l.name == name)
    }

    /// Resolve a link value (`#<asset>` within `from`, or `<library>#<asset>`) to its asset.
    #[must_use]
    pub fn resolve_link(&self, from: &str, property: &Property) -> Option<&Asset> {
        let (library, target) = property.link_target()?;
        let library = if library.is_empty() { from } else { library };
        self.library(library)?.library.get(target)
    }
}

/// The embedded default catalogue.
///
/// # Errors
/// Only if the embedded data is damaged.
pub fn default_catalog() -> Result<Catalog> {
    Catalog::read(DEFAULT_CATALOG)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_embedded_catalogue_loads_and_round_trips() {
        let catalog = default_catalog().unwrap();
        let names: Vec<&str> = catalog.libraries.iter().map(|l| l.name.as_str()).collect();
        assert_eq!(names, ["ProteinLibrary", "PrismLibrary"]);
        assert_eq!(catalog.physical_names.len(), 74);
        assert_eq!(catalog.visual_names.len(), 99);
        assert_eq!(catalog.history.current, "5.0.0");
        assert_eq!(catalog.history.legacy.len(), 44);
        assert_eq!(Catalog::read(&catalog.write().unwrap()).unwrap(), catalog);
    }

    #[test]
    fn every_local_link_resolves() {
        let catalog = default_catalog().unwrap();
        for lib in &catalog.libraries {
            for asset in lib.library.assets() {
                for p in &asset.properties {
                    if let Some(("", target)) = p.link_target() {
                        assert!(
                            catalog.resolve_link(&lib.name, p).is_some(),
                            "{}: {} -> {target}",
                            lib.name,
                            asset.name
                        );
                    }
                }
            }
        }
    }
}
