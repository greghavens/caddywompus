//! Stock materials (`StockMaterial`) and the document's stock-material library
//! (`DocumentStockMaterialLibrary`).
//!
//! A stock material is a JSON object: `description` (the name), `category`, `uuid`,
//! `designators`, `physicalMaterials`, optional `hardness` and `hardnessUnit`, and `version`.
//! It is written with four-space indentation and the keys in that order; keys this crate does
//! not model are kept and written after the known ones.
//!
//! Hardness is optional: NaN means unset. A unit can only be set while a hardness value is set,
//! and cleared only while none is. A material read with a hardness but no unit (legacy unitless
//! hardness) can be read but not saved through an import or update.

use serde_json::{Map, Value as Json};

use crate::error::{CamError, CamResult};

/// A stock material.
#[derive(Clone, Debug, PartialEq)]
pub struct StockMaterial {
    /// `name` (`description` in the file).
    pub name: String,
    /// `category`.
    pub category: String,
    /// Stable id.
    pub uuid: String,
    /// Alternative names and standard group codes.
    pub designators: Vec<String>,
    /// Design physical-material ids that map to this stock material.
    pub physical_materials: Vec<String>,
    hardness: Option<f64>,
    hardness_unit: String,
    /// `version`.
    pub version: f64,
    /// Keys not modelled, in file order.
    pub extra: Vec<(String, Json)>,
}

const KNOWN: [&str; 8] = [
    "description",
    "category",
    "uuid",
    "designators",
    "physicalMaterials",
    "hardness",
    "hardnessUnit",
    "version",
];

impl StockMaterial {
    /// A new material with a fresh id and no hardness.
    #[must_use]
    pub fn new(name: &str, category: &str) -> Self {
        StockMaterial {
            name: name.to_string(),
            category: category.to_string(),
            uuid: uuid::Uuid::new_v4().to_string(),
            designators: Vec::new(),
            physical_materials: Vec::new(),
            hardness: None,
            hardness_unit: String::new(),
            version: 1.0,
            extra: Vec::new(),
        }
    }

    /// `createFromJson`: a material object, or the first of an array of them.
    ///
    /// # Errors
    /// Code 3 when the text is not JSON or holds no material.
    pub fn from_json(text: &str) -> CamResult<Self> {
        let v: Json = serde_json::from_str(text)
            .map_err(|e| CamError::bad_call(format!("the stock material JSON is invalid: {e}")))?;
        let obj = match &v {
            Json::Object(_) => &v,
            Json::Array(a) => a
                .first()
                .ok_or_else(|| CamError::bad_call("the JSON holds no stock material"))?,
            _ => return Err(CamError::bad_call("the JSON holds no stock material")),
        };
        Self::from_value(obj)
    }

    /// Reads one material object.
    ///
    /// # Errors
    /// Code 3 when the value is not an object with a name.
    pub fn from_value(v: &Json) -> CamResult<Self> {
        let o = v
            .as_object()
            .ok_or_else(|| CamError::bad_call("a stock material must be a JSON object"))?;
        let s = |k: &str| {
            o.get(k)
                .and_then(Json::as_str)
                .unwrap_or_default()
                .to_string()
        };
        let list = |k: &str| -> Vec<String> {
            o.get(k)
                .and_then(Json::as_array)
                .map(|a| {
                    a.iter()
                        .filter_map(|x| x.as_str().map(str::to_string))
                        .collect()
                })
                .unwrap_or_default()
        };
        if o.get("description").and_then(Json::as_str).is_none() {
            return Err(CamError::bad_call("a stock material needs a description"));
        }
        let hardness = o
            .get("hardness")
            .and_then(Json::as_f64)
            .filter(|h| !h.is_nan());
        Ok(StockMaterial {
            name: s("description"),
            category: s("category"),
            uuid: s("uuid"),
            designators: list("designators"),
            physical_materials: list("physicalMaterials"),
            hardness,
            hardness_unit: s("hardnessUnit"),
            version: o.get("version").and_then(Json::as_f64).unwrap_or(1.0),
            extra: o
                .iter()
                .filter(|(k, _)| !KNOWN.contains(&k.as_str()))
                .map(|(k, v)| (k.clone(), v.clone()))
                .collect(),
        })
    }

    /// The material as a JSON value, keys in file order.
    #[must_use]
    pub fn to_value(&self) -> Json {
        let mut m = Map::new();
        m.insert("description".into(), Json::from(self.name.clone()));
        m.insert("category".into(), Json::from(self.category.clone()));
        m.insert("uuid".into(), Json::from(self.uuid.clone()));
        m.insert("designators".into(), Json::from(self.designators.clone()));
        m.insert(
            "physicalMaterials".into(),
            Json::from(self.physical_materials.clone()),
        );
        if let Some(h) = self.hardness {
            m.insert("hardness".into(), json_number(h));
        }
        if !self.hardness_unit.is_empty() {
            m.insert(
                "hardnessUnit".into(),
                Json::from(self.hardness_unit.clone()),
            );
        }
        m.insert("version".into(), json_number(self.version));
        for (k, v) in &self.extra {
            m.insert(k.clone(), v.clone());
        }
        Json::Object(m)
    }

    /// `toJson`: four-space indented JSON.
    #[must_use]
    pub fn to_json(&self) -> String {
        pretty4(&self.to_value())
    }

    /// `hardness`: NaN when unset.
    #[must_use]
    pub fn hardness(&self) -> f64 {
        self.hardness.unwrap_or(f64::NAN)
    }

    /// Sets the hardness; NaN clears it. The unit is kept.
    pub fn set_hardness(&mut self, value: f64) {
        self.hardness = if value.is_nan() { None } else { Some(value) };
    }

    /// `hardnessUnit`: empty when none is set.
    #[must_use]
    pub fn hardness_unit(&self) -> &str {
        &self.hardness_unit
    }

    /// Sets the hardness unit (`HRC`, `HRA`, `HB` or a custom name).
    ///
    /// # Errors
    /// Code 3 when clearing the unit while a hardness is set, or setting one while none is.
    pub fn set_hardness_unit(&mut self, unit: &str) -> CamResult<()> {
        if unit.is_empty() {
            if self.hardness.is_some() {
                return Err(CamError::bad_call(
                    "the hardness unit cannot be cleared while a hardness is set",
                ));
            }
        } else if self.hardness.is_none() {
            return Err(CamError::bad_call(
                "a hardness unit needs a hardness value first",
            ));
        }
        self.hardness_unit = unit.to_string();
        Ok(())
    }

    /// The check an import or update makes before writing: hardness and unit are both set
    /// or both unset.
    ///
    /// # Errors
    /// Code 3 otherwise (legacy unitless hardness cannot be saved).
    pub fn check_saveable(&self) -> CamResult<()> {
        if self.hardness.is_some() != !self.hardness_unit.is_empty() {
            return Err(CamError::bad_call(
                "hardness and hardness unit must be set together or both unset; unitless hardness cannot be saved",
            ));
        }
        Ok(())
    }
}

/// A number as JSON keeping a decimal point for whole values (`1.0`).
pub(crate) fn json_number(v: f64) -> Json {
    serde_json::Number::from_f64(v).map_or(Json::Null, Json::Number)
}

/// JSON with four-space indentation, whole floats written with `.0`.
#[must_use]
pub fn pretty4(v: &Json) -> String {
    let mut out = String::new();
    write_value(v, 0, &mut out);
    out
}

fn write_value(v: &Json, level: usize, out: &mut String) {
    let pad = |n: usize| "    ".repeat(n);
    match v {
        Json::Object(m) if !m.is_empty() => {
            out.push_str("{\n");
            let n = m.len();
            for (i, (k, x)) in m.iter().enumerate() {
                out.push_str(&pad(level + 1));
                out.push_str(&Json::from(k.as_str()).to_string());
                out.push_str(": ");
                write_value(x, level + 1, out);
                if i + 1 < n {
                    out.push(',');
                }
                out.push('\n');
            }
            out.push_str(&pad(level));
            out.push('}');
        }
        Json::Array(a) if !a.is_empty() => {
            out.push_str("[\n");
            let n = a.len();
            for (i, x) in a.iter().enumerate() {
                out.push_str(&pad(level + 1));
                write_value(x, level + 1, out);
                if i + 1 < n {
                    out.push(',');
                }
                out.push('\n');
            }
            out.push_str(&pad(level));
            out.push(']');
        }
        Json::Object(_) => out.push_str("{}"),
        Json::Array(_) => out.push_str("[]"),
        Json::Number(n) => {
            if n.is_f64() {
                let f = n.as_f64().unwrap_or_default();
                if f.fract() == 0.0 && f.abs() < 1e15 {
                    out.push_str(&format!("{f:.1}"));
                } else {
                    out.push_str(&n.to_string());
                }
            } else {
                out.push_str(&n.to_string());
            }
        }
        other => out.push_str(&other.to_string()),
    }
}

/// The stock materials a CAM document uses (`DocumentStockMaterialLibrary`), keyed by uuid,
/// and which setup uses which.
#[derive(Clone, Debug, Default)]
pub struct DocumentStockMaterialLibrary {
    materials: Vec<StockMaterial>,
    uses: Vec<(u64, String)>,
}

impl DocumentStockMaterialLibrary {
    /// `count`.
    #[must_use]
    pub fn count(&self) -> usize {
        self.materials.len()
    }

    /// `item`.
    #[must_use]
    pub fn item(&self, index: usize) -> Option<&StockMaterial> {
        self.materials.get(index)
    }

    /// Assigns a material to a setup: the material joins the document library (an existing
    /// entry with the same uuid is kept) and the setup's previous assignment is replaced.
    pub fn assign(&mut self, setup: u64, material: StockMaterial) {
        if !self.materials.iter().any(|m| m.uuid == material.uuid) {
            self.materials.push(material.clone());
        }
        self.uses.retain(|(s, _)| *s != setup);
        self.uses.push((setup, material.uuid));
        let used: Vec<String> = self.uses.iter().map(|(_, u)| u.clone()).collect();
        self.materials.retain(|m| used.contains(&m.uuid));
    }

    /// The material of a setup.
    #[must_use]
    pub fn material_of(&self, setup: u64) -> Option<&StockMaterial> {
        let uuid = &self.uses.iter().find(|(s, _)| *s == setup)?.1;
        self.materials.iter().find(|m| &m.uuid == uuid)
    }

    /// Drops a setup's assignment (the setup was deleted); unused materials leave the library.
    pub fn remove_setup(&mut self, setup: u64) {
        self.uses.retain(|(s, _)| *s != setup);
        let used: Vec<String> = self.uses.iter().map(|(_, u)| u.clone()).collect();
        self.materials.retain(|m| used.contains(&m.uuid));
    }

    /// `setupsByStockMaterial`, in assignment order.
    ///
    /// # Errors
    /// Code 3 when the material is not in the document.
    pub fn setups_by_stock_material(&self, material: &StockMaterial) -> CamResult<Vec<u64>> {
        if !self.materials.iter().any(|m| m.uuid == material.uuid) {
            return Err(CamError::bad_call(
                "the stock material is not in the document",
            ));
        }
        Ok(self
            .uses
            .iter()
            .filter(|(_, u)| *u == material.uuid)
            .map(|(s, _)| *s)
            .collect())
    }

    /// `update`: replaces the document copy (same uuid), which every setup using it sees.
    ///
    /// # Errors
    /// Code 3 when the material is not in the document.
    pub fn update(&mut self, material: &StockMaterial) -> CamResult<bool> {
        let slot = self
            .materials
            .iter_mut()
            .find(|m| m.uuid == material.uuid)
            .ok_or_else(|| CamError::bad_call("the stock material is not in the document"))?;
        *slot = material.clone();
        Ok(true)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const ALLOY: &str = "{\n    \"description\": \"Alloy Steel\",\n    \"category\": \"Metal\",\n    \"uuid\": \"82e497e1-7dd9-4357-8ece-a382d25c5c9d\",\n    \"designators\": [],\n    \"physicalMaterials\": [\n        \"PrismMaterial-230\"\n    ],\n    \"version\": 1.0\n}";

    #[test]
    fn json_round_trip_matches_reference_layout() {
        let m = StockMaterial::from_json(ALLOY).unwrap();
        assert!(m.hardness().is_nan());
        assert_eq!(m.hardness_unit(), "");
        assert_eq!(m.to_json(), ALLOY);
    }

    #[test]
    fn hardness_rules() {
        let mut m = StockMaterial::from_json(ALLOY).unwrap();
        assert!(m.set_hardness_unit("HRC").is_err());
        m.set_hardness(45.0);
        assert!(m.check_saveable().is_err());
        m.set_hardness_unit("HRC").unwrap();
        assert!(m.set_hardness_unit("").is_err());
        m.check_saveable().unwrap();
        m.set_hardness(f64::NAN);
        assert_eq!(m.hardness_unit(), "HRC");
        m.set_hardness_unit("").unwrap();
    }

    #[test]
    fn document_library_tracks_setups() {
        let mut lib = DocumentStockMaterialLibrary::default();
        let m = StockMaterial::from_json(ALLOY).unwrap();
        lib.assign(1, m.clone());
        lib.assign(2, m.clone());
        assert_eq!(lib.count(), 1);
        assert_eq!(lib.setups_by_stock_material(&m).unwrap(), vec![1, 2]);
        let mut n = m.clone();
        n.name = "Changed".into();
        lib.update(&n).unwrap();
        assert_eq!(lib.material_of(2).unwrap().name, "Changed");
        lib.remove_setup(1);
        lib.remove_setup(2);
        assert_eq!(lib.count(), 0);
        assert!(lib.setups_by_stock_material(&m).is_err());
    }
}
