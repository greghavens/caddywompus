//! Migration of a whole design segment: every record's type parts are brought to their
//! registered versions ([`crate::migrate::migrate_part`]), then the migrations that run once the
//! whole asset has loaded and read other objects are applied ([`ASSET_MIGRATIONS`]).

use std::collections::BTreeMap;

use crate::design::Design;
use crate::error::{F3dError, Result};
use crate::members::{Value, schema};
use crate::migrate::{Field, migrate_part};
use crate::prefix::{Place, Reference};

/// One type part of a migrated record.
#[derive(Clone, Debug, PartialEq)]
pub struct MigratedPart {
    /// The type id.
    pub type_id: String,
    /// The version the part was stored at.
    pub from: u32,
    /// The version the values are laid out at: the registered one.
    pub version: u32,
    /// The members, in wire order.
    pub values: Vec<Value>,
}

/// A migrated record: its type parts, the record's own type first, then the base section's.
#[derive(Clone, Debug, PartialEq)]
pub struct MigratedRecord {
    /// The parts.
    pub parts: Vec<MigratedPart>,
}

impl MigratedRecord {
    /// The part of type `type_id`.
    #[must_use]
    pub fn part(&self, type_id: &str) -> Option<&MigratedPart> {
        self.parts.iter().find(|p| p.type_id == type_id)
    }

    fn part_mut(&mut self, type_id: &str) -> Option<&mut MigratedPart> {
        self.parts.iter_mut().find(|p| p.type_id == type_id)
    }
}

impl MigratedPart {
    /// The value of member `f`.
    #[must_use]
    pub fn get(&self, f: Field) -> Option<&Value> {
        position(&self.type_id, self.version, f).map(|k| &self.values[k])
    }

    fn set(&mut self, f: Field, v: Value) -> Result<()> {
        let k = position(&self.type_id, self.version, f).ok_or_else(|| {
            F3dError::invalid(
                "migration",
                None,
                format!("{}: no member {f:?}", self.type_id),
            )
        })?;
        self.values[k] = v;
        Ok(())
    }
}

fn position(type_id: &str, version: u32, f: Field) -> Option<usize> {
    crate::migrators::position(schema(type_id.as_bytes())?.layout(version)?, f)
}

/// The migrated records of a segment, by object id.
pub type MigratedRecords = BTreeMap<u64, MigratedRecord>;

/// Migrate every record of `design`, in a sub-asset whose manifest records `manifest_revision`.
///
/// # Errors
///
/// As [`Design::decode_record`] and [`migrate_part`], and as the asset migrations.
pub fn migrate_design(design: &Design<'_>, manifest_revision: u32) -> Result<MigratedRecords> {
    let types = design.types();
    let stored = |id: &str| {
        types
            .iter()
            .find(|t| t.id.as_bytes() == id.as_bytes())
            .map(|t| t.version)
    };
    let mut out = MigratedRecords::new();
    for r in design.records() {
        let t = design.decode_record(&r, manifest_revision)?;
        let mut parts = Vec::new();
        let section = t.section.iter().flat_map(|(_, _, p)| p.iter());
        for p in t.parts.iter().chain(section) {
            let e = &types[p.type_index as usize];
            let id = String::from_utf8_lossy(e.id.as_bytes()).into_owned();
            let m = migrate_part(&id, e.version, &p.values, &stored)?;
            parts.push(MigratedPart {
                type_id: id,
                from: e.version,
                version: m.version,
                values: m.values,
            });
        }
        out.insert(t.id, MigratedRecord { parts });
    }
    for m in ASSET_MIGRATIONS {
        m(&mut out)?;
    }
    Ok(out)
}

/// A migration that runs once the whole asset has loaded.
pub type AssetMigration = fn(&mut MigratedRecords) -> Result<()>;

/// The asset migrations, in the order they run.
pub static ASSET_MIGRATIONS: &[AssetMigration] = &[placement_rotation];

/// The object a same-segment reference names.
fn target(v: Option<&Value>) -> Option<u64> {
    match v {
        Some(Value::Strong(Reference::Object {
            id,
            place: Place::SameSegment,
            ..
        })) => Some(*id),
        _ => None,
    }
}

const PLACEMENT: &str = "7B6C3C2D-4096-4E6D-B225-699E8C2D9355";
const DOUBLE_PARAMETER: &str = "D91D429C-1BB5-4640-B49F-69AF14F463E9";

/// A placement of reference type 3 or 4 stored before version 7 (other than one stored at
/// version 2 with reference type 13, which another migration handles) keeps the value of its
/// first parameter as its old rotation.
fn placement_rotation(records: &mut MigratedRecords) -> Result<()> {
    const REF_TYPE: Field = Field::Slot(8);
    const PARAMETERS: Field = Field::Slot(9);
    const OLD_ROTATION: Field = Field::Slot(15);
    const VALUE: Field = Field::Slot(0);
    let mut updates = Vec::new();
    for (id, r) in records.iter() {
        let Some(p) = r.part(PLACEMENT) else {
            continue;
        };
        let Some(Value::U32(ref_type)) = p.get(REF_TYPE) else {
            continue;
        };
        if p.from >= 7 || (p.from == 2 && *ref_type == 13) || !(3..=4).contains(ref_type) {
            continue;
        }
        let Some(Value::Seq(parameters)) = p.get(PARAMETERS) else {
            continue;
        };
        let Some(first) = target(parameters.first()) else {
            continue;
        };
        let value = records
            .get(&first)
            .and_then(|t| t.part(DOUBLE_PARAMETER))
            .and_then(|d| d.get(VALUE))
            .cloned();
        if let Some(v) = value {
            updates.push((*id, v));
        }
    }
    for (id, v) in updates {
        if let Some(p) = records.get_mut(&id).and_then(|r| r.part_mut(PLACEMENT)) {
            p.set(OLD_ROTATION, v)?;
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::migrate::zero;
    use crate::registry::registered_version;

    fn part(type_id: &str, from: u32, set: &[(Field, Value)]) -> MigratedPart {
        let version = registered_version(type_id.as_bytes()).unwrap();
        let layout = schema(type_id.as_bytes()).unwrap().layout(version).unwrap();
        let mut p = MigratedPart {
            type_id: type_id.to_owned(),
            from,
            version,
            values: layout.iter().map(|m| zero(&m.encoding).unwrap()).collect(),
        };
        for (f, v) in set {
            p.set(*f, v.clone()).unwrap();
        }
        p
    }

    fn records(from: u32, ref_type: u32) -> MigratedRecords {
        let link = Value::Strong(Reference::Object {
            id: 7,
            type_id: None,
            place: Place::SameSegment,
        });
        let placement = part(
            PLACEMENT,
            from,
            &[
                (Field::Slot(8), Value::U32(ref_type)),
                (Field::Slot(9), Value::Seq(vec![link])),
            ],
        );
        let angle = Value::F64(1.25f64.to_bits());
        let parameter = part(DOUBLE_PARAMETER, 0, &[(Field::Slot(0), angle)]);
        MigratedRecords::from([
            (
                3,
                MigratedRecord {
                    parts: vec![placement],
                },
            ),
            (
                7,
                MigratedRecord {
                    parts: vec![parameter],
                },
            ),
        ])
    }

    fn rotation(r: &MigratedRecords) -> Value {
        r[&3]
            .part(PLACEMENT)
            .unwrap()
            .get(Field::Slot(15))
            .unwrap()
            .clone()
    }

    #[test]
    fn a_placement_keeps_its_first_parameter_as_its_old_rotation() {
        let mut r = records(6, 3);
        placement_rotation(&mut r).unwrap();
        assert_eq!(rotation(&r), Value::F64(1.25f64.to_bits()));
        // only reference types 3 and 4, and only before version 7
        for (from, ref_type) in [(6, 5), (7, 4), (2, 13)] {
            let mut r = records(from, ref_type);
            placement_rotation(&mut r).unwrap();
            assert_eq!(rotation(&r), Value::F64(0), "{from} {ref_type}");
        }
    }
}
