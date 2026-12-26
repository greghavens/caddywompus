//! Migration of a whole design segment: every record's type parts are brought to their
//! registered versions ([`crate::migrate::migrate_part`]), then the migrations that run once the
//! whole asset has loaded and read other objects are applied ([`ASSET_MIGRATIONS`]).

use std::collections::BTreeMap;

use crate::design::Design;
use crate::error::{F3dError, Result};
use crate::members::{Object, Value, schema};
use crate::migrate::{Field, gained_base_part, migrate_part};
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

    pub(crate) fn part_mut(&mut self, type_id: &str) -> Option<&mut MigratedPart> {
        self.parts.iter_mut().find(|p| p.type_id == type_id)
    }
}

impl MigratedPart {
    /// The value of member `f`.
    #[must_use]
    pub fn get(&self, f: Field) -> Option<&Value> {
        position(&self.type_id, self.version, f).map(|k| &self.values[k])
    }

    pub(crate) fn set(&mut self, f: Field, v: Value) -> Result<()> {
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
            let base = gained_base_part(&id, e.version, &p.values, &stored)?;
            parts.push(MigratedPart {
                type_id: id,
                from: e.version,
                version: m.version,
                values: m.values,
            });
            // a record stored before its type gained its base type has no part of that type
            if let Some((b, version, values)) = base {
                parts.push(MigratedPart {
                    type_id: b.to_owned(),
                    from: version,
                    version,
                    values,
                });
            }
        }
        out.insert(t.id, MigratedRecord { parts });
    }
    let segment = Segment {
        id: design.meta().header.segment_id,
    };
    for m in ASSET_MIGRATIONS {
        m(&mut out, &segment)?;
    }
    Ok(out)
}

/// What an asset migration knows of the segment it migrates.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Segment {
    /// The segment's id in its asset.
    pub id: u32,
}

/// A migration that runs once the whole asset has loaded.
pub type AssetMigration = fn(&mut MigratedRecords, &Segment) -> Result<()>;

/// The asset migrations, in the order they run.
pub static ASSET_MIGRATIONS: &[AssetMigration] = &[
    assembly_tracking_identifiers,
    placement_rotation,
    custom_group_children,
    occurrence_states,
    joint_occurrence_states,
];

/// The types whose objects stored before a version are given their assembly-tracking
/// identifier when migrated: type id, the version, the identifier's field, and a flag that
/// turns assembly tracking off for the object (the origin's construction geometry).
const IDENTIFIED: &[(&str, u32, Field, Option<Field>)] = &[
    // a construction geometry, unless it is one of the origin's
    (
        "1E5F6CE7-7544-4DE1-8C7B-6BACF6DC8E40",
        5,
        Field::Slot(8),
        Some(Field::Slot(1)),
    ),
    // a sketch
    (
        "44A64366-4BD3-4B24-881A-F94C206E8F2D",
        18,
        Field::Slot(21),
        None,
    ),
    // a body
    (
        "D3937028-C20C-4E65-B010-94AD418A5C20",
        19,
        Field::Slot(28),
        None,
    ),
];

/// An object's assembly-tracking identifier: its segment's id and its own, joined by `_`.
#[must_use]
pub fn assembly_tracking_identifier(segment: u32, object: u64) -> String {
    format!("{segment}_{object}")
}

/// Objects of the [`IDENTIFIED`] types stored before their version get their identifier.
fn assembly_tracking_identifiers(records: &mut MigratedRecords, segment: &Segment) -> Result<()> {
    for (id, r) in records.iter_mut() {
        for (type_id, below, field, disabled) in IDENTIFIED {
            let Some(p) = r.part_mut(type_id).filter(|p| p.from < *below) else {
                continue;
            };
            let off = disabled.is_some_and(|f| matches!(p.get(f), Some(Value::Bool(b)) if *b != 0));
            if !off {
                let text = assembly_tracking_identifier(segment.id, *id);
                p.set(*field, Value::Wide(text.into()))?;
            }
        }
    }
    Ok(())
}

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

/// A same-segment passive reference to object `id`.
fn passive_to(id: u64) -> Value {
    Value::Passive(Reference::Object {
        id,
        type_id: None,
        place: Place::SameSegment,
    })
}

const GROUP: &str = "834C9DEF-4C39-4587-A08D-A5BD1267B7B4";

/// The groups that became custom groups of their members: the group type, the version it is
/// migrated from when stored below it, its list of members and the member type with the field
/// that names its custom group.
const CUSTOM_GROUP_PARENTS: &[(&str, u32, Field, &str, Field)] = &[
    // the sketches of a component, stored before version 4
    (
        "5275CBA4-3D7D-40DC-A651-1DFF3FC8AFBF",
        4,
        Field::Slot(2),
        "37AD519C-AFB3-4CE2-9E6D-E3269FC6CDB9",
        Field::Slot(6),
    ),
    // the construction geometry of a component, stored before version 2
    (
        "A8635B5F-1E2C-45FD-8BA9-0173B0FEB75E",
        2,
        Field::Slot(4),
        "1E5F6CE7-7544-4DE1-8C7B-6BACF6DC8E40",
        Field::Slot(6),
    ),
];

/// A component's sketches and construction geometry stored before custom groups existed list
/// each of their children, in order, as members of their custom group, and each child names
/// its parent as the custom group that holds it.
fn custom_group_children(records: &mut MigratedRecords, _: &Segment) -> Result<()> {
    const CHILDREN: Field = Field::Slot(0);
    let mut updates = Vec::new();
    for (id, r) in records.iter() {
        for &(parent, below, list, child_type, holder) in CUSTOM_GROUP_PARENTS {
            if !r.part(parent).is_some_and(|p| p.from < below) {
                continue;
            }
            let children: Vec<u64> = match r.part(GROUP).and_then(|g| g.get(CHILDREN)) {
                Some(Value::Seq(c)) => c.iter().filter_map(|v| target(Some(v))).collect(),
                _ => Vec::new(),
            };
            updates.push((*id, parent, list, child_type, holder, children));
        }
    }
    for (id, parent, list, child_type, holder, children) in updates {
        let refs = children.iter().map(|&c| passive_to(c)).collect();
        if let Some(p) = records.get_mut(&id).and_then(|r| r.part_mut(parent)) {
            p.set(list, Value::Seq(refs))?;
        }
        for c in children {
            if let Some(p) = records.get_mut(&c).and_then(|r| r.part_mut(child_type)) {
                p.set(holder, passive_to(id))?;
            }
        }
    }
    Ok(())
}

const PLACEMENT: &str = "7B6C3C2D-4096-4E6D-B225-699E8C2D9355";
const DOUBLE_PARAMETER: &str = "D91D429C-1BB5-4640-B49F-69AF14F463E9";

/// A placement of reference type 3 or 4 stored before version 7 (other than one stored at
/// version 2 with reference type 13, which another migration handles) keeps the value of its
/// first parameter as its old rotation.
fn placement_rotation(records: &mut MigratedRecords, _: &Segment) -> Result<()> {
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

const JOINT_OCCURRENCE: &str = "27B2054B-CA98-495F-B764-2293678E83F2";
const CONSTRAINT_OCCURRENCE: &str = "65768890-8978-4981-9BCB-2E005E8E67CF";

/// A joint occurrence stored at versions 0 to 2 drops each state equal to the state kept
/// before it, and its current state index moves to the kept state it fell on.
fn joint_occurrence_states(records: &mut MigratedRecords, _: &Segment) -> Result<()> {
    const STATES: Field = Field::Slot(4);
    const INDEX: Field = Field::Slot(3);
    for r in records.values_mut() {
        if !r.part(JOINT_OCCURRENCE).is_some_and(|p| p.from <= 2) {
            continue;
        }
        let Some(Value::Seq(states)) = r.part(JOINT_OCCURRENCE).and_then(|p| p.get(STATES)) else {
            continue;
        };
        let mut states = states.clone();
        let index = match r.part(CONSTRAINT_OCCURRENCE).and_then(|p| p.get(INDEX)) {
            Some(Value::I32(i)) => Some(*i),
            _ => None,
        };
        let index = remove_repeated_states(&mut states, index, same_joint_state);
        if let Some(p) = r.part_mut(JOINT_OCCURRENCE) {
            p.set(STATES, Value::Seq(states))?;
        }
        if let (Some(i), Some(p)) = (index, r.part_mut(CONSTRAINT_OCCURRENCE)) {
            p.set(INDEX, Value::I32(i))?;
        }
    }
    Ok(())
}

/// Drop each state the same as the last one kept, in order, and return the index `index` named,
/// moved to the kept state it fell on.
fn remove_repeated_states(
    states: &mut Vec<Value>,
    index: Option<i32>,
    same: impl Fn(&Value, &Value) -> bool,
) -> Option<i32> {
    let mut index = index;
    if states.is_empty() {
        return index;
    }
    let mut kept = 0usize;
    for i in 1..states.len() {
        if !same(&states[i], &states[kept]) {
            kept += 1;
            if kept != i {
                states[kept] = states[i].clone();
            }
        }
        if index.is_some_and(|x| i64::from(x) == i as i64) {
            index = i32::try_from(kept).ok();
        }
    }
    states.truncate(kept + 1);
    index
}

/// Whether two joint occurrence states are the same: both or neither have an entity, and both
/// or neither have data, which [`state_data_equal`] then finds equal.
fn same_joint_state(a: &Value, b: &Value) -> bool {
    entity_is_null(a) == entity_is_null(b)
        && match (state_data(a), state_data(b)) {
            (None, None) => true,
            (Some(x), Some(y)) => state_data_equal(x, y),
            _ => false,
        }
}

const OCCURRENCE: &str = "549FBB80-B890-473E-A5C0-415D3D9BF4E6";

/// An occurrence stored at versions 0 to 3 drops each state the same as the state kept before
/// it, and its current state index moves to the kept state it fell on.
fn occurrence_states(records: &mut MigratedRecords, _: &Segment) -> Result<()> {
    const INDEX: Field = Field::Slot(2);
    const STATES: Field = Field::Slot(3);
    for r in records.values_mut() {
        let Some(p) = r.part_mut(OCCURRENCE).filter(|p| p.from <= 3) else {
            continue;
        };
        let Some(Value::Seq(states)) = p.get(STATES) else {
            continue;
        };
        let mut states = states.clone();
        let index = match p.get(INDEX) {
            Some(Value::I32(i)) => Some(*i),
            _ => None,
        };
        let index = remove_repeated_states(&mut states, index, same_occurrence_state);
        p.set(STATES, Value::Seq(states))?;
        if let Some(i) = index {
            p.set(INDEX, Value::I32(i))?;
        }
    }
    Ok(())
}

/// Whether two occurrence states are the same: both or neither have an entity, both flags agree,
/// and their transforms are equal under the global tolerance.
fn same_occurrence_state(a: &Value, b: &Value) -> bool {
    let (Value::Object(a), Value::Object(b)) = (a, b) else {
        return false;
    };
    let entity_null = |o: &Object| {
        !matches!(
            slot_of(o, 2),
            Some(Value::Passive(Reference::Object { .. }))
        )
    };
    entity_null(a) == entity_null(b)
        && slot_of(a, 0) == slot_of(b, 0)
        && slot_of(a, 1) == slot_of(b, 1)
        && match (transform(slot_of(a, 3)), transform(slot_of(b, 3))) {
            (Some(x), Some(y)) => x.is_equal_to(&y),
            _ => false,
        }
}

/// The transform a 3-D transform value holds: the identity when its flag is set, otherwise its
/// sixteen entries, row by row.
pub(crate) fn transform(v: Option<&Value>) -> Option<cw_math::Matrix4> {
    let Some(Value::Object(o)) = v else {
        return None;
    };
    let entries = match o.members.first().map(|(_, v)| v) {
        Some(Value::Flagged(1, _)) => return Some(cw_math::Matrix4::IDENTITY),
        Some(Value::Flagged(_, Some(e))) => e.as_ref(),
        Some(e @ Value::Record(_)) => e,
        _ => return None,
    };
    let Value::Record(cells) = entries else {
        return None;
    };
    let mut m = [[0.0; 4]; 4];
    for (k, c) in cells.iter().enumerate().take(16) {
        let Value::F64(bits) = c else {
            return None;
        };
        m[k / 4][k % 4] = f64::from_bits(*bits);
    }
    Some(cw_math::Matrix4 { m })
}

/// The member stored in field `slot` of value `o`.
fn slot_of(o: &Object, slot: u16) -> Option<&Value> {
    let s = schema(o.type_id.as_bytes())?;
    (0..o.members.len())
        .find(|&k| s.slot_at(o.version, k) == Some(slot))
        .map(|k| &o.members[k].1)
}

/// The single value of an optional value (a sequence of at most one).
fn optional(v: Option<&Value>) -> Option<&Object> {
    match v {
        Some(Value::Seq(items)) => match items.first() {
            Some(Value::Object(o)) => Some(o),
            _ => None,
        },
        _ => None,
    }
}

/// Whether a joint occurrence's state has no entity (its base part's reference is null).
fn entity_is_null(state: &Value) -> bool {
    let Value::Object(o) = state else {
        return true;
    };
    !matches!(
        o.base.as_deref().and_then(|b| slot_of(b, 0)),
        Some(Value::Passive(Reference::Object { .. }))
    )
}

/// A joint occurrence state's data, when it has any.
fn state_data(state: &Value) -> Option<&Object> {
    let Value::Object(o) = state else {
        return None;
    };
    optional(slot_of(o, 1))
}

/// Whether two joint states are equal: each of the six degrees of freedom has no value in both
/// or values [`joint_values_equal`] finds equal, both are suppressed or neither is, and both or
/// neither have a conflict, of the same kind, angularity and system.
fn state_data_equal(a: &Object, b: &Object) -> bool {
    for slot in 1..=6 {
        let equal = match (optional(slot_of(a, slot)), optional(slot_of(b, slot))) {
            (None, None) => true,
            (Some(x), Some(y)) => joint_values_equal(x, y),
            _ => false,
        };
        if !equal {
            return false;
        }
    }
    let suppressed = |o: &Object| o.base.as_deref().and_then(|b| slot_of(b, 0)).cloned();
    if suppressed(a) != suppressed(b) {
        return false;
    }
    optional(slot_of(a, 0)) == optional(slot_of(b, 0))
}

/// Whether two joint values are equal: the same kind and lock, and values within the
/// equal-point tolerance for a linear kind (above 5), or for an angular one equal on the
/// circle within the equal-vector tolerance once both are brought into `[0, 2π]`.
fn joint_values_equal(a: &Object, b: &Object) -> bool {
    let f = |o: &Object, s| match slot_of(o, s) {
        Some(Value::F64(bits)) => f64::from_bits(*bits),
        _ => 0.0,
    };
    let kind = |o: &Object| match slot_of(o, 2) {
        Some(Value::U32(k)) => *k,
        _ => 0,
    };
    let (x, y) = (f(a, 3), f(b, 3));
    let tol = cw_math::Tolerance::GLOBAL;
    let value_equal = if kind(a) > 5 {
        (x - y).abs() <= tol.equal_point
    } else {
        let wrap = |mut v: f64| {
            while std::f64::consts::TAU < v {
                v -= std::f64::consts::TAU;
            }
            while v < 0.0 {
                v += std::f64::consts::TAU;
            }
            v
        };
        let d = (wrap(x) - wrap(y)).abs();
        !(tol.equal_vector < d && d < std::f64::consts::TAU - tol.equal_vector)
    };
    value_equal && kind(a) == kind(b) && slot_of(a, 0) == slot_of(b, 0)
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
    fn old_bodies_sketches_and_construction_geometry_get_identifiers() {
        let body = "D3937028-C20C-4E65-B010-94AD418A5C20";
        let mut r = MigratedRecords::from([
            (
                12,
                MigratedRecord {
                    parts: vec![part(body, 18, &[])],
                },
            ),
            (
                13,
                MigratedRecord {
                    parts: vec![part(body, 19, &[])],
                },
            ),
        ]);
        assembly_tracking_identifiers(&mut r, &Segment { id: 4 }).unwrap();
        let get = |id: u64| {
            r[&id]
                .part(body)
                .unwrap()
                .get(Field::Slot(28))
                .unwrap()
                .clone()
        };
        assert_eq!(get(12), Value::Wide("4_12".into()));
        assert_eq!(get(13), Value::Wide("".into()));
        let geometry = "1E5F6CE7-7544-4DE1-8C7B-6BACF6DC8E40";
        let origin = [(Field::Slot(1), Value::Bool(1))];
        let mut r = MigratedRecords::from([
            (
                5,
                MigratedRecord {
                    parts: vec![part(geometry, 4, &[])],
                },
            ),
            (
                6,
                MigratedRecord {
                    parts: vec![part(geometry, 4, &origin)],
                },
            ),
        ]);
        assembly_tracking_identifiers(&mut r, &Segment { id: 0 }).unwrap();
        let get = |id: u64| {
            r[&id]
                .part(geometry)
                .unwrap()
                .get(Field::Slot(8))
                .unwrap()
                .clone()
        };
        assert_eq!(get(5), Value::Wide("0_5".into()));
        assert_eq!(get(6), Value::Wide("".into()));
    }

    #[test]
    fn a_placement_keeps_its_first_parameter_as_its_old_rotation() {
        let mut r = records(6, 3);
        placement_rotation(&mut r, &Segment { id: 0 }).unwrap();
        assert_eq!(rotation(&r), Value::F64(1.25f64.to_bits()));
        // only reference types 3 and 4, and only before version 7
        for (from, ref_type) in [(6, 5), (7, 4), (2, 13)] {
            let mut r = records(from, ref_type);
            placement_rotation(&mut r, &Segment { id: 0 }).unwrap();
            assert_eq!(rotation(&r), Value::F64(0), "{from} {ref_type}");
        }
    }

    #[test]
    fn old_sketches_become_the_custom_group_of_each_of_their_sketches() {
        const SKETCHES: &str = "5275CBA4-3D7D-40DC-A651-1DFF3FC8AFBF";
        const SKETCH: &str = "37AD519C-AFB3-4CE2-9E6D-E3269FC6CDB9";
        let strong = |id| {
            Value::Strong(Reference::Object {
                id,
                type_id: None,
                place: Place::SameSegment,
            })
        };
        let group = |from| MigratedRecord {
            parts: vec![
                part(SKETCHES, from, &[]),
                part(
                    GROUP,
                    2,
                    &[(Field::Slot(0), Value::Seq(vec![strong(20), strong(10)]))],
                ),
            ],
        };
        let sketch = || MigratedRecord {
            parts: vec![part(SKETCH, 4, &[])],
        };
        for (from, migrated) in [(3, true), (4, false)] {
            let mut r = MigratedRecords::from([(5, group(from)), (10, sketch()), (20, sketch())]);
            custom_group_children(&mut r, &Segment { id: 0 }).unwrap();
            let list = r[&5]
                .part(SKETCHES)
                .unwrap()
                .get(Field::Slot(2))
                .unwrap()
                .clone();
            let holder = r[&10]
                .part(SKETCH)
                .unwrap()
                .get(Field::Slot(6))
                .unwrap()
                .clone();
            if migrated {
                assert_eq!(list, Value::Seq(vec![passive_to(20), passive_to(10)]));
                assert_eq!(holder, passive_to(5));
            } else {
                assert_eq!(list, Value::Seq(vec![]));
                assert_eq!(holder, zero(&crate::members::Encoding::Passive).unwrap());
            }
        }
    }

    #[test]
    fn repeated_states_are_dropped_and_the_index_follows_its_state() {
        let states = || [1, 1, 2, 2, 1].map(Value::U32).to_vec();
        let mut s = states();
        assert_eq!(
            remove_repeated_states(&mut s, Some(3), |a, b| a == b),
            Some(1)
        );
        assert_eq!(s, [1, 2, 1].map(Value::U32));
        // an index past the states is left as it is
        for (from, to) in [(0, 0), (1, 0), (2, 1), (4, 2), (9, 9)] {
            let mut s = states();
            assert_eq!(
                remove_repeated_states(&mut s, Some(from), |a, b| a == b),
                Some(to)
            );
        }
    }

    fn joint_value(kind: u32, value: f64) -> Object {
        let mut o = crate::migrate::fresh("731F329B-5800-4C8A-8509-9C3F056F64AF").unwrap();
        let s = schema(o.type_id.as_bytes()).unwrap();
        for k in 0..o.members.len() {
            match s.slot_at(o.version, k) {
                Some(2) => o.members[k].1 = Value::U32(kind),
                Some(3) => o.members[k].1 = Value::F64(value.to_bits()),
                _ => {}
            }
        }
        o
    }

    #[test]
    fn joint_values_compare_angles_on_the_circle_and_lengths_on_the_line() {
        use std::f64::consts::TAU;
        let eq = |k, a, b| joint_values_equal(&joint_value(k, a), &joint_value(k, b));
        assert!(eq(0, 0.0, TAU));
        assert!(eq(0, -1.0, TAU - 1.0));
        assert!(eq(0, 1e-13, TAU - 1e-13));
        assert!(!eq(0, 0.0, 1e-11));
        assert!(eq(6, 1.0, 1.0 + 5e-11));
        assert!(!eq(6, 1.0, 1.0 + 1e-9));
        assert!(!eq(6, 0.0, TAU));
        assert!(!joint_values_equal(
            &joint_value(0, 1.0),
            &joint_value(6, 1.0)
        ));
    }

    #[test]
    fn a_transform_reads_its_entries_row_by_row() {
        let matrix = |m| {
            Value::Object(Object {
                type_id: crate::member_sets::MATRIX_3D,
                version: 1,
                members: vec![("matrix", m)],
                base: None,
            })
        };
        let identity = transform(Some(&matrix(Value::Flagged(1, None)))).unwrap();
        assert!(identity.is_equal_to(&cw_math::Matrix4::IDENTITY));
        let mut cells = [0.0_f64; 16];
        for k in [0, 5, 10, 15] {
            cells[k] = 1.0;
        }
        cells[3] = 10.0;
        let cells = cells.map(|c| Value::F64(c.to_bits())).to_vec();
        let moved = transform(Some(&matrix(Value::Flagged(
            0,
            Some(Box::new(Value::Record(cells))),
        ))))
        .unwrap();
        assert_eq!(moved.m[0][3], 10.0);
        assert!(!moved.is_equal_to(&cw_math::Matrix4::IDENTITY));
    }
}
