//! Migrating decoded members from an older member set of their type to the current one.
//!
//! Loading an object stored at an older version writes each stored member into the object field
//! that version's member set names; every other field keeps the value the type's constructor
//! gave it. Saving then writes the current member set. [`migrate_part`] does the same on decoded
//! values: a member of the current set takes the stored value of the member in the same field
//! ([`Member::same_field`]), and otherwise its constructor default ([`initial`]). Defaults the
//! constructor does not set by itself (an identifier or a reference the application fills in
//! when it creates the object) are left at their encoding's zero value and reported, for the
//! design model to supply.

use crate::codec::{NarrowString, WideString};
use crate::error::{F3dError, Result};
use crate::member_defaults::DEFAULTS;
use crate::members::{Encoding, Member, NAMED, Object, Value, schema};
use crate::prefix::Reference;
use crate::registry::registered_version;

/// A constructor default.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Initial {
    /// A boolean.
    Bool(u8),
    /// An `i8`.
    I8(i8),
    /// A `u8`.
    U8(u8),
    /// An `i16`.
    I16(i16),
    /// A `u16`.
    U16(u16),
    /// An `i32`.
    I32(i32),
    /// A `u32`.
    U32(u32),
    /// An `i64`.
    I64(i64),
    /// A `u64`.
    U64(u64),
    /// An `f32`, as its bits.
    F32(u32),
    /// An `f64`, as its bits.
    F64(u64),
    /// A narrow string.
    Narrow(&'static [u8]),
    /// A wide string.
    Wide(&'static str),
    /// A UUID, as its canonical text.
    Uuid(&'static str),
    /// A value of the member's value type: the type's own defaults, with these members (of the
    /// type, or of its base types for the members those name) set otherwise.
    Object(&'static [(Field, Initial)]),
    /// A fixed-size group of values ([`Encoding::Struct`]), one per element.
    Record(&'static [Initial]),
    /// A guarded value ([`Encoding::IfSet`], [`Encoding::IfClear`]) whose flag leaves it out.
    Flag(u8),
    /// A value the application assigns when it creates the object; not a constructor default.
    Assigned,
}

/// The member a default belongs to: a generated member's field number, or a named member's name.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Field {
    /// [`Member::slot`] of a generated member set.
    Slot(u16),
    /// [`Member::name`] of a named member set.
    Name(&'static str),
    /// The base type's part, whose default is an [`Initial::Object`] of its own members.
    Base,
}

/// The defaults of one type that are not their encoding's zero value.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct TypeDefaults {
    /// The type id.
    pub id: &'static str,
    /// The members and their defaults.
    pub fields: &'static [(Field, Initial)],
}

/// The constructor default of the member at `index` of type `type_id`'s member set of
/// `version`, when it is not its encoding's zero. The defaults name fields by number; a named
/// member is also found by its name.
#[must_use]
pub fn initial(type_id: &str, version: u32, index: usize) -> Option<Initial> {
    let i = DEFAULTS
        .binary_search_by(|d| d.id.as_bytes().cmp(type_id.as_bytes()))
        .ok()?;
    let s = schema(type_id.as_bytes())?;
    let member = s.layout(version)?.get(index)?;
    let slot = s.slot_at(version, index);
    DEFAULTS[i]
        .fields
        .iter()
        .find(|(f, _)| matches_field(*f, member, slot))
        .map(|(_, v)| *v)
}

/// Whether `f` names `member`, stored in field `slot` ([`crate::members::TypeSchema::slot_at`]).
fn matches_field(f: Field, member: &Member, slot: Option<u16>) -> bool {
    match f {
        Field::Slot(n) => slot == Some(n),
        Field::Name(n) => member.slot == NAMED && member.name == n,
        Field::Base => false,
    }
}

/// The result of migrating one type's members.
#[derive(Clone, Debug, PartialEq)]
pub struct Migrated {
    /// The members at the current version, in wire order.
    pub values: Vec<Value>,
    /// The version they are laid out at.
    pub version: u32,
    /// Indices into `values` of members the application assigns when it creates an object;
    /// they hold their encoding's zero value.
    pub assigned: Vec<usize>,
}

/// Migrate `values`, the members of type `type_id` laid out at `from`, to the type's registered
/// version. Values of value types inside them are migrated too, from the versions `versions`
/// gives (the segment's type table).
///
/// # Errors
///
/// [`F3dError::Invalid`] for a type without a schema, a version without a member set, a value
/// count that does not match the member set, or a carried member whose encoding changed in a way
/// a field cannot hold.
pub fn migrate_part(
    type_id: &str,
    from: u32,
    values: &[Value],
    versions: &dyn Fn(&str) -> Option<u32>,
) -> Result<Migrated> {
    let s = schema(type_id.as_bytes())
        .ok_or_else(|| invalid(format!("type {type_id} has no schema")))?;
    let to = registered_version(type_id.as_bytes()).unwrap_or(from);
    let old = s.layout(from).ok_or_else(|| {
        invalid(format!(
            "type {type_id} has no member set at version {from}"
        ))
    })?;
    let new = s
        .layout(to)
        .ok_or_else(|| invalid(format!("type {type_id} has no member set at version {to}")))?;
    if old.len() != values.len() {
        return Err(invalid(format!(
            "type {type_id} version {from} has {} members, not {}",
            old.len(),
            values.len()
        )));
    }
    let mut out = Vec::with_capacity(new.len());
    let mut assigned = Vec::new();
    for (k, m) in new.iter().enumerate() {
        // the last stored member of the field wins, as when a load writes them in turn
        let carried = old.iter().zip(values).rev().find(|(o, _)| o.same_field(m));
        let v = match carried {
            Some((o, v)) => carry(&o.encoding, &m.encoding, v, versions)?,
            None => match initial(type_id, to, k) {
                Some(Initial::Assigned) => {
                    assigned.push(out.len());
                    zero(&m.encoding)?
                }
                Some(i) => value_of(i, &m.encoding)?,
                None => zero(&m.encoding)?,
            },
        };
        out.push(v);
    }
    if from != to {
        crate::migrators::apply(type_id, from, values, &mut out, versions)?;
    }
    Ok(Migrated {
        values: out,
        version: to,
        assigned,
    })
}

/// Migrate a decoded value object (and its base types' parts) to the registered versions.
///
/// # Errors
///
/// As [`migrate_part`].
pub fn migrate_object(object: &Object, versions: &dyn Fn(&str) -> Option<u32>) -> Result<Object> {
    let type_id = object.type_id;
    let values: Vec<Value> = object.members.iter().map(|(_, v)| v.clone()).collect();
    let m = migrate_part(type_id, object.version, &values, versions)?;
    let s = schema(type_id.as_bytes())
        .ok_or_else(|| invalid(format!("type {type_id} has no schema")))?;
    let layout = s.layout(m.version).unwrap_or(&[]);
    let members = layout.iter().map(|m| m.name).zip(m.values).collect();
    let base = match (object.base.as_deref(), s.base) {
        (Some(b), _) => Some(Box::new(migrate_object(b, versions)?)),
        (None, Some(b)) => Some(Box::new(gained_base(object, b, &values, versions)?)),
        (None, None) => None,
    };
    Ok(Object {
        type_id,
        version: m.version,
        members,
        base,
    })
}

/// A type that gained its base type: the type, the first version stored with the base part,
/// and the fields it stored itself until then that the base type now holds, as (stored slot,
/// base slot).
type MovedToBase = (&'static str, u32, &'static [(u16, u16)]);

/// The types that gained their base type ([`MovedToBase`]): value types, whose values then
/// lack the base part, and object types, whose records lack it.
const MOVED_TO_BASE: &[MovedToBase] = &[
    // a joint occurrence: its feature, occurrence, component joint occurrence and state index
    (
        "27B2054B-CA98-495F-B764-2293678E83F2",
        3,
        &[(0, 0), (1, 2), (2, 1), (3, 3)],
    ),
    // sheet metal rules: the rules
    ("4B904883-0C56-4CB6-B7E1-5F1551D3D154", 1, &[(0, 0)]),
    // a component joint occurrence: its state number, flag, transform and occurrence
    (
        "8C188F11-5D1B-4E1C-8E87-AF7214CA3C83",
        3,
        &[(0, 0), (6, 1), (2, 2), (3, 3)],
    ),
    // a joint feature: its joint occurrences and joint
    ("9DD3D1F9-3DAB-4230-937F-240074B40CE7", 3, &[(3, 0), (2, 1)]),
    // a sheet metal rule: the features using it
    ("B42ED662-8999-4C1B-A744-759D1D446D55", 1, &[(0, 0)]),
    // a sheet metal feature: its kind and rule
    ("E75C86D6-76D8-4F1F-BC16-AB8CB74958B0", 3, &[(0, 0), (3, 1)]),
    // a component joint: its kind, occurrence, geometry and name
    (
        "7F5A0426-1D2A-4DC4-9F06-58631F69D2F5",
        5,
        &[(0, 0), (11, 1), (7, 2), (8, 3)],
    ),
    // a sheet metal rule's flag, id and name
    (
        "7F771E57-6399-481E-BF51-D27B05D12788",
        3,
        &[(2, 0), (11, 1), (14, 2)],
    ),
    // a joint occurrence's state: its occurrence
    ("C3244640-3DD5-42BD-9F7E-139C09CF1EA3", 1, &[(0, 0)]),
    // a joint occurrence state: whether it is suppressed
    ("E9577D96-F5AA-4B6A-B7DE-AB4B6FA509D1", 2, &[(7, 0)]),
];

/// The base part of type `base` for `object`, a value stored before its type had one: a new
/// base part holding the fields the object stored itself ([`MOVED_TO_BASE`]).
fn gained_base(
    object: &Object,
    base: &str,
    values: &[Value],
    versions: &dyn Fn(&str) -> Option<u32>,
) -> Result<Object> {
    let mut part = fresh(base)?;
    if let Some((_, _, moved)) = gained_base_part(object.type_id, object.version, values, versions)?
    {
        for ((_, v), m) in part.members.iter_mut().zip(moved) {
            *v = m;
        }
    }
    Ok(part)
}

/// The base part a part of type `type_id`, stored at `version` with `values` before its type
/// gained its base type, is migrated with: the base type, the version its members are laid out
/// at, and the members, holding the fields the part stored itself ([`MOVED_TO_BASE`]) and the
/// base type's defaults otherwise, as when a load writes the stored members into the object's
/// fields. `None` for a type stored with its base part. Values of value types inside the moved
/// fields are migrated from the versions `versions` gives.
///
/// # Errors
///
/// [`F3dError::Invalid`] for a type without a schema or member set, or a moved field whose
/// encoding changed in a way the base field cannot hold.
pub fn gained_base_part(
    type_id: &str,
    version: u32,
    values: &[Value],
    versions: &dyn Fn(&str) -> Option<u32>,
) -> Result<Option<(&'static str, u32, Vec<Value>)>> {
    let Some((_, _, moves)) = MOVED_TO_BASE
        .iter()
        .find(|(t, below, _)| *t == type_id && version < *below)
    else {
        return Ok(None);
    };
    let s = schema(type_id.as_bytes())
        .ok_or_else(|| invalid(format!("type {type_id} has no schema")))?;
    let base = s
        .base
        .ok_or_else(|| invalid(format!("type {type_id} has no base type")))?;
    let old = s.layout(version).ok_or_else(|| {
        invalid(format!(
            "type {type_id} has no member set at version {version}"
        ))
    })?;
    let bs =
        schema(base.as_bytes()).ok_or_else(|| invalid(format!("type {base} has no schema")))?;
    let (bv, mut part) = fresh_part(base)?;
    let new = bs
        .layout(bv)
        .ok_or_else(|| invalid(format!("type {base} has no member set at version {bv}")))?;
    for &(from, to) in *moves {
        // a field the stored version does not have keeps its default
        let Some(j) = (0..old.len()).find(|&j| s.slot_at(version, j) == Some(from)) else {
            continue;
        };
        let k = (0..new.len())
            .find(|&k| bs.slot_at(bv, k) == Some(to))
            .ok_or_else(|| invalid(format!("{base} has no slot {to}")))?;
        let v = values
            .get(j)
            .ok_or_else(|| invalid(format!("{type_id} has no stored value {j}")))?;
        part[k] = carry(&old[j].encoding, &new[k].encoding, v, versions)?;
    }
    Ok(Some((base, bv, part)))
}

fn carry(
    from: &Encoding,
    to: &Encoding,
    v: &Value,
    versions: &dyn Fn(&str) -> Option<u32>,
) -> Result<Value> {
    if from == to {
        return nested(v, versions);
    }
    // a field keeps its storage: a stored number of another width or sign is converted
    let n = match v {
        Value::Bool(x) | Value::U8(x) => Some(i128::from(*x)),
        Value::I8(x) => Some(i128::from(*x)),
        Value::I16(x) => Some(i128::from(*x)),
        Value::U16(x) => Some(i128::from(*x)),
        Value::I32(x) => Some(i128::from(*x)),
        Value::U32(x) => Some(i128::from(*x)),
        Value::I64(x) => Some(i128::from(*x)),
        Value::U64(x) => Some(i128::from(*x)),
        _ => None,
    };
    if let Some(n) = n {
        // the conversions truncate as a store of the wider value into the field would
        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
        let c = match to {
            Encoding::Bool => Some(Value::Bool(u8::from(n != 0))),
            Encoding::U8 => Some(Value::U8(n as u8)),
            Encoding::I8 => Some(Value::I8(n as i8)),
            Encoding::I16 => Some(Value::I16(n as i16)),
            Encoding::U16 => Some(Value::U16(n as u16)),
            Encoding::I32 => Some(Value::I32(n as i32)),
            Encoding::U32 => Some(Value::U32(n as u32)),
            Encoding::I64 => Some(Value::I64(n as i64)),
            Encoding::U64 => Some(Value::U64(n as u64)),
            _ => None,
        };
        if let Some(c) = c {
            return Ok(c);
        }
    }
    match (from, to, v) {
        (
            Encoding::Strong | Encoding::Passive,
            Encoding::Strong,
            Value::Strong(r) | Value::Passive(r),
        ) => Ok(Value::Strong(r.clone())),
        (
            Encoding::Strong | Encoding::Passive,
            Encoding::Passive,
            Value::Strong(r) | Value::Passive(r),
        ) => Ok(Value::Passive(r.clone())),
        _ => Err(invalid(format!(
            "a field changed from {from:?} to {to:?}, which a stored value cannot be carried across"
        ))),
    }
}

/// `v` with the value objects inside it migrated.
pub(crate) fn nested(v: &Value, versions: &dyn Fn(&str) -> Option<u32>) -> Result<Value> {
    Ok(match v {
        Value::Object(o) => {
            let at = versions(o.type_id).unwrap_or(o.version);
            let o = Object {
                version: at,
                ..o.clone()
            };
            Value::Object(migrate_object(&o, versions)?)
        }
        Value::Seq(items) => Value::Seq(
            items
                .iter()
                .map(|x| nested(x, versions))
                .collect::<Result<_>>()?,
        ),
        Value::Pairs(items) => Value::Pairs(
            items
                .iter()
                .map(|(a, b)| Ok((nested(a, versions)?, nested(b, versions)?)))
                .collect::<Result<_>>()?,
        ),
        Value::Optional(x) => Value::Optional(match x {
            Some(x) => Some(Box::new(nested(x, versions)?)),
            None => None,
        }),
        Value::Pair(a, b) => Value::Pair(
            Box::new(nested(a, versions)?),
            Box::new(nested(b, versions)?),
        ),
        Value::Record(items) => Value::Record(
            items
                .iter()
                .map(|x| nested(x, versions))
                .collect::<Result<_>>()?,
        ),
        other => other.clone(),
    })
}

/// The value of default `i` for a member of `encoding`.
pub(crate) fn value_of(i: Initial, encoding: &Encoding) -> Result<Value> {
    Ok(match i {
        Initial::Bool(x) => Value::Bool(x),
        Initial::I8(x) => Value::I8(x),
        Initial::U8(x) => Value::U8(x),
        Initial::I16(x) => Value::I16(x),
        Initial::U16(x) => Value::U16(x),
        Initial::I32(x) => Value::I32(x),
        Initial::U32(x) => Value::U32(x),
        Initial::I64(x) => Value::I64(x),
        Initial::U64(x) => Value::U64(x),
        Initial::F32(x) => Value::F32(x),
        Initial::F64(x) => Value::F64(x),
        Initial::Narrow(x) => Value::Narrow(NarrowString::from_bytes(x)),
        Initial::Wide(x) => Value::Wide(WideString::from(x)),
        Initial::Uuid(x) => Value::Uuid(WideString::from(x)),
        Initial::Flag(f) => Value::Flagged(f, None),
        Initial::Record(items) => {
            let Encoding::Struct(es) = encoding else {
                return Err(invalid(format!(
                    "a record default for a {encoding:?} member"
                )));
            };
            Value::Record(
                es.iter()
                    .zip(items)
                    .map(|(e, i)| value_of(*i, e))
                    .collect::<Result<_>>()?,
            )
        }
        Initial::Object(fields) => {
            let Encoding::Value(t) = encoding else {
                return Err(invalid(format!(
                    "a value default for a {encoding:?} member"
                )));
            };
            let mut o = fresh(t)?;
            set_fields(&mut o, fields)?;
            Value::Object(o)
        }
        Initial::Assigned => zero(encoding)?,
    })
}

/// Set the members `fields` name in `o`'s own part, and in its base part for [`Field::Base`].
fn set_fields(o: &mut Object, fields: &[(Field, Initial)]) -> Result<()> {
    for (f, i) in fields {
        if *f == Field::Base {
            let Initial::Object(inner) = i else {
                return Err(invalid(format!(
                    "{}: a base default that is not a value",
                    o.type_id
                )));
            };
            let base = o
                .base
                .as_deref_mut()
                .ok_or_else(|| invalid(format!("{} has no base part", o.type_id)))?;
            set_fields(base, inner)?;
            continue;
        }
        let s = schema(o.type_id.as_bytes());
        let layout = s.and_then(|s| s.layout(o.version)).unwrap_or(&[]);
        let k = (0..layout.len())
            .find(|&k| {
                let slot = s.and_then(|s| s.slot_at(o.version, k));
                matches_field(*f, &layout[k], slot)
            })
            .ok_or_else(|| invalid(format!("{} has no member {f:?}", o.type_id)))?;
        o.members[k].1 = value_of(*i, &layout[k].encoding)?;
    }
    Ok(())
}

/// The value a freshly constructed object holds in a member of `encoding` whose constructor
/// leaves it at its type's empty state.
///
/// # Errors
///
/// [`F3dError::Invalid`] for an encoding whose empty state is not defined by its layout.
pub fn zero(encoding: &Encoding) -> Result<Value> {
    Ok(match encoding {
        Encoding::Bool => Value::Bool(0),
        Encoding::I8 => Value::I8(0),
        Encoding::U8 => Value::U8(0),
        Encoding::I16 => Value::I16(0),
        Encoding::U16 => Value::U16(0),
        Encoding::I32 => Value::I32(0),
        Encoding::U32 => Value::U32(0),
        Encoding::I64 => Value::I64(0),
        Encoding::U64 => Value::U64(0),
        Encoding::F32 => Value::F32(0),
        Encoding::F64 => Value::F64(0),
        Encoding::Narrow => Value::Narrow(NarrowString::from_bytes(Vec::new())),
        Encoding::Wide => Value::Wide(WideString::from("")),
        Encoding::Uuid => Value::Uuid(WideString::from("00000000-0000-0000-0000-000000000000")),
        Encoding::Strong => Value::Strong(Reference::Null),
        Encoding::Passive => Value::Passive(Reference::Null),
        Encoding::Value(t) => Value::Object(fresh(t)?),
        Encoding::Seq(_) => Value::Seq(Vec::new()),
        Encoding::Pairs(..) => Value::Pairs(Vec::new()),
        Encoding::Optional(_) => Value::Optional(None),
        Encoding::Pair(a, b) => Value::Pair(Box::new(zero(a)?), Box::new(zero(b)?)),
        Encoding::Struct(es) => Value::Record(es.iter().map(zero).collect::<Result<_>>()?),
        other => {
            return Err(invalid(format!(
                "{other:?} has no empty state defined by its layout"
            )));
        }
    })
}

/// A value of type `type_id` as its constructor makes it, at the registered version.
///
/// # Errors
///
/// [`F3dError::Invalid`] for a type without a schema or a member without a defined empty state.
pub fn fresh(type_id: &str) -> Result<Object> {
    let (s, version, members) = fresh_members(type_id)?;
    let base = match s.base {
        Some(b) => Some(Box::new(fresh(b)?)),
        None => None,
    };
    Ok(Object {
        type_id: s.id,
        version,
        members,
        base,
    })
}

/// A type's schema, the version a new object's members are laid out at, and the members.
type FreshMembers = (
    &'static crate::members::TypeSchema,
    u32,
    Vec<(&'static str, Value)>,
);

/// The members of type `type_id`'s own part of a new object, as its constructor makes them, and
/// the registered version they are laid out at.
///
/// # Errors
///
/// As [`fresh`].
pub fn fresh_part(type_id: &str) -> Result<(u32, Vec<Value>)> {
    let (_, version, members) = fresh_members(type_id)?;
    Ok((version, members.into_iter().map(|(_, v)| v).collect()))
}

fn fresh_members(type_id: &str) -> Result<FreshMembers> {
    let s = schema(type_id.as_bytes())
        .ok_or_else(|| invalid(format!("type {type_id} has no schema")))?;
    let version = registered_version(type_id.as_bytes())
        .or_else(|| s.versions.last().map(|v| v.version))
        .unwrap_or(0);
    let layout = s.layout(version).unwrap_or(&[]);
    let mut members = Vec::with_capacity(layout.len());
    for (k, m) in layout.iter().enumerate() {
        let v = match initial(s.id, version, k) {
            Some(Initial::Assigned) | None => zero(&m.encoding)?,
            Some(i) => value_of(i, &m.encoding)?,
        };
        members.push((m.name, v));
    }
    Ok((s, version, members))
}

fn invalid(message: String) -> F3dError {
    F3dError::invalid("migration", None, message)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A value stored before its type had a base type gains the base part, holding the field
    /// it stored itself.
    #[test]
    fn a_value_that_gained_a_base_moves_its_field_into_it() {
        let id = "E9577D96-F5AA-4B6A-B7DE-AB4B6FA509D1";
        let s = schema(id.as_bytes()).unwrap();
        let layout = s.layout(1).unwrap();
        let members = (0..layout.len())
            .map(|k| {
                let v = if s.slot_at(1, k) == Some(7) {
                    Value::Bool(1)
                } else {
                    zero(&layout[k].encoding).unwrap()
                };
                (layout[k].name, v)
            })
            .collect();
        let stored = Object {
            type_id: s.id,
            version: 1,
            members,
            base: None,
        };
        let m = migrate_object(&stored, &|_| None).unwrap();
        let base = m.base.expect("a base part");
        assert_eq!(base.type_id, "fb5325c6-2345-49f4-b584-f63b50a85390");
        assert_eq!(base.members[0].1, Value::Bool(1));
    }

    /// Every constructor default names a member of its type at the registered version, among
    /// fixed layouts too.
    #[test]
    fn every_default_names_a_member() {
        for d in DEFAULTS {
            let s = schema(d.id.as_bytes()).unwrap();
            let version = registered_version(d.id.as_bytes()).unwrap();
            let layout = s.layout(version).unwrap();
            for (f, _) in d.fields {
                if *f == Field::Base {
                    assert!(s.base.is_some(), "{}: a base default without a base", d.id);
                    continue;
                }
                assert!(
                    (0..layout.len()).any(|k| matches_field(*f, &layout[k], s.slot_at(version, k))),
                    "{} v{version} has no member {f:?}",
                    d.id
                );
            }
        }
    }

    #[test]
    fn a_record_that_gained_a_base_moves_its_fields_into_the_base_part() {
        let id = "27B2054B-CA98-495F-B764-2293678E83F2";
        let at = |n| Reference::Object {
            id: n,
            type_id: None,
            place: crate::prefix::Place::SameSegment,
        };
        let stored = [
            Value::Passive(at(1)),
            Value::Passive(at(2)),
            Value::Strong(at(3)),
            Value::I32(4),
            Value::Seq(Vec::new()),
        ];
        let (base, _, values) = gained_base_part(id, 2, &stored, &|_| None)
            .unwrap()
            .unwrap();
        assert_eq!(base, "65768890-8978-4981-9BCB-2E005E8E67CF");
        assert_eq!(
            values,
            [
                Value::Passive(at(1)),
                Value::Strong(at(3)),
                Value::Passive(at(2)),
                Value::I32(4)
            ]
        );
        let current = [Value::Seq(Vec::new())];
        assert!(
            gained_base_part(id, 3, &current, &|_| None)
                .unwrap()
                .is_none()
        );
    }
}
