//! Member sets: how the members of an object or a value are laid out on the wire at each schema
//! version of its type.
//!
//! A type's members are written in ascending byte order of their names (upper case before
//! lower case), each in its own encoding ([`Encoding`]), with no header, count or separator;
//! the members of the type's base type follow ([`TypeSchema::base`]), unless the segment's type
//! table records the type without a parent, as older files do for value types. Which member set
//! applies is chosen by the version the segment's type table records for the type, so a reader
//! keeps one member set per version. A value type nested in another value is laid out the same
//! way, at its own recorded version.
//!
//! [`decode`] reads a value of a type into a [`Value`] tree and [`encode`] writes it back byte for
//! byte.

use crate::codec::{
    NarrowString, Reader, WideString, put_count, put_narrow, put_u32, put_u64, put_wide,
};
use crate::error::{F3dError, Result};
use crate::prefix::{Grammar, Reference};
use crate::registry::registered_version;

const BULK: &str = "BulkStream.dat";

/// How one member (or one element of a collection) is encoded.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Encoding {
    /// One byte, kept as stored.
    Bool,
    /// One signed byte.
    I8,
    /// One unsigned byte (enumerations stored in a byte included).
    U8,
    /// A little-endian `i16`.
    I16,
    /// A little-endian `u16`.
    U16,
    /// A little-endian `i32`.
    I32,
    /// A little-endian `u32`.
    U32,
    /// A little-endian `i64`.
    I64,
    /// A little-endian `u64`.
    U64,
    /// A little-endian `f32`, kept as its bits.
    F32,
    /// A little-endian `f64`, kept as its bits.
    F64,
    /// A narrow string: `u32` length and bytes.
    Narrow,
    /// A wide string: `u32` length in UTF-16 units and the units.
    Wide,
    /// A UUID as a wide string (36 lowercase dashed characters as Fusion writes it).
    Uuid,
    /// A strong reference.
    Strong,
    /// A passive reference.
    Passive,
    /// A value type: its members at the version the type table records for it.
    Value(&'static str),
    /// A collection (vector, list or set): `u32` count, then the elements.
    Seq(&'static Encoding),
    /// A map: `u32` count, then each key followed by its value, in stored order.
    Pairs(&'static Encoding, &'static Encoding),
    /// An optional value: `u32` count (0 or 1), then the value when the count is 1.
    Optional(&'static Encoding),
    /// A pair: the first value, then the second.
    Pair(&'static Encoding, &'static Encoding),
    /// Several values back to back, with no header.
    Struct(&'static [Encoding]),
    /// A geometry array: `i32` length, `i32` capacity, `i32` growth step, then `length`
    /// elements.
    Array(&'static Encoding),
    /// A flag byte, followed by the value when the flag is not 0.
    IfSet(&'static Encoding),
    /// A flag byte, followed by the value when the flag is 0.
    IfClear(&'static Encoding),
    /// A 3-D geometry entity: its `i32` kind, then the kind's fields ([`GeKind`]).
    Entity3d,
    /// The fit data of a 2-D NURBS curve: a geometry array of fit points and, when it holds
    /// any, the start and end tangents, each a flag byte and a 2-D vector when the flag is set.
    FitData2d,
    /// A topology-tracking recipe ([`crate::recipe`]). The value is the recipe version when the
    /// type's schema version implies one, or `None` when the recipe stores it first.
    Recipe(Option<i32>),
    /// The tags of a sketch profile's edges ([`crate::recipe`]).
    ProfileEdgeTags,
}

/// The fields of the 3-D geometry entities a stream can hold ([`Encoding::Entity3d`]), by kind.
#[must_use]
pub fn entity3d_fields(kind: i32) -> Option<&'static Encoding> {
    Some(match kind {
        5 => &geometry::POINT_3D,
        7 => &geometry::POINT_ON_CURVE_3D,
        9 | 0x19 => &geometry::PLANE,
        0xb => &geometry::CIRCULAR_ARC_3D,
        0x11 => &geometry::ELLIPTICAL_ARC_3D,
        0x13 | 0x1b => &geometry::LINE_3D,
        0x17 => &geometry::LINE_SEGMENT_3D,
        0x28 => &geometry::POLYLINE_3D,
        0x29 => &geometry::AUGMENTED_POLYLINE_3D,
        0x2a => &geometry::NURBS_CURVE_3D,
        0x2c => &geometry::CUBIC_SPLINE_3D,
        0x2f => &geometry::COMPOSITE_CURVE_3D,
        0x40 => &geometry::OFFSET_CURVE_3D,
        _ => return None,
    })
}

/// The fixed layouts of the geometry values.
pub mod geometry {
    use super::Encoding as E;

    const D: E = E::F64;
    /// A 2-D point or vector.
    pub const XY: E = E::Struct(&[D, D]);
    /// A 3-D point or vector.
    pub const XYZ: E = E::Struct(&[D, D, D]);
    /// A 3-D point.
    pub const POINT_3D: E = XYZ;
    /// A 3x3 matrix, row by row.
    pub const MATRIX_2D: E = E::Struct(&[D, D, D, D, D, D, D, D, D]);
    /// A 4x4 matrix, row by row.
    pub const MATRIX_3D: E = E::Struct(&[D, D, D, D, D, D, D, D, D, D, D, D, D, D, D, D]);
    /// An unbounded or bounded line: a point and a direction.
    pub const LINE_3D: E = E::Struct(&[XYZ, XYZ]);
    /// A line segment: its start and the vector to its end.
    pub const LINE_SEGMENT_3D: E = LINE_3D;
    /// A plane: a flag, its origin and two axes.
    pub const PLANE: E = E::Struct(&[E::Bool, XYZ, XYZ, XYZ]);
    /// A circular arc: centre, normal, reference axis, radius, start and end angles.
    pub const CIRCULAR_ARC_3D: E = E::Struct(&[XYZ, XYZ, XYZ, D, D, D]);
    /// A 2-D circular arc: centre, reference axis, radius, start and end angles, and
    /// whether it runs clockwise.
    pub const CIRCULAR_ARC_2D: E = E::Struct(&[XY, XY, D, D, D, E::Bool]);
    /// An elliptical arc: centre, major and minor axes, major and minor radii, start and end
    /// angles.
    pub const ELLIPTICAL_ARC_3D: E = E::Struct(&[XYZ, XYZ, XYZ, D, D, D, D]);
    /// A 2-D elliptical arc: centre, major and minor axes, major and minor radii, start and
    /// end angles.
    pub const ELLIPTICAL_ARC_2D: E = E::Struct(&[XY, XY, XY, D, D, D, D]);
    /// An interval: tolerance, whether bounded below and above, lower and upper bound.
    pub const INTERVAL: E = E::Struct(&[D, E::Bool, E::Bool, D, D]);
    /// A knot vector: tolerance, then the knots.
    pub const KNOTS: E = E::Struct(&[D, E::Array(&D)]);
    /// A 3-D NURBS curve: a flag, whether rational, the degree, knots, weights, control
    /// points and parameter interval.
    pub const NURBS_CURVE_3D: E = E::Struct(&[
        E::Bool,
        E::Bool,
        E::I32,
        KNOTS,
        E::Array(&D),
        E::Array(&XYZ),
        INTERVAL,
    ]);
    /// A 2-D NURBS curve: as the 3-D one with 2-D control points, then the fit data.
    pub const NURBS_CURVE_2D: E = E::Struct(&[
        E::Bool,
        E::Bool,
        E::I32,
        KNOTS,
        E::Array(&D),
        E::Array(&XY),
        INTERVAL,
        E::FitData2d,
    ]);
    /// A polyline: its points.
    pub const POLYLINE_3D: E = E::Array(&XYZ);
    /// An augmented polyline: knots, points and derivatives.
    pub const AUGMENTED_POLYLINE_3D: E = E::Struct(&[KNOTS, E::Array(&XYZ), E::Array(&XYZ)]);
    /// A cubic spline: whether periodic, knots, fit points and first derivatives.
    pub const CUBIC_SPLINE_3D: E = E::Struct(&[E::Bool, KNOTS, E::Array(&XYZ), E::Array(&XYZ)]);
    /// A composite curve: its curves.
    pub const COMPOSITE_CURVE_3D: E = E::Seq(&E::Entity3d);
    /// An offset curve: the base curve, the normal, the distance, the transform and a flag.
    pub const OFFSET_CURVE_3D: E = E::Struct(&[E::Entity3d, XYZ, D, MATRIX_3D, E::Bool]);
    /// A point on a curve: the parameter and the curve.
    pub const POINT_ON_CURVE_3D: E = E::Struct(&[D, E::Entity3d]);
}

/// One member of a member set.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Member {
    /// The member's name. The wire order is the ascending byte order of the names for the
    /// member sets taken from Fusion's registrations; for fixed layouts the names are this
    /// crate's own.
    pub name: &'static str,
    /// The object field the member is stored in, numbered per type; [`NAMED`] when the member
    /// has a name, which then identifies the field. Members of different versions with the same
    /// field carry the same value when a record is migrated.
    pub slot: u16,
    /// How the member is encoded.
    pub encoding: Encoding,
}

/// The [`Member::slot`] of a member whose name identifies its field.
pub const NAMED: u16 = u16::MAX;

impl Member {
    /// Whether `self` and `other` (of two versions of one type) are stored in the same field.
    #[must_use]
    pub fn same_field(&self, other: &Self) -> bool {
        if self.slot == NAMED || other.slot == NAMED {
            self.slot == other.slot && self.name == other.name
        } else {
            self.slot == other.slot
        }
    }
}

/// The member set of one version of a type, in wire order.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct VersionLayout {
    /// The schema version.
    pub version: u32,
    /// The saved members, in wire order.
    pub members: &'static [Member],
}

/// The persisted layout of a type at every version a reader accepts.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct TypeSchema {
    /// The type id.
    pub id: &'static str,
    /// The type whose members follow this type's own, if any.
    pub base: Option<&'static str>,
    /// One member set per version.
    pub versions: &'static [VersionLayout],
}

impl TypeSchema {
    /// The member set of `version`, when the schema has one.
    #[must_use]
    pub fn layout(&self, version: u32) -> Option<&'static [Member]> {
        self.versions
            .iter()
            .find(|v| v.version == version)
            .map(|v| v.members)
    }

    /// The field the member at `index` of the member set of `version` is stored in: the
    /// member's own slot, or for a named member of a fixed layout ([`NAMED`]), the slot of the
    /// member at the same position of the type's generated member set of that version, which
    /// lays out the same fields under their numbers. `None` for a named member without such a
    /// counterpart.
    #[must_use]
    pub fn slot_at(&self, version: u32, index: usize) -> Option<u16> {
        let layout = self.layout(version)?;
        let m = layout.get(index)?;
        if m.slot != NAMED {
            return Some(m.slot);
        }
        let g = crate::member_sets_generated::GENERATED;
        let s = &g[g
            .binary_search_by(|s| s.id.as_bytes().cmp(self.id.as_bytes()))
            .ok()?];
        let numbered = s.layout(version)?;
        let n = numbered.get(index)?;
        (numbered.len() == layout.len() && n.encoding == m.encoding).then_some(n.slot)
    }
}

/// A decoded value.
#[derive(Clone, Debug, PartialEq)]
pub enum Value {
    /// [`Encoding::Bool`].
    Bool(u8),
    /// [`Encoding::I8`].
    I8(i8),
    /// [`Encoding::U8`].
    U8(u8),
    /// [`Encoding::I16`].
    I16(i16),
    /// [`Encoding::U16`].
    U16(u16),
    /// [`Encoding::I32`].
    I32(i32),
    /// [`Encoding::U32`].
    U32(u32),
    /// [`Encoding::I64`].
    I64(i64),
    /// [`Encoding::U64`].
    U64(u64),
    /// [`Encoding::F32`], as its bits.
    F32(u32),
    /// [`Encoding::F64`], as its bits.
    F64(u64),
    /// [`Encoding::Narrow`].
    Narrow(NarrowString),
    /// [`Encoding::Wide`].
    Wide(WideString),
    /// [`Encoding::Uuid`].
    Uuid(WideString),
    /// [`Encoding::Strong`].
    Strong(Reference),
    /// [`Encoding::Passive`].
    Passive(Reference),
    /// [`Encoding::Value`].
    Object(Object),
    /// [`Encoding::Seq`].
    Seq(Vec<Value>),
    /// [`Encoding::Pairs`].
    Pairs(Vec<(Value, Value)>),
    /// [`Encoding::Optional`].
    Optional(Option<Box<Value>>),
    /// [`Encoding::Pair`].
    Pair(Box<Value>, Box<Value>),
    /// [`Encoding::Struct`].
    Record(Vec<Value>),
    /// [`Encoding::Array`]: the stored capacity and growth step, and the elements.
    Array {
        /// The capacity as stored.
        capacity: i32,
        /// The growth step as stored.
        grow: i32,
        /// The elements.
        items: Vec<Value>,
    },
    /// [`Encoding::IfSet`] and [`Encoding::IfClear`]: the flag byte as stored, and the value
    /// it guards when present.
    Flagged(u8, Option<Box<Value>>),
    /// [`Encoding::Entity3d`]: the kind and its fields.
    Entity(i32, Box<Value>),
    /// Bytes without a length of their own (their length is stored before them).
    Bytes(Vec<u8>),
    /// A list led by an `i32` count, kept as stored: a count below 1 holds no items.
    List(i32, Vec<Value>),
}

/// The members of one value of a type, at one version, followed by its base type's.
#[derive(Clone, Debug, PartialEq)]
pub struct Object {
    /// The type id.
    pub type_id: &'static str,
    /// The version the members were read at.
    pub version: u32,
    /// The members, in wire order.
    pub members: Vec<(&'static str, Value)>,
    /// The base type's part; none for a type without a base, or for a value of an older file
    /// whose type table records no parent for its type.
    pub base: Option<Box<Object>>,
}

impl Object {
    /// The value of the member called `name`, in this type's part or its base types'.
    #[must_use]
    pub fn get(&self, name: &str) -> Option<&Value> {
        self.members
            .iter()
            .find(|(n, _)| *n == name)
            .map(|(_, v)| v)
            .or_else(|| self.base.as_deref().and_then(|b| b.get(name)))
    }
}

/// What a segment's type table records for one type.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Listed<'a> {
    /// The version the writer used.
    pub version: u32,
    /// The parent the writer recorded; empty for none.
    pub parent: &'a [u8],
}

/// What a value is decoded against: the reference grammar and what the segment's type table
/// records.
#[derive(Clone, Copy)]
pub struct Context<'a> {
    /// The reference grammar.
    pub grammar: Grammar,
    /// What the segment's type table records for a type id, if it lists the type. A type it
    /// lists is read at the recorded version, followed by the part of the recorded parent (none
    /// when the parent is empty): value types of older files have no parent, and their values no
    /// base part. A type it does not list is read at its registered version, with its schema's
    /// base.
    pub types: &'a dyn Fn(&[u8]) -> Option<Listed<'a>>,
}

impl std::fmt::Debug for Context<'_> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Context")
            .field("grammar", &self.grammar)
            .finish_non_exhaustive()
    }
}

/// The schema of type `id`, when this crate knows its layout.
#[must_use]
pub fn schema(id: &[u8]) -> Option<&'static TypeSchema> {
    crate::member_sets::SCHEMAS
        .iter()
        .find(|s| s.id.as_bytes() == id)
        .or_else(|| {
            let g = crate::member_sets_generated::GENERATED;
            g.binary_search_by(|s| s.id.as_bytes().cmp(id))
                .ok()
                .map(|i| &g[i])
        })
}

fn unknown(id: &str, version: Option<u32>) -> F3dError {
    F3dError::invalid(
        BULK,
        None,
        match version {
            Some(v) => format!("type {id} has no known layout at version {v}"),
            None => format!("type {id} has no known layout"),
        },
    )
}

/// Read one value of type `id` from the start of `bytes`, at the version `cx` gives it, and
/// return it with the number of bytes it took.
///
/// # Errors
///
/// [`F3dError::Truncated`] when the bytes end inside it, and [`F3dError::Invalid`] for a type
/// (or a nested value type) whose layout at its version is not known.
pub fn decode_bytes(bytes: &[u8], id: &[u8], cx: Context<'_>) -> Result<(Object, usize)> {
    let mut r = Reader::new(bytes, BULK);
    let o = decode(&mut r, id, cx)?;
    Ok((o, r.pos()))
}

/// Read the members of one member set from the start of `bytes`, without the base type's
/// part, and return their values with the number of bytes they took.
///
/// # Errors
///
/// As [`decode_bytes`].
pub fn decode_members(
    bytes: &[u8],
    layout: &[Member],
    cx: Context<'_>,
) -> Result<(Vec<Value>, usize)> {
    let mut r = Reader::new(bytes, BULK);
    let mut out = Vec::with_capacity(layout.len());
    for m in layout {
        out.push(read(&mut r, &m.encoding, cx)?);
    }
    Ok((out, r.pos()))
}

/// Append the values of one member set, without the base type's part.
///
/// # Errors
///
/// As [`encode`].
pub fn encode_members(
    out: &mut Vec<u8>,
    layout: &[Member],
    values: &[Value],
    g: Grammar,
) -> Result<()> {
    if layout.len() != values.len() {
        return Err(F3dError::invalid(
            BULK,
            None,
            format!("{} values for {} members", values.len(), layout.len()),
        ));
    }
    for (m, v) in layout.iter().zip(values) {
        write(out, &m.encoding, v, g)?;
    }
    Ok(())
}

pub(crate) fn decode(r: &mut Reader<'_>, id: &[u8], cx: Context<'_>) -> Result<Object> {
    let lossy = || String::from_utf8_lossy(id).into_owned();
    let s = schema(id).ok_or_else(|| unknown(&lossy(), None))?;
    let id = s.id;
    let listed = (cx.types)(id.as_bytes());
    let version = listed
        .map(|l| l.version)
        .or_else(|| registered_version(id.as_bytes()))
        .ok_or_else(|| unknown(id, None))?;
    let layout = s
        .layout(version)
        .ok_or_else(|| unknown(id, Some(version)))?;
    let mut members = Vec::with_capacity(layout.len());
    for m in layout {
        members.push((m.name, read(r, &m.encoding, cx)?));
    }
    let base = match listed {
        Some(l) => (!l.parent.is_empty()).then_some(l.parent),
        None => s.base.map(str::as_bytes),
    };
    let base = match base {
        Some(b) => Some(Box::new(decode(r, b, cx)?)),
        None => None,
    };
    Ok(Object {
        type_id: id,
        version,
        members,
        base,
    })
}

fn read(r: &mut Reader<'_>, e: &Encoding, cx: Context<'_>) -> Result<Value> {
    let two = |r: &mut Reader<'_>| -> Result<[u8; 2]> { Ok([r.u8()?, r.u8()?]) };
    Ok(match *e {
        Encoding::Bool => Value::Bool(r.u8()?),
        Encoding::I8 => Value::I8(r.u8()? as i8),
        Encoding::U8 => Value::U8(r.u8()?),
        Encoding::I16 => Value::I16(i16::from_le_bytes(two(r)?)),
        Encoding::U16 => Value::U16(u16::from_le_bytes(two(r)?)),
        Encoding::I32 => Value::I32(r.u32()? as i32),
        Encoding::U32 => Value::U32(r.u32()?),
        Encoding::I64 => Value::I64(r.u64()? as i64),
        Encoding::U64 => Value::U64(r.u64()?),
        Encoding::F32 => Value::F32(r.u32()?),
        Encoding::F64 => Value::F64(r.u64()?),
        Encoding::Narrow => Value::Narrow(r.narrow()?),
        Encoding::Wide => Value::Wide(r.wide()?),
        Encoding::Uuid => Value::Uuid(r.wide()?),
        Encoding::Strong => Value::Strong(Reference::read(r, cx.grammar)?),
        Encoding::Passive => Value::Passive(Reference::read(r, cx.grammar)?),
        Encoding::Value(id) => Value::Object(decode(r, id.as_bytes(), cx)?),
        Encoding::Seq(el) => {
            let n = r.count(1)?;
            let mut v = Vec::with_capacity(n.min(4096));
            for _ in 0..n {
                v.push(read(r, el, cx)?);
            }
            Value::Seq(v)
        }
        Encoding::Pairs(k, val) => {
            let n = r.count(1)?;
            let mut v = Vec::with_capacity(n.min(4096));
            for _ in 0..n {
                let key = read(r, k, cx)?;
                v.push((key, read(r, val, cx)?));
            }
            Value::Pairs(v)
        }
        Encoding::Optional(el) => match r.u32()? {
            0 => Value::Optional(None),
            1 => Value::Optional(Some(Box::new(read(r, el, cx)?))),
            n => {
                return Err(F3dError::invalid(
                    BULK,
                    Some(r.pos() - 4),
                    format!("optional value count {n} (expected 0 or 1)"),
                ));
            }
        },
        Encoding::Pair(a, b) => {
            let first = read(r, a, cx)?;
            Value::Pair(Box::new(first), Box::new(read(r, b, cx)?))
        }
        Encoding::Struct(fields) => {
            let mut v = Vec::with_capacity(fields.len());
            for f in fields {
                v.push(read(r, f, cx)?);
            }
            Value::Record(v)
        }
        Encoding::Array(el) => {
            let at = r.pos();
            let len = r.u32()? as i32;
            let capacity = r.u32()? as i32;
            let grow = r.u32()? as i32;
            let n = usize::try_from(len)
                .map_err(|_| F3dError::invalid(BULK, Some(at), format!("array length {len}")))?;
            if n > r.remaining() {
                return Err(F3dError::invalid(
                    BULK,
                    Some(at),
                    format!("array length {len}"),
                ));
            }
            let mut items = Vec::with_capacity(n);
            for _ in 0..n {
                items.push(read(r, el, cx)?);
            }
            Value::Array {
                capacity,
                grow,
                items,
            }
        }
        Encoding::IfSet(el) | Encoding::IfClear(el) => {
            let flag = r.u8()?;
            let present = (flag != 0) == matches!(e, Encoding::IfSet(_));
            Value::Flagged(
                flag,
                if present {
                    Some(Box::new(read(r, el, cx)?))
                } else {
                    None
                },
            )
        }
        Encoding::Entity3d => {
            let at = r.pos();
            let kind = r.u32()? as i32;
            let fields = entity3d_fields(kind).ok_or_else(|| {
                F3dError::invalid(BULK, Some(at), format!("geometry entity kind {kind}"))
            })?;
            Value::Entity(kind, Box::new(read(r, fields, cx)?))
        }
        Encoding::FitData2d => {
            let points = read(r, &Encoding::Array(&geometry::XY), cx)?;
            let mut v = vec![points];
            if matches!(&v[0], Value::Array { items, .. } if !items.is_empty()) {
                let tangent = Encoding::IfSet(&geometry::XY);
                v.push(read(r, &tangent, cx)?);
                v.push(read(r, &tangent, cx)?);
            }
            Value::Record(v)
        }
        Encoding::Recipe(version) => crate::recipe::read_recipe(r, version)?,
        Encoding::ProfileEdgeTags => crate::recipe::read_profile_edge_tags(r)?,
    })
}

/// Append `object`, laid out by its type's member set at its version.
///
/// # Errors
///
/// [`F3dError::Invalid`] when the object does not match its type's layout (another member set,
/// a value of another encoding, a base part its type does not have), or a count or string is too
/// long.
pub fn encode(out: &mut Vec<u8>, object: &Object, g: Grammar) -> Result<()> {
    let s = schema(object.type_id.as_bytes()).ok_or_else(|| unknown(object.type_id, None))?;
    let layout = s
        .layout(object.version)
        .ok_or_else(|| unknown(object.type_id, Some(object.version)))?;
    let mismatch = |what: String| F3dError::invalid(BULK, None, what);
    if layout.len() != object.members.len()
        || layout
            .iter()
            .zip(&object.members)
            .any(|(m, (n, _))| m.name != *n)
    {
        return Err(mismatch(format!(
            "the members of {} do not match its version {} layout",
            object.type_id, object.version
        )));
    }
    for (m, (_, v)) in layout.iter().zip(&object.members) {
        write(out, &m.encoding, v, g)?;
    }
    // A value of an older file has no base part ([`Context::types`]) and is written back
    // without one.
    match (s.base, &object.base) {
        (Some(b), Some(part)) if part.type_id == b => encode(out, part, g),
        (_, None) => Ok(()),
        _ => Err(mismatch(format!(
            "the base part of {} does not match its type",
            object.type_id
        ))),
    }
}

fn write(out: &mut Vec<u8>, e: &Encoding, v: &Value, g: Grammar) -> Result<()> {
    match (*e, v) {
        (Encoding::Bool, Value::Bool(x)) | (Encoding::U8, Value::U8(x)) => out.push(*x),
        (Encoding::I8, Value::I8(x)) => out.push(*x as u8),
        (Encoding::I16, Value::I16(x)) => out.extend_from_slice(&x.to_le_bytes()),
        (Encoding::U16, Value::U16(x)) => out.extend_from_slice(&x.to_le_bytes()),
        (Encoding::I32, Value::I32(x)) => out.extend_from_slice(&x.to_le_bytes()),
        (Encoding::U32, Value::U32(x)) | (Encoding::F32, Value::F32(x)) => put_u32(out, *x),
        (Encoding::I64, Value::I64(x)) => out.extend_from_slice(&x.to_le_bytes()),
        (Encoding::U64, Value::U64(x)) | (Encoding::F64, Value::F64(x)) => put_u64(out, *x),
        (Encoding::Narrow, Value::Narrow(s)) => put_narrow(out, s, BULK)?,
        (Encoding::Wide, Value::Wide(s)) | (Encoding::Uuid, Value::Uuid(s)) => {
            put_wide(out, s, BULK)?;
        }
        (Encoding::Strong, Value::Strong(r)) | (Encoding::Passive, Value::Passive(r)) => {
            r.write(out, g)?;
        }
        (Encoding::Value(id), Value::Object(o)) if o.type_id == id => encode(out, o, g)?,
        (Encoding::Seq(el), Value::Seq(items)) => {
            put_count(out, items.len(), BULK)?;
            for item in items {
                write(out, el, item, g)?;
            }
        }
        (Encoding::Pairs(k, val), Value::Pairs(items)) => {
            put_count(out, items.len(), BULK)?;
            for (key, value) in items {
                write(out, k, key, g)?;
                write(out, val, value, g)?;
            }
        }
        (Encoding::Optional(el), Value::Optional(item)) => match item {
            None => put_u32(out, 0),
            Some(x) => {
                put_u32(out, 1);
                write(out, el, x, g)?;
            }
        },
        (Encoding::Pair(a, b), Value::Pair(x, y)) => {
            write(out, a, x, g)?;
            write(out, b, y, g)?;
        }
        (Encoding::Struct(fields), Value::Record(items)) if fields.len() == items.len() => {
            for (f, item) in fields.iter().zip(items) {
                write(out, f, item, g)?;
            }
        }
        (
            Encoding::Array(el),
            Value::Array {
                capacity,
                grow,
                items,
            },
        ) => {
            let len = i32::try_from(items.len()).map_err(|_| {
                F3dError::invalid(BULK, None, format!("{} array elements", items.len()))
            })?;
            for x in [len, *capacity, *grow] {
                out.extend_from_slice(&x.to_le_bytes());
            }
            for item in items {
                write(out, el, item, g)?;
            }
        }
        (Encoding::IfSet(el) | Encoding::IfClear(el), Value::Flagged(flag, item))
            if ((*flag != 0) == matches!(e, Encoding::IfSet(_))) == item.is_some() =>
        {
            out.push(*flag);
            if let Some(x) = item {
                write(out, el, x, g)?;
            }
        }
        (Encoding::Entity3d, Value::Entity(kind, fields)) => {
            let layout = entity3d_fields(*kind).ok_or_else(|| {
                F3dError::invalid(BULK, None, format!("geometry entity kind {kind}"))
            })?;
            out.extend_from_slice(&kind.to_le_bytes());
            write(out, layout, fields, g)?;
        }
        (Encoding::FitData2d, Value::Record(items)) => {
            let Some((points, tangents)) = items.split_first() else {
                return Err(F3dError::invalid(BULK, None, "empty fit data".to_owned()));
            };
            let has_points = matches!(points, Value::Array { items, .. } if !items.is_empty());
            if tangents.len() != if has_points { 2 } else { 0 } {
                return Err(F3dError::invalid(
                    BULK,
                    None,
                    "fit data tangents do not match its points".to_owned(),
                ));
            }
            write(out, &Encoding::Array(&geometry::XY), points, g)?;
            for t in tangents {
                write(out, &Encoding::IfSet(&geometry::XY), t, g)?;
            }
        }
        (Encoding::Recipe(version), v) => crate::recipe::write_recipe(out, version, v)?,
        (Encoding::ProfileEdgeTags, v) => crate::recipe::write_profile_edge_tags(out, v)?,
        (e, v) => {
            return Err(F3dError::invalid(
                BULK,
                None,
                format!("a {v:?} value where the layout has {e:?}"),
            ));
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::registry::REGISTERED_TYPES;

    /// Every registered type has a member set at every version up to its registered one, so
    /// a record of any type at any version Fusion 2707 loads can be decoded.
    #[test]
    fn every_registered_type_has_every_version() {
        let mut gaps = Vec::new();
        for t in &REGISTERED_TYPES {
            let (id, current) = (t.id, t.version);
            match schema(id.as_bytes()) {
                None => gaps.push(format!("{id}: no schema")),
                Some(s) => {
                    for v in 0..=current {
                        if s.layout(v).is_none() {
                            gaps.push(format!("{id}: no layout at version {v}"));
                        }
                    }
                }
            }
        }
        assert!(
            gaps.is_empty(),
            "{} gaps: {:?}",
            gaps.len(),
            &gaps[..gaps.len().min(20)]
        );
    }

    /// The generated member sets are sorted by id bytes, so lookups can bisect them.
    #[test]
    fn the_generated_table_is_sorted() {
        let g = crate::member_sets_generated::GENERATED;
        assert!(
            g.windows(2)
                .all(|w| w[0].id.as_bytes() < w[1].id.as_bytes())
        );
    }
}
