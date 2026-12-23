//! Member sets: how the members of an object or a value are laid out on the wire at each schema
//! version of its type.
//!
//! A type's members are written in ascending byte order of their names (upper case before
//! lower case), each in its own encoding ([`Encoding`]), with no header, count or separator;
//! the members of the type's base type follow ([`TypeSchema::base`]). Which member set applies
//! is chosen by the version the segment's type table records for the type, so a reader keeps
//! one member set per version. A value type nested in another value is laid out the same way,
//! at its own recorded version.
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
}

/// One member of a member set.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Member {
    /// The member's name. The wire order is the ascending byte order of the names for the
    /// member sets taken from Fusion's registrations; for fixed layouts the names are this
    /// crate's own.
    pub name: &'static str,
    /// How the member is encoded.
    pub encoding: Encoding,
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
    /// The base type's part.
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

/// What a value is decoded against: the reference grammar and the versions the segment's type
/// table records.
#[derive(Clone, Copy)]
pub struct Context<'a> {
    /// The reference grammar.
    pub grammar: Grammar,
    /// The version the segment's type table records for a type id, if any. A type without one
    /// is read at its registered version.
    pub versions: &'a dyn Fn(&[u8]) -> Option<u32>,
}

impl std::fmt::Debug for Context<'_> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Context")
            .field("grammar", &self.grammar)
            .finish_non_exhaustive()
    }
}

impl Context<'_> {
    fn version_of(&self, id: &str) -> Option<u32> {
        (self.versions)(id.as_bytes()).or_else(|| registered_version(id.as_bytes()))
    }
}

/// The schema of type `id`, when this crate knows its layout.
#[must_use]
pub fn schema(id: &[u8]) -> Option<&'static TypeSchema> {
    crate::member_sets::SCHEMAS
        .iter()
        .find(|s| s.id.as_bytes() == id)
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

pub(crate) fn decode(r: &mut Reader<'_>, id: &[u8], cx: Context<'_>) -> Result<Object> {
    let lossy = || String::from_utf8_lossy(id).into_owned();
    let s = schema(id).ok_or_else(|| unknown(&lossy(), None))?;
    let id = s.id;
    let version = cx.version_of(id).ok_or_else(|| unknown(id, None))?;
    let layout = s
        .layout(version)
        .ok_or_else(|| unknown(id, Some(version)))?;
    let mut members = Vec::with_capacity(layout.len());
    for m in layout {
        members.push((m.name, read(r, &m.encoding, cx)?));
    }
    let base = match s.base {
        Some(b) => Some(Box::new(decode(r, b.as_bytes(), cx)?)),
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
    })
}

/// Append `object`, laid out by its type's member set at its version.
///
/// # Errors
///
/// [`F3dError::Invalid`] when the object does not match its type's layout (another member set,
/// a value of another encoding, a missing or extra base part), or a count or string is too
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
    match (s.base, &object.base) {
        (Some(b), Some(part)) if part.type_id == b => encode(out, part, g),
        (None, None) => Ok(()),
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
