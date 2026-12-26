//! Topology-tracking values with their own layouts: recipes, which say how a face, edge, vertex
//! or body was made, and the tags of a sketch profile's edges.
//!
//! Every number is little-endian; counts are `i32`, and a count below 1 holds no items.
//!
//! A recipe ([`read_recipe`]) is laid out as:
//!
//! 1. its version (`i32`), unless the schema version of its type implies it (schema version
//!    0 implies recipe version 0, schema version 1 implies 2);
//! 2. two lists of tag infos; a tag info is a list of tag data, and a tag datum is a byte
//!    string (`i32` length, then the bytes), an `i32`, a list of `i32`, and, from recipe
//!    version 3, one more `i32`;
//! 3. the name of its data kind as a byte string;
//! 4. the data of that kind ([`RecipeKind`]); a name that names no kind has no data.
//!
//! The kinds nest: an edge holds face and vertex data, a vertex holds face and edge data, a
//! bounded face holds edge data.

use crate::codec::Reader;
use crate::error::{F3dError, Result};
use crate::members::Value;

const BULK: &str = "BulkStream.dat";

/// The kinds of recipe data, by the name a recipe stores.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RecipeKind {
    /// `body_recipe_data`: two `i32`.
    Body,
    /// `face_recipe_data`: as a body.
    Face,
    /// `edge_recipe_data`: two `i32`, a list of face data, a list of vertex data and, from
    /// recipe version 1, an `i32`.
    Edge,
    /// `vertex_recipe_data`: an `i32`, a list of face data, a list of edge data, and a list of
    /// entries, each an `i32` key and seven `i32`.
    Vertex,
    /// `bounded_face_recipe_data`: as a body, then a list of edge data.
    BoundedFace,
}

impl RecipeKind {
    /// The kind a stored name names.
    #[must_use]
    pub fn from_name(name: &[u8]) -> Option<Self> {
        Some(match name {
            b"body_recipe_data" => Self::Body,
            b"face_recipe_data" => Self::Face,
            b"edge_recipe_data" => Self::Edge,
            b"vertex_recipe_data" => Self::Vertex,
            b"bounded_face_recipe_data" => Self::BoundedFace,
            _ => return None,
        })
    }
}

fn i32_(r: &mut Reader<'_>) -> Result<i32> {
    Ok(r.u32()? as i32)
}

fn list(
    r: &mut Reader<'_>,
    mut item: impl FnMut(&mut Reader<'_>) -> Result<Value>,
) -> Result<Value> {
    let at = r.pos();
    let n = i32_(r)?;
    let len = usize::try_from(n.max(0)).unwrap_or(0);
    // Every item takes at least four bytes.
    if len > r.remaining() / 4 + 1 {
        return Err(F3dError::invalid(BULK, Some(at), format!("list count {n}")));
    }
    let mut items = Vec::with_capacity(len.min(4096));
    for _ in 0..len {
        items.push(item(r)?);
    }
    Ok(Value::List(n, items))
}

fn bytes(r: &mut Reader<'_>) -> Result<Value> {
    let at = r.pos();
    let n = i32_(r)?;
    let len = usize::try_from(n)
        .map_err(|_| F3dError::invalid(BULK, Some(at), format!("byte string length {n}")))?;
    Ok(Value::Bytes(r.bytes(len)?.to_vec()))
}

fn ints(r: &mut Reader<'_>, n: usize) -> Result<Value> {
    let mut v = Vec::with_capacity(n);
    for _ in 0..n {
        v.push(Value::I32(i32_(r)?));
    }
    Ok(Value::Record(v))
}

fn tag_datum(r: &mut Reader<'_>, version: i32) -> Result<Value> {
    let mut v = vec![
        bytes(r)?,
        Value::I32(i32_(r)?),
        list(r, |r| Ok(Value::I32(i32_(r)?)))?,
    ];
    if version > 2 {
        v.push(Value::I32(i32_(r)?));
    }
    Ok(Value::Record(v))
}

fn tag_info(r: &mut Reader<'_>, version: i32) -> Result<Value> {
    list(r, |r| tag_datum(r, version))
}

fn kind(r: &mut Reader<'_>, k: RecipeKind, version: i32) -> Result<Value> {
    Ok(match k {
        RecipeKind::Body | RecipeKind::Face => ints(r, 2)?,
        RecipeKind::Edge => {
            let mut v = vec![Value::I32(i32_(r)?), Value::I32(i32_(r)?)];
            v.push(list(r, |r| ints(r, 2))?);
            v.push(list(r, |r| kind(r, RecipeKind::Vertex, version))?);
            if version != 0 {
                v.push(Value::I32(i32_(r)?));
            }
            Value::Record(v)
        }
        RecipeKind::Vertex => Value::Record(vec![
            Value::I32(i32_(r)?),
            list(r, |r| ints(r, 2))?,
            list(r, |r| kind(r, RecipeKind::Edge, version))?,
            list(r, |r| ints(r, 8))?,
        ]),
        RecipeKind::BoundedFace => Value::Record(vec![
            Value::I32(i32_(r)?),
            Value::I32(i32_(r)?),
            list(r, |r| kind(r, RecipeKind::Edge, version))?,
        ]),
    })
}

/// Read a recipe; `version` is the version the schema implies, or `None` to read it.
pub(crate) fn read_recipe(r: &mut Reader<'_>, version: Option<i32>) -> Result<Value> {
    let mut v = Vec::with_capacity(5);
    let version = match version {
        Some(x) => x,
        None => {
            let x = i32_(r)?;
            v.push(Value::I32(x));
            x
        }
    };
    v.push(list(r, |r| tag_info(r, version))?);
    v.push(list(r, |r| tag_info(r, version))?);
    let name = bytes(r)?;
    let k = match &name {
        Value::Bytes(b) => RecipeKind::from_name(b),
        _ => None,
    };
    v.push(name);
    if let Some(k) = k {
        v.push(kind(r, k, version)?);
    }
    Ok(Value::Record(v))
}

/// Read the tags of a sketch profile's edges: an `i32`, a list of edge entries, and two sets
/// of `u64` ids, each a `u32` count and the ids. An edge entry is its kind (`i32`), two `u64`,
/// three `u32` and, when its kind is above 1, one more `u64`.
pub(crate) fn read_profile_edge_tags(r: &mut Reader<'_>) -> Result<Value> {
    let head = i32_(r)?;
    let edges = list(r, |r| {
        let kind = i32_(r)?;
        let mut v = vec![
            Value::I32(kind),
            Value::U64(r.u64()?),
            Value::U64(r.u64()?),
            Value::U32(r.u32()?),
            Value::U32(r.u32()?),
            Value::U32(r.u32()?),
        ];
        if kind > 1 {
            v.push(Value::U64(r.u64()?));
        }
        Ok(Value::Record(v))
    })?;
    let ids = |r: &mut Reader<'_>| list(r, |r| Ok(Value::U64(r.u64()?)));
    Ok(Value::Record(vec![
        Value::I32(head),
        edges,
        ids(r)?,
        ids(r)?,
    ]))
}

fn bad(what: &str) -> F3dError {
    F3dError::invalid(BULK, None, format!("{what} does not match its layout"))
}

fn put_i32(out: &mut Vec<u8>, x: i32) {
    out.extend_from_slice(&x.to_le_bytes());
}

/// Write a value as its encoding's numbers: `I32`, `U32`, `U64`, `Bytes` (with an `i32`
/// length), `List` (with its stored count) and `Record` (its fields in order).
fn put(out: &mut Vec<u8>, v: &Value) -> Result<()> {
    match v {
        Value::I32(x) => put_i32(out, *x),
        Value::U32(x) => out.extend_from_slice(&x.to_le_bytes()),
        Value::U64(x) => out.extend_from_slice(&x.to_le_bytes()),
        Value::Bytes(b) => {
            let n = i32::try_from(b.len()).map_err(|_| bad("a byte string"))?;
            put_i32(out, n);
            out.extend_from_slice(b);
        }
        Value::List(n, items) => {
            if usize::try_from((*n).max(0)).ok() != Some(items.len()) {
                return Err(bad("a list"));
            }
            put_i32(out, *n);
            for item in items {
                put(out, item)?;
            }
        }
        Value::Record(fields) => {
            for f in fields {
                put(out, f)?;
            }
        }
        _ => return Err(bad("a recipe value")),
    }
    Ok(())
}

/// Write a recipe read by [`read_recipe`].
pub(crate) fn write_recipe(out: &mut Vec<u8>, version: Option<i32>, v: &Value) -> Result<()> {
    let Value::Record(fields) = v else {
        return Err(bad("a recipe"));
    };
    let fields_without_version = if version.is_some() { 3 } else { 4 };
    if fields.len() != fields_without_version && fields.len() != fields_without_version + 1 {
        return Err(bad("a recipe"));
    }
    put(out, v)
}

/// Write the tags read by [`read_profile_edge_tags`].
pub(crate) fn write_profile_edge_tags(out: &mut Vec<u8>, v: &Value) -> Result<()> {
    match v {
        Value::Record(fields) if fields.len() == 4 => put(out, v),
        _ => Err(bad("profile edge tags")),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn edge(kind: i32, extra: bool) -> Vec<u8> {
        let mut b = kind.to_le_bytes().to_vec();
        b.extend_from_slice(&[1; 16]);
        b.extend_from_slice(&[2; 12]);
        if extra {
            b.extend_from_slice(&[3; 8]);
        }
        b
    }

    /// An edge entry carries its last `u64` only when its kind is above 1, whatever the
    /// leading value says.
    #[test]
    fn profile_edge_entries_follow_their_kind() {
        let mut b = 0i32.to_le_bytes().to_vec();
        b.extend_from_slice(&2i32.to_le_bytes());
        b.extend_from_slice(&edge(1, false));
        b.extend_from_slice(&edge(3, true));
        b.extend_from_slice(&1u32.to_le_bytes());
        b.extend_from_slice(&7u64.to_le_bytes());
        b.extend_from_slice(&0u32.to_le_bytes());
        let mut r = Reader::new(&b, BULK);
        let v = read_profile_edge_tags(&mut r).unwrap();
        assert_eq!(r.pos(), b.len());
        let mut out = Vec::new();
        write_profile_edge_tags(&mut out, &v).unwrap();
        assert_eq!(out, b);
    }

    /// A recipe whose schema version implies its own version stores none; the data of its kind
    /// follows its name.
    #[test]
    fn recipes_round_trip() {
        let mut b = Vec::new();
        b.extend_from_slice(&0i32.to_le_bytes()); // no tag infos
        b.extend_from_slice(&0i32.to_le_bytes());
        b.extend_from_slice(&16i32.to_le_bytes());
        b.extend_from_slice(b"face_recipe_data");
        b.extend_from_slice(&5i32.to_le_bytes());
        b.extend_from_slice(&6i32.to_le_bytes());
        let mut r = Reader::new(&b, BULK);
        let v = read_recipe(&mut r, Some(2)).unwrap();
        assert_eq!(r.pos(), b.len());
        let mut out = Vec::new();
        write_recipe(&mut out, Some(2), &v).unwrap();
        assert_eq!(out, b);
        // A name that names no kind has no data.
        assert_eq!(RecipeKind::from_name(b"other"), None);
    }
}
