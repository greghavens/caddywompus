//! `MetaStream.dat`: the header, type table, root list, object indexes and next-id trailer of
//! one design segment.
//!
//! Layout:
//!
//! 1. header ([`MetaHeader`]);
//! 2. type table: `u32` count, then per type its id, parent id, schema version, owning module
//!    and the ascending ids of its objects ([`TypeEntry`]);
//! 3. root objects: `u32` count, then ascending object ids;
//! 4. primary index: `u32` count, then (object id, offset of its record in `BulkStream.dat`)
//!    pairs sorted by id;
//! 5. secondary index: same form; for some objects, the offset of the embedded base section
//!    inside their record (see [`crate::schema`]);
//! 6. trailer: the next object id to allocate.

use std::collections::HashMap;

use crate::codec::{
    NarrowString, Reader, WideString, put_count, put_narrow, put_u32, put_u64, put_wide,
};
use crate::error::{F3dError, Result};

const META: &str = "MetaStream.dat";

/// The nil GUID stored as the segment GUID of every design stream.
pub const NIL_GUID: &str = "00000000-0000-0000-0000-000000000000";
/// First header constant (4 in every known stream; meaning not known).
pub const HEADER_CONSTANT_A: u32 = 4;
/// Second header constant (1 in every known stream; meaning not known).
pub const HEADER_CONSTANT_B: u32 = 1;
/// Type id of the root of the type hierarchy, the base entity type.
pub const BASE_ENTITY_TYPE: &str = "98542EB9-A4F2-4137-A808-DBB5B3CD6159";

/// The header of `MetaStream.dat`.
#[derive(Clone, Debug, PartialEq, Eq, Hash)]
pub struct MetaHeader {
    /// Segment name (`Design`).
    pub segment_name: NarrowString,
    /// Reserved word after the name (0).
    pub reserved_a: u32,
    /// Segment GUID ([`NIL_GUID`] in every known stream).
    pub segment_guid: WideString,
    /// Build stamp of the saving application (same as the document manifest's).
    pub build_stamp: u32,
    /// [`HEADER_CONSTANT_A`].
    pub constant_a: u32,
    /// Segment type (`Design`).
    pub segment_type: NarrowString,
    /// Reserved word (0).
    pub reserved_b: u32,
    /// [`HEADER_CONSTANT_B`].
    pub constant_b: u32,
    /// Reserved word (0).
    pub reserved_c: u32,
}

impl MetaHeader {
    /// The header of a design segment written with `build_stamp`.
    #[must_use]
    pub fn design(build_stamp: u32) -> Self {
        Self {
            segment_name: crate::manifest::DESIGN_SEGMENT.into(),
            reserved_a: 0,
            segment_guid: NIL_GUID.into(),
            build_stamp,
            constant_a: HEADER_CONSTANT_A,
            segment_type: crate::manifest::DESIGN_SEGMENT.into(),
            reserved_b: 0,
            constant_b: HEADER_CONSTANT_B,
            reserved_c: 0,
        }
    }
}

/// One entry of the type table.
#[derive(Clone, Debug, Default, PartialEq, Eq, Hash)]
pub struct TypeEntry {
    /// Type id: GUID text kept byte for byte (case and malformations included).
    pub id: NarrowString,
    /// Parent type id; empty for a root of the hierarchy.
    pub parent: NarrowString,
    /// The schema version the writer used for this type.
    pub version: u32,
    /// Identifier of the module that owns the type (for example `Fusion`), or empty.
    pub module: NarrowString,
    /// Ids of the objects of this concrete type, strictly ascending.
    pub objects: Vec<u64>,
}

/// One entry of the primary or secondary index.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct IndexEntry {
    /// Object id.
    pub id: u64,
    /// Byte offset in `BulkStream.dat`.
    pub offset: u64,
}

/// A parsed `MetaStream.dat`.
#[derive(Clone, Debug, PartialEq, Eq, Hash)]
pub struct MetaStream {
    /// The header.
    pub header: MetaHeader,
    /// The type table. Record tags in `BulkStream.dat` are indexes into it, so its order
    /// matters.
    pub types: Vec<TypeEntry>,
    /// Ids of the root objects, ascending.
    pub roots: Vec<u64>,
    /// Where each object's record starts, sorted by id.
    pub primary: Vec<IndexEntry>,
    /// Where the embedded base section of some objects' records starts, sorted by id.
    pub secondary: Vec<IndexEntry>,
    /// The id the writer would allocate next.
    pub next_object_id: u64,
}

fn read_index(r: &mut Reader<'_>) -> Result<Vec<IndexEntry>> {
    let n = r.count(16)?;
    let mut out = Vec::with_capacity(n);
    for _ in 0..n {
        out.push(IndexEntry {
            id: r.u64()?,
            offset: r.u64()?,
        });
    }
    Ok(out)
}

fn write_index(out: &mut Vec<u8>, index: &[IndexEntry]) -> Result<()> {
    put_count(out, index.len(), META)?;
    for e in index {
        put_u64(out, e.id);
        put_u64(out, e.offset);
    }
    Ok(())
}

impl MetaStream {
    /// Parse a whole `MetaStream.dat`. Only the encoding is checked here; see
    /// [`crate::Design::check`] for the consistency rules.
    ///
    /// # Errors
    ///
    /// [`F3dError::Truncated`] or [`F3dError::TrailingData`].
    pub fn parse(data: &[u8]) -> Result<Self> {
        let mut r = Reader::new(data, META);
        let header = MetaHeader {
            segment_name: r.narrow()?,
            reserved_a: r.u32()?,
            segment_guid: r.wide()?,
            build_stamp: r.u32()?,
            constant_a: r.u32()?,
            segment_type: r.narrow()?,
            reserved_b: r.u32()?,
            constant_b: r.u32()?,
            reserved_c: r.u32()?,
        };
        let n = r.count(20)?;
        let mut types = Vec::with_capacity(n);
        for _ in 0..n {
            let id = r.narrow()?;
            let parent = r.narrow()?;
            let version = r.u32()?;
            let module = r.narrow()?;
            let count = r.count(8)?;
            let mut objects = Vec::with_capacity(count);
            for _ in 0..count {
                objects.push(r.u64()?);
            }
            types.push(TypeEntry {
                id,
                parent,
                version,
                module,
                objects,
            });
        }
        let n = r.count(8)?;
        let mut roots = Vec::with_capacity(n);
        for _ in 0..n {
            roots.push(r.u64()?);
        }
        let primary = read_index(&mut r)?;
        let secondary = read_index(&mut r)?;
        let next_object_id = r.u64()?;
        r.finish()?;
        Ok(Self {
            header,
            types,
            roots,
            primary,
            secondary,
            next_object_id,
        })
    }

    /// Number of bytes [`Self::write`] produces.
    #[must_use]
    pub fn encoded_len(&self) -> usize {
        let h = &self.header;
        let header = h.segment_name.encoded_len()
            + h.segment_guid.encoded_len()
            + h.segment_type.encoded_len()
            + 4 * 6;
        let types: usize = self
            .types
            .iter()
            .map(|t| {
                t.id.encoded_len()
                    + t.parent.encoded_len()
                    + t.module.encoded_len()
                    + 8
                    + 8 * t.objects.len()
            })
            .sum();
        header
            + 4
            + types
            + 4
            + 8 * self.roots.len()
            + 4
            + 16 * self.primary.len()
            + 4
            + 16 * self.secondary.len()
            + 8
    }

    /// Append the encoded stream to `out`.
    ///
    /// # Errors
    ///
    /// [`F3dError::Invalid`] when a count does not fit in 32 bits.
    pub fn write(&self, out: &mut Vec<u8>) -> Result<()> {
        out.reserve(self.encoded_len());
        let h = &self.header;
        put_narrow(out, &h.segment_name, META)?;
        put_u32(out, h.reserved_a);
        put_wide(out, &h.segment_guid, META)?;
        put_u32(out, h.build_stamp);
        put_u32(out, h.constant_a);
        put_narrow(out, &h.segment_type, META)?;
        put_u32(out, h.reserved_b);
        put_u32(out, h.constant_b);
        put_u32(out, h.reserved_c);
        put_count(out, self.types.len(), META)?;
        for t in &self.types {
            put_narrow(out, &t.id, META)?;
            put_narrow(out, &t.parent, META)?;
            put_u32(out, t.version);
            put_narrow(out, &t.module, META)?;
            put_count(out, t.objects.len(), META)?;
            for &id in &t.objects {
                put_u64(out, id);
            }
        }
        put_count(out, self.roots.len(), META)?;
        for &id in &self.roots {
            put_u64(out, id);
        }
        write_index(out, &self.primary)?;
        write_index(out, &self.secondary)?;
        put_u64(out, self.next_object_id);
        Ok(())
    }

    /// The encoded stream.
    ///
    /// # Errors
    ///
    /// As [`Self::write`].
    pub fn to_vec(&self) -> Result<Vec<u8>> {
        let mut out = Vec::with_capacity(self.encoded_len());
        self.write(&mut out)?;
        Ok(out)
    }

    /// Index of the type with id `id` (byte comparison).
    #[must_use]
    pub fn type_index(&self, id: &[u8]) -> Option<usize> {
        self.types.iter().position(|t| t.id.as_bytes() == id)
    }

    /// The type hierarchy view of the table.
    ///
    /// # Errors
    ///
    /// [`F3dError::Invalid`] when a type id is listed twice.
    pub fn hierarchy(&self) -> Result<TypeHierarchy> {
        TypeHierarchy::new(&self.types)
    }

    /// The position of object `id` in the primary index.
    #[must_use]
    pub fn primary_position(&self, id: u64) -> Option<usize> {
        self.primary.binary_search_by_key(&id, |e| e.id).ok()
    }

    /// The secondary-index entry of object `id`.
    #[must_use]
    pub fn secondary_entry(&self, id: u64) -> Option<IndexEntry> {
        self.secondary
            .binary_search_by_key(&id, |e| e.id)
            .ok()
            .map(|i| self.secondary[i])
    }

    /// For every object id in the type table, the index of its type.
    ///
    /// # Errors
    ///
    /// [`F3dError::Invalid`] when an id is listed under two types.
    pub fn object_types(&self) -> Result<HashMap<u64, usize>> {
        let total = self.types.iter().map(|t| t.objects.len()).sum();
        let mut map = HashMap::with_capacity(total);
        for (i, t) in self.types.iter().enumerate() {
            for &id in &t.objects {
                if map.insert(id, i).is_some() {
                    return Err(F3dError::invalid(
                        META,
                        None,
                        format!("object {id} is listed under two types"),
                    ));
                }
            }
        }
        Ok(map)
    }
}

/// Parent links of a type table, resolved to indexes.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct TypeHierarchy {
    parents: Vec<Option<usize>>,
    dangling: Vec<usize>,
    cyclic: Vec<usize>,
}

/// The types whose chain of parents runs into a loop (in a loop or leading to one), ascending.
fn find_cyclic(parents: &[Option<usize>]) -> Vec<usize> {
    #[derive(Clone, Copy, PartialEq, Eq)]
    enum State {
        Unvisited,
        OnPath,
        Acyclic,
        Cyclic,
    }
    let mut state = vec![State::Unvisited; parents.len()];
    let mut path = Vec::new();
    for start in 0..parents.len() {
        let mut current = Some(start);
        // Walk up until reaching a type whose fate is known, the top, or the walk itself.
        let outcome = loop {
            let Some(i) = current else {
                break State::Acyclic;
            };
            match state[i] {
                State::Unvisited => {
                    state[i] = State::OnPath;
                    path.push(i);
                    current = parents[i];
                }
                State::OnPath => break State::Cyclic,
                known => break known,
            }
        };
        for i in path.drain(..) {
            state[i] = outcome;
        }
    }
    (0..parents.len())
        .filter(|&i| state[i] == State::Cyclic)
        .collect()
}

impl TypeHierarchy {
    /// Resolve the parent ids of `types`.
    ///
    /// # Errors
    ///
    /// [`F3dError::Invalid`] when a type id is listed twice.
    pub fn new(types: &[TypeEntry]) -> Result<Self> {
        let mut by_id: HashMap<&[u8], usize> = HashMap::with_capacity(types.len());
        for (i, t) in types.iter().enumerate() {
            if by_id.insert(t.id.as_bytes(), i).is_some() {
                return Err(F3dError::invalid(
                    META,
                    None,
                    format!("type {} is listed twice", t.id),
                ));
            }
        }
        let mut dangling = Vec::new();
        let parents = types
            .iter()
            .enumerate()
            .map(|(i, t)| {
                if t.parent.is_empty() {
                    return None;
                }
                let p = by_id.get(t.parent.as_bytes()).copied();
                if p.is_none() {
                    dangling.push(i);
                }
                p
            })
            .collect::<Vec<_>>();
        let cyclic = find_cyclic(&parents);
        Ok(Self {
            parents,
            dangling,
            cyclic,
        })
    }

    /// Types whose chain of parents loops (none in a well-formed table, whose chains all end
    /// at a type with an empty parent id), ascending.
    #[must_use]
    pub fn cyclic(&self) -> &[usize] {
        &self.cyclic
    }

    /// The parent of type `index`; `None` for a root or a parent missing from the table.
    #[must_use]
    pub fn parent(&self, index: usize) -> Option<usize> {
        self.parents.get(index).copied().flatten()
    }

    /// Types whose parent id is not in the table (none in a well-formed table, which is closed
    /// under "parent of").
    #[must_use]
    pub fn dangling(&self) -> &[usize] {
        &self.dangling
    }

    /// The ancestors of type `index`, nearest first. Stops at a cycle.
    pub fn ancestors(&self, index: usize) -> impl Iterator<Item = usize> + '_ {
        let mut current = index;
        let mut steps = 0;
        std::iter::from_fn(move || {
            steps += 1;
            if steps > self.parents.len() {
                return None;
            }
            current = self.parent(current)?;
            Some(current)
        })
    }

    /// Whether `ancestor` is a (strict) ancestor of `index`.
    #[must_use]
    pub fn is_ancestor(&self, ancestor: usize, index: usize) -> bool {
        self.ancestors(index).any(|a| a == ancestor)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample() -> MetaStream {
        MetaStream {
            header: MetaHeader::design(0x0800_2A36),
            types: vec![
                TypeEntry {
                    id: "B".into(),
                    parent: "A".into(),
                    version: 2,
                    module: "Fusion".into(),
                    objects: vec![0, 5],
                },
                TypeEntry {
                    id: BASE_ENTITY_TYPE.into(),
                    ..TypeEntry::default()
                },
                TypeEntry {
                    id: "A".into(),
                    parent: BASE_ENTITY_TYPE.into(),
                    version: 1,
                    module: "CommonData".into(),
                    objects: vec![3],
                },
            ],
            roots: vec![0],
            primary: vec![
                IndexEntry { id: 0, offset: 0 },
                IndexEntry { id: 3, offset: 40 },
                IndexEntry { id: 5, offset: 80 },
            ],
            secondary: vec![IndexEntry { id: 0, offset: 20 }],
            next_object_id: 6,
        }
    }

    #[test]
    fn round_trip_and_header_offsets() {
        let m = sample();
        let bytes = m.to_vec().unwrap();
        assert_eq!(bytes.len(), m.encoded_len());
        assert_eq!(MetaStream::parse(&bytes).unwrap(), m);
        // Build stamp at 0x5A, constant 4 at 0x5E, type count at 0x78.
        assert_eq!(&bytes[0x5A..0x5E], &0x0800_2A36u32.to_le_bytes());
        assert_eq!(&bytes[0x5E..0x62], &4u32.to_le_bytes());
        assert_eq!(&bytes[0x78..0x7C], &3u32.to_le_bytes());
        assert!(MetaStream::parse(&bytes[..bytes.len() - 1]).is_err());
    }

    #[test]
    fn hierarchy_resolves_parents() {
        let m = sample();
        let h = m.hierarchy().unwrap();
        assert_eq!(h.parent(0), Some(2));
        assert_eq!(h.ancestors(0).collect::<Vec<_>>(), [2, 1]);
        assert!(h.is_ancestor(1, 0));
        assert!(h.dangling().is_empty());
        assert!(h.cyclic().is_empty());
        assert_eq!(m.object_types().unwrap()[&3], 2);
        assert_eq!(m.secondary_entry(0).unwrap().offset, 20);
        assert_eq!(m.primary_position(5), Some(2));
    }

    #[test]
    fn parent_loops_are_found() {
        let t = |id: &str, parent: &str| TypeEntry {
            id: id.into(),
            parent: parent.into(),
            ..TypeEntry::default()
        };
        // 0 is a root, 1 and 2 form a loop, 3 hangs below the loop, 4 is its own parent.
        let types = [
            t("a", ""),
            t("b", "c"),
            t("c", "b"),
            t("d", "b"),
            t("e", "e"),
        ];
        let h = TypeHierarchy::new(&types).unwrap();
        assert_eq!(h.cyclic(), [1, 2, 3, 4]);
        assert!(h.ancestors(3).count() <= types.len());
    }
}
