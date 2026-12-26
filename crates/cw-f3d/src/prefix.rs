//! The part every record body starts with: the object's subjects and its name/value map, and
//! the reference encoding they (and record members) use.
//!
//! After the record header ([`crate::RecordHeader`]) a record body holds:
//!
//! 1. a `u8` has-subjects flag, then, when it is 1, a `u32` count and that many subjects, each
//!    a passive [`Reference`] followed by a signed 32-bit observer index (the index is absent
//!    in streams of revision 0, where it reads as -1);
//! 2. a `u8` has-map flag, always present, then, when it is 1, a `u32` count of at most
//!    [`MAX_MAP_ENTRIES`] and that many [`MapEntry`]s;
//! 3. the members of the object's type.
//!
//! [`RecordPrefix`] reads and writes the first two parts byte for byte. Nothing in them may be
//! truncated or unknown: where Fusion would read zeroes past the end of a record, or misread the
//! bytes after an unknown value type, the reader fails instead.

use crate::codec::{
    NarrowString, Reader, WideString, put_count, put_narrow, put_u32, put_u64, put_wide,
};
use crate::error::{F3dError, Result};

const BULK: &str = "BulkStream.dat";

/// The most entries a name/value map may have; a larger count makes the file unreadable.
pub const MAX_MAP_ENTRIES: u32 = 100_000;
/// The most elements a vector in a name/value map may have; a larger count makes the file
/// unreadable.
pub const MAX_VECTOR_ELEMENTS: u32 = 33_554_432;
/// The member meta-type identifier of a vector value in a name/value map.
pub const VECTOR_TYPE: &str = "Vector";

/// The stream and document revisions a body is read and written with: they select the
/// reference grammar and whether subjects carry an observer index.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct Grammar {
    /// The `MetaStream.dat` revision (4 in the older samples, 8 in 2707 streams).
    pub stream_revision: u32,
    /// The document manifest revision (14 in the older samples, 20 in 2707 documents).
    pub manifest_revision: u32,
}

impl Grammar {
    /// The grammar of documents Fusion 2707 writes.
    pub const FUSION_2707: Self = Self {
        stream_revision: 8,
        manifest_revision: 20,
    };
}

/// A strong or passive reference to another object (both are encoded alike).
#[derive(Clone, Debug, PartialEq, Eq, Hash)]
pub enum Reference {
    /// No target: the single byte 0.
    Null,
    /// A target object.
    Object {
        /// The target's object id.
        id: u64,
        /// The target's type id, stored after the id in streams of revision 3 only.
        type_id: Option<NarrowString>,
        /// Where the target lives.
        place: Place,
    },
}

/// Where the target of a [`Reference`] lives.
#[derive(Clone, Debug, PartialEq, Eq, Hash)]
pub enum Place {
    /// The same segment of the same asset.
    SameSegment,
    /// Another segment of the same asset, by segment id.
    Segment(u32),
    /// Another asset or document, through a cross-reference key.
    Indexed {
        /// How the target asset is identified.
        key: IndexKey,
        /// `None` when the target is in the same document; otherwise what identifies it in
        /// another document.
        external: Option<External>,
    },
}

/// How an indexed reference identifies its target asset.
#[derive(Clone, Debug, PartialEq, Eq, Hash)]
pub enum IndexKey {
    /// Streams of revision 5 and later: a key into the stream trailer's cross-reference table.
    Trailer(u64),
    /// Older streams: the target segment id and asset GUID, inline.
    Inline {
        /// Target segment id.
        segment: u32,
        /// Target asset GUID.
        asset: WideString,
    },
}

/// What identifies the target of an indexed reference in another document.
#[derive(Clone, Debug, PartialEq, Eq, Hash)]
pub struct External {
    /// The target object's type id (streams of revision 4 and later).
    pub type_id: Option<NarrowString>,
    /// The link name (streams before revision 5).
    pub link_name: Option<WideString>,
    /// The document-identity flag (documents of manifest revision 10 and later; 0 in every
    /// stream of revision 5 and later).
    pub flag: Option<u8>,
    /// The target document's GUID and URN: stored when the flag is 1 in a stream of revision 4
    /// or earlier, and always in documents of manifest revision 9.
    pub document: Option<(WideString, WideString)>,
}

impl Reference {
    /// Read a reference.
    pub(crate) fn read(r: &mut Reader<'_>, g: Grammar) -> Result<Self> {
        if r.u8()? == 0 {
            return Ok(Self::Null);
        }
        let id = r.u64()?;
        let type_id = if g.stream_revision == 3 {
            Some(r.narrow()?)
        } else {
            None
        };
        let place = if r.u8()? == 0 {
            if r.u8()? == 0 {
                Place::SameSegment
            } else {
                Place::Segment(r.u32()?)
            }
        } else {
            let key = if g.stream_revision >= 5 {
                IndexKey::Trailer(r.u64()?)
            } else {
                IndexKey::Inline {
                    segment: r.u32()?,
                    asset: r.wide()?,
                }
            };
            let external = if r.u8()? == 1 {
                None
            } else {
                Some(External::read(r, g)?)
            };
            Place::Indexed { key, external }
        };
        Ok(Self::Object { id, type_id, place })
    }

    /// Append the reference.
    ///
    /// # Errors
    ///
    /// [`F3dError::Invalid`] when the reference does not fit `g` (an optional part present
    /// where the grammar has none, or missing where it has one).
    pub fn write(&self, out: &mut Vec<u8>, g: Grammar) -> Result<()> {
        let Self::Object { id, type_id, place } = self else {
            out.push(0);
            return Ok(());
        };
        out.push(1);
        put_u64(out, *id);
        match type_id {
            Some(t) if g.stream_revision == 3 => put_narrow(out, t, BULK)?,
            None if g.stream_revision != 3 => {}
            _ => return Err(mismatch("the target type id after the object id")),
        }
        match place {
            Place::SameSegment => out.extend_from_slice(&[0, 0]),
            Place::Segment(s) => {
                out.extend_from_slice(&[0, 1]);
                put_u32(out, *s);
            }
            Place::Indexed { key, external } => {
                out.push(1);
                match key {
                    IndexKey::Trailer(k) if g.stream_revision >= 5 => put_u64(out, *k),
                    IndexKey::Inline { segment, asset } if g.stream_revision < 5 => {
                        put_u32(out, *segment);
                        put_wide(out, asset, BULK)?;
                    }
                    _ => return Err(mismatch("the cross-reference key")),
                }
                match external {
                    None => out.push(1),
                    Some(e) => {
                        out.push(0);
                        e.write(out, g)?;
                    }
                }
            }
        }
        Ok(())
    }
}

impl External {
    fn read(r: &mut Reader<'_>, g: Grammar) -> Result<Self> {
        let type_id = if g.stream_revision > 3 {
            Some(r.narrow()?)
        } else {
            None
        };
        let link_name = if g.stream_revision < 5 {
            Some(r.wide()?)
        } else {
            None
        };
        let (flag, document) = match g.manifest_revision {
            10.. => {
                let flag = r.u8()?;
                let document = if flag == 1 && g.stream_revision <= 4 {
                    Some((r.wide()?, r.wide()?))
                } else {
                    None
                };
                (Some(flag), document)
            }
            9 => (None, Some((r.wide()?, r.wide()?))),
            _ => (None, None),
        };
        Ok(Self {
            type_id,
            link_name,
            flag,
            document,
        })
    }

    fn write(&self, out: &mut Vec<u8>, g: Grammar) -> Result<()> {
        match &self.type_id {
            Some(t) if g.stream_revision > 3 => put_narrow(out, t, BULK)?,
            None if g.stream_revision <= 3 => {}
            _ => return Err(mismatch("the external target's type id")),
        }
        match &self.link_name {
            Some(n) if g.stream_revision < 5 => put_wide(out, n, BULK)?,
            None if g.stream_revision >= 5 => {}
            _ => return Err(mismatch("the external link name")),
        }
        let wants_document = match (g.manifest_revision, self.flag) {
            (10.., Some(flag)) => {
                out.push(flag);
                flag == 1 && g.stream_revision <= 4
            }
            (9, None) => true,
            (..9, None) => false,
            _ => return Err(mismatch("the document-identity flag")),
        };
        match (&self.document, wants_document) {
            (Some((guid, urn)), true) => {
                put_wide(out, guid, BULK)?;
                put_wide(out, urn, BULK)?;
            }
            (None, false) => {}
            _ => return Err(mismatch("the target document's GUID and URN")),
        }
        Ok(())
    }
}

fn mismatch(what: &str) -> F3dError {
    F3dError::invalid(
        BULK,
        None,
        format!("{what} does not match the stream's grammar"),
    )
}

/// One subject of an object: a passive reference and the observer index that goes with it.
#[derive(Clone, Debug, PartialEq, Eq, Hash)]
pub struct Subject {
    /// The subject.
    pub reference: Reference,
    /// The position of this object's observer among the subject's observers, or -1 (null
    /// subject, no observer, or a stream of revision 0, which stores no index).
    pub observer: i32,
}

/// A value of a name/value map entry; the variant fixes its member meta-type identifier.
#[derive(Clone, Debug, PartialEq)]
pub enum MapValue {
    /// `IntrinsicMetaTypebool`: one byte, kept as stored.
    Bool(u8),
    /// `IntrinsicMetaTypeint8`.
    I8(i8),
    /// `IntrinsicMetaTypeuint8`.
    U8(u8),
    /// `IntrinsicMetaTypeint16`.
    I16(i16),
    /// `IntrinsicMetaTypeuint16`.
    U16(u16),
    /// `IntrinsicMetaTypeint32`.
    I32(i32),
    /// `IntrinsicMetaTypeuint32`.
    U32(u32),
    /// `IntrinsicMetaTypeint64`.
    I64(i64),
    /// `IntrinsicMetaTypeuint64`.
    U64(u64),
    /// `IntrinsicMetaTypefloat`, kept as its bits.
    F32(u32),
    /// `IntrinsicMetaTypedouble`, kept as its bits.
    F64(u64),
    /// `IntrinsicMetaTypeHString`: a narrow string.
    Narrow(NarrowString),
    /// `IntrinsicMetaTypeIString`: a wide string.
    Wide(WideString),
    /// `IntrinsicMetaTypeUuid`: a wide string (36 lowercase dashed characters as Fusion
    /// writes it), kept as stored.
    Uuid(WideString),
    /// `IntrinsicMetaType`: an opaque 64-bit value.
    Opaque(u64),
    /// `StrongRefMetaType`.
    Strong(Reference),
    /// `PassiveRefMetaType`.
    Passive(Reference),
    /// [`VECTOR_TYPE`]: the element identifier and the elements, each of that identifier's
    /// variant (vectors of `bool`, of opaque values and of vectors do not exist).
    Vector(NarrowString, Vec<MapValue>),
    /// A value type, identified by its type id: its members at the version the segment's type
    /// table records for it.
    Object(crate::members::Object),
}

/// The identifiers of the scalar map values, in [`MapValue`] order.
const SCALAR_TYPES: [&str; 17] = [
    "IntrinsicMetaTypebool",
    "IntrinsicMetaTypeint8",
    "IntrinsicMetaTypeuint8",
    "IntrinsicMetaTypeint16",
    "IntrinsicMetaTypeuint16",
    "IntrinsicMetaTypeint32",
    "IntrinsicMetaTypeuint32",
    "IntrinsicMetaTypeint64",
    "IntrinsicMetaTypeuint64",
    "IntrinsicMetaTypefloat",
    "IntrinsicMetaTypedouble",
    "IntrinsicMetaTypeHString",
    "IntrinsicMetaTypeIString",
    "IntrinsicMetaTypeUuid",
    "IntrinsicMetaType",
    "StrongRefMetaType",
    "PassiveRefMetaType",
];

/// Whether a scalar identifier may be a vector's element identifier.
fn is_vector_element(id: &[u8]) -> bool {
    id != b"IntrinsicMetaTypebool" && id != b"IntrinsicMetaType" && scalar_index(id).is_some()
}

fn scalar_index(id: &[u8]) -> Option<usize> {
    SCALAR_TYPES.iter().position(|t| t.as_bytes() == id)
}

impl MapValue {
    /// The member meta-type identifier written before the value.
    #[must_use]
    pub fn type_id(&self) -> &'static str {
        let i = match self {
            Self::Bool(_) => 0,
            Self::I8(_) => 1,
            Self::U8(_) => 2,
            Self::I16(_) => 3,
            Self::U16(_) => 4,
            Self::I32(_) => 5,
            Self::U32(_) => 6,
            Self::I64(_) => 7,
            Self::U64(_) => 8,
            Self::F32(_) => 9,
            Self::F64(_) => 10,
            Self::Narrow(_) => 11,
            Self::Wide(_) => 12,
            Self::Uuid(_) => 13,
            Self::Opaque(_) => 14,
            Self::Strong(_) => 15,
            Self::Passive(_) => 16,
            Self::Vector(..) => return VECTOR_TYPE,
            Self::Object(o) => return o.type_id,
        };
        SCALAR_TYPES[i]
    }

    /// Read the value of a scalar identifier.
    fn read_scalar(r: &mut Reader<'_>, id: &[u8], g: Grammar, at: usize) -> Result<Self> {
        let Some(i) = scalar_index(id) else {
            return Err(F3dError::invalid(
                BULK,
                Some(at),
                format!(
                    "map value type {:?} is not one the reader knows",
                    String::from_utf8_lossy(id)
                ),
            ));
        };
        let a = |r: &mut Reader<'_>| -> Result<[u8; 2]> { Ok([r.u8()?, r.u8()?]) };
        Ok(match i {
            0 => Self::Bool(r.u8()?),
            1 => Self::I8(r.u8()? as i8),
            2 => Self::U8(r.u8()?),
            3 => Self::I16(i16::from_le_bytes(a(r)?)),
            4 => Self::U16(u16::from_le_bytes(a(r)?)),
            5 => Self::I32(r.u32()? as i32),
            6 => Self::U32(r.u32()?),
            7 => Self::I64(r.u64()? as i64),
            8 => Self::U64(r.u64()?),
            9 => Self::F32(r.u32()?),
            10 => Self::F64(r.u64()?),
            11 => Self::Narrow(r.narrow()?),
            12 => Self::Wide(r.wide()?),
            13 => Self::Uuid(r.wide()?),
            14 => Self::Opaque(r.u64()?),
            15 => Self::Strong(Reference::read(r, g)?),
            _ => Self::Passive(Reference::read(r, g)?),
        })
    }

    fn write_value(&self, out: &mut Vec<u8>, g: Grammar) -> Result<()> {
        match self {
            Self::Bool(v) | Self::U8(v) => out.push(*v),
            Self::I8(v) => out.push(*v as u8),
            Self::I16(v) => out.extend_from_slice(&v.to_le_bytes()),
            Self::U16(v) => out.extend_from_slice(&v.to_le_bytes()),
            Self::I32(v) => out.extend_from_slice(&v.to_le_bytes()),
            Self::U32(v) | Self::F32(v) => put_u32(out, *v),
            Self::I64(v) => out.extend_from_slice(&v.to_le_bytes()),
            Self::U64(v) | Self::F64(v) | Self::Opaque(v) => put_u64(out, *v),
            Self::Narrow(s) => put_narrow(out, s, BULK)?,
            Self::Wide(s) | Self::Uuid(s) => put_wide(out, s, BULK)?,
            Self::Strong(r) | Self::Passive(r) => r.write(out, g)?,
            Self::Object(o) => crate::members::encode(out, o, g)?,
            Self::Vector(element, items) => {
                if !is_vector_element(element.as_bytes()) {
                    return Err(F3dError::invalid(
                        BULK,
                        None,
                        format!("{element:?} cannot be a vector element type"),
                    ));
                }
                if items.len() > MAX_VECTOR_ELEMENTS as usize {
                    return Err(F3dError::invalid(BULK, None, "vector too long"));
                }
                put_count(out, items.len(), BULK)?;
                for item in items {
                    if item.type_id().as_bytes() != element.as_bytes() {
                        return Err(F3dError::invalid(
                            BULK,
                            None,
                            format!("a {} element in a vector of {element:?}", item.type_id()),
                        ));
                    }
                    item.write_value(out, g)?;
                }
            }
        }
        Ok(())
    }
}

/// One entry of a name/value map.
#[derive(Clone, Debug, PartialEq)]
pub struct MapEntry {
    /// The entry's name.
    pub name: NarrowString,
    /// The entry's value.
    pub value: MapValue,
}

/// The subjects and name/value map at the start of a record body.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct RecordPrefix {
    /// The subjects, when the has-subjects flag is set (possibly none).
    pub subjects: Option<Vec<Subject>>,
    /// The map entries in stored order, when the has-map flag is set (possibly none). Fusion
    /// writes them in ascending byte order of their names.
    pub map: Option<Vec<MapEntry>>,
    /// The encoded length in bytes: the object's members start this far into the body.
    pub len: usize,
}

impl RecordPrefix {
    /// Read the prefix at the start of `body` (the record body after its header).
    ///
    /// # Errors
    ///
    /// [`F3dError::Truncated`] when the body ends inside the prefix, and [`F3dError::Invalid`]
    /// for a map or vector count above its limit, an unknown value type, a vector of a type
    /// that cannot be an element, or an over-long string.
    pub fn parse(body: &[u8], g: Grammar) -> Result<Self> {
        Self::parse_in(body, g, &|_| None)
    }

    /// [`RecordPrefix::parse`] for a body whose segment's type table gives `types`: the
    /// version and parent recorded for a type id, by which a value type in the map is read (a
    /// type the table does not list is read at its registered version; see
    /// [`crate::members::Context::types`]).
    ///
    /// # Errors
    ///
    /// As [`RecordPrefix::parse`], and [`F3dError::Invalid`] for a value type whose layout at
    /// its version is not known.
    pub fn parse_in<'t>(
        body: &[u8],
        g: Grammar,
        types: &'t dyn Fn(&[u8]) -> Option<crate::members::Listed<'t>>,
    ) -> Result<Self> {
        let cx = crate::members::Context { grammar: g, types };
        let mut r = Reader::new(body, BULK);
        let subjects = if r.u8()? == 1 {
            let n = r.count(1)?;
            let mut v = Vec::with_capacity(n.min(4096));
            for _ in 0..n {
                let reference = Reference::read(&mut r, g)?;
                let observer = if g.stream_revision >= 1 {
                    r.u32()? as i32
                } else {
                    -1
                };
                v.push(Subject {
                    reference,
                    observer,
                });
            }
            Some(v)
        } else {
            None
        };
        let map = if r.u8()? == 1 {
            let at = r.pos();
            let n = r.u32()?;
            if n > MAX_MAP_ENTRIES {
                return Err(F3dError::invalid(
                    BULK,
                    Some(at),
                    format!("map of {n} entries is above the limit of {MAX_MAP_ENTRIES}"),
                ));
            }
            let mut v = Vec::with_capacity((n as usize).min(4096));
            for _ in 0..n {
                let name = r.narrow()?;
                let at = r.pos();
                let id = r.narrow_bytes()?;
                let value = if id == VECTOR_TYPE.as_bytes() {
                    let element_at = r.pos();
                    let element = r.narrow()?;
                    if !is_vector_element(element.as_bytes()) {
                        return Err(F3dError::invalid(
                            BULK,
                            Some(element_at),
                            format!("{element:?} cannot be a vector element type"),
                        ));
                    }
                    let count_at = r.pos();
                    let count = r.u32()?;
                    if count > MAX_VECTOR_ELEMENTS {
                        return Err(F3dError::invalid(
                            BULK,
                            Some(count_at),
                            format!("vector of {count} elements is above the limit"),
                        ));
                    }
                    let mut items = Vec::with_capacity((count as usize).min(4096));
                    for _ in 0..count {
                        items.push(MapValue::read_scalar(
                            &mut r,
                            element.as_bytes(),
                            g,
                            element_at,
                        )?);
                    }
                    MapValue::Vector(element, items)
                } else if crate::members::schema(id).is_some() {
                    MapValue::Object(crate::members::decode(&mut r, id, cx)?)
                } else {
                    MapValue::read_scalar(&mut r, id, g, at)?
                };
                v.push(MapEntry { name, value });
            }
            Some(v)
        } else {
            None
        };
        Ok(Self {
            subjects,
            map,
            len: r.pos(),
        })
    }

    /// The encoded prefix.
    ///
    /// # Errors
    ///
    /// [`F3dError::Invalid`] when a reference does not fit `g`, a vector mixes element types or
    /// a count or string is above its limit.
    pub fn to_vec(&self, g: Grammar) -> Result<Vec<u8>> {
        let mut out = Vec::new();
        match &self.subjects {
            None => out.push(0),
            Some(subjects) => {
                out.push(1);
                put_count(&mut out, subjects.len(), BULK)?;
                for s in subjects {
                    s.reference.write(&mut out, g)?;
                    if g.stream_revision >= 1 {
                        out.extend_from_slice(&s.observer.to_le_bytes());
                    }
                }
            }
        }
        match &self.map {
            None => out.push(0),
            Some(map) => {
                out.push(1);
                if map.len() > MAX_MAP_ENTRIES as usize {
                    return Err(F3dError::invalid(BULK, None, "map too long"));
                }
                put_count(&mut out, map.len(), BULK)?;
                for e in map {
                    put_narrow(&mut out, &e.name, BULK)?;
                    put_narrow(&mut out, &NarrowString::from(e.value.type_id()), BULK)?;
                    if let MapValue::Vector(element, _) = &e.value {
                        put_narrow(&mut out, element, BULK)?;
                    }
                    e.value.write_value(&mut out, g)?;
                }
            }
        }
        Ok(out)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const OLD: Grammar = Grammar {
        stream_revision: 4,
        manifest_revision: 14,
    };

    fn encode(r: &Reference, g: Grammar) -> Vec<u8> {
        let mut out = Vec::new();
        r.write(&mut out, g).unwrap();
        out
    }

    fn round_trip(r: &Reference, g: Grammar) -> Vec<u8> {
        let bytes = encode(r, g);
        let mut rd = Reader::new(&bytes, "t");
        assert_eq!(&Reference::read(&mut rd, g).unwrap(), r);
        assert_eq!(rd.pos(), bytes.len());
        bytes
    }

    fn object(id: u64, place: Place) -> Reference {
        Reference::Object {
            id,
            type_id: None,
            place,
        }
    }

    fn wide_bytes(s: &str) -> Vec<u8> {
        let mut out = Vec::new();
        put_wide(&mut out, &WideString::from(s), "t").unwrap();
        out
    }

    #[test]
    fn reference_branches_2707() {
        let g = Grammar::FUSION_2707;
        assert_eq!(round_trip(&Reference::Null, g), [0]);
        let mut same = vec![1];
        same.extend_from_slice(&55u64.to_le_bytes());
        same.extend_from_slice(&[0, 0]);
        assert_eq!(round_trip(&object(55, Place::SameSegment), g), same);
        let mut seg = vec![1];
        seg.extend_from_slice(&55u64.to_le_bytes());
        seg.extend_from_slice(&[0, 1, 3, 0, 0, 0]);
        assert_eq!(round_trip(&object(55, Place::Segment(3)), g), seg);
        let same_doc = object(
            9,
            Place::Indexed {
                key: IndexKey::Trailer(2),
                external: None,
            },
        );
        let mut want = vec![1];
        want.extend_from_slice(&9u64.to_le_bytes());
        want.push(1);
        want.extend_from_slice(&2u64.to_le_bytes());
        want.push(1);
        assert_eq!(round_trip(&same_doc, g), want);
        // Another document: the target's type id, then the flag byte, which is 0.
        let other_doc = object(
            9,
            Place::Indexed {
                key: IndexKey::Trailer(2),
                external: Some(External {
                    type_id: Some("C2CEDAE7".into()),
                    link_name: None,
                    flag: Some(0),
                    document: None,
                }),
            },
        );
        let mut want = vec![1];
        want.extend_from_slice(&9u64.to_le_bytes());
        want.push(1);
        want.extend_from_slice(&2u64.to_le_bytes());
        want.push(0);
        want.extend_from_slice(&8u32.to_le_bytes());
        want.extend_from_slice(b"C2CEDAE7");
        want.push(0);
        assert_eq!(round_trip(&other_doc, g), want);
    }

    #[test]
    fn reference_branches_of_older_streams() {
        // Revision 4: the inline segment id and asset GUID, a link name, and the document
        // GUID and URN after a flag of 1.
        let r = object(
            7,
            Place::Indexed {
                key: IndexKey::Inline {
                    segment: 2,
                    asset: "a".into(),
                },
                external: Some(External {
                    type_id: Some("T".into()),
                    link_name: Some("L".into()),
                    flag: Some(1),
                    document: Some(("g".into(), "u".into())),
                }),
            },
        );
        let mut want = vec![1];
        want.extend_from_slice(&7u64.to_le_bytes());
        want.push(1);
        want.extend_from_slice(&2u32.to_le_bytes());
        want.extend_from_slice(&wide_bytes("a"));
        want.push(0);
        want.extend_from_slice(&[1, 0, 0, 0, b'T']);
        want.extend_from_slice(&wide_bytes("L"));
        want.push(1);
        want.extend_from_slice(&wide_bytes("g"));
        want.extend_from_slice(&wide_bytes("u"));
        assert_eq!(round_trip(&r, OLD), want);
        // Revision 3 stores the type id after every object id and none for the external
        // target; manifest revision 9 stores the document GUID and URN without a flag.
        let g3 = Grammar {
            stream_revision: 3,
            manifest_revision: 9,
        };
        let r = Reference::Object {
            id: 7,
            type_id: Some("T".into()),
            place: Place::Indexed {
                key: IndexKey::Inline {
                    segment: 2,
                    asset: "a".into(),
                },
                external: Some(External {
                    type_id: None,
                    link_name: Some("L".into()),
                    flag: None,
                    document: Some(("g".into(), "u".into())),
                }),
            },
        };
        round_trip(&r, g3);
        // Below manifest revision 9 nothing follows the link name.
        let g8 = Grammar {
            stream_revision: 4,
            manifest_revision: 8,
        };
        let r = object(
            7,
            Place::Indexed {
                key: IndexKey::Inline {
                    segment: 2,
                    asset: "a".into(),
                },
                external: Some(External {
                    type_id: Some("T".into()),
                    link_name: Some("L".into()),
                    flag: None,
                    document: None,
                }),
            },
        );
        round_trip(&r, g8);
    }

    #[test]
    fn references_that_do_not_fit_the_grammar_are_refused() {
        let inline = object(
            1,
            Place::Indexed {
                key: IndexKey::Inline {
                    segment: 0,
                    asset: "a".into(),
                },
                external: None,
            },
        );
        assert!(inline.write(&mut Vec::new(), Grammar::FUSION_2707).is_err());
        let keyed = object(
            1,
            Place::Indexed {
                key: IndexKey::Trailer(0),
                external: None,
            },
        );
        assert!(keyed.write(&mut Vec::new(), OLD).is_err());
        let typed = Reference::Object {
            id: 1,
            type_id: Some("T".into()),
            place: Place::SameSegment,
        };
        assert!(typed.write(&mut Vec::new(), Grammar::FUSION_2707).is_err());
    }

    fn every_scalar() -> Vec<MapValue> {
        vec![
            MapValue::Bool(1),
            MapValue::I8(-2),
            MapValue::U8(3),
            MapValue::I16(-4),
            MapValue::U16(5),
            MapValue::I32(-6),
            MapValue::U32(7),
            MapValue::I64(-8),
            MapValue::U64(9),
            MapValue::F32(1.5f32.to_bits()),
            MapValue::F64(2.5f64.to_bits()),
            MapValue::Narrow("n".into()),
            MapValue::Wide("w".into()),
            MapValue::Uuid("035d3711-1234-5678-9abc-def012345678".into()),
            MapValue::Opaque(10),
            MapValue::Strong(object(11, Place::SameSegment)),
            MapValue::Passive(Reference::Null),
        ]
    }

    #[test]
    fn prefixes_round_trip() {
        let g = Grammar::FUSION_2707;
        // Neither flag set: two zero bytes, and the members start right after them.
        let empty = RecordPrefix::parse(&[0, 0, 0xAA], g).unwrap();
        assert_eq!(
            (empty.subjects.is_none(), empty.map.is_none()),
            (true, true)
        );
        assert_eq!(empty.len, 2);
        // An empty map is legal.
        let p = RecordPrefix::parse(&[0, 1, 0, 0, 0, 0], g).unwrap();
        assert_eq!((p.map, p.len), (Some(vec![]), 6));
        let mut map: Vec<MapEntry> = every_scalar()
            .into_iter()
            .enumerate()
            .map(|(i, value)| MapEntry {
                name: format!("m{i:02}").as_str().into(),
                value,
            })
            .collect();
        map.push(MapEntry {
            name: "v".into(),
            value: MapValue::Vector(
                "StrongRefMetaType".into(),
                vec![
                    MapValue::Strong(Reference::Null),
                    MapValue::Strong(object(4, Place::Segment(1))),
                ],
            ),
        });
        let prefix = RecordPrefix {
            subjects: Some(vec![
                Subject {
                    reference: object(3, Place::SameSegment),
                    observer: 2,
                },
                Subject {
                    reference: Reference::Null,
                    observer: -1,
                },
            ]),
            map: Some(map),
            len: 0,
        };
        let mut bytes = prefix.to_vec(g).unwrap();
        let len = bytes.len();
        bytes.extend_from_slice(b"members");
        let back = RecordPrefix::parse(&bytes, g).unwrap();
        assert_eq!(back.len, len);
        assert_eq!(back.subjects, prefix.subjects);
        assert_eq!(back.map, prefix.map);
        assert_eq!(back.to_vec(g).unwrap(), bytes[..len]);
        // Revision 0 stores no observer index and reads it as -1.
        let g0 = Grammar {
            stream_revision: 0,
            manifest_revision: 14,
        };
        let subject = RecordPrefix {
            subjects: Some(vec![Subject {
                reference: object(3, Place::SameSegment),
                observer: -1,
            }]),
            map: None,
            len: 0,
        };
        let b0 = subject.to_vec(g0).unwrap();
        assert_eq!(b0.len(), 1 + 4 + 11 + 1);
        assert_eq!(
            RecordPrefix::parse(&b0, g0).unwrap().subjects,
            subject.subjects
        );
    }

    fn one_entry(id: &[u8], value: &[u8]) -> Vec<u8> {
        let mut out = vec![0, 1, 1, 0, 0, 0, 1, 0, 0, 0, b'x'];
        out.extend_from_slice(&(id.len() as u32).to_le_bytes());
        out.extend_from_slice(id);
        out.extend_from_slice(value);
        out
    }

    #[test]
    fn malformed_prefixes_are_refused() {
        let g = Grammar::FUSION_2707;
        // Truncated anywhere.
        for body in [&[][..], &[1], &[1, 1, 0, 0, 0], &[0], &[0, 1, 1, 0]] {
            assert!(RecordPrefix::parse(body, g).is_err(), "{body:?}");
        }
        // An unknown value type is refused rather than misread.
        assert!(RecordPrefix::parse(&one_entry(b"Unknown", &[0; 8]), g).is_err());
        // A map count above the limit.
        let mut big = vec![0, 1];
        big.extend_from_slice(&(MAX_MAP_ENTRIES + 1).to_le_bytes());
        assert!(matches!(
            RecordPrefix::parse(&big, g),
            Err(F3dError::Invalid { .. })
        ));
        // Vectors: the element type must be allowed and the count within the limit.
        let mut v = one_entry(b"Vector", &[]);
        v.extend_from_slice(&21u32.to_le_bytes());
        v.extend_from_slice(b"IntrinsicMetaTypebool");
        v.extend_from_slice(&0u32.to_le_bytes());
        assert!(RecordPrefix::parse(&v, g).is_err());
        let mut v = one_entry(b"Vector", &[]);
        v.extend_from_slice(&22u32.to_le_bytes());
        v.extend_from_slice(b"IntrinsicMetaTypeint32");
        v.extend_from_slice(&(MAX_VECTOR_ELEMENTS + 1).to_le_bytes());
        assert!(matches!(
            RecordPrefix::parse(&v, g),
            Err(F3dError::Invalid { .. })
        ));
        let mut v = one_entry(b"Vector", &[]);
        v.extend_from_slice(&22u32.to_le_bytes());
        v.extend_from_slice(b"IntrinsicMetaTypeint32");
        v.extend_from_slice(&2u32.to_le_bytes());
        v.extend_from_slice(&[1, 0, 0, 0, 2, 0, 0, 0]);
        let p = RecordPrefix::parse(&v, g).unwrap();
        assert_eq!(
            p.map.unwrap()[0].value,
            MapValue::Vector(
                "IntrinsicMetaTypeint32".into(),
                vec![MapValue::I32(1), MapValue::I32(2)]
            )
        );
        // The writer refuses a vector whose elements are not of its type.
        let mixed = RecordPrefix {
            subjects: None,
            map: Some(vec![MapEntry {
                name: "x".into(),
                value: MapValue::Vector("IntrinsicMetaTypeint32".into(), vec![MapValue::U8(1)]),
            }]),
            len: 0,
        };
        assert!(mixed.to_vec(g).is_err());
    }
}
