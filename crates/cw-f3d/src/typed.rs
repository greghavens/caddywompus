//! Typed records: a record's prefix and the members of every type of its type chain, read
//! against the member sets ([`crate::members`]) at the versions the segment's type table
//! records.
//!
//! A record body is its prefix ([`RecordPrefix`]) followed by the members of the record's type,
//! then those of each ancestor in the type table in turn, nearest first. For a record with a
//! base section, the body holds the parts of the types below the section's type, and the
//! section holds the parts of the section's type and its ancestors, with no prefix.
//!
//! The reader ignores bytes after the last member. They occur only after the last record of a
//! stream: a segment loaded from a file is re-saved into a buffer as long as the stream it was
//! loaded from, and the stream keeps that length when the new records are shorter
//! ([`Design::build_over`]). [`TypedRecord::padding`] holds them.

use std::borrow::Cow;

use crate::design::{Design, Record, RecordData, SectionData};
use crate::error::{F3dError, Result};
use crate::members::{Context, Value, decode_members, encode_members, schema};
use crate::prefix::{Grammar, RecordPrefix};

const BULK: &str = "BulkStream.dat";

/// The members one type of a record's chain contributes.
#[derive(Clone, Debug, PartialEq)]
pub struct TypePart {
    /// Index of the type in the type table.
    pub type_index: u32,
    /// The member values, in wire order.
    pub values: Vec<Value>,
}

/// A record decoded member by member.
#[derive(Clone, Debug, PartialEq)]
pub struct TypedRecord {
    /// Index of the record's type in the type table.
    pub type_index: u32,
    /// Object id.
    pub id: u64,
    /// Root name; empty for objects that are not roots.
    pub root_name: Vec<u8>,
    /// The prefix every record body starts with.
    pub prefix: RecordPrefix,
    /// The parts in the body, the record's own type first.
    pub parts: Vec<TypePart>,
    /// The base section's type index and root name, and the parts it holds.
    pub section: Option<(u32, Vec<u8>, Vec<TypePart>)>,
    /// Bytes after the last member: the end of a re-saved stream past its new records.
    pub padding: Vec<u8>,
}

impl Design<'_> {
    /// The reference grammar of this segment's records, in a sub-asset whose manifest records
    /// `manifest_revision`.
    #[must_use]
    pub const fn grammar(&self, manifest_revision: u32) -> Grammar {
        Grammar {
            stream_revision: self.meta().header.revision,
            manifest_revision,
        }
    }

    /// The type chain of the type at `index`: the type, then its ancestors, nearest first.
    fn chain(&self, index: usize) -> Vec<usize> {
        std::iter::once(index)
            .chain(self.hierarchy().ancestors(index))
            .collect()
    }

    fn decode_parts(
        &self,
        chain: &[usize],
        bytes: &[u8],
        cx: Context<'_>,
    ) -> Result<(Vec<TypePart>, usize)> {
        let mut pos = 0;
        let mut parts = Vec::with_capacity(chain.len());
        for &t in chain {
            let ty = &self.types()[t];
            let id = ty.id.as_bytes();
            let layout = schema(id)
                .and_then(|s| s.layout(ty.version))
                .ok_or_else(|| {
                    F3dError::invalid(
                        BULK,
                        None,
                        format!(
                            "type {} has no known layout at version {}",
                            String::from_utf8_lossy(id),
                            ty.version
                        ),
                    )
                })?;
            let (values, n) = decode_members(&bytes[pos..], layout, cx)?;
            pos += n;
            parts.push(TypePart {
                type_index: t as u32,
                values,
            });
        }
        Ok((parts, pos))
    }

    /// Decode a record of this segment member by member.
    ///
    /// # Errors
    ///
    /// [`F3dError::Invalid`] for a tag outside the type table, a type of the chain whose layout
    /// at its recorded version is not known, or bytes after the members of a body that has a
    /// base section; [`F3dError::Truncated`] when the members run past their part.
    pub fn decode_record(
        &self,
        record: &Record<'_>,
        manifest_revision: u32,
    ) -> Result<TypedRecord> {
        let at = Some(record.offset as usize);
        let ti = record
            .type_index()
            .filter(|&t| (t as usize) < self.types().len())
            .ok_or_else(|| F3dError::invalid(BULK, at, "tag outside the type table"))?;
        let g = self.grammar(manifest_revision);
        let versions = |id: &[u8]| self.meta().type_version(id);
        let cx = Context {
            grammar: g,
            versions: &versions,
        };
        let prefix = RecordPrefix::parse_in(record.body, g, &versions)?;
        let chain = self.chain(ti as usize);
        let body = &record.body[prefix.len..];
        let (parts, section, padding) = match &record.section {
            None => {
                let (parts, n) = self.decode_parts(&chain, body, cx)?;
                (parts, None, body[n..].to_vec())
            }
            Some(sec) => {
                let st = sec
                    .header
                    .type_index()
                    .filter(|&t| (t as usize) < self.types().len())
                    .ok_or_else(|| {
                        F3dError::invalid(BULK, at, "section tag outside the type table")
                    })?;
                let cut = chain
                    .iter()
                    .position(|&t| t == st as usize)
                    .ok_or_else(|| {
                        F3dError::invalid(BULK, at, "the section's type is not an ancestor")
                    })?;
                let (parts, n) = self.decode_parts(&chain[..cut], body, cx)?;
                if n != body.len() {
                    return Err(F3dError::invalid(
                        BULK,
                        at,
                        format!(
                            "{} bytes after the members before the section",
                            body.len() - n
                        ),
                    ));
                }
                let (core, m) = self.decode_parts(&chain[cut..], sec.data, cx)?;
                (
                    parts,
                    Some((st, sec.header.root_name.to_vec(), core)),
                    sec.data[m..].to_vec(),
                )
            }
        };
        Ok(TypedRecord {
            type_index: ti,
            id: record.id(),
            root_name: record.root_name().to_vec(),
            prefix,
            parts,
            section,
            padding,
        })
    }

    /// Encode a typed record as writable record data, without its padding.
    ///
    /// # Errors
    ///
    /// [`F3dError::Invalid`] when a part's type has no known layout at its recorded version or
    /// its values do not match it.
    pub fn encode_record(
        &self,
        record: &TypedRecord,
        manifest_revision: u32,
    ) -> Result<RecordData<'static>> {
        let g = self.grammar(manifest_revision);
        let encode = |out: &mut Vec<u8>, parts: &[TypePart]| -> Result<()> {
            for p in parts {
                let ty = self.types().get(p.type_index as usize).ok_or_else(|| {
                    F3dError::invalid(BULK, None, "part type outside the type table")
                })?;
                let layout = schema(ty.id.as_bytes())
                    .and_then(|s| s.layout(ty.version))
                    .ok_or_else(|| {
                        F3dError::invalid(BULK, None, "part type without a known layout")
                    })?;
                encode_members(out, layout, &p.values, g)?;
            }
            Ok(())
        };
        let mut body = record.prefix.to_vec(g)?;
        encode(&mut body, &record.parts)?;
        let section = match &record.section {
            None => None,
            Some((st, root, parts)) => {
                let mut data = Vec::new();
                encode(&mut data, parts)?;
                Some(SectionData {
                    type_index: *st,
                    root_name: Cow::Owned(root.clone()),
                    data: Cow::Owned(data),
                })
            }
        };
        Ok(RecordData {
            type_index: record.type_index,
            id: record.id,
            root_name: Cow::Owned(record.root_name.clone()),
            body: Cow::Owned(body),
            section,
        })
    }
}
