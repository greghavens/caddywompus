//! `MetaStream.dat`: the header, type table, root list, object indexes and next-id trailer of
//! one design segment.
//!
//! Old layout:
//!
//! 1. header ([`MetaHeader`]);
//! 2. type table: `u32` count, then per type its id, parent id, schema version, owning module
//!    and the ascending ids of its objects ([`TypeEntry`]);
//! 3. root objects: `u32` count, then ascending object ids;
//! 4. primary index: `u32` count, then (object id, offset of its record in `BulkStream.dat`)
//!    pairs sorted by id;
//! 5. secondary index: same form; for some objects, the offset of the embedded base section
//!    inside their record (see [`crate::schema`]);
//! 6. trailer: from revision [`NEXT_ID_REVISION`] the next object id to allocate, from
//!    revision [`CROSS_REFERENCE_REVISION`] the cross-reference table ([`CrossReference`]),
//!    and from revision [`MIGRATOR_REVISION`] the segment migrators ([`Migrator`]).
//!
//! Fusion 2707 reads every revision from 0 to [`MAX_STREAM_REVISION`]. The header has the
//! same fields at every revision, the 64-bit build version only from revision
//! [`BUILD_VERSION_REVISION`]; the older samples are revision 4, 2707 writes revision 8.

use std::collections::HashMap;

use crate::codec::{
    NarrowString, Reader, WideString, capacity_for, put_count, put_narrow, put_u32, put_u64,
    put_wide,
};
use crate::error::{F3dError, Result};
use crate::registry::registered_version;

const META: &str = "MetaStream.dat";

/// The nil GUID stored as the segment GUID of every design stream.
pub const NIL_GUID: &str = "00000000-0000-0000-0000-000000000000";
/// The stream revision of the older documents' streams.
pub const STREAM_REVISION_OLD: u32 = 4;
/// The stream revision Fusion 2707 writes.
pub const STREAM_REVISION_2707: u32 = 8;
/// The first stream revision that stores the 64-bit build version
/// ([`MetaHeader::build_version`]).
pub const BUILD_VERSION_REVISION: u32 = 6;
/// Type id of the root of the type hierarchy, the base entity type.
pub const BASE_ENTITY_TYPE: &str = "98542EB9-A4F2-4137-A808-DBB5B3CD6159";

/// The highest `MetaStream.dat` revision ([`MetaHeader::revision`]) Fusion 2707 reads; a
/// higher one is [`F3dError::NewerSchema`].
pub const MAX_STREAM_REVISION: u32 = 8;
/// The first revision that stores the next object id ([`MetaStream::next_object_id`]).
pub const NEXT_ID_REVISION: u32 = 2;
/// The first revision that stores the cross-reference table
/// ([`MetaStream::cross_references`]).
pub const CROSS_REFERENCE_REVISION: u32 = 5;
/// The first revision that stores the segment migrators ([`MetaStream::migrators`]).
pub const MIGRATOR_REVISION: u32 = 8;
/// The first revision whose stored segment type and add-in are taken as read; below it the
/// loader derives them from the asset type ([`MetaHeader::loaded_segment_type`]).
pub const SEGMENT_TYPE_REVISION: u32 = 7;
/// Below this revision Fusion 2707 checks once, from the header, whether the asset type
/// allows migrating data saved by the file's build ([`migration_disallowed`]).
pub const MIGRATION_CHECK_REVISION: u32 = 8;

/// The builds whose data an asset type refuses to migrate, as (asset type, first and last
/// packed build version, inclusive): Fusion 2707 refuses design data saved by builds 1.2.154
/// to 1.2.157. No other asset type refuses any build.
pub const MIGRATION_DISALLOWED_BUILDS: [(&str, u64, u64); 1] = [(
    crate::manifest::DESIGN_ASSET_TYPE,
    pack_build_version(1, 2, 154),
    pack_build_version(1, 2, 157),
)];

/// Whether `asset_type` refuses to migrate data saved by the build `build_version` (packed,
/// see [`unpack_build_version`]).
#[must_use]
pub fn migration_disallowed(asset_type: &[u8], build_version: u64) -> bool {
    MIGRATION_DISALLOWED_BUILDS
        .iter()
        .any(|&(t, from, to)| t.as_bytes() == asset_type && (from..=to).contains(&build_version))
}

/// The packed build version of a legacy 32-bit build stamp: major in bits 31 to 26, minor in
/// 25 to 20 and build in 19 to 0 (`0x08002A36` is 2.0.10806; the placeholder 1234 Fusion
/// 2707 writes is 0.0.1234).
#[must_use]
pub const fn legacy_build_version(stamp: u32) -> u64 {
    pack_build_version(stamp >> 26, (stamp >> 20) & 0x3F, (stamp & 0xF_FFFF) as u64)
}

/// The segment type names the loader derives, below [`SEGMENT_TYPE_REVISION`], from a
/// segment's neutron type: the asset type id with its first `AssetType` replaced by
/// `<name>SegmentType` (appended when it has none).
pub const LEGACY_SEGMENT_TYPE_NAMES: [(u32, &str); 3] = [(1, "Design"), (5, "ACT"), (6, "Browser")];

/// The segment type the loader derives for a stream below [`SEGMENT_TYPE_REVISION`] in a
/// sub-asset of `asset_type` (for example `FusionDesignSegmentType`), or `None` for a neutron
/// type without a derived name (3 and the unlisted ones keep their stored type).
#[must_use]
pub fn legacy_segment_type(asset_type: &str, neutron_type: u32) -> Option<String> {
    let (_, name) = LEGACY_SEGMENT_TYPE_NAMES
        .iter()
        .find(|(n, _)| *n == neutron_type)?;
    let replacement = format!("{name}SegmentType");
    Some(match asset_type.find("AssetType") {
        Some(at) => format!(
            "{}{replacement}{}",
            &asset_type[..at],
            &asset_type[at + "AssetType".len()..]
        ),
        None => format!("{asset_type}{replacement}"),
    })
}

/// The one type whose older data Fusion 2707 refuses to migrate, and the stored version it
/// refuses (an internal test type; no product type is listed).
pub const NOT_MIGRATABLE_TYPE: (&str, u32) = ("64261DA6-5D63-407F-A43A-3A0D7DC9DBE2", 0);

/// Where a stream is loaded: the asset type of its sub-asset (empty when not known) and the
/// packed build version of the saving application ([`MetaHeader::file_build_version`]).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct LoadContext<'a> {
    /// The sub-asset's asset type (for example `FusionAssetType`); empty when not known, which
    /// no build refusal applies to.
    pub asset_type: &'a [u8],
    /// The build that saved the stream.
    pub build_version: u64,
}

/// Check a type-table entry against the registry ([`registered_version`]): a registered type
/// stored at a newer version than registered is [`F3dError::NewerSchema`], and one stored at
/// an older version is [`F3dError::NotMigratable`] when that type refuses the stored version
/// ([`NOT_MIGRATABLE_TYPE`]) or the asset type refuses the saving build
/// ([`migration_disallowed`]). Types that are not registered are not checked.
///
/// # Errors
///
/// As described.
pub fn check_type_version(id: &NarrowString, version: u32, cx: LoadContext<'_>) -> Result<()> {
    let Some(registered) = registered_version(id.as_bytes()) else {
        return Ok(());
    };
    let name = String::from_utf8_lossy(id.as_bytes());
    if version > registered {
        return Err(F3dError::NewerSchema(format!(
            "type {name} is stored at version {version}, above the registered {registered}"
        )));
    }
    if version < registered
        && ((id.as_bytes() == NOT_MIGRATABLE_TYPE.0.as_bytes() && version == NOT_MIGRATABLE_TYPE.1)
            || migration_disallowed(cx.asset_type, cx.build_version))
    {
        return Err(F3dError::NotMigratable(format!(
            "type {name} at version {version}"
        )));
    }
    Ok(())
}

/// The header of `MetaStream.dat`: the same fields at every revision, the build version only
/// from revision [`BUILD_VERSION_REVISION`].
#[derive(Clone, Debug, PartialEq, Eq, Hash)]
pub struct MetaHeader {
    /// Segment name (`Design` for the design segment).
    pub segment_name: NarrowString,
    /// Segment id within the sub-asset (0 in the older documents).
    pub segment_id: u32,
    /// Segment GUID ([`NIL_GUID`] in every known stream). The reader keeps it as stored.
    pub segment_guid: WideString,
    /// The legacy 32-bit build stamp of the saving application (the document manifest's).
    pub build_stamp: u32,
    /// The stream revision ([`STREAM_REVISION_OLD`] or [`STREAM_REVISION_2707`]; at most
    /// [`MAX_STREAM_REVISION`]).
    pub revision: u32,
    /// The saving application's version packed in 64 bits (major in bits 63 to 50, minor in
    /// 49 to 38, build in 37 to 0; see [`unpack_build_version`]), stored exactly when the
    /// revision is at least [`BUILD_VERSION_REVISION`].
    pub build_version: Option<u64>,
    /// Segment type (`Design` in the older documents; `FusionDesignSegmentType` and the other
    /// segment types in 2707 documents).
    pub segment_type: NarrowString,
    /// The add-in that owns the segment (empty in the older documents, `Fusion` in 2707).
    pub add_in: NarrowString,
    /// The segment's kind: 1 for a design segment, 5 for an ACT segment, 6 for a browser
    /// segment.
    pub neutron_type: u32,
    /// The segment's previously saved version ids (empty in every known stream). The reader
    /// keeps each in its canonical form ([`uuid_or_nil`]: one that is not a UUID becomes
    /// [`NIL_GUID`]) and the writer stores the canonical form the same way.
    pub version_ids: Vec<WideString>,
}

/// The (major, minor, build) numbers of a packed 64-bit build version.
#[must_use]
pub const fn unpack_build_version(v: u64) -> (u32, u32, u64) {
    (
        (v >> 50) as u32,
        ((v >> 38) & 0xFFF) as u32,
        v & ((1 << 38) - 1),
    )
}

/// A 64-bit build version from (major, minor, build) numbers ([`unpack_build_version`]).
#[must_use]
pub const fn pack_build_version(major: u32, minor: u32, build: u64) -> u64 {
    ((major as u64) << 50) | (((minor & 0xFFF) as u64) << 38) | (build & ((1 << 38) - 1))
}

/// The build version Fusion 2707 writes: 2707.1.38.
pub const BUILD_VERSION_2707: u64 = pack_build_version(2707, 1, 38);

/// The add-in each asset type's segments belong to, which the loader puts in place of the
/// stored add-in below [`SEGMENT_TYPE_REVISION`].
pub const ASSET_TYPE_ADD_INS: [(&str, &str); 2] = [
    (crate::manifest::DESIGN_ASSET_TYPE, "Fusion"),
    ("AnimationAssetType", "Animation"),
];

impl MetaHeader {
    /// The packed build version of the saving application: the stored 64-bit version from
    /// [`BUILD_VERSION_REVISION`], the legacy stamp ([`legacy_build_version`]) below it.
    #[must_use]
    pub fn file_build_version(&self) -> u64 {
        match self.build_version {
            Some(v) if self.revision >= BUILD_VERSION_REVISION => v,
            _ => legacy_build_version(self.build_stamp),
        }
    }

    /// The segment type and add-in the loader uses for this header in a sub-asset of
    /// `asset_type`: as stored from [`SEGMENT_TYPE_REVISION`] and for neutron type 3; below
    /// it, the type derived from the neutron type ([`legacy_segment_type`], the stored one
    /// when there is none) and the asset type's add-in ([`ASSET_TYPE_ADD_INS`], the stored
    /// one for an asset type without a known add-in).
    #[must_use]
    pub fn loaded_segment_type(&self, asset_type: &str) -> (NarrowString, NarrowString) {
        if self.revision >= SEGMENT_TYPE_REVISION || self.neutron_type == 3 {
            return (self.segment_type.clone(), self.add_in.clone());
        }
        let segment_type = legacy_segment_type(asset_type, self.neutron_type)
            .map_or_else(|| self.segment_type.clone(), |t| t.as_str().into());
        let add_in = ASSET_TYPE_ADD_INS
            .iter()
            .find(|(t, _)| *t == asset_type)
            .map_or_else(|| self.add_in.clone(), |(_, a)| (*a).into());
        (segment_type, add_in)
    }

    /// The header of a design segment written with `build_stamp` at the older documents'
    /// revision.
    #[must_use]
    pub fn design(build_stamp: u32) -> Self {
        Self {
            segment_name: crate::manifest::DESIGN_SEGMENT.into(),
            segment_id: 0,
            segment_guid: NIL_GUID.into(),
            build_stamp,
            revision: STREAM_REVISION_OLD,
            build_version: None,
            segment_type: crate::manifest::DESIGN_SEGMENT.into(),
            add_in: NarrowString::default(),
            neutron_type: 1,
            version_ids: Vec::new(),
        }
    }

    /// The header of a design segment as Fusion 2707 writes it with `build_stamp`: name
    /// [`crate::manifest::DESIGN_SEGMENT`], type [`crate::manifest::DESIGN_SEGMENT_TYPE`],
    /// add-in `Fusion`, neutron type 1 and build version [`BUILD_VERSION_2707`].
    #[must_use]
    pub fn design_2707(build_stamp: u32) -> Self {
        Self {
            segment_name: crate::manifest::DESIGN_SEGMENT.into(),
            segment_id: 0,
            segment_guid: NIL_GUID.into(),
            build_stamp,
            revision: STREAM_REVISION_2707,
            build_version: Some(BUILD_VERSION_2707),
            segment_type: crate::manifest::DESIGN_SEGMENT_TYPE.into(),
            add_in: "Fusion".into(),
            neutron_type: 1,
            version_ids: Vec::new(),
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

/// One entry of the cross-reference table: the target of the references in this stream that
/// leave its sub-asset, under the key those references store.
#[derive(Clone, Debug, Default, PartialEq, Eq, Hash)]
pub struct CrossReference {
    /// The key the references store (all 64 bits, the top bit included).
    pub key: u64,
    /// The name of the link the target is reached through (empty in every known stream).
    pub link_name: WideString,
    /// The target document's id.
    pub document_id: WideString,
    /// The target document version's URN (empty in every known stream).
    pub version_urn: WideString,
    /// The target sub-asset's id.
    pub asset_id: WideString,
    /// The target segment's id.
    pub segment_id: u32,
}

/// One segment migrator: the number of the last migration of that name the segment has had
/// (for a design segment `Application`, `Server` and `VolField`).
#[derive(Clone, Debug, Default, PartialEq, Eq, Hash)]
pub struct Migrator {
    /// The migrator's name.
    pub name: NarrowString,
    /// Its number.
    pub number: u32,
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
    /// The id the writer would allocate next. Stored from [`NEXT_ID_REVISION`]; below it the
    /// reader gives one above the largest indexed id, and the writer stores nothing.
    pub next_object_id: u64,
    /// The cross-reference table, stored from [`CROSS_REFERENCE_REVISION`] (empty below it).
    pub cross_references: Vec<CrossReference>,
    /// The segment migrators, stored from [`MIGRATOR_REVISION`] (empty below it).
    pub migrators: Vec<Migrator>,
}

/// [`canonical_uuid`] of `text`, or [`NIL_GUID`] when `text` is not a UUID: a malformed
/// version id does not make a stream unreadable, it reads (and saves) as the all-zero UUID.
#[must_use]
pub fn uuid_or_nil(text: &str) -> String {
    canonical_uuid(text).unwrap_or_else(|| NIL_GUID.to_owned())
}

/// The canonical form of a version id in the 2707 header's UUID list: 36 lowercase characters
/// in the 8-4-4-4-12 dashed layout, or `None` when `text` is not a UUID.
///
/// Accepted forms (hexadecimal digits of either case): 32 digits without dashes, or the dashed
/// layout (a dash after the first eight digits requires all four dashes), either one optionally
/// wrapped in one pair of braces. Nothing may follow; an empty text is not a UUID.
#[must_use]
pub fn canonical_uuid(text: &str) -> Option<String> {
    let inner = match text.strip_prefix('{') {
        Some(rest) => rest.strip_suffix('}')?,
        None => text,
    };
    let b = inner.as_bytes();
    const DASHES: [usize; 4] = [8, 13, 18, 23];
    let digits: Vec<u8> = if b.len() == 36 && b[8] == b'-' {
        if DASHES.iter().any(|&i| b[i] != b'-') {
            return None;
        }
        b.iter()
            .enumerate()
            .filter(|(i, _)| !DASHES.contains(i))
            .map(|(_, &c)| c)
            .collect()
    } else if b.len() == 32 {
        b.to_vec()
    } else {
        return None;
    };
    if !digits.iter().all(u8::is_ascii_hexdigit) {
        return None;
    }
    let h = String::from_utf8(digits).ok()?.to_ascii_lowercase();
    Some(format!(
        "{}-{}-{}-{}-{}",
        &h[..8],
        &h[8..12],
        &h[12..16],
        &h[16..20],
        &h[20..]
    ))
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
    /// Parse a whole `MetaStream.dat` whose sub-asset is not known: no asset type refuses its
    /// build ([`Self::parse_in`] with an empty asset type).
    ///
    /// # Errors
    ///
    /// As [`Self::parse_in`].
    pub fn parse(data: &[u8]) -> Result<Self> {
        Self::parse_in(data, b"")
    }

    /// Parse a whole `MetaStream.dat` of a sub-asset of `asset_type`, as Fusion 2707 loads it.
    /// Only the encoding and the schema checks are applied here; see [`crate::Design::check`]
    /// for the consistency rules.
    ///
    /// The checks run in Fusion's order, and the first failure ends the read: a revision above
    /// [`MAX_STREAM_REVISION`] is [`F3dError::NewerSchema`]; below
    /// [`MIGRATION_CHECK_REVISION`], data saved by a build the asset type refuses
    /// ([`migration_disallowed`]) is [`F3dError::NotMigratable`]; then each type entry is
    /// checked as its module is read ([`check_type_version`]).
    ///
    /// # Errors
    ///
    /// As described, and [`F3dError::Truncated`] or [`F3dError::TrailingData`].
    pub fn parse_in(data: &[u8], asset_type: &[u8]) -> Result<Self> {
        let mut r = Reader::new(data, META);
        let segment_name = r.narrow()?;
        let segment_id = r.u32()?;
        let segment_guid = r.wide()?;
        let build_stamp = r.u32()?;
        let revision = r.u32()?;
        if revision > MAX_STREAM_REVISION {
            return Err(F3dError::NewerSchema(format!(
                "{META} revision {revision} is above {MAX_STREAM_REVISION}"
            )));
        }
        let build_version = if revision >= BUILD_VERSION_REVISION {
            Some(r.u64()?)
        } else {
            None
        };
        let file_build = build_version.unwrap_or_else(|| legacy_build_version(build_stamp));
        if revision < MIGRATION_CHECK_REVISION && migration_disallowed(asset_type, file_build) {
            let (major, minor, build) = unpack_build_version(file_build);
            return Err(F3dError::NotMigratable(format!(
                "{META} saved by build {major}.{minor}.{build}"
            )));
        }
        let cx = LoadContext {
            asset_type,
            build_version: file_build,
        };
        let segment_type = r.narrow()?;
        let add_in = r.narrow()?;
        let neutron_type = r.u32()?;
        let n = r.count(4)?;
        let mut version_ids = Vec::with_capacity(capacity_for::<WideString>(n));
        for _ in 0..n {
            let text = r.wide()?.to_string_lossy();
            version_ids.push(WideString::from(uuid_or_nil(&text).as_str()));
        }
        let header = MetaHeader {
            segment_name,
            segment_id,
            segment_guid,
            build_stamp,
            revision,
            build_version,
            segment_type,
            add_in,
            neutron_type,
            version_ids,
        };
        let n = r.count(20)?;
        let mut types = Vec::with_capacity(capacity_for::<TypeEntry>(n));
        for _ in 0..n {
            let id = r.narrow()?;
            let parent = r.narrow()?;
            let version = r.u32()?;
            let module = r.narrow()?;
            // Each registered type is checked against its registered version as soon as its
            // entry's module is read, before its objects: the first failing entry ends the read.
            check_type_version(&id, version, cx)?;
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
        let next_object_id = if revision >= NEXT_ID_REVISION {
            r.u64()?
        } else {
            primary.iter().map(|e| e.id).max().map_or(0, |m| m + 1)
        };
        let mut cross_references = Vec::new();
        if revision >= CROSS_REFERENCE_REVISION {
            let n = r.count(28)?;
            cross_references.reserve(n);
            for _ in 0..n {
                cross_references.push(CrossReference {
                    key: r.u64()?,
                    link_name: r.wide()?,
                    document_id: r.wide()?,
                    version_urn: r.wide()?,
                    asset_id: r.wide()?,
                    segment_id: r.u32()?,
                });
            }
        }
        let mut migrators = Vec::new();
        if revision >= MIGRATOR_REVISION {
            let n = r.count(8)?;
            migrators.reserve(n);
            for _ in 0..n {
                migrators.push(Migrator {
                    name: r.narrow()?,
                    number: r.u32()?,
                });
            }
        }
        r.finish()?;
        Ok(Self {
            header,
            types,
            roots,
            primary,
            secondary,
            next_object_id,
            cross_references,
            migrators,
        })
    }

    /// Number of bytes [`Self::write`] produces.
    #[must_use]
    pub fn encoded_len(&self) -> usize {
        let h = &self.header;
        let header = h.segment_name.encoded_len()
            + 4
            + h.segment_guid.encoded_len()
            + 8
            + h.build_version.map_or(0, |_| 8)
            + h.segment_type.encoded_len()
            + h.add_in.encoded_len()
            + 8
            // Every id is written in its 36-character canonical form.
            + h.version_ids.len() * (4 + 2 * 36);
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
        let mut trailer = 0;
        if h.revision >= NEXT_ID_REVISION {
            trailer += 8;
        }
        if h.revision >= CROSS_REFERENCE_REVISION {
            trailer += 4 + self
                .cross_references
                .iter()
                .map(|x| {
                    12 + x.link_name.encoded_len()
                        + x.document_id.encoded_len()
                        + x.version_urn.encoded_len()
                        + x.asset_id.encoded_len()
                })
                .sum::<usize>();
        }
        if h.revision >= MIGRATOR_REVISION {
            trailer += 4 + self
                .migrators
                .iter()
                .map(|m| m.name.encoded_len() + 4)
                .sum::<usize>();
        }
        header
            + 4
            + types
            + 4
            + 8 * self.roots.len()
            + 4
            + 16 * self.primary.len()
            + 4
            + 16 * self.secondary.len()
            + trailer
    }

    /// Append the encoded stream to `out`.
    ///
    /// # Errors
    ///
    /// [`F3dError::Invalid`] when a count does not fit in 32 bits, when the build version is
    /// present or absent against [`BUILD_VERSION_REVISION`], when cross references or
    /// migrators are set for a revision that does not store them, or when the revision is
    /// above [`MAX_STREAM_REVISION`].
    pub fn write(&self, out: &mut Vec<u8>) -> Result<()> {
        let h = &self.header;
        if h.revision > MAX_STREAM_REVISION {
            return Err(F3dError::invalid(
                META,
                None,
                format!("revision {} is above {MAX_STREAM_REVISION}", h.revision),
            ));
        }
        if h.revision < CROSS_REFERENCE_REVISION && !self.cross_references.is_empty() {
            return Err(F3dError::invalid(
                META,
                None,
                format!("revision {} stores no cross references", h.revision),
            ));
        }
        if h.revision < MIGRATOR_REVISION && !self.migrators.is_empty() {
            return Err(F3dError::invalid(
                META,
                None,
                format!("revision {} stores no migrators", h.revision),
            ));
        }
        out.reserve(self.encoded_len());
        put_narrow(out, &h.segment_name, META)?;
        put_u32(out, h.segment_id);
        put_wide(out, &h.segment_guid, META)?;
        put_u32(out, h.build_stamp);
        put_u32(out, h.revision);
        match h.build_version {
            Some(v) if h.revision >= BUILD_VERSION_REVISION => put_u64(out, v),
            None if h.revision < BUILD_VERSION_REVISION => {}
            _ => {
                return Err(F3dError::invalid(
                    META,
                    None,
                    "the build version is stored exactly from revision 6",
                ));
            }
        }
        put_narrow(out, &h.segment_type, META)?;
        put_narrow(out, &h.add_in, META)?;
        put_u32(out, h.neutron_type);
        put_count(out, h.version_ids.len(), META)?;
        for u in &h.version_ids {
            let canonical = uuid_or_nil(&u.to_string_lossy());
            put_wide(out, &WideString::from(canonical.as_str()), META)?;
        }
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
        if h.revision >= NEXT_ID_REVISION {
            put_u64(out, self.next_object_id);
        }
        if h.revision >= CROSS_REFERENCE_REVISION {
            put_count(out, self.cross_references.len(), META)?;
            for x in &self.cross_references {
                put_u64(out, x.key);
                put_wide(out, &x.link_name, META)?;
                put_wide(out, &x.document_id, META)?;
                put_wide(out, &x.version_urn, META)?;
                put_wide(out, &x.asset_id, META)?;
                put_u32(out, x.segment_id);
            }
        }
        if h.revision >= MIGRATOR_REVISION {
            put_count(out, self.migrators.len(), META)?;
            for m in &self.migrators {
                put_narrow(out, &m.name, META)?;
                put_u32(out, m.number);
            }
        }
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

    /// The version the type table records for the type with id `id` (byte comparison).
    #[must_use]
    pub fn type_version(&self, id: &[u8]) -> Option<u32> {
        self.type_index(id).map(|i| self.types[i].version)
    }

    /// The version and parent the type table records for the type with id `id` (byte
    /// comparison).
    #[must_use]
    pub fn listed(&self, id: &[u8]) -> Option<crate::members::Listed<'_>> {
        self.type_index(id).map(|i| crate::members::Listed {
            version: self.types[i].version,
            parent: self.types[i].parent.as_bytes(),
        })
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
    use std::mem::size_of;

    use super::*;

    fn sample() -> MetaStream {
        MetaStream {
            header: MetaHeader::design(0x0800_FACE),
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
            cross_references: Vec::new(),
            migrators: Vec::new(),
        }
    }

    fn migrator(name: &str, number: u32) -> Migrator {
        Migrator {
            name: name.into(),
            number,
        }
    }

    fn sample_2707() -> MetaStream {
        let mut m = sample();
        m.header = MetaHeader::design_2707(1234);
        m.migrators = vec![
            migrator("Application", 10),
            migrator("Server", 7),
            migrator("VolField", 7),
        ];
        m
    }

    fn cross_reference() -> CrossReference {
        CrossReference {
            key: 0x8000_0000_474E_FA52,
            link_name: WideString::default(),
            document_id: WideString::from("cb363240-9648-48d9-aa53-cbd211f3aa0f"),
            version_urn: WideString::default(),
            asset_id: WideString::from("035d3711-4b0e-4bc2-a8bc-950b4da0ea06"),
            segment_id: 3,
        }
    }

    #[test]
    fn round_trip_2707_header_and_trailer() {
        let mut m = sample_2707();
        // The build version round-trips whatever value the header carries; a synthetic one
        // keeps the offsets under test.
        m.header.build_version = Some(0x0000_0008_0000_0007);
        let bytes = m.to_vec().unwrap();
        assert_eq!(bytes.len(), m.encoded_len());
        assert_eq!(MetaStream::parse(&bytes).unwrap(), m);
        // Build stamp at 0x5A, revision 8 at 0x5E, the build version after it; the header ends
        // at 0x97 (name, segment id, GUID, stamp, revision, build version, segment type,
        // add-in, neutron type and version id count).
        assert_eq!(&bytes[0x5A..0x5E], &1234u32.to_le_bytes());
        assert_eq!(&bytes[0x5E..0x62], &STREAM_REVISION_2707.to_le_bytes());
        assert_eq!(&bytes[0x62..0x66], &7u32.to_le_bytes());
        assert_eq!(&bytes[0x66..0x6A], &8u32.to_le_bytes());
        assert_eq!(&bytes[0x6A..0x6E], &23u32.to_le_bytes()); // len("FusionDesignSegmentType")
        assert_eq!(&bytes[0x85..0x89], &6u32.to_le_bytes()); // len("Fusion")
        assert_eq!(&bytes[0x8F..0x93], &1u32.to_le_bytes()); // neutron type
        assert_eq!(&bytes[0x93..0x97], &0u32.to_le_bytes()); // version id count (none)
        // The trailer follows the next object id and ends the stream: the cross-reference
        // count, the migrator count, then (name, number) pairs.
        let t = m.encoded_len() - 57;
        assert_eq!(&bytes[t..t + 4], &0u32.to_le_bytes());
        assert_eq!(&bytes[t + 4..t + 8], &3u32.to_le_bytes());
    }

    #[test]
    fn cross_references_round_trip() {
        let mut m = sample_2707();
        m.cross_references = vec![cross_reference()];
        m.migrators = vec![migrator("Application", 10)];
        let bytes = m.to_vec().unwrap();
        assert_eq!(bytes.len(), m.encoded_len());
        assert_eq!(MetaStream::parse(&bytes).unwrap(), m);
        // Count, key, empty link name, document id, empty URN, asset id, segment id, then the
        // migrators.
        let t = m.encoded_len() - (4 + 8 + 4 + 76 + 4 + 76 + 4 + 4 + 19);
        assert_eq!(&bytes[t..t + 4], &1u32.to_le_bytes());
        assert_eq!(
            &bytes[t + 4..t + 12],
            &0x8000_0000_474E_FA52u64.to_le_bytes()
        );
        assert_eq!(&bytes[t + 12..t + 16], &0u32.to_le_bytes());
        assert_eq!(&bytes[t + 16..t + 20], &36u32.to_le_bytes());
        // Strings are kept as read, whatever they hold.
        let mut odd = m.clone();
        odd.cross_references[0].link_name = WideString::from("Link");
        odd.cross_references[0].version_urn = WideString::from("urn:v1");
        assert_eq!(MetaStream::parse(&odd.to_vec().unwrap()).unwrap(), odd);
    }

    #[test]
    fn every_revision_stores_its_own_sections() {
        // From 0 to 8: the next id from 2, the cross references from 5, the 64-bit build
        // version from 6 and the migrators from 8.
        for revision in 0..=MAX_STREAM_REVISION {
            let mut m = sample();
            m.header.revision = revision;
            m.header.build_version = (revision >= BUILD_VERSION_REVISION).then_some(7);
            if revision >= CROSS_REFERENCE_REVISION {
                m.cross_references = vec![cross_reference()];
            }
            if revision >= MIGRATOR_REVISION {
                m.migrators = vec![migrator("Server", 7)];
            }
            if revision < NEXT_ID_REVISION {
                // Not stored: read back as one above the largest indexed id.
                m.next_object_id = 6;
            }
            let bytes = m.to_vec().unwrap();
            assert_eq!(bytes.len(), m.encoded_len(), "revision {revision}");
            assert_eq!(MetaStream::parse(&bytes).unwrap(), m, "revision {revision}");
        }
        // Below revision 2 no next id is stored.
        let mut m = sample();
        m.header.revision = 1;
        let with_id = {
            let mut n = m.clone();
            n.header.revision = 2;
            n.to_vec().unwrap().len()
        };
        assert_eq!(m.to_vec().unwrap().len() + 8, with_id);
        m.next_object_id = 6;
        assert_eq!(
            MetaStream::parse(&m.to_vec().unwrap())
                .unwrap()
                .next_object_id,
            6
        );
    }

    #[test]
    fn writer_refuses_sections_the_revision_cannot_store() {
        let mut m = sample();
        m.cross_references = vec![cross_reference()];
        assert!(matches!(m.to_vec(), Err(F3dError::Invalid { .. })));
        let mut m = sample();
        m.migrators = vec![migrator("Server", 7)];
        assert!(matches!(m.to_vec(), Err(F3dError::Invalid { .. })));
        let mut m = sample_2707();
        m.header.revision = MAX_STREAM_REVISION + 1;
        assert!(matches!(m.to_vec(), Err(F3dError::Invalid { .. })));
    }

    #[test]
    fn a_newer_revision_is_a_newer_schema_whatever_follows() {
        let mut bytes = sample_2707().to_vec().unwrap();
        bytes[0x5E..0x62].copy_from_slice(&9u32.to_le_bytes());
        assert!(matches!(
            MetaStream::parse(&bytes),
            Err(F3dError::NewerSchema(_))
        ));
        assert!(matches!(
            MetaStream::parse(&bytes[..0x62]),
            Err(F3dError::NewerSchema(_))
        ));
    }

    #[test]
    fn legacy_stamps_unpack_to_build_versions() {
        assert_eq!(
            unpack_build_version(legacy_build_version(0x0800_2A36)),
            (2, 0, 10806)
        );
        assert_eq!(
            unpack_build_version(legacy_build_version(1234)),
            (0, 0, 1234)
        );
        assert_eq!(
            legacy_build_version(0x0420_009A),
            pack_build_version(1, 2, 154)
        );
        // The header's build is the stored 64-bit version from revision 6, the stamp below it.
        let mut h = MetaHeader::design(0x0800_2A36);
        assert_eq!(h.file_build_version(), pack_build_version(2, 0, 10806));
        h = MetaHeader::design_2707(1234);
        assert_eq!(h.file_build_version(), BUILD_VERSION_2707);
    }

    #[test]
    fn design_data_from_refused_builds_cannot_be_migrated() {
        let design = crate::manifest::DESIGN_ASSET_TYPE.as_bytes();
        for stamp in [0x0420_009A, 0x0420_009D] {
            let bytes = MetaStream {
                header: MetaHeader::design(stamp),
                ..sample()
            }
            .to_vec()
            .unwrap();
            // Refused below revision 8 for a design sub-asset, from the header alone.
            assert!(matches!(
                MetaStream::parse_in(&bytes, design),
                Err(F3dError::NotMigratable(_))
            ));
            // Another asset type, or none, refuses nothing.
            assert!(MetaStream::parse_in(&bytes, b"AnimationAssetType").is_ok());
            assert!(MetaStream::parse(&bytes).is_ok());
        }
        // The builds either side of the range are accepted.
        for stamp in [0x0420_0099, 0x0420_009E] {
            let bytes = MetaStream {
                header: MetaHeader::design(stamp),
                ..sample()
            }
            .to_vec()
            .unwrap();
            assert!(MetaStream::parse_in(&bytes, design).is_ok());
        }
        // At revision 8 only an entry stored below its registered version is refused.
        let mut m = sample_2707();
        m.header.build_version = Some(pack_build_version(1, 2, 155));
        assert!(MetaStream::parse_in(&m.to_vec().unwrap(), design).is_ok());
        m.types.push(TypeEntry {
            id: "5B0ACE71 - 4983 - 471B - AEBC - 2F615DD84434".into(),
            version: 1,
            ..TypeEntry::default()
        });
        assert!(matches!(
            MetaStream::parse_in(&m.to_vec().unwrap(), design),
            Err(F3dError::NotMigratable(_))
        ));
        assert!(MetaStream::parse(&m.to_vec().unwrap()).is_ok());
    }

    #[test]
    fn older_headers_load_with_derived_segment_types() {
        let fusion = crate::manifest::DESIGN_ASSET_TYPE;
        assert_eq!(
            legacy_segment_type(fusion, 1).as_deref(),
            Some("FusionDesignSegmentType")
        );
        assert_eq!(
            legacy_segment_type(fusion, 5).as_deref(),
            Some("FusionACTSegmentType")
        );
        assert_eq!(
            legacy_segment_type("AnimationAssetType", 6).as_deref(),
            Some("AnimationBrowserSegmentType")
        );
        assert_eq!(
            legacy_segment_type("Plain", 1).as_deref(),
            Some("PlainDesignSegmentType")
        );
        assert_eq!(legacy_segment_type(fusion, 3), None);
        let h = MetaHeader::design(0x0800_2A36);
        assert_eq!(
            h.loaded_segment_type(fusion),
            ("FusionDesignSegmentType".into(), "Fusion".into())
        );
        // Neutron type 3, and revision 7 and above, keep what is stored.
        let mut kept = h.clone();
        kept.neutron_type = 3;
        assert_eq!(
            kept.loaded_segment_type(fusion),
            (kept.segment_type.clone(), kept.add_in.clone())
        );
        kept = h;
        kept.revision = SEGMENT_TYPE_REVISION;
        assert_eq!(
            kept.loaded_segment_type(fusion),
            (kept.segment_type.clone(), kept.add_in.clone())
        );
    }
    #[test]
    fn meta_2707_uuid_list_is_read_before_the_type_table() {
        // The word after the segment number counts the UUID list that follows; a nonempty
        // list must be read before the type table instead of being skipped as a reserved
        // word (which shifted every later read).
        let mut m = sample_2707();
        m.header.version_ids = vec![
            WideString::from("035d3711-1234-5678-9abc-def012345678"),
            WideString::from("00000000-0000-0000-0000-000000000000"),
        ];
        let bytes = m.to_vec().unwrap();
        assert_eq!(bytes.len(), m.encoded_len());
        // The count word follows the segment number word at 0x8F.
        assert_eq!(&bytes[0x93..0x97], &2u32.to_le_bytes());
        let p = MetaStream::parse(&bytes).unwrap();
        assert_eq!(p, m);
        assert_eq!(p.types, m.types);
        // A count that overruns the stream is rejected instead of misreading the table.
        let mut corrupt = bytes.clone();
        corrupt[0x93..0x97].copy_from_slice(&1_000_000u32.to_le_bytes());
        assert!(matches!(
            MetaStream::parse(&corrupt),
            Err(F3dError::Truncated { .. })
        ));
    }

    #[test]
    fn canonical_uuid_forms() {
        let want = Some("035d3711-1234-5678-9abc-def012345678".to_owned());
        for form in [
            "035D3711-1234-5678-9ABC-DEF012345678",
            "{035D3711-1234-5678-9ABC-DEF012345678}",
            "035d3711123456789abcdef012345678",
            "{035d3711123456789ABCDEF012345678}",
        ] {
            assert_eq!(canonical_uuid(form), want, "{form}");
        }
        for bad in [
            "",
            "035d3711-12345678-9abc-def012345678",
            "{035d3711-1234-5678-9abc-def012345678",
            "035d3711-1234-5678-9abc-def012345678}",
            "035d3711-1234-5678-9abc-def012345678x",
            "035d3711123456789abcdef01234567g",
        ] {
            assert_eq!(canonical_uuid(bad), None, "{bad}");
        }
    }

    #[test]
    fn capacity_for_clamps_before_overflow() {
        // A count decoded from an 8-byte wire entry is bounded by the stream, but the
        // in-memory entry is larger, so n * size_of can overflow the reservation on
        // 32-bit targets; the clamp must keep the product within the largest allocation
        // the allocator accepts (`isize::MAX` bytes).
        let clamped = capacity_for::<Migrator>(usize::MAX);
        assert_eq!(clamped, isize::MAX as usize / size_of::<Migrator>());
        assert!(clamped.checked_mul(size_of::<Migrator>()).is_some());
        // Counts that fit are untouched.
        assert_eq!(capacity_for::<u64>(1024), 1024);
    }

    #[test]
    fn meta_2707_without_trailer_is_rejected() {
        let mut m = sample_2707();
        m.migrators.clear();
        let bytes = m.to_vec().unwrap();
        // Revision 8 always stores both counts; a stream that ends before them is truncated.
        assert!(MetaStream::parse(&bytes[..bytes.len() - 8]).is_err());
    }

    #[test]
    fn round_trip_and_header_offsets() {
        let m = sample();
        let bytes = m.to_vec().unwrap();
        assert_eq!(bytes.len(), m.encoded_len());
        assert_eq!(MetaStream::parse(&bytes).unwrap(), m);
        // Build stamp at 0x5A, constant 4 at 0x5E, type count at 0x78.
        assert_eq!(&bytes[0x5A..0x5E], &0x0800_FACEu32.to_le_bytes());
        assert_eq!(&bytes[0x5E..0x62], &4u32.to_le_bytes());
        assert_eq!(&bytes[0x78..0x7C], &3u32.to_le_bytes());
        assert!(MetaStream::parse(&bytes[..bytes.len() - 1]).is_err());
    }

    #[test]
    fn type_versions_are_checked_against_the_registry() {
        let id = |s: &str| NarrowString::from(s);
        // A value type from a simulation add-in, registered at version 2: equal and older
        // versions load, a newer one is a newer schema.
        let sim = "5B0ACE71 - 4983 - 471B - AEBC - 2F615DD84434";
        assert!(check_type_version(&id(sim), 2, LoadContext::default()).is_ok());
        assert!(check_type_version(&id(sim), 0, LoadContext::default()).is_ok());
        assert!(matches!(
            check_type_version(&id(sim), 3, LoadContext::default()),
            Err(F3dError::NewerSchema(_))
        ));
        // The internal test type refuses its version 0 data but reads its current version.
        let test = NOT_MIGRATABLE_TYPE.0;
        assert!(matches!(
            check_type_version(&id(test), 0, LoadContext::default()),
            Err(F3dError::NotMigratable(_))
        ));
        assert!(check_type_version(&id(test), 1, LoadContext::default()).is_ok());
        // Unregistered ids, including a registered id in another case, are not checked.
        assert!(check_type_version(&id(&test.to_lowercase()), 99, LoadContext::default()).is_ok());
        assert!(check_type_version(&id("not a type"), u32::MAX, LoadContext::default()).is_ok());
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
