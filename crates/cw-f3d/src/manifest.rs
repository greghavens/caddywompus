//! The document manifest (`Manifest.dat` at the top of the archive) and the sub-asset manifests
//! (`<SubAsset>/Manifest.dat`).

use crate::codec::{
    ModuleVersions, NarrowString, Reader, WideString, capacity_for, put_count, put_narrow, put_u32,
    put_u64, put_wide,
};
use crate::error::{F3dError, Result};

/// Container format version written by Fusion (`3-2-0-0`).
pub const CONTAINER_VERSION: &str = "3-2-0-0";
/// Document type id of a design document.
pub const DOCUMENT_TYPE: &str = "FusionDocType";
/// File extension of a design document, as stored in the manifest.
pub const EXTENSION: &str = ".f3d";
/// Document type display name written by an English-language Fusion.
pub const DOCUMENT_TYPE_NAME: &str = "Fusion Document";
/// Document type description written by an English-language Fusion.
pub const DOCUMENT_TYPE_DESCRIPTION: &str = "A Fusion Document";
/// The manifest revision of the older documents, stored after the build stamp of the document
/// manifest and after the asset type of every sub-asset manifest.
pub const FORMAT_CONSTANT: u32 = 14;
/// The manifest revision of the documents written by Fusion build 2707, the highest it reads (a
/// higher one is [`F3dError::NewerSchema`]). The revision selects the manifest grammar: two words follow it in the document manifest and a second
/// word follows the sub-asset manifest's counter (see [`Manifest::build_version`] and
/// [`SubAssetManifest::counter2`]).
pub const FORMAT_CONSTANT_2707: u32 = 20;
/// Asset type id of a design sub-asset.
pub const DESIGN_ASSET_TYPE: &str = "FusionAssetType";
/// Base asset type stored in every sub-asset manifest.
pub const BASE_ASSET_TYPE: &str = "Neutron3DAssetType";
/// Segment type (and name) of the design segment.
pub const DESIGN_SEGMENT: &str = "Design";
/// Segment type of the design segment of a 2707 document; its name stays [`DESIGN_SEGMENT`].
pub const DESIGN_SEGMENT_TYPE: &str = "FusionDesignSegmentType";
/// Segment type (and name) of the ACT segment of a 2707 document.
pub const ACT_SEGMENT: &str = "FusionACTSegmentType";
/// Segment type (and name) of the browser segment of a 2707 document.
pub const BROWSER_SEGMENT: &str = "FusionBrowserSegmentType";
/// Suffix of the folder name of the active sub-asset.
pub const ACTIVE_SUFFIX: &str = "[Active]";

const TOP: &str = "Manifest.dat";
const SUB: &str = "sub-asset Manifest.dat";

/// The document manifest: document type, identity, versions and the list of sub-assets.
#[derive(Clone, Debug, PartialEq, Eq, Hash)]
pub struct Manifest {
    /// Container format version as read (any value is accepted). The writer always stores
    /// [`CONTAINER_VERSION`], the version of the geometry library it writes with.
    pub container_version: NarrowString,
    /// Document type id as read. The writer always stores [`DOCUMENT_TYPE`].
    pub document_type: NarrowString,
    /// File extension as read. The writer always stores [`EXTENSION`].
    pub extension: WideString,
    /// Display name of the document type as read (the saving application writes it in its
    /// interface language; nothing reads it back). The writer always stores
    /// [`DOCUMENT_TYPE_NAME`].
    pub type_name: WideString,
    /// Description of the document type as read (in the saving application's interface
    /// language; nothing reads it back). The writer always stores [`DOCUMENT_TYPE_DESCRIPTION`].
    pub type_description: WideString,
    /// Document identity GUID (shared by documents derived from one another).
    pub document_id: WideString,
    /// Version identity GUID; the last element of [`Self::version_history`] when that list is
    /// not empty.
    pub version_id: WideString,
    /// Build stamp of the saving application; the same value is in every design stream header.
    pub build_stamp: u32,
    /// [`FORMAT_CONSTANT`] or [`FORMAT_CONSTANT_2707`]; it selects the grammar of the rest of
    /// the manifest.
    pub format_constant: u32,
    /// The saving application's packed 64-bit version, stored after the revision in the 2707
    /// grammar ([`crate::meta::BUILD_VERSION_2707`] in every known 2707 document; see
    /// [`crate::meta::unpack_build_version`]). The 2707 grammar always stores it (`None` is
    /// written as 0); the old grammar never does, and the reader produces `None` for it.
    pub build_version: Option<u64>,
    /// Data version per module.
    pub modules: ModuleVersions,
    /// Version GUIDs of the document's history, oldest first.
    pub version_history: Vec<WideString>,
    /// A flag byte (0 in every known document).
    pub flag: u8,
    /// Asset id of the active sub-asset (equal to that sub-asset's [`SubAssetManifest::asset_id`]).
    pub active_asset_id: WideString,
    /// Names of the sub-assets; the first is the active one.
    pub asset_names: Vec<WideString>,
    /// A reserved word (0 in every known document).
    pub reserved: u32,
    /// The file name under which the document was first written to disk, when it was recorded.
    pub original_file_name: Option<WideString>,
    /// A trailing wide string that the 2707 grammar stores after the file-name flag region
    /// (`NA_EXPORT` in every known 2707 document, which were all written by the export path;
    /// meaning not known). The 2707 grammar always stores it (`None` is written as an empty
    /// string); the old grammar never does, and the reader produces `None` for it.
    pub trailing_name: Option<WideString>,
}

impl Manifest {
    /// A manifest with the constants of a design document and the given identity fields.
    #[must_use]
    pub fn new_design(
        document_id: WideString,
        version_id: WideString,
        build_stamp: u32,
        modules: ModuleVersions,
        active_asset_id: WideString,
        asset_names: Vec<WideString>,
    ) -> Self {
        Self {
            container_version: CONTAINER_VERSION.into(),
            document_type: DOCUMENT_TYPE.into(),
            extension: EXTENSION.into(),
            type_name: DOCUMENT_TYPE_NAME.into(),
            type_description: DOCUMENT_TYPE_DESCRIPTION.into(),
            document_id,
            version_id,
            build_stamp,
            format_constant: FORMAT_CONSTANT,
            build_version: None,
            modules,
            version_history: Vec::new(),
            flag: 0,
            active_asset_id,
            asset_names,
            reserved: 0,
            original_file_name: None,
            trailing_name: None,
        }
    }

    /// Parse a whole `Manifest.dat`.
    ///
    /// # Errors
    ///
    /// [`F3dError::Truncated`], [`F3dError::TrailingData`] or [`F3dError::Invalid`] (an
    /// unsupported format constant).
    pub fn parse(data: &[u8]) -> Result<Self> {
        let mut r = Reader::new(data, TOP);
        let container_version = r.narrow()?;
        let document_type = r.narrow()?;
        let extension = r.wide()?;
        let type_name = r.wide()?;
        let type_description = r.wide()?;
        let document_id = r.wide()?;
        let version_id = r.wide()?;
        let build_stamp = r.u32()?;
        let const_at = r.pos();
        let format_constant = r.u32()?;
        let build_version = match format_constant {
            FORMAT_CONSTANT => None,
            FORMAT_CONSTANT_2707 => Some(r.u64()?),
            other if other > FORMAT_CONSTANT_2707 => {
                return Err(F3dError::NewerSchema(format!(
                    "{TOP} revision {other} is above {FORMAT_CONSTANT_2707}"
                )));
            }
            other => {
                return Err(F3dError::invalid(
                    TOP,
                    Some(const_at),
                    format!(
                        "format constant {other} (expected {FORMAT_CONSTANT} or {FORMAT_CONSTANT_2707})"
                    ),
                ));
            }
        };
        let modules = ModuleVersions::read(&mut r)?;
        let n = r.count(4)?;
        let mut version_history = Vec::with_capacity(capacity_for::<WideString>(n));
        for _ in 0..n {
            version_history.push(r.wide()?);
        }
        let flag = r.u8()?;
        let active_asset_id = r.wide()?;
        let n = r.count(4)?;
        let mut asset_names = Vec::with_capacity(capacity_for::<WideString>(n));
        for _ in 0..n {
            asset_names.push(r.wide()?);
        }
        let reserved = r.u32()?;
        // The file-name flag is a boolean: zero means a file name follows, any other value
        // means none does (the writer stores 1).
        let original_file_name = match r.u8()? {
            0 => Some(r.wide()?),
            _ => None,
        };
        let trailing_name = if build_version.is_some() {
            Some(r.wide()?)
        } else {
            None
        };
        r.finish()?;
        Ok(Self {
            container_version,
            document_type,
            extension,
            type_name,
            type_description,
            document_id,
            version_id,
            build_stamp,
            format_constant,
            build_version,
            modules,
            version_history,
            flag,
            active_asset_id,
            asset_names,
            reserved,
            original_file_name,
            trailing_name,
        })
    }

    /// Append the encoded manifest to `out`.
    ///
    /// # Errors
    ///
    /// [`F3dError::Invalid`] when a count does not fit in 32 bits.
    pub fn write(&self, out: &mut Vec<u8>) -> Result<()> {
        // The first five fields always carry the writer's own values, whatever was read.
        put_narrow(out, &NarrowString::from(CONTAINER_VERSION), TOP)?;
        put_narrow(out, &NarrowString::from(DOCUMENT_TYPE), TOP)?;
        put_wide(out, &WideString::from(EXTENSION), TOP)?;
        put_wide(out, &WideString::from(DOCUMENT_TYPE_NAME), TOP)?;
        put_wide(out, &WideString::from(DOCUMENT_TYPE_DESCRIPTION), TOP)?;
        put_wide(out, &self.document_id, TOP)?;
        put_wide(out, &self.version_id, TOP)?;
        put_u32(out, self.build_stamp);
        put_u32(out, self.format_constant);
        if self.format_constant == FORMAT_CONSTANT_2707 {
            // The 2707 grammar always stores the version; a missing one is stored as 0 (no real
            // document is known without it).
            put_u64(out, self.build_version.unwrap_or(0));
        }
        self.modules.write(out, TOP)?;
        put_count(out, self.version_history.len(), TOP)?;
        for v in &self.version_history {
            put_wide(out, v, TOP)?;
        }
        out.push(self.flag);
        put_wide(out, &self.active_asset_id, TOP)?;
        put_count(out, self.asset_names.len(), TOP)?;
        for name in &self.asset_names {
            put_wide(out, name, TOP)?;
        }
        put_u32(out, self.reserved);
        match &self.original_file_name {
            None => out.push(1),
            Some(name) => {
                out.push(0);
                put_wide(out, name, TOP)?;
            }
        }
        if self.format_constant == FORMAT_CONSTANT_2707 {
            // The 2707 grammar always stores the trailing name after the flag region; a
            // missing value is stored as an empty string (no real document is known without
            // one).
            match &self.trailing_name {
                Some(name) => put_wide(out, name, TOP)?,
                None => put_wide(out, &WideString::default(), TOP)?,
            }
        }
        Ok(())
    }

    /// The encoded manifest.
    ///
    /// # Errors
    ///
    /// As [`Self::write`].
    pub fn to_vec(&self) -> Result<Vec<u8>> {
        let mut out = Vec::new();
        self.write(&mut out)?;
        Ok(out)
    }

    /// Name of the active sub-asset (the first entry of [`Self::asset_names`]).
    #[must_use]
    pub fn active_asset_name(&self) -> Option<&WideString> {
        self.asset_names.first()
    }

    /// Folder names of the sub-assets, in [`Self::asset_names`] order (the first with
    /// [`ACTIVE_SUFFIX`]).
    #[must_use]
    pub fn asset_folders(&self) -> Vec<String> {
        self.asset_names
            .iter()
            .enumerate()
            .map(|(i, name)| asset_folder(&name.to_string_lossy(), i == 0))
            .collect()
    }
}

/// Folder name of a sub-asset called `name`: the name itself, with [`ACTIVE_SUFFIX`] appended
/// for the active sub-asset.
#[must_use]
pub fn asset_folder(name: &str, active: bool) -> String {
    if active {
        format!("{name}{ACTIVE_SUFFIX}")
    } else {
        name.to_owned()
    }
}

/// A dependency of a sub-asset on another asset (for example of a flat pattern on its design).
#[derive(Clone, Debug, Default, PartialEq, Eq, Hash)]
pub struct Dependency {
    /// Leading word (0 in every known document).
    pub kind: u32,
    /// Asset id of the asset depended on.
    pub asset_id: WideString,
    /// Asset version id of the asset depended on.
    pub version_id: WideString,
    /// Word after the ids (1 in every known document).
    pub flag: u32,
    /// Trailing word (3 or 4 in the known documents; meaning not known).
    pub value: u32,
}

/// A segment of a sub-asset: one pair of design streams.
#[derive(Clone, Debug, Default, PartialEq, Eq, Hash)]
pub struct Segment {
    /// Segment index (0 for the design segment).
    pub index: u32,
    /// Segment name ([`DESIGN_SEGMENT`] for the design segment; the folder name is this
    /// string with an occurrence suffix, see [`segment_folders`]).
    pub name: NarrowString,
    /// Segment type (equal to [`Self::name`] except for the design segment of a 2707
    /// document, whose type is [`DESIGN_SEGMENT_TYPE`]).
    pub segment_type: NarrowString,
}

impl Segment {
    /// The design segment of an old-format document: index 0, type and name
    /// [`DESIGN_SEGMENT`].
    #[must_use]
    pub fn design() -> Self {
        Self {
            index: 0,
            name: DESIGN_SEGMENT.into(),
            segment_type: DESIGN_SEGMENT.into(),
        }
    }

    /// The design segment of a 2707 document: index 0, name [`DESIGN_SEGMENT`], type
    /// [`DESIGN_SEGMENT_TYPE`].
    #[must_use]
    pub fn design_2707() -> Self {
        Self {
            index: 0,
            name: DESIGN_SEGMENT.into(),
            segment_type: DESIGN_SEGMENT_TYPE.into(),
        }
    }
}

/// Name of the folder that holds the streams of a segment called `name` that is the
/// `occurrence`-th segment of its sub-asset with that name (counting from 1): the name
/// followed by the occurrence in decimal (`Design1` for the design segment).
#[must_use]
pub fn segment_folder(name: &str, occurrence: usize) -> String {
    format!("{name}{occurrence}")
}

/// The folder of every segment of `segments`, in list order. A segment's folder is its name
/// followed by the number of segments, from the first up to and including this one, whose
/// names are byte-for-byte equal to it ([`segment_folder`]); the segment index plays no part,
/// so a second segment with an existing name gets the suffix `2`.
#[must_use]
pub fn segment_folders(segments: &[Segment]) -> Vec<String> {
    segments
        .iter()
        .enumerate()
        .map(|(i, seg)| {
            let occurrence = segments[..=i]
                .iter()
                .filter(|s| s.name.as_bytes() == seg.name.as_bytes())
                .count();
            segment_folder(&seg.name.to_string(), occurrence)
        })
        .collect()
}

/// The extended block some 2707 sub-asset manifests store between the counter and the second
/// counter word. The block is stored when, and only when, the counter is `1` in the 2707
/// grammar. Its meaning is not known.
#[derive(Clone, Debug, Default, PartialEq, Eq, Hash)]
pub struct SubAssetExtended {
    /// A word that is `0` in every known document (meaning not known).
    pub zero: u32,
    /// The first GUID (meaning not known; the active sub-asset's asset id in every known
    /// document).
    pub guid_a: WideString,
    /// The second GUID (meaning not known; an identity of the document or of another
    /// sub-asset in every known document).
    pub guid_b: WideString,
    /// A word that is `1` in every known document (meaning not known).
    pub flag: u32,
    /// A count (meaning not known; one more than the segment count in both known documents
    /// that store the block).
    pub count: u32,
    /// A GUID of 36 `0` characters in every known document (meaning not known).
    pub zero_guid: WideString,
}

/// A sub-asset manifest: asset identity, type, module versions, dependencies and segments.
#[derive(Clone, Debug, PartialEq, Eq, Hash)]
pub struct SubAssetManifest {
    /// Asset name (the folder name without [`ACTIVE_SUFFIX`]).
    pub name: WideString,
    /// Asset id.
    pub asset_id: WideString,
    /// Asset version id.
    pub version_id: WideString,
    /// Asset type id (for example [`DESIGN_ASSET_TYPE`]).
    pub asset_type: NarrowString,
    /// [`FORMAT_CONSTANT`].
    pub format_constant: u32,
    /// Data version per module.
    pub modules: ModuleVersions,
    /// Base asset type ([`BASE_ASSET_TYPE`]).
    pub base_asset_type: NarrowString,
    /// A flag byte (0 in every known document).
    pub flag: u8,
    /// Asset sub-type (empty, or for example `FlatPatternAssetSubType`).
    pub sub_type: NarrowString,
    /// The physical change identifier stored by 2707 after converting legacy meshes.
    pub physical_change_guid: Option<WideString>,
    /// Assets this one depends on.
    pub dependencies: Vec<Dependency>,
    /// A counter (meaning not known): the first of the two words that follow the dependency
    /// list. It is `0` or `1` in every known 2707 document; `1` selects the extended block
    /// ([`Self::extended`]).
    pub counter: u32,
    /// The extended block, `Some` when the counter is `1` in the 2707 grammar (the block is
    /// never stored in the old grammar). The writer stores it only there and refuses any
    /// `Some` value outside that condition.
    pub extended: Option<SubAssetExtended>,
    /// The second word that follows the counter (and the extended block) in the 2707 grammar
    /// (the value the old format stored here alone; meaning not known). The 2707 grammar
    /// always stores it (`None` is written as a zero); the old grammar never does, and the
    /// reader produces `None` for it.
    pub counter2: Option<u32>,
    /// The segments, each stored in its own folder (see [`Segment::folder`]).
    pub segments: Vec<Segment>,
}

const PHYSICAL_CHANGE_GUID: &str = "physicalChangeGuid";

impl SubAssetManifest {
    /// The folder of every segment, in [`Self::segments`] order (see [`segment_folders`]).
    #[must_use]
    pub fn segment_folders(&self) -> Vec<String> {
        segment_folders(&self.segments)
    }

    /// Parse a whole sub-asset `Manifest.dat`.
    ///
    /// # Errors
    ///
    /// [`F3dError::Truncated`], [`F3dError::TrailingData`] or [`F3dError::Invalid`] (an
    /// unsupported format constant).
    pub fn parse(data: &[u8]) -> Result<Self> {
        let mut r = Reader::new(data, SUB);
        let name = r.wide()?;
        let asset_id = r.wide()?;
        let version_id = r.wide()?;
        let asset_type = r.narrow()?;
        let sub_at = r.pos();
        let format_constant = r.u32()?;
        if format_constant > FORMAT_CONSTANT_2707 {
            return Err(F3dError::NewerSchema(format!(
                "{SUB} revision {format_constant} is above {FORMAT_CONSTANT_2707}"
            )));
        }
        if format_constant != FORMAT_CONSTANT && format_constant != FORMAT_CONSTANT_2707 {
            return Err(F3dError::invalid(
                SUB,
                Some(sub_at),
                format!(
                    "format constant {format_constant} (expected {FORMAT_CONSTANT} or {FORMAT_CONSTANT_2707})"
                ),
            ));
        }
        let modules = ModuleVersions::read(&mut r)?;
        let base_asset_type = r.narrow()?;
        let flag = r.u8()?;
        let sub_type = r.narrow()?;
        let n = r.count(20)?;
        // In converted mesh documents the single entry here is a named property,
        // with a narrow key and a wide GUID, instead of an asset dependency.
        let physical_change_guid = if format_constant == FORMAT_CONSTANT_2707
            && n == 1
            && r.clone().narrow_bytes().ok() == Some(PHYSICAL_CHANGE_GUID.as_bytes())
        {
            r.narrow_bytes()?;
            Some(r.wide()?)
        } else {
            None
        };
        let n = if physical_change_guid.is_some() { 0 } else { n };
        let mut dependencies = Vec::with_capacity(capacity_for::<Dependency>(n));
        for _ in 0..n {
            dependencies.push(Dependency {
                kind: r.u32()?,
                asset_id: r.wide()?,
                version_id: r.wide()?,
                flag: r.u32()?,
                value: r.u32()?,
            });
        }
        let counter = r.u32()?;
        // The 2707 grammar stores an extended block between the counter and the second word
        // when, and only when, the counter is `1`.
        let extended = if format_constant == FORMAT_CONSTANT_2707 && counter == 1 {
            let zero = r.u32()?;
            let guid_a = r.wide()?;
            let guid_b = r.wide()?;
            let flag = r.u32()?;
            let count = r.u32()?;
            let zero_guid = r.wide()?;
            Some(SubAssetExtended {
                zero,
                guid_a,
                guid_b,
                flag,
                count,
                zero_guid,
            })
        } else {
            None
        };
        let counter2 = if format_constant == FORMAT_CONSTANT_2707 {
            Some(r.u32()?)
        } else {
            None
        };
        let n = r.count(12)?;
        let mut segments = Vec::with_capacity(capacity_for::<Segment>(n));
        for _ in 0..n {
            segments.push(Segment {
                index: r.u32()?,
                name: r.narrow()?,
                segment_type: r.narrow()?,
            });
        }
        r.finish()?;
        Ok(Self {
            name,
            asset_id,
            version_id,
            asset_type,
            format_constant,
            modules,
            base_asset_type,
            flag,
            sub_type,
            physical_change_guid,
            dependencies,
            counter,
            extended,
            counter2,
            segments,
        })
    }

    /// Append the encoded manifest to `out`.
    ///
    /// # Errors
    ///
    /// [`F3dError::Invalid`] when a count does not fit in 32 bits, or when an extended block
    /// is stored outside the 2707 grammar with a counter of `1` (the only place the parser
    /// reads one).
    pub fn write(&self, out: &mut Vec<u8>) -> Result<()> {
        put_wide(out, &self.name, SUB)?;
        put_wide(out, &self.asset_id, SUB)?;
        put_wide(out, &self.version_id, SUB)?;
        put_narrow(out, &self.asset_type, SUB)?;
        put_u32(out, self.format_constant);
        self.modules.write(out, SUB)?;
        put_narrow(out, &self.base_asset_type, SUB)?;
        out.push(self.flag);
        put_narrow(out, &self.sub_type, SUB)?;
        if let Some(guid) = &self.physical_change_guid {
            if self.format_constant != FORMAT_CONSTANT_2707 || !self.dependencies.is_empty() {
                return Err(F3dError::invalid(
                    SUB,
                    None,
                    "physical change GUID requires a 2707 manifest without dependencies",
                ));
            }
            put_u32(out, 1);
            put_narrow(out, &PHYSICAL_CHANGE_GUID.into(), SUB)?;
            put_wide(out, guid, SUB)?;
        } else {
            put_count(out, self.dependencies.len(), SUB)?;
        }
        for d in &self.dependencies {
            put_u32(out, d.kind);
            put_wide(out, &d.asset_id, SUB)?;
            put_wide(out, &d.version_id, SUB)?;
            put_u32(out, d.flag);
            put_u32(out, d.value);
        }
        put_u32(out, self.counter);
        // The extended block is stored exactly where the parser reads one: the 2707 grammar
        // with a counter of `1`. A manifest carrying one anywhere else cannot be read back.
        match &self.extended {
            Some(e) if self.format_constant == FORMAT_CONSTANT_2707 && self.counter == 1 => {
                put_u32(out, e.zero);
                put_wide(out, &e.guid_a, SUB)?;
                put_wide(out, &e.guid_b, SUB)?;
                put_u32(out, e.flag);
                put_u32(out, e.count);
                put_wide(out, &e.zero_guid, SUB)?;
            }
            Some(_) => {
                return Err(F3dError::invalid(
                    SUB,
                    None,
                    format!(
                        "extended block requires format constant {FORMAT_CONSTANT_2707} and counter 1 (got {} and {})",
                        self.format_constant, self.counter
                    ),
                ));
            }
            None => {}
        }
        if self.format_constant == FORMAT_CONSTANT_2707 {
            // The 2707 grammar always stores the second word; a missing value is stored as
            // a zero (no real document is known without one).
            put_u32(out, self.counter2.unwrap_or(0));
        }
        put_count(out, self.segments.len(), SUB)?;
        for s in &self.segments {
            put_u32(out, s.index);
            put_narrow(out, &s.name, SUB)?;
            put_narrow(out, &s.segment_type, SUB)?;
        }
        Ok(())
    }

    /// The encoded manifest.
    ///
    /// # Errors
    ///
    /// As [`Self::write`].
    pub fn to_vec(&self) -> Result<Vec<u8>> {
        let mut out = Vec::new();
        self.write(&mut out)?;
        Ok(out)
    }
}

#[cfg(test)]
mod tests {
    use std::mem::size_of;

    use super::*;

    fn sample_manifest() -> Manifest {
        let mut modules = ModuleVersions::default();
        modules.set("Application", 1);
        let mut m = Manifest::new_design(
            "7c06fbf2-a12d-407f-a4f0-9ffff1d7e657".into(),
            "c9e099db-bbb8-47b0-86c9-c9282211d1a7".into(),
            0x0800_FACE,
            modules,
            "e96ae757-a8f2-4ffe-a6d7-221e9b3491dc".into(),
            vec!["FusionAssetName".into()],
        );
        m.version_history = vec![m.version_id.clone()];
        m
    }

    #[test]
    fn manifest_round_trips_both_trailer_forms() {
        let mut m = sample_manifest();
        let bytes = m.to_vec().unwrap();
        assert_eq!(bytes[bytes.len() - 5..], [0, 0, 0, 0, 1]);
        assert_eq!(Manifest::parse(&bytes).unwrap(), m);
        m.original_file_name = Some("HexPozidriv.f3d".into());
        let bytes = m.to_vec().unwrap();
        assert_eq!(Manifest::parse(&bytes).unwrap(), m);
        assert_eq!(m.asset_folders(), ["FusionAssetName[Active]"]);
    }

    #[test]
    fn manifest_field_offsets_match_the_layout() {
        let bytes = sample_manifest().to_vec().unwrap();
        // Container version, type id, extension, two names, then the two GUIDs.
        assert_eq!(&bytes[..11], b"\x07\0\0\x003-2-0-0");
        assert_eq!(&bytes[0x0B..0x0F], &13u32.to_le_bytes());
        assert_eq!(&bytes[0x70..0x74], &36u32.to_le_bytes());
        assert_eq!(&bytes[0x108..0x10C], &0x0800_FACEu32.to_le_bytes());
        assert_eq!(&bytes[0x10C..0x110], &14u32.to_le_bytes());
    }

    #[test]
    fn any_nonzero_file_name_flag_means_no_name() {
        let m = sample_manifest();
        let mut bytes = m.to_vec().unwrap();
        *bytes.last_mut().unwrap() = 2;
        let parsed = Manifest::parse(&bytes).unwrap();
        assert_eq!(parsed.original_file_name, None);
        // The writer stores the flag as 1.
        assert_eq!(parsed.to_vec().unwrap(), m.to_vec().unwrap());
        bytes.push(0);
        assert!(Manifest::parse(&bytes).is_err());
    }

    #[test]
    fn writer_stores_its_own_type_fields() {
        let m = sample_manifest();
        let mut other = m.clone();
        other.container_version = "9-9-9-9".into();
        other.document_type = "OtherDocType".into();
        other.extension = ".xyz".into();
        other.type_name = "Fusion-Dokument".into();
        other.type_description = "Ein Fusion-Dokument".into();
        // A stored manifest carrying other values: those five fields, then the rest as the
        // writer stores it.
        let written = m.to_vec().unwrap();
        let mut head = Vec::new();
        put_narrow(&mut head, &NarrowString::from(CONTAINER_VERSION), TOP).unwrap();
        put_narrow(&mut head, &NarrowString::from(DOCUMENT_TYPE), TOP).unwrap();
        for s in [EXTENSION, DOCUMENT_TYPE_NAME, DOCUMENT_TYPE_DESCRIPTION] {
            put_wide(&mut head, &WideString::from(s), TOP).unwrap();
        }
        let mut stored = Vec::new();
        put_narrow(&mut stored, &other.container_version, TOP).unwrap();
        put_narrow(&mut stored, &other.document_type, TOP).unwrap();
        for s in [&other.extension, &other.type_name, &other.type_description] {
            put_wide(&mut stored, s, TOP).unwrap();
        }
        stored.extend_from_slice(&written[head.len()..]);
        // Any stored value is read as it is ...
        let parsed = Manifest::parse(&stored).unwrap();
        assert_eq!(parsed, other);
        // ... and the writer's own values are written in its place.
        assert_eq!(parsed.to_vec().unwrap(), written);
    }

    #[test]
    fn sub_asset_manifest_round_trips() {
        let mut modules = ModuleVersions::default();
        modules.set("Application", 82);
        modules.set("Server", 35);
        let m = SubAssetManifest {
            name: "Animation".into(),
            asset_id: "a".into(),
            version_id: "b".into(),
            asset_type: "AnimationAssetType".into(),
            format_constant: FORMAT_CONSTANT,
            modules,
            base_asset_type: BASE_ASSET_TYPE.into(),
            flag: 0,
            sub_type: NarrowString::default(),
            physical_change_guid: None,
            dependencies: vec![Dependency {
                kind: 0,
                asset_id: "c".into(),
                version_id: "d".into(),
                flag: 1,
                value: 3,
            }],
            counter: 3,
            extended: None,
            counter2: None,
            segments: vec![Segment::design()],
        };
        let bytes = m.to_vec().unwrap();
        assert_eq!(SubAssetManifest::parse(&bytes).unwrap(), m);
        assert_eq!(m.segment_folders(), ["Design1"]);
        assert!(SubAssetManifest::parse(&bytes[..bytes.len() - 1]).is_err());
    }

    #[test]
    fn segment_folders_count_occurrences_of_each_name() {
        let seg = |index, name: &str| Segment {
            index,
            name: name.into(),
            segment_type: name.into(),
        };
        // A repeated name gets the next occurrence number, whatever the segment index.
        assert_eq!(
            segment_folders(&[seg(0, "Design"), seg(7, "Design")]),
            ["Design1", "Design2"]
        );
        assert_eq!(
            segment_folders(&[
                seg(0, "Design"),
                seg(3, ACT_SEGMENT),
                seg(9, BROWSER_SEGMENT)
            ]),
            [
                "Design1",
                "FusionACTSegmentType1",
                "FusionBrowserSegmentType1"
            ]
        );
        // Names are compared byte for byte, so case matters.
        assert_eq!(
            segment_folders(&[seg(0, "design"), seg(1, "Design")]),
            ["design1", "Design1"]
        );
        assert_eq!(segment_folder("Design", 2), "Design2");
    }

    #[test]
    fn manifest_2707_round_trips() {
        let mut m = sample_manifest();
        m.format_constant = FORMAT_CONSTANT_2707;
        m.build_version = Some(0x0000_0002_0000_0001);
        m.trailing_name = Some("NA_EXPORT".into());
        let bytes = m.to_vec().unwrap();
        // The two words follow the format constant at 0x10C.
        assert_eq!(&bytes[0x10C..0x110], &FORMAT_CONSTANT_2707.to_le_bytes());
        assert_eq!(&bytes[0x110..0x114], &1u32.to_le_bytes());
        assert_eq!(&bytes[0x114..0x118], &2u32.to_le_bytes());
        // The trailing name ends the file even though the file-name flag is 1.
        let mut want = Vec::new();
        want.extend_from_slice(&9u32.to_le_bytes());
        for u in "NA_EXPORT".encode_utf16() {
            want.extend_from_slice(&u.to_le_bytes());
        }
        assert_eq!(&bytes[bytes.len() - 22..], want.as_slice());
        assert_eq!(Manifest::parse(&bytes).unwrap(), m);
        // The flag byte still precedes the optional original file name.
        m.original_file_name = Some("FlatHex_saved.f3d".into());
        let bytes = m.to_vec().unwrap();
        assert_eq!(Manifest::parse(&bytes).unwrap(), m);
    }

    #[test]
    fn sub_manifest_2707_round_trips() {
        let m = SubAssetManifest {
            name: "FusionAssetName".into(),
            asset_id: "e96ae757-a8f2-4ffe-a6d7-221e9b3491dc".into(),
            version_id: "53dc527a-7205-4c58-aa88-31c6ef34f14d".into(),
            asset_type: DESIGN_ASSET_TYPE.into(),
            format_constant: FORMAT_CONSTANT_2707,
            modules: ModuleVersions::default(),
            base_asset_type: BASE_ASSET_TYPE.into(),
            flag: 0,
            sub_type: NarrowString::default(),
            physical_change_guid: None,
            dependencies: Vec::new(),
            counter: 0,
            extended: None,
            counter2: Some(17),
            segments: vec![
                Segment::design_2707(),
                Segment {
                    index: 13,
                    name: ACT_SEGMENT.into(),
                    segment_type: ACT_SEGMENT.into(),
                },
                Segment {
                    index: 14,
                    name: BROWSER_SEGMENT.into(),
                    segment_type: BROWSER_SEGMENT.into(),
                },
            ],
        };
        let bytes = m.to_vec().unwrap();
        assert_eq!(SubAssetManifest::parse(&bytes).unwrap(), m);
        let mut converted = m.clone();
        converted.physical_change_guid = Some("f74a5c21-8cc1-44fd-907f-66b44ea34630".into());
        let encoded = converted.to_vec().unwrap();
        assert_eq!(SubAssetManifest::parse(&encoded).unwrap(), converted);
        converted.dependencies.push(Dependency::default());
        assert!(converted.to_vec().is_err());
        let folders = m.segment_folders();
        assert_eq!(
            folders,
            [
                "Design1",
                "FusionACTSegmentType1",
                "FusionBrowserSegmentType1"
            ]
        );
        // The design segment's name and type differ in the 2707 grammar.
        assert_eq!(m.segments[0].name.as_str(), Some(DESIGN_SEGMENT));
        assert_eq!(
            m.segments[0].segment_type.as_str(),
            Some(DESIGN_SEGMENT_TYPE)
        );
    }

    #[test]
    fn sub_manifest_extended_block_round_trips() {
        // The shape of the block in the two 2707 documents that store it (FlatPattern and
        // Animation sub-asset manifests of GenericModel_saved.f3d).
        let m = SubAssetManifest {
            name: "Animation".into(),
            asset_id: "035d3711-4b0e-4bc2-a8bc-950b4da0ea06".into(),
            version_id: "cdeb6f57-b76e-441f-b188-0bc84bcdb2b0".into(),
            asset_type: "AnimationAssetType".into(),
            format_constant: FORMAT_CONSTANT_2707,
            modules: ModuleVersions::default(),
            base_asset_type: BASE_ASSET_TYPE.into(),
            flag: 0,
            sub_type: NarrowString::default(),
            physical_change_guid: None,
            dependencies: Vec::new(),
            counter: 1,
            extended: Some(SubAssetExtended {
                zero: 0,
                guid_a: "035d3711-4b0e-4bc2-a8bc-950b4da0ea06".into(),
                guid_b: "cdeb6f57-b76e-441f-b188-0bc84bcdb2b0".into(),
                flag: 1,
                count: 3,
                zero_guid: "00000000-0000-0000-0000-000000000000".into(),
            }),
            counter2: Some(7),
            segments: vec![
                Segment::design_2707(),
                Segment {
                    index: 3,
                    name: ACT_SEGMENT.into(),
                    segment_type: "AnimationACTSegmentType".into(),
                },
            ],
        };
        let bytes = m.to_vec().unwrap();
        assert_eq!(SubAssetManifest::parse(&bytes).unwrap(), m);
        // The block follows the counter word: counter `1`, the zero word, then the first
        // GUID's length prefix (`36`).
        let mut marker = Vec::new();
        put_u32(&mut marker, 1);
        put_u32(&mut marker, 0);
        put_u32(&mut marker, 36);
        assert_eq!(
            bytes
                .windows(12)
                .filter(|w| *w == marker.as_slice())
                .count(),
            1
        );
        // The old grammar never stores the block, so a document in it carries none.
        let mut old = m.clone();
        old.format_constant = FORMAT_CONSTANT;
        old.extended = None;
        old.counter2 = None;
        assert_eq!(
            SubAssetManifest::parse(&old.to_vec().unwrap()).unwrap(),
            old
        );
    }

    #[test]
    fn wire_count_reservations_are_clamped() {
        // Every wire-count list in the manifest reserves a `Vec` whose in-memory entries are
        // larger than the wire element, so each reservation goes through `capacity_for`: on
        // 32-bit targets `n * size_of` must stay within the allocator's limit (`isize::MAX`).
        assert_eq!(
            capacity_for::<WideString>(usize::MAX),
            isize::MAX as usize / size_of::<WideString>()
        );
        assert_eq!(
            capacity_for::<Dependency>(usize::MAX),
            isize::MAX as usize / size_of::<Dependency>()
        );
        assert_eq!(
            capacity_for::<Segment>(usize::MAX),
            isize::MAX as usize / size_of::<Segment>()
        );
    }

    #[test]
    fn writer_rejects_extended_blocks_outside_the_2707_condition() {
        // The parser reads the extended block exactly for the 2707 grammar with a counter of
        // `1`; the writer refuses to store one anywhere else.
        let base = SubAssetManifest {
            name: "a".into(),
            asset_id: "b".into(),
            version_id: "c".into(),
            asset_type: DESIGN_ASSET_TYPE.into(),
            format_constant: FORMAT_CONSTANT_2707,
            modules: ModuleVersions::default(),
            base_asset_type: BASE_ASSET_TYPE.into(),
            flag: 0,
            sub_type: NarrowString::default(),
            physical_change_guid: None,
            dependencies: Vec::new(),
            counter: 1,
            extended: Some(SubAssetExtended {
                zero: 0,
                guid_a: WideString::from("035d3711-4b0e-4bc2-a8bc-950b4da0ea06"),
                guid_b: WideString::from("cdeb6f57-b76e-441f-b188-0bc84bcdb2b0"),
                flag: 1,
                count: 3,
                zero_guid: WideString::from("00000000-0000-0000-0000-000000000000"),
            }),
            counter2: Some(7),
            segments: Vec::new(),
        };
        // The condition itself stores fine.
        assert!(base.to_vec().is_ok());
        // The old grammar never stores the block.
        let mut old = base.clone();
        old.format_constant = FORMAT_CONSTANT;
        assert!(matches!(old.to_vec(), Err(F3dError::Invalid { .. })));
        // Neither does a counter other than `1`.
        let mut other = base;
        other.counter = 0;
        assert!(matches!(other.to_vec(), Err(F3dError::Invalid { .. })));
    }

    #[test]
    fn unknown_format_constants_are_rejected() {
        let mut m = sample_manifest();
        m.format_constant = 15;
        assert!(matches!(
            Manifest::parse(&m.to_vec().unwrap()),
            Err(F3dError::Invalid { .. })
        ));
        let mut s = SubAssetManifest {
            name: "a".into(),
            asset_id: "b".into(),
            version_id: "c".into(),
            asset_type: DESIGN_ASSET_TYPE.into(),
            format_constant: 15,
            modules: ModuleVersions::default(),
            base_asset_type: BASE_ASSET_TYPE.into(),
            flag: 0,
            sub_type: NarrowString::default(),
            physical_change_guid: None,
            dependencies: Vec::new(),
            counter: 1,
            extended: None,
            counter2: None,
            segments: Vec::new(),
        };
        assert!(matches!(
            SubAssetManifest::parse(&s.to_vec().unwrap()),
            Err(F3dError::Invalid { .. })
        ));
        s.format_constant = FORMAT_CONSTANT_2707;
        // A counter of `1` in the 2707 grammar selects the extended block, so the counter
        // moves off it here.
        s.counter = 0;
        s.counter2 = Some(2);
        assert!(SubAssetManifest::parse(&s.to_vec().unwrap()).is_ok());
    }
}
