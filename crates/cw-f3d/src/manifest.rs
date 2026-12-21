//! The document manifest (`Manifest.dat` at the top of the archive) and the sub-asset manifests
//! (`<SubAsset>/Manifest.dat`).

use crate::codec::{
    ModuleVersions, NarrowString, Reader, WideString, put_count, put_narrow, put_u32, put_wide,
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
/// The constant stored after the build stamp of the document manifest and after the asset
/// type of every sub-asset manifest (its meaning is not known).
pub const FORMAT_CONSTANT: u32 = 14;
/// Asset type id of a design sub-asset.
pub const DESIGN_ASSET_TYPE: &str = "FusionAssetType";
/// Base asset type stored in every sub-asset manifest.
pub const BASE_ASSET_TYPE: &str = "Neutron3DAssetType";
/// Segment type (and name) of the design segment.
pub const DESIGN_SEGMENT: &str = "Design";
/// Suffix of the folder name of the active sub-asset.
pub const ACTIVE_SUFFIX: &str = "[Active]";

const TOP: &str = "Manifest.dat";
const SUB: &str = "sub-asset Manifest.dat";

/// The document manifest: document type, identity, versions and the list of sub-assets.
#[derive(Clone, Debug, PartialEq, Eq, Hash)]
pub struct Manifest {
    /// Container format version ([`CONTAINER_VERSION`] in every known document; any value is
    /// accepted).
    pub container_version: NarrowString,
    /// Document type id ([`DOCUMENT_TYPE`]).
    pub document_type: NarrowString,
    /// File extension ([`EXTENSION`]).
    pub extension: WideString,
    /// Display name of the document type, as the saving application spelled it.
    pub type_name: WideString,
    /// Description of the document type, as the saving application spelled it.
    pub type_description: WideString,
    /// Document identity GUID (shared by documents derived from one another).
    pub document_id: WideString,
    /// Version identity GUID; the last element of [`Self::version_history`] when that list is
    /// not empty.
    pub version_id: WideString,
    /// Build stamp of the saving application; the same value is in every design stream header.
    pub build_stamp: u32,
    /// [`FORMAT_CONSTANT`].
    pub format_constant: u32,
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
            modules,
            version_history: Vec::new(),
            flag: 0,
            active_asset_id,
            asset_names,
            reserved: 0,
            original_file_name: None,
        }
    }

    /// Parse a whole `Manifest.dat`.
    ///
    /// # Errors
    ///
    /// [`F3dError::Truncated`], [`F3dError::TrailingData`] or [`F3dError::Invalid`] (a
    /// file-name flag other than 0 or 1).
    pub fn parse(data: &[u8]) -> Result<Self> {
        let mut r = Reader::new(data, TOP);
        let container_version = r.narrow()?;
        if !container_version_supported(&container_version) {
            return Err(F3dError::invalid(
                TOP,
                Some(0),
                format!("unsupported container version {container_version}"),
            ));
        }
        let document_type = r.narrow()?;
        let extension = r.wide()?;
        let type_name = r.wide()?;
        let type_description = r.wide()?;
        let document_id = r.wide()?;
        let version_id = r.wide()?;
        let build_stamp = r.u32()?;
        let format_constant = r.u32()?;
        let modules = ModuleVersions::read(&mut r)?;
        let n = r.count(4)?;
        let mut version_history = Vec::with_capacity(n);
        for _ in 0..n {
            version_history.push(r.wide()?);
        }
        let flag = r.u8()?;
        let active_asset_id = r.wide()?;
        let n = r.count(4)?;
        let mut asset_names = Vec::with_capacity(n);
        for _ in 0..n {
            asset_names.push(r.wide()?);
        }
        let reserved = r.u32()?;
        let at = r.pos();
        let original_file_name = match r.u8()? {
            1 => None,
            0 => Some(r.wide()?),
            other => {
                return Err(F3dError::invalid(
                    TOP,
                    Some(at),
                    format!("file-name flag {other} (expected 0 or 1)"),
                ));
            }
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
            modules,
            version_history,
            flag,
            active_asset_id,
            asset_names,
            reserved,
            original_file_name,
        })
    }

    /// Append the encoded manifest to `out`.
    ///
    /// # Errors
    ///
    /// [`F3dError::Invalid`] when a count does not fit in 32 bits.
    pub fn write(&self, out: &mut Vec<u8>) -> Result<()> {
        put_narrow(out, &self.container_version, TOP)?;
        put_narrow(out, &self.document_type, TOP)?;
        put_wide(out, &self.extension, TOP)?;
        put_wide(out, &self.type_name, TOP)?;
        put_wide(out, &self.type_description, TOP)?;
        put_wide(out, &self.document_id, TOP)?;
        put_wide(out, &self.version_id, TOP)?;
        put_u32(out, self.build_stamp);
        put_u32(out, self.format_constant);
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

/// Whether the reader accepts a document with container version `version`.
///
/// Every known document has [`CONTAINER_VERSION`]; how Fusion treats another value is not
/// known, so any value is accepted (and written back unchanged).
#[must_use]
pub fn container_version_supported(version: &NarrowString) -> bool {
    let _ = version;
    true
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
    /// Segment type ([`DESIGN_SEGMENT`]).
    pub segment_type: NarrowString,
    /// Segment name ([`DESIGN_SEGMENT`]).
    pub name: NarrowString,
}

impl Segment {
    /// The design segment: index 0, type and name [`DESIGN_SEGMENT`].
    #[must_use]
    pub fn design() -> Self {
        Self {
            index: 0,
            segment_type: DESIGN_SEGMENT.into(),
            name: DESIGN_SEGMENT.into(),
        }
    }

    /// Name of the folder that holds this segment's streams (see [`segment_folder`]).
    #[must_use]
    pub fn folder(&self) -> String {
        segment_folder(&self.name.to_string(), self.index)
    }
}

/// Name of the folder that holds the streams of segment number `index` called `name`: the
/// name followed by `index + 1` (`Design1` for the design segment).
///
/// Only the design segment has been seen; that the number is the index plus one, rather than
/// a separate counter, is not confirmed.
#[must_use]
pub fn segment_folder(name: &str, index: u32) -> String {
    format!("{name}{}", u64::from(index) + 1)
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
    /// Assets this one depends on.
    pub dependencies: Vec<Dependency>,
    /// A counter (meaning not known).
    pub counter: u32,
    /// The segments, each stored in its own folder (see [`Segment::folder`]).
    pub segments: Vec<Segment>,
}

impl SubAssetManifest {
    /// Parse a whole sub-asset `Manifest.dat`.
    ///
    /// # Errors
    ///
    /// [`F3dError::Truncated`] or [`F3dError::TrailingData`].
    pub fn parse(data: &[u8]) -> Result<Self> {
        let mut r = Reader::new(data, SUB);
        let name = r.wide()?;
        let asset_id = r.wide()?;
        let version_id = r.wide()?;
        let asset_type = r.narrow()?;
        let format_constant = r.u32()?;
        let modules = ModuleVersions::read(&mut r)?;
        let base_asset_type = r.narrow()?;
        let flag = r.u8()?;
        let sub_type = r.narrow()?;
        let n = r.count(20)?;
        let mut dependencies = Vec::with_capacity(n);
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
        let n = r.count(12)?;
        let mut segments = Vec::with_capacity(n);
        for _ in 0..n {
            segments.push(Segment {
                index: r.u32()?,
                segment_type: r.narrow()?,
                name: r.narrow()?,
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
            dependencies,
            counter,
            segments,
        })
    }

    /// Append the encoded manifest to `out`.
    ///
    /// # Errors
    ///
    /// [`F3dError::Invalid`] when a count does not fit in 32 bits.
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
        put_count(out, self.dependencies.len(), SUB)?;
        for d in &self.dependencies {
            put_u32(out, d.kind);
            put_wide(out, &d.asset_id, SUB)?;
            put_wide(out, &d.version_id, SUB)?;
            put_u32(out, d.flag);
            put_u32(out, d.value);
        }
        put_u32(out, self.counter);
        put_count(out, self.segments.len(), SUB)?;
        for s in &self.segments {
            put_u32(out, s.index);
            put_narrow(out, &s.segment_type, SUB)?;
            put_narrow(out, &s.name, SUB)?;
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
    use super::*;

    fn sample_manifest() -> Manifest {
        let mut modules = ModuleVersions::default();
        modules.set("Application", 1);
        let mut m = Manifest::new_design(
            "7c06fbf2-a12d-407f-a4f0-9ffff1d7e657".into(),
            "c9e099db-bbb8-47b0-86c9-c9282211d1a7".into(),
            0x0800_2A36,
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
        assert_eq!(&bytes[0x108..0x10C], &0x0800_2A36u32.to_le_bytes());
        assert_eq!(&bytes[0x10C..0x110], &14u32.to_le_bytes());
    }

    #[test]
    fn bad_file_name_flag_is_rejected() {
        let mut bytes = sample_manifest().to_vec().unwrap();
        *bytes.last_mut().unwrap() = 2;
        assert!(matches!(
            Manifest::parse(&bytes),
            Err(F3dError::Invalid { .. })
        ));
        bytes.push(0);
        assert!(Manifest::parse(&bytes).is_err());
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
            dependencies: vec![Dependency {
                kind: 0,
                asset_id: "c".into(),
                version_id: "d".into(),
                flag: 1,
                value: 3,
            }],
            counter: 3,
            segments: vec![Segment::design()],
        };
        let bytes = m.to_vec().unwrap();
        assert_eq!(SubAssetManifest::parse(&bytes).unwrap(), m);
        assert_eq!(m.segments[0].folder(), "Design1");
        assert!(SubAssetManifest::parse(&bytes[..bytes.len() - 1]).is_err());
    }
}
