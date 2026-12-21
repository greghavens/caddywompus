//! `.adsklib` files (§7.4): the material-library containers used by the migrator and the
//! content service (`PhysicalMaterial.adsklib`, `assetlibrary_base.adsklib`,
//! `Favorites.adsklib`, `ExportedPhysicalMaterial.adsklib`,
//! `ExportedAssetlibrary_base.adsklib`, plus user libraries).
//!
//! Every observed file is a ZIP with every member deflated — and no directory entries at
//! all: the folders exist only implicitly through the member names. Each carries
//! `[Content_Types].xml`, `autodesk-design-package.xml`, `cnx.xml` and `core.xml` at the top
//! level, and under the GUID directory `core.xml`, `cnx.xml` and `Schemas/core.xml`, plus an
//! AssetData directory holding its own `core.xml` and `cnx.xml` and the streams; the version
//! member (`StreamVersionTable` or `StreamVersionTable.inf`) sits in AssetData too.
//! Versions are read per stream from the version member: LF-separated stream names followed
//! by a colon and a decimal version, with a comma after each of the first three lines. The
//! two property streams use 3.2, AssetLibVersion is 1.0. Empty property streams still hold
//! four little-endian words (136, `0xffffffff`, `0xffffffff`, 0).
//!
//! Extra members and opaque data are kept verbatim on a round trip; the per-record encoding
//! of the streams remains U-AL-1, and the identity of the fourth version stream remains
//! U-AL-32.

use crate::error::{MaterialsError, Result};
use cw_zip::format::Method;
use cw_zip::read::ZipArchive;
use cw_zip::write::{WriterOptions, ZipWriter};

/// Canonical member names (§7.4).
pub mod names {
    /// `[Content_Types].xml`, first member of every observed file.
    pub const CONTENT_TYPES: &str = "[Content_Types].xml";
    /// `autodesk-design-package.xml`.
    pub const DESIGN_PACKAGE: &str = "autodesk-design-package.xml";
    /// `cnx.xml` at the top level.
    pub const CNX: &str = "cnx.xml";
    /// `core.xml` (GUID directory and AssetData directory each carry one).
    pub const CORE: &str = "core.xml";
    /// `DefinitionIteratorProperties.bin`: one of the two property streams (version 3.2).
    pub const DEFINITION_ITERATOR_PROPERTIES: &str = "DefinitionIteratorProperties.bin";
    /// `InstanceProperties.bin`: the other property stream (version 3.2).
    pub const INSTANCE_PROPERTIES: &str = "InstanceProperties.bin";
    /// `AssetTableOfContents.bin` (version 5.1 or 3.1, per file).
    pub const ASSET_TABLE_OF_CONTENTS: &str = "AssetTableOfContents.bin";
    /// `StreamVersionTable`: the version member of Additive.adsklib and the empty
    /// Favorites.adsklib sample.
    pub const VERSION_TABLE: &str = "StreamVersionTable";
    /// `StreamVersionTable.inf`: the version member of Nonlinear Material Library.adsklib.
    pub const VERSION_TABLE_INF: &str = "StreamVersionTable.inf";
}

/// The property-stream version every observed file uses (§7.4).
pub const PROPERTY_STREAM_VERSION: &str = "3.2";

/// The AssetLibVersion version (§7.4).
pub const ASSET_LIB_VERSION: &str = "1.0";

/// One entry of the version file: a stream name and its decimal version, kept as text so a
/// round trip preserves the original spelling.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct VersionEntry {
    /// The stream name (left of the colon).
    pub name: String,
    /// The decimal version (right of the colon), without the trailing comma.
    pub version: String,
}

/// Parse a version file (§7.4): LF-separated `name:version` lines with a comma after each
/// of the first three lines. Empty lines are skipped; the comma is stripped from any line
/// that carries one.
pub fn parse_version_file(data: &[u8]) -> Result<Vec<VersionEntry>> {
    let text = std::str::from_utf8(data)
        .map_err(|e| MaterialsError::AdskLib(format!("version file is not UTF-8: {e}")))?;
    let mut out = Vec::new();
    for line in text.split('\n') {
        let line = line.trim_end_matches(['\r', ',']);
        if line.is_empty() {
            continue;
        }
        let (name, version) = line.split_once(':').ok_or_else(|| {
            MaterialsError::AdskLib(format!("version line without a colon: {line}"))
        })?;
        out.push(VersionEntry {
            name: name.to_string(),
            version: version.to_string(),
        });
    }
    Ok(out)
}

/// One member of the container: its name and its decoded bytes, kept verbatim.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Member {
    /// The member name, exactly as stored in the ZIP.
    pub name: String,
    /// The decoded member bytes (opaque; the per-record encoding is U-AL-1).
    pub data: Vec<u8>,
}

/// A parsed `.adsklib`: every member (files and directory entries) in ZIP order. A
/// directory member is one whose name ends in `/`; its data is empty.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct AdskLib {
    /// Members in ZIP order.
    pub members: Vec<Member>,
}

impl AdskLib {
    /// Parse a whole container. Extra members and opaque data survive verbatim.
    pub fn parse(data: &[u8]) -> Result<Self> {
        let archive = ZipArchive::new(data)
            .map_err(|e| MaterialsError::AdskLib(format!("ZIP parse failed: {e}")))?;
        let mut members = Vec::with_capacity(archive.len());
        for entry in archive.entries() {
            let name = entry
                .name()
                .ok_or_else(|| MaterialsError::AdskLib("member without a name".into()))?
                .to_string();
            let bytes = if entry.is_dir() {
                Vec::new()
            } else {
                archive
                    .read(entry)
                    .map_err(|e| {
                        MaterialsError::AdskLib(format!("member {name:?} unreadable: {e}"))
                    })?
                    .into_owned()
            };
            members.push(Member { name, data: bytes });
        }
        Ok(Self { members })
    }

    /// Write the container back. §7.4: every observed file is a ZIP "with every member
    /// deflated", so every file member is forced to method 8 regardless of size (cw-zip's
    /// default [`method_for_size`](cw_zip::write::method_for_size) would store members of
    /// four bytes or fewer); directory entries are written as folders.
    pub fn write(&self) -> Result<Vec<u8>> {
        let mut writer = ZipWriter::new(Vec::new(), WriterOptions::default());
        for member in &self.members {
            let result = if member.name.ends_with('/') {
                writer.add_directory(&member.name)
            } else {
                writer.add_file_with_method(&member.name, &member.data, Method::Deflated)
            };
            result.map_err(|e| {
                MaterialsError::AdskLib(format!("member {:?} rejected: {e}", member.name))
            })?;
        }
        writer
            .finish()
            .map_err(|e| MaterialsError::AdskLib(format!("ZIP write failed: {e}")))
    }

    /// The bytes of the member with this name, when present.
    pub fn member(&self, name: &str) -> Option<&[u8]> {
        self.members
            .iter()
            .find(|m| m.name == name)
            .map(|m| m.data.as_slice())
    }

    /// The version member (`StreamVersionTable` or `StreamVersionTable.inf`, §7.4).
    pub fn version_file(&self) -> Option<&[u8]> {
        self.member(names::VERSION_TABLE)
            .or_else(|| self.member(names::VERSION_TABLE_INF))
    }

    /// The decoded version entries, when a version member is present.
    pub fn versions(&self) -> Result<Vec<VersionEntry>> {
        self.version_file()
            .map(parse_version_file)
            .unwrap_or_else(|| {
                Err(MaterialsError::AdskLib(
                    "no StreamVersionTable member".into(),
                ))
            })
    }
}

/// The empty property stream (§7.4): four little-endian words — 136, `0xffffffff`,
/// `0xffffffff`, 0 — sixteen bytes in total.
#[must_use]
pub fn empty_property_stream() -> [u8; 16] {
    let mut out = [0u8; 16];
    out[0..4].copy_from_slice(&136u32.to_le_bytes());
    out[4..8].copy_from_slice(&u32::MAX.to_le_bytes());
    out[8..12].copy_from_slice(&u32::MAX.to_le_bytes());
    out[12..16].copy_from_slice(&0u32.to_le_bytes());
    out
}

/// Build the canonical §7.4 layout for a GUID directory and an
/// `AssetTableOfContents` version: the three top-level XML members, the GUID directory with
/// `core.xml`, `cnx.xml`, `Schemas/` and `AssetData/`, AssetData's own `core.xml` and
/// `cnx.xml`, the three streams (both property streams empty, the table of contents empty)
/// and the version member with the four documented entries. Placeholder XML stands in for
/// the recorded content (none was captured); the streams are empty, so this is the shape of
/// the empty Favorites sample apart from the member-count question of U-AL-32.
#[must_use]
pub fn reference_layout(guid: &str, toc_version: &str) -> AdskLib {
    let placeholder = b"<?xml version=\"1.0\" encoding=\"utf-8\"?>\n";
    let version_file = format!(
        "DefinitionIteratorProperties:{property},\nInstanceProperties:{property},\nAssetTableOfContents:{toc},\nAssetLibVersion:{lib}",
        property = PROPERTY_STREAM_VERSION,
        toc = toc_version,
        lib = ASSET_LIB_VERSION,
    );
    let mut members = vec![
        Member {
            name: names::CONTENT_TYPES.to_string(),
            data: placeholder.to_vec(),
        },
        Member {
            name: names::DESIGN_PACKAGE.to_string(),
            data: placeholder.to_vec(),
        },
        Member {
            name: names::CNX.to_string(),
            data: placeholder.to_vec(),
        },
        Member {
            name: format!("{guid}/{}", names::CORE),
            data: placeholder.to_vec(),
        },
        Member {
            name: format!("{guid}/{}", names::CNX),
            data: placeholder.to_vec(),
        },
        Member {
            name: format!("{guid}/AssetData/{}", names::CORE),
            data: placeholder.to_vec(),
        },
        Member {
            name: format!("{guid}/AssetData/{}", names::CNX),
            data: placeholder.to_vec(),
        },
        Member {
            name: format!("{guid}/AssetData/{}", names::DEFINITION_ITERATOR_PROPERTIES),
            data: empty_property_stream().to_vec(),
        },
        Member {
            name: format!("{guid}/AssetData/{}", names::INSTANCE_PROPERTIES),
            data: empty_property_stream().to_vec(),
        },
        Member {
            name: format!("{guid}/AssetData/{}", names::ASSET_TABLE_OF_CONTENTS),
            data: Vec::new(),
        },
        Member {
            name: names::VERSION_TABLE.to_string(),
            data: version_file.into_bytes(),
        },
    ];
    // The Schemas/ folder is a directory member; the writer recreates folders from the
    // member names, but an empty folder needs a member of its own to survive the round
    // trip, so record it explicitly.
    members.push(Member {
        name: format!("{guid}/Schemas/"),
        data: Vec::new(),
    });
    AdskLib { members }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn empty_property_stream_is_four_le_words() {
        let stream = empty_property_stream();
        assert_eq!(stream.len(), 16);
        assert_eq!(&stream[0..4], &136u32.to_le_bytes());
        assert_eq!(&stream[4..8], &u32::MAX.to_le_bytes());
        assert_eq!(&stream[8..12], &u32::MAX.to_le_bytes());
        assert_eq!(&stream[12..16], &0u32.to_le_bytes());
    }

    #[test]
    fn reference_layout_has_the_documented_members() {
        let lib = reference_layout("abc-guid", "5.1");
        assert!(lib.member(names::CONTENT_TYPES).is_some());
        assert!(lib.member(names::DESIGN_PACKAGE).is_some());
        assert!(lib.member(names::CNX).is_some());
        assert!(lib.member("abc-guid/core.xml").is_some());
        assert!(lib.member("abc-guid/cnx.xml").is_some());
        assert!(lib.member("abc-guid/AssetData/core.xml").is_some());
        assert!(lib.member("abc-guid/AssetData/cnx.xml").is_some());
        assert_eq!(
            lib.member("abc-guid/AssetData/DefinitionIteratorProperties.bin"),
            Some(empty_property_stream().as_slice())
        );
        assert!(lib.member("abc-guid/Schemas/").is_some());
        assert!(lib.versions().is_ok());
    }

    #[test]
    fn version_file_parses_with_commas_on_the_first_three_lines() {
        let lib = reference_layout("g", "3.1");
        let entries = lib.versions().unwrap();
        assert_eq!(entries.len(), 4);
        assert_eq!(entries[0].name, "DefinitionIteratorProperties");
        assert_eq!(entries[0].version, "3.2");
        assert_eq!(entries[1].name, "InstanceProperties");
        assert_eq!(entries[1].version, "3.2");
        assert_eq!(entries[2].name, "AssetTableOfContents");
        assert_eq!(entries[2].version, "3.1");
        assert_eq!(entries[3].name, "AssetLibVersion");
        assert_eq!(entries[3].version, "1.0");
        // The raw file carries the comma after each of the first three lines.
        let raw = lib.version_file().unwrap();
        let text = std::str::from_utf8(raw).unwrap();
        for (i, line) in text.lines().enumerate() {
            if i < 3 {
                assert!(line.ends_with(','), "line {i} carries the comma");
            }
        }
    }

    #[test]
    fn version_file_rejects_a_line_without_a_colon() {
        assert!(parse_version_file(b"DefinitionIteratorProperties:3.2\nbroken\n").is_err());
    }

    #[test]
    fn round_trip_keeps_members_and_opaque_data() {
        let mut lib = reference_layout("g", "5.1");
        // Extra member with opaque data (§7.4: keep extra members on round trip).
        lib.members.push(Member {
            name: "g/AssetData/Resources/extra.bin".to_string(),
            data: vec![0xde, 0xad, 0xbe, 0xef, 0x00, 0x11],
        });
        let bytes = lib.write().unwrap();
        let reparsed = AdskLib::parse(&bytes).unwrap();
        assert_eq!(reparsed.members.len(), lib.members.len());
        for (a, b) in reparsed.members.iter().zip(&lib.members) {
            assert_eq!(a.name, b.name);
            assert_eq!(a.data, b.data);
        }
    }

    #[test]
    fn written_members_are_deflated() {
        let lib = reference_layout("g", "5.1");
        let bytes = lib.write().unwrap();
        // Scan local file headers for the compression method (8 = deflated); directory
        // members are allowed to be stored.
        let mut deflated = 0;
        let mut stored_files = 0;
        let mut pos = 0;
        while let Some(i) = bytes[pos..].windows(4).position(|w| w == b"PK\x03\x04") {
            let start = pos + i;
            let method = u16::from_le_bytes([bytes[start + 8], bytes[start + 9]]);
            let name_len = u16::from_le_bytes([bytes[start + 26], bytes[start + 27]]) as usize;
            let name = &bytes[start + 30..start + 30 + name_len];
            if name.ends_with(b"/") {
                // Directory entry: method not checked.
            } else if method == 8 {
                deflated += 1;
            } else if method == 0 {
                stored_files += 1;
            }
            pos = start + 4;
        }
        assert!(deflated >= 8, "the XML and stream members are deflated");
        // Only the empty Schemas/ folder and the empty table of contents may be stored;
        // both are empty or directory members, so no file member larger than four bytes
        // is stored.
        assert_eq!(stored_files, 0, "no oversized member is stored");
    }

    #[test]
    fn parse_rejects_non_zip() {
        assert!(AdskLib::parse(b"not a zip").is_err());
    }
}
