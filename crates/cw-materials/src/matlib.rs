//! Material-library containers (`.matlib`, §7.4) used by the migrator and the content
//! service (`PhysicalMaterial.matlib`, `assetlibrary_base.matlib`, `Favorites.matlib`,
//! `ExportedPhysicalMaterial.matlib`, `ExportedAssetlibrary_base.matlib`, plus user
//! libraries).
//!
//! Every observed file is a ZIP with every member deflated — and no directory entries at
//! all: the folders exist only implicitly through the member names. Each carries
//! `[Content_Types].xml`, the design-package member, `cnx.xml` and `core.xml` at the top
//! level, and under the GUID directory `core.xml`, `cnx.xml` and `Schemas/core.xml`, plus an
//! AssetData directory holding its own `core.xml` and `cnx.xml` and the streams; the version
//! member (`StreamVersionTable` or `StreamVersionTable.inf`) sits in AssetData too.
//! Versions are read per stream from the version member: LF-separated stream names followed
//! by a colon and a decimal version, with a comma after each of the first three lines. The
//! two property streams use 3.2, AssetLibVersion is 1.0. Empty property streams still hold
//! four little-endian words (136, `0xffffffff`, `0xffffffff`, 0).
//!
//! Extra members and opaque data are kept verbatim on a round trip; the crate keeps the
//! per-record encoding of the streams opaque (it reads and writes member bytes without
//! interpreting them). The version member lists four entries —
//! `AssetTableOfContents`, the two property streams and `AssetLibVersion` — but no observed
//! container carries a stream for the fourth: `AssetLibVersion` has no member.

use crate::error::{MaterialsError, Result};
use cw_zip::format::Method;
use cw_zip::read::ZipArchive;
use cw_zip::write::{WriterOptions, ZipWriter};

/// Canonical member names (§7.4).
pub mod names {
    /// `[Content_Types].xml`, first member of every observed file.
    pub const CONTENT_TYPES: &str = "[Content_Types].xml";
    /// The design-package member, under our own name. A container read from disk keeps the
    /// member names it was stored with; only new layouts use this one.
    pub const DESIGN_PACKAGE: &str = "design-package.xml";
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
    /// `StreamVersionTable`: the version member of the additive library and the empty
    /// favourites sample; lives under `<GUID>/AssetData/`.
    pub const VERSION_TABLE: &str = "StreamVersionTable";
    /// `StreamVersionTable.inf`: the version member of the nonlinear material library;
    /// lives under `<GUID>/AssetData/`.
    pub const VERSION_TABLE_INF: &str = "StreamVersionTable.inf";
}

/// The property-stream version every observed file uses (§7.4).
pub const PROPERTY_STREAM_VERSION: &str = "3.2";

/// The AssetLibVersion version (§7.4).
pub const ASSET_LIB_VERSION: &str = "1.0";

/// Read limits for [`MatLib::parse_with_limits`]: how much decoded data one member and the
/// whole container may declare in the central directory. The declared sizes are checked
/// before any member is decoded, so an archive declaring sizes past the budget is rejected
/// without inflating anything.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ReadLimits {
    /// Maximum bytes one member may declare.
    pub max_member_bytes: usize,
    /// Maximum bytes the whole container may declare across all members together.
    pub max_total_bytes: usize,
}

/// Default per-member limit. The largest member of the three observed libraries declares
/// 71,688 bytes, so the limit leaves roughly a thousandfold margin while still capping how
/// much one member can force the decoder to retain.
pub const DEFAULT_MAX_MEMBER_BYTES: usize = 64 * 1024 * 1024;
/// Default cumulative limit across all members. The largest observed container declares
/// 301,867 bytes in total.
pub const DEFAULT_MAX_TOTAL_BYTES: usize = 256 * 1024 * 1024;

impl Default for ReadLimits {
    fn default() -> Self {
        Self {
            max_member_bytes: DEFAULT_MAX_MEMBER_BYTES,
            max_total_bytes: DEFAULT_MAX_TOTAL_BYTES,
        }
    }
}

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
        .map_err(|e| MaterialsError::MatLib(format!("version file is not UTF-8: {e}")))?;
    let mut out = Vec::new();
    for line in text.split('\n') {
        let line = line.trim_end_matches(['\r', ',']);
        if line.is_empty() {
            continue;
        }
        let (name, version) = line.split_once(':').ok_or_else(|| {
            MaterialsError::MatLib(format!("version line without a colon: {line}"))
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
    /// The decoded member bytes (opaque; this crate never decodes stream records).
    pub data: Vec<u8>,
}

/// A parsed material-library container: every member (files and directory entries) in ZIP order. A
/// directory member is one whose name ends in `/`; its data is empty.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct MatLib {
    /// Members in ZIP order.
    pub members: Vec<Member>,
}

impl MatLib {
    /// Parse a whole container with the default [`ReadLimits`]. Extra members and opaque
    /// data survive verbatim.
    pub fn parse(data: &[u8]) -> Result<Self> {
        Self::parse_with_limits(data, &ReadLimits::default())
    }

    /// Parse a whole container, enforcing `limits` on the sizes declared in the central
    /// directory.
    ///
    /// The budget check runs before any member is decoded: every member's declared size and
    /// the running total of all declared sizes must fit the budget. An archive whose central
    /// directory declares sizes past the budget is rejected without inflating anything, so a
    /// container cannot force the decoder to retain more than
    /// `limits.max_total_bytes` bytes.
    pub fn parse_with_limits(data: &[u8], limits: &ReadLimits) -> Result<Self> {
        let archive = ZipArchive::new(data)
            .map_err(|e| MaterialsError::MatLib(format!("ZIP parse failed: {e}")))?;
        // Budget check on the declared sizes, before decoding any member.
        let mut total: u64 = 0;
        for entry in archive.entries() {
            let declared = entry.size();
            if declared > limits.max_member_bytes as u64 {
                return Err(MaterialsError::MatLib(format!(
                    "member {:?} declares {declared} bytes, over the per-member budget of {}",
                    entry.name().unwrap_or("<unnamed>"),
                    limits.max_member_bytes
                )));
            }
            total = total
                .checked_add(declared)
                .ok_or_else(|| MaterialsError::MatLib("declared member sizes overflow".into()))?;
            if total > limits.max_total_bytes as u64 {
                return Err(MaterialsError::MatLib(format!(
                    "members declare {total} bytes in total, over the container budget of {}",
                    limits.max_total_bytes
                )));
            }
        }
        let mut members = Vec::with_capacity(archive.len());
        for entry in archive.entries() {
            let name = entry
                .name()
                .ok_or_else(|| MaterialsError::MatLib("member without a name".into()))?
                .to_string();
            let bytes = if entry.is_dir() {
                Vec::new()
            } else {
                archive
                    .read(entry)
                    .map_err(|e| {
                        MaterialsError::MatLib(format!("member {name:?} unreadable: {e}"))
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
                MaterialsError::MatLib(format!("member {:?} rejected: {e}", member.name))
            })?;
        }
        writer
            .finish()
            .map_err(|e| MaterialsError::MatLib(format!("ZIP write failed: {e}")))
    }

    /// The bytes of the member with this name, when present.
    pub fn member(&self, name: &str) -> Option<&[u8]> {
        self.members
            .iter()
            .find(|m| m.name == name)
            .map(|m| m.data.as_slice())
    }

    /// The version member (§7.4): the member whose name leaf is `StreamVersionTable` or
    /// `StreamVersionTable.inf`. In every observed file it sits under `<GUID>/AssetData/`,
    /// so the lookup matches the name leaf rather than the whole path.
    pub fn version_file(&self) -> Option<&[u8]> {
        self.members
            .iter()
            .find(|m| {
                let leaf = m
                    .name
                    .rsplit_once('/')
                    .map_or(m.name.as_str(), |(_, leaf)| leaf);
                leaf == names::VERSION_TABLE || leaf == names::VERSION_TABLE_INF
            })
            .map(|m| m.data.as_slice())
    }

    /// The decoded version entries, when a version member is present.
    pub fn versions(&self) -> Result<Vec<VersionEntry>> {
        self.version_file()
            .map(parse_version_file)
            .unwrap_or_else(|| {
                Err(MaterialsError::MatLib(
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
/// `AssetTableOfContents` version. This is the member set of the empty favourites sample
/// (13 members, all deflated, no directory entries — the folders exist only implicitly
/// through the member names), with the design-package member under our own name: the four top-level XML members, the GUID
/// directory with `core.xml` and `cnx.xml`, `Schemas/core.xml`, and the AssetData directory
/// with its own `core.xml`, `cnx.xml`, the version member, the two (empty) property streams
/// and the (empty) table of contents. The version member content matches the observed
/// 104-byte form: `AssetTableOfContents` first, a comma after each of the first three lines,
/// LF endings, trailing newline. The loaded libraries add `Schemas/*Schema.xml` members (and
/// `Resources/` trees) beside this core; placeholder XML stands in for the recorded content
/// (none was captured).
#[must_use]
pub fn reference_layout(guid: &str, toc_version: &str) -> MatLib {
    let placeholder = b"<?xml version=\"1.0\" encoding=\"utf-8\"?>\n";
    let version_file = format!(
        "AssetTableOfContents:{toc},\nDefinitionIteratorProperties:{property},\nInstanceProperties:{property},\nAssetLibVersion:{lib}\n",
        property = PROPERTY_STREAM_VERSION,
        toc = toc_version,
        lib = ASSET_LIB_VERSION,
    );
    let members = vec![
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
            name: names::CORE.to_string(),
            data: placeholder.to_vec(),
        },
        Member {
            name: format!("{guid}/{}", names::CNX),
            data: placeholder.to_vec(),
        },
        Member {
            name: format!("{guid}/{}", names::CORE),
            data: placeholder.to_vec(),
        },
        Member {
            name: format!("{guid}/Schemas/{}", names::CORE),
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
            name: format!("{guid}/AssetData/{}", names::VERSION_TABLE),
            data: version_file.into_bytes(),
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
    ];
    MatLib { members }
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
    fn reference_layout_is_the_observed_empty_sample_shape() {
        let lib = reference_layout("abc-guid", "3.1");
        // The 13 members of the empty favourites sample, in the layout's order.
        let expected: &[&str] = &[
            "[Content_Types].xml",
            "design-package.xml",
            "cnx.xml",
            "core.xml",
            "abc-guid/cnx.xml",
            "abc-guid/core.xml",
            "abc-guid/Schemas/core.xml",
            "abc-guid/AssetData/core.xml",
            "abc-guid/AssetData/cnx.xml",
            "abc-guid/AssetData/StreamVersionTable",
            "abc-guid/AssetData/DefinitionIteratorProperties.bin",
            "abc-guid/AssetData/InstanceProperties.bin",
            "abc-guid/AssetData/AssetTableOfContents.bin",
        ];
        let names: Vec<&str> = lib.members.iter().map(|m| m.name.as_str()).collect();
        assert_eq!(names, expected);
        // No directory entries: the folders exist only implicitly through the member names.
        assert!(lib.members.iter().all(|m| !m.name.ends_with('/')));
        // The two property streams are the 16-byte empty streams; the table of contents is
        // empty, exactly as in the sample.
        assert_eq!(
            lib.member("abc-guid/AssetData/DefinitionIteratorProperties.bin"),
            Some(empty_property_stream().as_slice())
        );
        assert_eq!(
            lib.member("abc-guid/AssetData/InstanceProperties.bin"),
            Some(empty_property_stream().as_slice())
        );
        assert_eq!(
            lib.member("abc-guid/AssetData/AssetTableOfContents.bin"),
            Some(&[][..])
        );
        assert!(lib.versions().is_ok());
    }

    #[test]
    fn version_file_parses_with_commas_on_the_first_three_lines() {
        let lib = reference_layout("g", "3.1");
        let entries = lib.versions().unwrap();
        assert_eq!(entries.len(), 4);
        assert_eq!(entries[0].name, "AssetTableOfContents");
        assert_eq!(entries[0].version, "3.1");
        assert_eq!(entries[1].name, "DefinitionIteratorProperties");
        assert_eq!(entries[1].version, "3.2");
        assert_eq!(entries[2].name, "InstanceProperties");
        assert_eq!(entries[2].version, "3.2");
        assert_eq!(entries[3].name, "AssetLibVersion");
        assert_eq!(entries[3].version, "1.0");
        // The raw file matches the observed 104-byte form: AssetTableOfContents first, a
        // comma after each of the first three lines, LF endings, trailing newline.
        let raw = lib.version_file().unwrap();
        assert_eq!(raw.len(), 104);
        assert_eq!(
            std::str::from_utf8(raw).unwrap(),
            "AssetTableOfContents:3.1,\nDefinitionIteratorProperties:3.2,\nInstanceProperties:3.2,\nAssetLibVersion:1.0\n"
        );
        // The member sits under AssetData in every observed file; the lookup matches the
        // name leaf, including the `.inf` spelling of the Nonlinear library.
        let mut lib = reference_layout("g", "3.1");
        let idx = lib
            .members
            .iter()
            .position(|m| m.name == "g/AssetData/StreamVersionTable")
            .unwrap();
        lib.members[idx].name = "g/AssetData/StreamVersionTable.inf".to_string();
        assert!(lib.version_file().is_some(), "the .inf leaf is found too");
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
        let reparsed = MatLib::parse(&bytes).unwrap();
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
        // Inspect the written ZIP through cw-zip's reader: every member is deflated and
        // there are no directory entries, exactly as in the observed files.
        let archive = ZipArchive::new(&bytes).expect("written archive re-parses");
        assert_eq!(archive.len(), lib.members.len(), "member count");
        for entry in archive.entries() {
            assert!(!entry.is_dir(), "no directory entries in the written file");
            assert_eq!(
                entry.method(),
                Some(Method::Deflated),
                "{:?} is deflated",
                entry.name()
            );
        }
    }

    #[test]
    fn parse_rejects_non_zip() {
        assert!(MatLib::parse(b"not a zip").is_err());
    }

    #[test]
    fn parse_enforces_the_declared_size_budgets() {
        let lib = reference_layout("g", "5.1");
        let bytes = lib.write().unwrap();
        // The default budget accepts the reference layout (550 bytes declared in total,
        // largest member 104 bytes).
        MatLib::parse_with_limits(&bytes, &ReadLimits::default()).unwrap();
        // A per-member cap below the largest member's declared size rejects the container.
        let tight_member = ReadLimits {
            max_member_bytes: 64,
            max_total_bytes: usize::MAX,
        };
        let err = MatLib::parse_with_limits(&bytes, &tight_member).unwrap_err();
        assert!(err.to_string().contains("per-member budget"), "{err}");
        // A cumulative cap below the sum of declared sizes rejects the container.
        let tight_total = ReadLimits {
            max_member_bytes: usize::MAX,
            max_total_bytes: 64,
        };
        let err = MatLib::parse_with_limits(&bytes, &tight_total).unwrap_err();
        assert!(err.to_string().contains("container budget"), "{err}");
    }

    #[test]
    fn budget_check_rejects_before_decoding() {
        let mut lib = reference_layout("g", "5.1");
        // An incompressible member so its deflate payload is long enough that corrupting
        // its first bytes stays inside the payload.
        let mut data = Vec::with_capacity(4096);
        let mut state = 0x1234_5678u32;
        for _ in 0..4096 {
            state = state.wrapping_mul(1664525).wrapping_add(1013904223);
            data.push((state >> 24) as u8);
        }
        lib.members.push(Member {
            name: "g/AssetData/big.bin".to_string(),
            data,
        });
        let mut bytes = lib.write().unwrap();
        // Corrupt the deflate stream of the last member (the last local file header), so
        // decoding it would fail; the central directory still declares the true size, so
        // only the budget check can reject the archive before the decoder ever runs.
        let start = bytes
            .windows(4)
            .rposition(|w| w == b"PK\x03\x04")
            .expect("a local file header");
        let name_len = u16::from_le_bytes([bytes[start + 26], bytes[start + 27]]) as usize;
        let extra_len = u16::from_le_bytes([bytes[start + 28], bytes[start + 29]]) as usize;
        let payload = start + 30 + name_len + extra_len;
        bytes[payload..payload + 16].fill(0);

        // Without a tight budget the corrupted member fails at decode time.
        let err = MatLib::parse(&bytes).unwrap_err();
        assert!(err.to_string().contains("unreadable"), "{err}");
        // With a tight per-member budget the archive is rejected on its declared sizes,
        // before the decoder runs.
        let tight = ReadLimits {
            max_member_bytes: 1024,
            max_total_bytes: usize::MAX,
        };
        let err = MatLib::parse_with_limits(&bytes, &tight).unwrap_err();
        assert!(err.to_string().contains("per-member budget"), "{err}");
    }
}
