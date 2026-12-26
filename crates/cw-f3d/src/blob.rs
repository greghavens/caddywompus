//! Blob parts: binary bodies (`.smb`, `.smbh`), material packages (`.protein`), design
//! configuration parts (`.dsgcfg`, `.dsgcfgrule`), the physical-material member
//! (`PersistMembers.physmat`) and images (`Image.<guid>.<extension>`), each stored as its own
//! member in a `*.BlobParts` folder of a sub-asset. Every kind except the physical-material
//! member is referenced by file name from exactly one record of the sub-asset's
//! `BulkStream.dat`; no known document references the physical-material member, and an image
//! part no record references is dropped when the document is saved.

use cw_sab::{Restore, SabFile};
use cw_zip::ZipArchive;

use crate::error::Result;

/// Folder of the binary bodies.
pub const BREPS_FOLDER: &str = "Breps.BlobParts";
/// Folder of the material packages.
pub const PROTEIN_FOLDER: &str = "ProteinAssets.BlobParts";
/// Folder of images (canvases, decals).
pub const IMAGES_FOLDER: &str = "Images.BlobParts";
/// Folder of the design configuration parts.
pub const DESIGN_CONFIGURATION_FOLDER: &str = "DesignConfigurationTable.BlobParts";
/// File-name prefix of binary bodies.
pub const BODY_PREFIX: &str = "BREP";
/// File-name prefix of material packages.
pub const PROTEIN_PREFIX: &str = "ProteinAsset";
/// File name of the physical-material member: the only `.physmat` part of any known
/// document, and the only blob part no record references.
pub const PERSIST_MEMBERS_PHYSMAT: &str = "PersistMembers.physmat";

/// What a blob part holds.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum BlobKind {
    /// A binary body without history (`.smb`).
    Body,
    /// A binary body with its modelling history (`.smbh`).
    BodyHistory,
    /// A material package (`.protein`), itself a ZIP archive; kept as opaque bytes.
    Protein,
    /// The physical-material member ([`PERSIST_MEMBERS_PHYSMAT`] of [`PROTEIN_FOLDER`]): the
    /// magic `BMAP` and the material identities and names of the sub-asset. No known
    /// document references it by file name from a record.
    Physmat,
    /// An image (any member of [`IMAGES_FOLDER`]).
    Image,
    /// A design configuration part of [`DESIGN_CONFIGURATION_FOLDER`] (`.dsgcfg`,
    /// `.dsgcfgrule`): a JSON object recording the document's design configuration. Every
    /// part of the corpus is the empty object `{}`.
    DesignConfiguration,
    /// Indexed triangle geometry stored in a `.paramesh` member.
    ParaMesh,
    /// Any other member of a `*.BlobParts` folder.
    Other,
}

impl BlobKind {
    /// The kind of the member `file_name` in blob folder `folder`, or `None` when `folder` is
    /// not a blob folder (its name does not end with `.BlobParts`).
    #[must_use]
    pub fn classify(folder: &str, file_name: &str) -> Option<Self> {
        if !folder.ends_with(".BlobParts") {
            return None;
        }
        let ext = file_name.rsplit_once('.').map_or("", |(_, e)| e);
        Some(match (folder, ext) {
            ("ParaMeshGeometry.BlobParts", "paramesh") => Self::ParaMesh,
            (BREPS_FOLDER, "smb") => Self::Body,
            (BREPS_FOLDER, "smbh") => Self::BodyHistory,
            (PROTEIN_FOLDER, "protein") => Self::Protein,
            (PROTEIN_FOLDER, "physmat") => Self::Physmat,
            (IMAGES_FOLDER, _) => Self::Image,
            (DESIGN_CONFIGURATION_FOLDER, "dsgcfg" | "dsgcfgrule") => Self::DesignConfiguration,
            _ => Self::Other,
        })
    }

    /// Whether the part is a binary body ([`Self::Body`] or [`Self::BodyHistory`]).
    #[must_use]
    pub const fn is_body(self) -> bool {
        matches!(self, Self::Body | Self::BodyHistory)
    }
}

/// The parts of a blob file name `<prefix>.<guid>.<extension>`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct BlobName<'n> {
    /// The prefix (for example [`BODY_PREFIX`]).
    pub prefix: &'n str,
    /// The GUID text (36 characters).
    pub guid: &'n str,
    /// The extension without the dot.
    pub extension: &'n str,
}

impl<'n> BlobName<'n> {
    /// Split `name`; `None` unless it is a non-empty alphanumeric prefix, a dot, a GUID in the
    /// 8-4-4-4-12 hexadecimal layout, a dot and a non-empty alphanumeric extension.
    #[must_use]
    pub fn parse(name: &'n str) -> Option<Self> {
        let (prefix, rest) = name.split_once('.')?;
        let (guid, extension) = rest.split_once('.')?;
        let word = |s: &str| !s.is_empty() && s.bytes().all(|b| b.is_ascii_alphanumeric());
        (word(prefix) && word(extension) && is_guid(guid.as_bytes())).then_some(Self {
            prefix,
            guid,
            extension,
        })
    }

    /// The file name for a part with these components.
    #[must_use]
    pub fn format(prefix: &str, guid: &str, extension: &str) -> String {
        format!("{prefix}.{guid}.{extension}")
    }
}

/// File-name prefix of image parts.
pub const IMAGE_PREFIX: &str = "Image";

/// The file name of a new image part of [`IMAGES_FOLDER`] with identity `guid`, holding a
/// source image whose file extension is `source_extension` (with or without its dot):
/// `Image.<guid in lowercase>.<extension>`. The extension is lowercased; `jpeg` becomes `jpg`,
/// `tiff` becomes `tif`, and a missing or empty one becomes `jpg`. The part holds the source
/// file's bytes unchanged.
#[must_use]
pub fn image_part_name(guid: &str, source_extension: Option<&str>) -> String {
    let ext = source_extension
        .map(|e| e.trim_start_matches('.').to_ascii_lowercase())
        .unwrap_or_default();
    let ext = match ext.as_str() {
        "" | "jpeg" => "jpg",
        "tiff" => "tif",
        other => other,
    };
    BlobName::format(IMAGE_PREFIX, &guid.to_ascii_lowercase(), ext)
}

/// Whether a record's image reference `recorded` names the image part `file_name`. Image
/// names are compared ignoring ASCII case, and any name is accepted: neither the prefix nor
/// the GUID is checked when reading.
#[must_use]
pub fn image_name_matches(file_name: &str, recorded: &str) -> bool {
    file_name.eq_ignore_ascii_case(recorded)
}

/// Whether `text` is a GUID in the 8-4-4-4-12 hexadecimal layout (either case).
#[must_use]
pub fn is_guid(text: &[u8]) -> bool {
    text.len() == 36
        && text.iter().enumerate().all(|(i, &b)| match i {
            8 | 13 | 18 | 23 => b == b'-',
            _ => b.is_ascii_hexdigit(),
        })
}

/// A blob part name stored in a record.
#[derive(Clone, Debug, PartialEq, Eq, Hash)]
pub struct BlobReference {
    /// The object whose record holds the name (`None` if the offset is outside every record).
    pub record_id: Option<u64>,
    /// Byte offset of the stored wide string (its length prefix) in `BulkStream.dat`.
    pub offset: u64,
    /// The referenced member's file name, without folder.
    pub name: String,
}

const MIN_NAME_UNITS: usize = 1 + 1 + 36 + 1 + 1;
const MAX_NAME_UNITS: usize = 255;

/// Find every wide string in `bulk` whose content is a blob file name ([`BlobName::parse`]),
/// as (offset of the length prefix, name) pairs in stream order.
#[must_use]
pub fn scan_blob_references(bulk: &[u8]) -> Vec<(usize, String)> {
    let mut found = Vec::new();
    let mut units = String::new();
    let mut p = 0;
    while p + 4 + 2 * MIN_NAME_UNITS <= bulk.len() {
        let n = u32::from_le_bytes([bulk[p], bulk[p + 1], bulk[p + 2], bulk[p + 3]]) as usize;
        if !(MIN_NAME_UNITS..=MAX_NAME_UNITS).contains(&n) || p + 4 + 2 * n > bulk.len() {
            p += 1;
            continue;
        }
        let text = &bulk[p + 4..p + 4 + 2 * n];
        units.clear();
        let ascii = text.as_chunks::<2>().0.iter().all(|u| {
            let ok = u[1] == 0 && u[0].is_ascii_graphic();
            if ok {
                units.push(char::from(u[0]));
            }
            ok
        });
        if ascii && BlobName::parse(&units).is_some() {
            found.push((p, units.clone()));
            p += 4 + 2 * n;
        } else {
            p += 1;
        }
    }
    found
}

/// A binary body part of `kind`, parsed with the body format reader as Fusion restores it:
/// a body with history ([`BlobKind::BodyHistory`]) with its history section, any other
/// without, both carrying on past problems.
///
/// # Errors
///
/// The body reader's error for a malformed stream.
pub fn parse_body(data: &[u8], kind: BlobKind) -> Result<SabFile<'_>> {
    let restore = if kind == BlobKind::BodyHistory {
        Restore::FUSION_HISTORY
    } else {
        Restore::FUSION_BODY
    };
    Ok(SabFile::parse(data, restore)?)
}

/// A material package opened as the ZIP archive it is. Its content is not interpreted.
///
/// # Errors
///
/// The ZIP reader's error for a malformed package.
pub fn open_protein(data: &[u8]) -> Result<ZipArchive<'_>> {
    Ok(ZipArchive::new(data)?)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn names_and_kinds() {
        let n = BlobName::parse("BREP.abe83f41-701b-4fd5-ae01-0e7ac62a11e2.smb").unwrap();
        assert_eq!(n.prefix, "BREP");
        assert_eq!(n.extension, "smb");
        assert_eq!(
            BlobName::format(n.prefix, n.guid, n.extension),
            "BREP.abe83f41-701b-4fd5-ae01-0e7ac62a11e2.smb"
        );
        assert!(BlobName::parse("BREP.abe83f41-701b-4fd5-ae01-0e7ac62a11e2").is_none());
        assert!(BlobName::parse("BREP.xbe83f41-701b-4fd5-ae01-0e7ac62a11e2.smb").is_none());
        assert_eq!(
            BlobKind::classify(BREPS_FOLDER, "a.smbh"),
            Some(BlobKind::BodyHistory)
        );
        assert_eq!(
            BlobKind::classify(PROTEIN_FOLDER, "a.protein"),
            Some(BlobKind::Protein)
        );
        assert_eq!(
            BlobKind::classify(PROTEIN_FOLDER, "PersistMembers.physmat"),
            Some(BlobKind::Physmat)
        );
        assert_eq!(
            BlobKind::classify(IMAGES_FOLDER, "a.png"),
            Some(BlobKind::Image)
        );
        assert_eq!(
            BlobKind::classify(
                DESIGN_CONFIGURATION_FOLDER,
                "DesignConfigurationTable.a.dsgcfg"
            ),
            Some(BlobKind::DesignConfiguration)
        );
        assert_eq!(
            BlobKind::classify(
                DESIGN_CONFIGURATION_FOLDER,
                "DesignConfigurationRule.a.dsgcfgrule"
            ),
            Some(BlobKind::DesignConfiguration)
        );
        assert_eq!(
            BlobKind::classify("X.BlobParts", "a.bin"),
            Some(BlobKind::Other)
        );
        assert_eq!(BlobKind::classify("Design1", "a.smb"), None);
    }

    #[test]
    fn scanner_finds_wide_names() {
        let name = "ProteinAsset.c065dfe8-dd4e-4c5c-b6be-604e547570b4.protein";
        let mut bulk = vec![1, 2, 3];
        bulk.extend_from_slice(&(name.len() as u32).to_le_bytes());
        for b in name.bytes() {
            bulk.extend_from_slice(&[b, 0]);
        }
        bulk.extend_from_slice(&[0; 9]);
        assert_eq!(scan_blob_references(&bulk), [(3, name.to_owned())]);
        // A narrow string with the same text is not a reference.
        let mut narrow = (name.len() as u32).to_le_bytes().to_vec();
        narrow.extend_from_slice(name.as_bytes());
        assert!(scan_blob_references(&narrow).is_empty());
    }
}
