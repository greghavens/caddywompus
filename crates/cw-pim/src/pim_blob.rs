//! The product-data blob a design archive may carry.
//!
//! Local documents never get a new blob: nothing creates the blob folder or names a part.
//! The part lives in the `PIM.BlobParts` folder directly under the asset's folder, under
//! whatever name the archive already gives it. An archive part whose extension is `.pim`
//! (letter case ignored) is the product-data blob: it is extracted and read as JSON when
//! the archive opens, and a part that cannot be extracted aborts the open as a corrupt
//! file. Whether a document holds a blob is whether that folder exists.
//!
//! The blob is never written back. Before each save every blob and every blob-part folder
//! of the asset is marked unused and only their owners mark them used again; the
//! product-data blob has no owner doing so. After a successful save every unused folder is
//! deleted from the archive before it is written and every unused blob is destroyed. So the
//! `.pim` part's old bytes reach the saved file only when another owner keeps its folder in
//! use, and once a save has succeeded the blob is gone for good. A failed save keeps
//! everything. A document that is saved without changes is not prepared at all and keeps
//! the part.

/// The extension of the blob part.
pub const PIM_BLOB_EXTENSION: &str = ".pim";
/// The name the blob folder is asked for by.
pub const PIM_BLOB_FOLDER_NAME: &str = "PIM";
/// The suffix of a blob-part folder in the archive.
pub const BLOB_PART_FOLDER_SUFFIX: &str = ".BlobParts";

/// The archive path of the blob folder under an asset folder:
/// `<asset folder>/PIM.BlobParts/`.
pub fn pim_blob_folder(asset_folder: &str) -> String {
    format!("{asset_folder}/{PIM_BLOB_FOLDER_NAME}{BLOB_PART_FOLDER_SUFFIX}/")
}

/// Whether a document holds a product-data blob: the asset's blob folder exists among the
/// archive's part names. The folder is looked up, never created.
pub fn document_contains_pim_blob<'a>(
    asset_folder: &str,
    part_names: impl IntoIterator<Item = &'a str>,
) -> bool {
    let folder = pim_blob_folder(asset_folder);
    part_names.into_iter().any(|p| p.starts_with(&folder))
}

/// Whether an archive part name is a product-data blob: its extension is `.pim`, letter
/// case ignored.
pub fn is_pim_blob_part(part_name: &str) -> bool {
    let b = part_name.as_bytes();
    b.len() >= 4 && b[b.len() - 4..].eq_ignore_ascii_case(PIM_BLOB_EXTENSION.as_bytes())
}

/// Opening an archive that holds a product-data blob part.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BlobOpenError {
    /// The part could not be extracted: the document does not open.
    CorruptFile,
}

/// Checks a product-data blob part on open: extraction failure aborts the open.
pub fn open_blob_part(extracted: Option<&[u8]>) -> Result<PimBlob, BlobOpenError> {
    match extracted {
        Some(_) => Ok(PimBlob { present: true }),
        None => Err(BlobOpenError::CorruptFile),
    }
}

/// The product-data blob of an open document.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PimBlob {
    present: bool,
}

/// How one save of the asset ended.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SaveContext {
    /// Whether the asset was changed or touched, so the save prepares and prunes it.
    pub asset_prepared: bool,
    /// Whether another owner marked the `.pim` part's folder used during this save.
    pub folder_kept_by_other_owner: bool,
    /// Whether the save succeeded.
    pub succeeded: bool,
}

impl PimBlob {
    /// Whether the document still holds the blob.
    pub fn is_present(&self) -> bool {
        self.present
    }

    /// Applies one save and returns whether the `.pim` part's existing bytes are in the
    /// saved file. The blob itself is never re-written.
    pub fn save(&mut self, ctx: SaveContext) -> bool {
        if !self.present {
            return false;
        }
        if !ctx.asset_prepared || !ctx.succeeded {
            return true;
        }
        self.present = false;
        ctx.folder_kept_by_other_owner
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn blob_parts_are_recognised_by_extension_ignoring_case() {
        assert!(is_pim_blob_part("Asset/X.BlobParts/root.pim"));
        assert!(is_pim_blob_part("Asset/X.BlobParts/ROOT.PIM"));
        assert!(is_pim_blob_part(".Pim"));
        assert!(!is_pim_blob_part("Asset/Breps.BlobParts/BREP.1.smbh"));
        assert!(!is_pim_blob_part("pim"));
        assert!(!is_pim_blob_part("root.pim.json"));
    }

    #[test]
    fn failed_extraction_aborts_the_open() {
        assert_eq!(open_blob_part(None), Err(BlobOpenError::CorruptFile));
        assert!(open_blob_part(Some(b"not json")).unwrap().is_present());
    }

    fn ctx(prepared: bool, kept: bool, ok: bool) -> SaveContext {
        SaveContext {
            asset_prepared: prepared,
            folder_kept_by_other_owner: kept,
            succeeded: ok,
        }
    }

    #[test]
    fn a_successful_save_drops_the_blob_unless_its_folder_is_kept() {
        let mut own_folder = open_blob_part(Some(b"{}")).unwrap();
        assert!(!own_folder.save(ctx(true, false, true)));
        assert!(!own_folder.is_present());
        assert!(!own_folder.save(ctx(true, true, true)));

        let mut shared = open_blob_part(Some(b"{}")).unwrap();
        assert!(shared.save(ctx(true, true, true)));
        assert!(!shared.is_present(), "the blob is destroyed all the same");
        assert!(
            !shared.save(ctx(true, true, true)),
            "nothing can write it again"
        );
    }

    #[test]
    fn failed_or_unprepared_saves_keep_the_blob() {
        let mut b = open_blob_part(Some(b"{}")).unwrap();
        assert!(b.save(ctx(true, false, false)));
        assert!(b.save(ctx(false, false, true)));
        assert!(b.is_present());
    }

    #[test]
    fn the_blob_folder_sits_under_the_asset_folder() {
        let asset = "FusionAssetName[Active]";
        assert_eq!(
            pim_blob_folder(asset),
            "FusionAssetName[Active]/PIM.BlobParts/"
        );
        let parts = [
            "FusionAssetName[Active]/Breps.BlobParts/BREP.1.smbh",
            "FusionAssetName[Active]/PIM.BlobParts/root.pim",
        ];
        assert!(document_contains_pim_blob(asset, parts));
        assert!(!document_contains_pim_blob(
            asset,
            parts[..1].iter().copied()
        ));
        assert!(!document_contains_pim_blob("Other", parts));
    }
}
