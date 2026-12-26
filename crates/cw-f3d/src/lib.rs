//! Typed reader and byte-exact writer for Fusion design documents (`.f3d`).
//!
//! A design document is a ZIP archive (read and written with `cw-zip`) that holds:
//!
//! * `Manifest.dat`: document type, identity GUIDs, build stamp, module versions and the list
//!   of sub-assets ([`Manifest`]);
//! * `Properties.dat` and `ComponentReferenceData.json` ([`Properties`],
//!   [`ComponentReferenceData`]);
//! * one folder per sub-asset (`FusionAssetName[Active]/` for the active design), each with
//!   its own `Manifest.dat` ([`SubAssetManifest`]), a design segment in `Design1/`
//!   (`MetaStream.dat` + `BulkStream.dat`, see [`Design`], [`MetaStream`]), blob parts in
//!   `*.BlobParts/` folders (binary bodies read with `cw-sab`, material packages kept opaque,
//!   images) and a `Previews/small.png` thumbnail ([`preview`]).
//!
//! [`F3dDocument`] opens an archive lazily (each part is inflated and parsed on first access,
//! Stored members and record bodies are borrowed rather than copied), exposes every part through
//! typed accessors, checks the format's invariants ([`F3dDocument::check`]) and saves the
//! document back. A save is stamped as Fusion stamps it (the current UTC time,
//! [`SaveStamp::Now`]); with the opened archive's stamp ([`SaveStamp::Kept`]) saving an unedited
//! document reproduces the original archive byte for byte, and so does
//! [`SaveOptions::reencode`], which re-encodes every part from its parsed form and recompresses
//! every member.
//!
//! The `.c3d` native container mapping lives in [`c3d`]: [`to_c3d`] writes a document as a
//! section container, [`from_c3d`] rebuilds it, and the round trip is byte-identical.
//!
//! ```
//! use cw_f3d::{
//!     Design, F3dDocument, Manifest, MetaHeader, ModuleVersions, Properties, RecordData,
//!     SaveOptions, SaveStamp, Segment, SubAssetManifest, TypeEntry,
//! };
//! use std::borrow::Cow;
//!
//! // Build a minimal document from typed parts.
//! let mut doc = F3dDocument::new();
//! let folder = "FusionAssetName[Active]";
//! doc.set_manifest(Manifest::new_design(
//!     "7c06fbf2-a12d-407f-a4f0-9ffff1d7e657".into(),
//!     "c9e099db-bbb8-47b0-86c9-c9282211d1a7".into(),
//!     0x0800_FACE,
//!     ModuleVersions::default(),
//!     "e96ae757-a8f2-4ffe-a6d7-221e9b3491dc".into(),
//!     vec!["FusionAssetName".into()],
//! ));
//! doc.set_properties(Properties::default());
//! doc.set_sub_asset_manifest(folder, SubAssetManifest {
//!     name: "FusionAssetName".into(),
//!     asset_id: "e96ae757-a8f2-4ffe-a6d7-221e9b3491dc".into(),
//!     version_id: "53dc527a-7205-4c58-aa88-31c6ef34f14d".into(),
//!     asset_type: "FusionAssetType".into(),
//!     format_constant: 14,
//!     modules: ModuleVersions::default(),
//!     base_asset_type: "Neutron3DAssetType".into(),
//!     flag: 0,
//!     sub_type: Default::default(),
//!     physical_change_guid: None,
//!     dependencies: Vec::new(),
//!     counter: 1,
//!     extended: None,
//!     counter2: None,
//!     segments: vec![Segment::design()],
//! });
//! let types = vec![TypeEntry {
//!     id: "98542EB9-A4F2-4137-A808-DBB5B3CD6159".into(),
//!     ..TypeEntry::default()
//! }];
//! let records = [RecordData {
//!     type_index: 0,
//!     id: 0,
//!     root_name: Cow::Borrowed(b"AssetSettings"),
//!     body: Cow::Borrowed(&[0]),
//!     section: None,
//! }];
//! let design = Design::build(MetaHeader::design(0x0800_FACE), types, &records, 1).unwrap();
//! doc.set_design(folder, "Design1", design);
//! assert!(doc.check().is_empty());
//! let options = SaveOptions {
//!     stamp: SaveStamp::Kept,
//!     ..SaveOptions::default()
//! };
//! let bytes = doc.save(&options).unwrap();
//!
//! // Open it again.
//! let doc = F3dDocument::open(&bytes).unwrap();
//! let active = doc.active_sub_asset().unwrap();
//! let design = active.design().unwrap();
//! assert_eq!(design.root("AssetSettings").unwrap().id(), 0);
//! assert_eq!(doc.save(&options).unwrap(), bytes);
//! ```

#![warn(missing_docs)]

pub mod assembly_tracking;
pub mod asset_migrate;
pub mod blob;
pub mod c3d;
pub mod codec;
pub mod creation;
pub mod design;
pub mod document;
pub mod error;
pub mod f3z;
pub mod manifest;
pub mod member_defaults;
pub mod member_sets;
pub mod member_sets_generated;
pub mod members;
pub mod meta;
pub mod migrate;
pub mod migrators;
pub mod paramesh;
pub mod prefix;
pub mod preview;
pub mod properties;
pub mod recipe;
pub mod registry;
pub mod schema;
mod setup_defaults;
pub mod typed;

pub use blob::{BlobKind, BlobName, BlobReference};
pub use c3d::{from_c3d, to_c3d};
pub use codec::{ModuleVersion, ModuleVersions, NarrowString, WideString};
pub use design::{BaseSection, Design, Issue, Record, RecordData, RecordHeader, Rule, SectionData};
pub use document::{
    BlobPart, DocumentIssue, DocumentRule, F3dDocument, SaveOptions, SaveStamp, SubAsset,
};
pub use error::{F3dError, Result};
pub use manifest::{Dependency, Manifest, Segment, SubAssetExtended, SubAssetManifest};
pub use meta::{
    CrossReference, IndexEntry, LoadContext, MetaHeader, MetaStream, Migrator, TypeEntry,
    TypeHierarchy,
};
pub use preview::{Png, PreviewPatterns, PreviewSize};
pub use properties::{ComponentReference, ComponentReferenceData, Properties};
