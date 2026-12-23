//! `cw-pim`: the local part of product data management.
//!
//! - [`tags`]: the tag and custom-attribute records stored in body files, read and written
//!   byte for byte;
//! - [`topology`]: how those tags follow splits, merges and history rolls, and how material
//!   and pattern tags are put on faces;
//! - [`tagging`]: the feature tag managers' versions, cap ids and face-role queries;
//! - [`enums`]: the codes stored in feature-face tags;
//! - [`properties`]: component product properties and default part numbers;
//! - [`configuration`]: configured-design tables loaded from the design itself;
//! - [`pim_blob`]: the product-data blob part of a design archive, which saves drop;
//! - [`export`]: the assembly-relationship export of the active document, with its hashes;
//! - [`json_text`]: JSON text byte-exact with the original's JSON library;
//! - [`schema`]: product-data schema records and JSON Schema validation;
//! - [`cjson`]: decimal numbers read as C `strtod` reads them.
//!
//! Cloud product data (item numbers, releases, change orders, bills of materials, sync,
//! asset JSON and the cloud store's local cache) has no local effect and is not part of this
//! crate.

#![warn(missing_docs)]

pub mod asm_interface;
pub mod asm_operation_context;
pub mod attrib_edit;
pub mod cjson;
pub mod configuration;
pub mod copy_callback;
pub mod duplicate_tags;
pub mod enums;
pub mod export;
pub mod json_text;
pub mod legacy_recipe;
pub mod match_context;
pub mod pim_blob;
pub mod properties;
pub mod recipe;
pub mod recipe_data;
pub mod restore_context;
pub mod schema;
pub mod tag_info;
pub mod tagging;
pub mod tags;
pub mod topology;
pub mod tracking;
pub mod uv_data;
