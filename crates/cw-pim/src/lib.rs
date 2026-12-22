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
//! - [`forge`]: product-data asset JSON;
//! - [`export`]: the assembly-relationship export of the active document, with its hashes;
//! - [`json_text`]: JSON text byte-exact with the original's JSON library;
//! - [`schema`]: product-data schema records and JSON Schema validation;
//! - [`fremont`]: recognizing the original's per-user product-data cache, which this
//!   product leaves untouched.
//!
//! Cloud product data (item numbers, releases, change orders, bills of materials, sync) has
//! no local effect and is not part of this crate.

#![warn(missing_docs)]

pub mod cjson;
pub mod configuration;
pub mod enums;
pub mod export;
pub mod forge;
pub mod fremont;
pub mod js_sort;
pub mod json_text;
pub mod pim_blob;
pub mod properties;
pub mod schema;
pub mod tagging;
pub mod tags;
pub mod topology;
