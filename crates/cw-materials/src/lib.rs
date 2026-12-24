//! Material and appearance libraries for design archives: the SPD container format
//! (`library.spdc`, `prism_library.spdc`), the asset/property data model it carries, and the
//! behaviors of the small XML side-cars and `MaterialLibraryMigrator`.
//!
//! The container is a custom binary format (magic `spd!`), not a ZIP archive: a 48-byte header,
//! a run of 16-byte-aligned zlib-compressed segments, and a compressed XML index last. See the
//! [`checksum`] module for the container's lookup3-variant checksum and [`spd`] for the
//! reader/writer.
//!
//! ```
//! // The checksum of a stored segment, computed with the container's primary/secondary seeds.
//! let hash = cw_materials::checksum::checksum(b"some stored segment bytes");
//! // An independent vector from the verified model: the empty input finalizes to this
//! // constant (seeds 0xdeadbeef/0 plus length 0).
//! assert_eq!(cw_materials::checksum::checksum(b""), 0xdeadbf10deadbf10);
//! // The checksum is input-sensitive: flipping one byte changes the result.
//! assert_ne!(hash, cw_materials::checksum::checksum(b"some stored segment beyts"));
//! ```

pub mod api;
pub mod atom;
pub mod catalog;
pub mod checksum;
pub mod content;
pub mod document;
pub mod error;
pub mod interop;
pub mod json_float;
pub mod libpackage;
pub mod localization;
pub mod matlib;
pub mod migrator;
pub mod model;
pub mod mtlx;
pub mod native;
pub mod package_meta;
pub mod physical;
pub mod schema;
pub mod spd;
pub mod store;
pub mod xmlcars;
pub mod xmlmini;
