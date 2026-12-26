//! `cw-ai-automation`: the local AI and automation services of caddywompus.
//!
//! The crate holds the local half of Fusion's AI and automation surface (the ai map
//! §1.5 scope table): the MCP server with its settings keys, URL pattern and command
//! line (§2), the CRUD tool surface over the active local design — Read (§3), Create
//! (§4), Update (§5), Delete (§6) and Execute (§7) — the feature recognition service
//! (§11), the design compute server surface (§12) and the Automated Modeling timeline
//! persistence (§10). Cloud features are out of scope (§9).
//!
//! The electronics tool surface (§8) reads the `cw-electronics` document model: the
//! `MCP.ElectronicsRead` tool and its discovery and schema resources ([`electronics`],
//! [`electronics_catalog`]) list the 60 entity classes of the open schematic, board or
//! linked design and query their rows, filters and pagination.

#![warn(missing_docs)]

pub mod apidoc;
pub mod automated_modeling;
pub mod blends;
pub mod brep_geometry;
pub mod compute;
pub mod create;
pub mod delete;
pub mod electronics;
pub mod electronics_catalog;
pub mod execute;
pub mod feature_chamfer;
pub mod feature_chamfer_finder;
pub mod feature_extrude;
pub mod feature_extrude_finder;
pub mod feature_fillet;
pub mod feature_fillet_finder;
pub mod feature_hole;
pub mod feature_hole_finder;
pub mod feature_pattern;
pub mod feature_pattern_finder;
pub mod feature_revolve;
pub mod feature_revolve_finder;
pub mod feature_tags;
pub mod filter_options;
pub mod found_feature;
pub mod fr_data;
pub mod fr_feature;
pub mod fr_feature_manager;
pub mod fr_recognizer;
pub mod geometry;
pub mod kernel_fillet_finder;
pub mod primitives;
pub mod read;
pub mod recognition;
pub mod recognition_geometry;
pub mod recognition_graph;
pub mod recognition_loader;
pub mod recognition_patterns;
pub mod recognition_templates;
#[cfg(test)]
mod recognition_testkit;
pub mod registry;
pub mod screenshot;
pub mod selection_sets;
pub mod server;
pub mod settings;
pub mod stl_sort;
pub mod text_command;
pub mod tokens;
pub mod transport;
pub mod update;
