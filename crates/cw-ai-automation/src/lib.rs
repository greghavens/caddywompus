//! `cw-ai-automation`: the local AI and automation services of caddywompus.
//!
//! The crate holds the local half of Fusion's AI and automation surface (the ai map
//! §1.5 scope table): the MCP server with its settings keys, URL pattern and command
//! line (§2), the CRUD tool surface over the active local design — Read (§3), Create
//! (§4), Update (§5), Delete (§6) and Execute (§7) — the feature recognition service
//! (§11), the design compute server surface (§12) and the Automated Modeling timeline
//! persistence (§10). Cloud features are out of scope (§9).
//!
//! The electronics tool surface (§8) is implemented against a trait-based pinned API
//! shape defined in this crate; the electronics crate does not exist yet, so the build
//! cannot depend on it (the pin is recorded in the crate report).

#![warn(missing_docs)]

pub mod apidoc;
pub mod automated_modeling;
pub mod compute;
pub mod create;
pub mod delete;
pub mod electronics;
pub mod electronics_catalog;
pub mod execute;
pub mod geometry;
pub mod read;
pub mod recognition;
pub mod registry;
pub mod screenshot;
pub mod server;
pub mod settings;
pub mod text_command;
pub mod tokens;
pub mod transport;
pub mod update;
