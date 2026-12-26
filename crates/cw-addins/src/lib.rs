//! `cw-addins`: the script and add-in host of caddywompus.
//!
//! A user program (a script or an add-in) is a folder holding a JSON manifest and an entry
//! file written in Python, TypeScript or C++. This crate finds such programs in the standard
//! and linked folders, reads their manifests, runs and stops them through pluggable language
//! hosts, remembers per-user choices (run on startup, favourites, removal), delivers the
//! events programs subscribe to, and exposes the script-management objects (`Scripts`,
//! `Script`, `ScriptInput`, `APIPreferences`) together with the object, error and collection
//! conventions every language binding shares.

pub mod api;
pub mod binding;
pub mod context;
pub mod core_api;
pub mod create;
pub mod dialog;
pub mod discovery;
pub mod dispatch;
pub mod enums;
pub mod error;
pub mod events;
pub mod globals;
pub mod graph;
pub mod hosts;
pub mod javascript;
pub mod json;
pub mod manager;
pub mod manifest;
pub mod native;
pub mod paths;
pub mod permissions;
pub mod products;
pub mod python;
pub mod store;
pub mod textcmd;
pub mod typescript;

pub use error::{AddinError, AddinResult, ErrorCode, last_error};
