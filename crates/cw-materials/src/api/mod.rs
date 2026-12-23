//! The Materials API: the loaded material libraries, favourites, a design's own materials
//! and appearances, their members and properties, texture slots and texture map controls.
//!
//! [`context::MaterialsApi`] is the entry point. Asset wrappers are [`context::Handle`]s that
//! are resolved again on every call. Failures carry the codes of [`error::ApiError`].

pub mod appearance;
pub mod asset;
pub mod browser;
pub mod builtin;
pub mod context;
pub mod design;
pub mod error;
pub mod favorites;
pub mod library;
pub mod native;
pub mod options;
pub mod package_out;
pub mod pantone;
pub mod persist;
pub mod properties;
pub mod service;
pub mod starter;
pub mod texmap;
pub mod wide;
