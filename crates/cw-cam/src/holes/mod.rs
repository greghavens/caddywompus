//! Holes: stand-alone hole recognition, the Hole Manager (document hole groups, templates and
//! staged edits), hole machining and the shared hole filters.

pub mod brep;
pub mod design;
pub mod dimension;
pub mod fillet;
pub mod filters;
pub mod group_signature;
pub mod hole_group;
pub mod hole_signature;
pub mod machining_mapping;
pub mod manager;
pub mod manager_api;
pub mod mapping;
pub mod modification;
pub mod operation;
pub mod pmi;
pub mod recognition;
pub mod segment;
pub mod segment_signature;
pub mod signature;
pub mod template_store;
pub mod thread;
pub mod thread_data;
pub mod torus;
