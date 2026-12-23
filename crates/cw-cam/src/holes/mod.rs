//! Holes: stand-alone hole recognition, the Hole Manager (document hole groups, templates and
//! staged edits), hole machining and the shared hole filters.

pub mod design;
pub mod dimension;
pub mod fillet;
pub mod group_signature;
pub mod hole_group;
pub mod filters;
pub mod hole_signature;
pub mod modification;
pub mod operation;
pub mod pmi;
pub mod recognition;
pub mod segment;
pub mod segment_signature;
pub mod signature;
pub mod thread;
pub mod thread_data;
pub mod torus;
