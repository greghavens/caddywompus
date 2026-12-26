//! Geometry records for inserting external artwork into electronics drawings.
pub mod host_dxf;
pub mod host_svg;
mod insert;
pub use insert::Placement;
pub mod records;
