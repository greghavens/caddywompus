//! `cw-drawing`: 2D drawing documents of caddywompus.
//!
//! The crate is the local drawing engine and its API surface: drawing documents, document
//! settings, sheets, title blocks, drawing views computed from design bodies (projection with
//! hidden-line removal), view geometry, dimensions, center marks, tables, texts, drawing
//! sketches, sketch symbols, drawing symbols, images, and PDF/DXF output.
//!
//! Units: model geometry is in centimetres and angles in radians. Sheet-space values at the
//! API boundary follow the drawing's document dimension unit; sheet geometry is held in
//! millimetres internally (paper space).
pub mod ade;
pub mod ade_algos;
pub mod ade_aligned;
pub mod ade_aligned_priority;
pub mod ade_angular;
pub mod ade_center_mark;
pub mod ade_chamfer;
pub mod ade_circular;
pub mod ade_command;
pub mod ade_constraint;
pub mod ade_engine;
pub mod ade_existing;
pub mod ade_hole_note;
pub mod ade_interloop;
pub mod ade_interview;
pub mod ade_linear;
pub mod ade_loops;
pub mod ade_modifiers;
pub mod ade_ordinate;
pub mod ade_output;
pub mod ade_overall;
pub mod ade_redundant;
pub mod ade_region;
pub mod ade_sections;
pub mod ade_symmetric;
pub mod ade_three_edges;
pub mod ade_zone_moves;
mod ansi_code_pages;
pub mod auto_dimension;
pub mod cellmap;
pub mod cellmap_debug;
pub mod cellmap_utils;
pub mod center_mark;
pub mod content;
pub mod creation;
pub mod curve_display;
pub mod datafile;
pub mod dimension;
pub mod drawing;
pub mod dxf;
pub mod dxf_real;
pub mod edge_symbol;
pub mod enums;
pub mod error;
pub mod export;
pub mod geometry2d;
pub mod image;
pub mod layout;
pub mod mif;
pub mod model;
pub mod palette;
pub mod pdf;
pub mod persistence;
pub mod preferences;
pub mod projection;
pub mod render;
pub mod serde_util;
pub mod settings;
pub mod shade;
pub mod sketch;
mod spline_fit;
pub mod stl_sort;
pub mod structuring_element;
pub mod symbol;
pub mod table;
#[cfg(test)]
mod test_support;
pub mod text;
pub mod title_block;
pub mod units;
pub mod view;
pub mod view_scale;
pub mod weld;
mod wide_lower;
