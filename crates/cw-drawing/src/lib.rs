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
//!
//! Open questions are registered in `UNCERTAIN.md` with ignored pins
//! (`#[ignore = "needs differential confirmation"]`).
pub mod enums;
pub mod error;
pub mod geometry2d;
pub mod model;
pub mod preferences;
pub mod projection;
pub mod settings;
pub mod units;
