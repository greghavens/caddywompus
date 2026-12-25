//! The model layer of the presentation and annotation areas of a design: animation
//! storyboards, the arrange feature, render settings and lights, client-drawn custom
//! graphics, canvases and decals, and product manufacturing information (PMI).
//!
//! Everything here is model state and the rules that govern it. Drawing pixels is not: the
//! rasterizer, the ray tracer and the viewport belong to the application's graphics layer,
//! which reaches this crate through the traits in [`host`]. Likewise the design itself
//! (components, occurrences, bodies, the parametric timeline) is owned by the design layer;
//! this crate refers to it through the opaque ids and the [`host`] traits, so the design
//! crate can implement them without this crate depending on it.
//!
//! Units follow the design database: lengths in centimetres, angles in radians, areas in
//! cm². The documented exceptions are kept: animation times in seconds, custom-graphics line
//! weights and view-placement points in pixels, scene focal length in millimetres, scene
//! brightness in lux, surface roughness in micrometres, video and render sizes in pixels,
//! canvas opacity in integer percent and decal opacity as a 0..1 fraction.
//!
//! Failures follow the API convention of the rest of the workspace: a member returns an
//! error carrying a generic error code (2 internal, 3 bad call, ...) and a message, and the
//! [`error::call`] boundary records it in the shared last-error sink of `cw-features`.

// Time, scale and range checks are written as negated comparisons on purpose: a NaN argument
// must fail them, which is part of the API contract.
#![allow(clippy::neg_cmp_op_on_partial_ord)]

pub mod animation;
pub mod arrange;
pub mod enums;
pub mod error;
pub mod graphics;
pub mod host;
pub mod image;
pub mod pmi;
pub mod render;
pub mod scene_mesh;
mod sort;

pub use error::{ApiError, ApiResult, ErrorCode, call};
