//! `cw-sketch`: the sketch layer of the Fusion API surface — the `Sketch` document, its typed
//! entity collections, and the creation/editing methods with the validation semantics read off
//! the decompiled `FusionXLayer10` bodies.
//!
//! Source of truth: the sketch feature map (derived from the decompile) cross-checked
//! against the `*_raw` bodies in
//! the XLayer function files (`Applications/Fusion/FusionXLayer10`). Where the bodies
//! leave a behaviour open, the crate registers it in `UNCERTAIN.md` with an ignored pin test.

pub mod collections;
pub mod entity;
pub mod error;
pub mod sketch;
#[cfg(test)]
pub mod support;

pub use collections::EntityCollection;
pub use entity::{
    CurveGeometry, CurveKind, EntityId, SketchCurve, SketchEntity, SketchPoint, SketchText,
};
pub use error::{SketchError, SketchErrorCode};
pub use sketch::Sketch;
