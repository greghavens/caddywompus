//! PMI (product manufacturing information): imported annotations brought in by translators
//! and created hole/thread and leader line notes, with their value objects, text segments,
//! the hole-note text templates and the ISO 286 fit database.
//!
//! Created notes get a timeline feature in a parametric design; inserting that item and
//! resolving faces, edges and planes belong to the design layer, reached through
//! [`PmiGeometryHost`].

pub mod annotations;
pub mod hole_text;
pub mod iso286;
pub mod notes;
pub mod segments;
pub mod values;

pub use annotations::{ImportedPmi, PmiAnnotation, PmiAnnotations, PmiClass, PmiId, PmiKind};
pub use hole_text::{HoleNoteTextParameters, generate_hole_note};
pub use notes::{
    AnnotationLayout, FaceSetProblem, HoleFacts, HoleNoteData, HoleThreadNoteInput,
    LeaderGeometryKind, LeaderNoteData, PmiGeometryHost, ThreadInfo,
};
pub use segments::{PmiSegment, plain_text};
pub use values::{
    DisplaySettings, GeometricValue, GeometricValueTolerance, PmiPreferences, PmiSettings,
    UnitDisplayPreferences, automatic_annotation_size,
};

#[cfg(test)]
mod tests;
