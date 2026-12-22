//! `cw-sketch`: the sketch layer of the Fusion API surface — the `Sketch` document, its typed
//! entity collections, and the creation/editing methods with validation semantics that match
//! the reference behaviour.
//!
//! Source of truth: the sketch behaviour specification, checked against the reference. Where
//! a behaviour is not yet confirmed, the crate registers it in `UNCERTAIN.md` with an ignored
//! pin test.

pub mod auto_constrain;
pub mod collections;
pub mod constraint_creators;
pub mod constraints;
pub mod creators;
pub mod dimensions;
mod edit_plan;
pub mod entity;
pub mod error;
mod fillet;
pub mod helpers;
pub mod lists;
pub mod offsets;
pub mod patterns;
pub mod profiles;
pub mod shared_point;
pub mod sketch;
mod solve;
mod spline_fit;
pub mod spun_profile;
#[cfg(test)]
pub mod support;
pub mod text;
mod trim;

pub use auto_constrain::{
    AutoConstrainInput, AutoConstrainResult, DEFAULT_ENTITIES_ALLOWED, MAX_DIMENSION_STRATEGY,
    MAX_INTER_LOOP_DIMENSION_STRATEGY, MAX_LINEAR_DIAMETER_DIMENSION_PREFERENCE,
    MAX_SYMMETRIC_DIMENSION_STRATEGY, RESULT_OPTION1, RESULT_OPTION2, RESULT_OPTION3,
};
pub use collections::{
    GeometricConstraints, SketchArcs, SketchCircles, SketchConicCurves, SketchControlPointSplines,
    SketchCurves, SketchEllipses, SketchEllipticalArcs, SketchFittedSplines, SketchFixedSplines,
    SketchLines, SketchPoints, SketchTexts, Sketches,
};
pub use constraints::GeometricConstraint;
pub use dimensions::{DimensionId, DimensionKind, DimensionOrientations, SketchDimension};
pub use entity::{
    CurveGeometry, CurveKind, EntityId, SketchCurve, SketchEntity, SketchId, SketchLine,
    SketchPoint, SketchText, TextKind, TextPlane,
};
pub use error::{SketchError, SketchErrorCode};
pub use lists::{
    GeometricConstraintList, ObjectList, SketchDimensionList, SketchEntityList, SketchLineList,
    SketchPointList,
};
pub use offsets::{OffsetConstraint, OffsetConstraintInput};
pub use patterns::{
    MAX_PATTERN_AXIS_COUNT, MAX_PATTERN_COPIES, PatternDistanceType, RectangularPatternConstraint,
    RectangularPatternConstraintInput, ValueInput,
};
pub use profiles::{
    AreaProperties, CalculationAccuracy, Plane3, Profile, ProfileCurve, ProfileCurves, ProfileId,
    ProfileLoop, ProfileLoopId, ProfileLoops, Profiles,
};
pub use shared_point::SharedPointCoincident;
pub use sketch::{MirrorInput, MirrorLineArg, PointArg, Sketch, SketchPointHandle};
pub use spun_profile::{
    DEFAULT_SPUN_TOLERANCE_CM, MIN_SPUN_TOLERANCE_CM, SpunProfileAxisArg, SpunProfileEntityArg,
    SpunProfileInput,
};
pub use text::{
    DEFAULT_FONT_NAME, DEFAULT_INPUT_HEIGHT_CM, HorizontalAlignments, SketchTextInput,
    TextDefinition, VerticalAlignments,
};
