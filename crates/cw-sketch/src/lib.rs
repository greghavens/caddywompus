//! `cw-sketch`: the sketch layer of the API surface — the `Sketch` document, its typed
//! entity collections, and the creation/editing methods with validation semantics that match
//! the reference behaviour.
//!
//! Source of truth: the sketch behaviour specification, checked against the reference.

pub mod auto_constrain;
pub mod collections;
pub mod constraint_creators;
pub mod constraints;
mod contact;
pub mod creators;
mod dimension_form;
pub mod dimensions;
mod dof;
mod edit_plan;
pub mod entity;
mod entity_relations;
pub mod error;
mod fillet;
pub mod helpers;
mod intersections;
mod least_move;
pub mod lists;
pub mod offsets;
pub mod patterns;
pub mod profiles;
pub mod shared_point;
pub mod sketch;
pub mod slots;
mod solve;
mod solver_context;
mod spline_fit;
pub mod spun_profile;
#[cfg(test)]
pub mod support;
pub mod svg_import;
pub mod text;
mod touch;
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
    CurveGeometry, CurveKind, EntityId, FitCondition, SketchCurve, SketchEntity, SketchId,
    SketchLine, SketchPoint, SketchText, TextKind, TextPlane,
};
pub use error::{SketchError, SketchErrorCode};
pub use lists::{
    GeometricConstraintList, ListMember, ObjectList, SketchDimensionList, SketchEntityList,
    SketchLineList, SketchPointList,
};
pub use offsets::{OffsetConstraint, OffsetConstraintInput};
pub use patterns::{
    MAX_PATTERN_AXIS_COUNT, PatternDistanceType, RectangularPatternConstraint,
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
