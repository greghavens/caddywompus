//! The arrange feature: a parametric timeline feature that places occurrences (or copies of
//! them) inside one or more envelopes, with one of three solvers (true-shape 2D nesting,
//! rectangular 2D nesting, 3D box packing).
//!
//! This module holds the creation input with its validation, the feature record with its
//! model parameters, the solver front ends (parameter derivation, usable region, sheet
//! estimate, rectangularity test, overfill rule, placement composition and the statistics
//! report) and the packing engines behind the [`BoxPackingEngine`] and [`SheetPackingEngine`]
//! traits.
//!
//! Occurrences, faces, planes and profiles belong to the design layer, reached through
//! [`ArrangeHost`]; the feature never stores design objects, only [`EntityRef`]s and
//! [`OccurrencePath`]s.

pub mod feature;
pub mod input;
pub mod packer;
pub mod rectnest;
pub mod report;
#[doc(hidden)]
pub mod shapenest;
pub mod solver;
pub mod voxel;

#[cfg(test)]
mod tests;

pub use feature::{
    Arrange2DSettings, ArrangeFeature, ArrangeFeatures, ArrangeMessage, ArrangeOccurrenceResult,
    ArrangeResultEnvelope, ArrangeResultKind, EnvelopeSpec, Severity, envelope_name,
};
pub use input::{
    ArrangeComponent, ArrangeComponentMut, ArrangeComponents, ArrangeDefinitionInput,
    ArrangeEnvelopeInput, ArrangeFeatureInput, ComponentContext, EnvelopeHandle, EnvelopeInputKind,
};
pub use packer::NestingSheetPacker;
pub use report::{
    Envelope2DStats, QtJson, Remnants, Stats2D, Stats3D, format_number, statistics_2d,
    statistics_3d,
};
pub use solver::{
    BoxPackingEngine, BoxPackingJob, BoxPart, EngineParameters, Rect2, SheetPackingEngine,
    SheetPackingJob, SheetPart, SheetPlacement, SheetStock, engine_parameters, is_rectangular,
    keys, region_is_usable, sheet_estimate, usable_region,
};
pub use voxel::VoxelBoxPacker;

use cw_expr::{VariableResolver, VariableValues, evaluate_expression};
use cw_features::ValueInput;
use cw_math::{Matrix4, Point3, Vector3};
use cw_units::UnitContext;

use self::shapenest::shape::ShapeSegment;
use crate::error::{ApiError, ApiResult};
use crate::host::{AssemblyView, EntityRef, OccurrencePath};

/// What the arrange feature needs from the design. Queries are read-only; the two
/// mutations create or reposition occurrences when a solve is applied.
pub trait ArrangeHost: AssemblyView {
    /// Whether the entity is a live construction plane.
    fn is_construction_plane(&self, entity: &EntityRef) -> bool;
    /// The coordinate system of a construction plane (origin and unit X, Y, normal) as a
    /// matrix; `None` when it does not resolve.
    fn plane_frame(&self, entity: &EntityRef) -> Option<Matrix4>;
    /// Whether the entity is a sketch profile.
    fn is_profile(&self, entity: &EntityRef) -> bool;
    /// The number of profiles of the sketch that owns a profile (0 when it does not
    /// resolve).
    fn sketch_profile_count(&self, profile: &EntityRef) -> usize;
    /// Whether the entity is a live planar B-Rep face.
    fn is_planar_face(&self, entity: &EntityRef) -> bool;
    /// Whether the entity is a live B-Rep face of any shape.
    fn is_face(&self, entity: &EntityRef) -> bool;
    /// Whether the entity is a live B-Rep edge.
    fn is_edge(&self, entity: &EntityRef) -> bool;
    /// The occurrence owning a face (or the occurrence itself); `None` when it does not
    /// resolve.
    fn owning_occurrence(&self, entity: &EntityRef) -> Option<OccurrencePath>;
    /// The chord of an edge (end vertex minus start vertex) in model space; `None` when it
    /// does not resolve.
    fn edge_direction(&self, edge: &EntityRef) -> Option<Vector3>;
    /// The up direction and the zero-angle direction of a part laid flat for 2D nesting:
    /// an occurrence lies on its largest planar face, a face component on that face (face
    /// up when `face_up`).
    fn part_orientation(&self, part: &EntityRef, face_up: bool) -> Option<(Vector3, Vector3)>;
    /// The extreme points of the occurrence's own bodies (child components excluded) along
    /// the six root-axis directions, six per body, in the occurrence's own frame (cm);
    /// `None` when it has no valid body.
    fn part_extreme_points(&self, path: &OccurrencePath) -> Option<Vec<Point3>>;
    /// The total volume (cm³) of the occurrence's own bodies, child components excluded.
    fn part_volume(&self, path: &OccurrencePath) -> f64;
    /// A part laid flat for 2D nesting: its footprint (length along the zero direction,
    /// width across it, cm) and the transform that, applied after the occurrence's current
    /// transform, lays it on the XY plane with the footprint's minimum corner at the origin,
    /// the zero direction along +X and the bottom at Z = 0. `None` when no planar face can
    /// carry it.
    fn part_layout(&self, part: &EntityRef, face_up: bool) -> Option<(f64, f64, Matrix4)>;
    /// The outline of a part laid flat by [`Self::part_layout`], then its holes, in that frame
    /// (cm); empty to nest its footprint.
    fn part_outline(&self, _part: &EntityRef, _face_up: bool) -> Vec<Vec<ShapeSegment>> {
        Vec::new()
    }
    /// The outline and holes of a profile or face envelope in the frame
    /// [`Self::envelope_region`] gives (cm); empty for a plain rectangle.
    fn envelope_outline(&self, _entity: &EntityRef) -> Vec<Vec<ShapeSegment>> {
        Vec::new()
    }
    /// The size (length along the envelope X, width along Y, cm) and frame of a profile or
    /// planar face envelope; `None` when it does not resolve.
    fn envelope_region(&self, entity: &EntityRef) -> Option<(f64, f64, Matrix4)>;
    /// The edge vectors (end minus start, in coedge order) and straightness of every coedge
    /// of every loop of a profile or face, for the rectangularity test; `None` when it does
    /// not resolve.
    fn envelope_loops(&self, entity: &EntityRef) -> Option<Vec<Vec<(Vector3, bool)>>>;
    /// Creates a copy of an occurrence at a transform; returns the new path.
    fn create_copy(&mut self, source: &OccurrencePath, transform: &Matrix4) -> OccurrencePath;
    /// Removes an occurrence the feature created.
    fn remove_copy(&mut self, path: &OccurrencePath);
    /// Sets an occurrence's transform (move mode).
    fn set_transform(&mut self, path: &OccurrencePath, transform: &Matrix4);
}

/// What a model parameter of an arrange feature drives.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum ArrangeParamRole {
    /// 2D global quantity (unitless whole number).
    GlobalQuantity,
    /// A 2D component's own quantity (unitless; only when it is not −1).
    ComponentQuantity,
    /// A 2D component's rotation angle (hidden).
    ComponentAngle,
    /// A 2D component's priority weight (hidden).
    ComponentPriority,
    /// 2D grain direction (angle; true shape only).
    GrainDirection,
    /// Envelope length (X).
    Length,
    /// Envelope width (Y).
    Width,
    /// Envelope height (Z, 3D only).
    Height,
    /// Origin offset along the plane X.
    OriginXOffset,
    /// Origin offset along the plane Y.
    OriginYOffset,
    /// Number of sheets of a plane envelope (−1 unlimited).
    Quantity,
    /// Gap between successive sheets.
    EnvelopeSpacing,
    /// Clearance below the top of a 3D envelope.
    CeilingClearance,
    /// Minimum distance to the envelope border.
    FrameWidth,
    /// Minimum distance between parts.
    ObjectSpacing,
    /// Lift above the envelope floor.
    PlacementClearance,
}

impl ArrangeParamRole {
    /// The unit an expression of this role is read in: lengths in `cm`, the grain direction
    /// in degrees (a bare number in an angle string is degrees), counts unitless.
    #[must_use]
    pub const fn units(self) -> &'static str {
        match self {
            Self::GlobalQuantity
            | Self::Quantity
            | Self::ComponentQuantity
            | Self::ComponentPriority => "",
            Self::GrainDirection | Self::ComponentAngle => "deg",
            _ => "cm",
        }
    }

    /// Whether the value is a count (a whole number or −1, checked by compute).
    #[must_use]
    pub const fn is_count(self) -> bool {
        matches!(self, Self::GlobalQuantity | Self::Quantity)
    }
}

/// The expression text a `ValueInput` becomes. A real is in internal units (cm, unitless,
/// radians); an angle real keeps an explicit `rad` so it is not read as degrees.
#[must_use]
pub fn value_expression(role: ArrangeParamRole, value: &ValueInput) -> String {
    match value {
        ValueInput::Real(v)
            if matches!(
                role,
                ArrangeParamRole::GrainDirection | ArrangeParamRole::ComponentAngle
            ) =>
        {
            format!("{v} rad")
        }
        ValueInput::Real(v) => v.to_string(),
        ValueInput::Expression(text) => text.clone(),
    }
}

/// Evaluates an expression of a role to its internal value, in the design's variable scope.
///
/// # Errors
/// Code 3 when the expression does not evaluate or has the wrong dimension. Value domains
/// are checked by compute, not here.
pub fn evaluate_role<S: VariableResolver + VariableValues + ?Sized>(
    role: ArrangeParamRole,
    expression: &str,
    context: &UnitContext,
    scope: &S,
) -> ApiResult<f64> {
    let value = evaluate_expression(expression, role.units(), context, scope).map_err(|e| {
        ApiError::bad_call(format!("the expression '{expression}' is invalid: {e}"))
    })?;
    Ok(value)
}

/// One model parameter of an arrange feature.
#[derive(Clone, Debug, PartialEq)]
pub struct ArrangeParameter {
    /// The parameter name the design allocated (`d1`, `d2`, ...).
    pub name: String,
    /// What the parameter drives.
    pub role: ArrangeParamRole,
    /// The component (component roles) or envelope (per-envelope roles) it belongs to; 0
    /// for the others.
    pub index: usize,
    /// The expression text.
    pub expression: String,
}

/// Allocates parameter names. The design layer implements it with its component-wide
/// counter; [`CountingNames`] is a standalone `d1, d2, ...` counter.
pub trait ParameterNames {
    /// The next free name.
    fn next_name(&mut self) -> String;
}

/// A standalone `d<N>` name counter starting at `d1`.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct CountingNames {
    next: u64,
}

impl Default for CountingNames {
    fn default() -> Self {
        Self { next: 1 }
    }
}

impl ParameterNames for CountingNames {
    fn next_name(&mut self) -> String {
        let name = format!("d{}", self.next);
        self.next += 1;
        name
    }
}
