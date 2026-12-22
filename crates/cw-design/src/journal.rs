//! The design's history: the starting point ([`Seed`]) and the ordered list of committed
//! [`Transaction`]s, each a list of [`Op`]s.
//!
//! The materialized design is a pure function of its history: applying the operations of
//! every committed transaction to a fresh state built from the seed reproduces the design
//! exactly, counters and generated names included. Undo removes the latest undoable
//! transaction and rebuilds; redo re-commits it; saving writes the history and a
//! structure snapshot that the loader checks the rebuilt design against.
//!
//! Every operation names entries, parameters and occurrences by their design-local index,
//! so a history replays into any design id.

use serde::{Deserialize, Serialize};

use crate::components::NewComponentKind;
use crate::types::{DesignIntent, DesignType, SketchDimensionKind, Transform, VisibilityFlag};

/// The starting point of a design's history.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Seed {
    /// The design type the design was created with.
    pub design_type: DesignType,
    /// The design intent the design was created with.
    pub intent: DesignIntent,
    /// Whether the design carries a design-experience entity (designs from before design
    /// intent existed do not, and report Hybrid).
    pub has_experience: bool,
    /// The unit system API value of the new design.
    pub unit_system: i32,
    /// The distance display unit API value.
    pub distance_units: i32,
    /// The mass display unit API value.
    pub mass_units: i32,
}

/// One committed, atomic change: one undo step when `undoable`.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Transaction {
    /// The undo label.
    pub label: String,
    /// Whether the transaction is an undo step.
    pub undoable: bool,
    /// The operations, applied in order.
    pub ops: Vec<Op>,
}

/// How a user parameter's expression was given.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum UserParamSource {
    /// An expression, standardized at creation.
    Expression(String),
    /// A real value in internal units of the unit's type.
    Value(f64),
}

/// One parameter edit of a batch.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum ParamEdit {
    /// Replace the expression.
    Expression(String),
    /// Set a numeric value in internal units.
    Value(f64),
    /// Set a text value.
    Text(String),
}

/// What a light-bulb operation targets.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum BulbTarget {
    /// A sketch entry, by entry index.
    Sketch(u64),
    /// An occurrence, by occurrence index.
    Occurrence(u64),
}

/// One operation of a transaction.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum Op {
    /// Switch the design type (parametric to direct deletes the history).
    SetDesignType(DesignType),
    /// Change the design intent.
    SetIntent(DesignIntent),
    /// Toggle modeling in an assembly design.
    SetModelingInAssembly(bool),
    /// Add the custom system to the design's unit-system set.
    CreateCustomUnitSystem,
    /// Activate a unit system (API value).
    SetUnitSystem(i32),
    /// Set the distance display unit (API value); the system becomes Custom.
    SetDistanceUnits(i32),
    /// Set the mass display unit (API value); the system becomes Custom.
    SetMassUnits(i32),
    /// Set one object-visibility filter.
    SetVisibility(VisibilityFlag, bool),
    /// Set every object-visibility filter.
    SetAllVisible(bool),
    /// Turn the adaptive ground plane on: the stored offset returns to 0.
    SetAdaptiveGround,
    /// Move the ground plane by a relative offset (cm), added in single precision; any
    /// offset other than 0 leaves adaptive mode. Stored as the bit pattern of the single
    /// precision value, so infinities and NaN survive the history's text form.
    OffsetGround(#[serde(with = "f32_bits")] f32),
    /// Add a feature of a class (by class index) with its parameter roles and their
    /// initial expressions.
    AddFeature {
        /// The feature class index.
        class: usize,
        /// The parameter roles in creation order.
        roles: Vec<String>,
        /// The initial expression of each role.
        expressions: Vec<String>,
    },
    /// Add a sketch, with an optional explicit name.
    AddSketch(Option<String>),
    /// Add a dimension parameter to a sketch entry.
    AddSketchDimension {
        /// The sketch entry index.
        sketch: u64,
        /// The dimension's kind (linear when absent).
        #[serde(default)]
        kind: SketchDimensionKind,
        /// The dimension's expression.
        expression: String,
    },
    /// Create a new component and its first occurrence at a placement.
    AddOccurrence {
        /// An explicit component name, or the default.
        name: Option<String>,
        /// The initial placement, relative to the holding component.
        transform: Transform,
        /// The component that holds the new occurrence.
        #[serde(default)]
        parent: u64,
        /// The new component's persistent id.
        #[serde(default)]
        id: Option<String>,
        /// How the component is created.
        #[serde(default)]
        kind: NewComponentKind,
    },
    /// Record that `consumer` consumes `supplier` with these dependency bits.
    AddDependency {
        /// The supplying entry index.
        supplier: u64,
        /// The consuming entry index.
        consumer: u64,
        /// The dependency bits.
        bits: u16,
    },
    /// Move the marker before the entry at this flattened timeline position (the entry
    /// count for the end).
    SetMarker(usize),
    /// Move the nodes of an entry (a collapsed group moves with its members) before the
    /// node at this flattened position, or to the end.
    Reorder {
        /// The entry index.
        entry: u64,
        /// The flattened target position; `None` for the end.
        before: Option<usize>,
    },
    /// Delete entries (and their features and owned parameters).
    DeleteEntries(Vec<u64>),
    /// Suppress or unsuppress entries.
    SetSuppressed(Vec<u64>, bool),
    /// Rename an entry (and its entity).
    RenameEntry(u64, String),
    /// Group entries; the group is created collapsed.
    AddGroup(Vec<u64>),
    /// Collapse or expand a group.
    SetGroupCollapsed(u64, bool),
    /// Remove a group and leave its contents in place.
    Ungroup(u64),
    /// Record a pending placement of an occurrence (or place it, in a direct design).
    SetOccurrenceTransform(u64, Transform),
    /// Capture the pending placements in a snapshot at the marker.
    AddSnapshot,
    /// Discard the pending placements.
    RevertPendingSnapshot,
    /// Set light bulbs.
    SetLightBulbs(Vec<(BulbTarget, bool)>),
    /// Add a user parameter (it consumes one parameter number, like a model parameter).
    AddUserParameter {
        /// The name.
        name: String,
        /// The expression or value.
        source: UserParamSource,
        /// The unit string (`""` unitless, `Text` for text).
        unit: String,
        /// The comment.
        comment: String,
    },
    /// Apply a batch of parameter edits all-or-nothing, then recompute (an empty batch
    /// still recomputes).
    ModifyParameters(Vec<(u64, ParamEdit)>),
    /// Rename a parameter (references follow).
    RenameParameter(u64, String),
    /// Set a parameter's comment.
    SetParameterComment(u64, String),
    /// Set a parameter's favorite flag.
    SetParameterFavorite(u64, bool),
    /// Delete a parameter.
    DeleteParameter(u64),
}

/// Serializes an `f32` as its bit pattern.
mod f32_bits {
    use serde::{Deserialize, Deserializer, Serializer};

    #[allow(clippy::trivially_copy_pass_by_ref)]
    pub fn serialize<S: Serializer>(value: &f32, serializer: S) -> Result<S::Ok, S::Error> {
        serializer.serialize_u32(value.to_bits())
    }

    pub fn deserialize<'de, D: Deserializer<'de>>(deserializer: D) -> Result<f32, D::Error> {
        u32::deserialize(deserializer).map(f32::from_bits)
    }
}
