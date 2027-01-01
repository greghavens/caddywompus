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
use crate::types::{
    Color, ComponentFolder, DesignIntent, DesignType, GroupFamily, SketchDimensionKind, Transform,
    VisibilityFlag,
};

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
    /// A body, by source and ordinal.
    Body(u64, u32),
    /// A browser group, by group index.
    Group(u64),
    /// A construction entity, by index.
    Construction(u64),
    /// One bend-line body of a component's flat pattern, by component index: the
    /// extent lines when the flag is set, else the centre lines.
    FlatPatternLines(u64, bool),
}

/// Something a browser group holds, by design-local indices.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
pub enum GroupMember {
    /// A body, by source and ordinal.
    Body(u64, u32),
    /// A sketch, by entry index.
    Sketch(u64),
    /// A construction plane, axis or point, by entry index.
    Construction(u64),
    /// A nested group, by group index.
    Group(u64),
}

/// How a copied component tree is placed.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum PasteMode {
    /// Paste New: an independent copy of a component of this design.
    Copy,
    /// An embedded copy of another design.
    Embed,
    /// A read-only reference to another design file.
    Reference {
        /// The referenced file.
        path: String,
    },
    /// The tree's contents go into the receiving component itself.
    IntoParent,
}

/// One copied timeline entry or body.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum CopiedEntry {
    /// A feature with its class index, roles and expressions.
    Feature {
        /// The feature class index.
        class: usize,
        /// The parameter roles.
        roles: Vec<String>,
        /// The expressions.
        expressions: Vec<String>,
    },
    /// A sketch with its name and its dimensions (role and expression).
    Sketch(String, #[serde(default)] Vec<(String, String)>),
    /// A body without history (a direct body or a body of a referenced design), with
    /// its size box when known.
    Body(Option<[f64; 6]>),
    /// Solid geometry accompanying the derived body records.
    Solids(crate::geometry::DerivedSolids),
}

/// A child occurrence of a copied tree.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum CopiedChild {
    /// A new instance of a component that already exists in the design.
    Existing {
        /// The component index.
        component: u64,
        /// The placement.
        transform: Transform,
    },
    /// A copied component.
    Tree {
        /// The placement.
        transform: Transform,
        /// The component.
        tree: ComponentTree,
    },
}

/// A component with its contents, as a paste writes it.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ComponentTree {
    /// The name; `None` takes a default name.
    pub name: Option<String>,
    /// The persistent id.
    pub id: String,
    /// The colour.
    pub color: Option<Color>,
    /// The part number when one was set.
    pub part_number: Option<String>,
    /// The description.
    pub description: String,
    /// The opacity.
    #[serde(with = "f32_bits")]
    pub opacity: f32,
    /// The entries and bodies, in order.
    pub entries: Vec<CopiedEntry>,
    /// The child occurrences.
    pub children: Vec<CopiedChild>,
}

/// One operation of a transaction.
#[allow(clippy::large_enum_variant)]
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
    /// Attach geometric inputs to the feature entry just added (the entry before the
    /// marker).
    AttachGeometry(crate::geometry::FeatureGeometry),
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
        /// The new component's colour.
        #[serde(default)]
        color: Option<Color>,
        /// Whether the new occurrence is grounded to its parent (the
        /// first-component preference, decided when the request was made).
        #[serde(default)]
        ground_to_parent: bool,
    },
    /// Rename a component (a name used by another component is made unique).
    SetComponentName(u64, String),
    /// Set a component's part number (an empty one is stored as given).
    SetPartNumber(u64, String),
    /// Set a component's description.
    SetDescription(u64, String),
    /// Set a component's opacity, stored in single precision.
    SetOpacity(u64, #[serde(with = "f32_bits")] f32),
    /// Set a component's colour.
    SetComponentColor(u64, Color),
    /// Set a component folder's light bulb.
    SetFolderBulb(u64, ComponentFolder, bool),
    /// Place a copied component tree (Paste New, an inserted design, a referenced
    /// design, or a component's contents written into a new design).
    PasteTree {
        /// The component that receives it.
        parent: u64,
        /// The placement of the new occurrence.
        transform: Transform,
        /// The tree.
        tree: ComponentTree,
        /// How it is placed.
        mode: PasteMode,
    },
    /// Place a new instance of an existing component.
    AddInstance {
        /// The component that holds the new occurrence.
        parent: u64,
        /// The component placed.
        component: u64,
        /// The placement.
        transform: Transform,
    },
    /// Set an occurrence's own placement directly (not a pending move).
    SetOccurrenceBase(u64, Transform),
    /// Delete a native occurrence (its placement entry, and the component with its own
    /// entries when it was the last occurrence).
    DeleteOccurrence(u64),
    /// Set the position override of an occurrence path held by the root component: a
    /// placement applied in front of the path's natural placement.
    SetPathOverride(Vec<u64>, Transform),
    /// Place an occurrence path (in the root's context) at a placement: the path's
    /// position override becomes the one that gives it.
    PlacePath(Vec<u64>, Transform),
    /// Set the light bulb of an occurrence seen through a path.
    SetPathBulb(Vec<u64>, bool),
    /// Ground or unground a top-level occurrence.
    SetGrounded(u64, bool),
    /// Set an occurrence's ground-to-parent flag.
    SetGroundToParent(u64, bool),
    /// Set the selectability of an occurrence path.
    SetSelectable(Vec<u64>, bool),
    /// Isolate an occurrence path, or clear the isolation.
    SetIsolated(Option<Vec<u64>>),
    /// Make an occurrence path (relative to the root) the edit target; empty for the
    /// root component.
    Activate(Vec<u64>),
    /// Move an occurrence into the component of the target path's occurrence, keeping
    /// its model-space position.
    MoveOccurrence {
        /// The occurrence path moved (relative to the root).
        path: Vec<u64>,
        /// The target occurrence path (relative to the root).
        target: Vec<u64>,
    },
    /// Create a browser group in a component (top level) or inside a group, and move
    /// items into it in order.
    AddBrowserGroup {
        /// The component that owns the group.
        component: u64,
        /// The family.
        family: GroupFamily,
        /// The group it is nested in, or `None` for the component's top level.
        parent: Option<u64>,
        /// An explicit name; `None` reads as the default name.
        name: Option<String>,
        /// The items and groups moved into the new group.
        items: Vec<GroupMember>,
    },
    /// Move an item or a group into a group (to the end of its section).
    MoveIntoGroup {
        /// The receiving group.
        group: u64,
        /// What moves.
        member: GroupMember,
    },
    /// Rename a browser group.
    RenameBrowserGroup(u64, String),
    /// Delete a browser group; its contents move to its parent.
    DeleteBrowserGroup(u64),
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
    /// Record the bodies a feature was given by what made each: the entry and the ordinal
    /// there, in the order the feature names them; `None` for a place without a body.
    BodiesGiven {
        /// The feature entry.
        entry: u64,
        /// Its bodies.
        bodies: Vec<Option<(u64, u32)>>,
    },
    /// Tell a feature the numbers its edges and faces have in their bodies after entries
    /// before it were deleted.
    SetPicks {
        /// The feature entry.
        entry: u64,
        /// The number of each edge or face it was given.
        items: Vec<usize>,
    },
    /// Delete bodies of a direct design by the feature that made each and its ordinal.
    DeleteDirectBodies(Vec<(u64, u32)>),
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
    /// A construction operation.
    Construction(crate::construction::record::ConstructionOp),
    /// An analysis operation.
    Analysis(crate::analyses::AnalysisOp),
    /// A material, appearance or rule assignment.
    Asset(crate::assets::AssetOp),
    /// A configuration-table operation.
    Config(crate::configurations::apply::ConfigOp),
    /// A contact-set operation.
    Contact(crate::assemblies::contact::ContactOp),
    /// An attribute operation.
    Attribute(crate::attributes::AttributeOp),
    /// A joint-origin, joint, rigid-group, motion-link or tangent-relationship operation.
    Assembly(crate::assemblies::record::AssemblyOp),
    /// Bodies without history added to a component of a direct design, each with its
    /// solid (the interference bodies `createBodies` makes).
    AddSolidBodies(u64, Vec<crate::properties::solid::BodySolid>),
    /// Bodies without history added to a component of a direct design, each with its
    /// convex pieces or its exact B-Rep body, in order.
    AddDirectBodies(u64, Vec<crate::properties::brep::DirectSolid>),
    /// A sketch-geometry operation.
    Sketch(crate::sketch_geometry::SketchOp),
    /// A fillet or chamfer definition operation.
    Blend(crate::blends::BlendOp),
    /// A selection-set operation.
    SelectionSet(crate::selection_sets::SelectionSetOp),
    /// Change the boolean or tool retention of an existing combine entry.
    EditCombine {
        /// Stable timeline identity.
        entry: u64,
        /// Boolean operation.
        operation: crate::geometry::BodyOperation,
        /// Retain tool solids after the operation.
        keep_tools: bool,
    },
    /// Replace the disabled copies of an existing solid array.
    SuppressPatternElements {
        /// Stable timeline entry.
        entry: u64,
        /// Sorted nonzero instance identifiers.
        elements: Vec<usize>,
    },
    /// Recompute a form after an interactive cage editing session.
    ChangeForm {
        /// Original form feature identity.
        entry: u64,
        /// New cage definitions in collection order.
        contents: Vec<crate::forms::FormBodyData>,
    },
    /// Replace the editable direct control nets of one component.
    SetDirectForms {
        /// Owner component identity.
        component: u64,
        /// Stored cages in component order.
        contents: Vec<crate::forms::FormBodyData>,
    },
    /// Adjust the material side or edge placement of an existing flange.
    SetFlange {
        /// Timeline owner.
        entry: u64,
        /// Revised selection with the original dependencies and roles.
        spec: crate::geometry::FeatureGeometry,
    },
    /// Edit a paired boss at its original timeline location.
    SetBoss {
        /// Owner of both sides.
        entry: u64,
        /// Driving points and eligible stock.
        spec: crate::geometry::FeatureGeometry,
        /// Ordered role and expression pairs.
        dimensions: Vec<(String, String)>,
    },
    /// Change a return or a bend selection without replacing the feature.
    SetSheetOperation {
        /// Edited timeline feature.
        entry: u64,
        /// Definition on the same sheet stock.
        spec: crate::geometry::FeatureGeometry,
        /// Replacement roles on a hem, absent for a bend selection.
        dimensions: Option<Vec<(String, String)>>,
    },
    /// Give an existing feature new inputs at its place in the timeline: its parameters
    /// keep their names where the role stays, and its former inputs are released.
    RedefineFeature {
        /// Edited timeline feature.
        entry: u64,
        /// The feature class index, the one the feature has.
        class: usize,
        /// Ordered role and expression pairs.
        dimensions: Vec<(String, String)>,
        /// The new geometric inputs, absent for a feature that takes a sketch profile.
        spec: Option<crate::geometry::FeatureGeometry>,
    },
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
