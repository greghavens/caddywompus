//! `cw-volume`: the volumetric model of the Fusion API surface — the `adsk::volume` implicit-field
//! node graph, the AVK node library, and the sampler that evaluates fields over the volume bounded
//! by a boundary body.
//!
//! The volumetric modelling API is an evaluated **node graph** that defines implicit fields: a
//! boundary SDF, lattice density, colour, and lattice/texture coordinate systems. These fields are
//! sampled over the volume bounded by a boundary body.
//!
//! Source of truth: the volumetric sections of the feature map (derived from the decompile of
//! `VolumetricXLayer10`, `NaVolField10` and `AVKCoreGraph`). Where the decompile
//! leaves a behaviour open, the crate registers it in `UNCERTAIN.md` with an ignored pin test.
//!
//! Layout:
//!
//! - [`error`]: the (code, message) pairs of the failing branches.
//! - [`types`]: the `adsk::volume` enumerations, the AVK pin value-type mapping, colours and
//!   field values.
//! - [`registry`]: the `avksdk` node-description registry (53 nodes, FNV-1a-hashed name lookup,
//!   exact and case-sensitive) and the nine hidden ids filtered from `allPossibleNodeTypes`.
//! - [`formula`]: the `avk::Formula` expression engine of the `Function*` node properties.
//! - [`timeline`]: the host feature/timeline model and the shared edit-precondition helper.
//! - [`requests`]: the undoable document requests and the request log.
//! - [`properties`]: the node-property model, control-point maps and the geometry/reference
//!   property setters.
//! - [`eval`]: the node evaluators (the `avkmodel::AVK*` classes): settled maths exact, open
//!   maths flagged and pinned.
//! - [`graph`]: `Graph`, `GraphNodes`, `GraphNode`, `GraphNodePin`, `GraphConnector` and the
//!   `canEvaluateGraph` recursive input check.
//! - [`refstore`]: the `NaVF::AvkRefStore` reference store and the custom SDF callback registry.
//! - [`model`]: `VolFieldModel` — the document model tying graphs, reference store, timeline and
//!   volume type together.
//! - [`sampler`]: `VolumetricSampler` and the sample types, including the level-set formula.

#![warn(missing_docs)]

pub mod error;
pub mod formula;
pub mod properties;
pub mod registry;
pub mod timeline;
pub mod types;

pub use error::{VolumeError, VolumeErrorCode};
pub use properties::{
    BeamNetwork, ControlPoint, ControlPointMap, CpValue, GeometryEntity, GeometryKind,
    GeometryProperty, GeometrySlot, NodeProperties, NodePropertyInstance, NodePropertyValue,
    StoredPath, TransformReferenceProperty,
};
pub use registry::{NodeDescription, NodeRegistry, PinDecl, PropertyDecl, PropertyKind};
pub use timeline::{check_edit_preconditions, EditContext, FeatureOwner, TimelineMarkerState};
pub use types::{
    Color, ControlPointInterpolators, FieldValue, GraphOutputNodeTypes, GraphTypes, NodePinTypes,
    PinKind, PinValueType,
};