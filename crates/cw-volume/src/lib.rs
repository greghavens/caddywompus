//! `cw-volume`: the volumetric model of the `adsk::volume` API surface — the implicit-field
//! node graph, the node library, and the sampler that evaluates fields over the volume bounded
//! by a boundary body.
//!
//! The volumetric modelling API is an evaluated **node graph** that defines implicit fields: a
//! boundary SDF, lattice density, colour, and lattice/texture coordinate systems. These fields are
//! sampled over the volume bounded by a boundary body.
//!
//! Layout:
//!
//! - [`error`]: the (code, message) pairs of the failing branches.
//! - [`types`]: the `adsk::volume` enumerations, the pin value-type mapping, colours and
//!   field values.
//! - [`registry`]: the node-description registry (53 nodes, looked up by exact,
//!   case-sensitive name) and the nine hidden ids filtered from `allPossibleNodeTypes`.
//! - [`formula`]: the expression engine of the `Function*` node properties.
//! - [`feature`]: the model and custom features a model is created and edited through, and
//!   the design timeline they sit in.
//! - [`timeline`]: the feature association, the marker position and the shared
//!   edit-precondition helper.
//! - [`requests`]: the undoable document requests and the request log.
//! - [`properties`]: the node-property model, control-point maps and the geometry/reference
//!   property setters.
//! - [`eval`]: the node maths: SDF primitives, noise, smooth minimum, coordinate mappers,
//!   functions, operators, falloff and the referenced-geometry point mapping.
//! - [`evaluator`]: the graph evaluator — pin resolution at a sample position, dispatching over
//!   the registry node types.
//! - [`graph`]: `Graph`, `GraphNodes`, `GraphNode`, `GraphNodePin`, `GraphConnector` and the
//!   `canEvaluateGraph` recursive input check.
//! - [`refstore`]: the `ReferenceStore` reference store, the custom SDF callback registry and
//!   the host geometry resolver evaluation resolves references against.
//! - [`model`]: `VolFieldModel` — the document model tying graphs, reference store, timeline and
//!   volume type together.
//! - [`sampler`]: `VolumetricSampler` and the sample types, including the level-set formula.

#![warn(missing_docs)]

pub mod error;
pub mod eval;
pub mod evaluator;
pub mod feature;
pub mod formula;
pub mod graph;
pub mod model;
pub mod properties;
pub mod refstore;
pub mod registry;
pub mod requests;
pub mod sampler;
pub mod timeline;
pub mod types;

pub use error::{VolumeError, VolumeErrorCode};
pub use eval::sdf::{BoxSdf, CapStyle, CylinderSdf, PlaneSdf, SphereSdf, TorusSdf};
pub use eval::{
    BinaryOp, CellNoiseParams, FalloffShape, PerlinParams, SmoothKind, VoronoiParams,
    binary_operator_color, binary_operator_scalar, binary_operator_vector,
    combine_scalars_to_color, combine_scalars_to_vector, constant_scalar,
    control_point_map_scalar_to_color, control_point_map_scalar_to_scalar, cylinder_uvw,
    falloff_mapping, function_binary_scalar, function_binary_vector_scalar,
    function_scalar_to_scalar, function_vector_to_color, function_vector_to_scalar,
    function_vector_to_vector, multiply_scalar, perlin_noise, perlin_noise_cell, shell_sdf,
    sine_wave_vector_scalar, smooth_minimum, sphere_uvw, split_color_to_scalars,
    split_vector_to_scalars, torus_uvw, transform_coords, voronoi_noise, voronoi_noise_cell,
};
pub use feature::{
    CustomFeatureEntity, Design, FeatureId, VolumetricCustomFeature, VolumetricCustomFeatureInput,
    VolumetricCustomFeatures, VolumetricModelFeature, VolumetricModelFeatureInput,
    VolumetricModelFeatures,
};
pub use graph::{Graph, GraphConnector, GraphNode, GraphNodePin, PinRef};
pub use model::{BoundaryBody, SharedModel, SharedSampler, VolFieldModel};
pub use properties::{
    BeamNetwork, ControlPoint, ControlPointMap, CpValue, GeometryEntity, GeometryKind,
    GeometryProperty, GeometrySlot, NodeProperties, NodePropertyInstance, NodePropertyValue,
    StoredPath, TransformReferenceProperty,
};
pub use refstore::{
    BoundingBoxOut, CustomSDFCallbackEventHandler, GeometryNeed, GeometryResolver, ReferenceEnv,
    ReferenceStore,
};
pub use registry::{NodeDescription, NodeRegistry, PinDecl, PropertyDecl, PropertyKind};
pub use requests::{GraphRequest, RequestLog};
pub use sampler::{SampleValue, SamplingPlane, VolumetricSample, VolumetricSampler};
pub use timeline::{EditContext, FeatureOwner, TimelineMarkerState, check_edit_preconditions};
pub use types::{
    Color, ControlPointInterpolators, FieldValue, GraphOutputNodeTypes, GraphTypes, NodePinTypes,
    PinKind, PinValueType, VolFieldModelType,
};
