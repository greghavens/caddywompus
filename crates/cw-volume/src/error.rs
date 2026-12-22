//! Error type of the volumetric model.
//!
//! A failing API call returns its neutral value (null, `false`, empty array) and reports the
//! code and message through `getLastError`. The volume area uses code **3** (`BadApiCallError`)
//! for caller mistakes — null or out-of-range arguments, objects of another model, wrong state
//! (edit preconditions, a rolled-back feature), duplicate names, unknown node types, channels
//! that cannot be resolved — code **2** (`InternalValidationError`) for internal
//! post-condition failures (control-point validation, a node that no longer exists in its
//! graph), code **4** (`UnderlyingObjectDeletedError`) for calls on a model that no longer
//! exists, and code **1** (`UnexpectedError`) for failures outside those paths: a sample-point
//! allocation that cannot be made, a custom SDF handler that panics.
//!
//! The message texts are the crate's own descriptive messages; the codes are the API's.

use std::fmt;

/// The API's generic error codes, as reported through `getLastError`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum VolumeErrorCode {
    /// No error.
    Ok = 0,
    /// Unexpected failure — the code logged for any failure other than a validation exception.
    UnexpectedError = 1,
    /// An internal post-condition failed; the message is the crate's own diagnostic phrase.
    InternalValidationError = 2,
    /// An argument was rejected or the object is in the wrong state.
    BadApiCallError = 3,
    /// The object the call is made on no longer exists.
    UnderlyingObjectDeletedError = 4,
}

/// Failure of a volumetric model, graph or sampler operation.
///
/// Factories and getters return `Err` where the API returns null, setters `Err` where the API
/// returns `false`. Each variant carries the API error code of the branch; the message is the
/// crate's own descriptive text.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum VolumeError {
    /// A null or empty argument: code 3. The payload is the argument's API name.
    InvalidParameter(&'static str),
    /// A null entry inside a points array: code 3. The payload is the argument's API name.
    NullPointEntry(&'static str),
    /// The timeline marker does not sit immediately after the custom feature the object was
    /// obtained through: code 3.
    EditPrecondition,
    /// A node with the same name already exists in the graph: code 3. The payload is the name.
    DuplicateNodeName(String),
    /// The node type is not a name in the node registry: code 3. The payload is the type.
    UnknownNodeType(String),
    /// The object is not associated with a `VolumetricCustomFeature`: code 3.
    NoCustomFeature,
    /// The feature is rolled back (the timeline marker sits before it): code 3.
    FeatureRolledBack,
    /// The boundary body already has a volumetric model: code 3.
    BodyHasModel,
    /// The design is a direct-modelling design: code 3.
    DirectModellingDesign,
    /// The boundary body belongs to another component than the feature: code 3.
    BodyInOtherComponent,
    /// The boundary body already has a custom feature: code 3.
    CustomFeatureExists,
    /// A control-point index is out of range: code 3.
    ControlPointIndexOutOfRange,
    /// The node no longer exists in its graph, or its model no longer exists: code 2.
    StaleNode,
    /// The model the call is made on no longer exists: code 4.
    ObjectDeleted,
    /// Two pins of the same direction were passed to connect/disconnect: code 3.
    SamePinDirection,
    /// The two pins belong to different models or different graph types: code 3.
    DifferentGraphs,
    /// The argument pin is null or not a pin of this implementation: code 3.
    NotAVolumePin,
    /// The connection was refused because the source or destination node is not present in
    /// the graph (outcome 6): code 3 carrying the request's status text.
    NodeNotPresent,
    /// The connection was refused because the connector is already present (outcome 8):
    /// code 3 carrying the request's status text.
    DuplicateConnector,
    /// The connection was refused because the destination input already has a connector
    /// (outcome 11): code 3 carrying the request's status text.
    TargetAlreadyConnected,
    /// No connector currently joins the two pins (`disconnect` returns `false`): code 3.
    NoConnector,
    /// The connection was refused because the pins have different value types
    /// (outcome 10): code 3 carrying the request's status text.
    PinTypeMismatch,
    /// The connection was refused because it joins a node to itself or closes a cycle
    /// (outcome 24): code 3 carrying the request's status text.
    CycleBlocked,
    /// A pin index is out of range (outcome 9): code 3.
    PinIndexOutOfRange,
    /// A required input is unconnected (outcome 20): code 3.
    MissingRequiredInput,
    /// A node's own properties are not usable (outcome 22): code 3.
    BadProperty,
    /// A control-point parameter exactly equals an existing one: code 2, map unchanged.
    DuplicateControlPointParameter,
    /// An interpolator value outside the four enum values: code 2.
    InvalidInterpolator,
    /// An evaluator could not be built for the node or pin: code 3.
    EvaluatorCannotBeBuilt,
    /// A pin type outside the supported set: code 3.
    UnsupportedPinType,
    /// An internal failure (reference-store errors, evaluator creation in channel evaluation):
    /// code 2. The payload names the failing step.
    Internal(&'static str),
    /// A geometry entity reference cannot be resolved in its assembly context: code 3.
    UnresolvableGeometryContext,
    /// A geometry entity kind is not accepted by the geometry property: code 3.
    InvalidGeometryKind,
    /// None of the stored geometry paths resolves to a live API object while at least one
    /// path is stored: code 3 (the `value` getter).
    NoResolvableGeometry,
    /// A `BeamNetwork` failed validation when assigned to a geometry property: code 3.
    InvalidBeamNetwork,
    /// A failure outside the validation paths: code 1. The payload names the failing step.
    Unexpected(&'static str),
}

impl VolumeError {
    /// The API error code the branch reports through `getLastError`.
    #[must_use]
    pub fn code(&self) -> VolumeErrorCode {
        match self {
            Self::InvalidParameter(_)
            | Self::NullPointEntry(_)
            | Self::EditPrecondition
            | Self::DuplicateNodeName(_)
            | Self::UnknownNodeType(_)
            | Self::SamePinDirection
            | Self::DifferentGraphs
            | Self::NotAVolumePin
            | Self::NodeNotPresent
            | Self::DuplicateConnector
            | Self::TargetAlreadyConnected
            | Self::NoConnector
            | Self::PinTypeMismatch
            | Self::CycleBlocked
            | Self::PinIndexOutOfRange
            | Self::MissingRequiredInput
            | Self::BadProperty
            | Self::EvaluatorCannotBeBuilt
            | Self::UnsupportedPinType
            | Self::UnresolvableGeometryContext
            | Self::InvalidGeometryKind
            | Self::NoResolvableGeometry
            | Self::InvalidBeamNetwork
            | Self::NoCustomFeature
            | Self::FeatureRolledBack
            | Self::BodyHasModel
            | Self::DirectModellingDesign
            | Self::BodyInOtherComponent
            | Self::CustomFeatureExists
            | Self::ControlPointIndexOutOfRange => VolumeErrorCode::BadApiCallError,
            Self::DuplicateControlPointParameter
            | Self::InvalidInterpolator
            | Self::StaleNode
            | Self::Internal(_) => VolumeErrorCode::InternalValidationError,
            Self::ObjectDeleted => VolumeErrorCode::UnderlyingObjectDeletedError,
            Self::Unexpected(_) => VolumeErrorCode::UnexpectedError,
        }
    }

    /// The descriptive message this crate logs for the branch.
    #[must_use]
    pub fn message(&self) -> String {
        match self {
            Self::InvalidParameter(name) => format!("Invalid parameter {name}"),
            Self::NullPointEntry(name) => format!("Null point entry in {name}"),
            Self::EditPrecondition => {
                "Graph edit requires the timeline marker immediately after the custom feature"
                    .to_owned()
            }
            Self::DuplicateNodeName(name) => format!("A node named {name} already exists"),
            Self::UnknownNodeType(name) => format!("Unknown node type {name}"),
            Self::NoCustomFeature => {
                "The object was not obtained through a VolumetricCustomFeature".to_owned()
            }
            Self::FeatureRolledBack => "The feature is rolled back".to_owned(),
            Self::BodyHasModel => "The body already has a volumetric model".to_owned(),
            Self::DirectModellingDesign => {
                "Volumetric features need a parametric design".to_owned()
            }
            Self::BodyInOtherComponent => "The body belongs to another component".to_owned(),
            Self::CustomFeatureExists => {
                "The body already has a volumetric custom feature".to_owned()
            }
            Self::ControlPointIndexOutOfRange => "Control point index out of range".to_owned(),
            Self::StaleNode => "The node no longer exists".to_owned(),
            Self::ObjectDeleted => "The volumetric model no longer exists".to_owned(),
            Self::SamePinDirection => "One input pin and one output pin are required".to_owned(),
            Self::DifferentGraphs => {
                "The pins belong to different models or graph types".to_owned()
            }
            Self::NotAVolumePin => "The argument is not a pin of this implementation".to_owned(),
            Self::NodeNotPresent => "The connection's node is not present in the graph".to_owned(),
            Self::DuplicateConnector => "The connector is already present".to_owned(),
            Self::TargetAlreadyConnected => "The input pin already has a connector".to_owned(),
            Self::NoConnector => "No connector joins the two pins".to_owned(),
            Self::PinTypeMismatch => "The pin value types differ".to_owned(),
            Self::CycleBlocked => "The connection would close a cycle".to_owned(),
            Self::PinIndexOutOfRange => "Pin index out of range".to_owned(),
            Self::MissingRequiredInput => "Required input is not connected".to_owned(),
            Self::BadProperty => "Node properties are not usable".to_owned(),
            Self::DuplicateControlPointParameter => {
                "A control point with the same parameter already exists".to_owned()
            }
            Self::InvalidInterpolator => "Invalid control point interpolator".to_owned(),
            Self::EvaluatorCannotBeBuilt => "Could not build an evaluator for the node".to_owned(),
            Self::UnsupportedPinType => "Unsupported pin type".to_owned(),
            Self::Internal(step) => format!("internal post-condition failed: {step}"),
            Self::UnresolvableGeometryContext => {
                "The geometry context cannot be resolved".to_owned()
            }
            Self::InvalidGeometryKind => "The geometry entity kind is not accepted".to_owned(),
            Self::NoResolvableGeometry => {
                "None of the geometry references resolves to a live object".to_owned()
            }
            Self::InvalidBeamNetwork => "The beam network is invalid".to_owned(),
            Self::Unexpected(step) => format!("unexpected failure: {step}"),
        }
    }
}

impl fmt::Display for VolumeError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{} ({})", self.message(), self.code() as i32)
    }
}

impl std::error::Error for VolumeError {}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn codes_match_the_spec_branches() {
        // Edit preconditions fail with code 3.
        assert_eq!(
            VolumeError::EditPrecondition.code(),
            VolumeErrorCode::BadApiCallError
        );
        // An equal control-point parameter is refused with code 2.
        assert_eq!(
            VolumeError::DuplicateControlPointParameter.code(),
            VolumeErrorCode::InternalValidationError
        );
        // Failures outside the validation paths give code 1.
        assert_eq!(
            VolumeError::Unexpected("x").code(),
            VolumeErrorCode::UnexpectedError
        );
        assert_eq!(VolumeErrorCode::BadApiCallError as i32, 3);
        assert_eq!(VolumeErrorCode::InternalValidationError as i32, 2);
        assert_eq!(VolumeErrorCode::UnderlyingObjectDeletedError as i32, 4);
        assert_eq!(
            VolumeError::ObjectDeleted.code(),
            VolumeErrorCode::UnderlyingObjectDeletedError
        );
        assert_eq!(
            VolumeError::StaleNode.code(),
            VolumeErrorCode::InternalValidationError
        );
    }
}
