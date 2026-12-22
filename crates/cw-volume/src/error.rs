//! Error type of the volumetric layer.
//!
//! The XLayer API wraps every validation failure as `Xl::Exception(file, line, message, code)`;
//! implementation methods raise it inside the client-call scope and the caller sees the method's
//! neutral value (null, `false`, empty array) plus the code and message in `getLastError`. The
//! volume area uses code **3** (`BadApiCallError`) for caller mistakes — null or out-of-range
//! arguments, wrong state (edit preconditions), duplicate names, unknown node types — and code
//! **2** (`InternalValidationError`) for internal post-condition failures (control-point
//! validation, missing model, evaluator-creation failures). One core helper can surface code
//! **100**: `Vector3D.isPerpendicularTo` raises it for a zero-length vector, which
//! `VolumetricSampler::set_plane_sampling` reaches through its perpendicularity test.
//!
//! Message texts are implementation strings; this crate reproduces the (code, message) pairs
//! with descriptive messages — the exact original texts are captured by the differential
//! harness per feature map item 01.

use std::fmt;

/// Fusion's generic error codes, as the volumetric layer reports them through `getLastError`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum VolumeErrorCode {
    /// No error.
    Ok = 0,
    /// Unexpected failure — the code logged for any non-`Xl::Exception` C++ exception.
    UnexpectedError = 1,
    /// An internal post-condition failed; the message is a local diagnostic phrase (the
    /// native message prefix is recorded in the registry).
    InternalValidationError = 2,
    /// An argument was rejected or the object is in the wrong state.
    BadApiCallError = 3,
    /// A failure specific to the class (the core perpendicularity test for zero-length vectors).
    ClassSpecificError = 100,
}

/// Failure of a volumetric model, graph or sampler operation.
///
/// Factories and getters return `Err` where Fusion returns null, setters `Err` where Fusion
/// returns `false`. Each variant carries the Fusion error code of the branch; the message is the
/// descriptive text this crate logs (the original implementation strings are parity inputs taken
/// from the harness, not from the spec).
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum VolumeError {
    /// A null or empty argument: code 3. The payload is the argument's API name.
    InvalidParameter(&'static str),
    /// A null entry inside a points array: code 3. The payload is the argument's API name.
    NullPointEntry(&'static str),
    /// The graph edit preconditions failed: the model does not belong to a
    /// `VolumetricCustomFeature`, or the timeline marker does not sit immediately after it.
    /// Code 3 (section 10 edit preconditions).
    EditPrecondition,
    /// A node with the same name already exists in the graph: code 3. The payload is the name.
    DuplicateNodeName(String),
    /// The node type is not a name in the AVK node registry: code 3. The payload is the type.
    UnknownNodeType(String),
    /// A node cannot be deleted because it is a built-in output node: `false` (no code).
    OutputNodeNotDeletable,
    /// Two pins of the same direction were passed to connect/disconnect: code 3.
    SamePinDirection,
    /// The two pins belong to different models or different graph types: code 3.
    DifferentGraphs,
    /// The argument pin is null or not a pin of this implementation: code 3.
    NotAVolumePin,
    /// The connection was refused by AVK because the source or destination node is not
    /// present in the graph (outcome 6 of `add_connector`; unreachable through the API —
    /// the pin-resolution gate covers it, recorded in the registry): code 3 carrying the request's status text.
    NodeNotPresent,
    /// The connection was refused because the connector is already present (outcome 8 of
    /// `add_connector`; never reached through the API — the connection replacement removes
    /// the old connector, recorded in the registry): code 3 carrying the request's status text.
    DuplicateConnector,
    /// The connection was refused because the destination input already has a connector
    /// (outcome 11 of `add_connector`; never reached through the API — the connection
    /// replacement removes the old connector, recorded in the registry): code 3 carrying the request's status text.
    TargetAlreadyConnected,
    /// No connector currently joins the two pins (`disconnect` returns `false`): code 3.
    NoConnector,
    /// The connection was refused by AVK because the pins have different value types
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
    /// A channel uuid is not present in the graph (outcome 6): code 3.
    ChannelNotPresent,
    /// A control-point parameter exactly equals an existing one: code 2, map unchanged.
    DuplicateControlPointParameter,
    /// An interpolator value outside the four enum values: code 2.
    InvalidInterpolator,
    /// An evaluator could not be built for the node or pin: code 3.
    EvaluatorCannotBeBuilt,
    /// A pin type outside the supported set: code 3.
    UnsupportedPinType,
    /// The sampler's model is missing: code 2.
    NoModel,
    /// An internal failure (reference-store errors, evaluator creation in channel evaluation):
    /// code 2. The payload names the failing step.
    Internal(&'static str),
    /// A geometry entity reference cannot be resolved in its assembly context: code 3.
    UnresolvableGeometryContext,
    /// A geometry entity kind is not accepted by the geometry property: code 3.
    InvalidGeometryKind,
    /// None of the stored geometry paths resolves to a live API object while at least one
    /// path is stored: code 3 (section 10.8, the `value` getter).
    NoResolvableGeometry,
    /// A `BeamNetwork` failed validation when assigned to a geometry property: code 3.
    InvalidBeamNetwork,
    /// The core perpendicularity test was asked for a zero-length vector: code 100
    /// (`Vector3D.isPerpendicularTo`, section 2).
    ZeroLengthPerpendicularTest,
}

impl VolumeError {
    /// The Fusion error code the branch reports through `getLastError`.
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
            | Self::ChannelNotPresent
            | Self::EvaluatorCannotBeBuilt
            | Self::UnsupportedPinType
            | Self::UnresolvableGeometryContext
            | Self::InvalidGeometryKind
            | Self::NoResolvableGeometry
            | Self::InvalidBeamNetwork => VolumeErrorCode::BadApiCallError,
            Self::OutputNodeNotDeletable => VolumeErrorCode::Ok,
            Self::DuplicateControlPointParameter
            | Self::InvalidInterpolator
            | Self::NoModel
            | Self::Internal(_) => VolumeErrorCode::InternalValidationError,
            Self::ZeroLengthPerpendicularTest => VolumeErrorCode::ClassSpecificError,
        }
    }

    /// The descriptive message this crate logs for the branch (parity texts come from the
    /// harness, feature map item 01).
    #[must_use]
    pub fn message(&self) -> String {
        match self {
            Self::InvalidParameter(name) => format!("Invalid parameter {name}"),
            Self::NullPointEntry(name) => format!("Null point entry in {name}"),
            Self::EditPrecondition => {
                "Graph edit requires a VolumetricCustomFeature with the timeline marker \
                 immediately after it"
                    .to_owned()
            }
            Self::DuplicateNodeName(name) => format!("A node named {name} already exists"),
            Self::UnknownNodeType(name) => format!("Unknown node type {name}"),
            Self::OutputNodeNotDeletable => "Output nodes cannot be deleted".to_owned(),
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
            Self::ChannelNotPresent => "Channel is not present in the graph".to_owned(),
            Self::DuplicateControlPointParameter => {
                "A control point with the same parameter already exists".to_owned()
            }
            Self::InvalidInterpolator => "Invalid control point interpolator".to_owned(),
            Self::EvaluatorCannotBeBuilt => "Could not build an evaluator for the node".to_owned(),
            Self::UnsupportedPinType => "Unsupported pin type".to_owned(),
            Self::NoModel => "The sampler has no model".to_owned(),
            Self::Internal(step) => format!("internal post-condition failed: {step}"),
            Self::UnresolvableGeometryContext => {
                "The geometry context cannot be resolved".to_owned()
            }
            Self::InvalidGeometryKind => "The geometry entity kind is not accepted".to_owned(),
            Self::NoResolvableGeometry => {
                "None of the geometry references resolves to a live object".to_owned()
            }
            Self::InvalidBeamNetwork => "The beam network is invalid".to_owned(),
            Self::ZeroLengthPerpendicularTest => {
                "zero-length vectors cannot be tested for perpendicularity".to_owned()
            }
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
        // Section 10: edit preconditions fail with code 3.
        assert_eq!(
            VolumeError::EditPrecondition.code(),
            VolumeErrorCode::BadApiCallError
        );
        // Section 10.9: equal control-point parameter is refused with code 2.
        assert_eq!(
            VolumeError::DuplicateControlPointParameter.code(),
            VolumeErrorCode::InternalValidationError
        );
        // Section 2: the core perpendicularity test raises code 100.
        assert_eq!(
            VolumeError::ZeroLengthPerpendicularTest.code(),
            VolumeErrorCode::ClassSpecificError
        );
        assert_eq!(VolumeErrorCode::BadApiCallError as i32, 3);
        assert_eq!(VolumeErrorCode::InternalValidationError as i32, 2);
    }
}
