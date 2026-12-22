//! Value and enumeration types of the volumetric model (`adsk::volume`).
//!
//! Enumerations mirror the public `adsk::volume` API enums. Lengths are centimetres and
//! angles radians. The crate's pin value type codes are 1 = scalar, 3 = vector (three doubles) and 4 = colour (RGBA); any other value is an error
//! with code 3 when mapped to a [`NodePinTypes`].

use cw_math::{Point3, Vector3};

/// Interpolation styles of a control-point map point (`ControlPointInterpolators`).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[repr(u8)]
pub enum ControlPointInterpolators {
    /// Linear interpolation.
    Linear = 0,
    /// Nearest endpoint.
    Nearest = 1,
    /// Cubic interpolation.
    Cubic = 2,
    /// Smooth interpolation.
    Smooth = 3,
}

impl ControlPointInterpolators {
    /// Maps a stored ordinal to the enum; values outside the four enum values are refused.
    pub fn from_ord(v: u8) -> Option<Self> {
        match v {
            0 => Some(Self::Linear),
            1 => Some(Self::Nearest),
            2 => Some(Self::Cubic),
            3 => Some(Self::Smooth),
            _ => None,
        }
    }
}

/// The built-in output node types of a graph (`GraphOutputNodeTypes`).
///
/// The primary graph has types 0–5 and the cell graph has types 6–7.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[repr(u8)]
pub enum GraphOutputNodeTypes {
    /// Boundary SDF output (scalar, primary graph).
    BoundarySdf = 0,
    /// Lattice density output (scalar, primary graph).
    LatticeDensity = 1,
    /// Colour output (RGBA, primary graph).
    Color = 2,
    /// Lattice coordinates output (vector, primary graph).
    LatticeCoordinates = 3,
    /// Texture density output (scalar, primary graph).
    TextureDensity = 4,
    /// Texture coordinates output (vector, primary graph).
    TextureCoordinates = 5,
    /// Cell lattice shape output (scalar, cell graph).
    CellLatticeShape = 6,
    /// Cell texture shape output (scalar, cell graph).
    CellTextureShape = 7,
}

impl GraphOutputNodeTypes {
    /// Maps a stored ordinal to the enum.
    pub fn from_u8(v: u8) -> Option<Self> {
        match v {
            0 => Some(Self::BoundarySdf),
            1 => Some(Self::LatticeDensity),
            2 => Some(Self::Color),
            3 => Some(Self::LatticeCoordinates),
            4 => Some(Self::TextureDensity),
            5 => Some(Self::TextureCoordinates),
            6 => Some(Self::CellLatticeShape),
            7 => Some(Self::CellTextureShape),
            _ => None,
        }
    }

    /// Whether this output type belongs to the primary graph (types 0–5).
    pub fn is_primary(self) -> bool {
        (self as u8) <= 5
    }

    /// Whether this output type belongs to the cell graph (types 6–7).
    pub fn is_cell(self) -> bool {
        (self as u8) >= 6
    }

    /// The value type the output channel carries.
    pub fn value_type(self) -> PinValueType {
        match self {
            Self::BoundarySdf
            | Self::LatticeDensity
            | Self::TextureDensity
            | Self::CellLatticeShape
            | Self::CellTextureShape => PinValueType::Scalar,
            Self::LatticeCoordinates | Self::TextureCoordinates => PinValueType::Vector,
            Self::Color => PinValueType::Color,
        }
    }
}

/// Which graph of a model is addressed (`GraphTypes`).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Default)]
#[repr(u8)]
pub enum GraphTypes {
    /// The primary graph.
    #[default]
    Primary = 0,
    /// The cell graph.
    Cell = 1,
}

/// The type of a volumetric model (`VolFieldModel::getModelType`).
///
/// The type is derived from the primary graph on every call: the lattice model (type 1) has
/// its lattice density channel fed, the textured model (type 2) its texture density channel,
/// the textured lattice model (type 3) both, and type 0 neither (a deleted density channel
/// counts as unfed). [`VolFieldModelType::from_u8`] refuses any other value. The lattice
/// model is the `Default`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Default)]
#[repr(u8)]
pub enum VolFieldModelType {
    /// Neither density channel is fed (type 0): `canEvaluateGraph` is false for any graph
    /// that has a channel node.
    Empty = 0,
    /// A lattice model (type 1).
    #[default]
    Lattice = 1,
    /// A textured model (type 2).
    Textured = 2,
    /// A textured lattice model (type 3): `canEvaluateGraph` checks every channel node.
    TexturedLattice = 3,
}

impl VolFieldModelType {
    /// Maps a stored type value; any value other than 0, 1, 2 and 3 is not described.
    #[must_use]
    pub fn from_u8(v: u8) -> Option<Self> {
        match v {
            0 => Some(Self::Empty),
            1 => Some(Self::Lattice),
            2 => Some(Self::Textured),
            3 => Some(Self::TexturedLattice),
            _ => None,
        }
    }
}

/// The value type of a node pin (`NodePinTypes`).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[repr(u8)]
pub enum NodePinTypes {
    /// Unknown / unsupported pin type.
    Unknown = 0,
    /// A scalar (double).
    Scalar = 1,
    /// A vector (three doubles).
    Vector = 2,
    /// A colour (RGBA).
    Color = 3,
}

/// The pin value types of the crate's registry.
///
/// The crate's registry uses value type 1 = scalar, 3 = vector (three doubles) and 4 = colour
/// (RGBA); `GraphNodePin::pinType` maps them to [`NodePinTypes`], and any other value is an
/// error with code 3.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[repr(u8)]
pub enum PinValueType {
    /// A scalar (registry value type 1).
    Scalar = 1,
    /// A vector of three doubles (registry value type 3).
    Vector = 3,
    /// An RGBA colour (registry value type 4).
    Color = 4,
}

impl PinValueType {
    /// Maps a registry value type to the API [`NodePinTypes`]; any other value is refused.
    pub fn to_node_pin_type(v: u8) -> Option<NodePinTypes> {
        match v {
            1 => Some(NodePinTypes::Scalar),
            3 => Some(NodePinTypes::Vector),
            4 => Some(NodePinTypes::Color),
            _ => None,
        }
    }

    /// The API pin type of this registry value type.
    pub fn node_pin_type(self) -> NodePinTypes {
        match self {
            Self::Scalar => NodePinTypes::Scalar,
            Self::Vector => NodePinTypes::Vector,
            Self::Color => NodePinTypes::Color,
        }
    }
}

/// The input kind a registry pin record carries.
///
/// 0 is a required input, 1 an optional input and 2 the optional position input; output pins
/// carry kind 3, which the API never reads.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[repr(u8)]
pub enum PinKind {
    /// A required input (kind 0).
    Required = 0,
    /// An optional input (kind 1).
    Optional = 1,
    /// The optional position input (kind 2): when nothing is connected it evaluates to the
    /// current sample position.
    Position = 2,
    /// An output pin (kind 3); the API never reads this kind.
    Output = 3,
}

impl PinKind {
    /// `isOptional` is "kind ≠ 0" for input pins.
    pub fn is_optional(self) -> bool {
        !matches!(self, Self::Required)
    }
}

/// An RGBA colour (`core::Color`).
///
/// The API's `core::Color` carries four channels; colour control-point maps interpolate all
/// four (an empty colour map evaluates to all four channels 0). The
/// colour channels are plain doubles in the same order r, g, b, a.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Color {
    /// Red channel.
    pub r: f64,
    /// Green channel.
    pub g: f64,
    /// Blue channel.
    pub b: f64,
    /// Alpha channel.
    pub a: f64,
}

impl Color {
    /// Builds a colour from its four channels.
    #[inline]
    #[must_use]
    pub const fn new(r: f64, g: f64, b: f64, a: f64) -> Self {
        Self { r, g, b, a }
    }

    /// Black with full alpha.
    pub const BLACK: Self = Self::new(0.0, 0.0, 0.0, 1.0);
    /// White with full alpha.
    pub const WHITE: Self = Self::new(1.0, 1.0, 1.0, 1.0);
    /// The all-zero colour an empty colour control-point map evaluates to.
    pub const ZERO: Self = Self::new(0.0, 0.0, 0.0, 0.0);

    /// Linear interpolation between two colours, channel by channel.
    #[must_use]
    pub fn lerp(self, other: Self, t: f64) -> Self {
        Self {
            r: self.r + (other.r - self.r) * t,
            g: self.g + (other.g - self.g) * t,
            b: self.b + (other.b - self.b) * t,
            a: self.a + (other.a - self.a) * t,
        }
    }

    /// The four channels in r, g, b, a order.
    #[must_use]
    pub const fn as_array(self) -> [f64; 4] {
        [self.r, self.g, self.b, self.a]
    }
}

impl std::ops::Add for Color {
    type Output = Self;

    fn add(self, rhs: Self) -> Self {
        Self {
            r: self.r + rhs.r,
            g: self.g + rhs.g,
            b: self.b + rhs.b,
            a: self.a + rhs.a,
        }
    }
}

impl std::ops::Mul<f64> for Color {
    type Output = Self;

    fn mul(self, rhs: f64) -> Self {
        Self {
            r: self.r * rhs,
            g: self.g * rhs,
            b: self.b * rhs,
            a: self.a * rhs,
        }
    }
}

impl Default for Color {
    fn default() -> Self {
        Self::ZERO
    }
}

/// A field value evaluated at a sample point: scalar, vector or colour.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum FieldValue {
    /// A scalar (double).
    Scalar(f64),
    /// A vector (three doubles), in cm when the channel is a length.
    Vector(Vector3),
    /// An RGBA colour.
    Color(Color),
}

impl FieldValue {
    /// The pin value type of this value.
    pub fn value_type(self) -> PinValueType {
        match self {
            Self::Scalar(_) => PinValueType::Scalar,
            Self::Vector(_) => PinValueType::Vector,
            Self::Color(_) => PinValueType::Color,
        }
    }

    /// The scalar value, if this is a scalar.
    pub fn as_scalar(self) -> Option<f64> {
        match self {
            Self::Scalar(v) => Some(v),
            _ => None,
        }
    }

    /// The vector value, if this is a vector.
    pub fn as_vector(self) -> Option<Vector3> {
        match self {
            Self::Vector(v) => Some(v),
            _ => None,
        }
    }

    /// The colour value, if this is a colour.
    pub fn as_color(self) -> Option<Color> {
        match self {
            Self::Color(c) => Some(c),
            _ => None,
        }
    }
}

/// A 3-D point in the model's component coordinates (cm).
pub type Point3D = Point3;
/// A 3-D vector in the model's component coordinates (cm when it is a length).
pub type Vector3D = Vector3;

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn interpolator_ordinals() {
        assert_eq!(
            ControlPointInterpolators::from_ord(0),
            Some(ControlPointInterpolators::Linear)
        );
        assert_eq!(
            ControlPointInterpolators::from_ord(3),
            Some(ControlPointInterpolators::Smooth)
        );
        assert_eq!(ControlPointInterpolators::from_ord(4), None);
    }

    #[test]
    fn output_node_type_graph_membership() {
        assert!(GraphOutputNodeTypes::from_u8(5).unwrap().is_primary());
        assert!(!GraphOutputNodeTypes::from_u8(5).unwrap().is_cell());
        assert!(GraphOutputNodeTypes::from_u8(6).unwrap().is_cell());
        assert!(!GraphOutputNodeTypes::from_u8(6).unwrap().is_primary());
        assert_eq!(GraphOutputNodeTypes::from_u8(8), None);
    }

    #[test]
    fn model_type_ordinals() {
        assert_eq!(
            VolFieldModelType::from_u8(1),
            Some(VolFieldModelType::Lattice)
        );
        assert_eq!(
            VolFieldModelType::from_u8(2),
            Some(VolFieldModelType::Textured)
        );
        assert_eq!(
            VolFieldModelType::from_u8(3),
            Some(VolFieldModelType::TexturedLattice)
        );
        assert_eq!(
            VolFieldModelType::from_u8(0),
            Some(VolFieldModelType::Empty)
        );
        assert_eq!(VolFieldModelType::from_u8(4), None);
    }

    #[test]
    fn registry_value_type_mapping() {
        assert_eq!(
            PinValueType::to_node_pin_type(1),
            Some(NodePinTypes::Scalar)
        );
        assert_eq!(
            PinValueType::to_node_pin_type(3),
            Some(NodePinTypes::Vector)
        );
        assert_eq!(PinValueType::to_node_pin_type(4), Some(NodePinTypes::Color));
        assert_eq!(PinValueType::to_node_pin_type(0), None);
        assert_eq!(PinValueType::to_node_pin_type(2), None);
    }

    #[test]
    fn optional_is_kind_not_zero() {
        assert!(!PinKind::Required.is_optional());
        assert!(PinKind::Optional.is_optional());
        assert!(PinKind::Position.is_optional());
    }
}
