//! The node-description registry.
//!
//! The registry holds **53** node descriptions, kept in registration order. Each description
//! carries a name, a UUID, its input pins, its output pins and its property declarations
//! with their defaults. Lookup by name is exact and case-sensitive.
//!
//! `allPossibleNodeTypes` lists the names in the order of the name table the descriptions
//! are registered into — a chained hash map keyed by the 64-bit FNV-1a hash of the name
//! (see [`NodeRegistry::all_possible_node_types`]) — minus the nine hidden ids
//! `Texture2dScalar`, `Texture2dVector`, `Texture2dColor`, `Texture3dScalar`,
//! `Texture3dVector`, `Texture3dColor`, `ScalarChannel`, `VectorChannel`, `ColorChannel`,
//! which leaves **44** names.
//!
//! A pin has a value type (scalar, vector of three doubles, or RGBA colour) and an input kind
//! (required, optional, or the position input that reads the sample point when unconnected);
//! output pins carry [`PinKind::Output`]. The optional inputs of the Combine nodes default to
//! 0 and the two `ShellSDF` factor inputs to 1. Property values have no declared ranges: any
//! value of the declared kind is stored as given (the `op` name of the operator nodes is the
//! one exception, see [`crate::properties::BINARY_OPERATOR_OPS`]).

use crate::properties::{
    ControlPointMap, GeometryProperty, NodePropertyValue, TransformReferenceProperty,
};
use crate::types::{Color, PinKind, PinValueType, Vector3D};

/// One input or output pin of a node description.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PinDecl {
    /// The pin name (identifies the pin's role).
    pub name: &'static str,
    /// The pin's value type.
    pub value_type: PinValueType,
    /// The pin's input kind (output pins carry [`PinKind::Output`]).
    pub kind: PinKind,
    /// The value an unconnected optional scalar input reads (0 unless declared).
    pub default: f64,
}

/// A property declaration of a node description: the non-localised API name, the kind and
/// the default value a new node starts with.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PropertyDecl {
    /// The non-localised property name.
    pub name: &'static str,
    /// The declared kind of the property.
    pub kind: PropertyKind,
    /// The value a new node starts with.
    pub default: PropertyDefault,
}

impl PropertyDecl {
    /// The default value as a stored property value.
    #[must_use]
    pub fn default_value(&self) -> NodePropertyValue {
        match self.default {
            PropertyDefault::Bool(v) => NodePropertyValue::Bool(v),
            PropertyDefault::Int(v) => NodePropertyValue::Int(v),
            PropertyDefault::Scalar(v) => NodePropertyValue::Scalar(v),
            PropertyDefault::Str(v) => NodePropertyValue::Str(v.to_owned()),
            PropertyDefault::Vector(x, y, z) => NodePropertyValue::Vector(Vector3D::new(x, y, z)),
            PropertyDefault::Color(r, g, b, a) => NodePropertyValue::Color(Color::new(r, g, b, a)),
            PropertyDefault::Empty => match self.kind {
                PropertyKind::TransformRef => {
                    NodePropertyValue::TransformRef(TransformReferenceProperty::new())
                }
                PropertyKind::Geometry => NodePropertyValue::Geometry(GeometryProperty::new()),
                PropertyKind::ScalarMap => NodePropertyValue::ScalarMap(ControlPointMap::new()),
                PropertyKind::ColorMap => NodePropertyValue::ColorMap(ControlPointMap::new()),
                _ => NodePropertyValue::Reference(None),
            },
        }
    }
}

/// The property kinds.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PropertyKind {
    /// A boolean property.
    Bool,
    /// An integer property.
    Int,
    /// A double property.
    Scalar,
    /// A string property (a formula, an operator, kind or shape name).
    String,
    /// A vector property.
    Vector,
    /// A colour property.
    Color,
    /// A transform-reference property (an occurrence transform).
    TransformRef,
    /// A geometry property (the shared-slot property).
    Geometry,
    /// A reference to an external resource (the texture image).
    Reference,
    /// A scalar control-point map.
    ScalarMap,
    /// A colour control-point map.
    ColorMap,
}

/// The default value of a property declaration.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum PropertyDefault {
    /// A boolean.
    Bool(bool),
    /// An integer.
    Int(i64),
    /// A double.
    Scalar(f64),
    /// A string.
    Str(&'static str),
    /// A vector.
    Vector(f64, f64, f64),
    /// A colour.
    Color(f64, f64, f64, f64),
    /// The empty value of a reference, geometry or map property.
    Empty,
}

/// A node description: the registry record of one node type.
#[derive(Clone, Debug, PartialEq)]
pub struct NodeDescription {
    /// The registry name (exact, case-sensitive).
    pub name: &'static str,
    /// The description's fixed type UUID, in the byte order of its text form. The API does
    /// not expose it; stored documents identify node types by it.
    pub uuid: [u8; 16],
    /// The node's description text (`GraphNode.description`): empty for every node type but
    /// `FalloffMapping`, `SineWaveVectorScalar` and `ShellSDF`. The text is not localised.
    pub description: &'static str,
    /// The input pins, in order.
    pub inputs: &'static [PinDecl],
    /// The output pins, in order.
    pub outputs: &'static [PinDecl],
    /// The property declarations, in order.
    pub properties: &'static [PropertyDecl],
    /// Whether the name is one of the nine hidden ids filtered out of
    /// `all_possible_node_types`.
    pub hidden: bool,
}

const S: PinValueType = PinValueType::Scalar;
const V: PinValueType = PinValueType::Vector;
const C: PinValueType = PinValueType::Color;

/// A required input.
const fn req(name: &'static str, value_type: PinValueType) -> PinDecl {
    PinDecl {
        name,
        value_type,
        kind: PinKind::Required,
        default: 0.0,
    }
}

/// An optional scalar input with its default.
const fn opt(name: &'static str, default: f64) -> PinDecl {
    PinDecl {
        name,
        value_type: S,
        kind: PinKind::Optional,
        default,
    }
}

/// An output pin.
const fn out(name: &'static str, value_type: PinValueType) -> PinDecl {
    PinDecl {
        name,
        value_type,
        kind: PinKind::Output,
        default: 0.0,
    }
}

/// The position input (`xyz`, vector): the sample point when unconnected.
const XYZ: PinDecl = PinDecl {
    name: "xyz",
    value_type: V,
    kind: PinKind::Position,
    default: 0.0,
};

const fn prop(name: &'static str, kind: PropertyKind, default: PropertyDefault) -> PropertyDecl {
    PropertyDecl {
        name,
        kind,
        default,
    }
}
const fn p_bool(name: &'static str, v: bool) -> PropertyDecl {
    prop(name, PropertyKind::Bool, PropertyDefault::Bool(v))
}
const fn p_int(name: &'static str, v: i64) -> PropertyDecl {
    prop(name, PropertyKind::Int, PropertyDefault::Int(v))
}
const fn p_num(name: &'static str, v: f64) -> PropertyDecl {
    prop(name, PropertyKind::Scalar, PropertyDefault::Scalar(v))
}
const fn p_str(name: &'static str, v: &'static str) -> PropertyDecl {
    prop(name, PropertyKind::String, PropertyDefault::Str(v))
}
const fn p_vec(name: &'static str, x: f64, y: f64, z: f64) -> PropertyDecl {
    prop(name, PropertyKind::Vector, PropertyDefault::Vector(x, y, z))
}
const fn p_empty(name: &'static str, kind: PropertyKind) -> PropertyDecl {
    prop(name, kind, PropertyDefault::Empty)
}

const SOURCE_TFM: PropertyDecl = p_empty("source tfm ref", PropertyKind::TransformRef);
const TARGET_TFM: PropertyDecl = p_empty("target tfm ref", PropertyKind::TransformRef);

const TEXTURE_PROPS: &[PropertyDecl] = &[
    p_empty("texture", PropertyKind::Reference),
    p_bool("wrap", false),
    p_vec("center", 0.5, 0.5, 0.5),
    p_vec("dimensions", 1.0, 1.0, 1.0),
];

const OPERATOR_PROPS: &[PropertyDecl] = &[
    p_str("op", "add"),
    p_num("strengthA", 1.0),
    p_num("strengthB", 1.0),
];

const SURFACE_UVW_PROPS: &[PropertyDecl] = &[
    SOURCE_TFM,
    TARGET_TFM,
    p_empty("surface", PropertyKind::Geometry),
    p_bool("normalize uv", true),
    p_num("thin band", 0.0),
];

macro_rules! desc {
    ($name:literal, [$($i:expr),*], [$($o:expr),*], $props:expr, $hidden:expr) => {
        NodeDescription {
            name: $name,
            uuid: uuid_of($name),
            description: description_of($name),
            inputs: &[$($i),*],
            outputs: &[$($o),*],
            properties: $props,
            hidden: $hidden,
        }
    };
}

/// The 53 node descriptions, in registration order.
pub const NODE_DESCRIPTIONS: &[NodeDescription] = &[
    desc!(
        "BoxSDF",
        [XYZ],
        [out("sdf", S)],
        &[
            p_num("radius", 0.0),
            p_vec("center", 0.5, 0.5, 0.5),
            p_vec("dimensions", 1.0, 1.0, 1.0),
            p_bool("wireframe", false),
            p_num("edge thickness", 0.1),
        ],
        false
    ),
    desc!(
        "PlaneSDF",
        [XYZ],
        [out("sdf", S)],
        &[
            p_vec("origin", 0.0, 0.0, 0.0),
            p_vec("normal", 0.0, 0.0, 1.0),
        ],
        false
    ),
    desc!(
        "SphereSDF",
        [XYZ],
        [out("sdf", S)],
        &[p_num("radius", 1.0), p_vec("center", 0.0, 0.0, 0.0),],
        false
    ),
    desc!(
        "CylinderSDF",
        [XYZ],
        [out("sdf", S)],
        &[
            p_vec("start point", 0.0, 0.0, 0.0),
            p_vec("end point", 0.0, 0.0, 1.0),
            p_num("start radius", 0.1),
            p_num("end radius", 0.1),
            p_int("cap style", 2),
        ],
        false
    ),
    desc!(
        "TorusSDF",
        [XYZ],
        [out("sdf", S)],
        &[
            p_vec("center", 0.0, 0.0, 0.0),
            p_num("ring radius", 0.4),
            p_num("tube radius", 0.1),
        ],
        false
    ),
    desc!(
        "SphereUVW",
        [XYZ],
        [out("xyz", V)],
        &[
            p_num("radius", 1.0),
            p_vec("center", 0.0, 0.0, 0.0),
            p_bool("inverse", false),
        ],
        false
    ),
    desc!(
        "CylinderUVW",
        [XYZ],
        [out("xyz", V)],
        &[
            p_vec("start point", 0.0, 0.0, 0.0),
            p_vec("end point", 0.0, 0.0, 1.0),
            p_num("start radius", 0.1),
            p_num("end radius", 0.1),
        ],
        false
    ),
    desc!(
        "TorusUVW",
        [XYZ],
        [out("xyz", V)],
        &[
            p_vec("center", 0.0, 0.0, 0.0),
            p_num("ring radius", 0.4),
            p_num("tube radius", 0.1),
        ],
        false
    ),
    desc!(
        "TransformCoords",
        [XYZ],
        [out("xyz", V)],
        &[
            p_vec("translation", 0.0, 0.0, 0.0),
            p_vec("rotation", 0.0, 0.0, 0.0),
            p_vec("scaling", 1.0, 1.0, 1.0),
            p_bool("inverse", true),
        ],
        false
    ),
    desc!(
        "ConstantScalar",
        [],
        [out("value", S)],
        &[p_num("value", 0.0)],
        false
    ),
    desc!(
        "ConstantVector",
        [],
        [out("value", V)],
        &[p_vec("value", 0.0, 0.0, 0.0)],
        false
    ),
    desc!(
        "ConstantColor",
        [],
        [out("value", C)],
        &[prop(
            "value",
            PropertyKind::Color,
            PropertyDefault::Color(0.0, 0.0, 0.0, 0.0)
        ),],
        false
    ),
    desc!(
        "FunctionVectorToScalar",
        [XYZ],
        [out("f(xyz)", S)],
        &[p_str("function", "")],
        false
    ),
    desc!(
        "FunctionScalarToScalar",
        [req("x", S)],
        [out("f(x)", S)],
        &[p_str("function", "")],
        false
    ),
    desc!(
        "FunctionVectorToVector",
        [XYZ],
        [out("xyz", V)],
        &[p_str("x", ""), p_str("y", ""), p_str("z", ""),],
        false
    ),
    desc!(
        "FunctionVectorToColor",
        [XYZ],
        [out("rgba", C)],
        &[
            p_str("r", ""),
            p_str("g", ""),
            p_str("b", ""),
            p_str("a", ""),
        ],
        false
    ),
    desc!(
        "FunctionBinaryScalar",
        [req("x", S), req("y", S)],
        [out("f(x, y)", S)],
        &[p_str("function", ""),],
        false
    ),
    desc!(
        "FunctionBinaryVectorScalar",
        [XYZ, req("t", S)],
        [out("f(xyz, t)", V)],
        &[p_str("x", ""), p_str("y", ""), p_str("z", ""),],
        false
    ),
    desc!(
        "BinaryOperatorScalar",
        [req("a", S), req("b", S)],
        [out("Op(a, b)", S)],
        OPERATOR_PROPS,
        false
    ),
    desc!(
        "BinaryOperatorVector",
        [req("a", V), req("b", V)],
        [out("Op(a, b)", V)],
        OPERATOR_PROPS,
        false
    ),
    desc!(
        "BinaryOperatorColor",
        [req("a", C), req("b", C)],
        [out("Op(a, b)", C)],
        OPERATOR_PROPS,
        false
    ),
    desc!(
        "MultiplyScalar",
        [req("a", S), req("b", S)],
        [out("a * b", S)],
        &[],
        false
    ),
    desc!(
        "MultiplyVector",
        [req("a", V), req("b", S)],
        [out("a * b", V)],
        &[],
        false
    ),
    desc!(
        "MultiplyColor",
        [req("a", C), req("b", S)],
        [out("a * b", C)],
        &[],
        false
    ),
    desc!(
        "ControlPointMapScalarToScalar",
        [req("in", S)],
        [out("out", S)],
        &[p_empty("control point map", PropertyKind::ScalarMap),],
        false
    ),
    desc!(
        "ControlPointMapScalarToColor",
        [req("in", S)],
        [out("out", C)],
        &[p_empty("control point map", PropertyKind::ColorMap),],
        false
    ),
    desc!(
        "FalloffMapping",
        [req("in", S)],
        [out("out", S)],
        &[
            p_num("range", 0.1),
            p_num("offset", 0.0),
            p_num("peak density", 1.0),
            p_num("base density", 0.0),
            p_bool("hollow", false),
            p_str("shape", "quadric"),
        ],
        false
    ),
    desc!(
        "SineWaveVectorScalar",
        [XYZ],
        [out("out", S)],
        &[
            p_vec("direction", 1.0, 0.0, 0.0),
            p_num("amplitude", 1.0),
            p_num("wavelength", 1.0),
            p_num("shift", 0.0),
            p_bool("cosine", false),
        ],
        false
    ),
    desc!(
        "ReferencedGeometrySDF",
        [XYZ],
        [out("sdf", S)],
        &[
            SOURCE_TFM,
            TARGET_TFM,
            p_empty("geometry", PropertyKind::Geometry),
            p_int("distance type", 0),
            p_num("thin band limit", 0.0),
        ],
        false
    ),
    desc!(
        "ReferencedCurveLength",
        [XYZ],
        [out("len", S)],
        &[
            SOURCE_TFM,
            TARGET_TFM,
            p_empty("curve", PropertyKind::Geometry),
            p_bool("normalize", false),
            p_bool("use param", false),
        ],
        false
    ),
    desc!(
        "ReferencedCurveUVW",
        [XYZ],
        [out("uvw", V)],
        &[
            SOURCE_TFM,
            TARGET_TFM,
            p_empty("curve", PropertyKind::Geometry),
            p_bool("normalize length", false),
        ],
        false
    ),
    desc!(
        "ReferencedSurfaceUVW",
        [XYZ],
        [out("uvw", V)],
        SURFACE_UVW_PROPS,
        false
    ),
    desc!(
        "ReferencedBoundedSurfaceUVW",
        [XYZ],
        [out("uvw", V), out("in_dist", S)],
        SURFACE_UVW_PROPS,
        false
    ),
    desc!(
        "ReferencedAxialDistance",
        [XYZ],
        [out("closest_pt", V), out("signed_dist", S)],
        &[
            SOURCE_TFM,
            TARGET_TFM,
            p_empty("geometry", PropertyKind::Geometry),
            p_int("axis", 0),
            p_bool("perpendicular", true),
            p_num("thin band", 1e10),
        ],
        false
    ),
    desc!(
        "Texture2dScalar",
        [XYZ],
        [out("out", S)],
        TEXTURE_PROPS,
        true
    ),
    desc!(
        "Texture2dVector",
        [XYZ],
        [out("xyz", V)],
        TEXTURE_PROPS,
        true
    ),
    desc!(
        "Texture2dColor",
        [XYZ],
        [out("color", C)],
        TEXTURE_PROPS,
        true
    ),
    desc!(
        "Texture3dScalar",
        [XYZ],
        [out("out", S)],
        TEXTURE_PROPS,
        true
    ),
    desc!(
        "Texture3dVector",
        [XYZ],
        [out("xyz", V)],
        TEXTURE_PROPS,
        true
    ),
    desc!(
        "Texture3dColor",
        [XYZ],
        [out("color", C)],
        TEXTURE_PROPS,
        true
    ),
    desc!("ScalarChannel", [req("channel_value", S)], [], &[], true),
    desc!("VectorChannel", [req("channel_value", V)], [], &[], true),
    desc!("ColorChannel", [req("channel_value", C)], [], &[], true),
    desc!(
        "CombineScalarsToVector",
        [opt("x", 0.0), opt("y", 0.0), opt("z", 0.0)],
        [out("uvw", V)],
        &[],
        false
    ),
    desc!(
        "SplitVectorToScalars",
        [XYZ],
        [out("x", S), out("y", S), out("z", S)],
        &[],
        false
    ),
    desc!(
        "CombineScalarsToColor",
        [opt("r", 0.0), opt("g", 0.0), opt("b", 0.0), opt("a", 0.0)],
        [out("color", C)],
        &[],
        false
    ),
    desc!(
        "SplitColorToScalars",
        [req("color", C)],
        [out("r", S), out("g", S), out("b", S), out("a", S)],
        &[],
        false
    ),
    desc!(
        "ShellSDF",
        [
            req("sdf", S),
            opt("offset_factor", 1.0),
            opt("thickness_factor", 1.0)
        ],
        [out("sdf", S)],
        &[
            p_num("offset", 0.0),
            p_num("inner thickness", 0.1),
            p_num("outer thickness", 0.0),
        ],
        false
    ),
    desc!(
        "VoronoiNoise",
        [XYZ],
        [out("sdf", S)],
        &[
            p_num("AmplitudeScalar", 1.0),
            p_vec("Stride", 1.0, 1.0, 1.0),
            p_int("FNumber", 1),
            p_int("Seed", 0),
            p_int("FractalDepth", 1),
            p_num("Persistence", 0.35),
            p_bool("Manhattan", false),
        ],
        false
    ),
    desc!(
        "VoronoiNoiseCell",
        [XYZ],
        [out("sdf", S)],
        &[
            p_num("AmplitudeScalar", 1.0),
            p_int("CountX", 3),
            p_int("CountY", 3),
            p_int("CountZ", 3),
            p_int("FNumber", 1),
            p_int("Seed", 0),
            p_int("FractalDepth", 1),
            p_num("Persistence", 0.35),
            p_bool("Manhattan", false),
        ],
        false
    ),
    desc!(
        "PerlinNoise",
        [XYZ],
        [out("sdf", S)],
        &[
            p_num("AmplitudeScalar", 1.0),
            p_int("FractalDepth", 1),
            p_vec("Stride", 0.5, 0.5, 0.5),
            p_int("Seed", 0),
            p_num("Persistence", 0.35),
        ],
        false
    ),
    desc!(
        "PerlinNoiseCell",
        [XYZ],
        [out("sdf", S)],
        &[
            p_num("AmplitudeScalar", 1.0),
            p_int("FractalDepth", 1),
            p_int("CountX", 3),
            p_int("CountY", 3),
            p_int("CountZ", 3),
            p_int("Seed", 0),
            p_num("Persistence", 0.35),
        ],
        false
    ),
    desc!(
        "SmoothMinimum",
        [req("sdf_a", S), req("sdf_b", S)],
        [out("sdf_smoothed", S)],
        &[
            p_str("type", "root"),
            p_num("tolerance", 0.1),
            p_bool("maximum", false),
        ],
        false
    ),
];

/// The nine hidden ids filtered out of `all_possible_node_types`.
pub const HIDDEN_IDS: [&str; 9] = [
    "Texture2dScalar",
    "Texture2dVector",
    "Texture2dColor",
    "Texture3dScalar",
    "Texture3dVector",
    "Texture3dColor",
    "ScalarChannel",
    "VectorChannel",
    "ColorChannel",
];

/// The 64-bit FNV-1a hash of the name bytes: the key of the name table.
pub fn fnv1a(name: &str) -> u64 {
    let mut hash: u64 = 0xcbf2_9ce4_8422_2325;
    for byte in name.as_bytes() {
        hash ^= *byte as u64;
        hash = hash.wrapping_mul(0x0000_0100_0000_01b3);
    }
    hash
}

/// The fixed type UUID of every node description, as (name, hexadecimal text form).
const NODE_UUIDS: &[(&str, &str)] = &[
    ("CombineScalarsToColor", "f155982eb93d4f0487007c5dbc1ddd6b"),
    ("Texture2dVector", "76e7502e96784f08bf2ee5c23274e88d"),
    ("TorusSDF", "4ba8a6ccf794412187f2e11921816e89"),
    ("TransformCoords", "04fc79b22fd7417097cc37501d39ca43"),
    ("BoxSDF", "16d3926785b947608c33cf2f122c9d4f"),
    ("PlaneSDF", "600e930eb85246c88894657b6387a405"),
    ("SphereUVW", "7fd4aa62215b4ba08afb68356660d340"),
    ("SphereSDF", "de4724b9ba524603ad800e0dd75247f3"),
    ("TorusUVW", "a60105bef90045cfb3be1a5bb43bef90"),
    ("CylinderSDF", "94a2c2d063974f989ca1fa864212a2fa"),
    ("VoronoiNoise", "255188516c7a47bfaebaa007a870a12b"),
    ("CylinderUVW", "ea78db7b2b5a46408f0240f12d1eecb6"),
    ("MultiplyScalar", "2f462adb1cfe4ba79a68a2fad8fa31bc"),
    ("ConstantScalar", "02f5434d83604754988faad54494a478"),
    ("Texture2dScalar", "454bba62c30a42b98b56f5a15e90d771"),
    (
        "ControlPointMapScalarToColor",
        "810765dafc6141bba0d11f624b5dfbdf",
    ),
    ("MultiplyVector", "7024d72a0eb74d73bb579e09fff911b5"),
    ("ConstantVector", "1ba0604fda4445a5bd04b1a597977132"),
    ("SplitColorToScalars", "6e84450b07844efb80bd7e42b8761d80"),
    ("MultiplyColor", "f2744e95e7de4f24bbe138b922ba4013"),
    ("ConstantColor", "86b37f0318f5471e8628d24b3e720939"),
    ("FunctionVectorToScalar", "c7b453a944334bc8b5613ff64617b4ed"),
    ("FunctionScalarToScalar", "e535855f7e3a413c95fade92e6e407fa"),
    ("FunctionVectorToVector", "94e385d0dfae4a83bdb3b0f290b22db3"),
    ("FunctionVectorToColor", "10d347771a9a425da0b694ca8e498ddc"),
    ("FunctionBinaryScalar", "e63cfa52f6674a3797b6488741ae5fb6"),
    (
        "FunctionBinaryVectorScalar",
        "6e84c947ac7e4ab98cbfc1ba27097e5b",
    ),
    ("BinaryOperatorScalar", "f6f9458688d743b3b8f17e728e2c6765"),
    ("BinaryOperatorVector", "1ec5f399a94d4a45bea14283a902372d"),
    ("BinaryOperatorColor", "4f6901a1b21c43b4b775c02d24d8155c"),
    (
        "ControlPointMapScalarToScalar",
        "8dfd5ea1d58e4f44bfbec16125c366c2",
    ),
    ("FalloffMapping", "c0a62838b91b407098a022636a7d7898"),
    ("SplitVectorToScalars", "fa4c85ae275a43c09ffcb470248cbb08"),
    ("SineWaveVectorScalar", "c102954674504cc49ec1451f9278c9d5"),
    ("VoronoiNoiseCell", "5fb8a97f309648429d06b6c273cc2e81"),
    ("ReferencedGeometrySDF", "28ed2bdd81ce48238097331174fc9d9b"),
    ("CombineScalarsToVector", "1407be12fc794c6992f6d0271b2e63c3"),
    ("ReferencedCurveLength", "53f705e41c5d4ebab04c78052d2dc278"),
    ("ReferencedCurveUVW", "81e461130f934930b7741a067b99bb72"),
    ("ColorChannel", "f6671419bafa4093812d3011308f1b9c"),
    ("ReferencedSurfaceUVW", "866d2a3ab20b470cb46c8aa83e88574b"),
    (
        "ReferencedBoundedSurfaceUVW",
        "aa8fa866a04f414cb8e5544f1a2daffd",
    ),
    (
        "ReferencedAxialDistance",
        "1593a8da70ed4a1a9594ad0da2d98e69",
    ),
    ("Texture2dColor", "da0fe36e39a443dd82939768680a2236"),
    ("Texture3dScalar", "200bc9d4c80a4ecea2192caa665333e0"),
    ("Texture3dVector", "160bb7c12aaf4f31955b50e7c6a40cd6"),
    ("Texture3dColor", "d0f4be72c6a44179a40eb5e3aba97df6"),
    ("ScalarChannel", "00b326fad78a4ae599baf84d0b04ffdc"),
    ("VectorChannel", "40a1da6b76d44b66a279834421d65eb7"),
    ("ShellSDF", "3f35daaa561b4b278ed6dbfec6d5ceed"),
    ("PerlinNoise", "142e325a7b734c68a7910b928f8dda14"),
    ("PerlinNoiseCell", "e487183227d6479e8be371f0bae20ab6"),
    ("SmoothMinimum", "4dac96ec210940b7902981c7f68ecb82"),
];

/// Whether two strings are byte-wise equal (usable in constant evaluation).
const fn str_eq(a: &str, b: &str) -> bool {
    let (a, b) = (a.as_bytes(), b.as_bytes());
    if a.len() != b.len() {
        return false;
    }
    let mut i = 0;
    while i < a.len() {
        if a[i] != b[i] {
            return false;
        }
        i += 1;
    }
    true
}

/// The value of one hexadecimal digit.
const fn hex_digit(c: u8) -> u8 {
    match c {
        b'0'..=b'9' => c - b'0',
        b'a'..=b'f' => c - b'a' + 10,
        _ => panic!("not a lowercase hexadecimal digit"),
    }
}

/// The fixed type UUID of the named node description.
const fn uuid_of(name: &str) -> [u8; 16] {
    let mut row = 0;
    while row < NODE_UUIDS.len() {
        if str_eq(NODE_UUIDS[row].0, name) {
            let hex = NODE_UUIDS[row].1.as_bytes();
            let mut out = [0u8; 16];
            let mut i = 0;
            while i < 16 {
                out[i] = (hex_digit(hex[2 * i]) << 4) | hex_digit(hex[2 * i + 1]);
                i += 1;
            }
            return out;
        }
        row += 1;
    }
    panic!("every registered node type has a UUID")
}

/// The description text of the named node type (empty for all but three).
const fn description_of(name: &str) -> &'static str {
    if str_eq(name, "FalloffMapping") {
        "Maps a distance-like input to a density that peaks at zero (and below zero unless \
         hollow) and eases toward the base density farther out."
    } else if str_eq(name, "SineWaveVectorScalar") {
        "A wave that varies along one direction in space; use a function node for a wave of \
         a single scalar."
    } else if str_eq(name, "ShellSDF") {
        "A band of inner and outer thickness around an offset level of the input field: a shell \
         of constant thickness around an SDF, unless a thickness factor varies it."
    } else {
        ""
    }
}

/// The registry: name-keyed lookup by FNV-1a hash, exact and case-sensitive.
#[derive(Clone, Debug, Default)]
pub struct NodeRegistry {
    /// The descriptions in registration order.
    descriptions: Vec<NodeDescription>,
    /// The name map, keyed by FNV-1a hash.
    by_name: std::collections::HashMap<u64, &'static str>,
}

impl NodeRegistry {
    /// The default registry: the 53 registered descriptions.
    pub fn standard() -> Self {
        let descriptions: Vec<NodeDescription> = NODE_DESCRIPTIONS.to_vec();
        let mut by_name = std::collections::HashMap::with_capacity(descriptions.len());
        for d in &descriptions {
            by_name.insert(fnv1a(d.name), d.name);
        }
        Self {
            descriptions,
            by_name,
        }
    }

    /// All descriptions, in registration order.
    pub fn descriptions(&self) -> &[NodeDescription] {
        &self.descriptions
    }

    /// Looks a description up by name: FNV-1a hash of the name bytes, then an exact comparison
    /// (the match is exact and case-sensitive).
    pub fn get(&self, name: &str) -> Option<&NodeDescription> {
        let key = fnv1a(name);
        let stored = self.by_name.get(&key)?;
        self.descriptions.iter().find(|d| d.name == *stored)
    }

    /// The names offered for `GraphNodes.add` / `allPossibleNodeTypes`: the names in the
    /// order of the name table, minus the nine hidden ids (44 names).
    ///
    /// The name table is a chained hash map over one linked list: it starts with 8 buckets
    /// (bucket = FNV-1a hash AND (buckets − 1)) and a maximum load factor of 1. Before an
    /// insert that would raise the load above 1 it grows (×8 while below 512 buckets and
    /// enough, otherwise to the next power of two of the needed count) and relinks the list
    /// front to back: a node whose new bucket is empty stays in place, any other node moves
    /// to the front of its bucket's run. A new name goes to the front of its bucket's run,
    /// or to the end of the list when its bucket is empty. Listing walks the list.
    pub fn all_possible_node_types(&self) -> Vec<&'static str> {
        name_table_order(self.descriptions.iter().map(|d| d.name))
            .into_iter()
            .filter(|n| !HIDDEN_IDS.contains(n))
            .collect()
    }

    /// Whether a type name is a registered node type.
    pub fn is_registered(&self, name: &str) -> bool {
        self.get(name).is_some()
    }
}

/// The list order of the name table after inserting `names` in order (see
/// [`NodeRegistry::all_possible_node_types`]).
fn name_table_order(names: impl IntoIterator<Item = &'static str>) -> Vec<&'static str> {
    let mut list: Vec<&'static str> = Vec::new();
    // Per bucket: the name at the front (lowest list position) of its run, if any.
    let mut lowest: Vec<Option<&'static str>> = vec![None; 8];
    let position = |list: &[&'static str], name: &'static str| {
        list.iter().position(|n| *n == name).expect("listed name")
    };
    for name in names {
        let buckets = lowest.len();
        if (list.len() + 1) as f32 / buckets as f32 > 1.0 {
            let wanted = (list.len() + 1).max(8);
            let grown = if buckets < 512 && buckets * 8 >= wanted {
                buckets * 8
            } else {
                wanted.next_power_of_two()
            };
            lowest = vec![None; grown];
            for moving in list.clone() {
                let b = (fnv1a(moving) & (grown as u64 - 1)) as usize;
                match lowest[b] {
                    None => lowest[b] = Some(moving),
                    Some(front) => {
                        let from = position(&list, moving);
                        list.remove(from);
                        let to = position(&list, front);
                        list.insert(to, moving);
                        lowest[b] = Some(moving);
                    }
                }
            }
        }
        let b = (fnv1a(name) & (lowest.len() as u64 - 1)) as usize;
        match lowest[b] {
            None => list.push(name),
            Some(front) => {
                let to = position(&list, front);
                list.insert(to, name);
            }
        }
        lowest[b] = Some(name);
    }
    list
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn registry_has_53_descriptions() {
        let r = NodeRegistry::standard();
        assert_eq!(r.descriptions().len(), 53);
    }

    #[test]
    fn all_possible_node_types_has_44_visible_names() {
        let r = NodeRegistry::standard();
        let names = r.all_possible_node_types();
        assert_eq!(names.len(), 44);
        for hidden in HIDDEN_IDS {
            assert!(!names.contains(&hidden), "{hidden} must be filtered out");
        }
    }

    #[test]
    fn node_types_carry_their_fixed_uuids() {
        let r = NodeRegistry::standard();
        assert_eq!(
            r.get("SphereSDF").unwrap().uuid,
            [
                0xde, 0x47, 0x24, 0xb9, 0xba, 0x52, 0x46, 0x03, 0xad, 0x80, 0x0e, 0x0d, 0xd7, 0x52,
                0x47, 0xf3
            ]
        );
        assert_eq!(
            r.get("ScalarChannel").unwrap().uuid[..4],
            [0x00, 0xb3, 0x26, 0xfa]
        );
        let mut seen: Vec<[u8; 16]> = r.descriptions().iter().map(|d| d.uuid).collect();
        seen.sort_unstable();
        seen.dedup();
        assert_eq!(seen.len(), 53);
    }

    #[test]
    fn only_three_node_types_have_a_description() {
        let r = NodeRegistry::standard();
        let described: Vec<&str> = r
            .descriptions()
            .iter()
            .filter(|d| !d.description.is_empty())
            .map(|d| d.name)
            .collect();
        assert_eq!(
            described,
            ["FalloffMapping", "SineWaveVectorScalar", "ShellSDF"]
        );
    }

    #[test]
    fn lookup_is_exact_and_case_sensitive() {
        let r = NodeRegistry::standard();
        assert!(r.is_registered("SphereSDF"));
        assert!(!r.is_registered("spheresdf"));
        assert!(!r.is_registered("SphereSDF "));
        // The hidden ids are in the registry and accepted by add().
        assert!(r.is_registered("ScalarChannel"));
        // The 21 header ids absent from the registry are refused.
        assert!(!r.is_registered("ReferencedCurveCoords"));
        assert!(!r.is_registered("GradientVector"));
        assert!(!r.is_registered("InvertDensity"));
        assert!(!r.is_registered("ExternalColor"));
    }

    #[test]
    fn fnv1a_matches_known_vectors() {
        // FNV-1a 64 of "" and "a" are the standard test vectors.
        assert_eq!(fnv1a(""), 0xcbf2_9ce4_8422_2325);
        assert_eq!(fnv1a("a"), 0xaf63_dc4c_8601_ec8c);
        assert_eq!(fnv1a("SphereSDF"), fnv1a("SphereSDF"));
    }

    #[test]
    fn sdf_primitives_have_position_input_and_sdf_output() {
        let r = NodeRegistry::standard();
        for name in ["SphereSDF", "BoxSDF", "CylinderSDF", "TorusSDF", "PlaneSDF"] {
            let d = r.get(name).unwrap();
            assert_eq!(d.inputs.len(), 1);
            assert_eq!(d.inputs[0].name, "xyz");
            assert_eq!(d.inputs[0].kind, PinKind::Position);
            assert_eq!(d.outputs[0].name, "sdf");
            assert_eq!(d.outputs[0].value_type, PinValueType::Scalar);
        }
    }

    #[test]
    fn value_only_nodes_have_no_position_pin() {
        let r = NodeRegistry::standard();
        // ShellSDF, SmoothMinimum, the operators, scalar functions, constants, Combine,
        // control-point maps, FalloffMapping take no position pin.
        for name in [
            "ShellSDF",
            "SmoothMinimum",
            "BinaryOperatorScalar",
            "MultiplyScalar",
            "ConstantScalar",
            "CombineScalarsToVector",
            "ControlPointMapScalarToScalar",
            "FalloffMapping",
        ] {
            let d = r.get(name).unwrap();
            assert!(
                !d.inputs.iter().any(|p| p.kind == PinKind::Position),
                "{name} must not have a position pin"
            );
        }
    }

    #[test]
    fn channel_nodes_have_one_channel_value_pin() {
        let r = NodeRegistry::standard();
        for name in ["ScalarChannel", "VectorChannel", "ColorChannel"] {
            let d = r.get(name).unwrap();
            assert_eq!(d.inputs.len(), 1);
            assert_eq!(d.inputs[0].name, "channel_value");
            assert!(d.outputs.is_empty());
            assert!(d.hidden);
        }
    }

    #[test]
    fn registration_order_and_name_table_order() {
        let r = NodeRegistry::standard();
        assert_eq!(r.descriptions()[0].name, "BoxSDF");
        assert_eq!(r.descriptions()[52].name, "SmoothMinimum");
        let names = r.all_possible_node_types();
        let expected = [
            "CombineScalarsToColor",
            "TorusSDF",
            "TransformCoords",
            "BoxSDF",
            "PlaneSDF",
            "SphereUVW",
            "SphereSDF",
            "TorusUVW",
            "CylinderSDF",
            "VoronoiNoise",
            "CylinderUVW",
            "MultiplyScalar",
            "ConstantScalar",
            "ControlPointMapScalarToColor",
            "MultiplyVector",
            "ConstantVector",
            "SplitColorToScalars",
            "MultiplyColor",
            "ConstantColor",
            "FunctionVectorToScalar",
            "FunctionScalarToScalar",
            "FunctionVectorToVector",
            "FunctionVectorToColor",
            "FunctionBinaryScalar",
            "FunctionBinaryVectorScalar",
            "BinaryOperatorScalar",
            "BinaryOperatorVector",
            "BinaryOperatorColor",
            "ControlPointMapScalarToScalar",
            "FalloffMapping",
            "SplitVectorToScalars",
            "SineWaveVectorScalar",
            "VoronoiNoiseCell",
            "ReferencedGeometrySDF",
            "CombineScalarsToVector",
            "ReferencedCurveLength",
            "ReferencedCurveUVW",
            "ReferencedSurfaceUVW",
            "ReferencedBoundedSurfaceUVW",
            "ReferencedAxialDistance",
            "ShellSDF",
            "PerlinNoise",
            "PerlinNoiseCell",
            "SmoothMinimum",
        ];
        assert_eq!(names, expected);
        // The full table, hidden names included, starts with the same relinked run.
        let all = name_table_order(r.descriptions().iter().map(|d| d.name));
        assert_eq!(all.len(), 53);
        assert_eq!(
            all[..3],
            ["CombineScalarsToColor", "Texture2dVector", "TorusSDF"]
        );
    }

    fn tuples(pins: &[PinDecl]) -> Vec<(&'static str, PinValueType, PinKind)> {
        pins.iter()
            .map(|p| (p.name, p.value_type, p.kind))
            .collect()
    }

    #[test]
    fn pin_tuples_and_defaults() {
        use PinKind::{Optional, Output, Position, Required};
        use PinValueType::{Color, Scalar, Vector};
        let r = NodeRegistry::standard();
        let d = |n| r.get(n).unwrap();
        assert_eq!(
            tuples(d("MultiplyVector").inputs),
            [("a", Vector, Required), ("b", Scalar, Required)]
        );
        assert_eq!(
            tuples(d("MultiplyColor").inputs),
            [("a", Color, Required), ("b", Scalar, Required)]
        );
        assert_eq!(
            tuples(d("SplitVectorToScalars").inputs),
            [("xyz", Vector, Position)]
        );
        assert_eq!(
            tuples(d("SmoothMinimum").inputs),
            [("sdf_a", Scalar, Required), ("sdf_b", Scalar, Required)]
        );
        assert_eq!(
            tuples(d("SmoothMinimum").outputs),
            [("sdf_smoothed", Scalar, Output)]
        );
        assert!(
            d("BinaryOperatorColor")
                .inputs
                .iter()
                .all(|p| p.kind == Required)
        );
        assert!(
            d("BinaryOperatorVector")
                .inputs
                .iter()
                .all(|p| p.kind == Required)
        );
        for combine in ["CombineScalarsToVector", "CombineScalarsToColor"] {
            assert!(
                d(combine)
                    .inputs
                    .iter()
                    .all(|p| p.kind == Optional && p.default == 0.0)
            );
        }
        let shell = d("ShellSDF").inputs;
        assert_eq!(shell[0].kind, Required);
        assert_eq!((shell[1].name, shell[1].default), ("offset_factor", 1.0));
        assert_eq!((shell[2].name, shell[2].default), ("thickness_factor", 1.0));
        assert_eq!(
            tuples(d("ControlPointMapScalarToColor").outputs),
            [("out", Color, Output)]
        );
    }

    #[test]
    fn property_declarations_in_order_with_defaults() {
        let r = NodeRegistry::standard();
        let kinds = |n: &str| -> Vec<PropertyKind> {
            r.get(n)
                .unwrap()
                .properties
                .iter()
                .map(|p| p.kind)
                .collect()
        };
        let names = |n: &str| -> Vec<&'static str> {
            r.get(n)
                .unwrap()
                .properties
                .iter()
                .map(|p| p.name)
                .collect()
        };
        assert_eq!(
            kinds("SmoothMinimum"),
            [
                PropertyKind::String,
                PropertyKind::Scalar,
                PropertyKind::Bool
            ]
        );
        let voronoi_cell = names("VoronoiNoiseCell");
        assert_eq!(voronoi_cell.len(), 9);
        assert_eq!(voronoi_cell[4], "FNumber");
        assert_eq!(voronoi_cell[8], "Manhattan");
        assert_eq!(
            names("PerlinNoise"),
            [
                "AmplitudeScalar",
                "FractalDepth",
                "Stride",
                "Seed",
                "Persistence"
            ]
        );
        assert_eq!(kinds("PerlinNoise")[2], PropertyKind::Vector);
        assert_eq!(names("FunctionVectorToColor"), ["r", "g", "b", "a"]);
        assert_eq!(names("FunctionBinaryVectorScalar"), ["x", "y", "z"]);
        assert_eq!(kinds("Texture3dColor")[0], PropertyKind::Reference);
        let default = |n: &str, p: &str| {
            r.get(n)
                .unwrap()
                .properties
                .iter()
                .find(|d| d.name == p)
                .unwrap()
                .default_value()
        };
        assert_eq!(
            default("SmoothMinimum", "type"),
            NodePropertyValue::Str("root".into())
        );
        assert_eq!(
            default("SmoothMinimum", "tolerance"),
            NodePropertyValue::Scalar(0.1)
        );
        assert_eq!(
            default("FalloffMapping", "shape"),
            NodePropertyValue::Str("quadric".into())
        );
        assert_eq!(
            default("PerlinNoise", "Stride"),
            NodePropertyValue::Vector(Vector3D::new(0.5, 0.5, 0.5))
        );
        assert_eq!(
            default("TransformCoords", "inverse"),
            NodePropertyValue::Bool(true)
        );
        assert_eq!(
            default("ReferencedAxialDistance", "thin band"),
            NodePropertyValue::Scalar(1e10)
        );
        assert_eq!(
            default("BinaryOperatorScalar", "op"),
            NodePropertyValue::Str("add".into())
        );
        assert!(r.get("ScalarChannel").unwrap().properties.is_empty());
    }
}
