//! The `avksdk` node-description registry (the AVK core graph library, `AVKCoreGraph`).
//!
//! The registry holds **53** node descriptions. Each description carries a name, a UUID, a
//! list of input pins, a list of output pins and a list of property declarations. Lookup by
//! name (`avksdk::get_node_descriptions`, name lookup `get_node_description_by_name`) hashes the name bytes with
//! FNV-1a, so the match is exact and case-sensitive.
//!
//! `Graph::all_possible_node_types` copies the registry names out **unless** they are in a
//! fixed exclusion set initialised at load time: the nine hidden ids
//! `Texture2dScalar`, `Texture2dVector`, `Texture2dColor`, `Texture3dScalar`, `Texture3dVector`,
//! `Texture3dColor`, `ScalarChannel`, `VectorChannel`, `ColorChannel`. Removing them leaves
//! **44** names. The registry **order** of `allPossibleNodeTypes` is the iteration order of
//! the registry's name-keyed hash map, which depends on the hash of each name, the bucket
//! count and the load-time registration order (UNCERTAIN-54, narrowed to the order); this
//! crate keeps registration order and pins the divergence.
//!
//! Pin records hold a value type and an input kind: value type 1 is scalar, 3 is vector (three
//! doubles) and 4 is colour (RGBA); the input kind is 0 for a required input, 1 for an
//! optional input and 2 for the optional position input. Output pins carry kind 3, which the
//! API never reads.

use crate::types::{PinKind, PinValueType};

/// One input or output pin of a node description.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PinDecl {
    /// The pin name (identifies the pin's role; settled from the registry).
    pub name: &'static str,
    /// The pin's value type.
    pub value_type: PinValueType,
    /// The pin's input kind (output pins carry [`PinKind::Output`], kind 3).
    pub kind: PinKind,
}

/// A property declaration of a node description.
///
/// The property name is the internal (non-localised) name from the registry table. The value
/// type and per-property ranges are only recorded where the feature map says so; the rest is
/// UNCERTAIN-55.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PropertyDecl {
    /// The internal property name.
    pub name: &'static str,
    /// The declared kind of the property, where settled.
    pub kind: PropertyKind,
}

/// The settled property kinds.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PropertyKind {
    /// A boolean property.
    Bool,
    /// An integer property (per-property valid ranges are UNCERTAIN-55).
    Int,
    /// A double property.
    Scalar,
    /// A string property (for example an `avk::Formula` expression).
    String,
    /// A vector property.
    Vector,
    /// A matrix property.
    Matrix,
    /// A colour property.
    Color,
    /// A transform-reference property (an occurrence reference).
    TransformRef,
    /// A geometry property (the shared-slot property).
    Geometry,
    /// A control-point-map property.
    ControlPointMap,
}

/// A node description: the registry record of one node type.
#[derive(Clone, Debug, PartialEq)]
pub struct NodeDescription {
    /// The registry name (exact, case-sensitive).
    pub name: &'static str,
    /// The description UUID. The exact UUID values live in the binary and are not reproduced
    /// by the feature map; this crate derives deterministic stand-ins and pins them
    /// (UNCERTAIN-54).
    pub uuid: [u8; 16],
    /// The input pins, in registry order.
    pub inputs: &'static [PinDecl],
    /// The output pins, in registry order.
    pub outputs: &'static [PinDecl],
    /// The property declarations, in registry order.
    pub properties: &'static [PropertyDecl],
    /// Whether the name is one of the nine hidden ids filtered out of
    /// `all_possible_node_types`.
    pub hidden: bool,
}

/// The position input pin (`xyz`, vector, kind 2), shared by every node that takes a position.
const XYZ: PinDecl = PinDecl {
    name: "xyz",
    value_type: PinValueType::Vector,
    kind: PinKind::Position,
};

/// A scalar output pin named `sdf`.
const SDF_OUT: PinDecl = PinDecl {
    name: "sdf",
    value_type: PinValueType::Scalar,
    kind: PinKind::Output,
};

/// A vector output pin named `xyz`.
const XYZ_OUT: PinDecl = PinDecl {
    name: "xyz",
    value_type: PinValueType::Vector,
    kind: PinKind::Output,
};

/// A colour output pin named `color`/`rgba`.
const COLOR_OUT: PinDecl = PinDecl {
    name: "color",
    value_type: PinValueType::Color,
    kind: PinKind::Output,
};

/// The required scalar input named `sdf` (the `ShellSDF` boundary input).
const SDF_IN_REQ: PinDecl = PinDecl {
    name: "sdf",
    value_type: PinValueType::Scalar,
    kind: PinKind::Required,
};

/// An optional scalar input.
const fn opt_scalar(name: &'static str) -> PinDecl {
    PinDecl {
        name,
        value_type: PinValueType::Scalar,
        kind: PinKind::Optional,
    }
}

/// A required scalar input.
const fn req_scalar(name: &'static str) -> PinDecl {
    PinDecl {
        name,
        value_type: PinValueType::Scalar,
        kind: PinKind::Required,
    }
}

/// A required vector input.
const fn req_vector(name: &'static str) -> PinDecl {
    PinDecl {
        name,
        value_type: PinValueType::Vector,
        kind: PinKind::Required,
    }
}

/// An optional vector input.
const fn opt_vector(name: &'static str) -> PinDecl {
    PinDecl {
        name,
        value_type: PinValueType::Vector,
        kind: PinKind::Optional,
    }
}

/// An optional colour input.
const fn opt_color(name: &'static str) -> PinDecl {
    PinDecl {
        name,
        value_type: PinValueType::Color,
        kind: PinKind::Optional,
    }
}

/// A required colour input.
const fn req_color(name: &'static str) -> PinDecl {
    PinDecl {
        name,
        value_type: PinValueType::Color,
        kind: PinKind::Required,
    }
}

/// A scalar output pin named `value` (the constant nodes).
const VALUE_OUT: PinDecl = PinDecl {
    name: "value",
    value_type: PinValueType::Scalar,
    kind: PinKind::Output,
};

/// A vector output pin named `value` (the constant nodes).
const VALUE_OUT_VEC: PinDecl = PinDecl {
    name: "value",
    value_type: PinValueType::Vector,
    kind: PinKind::Output,
};

/// A colour output pin named `value` (the constant nodes).
const VALUE_OUT_COL: PinDecl = PinDecl {
    name: "value",
    value_type: PinValueType::Color,
    kind: PinKind::Output,
};

macro_rules! prop {
    ($name:literal, $kind:ident) => {
        PropertyDecl {
            name: $name,
            kind: PropertyKind::$kind,
        }
    };
}

/// The 53 registered node descriptions, in registration order.
///
/// The table transcribes the registry table of feature map §10.3: registered names with their
/// pins (inputs → outputs) and property names as declared. The split of non-`xyz` pins into
/// inputs and outputs follows the order of the initialiser code; for pins whose value type the
/// text does not say, the type is inferred from the node name suffix and pinned (UNCERTAIN-55).
pub const NODE_DESCRIPTIONS: &[NodeDescription] = &[
    // --- SDF primitives ---------------------------------------------------------
    NodeDescription {
        name: "SphereSDF",
        uuid: uuid_of("SphereSDF"),
        inputs: &[XYZ],
        outputs: &[SDF_OUT],
        properties: &[prop!("radius", Scalar), prop!("center", Vector)],
        hidden: false,
    },
    NodeDescription {
        name: "BoxSDF",
        uuid: uuid_of("BoxSDF"),
        inputs: &[XYZ],
        outputs: &[SDF_OUT],
        properties: &[
            prop!("radius", Scalar),
            prop!("center", Vector),
            prop!("dimensions", Vector),
            prop!("wireframe", Bool),
            prop!("edge thickness", Scalar),
        ],
        hidden: false,
    },
    NodeDescription {
        name: "CylinderSDF",
        uuid: uuid_of("CylinderSDF"),
        inputs: &[XYZ],
        outputs: &[SDF_OUT],
        properties: &[
            prop!("start point", Vector),
            prop!("end point", Vector),
            prop!("start radius", Scalar),
            prop!("end radius", Scalar),
            prop!("cap style", Int),
        ],
        hidden: false,
    },
    NodeDescription {
        name: "TorusSDF",
        uuid: uuid_of("TorusSDF"),
        inputs: &[XYZ],
        outputs: &[SDF_OUT],
        properties: &[
            prop!("center", Vector),
            prop!("ring radius", Scalar),
            prop!("tube radius", Scalar),
        ],
        hidden: false,
    },
    NodeDescription {
        name: "PlaneSDF",
        uuid: uuid_of("PlaneSDF"),
        inputs: &[XYZ],
        outputs: &[SDF_OUT],
        properties: &[prop!("origin", Vector), prop!("normal", Vector)],
        hidden: false,
    },
    NodeDescription {
        name: "ShellSDF",
        uuid: uuid_of("ShellSDF"),
        inputs: &[
            SDF_IN_REQ,
            opt_scalar("offset_factor"),
            opt_scalar("thickness_factor"),
        ],
        outputs: &[SDF_OUT],
        properties: &[
            prop!("offset", Scalar),
            prop!("inner thickness", Scalar),
            prop!("outer thickness", Scalar),
        ],
        hidden: false,
    },
    NodeDescription {
        name: "SmoothMinimum",
        uuid: uuid_of("SmoothMinimum"),
        inputs: &[req_scalar("sdf_a"), req_scalar("sdf_b")],
        outputs: &[PinDecl {
            name: "sdf_smoothed",
            value_type: PinValueType::Scalar,
            kind: PinKind::Output,
        }],
        properties: &[
            prop!("type", Int),
            prop!("tolerance", Scalar),
            prop!("maximum", Scalar),
        ],
        hidden: false,
    },
    // --- Noise -------------------------------------------------------------------
    NodeDescription {
        name: "PerlinNoise",
        uuid: uuid_of("PerlinNoise"),
        inputs: &[XYZ],
        outputs: &[SDF_OUT],
        properties: &[
            prop!("AmplitudeScalar", Scalar),
            prop!("Stride", Scalar),
            prop!("Seed", Int),
            prop!("FractalDepth", Int),
            prop!("Persistence", Scalar),
        ],
        hidden: false,
    },
    NodeDescription {
        name: "PerlinNoiseCell",
        uuid: uuid_of("PerlinNoiseCell"),
        inputs: &[XYZ],
        outputs: &[SDF_OUT],
        properties: &[
            prop!("AmplitudeScalar", Scalar),
            prop!("Seed", Int),
            prop!("FractalDepth", Int),
            prop!("Persistence", Scalar),
            prop!("CountX", Int),
            prop!("CountY", Int),
            prop!("CountZ", Int),
        ],
        hidden: false,
    },
    NodeDescription {
        name: "VoronoiNoise",
        uuid: uuid_of("VoronoiNoise"),
        inputs: &[XYZ],
        outputs: &[SDF_OUT],
        properties: &[
            prop!("AmplitudeScalar", Scalar),
            prop!("Stride", Scalar),
            prop!("FNumber", Int),
            prop!("Seed", Int),
            prop!("FractalDepth", Int),
            prop!("Persistence", Scalar),
            prop!("Manhattan", Bool),
        ],
        hidden: false,
    },
    NodeDescription {
        name: "VoronoiNoiseCell",
        uuid: uuid_of("VoronoiNoiseCell"),
        inputs: &[XYZ],
        outputs: &[SDF_OUT],
        properties: &[
            prop!("AmplitudeScalar", Scalar),
            prop!("Seed", Int),
            prop!("FractalDepth", Int),
            prop!("Persistence", Scalar),
            prop!("CountX", Int),
            prop!("CountY", Int),
            prop!("CountZ", Int),
        ],
        hidden: false,
    },
    // --- Coordinate mappers -------------------------------------------------------
    NodeDescription {
        name: "SphereUVW",
        uuid: uuid_of("SphereUVW"),
        inputs: &[XYZ],
        outputs: &[XYZ_OUT],
        properties: &[
            prop!("radius", Scalar),
            prop!("center", Vector),
            prop!("inverse", Bool),
        ],
        hidden: false,
    },
    NodeDescription {
        name: "TorusUVW",
        uuid: uuid_of("TorusUVW"),
        inputs: &[XYZ],
        outputs: &[XYZ_OUT],
        properties: &[
            prop!("center", Vector),
            prop!("ring radius", Scalar),
            prop!("tube radius", Scalar),
        ],
        hidden: false,
    },
    NodeDescription {
        name: "CylinderUVW",
        uuid: uuid_of("CylinderUVW"),
        inputs: &[XYZ],
        outputs: &[XYZ_OUT],
        properties: &[
            prop!("start point", Vector),
            prop!("end point", Vector),
            prop!("start radius", Scalar),
            prop!("end radius", Scalar),
        ],
        hidden: false,
    },
    NodeDescription {
        name: "TransformCoords",
        uuid: uuid_of("TransformCoords"),
        inputs: &[XYZ],
        outputs: &[XYZ_OUT],
        properties: &[
            prop!("translation", Vector),
            prop!("rotation", Vector),
            prop!("scaling", Vector),
            prop!("inverse", Bool),
        ],
        hidden: false,
    },
    // --- Functions -----------------------------------------------------------------
    NodeDescription {
        name: "FunctionScalarToScalar",
        uuid: uuid_of("FunctionScalarToScalar"),
        inputs: &[req_scalar("x")],
        outputs: &[PinDecl {
            name: "f(x)",
            value_type: PinValueType::Scalar,
            kind: PinKind::Output,
        }],
        properties: &[prop!("function", String)],
        hidden: false,
    },
    NodeDescription {
        name: "FunctionBinaryScalar",
        uuid: uuid_of("FunctionBinaryScalar"),
        inputs: &[req_scalar("x"), req_scalar("y")],
        outputs: &[PinDecl {
            name: "f(x, y)",
            value_type: PinValueType::Scalar,
            kind: PinKind::Output,
        }],
        properties: &[prop!("function", String)],
        hidden: false,
    },
    NodeDescription {
        name: "FunctionVectorToScalar",
        uuid: uuid_of("FunctionVectorToScalar"),
        inputs: &[XYZ],
        outputs: &[PinDecl {
            name: "f(xyz)",
            value_type: PinValueType::Scalar,
            kind: PinKind::Output,
        }],
        properties: &[prop!("function", String)],
        hidden: false,
    },
    NodeDescription {
        name: "FunctionVectorToVector",
        uuid: uuid_of("FunctionVectorToVector"),
        inputs: &[XYZ],
        outputs: &[XYZ_OUT],
        properties: &[
            prop!("x function", String),
            prop!("y function", String),
            prop!("z function", String),
        ],
        hidden: false,
    },
    NodeDescription {
        name: "FunctionVectorToColor",
        uuid: uuid_of("FunctionVectorToColor"),
        inputs: &[XYZ],
        outputs: &[PinDecl {
            name: "rgba",
            value_type: PinValueType::Color,
            kind: PinKind::Output,
        }],
        properties: &[
            prop!("r function", String),
            prop!("g function", String),
            prop!("b function", String),
            prop!("a function", String),
        ],
        hidden: false,
    },
    NodeDescription {
        name: "FunctionBinaryVectorScalar",
        uuid: uuid_of("FunctionBinaryVectorScalar"),
        inputs: &[XYZ, req_scalar("t")],
        outputs: &[PinDecl {
            name: "f(xyz, t)",
            value_type: PinValueType::Vector,
            kind: PinKind::Output,
        }],
        properties: &[
            prop!("x function", String),
            prop!("y function", String),
            prop!("z function", String),
        ],
        hidden: false,
    },
    // --- Operators -------------------------------------------------------------------
    NodeDescription {
        name: "BinaryOperatorScalar",
        uuid: uuid_of("BinaryOperatorScalar"),
        inputs: &[req_scalar("a"), req_scalar("b")],
        outputs: &[PinDecl {
            name: "Op(a, b)",
            value_type: PinValueType::Scalar,
            kind: PinKind::Output,
        }],
        properties: &[
            prop!("op", String),
            prop!("strengthA", Scalar),
            prop!("strengthB", Scalar),
        ],
        hidden: false,
    },
    NodeDescription {
        name: "BinaryOperatorVector",
        uuid: uuid_of("BinaryOperatorVector"),
        inputs: &[opt_vector("a"), opt_vector("b")],
        outputs: &[PinDecl {
            name: "Op(a, b)",
            value_type: PinValueType::Vector,
            kind: PinKind::Output,
        }],
        properties: &[
            prop!("op", String),
            prop!("strengthA", Scalar),
            prop!("strengthB", Scalar),
        ],
        hidden: false,
    },
    NodeDescription {
        name: "BinaryOperatorColor",
        uuid: uuid_of("BinaryOperatorColor"),
        inputs: &[opt_color("a"), opt_color("b")],
        outputs: &[PinDecl {
            name: "Op(a, b)",
            value_type: PinValueType::Color,
            kind: PinKind::Output,
        }],
        properties: &[
            prop!("op", String),
            prop!("strengthA", Scalar),
            prop!("strengthB", Scalar),
        ],
        hidden: false,
    },
    NodeDescription {
        name: "MultiplyScalar",
        uuid: uuid_of("MultiplyScalar"),
        inputs: &[req_scalar("a"), req_scalar("b")],
        outputs: &[PinDecl {
            name: "a * b",
            value_type: PinValueType::Scalar,
            kind: PinKind::Output,
        }],
        properties: &[],
        hidden: false,
    },
    NodeDescription {
        name: "MultiplyVector",
        uuid: uuid_of("MultiplyVector"),
        inputs: &[opt_vector("a"), opt_vector("b")],
        outputs: &[PinDecl {
            name: "a * b",
            value_type: PinValueType::Vector,
            kind: PinKind::Output,
        }],
        properties: &[],
        hidden: false,
    },
    NodeDescription {
        name: "MultiplyColor",
        uuid: uuid_of("MultiplyColor"),
        inputs: &[opt_color("a"), opt_color("b")],
        outputs: &[PinDecl {
            name: "a * b",
            value_type: PinValueType::Color,
            kind: PinKind::Output,
        }],
        properties: &[],
        hidden: false,
    },
    // --- Constants --------------------------------------------------------------------
    NodeDescription {
        name: "ConstantScalar",
        uuid: uuid_of("ConstantScalar"),
        inputs: &[],
        outputs: &[VALUE_OUT],
        properties: &[prop!("value", Scalar)],
        hidden: false,
    },
    NodeDescription {
        name: "ConstantVector",
        uuid: uuid_of("ConstantVector"),
        inputs: &[],
        outputs: &[VALUE_OUT_VEC],
        properties: &[prop!("value", Vector)],
        hidden: false,
    },
    NodeDescription {
        name: "ConstantColor",
        uuid: uuid_of("ConstantColor"),
        inputs: &[],
        outputs: &[VALUE_OUT_COL],
        properties: &[prop!("value", Color)],
        hidden: false,
    },
    // --- Combine / Split ----------------------------------------------------------------
    NodeDescription {
        name: "CombineScalarsToVector",
        uuid: uuid_of("CombineScalarsToVector"),
        inputs: &[req_scalar("x"), req_scalar("y"), req_scalar("z")],
        outputs: &[PinDecl {
            name: "uvw",
            value_type: PinValueType::Vector,
            kind: PinKind::Output,
        }],
        properties: &[],
        hidden: false,
    },
    NodeDescription {
        name: "CombineScalarsToColor",
        uuid: uuid_of("CombineScalarsToColor"),
        inputs: &[
            req_scalar("r"),
            req_scalar("g"),
            req_scalar("b"),
            req_scalar("a"),
        ],
        outputs: &[COLOR_OUT],
        properties: &[],
        hidden: false,
    },
    NodeDescription {
        name: "SplitVectorToScalars",
        uuid: uuid_of("SplitVectorToScalars"),
        inputs: &[req_vector("xyz")],
        outputs: &[
            PinDecl {
                name: "x",
                value_type: PinValueType::Scalar,
                kind: PinKind::Output,
            },
            PinDecl {
                name: "y",
                value_type: PinValueType::Scalar,
                kind: PinKind::Output,
            },
            PinDecl {
                name: "z",
                value_type: PinValueType::Scalar,
                kind: PinKind::Output,
            },
        ],
        properties: &[],
        hidden: false,
    },
    NodeDescription {
        name: "SplitColorToScalars",
        uuid: uuid_of("SplitColorToScalars"),
        inputs: &[req_color("color")],
        outputs: &[
            PinDecl {
                name: "r",
                value_type: PinValueType::Scalar,
                kind: PinKind::Output,
            },
            PinDecl {
                name: "g",
                value_type: PinValueType::Scalar,
                kind: PinKind::Output,
            },
            PinDecl {
                name: "b",
                value_type: PinValueType::Scalar,
                kind: PinKind::Output,
            },
            PinDecl {
                name: "a",
                value_type: PinValueType::Scalar,
                kind: PinKind::Output,
            },
        ],
        properties: &[],
        hidden: false,
    },
    // --- Mapping ------------------------------------------------------------------------
    NodeDescription {
        name: "ControlPointMapScalarToScalar",
        uuid: uuid_of("ControlPointMapScalarToScalar"),
        inputs: &[req_scalar("in")],
        outputs: &[PinDecl {
            name: "out",
            value_type: PinValueType::Scalar,
            kind: PinKind::Output,
        }],
        properties: &[prop!("control point map", ControlPointMap)],
        hidden: false,
    },
    NodeDescription {
        name: "ControlPointMapScalarToColor",
        uuid: uuid_of("ControlPointMapScalarToColor"),
        inputs: &[req_scalar("in")],
        outputs: &[COLOR_OUT],
        properties: &[prop!("control point map", ControlPointMap)],
        hidden: false,
    },
    NodeDescription {
        name: "FalloffMapping",
        uuid: uuid_of("FalloffMapping"),
        inputs: &[req_scalar("in")],
        outputs: &[PinDecl {
            name: "out",
            value_type: PinValueType::Scalar,
            kind: PinKind::Output,
        }],
        properties: &[
            prop!("range", Scalar),
            prop!("offset", Scalar),
            prop!("peak density", Scalar),
            prop!("base density", Scalar),
            prop!("hollow", Bool),
            prop!("shape", String),
        ],
        hidden: false,
    },
    NodeDescription {
        name: "SineWaveVectorScalar",
        uuid: uuid_of("SineWaveVectorScalar"),
        inputs: &[XYZ],
        outputs: &[PinDecl {
            name: "out",
            value_type: PinValueType::Scalar,
            kind: PinKind::Output,
        }],
        properties: &[
            prop!("direction", Vector),
            prop!("amplitude", Scalar),
            prop!("wavelength", Scalar),
            prop!("shift", Scalar),
            prop!("cosine", Bool),
        ],
        hidden: false,
    },
    // --- Referenced geometry ---------------------------------------------------------------
    NodeDescription {
        name: "ReferencedGeometrySDF",
        uuid: uuid_of("ReferencedGeometrySDF"),
        inputs: &[XYZ],
        outputs: &[SDF_OUT],
        properties: &[
            prop!("source tfm ref", TransformRef),
            prop!("target tfm ref", TransformRef),
            prop!("geometry", Geometry),
            prop!("distance type", Int),
            prop!("thin band limit", Scalar),
        ],
        hidden: false,
    },
    NodeDescription {
        name: "ReferencedCurveLength",
        uuid: uuid_of("ReferencedCurveLength"),
        inputs: &[XYZ],
        outputs: &[PinDecl {
            name: "len",
            value_type: PinValueType::Scalar,
            kind: PinKind::Output,
        }],
        properties: &[
            prop!("source tfm ref", TransformRef),
            prop!("target tfm ref", TransformRef),
            prop!("curve", Geometry),
            prop!("normalize", Bool),
            prop!("use param", Bool),
        ],
        hidden: false,
    },
    NodeDescription {
        name: "ReferencedCurveUVW",
        uuid: uuid_of("ReferencedCurveUVW"),
        inputs: &[XYZ],
        outputs: &[PinDecl {
            name: "uvw",
            value_type: PinValueType::Vector,
            kind: PinKind::Output,
        }],
        properties: &[
            prop!("source tfm ref", TransformRef),
            prop!("target tfm ref", TransformRef),
            prop!("curve", Geometry),
            prop!("normalize length", Bool),
        ],
        hidden: false,
    },
    NodeDescription {
        name: "ReferencedSurfaceUVW",
        uuid: uuid_of("ReferencedSurfaceUVW"),
        inputs: &[XYZ],
        outputs: &[PinDecl {
            name: "uvw",
            value_type: PinValueType::Vector,
            kind: PinKind::Output,
        }],
        properties: &[
            prop!("source tfm ref", TransformRef),
            prop!("target tfm ref", TransformRef),
            prop!("surface", Geometry),
            prop!("normalize uv", Bool),
            prop!("thin band", Scalar),
        ],
        hidden: false,
    },
    NodeDescription {
        name: "ReferencedBoundedSurfaceUVW",
        uuid: uuid_of("ReferencedBoundedSurfaceUVW"),
        inputs: &[XYZ],
        outputs: &[
            PinDecl {
                name: "uvw",
                value_type: PinValueType::Vector,
                kind: PinKind::Output,
            },
            PinDecl {
                name: "in_dist",
                value_type: PinValueType::Scalar,
                kind: PinKind::Output,
            },
        ],
        properties: &[
            prop!("source tfm ref", TransformRef),
            prop!("target tfm ref", TransformRef),
            prop!("surface", Geometry),
            prop!("normalize uv", Bool),
            prop!("thin band", Scalar),
        ],
        hidden: false,
    },
    NodeDescription {
        name: "ReferencedAxialDistance",
        uuid: uuid_of("ReferencedAxialDistance"),
        inputs: &[XYZ],
        outputs: &[
            PinDecl {
                name: "closest_pt",
                value_type: PinValueType::Vector,
                kind: PinKind::Output,
            },
            PinDecl {
                name: "signed_dist",
                value_type: PinValueType::Scalar,
                kind: PinKind::Output,
            },
        ],
        properties: &[
            prop!("source tfm ref", TransformRef),
            prop!("target tfm ref", TransformRef),
            prop!("geometry", Geometry),
            prop!("axis", Int),
            prop!("perpendicular", Bool),
            prop!("thin band", Scalar),
        ],
        hidden: false,
    },
    // --- Image samplers (hidden) ----------------------------------------------------------------
    NodeDescription {
        name: "Texture2dScalar",
        uuid: uuid_of("Texture2dScalar"),
        inputs: &[XYZ],
        outputs: &[PinDecl {
            name: "out",
            value_type: PinValueType::Scalar,
            kind: PinKind::Output,
        }],
        properties: &[
            prop!("texture", String),
            prop!("wrap", Bool),
            prop!("center", Vector),
            prop!("dimensions", Vector),
        ],
        hidden: true,
    },
    NodeDescription {
        name: "Texture2dVector",
        uuid: uuid_of("Texture2dVector"),
        inputs: &[XYZ],
        outputs: &[XYZ_OUT],
        properties: &[
            prop!("texture", String),
            prop!("wrap", Bool),
            prop!("center", Vector),
            prop!("dimensions", Vector),
        ],
        hidden: true,
    },
    NodeDescription {
        name: "Texture2dColor",
        uuid: uuid_of("Texture2dColor"),
        inputs: &[XYZ],
        outputs: &[COLOR_OUT],
        properties: &[
            prop!("texture", String),
            prop!("wrap", Bool),
            prop!("center", Vector),
            prop!("dimensions", Vector),
        ],
        hidden: true,
    },
    NodeDescription {
        name: "Texture3dScalar",
        uuid: uuid_of("Texture3dScalar"),
        inputs: &[XYZ],
        outputs: &[PinDecl {
            name: "out",
            value_type: PinValueType::Scalar,
            kind: PinKind::Output,
        }],
        properties: &[
            prop!("texture", String),
            prop!("wrap", Bool),
            prop!("center", Vector),
            prop!("dimensions", Vector),
        ],
        hidden: true,
    },
    NodeDescription {
        name: "Texture3dVector",
        uuid: uuid_of("Texture3dVector"),
        inputs: &[XYZ],
        outputs: &[XYZ_OUT],
        properties: &[
            prop!("texture", String),
            prop!("wrap", Bool),
            prop!("center", Vector),
            prop!("dimensions", Vector),
        ],
        hidden: true,
    },
    NodeDescription {
        name: "Texture3dColor",
        uuid: uuid_of("Texture3dColor"),
        inputs: &[XYZ],
        outputs: &[COLOR_OUT],
        properties: &[
            prop!("texture", String),
            prop!("wrap", Bool),
            prop!("center", Vector),
            prop!("dimensions", Vector),
        ],
        hidden: true,
    },
    // --- Channel nodes (hidden) -----------------------------------------------------------------
    NodeDescription {
        name: "ScalarChannel",
        uuid: uuid_of("ScalarChannel"),
        inputs: &[req_scalar("channel_value")],
        outputs: &[],
        properties: &[],
        hidden: true,
    },
    NodeDescription {
        name: "VectorChannel",
        uuid: uuid_of("VectorChannel"),
        inputs: &[req_vector("channel_value")],
        outputs: &[],
        properties: &[],
        hidden: true,
    },
    NodeDescription {
        name: "ColorChannel",
        uuid: uuid_of("ColorChannel"),
        inputs: &[req_color("channel_value")],
        outputs: &[],
        properties: &[],
        hidden: true,
    },
];

/// The nine hidden ids filtered out of `all_possible_node_types` (the load-time exclusion set
/// initialised at the library's init function (section 13 of the map).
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

/// The FNV-1a 64-bit hash of the name bytes — the hash the registry lookup uses, so the match
/// is exact and case-sensitive.
pub fn fnv1a(name: &str) -> u64 {
    let mut hash: u64 = 0xcbf2_9ce4_8422_2325;
    for byte in name.as_bytes() {
        hash ^= *byte as u64;
        hash = hash.wrapping_mul(0x0000_0100_0000_01b3);
    }
    hash
}

/// Derives a deterministic stand-in UUID from the name (the real UUIDs live in the binary and
/// are not reproduced; pinned with UNCERTAIN-54).
const fn uuid_of(name: &str) -> [u8; 16] {
    // A simple deterministic mix of the name bytes into 16 bytes (FNV-1a per 8-byte block).
    let mut h: u64 = 0xcbf2_9ce4_8422_2325;
    let bytes = name.as_bytes();
    let mut i = 0;
    let mut out = [0u8; 16];
    while i < bytes.len() {
        h ^= bytes[i] as u64;
        h = h.wrapping_mul(0x0000_0100_0000_01b3);
        let slot = i / 8;
        let shift = (i % 8) * 8;
        if shift < 8 {
            out[slot] = h as u8;
        }
        i += 1;
    }
    // Spread the remaining bytes.
    out[8] = h as u8;
    out[9] = (h >> 8) as u8;
    out[10] = (h >> 16) as u8;
    out[11] = (h >> 24) as u8;
    out[12] = (h >> 32) as u8;
    out[13] = (h >> 40) as u8;
    out[14] = (h >> 48) as u8;
    out[15] = (h >> 56) as u8;
    out
}

/// The registry: name-keyed lookup by FNV-1a hash, exact and case-sensitive.
#[derive(Clone, Debug, Default)]
pub struct NodeRegistry {
    /// The descriptions in registration order.
    descriptions: Vec<NodeDescription>,
    /// The name map, keyed by FNV-1a hash (the native registry's name-keyed hash map).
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

    /// The names offered for `GraphNodes.add` / `all_possible_node_types`: the registry names
    /// in registration order, minus the nine hidden ids (44 names).
    pub fn all_possible_node_types(&self) -> Vec<&'static str> {
        self.descriptions
            .iter()
            .map(|d| d.name)
            .filter(|n| !HIDDEN_IDS.contains(n))
            .collect()
    }

    /// Whether a type name is a registered node type (the 21 header ids that are not registry
    /// names are refused as unknown types).
    pub fn is_registered(&self, name: &str) -> bool {
        self.get(name).is_some()
    }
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

    // --- UNCERTAIN pins (ignored; differential confirmation) -------------------------------

    /// U-54: the order mechanism is settled; the exact sequence stands open. Settled
    /// (2026-12-21, decompiled): the native registry is a name-keyed MSVC unordered_map
    /// inserted by FNV-1a hash (0xcbf29ce484222325 / 0x100000001b3; insert 0x1801_8c4d0,
    /// registration helper 0x1801_87f80), with load-factor growth ("unordered_map/set too
    /// long"); a parallel uuid-keyed map (16-byte uuid hashed with 0xd96aaa55) backs
    /// 0x1801_8c200. Per-node registration records name + uuid + create/deserialise
    /// functors only. `allPossibleNodeTypes_raw` (Graph::vfunction26 0x1800_218a0)
    /// iterates the vector returned by `avksdk::get_node_descriptions` (0x1801_8a4a0),
    /// built by 0x1801_87fd0 walking the name-map's node chain — 0x38-byte nodes:
    /// backward link 0x0, forward link 0x8, name string 0x10, description pointer 0x30
    /// (matching the insert's writes). The crate returns the static registration order.
    /// Open: the bucket count and rehash history at enumeration time fix the chain order,
    /// which is runtime-only. Compare against Fusion: enumerate `allPossibleNodeTypes` on
    /// a fresh model and capture the exact order; the membership (44 visible names) is
    /// settled.
    #[test]
    #[ignore = "needs differential confirmation"]
    fn uncertain_node_type_order() {
        let r = NodeRegistry::standard();
        // Settled part: the 44 visible names, minus the nine hidden ids.
        let names = r.all_possible_node_types();
        assert_eq!(names.len(), 44);
        for hidden in HIDDEN_IDS {
            assert!(!names.contains(&hidden));
        }
        // Open part: the original's hash-map iteration order.
    }

    /// U-55: the tuples are runtime-only; the inferred names stand. Settled
    /// (2026-12-21, decompiled): registration records name + uuid + create/deserialise
    /// functors only (e.g. 0x1800_234e0 for "PerlinNoiseScalar", 0x1801_8c780 for
    /// AVKBinaryOperator); pins live in the node implementation classes and the TS bridge
    /// reads the runtime graph node model through the object creator
    /// (`GraphNode::inputPins__get` 0x1800_1f900, `outputPins__get` 0x1800_20810), so
    /// ordered tuples are not statically enumerable from the dump. The literals
    /// "sdf_a"/"sdf_b" are absent from every string pool — the crate's SmoothMinimum pin
    /// names are a local convention. The old note's addresses 0x1800_3c930/0x1800_5c7c0 do
    /// not exist anywhere in the decompiled tree (stale note; do not cite). Compare
    /// against Fusion: for each of those node types, the ordered (name, value type, input
    /// kind) pin tuples and the property ranges as the native registry declares them.
    #[test]
    #[ignore = "needs differential confirmation"]
    fn uncertain_full_pin_tuples() {
        let r = NodeRegistry::standard();
        // Settled part: the tuples as the crate records them.
        let smooth = r.get("SmoothMinimum").unwrap();
        assert_eq!(smooth.inputs.len(), 2);
        assert_eq!(smooth.inputs[0].name, "sdf_a");
        assert_eq!(smooth.inputs[1].name, "sdf_b");
        let op = r.get("BinaryOperatorScalar").unwrap();
        assert_eq!(op.inputs[0].name, "a");
        assert_eq!(op.inputs[0].kind, PinKind::Required);
        // Open part: the original's full ordered tuples and per-property ranges for the
        // inferred nodes, and whether the inferred value types hold.
    }
}
