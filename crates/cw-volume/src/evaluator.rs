//! The graph evaluator: resolves a pin to the field value it carries at a sample position.
//!
//! [`evaluate_pin`] is the entry point the sampler uses. Input resolution: a connected pin
//! evaluates its source output pin recursively; an unconnected `Position`-kind pin evaluates to
//! the current sample position; an unconnected optional pin evaluates to its zero default
//! (0 / zero vector / zero colour), except `ShellSDF`'s `offset_factor` and `thickness_factor`,
//! which count as 1; an unconnected required pin fails with
//! [`VolumeError::EvaluatorCannotBeBuilt`].
//!
//! Output resolution dispatches on the node type: the five settled SDF primitives are exact,
//! and every other node uses the reference maths of `eval` (feature map item 5, UNCERTAIN
//! item 5). A missing property falls back to the reference default recorded in `eval` (for
//! example `SphereSDF`'s radius 1 and centre at the origin); a missing `function` string
//! property falls back to the formula `"0"`. Referenced-geometry nodes return the NaN
//! stand-ins of [`eval::referenced`]; texture nodes cannot be evaluated and fail with
//! [`VolumeError::EvaluatorCannotBeBuilt`]; the control-point-map nodes always see an empty
//! map (no property value can carry one), which evaluates to 0 / the zero colour.
//!
//! The dispatch is total over the 53 registry types; the catch-all arm is defensive (graph
//! creation validates node types against the registry). Channel/output nodes carry no output
//! pins, so their value is the value flowing into their single input pin — the sampler reads
//! it through this module's input resolution.

use crate::error::VolumeError;
use crate::eval::{self, sdf};
use crate::graph::{Graph, GraphNode, PinRef};
use crate::properties::{ControlPointMap, NodePropertyValue};
use crate::types::{Color, FieldValue, PinKind, PinValueType, Point3D, Vector3D};

/// Evaluates the value carried by `pin` at `position` (the current sample position).
pub fn evaluate_pin(
    graph: &Graph,
    pin: PinRef,
    position: Vector3D,
) -> Result<FieldValue, VolumeError> {
    let node = graph
        .node_by_id(pin.node)
        .ok_or(VolumeError::EvaluatorCannotBeBuilt)?;
    if pin.is_input {
        evaluate_input(graph, node, pin.index, position)
    } else {
        evaluate_output(graph, node, pin.index, position)
    }
}

/// The value of an input pin: a connected pin evaluates its source recursively; otherwise the
/// kind decides (position → sample position, required → failure, optional → zero default).
fn evaluate_input(
    graph: &Graph,
    node: &GraphNode,
    index: usize,
    position: Vector3D,
) -> Result<FieldValue, VolumeError> {
    let pin = PinRef {
        graph: node.graph_type(),
        node: node.id(),
        is_input: true,
        index,
    };
    if let Some(connector) = graph.pin_connectors(pin).first() {
        return evaluate_pin(graph, connector.source, position);
    }
    let meta = node
        .input_pins()
        .get(index)
        .ok_or(VolumeError::EvaluatorCannotBeBuilt)?;
    match meta.kind() {
        // The position input evaluates to the current sample position when unconnected.
        PinKind::Position => Ok(FieldValue::Vector(position)),
        PinKind::Required => Err(VolumeError::EvaluatorCannotBeBuilt),
        _ => {
            // Optional: the zero default of the pin value type, except the ShellSDF factors
            // which count as 1 when unconnected.
            if node.node_type() == "ShellSDF"
                && (meta.name() == "offset_factor" || meta.name() == "thickness_factor")
            {
                Ok(FieldValue::Scalar(1.0))
            } else {
                Ok(match meta.value_type() {
                    PinValueType::Scalar => FieldValue::Scalar(0.0),
                    PinValueType::Vector => FieldValue::Vector(Vector3D::ZERO),
                    PinValueType::Color => FieldValue::Color(Color::ZERO),
                })
            }
        }
    }
}

/// The `xyz` input of a position-driven node: a connected source wins, otherwise the current
/// sample position.
fn input_point(
    graph: &Graph,
    node: &GraphNode,
    position: Vector3D,
) -> Result<Point3D, VolumeError> {
    let pin = PinRef {
        graph: node.graph_type(),
        node: node.id(),
        is_input: true,
        index: 0,
    };
    if let Some(connector) = graph.pin_connectors(pin).first() {
        return match evaluate_pin(graph, connector.source, position)? {
            FieldValue::Vector(v) => Ok(Point3D::new(v.x, v.y, v.z)),
            _ => Err(VolumeError::EvaluatorCannotBeBuilt),
        };
    }
    Ok(Point3D::new(position.x, position.y, position.z))
}

/// The value of an output pin: dispatch on the node type.
fn evaluate_output(
    graph: &Graph,
    node: &GraphNode,
    index: usize,
    position: Vector3D,
) -> Result<FieldValue, VolumeError> {
    if index >= node.output_pins().len() {
        return Err(VolumeError::EvaluatorCannotBeBuilt);
    }
    let scalar = |index: usize| {
        evaluate_input(graph, node, index, position)?
            .as_scalar()
            .ok_or(VolumeError::EvaluatorCannotBeBuilt)
    };
    let vector = |index: usize| {
        evaluate_input(graph, node, index, position)?
            .as_vector()
            .ok_or(VolumeError::EvaluatorCannotBeBuilt)
    };
    match node.node_type() {
        // ------------------------------------------------------------ SDF primitives -------
        "SphereSDF" => {
            let p = input_point(graph, node, position)?;
            let mut s = sdf::SphereSdf::default();
            if let Some(v) = scalar_prop(node, "radius") {
                s.radius = v;
            }
            if let Some(v) = vector_prop(node, "center") {
                s.center = Point3D::new(v.x, v.y, v.z);
            }
            Ok(FieldValue::Scalar(s.evaluate(p)))
        }
        "BoxSDF" => {
            let p = input_point(graph, node, position)?;
            let mut s = sdf::BoxSdf::default();
            if let Some(v) = scalar_prop(node, "radius") {
                s.radius = v;
            }
            if let Some(v) = vector_prop(node, "center") {
                s.center = Point3D::new(v.x, v.y, v.z);
            }
            if let Some(v) = vector_prop(node, "dimensions") {
                s.dimensions = v;
            }
            if let Some(v) = bool_prop(node, "wireframe") {
                s.wireframe = v;
            }
            if let Some(v) = scalar_prop(node, "edge thickness") {
                s.edge_thickness = v;
            }
            Ok(FieldValue::Scalar(s.evaluate(p)))
        }
        "CylinderSDF" => {
            let p = input_point(graph, node, position)?;
            let mut s = sdf::CylinderSdf::default();
            if let Some(v) = vector_prop(node, "start point") {
                s.start = Point3D::new(v.x, v.y, v.z);
            }
            if let Some(v) = vector_prop(node, "end point") {
                s.end = Point3D::new(v.x, v.y, v.z);
            }
            if let Some(v) = scalar_prop(node, "start radius") {
                s.start_radius = v;
            }
            if let Some(v) = scalar_prop(node, "end radius") {
                s.end_radius = v;
            }
            if let Some(v) = int_prop(node, "cap style") {
                s.cap_style = match v {
                    0 => sdf::CapStyle::NoCaps,
                    1 => sdf::CapStyle::FlatCaps,
                    _ => sdf::CapStyle::RoundCaps,
                };
            }
            Ok(FieldValue::Scalar(s.evaluate(p)))
        }
        "TorusSDF" => {
            let p = input_point(graph, node, position)?;
            let mut s = sdf::TorusSdf::default();
            if let Some(v) = vector_prop(node, "center") {
                s.center = Point3D::new(v.x, v.y, v.z);
            }
            if let Some(v) = scalar_prop(node, "ring radius") {
                s.ring_radius = v;
            }
            if let Some(v) = scalar_prop(node, "tube radius") {
                s.tube_radius = v;
            }
            Ok(FieldValue::Scalar(s.evaluate(p)))
        }
        "PlaneSDF" => {
            let p = input_point(graph, node, position)?;
            let mut s = sdf::PlaneSdf::default();
            if let Some(v) = vector_prop(node, "origin") {
                s.origin = Point3D::new(v.x, v.y, v.z);
            }
            if let Some(v) = vector_prop(node, "normal") {
                s.normal = v;
            }
            Ok(FieldValue::Scalar(s.evaluate(p)))
        }
        "ShellSDF" => {
            // Input 0 (`sdf`) is required; the two factor inputs count as 1 when unconnected.
            let sdf_value = scalar(0)?;
            let offset_factor = scalar(1)?;
            let thickness_factor = scalar(2)?;
            let offset = scalar_prop(node, "offset").unwrap_or(0.0);
            let inner = scalar_prop(node, "inner thickness").unwrap_or(0.0);
            let outer = scalar_prop(node, "outer thickness").unwrap_or(0.0);
            Ok(FieldValue::Scalar(eval::shell_sdf(
                sdf_value,
                offset,
                inner,
                outer,
                offset_factor,
                thickness_factor,
            )))
        }
        "SmoothMinimum" => {
            let a = scalar(0)?;
            let b = scalar(1)?;
            let kind = int_prop(node, "type").unwrap_or(0);
            let tolerance = scalar_prop(node, "tolerance").unwrap_or(0.0);
            let maximum = scalar_prop(node, "maximum").unwrap_or(0.0);
            Ok(FieldValue::Scalar(eval::smooth_minimum(
                a, b, kind, tolerance, maximum,
            )))
        }
        // ------------------------------------------------------------ noise -----------------
        "PerlinNoise" => {
            let p = input_point(graph, node, position)?;
            let prm = eval::PerlinParams {
                amplitude: scalar_prop(node, "AmplitudeScalar").unwrap_or(1.0),
                stride: scalar_prop(node, "Stride").unwrap_or(1.0),
                seed: int_prop(node, "Seed").unwrap_or(0),
                fractal_depth: int_prop(node, "FractalDepth").unwrap_or(1),
                persistence: scalar_prop(node, "Persistence").unwrap_or(0.5),
            };
            Ok(FieldValue::Scalar(eval::perlin_noise(p, &prm)))
        }
        "PerlinNoiseCell" => {
            let p = input_point(graph, node, position)?;
            let prm = eval::CellNoiseParams {
                amplitude: scalar_prop(node, "AmplitudeScalar").unwrap_or(1.0),
                seed: int_prop(node, "Seed").unwrap_or(0),
                fractal_depth: int_prop(node, "FractalDepth").unwrap_or(1),
                persistence: scalar_prop(node, "Persistence").unwrap_or(0.5),
                count_x: int_prop(node, "CountX").unwrap_or(1),
                count_y: int_prop(node, "CountY").unwrap_or(1),
                count_z: int_prop(node, "CountZ").unwrap_or(1),
            };
            Ok(FieldValue::Scalar(eval::perlin_noise_cell(p, &prm)))
        }
        "VoronoiNoise" => {
            let p = input_point(graph, node, position)?;
            let prm = eval::VoronoiParams {
                amplitude: scalar_prop(node, "AmplitudeScalar").unwrap_or(1.0),
                stride: scalar_prop(node, "Stride").unwrap_or(1.0),
                f_number: int_prop(node, "FNumber").unwrap_or(1),
                seed: int_prop(node, "Seed").unwrap_or(0),
                fractal_depth: int_prop(node, "FractalDepth").unwrap_or(1),
                persistence: scalar_prop(node, "Persistence").unwrap_or(0.5),
                manhattan: bool_prop(node, "Manhattan").unwrap_or(false),
            };
            Ok(FieldValue::Scalar(eval::voronoi_noise(p, &prm)))
        }
        "VoronoiNoiseCell" => {
            let p = input_point(graph, node, position)?;
            let prm = eval::CellNoiseParams {
                amplitude: scalar_prop(node, "AmplitudeScalar").unwrap_or(1.0),
                seed: int_prop(node, "Seed").unwrap_or(0),
                fractal_depth: int_prop(node, "FractalDepth").unwrap_or(1),
                persistence: scalar_prop(node, "Persistence").unwrap_or(0.5),
                count_x: int_prop(node, "CountX").unwrap_or(1),
                count_y: int_prop(node, "CountY").unwrap_or(1),
                count_z: int_prop(node, "CountZ").unwrap_or(1),
            };
            Ok(FieldValue::Scalar(eval::voronoi_noise_cell(p, &prm)))
        }
        // ------------------------------------------------------------ coordinate mappers ---
        "SphereUVW" => {
            let p = input_point(graph, node, position)?;
            let radius = scalar_prop(node, "radius").unwrap_or(1.0);
            let center = vector_prop(node, "center")
                .map(|v| Point3D::new(v.x, v.y, v.z))
                .unwrap_or(Point3D::ORIGIN);
            let inverse = bool_prop(node, "inverse").unwrap_or(false);
            Ok(FieldValue::Vector(
                eval::sphere_uvw(p, radius, center, inverse).as_vector(),
            ))
        }
        "TorusUVW" => {
            let p = input_point(graph, node, position)?;
            let center = vector_prop(node, "center")
                .map(|v| Point3D::new(v.x, v.y, v.z))
                .unwrap_or(Point3D::ORIGIN);
            let ring = scalar_prop(node, "ring radius").unwrap_or(0.4);
            let tube = scalar_prop(node, "tube radius").unwrap_or(0.1);
            // The torus/cylinder mappers have no `inverse` property; the forward map runs.
            Ok(FieldValue::Vector(
                eval::torus_uvw(p, center, ring, tube, false).as_vector(),
            ))
        }
        "CylinderUVW" => {
            let p = input_point(graph, node, position)?;
            let start = vector_prop(node, "start point")
                .map(|v| Point3D::new(v.x, v.y, v.z))
                .unwrap_or(Point3D::ORIGIN);
            let end = vector_prop(node, "end point")
                .map(|v| Point3D::new(v.x, v.y, v.z))
                .unwrap_or(Point3D::new(0.0, 0.0, 1.0));
            let start_radius = scalar_prop(node, "start radius").unwrap_or(0.1);
            let end_radius = scalar_prop(node, "end radius").unwrap_or(0.1);
            Ok(FieldValue::Vector(
                eval::cylinder_uvw(p, start, end, start_radius, end_radius, false).as_vector(),
            ))
        }
        "TransformCoords" => {
            let p = input_point(graph, node, position)?;
            let translation = vector_prop(node, "translation").unwrap_or(Vector3D::ZERO);
            let rotation = vector_prop(node, "rotation").unwrap_or(Vector3D::ZERO);
            let scaling = vector_prop(node, "scaling").unwrap_or(Vector3D::new(1.0, 1.0, 1.0));
            // The inverse flag is on by default (feature map, property table).
            let inverse = bool_prop(node, "inverse").unwrap_or(true);
            Ok(FieldValue::Vector(
                eval::transform_coords(p, translation, rotation, scaling, inverse).as_vector(),
            ))
        }
        // ------------------------------------------------------------ functions ------------
        "FunctionScalarToScalar" => {
            let x = scalar(0)?;
            let function = str_prop(node, "function").unwrap_or("0");
            Ok(FieldValue::Scalar(eval::function_scalar_to_scalar(
                x, function,
            )?))
        }
        "FunctionBinaryScalar" => {
            let x = scalar(0)?;
            let y = scalar(1)?;
            let function = str_prop(node, "function").unwrap_or("0");
            Ok(FieldValue::Scalar(eval::function_binary_scalar(
                x, y, function,
            )?))
        }
        "FunctionVectorToScalar" => {
            let p = input_point(graph, node, position)?;
            let function = str_prop(node, "function").unwrap_or("0");
            Ok(FieldValue::Scalar(eval::function_vector_to_scalar(
                p, function,
            )?))
        }
        "FunctionVectorToVector" => {
            let p = input_point(graph, node, position)?;
            let fx = str_prop(node, "x function").unwrap_or("0");
            let fy = str_prop(node, "y function").unwrap_or("0");
            let fz = str_prop(node, "z function").unwrap_or("0");
            Ok(FieldValue::Vector(
                eval::function_vector_to_vector(p, fx, fy, fz)?.as_vector(),
            ))
        }
        "FunctionVectorToColor" => {
            let p = input_point(graph, node, position)?;
            let fr = str_prop(node, "r function").unwrap_or("0");
            let fg = str_prop(node, "g function").unwrap_or("0");
            let fb = str_prop(node, "b function").unwrap_or("0");
            let fa = str_prop(node, "a function").unwrap_or("0");
            Ok(FieldValue::Color(eval::function_vector_to_color(
                p, fr, fg, fb, fa,
            )?))
        }
        "FunctionBinaryVectorScalar" => {
            let p = input_point(graph, node, position)?;
            let t = scalar(1)?;
            let fx = str_prop(node, "x function").unwrap_or("0");
            let fy = str_prop(node, "y function").unwrap_or("0");
            let fz = str_prop(node, "z function").unwrap_or("0");
            Ok(FieldValue::Vector(
                eval::function_binary_vector_scalar(p, t, fx, fy, fz)?.as_vector(),
            ))
        }
        // ------------------------------------------------------------ operators ------------
        "BinaryOperatorScalar" => {
            let a = scalar(0)?;
            let b = scalar(1)?;
            let op = str_prop(node, "op").unwrap_or("");
            let strength_a = scalar_prop(node, "strengthA").unwrap_or(1.0);
            let strength_b = scalar_prop(node, "strengthB").unwrap_or(1.0);
            Ok(FieldValue::Scalar(eval::binary_operator_scalar(
                a, b, op, strength_a, strength_b,
            )))
        }
        "BinaryOperatorVector" => {
            let a = vector(0)?;
            let b = vector(1)?;
            let op = str_prop(node, "op").unwrap_or("");
            // The strengths scale the operands (the vector evaluator takes them already scaled).
            let strength_a = scalar_prop(node, "strengthA").unwrap_or(1.0);
            let strength_b = scalar_prop(node, "strengthB").unwrap_or(1.0);
            Ok(FieldValue::Vector(eval::binary_operator_vector(
                a * strength_a,
                b * strength_b,
                op,
            )))
        }
        "BinaryOperatorColor" => {
            let a = evaluate_input(graph, node, 0, position)?
                .as_color()
                .ok_or(VolumeError::EvaluatorCannotBeBuilt)?;
            let b = evaluate_input(graph, node, 1, position)?
                .as_color()
                .ok_or(VolumeError::EvaluatorCannotBeBuilt)?;
            let op = str_prop(node, "op").unwrap_or("");
            Ok(FieldValue::Color(eval::binary_operator_color(a, b, op)))
        }
        "MultiplyScalar" => {
            let a = scalar(0)?;
            let b = scalar(1)?;
            Ok(FieldValue::Scalar(eval::multiply_scalar(a, b)))
        }
        "MultiplyVector" => {
            let a = vector(0)?;
            let b = vector(1)?;
            Ok(FieldValue::Vector(eval::multiply_vector(a, b)))
        }
        "MultiplyColor" => {
            let a = evaluate_input(graph, node, 0, position)?
                .as_color()
                .ok_or(VolumeError::EvaluatorCannotBeBuilt)?;
            let b = evaluate_input(graph, node, 1, position)?
                .as_color()
                .ok_or(VolumeError::EvaluatorCannotBeBuilt)?;
            Ok(FieldValue::Color(eval::multiply_color(a, b)))
        }
        // ------------------------------------------------------------ constants ------------
        "ConstantScalar" => {
            let value = scalar_prop(node, "value").unwrap_or(0.0);
            Ok(FieldValue::Scalar(eval::constant_scalar(value)))
        }
        "ConstantVector" => {
            let value = vector_prop(node, "value").unwrap_or(Vector3D::ZERO);
            Ok(FieldValue::Vector(value))
        }
        "ConstantColor" => {
            let value = color_prop(node, "value").unwrap_or(Color::ZERO);
            Ok(FieldValue::Color(value))
        }
        // ------------------------------------------------------------ combine / split ------
        "CombineScalarsToVector" => {
            let x = scalar(0)?;
            let y = scalar(1)?;
            let z = scalar(2)?;
            Ok(FieldValue::Vector(
                eval::combine_scalars_to_vector(x, y, z).as_vector(),
            ))
        }
        "CombineScalarsToColor" => {
            let r = scalar(0)?;
            let g = scalar(1)?;
            let b = scalar(2)?;
            let a = scalar(3)?;
            Ok(FieldValue::Color(eval::combine_scalars_to_color(
                r, g, b, a,
            )))
        }
        "SplitVectorToScalars" => {
            let v = vector(0)?;
            let (x, y, z) = eval::split_vector_to_scalars(Point3D::new(v.x, v.y, v.z));
            Ok(FieldValue::Scalar(match index {
                0 => x,
                1 => y,
                _ => z,
            }))
        }
        "SplitColorToScalars" => {
            let c = evaluate_input(graph, node, 0, position)?
                .as_color()
                .ok_or(VolumeError::EvaluatorCannotBeBuilt)?;
            let (r, g, b, a) = eval::split_color_to_scalars(c);
            Ok(FieldValue::Scalar(match index {
                0 => r,
                1 => g,
                2 => b,
                _ => a,
            }))
        }
        // ------------------------------------------------------------ control-point maps ---
        "ControlPointMapScalarToScalar" => {
            let input = scalar(0)?;
            // No property value can carry a control-point map, so the map is always empty:
            // an empty map evaluates to 0.
            let map = ControlPointMap::<f64>::new();
            Ok(FieldValue::Scalar(
                eval::control_point_map_scalar_to_scalar(&map, input),
            ))
        }
        "ControlPointMapScalarToColor" => {
            let input = scalar(0)?;
            let map = ControlPointMap::<Color>::new();
            Ok(FieldValue::Color(eval::control_point_map_scalar_to_color(
                &map, input,
            )))
        }
        // ------------------------------------------------------------ falloff / wave -------
        "FalloffMapping" => {
            let input = scalar(0)?;
            let range = scalar_prop(node, "range").unwrap_or(0.0);
            let offset = scalar_prop(node, "offset").unwrap_or(0.0);
            let peak = scalar_prop(node, "peak density").unwrap_or(1.0);
            let base = scalar_prop(node, "base density").unwrap_or(0.0);
            let hollow = bool_prop(node, "hollow").unwrap_or(false);
            let shape = str_prop(node, "shape").unwrap_or("linear");
            Ok(FieldValue::Scalar(eval::falloff_mapping(
                input, range, offset, peak, base, hollow, shape,
            )))
        }
        "SineWaveVectorScalar" => {
            let p = input_point(graph, node, position)?;
            let direction = vector_prop(node, "direction").unwrap_or(Vector3D::Z);
            let amplitude = scalar_prop(node, "amplitude").unwrap_or(1.0);
            let wavelength = scalar_prop(node, "wavelength").unwrap_or(1.0);
            let shift = scalar_prop(node, "shift").unwrap_or(0.0);
            let cosine = bool_prop(node, "cosine").unwrap_or(false);
            Ok(FieldValue::Scalar(eval::sine_wave_vector_scalar(
                p, direction, amplitude, wavelength, shift, cosine,
            )))
        }
        // ------------------------------------------------------------ referenced geometry --
        "ReferencedGeometrySDF" => Ok(FieldValue::Scalar(eval::referenced::geometry_sdf())),
        "ReferencedCurveLength" => Ok(FieldValue::Scalar(eval::referenced::curve_length())),
        "ReferencedCurveUVW" | "ReferencedSurfaceUVW" => {
            Ok(FieldValue::Vector(eval::referenced::uvw().as_vector()))
        }
        "ReferencedBoundedSurfaceUVW" => {
            if index == 0 {
                Ok(FieldValue::Vector(eval::referenced::uvw().as_vector()))
            } else {
                Ok(FieldValue::Scalar(f64::NAN))
            }
        }
        "ReferencedAxialDistance" => {
            let (closest, signed) = eval::referenced::axial_distance();
            if index == 0 {
                Ok(FieldValue::Vector(closest.as_vector()))
            } else {
                Ok(FieldValue::Scalar(signed))
            }
        }
        // ------------------------------------------------------------ textures -------------
        "Texture2dScalar" | "Texture2dVector" | "Texture2dColor" | "Texture3dScalar"
        | "Texture3dVector" | "Texture3dColor" => Err(VolumeError::EvaluatorCannotBeBuilt),
        // Defensive: graph creation validates node types against the registry.
        _ => Err(VolumeError::EvaluatorCannotBeBuilt),
    }
}

// ---------------------------------------------------------------- property readers ----------

fn scalar_prop(node: &GraphNode, name: &str) -> Option<f64> {
    node.properties()
        .item_by_name(name)
        .and_then(|p| match &p.value {
            NodePropertyValue::Scalar(v) => Some(*v),
            _ => None,
        })
}

fn vector_prop(node: &GraphNode, name: &str) -> Option<Vector3D> {
    node.properties()
        .item_by_name(name)
        .and_then(|p| match &p.value {
            NodePropertyValue::Vector(v) => Some(*v),
            _ => None,
        })
}

fn color_prop(node: &GraphNode, name: &str) -> Option<Color> {
    node.properties()
        .item_by_name(name)
        .and_then(|p| match &p.value {
            NodePropertyValue::Color(v) => Some(*v),
            _ => None,
        })
}

fn bool_prop(node: &GraphNode, name: &str) -> Option<bool> {
    node.properties()
        .item_by_name(name)
        .and_then(|p| match &p.value {
            NodePropertyValue::Bool(v) => Some(*v),
            _ => None,
        })
}

fn int_prop(node: &GraphNode, name: &str) -> Option<i64> {
    node.properties()
        .item_by_name(name)
        .and_then(|p| match &p.value {
            NodePropertyValue::Int(v) => Some(*v),
            _ => None,
        })
}

fn str_prop<'a>(node: &'a GraphNode, name: &str) -> Option<&'a str> {
    node.properties()
        .item_by_name(name)
        .and_then(|p| match &p.value {
            NodePropertyValue::Str(s) => Some(s.as_str()),
            _ => None,
        })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::properties::NodePropertyInstance;
    use crate::timeline::EditContext;
    use crate::types::GraphTypes;

    fn graph() -> Graph {
        Graph::new(GraphTypes::Primary)
    }

    /// An editable context (the default model marker is editable).
    fn ctx() -> EditContext {
        EditContext::editable()
    }

    /// Adds a node and returns its id.
    fn add(g: &mut Graph, name: &str, ty: &str) -> crate::graph::NodeId {
        g.add_node(Some(name), Some(ty), &ctx()).unwrap().id()
    }

    /// Sets a scalar property on a node.
    fn set_scalar(g: &mut Graph, id: crate::graph::NodeId, name: &str, value: f64) {
        g.node_by_id_mut(id)
            .unwrap()
            .properties_mut()
            .push(NodePropertyInstance {
                name: name.to_owned(),
                description: String::new(),
                value: NodePropertyValue::Scalar(value),
            });
    }

    /// Sets a string property on a node.
    fn set_str(g: &mut Graph, id: crate::graph::NodeId, name: &str, value: &str) {
        g.node_by_id_mut(id)
            .unwrap()
            .properties_mut()
            .push(NodePropertyInstance {
                name: name.to_owned(),
                description: String::new(),
                value: NodePropertyValue::Str(value.to_owned()),
            });
    }

    /// The output pin handle of a node, captured by value.
    fn out(g: &Graph, id: crate::graph::NodeId) -> PinRef {
        g.node_by_id(id).unwrap().output_pins()[0].pin_ref(g.graph_type())
    }

    /// The input pin handle of a node at an index, captured by value.
    fn inp(g: &Graph, id: crate::graph::NodeId, index: usize) -> PinRef {
        g.node_by_id(id).unwrap().input_pins()[index].pin_ref(g.graph_type())
    }

    #[test]
    fn unconnected_position_input_is_the_sample_position() {
        let mut g = graph();
        let sphere = add(&mut g, "s", "SphereSDF");
        // Default sphere: radius 1 at the origin; inside is negative.
        let v = evaluate_pin(&g, out(&g, sphere), Vector3D::new(2.0, 0.0, 0.0)).unwrap();
        assert_eq!(v.as_scalar(), Some(1.0));
        let v = evaluate_pin(&g, out(&g, sphere), Vector3D::new(0.5, 0.0, 0.0)).unwrap();
        assert_eq!(v.as_scalar(), Some(-0.5));
    }

    #[test]
    fn connected_input_overrides_the_position() {
        let mut g = graph();
        let c = add(&mut g, "c", "ConstantVector");
        let sphere = add(&mut g, "s", "SphereSDF");
        g.connect(out(&g, c), inp(&g, sphere, 0), &ctx()).unwrap();
        // The connected constant (0, 0, 0) wins over the sample position (2, 0, 0).
        let v = evaluate_pin(&g, out(&g, sphere), Vector3D::new(2.0, 0.0, 0.0)).unwrap();
        assert_eq!(v.as_scalar(), Some(-1.0));
    }

    #[test]
    fn property_overrides_the_reference_default() {
        let mut g = graph();
        let sphere = add(&mut g, "s", "SphereSDF");
        set_scalar(&mut g, sphere, "radius", 3.0);
        let v = evaluate_pin(&g, out(&g, sphere), Vector3D::new(2.0, 0.0, 0.0)).unwrap();
        assert_eq!(v.as_scalar(), Some(-1.0));
    }

    #[test]
    fn unconnected_required_input_fails() {
        let mut g = graph();
        let smin = add(&mut g, "m", "SmoothMinimum");
        let err = evaluate_pin(&g, out(&g, smin), Vector3D::ZERO).unwrap_err();
        assert!(matches!(err, VolumeError::EvaluatorCannotBeBuilt));
        assert_eq!(err.code(), crate::error::VolumeErrorCode::BadApiCallError);
    }

    #[test]
    fn unconnected_optional_input_is_the_zero_default() {
        let mut g = graph();
        let mul = add(&mut g, "m", "MultiplyVector");
        let v = evaluate_pin(&g, out(&g, mul), Vector3D::ZERO).unwrap();
        assert_eq!(v.as_vector(), Some(Vector3D::ZERO));
    }

    #[test]
    fn shell_sdf_unconnected_factors_count_as_one() {
        let mut g = graph();
        let c = add(&mut g, "c", "ConstantScalar");
        set_scalar(&mut g, c, "value", 0.0);
        let shell = add(&mut g, "s", "ShellSDF");
        set_scalar(&mut g, shell, "offset", 2.0);
        set_scalar(&mut g, shell, "inner thickness", 1.0);
        set_scalar(&mut g, shell, "outer thickness", 1.0);
        g.connect(out(&g, c), inp(&g, shell, 0), &ctx()).unwrap();
        // g = 0 + 2·1 = 2; value = max(2 − 1·1, −1·1 − 2) = max(1, −3) = 1. With a factor of
        // 0 it would be max(−1, −1) = −1, so this pins the factor default at 1.
        let v = evaluate_pin(&g, out(&g, shell), Vector3D::ZERO).unwrap();
        assert_eq!(v.as_scalar(), Some(1.0));
    }

    #[test]
    fn missing_function_property_defaults_to_zero_formula() {
        let mut g = graph();
        let c = add(&mut g, "c", "ConstantScalar");
        set_scalar(&mut g, c, "value", 5.0);
        let f = add(&mut g, "f", "FunctionScalarToScalar");
        g.connect(out(&g, c), inp(&g, f, 0), &ctx()).unwrap();
        let v = evaluate_pin(&g, out(&g, f), Vector3D::ZERO).unwrap();
        assert_eq!(v.as_scalar(), Some(0.0));
    }

    #[test]
    fn function_property_binds_its_variable() {
        let mut g = graph();
        let c = add(&mut g, "c", "ConstantScalar");
        set_scalar(&mut g, c, "value", 5.0);
        let f = add(&mut g, "f", "FunctionScalarToScalar");
        set_str(&mut g, f, "function", "x * 2");
        g.connect(out(&g, c), inp(&g, f, 0), &ctx()).unwrap();
        let v = evaluate_pin(&g, out(&g, f), Vector3D::ZERO).unwrap();
        assert_eq!(v.as_scalar(), Some(10.0));
    }

    #[test]
    fn control_point_map_nodes_see_an_empty_map() {
        let mut g = graph();
        let c = add(&mut g, "c", "ConstantScalar");
        set_scalar(&mut g, c, "value", 0.5);
        let m = add(&mut g, "m", "ControlPointMapScalarToScalar");
        g.connect(out(&g, c), inp(&g, m, 0), &ctx()).unwrap();
        let v = evaluate_pin(&g, out(&g, m), Vector3D::ZERO).unwrap();
        assert_eq!(v.as_scalar(), Some(0.0));
    }

    #[test]
    fn referenced_nodes_return_the_nan_stand_in() {
        let mut g = graph();
        let r = add(&mut g, "r", "ReferencedGeometrySDF");
        let v = evaluate_pin(&g, out(&g, r), Vector3D::ZERO).unwrap();
        assert!(v.as_scalar().unwrap().is_nan());
    }

    #[test]
    fn texture_nodes_cannot_be_evaluated() {
        let mut g = graph();
        let t = add(&mut g, "t", "Texture2dScalar");
        let err = evaluate_pin(&g, out(&g, t), Vector3D::ZERO).unwrap_err();
        assert!(matches!(err, VolumeError::EvaluatorCannotBeBuilt));
    }

    #[test]
    fn split_vector_outputs_select_by_index() {
        let mut g = graph();
        let c = add(&mut g, "c", "ConstantVector");
        g.node_by_id_mut(c)
            .unwrap()
            .properties_mut()
            .push(NodePropertyInstance {
                name: "value".to_owned(),
                description: String::new(),
                value: NodePropertyValue::Vector(Vector3D::new(1.0, 2.0, 3.0)),
            });
        let s = add(&mut g, "s", "SplitVectorToScalars");
        g.connect(out(&g, c), inp(&g, s, 0), &ctx()).unwrap();
        for (index, expected) in [(0, 1.0), (1, 2.0), (2, 3.0)] {
            let pin = g.node_by_id(s).unwrap().output_pins()[index].pin_ref(g.graph_type());
            let v = evaluate_pin(&g, pin, Vector3D::ZERO).unwrap();
            assert_eq!(v.as_scalar(), Some(expected));
        }
    }

    #[test]
    fn output_index_beyond_the_pin_count_fails() {
        let mut g = graph();
        let sphere = add(&mut g, "s", "SphereSDF");
        let pin = PinRef {
            graph: GraphTypes::Primary,
            node: sphere,
            is_input: false,
            index: 1,
        };
        assert!(evaluate_pin(&g, pin, Vector3D::ZERO).is_err());
    }
}
