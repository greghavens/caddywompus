//! The graph evaluator: resolves a pin to the field value it carries at a sample position.
//!
//! [`evaluate_pin`] is the entry point the sampler uses. Input resolution: a connected pin
//! evaluates its source output pin recursively; an unconnected position pin evaluates to the
//! current sample position; an unconnected optional pin evaluates to its declared default (0,
//! except `ShellSDF`'s `offset_factor` and `thickness_factor`, which read 1); an unconnected
//! required pin fails with [`VolumeError::MissingRequiredInput`].
//!
//! Output resolution matches on the node type and runs the node maths of [`crate::eval`] on
//! the node's properties. A property value that is not usable (outcome 22, see
//! [`GraphNode::has_valid_properties`]) fails with [`VolumeError::BadProperty`].
//! Referenced-geometry nodes map the sample point by their transform-reference copies, then
//! query the custom SDF store, the beam network or the host's geometry resolver of the
//! [`ReferenceEnv`]. Texture images are not sampled locally: a texture node fails with
//! [`VolumeError::EvaluatorCannotBeBuilt`].
//!
//! Channel/output nodes carry no output pins, so their value is the value flowing into their
//! single input pin — the sampler reads it through this module's input resolution.

use cw_math::Matrix4;

use crate::error::VolumeError;
use crate::eval::{self, BinaryOp, FalloffShape, SmoothKind, sdf};
use crate::graph::{Graph, GraphNode, PinRef};
use crate::properties::{GeometrySlot, NodePropertyValue, StoredPath};
use crate::refstore::{GeometryResolver, ReferenceEnv};
use crate::types::{Color, FieldValue, PinKind, PinValueType, Point3D, Vector3D};

/// Evaluates the value carried by `pin` at `position` (the current sample position).
pub fn evaluate_pin(
    graph: &Graph,
    pin: PinRef,
    position: Vector3D,
    env: &ReferenceEnv<'_>,
) -> Result<FieldValue, VolumeError> {
    let node = graph
        .node_by_id(pin.node)
        .ok_or(VolumeError::EvaluatorCannotBeBuilt)?;
    if pin.is_input {
        evaluate_input(graph, node, pin.index, position, env)
    } else {
        evaluate_output(graph, node, pin.index, position, env)
    }
}

/// The value of an input pin: a connected pin evaluates its source recursively; otherwise the
/// kind decides (position → sample position, required → failure, optional → its default).
fn evaluate_input(
    graph: &Graph,
    node: &GraphNode,
    index: usize,
    position: Vector3D,
    env: &ReferenceEnv<'_>,
) -> Result<FieldValue, VolumeError> {
    let pin = PinRef {
        graph: node.graph_type(),
        node: node.id(),
        is_input: true,
        index,
    };
    if let Some(connector) = graph.pin_connectors(pin).first() {
        return evaluate_pin(graph, connector.source, position, env);
    }
    let meta = node
        .input_pins()
        .get(index)
        .ok_or(VolumeError::EvaluatorCannotBeBuilt)?;
    match meta.kind() {
        PinKind::Position => Ok(FieldValue::Vector(position)),
        PinKind::Required => Err(VolumeError::MissingRequiredInput),
        _ => Ok(match meta.value_type() {
            PinValueType::Scalar => FieldValue::Scalar(meta.default_value()),
            PinValueType::Vector => FieldValue::Vector(Vector3D::ZERO),
            PinValueType::Color => FieldValue::Color(Color::ZERO),
        }),
    }
}

/// The point a position-driven node reads: its `xyz` input (pin 0).
fn input_point(
    graph: &Graph,
    node: &GraphNode,
    position: Vector3D,
    env: &ReferenceEnv<'_>,
) -> Result<Point3D, VolumeError> {
    match evaluate_input(graph, node, 0, position, env)? {
        FieldValue::Vector(v) => Ok(Point3D::new(v.x, v.y, v.z)),
        _ => Err(VolumeError::EvaluatorCannotBeBuilt),
    }
}

fn point(v: Vector3D) -> Point3D {
    Point3D::new(v.x, v.y, v.z)
}

/// The value of an output pin: dispatch on the node type.
#[allow(clippy::too_many_lines)]
fn evaluate_output(
    graph: &Graph,
    node: &GraphNode,
    index: usize,
    position: Vector3D,
    env: &ReferenceEnv<'_>,
) -> Result<FieldValue, VolumeError> {
    if index >= node.output_pins().len() {
        return Err(VolumeError::EvaluatorCannotBeBuilt);
    }
    let input = |index: usize| evaluate_input(graph, node, index, position, env);
    let scalar = |index: usize| {
        input(index)?
            .as_scalar()
            .ok_or(VolumeError::EvaluatorCannotBeBuilt)
    };
    let vector = |index: usize| {
        input(index)?
            .as_vector()
            .ok_or(VolumeError::EvaluatorCannotBeBuilt)
    };
    let color = |index: usize| {
        input(index)?
            .as_color()
            .ok_or(VolumeError::EvaluatorCannotBeBuilt)
    };
    let xyz = || input_point(graph, node, position, env);
    let num = |name: &str, default: f64| scalar_prop(node, name).unwrap_or(default);
    let vec3 = |name: &str, default: Vector3D| vector_prop(node, name).unwrap_or(default);
    let flag = |name: &str, default: bool| bool_prop(node, name).unwrap_or(default);
    let int = |name: &str, default: i64| int_prop(node, name).unwrap_or(default);
    let text = |name: &str| str_prop(node, name).unwrap_or("");
    let one = Vector3D::new(1.0, 1.0, 1.0);
    match node.node_type() {
        // ------------------------------------------------------------ SDF primitives -------
        "SphereSDF" => {
            let s = sdf::SphereSdf {
                radius: num("radius", 1.0),
                center: point(vec3("center", Vector3D::ZERO)),
            };
            Ok(FieldValue::Scalar(s.evaluate(xyz()?)))
        }
        "BoxSDF" => {
            let s = sdf::BoxSdf {
                radius: num("radius", 0.0),
                center: point(vec3("center", Vector3D::new(0.5, 0.5, 0.5))),
                dimensions: vec3("dimensions", one),
                wireframe: flag("wireframe", false),
                edge_thickness: num("edge thickness", 0.1),
            };
            Ok(FieldValue::Scalar(s.evaluate(xyz()?)))
        }
        "CylinderSDF" => {
            let s = sdf::CylinderSdf {
                start: point(vec3("start point", Vector3D::ZERO)),
                end: point(vec3("end point", Vector3D::Z)),
                start_radius: num("start radius", 0.1),
                end_radius: num("end radius", 0.1),
                cap_style: match int("cap style", 2) {
                    0 => sdf::CapStyle::NoCaps,
                    1 => sdf::CapStyle::FlatCaps,
                    _ => sdf::CapStyle::RoundCaps,
                },
            };
            Ok(FieldValue::Scalar(s.evaluate(xyz()?)))
        }
        "TorusSDF" => {
            let s = sdf::TorusSdf {
                center: point(vec3("center", Vector3D::ZERO)),
                ring_radius: num("ring radius", 0.4),
                tube_radius: num("tube radius", 0.1),
            };
            Ok(FieldValue::Scalar(s.evaluate(xyz()?)))
        }
        "PlaneSDF" => {
            let s = sdf::PlaneSdf {
                origin: point(vec3("origin", Vector3D::ZERO)),
                normal: vec3("normal", Vector3D::Z),
            };
            Ok(FieldValue::Scalar(s.evaluate(xyz()?)))
        }
        "ShellSDF" => {
            let sdf_value = scalar(0)?;
            let offset_factor = scalar(1)?;
            let thickness_factor = scalar(2)?;
            Ok(FieldValue::Scalar(eval::shell_sdf(
                sdf_value,
                num("offset", 0.0),
                num("inner thickness", 0.1),
                num("outer thickness", 0.0),
                offset_factor,
                thickness_factor,
            )))
        }
        "SmoothMinimum" => {
            let a = scalar(0)?;
            let b = scalar(1)?;
            let kind = SmoothKind::from_name(text("type")).ok_or(VolumeError::BadProperty)?;
            let tolerance = num("tolerance", 0.1);
            if !(tolerance >= 0.0) {
                return Err(VolumeError::BadProperty);
            }
            Ok(FieldValue::Scalar(eval::smooth_minimum(
                a,
                b,
                kind,
                tolerance,
                flag("maximum", false),
            )))
        }
        // ------------------------------------------------------------ noise -----------------
        "PerlinNoise" => {
            let prm = eval::PerlinParams {
                amplitude: num("AmplitudeScalar", 1.0),
                stride: vec3("Stride", Vector3D::new(0.5, 0.5, 0.5)),
                seed: int("Seed", 0),
                fractal_depth: int("FractalDepth", 1),
                persistence: num("Persistence", 0.35),
            };
            Ok(FieldValue::Scalar(eval::perlin_noise(xyz()?, &prm)))
        }
        "PerlinNoiseCell" | "VoronoiNoiseCell" => {
            let prm = eval::CellNoiseParams {
                amplitude: num("AmplitudeScalar", 1.0),
                seed: int("Seed", 0),
                fractal_depth: int("FractalDepth", 1),
                persistence: num("Persistence", 0.35),
                count_x: int("CountX", 3),
                count_y: int("CountY", 3),
                count_z: int("CountZ", 3),
                f_number: int("FNumber", 1),
                manhattan: flag("Manhattan", false),
            };
            let p = xyz()?;
            Ok(FieldValue::Scalar(if node.node_type() == "PerlinNoiseCell" {
                eval::perlin_noise_cell(p, &prm)
            } else {
                eval::voronoi_noise_cell(p, &prm)
            }))
        }
        "VoronoiNoise" => {
            let prm = eval::VoronoiParams {
                amplitude: num("AmplitudeScalar", 1.0),
                stride: vec3("Stride", one),
                f_number: int("FNumber", 1),
                seed: int("Seed", 0),
                fractal_depth: int("FractalDepth", 1),
                persistence: num("Persistence", 0.35),
                manhattan: flag("Manhattan", false),
            };
            Ok(FieldValue::Scalar(eval::voronoi_noise(xyz()?, &prm)))
        }
        // ------------------------------------------------------------ coordinate mappers ---
        "SphereUVW" => Ok(FieldValue::Vector(
            eval::sphere_uvw(
                xyz()?,
                num("radius", 1.0),
                point(vec3("center", Vector3D::ZERO)),
                flag("inverse", false),
            )
            .as_vector(),
        )),
        "TorusUVW" => Ok(FieldValue::Vector(
            eval::torus_uvw(
                xyz()?,
                point(vec3("center", Vector3D::ZERO)),
                num("ring radius", 0.4),
                num("tube radius", 0.1),
            )
            .as_vector(),
        )),
        "CylinderUVW" => Ok(FieldValue::Vector(
            eval::cylinder_uvw(
                xyz()?,
                point(vec3("start point", Vector3D::ZERO)),
                point(vec3("end point", Vector3D::Z)),
                num("start radius", 0.1),
                num("end radius", 0.1),
            )
            .as_vector(),
        )),
        "TransformCoords" => {
            let m = eval::transform_coords_matrix(
                vec3("translation", Vector3D::ZERO),
                vec3("rotation", Vector3D::ZERO),
                vec3("scaling", one),
                flag("inverse", true),
            );
            if eval::matrix_has_nan(&m) {
                return Err(VolumeError::BadProperty);
            }
            Ok(FieldValue::Vector(m.transform_point(xyz()?).as_vector()))
        }
        // ------------------------------------------------------------ functions ------------
        "FunctionScalarToScalar" => Ok(FieldValue::Scalar(eval::function_scalar_to_scalar(
            scalar(0)?,
            text("function"),
        )?)),
        "FunctionBinaryScalar" => Ok(FieldValue::Scalar(eval::function_binary_scalar(
            scalar(0)?,
            scalar(1)?,
            text("function"),
        )?)),
        "FunctionVectorToScalar" => Ok(FieldValue::Scalar(eval::function_vector_to_scalar(
            xyz()?,
            text("function"),
        )?)),
        "FunctionVectorToVector" => Ok(FieldValue::Vector(
            eval::function_vector_to_vector(xyz()?, text("x"), text("y"), text("z"))?.as_vector(),
        )),
        "FunctionVectorToColor" => Ok(FieldValue::Color(eval::function_vector_to_color(
            xyz()?,
            text("r"),
            text("g"),
            text("b"),
            text("a"),
        )?)),
        "FunctionBinaryVectorScalar" => {
            let p = xyz()?;
            let t = scalar(1)?;
            Ok(FieldValue::Vector(
                eval::function_binary_vector_scalar(p, t, text("x"), text("y"), text("z"))?
                    .as_vector(),
            ))
        }
        // ------------------------------------------------------------ operators ------------
        "BinaryOperatorScalar" | "BinaryOperatorVector" | "BinaryOperatorColor" => {
            let op = BinaryOp::from_name(text("op")).ok_or(VolumeError::BadProperty)?;
            let (sa, sb) = (num("strengthA", 1.0), num("strengthB", 1.0));
            Ok(match node.node_type() {
                "BinaryOperatorScalar" => FieldValue::Scalar(eval::binary_operator_scalar(
                    scalar(0)?,
                    scalar(1)?,
                    op,
                    sa,
                    sb,
                )),
                "BinaryOperatorVector" => FieldValue::Vector(eval::binary_operator_vector(
                    vector(0)?,
                    vector(1)?,
                    op,
                    sa,
                    sb,
                )),
                _ => FieldValue::Color(eval::binary_operator_color(
                    color(0)?,
                    color(1)?,
                    op,
                    sa,
                    sb,
                )),
            })
        }
        "MultiplyScalar" => Ok(FieldValue::Scalar(eval::multiply_scalar(
            scalar(0)?,
            scalar(1)?,
        ))),
        "MultiplyVector" => Ok(FieldValue::Vector(eval::multiply_vector(
            vector(0)?,
            scalar(1)?,
        ))),
        "MultiplyColor" => Ok(FieldValue::Color(eval::multiply_color(
            color(0)?,
            scalar(1)?,
        ))),
        // ------------------------------------------------------------ constants ------------
        "ConstantScalar" => Ok(FieldValue::Scalar(eval::constant_scalar(num("value", 0.0)))),
        "ConstantVector" => Ok(FieldValue::Vector(vec3("value", Vector3D::ZERO))),
        "ConstantColor" => Ok(FieldValue::Color(
            color_prop(node, "value").unwrap_or(Color::ZERO),
        )),
        // ------------------------------------------------------------ combine / split ------
        "CombineScalarsToVector" => Ok(FieldValue::Vector(
            eval::combine_scalars_to_vector(scalar(0)?, scalar(1)?, scalar(2)?).as_vector(),
        )),
        "CombineScalarsToColor" => Ok(FieldValue::Color(eval::combine_scalars_to_color(
            scalar(0)?,
            scalar(1)?,
            scalar(2)?,
            scalar(3)?,
        ))),
        "SplitVectorToScalars" => {
            let (x, y, z) = eval::split_vector_to_scalars(xyz()?);
            Ok(FieldValue::Scalar(match index {
                0 => x,
                1 => y,
                _ => z,
            }))
        }
        "SplitColorToScalars" => {
            let (r, g, b, a) = eval::split_color_to_scalars(color(0)?);
            Ok(FieldValue::Scalar(match index {
                0 => r,
                1 => g,
                2 => b,
                _ => a,
            }))
        }
        // ------------------------------------------------------------ control-point maps ---
        "ControlPointMapScalarToScalar" => match prop(node, "control point map") {
            Some(NodePropertyValue::ScalarMap(map)) if map.count() >= 2 => Ok(FieldValue::Scalar(
                eval::control_point_map_scalar_to_scalar(map, scalar(0)?),
            )),
            _ => Err(VolumeError::BadProperty),
        },
        "ControlPointMapScalarToColor" => match prop(node, "control point map") {
            Some(NodePropertyValue::ColorMap(map)) if map.count() >= 2 => Ok(FieldValue::Color(
                eval::control_point_map_scalar_to_color(map, scalar(0)?),
            )),
            _ => Err(VolumeError::BadProperty),
        },
        // ------------------------------------------------------------ falloff / wave -------
        "FalloffMapping" => {
            let shape = FalloffShape::from_name(text("shape")).ok_or(VolumeError::BadProperty)?;
            Ok(FieldValue::Scalar(eval::falloff_mapping(
                scalar(0)?,
                num("range", 0.1),
                num("offset", 0.0),
                num("peak density", 1.0),
                num("base density", 0.0),
                flag("hollow", false),
                shape,
            )))
        }
        "SineWaveVectorScalar" => {
            let direction = vec3("direction", Vector3D::X);
            let wavelength = num("wavelength", 1.0);
            if wavelength == 0.0 || direction.dot(direction) == 0.0 {
                return Err(VolumeError::BadProperty);
            }
            Ok(FieldValue::Scalar(eval::sine_wave_vector_scalar(
                xyz()?,
                direction,
                num("amplitude", 1.0),
                wavelength,
                num("shift", 0.0),
                flag("cosine", false),
            )))
        }
        // ------------------------------------------------------------ referenced geometry --
        "ReferencedGeometrySDF" => {
            let q = referenced_query(node, xyz()?);
            let d = match geometry_slot(node, "geometry")? {
                GeometrySlot::CustomCallback { id } => env
                    .store
                    .signed_distance(id, q.x, q.y, q.z)
                    .ok_or(VolumeError::BadProperty)??,
                GeometrySlot::Beam(net) => net.signed_distance(q),
                GeometrySlot::GeometryGroup { paths } => {
                    let band = num("thin band limit", 0.0);
                    let band = (band != 0.0).then_some(band.abs());
                    resolver(env)?.signed_distance(paths, q, band)
                }
                GeometrySlot::Empty => return Err(VolumeError::BadProperty),
            };
            eval::apply_distance_type(d, int("distance type", 0))
                .map(FieldValue::Scalar)
                .ok_or(VolumeError::Unexpected("the distance type gives no value"))
        }
        "ReferencedCurveLength" => {
            let q = referenced_query(node, xyz()?);
            let paths = geometry_paths(node, "curve")?;
            Ok(FieldValue::Scalar(resolver(env)?.curve_length(
                paths,
                q,
                flag("normalize", false),
                flag("use param", false),
            )))
        }
        "ReferencedCurveUVW" => {
            let q = referenced_query(node, xyz()?);
            let paths = geometry_paths(node, "curve")?;
            Ok(FieldValue::Vector(
                resolver(env)?
                    .curve_uvw(paths, q, flag("normalize length", false))
                    .as_vector(),
            ))
        }
        "ReferencedSurfaceUVW" | "ReferencedBoundedSurfaceUVW" => {
            let q = referenced_query(node, xyz()?);
            let paths = geometry_paths(node, "surface")?;
            let (uvw, in_dist) = resolver(env)?.surface_uvw(
                paths,
                q,
                flag("normalize uv", true),
                num("thin band", 0.0),
            );
            Ok(if index == 0 {
                FieldValue::Vector(uvw.as_vector())
            } else {
                FieldValue::Scalar(in_dist)
            })
        }
        "ReferencedAxialDistance" => {
            let q = referenced_query(node, xyz()?);
            let paths = geometry_paths(node, "geometry")?;
            let (closest, signed) = resolver(env)?.axial_distance(
                paths,
                q,
                int("axis", 0),
                flag("perpendicular", true),
                num("thin band", 1e10),
            );
            Ok(if index == 0 {
                FieldValue::Vector(closest.as_vector())
            } else {
                FieldValue::Scalar(signed)
            })
        }
        // ------------------------------------------------------------ textures -------------
        "Texture2dScalar" | "Texture2dVector" | "Texture2dColor" | "Texture3dScalar"
        | "Texture3dVector" | "Texture3dColor" => Err(VolumeError::EvaluatorCannotBeBuilt),
        // Defensive: graph creation validates node types against the registry.
        _ => Err(VolumeError::EvaluatorCannotBeBuilt),
    }
}

/// The point a referenced-geometry node queries: the sample point mapped by the stored
/// copies of its `source tfm ref` and `target tfm ref`.
fn referenced_query(node: &GraphNode, p: Point3D) -> Point3D {
    let tfm = |name| match prop(node, name) {
        Some(NodePropertyValue::TransformRef(t)) => t.transform().copied(),
        _ => None,
    };
    let (source, target): (Option<Matrix4>, Option<Matrix4>) =
        (tfm("source tfm ref"), tfm("target tfm ref"));
    eval::referenced_point(p, source.as_ref(), target.as_ref())
}

/// The geometry slot of a node's geometry property.
fn geometry_slot<'a>(node: &'a GraphNode, name: &str) -> Result<&'a GeometrySlot, VolumeError> {
    match prop(node, name) {
        Some(NodePropertyValue::Geometry(g)) => Ok(g.slot()),
        _ => Err(VolumeError::BadProperty),
    }
}

/// The stored paths of a node's geometry property; any other slot content is unusable.
fn geometry_paths<'a>(node: &'a GraphNode, name: &str) -> Result<&'a [StoredPath], VolumeError> {
    match geometry_slot(node, name)? {
        GeometrySlot::GeometryGroup { paths } => Ok(paths),
        _ => Err(VolumeError::BadProperty),
    }
}

/// The host's geometry resolver; without one no geometry path resolves.
fn resolver<'a>(env: &ReferenceEnv<'a>) -> Result<&'a dyn GeometryResolver, VolumeError> {
    env.geometry.ok_or(VolumeError::BadProperty)
}

// ---------------------------------------------------------------- property readers ----------

fn prop<'a>(node: &'a GraphNode, name: &str) -> Option<&'a NodePropertyValue> {
    node.properties().item_by_name(name).map(|p| &p.value)
}

fn scalar_prop(node: &GraphNode, name: &str) -> Option<f64> {
    match prop(node, name)? {
        NodePropertyValue::Scalar(v) => Some(*v),
        _ => None,
    }
}

fn vector_prop(node: &GraphNode, name: &str) -> Option<Vector3D> {
    match prop(node, name)? {
        NodePropertyValue::Vector(v) => Some(*v),
        _ => None,
    }
}

fn color_prop(node: &GraphNode, name: &str) -> Option<Color> {
    match prop(node, name)? {
        NodePropertyValue::Color(v) => Some(*v),
        _ => None,
    }
}

fn bool_prop(node: &GraphNode, name: &str) -> Option<bool> {
    match prop(node, name)? {
        NodePropertyValue::Bool(v) => Some(*v),
        _ => None,
    }
}

fn int_prop(node: &GraphNode, name: &str) -> Option<i64> {
    match prop(node, name)? {
        NodePropertyValue::Int(v) => Some(*v),
        _ => None,
    }
}

fn str_prop<'a>(node: &'a GraphNode, name: &str) -> Option<&'a str> {
    match prop(node, name)? {
        NodePropertyValue::Str(s) => Some(s.as_str()),
        _ => None,
    }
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
