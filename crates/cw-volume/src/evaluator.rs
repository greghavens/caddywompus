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
//! [`ReferenceEnv`]. A non-zero `thin band limit` caps a beam network's distance at its
//! magnitude and is passed to the resolver; custom SDFs ignore it. A `distance type` outside
//! 0–2 gives NaN. Texture images are not sampled: a texture node fails with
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
            if tolerance.is_nan() || tolerance < 0.0 {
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
            Ok(FieldValue::Scalar(
                if node.node_type() == "PerlinNoiseCell" {
                    eval::perlin_noise_cell(p, &prm)
                } else {
                    eval::voronoi_noise_cell(p, &prm)
                },
            ))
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
            let band = num("thin band limit", 0.0);
            let band = (band != 0.0).then_some(band.abs());
            let d = match geometry_slot(node, "geometry")? {
                GeometrySlot::CustomCallback { id } => env
                    .store
                    .signed_distance(id, q.x, q.y, q.z)
                    .ok_or(VolumeError::BadProperty)??,
                // The band caps a beam network's distance from above.
                GeometrySlot::Beam(net) => {
                    band.map_or(net.signed_distance(q), |b| net.signed_distance(q).min(b))
                }
                GeometrySlot::GeometryGroup { paths } => {
                    resolver(env)?.signed_distance(paths, q, band)
                }
                GeometrySlot::Empty => return Err(VolumeError::BadProperty),
            };
            // A distance type outside 0–2 writes no value: the crate reports NaN.
            Ok(FieldValue::Scalar(
                eval::apply_distance_type(d, int("distance type", 0)).unwrap_or(f64::NAN),
            ))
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
    use std::sync::Arc;

    use super::*;
    use crate::properties::{BeamNetwork, ControlPointMap};
    use crate::refstore::{BoundingBoxOut, CustomSDFCallbackEventHandler, ReferenceStore};
    use crate::timeline::EditContext;
    use crate::types::GraphTypes;

    fn graph() -> Graph {
        Graph::new(GraphTypes::Primary)
    }

    fn ctx() -> EditContext {
        EditContext::editable()
    }

    fn env() -> ReferenceEnv<'static> {
        ReferenceEnv::empty()
    }

    /// Adds a node and returns its id.
    fn add(g: &mut Graph, name: &str, ty: &str) -> crate::graph::NodeId {
        g.add_node(Some(name), Some(ty), &ctx()).unwrap().id()
    }

    /// Sets a property through the gated setter.
    fn set(g: &mut Graph, id: crate::graph::NodeId, name: &str, value: NodePropertyValue) {
        g.node_by_id_mut(id)
            .unwrap()
            .properties_mut()
            .set_value(name, value, &ctx())
            .unwrap();
    }

    fn out(g: &Graph, id: crate::graph::NodeId) -> PinRef {
        g.node_by_id(id).unwrap().output_pins()[0].pin_ref(g.graph_type())
    }

    fn inp(g: &Graph, id: crate::graph::NodeId, index: usize) -> PinRef {
        g.node_by_id(id).unwrap().input_pins()[index].pin_ref(g.graph_type())
    }

    fn eval_at(g: &Graph, pin: PinRef, p: Vector3D) -> Result<FieldValue, VolumeError> {
        evaluate_pin(g, pin, p, &env())
    }

    #[test]
    fn unconnected_position_input_is_the_sample_position() {
        let mut g = graph();
        let sphere = add(&mut g, "s", "SphereSDF");
        let v = eval_at(&g, out(&g, sphere), Vector3D::new(2.0, 0.0, 0.0)).unwrap();
        assert_eq!(v.as_scalar(), Some(1.0));
        let v = eval_at(&g, out(&g, sphere), Vector3D::new(0.5, 0.0, 0.0)).unwrap();
        assert_eq!(v.as_scalar(), Some(-0.5));
    }

    #[test]
    fn connected_input_overrides_the_position() {
        let mut g = graph();
        let c = add(&mut g, "c", "ConstantVector");
        let sphere = add(&mut g, "s", "SphereSDF");
        g.connect(out(&g, c), inp(&g, sphere, 0), &ctx()).unwrap();
        let v = eval_at(&g, out(&g, sphere), Vector3D::new(2.0, 0.0, 0.0)).unwrap();
        assert_eq!(v.as_scalar(), Some(-1.0));
    }

    #[test]
    fn property_overrides_the_default() {
        let mut g = graph();
        let sphere = add(&mut g, "s", "SphereSDF");
        set(&mut g, sphere, "radius", NodePropertyValue::Scalar(3.0));
        let v = eval_at(&g, out(&g, sphere), Vector3D::new(2.0, 0.0, 0.0)).unwrap();
        assert_eq!(v.as_scalar(), Some(-1.0));
    }

    #[test]
    fn unconnected_required_input_fails() {
        let mut g = graph();
        let smin = add(&mut g, "m", "SmoothMinimum");
        let err = eval_at(&g, out(&g, smin), Vector3D::ZERO).unwrap_err();
        assert_eq!(err, VolumeError::MissingRequiredInput);
        // Multiply's scalar factor is required too.
        let c = add(&mut g, "c", "ConstantVector");
        let mul = add(&mut g, "mul", "MultiplyVector");
        g.connect(out(&g, c), inp(&g, mul, 0), &ctx()).unwrap();
        let err = eval_at(&g, out(&g, mul), Vector3D::ZERO).unwrap_err();
        assert_eq!(err, VolumeError::MissingRequiredInput);
    }

    #[test]
    fn unconnected_optional_inputs_read_their_defaults() {
        let mut g = graph();
        let combine = add(&mut g, "v", "CombineScalarsToVector");
        let v = eval_at(&g, out(&g, combine), Vector3D::ZERO).unwrap();
        assert_eq!(v.as_vector(), Some(Vector3D::ZERO));
        // ShellSDF's factors read 1: sdf 0.2, offset 0.1, inner 0.05, outer 0.02 → 0.08.
        let c = add(&mut g, "c", "ConstantScalar");
        set(&mut g, c, "value", NodePropertyValue::Scalar(0.2));
        let shell = add(&mut g, "s", "ShellSDF");
        set(&mut g, shell, "offset", NodePropertyValue::Scalar(0.1));
        set(
            &mut g,
            shell,
            "inner thickness",
            NodePropertyValue::Scalar(0.05),
        );
        set(
            &mut g,
            shell,
            "outer thickness",
            NodePropertyValue::Scalar(0.02),
        );
        g.connect(out(&g, c), inp(&g, shell, 0), &ctx()).unwrap();
        let v = eval_at(&g, out(&g, shell), Vector3D::ZERO).unwrap();
        assert!((v.as_scalar().unwrap() - 0.08).abs() < 1e-15);
    }

    #[test]
    fn function_nodes_need_a_compiling_formula() {
        let mut g = graph();
        let c = add(&mut g, "c", "ConstantScalar");
        set(&mut g, c, "value", NodePropertyValue::Scalar(5.0));
        let f = add(&mut g, "f", "FunctionScalarToScalar");
        g.connect(out(&g, c), inp(&g, f, 0), &ctx()).unwrap();
        // The fresh formula is empty: not usable.
        let err = eval_at(&g, out(&g, f), Vector3D::ZERO).unwrap_err();
        assert_eq!(err, VolumeError::BadProperty);
        set(
            &mut g,
            f,
            "function",
            NodePropertyValue::Str("x * 2".to_owned()),
        );
        let v = eval_at(&g, out(&g, f), Vector3D::ZERO).unwrap();
        assert_eq!(v.as_scalar(), Some(10.0));
        let fv = add(&mut g, "fv", "FunctionVectorToVector");
        for (name, f) in [("x", "y"), ("y", "z"), ("z", "x")] {
            set(&mut g, fv, name, NodePropertyValue::Str(f.to_owned()));
        }
        let v = eval_at(&g, out(&g, fv), Vector3D::new(1.0, 2.0, 3.0)).unwrap();
        assert_eq!(v.as_vector(), Some(Vector3D::new(2.0, 3.0, 1.0)));
    }

    #[test]
    fn control_point_maps_need_two_points() {
        let mut g = graph();
        let c = add(&mut g, "c", "ConstantScalar");
        set(&mut g, c, "value", NodePropertyValue::Scalar(0.5));
        let m = add(&mut g, "m", "ControlPointMapScalarToScalar");
        g.connect(out(&g, c), inp(&g, m, 0), &ctx()).unwrap();
        let err = eval_at(&g, out(&g, m), Vector3D::ZERO).unwrap_err();
        assert_eq!(err, VolumeError::BadProperty);
        let mut map = ControlPointMap::new();
        map.add_point(0.0, 0.0, 0, &ctx()).unwrap();
        map.add_point(1.0, 2.0, 0, &ctx()).unwrap();
        set(
            &mut g,
            m,
            "control point map",
            NodePropertyValue::ScalarMap(map),
        );
        let v = eval_at(&g, out(&g, m), Vector3D::ZERO).unwrap();
        assert_eq!(v.as_scalar(), Some(1.0));
    }

    #[test]
    fn operator_nodes_read_op_and_strengths() {
        let mut g = graph();
        let a = add(&mut g, "a", "ConstantColor");
        set(
            &mut g,
            a,
            "value",
            NodePropertyValue::Color(Color::new(2.0, 2.0, 2.0, 2.0)),
        );
        let b = add(&mut g, "b", "ConstantColor");
        set(
            &mut g,
            b,
            "value",
            NodePropertyValue::Color(Color::new(3.0, 3.0, 3.0, 3.0)),
        );
        let op = add(&mut g, "op", "BinaryOperatorColor");
        g.connect(out(&g, a), inp(&g, op, 0), &ctx()).unwrap();
        g.connect(out(&g, b), inp(&g, op, 1), &ctx()).unwrap();
        // Default: add with unit strengths.
        let v = eval_at(&g, out(&g, op), Vector3D::ZERO).unwrap();
        assert_eq!(v.as_color(), Some(Color::new(5.0, 5.0, 5.0, 5.0)));
        set(
            &mut g,
            op,
            "op",
            NodePropertyValue::Str("subtract".to_owned()),
        );
        set(&mut g, op, "strengthA", NodePropertyValue::Scalar(0.5));
        set(&mut g, op, "strengthB", NodePropertyValue::Scalar(2.0));
        let v = eval_at(&g, out(&g, op), Vector3D::ZERO).unwrap();
        assert_eq!(v.as_color(), Some(Color::new(-5.0, -5.0, -5.0, -5.0)));
    }

    #[test]
    fn sine_wave_with_zero_wavelength_is_unusable() {
        let mut g = graph();
        let w = add(&mut g, "w", "SineWaveVectorScalar");
        let v = eval_at(&g, out(&g, w), Vector3D::new(0.3, 0.0, 0.0)).unwrap();
        assert!((v.as_scalar().unwrap() - 0.9510565162951536).abs() < 1e-15);
        set(&mut g, w, "wavelength", NodePropertyValue::Scalar(0.0));
        let err = eval_at(&g, out(&g, w), Vector3D::ZERO).unwrap_err();
        assert_eq!(err, VolumeError::BadProperty);
    }

    #[test]
    fn texture_nodes_cannot_be_evaluated() {
        let mut g = graph();
        let t = add(&mut g, "t", "Texture2dScalar");
        let err = eval_at(&g, out(&g, t), Vector3D::ZERO).unwrap_err();
        assert_eq!(err, VolumeError::EvaluatorCannotBeBuilt);
    }

    #[test]
    fn split_vector_outputs_select_by_index() {
        let mut g = graph();
        let c = add(&mut g, "c", "ConstantVector");
        set(
            &mut g,
            c,
            "value",
            NodePropertyValue::Vector(Vector3D::new(1.0, 2.0, 3.0)),
        );
        let s = add(&mut g, "s", "SplitVectorToScalars");
        g.connect(out(&g, c), inp(&g, s, 0), &ctx()).unwrap();
        for (index, expected) in [(0, 1.0), (1, 2.0), (2, 3.0)] {
            let pin = g.node_by_id(s).unwrap().output_pins()[index].pin_ref(g.graph_type());
            assert_eq!(
                eval_at(&g, pin, Vector3D::ZERO).unwrap().as_scalar(),
                Some(expected)
            );
        }
        // Unconnected, the position input splits the sample point.
        let s2 = add(&mut g, "s2", "SplitVectorToScalars");
        let pin = g.node_by_id(s2).unwrap().output_pins()[2].pin_ref(g.graph_type());
        let v = eval_at(&g, pin, Vector3D::new(4.0, 5.0, 6.0)).unwrap();
        assert_eq!(v.as_scalar(), Some(6.0));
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
        assert!(eval_at(&g, pin, Vector3D::ZERO).is_err());
    }

    /// `d = x + y + z`, counting calls.
    struct SumHandler(std::sync::atomic::AtomicUsize);

    impl CustomSDFCallbackEventHandler for SumHandler {
        fn bounding_box(&self, _bbox_out: &mut BoundingBoxOut) -> bool {
            false
        }

        fn signed_distance_at(&self, x: f64, y: f64, z: f64) -> f64 {
            self.0.fetch_add(1, std::sync::atomic::Ordering::SeqCst);
            x + y + z
        }
    }

    fn geometry_mut(
        g: &mut Graph,
        id: crate::graph::NodeId,
    ) -> &mut crate::properties::GeometryProperty {
        match g
            .node_by_id_mut(id)
            .unwrap()
            .properties_mut()
            .value_mut("geometry")
            .unwrap()
        {
            NodePropertyValue::Geometry(geo) => geo,
            _ => unreachable!(),
        }
    }

    fn tfm_mut<'a>(
        g: &'a mut Graph,
        id: crate::graph::NodeId,
        name: &str,
    ) -> &'a mut crate::properties::TransformReferenceProperty {
        match g
            .node_by_id_mut(id)
            .unwrap()
            .properties_mut()
            .value_mut(name)
            .unwrap()
        {
            NodePropertyValue::TransformRef(t) => t,
            _ => unreachable!(),
        }
    }

    #[test]
    fn custom_sdf_reads_the_mapped_point_unclipped() {
        let mut store = ReferenceStore::new();
        let handler = Arc::new(SumHandler(std::sync::atomic::AtomicUsize::new(0)));
        store.register_callback("cb", handler.clone()).unwrap();
        let env = ReferenceEnv {
            store: &store,
            geometry: None,
        };
        let mut g = graph();
        let r = add(&mut g, "r", "ReferencedGeometrySDF");
        // Unset geometry is not usable.
        let err = evaluate_pin(&g, out(&g, r), Vector3D::ZERO, &env).unwrap_err();
        assert_eq!(err, VolumeError::BadProperty);
        geometry_mut(&mut g, r)
            .set_custom_sdf_callback_id(Some("cb"), &ctx())
            .unwrap();
        let at = |g: &Graph, p: Vector3D| {
            evaluate_pin(g, out(g, r), p, &env)
                .unwrap()
                .as_scalar()
                .unwrap()
        };
        assert_eq!(at(&g, Vector3D::new(1.0, 1.0, 1.0)), 3.0);
        assert_eq!(at(&g, Vector3D::new(100.0, 0.0, 0.0)), 100.0);
        // The source copy maps the point, the target copy maps it back.
        tfm_mut(&mut g, r, "source tfm ref")
            .set_value(
                Some((
                    "o1",
                    Matrix4::from_translation(Vector3D::new(1.0, 0.0, 0.0)),
                )),
                &ctx(),
            )
            .unwrap();
        assert_eq!(at(&g, Vector3D::ZERO), 1.0);
        tfm_mut(&mut g, r, "target tfm ref")
            .set_value(
                Some((
                    "o2",
                    Matrix4::from_translation(Vector3D::new(0.0, 2.0, 0.0)),
                )),
                &ctx(),
            )
            .unwrap();
        assert_eq!(at(&g, Vector3D::ZERO), -1.0);
        set(&mut g, r, "distance type", NodePropertyValue::Int(1));
        assert_eq!(at(&g, Vector3D::ZERO), 1.0);
        set(&mut g, r, "distance type", NodePropertyValue::Int(2));
        assert_eq!(at(&g, Vector3D::ZERO), 0.0);
        // A thin band limit does not change a custom SDF.
        set(&mut g, r, "thin band limit", NodePropertyValue::Scalar(0.5));
        set(&mut g, r, "distance type", NodePropertyValue::Int(0));
        assert_eq!(at(&g, Vector3D::ZERO), -1.0);
        // An id with no entry is not usable.
        geometry_mut(&mut g, r)
            .set_custom_sdf_callback_id(Some("gone"), &ctx())
            .unwrap();
        let err = evaluate_pin(&g, out(&g, r), Vector3D::ZERO, &env).unwrap_err();
        assert_eq!(err, VolumeError::BadProperty);
    }

    #[test]
    fn beam_networks_evaluate_locally() {
        let mut g = graph();
        let r = add(&mut g, "r", "ReferencedGeometrySDF");
        let net = BeamNetwork::new(
            vec![Point3D::new(0.0, 0.0, 0.0), Point3D::new(10.0, 0.0, 0.0)],
            vec![0, 1],
            vec![0.5, 0.25],
        );
        geometry_mut(&mut g, r)
            .set_beam_network(Some(&net), &ctx())
            .unwrap();
        let v = eval_at(&g, out(&g, r), Vector3D::new(5.0, 3.0, 0.0)).unwrap();
        assert!((v.as_scalar().unwrap() - 2.625).abs() < 1e-15);
        // The thin band caps the distance at |band|, whatever the band's sign; inside a beam
        // the distance stays negative.
        let net = BeamNetwork::new(
            vec![Point3D::new(0.0, 0.0, 0.0), Point3D::new(1.0, 0.0, 0.0)],
            vec![0, 1],
            vec![0.1, 0.1],
        );
        geometry_mut(&mut g, r)
            .set_beam_network(Some(&net), &ctx())
            .unwrap();
        let far = Vector3D::new(0.5, 2.0, 0.0);
        let inside = Vector3D::new(0.5, 0.05, 0.0);
        for (band, want_far) in [(0.0, 1.9), (0.5, 0.5), (-0.5, 0.5), (3.0, 1.9)] {
            set(
                &mut g,
                r,
                "thin band limit",
                NodePropertyValue::Scalar(band),
            );
            let v = eval_at(&g, out(&g, r), far).unwrap().as_scalar().unwrap();
            assert!((v - want_far).abs() < 1e-12, "band {band}: {v}");
            let v = eval_at(&g, out(&g, r), inside)
                .unwrap()
                .as_scalar()
                .unwrap();
            assert!((v + 0.05).abs() < 1e-12, "band {band}: {v}");
        }
        // A distance type outside 0–2 gives NaN.
        set(&mut g, r, "distance type", NodePropertyValue::Int(5));
        assert!(
            eval_at(&g, out(&g, r), far)
                .unwrap()
                .as_scalar()
                .unwrap()
                .is_nan()
        );
    }
}
