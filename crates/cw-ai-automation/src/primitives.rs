//! The Create primitives built from a sketch and an extrude (§4.3): `box` and `cylinder`.
//!
//! Each reads its `object` fields, finds the sketch plane through the base centre normal
//! to the height direction (a standard origin plane when the centre lies on it and the
//! direction is along its normal, otherwise a construction plane at the start of a
//! construction line in a helper sketch), sketches the profile there, constrains it,
//! extrudes it as a new body by the height expression and finally adds the driving
//! dimensions that carry the size expressions.
//!
//! Size and point strings are read in internal units: `"3cm"` and `"30 mm"` are 3, a bare
//! `"3"` is 3 cm.

use serde_json::{Map, Value, json};

use cw_design::construction::OriginItem;
use cw_design::sketch_geometry::{SketchConstraint, SketchDimensionInput, SketchPointRef};
use cw_design::{Design, EntryKey, ValueInput};

use crate::server::failure_object;
use crate::tokens::TokenCache;

/// The extrude operation a primitive uses: a new body (API value).
const NEW_BODY_OPERATION: i32 = 3;
/// The smallest size a box or cylinder dimension takes (cm).
const MIN_DIMENSION_CM: f64 = 0.001;
/// The largest size a box or cylinder dimension takes (cm).
const MAX_DIMENSION_CM: f64 = 1000.0;
/// A base-centre coordinate this close to 0 lies on an origin plane (cm).
const ON_PLANE_TOLERANCE: f64 = 1e-6;
/// A direction component at least this large points along an axis.
const AXIS_ALIGNMENT: f64 = 0.99985;

type V3 = [f64; 3];

fn add(a: V3, b: V3) -> V3 {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

fn scale(a: V3, s: f64) -> V3 {
    [a[0] * s, a[1] * s, a[2] * s]
}

fn dot(a: V3, b: V3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn cross(a: V3, b: V3) -> V3 {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

/// `Vector3D.normalize`: `None` for a zero vector.
fn normalize(a: V3) -> Option<V3> {
    let length = dot(a, a).sqrt();
    (length > 0.0).then(|| scale(a, 1.0 / length))
}

/// `Vector3D.isPerpendicularTo` with the default angular tolerance.
fn is_perpendicular(a: V3, b: V3) -> bool {
    let (la, lb) = (dot(a, a).sqrt(), dot(b, b).sqrt());
    if la == 0.0 || lb == 0.0 {
        return false;
    }
    (dot(a, b) / (la * lb)).abs() <= 1e-10
}

/// A point field: three numbers (cm) or three expression strings with units (§4.1).
fn parse_point(design: &Design, object: &Value, key: &str) -> Result<V3, String> {
    let Some(items) = object
        .get(key)
        .and_then(Value::as_array)
        .filter(|a| a.len() == 3)
    else {
        return Err(format!(
            "{key} needs three numbers in cm or three length expressions with units"
        ));
    };
    let mut out = [0.0; 3];
    for (k, item) in items.iter().enumerate() {
        out[k] = if let Some(n) = item.as_f64() {
            n
        } else if let Some(text) = item.as_str() {
            design
                .evaluate_expression(text, cw_units::INTERNAL_UNITS)
                .map_err(|_| format!("{key}[{k}] is not a valid length expression"))?
        } else {
            return Err(format!(
                "{key}[{k}] must be a number in cm or a length expression with units"
            ));
        };
    }
    Ok(out)
}

/// A direction field: three numbers, not all zero; the result is normalized.
fn parse_direction(object: &Value, key: &str) -> Result<V3, String> {
    let Some(items) = object
        .get(key)
        .and_then(Value::as_array)
        .filter(|a| a.len() == 3)
    else {
        return Err(format!("{key} needs three numbers"));
    };
    let mut out = [0.0; 3];
    for (k, item) in items.iter().enumerate() {
        out[k] = item
            .as_f64()
            .ok_or_else(|| format!("the components of {key} must be numbers"))?;
    }
    if out.iter().all(|c| c.abs() < 1e-10) {
        return Err(format!("{key} must not be the zero vector"));
    }
    Ok(normalize(out).unwrap_or(out))
}

/// The range check of a size: from 0.001 cm to 1000 cm.
fn size_in_range(value: f64, name: &str) -> Result<(), String> {
    if value < MIN_DIMENSION_CM {
        return Err(format!(
            "{name} ({value} cm) is smaller than the smallest size allowed ({MIN_DIMENSION_CM} cm)"
        ));
    }
    if value > MAX_DIMENSION_CM {
        return Err(format!(
            "{name} ({value} cm) is larger than the largest size allowed ({MAX_DIMENSION_CM} cm)"
        ));
    }
    Ok(())
}

/// The range check of a radius: not negative.
fn radius_in_range(value: f64, name: &str) -> Result<(), String> {
    if value < 0.0 {
        return Err(format!("{name} ({value} cm) must not be negative"));
    }
    Ok(())
}

/// A size field: an expression string evaluated in internal units, checked, and kept as
/// the expression; absent or null, the default value and `"<default> cm"`.
fn parse_size(
    design: &Design,
    object: &Value,
    name: &str,
    default: f64,
    check: fn(f64, &str) -> Result<(), String>,
) -> Result<(f64, String), String> {
    match object.get(name) {
        None | Some(Value::Null) => Ok((default, format!("{default} cm"))),
        Some(Value::String(text)) => {
            if text.is_empty() {
                return Err(format!("{name} must not be empty"));
            }
            let value = design
                .evaluate_expression(text, cw_units::INTERNAL_UNITS)
                .map_err(|_| format!("{name} has units that do not fit a length: {text}"))?;
            check(value, name)?;
            Ok((value, text.clone()))
        }
        Some(_) => Err(format!("{name} must be a string")),
    }
}

/// The in-plane directions of a box (length, width) for a height direction and the
/// optional hints (§4.3): the hint (length first, then width, otherwise a perpendicular
/// of the height) is projected onto the plane normal to the height when it is not
/// already in it.
fn plane_vectors(height: V3, length: Option<V3>, width: Option<V3>) -> Result<(V3, V3), String> {
    let hint = match (length, width) {
        (Some(l), _) => l,
        (None, Some(w)) => w,
        (None, None) => {
            let reference = if height[0].abs() >= 0.9 {
                [0.0, 1.0, 0.0]
            } else {
                [1.0, 0.0, 0.0]
            };
            normalize(cross(height, reference))
                .ok_or("no direction perpendicular to the height direction")?
        }
    };
    let mut p = normalize(hint).ok_or("the direction hint is the zero vector")?;
    if !is_perpendicular(p, height) {
        let n = normalize(height).ok_or("the height direction is the zero vector")?;
        p = normalize(add(p, scale(n, -dot(p, n))))
            .ok_or("the direction hint is parallel to the height direction")?;
    }
    if length.is_some() {
        let v = normalize(cross(height, p)).ok_or("no second in-plane direction")?;
        Ok((p, v))
    } else {
        let u = normalize(cross(p, height)).ok_or("no second in-plane direction")?;
        Ok((u, p))
    }
}

/// The origin plane the base centre lies on with the direction along its normal.
fn standard_plane(center: V3, direction: V3) -> Option<OriginItem> {
    let candidates = [
        (2, OriginItem::XyPlane),
        (1, OriginItem::XzPlane),
        (0, OriginItem::YzPlane),
    ];
    candidates.into_iter().find_map(|(axis, item)| {
        (center[axis].abs() < ON_PLANE_TOLERANCE && direction[axis].abs() > AXIS_ALIGNMENT)
            .then_some(item)
    })
}

/// The sketch plane of a primitive: the standard origin plane, or a construction plane
/// at distance 0 along a construction line from the centre in the direction, sketched
/// on the origin plane most nearly normal to the direction.
fn sketch_plane(
    design: &mut Design,
    center: V3,
    direction: V3,
) -> Result<cw_design::construction::ConstructionKey, String> {
    let root = design.root_component_key();
    if let Some(item) = standard_plane(center, direction) {
        return design
            .origin_construction(root, item)
            .map_err(|e| e.to_string());
    }
    let failed = || "the construction plane at the base centre could not be made".to_owned();
    let n = normalize(direction).ok_or_else(failed)?;
    let item = if n[2].abs() > AXIS_ALIGNMENT {
        OriginItem::XyPlane
    } else if n[1].abs() > AXIS_ALIGNMENT {
        OriginItem::XzPlane
    } else if n[0].abs() > AXIS_ALIGNMENT {
        OriginItem::YzPlane
    } else {
        OriginItem::XyPlane
    };
    let path_plane = design
        .origin_construction(root, item)
        .map_err(|_| failed())?;
    let sketch = design
        .add_sketch_on_plane(None, &path_plane)
        .map_err(|_| failed())?;
    let start = design
        .sketch_model_to_sketch(sketch, center)
        .map_err(|_| failed())?;
    let end = design
        .sketch_model_to_sketch(sketch, add(center, n))
        .map_err(|_| failed())?;
    let line = design
        .add_sketch_line(sketch, start, end)
        .map_err(|_| failed())?;
    design
        .set_sketch_curve_construction(sketch, line, true)
        .map_err(|_| failed())?;
    let path = design
        .sketch_curve_entity(sketch, line)
        .map_err(|_| failed())?;
    let mut input = design
        .create_construction_plane_input(root, None)
        .map_err(|_| failed())?;
    input
        .set_by_distance_on_path(design, &path, &ValueInput::Real(0.0))
        .map_err(|_| failed())?;
    design.add_construction_plane(&input).map_err(|_| failed())
}

/// A model direction seen in the sketch's X-Y plane, normalized.
fn sketch_direction(
    design: &Design,
    sketch: EntryKey,
    center: V3,
    direction: V3,
    name: &str,
) -> Result<[f64; 2], String> {
    let a = design
        .sketch_model_to_sketch(sketch, center)
        .map_err(|e| e.to_string())?;
    let b = design
        .sketch_model_to_sketch(sketch, add(center, direction))
        .map_err(|e| e.to_string())?;
    let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
    let length = (dx * dx + dy * dy).sqrt();
    if length < 1e-10 {
        return Err(format!(
            "the {name} direction has no extent in the sketch plane"
        ));
    }
    Ok([dx / length, dy / length])
}

/// The result of a created primitive: the extrude's name and token, and the name of its
/// first body when it has one.
fn primitive_result(
    design: &Design,
    kind: &str,
    extrude: EntryKey,
    tokens: &mut TokenCache,
) -> Value {
    let name = design.entry_name(extrude).unwrap_or_default();
    let mut result = Map::new();
    result.insert("success".to_owned(), json!(true));
    result.insert(
        "message".to_owned(),
        json!(format!("{kind} '{name}' was created")),
    );
    result.insert("featureName".to_owned(), json!(name));
    if let Some(token) = design.entity_token(extrude) {
        result.insert("entityToken".to_owned(), json!(tokens.encode(&token)));
    }
    if let Some(body) = design
        .feature_bodies(extrude)
        .ok()
        .and_then(|b| b.first().copied())
        && let Ok(body_name) = design.body_name(body)
    {
        result.insert("bodyName".to_owned(), json!(body_name));
    }
    Value::Object(result)
}

struct BoxConfig {
    center: V3,
    height_direction: V3,
    length_direction: Option<V3>,
    width_direction: Option<V3>,
    length: (f64, String),
    width: (f64, String),
    height: (f64, String),
}

fn box_config(design: &Design, object: &Value) -> Result<BoxConfig, String> {
    let center = if object.get("baseCenter").is_some() {
        parse_point(design, object, "baseCenter")?
    } else {
        [0.0; 3]
    };
    let height_direction = if object.get("heightDirection").is_some() {
        parse_direction(object, "heightDirection")?
    } else {
        [0.0, 0.0, 1.0]
    };
    // Both hints given: the length direction wins.
    let (length_direction, width_direction) = if object.get("lengthDirection").is_some() {
        (Some(parse_direction(object, "lengthDirection")?), None)
    } else if object.get("widthDirection").is_some() {
        (None, Some(parse_direction(object, "widthDirection")?))
    } else {
        (None, None)
    };
    Ok(BoxConfig {
        center,
        height_direction,
        length_direction,
        width_direction,
        length: parse_size(design, object, "length", 5.0, size_in_range)?,
        width: parse_size(design, object, "width", 5.0, size_in_range)?,
        height: parse_size(design, object, "height", 3.0, size_in_range)?,
    })
}

/// The rectangle of a box in its sketch: four lines around the centre, joined end to
/// start, opposite sides parallel and the first two sides perpendicular. A constraint
/// the sketch refuses leaves the rectangle as drawn.
fn rectangle(
    design: &mut Design,
    sketch: EntryKey,
    config: &BoxConfig,
    u: V3,
    v: V3,
) -> Result<(), String> {
    let c = design
        .sketch_model_to_sketch(sketch, config.center)
        .map_err(|e| e.to_string())?;
    let l = sketch_direction(design, sketch, config.center, u, "length")?;
    let w = sketch_direction(design, sketch, config.center, v, "width")?;
    let (half_l, half_w) = (config.length.0 * 0.5, config.width.0 * 0.5);
    let signs = [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)];
    let corners: Vec<V3> = signs
        .iter()
        .map(|(sx, sy)| {
            [
                c[0] + w[0] * sy * half_w + l[0] * sx * half_l,
                c[1] + w[1] * sy * half_w + l[1] * sx * half_l,
                0.0,
            ]
        })
        .collect();
    for k in 0..4 {
        design
            .add_sketch_line(sketch, corners[k], corners[(k + 1) % 4])
            .map_err(|_| "a rectangle edge could not be drawn".to_owned())?;
    }
    let constraints = [
        SketchConstraint::CoincidentPoints(SketchPointRef::End(0), SketchPointRef::Start(1)),
        SketchConstraint::CoincidentPoints(SketchPointRef::End(1), SketchPointRef::Start(2)),
        SketchConstraint::CoincidentPoints(SketchPointRef::End(2), SketchPointRef::Start(3)),
        SketchConstraint::CoincidentPoints(SketchPointRef::End(3), SketchPointRef::Start(0)),
        SketchConstraint::Parallel(0, 2),
        SketchConstraint::Parallel(3, 1),
        SketchConstraint::Perpendicular(0, 1),
    ];
    for constraint in constraints {
        // A refused constraint is not an error of the primitive.
        let _ = design.add_sketch_constraint(sketch, constraint);
    }
    Ok(())
}

/// A driving dimension carrying a size expression; when the expression does not fit the
/// dimension, the dimension keeps its measured value.
fn size_dimension(
    design: &mut Design,
    sketch: EntryKey,
    dimension: SketchDimensionInput,
    expression: &str,
    value: f64,
) -> Result<(), ()> {
    if design
        .add_sketch_dimension_between(sketch, dimension, expression)
        .is_ok()
    {
        return Ok(());
    }
    design
        .add_sketch_dimension_between(sketch, dimension, &format!("{value} cm"))
        .map(|_| ())
        .map_err(|_| ())
}

fn build_box(design: &mut Design, config: &BoxConfig) -> Result<EntryKey, String> {
    let (u, v) = plane_vectors(
        config.height_direction,
        config.length_direction,
        config.width_direction,
    )?;
    let plane = sketch_plane(design, config.center, config.height_direction)?;
    let sketch = design
        .add_sketch_on_plane(None, &plane)
        .map_err(|_| "the sketch on the base plane could not be made".to_owned())?;
    rectangle(design, sketch, config, u, v)?;
    if design.sketch_profile_count(sketch).unwrap_or(0) == 0 {
        return Err("the rectangle has no profile".to_owned());
    }
    let extrude = design
        .add_extrude_simple(sketch, 0, &config.height.1, NEW_BODY_OPERATION)
        .map_err(|_| "the extrude could not be made".to_owned())?;
    let text = design
        .sketch_plane_frame(sketch)
        .map(|f| f.origin)
        .unwrap_or([0.0; 3]);
    size_dimension(
        design,
        sketch,
        SketchDimensionInput::Offset {
            line: 0,
            other: 2,
            text,
        },
        &config.width.1,
        config.width.0,
    )
    .map_err(|()| "the width dimension between the bottom and top sides could not be made")?;
    size_dimension(
        design,
        sketch,
        SketchDimensionInput::Offset {
            line: 3,
            other: 1,
            text,
        },
        &config.length.1,
        config.length.0,
    )
    .map_err(|()| "the length dimension between the left and right sides could not be made")?;
    Ok(extrude)
}

/// `featureType: "box"` (§4.3).
pub fn create_box(design: &mut Design, object: &Value, tokens: &mut TokenCache) -> Value {
    let config = match box_config(design, object) {
        Ok(c) => c,
        Err(e) => return failure_object(e),
    };
    match build_box(design, &config) {
        Ok(extrude) => primitive_result(design, "Box primitive", extrude, tokens),
        Err(e) => failure_object(format!("the box could not be created: {e}")),
    }
}

struct CylinderConfig {
    center: V3,
    orientation: V3,
    radius: (f64, String),
    height: (f64, String),
}

fn cylinder_config(design: &Design, object: &Value) -> Result<CylinderConfig, String> {
    let center = if object.get("baseCenter").is_some() {
        parse_point(design, object, "baseCenter")?
    } else {
        [0.0; 3]
    };
    let orientation = if object.get("orientation").is_some() {
        parse_direction(object, "orientation")?
    } else {
        [0.0, 0.0, 1.0]
    };
    Ok(CylinderConfig {
        center,
        orientation,
        radius: parse_size(design, object, "radius", 3.0, radius_in_range)?,
        height: parse_size(design, object, "height", 5.0, size_in_range)?,
    })
}

fn build_cylinder(design: &mut Design, config: &CylinderConfig) -> Result<EntryKey, String> {
    let plane = sketch_plane(design, config.center, config.orientation)?;
    let sketch = design
        .add_sketch_on_plane(None, &plane)
        .map_err(|_| "the sketch on the base plane could not be made".to_owned())?;
    let center = design
        .sketch_model_to_sketch(sketch, config.center)
        .map_err(|e| e.to_string())?;
    let circle = design
        .add_sketch_circle(sketch, center, config.radius.0)
        .map_err(|_| "the circle could not be drawn".to_owned())?;
    // A centre on the sketch origin is anchored to it; a refused anchor is not an error.
    if dot(center, center).sqrt() < 1e-6 {
        let _ = design.add_sketch_constraint(
            sketch,
            SketchConstraint::CoincidentPoints(
                SketchPointRef::Center(circle),
                SketchPointRef::Origin,
            ),
        );
    }
    if design.sketch_profile_count(sketch).unwrap_or(0) == 0 {
        return Err("the circle has no profile".to_owned());
    }
    let extrude = design
        .add_extrude_simple(sketch, 0, &config.height.1, NEW_BODY_OPERATION)
        .map_err(|_| "the extrude could not be made".to_owned())?;
    let text = [center[0] + config.radius.0, center[1], center[2]];
    size_dimension(
        design,
        sketch,
        SketchDimensionInput::Diameter {
            curve: circle,
            text,
        },
        &format!("({}) * 2", config.radius.1),
        config.radius.0 * 2.0,
    )
    .map_err(|()| "the diameter dimension of the circle could not be made")?;
    Ok(extrude)
}

/// `featureType: "cylinder"` (§4.3).
pub fn create_cylinder(design: &mut Design, object: &Value, tokens: &mut TokenCache) -> Value {
    let config = match cylinder_config(design, object) {
        Ok(c) => c,
        Err(e) => return failure_object(e),
    };
    match build_cylinder(design, &config) {
        Ok(extrude) => primitive_result(design, "Cylinder primitive", extrude, tokens),
        Err(e) => failure_object(format!("the cylinder could not be created: {e}")),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use cw_design::NewDesignOptions;

    fn timeline(design: &Design) -> Vec<String> {
        let count = design.timeline_count().expect("count");
        (0..count)
            .filter_map(|i| design.timeline_item(i).ok().flatten())
            .map(|k| design.entry_name(k).expect("name"))
            .collect()
    }

    fn expressions(design: &Design, entry: &str) -> Vec<String> {
        let key = (0..design.timeline_count().expect("count"))
            .filter_map(|i| design.timeline_item(i).ok().flatten())
            .find(|k| design.entry_name(*k).as_deref() == Ok(entry))
            .expect("entry");
        design
            .entry_parameters(key)
            .into_iter()
            .map(|p| design.parameter_expression(p).expect("expression"))
            .collect()
    }

    #[test]
    fn a_default_box_is_a_sketch_on_xy_and_an_extrude_of_three_cm() {
        let mut design = Design::new(NewDesignOptions::default());
        let mut tokens = TokenCache::new();
        let value = create_box(&mut design, &json!({}), &mut tokens);
        assert_eq!(value["success"], true, "{value}");
        assert_eq!(value["featureName"], "Extrude1");
        assert_eq!(value["bodyName"], "Body1");
        assert!(value["entityToken"].as_u64().is_some());
        assert_eq!(timeline(&design), ["Sketch1", "Extrude1"]);
        assert_eq!(expressions(&design, "Extrude1")[0], "3 cm");
        assert_eq!(expressions(&design, "Sketch1"), ["5 cm", "5 cm"]);
    }

    #[test]
    fn changing_a_box_width_resizes_its_rectangle_and_keeps_it_closed() {
        let mut design = Design::new(NewDesignOptions::default());
        let mut tokens = TokenCache::new();
        let value = create_box(
            &mut design,
            &json!({"length": "4cm", "width": "2cm", "height": "1cm"}),
            &mut tokens,
        );
        assert_eq!(value["success"], true, "{value}");
        let sketch = (0..design.timeline_count().expect("count"))
            .filter_map(|i| design.timeline_item(i).ok().flatten())
            .find(|k| design.entry_name(*k).as_deref() == Ok("Sketch1"))
            .expect("sketch");
        let ends = |design: &Design| -> Vec<([f64; 3], [f64; 3])> {
            (0..4)
                .map(
                    |k| match design.sketch_curve_entity(sketch, k).expect("side") {
                        cw_design::construction::ConstructionEntity::SketchCurve(c) => {
                            match c.curve {
                                cw_design::construction::CurveGeometry::Line { start, end } => {
                                    (start, end)
                                }
                                other => panic!("not a line: {other:?}"),
                            }
                        }
                        other => panic!("not a sketch curve: {other:?}"),
                    },
                )
                .collect()
        };
        let len = |(a, b): ([f64; 3], [f64; 3])| {
            ((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2) + (a[2] - b[2]).powi(2)).sqrt()
        };
        let before: Vec<f64> = ends(&design).into_iter().map(len).collect();
        let width = design.entry_parameters(sketch)[0];
        design
            .set_parameter_expression(width, "3 cm")
            .expect("new width");
        let sides = ends(&design);
        let after: Vec<f64> = sides.iter().copied().map(len).collect();
        // Two opposite sides took the new width; the other two kept their length.
        assert_eq!(after.iter().filter(|l| (**l - 3.0).abs() < 1e-9).count(), 2);
        assert_eq!(
            before
                .iter()
                .zip(&after)
                .filter(|(b, a)| (*b - *a).abs() < 1e-9)
                .count(),
            2
        );
        for k in 0..4 {
            let (_, end) = sides[k];
            let (start, _) = sides[(k + 1) % 4];
            assert!(len((end, start)) < 1e-9, "corner {k} opened");
        }
    }

    #[test]
    fn a_box_off_the_origin_planes_sketches_on_a_plane_along_a_construction_line() {
        let mut design = Design::new(NewDesignOptions::default());
        let mut tokens = TokenCache::new();
        let value = create_box(
            &mut design,
            &json!({"baseCenter": [0, 0, 2], "length": "4cm", "width": "2 cm", "height": "1cm"}),
            &mut tokens,
        );
        assert_eq!(value["success"], true, "{value}");
        let names = timeline(&design);
        assert_eq!(names.len(), 4, "{names:?}");
        assert_eq!(names[0], "Sketch1");
        assert_eq!(names[2], "Sketch2");
        assert_eq!(names[3], "Extrude1");
        assert_eq!(expressions(&design, "Sketch2"), ["2 cm", "4 cm"]);
    }

    #[test]
    fn box_sizes_outside_the_range_are_refused_before_anything_is_made() {
        let mut design = Design::new(NewDesignOptions::default());
        let mut tokens = TokenCache::new();
        let value = create_box(&mut design, &json!({"height": "20 m"}), &mut tokens);
        assert_eq!(value["success"], false);
        assert_eq!(design.timeline_count(), Ok(0));
        let value = create_box(&mut design, &json!({"length": 5}), &mut tokens);
        assert_eq!(value["success"], false);
        let value = create_box(
            &mut design,
            &json!({"heightDirection": [0, 0, 0]}),
            &mut tokens,
        );
        assert_eq!(value["success"], false);
    }

    #[test]
    fn a_cylinder_carries_its_radius_expression_in_a_diameter_dimension() {
        let mut design = Design::new(NewDesignOptions::default());
        let mut tokens = TokenCache::new();
        let value = create_cylinder(
            &mut design,
            &json!({"radius": "3cm", "height": "5cm"}),
            &mut tokens,
        );
        assert_eq!(value["success"], true, "{value}");
        assert_eq!(value["featureName"], "Extrude1");
        assert_eq!(timeline(&design), ["Sketch1", "Extrude1"]);
        assert_eq!(expressions(&design, "Extrude1")[0], "5 cm");
        assert_eq!(expressions(&design, "Sketch1"), ["( 3 cm ) * 2"]);
    }

    #[test]
    fn orthogonal_vectors_follow_the_hint_rules() {
        let z = [0.0, 0.0, 1.0];
        // No hint: the perpendicular of +Z with +X, then u = p × h.
        let (u, v) = plane_vectors(z, None, None).expect("vectors");
        assert_eq!(v, [0.0, 1.0, 0.0]);
        assert_eq!(u, [1.0, 0.0, 0.0]);
        // A length hint out of plane is projected; v = h × u.
        let (u, v) = plane_vectors(z, Some([1.0, 0.0, 1.0]), None).expect("vectors");
        assert!((u[0] - 1.0).abs() < 1e-12 && u[2].abs() < 1e-12);
        assert!((v[1] - 1.0).abs() < 1e-12);
        assert_eq!(
            standard_plane([1.0, 1.0, 0.0], z),
            Some(OriginItem::XyPlane)
        );
        assert_eq!(standard_plane([0.0, 0.0, 1.0], z), None);
    }
}
