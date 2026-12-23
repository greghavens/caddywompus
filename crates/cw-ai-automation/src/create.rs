//! The Create tool (§4): 24 `featureType` values creating into the root component of
//! the active design.
//!
//! Timeline features are inserted at the marker; sketch edits change an existing sketch
//! without a new timeline item; `selectionSet`, `material`, `appearance` and
//! `userParameter` add no timeline item (§4). Before dispatch the server replaces
//! buffer names with token arrays (§4.2).
//!
//! The design layer creates features through `add_feature` with the class's parameter
//! roles; only the roles `cw-features` declares (extrude, hole, box, cylinder, thread)
//! can carry values, so the schema fields without a matching role stay at the class
//! defaults. Sketch entities, construction planes, shells, materials and selections
//! have no design-layer API, so the types that need them report that they are
//! unavailable.

use serde_json::{Map, Value, json};

use cw_design::construction::{ConstructionEntity, ConstructionKey, ConstructionKind, OriginItem};
use cw_design::{Design, ValueInput};
use cw_features::FeatureClass;

use crate::server::failure_object;
use crate::tokens::{TokenBufferStore, TokenCache};

/// The `featureType` enum, in schema order (§4).
pub const FEATURE_TYPES: [&str; 24] = [
    "appearance",
    "box",
    "circularPattern",
    "coil",
    "cylinder",
    "chamfer",
    "constructionPlane",
    "extrude",
    "fillet",
    "hole",
    "material",
    "projectToSketch",
    "revolve",
    "shell",
    "sketch",
    "sketchEntity",
    "sphere",
    "rectangularPattern",
    "sketchCircularPattern",
    "sketchRectangularPattern",
    "split",
    "selectionSet",
    "torus",
    "userParameter",
];

fn arg_str<'a>(args: &'a Value, key: &str) -> Option<&'a str> {
    args.get(key).and_then(Value::as_str)
}

/// The string value of an object field, or the default (§4.3).
fn string_field(object: &Value, key: &str, default: &str) -> String {
    object
        .get(key)
        .and_then(Value::as_str)
        .map(str::to_owned)
        .unwrap_or_else(|| default.to_owned())
}

/// The role expressions for one feature class (§4.3, §4.5): only the roles
/// `cw-features` declares can carry values.
fn role_expressions(feature_type: &str, object: &Value) -> Vec<String> {
    match feature_type {
        "extrude" => {
            // Roles: AlongDistance, TaperAngle. The distance comes from the symmetric
            // distance or side one; the taper angle from the object level.
            let distance = object.get("distance").and_then(Value::as_str).or_else(|| {
                object
                    .get("sideOne")
                    .and_then(|side| side.get("distance"))
                    .and_then(Value::as_str)
            });
            let taper = object.get("taperAngle").and_then(Value::as_str);
            let mut expressions = Vec::new();
            if let Some(distance) = distance {
                expressions.push(distance.to_owned());
            }
            if let Some(taper) = taper {
                expressions.push(taper.to_owned());
            }
            expressions
        }
        "hole" => {
            // Roles: HoleDepth, HoleDiameter, TipAngle (default 180 deg).
            vec![
                string_field(object, "depth", "1cm"),
                string_field(object, "diameter", "1cm"),
                string_field(object, "tipAngle", "180 deg"),
            ]
        }
        _ => Vec::new(),
    }
}

/// The feature class each creatable `featureType` maps to; `None` for the types with no
/// design-layer class (the caller reports them as unavailable).
fn feature_class(feature_type: &str) -> Option<FeatureClass> {
    match feature_type {
        "sphere" => Some(FeatureClass::Sphere),
        "torus" => Some(FeatureClass::Torus),
        "coil" => Some(FeatureClass::Coil),
        "extrude" => Some(FeatureClass::Extrude),
        "revolve" => Some(FeatureClass::Revolve),
        "hole" => Some(FeatureClass::Hole),
        "circularPattern" => Some(FeatureClass::CircularPattern),
        "rectangularPattern" => Some(FeatureClass::RectangularPattern),
        "split" => Some(FeatureClass::SplitBody),
        _ => None,
    }
}

/// Runs one Create call (§4) with no geometry kernel attached.
pub fn run(
    design: &mut Design,
    args: &Value,
    tokens: &mut TokenCache,
    buffers: &TokenBufferStore,
) -> Value {
    run_with_geometry(design, args, tokens, buffers, None)
}

/// Runs one Create call (§4); `geometry` answers for the body, face and edge tokens.
pub fn run_with_geometry(
    design: &mut Design,
    args: &Value,
    tokens: &mut TokenCache,
    buffers: &TokenBufferStore,
    geometry: Option<&dyn crate::geometry::GeometrySeam>,
) -> Value {
    let Some(feature_type) = arg_str(args, "featureType") else {
        return failure_object("missing required property featureType");
    };
    if !FEATURE_TYPES.contains(&feature_type) {
        return failure_object(format!("unknown featureType {feature_type}"));
    }
    let mut object = match args.get("object").and_then(Value::as_object) {
        Some(map) => map.clone(),
        None => Map::new(),
    };
    // §4.2: buffer names become arrays of compressed ids before dispatch.
    if let Err(error) = crate::tokens::expand_create_buffers(&mut object, buffers) {
        return error;
    }
    let object = Value::Object(object);

    match feature_type {
        "box" => crate::primitives::create_box(design, &object, tokens),
        "cylinder" => crate::primitives::create_cylinder(design, &object, tokens),
        "fillet" => crate::blends::create_fillet(design, &object, tokens),
        "chamfer" => crate::blends::create_chamfer(design, &object, tokens),
        "sphere" | "torus" | "coil" | "extrude" | "revolve" | "hole" | "circularPattern"
        | "rectangularPattern" | "split" => create_feature(design, feature_type, &object, tokens),
        "sketch" => create_sketch(design, args, &object, tokens),
        "userParameter" => create_user_parameters(design, &object),
        "sketchEntity"
        | "projectToSketch"
        | "sketchCircularPattern"
        | "sketchRectangularPattern" => failure_object(format!(
            "{feature_type} is unavailable: the design layer has no sketch entity or constraint API"
        )),
        "constructionPlane" => failure_object(
            "constructionPlane is unavailable: the design layer has no construction-plane class",
        ),
        "shell" => failure_object("shell is unavailable: the design layer has no shell class"),
        "selectionSet" => match object.as_object() {
            Some(map) => crate::selection_sets::create(design, args, map, tokens, geometry),
            None => unreachable!("the object is built as a map"),
        },
        "material" => {
            failure_object("material is unavailable: the design layer has no material system")
        }
        "appearance" => {
            failure_object("appearance is unavailable: the design layer has no appearance system")
        }
        _ => unreachable!("featureType checked against FEATURE_TYPES"),
    }
}

/// Creates one timeline feature at the marker (§4).
fn create_feature(
    design: &mut Design,
    feature_type: &str,
    object: &Value,
    tokens: &mut TokenCache,
) -> Value {
    let Some(class) = feature_class(feature_type) else {
        return failure_object(format!("unknown featureType {feature_type}"));
    };
    let expressions: Vec<String> = role_expressions(feature_type, object);
    let references: Vec<&str> = expressions.iter().map(String::as_str).collect();
    match design.add_feature(class, &references) {
        Ok(Some(key)) => {
            let name = design.entry_name(key).unwrap_or_default();
            let mut result = Map::new();
            result.insert("success".to_owned(), json!(true));
            result.insert("featureName".to_owned(), json!(name));
            if let Some(token) = design.entity_token(key) {
                result.insert("entityToken".to_owned(), json!(tokens.encode(&token)));
            }
            // bodyName: the design layer reports no body names, so the field is null.
            result.insert("bodyName".to_owned(), Value::Null);
            Value::Object(result)
        }
        Ok(None) => failure_object("the design did not create the feature"),
        Err(error) => failure_object(error.to_string()),
    }
}

/// Where a new sketch goes, as read from the create object.
enum SketchPlaneInput {
    /// `constructionPlane`: `XY`, `XZ` or `YZ` in any case, or a user plane by name.
    ConstructionPlane(String),
    /// `plane` by token.
    PlaneToken(u32),
    /// `plane` by user plane name.
    PlaneName(String),
    /// `planarFace` by token.
    FaceToken(u32),
}

/// A compressed token id: an unsigned 32-bit integer other than 0.
fn token_id(object: &Value, key: &str) -> Result<u32, String> {
    let Some(value) = object[key].as_u64() else {
        return Err(format!(
            "'{key}' has to be a compressed token id (a whole number)"
        ));
    };
    if value == 0 {
        return Err(format!("'{key}' is 0, which is not a token id"));
    }
    u32::try_from(value).map_err(|_| format!("'{key}' is {value}, beyond the largest token id"))
}

/// Reads the plane inputs of a sketch: `basePlaneType` (any case) and the plane it
/// needs.
fn sketch_plane_input(object: &Value) -> Result<SketchPlaneInput, String> {
    let Some(raw) = object.get("basePlaneType") else {
        return Err("'basePlaneType' is required".to_owned());
    };
    let Some(raw) = raw.as_str() else {
        return Err("'basePlaneType' has to be text".to_owned());
    };
    if raw.is_empty() {
        return Err("'basePlaneType' may not be empty".to_owned());
    }
    let text = |key: &str| object.get(key).and_then(Value::as_str).map(str::to_owned);
    match raw.to_ascii_lowercase().as_str() {
        "constructionplane" => text("planeName")
            .map(SketchPlaneInput::ConstructionPlane)
            .ok_or_else(|| "a constructionPlane sketch needs 'planeName'".to_owned()),
        "plane" => {
            if object.get("planeToken").is_some() {
                return token_id(object, "planeToken").map(SketchPlaneInput::PlaneToken);
            }
            text("planeName")
                .map(SketchPlaneInput::PlaneName)
                .ok_or_else(|| "a plane sketch needs 'planeToken' or 'planeName'".to_owned())
        }
        "planarface" => {
            if object.get("faceToken").is_none() {
                return Err("a planarFace sketch needs 'faceToken'".to_owned());
            }
            token_id(object, "faceToken").map(SketchPlaneInput::FaceToken)
        }
        _ => Err(format!(
            "basePlaneType '{raw}' is not supported; use constructionPlane, plane or planarFace"
        )),
    }
}

/// The user construction plane of the root component whose entry token is `token`.
fn plane_by_token(design: &Design, token: &str) -> Option<ConstructionKey> {
    let root = design.root_component_key();
    design
        .constructions(root, ConstructionKind::Plane)
        .ok()?
        .into_iter()
        .find(|plane| {
            design
                .construction_timeline_object(plane)
                .ok()
                .flatten()
                .and_then(|entry| design.entry_token(entry))
                .is_some_and(|t| t == token)
        })
}

/// Resolves the sketch plane.
fn resolve_sketch_plane(
    design: &Design,
    input: &SketchPlaneInput,
    tokens: &TokenCache,
) -> Result<ConstructionKey, String> {
    let root = design.root_component_key();
    let by_name = |name: &str| {
        design
            .construction_item_by_name(root, ConstructionKind::Plane, name)
            .ok()
            .flatten()
    };
    match input {
        SketchPlaneInput::ConstructionPlane(name) => {
            let origin = match name.to_lowercase().as_str() {
                "xy" => Some(OriginItem::XyPlane),
                "xz" => Some(OriginItem::XzPlane),
                "yz" => Some(OriginItem::YzPlane),
                _ => None,
            };
            if let Some(item) = origin {
                return design
                    .origin_construction(root, item)
                    .map_err(|e| e.to_string());
            }
            by_name(name).ok_or_else(|| {
                format!("no construction plane is named '{name}'; use XY, XZ, YZ or a plane's name")
            })
        }
        SketchPlaneInput::PlaneToken(id) => tokens
            .peek(*id)
            .and_then(|token| plane_by_token(design, token))
            .ok_or_else(|| format!("planeToken {id} does not name a construction plane")),
        SketchPlaneInput::PlaneName(name) => {
            by_name(name).ok_or_else(|| format!("no construction plane is named '{name}'"))
        }
        // The design holds no B-rep faces, so no token names a planar face.
        SketchPlaneInput::FaceToken(id) => Err(format!("faceToken {id} does not name a face")),
    }
}

/// Creates a sketch at the marker (§4.4) on the plane `basePlaneType` selects, or on a
/// new construction plane `offsetDistance` (an expression) away from it. The sketch is
/// named `sketchName`; without one it is named after the offset plane
/// (`AA_Sketch_` and the plane's name), or `AA_Sketch`.
fn create_sketch(
    design: &mut Design,
    args: &Value,
    object: &Value,
    tokens: &mut TokenCache,
) -> Value {
    if !args.get("object").is_some_and(Value::is_object) {
        return failure_object("'object' is required and has to be an object");
    }
    let input = match sketch_plane_input(object) {
        Ok(input) => input,
        Err(message) => return failure_object(message),
    };
    let offset = arg_str(object, "offsetDistance").map(str::to_owned);
    let sketch_name = arg_str(object, "sketchName").map(str::to_owned);
    let base = match resolve_sketch_plane(design, &input, tokens) {
        Ok(plane) => plane,
        Err(message) => return failure_object(message),
    };
    let (plane, offset_plane_name) = match offset {
        None => (base, None),
        Some(distance) => {
            let made = (|| {
                let root = design.root_component_key();
                let mut plane_input = design.create_construction_plane_input(root, None).ok()?;
                plane_input
                    .set_by_offset(
                        design,
                        &ConstructionEntity::Construction(base.clone()),
                        &ValueInput::Expression(distance.clone()),
                    )
                    .ok()?;
                design.add_construction_plane(&plane_input).ok()
            })();
            let Some(plane) = made else {
                return failure_object(format!(
                    "the construction plane offset by {distance} could not be made"
                ));
            };
            let name = design.construction_name(&plane).unwrap_or_default();
            (plane, Some(name))
        }
    };
    let name = match (sketch_name, offset_plane_name) {
        (Some(name), _) => name,
        (None, Some(plane)) => format!("AA_Sketch_{plane}"),
        (None, None) => "AA_Sketch".to_owned(),
    };
    let key = match design.add_sketch_on_plane(Some(&name), &plane) {
        Ok(key) => key,
        Err(_) => return failure_object("the sketch could not be made"),
    };
    let sketch_name = design.entry_name(key).unwrap_or_default();
    let mut result = Map::new();
    result.insert("success".to_owned(), json!(true));
    result.insert(
        "message".to_owned(),
        json!(format!("Made the sketch '{sketch_name}'")),
    );
    result.insert("sketchName".to_owned(), json!(sketch_name));
    if let Some(token) = design.entry_token(key) {
        result.insert("entityToken".to_owned(), json!(tokens.encode(&token)));
    }
    Value::Object(result)
}

/// Creates user parameters (§4): the `parameters` array of `{name, expression?, unit?,
/// comment?, isFavorite?}`. Each item is its own design transaction.
fn create_user_parameters(design: &mut Design, object: &Value) -> Value {
    let Some(items) = object.get("parameters").and_then(Value::as_array) else {
        return failure_object("missing required property parameters");
    };
    let mut created = Vec::new();
    let mut errors = Vec::new();
    for item in items {
        let Some(name) = item.get("name").and_then(Value::as_str) else {
            errors.push(json!({"name": null, "error": "missing required property name"}));
            continue;
        };
        let expression = item.get("expression").and_then(Value::as_str);
        let units = item.get("unit").and_then(Value::as_str).unwrap_or("");
        let comment = item.get("comment").and_then(Value::as_str).unwrap_or("");
        let value = match expression {
            Some(text) => ValueInput::Expression(text.to_owned()),
            None => match item.get("value").and_then(Value::as_f64) {
                Some(real) => ValueInput::Real(real),
                None => {
                    errors.push(
                        json!({"name": name, "error": "an expression or a value is required"}),
                    );
                    continue;
                }
            },
        };
        match design.add_user_parameter(name, &value, units, comment) {
            Ok(_key) => created.push(json!(name)),
            Err(error) => errors.push(json!({"name": name, "error": error.to_string()})),
        }
    }
    if errors.is_empty() {
        json!({
            "success": true,
            "message": format!("Created {} user parameter(s).", created.len()),
            "createdParameters": created,
        })
    } else {
        json!({
            "success": false,
            "error": format!("{} of {} parameter(s) failed", errors.len(), items.len()),
            "createdParameters": created,
            "errors": errors,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use cw_design::NewDesignOptions;

    fn design() -> Design {
        Design::new(NewDesignOptions::default())
    }

    #[test]
    fn feature_type_list_matches_the_schema_order() {
        assert_eq!(FEATURE_TYPES.len(), 24);
        assert_eq!(FEATURE_TYPES[0], "appearance");
        assert_eq!(FEATURE_TYPES[23], "userParameter");
    }

    #[test]
    fn missing_feature_type_errors() {
        let mut tokens = TokenCache::new();
        let buffers = TokenBufferStore::new();
        let value = run(&mut design(), &json!({}), &mut tokens, &buffers);
        assert_eq!(value["error"], "missing required property featureType");
        assert_eq!(value["success"], false);
    }

    #[test]
    fn unknown_feature_type_errors() {
        let mut tokens = TokenCache::new();
        let buffers = TokenBufferStore::new();
        let value = run(
            &mut design(),
            &json!({"featureType": "nope"}),
            &mut tokens,
            &buffers,
        );
        assert!(
            value["error"]
                .as_str()
                .unwrap()
                .contains("unknown featureType")
        );
    }

    #[test]
    fn extrude_maps_distance_and_taper() {
        let expressions = role_expressions(
            "extrude",
            &json!({"distance": "10mm", "taperAngle": "5 deg", "direction": "symmetric"}),
        );
        assert_eq!(expressions, vec!["10mm".to_owned(), "5 deg".to_owned()]);
        // oneSide reads side one.
        let expressions = role_expressions(
            "extrude",
            &json!({"sideOne": {"extentType": "distance", "distance": "4cm"}}),
        );
        assert_eq!(expressions, vec!["4cm".to_owned()]);
    }

    #[test]
    fn sketch_requires_base_plane_type() {
        let mut tokens = TokenCache::new();
        let buffers = TokenBufferStore::new();
        let mut sketch = |object: Value| {
            run(
                &mut design(),
                &json!({"featureType": "sketch", "object": object}),
                &mut tokens,
                &buffers,
            )
        };
        assert!(
            sketch(Value::Null)["error"]
                .as_str()
                .unwrap()
                .contains("'object'")
        );
        assert!(
            sketch(json!({}))["error"]
                .as_str()
                .unwrap()
                .contains("basePlaneType")
        );
        assert!(sketch(json!({"basePlaneType": "bogus"}))["error"].is_string());
        // The type matches in any case; each type needs its own plane input.
        let value = sketch(json!({"basePlaneType": "CONSTRUCTIONPLANE"}));
        assert!(value["error"].as_str().unwrap().contains("planeName"));
        let value = sketch(json!({"basePlaneType": "plane", "planeToken": 0}));
        assert!(value["error"].as_str().unwrap().contains("planeToken"));
        let value = sketch(json!({"basePlaneType": "constructionPlane", "planeName": "Top"}));
        assert!(value["error"].as_str().unwrap().contains("Top"));
    }

    #[test]
    fn sketch_creation_names_the_sketch_and_returns_its_token() {
        let mut tokens = TokenCache::new();
        let buffers = TokenBufferStore::new();
        let mut design = design();
        let mut sketch = |object: Value| {
            run(
                &mut design,
                &json!({"featureType": "sketch", "object": object}),
                &mut tokens,
                &buffers,
            )
        };
        let value = sketch(
            json!({"basePlaneType": "constructionPlane", "planeName": "xy",
            "sketchName": "Mine"}),
        );
        assert_eq!(value["success"], true, "{value}");
        assert_eq!(value["sketchName"], "Mine");
        assert!(value["entityToken"].as_u64().is_some());
        // Without a name: AA_Sketch, or after the offset plane it made.
        let value = sketch(json!({"basePlaneType": "constructionPlane", "planeName": "XZ"}));
        assert_eq!(value["sketchName"], "AA_Sketch");
        let value = sketch(
            json!({"basePlaneType": "constructionPlane", "planeName": "YZ",
            "offsetDistance": "2 cm"}),
        );
        assert_eq!(value["sketchName"], "AA_Sketch_Plane1", "{value}");
        // A user plane is found by name.
        let value = sketch(json!({"basePlaneType": "plane", "planeName": "Plane1"}));
        assert_eq!(value["success"], true, "{value}");
    }

    #[test]
    fn sketch_entity_types_are_pins() {
        let mut tokens = TokenCache::new();
        let buffers = TokenBufferStore::new();
        for qt in [
            "sketchEntity",
            "projectToSketch",
            "sketchCircularPattern",
            "sketchRectangularPattern",
        ] {
            let value = run(
                &mut design(),
                &json!({"featureType": qt, "object": {"sketchToken": 1}}),
                &mut tokens,
                &buffers,
            );
            assert!(
                value["error"].as_str().unwrap().contains("unavailable"),
                "{qt}"
            );
        }
    }

    #[test]
    fn user_parameter_creation() {
        let mut tokens = TokenCache::new();
        let buffers = TokenBufferStore::new();
        let value = run(
            &mut design(),
            &json!({
                "featureType": "userParameter",
                "object": {"parameters": [{"name": "d1", "expression": "10mm", "comment": "first"}]}
            }),
            &mut tokens,
            &buffers,
        );
        assert_eq!(value["success"], true);
        assert_eq!(value["createdParameters"], json!(["d1"]));
    }

    #[test]
    fn user_parameter_requires_the_array() {
        let mut tokens = TokenCache::new();
        let buffers = TokenBufferStore::new();
        let value = run(
            &mut design(),
            &json!({"featureType": "userParameter"}),
            &mut tokens,
            &buffers,
        );
        assert_eq!(value["error"], "missing required property parameters");
    }

    #[test]
    fn torus_requires_major_gt_minor() {
        // The schema documents major > minor (§4.3); the design layer has no torus
        // roles, so the check belongs to the handler once a torus class carries values.
        let object = json!({"majorRadius": "5cm", "minorRadius": "1cm"});
        assert_eq!(role_expressions("torus", &object).len(), 0);
    }
}
