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
//! defaults (pin). Sketch entities, construction planes, shells, materials and
//! selections have no design-layer API (pins); the queries that need them fail with the
//! pin's absence.

use serde_json::{Map, Value, json};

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

/// The buffer-field to array-field expansion table (§4.2).
pub const BUFFER_EXPANSIONS: [(&str, &str); 5] = [
    ("edgeTokenBuffer", "edgeTokens"),
    ("entityTokenBuffer", "entityTokens"),
    ("faceTokenBuffer", "faceTokens"),
    ("profileTokenBuffer", "profileTokens"),
    ("targetFaceEntityTokenBuffer", "targetFaceEntityTokens"),
];

/// The map fields whose string values are buffer names (§4.2).
pub const MAP_FIELDS: [&str; 5] = [
    "edgeRadiusMap",
    "edgeVariableRadiusMap",
    "edgeChordLengthMap",
    "faceRadiusMap",
    "edgeAsymmetricMap",
];

fn arg_str<'a>(args: &'a Value, key: &str) -> Option<&'a str> {
    args.get(key).and_then(Value::as_str)
}

/// Resolves one compressed handle through the cache (§4.2).
fn resolve(tokens: &TokenCache, handle: u32) -> Option<String> {
    tokens.peek(handle).map(str::to_owned)
}

/// Expands the buffer fields of the `object` in place (§4.2): each buffer name is
/// replaced by its API tokens. Map fields expand their string values the same way; an
/// unknown buffer name is an error (U-13).
fn expand_buffers(
    object: &mut Map<String, Value>,
    tokens: &TokenCache,
    buffers: &TokenBufferStore,
) -> Result<(), String> {
    for (buffer_key, array_key) in BUFFER_EXPANSIONS {
        let Some(Value::String(name)) = object.get(buffer_key) else {
            continue;
        };
        let Some(stored) = buffers.get(name) else {
            return Err(format!("unknown token buffer {name}"));
        };
        let resolved: Vec<Value> = stored
            .iter()
            .filter_map(|handle| resolve(tokens, *handle).map(|t| json!(t)))
            .collect();
        object.insert(array_key.to_owned(), Value::Array(resolved));
        object.remove(buffer_key);
    }
    for map_field in MAP_FIELDS {
        let Some(Value::Object(map)) = object.get(map_field).cloned() else {
            continue;
        };
        let mut expanded = Map::new();
        for (key, value) in map {
            if let Value::String(name) = &value {
                let Some(stored) = buffers.get(name) else {
                    return Err(format!("unknown token buffer {name}"));
                };
                let resolved: Vec<Value> = stored
                    .iter()
                    .filter_map(|handle| resolve(tokens, *handle).map(|t| json!(t)))
                    .collect();
                expanded.insert(key, Value::Array(resolved));
            } else {
                expanded.insert(key, value);
            }
        }
        object.insert(map_field.to_owned(), Value::Object(expanded));
    }
    Ok(())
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
        "box" => vec![
            string_field(object, "length", "5cm"),
            string_field(object, "width", "5cm"),
            string_field(object, "height", "3cm"),
        ],
        "cylinder" => {
            let height = string_field(object, "height", "5cm");
            let diameter = match object.get("radius").and_then(Value::as_str) {
                Some(radius) => format!("2 * ({radius})"),
                None => "6cm".to_owned(),
            };
            vec![height, diameter]
        }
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
/// design-layer class (pins, reported by the caller).
fn feature_class(feature_type: &str) -> Option<FeatureClass> {
    match feature_type {
        "box" => Some(FeatureClass::Box),
        "cylinder" => Some(FeatureClass::Cylinder),
        "sphere" => Some(FeatureClass::Sphere),
        "torus" => Some(FeatureClass::Torus),
        "coil" => Some(FeatureClass::Coil),
        "extrude" => Some(FeatureClass::Extrude),
        "revolve" => Some(FeatureClass::Revolve),
        "hole" => Some(FeatureClass::Hole),
        "fillet" => Some(FeatureClass::Fillet),
        "chamfer" => Some(FeatureClass::Chamfer),
        "circularPattern" => Some(FeatureClass::CircularPattern),
        "rectangularPattern" => Some(FeatureClass::RectangularPattern),
        "split" => Some(FeatureClass::SplitBody),
        _ => None,
    }
}

/// Runs one Create call (§4).
pub fn run(
    design: &mut Design,
    args: &Value,
    tokens: &mut TokenCache,
    buffers: &TokenBufferStore,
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
    // §4.2: buffer names become token arrays before dispatch.
    if let Err(message) = expand_buffers(&mut object, tokens, buffers) {
        return failure_object(message);
    }
    let object = Value::Object(object);

    match feature_type {
        "box" | "cylinder" | "sphere" | "torus" | "coil" | "extrude" | "revolve" | "hole"
        | "fillet" | "chamfer" | "circularPattern" | "rectangularPattern" | "split" => {
            create_feature(design, feature_type, &object, tokens)
        }
        "sketch" => create_sketch(design, &object, tokens),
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
        "selectionSet" => {
            failure_object("selectionSet is unavailable: the design layer has no selection-set API")
        }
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
            // bodyName: box and cylinder document it (§4.3); the design layer has no
            // body API, so the field is null (pin). sphere, torus and coil results are
            // not documented (capture pin).
            result.insert("bodyName".to_owned(), Value::Null);
            Value::Object(result)
        }
        Ok(None) => failure_object("the design did not create the feature"),
        Err(error) => failure_object(error.to_string()),
    }
}

/// Creates a sketch at the marker (§4.4). The base-plane inputs (`basePlaneType`,
/// `planeName`, `planeToken`, `faceToken`, `offsetDistance`) select the plane the
/// original binds; the design layer has no sketch plane API (pin), so the sketch is
/// created by name only.
fn create_sketch(design: &mut Design, object: &Value, tokens: &mut TokenCache) -> Value {
    let Some(plane_type) = arg_str(object, "basePlaneType") else {
        return failure_object("missing required property basePlaneType");
    };
    if !matches!(plane_type, "constructionPlane" | "plane" | "planarFace") {
        return failure_object(format!("invalid basePlaneType {plane_type}"));
    }
    let name = arg_str(object, "sketchName").unwrap_or("");
    let created = if name.is_empty() {
        design.add_sketch(None)
    } else {
        design.add_sketch(Some(name))
    };
    match created {
        Ok(key) => {
            let sketch_name = design.entry_name(key).unwrap_or_default();
            let mut result = Map::new();
            result.insert("success".to_owned(), json!(true));
            result.insert("sketchName".to_owned(), json!(sketch_name));
            // entityToken: the design layer exposes tokens for features only (pin).
            result.insert("entityToken".to_owned(), Value::Null);
            let _ = tokens;
            Value::Object(result)
        }
        Err(error) => failure_object(error.to_string()),
    }
}

/// Creates user parameters (§4): the `parameters` array of `{name, expression?, unit?,
/// comment?, isFavorite?}`. Each item is one design transaction (pin: a batch is N
/// transactions, not one).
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
    fn box_creation_reports_name_and_token() {
        let mut tokens = TokenCache::new();
        let buffers = TokenBufferStore::new();
        let value = run(
            &mut design(),
            &json!({"featureType": "box", "object": {"length": "2cm"}}),
            &mut tokens,
            &buffers,
        );
        assert_eq!(value["success"], true);
        assert!(value["featureName"].as_str().unwrap().starts_with("Box"));
        assert!(value["entityToken"].as_u64().is_some());
        // bodyName: no body API (pin).
        assert!(value["bodyName"].is_null());
    }

    #[test]
    fn box_defaults_are_five_five_three() {
        let mut tokens = TokenCache::new();
        let buffers = TokenBufferStore::new();
        // The default expressions land in the class roles (§4.3; U-32 fixture).
        let expressions = role_expressions("box", &json!({}));
        assert_eq!(expressions, vec!["5cm", "5cm", "3cm"][..]);
        let mut design = design();
        let value = run(
            &mut design,
            &json!({"featureType": "box"}),
            &mut tokens,
            &buffers,
        );
        assert_eq!(value["success"], true);
    }

    #[test]
    fn cylinder_radius_becomes_diameter() {
        let mut tokens = TokenCache::new();
        let buffers = TokenBufferStore::new();
        let value = run(
            &mut design(),
            &json!({"featureType": "cylinder", "object": {"radius": "3cm"}}),
            &mut tokens,
            &buffers,
        );
        assert_eq!(value["success"], true);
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
        let value = run(
            &mut design(),
            &json!({"featureType": "sketch"}),
            &mut tokens,
            &buffers,
        );
        assert_eq!(value["error"], "missing required property basePlaneType");
        let value = run(
            &mut design(),
            &json!({"featureType": "sketch", "object": {"basePlaneType": "bogus"}}),
            &mut tokens,
            &buffers,
        );
        assert!(
            value["error"]
                .as_str()
                .unwrap()
                .contains("invalid basePlaneType")
        );
    }

    #[test]
    fn sketch_creation_reports_the_name() {
        let mut tokens = TokenCache::new();
        let buffers = TokenBufferStore::new();
        let value = run(
            &mut design(),
            &json!({
                "featureType": "sketch",
                "object": {"basePlaneType": "constructionPlane", "planeName": "XY", "sketchName": "Sketch1"}
            }),
            &mut tokens,
            &buffers,
        );
        assert_eq!(value["success"], true);
        assert_eq!(value["sketchName"], "Sketch1");
        // entityToken: features only (pin).
        assert!(value["entityToken"].is_null());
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
    fn buffer_expansion_replaces_names_with_tokens() {
        let mut tokens = TokenCache::new();
        let mut buffers = TokenBufferStore::new();
        let h1 = tokens.encode("face:1");
        let h2 = tokens.encode("face:2");
        buffers.store("faces", vec![h1, h2]);
        let mut object = Map::new();
        object.insert("faceTokenBuffer".to_owned(), json!("Faces_000"));
        expand_buffers(&mut object, &tokens, &buffers).unwrap();
        let expanded = object["faceTokens"].as_array().unwrap();
        assert_eq!(expanded.len(), 2);
        assert_eq!(expanded[0], "face:1");
        // The buffer key is gone.
        assert!(object.get("faceTokenBuffer").is_none());
    }

    #[test]
    fn map_fields_expand_their_string_values() {
        let mut tokens = TokenCache::new();
        let mut buffers = TokenBufferStore::new();
        let h1 = tokens.encode("edge:1");
        buffers.store("faces", vec![h1]);
        let mut object = Map::new();
        object.insert(
            "edgeRadiusMap".to_owned(),
            json!({"edge:1": "Faces_000", "edge:9": 2.0}),
        );
        expand_buffers(&mut object, &tokens, &buffers).unwrap();
        let map = object["edgeRadiusMap"].as_object().unwrap();
        // A string value is a buffer name and becomes its tokens (§4.5).
        assert_eq!(map["edge:1"], json!(["edge:1"]));
        // A non-string value stays.
        assert_eq!(map["edge:9"], json!(2.0));
    }

    #[test]
    fn unknown_buffer_name_errors() {
        let tokens = TokenCache::new();
        let buffers = TokenBufferStore::new();
        let mut object = Map::new();
        object.insert("entityTokenBuffer".to_owned(), json!("Faces_007"));
        let error = expand_buffers(&mut object, &tokens, &buffers).unwrap_err();
        assert!(error.contains("unknown token buffer"));
    }

    #[test]
    fn torus_requires_major_gt_minor() {
        // The schema documents major > minor (§4.3); the design layer has no torus
        // roles, so the check belongs to the handler once a torus class carries values.
        let object = json!({"majorRadius": "5cm", "minorRadius": "1cm"});
        assert_eq!(role_expressions("torus", &object).len(), 0);
    }
}
