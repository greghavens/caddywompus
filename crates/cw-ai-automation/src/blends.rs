//! Fillets and chamfers: the Create handlers that build them from their maps and face
//! sets (§4), and the readers the `feature` query puts in a fillet's or chamfer's
//! `detailed` record (§3.6).
//!
//! An edge or face is given as a compressed token id; an id the token cache does not
//! hold is a failed entity and is listed in `failedEdges`. Each map key of a fillet map
//! becomes one edge set, in the order the object lists them.

use serde_json::{Map, Value, json};

use cw_design::blends::{
    BlendDef, ChamferDef, ChamferEdgeSetDef, FilletBody, FilletDef, FilletEdgeSetDef,
    FilletEdgeSetKind, FullRoundFaceSetDef, RuleFilletDef,
};
use cw_design::{Design, EntryKey, ParamKey};

use crate::server::failure_object;
use crate::tokens::TokenCache;

/// The `filletType` values (§4.5).
pub const FILLET_TYPES: [&str; 7] = [
    "constantRadius",
    "variableRadius",
    "chordLength",
    "faceFillet",
    "fullRound",
    "asymmetric",
    "ruleFillet",
];

/// The tangency weight's accepted range, inclusive.
const TANGENCY_WEIGHT_RANGE: (f64, f64) = (0.1, 2.0);

/// The ids of a token array, or of one id given alone.
fn ids_of(value: &Value) -> Vec<Value> {
    match value {
        Value::Array(items) => items.clone(),
        other => vec![other.clone()],
    }
}

/// Resolves token ids: the entity tokens of the ids the cache holds, and the ids it
/// does not.
fn resolve(ids: &[Value], tokens: &mut TokenCache) -> (Vec<String>, Vec<Value>) {
    let mut found = Vec::new();
    let mut failed = Vec::new();
    for id in ids {
        let token = id
            .as_u64()
            .and_then(|n| u32::try_from(n).ok())
            .and_then(|n| tokens.decode(n));
        match token {
            Some(token) => found.push(token),
            None => failed.push(id.clone()),
        }
    }
    (found, failed)
}

/// Whether an expression evaluates in the design as a length (or as a bare number when
/// `unit` is empty).
fn evaluates(design: &Design, expression: &str, unit: &str) -> bool {
    !expression.trim().is_empty() && design.evaluate_expression(expression, unit).is_ok()
}

/// The success shape of a created blend: name and token of the new feature.
fn created(
    design: &Design,
    key: EntryKey,
    message: &str,
    tokens: &mut TokenCache,
) -> Map<String, Value> {
    let mut result = Map::new();
    result.insert("success".to_owned(), json!(true));
    result.insert("message".to_owned(), json!(message));
    result.insert(
        "featureName".to_owned(),
        json!(design.entry_name(key).unwrap_or_default()),
    );
    if let Some(token) = design.entity_token(key) {
        result.insert("entityToken".to_owned(), json!(tokens.encode(&token)));
    }
    result
}

// =============================================================================== chamfer

/// Create `chamfer` (§4.5): one equal-distance edge set over `edgeTokens`, with
/// `offset` and `tangentChain` (default true).
pub fn create_chamfer(design: &mut Design, object: &Value, tokens: &mut TokenCache) -> Value {
    if !object.is_object() {
        return failure_object("the chamfer needs an object of parameters");
    }
    let edge_ids = match object.get("edgeTokens") {
        Some(Value::Array(items)) if !items.is_empty() => items.clone(),
        _ => return failure_object("edgeTokens must list at least one edge"),
    };
    let offset = object
        .get("offset")
        .and_then(Value::as_str)
        .unwrap_or("")
        .to_owned();
    let tangent_chain = object
        .get("tangentChain")
        .and_then(Value::as_bool)
        .unwrap_or(true);
    let (edges, failed) = resolve(&edge_ids, tokens);
    if edges.is_empty() {
        let mut error = failure_object("none of the edges could be used for the chamfer");
        if !failed.is_empty() {
            error["failedEdges"] = json!(failed);
        }
        return error;
    }
    if !evaluates(design, &offset, "cm") {
        return failure_object(format!("the chamfer offset does not evaluate: {offset}"));
    }
    let def = ChamferDef {
        edge_sets: vec![ChamferEdgeSetDef {
            edges: edges.clone(),
            is_tangent_chain: tangent_chain,
        }],
    };
    let key = match design.add_chamfer(def, &[&offset]) {
        Ok(key) => key,
        Err(e) => return failure_object(format!("the chamfer could not be created: {e}")),
    };
    let mut result = created(design, key, "chamfer created", tokens);
    result.insert(
        "edgeSets".to_owned(),
        json!([{
            "type": "equalDistance",
            "offset": offset,
            "edgeCount": edges.len(),
            "tangentChain": tangent_chain,
        }]),
    );
    result.insert(
        "statistics".to_owned(),
        json!({"validEdgeCount": edges.len(), "invalidEdgeCount": failed.len()}),
    );
    if !failed.is_empty() {
        result.insert("failedEdges".to_owned(), json!(failed));
    }
    Value::Object(result)
}

/// The chamfer reader (§3.6 `detailed`): name, token, health, every equal-distance edge
/// set with its offset, the set count, timeline index and suppression.
#[must_use]
pub fn query_chamfer(design: &Design, key: EntryKey, tokens: &mut TokenCache) -> Option<Value> {
    let (BlendDef::Chamfer(def), params) = design.blend_definition(key)? else {
        return None;
    };
    let mut feature = Map::new();
    feature.insert(
        "featureName".to_owned(),
        json!(design.entry_name(key).unwrap_or_default()),
    );
    if let Some(token) = design.entity_token(key) {
        feature.insert("entityToken".to_owned(), json!(tokens.encode(&token)));
    }
    feature.insert(
        "healthState".to_owned(),
        json!(crate::read::health_state_word(design, key)),
    );
    let mut sets = Vec::new();
    for (set, param) in def.edge_sets.iter().zip(&params) {
        let mut entry = Map::new();
        entry.insert("type".to_owned(), json!("equalDistance"));
        entry.insert("tangentChain".to_owned(), json!(set.is_tangent_chain));
        let value = design.parameter_value(*param).unwrap_or(0.0);
        entry.insert("offsetCm".to_owned(), json!(value));
        let expression = design.parameter_expression(*param).unwrap_or_default();
        if !expression.is_empty() {
            entry.insert("offsetExpression".to_owned(), json!(expression));
        }
        let formatted = format_distance(design, value);
        if !formatted.is_empty() {
            entry.insert("offsetFormatted".to_owned(), json!(formatted));
        }
        sets.push(Value::Object(entry));
    }
    feature.insert("edgeSets".to_owned(), json!(sets));
    feature.insert("edgeSetCount".to_owned(), json!(def.edge_sets.len()));
    if let Ok(Some(index)) = design.entry_item_index(key).map(|i| (i >= 0).then_some(i)) {
        feature.insert("timelineIndex".to_owned(), json!(index));
    }
    feature.insert(
        "isSuppressed".to_owned(),
        json!(design.is_suppressed(key).unwrap_or(false)),
    );
    Some(json!({"success": true, "message": "chamfer read", "feature": feature}))
}

/// An internal length in the design's distance display units.
fn format_distance(design: &Design, value: f64) -> String {
    let unit = design.distance_display_units().unit().to_string();
    let mut out = String::new();
    if cw_units::display::format_value(
        value,
        &unit,
        &cw_units::display::FormatOptions::default(),
        &cw_units::display::DisplaySettings::default(),
        &design.unit_context(),
        &mut out,
    )
    .is_err()
    {
        out.clear();
    }
    out
}

// =============================================================================== fillet

/// The options every edge-set fillet shares (§4.5).
struct EdgeSetOptions {
    tangent_chain: bool,
    continuity: i32,
    tangency_weight: String,
    is_rolling_ball_corner: bool,
    is_flipped: bool,
}

fn edge_set_options(object: &Value) -> Result<EdgeSetOptions, Value> {
    let tangent_chain = match object.get("tangentChain") {
        None => true,
        Some(Value::Bool(b)) => *b,
        Some(_) => return Err(failure_object("tangentChain must be true or false")),
    };
    let is_rolling_ball_corner = match object.get("isRollingBallCorner") {
        None => true,
        Some(Value::Bool(b)) => *b,
        Some(_) => return Err(failure_object("isRollingBallCorner must be true or false")),
    };
    let continuity = match object.get("continuity").and_then(Value::as_str) {
        None | Some("tangent") => 1,
        Some("curvature") => 2,
        Some(other) => {
            return Err(failure_object(format!(
                "continuity must be tangent or curvature, not {other}"
            )));
        }
    };
    let tangency_weight = object
        .get("tangencyWeight")
        .and_then(Value::as_str)
        .unwrap_or("1.0")
        .to_owned();
    match tangency_weight.trim().parse::<f64>() {
        Ok(w) if (TANGENCY_WEIGHT_RANGE.0..=TANGENCY_WEIGHT_RANGE.1).contains(&w) => {}
        _ => {
            return Err(failure_object(format!(
                "tangencyWeight must be a number from {} to {}",
                TANGENCY_WEIGHT_RANGE.0, TANGENCY_WEIGHT_RANGE.1
            )));
        }
    }
    let is_flipped = object
        .get("isFlipped")
        .and_then(Value::as_bool)
        .unwrap_or(false);
    Ok(EdgeSetOptions {
        tangent_chain,
        continuity,
        tangency_weight,
        is_rolling_ball_corner,
        is_flipped,
    })
}

/// The map field and the edge-set kind of an edge-set `filletType`.
fn map_of(fillet_type: &str) -> Option<(&'static str, FilletEdgeSetKind)> {
    match fillet_type {
        "constantRadius" => Some(("edgeRadiusMap", FilletEdgeSetKind::ConstantRadius)),
        "variableRadius" => Some(("edgeVariableRadiusMap", FilletEdgeSetKind::VariableRadius)),
        "chordLength" => Some(("edgeChordLengthMap", FilletEdgeSetKind::ChordLength)),
        "faceFillet" => Some(("faceRadiusMap", FilletEdgeSetKind::ConstantRadius)),
        "asymmetric" => Some(("edgeAsymmetricMap", FilletEdgeSetKind::Asymmetric)),
        _ => None,
    }
}

/// Create `fillet` (§4.5).
pub fn create_fillet(design: &mut Design, object: &Value, tokens: &mut TokenCache) -> Value {
    if !object.is_object() {
        return failure_object("the fillet needs an object of parameters");
    }
    let Some(fillet_type) = object.get("filletType").and_then(Value::as_str) else {
        return failure_object("filletType is required");
    };
    if !FILLET_TYPES.contains(&fillet_type) {
        return failure_object(format!(
            "filletType must be one of {}",
            FILLET_TYPES.join(", ")
        ));
    }
    match fillet_type {
        "fullRound" => create_full_round(design, object, tokens),
        "ruleFillet" => create_rule_fillet(design, object, tokens),
        _ => create_edge_set_fillet(design, fillet_type, object, tokens),
    }
}

fn create_edge_set_fillet(
    design: &mut Design,
    fillet_type: &str,
    object: &Value,
    tokens: &mut TokenCache,
) -> Value {
    let (field, kind) = map_of(fillet_type).expect("edge-set fillet type");
    let options = match edge_set_options(object) {
        Ok(o) => o,
        Err(e) => return e,
    };
    let Some(map) = object
        .get(field)
        .and_then(Value::as_object)
        .filter(|m| !m.is_empty())
    else {
        return failure_object(format!("{field} is required for a {fillet_type} fillet"));
    };
    let mid_points = object.get("midPointRadii").and_then(Value::as_object);
    let mut sets = Vec::new();
    let mut expressions: Vec<String> = Vec::new();
    let mut summaries = Vec::new();
    let mut failed = Vec::new();
    for (key, value) in map {
        let ids = ids_of(value);
        let (edges, bad) = resolve(&ids, tokens);
        failed.extend(bad);
        if edges.is_empty() {
            continue;
        }
        let values: Vec<String> = match kind {
            FilletEdgeSetKind::VariableRadius | FilletEdgeSetKind::Asymmetric => {
                let parts: Vec<String> = key.split(',').map(|p| p.trim().to_owned()).collect();
                if parts.len() != 2 {
                    return failure_object(format!(
                        "the {field} key {key} must hold two comma-separated values"
                    ));
                }
                parts
            }
            _ => vec![key.trim().to_owned()],
        };
        for v in &values {
            if !evaluates(design, v, "cm") {
                return failure_object(format!("{v} in {field} does not evaluate to a length"));
            }
        }
        // Mid points of a variable-radius set: one list per edge token, positions strictly
        // between 0 and 1.
        let mut mids: Vec<(f64, String)> = Vec::new();
        if kind == FilletEdgeSetKind::VariableRadius
            && let Some(mid_points) = mid_points
        {
            for id in &ids {
                let Some(list) = mid_points.get(&id.to_string()).and_then(Value::as_array) else {
                    continue;
                };
                for point in list {
                    let position = point.get("position").and_then(Value::as_f64);
                    let radius = point.get("radius").and_then(Value::as_str);
                    let (Some(position), Some(radius)) = (position, radius) else {
                        return failure_object("each mid point needs a position and a radius");
                    };
                    if !(position > 0.0 && position < 1.0) {
                        return failure_object("a mid point position must lie between 0 and 1");
                    }
                    if !evaluates(design, radius, "cm") {
                        return failure_object(format!(
                            "the mid point radius {radius} does not evaluate to a length"
                        ));
                    }
                    mids.push((position, radius.to_owned()));
                }
            }
        }
        let mut summary = Map::new();
        summary.insert("type".to_owned(), json!(fillet_type));
        let count_key = if fillet_type == "faceFillet" {
            "faceCount"
        } else {
            "edgeCount"
        };
        summary.insert(count_key.to_owned(), json!(edges.len()));
        match kind {
            FilletEdgeSetKind::ConstantRadius => {
                summary.insert("radius".to_owned(), json!(values[0]));
            }
            FilletEdgeSetKind::ChordLength => {
                summary.insert("chordLength".to_owned(), json!(values[0]));
            }
            FilletEdgeSetKind::Asymmetric => {
                summary.insert("offsetOne".to_owned(), json!(values[0]));
                summary.insert("offsetTwo".to_owned(), json!(values[1]));
                summary.insert("isFlipped".to_owned(), json!(options.is_flipped));
            }
            FilletEdgeSetKind::VariableRadius => {
                summary.insert("startRadius".to_owned(), json!(values[0]));
                summary.insert("endRadius".to_owned(), json!(values[1]));
                if !mids.is_empty() {
                    summary.insert("edgesWithMidPoints".to_owned(), json!(mids.len()));
                }
            }
        }
        summaries.push(Value::Object(summary));
        // Asymmetric sets are tangent-continuous only.
        let continuity = if kind == FilletEdgeSetKind::Asymmetric {
            1
        } else {
            options.continuity
        };
        expressions.push(options.tangency_weight.clone());
        expressions.extend(values);
        expressions.extend(mids.iter().map(|(_, r)| r.clone()));
        expressions.extend(mids.iter().map(|(p, _)| p.to_string()));
        sets.push(FilletEdgeSetDef {
            kind,
            edges,
            is_tangent_chain: options.tangent_chain,
            continuity,
            is_flipped: options.is_flipped,
            mid_count: mids.len(),
        });
    }
    if sets.is_empty() {
        let mut error = failure_object("none of the edges could be used for the fillet");
        if !failed.is_empty() {
            error["failedEdges"] = json!(failed);
        }
        return error;
    }
    let total = sets.len();
    let def = FilletDef {
        is_rolling_ball_corner: options.is_rolling_ball_corner,
        body: FilletBody::EdgeSets(sets),
    };
    let refs: Vec<&str> = expressions.iter().map(String::as_str).collect();
    let key = match design.add_fillet(def, &refs) {
        Ok(key) => key,
        Err(e) => return failure_object(format!("the fillet could not be created: {e}")),
    };
    let mut result = created(design, key, "fillet created", tokens);
    result.insert("edgeSets".to_owned(), json!(summaries));
    result.insert(
        "statistics".to_owned(),
        json!({
            "totalEdgeSets": total,
            "filletType": fillet_type,
            "tangentChain": options.tangent_chain,
            "isRollingBallCorner": options.is_rolling_ball_corner,
        }),
    );
    if !failed.is_empty() {
        result.insert("failedEdges".to_owned(), json!(failed));
    }
    Value::Object(result)
}

fn create_full_round(design: &mut Design, object: &Value, tokens: &mut TokenCache) -> Value {
    let Some(entries) = object
        .get("fullRoundFaces")
        .and_then(Value::as_array)
        .filter(|a| !a.is_empty())
    else {
        return failure_object("fullRoundFaces is required for a fullRound fillet");
    };
    let is_rolling_ball_corner = object
        .get("isRollingBallCorner")
        .and_then(Value::as_bool)
        .unwrap_or(true);
    let mut sets = Vec::new();
    for entry in entries {
        let center = entry.get("centerFace").map(ids_of).unwrap_or_default();
        let one = entry.get("sideOneFaces").map(ids_of).unwrap_or_default();
        let two = entry.get("sideTwoFaces").map(ids_of).unwrap_or_default();
        let (center, bad_center) = resolve(&center, tokens);
        let (one, bad_one) = resolve(&one, tokens);
        let (two, bad_two) = resolve(&two, tokens);
        if center.len() != 1 || !bad_center.is_empty() {
            return failure_object("each full round needs one centre face");
        }
        if one.is_empty() || two.is_empty() || !bad_one.is_empty() || !bad_two.is_empty() {
            return failure_object("each full round needs faces on both sides of the centre face");
        }
        sets.push(FullRoundFaceSetDef {
            center_face: center[0].clone(),
            side_one_faces: one,
            side_two_faces: two,
        });
    }
    let summaries: Vec<Value> = sets
        .iter()
        .enumerate()
        .map(|(i, s)| {
            json!({
                "index": i,
                "faceSetOneCount": s.side_one_faces.len(),
                "faceSetTwoCount": s.side_two_faces.len(),
            })
        })
        .collect();
    let def = FilletDef {
        is_rolling_ball_corner,
        body: FilletBody::FullRound(sets),
    };
    let key = match design.add_fillet(def, &[]) {
        Ok(key) => key,
        Err(e) => {
            return failure_object(format!("the full-round fillet could not be created: {e}"));
        }
    };
    let mut result = created(design, key, "full-round fillet created", tokens);
    result.insert("filletType".to_owned(), json!("fullRound"));
    result.insert("fullRoundFaces".to_owned(), json!(summaries));
    result.insert(
        "isRollingBallCorner".to_owned(),
        json!(is_rolling_ball_corner),
    );
    Value::Object(result)
}

fn create_rule_fillet(design: &mut Design, object: &Value, tokens: &mut TokenCache) -> Value {
    let Some(config) = object.get("ruleFilletConfig").and_then(Value::as_object) else {
        return failure_object("ruleFilletConfig is required for a ruleFillet fillet");
    };
    let config = Value::Object(config.clone());
    let rule_type = match config.get("ruleType").and_then(Value::as_str) {
        Some("allEdges") | None => 0,
        Some("betweenFaces") => 1,
        Some(other) => {
            return failure_object(format!(
                "ruleType must be allEdges or betweenFaces, not {other}"
            ));
        }
    };
    let topology_type = match config.get("topologyType").and_then(Value::as_str) {
        Some("roundsAndFillets") | None => 0,
        Some("roundsOnly") => 1,
        Some("filletsOnly") => 2,
        Some(other) => {
            return failure_object(format!(
                "topologyType must be roundsAndFillets, roundsOnly or filletsOnly, not {other}"
            ));
        }
    };
    let list = |key: &str, tokens: &mut TokenCache| -> Vec<String> {
        resolve(&config.get(key).map(ids_of).unwrap_or_default(), tokens).0
    };
    let (all, one, two) = if rule_type == 0 {
        let all = list("facesOrFeatures", tokens);
        if all.is_empty() {
            return failure_object("an allEdges rule fillet needs facesOrFeatures");
        }
        (all, Vec::new(), Vec::new())
    } else {
        let one = list("facesOrFeaturesOne", tokens);
        let two = list("facesOrFeaturesTwo", tokens);
        if one.is_empty() || two.is_empty() {
            return failure_object(
                "a betweenFaces rule fillet needs facesOrFeaturesOne and facesOrFeaturesTwo",
            );
        }
        (Vec::new(), one, two)
    };
    let (is_constant_radius, expressions) =
        if let Some(radius) = config.get("radius").and_then(Value::as_str) {
            (true, vec![radius.to_owned()])
        } else if let Some(offsets) = config.get("asymmetricOffsets") {
            let a = offsets.get("offsetOne").and_then(Value::as_str);
            let b = offsets.get("offsetTwo").and_then(Value::as_str);
            let (Some(a), Some(b)) = (a, b) else {
                return failure_object("asymmetricOffsets needs offsetOne and offsetTwo");
            };
            (false, vec![a.to_owned(), b.to_owned()])
        } else {
            return failure_object("a rule fillet needs a radius or asymmetricOffsets");
        };
    for e in &expressions {
        if !evaluates(design, e, "cm") {
            return failure_object(format!("{e} does not evaluate to a length"));
        }
    }
    let is_rolling_ball_corner = config
        .get("isRollingBallCorner")
        .or_else(|| object.get("isRollingBallCorner"))
        .and_then(Value::as_bool)
        .unwrap_or(true);
    let def = FilletDef {
        is_rolling_ball_corner,
        body: FilletBody::Rule(RuleFilletDef {
            rule_type,
            topology_type,
            is_constant_radius,
            faces_or_features: all,
            faces_or_features_one: one,
            faces_or_features_two: two,
        }),
    };
    let refs: Vec<&str> = expressions.iter().map(String::as_str).collect();
    let key = match design.add_fillet(def, &refs) {
        Ok(key) => key,
        Err(e) => return failure_object(format!("the rule fillet could not be created: {e}")),
    };
    let mut result = created(design, key, "rule fillet created", tokens);
    result.insert("filletType".to_owned(), json!("ruleFillet"));
    Value::Object(result)
}

/// The fillet reader (§3.6 `detailed`): the feature's base record, then its edge sets,
/// full-round face sets or rule settings.
#[must_use]
pub fn read_fillet(design: &Design, key: EntryKey, tokens: &mut TokenCache) -> Option<Value> {
    let (BlendDef::Fillet(def), params) = design.blend_definition(key)? else {
        return None;
    };
    let mut out = Map::new();
    out.insert("success".to_owned(), json!(true));
    out.insert(
        "featureName".to_owned(),
        json!(design.entry_name(key).unwrap_or_default()),
    );
    if let Some(token) = design.entity_token(key) {
        out.insert("entityToken".to_owned(), json!(tokens.encode(&token)));
    }
    if let Ok(index) = design.entry_item_index(key)
        && index >= 0
    {
        out.insert("timelineIndex".to_owned(), json!(index));
    }
    out.insert(
        "isSuppressed".to_owned(),
        json!(design.is_suppressed(key).unwrap_or(false)),
    );
    out.insert(
        "isRollingBallCorner".to_owned(),
        json!(def.is_rolling_ball_corner),
    );
    let expression = |p: Option<&ParamKey>| -> Value {
        p.and_then(|p| design.parameter_expression(*p).ok())
            .map_or(Value::Null, |e| json!(e))
    };
    match &def.body {
        FilletBody::EdgeSets(sets) => {
            let mut next = params.iter();
            let mut list = Vec::new();
            for (i, set) in sets.iter().enumerate() {
                let mut entry = Map::new();
                entry.insert("exists".to_owned(), json!(true));
                entry.insert(
                    "continuity".to_owned(),
                    json!(if set.continuity == 2 {
                        "curvature"
                    } else {
                        "tangent"
                    }),
                );
                entry.insert("isTangentChain".to_owned(), json!(set.is_tangent_chain));
                entry.insert("tangencyWeight".to_owned(), expression(next.next()));
                match set.kind {
                    FilletEdgeSetKind::ConstantRadius => {
                        entry.insert("type".to_owned(), json!("constant"));
                        entry.insert("radius".to_owned(), expression(next.next()));
                    }
                    FilletEdgeSetKind::VariableRadius => {
                        entry.insert("type".to_owned(), json!("variable"));
                        entry.insert("startRadius".to_owned(), expression(next.next()));
                        entry.insert("endRadius".to_owned(), expression(next.next()));
                        let radii: Vec<Option<&ParamKey>> =
                            (0..set.mid_count).map(|_| next.next()).collect();
                        let positions: Vec<Option<&ParamKey>> =
                            (0..set.mid_count).map(|_| next.next()).collect();
                        if set.mid_count > 0 {
                            let mids: Vec<Value> = radii
                                .iter()
                                .zip(&positions)
                                .map(|(r, p)| {
                                    let position = p
                                        .and_then(|p| design.parameter_value(*p).ok())
                                        .unwrap_or(0.0);
                                    json!({"position": position, "radius": expression(*r)})
                                })
                                .collect();
                            entry.insert("midPointRadii".to_owned(), json!(mids));
                            entry.insert("midPointCount".to_owned(), json!(set.mid_count));
                        }
                    }
                    FilletEdgeSetKind::ChordLength => {
                        entry.insert("type".to_owned(), json!("chord"));
                        entry.insert("chordLength".to_owned(), expression(next.next()));
                    }
                    FilletEdgeSetKind::Asymmetric => {
                        entry.insert("type".to_owned(), json!("asymmetric"));
                        entry.insert("continuity".to_owned(), json!("tangent"));
                        entry.insert("offsetOne".to_owned(), expression(next.next()));
                        entry.insert("offsetTwo".to_owned(), expression(next.next()));
                        entry.insert("isFlipped".to_owned(), json!(set.is_flipped));
                    }
                }
                entry.insert("index".to_owned(), json!(i));
                list.push(Value::Object(entry));
            }
            out.insert("edgeSets".to_owned(), json!(list));
            out.insert("edgeSetCount".to_owned(), json!(sets.len()));
            // The fillet type is the first edge set's type in the query's words.
            let fillet_type = match sets.first().map(|s| s.kind) {
                Some(FilletEdgeSetKind::ConstantRadius) => "constantRadius",
                Some(FilletEdgeSetKind::VariableRadius) => "variableRadius",
                Some(FilletEdgeSetKind::ChordLength) => "chordLength",
                Some(FilletEdgeSetKind::Asymmetric) => "asymmetric",
                None => "unknown",
            };
            out.insert("filletType".to_owned(), json!(fillet_type));
        }
        FilletBody::FullRound(sets) => {
            out.insert("filletType".to_owned(), json!("fullRound"));
            let list: Vec<Value> = sets
                .iter()
                .enumerate()
                .map(|(i, s)| {
                    let ids = |faces: &[String], tokens: &mut TokenCache| -> Vec<u32> {
                        faces.iter().map(|f| tokens.encode(f)).collect()
                    };
                    json!({
                        "index": i,
                        "centerFace": tokens.encode(&s.center_face),
                        "sideOneFaceCount": s.side_one_faces.len(),
                        "sideTwoFaceCount": s.side_two_faces.len(),
                        "sideOneFaces": ids(&s.side_one_faces, tokens),
                        "sideTwoFaces": ids(&s.side_two_faces, tokens),
                    })
                })
                .collect();
            out.insert("fullRoundFaceSets".to_owned(), json!(list));
            out.insert("faceSetCount".to_owned(), json!(sets.len()));
        }
        FilletBody::Rule(rule) => {
            out.insert("filletType".to_owned(), json!("ruleFillet"));
            let mut info = Map::new();
            info.insert(
                "ruleType".to_owned(),
                json!(if rule.rule_type == 0 {
                    "allEdges"
                } else {
                    "betweenFaces"
                }),
            );
            info.insert(
                "topologyType".to_owned(),
                json!(match rule.topology_type {
                    1 => "roundsOnly",
                    2 => "filletsOnly",
                    _ => "roundsAndFillets",
                }),
            );
            info.insert(
                "isConstantRadius".to_owned(),
                json!(rule.is_constant_radius),
            );
            if rule.is_constant_radius {
                info.insert("radius".to_owned(), expression(params.first()));
            } else {
                info.insert("asymmetricOffsetOne".to_owned(), expression(params.first()));
                info.insert("asymmetricOffsetTwo".to_owned(), expression(params.get(1)));
            }
            out.insert("ruleFilletInfo".to_owned(), Value::Object(info));
        }
    }
    Some(Value::Object(out))
}

/// The `detailed` record of one feature (§3.6): the fillet or chamfer reader's result
/// when it reads, otherwise the feature's name and token.
#[must_use]
pub fn detailed(design: &Design, key: EntryKey, word: &str, tokens: &mut TokenCache) -> Value {
    let read = match word {
        "fillet" => read_fillet(design, key, tokens),
        "chamfer" => query_chamfer(design, key, tokens),
        _ => None,
    };
    if let Some(read) = read {
        return read;
    }
    let mut fallback = Map::new();
    fallback.insert(
        "name".to_owned(),
        json!(design.entry_name(key).unwrap_or_default()),
    );
    if let Some(token) = design.entity_token(key) {
        fallback.insert("entityToken".to_owned(), json!(tokens.encode(&token)));
    }
    Value::Object(fallback)
}

#[cfg(test)]
mod tests {
    use super::*;
    use cw_design::NewDesignOptions;

    fn edge(tokens: &mut TokenCache, name: &str) -> u32 {
        tokens.encode(name)
    }

    #[test]
    fn a_chamfer_is_created_from_its_edges_and_read_back_in_detail() {
        let mut design = Design::new(NewDesignOptions::default());
        let mut tokens = TokenCache::new();
        let e = edge(&mut tokens, "edge-a");
        let value = create_chamfer(
            &mut design,
            &json!({"edgeTokens": [e, 999_999], "offset": "2 mm"}),
            &mut tokens,
        );
        assert_eq!(value["success"], true, "{value}");
        assert_eq!(value["featureName"], "Chamfer1");
        assert_eq!(value["edgeSets"][0]["type"], "equalDistance");
        assert_eq!(value["edgeSets"][0]["edgeCount"], 1);
        assert_eq!(value["edgeSets"][0]["tangentChain"], true);
        assert_eq!(value["statistics"]["validEdgeCount"], 1);
        assert_eq!(value["statistics"]["invalidEdgeCount"], 1);
        assert_eq!(value["failedEdges"], json!([999_999]));
        let key = design.entries()[0];
        let detailed = detailed(&design, key, "chamfer", &mut tokens);
        let set = &detailed["feature"]["edgeSets"][0];
        assert_eq!(detailed["success"], true);
        assert_eq!(set["type"], "equalDistance");
        assert_eq!(set["offsetExpression"], "2 mm");
        assert!((set["offsetCm"].as_f64().unwrap() - 0.2).abs() < 1e-12);
        assert_eq!(detailed["feature"]["edgeSetCount"], 1);
        assert_eq!(detailed["feature"]["isSuppressed"], false);
    }

    #[test]
    fn a_chamfer_without_usable_edges_or_offset_is_refused() {
        let mut design = Design::new(NewDesignOptions::default());
        let mut tokens = TokenCache::new();
        let value = create_chamfer(&mut design, &json!({"edgeTokens": [5]}), &mut tokens);
        assert_eq!(value["success"], false);
        assert_eq!(value["failedEdges"], json!([5]));
        let e = edge(&mut tokens, "edge-a");
        let value = create_chamfer(&mut design, &json!({"edgeTokens": [e]}), &mut tokens);
        assert_eq!(value["success"], false, "an empty offset does not evaluate");
        assert!(design.entries().is_empty());
    }

    #[test]
    fn each_fillet_map_key_becomes_one_edge_set_in_object_order() {
        let mut design = Design::new(NewDesignOptions::default());
        let mut tokens = TokenCache::new();
        let a = edge(&mut tokens, "edge-a");
        let b = edge(&mut tokens, "edge-b");
        let value = create_fillet(
            &mut design,
            &json!({"filletType": "constantRadius",
                    "edgeRadiusMap": {"3 mm": [a], "1 mm": [b]},
                    "continuity": "curvature"}),
            &mut tokens,
        );
        assert_eq!(value["success"], true, "{value}");
        assert_eq!(value["statistics"]["totalEdgeSets"], 2);
        assert_eq!(value["statistics"]["filletType"], "constantRadius");
        assert_eq!(value["statistics"]["isRollingBallCorner"], true);
        let key = design.entries()[0];
        let read = detailed(&design, key, "fillet", &mut tokens);
        assert_eq!(read["filletType"], "constantRadius");
        assert_eq!(read["edgeSetCount"], 2);
        assert_eq!(read["edgeSets"][0]["radius"], "3 mm");
        assert_eq!(read["edgeSets"][1]["radius"], "1 mm");
        assert_eq!(read["edgeSets"][1]["index"], 1);
        assert_eq!(read["edgeSets"][0]["type"], "constant");
        assert_eq!(read["edgeSets"][0]["continuity"], "curvature");
        assert_eq!(read["edgeSets"][0]["tangencyWeight"], "1.0");
        assert_eq!(read["edgeSets"][0]["isTangentChain"], true);
    }

    #[test]
    fn variable_and_asymmetric_fillets_read_back_their_values() {
        let mut design = Design::new(NewDesignOptions::default());
        let mut tokens = TokenCache::new();
        let a = edge(&mut tokens, "edge-a");
        let value = create_fillet(
            &mut design,
            &json!({"filletType": "variableRadius",
                    "edgeVariableRadiusMap": {"1 mm,2 mm": [a]},
                    "midPointRadii": {a.to_string(): [{"position": 0.5, "radius": "3 mm"}]}}),
            &mut tokens,
        );
        assert_eq!(value["success"], true, "{value}");
        let key = design.entries()[0];
        let read = detailed(&design, key, "fillet", &mut tokens);
        let set = &read["edgeSets"][0];
        assert_eq!(set["type"], "variable");
        assert_eq!(set["startRadius"], "1 mm");
        assert_eq!(set["endRadius"], "2 mm");
        assert_eq!(set["midPointCount"], 1);
        assert_eq!(set["midPointRadii"][0]["radius"], "3 mm");
        assert!(
            (set["midPointRadii"][0]["position"].as_f64().unwrap() - 0.5).abs() < 1e-12,
            "{set}"
        );

        let value = create_fillet(
            &mut design,
            &json!({"filletType": "asymmetric", "isFlipped": true,
                    "edgeAsymmetricMap": {"1 mm, 4 mm": [a]}, "continuity": "curvature"}),
            &mut tokens,
        );
        assert_eq!(value["success"], true, "{value}");
        let key = design.entries()[1];
        let read = detailed(&design, key, "fillet", &mut tokens);
        let set = &read["edgeSets"][0];
        assert_eq!(read["filletType"], "asymmetric");
        assert_eq!(set["offsetOne"], "1 mm");
        assert_eq!(set["offsetTwo"], "4 mm");
        assert_eq!(set["isFlipped"], true);
        // Asymmetric sets are tangent-continuous only.
        assert_eq!(set["continuity"], "tangent");
    }

    #[test]
    fn full_round_and_rule_fillets_read_back_their_settings() {
        let mut design = Design::new(NewDesignOptions::default());
        let mut tokens = TokenCache::new();
        let c = edge(&mut tokens, "face-c");
        let s1 = edge(&mut tokens, "face-1");
        let s2 = edge(&mut tokens, "face-2");
        let value = create_fillet(
            &mut design,
            &json!({"filletType": "fullRound",
                    "fullRoundFaces": [{"centerFace": c, "sideOneFaces": [s1], "sideTwoFaces": [s2]}]}),
            &mut tokens,
        );
        assert_eq!(value["success"], true, "{value}");
        let read = detailed(&design, design.entries()[0], "fillet", &mut tokens);
        assert_eq!(read["filletType"], "fullRound");
        assert_eq!(read["faceSetCount"], 1);
        assert_eq!(read["fullRoundFaceSets"][0]["centerFace"], c);
        assert_eq!(read["fullRoundFaceSets"][0]["sideOneFaces"], json!([s1]));

        let value = create_fillet(
            &mut design,
            &json!({"filletType": "ruleFillet",
                    "ruleFilletConfig": {"ruleType": "betweenFaces",
                        "facesOrFeaturesOne": [s1], "facesOrFeaturesTwo": [s2],
                        "asymmetricOffsets": {"offsetOne": "1 mm", "offsetTwo": "2 mm"},
                        "topologyType": "filletsOnly"}}),
            &mut tokens,
        );
        assert_eq!(value["success"], true, "{value}");
        let read = detailed(&design, design.entries()[1], "fillet", &mut tokens);
        let info = &read["ruleFilletInfo"];
        assert_eq!(read["filletType"], "ruleFillet");
        assert_eq!(info["ruleType"], "betweenFaces");
        assert_eq!(info["topologyType"], "filletsOnly");
        assert_eq!(info["isConstantRadius"], false);
        assert_eq!(info["asymmetricOffsetTwo"], "2 mm");
    }

    #[test]
    fn other_features_detail_as_their_name_and_token() {
        let mut design = Design::new(NewDesignOptions::default());
        let mut tokens = TokenCache::new();
        let key = design
            .add_feature(cw_features::FeatureClass::Extrude, &["1 cm"])
            .unwrap()
            .unwrap();
        let read = detailed(&design, key, "extrude", &mut tokens);
        assert_eq!(read["name"], "Extrude1");
        assert_eq!(read.as_object().unwrap().len(), 2);
    }

    #[test]
    fn a_bad_fillet_type_or_missing_map_is_refused() {
        let mut design = Design::new(NewDesignOptions::default());
        let mut tokens = TokenCache::new();
        let value = create_fillet(&mut design, &json!({}), &mut tokens);
        assert_eq!(value["success"], false);
        let value = create_fillet(&mut design, &json!({"filletType": "round"}), &mut tokens);
        assert_eq!(value["success"], false);
        let value = create_fillet(
            &mut design,
            &json!({"filletType": "chordLength"}),
            &mut tokens,
        );
        assert_eq!(value["success"], false);
        let value = create_fillet(
            &mut design,
            &json!({"filletType": "constantRadius", "edgeRadiusMap": {"1 mm": []},
                    "tangencyWeight": "3"}),
            &mut tokens,
        );
        assert_eq!(value["success"], false, "the weight is outside 0.1 to 2.0");
        assert!(design.entries().is_empty());
    }
}
