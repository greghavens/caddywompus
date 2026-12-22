//! The Update tool (§5): 23 `featureType` values editing the active design.
//!
//! Features are identified by `featureName` (case-sensitive timeline name) or
//! `entityToken` (compressed token, stable across renames). Parametric edits follow the
//! timeline protocol: roll the marker to just before the feature, apply the change, roll
//! forward so downstream features recompute; visibility, highlight, selection and
//! parameter edits do not roll (§5.1). Only `entityTokenBuffer` is expanded here (§5.1).
//!
//! The design layer exposes the light bulb, the timeline controls, the parameters and
//! undo/redo; it has no feature-definition edit API, so the parametric feature types
//! fail with the pin's absence after identification and modification validation.

use std::collections::BTreeMap;
use std::path::Path;

use serde_json::{Map, Value, json};

use cw_design::{ComponentKey, Design, Entity, EntryKey, EntryKind, InsertMode, OccurrenceKey};

use crate::server::failure_object;
use crate::tokens::{TokenBufferStore, TokenCache};

/// The `featureType` enum, in schema order (§5).
pub const UPDATE_FEATURE_TYPES: [&str; 23] = [
    "chamfer",
    "circularPattern",
    "replaceComponent",
    "componentDelete",
    "componentInsert",
    "constructionPlane",
    "extrude",
    "hole",
    "materialAppearance",
    "modelParameter",
    "fillet",
    "rectangularPattern",
    "revolve",
    "visibility",
    "highlight",
    "shell",
    "sketchEntity",
    "userParameter",
    "selectionSet",
    "activeSelection",
    "timeline",
    "undo",
    "redo",
];

/// The parametric types that roll the marker (§5.1).
pub const ROLLING_TYPES: [&str; 10] = [
    "chamfer",
    "circularPattern",
    "constructionPlane",
    "extrude",
    "hole",
    "fillet",
    "rectangularPattern",
    "revolve",
    "shell",
    "sketchEntity",
];

/// The insert transform (§5.9): rotation about X, then Y, then Z, then translation; the
/// translation arrives in millimetres and the placement stores centimetres.
#[must_use]
pub fn insert_transform(
    translation_mm: &[f64; 3],
    rotation_deg: &[f64; 3],
) -> cw_design::Transform {
    let rx = rotation_x(rotation_deg[0]);
    let ry = rotation_y(rotation_deg[1]);
    let rz = rotation_z(rotation_deg[2]);
    // R = Rz * Ry * Rx (X applied first), then T * R.
    let r = multiply(&rz, &multiply(&ry, &rx));
    let t = [
        1.0,
        0.0,
        0.0,
        translation_mm[0] / 10.0, //
        0.0,
        1.0,
        0.0,
        translation_mm[1] / 10.0, //
        0.0,
        0.0,
        1.0,
        translation_mm[2] / 10.0, //
        0.0,
        0.0,
        0.0,
        1.0,
    ];
    multiply(&t, &r)
}

/// Row-major 4x4 product.
fn multiply(a: &[f64; 16], b: &[f64; 16]) -> [f64; 16] {
    let mut out = [0.0; 16];
    for row in 0..4 {
        for col in 0..4 {
            let mut sum = 0.0;
            for k in 0..4 {
                sum += a[row * 4 + k] * b[k * 4 + col];
            }
            out[row * 4 + col] = sum;
        }
    }
    out
}

fn rotation_x(deg: f64) -> [f64; 16] {
    let (s, c) = deg_sin_cos(deg);
    [
        1.0, 0.0, 0.0, 0.0, 0.0, c, -s, 0.0, 0.0, s, c, 0.0, 0.0, 0.0, 0.0, 1.0,
    ]
}

fn rotation_y(deg: f64) -> [f64; 16] {
    let (s, c) = deg_sin_cos(deg);
    [
        c, 0.0, s, 0.0, 0.0, 1.0, 0.0, 0.0, -s, 0.0, c, 0.0, 0.0, 0.0, 0.0, 1.0,
    ]
}

fn rotation_z(deg: f64) -> [f64; 16] {
    let (s, c) = deg_sin_cos(deg);
    [
        c, -s, 0.0, 0.0, s, c, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0,
    ]
}

fn deg_sin_cos(deg: f64) -> (f64, f64) {
    let rad = deg.to_radians();
    (rad.sin(), rad.cos())
}

/// The timeline protocol (§5.1): roll the marker to just before the feature, run the
/// edit, then roll forward so downstream features recompute. The marker returns to its
/// saved position (the roll-forward of a mid-timeline edit; fixture U-87).
pub fn with_timeline_protocol(design: &mut Design, key: EntryKey, apply: impl FnOnce(&mut Design)) {
    let saved = design.marker_position().ok();
    let _ = design.roll_to(key, true);
    apply(design);
    if let Some(position) = saved {
        let _ = design.set_marker_position(position as i64);
    }
}

fn arg_str<'a>(args: &'a Value, key: &str) -> Option<&'a str> {
    args.get(key).and_then(Value::as_str)
}

/// Resolves the target feature (§5): `featureName` (case-sensitive) or `entityToken`
/// (compressed handle). The token wins when both are given.
fn find_feature(design: &Design, args: &Value, tokens: &TokenCache) -> Result<EntryKey, String> {
    if let Some(handle) = args.get("entityToken").and_then(Value::as_u64) {
        let api_token = tokens
            .peek(handle as u32)
            .map(str::to_owned)
            .ok_or("token does not resolve")?;
        let found = design
            .find_entity_by_token(Some(&api_token))
            .map_err(|e| e.to_string())?;
        return found
            .into_iter()
            .next()
            .ok_or("feature not found".to_owned());
    }
    let name = arg_str(args, "featureName").ok_or("featureName or entityToken is required")?;
    for key in design.entries() {
        if design.entry_name(key).map(|n| n == name).unwrap_or(false) {
            return Ok(key);
        }
    }
    Err("feature not found".to_owned())
}

/// Runs one Update call (§5).
pub fn run(
    design: &mut Design,
    args: &Value,
    tokens: &mut TokenCache,
    buffers: &TokenBufferStore,
) -> Value {
    let Some(feature_type) = arg_str(args, "featureType") else {
        return failure_object("missing required property featureType");
    };
    if !UPDATE_FEATURE_TYPES.contains(&feature_type) {
        return failure_object(format!("unknown featureType {feature_type}"));
    }
    let modifications = args
        .get("modifications")
        .and_then(Value::as_object)
        .cloned()
        .unwrap_or_default();
    match feature_type {
        "extrude" | "hole" | "fillet" | "chamfer" | "shell" | "constructionPlane" | "revolve"
        | "circularPattern" | "rectangularPattern" | "sketchEntity" => {
            feature_edit(design, args, tokens, feature_type, &modifications)
        }
        "visibility" => visibility(design, &modifications, tokens, buffers),
        "userParameter" => parameter_update(design, &modifications, true),
        "modelParameter" => parameter_update(design, &modifications, false),
        "timeline" => timeline_update(design, &modifications, tokens),
        "undo" => undo(design),
        "redo" => redo(design),
        "componentInsert" => component_insert(design, args),
        "replaceComponent" => replace_component(design, args),
        "componentDelete" => component_delete(design, args),
        "highlight" => {
            failure_object("highlight is unavailable: the design layer has no appearance system")
        }
        "materialAppearance" => failure_object(
            "materialAppearance is unavailable: the design layer has no material or appearance system",
        ),
        "selectionSet" => {
            failure_object("selectionSet is unavailable: the design layer has no selection-set API")
        }
        "activeSelection" => failure_object(
            "activeSelection is unavailable: there is no active selection in a headless session",
        ),
        _ => unreachable!("featureType checked against UPDATE_FEATURE_TYPES"),
    }
}

/// A parametric feature edit (§5.2–§5.5): identify, require at least one modification,
/// then fail on the absent edit API. Invalid or missing modifications are rejected
/// before any timeline change (§5.1).
fn feature_edit(
    design: &Design,
    args: &Value,
    tokens: &TokenCache,
    feature_type: &str,
    modifications: &Map<String, Value>,
) -> Value {
    let key = match find_feature(design, args, tokens) {
        Ok(key) => key,
        Err(message) => return failure_object(message),
    };
    if modifications.is_empty() {
        return failure_object("at least one modification is required for a feature edit");
    }
    let _ = key;
    failure_object(format!(
        "{feature_type} edits are unavailable: the design layer has no feature-definition edit API"
    ))
}

// =================================================================== visibility (§5.7)

fn visibility(
    design: &mut Design,
    modifications: &Map<String, Value>,
    tokens: &TokenCache,
    buffers: &TokenBufferStore,
) -> Value {
    // Only entityTokenBuffer is expanded in Update (§5.1).
    let mut handles: Vec<u32> = Vec::new();
    if let Some(items) = modifications.get("entityTokens").and_then(Value::as_array) {
        handles.extend(items.iter().filter_map(Value::as_u64).map(|v| v as u32));
    }
    if let Some(Value::String(name)) = modifications.get("entityTokenBuffer")
        && let Some(stored) = buffers.get(name)
    {
        handles.extend(stored.iter().copied());
    }
    if handles.is_empty() {
        return failure_object("missing required property entityTokens");
    }
    // `isVisible` (operation sections) or `show` (batch examples); U-39 accepts both.
    let on = modifications
        .get("isVisible")
        .or_else(|| modifications.get("show"))
        .and_then(Value::as_bool)
        .unwrap_or(true);
    let mut entities = Vec::new();
    let mut errors = Vec::new();
    for handle in handles {
        let Some(api_token) = tokens.peek(handle) else {
            errors.push(json!({"entityToken": handle, "error": "token does not resolve"}));
            continue;
        };
        match design.find_entity_by_token(Some(api_token)) {
            Ok(keys) if !keys.is_empty() => {
                for key in keys {
                    entities.push(Entity::TimelineObject(key));
                }
            }
            _ => errors.push(json!({"entityToken": handle, "error": "entity not found"})),
        }
    }
    // Entities without a light bulb are reported as errors (§5.7).
    entities.retain(|entity| match design.is_light_bulb_on(*entity) {
        Ok(_) => true,
        Err(_) => {
            errors.push(json!({"error": "the entity has no light bulb"}));
            false
        }
    });
    let processed = entities.len();
    match design.set_light_bulb_on(&entities, on) {
        Ok(_) => json!({
            "success": true,
            "message": format!("Set visibility of {processed} entities."),
            "processedCount": processed,
            "errors": errors,
        }),
        Err(error) => failure_object(error.to_string()),
    }
}

// =================================================================== parameters (§5.6)

fn parameter_update(design: &mut Design, modifications: &Map<String, Value>, user: bool) -> Value {
    let Some(items) = modifications.get("parameters").and_then(Value::as_array) else {
        return failure_object("missing required property parameters");
    };
    let mut updated = Vec::new();
    let mut skipped = Vec::new();
    let mut warnings = Vec::new();
    let mut errors = Vec::new();
    for item in items {
        let Some(name) = item.get("name").and_then(Value::as_str) else {
            errors.push(json!({"name": null, "error": "missing required property name"}));
            continue;
        };
        let found = if user {
            design.user_parameter_by_name(Some(name))
        } else {
            design.model_parameter_by_name(Some(name))
        };
        let key = match found {
            Ok(Some(key)) => key,
            Ok(None) => {
                skipped.push(json!(name));
                continue;
            }
            Err(error) => {
                errors.push(json!({"name": name, "error": error.to_string()}));
                continue;
            }
        };
        // Units cannot be changed (§5.6): a unit field is ignored with a warning.
        if item.get("unit").is_some() {
            warnings.push(json!({"name": name, "warning": "units cannot be changed"}));
        }
        let expression = item.get("expression").and_then(Value::as_str);
        let comment = item.get("comment").and_then(Value::as_str);
        let favorite = item.get("isFavorite").and_then(Value::as_bool);
        if expression.is_none() && comment.is_none() && favorite.is_none() {
            // A name-only entry (U-81): reported as skipped with a warning.
            skipped.push(json!(name));
            warnings.push(json!({"name": name, "warning": "the entry changes nothing"}));
            continue;
        }
        let mut entry_errors = Vec::new();
        if let Some(text) = expression
            && let Err(error) = design.set_parameter_expression(key, text)
        {
            entry_errors.push(error.to_string());
        }
        if let Some(text) = comment
            && let Err(error) = design.set_parameter_comment(key, text)
        {
            entry_errors.push(error.to_string());
        }
        if let Some(flag) = favorite
            && let Err(error) = design.set_parameter_favorite(key, flag)
        {
            entry_errors.push(error.to_string());
        }
        if entry_errors.is_empty() {
            updated.push(json!(name));
        } else {
            errors.push(json!({"name": name, "error": entry_errors}));
        }
    }
    let success_count = updated.len();
    let error_count = errors.len();
    json!({
        "success": errors.is_empty(),
        "successCount": success_count,
        "errorCount": error_count,
        "updatedParameters": updated,
        "skippedParameters": skipped,
        "warnings": warnings,
        "errors": errors,
    })
}

// =================================================================== timeline (§5.8)

/// Resolves an item from `entityToken` or `timelineIndex` (§5.8). The token wins when
/// both are given (U-83 fixture).
fn resolve_item(
    design: &Design,
    modifications: &Map<String, Value>,
    tokens: &TokenCache,
) -> Result<EntryKey, String> {
    if let Some(handle) = modifications.get("entityToken").and_then(Value::as_u64) {
        let api_token = tokens
            .peek(handle as u32)
            .map(str::to_owned)
            .ok_or("token does not resolve")?;
        let found = design
            .find_entity_by_token(Some(&api_token))
            .map_err(|e| e.to_string())?;
        return found.into_iter().next().ok_or("item not found".to_owned());
    }
    if let Some(index) = modifications.get("timelineIndex").and_then(Value::as_u64) {
        return design
            .timeline_item(index as usize)
            .map_err(|e| e.to_string())?
            .ok_or("item not found".to_owned());
    }
    Err("entityToken or timelineIndex is required".to_owned())
}

fn timeline_update(
    design: &mut Design,
    modifications: &Map<String, Value>,
    tokens: &TokenCache,
) -> Value {
    let Some(action) = modifications.get("action").and_then(Value::as_str) else {
        return failure_object("missing required property action");
    };
    match action {
        "suppress" | "unsuppress" => {
            let suppressed = action == "suppress";
            let mut keys: Vec<EntryKey> = Vec::new();
            if let Some(items) = modifications.get("entityTokens").and_then(Value::as_array) {
                for item in items {
                    let Some(handle) = item.as_u64() else {
                        continue;
                    };
                    if let Some(api_token) = tokens.peek(handle as u32)
                        && let Ok(found) = design.find_entity_by_token(Some(api_token))
                    {
                        keys.extend(found);
                    }
                }
            }
            if let Some(items) = modifications
                .get("timelineIndices")
                .and_then(Value::as_array)
            {
                for item in items {
                    let Some(index) = item.as_u64() else { continue };
                    if let Ok(Some(key)) = design.timeline_item(index as usize) {
                        keys.push(key);
                    }
                }
            }
            let requested = keys.len();
            let mut success_count = 0;
            for key in keys {
                if matches!(design.set_entry_suppressed(key, suppressed), Ok(true)) {
                    success_count += 1;
                }
            }
            json!({
                "success": true,
                "action": action,
                "successCount": success_count,
                "requestedCount": requested,
            })
        }
        "moveMarker" => {
            let position = modifications.get("position");
            let target: i64 = match position {
                Some(Value::String(text)) => match text.to_lowercase().as_str() {
                    "beginning" => 0,
                    "end" => match design.timeline_count() {
                        Ok(total) => total as i64,
                        Err(error) => return failure_object(error.to_string()),
                    },
                    _ => return failure_object(format!("invalid position {text}")),
                },
                Some(Value::Number(number)) => match number.as_i64() {
                    Some(value) => value,
                    None => return failure_object("invalid position"),
                },
                _ => return failure_object("missing required property position"),
            };
            match design.set_marker_position(target) {
                Ok(_) => match design.marker_position() {
                    Ok(marker) => json!({
                        "success": true,
                        "action": action,
                        "newMarkerPosition": marker,
                    }),
                    Err(error) => failure_object(error.to_string()),
                },
                Err(error) => failure_object(error.to_string()),
            }
        }
        "reorder" => {
            let key = match resolve_item(design, modifications, tokens) {
                Ok(key) => key,
                Err(message) => return failure_object(message),
            };
            let Some(before) = modifications.get("beforeIndex").and_then(Value::as_i64) else {
                return failure_object("missing required property beforeIndex");
            };
            // The API canReorder test runs first (§5.8).
            match design.can_reorder(key, before) {
                Ok(true) => {}
                Ok(false) => return failure_object("the move is blocked by dependencies"),
                Err(error) => return failure_object(error.to_string()),
            }
            match design.reorder(key, before) {
                Ok(_) => {
                    let name = design.entry_name(key).unwrap_or_default();
                    let new_index = design.entry_item_index(key).unwrap_or(-1);
                    json!({
                        "success": true,
                        "action": action,
                        "itemName": name,
                        "newIndex": new_index,
                    })
                }
                Err(error) => failure_object(error.to_string()),
            }
        }
        "createGroup" => {
            let Some(start) = modifications.get("startIndex").and_then(Value::as_i64) else {
                return failure_object("missing required property startIndex");
            };
            let Some(end) = modifications.get("endIndex").and_then(Value::as_i64) else {
                return failure_object("missing required property endIndex");
            };
            match design.add_timeline_group(start, end) {
                Ok(key) => {
                    let name = modifications
                        .get("groupName")
                        .and_then(Value::as_str)
                        .map(|name| {
                            design
                                .set_entry_name(key, name)
                                .map(|_| name.to_owned())
                                .unwrap_or_else(|_| name.to_owned())
                        })
                        .unwrap_or_default();
                    // groupIndex: the group's position among the groups (pin: the
                    // design layer reports groups by count, not by timeline index).
                    let group_index = design
                        .timeline_groups_count()
                        .map(|count| count.saturating_sub(1) as i64)
                        .unwrap_or(-1);
                    json!({
                        "success": true,
                        "action": action,
                        "groupIndex": group_index,
                        "groupName": name,
                    })
                }
                Err(error) => failure_object(error.to_string()),
            }
        }
        "deleteGroup" | "collapseGroup" | "expandGroup" => {
            let key = match resolve_item(design, modifications, tokens) {
                Ok(key) => key,
                Err(message) => return failure_object(message),
            };
            if !matches!(design.entry_kind(key), Some(EntryKind::Group)) {
                return failure_object("the item is not a group");
            }
            let name = design.entry_name(key).unwrap_or_default();
            let result = match action {
                "deleteGroup" => {
                    let contents = modifications
                        .get("deleteContents")
                        .and_then(Value::as_bool)
                        .unwrap_or(false);
                    design.delete_group(key, contents).map(|_| None)
                }
                "collapseGroup" => design.set_collapsed(key, true).map(|_| Some(true)),
                _ => design.set_collapsed(key, false).map(|_| Some(false)),
            };
            match result {
                Ok(is_collapsed) => {
                    let mut object = Map::new();
                    object.insert("success".to_owned(), json!(true));
                    object.insert("action".to_owned(), json!(action));
                    object.insert("groupName".to_owned(), json!(name));
                    if let Some(collapsed) = is_collapsed {
                        object.insert("isCollapsed".to_owned(), json!(collapsed));
                    }
                    Value::Object(object)
                }
                Err(error) => failure_object(error.to_string()),
            }
        }
        "rollTo" => {
            let key = match resolve_item(design, modifications, tokens) {
                Ok(key) => key,
                Err(message) => return failure_object(message),
            };
            let roll_before = modifications
                .get("rollBefore")
                .and_then(Value::as_bool)
                .unwrap_or(true);
            match design.roll_to(key, roll_before) {
                Ok(_) => match design.marker_position() {
                    Ok(marker) => {
                        let name = design.entry_name(key).unwrap_or_default();
                        json!({
                            "success": true,
                            "action": action,
                            "itemName": name,
                            "newMarkerPosition": marker,
                        })
                    }
                    Err(error) => failure_object(error.to_string()),
                },
                Err(error) => failure_object(error.to_string()),
            }
        }
        other => failure_object(format!("unknown timeline action {other}")),
    }
}

// =================================================================== undo/redo (§5.10)

/// The undo/redo result flags (§5.10), read after the call: `canUndo` from the undo
/// stack. The design layer has no redo-stack peek, so `canRedo` is false here and the
/// server, which counts undos and redos, fills it in.
fn flags(design: &Design) -> (bool, bool) {
    (!design.undo_labels().is_empty(), false)
}

fn undo(design: &mut Design) -> Value {
    match design.undo() {
        Ok(true) => {
            let (can_undo, can_redo) = flags(design);
            json!({
                "success": true,
                "message": "Undid the last transaction.",
                "canUndo": can_undo,
                "canRedo": can_redo,
            })
        }
        Ok(false) | Err(_) => {
            let (can_undo, can_redo) = flags(design);
            json!({
                "success": false,
                "error": "there is nothing to undo",
                "canUndo": can_undo,
                "canRedo": can_redo,
            })
        }
    }
}

fn redo(design: &mut Design) -> Value {
    match design.redo() {
        Ok(true) => {
            let (can_undo, can_redo) = flags(design);
            json!({
                "success": true,
                "message": "Redid the last undone transaction.",
                "canUndo": can_undo,
                "canRedo": can_redo,
            })
        }
        Ok(false) | Err(_) => {
            let (can_undo, can_redo) = flags(design);
            json!({
                "success": false,
                "error": "there is nothing to redo",
                "canUndo": can_undo,
                "canRedo": can_redo,
            })
        }
    }
}

// =================================================================== components (§5.9)

/// The two `failureReason` values the component tools report (§5.9): a missing, empty
/// or wrongly shaped required input carries `InvalidParameterValue`; an optional input
/// of the wrong JSON type carries `UnknownError`. Failures found while carrying the call
/// out (an unresolved path, a missing file, a refused edit) carry no `failureReason`.
const INVALID_PARAMETER_VALUE: &str = "InvalidParameterValue";
const UNKNOWN_ERROR: &str = "UnknownError";

/// The component failure shape (§5.9): the failure object plus a `failureReason`.
fn component_failure(error: impl Into<String>, reason: &str) -> Value {
    json!({
        "success": false,
        "error": error.into(),
        "failureReason": reason,
    })
}

/// The deepest occurrence level the path walk searches (§5.9): occurrences at or below
/// this depth are not searched.
const OCCURRENCE_SEARCH_DEPTH: usize = 100;

/// Resolves an occurrence path (§5.9): a `/`-joined chain of occurrence names. A
/// pre-order walk from the root builds the full path of every occurrence; the first one
/// whose full path equals the string or ends with it right after a `/` wins, so a short
/// occurrence name matches the last segment of a full path. `None` when nothing matches.
fn resolve_occurrence_path(design: &Design, path: &str) -> Option<OccurrenceKey> {
    // The live occurrences grouped by their holder, in creation order.
    let mut held_by: BTreeMap<ComponentKey, Vec<OccurrenceKey>> = BTreeMap::new();
    for key in design.occurrences() {
        if let Ok(holder) = design.occurrence_source_component(key) {
            held_by.entry(holder).or_default().push(key);
        }
    }
    let mut found = None;
    walk_occurrences(
        design,
        design.root_component_key(),
        "",
        path,
        &held_by,
        0,
        &mut found,
    );
    found
}

/// The pre-order walk of [`resolve_occurrence_path`]: the occurrences `holder` holds in
/// creation order, each with its `/`-joined full path, then the walk descends into the
/// component each occurrence places. An occurrence whose component does not resolve is
/// skipped with its subtree.
fn walk_occurrences(
    design: &Design,
    holder: ComponentKey,
    prefix: &str,
    wanted: &str,
    held_by: &BTreeMap<ComponentKey, Vec<OccurrenceKey>>,
    depth: usize,
    found: &mut Option<OccurrenceKey>,
) {
    if depth >= OCCURRENCE_SEARCH_DEPTH {
        return;
    }
    let suffix = format!("/{wanted}");
    for key in held_by.get(&holder).into_iter().flatten() {
        if found.is_some() {
            return;
        }
        let name = design.occurrence_name(*key).unwrap_or_default();
        let full = if prefix.is_empty() {
            name
        } else {
            format!("{prefix}/{name}")
        };
        if full == wanted || full.ends_with(&suffix) {
            *found = Some(*key);
            return;
        }
        if let Ok(placed) = design.occurrence_component(*key) {
            walk_occurrences(design, placed, &full, wanted, held_by, depth + 1, found);
        }
    }
}

/// The target occurrence path (§5.9), shared by `replaceComponent` and
/// `componentDelete`: a non-empty `featureName` wins, otherwise
/// `modifications.targetOccurrencePath`. `None` when neither is a string.
fn target_path(args: &Value, modifications: Option<&Map<String, Value>>) -> Option<String> {
    arg_str(args, "featureName")
        .filter(|name| !name.is_empty())
        .or_else(|| {
            modifications?
                .get("targetOccurrencePath")
                .and_then(Value::as_str)
        })
        .map(str::to_owned)
}

/// The error for a component call without a target (§5.9): checked before the
/// modifications; a `targetOccurrencePath` that is not a string is a type error.
fn target_missing(modifications: Option<&Map<String, Value>>) -> Value {
    if modifications
        .and_then(|m| m.get("targetOccurrencePath"))
        .is_some_and(|value| !value.is_string())
    {
        return component_failure("targetOccurrencePath must be a string", UNKNOWN_ERROR);
    }
    component_failure(
        "featureName or targetOccurrencePath is required",
        INVALID_PARAMETER_VALUE,
    )
}

/// The `+`-joined full path name of an occurrence (§5.9): the occurrence names from
/// the root context down to it, joined with `+`. An occurrence key
/// carries only the leaf, so the holder chain is walked up: each holder is placed by
/// its first live occurrence in creation order.
fn full_path_name(design: &Design, key: OccurrenceKey) -> String {
    let root = design.root_component_key();
    let mut names: Vec<String> = Vec::new();
    let mut current = Some(key);
    while let Some(k) = current {
        names.push(design.occurrence_name(k).unwrap_or_default());
        let holder = match design.occurrence_source_component(k) {
            Ok(holder) => holder,
            Err(_) => break,
        };
        if holder == root {
            break;
        }
        current = design.occurrences().into_iter().find(|y| {
            design
                .occurrence_component(*y)
                .is_ok_and(|placed| placed == holder)
        });
    }
    names.reverse();
    names.join("+")
}

/// The insert transform from the `transform` modification (§5.9): the identity when the
/// value is not an object; `translation` (millimetres) and `rotation` (degrees) apply
/// only when each is an array of exactly three numbers.
fn insert_transform_from(transform: Option<&Value>) -> cw_design::Transform {
    let Some(object) = transform.and_then(Value::as_object) else {
        return cw_design::types::IDENTITY;
    };
    let triple = |key: &str| -> [f64; 3] {
        object
            .get(key)
            .and_then(Value::as_array)
            .filter(|items| items.len() == 3)
            .and_then(|items| {
                let mut out = [0.0; 3];
                for (slot, item) in out.iter_mut().zip(items) {
                    *slot = item.as_f64()?;
                }
                Some(out)
            })
            .unwrap_or([0.0; 3])
    };
    insert_transform(&triple("translation"), &triple("rotation"))
}

/// `componentInsert` (§5.9): inserts a local design file into the active design.
///
/// The modifications are an object: `fileId` is a local file path,
/// `parentOccurrencePath` selects the parent occurrence (the root when omitted or not a
/// non-empty string), `isReferencedComponent` defaults to true and `transform`
/// composes the placement. The success keys are alphabetical.
fn component_insert(design: &mut Design, args: &Value) -> Value {
    let Some(modifications) = args.get("modifications").and_then(Value::as_object) else {
        return component_failure(
            "missing required property modifications",
            INVALID_PARAMETER_VALUE,
        );
    };
    let Some(file_id) = modifications.get("fileId").and_then(Value::as_str) else {
        return component_failure("missing required property fileId", INVALID_PARAMETER_VALUE);
    };
    if file_id.is_empty() {
        return component_failure("fileId must not be empty", INVALID_PARAMETER_VALUE);
    }
    let referenced = match modifications.get("isReferencedComponent") {
        Some(value) => match value.as_bool() {
            Some(flag) => flag,
            None => {
                return component_failure("isReferencedComponent must be a boolean", UNKNOWN_ERROR);
            }
        },
        None => true,
    };
    let parent = match modifications
        .get("parentOccurrencePath")
        .and_then(Value::as_str)
    {
        Some(path) if !path.is_empty() => {
            let Some(key) = resolve_occurrence_path(design, path) else {
                return failure_object(format!(
                    "the parentOccurrencePath {path} does not resolve to an occurrence; omit it to insert into the root"
                ));
            };
            match design.occurrence_component(key) {
                Ok(component) => component,
                Err(error) => return failure_object(error.to_string()),
            }
        }
        _ => design.root_component_key(),
    };
    if !Path::new(file_id).is_file() {
        return failure_object(format!("the file {file_id} does not exist"));
    }
    let mode = if referenced {
        InsertMode::Referenced
    } else {
        InsertMode::Embedded
    };
    let transform = insert_transform_from(modifications.get("transform"));
    match design.add_by_insert(parent, Path::new(file_id), transform, mode) {
        Ok(key) => json!({
            "fileId": file_id,
            "fullPathName": full_path_name(design, key),
            "isReferencedComponent": referenced,
            "message": format!("Inserted {file_id}."),
            "occurrenceName": design.occurrence_name(key).unwrap_or_default(),
            "success": true,
        }),
        Err(error) => failure_object(error.to_string()),
    }
}

/// `replaceComponent` (§5.9): replaces a referenced component with another local design
/// file. The target, resolved from `featureName` or `targetOccurrencePath`, must be an
/// external reference; the replacement is inserted at the target's placement. With
/// `allInstances` every occurrence of the target's component is replaced. The success
/// keys are alphabetical.
fn replace_component(design: &mut Design, args: &Value) -> Value {
    let modifications = args.get("modifications").and_then(Value::as_object);
    let Some(target) = target_path(args, modifications) else {
        return target_missing(modifications);
    };
    if modifications.is_none() {
        return component_failure(
            "missing required property modifications",
            INVALID_PARAMETER_VALUE,
        );
    }
    let Some(file_id) = modifications
        .and_then(|m| m.get("replacementFileId"))
        .and_then(Value::as_str)
    else {
        return component_failure(
            "missing required property replacementFileId",
            INVALID_PARAMETER_VALUE,
        );
    };
    if file_id.is_empty() {
        return component_failure(
            "replacementFileId must not be empty",
            INVALID_PARAMETER_VALUE,
        );
    }
    let all_instances = match modifications.and_then(|m| m.get("allInstances")) {
        Some(value) => match value.as_bool() {
            Some(flag) => flag,
            None => return component_failure("allInstances must be a boolean", UNKNOWN_ERROR),
        },
        None => false,
    };
    let target_key = match resolve_occurrence_path(design, &target) {
        Some(key) => key,
        None => {
            return failure_object(format!("the occurrence {target} does not resolve"));
        }
    };
    if !Path::new(file_id).is_file() {
        return failure_object(format!("the file {file_id} does not exist"));
    }
    match design.occurrence_is_referenced(target_key) {
        Ok(true) => {}
        Ok(false) => {
            return failure_object("the target occurrence is not an external reference");
        }
        Err(error) => return failure_object(error.to_string()),
    }
    // The occurrences to replace: the target, or every occurrence of its component.
    let component = match design.occurrence_component(target_key) {
        Ok(component) => component,
        Err(error) => return failure_object(error.to_string()),
    };
    let occurrences: Vec<OccurrenceKey> = if all_instances {
        design
            .occurrences()
            .into_iter()
            .filter(|key| {
                design
                    .occurrence_component(*key)
                    .is_ok_and(|c| c == component)
            })
            .collect()
    } else {
        vec![target_key]
    };
    for key in occurrences {
        // The replacement takes the target's place: the same holder and placement.
        let parent = match design.occurrence_source_component(key) {
            Ok(parent) => parent,
            Err(error) => return failure_object(error.to_string()),
        };
        let transform = match design.occurrence_transform(key) {
            Ok(transform) => transform,
            Err(error) => return failure_object(error.to_string()),
        };
        if let Err(error) = design.delete_occurrence(key) {
            return failure_object(error.to_string());
        }
        if let Err(error) = design.add_by_insert(
            parent,
            Path::new(file_id),
            transform,
            InsertMode::Referenced,
        ) {
            return failure_object(error.to_string());
        }
    }
    json!({
        "allInstances": all_instances,
        "message": format!("Replaced the component with {file_id}."),
        "replacementFileId": file_id,
        "success": true,
        "targetOccurrencePath": target,
    })
}

/// `componentDelete` (§5.9): deletes the targeted occurrence. The target is resolved
/// from `featureName` or `modifications.targetOccurrencePath`.
fn component_delete(design: &mut Design, args: &Value) -> Value {
    let modifications = args.get("modifications").and_then(Value::as_object);
    let Some(target) = target_path(args, modifications) else {
        return target_missing(modifications);
    };
    let key = match resolve_occurrence_path(design, &target) {
        Some(key) => key,
        None => {
            return failure_object(format!("the occurrence {target} does not resolve"));
        }
    };
    match design.delete_occurrence(key) {
        Ok(true) => json!({
            "message": format!("Deleted {target}."),
            "success": true,
        }),
        Ok(false) => failure_object("the occurrence was not deleted"),
        Err(error) => failure_object(error.to_string()),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use cw_design::{Document, NewDesignOptions};
    use cw_features::FeatureClass;
    use std::path::PathBuf;
    use std::sync::atomic::{AtomicU64, Ordering};

    fn design() -> Design {
        Design::new(NewDesignOptions::default())
    }

    fn token_cache_with(design: &Design) -> TokenCache {
        let mut cache = TokenCache::new();
        for key in design.entries() {
            if let Some(token) = design.entity_token(key) {
                cache.encode(&token);
            }
        }
        cache
    }

    #[test]
    fn update_type_list_matches_the_schema_order() {
        assert_eq!(UPDATE_FEATURE_TYPES.len(), 23);
        assert_eq!(UPDATE_FEATURE_TYPES[0], "chamfer");
        assert_eq!(UPDATE_FEATURE_TYPES[22], "redo");
        assert!(ROLLING_TYPES.contains(&"extrude"));
        assert!(!ROLLING_TYPES.contains(&"visibility"));
    }

    #[test]
    fn missing_feature_type_errors() {
        let mut tokens = TokenCache::new();
        let buffers = TokenBufferStore::new();
        let value = run(&mut design(), &json!({}), &mut tokens, &buffers);
        assert_eq!(value["error"], "missing required property featureType");
    }

    #[test]
    fn feature_edit_requires_identification_and_modifications() {
        let mut tokens = TokenCache::new();
        let buffers = TokenBufferStore::new();
        // No featureName/entityToken: identification error.
        let value = run(
            &mut design(),
            &json!({"featureType": "extrude", "modifications": {"newOperation": "Cut"}}),
            &mut tokens,
            &buffers,
        );
        assert!(
            value["error"]
                .as_str()
                .unwrap()
                .contains("featureName or entityToken")
        );
        // Known feature, no modifications: rejection before any timeline change.
        let mut design = design();
        design.add_feature(FeatureClass::Box, &[]).unwrap();
        let mut tokens = token_cache_with(&design);
        let value = run(
            &mut design,
            &json!({"featureType": "extrude", "featureName": "Box1"}),
            &mut tokens,
            &buffers,
        );
        assert_eq!(
            value["error"],
            "at least one modification is required for a feature edit"
        );
        // With a modification: the edit-API pin.
        let value = run(
            &mut design,
            &json!({"featureType": "extrude", "featureName": "Box1", "modifications": {"newOperation": "Cut"}}),
            &mut tokens,
            &buffers,
        );
        assert!(value["error"].as_str().unwrap().contains("unavailable"));
    }

    #[test]
    fn unknown_feature_errors() {
        let mut tokens = TokenCache::new();
        let buffers = TokenBufferStore::new();
        let value = run(
            &mut design(),
            &json!({"featureType": "extrude", "featureName": "Nope"}),
            &mut tokens,
            &buffers,
        );
        assert_eq!(value["error"], "feature not found");
    }

    #[test]
    fn user_parameter_update_counts() {
        let mut design = design();
        design
            .add_user_parameter("d1", &cw_design::ValueInput::Real(1.0), "cm", "")
            .unwrap();
        let mut tokens = TokenCache::new();
        let buffers = TokenBufferStore::new();
        let value = run(
            &mut design,
            &json!({
                "featureType": "userParameter",
                "modifications": {"parameters": [
                    {"name": "d1", "expression": "2cm"},
                    {"name": "missing", "expression": "1cm"},
                    {"name": "d1"}
                ]}
            }),
            &mut tokens,
            &buffers,
        );
        assert_eq!(value["success"], true);
        assert_eq!(value["successCount"], 1);
        assert_eq!(value["errorCount"], 0);
        assert_eq!(value["updatedParameters"], json!(["d1"]));
        // The missing parameter and the name-only entry are skipped (U-81 pin).
        assert_eq!(value["skippedParameters"].as_array().unwrap().len(), 2);
        assert_eq!(value["warnings"].as_array().unwrap().len(), 1);
    }

    #[test]
    fn model_parameter_update_requires_parameters() {
        let mut tokens = TokenCache::new();
        let buffers = TokenBufferStore::new();
        let value = run(
            &mut design(),
            &json!({"featureType": "modelParameter"}),
            &mut tokens,
            &buffers,
        );
        assert_eq!(value["error"], "missing required property parameters");
    }

    #[test]
    fn timeline_move_marker_to_end() {
        let mut design = design();
        design.add_feature(FeatureClass::Box, &[]).unwrap();
        let mut tokens = TokenCache::new();
        let buffers = TokenBufferStore::new();
        let value = run(
            &mut design,
            &json!({"featureType": "timeline", "modifications": {"action": "moveMarker", "position": "end"}}),
            &mut tokens,
            &buffers,
        );
        assert_eq!(value["success"], true);
        assert_eq!(value["newMarkerPosition"], 1);
        // beginning moves to 0.
        let value = run(
            &mut design,
            &json!({"featureType": "timeline", "modifications": {"action": "moveMarker", "position": "beginning"}}),
            &mut tokens,
            &buffers,
        );
        assert_eq!(value["newMarkerPosition"], 0);
        // An integer position works too.
        let value = run(
            &mut design,
            &json!({"featureType": "timeline", "modifications": {"action": "moveMarker", "position": 1}}),
            &mut tokens,
            &buffers,
        );
        assert_eq!(value["newMarkerPosition"], 1);
    }

    #[test]
    fn timeline_suppress_counts() {
        let mut design = design();
        design.add_feature(FeatureClass::Box, &[]).unwrap();
        let mut tokens = TokenCache::new();
        let buffers = TokenBufferStore::new();
        let value = run(
            &mut design,
            &json!({"featureType": "timeline", "modifications": {"action": "suppress", "timelineIndices": [0]}}),
            &mut tokens,
            &buffers,
        );
        assert_eq!(value["success"], true);
        assert_eq!(value["successCount"], 1);
        assert_eq!(value["requestedCount"], 1);
        assert!(design.is_suppressed(design.entries()[0]).unwrap());
    }

    #[test]
    fn timeline_unknown_action_errors() {
        let mut tokens = TokenCache::new();
        let buffers = TokenBufferStore::new();
        let value = run(
            &mut design(),
            &json!({"featureType": "timeline", "modifications": {"action": "explode"}}),
            &mut tokens,
            &buffers,
        );
        assert!(
            value["error"]
                .as_str()
                .unwrap()
                .contains("unknown timeline action")
        );
    }

    #[test]
    fn timeline_group_actions_need_a_group() {
        let mut design = design();
        design.add_feature(FeatureClass::Box, &[]).unwrap();
        let mut tokens = TokenCache::new();
        let buffers = TokenBufferStore::new();
        let value = run(
            &mut design,
            &json!({"featureType": "timeline", "modifications": {"action": "collapseGroup", "timelineIndex": 0}}),
            &mut tokens,
            &buffers,
        );
        assert_eq!(value["error"], "the item is not a group");
    }

    #[test]
    fn undo_without_history_reports_the_flags() {
        let mut tokens = TokenCache::new();
        let buffers = TokenBufferStore::new();
        let value = run(
            &mut design(),
            &json!({"featureType": "undo"}),
            &mut tokens,
            &buffers,
        );
        assert_eq!(value["success"], false);
        assert_eq!(value["canUndo"], false);
        assert_eq!(value["canRedo"], false);
    }

    #[test]
    fn undo_after_a_transaction() {
        let mut design = design();
        design.add_feature(FeatureClass::Box, &[]).unwrap();
        let mut tokens = TokenCache::new();
        let buffers = TokenBufferStore::new();
        let value = run(
            &mut design,
            &json!({"featureType": "undo"}),
            &mut tokens,
            &buffers,
        );
        assert_eq!(value["success"], true);
        // The transaction is gone.
        assert_eq!(design.entries().len(), 0);
    }

    #[test]
    fn insert_transform_composes_rotation_then_translation() {
        // 90 degrees about Z turns X into Y; the translation is in mm, the placement in cm.
        let transform = insert_transform(&[10.0, 0.0, 0.0], &[0.0, 0.0, 90.0]);
        // Row-major: the translation column is elements 3, 7, 11 (cm).
        assert!((transform[3] - 1.0).abs() < 1e-12);
        assert_eq!(transform[7], 0.0);
        // The rotation part maps (1,0,0) to (0,1,0): the first column is (0,1,0), so
        // row 0 col 1 is -sin = -1 and row 1 col 0 is sin = 1 (column-vector convention).
        assert!((transform[0]).abs() < 1e-12); // row 0, col 0
        assert!((transform[1] + 1.0).abs() < 1e-12); // row 0, col 1
        assert!((transform[4] - 1.0).abs() < 1e-12); // row 1, col 0
        assert!((transform[5]).abs() < 1e-12); // row 1, col 1
        // Identity rotation with no translation is the identity placement.
        let identity = insert_transform(&[0.0, 0.0, 0.0], &[0.0, 0.0, 0.0]);
        for (a, b) in identity.iter().zip(cw_design::types::IDENTITY) {
            assert!((a - b).abs() < 1e-12);
        }
    }

    #[test]
    fn timeline_protocol_restores_the_marker() {
        let mut design = design();
        design.add_feature(FeatureClass::Box, &[]).unwrap();
        design.set_marker_position(1).unwrap();
        let key = design.entries()[0];
        with_timeline_protocol(&mut design, key, |d| {
            // The edit sees the marker just before the feature.
            assert_eq!(d.marker_position().unwrap(), 0);
        });
        // The marker returns to its saved position.
        assert_eq!(design.marker_position().unwrap(), 1);
    }

    #[test]
    fn display_and_selection_types_are_pins() {
        let mut tokens = TokenCache::new();
        let buffers = TokenBufferStore::new();
        for qt in [
            "highlight",
            "materialAppearance",
            "selectionSet",
            "activeSelection",
        ] {
            let value = run(
                &mut design(),
                &json!({"featureType": qt}),
                &mut tokens,
                &buffers,
            );
            assert!(
                value["error"].as_str().unwrap().contains("unavailable"),
                "{qt}"
            );
        }
    }

    // ------------------------------------------------------------- components (§5.9)

    fn run_args(design: &mut Design, args: &Value) -> Value {
        let mut tokens = TokenCache::new();
        let buffers = TokenBufferStore::new();
        run(design, args, &mut tokens, &buffers)
    }

    /// A fresh, empty directory under the system temporary directory.
    fn scratch_dir(tag: &str) -> PathBuf {
        static N: AtomicU64 = AtomicU64::new(0);
        let dir = std::env::temp_dir().join(format!(
            "cw-ai-automation-{tag}-{}-{}",
            std::process::id(),
            N.fetch_add(1, Ordering::Relaxed)
        ));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).expect("scratch dir");
        dir
    }

    /// Saves a parametric design with one box feature as `dir/<name>.c3d`.
    fn save_component_file(dir: &Path, name: &str) -> PathBuf {
        let mut src = Design::new_parametric();
        src.add_feature(FeatureClass::Box, &[]).unwrap().unwrap();
        let path = dir.join(format!("{name}.c3d"));
        Document::new(src).save_as(&path, "save").unwrap();
        path
    }

    /// The `fileId` argument string of a path.
    fn file_id_arg(path: &Path) -> Value {
        json!(path.to_string_lossy().into_owned())
    }

    #[test]
    fn component_insert_embeds_or_references() {
        let dir = scratch_dir("insert");
        let file = save_component_file(&dir, "Bracket v2");
        let mut d = design();

        // The default keeps the external reference; the component takes the file stem
        // without the version suffix.
        let value = run_args(
            &mut d,
            &json!({
                "featureType": "componentInsert",
                "modifications": {"fileId": file_id_arg(&file)}
            }),
        );
        assert_eq!(value["success"], true, "{value}");
        assert_eq!(value["fileId"], file_id_arg(&file));
        assert_eq!(value["isReferencedComponent"], true);
        assert_eq!(value["occurrenceName"], "Bracket:1");
        assert_eq!(value["fullPathName"], "Bracket:1");
        assert!(value["message"].as_str().unwrap().contains("Bracket"));
        let occurrences = d.occurrences();
        assert_eq!(occurrences.len(), 1);
        assert!(d.occurrence_is_referenced(occurrences[0]).unwrap());

        // The embedded copy is a local component with no external reference; each
        // insert creates its own component, so the second name is de-duplicated.
        let value = run_args(
            &mut d,
            &json!({
                "featureType": "componentInsert",
                "modifications": {"fileId": file_id_arg(&file), "isReferencedComponent": false}
            }),
        );
        assert_eq!(value["success"], true, "{value}");
        assert_eq!(value["isReferencedComponent"], false);
        let occurrences = d.occurrences();
        assert_eq!(occurrences.len(), 2);
        assert!(!d.occurrence_is_referenced(occurrences[1]).unwrap());
        let placed = d.occurrence_component(occurrences[1]).unwrap();
        assert_eq!(d.component_name(placed).unwrap(), "Bracket (1)");
    }

    #[test]
    fn component_insert_validates_in_order() {
        let dir = scratch_dir("insert-validate");
        let file = save_component_file(&dir, "Bracket");
        let missing = dir.join("none.c3d");
        let mut d = design();

        // The modifications must be an object.
        for args in [
            json!({"featureType": "componentInsert"}),
            json!({"featureType": "componentInsert", "modifications": 5}),
        ] {
            let value = run_args(&mut d, &args);
            assert_eq!(value["success"], false);
            assert_eq!(value["error"], "missing required property modifications");
            assert_eq!(value["failureReason"], "InvalidParameterValue");
        }
        // The fileId must be a non-empty string.
        for (file_id, want) in [
            (json!({}), "missing required property fileId"),
            (json!({"fileId": 5}), "missing required property fileId"),
            (json!({"fileId": ""}), "fileId must not be empty"),
        ] {
            let value = run_args(
                &mut d,
                &json!({"featureType": "componentInsert", "modifications": file_id}),
            );
            assert_eq!(value["error"], want);
            assert_eq!(value["failureReason"], "InvalidParameterValue");
        }
        // The isReferencedComponent must be a boolean.
        let value = run_args(
            &mut d,
            &json!({
                "featureType": "componentInsert",
                "modifications": {"fileId": file_id_arg(&file), "isReferencedComponent": "yes"}
            }),
        );
        assert_eq!(value["error"], "isReferencedComponent must be a boolean");
        assert_eq!(value["failureReason"], "UnknownError");

        // The parent path must resolve, and the error names it.
        let value = run_args(
            &mut d,
            &json!({
                "featureType": "componentInsert",
                "modifications": {"fileId": file_id_arg(&file), "parentOccurrencePath": "Ghost:1"}
            }),
        );
        assert_eq!(value["success"], false);
        // Failures found while carrying the call out carry no failureReason.
        assert!(value.get("failureReason").is_none());
        let error = value["error"].as_str().unwrap();
        assert!(error.contains("Ghost:1"), "{error}");
        assert!(error.contains("omit it to insert into the root"), "{error}");

        // The file must exist.
        let value = run_args(
            &mut d,
            &json!({
                "featureType": "componentInsert",
                "modifications": {"fileId": file_id_arg(&missing)}
            }),
        );
        assert_eq!(value["success"], false);
        // Failures found while carrying the call out carry no failureReason.
        assert!(value.get("failureReason").is_none());
        assert!(value["error"].as_str().unwrap().contains("none.c3d"));

        // A parametric design cannot be embedded in a direct one: the insert fails.
        let mut direct = Design::new_direct();
        let value = run_args(
            &mut direct,
            &json!({
                "featureType": "componentInsert",
                "modifications": {"fileId": file_id_arg(&file), "isReferencedComponent": false}
            }),
        );
        assert_eq!(value["success"], false);
        // Failures found while carrying the call out carry no failureReason.
        assert!(value.get("failureReason").is_none());
        assert!(value["error"].as_str().unwrap().contains("direct"));
    }

    #[test]
    fn component_insert_resolves_the_parent_path() {
        let dir = scratch_dir("insert-path");
        let file = save_component_file(&dir, "Leaf");
        let mut d = design();
        // The root holds an occurrence of Component1; Component1 holds an occurrence of
        // Component2.
        let a = d
            .add_new_component(d.root_component_key(), cw_design::types::IDENTITY)
            .unwrap();
        let ca = d.occurrence_component(a).unwrap();
        let b = d.add_new_component(ca, cw_design::types::IDENTITY).unwrap();
        assert_eq!(d.occurrence_name(a).unwrap(), "Component1:1");
        assert_eq!(d.occurrence_name(b).unwrap(), "Component2:1");
        let cb = d.occurrence_component(b).unwrap();

        // The full path and the trailing short name both resolve to B, and the new
        // occurrence goes into the component B places.
        let mut value = Value::Null;
        for parent in ["Component1:1/Component2:1", "Component2:1"] {
            value = run_args(
                &mut d,
                &json!({
                    "featureType": "componentInsert",
                    "modifications": {
                        "fileId": file_id_arg(&file),
                        "parentOccurrencePath": parent
                    }
                }),
            );
            assert_eq!(value["success"], true, "{value}");
        }
        let occurrences = d.occurrences();
        assert_eq!(occurrences.len(), 4);
        let inserted = occurrences[3];
        assert_eq!(d.occurrence_source_component(inserted).unwrap(), cb);
        // The output path is the `+`-joined full path; the second insert of the same
        // file gets the de-duplicated component name.
        assert_eq!(
            value["fullPathName"],
            "Component1:1+Component2:1+Leaf (1):1"
        );
    }

    #[test]
    fn a_short_name_resolves_to_the_first_match_in_pre_order() {
        let dir = scratch_dir("ambiguous");
        let file = save_component_file(&dir, "Leaf");
        let mut d = design();
        // Two embedded inserts of the same file: the component names are de-duplicated,
        // so the occurrences are "Leaf:1" and "Leaf (1):1". The short name "Leaf:1"
        // matches the first only; it must not tail-match the de-duplicated name.
        let first = d
            .add_by_insert(
                d.root_component_key(),
                &file,
                cw_design::types::IDENTITY,
                InsertMode::Embedded,
            )
            .unwrap();
        let second = d
            .add_by_insert(
                d.root_component_key(),
                &file,
                cw_design::types::IDENTITY,
                InsertMode::Embedded,
            )
            .unwrap();
        assert_eq!(d.occurrence_name(first).unwrap(), "Leaf:1");
        assert_eq!(d.occurrence_name(second).unwrap(), "Leaf (1):1");
        let cfirst = d.occurrence_component(first).unwrap();
        let csecond = d.occurrence_component(second).unwrap();
        assert_ne!(cfirst, csecond);

        let value = run_args(
            &mut d,
            &json!({
                "featureType": "componentInsert",
                "modifications": {"fileId": file_id_arg(&file), "parentOccurrencePath": "Leaf:1"}
            }),
        );
        assert_eq!(value["success"], true, "{value}");
        let inserted = d.occurrences().last().copied().unwrap();
        assert_eq!(d.occurrence_source_component(inserted).unwrap(), cfirst);
    }

    #[test]
    fn replace_component_replaces_a_reference() {
        let dir = scratch_dir("replace");
        let bracket = save_component_file(&dir, "Bracket v2");
        let nut = save_component_file(&dir, "Nut");
        let mut d = design();
        let value = run_args(
            &mut d,
            &json!({
                "featureType": "componentInsert",
                "modifications": {
                    "fileId": file_id_arg(&bracket),
                    "transform": {"translation": [10.0, 0.0, 0.0], "rotation": [0.0, 0.0, 90.0]}
                }
            }),
        );
        assert_eq!(value["success"], true, "{value}");
        let target = d.occurrences()[0];
        let before = d.occurrence_transform(target).unwrap();

        let value = run_args(
            &mut d,
            &json!({
                "featureType": "replaceComponent",
                "featureName": "Bracket:1",
                "modifications": {"replacementFileId": file_id_arg(&nut)}
            }),
        );
        assert_eq!(value["success"], true, "{value}");
        assert_eq!(value["allInstances"], false);
        assert_eq!(value["replacementFileId"], file_id_arg(&nut));
        assert_eq!(value["targetOccurrencePath"], "Bracket:1");
        assert!(value["message"].as_str().unwrap().contains("Nut"));

        // The old occurrence is gone and the replacement sits at the same placement.
        let occurrences = d.occurrences();
        assert_eq!(occurrences.len(), 1);
        assert!(d.occurrence_is_referenced(occurrences[0]).unwrap());
        assert_eq!(d.occurrence_name(occurrences[0]).unwrap(), "Nut:1");
        let after = d.occurrence_transform(occurrences[0]).unwrap();
        for (x, y) in before.iter().zip(&after) {
            assert!((x - y).abs() < 1e-9);
        }
    }

    #[test]
    fn replace_component_all_instances() {
        let dir = scratch_dir("replace-all");
        let bracket = save_component_file(&dir, "Bracket");
        let nut = save_component_file(&dir, "Nut");
        let mut d = design();
        // Two occurrences of the same referenced component.
        let first = d
            .add_by_insert(
                d.root_component_key(),
                &bracket,
                cw_design::types::IDENTITY,
                InsertMode::Referenced,
            )
            .unwrap();
        let component = d.occurrence_component(first).unwrap();
        let second = d
            .add_existing_component(
                d.root_component_key(),
                component,
                cw_design::types::IDENTITY,
            )
            .unwrap();
        assert!(d.occurrence_is_referenced(second).unwrap());
        assert_eq!(d.occurrence_name(second).unwrap(), "Bracket:2");
        assert_eq!(d.occurrences().len(), 2);

        let value = run_args(
            &mut d,
            &json!({
                "featureType": "replaceComponent",
                "modifications": {
                    "targetOccurrencePath": "Bracket:1",
                    "replacementFileId": file_id_arg(&nut),
                    "allInstances": true
                }
            }),
        );
        assert_eq!(value["success"], true, "{value}");
        assert_eq!(value["allInstances"], true);
        assert_eq!(value["targetOccurrencePath"], "Bracket:1");
        // Every occurrence of the component is replaced. Each replacement insert
        // creates its own component, so the second name is de-duplicated; all
        // instances keep the external reference.
        let occurrences = d.occurrences();
        assert_eq!(occurrences.len(), 2);
        let mut names: Vec<String> = Vec::new();
        for key in occurrences {
            assert!(d.occurrence_is_referenced(key).unwrap());
            names.push(d.occurrence_name(key).unwrap());
        }
        assert_eq!(names, ["Nut:1", "Nut (1):1"]);
    }

    #[test]
    fn replace_component_validates_in_order() {
        let dir = scratch_dir("replace-validate");
        let bracket = save_component_file(&dir, "Bracket");
        let nut = save_component_file(&dir, "Nut");
        let missing = dir.join("none.c3d");
        let mut d = design();
        let value = run_args(
            &mut d,
            &json!({
                "featureType": "componentInsert",
                "modifications": {"fileId": file_id_arg(&bracket)}
            }),
        );
        assert_eq!(value["success"], true, "{value}");

        // No target: the target is checked before the modifications.
        let value = run_args(&mut d, &json!({"featureType": "replaceComponent"}));
        assert_eq!(
            value["error"],
            "featureName or targetOccurrencePath is required"
        );
        assert_eq!(value["failureReason"], "InvalidParameterValue");
        // A target without modifications.
        let value = run_args(
            &mut d,
            &json!({"featureType": "replaceComponent", "featureName": "Bracket:1"}),
        );
        assert_eq!(value["error"], "missing required property modifications");
        assert_eq!(value["failureReason"], "InvalidParameterValue");
        let value = run_args(
            &mut d,
            &json!({
                "featureType": "replaceComponent",
                "modifications": {"replacementFileId": file_id_arg(&nut)}
            }),
        );
        assert_eq!(
            value["error"],
            "featureName or targetOccurrencePath is required"
        );
        assert_eq!(value["failureReason"], "InvalidParameterValue");

        // An empty featureName does not win, but a targetOccurrencePath of any string
        // does: the empty path simply does not resolve.
        let value = run_args(
            &mut d,
            &json!({
                "featureType": "replaceComponent",
                "featureName": "",
                "modifications": {"targetOccurrencePath": "", "replacementFileId": file_id_arg(&nut)}
            }),
        );
        assert!(value.get("failureReason").is_none());
        assert!(
            value["error"]
                .as_str()
                .unwrap()
                .contains("does not resolve")
        );

        // The replacementFileId must be a non-empty string.
        for (modifications, want) in [
            (json!({}), "missing required property replacementFileId"),
            (
                json!({"replacementFileId": 5}),
                "missing required property replacementFileId",
            ),
            (
                json!({"replacementFileId": ""}),
                "replacementFileId must not be empty",
            ),
        ] {
            let value = run_args(
                &mut d,
                &json!({
                    "featureType": "replaceComponent",
                    "featureName": "Bracket:1",
                    "modifications": modifications
                }),
            );
            assert_eq!(value["error"], want);
            assert_eq!(value["failureReason"], "InvalidParameterValue");
        }
        // The allInstances must be a boolean.
        let value = run_args(
            &mut d,
            &json!({
                "featureType": "replaceComponent",
                "featureName": "Bracket:1",
                "modifications": {"replacementFileId": file_id_arg(&nut), "allInstances": "yes"}
            }),
        );
        assert_eq!(value["error"], "allInstances must be a boolean");
        assert_eq!(value["failureReason"], "UnknownError");

        // The target resolves (echoed) before the file is checked.
        let value = run_args(
            &mut d,
            &json!({
                "featureType": "replaceComponent",
                "featureName": "Ghost:1",
                "modifications": {"replacementFileId": file_id_arg(&missing)}
            }),
        );
        assert!(value.get("failureReason").is_none());
        assert!(value["error"].as_str().unwrap().contains("Ghost:1"));
        // The replacement file must exist.
        let value = run_args(
            &mut d,
            &json!({
                "featureType": "replaceComponent",
                "featureName": "Bracket:1",
                "modifications": {"replacementFileId": file_id_arg(&missing)}
            }),
        );
        assert!(value.get("failureReason").is_none());
        assert!(value["error"].as_str().unwrap().contains("none.c3d"));

        // A local component is not an external reference. The default name counter has
        // moved past Component1 by the earlier inserts, so use the actual name.
        let local = d
            .add_new_component(d.root_component_key(), cw_design::types::IDENTITY)
            .unwrap();
        let local_name = json!(d.occurrence_name(local).unwrap());
        let value = run_args(
            &mut d,
            &json!({
                "featureType": "replaceComponent",
                "featureName": local_name,
                "modifications": {"replacementFileId": file_id_arg(&nut)}
            }),
        );
        assert_eq!(
            value["error"],
            "the target occurrence is not an external reference"
        );
        assert!(value.get("failureReason").is_none());

        // A non-empty featureName wins over the targetOccurrencePath.
        let value = run_args(
            &mut d,
            &json!({
                "featureType": "replaceComponent",
                "featureName": "Bracket:1",
                "modifications": {
                    "targetOccurrencePath": "Ghost:1",
                    "replacementFileId": file_id_arg(&nut)
                }
            }),
        );
        assert_eq!(value["success"], true, "{value}");
    }

    #[test]
    fn component_delete_removes_the_occurrence() {
        let mut d = design();
        d.add_new_component(d.root_component_key(), cw_design::types::IDENTITY)
            .unwrap();
        d.add_new_component(d.root_component_key(), cw_design::types::IDENTITY)
            .unwrap();
        assert_eq!(d.occurrences().len(), 2);

        // No target.
        let value = run_args(&mut d, &json!({"featureType": "componentDelete"}));
        assert_eq!(
            value["error"],
            "featureName or targetOccurrencePath is required"
        );
        assert_eq!(value["failureReason"], "InvalidParameterValue");
        let value = run_args(
            &mut d,
            &json!({"featureType": "componentDelete", "modifications": {}}),
        );
        assert_eq!(
            value["error"],
            "featureName or targetOccurrencePath is required"
        );
        // The target must resolve, and the error echoes it.
        let value = run_args(
            &mut d,
            &json!({"featureType": "componentDelete", "featureName": "Ghost:1"}),
        );
        assert!(value.get("failureReason").is_none());
        assert!(value["error"].as_str().unwrap().contains("Ghost:1"));

        // The targeted occurrence goes; in a parametric design the component goes too
        // when it was its last occurrence.
        let value = run_args(
            &mut d,
            &json!({"featureType": "componentDelete", "featureName": "Component1:1"}),
        );
        assert_eq!(value["success"], true, "{value}");
        assert!(value["message"].as_str().unwrap().contains("Component1:1"));
        assert_eq!(d.occurrences().len(), 1);

        // The path resolves by its trailing short name as well.
        let value = run_args(
            &mut d,
            &json!({
                "featureType": "componentDelete",
                "modifications": {"targetOccurrencePath": "Component2:1"}
            }),
        );
        assert_eq!(value["success"], true, "{value}");
        assert_eq!(d.occurrences().len(), 0);
    }

    #[test]
    fn component_operations_refuse_a_referenced_design() {
        let dir = scratch_dir("delete-refused");
        // A file whose root holds a nested component.
        let mut src = Design::new_parametric();
        let sroot = src.root_component_key();
        src.add_new_component(sroot, cw_design::types::IDENTITY)
            .unwrap();
        let path = dir.join("Inner.c3d");
        Document::new(src).save_as(&path, "save").unwrap();

        let mut d = design();
        let value = run_args(
            &mut d,
            &json!({
                "featureType": "componentInsert",
                "modifications": {"fileId": file_id_arg(&path)}
            }),
        );
        assert_eq!(value["success"], true, "{value}");
        // The referenced design's inner structure is pasted under the read-only
        // component, with fresh default names; find the occurrence it holds.
        let inserted = d.occurrences()[0];
        let inner = d.occurrence_component(inserted).unwrap();
        let nested = d
            .occurrences()
            .into_iter()
            .find(|key| d.occurrence_source_component(*key).unwrap() == inner)
            .expect("the pasted inner occurrence");
        let nested_path = format!("Inner:1/{}", d.occurrence_name(nested).unwrap());
        // It resolves by its full path, but its holder is read-only: it neither
        // deletes nor can it be a parent.
        let value = run_args(
            &mut d,
            &json!({
                "featureType": "componentDelete",
                "featureName": nested_path
            }),
        );
        assert_eq!(value["success"], false);
        assert!(value.get("failureReason").is_none());
        assert!(
            value["error"].as_str().unwrap().contains("referenced"),
            "{value}"
        );
        let value = run_args(
            &mut d,
            &json!({
                "featureType": "componentInsert",
                "modifications": {
                    "fileId": file_id_arg(&path),
                    "parentOccurrencePath": nested_path
                }
            }),
        );
        assert_eq!(value["success"], false);
        assert!(value.get("failureReason").is_none());
        assert!(
            value["error"].as_str().unwrap().contains("referenced"),
            "{value}"
        );
    }
}
