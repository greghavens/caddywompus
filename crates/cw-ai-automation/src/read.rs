//! The Read tool (§3): 32 query types on the active design and on session state.
//!
//! Input is one JSON object; only `queryType` is required by the schema (§3.1). The
//! enum, in schema order, is the 32 values of [`QUERY_TYPES`]. Polymorphic queries
//! (§3.2) accept a single token (scalar result) or an array (`{"results": [...]}` with
//! one entry per input token). List queries (§3.3) apply pagination, filtering and
//! sorting (§3.4); the eligible results of §3.5 compress into TokenBuffers.
//!
//! The geometry queries run against the measurement seam (§3.2, §3.3): without an
//! attached geometry kernel they report that no geometry backend is attached. The `screenshot` query runs against the
//! graphics-view seam (§3.10). The parameter, feature, timeline and
//! active-command queries run against the design layer directly.

use serde_json::{Map, Value, json};

use cw_design::{Design, EntryKind, ParameterValueType};
use cw_features::FeatureClass;

use crate::filter_options::{
    BODY_RULES, EDGE_RULES, FACE_RULES, FEATURE_RULES, ListRules, Property, filter_and_paginate,
};
use crate::geometry::{EdgeType, GeometrySeam};
use crate::screenshot::GraphicsView;
use crate::tokens::{
    TOKEN_BUFFER_MAX_TOKENS, TOKEN_INLINE_LIMIT, TokenBufferStore, TokenCache,
    extract_entity_tokens,
};

/// The `queryType` enum, in schema order (§3.1).
pub const QUERY_TYPES: [&str; 32] = [
    "volume",
    "area",
    "length",
    "edges",
    "centroid",
    "similar",
    "faces",
    "bodies",
    "selection",
    "edgesByType",
    "materialAppearance",
    "materialLibraries",
    "selectionSets",
    "selectionSet",
    "userParameters",
    "circularPattern",
    "feature",
    "licensing",
    "modelParameters",
    "rectangularPattern",
    "revolve",
    "sketchCircularPattern",
    "sketchRectangularPattern",
    "sketches",
    "sketchProfiles",
    "apiDocumentation",
    "screenshot",
    "document",
    "projects",
    "timeline",
    "timelineStatus",
    "activeCommand",
];

/// The queries whose results compress into TokenBuffers (§3.5).
pub const BUFFER_ELIGIBLE: [&str; 6] = [
    "faces",
    "edges",
    "bodies",
    "similar",
    "edgesByType",
    "selection",
];

/// The pagination limit guard (§3.4).
pub const LIMIT_MAX: u64 = 10_000;
/// The default page size when a pagination parameter is present (§3.1).
pub const LIMIT_DEFAULT: u64 = 100;

// =================================================================== input helpers

/// The token input of a polymorphic query (§3.1, §3.2): absent, a single handle, or a
/// batch array.
/// One element of a token argument: a token handle, or an element that is not one.
#[derive(Clone, Debug)]
enum TokenItem {
    Handle(u32),
    Invalid(Value),
}

impl TokenItem {
    fn of(value: &Value) -> Self {
        value
            .as_u64()
            .and_then(|v| u32::try_from(v).ok())
            .map_or_else(|| Self::Invalid(value.clone()), Self::Handle)
    }

    /// The element as the `entityToken` of its result entry.
    fn echo(&self) -> Value {
        match self {
            Self::Handle(handle) => json!(handle),
            Self::Invalid(value) => value.clone(),
        }
    }
}

enum TokenInput {
    None,
    Single(TokenItem),
    Batch(Vec<TokenItem>),
}

fn token_input(args: &Value, key: &str) -> TokenInput {
    match args.get(key) {
        None | Some(Value::Null) => TokenInput::None,
        Some(Value::Array(items)) => TokenInput::Batch(items.iter().map(TokenItem::of).collect()),
        Some(value) => TokenInput::Single(TokenItem::of(value)),
    }
}

/// The error of a token element that is not a handle.
const INVALID_TOKEN: &str = "invalid entity token format";
/// The error of a handle that resolves to nothing.
const UNKNOWN_TOKEN: &str = "entity token not found";

/// Resolves one token element (§2.6): the API token, or the error of an invalid
/// element or an unknown handle.
fn resolve_item(tokens: &TokenCache, item: &TokenItem) -> Result<String, &'static str> {
    match item {
        TokenItem::Invalid(_) => Err(INVALID_TOKEN),
        TokenItem::Handle(handle) => resolve(tokens, *handle).ok_or(UNKNOWN_TOKEN),
    }
}

/// Runs a per-entity measure over a single token or a batch (§3.2). A single token
/// gives the measured object (with `entityToken` when `echo_single`) or `{"error"}`; a
/// batch gives `{"results": [...]}` with one entry per element, each carrying its
/// `entityToken` and either the measure or an `error`. An unknown handle, an invalid
/// element and an entity of the wrong kind have distinct errors.
fn measure_tokens(
    input: TokenInput,
    tokens: &TokenCache,
    wrong_kind: &str,
    echo_single: bool,
    measure: impl Fn(&str) -> Option<Map<String, Value>>,
) -> Value {
    let run = |item: &TokenItem| -> Result<Map<String, Value>, String> {
        let token = resolve_item(tokens, item).map_err(str::to_owned)?;
        measure(&token).ok_or_else(|| wrong_kind.to_owned())
    };
    let entry = |item: &TokenItem, outcome: Result<Map<String, Value>, String>| {
        let mut object = Map::new();
        object.insert("entityToken".to_owned(), item.echo());
        match outcome {
            Ok(map) => object.extend(map),
            Err(message) => {
                object.insert("error".to_owned(), json!(message));
            }
        }
        Value::Object(object)
    };
    match input {
        TokenInput::None => error("missing required parameter entityToken"),
        TokenInput::Single(item) => match run(&item) {
            Ok(map) if echo_single => entry(&item, Ok(map)),
            Ok(map) => Value::Object(map),
            Err(message) => error(message),
        },
        TokenInput::Batch(items) => {
            let results: Vec<Value> = items.iter().map(|item| entry(item, run(item))).collect();
            json!({"results": results})
        }
    }
}

/// A one-key measure object.
fn one(key: &str, value: impl Into<Value>) -> Map<String, Value> {
    let mut map = Map::new();
    map.insert(key.to_owned(), value.into());
    map
}

fn arg_f64(args: &Value, key: &str) -> Option<f64> {
    args.get(key).and_then(Value::as_f64)
}

fn arg_u64(args: &Value, key: &str) -> Option<u64> {
    args.get(key).and_then(Value::as_u64)
}

fn arg_str<'a>(args: &'a Value, key: &str) -> Option<&'a str> {
    args.get(key).and_then(Value::as_str)
}

fn error(message: impl Into<String>) -> Value {
    json!({"error": message.into()})
}

// =================================================================== pagination (§3.4)

/// Validates and applies the list controls (§3.4): inclusive bounds, sort, slice.
/// Returns the page and the pagination metadata (`None` for the legacy shape, which
/// carries the full array and no metadata).
fn paginate(
    mut items: Vec<Value>,
    args: &Value,
    range: Option<(f64, f64)>,
    range_key: Option<(&str, &str)>,
) -> Result<(Vec<Value>, Option<Value>), String> {
    // Reversed min/max range fails validation.
    if let Some((min, max)) = range
        && min > max
    {
        return Err("the minimum is greater than the maximum".to_owned());
    }
    // Inclusive bounds filter.
    if let Some((key, _)) = range_key
        && let Some((min, max)) = range
    {
        items.retain(|item| {
            let value = item.get(key).and_then(Value::as_f64).unwrap_or(0.0);
            value >= min && value <= max
        });
    }
    // Sort when a key is supplied; only the normalized full `descending` reverses.
    let sort_key = arg_str(args, "sortBy");
    if let Some(key) = sort_key {
        let order = match arg_str(args, "sortOrder") {
            None => "ascending",
            Some(raw) => {
                let lower = raw.to_lowercase();
                // `DESCENDING` passes; `desc` fails (§3.4).
                if lower == "descending" {
                    "descending"
                } else if lower == "ascending" {
                    "ascending"
                } else {
                    return Err(format!("invalid sortOrder {raw}"));
                }
            }
        };
        items.sort_by(|a, b| {
            let av = a.get(key).and_then(Value::as_f64).unwrap_or(0.0);
            let bv = b.get(key).and_then(Value::as_f64).unwrap_or(0.0);
            // timelineIndex -1 sorts first in ascending order (§3.4).
            let ord = av.partial_cmp(&bv).unwrap_or(std::cmp::Ordering::Equal);
            if order == "descending" {
                ord.reverse()
            } else {
                ord
            }
        });
    }
    let has_pagination = arg_u64(args, "limit").is_some() || arg_u64(args, "offset").is_some();
    if !has_pagination {
        // Legacy shape: the full array, no metadata (§3.4).
        return Ok((items, None));
    }
    let limit = arg_u64(args, "limit")
        .unwrap_or(LIMIT_DEFAULT)
        .min(LIMIT_MAX);
    let offset = arg_u64(args, "offset").unwrap_or(0);
    let total = items.len();
    let start = offset.min(total as u64) as usize;
    let end = start.saturating_add(limit as usize).min(total);
    let page = items[start..end].to_vec();
    let has_more = end < total;
    let returned = page.len();
    Ok((
        page,
        Some(json!({
            "offset": offset,
            "limit": limit,
            "totalAvailable": total,
            "hasMore": has_more,
            "returnedCount": returned,
        })),
    ))
}

/// Attaches the pagination metadata to a result object when present.
fn with_pagination(mut object: Map<String, Value>, pagination: Option<Value>) -> Value {
    if let Some(pagination) = pagination {
        object.insert("pagination".to_owned(), pagination);
    }
    Value::Object(object)
}

// =================================================================== TokenBuffers (§3.5)

/// Compresses an eligible result array (§3.5): up to 50 entries stay inline; a larger
/// array extracts its unsigned integer `entityToken` values into a stored buffer.
fn maybe_compress(
    query_type: &str,
    array_key: &str,
    items: Vec<Value>,
    buffers: &mut TokenBufferStore,
) -> Value {
    if items.len() <= TOKEN_INLINE_LIMIT {
        return json!({array_key: items});
    }
    let tokens = extract_entity_tokens(&items);
    if tokens.is_empty() {
        // Leave the response unchanged when nothing was extracted (§3.5).
        return json!({array_key: items});
    }
    if tokens.len() > TOKEN_BUFFER_MAX_TOKENS {
        return json!({
            "error": format!(
                "the result contains {} entity tokens, above the maximum of {TOKEN_BUFFER_MAX_TOKENS}; \
                 narrow the query with pagination or filters",
                tokens.len()
            ),
            "entityCount": tokens.len(),
            "maxAllowed": TOKEN_BUFFER_MAX_TOKENS,
            "queryType": query_type,
        });
    }
    let name = buffers.store(query_type, tokens.clone());
    json!({
        "tokenBuffer": name,
        "entityCount": tokens.len(),
        "queryType": query_type,
        "message": format!("Extracted {} entity tokens into TokenBuffer {name}.", tokens.len()),
    })
}

/// Filters, sorts and pages a model-wide geometry list by its rules; `key` is the
/// item key holding the measurement the rules' registry names. The page carries
/// `pagination` and `truncationReason` only when `limit` or `offset` was given or the
/// list was paged automatically; filters alone leave the plain list. An inline page
/// also carries the success flag and a message.
fn geometry_list(
    name: &str,
    items: Vec<Value>,
    args: &Value,
    rules: ListRules<'_>,
    key: &str,
    buffers: &mut TokenBufferStore,
) -> Value {
    let measured = |_: Property, item: &Value| item[key].as_f64().unwrap_or_default();
    let page = match filter_and_paginate(items, args, rules, measured) {
        Ok(page) => page,
        Err(message) => return error(message),
    };
    let returned = page.items.len();
    let paged = page.has_pagination || page.auto_paginated;
    let mut value = maybe_compress(name, name, page.items, buffers);
    if let Some(object) = value.as_object_mut()
        && object.contains_key(name)
    {
        let message = if page.auto_paginated {
            format!("Listed the {name}; the long list was paged automatically")
        } else {
            format!("Listed the {name}")
        };
        object.insert("message".to_owned(), json!(message));
        if paged {
            object.insert(
                "pagination".to_owned(),
                json!({
                    "hasMore": page.has_more,
                    "limit": page.limit,
                    "offset": page.offset,
                    "returnedCount": returned,
                    "totalAvailable": page.total,
                }),
            );
            let reason = if page.has_more {
                format!("The page holds at most {} items", page.limit)
            } else {
                String::new()
            };
            object.insert("truncationReason".to_owned(), json!(reason));
        }
        object.insert("success".to_owned(), json!(true));
    }
    value
}

/// Whether the query's result is TokenBuffer-eligible (§3.5). The six eligible queries
/// are the only callers of `maybe_compress`.
#[must_use]
pub fn eligible(query_type: &str) -> bool {
    BUFFER_ELIGIBLE.contains(&query_type)
}

// =================================================================== dispatch

/// Runs one Read query (§3). The graphics seam (§3.10) is optional; without it the
/// `screenshot` query fails with the absence of the view.
pub fn run(
    design: &Design,
    args: &Value,
    tokens: &mut TokenCache,
    buffers: &mut TokenBufferStore,
    geometry: Option<&dyn GeometrySeam>,
    graphics: Option<&mut (dyn GraphicsView + 'static)>,
) -> Value {
    let Some(query_type) = arg_str(args, "queryType") else {
        return error("missing required property queryType");
    };
    if !QUERY_TYPES.contains(&query_type) {
        return error(format!("unknown queryType {query_type}"));
    }
    match query_type {
        "volume" => volume(args, tokens, geometry),
        "area" => area(args, tokens, geometry),
        "length" => length(args, tokens, geometry),
        "edges" => edges(design, args, tokens, buffers, geometry),
        "centroid" => centroid(args, tokens, geometry),
        "similar" => similar(args, tokens, buffers, geometry),
        "faces" => faces(args, tokens, buffers, geometry),
        "bodies" => bodies(args, tokens, buffers, geometry),
        "selection" => selection(buffers),
        "edgesByType" => edges_by_type(args, tokens, buffers, geometry),
        "materialAppearance" => error(
            "material and appearance queries are unavailable: the design layer has no material system",
        ),
        "materialLibraries" => error(
            "material library queries are unavailable: the design layer has no material system",
        ),
        "selectionSets" => selection_sets(),
        "selectionSet" => selection_set(args),
        "userParameters" => user_parameters(design, args),
        "circularPattern" => pattern_query(design, args, "circular", tokens),
        "feature" => feature_query(design, args, tokens),
        "licensing" => error("licensing is a cloud feature and is excluded (§1.5)"),
        "modelParameters" => model_parameters(design, args),
        "rectangularPattern" => pattern_query(design, args, "rectangular", tokens),
        "revolve" => {
            error("revolve feature details are unavailable: the design layer has no revolve state")
        }
        "sketchCircularPattern" | "sketchRectangularPattern" => error(
            "sketch pattern constraints are unavailable: the design layer has no sketch constraint API",
        ),
        "sketches" => sketches(design, tokens),
        "sketchProfiles" => sketch_profiles(design, tokens),
        // The catalog lives on the server, which answers this query itself.
        "apiDocumentation" => error("no API catalog is available"),
        "screenshot" => crate::screenshot::run(args, graphics),
        "document" => document(args),
        "projects" => error("projects is a cloud feature and is excluded (§1.5)"),
        "timeline" => timeline(design, args, tokens),
        "timelineStatus" => timeline_status(design, tokens),
        "activeCommand" => json!({"activeCommand": Value::Null}),
        _ => unreachable!("queryType checked against QUERY_TYPES"),
    }
}

// =================================================================== §3.2 polymorphic

fn resolve(tokens: &TokenCache, handle: u32) -> Option<String> {
    tokens.peek(handle).map(str::to_owned)
}

fn volume(args: &Value, tokens: &TokenCache, geometry: Option<&dyn GeometrySeam>) -> Value {
    let Some(seam) = geometry else {
        return error("no geometry backend is attached");
    };
    match token_input(args, "entityToken") {
        // Total volume of all solid bodies (§3.2).
        TokenInput::None => {
            let total: f64 = seam.list_bodies().iter().map(|b| b.volume_cm3).sum();
            json!({"volume": total})
        }
        input => measure_tokens(input, tokens, "not a body", false, |t| {
            seam.body_volume(t).map(|v| one("volume", v))
        }),
    }
}

fn area(args: &Value, tokens: &TokenCache, geometry: Option<&dyn GeometrySeam>) -> Value {
    let Some(seam) = geometry else {
        return error("no geometry backend is attached");
    };
    measure_tokens(
        token_input(args, "entityToken"),
        tokens,
        "neither face nor body",
        true,
        |t| {
            seam.face_area(t)
                .or_else(|| seam.body_surface_area(t))
                .map(|a| one("area", a))
        },
    )
}

fn length(args: &Value, tokens: &TokenCache, geometry: Option<&dyn GeometrySeam>) -> Value {
    let Some(seam) = geometry else {
        return error("no geometry backend is attached");
    };
    measure_tokens(
        token_input(args, "entityToken"),
        tokens,
        "not an edge",
        true,
        |t| seam.edge_length(t).map(|l| one("length", l)),
    )
}

fn centroid(args: &Value, tokens: &TokenCache, geometry: Option<&dyn GeometrySeam>) -> Value {
    let Some(seam) = geometry else {
        return error("no geometry backend is attached");
    };
    measure_tokens(
        token_input(args, "entityToken"),
        tokens,
        "neither face nor body",
        true,
        |t| seam.centroid(t).map(|p| one("centroid", json!(p))),
    )
}

fn edges(
    design: &Design,
    args: &Value,
    tokens: &mut TokenCache,
    buffers: &mut TokenBufferStore,
    geometry: Option<&dyn GeometrySeam>,
) -> Value {
    let Some(seam) = geometry else {
        return error("no geometry backend is attached");
    };
    let input = token_input(args, "entityToken");
    match &input {
        TokenInput::None => {
            // Model-wide form: pagination, range filters and sortBy apply (§3.2).
            let items: Vec<Value> = seam
                .list_edges()
                .into_iter()
                .map(|e| {
                    json!({
                        "entityToken": tokens.encode(&e.token),
                        "length": e.length_cm,
                    })
                })
                .collect();
            geometry_list("edges", items, args, EDGE_RULES, "length", buffers)
        }
        TokenInput::Single(_) | TokenInput::Batch(_) => {
            // A body token yields its edges; a face token its bounding edges. Filtering,
            // sorting and pagination do not apply to the token form.
            let _ = design;
            let mut edges_of = |item: &TokenItem| -> Result<Vec<Value>, String> {
                let token = resolve_item(tokens, item).map_err(str::to_owned)?;
                let mut list = seam.body_edges(&token);
                if list.is_empty() {
                    list = seam.face_edges(&token);
                }
                if list.is_empty() {
                    return Err("neither body nor face".to_owned());
                }
                Ok(list
                    .into_iter()
                    .map(|e| json!({"entityToken": tokens.encode(&e.token), "length": e.length_cm}))
                    .collect())
            };
            match input {
                TokenInput::Single(item) => match edges_of(&item) {
                    Ok(items) => json!({"edges": items}),
                    Err(message) => error(message),
                },
                TokenInput::Batch(items) => {
                    let results: Vec<Value> = items
                        .iter()
                        .map(|item| match edges_of(item) {
                            Ok(edges) => json!({"entityToken": item.echo(), "edges": edges}),
                            Err(message) => json!({"entityToken": item.echo(), "error": message}),
                        })
                        .collect();
                    json!({"results": results})
                }
                TokenInput::None => unreachable!("the outer match handles the model-wide form"),
            }
        }
    }
}

fn similar(
    args: &Value,
    tokens: &mut TokenCache,
    buffers: &mut TokenBufferStore,
    geometry: Option<&dyn GeometrySeam>,
) -> Value {
    let Some(seam) = geometry else {
        return error("no geometry backend is attached");
    };
    let tolerance = arg_f64(args, "tolerance").unwrap_or_else(crate::geometry::default_tolerance);
    match token_input(args, "entityToken") {
        TokenInput::None => error("missing required parameter entityToken"),
        TokenInput::Single(item) => match similar_to(seam, tokens, &item, tolerance) {
            Ok(found) => {
                // Only the `similar` array is TokenBuffer-eligible; an inline result
                // also echoes the reference handle.
                let mut value = maybe_compress("similar", "similar", found, buffers);
                if value.get("similar").is_some() {
                    value["entityToken"] = item.echo();
                }
                value
            }
            Err(message) => error(message),
        },
        TokenInput::Batch(items) => {
            let results: Vec<Value> = items
                .iter()
                .map(|item| match similar_to(seam, tokens, item, tolerance) {
                    Ok(found) => json!({"entityToken": item.echo(), "similar": found}),
                    Err(message) => json!({"entityToken": item.echo(), "error": message}),
                })
                .collect();
            json!({"results": results})
        }
    }
}

/// The entities like the reference (§3.2), the reference itself excluded, candidates
/// in body order. An edge matches on the same curve type and a similar length; a face
/// on the same surface type and a similar area; a body on a similar volume and a
/// similar surface area.
fn similar_to(
    seam: &dyn GeometrySeam,
    tokens: &mut TokenCache,
    item: &TokenItem,
    tolerance: f64,
) -> Result<Vec<Value>, String> {
    let api_token = resolve_item(tokens, item).map_err(str::to_owned)?;
    let like = |a: f64, b: f64| crate::geometry::are_measurements_similar(a, b, tolerance);
    let mut found: Vec<Value> = Vec::new();
    if let Some(length) = seam.edge_length(&api_token) {
        let kind = seam.edge_curve_type(&api_token);
        for edge in seam.list_edges() {
            if edge.token != api_token
                && kind.is_some()
                && seam.edge_curve_type(&edge.token) == kind
                && like(length, edge.length_cm)
            {
                found.push(json!({
                    "entityToken": tokens.encode(&edge.token),
                    "length": edge.length_cm,
                }));
            }
        }
    } else if let Some(area) = seam.face_area(&api_token) {
        let kind = seam.face_surface_type(&api_token);
        for face in seam.list_faces() {
            if face.token != api_token
                && kind.is_some()
                && seam.face_surface_type(&face.token) == kind
                && like(area, face.area_cm2)
            {
                found.push(json!({
                    "entityToken": tokens.encode(&face.token),
                    "area": face.area_cm2,
                }));
            }
        }
    } else if let Some(volume) = seam.body_volume(&api_token) {
        let area = seam.body_surface_area(&api_token).unwrap_or(0.0);
        for body in seam.list_bodies() {
            if body.token != api_token
                && like(volume, body.volume_cm3)
                && like(area, seam.body_surface_area(&body.token).unwrap_or(0.0))
            {
                found.push(json!({
                    "name": body.name,
                    "entityToken": tokens.encode(&body.token),
                    "volume": body.volume_cm3,
                }));
            }
        }
    } else {
        return Err("the reference entity is not an edge, a face or a body".to_owned());
    }
    Ok(found)
}

// =================================================================== §3.3 lists

fn faces(
    args: &Value,
    tokens: &mut TokenCache,
    buffers: &mut TokenBufferStore,
    geometry: Option<&dyn GeometrySeam>,
) -> Value {
    let Some(seam) = geometry else {
        return error("no geometry backend is attached");
    };
    let items: Vec<Value> = seam
        .list_faces()
        .into_iter()
        .map(|f| json!({"entityToken": tokens.encode(&f.token), "area": f.area_cm2}))
        .collect();
    geometry_list("faces", items, args, FACE_RULES, "area", buffers)
}

fn bodies(
    args: &Value,
    tokens: &mut TokenCache,
    buffers: &mut TokenBufferStore,
    geometry: Option<&dyn GeometrySeam>,
) -> Value {
    let Some(seam) = geometry else {
        return error("no geometry backend is attached");
    };
    let items: Vec<Value> = seam
        .list_bodies()
        .into_iter()
        .map(|b| {
            json!({
                "name": b.name,
                "entityToken": tokens.encode(&b.token),
                "volume": b.volume_cm3,
            })
        })
        .collect();
    geometry_list("bodies", items, args, BODY_RULES, "volume", buffers)
}

fn selection(buffers: &mut TokenBufferStore) -> Value {
    // No UI selection exists in a headless session: the empty array (§3.3).
    maybe_compress("selection", "selection", Vec::new(), buffers)
}

fn edges_by_type(
    args: &Value,
    tokens: &mut TokenCache,
    buffers: &mut TokenBufferStore,
    geometry: Option<&dyn GeometrySeam>,
) -> Value {
    let Some(seam) = geometry else {
        return error("no geometry backend is attached");
    };
    // The edge type is compared case-insensitively.
    let edge_type = match arg_str(args, "edgeType").map(str::to_lowercase) {
        None => return error("missing required parameter edgeType"),
        Some(value) => match value.as_str() {
            "convex" => EdgeType::Convex,
            "concave" => EdgeType::Concave,
            "all" => EdgeType::All,
            _ => return error(format!("invalid edgeType {value}")),
        },
    };
    // Every body of the design, or only the one whose handle is bodyToken; a handle
    // that matches no body yields no edges. Each body contributes its collection of
    // the requested type, bodies in their natural order.
    let wanted = arg_u64(args, "bodyToken").filter(|h| *h != 0);
    let mut measures: Vec<crate::geometry::EdgeMeasure> = Vec::new();
    for body in seam.list_bodies() {
        if let Some(handle) = wanted
            && u64::from(tokens.encode(&body.token)) != handle
        {
            continue;
        }
        measures.extend(seam.body_edges_of_type(&body.token, edge_type));
        if wanted.is_some() {
            break;
        }
    }
    let items: Vec<Value> = measures
        .into_iter()
        .map(|measure| {
            json!({
                "entityToken": tokens.encode(&measure.token),
                "length": measure.length_cm,
            })
        })
        .collect();
    maybe_compress("edgesByType", "edges", items, buffers)
}

// =================================================================== §3.3 selection sets

fn selection_sets() -> Value {
    // The design holds no named selection sets: discovery returns the empty list.
    json!({"selectionSets": []})
}

fn selection_set(args: &Value) -> Value {
    let Some(name) = arg_str(args, "setName") else {
        return error("missing required parameter setName");
    };
    // The design holds no named selection sets, so every name is unknown: an error
    // naming the set.
    error(format!("unknown selection set {name}"))
}

// =================================================================== §3.6 parameters

/// The parameter value rendering (§3.6): numeric parameters report their value, text
/// parameters their text; the helper covers the remaining value shapes.
#[must_use]
pub fn value_input_json(value: &cw_design::ValueInput) -> Value {
    match value {
        cw_design::ValueInput::Real(real) => json!(real),
        cw_design::ValueInput::Expression(expression) => json!(expression),
        cw_design::ValueInput::Boolean(flag) => json!(flag),
    }
}

fn user_parameters(design: &Design, args: &Value) -> Value {
    let names: Option<Vec<String>> =
        args.get("parameterNames")
            .and_then(Value::as_array)
            .map(|items| {
                items
                    .iter()
                    .filter_map(Value::as_str)
                    .map(str::to_owned)
                    .collect()
            });
    let mut parameters = Vec::new();
    for key in design.user_parameters() {
        let Ok(name) = design.parameter_name(key) else {
            continue;
        };
        if let Some(names) = &names
            && !names.contains(&name)
        {
            continue;
        }
        let value_type = design
            .parameter_value_type(key)
            .unwrap_or(ParameterValueType::Numeric);
        let value = match value_type {
            ParameterValueType::Numeric => design
                .parameter_value(key)
                .map(Value::from)
                .unwrap_or(Value::Null),
            ParameterValueType::Text => design
                .parameter_text_value(key)
                .map(Value::from)
                .unwrap_or(Value::Null),
        };
        let mut object = Map::new();
        object.insert("name".to_owned(), json!(name));
        object.insert("value".to_owned(), value);
        object.insert(
            "unit".to_owned(),
            json!(design.parameter_unit(key).unwrap_or_default()),
        );
        object.insert(
            "expression".to_owned(),
            json!(design.parameter_expression(key).unwrap_or_default()),
        );
        object.insert(
            "comment".to_owned(),
            json!(design.parameter_comment(key).unwrap_or_default()),
        );
        object.insert(
            "isFavorite".to_owned(),
            json!(design.parameter_is_favorite(key).unwrap_or(false)),
        );
        // The design layer gives parameters no entity token, so none is reported.
        parameters.push(Value::Object(object));
    }
    json!({"success": true, "parameters": parameters})
}

/// The API object type name of a timeline entry, without its namespace: the feature
/// class type for features, `Sketch` for sketches; `None` for groups and items without
/// an entity.
fn entry_type_name(design: &Design, key: cw_design::EntryKey) -> Option<String> {
    match design.entry_kind(key)? {
        EntryKind::Feature(class) => Some(
            class
                .class_type()
                .rsplit("::")
                .next()
                .unwrap_or_default()
                .to_owned(),
        ),
        EntryKind::Sketch => Some("Sketch".to_owned()),
        _ => None,
    }
}

/// The health word of an entry (§3.6).
pub(crate) fn health_state_word(design: &Design, key: cw_design::EntryKey) -> &'static str {
    health_state_string(
        design
            .health_state(key)
            .unwrap_or(cw_features::FeatureHealthState::UnknownFeatureHealthState),
    )
}

fn health_state_string(state: cw_features::FeatureHealthState) -> &'static str {
    use cw_features::FeatureHealthState as H;
    match state {
        H::HealthyFeatureHealthState => "Healthy",
        H::WarningFeatureHealthState => "Warning",
        H::ErrorFeatureHealthState => "Error",
        H::SuppressedFeatureHealthState => "Suppressed",
        H::RolledBackFeatureHealthState => "RolledBack",
        H::UnknownFeatureHealthState => "Unknown",
    }
}

fn model_parameters(design: &Design, args: &Value) -> Value {
    let names: Option<Vec<String>> =
        args.get("parameterNames")
            .and_then(Value::as_array)
            .map(|items| {
                items
                    .iter()
                    .filter_map(Value::as_str)
                    .map(str::to_owned)
                    .collect()
            });
    let mut parameters = Vec::new();
    for key in design.model_parameters() {
        let Ok(name) = design.parameter_name(key) else {
            continue;
        };
        if let Some(names) = &names
            && !names.contains(&name)
        {
            continue;
        }
        let value_type = design
            .parameter_value_type(key)
            .unwrap_or(ParameterValueType::Numeric);
        let value = match value_type {
            ParameterValueType::Numeric => design
                .parameter_value(key)
                .map(Value::from)
                .unwrap_or(Value::Null),
            ParameterValueType::Text => design
                .parameter_text_value(key)
                .map(Value::from)
                .unwrap_or(Value::Null),
        };
        let mut object = Map::new();
        object.insert("name".to_owned(), json!(name));
        object.insert(
            "expression".to_owned(),
            json!(design.parameter_expression(key).unwrap_or_default()),
        );
        object.insert("value".to_owned(), value);
        object.insert(
            "unit".to_owned(),
            json!(design.parameter_unit(key).unwrap_or_default()),
        );
        // formattedValue: the value formatted in its unit with the display
        // preferences, only for a parameter with a unit.
        let unit = design.parameter_unit(key).unwrap_or_default();
        if !unit.is_empty()
            && let Ok(number) = design.parameter_value(key)
        {
            let mut formatted = String::new();
            if cw_units::display::format_value(
                number,
                &unit,
                &cw_units::display::FormatOptions::default(),
                &cw_units::display::DisplaySettings::default(),
                &design.unit_context(),
                &mut formatted,
            )
            .is_ok()
            {
                object.insert("formattedValue".to_owned(), json!(formatted));
            }
        }
        object.insert(
            "comment".to_owned(),
            json!(design.parameter_comment(key).unwrap_or_default()),
        );
        object.insert(
            "isFavorite".to_owned(),
            json!(design.parameter_is_favorite(key).unwrap_or(false)),
        );
        object.insert(
            "role".to_owned(),
            json!(design.parameter_role(key).unwrap_or(None)),
        );
        object.insert(
            "isDeletable".to_owned(),
            json!(design.parameter_is_deletable(key).unwrap_or(false)),
        );
        // componentName: every parameter of this design belongs to its root component.
        object.insert(
            "componentName".to_owned(),
            json!(
                design
                    .component_name(design.root_component_key())
                    .unwrap_or_default()
            ),
        );
        // createdByType: the type name of the creating object, when there is one.
        if let Some(creator) = design.parameter_created_by(key).ok().flatten()
            && let Some(type_name) = entry_type_name(design, creator)
        {
            object.insert("createdByType".to_owned(), json!(type_name));
        }
        let dependents: Vec<Value> = design
            .dependent_parameters(key)
            .unwrap_or_default()
            .iter()
            .filter_map(|dep| design.parameter_name(*dep).ok().map(|n| json!(n)))
            .collect();
        object.insert("dependentParameters".to_owned(), json!(dependents));
        parameters.push(Value::Object(object));
    }
    json!({"success": true, "parameters": parameters})
}

// =================================================================== §3.6 features

/// Maps the `feature` query's `featureType` enum (§3.1) onto feature classes; values
/// without a class (`shell`, `scale`) match nothing.
fn feature_class_of(feature_type: &str) -> Option<FeatureClass> {
    match feature_type {
        "fillet" => Some(FeatureClass::Fillet),
        "extrude" => Some(FeatureClass::Extrude),
        "revolve" => Some(FeatureClass::Revolve),
        "sweep" => Some(FeatureClass::Sweep),
        "loft" => Some(FeatureClass::Loft),
        "chamfer" => Some(FeatureClass::Chamfer),
        "shell" => None,
        "rectangularPattern" => Some(FeatureClass::RectangularPattern),
        "circularPattern" => Some(FeatureClass::CircularPattern),
        "mirror" => Some(FeatureClass::Mirror),
        "hole" => Some(FeatureClass::Hole),
        "thread" => Some(FeatureClass::Thread),
        "combine" => Some(FeatureClass::Combine),
        "splitBody" => Some(FeatureClass::SplitBody),
        "thicken" => Some(FeatureClass::Thicken),
        "move" => Some(FeatureClass::Move),
        "scale" => None,
        _ => None,
    }
}

fn timeline_index_of(design: &Design, key: cw_design::EntryKey) -> i64 {
    // Features without a timeline object report -1 and sort first (§3.4).
    design.entry_item_index(key).unwrap_or(-1)
}

/// The `featureType` words of the `feature` query (§3.6), in collection order; `all`
/// collects once per word.
const FEATURE_QUERY_WORDS: [&str; 17] = [
    "fillet",
    "extrude",
    "revolve",
    "sweep",
    "loft",
    "chamfer",
    "shell",
    "rectangularPattern",
    "circularPattern",
    "mirror",
    "hole",
    "thread",
    "combine",
    "splitBody",
    "thicken",
    "move",
    "scale",
];

fn feature_query(design: &Design, args: &Value, tokens: &mut TokenCache) -> Value {
    let Some(feature_type) = arg_str(args, "featureType") else {
        return error("missing required parameter featureType");
    };
    // The word must match exactly (case-sensitive); `all` collects every word, and each
    // feature's `type` is the word it was collected under.
    let words: Vec<&str> = if feature_type == "all" {
        FEATURE_QUERY_WORDS.to_vec()
    } else if FEATURE_QUERY_WORDS.contains(&feature_type) {
        vec![feature_type]
    } else {
        return error(format!("unknown featureType {feature_type}"));
    };
    let mut features = Vec::new();
    for word in words {
        // `shell` and `scale` have no feature class here: they collect nothing.
        let Some(wanted) = feature_class_of(word) else {
            continue;
        };
        for key in design.entries() {
            if design.entry_kind(key) == Some(EntryKind::Feature(wanted)) {
                features.push(feature_summary(design, key, word, tokens));
            }
        }
    }
    feature_page(features, args, feature_type)
}

fn feature_summary(
    design: &Design,
    key: cw_design::EntryKey,
    word: &str,
    tokens: &mut TokenCache,
) -> Value {
    let name = design.entry_name(key).unwrap_or_default();
    let index = timeline_index_of(design, key);
    let mut summary = Map::new();
    summary.insert("name".to_owned(), json!(name));
    summary.insert("type".to_owned(), json!(word));
    if let Some(token) = design.entity_token(key) {
        summary.insert("entityToken".to_owned(), json!(tokens.encode(&token)));
    }
    summary.insert("timelineIndex".to_owned(), json!(index));
    let health = design
        .health_state(key)
        .unwrap_or(cw_features::FeatureHealthState::UnknownFeatureHealthState);
    summary.insert("healthState".to_owned(), json!(health_state_string(health)));
    summary.insert(
        "isSuppressed".to_owned(),
        json!(design.is_suppressed(key).unwrap_or(false)),
    );
    let message = design.error_or_warning_message(key).unwrap_or_default();
    if !message.is_empty() {
        summary.insert("errorOrWarningMessage".to_owned(), json!(message));
    }
    let mut object = Map::new();
    object.insert("summary".to_owned(), Value::Object(summary));
    object.insert(
        "componentName".to_owned(),
        json!(
            design
                .component_name(design.root_component_key())
                .unwrap_or_default()
        ),
    );
    // A fillet or chamfer details as its reader's result; every other feature as its
    // name and token.
    object.insert(
        "detailed".to_owned(),
        crate::blends::detailed(design, key, word, tokens),
    );
    Value::Object(object)
}

/// Filters, sorts and pages the collected features. A short list asked for without
/// list controls comes back whole as `features` and `count`; any other list also
/// carries `pagination`, and `count` is the number returned.
fn feature_page(features: Vec<Value>, args: &Value, feature_type: &str) -> Value {
    let timeline_index =
        |_: Property, feature: &Value| feature["summary"]["timelineIndex"].as_f64().unwrap_or(-1.0);
    let page = match filter_and_paginate(features, args, FEATURE_RULES, timeline_index) {
        Ok(page) => page,
        Err(message) => return error(message),
    };
    let returned = page.items.len();
    // Keys in the order the response object holds them.
    let mut object = Map::new();
    object.insert("count".to_owned(), json!(returned));
    object.insert("features".to_owned(), json!(page.items));
    let message = if page.auto_paginated {
        "Queried the features; the long list was paged automatically".to_owned()
    } else if page.has_pagination {
        "Queried the features with paging".to_owned()
    } else if page.has_filters {
        "Queried the features with filters".to_owned()
    } else {
        format!("Found {returned} feature(s) of type '{feature_type}'")
    };
    object.insert("message".to_owned(), json!(message));
    if page.auto_paginated || page.has_pagination || page.has_filters {
        object.insert(
            "pagination".to_owned(),
            json!({
                "autoPaginated": page.auto_paginated,
                "hasMore": page.has_more,
                "limit": page.limit,
                "offset": page.offset,
                "returnedCount": returned,
                "totalAvailable": page.total,
            }),
        );
    }
    object.insert("success".to_owned(), json!(true));
    Value::Object(object)
}

fn pattern_query(design: &Design, args: &Value, kind: &str, tokens: &mut TokenCache) -> Value {
    let Some(feature_name) = arg_str(args, "featureName") else {
        return error("missing required parameter featureName");
    };
    let component = design.root_component();
    // The pattern is looked up by name in the root component's collection of its kind.
    let (feature_id, mut object) = if kind == "circular" {
        let Some(pattern) =
            cw_features::CircularPatternFeatures::new(component).item_by_name(feature_name)
        else {
            return error(format!("circular pattern {feature_name} not found"));
        };
        let mut object = Map::new();
        object.insert(
            "patternEntityType".to_owned(),
            json!(pattern_entity_type_name(pattern.pattern_entity_type())),
        );
        if let Some(param) = pattern.quantity_param() {
            object.insert("quantity".to_owned(), json!(param.expression()));
        }
        if let Some(param) = pattern.total_angle_param() {
            object.insert("totalAngle".to_owned(), json!(param.expression()));
        }
        object.insert(
            "isSymmetric".to_owned(),
            json!(pattern.is_symmetric().unwrap_or(false)),
        );
        object.insert(
            "computeType".to_owned(),
            json!(compute_type_name(pattern.pattern_compute_option())),
        );
        object.insert(
            "suppressedElementIds".to_owned(),
            json!(pattern.suppressed_element_ids().unwrap_or_default()),
        );
        (pattern.id(), object)
    } else {
        let Some(pattern) =
            cw_features::RectangularPatternFeatures::new(component).item_by_name(feature_name)
        else {
            return error(format!("rectangular pattern {feature_name} not found"));
        };
        let mut object = Map::new();
        object.insert(
            "patternEntityType".to_owned(),
            json!(pattern_entity_type_name(pattern.pattern_entity_type())),
        );
        for (key, param) in [
            ("quantityOne", pattern.quantity_one_param()),
            ("quantityTwo", pattern.quantity_two_param()),
            ("distanceOne", pattern.distance_one_param()),
            ("distanceTwo", pattern.distance_two_param()),
        ] {
            if let Some(param) = param {
                object.insert(key.to_owned(), json!(param.expression()));
            }
        }
        object.insert(
            "distanceType".to_owned(),
            json!(match pattern.pattern_distance_type() {
                Some(cw_features::PatternDistanceType::ExtentPatternDistanceType) => "Extent",
                _ => "Spacing",
            }),
        );
        object.insert(
            "isSymmetricInDirectionOne".to_owned(),
            json!(pattern.is_symmetric_in_direction_one().unwrap_or(false)),
        );
        object.insert(
            "isSymmetricInDirectionTwo".to_owned(),
            json!(pattern.is_symmetric_in_direction_two().unwrap_or(false)),
        );
        object.insert(
            "computeType".to_owned(),
            json!(compute_type_name(pattern.pattern_compute_option())),
        );
        object.insert(
            "suppressedElementIds".to_owned(),
            json!(pattern.suppressed_element_ids().unwrap_or_default()),
        );
        (pattern.id(), object)
    };
    let feature = component.feature(feature_id);
    if let Some(feature) = feature {
        object.insert(
            "entityToken".to_owned(),
            json!(tokens.encode(feature.entity_token())),
        );
    }
    // Healthy only for the healthy state; every other state reports Error.
    let healthy = feature.is_some_and(|f| {
        f.health_state() == cw_features::FeatureHealthState::HealthyFeatureHealthState
    });
    object.insert(
        "healthState".to_owned(),
        json!(if healthy { "Healthy" } else { "Error" }),
    );
    let entry = design
        .entries()
        .into_iter()
        .find(|k| design.feature_id(*k) == Some(feature_id));
    // The names of the feature's bodies, in order.
    let bodies: Vec<String> = entry
        .and_then(|key| design.feature_bodies(key).ok())
        .unwrap_or_default()
        .into_iter()
        .filter_map(|body| design.body_name(body).ok())
        .collect();
    object.insert("bodies".to_owned(), json!(bodies));
    // The timeline fields appear only when the feature has a timeline object.
    if let Some(key) = entry {
        object.insert(
            "timelineIndex".to_owned(),
            json!(timeline_index_of(design, key)),
        );
        object.insert(
            "isSuppressed".to_owned(),
            json!(design.is_suppressed(key).unwrap_or(false)),
        );
    }
    Value::Object(object)
}

/// The `patternEntityType` rendering of the pattern queries.
fn pattern_entity_type_name(kind: Option<cw_features::PatternEntityTypes>) -> &'static str {
    use cw_features::PatternEntityTypes as P;
    match kind {
        Some(P::FacesPatternType) => "Faces",
        Some(P::FeaturesPatternType) => "Features",
        Some(P::BodiesPatternType) => "Bodies",
        Some(P::OccurrencesPatternType) => "Occurrences",
        Some(P::ConstructionGeometryPatternType) => "ConstructionGeometry",
        None => "Unknown",
    }
}

/// The `computeType` rendering of the pattern queries.
fn compute_type_name(option: Option<cw_features::PatternComputeOptions>) -> &'static str {
    use cw_features::PatternComputeOptions as C;
    match option {
        Some(C::OptimizedPatternCompute) => "Optimized",
        Some(C::IdenticalPatternCompute) => "Identical",
        _ => "Adjust",
    }
}

// =================================================================== §3.3 sketches

/// The sketches of the root component, in timeline order.
fn root_sketches(design: &Design) -> Vec<cw_design::EntryKey> {
    design
        .entries()
        .into_iter()
        .filter(|key| matches!(design.entry_kind(*key), Some(EntryKind::Sketch)))
        .collect()
}

/// The owning component's name and token, as every sketch and profile reports them.
fn insert_component(object: &mut Map<String, Value>, design: &Design, tokens: &mut TokenCache) {
    let root = design.root_component_key();
    object.insert(
        "componentName".to_owned(),
        json!(design.component_name(root).unwrap_or_default()),
    );
    if let Some(token) = design.component_token(root) {
        object.insert("componentToken".to_owned(), json!(tokens.encode(&token)));
    }
}

/// Every sketch of the root component: its name, token, component and profile count.
fn sketches(design: &Design, tokens: &mut TokenCache) -> Value {
    let mut items = Vec::new();
    for key in root_sketches(design) {
        let mut object = Map::new();
        object.insert(
            "name".to_owned(),
            json!(design.entry_name(key).unwrap_or_default()),
        );
        if let Some(token) = design.entry_token(key) {
            object.insert("entityToken".to_owned(), json!(tokens.encode(&token)));
        }
        insert_component(&mut object, design, tokens);
        // A sketch without a plane has no profiles.
        object.insert(
            "profileCount".to_owned(),
            json!(design.sketch_profile_count(key).unwrap_or(0)),
        );
        items.push(Value::Object(object));
    }
    let count = items.len();
    json!({"sketches": items, "count": count})
}

/// Every profile of every sketch of the root component: its token, sketch, component
/// and area.
fn sketch_profiles(design: &Design, tokens: &mut TokenCache) -> Value {
    let mut items = Vec::new();
    for sketch in root_sketches(design) {
        let count = design.sketch_profile_count(sketch).unwrap_or(0);
        for index in 0..count {
            let mut object = Map::new();
            if let Some(token) = design.sketch_profile_token(sketch, index) {
                object.insert("entityToken".to_owned(), json!(tokens.encode(&token)));
            }
            object.insert(
                "sketchName".to_owned(),
                json!(design.entry_name(sketch).unwrap_or_default()),
            );
            if let Some(token) = design.entry_token(sketch) {
                object.insert("sketchToken".to_owned(), json!(tokens.encode(&token)));
            }
            insert_component(&mut object, design, tokens);
            if let Ok(area) = design.sketch_profile_area(sketch, index) {
                object.insert("area".to_owned(), json!(area));
            }
            items.push(Value::Object(object));
        }
    }
    let count = items.len();
    json!({"sketchProfiles": items, "count": count})
}

// =================================================================== §3.7 documents

fn document(args: &Value) -> Value {
    match arg_str(args, "operation").unwrap_or("open") {
        // `open` needs the document, not only its design: the server routes it to
        // `document_query`, so a call reaching here has no document.
        "open" => error("no active document"),
        other => document_operation_error(other),
    }
}

fn document_operation_error(operation: &str) -> Value {
    match operation {
        // Hub search, recent files, projects and licensing are EXCLUDED (cloud, §3.7).
        "search" | "recent" | "projects" | "licensing" => {
            error("document search is a cloud feature and is excluded (§1.5)")
        }
        other => error(format!("unknown document operation {other}")),
    }
}

/// The `document` query (§3.7) against the open document. `open` lists the open
/// documents in `results`: each has `name`, `isModified` and `isSaved`; `isActive: true`
/// appears only on the active one; `id` and `isReadOnly` only when the document is saved
/// in a file. The name is the file stem, or `Untitled` for a never-saved document.
#[must_use]
pub fn document_query(document: &cw_design::Document, args: &Value) -> Value {
    match arg_str(args, "operation").unwrap_or("open") {
        "open" => {
            let mut entry = serde_json::Map::new();
            let name = document.path().and_then(|p| p.file_stem()).map_or_else(
                || "Untitled".to_owned(),
                |s| s.to_string_lossy().into_owned(),
            );
            entry.insert("name".into(), json!(name));
            entry.insert("isModified".into(), json!(document.is_dirty()));
            entry.insert("isSaved".into(), json!(document.path().is_some()));
            entry.insert("isActive".into(), json!(true));
            if let Some(path) = document.path() {
                entry.insert("id".into(), json!(path.to_string_lossy()));
                entry.insert("isReadOnly".into(), json!(false));
            }
            json!({"results": [Value::Object(entry)]})
        }
        other => document_operation_error(other),
    }
}

// =================================================================== §3.9 timeline

fn timeline(design: &Design, args: &Value, tokens: &mut TokenCache) -> Value {
    let Ok(total) = design.timeline_count() else {
        return error("timeline is unavailable in a direct design");
    };
    let Ok(marker) = design.marker_position() else {
        return error("timeline is unavailable in a direct design");
    };
    let health_filter = arg_str(args, "healthStateFilter");
    let include_details = args
        .get("includeDetails")
        .and_then(Value::as_bool)
        .unwrap_or(false);
    let mut items = Vec::new();
    for index in 0..total {
        let Some(key) = design.timeline_item(index).ok().flatten() else {
            continue;
        };
        let health = design
            .health_state(key)
            .unwrap_or(cw_features::FeatureHealthState::UnknownFeatureHealthState);
        let health_name = health_state_string(health);
        if let Some(filter) = health_filter
            && !health_name.eq_ignore_ascii_case(filter)
        {
            continue;
        }
        let mut object = Map::new();
        object.insert("index".to_owned(), json!(index));
        object.insert(
            "name".to_owned(),
            json!(design.entry_name(key).unwrap_or_default()),
        );
        object.insert("healthState".to_owned(), json!(health_name));
        object.insert(
            "isSuppressed".to_owned(),
            json!(design.is_suppressed(key).unwrap_or(false)),
        );
        object.insert(
            "isRolledBack".to_owned(),
            json!(design.is_rolled_back(key).unwrap_or(false)),
        );
        let is_group = matches!(design.entry_kind(key), Some(EntryKind::Group));
        object.insert("isGroup".to_owned(), json!(is_group));
        // A group carries no entity token.
        if !is_group && let Some(token) = design.entity_token(key) {
            object.insert("entityToken".to_owned(), json!(tokens.encode(&token)));
        }
        let message = design.error_or_warning_message(key).unwrap_or_default();
        if !message.is_empty() {
            object.insert("errorOrWarningMessage".to_owned(), json!(message));
        }
        // parentGroupIndex: the timeline index of the group holding the item.
        if let Some(group) = design.parent_group(key).ok().flatten()
            && let Ok(group_index) = design.entry_item_index(group)
        {
            object.insert("parentGroupIndex".to_owned(), json!(group_index));
        }
        // entityType: the object type name without its namespace; groups and items
        // without an entity have none.
        if include_details && let Some(type_name) = entry_type_name(design, key) {
            object.insert("entityType".to_owned(), json!(type_name));
        }
        items.push(Value::Object(object));
    }
    let (page, pagination) = match paginate(items, args, None, None) {
        Ok(pair) => pair,
        Err(message) => return error(message),
    };
    let mut object = Map::new();
    object.insert("markerPosition".to_owned(), json!(marker));
    object.insert("totalTimelineItems".to_owned(), json!(total));
    object.insert("timeline".to_owned(), json!(page));
    with_pagination(object, pagination)
}

fn timeline_status(design: &Design, tokens: &mut TokenCache) -> Value {
    let _ = tokens;
    let Ok(total) = design.timeline_count() else {
        return error("timeline is unavailable in a direct design");
    };
    let Ok(marker) = design.marker_position() else {
        return error("timeline is unavailable in a direct design");
    };
    let mut counts = [0_usize; 5];
    let mut problematic = Vec::new();
    for index in 0..total {
        let Some(key) = design.timeline_item(index).ok().flatten() else {
            continue;
        };
        let health = design
            .health_state(key)
            .unwrap_or(cw_features::FeatureHealthState::UnknownFeatureHealthState);
        match health {
            cw_features::FeatureHealthState::HealthyFeatureHealthState => counts[0] += 1,
            cw_features::FeatureHealthState::WarningFeatureHealthState => counts[1] += 1,
            cw_features::FeatureHealthState::ErrorFeatureHealthState => counts[2] += 1,
            cw_features::FeatureHealthState::SuppressedFeatureHealthState => counts[3] += 1,
            cw_features::FeatureHealthState::RolledBackFeatureHealthState => counts[4] += 1,
            cw_features::FeatureHealthState::UnknownFeatureHealthState => {}
        }
        if matches!(
            health,
            cw_features::FeatureHealthState::WarningFeatureHealthState
                | cw_features::FeatureHealthState::ErrorFeatureHealthState
        ) {
            problematic.push(json!({
                "index": index,
                "name": design.entry_name(key).unwrap_or_default(),
                "healthState": health_state_string(health),
                "errorOrWarningMessage": design.error_or_warning_message(key).unwrap_or_default(),
            }));
        }
    }
    json!({
        "totalCount": total,
        "markerPosition": marker,
        "healthCounts": {
            "healthy": counts[0],
            "warning": counts[1],
            "error": counts[2],
            "suppressed": counts[3],
            "rolledBack": counts[4],
        },
        "problematicItems": problematic,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geometry::{BodyMeasure, EdgeMeasure, FaceMeasure};
    use cw_design::NewDesignOptions;
    use std::sync::{Arc, Mutex};

    struct StubSeam {
        bodies: Vec<BodyMeasure>,
        faces: Vec<FaceMeasure>,
        edges: Vec<EdgeMeasure>,
    }

    impl GeometrySeam for StubSeam {
        fn body_volume(&self, token: &str) -> Option<f64> {
            self.bodies
                .iter()
                .find(|b| b.token == token)
                .map(|b| b.volume_cm3)
        }
        fn face_area(&self, token: &str) -> Option<f64> {
            self.faces
                .iter()
                .find(|f| f.token == token)
                .map(|f| f.area_cm2)
        }
        fn body_surface_area(&self, token: &str) -> Option<f64> {
            let _ = token;
            None
        }
        fn edge_length(&self, token: &str) -> Option<f64> {
            self.edges
                .iter()
                .find(|e| e.token == token)
                .map(|e| e.length_cm)
        }
        fn edge_curve_type(&self, token: &str) -> Option<i32> {
            self.edge_length(token).map(|_| 0)
        }
        fn face_surface_type(&self, token: &str) -> Option<i32> {
            self.face_area(token).map(|_| 0)
        }
        fn centroid(&self, _token: &str) -> Option<[f64; 3]> {
            Some([1.0, 2.0, 3.0])
        }
        fn list_faces(&self) -> Vec<FaceMeasure> {
            self.faces.clone()
        }
        fn list_bodies(&self) -> Vec<BodyMeasure> {
            self.bodies.clone()
        }
        fn list_edges(&self) -> Vec<EdgeMeasure> {
            self.edges.clone()
        }
        fn body_edges_of_type(&self, token: &str, edge_type: EdgeType) -> Vec<EdgeMeasure> {
            // Body a holds every edge; edges ending in '1' are concave, the rest convex.
            self.body_edges(token)
                .into_iter()
                .filter(|e| match edge_type {
                    EdgeType::All => true,
                    EdgeType::Concave => e.token.ends_with('1'),
                    EdgeType::Convex => !e.token.ends_with('1'),
                })
                .collect()
        }
        fn body_edges(&self, token: &str) -> Vec<EdgeMeasure> {
            if token == "body:a" {
                self.edges.clone()
            } else {
                Vec::new()
            }
        }
        fn face_edges(&self, _token: &str) -> Vec<EdgeMeasure> {
            Vec::new()
        }
    }

    fn stub() -> StubSeam {
        StubSeam {
            bodies: vec![
                BodyMeasure {
                    token: "body:a".to_owned(),
                    name: "Body".to_owned(),
                    volume_cm3: 100.0,
                },
                BodyMeasure {
                    token: "body:b".to_owned(),
                    name: "Body2".to_owned(),
                    volume_cm3: 99.0,
                },
            ],
            faces: vec![
                FaceMeasure {
                    token: "face:1".to_owned(),
                    area_cm2: 10.0,
                },
                FaceMeasure {
                    token: "face:2".to_owned(),
                    area_cm2: 20.0,
                },
            ],
            edges: vec![
                EdgeMeasure {
                    token: "edge:1".to_owned(),
                    length_cm: 5.0,
                },
                EdgeMeasure {
                    token: "edge:2".to_owned(),
                    length_cm: 5.05,
                },
            ],
        }
    }

    fn design() -> Design {
        Design::new(NewDesignOptions::default())
    }

    #[test]
    fn query_type_list_matches_the_schema_order() {
        assert_eq!(QUERY_TYPES.len(), 32);
        assert_eq!(QUERY_TYPES[0], "volume");
        assert_eq!(QUERY_TYPES[31], "activeCommand");
    }

    #[test]
    fn missing_query_type_errors() {
        let mut tokens = TokenCache::new();
        let mut buffers = TokenBufferStore::new();
        let value = run(&design(), &json!({}), &mut tokens, &mut buffers, None, None);
        assert_eq!(value["error"], "missing required property queryType");
    }

    #[test]
    fn unknown_query_type_errors() {
        let mut tokens = TokenCache::new();
        let mut buffers = TokenBufferStore::new();
        let value = run(
            &design(),
            &json!({"queryType": "nope"}),
            &mut tokens,
            &mut buffers,
            None,
            None,
        );
        assert!(
            value["error"]
                .as_str()
                .unwrap()
                .contains("unknown queryType")
        );
    }

    #[test]
    fn volume_model_wide_sums_bodies() {
        let seam = stub();
        let mut tokens = TokenCache::new();
        let mut buffers = TokenBufferStore::new();
        let value = run(
            &design(),
            &json!({"queryType": "volume"}),
            &mut tokens,
            &mut buffers,
            Some(&seam),
            None,
        );
        assert_eq!(value["volume"], 199.0);
    }

    #[test]
    fn volume_scalar_and_batch() {
        let seam = stub();
        let mut tokens = TokenCache::new();
        let mut buffers = TokenBufferStore::new();
        let handle = tokens.encode("body:a");
        let value = run(
            &design(),
            &json!({"queryType": "volume", "entityToken": handle}),
            &mut tokens,
            &mut buffers,
            Some(&seam),
            None,
        );
        assert_eq!(value["volume"], 100.0);

        let other = tokens.encode("body:b");
        let value = run(
            &design(),
            &json!({"queryType": "volume", "entityToken": [handle, other]}),
            &mut tokens,
            &mut buffers,
            Some(&seam),
            None,
        );
        assert_eq!(value["results"].as_array().unwrap().len(), 2);
        assert_eq!(value["results"][0]["volume"], 100.0);
        assert_eq!(value["results"][1]["entityToken"], other);
    }

    #[test]
    fn unknown_wrong_kind_and_invalid_tokens_have_distinct_errors() {
        let seam = stub();
        let mut tokens = TokenCache::new();
        let mut buffers = TokenBufferStore::new();
        let body = tokens.encode("body:a");
        let face = tokens.encode("face:1");
        let value = run(
            &design(),
            &json!({"queryType": "volume", "entityToken": [body, 9999, face, "x"]}),
            &mut tokens,
            &mut buffers,
            Some(&seam),
            None,
        );
        let results = value["results"].as_array().unwrap();
        assert_eq!(results.len(), 4);
        assert_eq!(results[0]["volume"], 100.0);
        assert_eq!(results[1]["entityToken"], 9999);
        assert_eq!(results[1]["error"], UNKNOWN_TOKEN);
        assert_eq!(results[2]["error"], "not a body");
        assert_eq!(results[3]["entityToken"], "x");
        assert_eq!(results[3]["error"], INVALID_TOKEN);
        let value = run(
            &design(),
            &json!({"queryType": "volume", "entityToken": 9999}),
            &mut tokens,
            &mut buffers,
            Some(&seam),
            None,
        );
        assert_eq!(value, json!({"error": UNKNOWN_TOKEN}));
    }

    #[test]
    fn edges_of_a_token_batch_give_one_entry_per_token() {
        let seam = stub();
        let mut tokens = TokenCache::new();
        let mut buffers = TokenBufferStore::new();
        let body = tokens.encode("body:a");
        let other = tokens.encode("body:b");
        let value = run(
            &design(),
            &json!({"queryType": "edges", "entityToken": [body, other, 9999]}),
            &mut tokens,
            &mut buffers,
            Some(&seam),
            None,
        );
        let results = value["results"].as_array().unwrap();
        assert_eq!(results.len(), 3);
        assert_eq!(results[0]["entityToken"], body);
        assert_eq!(
            results[0]["edges"].as_array().unwrap().len(),
            seam.edges.len()
        );
        assert_eq!(results[1]["error"], "neither body nor face");
        assert_eq!(results[2]["error"], UNKNOWN_TOKEN);
        // A single token gives the edges directly.
        let value = run(
            &design(),
            &json!({"queryType": "edges", "entityToken": body}),
            &mut tokens,
            &mut buffers,
            Some(&seam),
            None,
        );
        assert_eq!(value["edges"].as_array().unwrap().len(), seam.edges.len());
    }

    #[test]
    fn volume_without_geometry_is_a_pin_error() {
        let mut tokens = TokenCache::new();
        let mut buffers = TokenBufferStore::new();
        let value = run(
            &design(),
            &json!({"queryType": "volume"}),
            &mut tokens,
            &mut buffers,
            None,
            None,
        );
        assert!(
            value["error"]
                .as_str()
                .unwrap()
                .contains("no geometry backend")
        );
    }

    #[test]
    fn area_requires_a_token() {
        let seam = stub();
        let mut tokens = TokenCache::new();
        let mut buffers = TokenBufferStore::new();
        let value = run(
            &design(),
            &json!({"queryType": "area"}),
            &mut tokens,
            &mut buffers,
            Some(&seam),
            None,
        );
        assert_eq!(value["error"], "missing required parameter entityToken");
    }

    #[test]
    fn similar_excludes_the_reference_and_uses_tolerance() {
        let seam = stub();
        let mut tokens = TokenCache::new();
        let mut buffers = TokenBufferStore::new();
        let handle = tokens.encode("edge:1");
        let value = run(
            &design(),
            &json!({"queryType": "similar", "entityToken": handle}),
            &mut tokens,
            &mut buffers,
            Some(&seam),
            None,
        );
        // edge:2 (5.05) is within 1% of edge:1 (5.0); the reference is excluded.
        let found = value["similar"].as_array().unwrap();
        assert_eq!(found.len(), 1);
        assert_eq!(found[0]["length"], 5.05);
        // A tighter tolerance finds nothing.
        let value = run(
            &design(),
            &json!({"queryType": "similar", "entityToken": handle, "tolerance": 0.001}),
            &mut tokens,
            &mut buffers,
            Some(&seam),
            None,
        );
        assert_eq!(value["similar"].as_array().unwrap().len(), 0);
    }

    #[test]
    fn faces_pagination_legacy_and_guard() {
        let seam = stub();
        let mut tokens = TokenCache::new();
        let mut buffers = TokenBufferStore::new();
        // Legacy shape: no pagination metadata.
        let value = run(
            &design(),
            &json!({"queryType": "faces"}),
            &mut tokens,
            &mut buffers,
            Some(&seam),
            None,
        );
        assert!(value.get("pagination").is_none());
        assert_eq!(value["faces"].as_array().unwrap().len(), 2);
        // Pagination shape.
        let value = run(
            &design(),
            &json!({"queryType": "faces", "limit": 1, "offset": 0}),
            &mut tokens,
            &mut buffers,
            Some(&seam),
            None,
        );
        assert_eq!(value["pagination"]["totalAvailable"], 2);
        assert_eq!(value["pagination"]["hasMore"], true);
        assert_eq!(value["pagination"]["returnedCount"], 1);
        assert!(!value["truncationReason"].as_str().unwrap().is_empty());
        // A limit above 10000 is refused, not clamped.
        let value = run(
            &design(),
            &json!({"queryType": "faces", "limit": 99999}),
            &mut tokens,
            &mut buffers,
            Some(&seam),
            None,
        );
        assert!(value["error"].is_string());
        // A filter alone keeps the plain shape.
        let value = run(
            &design(),
            &json!({"queryType": "faces", "minArea": 15}),
            &mut tokens,
            &mut buffers,
            Some(&seam),
            None,
        );
        assert!(value.get("pagination").is_none());
        assert_eq!(value["faces"].as_array().unwrap().len(), 1);
    }

    #[test]
    fn sort_order_validation() {
        let seam = stub();
        let mut tokens = TokenCache::new();
        let mut buffers = TokenBufferStore::new();
        // DESCENDING passes; desc fails (§3.4).
        let value = run(
            &design(),
            &json!({"queryType": "faces", "sortBy": "area", "sortOrder": "DESCENDING"}),
            &mut tokens,
            &mut buffers,
            Some(&seam),
            None,
        );
        assert_eq!(value["faces"][0]["area"], 20.0);
        let value = run(
            &design(),
            &json!({"queryType": "faces", "sortBy": "area", "sortOrder": "desc"}),
            &mut tokens,
            &mut buffers,
            Some(&seam),
            None,
        );
        assert!(value["error"].as_str().unwrap().contains("sortOrder"));
    }

    #[test]
    fn reversed_range_fails_validation() {
        let seam = stub();
        let mut tokens = TokenCache::new();
        let mut buffers = TokenBufferStore::new();
        let value = run(
            &design(),
            &json!({"queryType": "faces", "minArea": 30, "maxArea": 10}),
            &mut tokens,
            &mut buffers,
            Some(&seam),
            None,
        );
        assert!(value["error"].as_str().unwrap().contains("greater than"));
    }

    #[test]
    fn edges_by_type_requires_the_enum() {
        let seam = stub();
        let mut tokens = TokenCache::new();
        let mut buffers = TokenBufferStore::new();
        let value = run(
            &design(),
            &json!({"queryType": "edgesByType"}),
            &mut tokens,
            &mut buffers,
            Some(&seam),
            None,
        );
        assert_eq!(value["error"], "missing required parameter edgeType");
        let value = run(
            &design(),
            &json!({"queryType": "edgesByType", "edgeType": "diagonal"}),
            &mut tokens,
            &mut buffers,
            Some(&seam),
            None,
        );
        assert!(
            value["error"]
                .as_str()
                .unwrap()
                .contains("invalid edgeType")
        );
        let value = run(
            &design(),
            &json!({"queryType": "edgesByType", "edgeType": "concave"}),
            &mut tokens,
            &mut buffers,
            Some(&seam),
            None,
        );
        // edge:1 ends with '1': concave in the stub.
        assert_eq!(value["edges"].as_array().unwrap().len(), 1);
    }

    #[test]
    fn selection_is_empty_headless() {
        let mut tokens = TokenCache::new();
        let mut buffers = TokenBufferStore::new();
        let value = run(
            &design(),
            &json!({"queryType": "selection"}),
            &mut tokens,
            &mut buffers,
            None,
            None,
        );
        assert_eq!(value["selection"], json!([]));
    }

    #[test]
    fn user_parameters_empty_design() {
        let mut tokens = TokenCache::new();
        let mut buffers = TokenBufferStore::new();
        let value = run(
            &design(),
            &json!({"queryType": "userParameters"}),
            &mut tokens,
            &mut buffers,
            None,
            None,
        );
        assert_eq!(value["success"], true);
        assert_eq!(value["parameters"], json!([]));
    }

    #[test]
    fn feature_query_requires_feature_type() {
        let mut tokens = TokenCache::new();
        let mut buffers = TokenBufferStore::new();
        let value = run(
            &design(),
            &json!({"queryType": "feature"}),
            &mut tokens,
            &mut buffers,
            None,
            None,
        );
        assert_eq!(value["error"], "missing required parameter featureType");
        // shell has no feature class: the empty array is valid (§3.1).
        let value = run(
            &design(),
            &json!({"queryType": "feature", "featureType": "shell"}),
            &mut tokens,
            &mut buffers,
            None,
            None,
        );
        assert_eq!(value["features"], json!([]));
        assert_eq!(value["count"], 0);
    }

    #[test]
    fn feature_query_types_features_by_the_collecting_word() {
        let mut design = design();
        design.add_feature(FeatureClass::Fillet, &[]).unwrap();
        design.add_feature(FeatureClass::Hole, &[]).unwrap();
        design.add_feature(FeatureClass::Fillet, &[]).unwrap();
        let mut tokens = TokenCache::new();
        let mut buffers = TokenBufferStore::new();
        let mut query = |feature_type: &str| {
            run(
                &design,
                &json!({"queryType": "feature", "featureType": feature_type}),
                &mut tokens,
                &mut buffers,
                None,
                None,
            )
        };
        let value = query("all");
        let types: Vec<&str> = value["features"]
            .as_array()
            .unwrap()
            .iter()
            .map(|f| f["summary"]["type"].as_str().unwrap())
            .collect();
        // Collected once per word, in word order.
        assert_eq!(types, ["fillet", "fillet", "hole"]);
        assert_eq!(query("hole")["count"], 1);
        // The word must match exactly.
        assert!(query("Hole")["error"].is_string());
    }

    #[test]
    fn a_box_sketch_lists_with_its_token_component_and_profile() {
        let mut design = design();
        let mut tokens = TokenCache::new();
        let mut buffers = TokenBufferStore::new();
        let made = crate::primitives::create_box(&mut design, &json!({}), &mut tokens);
        assert_eq!(made["success"], true, "{made}");
        let value = run(
            &design,
            &json!({"queryType": "sketches"}),
            &mut tokens,
            &mut buffers,
            None,
            None,
        );
        assert_eq!(value["count"], 1);
        let sketch = &value["sketches"][0];
        assert_eq!(sketch["name"], "Sketch1");
        assert!(sketch["entityToken"].as_u64().is_some());
        assert!(sketch["componentToken"].as_u64().is_some());
        assert_eq!(sketch["profileCount"], 1);
        let value = run(
            &design,
            &json!({"queryType": "sketchProfiles"}),
            &mut tokens,
            &mut buffers,
            None,
            None,
        );
        assert_eq!(value["count"], 1);
        let profile = &value["sketchProfiles"][0];
        assert_eq!(profile["sketchName"], "Sketch1");
        assert_eq!(profile["sketchToken"], sketch["entityToken"]);
        assert_ne!(profile["entityToken"], sketch["entityToken"]);
        // The default box sketch is a 5 cm square.
        assert!((profile["area"].as_f64().unwrap() - 25.0).abs() < 1e-9);
    }

    #[test]
    fn feature_query_sorts_on_timeline_index_and_reports_the_page() {
        let mut design = design();
        for _ in 0..3 {
            design.add_feature(FeatureClass::Fillet, &[]).unwrap();
        }
        let mut tokens = TokenCache::new();
        let mut buffers = TokenBufferStore::new();
        let mut query = |args: Value| run(&design, &args, &mut tokens, &mut buffers, None, None);
        let plain = query(json!({"queryType": "feature", "featureType": "fillet"}));
        assert!(plain.get("pagination").is_none());
        let value = query(json!({"queryType": "feature", "featureType": "fillet",
            "sortBy": "timelineIndex", "sortOrder": "descending", "limit": 2}));
        let indices: Vec<i64> = value["features"]
            .as_array()
            .unwrap()
            .iter()
            .map(|f| f["summary"]["timelineIndex"].as_i64().unwrap())
            .collect();
        assert_eq!(indices, [2, 1]);
        assert_eq!(value["count"], 2);
        assert_eq!(
            value["pagination"],
            json!({"autoPaginated": false, "hasMore": true, "limit": 2, "offset": 0,
                   "returnedCount": 2, "totalAvailable": 3})
        );
        // A limit above the maximum is refused, not clamped.
        let value =
            query(json!({"queryType": "feature", "featureType": "fillet", "limit": 99_999}));
        assert!(value["error"].is_string());
    }

    #[test]
    fn timeline_details_name_the_type_without_namespace() {
        let mut design = design();
        design.add_feature(FeatureClass::Box, &[]).unwrap();
        design.add_sketch(Some("Sketch1")).unwrap();
        let mut tokens = TokenCache::new();
        let mut buffers = TokenBufferStore::new();
        let value = run(
            &design,
            &json!({"queryType": "timeline", "includeDetails": true}),
            &mut tokens,
            &mut buffers,
            None,
            None,
        );
        let types: Vec<&str> = value["timeline"]
            .as_array()
            .unwrap()
            .iter()
            .map(|item| item["entityType"].as_str().unwrap())
            .collect();
        assert_eq!(types, ["BoxFeature", "Sketch"]);
    }

    #[test]
    fn timeline_reports_marker_and_items() {
        let design = design();
        let mut tokens = TokenCache::new();
        let mut buffers = TokenBufferStore::new();
        let value = run(
            &design,
            &json!({"queryType": "timeline"}),
            &mut tokens,
            &mut buffers,
            None,
            None,
        );
        assert_eq!(value["markerPosition"], 0);
        assert_eq!(value["totalTimelineItems"], 0);
        assert_eq!(value["timeline"], json!([]));
    }

    #[test]
    fn active_command_is_null_headless() {
        let mut tokens = TokenCache::new();
        let mut buffers = TokenBufferStore::new();
        let value = run(
            &design(),
            &json!({"queryType": "activeCommand"}),
            &mut tokens,
            &mut buffers,
            None,
            None,
        );
        assert!(value["activeCommand"].is_null());
    }

    #[test]
    fn excluded_cloud_queries_error() {
        let mut tokens = TokenCache::new();
        let mut buffers = TokenBufferStore::new();
        for qt in ["licensing", "projects"] {
            let value = run(
                &design(),
                &json!({"queryType": qt}),
                &mut tokens,
                &mut buffers,
                None,
                None,
            );
            assert!(value["error"].as_str().unwrap().contains("excluded"));
        }
    }

    #[test]
    fn token_buffer_overflow_errors_above_2000() {
        let mut buffers = TokenBufferStore::new();
        let items: Vec<Value> = (0..2001)
            .map(|i| json!({"entityToken": i, "area": 1.0}))
            .collect();
        let value = maybe_compress("faces", "faces", items, &mut buffers);
        assert_eq!(value["maxAllowed"], 2000);
        assert_eq!(value["entityCount"], 2001);
        assert!(buffers.is_empty());
        // At 2000 a buffer is stored.
        let items: Vec<Value> = (0..2000)
            .map(|i| json!({"entityToken": i, "area": 1.0}))
            .collect();
        let value = maybe_compress("faces", "faces", items, &mut buffers);
        assert_eq!(value["entityCount"], 2000);
        assert!(value["tokenBuffer"].as_str().unwrap().starts_with("Faces_"));
    }

    #[test]
    fn inline_limit_is_50() {
        let mut buffers = TokenBufferStore::new();
        let items: Vec<Value> = (0..50).map(|i| json!({"entityToken": i})).collect();
        let value = maybe_compress("edges", "edges", items, &mut buffers);
        assert_eq!(value["edges"].as_array().unwrap().len(), 50);
        assert!(buffers.is_empty());
    }

    #[test]
    #[allow(clippy::arc_with_non_send_sync)]
    fn design_helper_types_compile() {
        // Keeps the cw_design/cw_features imports honest.
        let _ = Arc::new(Mutex::new(design()));
        let _ = EntryKind::Sketch;
    }
}
