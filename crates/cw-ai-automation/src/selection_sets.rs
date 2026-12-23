//! Named selection sets over MCP: Create `selectionSet`, Read `selectionSets` and
//! `selectionSet`, Update `selectionSet` (`add`, `remove`, `rename`), and the delete
//! entry point the tools do not route.
//!
//! Token ids are resolved through the token cache to entity tokens; an id that does
//! not name a live entity (a design entry, component or sketch profile, or a body,
//! face or edge of the geometry backend) fails to resolve. Ids that name the same
//! entity count once. A set's entities are read back without the ones that no longer
//! exist. Every answer has the success or failure shape of the other tools.

use serde_json::{Map, Value, json};

use cw_design::Design;

use crate::geometry::GeometrySeam;
use crate::server::failure_object;
use crate::tokens::{TokenCache, check_token_id_array};

/// Whether an entity token names a live entity.
fn is_live(design: &Design, geometry: Option<&dyn GeometrySeam>, token: &str) -> bool {
    if design.is_design_token_live(token) {
        return true;
    }
    let Some(geometry) = geometry else {
        return false;
    };
    geometry.list_bodies().iter().any(|b| b.token == token)
        || geometry.list_faces().iter().any(|f| f.token == token)
        || geometry.list_edges().iter().any(|e| e.token == token)
}

/// The resolved entities of token ids, in first-seen order with repeats dropped, and
/// the number of ids that resolve to nothing.
fn resolve(
    design: &Design,
    geometry: Option<&dyn GeometrySeam>,
    ids: &[u32],
    tokens: &mut TokenCache,
) -> (Vec<String>, usize) {
    let mut entities: Vec<String> = Vec::new();
    let mut failed = 0;
    for id in ids {
        match tokens.decode(*id) {
            Some(token) if is_live(design, geometry, &token) => {
                if !entities.contains(&token) {
                    entities.push(token);
                }
            }
            _ => failed += 1,
        }
    }
    (entities, failed)
}

/// Resolves the ids or gives the failure for none resolving.
fn resolve_some(
    design: &Design,
    geometry: Option<&dyn GeometrySeam>,
    ids: &[u32],
    tokens: &mut TokenCache,
) -> Result<(Vec<String>, usize), Value> {
    let (entities, failed) = resolve(design, geometry, ids, tokens);
    if entities.is_empty() {
        return Err(failure_object(format!(
            "none of the {} token ids names an existing entity",
            ids.len()
        )));
    }
    Ok((entities, failed))
}

/// The live entities of the set at `index`.
fn live_entities(
    design: &Design,
    geometry: Option<&dyn GeometrySeam>,
    index: usize,
) -> Vec<String> {
    design
        .selection_set(index)
        .map(|set| {
            set.entities
                .into_iter()
                .filter(|token| is_live(design, geometry, token))
                .collect()
        })
        .unwrap_or_default()
}

/// The position of the set named `name`, or the failure naming it.
fn find(design: &Design, name: &str) -> Result<usize, Value> {
    design
        .selection_set_by_name(name)
        .ok_or_else(|| failure_object(format!("no selection set is named '{name}'")))
}

/// A success answer with the given data keys.
fn success_with(message: String, data: Map<String, Value>) -> Value {
    let mut object = Map::new();
    object.insert("success".to_owned(), json!(true));
    object.insert("message".to_owned(), json!(message));
    object.extend(data);
    Value::Object(object)
}

/// The note on ids that resolved to nothing, for a message.
fn failed_note(failed: usize) -> String {
    if failed == 0 {
        String::new()
    } else {
        format!(" ({failed} token ids named no entity)")
    }
}

/// `setName` of an object, when it is a string.
fn set_name(object: &Value) -> Option<&str> {
    object.get("setName").and_then(Value::as_str)
}

/// Create `selectionSet`: `object.setName` and `object.entityTokens`. The answer
/// carries the new set's name (made unique by the design) and its entity count.
pub fn create(
    design: &mut Design,
    args: &Value,
    object: &Map<String, Value>,
    tokens: &mut TokenCache,
    geometry: Option<&dyn GeometrySeam>,
) -> Value {
    if !args.get("object").is_some_and(Value::is_object) {
        return failure_object("'object' must be an object holding setName and entityTokens");
    }
    let object = Value::Object(object.clone());
    let Some(name) = set_name(&object) else {
        return failure_object("'setName' must be a string");
    };
    let ids = match check_token_id_array(object.get("entityTokens"), "entityTokens") {
        Ok(ids) => ids,
        Err(message) => return failure_object(message),
    };
    let (entities, failed) = match resolve_some(design, geometry, &ids, tokens) {
        Ok(resolved) => resolved,
        Err(failure) => return failure,
    };
    let Ok(index) = design.add_selection_set(&entities, name) else {
        return failure_object(format!("the selection set '{name}' could not be made"));
    };
    let created = design
        .selection_set(index)
        .map(|s| s.name())
        .unwrap_or_default();
    let mut data = Map::new();
    data.insert("setName".to_owned(), json!(created));
    data.insert("entityCount".to_owned(), json!(entities.len()));
    success_with(
        format!(
            "Made selection set '{created}' of {} entities{}",
            entities.len(),
            failed_note(failed)
        ),
        data,
    )
}

/// Read `selectionSets`: every set's name and entity count, in creation order.
#[must_use]
pub fn list(design: &Design, geometry: Option<&dyn GeometrySeam>) -> Value {
    let sets: Vec<Value> = (0..design.selection_set_count())
        .filter_map(|index| {
            let set = design.selection_set(index).ok()?;
            Some(json!({
                "name": set.name(),
                "entityCount": live_entities(design, geometry, index).len(),
            }))
        })
        .collect();
    let mut data = Map::new();
    data.insert("count".to_owned(), json!(sets.len()));
    data.insert("sets".to_owned(), Value::Array(sets));
    success_with(
        format!("Found {} selection sets", design.selection_set_count()),
        data,
    )
}

/// Read `selectionSet`: the token ids of the named set's entities.
pub fn get(
    design: &Design,
    args: &Value,
    tokens: &mut TokenCache,
    geometry: Option<&dyn GeometrySeam>,
) -> Value {
    let Some(name) = set_name(args) else {
        return failure_object("'setName' must be a string");
    };
    let index = match find(design, name) {
        Ok(index) => index,
        Err(failure) => return failure,
    };
    let ids: Vec<Value> = live_entities(design, geometry, index)
        .iter()
        .map(|token| json!(tokens.encode(token)))
        .collect();
    let mut data = Map::new();
    data.insert("count".to_owned(), json!(ids.len()));
    data.insert("entityTokens".to_owned(), Value::Array(ids));
    success_with(
        format!("Read {} entities of selection set '{name}'", data["count"]),
        data,
    )
}

/// Update `selectionSet`: `modifications.operation` is `add` (the default), `remove`
/// or `rename`.
pub fn update(
    design: &mut Design,
    modifications: Option<&Value>,
    tokens: &mut TokenCache,
    geometry: Option<&dyn GeometrySeam>,
) -> Value {
    let Some(modifications) = modifications.filter(|m| m.is_object()) else {
        return failure_object("'modifications' must be an object");
    };
    let operation = match modifications.get("operation") {
        None => "add",
        Some(Value::String(operation)) => operation.as_str(),
        Some(_) => {
            return failure_object(
                "'operation' in modifications must be a string: add, remove or rename",
            );
        }
    };
    match operation {
        "add" => change_entities(design, modifications, tokens, geometry, true),
        "remove" => change_entities(design, modifications, tokens, geometry, false),
        "rename" => rename(design, modifications),
        other => failure_object(format!(
            "unknown selection set operation '{other}'; use add, remove or rename"
        )),
    }
}

/// Adds entities to a set (repeats skipped) or removes them from it.
fn change_entities(
    design: &mut Design,
    modifications: &Value,
    tokens: &mut TokenCache,
    geometry: Option<&dyn GeometrySeam>,
    add: bool,
) -> Value {
    let Some(name) = set_name(modifications) else {
        return failure_object("'setName' in modifications must be a string");
    };
    let ids = match check_token_id_array(modifications.get("entityTokens"), "entityTokens") {
        Ok(ids) => ids,
        Err(message) => return failure_object(message),
    };
    let index = match find(design, name) {
        Ok(index) => index,
        Err(failure) => return failure,
    };
    let (given, failed) = match resolve_some(design, geometry, &ids, tokens) {
        Ok(resolved) => resolved,
        Err(failure) => return failure,
    };
    let current = live_entities(design, geometry, index);
    let mut data = Map::new();
    let entities = if add {
        let mut entities = current;
        let mut added = 0usize;
        let mut duplicates = 0usize;
        for token in given {
            if entities.contains(&token) {
                duplicates += 1;
            } else {
                entities.push(token);
                added += 1;
            }
        }
        data.insert("added".to_owned(), json!(added));
        data.insert("total".to_owned(), json!(entities.len()));
        data.insert("duplicates".to_owned(), json!(duplicates));
        entities
    } else {
        let entities: Vec<String> = current
            .iter()
            .filter(|token| !given.contains(token))
            .cloned()
            .collect();
        let removed = current.len() - entities.len();
        if removed == 0 {
            return failure_object(format!(
                "nothing was removed from selection set '{name}': no given entity is in it"
            ));
        }
        data.insert("removed".to_owned(), json!(removed));
        data.insert("remaining".to_owned(), json!(entities.len()));
        entities
    };
    if design.set_selection_set_entities(index, &entities).is_err() {
        return failure_object(format!("the selection set '{name}' could not be changed"));
    }
    let verb = if add { "Added" } else { "Removed" };
    let count = if add {
        &data["added"]
    } else {
        &data["removed"]
    };
    let message = format!(
        "{verb} {count} entities in selection set '{name}'{}",
        failed_note(failed)
    );
    success_with(message, data)
}

/// Renames a set: `oldName` and a different `newName`. The answer carries the name the
/// set ends up with (made unique by the design).
fn rename(design: &mut Design, modifications: &Value) -> Value {
    let Some(old_name) = modifications.get("oldName").and_then(Value::as_str) else {
        return failure_object("'oldName' in modifications must be a string");
    };
    let Some(new_name) = modifications.get("newName").and_then(Value::as_str) else {
        return failure_object("'newName' in modifications must be a string");
    };
    if new_name == old_name {
        return failure_object("the new name must differ from the old name");
    }
    let index = match find(design, old_name) {
        Ok(index) => index,
        Err(failure) => return failure,
    };
    if design.rename_selection_set(index, new_name).is_err() {
        return failure_object(format!(
            "selection set '{old_name}' could not be renamed to '{new_name}'"
        ));
    }
    let renamed = design
        .selection_set(index)
        .map(|s| s.name())
        .unwrap_or_default();
    let mut data = Map::new();
    data.insert("oldName".to_owned(), json!(old_name));
    data.insert("newName".to_owned(), json!(renamed));
    success_with(
        format!("Renamed selection set '{old_name}' to '{renamed}'"),
        data,
    )
}

/// Deletes the set named `args.setName`. No tool routes this; it is the library's own
/// entry point.
pub fn delete(design: &mut Design, args: &Value) -> Value {
    let Some(name) = set_name(args) else {
        return failure_object("'setName' must be a string");
    };
    let index = match find(design, name) {
        Ok(index) => index,
        Err(failure) => return failure,
    };
    if design.delete_selection_set(index).is_err() {
        return failure_object(format!("the selection set '{name}' could not be deleted"));
    }
    json!({"success": true, "message": format!("Deleted selection set '{name}'")})
}

#[cfg(test)]
mod tests {
    use super::*;
    use cw_design::NewDesignOptions;

    /// A design with two sketches and the token ids of their entries.
    fn setup() -> (Design, TokenCache, u32, u32) {
        let mut design = Design::new(NewDesignOptions::default());
        let a = design.add_sketch(Some("A")).unwrap();
        let b = design.add_sketch(Some("B")).unwrap();
        let mut tokens = TokenCache::new();
        let ta = tokens.encode(&design.entry_token(a).unwrap());
        let tb = tokens.encode(&design.entry_token(b).unwrap());
        (design, tokens, ta, tb)
    }

    #[test]
    fn create_list_get_add_remove_rename_and_delete() {
        let (mut d, mut t, a, b) = setup();
        let args = json!({"featureType": "selectionSet", "object": {"setName": "S", "entityTokens": [a, a]}});
        let r = create(
            &mut d,
            &args,
            args["object"].as_object().unwrap(),
            &mut t,
            None,
        );
        assert_eq!(
            (
                r["success"].clone(),
                r["setName"].clone(),
                r["entityCount"].clone()
            ),
            (json!(true), json!("S"), json!(1))
        );
        // A taken name is made unique.
        let r = create(
            &mut d,
            &args,
            args["object"].as_object().unwrap(),
            &mut t,
            None,
        );
        assert_eq!(r["setName"], "S (1)");

        let l = list(&d, None);
        assert_eq!(l["count"], 2);
        assert_eq!(l["sets"][1], json!({"name": "S (1)", "entityCount": 1}));

        let add = json!({"setName": "S", "entityTokens": [a, b]});
        let r = update(&mut d, Some(&add), &mut t, None);
        assert_eq!(
            (
                r["added"].clone(),
                r["total"].clone(),
                r["duplicates"].clone()
            ),
            (json!(1), json!(2), json!(1))
        );
        assert!(r.get("removed").is_none());

        let g = get(&d, &json!({"setName": "S"}), &mut t, None);
        assert_eq!(
            (g["count"].clone(), g["entityTokens"].clone()),
            (json!(2), json!([a, b]))
        );

        let remove = json!({"operation": "remove", "setName": "S", "entityTokens": [b]});
        let r = update(&mut d, Some(&remove), &mut t, None);
        assert_eq!(
            (r["removed"].clone(), r["remaining"].clone()),
            (json!(1), json!(1))
        );
        // Removing what is not in the set fails.
        assert_eq!(
            update(&mut d, Some(&remove), &mut t, None)["success"],
            false
        );

        let rename_to_taken = json!({"operation": "rename", "oldName": "S", "newName": "S (1)"});
        let r = update(&mut d, Some(&rename_to_taken), &mut t, None);
        assert_eq!(
            (r["oldName"].clone(), r["newName"].clone()),
            (json!("S"), json!("S (1) (1)"))
        );

        assert_eq!(
            delete(&mut d, &json!({"setName": "S (1)"}))["success"],
            true
        );
        assert_eq!(list(&d, None)["count"], 1);
    }

    #[test]
    fn checks_run_in_the_original_order() {
        let (mut d, mut t, a, _) = setup();
        let no_object = json!({"featureType": "selectionSet"});
        assert_eq!(
            create(&mut d, &no_object, &Map::new(), &mut t, None)["success"],
            false
        );
        let unknown = json!({"object": {"setName": "S", "entityTokens": [999]}});
        let r = create(
            &mut d,
            &unknown,
            unknown["object"].as_object().unwrap(),
            &mut t,
            None,
        );
        assert_eq!(r["success"], false);
        assert_eq!(d.selection_set_count(), 0);

        // An unknown operation and a non-string one fail; a missing one is add.
        let bad = json!({"operation": "merge", "setName": "S", "entityTokens": [a]});
        assert_eq!(update(&mut d, Some(&bad), &mut t, None)["success"], false);
        let bad = json!({"operation": 3});
        assert_eq!(update(&mut d, Some(&bad), &mut t, None)["success"], false);
        assert_eq!(update(&mut d, None, &mut t, None)["success"], false);
        // Add to a set that does not exist fails on the name.
        let add = json!({"setName": "S", "entityTokens": [a]});
        assert_eq!(update(&mut d, Some(&add), &mut t, None)["success"], false);
        // Renaming to the same name fails before the set is looked up.
        let same = json!({"operation": "rename", "oldName": "X", "newName": "X"});
        assert_eq!(update(&mut d, Some(&same), &mut t, None)["success"], false);
        assert_eq!(
            get(&d, &json!({"setName": "S"}), &mut t, None)["success"],
            false
        );
    }

    #[test]
    fn entities_that_no_longer_exist_are_not_read_back() {
        let (mut d, mut t, a, b) = setup();
        let args = json!({"object": {"setName": "S", "entityTokens": [a, b]}});
        create(
            &mut d,
            &args,
            args["object"].as_object().unwrap(),
            &mut t,
            None,
        );
        let sketch_b = d.find_entity_by_token(t.peek(b)).unwrap()[0];
        d.delete_object(sketch_b).unwrap();
        let g = get(&d, &json!({"setName": "S"}), &mut t, None);
        assert_eq!(g["entityTokens"], json!([a]));
        assert_eq!(list(&d, None)["sets"][0]["entityCount"], 1);
    }
}
