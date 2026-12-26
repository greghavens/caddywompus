//! Build the viewer's indexed JSON columns and the local SQLite tables from
//! the same sequence of entity, attribute and value identifiers.

use super::{Node, Package};
use crate::error::{Result, TranslatorError};
use rusqlite::{Connection, MAIN_DB, params};
use serde_json::{Value, json};

pub(super) fn write(package: &mut Package, nodes: &[Node]) -> Result<()> {
    let mut attrs = vec![json!(0)];
    let mut vals = vec![json!(0)];
    let mut ids = vec![json!(0)];
    let mut avs = vec![];
    let mut offsets = vec![0];
    let mut db = Connection::open_in_memory().map_err(failed)?;
    let tx = db.transaction().map_err(failed)?;
    tx.execute_batch("CREATE TABLE _objects_id(id INTEGER PRIMARY KEY,external_id BLOB,viewable_id BLOB, UNIQUE(external_id,viewable_id));
        CREATE TABLE _objects_attr(id INTEGER PRIMARY KEY,name TEXT,category TEXT,data_type INTEGER,data_type_context TEXT,description TEXT,display_name TEXT,flags INTEGER,display_precision INTEGER,forge_parameter TEXT);
        CREATE TABLE _objects_val(id INTEGER PRIMARY KEY,value BLOB UNIQUE);
        CREATE TABLE _objects_eav(id INTEGER PRIMARY KEY,entity_id INTEGER,attribute_id INTEGER,value_id INTEGER);").map_err(failed)?;
    for (name, category, kind, flags) in [
        ("name", "__name__", 20, 0),
        ("child", "__child__", 11, 1),
        ("parent", "__parent__", 11, 1),
        ("Material", "Physical", 20, 0),
    ] {
        tx.execute(
            "INSERT INTO _objects_attr VALUES(NULL,?1,?2,?3,NULL,NULL,NULL,?4,0,NULL)",
            params![name, category, kind, flags],
        )
        .map_err(failed)?;
        attrs.push(json!([
            name, category, kind, null, null, null, flags, 0, null
        ]));
    }
    for node in nodes {
        let id = ids.len() as i64;
        let external = node.guid.to_string();
        tx.execute(
            "INSERT INTO _objects_id VALUES(?1,?2,NULL)",
            params![id, external],
        )
        .map_err(failed)?;
        ids.push(json!(external));
        offsets.push(avs.len() / 2);
        let mut add = |attr: i64, value: Value| -> Result<()> {
            let sql = match &value {
                Value::String(s) => rusqlite::types::Value::Text(s.clone()),
                _ => rusqlite::types::Value::Integer(value.as_i64().unwrap()),
            };
            let index = if tx
                .execute(
                    "INSERT OR IGNORE INTO _objects_val(value) VALUES(?1)",
                    [&sql],
                )
                .map_err(failed)?
                == 1
            {
                vals.push(value);
                vals.len() as i64 - 1
            } else {
                tx.query_row("SELECT id FROM _objects_val WHERE value=?1", [&sql], |r| {
                    r.get(0)
                })
                .map_err(failed)?
            };
            avs.extend([attr, index]);
            tx.execute(
                "INSERT INTO _objects_eav VALUES(NULL,?1,?2,?3)",
                params![id, attr, index],
            )
            .map_err(failed)?;
            Ok(())
        };
        add(1, json!(node.name))?;
        for child in &node.children {
            add(2, json!(child + 1))?;
        }
        if let Some(parent) = node.parent {
            add(3, json!(parent + 1))?;
        }
        if let Some(material) = &node.material {
            add(4, json!(material))?;
        }
    }
    tx.commit().map_err(failed)?;
    package.files.insert(
        "1/properties.db".into(),
        db.serialize(MAIN_DB).map_err(failed)?.to_vec(),
    );
    for (column, kind, values) in [
        ("attrs", "PropertyAttributes", json!(attrs)),
        ("vals", "PropertyValues", json!(vals)),
        ("ids", "PropertyIDs", json!(ids)),
        ("viewables", "PropertyViewables", json!(vec![0; ids.len()])),
        ("offs", "PropertyOffsets", json!(offsets)),
        ("avs", "PropertyAVs", json!(avs)),
    ] {
        package.json_asset(&format!("objects_{column}.json"), kind, values)?;
    }
    Ok(())
}

fn failed(e: rusqlite::Error) -> TranslatorError {
    TranslatorError::failed(format!("SVF properties: {e}"))
}
