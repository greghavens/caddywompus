//! Value types in a record's name/value map: each is read by its member set at the version the
//! segment's type table records for it, to exactly its end, and written back byte for byte.

use cw_f3d::member_sets::{
    BASE_OCCURRENCE_PATH, PROGENITOR_AUX_DATA, REFERENCE_TEMPERATURES, SCENE_NODE_REFERENCE,
    SIM_MATERIAL_OVERRIDES, VECTOR_3D, VISUAL_MATERIAL,
};
use cw_f3d::members::{Listed, Value, schema};
use cw_f3d::prefix::{Grammar, MapValue, RecordPrefix};

const G: Grammar = Grammar::FUSION_2707;

/// The type table entry of type `id` at `version`, with the parent a current file records: the
/// type's base.
fn listed(id: &[u8], version: u32) -> Listed<'static> {
    let parent = schema(id).and_then(|s| s.base).unwrap_or("");
    Listed {
        version,
        parent: parent.as_bytes(),
    }
}

fn narrow(out: &mut Vec<u8>, s: &str) {
    out.extend_from_slice(&(s.len() as u32).to_le_bytes());
    out.extend_from_slice(s.as_bytes());
}

fn wide(out: &mut Vec<u8>, s: &str) {
    let units: Vec<u16> = s.encode_utf16().collect();
    out.extend_from_slice(&(units.len() as u32).to_le_bytes());
    for u in units {
        out.extend_from_slice(&u.to_le_bytes());
    }
}

fn f32s(out: &mut Vec<u8>, v: &[f32]) {
    for x in v {
        out.extend_from_slice(&x.to_le_bytes());
    }
}

fn u32s(out: &mut Vec<u8>, v: &[u32]) {
    for x in v {
        out.extend_from_slice(&x.to_le_bytes());
    }
}

/// A same-segment reference to object `id`.
fn object_ref(out: &mut Vec<u8>, id: u64) {
    out.push(1);
    out.extend_from_slice(&id.to_le_bytes());
    out.extend_from_slice(&[0, 0]);
}

/// A body with no subjects and one map entry `name` of type `type_id` holding `value`.
fn body(name: &str, type_id: &str, value: &[u8]) -> Vec<u8> {
    let mut b = vec![0, 1];
    u32s(&mut b, &[1]);
    narrow(&mut b, name);
    narrow(&mut b, type_id);
    b.extend_from_slice(value);
    b
}

/// Parse `b` with `versions` as the type table, check it decodes to its end and re-encodes
/// identically, and return the one value.
fn round_trip(b: &[u8], versions: &[(&str, u32)]) -> cw_f3d::members::Object {
    let lookup = |id: &[u8]| {
        versions
            .iter()
            .find(|(t, _)| t.as_bytes() == id)
            .map(|(_, v)| listed(id, *v))
    };
    let p = RecordPrefix::parse_in(b, G, &lookup).unwrap();
    assert_eq!(p.len, b.len(), "the map ends where the body ends");
    assert_eq!(p.to_vec(G).unwrap(), b);
    let map = p.map.unwrap();
    assert_eq!(map.len(), 1);
    match map.into_iter().next().unwrap().value {
        MapValue::Object(o) => o,
        other => panic!("not a value type: {other:?}"),
    }
}

#[test]
fn visual_material_at_its_current_version() {
    let mut v = Vec::new();
    f32s(&mut v, &[0.25, 0.5, 0.75, 1.0]);
    v.push(0); // no asset manager
    v.push(1); // use the custom colour
    wide(&mut v, "a");
    wide(&mut v, "lib");
    wide(&mut v, "n");
    wide(&mut v, "m");
    f32s(&mut v, &[90.0, 2.0]);
    assert_eq!(v.len(), 54);
    let o = round_trip(
        &body("colour", VISUAL_MATERIAL, &v),
        &[(VISUAL_MATERIAL, 1)],
    );
    assert_eq!(o.version, 1);
    assert_eq!(o.get("library_id"), Some(&Value::Wide("lib".into())));
    assert_eq!(o.get("rotation"), Some(&Value::F32(90f32.to_bits())));
    match o.get("custom_color") {
        Some(Value::Object(c)) => assert_eq!(c.get("blue"), Some(&Value::F32(0.75f32.to_bits()))),
        other => panic!("{other:?}"),
    }
}

#[test]
fn visual_material_at_version_zero_uses_the_older_member_set() {
    let mut v = Vec::new();
    f32s(&mut v, &[1.0, 0.0, 0.0, 1.0]);
    v.push(1);
    wide(&mut v, "n");
    wide(&mut v, "m");
    f32s(&mut v, &[0.0, 1.0]);
    let b = body("colour", VISUAL_MATERIAL, &v);
    let o = round_trip(&b, &[(VISUAL_MATERIAL, 0)]);
    assert_eq!(o.version, 0);
    assert_eq!(o.get("library_id"), None);
    assert_eq!(o.get("name"), Some(&Value::Wide("n".into())));
    // Read at version 1, the same bytes do not fit.
    let at_one = |id: &[u8]| (id == VISUAL_MATERIAL.as_bytes()).then(|| listed(id, 1));
    if let Ok(p) = RecordPrefix::parse_in(&b, G, &at_one) {
        assert_ne!(p.len, b.len());
    }
}

#[test]
fn design_value_types() {
    let mut v = Vec::new();
    for x in [1.0f64, -2.0, 3.5] {
        v.extend_from_slice(&x.to_le_bytes());
    }
    let o = round_trip(&body("direction", VECTOR_3D, &v), &[(VECTOR_3D, 0)]);
    assert_eq!(o.get("y"), Some(&Value::F64((-2.0f64).to_bits())));

    let o = round_trip(
        &body(
            "progenitor_aux_data",
            PROGENITOR_AUX_DATA,
            &7u32.to_le_bytes(),
        ),
        &[(PROGENITOR_AUX_DATA, 0)],
    );
    assert_eq!(o.get("tag"), Some(&Value::U32(7)));

    // A scene node reference has no bytes: the next entry would start right after its id.
    let o = round_trip(&body("node", SCENE_NODE_REFERENCE, &[]), &[]);
    assert!(o.members.is_empty());
}

fn material_id(out: &mut Vec<u8>, lib: &str, id: &str) {
    wide(out, lib);
    wide(out, id);
    wide(out, "r");
    u32s(out, &[3, 4]);
}

#[test]
fn simulation_material_overrides() {
    let mut v = Vec::new();
    u32s(&mut v, &[2]);
    for (lib, id, factor) in [("L", "A", 2), ("L", "B", 3)] {
        material_id(&mut v, lib, id);
        material_id(&mut v, lib, id);
        u32s(&mut v, &[factor]);
    }
    // Each material id is three one-unit wide strings (18 bytes) and two i32s.
    assert_eq!(v.len(), 4 + 2 * (26 + 26 + 4));
    let o = round_trip(&body("overrides", SIM_MATERIAL_OVERRIDES, &v), &[]);
    match o.get("overrides") {
        Some(Value::Pairs(p)) => assert_eq!(p.len(), 2),
        other => panic!("{other:?}"),
    }
}

#[test]
fn thermal_reference_temperatures_with_an_occurrence_path() {
    let mut v = Vec::new();
    u32s(&mut v, &[1]); // one element
    // Its occurrence path: the base type's version 5 members.
    u32s(&mut v, &[2]);
    object_ref(&mut v, 10);
    object_ref(&mut v, 11);
    v.push(1); // creation state
    u32s(&mut v, &[3, 100, 101, 102]); // passive path ids
    v.push(0); // no source context component
    object_ref(&mut v, 12); // source component
    object_ref(&mut v, 13); // body
    v.extend_from_slice(&293.15f64.to_le_bytes());
    assert_eq!(v.len(), 4 + 4 + 2 * 11 + 1 + 16 + 1 + 11 + 11 + 8);
    let o = round_trip(
        &body("temperatures", REFERENCE_TEMPERATURES, &v),
        &[(BASE_OCCURRENCE_PATH, 5)],
    );
    let Some(Value::Seq(items)) = o.get("temperatures") else {
        panic!()
    };
    let Value::Object(t) = &items[0] else {
        panic!()
    };
    let Some(Value::Object(path)) = t.get("occurrence") else {
        panic!()
    };
    match path.get("component_instances") {
        Some(Value::Seq(refs)) => assert_eq!(refs.len(), 2),
        other => panic!("{other:?}"),
    }
    assert!(path.base.is_some());
}

#[test]
fn an_older_occurrence_path_reads_its_own_member_set() {
    let mut v = Vec::new();
    u32s(&mut v, &[1]);
    u32s(&mut v, &[1]);
    object_ref(&mut v, 10);
    object_ref(&mut v, 12);
    object_ref(&mut v, 13);
    v.extend_from_slice(&1.0f64.to_le_bytes());
    round_trip(
        &body("temperatures", REFERENCE_TEMPERATURES, &v),
        &[(BASE_OCCURRENCE_PATH, 2)],
    );
}

#[test]
fn an_unknown_type_or_version_is_refused() {
    let b = body("x", "00000000-0000-0000-0000-00000000000A", &[1, 2, 3, 4]);
    assert!(RecordPrefix::parse(&b, G).is_err());
    let b = body("v", VECTOR_3D, &[0; 24]);
    let at_nine = |id: &[u8]| (id == VECTOR_3D.as_bytes()).then(|| listed(id, 9));
    assert!(RecordPrefix::parse_in(&b, G, &at_nine).is_err());
}
