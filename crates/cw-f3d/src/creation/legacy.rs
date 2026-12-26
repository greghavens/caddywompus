//! Replace inline mesh bodies, their container and their timeline features together.
//! The old object ids remain on the new bodies for persistent selections.

use super::*;
use crate::assembly_tracking::{BASE_REVISION, COMPONENT_BASE};
use crate::migrators::random_uuid;
use crate::paramesh::ParaMesh;
use std::time::{SystemTime, UNIX_EPOCH};

const OLD_FEATURE: &str = "6050B41C-C7D0-49DF-B5B9-DEC19A6682D2";
const COLLECTION: &str = "443807AD-8025-41A3-8A50-5157579C3D78";
const INDEX: &str = "6FC173DC-C7E3-402C-A8C0-891A26DADF8D";
const GEOMETRY: &str = "A8338A26-5436-433C-8BAC-C3CF024AD595";
const SERIALIZER: &str = "A1BAA3F6-4B67-4A0D-BACC-75F38A2230F3";
const BODY: &str = "EA90DA22-556C-4C61-89BB-20C2681B7A9D";
const PLANAR: &str = "f85f2e62-7627-4922-a16d-53e1275d2aac";
const BOX: &str = "2343b7ab-a2e0-4c66-8b74-99a05e4c670b";
const MAPPING: &str = "702b9cd2-537c-429e-8cc4-22beeeb98c37";
const MAPPING_BASE: &str = "eb7847af-e60d-4ab0-a736-4ac00c1f1d21";
const DISPLAY: &str = "E5B3F49A-D8D0-4EEF-BC2B-FCDDAEF9745E";
const FEATURE: &str = "99F6967E-ED35-4222-B906-5CCF0AC70B53";
const FEATURE_BASE: &str = "A2052F46-21B4-4AAA-9AF1-C371F0AB6CAB";
const OBJECT: &str = "A0A15D26-1F3B-4120-A3F1-9CDDA189AB74";
const FEATURE_LINK: &str = "2FCB0587-233E-449B-9724-9AAE5AA23647";
const PERFORMANCE: &str = "E8BDB9D4-2E39-405C-B05E-E2206AD3F125";
const UPDATE: &str = "6CCF41D5-40BE-48ED-A834-18F3EAED6C57";
const OPERATIONS: &str = "C3423E04-7E85-4B44-8E31-A5FA9C100052";
const ORDER: &str = "B65B5682-9355-44C7-8AFC-823058C4A36B";
const GRAPH: &str = "B13113CC-031E-4F93-8240-C4C10728869F";
const IDS: &str = "5D89B935-3F04-4CAB-81F5-E7B309E7E13F";
const ORIGIN: &str = "5D15E992-1E93-4D79-A553-10D2624148AE";
const MATERIALS: &str = "2C54F6D6-5C2B-4C4A-89A2-2AB486EF152D";
const CONTAINER_KEY: &str = "netfabb.mesh_body";

fn bad(reason: &str) -> F3dError {
    F3dError::invalid("legacy mesh", None, reason)
}
fn pair(a: Value, b: Value) -> Value {
    Value::Pair(Box::new(a), Box::new(b))
}
fn id(value: &Value) -> Option<u64> {
    match value {
        Value::Passive(Reference::Object {
            id,
            place: Place::SameSegment,
            ..
        }) => Some(*id),
        _ => target(Some(value)),
    }
}
fn owner(records: &MigratedRecords, child: u64) -> Result<u64> {
    records
        .get(&child)
        .and_then(|r| r.part(MANAGED_ENTITY))
        .and_then(|p| p.get(PARENT))
        .and_then(id)
        .ok_or_else(|| bad("missing parent"))
}
fn part<'a>(r: &'a mut MigratedRecord, t: &str) -> Result<&'a mut [Value]> {
    Ok(&mut r
        .part_mut(t)
        .ok_or_else(|| bad("missing type part"))?
        .values)
}
fn list(v: &mut Value) -> Result<&mut Vec<Value>> {
    if let Value::Seq(s) = v {
        Ok(s)
    } else {
        Err(bad("missing list"))
    }
}
fn add(out: &mut Creation, id: u64, record: MigratedRecord) {
    out.created.push(CreatedObject {
        id,
        root_name: None,
        record,
    });
}
fn remap(v: &mut Value, map: &BTreeMap<u64, u64>) {
    match v {
        Value::Strong(Reference::Object {
            id,
            place: Place::SameSegment,
            ..
        })
        | Value::Passive(Reference::Object {
            id,
            place: Place::SameSegment,
            ..
        }) => {
            if let Some(new) = map.get(id) {
                *id = *new;
            }
        }
        Value::Object(o) => {
            let mut object = Some(o);
            while let Some(o) = object {
                for (_, m) in &mut o.members {
                    remap(m, map);
                }
                object = o.base.as_deref_mut();
            }
        }
        Value::Seq(s) | Value::Record(s) | Value::Array { items: s, .. } | Value::List(_, s) => {
            for x in s {
                remap(x, map);
            }
        }
        Value::Pair(a, b) => {
            remap(a, map);
            remap(b, map);
        }
        Value::Pairs(s) => {
            for (a, b) in s {
                remap(a, map);
                remap(b, map);
            }
        }
        Value::Optional(Some(x)) | Value::Flagged(_, Some(x)) | Value::Entity(_, x) => {
            remap(x, map)
        }
        _ => {}
    }
}
fn mapping(t: &str) -> Result<MigratedRecord> {
    let mut r = fresh_record(t)?;
    let Value::Object(bounds) = &mut part(&mut r, MAPPING_BASE)?[2] else {
        return Err(bad("invalid map bounds"));
    };
    for ((_, v), x) in bounds.members.iter_mut().zip([-f64::MAX, f64::MAX]) {
        let Value::Object(p) = v else {
            return Err(bad("invalid map point"));
        };
        p.members[0].1 = Value::Record(vec![Value::F64(x.to_bits()); 3]);
    }
    Ok(r)
}
fn body_objects(
    old: &MigratedRecord,
    old_id: u64,
    container: u64,
    number: u32,
    first: u64,
    out: &mut Creation,
) -> Result<()> {
    let mesh = ParaMesh::from_legacy_body(old)?.ok_or_else(|| bad("missing mesh"))?;
    let body = old
        .part(LEGACY_MESH_BODY)
        .ok_or_else(|| bad("missing mesh data"))?;
    let uuid = random_uuid();
    let geometry = mesh.encode_legacy(body, &uuid)?;
    let name = format!("ParaMeshGeometry.{}.paramesh", random_uuid());
    out.blobs.push(CreatedBlob {
        folder: "ParaMeshGeometry.BlobParts",
        name: name.clone(),
        data: geometry.bytes,
    });
    let mut r = fresh_record(GEOMETRY)?;
    let g = part(&mut r, GEOMETRY)?;
    g[0] = Value::F64(geometry.volume.to_bits());
    g[1] = Value::Bool(u8::from(geometry.closed));
    g[4] = Value::Narrow(uuid.into());
    g[5] = strong_to(first + 1);
    add(out, first, r);
    let mut trigger = fresh_record(SERIALIZER)?;
    part(&mut trigger, SERIALIZER)?[0] = passive_to(first);
    set_part(
        &mut trigger,
        BLOB_TRIGGER,
        PART_NAME,
        Value::Wide(name.into()),
    )?;
    add(out, first + 1, trigger);
    let mut obj = managed(first + 2, BODY, container)?;
    let v = part(&mut obj.record, BODY)?;
    v[0] = Value::U32(number);
    v[6] = Value::U64(old_id);
    // The reference initializes both the current and original placements to
    // the old placement. The vertices stay in local space.
    for (index, slot) in [
        (4, 3),
        (7, 4),
        (8, 4),
        (10, 8),
        (11, 17),
        (13, 9),
        (15, 19),
        (17, 10),
        (18, 11),
    ] {
        if let Some(x) = body.get(Field::Slot(slot)) {
            v[index] = x.clone();
        }
    }
    v[12] = strong_to(first + 6);
    v[14] = strong_to(first);
    v[16] = strong_to(first + 5);
    out.created.push(obj);
    add(out, first + 3, mapping(PLANAR)?);
    let mut box_map = mapping(BOX)?;
    let m = crate::asset_migrate::transform(body.get(Field::Slot(4)))
        .ok_or_else(|| bad("invalid placement"))?;
    let box_fields = part(&mut box_map, BOX)?;
    let Value::Object(p) = &mut box_fields[1] else {
        return Err(bad("missing map center"));
    };
    let c = geometry.center;
    p.members[0].1 = Value::Record(
        m.m[..3]
            .iter()
            .map(|r| Value::F64(((r[0] * c[0] + r[1] * c[1] + r[2] * c[2] + r[3]) * 10.).to_bits()))
            .collect(),
    );
    box_fields[2] = Value::Bool(1);
    add(out, first + 4, box_map);
    let mut maps = mapping(MAPPING)?;
    part(&mut maps, MAPPING)?[1] = Value::Seq(vec![
        pair(Value::U32(2), strong_to(first + 3)),
        pair(Value::U32(3), strong_to(first + 4)),
    ]);
    add(out, first + 5, maps);
    let mut display = fresh_record(DISPLAY)?;
    part(&mut display, DISPLAY)?[0] = passive_to(first + 2);
    add(out, first + 6, display);
    Ok(())
}

fn update_graph(fields: &mut [Value], dependencies: &[(u64, u64, u32)]) -> Result<()> {
    fields[0] = Value::Bool(1);
    for (i, reverse) in [(1, false), (3, true)] {
        let links = list(&mut fields[i])?;
        for &(a, b, mask) in dependencies {
            let (a, b) = if reverse { (b, a) } else { (a, b) };
            let link = pair(passive_to(b), Value::U32(mask));
            if let Some(Value::Pair(_, targets)) = links
                .iter_mut()
                .find(|p| matches!(p,Value::Pair(k,_) if id(k)==Some(a)))
            {
                let items = list(targets)?;
                if !items.contains(&link) {
                    items.push(link);
                }
            } else {
                links.push(pair(passive_to(a), Value::Seq(vec![link])));
            }
        }
    }
    Ok(())
}

fn feature(
    records: &mut MigratedRecords,
    old: u64,
    take: &mut dyn FnMut() -> u64,
    out: &mut Creation,
    refs: &mut BTreeMap<u64, u64>,
) -> Result<()> {
    let started = std::time::Instant::now();
    let collection = owner(records, old)?;
    let operations = owner(records, collection)?;
    let component = owner(records, operations)?;
    let f = &records[&old];
    let link = |t: &str, k: usize| {
        f.part(t)
            .and_then(|p| p.values.get(k))
            .and_then(id)
            .ok_or_else(|| bad("missing feature reference"))
    };
    let result = link(FEATURE_LINK, 1)?;
    let update = records
        .get(&result)
        .and_then(|r| r.part(OBJECT))
        .and_then(|p| p.values.get(3))
        .and_then(id)
        .ok_or_else(|| bad("missing result update"))?;
    let owned = [
        old,
        link(OBJECT, 3)?,
        link(PERFORMANCE, 3)?,
        link(FEATURE_BASE, 13)?,
        result,
        update,
    ];
    let first = take();
    refs.insert(old, first);
    for &key in &owned[1..] {
        refs.insert(key, take());
    }
    let mut feature = records
        .remove(&old)
        .ok_or_else(|| bad("no legacy feature"))?;
    feature
        .part_mut(OLD_FEATURE)
        .ok_or_else(|| bad("missing old feature"))?
        .type_id = FEATURE.into();
    let new_part = fresh_record(FEATURE)?.parts.remove(0);
    let p = feature.part_mut(FEATURE).unwrap();
    p.from = new_part.version;
    p.version = new_part.version;
    let manager = records
        .get_mut(&operations)
        .ok_or_else(|| bad("no operation manager"))?;
    let counters = list(&mut part(manager, OPERATIONS)?[1])?;
    let key = Value::Narrow("DcParaMeshBaseFeatureMetaType".into());
    let number = if let Some(Value::Pair(_, v)) = counters
        .iter_mut()
        .find(|p| matches!(p,Value::Pair(k,_) if **k==key))
    {
        let Value::U64(n) = v.as_mut() else {
            return Err(bad("invalid feature count"));
        };
        *n = n.checked_add(1).ok_or_else(|| bad("counter overflow"))?;
        *n
    } else {
        counters.push(pair(key, Value::U64(1)));
        1
    };
    let base = part(&mut feature, FEATURE_BASE)?;
    base[6] = Value::Wide("Base Mesh Feature".into());
    base[7] = Value::U64(number);
    part(&mut feature, OBJECT)?[1] = Value::Bool(0);
    let component = records
        .get_mut(&component)
        .ok_or_else(|| bad("no component"))?;
    let Value::U64(seed) = &mut part(component, DESIGN_COMPONENT)?[11] else {
        return Err(bad("missing operation seed"));
    };
    let entity = *seed;
    *seed = seed
        .checked_add(1)
        .ok_or_else(|| bad("operation id overflow"))?;
    let order = list(
        &mut part(
            records
                .get_mut(&collection)
                .ok_or_else(|| bad("no operation list"))?,
            MANAGED_LIST,
        )?[0],
    )?
    .iter()
    .filter_map(id)
    .map(passive_to)
    .collect::<Vec<_>>();
    let origin = records.iter().find_map(|(&k, r)| {
        (r.part(ORIGIN).is_some() && owner(records, k).ok() == Some(collection)).then_some(k)
    });
    let mut dependencies = vec![(result, old, 1)];
    if let Some(root) = origin {
        dependencies.insert(0, (old, root, 4096));
    }
    for r in records.values_mut() {
        if let Some(p) = r
            .part_mut(ORDER)
            .filter(|p| id(&p.values[0]) == Some(operations))
        {
            p.values[1] = Value::Bool(1);
            p.values[2] = Value::Seq(order.clone());
        }
        if let Some(p) = r
            .part_mut(GRAPH)
            .filter(|p| id(&p.values[2]) == Some(operations))
        {
            update_graph(&mut p.values, &dependencies)?;
        }
        if let Some(p) = r
            .part_mut(IDS)
            .filter(|p| id(&p.values[3]) == Some(operations))
        {
            let fields = &mut p.values;
            let old_key = Value::U64(old);
            list(&mut fields[0])?.retain(|e| !matches!(e,Value::Pair(k,_) if **k==old_key));
            list(&mut fields[0])?.push(pair(
                Value::U64(first),
                Value::Seq(vec![Value::U64(entity)]),
            ));
            let mut retired = Vec::new();
            list(&mut fields[1])?.retain(|e| {
                if let Value::Pair(k, v) = e
                    && **v == old_key
                {
                    retired.push((**k).clone());
                    false
                } else {
                    true
                }
            });
            list(&mut fields[1])?.push(pair(Value::U64(entity), Value::U64(first)));
            list(&mut fields[2])?.extend(retired);
        }
    }
    part(&mut feature, PERFORMANCE)?[1] = Value::F64(started.elapsed().as_secs_f64().to_bits());
    let now = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap_or_default()
        .as_micros() as u64;
    let mut inputs = Vec::new();
    if let Some(root) = origin
        && let Some(time) = records
            .get(&root)
            .and_then(|r| r.part(OBJECT))
            .and_then(|p| id(&p.values[3]))
            .and_then(|u| records.get(&u))
            .and_then(|r| r.part(UPDATE))
            .map(|p| p.values[5].clone())
    {
        inputs.push(pair(passive_to(root), time));
    }
    inputs.push(pair(passive_to(old), Value::U64(now)));
    add(out, first, feature);
    for &key in &owned[1..] {
        let mut child = records
            .remove(&key)
            .ok_or_else(|| bad("missing feature child"))?;
        if let Some(p) = child.part_mut(UPDATE) {
            if key == owned[1] {
                p.values[1] = Value::Bool(1);
                p.values[2] = Value::Bool(1);
                p.values[3] = Value::Seq(std::mem::take(&mut inputs));
                p.values[5] = Value::U64(now);
            } else {
                p.values[5] = Value::U64(now + 1);
            }
        }
        add(out, refs[&key], child);
    }
    Ok(())
}

fn add_material_ref(r: &mut MigratedRecord, idx: usize, asset: &Value) -> Result<()> {
    let fields = part(r, MATERIALS)?;
    let assets = list(&mut fields[idx])?;
    let i = if let Some(i) = assets.iter().position(|x| x == asset) {
        i
    } else {
        assets.push(asset.clone());
        let i = assets.len() - 1;
        list(&mut fields[idx + 1])?.push(Value::U32(0));
        i
    };
    let Some(Value::U32(n)) = list(&mut fields[idx + 1])?.get_mut(i) else {
        return Err(bad("invalid material counter"));
    };
    *n = n
        .checked_add(1)
        .ok_or_else(|| bad("material counter overflow"))?;
    Ok(())
}

// Reuse an existing asset when the imported mesh's old library id has
// changed. Keep the appearance linked to the document's asset manager.
fn material(
    records: &mut MigratedRecords,
    body: &mut MigratedRecord,
    component: u64,
) -> Result<()> {
    let default = records
        .get(&component)
        .and_then(|r| r.part(COMPONENT_BASE))
        .and_then(|p| p.values.get(3))
        .cloned();
    let values = part(body, BODY)?;
    if let Value::Object(physical) = &values[10]
        && let Some(k) = physical.members.first().and_then(|m| id(&m.1))
        && let Some(manager) = records.get_mut(&k)
    {
        let mut asset = physical.members[1].1.clone();
        if !list(&mut part(manager, MATERIALS)?[0])?.contains(&asset)
            && let Some(Value::Object(default)) = default
            && default.members[4].1 == physical.members[4].1
        {
            asset = default.members[1].1.clone();
            values[10] = Value::Object(default);
        }
        add_material_ref(manager, 0, &asset)?;
    }
    if let Value::Object(visual) = &mut values[18]
        && let Some(k) = visual
            .members
            .iter()
            .find(|m| m.0 == "asset_manager")
            .and_then(|m| id(&m.1))
        && let Some(manager) = records.get_mut(&k)
        && let Some((_, v)) = visual.members.iter_mut().find(|m| m.0 == "asset_reference")
        && matches!(v,Value::Wide(w) if !w.units().is_empty())
    {
        add_material_ref(manager, 2, v)?;
    }
    Ok(())
}

pub(super) fn convert(
    records: &mut MigratedRecords,
    take: &mut dyn FnMut() -> u64,
    out: &mut Creation,
) -> Result<()> {
    let mut collections: BTreeMap<u64, Vec<u64>> = BTreeMap::new();
    let mut features = Vec::new();
    for (&key, r) in records.iter() {
        if r.part(LEGACY_MESH_BODY).is_some() {
            collections
                .entry(owner(records, key)?)
                .or_default()
                .push(key);
        }
        if r.part(OLD_FEATURE).is_some() {
            features.push(key);
        }
    }
    let mut refs = BTreeMap::new();
    let count = collections.values().map(Vec::len).sum::<usize>();
    // Temporary objects used to prepare each old mesh, followed by the
    // permanent collection, body records, and replacement features.
    for _ in 0..(1 + 3 * count) {
        out.skipped.push(take());
    }
    for (old, mut bodies) in collections {
        let component = owner(records, old)?;
        let previous = list(
            &mut part(
                records
                    .get_mut(&old)
                    .ok_or_else(|| bad("missing body collection"))?,
                MANAGED_LIST,
            )?[0],
        )?;
        let positions: BTreeMap<_, _> = previous
            .iter()
            .filter_map(id)
            .enumerate()
            .map(|(i, k)| (k, i))
            .collect();
        bodies.sort_by_key(|k| positions.get(k).copied().unwrap_or(usize::MAX));
        previous.retain(|v| !id(v).is_some_and(|k| bodies.contains(&k)));
        let c = records
            .get_mut(&component)
            .ok_or_else(|| bad("missing component"))?;
        part(c, COMPONENT_BASE)?;
        c.part_mut(COMPONENT_BASE)
            .unwrap()
            .set(BASE_REVISION, Value::Uuid(random_uuid().into()))?;
        let entries = list(&mut part(c, DESIGN_COMPONENT)?[15])?;
        let key = Value::Wide(CONTAINER_KEY.into());
        let existing = entries.iter().find_map(|v| match v {
            Value::Pair(k, val) if **k == key => id(val),
            _ => None,
        });
        let container = if let Some(k) = existing {
            k
        } else {
            let k = take();
            let pos=entries.iter().position(|e|matches!(e,Value::Pair(a,_) if matches!(&**a,Value::Wide(v) if v.to_string().as_str()>CONTAINER_KEY))).unwrap_or(entries.len());
            entries.insert(pos, pair(key, strong_to(k)));
            let mut obj = managed(k, COLLECTION, component)?;
            let values = part(&mut obj.record, COLLECTION)?;
            values[1] = Value::Bool(1);
            values[2] = Value::Bool(1);
            let index = take();
            values[3] = strong_to(index);
            out.created.push(obj);
            add(out, index, fresh_record(INDEX)?);
            k
        };
        for key in bodies {
            let r = if let Some(r) = records.get_mut(&container) {
                r
            } else {
                &mut out
                    .created
                    .iter_mut()
                    .find(|o| o.id == container)
                    .ok_or_else(|| bad("missing mesh container"))?
                    .record
            };
            let Value::U32(n) = &mut part(r, COLLECTION)?[0] else {
                return Err(bad("missing mesh count"));
            };
            *n = n.checked_add(1).ok_or_else(|| bad("mesh count overflow"))?;
            let number = *n;
            let first = take();
            for _ in 1..7 {
                take();
            }
            list(&mut part(r, MANAGED_LIST)?[0])?.push(strong_to(first + 2));
            refs.insert(key, first + 2);
            let old_body = records
                .remove(&key)
                .ok_or_else(|| bad("missing old body"))?;
            let start = out.created.len();
            body_objects(&old_body, key, container, number, first, out)?;
            material(records, &mut out.created[start + 2].record, component)?;
        }
    }
    for old in features {
        feature(records, old, take, out, &mut refs)?;
    }
    for record in records
        .values_mut()
        .chain(out.created.iter_mut().map(|o| &mut o.record))
    {
        for p in &mut record.parts {
            for v in &mut p.values {
                remap(v, &refs);
            }
        }
    }
    for _ in 0..8 * count {
        out.skipped.push(take());
    }
    Ok(())
}
