//! Migration checked against documents re-saved by the reference build.
//!
//! `CW_TEST_F3D_DIR` holds the re-saved documents, named `<name>_saved.f3d`, and
//! `CW_TEST_F3D_ORIGINALS_DIR` the documents they were saved from, named `<name>.f3d`. Every
//! record found in both whose type was stored at an older version is migrated with
//! [`migrate_design`] and compared, member by member, with the re-saved record.
//!
//! Some members are set by work done after the whole document has loaded (new objects, the
//! assembly-tracking and browser segments) or by the session that saved it (the view, the
//! document's name), and some are never initialised by the reference, which saves whatever its
//! memory held; [`AFTER_LOAD`], [`SESSION`], [`MODEL`] and [`UNINITIALISED`] list them. The test
//! fails when any other member differs, and when a pending migration matches across all
//! documents that exercise it.

mod common;

use std::collections::{BTreeMap, BTreeSet};
use std::fs;
use std::path::PathBuf;

use cw_f3d::assembly_tracking::{TrackingSegment, create_assembly_tracking};
use cw_f3d::asset_migrate::migrate_design;
use cw_f3d::creation::{AnnotationDefaults, Creation, Options, create_after_load};
use cw_f3d::design::Design;
use cw_f3d::document::F3dDocument;
use cw_f3d::members::{Value, schema};
use cw_f3d::prefix::{IndexKey, Place, Reference};

const ORIGINALS_VAR: &str = "CW_TEST_F3D_ORIGINALS_DIR";

/// Members set by the session that saved the reference documents, not by migration: the
/// projection of the camera it saved with and the name of the document it saved as.
const SESSION: &[(&str, usize)] = &[
    // document settings: the projection of the view the document was saved from
    ("23FD63FB-4EBE-4c85-A42B-5D9809AA3499", 11),
    // component: the name of the document it was saved as
    ("EAF14CD0-75FD-4770-9C01-ABF1A66C2BCA", 11),
];

/// Members set by migrations that need the design model (geometry, parameter evaluation),
/// which the design crate carries out.
const MODEL: &[(&str, usize)] = &[
    // thread: the length parameter its migrator creates
    ("584D9526-EF22-4F6F-9FE1-5FCF1F3CE575", 16),
    // thread: the offset parameter its migrator creates
    ("584D9526-EF22-4F6F-9FE1-5FCF1F3CE575", 17),
    // feature id manager: the entity ids of the objects created
    ("5D89B935-3F04-4CAB-81F5-E7B309E7E13F", 0),
    // angular sketch dimension: recomputed by its migrator
    ("6EEAFDE5-59C4-424D-8EBE-77CDBC562017", 0),
    // parameter table: the numbering of the parameters created
    ("B0556F58-EE09-46A7-B18F-E296F48E5B13", 3),
];

/// Members that are maps keyed by references, which the reference orders by where their targets
/// happen to be in memory: their entries are compared in any order.
const ADDRESS_ORDERED: &[(&str, usize)] = &[
    // hole: the operation id of each origin
    ("1C037A07-4A15-43F6-ABFC-BBF61B9038D4", 13),
];

/// Members the reference never initialises in an object migrated from before they existed: it
/// saves whatever its memory held, so they cannot match.
const UNINITIALISED: &[(&str, usize)] = &[
    // design point reference: the integer added at version 2; the documents the reference
    // wrote at version 2 and 3 hold 72, -1109837532, 2140854520 and 0 in it
    ("69EE2FA7-BCC7-449E-9CA9-976CEFDFED44", 0),
];

/// Members, by type id and position in the registered member set, set after the whole document
/// has loaded by migrations not yet carried out here: the objects they create.
const AFTER_LOAD: &[(&str, usize)] = &[];

/// The options the reference documents were re-saved with: the application's default
/// annotation settings, and a design asset that supports configurations; each document's
/// ParaMesh module version is its own.
const OPTIONS: Options = Options {
    annotations: AnnotationDefaults {
        drawing_standard: 0,
        annotation_size: 0.5,
        tolerance: 0.01,
        precision: 3,
        leading_zero: true,
        trailing_zero: false,
        general_note_size_option: 1,
        general_note_custom_size: 0.0,
    },
    design_configurations: true,
    para_mesh_version: None,
};

// A mesh re-save assigns fresh geometry and local material identifiers and
// measures rebuild time. Check these before comparing all remaining members.
#[derive(Default)]
struct MeshSave {
    materials: BTreeMap<String, String>,
    geometries: BTreeSet<String>,
}

impl MeshSave {
    fn normalize(&mut self, t: &str, a: &mut [Value], b: &[Value], c: &Creation) {
        use cw_f3d::meta::canonical_uuid;
        match t {
            "A8338A26-5436-433C-8BAC-C3CF024AD595" => {
                let Value::Narrow(uuid) = &a[4] else {
                    panic!("missing geometry UUID")
                };
                let uuid = canonical_uuid(&uuid.to_string()).unwrap();
                assert!(self.geometries.insert(uuid.clone()));
                let property = format!("fusion_uuid\x1a${uuid}");
                assert_eq!(
                    c.blobs
                        .iter()
                        .filter(|blob| blob
                            .data
                            .windows(property.len())
                            .any(|w| w == property.as_bytes()))
                        .count(),
                    1
                );
                a[4].clone_from(&b[4]);
            }
            "EA90DA22-556C-4C61-89BB-20C2681B7A9D" => {
                if let (Value::Object(x), Value::Object(y)) = (&mut a[18], &b[18]) {
                    for ((key, v), (_, w)) in x.members.iter_mut().zip(&y.members) {
                        if *key == "asset_reference" && v != w {
                            let (Value::Wide(old), Value::Wide(new)) = (&*v, w) else {
                                panic!("invalid material reference")
                            };
                            let old = canonical_uuid(&old.to_string()).unwrap();
                            let new = canonical_uuid(&new.to_string()).unwrap();
                            assert_eq!(
                                self.materials.entry(old).or_insert_with(|| new.clone()),
                                &new
                            );
                            assert_eq!(
                                self.materials.values().collect::<BTreeSet<_>>().len(),
                                self.materials.len()
                            );
                            v.clone_from(w);
                        }
                    }
                }
            }
            "E8BDB9D4-2E39-405C-B05E-E2206AD3F125" => {
                assert!(
                    matches!(a[1],Value::F64(n) if f64::from_bits(n).is_finite() && f64::from_bits(n)>=0.)
                );
                a[1].clone_from(&b[1]);
            }
            "6CCF41D5-40BE-48ED-A834-18F3EAED6C57" => {
                let stamp = a[5].clone();
                assert!(matches!(stamp, Value::U64(1..)));
                let owner = a[4].clone();
                if let Value::Seq(inputs) = &mut a[3] {
                    for input in inputs {
                        if let Value::Pair(k, v) = input
                            && **k == owner
                        {
                            assert_eq!(**v, stamp);
                            **v = b[5].clone();
                        }
                    }
                }
                a[5].clone_from(&b[5]);
            }
            _ => {}
        }
    }
}

/// The objects created after load are the reference re-save's, with the same ids, roots and
/// members, except the triggers' random blob part names; the reserved ids hold no object of ours
/// and the reference's next object id is the creation's.
fn check_created(
    c: &Creation,
    sdz: &Design<'_>,
    srev: u32,
    ids: &BTreeMap<u64, u64>,
    failures: &mut Vec<String>,
    original: &std::path::Path,
) {
    const TRIGGER: &str = "130A0711-4E92-4FCD-AADE-B9C82238BB27";
    let name = original.display();
    let mut mesh = MeshSave::default();
    let has_mesh = c.blobs.iter().any(|b| b.name.ends_with(".paramesh"));
    for o in &c.created {
        let Some(sr) = sdz.record_by_id(ids.get(&o.id).copied().unwrap_or(o.id)) else {
            failures.push(format!(
                "{name}: created object {} is not in the re-save",
                o.id
            ));
            continue;
        };
        if sr.root_name() != o.root_name.unwrap_or("").as_bytes() {
            failures.push(format!("{name}: object {} root name differs", o.id));
        }
        let st = sdz.decode_record(&sr, srev).unwrap();
        let mut sparts: Vec<_> = st.parts.iter().collect();
        sparts.extend(st.section.iter().flat_map(|(_, _, p)| p.iter()));
        let theirs: Vec<(String, &Vec<_>)> = sparts
            .iter()
            .map(|p| {
                (
                    String::from_utf8_lossy(sdz.types()[p.type_index as usize].id.as_bytes())
                        .into_owned(),
                    &p.values,
                )
            })
            .collect();
        let mut ours: Vec<(String, Vec<_>)> = o
            .record
            .parts
            .iter()
            .map(|p| {
                let v = p.values.iter().map(|v| renumbered(v, ids)).collect();
                (p.type_id.clone(), v)
            })
            .collect();
        if ours.iter().map(|p| &p.0).ne(theirs.iter().map(|p| &p.0)) {
            failures.push(format!("{name}: object {} has other type parts", o.id));
            continue;
        }
        for ((t, a), (_, b)) in ours.iter_mut().zip(&theirs) {
            if has_mesh {
                mesh.normalize(t, a, b, c);
            }
            if t == TRIGGER {
                continue;
            }
            if a != *b {
                failures.push(format!("{name}: object {} part {t}: {a:?} != {b:?}", o.id));
            }
        }
    }
    for r in &c.reservations {
        for id in r.first_id..r.first_id + r.count {
            if sdz.record_by_id(id).is_none() {
                failures.push(format!(
                    "{name}: reserved id {id} is not used by the re-save"
                ));
            }
        }
    }
    for u in &c.unsaved {
        if sdz.record_by_id(u.id).is_some() {
            failures.push(format!("{name}: unsaved object {} is in the re-save", u.id));
        }
    }
    if c.next_object_id != sdz.meta().next_object_id {
        failures.push(format!(
            "{name}: next object id {} against the re-save's {}",
            c.next_object_id,
            sdz.meta().next_object_id
        ));
    }
}

/// The tracking instance's type, and the position of its name: the root component's name, which
/// the session that saves sets (see [`SESSION`]).
const INSTANCE: (&str, usize) = ("D956D02C-2806-4E57-8B2E-EFA323A5C2B8", 3);

/// `parts` with the session-set name of a tracking instance cleared.
fn without_session_name(mut parts: Parts) -> Parts {
    for (t, v) in &mut parts {
        if t == INSTANCE.0 && v.len() > INSTANCE.1 {
            v[INSTANCE.1] = Value::Wide(String::new().into());
        }
    }
    parts
}

/// The managed entity type, whose part names an object's owner.
const MANAGED_ENTITY: &str = "CB844AB6-240D-4fc9-9C9F-3679DC896D6F";

/// The ids the reference gave the objects created for components, by ours: 2707 creates a
/// component's custom groups and collections in an order that varies between its runs (after the
/// root component's, every order of a design's four components was seen in four runs), so they
/// are matched by their type and owner.
fn component_objects(c: &Creation, sdz: &Design<'_>, srev: u32) -> BTreeMap<u64, u64> {
    // the owner reference, as text: values are not ordered
    let key = |parts: &[(String, &Vec<Value>)]| -> Option<(String, String)> {
        let owner = parts.iter().find(|(t, _)| t == MANAGED_ENTITY)?.1.first()?;
        Some((parts.first()?.0.clone(), format!("{owner:?}")))
    };
    let created: BTreeSet<u64> = c.created.iter().map(|o| o.id).collect();
    // objects of one type with one owner (the default named views, for example) are not
    // told apart by the key, and keep their ids
    let mut theirs: BTreeMap<(String, String), Option<u64>> = BTreeMap::new();
    for &id in &created {
        let Some((_, parts)) = parts_of(sdz, srev, id) else {
            continue;
        };
        let parts: Vec<_> = parts.iter().map(|(t, v)| (t.clone(), v)).collect();
        if let Some(k) = key(&parts) {
            theirs
                .entry(k)
                .and_modify(|e| *e = None)
                .or_insert(Some(id));
        }
    }
    c.created
        .iter()
        .filter_map(|o| {
            let parts: Vec<_> = o
                .record
                .parts
                .iter()
                .map(|p| (p.type_id.clone(), &p.values))
                .collect();
            let k = key(&parts)?;
            Some((o.id, (*theirs.get(&k)?)?))
        })
        .filter(|(a, b)| a != b)
        .collect()
}

/// `v` with each reference in it replaced by `f` of it.
fn with_references(v: &Value, f: &dyn Fn(&Reference) -> Reference) -> Value {
    let r = |v: &Value| with_references(v, f);
    match v {
        Value::Strong(x) => Value::Strong(f(x)),
        Value::Passive(x) => Value::Passive(f(x)),
        Value::Object(o) => {
            let mut o = o.clone();
            for (_, m) in &mut o.members {
                *m = r(m);
            }
            if let Some(b) = &o.base
                && let Value::Object(b) = r(&Value::Object((**b).clone()))
            {
                o.base = Some(Box::new(b));
            }
            Value::Object(o)
        }
        Value::Seq(items) => Value::Seq(items.iter().map(r).collect()),
        Value::Record(items) => Value::Record(items.iter().map(r).collect()),
        Value::List(n, items) => Value::List(*n, items.iter().map(r).collect()),
        Value::Array {
            capacity,
            grow,
            items,
        } => Value::Array {
            capacity: *capacity,
            grow: *grow,
            items: items.iter().map(r).collect(),
        },
        Value::Pairs(items) => Value::Pairs(items.iter().map(|(a, b)| (r(a), r(b))).collect()),
        Value::Pair(a, b) => Value::Pair(Box::new(r(a)), Box::new(r(b))),
        Value::Optional(x) => Value::Optional(x.as_ref().map(|x| Box::new(r(x)))),
        Value::Flagged(f, x) => Value::Flagged(*f, x.as_ref().map(|x| Box::new(r(x)))),
        Value::Entity(n, x) => Value::Entity(*n, Box::new(r(x))),
        other => other.clone(),
    }
}

/// `v` with each same-segment reference to an object of `ids` made one to the id it maps to.
fn renumbered(v: &Value, ids: &BTreeMap<u64, u64>) -> Value {
    with_references(v, &|x| match x {
        Reference::Object {
            id,
            type_id,
            place: Place::SameSegment,
        } if ids.contains_key(id) => Reference::Object {
            id: ids[id],
            type_id: type_id.clone(),
            place: Place::SameSegment,
        },
        other => other.clone(),
    })
}

/// `v` with each reference that the re-save's cross-reference table resolves written as an
/// older stream writes it, with the target segment and asset inline: the original stream's form.
fn inlined(v: &Value, sdz: &Design<'_>) -> Value {
    with_references(v, &|x| match x {
        Reference::Object {
            id,
            type_id,
            place:
                Place::Indexed {
                    key: IndexKey::Trailer(k),
                    external: None,
                },
        } => match sdz.meta().cross_references.iter().find(|c| c.key == *k) {
            Some(c) => Reference::Object {
                id: *id,
                type_id: type_id.clone(),
                place: Place::Indexed {
                    key: IndexKey::Inline {
                        segment: c.segment_id,
                        asset: c.asset_id.clone(),
                    },
                    external: None,
                },
            },
            None => x.clone(),
        },
        other => other.clone(),
    })
}

/// The change data's type, whose objects 2707 numbers in an order that varies between its runs.
const CHANGE_DATA: &str = "ABC8C0E3-50FB-4E8C-AFF3-116759A36073";

/// A record's type parts as (type id, values), its own type first.
type Parts = Vec<(String, Vec<Value>)>;
/// A record: its root name and its parts.
type Object = (Vec<u8>, Parts);
/// A segment's records by id.
type Objects = BTreeMap<u64, Object>;

/// A record's parts as (type id, values), its own type first.
fn parts_of(dz: &Design<'_>, rev: u32, id: u64) -> Option<Object> {
    let r = dz.record_by_id(id)?;
    let t = dz.decode_record(&r, rev).ok()?;
    let parts = t
        .parts
        .iter()
        .chain(t.section.iter().flat_map(|(_, _, p)| p.iter()))
        .map(|p| {
            (
                String::from_utf8_lossy(dz.types()[p.type_index as usize].id.as_bytes())
                    .into_owned(),
                p.values.clone(),
            )
        })
        .collect();
    Some((r.root_name().to_vec(), parts))
}

/// `v` with each same-segment reference to change data replaced by the data's identifier.
fn by_identifier(v: &Value, names: &BTreeMap<u64, String>) -> Value {
    match v {
        Value::Strong(Reference::Object {
            id,
            place: Place::SameSegment,
            ..
        }) if names.contains_key(id) => Value::Wide(names[id].clone().into()),
        Value::Seq(items) => Value::Seq(items.iter().map(|i| by_identifier(i, names)).collect()),
        Value::Object(o) => {
            let mut o = o.clone();
            for (_, m) in &mut o.members {
                *m = by_identifier(m, names);
            }
            Value::Object(o)
        }
        other => other.clone(),
    }
}

/// The identifier a change data object records.
fn identifier(parts: &[(String, Vec<Value>)]) -> String {
    parts
        .iter()
        .flat_map(|(_, v)| v)
        .find_map(|v| match v {
            Value::Wide(w) => Some(w.to_string()),
            _ => None,
        })
        .unwrap_or_default()
}

const COMPONENT_BASE: &str = "EAF14CD0-75FD-4770-9C01-ABF1A66C2BCA";
const CONTEXTS: &str = "7E84430B-74C7-4B67-92D0-4131A0B79109";

fn fresh_stamp(value: &Value, previous: &Value) -> String {
    let Value::Uuid(id) = value else {
        panic!("missing revision")
    };
    let id = cw_f3d::meta::canonical_uuid(&id.to_string()).unwrap();
    assert_eq!(id.as_bytes()[14], b'4');
    assert_ne!(value, previous);
    id
}

/// Check the independent stamps and the table's shared structure revision before
/// replacing only those generated values for comparison across sessions.
fn normalize_stamps(objects: &mut Objects, changed: &BTreeMap<String, Value>) {
    if changed.is_empty() {
        return;
    }
    let nil = Value::Uuid("00000000-0000-0000-0000-000000000000".into());
    let mut seen = BTreeSet::new();
    for (_, parts) in objects.values_mut() {
        let table = parts[0].0 == "8EF12734-4D22-4F6A-8A80-1462E6B40A13";
        let previous = if table {
            &nil
        } else if parts[0].0 == CHANGE_DATA {
            let Some(old) = changed.get(&identifier(parts)) else {
                continue;
            };
            old
        } else {
            continue;
        };
        let fields = &mut parts[0].1;
        let mut structure = None;
        let Value::Seq(entries) = fields.last_mut().unwrap() else {
            panic!("missing revisions")
        };
        for entry in entries {
            let Value::Pair(key, value) = entry else {
                panic!("missing change pair")
            };
            let Value::Narrow(key) = &**key else {
                panic!("missing change name")
            };
            if key == "Properties" || key == "StructureChange" {
                assert!(seen.insert(fresh_stamp(value, previous)));
                if key == "StructureChange" {
                    structure = Some((**value).clone());
                }
                **value = previous.clone();
            } else {
                assert_eq!(&**value, previous);
            }
        }
        if table {
            assert_eq!(fields[2], structure.unwrap());
            fields[2] = nil.clone();
        }
    }
    assert_eq!(seen.len(), 2 * (1 + changed.len()));
}

/// The assembly-tracking segment is the reference re-save's: the same objects under the same ids
/// and roots, the same change data under the same identifiers, nothing saved under the dropped
/// ids, and the same next object id.
fn check_tracking(
    t: &TrackingSegment,
    changed: &BTreeMap<String, Value>,
    ssa: &cw_f3d::document::SubAsset<'_, '_>,
    srev: u32,
    failures: &mut Vec<String>,
    original: &std::path::Path,
) {
    let name = original.display();
    let Some(sdz) = ssa.segment_folders().into_iter().find_map(|f| {
        ssa.design_in(f)
            .ok()
            .filter(|d| d.meta().header.segment_id == t.segment_id)
    }) else {
        failures.push(format!(
            "{name}: the re-save has no segment {}",
            t.segment_id
        ));
        return;
    };
    let mut ours: Objects = t
        .objects
        .iter()
        .map(|o| {
            (
                o.id,
                (
                    o.root_name.unwrap_or("").as_bytes().to_vec(),
                    o.record
                        .parts
                        .iter()
                        .map(|p| (p.type_id.clone(), p.values.clone()))
                        .collect(),
                ),
            )
        })
        .collect();
    let mut theirs: Objects = sdz
        .records()
        .filter_map(|r| parts_of(sdz, srev, r.id()).map(|p| (r.id(), p)))
        .collect();
    normalize_stamps(&mut ours, changed);
    normalize_stamps(&mut theirs, changed);
    let names = |m: &Objects| -> BTreeMap<u64, String> {
        m.iter()
            .filter(|(_, (_, p))| p.first().is_some_and(|(t, _)| t == CHANGE_DATA))
            .map(|(id, (_, p))| (*id, identifier(p)))
            .collect()
    };
    let (our_names, their_names) = (names(&ours), names(&theirs));
    let data = |m: &Objects, n: &BTreeMap<u64, String>| -> BTreeMap<String, Parts> {
        n.iter()
            .map(|(id, i)| (i.clone(), m[id].1.clone()))
            .collect()
    };
    if data(&ours, &our_names) != data(&theirs, &their_names) {
        failures.push(format!("{name}: the tracking change data differs"));
    }
    let ids = |n: &BTreeMap<u64, String>| n.keys().copied().collect::<BTreeSet<_>>();
    if ids(&our_names) != ids(&their_names) {
        failures.push(format!("{name}: the tracking change data has other ids"));
    }
    for (id, (root, parts)) in &ours {
        if our_names.contains_key(id) {
            continue;
        }
        let Some((sroot, sparts)) = theirs.get(id) else {
            failures.push(format!(
                "{name}: tracking object {id} is not in the re-save"
            ));
            continue;
        };
        if root != sroot {
            failures.push(format!("{name}: tracking object {id} root name differs"));
        }
        let a: Vec<_> = parts
            .iter()
            .map(|(t, v)| {
                (
                    t.clone(),
                    v.iter()
                        .map(|x| by_identifier(x, &our_names))
                        .collect::<Vec<_>>(),
                )
            })
            .collect();
        let b: Vec<_> = sparts
            .iter()
            .map(|(t, v)| {
                (
                    t.clone(),
                    v.iter()
                        .map(|x| by_identifier(x, &their_names))
                        .collect::<Vec<_>>(),
                )
            })
            .collect();
        let (a, b) = (without_session_name(a), without_session_name(b));
        if a != b {
            failures.push(format!("{name}: tracking object {id}: {a:?} != {b:?}"));
        }
    }
    for id in theirs.keys() {
        if !ours.contains_key(id) {
            failures.push(format!(
                "{name}: re-saved tracking object {id} is not created"
            ));
        }
    }
    for id in &t.dropped {
        if theirs.contains_key(id) {
            failures.push(format!(
                "{name}: dropped tracking id {id} is in the re-save"
            ));
        }
    }
    if t.next_object_id != sdz.meta().next_object_id {
        failures.push(format!(
            "{name}: tracking next object id {} against the re-save's {}",
            t.next_object_id,
            sdz.meta().next_object_id
        ));
    }
}

/// `v` without the references to the reserved ids: the objects the design crate builds in them
/// and adds to lists (the parameters of a thread, in their groups) are not this crate's to
/// compare.
fn without(v: &Value, reserved: &BTreeSet<u64>) -> Value {
    match v {
        Value::Seq(items) => Value::Seq(
            items
                .iter()
                .filter(|i| {
                    !matches!(i, Value::Strong(Reference::Object { id, place: Place::SameSegment, .. }) if reserved.contains(id))
                })
                .cloned()
                .collect(),
        ),
        other => other.clone(),
    }
}

fn pairs() -> Vec<(PathBuf, PathBuf)> {
    let (_, saved) = common::samples();
    let Some(originals) = std::env::var_os(ORIGINALS_VAR) else {
        panic!("{ORIGINALS_VAR} is not set: the migration test needs the original documents");
    };
    let originals = PathBuf::from(originals);
    let out: Vec<_> = saved
        .into_iter()
        .filter_map(|s| {
            let stem = s.file_stem()?.to_str()?.strip_suffix("_saved")?.to_owned();
            let o = originals.join(format!("{stem}.f3d"));
            o.exists().then_some((o, s))
        })
        .collect();
    assert!(
        !out.is_empty(),
        "no re-saved document has its original in {ORIGINALS_VAR}"
    );
    out
}

#[test]
fn migrated_records_match_the_reference_resave() {
    let pairs = pairs();
    // (type id, member position) -> (equal, different)
    let mut stats: BTreeMap<(String, usize), (usize, usize)> = BTreeMap::new();
    let mut failures = Vec::new();
    let mut parts = 0usize;
    for (original, saved) in &pairs {
        let (od, sd) = (fs::read(original).unwrap(), fs::read(saved).unwrap());
        let (o, s) = (
            F3dDocument::open(&od).unwrap(),
            F3dDocument::open(&sd).unwrap(),
        );
        let (osa, ssa) = (o.design_sub_asset().unwrap(), s.design_sub_asset().unwrap());
        let orev = osa.manifest().unwrap().format_constant;
        let srev = ssa.manifest().unwrap().format_constant;
        let (odz, sdz) = (osa.design().unwrap(), ssa.design().unwrap());
        let mut migrated = match migrate_design(odz, orev) {
            Ok(m) => m,
            Err(e) => {
                failures.push(format!("{}: {e}", original.display()));
                continue;
            }
        };
        let options = Options {
            para_mesh_version: o.manifest().unwrap().modules.get("ParaMesh"),
            ..OPTIONS
        };
        let before: BTreeMap<_, _> = migrated
            .iter()
            .filter_map(|(&id, m)| Some((id, m.part(COMPONENT_BASE)?.values[10].clone())))
            .collect();
        let creation = match create_after_load(odz, orev, &mut migrated, &options) {
            Ok(c) => c,
            Err(e) => {
                failures.push(format!("{}: {e}", original.display()));
                continue;
            }
        };
        for blob in creation
            .blobs
            .iter()
            .filter(|b| b.name.ends_with(".paramesh"))
        {
            let mesh = cw_f3d::paramesh::ParaMesh::parse(&blob.data).unwrap();
            assert!(
                ssa.blobs()
                    .iter()
                    .any(|part| part.kind == cw_f3d::BlobKind::ParaMesh
                        && ssa.para_mesh(part).unwrap() == mesh),
                "unmatched geometry in {}",
                original.display()
            );
        }
        let mut changed = BTreeMap::new();
        for c in creation
            .created
            .iter()
            .filter(|c| c.record.part(CONTEXTS).is_some())
        {
            let Value::Passive(Reference::Object { id, .. }) =
                &c.record.part(MANAGED_ENTITY).unwrap().values[0]
            else {
                panic!("missing contexts owner")
            };
            let key = cw_f3d::asset_migrate::assembly_tracking_identifier(
                odz.meta().header.segment_id,
                *id,
            );
            changed.insert(key, before[id].clone());
        }
        let ids = component_objects(&creation, sdz, srev);
        check_created(&creation, sdz, srev, &ids, &mut failures, original);
        let manifest = osa.manifest().unwrap();
        // the tracking segment is made only for a design that has none
        let tracked = manifest
            .segments
            .iter()
            .any(|s| s.segment_type == cw_f3d::manifest::ACT_SEGMENT);
        if !tracked {
            let tracking = match create_assembly_tracking(
                odz,
                orev,
                &mut migrated,
                manifest.counter2.unwrap_or(manifest.counter),
                &manifest.version_id.to_string(),
            ) {
                Ok(t) => t,
                Err(e) => {
                    failures.push(format!("{}: {e}", original.display()));
                    continue;
                }
            };
            check_tracking(&tracking, &changed, &ssa, srev, &mut failures, original);
        }
        let reserved: BTreeSet<u64> = creation
            .reservations
            .iter()
            .flat_map(|r| r.first_id..r.first_id + r.count)
            .collect();
        for r in odz.records() {
            let Some(sr) = sdz.record_by_id(r.id()) else {
                continue;
            };
            let ot = odz.decode_record(&r, orev).unwrap();
            let st = sdz.decode_record(&sr, srev).unwrap();
            let mut oparts: Vec<_> = ot.parts.iter().collect();
            oparts.extend(ot.section.iter().flat_map(|(_, _, p)| p.iter()));
            let mut sparts: Vec<_> = st.parts.iter().collect();
            sparts.extend(st.section.iter().flat_map(|(_, _, p)| p.iter()));
            // the parts stored at an older version, and the parts of the base types the
            // record's types gained since, which it stored none of
            let mut checks = Vec::new();
            for op in &oparts {
                let oe = &odz.types()[op.type_index as usize];
                let Some(sp) = sparts
                    .iter()
                    .find(|p| sdz.types()[p.type_index as usize].id.as_bytes() == oe.id.as_bytes())
                else {
                    continue;
                };
                if oe.version != sdz.types()[sp.type_index as usize].version {
                    checks.push((oe.id.as_bytes(), *sp));
                }
            }
            for sp in &sparts {
                let se = &sdz.types()[sp.type_index as usize];
                let stored = oparts
                    .iter()
                    .any(|p| odz.types()[p.type_index as usize].id.as_bytes() == se.id.as_bytes());
                if !stored {
                    checks.push((se.id.as_bytes(), *sp));
                }
            }
            for (id, sp) in checks {
                let id = String::from_utf8_lossy(id).into_owned();
                parts += 1;
                let Some(m) = migrated.get(&r.id()).and_then(|m| m.part(&id)) else {
                    failures.push(format!("{id}: no migrated part in object {}", r.id()));
                    continue;
                };
                assert!(schema(id.as_bytes()).is_some());
                for (i, (ours, theirs)) in m.values.iter().zip(&sp.values).enumerate() {
                    let e = stats.entry((id.clone(), i)).or_default();
                    let ours = renumbered(ours, &ids);
                    // an original stream older than the re-save writes cross-segment references
                    // inline
                    let theirs =
                        &if odz.meta().header.revision < cw_f3d::meta::CROSS_REFERENCE_REVISION {
                            inlined(theirs, sdz)
                        } else {
                            theirs.clone()
                        };
                    let unordered = ADDRESS_ORDERED.contains(&(id.as_str(), i));
                    if id == COMPONENT_BASE
                        && i == 10
                        && changed.contains_key(
                            &cw_f3d::asset_migrate::assembly_tracking_identifier(
                                odz.meta().header.segment_id,
                                r.id(),
                            ),
                        )
                    {
                        fresh_stamp(&ours, &before[&r.id()]);
                        fresh_stamp(theirs, &before[&r.id()]);
                        e.0 += 1;
                    } else if ours == *theirs
                        || ours == without(theirs, &reserved)
                        || (unordered && same_entries(&ours, theirs))
                    {
                        e.0 += 1;
                    } else {
                        e.1 += 1;
                    }
                }
            }
        }
    }
    let differing: BTreeSet<(String, usize)> = stats
        .iter()
        .filter(|(_, (_, bad))| *bad > 0)
        .map(|(k, _)| k.clone())
        .collect();
    let key = |(t, i): &(&str, usize)| ((*t).to_owned(), *i);
    let listed: BTreeSet<(String, usize)> = AFTER_LOAD
        .iter()
        .chain(SESSION)
        .chain(MODEL)
        .chain(UNINITIALISED)
        .map(key)
        .collect();
    // members the saving session sets, or leaves as its memory held, can match by chance in a
    // small set of documents; only the migrations still to be carried out must keep differing
    let owed: BTreeSet<(String, usize)> = AFTER_LOAD.iter().chain(MODEL).map(key).collect();
    for k in differing.difference(&listed) {
        let (ok, bad) = stats[k];
        failures.push(format!(
            "{} member {} differs in {bad} of {}",
            k.0,
            k.1,
            ok + bad
        ));
    }
    for k in owed
        .difference(&differing)
        .filter(|k| stats.contains_key(*k))
    {
        failures.push(format!(
            "{} member {} now matches: remove it from its list (AFTER_LOAD or MODEL)",
            k.0, k.1
        ));
    }
    for f in &failures {
        eprintln!("  {f}");
    }
    eprintln!("{} documents, {parts} migrated type parts", pairs.len());
    assert!(failures.is_empty(), "{} migration failures", failures.len());
}

/// Whether two lists hold the same entries, in any order.
fn same_entries(a: &Value, b: &Value) -> bool {
    let (Value::Seq(a), Value::Seq(b)) = (a, b) else {
        return false;
    };
    let mut a: Vec<String> = a.iter().map(|v| format!("{v:?}")).collect();
    let mut b: Vec<String> = b.iter().map(|v| format!("{v:?}")).collect();
    a.sort();
    b.sort();
    a == b
}
