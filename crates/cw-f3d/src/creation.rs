//! Objects 2707 creates in a design segment once it has loaded and migrated, before it is
//! saved again.
//!
//! The segment allocates every new object the next id: loading leaves the allocator one above the
//! stored next object id (streams from [`crate::meta::NEXT_ID_REVISION`]; below it, one above the
//! largest id), and each new object takes the allocator's value, which then goes up by one. The
//! creations run in this order:
//!
//! 1. The migrations of the loaded objects, in id order: a component stored before version 14
//!    gets its sketch custom groups, one stored before version 15 its construction-geometry
//!    custom groups, and a design component stored before its current version each of its
//!    collections that is missing. (A component stored before version 10, whose migration
//!    creates more, and collections other than the annotations are reported as unsupported.)
//! 2. The migrations that run once the whole asset has loaded: a thread feature stored before
//!    version 3 without its length and offset parameters gets them, each with its double
//!    parameter and update data (one that already holds them keeps them). They need the design
//!    model, so their ids are reserved ([`Reservation`]) for the design crate to fill.
//! 3. The segment's special serializers, each when the segment has no root of its name: the
//!    scene serializer, the component post office, and for a design asset of the default
//!    subtype the design configuration table and rule serializer triggers.
//! 4. The segment's set-up: the annotation settings and named lights of the document settings
//!    when missing, and the root component's arrangements container when missing. (Missing
//!    named views, render setting or visual analyses, which it would also create, are reported
//!    as unsupported.)
//! 5. The design configuration manager's table container and rules data. Their contents go to
//!    the triggers' blob parts, not to the bulk stream ([`Unsaved`]).

use std::collections::BTreeMap;

use crate::asset_migrate::{MigratedPart, MigratedRecord, MigratedRecords};
use crate::design::Design;
use crate::error::{F3dError, Result};
use crate::members::{Value, schema};
use crate::meta::NEXT_ID_REVISION;
use crate::migrate::{Field, fresh_part};
use crate::prefix::{Place, Reference};
use crate::registry::registered_type;

/// An object created in the segment.
#[derive(Clone, Debug, PartialEq)]
pub struct CreatedObject {
    /// Its object id.
    pub id: u64,
    /// The root name it is registered under, for a root object.
    pub root_name: Option<&'static str>,
    /// Its type parts, its own type first, then its ancestors'.
    pub record: MigratedRecord,
}

/// Why ids are reserved for the design crate.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Purpose {
    /// The offset and length parameters of a thread feature stored before version 3: for each,
    /// in this order, the parameter, the double parameter that owns it, and its update data;
    /// the offset's first, then the length's.
    ThreadParameters,
}

/// Ids reserved for objects the design crate builds.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Reservation {
    /// What the objects are.
    pub purpose: Purpose,
    /// The object whose migration creates them.
    pub owner_id: u64,
    /// The first reserved id.
    pub first_id: u64,
    /// How many consecutive ids are reserved.
    pub count: u64,
}

/// An object that takes an id but is kept outside the bulk stream.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Unsaved {
    /// Its object id.
    pub id: u64,
    /// Its type id.
    pub type_id: &'static str,
}

/// A blob part written for a created object.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct CreatedBlob {
    /// The sub-asset folder it goes in.
    pub folder: &'static str,
    /// Its file name.
    pub name: String,
    /// Its bytes.
    pub data: Vec<u8>,
}

/// What [`create_after_load`] did.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Creation {
    /// The objects created, in id order.
    pub created: Vec<CreatedObject>,
    /// The ids reserved for the design crate, in id order.
    pub reservations: Vec<Reservation>,
    /// The objects that took an id but are not written to the bulk stream.
    pub unsaved: Vec<Unsaved>,
    /// The blob parts written for created objects.
    pub blobs: Vec<CreatedBlob>,
    /// The allocator's value afterwards: the next object id.
    pub next_object_id: u64,
}

/// The annotation defaults a new document's annotation settings take: the application's
/// options.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AnnotationDefaults {
    /// The drawing standard.
    pub drawing_standard: u32,
    /// The annotation size.
    pub annotation_size: f64,
    /// The tolerance.
    pub tolerance: f64,
    /// The precision.
    pub precision: i32,
    /// Whether leading zeros are shown.
    pub leading_zero: bool,
    /// Whether trailing zeros are shown.
    pub trailing_zero: bool,
    /// The general note size option; 3 is a custom size.
    pub general_note_size_option: u32,
    /// The custom general note size, used with option 3.
    pub general_note_custom_size: f64,
}

/// What the creation needs to know of the application and the asset.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Options {
    /// The annotation defaults.
    pub annotations: AnnotationDefaults,
    /// Whether the asset is a design asset of the default subtype whose adapter supports design
    /// configurations: then the configuration triggers and manager are created.
    pub design_configurations: bool,
}

const ENTITY_ROOT: &str = "98542EB9-A4F2-4137-A808-DBB5B3CD6159";
const MANAGED_ENTITY: &str = "CB844AB6-240D-4fc9-9C9F-3679DC896D6F";
const BLOB_TRIGGER: &str = "130A0711-4E92-4FCD-AADE-B9C82238BB27";

const COMPONENT: &str = "42054630-20A0-40E1-B969-CFE9E742F5C9";
const DESIGN_COMPONENT: &str = "E03784ED-5E19-4E14-B9F2-3B07017018CD";
const SKETCHES: &str = "5275CBA4-3D7D-40DC-A651-1DFF3FC8AFBF";
const WORK_GEOMETRIES: &str = "A8635B5F-1E2C-45FD-8BA9-0173B0FEB75E";
const SKETCH_CUSTOM_GROUPS: &str = "0C5DAB90-715E-49EA-A56E-E30F2328F43E";
const WORK_GEOMETRY_CUSTOM_GROUPS: &str = "47C245A2-2DBE-4B1F-9C56-762F373BB0C8";
const THREAD: &str = "584D9526-EF22-4F6F-9FE1-5FCF1F3CE575";
const THREAD_LENGTH: Field = Field::Slot(13);
const THREAD_OFFSET: Field = Field::Slot(14);
const SETTINGS: &str = "23FD63FB-4EBE-4c85-A42B-5D9809AA3499";
const PMI_SETTINGS: &str = "D572415C-6C2C-460B-8C84-265C52D89EDF";
const NAMED_LIGHTS: &str = "CC039B2C-C546-4F97-B1EA-2EFF4470D3E6";
const ARRANGEMENTS: &str = "60F93DE2-6329-4598-A6AF-096AC63E627C";
const OGS_SERIALIZER: &str = "AE9F7FB5-2798-4BE4-8905-F8FB42A07193";
const POST_OFFICE: &str = "8A348869-9B0E-442C-A795-8F446256F157";
const TABLE_TRIGGER: &str = "49B2AA69-7655-4C36-A14E-9582CCF1283C";
const RULE_TRIGGER: &str = "3185B924-6C84-4804-BE77-9105B09209DA";
const TABLE_CONTAINER: &str = "41499235-0535-489a-a07a-3b5859cf7d0e";
const RULES_DATA: &str = "8BDA44B4-9199-4F35-BC15-8E147C50095D";

/// The component's members: its sketch and construction-geometry custom groups, its sketches
/// and its construction geometries.
const COMPONENT_SKETCH_GROUPS: Field = Field::Slot(25);
const COMPONENT_WORK_GEOMETRY_GROUPS: Field = Field::Slot(26);
const COMPONENT_SKETCHES: Field = Field::Slot(10);
const COMPONENT_WORK_GEOMETRIES: Field = Field::Slot(16);
/// The sketches' and construction geometries' link to their custom groups.
const SKETCHES_CUSTOM_GROUPS: Field = Field::Slot(4);
const WORK_GEOMETRIES_CUSTOM_GROUPS: Field = Field::Slot(6);
/// A managed entity's parent.
const PARENT: Field = Field::Slot(0);
/// The document settings' named views and render setting, created when missing with contents
/// this crate does not build.
const SETTINGS_NAMED_VIEWS: Field = Field::Slot(25);
const SETTINGS_RENDER: Field = Field::Slot(34);
/// The root name of the visual analyses, created when missing.
const VISUAL_ANALYSES: &str = "VisualAnalyses";
/// The document settings' annotation settings and named lights.
const SETTINGS_PMI: Field = Field::Slot(43);
const SETTINGS_LIGHTS: Field = Field::Slot(45);
/// The design component's client containers.
const CLIENT_CONTAINERS: Field = Field::Slot(20);
/// The client-container name of the arrangements.
const ARRANGEMENTS_CONTAINER: &str = "arrangementsContainer";
/// A blob trigger's part name.
const PART_NAME: Field = Field::Slot(0);

/// The collections a design component's migration creates when missing, in the order it
/// checks them: the member, and the type created with the component as its parent.
const DESIGN_COMPONENT_COLLECTIONS: &[(Field, &str)] = &[
    // canvases
    (Field::Slot(6), "8EF00D65-F18D-4179-A644-FE0CA39943D6"),
    // decal patches
    (Field::Slot(4), "878C70A7-15B8-4B0B-B1B7-C2A7A23CC45C"),
    // annotations
    (Field::Slot(25), "AD3F9695-7FDF-4708-AE05-B21309CDE969"),
    // subdivision surface nodes
    (Field::Slot(5), "BF7A6B8B-6E56-4C84-8882-1E8A1C1FE487"),
    // mesh bodies
    (Field::Slot(8), "3978701C-58EC-401A-8D24-A6FF4103DC24"),
    // group features
    (Field::Slot(13), "FA21074E-32D2-4DC9-9E77-8F53D7E7D96B"),
    // canvas groups
    (Field::Slot(15), "91461D14-4F77-44B2-9E79-8B052566D9CE"),
    // deformers
    (Field::Slot(14), "1E650EA7-07C5-4111-B639-7DEE3A659799"),
    // assembly contexts
    (Field::Slot(21), "7E84430B-74C7-4B67-92D0-4131A0B79109"),
];

/// Run the creations on the migrated records of `design`, which the creations update.
///
/// # Errors
///
/// [`F3dError::Invalid`] when a type the creation needs has no layout, a migrated record lacks a
/// member it updates, or a creation this crate cannot carry out is needed.
pub fn create_after_load(
    design: &Design<'_>,
    records: &mut MigratedRecords,
    options: &Options,
) -> Result<Creation> {
    let meta = design.meta();
    let mut next = if meta.header.revision >= NEXT_ID_REVISION {
        meta.next_object_id + 1
    } else {
        meta.next_object_id
    };
    let mut roots: BTreeMap<Vec<u8>, u64> = BTreeMap::new();
    for r in design.records() {
        if !r.root_name().is_empty() {
            roots.insert(r.root_name().to_vec(), r.id());
        }
    }
    let mut out = Creation::default();
    let mut take = || {
        let id = next;
        next += 1;
        id
    };

    // 1. the migrations of the loaded objects, in id order
    let ids: Vec<u64> = records.keys().copied().collect();
    for id in ids {
        let Some(r) = records.get(&id) else { continue };
        if let Some(c) = r.part(COMPONENT).filter(|p| p.from < 15) {
            if c.from < 10 {
                return Err(unsupported(format!(
                    "component {id} stored at version {}",
                    c.from
                )));
            }
            let sketches = c.from < 14;
            let sketches_of = target(c.get(COMPONENT_SKETCHES));
            let geometries_of = target(c.get(COMPONENT_WORK_GEOMETRIES));
            if sketches {
                let g = take();
                out.created.push(managed(g, SKETCH_CUSTOM_GROUPS, id)?);
                set(
                    records,
                    id,
                    COMPONENT,
                    COMPONENT_SKETCH_GROUPS,
                    strong_to(g),
                )?;
                if let Some(s) = sketches_of {
                    set(records, s, SKETCHES, SKETCHES_CUSTOM_GROUPS, passive_to(g))?;
                }
            }
            let g = take();
            out.created
                .push(managed(g, WORK_GEOMETRY_CUSTOM_GROUPS, id)?);
            set(
                records,
                id,
                COMPONENT,
                COMPONENT_WORK_GEOMETRY_GROUPS,
                strong_to(g),
            )?;
            if let Some(w) = geometries_of {
                set(
                    records,
                    w,
                    WORK_GEOMETRIES,
                    WORK_GEOMETRIES_CUSTOM_GROUPS,
                    passive_to(g),
                )?;
            }
        }
        let migrating = records[&id].part(DESIGN_COMPONENT).is_some_and(|p| {
            registered_type(DESIGN_COMPONENT.as_bytes()).is_some_and(|t| p.from < t.version)
        });
        if migrating {
            for &(field, type_id) in DESIGN_COMPONENT_COLLECTIONS {
                let missing = records[&id]
                    .part(DESIGN_COMPONENT)
                    .and_then(|p| p.get(field))
                    .is_some_and(|v| matches!(v, Value::Strong(Reference::Null)));
                if !missing {
                    continue;
                }
                if type_id != "AD3F9695-7FDF-4708-AE05-B21309CDE969" {
                    return Err(unsupported(format!(
                        "design component {id} without its collection of type {type_id}"
                    )));
                }
                let o = take();
                out.created.push(managed(o, type_id, id)?);
                set(records, id, DESIGN_COMPONENT, field, strong_to(o))?;
            }
        }
    }

    // 2. the migrations run once the asset has loaded
    let ids: Vec<u64> = records.keys().copied().collect();
    for id in ids {
        if records[&id].part(THREAD).is_some_and(|p| p.from < 3) {
            // a thread that already holds its parameters keeps them
            let missing = [THREAD_OFFSET, THREAD_LENGTH].map(|f| is_null(records, id, THREAD, f));
            match missing {
                [false, false] => continue,
                [true, true] => {}
                _ => {
                    return Err(unsupported(format!(
                        "thread {id} stored at an older version with one of its two parameters"
                    )));
                }
            }
            let first = take();
            for _ in 1..6 {
                take();
            }
            out.reservations.push(Reservation {
                purpose: Purpose::ThreadParameters,
                owner_id: id,
                first_id: first,
                count: 6,
            });
        }
    }

    // 3. the special serializers
    let mut root =
        |name: &'static str, type_id: &'static str, out: &mut Creation| -> Result<Option<u64>> {
            if roots.contains_key(name.as_bytes()) {
                return Ok(None);
            }
            let id = take();
            roots.insert(name.as_bytes().to_vec(), id);
            out.created.push(CreatedObject {
                id,
                root_name: Some(name),
                record: fresh_record(type_id)?,
            });
            Ok(Some(id))
        };
    root("OGSSerializer", OGS_SERIALIZER, &mut out)?;
    root("ComponentPostOffice", POST_OFFICE, &mut out)?;
    if options.design_configurations {
        for (name, type_id, file, ext) in [
            (
                "DesignConfigurationTableSerializerTrigger",
                TABLE_TRIGGER,
                "DesignConfigurationTable",
                "dsgcfg",
            ),
            (
                "DesignConfigurationRuleSerializerTrigger",
                RULE_TRIGGER,
                "DesignConfigurationRule",
                "dsgcfgrule",
            ),
        ] {
            if root(name, type_id, &mut out)?.is_some() {
                let part = format!("{file}.{}.{ext}", crate::migrators::random_uuid());
                let o = out.created.last_mut().expect("just created");
                set_part(
                    &mut o.record,
                    BLOB_TRIGGER,
                    PART_NAME,
                    Value::Wide(part.clone().into()),
                )?;
                out.blobs.push(CreatedBlob {
                    folder: "DesignConfigurationTable.BlobParts",
                    name: part,
                    data: b"{}".to_vec(),
                });
            }
        }
    }
    drop(root);

    // 4. the set-up
    let settings = records
        .iter()
        .find(|(_, r)| r.part(SETTINGS).is_some())
        .map(|(id, _)| *id);
    if let Some(s) = settings {
        for (field, what) in [
            (SETTINGS_NAMED_VIEWS, "named views"),
            (SETTINGS_RENDER, "render setting"),
        ] {
            if is_null(records, s, SETTINGS, field) {
                return Err(unsupported(format!(
                    "document settings {s} without its {what}"
                )));
            }
        }
        if is_null(records, s, SETTINGS, SETTINGS_PMI) {
            let id = take();
            out.created.push(CreatedObject {
                id,
                root_name: None,
                record: annotation_settings(&options.annotations)?,
            });
            set(records, s, SETTINGS, SETTINGS_PMI, strong_to(id))?;
        }
        if !roots.contains_key(VISUAL_ANALYSES.as_bytes()) {
            return Err(unsupported(
                "a segment without its visual analyses".to_owned(),
            ));
        }
        if is_null(records, s, SETTINGS, SETTINGS_LIGHTS) {
            let id = take();
            out.created.push(CreatedObject {
                id,
                root_name: None,
                record: fresh_record(NAMED_LIGHTS)?,
            });
            set(records, s, SETTINGS, SETTINGS_LIGHTS, strong_to(id))?;
        }
    }
    let root_component = records
        .iter()
        .find(|(_, r)| r.part(DESIGN_COMPONENT).is_some())
        .map(|(id, _)| *id);
    if let Some(c) = root_component {
        let entries = match records[&c]
            .part(DESIGN_COMPONENT)
            .and_then(|p| p.get(CLIENT_CONTAINERS))
        {
            Some(Value::Seq(e)) => e.clone(),
            _ => Vec::new(),
        };
        let has = entries.iter().any(
            |e| matches!(e, Value::Pair(k, _) if **k == Value::Wide(ARRANGEMENTS_CONTAINER.into())),
        );
        if !has {
            let id = take();
            out.created.push(managed(id, ARRANGEMENTS, c)?);
            // the containers are a map: its entries are kept in ascending key order
            let key: crate::codec::WideString = ARRANGEMENTS_CONTAINER.into();
            let at = entries
                .iter()
                .position(|e| matches!(e, Value::Pair(k, _) if matches!(&**k, Value::Wide(w) if w.units() > key.units())))
                .unwrap_or(entries.len());
            let mut entries = entries;
            entries.insert(
                at,
                Value::Pair(Box::new(Value::Wide(key)), Box::new(strong_to(id))),
            );
            set(
                records,
                c,
                DESIGN_COMPONENT,
                CLIENT_CONTAINERS,
                Value::Seq(entries),
            )?;
        }
    }

    // 5. the design configuration manager
    if options.design_configurations {
        for type_id in [TABLE_CONTAINER, RULES_DATA] {
            out.unsaved.push(Unsaved {
                id: take(),
                type_id,
            });
        }
    }
    out.next_object_id = next;
    Ok(out)
}

fn unsupported(what: String) -> F3dError {
    F3dError::invalid(
        "creation",
        None,
        format!("{what}: the objects its migration creates are not supported"),
    )
}

/// A new object of type `type_id`: each type of its chain with its constructor members.
///
/// # Errors
///
/// [`F3dError::Invalid`] for a type that is not registered or has no layout.
pub fn fresh_record(type_id: &str) -> Result<MigratedRecord> {
    let mut parts = Vec::new();
    let mut t = type_id;
    loop {
        let reg = registered_type(t.as_bytes()).ok_or_else(|| {
            F3dError::invalid("creation", None, format!("type {t} is not registered"))
        })?;
        let (version, values) = fresh_part(reg.id)?;
        parts.push(MigratedPart {
            type_id: reg.id.to_owned(),
            from: version,
            version,
            values,
        });
        if reg.parent.is_empty() || reg.id == ENTITY_ROOT {
            break;
        }
        t = reg.parent;
    }
    Ok(MigratedRecord { parts })
}

/// A new managed object of type `type_id` whose parent is object `parent`.
fn managed(id: u64, type_id: &str, parent: u64) -> Result<CreatedObject> {
    let mut record = fresh_record(type_id)?;
    set_part(&mut record, MANAGED_ENTITY, PARENT, passive_to(parent))?;
    Ok(CreatedObject {
        id,
        root_name: None,
        record,
    })
}

const ANNOTATION_SIZE: Field = Field::Slot(0);
const DRAWING_STANDARD: Field = Field::Slot(1);
const TOLERANCE: Field = Field::Slot(5);
const LEADING_ZERO: Field = Field::Slot(6);
const PRECISION: Field = Field::Slot(7);
const TRAILING_ZERO: Field = Field::Slot(8);
const NOTE_CUSTOM_SIZE: Field = Field::Slot(9);
const NOTE_SIZE_OPTION: Field = Field::Slot(10);

/// New annotation settings: the constructor's, then the drawing standard and the application's
/// defaults. The custom general note size is only taken with the custom size option, and its
/// setter ignores zero.
fn annotation_settings(d: &AnnotationDefaults) -> Result<MigratedRecord> {
    let mut r = fresh_record(PMI_SETTINGS)?;
    let p = PMI_SETTINGS;
    set_part(&mut r, p, DRAWING_STANDARD, Value::U32(d.drawing_standard))?;
    set_part(
        &mut r,
        p,
        ANNOTATION_SIZE,
        Value::F64(d.annotation_size.to_bits()),
    )?;
    set_part(&mut r, p, TOLERANCE, Value::F64(d.tolerance.to_bits()))?;
    set_part(&mut r, p, PRECISION, Value::I32(d.precision))?;
    set_part(
        &mut r,
        p,
        LEADING_ZERO,
        Value::Bool(u8::from(d.leading_zero)),
    )?;
    set_part(
        &mut r,
        p,
        TRAILING_ZERO,
        Value::Bool(u8::from(d.trailing_zero)),
    )?;
    set_part(
        &mut r,
        p,
        NOTE_SIZE_OPTION,
        Value::U32(d.general_note_size_option),
    )?;
    if d.general_note_size_option == 3 && d.general_note_custom_size != 0.0 {
        set_part(
            &mut r,
            p,
            NOTE_CUSTOM_SIZE,
            Value::F64(d.general_note_custom_size.to_bits()),
        )?;
    }
    Ok(r)
}

fn position(type_id: &str, version: u32, f: Field) -> Option<usize> {
    crate::migrators::position(schema(type_id.as_bytes())?.layout(version)?, f)
}

fn set_part(r: &mut MigratedRecord, type_id: &str, f: Field, v: Value) -> Result<()> {
    let p = r
        .parts
        .iter_mut()
        .find(|p| p.type_id == type_id)
        .ok_or_else(|| F3dError::invalid("creation", None, format!("no part {type_id}")))?;
    let k = position(type_id, p.version, f).ok_or_else(|| {
        F3dError::invalid("creation", None, format!("{type_id}: no member {f:?}"))
    })?;
    p.values[k] = v;
    Ok(())
}

fn set(records: &mut MigratedRecords, id: u64, type_id: &str, f: Field, v: Value) -> Result<()> {
    let r = records
        .get_mut(&id)
        .ok_or_else(|| F3dError::invalid("creation", None, format!("no object {id}")))?;
    set_part(r, type_id, f, v)
}

fn is_null(records: &MigratedRecords, id: u64, type_id: &str, f: Field) -> bool {
    records[&id]
        .part(type_id)
        .and_then(|p| p.get(f))
        .is_some_and(|v| matches!(v, Value::Strong(Reference::Null)))
}

fn target(v: Option<&Value>) -> Option<u64> {
    match v {
        Some(Value::Strong(Reference::Object {
            id,
            place: Place::SameSegment,
            ..
        })) => Some(*id),
        _ => None,
    }
}

fn strong_to(id: u64) -> Value {
    Value::Strong(Reference::Object {
        id,
        type_id: None,
        place: Place::SameSegment,
    })
}

fn passive_to(id: u64) -> Value {
    Value::Passive(Reference::Object {
        id,
        type_id: None,
        place: Place::SameSegment,
    })
}
