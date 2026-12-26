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
//!    collections that is missing. A component stored before version 8 first gets the object
//!    of the member version 8 added, and one stored before version 9 that of the member
//!    version 9 added, with the object it owns.
//! 2. The segment's migrators, once its objects have: in a segment whose sheet metal rules are
//!    stored before version 8, which held their K-factor, each rule gets a linear unfold method
//!    with that K-factor, listed by the segment's sheet metal data root (which is created after
//!    the first method when missing).
//! 3. The migrations that run once the whole asset has loaded: a thread feature stored before
//!    version 3 gets those of its offset and length parameters it lacks, each with its double
//!    parameter and update data (one that already holds both keeps them). They need the design
//!    model, so their ids are reserved ([`Reservation`]) for the design crate to fill.
//! 4. The segment's special serializers, each when the segment has no root of its name: the
//!    scene serializer, the component post office, and for a design asset of the default
//!    subtype the design configuration table and rule serializer triggers.
//! 5. The segment's set-up, each when missing: the document settings' named views (the four
//!    default views, each with its camera), render setting (with the four objects it owns),
//!    annotation settings, then the visual analyses root, the document settings' named lights,
//!    and the root component's arrangements container.
//! 6. The design configuration manager's table container, the replacement references the table
//!    container creates once it is created, and the rules data. Their contents go to the
//!    triggers' blob parts, not to the bulk stream ([`Unsaved`]).
//! 7. The document migrators the document's module versions call for: in a document whose
//!    ParaMesh module version is below [`PARA_MESH_MIGRATOR_VERSION`] (or missing), the
//!    migrator of the legacy mesh bodies takes one id, without an object, unless the segment's
//!    highest-id object is a document transactor entity ([`Creation::skipped`]). (A segment
//!    with legacy mesh bodies, which it converts, is reported as unsupported.)
//! 8. The default context of each assembly contexts collection made in step 1, which the
//!    collection lists.

use std::collections::BTreeMap;

use crate::asset_migrate::{MigratedPart, MigratedRecord, MigratedRecords};
use crate::design::Design;
use crate::error::{F3dError, Result};
use crate::members::{Object, Value, schema};
use crate::meta::NEXT_ID_REVISION;
use crate::migrate::{Field, fresh_part};
use crate::prefix::{Place, Reference};
use crate::registry::registered_type;
use crate::setup_defaults as sd;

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
    /// The offset parameter alone, of a thread feature stored before version 3 that holds its
    /// length parameter: the parameter, its double parameter and its update data.
    ThreadOffset,
    /// The length parameter alone, of a thread feature stored before version 3 that holds its
    /// offset parameter, as [`Purpose::ThreadOffset`].
    ThreadLength,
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
    /// The ids taken without an object, in id order.
    pub skipped: Vec<u64>,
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

/// What the creation needs to know of the application, the document and the asset.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Options {
    /// The annotation defaults.
    pub annotations: AnnotationDefaults,
    /// Whether the asset is a design asset of the default subtype whose adapter supports design
    /// configurations: then the configuration triggers and manager are created.
    pub design_configurations: bool,
    /// The ParaMesh module's data version in the document manifest's module versions
    /// ([`crate::manifest::Manifest::modules`]), `None` when it records none.
    pub para_mesh_version: Option<u32>,
}

/// The ParaMesh module version from which documents no longer need the migrator of the legacy
/// mesh bodies: it runs in documents whose ParaMesh module version is lower.
pub const PARA_MESH_MIGRATOR_VERSION: u32 = 7;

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
const REPLACEMENT_REFS: &str = "8F4825E8-10CD-4BC6-9377-AB3602BA2A3E";
const DOC_TRANSACTOR: &str = "60927A6B-07AB-4179-8E13-EB27A0F2D138";
pub(crate) const LEGACY_MESH_BODY: &str = "A8D4060F-FDFA-4149-B877-5D651339221E";
const RULES_DATA: &str = "8BDA44B4-9199-4F35-BC15-8E147C50095D";

/// A sheet metal rule, a value type: stored before [`RULE_UNFOLD_METHOD_VERSION`] it holds its
/// K-factor, from that version the unfold method it uses.
const SHEET_METAL_RULE: &str = "7F771E57-6399-481E-BF51-D27B05D12788";
const RULE_UNFOLD_METHOD_VERSION: u32 = 8;
const RULE_K_FACTOR: Field = Field::Slot(12);
const RULE_UNFOLD_METHOD: Field = Field::Slot(26);
/// A linear unfold method: its K-factor, and in its unfold method part its name.
const LINEAR_UNFOLD_METHOD: &str = "B4439D38-AFFE-464E-A4CB-CD6620BEBB78";
const LINEAR_K_FACTOR: Field = Field::Slot(0);
const UNFOLD_METHOD: &str = "F2BB02FC-681F-48F3-88F5-8AEDC6E9807B";
const UNFOLD_METHOD_NAME: Field = Field::Slot(6);
/// The sheet metal data root, a root object: its unfold methods.
const SHEET_METAL_DATA_ROOT: &str = "4B904883-0C56-4CB6-B7E1-5F1551D3D154";
const SHEET_METAL_DATA_ROOT_NAME: &str = "SheetMetalDataRoot";
const DATA_ROOT_UNFOLD_METHODS: Field = Field::Slot(1);

/// The component's members: its sketch and construction-geometry custom groups, its sketches
/// and its construction geometries.
/// The assembly contexts collection of a design component, its default context, and the
/// list base type that holds the collection's items.
const ASSEMBLY_CONTEXTS: &str = "7E84430B-74C7-4B67-92D0-4131A0B79109";
const ASSEMBLY_CONTEXT: &str = "074F9459-89C2-4B7D-8AB4-DCE67AE944FE";
/// The member that marks the collection's default context.
const ASSEMBLY_CONTEXT_DEFAULT: Field = Field::Slot(8);
const MANAGED_LIST: &str = "834C9DEF-4C39-4587-A08D-A5BD1267B7B4";
const MANAGED_LIST_ITEMS: Field = Field::Slot(0);
/// The object a component stored before version 8 gets in the member that version added.
const COMPONENT_V8_MEMBER: &str = "30DCFC57-8E13-405B-9295-5CF74AC1FB39";
const COMPONENT_V8_SLOT: Field = Field::Slot(22);
/// The object a component stored before version 9 gets in the member that version added, and
/// the object that one owns in its slot 3.
const COMPONENT_V9_MEMBER: &str = "B0556F58-EE09-46A7-B18F-E296F48E5B13";
const COMPONENT_V9_SLOT: Field = Field::Slot(23);
const COMPONENT_V9_CHILD: &str = "E276745D-D84E-40D5-88BC-8C94DD4ACCDF";
const COMPONENT_V9_CHILD_SLOT: Field = Field::Slot(3);
const COMPONENT_SKETCH_GROUPS: Field = Field::Slot(25);
const COMPONENT_WORK_GEOMETRY_GROUPS: Field = Field::Slot(26);
const COMPONENT_SKETCHES: Field = Field::Slot(10);
const COMPONENT_WORK_GEOMETRIES: Field = Field::Slot(16);
/// The sketches' and construction geometries' link to their custom groups.
const SKETCHES_CUSTOM_GROUPS: Field = Field::Slot(4);
const WORK_GEOMETRIES_CUSTOM_GROUPS: Field = Field::Slot(6);
/// A managed entity's parent.
const PARENT: Field = Field::Slot(0);
/// The document settings' named views and render setting, created when missing.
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
    (Field::Slot(21), ASSEMBLY_CONTEXTS),
];

/// Run the creations on the migrated records of `design`, in a sub-asset whose manifest records
/// `manifest_revision`, which the creations update.
///
/// # Errors
///
/// [`F3dError::Invalid`] when a type the creation needs has no layout, a migrated record lacks a
/// member it updates, or a creation this crate cannot carry out is needed; as
/// [`Design::decode_record`] for the stored records the segment's migrators read.
pub fn create_after_load(
    design: &Design<'_>,
    manifest_revision: u32,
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
            let from = c.from;
            let sketches = from < 14;
            let sketches_of = target(c.get(COMPONENT_SKETCHES));
            let geometries_of = target(c.get(COMPONENT_WORK_GEOMETRIES));
            // the members version 8 and version 9 added, each a new object the component
            // owns, made before the custom groups
            if from < 8 {
                let o = take();
                out.created.push(managed(o, COMPONENT_V8_MEMBER, id)?);
                set(records, id, COMPONENT, COMPONENT_V8_SLOT, strong_to(o))?;
            }
            if from < 9 {
                let o = take();
                let child = take();
                let mut owner = managed(o, COMPONENT_V9_MEMBER, id)?;
                set_part(
                    &mut owner.record,
                    COMPONENT_V9_MEMBER,
                    COMPONENT_V9_CHILD_SLOT,
                    strong_to(child),
                )?;
                out.created.push(owner);
                out.created.push(CreatedObject {
                    id: child,
                    root_name: None,
                    record: fresh_record(COMPONENT_V9_CHILD)?,
                });
                set(records, id, COMPONENT, COMPONENT_V9_SLOT, strong_to(o))?;
            }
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
                let o = take();
                // a collection that is a managed entity is parented to the component; the
                // others are plain objects
                let created = if derives_from(type_id, MANAGED_ENTITY) {
                    managed(o, type_id, id)?
                } else {
                    CreatedObject {
                        id: o,
                        root_name: None,
                        record: fresh_record(type_id)?,
                    }
                };
                out.created.push(created);
                set(records, id, DESIGN_COMPONENT, field, strong_to(o))?;
                if type_id == ASSEMBLY_CONTEXTS {
                    // Creating the default context changes the component revision.
                    use crate::assembly_tracking::{BASE_REVISION, COMPONENT_BASE};
                    set(
                        records,
                        id,
                        COMPONENT_BASE,
                        BASE_REVISION,
                        Value::Uuid(crate::migrators::random_uuid().into()),
                    )?;
                }
            }
        }
    }

    // 2. the segment migrators
    unfold_methods(
        design,
        manifest_revision,
        records,
        &mut roots,
        &mut take,
        &mut out,
    )?;

    // 3. the migrations run once the asset has loaded
    let ids: Vec<u64> = records.keys().copied().collect();
    for id in ids {
        if records[&id].part(THREAD).is_some_and(|p| p.from < 3) {
            // a thread that already holds its parameters keeps them
            let missing = [THREAD_OFFSET, THREAD_LENGTH].map(|f| is_null(records, id, THREAD, f));
            let (purpose, count) = match missing {
                [false, false] => continue,
                [true, true] => (Purpose::ThreadParameters, 6),
                [true, false] => (Purpose::ThreadOffset, 3),
                [false, true] => (Purpose::ThreadLength, 3),
            };
            let first = take();
            for _ in 1..count {
                take();
            }
            out.reservations.push(Reservation {
                purpose,
                owner_id: id,
                first_id: first,
                count,
            });
        }
    }

    // 4. the special serializers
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

    // 5. the set-up
    let settings = records
        .iter()
        .find(|(_, r)| r.part(SETTINGS).is_some())
        .map(|(id, _)| *id);
    if let Some(s) = settings {
        if is_null(records, s, SETTINGS, SETTINGS_NAMED_VIEWS) {
            // the collection, then each default view's camera and view
            let list = take();
            let mut collection = fresh_record(sd::NAMED_VIEWS)?;
            let mut made = Vec::new();
            let mut items = Vec::new();
            for (name, eye, up) in sd::DEFAULT_VIEWS {
                let camera = take();
                let view = take();
                made.push(CreatedObject {
                    id: camera,
                    root_name: None,
                    record: with_values(
                        fresh_record(sd::CAMERA)?,
                        sd::CAMERA,
                        sd::camera(eye, up),
                    )?,
                });
                let mut v = managed(view, sd::NAMED_VIEW, list)?;
                v.record = with_values(v.record, sd::NAMED_VIEW, sd::named_view(name, camera))?;
                made.push(v);
                items.push(strong_to(view));
            }
            set_part(
                &mut collection,
                MANAGED_LIST,
                MANAGED_LIST_ITEMS,
                Value::Seq(items),
            )?;
            out.created.push(CreatedObject {
                id: list,
                root_name: None,
                record: collection,
            });
            out.created.extend(made);
            set(records, s, SETTINGS, SETTINGS_NAMED_VIEWS, strong_to(list))?;
        }
        if is_null(records, s, SETTINGS, SETTINGS_RENDER) {
            let id = take();
            let children = [take(), take(), take(), take()];
            out.created.push(CreatedObject {
                id,
                root_name: None,
                record: with_values(
                    fresh_record(sd::RENDER_SETTING)?,
                    sd::RENDER_SETTING,
                    sd::render_setting(children),
                )?,
            });
            for c in children {
                out.created.push(CreatedObject {
                    id: c,
                    root_name: None,
                    record: fresh_record(sd::RENDER_SETTING_PART)?,
                });
            }
            set(records, s, SETTINGS, SETTINGS_RENDER, strong_to(id))?;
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
            let id = take();
            out.created.push(CreatedObject {
                id,
                root_name: Some(VISUAL_ANALYSES),
                record: with_values(
                    fresh_record(sd::VISUAL_ANALYSES_ROOT)?,
                    sd::VISUAL_ANALYSES_ROOT,
                    sd::visual_analyses(),
                )?,
            });
            roots.insert(VISUAL_ANALYSES.as_bytes().to_vec(), id);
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

    // 6. the design configuration manager
    if options.design_configurations {
        for type_id in [TABLE_CONTAINER, REPLACEMENT_REFS, RULES_DATA] {
            out.unsaved.push(Unsaved {
                id: take(),
                type_id,
            });
        }
    }

    // 7. the document migrators
    if options
        .para_mesh_version
        .is_none_or(|v| v < PARA_MESH_MIGRATOR_VERSION)
    {
        if let Some(r) = design.records().find(|r| {
            design
                .type_of(r.id())
                .is_some_and(|t| t.id.as_bytes() == LEGACY_MESH_BODY.as_bytes())
        }) {
            return Err(unsupported(format!("legacy mesh body {}", r.id())));
        }
        if highest_object_type(design, records, &out).as_deref() != Some(DOC_TRANSACTOR) {
            out.skipped.push(take());
        }
    }

    // 8. an assembly contexts collection created in step 1 gets its default context last,
    // which it lists
    let contexts: Vec<usize> = out
        .created
        .iter()
        .enumerate()
        .filter(|(_, c)| c.record.part(ASSEMBLY_CONTEXTS).is_some())
        .map(|(i, _)| i)
        .collect();
    for i in contexts {
        let c = take();
        set_part(
            &mut out.created[i].record,
            MANAGED_LIST,
            MANAGED_LIST_ITEMS,
            Value::Seq(vec![strong_to(c)]),
        )?;
        let collection = out.created[i].id;
        let mut context = managed(c, ASSEMBLY_CONTEXT, collection)?;
        set_part(
            &mut context.record,
            ASSEMBLY_CONTEXT,
            ASSEMBLY_CONTEXT_DEFAULT,
            Value::Bool(1),
        )?;
        out.created.push(context);
    }
    out.next_object_id = next;
    Ok(out)
}

/// The sheet metal rule migrator: in a segment whose rules are stored before
/// [`RULE_UNFOLD_METHOD_VERSION`], each rule gets a new linear unfold method with the K-factor it
/// stored, named for it, which the segment's sheet metal data root (created after the first
/// method when the segment has none) lists. 2707 visits the rules in the order of their
/// addresses in memory, which varies between its runs; they are taken here in id order, one of
/// the orders it was seen to give.
fn unfold_methods(
    design: &Design<'_>,
    manifest_revision: u32,
    records: &mut MigratedRecords,
    roots: &mut BTreeMap<Vec<u8>, u64>,
    take: &mut dyn FnMut() -> u64,
    out: &mut Creation,
) -> Result<()> {
    let stored = design
        .types()
        .iter()
        .find(|t| t.id.as_bytes() == SHEET_METAL_RULE.as_bytes())
        .map(|t| t.version);
    if !stored.is_some_and(|v| v < RULE_UNFOLD_METHOD_VERSION) {
        return Ok(());
    }
    for r in design.records() {
        let t = design.decode_record(&r, manifest_revision)?;
        let mut rules = Vec::new();
        let section = t.section.iter().flat_map(|(_, _, p)| p.iter());
        for p in t.parts.iter().chain(section) {
            for v in &p.values {
                rules_in(v, &mut rules);
            }
        }
        if rules.is_empty() {
            continue;
        }
        let mut methods = Vec::new();
        for rule in rules {
            let k = match position(SHEET_METAL_RULE, rule.version, RULE_K_FACTOR)
                .and_then(|i| rule.members.get(i))
            {
                Some((_, Value::F64(bits))) => f64::from_bits(*bits),
                _ => return Err(invalid_rule(t.id)),
            };
            let m = take();
            out.created.push(CreatedObject {
                id: m,
                root_name: None,
                record: linear_unfold_method(k)?,
            });
            let root = if let Some(&root) = roots.get(SHEET_METAL_DATA_ROOT_NAME.as_bytes()) {
                root
            } else {
                let root = take();
                roots.insert(SHEET_METAL_DATA_ROOT_NAME.as_bytes().to_vec(), root);
                out.created.push(CreatedObject {
                    id: root,
                    root_name: Some(SHEET_METAL_DATA_ROOT_NAME),
                    record: fresh_record(SHEET_METAL_DATA_ROOT)?,
                });
                root
            };
            add_unfold_method(records, out, root, m)?;
            methods.push(m);
        }
        let record = records
            .get_mut(&t.id)
            .ok_or_else(|| F3dError::invalid("creation", None, format!("no object {}", t.id)))?;
        let mut migrated = Vec::new();
        for p in &mut record.parts {
            for v in &mut p.values {
                rules_in_mut(v, &mut migrated);
            }
        }
        if migrated.len() != methods.len() {
            return Err(invalid_rule(t.id));
        }
        for (rule, m) in migrated.into_iter().zip(methods) {
            let k = position(SHEET_METAL_RULE, rule.version, RULE_UNFOLD_METHOD)
                .filter(|&k| k < rule.members.len())
                .ok_or_else(|| invalid_rule(t.id))?;
            rule.members[k].1 = strong_to(m);
        }
    }
    Ok(())
}

fn invalid_rule(id: u64) -> F3dError {
    F3dError::invalid(
        "creation",
        None,
        format!("object {id}: its sheet metal rules do not migrate as their stored ones"),
    )
}

/// The sheet metal rule values in `v`, depth first.
fn rules_in<'a>(v: &'a Value, out: &mut Vec<&'a Object>) {
    match v {
        Value::Object(o) => rules_in_object(o, out),
        Value::Seq(items)
        | Value::Record(items)
        | Value::List(_, items)
        | Value::Array { items, .. } => items.iter().for_each(|x| rules_in(x, out)),
        Value::Pairs(items) => items.iter().for_each(|(a, b)| {
            rules_in(a, out);
            rules_in(b, out);
        }),
        Value::Pair(a, b) => {
            rules_in(a, out);
            rules_in(b, out);
        }
        Value::Optional(Some(x)) | Value::Flagged(_, Some(x)) | Value::Entity(_, x) => {
            rules_in(x, out);
        }
        _ => {}
    }
}

fn rules_in_object<'a>(o: &'a Object, out: &mut Vec<&'a Object>) {
    if o.type_id == SHEET_METAL_RULE {
        out.push(o);
        return;
    }
    o.members.iter().for_each(|(_, v)| rules_in(v, out));
    if let Some(b) = &o.base {
        rules_in_object(b, out);
    }
}

/// [`rules_in`], for changing them.
fn rules_in_mut<'a>(v: &'a mut Value, out: &mut Vec<&'a mut Object>) {
    match v {
        Value::Object(o) => rules_in_object_mut(o, out),
        Value::Seq(items)
        | Value::Record(items)
        | Value::List(_, items)
        | Value::Array { items, .. } => items.iter_mut().for_each(|x| rules_in_mut(x, out)),
        Value::Pairs(items) => items.iter_mut().for_each(|(a, b)| {
            rules_in_mut(a, out);
            rules_in_mut(b, out);
        }),
        Value::Pair(a, b) => {
            rules_in_mut(a, out);
            rules_in_mut(b, out);
        }
        Value::Optional(Some(x)) | Value::Flagged(_, Some(x)) | Value::Entity(_, x) => {
            rules_in_mut(x, out);
        }
        _ => {}
    }
}

fn rules_in_object_mut<'a>(o: &'a mut Object, out: &mut Vec<&'a mut Object>) {
    if o.type_id == SHEET_METAL_RULE {
        out.push(o);
        return;
    }
    o.members.iter_mut().for_each(|(_, v)| rules_in_mut(v, out));
    if let Some(b) = &mut o.base {
        rules_in_object_mut(b, out);
    }
}

/// A new linear unfold method with K-factor `k`, under its default name.
fn linear_unfold_method(k: f64) -> Result<MigratedRecord> {
    let mut r = fresh_record(LINEAR_UNFOLD_METHOD)?;
    set_part(
        &mut r,
        LINEAR_UNFOLD_METHOD,
        LINEAR_K_FACTOR,
        Value::F64(k.to_bits()),
    )?;
    let name = format!("Linear (k={})", format_g(k));
    set_part(
        &mut r,
        UNFOLD_METHOD,
        UNFOLD_METHOD_NAME,
        Value::Wide(name.as_str().into()),
    )?;
    Ok(r)
}

/// Appends unfold method `method` to the list of sheet metal data root `root`, a loaded object
/// or one just created.
fn add_unfold_method(
    records: &mut MigratedRecords,
    out: &mut Creation,
    root: u64,
    method: u64,
) -> Result<()> {
    let record = match records.get_mut(&root) {
        Some(r) => r,
        None => {
            &mut out
                .created
                .iter_mut()
                .find(|o| o.id == root)
                .ok_or_else(|| F3dError::invalid("creation", None, format!("no object {root}")))?
                .record
        }
    };
    let part = record
        .parts
        .iter()
        .find(|p| p.type_id == SHEET_METAL_DATA_ROOT)
        .ok_or_else(|| {
            F3dError::invalid(
                "creation",
                None,
                format!("root {root} is not a sheet metal data root"),
            )
        })?;
    let mut list = match part.get(DATA_ROOT_UNFOLD_METHODS) {
        Some(Value::Seq(items)) => items.clone(),
        _ => {
            return Err(F3dError::invalid(
                "creation",
                None,
                format!("sheet metal data root {root} without its unfold methods"),
            ));
        }
    };
    list.push(strong_to(method));
    set_part(
        record,
        SHEET_METAL_DATA_ROOT,
        DATA_ROOT_UNFOLD_METHODS,
        Value::Seq(list),
    )
}

/// `v` as C's `printf("%g")` writes it (six significant digits) in the C locale, with the
/// exponent of at least two digits and the not-a-number spellings of 2707's runtime.
fn format_g(v: f64) -> String {
    const PRECISION: i32 = 6;
    if v.is_nan() {
        return if v.is_sign_negative() {
            "-nan(ind)"
        } else {
            "nan"
        }
        .to_owned();
    }
    if v.is_infinite() {
        return if v < 0.0 { "-inf" } else { "inf" }.to_owned();
    }
    // the decimal exponent after rounding to the precision
    let sci = format!("{:.*e}", (PRECISION - 1) as usize, v);
    let (mantissa, exp) = sci.split_once('e').unwrap_or((&sci, "0"));
    let x: i32 = exp.parse().unwrap_or(0);
    if !(-4..PRECISION).contains(&x) {
        let sign = if x < 0 { '-' } else { '+' };
        format!("{}e{sign}{:02}", trim_zeros(mantissa), x.unsigned_abs())
    } else {
        let decimals = usize::try_from(PRECISION - 1 - x).unwrap_or(0);
        trim_zeros(&format!("{v:.decimals$}")).to_owned()
    }
}

/// `s` without the trailing zeros of its fraction, nor a point left without one.
fn trim_zeros(s: &str) -> &str {
    if s.contains('.') {
        s.trim_end_matches('0').trim_end_matches('.')
    } else {
        s
    }
}

/// The type id of the segment's highest-id object once the creation has run: a stored or
/// created object, a reserved id's (none of which is of a known type here) or an unsaved one.
fn highest_object_type(
    design: &Design<'_>,
    records: &MigratedRecords,
    out: &Creation,
) -> Option<String> {
    let stored = records.keys().next_back().map(|&id| {
        let t = design
            .type_of(id)
            .map(|t| String::from_utf8_lossy(t.id.as_bytes()).into_owned());
        (id, t)
    });
    let created = out
        .created
        .iter()
        .map(|c| (c.id, c.record.parts.first().map(|p| p.type_id.to_string())));
    let reserved = out
        .reservations
        .iter()
        .map(|r| (r.first_id + r.count - 1, None));
    let unsaved = out
        .unsaved
        .iter()
        .map(|u| (u.id, Some(u.type_id.to_string())));
    stored
        .into_iter()
        .chain(created)
        .chain(reserved)
        .chain(unsaved)
        .max_by_key(|(id, _)| *id)
        .and_then(|(_, t)| t)
}

fn unsupported(what: String) -> F3dError {
    F3dError::invalid(
        "creation",
        None,
        format!("{what}: the objects its migration creates are not supported"),
    )
}

/// Whether type `type_id` is `ancestor` or derives from it.
fn derives_from(type_id: &str, ancestor: &str) -> bool {
    let mut t = type_id;
    loop {
        if t.eq_ignore_ascii_case(ancestor) {
            return true;
        }
        match registered_type(t.as_bytes()) {
            Some(reg) if !reg.parent.is_empty() && reg.id != ENTITY_ROOT => t = reg.parent,
            _ => return false,
        }
    }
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

/// `r` with the values of its part `type_id` replaced by `values`, which must be as many as
/// the part's current layout has.
fn with_values(mut r: MigratedRecord, type_id: &str, values: Vec<Value>) -> Result<MigratedRecord> {
    let p = r
        .parts
        .iter_mut()
        .find(|p| p.type_id == type_id)
        .ok_or_else(|| F3dError::invalid("creation", None, format!("no part {type_id}")))?;
    if p.values.len() != values.len() {
        return Err(F3dError::invalid(
            "creation",
            None,
            format!(
                "{type_id} v{} has {} members, not {}",
                p.version,
                p.values.len(),
                values.len()
            ),
        ));
    }
    p.values = values;
    Ok(r)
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn unfold_method_names_write_the_k_factor_as_printf_g() {
        for (k, text) in [
            (0.44, "0.44"),
            (0.5, "0.5"),
            (0.0, "0"),
            (1.0, "1"),
            (0.123_456_789, "0.123457"),
            (0.000_012_5, "1.25e-05"),
            (123_456.0, "123456"),
            (1_234_567.0, "1.23457e+06"),
            (-0.3, "-0.3"),
            (f64::NAN, "nan"),
        ] {
            assert_eq!(format_g(k), text, "{k}");
        }
    }

    #[test]
    fn a_linear_unfold_method_holds_its_k_factor_under_its_default_name() {
        let r = linear_unfold_method(0.38).unwrap();
        let k = r.part(LINEAR_UNFOLD_METHOD).unwrap().get(LINEAR_K_FACTOR);
        assert_eq!(k, Some(&Value::F64(0.38_f64.to_bits())));
        let name = r.part(UNFOLD_METHOD).unwrap().get(UNFOLD_METHOD_NAME);
        assert_eq!(name, Some(&Value::Wide("Linear (k=0.38)".into())));
    }
}
