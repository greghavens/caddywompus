//! The assembly-tracking segment 2707 creates for a design asset that has none: a design stored
//! before assembly tracking existed gets one when it is migrated.
//!
//! The segment's own allocator gives each new object the next id, from 0, in this order:
//!
//! 1. The table of tracked entities.
//! 2. While the design segment loads, each body stored before version 19 and each sketch stored
//!    before version 18 records its revision: its change data, under its identifier, with its
//!    stored revision GUID for every change type it tracks (zero when it stored none). 2707
//!    loads objects in parallel, so the order of these varies between its runs; here they come
//!    in id order, the order of a run on one thread.
//! 3. The structure, from the root instance down: for each component instance, its tracking
//!    instance (the instances root first, when missing), then for its component, when it has
//!    none yet, the tracking component (the components root first, when missing) and the
//!    tracking instances of the component's instances, whose own instances follow depth first.
//!    Each new tracking instance and component first records change data under a provisional
//!    identifier, which is dropped when it takes the identifier of the design object it tracks:
//!    that id is used but nothing is saved under it. Component instances the walk does not
//!    reach follow, in their root's order.
//! 4. In a document stored in an older format than 2707's own, change data with zero GUIDs
//!    for the tracked entities still without any: the sketches and
//!    construction geometries (joint origins included) the segment's set-up visits, the
//!    tracking instances, then the tracking components with their component's revision GUID.
//!    2707 visits these through sets ordered by address, so their order varies between its runs;
//!    here they come in that order of kinds, by id.
//!
//! 5. Nothing: occurrence paths stored before assembly tracking only change in place, moving onto
//!    the tracking component of their source and the numbers of their tracking instances.
//!
//! The table lists every entry by identifier, and the design objects get references to their
//! tracking objects.

use std::collections::BTreeMap;

use crate::asset_migrate::{MigratedPart, MigratedRecord, MigratedRecords};
use crate::creation::{CreatedObject, fresh_record};
use crate::design::Design;
use crate::error::{F3dError, Result};
use crate::manifest::FORMAT_CONSTANT_2707;
use crate::members::{Encoding, Object, Value, schema};
use crate::migrate::{Field, fresh_part};
use crate::prefix::{Place, Reference};

/// The objects of a new assembly-tracking segment.
#[derive(Clone, Debug, PartialEq)]
pub struct TrackingSegment {
    /// The segment's id in its asset.
    pub segment_id: u32,
    /// The objects saved, in id order.
    pub objects: Vec<CreatedObject>,
    /// The ids taken by objects that were dropped before the save.
    pub dropped: Vec<u64>,
    /// The allocator's value afterwards: the segment's next object id.
    pub next_object_id: u64,
}

const TABLE: &str = "8EF12734-4D22-4F6A-8A80-1462E6B40A13";
const TABLE_ENTRY: &str = "70BD8285-AEDC-4E05-9632-B8B57FEA1E42";
const CHANGE_DATA: &str = "ABC8C0E3-50FB-4E8C-AFF3-116759A36073";
const CHANGE_DATA_BASE: &str = "4624CDED-E181-493B-BC82-3372738D683C";
const INSTANCES_ROOT: &str = "F3E2665C-F3E1-4BA7-8676-8B90579B56D3";
const INSTANCE: &str = "96E1B59A-1989-4493-AA92-67E6072135F6";
const COMPONENTS_ROOT: &str = "596618BE-CD74-4BC9-A627-2DA799696C2D";
const COMPONENT: &str = "D956D02C-2806-4E57-8B2E-EFA323A5C2B8";
const INSTANCES: &str = "F01D16CF-95D5-4239-A488-00448AC88023";
const TRACKING_REF: &str = "3AFBE085-BFA1-4DA6-BE71-45A6C61ECB99";
const ROOT_COLLECTION: &str = "E47053DB-8AF6-4521-81D6-523964C0C97A";
const GROUP: &str = "834C9DEF-4C39-4587-A08D-A5BD1267B7B4";
const MANAGED: &str = "CB844AB6-240D-4fc9-9C9F-3679DC896D6F";

const BODY: &str = "D3937028-C20C-4E65-B010-94AD418A5C20";
const SKETCH: &str = "44A64366-4BD3-4B24-881A-F94C206E8F2D";
const WORK_GEOMETRY: &str = "1E5F6CE7-7544-4DE1-8C7B-6BACF6DC8E40";
pub(crate) const COMPONENT_BASE: &str = "EAF14CD0-75FD-4770-9C01-ABF1A66C2BCA";
const COMPONENT_INSTANCE: &str = "D4CBC599-0FFB-4d32-BF14-A7F0AFA25013";
const COMPONENT_INSTANCES: &str = "21F379C8-CAFD-4985-B461-767673A4C502";

/// The design segment's roots the structure starts from.
const ROOT_INSTANCE: &[u8] = b"rootInstance";
const INSTANCES_OF_SEGMENT: &[u8] = b"ComponentInstancesRoot";

/// The root names of the segment's roots.
const TABLE_ROOT: &str = "ACTTable";
const INSTANCES_ROOT_NAME: &str = "ACTInstancesRoot";
const ROOT_INSTANCE_NAME: &str = "ACTInstanceRoot";
const COMPONENTS_ROOT_NAME: &str = "ACTComponentsRoot";

/// The stored versions below which the body and the sketch record their revision on load.
const BODY_RECORDS_BELOW: u32 = 19;
const SKETCH_RECORDS_BELOW: u32 = 18;

/// The change types each kind of tracked entity tracks.
const BODY_CHANGES: &[&str] = &["Appearance", "Geometry", "PhysicalMaterial", "Properties"];
const SKETCH_CHANGES: &[&str] = &["Appearance", "Geometry", "Properties"];
const GEOMETRY_CHANGES: &[&str] = &["Appearance", "Geometry", "Properties", "Transform"];
const ASSEMBLY_CHANGES: &[&str] = &[
    "Appearance",
    "Geometry",
    "PhysicalMaterial",
    "Properties",
    "StructureChange",
    "Transform",
];

const NIL: &str = "00000000-0000-0000-0000-000000000000";

// Members.
const PARENT: Field = Field::Slot(0);
const CHILDREN: Field = Field::Slot(0);
const ROOT_ID: Field = Field::Slot(0);
const ROOTED: Field = Field::Slot(1);
const TABLE_ENTRIES: Field = Field::Slot(0);
const TABLE_ASSET_REVISION: Field = Field::Slot(1);
const TABLE_REVISION: Field = Field::Slot(2);
const TABLE_CHANGE_REVISIONS: Field = Field::Slot(5);
const DATA_REVISIONS: Field = Field::Slot(0);
const DATA_IDENTIFIER: Field = Field::Slot(0);
const ROOT_NEXT_INSTANCE: Field = Field::Slot(0);
const ROOT_INSTANCE_MAP: Field = Field::Slot(1);
const INSTANCE_REF: Field = Field::Slot(0);
const INSTANCE_IDENTIFIER: Field = Field::Slot(1);
const INSTANCE_DESIGN: Field = Field::Slot(3);
const INSTANCE_ID: Field = Field::Slot(4);
const INSTANCE_TARGET: Field = Field::Slot(5);
const COMPONENT_INSTANCES_OF: Field = Field::Slot(0);
const COMPONENT_IDENTIFIER: Field = Field::Slot(1);
const COMPONENT_DESIGN: Field = Field::Slot(2);
const COMPONENT_NAME: Field = Field::Slot(3);
const INSTANCES_DESIGN: Field = Field::Slot(0);
const REF_CHANGES: Field = Field::Slot(1);
const REF_OWNER: Field = Field::Slot(3);
const REF_TARGET: Field = Field::Slot(5);
// Design members.
const BODY_IDENTIFIER: Field = Field::Slot(28);
const SKETCH_IDENTIFIER: Field = Field::Slot(21);
const GEOMETRY_IDENTIFIER: Field = Field::Slot(8);
const GEOMETRY_IS_ORIGIN: Field = Field::Slot(1);
const BASE_INSTANCES: Field = Field::Slot(4);
pub(crate) const BASE_REVISION: Field = Field::Slot(5);
const BASE_NAME: Field = Field::Slot(6);
const BASE_TRACKING: Field = Field::Slot(10);
const INSTANCE_TARGET_COMPONENT: Field = Field::Slot(2);
const INSTANCE_TRACKING: Field = Field::Slot(12);
const INSTANCES_TRACKING: Field = Field::Slot(0);

/// Create the assembly-tracking segment, with id `segment_id`, for the design segment `design`
/// whose migrated records are `records`, in a sub-asset whose manifest records
/// `manifest_revision` and version id `asset_revision`; the design objects get their references
/// to the tracking objects. The segment takes the sub-asset's next segment id: the manifest's
/// [`counter2`](crate::manifest::SubAssetManifest::counter2) in the 2707 grammar, its
/// [`counter`](crate::manifest::SubAssetManifest::counter) in the old one, which stores that
/// value there alone.
///
/// # Errors
///
/// As [`Design::decode_record`]; [`F3dError::Invalid`] when the design has no root instance or
/// an object the structure walks lacks a member.
pub fn create_assembly_tracking(
    design: &Design<'_>,
    manifest_revision: u32,
    records: &mut MigratedRecords,
    segment_id: u32,
    asset_revision: &str,
) -> Result<TrackingSegment> {
    let mut b = Builder {
        segment: segment_id,
        next: 0,
        objects: BTreeMap::new(),
        dropped: Vec::new(),
        entries: BTreeMap::new(),
        instances_root: None,
        components_root: None,
        next_instance: 0,
    };
    let mut table = fresh_record(TABLE)?;
    set_part(
        &mut table,
        TABLE,
        TABLE_ASSET_REVISION,
        Value::Uuid(asset_revision.into()),
    )?;
    set_part(
        &mut table,
        TABLE,
        TABLE_CHANGE_REVISIONS,
        revisions(ASSEMBLY_CHANGES, NIL),
    )?;
    let table_id = b.add(table, Some(TABLE_ROOT));

    // 2. the revisions recorded on load
    for r in design.records() {
        let Some(m) = records.get(&r.id()) else {
            continue;
        };
        let (changes, identifier, below) = if let Some(p) = m.part(BODY) {
            (
                BODY_CHANGES,
                p.get(BODY_IDENTIFIER),
                (p.from, BODY_RECORDS_BELOW),
            )
        } else if let Some(p) = m.part(SKETCH) {
            (
                SKETCH_CHANGES,
                p.get(SKETCH_IDENTIFIER),
                (p.from, SKETCH_RECORDS_BELOW),
            )
        } else {
            continue;
        };
        if below.0 >= below.1 {
            continue;
        }
        let identifier = wide(identifier);
        let revision = stored_revision(design, &r, manifest_revision)?;
        b.data(&identifier, changes, &revision)?;
    }

    // 3. the structure
    let root_instance = design
        .records()
        .find(|r| r.root_name() == ROOT_INSTANCE)
        .map(|r| r.id())
        .ok_or_else(|| invalid("the design segment has no root instance".to_owned()))?;
    let design_segment = design.meta().header.segment_id;
    let mut walk = Walk {
        design_segment,
        root_instance,
        instances: Vec::new(),
        components: Vec::new(),
        numbers: BTreeMap::new(),
    };
    b.instance(records, &mut walk, root_instance, None)?;
    if let Some(all) = design
        .records()
        .find(|r| r.root_name() == INSTANCES_OF_SEGMENT)
        .and_then(|r| records.get(&r.id()))
        .and_then(|m| m.part(ROOT_COLLECTION))
        .and_then(|p| p.get(ROOTED))
    {
        let all = targets(all);
        for i in all {
            if !walk.instances.iter().any(|(d, _)| *d == i) && records.contains_key(&i) {
                b.instance(records, &mut walk, i, None)?;
            }
        }
    }

    // 4. the entries of the entities still without one: made as each entity is set up, when
    // the table already exists then, which is only so in a document stored in an older format
    // than the current one, whose loading runs the asset's initialisation (which creates the
    // table) first
    if manifest_revision < FORMAT_CONSTANT_2707 {
        let mut visited = Vec::new();
        for (id, m) in records.iter_mut() {
            if let Some(p) = m.part_mut(WORK_GEOMETRY) {
                if matches!(p.get(GEOMETRY_IS_ORIGIN), Some(Value::Bool(o)) if *o != 0) {
                    continue;
                }
                if wide(p.get(GEOMETRY_IDENTIFIER)).is_empty() {
                    p.set(
                        GEOMETRY_IDENTIFIER,
                        Value::Wide(identifier_of(design_segment, *id).into()),
                    )?;
                }
                visited.push((wide(p.get(GEOMETRY_IDENTIFIER)), GEOMETRY_CHANGES));
            } else if let Some(p) = m.part(SKETCH) {
                visited.push((wide(p.get(SKETCH_IDENTIFIER)), SKETCH_CHANGES));
            }
        }
        for (identifier, changes) in visited {
            if !identifier.is_empty() && !b.entries.contains_key(&identifier) {
                b.data(&identifier, changes, NIL)?;
            }
        }
        for (design_id, _) in walk.instances.clone() {
            let identifier = identifier_of(design_segment, design_id);
            if !b.entries.contains_key(&identifier) {
                b.data(&identifier, ASSEMBLY_CHANGES, NIL)?;
            }
        }
        let mut changed = false;
        for (design_id, _) in walk.components.clone() {
            let identifier = identifier_of(design_segment, design_id);
            let revision = records
                .get(&design_id)
                .and_then(|m| m.part(COMPONENT_BASE))
                .map_or_else(|| NIL.to_owned(), |p| uuid(p.get(BASE_REVISION)));
            if !b.entries.contains_key(&identifier) {
                let stored = design
                    .record_by_id(design_id)
                    .ok_or_else(|| invalid(format!("missing component {design_id}")))?;
                let previous = stored_revision(design, &stored, manifest_revision)?;
                let data = b.data(&identifier, ASSEMBLY_CHANGES, &previous)?;
                if previous != revision {
                    // The unaffected entries retain the pre-migration revision.
                    stamp_changes(b.get(data)?, CHANGE_DATA, DATA_REVISIONS, &previous)?;
                    changed = true;
                }
            }
        }
        if changed {
            stamp_changes(b.get(table_id)?, TABLE, TABLE_CHANGE_REVISIONS, NIL)?;
        }
    }

    // the table's entries, by identifier
    let entries: Vec<Value> = b
        .entries
        .iter()
        .map(|(identifier, data)| entry_value(*data, identifier))
        .collect::<Result<_>>()?;
    let table = b
        .objects
        .get_mut(&table_id)
        .ok_or_else(|| invalid("the table is missing".to_owned()))?;
    set_part(&mut table.record, TABLE, TABLE_ENTRIES, Value::Seq(entries))?;

    // 5. occurrence paths stored before assembly tracking
    let components: BTreeMap<u64, u64> = walk.components.iter().copied().collect();
    for m in records.values_mut() {
        for p in &mut m.parts {
            for v in &mut p.values {
                migrate_paths(v, segment_id, &components, &walk.numbers);
            }
        }
    }

    let next_object_id = b.next;
    Ok(TrackingSegment {
        segment_id,
        objects: b.objects.into_values().collect(),
        dropped: b.dropped,
        next_object_id,
    })
}

/// The occurrence path's base type, whose part holds the path.
const OCCURRENCE_PATH_BASE: &str = "4C835764-5BAB-4421-B5D2-06015BEF6EB2";
/// The path's creation state before assembly tracking, and once it is migrated.
const PATH_PRE_TRACKING: u8 = 1;
const PATH_TRACKED: u8 = 2;
/// The instance number of a component instance the path does not reach.
const NO_INSTANCE: u32 = u32::MAX;

/// Moves each occurrence path in `v` that was stored before assembly tracking onto the tracking
/// objects, as 2707 does once the path's references resolve: the path records its source
/// component's tracking component and, for each component instance, its tracking instance's
/// number (none for a null instance, which leaves the path unmigrated); it is then tracked.
/// A path whose source or instances are outside this segment keeps its stored values: their
/// tracking objects are another asset's.
fn migrate_paths(
    v: &mut Value,
    tracking_segment: u32,
    components: &BTreeMap<u64, u64>,
    numbers: &BTreeMap<u64, u32>,
) {
    match v {
        Value::Object(o) => {
            let mut part = Some(&mut *o);
            while let Some(p) = part {
                if p.type_id == OCCURRENCE_PATH_BASE {
                    migrate_path(p, tracking_segment, components, numbers);
                }
                for (_, m) in &mut p.members {
                    migrate_paths(m, tracking_segment, components, numbers);
                }
                part = p.base.as_deref_mut();
            }
        }
        Value::Seq(items) | Value::Record(items) => {
            for i in items {
                migrate_paths(i, tracking_segment, components, numbers);
            }
        }
        Value::Pairs(pairs) => {
            for (a, b) in pairs {
                migrate_paths(a, tracking_segment, components, numbers);
                migrate_paths(b, tracking_segment, components, numbers);
            }
        }
        Value::Pair(a, b) => {
            migrate_paths(a, tracking_segment, components, numbers);
            migrate_paths(b, tracking_segment, components, numbers);
        }
        Value::Optional(Some(i)) => migrate_paths(i, tracking_segment, components, numbers),
        _ => {}
    }
}

/// [`migrate_paths`] for one path part.
fn migrate_path(
    p: &mut Object,
    tracking_segment: u32,
    components: &BTreeMap<u64, u64>,
    numbers: &BTreeMap<u64, u32>,
) {
    if !matches!(p.get("creation_state"), Some(Value::U8(PATH_PRE_TRACKING))) {
        return;
    }
    let source = match p.get("source_component") {
        Some(Value::Passive(Reference::Null)) | None => None,
        Some(Value::Passive(Reference::Object {
            id,
            place: Place::SameSegment,
            ..
        })) => match components.get(id) {
            Some(t) => Some(*t),
            None => return,
        },
        Some(_) => return,
    };
    let mut ids = Vec::new();
    let mut state = PATH_TRACKED;
    if let Some(Value::Seq(instances)) = p.get("component_instances") {
        for i in instances {
            match i {
                Value::Passive(Reference::Null) => {
                    ids.push(Value::U32(NO_INSTANCE));
                    state = PATH_PRE_TRACKING;
                }
                Value::Passive(Reference::Object {
                    id,
                    place: Place::SameSegment,
                    ..
                }) => match numbers.get(id) {
                    Some(n) => ids.push(Value::U32(*n)),
                    None => return,
                },
                _ => return,
            }
        }
    }
    for (name, m) in &mut p.members {
        match *name {
            "source_context_component" => {
                if let Some(t) = source {
                    *m = Value::Passive(Reference::Object {
                        id: t,
                        type_id: None,
                        place: Place::Segment(tracking_segment),
                    });
                }
            }
            "passive_path" => {
                if let Value::Object(path) = m {
                    for (n, ids_value) in &mut path.members {
                        if *n == "instance_ids" {
                            *ids_value = Value::Seq(ids.clone());
                        }
                    }
                }
            }
            "creation_state" => *m = Value::U8(state),
            _ => {}
        }
    }
}

/// The assembly-tracking identifier of object `id` of segment `segment`.
fn identifier_of(segment: u32, id: u64) -> String {
    crate::asset_migrate::assembly_tracking_identifier(segment, id)
}

/// What the structure's walk has made: the design instance and component ids with their
/// tracking objects' ids.
struct Walk {
    design_segment: u32,
    root_instance: u64,
    instances: Vec<(u64, u64)>,
    components: Vec<(u64, u64)>,
    /// The design instance ids with their tracking instances' instance numbers.
    numbers: BTreeMap<u64, u32>,
}

struct Builder {
    segment: u32,
    next: u64,
    objects: BTreeMap<u64, CreatedObject>,
    dropped: Vec<u64>,
    /// The table's entries: identifier to change data id.
    entries: BTreeMap<String, u64>,
    instances_root: Option<u64>,
    components_root: Option<u64>,
    next_instance: u32,
}

impl Builder {
    fn take(&mut self) -> u64 {
        let id = self.next;
        self.next += 1;
        id
    }

    fn add(&mut self, record: MigratedRecord, root_name: Option<&'static str>) -> u64 {
        let id = self.take();
        self.objects.insert(
            id,
            CreatedObject {
                id,
                root_name,
                record,
            },
        );
        id
    }

    fn get(&mut self, id: u64) -> Result<&mut MigratedRecord> {
        self.objects
            .get_mut(&id)
            .map(|o| &mut o.record)
            .ok_or_else(|| invalid(format!("no tracking object {id}")))
    }

    /// New change data under `identifier`, with `revision` for each of `changes`, entered in the
    /// table.
    fn data(&mut self, identifier: &str, changes: &[&str], revision: &str) -> Result<u64> {
        let mut r = fresh_record(CHANGE_DATA)?;
        set_part(
            &mut r,
            CHANGE_DATA,
            DATA_REVISIONS,
            revisions(changes, revision),
        )?;
        set_part(
            &mut r,
            CHANGE_DATA_BASE,
            DATA_IDENTIFIER,
            Value::Wide(identifier.into()),
        )?;
        let id = self.add(r, None);
        self.entries.insert(identifier.to_owned(), id);
        Ok(id)
    }

    /// A new tracking object's provisional change data: it takes an id and is dropped.
    fn provisional(&mut self) {
        let id = self.take();
        self.dropped.push(id);
    }

    fn instances_root(&mut self) -> Result<u64> {
        if let Some(id) = self.instances_root {
            return Ok(id);
        }
        let mut r = fresh_record(INSTANCES_ROOT)?;
        set_part(
            &mut r,
            ROOT_COLLECTION,
            ROOT_ID,
            Value::Narrow(INSTANCES_ROOT_NAME.into()),
        )?;
        let id = self.add(r, Some(INSTANCES_ROOT_NAME));
        self.instances_root = Some(id);
        Ok(id)
    }

    fn components_root(&mut self) -> Result<u64> {
        if let Some(id) = self.components_root {
            return Ok(id);
        }
        let mut r = fresh_record(COMPONENTS_ROOT)?;
        set_part(
            &mut r,
            ROOT_COLLECTION,
            ROOT_ID,
            Value::Narrow(COMPONENTS_ROOT_NAME.into()),
        )?;
        let id = self.add(r, Some(COMPONENTS_ROOT_NAME));
        self.components_root = Some(id);
        Ok(id)
    }

    /// The tracking instance of design instance `design_id`, attached to tracking instances
    /// `parent`; its component's tracking component and instances follow.
    fn instance(
        &mut self,
        records: &mut MigratedRecords,
        walk: &mut Walk,
        design_id: u64,
        parent: Option<u64>,
    ) -> Result<u64> {
        let root = self.instances_root()?;
        let mut r = fresh_record(INSTANCE)?;
        let instance_id = self.next_instance;
        self.next_instance += 1;
        let is_root = design_id == walk.root_instance;
        let id = self.add(r.clone(), is_root.then_some(ROOT_INSTANCE_NAME));
        self.provisional();
        let seg = walk.design_segment;
        set_part(
            &mut r,
            INSTANCE,
            INSTANCE_IDENTIFIER,
            Value::Wide(identifier_of(seg, design_id).into()),
        )?;
        set_part(
            &mut r,
            INSTANCE,
            INSTANCE_DESIGN,
            passive_in(seg, design_id),
        )?;
        set_part(&mut r, INSTANCE, INSTANCE_ID, Value::U32(instance_id))?;
        if let Some(p) = parent {
            set_part(&mut r, MANAGED, PARENT, passive(p))?;
        }
        *self.get(id)? = r;
        walk.instances.push((design_id, id));
        walk.numbers.insert(design_id, instance_id);
        // the instances root lists it
        let root_r = self.get(root)?;
        push(
            root_r,
            INSTANCES_ROOT,
            ROOT_INSTANCE_MAP,
            Value::Pair(Box::new(Value::U32(instance_id)), Box::new(passive(id))),
        )?;
        push(root_r, ROOT_COLLECTION, ROOTED, passive(id))?;
        set_part(
            root_r,
            INSTANCES_ROOT,
            ROOT_NEXT_INSTANCE,
            Value::U32(instance_id + 1),
        )?;
        set_design(
            records,
            design_id,
            COMPONENT_INSTANCE,
            INSTANCE_TRACKING,
            strong_in(self.segment, id),
        )?;

        // its component
        let component = records
            .get(&design_id)
            .and_then(|m| m.part(COMPONENT_INSTANCE))
            .and_then(|p| target(p.get(INSTANCE_TARGET_COMPONENT)));
        if let Some(c) = component {
            let tracking = self.component(records, walk, c, is_root.then_some(id))?;
            let r = self.get(id)?;
            set_part(r, INSTANCE, INSTANCE_TARGET, strong(tracking))?;
            set_part(r, INSTANCE, INSTANCE_REF, tracking_ref(id, Some(tracking))?)?;
        } else {
            let r = self.get(id)?;
            set_part(r, INSTANCE, INSTANCE_REF, tracking_ref(id, None)?)?;
        }
        Ok(id)
    }

    /// The tracking component of design component `design_id`, made when it has none; the root
    /// component's has the root instance's tracking instance as its parent.
    fn component(
        &mut self,
        records: &mut MigratedRecords,
        walk: &mut Walk,
        design_id: u64,
        root_parent: Option<u64>,
    ) -> Result<u64> {
        let existing = walk
            .components
            .iter()
            .find(|(d, _)| *d == design_id)
            .map(|(_, t)| *t);
        let id = if let Some(t) = existing {
            t
        } else {
            let root = self.components_root()?;
            let mut r = fresh_record(COMPONENT)?;
            let id = self.add(r.clone(), None);
            self.provisional();
            let seg = walk.design_segment;
            let name = records
                .get(&design_id)
                .and_then(|m| m.part(COMPONENT_BASE))
                .map(|p| wide(p.get(BASE_NAME)))
                .unwrap_or_default();
            set_part(
                &mut r,
                COMPONENT,
                COMPONENT_IDENTIFIER,
                Value::Wide(identifier_of(seg, design_id).into()),
            )?;
            set_part(
                &mut r,
                COMPONENT,
                COMPONENT_DESIGN,
                passive_in(seg, design_id),
            )?;
            set_part(&mut r, COMPONENT, COMPONENT_NAME, Value::Wide(name.into()))?;
            *self.get(id)? = r;
            push(self.get(root)?, ROOT_COLLECTION, ROOTED, passive(id))?;
            walk.components.push((design_id, id));
            set_design(
                records,
                design_id,
                COMPONENT_BASE,
                BASE_TRACKING,
                strong_in(self.segment, id),
            )?;
            id
        };
        if let Some(p) = root_parent {
            set_part(self.get(id)?, MANAGED, PARENT, passive(p))?;
        }
        // the tracking instances of its instances
        let design_instances = records
            .get(&design_id)
            .and_then(|m| m.part(COMPONENT_BASE))
            .and_then(|p| target(p.get(BASE_INSTANCES)));
        if let Some(di) = design_instances {
            let made = records
                .get(&di)
                .and_then(|m| m.part(COMPONENT_INSTANCES))
                .and_then(|p| target(p.get(INSTANCES_TRACKING)));
            if made.is_none() {
                let mut r = fresh_record(INSTANCES)?;
                set_part(
                    &mut r,
                    INSTANCES,
                    INSTANCES_DESIGN,
                    passive_in(walk.design_segment, di),
                )?;
                set_part(&mut r, MANAGED, PARENT, passive(id))?;
                let tracking = self.add(r, None);
                set_part(
                    self.get(id)?,
                    COMPONENT,
                    COMPONENT_INSTANCES_OF,
                    strong(tracking),
                )?;
                set_design(
                    records,
                    di,
                    COMPONENT_INSTANCES,
                    INSTANCES_TRACKING,
                    strong_in(self.segment, tracking),
                )?;
                let children = records
                    .get(&di)
                    .and_then(|m| m.part(GROUP))
                    .and_then(|p| p.get(CHILDREN))
                    .map(strong_targets)
                    .unwrap_or_default();
                for child in children {
                    let t = self.instance(records, walk, child, Some(tracking))?;
                    push(self.get(tracking)?, GROUP, CHILDREN, strong(t))?;
                }
            }
        }
        Ok(id)
    }
}

/// The revision GUID a body, sketch or component stored: its one GUID member, zero when its stored version
/// has none.
fn stored_revision(
    design: &Design<'_>,
    r: &crate::design::Record<'_>,
    manifest_revision: u32,
) -> Result<String> {
    let t = design.decode_record(r, manifest_revision)?;
    let types = design.types();
    for p in t
        .parts
        .iter()
        .chain(t.section.iter().flat_map(|s| s.2.iter()))
    {
        let e = &types[p.type_index as usize];
        if ![BODY, SKETCH, COMPONENT_BASE]
            .iter()
            .any(|t| t.as_bytes() == e.id.as_bytes())
        {
            continue;
        }
        let Some(layout) = schema(e.id.as_bytes()).and_then(|s| s.layout(e.version)) else {
            continue;
        };
        for (m, v) in layout.iter().zip(&p.values) {
            if matches!(m.encoding, Encoding::Uuid) {
                return Ok(uuid(Some(v)));
            }
        }
    }
    Ok(NIL.to_owned())
}

/// Adding the default assembly context stamps properties and structure independently.
/// The table also records its last change (structure) as its overall revision.
fn stamp_changes(
    record: &mut MigratedRecord,
    kind: &str,
    field: Field,
    previous: &str,
) -> Result<()> {
    let structure = crate::migrators::random_uuid();
    let values = ASSEMBLY_CHANGES
        .iter()
        .map(|&change| {
            let stamp = match change {
                "Properties" => crate::migrators::random_uuid(),
                "StructureChange" => structure.clone(),
                _ => previous.to_owned(),
            };
            Value::Pair(
                Box::new(Value::Narrow(change.into())),
                Box::new(Value::Uuid(stamp.into())),
            )
        })
        .collect();
    set_part(record, kind, field, Value::Seq(values))?;
    if kind == TABLE {
        set_part(record, TABLE, TABLE_REVISION, Value::Uuid(structure.into()))?;
    }
    Ok(())
}

/// A map from each of `changes` to `revision`.
fn revisions(changes: &[&str], revision: &str) -> Value {
    Value::Seq(
        changes
            .iter()
            .map(|c| {
                Value::Pair(
                    Box::new(Value::Narrow((*c).into())),
                    Box::new(Value::Uuid(revision.into())),
                )
            })
            .collect(),
    )
}

/// A table entry: the change data and the identifier it tracks.
fn entry_value(data: u64, identifier: &str) -> Result<Value> {
    value_object(TABLE_ENTRY, &[strong(data), Value::Wide(identifier.into())])
}

/// A tracking instance's reference: owned by the instance, to its tracking component, for all
/// the assembly change types.
fn tracking_ref(owner: u64, target: Option<u64>) -> Result<Value> {
    let s = schema(TRACKING_REF.as_bytes())
        .ok_or_else(|| invalid(format!("{TRACKING_REF} has no schema")))?;
    let (version, mut values) = fresh_part(s.id)?;
    let layout = s.layout(version).unwrap_or(&[]);
    let set = |values: &mut Vec<Value>, f: Field, v: Value| -> Result<()> {
        let k = crate::migrators::position(layout, f)
            .ok_or_else(|| invalid(format!("{TRACKING_REF}: no member {f:?}")))?;
        values[k] = v;
        Ok(())
    };
    set(
        &mut values,
        REF_CHANGES,
        Value::Seq(
            ASSEMBLY_CHANGES
                .iter()
                .map(|c| Value::Narrow((*c).into()))
                .collect(),
        ),
    )?;
    set(&mut values, REF_OWNER, passive(owner))?;
    if let Some(t) = target {
        set(&mut values, REF_TARGET, passive(t))?;
    }
    Ok(Value::Object(Object {
        type_id: s.id,
        version,
        members: layout.iter().map(|m| m.name).zip(values).collect(),
        base: None,
    }))
}

/// A value of type `type_id` with `values` as its members, in wire order.
fn value_object(type_id: &str, values: &[Value]) -> Result<Value> {
    let s =
        schema(type_id.as_bytes()).ok_or_else(|| invalid(format!("{type_id} has no schema")))?;
    let (version, _) = fresh_part(s.id)?;
    let layout = s.layout(version).unwrap_or(&[]);
    Ok(Value::Object(Object {
        type_id: s.id,
        version,
        members: layout
            .iter()
            .map(|m| m.name)
            .zip(values.iter().cloned())
            .collect(),
        base: None,
    }))
}

fn set_part(r: &mut MigratedRecord, type_id: &str, f: Field, v: Value) -> Result<()> {
    part(r, type_id)?.set(f, v)
}

fn part<'r>(r: &'r mut MigratedRecord, type_id: &str) -> Result<&'r mut MigratedPart> {
    r.part_mut(type_id)
        .ok_or_else(|| invalid(format!("no part {type_id}")))
}

/// Append `v` to the sequence member `f` of `r`'s part `type_id`.
fn push(r: &mut MigratedRecord, type_id: &str, f: Field, v: Value) -> Result<()> {
    let p = part(r, type_id)?;
    let mut items = match p.get(f) {
        Some(Value::Seq(items)) => items.clone(),
        _ => Vec::new(),
    };
    items.push(v);
    p.set(f, Value::Seq(items))
}

fn set_design(
    records: &mut MigratedRecords,
    id: u64,
    type_id: &str,
    f: Field,
    v: Value,
) -> Result<()> {
    let r = records
        .get_mut(&id)
        .ok_or_else(|| invalid(format!("no design object {id}")))?;
    set_part(r, type_id, f, v)
}

fn wide(v: Option<&Value>) -> String {
    match v {
        Some(Value::Wide(w)) => w.to_string(),
        _ => String::new(),
    }
}

fn uuid(v: Option<&Value>) -> String {
    match v {
        Some(Value::Uuid(w)) => w.to_string(),
        _ => NIL.to_owned(),
    }
}

fn target(v: Option<&Value>) -> Option<u64> {
    match v {
        Some(
            Value::Strong(Reference::Object {
                id,
                place: Place::SameSegment,
                ..
            })
            | Value::Passive(Reference::Object {
                id,
                place: Place::SameSegment,
                ..
            }),
        ) => Some(*id),
        _ => None,
    }
}

fn targets(v: &Value) -> Vec<u64> {
    match v {
        Value::Seq(items) => items.iter().filter_map(|i| target(Some(i))).collect(),
        _ => Vec::new(),
    }
}

fn strong_targets(v: &Value) -> Vec<u64> {
    targets(v)
}

fn strong(id: u64) -> Value {
    Value::Strong(Reference::Object {
        id,
        type_id: None,
        place: Place::SameSegment,
    })
}

fn passive(id: u64) -> Value {
    Value::Passive(Reference::Object {
        id,
        type_id: None,
        place: Place::SameSegment,
    })
}

fn strong_in(segment: u32, id: u64) -> Value {
    Value::Strong(Reference::Object {
        id,
        type_id: None,
        place: Place::Segment(segment),
    })
}

fn passive_in(segment: u32, id: u64) -> Value {
    Value::Passive(Reference::Object {
        id,
        type_id: None,
        place: Place::Segment(segment),
    })
}

fn invalid(message: String) -> F3dError {
    F3dError::invalid("assembly tracking", None, message)
}

#[cfg(test)]
mod tests {
    use super::*;

    const PASSIVE_PATH: &str = "C7F1A2B3-4D5E-6F70-8190-A1B2C3D4E5F6";
    const TRACKING_SEGMENT: u32 = 13;

    fn path(state: u8, instances: Vec<Value>) -> Value {
        Value::Object(Object {
            type_id: OCCURRENCE_PATH_BASE,
            version: 5,
            members: vec![
                ("component_instances", Value::Seq(instances)),
                ("creation_state", Value::U8(state)),
                (
                    "passive_path",
                    Value::Object(Object {
                        type_id: PASSIVE_PATH,
                        version: 0,
                        members: vec![("instance_ids", Value::Seq(Vec::new()))],
                        base: None,
                    }),
                ),
                ("source_context_component", Value::Passive(Reference::Null)),
                ("source_component", passive(3)),
            ],
            base: None,
        })
    }

    fn migrated(v: Value) -> Value {
        let mut v = Value::Seq(vec![v]);
        let components = BTreeMap::from([(3, 9)]);
        let numbers = BTreeMap::from([(5, 0), (6, 1)]);
        migrate_paths(&mut v, TRACKING_SEGMENT, &components, &numbers);
        match v {
            Value::Seq(mut items) => items.remove(0),
            _ => unreachable!(),
        }
    }

    fn member<'v>(v: &'v Value, name: &str) -> &'v Value {
        match v {
            Value::Object(o) => o.get(name).unwrap(),
            _ => panic!("not an object"),
        }
    }

    fn ids(v: &Value) -> &Value {
        member(member(v, "passive_path"), "instance_ids")
    }

    #[test]
    fn a_path_stored_before_tracking_moves_onto_the_tracking_objects() {
        let v = migrated(path(PATH_PRE_TRACKING, vec![passive(5), passive(6)]));
        assert_eq!(member(&v, "creation_state"), &Value::U8(PATH_TRACKED));
        assert_eq!(
            member(&v, "source_context_component"),
            &passive_in(TRACKING_SEGMENT, 9)
        );
        assert_eq!(ids(&v), &Value::Seq(vec![Value::U32(0), Value::U32(1)]));
        assert_eq!(member(&v, "source_component"), &passive(3));
    }

    #[test]
    fn a_null_instance_leaves_the_path_untracked() {
        let v = migrated(path(
            PATH_PRE_TRACKING,
            vec![passive(5), Value::Passive(Reference::Null)],
        ));
        assert_eq!(member(&v, "creation_state"), &Value::U8(PATH_PRE_TRACKING));
        assert_eq!(
            ids(&v),
            &Value::Seq(vec![Value::U32(0), Value::U32(NO_INSTANCE)])
        );
        assert_eq!(
            member(&v, "source_context_component"),
            &passive_in(TRACKING_SEGMENT, 9)
        );
    }

    #[test]
    fn a_tracked_path_or_one_reaching_outside_the_segment_is_kept() {
        let tracked = path(PATH_TRACKED, vec![passive(5)]);
        assert_eq!(migrated(tracked.clone()), tracked);
        let outside = path(PATH_PRE_TRACKING, vec![passive(7)]);
        assert_eq!(migrated(outside.clone()), outside);
    }
}
