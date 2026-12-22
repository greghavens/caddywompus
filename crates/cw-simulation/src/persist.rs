//! Persistence (§24): the binary save/load codec for a [`Simulations`] document.
//!
//! The format is a hand-rolled, little-endian byte stream — the port owns the
//! file layout, so there is no external serializer: a fixed magic header
//! (`CWSIM` + a `u32` version), then the persisted state in a fixed order.
//! Everything the decoder reads is validated: truncated input, bad enum values
//! and bad UTF-8 fail with a code-1 error instead of panicking.
//!
//! What persists (§24) and what resets on load:
//!
//! * the registry's body level — alive bodies, deleted bodies and the
//!   body-to-model map; the finer entity tables (surface and curve kinds,
//!   axes, edge faces, thread ranges) are derived geometry data the original
//!   re-resolves against the B-Rep on load, so they are not stored;
//! * every study, deleted studies included, with all study-side collections
//!   (load cases with their constraints and loads, contacts, point masses,
//!   local mesh controls, material assignments with their overrides,
//!   connectors, safety-factor thresholds);
//! * the study settings (general, mesh, adaptive — solve settings are a unit
//!   struct with no members) including the dirty-field sets;
//! * the document's default units, the per-model simulation counters, the
//!   generative counter, the active study and active model;
//! * the result state and the mesh state; a `MeshingMeshState` normalizes to
//!   `NoMeshState` (a mesh job that was running is not a persisted state);
//! * the default-name counters (the per-collection `name_counters` and
//!   `next_name`), so names continue after a reload.
//!
//! Not persisted (reset on load, §24): solve details, the job futures, the
//! precheck state and messages, the document's last error and the
//! contacts' in-progress flag; the per-study mesh database starts fresh.
//!
//! Generative studies are pass-through (§24.1): they round-trip unchanged and
//! the generative counter is never reused by simulation studies.

use std::collections::{BTreeMap, BTreeSet};
use std::fs;
use std::io;
use std::path::Path;

use cw_math::Vector3;

use crate::OwnerId;
use crate::connectors::{
    BoltConnectorDefinition, Connector, Connectors, CustomMaterial, PreloadDefinition,
};
use crate::constraints::{Constraint, Constraints};
use crate::contacts::{Contact, Contacts};
use crate::document::Simulations;
use crate::enums::{
    AngularGlobalDirectionModes, BaselineAccuracyResultTypes, BoltConnectorSubTypes,
    BoltPreloadTypes, ConnectorTypes, ConstraintTypes, ContactTypes, ElementOrderTypes,
    ElementSizeDeterminationTypes, ForceUnits, LoadTypes, LocalMeshControlTypes,
    LocalMeshSizeTypes, PointMassPositionTypes, PointMassTypes, PrecheckStates,
    RefinementControlTypes, RigidConnectorTypes, SafetyFactorTypes, SimulationUnitSystems,
    StudyMeshStates, StudyResultStates, StudyTypes, VectorDefinitionTypes,
};
use crate::error::{ErrorCode, SimError};
use crate::loadcase::{LoadCase, LoadCases};
use crate::loads::{Load, Loads, VectorDefinition};
use crate::materials::{Material, MaterialAssignment, MaterialAssignments};
use crate::meshcontrols::{LocalMeshControl, LocalMeshControls};
use crate::pointmass::{PointMass, PointMasses};
use crate::reference::{EntityKind, EntityRef};
use crate::results::MeshDb;
use crate::settings::{AdaptiveMeshRefinementSettings, GeneralSettings, MeshSettings, Settings};
use crate::study::{SafetyFactorThresholds, Study, StudyState};
use crate::values::{AxisMaskDefinition, OptionalDouble};

// ---------------------------------------------------------------------------
// §24 product placement
// ---------------------------------------------------------------------------

/// The Simulations product name and base (§24).
pub const PRODUCT_NAME: &str = "Simulations";
pub const PRODUCT_BASE: &str = "core::Product";

/// No study, load case, load, constraint, contact, connector, point
/// mass, mesh control, material override or generative setup object
/// creates a timeline feature (§24).
pub const TIMELINE_FEATURES_CREATED: bool = false;

/// The modules that need `EntityTracking` because the geometric inputs
/// are entity-tracking references to B-Rep (§24).
pub const ENTITY_TRACKING_DEPENDENTS: [&str; 2] =
    ["the base simulation layer", "the common simulation layer"];

/// A geometry change moves the results to `OutOfDateResultState`; this
/// is expected but not shown by any test or code read (diff test)
/// (§24).
pub const OUT_OF_DATE_EXPECTED_NOT_SHOWN: bool = true;

/// One API-test health fact (§24): the scenario the tests fix and the
/// `HealthStatuses` outcome it reports.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct HealthTestFact {
    /// The scenario.
    pub scenario: &'static str,
    /// The reported outcome (a `HealthStatuses` variant name).
    pub outcome: &'static str,
}

/// The API-test facts fixing the two distinct outcomes (§24).
pub const HEALTH_API_TEST_FACTS: [HealthTestFact; 3] = [
    HealthTestFact {
        scenario: "the only body is deleted",
        outcome: "InvalidHealthStatus",
    },
    HealthTestFact {
        scenario: "a load spanning two bodies of which one is deleted",
        outcome: "LostReferenceHealthStatus",
    },
    HealthTestFact {
        scenario: "a load on the deleted body",
        outcome: "InvalidHealthStatus",
    },
];

// ---------------------------------------------------------------------------
// §24 working models and asset types
// ---------------------------------------------------------------------------

/// The working-model component field (§24).
pub const WORKING_MODEL_COMPONENTS: &str = "modelComponents";

/// The generative working-model subtype and generative case type stored
/// as data (§24.1).
pub const GENERATIVE_MODEL_SUBTYPE: &str = "SimGenerativeModelSubtype";
pub const GENERATIVE_CASE_TYPE: &str = "SimCaseGenerative";

/// Design edits flow into the working model when it is updated;
/// Simplify edits stay in the working model (§24).
pub const DESIGN_EDITS_FLOW_IN: bool = true;
pub const SIMPLIFY_EDITS_STAY: bool = true;

/// The asset types of §24: simulation data is saved inside the Fusion
/// design asset through the `SimStudiesAssetType` registration (base
/// `Neutron3DAssetType`, default document type `FusionDocType`); a
/// standalone `SimCaseAssetType` is referenced by `SimTranslator` but
/// its declaration in the the common simulation layer manifest is commented out.
pub const DESIGN_ASSET_TYPE: &str = "FusionAssetType";
pub const STUDIES_ASSET_TYPE: &str = "SimStudiesAssetType";
pub const CASE_ASSET_TYPE: &str = "SimCaseAssetType";
pub const CASE_ASSET_TYPE_DECLARATION_COMMENTED_OUT: bool = true;

// ---------------------------------------------------------------------------
// §24 what is persisted and what is not
// ---------------------------------------------------------------------------

/// The setup-object members persisted, inferred from the object model
/// rather than from a serializer (U-29) (§24).
pub const PERSISTED_SETUP_OBJECT_MEMBERS: [&str; 4] = [
    "parameters",
    "names",
    "suppression state",
    "manual/automatic flags",
];

/// The study settings persisted (§24).
pub const PERSISTED_STUDY_SETTINGS: [&str; 4] = ["general", "mesh", "adaptive", "solve"];

/// The units defaults persisted (§24).
pub const PERSISTED_UNITS_DEFAULTS: &str = "SimDefaultUnits";

/// The generative data stored for generative studies and passed through
/// unchanged (§24.1).
pub const PERSISTED_GENERATIVE_DATA: [&str; 6] = [
    "objectives",
    "limits",
    "manufacturing setups",
    "study materials",
    "geometry roles",
    "obstacle offsets",
];

/// The result state and the result links persisted (§24).
pub const PERSISTED_RESULT_STATE: bool = true;
pub const PERSISTED_RESULT_LINKS: [&str; 2] = ["cloud", "local"];

/// What is not persisted (§24): `SolveDetails` is session only, the
/// futures are not stored, and precheck messages are recomputed.
pub const NOT_PERSISTED: [&str; 5] = [
    "SolveDetails",
    "MeshFuture",
    "SolveFuture",
    "CostFuture",
    "precheck messages",
];

/// Safety-factor thresholds: open (U-8) (§24).
pub const SAFETY_FACTOR_THRESHOLDS_OPEN: &str = "U-8";

// ---------------------------------------------------------------------------
// §24 undo
// ---------------------------------------------------------------------------

/// Most API mutations are one transaction each (§24).
pub const MOST_API_MUTATIONS_SINGLE_TRANSACTION: bool = true;

/// The operations documented as not undoable (§24); the
/// `GenerativeModel.deleteMe()` entry is an EXCLUDED reference.
pub const NOT_UNDOABLE: [&str; 3] = [
    "Study.deleteMe()",
    "GenerativeModel.deleteMe()",
    "future cancel()",
];

// ---------------------------------------------------------------------------
// §24 serialization
// ---------------------------------------------------------------------------

/// There is no Sim-specific entity serializer; the entities declare
/// their persisted members through the generic member-set mechanism
/// (§24, U-29 narrowed).
pub const NO_SIM_SPECIFIC_SERIALIZER: bool = true;
pub const MEMBER_SET_MECHANISM: &str = "member-set declaration(version, MemberSet*)";

/// The exported member-set-initializer counts per module (§24): 186 in
/// all. These are counts of exported functions.
pub const EXPORTED_MEMBER_SET_COUNTS: [(&str, usize); 7] = [
    ("the common simulation layer", 45),
    ("the base simulation layer", 22),
    ("the solver setup objects", 53),
    ("the structural attributes layer", 43),
    ("the thermal attributes layer", 10),
    ("the static stress layer", 8),
    ("the fluid layer", 5),
];
pub const EXPORTED_MEMBER_SET_TOTAL: usize = 186;

/// The named (exported or not) member-set-initializer functions the
/// decompiler output finds per module (§24); many are browser entries,
/// and their member lists also count.
pub const NAMED_MEMBER_SET_COUNTS: [(&str, usize); 7] = [
    ("the common simulation layer", 98),
    ("the base simulation layer", 25),
    ("the solver setup objects", 92),
    ("the structural attributes layer", 134),
    ("the thermal attributes layer", 22),
    ("the static stress layer", 20),
    ("the fluid layer", 16),
];

/// The `SimStudies` member list (§24 example): the default-name
/// counters of the name-index rules are saved with the document.
pub const SIM_STUDIES_MEMBERS: [&str; 16] = [
    "rStudies",
    "rActiveStudy",
    "rActiveModel",
    "rComparisons",
    "comparisons",
    "rSimReportData",
    "simCaseNameIndex",
    "simCaseNameIndexMap",
    "genCaseNameIndexMap",
    "globalSimCaseNameIndexMap",
    "localSimCaseNameIndexMaps",
    "simModelNameIndex",
    "genModelNameIndex",
    "workingModelNameIndexMap",
    "simValueKeys",
    "simHealthStatus",
];

/// The default-name counters are saved with the document (§24).
pub const DEFAULT_NAME_COUNTERS_SAVED: bool = true;

/// The `SimCase` member list (§24 example), among others.
pub const SIM_CASE_MEMBERS: [&str; 6] = [
    "simNameIndex",
    "lastChangeUuids",
    "linkedCases",
    "solveValidationStatus",
    "lastModelInferenceCheckResult",
    "wmMigrationRetainedSiblingsMap",
];

/// The report serializers (§24): report data also goes through its own
/// serializer classes; the blob layout is not traced and stays part of
/// U-29.
pub const REPORT_SERIALIZERS: [&str; 2] = ["the report serializer", "the report blob serializer"];
pub const REPORT_BLOB_METHODS: [&str; 2] = ["doLoad", "doSave"];
pub const REPORT_BLOB_LAYOUT_OPEN: &str = "U-29";

// ---------------------------------------------------------------------------
// §24.1 generative pass-through
// ---------------------------------------------------------------------------

/// Generative study data is pass-through only (§24.1): the entities do
/// not need to be interpreted beyond what the in-scope features need;
/// storing them as opaque members is enough.
pub const GENERATIVE_PASS_THROUGH: bool = true;

/// The simulation default-name search also counts the names of studies
/// on generative models stored in the file (§24.1, 4.4 rule 5).
pub const NAME_SEARCH_COUNTS_GENERATIVE_MODELS: bool = true;

/// `Studies.add` refuses `GenerativeStudyType` on a simulation model
/// (§24.1, 4.4 rule 2).
pub const STUDIES_ADD_REFUSES_GENERATIVE_ON_SIM_MODEL: bool = true;

/// Deleting or editing simulation studies leaves the stored generative
/// data and counters untouched; working-model updates of simulation
/// models do not touch generative working models (§24.1).
pub const GENERATIVE_DATA_UNTOUCHED_BY_SIM_EDITS: bool = true;

/// When the user changes design geometry that generative data
/// references, the stored references are kept as they are (no
/// generative re-resolve or health computation is built); what the
/// original does to them on save is part of U-32 (§24.1).
pub const GENERATIVE_REFERENCES_KEEP_AS_IS: bool = true;
pub const GENERATIVE_EDITS_OPEN: &str = "U-32";

/// The generative tests are round-trip only (§24.1).
pub const ROUND_TRIP_TESTS_ONLY: bool = true;

/// The exchange format is a second, separate format (U-26) (§24).
pub const EXCHANGE_FORMAT_OPEN: &str = "U-26";

// ---------------------------------------------------------------------------
// the codec primitives
// ---------------------------------------------------------------------------

/// The magic header every stream starts with.
const MAGIC: [u8; 5] = *b"CWSIM";
/// The only supported format version.
const FORMAT_VERSION: u32 = 1;

/// Builds the error a corrupt stream fails with (code 1).
fn corrupt(message: impl Into<String>) -> SimError {
    SimError::new(ErrorCode::Unexpected, message)
}

/// The stream writer: every integer is little-endian, every string is a
/// `u32` byte length followed by the UTF-8 bytes.
struct Writer {
    buf: Vec<u8>,
}

impl Writer {
    fn new() -> Self {
        Self { buf: Vec::new() }
    }

    fn bytes(&mut self, b: &[u8]) {
        self.buf.extend_from_slice(b);
    }

    fn u32(&mut self, v: u32) {
        self.buf.extend_from_slice(&v.to_le_bytes());
    }

    fn u64(&mut self, v: u64) {
        self.buf.extend_from_slice(&v.to_le_bytes());
    }

    fn i32(&mut self, v: i32) {
        self.buf.extend_from_slice(&v.to_le_bytes());
    }

    fn f64(&mut self, v: f64) {
        self.buf.extend_from_slice(&v.to_le_bytes());
    }

    fn boolean(&mut self, v: bool) {
        self.buf.push(u8::from(v));
    }

    fn str(&mut self, s: &str) {
        self.u32(s.len() as u32);
        self.bytes(s.as_bytes());
    }

    /// An `Option`: one presence byte, then the value when present.
    fn opt_f64(&mut self, v: Option<f64>) {
        self.boolean(v.is_some());
        if let Some(x) = v {
            self.f64(x);
        }
    }

    fn opt_u32(&mut self, v: Option<u32>) {
        self.boolean(v.is_some());
        if let Some(x) = v {
            self.u32(x);
        }
    }

    fn opt_u64(&mut self, v: Option<u64>) {
        self.boolean(v.is_some());
        if let Some(x) = v {
            self.u64(x);
        }
    }

    fn opt_i32(&mut self, v: Option<i32>) {
        self.boolean(v.is_some());
        if let Some(x) = v {
            self.i32(x);
        }
    }

    fn opt_str(&mut self, v: Option<&str>) {
        self.boolean(v.is_some());
        if let Some(s) = v {
            self.str(s);
        }
    }

    fn vec3(&mut self, v: Vector3) {
        self.f64(v.x);
        self.f64(v.y);
        self.f64(v.z);
    }

    fn opt_vec3(&mut self, v: Option<Vector3>) {
        self.boolean(v.is_some());
        if let Some(x) = v {
            self.vec3(x);
        }
    }

    fn axis_mask(&mut self, m: AxisMaskDefinition) {
        let [x, y, z] = m.flags();
        self.boolean(x);
        self.boolean(y);
        self.boolean(z);
    }

    fn optional_double(&mut self, o: &OptionalDouble) {
        self.opt_f64(o.value);
    }

    fn entity_ref(&mut self, r: EntityRef) {
        self.u32(r.body);
        self.u64(r.entity);
        self.i32(kind_code(r.kind));
    }

    fn entity_refs(&mut self, refs: &[EntityRef]) {
        self.u32(refs.len() as u32);
        for r in refs {
            self.entity_ref(*r);
        }
    }

    /// A `(u32, u32)` map entry counter followed by the entries.
    fn counter_map(&mut self, m: &BTreeMap<u32, u32>) {
        self.u32(m.len() as u32);
        for (k, v) in m {
            self.u32(*k);
            self.u32(*v);
        }
    }

    fn into_inner(self) -> Vec<u8> {
        self.buf
    }
}

/// The stream reader; every read past the end fails with a code-1 error.
struct Reader<'a> {
    data: &'a [u8],
    pos: usize,
}

impl<'a> Reader<'a> {
    fn new(data: &'a [u8]) -> Self {
        Self { data, pos: 0 }
    }

    fn take(&mut self, n: usize) -> Result<&'a [u8], SimError> {
        let end = self
            .pos
            .checked_add(n)
            .ok_or_else(|| corrupt("the stream position overflowed"))?;
        let slice = self
            .data
            .get(self.pos..end)
            .ok_or_else(|| corrupt("the stream ended before the expected data"))?;
        self.pos = end;
        Ok(slice)
    }

    fn u32(&mut self) -> Result<u32, SimError> {
        Ok(u32::from_le_bytes(self.take(4)?.try_into().unwrap()))
    }

    fn u64(&mut self) -> Result<u64, SimError> {
        Ok(u64::from_le_bytes(self.take(8)?.try_into().unwrap()))
    }

    fn i32(&mut self) -> Result<i32, SimError> {
        Ok(i32::from_le_bytes(self.take(4)?.try_into().unwrap()))
    }

    fn f64(&mut self) -> Result<f64, SimError> {
        Ok(f64::from_le_bytes(self.take(8)?.try_into().unwrap()))
    }

    fn boolean(&mut self) -> Result<bool, SimError> {
        Ok(self.take(1)?[0] != 0)
    }

    fn str(&mut self) -> Result<String, SimError> {
        let len = self.u32()? as usize;
        let bytes = self.take(len)?;
        String::from_utf8(bytes.to_vec())
            .map_err(|_| corrupt("the stream holds invalid UTF-8 text"))
    }

    fn opt_f64(&mut self) -> Result<Option<f64>, SimError> {
        if self.boolean()? {
            Ok(Some(self.f64()?))
        } else {
            Ok(None)
        }
    }

    fn opt_u32(&mut self) -> Result<Option<u32>, SimError> {
        if self.boolean()? {
            Ok(Some(self.u32()?))
        } else {
            Ok(None)
        }
    }

    fn opt_u64(&mut self) -> Result<Option<u64>, SimError> {
        if self.boolean()? {
            Ok(Some(self.u64()?))
        } else {
            Ok(None)
        }
    }

    fn opt_i32(&mut self) -> Result<Option<i32>, SimError> {
        if self.boolean()? {
            Ok(Some(self.i32()?))
        } else {
            Ok(None)
        }
    }

    fn opt_str(&mut self) -> Result<Option<String>, SimError> {
        if self.boolean()? {
            Ok(Some(self.str()?))
        } else {
            Ok(None)
        }
    }

    fn vec3(&mut self) -> Result<Vector3, SimError> {
        Ok(Vector3 {
            x: self.f64()?,
            y: self.f64()?,
            z: self.f64()?,
        })
    }

    fn opt_vec3(&mut self) -> Result<Option<Vector3>, SimError> {
        if self.boolean()? {
            Ok(Some(self.vec3()?))
        } else {
            Ok(None)
        }
    }

    fn axis_mask(&mut self) -> Result<AxisMaskDefinition, SimError> {
        Ok(AxisMaskDefinition::create(
            self.boolean()?,
            self.boolean()?,
            self.boolean()?,
        ))
    }

    fn optional_double(&mut self) -> Result<OptionalDouble, SimError> {
        Ok(match self.opt_f64()? {
            Some(v) => OptionalDouble::create_by_real(v),
            None => OptionalDouble::create(),
        })
    }

    fn entity_ref(&mut self) -> Result<EntityRef, SimError> {
        let body = self.u32()?;
        let entity = self.u64()?;
        let kind = kind_from_code(self.i32()?)?;
        Ok(EntityRef { body, entity, kind })
    }

    fn entity_refs(&mut self) -> Result<Vec<EntityRef>, SimError> {
        let count = self.u32()?;
        let mut refs = Vec::new();
        for _ in 0..count {
            refs.push(self.entity_ref()?);
        }
        Ok(refs)
    }

    fn counter_map(&mut self) -> Result<BTreeMap<u32, u32>, SimError> {
        let count = self.u32()?;
        let mut map = BTreeMap::new();
        for _ in 0..count {
            map.insert(self.u32()?, self.u32()?);
        }
        Ok(map)
    }

    /// Reads an enum value and rejects one the enum does not hold.
    fn enum_value<T>(&mut self, name: &str, from_api: fn(i32) -> Option<T>) -> Result<T, SimError> {
        let v = self.i32()?;
        from_api(v).ok_or_else(|| corrupt(format!("the stream holds an invalid {name} value")))
    }
}

/// The `EntityKind` discriminants the format stores (the enum order).
fn kind_code(kind: EntityKind) -> i32 {
    match kind {
        EntityKind::Face => 0,
        EntityKind::Edge => 1,
        EntityKind::Vertex => 2,
        EntityKind::Body => 3,
    }
}

fn kind_from_code(code: i32) -> Result<EntityKind, SimError> {
    match code {
        0 => Ok(EntityKind::Face),
        1 => Ok(EntityKind::Edge),
        2 => Ok(EntityKind::Vertex),
        3 => Ok(EntityKind::Body),
        _ => Err(corrupt("the stream holds an invalid EntityKind value")),
    }
}

// ---------------------------------------------------------------------------
// save
// ---------------------------------------------------------------------------

/// Encodes the document into the save stream (§24).
#[must_use]
pub fn save(sims: &Simulations) -> Vec<u8> {
    let mut w = Writer::new();
    w.bytes(&MAGIC);
    w.u32(FORMAT_VERSION);

    // The registry's body level; the finer entity tables re-resolve.
    w.u32(sims.registry.bodies.len() as u32);
    for body in &sims.registry.bodies {
        w.u32(*body);
    }
    w.u32(sims.registry.deleted_bodies.len() as u32);
    for body in &sims.registry.deleted_bodies {
        w.u32(*body);
    }
    w.u32(sims.registry.models.len() as u32);
    for (body, model) in &sims.registry.models {
        w.u32(*body);
        w.u32(*model);
    }

    // The studies, in creation order; deleted studies stay in place.
    w.u32(sims.studies.len() as u32);
    for study in &sims.studies {
        encode_study(&mut w, study);
    }

    // The document counters and the active selection.
    w.u64(sims.next_study_id);
    w.counter_map(&sims.sim_counters);
    w.u32(sims.generative_counter);
    w.opt_u32(sims.active_model);
    w.opt_u64(sims.active_study);

    // The document's default units (§14).
    w.i32(sims.units.system.api_value());
    w.opt_i32(sims.units.active_force_unit.map(|f| f.api_value()));

    w.into_inner()
}

fn encode_study(w: &mut Writer, s: &Study) {
    w.u64(s.id);
    w.i32(s.study_type.api_value());
    w.boolean(s.renamed);
    w.str(&s.name);
    w.u32(s.name_index);
    w.boolean(s.active);
    w.u32(s.model);
    w.boolean(s.deleted);

    // The state: the result and mesh states and the solve-run counter persist;
    // the precheck state, the precheck messages and the solve details do not.
    w.i32(s.state.result_state.api_value());
    w.i32(s.state.mesh_state.api_value());
    w.u64(s.state.last_solve_time);

    encode_load_cases(w, &s.load_cases, s.study_type);
    encode_settings(w, &s.settings);
    encode_contacts(w, &s.contacts);

    // Point masses: the collection exists only on supporting study types.
    match &s.point_masses {
        None => w.boolean(false),
        Some(pm) => {
            w.boolean(true);
            w.counter_map(&pm.name_counters);
            w.boolean(pm.deleted);
            w.boolean(pm.visible);
            w.u32(pm.items.len() as u32);
            for item in &pm.items {
                encode_point_mass(w, item);
            }
        }
    }

    encode_local_mesh_controls(w, &s.local_mesh_controls);
    encode_material_assignments(w, &s.material_assignments);

    // The safety-factor thresholds (§5.6).
    match &s.safety_factor_thresholds {
        None => w.boolean(false),
        Some(t) => {
            w.boolean(true);
            w.f64(t.lower_target());
            w.f64(t.upper_target());
        }
    }

    // Connectors: the collection exists only on supporting study types.
    match &s.connectors {
        None => w.boolean(false),
        Some(c) => {
            w.boolean(true);
            w.counter_map(&c.name_counters);
            w.boolean(c.deleted);
            w.u32(c.items.len() as u32);
            for item in &c.items {
                encode_connector(w, item);
            }
        }
    }
}

fn encode_load_cases(w: &mut Writer, lcs: &LoadCases, study_type: StudyTypes) {
    w.u64(lcs.next_id);
    w.u64(lcs.active.active_id);
    w.boolean(lcs.deleted);
    w.u32(lcs.items.len() as u32);
    for lc in &lcs.items {
        w.u64(lc.id);
        w.str(&lc.name);
        w.boolean(lc.suppressed);
        w.boolean(lc.visible);
        w.boolean(lc.deleted);

        // The constraints (no study type on the collection itself).
        w.u32(lc.constraints.items.len() as u32);
        for c in &lc.constraints.items {
            w.str(&c.name);
            w.i32(c.kind.api_value());
            w.entity_refs(&c.entities);
            w.boolean(c.suppressed);
            w.boolean(c.visible);
            w.boolean(c.deleted);
            w.axis_mask(c.constrained_translations);
            w.axis_mask(c.constrained_rotations);
            w.vec3(c.displacement);
            w.vec3(c.remote_position);
        }
        w.boolean(lc.constraints.visible);
        w.boolean(lc.constraints.deleted);

        // The loads (per-kind default-name counters persist).
        w.counter_map(&lc.loads.name_counters);
        w.boolean(lc.loads.visible);
        w.boolean(lc.loads.deleted);
        w.u32(lc.loads.items.len() as u32);
        for l in &lc.loads.items {
            w.str(&l.name);
            w.i32(l.kind.api_value());
            w.entity_refs(&l.entities);
            w.boolean(l.suppressed);
            w.boolean(l.visible);
            w.boolean(l.deleted);
            w.f64(l.value);
            match &l.definition {
                None => w.boolean(false),
                Some(d) => {
                    w.boolean(true);
                    w.i32(d.kind.api_value());
                    w.f64(d.magnitude);
                    w.opt_vec3(d.vector);
                    w.opt_vec3(d.angles);
                    w.boolean(d.reference.is_some());
                    if let Some(r) = d.reference {
                        w.entity_ref(r);
                    }
                }
            }
            w.opt_vec3(l.remote_position);
            w.boolean(l.is_load_per_entity);
            w.opt_vec3(l.acceleration);
            w.i32(l.direction_mode.api_value());
            w.opt_vec3(l.angular_velocity);
            w.opt_vec3(l.angular_acceleration);
            w.opt_vec3(l.axis_location);
            w.boolean(l.location_reference.is_some());
            if let Some(r) = l.location_reference {
                w.entity_ref(r);
            }
            w.boolean(l.direction_reference.is_some());
            if let Some(r) = l.direction_reference {
                w.entity_ref(r);
            }
            w.opt_f64(l.temperature);
            w.opt_f64(l.convection_coefficient);
            w.opt_f64(l.ambient_temperature);
            w.opt_f64(l.emissivity);
            w.opt_f64(l.heat_power);
            w.boolean(l.is_per_unit_volume);
            w.boolean(l.is_per_unit_area);
            w.boolean(l.is_simplify);
        }
        // `study_type` on the load-case collections is stamped from the study
        // on decode; the stream carries it once per load case only through the
        // study header, so nothing extra is written here.
        let _ = study_type;
    }
}

fn encode_settings(w: &mut Writer, s: &Settings) {
    // General settings.
    w.boolean(s.general.remove_rigid_body_modes);
    w.f64(s.general.contact_detection_tolerance);
    w.u32(s.general.dirty.len() as u32);
    for id in &s.general.dirty {
        w.u32(u32::from(*id));
    }

    // Mesh settings.
    w.i32(s.mesh.element_order_type.api_value());
    w.i32(s.mesh.element_size_determination_type.api_value());
    w.f64(s.mesh.model_based_element_size);
    w.f64(s.mesh.absolute_element_size);
    w.f64(s.mesh.min_element_size);
    w.boolean(s.mesh.is_creating_curved_mesh_elements);
    w.boolean(s.mesh.is_scaling_mesh_size_per_part);
    w.f64(s.mesh.max_turn_angle);
    w.f64(s.mesh.max_adjacent_mesh_size_ratio);
    w.f64(s.mesh.max_aspect_ratio);
    w.u32(s.mesh.dirty.len() as u32);
    for id in &s.mesh.dirty {
        w.u32(u32::from(*id));
    }

    // Adaptive-refinement settings.
    w.i32(s.adaptive.refinement_control.api_value());
    w.boolean(s.adaptive.refinement_auto_control);
    w.i32(s.adaptive.maximum_number_of_refinements);
    w.f64(s.adaptive.results_convergence_tolerance);
    w.f64(s.adaptive.stored_portion);
    w.i32(s.adaptive.results_for_baseline_accuracy.api_value());
    w.i32(s.adaptive.frequency_mode);
    w.i32(s.adaptive.mode_count);
    w.boolean(s.adaptive.mode_count_option_enabled);
    w.u32(s.adaptive.dirty.len() as u32);
    for id in &s.adaptive.dirty {
        w.u32(u32::from(*id));
    }

    // Solve settings are a unit struct: no members to write.
}

fn encode_contacts(w: &mut Writer, c: &Contacts) {
    w.boolean(c.auto_contacts_supported);
    w.i32(c.default_auto_contact_type.api_value());
    w.boolean(c.changed);
    w.u32(c.name_counter);
    w.u32(c.auto_connectors.len() as u32);
    for (a, b) in &c.auto_connectors {
        w.entity_ref(*a);
        w.entity_ref(*b);
    }
    w.u32(c.contacts.len() as u32);
    for contact in &c.contacts {
        w.str(&contact.name);
        w.i32(contact.kind.api_value());
        w.entity_refs(&contact.primary);
        w.entity_refs(&contact.secondary);
        w.boolean(contact.is_manual);
        w.boolean(contact.suppressed);
        w.boolean(contact.is_symmetric);
        w.boolean(contact.is_auto_max_activation_distance);
        w.opt_f64(contact.max_activation_distance);
        w.opt_f64(contact.coefficient_of_static_friction);
        w.opt_f64(contact.stiffness_factor);
        w.opt_f64(contact.thermal_conductance);
        w.opt_f64(contact.penetration_surface_offset);
        w.opt_f64(contact.max_allowable_penetration);
        w.opt_f64(contact.frictional_stiffness_for_stick);
        w.opt_f64(contact.max_radial_activation_distance);
        w.opt_f64(contact.max_normal_activation_distance);
        w.boolean(contact.deleted);
    }
    // The in-progress job flag is session state (§24) and is not written.
}

fn encode_point_mass(w: &mut Writer, pm: &PointMass) {
    w.i32(pm.kind.api_value());
    w.str(&pm.name);
    w.boolean(pm.suppressed);
    w.boolean(pm.visible);
    w.boolean(pm.deleted);
    w.entity_refs(&pm.entities);
    w.entity_refs(&pm.bodies);
    w.f64(pm.mass);
    w.boolean(pm.is_mass_overridden);
    w.boolean(pm.hide_source_bodies);
    w.i32(pm.position_type.api_value());
    w.boolean(pm.reference.is_some());
    if let Some(r) = pm.reference {
        w.entity_ref(r);
    }
    w.vec3(pm.offset);
}

fn encode_local_mesh_controls(w: &mut Writer, lmc: &LocalMeshControls) {
    w.u32(lmc.next_name);
    w.boolean(lmc.deleted);
    w.u32(lmc.items.len() as u32);
    for item in &lmc.items {
        w.i32(item.kind.api_value());
        w.str(&item.name);
        w.boolean(item.suppressed);
        w.boolean(item.deleted);
        w.entity_refs(&item.entities);
        w.i32(item.size_type.api_value());
        w.f64(item.mesh_size);
    }
}

fn encode_material_assignments(w: &mut Writer, ma: &MaterialAssignments) {
    w.boolean(ma.deleted);
    w.u32(ma.items.len() as u32);
    for item in &ma.items {
        w.u32(item.body);
        w.boolean(item.deleted);
        match &item.override_material {
            None => w.boolean(false),
            Some(m) => {
                w.boolean(true);
                w.str(&m.name);
                w.str(&m.category);
                w.f64(m.density);
                w.f64(m.youngs_modulus);
                w.f64(m.yield_strength);
                w.f64(m.ultimate_tensile_strength);
            }
        }
        w.i32(item.safety_factor_type.api_value());
    }
}

fn encode_connector(w: &mut Writer, c: &Connector) {
    w.i32(c.kind.api_value());
    w.str(&c.name);
    w.boolean(c.suppressed);
    w.boolean(c.visible);
    w.boolean(c.deleted);
    w.entity_refs(&c.entities);
    w.entity_refs(&c.anchor_points);
    w.entity_refs(&c.dependent_entities);
    w.i32(c.rigid_sub_type.api_value());
    w.axis_mask(c.fixed_translations);
    w.axis_mask(c.fixed_rotations);
    w.boolean(c.bolt_head_location.is_some());
    if let Some(r) = c.bolt_head_location {
        w.entity_ref(r);
    }
    w.boolean(c.nut_or_thread_location.is_some());
    if let Some(r) = c.nut_or_thread_location {
        w.entity_ref(r);
    }
    match &c.definition {
        None => w.boolean(false),
        Some(d) => {
            w.boolean(true);
            w.i32(d.sub_type.api_value());
            w.f64(d.diameter);
            w.optional_double(&d.head_washer_height);
            w.optional_double(&d.length);
            w.optional_double(&d.usable_thread_length);
            w.optional_double(&d.nut_washer_height);
        }
    }
    match &c.preload {
        None => w.boolean(false),
        Some(p) => {
            w.boolean(true);
            w.i32(p.preload_type.api_value());
            w.f64(p.preload_value);
            w.f64(p.torque_coefficient);
        }
    }
    w.opt_str(c.material_name.as_deref());
    match &c.custom_material {
        None => w.boolean(false),
        Some(CustomMaterial(a, b, c, d)) => {
            w.boolean(true);
            w.f64(*a);
            w.f64(*b);
            w.f64(*c);
            w.f64(*d);
        }
    }
    w.boolean(c.material_overridden);
}

// ---------------------------------------------------------------------------
// load
// ---------------------------------------------------------------------------

/// Decodes a save stream back into a document (§24). The session-only state
/// (solve details, futures, precheck, last error, in-progress flags) is reset;
/// a corrupt stream fails with a code-1 error.
pub fn load(bytes: &[u8]) -> Result<Simulations, SimError> {
    let mut r = Reader::new(bytes);
    if r.take(MAGIC.len())? != MAGIC {
        return Err(corrupt(
            "the stream does not start with the Simulations magic",
        ));
    }
    let version = r.u32()?;
    if version != FORMAT_VERSION {
        return Err(corrupt(format!(
            "the stream holds format version {version}; only {FORMAT_VERSION} is supported"
        )));
    }

    let mut sims = Simulations::new();

    // The registry's body level.
    let body_count = r.u32()?;
    for _ in 0..body_count {
        sims.registry.bodies.insert(r.u32()?);
    }
    let deleted_count = r.u32()?;
    for _ in 0..deleted_count {
        sims.registry.deleted_bodies.insert(r.u32()?);
    }
    let model_count = r.u32()?;
    for _ in 0..model_count {
        let body = r.u32()?;
        let model = r.u32()?;
        sims.registry.models.insert(body, model);
    }

    // The studies.
    let study_count = r.u32()?;
    for _ in 0..study_count {
        sims.studies.push(decode_study(&mut r)?);
    }

    sims.next_study_id = r.u64()?;
    sims.sim_counters = r.counter_map()?;
    sims.generative_counter = r.u32()?;
    sims.active_model = r.opt_u32()?;
    sims.active_study = r.opt_u64()?;

    // The units: the fields are set directly so a custom system with a stored
    // force unit survives verbatim.
    sims.units.system = SimulationUnitSystems::from_api(r.i32()?)
        .ok_or_else(|| corrupt("the stream holds an invalid SimulationUnitSystems value"))?;
    sims.units.active_force_unit = match r.opt_i32()? {
        None => None,
        Some(v) => Some(
            ForceUnits::from_api(v)
                .ok_or_else(|| corrupt("the stream holds an invalid ForceUnits value"))?,
        ),
    };

    Ok(sims)
}

fn decode_study(r: &mut Reader) -> Result<Study, SimError> {
    let id = r.u64()?;
    let study_type = r.enum_value("StudyTypes", StudyTypes::from_api)?;
    let renamed = r.boolean()?;
    let name = r.str()?;
    let name_index = r.u32()?;
    let active = r.boolean()?;
    let model = r.u32()?;
    let deleted = r.boolean()?;

    let result_state = r.enum_value("StudyResultStates", StudyResultStates::from_api)?;
    let mesh_state = r.enum_value("StudyMeshStates", StudyMeshStates::from_api)?;
    let last_solve_time = r.u64()?;

    let load_cases = decode_load_cases(r, study_type, model)?;
    let settings = decode_settings(r, study_type)?;
    let contacts = decode_contacts(r, study_type, model)?;

    let point_masses = if r.boolean()? {
        let mut pm = PointMasses::new(OwnerId::default(), model, study_type);
        pm.name_counters = r.counter_map()?;
        pm.deleted = r.boolean()?;
        pm.visible = r.boolean()?;
        let count = r.u32()?;
        for _ in 0..count {
            pm.items.push(decode_point_mass(r)?);
        }
        Some(pm)
    } else {
        None
    };

    let local_mesh_controls = decode_local_mesh_controls(r, study_type)?;
    let material_assignments = decode_material_assignments(r, study_type)?;

    let safety_factor_thresholds = if r.boolean()? {
        Some(SafetyFactorThresholds {
            lower_target: r.f64()?,
            upper_target: r.f64()?,
        })
    } else {
        None
    };

    let connectors = if r.boolean()? {
        let mut c = Connectors::new(OwnerId::default(), model);
        c.name_counters = r.counter_map()?;
        c.deleted = r.boolean()?;
        let count = r.u32()?;
        for _ in 0..count {
            c.items.push(decode_connector(r)?);
        }
        Some(c)
    } else {
        None
    };

    // A mesh job that was running is not a persisted state (§24).
    let mesh_state = if mesh_state == StudyMeshStates::MeshingMeshState {
        StudyMeshStates::NoMeshState
    } else {
        mesh_state
    };

    let mut study = Study {
        id,
        study_type,
        name,
        renamed,
        name_index,
        active,
        model,
        state: StudyState {
            result_state,
            mesh_state,
            precheck_state: PrecheckStates::UnknownPrecheckState,
            precheck_messages: Vec::new(),
            solve_details: None,
            last_solve_time,
        },
        load_cases,
        settings,
        contacts,
        point_masses,
        local_mesh_controls,
        material_assignments,
        safety_factor_thresholds,
        connectors,
        // The result mesh database starts fresh (§24: the mesh DB is not
        // persisted).
        mesh_db: MeshDb::new(),
        deleted,
    };

    // A deleted study keeps its deletion invariant: the deletion propagates to
    // every owned collection (§5.1 `mark_deleted`).
    if deleted {
        study.mark_deleted();
    }

    Ok(study)
}

fn decode_load_cases(
    r: &mut Reader,
    study_type: StudyTypes,
    model: u32,
) -> Result<LoadCases, SimError> {
    let mut lcs = LoadCases::new(OwnerId::default(), model, study_type);
    lcs.next_id = r.u64()?;
    lcs.active.active_id = r.u64()?;
    lcs.deleted = r.boolean()?;
    let count = r.u32()?;
    for _ in 0..count {
        lcs.items.push(decode_load_case(r, study_type, model)?);
    }
    Ok(lcs)
}

fn decode_load_case(
    r: &mut Reader,
    study_type: StudyTypes,
    model: u32,
) -> Result<LoadCase, SimError> {
    let id = r.u64()?;
    let name = r.str()?;
    let suppressed = r.boolean()?;
    let visible = r.boolean()?;
    let deleted = r.boolean()?;

    // The constraints.
    let mut constraints = Constraints::new(OwnerId::default(), model);
    let constraint_count = r.u32()?;
    for _ in 0..constraint_count {
        constraints.items.push(Constraint {
            name: r.str()?,
            kind: r.enum_value("ConstraintTypes", ConstraintTypes::from_api)?,
            entities: r.entity_refs()?,
            suppressed: r.boolean()?,
            visible: r.boolean()?,
            deleted: r.boolean()?,
            constrained_translations: r.axis_mask()?,
            constrained_rotations: r.axis_mask()?,
            displacement: r.vec3()?,
            remote_position: r.vec3()?,
        });
    }
    constraints.visible = r.boolean()?;
    constraints.deleted = r.boolean()?;

    // The loads.
    let mut loads = Loads::new(OwnerId::default(), model, study_type);
    loads.name_counters = r.counter_map()?;
    loads.visible = r.boolean()?;
    loads.deleted = r.boolean()?;
    let load_count = r.u32()?;
    for _ in 0..load_count {
        loads.items.push(decode_load(r)?);
    }

    Ok(LoadCase {
        id,
        name,
        owner: OwnerId::default(),
        model,
        study_type,
        constraints,
        loads,
        suppressed,
        visible,
        deleted,
    })
}

fn decode_load(r: &mut Reader) -> Result<Load, SimError> {
    Ok(Load {
        name: r.str()?,
        kind: r.enum_value("LoadTypes", LoadTypes::from_api)?,
        entities: r.entity_refs()?,
        suppressed: r.boolean()?,
        visible: r.boolean()?,
        deleted: r.boolean()?,
        value: r.f64()?,
        definition: if r.boolean()? {
            Some(VectorDefinition {
                kind: r.enum_value("VectorDefinitionTypes", VectorDefinitionTypes::from_api)?,
                magnitude: r.f64()?,
                vector: r.opt_vec3()?,
                angles: r.opt_vec3()?,
                reference: if r.boolean()? {
                    Some(r.entity_ref()?)
                } else {
                    None
                },
            })
        } else {
            None
        },
        remote_position: r.opt_vec3()?,
        is_load_per_entity: r.boolean()?,
        acceleration: r.opt_vec3()?,
        direction_mode: r.enum_value(
            "AngularGlobalDirectionModes",
            AngularGlobalDirectionModes::from_api,
        )?,
        angular_velocity: r.opt_vec3()?,
        angular_acceleration: r.opt_vec3()?,
        axis_location: r.opt_vec3()?,
        location_reference: if r.boolean()? {
            Some(r.entity_ref()?)
        } else {
            None
        },
        direction_reference: if r.boolean()? {
            Some(r.entity_ref()?)
        } else {
            None
        },
        temperature: r.opt_f64()?,
        convection_coefficient: r.opt_f64()?,
        ambient_temperature: r.opt_f64()?,
        emissivity: r.opt_f64()?,
        heat_power: r.opt_f64()?,
        is_per_unit_volume: r.boolean()?,
        is_per_unit_area: r.boolean()?,
        is_simplify: r.boolean()?,
    })
}

fn decode_settings(r: &mut Reader, study_type: StudyTypes) -> Result<Settings, SimError> {
    let mut settings = Settings::new(study_type);

    settings.general = GeneralSettings {
        remove_rigid_body_modes: r.boolean()?,
        contact_detection_tolerance: r.f64()?,
        study_type,
        dirty: BTreeSet::new(),
    };
    let general_count = r.u32()?;
    for _ in 0..general_count {
        settings.general.dirty.insert(r.u32()? as u8);
    }

    settings.mesh = MeshSettings {
        element_order_type: r.enum_value("ElementOrderTypes", ElementOrderTypes::from_api)?,
        element_size_determination_type: r.enum_value(
            "ElementSizeDeterminationTypes",
            ElementSizeDeterminationTypes::from_api,
        )?,
        model_based_element_size: r.f64()?,
        absolute_element_size: r.f64()?,
        min_element_size: r.f64()?,
        is_creating_curved_mesh_elements: r.boolean()?,
        is_scaling_mesh_size_per_part: r.boolean()?,
        max_turn_angle: r.f64()?,
        max_adjacent_mesh_size_ratio: r.f64()?,
        max_aspect_ratio: r.f64()?,
        study_type,
        dirty: BTreeSet::new(),
    };
    let mesh_count = r.u32()?;
    for _ in 0..mesh_count {
        settings.mesh.dirty.insert(r.u32()? as u8);
    }

    settings.adaptive = AdaptiveMeshRefinementSettings {
        refinement_control: r
            .enum_value("RefinementControlTypes", RefinementControlTypes::from_api)?,
        refinement_auto_control: r.boolean()?,
        maximum_number_of_refinements: r.i32()?,
        results_convergence_tolerance: r.f64()?,
        stored_portion: r.f64()?,
        results_for_baseline_accuracy: r.enum_value(
            "BaselineAccuracyResultTypes",
            BaselineAccuracyResultTypes::from_api,
        )?,
        frequency_mode: r.i32()?,
        mode_count: r.i32()?,
        mode_count_option_enabled: r.boolean()?,
        study_type,
        dirty: BTreeSet::new(),
    };
    let adaptive_count = r.u32()?;
    for _ in 0..adaptive_count {
        settings.adaptive.dirty.insert(r.u32()? as u8);
    }

    Ok(settings)
}

fn decode_contacts(
    r: &mut Reader,
    study_type: StudyTypes,
    model: u32,
) -> Result<Contacts, SimError> {
    let mut contacts = Contacts::new(
        OwnerId::default(),
        model,
        study_type,
        r.boolean()?,
        r.enum_value("ContactTypes", ContactTypes::from_api)?,
    );
    contacts.changed = r.boolean()?;
    contacts.name_counter = r.u32()?;
    let auto_connector_count = r.u32()?;
    for _ in 0..auto_connector_count {
        let a = r.entity_ref()?;
        let b = r.entity_ref()?;
        contacts.auto_connectors.push((a, b));
    }
    let count = r.u32()?;
    for _ in 0..count {
        contacts.contacts.push(Contact {
            name: r.str()?,
            kind: r.enum_value("ContactTypes", ContactTypes::from_api)?,
            primary: r.entity_refs()?,
            secondary: r.entity_refs()?,
            is_manual: r.boolean()?,
            suppressed: r.boolean()?,
            study_type,
            is_symmetric: r.boolean()?,
            is_auto_max_activation_distance: r.boolean()?,
            max_activation_distance: r.opt_f64()?,
            coefficient_of_static_friction: r.opt_f64()?,
            stiffness_factor: r.opt_f64()?,
            thermal_conductance: r.opt_f64()?,
            penetration_surface_offset: r.opt_f64()?,
            max_allowable_penetration: r.opt_f64()?,
            frictional_stiffness_for_stick: r.opt_f64()?,
            max_radial_activation_distance: r.opt_f64()?,
            max_normal_activation_distance: r.opt_f64()?,
            deleted: r.boolean()?,
        });
    }
    // The in-progress flag is session state and stays false.
    Ok(contacts)
}

fn decode_point_mass(r: &mut Reader) -> Result<PointMass, SimError> {
    Ok(PointMass {
        kind: r.enum_value("PointMassTypes", PointMassTypes::from_api)?,
        name: r.str()?,
        suppressed: r.boolean()?,
        visible: r.boolean()?,
        deleted: r.boolean()?,
        entities: r.entity_refs()?,
        bodies: r.entity_refs()?,
        mass: r.f64()?,
        is_mass_overridden: r.boolean()?,
        hide_source_bodies: r.boolean()?,
        position_type: r.enum_value("PointMassPositionTypes", PointMassPositionTypes::from_api)?,
        reference: if r.boolean()? {
            Some(r.entity_ref()?)
        } else {
            None
        },
        offset: r.vec3()?,
    })
}

fn decode_local_mesh_controls(
    r: &mut Reader,
    study_type: StudyTypes,
) -> Result<LocalMeshControls, SimError> {
    let mut lmc = LocalMeshControls::new(OwnerId::default(), study_type);
    lmc.next_name = r.u32()?;
    lmc.deleted = r.boolean()?;
    let count = r.u32()?;
    for _ in 0..count {
        lmc.items.push(LocalMeshControl {
            kind: r.enum_value("LocalMeshControlTypes", LocalMeshControlTypes::from_api)?,
            name: r.str()?,
            suppressed: r.boolean()?,
            deleted: r.boolean()?,
            entities: r.entity_refs()?,
            size_type: r.enum_value("LocalMeshSizeTypes", LocalMeshSizeTypes::from_api)?,
            mesh_size: r.f64()?,
        });
    }
    Ok(lmc)
}

fn decode_material_assignments(
    r: &mut Reader,
    study_type: StudyTypes,
) -> Result<MaterialAssignments, SimError> {
    let mut ma = MaterialAssignments {
        items: Vec::new(),
        study_type,
        deleted: r.boolean()?,
    };
    let count = r.u32()?;
    for _ in 0..count {
        let body = r.u32()?;
        let deleted = r.boolean()?;
        let override_material = if r.boolean()? {
            Some(Material {
                name: r.str()?,
                category: r.str()?,
                density: r.f64()?,
                youngs_modulus: r.f64()?,
                yield_strength: r.f64()?,
                ultimate_tensile_strength: r.f64()?,
            })
        } else {
            None
        };
        let safety_factor_type = r.enum_value("SafetyFactorTypes", SafetyFactorTypes::from_api)?;
        ma.items.push(MaterialAssignment {
            body,
            study_type,
            deleted,
            override_material,
            safety_factor_type,
        });
    }
    Ok(ma)
}

fn decode_connector(r: &mut Reader) -> Result<Connector, SimError> {
    Ok(Connector {
        kind: r.enum_value("ConnectorTypes", ConnectorTypes::from_api)?,
        name: r.str()?,
        suppressed: r.boolean()?,
        visible: r.boolean()?,
        deleted: r.boolean()?,
        entities: r.entity_refs()?,
        anchor_points: r.entity_refs()?,
        dependent_entities: r.entity_refs()?,
        rigid_sub_type: r.enum_value("RigidConnectorTypes", RigidConnectorTypes::from_api)?,
        fixed_translations: r.axis_mask()?,
        fixed_rotations: r.axis_mask()?,
        bolt_head_location: if r.boolean()? {
            Some(r.entity_ref()?)
        } else {
            None
        },
        nut_or_thread_location: if r.boolean()? {
            Some(r.entity_ref()?)
        } else {
            None
        },
        definition: if r.boolean()? {
            Some(BoltConnectorDefinition {
                sub_type: r.enum_value("BoltConnectorSubTypes", BoltConnectorSubTypes::from_api)?,
                diameter: r.f64()?,
                head_washer_height: r.optional_double()?,
                length: r.optional_double()?,
                usable_thread_length: r.optional_double()?,
                nut_washer_height: r.optional_double()?,
            })
        } else {
            None
        },
        preload: if r.boolean()? {
            Some(PreloadDefinition {
                preload_type: r.enum_value("BoltPreloadTypes", BoltPreloadTypes::from_api)?,
                preload_value: r.f64()?,
                torque_coefficient: r.f64()?,
            })
        } else {
            None
        },
        material_name: r.opt_str()?,
        custom_material: if r.boolean()? {
            Some(CustomMaterial(r.f64()?, r.f64()?, r.f64()?, r.f64()?))
        } else {
            None
        },
        material_overridden: r.boolean()?,
    })
}

// ---------------------------------------------------------------------------
// file wrappers
// ---------------------------------------------------------------------------

/// Writes the document's save stream to `path`.
pub fn save_to_file(sims: &Simulations, path: impl AsRef<Path>) -> io::Result<()> {
    fs::write(path, save(sims))
}

/// Reads the file at `path` and decodes it; an IO failure fails with code 5
/// (`OperationFailed`) carrying the OS message, a corrupt stream with the
/// codec error.
pub fn load_from_file(path: impl AsRef<Path>) -> Result<Simulations, SimError> {
    let path = path.as_ref();
    let bytes = fs::read(path).map_err(|e| {
        SimError::new(
            ErrorCode::OperationFailed,
            format!("cannot read {}: {e}", path.display()),
        )
    })?;
    load(&bytes)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::document::Studies;
    use crate::enums::SolveDetailsMessageSeverities;
    use crate::reference::{EdgeCurve, EntityRegistry, FaceSurface};
    use crate::study::{PrecheckMessage, SolveDetails, SolveDetailsMessage};

    /// The fixture's simulation model.
    const MODEL: u32 = 7;

    /// Builds a rich but valid document entirely through the real API: two
    /// bodies on one model, a static stress study with a load case carrying a
    /// fixed constraint, a force load with a vector definition and two
    /// gravity loads, a bonded contact, a manual point mass, a local mesh
    /// control, a material override, a bolt connector, marked settings and
    /// session state (precheck, solve details, last error, job flag).
    fn rich_document() -> Simulations {
        let mut registry = EntityRegistry::new();
        let b0 = registry.add_body_in_model(MODEL);
        let b1 = registry.add_body_in_model(MODEL);
        // The bolt head geometry: a circular edge shared by a planar and a
        // cylindrical face.
        let head = registry
            .add_edge_with_curve(b0, EdgeCurve::Circular)
            .unwrap();
        let planar = registry
            .add_face_with_surface(b0, FaceSurface::Planar)
            .unwrap();
        let shaft = registry
            .add_face_with_surface(b0, FaceSurface::Cylindrical)
            .unwrap();
        registry.link_edge_face(head, planar);
        registry.link_edge_face(head, shaft);
        let other_face = registry
            .add_face_with_surface(b1, FaceSurface::Planar)
            .unwrap();

        let mut sims = Simulations::new();
        // An empty name takes the default-name counter path.
        Studies::model(MODEL)
            .add(StudyTypes::LinearStaticStressStudyType, "", &mut sims)
            .unwrap();
        // The study was created before the geometry existed; install the
        // registry now.
        sims.registry = registry;

        let study = sims.studies.first_mut().unwrap();
        study.run_precheck(
            PrecheckStates::ReadyToSolvePrecheckState,
            vec![PrecheckMessage::new(
                crate::enums::PrecheckMessageSeverities::WarningPrecheckMessageSeverity,
                "a warning",
                Vec::new(),
            )],
        );
        study.set_solve_details(SolveDetails::new(
            "solve run",
            vec![SolveDetailsMessage::new(
                SolveDetailsMessageSeverities::LogSolveDetailsMessageSeverity,
                "finished",
            )],
        ));
        sims.last_error
            .record(SimError::new(ErrorCode::InternalValidation, "stale"));

        let Study {
            load_cases,
            settings,
            contacts,
            point_masses,
            local_mesh_controls,
            material_assignments,
            connectors,
            state,
            ..
        } = study;

        // Session state that must reset on load.
        state.result_state = StudyResultStates::UpToDateResultState;
        contacts.note_job_in_progress(true);

        // The load case: a fixed constraint, a force load with a vector
        // definition and two gravity loads (the default-name counter path).
        load_cases.add("Case 1", &sims.registry).unwrap();
        let lc = load_cases.items.last_mut().unwrap();
        let constraint = lc
            .constraints_mut()
            .create_fixed_constraint_input(vec![planar], None);
        lc.constraints_mut()
            .add(Some(&constraint), &sims.registry)
            .unwrap();

        let force = VectorDefinition::create_by_vector(Vector3::new(1.0, -2.0, 0.5)).unwrap();
        let force_input = lc
            .loads_mut()
            .create_force_load_input(vec![other_face], force);
        lc.loads_mut()
            .add(force_input.as_ref(), &sims.registry)
            .unwrap();
        let gravity = Vector3::new(0.0, 0.0, -9.81);
        for _ in 0..2 {
            let input = lc.loads_mut().create_gravity_load_input(gravity);
            lc.loads_mut().add(input.as_ref(), &sims.registry).unwrap();
        }

        // The contact between the two bodies' planar faces.
        let mut contact_input = contacts.create_bonded_contact_input(true, None);
        contact_input
            .set_primary_entities(vec![planar], &sims.registry)
            .unwrap();
        contact_input
            .set_secondary_entities(vec![other_face], &sims.registry)
            .unwrap();
        contacts.add(&contact_input, &sims.registry).unwrap();

        // The manual point mass on the planar face; the override flag is
        // marked through its setter so the round-trip carries a true value.
        let pm = point_masses.as_mut().unwrap();
        let pm_input = pm.create_manual_point_mass_input(vec![planar], 2.5);
        pm.add(pm_input.as_ref(), &sims.registry, load_cases)
            .unwrap();
        assert!(pm.items[0].set_is_mass_overridden(true).unwrap());

        // The local mesh control.
        let lmc = local_mesh_controls;
        let lmc_input = lmc
            .create_by_entities_local_mesh_control_input(
                vec![planar],
                0.5,
                LocalMeshSizeTypes::AbsoluteSizeType,
            )
            .unwrap();
        lmc.add(Some(&lmc_input), &sims.registry).unwrap();

        // The material override on body 0; the study was created before the
        // bodies existed, so the assignments resync first.
        material_assignments.sync(&sims.registry);
        let override_material = Material::new(
            "Custom Steel".to_string(),
            "Steel".to_string(),
            7.85e-3,
            2.0e9,
            2.5e6,
            4.0e6,
        );
        let assignment = material_assignments
            .items_mut()
            .iter_mut()
            .find(|a| a.body == b0)
            .unwrap();
        assignment
            .assign_material(Some(&override_material))
            .unwrap();

        // The bolt connector: the head is the circular edge, the nut the
        // planar face.
        let conn = connectors.as_mut().unwrap();
        let definition =
            BoltConnectorDefinition::create_bolt_with_nut_subtype(0.5, None, None).unwrap();
        let bolt_input = conn.create_bolt_connector_input(head, planar, Some(definition));
        conn.add(bolt_input.as_ref(), &sims.registry).unwrap();

        // The settings: mark fields dirty through the setters.
        settings
            .general
            .set_contact_detection_tolerance(0.5)
            .unwrap();
        settings.mesh.set_model_based_element_size(0.05).unwrap();
        settings
            .adaptive
            .set_refinement_control(RefinementControlTypes::MediumRefinementControlType)
            .unwrap();

        // The active study and the units; the Imperial system carries the
        // pound force unit with it.
        Studies::model(MODEL).activate(&mut sims, 0).unwrap();
        sims.units.set_unit_system(1).unwrap();

        sims
    }

    /// A full round-trip preserves every persisted member (§24): the
    /// registry's body level, the study with all its collections, the
    /// settings including the dirty sets, the counters, the active selection
    /// and the units; the session-only state resets.
    #[test]
    fn round_trip_preserves_the_document() {
        let sims = rich_document();
        let original = &sims.studies[0];
        let loaded = load(&save(&sims)).unwrap();

        // The registry's body level.
        assert_eq!(loaded.registry.bodies, sims.registry.bodies);
        assert_eq!(loaded.registry.models, sims.registry.models);
        assert!(loaded.registry.deleted_bodies.is_empty());

        // The study header and state.
        assert_eq!(loaded.studies.len(), 1);
        let s = &loaded.studies[0];
        assert_eq!(s.id(), original.id());
        assert_eq!(s.study_type(), StudyTypes::LinearStaticStressStudyType);
        assert_eq!(s.name(), original.name());
        assert_eq!(s.name_index, original.name_index);
        assert!(s.active);
        assert_eq!(s.model, MODEL);
        assert_eq!(s.state.result_state, StudyResultStates::UpToDateResultState);
        assert_eq!(s.state.mesh_state, original.state.mesh_state);
        // The session-only state resets (§24).
        assert_eq!(s.state.precheck_state, PrecheckStates::UnknownPrecheckState);
        assert!(s.state.precheck_messages.is_empty());
        assert!(s.state.solve_details.is_none());

        // The load cases: the study's auto-created default case (with its
        // default gravity load) and the explicit one.
        assert_eq!(s.load_cases.items.len(), 2);
        let default_lc = &s.load_cases.items[0];
        assert_eq!(default_lc.name, "LoadCase1");
        assert_eq!(default_lc.loads.items.len(), 1);
        assert_eq!(default_lc.loads.items[0].kind, LoadTypes::GravityLoadType);

        let lc = s
            .load_cases
            .items
            .iter()
            .find(|lc| lc.name == "Case 1")
            .unwrap();
        assert_eq!(lc.constraints.items.len(), 1);
        let c = &lc.constraints.items[0];
        assert_eq!(c.kind, ConstraintTypes::FixedConstraintType);
        assert_eq!(c.entities.len(), 1);
        assert!(c.constrained_translations.is_constrained_x());
        assert!(c.constrained_translations.is_constrained_y());
        assert!(c.constrained_translations.is_constrained_z());

        // "Case 1" carries its own default gravity load first, then the force
        // load with its vector definition and the two added gravity loads;
        // the names come from the persisted per-kind counter.
        assert_eq!(lc.loads.items.len(), 4);
        assert_eq!(lc.loads.items[0].name, "Gravity1");
        assert_eq!(lc.loads.items[0].kind, LoadTypes::GravityLoadType);
        let force = &lc.loads.items[1];
        assert_eq!(force.kind, LoadTypes::ForceLoadType);
        let d = force.definition.as_ref().unwrap();
        assert_eq!(d.kind, VectorDefinitionTypes::VectorVectorDefinitionType);
        assert_eq!(d.vector, Some(Vector3::new(1.0, -2.0, 0.5)));
        assert_eq!(lc.loads.items[2].name, "Gravity2");
        assert_eq!(lc.loads.items[3].name, "Gravity3");
        assert_eq!(
            lc.loads
                .name_counters
                .get(&(LoadTypes::GravityLoadType as u32)),
            Some(&3)
        );

        // The contact.
        assert_eq!(s.contacts.contacts.len(), 1);
        let ct = &s.contacts.contacts[0];
        assert_eq!(ct.kind, ContactTypes::BondedContactType);
        assert!(ct.is_symmetric);
        assert_eq!(ct.primary.len(), 1);
        assert_eq!(ct.secondary.len(), 1);
        assert!(!s.contacts.job_in_progress);

        // The point mass.
        let pm = s.point_masses.as_ref().unwrap();
        assert_eq!(pm.items.len(), 1);
        assert_eq!(
            pm.items[0].name().unwrap(),
            original.point_masses.as_ref().unwrap().items[0]
                .name()
                .unwrap()
        );
        assert_eq!(pm.items[0].mass, 2.5);
        assert!(pm.items[0].is_mass_overridden);

        // The local mesh control.
        let lmc = &s.local_mesh_controls;
        assert_eq!(lmc.items.len(), 1);
        assert_eq!(lmc.items[0].mesh_size, 0.5);
        assert_eq!(lmc.items[0].size_type, LocalMeshSizeTypes::AbsoluteSizeType);
        assert_eq!(lmc.next_name, original.local_mesh_controls.next_name);

        // The material override.
        let ma = &s.material_assignments;
        assert_eq!(ma.items.len(), 2);
        let overridden = ma
            .items
            .iter()
            .find(|a| a.override_material.is_some())
            .unwrap();
        let m = overridden.override_material.as_ref().unwrap();
        assert_eq!(m.name(), "Custom Steel");
        assert_eq!(m.density, 7.85e-3);
        assert_eq!(m.youngs_modulus, 2.0e9);

        // The bolt connector.
        let conn = s.connectors.as_ref().unwrap();
        assert_eq!(conn.items.len(), 1);
        let cn = &conn.items[0];
        assert_eq!(cn.kind, ConnectorTypes::BoltConnectorType);
        let def = cn.definition.as_ref().unwrap();
        assert_eq!(def.sub_type(), BoltConnectorSubTypes::BoltWithNutSubType);
        assert_eq!(def.diameter(), 0.5);
        assert!(cn.bolt_head_location.is_some());
        assert!(cn.nut_or_thread_location.is_some());

        // The settings including the dirty sets.
        assert_eq!(s.settings.general.contact_detection_tolerance, 0.5);
        assert_eq!(
            s.settings.general.dirty_fields().collect::<Vec<_>>(),
            original.settings.general.dirty_fields().collect::<Vec<_>>()
        );
        assert_eq!(s.settings.mesh.model_based_element_size, 0.05);
        assert_eq!(
            s.settings.mesh.dirty_fields().collect::<Vec<_>>(),
            original.settings.mesh.dirty_fields().collect::<Vec<_>>()
        );
        assert_eq!(
            s.settings.adaptive.refinement_control,
            RefinementControlTypes::MediumRefinementControlType
        );
        assert_eq!(
            s.settings.adaptive.dirty_fields().collect::<Vec<_>>(),
            original
                .settings
                .adaptive
                .dirty_fields()
                .collect::<Vec<_>>()
        );

        // The counters, the active selection and the units.
        assert_eq!(loaded.next_study_id, sims.next_study_id);
        assert_eq!(loaded.sim_counters, sims.sim_counters);
        assert_eq!(loaded.generative_counter, sims.generative_counter);
        assert_eq!(loaded.active_study, sims.active_study);
        assert_eq!(loaded.active_model, sims.active_model);
        assert_eq!(
            loaded.units.system,
            SimulationUnitSystems::ImperialUnitSystem
        );
        assert_eq!(
            loaded.units.active_force_unit,
            Some(ForceUnits::PoundForceUnit)
        );
        assert!(loaded.last_error.get().is_none());
    }

    /// Encoding is deterministic and the decoder is faithful: saving the
    /// reloaded document produces the exact same bytes.
    #[test]
    fn double_round_trip_is_byte_identical() {
        let sims = rich_document();
        let bytes = save(&sims);
        let loaded = load(&bytes).unwrap();
        assert_eq!(save(&loaded), bytes);
    }

    /// A mesh job that was running is not a persisted state: the mesh state
    /// normalizes to no mesh on load.
    #[test]
    fn meshing_state_normalizes_on_load() {
        let mut sims = rich_document();
        sims.studies[0].state.mesh_state = StudyMeshStates::MeshingMeshState;
        let loaded = load(&save(&sims)).unwrap();
        assert_eq!(
            loaded.studies[0].state.mesh_state,
            StudyMeshStates::NoMeshState
        );
    }

    /// Deleted studies survive the round-trip in place, and every call on
    /// them still fails with code 4.
    #[test]
    fn deleted_studies_survive_with_code_4_failures() {
        let mut sims = rich_document();
        Studies::model(MODEL)
            .add(StudyTypes::LinearStaticStressStudyType, "Second", &mut sims)
            .unwrap();
        Studies::model(MODEL).delete_me(&mut sims, 1).unwrap();

        let mut loaded = load(&save(&sims)).unwrap();
        assert_eq!(loaded.studies.len(), 2);
        assert!(!loaded.studies[0].is_deleted());
        assert!(loaded.studies[1].is_deleted());
        assert_eq!(loaded.studies[1].name(), "Second");

        let err = loaded.studies[1].set_name("Renamed").unwrap_err();
        assert_eq!(err.code(), ErrorCode::UnderlyingObjectDeleted);
    }

    /// Generative studies are pass-through (§24.1): they round-trip unchanged
    /// and the generative counter is never reused by simulation studies.
    #[test]
    fn generative_pass_through_and_counter() {
        let mut sims = rich_document();
        sims.generative_counter = 5;
        let generative = Study::new(
            42,
            StudyTypes::GenerativeStudyType,
            Some("Gen 1".to_string()),
            0,
            OwnerId::default(),
            8,
            &sims.registry,
        )
        .unwrap();
        sims.push_study(generative);

        let mut loaded = load(&save(&sims)).unwrap();
        assert_eq!(loaded.generative_counter, 5);
        assert_eq!(loaded.studies.len(), 2);
        let g = &loaded.studies[1];
        assert_eq!(g.id(), 42);
        assert_eq!(g.study_type(), StudyTypes::GenerativeStudyType);
        assert_eq!(g.name(), "Gen 1");
        assert!(!g.is_deleted());

        // Adding a simulation study leaves the generative counter untouched.
        Studies::model(MODEL)
            .add(StudyTypes::LinearStaticStressStudyType, "", &mut loaded)
            .unwrap();
        assert_eq!(loaded.generative_counter, 5);
    }

    /// The default-name counters continue after a reload: the gravity load
    /// names, the local mesh control names and the study default numbers all
    /// pick up where they left off.
    #[test]
    fn name_counters_continue_after_reload() {
        let sims = rich_document();
        let lmc_next_name = sims.studies[0].local_mesh_controls.next_name;
        let first_study_name = sims.studies[0].name().to_string();
        let mut loaded = load(&save(&sims)).unwrap();

        // A gravity load added after the reload continues "Case 1"'s
        // per-kind counter (its default gravity, the force and the two added
        // gravity loads used Gravity1..Gravity3).
        let lc = loaded.studies[0]
            .load_cases
            .items
            .iter_mut()
            .find(|lc| lc.name == "Case 1")
            .unwrap();
        let loads = lc.loads_mut();
        let input = loads.create_gravity_load_input(Vector3::new(0.0, 0.0, -9.81));
        let g4 = loads.add(input.as_ref(), &loaded.registry).unwrap();
        assert_eq!(g4.name, "Gravity4");

        // A local mesh control continues the collection's name counter.
        let lmc = &mut loaded.studies[0].local_mesh_controls;
        let first_name = lmc.items[0].name().unwrap().to_string();
        let body = loaded.registry.add_body_in_model(MODEL);
        let face = loaded
            .registry
            .add_face_with_surface(body, FaceSurface::Planar)
            .unwrap();
        let input = lmc
            .create_by_entities_local_mesh_control_input(
                vec![face],
                1.0,
                LocalMeshSizeTypes::AbsoluteSizeType,
            )
            .unwrap();
        lmc.add(Some(&input), &loaded.registry).unwrap();
        assert_eq!(lmc.items.len(), 2);
        assert_ne!(lmc.items[1].name().unwrap(), first_name);
        assert_eq!(lmc.next_name, lmc_next_name + 1);

        // A default-named study continues the per-model simulation counter.
        Studies::model(MODEL)
            .add(StudyTypes::LinearStaticStressStudyType, "", &mut loaded)
            .unwrap();
        let last = loaded.studies.last().unwrap();
        assert_eq!(last.name_index, 2);
        assert_ne!(last.name(), first_study_name);
    }

    /// Corrupt input fails with the code-1 error and never panics: wrong
    /// magic, wrong version, an enum value the enum does not hold, every
    /// truncation of a valid stream and random garbage.
    #[test]
    fn corrupt_streams_fail_cleanly() {
        let bytes = save(&rich_document());

        // Wrong magic.
        let mut bad = bytes.clone();
        bad[0] = b'X';
        assert_eq!(load(&bad).unwrap_err().code(), ErrorCode::Unexpected);

        // Wrong version.
        let mut bad = bytes.clone();
        bad[5..9].copy_from_slice(&2u32.to_le_bytes());
        assert_eq!(load(&bad).unwrap_err().code(), ErrorCode::Unexpected);

        // An enum value the enum does not hold: a hand-built stream whose
        // only study carries an unknown study type.
        let mut w = Vec::new();
        w.extend_from_slice(b"CWSIM");
        w.extend_from_slice(&1u32.to_le_bytes());
        w.extend_from_slice(&0u32.to_le_bytes()); // bodies
        w.extend_from_slice(&0u32.to_le_bytes()); // deleted bodies
        w.extend_from_slice(&0u32.to_le_bytes()); // model map
        w.extend_from_slice(&1u32.to_le_bytes()); // one study
        w.extend_from_slice(&0u64.to_le_bytes()); // id
        w.extend_from_slice(&99i32.to_le_bytes()); // invalid study type
        let err = load(&w).unwrap_err();
        assert_eq!(err.code(), ErrorCode::Unexpected);

        // Every truncation fails cleanly; nothing panics.
        for n in 0..bytes.len() {
            let _ = load(&bytes[..n]);
        }

        // Random garbage.
        let err = load(b"this is not a simulations stream").unwrap_err();
        assert_eq!(err.code(), ErrorCode::Unexpected);
    }

    static SCRATCH_SEQ: std::sync::atomic::AtomicU32 = std::sync::atomic::AtomicU32::new(0);

    /// A unique scratch directory under the temp dir for the file tests.
    fn scratch_dir(tag: &str) -> std::path::PathBuf {
        use std::sync::atomic::Ordering;
        let mut dir = std::env::temp_dir();
        dir.push(format!(
            "cw-simulation-persist-{}-{}-{}",
            tag,
            std::process::id(),
            SCRATCH_SEQ.fetch_add(1, Ordering::Relaxed)
        ));
        std::fs::create_dir_all(&dir).unwrap();
        dir
    }

    /// The file wrappers: a saved document reloads from disk byte-identically
    /// and a missing file fails with code 5.
    #[test]
    fn file_round_trip() {
        let dir = scratch_dir("file");
        let path = dir.join("studies.cwsim");
        let sims = rich_document();
        save_to_file(&sims, &path).unwrap();

        let loaded = load_from_file(&path).unwrap();
        assert_eq!(save(&loaded), save(&sims));

        let err = load_from_file(dir.join("missing.cwsim")).unwrap_err();
        assert_eq!(err.code(), ErrorCode::OperationFailed);

        std::fs::remove_dir_all(&dir).unwrap();
    }
}
