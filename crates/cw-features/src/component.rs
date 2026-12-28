//! The component aggregate: one store owning the feature arena, the extent arena, the
//! parameter registry, the per-class default-name counters and the timeline marker/slots.
//!
//! Extents reference their feature by id (and features reference extents by id) so the
//! two arenas never hold `Rc` cycles: [`Feature::extent`] / [`ExtentDefinition::parent_feature`]
//! are plain ids, resolved through the component.
//!
//! ## Timeline-marker model for `add` (U-GEN1 resolved)
//!
//! The component's timeline is a list of timeline nodes ([`TimelineNode`]): features and
//! non-feature objects (a sketch, an origin, …) all occupy timeline slots. A parametric
//! feature is created **at the timeline marker**: `add` inserts its node at the marker's
//! index, the slots of every node at or after the insertion shift with it, and the
//! marker keeps its index — so the new node is the node immediately after the marker
//! and the nodes it passed stay behind it (finding 1). Enumeration is independent of
//! the timeline order: two extrudes enumerate in creation order even after a timeline
//! reorder (the fixture saw indices 3 then 2). The arena therefore keeps allocation
//! (creation) order; a timeline reorder only changes nodes' timeline positions and
//! the marker, never the enumeration.
//!
//! The rollback edit gate (§1.6) passes only the node **immediately after** the marker
//! ([`RollBackState::RolledBack`]); a node behind the marker is the distinct
//! [`RollBackState::PastMarker`] and fails the gate until `rollTo` moves the marker to
//! it.

use std::collections::{HashMap, HashSet};
use std::sync::atomic::{AtomicU64, Ordering};

use cw_topology::BodyId;
use cw_units::UnitContext;

use crate::assembly::{OccurrenceId, ProxyHandle, ProxyResult};
use crate::base_feature::BaseFeatureState;
use crate::boundary_fill::BoundaryFillState;
use crate::chamfer::ChamferState;
use crate::circular_pattern::CircularPatternState;
use crate::combine::CombineState;
use crate::compute::Computed;
use crate::copy_paste::{CopyPasteState, CutPasteState};
use crate::custom_feature::CustomFeatureState;
use crate::delete_face::DeleteFaceState;
use crate::derive::DeriveState;
use crate::direct_edit::{
    OffsetFacesState, RemoveItem, RemoveState, ReplaceFaceState, ReverseNormalState,
};
use crate::draft::DraftState;
use crate::emboss::EmbossState;
use crate::error::{FeatureError, call_member};
use crate::extend::ExtendState;
use crate::extent::{ExtentDefinition, ExtentId};
use crate::extrude::{ExtrudeState, ProfileGeometry, ProfileId};
use crate::feature::{ExtentBindings, ExtentRole, Feature, FeatureClass, FeatureId};
use crate::fillet::FilletState;
use crate::form::FormState;
use crate::hole::HoleState;
use crate::loft::LoftState;
use crate::mirror::MirrorState;
use crate::r#move::MoveState;
use crate::offset::OffsetState;
use crate::parameter::{ParamId, ParameterRegistry};
use crate::patch::PatchState;
use crate::path_pattern::PathPatternState;
use crate::pipe::PipeState;
use crate::rectangular_pattern::RectangularPatternState;
use crate::rollback::RollBackState;
use crate::split::{SplitBodyState, SplitFaceState};
use crate::stitch::StitchState;
use crate::surface_delete_face::SurfaceDeleteFaceState;
use crate::sweep::SweepState;
use crate::thicken::ThickenState;
use crate::thread::ThreadState;
use crate::trim::TrimState;
use crate::unstitch::UnstitchState;
use crate::untrim::UntrimState;
use crate::volumetric::{VolumetricCustomState, VolumetricModelState, VolumetricModelToMeshState};
use crate::web::WebState;

/// Process-wide component id allocator (finding 2): component ids are unique across
/// components, so every owner-qualified handle names exactly one component. Ids start
/// at 1 — 0 is the sentinel owner for handles built outside a component.
static NEXT_COMPONENT_ID: AtomicU64 = AtomicU64::new(1);

/// Process-wide design id allocator (A–L §18, CF-164): every component carries
/// one design identity (the crate models a flat scope: a component stands in for
/// the design that owns it). The derive family compares the source design against
/// it at `createInput` (a design cannot derive from itself). Ids start at 1, like
/// component ids — there is no null sentinel: a missing source design is the
/// `Option<DesignId>` `None` of the derive input, not a design id.
static NEXT_DESIGN_ID: AtomicU64 = AtomicU64::new(1);

/// A design identity (A–L §18): the scope a derive can read entities from.
/// Opaque; unique process-wide (CF-164, the flat scope model — the real
/// Design -> RootComponent -> Component hierarchy is not modelled).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct DesignId(u64);

impl DesignId {
    /// The raw value (test and diagnostic use).
    #[must_use]
    pub const fn index(self) -> u64 {
        self.0
    }
}

/// A component, addressed by this id (§3.1: a component is the owning scope of
/// features, extents and parameters). Every handle the component allocates carries
/// this id, and the component's accessors reject handles from any other component —
/// a handle cannot silently resolve against a different component's arena
/// (finding 2: owner-qualified handles).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct ComponentId(pub(crate) u64);

impl ComponentId {
    /// The sentinel owner for handles built outside a component: test fixtures and
    /// the generic collection patterns. No real component is ever allocated this id
    /// (process-wide ids start at 1).
    pub const NULL: ComponentId = ComponentId(0);

    /// The raw process-wide id.
    #[inline]
    #[must_use]
    pub const fn index(self) -> u64 {
        self.0
    }
}

/// The handle index for a store of this length (finding 14): the index is the length
/// itself, widened to the u64 the handles carry — checked, so a store too large for a
/// u64 handle reports exhaustion instead of truncating and reissuing an existing index.
pub(crate) fn arena_index(len: usize) -> u64 {
    u64::try_from(len)
        .unwrap_or_else(|_| panic!("arena index exhausted: {len} entries exceed a u64 handle"))
}

/// The next value of a running-number counter (finding 14): checked, so an exhausted
/// counter reports exhaustion before the counter is written instead of wrapping and
/// reissuing a name or number.
/// The display preferences a new component writes parameter expressions with: three
/// general decimals, one angular decimal, trailing zeros hidden down to two decimals, and
/// scientific notation on with a three-decimal mantissa.
fn default_display_settings() -> cw_units::DisplaySettings {
    cw_units::DisplaySettings {
        general_precision: 3,
        angular_precision: 1,
        minimum_precision: 2,
        hide_trailing_zeros: true,
        scientific_notation: true,
        scientific_precision: 3,
        ..cw_units::DisplaySettings::default()
    }
}

pub(crate) fn counter_next(current: u64, what: &str) -> u64 {
    current
        .checked_add(1)
        .unwrap_or_else(|| panic!("{what} counter exhausted"))
}

/// A node of the component's timeline (§1.2): the timeline enumerates timeline objects
/// in timeline order — independent of the creation-order arena — and features hold
/// their timeline position into it. Non-feature objects (a sketch, an origin, …)
/// occupy timeline slots too: an insert at the marker counts every node, and the
/// positions of the nodes after an inserted one shift with it (finding 1).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TimelineNode {
    /// A feature node, by feature id.
    Feature(FeatureId),
    /// A non-feature timeline object, by kind. The foundation models no other node
    /// objects yet; the kind string records what occupies the slot.
    Other(&'static str),
}

/// A component: the owning scope of features, extents and parameters (§3.1
/// `parentComponent`).
#[derive(Debug)]
pub struct Component {
    /// This component's process-wide id (finding 2): every handle it allocates carries
    /// it, and its accessors reject handles from any other component.
    id: ComponentId,
    /// This component's design identity (A-L §18, CF-164): the scope the derive
    /// family compares its source design against at `createInput` (a design cannot
    /// derive from itself). Unique process-wide; the flat scope model stands in for
    /// the real Design -> RootComponent -> Component hierarchy.
    design_id: DesignId,
    /// The BRep bodies of this component's topology arena (§3.5 resolution scope):
    /// registered by the topology layer when a body asset is created and unregistered
    /// when it is deleted. A body handle resolves in this component only while it is
    /// registered here; the table lives and dies with the component.
    bodies: HashSet<BodyId>,
    /// The geometry of registered bodies (M-Z §9: the sketch-driven computes
    /// read it): a temporary B-Rep body per registered body handle. A body
    /// registered without geometry keeps the handle-only model of the other
    /// families.
    body_geometries: HashMap<BodyId, cw_brep::BRepBody>,
    /// The bodies each body-editing feature left as its result, in result
    /// order (the edited body first, then the bodies it created).
    result_bodies: HashMap<FeatureId, Vec<BodyId>>,
    /// The bodies a body-editing feature read at its timeline position.
    feature_inputs: HashMap<FeatureId, crate::body_ops::InputSnapshot>,
    /// The plane normal of the sketch each registered sketch curve lies in.
    sketch_curve_normals: HashMap<crate::loft::SketchCurveId, cw_math::Vector3>,
    /// The bodies a feature placed in the new component it created, with
    /// that component's occurrence.
    new_component_results: HashMap<FeatureId, (crate::assembly::OccurrenceId, Vec<BodyId>)>,
    /// The geometry of construction planes the geometry layer registered: the
    /// to-entity extents terminate on them.
    plane_geometries: HashMap<crate::extent::PlaneId, cw_geom::Plane>,
    /// The geometry of construction axes the geometry layer registered: a
    /// pattern direction along an axis reads it.
    axis_geometries: HashMap<crate::sweep::ConstructionAxisId, cw_geom::InfiniteLine3D>,
    /// The registered sketch curve geometry, in model space.
    sketch_curve_geometries: HashMap<crate::loft::SketchCurveId, cw_geom::Curve3D>,
    /// The registered sketch point positions, in model space.
    sketch_point_positions: HashMap<crate::loft::SketchPointId, cw_math::Point3>,
    /// The sketch points at the two ends of an open sketch curve.
    sketch_curve_ends: HashMap<
        crate::loft::SketchCurveId,
        (crate::loft::SketchPointId, crate::loft::SketchPointId),
    >,
    /// The coincident-constraint groups of sketch points: each point maps to
    /// the point that names its group.
    coincident_groups: HashMap<crate::loft::SketchPointId, crate::loft::SketchPointId>,
    /// The registered construction point positions.
    construction_point_positions: HashMap<crate::loft::ConstructionPointId, cw_math::Point3>,
    /// The plane normals of sketches the sketch layer registered: a hole on a sketch
    /// point drills against its sketch's normal.
    sketch_normals: HashMap<crate::hole::SketchRef, cw_math::Vector3>,
    /// The stored states of the sketch-driven families (M-Z §9.1-§9.5),
    /// indexed by [`FeatureId`]; `None` for other features, deleted ones and
    /// direct features (§6.3 state pattern).
    sketch_driven_states: Vec<Option<crate::sketch_driven::SketchDrivenState>>,
    /// The mesh bodies of this component (raw handles, CF-165), with the same
    /// registration lifecycle as `bodies`.
    mesh_bodies: HashSet<u64>,
    /// The volumetric models of this component (raw handles, CF-165): registered by the
    /// volume layer when a model asset is created and unregistered when it is deleted.
    volumetric_models: HashSet<u64>,
    /// The feature arena, in **creation order** (U-GEN1: enumeration is by creation
    /// order even after a timeline reorder). `None` marks a deleted feature: a list slot
    /// with no live feature (code 2 in the collection pattern).
    features: Vec<Option<Feature>>,
    /// The extent arena; extents are referenced by id from features.
    extents: Vec<ExtentDefinition>,
    /// The component-scoped parameter registry (monotonic `d1, d2, ...` allocator).
    params: ParameterRegistry,
    /// Per-class running-number counters for the default names (§23.3): `Extrude1`,
    /// `Extrude2`, ... Only `Extrude1` is confirmed (U-NM2); the rest are provisional
    /// strings registered in `UNCERTAIN.md`. Wide (u64) and checked on allocation
    /// (finding 14): an exhausted counter reports instead of wrapping.
    class_counters: [u64; FeatureClass::COUNT],
    /// The running numbers of the default names a class picks by its input
    /// (a Remove of a body or of an occurrence), one per name.
    label_counters: HashMap<&'static str, u64>,
    /// The names in use, for the unique-name helper on `add` and rename.
    taken_names: HashSet<String>,
    /// The classes of deleted features: a stale handle still knows what it pointed at.
    deleted_classes: HashMap<FeatureId, FeatureClass>,
    /// Whether this component has a timeline (a parametric design). A direct design has
    /// none: its features carry no timeline object and `isParametric` is false.
    parametric: bool,
    /// The document units real input values are written in when they become parameter
    /// expressions.
    document_units: UnitContext,
    /// The display preferences (precision) of those expressions.
    display_settings: cw_units::DisplaySettings,
    /// The timeline node list (§1.2), in timeline order: features and non-feature
    /// objects alike. A feature's `timeline_slot` indexes into this list; the order is
    /// independent of the creation-order arena. Empty on a direct design.
    timeline: Vec<TimelineNode>,
    /// The timeline marker: `Some(m)` means the marker sits before timeline node `m`,
    /// so node `m` is the node **immediately after** the marker and passes the rollback
    /// edit gate; nodes after it are behind the marker ([`RollBackState::PastMarker`],
    /// finding 1). `None` means no rollback is active (the marker is at the end).
    marker: Option<usize>,
    /// Creation-sequence counter (monotonic, per component).
    next_creation_seq: u64,
    /// The undo labels of executed requests, in order (the rename request's label is of
    /// the form `Rename "old" to "new"`, §3.1). The compute layer consumes them; the harness
    /// reads them.
    undo_log: Vec<String>,
    /// The profile geometries of the extrude family (§5), indexed by [`ProfileId`]:
    /// `createInput` resolves its profile reference through this table.
    profiles: Vec<ProfileGeometry>,
    /// The stored extrude state (§5.3), indexed by [`FeatureId`]; `None` for features that
    /// are not extrudes or that have been deleted.
    extrude_states: Vec<Option<ExtrudeState>>,
    /// The stored hole state (§6.3), indexed by [`FeatureId`]; `None` for features that
    /// are not holes or that have been deleted.
    hole_states: Vec<Option<HoleState>>,
    /// The stored fillet state (§7.5), indexed by [`FeatureId`]; `None` for features
    /// that are not fillets or that have been deleted.
    fillet_states: Vec<Option<FilletState>>,
    /// The stored chamfer state (§8.5), indexed by [`FeatureId`]; `None` for features
    /// that are not chamfers or that have been deleted.
    chamfer_states: Vec<Option<ChamferState>>,
    /// The stored thread state (§14.3), indexed by [`FeatureId`]: a tapped hole's hidden
    /// thread (no timeline node) and standalone thread features. `None` for features that
    /// are not threads or that have been deleted.
    thread_states: Vec<Option<ThreadState>>,
    /// The stored loft state (A-L §14.6), indexed by [`FeatureId`]; `None` for features
    /// that are not lofts or that have been deleted.
    loft_states: Vec<Option<LoftState>>,
    /// The stored boundary fill state (A-L §15.4), indexed by [`FeatureId`]; `None` for
    /// features that are not boundary fills or that have been deleted.
    boundary_fill_states: Vec<Option<BoundaryFillState>>,
    /// The stored pipe state (M-Z §7.3), indexed by [`FeatureId`]; `None` for features
    /// that are not pipes or that have been deleted.
    pipe_states: Vec<Option<PipeState>>,
    /// The stored sweep state (M-Z §12.1), indexed by [`FeatureId`]; `None` for
    /// features that are not sweeps or that have been deleted.
    sweep_states: Vec<Option<SweepState>>,
    /// The stored SplitBody state (M-Z §10.2), indexed by [`FeatureId`]; `None`
    /// for features that are not SplitBody features or that have been deleted.
    split_body_states: Vec<Option<SplitBodyState>>,
    /// The stored SplitFace state (M-Z §10.3), indexed by [`FeatureId`]; `None`
    /// for features that are not SplitFace features or that have been deleted.
    split_face_states: Vec<Option<SplitFaceState>>,
    /// The stored combine state (A-L §10), indexed by [`FeatureId`]; `None` for
    /// features that are not combines or that have been deleted. A combine
    /// feature never exists on a direct design (A-L §10), so every direct
    /// design holds `None` everywhere.
    combine_states: Vec<Option<CombineState>>,
    /// The stored circular-pattern state (A-L §9), indexed by [`FeatureId`];
    /// `None` for features that are not circular patterns or that have been
    /// deleted. Stored on parametric designs only (§6.3 state pattern).
    circular_pattern_states: Vec<Option<CircularPatternState>>,
    /// The stored draft state (A-L §11), indexed by [`FeatureId`]; `None` for
    /// features that are not drafts or that have been deleted. Stored on
    /// parametric designs only (§6.3 state pattern).
    draft_states: Vec<Option<DraftState>>,
    /// The stored emboss state (A-L §12), indexed by [`FeatureId`]; `None` for
    /// features that are not embosses or that have been deleted. Stored on
    /// parametric designs only (§6.3 state pattern).
    emboss_states: Vec<Option<EmbossState>>,
    /// The stored extend state (A-L §13), indexed by [`FeatureId`]; `None` for
    /// features that are not extends or that have been deleted. Stored on
    /// parametric designs only (§6.3 state pattern).
    extend_states: Vec<Option<ExtendState>>,
    /// The stored mirror state (M-Z §4.1), indexed by [`FeatureId`]; `None`
    /// for features that are not mirrors or that have been deleted. Stored on
    /// parametric designs only (§6.3 state pattern).
    mirror_states: Vec<Option<MirrorState>>,
    /// The stored path pattern state (M-Z §4.4), indexed by [`FeatureId`];
    /// `None` for features that are not path patterns or that have been
    /// deleted. Stored on parametric designs only (§6.3 state pattern).
    path_pattern_states: Vec<Option<PathPatternState>>,
    /// The stored rectangular pattern state (M-Z §4.5), indexed by
    /// [`FeatureId`]; `None` for features that are not rectangular patterns or
    /// that have been deleted. Stored on parametric designs only (§6.3 state
    /// pattern).
    rectangular_pattern_states: Vec<Option<RectangularPatternState>>,
    /// The stored move state (M-Z §4.2), indexed by [`FeatureId`]; `None` for
    /// features that are not moves or that have been deleted. Stored on
    /// parametric designs only (§6.3 state pattern).
    move_states: Vec<Option<MoveState>>,
    /// The stored offset state (M-Z §5.1), indexed by [`FeatureId`]; `None` for
    /// features that are not offsets or that have been deleted. Stored on
    /// parametric designs only (§6.3 state pattern).
    offset_states: Vec<Option<OffsetState>>,
    /// The stored patch state (M-Z §5.2), indexed by [`FeatureId`]; `None` for
    /// features that are not patches or that have been deleted. Stored on
    /// parametric designs only (§6.3 state pattern).
    patch_states: Vec<Option<PatchState>>,
    /// The stored stitch state (M-Z §11.1), indexed by [`FeatureId`]; `None`
    /// for features that are not stitches or that have been deleted. Stored on
    /// parametric designs only (§6.3 state pattern).
    stitch_states: Vec<Option<StitchState>>,
    /// The stored thicken state (M-Z §11.3), indexed by [`FeatureId`]; `None`
    /// for features that are not thickens or that have been deleted. Stored on
    /// parametric designs only (§6.3 state pattern).
    thicken_states: Vec<Option<ThickenState>>,
    /// The stored surface delete face state (M-Z §11.2), indexed by
    /// [`FeatureId`]; `None` for features that are not surface delete faces
    /// or that have been deleted. Stored on parametric designs only (§6.3
    /// state pattern).
    surface_delete_face_states: Vec<Option<SurfaceDeleteFaceState>>,
    /// The stored delete face state (A-L §20), indexed by [`FeatureId`];
    /// `None` for features that are not delete faces or that have been
    /// deleted. Stored on parametric designs only (§6.3 state pattern).
    delete_face_states: Vec<Option<DeleteFaceState>>,
    /// The stored copy/paste body state (A-L §19), indexed by [`FeatureId`];
    /// `None` for features that are not copy/paste bodies or that have been
    /// deleted. Stored on parametric designs only (§6.3 state pattern).
    copy_paste_states: Vec<Option<CopyPasteState>>,
    /// The stored cut/paste body state (A-L §19), indexed by [`FeatureId`];
    /// `None` for features that are not cut/paste bodies or that have been
    /// deleted. Stored on parametric designs only (§6.3 state pattern).
    cut_paste_states: Vec<Option<CutPasteState>>,
    /// The stored derive state (A-L §18), indexed by [`FeatureId`]; `None`
    /// for features that are not derives or that have been deleted. Stored on
    /// parametric designs only (§6.3 state pattern).
    derive_states: Vec<Option<DeriveState>>,
    /// The stored base feature state (A-L §16), indexed by [`FeatureId`]; `None`
    /// for features that are not base features or that have been deleted. Stored
    /// on parametric designs only (§6.3 state pattern).
    base_feature_states: Vec<Option<BaseFeatureState>>,
    /// The stored form state (A-L §17), indexed by [`FeatureId`]; `None` for
    /// features that are not form features or that have been deleted. Stored on
    /// parametric designs only (§6.3 state pattern).
    form_states: Vec<Option<FormState>>,
    /// The stored custom feature state (A-L §22), indexed by [`FeatureId`];
    /// `None` for features that are not custom features or that have been
    /// deleted. Stored on parametric designs only (§6.3 state pattern).
    custom_states: Vec<Option<CustomFeatureState>>,
    /// The per-definition running number for custom-feature instance names
    /// (A-L §22.2): each registered definition counts its own instances, and
    /// the instance name is the definition's current default name plus the
    /// number (`Gear1`, `Gear2`, ... for a default name of `Gear`). Keyed by
    /// definition id, so a renamed definition keeps its series. Wide (u64) and
    /// checked on increment (finding 14).
    /// The stored trim state (M-Z §17.1), indexed by [`FeatureId`]; `None`
    /// for features that are not trims or that have been deleted. Stored on
    /// parametric designs only (§6.3 state pattern).
    trim_states: Vec<Option<TrimState>>,
    /// The stored unstitch state (M-Z §17.2), indexed by [`FeatureId`];
    /// `None` for features that are not unstitches or that have been
    /// deleted. Stored on parametric designs only (§6.3 state pattern).
    unstitch_states: Vec<Option<UnstitchState>>,
    /// The stored untrim state (M-Z §17.3), indexed by [`FeatureId`]; `None`
    /// for features that are not untrims or that have been deleted. Stored
    /// on parametric designs only (§6.3 state pattern).
    untrim_states: Vec<Option<UntrimState>>,
    /// The stored web state (M-Z §20), indexed by [`FeatureId`]; `None`
    /// for features that are not webs or that have been deleted. Stored on
    /// parametric designs only (§6.3 state pattern).
    web_states: Vec<Option<WebState>>,
    /// The per-feature volumetric states (M-Z §19): parallel to the feature
    /// arena, `None` for features that are not volumetric models, for direct
    /// features (§6.3 state pattern) and for deleted ones.
    volumetric_model_states: Vec<Option<VolumetricModelState>>,
    /// The per-feature volumetric custom states (M-Z §19): same shape as
    /// `volumetric_model_states` (custom features are parametric-only, so the
    /// `None` slots are the deleted and pre-wiring ones).
    volumetric_custom_states: Vec<Option<VolumetricCustomState>>,
    /// The per-feature to-mesh states (M-Z §19): parallel to the feature
    /// arena, `None` for features that are not to-mesh features, for direct
    /// features (§6.3 state pattern) and for deleted ones.
    volumetric_model_to_mesh_states: Vec<Option<VolumetricModelToMeshState>>,
    /// The per-feature OffsetFaces states (M-Z §3.2): parallel to the feature
    /// arena, `None` for features that are not offset-faces, for direct
    /// features (§6.3 state pattern) and for deleted ones.
    offset_faces_states: Vec<Option<OffsetFacesState>>,
    /// The per-feature ReplaceFace states (M-Z §3.3): same shape as
    /// `offset_faces_states`.
    replace_face_states: Vec<Option<ReplaceFaceState>>,
    /// The per-feature ReverseNormal states (M-Z §3.4): same shape as
    /// `offset_faces_states`.
    reverse_normal_states: Vec<Option<ReverseNormalState>>,
    /// The per-feature Remove states (M-Z §3.5): same shape as
    /// `offset_faces_states` (Remove never reaches a direct design, so the
    /// direct-feature `None` slots are the deleted and pre-wiring ones).
    remove_states: Vec<Option<RemoveState>>,
    /// The settled compute results of the extrude family, indexed by [`FeatureId`];
    /// `None` until the compute layer has run for that feature.
    computed: Vec<Option<Computed>>,
    /// The number of assembly occurrences allocated by this component (finding 9: the
    /// foundation models no assembly object yet, so the component is the occurrence
    /// scope in reach). Occurrences are allocated, never reused. Wide (u64) and checked
    /// on allocation (finding 14).
    occurrences_allocated: u64,
}

impl Component {
    /// A parametric component (with a timeline).
    #[must_use]
    pub fn new() -> Self {
        let id = ComponentId(NEXT_COMPONENT_ID.fetch_add(1, Ordering::Relaxed));
        Self {
            id,
            design_id: DesignId(NEXT_DESIGN_ID.fetch_add(1, Ordering::Relaxed)),
            bodies: HashSet::new(),
            body_geometries: HashMap::new(),
            result_bodies: HashMap::new(),
            feature_inputs: HashMap::new(),
            sketch_curve_normals: HashMap::new(),
            new_component_results: HashMap::new(),
            plane_geometries: HashMap::new(),
            axis_geometries: HashMap::new(),
            sketch_curve_geometries: HashMap::new(),
            sketch_point_positions: HashMap::new(),
            sketch_curve_ends: HashMap::new(),
            coincident_groups: HashMap::new(),
            construction_point_positions: HashMap::new(),
            sketch_normals: HashMap::new(),
            sketch_driven_states: Vec::new(),
            mesh_bodies: HashSet::new(),
            volumetric_models: HashSet::new(),
            features: Vec::new(),
            extents: Vec::new(),
            params: ParameterRegistry::new(id),
            class_counters: [0; FeatureClass::COUNT],
            label_counters: HashMap::new(),
            taken_names: HashSet::new(),
            deleted_classes: HashMap::new(),
            parametric: true,
            document_units: UnitContext::for_system(cw_units::UnitSystem::CentimeterGram),
            display_settings: default_display_settings(),
            timeline: Vec::new(),
            marker: None,
            next_creation_seq: 1,
            undo_log: Vec::new(),
            profiles: Vec::new(),
            extrude_states: Vec::new(),
            hole_states: Vec::new(),
            fillet_states: Vec::new(),
            chamfer_states: Vec::new(),
            loft_states: Vec::new(),
            boundary_fill_states: Vec::new(),
            pipe_states: Vec::new(),
            sweep_states: Vec::new(),
            split_body_states: Vec::new(),
            split_face_states: Vec::new(),
            combine_states: Vec::new(),
            circular_pattern_states: Vec::new(),
            draft_states: Vec::new(),
            emboss_states: Vec::new(),
            extend_states: Vec::new(),
            mirror_states: Vec::new(),
            path_pattern_states: Vec::new(),
            rectangular_pattern_states: Vec::new(),
            move_states: Vec::new(),
            offset_states: Vec::new(),
            patch_states: Vec::new(),
            stitch_states: Vec::new(),
            thicken_states: Vec::new(),
            surface_delete_face_states: Vec::new(),
            delete_face_states: Vec::new(),
            copy_paste_states: Vec::new(),
            cut_paste_states: Vec::new(),
            derive_states: Vec::new(),
            base_feature_states: Vec::new(),
            form_states: Vec::new(),
            custom_states: Vec::new(),
            thread_states: Vec::new(),
            trim_states: Vec::new(),
            unstitch_states: Vec::new(),
            untrim_states: Vec::new(),
            web_states: Vec::new(),
            volumetric_model_states: Vec::new(),
            volumetric_custom_states: Vec::new(),
            volumetric_model_to_mesh_states: Vec::new(),
            offset_faces_states: Vec::new(),
            replace_face_states: Vec::new(),
            reverse_normal_states: Vec::new(),
            remove_states: Vec::new(),
            computed: Vec::new(),
            occurrences_allocated: 0,
        }
    }

    /// A direct component (no timeline): features get no timeline object, `isParametric`
    /// is false and `timelineObject` is null (§3.1).
    #[must_use]
    pub fn new_direct() -> Self {
        Self {
            parametric: false,
            ..Self::new()
        }
    }

    /// This component's process-wide id (finding 2): handles it allocates carry it and
    /// its accessors reject foreign handles.
    #[inline]
    #[must_use]
    pub const fn id(&self) -> ComponentId {
        self.id
    }

    // ---------------------------------------------------------------------
    // add (§3.3, timeline-marker model)
    // ---------------------------------------------------------------------

    /// Adds a feature of `class` at the timeline marker: allocates the next creation
    /// sequence number, gives it the default name (the class's display value plus the
    /// per-class running number, §23.3) and allocates the class's initial parameters in
    /// the fixed source order (§24.6).
    ///
    /// The initial parameter expressions are placeholders (`"0"`); the compute layer sets
    /// the real values. The name allocation is the settled path: `Extrude1` confirmed
    /// (U-NM2); the display strings of the other classes are provisional
    /// (`UNCERTAIN.md`).
    pub fn add_feature(&mut self, class: FeatureClass) -> FeatureId {
        self.add_feature_with_roles(class, class.initial_parameter_roles())
    }

    /// Adds a feature of `class` with an explicit parameter-role list (§24.6 source
    /// order). The extrude family allocates its roles per the settled shape: a thin
    /// extrude gets `Side1WallThickness`, `AlongDistance`, `TaperAngle` (U-EX5), the
    /// generic path the class's initial roles.
    pub fn add_feature_with_roles(
        &mut self,
        class: FeatureClass,
        roles: &[&'static str],
    ) -> FeatureId {
        self.add_feature_impl(class, roles, true, None)
    }

    /// Adds a feature of `class` **without a timeline node** (§14.3: the hole-owned
    /// thread is not in the timeline because the hole feature represents it). The
    /// feature is otherwise a full feature — it gets the default name, the creation
    /// sequence number and the role parameters of `roles` (the `"0"` placeholder
    /// expressions, §24.6) — but it carries no timeline slot, so it is not a
    /// parametric feature (`is_parametric` false, the roll-back gate always fails) and
    /// it never appears in the timeline. Direct designs use this path as well.
    pub fn add_feature_without_timeline(
        &mut self,
        class: FeatureClass,
        roles: &[&'static str],
    ) -> FeatureId {
        self.add_feature_impl(class, roles, false, None)
    }

    /// Adds a feature named `label` plus the class's running number instead of
    /// the class's default-name key (§22.2: a custom-feature instance takes
    /// its definition's default name; the number is the one counter every
    /// custom feature shares, and the name is used as built, never made
    /// unique).
    pub(crate) fn add_feature_with_label(
        &mut self,
        class: FeatureClass,
        roles: &[&'static str],
        with_timeline: bool,
        label: &str,
    ) -> FeatureId {
        self.add_feature_impl(class, roles, with_timeline, Some(label))
    }

    /// Adds a feature named `label` plus that name's own running number: a
    /// class whose default name depends on its input keeps one counter per
    /// name (a Remove names `RemoveBody1` and `RemoveInstance1`).
    pub(crate) fn add_feature_with_counted_label(
        &mut self,
        class: FeatureClass,
        roles: &[&'static str],
        with_timeline: bool,
        label: &'static str,
    ) -> FeatureId {
        let next = counter_next(self.label_counters.get(label).copied().unwrap_or(0), label);
        self.label_counters.insert(label, next);
        let id = self.add_feature_impl(class, roles, with_timeline, Some(label));
        self.set_created_name(id, &format!("{label}{next}"));
        id
    }

    /// Whether the topology layer has registered any body here: once it has,
    /// a body handle it never registered names nothing.
    #[must_use]
    pub(crate) fn knows_bodies(&self) -> bool {
        !self.bodies.is_empty()
    }

    /// The name the next feature of `class` would take (its default name with
    /// the next running number), without taking it.
    pub(crate) fn next_feature_name(&self, class: FeatureClass) -> String {
        let counter = counter_next(self.class_counters[class.index()], class.default_name());
        crate::feature::unique_name(
            &format!("{}{counter}", class.default_name()),
            &self.taken_names,
        )
    }

    /// The failure of a compute that runs as part of an `add`: code 3 with
    /// the text `<feature name> / Compute Failed // <key> - <message>`, the
    /// name the feature would have taken.
    pub(crate) fn compute_failed(
        &self,
        class: FeatureClass,
        key: &str,
        message: &str,
    ) -> FeatureError {
        FeatureError::RequestFailedRuntime(format!(
            "{} / Compute Failed // {key} - {message}",
            self.next_feature_name(class)
        ))
    }

    /// The shared add body: name allocation, optional timeline node, parameter
    /// allocation in the §24.6 source order and the feature record.
    fn add_feature_impl(
        &mut self,
        class: FeatureClass,
        roles: &[&'static str],
        with_timeline: bool,
        label: Option<&str>,
    ) -> FeatureId {
        // The default name: the label + the per-class running number (finding 14:
        // the counter is checked, so exhaustion reports before it is written). The
        // class's display value is the label unless one is given (§22.2 custom-feature
        // instances), and a given label's name is used as built.
        let class_slot = class.index();
        self.class_counters[class_slot] =
            counter_next(self.class_counters[class_slot], class.default_name());
        let counter = self.class_counters[class_slot];
        let name = match label {
            Some(label) => format!("{label}{counter}"),
            None => crate::feature::unique_name(
                &format!("{}{counter}", class.default_name()),
                &self.taken_names,
            ),
        };
        self.taken_names.insert(name.clone());

        let id = FeatureId(self.id, arena_index(self.features.len()));
        // The timeline node (§1.2): a parametric feature is created at the timeline
        // marker — its node is inserted at the marker's index and every position at or
        // after the insertion shifts with it, so the new node is the node immediately
        // after the marker and the nodes it passed stay behind it (finding 1); with no
        // rollback active the node goes at the end. A direct feature gets no timeline
        // object. A timeline-less feature (§14.3 hole-owned thread) gets none either.
        let timeline_slot = if with_timeline && self.parametric {
            let at = match self.marker {
                Some(m) => m.min(self.timeline.len()),
                None => self.timeline.len(),
            };
            self.insert_timeline_node(at, TimelineNode::Feature(id));
            Some(at)
        } else {
            None
        };
        // The class's initial parameters, in the §24.6 source order.
        let mut param_ids = Vec::new();
        for role in roles {
            let pid = self.params.allocate(role, "0");
            param_ids.push(pid);
        }
        self.features.push(Some(Feature {
            id,
            class,
            name,
            creation_seq: self.next_creation_seq,
            timeline_slot,
            visible: true,
            suppressed: false,
            compute_health: crate::feature::FeatureHealthState::HealthyFeatureHealthState,
            rolled_back: false,
            error_or_warning_message: String::new(),
            // The token names this component's entity uniquely process-wide (finding
            // 2: a bare creation-sequence token collides across components).
            entity_token: format!("token-{}-{}", self.id.index(), self.next_creation_seq),
            extent_bindings: ExtentBindings::default(),
            param_ids,
            linked: Vec::new(),
            link_representative: None,
            base_feature: None,
            occurrence: None,
            native: true,
            extrude_flip: false,
            recompute_pending: false,
        }));
        self.next_creation_seq += 1;
        // The new node sits at the marker while rolled back (finding 1), so the derived
        // health region follows the insertion (finding 6).
        self.refresh_rolled_back();
        id
    }

    /// Inserts `node` at timeline index `at` and shifts every feature whose timeline
    /// position is at or after `at` down one (§1.2: the timeline positions and the
    /// marker update together — the marker keeps its index and now sits before `node`).
    fn insert_timeline_node(&mut self, at: usize, node: TimelineNode) {
        self.timeline.insert(at, node);
        for f in self.features.iter_mut().flatten() {
            if let Some(s) = f.timeline_slot
                && s >= at
            {
                f.timeline_slot = Some(s + 1);
            }
        }
        self.refresh_rolled_back();
    }

    /// Removes the timeline node at `slot` and shifts every feature whose timeline
    /// position is behind the removed node down one; the marker keeps sitting before
    /// the node it named: a marker past the removed node shifts down one with it, a
    /// marker at the removed node stays (it now sits before the node that followed).
    fn drop_timeline_node(&mut self, slot: usize) {
        if slot >= self.timeline.len() {
            return;
        }
        self.timeline.remove(slot);
        for f in self.features.iter_mut().flatten() {
            if let Some(s) = f.timeline_slot
                && s > slot
            {
                f.timeline_slot = Some(s - 1);
            }
        }
        if let Some(m) = self.marker
            && m > slot
        {
            self.marker = Some(m - 1);
        }
        self.refresh_rolled_back();
    }

    /// Adds a non-feature timeline node (§1.2: the timeline also accommodates sketches
    /// and other non-feature objects) under the same insertion rule as a feature: at
    /// the marker while rolled back, at the end otherwise. Returns its timeline slot,
    /// or `None` on a direct design (no timeline).
    pub fn add_timeline_node(&mut self, kind: &'static str) -> Option<usize> {
        if !self.parametric {
            return None;
        }
        let at = match self.marker {
            Some(m) => m.min(self.timeline.len()),
            None => self.timeline.len(),
        };
        self.insert_timeline_node(at, TimelineNode::Other(kind));
        Some(at)
    }

    // ---------------------------------------------------------------------
    // Assembly-context proxies (§1.3, finding 9)
    // ---------------------------------------------------------------------

    /// Allocates the next assembly occurrence of this component (§1.3): the foundation
    /// models no assembly object yet, so the component is the occurrence scope in reach
    /// (finding 9). Occurrences are allocated, never reused; a proxy constructor resolves
    /// an occurrence only against its allocating component.
    pub fn allocate_occurrence(&mut self) -> OccurrenceId {
        let id = OccurrenceId(self.id, self.occurrences_allocated);
        self.occurrences_allocated = counter_next(self.occurrences_allocated, "occurrence");
        id
    }

    /// `createForAssemblyContext(occurrence)` (§1.3): the proxy for `occurrence`. The
    /// native feature must be live and native (you cannot proxy a proxy — `null` for a
    /// proxy, code 3); the occurrence must instance the feature's component and must
    /// have been allocated by this component (finding 9: the model validates that the
    /// occurrence instances the feature's component — a foreign or unallocated
    /// occurrence records code 3), and must resolve in the current timeline state — an
    /// occurrence an active Remove has removed is absent (§3.5, code 3). The proxy
    /// carries both identities ([`ProxyHandle`])
    /// and replaces the native state: the feature is no longer native and its
    /// `assemblyContext` is the occurrence.
    pub fn create_for_assembly_context(
        &mut self,
        id: FeatureId,
        occurrence: OccurrenceId,
    ) -> Result<ProxyResult, FeatureError> {
        let f = self.feature(id).ok_or(FeatureError::NullArgument(
            "createForAssemblyContext of a deleted feature",
        ))?;
        if !f.is_native() {
            // You cannot proxy a proxy (§1.3: null, code 3).
            return Ok(ProxyResult::NotNative);
        }
        if occurrence.component() != self.id {
            // The occurrence instances another component, not this feature's (§1.3).
            return Err(FeatureError::NullArgument(
                "createForAssemblyContext with a foreign occurrence",
            ));
        }
        if occurrence.index() >= self.occurrences_allocated {
            // Not allocated here: stale or fabricated (§1.3 resolution scope).
            return Err(FeatureError::NullArgument(
                "createForAssemblyContext with an unallocated occurrence",
            ));
        }
        if self.resolve_occurrence(occurrence).is_none() {
            // §3.5: an active Remove node has removed the occurrence — it is
            // absent in the current timeline state, so nothing can be seen
            // through it.
            return Err(FeatureError::NullArgument(
                "createForAssemblyContext with a removed occurrence",
            ));
        }
        let f = self.feature_mut(id).expect("live feature just resolved");
        f.occurrence = Some(occurrence);
        f.native = false;
        Ok(ProxyResult::Proxy(ProxyHandle::new(id, occurrence)))
    }

    /// Records a link group: `representative` stands for the group in the timeline and
    /// `members` are the features created with it by the same operation. Each live
    /// member records the representative.
    pub fn link_features(&mut self, representative: FeatureId, members: Vec<FeatureId>) {
        if self.feature(representative).is_none() {
            return;
        }
        for &member in &members {
            if member == representative {
                continue;
            }
            if let Some(f) = self.feature_mut(member) {
                f.link_representative = Some(representative);
            }
        }
        if let Some(f) = self.feature_mut(representative) {
            f.linked = members;
        }
    }

    /// `linkedFeatures`: the other features of this feature's link group, computed at the
    /// call. The group's representative lists its associated features in creation order
    /// (dead ones skipped, only those of the representative's class, the representative
    /// itself left out), then the representative is appended; the asking feature never
    /// lists itself. A feature that is neither a member nor has members gets an empty
    /// list. `None` (null, no error) for a dead feature or a direct design.
    #[must_use]
    pub fn linked_features(&self, id: FeatureId) -> Option<Vec<FeatureId>> {
        if !self.parametric {
            return None;
        }
        let feature = self.feature(id)?;
        let representative_id = feature.link_representative.unwrap_or(id);
        let Some(representative) = self.feature(representative_id) else {
            return Some(Vec::new());
        };
        let class = representative.class();
        let mut members: Vec<FeatureId> = representative
            .linked
            .iter()
            .copied()
            .filter(|&m| m != representative_id)
            .filter(|&m| self.feature(m).is_some_and(|f| f.class() == class))
            .collect();
        members.sort_unstable();
        members.dedup();
        members.push(representative_id);
        members.retain(|&m| m != id);
        Some(members)
    }

    /// The feature with this id, when it is live. A handle from another component
    /// resolves to nothing here (finding 2: owner-qualified handles).
    #[must_use]
    pub fn feature(&self, id: FeatureId) -> Option<&Feature> {
        if id.component() != self.id {
            return None;
        }
        self.features
            .get(id.index() as usize)
            .and_then(Option::as_ref)
    }

    /// Mutably borrows the feature with this id, when it is live. Foreign handles
    /// resolve to nothing here (finding 2). Crate-internal (finding 13): whole-record
    /// mutable access is for validated operations only; the public API edits fields
    /// through the validated members (`rename`, `set_suppressed`, ...).
    pub(crate) fn feature_mut(&mut self, id: FeatureId) -> Option<&mut Feature> {
        if id.component() != self.id {
            return None;
        }
        self.features
            .get_mut(id.index() as usize)
            .and_then(Option::as_mut)
    }

    // ---------------------------------------------------------------------
    // Extrude family (§5): profiles, stored extrude state, compute results
    // ---------------------------------------------------------------------

    /// Adds a profile geometry to the component's profile table (§5.1: `createInput`
    /// resolves its profile reference through this table) and returns its id.
    pub fn add_profile(&mut self, geometry: ProfileGeometry) -> ProfileId {
        let id = ProfileId(self.id, arena_index(self.profiles.len()));
        self.profiles.push(geometry);
        id
    }

    /// The profile geometry with this id. Foreign handles resolve to nothing here
    /// (finding 2).
    #[must_use]
    pub fn profile(&self, id: ProfileId) -> Option<&ProfileGeometry> {
        if id.component() != self.id {
            return None;
        }
        self.profiles.get(id.index() as usize)
    }

    /// The stored extrude state of a live extrude feature (§5.3), when it has one.
    /// Foreign handles resolve to nothing here (finding 2).
    #[must_use]
    pub fn extrude_state(&self, id: FeatureId) -> Option<&ExtrudeState> {
        if id.component() != self.id {
            return None;
        }
        self.extrude_states
            .get(id.index() as usize)
            .and_then(Option::as_ref)
    }

    /// Mutably borrows the stored extrude state of a live extrude feature. Foreign
    /// handles resolve to nothing here (finding 2).
    pub fn extrude_state_mut(&mut self, id: FeatureId) -> Option<&mut ExtrudeState> {
        if id.component() != self.id {
            return None;
        }
        self.extrude_states
            .get_mut(id.index() as usize)
            .and_then(Option::as_mut)
    }

    /// Stores the extrude state of a feature (the `add` path allocates the state; the
    /// table is parallel to the feature arena, `None` for non-extrudes). A foreign
    /// handle stores nothing here (finding 2).
    pub fn set_extrude_state(&mut self, id: FeatureId, state: ExtrudeState) {
        if id.component() != self.id {
            return;
        }
        let idx = id.index() as usize;
        if self.extrude_states.len() <= idx {
            self.extrude_states.resize(idx + 1, None);
        }
        self.extrude_states[idx] = Some(state);
    }

    /// The stored hole state of a live hole feature (§6.3), when it has one. Foreign
    /// handles resolve to nothing here (finding 2).
    #[must_use]
    pub fn hole_state(&self, id: FeatureId) -> Option<&HoleState> {
        if id.component() != self.id {
            return None;
        }
        self.hole_states
            .get(id.index() as usize)
            .and_then(Option::as_ref)
    }

    /// Mutably borrows the stored hole state of a live hole feature. Foreign handles
    /// resolve to nothing here (finding 2).
    pub fn hole_state_mut(&mut self, id: FeatureId) -> Option<&mut HoleState> {
        if id.component() != self.id {
            return None;
        }
        self.hole_states
            .get_mut(id.index() as usize)
            .and_then(Option::as_mut)
    }

    /// Stores the hole state of a hole feature (the hole `add` path allocates the state;
    /// the table is parallel to the feature arena, `None` for non-holes). A foreign
    /// handle stores nothing here (finding 2).
    pub fn set_hole_state(&mut self, id: FeatureId, state: HoleState) {
        if id.component() != self.id {
            return;
        }
        let idx = id.index() as usize;
        if self.hole_states.len() <= idx {
            self.hole_states.resize(idx + 1, None);
        }
        self.hole_states[idx] = Some(state);
    }

    /// The stored fillet state of a live fillet feature (§7.5), when it has one.
    /// Foreign handles resolve to nothing here (finding 2).
    #[must_use]
    pub fn fillet_state(&self, id: FeatureId) -> Option<&FilletState> {
        if id.component() != self.id {
            return None;
        }
        self.fillet_states
            .get(id.index() as usize)
            .and_then(Option::as_ref)
    }

    /// Mutably borrows the stored fillet state of a live fillet feature. Foreign
    /// handles resolve to nothing here (finding 2).
    pub fn fillet_state_mut(&mut self, id: FeatureId) -> Option<&mut FilletState> {
        if id.component() != self.id {
            return None;
        }
        self.fillet_states
            .get_mut(id.index() as usize)
            .and_then(Option::as_mut)
    }

    /// Stores the fillet state of a fillet feature (the fillet `add`/`convert` paths
    /// allocate the state; the table is parallel to the feature arena, `None` for
    /// non-fillets). A foreign handle stores nothing here (finding 2).
    pub fn set_fillet_state(&mut self, id: FeatureId, state: FilletState) {
        if id.component() != self.id {
            return;
        }
        let idx = id.index() as usize;
        if self.fillet_states.len() <= idx {
            self.fillet_states.resize(idx + 1, None);
        }
        self.fillet_states[idx] = Some(state);
    }

    /// The stored chamfer state of a live chamfer feature (§8.5), when it has one.
    /// Foreign handles resolve to nothing here (finding 2).
    #[must_use]
    pub fn chamfer_state(&self, id: FeatureId) -> Option<&ChamferState> {
        if id.component() != self.id {
            return None;
        }
        self.chamfer_states
            .get(id.index() as usize)
            .and_then(Option::as_ref)
    }

    /// Mutably borrows the stored chamfer state of a live chamfer feature. Foreign
    /// handles resolve to nothing here (finding 2).
    pub fn chamfer_state_mut(&mut self, id: FeatureId) -> Option<&mut ChamferState> {
        if id.component() != self.id {
            return None;
        }
        self.chamfer_states
            .get_mut(id.index() as usize)
            .and_then(Option::as_mut)
    }

    /// Stores the chamfer state of a chamfer feature (the chamfer `add` path
    /// allocates the state; the table is parallel to the feature arena, `None` for
    /// non-chamfers). A foreign handle stores nothing here (finding 2).
    pub fn set_chamfer_state(&mut self, id: FeatureId, state: ChamferState) {
        if id.component() != self.id {
            return;
        }
        let idx = id.index() as usize;
        if self.chamfer_states.len() <= idx {
            self.chamfer_states.resize(idx + 1, None);
        }
        self.chamfer_states[idx] = Some(state);
    }

    /// The stored loft state of a live loft feature (A-L §14.6), when it has one.
    /// Foreign handles resolve to nothing here (finding 2).
    #[must_use]
    pub fn loft_state(&self, id: FeatureId) -> Option<&LoftState> {
        if id.component() != self.id {
            return None;
        }
        self.loft_states
            .get(id.index() as usize)
            .and_then(Option::as_ref)
    }

    /// Mutably borrows the stored loft state of a live loft feature. Foreign handles
    /// resolve to nothing here (finding 2).
    pub fn loft_state_mut(&mut self, id: FeatureId) -> Option<&mut LoftState> {
        if id.component() != self.id {
            return None;
        }
        self.loft_states
            .get_mut(id.index() as usize)
            .and_then(Option::as_mut)
    }

    /// Stores the loft state of a loft feature (the loft `add` path allocates the
    /// state; the table is parallel to the feature arena, `None` for non-lofts).
    /// A foreign handle stores nothing here (finding 2).
    pub fn set_loft_state(&mut self, id: FeatureId, state: LoftState) {
        if id.component() != self.id {
            return;
        }
        let idx = id.index() as usize;
        if self.loft_states.len() <= idx {
            self.loft_states.resize(idx + 1, None);
        }
        self.loft_states[idx] = Some(state);
    }

    /// The stored boundary fill state of a live boundary fill feature (A-L §15.4),
    /// when it has one. Foreign handles resolve to nothing here (finding 2).
    #[must_use]
    pub fn boundary_fill_state(&self, id: FeatureId) -> Option<&BoundaryFillState> {
        if id.component() != self.id {
            return None;
        }
        self.boundary_fill_states
            .get(id.index() as usize)
            .and_then(Option::as_ref)
    }

    /// Mutably borrows the stored boundary fill state of a live boundary fill feature.
    /// Foreign handles resolve to nothing here (finding 2).
    pub fn boundary_fill_state_mut(&mut self, id: FeatureId) -> Option<&mut BoundaryFillState> {
        if id.component() != self.id {
            return None;
        }
        self.boundary_fill_states
            .get_mut(id.index() as usize)
            .and_then(Option::as_mut)
    }

    /// Stores the boundary fill state of a boundary fill feature (the boundary fill `add`
    /// path allocates the state; the table is parallel to the feature arena, `None` for
    /// non-boundary-fills). A foreign handle stores nothing here (finding 2).
    pub fn set_boundary_fill_state(&mut self, id: FeatureId, state: BoundaryFillState) {
        if id.component() != self.id {
            return;
        }
        let idx = id.index() as usize;
        if self.boundary_fill_states.len() <= idx {
            self.boundary_fill_states.resize(idx + 1, None);
        }
        self.boundary_fill_states[idx] = Some(state);
    }

    /// The stored pipe state of a live pipe feature (M-Z §7.3), when it has one.
    /// Foreign handles resolve to nothing here (finding 2).
    #[must_use]
    pub fn pipe_state(&self, id: FeatureId) -> Option<&PipeState> {
        if id.component() != self.id {
            return None;
        }
        self.pipe_states
            .get(id.index() as usize)
            .and_then(Option::as_ref)
    }

    /// Mutably borrows the stored pipe state of a live pipe feature. Foreign handles
    /// resolve to nothing here (finding 2).
    pub fn pipe_state_mut(&mut self, id: FeatureId) -> Option<&mut PipeState> {
        if id.component() != self.id {
            return None;
        }
        self.pipe_states
            .get_mut(id.index() as usize)
            .and_then(Option::as_mut)
    }

    /// Stores the pipe state of a pipe feature (the pipe `add` path allocates the
    /// state; the table is parallel to the feature arena, `None` for non-pipes).
    /// A foreign handle stores nothing here (finding 2).
    pub fn set_pipe_state(&mut self, id: FeatureId, state: PipeState) {
        if id.component() != self.id {
            return;
        }
        let idx = id.index() as usize;
        if self.pipe_states.len() <= idx {
            self.pipe_states.resize(idx + 1, None);
        }
        self.pipe_states[idx] = Some(state);
    }

    /// The stored sweep state of a live sweep feature (M-Z §12.1), when it has
    /// one. Foreign handles resolve to nothing here (finding 2).
    #[must_use]
    pub fn sweep_state(&self, id: FeatureId) -> Option<&SweepState> {
        if id.component() != self.id {
            return None;
        }
        self.sweep_states
            .get(id.index() as usize)
            .and_then(Option::as_ref)
    }

    /// Mutably borrows the stored sweep state of a live sweep feature. Foreign
    /// handles resolve to nothing here (finding 2).
    pub fn sweep_state_mut(&mut self, id: FeatureId) -> Option<&mut SweepState> {
        if id.component() != self.id {
            return None;
        }
        self.sweep_states
            .get_mut(id.index() as usize)
            .and_then(Option::as_mut)
    }

    /// Stores the sweep state of a sweep feature (the sweep `add` path allocates
    /// the state; the table is parallel to the feature arena, `None` for
    /// non-sweeps). A foreign handle stores nothing here (finding 2).
    pub fn set_sweep_state(&mut self, id: FeatureId, state: SweepState) {
        if id.component() != self.id {
            return;
        }
        let idx = id.index() as usize;
        if self.sweep_states.len() <= idx {
            self.sweep_states.resize(idx + 1, None);
        }
        self.sweep_states[idx] = Some(state);
    }

    /// The stored SplitBody state of a live SplitBody feature (M-Z §10.2), when
    /// it has one. Foreign handles resolve to nothing here (finding 2).
    #[must_use]
    pub fn split_body_state(&self, id: FeatureId) -> Option<&SplitBodyState> {
        if id.component() != self.id {
            return None;
        }
        self.split_body_states
            .get(id.index() as usize)
            .and_then(Option::as_ref)
    }

    /// Mutably borrows the stored SplitBody state of a live SplitBody feature.
    /// Foreign handles resolve to nothing here (finding 2).
    pub fn split_body_state_mut(&mut self, id: FeatureId) -> Option<&mut SplitBodyState> {
        if id.component() != self.id {
            return None;
        }
        self.split_body_states
            .get_mut(id.index() as usize)
            .and_then(Option::as_mut)
    }

    /// Stores the SplitBody state of a SplitBody feature (the SplitBody `add`
    /// path allocates the state; the table is parallel to the feature arena,
    /// `None` for non-SplitBody). A foreign handle stores nothing here
    /// (finding 2).
    pub fn set_split_body_state(&mut self, id: FeatureId, state: SplitBodyState) {
        if id.component() != self.id {
            return;
        }
        let idx = id.index() as usize;
        if self.split_body_states.len() <= idx {
            self.split_body_states.resize(idx + 1, None);
        }
        self.split_body_states[idx] = Some(state);
    }

    /// The stored SplitFace state of a live SplitFace feature (M-Z §10.3), when
    /// it has one. Foreign handles resolve to nothing here (finding 2).
    #[must_use]
    pub fn split_face_state(&self, id: FeatureId) -> Option<&SplitFaceState> {
        if id.component() != self.id {
            return None;
        }
        self.split_face_states
            .get(id.index() as usize)
            .and_then(Option::as_ref)
    }

    /// Mutably borrows the stored SplitFace state of a live SplitFace feature.
    /// Foreign handles resolve to nothing here (finding 2).
    pub fn split_face_state_mut(&mut self, id: FeatureId) -> Option<&mut SplitFaceState> {
        if id.component() != self.id {
            return None;
        }
        self.split_face_states
            .get_mut(id.index() as usize)
            .and_then(Option::as_mut)
    }

    /// Stores the SplitFace state of a SplitFace feature (the SplitFace `add`
    /// path allocates the state; the table is parallel to the feature arena,
    /// `None` for non-SplitFace). A foreign handle stores nothing here
    /// (finding 2).
    pub fn set_split_face_state(&mut self, id: FeatureId, state: SplitFaceState) {
        if id.component() != self.id {
            return;
        }
        let idx = id.index() as usize;
        if self.split_face_states.len() <= idx {
            self.split_face_states.resize(idx + 1, None);
        }
        self.split_face_states[idx] = Some(state);
    }

    /// The stored combine state of a live combine feature (A-L §10), when it
    /// has one. Foreign handles resolve to nothing here (finding 2).
    #[must_use]
    pub fn combine_state(&self, id: FeatureId) -> Option<&CombineState> {
        if id.component() != self.id {
            return None;
        }
        self.combine_states
            .get(id.index() as usize)
            .and_then(Option::as_ref)
    }

    /// Mutably borrows the stored combine state of a live combine feature.
    /// Foreign handles resolve to nothing here (finding 2).
    pub fn combine_state_mut(&mut self, id: FeatureId) -> Option<&mut CombineState> {
        if id.component() != self.id {
            return None;
        }
        self.combine_states
            .get_mut(id.index() as usize)
            .and_then(Option::as_mut)
    }

    /// Stores the combine state of a combine feature (the combine `add` path
    /// allocates the state; the table is parallel to the feature arena, `None`
    /// for non-combines). A foreign handle stores nothing here (finding 2).
    pub fn set_combine_state(&mut self, id: FeatureId, state: CombineState) {
        if id.component() != self.id {
            return;
        }
        let idx = id.index() as usize;
        if self.combine_states.len() <= idx {
            self.combine_states.resize(idx + 1, None);
        }
        self.combine_states[idx] = Some(state);
    }

    /// The stored circular-pattern state of a live circular-pattern feature
    /// (A-L §9), when it has one. Foreign handles resolve to nothing here
    /// (finding 2).
    #[must_use]
    pub fn circular_pattern_state(&self, id: FeatureId) -> Option<&CircularPatternState> {
        if id.component() != self.id {
            return None;
        }
        self.circular_pattern_states
            .get(id.index() as usize)
            .and_then(Option::as_ref)
    }

    /// Mutably borrows the stored circular-pattern state of a live
    /// circular-pattern feature. Foreign handles resolve to nothing here
    /// (finding 2).
    pub fn circular_pattern_state_mut(
        &mut self,
        id: FeatureId,
    ) -> Option<&mut CircularPatternState> {
        if id.component() != self.id {
            return None;
        }
        self.circular_pattern_states
            .get_mut(id.index() as usize)
            .and_then(Option::as_mut)
    }

    /// Stores the circular-pattern state of a circular-pattern feature (the
    /// circular-pattern `add` path allocates the state; the table is parallel to
    /// the feature arena, `None` for non-circular-patterns). A foreign handle
    /// stores nothing here (finding 2).
    pub fn set_circular_pattern_state(&mut self, id: FeatureId, state: CircularPatternState) {
        if id.component() != self.id {
            return;
        }
        let idx = id.index() as usize;
        if self.circular_pattern_states.len() <= idx {
            self.circular_pattern_states.resize(idx + 1, None);
        }
        self.circular_pattern_states[idx] = Some(state);
    }

    /// The stored draft state of a live draft feature (A-L §11), when it has
    /// one. Foreign handles resolve to nothing here (finding 2).
    #[must_use]
    pub fn draft_state(&self, id: FeatureId) -> Option<&DraftState> {
        if id.component() != self.id {
            return None;
        }
        self.draft_states
            .get(id.index() as usize)
            .and_then(Option::as_ref)
    }

    /// Mutably borrows the stored draft state of a live draft feature. Foreign
    /// handles resolve to nothing here (finding 2).
    pub fn draft_state_mut(&mut self, id: FeatureId) -> Option<&mut DraftState> {
        if id.component() != self.id {
            return None;
        }
        self.draft_states
            .get_mut(id.index() as usize)
            .and_then(Option::as_mut)
    }

    /// Stores the draft state of a draft feature (the draft `add` path allocates
    /// the state; the table is parallel to the feature arena, `None` for
    /// non-drafts). A foreign handle stores nothing here (finding 2).
    pub fn set_draft_state(&mut self, id: FeatureId, state: DraftState) {
        if id.component() != self.id {
            return;
        }
        let idx = id.index() as usize;
        if self.draft_states.len() <= idx {
            self.draft_states.resize(idx + 1, None);
        }
        self.draft_states[idx] = Some(state);
    }

    /// The stored emboss state of a live emboss feature (A-L §12), when it has
    /// one. Foreign handles resolve to nothing here (finding 2).
    #[must_use]
    pub fn emboss_state(&self, id: FeatureId) -> Option<&EmbossState> {
        if id.component() != self.id {
            return None;
        }
        self.emboss_states
            .get(id.index() as usize)
            .and_then(Option::as_ref)
    }

    /// Mutably borrows the stored emboss state of a live emboss feature. Foreign
    /// handles resolve to nothing here (finding 2).
    pub fn emboss_state_mut(&mut self, id: FeatureId) -> Option<&mut EmbossState> {
        if id.component() != self.id {
            return None;
        }
        self.emboss_states
            .get_mut(id.index() as usize)
            .and_then(Option::as_mut)
    }

    /// Stores the emboss state of an emboss feature (the emboss `add` path
    /// allocates the state; the table is parallel to the feature arena, `None`
    /// for non-embosses). A foreign handle stores nothing here (finding 2).
    pub fn set_emboss_state(&mut self, id: FeatureId, state: EmbossState) {
        if id.component() != self.id {
            return;
        }
        let idx = id.index() as usize;
        if self.emboss_states.len() <= idx {
            self.emboss_states.resize(idx + 1, None);
        }
        self.emboss_states[idx] = Some(state);
    }

    /// The stored extend state of a live extend feature (A-L §13), when it has
    /// one. Foreign handles resolve to nothing here (finding 2).
    #[must_use]
    pub fn extend_state(&self, id: FeatureId) -> Option<&ExtendState> {
        if id.component() != self.id {
            return None;
        }
        self.extend_states
            .get(id.index() as usize)
            .and_then(Option::as_ref)
    }

    /// Mutably borrows the stored extend state of a live extend feature. Foreign
    /// handles resolve to nothing here (finding 2).
    pub fn extend_state_mut(&mut self, id: FeatureId) -> Option<&mut ExtendState> {
        if id.component() != self.id {
            return None;
        }
        self.extend_states
            .get_mut(id.index() as usize)
            .and_then(Option::as_mut)
    }

    /// Stores the extend state of an extend feature (the extend `add` path
    /// allocates the state; the table is parallel to the feature arena, `None`
    /// for non-extends). A foreign handle stores nothing here (finding 2).
    pub fn set_extend_state(&mut self, id: FeatureId, state: ExtendState) {
        if id.component() != self.id {
            return;
        }
        let idx = id.index() as usize;
        if self.extend_states.len() <= idx {
            self.extend_states.resize(idx + 1, None);
        }
        self.extend_states[idx] = Some(state);
    }

    /// The stored mirror state of a live mirror feature (M-Z §4.1), when it has
    /// one. Foreign handles resolve to nothing here (finding 2).
    #[must_use]
    pub fn mirror_state(&self, id: FeatureId) -> Option<&MirrorState> {
        if id.component() != self.id {
            return None;
        }
        self.mirror_states
            .get(id.index() as usize)
            .and_then(Option::as_ref)
    }

    /// Mutably borrows the stored mirror state of a live mirror feature. Foreign
    /// handles resolve to nothing here (finding 2).
    pub fn mirror_state_mut(&mut self, id: FeatureId) -> Option<&mut MirrorState> {
        if id.component() != self.id {
            return None;
        }
        self.mirror_states
            .get_mut(id.index() as usize)
            .and_then(Option::as_mut)
    }

    /// Stores the mirror state of a mirror feature (the mirror `add` path
    /// allocates the state; the table is parallel to the feature arena, `None`
    /// for non-mirrors). A foreign handle stores nothing here (finding 2).
    pub fn set_mirror_state(&mut self, id: FeatureId, state: MirrorState) {
        if id.component() != self.id {
            return;
        }
        let idx = id.index() as usize;
        if self.mirror_states.len() <= idx {
            self.mirror_states.resize(idx + 1, None);
        }
        self.mirror_states[idx] = Some(state);
    }

    /// The stored path pattern state of a live path pattern feature (M-Z §4.4),
    /// when it has one. Foreign handles resolve to nothing here (finding 2).
    #[must_use]
    pub fn path_pattern_state(&self, id: FeatureId) -> Option<&PathPatternState> {
        if id.component() != self.id {
            return None;
        }
        self.path_pattern_states
            .get(id.index() as usize)
            .and_then(Option::as_ref)
    }

    /// Mutably borrows the stored path pattern state of a live path pattern
    /// feature. Foreign handles resolve to nothing here (finding 2).
    pub fn path_pattern_state_mut(&mut self, id: FeatureId) -> Option<&mut PathPatternState> {
        if id.component() != self.id {
            return None;
        }
        self.path_pattern_states
            .get_mut(id.index() as usize)
            .and_then(Option::as_mut)
    }

    /// Stores the path pattern state of a path pattern feature (the path pattern
    /// `add` path allocates the state; the table is parallel to the feature
    /// arena, `None` for non-path-patterns). A foreign handle stores nothing
    /// here (finding 2).
    pub fn set_path_pattern_state(&mut self, id: FeatureId, state: PathPatternState) {
        if id.component() != self.id {
            return;
        }
        let idx = id.index() as usize;
        if self.path_pattern_states.len() <= idx {
            self.path_pattern_states.resize(idx + 1, None);
        }
        self.path_pattern_states[idx] = Some(state);
    }

    /// The stored rectangular pattern state of a live rectangular pattern
    /// feature (M-Z §4.5), when it has one. Foreign handles resolve to nothing
    /// here (finding 2).
    #[must_use]
    pub fn rectangular_pattern_state(&self, id: FeatureId) -> Option<&RectangularPatternState> {
        if id.component() != self.id {
            return None;
        }
        self.rectangular_pattern_states
            .get(id.index() as usize)
            .and_then(Option::as_ref)
    }

    /// Mutably borrows the stored rectangular pattern state of a live
    /// rectangular pattern feature. Foreign handles resolve to nothing here
    /// (finding 2).
    pub fn rectangular_pattern_state_mut(
        &mut self,
        id: FeatureId,
    ) -> Option<&mut RectangularPatternState> {
        if id.component() != self.id {
            return None;
        }
        self.rectangular_pattern_states
            .get_mut(id.index() as usize)
            .and_then(Option::as_mut)
    }

    /// Stores the rectangular pattern state of a rectangular pattern feature
    /// (the rectangular pattern `add` path allocates the state; the table is
    /// parallel to the feature arena, `None` for non-rectangular-patterns). A
    /// foreign handle stores nothing here (finding 2).
    pub fn set_rectangular_pattern_state(&mut self, id: FeatureId, state: RectangularPatternState) {
        if id.component() != self.id {
            return;
        }
        let idx = id.index() as usize;
        if self.rectangular_pattern_states.len() <= idx {
            self.rectangular_pattern_states.resize(idx + 1, None);
        }
        self.rectangular_pattern_states[idx] = Some(state);
    }

    /// The stored move state of a live move feature (M-Z §4.2), when it has
    /// one. Foreign handles resolve to nothing here (finding 2).
    #[must_use]
    pub fn move_state(&self, id: FeatureId) -> Option<&MoveState> {
        if id.component() != self.id {
            return None;
        }
        self.move_states
            .get(id.index() as usize)
            .and_then(Option::as_ref)
    }

    /// Mutably borrows the stored move state of a live move feature. Foreign
    /// handles resolve to nothing here (finding 2).
    pub fn move_state_mut(&mut self, id: FeatureId) -> Option<&mut MoveState> {
        if id.component() != self.id {
            return None;
        }
        self.move_states
            .get_mut(id.index() as usize)
            .and_then(Option::as_mut)
    }

    /// Stores the move state of a move feature (the move `add` path allocates
    /// the state; the table is parallel to the feature arena, `None` for
    /// non-moves). A foreign handle stores nothing here (finding 2).
    pub fn set_move_state(&mut self, id: FeatureId, state: MoveState) {
        if id.component() != self.id {
            return;
        }
        let idx = id.index() as usize;
        if self.move_states.len() <= idx {
            self.move_states.resize(idx + 1, None);
        }
        self.move_states[idx] = Some(state);
    }

    /// The stored offset state of a live offset feature (M-Z §5.1), when it has
    /// one. Foreign handles resolve to nothing here (finding 2).
    #[must_use]
    pub fn offset_state(&self, id: FeatureId) -> Option<&OffsetState> {
        if id.component() != self.id {
            return None;
        }
        self.offset_states
            .get(id.index() as usize)
            .and_then(Option::as_ref)
    }

    /// Mutably borrows the stored offset state of a live offset feature. Foreign
    /// handles resolve to nothing here (finding 2).
    pub fn offset_state_mut(&mut self, id: FeatureId) -> Option<&mut OffsetState> {
        if id.component() != self.id {
            return None;
        }
        self.offset_states
            .get_mut(id.index() as usize)
            .and_then(Option::as_mut)
    }

    /// Stores the offset state of an offset feature (the offset `add` path
    /// allocates the state; the table is parallel to the feature arena, `None`
    /// for non-offsets). A foreign handle stores nothing here (finding 2).
    pub fn set_offset_state(&mut self, id: FeatureId, state: OffsetState) {
        if id.component() != self.id {
            return;
        }
        let idx = id.index() as usize;
        if self.offset_states.len() <= idx {
            self.offset_states.resize(idx + 1, None);
        }
        self.offset_states[idx] = Some(state);
    }

    /// The stored patch state of a live patch feature (M-Z §5.2), when it has
    /// one. Foreign handles resolve to nothing here (finding 2).
    #[must_use]
    pub fn patch_state(&self, id: FeatureId) -> Option<&PatchState> {
        if id.component() != self.id {
            return None;
        }
        self.patch_states
            .get(id.index() as usize)
            .and_then(Option::as_ref)
    }

    /// Mutably borrows the stored patch state of a live patch feature. Foreign
    /// handles resolve to nothing here (finding 2).
    pub fn patch_state_mut(&mut self, id: FeatureId) -> Option<&mut PatchState> {
        if id.component() != self.id {
            return None;
        }
        self.patch_states
            .get_mut(id.index() as usize)
            .and_then(Option::as_mut)
    }

    /// Stores the patch state of a patch feature (the patch `add` path
    /// allocates the state; the table is parallel to the feature arena, `None`
    /// for non-patches). A foreign handle stores nothing here (finding 2).
    pub fn set_patch_state(&mut self, id: FeatureId, state: PatchState) {
        if id.component() != self.id {
            return;
        }
        let idx = id.index() as usize;
        if self.patch_states.len() <= idx {
            self.patch_states.resize(idx + 1, None);
        }
        self.patch_states[idx] = Some(state);
    }

    /// The stored stitch state of a live stitch feature (M-Z §11.1), when it
    /// has one. Foreign handles resolve to nothing here (finding 2).
    #[must_use]
    pub fn stitch_state(&self, id: FeatureId) -> Option<&StitchState> {
        if id.component() != self.id {
            return None;
        }
        self.stitch_states
            .get(id.index() as usize)
            .and_then(Option::as_ref)
    }

    /// Mutably borrows the stored stitch state of a live stitch feature.
    /// Foreign handles resolve to nothing here (finding 2).
    pub fn stitch_state_mut(&mut self, id: FeatureId) -> Option<&mut StitchState> {
        if id.component() != self.id {
            return None;
        }
        self.stitch_states
            .get_mut(id.index() as usize)
            .and_then(Option::as_mut)
    }

    /// Stores the stitch state of a stitch feature (the stitch `add` path
    /// allocates the state; the table is parallel to the feature arena, `None`
    /// for non-stitches). A foreign handle stores nothing here (finding 2).
    pub fn set_stitch_state(&mut self, id: FeatureId, state: StitchState) {
        if id.component() != self.id {
            return;
        }
        let idx = id.index() as usize;
        if self.stitch_states.len() <= idx {
            self.stitch_states.resize(idx + 1, None);
        }
        self.stitch_states[idx] = Some(state);
    }

    /// The stored thicken state of a live thicken feature (M-Z §11.3), when it
    /// has one. Foreign handles resolve to nothing here (finding 2).
    #[must_use]
    pub fn thicken_state(&self, id: FeatureId) -> Option<&ThickenState> {
        if id.component() != self.id {
            return None;
        }
        self.thicken_states
            .get(id.index() as usize)
            .and_then(Option::as_ref)
    }

    /// Mutably borrows the stored thicken state of a live thicken feature.
    /// Foreign handles resolve to nothing here (finding 2).
    pub fn thicken_state_mut(&mut self, id: FeatureId) -> Option<&mut ThickenState> {
        if id.component() != self.id {
            return None;
        }
        self.thicken_states
            .get_mut(id.index() as usize)
            .and_then(Option::as_mut)
    }

    /// Stores the thicken state of a thicken feature (the thicken `add` path
    /// allocates the state; the table is parallel to the feature arena, `None`
    /// for non-thickens). A foreign handle stores nothing here (finding 2).
    pub fn set_thicken_state(&mut self, id: FeatureId, state: ThickenState) {
        if id.component() != self.id {
            return;
        }
        let idx = id.index() as usize;
        if self.thicken_states.len() <= idx {
            self.thicken_states.resize(idx + 1, None);
        }
        self.thicken_states[idx] = Some(state);
    }

    /// The stored surface delete face state of a live surface delete face
    /// feature (M-Z §11.2), when it has one. Foreign handles resolve to
    /// nothing here (finding 2).
    #[must_use]
    pub fn surface_delete_face_state(&self, id: FeatureId) -> Option<&SurfaceDeleteFaceState> {
        if id.component() != self.id {
            return None;
        }
        self.surface_delete_face_states
            .get(id.index() as usize)
            .and_then(Option::as_ref)
    }

    /// Mutably borrows the stored surface delete face state of a live surface
    /// delete face feature. Foreign handles resolve to nothing here (finding 2).
    pub fn surface_delete_face_state_mut(
        &mut self,
        id: FeatureId,
    ) -> Option<&mut SurfaceDeleteFaceState> {
        if id.component() != self.id {
            return None;
        }
        self.surface_delete_face_states
            .get_mut(id.index() as usize)
            .and_then(Option::as_mut)
    }

    /// Stores the surface delete face state of a surface delete face feature
    /// (the family `add` path allocates the state; the table is parallel to
    /// the feature arena, `None` for non-members). A foreign handle stores
    /// nothing here (finding 2).
    pub fn set_surface_delete_face_state(&mut self, id: FeatureId, state: SurfaceDeleteFaceState) {
        if id.component() != self.id {
            return;
        }
        let idx = id.index() as usize;
        if self.surface_delete_face_states.len() <= idx {
            self.surface_delete_face_states.resize(idx + 1, None);
        }
        self.surface_delete_face_states[idx] = Some(state);
    }

    /// The stored delete face state of a live delete face feature (A-L §20),
    /// when it has one. Foreign handles resolve to nothing here (finding 2).
    #[must_use]
    pub fn delete_face_state(&self, id: FeatureId) -> Option<&DeleteFaceState> {
        if id.component() != self.id {
            return None;
        }
        self.delete_face_states
            .get(id.index() as usize)
            .and_then(Option::as_ref)
    }

    /// Mutably borrows the stored delete face state of a live delete face
    /// feature. Foreign handles resolve to nothing here (finding 2).
    pub fn delete_face_state_mut(&mut self, id: FeatureId) -> Option<&mut DeleteFaceState> {
        if id.component() != self.id {
            return None;
        }
        self.delete_face_states
            .get_mut(id.index() as usize)
            .and_then(Option::as_mut)
    }

    /// Stores the delete face state of a delete face feature (the family
    /// `add` path allocates the state; the table is parallel to the feature
    /// arena, `None` for non-members). A foreign handle stores nothing here
    /// (finding 2).
    pub fn set_delete_face_state(&mut self, id: FeatureId, state: DeleteFaceState) {
        if id.component() != self.id {
            return;
        }
        let idx = id.index() as usize;
        if self.delete_face_states.len() <= idx {
            self.delete_face_states.resize(idx + 1, None);
        }
        self.delete_face_states[idx] = Some(state);
    }

    /// The stored copy/paste body state of a live copy/paste body feature
    /// (A-L §19), when it has one. Foreign handles resolve to nothing here
    /// (finding 2).
    #[must_use]
    pub fn copy_paste_state(&self, id: FeatureId) -> Option<&CopyPasteState> {
        if id.component() != self.id {
            return None;
        }
        self.copy_paste_states
            .get(id.index() as usize)
            .and_then(Option::as_ref)
    }

    /// Mutably borrows the stored copy/paste body state of a live copy/paste
    /// body feature. Foreign handles resolve to nothing here (finding 2).
    pub fn copy_paste_state_mut(&mut self, id: FeatureId) -> Option<&mut CopyPasteState> {
        if id.component() != self.id {
            return None;
        }
        self.copy_paste_states
            .get_mut(id.index() as usize)
            .and_then(Option::as_mut)
    }

    /// Stores the copy/paste body state of a copy/paste body feature (the
    /// family `add` path allocates the state; the table is parallel to the
    /// feature arena, `None` for non-members). A foreign handle stores
    /// nothing here (finding 2).
    pub fn set_copy_paste_state(&mut self, id: FeatureId, state: CopyPasteState) {
        if id.component() != self.id {
            return;
        }
        let idx = id.index() as usize;
        if self.copy_paste_states.len() <= idx {
            self.copy_paste_states.resize(idx + 1, None);
        }
        self.copy_paste_states[idx] = Some(state);
    }

    /// The stored cut/paste body state of a live cut/paste body feature
    /// (A-L §19), when it has one. Foreign handles resolve to nothing here
    /// (finding 2).
    #[must_use]
    pub fn cut_paste_state(&self, id: FeatureId) -> Option<&CutPasteState> {
        if id.component() != self.id {
            return None;
        }
        self.cut_paste_states
            .get(id.index() as usize)
            .and_then(Option::as_ref)
    }

    /// Mutably borrows the stored cut/paste body state of a live cut/paste
    /// body feature. Foreign handles resolve to nothing here (finding 2).
    pub fn cut_paste_state_mut(&mut self, id: FeatureId) -> Option<&mut CutPasteState> {
        if id.component() != self.id {
            return None;
        }
        self.cut_paste_states
            .get_mut(id.index() as usize)
            .and_then(Option::as_mut)
    }

    /// Stores the cut/paste body state of a cut/paste body feature (the
    /// family `add` path allocates the state; the table is parallel to the
    /// feature arena, `None` for non-members). A foreign handle stores
    /// nothing here (finding 2).
    pub fn set_cut_paste_state(&mut self, id: FeatureId, state: CutPasteState) {
        if id.component() != self.id {
            return;
        }
        let idx = id.index() as usize;
        if self.cut_paste_states.len() <= idx {
            self.cut_paste_states.resize(idx + 1, None);
        }
        self.cut_paste_states[idx] = Some(state);
    }

    /// This component's design identity (A-L §18, CF-164): the scope the derive
    /// family's `createInput` rejects when it equals the source design.
    #[must_use]
    pub const fn design_id(&self) -> DesignId {
        self.design_id
    }

    /// The stored derive state of a live derive feature (A-L §18), when it has
    /// one. Foreign handles resolve to nothing here (finding 2).
    #[must_use]
    pub fn derive_state(&self, id: FeatureId) -> Option<&DeriveState> {
        if id.component() != self.id {
            return None;
        }
        self.derive_states
            .get(id.index() as usize)
            .and_then(Option::as_ref)
    }

    /// Mutably borrows the stored derive state of a live derive feature. Foreign
    /// handles resolve to nothing here (finding 2).
    pub fn derive_state_mut(&mut self, id: FeatureId) -> Option<&mut DeriveState> {
        if id.component() != self.id {
            return None;
        }
        self.derive_states
            .get_mut(id.index() as usize)
            .and_then(Option::as_mut)
    }

    /// Stores the derive state of a derive feature (the family `add` path
    /// allocates the state; the table is parallel to the feature arena, `None`
    /// for non-members). A foreign handle stores nothing here (finding 2).
    pub fn set_derive_state(&mut self, id: FeatureId, state: DeriveState) {
        if id.component() != self.id {
            return;
        }
        let idx = id.index() as usize;
        if self.derive_states.len() <= idx {
            self.derive_states.resize(idx + 1, None);
        }
        self.derive_states[idx] = Some(state);
    }

    /// The stored base feature state of a live base feature (§16), when it has
    /// one. Foreign handles resolve to nothing here (finding 2).
    #[must_use]
    pub fn base_feature_state(&self, id: FeatureId) -> Option<&BaseFeatureState> {
        if id.component() != self.id {
            return None;
        }
        self.base_feature_states
            .get(id.index() as usize)
            .and_then(Option::as_ref)
    }

    /// Whether entities may be edited directly: the design is not parametric,
    /// or a live base feature is between `startEdit` and `finishEdit`.
    #[must_use]
    pub fn allows_direct_edits(&self) -> bool {
        !self.parametric
            || self
                .base_feature_states
                .iter()
                .enumerate()
                .any(|(index, state)| {
                    state.as_ref().is_some_and(BaseFeatureState::is_editing)
                        && self.features.get(index).is_some_and(Option::is_some)
                })
    }

    /// Mutably borrows the stored base feature state of a live base feature.
    /// Foreign handles resolve to nothing here (finding 2).
    pub fn base_feature_state_mut(&mut self, id: FeatureId) -> Option<&mut BaseFeatureState> {
        if id.component() != self.id {
            return None;
        }
        self.base_feature_states
            .get_mut(id.index() as usize)
            .and_then(Option::as_mut)
    }

    /// Stores the base feature state of a base feature (the family `add` path
    /// allocates the state; the table is parallel to the feature arena, `None`
    /// for non-members). A foreign handle stores nothing here (finding 2).
    pub fn set_base_feature_state(&mut self, id: FeatureId, state: BaseFeatureState) {
        if id.component() != self.id {
            return;
        }
        let idx = id.index() as usize;
        if self.base_feature_states.len() <= idx {
            self.base_feature_states.resize(idx + 1, None);
        }
        self.base_feature_states[idx] = Some(state);
    }

    /// The stored form state of a live form feature (§17), when it has one.
    /// Foreign handles resolve to nothing here (finding 2).
    #[must_use]
    pub fn form_state(&self, id: FeatureId) -> Option<&FormState> {
        if id.component() != self.id {
            return None;
        }
        self.form_states
            .get(id.index() as usize)
            .and_then(Option::as_ref)
    }

    /// Mutably borrows the stored form state of a live form feature. Foreign
    /// handles resolve to nothing here (finding 2).
    pub fn form_state_mut(&mut self, id: FeatureId) -> Option<&mut FormState> {
        if id.component() != self.id {
            return None;
        }
        self.form_states
            .get_mut(id.index() as usize)
            .and_then(Option::as_mut)
    }

    /// Stores the form state of a form feature (the family `add` path allocates
    /// the state; the table is parallel to the feature arena, `None` for
    /// non-members). A foreign handle stores nothing here (finding 2).
    pub fn set_form_state(&mut self, id: FeatureId, state: FormState) {
        if id.component() != self.id {
            return;
        }
        let idx = id.index() as usize;
        if self.form_states.len() <= idx {
            self.form_states.resize(idx + 1, None);
        }
        self.form_states[idx] = Some(state);
    }

    /// The stored custom feature state of a live custom feature (§22), when it
    /// has one. Foreign handles resolve to nothing here (finding 2).
    #[must_use]
    pub fn custom_state(&self, id: FeatureId) -> Option<&CustomFeatureState> {
        if id.component() != self.id {
            return None;
        }
        self.custom_states
            .get(id.index() as usize)
            .and_then(Option::as_ref)
    }

    /// Mutably borrows the stored custom feature state of a live custom
    /// feature. Foreign handles resolve to nothing here (finding 2).
    pub fn custom_state_mut(&mut self, id: FeatureId) -> Option<&mut CustomFeatureState> {
        if id.component() != self.id {
            return None;
        }
        self.custom_states
            .get_mut(id.index() as usize)
            .and_then(Option::as_mut)
    }

    /// Stores the custom feature state of a custom feature (the family `add`
    /// path allocates the state; the table is parallel to the feature arena,
    /// `None` for non-members). A foreign handle stores nothing here (finding
    /// 2).
    pub fn set_custom_state(&mut self, id: FeatureId, state: CustomFeatureState) {
        if id.component() != self.id {
            return;
        }
        let idx = id.index() as usize;
        if self.custom_states.len() <= idx {
            self.custom_states.resize(idx + 1, None);
        }
        self.custom_states[idx] = Some(state);
    }

    /// The stored thread state of a live thread feature (§14.3), when it has one.
    /// Foreign handles resolve to nothing here (finding 2).
    #[must_use]
    pub fn thread_state(&self, id: FeatureId) -> Option<&ThreadState> {
        if id.component() != self.id {
            return None;
        }
        self.thread_states
            .get(id.index() as usize)
            .and_then(Option::as_ref)
    }

    /// Mutably borrows the stored thread state of a live thread feature. Foreign handles
    /// resolve to nothing here (finding 2).
    pub fn thread_state_mut(&mut self, id: FeatureId) -> Option<&mut ThreadState> {
        if id.component() != self.id {
            return None;
        }
        self.thread_states
            .get_mut(id.index() as usize)
            .and_then(Option::as_mut)
    }

    /// Stores the thread state of a thread feature (the thread `add` path allocates the
    /// state; the table is parallel to the feature arena, `None` for non-threads). A
    /// foreign handle stores nothing here (finding 2).
    pub fn set_thread_state(&mut self, id: FeatureId, state: ThreadState) {
        if id.component() != self.id {
            return;
        }
        let idx = id.index() as usize;
        if self.thread_states.len() <= idx {
            self.thread_states.resize(idx + 1, None);
        }
        self.thread_states[idx] = Some(state);
    }

    /// The stored trim state of a live trim feature (M-Z §17.1), when it has
    /// one. Foreign handles resolve to nothing here (finding 2).
    #[must_use]
    pub fn trim_state(&self, id: FeatureId) -> Option<&TrimState> {
        if id.component() != self.id {
            return None;
        }
        self.trim_states
            .get(id.index() as usize)
            .and_then(Option::as_ref)
    }

    /// Mutably borrows the stored trim state of a live trim feature. Foreign
    /// handles resolve to nothing here (finding 2).
    pub fn trim_state_mut(&mut self, id: FeatureId) -> Option<&mut TrimState> {
        if id.component() != self.id {
            return None;
        }
        self.trim_states
            .get_mut(id.index() as usize)
            .and_then(Option::as_mut)
    }

    /// Stores the trim state of a trim feature (the trim `add` path allocates
    /// the state; the table is parallel to the feature arena, `None` for
    /// non-trims). A foreign handle stores nothing here (finding 2).
    pub fn set_trim_state(&mut self, id: FeatureId, state: TrimState) {
        if id.component() != self.id {
            return;
        }
        let idx = id.index() as usize;
        if self.trim_states.len() <= idx {
            self.trim_states.resize(idx + 1, None);
        }
        self.trim_states[idx] = Some(state);
    }

    /// The stored unstitch state of a live unstitch feature (M-Z §17.2), when
    /// it has one. Foreign handles resolve to nothing here (finding 2).
    #[must_use]
    pub fn unstitch_state(&self, id: FeatureId) -> Option<&UnstitchState> {
        if id.component() != self.id {
            return None;
        }
        self.unstitch_states
            .get(id.index() as usize)
            .and_then(Option::as_ref)
    }

    /// Mutably borrows the stored unstitch state of a live unstitch feature.
    /// Foreign handles resolve to nothing here (finding 2).
    pub fn unstitch_state_mut(&mut self, id: FeatureId) -> Option<&mut UnstitchState> {
        if id.component() != self.id {
            return None;
        }
        self.unstitch_states
            .get_mut(id.index() as usize)
            .and_then(Option::as_mut)
    }

    /// Stores the unstitch state of an unstitch feature (the unstitch `add`
    /// path allocates the state; the table is parallel to the feature arena,
    /// `None` for non-unstitches). A foreign handle stores nothing here
    /// (finding 2).
    pub fn set_unstitch_state(&mut self, id: FeatureId, state: UnstitchState) {
        if id.component() != self.id {
            return;
        }
        let idx = id.index() as usize;
        if self.unstitch_states.len() <= idx {
            self.unstitch_states.resize(idx + 1, None);
        }
        self.unstitch_states[idx] = Some(state);
    }

    /// The stored untrim state of a live untrim feature (M-Z §17.3), when it
    /// has one. Foreign handles resolve to nothing here (finding 2).
    #[must_use]
    pub fn untrim_state(&self, id: FeatureId) -> Option<&UntrimState> {
        if id.component() != self.id {
            return None;
        }
        self.untrim_states
            .get(id.index() as usize)
            .and_then(Option::as_ref)
    }

    /// Mutably borrows the stored untrim state of a live untrim feature.
    /// Foreign handles resolve to nothing here (finding 2).
    pub fn untrim_state_mut(&mut self, id: FeatureId) -> Option<&mut UntrimState> {
        if id.component() != self.id {
            return None;
        }
        self.untrim_states
            .get_mut(id.index() as usize)
            .and_then(Option::as_mut)
    }

    /// Stores the untrim state of an untrim feature (the untrim `add` path
    /// allocates the state; the table is parallel to the feature arena,
    /// `None` for non-untrims). A foreign handle stores nothing here
    /// (finding 2).
    pub fn set_untrim_state(&mut self, id: FeatureId, state: UntrimState) {
        if id.component() != self.id {
            return;
        }
        let idx = id.index() as usize;
        if self.untrim_states.len() <= idx {
            self.untrim_states.resize(idx + 1, None);
        }
        self.untrim_states[idx] = Some(state);
    }

    /// The stored web state of a live web feature (M-Z §20), when it has one.
    /// Foreign handles resolve to nothing here (finding 2).
    #[must_use]
    pub fn web_state(&self, id: FeatureId) -> Option<&WebState> {
        if id.component() != self.id {
            return None;
        }
        self.web_states
            .get(id.index() as usize)
            .and_then(Option::as_ref)
    }

    /// Mutably borrows the stored web state of a live web feature. Foreign
    /// handles resolve to nothing here (finding 2).
    pub fn web_state_mut(&mut self, id: FeatureId) -> Option<&mut WebState> {
        if id.component() != self.id {
            return None;
        }
        self.web_states
            .get_mut(id.index() as usize)
            .and_then(Option::as_mut)
    }

    /// Stores the web state of a web feature (the web `add` path allocates
    /// the state; the table is parallel to the feature arena, `None` for
    /// non-webs). A foreign handle stores nothing here (finding 2).
    pub fn set_web_state(&mut self, id: FeatureId, state: WebState) {
        if id.component() != self.id {
            return;
        }
        let idx = id.index() as usize;
        if self.web_states.len() <= idx {
            self.web_states.resize(idx + 1, None);
        }
        self.web_states[idx] = Some(state);
    }

    /// The stored volumetric model state of a live model feature, when the
    /// state table carries one (parametric features only, §6.3). Foreign
    /// handles resolve to nothing here (finding 2).
    #[must_use]
    pub fn volumetric_model_state(&self, id: FeatureId) -> Option<&VolumetricModelState> {
        if id.component() != self.id {
            return None;
        }
        self.volumetric_model_states
            .get(id.index() as usize)
            .and_then(Option::as_ref)
    }

    /// Mutably borrows the stored volumetric model state of a live model
    /// feature. Foreign handles resolve to nothing here (finding 2).
    pub fn volumetric_model_state_mut(
        &mut self,
        id: FeatureId,
    ) -> Option<&mut VolumetricModelState> {
        if id.component() != self.id {
            return None;
        }
        self.volumetric_model_states
            .get_mut(id.index() as usize)
            .and_then(Option::as_mut)
    }

    /// Stores the volumetric model state of a model feature (the `add` path
    /// allocates the state; the table is parallel to the feature arena,
    /// `None` for non-models). A foreign handle stores nothing here
    /// (finding 2).
    pub fn set_volumetric_model_state(&mut self, id: FeatureId, state: VolumetricModelState) {
        if id.component() != self.id {
            return;
        }
        let idx = id.index() as usize;
        if self.volumetric_model_states.len() <= idx {
            self.volumetric_model_states.resize(idx + 1, None);
        }
        self.volumetric_model_states[idx] = Some(state);
    }

    /// The stored volumetric custom state of a live custom feature (custom
    /// features are parametric-only, §6.3). Foreign handles resolve to
    /// nothing here (finding 2).
    #[must_use]
    pub fn volumetric_custom_state(&self, id: FeatureId) -> Option<&VolumetricCustomState> {
        if id.component() != self.id {
            return None;
        }
        self.volumetric_custom_states
            .get(id.index() as usize)
            .and_then(Option::as_ref)
    }

    /// Mutably borrows the stored volumetric custom state of a live custom
    /// feature. Foreign handles resolve to nothing here (finding 2).
    pub fn volumetric_custom_state_mut(
        &mut self,
        id: FeatureId,
    ) -> Option<&mut VolumetricCustomState> {
        if id.component() != self.id {
            return None;
        }
        self.volumetric_custom_states
            .get_mut(id.index() as usize)
            .and_then(Option::as_mut)
    }

    /// Stores the volumetric custom state of a custom feature (the `add` path
    /// allocates the state; the table is parallel to the feature arena,
    /// `None` for non-customs). A foreign handle stores nothing here
    /// (finding 2).
    pub fn set_volumetric_custom_state(&mut self, id: FeatureId, state: VolumetricCustomState) {
        if id.component() != self.id {
            return;
        }
        let idx = id.index() as usize;
        if self.volumetric_custom_states.len() <= idx {
            self.volumetric_custom_states.resize(idx + 1, None);
        }
        self.volumetric_custom_states[idx] = Some(state);
    }

    /// The stored to-mesh state of a live to-mesh feature, when the state
    /// table carries one (parametric features only, §6.3). Foreign handles
    /// resolve to nothing here (finding 2).
    #[must_use]
    pub fn volumetric_model_to_mesh_state(
        &self,
        id: FeatureId,
    ) -> Option<&VolumetricModelToMeshState> {
        if id.component() != self.id {
            return None;
        }
        self.volumetric_model_to_mesh_states
            .get(id.index() as usize)
            .and_then(Option::as_ref)
    }

    /// Mutably borrows the stored to-mesh state of a live to-mesh feature.
    /// Foreign handles resolve to nothing here (finding 2).
    pub fn volumetric_model_to_mesh_state_mut(
        &mut self,
        id: FeatureId,
    ) -> Option<&mut VolumetricModelToMeshState> {
        if id.component() != self.id {
            return None;
        }
        self.volumetric_model_to_mesh_states
            .get_mut(id.index() as usize)
            .and_then(Option::as_mut)
    }

    /// Stores the to-mesh state of a to-mesh feature (the `add` path allocates
    /// the state; the table is parallel to the feature arena, `None` for
    /// non-to-meshes). A foreign handle stores nothing here (finding 2).
    pub fn set_volumetric_model_to_mesh_state(
        &mut self,
        id: FeatureId,
        state: VolumetricModelToMeshState,
    ) {
        if id.component() != self.id {
            return;
        }
        let idx = id.index() as usize;
        if self.volumetric_model_to_mesh_states.len() <= idx {
            self.volumetric_model_to_mesh_states.resize(idx + 1, None);
        }
        self.volumetric_model_to_mesh_states[idx] = Some(state);
    }

    /// The stored OffsetFaces state of a live offset-faces feature, when the
    /// state table carries one (parametric features only, §6.3). Foreign
    /// handles resolve to nothing here (finding 2).
    #[must_use]
    pub fn offset_faces_state(&self, id: FeatureId) -> Option<&OffsetFacesState> {
        if id.component() != self.id {
            return None;
        }
        self.offset_faces_states
            .get(id.index() as usize)
            .and_then(Option::as_ref)
    }

    /// Mutably borrows the stored OffsetFaces state of a live offset-faces
    /// feature. Foreign handles resolve to nothing here (finding 2).
    pub fn offset_faces_state_mut(&mut self, id: FeatureId) -> Option<&mut OffsetFacesState> {
        if id.component() != self.id {
            return None;
        }
        self.offset_faces_states
            .get_mut(id.index() as usize)
            .and_then(Option::as_mut)
    }

    /// Stores the OffsetFaces state of an offset-faces feature (the `add`
    /// path allocates the state; the table is parallel to the feature arena,
    /// `None` for non-offset-faces). A foreign handle stores nothing here
    /// (finding 2).
    pub fn set_offset_faces_state(&mut self, id: FeatureId, state: OffsetFacesState) {
        if id.component() != self.id {
            return;
        }
        let idx = id.index() as usize;
        if self.offset_faces_states.len() <= idx {
            self.offset_faces_states.resize(idx + 1, None);
        }
        self.offset_faces_states[idx] = Some(state);
    }

    /// The stored ReplaceFace state of a live replace-face feature, when the
    /// state table carries one (parametric features only, §6.3). Foreign
    /// handles resolve to nothing here (finding 2).
    #[must_use]
    pub fn replace_face_state(&self, id: FeatureId) -> Option<&ReplaceFaceState> {
        if id.component() != self.id {
            return None;
        }
        self.replace_face_states
            .get(id.index() as usize)
            .and_then(Option::as_ref)
    }

    /// Mutably borrows the stored ReplaceFace state of a live replace-face
    /// feature. Foreign handles resolve to nothing here (finding 2).
    pub fn replace_face_state_mut(&mut self, id: FeatureId) -> Option<&mut ReplaceFaceState> {
        if id.component() != self.id {
            return None;
        }
        self.replace_face_states
            .get_mut(id.index() as usize)
            .and_then(Option::as_mut)
    }

    /// Stores the ReplaceFace state of a replace-face feature (the `add` path
    /// allocates the state; the table is parallel to the feature arena, `None`
    /// for non-replace-faces). A foreign handle stores nothing here
    /// (finding 2).
    pub fn set_replace_face_state(&mut self, id: FeatureId, state: ReplaceFaceState) {
        if id.component() != self.id {
            return;
        }
        let idx = id.index() as usize;
        if self.replace_face_states.len() <= idx {
            self.replace_face_states.resize(idx + 1, None);
        }
        self.replace_face_states[idx] = Some(state);
    }

    /// The stored ReverseNormal state of a live reverse-normal feature, when
    /// the state table carries one (parametric features only, §6.3). Foreign
    /// handles resolve to nothing here (finding 2).
    #[must_use]
    pub fn reverse_normal_state(&self, id: FeatureId) -> Option<&ReverseNormalState> {
        if id.component() != self.id {
            return None;
        }
        self.reverse_normal_states
            .get(id.index() as usize)
            .and_then(Option::as_ref)
    }

    /// Mutably borrows the stored ReverseNormal state of a live
    /// reverse-normal feature. Foreign handles resolve to nothing here
    /// (finding 2).
    pub fn reverse_normal_state_mut(&mut self, id: FeatureId) -> Option<&mut ReverseNormalState> {
        if id.component() != self.id {
            return None;
        }
        self.reverse_normal_states
            .get_mut(id.index() as usize)
            .and_then(Option::as_mut)
    }

    /// Stores the ReverseNormal state of a reverse-normal feature (the `add`
    /// path allocates the state; the table is parallel to the feature arena,
    /// `None` for non-reverse-normals). A foreign handle stores nothing here
    /// (finding 2).
    pub fn set_reverse_normal_state(&mut self, id: FeatureId, state: ReverseNormalState) {
        if id.component() != self.id {
            return;
        }
        let idx = id.index() as usize;
        if self.reverse_normal_states.len() <= idx {
            self.reverse_normal_states.resize(idx + 1, None);
        }
        self.reverse_normal_states[idx] = Some(state);
    }

    /// The stored Remove state of a live remove feature (Remove never reaches
    /// a direct design, §3.5). Foreign handles resolve to nothing here
    /// (finding 2).
    #[must_use]
    pub fn remove_state(&self, id: FeatureId) -> Option<&RemoveState> {
        if id.component() != self.id {
            return None;
        }
        self.remove_states
            .get(id.index() as usize)
            .and_then(Option::as_ref)
    }

    /// Mutably borrows the stored Remove state of a live remove feature.
    /// Foreign handles resolve to nothing here (finding 2).
    pub fn remove_state_mut(&mut self, id: FeatureId) -> Option<&mut RemoveState> {
        if id.component() != self.id {
            return None;
        }
        self.remove_states
            .get_mut(id.index() as usize)
            .and_then(Option::as_mut)
    }

    /// Stores the Remove state of a remove feature (the `add` path allocates
    /// the state; the table is parallel to the feature arena, `None` for
    /// non-removes). A foreign handle stores nothing here (finding 2).
    pub fn set_remove_state(&mut self, id: FeatureId, state: RemoveState) {
        if id.component() != self.id {
            return;
        }
        let idx = id.index() as usize;
        if self.remove_states.len() <= idx {
            self.remove_states.resize(idx + 1, None);
        }
        self.remove_states[idx] = Some(state);
    }

    // ---------------------------------------------------------------------
    // §3.5 Remove timeline effect
    // ---------------------------------------------------------------------

    /// Whether a Remove node at timeline slot `slot` is active in the current
    /// timeline state: the marker has passed it (`slot < marker`), or no
    /// rollback is active and the design has a timeline (the marker sits at
    /// the end, so every node is ahead of it).
    fn remove_node_active(&self, slot: usize) -> bool {
        match self.marker {
            Some(m) => slot < m,
            None => true,
        }
    }

    /// §3.5 timeline effect: whether `item` is removed in the current timeline
    /// state. The removed body or occurrence stays in earlier timeline states
    /// and is absent from the end of the Remove feature onward: the item is
    /// removed only while a Remove node targeting it is active (the marker has
    /// passed it, or no rollback is active). Rolling back before the node (the
    /// marker at or before it) restores the item. A suppressed Remove is
    /// excluded from compute (§3.1) and removes nothing; a direct design has
    /// no timeline and no Remove feature (§3.5: `add` always fails there).
    #[must_use]
    pub fn is_item_removed(&self, item: RemoveItem) -> bool {
        if !self.parametric {
            return false;
        }
        self.features.iter().flatten().any(|f| {
            f.class() == FeatureClass::Remove
                && !f.is_suppressed()
                && f.timeline_slot
                    .is_some_and(|slot| self.remove_node_active(slot))
                && self
                    .remove_state(f.id())
                    .is_some_and(|state| state.item() == &item)
        })
    }

    /// §3.5 resolution: whether a body is visible in the current timeline
    /// state. The body is absent when an active Remove node targets it and
    /// present otherwise; rolling the marker back before the node restores
    /// it.
    #[must_use]
    pub fn is_body_removed(&self, body: BodyId) -> bool {
        self.is_item_removed(RemoveItem::Body(body))
    }

    /// §3.5 body resolution: resolve `body` in this component in the current
    /// timeline state — `Some(body)` when the body belongs to this
    /// component's topology arena (registered by the topology layer,
    /// [`Component::register_body`]) and is visible; `None` for a body the
    /// component does not own (foreign, never allocated or deleted) and for a
    /// body an active Remove node has removed (absent from the end of the
    /// Remove node onward; it rolls back with it).
    #[must_use]
    pub fn resolve_body(&self, body: BodyId) -> Option<BodyId> {
        (self.owns_body(body) && !self.is_body_removed(body)).then_some(body)
    }

    /// §3.5: the body-input check every body-taking feature runs before it
    /// creates or edits a feature: a body an active Remove node has removed
    /// is absent in the current timeline state and cannot be consumed (code
    /// 3). A body the topology layer never registered keeps the settled
    /// handle-layer assumption (the family's own checks decide it); the
    /// families that require a registered body resolve through
    /// [`Component::resolve_body`].
    ///
    /// # Errors
    /// Code 3 when any of `bodies` is removed in the current timeline state.
    pub(crate) fn check_body_inputs<'b>(
        &self,
        bodies: impl IntoIterator<Item = &'b BodyId>,
    ) -> Result<(), FeatureError> {
        if bodies.into_iter().any(|body| self.is_body_removed(*body)) {
            return Err(FeatureError::InvalidArgument("removed body"));
        }
        Ok(())
    }

    /// §3.5: the occurrence-input check every occurrence-taking feature runs
    /// before it creates or edits a feature (pattern and mirror entities, the
    /// creation occurrence): an occurrence an active Remove has removed is
    /// absent in the current timeline state and cannot be consumed (code 3).
    ///
    /// # Errors
    /// Code 3 when any of `occurrences` is removed in the current timeline
    /// state.
    pub(crate) fn check_occurrence_inputs<'o>(
        &self,
        occurrences: impl IntoIterator<Item = &'o OccurrenceId>,
    ) -> Result<(), FeatureError> {
        if occurrences
            .into_iter()
            .any(|occurrence| self.is_occurrence_removed(*occurrence))
        {
            return Err(FeatureError::InvalidArgument("removed occurrence"));
        }
        Ok(())
    }

    // ---------------------------------------------------------------------
    // The component's asset tables (§3.5 resolution scope, §19)
    // ---------------------------------------------------------------------

    /// Registers `body` as a body of this component's topology arena (the
    /// topology layer's body-creation event).
    pub fn register_body(&mut self, body: BodyId) {
        self.bodies.insert(body);
    }

    /// Unregisters `body` (the topology layer's body-deletion event): it no
    /// longer resolves here. Returns whether it was registered.
    pub fn unregister_body(&mut self, body: BodyId) -> bool {
        self.body_geometries.remove(&body);
        self.bodies.remove(&body)
    }

    /// Registers `body` with its geometry (the topology layer's body-creation
    /// event for a body whose shape is known): the handle resolves here and
    /// the sketch-driven computes (M-Z §9) can read the shape.
    pub fn register_body_geometry(&mut self, body: BodyId, geometry: cw_brep::BRepBody) {
        self.bodies.insert(body);
        self.body_geometries.insert(body, geometry);
    }

    /// Registers the geometry of a construction plane (the geometry layer's
    /// plane-creation event): to-entity extents that name the plane terminate
    /// on it.
    pub fn register_plane_geometry(
        &mut self,
        plane: crate::extent::PlaneId,
        geometry: cw_geom::Plane,
    ) {
        self.plane_geometries.insert(plane, geometry);
    }

    /// The geometry of a registered construction plane.
    #[must_use]
    pub fn plane_geometry(&self, plane: crate::extent::PlaneId) -> Option<&cw_geom::Plane> {
        self.plane_geometries.get(&plane)
    }

    /// The registered construction planes in plane-id order.
    pub(crate) fn plane_geometries_by_id(&self) -> Vec<(crate::extent::PlaneId, &cw_geom::Plane)> {
        let mut out: Vec<_> = self
            .plane_geometries
            .iter()
            .map(|(id, p)| (*id, p))
            .collect();
        out.sort_by_key(|(id, _)| *id);
        out
    }

    /// Registers the geometry of a construction axis (the geometry layer's
    /// axis-creation event).
    pub fn register_axis_geometry(
        &mut self,
        axis: crate::sweep::ConstructionAxisId,
        geometry: cw_geom::InfiniteLine3D,
    ) {
        self.axis_geometries.insert(axis, geometry);
    }

    /// Adds a sketch curve with its model-space geometry and returns its id.
    pub fn add_sketch_curve(&mut self, geometry: cw_geom::Curve3D) -> crate::loft::SketchCurveId {
        let index = self
            .sketch_curve_geometries
            .keys()
            .map(|k| k.1 + 1)
            .max()
            .unwrap_or(0);
        let id = crate::loft::SketchCurveId(self.id, index);
        self.sketch_curve_geometries.insert(id, geometry);
        id
    }

    /// Adds a sketch point at a model-space position and returns its id.
    pub fn add_sketch_point(&mut self, position: cw_math::Point3) -> crate::loft::SketchPointId {
        let index = self
            .sketch_point_positions
            .keys()
            .map(|k| k.1 + 1)
            .max()
            .unwrap_or(0);
        let id = crate::loft::SketchPointId(self.id, index);
        self.sketch_point_positions.insert(id, position);
        id
    }

    /// Adds a construction point at a position and returns its id.
    pub fn add_construction_point(
        &mut self,
        position: cw_math::Point3,
    ) -> crate::loft::ConstructionPointId {
        let index = self
            .construction_point_positions
            .keys()
            .map(|k| k.1 + 1)
            .max()
            .unwrap_or(0);
        let id = crate::loft::ConstructionPointId(self.id, index);
        self.construction_point_positions.insert(id, position);
        id
    }

    /// Registers the model-space geometry of a sketch curve.
    pub fn register_sketch_curve_geometry(
        &mut self,
        curve: crate::loft::SketchCurveId,
        geometry: cw_geom::Curve3D,
    ) {
        self.sketch_curve_geometries.insert(curve, geometry);
    }

    /// Records the bodies a body-editing feature read at its timeline
    /// position.
    pub(crate) fn set_feature_inputs(
        &mut self,
        id: FeatureId,
        inputs: crate::body_ops::InputSnapshot,
    ) {
        self.feature_inputs.insert(id, inputs);
    }

    /// The bodies a body-editing feature read at its timeline position.
    pub(crate) fn feature_inputs(&self, id: FeatureId) -> Option<&crate::body_ops::InputSnapshot> {
        self.feature_inputs.get(&id)
    }

    /// Registers the plane normal of the sketch a sketch curve lies in.
    pub fn register_sketch_curve_normal(
        &mut self,
        curve: crate::loft::SketchCurveId,
        normal: cw_math::Vector3,
    ) {
        self.sketch_curve_normals.insert(curve, normal);
    }

    /// The registered plane normal of the sketch a sketch curve lies in.
    #[must_use]
    pub fn sketch_curve_normal(
        &self,
        curve: crate::loft::SketchCurveId,
    ) -> Option<cw_math::Vector3> {
        self.sketch_curve_normals.get(&curve).copied()
    }

    /// The registered geometry of a sketch curve.
    #[must_use]
    pub fn sketch_curve_geometry(
        &self,
        curve: crate::loft::SketchCurveId,
    ) -> Option<&cw_geom::Curve3D> {
        self.sketch_curve_geometries.get(&curve)
    }

    /// Records the sketch points at the start and end of an open sketch curve.
    pub fn set_sketch_curve_ends(
        &mut self,
        curve: crate::loft::SketchCurveId,
        start: crate::loft::SketchPointId,
        end: crate::loft::SketchPointId,
    ) {
        self.sketch_curve_ends.insert(curve, (start, end));
    }

    /// The sketch points at the start and end of a sketch curve, when
    /// recorded.
    #[must_use]
    pub fn sketch_curve_ends(
        &self,
        curve: crate::loft::SketchCurveId,
    ) -> Option<(crate::loft::SketchPointId, crate::loft::SketchPointId)> {
        self.sketch_curve_ends.get(&curve).copied()
    }

    /// Adds a coincident constraint between two sketch points: their groups
    /// merge.
    pub fn add_coincident_constraint(
        &mut self,
        a: crate::loft::SketchPointId,
        b: crate::loft::SketchPointId,
    ) {
        let (ga, gb) = (self.coincident_root(a), self.coincident_root(b));
        if ga != gb {
            self.coincident_groups.insert(gb, ga);
        }
    }

    fn coincident_root(&self, mut point: crate::loft::SketchPointId) -> crate::loft::SketchPointId {
        while let Some(next) = self.coincident_groups.get(&point) {
            if *next == point {
                break;
            }
            point = *next;
        }
        point
    }

    /// Whether two sketch points meet: the same point, or points of one
    /// coincident-constraint group.
    #[must_use]
    pub fn sketch_points_meet(
        &self,
        a: crate::loft::SketchPointId,
        b: crate::loft::SketchPointId,
    ) -> bool {
        self.coincident_root(a) == self.coincident_root(b)
    }

    /// Registers the model-space position of a sketch point.
    pub fn register_sketch_point_position(
        &mut self,
        point: crate::loft::SketchPointId,
        position: cw_math::Point3,
    ) {
        self.sketch_point_positions.insert(point, position);
    }

    /// The registered position of a sketch point.
    #[must_use]
    pub fn sketch_point_position(
        &self,
        point: crate::loft::SketchPointId,
    ) -> Option<cw_math::Point3> {
        self.sketch_point_positions.get(&point).copied()
    }

    /// Registers the position of a construction point.
    pub fn register_construction_point_position(
        &mut self,
        point: crate::loft::ConstructionPointId,
        position: cw_math::Point3,
    ) {
        self.construction_point_positions.insert(point, position);
    }

    /// The registered position of a construction point.
    #[must_use]
    pub fn construction_point_position(
        &self,
        point: crate::loft::ConstructionPointId,
    ) -> Option<cw_math::Point3> {
        self.construction_point_positions.get(&point).copied()
    }

    /// The geometry of a registered construction axis.
    #[must_use]
    pub fn axis_geometry(
        &self,
        axis: crate::sweep::ConstructionAxisId,
    ) -> Option<&cw_geom::InfiniteLine3D> {
        self.axis_geometries.get(&axis)
    }

    /// Registers the plane normal of a sketch (the sketch layer's sketch-creation
    /// event).
    pub fn register_sketch_normal(
        &mut self,
        sketch: crate::hole::SketchRef,
        normal: cw_math::Vector3,
    ) {
        self.sketch_normals.insert(sketch, normal);
    }

    /// The registered plane normal of a sketch.
    #[must_use]
    pub fn sketch_normal(&self, sketch: crate::hole::SketchRef) -> Option<cw_math::Vector3> {
        self.sketch_normals.get(&sketch).copied()
    }

    /// The bodies with geometry that resolve in the current timeline state, in
    /// handle order (the candidates of a body search).
    #[must_use]
    pub fn resolved_body_geometries(&self) -> Vec<(BodyId, &cw_brep::BRepBody)> {
        let mut out: Vec<(BodyId, &cw_brep::BRepBody)> = self
            .body_geometries
            .iter()
            .filter(|(id, _)| self.resolve_body(**id).is_some())
            .map(|(id, g)| (*id, g))
            .collect();
        out.sort_by_key(|(id, _)| id.index());
        out
    }

    /// The one resolved body whose geometry holds a face with this id: `None`
    /// when no body, or more than one, does.
    #[must_use]
    pub fn face_owner(&self, face: cw_topology::FaceId) -> Option<(BodyId, &cw_brep::BRepBody)> {
        self.unique_owner(|body| body.face(face).is_some())
    }

    /// The one resolved body whose geometry holds an edge with this id: `None`
    /// when no body, or more than one, does.
    #[must_use]
    pub fn edge_owner(&self, edge: cw_topology::EdgeId) -> Option<(BodyId, &cw_brep::BRepBody)> {
        self.unique_owner(|body| body.edge(edge).is_some())
    }

    /// The one resolved body whose geometry holds a loop with this id.
    #[must_use]
    pub fn loop_owner(&self, id: cw_topology::LoopId) -> Option<(BodyId, &cw_brep::BRepBody)> {
        self.unique_owner(|body| body.topology().loop_(id).is_some())
    }

    /// The one resolved body whose geometry holds a vertex with this id.
    #[must_use]
    pub fn vertex_owner(
        &self,
        vertex: cw_topology::VertexId,
    ) -> Option<(BodyId, &cw_brep::BRepBody)> {
        self.unique_owner(|body| body.topology().vertex(vertex).is_some())
    }

    /// Replaces the geometry of a registered body (a feature's result).
    pub(crate) fn replace_body_geometry(&mut self, body: BodyId, geometry: cw_brep::BRepBody) {
        self.body_geometries.insert(body, geometry);
    }

    /// Stores a feature's compute result with its health and message.
    pub(crate) fn store_computed(
        &mut self,
        id: FeatureId,
        result: Computed,
        health: crate::feature::FeatureHealthState,
        message: String,
    ) {
        if let Some(f) = self.feature_mut(id) {
            f.compute_health = health;
            f.error_or_warning_message = message;
        }
        let idx = id.index() as usize;
        if self.computed.len() <= idx {
            self.computed.resize(idx + 1, None);
        }
        self.computed[idx] = Some(result);
    }

    pub(crate) fn clear_body_result(&mut self, id: FeatureId) {
        self.result_bodies.remove(&id);
        self.new_component_results.remove(&id);
        if let Some(slot) = self.computed.get_mut(id.index() as usize) {
            *slot = None;
        }
    }

    /// Section builders emit the walls first, followed by any caps.
    pub(crate) fn record_section_faces(
        &mut self,
        id: FeatureId,
        operation: crate::extrude::FeatureOperations,
        start: bool,
        end: bool,
    ) {
        use crate::extrude::FeatureOperations::{
            NewBodyFeatureOperation, NewComponentFeatureOperation,
        };
        if !matches!(
            operation,
            NewBodyFeatureOperation | NewComponentFeatureOperation
        ) {
            return;
        }
        let Some(Some(computed)) = self.computed.get_mut(id.index() as usize) else {
            return;
        };
        let Some(topo) = &computed.topology else {
            return;
        };
        let mut faces: Vec<_> = topo
            .parts()
            .faces
            .iter()
            .enumerate()
            .map(|(i, _)| cw_topology::FaceId::new(i as u32))
            .collect();
        if end {
            computed.end_faces = faces.pop().into_iter().collect();
        }
        if start {
            computed.start_faces = faces.pop().into_iter().collect();
        }
        computed.side_faces = faces;
    }

    fn unique_owner(
        &self,
        holds: impl Fn(&cw_brep::BRepBody) -> bool,
    ) -> Option<(BodyId, &cw_brep::BRepBody)> {
        let mut found = self
            .resolved_body_geometries()
            .into_iter()
            .filter(|(_, body)| holds(body));
        match (found.next(), found.next()) {
            (Some(owner), None) => Some(owner),
            _ => None,
        }
    }

    /// The geometry of a registered body that resolves in the current
    /// timeline state (§3.5): `None` for a body that does not resolve or was
    /// registered without geometry.
    #[must_use]
    pub fn body_geometry(&self, body: BodyId) -> Option<&cw_brep::BRepBody> {
        self.resolve_body(body)?;
        self.body_geometries.get(&body)
    }

    /// The stored state of a live sketch-driven feature (M-Z §9), when it has
    /// one. Foreign handles resolve to nothing here (finding 2).
    #[must_use]
    pub(crate) fn sketch_driven_state(
        &self,
        id: FeatureId,
    ) -> Option<&crate::sketch_driven::SketchDrivenState> {
        if id.component() != self.id {
            return None;
        }
        self.sketch_driven_states
            .get(id.index() as usize)
            .and_then(Option::as_ref)
    }

    /// Mutably borrows the stored state of a live sketch-driven feature.
    /// Foreign handles resolve to nothing here (finding 2).
    pub(crate) fn sketch_driven_state_mut(
        &mut self,
        id: FeatureId,
    ) -> Option<&mut crate::sketch_driven::SketchDrivenState> {
        if id.component() != self.id {
            return None;
        }
        self.sketch_driven_states
            .get_mut(id.index() as usize)
            .and_then(Option::as_mut)
    }

    /// Stores the state of a sketch-driven feature (the family `add` paths
    /// allocate it). A foreign handle stores nothing here (finding 2).
    pub(crate) fn set_sketch_driven_state(
        &mut self,
        id: FeatureId,
        state: crate::sketch_driven::SketchDrivenState,
    ) {
        if id.component() != self.id {
            return;
        }
        let idx = id.index() as usize;
        if self.sketch_driven_states.len() <= idx {
            self.sketch_driven_states.resize(idx + 1, None);
        }
        self.sketch_driven_states[idx] = Some(state);
    }

    /// Whether `body` is a registered body of this component.
    #[must_use]
    pub fn owns_body(&self, body: BodyId) -> bool {
        self.bodies.contains(&body)
    }

    /// The bodies a body-editing feature left as its result (the edited
    /// body first, then the bodies it created); empty for a feature that has
    /// not computed.
    #[must_use]
    pub fn result_bodies(&self, id: FeatureId) -> &[BodyId] {
        self.result_bodies.get(&id).map_or(&[], Vec::as_slice)
    }

    /// Records the bodies a feature left as its result.
    pub(crate) fn set_result_bodies(&mut self, id: FeatureId, bodies: Vec<BodyId>) {
        self.result_bodies.insert(id, bodies);
    }

    /// The occurrence of the new component a feature created and the bodies
    /// it placed there; `None` when the feature made no new component.
    #[must_use]
    pub fn new_component_result(
        &self,
        id: FeatureId,
    ) -> Option<(crate::assembly::OccurrenceId, &[BodyId])> {
        self.new_component_results
            .get(&id)
            .map(|(o, b)| (*o, b.as_slice()))
    }

    /// Records the new component a feature created and its bodies.
    pub(crate) fn set_new_component_result(
        &mut self,
        id: FeatureId,
        occurrence: crate::assembly::OccurrenceId,
        bodies: Vec<BodyId>,
    ) {
        self.new_component_results.insert(id, (occurrence, bodies));
    }

    /// The registered bodies of this component's topology arena, in id
    /// order.
    pub fn registered_bodies(&self) -> impl Iterator<Item = BodyId> + '_ {
        let mut ids: Vec<BodyId> = self.bodies.iter().copied().collect();
        ids.sort_by_key(|b| b.index());
        ids.into_iter()
    }

    /// Registers the mesh body `mesh` (raw handle, CF-165) as this
    /// component's (the mesh layer's creation event).
    pub fn register_mesh_body(&mut self, mesh: u64) {
        self.mesh_bodies.insert(mesh);
    }

    /// Unregisters the mesh body `mesh` (its deletion event). Returns whether
    /// it was registered.
    pub fn unregister_mesh_body(&mut self, mesh: u64) -> bool {
        self.mesh_bodies.remove(&mesh)
    }

    /// Whether the mesh body `mesh` is a registered mesh body of this
    /// component.
    #[must_use]
    pub fn owns_mesh_body(&self, mesh: u64) -> bool {
        self.mesh_bodies.contains(&mesh)
    }

    /// Registers the volumetric model `model` (raw handle, CF-165) as this
    /// component's (the volume layer's model-creation event).
    pub fn register_volumetric_model(&mut self, model: u64) {
        self.volumetric_models.insert(model);
    }

    /// Unregisters the volumetric model `model` (its deletion event).
    /// Returns whether it was registered.
    pub fn unregister_volumetric_model(&mut self, model: u64) -> bool {
        self.volumetric_models.remove(&model)
    }

    /// Whether the volumetric model `model` is a registered model of this
    /// component.
    #[must_use]
    pub fn owns_volumetric_model(&self, model: u64) -> bool {
        self.volumetric_models.contains(&model)
    }

    /// §3.5 resolution: whether an occurrence is visible in the current
    /// timeline state — absent when an active Remove node targets it.
    #[must_use]
    pub fn is_occurrence_removed(&self, occurrence: OccurrenceId) -> bool {
        self.is_item_removed(RemoveItem::Occurrence(occurrence))
    }

    /// §3.5 occurrence resolution: resolve `occurrence` in the current
    /// timeline state — `Some(occurrence)` when it is allocated by this
    /// component (the §1.3 resolution scope) and visible, `None` for a
    /// foreign, unallocated or removed occurrence.
    #[must_use]
    pub fn resolve_occurrence(&self, occurrence: OccurrenceId) -> Option<OccurrenceId> {
        if occurrence.component() != self.id || occurrence.index() >= self.occurrences_allocated {
            return None;
        }
        (!self.is_occurrence_removed(occurrence)).then_some(occurrence)
    }

    /// §3.5 enumeration: the occurrences allocated by this component in
    /// allocation order that are visible in the current timeline state — a
    /// removed occurrence is absent and rolls back with its Remove node.
    pub fn live_occurrences(&self) -> impl Iterator<Item = OccurrenceId> + '_ {
        (0..self.occurrences_allocated)
            .map(move |index| OccurrenceId(self.id, index))
            .filter(|occurrence| !self.is_occurrence_removed(*occurrence))
    }

    /// The settled compute result of a live extrude feature, when the compute layer has
    /// run for it. Foreign handles resolve to nothing here (finding 2).
    #[must_use]
    pub fn computed(&self, id: FeatureId) -> Option<&Computed> {
        if id.component() != self.id {
            return None;
        }
        self.computed
            .get(id.index() as usize)
            .and_then(Option::as_ref)
    }

    /// Runs the extrude compute layer for a feature (§5 dispatch: the settled volume,
    /// radii and face grouping): reads the feature's stored extrude state, settles the
    /// shape and stores the result. Fails with code 2 when the feature has no stored
    /// extrude state, and with the compute layer's own error when the settled shape
    /// cannot be built.
    pub fn compute_extrude(&mut self, id: FeatureId) -> Result<Computed, FeatureError> {
        let Some(state) = self.extrude_state(id).cloned() else {
            return Err(FeatureError::InternalValidation(
                "compute of a feature without extrude state",
            ));
        };
        let (result, warning) = crate::compute::compute_extrude(self, &state)?;
        // A side that failed while the other one built leaves a warning on the feature.
        if let Some(f) = self.feature_mut(id) {
            match warning {
                Some(message) => {
                    f.compute_health =
                        crate::feature::FeatureHealthState::WarningFeatureHealthState;
                    f.error_or_warning_message = message;
                }
                None => {
                    f.compute_health =
                        crate::feature::FeatureHealthState::HealthyFeatureHealthState;
                    f.error_or_warning_message.clear();
                }
            }
        }
        let idx = id.index() as usize;
        if self.computed.len() <= idx {
            self.computed.resize(idx + 1, None);
        }
        self.computed[idx] = Some(result.clone());
        Ok(result)
    }

    /// Runs the hole compute layer for a feature (§6 + U-HO9 dispatch): settles the
    /// cut volume — the bore cylinder, the drill-tip cone and the counterbore or
    /// countersink head, joined into one tool body — and stores the
    /// result. Fails with code 2 when the feature has no stored hole state, and with
    /// the compute layer's own error when the settled shape cannot be built.
    pub fn compute_hole(&mut self, id: FeatureId) -> Result<Computed, FeatureError> {
        if self.hole_state(id).is_none() {
            return Err(FeatureError::InternalValidation(
                "compute of a feature without hole state",
            ));
        }
        let result = crate::compute::compute_hole(self, id)?;
        let idx = id.index() as usize;
        if self.computed.len() <= idx {
            self.computed.resize(idx + 1, None);
        }
        self.computed[idx] = Some(result.clone());
        Ok(result)
    }

    /// Runs the fillet compute for a feature (§7): removes the fillet from the
    /// registered body that owns its edges and stores the result
    /// ([`crate::compute::compute_blend`]). A failure that leaves the body
    /// unchanged sets the feature's health to an error carrying the failure's
    /// key; a success makes it healthy.
    ///
    /// # Errors
    /// Code 2 when the feature has no stored fillet state, and the compute's own
    /// error when the blend is not a settled shape.
    pub fn compute_fillet(&mut self, id: FeatureId) -> Result<Computed, FeatureError> {
        use crate::compute::{BlendFamily, BlendProfile, BlendSet};
        use crate::fillet::{FilletEdgeSetKind, FilletFeatureTypes};
        let Some(state) = self.fillet_state(id) else {
            return Err(FeatureError::InternalValidation(
                "compute of a feature without fillet state",
            ));
        };
        let (family, sets, faces) = match state.fillet_feature_type() {
            FilletFeatureTypes::FilletFeatureType => {
                let sets = state
                    .edge_sets()
                    .iter()
                    .map(|set| BlendSet {
                        entities: set.edges().to_vec(),
                        profile: match set.kind() {
                            FilletEdgeSetKind::ConstantRadius => {
                                BlendProfile::Round(set.radius_param())
                            }
                            FilletEdgeSetKind::ChordLength => {
                                BlendProfile::Chord(set.chord_length_param())
                            }
                            FilletEdgeSetKind::Asymmetric | FilletEdgeSetKind::VariableRadius => {
                                BlendProfile::Unsettled
                            }
                        },
                        weight: set.tangency_weight_param(),
                    })
                    .collect();
                (BlendFamily::Fillet, sets, Vec::new())
            }
            FilletFeatureTypes::FullRoundFilletFeatureType => {
                let face_sets = state.face_sets();
                let faces = (0..face_sets.count())
                    .filter_map(|i| face_sets.item(i))
                    .flat_map(|set| {
                        set.center_face()
                            .into_iter()
                            .chain(set.side_one_faces().iter().copied())
                            .chain(set.side_two_faces().iter().copied())
                    })
                    .collect();
                (BlendFamily::FullRoundFillet, Vec::new(), faces)
            }
            FilletFeatureTypes::RuleFilletFeatureType => {
                return Err(FeatureError::InternalValidation(
                    "the blend shape is not settled here",
                ));
            }
        };
        let outcome = crate::compute::compute_blend(self, family, &sets, &faces)?;
        Ok(self.store_blend(id, outcome))
    }

    /// Runs the chamfer compute for a feature (§8), as
    /// [`compute_fillet`](Self::compute_fillet) does for a fillet. A chamfer of a
    /// direct design computes too.
    ///
    /// # Errors
    /// Code 2 when the feature has no stored chamfer state, and the compute's own
    /// error when the chamfer is not a settled shape.
    pub fn compute_chamfer(&mut self, id: FeatureId) -> Result<Computed, FeatureError> {
        use crate::chamfer::ChamferEdgeSetKind;
        use crate::compute::{BlendFamily, BlendProfile, BlendSet};
        let Some(state) = self.chamfer_state(id) else {
            return Err(FeatureError::InternalValidation(
                "compute of a feature without chamfer state",
            ));
        };
        let sets: Vec<BlendSet> = state
            .edge_sets()
            .iter()
            .map(|set| BlendSet {
                entities: set.entities().to_vec(),
                profile: match set.kind() {
                    ChamferEdgeSetKind::EqualDistance => BlendProfile::Equal(set.distance_param()),
                    ChamferEdgeSetKind::TwoDistances => BlendProfile::TwoDistances(
                        set.distance_one_param(),
                        set.distance_two_param(),
                        set.is_flipped(),
                    ),
                    ChamferEdgeSetKind::DistanceAndAngle => BlendProfile::DistanceAndAngle(
                        set.distance_param(),
                        set.angle_param(),
                        set.is_flipped(),
                    ),
                },
                weight: None,
            })
            .collect();
        let outcome = crate::compute::compute_blend(self, BlendFamily::Chamfer, &sets, &[])?;
        Ok(self.store_blend(id, outcome))
    }

    /// Stores a blend result and the health it leaves on the feature.
    fn store_blend(&mut self, id: FeatureId, outcome: crate::compute::BlendOutcome) -> Computed {
        let (result, key) = outcome;
        if let Some(f) = self.feature_mut(id) {
            match key {
                Some(key) => {
                    f.compute_health = crate::feature::FeatureHealthState::ErrorFeatureHealthState;
                    f.error_or_warning_message = crate::compute::blend_health_message(key);
                }
                None => {
                    f.compute_health =
                        crate::feature::FeatureHealthState::HealthyFeatureHealthState;
                    f.error_or_warning_message.clear();
                }
            }
        }
        let idx = id.index() as usize;
        if self.computed.len() <= idx {
            self.computed.resize(idx + 1, None);
        }
        self.computed[idx] = Some(result.clone());
        result
    }

    /// Whether a feature id is live. Foreign handles are not live here (finding 2).
    #[must_use]
    pub fn is_live(&self, id: FeatureId) -> bool {
        id.component() == self.id
            && self
                .features
                .get(id.index() as usize)
                .is_some_and(Option::is_some)
    }

    /// The features in **creation order** (the settled enumeration, U-GEN1): the general
    /// `Features` collection and the typed collections enumerate this way even after a
    /// timeline reorder (§3.3).
    pub fn iter_creation_order(&self) -> impl Iterator<Item = &Feature> {
        self.features.iter().flatten()
    }

    /// The live feature ids in timeline order (§1.2): the timeline enumerates
    /// its nodes in order; non-feature nodes are skipped. A direct design (no
    /// timeline nodes) enumerates in creation order.
    pub(crate) fn timeline_ordered_feature_ids(&self) -> Vec<FeatureId> {
        if !self.parametric {
            return self.iter_creation_order().map(Feature::id).collect();
        }
        self.timeline
            .iter()
            .filter_map(|node| match node {
                TimelineNode::Feature(id) => self.feature(*id).map(|_| *id),
                TimelineNode::Other(_) => None,
            })
            .collect()
    }

    /// The number of live features.
    #[must_use]
    pub fn count(&self) -> usize {
        self.features.iter().flatten().count()
    }

    /// `Features.item(index)` (§3.3 + §1.2): zero-based, unsigned-compared; out of range
    /// → code 3; a dead slot → code 2. Covers all feature types. Runs at the API boundary
    /// (finding 12): a failed lookup records into the last-error sink.
    pub fn item(&self, index: usize) -> Result<Option<&Feature>, FeatureError> {
        call_member(|| match self.features.get(index) {
            None => Err(FeatureError::BadIndex),
            Some(None) => Err(FeatureError::EmptySlot),
            Some(Some(f)) => Ok(Some(f)),
        })
    }

    /// `Features.itemByName(name)` (§3.3): uses the timeline name; first exact
    /// case-sensitive match in collection (creation) order; unknown/empty name → `None`
    /// without error; a dead slot met before a match → code 2 (§1.2). Runs at the API
    /// boundary (finding 12): a failed lookup records into the last-error sink.
    pub fn item_by_name(&self, name: &str) -> Result<Option<&Feature>, FeatureError> {
        if name.is_empty() {
            return Ok(None);
        }
        call_member(|| {
            for slot in &self.features {
                match slot {
                    None => return Err(FeatureError::EmptySlot),
                    Some(f) if f.name() == name => return Ok(Some(f)),
                    Some(_) => {}
                }
            }
            Ok(None)
        })
    }

    // ---------------------------------------------------------------------
    // name (§3.1)
    // ---------------------------------------------------------------------

    /// `Feature.name` setter (§3.1, U-NM2):
    ///
    /// - a feature with no parametric object (a direct-design feature, or a deleted one)
    ///   does nothing and returns false **without** recording an error; no other check
    ///   runs, not even the empty-name check;
    /// - an **empty** name fails with code 3 before any request;
    /// - otherwise the setter executes a rename request whose undo label names the
    ///   current name and the requested text, each in double quotes. Execution itself
    ///   never fails: a taken name is replaced with the unique-name helper's result
    ///   (the label keeps the requested text).
    pub fn rename(&mut self, id: FeatureId, new_name: &str) -> Result<bool, FeatureError> {
        let Some(f) = self.feature(id) else {
            return Ok(false);
        };
        if !f.is_parametric() {
            return Ok(false);
        }
        if new_name.is_empty() {
            return Err(FeatureError::InvalidArgument("name"));
        }
        let old = f.name().to_owned();
        // An unacceptable (taken) name becomes the unique name.
        let mut new = new_name.to_owned();
        if self.taken_names.contains(&new) {
            new = crate::feature::unique_name(&new, &self.taken_names);
        }
        self.undo_log
            .push(format!("Rename \"{old}\" to \"{new_name}\""));
        self.taken_names.remove(&old);
        self.taken_names.insert(new.clone());
        if let Some(f) = self.feature_mut(id) {
            f.name = new;
        }
        Ok(true)
    }

    /// Gives a feature a creation-time name without an undo entry: a taken
    /// name becomes the unique name.
    pub(crate) fn set_created_name(&mut self, id: FeatureId, name: &str) {
        let Some(old) = self.feature(id).map(|f| f.name().to_owned()) else {
            return;
        };
        self.taken_names.remove(&old);
        let mut new = name.to_owned();
        if self.taken_names.contains(&new) {
            new = crate::feature::unique_name(&new, &self.taken_names);
        }
        self.taken_names.insert(new.clone());
        if let Some(f) = self.feature_mut(id) {
            f.name = new;
        }
    }

    /// The raw timeline marker.
    pub(crate) const fn marker_raw(&self) -> Option<usize> {
        self.marker
    }

    /// `Feature.name` getter (§3.1): the parametric name, or the direct feature's own
    /// name.
    #[must_use]
    pub fn name(&self, id: FeatureId) -> Option<&str> {
        self.feature(id).map(Feature::name)
    }

    // ---------------------------------------------------------------------
    // deleteMe / dissolve (§3.1)
    // ---------------------------------------------------------------------

    /// `Feature.deleteMe()` (§3.1): deletes the feature. Works for both parametric and
    /// direct features. An already-deleted feature fails with code 3 (the feature has
    /// already been deleted); a failed request fails with code 3
    /// carrying the request's status text (§24.7 lists deleteMe among the requests that
    /// pass status text through).
    ///
    /// Deleting a feature deletes its parameters **without compacting** the numbering
    /// (U-GEN4); its extent definitions are left in place and become stale.
    pub fn delete_me(&mut self, id: FeatureId) -> Result<bool, FeatureError> {
        if id.component() != self.id {
            return Err(FeatureError::InternalValidation(
                "deleteMe of a foreign feature",
            ));
        }
        let Some(f) = self
            .features
            .get(id.index() as usize)
            .and_then(Option::as_ref)
        else {
            return Err(FeatureError::RequestFailed(
                "the feature has already been deleted",
            ));
        };
        let name = f.name().to_owned();
        let param_ids = f.param_ids.clone();
        let timeline_slot = f.timeline_slot;
        let is_derive = f.class() == FeatureClass::Derive;
        self.deleted_classes.insert(id, f.class());
        // The delete request: no request failure is settled, so the model executes it.
        self.features[id.index() as usize] = None;
        self.taken_names.remove(&name);
        for pid in param_ids {
            self.params.remove(pid); // names stay burned (U-GEN4)
        }
        // The timeline node goes with it (§1.2): the positions behind the removed node
        // shift down one and the marker keeps sitting before the node it named.
        if let Some(slot) = timeline_slot {
            self.drop_timeline_node(slot);
        }
        // The extrude-family tables lose the feature with it.
        if let Some(slot) = self.extrude_states.get_mut(id.index() as usize) {
            *slot = None;
        }
        // The hole and thread tables lose the feature with it too (§6.3, §14.3): a
        // deleted hole takes its stored hole state and a deleted thread takes its
        // stored thread state (the ownership records go with them).
        if let Some(slot) = self.hole_states.get_mut(id.index() as usize) {
            *slot = None;
        }
        // The fillet table loses the feature with it too (§7.5).
        if let Some(slot) = self.fillet_states.get_mut(id.index() as usize) {
            *slot = None;
        }
        // The chamfer table loses the feature with it too (§8.5).
        if let Some(slot) = self.chamfer_states.get_mut(id.index() as usize) {
            *slot = None;
        }
        if let Some(slot) = self.thread_states.get_mut(id.index() as usize) {
            *slot = None;
        }
        // The loft table loses the feature with it too (A-L §14.6).
        if let Some(slot) = self.loft_states.get_mut(id.index() as usize) {
            *slot = None;
        }
        // The boundary fill table loses the feature with it too (A-L §15.4).
        if let Some(slot) = self.boundary_fill_states.get_mut(id.index() as usize) {
            *slot = None;
        }
        // The pipe table loses the feature with it too (M-Z §7.3).
        if let Some(slot) = self.pipe_states.get_mut(id.index() as usize) {
            *slot = None;
        }
        // The sweep table loses the feature with it too (M-Z §12.1).
        if let Some(slot) = self.sweep_states.get_mut(id.index() as usize) {
            *slot = None;
        }
        // The split tables lose the feature with them too (M-Z §10.2/§10.3).
        if let Some(slot) = self.split_body_states.get_mut(id.index() as usize) {
            *slot = None;
        }
        if let Some(slot) = self.split_face_states.get_mut(id.index() as usize) {
            *slot = None;
        }
        // The combine table loses the feature with it too (A-L §10).
        if let Some(slot) = self.combine_states.get_mut(id.index() as usize) {
            *slot = None;
        }
        // The circular-pattern table loses the feature with it too (A-L §9).
        if let Some(slot) = self.circular_pattern_states.get_mut(id.index() as usize) {
            *slot = None;
        }
        // The draft table loses the feature with it too (A-L §11).
        if let Some(slot) = self.draft_states.get_mut(id.index() as usize) {
            *slot = None;
        }
        // The emboss table loses the feature with it too (A-L §12).
        if let Some(slot) = self.emboss_states.get_mut(id.index() as usize) {
            *slot = None;
        }
        // The extend table loses the feature with it too (A-L §13).
        if let Some(slot) = self.extend_states.get_mut(id.index() as usize) {
            *slot = None;
        }
        // The mirror table loses the feature with it too (M-Z §4.1).
        if let Some(slot) = self.mirror_states.get_mut(id.index() as usize) {
            *slot = None;
        }
        // The path pattern table loses the feature with it too (M-Z §4.4).
        if let Some(slot) = self.path_pattern_states.get_mut(id.index() as usize) {
            *slot = None;
        }
        // The rectangular pattern table loses the feature with it too (M-Z §4.5).
        if let Some(slot) = self.rectangular_pattern_states.get_mut(id.index() as usize) {
            *slot = None;
        }
        // The move table loses the feature with it too (M-Z §4.2).
        if let Some(slot) = self.move_states.get_mut(id.index() as usize) {
            *slot = None;
        }
        // The offset table loses the feature with it too (M-Z §5.1).
        if let Some(slot) = self.offset_states.get_mut(id.index() as usize) {
            *slot = None;
        }
        // The patch table loses the feature with it too (M-Z §5.2).
        if let Some(slot) = self.patch_states.get_mut(id.index() as usize) {
            *slot = None;
        }
        // The stitch table loses the feature with it too (M-Z §11.1).
        if let Some(slot) = self.stitch_states.get_mut(id.index() as usize) {
            *slot = None;
        }
        // The thicken table loses the feature with it too (M-Z §11.3).
        if let Some(slot) = self.thicken_states.get_mut(id.index() as usize) {
            *slot = None;
        }
        // The surface delete face table loses the feature with it too
        // (M-Z §11.2).
        if let Some(slot) = self.surface_delete_face_states.get_mut(id.index() as usize) {
            *slot = None;
        }
        // The delete face table loses the feature with it too (A-L §20).
        if let Some(slot) = self.delete_face_states.get_mut(id.index() as usize) {
            *slot = None;
        }
        // The copy/paste table loses the feature with it too (A-L §19).
        if let Some(slot) = self.copy_paste_states.get_mut(id.index() as usize) {
            *slot = None;
        }
        // The cut/paste table loses the feature with it too (A-L §19).
        if let Some(slot) = self.cut_paste_states.get_mut(id.index() as usize) {
            *slot = None;
        }
        // A derive feature takes the live link it holds with it (D-A7): the
        // relationship index loses its edge, so a later reverse derive is not
        // refused as a cycle (D-B2). A link already severed by breakLink has
        // no edge left to remove.
        if is_derive {
            crate::derive::sever_derive_link(self.design_id, id);
        }
        // The derive table loses the feature with it too (A-L §18).
        if let Some(slot) = self.derive_states.get_mut(id.index() as usize) {
            *slot = None;
        }
        // The base feature table loses the feature with it too (A-L §16).
        if let Some(slot) = self.base_feature_states.get_mut(id.index() as usize) {
            *slot = None;
        }
        // The form table loses the feature with it too (A-L §17).
        if let Some(slot) = self.form_states.get_mut(id.index() as usize) {
            *slot = None;
        }
        // The custom table loses the feature with it too (A-L §22).
        if let Some(slot) = self.custom_states.get_mut(id.index() as usize) {
            *slot = None;
        }
        // The trim table loses the feature with it too (M-Z §17.1).
        if let Some(slot) = self.trim_states.get_mut(id.index() as usize) {
            *slot = None;
        }
        // The unstitch table loses the feature with it too (M-Z §17.2).
        if let Some(slot) = self.unstitch_states.get_mut(id.index() as usize) {
            *slot = None;
        }
        // The untrim table loses the feature with it too (M-Z §17.3).
        if let Some(slot) = self.untrim_states.get_mut(id.index() as usize) {
            *slot = None;
        }
        // The sketch-driven table loses the feature with it too (M-Z §9).
        if let Some(slot) = self.sketch_driven_states.get_mut(id.index() as usize) {
            *slot = None;
        }
        // The web table loses the feature with it too (M-Z §20).
        if let Some(slot) = self.web_states.get_mut(id.index() as usize) {
            *slot = None;
        }
        // The volumetric model table loses the feature with it too (M-Z §19.1).
        if let Some(slot) = self.volumetric_model_states.get_mut(id.index() as usize) {
            *slot = None;
        }
        // The volumetric custom table loses the feature with it too (M-Z §19.2).
        if let Some(slot) = self.volumetric_custom_states.get_mut(id.index() as usize) {
            *slot = None;
        }
        // The to-mesh table loses the feature with it too (M-Z §19.3).
        if let Some(slot) = self
            .volumetric_model_to_mesh_states
            .get_mut(id.index() as usize)
        {
            *slot = None;
        }
        // The OffsetFaces table loses the feature with it too (M-Z §3.2).
        if let Some(slot) = self.offset_faces_states.get_mut(id.index() as usize) {
            *slot = None;
        }
        // The ReplaceFace table loses the feature with it too (M-Z §3.3).
        if let Some(slot) = self.replace_face_states.get_mut(id.index() as usize) {
            *slot = None;
        }
        // The ReverseNormal table loses the feature with it too (M-Z §3.4).
        if let Some(slot) = self.reverse_normal_states.get_mut(id.index() as usize) {
            *slot = None;
        }
        // The Remove table loses the feature with it too (M-Z §3.5).
        if let Some(slot) = self.remove_states.get_mut(id.index() as usize) {
            *slot = None;
        }
        if let Some(slot) = self.computed.get_mut(id.index() as usize) {
            *slot = None;
        }
        Ok(true)
    }

    /// `Feature.dissolve()` (§3.1): **direct features only.** Drops the feature record
    /// and keeps the B-Rep it produced. Returned false on the parametric box extrusion
    /// (G) — the model returns false for a parametric feature without an error; a failed
    /// request fails with code 3 (§24.7 lists dissolve among the status-text requests).
    pub fn dissolve(&mut self, id: FeatureId) -> Result<bool, FeatureError> {
        if id.component() != self.id {
            return Err(FeatureError::InternalValidation(
                "dissolve of a foreign feature",
            ));
        }
        let Some(f) = self
            .features
            .get(id.index() as usize)
            .and_then(Option::as_ref)
        else {
            return Err(FeatureError::InternalValidation(
                "dissolve of a deleted feature",
            ));
        };
        if f.is_parametric() {
            // False, no error (G: the parametric box extrusion).
            return Ok(false);
        }
        let name = f.name().to_owned();
        let param_ids = f.param_ids.clone();
        let is_derive = f.class() == FeatureClass::Derive;
        self.deleted_classes.insert(id, f.class());
        self.features[id.index() as usize] = None;
        self.taken_names.remove(&name);
        for pid in param_ids {
            self.params.remove(pid);
        }
        // The extrude-family tables lose the feature with it.
        if let Some(slot) = self.extrude_states.get_mut(id.index() as usize) {
            *slot = None;
        }
        if let Some(slot) = self.computed.get_mut(id.index() as usize) {
            *slot = None;
        }
        // Dissolving a derive feature keeps its content as plain B-Rep and
        // drops the record, so the live link it held goes with it (D-A7).
        if is_derive {
            crate::derive::sever_derive_link(self.design_id, id);
        }
        Ok(true)
    }

    // ---------------------------------------------------------------------
    // isSuppressed (§3.1)
    // ---------------------------------------------------------------------

    /// `Feature.isSuppressed` getter (§3.1): the parametric feature's suppressed flag. A
    /// feature with no parametric object (a direct feature, or a deleted one) reads false
    /// with no error.
    #[must_use]
    pub fn is_suppressed(&self, id: FeatureId) -> bool {
        self.feature(id)
            .is_some_and(|f| f.is_parametric() && f.is_suppressed())
    }

    /// `Feature.isSuppressed` setter (§3.1). Suppressing excludes the feature from
    /// compute; the effective health state derives to `SuppressedFeatureHealthState` (3)
    /// while suppressed and derives back to the compute health when unsuppressed (health
    /// never sticks — the flag is the only state the transition writes).
    ///
    /// The setter is not roll-back gated: the request rolls to the feature, applies the
    /// change and restores the marker. A feature with no parametric object (direct or
    /// deleted) returns false with no error and changes nothing. Re-suppressing a
    /// suppressed feature succeeds; unsuppressing a feature that is not suppressed leaves
    /// the request without a target and fails with code 3.
    pub fn set_suppressed(
        &mut self,
        id: FeatureId,
        suppressed: bool,
    ) -> Result<bool, FeatureError> {
        let Some(f) = self.feature(id) else {
            return Ok(false);
        };
        if !f.is_parametric() {
            return Ok(false);
        }
        if !suppressed && !f.is_suppressed() {
            return Err(FeatureError::RequestFailed(
                "no suppressed feature to unsuppress",
            ));
        }
        if let Some(f) = self.feature_mut(id) {
            f.suppressed = suppressed;
        }
        // A suppression change is a timeline evaluation.
        self.evaluate_timeline();
        Ok(true)
    }

    // ---------------------------------------------------------------------
    // Timeline evaluation (§1.2, §22.9)
    // ---------------------------------------------------------------------

    /// The timeline evaluation: recomputes, in timeline order, the features
    /// whose recompute is pending and that the timeline computes (not
    /// suppressed, before the marker). The custom compute event (§22.9) is
    /// the evaluation's add-in callback, so it runs on the UI thread only
    /// ([`crate::custom_feature::claim_ui_thread`]). Returns the dispatched
    /// custom feature ids.
    ///
    /// # Errors
    /// The `API_ERROR_PARALLEL` request failure when the calling thread is
    /// not the UI thread; no callback runs and every flag stays set.
    pub fn recompute(&mut self) -> Result<Vec<FeatureId>, FeatureError> {
        crate::custom_feature::compute_custom_timeline(self)
    }

    /// The evaluation every marker move and suppression change runs: on the
    /// UI thread the pending custom features the timeline now computes are
    /// dispatched; on a worker thread no add-in callback runs (§22.9) and
    /// the flags stay set for the UI thread's next evaluation.
    fn evaluate_timeline(&mut self) {
        if crate::custom_feature::is_ui_thread() {
            crate::custom_feature::run_custom_timeline(self);
        }
    }

    // ---------------------------------------------------------------------
    // Timeline marker and roll-back gate (§1.6)
    // ---------------------------------------------------------------------

    /// Sets the timeline marker to sit before timeline node `slot` (`None` clears the
    /// rollback: the marker is at the end).
    pub fn set_timeline_marker(&mut self, slot: Option<usize>) {
        self.marker = slot;
        self.refresh_rolled_back();
        self.evaluate_timeline();
    }

    /// Re-derives every feature's `rolled_back` flag from the current marker (finding
    /// 6: the effective health state follows the marker). A feature whose timeline node
    /// sits at or after the marker is in the rolled-back region; a direct feature (no
    /// timeline node) never is. Called by every transition that moves the marker or the
    /// timeline positions.
    fn refresh_rolled_back(&mut self) {
        for f in self.features.iter_mut().flatten() {
            f.rolled_back = match (f.timeline_slot, self.marker) {
                (Some(slot), Some(m)) => slot >= m,
                _ => false,
            };
        }
    }

    /// `rollTo` for a feature: moves the marker so the feature is rolled back.
    pub fn roll_to(&mut self, id: FeatureId) -> Result<(), FeatureError> {
        let Some(f) = self.feature(id) else {
            return Err(FeatureError::InternalValidation(
                "rollTo of a deleted feature",
            ));
        };
        match f.timeline_slot {
            Some(slot) => {
                self.marker = Some(slot);
                self.refresh_rolled_back();
                self.evaluate_timeline();
                Ok(())
            }
            None => Err(FeatureError::NotRolledBack),
        }
    }

    /// The roll-back state of a feature (§1.6 gate input):
    ///
    /// - the handle names no feature in the collection →
    ///   [`RollBackState::Missing`] (finding 12: a dead or foreign handle is
    ///   **not** a direct feature — the mutation gate fails with code 3
    ///   instead of reading `Direct`);
    /// - no timeline object (direct design) → [`RollBackState::Direct`];
    /// - timeline object, marker **immediately before** it, not suppressed →
    ///   [`RollBackState::RolledBack`];
    /// - timeline object, marker immediately before it, suppressed →
    ///   [`RollBackState::RolledBackSuppressed`];
    /// - timeline object behind the marker (earlier nodes sit between them) →
    ///   [`RollBackState::PastMarker`] (finding 1: distinguished from the node
    ///   immediately after the marker);
    /// - timeline object, marker elsewhere (or no rollback active) →
    ///   [`RollBackState::NotRolledBack`].
    #[must_use]
    pub fn rollback_state(&self, id: FeatureId) -> RollBackState {
        let Some(f) = self.feature(id) else {
            // Finding 12: a missing handle is not a direct feature — the
            // mutation gate must fail instead of reading Direct.
            return RollBackState::Missing;
        };
        let Some(slot) = f.timeline_slot else {
            return RollBackState::Direct;
        };
        match self.marker {
            // The marker sits before node `m`: node `m` is the node immediately after
            // the marker and passes the edit gate (§1.6: the marker must be immediately
            // before the feature). Nodes further behind the marker are the distinct
            // PastMarker state (finding 1).
            Some(m) if m == slot => {
                if f.is_suppressed() {
                    RollBackState::RolledBackSuppressed
                } else {
                    RollBackState::RolledBack
                }
            }
            Some(m) if m < slot => RollBackState::PastMarker,
            _ => RollBackState::NotRolledBack,
        }
    }

    /// Reorders the timeline: swaps the timeline nodes of two features. Enumeration
    /// stays in creation order (U-GEN1): only the timeline positions move, never the
    /// arena order.
    pub fn swap_timeline_slots(&mut self, a: FeatureId, b: FeatureId) {
        if a.component() != self.id || b.component() != self.id {
            return; // foreign handles swap nothing (finding 2)
        }
        let (ia, ib) = (a.index() as usize, b.index() as usize);
        if ia == ib {
            return;
        }
        let sa = self
            .features
            .get(ia)
            .and_then(Option::as_ref)
            .and_then(|f| f.timeline_slot);
        let sb = self
            .features
            .get(ib)
            .and_then(Option::as_ref)
            .and_then(|f| f.timeline_slot);
        if let (Some(x), Some(y)) = (sa, sb) {
            // The timeline nodes swap with the positions (§1.2), so the node list and
            // the features' timeline positions stay in agreement.
            if x < self.timeline.len() && y < self.timeline.len() {
                self.timeline.swap(x, y);
            }
            if let Some(f) = self.features[ia].as_mut() {
                f.timeline_slot = Some(y);
            }
            if let Some(f) = self.features[ib].as_mut() {
                f.timeline_slot = Some(x);
            }
            // The swap moves nodes across the marker, so the rolled-back region and the
            // derived health follow (finding 6).
            self.refresh_rolled_back();
        }
    }

    // ---------------------------------------------------------------------
    // Extents and parameters
    // ---------------------------------------------------------------------

    /// Adds an extent definition to the arena; returns its id.
    pub fn add_extent(&mut self, def: ExtentDefinition) -> ExtentId {
        let id = ExtentId(self.id, arena_index(self.extents.len()));
        self.extents.push(def);
        id
    }

    /// The extent definition with this id. Foreign handles resolve to nothing here
    /// (finding 2).
    #[must_use]
    pub fn extent(&self, id: ExtentId) -> Option<&ExtentDefinition> {
        if id.component() != self.id {
            return None;
        }
        self.extents.get(id.index() as usize)
    }

    /// Mutably borrows the extent definition with this id. Foreign handles resolve to
    /// nothing here (finding 2).
    pub fn extent_mut(&mut self, id: ExtentId) -> Option<&mut ExtentDefinition> {
        if id.component() != self.id {
            return None;
        }
        self.extents.get_mut(id.index() as usize)
    }

    /// Attaches an extent definition to a feature (§4.1: modifying an attached definition
    /// recomputes the feature): the definition's parent becomes `feature`. The
    /// feature-side binding by role is recorded with [`Component::bind_extent`].
    pub fn set_extent_parent(
        &mut self,
        extent: ExtentId,
        feature: FeatureId,
    ) -> Result<(), FeatureError> {
        if extent.component() != self.id || self.extents.get(extent.index() as usize).is_none() {
            return Err(FeatureError::InternalValidation("extent not in the arena"));
        }
        if !self.is_live(feature) {
            return Err(FeatureError::InternalValidation("feature not live"));
        }
        if let Some(def) = self.extents.get_mut(extent.index() as usize) {
            def.parent = Some(feature);
        }
        Ok(())
    }

    /// Attaches an extent definition to a feature under `role` (§5.2): the definition's
    /// parent becomes `feature`, and the feature's bindings record the extent for that
    /// role (finding 4: the start extent and the two sides are stored explicitly, so an
    /// extrude with a start extent and two side extents keeps all three).
    pub fn bind_extent(
        &mut self,
        extent: ExtentId,
        feature: FeatureId,
        role: ExtentRole,
    ) -> Result<(), FeatureError> {
        if extent.component() != self.id || self.extents.get(extent.index() as usize).is_none() {
            return Err(FeatureError::InternalValidation("extent not in the arena"));
        }
        if !self.is_live(feature) {
            return Err(FeatureError::InternalValidation("feature not live"));
        }
        if let Some(def) = self.extents.get_mut(extent.index() as usize) {
            def.parent = Some(feature);
            def.set_side_two(role == ExtentRole::SideTwo);
        }
        if let Some(f) = self.feature_mut(feature) {
            match role {
                ExtentRole::Start => f.extent_bindings.start = Some(extent),
                ExtentRole::SideOne => f.extent_bindings.side_one = Some(extent),
                ExtentRole::SideTwo => f.extent_bindings.side_two = Some(extent),
            }
        }
        Ok(())
    }

    /// The parameter registry (the monotonic `d1, d2, ...` allocator and store).
    #[must_use]
    pub const fn params(&self) -> &ParameterRegistry {
        &self.params
    }

    /// The parameter with this id.
    #[must_use]
    pub fn param(&self, id: ParamId) -> Option<&crate::parameter::ModelParameter> {
        self.params.get(id)
    }

    /// Mutably borrows the parameter with this id, when it is live (the creation path
    /// writes the settled expression into the freshly allocated role parameters).
    pub fn param_mut(&mut self, id: ParamId) -> Option<&mut crate::parameter::ModelParameter> {
        self.params.get_mut(id)
    }

    /// Reorder or resize a feature's parameter list during a definition edit.
    /// Every handle must belong to this registry.
    ///
    /// # Errors
    /// Missing feature, duplicate or stale parameter.
    pub fn rebind_feature_parameters(
        &mut self,
        id: FeatureId,
        parameters: Vec<ParamId>,
    ) -> Result<(), FeatureError> {
        let old = self
            .feature(id)
            .ok_or(FeatureError::RequestFailed("missing feature"))?
            .parameters()
            .to_vec();
        if parameters.iter().enumerate().any(|(i, p)| {
            self.param(*p).is_none()
                || parameters[..i].contains(p)
                || (!old.contains(p)
                    && self
                        .features
                        .iter()
                        .flatten()
                        .any(|f| f.parameters().contains(p)))
        }) {
            return Err(FeatureError::RequestFailed("invalid feature parameters"));
        }
        for p in old {
            if !parameters.contains(&p) {
                self.remove_param(p);
            }
        }
        self.feature_mut(id).expect("checked feature").param_ids = parameters;
        Ok(())
    }

    /// Allocates a parameter in this component's registry (on-demand roles: thin-wall
    /// thicknesses, counterbore/countersink hole parameters, ...).
    pub fn allocate_param(&mut self, role: &'static str, expression: &str) -> ParamId {
        self.params.allocate(role, expression)
    }

    /// The `targetBaseFeature` check of a feature input (§1.4), in order: a target that is
    /// not a base feature is code 3; a base feature that no longer exists is code 2; a
    /// base feature not between `startEdit` and `finishEdit` is code 3.
    pub fn check_target_base_feature(&self, target: FeatureId) -> Result<(), FeatureError> {
        let class = self
            .feature(target)
            .map(Feature::class)
            .or_else(|| self.deleted_classes.get(&target).copied());
        if class != Some(FeatureClass::BaseFeature) {
            return Err(FeatureError::RequestFailed(
                "the target base feature is not a base feature",
            ));
        }
        if self.feature(target).is_none() {
            return Err(FeatureError::InternalValidation(
                "the target base feature no longer exists",
            ));
        }
        let editing = self
            .base_feature_state(target)
            .is_some_and(BaseFeatureState::is_editing);
        if !editing {
            return Err(FeatureError::RequestFailed(
                "the target base feature must be in an edit state before items are added",
            ));
        }
        Ok(())
    }

    /// Sets the document units real input values are written in (a millimetre document
    /// writes −2 cm as `-20.00 mm`).
    pub fn set_document_units(&mut self, system: cw_units::UnitSystem) {
        self.document_units = UnitContext::for_system(system);
    }

    /// The document units: a bare number in a length expression reads in the
    /// document's default length unit.
    #[must_use]
    pub fn document_units(&self) -> &UnitContext {
        &self.document_units
    }

    /// Sets the display preferences parameter expressions are written with.
    pub fn set_display_settings(&mut self, settings: cw_units::DisplaySettings) {
        self.display_settings = settings;
    }

    /// The expression text an input value becomes in a parameter of `role`: an expression
    /// is kept exactly as typed; a real is written in the document's display unit for the
    /// role with the display precision ([`crate::parameter::format_role_value`]).
    #[must_use]
    pub fn value_expression(&self, role: &str, value: &crate::ValueInput) -> String {
        match value {
            crate::ValueInput::Expression(text) => text.clone(),
            crate::ValueInput::Real(v) => crate::parameter::format_role_value(
                *v,
                role,
                &self.document_units,
                &self.display_settings,
            ),
        }
    }

    /// Allocates a parameter of `role` whose expression is the input value
    /// ([`Self::value_expression`]).
    pub fn allocate_value_param(
        &mut self,
        role: &'static str,
        value: &crate::ValueInput,
    ) -> ParamId {
        let id = self.params.allocate(role, "");
        self.write_value(id, value);
        id
    }

    /// Writes an input value into a live parameter as its expression text
    /// ([`Self::value_expression`] with the parameter's role). A dead handle writes
    /// nothing.
    pub fn write_value(&mut self, id: ParamId, value: &crate::ValueInput) {
        let Some(units) = self
            .params
            .get(id)
            .map(crate::parameter::ModelParameter::units)
        else {
            return;
        };
        match value {
            crate::ValueInput::Real(v) => {
                let text = crate::parameter::format_units_value(
                    *v,
                    units,
                    &self.document_units,
                    &self.display_settings,
                );
                self.write_real_text(id, &text, *v);
            }
            crate::ValueInput::Expression(text) => {
                if let Some(param) = self.params.get_mut(id) {
                    param.set_expression(text);
                }
            }
        }
    }

    /// Allocates a parameter of `role` that carries `units` (`cm`, `rad` or empty) in
    /// place of its role's unit.
    pub(crate) fn allocate_param_with_units(
        &mut self,
        role: &'static str,
        units: &'static str,
    ) -> ParamId {
        let id = self.params.allocate(role, "0");
        if let Some(param) = self.params.get_mut(id) {
            param.set_units(units);
        }
        id
    }

    /// Writes a value the way a parameter created without an expression shows it:
    /// generated from the value with the general precision, zeros hidden, no unit
    /// ([`crate::parameter::format_generated_value`]). An expression input is kept.
    pub(crate) fn write_generated_value(&mut self, id: ParamId, value: &crate::ValueInput) {
        match value {
            crate::ValueInput::Real(v) => {
                let text = crate::parameter::format_generated_value(*v, &self.display_settings);
                self.write_real_text(id, &text, *v);
            }
            crate::ValueInput::Expression(_) => self.write_value(id, value),
        }
    }

    /// Writes a value the way a value given without a unit string shows: the
    /// shortest text that reads back to the same number
    /// ([`crate::parameter::format_bare_value`]); an expression input is kept.
    pub(crate) fn write_bare_value(&mut self, id: ParamId, value: &crate::ValueInput) {
        match value {
            crate::ValueInput::Real(v) => {
                let text = crate::parameter::format_bare_value(*v);
                self.write_real_text(id, &text, *v);
            }
            crate::ValueInput::Expression(_) => self.write_value(id, value),
        }
    }

    /// Writes a real value in an explicitly named unit
    /// ([`crate::parameter::format_value_with_unit`]); an expression input is kept.
    pub(crate) fn write_value_in(
        &mut self,
        id: ParamId,
        value: &crate::ValueInput,
        unit: &cw_units::ComplexUnit,
    ) {
        match value {
            crate::ValueInput::Real(v) => {
                let text =
                    crate::parameter::format_value_with_unit(*v, unit, &self.display_settings);
                self.write_real_text(id, &text, *v);
            }
            crate::ValueInput::Expression(_) => self.write_value(id, value),
        }
    }

    fn write_real_text(&mut self, id: ParamId, text: &str, value: f64) {
        if let Some(param) = self.params.get_mut(id) {
            param.set_real(text, value);
        }
    }

    /// Adds a user parameter with a chosen name; it uses up one number of the shared
    /// `d<n>` counter (an empty or taken name is code 3).
    pub fn add_user_parameter(
        &mut self,
        name: &str,
        expression: &str,
    ) -> Result<ParamId, FeatureError> {
        self.params.add_user(name, expression)
    }

    /// Frees a parameter this component owns: the delete paths free a feature's
    /// parameters without compacting the numbering (U-GEN4) and the names stay
    /// burned. Used by the fillet edge-set deletes (§7.7).
    pub fn remove_param(&mut self, id: ParamId) {
        self.params.remove(id);
    }

    /// Edits the expression of a parameter this component owns: the new
    /// expression is validated against the registry scope (names resolve to
    /// live parameters, dimensions match the role's unit, no self reference,
    /// no cycle) and every parameter that depends on it is re-evaluated.
    /// Editing needs no roll-back. On failure the previous expression is
    /// restored and nothing changes. A rectangular pattern re-reads its counts;
    /// a thicken, surface offset or offset faces feature recomputes.
    ///
    /// # Errors
    /// As [`ParameterRegistry::set_expression`]: [`FeatureError::InternalValidation`]
    /// for a foreign or unknown handle; [`FeatureError::Expression`] (code 6) for an
    /// expression that does not resolve, does not type-check, cycles, or breaks a
    /// dependent.
    pub fn set_parameter_expression(
        &mut self,
        id: ParamId,
        expression: &str,
        context: &UnitContext,
    ) -> Result<(), FeatureError> {
        self.params.set_expression(id, expression, context)?;
        let owner = self
            .features
            .iter()
            .flatten()
            .find(|f| f.parameters().contains(&id))
            .map(|f| (f.id(), f.class()));
        match owner {
            Some((owner, FeatureClass::Sweep)) => crate::sweep::recompute(self, owner),
            Some((owner, FeatureClass::Pipe)) => crate::pipe::recompute(self, owner),
            Some((owner, FeatureClass::PathPattern)) => {
                crate::path_pattern::refresh_parameters(self, owner);
            }
            Some((owner, FeatureClass::RectangularPattern)) => {
                crate::rectangular_pattern::refresh_rectangular_quantities(self, owner);
            }
            Some((owner, FeatureClass::Thicken)) => crate::thicken::recompute_thicken(self, owner),
            Some((owner, FeatureClass::Offset)) => crate::offset::recompute_offset(self, owner),
            Some((owner, FeatureClass::OffsetFaces)) => {
                crate::direct_edit::recompute_offset_faces(self, owner);
            }
            Some((owner, FeatureClass::Draft)) => crate::draft::recompute_draft(self, owner),
            Some((owner, FeatureClass::Emboss)) => crate::emboss::recompute(self, owner),
            Some((owner, FeatureClass::Web)) => crate::web::recompute(self, owner),
            Some((owner, FeatureClass::Untrim)) => crate::untrim::recompute(self, owner),
            Some((owner, FeatureClass::Extend)) => crate::extend::recompute_extend(self, owner),
            _ => {}
        }
        Ok(())
    }

    /// The undo labels of executed requests, in order (§3.1: the rename request's label is
    /// of the form `Rename "old" to "new"`).
    #[must_use]
    pub fn undo_log(&self) -> &[String] {
        &self.undo_log
    }

    /// Records the undo label of an executed request (§1.6: a re-executed edit carries
    /// its own undo label).
    pub(crate) fn record_undo_label(&mut self, label: impl Into<String>) {
        self.undo_log.push(label.into());
    }

    /// Whether this component has a timeline (a parametric design).
    #[must_use]
    pub const fn is_parametric_component(&self) -> bool {
        self.parametric
    }
}

impl Default for Component {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::rollback::RollBackState;

    #[test]
    fn add_gives_the_default_name_with_a_per_class_running_number() {
        let mut c = Component::new();
        let a = c.add_feature(FeatureClass::Extrude);
        let b = c.add_feature(FeatureClass::Extrude);
        // Extrude1 confirmed (U-NM2); the counter runs per class and always advances
        // (§23.3). The exact display values beyond Extrude1 are provisional (CF-10),
        // kept in the ignored pin `default_name_display_values` (finding 17).
        assert_eq!(c.name(a).unwrap(), "Extrude1");
        assert_ne!(c.name(b).unwrap(), c.name(a).unwrap());
        // A different class has its own counter.
        let h = c.add_feature(FeatureClass::Hole);
        assert_ne!(c.name(h).unwrap(), c.name(b).unwrap());
    }

    #[test]
    fn add_allocates_initial_parameters_in_source_order() {
        let mut c = Component::new();
        let e = c.add_feature(FeatureClass::Extrude);
        let f = c.feature(e).unwrap();
        // U-GEN4 box fixture: d1 AlongDistance, d2 TaperAngle.
        assert_eq!(f.parameters().len(), 2);
        assert_eq!(c.param(f.parameters()[0]).unwrap().name(), "d1");
        assert_eq!(c.param(f.parameters()[0]).unwrap().role(), "AlongDistance");
        assert_eq!(c.param(f.parameters()[1]).unwrap().name(), "d2");
        assert_eq!(c.param(f.parameters()[1]).unwrap().role(), "TaperAngle");
    }

    #[test]
    fn a_component_parameter_edit_validates_and_propagates() {
        // Finding 10: the component's public API can edit an expression — `d1 * 2` in
        // one feature's parameter references another feature's parameter — and the edit
        // validates (a cycle is refused, nothing changes) without roll-back.
        use cw_units::UnitSystem;
        let ctx = UnitContext::for_system(UnitSystem::CentimeterGram);
        let mut c = Component::new();
        let first = c.add_feature(FeatureClass::Extrude);
        let second = c.add_feature(FeatureClass::Extrude);
        let d1 = c.feature(first).unwrap().parameters()[0];
        let d3 = c.feature(second).unwrap().parameters()[0];
        // The second feature's AlongDistance references the first feature's d1.
        c.set_parameter_expression(d3, "d1 * 2", &ctx).unwrap();
        c.set_parameter_expression(d1, "3", &ctx).unwrap();
        assert!((c.params().value(d3, &ctx).unwrap() - 6.0).abs() < 1e-9);
        // Routing d1 through d3 (which references d1) closes a cycle: refused, and
        // the previous expression survives.
        let err = c.set_parameter_expression(d1, "d3 * 2", &ctx).unwrap_err();
        assert_eq!(err.code(), crate::error::FeatureErrorCode::ExpressionError);
        assert_eq!(c.param(d1).unwrap().expression(), "3");
        // A foreign parameter handle is refused.
        let foreign = ParamId(ComponentId(9999), d1.index());
        assert!(c.set_parameter_expression(foreign, "1", &ctx).is_err());
    }

    #[test]
    fn enumeration_is_creation_order_even_after_a_timeline_reorder() {
        // U-GEN1 resolved: two extrudes enumerate in creation order even after a timeline
        // reorder.
        let mut c = Component::new();
        let a = c.add_feature(FeatureClass::Extrude);
        let b = c.add_feature(FeatureClass::Extrude);
        // Reorder the timeline: swap their slots.
        c.swap_timeline_slots(a, b);
        let order: Vec<FeatureId> = c.iter_creation_order().map(Feature::id).collect();
        assert_eq!(order, vec![a, b]); // creation order, not slot order
        // The slots moved but the arena order did not.
        assert_eq!(c.feature(a).unwrap().timeline_slot, Some(1));
        assert_eq!(c.feature(b).unwrap().timeline_slot, Some(0));
    }

    #[test]
    fn rename_empty_name_fails_code_3_before_any_request() {
        let mut c = Component::new();
        let f = c.add_feature(FeatureClass::Extrude);
        let err = c.rename(f, "").unwrap_err();
        assert_eq!(err.code(), crate::error::FeatureErrorCode::BadApiCallError);
        assert!(c.undo_log().is_empty()); // no request was built
    }

    #[test]
    fn rename_on_a_direct_feature_returns_false_without_error() {
        let mut c = Component::new_direct();
        let f = c.add_feature(FeatureClass::Extrude);
        assert!(!c.feature(f).unwrap().is_parametric());
        assert!(!c.rename(f, "NewName").unwrap());
        assert!(c.undo_log().is_empty());
        assert_eq!(c.name(f).unwrap(), "Extrude1"); // unchanged
    }

    #[test]
    fn rename_on_a_parametric_feature_builds_the_request() {
        let mut c = Component::new();
        let f = c.add_feature(FeatureClass::Extrude);
        assert!(c.rename(f, "MyExtrude").unwrap());
        assert_eq!(c.name(f).unwrap(), "MyExtrude");
        // The undo label names both names in double quotes.
        assert_eq!(c.undo_log().len(), 1);
        assert_eq!(c.undo_log()[0], "Rename \"Extrude1\" to \"MyExtrude\"");
    }

    #[test]
    fn rename_to_a_taken_name_gets_the_unique_suffix() {
        // The renamed feature replaces an unacceptable name with a unique one.
        let mut c = Component::new();
        let a = c.add_feature(FeatureClass::Extrude);
        let b = c.add_feature(FeatureClass::Extrude);
        // "Extrude2" is taken by b; a gets the unique name.
        assert!(c.rename(a, "Extrude2").unwrap());
        let new = c.name(a).unwrap().to_owned();
        assert!(new.starts_with("Extrude2"));
        assert_ne!(new, "Extrude2");
        assert_ne!(new, c.name(b).unwrap());
    }

    #[test]
    fn delete_me_removes_parameters_without_compacting() {
        let mut c = Component::new();
        let e1 = c.add_feature(FeatureClass::Extrude);
        let _e2 = c.add_feature(FeatureClass::Extrude); // allocates d3/d4
        // U-GEN4: deleting the first extrusion preserves the later parameters' names.
        assert!(c.delete_me(e1).unwrap());
        assert_eq!(c.param(ParamId(c.id(), 2)).unwrap().name(), "d3");
        assert_eq!(c.param(ParamId(c.id(), 3)).unwrap().name(), "d4");
        // Already deleted: fails.
        assert!(c.delete_me(e1).is_err());
    }

    #[test]
    fn dissolve_is_direct_only() {
        // G: returned false on the parametric box extrusion.
        let mut c = Component::new();
        let p = c.add_feature(FeatureClass::Extrude);
        assert!(!c.dissolve(p).unwrap());
        assert!(c.is_live(p)); // the record stays
        // Direct: the record drops.
        let mut d = Component::new_direct();
        let f = d.add_feature(FeatureClass::Extrude);
        assert!(d.dissolve(f).unwrap());
        assert!(!d.is_live(f));
    }

    #[test]
    fn suppressing_sets_the_suppressed_health_state() {
        let mut c = Component::new();
        let f = c.add_feature(FeatureClass::Extrude);
        c.set_suppressed(f, true).unwrap();
        assert!(c.is_suppressed(f));
        assert_eq!(
            c.feature(f).unwrap().health_state(),
            crate::feature::FeatureHealthState::SuppressedFeatureHealthState
        );
    }

    #[test]
    fn unsuppressing_restores_the_compute_health() {
        // Finding 6: suppressing then unsuppressing a healthy feature leaves it healthy
        // again — the old code stuck the suppressed health on the record.
        let mut c = Component::new();
        let f = c.add_feature(FeatureClass::Extrude);
        c.set_suppressed(f, true).unwrap();
        c.set_suppressed(f, false).unwrap();
        assert!(!c.is_suppressed(f));
        assert_eq!(
            c.feature(f).unwrap().health_state(),
            crate::feature::FeatureHealthState::HealthyFeatureHealthState
        );
    }

    #[test]
    fn moving_the_marker_produces_rolled_back_health() {
        // Finding 6: the marker hides the nodes at and after it; those features report
        // the rolled-back health and derive back when the marker moves or clears.
        let mut c = Component::new();
        let a = c.add_feature(FeatureClass::Extrude);
        let b = c.add_feature(FeatureClass::Extrude);
        let d = c.add_feature(FeatureClass::Extrude);
        assert_eq!(
            c.feature(a).unwrap().health_state(),
            crate::feature::FeatureHealthState::HealthyFeatureHealthState
        );
        c.roll_to(b).unwrap();
        use crate::feature::FeatureHealthState;
        assert_eq!(
            c.feature(a).unwrap().health_state(),
            FeatureHealthState::HealthyFeatureHealthState
        );
        assert_eq!(
            c.feature(b).unwrap().health_state(),
            FeatureHealthState::RolledBackFeatureHealthState
        );
        assert_eq!(
            c.feature(d).unwrap().health_state(),
            FeatureHealthState::RolledBackFeatureHealthState
        );
        // Clearing the rollback derives every feature back to its compute health.
        c.set_timeline_marker(None);
        assert_eq!(
            c.feature(b).unwrap().health_state(),
            FeatureHealthState::HealthyFeatureHealthState
        );
        assert_eq!(
            c.feature(d).unwrap().health_state(),
            FeatureHealthState::HealthyFeatureHealthState
        );
    }

    #[test]
    fn health_derivation_gates_the_message_and_the_marker_insertion() {
        // Finding 6: the message follows the derived health — a Warning feature's
        // message reports while live and goes away while suppressed or rolled back.
        let mut c = Component::new();
        let f = c.add_feature(FeatureClass::Extrude);
        let g = c.add_feature(FeatureClass::Extrude);
        {
            let wf = c.feature_mut(f).unwrap();
            wf.compute_health = crate::feature::FeatureHealthState::WarningFeatureHealthState;
            wf.error_or_warning_message = "thin wall".to_owned();
        }
        assert_eq!(
            c.feature(f).unwrap().error_or_warning_message(),
            "thin wall"
        );
        c.set_suppressed(f, true).unwrap();
        assert_eq!(c.feature(f).unwrap().error_or_warning_message(), "");
        c.set_suppressed(f, false).unwrap();
        assert_eq!(
            c.feature(f).unwrap().error_or_warning_message(),
            "thin wall"
        );
        // A feature created while the marker is active sits at the marker and reports
        // the rolled-back health immediately (finding 1 insertion + finding 6 health).
        c.roll_to(g).unwrap();
        let h = c.add_feature(FeatureClass::Extrude);
        assert_eq!(
            c.feature(h).unwrap().health_state(),
            crate::feature::FeatureHealthState::RolledBackFeatureHealthState
        );
        assert_eq!(c.feature(h).unwrap().error_or_warning_message(), "");
    }

    #[test]
    fn rollback_gate_states() {
        let mut c = Component::new();
        let a = c.add_feature(FeatureClass::Extrude);
        let b = c.add_feature(FeatureClass::Extrude);
        // No rollback active: not rolled back.
        assert_eq!(c.rollback_state(a), RollBackState::NotRolledBack);
        // Roll to b: the marker sits before b, so b (and anything after) is rolled back.
        c.roll_to(b).unwrap();
        assert_eq!(c.rollback_state(b), RollBackState::RolledBack);
        assert_eq!(c.rollback_state(a), RollBackState::NotRolledBack);
        // Suppressed + rolled back: the suppressed variant.
        c.set_suppressed(b, true).unwrap();
        assert_eq!(c.rollback_state(b), RollBackState::RolledBackSuppressed);
        // A direct feature: Direct.
        let mut d = Component::new_direct();
        let f = d.add_feature(FeatureClass::Extrude);
        assert_eq!(d.rollback_state(f), RollBackState::Direct);
    }

    #[test]
    fn timeline_object_is_null_for_direct_features() {
        let mut d = Component::new_direct();
        let f = d.add_feature(FeatureClass::Extrude);
        // §3.1: G returned null for the direct box extrusion and isParametric was false.
        assert_eq!(d.feature(f).unwrap().timeline_object(), None);
        assert!(!d.feature(f).unwrap().is_parametric());
    }

    #[test]
    fn features_collection_lookup_errors() {
        let mut c = Component::new();
        let a = c.add_feature(FeatureClass::Extrude);
        // itemByName uses the timeline name; exact case-sensitive.
        assert!(c.item_by_name("Extrude1").unwrap().is_some());
        assert!(c.item_by_name("extrude1").unwrap().is_none()); // case-sensitive
        assert!(c.item_by_name("NoSuch").unwrap().is_none()); // unknown: no error
        assert!(c.item_by_name("").unwrap().is_none()); // empty: no error
        // Out of range: code 3.
        assert_eq!(c.item(99).unwrap_err(), FeatureError::BadIndex);
        // A dead slot met by itemByName: code 2.
        c.delete_me(a).unwrap();
        assert_eq!(
            c.item_by_name("anything").unwrap_err(),
            FeatureError::EmptySlot
        );
        assert_eq!(c.item(0).unwrap_err(), FeatureError::EmptySlot);
    }

    #[test]
    fn a_failed_public_lookup_records_and_a_successful_one_clears() {
        // Finding 12: the public collection lookup runs at the API boundary — the failed
        // lookup records into the last-error sink without the caller bridging the Err,
        // and a following successful outermost call clears it.
        use crate::error::{FeatureErrorCode, clear_last_error, get_last_error};
        clear_last_error();
        let mut c = Component::new();
        let first = c.add_feature(FeatureClass::Extrude);
        // Failed lookup: index out of range — code 3, recorded.
        assert_eq!(c.item(99).unwrap_err(), FeatureError::BadIndex);
        let record = get_last_error();
        assert_eq!(record.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(record.message(), "Index is outside the collection");
        // A successful lookup clears the record (the scope's entry reset).
        assert_eq!(c.item(0).unwrap().unwrap().id(), first);
        assert_eq!(get_last_error().code(), FeatureErrorCode::Ok);
        assert_eq!(get_last_error().message(), "");
        // A dead slot met by itemByName: code 2, recorded.
        c.delete_me(first).unwrap();
        assert_eq!(
            c.item_by_name("Extrude1").unwrap_err(),
            FeatureError::EmptySlot
        );
        assert_eq!(
            get_last_error().code(),
            FeatureErrorCode::InternalValidationError
        );
    }

    #[test]
    fn field_specific_edits_keep_the_arena_invariants() {
        // Finding 13: the public API edits fields through validated members; the
        // clone-assign attack (clone A, assign through feature_mut(B)) is closed —
        // Feature is no longer Clone and feature_mut is crate-internal (compile-time
        // probes in feature.rs). This test asserts the invariant the attack broke:
        // deleting B can never remove A's parameters.
        let mut c = Component::new();
        let a = c.add_feature(FeatureClass::Extrude);
        let b = c.add_feature(FeatureClass::Extrude);
        let a_params = c.feature(a).unwrap().parameters().to_vec();
        assert!(!a_params.is_empty());
        // Field-specific edits go through the validated members only.
        c.rename(a, "ExtrudeX").unwrap();
        assert_eq!(c.feature(a).unwrap().name(), "ExtrudeX");
        assert_eq!(c.feature(b).unwrap().name(), "Extrude2"); // B untouched
        // Deleting B leaves A's record and parameters intact.
        c.delete_me(b).unwrap();
        assert!(c.feature(b).is_none());
        assert_eq!(c.feature(a).unwrap().name(), "ExtrudeX");
        for pid in &a_params {
            assert!(c.param(*pid).is_some(), "A's parameter {pid:?} survived");
        }
    }

    #[test]
    fn the_allocation_helpers_widen_and_check() {
        // Finding 14: the index is the store's length widened to the u64 handle, and
        // the counter's next value is checked — both settle before any mutation.
        assert_eq!(arena_index(0), 0);
        assert_eq!(arena_index(7), 7);
        assert_eq!(counter_next(0, "test"), 1);
        assert_eq!(counter_next(u64::MAX - 1, "test"), u64::MAX);
    }

    #[test]
    #[should_panic(expected = "Extrude counter exhausted")]
    fn the_class_name_counter_reports_exhaustion() {
        // Finding 14: a per-class counter at its maximum reports instead of wrapping
        // (panic with overflow checks on, silent wrap off) and reissuing a name.
        let mut c = Component::new();
        c.class_counters[FeatureClass::Extrude.index()] = u64::MAX;
        c.add_feature(FeatureClass::Extrude);
    }

    #[test]
    #[should_panic(expected = "occurrence counter exhausted")]
    fn the_occurrence_counter_reports_exhaustion() {
        let mut c = Component::new();
        c.occurrences_allocated = u64::MAX;
        c.allocate_occurrence();
    }

    #[test]
    fn extent_arena_and_attachment() {
        use crate::extent::ExtentDefinition;
        use crate::feature::ExtentRole;
        let mut c = Component::new();
        let f = c.add_feature(FeatureClass::Extrude);
        let e = c.add_extent(ExtentDefinition::create_through_all());
        assert_eq!(c.extent(e).unwrap().parent_feature(), None); // standalone
        c.set_extent_parent(e, f).unwrap();
        assert_eq!(c.extent(e).unwrap().parent_feature(), Some(f));
        // The role-aware binding records the feature-side reference (finding 4): a
        // start extent and two side extents are stored explicitly.
        let one = c.add_extent(ExtentDefinition::create_through_all());
        let two = c.add_extent(ExtentDefinition::create_through_all());
        let start = c.add_extent(ExtentDefinition::create_through_all());
        c.bind_extent(start, f, ExtentRole::Start).unwrap();
        c.bind_extent(one, f, ExtentRole::SideOne).unwrap();
        c.bind_extent(two, f, ExtentRole::SideTwo).unwrap();
        let bindings = c.feature(f).unwrap().extent_bindings();
        assert_eq!(bindings.start, Some(start));
        assert_eq!(bindings.side_one, Some(one));
        assert_eq!(bindings.side_two, Some(two));
    }

    #[test]
    fn add_at_marker_inserts_before_the_rolled_back_node() {
        // Finding 1: roll to B in [A, B, C] and add D — D is inserted at the marker, so
        // it becomes the node immediately after the marker and B, C shift behind it.
        let mut c = Component::new();
        let a = c.add_feature(FeatureClass::Extrude);
        let b = c.add_feature(FeatureClass::Extrude);
        let last = c.add_feature(FeatureClass::Extrude);
        c.roll_to(b).unwrap();
        let d = c.add_feature(FeatureClass::Extrude);
        // The new feature takes the marker's index; the positions behind shift together.
        assert_eq!(c.feature(d).unwrap().timeline_slot, Some(1));
        assert_eq!(c.feature(a).unwrap().timeline_slot, Some(0));
        assert_eq!(c.feature(b).unwrap().timeline_slot, Some(2));
        assert_eq!(c.feature(last).unwrap().timeline_slot, Some(3));
        // The gate passes only the node immediately after the marker: C — which the
        // old "at or after" rule let through — is the distinct PastMarker state.
        assert_eq!(c.rollback_state(d), RollBackState::RolledBack);
        assert_eq!(c.rollback_state(b), RollBackState::PastMarker);
        assert_eq!(c.rollback_state(last), RollBackState::PastMarker);
        assert_eq!(c.rollback_state(a), RollBackState::NotRolledBack);
        // Creation-order enumeration stays independent of the timeline order (U-GEN1).
        let order: Vec<FeatureId> = c.iter_creation_order().map(Feature::id).collect();
        assert_eq!(order, vec![a, b, last, d]);
    }

    #[test]
    fn timeline_nodes_include_non_feature_objects() {
        // Finding 1: the timeline accommodates sketches and other non-feature nodes:
        // they occupy slots and an insert at the marker counts them.
        let mut c = Component::new();
        let a = c.add_feature(FeatureClass::Extrude);
        let b = c.add_feature(FeatureClass::Extrude);
        // With no rollback active a node goes at the end.
        assert_eq!(c.add_timeline_node("Sketch").unwrap(), 2);
        assert_eq!(c.feature(a).unwrap().timeline_slot, Some(0));
        assert_eq!(c.feature(b).unwrap().timeline_slot, Some(1));
        // Rolled back to b: a node added now goes at the marker — before b — and b's
        // position shifts behind it.
        c.roll_to(b).unwrap();
        assert_eq!(c.add_timeline_node("Sketch").unwrap(), 1);
        assert_eq!(c.feature(b).unwrap().timeline_slot, Some(2));
        assert_eq!(c.rollback_state(b), RollBackState::PastMarker); // the sketch sits between
        // A direct design has no timeline: no node.
        let mut d = Component::new_direct();
        assert_eq!(d.add_timeline_node("Sketch"), None);
    }

    #[test]
    fn delete_maintains_the_timeline_positions_and_marker() {
        let mut c = Component::new();
        let a = c.add_feature(FeatureClass::Extrude);
        let b = c.add_feature(FeatureClass::Extrude);
        let last = c.add_feature(FeatureClass::Extrude);
        // Roll to b; delete a (before the marker): the marker keeps sitting before b.
        c.roll_to(b).unwrap();
        c.delete_me(a).unwrap();
        assert_eq!(c.feature(b).unwrap().timeline_slot, Some(0));
        assert_eq!(c.feature(last).unwrap().timeline_slot, Some(1));
        assert_eq!(c.rollback_state(b), RollBackState::RolledBack);
        // Delete the node at the marker (b): the marker stays and last becomes the
        // node immediately after it.
        c.delete_me(b).unwrap();
        assert_eq!(c.feature(last).unwrap().timeline_slot, Some(0));
        assert_eq!(c.rollback_state(last), RollBackState::RolledBack);
    }

    #[test]
    fn foreign_handles_are_rejected_by_the_owner_component() {
        // Finding 2: handles are owner-qualified — a handle from one component resolves
        // to nothing in another, even when its index is in range (c2 has a feature at
        // index 0 too, so the old bare-index handles would have resolved it wrongly).
        let mut c1 = Component::new();
        let mut c2 = Component::new();
        let f1 = c1.add_feature(FeatureClass::Extrude);
        let f2 = c2.add_feature(FeatureClass::Extrude);
        assert_eq!(f1.index(), f2.index()); // same arena index, different owners
        let e1 = c1.add_extent(ExtentDefinition::create_through_all());
        let p1 = c1.add_profile(ProfileGeometry {
            normal: cw_math::Vector3::new(0.0, 0.0, 1.0),
            origin: cw_math::Point3::ORIGIN,
            shape: crate::extrude::ProfileShape::Circle {
                center: cw_math::Point3::ORIGIN,
                radius: 1.0,
            },
        });
        let d1 = c1.allocate_param("AlongDistance", "0");
        // Feature handles: every accessor and mutator rejects the foreign handle.
        assert!(c2.feature(f1).is_none());
        assert!(c2.feature_mut(f1).is_none());
        assert!(!c2.is_live(f1));
        assert_eq!(c2.name(f1), None);
        // Finding 12: a foreign (missing) handle reads Missing, not Direct.
        assert_eq!(c2.rollback_state(f1), RollBackState::Missing);
        assert!(c2.extrude_state(f1).is_none());
        assert!(c2.computed(f1).is_none());
        assert!(c2.delete_me(f1).is_err());
        // Extent handles: rejected by the accessors and the binding setters.
        assert!(c2.extent(e1).is_none());
        assert!(c2.extent_mut(e1).is_none());
        assert!(c2.set_extent_parent(e1, f2).is_err());
        assert!(
            c2.bind_extent(e1, f2, crate::feature::ExtentRole::Start)
                .is_err()
        );
        // Profile and parameter handles: rejected by their owners' accessors.
        assert!(c2.profile(p1).is_none());
        assert_eq!(c2.param(d1), None);
        assert_eq!(c2.param_mut(d1), None);
        // The owning component still resolves everything.
        assert!(c1.feature(f1).is_some());
        assert!(c1.extent(e1).is_some());
        assert!(c1.profile(p1).is_some());
        assert!(c1.param(d1).is_some());
        // A foreign swap changes nothing.
        c2.swap_timeline_slots(f1, f2);
        assert_eq!(c1.feature(f1).unwrap().timeline_slot, Some(0));
        assert_eq!(c2.feature(f2).unwrap().timeline_slot, Some(0));
    }

    #[test]
    fn entity_tokens_are_unique_across_components() {
        // Finding 2: the bare creation-sequence token collided across components (each
        // component's counter starts at 1); the token now names the owning component.
        let mut c1 = Component::new();
        let mut c2 = Component::new();
        let f1 = c1.add_feature(FeatureClass::Extrude);
        let f2 = c2.add_feature(FeatureClass::Extrude);
        assert_ne!(
            c1.feature(f1).unwrap().entity_token(),
            c2.feature(f2).unwrap().entity_token()
        );
    }
}
