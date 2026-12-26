//! The hole family model (A–L §6): the tap types (§6.2), the per-feature hole state
//! (§6.3), the [`HoleFeatureInput`]/[`HoleFeature`]/[`HoleFeatures`] family (§6.1–§6.3)
//! and the hole-owner path of `ClearanceHoleInfo.redefine` (§6.6/§6.7).
//!
//! The hole-owned redefine is the one external reference of [`crate::clearance`]:
//! [`redefine_hole_clearance_info`] applies the roll-back gate first (only when the
//! hole is parametric, §1.6), then the same validation as
//! [`crate::clearance::ClearanceHoleInfo::create`], then rebuilds the hole input
//! from the feature, applies the new clearance key and re-executes it as an edit
//! with its own undo label: the stored key changes, the geometry does not (§6.7).
//!
//! The creation routine of `HoleFeatures::add` lives in [`crate::hole_add`]; the
//! tapped-thread side of the input (`setToTappedHole`, the hidden thread feature)
//! lands with the thread model (§14 of the M–Z map).

use cw_math::Point3;
use cw_topology::{EdgeId, FaceId, VertexId};

use crate::clearance::{ClearanceHoleFits, ClearanceHoleInfo};
use crate::component::Component;
use crate::error::FeatureError;
use crate::extent::{
    ExtentDefinition, ExtentDirection, ExtentId, GeometryIdentity, PlaneId, ValueInput,
};
use crate::feature::{Feature, FeatureClass, FeatureId};
use crate::parameter::{ModelParameter, ParamId};

/// `holeTapType` (§6.2): starts [`HoleTapType::Simple`]; `setToClearanceHole` makes
/// it [`HoleTapType::Clearance`], `setToTappedHole` [`HoleTapType::Tapped`] or
/// [`HoleTapType::TaperTapped`] (a tapered thread), `setToSimpleHole` back to
/// [`HoleTapType::Simple`]. The numeric values are the request wire values: the
/// tap type starts as Simple (0), the clearance step sets 1, the thread step 2 or
/// 3 (§6.7, request builder).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum HoleTapType {
    /// A plain hole: no tap information (the default).
    #[default]
    Simple = 0,
    /// A clearance hole: the fastener key is recorded, the geometry comes from the
    /// `create*Input` call, never from the table (§6.7, U-HO4).
    Clearance = 1,
    /// A straight tapped hole.
    Tapped = 2,
    /// A tapered tapped hole.
    TaperTapped = 3,
}

impl HoleTapType {
    /// The numeric value the request builder writes (§6.7).
    #[must_use]
    pub const fn api_value(self) -> i32 {
        self as i32
    }
}

/// The stored hole state (§6.3): what the feature carries between edits. The
/// geometry parameters live in the parameter registry; this state holds the
/// tap-specific record and the persisted family state (the position definition
/// and its references, the extent, the direction flag, `isModeled` and the
/// full-length/offset settings).
#[derive(Clone, Debug)]
pub struct HoleState {
    /// The tap type (§6.2).
    pub tap_type: HoleTapType,
    /// The stored clearance fastener key (§6.7: standard, fastener type, size,
    /// fit — the info carries the hole as its owner), `None` unless the tap type
    /// is [`HoleTapType::Clearance`].
    pub clearance: Option<ClearanceHoleInfo>,
    /// The stored tapped record (§6.2 `setToTappedHole`: the resolved thread
    /// information), `None` unless the tap type is [`HoleTapType::Tapped`] or
    /// [`HoleTapType::TaperTapped`]. The hidden thread copies it at creation.
    pub tapped: Option<TappedRecord>,
    /// The hole type (§6.3): Simple, Counterbore or Countersink.
    pub hole_type: HoleTypes,
    /// The counterbore head parameters (§6.3: the `CBDepth`/`CBDiameter`
    /// roles the counterbore factory's values create at `add`); `None` on a
    /// hole of another shape.
    pub cb_depth: Option<ParamId>,
    pub cb_diameter: Option<ParamId>,
    /// The countersink head parameters (§6.3: the `CSDiameter`/`CSAngle`
    /// roles the countersink factory's values create at `add`); `None` on a
    /// hole of another shape.
    pub cs_diameter: Option<ParamId>,
    pub cs_angle: Option<ParamId>,
    /// The stored position definition (§6.3, §6.4): null when the hole has none.
    pub position: Option<HolePositionDefinition>,
    /// The bound extent definition (§6.3 `extentDefinition`): a distance extent
    /// for a depth, [`ExtentKindData::All`](crate::extent::ExtentKindData::All)
    /// for a point-positioned through hole (U-HO2),
    /// [`ExtentKindData::OneSideTo`](crate::extent::ExtentKindData::OneSideTo)
    /// after a successful face-target
    /// edit. `None` until an extent setter runs.
    pub extent: Option<ExtentId>,
    /// `isDefaultDirection` (§6.2, U-HO6: the input constructor sets it true;
    /// false reverses the hole direction).
    pub is_default_direction: bool,
    /// `isModeled` (§6.2: physical versus cosmetic thread; used only when
    /// tapped, ignored otherwise).
    pub is_modeled: bool,
    /// `isFullLength` (§6.2: false on the input — the header says true, U-HO9;
    /// only true can be set through the setter).
    pub is_full_length: bool,
    /// The stored thread length (`None` until `setLengthAndOffset`).
    pub thread_length: Option<ValueInput>,
    /// The stored thread offset (`None` until `setLengthAndOffset`).
    pub thread_offset: Option<ValueInput>,
}

impl HoleState {
    /// A fresh state: a simple hole with no tap information and the settled
    /// defaults (§6.2: `isDefaultDirection` true, `isModeled` and `isFullLength`
    /// false, no position, no extent).
    #[must_use]
    pub fn new() -> Self {
        Self {
            tap_type: HoleTapType::Simple,
            clearance: None,
            tapped: None,
            hole_type: HoleTypes::SimpleHoleType,
            cb_depth: None,
            cb_diameter: None,
            cs_diameter: None,
            cs_angle: None,
            position: None,
            extent: None,
            is_default_direction: true,
            is_modeled: false,
            is_full_length: false,
            thread_length: None,
            thread_offset: None,
        }
    }
}

impl Default for HoleState {
    fn default() -> Self {
        Self::new()
    }
}

/// `ClearanceHoleInfo.redefine` on an info taken from a hole (§6.6, §6.7):
///
/// 1. the roll-back gate runs **first** — only when the hole is parametric (§1.6:
///    the gate applies when the hole is parametric, an internal check in the
///    clearance-info implementation); a direct hole is edited directly, with no
///    gate;
/// 2. then the same validation as `create` runs in the same order — a null
///    `standard`, `fastenerType` or `size` fails with code 3 each, then the
///    combination is looked up and a failed lookup fails with code 3 (the
///    lookup's numbers are discarded: the API path never applies them, U-HO4);
/// 3. the hole input is rebuilt from the feature, `setToClearanceHole` is applied
///    to it and the edit re-executes with its own undo label: the stored key
///    changes, the geometry does not.
///
/// A hole without a stored hole state (not a hole feature, or a foreign id) fails
/// with code 2: the rebuild has nothing to rebuild from.
pub fn redefine_hole_clearance_info(
    component: &mut Component,
    hole: FeatureId,
    standard: Option<&str>,
    fastener_type: Option<&str>,
    size: Option<&str>,
    fit: ClearanceHoleFits,
) -> Result<bool, FeatureError> {
    // The gate runs first (§6.7), before the argument checks — and only for a
    // parametric hole (§1.6: the gate applies when the hole is parametric).
    if component.feature(hole).is_some_and(|f| f.is_parametric()) {
        component.rollback_state(hole).check()?;
    }

    // The same validation as `create` (§6.6): the null checks in order, then the
    // table lookup, whose numbers are discarded (§6.7).
    let mut info = ClearanceHoleInfo::create(standard, fastener_type, size, fit)?;
    info.set_owner(Some(hole));

    // The stored key changes; the geometry does not (§6.7).
    let state = component
        .hole_state_mut(hole)
        .ok_or(FeatureError::InternalValidation(
            "hole feature without a hole state",
        ))?;
    state.tap_type = HoleTapType::Clearance;
    state.clearance = Some(info);

    // The edit re-executes as one request whose undo label means "make this a
    // clearance hole" (distinct from the label of the `setToClearanceHole` setter).
    component.record_undo_label("Make clearance hole");
    Ok(true)
}

// ---------------------------------------------------------------------------
// The hole family (§6.1–§6.3)
// ---------------------------------------------------------------------------

/// `HoleTypes` (§6.3): the hole shape. The numeric values are the API wire values.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum HoleTypes {
    /// A single-diameter hole (the default of the input).
    #[default]
    SimpleHoleType = 0,
    /// A counterbored hole.
    CounterboreHoleType = 1,
    /// A countersunk hole.
    CountersinkHoleType = 2,
}

impl HoleTypes {
    /// The numeric value the API reports.
    #[must_use]
    pub const fn api_value(self) -> i32 {
        self as i32
    }

    /// The wire-value mapping; out-of-range values map to `None`.
    #[must_use]
    pub const fn from_api_value(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::SimpleHoleType),
            1 => Some(Self::CounterboreHoleType),
            2 => Some(Self::CountersinkHoleType),
            _ => None,
        }
    }
}

/// `HoleEdgePositions` (§6.2 `setPositionOnEdge`, m-z §8): the position on an edge.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum HoleEdgePositions {
    /// The edge's start point (0).
    #[default]
    EdgeStartPointPosition = 0,
    /// The edge's middle point (1).
    EdgeMidPointPosition = 1,
    /// The edge's end point (2).
    EdgeEndPointPosition = 2,
}

impl HoleEdgePositions {
    /// The numeric value the API reports.
    #[must_use]
    pub const fn api_value(self) -> i32 {
        self as i32
    }

    /// The wire-value mapping; out-of-range values map to `None`.
    #[must_use]
    pub const fn from_api_value(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::EdgeStartPointPosition),
            1 => Some(Self::EdgeMidPointPosition),
            2 => Some(Self::EdgeEndPointPosition),
            _ => None,
        }
    }
}

/// An opaque sketch handle: the sketch lane owns the sketches, the hole layer only
/// carries the reference. The U-HO3 mixed-sketch check compares these.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct SketchRef(u32);

impl SketchRef {
    /// Wraps a raw sketch index.
    #[must_use]
    pub const fn new(index: u32) -> Self {
        Self(index)
    }

    /// The raw sketch index.
    #[must_use]
    pub const fn index(self) -> u32 {
        self.0
    }
}

/// A sketch point (§6.2): the world position and the owning sketch. The owning
/// sketch is what the U-HO3 mixed-sketch check compares; the orientation of a
/// sketch-point-positioned hole comes from the sketch normal (the geometry layer
/// supplies it — UNCERTAIN.md, CF-25).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SketchPoint {
    /// The world position of the point (cm).
    pub point: Point3,
    /// The sketch the point belongs to.
    pub sketch: SketchRef,
}

impl SketchPoint {
    /// Builds a sketch point.
    #[must_use]
    pub const fn new(point: Point3, sketch: SketchRef) -> Self {
        Self { point, sketch }
    }
}

/// The planar entity a position is set on (§6.2): a planar BRep face or a
/// construction plane. It sets the orientation; the hole's natural direction is
/// **opposite** the plane normal (§6.2).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum PlanarEntity {
    /// A planar BRep face (the topology layer's face id).
    Face(FaceId),
    /// A construction plane (the opaque plane id of the extent layer).
    Plane(PlaneId),
}

/// The point argument of `setPositionByPoint` (§6.2): a Point3D — projected along
/// the plane normal, **not** associative — or a BRepVertex — associative. The
/// vertex resolves to a world point only through the geometry layer (UNCERTAIN.md,
/// CF-25).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum PositionPoint {
    /// A Point3D seed.
    Point(Point3),
    /// A BRep vertex (associative).
    Vertex(VertexId),
}

/// A hole position definition (§6.4 + m-z §8): `HolePositionDefinition` is an
/// abstract base with no members — it exists only for type dispatch, which in this
/// model is the enum itself. The subtypes carry the references; all are read-only
/// views of an existing hole unless the setter is marked otherwise.
#[derive(Clone, Debug, PartialEq)]
pub enum HolePositionDefinition {
    /// `AtCenterHolePositionDefinition`: centered on a circular or elliptical edge.
    AtCenter {
        /// The orientation and start plane.
        planar_entity: PlanarEntity,
        /// The circular or elliptical edge.
        center_edge: EdgeId,
    },
    /// `OnEdgeHolePositionDefinition`: at the edge's start, middle or end point.
    OnEdge {
        /// The orientation and start plane.
        planar_entity: PlanarEntity,
        /// The edge.
        edge: EdgeId,
        /// Which point of the edge.
        position: HoleEdgePositions,
    },
    /// `PlaneAndOffsetsHolePositionDefinition`: the seed `point` is projected onto
    /// the plane and picks one of several solutions; each edge must be a linear
    /// BRepEdge and the offset is measured along the perpendicular from it. When
    /// `edge_two` is given, `offset_two` is required (the setter enforces it).
    PlaneAndOffsets {
        /// The orientation and start plane.
        planar_entity: PlanarEntity,
        /// The approximate seed point (its coordinates are read in the space of
        /// the component that owns the planar entity natively).
        point: Point3,
        /// The first linear edge.
        edge_one: EdgeId,
        /// The offset from the first edge.
        offset_one: ValueInput,
        /// The second linear edge (`None` when the hole uses one offset).
        edge_two: Option<EdgeId>,
        /// The offset from the second edge (required when `edge_two` is given).
        offset_two: Option<ValueInput>,
    },
    /// `PointHolePositionDefinition`: a point on a planar entity.
    Point {
        /// The orientation and start plane.
        planar_entity: PlanarEntity,
        /// The point (a Point3D or an associative vertex).
        point: PositionPoint,
    },
    /// `SketchPointHolePositionDefinition`: a single sketch point; the orientation
    /// comes from the sketch normal.
    SketchPoint {
        /// The sketch point.
        sketch_point: SketchPoint,
    },
    /// `SketchPointsHolePositionDefinition`: one hole per point in a single
    /// feature. All points must come from one sketch (U-HO3).
    SketchPoints {
        /// The points; the first world point supplies the feature position
        /// (U-HO1).
        points: Vec<SketchPoint>,
    },
}

impl HolePositionDefinition {
    /// The sketch points when this is a sketch-point definition, otherwise `None`.
    #[must_use]
    pub fn as_sketch_points(&self) -> Option<&[SketchPoint]> {
        match self {
            Self::SketchPoint { sketch_point } => Some(std::slice::from_ref(sketch_point)),
            Self::SketchPoints { points } => Some(points),
            _ => None,
        }
    }

    /// Whether the definition mixes points of more than one sketch (U-HO3: the
    /// mixed-sketch check).
    #[must_use]
    pub fn mixes_sketches(&self) -> bool {
        let Some(points) = self.as_sketch_points() else {
            return false;
        };
        points
            .first()
            .is_some_and(|first| points.iter().any(|p| p.sketch != first.sketch))
    }

    /// The world position the feature reports (§6.3 `position`): for multiple
    /// sketch points the **first** point in the tested collection supplies the
    /// position in model space (U-HO1). `None` for the point-less or
    /// geometry-derived definitions (the geometry layer computes them —
    /// UNCERTAIN.md, CF-25) and for a vertex point that has not resolved.
    #[must_use]
    pub fn first_world_point(&self) -> Option<Point3> {
        match self {
            Self::Point {
                point: PositionPoint::Point(p),
                ..
            } => Some(*p),
            Self::SketchPoint { sketch_point } => Some(sketch_point.point),
            Self::SketchPoints { points } => points.first().map(|p| p.point),
            _ => None,
        }
    }
}

// ---------------------------------------------------------------------------
// HoleFeatureInput (§6.2)
// ---------------------------------------------------------------------------

/// The settled tip-angle default (§6.2): 118°.
pub const HOLE_DEFAULT_TIP_ANGLE: f64 = 118.0 * std::f64::consts::PI / 180.0;

/// `HoleFeatureInput` (§6.2): the creation input for a hole. The tap setters are
/// **destructive** — each drops the other tap records. `setLengthAndOffset` fails
/// unless `setToTappedHole` ran on the same input.
#[derive(Clone, Debug)]
pub struct HoleFeatureInput {
    /// The input's tap type (§6.2): `Simple` by default.
    tap_type: HoleTapType,
    /// The hole shape (§6.1): set by the `create*Input` factory (simple,
    /// counterbore or countersink).
    hole_type: HoleTypes,
    /// The fastener key set by `setToClearanceHole`, `None` until set.
    clearance: Option<ClearanceHoleInfo>,
    /// The thread information set by `setToTappedHole`, `None` until set.
    tapped: Option<TappedRecord>,
    /// The position definition, `None` until a position setter runs.
    position: Option<HolePositionDefinition>,
    /// The hole diameter (the `HoleDiameter` role), set by the `create*Input`
    /// factories. `None` until a factory stores one.
    diameter: Option<ValueInput>,
    /// The extent definition: a distance depth, the hole through-all (`All`) or
    /// the face-target (`OneSideTo`) definition. `None` until an extent setter
    /// runs (§6.2).
    extent: Option<ExtentDefinition>,
    /// The tip angle (radians), real by default (§6.2: 118°).
    tip_angle: ValueInput,
    /// The stored depth: the distance extent's value, or the 1.0 cm seed a
    /// through-all or face-target extent leaves when none is stored.
    depth: Option<ValueInput>,
    /// The counterbore diameter and depth `createCounterboreInput` stores.
    counterbore: Option<(ValueInput, ValueInput)>,
    /// The countersink diameter and angle `createCountersinkInput` stores.
    countersink: Option<(ValueInput, ValueInput)>,
    /// `isDefaultDirection`: true from the constructor (U-HO6).
    is_default_direction: bool,
    /// `isModeled`: false from the constructor (§6.2).
    is_modeled: bool,
    /// `isFullLength`: false from the constructor (U-HO9: the header says true).
    is_full_length: bool,
    /// The thread length/offset pair from `setLengthAndOffset`.
    thread_length: Option<ValueInput>,
    thread_offset: Option<ValueInput>,
    /// `design_parametric`: the component owns the hole's parameters when true.
    pub design_parametric: bool,
    /// Set for a rebuild from an existing feature (§1.6 edit path).
    pub edit_of: Option<FeatureId>,
    /// The timeline slot the input creates the feature in (parametric components).
    pub creation_occurrence: Option<u32>,
}

/// The tapped record (§6.2 `setToTappedHole`): the thread information the
/// call was given, already resolved against the thread tables (family, size,
/// designation and class). The hole's hidden thread copies it at creation.
#[derive(Clone, Debug)]
pub struct TappedRecord {
    /// The resolved thread information.
    pub info: crate::thread::ThreadInfo,
}

impl HoleFeatureInput {
    /// The constructor (§6.2): Simple tap type, tip angle = 118° real, direction
    /// flag true, `isModeled` false, `isFullLength` false (U-HO9), no position,
    /// no extent.
    pub(crate) fn new(design_parametric: bool) -> Self {
        Self {
            tap_type: HoleTapType::Simple,
            hole_type: HoleTypes::SimpleHoleType,
            clearance: None,
            tapped: None,
            position: None,
            diameter: None,
            extent: None,
            tip_angle: ValueInput::Real(HOLE_DEFAULT_TIP_ANGLE),
            depth: None,
            counterbore: None,
            countersink: None,
            is_default_direction: true,
            is_modeled: false,
            is_full_length: false,
            thread_length: None,
            thread_offset: None,
            design_parametric,
            edit_of: None,
            creation_occurrence: None,
        }
    }

    /// `createSimpleInput(holeDiameter)`: a single-diameter hole input (§6.1).
    /// The diameter is the `HoleDiameter` role (a real is in cm). No position
    /// and no extent yet (§6.1: `add` requires a position).
    pub fn create_simple_input(
        diameter: ValueInput,
        design_parametric: bool,
    ) -> Result<Self, FeatureError> {
        let mut input = Self::new(design_parametric);
        input.hole_type = HoleTypes::SimpleHoleType;
        input.set_diameter(diameter)?;
        Ok(input)
    }

    /// `createCounterboreInput(holeDiameter, counterboreDiameter, counterboreDepth)`
    /// (§6.1): the arguments are checked for null in that order (code 3) and all three
    /// are stored; `add` creates the counterbore parameters from them.
    pub fn create_counterbore_input(
        diameter: Option<ValueInput>,
        counterbore_diameter: Option<ValueInput>,
        counterbore_depth: Option<ValueInput>,
        design_parametric: bool,
    ) -> Result<Self, FeatureError> {
        let diameter = diameter.ok_or(FeatureError::NullArgument("holeDiameter"))?;
        let cb_diameter =
            counterbore_diameter.ok_or(FeatureError::NullArgument("counterboreDiameter"))?;
        let cb_depth = counterbore_depth.ok_or(FeatureError::NullArgument("counterboreDepth"))?;
        let mut input = Self::new(design_parametric);
        input.hole_type = HoleTypes::CounterboreHoleType;
        input.set_diameter(diameter)?;
        input.counterbore = Some((cb_diameter, cb_depth));
        Ok(input)
    }

    /// `createCountersinkInput(holeDiameter, countersinkDiameter, countersinkAngle)`
    /// (§6.1): the arguments are checked for null in that order (code 3) and all three
    /// are stored; `add` creates the countersink parameters from them.
    pub fn create_countersink_input(
        diameter: Option<ValueInput>,
        countersink_diameter: Option<ValueInput>,
        countersink_angle: Option<ValueInput>,
        design_parametric: bool,
    ) -> Result<Self, FeatureError> {
        let diameter = diameter.ok_or(FeatureError::NullArgument("holeDiameter"))?;
        let cs_diameter =
            countersink_diameter.ok_or(FeatureError::NullArgument("countersinkDiameter"))?;
        let cs_angle = countersink_angle.ok_or(FeatureError::NullArgument("countersinkAngle"))?;
        let mut input = Self::new(design_parametric);
        input.hole_type = HoleTypes::CountersinkHoleType;
        input.set_diameter(diameter)?;
        input.countersink = Some((cs_diameter, cs_angle));
        Ok(input)
    }

    /// Stores the hole diameter (§6.1 `create*Input`): a real is in cm; a
    /// non-positive real fails with code 3 (the factory's argument check). An
    /// expression input is accepted as given.
    pub fn set_diameter(&mut self, diameter: ValueInput) -> Result<(), FeatureError> {
        match &diameter {
            ValueInput::Real(r) if *r > 0.0 => {}
            ValueInput::Real(_) => return Err(FeatureError::InvalidArgument("hole diameter")),
            ValueInput::Expression(_) => {}
        }
        self.diameter = Some(diameter);
        Ok(())
    }

    /// The stored hole diameter.
    #[must_use]
    pub const fn diameter(&self) -> Option<&ValueInput> {
        self.diameter.as_ref()
    }

    /// The hole shape the factory set (§6.1).
    #[must_use]
    pub const fn hole_type(&self) -> HoleTypes {
        self.hole_type
    }

    /// `tapType` (get/set). The setter is a plain wire-value mapping; out-of-range
    /// values are refused with code 3.
    pub fn tap_type(&self) -> HoleTapType {
        self.tap_type
    }

    pub fn set_tap_type(&mut self, value: HoleTapType) -> Result<(), FeatureError> {
        self.tap_type = value;
        Ok(())
    }

    /// `fastenerStandard`: the standard of the stored clearance info; `None`
    /// when the input carries no clearance info (a tapped hole records thread
    /// information, not a fastener key).
    #[must_use]
    pub fn fastener_standard(&self) -> Option<&str> {
        self.clearance.as_ref().map(ClearanceHoleInfo::standard)
    }

    /// `setToClearanceHole(info)` (§6.2): stores the info, drops the tapped
    /// record, keeps the tap type. The info's own fastener key is stored. Does
    /// **not** resize anything (U-HO4).
    pub fn set_to_clearance_hole(&mut self, info: &ClearanceHoleInfo) -> Result<(), FeatureError> {
        self.tapped = None;
        self.tap_type = HoleTapType::Clearance;
        self.clearance = Some(info.clone());
        Ok(())
    }

    /// `setToTappedHole(threadInfo)` (§6.2): a missing info fails with code 3.
    /// Otherwise the call drops the clearance info and stores the thread
    /// information; the tap type becomes [`HoleTapType::TaperTapped`] for a
    /// tapered info and [`HoleTapType::Tapped`] otherwise. A tapered info also
    /// forces full length on and modelling off, and drops any stored thread
    /// length and offset.
    pub fn set_to_tapped_hole(
        &mut self,
        info: Option<&crate::thread::ThreadInfo>,
    ) -> Result<(), FeatureError> {
        let info = info.ok_or(FeatureError::NullArgument("threadInfo"))?;
        self.clearance = None;
        let tapered = info.is_tapered();
        self.tap_type = if tapered {
            HoleTapType::TaperTapped
        } else {
            HoleTapType::Tapped
        };
        if tapered {
            self.is_full_length = true;
            self.is_modeled = false;
            self.thread_length = None;
            self.thread_offset = None;
        }
        self.tapped = Some(TappedRecord { info: info.clone() });
        Ok(())
    }

    /// `setToSimpleHole`: drops both tap records.
    pub fn set_to_simple_hole(&mut self) -> Result<(), FeatureError> {
        self.clearance = None;
        self.tapped = None;
        self.tap_type = HoleTapType::Simple;
        Ok(())
    }

    /// `setPositionOnEdge` and friends: the position setters store the given
    /// definition. `setPositionBySketchPoints` checks the mixed-sketch rule
    /// (U-HO3: code 2 on the input).
    pub fn set_position(&mut self, position: HolePositionDefinition) -> Result<(), FeatureError> {
        if position.mixes_sketches() {
            return Err(FeatureError::InternalValidation("mixed sketches"));
        }
        self.position = Some(position);
        Ok(())
    }

    /// `setPositionByPoint`: a point (projected, non-associative) or a vertex
    /// (associative) on a planar entity.
    pub fn set_position_by_point(
        &mut self,
        planar_entity: PlanarEntity,
        point: PositionPoint,
    ) -> Result<(), FeatureError> {
        self.position = Some(HolePositionDefinition::Point {
            planar_entity,
            point,
        });
        Ok(())
    }

    /// `setLengthAndOffset(length, offset)` (§6.2): fails with code 3 unless
    /// `setToTappedHole` ran first. Side effect: `isFullLength` becomes false.
    /// An offset of 0 is valid.
    pub fn set_length_and_offset(
        &mut self,
        length: ValueInput,
        offset: ValueInput,
    ) -> Result<(), FeatureError> {
        if self.tap_type != HoleTapType::Tapped && self.tapped.is_none() {
            return Err(FeatureError::NullArgument("setLengthAndOffset"));
        }
        self.is_full_length = false;
        self.thread_length = Some(length);
        self.thread_offset = Some(offset);
        Ok(())
    }

    /// `isFullLength` setter (§6.2): only `true` can be set; `false` is code 3.
    /// Setting true does **not** clear the stored length/offset; creation ignores
    /// them while the flag is true (U-HO9).
    pub fn set_is_full_length(&mut self, value: bool) -> Result<(), FeatureError> {
        if !value {
            return Err(FeatureError::NullArgument("isFullLength"));
        }
        self.is_full_length = true;
        Ok(())
    }

    /// `isModeled` setter (plain store; used only while tapped).
    pub fn set_is_modeled(&mut self, value: bool) -> Result<(), FeatureError> {
        self.is_modeled = value;
        Ok(())
    }

    /// `isDefaultDirection` setter (plain store; U-HO6 reverses the direction).
    pub fn set_is_default_direction(&mut self, value: bool) -> Result<(), FeatureError> {
        self.is_default_direction = value;
        Ok(())
    }

    /// `tipAngle` (get/set). The setter takes a ValueInput; a null input is code 3.
    /// **No range check** (§6.2).
    pub fn tip_angle(&self) -> &ValueInput {
        &self.tip_angle
    }

    pub fn set_tip_angle(&mut self, value: ValueInput) -> Result<(), FeatureError> {
        self.tip_angle = value;
        Ok(())
    }

    /// `setDistanceExtent(distance)` (§6.2): the depth. A real is in cm. Builds
    /// a `DistanceExtentDefinition` (§6.3) and stores the depth.
    pub fn set_distance_extent(&mut self, distance: ValueInput) -> Result<(), FeatureError> {
        self.extent = Some(
            ExtentDefinition::create_distance(Some(distance.clone()))
                .map_err(|_| FeatureError::InvalidArgument("distance extent"))?,
        );
        self.depth = Some(distance);
        Ok(())
    }

    /// `setAllExtent(direction)` (§6.2): only Positive (0) and Negative (1) are
    /// accepted; Symmetric (2) and every other value fail with code 3. The
    /// direction is kept as `isDefaultDirection` (Positive true, Negative false);
    /// the through-all extent clears any face target and seeds a 1.0 cm depth when
    /// none is stored.
    pub fn set_all_extent(&mut self, direction: ExtentDirection) -> Result<(), FeatureError> {
        match direction {
            ExtentDirection::Positive | ExtentDirection::Negative => {}
            _ => return Err(FeatureError::InvalidArgument("direction")),
        }
        self.extent = Some(ExtentDefinition::create_all(direction));
        self.is_default_direction = direction == ExtentDirection::Positive;
        self.depth.get_or_insert(ValueInput::Real(1.0));
        Ok(())
    }

    /// `setOneSideToExtent(toEntity, matchShape, directionHint)` (§6.2): the
    /// face-target path. A null entity is code 3. The definition keeps the entity
    /// itself, the optional direction hint and `matchShape`; the call clears the
    /// through-all extent, resets `isDefaultDirection` to true and seeds a 1.0 cm
    /// depth when none is stored.
    pub fn set_one_side_to_extent(
        &mut self,
        entity: Option<GeometryIdentity>,
        match_shape: bool,
        direction_hint: Option<crate::extent::Vector3D>,
    ) -> Result<(), FeatureError> {
        let entity = entity.ok_or(FeatureError::NullArgument("toEntity"))?;
        self.extent = Some(ExtentDefinition::create_one_side_to_identity(
            entity,
            match_shape,
            direction_hint,
        ));
        self.is_default_direction = true;
        self.depth.get_or_insert(ValueInput::Real(1.0));
        Ok(())
    }

    /// The stored depth (the distance, or the 1.0 cm seed).
    #[must_use]
    pub const fn depth(&self) -> Option<&ValueInput> {
        self.depth.as_ref()
    }

    /// The counterbore diameter and depth the factory stored.
    #[must_use]
    pub const fn counterbore(&self) -> Option<&(ValueInput, ValueInput)> {
        self.counterbore.as_ref()
    }

    /// The countersink diameter and angle the factory stored.
    #[must_use]
    pub const fn countersink(&self) -> Option<&(ValueInput, ValueInput)> {
        self.countersink.as_ref()
    }

    /// The stored extent definition.
    #[must_use]
    pub const fn extent(&self) -> Option<&ExtentDefinition> {
        self.extent.as_ref()
    }

    /// The stored position definition.
    #[must_use]
    pub const fn position(&self) -> Option<&HolePositionDefinition> {
        self.position.as_ref()
    }

    /// The stored clearance info.
    #[must_use]
    pub const fn clearance(&self) -> Option<&ClearanceHoleInfo> {
        self.clearance.as_ref()
    }

    /// The stored tapped record.
    #[must_use]
    pub const fn tapped(&self) -> Option<&TappedRecord> {
        self.tapped.as_ref()
    }

    /// The stored thread length/offset pair.
    #[must_use]
    pub const fn thread_length(&self) -> Option<&ValueInput> {
        self.thread_length.as_ref()
    }

    /// The stored thread offset.
    #[must_use]
    pub const fn thread_offset(&self) -> Option<&ValueInput> {
        self.thread_offset.as_ref()
    }

    /// `isDefaultDirection` getter.
    #[must_use]
    pub const fn is_default_direction(&self) -> bool {
        self.is_default_direction
    }

    /// `isModeled` getter.
    #[must_use]
    pub const fn is_modeled(&self) -> bool {
        self.is_modeled
    }

    /// `isFullLength` getter.
    #[must_use]
    pub const fn is_full_length(&self) -> bool {
        self.is_full_length
    }

    /// Rebuilds an input from a stored state (§1.6 edit path): the state's
    /// fields are copied back; the input is marked as editing the feature. The
    /// extent definition is **not** copied (the edit path re-reads it from the
    /// component's extent arena, the extrude `rebuild_input` pattern).
    #[must_use]
    pub fn from_state(state: &HoleState, design_parametric: bool, edit_of: FeatureId) -> Self {
        let mut input = Self::new(design_parametric);
        input.tap_type = state.tap_type;
        input.clearance = state.clearance.clone();
        input.tapped = state.tapped.clone();
        input.hole_type = state.hole_type;
        input.position = state.position.clone();
        input.is_default_direction = state.is_default_direction;
        input.is_modeled = state.is_modeled;
        input.is_full_length = state.is_full_length;
        input.thread_length = state.thread_length.clone();
        input.thread_offset = state.thread_offset.clone();
        input.edit_of = Some(edit_of);
        input
    }
}

// ---------------------------------------------------------------------------
// HoleFeature (§6.3) + HoleFeatures (§6.1)
// ---------------------------------------------------------------------------

/// `HoleFeature` (§6.3): the typed view of one hole feature.
#[derive(Clone, Copy, Debug)]
pub struct HoleFeature<'a> {
    comp: &'a crate::component::Component,
    id: FeatureId,
}

impl<'a> HoleFeature<'a> {
    pub(crate) const fn new(comp: &'a crate::component::Component, id: FeatureId) -> Self {
        Self { comp, id }
    }

    /// This feature's id.
    #[must_use]
    pub const fn id(&self) -> FeatureId {
        self.id
    }

    /// The base [`Feature`] record.
    #[must_use]
    pub fn feature(&self) -> Option<&'a Feature> {
        self.comp.feature(self.id)
    }

    /// The stored hole state, when the feature is a live hole.
    #[must_use]
    pub fn state(&self) -> Option<&'a HoleState> {
        self.comp.hole_state(self.id)
    }

    /// `holeType` (get/set): Simple, Counterbore or Countersink. **Null for
    /// non-parametric features** on the get side is the state's business; the
    /// setter is gated (§6.3) and a plain wire-value mapping (out-of-range code 3).
    /// The counterbore/countersink conversion setters (`setToCounterbore`/
    /// `setToCountersink`) follow the §6.3 conversion rules.
    pub fn hole_type(&self) -> Option<HoleTypes> {
        self.state().map(|s| s.hole_type)
    }

    pub fn set_hole_type(
        comp: &mut crate::component::Component,
        id: FeatureId,
        value: HoleTypes,
    ) -> Result<bool, FeatureError> {
        Self::check_editable(comp, id)?;
        if let Some(state) = comp.hole_state_mut(id) {
            state.hole_type = value;
        }
        Self::mark_recompute(comp, id);
        Ok(true)
    }

    /// `position` (get): the stored position definition, `None` for
    /// non-parametric features. Null on the get side.
    pub fn position(&self) -> Option<&'a HolePositionDefinition> {
        self.state().and_then(|s| s.position.as_ref())
    }

    /// `setPositionBySketchPoints(points)` (§6.2, U-HO3): on an existing feature
    /// the mixed-sketch check fails with **code 3** ("one sketch required");
    /// the same call on a fresh input fails with code 2.
    pub fn set_position_by_sketch_points(
        comp: &mut crate::component::Component,
        id: FeatureId,
        points: Vec<SketchPoint>,
    ) -> Result<bool, FeatureError> {
        Self::check_editable(comp, id)?;
        if points.len() > 1 && points[1..].iter().any(|p| p.sketch != points[0].sketch) {
            return Err(FeatureError::NullArgument("one sketch required"));
        }
        if let Some(state) = comp.hole_state_mut(id) {
            state.position = Some(HolePositionDefinition::SketchPoints { points });
        }
        Self::mark_recompute(comp, id);
        Ok(true)
    }

    /// `extentDefinition` (get): the bound extent definition, `None` until a
    /// depth setter runs (§6.3: null while the hole has none).
    pub fn extent_definition(&self) -> Option<&'a ExtentDefinition> {
        self.state()
            .and_then(|s| s.extent)
            .and_then(|id| self.comp.extent(id))
    }

    /// `isDefaultDirection` (get/set; U-HO6).
    pub fn is_default_direction(&self) -> Option<bool> {
        self.state().map(|s| s.is_default_direction)
    }

    pub fn set_is_default_direction(
        comp: &mut crate::component::Component,
        id: FeatureId,
        value: bool,
    ) -> Result<bool, FeatureError> {
        Self::check_editable(comp, id)?;
        if let Some(state) = comp.hole_state_mut(id) {
            state.is_default_direction = value;
        }
        Self::mark_recompute(comp, id);
        Ok(true)
    }

    /// `isModeled` (get/set).
    pub fn is_modeled(&self) -> Option<bool> {
        self.state().map(|s| s.is_modeled)
    }

    pub fn set_is_modeled(
        comp: &mut crate::component::Component,
        id: FeatureId,
        value: bool,
    ) -> Result<bool, FeatureError> {
        Self::check_editable(comp, id)?;
        if let Some(state) = comp.hole_state_mut(id) {
            state.is_modeled = value;
        }
        Self::mark_recompute(comp, id);
        Ok(true)
    }

    /// `isFullLength` (get/set; setter accepts only true — U-HO9).
    pub fn is_full_length(&self) -> Option<bool> {
        self.state().map(|s| s.is_full_length)
    }

    pub fn set_is_full_length(
        comp: &mut crate::component::Component,
        id: FeatureId,
        value: bool,
    ) -> Result<bool, FeatureError> {
        Self::check_editable(comp, id)?;
        if !value {
            return Err(FeatureError::NullArgument("isFullLength"));
        }
        if let Some(state) = comp.hole_state_mut(id) {
            state.is_full_length = true;
        }
        Self::mark_recompute(comp, id);
        Ok(true)
    }

    /// `threadLength`/`threadOffset` (get): the last stored values; `None` until
    /// `setLengthAndOffset` ran. They never check `isFullLength` (§6.2).
    pub fn thread_length(&self) -> Option<ValueInput> {
        self.state().and_then(|s| s.thread_length.clone())
    }

    pub fn thread_offset(&self) -> Option<ValueInput> {
        self.state().and_then(|s| s.thread_offset.clone())
    }

    /// `setLengthAndOffset` on an existing feature (§6.2): fails unless the
    /// feature is tapped (`setToTappedHole` ran); side effect `isFullLength`
    /// false. The getters above never check the flag.
    pub fn set_length_and_offset(
        comp: &mut crate::component::Component,
        id: FeatureId,
        length: ValueInput,
        offset: ValueInput,
    ) -> Result<bool, FeatureError> {
        Self::check_editable(comp, id)?;
        let Some(state) = comp.hole_state_mut(id) else {
            return Err(FeatureError::NullArgument("setLengthAndOffset"));
        };
        if state.tap_type != HoleTapType::Tapped && state.tap_type != HoleTapType::TaperTapped {
            return Err(FeatureError::NullArgument("setLengthAndOffset"));
        }
        state.is_full_length = false;
        state.thread_length = Some(length);
        state.thread_offset = Some(offset);
        Self::mark_recompute(comp, id);
        Ok(true)
    }

    /// `tipAngle` (get): the feature's TipAngle role parameter. `None` when the
    /// feature has no such parameter (a non-parametric hole or one whose roles
    /// were not allocated).
    pub fn tip_angle(&self) -> Option<&'a ModelParameter> {
        let feature = self.comp.feature(self.id)?;
        let pid = feature.parameters().iter().copied().find(|pid| {
            self.comp
                .param(*pid)
                .is_some_and(|p| p.role() == "TipAngle")
        })?;
        self.comp.param(pid)
    }

    /// The roll-back gate (§1.6): a direct feature or a feature that is not
    /// rolled back fails with code 3, model unchanged.
    fn check_editable(
        comp: &mut crate::component::Component,
        id: FeatureId,
    ) -> Result<(), FeatureError> {
        comp.rollback_state(id).check()?;
        Ok(())
    }

    /// Marks the feature's extents pending recompute (finding 3).
    fn mark_recompute(comp: &mut crate::component::Component, id: FeatureId) {
        if let Some(f) = comp.feature_mut(id) {
            f.recompute_pending = true;
        }
    }
}

/// `HoleFeatures` (§6.1): the typed collection of hole features. Creation is
/// through [`HoleFeatures::add`] (an associated function taking `&mut Component`,
/// the extrude pattern); enumeration is in creation order (U-GEN1) and follows
/// the shared collection pattern (§1.2).
#[derive(Clone, Copy, Debug)]
pub struct HoleFeatures<'a> {
    comp: &'a crate::component::Component,
}

impl<'a> HoleFeatures<'a> {
    /// The collection view of a component.
    #[must_use]
    pub const fn new(comp: &'a crate::component::Component) -> Self {
        Self { comp }
    }

    /// The hole features in creation order.
    fn live_ids(&self) -> Vec<FeatureId> {
        self.comp
            .iter_creation_order()
            .filter(|f| f.class() == FeatureClass::Hole)
            .map(Feature::id)
            .collect()
    }

    /// `item(i)`: index out of range → code 3, a dead slot → code 2 (§1.2).
    pub fn item(&self, index: usize) -> Result<HoleFeature<'a>, FeatureError> {
        let Some(&id) = self.live_ids().get(index) else {
            return Err(FeatureError::BadIndex);
        };
        Ok(HoleFeature::new(self.comp, id))
    }

    /// `count`: the live hole features.
    #[must_use]
    pub fn count(&self) -> usize {
        self.live_ids().len()
    }

    /// `itemByName(name)`: a null name is code 3; an unknown name is `None`
    /// without error (§1.2).
    pub fn item_by_name(&self, name: &str) -> Option<HoleFeature<'a>> {
        let id = self
            .live_ids()
            .into_iter()
            .find(|id| self.comp.feature(*id).is_some_and(|f| f.name() == name))?;
        Some(HoleFeature::new(self.comp, id))
    }

    /// Creates a simple-hole input (§6.1 `createSimpleInput`).
    pub fn create_simple_input(
        diameter: ValueInput,
        design_parametric: bool,
    ) -> Result<HoleFeatureInput, FeatureError> {
        HoleFeatureInput::create_simple_input(diameter, design_parametric)
    }

    /// Creates a counterbore-hole input (§6.1 `createCounterboreInput`): the hole
    /// diameter, the counterbore diameter and the counterbore depth.
    pub fn create_counterbore_input(
        diameter: Option<ValueInput>,
        counterbore_diameter: Option<ValueInput>,
        counterbore_depth: Option<ValueInput>,
        design_parametric: bool,
    ) -> Result<HoleFeatureInput, FeatureError> {
        HoleFeatureInput::create_counterbore_input(
            diameter,
            counterbore_diameter,
            counterbore_depth,
            design_parametric,
        )
    }

    /// Creates a countersink-hole input (§6.1 `createCountersinkInput`): the hole
    /// diameter, the countersink diameter and the countersink angle (a real angle is
    /// in radians, U-HO7).
    pub fn create_countersink_input(
        diameter: Option<ValueInput>,
        countersink_diameter: Option<ValueInput>,
        countersink_angle: Option<ValueInput>,
        design_parametric: bool,
    ) -> Result<HoleFeatureInput, FeatureError> {
        HoleFeatureInput::create_countersink_input(
            diameter,
            countersink_diameter,
            countersink_angle,
            design_parametric,
        )
    }

    /// `add(input)`: creates the hole (§6.1). The creation routine lives in
    /// [`crate::hole_add`]; this is the thin wrapper.
    pub fn add(
        comp: &mut crate::component::Component,
        input: &HoleFeatureInput,
    ) -> Result<FeatureId, FeatureError> {
        crate::hole_add::add_hole(comp, input)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::feature::FeatureClass;

    /// A parametric component with one hole feature carrying a state.
    fn hole_component() -> (Component, FeatureId) {
        let mut comp = Component::new();
        let hole = comp.add_feature(FeatureClass::Hole);
        comp.set_hole_state(hole, HoleState::new());
        (comp, hole)
    }

    /// The key every test installs first: ANSI Unified / Flat Head Machine Screw
    /// (82) / #4 / Normal (§6.8: normal fit 0.1285 in → 0.32639 cm).
    const KEY_STD: &str = "ANSI Unified Screw Threads";
    const KEY_TYPE: &str = "Flat Head Machine Screw (82)";
    const KEY_SIZE: &str = "#4";

    fn install_key(comp: &mut Component, hole: FeatureId, standard: &str, size: &str) {
        let state = comp.hole_state_mut(hole).expect("hole state");
        state.tap_type = HoleTapType::Clearance;
        state.clearance = Some(
            ClearanceHoleInfo::create(
                Some(standard),
                Some(KEY_TYPE),
                Some(size),
                ClearanceHoleFits::Normal,
            )
            .expect("valid key"),
        );
    }

    #[test]
    fn the_gate_runs_before_the_argument_checks() {
        // §6.7: the gate runs first — a parametric hole that is not rolled back
        // fails with code 3 even when the arguments are null.
        let (mut comp, hole) = hole_component();
        install_key(&mut comp, hole, KEY_STD, KEY_SIZE);
        // The marker is at the end: not rolled back.
        let err = redefine_hole_clearance_info(
            &mut comp,
            hole,
            None, // null standard: the gate must fail first
            None,
            None,
            ClearanceHoleFits::Normal,
        )
        .unwrap_err();
        assert_eq!(err, FeatureError::NotRolledBack);
        assert_eq!(
            err.code(),
            crate::error::FeatureErrorCode::BadApiCallError,
            "the gate failure is code 3"
        );
        // The model is unchanged: the stored key is still the installed one.
        let state = comp.hole_state(hole).expect("hole state");
        let info = state.clearance.as_ref().expect("stored key");
        assert_eq!(info.size(), KEY_SIZE);
    }

    #[test]
    fn a_suppressed_hole_asks_to_unsuppress() {
        let (mut comp, hole) = hole_component();
        install_key(&mut comp, hole, KEY_STD, KEY_SIZE);
        comp.roll_to(hole).expect("roll to the hole");
        comp.set_suppressed(hole, true).expect("suppress");
        let err = redefine_hole_clearance_info(
            &mut comp,
            hole,
            Some(KEY_STD),
            Some(KEY_TYPE),
            Some(KEY_SIZE),
            ClearanceHoleFits::Loose,
        )
        .unwrap_err();
        assert_eq!(err, FeatureError::Suppressed);
        assert!(err.message().contains("unsuppress"));
    }

    #[test]
    fn a_rolled_back_hole_edits_the_stored_key() {
        let (mut comp, hole) = hole_component();
        install_key(&mut comp, hole, KEY_STD, KEY_SIZE);
        comp.roll_to(hole).expect("roll to the hole");
        let ok = redefine_hole_clearance_info(
            &mut comp,
            hole,
            Some(KEY_STD),
            Some(KEY_TYPE),
            Some("#6"),
            ClearanceHoleFits::Loose,
        )
        .expect("rolled back: the edit proceeds");
        assert!(ok);
        // The stored key changed; the tap type stays Clearance.
        let state = comp.hole_state(hole).expect("hole state");
        assert_eq!(state.tap_type, HoleTapType::Clearance);
        let info = state.clearance.as_ref().expect("stored key");
        assert_eq!(info.size(), "#6");
        assert_eq!(info.fit(), ClearanceHoleFits::Loose);
        assert_eq!(info.owner(), Some(hole), "the info carries the hole");
        // The edit re-executed with its own undo label (§1.6).
        assert!(
            comp.undo_log()
                .iter()
                .any(|label| label.contains("clearance")),
            "the undo log records the edit: {:?}",
            comp.undo_log()
        );
        // The geometry is untouched: the hole's parameters keep their values.
        let params: Vec<_> = comp
            .feature(hole)
            .expect("hole feature")
            .parameters()
            .iter()
            .map(|pid| comp.param(*pid).expect("param").expression().to_owned())
            .collect();
        assert_eq!(params, vec!["0"; 3], "HoleDepth, HoleDiameter, TipAngle");
    }

    #[test]
    fn a_direct_hole_skips_the_gate() {
        // §1.6: the gate applies when the hole is parametric; a direct design
        // edits directly.
        let mut comp = Component::new_direct();
        let hole = comp.add_feature(FeatureClass::Hole);
        comp.set_hole_state(hole, HoleState::new());
        let ok = redefine_hole_clearance_info(
            &mut comp,
            hole,
            Some(KEY_STD),
            Some(KEY_TYPE),
            Some(KEY_SIZE),
            ClearanceHoleFits::Close,
        )
        .expect("a direct hole has no gate");
        assert!(ok);
        assert_eq!(
            comp.hole_state(hole).expect("state").tap_type,
            HoleTapType::Clearance
        );
    }

    #[test]
    fn the_validation_is_the_create_validation_in_the_same_order() {
        let (mut comp, hole) = hole_component();
        install_key(&mut comp, hole, KEY_STD, KEY_SIZE);
        comp.roll_to(hole).expect("roll to the hole");

        // Null standard first.
        let err = redefine_hole_clearance_info(
            &mut comp,
            hole,
            None,
            Some(KEY_TYPE),
            Some(KEY_SIZE),
            ClearanceHoleFits::Normal,
        )
        .unwrap_err();
        assert_eq!(err, FeatureError::NullArgument("standard"));
        // Then the fastener type (a valid standard does not excuse a null type).
        let err = redefine_hole_clearance_info(
            &mut comp,
            hole,
            Some(KEY_STD),
            None,
            Some(KEY_SIZE),
            ClearanceHoleFits::Normal,
        )
        .unwrap_err();
        assert_eq!(err, FeatureError::NullArgument("fastenerType"));
        // Then the size.
        let err = redefine_hole_clearance_info(
            &mut comp,
            hole,
            Some(KEY_STD),
            Some(KEY_TYPE),
            None,
            ClearanceHoleFits::Normal,
        )
        .unwrap_err();
        assert_eq!(err, FeatureError::NullArgument("size"));
        // Then the lookup: an unknown combination fails with code 3 (the
        // numbers are discarded, so a failed lookup fails the redefine).
        let err = redefine_hole_clearance_info(
            &mut comp,
            hole,
            Some("No Such Standard"),
            Some(KEY_TYPE),
            Some(KEY_SIZE),
            ClearanceHoleFits::Normal,
        )
        .unwrap_err();
        assert_eq!(err.code(), crate::error::FeatureErrorCode::BadApiCallError);
        assert!(err.message().contains("not found"), "{}", err.message());
        // An empty string passes the null check (and fails the lookup) — §6.6.
        let err = redefine_hole_clearance_info(
            &mut comp,
            hole,
            Some(""),
            Some(KEY_TYPE),
            Some(KEY_SIZE),
            ClearanceHoleFits::Normal,
        )
        .unwrap_err();
        assert_eq!(err.code(), crate::error::FeatureErrorCode::BadApiCallError);
    }

    #[test]
    fn a_feature_without_a_hole_state_is_an_internal_failure() {
        // The rebuild has nothing to rebuild from: code 2, not a silent success.
        let mut comp = Component::new_direct();
        let extrude = comp.add_feature(FeatureClass::Extrude);
        let err = redefine_hole_clearance_info(
            &mut comp,
            extrude,
            Some(KEY_STD),
            Some(KEY_TYPE),
            Some(KEY_SIZE),
            ClearanceHoleFits::Normal,
        )
        .unwrap_err();
        assert_eq!(
            err.code(),
            crate::error::FeatureErrorCode::InternalValidationError
        );
    }

    // -----------------------------------------------------------------------
    // The settled creation behaviors (§6.1–§6.3, U-HO1..U-HO4)
    // -----------------------------------------------------------------------

    /// A simple-hole input with a single sketch point at `x` (z = 2) and no extent.
    /// A component holding a 4 × 4 × 2 box under the sketch plane z = 2 (sketch 0,
    /// normal +Z): a through-all hole drilled into it finds the box.
    fn box_component() -> Component {
        let mut comp = Component::new();
        let obb = cw_brep::OrientedBoundingBox3D::create(
            Point3::new(0.0, 0.0, 1.0),
            cw_math::Vector3::new(1.0, 0.0, 0.0),
            cw_math::Vector3::new(0.0, 1.0, 0.0),
            4.0,
            4.0,
            2.0,
        )
        .unwrap();
        let body = cw_brep::TemporaryBRepManager::get()
            .create_box(&obb)
            .unwrap();
        comp.register_body_geometry(cw_topology::BodyId::new(1), body);
        comp.register_sketch_normal(SketchRef::new(0), cw_math::Vector3::new(0.0, 0.0, 1.0));
        comp
    }

    /// ISO M6x1 internal 6H thread information.
    fn iso_m6() -> crate::thread::ThreadInfo {
        crate::thread::ThreadInfo::create(false, true, "ISO Metric profile", "M6x1", "6H", true)
            .unwrap()
    }

    fn sketch_point_input(x: f64) -> HoleFeatureInput {
        let mut input = HoleFeatureInput::create_simple_input(ValueInput::Real(1.0), true).unwrap();
        input
            .set_position(HolePositionDefinition::SketchPoint {
                sketch_point: SketchPoint::new(Point3::new(x, 0.0, 2.0), SketchRef::new(0)),
            })
            .unwrap();
        input
    }

    /// The parameter expressions of a feature, in role order.
    fn param_texts(comp: &Component, id: FeatureId) -> Vec<String> {
        comp.feature(id)
            .expect("feature")
            .parameters()
            .iter()
            .map(|pid| comp.param(*pid).expect("param").expression().to_owned())
            .collect()
    }

    #[test]
    fn a_fresh_input_requires_a_position() {
        // §6.1: "Adding a fresh simple input with no positioning call failed
        // with code 2 in D."
        let mut comp = Component::new();
        let input = HoleFeatureInput::create_simple_input(ValueInput::Real(1.0), true).unwrap();
        let err = HoleFeatures::add(&mut comp, &input).unwrap_err();
        assert_eq!(
            err.code(),
            crate::error::FeatureErrorCode::InternalValidationError,
            "a position-less creation is code 2"
        );
        // The failed call is recorded into the last-error sink (§24).
        assert!(
            crate::error::get_last_error().code()
                == crate::error::FeatureErrorCode::InternalValidationError
        );
    }

    #[test]
    fn a_multi_point_hole_with_a_negative_all_extent_fails_with_code_2() {
        // U-HO2 C: three points on the box top with a negative all-extent drill
        // out of the material: the search finds no body, code 2 at creation.
        let mut comp = box_component();
        let mut input = sketch_point_input(-1.0);
        input
            .set_position(HolePositionDefinition::SketchPoints {
                points: vec![
                    SketchPoint::new(Point3::new(-1.0, 0.0, 2.0), SketchRef::new(0)),
                    SketchPoint::new(Point3::new(0.0, 0.0, 2.0), SketchRef::new(0)),
                    SketchPoint::new(Point3::new(1.0, 0.0, 2.0), SketchRef::new(0)),
                ],
            })
            .unwrap();
        input.set_all_extent(ExtentDirection::Negative).unwrap();
        let err = HoleFeatures::add(&mut comp, &input).unwrap_err();
        assert_eq!(
            err.code(),
            crate::error::FeatureErrorCode::InternalValidationError
        );
    }

    #[test]
    fn a_single_point_through_hole_is_healthy() {
        // U-HO2 D: a single point with a positive through extent reads back a
        // healthy AllExtentDefinition (§6.3), and the HoleDepth parameter carries
        // the 1.0 cm placeholder (§6.2).
        let mut comp = box_component();
        let mut input = sketch_point_input(-1.0);
        input.set_all_extent(ExtentDirection::Positive).unwrap();
        let id = HoleFeatures::add(&mut comp, &input).unwrap();
        let view = HoleFeatures::new(&comp).item(0).unwrap();
        let def = view.extent_definition().expect("extent definition");
        assert!(
            matches!(
                def.kind(),
                crate::extent::ExtentKindData::All {
                    direction: ExtentDirection::Positive
                }
            ),
            "a point-positioned through hole carries an AllExtentDefinition"
        );
        let params = param_texts(&comp, id);
        assert_eq!(params.len(), 2, "a through-all hole has no HoleDepth");
        assert_eq!(params[0], "1.00 cm", "HoleDiameter");
        assert_eq!(params[1], "118.0 deg", "the 118° tip-angle default (§6.2)");
    }

    #[test]
    fn the_input_mixed_sketch_check_is_code_2() {
        // U-HO3: the same call that fails with code 3 on a feature fails with
        // code 2 on the input.
        let mut input = HoleFeatureInput::create_simple_input(ValueInput::Real(1.0), true).unwrap();
        let err = input
            .set_position(HolePositionDefinition::SketchPoints {
                points: vec![
                    SketchPoint::new(Point3::new(0.0, 0.0, 0.0), SketchRef::new(0)),
                    SketchPoint::new(Point3::new(1.0, 0.0, 0.0), SketchRef::new(1)),
                ],
            })
            .unwrap_err();
        assert_eq!(
            err.code(),
            crate::error::FeatureErrorCode::InternalValidationError
        );
    }

    #[test]
    fn the_feature_position_setter_mixed_sketch_is_code_3() {
        // U-HO3: on a rolled-back feature the mixed-sketch check fails with code
        // 3 ("one sketch required").
        let mut comp = box_component();
        let mut input = sketch_point_input(0.0);
        input.set_all_extent(ExtentDirection::Positive).unwrap();
        let id = HoleFeatures::add(&mut comp, &input).unwrap();
        comp.roll_to(id).unwrap();
        let pts = vec![
            SketchPoint::new(Point3::new(0.0, 0.0, 0.0), SketchRef::new(0)),
            SketchPoint::new(Point3::new(1.0, 0.0, 0.0), SketchRef::new(1)),
        ];
        // The associated-function setter form (the ExtrudeFeature::set_is_thin_extrude
        // pattern): the component and the id go in directly.
        let err = HoleFeature::set_position_by_sketch_points(&mut comp, id, pts).unwrap_err();
        assert_eq!(err.code(), crate::error::FeatureErrorCode::BadApiCallError);
        assert!(err.message().contains("one sketch required"));
    }

    #[test]
    fn the_clearance_key_does_not_resize_the_hole() {
        // U-HO4: `createSimpleInput(1 cm)` + any valid clearance key stays 1 cm —
        // the API path records the key and the tap type only, never a table lookup.
        let mut comp = box_component();
        let mut input = sketch_point_input(0.0);
        input.set_all_extent(ExtentDirection::Positive).unwrap();
        let info = ClearanceHoleInfo::create(
            Some(KEY_STD),
            Some(KEY_TYPE),
            Some(KEY_SIZE),
            ClearanceHoleFits::Normal,
        )
        .expect("valid key");
        input.set_to_clearance_hole(&info).unwrap();
        let id = HoleFeatures::add(&mut comp, &input).unwrap();
        let params = param_texts(&comp, id);
        assert_eq!(
            params[0], "1.00 cm",
            "the diameter stays the create*Input value"
        );
        // The tap type and the key are recorded (§6.7).
        let state = comp.hole_state(id).expect("hole state");
        assert_eq!(state.tap_type, HoleTapType::Clearance);
        assert!(state.clearance.is_some());
    }

    #[test]
    fn the_all_extent_setter_refuses_other_directions() {
        // §6.2: setAllExtent accepts only Positive (0) and Negative (1); Symmetric
        // (2) and everything else is code 3.
        let mut input = sketch_point_input(0.0);
        input.set_all_extent(ExtentDirection::Positive).unwrap();
        input.set_all_extent(ExtentDirection::Negative).unwrap();
        let err = input
            .set_all_extent(ExtentDirection::Symmetric)
            .unwrap_err();
        assert_eq!(err.code(), crate::error::FeatureErrorCode::BadApiCallError);
        // The refused call leaves the previous extent in place.
        assert!(matches!(
            input.extent().map(|def| def.kind()),
            Some(crate::extent::ExtentKindData::All {
                direction: ExtentDirection::Negative
            })
        ));
    }

    #[test]
    fn the_length_and_offset_requires_a_tapped_hole() {
        // §6.2: setLengthAndOffset fails unless setToTappedHole ran; the side
        // effect is isFullLength false; an offset of 0 is valid.
        let mut input = HoleFeatureInput::create_simple_input(ValueInput::Real(1.0), true).unwrap();
        let err = input
            .set_length_and_offset(ValueInput::Real(2.0), ValueInput::Real(0.0))
            .unwrap_err();
        assert_eq!(err.code(), crate::error::FeatureErrorCode::BadApiCallError);
        input.set_to_tapped_hole(Some(&iso_m6())).unwrap();
        input
            .set_length_and_offset(ValueInput::Real(2.0), ValueInput::Real(0.0))
            .unwrap();
        assert!(!input.is_full_length(), "the side effect");
        assert_eq!(input.thread_length(), Some(&ValueInput::Real(2.0)));
        assert_eq!(input.thread_offset(), Some(&ValueInput::Real(0.0)));

        // The same gate on the feature side: a simple hole refuses it.
        let mut comp = box_component();
        let mut input = sketch_point_input(0.0);
        input.set_all_extent(ExtentDirection::Positive).unwrap();
        let id = HoleFeatures::add(&mut comp, &input).unwrap();
        comp.roll_to(id).unwrap();
        let err = HoleFeature::set_length_and_offset(
            &mut comp,
            id,
            ValueInput::Real(2.0),
            ValueInput::Real(0.0),
        )
        .unwrap_err();
        assert_eq!(err.code(), crate::error::FeatureErrorCode::BadApiCallError);
    }

    #[test]
    fn a_tapped_hole_owns_its_hidden_thread() {
        // §6.2: the tapped hole creates its hidden thread automatically; the
        // thread has no timeline node (§14.3) and the compute seam reads its
        // minor diameter through it. "M6x1" internal 6H: minor 5.035 mm →
        // 0.5035 cm.
        let mut comp = box_component();
        let mut input = sketch_point_input(0.0);
        input.set_all_extent(ExtentDirection::Positive).unwrap();
        input.set_to_tapped_hole(Some(&iso_m6())).unwrap();
        let id = HoleFeatures::add(&mut comp, &input).unwrap();

        let thread = crate::thread::tapped_thread(&comp, id).expect("the hidden thread");
        assert!(!thread.thread_info().is_tapered());
        assert!((thread.thread_info().minor_diameter() - 0.5035).abs() < 1e-9);
        // No timeline node for the hole-owned thread.
        assert!(
            comp.feature(thread.id())
                .unwrap()
                .timeline_object()
                .is_none()
        );
    }

    #[test]
    fn u_ho9_straight_tap_cut_volume() {
        // U-HO9: ISO M6x1 6H unmodeled straight tap, depth 1.5 cm, no
        // setLengthAndOffset. The cut runs at the thread's minor radius
        // (5.035 mm → 0.5035 cm, /2) plus the 118° drill-tip cone. The
        // fixture's 0.3087015535595463 cm³ matches within 1 ulp — the fixture
        // rounds the minor diameter, the table stores 5.035 mm. The box volume
        // (31.69129844644 cm³) is not modelled: the crate has no body volumes.
        // The builder's fallback stores length 1.0 cm and offset 0.0 on the
        // hidden thread (§6.2: no stored pair → 1.0/0.0), full length false.
        let mut comp = Component::new();
        let mut input = sketch_point_input(0.0);
        input.set_distance_extent(ValueInput::Real(1.5)).unwrap();
        input.set_to_tapped_hole(Some(&iso_m6())).unwrap();
        let id = HoleFeatures::add(&mut comp, &input).unwrap();

        let computed = comp.compute_hole(id).unwrap();
        assert!((computed.volume - 0.3087015535595463).abs() < 1e-12);

        let thread = crate::thread::tapped_thread(&comp, id).expect("the hidden thread");
        let state = thread.state().expect("hidden thread state");
        assert!(!state.is_full_length);
        assert_eq!(state.thread_length, Some(ValueInput::Real(1.0)));
        assert_eq!(state.thread_offset, Some(ValueInput::Real(0.0)));
        // The fixture's role order: ThreadOffset then ThreadDepth.
        let roles: Vec<&str> = comp
            .feature(thread.id())
            .unwrap()
            .parameters()
            .iter()
            .map(|pid| comp.param(*pid).unwrap().role())
            .collect();
        assert_eq!(roles, ["ThreadOffset", "ThreadDepth"]);
    }

    #[test]
    fn the_full_length_setter_accepts_only_true() {
        // §6.2: only true can be set (false is code 3); setting true does not
        // clear the stored length/offset, and the getters never check the flag.
        let mut input = HoleFeatureInput::create_simple_input(ValueInput::Real(1.0), true).unwrap();
        let err = input.set_is_full_length(false).unwrap_err();
        assert_eq!(err.code(), crate::error::FeatureErrorCode::BadApiCallError);
        input.set_to_tapped_hole(Some(&iso_m6())).unwrap();
        input
            .set_length_and_offset(ValueInput::Real(2.0), ValueInput::Real(1.0))
            .unwrap();
        input.set_is_full_length(true).unwrap();
        assert!(input.is_full_length());
        assert_eq!(input.thread_length(), Some(&ValueInput::Real(2.0)));
        assert_eq!(input.thread_offset(), Some(&ValueInput::Real(1.0)));
    }

    #[test]
    fn the_multi_point_position_reports_the_first_world_point() {
        // U-HO1: points x=−1, 0, 1 → the feature position is the first world
        // point (−1, 0, 2).
        let mut comp = box_component();
        let mut input = HoleFeatureInput::create_simple_input(ValueInput::Real(1.0), true).unwrap();
        input
            .set_position(HolePositionDefinition::SketchPoints {
                points: vec![
                    SketchPoint::new(Point3::new(-1.0, 0.0, 2.0), SketchRef::new(0)),
                    SketchPoint::new(Point3::new(0.0, 0.0, 2.0), SketchRef::new(0)),
                    SketchPoint::new(Point3::new(1.0, 0.0, 2.0), SketchRef::new(0)),
                ],
            })
            .unwrap();
        input.set_all_extent(ExtentDirection::Positive).unwrap();
        let id = HoleFeatures::add(&mut comp, &input).unwrap();
        let view = HoleFeature::new(&comp, id);
        let pos = view.position().expect("position");
        assert_eq!(pos.first_world_point(), Some(Point3::new(-1.0, 0.0, 2.0)));
    }

    #[test]
    fn the_diameter_setter_refuses_non_positive_values() {
        // §6.1: the factory's argument check — a non-positive real is code 3.
        let mut input = HoleFeatureInput::new(true);
        let err = input.set_diameter(ValueInput::Real(0.0)).unwrap_err();
        assert_eq!(err.code(), crate::error::FeatureErrorCode::BadApiCallError);
        let err = input.set_diameter(ValueInput::Real(-1.0)).unwrap_err();
        assert_eq!(err.code(), crate::error::FeatureErrorCode::BadApiCallError);
        input.set_diameter(ValueInput::Real(0.5)).unwrap();
        assert_eq!(input.diameter(), Some(&ValueInput::Real(0.5)));
    }

    #[test]
    fn the_tip_angle_defaults_to_118_degrees_and_has_no_range_check() {
        // §6.2: the default is the real 2.0594885173533086 rad (= 118°) and the
        // setter has no range check.
        let input = HoleFeatureInput::new(true);
        assert_eq!(input.tip_angle(), &ValueInput::Real(HOLE_DEFAULT_TIP_ANGLE));
        let mut input = input;
        input.set_tip_angle(ValueInput::Real(0.0)).unwrap();
        assert_eq!(input.tip_angle(), &ValueInput::Real(0.0));
    }
}
