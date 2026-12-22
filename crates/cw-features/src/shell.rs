//! `shell.rs`: the shell family (M-Z §9.4).
//!
//! `ShellFeatures` / `ShellFeature` / `ShellFeatureInput` and the
//! `ShellTypes` enum (SharpOffset=0, the legacy type; RoundedOffset=1). The
//! settled contracts:
//!
//! - `createInput(inputEntities, isTangentChain = true)` stores the entities
//!   and the chain flag only: both thicknesses are unset, and reading an
//!   unset thickness on the input raises code 2. `shellType` defaults to
//!   SharpOffset.
//! - `add`: neither thickness set → code 3 before any request runs. When
//!   only one side is set, the other side runs as a plain 0.0 with no
//!   parameter; when both are set, both become parameters. Two thicknesses
//!   that evaluate to 0 are not refused here; the request fails on them
//!   (§22.1: closed shell (0, 0) fails with code 3).
//! - Input sorting (create, edit, target-base-feature): the selected faces
//!   are grouped by owning body; a body whose every face is selected moves to
//!   the whole-body list and its faces leave the face list; directly
//!   selected bodies stay in the entity list. A face together with its own
//!   body is refused (code 3 at `add`, false from the feature's
//!   `setInputEntities`).
//! - Feature: `setInputEntities(entities, isTangentChain)` and `shellType`
//!   need the roll-back; `setThicknesses(inside, outside)` refuses two nulls
//!   with code 3 before anything changes, then the roll-back gate; one null
//!   removes that side. `insideThickness` / `outsideThickness` are null for
//!   a direct feature, for a side without a parameter, and for a side whose
//!   value is zero.
//! - Fixtures (§22.1 items 10/14/45/48/50): the 4 × 4 × 2 box shelled inward
//!   by 0.2 using the body or all six faces → one 12-face body of volume
//!   11.264; removing the first five faces in body order (all but the
//!   bottom) → one six-face slab z = [0, 0.2] of volume 3.2; outward 0.2 →
//!   14.464.
//!
//! The compute ([`compute_shell`]) settles convex planar bodies: the outer
//! skin is the body with every kept face pushed out by the outside
//! thickness, the cavity the body with every kept face pulled in by the
//! inside thickness, and every removed face stays where it is on both, so
//! the cavity opens through it. A closed shell keeps the cavity as a void
//! shell; an open one joins skin and cavity through the rims left on the
//! removed faces. Rounded offsets equal sharp ones inward on a convex body;
//! a rounded outward offset, and non-convex or curved bodies, are not
//! settled here (`UNCERTAIN.md`).

use std::collections::{BTreeMap, BTreeSet};

use cw_math::Point3;
use cw_topology::{BodyId, FaceId, Topology};

use crate::assembly::OccurrenceId;
use crate::circular_pattern::essentially_zero;
use crate::component::Component;
use crate::error::{FeatureError, record_feature_error};
use crate::extent::ValueInput;
use crate::extrude::value_text;
use crate::feature::{Feature, FeatureClass, FeatureId};
use crate::parameter::{ModelParameter, ParamId};
use crate::polyhedral::{
    ConvexFace, HalfSpace, POINT_TOL, PlanarFace, ShellSpec, build_topology, convex_difference,
    convex_polyhedron, convex_volume, newell, outward_faces,
};
use crate::sketch_driven::SketchDrivenState;

/// The inside-thickness role (the request's internal label).
const INNER_ROLE: &str = "innerThickness";
/// The outside-thickness role.
const OUTER_ROLE: &str = "outerThickness";

// ---------------------------------------------------------------------------
// The enum and the entities
// ---------------------------------------------------------------------------

/// `ShellTypes` (M-Z §2).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub enum ShellTypes {
    /// The sharp offset (the header calls it legacy); the input default.
    #[default]
    SharpOffsetShellType = 0,
    /// The rounded (distance-field) offset.
    RoundedOffsetShellType = 1,
}

impl ShellTypes {
    /// The numeric value the API reports.
    #[must_use]
    pub const fn api_value(self) -> i32 {
        self as i32
    }

    /// Builds the enum from the raw API integer; out of range gives `None`.
    #[must_use]
    pub const fn from_api_value(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::SharpOffsetShellType),
            1 => Some(Self::RoundedOffsetShellType),
            _ => None,
        }
    }
}

/// One shell input entity: a face to remove or a body to hollow.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum ShellInputEntity {
    /// A face of a registered body.
    Face {
        /// The owning body.
        body: BodyId,
        /// The face.
        face: FaceId,
    },
    /// A whole body.
    Body(BodyId),
}

/// The input sorted the way the request receives it.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct SortedShellInput {
    /// The faces of partly selected bodies, per body, in selection order.
    pub faces: BTreeMap<BodyId, Vec<FaceId>>,
    /// The bodies whose every face was selected (promoted).
    pub promoted_bodies: Vec<BodyId>,
    /// The bodies selected directly.
    pub direct_bodies: Vec<BodyId>,
}

/// Whether the entities include a face together with its own body.
#[must_use]
pub fn face_with_owner(entities: &[ShellInputEntity]) -> bool {
    let bodies: BTreeSet<BodyId> = entities
        .iter()
        .filter_map(|e| match e {
            ShellInputEntity::Body(b) => Some(*b),
            ShellInputEntity::Face { .. } => None,
        })
        .collect();
    entities
        .iter()
        .any(|e| matches!(e, ShellInputEntity::Face { body, .. } if bodies.contains(body)))
}

/// Sorts the input (the full-body-face check): selected faces grouped by
/// owning body; a body whose distinct selected faces number its face count
/// is promoted to the whole-body list and its faces leave the face list.
#[must_use]
pub fn sort_shell_input(comp: &Component, entities: &[ShellInputEntity]) -> SortedShellInput {
    let mut sorted = SortedShellInput::default();
    for e in entities {
        match *e {
            ShellInputEntity::Face { body, face } => {
                let list = sorted.faces.entry(body).or_default();
                if !list.contains(&face) {
                    list.push(face);
                }
            }
            ShellInputEntity::Body(body) => {
                if !sorted.direct_bodies.contains(&body) {
                    sorted.direct_bodies.push(body);
                }
            }
        }
    }
    let promoted: Vec<BodyId> = sorted
        .faces
        .iter()
        .filter(|(body, faces)| {
            comp.body_geometry(**body)
                .is_some_and(|g| g.faces().len() == faces.len())
        })
        .map(|(body, _)| *body)
        .collect();
    for body in promoted {
        sorted.faces.remove(&body);
        sorted.promoted_bodies.push(body);
    }
    sorted
}

// ---------------------------------------------------------------------------
// The input (M-Z §9.4)
// ---------------------------------------------------------------------------

/// The `ShellFeatureInput` request object.
#[derive(Clone, Debug)]
pub struct ShellFeatureInput {
    input_entities: Vec<ShellInputEntity>,
    is_tangent_chain: bool,
    inside_thickness: Option<ValueInput>,
    outside_thickness: Option<ValueInput>,
    shell_type: ShellTypes,
    creation_occurrence: Option<OccurrenceId>,
    target_base_feature: Option<FeatureId>,
}

impl ShellFeatureInput {
    /// `inputEntities` (get).
    #[must_use]
    pub fn input_entities(&self) -> &[ShellInputEntity] {
        &self.input_entities
    }

    /// `inputEntities` (set): null → code 3.
    ///
    /// # Errors
    /// Code 3 for a null collection.
    pub fn set_input_entities(
        &mut self,
        entities: Option<Vec<ShellInputEntity>>,
    ) -> Result<(), FeatureError> {
        self.input_entities = entities.ok_or(FeatureError::NullArgument("inputEntities"))?;
        Ok(())
    }

    /// `isTangentChain` (get): true by default.
    #[must_use]
    pub const fn is_tangent_chain(&self) -> bool {
        self.is_tangent_chain
    }

    /// `isTangentChain` (set).
    pub const fn set_is_tangent_chain(&mut self, chain: bool) {
        self.is_tangent_chain = chain;
    }

    /// `insideThickness` (get): code 2 while unset.
    ///
    /// # Errors
    /// Code 2 when the thickness was never set.
    pub fn inside_thickness(&self) -> Result<&ValueInput, FeatureError> {
        self.inside_thickness
            .as_ref()
            .ok_or(FeatureError::InternalValidation("insideThickness is unset"))
    }

    /// `insideThickness` (set): null → code 3.
    ///
    /// # Errors
    /// Code 3 for a null thickness.
    pub fn set_inside_thickness(&mut self, value: Option<ValueInput>) -> Result<(), FeatureError> {
        self.inside_thickness = Some(value.ok_or(FeatureError::NullArgument("insideThickness"))?);
        Ok(())
    }

    /// `outsideThickness` (get): code 2 while unset.
    ///
    /// # Errors
    /// Code 2 when the thickness was never set.
    pub fn outside_thickness(&self) -> Result<&ValueInput, FeatureError> {
        self.outside_thickness
            .as_ref()
            .ok_or(FeatureError::InternalValidation(
                "outsideThickness is unset",
            ))
    }

    /// `outsideThickness` (set): null → code 3.
    ///
    /// # Errors
    /// Code 3 for a null thickness.
    pub fn set_outside_thickness(&mut self, value: Option<ValueInput>) -> Result<(), FeatureError> {
        self.outside_thickness = Some(value.ok_or(FeatureError::NullArgument("outsideThickness"))?);
        Ok(())
    }

    /// `shellType` (get): SharpOffset by default.
    #[must_use]
    pub const fn shell_type(&self) -> ShellTypes {
        self.shell_type
    }

    /// `shellType` (set) from the raw integer: out of range → code 3.
    ///
    /// # Errors
    /// Code 3 for a value out of range.
    pub fn set_shell_type(&mut self, value: i32) -> Result<(), FeatureError> {
        self.shell_type =
            ShellTypes::from_api_value(value).ok_or(FeatureError::EnumOutOfRange("shellType"))?;
        Ok(())
    }

    /// `creationOccurrence` (get).
    #[must_use]
    pub const fn creation_occurrence(&self) -> Option<OccurrenceId> {
        self.creation_occurrence
    }

    /// `creationOccurrence` (set).
    pub const fn set_creation_occurrence(&mut self, occurrence: Option<OccurrenceId>) {
        self.creation_occurrence = occurrence;
    }

    /// `targetBaseFeature` (get).
    #[must_use]
    pub const fn target_base_feature(&self) -> Option<FeatureId> {
        self.target_base_feature
    }

    /// `targetBaseFeature` (set).
    pub const fn set_target_base_feature(&mut self, feature: Option<FeatureId>) {
        self.target_base_feature = feature;
    }
}

// ---------------------------------------------------------------------------
// The stored state
// ---------------------------------------------------------------------------

/// The stored state of a parametric shell.
#[derive(Clone, Debug)]
pub struct ShellState {
    input_entities: Vec<ShellInputEntity>,
    is_tangent_chain: bool,
    shell_type: ShellTypes,
    inside: Option<ParamId>,
    outside: Option<ParamId>,
}

impl ShellState {
    /// The input entities as given.
    #[must_use]
    pub fn input_entities(&self) -> &[ShellInputEntity] {
        &self.input_entities
    }

    /// The tangent-chain flag.
    #[must_use]
    pub const fn is_tangent_chain(&self) -> bool {
        self.is_tangent_chain
    }

    /// The shell type (`UseDistanceFieldShell` is set for the rounded type).
    #[must_use]
    pub const fn shell_type(&self) -> ShellTypes {
        self.shell_type
    }

    /// The inside-thickness parameter, when that side has one.
    #[must_use]
    pub const fn inside_param(&self) -> Option<ParamId> {
        self.inside
    }

    /// The outside-thickness parameter, when that side has one.
    #[must_use]
    pub const fn outside_param(&self) -> Option<ParamId> {
        self.outside
    }
}

impl Component {
    /// The stored state of a live parametric shell feature.
    #[must_use]
    pub fn shell_state(&self, id: FeatureId) -> Option<&ShellState> {
        match self.sketch_driven_state(id)? {
            SketchDrivenState::Shell(state) => Some(state),
            _ => None,
        }
    }

    fn shell_state_mut(&mut self, id: FeatureId) -> Option<&mut ShellState> {
        match self.sketch_driven_state_mut(id)? {
            SketchDrivenState::Shell(state) => Some(state),
            _ => None,
        }
    }
}

// ---------------------------------------------------------------------------
// The compute
// ---------------------------------------------------------------------------

/// One shelled body.
#[derive(Clone, Debug)]
pub struct ShelledBody {
    /// The input body.
    pub body: BodyId,
    /// The built result.
    pub topology: Topology,
    /// Its face count.
    pub faces: usize,
    /// Its volume (cm³).
    pub volume: f64,
}

/// The computed shell: one result per input body, the partly selected bodies
/// first (in body order), then the promoted bodies, then the directly
/// selected ones.
#[derive(Clone, Debug)]
pub struct ShellComputed {
    /// The shelled bodies.
    pub bodies: Vec<ShelledBody>,
}

/// The planes of a convex planar body, one per face in body face order, with
/// the faces they come from. `None` when a face is not planar with straight
/// edges, two faces share a plane, or the body is not convex.
fn convex_planes(comp: &Component, body: BodyId) -> Option<(Vec<FaceId>, Vec<HalfSpace>)> {
    let geometry = comp.body_geometry(body)?;
    let topo = geometry.topology();
    let faces = outward_faces(topo, geometry.body_id()).ok()?;
    let mut ids = Vec::with_capacity(faces.len());
    let mut planes: Vec<HalfSpace> = Vec::with_capacity(faces.len());
    for (face, loops) in &faces {
        let outer = loops.first()?;
        let normal = newell(outer).try_normalized()?;
        let offset = normal.dot(outer[0].as_vector());
        if planes
            .iter()
            .any(|h| h.normal.dot(normal) > 1.0 - 1e-12 && (h.offset - offset).abs() <= POINT_TOL)
        {
            return None;
        }
        ids.push(*face);
        planes.push(HalfSpace { normal, offset });
    }
    // Convex: every vertex inside every plane, and the plane intersection is
    // the body itself.
    for (_, loops) in &faces {
        for p in loops.iter().flatten() {
            if planes.iter().any(|h| h.excess(*p) > POINT_TOL) {
                return None;
            }
        }
    }
    let hull = convex_polyhedron(&planes)?;
    let volume = crate::polyhedral::signed_volume(topo).ok()?.abs();
    if (convex_volume(&hull) - volume).abs() > 1e-9 * volume.max(1.0) {
        return None;
    }
    Some((ids, planes))
}

/// Shells one convex planar body: `removed` holds the indices of the
/// removed faces' planes.
fn shell_convex(
    planes: &[HalfSpace],
    removed: &BTreeSet<usize>,
    inside: f64,
    outside: f64,
) -> Result<(Topology, usize, f64), FeatureError> {
    let shift = |by: f64| -> Vec<HalfSpace> {
        planes
            .iter()
            .enumerate()
            .map(|(i, h)| HalfSpace {
                normal: h.normal,
                offset: if removed.contains(&i) {
                    h.offset
                } else {
                    h.offset + by
                },
            })
            .collect()
    };
    let outer_planes = shift(outside);
    let inner_planes = shift(-inside);
    let failed = |what: &'static str| FeatureError::RequestFailed(what);
    let outer = convex_polyhedron(&outer_planes).ok_or(failed("the shell skin is empty"))?;
    let inner =
        convex_polyhedron(&inner_planes).ok_or(failed("the shell thickness consumes the body"))?;
    let volume = convex_volume(&outer) - convex_volume(&inner);
    if volume <= POINT_TOL {
        return Err(failed("the shell has no thickness"));
    }
    let on_plane = |faces: &[ConvexFace], i: usize| -> Option<Vec<Point3>> {
        faces
            .iter()
            .find(|f| f.plane == i)
            .map(|f| f.points.clone())
    };
    let mut skin: Vec<PlanarFace> = Vec::new();
    let mut cavity: Vec<PlanarFace> = Vec::new();
    for f in &outer {
        let normal = outer_planes[f.plane].normal;
        if removed.contains(&f.plane) {
            // The rim: the skin on the removed plane minus the opening.
            match on_plane(&inner, f.plane) {
                Some(opening) => {
                    for loops in convex_difference(&f.points, &opening, normal)? {
                        skin.push(PlanarFace::polygon(normal, loops));
                    }
                }
                None => skin.push(PlanarFace::polygon(normal, vec![f.points.clone()])),
            }
        } else {
            skin.push(PlanarFace::polygon(normal, vec![f.points.clone()]));
        }
    }
    for f in &inner {
        if removed.contains(&f.plane) {
            continue;
        }
        let normal = inner_planes[f.plane].normal;
        cavity.push(PlanarFace::polygon(normal, vec![f.points.clone()]).reversed());
    }
    let shells = if removed.is_empty() {
        vec![
            ShellSpec {
                faces: skin,
                closed: true,
                void: false,
            },
            ShellSpec {
                faces: cavity,
                closed: true,
                void: true,
            },
        ]
    } else {
        skin.extend(cavity);
        vec![ShellSpec {
            faces: skin,
            closed: true,
            void: false,
        }]
    };
    let faces = shells.iter().map(|s| s.faces.len()).sum();
    let topology = build_topology(&shells)?;
    Ok((topology, faces, volume))
}

/// Shells the sorted input with evaluated thicknesses.
fn compute_sorted(
    comp: &Component,
    sorted: &SortedShellInput,
    inside: f64,
    outside: f64,
    shell_type: ShellTypes,
) -> Result<ShellComputed, FeatureError> {
    if inside < 0.0 || outside < 0.0 {
        return Err(FeatureError::RequestFailed("a shell thickness is negative"));
    }
    if essentially_zero(inside) && essentially_zero(outside) {
        return Err(FeatureError::RequestFailed(
            "both shell thicknesses are zero",
        ));
    }
    if shell_type == ShellTypes::RoundedOffsetShellType && !essentially_zero(outside) {
        return Err(FeatureError::RequestFailed(
            "a rounded outward shell offset is not settled at this layer",
        ));
    }
    let mut jobs: Vec<(BodyId, Vec<FaceId>)> =
        sorted.faces.iter().map(|(b, f)| (*b, f.clone())).collect();
    jobs.extend(sorted.promoted_bodies.iter().map(|b| (*b, Vec::new())));
    jobs.extend(sorted.direct_bodies.iter().map(|b| (*b, Vec::new())));
    if jobs.is_empty() {
        return Err(FeatureError::RequestFailed("the shell has no input"));
    }
    let mut bodies = Vec::with_capacity(jobs.len());
    for (body, faces) in jobs {
        let (ids, planes) = convex_planes(comp, body).ok_or(FeatureError::RequestFailed(
            "shelling a body that is not a convex planar solid is not settled at this layer",
        ))?;
        let mut removed = BTreeSet::new();
        for face in faces {
            let i = ids
                .iter()
                .position(|f| *f == face)
                .ok_or(FeatureError::InvalidArgument("inputEntities"))?;
            removed.insert(i);
        }
        let (topology, count, volume) = shell_convex(&planes, &removed, inside, outside)?;
        bodies.push(ShelledBody {
            body,
            topology,
            faces: count,
            volume,
        });
    }
    Ok(ShellComputed { bodies })
}

/// Evaluates a thickness ValueInput (cm) without allocating a parameter.
fn input_value(comp: &Component, value: Option<&ValueInput>) -> Result<f64, FeatureError> {
    let context = cw_units::UnitContext::for_system(cw_units::UnitSystem::CentimeterGram);
    match value {
        None => Ok(0.0),
        Some(ValueInput::Real(v)) => Ok(*v),
        Some(ValueInput::Expression(text)) => comp.params().evaluate(text, "cm", &context),
    }
}

/// Computes a parametric shell feature.
///
/// # Errors
/// Code 3 for a body that is not a convex planar solid, a thickness that
/// consumes the body, two zero thicknesses, a rounded outward offset, or a
/// removed face that is not on its body; code 6 when a thickness does not
/// evaluate.
pub fn compute_shell(comp: &Component, feature: FeatureId) -> Result<ShellComputed, FeatureError> {
    let state = comp
        .shell_state(feature)
        .ok_or(FeatureError::InternalValidation(
            "the shell has no stored state",
        ))?;
    let context = cw_units::UnitContext::for_system(cw_units::UnitSystem::CentimeterGram);
    let side = |pid: Option<ParamId>| pid.map_or(Ok(0.0), |p| comp.params().value(p, &context));
    let inside = side(state.inside)?;
    let outside = side(state.outside)?;
    let sorted = sort_shell_input(comp, &state.input_entities);
    compute_sorted(comp, &sorted, inside, outside, state.shell_type)
}

// ---------------------------------------------------------------------------
// The collection (M-Z §9.4)
// ---------------------------------------------------------------------------

/// The `ShellFeatures` collection view.
#[derive(Clone, Copy, Debug)]
pub struct ShellFeatures<'a> {
    comp: &'a Component,
}

impl<'a> ShellFeatures<'a> {
    /// The collection view of a component.
    #[must_use]
    pub const fn new(comp: &'a Component) -> Self {
        Self { comp }
    }

    fn live_ids(&self) -> Vec<FeatureId> {
        self.comp
            .iter_creation_order()
            .filter(|f| f.class() == FeatureClass::Shell)
            .map(Feature::id)
            .collect()
    }

    /// `item(index)`: out of range → code 3.
    ///
    /// # Errors
    /// Code 3 for an out-of-range index.
    pub fn item(&self, index: usize) -> Result<ShellFeature<'a>, FeatureError> {
        let &id = self.live_ids().get(index).ok_or(FeatureError::BadIndex)?;
        Ok(ShellFeature::new(self.comp, id))
    }

    /// `count`.
    #[must_use]
    pub fn count(&self) -> usize {
        self.live_ids().len()
    }

    /// `itemByName(name)`.
    #[must_use]
    pub fn item_by_name(&self, name: &str) -> Option<ShellFeature<'a>> {
        let id = self
            .live_ids()
            .into_iter()
            .find(|id| self.comp.feature(*id).is_some_and(|f| f.name() == name))?;
        Some(ShellFeature::new(self.comp, id))
    }

    /// `createInput(inputEntities, isTangentChain = true)`: null entities →
    /// code 3; only the entities and the chain flag are set.
    ///
    /// # Errors
    /// Code 3 for a null collection.
    pub fn create_input(
        entities: Option<Vec<ShellInputEntity>>,
        is_tangent_chain: bool,
    ) -> Result<ShellFeatureInput, FeatureError> {
        let entities = entities.ok_or(FeatureError::NullArgument("inputEntities"))?;
        Ok(ShellFeatureInput {
            input_entities: entities,
            is_tangent_chain,
            inside_thickness: None,
            outside_thickness: None,
            shell_type: ShellTypes::SharpOffsetShellType,
            creation_occurrence: None,
            target_base_feature: None,
        })
    }
}

/// `ShellFeatures.createInput` with the failure recorded in the last-error
/// sink.
///
/// # Errors
/// As [`ShellFeatures::create_input`].
pub fn create_shell_input(
    entities: Option<Vec<ShellInputEntity>>,
    is_tangent_chain: bool,
) -> Result<ShellFeatureInput, FeatureError> {
    ShellFeatures::create_input(entities, is_tangent_chain).inspect_err(record_feature_error)
}

// ---------------------------------------------------------------------------
// The add path
// ---------------------------------------------------------------------------

fn entity_bodies(entities: &[ShellInputEntity]) -> Vec<BodyId> {
    entities
        .iter()
        .map(|e| match *e {
            ShellInputEntity::Face { body, .. } | ShellInputEntity::Body(body) => body,
        })
        .collect()
}

/// `ShellFeatures.add(input)` (§9.4): neither thickness → code 3 before any
/// request; a face with its own body → code 3; then the request runs and a
/// failure creates nothing (code 3).
///
/// # Errors
/// Code 3 as above, or for a removed body or occurrence.
pub fn add_shell(
    comp: &mut Component,
    input: &ShellFeatureInput,
) -> Result<FeatureId, FeatureError> {
    create_shell(comp, input).inspect_err(record_feature_error)
}

fn create_shell(
    comp: &mut Component,
    input: &ShellFeatureInput,
) -> Result<FeatureId, FeatureError> {
    if input.inside_thickness.is_none() && input.outside_thickness.is_none() {
        return Err(FeatureError::InvalidArgument("thickness"));
    }
    if face_with_owner(&input.input_entities) {
        return Err(FeatureError::InvalidArgument("inputEntities"));
    }
    comp.check_body_inputs(&entity_bodies(&input.input_entities))?;
    comp.check_occurrence_inputs(&input.creation_occurrence)?;
    let inside = input_value(comp, input.inside_thickness.as_ref())?;
    let outside = input_value(comp, input.outside_thickness.as_ref())?;
    let sorted = sort_shell_input(comp, &input.input_entities);
    compute_sorted(comp, &sorted, inside, outside, input.shell_type)?;
    if !comp.is_parametric_component() {
        return Ok(comp.add_feature_without_timeline(FeatureClass::Shell, &[]));
    }
    let id = comp.add_feature_with_roles(FeatureClass::Shell, &[]);
    let inside = input
        .inside_thickness
        .as_ref()
        .map(|v| comp.allocate_param(INNER_ROLE, &value_text(v)));
    let outside = input
        .outside_thickness
        .as_ref()
        .map(|v| comp.allocate_param(OUTER_ROLE, &value_text(v)));
    comp.set_sketch_driven_state(
        id,
        SketchDrivenState::Shell(ShellState {
            input_entities: input.input_entities.clone(),
            is_tangent_chain: input.is_tangent_chain,
            shell_type: input.shell_type,
            inside,
            outside,
        }),
    );
    Ok(id)
}

// ---------------------------------------------------------------------------
// The feature (M-Z §9.4)
// ---------------------------------------------------------------------------

/// The `ShellFeature` readback surface.
#[derive(Clone, Copy, Debug)]
pub struct ShellFeature<'a> {
    comp: &'a Component,
    feature: FeatureId,
}

impl<'a> ShellFeature<'a> {
    pub(crate) const fn new(comp: &'a Component, feature: FeatureId) -> Self {
        Self { comp, feature }
    }

    /// The feature id.
    #[must_use]
    pub const fn id(&self) -> FeatureId {
        self.feature
    }

    fn state(&self) -> Option<&'a ShellState> {
        self.comp.shell_state(self.feature)
    }

    /// `inputEntities` (read-only): empty for a direct feature.
    #[must_use]
    pub fn input_entities(&self) -> &'a [ShellInputEntity] {
        self.state().map_or(&[], |s| s.input_entities.as_slice())
    }

    /// `isTangentChain` (read-only).
    #[must_use]
    pub fn is_tangent_chain(&self) -> Option<bool> {
        self.state().map(|s| s.is_tangent_chain)
    }

    /// `shellType`.
    #[must_use]
    pub fn shell_type(&self) -> Option<ShellTypes> {
        self.state().map(|s| s.shell_type)
    }

    fn side(&self, pid: Option<ParamId>) -> Option<&'a ModelParameter> {
        let pid = pid?;
        let context = cw_units::UnitContext::for_system(cw_units::UnitSystem::CentimeterGram);
        let value = self.comp.params().value(pid, &context).ok()?;
        if essentially_zero(value) {
            return None;
        }
        self.comp.param(pid)
    }

    /// `insideThickness`: null for a direct feature, a side without a
    /// parameter, or a zero side.
    #[must_use]
    pub fn inside_thickness(&self) -> Option<&'a ModelParameter> {
        self.side(self.state()?.inside)
    }

    /// `outsideThickness`: null for a direct feature, a side without a
    /// parameter, or a zero side.
    #[must_use]
    pub fn outside_thickness(&self) -> Option<&'a ModelParameter> {
        self.side(self.state()?.outside)
    }

    /// `setInputEntities(inputEntities, isTangentChain)` (gated): null → code
    /// 3; a face with its own body → false.
    ///
    /// # Errors
    /// Code 3 for a null collection, a feature that cannot be edited, or a
    /// removed body.
    pub fn set_input_entities(
        comp: &mut Component,
        feature: FeatureId,
        entities: Option<Vec<ShellInputEntity>>,
        is_tangent_chain: bool,
    ) -> Result<bool, FeatureError> {
        let entities = entities.ok_or(FeatureError::NullArgument("inputEntities"))?;
        comp.rollback_state(feature).check()?;
        if face_with_owner(&entities) {
            return Ok(false);
        }
        comp.check_body_inputs(&entity_bodies(&entities))?;
        if let Some(state) = comp.shell_state_mut(feature) {
            state.input_entities = entities;
            state.is_tangent_chain = is_tangent_chain;
        }
        Ok(true)
    }

    /// `setThicknesses(inside, outside)` (gated): two nulls → code 3 before
    /// anything changes; then the gate; a null side loses its parameter, a
    /// given side gets (or rewrites) one.
    ///
    /// # Errors
    /// Code 3 for two nulls or a feature that cannot be edited.
    pub fn set_thicknesses(
        comp: &mut Component,
        feature: FeatureId,
        inside: Option<ValueInput>,
        outside: Option<ValueInput>,
    ) -> Result<bool, FeatureError> {
        if inside.is_none() && outside.is_none() {
            return Err(FeatureError::NullArgument("thicknesses"));
        }
        comp.rollback_state(feature).check()?;
        let Some((old_in, old_out)) = comp.shell_state(feature).map(|s| (s.inside, s.outside))
        else {
            return Ok(false);
        };
        let mut apply = |old: Option<ParamId>, value: Option<ValueInput>, role: &'static str| match (
            old, value,
        ) {
            (Some(pid), Some(v)) => {
                if let Some(param) = comp.param_mut(pid) {
                    param.set_expression(&value_text(&v));
                }
                Some(pid)
            }
            (None, Some(v)) => Some(comp.allocate_param(role, &value_text(&v))),
            (Some(pid), None) => {
                comp.remove_param(pid);
                None
            }
            (None, None) => None,
        };
        let new_in = apply(old_in, inside, INNER_ROLE);
        let new_out = apply(old_out, outside, OUTER_ROLE);
        if let Some(state) = comp.shell_state_mut(feature) {
            state.inside = new_in;
            state.outside = new_out;
        }
        Ok(true)
    }

    /// `shellType` (set, gated): out of range → code 3.
    ///
    /// # Errors
    /// Code 3 for a value out of range or a feature that cannot be edited.
    pub fn set_shell_type(
        comp: &mut Component,
        feature: FeatureId,
        value: i32,
    ) -> Result<(), FeatureError> {
        let kind =
            ShellTypes::from_api_value(value).ok_or(FeatureError::EnumOutOfRange("shellType"))?;
        comp.rollback_state(feature).check()?;
        if let Some(state) = comp.shell_state_mut(feature) {
            state.shell_type = kind;
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::error::{FeatureErrorCode, clear_last_error, get_last_error};
    use cw_brep::{OrientedBoundingBox3D, TemporaryBRepManager};
    use cw_math::Vector3;

    /// The 4 × 4 × 2 box [−2,2]² × [0,2] as body 5.
    fn box_body(comp: &mut Component) -> BodyId {
        let obb = OrientedBoundingBox3D::create(
            Point3::new(0.0, 0.0, 1.0),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            4.0,
            4.0,
            2.0,
        )
        .unwrap();
        let body = TemporaryBRepManager::get().create_box(&obb).unwrap();
        let id = BodyId::new(5);
        comp.register_body_geometry(id, body);
        id
    }

    /// The faces of the box with their outward normals.
    fn faces_with_normals(comp: &Component, body: BodyId) -> Vec<(FaceId, Vector3)> {
        let g = comp.body_geometry(body).unwrap();
        outward_faces(g.topology(), g.body_id())
            .unwrap()
            .into_iter()
            .map(|(f, loops)| (f, newell(&loops[0]).normalized()))
            .collect()
    }

    fn shell(
        comp: &mut Component,
        entities: Vec<ShellInputEntity>,
        inside: Option<f64>,
        outside: Option<f64>,
    ) -> Result<FeatureId, FeatureError> {
        let mut input = ShellFeatures::create_input(Some(entities), true).unwrap();
        if let Some(v) = inside {
            input
                .set_inside_thickness(Some(ValueInput::Real(v)))
                .unwrap();
        }
        if let Some(v) = outside {
            input
                .set_outside_thickness(Some(ValueInput::Real(v)))
                .unwrap();
        }
        add_shell(comp, &input)
    }

    #[test]
    fn create_input_sets_only_entities_and_chain() {
        let input = ShellFeatures::create_input(Some(vec![]), false).unwrap();
        assert!(!input.is_tangent_chain());
        assert_eq!(input.shell_type(), ShellTypes::SharpOffsetShellType);
        assert_eq!(
            input.inside_thickness().unwrap_err().code(),
            FeatureErrorCode::InternalValidationError
        );
        assert_eq!(
            input.outside_thickness().unwrap_err().code(),
            FeatureErrorCode::InternalValidationError
        );
        assert!(matches!(
            ShellFeatures::create_input(None, true),
            Err(FeatureError::NullArgument("inputEntities"))
        ));
        clear_last_error();
        create_shell_input(None, true).unwrap_err();
        assert_eq!(get_last_error().code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(ShellTypes::RoundedOffsetShellType.api_value(), 1);
        assert_eq!(ShellTypes::from_api_value(2), None);
    }

    #[test]
    fn whole_body_and_all_six_faces_give_the_same_12_face_body() {
        let mut comp = Component::new();
        let body = box_body(&mut comp);
        let id = shell(
            &mut comp,
            vec![ShellInputEntity::Body(body)],
            Some(0.2),
            None,
        )
        .unwrap();
        let computed = compute_shell(&comp, id).unwrap();
        assert_eq!(computed.bodies.len(), 1);
        assert_eq!(computed.bodies[0].faces, 12);
        assert!((computed.bodies[0].volume - 11.264).abs() < 1e-9);
        let topo_volume = crate::polyhedral::signed_volume(&computed.bodies[0].topology).unwrap();
        assert!((topo_volume - 11.264).abs() < 1e-9);

        let mut comp = Component::new();
        let body = box_body(&mut comp);
        let all: Vec<ShellInputEntity> = comp
            .body_geometry(body)
            .unwrap()
            .faces()
            .into_iter()
            .map(|face| ShellInputEntity::Face { body, face })
            .collect();
        let sorted = sort_shell_input(&comp, &all);
        assert!(sorted.faces.is_empty());
        assert_eq!(sorted.promoted_bodies, vec![body]);
        let id = shell(&mut comp, all, Some(0.2), None).unwrap();
        let computed = compute_shell(&comp, id).unwrap();
        assert_eq!(computed.bodies[0].faces, 12);
        assert!((computed.bodies[0].volume - 11.264).abs() < 1e-9);
    }

    #[test]
    fn removing_all_but_the_bottom_leaves_the_slab() {
        let mut comp = Component::new();
        let body = box_body(&mut comp);
        let five: Vec<ShellInputEntity> = faces_with_normals(&comp, body)
            .into_iter()
            .filter(|(_, n)| n.z > -0.5)
            .map(|(face, _)| ShellInputEntity::Face { body, face })
            .collect();
        assert_eq!(five.len(), 5);
        let sorted = sort_shell_input(&comp, &five);
        assert_eq!(sorted.faces[&body].len(), 5);
        let id = shell(&mut comp, five, Some(0.2), None).unwrap();
        let computed = compute_shell(&comp, id).unwrap();
        let slab = &computed.bodies[0];
        assert_eq!(slab.faces, 6);
        assert!((slab.volume - 3.2).abs() < 1e-9);
        let zs: Vec<f64> = slab
            .topology
            .parts()
            .vertices
            .iter()
            .map(|v| v.point.z)
            .collect();
        assert!(
            zs.iter()
                .all(|z| z.abs() < 1e-12 || (z - 0.2).abs() < 1e-12)
        );
    }

    #[test]
    fn removing_the_top_opens_the_cavity_through_a_rim() {
        let mut comp = Component::new();
        let body = box_body(&mut comp);
        let top = faces_with_normals(&comp, body)
            .into_iter()
            .find(|(_, n)| n.z > 0.5)
            .unwrap()
            .0;
        let id = shell(
            &mut comp,
            vec![ShellInputEntity::Face { body, face: top }],
            Some(0.2),
            None,
        )
        .unwrap();
        let computed = compute_shell(&comp, id).unwrap();
        // Five outer faces, the rim, five cavity faces.
        assert_eq!(computed.bodies[0].faces, 11);
        assert!((computed.bodies[0].volume - 8.672).abs() < 1e-9);
        let topo_volume = crate::polyhedral::signed_volume(&computed.bodies[0].topology).unwrap();
        assert!((topo_volume - 8.672).abs() < 1e-9);
    }

    #[test]
    fn one_sided_thicknesses_and_the_zero_side() {
        // §22.1: (0.2, 0) → 11.264 and (0, 0.2) → 14.464, only the nonzero
        // parameter; one side set leaves the other getter null.
        for (inside, outside, volume) in [(Some(0.2), None, 11.264), (None, Some(0.2), 14.464)] {
            let mut comp = Component::new();
            let body = box_body(&mut comp);
            let id = shell(
                &mut comp,
                vec![ShellInputEntity::Body(body)],
                inside,
                outside,
            )
            .unwrap();
            assert!((compute_shell(&comp, id).unwrap().bodies[0].volume - volume).abs() < 1e-9);
            let view = ShellFeature::new(&comp, id);
            assert_eq!(view.inside_thickness().is_some(), inside.is_some());
            assert_eq!(view.outside_thickness().is_some(), outside.is_some());
            assert_eq!(comp.params().len(), 1);
        }
        // Both given, one zero: the zero side's getter is null.
        let mut comp = Component::new();
        let body = box_body(&mut comp);
        let id = shell(
            &mut comp,
            vec![ShellInputEntity::Body(body)],
            Some(0.2),
            Some(0.0),
        )
        .unwrap();
        let view = ShellFeature::new(&comp, id);
        assert_eq!(view.inside_thickness().unwrap().role(), INNER_ROLE);
        assert!(view.outside_thickness().is_none());
    }

    #[test]
    fn neither_thickness_and_zero_zero_fail_with_code_3() {
        let mut comp = Component::new();
        let body = box_body(&mut comp);
        let err = shell(&mut comp, vec![ShellInputEntity::Body(body)], None, None).unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        let err = shell(
            &mut comp,
            vec![ShellInputEntity::Body(body)],
            Some(0.0),
            Some(0.0),
        )
        .unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(ShellFeatures::new(&comp).count(), 0);
        assert_eq!(comp.params().len(), 0);
        // A thickness that consumes the box fails the request too.
        let err = shell(
            &mut comp,
            vec![ShellInputEntity::Body(body)],
            Some(1.0),
            None,
        )
        .unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    }

    #[test]
    fn a_face_with_its_own_body_is_refused() {
        let mut comp = Component::new();
        let body = box_body(&mut comp);
        let face = comp.body_geometry(body).unwrap().faces()[0];
        let both = vec![
            ShellInputEntity::Face { body, face },
            ShellInputEntity::Body(body),
        ];
        assert!(face_with_owner(&both));
        assert!(matches!(
            shell(&mut comp, both.clone(), Some(0.2), None),
            Err(FeatureError::InvalidArgument("inputEntities"))
        ));
        let id = shell(
            &mut comp,
            vec![ShellInputEntity::Body(body)],
            Some(0.2),
            None,
        )
        .unwrap();
        comp.roll_to(id).unwrap();
        assert!(!ShellFeature::set_input_entities(&mut comp, id, Some(both), true).unwrap());
        assert_eq!(
            ShellFeature::new(&comp, id).input_entities(),
            &[ShellInputEntity::Body(body)]
        );
    }

    #[test]
    fn set_thicknesses_and_the_gate() {
        let mut comp = Component::new();
        let body = box_body(&mut comp);
        let id = shell(
            &mut comp,
            vec![ShellInputEntity::Body(body)],
            Some(0.2),
            None,
        )
        .unwrap();
        let r = |v| Some(ValueInput::Real(v));
        assert!(matches!(
            ShellFeature::set_thicknesses(&mut comp, id, None, None),
            Err(FeatureError::NullArgument("thicknesses"))
        ));
        assert_eq!(
            ShellFeature::set_thicknesses(&mut comp, id, r(0.1), None)
                .unwrap_err()
                .code(),
            FeatureErrorCode::BadApiCallError
        );
        assert_eq!(
            ShellFeature::set_shell_type(&mut comp, id, 1)
                .unwrap_err()
                .code(),
            FeatureErrorCode::BadApiCallError
        );
        comp.roll_to(id).unwrap();
        // Swap sides: the inside parameter goes, an outside one comes.
        assert!(ShellFeature::set_thicknesses(&mut comp, id, None, r(0.2)).unwrap());
        let view = ShellFeature::new(&comp, id);
        assert!(view.inside_thickness().is_none());
        assert_eq!(view.outside_thickness().unwrap().name(), "d2");
        assert!((compute_shell(&comp, id).unwrap().bodies[0].volume - 14.464).abs() < 1e-9);
        // Rounded outward is not settled; rounded inward equals sharp.
        ShellFeature::set_shell_type(&mut comp, id, 1).unwrap();
        assert_eq!(
            compute_shell(&comp, id).unwrap_err().code(),
            FeatureErrorCode::BadApiCallError
        );
        assert!(ShellFeature::set_thicknesses(&mut comp, id, r(0.2), None).unwrap());
        assert!((compute_shell(&comp, id).unwrap().bodies[0].volume - 11.264).abs() < 1e-9);
        assert!(matches!(
            ShellFeature::set_shell_type(&mut comp, id, 2),
            Err(FeatureError::EnumOutOfRange("shellType"))
        ));
    }

    #[test]
    fn a_direct_design_shells_without_state() {
        let mut comp = Component::new_direct();
        let body = box_body(&mut comp);
        let id = shell(
            &mut comp,
            vec![ShellInputEntity::Body(body)],
            Some(0.2),
            None,
        )
        .unwrap();
        let view = ShellFeature::new(&comp, id);
        assert!(view.inside_thickness().is_none());
        assert!(view.shell_type().is_none());
        assert!(view.input_entities().is_empty());
        assert_eq!(comp.params().len(), 0);
    }
}
