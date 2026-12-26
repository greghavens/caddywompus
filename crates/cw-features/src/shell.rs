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
//! removed faces; a non-convex planar body is opened by a planar Boolean,
//! and a body with curved faces by offsetting each face surface. Rounded
//! offsets equal sharp ones inward on a convex body; a rounded outward
//! offset of a closed convex body is the true distance offset (cylinders on
//! the edges, spheres on the corners). A rounded outward shell of an open or
//! non-convex body, and a rounded inward shell of a body with concave
//! edges, are refused.

use std::collections::{BTreeMap, BTreeSet};

use cw_geom::Surface;
use cw_math::eval::{CurveEvaluator, SurfaceEvaluator};
use cw_math::{Point3, Vector3};
use cw_topology::{BodyId, FaceId, Topology};

use crate::assembly::OccurrenceId;
use crate::circular_pattern::essentially_zero;
use crate::component::Component;
use crate::csg::{CsgOp, csg, faces_polygons, polygons_to_shells};
use crate::error::{FeatureError, record_feature_error};
use crate::extent::ValueInput;
use crate::feature::{Feature, FeatureClass, FeatureId};
use crate::parameter::{ModelParameter, ParamId};
use crate::polyhedral::{POINT_TOL, PlanarFace, ShellSpec, build_topology, newell, outward_faces};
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

/// The thickness at or below which a side counts as zero (cm): such a side
/// gets no parameter and does not offset.
pub const ZERO_THICKNESS: f64 = 1e-6;

/// One body of a shell result.
#[derive(Clone, Debug)]
pub struct ShelledBody {
    /// The input body the result comes from.
    pub body: BodyId,
    /// Whether this is a lump split off the shelled body (the original body
    /// keeps the first lump; every further lump becomes an extra body).
    pub split_off: bool,
    /// The built result.
    pub topology: Topology,
    /// Its face count.
    pub faces: usize,
    /// Its volume (cm³) when every face is planar; `None` for a result with
    /// curved faces.
    pub volume: Option<f64>,
}

/// The computed shell: the results grouped by body identity in body order;
/// within one body the shelled original first, then the lumps split off it.
#[derive(Clone, Debug)]
pub struct ShellComputed {
    /// The shelled bodies.
    pub bodies: Vec<ShelledBody>,
}

/// The faces tangent-connected to `seeds` across their edges (the seeds
/// included, in discovery order).
fn tangent_chain(topo: &Topology, seeds: &[FaceId]) -> Vec<FaceId> {
    let mut out: Vec<FaceId> = Vec::new();
    for s in seeds {
        if !out.contains(s) {
            out.push(*s);
        }
    }
    let mut i = 0;
    while i < out.len() {
        let face = out[i];
        i += 1;
        for &loop_id in topo.face_loops(face) {
            for &c in topo.loop_coedges(loop_id) {
                let Some(edge_id) = topo.coedge(c).map(|c| c.edge) else {
                    continue;
                };
                let Some(edge) = topo.edge(edge_id) else {
                    continue;
                };
                // A degenerate edge (no curve) has no midpoint to test.
                let (Some(curve), Some(range)) = (&edge.curve, edge.parameter_range()) else {
                    continue;
                };
                let Ok(mid) = curve.point_at(0.5 * (range.start + range.end)) else {
                    continue;
                };
                for other in topo.edge_faces(edge_id) {
                    if out.contains(&other) {
                        continue;
                    }
                    let (Some(a), Some(b)) = (topo.face(face), topo.face(other)) else {
                        continue;
                    };
                    let (Ok(na), Ok(nb)) = (
                        a.surface.normal_at_point(mid),
                        b.surface.normal_at_point(mid),
                    ) else {
                        continue;
                    };
                    if na.dot(nb).abs() > 1.0 - 1e-9 {
                        out.push(other);
                    }
                }
            }
        }
    }
    out
}

/// Expands the face entries of an entity list along tangent chains (the
/// stored removed-face set is the expanded one).
fn expand_tangent_faces(comp: &Component, entities: &[ShellInputEntity]) -> Vec<ShellInputEntity> {
    let mut out: Vec<ShellInputEntity> = Vec::new();
    let mut per_body: BTreeMap<BodyId, Vec<FaceId>> = BTreeMap::new();
    for e in entities {
        if let ShellInputEntity::Face { body, face } = *e {
            per_body.entry(body).or_default().push(face);
        }
    }
    let mut expanded: BTreeMap<BodyId, Vec<FaceId>> = BTreeMap::new();
    for (body, faces) in &per_body {
        let chain = comp
            .body_geometry(*body)
            .map_or_else(|| faces.clone(), |g| tangent_chain(g.topology(), faces));
        expanded.insert(*body, chain);
    }
    for e in entities {
        match *e {
            ShellInputEntity::Face { body, .. } => {
                if let Some(faces) = expanded.remove(&body) {
                    out.extend(
                        faces
                            .into_iter()
                            .map(|face| ShellInputEntity::Face { body, face }),
                    );
                }
            }
            ShellInputEntity::Body(_) => {
                if !out.contains(e) {
                    out.push(*e);
                }
            }
        }
    }
    out
}

/// A planar face of a polyhedral body: outward unit normal, plane offset and
/// outward loops.
struct PolyFace {
    id: FaceId,
    normal: Vector3,
    w: f64,
    loops: Vec<Vec<Point3>>,
}

/// The faces of a closed body whose faces are all planar with straight
/// edges; `None` otherwise.
fn poly_faces(topo: &Topology, body: BodyId) -> Option<Vec<PolyFace>> {
    let faces = outward_faces(topo, body).ok()?;
    faces
        .into_iter()
        .map(|(id, loops)| {
            let normal = newell(loops.first()?).try_normalized()?;
            let w = normal.dot(loops.first()?.first()?.as_vector());
            Some(PolyFace {
                id,
                normal,
                w,
                loops,
            })
        })
        .collect()
}

/// Solves the symmetric 3×3 system `m · x = b`.
fn solve3(m: [[f64; 3]; 3], b: [f64; 3]) -> Option<[f64; 3]> {
    let det = |a: [[f64; 3]; 3]| {
        a[0][0] * (a[1][1] * a[2][2] - a[1][2] * a[2][1])
            - a[0][1] * (a[1][0] * a[2][2] - a[1][2] * a[2][0])
            + a[0][2] * (a[1][0] * a[2][1] - a[1][1] * a[2][0])
    };
    let d = det(m);
    if d.abs() < 1e-30 {
        return None;
    }
    let mut out = [0.0; 3];
    for (k, slot) in out.iter_mut().enumerate() {
        let mut mk = m;
        for r in 0..3 {
            mk[r][k] = b[r];
        }
        *slot = det(mk) / d;
    }
    Some(out)
}

/// The least-squares point on a set of planes `n · x = w`, nearest to `seed`
/// when the planes leave freedom.
fn planes_point(planes: &[(Vector3, f64)], seed: Point3) -> Option<Point3> {
    let eps = 1e-12;
    let s = seed.as_vector();
    let mut m = [[0.0; 3]; 3];
    let mut b = [eps * s.x, eps * s.y, eps * s.z];
    for (r, row) in m.iter_mut().enumerate() {
        row[r] = eps;
    }
    for (n, w) in planes {
        let nv = [n.x, n.y, n.z];
        for r in 0..3 {
            for c in 0..3 {
                m[r][c] += nv[r] * nv[c];
            }
            b[r] += nv[r] * w;
        }
    }
    let x = solve3(m, b)?;
    Some(Point3::new(x[0], x[1], x[2]))
}

/// The body with every face plane moved along its outward normal by
/// `offset(face)`, keeping the topology: each vertex moves to the meeting
/// point of its faces' moved planes.
///
/// # Errors
/// Code 3 when the moved planes of a vertex no longer meet in one point (the
/// offset would change the topology) or a face collapses or turns over.
fn offset_polyhedron(
    faces: &[PolyFace],
    offset: impl Fn(FaceId) -> f64,
) -> Result<Vec<PlanarFace>, FeatureError> {
    let mut vertices: Vec<(Point3, Vec<usize>)> = Vec::new();
    let index_of = |p: Point3, f: usize, vertices: &mut Vec<(Point3, Vec<usize>)>| {
        let i = match vertices
            .iter()
            .position(|(q, _)| (*q - p).length() <= POINT_TOL)
        {
            Some(i) => i,
            None => {
                vertices.push((p, Vec::new()));
                vertices.len() - 1
            }
        };
        if !vertices[i].1.contains(&f) {
            vertices[i].1.push(f);
        }
        i
    };
    let mut loops_idx: Vec<Vec<Vec<usize>>> = Vec::with_capacity(faces.len());
    for (fi, f) in faces.iter().enumerate() {
        loops_idx.push(
            f.loops
                .iter()
                .map(|l| l.iter().map(|p| index_of(*p, fi, &mut vertices)).collect())
                .collect(),
        );
    }
    let moved: Vec<(Vector3, f64)> = faces
        .iter()
        .map(|f| (f.normal, f.w + offset(f.id)))
        .collect();
    let topology_change =
        || FeatureError::RequestFailed("the shell offset changes the body's topology at a vertex");
    let mut new_points = Vec::with_capacity(vertices.len());
    for (p, incident) in &vertices {
        let planes: Vec<(Vector3, f64)> = incident.iter().map(|&f| moved[f]).collect();
        let q = planes_point(&planes, *p).ok_or_else(topology_change)?;
        if planes
            .iter()
            .any(|(n, w)| (n.dot(q.as_vector()) - w).abs() > 1e-7)
        {
            return Err(topology_change());
        }
        new_points.push(q);
    }
    let collapse = || FeatureError::RequestFailed("the shell thickness collapses a face");
    let mut out = Vec::with_capacity(faces.len());
    for (fi, f) in faces.iter().enumerate() {
        let loops: Vec<Vec<Point3>> = loops_idx[fi]
            .iter()
            .map(|l| l.iter().map(|&i| new_points[i]).collect())
            .collect();
        for (k, l) in loops.iter().enumerate() {
            let area = newell(l).dot(f.normal);
            let original = newell(&f.loops[k]).dot(f.normal);
            if area.abs() <= POINT_TOL || area.signum() != original.signum() {
                return Err(collapse());
            }
        }
        out.push(PlanarFace::polygon(f.normal, loops));
    }
    Ok(out)
}

/// The volume enclosed by outward planar faces.
fn faces_volume(faces: &[PlanarFace]) -> f64 {
    let mut total = 0.0;
    for f in faces {
        for l in &f.loops {
            let p0 = l[0].0.as_vector();
            for k in 1..l.len().saturating_sub(1) {
                total += p0.dot(l[k].0.as_vector().cross(l[k + 1].0.as_vector()));
            }
        }
    }
    total / 6.0
}

/// Whether a polyhedral body is convex (every vertex inside every face
/// plane).
fn is_convex(faces: &[PolyFace]) -> bool {
    faces.iter().all(|f| {
        faces
            .iter()
            .flat_map(|g| g.loops.iter().flatten())
            .all(|p| f.normal.dot(p.as_vector()) - f.w <= POINT_TOL)
    })
}

/// The result of shelling one body: one or more built bodies.
type BodyResults = Vec<(Topology, usize, Option<f64>)>;

/// Shells a polyhedral body.
fn shell_polyhedron(
    faces: &[PolyFace],
    removed: &BTreeSet<FaceId>,
    inside: f64,
    outside: f64,
    shell_type: ShellTypes,
) -> Result<BodyResults, FeatureError> {
    if shell_type == ShellTypes::RoundedOffsetShellType {
        if !is_convex(faces) && inside > 0.0 {
            return Err(FeatureError::RequestFailed(
                "a rounded inward shell of a body with concave edges is refused",
            ));
        }
        if outside > 0.0 {
            if !removed.is_empty() || !is_convex(faces) {
                return Err(FeatureError::RequestFailed(
                    "a rounded outward shell needs a closed convex body",
                ));
            }
            return rounded_closed_shell(faces, inside, outside).map(|r| vec![r]);
        }
    }
    let outer = offset_polyhedron(faces, |f| if removed.contains(&f) { 0.0 } else { outside })?;
    if removed.is_empty() {
        let inner = offset_polyhedron(faces, |_| -inside)?;
        let volume = faces_volume(&outer) - faces_volume(&inner);
        if volume <= POINT_TOL {
            return Err(FeatureError::RequestFailed("the shell has no thickness"));
        }
        let void: Vec<PlanarFace> = inner.iter().map(PlanarFace::reversed).collect();
        let shells = vec![
            ShellSpec {
                faces: outer,
                closed: true,
                void: false,
            },
            ShellSpec {
                faces: void,
                closed: true,
                void: true,
            },
        ];
        let count = shells.iter().map(|s| s.faces.len()).sum();
        return Ok(vec![(build_topology(&shells)?, count, Some(volume))]);
    }
    // An open shell: the skin minus the cavity, the cavity reaching past
    // every removed face.
    let through = 0.5 * inside.max(outside);
    let cavity = offset_polyhedron(faces, |f| {
        if removed.contains(&f) {
            through
        } else {
            -inside
        }
    })?;
    let pieces = csg(
        faces_polygons(&outer),
        faces_polygons(&cavity),
        CsgOp::Subtract,
    );
    let shells = polygons_to_shells(&pieces)?;
    if shells.is_empty() {
        return Err(FeatureError::RequestFailed("the shell has no thickness"));
    }
    // Every material shell is one lump (with the voids it holds).
    let (voids, solids): (Vec<ShellSpec>, Vec<ShellSpec>) =
        shells.into_iter().partition(|s| s.void);
    let mut results = Vec::with_capacity(solids.len());
    for (i, solid) in solids.into_iter().enumerate() {
        let mut list = vec![solid];
        if i == 0 {
            list.extend(voids.iter().cloned());
        }
        let topology = build_topology(&list)?;
        let volume = crate::polyhedral::signed_volume(&topology)?;
        if volume <= POINT_TOL {
            return Err(FeatureError::RequestFailed("the shell has no thickness"));
        }
        let count = list.iter().map(|s| s.faces.len()).sum();
        results.push((topology, count, Some(volume)));
    }
    Ok(results)
}

/// The closed rounded shell of a convex polyhedron: the skin is the body
/// grown by `outside` with every edge rounded by a cylinder and every vertex
/// by a sphere (a true distance offset); the cavity is the sharp inward
/// offset, which a convex body's distance offset equals.
fn rounded_closed_shell(
    faces: &[PolyFace],
    inside: f64,
    outside: f64,
) -> Result<(Topology, usize, Option<f64>), FeatureError> {
    use crate::brep_build::BodyBuilder;
    use cw_geom::{Cylinder, Plane, Sphere, Surface};

    let t = outside;
    let mut b = BodyBuilder::new()?;
    let skin = b.shell(true, false)?;
    // Directed edges of the faces: (a, b) → (face, normal).
    let mut directed: Vec<(Point3, Point3, usize)> = Vec::new();
    for (fi, f) in faces.iter().enumerate() {
        for l in &f.loops {
            for k in 0..l.len() {
                directed.push((l[k], l[(k + 1) % l.len()], fi));
            }
        }
    }
    let same = |p: Point3, q: Point3| (p - q).length() <= POINT_TOL;
    // The translated faces.
    let mut face_edges: Vec<Vec<cw_topology::EdgeId>> = Vec::new();
    let mut line_edge: Vec<((Point3, Point3), cw_topology::EdgeId)> = Vec::new();
    for f in faces {
        let shift = f.normal * t;
        let outer = f
            .loops
            .first()
            .ok_or(FeatureError::InternalValidation("a face without loops"))?;
        let mut uses = Vec::new();
        for k in 0..outer.len() {
            let (p, q) = (outer[k] + shift, outer[(k + 1) % outer.len()] + shift);
            let e = b.line(p, q)?;
            line_edge.push(((p, q), e));
            uses.push(e);
        }
        face_edges.push(uses);
    }
    for (fi, f) in faces.iter().enumerate() {
        let origin = f.loops[0][0] + f.normal * t;
        let plane = Plane::create(origin, f.normal)
            .map_err(|_| FeatureError::InternalValidation("a skin plane failed"))?;
        let uses: Vec<(cw_topology::EdgeId, bool)> =
            face_edges[fi].iter().map(|e| (*e, true)).collect();
        b.face(skin, Surface::Plane(plane), &[uses])?;
    }
    // One cylinder per edge (each undirected edge once, from the face that
    // runs a → b).
    let mut arcs: Vec<((Point3, Point3), cw_topology::EdgeId)> = Vec::new();
    let mut mean_curvature = 0.0;
    let find_line = |p: Point3, q: Point3, list: &[((Point3, Point3), cw_topology::EdgeId)]| {
        list.iter()
            .find(|((x, y), _)| same(*x, p) && same(*y, q))
            .map(|(_, e)| *e)
    };
    for &(a, bp, f1) in &directed {
        let Some(&(_, _, f2)) = directed
            .iter()
            .find(|(x, y, _)| same(*x, bp) && same(*y, a))
        else {
            return Err(FeatureError::InternalValidation("an open polyhedral edge"));
        };
        if f1 > f2 {
            continue;
        }
        let (n1, n2) = (faces[f1].normal, faces[f2].normal);
        let axis = (bp - a)
            .try_normalized()
            .ok_or(FeatureError::InternalValidation("a zero-length edge"))?;
        mean_curvature += (bp - a).length() * n1.angle_to(n2) * 0.5;
        let l1 = find_line(a + n1 * t, bp + n1 * t, &line_edge)
            .ok_or(FeatureError::InternalValidation("a skin edge is missing"))?;
        let l2 = find_line(bp + n2 * t, a + n2 * t, &line_edge)
            .ok_or(FeatureError::InternalValidation("a skin edge is missing"))?;
        // Arcs at both ends from the face-one side to the face-two side,
        // turning about the edge direction (n1 → n2 is a positive turn
        // about b − a on a convex edge).
        let arc_a = b.arc(a, axis, a + n1 * t, a + n2 * t)?;
        let arc_b = b.arc(bp, axis, bp + n1 * t, bp + n2 * t)?;
        arcs.push(((a + n1 * t, a + n2 * t), arc_a));
        arcs.push(((bp + n1 * t, bp + n2 * t), arc_b));
        let cyl = Cylinder::create(a, axis, t)
            .map_err(|_| FeatureError::InternalValidation("a skin cylinder failed"))?;
        b.face(
            skin,
            Surface::Cylinder(cyl),
            &[vec![
                (l1, false),
                (arc_a, true),
                (l2, false),
                (arc_b, false),
            ]],
        )?;
    }
    // One sphere patch per vertex: the arcs of its edges, chained.
    let mut corners: Vec<Point3> = Vec::new();
    for f in faces {
        for p in f.loops.iter().flatten() {
            if !corners.iter().any(|q| same(*q, *p)) {
                corners.push(*p);
            }
        }
    }
    for v in &corners {
        let mut pieces: Vec<(Point3, Point3, cw_topology::EdgeId)> = arcs
            .iter()
            .filter(|((p, _), _)| ((*p - *v).length() - t).abs() <= 1e-9)
            .filter(|((p, q), _)| {
                faces.iter().any(|f| same(*v + f.normal * t, *p))
                    && faces.iter().any(|f| same(*v + f.normal * t, *q))
                    && ((*p - *v).length() - t).abs() <= 1e-9
                    && ((*q - *v).length() - t).abs() <= 1e-9
            })
            .map(|((p, q), e)| (*p, *q, *e))
            .collect();
        if pieces.is_empty() {
            continue;
        }
        // Chain the arcs end to start; an arc runs along its curve (p → q)
        // or against it (q → p), whichever continues the chain. The arcs at
        // the two ends of an edge turn the same way about the edge, so they
        // meet a corner in opposite senses.
        let first = pieces.remove(0);
        let mut chain: Vec<(cw_topology::EdgeId, bool, Point3, Point3)> =
            vec![(first.2, true, first.0, first.1)];
        while !pieces.is_empty() {
            let tail = chain
                .last()
                .map(|c| c.3)
                .ok_or(FeatureError::InternalValidation(
                    "a corner patch lost its chain",
                ))?;
            if let Some(k) = pieces.iter().position(|c| same(c.0, tail)) {
                let (p, q, e) = pieces.remove(k);
                chain.push((e, true, p, q));
            } else if let Some(k) = pieces.iter().position(|c| same(c.1, tail)) {
                let (p, q, e) = pieces.remove(k);
                chain.push((e, false, q, p));
            } else {
                return Err(FeatureError::InternalValidation(
                    "a corner patch does not close",
                ));
            }
        }
        // The loop runs counter-clockwise seen from outside the sphere patch.
        let outward = chain
            .iter()
            .fold(Vector3::new(0.0, 0.0, 0.0), |acc, c| acc + (c.2 - *v));
        let turn = chain.iter().fold(Vector3::new(0.0, 0.0, 0.0), |acc, c| {
            acc + (c.2 - *v).cross(c.3 - *v)
        });
        if turn.dot(outward) < 0.0 {
            chain.reverse();
            for c in &mut chain {
                c.1 = !c.1;
            }
        }
        let sphere = Sphere::create(*v, t)
            .map_err(|_| FeatureError::InternalValidation("a skin sphere failed"))?;
        let uses: Vec<(cw_topology::EdgeId, bool)> = chain.iter().map(|c| (c.0, c.1)).collect();
        b.face(skin, Surface::Sphere(sphere), &[uses])?;
    }
    // The cavity: the sharp inward offset as a void.
    let inner = offset_polyhedron(faces, |_| -inside)?;
    let void = b.shell(true, true)?;
    for f in &inner {
        let r = f.reversed();
        let pts: Vec<Point3> = r.loops[0].iter().map(|(p, _)| *p).collect();
        let mut uses = Vec::new();
        for k in 0..pts.len() {
            let (p, q) = (pts[k], pts[(k + 1) % pts.len()]);
            let e = match find_line(q, p, &line_edge) {
                Some(e) => (e, false),
                None => {
                    let e = b.line(p, q)?;
                    line_edge.push(((p, q), e));
                    (e, true)
                }
            };
            uses.push(e);
        }
        let plane = Plane::create(pts[0], r.normal)
            .map_err(|_| FeatureError::InternalValidation("a cavity plane failed"))?;
        b.face(void, Surface::Plane(plane), &[uses])?;
    }
    let skin_faces = faces.len() + arcs.len() / 2 + corners.len();
    let count = skin_faces + inner.len();
    let area: f64 = faces
        .iter()
        .map(|f| {
            let mut a = newell(&f.loops[0]).length() * 0.5;
            for h in &f.loops[1..] {
                a -= newell(h).length() * 0.5;
            }
            a
        })
        .sum();
    let body_volume: f64 = faces_volume(
        &faces
            .iter()
            .map(|f| PlanarFace::polygon(f.normal, f.loops.clone()))
            .collect::<Vec<_>>(),
    );
    let skin_volume = body_volume
        + area * t
        + mean_curvature * t * t
        + 4.0 / 3.0 * std::f64::consts::PI * t * t * t;
    let volume = skin_volume - faces_volume(&inner);
    Ok((b.finish()?, count, Some(volume)))
}

/// The face offset of a curved body: every face surface moved along its
/// outward normal.
fn offset_surface(surface: &Surface, d: f64) -> Result<Surface, FeatureError> {
    use cw_geom::{Cone, Cylinder, Plane, Sphere, Torus};
    let collapse = || FeatureError::RequestFailed("the shell thickness collapses a face");
    let failed = || FeatureError::RequestFailed("a shell face offset failed");
    Ok(match surface {
        Surface::Plane(p) => Surface::Plane(
            Plane::create(p.origin() + p.normal() * d, p.normal()).map_err(|_| failed())?,
        ),
        Surface::Cylinder(c) => {
            let r = c.radius() + d;
            if r <= POINT_TOL {
                return Err(collapse());
            }
            Surface::Cylinder(Cylinder::create(c.origin(), c.axis(), r).map_err(|_| failed())?)
        }
        Surface::Cone(c) => {
            let h = c.half_angle();
            let r = c.radius() + d / h.cos();
            if r < 0.0 {
                return Err(collapse());
            }
            Surface::Cone(Cone::create(c.origin(), c.axis(), r, h).map_err(|_| failed())?)
        }
        Surface::Sphere(s) => {
            let r = s.radius() + d;
            if r <= POINT_TOL {
                return Err(collapse());
            }
            Surface::Sphere(Sphere::create(s.origin(), r).map_err(|_| failed())?)
        }
        Surface::Torus(t) => {
            let r = t.minor_radius() + d;
            if r <= POINT_TOL {
                return Err(collapse());
            }
            Surface::Torus(
                Torus::create(t.origin(), t.axis(), t.major_radius(), r).map_err(|_| failed())?,
            )
        }
        _ => {
            return Err(FeatureError::RequestFailed(
                "the shell does not offset this kind of face",
            ));
        }
    })
}

/// The signed distance of `p` from an analytic surface (positive on the
/// side its normal points to).
fn surface_distance(surface: &Surface, p: Point3) -> f64 {
    let radial = |origin: Point3, axis: Vector3| {
        let v = p - origin;
        let z = v.dot(axis);
        ((v - axis * z).length(), z)
    };
    match surface {
        Surface::Plane(s) => s.normal().dot(p - s.origin()),
        Surface::Cylinder(c) => radial(c.origin(), c.axis()).0 - c.radius(),
        Surface::Cone(c) => {
            let (rho, z) = radial(c.origin(), c.axis());
            let h = c.half_angle();
            (rho - (c.radius() + z * h.tan())) * h.cos()
        }
        Surface::Sphere(s) => (p - s.origin()).length() - s.radius(),
        Surface::Torus(t) => {
            let (rho, z) = radial(t.origin(), t.axis());
            ((rho - t.major_radius()).powi(2) + z * z).sqrt() - t.minor_radius()
        }
        _ => f64::NAN,
    }
}

/// The point nearest `seed` on every surface of `surfaces` (Gauss-Newton
/// with the minimum-norm step).
fn surfaces_point(surfaces: &[&Surface], seed: Point3) -> Option<Point3> {
    let mut x = seed;
    let h = 1e-7;
    for _ in 0..80 {
        let mut jtj = [[1e-14; 3]; 3];
        let mut jtr = [0.0; 3];
        let mut worst: f64 = 0.0;
        for s in surfaces {
            let f = surface_distance(s, x);
            if !f.is_finite() {
                return None;
            }
            worst = worst.max(f.abs());
            let g = [
                (surface_distance(s, x + Vector3::new(h, 0.0, 0.0))
                    - surface_distance(s, x - Vector3::new(h, 0.0, 0.0)))
                    / (2.0 * h),
                (surface_distance(s, x + Vector3::new(0.0, h, 0.0))
                    - surface_distance(s, x - Vector3::new(0.0, h, 0.0)))
                    / (2.0 * h),
                (surface_distance(s, x + Vector3::new(0.0, 0.0, h))
                    - surface_distance(s, x - Vector3::new(0.0, 0.0, h)))
                    / (2.0 * h),
            ];
            for r in 0..3 {
                for c in 0..3 {
                    jtj[r][c] += g[r] * g[c];
                }
                jtr[r] += g[r] * f;
            }
        }
        if worst <= 1e-12 {
            return Some(x);
        }
        let d = solve3(jtj, jtr)?;
        x -= Vector3::new(d[0], d[1], d[2]);
    }
    surfaces
        .iter()
        .all(|s| surface_distance(s, x).abs() <= 1e-8)
        .then_some(x)
}

/// A body copy with every face moved by `offset(face)`: the vertices move to
/// the meeting points of their faces' moved surfaces, the edges are rebuilt
/// on them (lines stay lines; circles and arcs keep their axis), into the
/// builder. Returns the new face surfaces and the edge map.
struct OffsetCopy {
    surfaces: Vec<Surface>,
    edges: Vec<cw_topology::EdgeId>,
}

fn offset_copy(
    b: &mut crate::brep_build::BodyBuilder,
    topo: &Topology,
    offset: &dyn Fn(FaceId) -> f64,
) -> Result<OffsetCopy, FeatureError> {
    use crate::brep_build::{arc_curve, arc_curve_full, line_curve};
    use cw_geom::Curve3D;
    let parts = topo.parts();
    let mut surfaces = Vec::with_capacity(parts.faces.len());
    for (i, f) in parts.faces.iter().enumerate() {
        let id = FaceId::new(u32::try_from(i).map_err(|_| {
            FeatureError::InternalValidation("the face arena is past the id range")
        })?);
        surfaces.push(offset_surface(&f.surface, offset(id))?);
    }
    // The faces around each vertex.
    let mut incident: Vec<Vec<usize>> = vec![Vec::new(); parts.vertices.len()];
    for (ci, c) in parts.coedges.iter().enumerate() {
        let _ = ci;
        let Some(e) = parts.edges.get(c.edge.index() as usize) else {
            continue;
        };
        let Some(l) = c
            .in_loop()
            .and_then(|l| parts.loops.get(l.index() as usize))
        else {
            continue;
        };
        let f = l.face.index() as usize;
        for v in [e.start, e.end] {
            let list = &mut incident[v.index() as usize];
            if !list.contains(&f) {
                list.push(f);
            }
        }
    }
    let topology_change =
        || FeatureError::RequestFailed("the shell offset changes the body's topology at a vertex");
    let mut points = Vec::with_capacity(parts.vertices.len());
    for (vi, v) in parts.vertices.iter().enumerate() {
        let list: Vec<&Surface> = incident[vi].iter().map(|&f| &surfaces[f]).collect();
        let p = if list.is_empty() {
            v.point
        } else {
            surfaces_point(&list, v.point).ok_or_else(topology_change)?
        };
        points.push(p);
    }
    let mut edges = Vec::with_capacity(parts.edges.len());
    for e in &parts.edges {
        let (a, z) = (
            points[e.start.index() as usize],
            points[e.end.index() as usize],
        );
        let Some(source) = &e.curve else {
            // A degenerate edge stays degenerate at its offset vertex.
            let v = b.vertex(a);
            edges.push(b.degenerate_edge(v)?);
            continue;
        };
        let curve = match source {
            Curve3D::Line(l) if e.start == e.end => {
                let dir = l.end_point() - l.start_point();
                line_curve(a, a + dir)?
            }
            Curve3D::Line(_) => line_curve(a, z)?,
            Curve3D::Circle(c) => {
                let n = c.normal();
                let center = c.center() + n * (a - c.center()).dot(n);
                arc_curve_full(center, n, a)?
            }
            Curve3D::Arc(c) => {
                let n = c.normal();
                let center = c.center() + n * (a - c.center()).dot(n);
                arc_curve(center, n, a, z)?
            }
            _ => {
                return Err(FeatureError::RequestFailed(
                    "the shell does not offset this kind of edge",
                ));
            }
        };
        let (va, vz) = (b.vertex(a), b.vertex(z));
        edges.push(b.edge(curve, va, vz)?);
    }
    Ok(OffsetCopy { surfaces, edges })
}

/// The loops of a face as oriented edge uses through an edge map.
fn mapped_loops(
    topo: &Topology,
    face: FaceId,
    edges: &[cw_topology::EdgeId],
    reverse: bool,
) -> Vec<Vec<(cw_topology::EdgeId, bool)>> {
    topo.face_loops(face)
        .iter()
        .map(|&l| {
            let mut uses: Vec<(cw_topology::EdgeId, bool)> = topo
                .loop_coedges(l)
                .iter()
                .filter_map(|&c| topo.coedge(c))
                .map(|c| (edges[c.edge.index() as usize], c.forward != reverse))
                .collect();
            if reverse {
                uses.reverse();
            }
            uses
        })
        .collect()
}

/// Shells a body with curved faces: skin and cavity are face offsets of the
/// body with its topology kept; a closed shell keeps the cavity as a void,
/// an open one joins them through a rim on every removed face (removed
/// faces must not touch each other).
fn shell_curved(
    topo: &Topology,
    removed: &BTreeSet<FaceId>,
    inside: f64,
    outside: f64,
    shell_type: ShellTypes,
) -> Result<BodyResults, FeatureError> {
    use crate::brep_build::BodyBuilder;
    if shell_type == ShellTypes::RoundedOffsetShellType && outside > 0.0 {
        return Err(FeatureError::RequestFailed(
            "a rounded outward shell needs a closed convex planar body",
        ));
    }
    let face_count = topo.parts().faces.len();
    for &f in removed {
        for &l in topo.face_loops(f) {
            for &c in topo.loop_coedges(l) {
                let Some(edge) = topo.coedge(c).map(|c| c.edge) else {
                    continue;
                };
                if topo
                    .edge_faces(edge)
                    .iter()
                    .any(|g| *g != f && removed.contains(g))
                {
                    return Err(FeatureError::RequestFailed(
                        "removed faces that touch each other on a curved body are refused",
                    ));
                }
            }
        }
    }
    let mut b = BodyBuilder::new()?;
    let outer = offset_copy(&mut b, topo, &|f| {
        if removed.contains(&f) { 0.0 } else { outside }
    })?;
    let inner = offset_copy(&mut b, topo, &|f| {
        if removed.contains(&f) { 0.0 } else { -inside }
    })?;
    let ids = (0..face_count).map(|i| FaceId::new(i as u32));
    let mut count = 0;
    if removed.is_empty() {
        let skin = b.shell(true, false)?;
        for f in ids.clone() {
            b.face(
                skin,
                outer.surfaces[f.index() as usize].clone(),
                &mapped_loops(topo, f, &outer.edges, false),
            )?;
            count += 1;
        }
        let void = b.shell(true, true)?;
        for f in ids {
            b.face(
                void,
                inner.surfaces[f.index() as usize].clone(),
                &mapped_loops(topo, f, &inner.edges, true),
            )?;
            count += 1;
        }
    } else {
        let shell = b.shell(true, false)?;
        for f in ids {
            let i = f.index() as usize;
            if removed.contains(&f) {
                let mut loops = mapped_loops(topo, f, &outer.edges, false);
                loops.extend(mapped_loops(topo, f, &inner.edges, true));
                b.face(shell, outer.surfaces[i].clone(), &loops)?;
                count += 1;
            } else {
                b.face(
                    shell,
                    outer.surfaces[i].clone(),
                    &mapped_loops(topo, f, &outer.edges, false),
                )?;
                b.face(
                    shell,
                    inner.surfaces[i].clone(),
                    &mapped_loops(topo, f, &inner.edges, true),
                )?;
                count += 2;
            }
        }
    }
    Ok(vec![(b.finish()?, count, None)])
}

/// Shells one body with its removed faces.
fn shell_body(
    comp: &Component,
    body: BodyId,
    removed: &BTreeSet<FaceId>,
    inside: f64,
    outside: f64,
    shell_type: ShellTypes,
) -> Result<BodyResults, FeatureError> {
    let geometry = comp
        .body_geometry(body)
        .ok_or(FeatureError::RequestFailed("a shell body has no geometry"))?;
    let topo = geometry.topology();
    match poly_faces(topo, geometry.body_id()) {
        Some(faces) => {
            if removed.iter().any(|r| !faces.iter().any(|f| f.id == *r)) {
                return Err(FeatureError::InvalidArgument("inputEntities"));
            }
            shell_polyhedron(&faces, removed, inside, outside, shell_type)
        }
        None => shell_curved(topo, removed, inside, outside, shell_type),
    }
}

/// Shells the sorted input with evaluated thicknesses. A side at or below
/// [`ZERO_THICKNESS`] does not offset; both such sides fail (code 3).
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
    let inside = if inside <= ZERO_THICKNESS {
        0.0
    } else {
        inside
    };
    let outside = if outside <= ZERO_THICKNESS {
        0.0
    } else {
        outside
    };
    if inside == 0.0 && outside == 0.0 {
        return Err(FeatureError::RequestFailed(
            "both shell thicknesses are zero",
        ));
    }
    // Bodies by identity: the faces of a partly selected body win over the
    // same body selected directly; a promoted or directly selected body
    // without face entries is shelled closed.
    let mut jobs: BTreeMap<BodyId, BTreeSet<FaceId>> = BTreeMap::new();
    for b in sorted.promoted_bodies.iter().chain(&sorted.direct_bodies) {
        jobs.entry(*b).or_default();
    }
    for (b, faces) in &sorted.faces {
        jobs.insert(*b, faces.iter().copied().collect());
    }
    if jobs.is_empty() {
        return Err(FeatureError::RequestFailed("the shell has no input"));
    }
    let mut bodies = Vec::new();
    for (body, removed) in jobs {
        for (k, (topology, faces, volume)) in
            shell_body(comp, body, &removed, inside, outside, shell_type)?
                .into_iter()
                .enumerate()
        {
            bodies.push(ShelledBody {
                body,
                split_off: k > 0,
                topology,
                faces,
                volume,
            });
        }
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
/// Code 3 for an offset that collapses a face or changes the topology at a
/// vertex, two zero thicknesses, a rounded offset this layer refuses, or a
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
    comp.check_body_inputs(&entity_bodies(&input.input_entities))?;
    comp.check_occurrence_inputs(&input.creation_occurrence)?;
    let inside = input_value(comp, input.inside_thickness.as_ref())?;
    let outside = input_value(comp, input.outside_thickness.as_ref())?;
    // The stored removed-face set is the tangent-expanded one.
    let entities = if input.is_tangent_chain {
        expand_tangent_faces(comp, &input.input_entities)
    } else {
        input.input_entities.clone()
    };
    let sorted = sort_shell_input(comp, &entities);
    compute_sorted(comp, &sorted, inside, outside, input.shell_type)?;
    if !comp.is_parametric_component() {
        return Ok(comp.add_feature_without_timeline(FeatureClass::Shell, &[]));
    }
    let id = comp.add_feature_with_roles(FeatureClass::Shell, &[]);
    // A side gets a parameter only when its value is above the zero limit.
    let inside = input
        .inside_thickness
        .as_ref()
        .filter(|_| inside > ZERO_THICKNESS)
        .map(|v| comp.allocate_value_param(INNER_ROLE, v));
    let outside = input
        .outside_thickness
        .as_ref()
        .filter(|_| outside > ZERO_THICKNESS)
        .map(|v| comp.allocate_value_param(OUTER_ROLE, v));
    comp.set_sketch_driven_state(
        id,
        SketchDrivenState::Shell(ShellState {
            input_entities: entities,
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
    /// 3, then the roll-back gate; a direct feature reports false. A face
    /// together with its own body is accepted (the face wins: the body is
    /// shelled open through it). The stored face set is tangent-expanded when
    /// the chain flag is set.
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
        if comp.shell_state(feature).is_none() {
            return Ok(false);
        }
        comp.check_body_inputs(&entity_bodies(&entities))?;
        let entities = if is_tangent_chain {
            expand_tangent_faces(comp, &entities)
        } else {
            entities
        };
        if let Some(state) = comp.shell_state_mut(feature) {
            state.input_entities = entities;
            state.is_tangent_chain = is_tangent_chain;
        }
        Ok(true)
    }

    /// `setThicknesses(inside, outside)` (gated): two nulls → code 3 before
    /// anything changes; then the gate. A null side, or a side at or below
    /// [`ZERO_THICKNESS`], loses its parameter; a side above it gets (or
    /// rewrites) one.
    ///
    /// # Errors
    /// Code 3 for two nulls or a feature that cannot be edited; code 6 for a
    /// thickness that does not evaluate.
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
        let keep =
            |comp: &Component, v: Option<ValueInput>| -> Result<Option<ValueInput>, FeatureError> {
                match v {
                    Some(v) if input_value(comp, Some(&v))? > ZERO_THICKNESS => Ok(Some(v)),
                    _ => Ok(None),
                }
            };
        let inside = keep(comp, inside)?;
        let outside = keep(comp, outside)?;
        let mut apply = |old: Option<ParamId>, value: Option<ValueInput>, role: &'static str| match (
            old, value,
        ) {
            (Some(pid), Some(v)) => {
                comp.write_value(pid, &v);
                Some(pid)
            }
            (None, Some(v)) => Some(comp.allocate_value_param(role, &v)),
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
        assert!((computed.bodies[0].volume.unwrap() - 11.264).abs() < 1e-9);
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
        assert!((computed.bodies[0].volume.unwrap() - 11.264).abs() < 1e-9);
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
        assert!((slab.volume.unwrap() - 3.2).abs() < 1e-9);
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
        assert!((computed.bodies[0].volume.unwrap() - 8.672).abs() < 1e-9);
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
            assert!(
                (compute_shell(&comp, id).unwrap().bodies[0].volume.unwrap() - volume).abs() < 1e-9
            );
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
    fn a_face_with_its_own_body_opens_the_body_through_the_face() {
        let mut comp = Component::new();
        let body = box_body(&mut comp);
        let top = faces_with_normals(&comp, body)
            .into_iter()
            .find(|(_, n)| n.z > 0.5)
            .unwrap()
            .0;
        let both = vec![
            ShellInputEntity::Face { body, face: top },
            ShellInputEntity::Body(body),
        ];
        assert!(face_with_owner(&both));
        let id = shell(&mut comp, both.clone(), Some(0.2), None).unwrap();
        let computed = compute_shell(&comp, id).unwrap();
        assert_eq!(computed.bodies.len(), 1);
        // Open through the top: 4·4·2 − 3.6·3.6·1.8.
        assert!((computed.bodies[0].volume.unwrap() - 8.672).abs() < 1e-9);
        let closed = shell(
            &mut comp,
            vec![ShellInputEntity::Body(body)],
            Some(0.2),
            None,
        )
        .unwrap();
        comp.roll_to(closed).unwrap();
        assert!(
            ShellFeature::set_input_entities(&mut comp, closed, Some(both.clone()), false).unwrap()
        );
        assert_eq!(
            ShellFeature::new(&comp, closed).input_entities(),
            both.as_slice()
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
        assert!(
            (compute_shell(&comp, id).unwrap().bodies[0].volume.unwrap() - 14.464).abs() < 1e-9
        );
        // Rounded outward on a closed convex body: the skin is the true
        // distance offset (6 planes, 12 cylinders, 8 sphere corners) over a
        // sharp cavity; rounded inward equals sharp.
        ShellFeature::set_shell_type(&mut comp, id, 1).unwrap();
        let rounded = compute_shell(&comp, id).unwrap();
        assert_eq!(rounded.bodies[0].faces, 26 + 6);
        let pi = std::f64::consts::PI;
        let expected = 64.0 * 0.2 + 40.0 * pi / 4.0 * 0.04 + 4.0 / 3.0 * pi * 0.008;
        assert!((rounded.bodies[0].volume.unwrap() - expected).abs() < 1e-9);
        assert!(ShellFeature::set_thicknesses(&mut comp, id, r(0.2), None).unwrap());
        assert!(
            (compute_shell(&comp, id).unwrap().bodies[0].volume.unwrap() - 11.264).abs() < 1e-9
        );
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
