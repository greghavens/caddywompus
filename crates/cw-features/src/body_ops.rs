//! `body_ops.rs`: the body-level operations the body-editing computes share
//! (combine, split, mirror, the patterns, delete face, unstitch and the
//! surface utilities).
//!
//! - [`boolean`]: the Boolean of two registered bodies through the kernel's
//!   Boolean operation (planar bodies and prismatic cylinders).
//! - [`keep_faces`]: a body holding a chosen set of another body's faces;
//!   the edges and vertices no kept face uses are dropped, and so are the
//!   shells and lumps left without faces, so the result counts exactly the
//!   entities its faces bound.
//! - [`lumps`]: one body per lump (a result in disconnected pieces becomes
//!   several bodies).
//! - [`measure`]: the volume, area, centre and extent the computes report.

use cw_brep::{BRepBody, BooleanType, TemporaryBRepManager};
use cw_math::{Matrix4, Point3, Vector3};
use cw_topology::{
    BodyId, CoEdgeId, CoEdgeOwner, EdgeId, FaceId, FaceSides, LoopId, LumpId, ShellId, Topology,
    TopologyParts, VertexId,
};

use crate::component::Component;
use crate::error::FeatureError;

/// The relative accuracy of the volume integrals the computes report.
const MASS_ACCURACY: f64 = 1e-9;

/// The measured shape of a body.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BodyMeasure {
    /// Whether every shell is closed (a solid).
    pub is_solid: bool,
    /// The enclosed volume (cm³); 0 for a sheet.
    pub volume: f64,
    /// The surface area (cm²).
    pub area: f64,
    /// The face count.
    pub faces: usize,
    /// The edge count.
    pub edges: usize,
    /// The vertex count.
    pub vertices: usize,
    /// The lump count.
    pub lumps: usize,
}

/// Whether every shell of the body is closed and the body has faces.
#[must_use]
pub fn is_solid_body(body: &BRepBody) -> bool {
    let parts = body.topology().parts();
    !parts.faces.is_empty() && parts.shells.iter().all(|s| s.closed || s.faces.is_empty())
}

/// The volume, area and entity counts of a body.
///
/// # Errors
/// Code 2 when the kernel cannot integrate the body.
pub fn measure(body: &BRepBody) -> Result<BodyMeasure, FeatureError> {
    let parts = body.topology().parts();
    let is_solid = is_solid_body(body);
    let volume = if is_solid {
        body.volume(MASS_ACCURACY)
            .map_err(|_| FeatureError::InternalValidation("the body volume cannot be computed"))?
    } else {
        0.0
    };
    let area = body
        .area()
        .map_err(|_| FeatureError::InternalValidation("the body area cannot be computed"))?;
    Ok(BodyMeasure {
        is_solid,
        volume,
        area,
        faces: parts.faces.len(),
        edges: parts.edges.len(),
        vertices: parts.vertices.len(),
        lumps: parts.lumps.len(),
    })
}

/// The Boolean of `target` with `tool` through the kernel's Boolean
/// operation; `None` when nothing is left.
///
/// # Errors
/// Code 2 when the operands are outside the kernel engines' classes.
pub fn boolean(
    target: &BRepBody,
    tool: &BRepBody,
    op: BooleanType,
) -> Result<Option<BRepBody>, FeatureError> {
    let mut result = target.clone();
    result.set_is_temporary(true);
    TemporaryBRepManager::get()
        .boolean_operation(Some(&mut result), Some(tool), op.to_raw())
        .map_err(|_| FeatureError::InternalValidation("the Boolean cannot be computed"))?;
    if result.topology().parts().faces.is_empty() {
        return Ok(None);
    }
    Ok(Some(compact(result)))
}

/// A copy of `body` transformed by `matrix` (a rigid motion or a
/// reflection).
///
/// # Errors
/// Code 2 when the kernel refuses the transform.
pub fn transformed(body: &BRepBody, matrix: Matrix4) -> Result<BRepBody, FeatureError> {
    let mut out = body.clone();
    out.set_is_transient(true);
    TemporaryBRepManager::get()
        .transform(Some(&mut out), Some(matrix))
        .map_err(|_| FeatureError::InternalValidation("the body cannot be transformed"))?;
    Ok(out)
}

/// A body holding the faces `keep` of `body` (face handles of `body`), in
/// their shells and lumps. With `open` every kept shell becomes an open
/// sheet (its faces material on neither side). Unused edges and vertices,
/// and shells and lumps left without faces, are dropped.
#[must_use]
pub fn keep_faces(body: &BRepBody, keep: &[FaceId], open: bool) -> BRepBody {
    let mut out = body.clone();
    let remove: Vec<FaceId> = body
        .faces()
        .into_iter()
        .filter(|f| !keep.contains(f))
        .collect();
    if !remove.is_empty() {
        out.remove_faces(&remove);
    }
    if open {
        let parts = out.topology_mut().parts_mut();
        for shell in &mut parts.shells {
            shell.closed = false;
            shell.void = false;
        }
        for face in &mut parts.faces {
            face.sides = FaceSides::Sheet;
        }
    }
    compact(out)
}

/// Drops the edges and vertices no co-edge uses, and the shells and lumps
/// without faces or wires, keeping the face slots (and so the face handles)
/// of `body`.
#[must_use]
pub fn compact(mut body: BRepBody) -> BRepBody {
    let old = body.topology().parts().clone();
    // Shells and lumps that still hold something.
    let shell_live: Vec<bool> = old
        .shells
        .iter()
        .map(|s| !s.faces.is_empty() || !s.wires.is_empty())
        .collect();
    let mut shell_map = vec![None; old.shells.len()];
    let mut lump_map = vec![None; old.lumps.len()];
    let mut parts = TopologyParts::default();
    for (li, lump) in old.lumps.iter().enumerate() {
        let shells: Vec<usize> = lump
            .shells
            .iter()
            .map(|s| s.index() as usize)
            .filter(|s| shell_live.get(*s).copied().unwrap_or(false))
            .collect();
        if shells.is_empty() {
            continue;
        }
        let new_lump = LumpId::new(parts.lumps.len() as u32);
        lump_map[li] = Some(new_lump);
        let mut kept = lump.clone();
        kept.shells = Vec::new();
        for s in shells {
            let new_shell = ShellId::new(parts.shells.len() as u32);
            shell_map[s] = Some(new_shell);
            kept.shells.push(new_shell);
            let mut shell = old.shells[s].clone();
            shell.lump = new_lump;
            parts.shells.push(shell);
        }
        parts.lumps.push(kept);
    }
    for body_entity in &old.bodies {
        let mut kept = body_entity.clone();
        kept.lumps = body_entity
            .lumps
            .iter()
            .filter_map(|l| lump_map.get(l.index() as usize).copied().flatten())
            .collect();
        parts.bodies.push(kept);
    }
    // Faces keep their slots; their shells are renumbered.
    parts.faces = old.faces.clone();
    for face in &mut parts.faces {
        if let Some(Some(s)) = shell_map.get(face.shell.index() as usize) {
            face.shell = *s;
        }
    }
    parts.loops = old.loops.clone();
    parts.coedges = old.coedges.clone();
    parts.wires = old.wires.clone();
    // Edges used by a co-edge, and vertices used by a kept edge.
    let mut edge_used = vec![false; old.edges.len()];
    for c in &old.coedges {
        if let Some(u) = edge_used.get_mut(c.edge.index() as usize) {
            *u = true;
        }
    }
    let mut edge_map = vec![None; old.edges.len()];
    let mut vertex_map = vec![None; old.vertices.len()];
    for (ei, edge) in old.edges.iter().enumerate() {
        if !edge_used[ei] {
            continue;
        }
        edge_map[ei] = Some(EdgeId::new(parts.edges.len() as u32));
        for v in [edge.start, edge.end] {
            let vi = v.index() as usize;
            if vertex_map[vi].is_none() {
                vertex_map[vi] = Some(VertexId::new(parts.vertices.len() as u32));
                parts.vertices.push(old.vertices[vi].clone());
            }
        }
        let mut kept = edge.clone();
        kept.start = vertex_map[edge.start.index() as usize].unwrap_or(edge.start);
        kept.end = vertex_map[edge.end.index() as usize].unwrap_or(edge.end);
        parts.edges.push(kept);
    }
    for c in &mut parts.coedges {
        if let Some(Some(e)) = edge_map.get(c.edge.index() as usize) {
            c.edge = *e;
        }
    }
    for edge in &mut parts.edges {
        // The stored first co-edge keeps its slot (co-edges are not renumbered).
        let _ = edge.coedge;
    }
    for v in &mut parts.vertices {
        v.edges = v
            .edges
            .iter()
            .filter_map(|e| edge_map.get(e.index() as usize).copied().flatten())
            .collect();
    }
    for wire in &mut parts.wires {
        if let cw_topology::WireOwner::Shell(s) = wire.owner
            && let Some(Some(n)) = shell_map.get(s.index() as usize)
        {
            wire.owner = cw_topology::WireOwner::Shell(*n);
        }
    }
    let mut topo = Topology::from_parts(parts);
    topo.rebuild_index();
    *body.topology_mut() = topo;
    body
}

/// One body per lump of `body`, in lump order.
#[must_use]
pub fn lumps(body: &BRepBody) -> Vec<BRepBody> {
    let topo = body.topology();
    let lump_count = topo.parts().lumps.len();
    if lump_count <= 1 {
        return vec![body.clone()];
    }
    let handles = body.faces();
    (0..lump_count)
        .map(|li| {
            let lump = LumpId::new(li as u32);
            let keep: Vec<FaceId> = handles
                .iter()
                .copied()
                .filter(|h| {
                    body.face_slot(*h)
                        .and_then(|slot| topo.face(slot))
                        .and_then(|f| topo.shell(f.shell))
                        .is_some_and(|s| s.lump == lump)
                })
                .collect();
            keep_faces(body, &keep, false)
        })
        .collect()
}

/// The faces of `body` (handles) grouped into edge-connected components, in
/// order of their first face.
#[must_use]
pub fn connected_face_groups(body: &BRepBody, faces: &[FaceId]) -> Vec<Vec<FaceId>> {
    let topo = body.topology();
    let edges_of = |h: FaceId| -> Vec<EdgeId> {
        let Some(slot) = body.face_slot(h) else {
            return Vec::new();
        };
        topo.face_loops(slot)
            .iter()
            .flat_map(|l: &LoopId| topo.loop_coedges(*l).to_vec())
            .filter_map(|c: CoEdgeId| topo.coedge(c).map(|c| c.edge))
            .collect()
    };
    let mut groups: Vec<Vec<FaceId>> = Vec::new();
    let mut group_edges: Vec<Vec<EdgeId>> = Vec::new();
    for &f in faces {
        let edges = edges_of(f);
        let touching: Vec<usize> = group_edges
            .iter()
            .enumerate()
            .filter(|(_, ge)| edges.iter().any(|e| ge.contains(e)))
            .map(|(i, _)| i)
            .collect();
        match touching.first() {
            None => {
                groups.push(vec![f]);
                group_edges.push(edges);
            }
            Some(&first) => {
                groups[first].push(f);
                group_edges[first].extend(edges);
                for &other in touching.iter().skip(1).rev() {
                    let g = groups.remove(other);
                    let e = group_edges.remove(other);
                    groups[first].extend(g);
                    group_edges[first].extend(e);
                }
            }
        }
    }
    groups
}

/// The co-edge owner loop of a co-edge, when it lies in a loop.
#[must_use]
pub fn coedge_loop(topo: &Topology, coedge: CoEdgeId) -> Option<LoopId> {
    match topo.coedge(coedge)?.owner {
        CoEdgeOwner::Loop(l) => Some(l),
        CoEdgeOwner::Wire(_) => None,
    }
}

/// The centre of the axis-aligned extent of a body.
#[must_use]
pub fn extent_center(body: &BRepBody) -> Point3 {
    let b = crate::body_ops::extent(body);
    Point3::new(
        0.5 * (b.0.x + b.1.x),
        0.5 * (b.0.y + b.1.y),
        0.5 * (b.0.z + b.1.z),
    )
}

/// The axis-aligned extent of a body's vertices and faces (min, max).
#[must_use]
pub fn extent(body: &BRepBody) -> (Point3, Point3) {
    let b = body.exact_extent();
    (b.min, b.max)
}

impl Component {
    /// A body id no registered body uses: one past the highest registered
    /// id.
    #[must_use]
    pub fn allocate_body_id(&self) -> BodyId {
        let next = self
            .registered_bodies()
            .map(|b| b.index() + 1)
            .max()
            .unwrap_or(0);
        BodyId::new(next)
    }
}

/// What a body-editing compute leaves behind: the result bodies (an
/// existing body keeps its id; a fresh body has none yet) and the bodies it
/// consumes.
#[derive(Clone, Debug, Default)]
pub(crate) struct BodyOutcome {
    /// The result bodies in result order, with the id they keep.
    pub bodies: Vec<(Option<BodyId>, BRepBody)>,
    /// The bodies the feature consumes (they stop resolving).
    pub removed: Vec<BodyId>,
    /// Whether the results go to a new component.
    pub new_component: bool,
}

/// The area of every face of a body, by face handle.
#[must_use]
pub fn face_areas(body: &BRepBody) -> Vec<(FaceId, f64)> {
    use cw_math::eval::SurfaceEvaluator;
    body.faces()
        .into_iter()
        .filter_map(|f| {
            let area = body.face_evaluator(f)?.area().ok()?;
            Some((f, area))
        })
        .collect()
}

/// Applies an outcome to the component: the consumed bodies are
/// unregistered, every result body is registered (a fresh one under a new
/// id), the result list and the new component are recorded, and the
/// feature's compute result is stored with `health` and `message`. Returns
/// the result body ids in result order.
///
/// # Errors
/// Code 2 when a result body cannot be measured.
pub(crate) fn apply_outcome(
    comp: &mut Component,
    feature: crate::feature::FeatureId,
    outcome: BodyOutcome,
    health: crate::feature::FeatureHealthState,
    message: String,
) -> Result<Vec<BodyId>, FeatureError> {
    let mut volume = 0.0;
    for (_, body) in &outcome.bodies {
        volume += measure(body)?.volume;
    }
    let first = outcome.bodies.first().map(|(_, b)| b.clone());
    let new_component = outcome.new_component;
    let ids = apply_bodies(comp, outcome);
    if new_component {
        let occurrence = comp.allocate_occurrence();
        comp.set_new_component_result(feature, occurrence, ids.clone());
    }
    comp.set_result_bodies(feature, ids.clone());
    comp.store_computed(
        feature,
        crate::compute::Computed {
            volume,
            radii: Vec::new(),
            start_faces: Vec::new(),
            end_faces: Vec::new(),
            side_faces: Vec::new(),
            face_areas: first.as_ref().map(face_areas).unwrap_or_default(),
            topology: first.map(|b| b.topology().clone()),
        },
        health,
        message,
    );
    Ok(ids)
}

/// Applies the bodies of an outcome alone (a direct design's compute, which
/// has no feature to record them on): the consumed bodies are unregistered
/// and every result body is registered, a fresh one under a new id.
/// Returns the result body ids in result order.
pub(crate) fn apply_bodies(comp: &mut Component, outcome: BodyOutcome) -> Vec<BodyId> {
    // Fresh ids are allocated before the consumed bodies go, so an id is
    // never reused.
    let mut ids = Vec::with_capacity(outcome.bodies.len());
    for (id, body) in outcome.bodies {
        let id = id.unwrap_or_else(|| comp.allocate_body_id());
        comp.register_body_geometry(id, body);
        ids.push(id);
    }
    for body in &outcome.removed {
        if !ids.contains(body) {
            comp.unregister_body(*body);
        }
    }
    ids
}

/// The geometry a body-editing feature read at its timeline position: the
/// input bodies as they were before it ran, so an edit made with the marker
/// before the feature recomputes from the same inputs.
#[derive(Clone, Debug, Default)]
pub struct InputSnapshot {
    bodies: Vec<(BodyId, BRepBody)>,
}

impl InputSnapshot {
    /// Captures the registered geometry of `bodies` (bodies without geometry
    /// are skipped).
    #[must_use]
    pub(crate) fn capture(comp: &Component, bodies: &[BodyId]) -> Self {
        let mut out = Vec::new();
        for b in bodies {
            if out.iter().any(|(id, _)| id == b) {
                continue;
            }
            if let Some(g) = comp.body_geometry(*b) {
                out.push((*b, g.clone()));
            }
        }
        Self { bodies: out }
    }

    /// Captures every body that resolves with geometry, in id order.
    pub(crate) fn capture_all(comp: &Component) -> Self {
        Self {
            bodies: comp
                .resolved_body_geometries()
                .into_iter()
                .map(|(id, b)| (id, b.clone()))
                .collect(),
        }
    }

    /// The captured bodies, in capture order.
    #[must_use]
    pub fn bodies(&self) -> &[(BodyId, BRepBody)] {
        &self.bodies
    }

    /// The captured geometry of a body.
    #[must_use]
    pub fn body(&self, id: BodyId) -> Option<&BRepBody> {
        self.bodies.iter().find(|(b, _)| *b == id).map(|(_, g)| g)
    }

    /// Whether nothing was captured.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.bodies.is_empty()
    }

    /// Puts the captured bodies back as they were, and unregisters the
    /// bodies the feature's previous result created (those not among the
    /// captured inputs).
    pub(crate) fn restore(&self, comp: &mut Component, feature: crate::feature::FeatureId) {
        let created: Vec<BodyId> = comp
            .result_bodies(feature)
            .iter()
            .copied()
            .filter(|b| self.body(*b).is_none())
            .collect();
        for b in created {
            comp.unregister_body(b);
        }
        let placed: Vec<BodyId> = comp
            .new_component_result(feature)
            .map(|(_, bodies)| bodies.to_vec())
            .unwrap_or_default();
        for b in placed {
            if self.body(b).is_none() {
                comp.unregister_body(b);
            }
        }
        for (id, body) in &self.bodies {
            comp.register_body_geometry(*id, body.clone());
        }
    }
}

/// The points of one loop of a face, in loop order: the start vertex of
/// every co-edge, and `samples` interior points along every curved edge.
#[must_use]
pub fn loop_polyline(topo: &Topology, loop_id: LoopId, samples: usize) -> Vec<Point3> {
    use cw_math::eval::CurveEvaluator;
    let mut out = Vec::new();
    for &c in topo.loop_coedges(loop_id) {
        let Some(coedge) = topo.coedge(c) else {
            continue;
        };
        let Some(edge) = topo.edge(coedge.edge) else {
            continue;
        };
        let from = if coedge.forward { edge.start } else { edge.end };
        if let Some(v) = topo.vertex(from) {
            out.push(v.point);
        }
        let Some(curve) = &edge.curve else {
            continue;
        };
        if matches!(
            curve,
            cw_geom::Curve3D::Line(_) | cw_geom::Curve3D::InfiniteLine(_)
        ) {
            continue;
        }
        let range = edge.range.unwrap_or_else(|| curve.parameter_range());
        let (lo, hi) = (range.start, range.end);
        if !(lo.is_finite() && hi.is_finite()) {
            continue;
        }
        // The co-edge runs along the curve when its sense and the edge's
        // sense agree.
        let along = coedge.forward != edge.reversed;
        for i in 1..=samples {
            let s = i as f64 / (samples + 1) as f64;
            let t = if along {
                lo + s * (hi - lo)
            } else {
                hi - s * (hi - lo)
            };
            if let Ok(p) = curve.point_at(t) {
                out.push(p);
            }
        }
    }
    out
}

/// The outer boundary of a face (handle) as a polyline: the loop with the
/// largest extent.
#[must_use]
pub fn face_outer_polyline(body: &BRepBody, face: FaceId) -> Option<Vec<Point3>> {
    let slot = body.face_slot(face)?;
    let topo = body.topology();
    topo.face_loops(slot)
        .iter()
        .map(|l| loop_polyline(topo, *l, 64))
        .max_by(|a, b| span(a).total_cmp(&span(b)))
}

fn span(points: &[Point3]) -> f64 {
    let mut best: f64 = 0.0;
    for a in points {
        for b in points {
            best = best.max((*a - *b).length());
        }
    }
    best
}

/// Applies a planned outcome to a fresh feature: the result is stored as
/// healthy. Nothing happens for a plan without an outcome (the handle-only
/// model).
///
/// # Errors
/// As [`apply_outcome`].
pub(crate) fn apply_planned(
    comp: &mut Component,
    feature: crate::feature::FeatureId,
    planned: Option<BodyOutcome>,
) -> Result<(), FeatureError> {
    if let Some(outcome) = planned {
        apply_outcome(
            comp,
            feature,
            outcome,
            crate::feature::FeatureHealthState::HealthyFeatureHealthState,
            String::new(),
        )?;
    }
    Ok(())
}

/// Recomputes a body-editing feature after an edit: the inputs it read are
/// put back and `plan` runs again on them; a feature that no longer builds
/// is marked failed with the error's message.
pub(crate) fn recompute_with(
    comp: &mut Component,
    feature: crate::feature::FeatureId,
    plan: impl FnOnce(&Component, &InputSnapshot) -> Result<Option<BodyOutcome>, FeatureError>,
) {
    let Some(inputs) = comp.feature_inputs(feature).cloned() else {
        return;
    };
    inputs.restore(comp, feature);
    match plan(comp, &inputs) {
        Ok(planned) => {
            let _ = apply_planned(comp, feature, planned);
        }
        Err(err) => {
            comp.set_result_bodies(feature, Vec::new());
            if let Some(f) = comp.feature_mut(feature) {
                f.compute_health = crate::feature::FeatureHealthState::ErrorFeatureHealthState;
                f.error_or_warning_message = err.message();
            }
        }
    }
}

/// The Newell normal of a closed polygon (unnormalised: its length is twice
/// the enclosed area) and the mean of its points.
#[must_use]
pub fn newell(points: &[Point3]) -> (Vector3, Point3) {
    let mut normal = Vector3::new(0.0, 0.0, 0.0);
    let mut sum = Vector3::new(0.0, 0.0, 0.0);
    for (k, p) in points.iter().enumerate() {
        let q = points[(k + 1) % points.len()];
        normal += Vector3::new(
            (p.y - q.y) * (p.z + q.z),
            (p.z - q.z) * (p.x + q.x),
            (p.x - q.x) * (p.y + q.y),
        );
        sum += *p - Point3::ORIGIN;
    }
    let mean = if points.is_empty() {
        Point3::ORIGIN
    } else {
        Point3::ORIGIN + sum / points.len() as f64
    };
    (normal, mean)
}
