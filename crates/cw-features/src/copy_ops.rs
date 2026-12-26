//! `copy_ops.rs`: the compute shared by the features that place copies of
//! their inputs (mirror, rectangular pattern, path pattern).
//!
//! - A **placement** is where one copy goes: a rigid motion (a pattern
//!   element) or a mirror in a plane.
//! - A **body** input is copied whole: each copy is a new body (a mirror with
//!   `isCombine` joins the copy to its source instead, and keeps them apart
//!   with a warning when they do not meet).
//! - A **feature** input is replayed: its tool solid, moved to the
//!   placement, is applied with the feature's own operation (a cut removes
//!   the tool from the bodies it meets, a join adds it to them, an intersect
//!   keeps what they share, a new body stands alone).
//! - A **face** input is replayed the same way: the selected faces of one
//!   body, closed over their openings by planar caps, bound the tool. Faces
//!   whose material lies outside the region they enclose (the walls and floor
//!   of a pocket) give a cut; faces bounding material (a boss) give a join.

use cw_brep::{BRepBody, BooleanType, TemporaryBRepManager};
use cw_geom::{Plane, Surface};
use cw_math::eval::CurveEvaluator;
use cw_math::{Matrix4, Point3, Vector3};
use cw_topology::{BodyId, EdgeId, FaceId, VertexId};

use crate::body_ops::{BodyOutcome, InputSnapshot, boolean, extent, lumps, transformed};
use crate::brep_build::BodyBuilder;
use crate::component::Component;
use crate::error::FeatureError;
use crate::extrude::FeatureOperations;
use crate::feature::FeatureId;

/// Where one copy goes.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum Placement {
    /// A rigid motion.
    Rigid(Matrix4),
    /// The mirror in the plane through the point with the normal.
    Mirror(Point3, Vector3),
}

impl Placement {
    /// The copy of `body` at this placement.
    pub(crate) fn apply(&self, body: &BRepBody) -> Result<BRepBody, FeatureError> {
        match self {
            Self::Rigid(m) => transformed(body, *m),
            Self::Mirror(origin, normal) => {
                let mut out = body.clone();
                out.set_is_transient(true);
                TemporaryBRepManager::get()
                    .mirror(&mut out, *origin, *normal)
                    .map_err(|_| FeatureError::InternalValidation("the body cannot be mirrored"))?;
                Ok(out)
            }
        }
    }
}

/// The reflection in the plane through `origin` with `normal`.
pub(crate) fn mirror_matrix(origin: Point3, normal: Vector3) -> Matrix4 {
    let n = normal.normalized();
    let d = 2.0 * (origin - Point3::ORIGIN).dot(n);
    let nn = [n.x, n.y, n.z];
    let mut m = [[0.0; 4]; 4];
    for (i, row) in m.iter_mut().take(3).enumerate() {
        for (j, cell) in row.iter_mut().take(3).enumerate() {
            *cell = if i == j { 1.0 } else { 0.0 } - 2.0 * nn[i] * nn[j];
        }
        row[3] = d * nn[i];
    }
    m[3][3] = 1.0;
    Matrix4::from_rows(m)
}

/// A tool solid and how it is applied.
#[derive(Clone, Debug)]
pub(crate) struct Tool {
    /// The tool solid at the source position.
    pub body: BRepBody,
    /// The operation it applies.
    pub operation: FeatureOperations,
    /// The bodies it applies to; empty for every body it meets.
    pub targets: Vec<BodyId>,
}

/// The tool a feature input replays: an extrude's settled shape with its
/// operation and participant bodies. `None` when the feature has no settled
/// solid shape (the handle-only model).
pub(crate) fn feature_tool(comp: &Component, feature: FeatureId) -> Option<Tool> {
    let state = comp.extrude_state(feature)?;
    let topology = comp.computed(feature)?.topology.clone()?;
    let body = BRepBody::from_built_topology(topology);
    if !crate::body_ops::is_solid_body(&body) {
        return None;
    }
    Some(Tool {
        body,
        operation: state.operation,
        targets: state
            .participant_bodies
            .iter()
            .map(|b| BodyId::new(*b))
            .collect(),
    })
}

/// The key of a copy compute whose face inputs bound nothing to paste.
pub(crate) const NO_PASTE_KEY: &str = "ASM_PATTERN_FEATURES_NO_PASTE_INT_EDGES";

/// The text of a copy compute whose face inputs bound nothing to paste.
pub(crate) const NO_PASTE_TEXT: &str = "  No pattern instances could be intersected with the original body.\n    Try adjusting the pattern settings, or changing the selections.";

/// The failure of a copy compute named `name` whose face inputs bound
/// nothing to paste (code 3).
pub(crate) fn no_paste(name: &str) -> FeatureError {
    FeatureError::RequestFailedRuntime(format!(
        "{name} / Compute Failed // {NO_PASTE_KEY} - {NO_PASTE_TEXT}"
    ))
}

/// The tool the faces `faces` of `body` (handles) bound, closed over its
/// openings by planar caps, and the operation that replays them: a cut when
/// the faces' material lies outside the enclosed region (a pocket), a join
/// when it lies inside (a boss). The tool applies to `owner`. `None` when
/// the closed faces enclose no volume (a face whose caps lie on itself, such
/// as one face of a box or the floor of a pocket alone): there is nothing to
/// paste.
///
/// # Errors
/// Code 2 when an opening is not planar or the closed faces do not bound a
/// solid.
pub(crate) fn faces_tool(
    body: &BRepBody,
    owner: BodyId,
    faces: &[FaceId],
) -> Result<Option<Tool>, FeatureError> {
    use cw_math::eval::SurfaceEvaluator;
    let unusable = || FeatureError::InternalValidation("the faces do not bound a solid");
    let as_built = closed_faces(body, faces, false)?;
    // The enclosed volume, read from whichever sense of the closed faces
    // runs outward.
    let (lo, hi) = extent(body);
    let size = (hi - lo).length().max(1.0);
    let volume = match crate::body_ops::measure(&as_built) {
        Ok(m) => m.volume,
        Err(_) => crate::body_ops::measure(&closed_faces(body, faces, true)?)?.volume,
    };
    if volume.abs() <= 1e-9 * size * size * size {
        return Ok(None);
    }
    // A point just behind the first face, in its body's material: inside
    // the enclosed region when the region is material (a boss), outside
    // when it is void (a pocket).
    let first = *faces.first().ok_or_else(unusable)?;
    let eval = body.face_evaluator(first).ok_or_else(unusable)?;
    let range = eval.parametric_range();
    let mid = cw_math::Point2::new(
        0.5 * (range.min.x + range.max.x),
        0.5 * (range.min.y + range.max.y),
    );
    let p = eval.evaluate(mid, 0).map_err(|_| unusable())?.point;
    let n = eval.normal_at_parameter(mid).map_err(|_| unusable())?;
    let (lo, hi) = extent(body);
    let probe = p - n * (1e-4 * (hi - lo).length().max(1.0));
    let material = point_inside(&as_built, probe);
    if material {
        Ok(Some(Tool {
            body: as_built,
            operation: FeatureOperations::JoinFeatureOperation,
            targets: vec![owner],
        }))
    } else {
        Ok(Some(Tool {
            body: closed_faces(body, faces, true)?,
            operation: FeatureOperations::CutFeatureOperation,
            targets: vec![owner],
        }))
    }
}

/// Whether `p` lies inside the closed body: an odd number of boundary
/// crossings along a ray.
pub(crate) fn point_inside(body: &BRepBody, p: Point3) -> bool {
    // A direction off every axis and diagonal, so the ray meets no edge of
    // an axis-aligned body edge-on.
    let dir = Vector3::new(0.571_428_571_4, 0.618_033_988_7, 0.533_177_317_5).normalized();
    crate::ray::ray_hits(body.topology(), p, dir, 0.0).len() % 2 == 1
}

/// The selected faces of `body` and planar caps over the openings they
/// leave, as one closed shell; with `flip` every face runs the other way.
fn closed_faces(body: &BRepBody, faces: &[FaceId], flip: bool) -> Result<BRepBody, FeatureError> {
    let unusable = || FeatureError::InternalValidation("the faces cannot be closed");
    let topo = body.topology();
    let mut builder = BodyBuilder::new()?;
    let shell = builder.shell(true, false)?;
    let mut vertex_map: Vec<(VertexId, VertexId)> = Vec::new();
    // Old edge → (new edge, whether the new edge runs against the old one).
    let mut edge_map: Vec<(EdgeId, EdgeId, bool)> = Vec::new();
    // Edge uses among the selected faces: (old edge, new edge, sense on the
    // new edge as the built face uses it).
    let mut uses: Vec<(EdgeId, EdgeId, bool)> = Vec::new();
    let mut new_vertex = |b: &mut BodyBuilder, v: VertexId| -> Result<VertexId, FeatureError> {
        if let Some((_, n)) = vertex_map.iter().find(|(o, _)| *o == v) {
            return Ok(*n);
        }
        let p = topo.vertex(v).ok_or_else(unusable)?.point;
        let n = b.vertex(p);
        vertex_map.push((v, n));
        Ok(n)
    };
    let mut slots = Vec::new();
    for h in faces {
        let slot = body.face_slot(*h).ok_or_else(unusable)?;
        if !slots.contains(&slot) {
            slots.push(slot);
        }
    }
    for slot in &slots {
        let face = topo.face(*slot).ok_or_else(unusable)?;
        let mut loops: Vec<Vec<(EdgeId, bool)>> = Vec::new();
        for l in topo.face_loops(*slot) {
            let mut lp = Vec::new();
            for c in topo.loop_coedges(*l) {
                let coedge = topo.coedge(*c).ok_or_else(unusable)?;
                let old = coedge.edge;
                let (new, against) = match edge_map.iter().find(|(o, _, _)| *o == old) {
                    Some((_, n, r)) => (*n, *r),
                    None => {
                        let e = topo.edge(old).ok_or_else(unusable)?;
                        let curve = e.curve.clone().ok_or_else(unusable)?;
                        let (a, b) = if e.reversed {
                            (e.end, e.start)
                        } else {
                            (e.start, e.end)
                        };
                        let na = new_vertex(&mut builder, a)?;
                        let nb = new_vertex(&mut builder, b)?;
                        let n = builder.edge(curve, na, nb)?;
                        edge_map.push((old, n, e.reversed));
                        (n, e.reversed)
                    }
                };
                let sense = (coedge.forward != against) != flip;
                lp.push((new, sense));
                uses.push((old, new, sense));
            }
            if flip && let Some((first, rest)) = lp.split_first() {
                let mut r: Vec<(EdgeId, bool)> = vec![*first];
                r.extend(rest.iter().rev().copied());
                lp = r;
            }
            loops.push(lp);
        }
        let built = builder.face(shell, face.surface.clone(), &loops)?;
        if face.reversed != flip {
            builder.reverse_face(built)?;
        }
    }
    // The openings: edges the selection uses once, run the other way.
    let mut open: Vec<(EdgeId, bool)> = Vec::new();
    for (old, new, sense) in &uses {
        if uses.iter().filter(|(o, _, _)| o == old).count() == 1 {
            open.push((*new, !*sense));
        }
    }
    let caps = cap_loops(&builder_edges(&builder, &open)?, &open).ok_or_else(unusable)?;
    for (plane, loops) in caps {
        builder.face(shell, Surface::Plane(plane), &loops)?;
    }
    let topo = builder.finish()?;
    Ok(BRepBody::from_built_topology(topo))
}

/// The geometry of each opening edge use: its start and end points as run,
/// and sample points along it.
struct UseGeometry {
    start: Point3,
    end: Point3,
    samples: Vec<Point3>,
}

fn builder_edges(
    builder: &BodyBuilder,
    open: &[(EdgeId, bool)],
) -> Result<Vec<UseGeometry>, FeatureError> {
    let unusable = || FeatureError::InternalValidation("the faces cannot be closed");
    let topo = builder.topology();
    let mut out = Vec::with_capacity(open.len());
    for (edge, sense) in open {
        let e = topo.edge(*edge).ok_or_else(unusable)?;
        let a = topo.vertex(e.start).ok_or_else(unusable)?.point;
        let b = topo.vertex(e.end).ok_or_else(unusable)?.point;
        let mut samples = Vec::new();
        if let (Some(curve), Some(range)) = (e.curve.as_ref(), e.parameter_range()) {
            for k in 0..=16 {
                let t = range.start + (range.end - range.start) * f64::from(k) / 16.0;
                if let Ok(d) = curve.evaluate(t, 0) {
                    samples.push(d.point);
                }
            }
        }
        if !*sense {
            samples.reverse();
        }
        let (start, end) = if *sense { (a, b) } else { (b, a) };
        out.push(UseGeometry {
            start,
            end,
            samples,
        });
    }
    Ok(out)
}

/// One planar cap per outer opening: the plane (its normal the direction
/// the loop runs counter-clockwise about) and its loops, holes included.
/// `None` when the openings do not chain into closed planar loops.
/// The loops of a face, each a list of (edge, runs along the edge).
type FaceLoops = Vec<Vec<(EdgeId, bool)>>;

fn cap_loops(geometry: &[UseGeometry], open: &[(EdgeId, bool)]) -> Option<Vec<(Plane, FaceLoops)>> {
    let close = |a: Point3, b: Point3| (a - b).length() <= 1e-6;
    let mut used = vec![false; open.len()];
    let mut loops: Vec<Vec<usize>> = Vec::new();
    while let Some(first) = used.iter().position(|u| !u) {
        used[first] = true;
        let mut chain = vec![first];
        let start = geometry[first].start;
        let mut end = geometry[first].end;
        while !close(end, start) {
            let next = (0..open.len()).find(|i| !used[*i] && close(geometry[*i].start, end))?;
            used[next] = true;
            chain.push(next);
            end = geometry[next].end;
        }
        loops.push(chain);
    }
    // Each loop's points, Newell vector and plane.
    struct LoopPlane {
        uses: Vec<usize>,
        points: Vec<Point3>,
        newell: Vector3,
        centre: Point3,
    }
    let mut planes: Vec<LoopPlane> = Vec::new();
    for chain in loops {
        let points: Vec<Point3> = chain
            .iter()
            .flat_map(|i| {
                let g = &geometry[*i];
                let mut p = g.samples.clone();
                if p.is_empty() {
                    p = vec![g.start, g.end];
                }
                p.pop();
                p
            })
            .collect();
        if points.len() < 3 {
            return None;
        }
        let (newell, centre) = crate::body_ops::newell(&points);
        let len = newell.length();
        if len <= 1e-12 {
            return None;
        }
        let n = newell / len;
        let scale = points
            .iter()
            .map(|p| (*p - centre).length())
            .fold(0.0_f64, f64::max)
            .max(1.0);
        if points
            .iter()
            .any(|p| (*p - centre).dot(n).abs() > 1e-7 * scale)
        {
            return None;
        }
        planes.push(LoopPlane {
            uses: chain,
            points,
            newell,
            centre,
        });
    }
    // Outer loops run counter-clockwise about their cap's normal; a loop
    // running the other way in the same plane, inside an outer loop, is a
    // hole of that cap.
    let mut order: Vec<usize> = (0..planes.len()).collect();
    order.sort_by(|a, b| {
        planes[*b]
            .newell
            .length()
            .total_cmp(&planes[*a].newell.length())
    });
    let mut caps: Vec<(usize, Vec<usize>)> = Vec::new();
    for i in order {
        let p = &planes[i];
        let n = p.newell.normalized();
        let host = caps.iter_mut().find(|(o, _)| {
            let outer = &planes[*o];
            let on = outer.newell.normalized();
            on.dot(n) < -1.0 + 1e-9
                && (p.centre - outer.centre).dot(on).abs() <= 1e-7
                && inside(&outer.points, on, p.points[0])
        });
        match host {
            Some((_, holes)) => holes.push(i),
            None => caps.push((i, Vec::new())),
        }
    }
    let mut out = Vec::new();
    for (outer, holes) in caps {
        let p = &planes[outer];
        let plane = Plane::create(p.centre, p.newell.normalized()).ok()?;
        let mut face_loops = vec![p.uses.iter().map(|i| open[*i]).collect::<Vec<_>>()];
        for h in holes {
            face_loops.push(planes[h].uses.iter().map(|i| open[*i]).collect());
        }
        out.push((plane, face_loops));
    }
    Some(out)
}

/// Whether `q` lies inside the closed polygon `points` (in the plane with
/// normal `n`).
fn inside(points: &[Point3], n: Vector3, q: Point3) -> bool {
    let u = if n.x.abs() < 0.9 {
        Vector3::new(1.0, 0.0, 0.0)
    } else {
        Vector3::new(0.0, 1.0, 0.0)
    };
    let u = (u - n * u.dot(n)).normalized();
    let v = n.cross(u);
    let to2 = |p: Point3| ((p - q).dot(u), (p - q).dot(v));
    let mut wind = false;
    for (k, p) in points.iter().enumerate() {
        let (x1, y1) = to2(*p);
        let (x2, y2) = to2(points[(k + 1) % points.len()]);
        if (y1 > 0.0) != (y2 > 0.0) && x1 + (0.0 - y1) * (x2 - x1) / (y2 - y1) > 0.0 {
            wind = !wind;
        }
    }
    wind
}

/// The working bodies of a copy compute: every body at the feature's
/// timeline position, with whether it changed.
pub(crate) struct Work {
    bodies: Vec<(Option<BodyId>, BRepBody, bool)>,
    removed: Vec<BodyId>,
}

impl Work {
    /// The bodies captured in `inputs`.
    pub(crate) fn new(inputs: &InputSnapshot) -> Self {
        Self {
            bodies: inputs
                .bodies()
                .iter()
                .map(|(id, b)| (Some(*id), b.clone(), false))
                .collect(),
            removed: Vec::new(),
        }
    }

    /// Adds a new body.
    pub(crate) fn add(&mut self, body: BRepBody) {
        self.bodies.push((None, body, true));
    }

    /// The current geometry of a body.
    pub(crate) fn body(&self, id: BodyId) -> Option<&BRepBody> {
        self.bodies
            .iter()
            .find(|(b, _, _)| *b == Some(id))
            .map(|(_, g, _)| g)
    }

    /// Replaces a body by `pieces` (the first keeps its identity; none
    /// removes it).
    fn replace(&mut self, index: usize, pieces: Vec<BRepBody>) {
        let id = self.bodies[index].0;
        let mut pieces = pieces.into_iter();
        match pieces.next() {
            Some(first) => {
                self.bodies[index].1 = first;
                self.bodies[index].2 = true;
                for (at, p) in (index + 1..).zip(pieces) {
                    self.bodies.insert(at, (None, p, true));
                }
            }
            None => {
                self.bodies.remove(index);
                if let Some(id) = id {
                    self.removed.push(id);
                }
            }
        }
    }

    /// Replaces the body `id` by `geometry` split into its lumps.
    pub(crate) fn set(&mut self, id: BodyId, geometry: &BRepBody) {
        if let Some(i) = self.bodies.iter().position(|(b, _, _)| *b == Some(id)) {
            self.replace(i, lumps(geometry));
        }
    }

    /// Applies a tool solid with its operation: to its target bodies, or to
    /// every body it meets.
    ///
    /// # Errors
    /// Code 2 when the kernel Boolean cannot handle the operands.
    pub(crate) fn apply(
        &mut self,
        tool: &BRepBody,
        operation: FeatureOperations,
        targets: &[BodyId],
    ) -> Result<(), FeatureError> {
        let (tlo, thi) = extent(tool);
        let meets = |b: &BRepBody| {
            let (lo, hi) = extent(b);
            let tol = 1e-7;
            lo.x <= thi.x + tol
                && lo.y <= thi.y + tol
                && lo.z <= thi.z + tol
                && tlo.x <= hi.x + tol
                && tlo.y <= hi.y + tol
                && tlo.z <= hi.z + tol
        };
        let chosen: Vec<usize> = (0..self.bodies.len())
            .filter(|i| {
                let (id, b, _) = &self.bodies[*i];
                if targets.is_empty() {
                    crate::body_ops::is_solid_body(b) && meets(b)
                } else {
                    id.is_some_and(|id| targets.contains(&id))
                }
            })
            .collect();
        match operation {
            FeatureOperations::NewBodyFeatureOperation
            | FeatureOperations::NewComponentFeatureOperation => {
                self.add(tool.clone());
            }
            FeatureOperations::JoinFeatureOperation => {
                let Some(&first) = chosen.first() else {
                    self.add(tool.clone());
                    return Ok(());
                };
                let mut acc = boolean(&self.bodies[first].1, tool, BooleanType::Union)?
                    .unwrap_or_else(|| tool.clone());
                for &i in chosen.iter().skip(1) {
                    if let Some(u) = boolean(&acc, &self.bodies[i].1, BooleanType::Union)? {
                        acc = u;
                    }
                }
                for &i in chosen.iter().skip(1).rev() {
                    self.replace(i, Vec::new());
                }
                self.replace(first, lumps(&acc));
            }
            FeatureOperations::CutFeatureOperation => {
                for &i in chosen.iter().rev() {
                    let pieces = match boolean(&self.bodies[i].1, tool, BooleanType::Difference)? {
                        Some(r) => lumps(&r),
                        None => Vec::new(),
                    };
                    self.replace(i, pieces);
                }
            }
            FeatureOperations::IntersectFeatureOperation => {
                for &i in chosen.iter().rev() {
                    let pieces = match boolean(&self.bodies[i].1, tool, BooleanType::Intersection)?
                    {
                        Some(r) => lumps(&r),
                        None => Vec::new(),
                    };
                    self.replace(i, pieces);
                }
            }
        }
        Ok(())
    }

    /// The outcome: the new bodies first, in creation order, then the
    /// changed bodies, then `also` (bodies the result lists unchanged).
    pub(crate) fn outcome(self, also: &[BodyId]) -> BodyOutcome {
        let mut out = BodyOutcome {
            removed: self.removed,
            ..BodyOutcome::default()
        };
        let mut kept = Vec::new();
        for (id, body, changed) in self.bodies {
            match id {
                None => out.bodies.push((None, body)),
                Some(id) if changed || also.contains(&id) => kept.push((Some(id), body)),
                Some(_) => {}
            }
        }
        out.bodies.extend(kept);
        out
    }
}

/// One input of a pattern.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum CopyInput {
    /// A body, copied whole.
    Body(BodyId),
    /// A feature, replayed.
    Feature(FeatureId),
    /// A face, replayed with the other faces of its body.
    Face(FaceId),
}

/// The pattern compute: at every placement, a copy of each input body (a
/// new body) and a replay of each input feature and face set. The new
/// bodies come first in the result, element by element, then the changed
/// bodies, then the source bodies. `None` when no input resolves to
/// geometry (the handle-only model).
///
/// # Errors
/// Code 2 when the kernel cannot place or apply the geometry, or the faces
/// of a face input do not bound a solid; code 3 (named `name`) when the
/// faces of a face input enclose nothing to paste.
pub(crate) fn plan_copies(
    comp: &Component,
    inputs: &InputSnapshot,
    entities: &[CopyInput],
    placements: impl IntoIterator<Item = Result<Placement, FeatureError>>,
    name: &str,
) -> Result<Option<BodyOutcome>, FeatureError> {
    let mut sources: Vec<(BodyId, BRepBody)> = Vec::new();
    let mut tools: Vec<Tool> = Vec::new();
    let mut face_groups: Vec<(BodyId, Vec<FaceId>)> = Vec::new();
    for entity in entities {
        match entity {
            CopyInput::Body(b) => {
                if let Some(g) = inputs.body(*b)
                    && !sources.iter().any(|(s, _)| s == b)
                {
                    sources.push((*b, g.clone()));
                }
            }
            CopyInput::Feature(f) => {
                if let Some(tool) = feature_tool(comp, *f) {
                    tools.push(tool);
                }
            }
            CopyInput::Face(face) => {
                let mut owners = inputs
                    .bodies()
                    .iter()
                    .filter(|(_, b)| b.face(*face).is_some());
                let Some((owner, _)) = owners.next() else {
                    continue;
                };
                if owners.next().is_some() {
                    continue;
                }
                match face_groups.iter_mut().find(|(o, _)| o == owner) {
                    Some((_, faces)) => faces.push(*face),
                    None => face_groups.push((*owner, vec![*face])),
                }
            }
        }
    }
    for (owner, faces) in &face_groups {
        if let Some(body) = inputs.body(*owner) {
            tools.push(faces_tool(body, *owner, faces)?.ok_or_else(|| no_paste(name))?);
        }
    }
    if sources.is_empty() && tools.is_empty() {
        return Ok(None);
    }
    let mut work = Work::new(inputs);
    for placement in placements {
        let placement = placement?;
        for (_, body) in &sources {
            work.add(placement.apply(body)?);
        }
        for tool in &tools {
            let placed = placement.apply(&tool.body)?;
            work.apply(&placed, tool.operation, &tool.targets)?;
        }
    }
    let ids: Vec<BodyId> = sources.iter().map(|(b, _)| *b).collect();
    Ok(Some(work.outcome(&ids)))
}
