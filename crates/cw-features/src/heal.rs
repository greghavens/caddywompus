//! `heal.rs`: the healing delete of faces (the delete face feature): the
//! faces go and the gap they leave is closed by extending the neighbouring
//! faces, so a solid stays a solid.
//!
//! Each edge-connected set of deleted faces is healed on its own:
//!
//! - **Openings capped by a neighbour.** When every opening the set leaves
//!   (the loops of edges the set uses once) is planar and the faces across
//!   it all lie in that plane, the neighbour extends straight over the
//!   opening: the region the set encloses with those caps is filled (a
//!   pocket, a hole) or removed (a boss).
//! - **Planar neighbours meeting again.** Otherwise, when the set and its
//!   neighbours are planar, the neighbours are extended until they meet: the
//!   region bounded by the neighbours' planes (each on the side of the
//!   deleted faces) and lying beyond the deleted faces is added (a convex
//!   chamfer), or the region behind them is removed (a concave one).
//! - Anything else, and a region the extended neighbours do not bound (the
//!   top face of a box), cannot be healed.

use cw_brep::{BRepBody, BooleanType, OrientedBoundingBox3D, TemporaryBRepManager};
use cw_math::eval::CurveEvaluator;
use cw_math::{Point3, Vector3};
use cw_topology::{EdgeId, FaceId, VertexId};

use crate::body_ops::{boolean, connected_face_groups, extent};
use crate::error::FeatureError;
use crate::extrude::FeatureOperations;

/// Why a delete could not heal.
#[derive(Debug)]
pub(crate) enum HealError {
    /// The gap cannot be filled from the neighbours.
    CannotFill,
    /// A kernel operation failed.
    Kernel(FeatureError),
}

impl From<FeatureError> for HealError {
    fn from(e: FeatureError) -> Self {
        Self::Kernel(e)
    }
}

/// The body with `faces` (handles of `body`) deleted and the gaps healed.
///
/// # Errors
/// [`HealError::CannotFill`] when a gap cannot be closed from its
/// neighbours; [`HealError::Kernel`] when a Boolean fails.
pub(crate) fn heal_delete(body: &BRepBody, faces: &[FaceId]) -> Result<BRepBody, HealError> {
    let mut steps: Vec<(BRepBody, BooleanType)> = Vec::new();
    for group in connected_face_groups(body, faces) {
        steps.push(group_step(body, &group)?);
    }
    let mut acc = body.clone();
    for (tool, op) in steps {
        acc = boolean(&acc, &tool, op)?.ok_or(HealError::CannotFill)?;
    }
    Ok(acc)
}

/// The tool and Boolean that heal one connected set of deleted faces.
fn group_step(body: &BRepBody, group: &[FaceId]) -> Result<(BRepBody, BooleanType), HealError> {
    if openings_capped_by_neighbours(body, group)
        && let Ok(Some(tool)) =
            crate::copy_ops::faces_tool(body, cw_topology::BodyId::new(0), group)
    {
        // The enclosed region is void (a pocket, a hole) or material (a
        // boss): the heal fills or removes it.
        let op = match tool.operation {
            FeatureOperations::CutFeatureOperation => BooleanType::Union,
            _ => BooleanType::Difference,
        };
        return Ok((tool.body, op));
    }
    planar_extension(body, group)
}

/// The planar faces of a body: outward normal and a point, by handle.
fn face_plane(body: &BRepBody, face: FaceId) -> Option<(Point3, Vector3)> {
    crate::split_compute::face_plane(body, face)
}

/// The edges of a face (handle), with the faces across them.
fn face_edges(body: &BRepBody, face: FaceId) -> Vec<EdgeId> {
    let topo = body.topology();
    let Some(slot) = body.face_slot(face) else {
        return Vec::new();
    };
    topo.face_loops(slot)
        .iter()
        .flat_map(|l| topo.loop_coedges(*l).to_vec())
        .filter_map(|c| topo.coedge(c).map(|c| c.edge))
        .collect()
}

/// The face handles that use an edge.
fn edge_faces(body: &BRepBody, edge: EdgeId) -> Vec<FaceId> {
    body.faces()
        .into_iter()
        .filter(|f| face_edges(body, *f).contains(&edge))
        .collect()
}

/// The opening edges of a face set (used once by the set) with the
/// neighbour across each.
fn openings(body: &BRepBody, group: &[FaceId]) -> Vec<(EdgeId, Option<FaceId>)> {
    let mut uses: Vec<EdgeId> = Vec::new();
    for f in group {
        uses.extend(face_edges(body, *f));
    }
    uses.iter()
        .copied()
        .filter(|e| uses.iter().filter(|x| *x == e).count() == 1)
        .map(|e| {
            let across = edge_faces(body, e).into_iter().find(|f| !group.contains(f));
            (e, across)
        })
        .collect()
}

/// Whether every opening of the set is a loop whose neighbours are planar
/// and share one plane that holds the whole loop.
fn openings_capped_by_neighbours(body: &BRepBody, group: &[FaceId]) -> bool {
    let topo = body.topology();
    let open = openings(body, group);
    if open.is_empty() {
        return false;
    }
    // Group the opening edges into loops by shared vertices.
    let ends = |e: EdgeId| -> Option<(VertexId, VertexId)> {
        let edge = topo.edge(e)?;
        Some((edge.start, edge.end))
    };
    let mut loops: Vec<Vec<(EdgeId, Option<FaceId>)>> = Vec::new();
    let mut loop_vertices: Vec<Vec<VertexId>> = Vec::new();
    for (e, across) in &open {
        let Some((a, b)) = ends(*e) else {
            return false;
        };
        let hits: Vec<usize> = (0..loops.len())
            .filter(|i| loop_vertices[*i].contains(&a) || loop_vertices[*i].contains(&b))
            .collect();
        match hits.as_slice() {
            [] => {
                loops.push(vec![(*e, *across)]);
                loop_vertices.push(vec![a, b]);
            }
            [first, rest @ ..] => {
                let first = *first;
                for r in rest.iter().rev() {
                    let merged = loops.remove(*r);
                    let mv = loop_vertices.remove(*r);
                    loops[first].extend(merged);
                    loop_vertices[first].extend(mv);
                }
                loops[first].push((*e, *across));
                loop_vertices[first].extend([a, b]);
            }
        }
    }
    for lp in &loops {
        let mut plane: Option<(Point3, Vector3)> = None;
        for (_, across) in lp {
            let Some(f) = across else {
                return false;
            };
            let Some((p, n)) = face_plane(body, *f) else {
                return false;
            };
            match plane {
                None => plane = Some((p, n)),
                Some((p0, n0)) => {
                    if n.cross(n0).length() > 1e-9 || (p - p0).dot(n0).abs() > 1e-7 {
                        return false;
                    }
                }
            }
        }
        let Some((p0, n0)) = plane else {
            return false;
        };
        for (e, _) in lp {
            for q in edge_samples(body, *e) {
                if (q - p0).dot(n0).abs() > 1e-7 {
                    return false;
                }
            }
        }
    }
    true
}

/// Points along an edge.
fn edge_samples(body: &BRepBody, edge: EdgeId) -> Vec<Point3> {
    let Some(e) = body.edge(edge) else {
        return Vec::new();
    };
    match (e.curve.as_ref(), e.parameter_range()) {
        (Some(curve), Some(range)) => (0..=8)
            .filter_map(|k| {
                let t = range.start + (range.end - range.start) * f64::from(k) / 8.0;
                curve.evaluate(t, 0).ok().map(|d| d.point)
            })
            .collect(),
        _ => Vec::new(),
    }
}

/// A box covering one side of a plane far beyond `reach`: the side the
/// normal points to (`front`) or the other.
fn half_space(origin: Point3, normal: Vector3, reach: f64, front: bool) -> Option<BRepBody> {
    let n = normal.normalized();
    let helper = if n.x.abs() < 0.9 {
        Vector3::new(1.0, 0.0, 0.0)
    } else {
        Vector3::new(0.0, 1.0, 0.0)
    };
    let w = (helper - n * helper.dot(n)).normalized();
    let side = if front { 1.0 } else { -1.0 };
    let centre = origin + n * (side * 0.5 * reach);
    let obb = OrientedBoundingBox3D::create(centre, n, w, reach, 2.0 * reach, 2.0 * reach).ok()?;
    TemporaryBRepManager::get().create_box(&obb).ok()
}

/// The heal of a planar set by extending its planar neighbours until they
/// meet.
fn planar_extension(
    body: &BRepBody,
    group: &[FaceId],
) -> Result<(BRepBody, BooleanType), HealError> {
    let mut removed = Vec::new();
    for f in group {
        removed.push(face_plane(body, *f).ok_or(HealError::CannotFill)?);
    }
    let mut neighbours: Vec<FaceId> = Vec::new();
    for (_, across) in openings(body, group) {
        let f = across.ok_or(HealError::CannotFill)?;
        if !neighbours.contains(&f) {
            neighbours.push(f);
        }
    }
    // Points of the deleted faces, to tell which side of each neighbour
    // they lie on.
    let mut points = Vec::new();
    for f in group {
        for e in face_edges(body, *f) {
            points.extend(edge_samples(body, e));
        }
    }
    let (lo, hi) = extent(body);
    let diag = (hi - lo).length().max(1.0);
    let reach = 1000.0 * diag;
    let centre = lo + (hi - lo) * 0.5;
    let start = || -> Option<BRepBody> {
        let obb = OrientedBoundingBox3D::create(
            centre,
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            reach,
            reach,
            reach,
        )
        .ok()?;
        TemporaryBRepManager::get().create_box(&obb).ok()
    };
    let mut region = start().ok_or(HealError::CannotFill)?;
    for f in &neighbours {
        let (p, n) = face_plane(body, *f).ok_or(HealError::CannotFill)?;
        let s: f64 = points.iter().map(|q| (*q - p).dot(n)).sum();
        if s.abs() <= 1e-9 {
            continue;
        }
        let keep = half_space(p, n, reach, s > 0.0).ok_or(HealError::CannotFill)?;
        region =
            boolean(&region, &keep, BooleanType::Intersection)?.ok_or(HealError::CannotFill)?;
    }
    let bounded = |r: &BRepBody| {
        let (a, b) = extent(r);
        (b - a).length() <= 10.0 * diag
    };
    for (front, op) in [(true, BooleanType::Union), (false, BooleanType::Difference)] {
        let mut r = Some(region.clone());
        for (p, n) in &removed {
            let Some(cur) = r else {
                break;
            };
            let keep = half_space(*p, *n, reach, front).ok_or(HealError::CannotFill)?;
            r = boolean(&cur, &keep, BooleanType::Intersection)?;
        }
        if let Some(r) = r
            && bounded(&r)
            && crate::body_ops::measure(&r).is_ok_and(|m| m.volume > 1e-12)
        {
            return Ok((r, op));
        }
    }
    Err(HealError::CannotFill)
}
