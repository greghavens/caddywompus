//! The faceter's per-face driver: a body's edges are faceted once, then each face's
//! boundary is walked into a working mesh, cut by its grid, triangulated and handed on
//! as triangles.
//!
//! A face's grid comes from its analytic surface's scale record or, on a spline surface,
//! from its knots and control net ([`spline_face_grid`]).

use std::collections::HashMap;

use cw_geom::Surface;
use cw_math::eval::{CurveEvaluator, SurfaceEvaluator};
use cw_math::{Point2, Point3, Vector3};
use cw_topology::{EdgeId, FaceId};

use super::boundary::{BoundaryCoedge, WorkingFace, build_boundary};
use super::degenerate::{at_edge_point, mark_degenerate_loops, mark_short_edges};
use super::discontinuity::Discontinuity;
use super::edge::{EdgeContext, EdgeFacetSettings, EdgePoint, evaluate_curve, facet_edge_in};
use super::flip::{FaceFlip, flip_face_triangles};
use super::grid::{Direction, GridSettings, analytic_scale, face_grid};
use super::grid_lines::build_grids;
use super::grid_split::{GridLadder, update_boundary};
use super::mesh::{DELETED, ON_BOX, UseId, UseSet};
use super::refinement::Refinement;
use super::spline_grid::{SplineFaceSettings, spline_face_grid};
use super::triangulate::{
    NoTopology, SearchOrder, TriangulateError, fringe, join_holes, polygon_starts, triangulate,
};
use super::unsplit::{LooseSource, remove_loose_splits};
use crate::BRepBody;

/// The controls a body is faceted with.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FaceSettings {
    /// The surface (chord) tolerance (cm); 0 or below when unset.
    pub surface_tol: f64,
    /// The normal tolerance (degrees); 0 or below when unset.
    pub normal_tol: f64,
    /// The maximum edge length (cm); 0 when unlimited.
    pub max_edge_length: f64,
    /// The grid aspect ratio for faces that are not planar; 0 when unset.
    pub grid_aspect_ratio: f64,
}

/// One face's triangles: a vertex for every point of the working mesh, the triangles
/// running anticlockwise about the face's outward normal.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct FaceMesh {
    /// The model points.
    pub positions: Vec<Point3>,
    /// The face's outward normal at each point.
    pub normals: Vec<Vector3>,
    /// The surface parameters of each point.
    pub uvs: Vec<Point2>,
    /// Three vertex indices per triangle.
    pub triangles: Vec<[u32; 3]>,
}

/// Why a face could not be faceted.
#[derive(Clone, Debug, PartialEq)]
pub enum FaceFacetError {
    /// The body's topology refers to something that is not there.
    Dangling,
    /// An edge or the surface could not be evaluated.
    Evaluation,
    /// A stage the face needs is not ported (a spline face's grid, or the conversion
    /// mode's handling of a loop with no minimum).
    Unsupported(&'static str),
}

impl From<TriangulateError> for FaceFacetError {
    fn from(e: TriangulateError) -> Self {
        Self::Unsupported(match e {
            TriangulateError::NoMinimum(_) => "a loop with no minimum in the conversion mode",
            TriangulateError::HolesUnjoined => "a face whose holes the sweep cannot join",
            TriangulateError::SingleNodeHoles => "a face with holes and the single-node flag",
        })
    }
}

/// The refinement a body is faceted with: the kernel's default modes with the
/// settings' tolerances.
fn refinement(s: &FaceSettings, planar: bool) -> Refinement {
    let mut r = Refinement::default();
    if 0.0 < s.surface_tol {
        r.set_surface_tol(s.surface_tol);
    }
    if 0.0 < s.normal_tol {
        r.set_normal_tol(s.normal_tol);
    }
    r.set_max_edge_length(s.max_edge_length);
    if !planar {
        r.set_grid_aspect_ratio(s.grid_aspect_ratio);
    }
    r
}

/// The points of every edge of the body, from its start vertex to its end vertex.
///
/// # Errors
/// Returns an error for incomplete topology or a curve that cannot be sampled.
pub fn edge_points(
    body: &BRepBody,
    s: &FaceSettings,
) -> Result<HashMap<EdgeId, Vec<EdgePoint>>, FaceFacetError> {
    let topo = body.topology();
    let es = EdgeFacetSettings {
        surface_tol: s.surface_tol,
        max_edge_length: s.max_edge_length,
        normal_tol: s.normal_tol,
        max_grid_lines: 512,
    };
    let mut out = HashMap::new();
    for id in body.edges() {
        let e = topo.edge(id).ok_or(FaceFacetError::Dangling)?;
        let Some(curve) = e.curve.as_ref() else {
            continue;
        };
        let p0 = topo.vertex(e.start).ok_or(FaceFacetError::Dangling)?.point;
        let p1 = topo.vertex(e.end).ok_or(FaceFacetError::Dangling)?.point;
        let at = |p: Point3| {
            curve
                .parameter_at_point(p)
                .map_err(|_| FaceFacetError::Evaluation)
        };
        let closed = e.start == e.end || p0.distance_to(p1) <= 1e-9;
        // The edge's own parameters at its vertices, as the kernel takes them, when the
        // curve passes through the vertices there; otherwise the vertices' projections.
        let on = |t: f64, p: Point3| {
            evaluate_curve(curve, t, 0)
                .is_ok_and(|d| d.point.distance_to(p) <= 1e-9 * p.as_vector().length().max(1.0))
        };
        let fits =
            |&(a, b): &(f64, f64)| on(a, p0) && on(b, p1) && (!closed || (b - a).abs() > 0.0);
        // The kernel numbers an edge's points by the parameters the stored body gives its
        // vertices (on a periodic curve these can lie a period away from the curve's
        // range); otherwise by the edge's own range.
        let stated = e
            .stored_parameters
            .filter(fits)
            .or_else(|| e.vertex_parameters().filter(fits));
        let (mut t0, mut t1) = match stated {
            Some(t) => t,
            None => (at(p0)?, at(p1)?),
        };
        if stated.is_some() {
            // Taken as stated.
        } else if closed {
            // A closed edge runs once round from its vertex.
            match curve.period() {
                Some(p) => t1 = t0 + p,
                None => {
                    let r = curve.parameter_range();
                    t0 = r.start;
                    t1 = r.end;
                }
            }
        } else if let Some(period) = curve.period()
            && t1 <= t0
            && !e.reversed
        {
            t1 += period;
        }
        // A stored curve's own discontinuities, moved by whole periods into the edge's
        // span on a periodic curve.
        let discontinuities = e.stored_discontinuities.as_ref().map(|d| {
            let lo = t0.min(t1);
            let mut moved: Vec<Discontinuity> = d
                .iter()
                .map(|&(t, order)| Discontinuity {
                    parameter: match curve.period() {
                        Some(p) if p > 0.0 => lo + (t - lo).rem_euclid(p),
                        _ => t,
                    },
                    order: i32::from(order),
                })
                .collect();
            moved.sort_by(|a, b| a.parameter.total_cmp(&b.parameter));
            moved
        });
        let ctx = EdgeContext {
            discontinuities,
            ..EdgeContext::manifold()
        };
        let mut pts = if t1 < t0 {
            let mut p =
                facet_edge_in(curve, t1, t0, &es, &ctx).map_err(|_| FaceFacetError::Evaluation)?;
            p.reverse();
            p
        } else {
            facet_edge_in(curve, t0, t1, &es, &ctx).map_err(|_| FaceFacetError::Evaluation)?
        };
        // A line here runs over [0, 1] from end to end. The kernel numbers a straight
        // edge's points by the parameters the stored body gives its vertices (a line may
        // run over its length or over 0 to 1), and by length along it otherwise.
        if let cw_geom::Curve3D::Line(l) = curve {
            let (s0, s1) = e
                .stored_parameters
                .unwrap_or((0.0, l.start_point().distance_to(l.end_point())));
            let span = t1 - t0;
            for q in pts.iter_mut().filter(|_| span != 0.0) {
                q.parameter = s0 + (s1 - s0) * (q.parameter - t0) / span;
            }
        }
        if let Some(first) = pts.first_mut() {
            first.point = p0;
        }
        if let Some(last) = pts.last_mut() {
            last.point = p1;
        }
        out.insert(id, pts);
    }
    Ok(out)
}

/// The order the faceter walks a face's loops in: the order a stored body listed them in
/// when one is recorded; otherwise, for a face with one outer loop and holes, the holes
/// as they stand and then the outer loop, as the kernel that writes stored bodies lists
/// them (its order among several holes follows its own allocations and is not
/// reproducible); any other face's loops as they stand.
#[must_use]
pub fn facet_loop_order(topo: &cw_topology::Topology, face: FaceId) -> Vec<cw_topology::LoopId> {
    use cw_topology::loops::{LoopType, loop_type};
    let Some(f) = topo.face(face) else {
        return Vec::new();
    };
    if f.stored_loop_order.len() == f.loops.len() || f.loops.len() < 2 {
        return f.facet_loops();
    }
    let kinds: Vec<LoopType> = f.loops.iter().map(|&l| loop_type(topo, l)).collect();
    let outer = kinds.iter().filter(|k| **k == LoopType::Outer).count();
    let holes = kinds.iter().filter(|k| **k == LoopType::Hole).count();
    if outer != 1 || outer + holes != f.loops.len() {
        return f.loops.clone();
    }
    let mut order: Vec<_> = f
        .loops
        .iter()
        .zip(&kinds)
        .filter(|(_, k)| **k == LoopType::Hole)
        .map(|(l, _)| *l)
        .collect();
    order.extend(
        f.loops
            .iter()
            .zip(&kinds)
            .filter(|(_, k)| **k == LoopType::Outer)
            .map(|(l, _)| *l),
    );
    order
}
/// The face's loops as the boundary walk reads them.
fn boundary_loops<'a>(
    body: &'a BRepBody,
    face: FaceId,
    points: &'a HashMap<EdgeId, Vec<EdgePoint>>,
    edge_index: &HashMap<EdgeId, usize>,
) -> Result<Vec<Vec<BoundaryCoedge<'a>>>, FaceFacetError> {
    let topo = body.topology();
    topo.face(face).ok_or(FaceFacetError::Dangling)?;
    let mut loops = Vec::new();
    let mut index = 0;
    let mut edges_in_face: HashMap<EdgeId, Vec<usize>> = HashMap::new();
    let order = facet_loop_order(topo, face);
    for (li, &l) in order.iter().enumerate() {
        let lp = topo.loop_(l).ok_or(FaceFacetError::Dangling)?;
        for &c in &lp.coedges {
            let ce = topo.coedge(c).ok_or(FaceFacetError::Dangling)?;
            edges_in_face.entry(ce.edge).or_default().push(li);
        }
    }
    for (li, &l) in order.iter().enumerate() {
        let lp = topo.loop_(l).ok_or(FaceFacetError::Dangling)?;
        let mut out = Vec::new();
        for &c in &lp.coedges {
            let ce = topo.coedge(c).ok_or(FaceFacetError::Dangling)?;
            let e = topo.edge(ce.edge).ok_or(FaceFacetError::Dangling)?;
            let start_v = if ce.forward { e.start } else { e.end };
            let in_face = &edges_in_face[&ce.edge];
            out.push(BoundaryCoedge {
                index,
                edge: edge_index[&ce.edge],
                forward: ce.forward,
                points: points.get(&ce.edge).map(Vec::as_slice),
                edge_start: topo.vertex(e.start).ok_or(FaceFacetError::Dangling)?.point,
                start: topo.vertex(start_v).ok_or(FaceFacetError::Dangling)?.point,
                seam: in_face.len() > 1,
                partner_in_loop: in_face.iter().filter(|&&x| x == li).count() > 1,
                curve: e.curve.as_ref(),
            });
            index += 1;
        }
        loops.push(out);
    }
    Ok(loops)
}

/// The vertex of each use: the least use id of its ring.
fn vertex_of(mesh: &UseSet) -> Vec<UseId> {
    let mut v = vec![usize::MAX; mesh.uses.len()];
    for id in 0..mesh.uses.len() {
        if v[id] != usize::MAX || mesh.get(id).flags & DELETED != 0 {
            continue;
        }
        let mut ring = vec![id];
        let mut u = mesh.get(id).mate;
        while u != id {
            ring.push(u);
            u = mesh.get(u).mate;
        }
        let least = *ring.iter().min().unwrap_or(&id);
        for u in ring {
            v[u] = least;
        }
    }
    v
}

/// Facets one face of `body` with the body's edge points.
fn facet_face(
    body: &BRepBody,
    face: FaceId,
    s: &FaceSettings,
    points: &HashMap<EdgeId, Vec<EdgePoint>>,
    edge_index: &HashMap<EdgeId, usize>,
) -> Result<FaceMesh, FaceFacetError> {
    let topo = body.topology();
    let f = topo.face(face).ok_or(FaceFacetError::Dangling)?;
    let surface: &Surface = &f.surface;
    let planar = matches!(surface, Surface::Plane(_));
    let r = refinement(s, planar);
    // The volume of the body's box (each side at least 1 when the box is flat that way).
    let bb = body.bounding_box();
    let side = |d: f64| if d.abs() < 1e-6 { 1.0 } else { d.abs() };
    let body_volume =
        side(bb.max.x - bb.min.x) * side(bb.max.y - bb.min.y) * side(bb.max.z - bb.min.z);
    let loops = boundary_loops(body, face, points, edge_index)?;
    let mut wf = WorkingFace::new(surface, f.reversed, r);
    wf.blend = f.stored_blend.as_deref();
    wf.needs_grid = r.grid_mode() != 0;
    build_boundary(&mut wf, &loops);
    let mut scale = (1.0, 1.0);
    let mut ladders = Vec::new();
    if wf.needs_grid {
        let b = wf.uv_box;
        if let Surface::Nurbs(n) = surface {
            // The grid is made over the surface's own parameters: a reversed face runs its
            // u backwards, and the lines come back in the face's direction.
            let reversed = wf.sense < 0;
            let ru = if reversed {
                (-b.u1, -b.u0)
            } else {
                (b.u0, b.u1)
            };
            let ss = SplineFaceSettings {
                surface_tolerance: s.surface_tol,
                normal_tolerance: s.normal_tol,
                max_grid_lines: f64::from(r.max_grid_lines()),
                max_edge_length: s.max_edge_length,
                min_edge_length: r.min_edge_length(),
                refine_points: true,
                body_volume,
            };
            let g = spline_face_grid(n, ru, (b.v0, b.v1), reversed, false, &ss).ok_or(
                FaceFacetError::Unsupported("a spline face without grid lines"),
            )?;
            scale = g.cell_scale.unwrap_or((1.0, 1.0));
            let v = GridLadder::listed(Direction::V, g.v, &b);
            let u = GridLadder::listed(Direction::U, g.u, &b);
            ladders = if r.min_edge_length() <= 0.0 {
                vec![v, u]
            } else {
                vec![u, v]
            };
        } else {
            let g = analytic_scale(surface, &b)
                .map_err(|_| FaceFacetError::Evaluation)?
                .ok_or(FaceFacetError::Unsupported("a grid for this surface"))?;
            let gs = GridSettings {
                surface_tol: s.surface_tol,
                max_edge_length: s.max_edge_length,
                normal_tol: s.normal_tol,
                max_grid_lines: r.max_grid_lines(),
                min_u_lines: 0,
                min_v_lines: 0,
                min_edge_length: r.min_edge_length(),
            };
            let aspect = if planar { 0.0 } else { s.grid_aspect_ratio };
            let grid = face_grid(&b, &g, &gs, aspect);
            scale = grid.scale;
            let v = GridLadder::equal(Direction::V, grid.v);
            let u = GridLadder::equal(Direction::U, grid.u);
            ladders = if r.min_edge_length() <= 0.0 {
                vec![v, u]
            } else {
                vec![u, v]
            };
        }
        update_boundary(&mut wf, &ladders, true);
    }
    // The kernel joins a face's holes to the loops around them before laying its grid,
    // and the grid then splits the joins.
    let (joined, holes) = join_holes(&mut wf.mesh, false, &NoTopology)?;
    if wf.needs_grid {
        build_grids(&mut wf, &ladders, 0 < joined, false);
    }
    let (sense, surf) = (wf.sense, wf.surface);
    let position = |uv: Point2| {
        let uv = if sense < 0 {
            Point2::new(-uv.x, uv.y)
        } else {
            uv
        };
        surf.evaluate(uv, 0)
            .map(|e| e.point)
            .unwrap_or(Point3::ORIGIN)
    };
    let mode = r.triangulation_mode();
    if mode != 0 {
        let conversion = r.conversion_mode() == 3;
        triangulate(
            &mut wf.mesh,
            fringe(mode as u32),
            conversion,
            holes,
            &NoTopology,
        )?;
        // The check after triangulation: the grid's splits on edge chords come off the
        // boundary again, and the face is triangulated again when that leaves a loop
        // the pass could not fan.
        let fan_more = conversion || mode == 1;
        if remove_loose_splits(&mut wf.mesh, LooseSource::Mesh, fan_more, &position) {
            triangulate(
                &mut wf.mesh,
                fringe(mode as u32),
                conversion,
                holes,
                &NoTopology,
            )?;
        }
        let min = r.min_edge_length();
        let normal = |uv: Point2| {
            let uv = if sense < 0 {
                Point2::new(-uv.x, uv.y)
            } else {
                uv
            };
            surf.normal_at_parameter(uv)
                .unwrap_or(Vector3::new(0.0, 0.0, 0.0))
        };
        let flips = FaceFlip {
            position: &position,
            normal: &normal,
            planar,
        };
        flip_face_triangles(&mut wf.mesh, true, scale, min, &flips);
    }
    // The kernel's grading passes come next when the refinement asks for grading, but they
    // are run with an edge-split threshold of 0 and never split an edge, so the setting
    // changes no mesh and they are left out.
    // Before the mesh is handed on: positions current, collapsed edges flagged.
    mark_short_edges(&mut wf.mesh, &position);
    mark_degenerate_loops(&mut wf.mesh);
    // The indexed mesh the render reads takes the polygons in strips and each is
    // split into a fan from the corner it starts at.
    output(&wf, surface, f.reversed)
}

/// The triangles of the working mesh, one vertex per point, as the render's indexed mesh
/// takes them: the polygons in the order the kernel hands them on (in strips), each split
/// into a fan from the corner it is handed on from, over its corners whose side has model
/// length.
fn output(
    wf: &WorkingFace<'_>,
    surface: &Surface,
    reversed: bool,
) -> Result<FaceMesh, FaceFacetError> {
    let mesh = &wf.mesh;
    let vertex = vertex_of(mesh);
    let mut index: HashMap<UseId, u32> = HashMap::new();
    let mut out = FaceMesh::default();
    for start in polygon_starts(mesh, SearchOrder::Strips) {
        let corners: Vec<UseId> = mesh
            .ring(start)
            .into_iter()
            .filter(|&u| mesh.get(u).flags & ON_BOX == 0)
            .collect();
        let mut ids = Vec::with_capacity(corners.len());
        for &u in &corners {
            let v = vertex[u];
            let next = out.positions.len() as u32;
            let i = *index.entry(v).or_insert(next);
            if i == next {
                let uv = wf.inverse(mesh.get(u).uv);
                let e = surface
                    .evaluate(uv, 0)
                    .map_err(|_| FaceFacetError::Evaluation)?;
                let n = surface
                    .normal_at_parameter(uv)
                    .map_err(|_| FaceFacetError::Evaluation)?;
                // A point of an edge's polyline is output where the edge has it.
                let at_edge = at_edge_point(mesh, u) && !mesh.get(u).position_stale;
                out.positions.push(if at_edge {
                    mesh.get(u).position
                } else {
                    e.point
                });
                out.normals.push(if reversed { -n } else { n });
                out.uvs.push(uv);
            }
            ids.push(i);
        }
        for k in 1..ids.len().saturating_sub(1) {
            out.triangles.push([ids[0], ids[k], ids[k + 1]]);
        }
    }
    Ok(out)
}

/// Facets every face of `body`, in the body's face order.
///
/// # Errors
/// A face that cannot be faceted (see [`FaceFacetError`]).
pub fn facet_body(body: &BRepBody, s: &FaceSettings) -> Result<Vec<FaceMesh>, FaceFacetError> {
    let points = edge_points(body, s)?;
    let edge_index: HashMap<EdgeId, usize> = body
        .edges()
        .into_iter()
        .enumerate()
        .map(|(i, e)| (e, i))
        .collect();
    body.faces()
        .into_iter()
        .map(|f| facet_face(body, f, s, &points, &edge_index))
        .collect()
}
