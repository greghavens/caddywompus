//! Face-level checks that look at the boundary's geometry around vertices:
//! the angular-sector test, the area of a planar face with no outer loop,
//! point loops lying on another loop, and the orientation of torus loops.

use std::f64::consts::{PI, TAU};

use cw_geom::Surface;
use cw_math::eval::{CurveEvaluator, SurfaceEvaluator};
use cw_math::{Point2, Point3, Vector3};

use crate::entities::Face;
use crate::error::FaceLoopProblem;
use crate::ids::{CoEdgeId, EdgeId, LoopId, VertexId};
use crate::loops::{LoopType, UvLoop};
use crate::topology::Topology;
use crate::validity::RESOLUTION;

/// One degree: the slack of the sector tests.
const ONE_DEGREE: f64 = PI / 180.0;

/// Edges shorter than this in parameter give no usable tangent.
const SHORT_RANGE: f64 = 1e-11;

/// The area under which a planar face encloses nothing (the square of the
/// modelling resolution).
const AREA_RESOLUTION: f64 = RESOLUTION * RESOLUTION;

/// The step from a torus loop into its face, for the orientation probe.
const TORUS_PROBE_STEP: f64 = 10.0 * RESOLUTION;

/// A co-edge's traversal: its edge, the vertex it ends at, and the curve
/// parameters at its ends.
struct Traversal {
    edge: EdgeId,
    end: VertexId,
    /// The edge's curve parameter at the co-edge's start and end, and +1 or
    /// -1 for the curve direction along the co-edge; `None` without a
    /// usable curve.
    params: Option<(f64, f64, f64)>,
}

fn traversal(topo: &Topology, id: CoEdgeId) -> Option<Traversal> {
    let coedge = topo.coedge(id)?;
    let edge = topo.edge(coedge.edge)?;
    let end = if coedge.forward { edge.end } else { edge.start };
    let params = edge.vertex_parameters().and_then(|(t0, t1)| {
        if (t1 - t0).abs() < SHORT_RANGE || !t0.is_finite() || !t1.is_finite() {
            return None;
        }
        let edge_sign = if edge.reversed { -1.0 } else { 1.0 };
        Some(if coedge.forward {
            (t0, t1, edge_sign)
        } else {
            (t1, t0, -edge_sign)
        })
    });
    Some(Traversal {
        edge: coedge.edge,
        end,
        params,
    })
}

/// The unit tangent of a co-edge's traversal at its start (`at_end` false)
/// or its end.
fn tangent(topo: &Topology, t: &Traversal, at_end: bool) -> Option<Vector3> {
    let (t_start, t_end, sign) = t.params?;
    let curve = topo.edge(t.edge)?.curve.as_ref()?;
    let d = curve
        .first_derivative(if at_end { t_end } else { t_start })
        .ok()?;
    (d * sign).try_normalized()
}

/// The face's outward normal at a point: the surface normal, flipped for a
/// reversed face.
fn face_normal(face: &Face, p: Point3) -> Option<Vector3> {
    let n = face.surface.normal_at_point(p).ok()?;
    let n = if face.reversed { -n } else { n };
    n.try_normalized()
}

/// The anticlockwise angle about `n` from `from` to `to`, in [0, 2π).
fn angle_about(n: Vector3, from: Vector3, to: Vector3) -> f64 {
    let a = n.dot(from.cross(to)).atan2(from.dot(to));
    if a < 0.0 { a + TAU } else { a }
}

/// The angular-sector test over a set of co-edges of one face. At every
/// vertex where two or more of the co-edges end, each incoming co-edge and
/// its successor in its loop bound a sector: the angle anticlockwise about
/// the face normal from the successor's direction to the reversed incoming
/// direction. A successor using the same edge as a different incoming
/// co-edge doubles back. A measurement within a degree of a straight turn
/// back (the departure running back along the arrival) is unusable: an own
/// sector so measured is left out, and so is another co-edge's departure.
/// Vertices on the closing seam of a direction that is closed but not
/// periodic are not tested. The test fails when one incoming co-edge's
/// sector reaches into another's by more than a degree, or when the usable
/// sectors add up to more than a full turn plus a degree.
fn sector_test(
    topo: &Topology,
    face: &Face,
    coedges: &[(CoEdgeId, CoEdgeId)],
) -> Option<FaceLoopProblem> {
    // Group the (incoming, successor) pairs by the vertex they meet at.
    let mut at_vertex: Vec<(VertexId, Vec<(CoEdgeId, CoEdgeId)>)> = Vec::new();
    for &(incoming, successor) in coedges {
        let Some(t) = traversal(topo, incoming) else {
            continue;
        };
        match at_vertex.iter_mut().find(|(v, _)| *v == t.end) {
            Some((_, list)) => list.push((incoming, successor)),
            None => at_vertex.push((t.end, vec![(incoming, successor)])),
        }
    }
    for (vertex, pairs) in at_vertex {
        if pairs.len() < 2 {
            continue;
        }
        for &(incoming, successor) in &pairs {
            if incoming != successor
                && let (Some(a), Some(b)) = (topo.coedge(incoming), topo.coedge(successor))
                && a.edge == b.edge
            {
                return Some(FaceLoopProblem::DoublesBack);
            }
        }
        let Some(p) = topo.vertex(vertex).map(|v| v.point) else {
            continue;
        };
        if on_non_periodic_seam(&face.surface, p) {
            continue;
        }
        let Some(n) = face_normal(face, p) else {
            continue;
        };
        // The reversed incoming direction and the outgoing direction of
        // every pair, where both tangents exist.
        let mut rays: Vec<Option<(Vector3, Vector3)>> = Vec::new();
        for &(incoming, successor) in &pairs {
            let ray = (|| {
                let ti = traversal(topo, incoming)?;
                let to = traversal(topo, successor)?;
                let back = -tangent(topo, &ti, true)?;
                let out = tangent(topo, &to, false)?;
                Some((back, out))
            })();
            rays.push(ray);
        }
        let mut total = 0.0;
        for i in 0..pairs.len() {
            let Some((back_i, out_i)) = rays[i] else {
                continue;
            };
            let sector = angle_about(n, out_i, back_i);
            if turns_back(sector) {
                continue;
            }
            total += sector;
            for (j, ray) in rays.iter().enumerate() {
                if j == i {
                    continue;
                }
                let Some((_, out_j)) = ray else {
                    continue;
                };
                let reach = angle_about(n, *out_j, back_i);
                if turns_back(reach) {
                    continue;
                }
                if reach < sector - ONE_DEGREE {
                    return Some(FaceLoopProblem::SectorOverlap);
                }
            }
        }
        if total > TAU + ONE_DEGREE {
            return Some(FaceLoopProblem::SectorOverlap);
        }
    }
    None
}

/// Whether a sector measured from the reversed arrival direction is within
/// a degree of zero or of a full turn: the departure runs back along the
/// arrival, so the measurement is unusable.
fn turns_back(sector: f64) -> bool {
    sector < ONE_DEGREE || sector > TAU - ONE_DEGREE
}

/// Whether `p` lies on the closing seam of a surface direction that is
/// closed but not periodic, within the resolution.
fn on_non_periodic_seam(surface: &Surface, p: Point3) -> bool {
    let Some(uv) = crate::loops::project_uv(surface, p) else {
        return false;
    };
    let (ur, vr) = (surface.u_range(), surface.v_range());
    let at = |q: Point2| {
        surface
            .point_at(q)
            .is_ok_and(|x| x.distance_to(p) <= RESOLUTION)
    };
    (surface.is_closed_in_u()
        && surface.period_u().is_none()
        && (at(Point2::new(ur.start, uv.y)) || at(Point2::new(ur.end, uv.y))))
        || (surface.is_closed_in_v()
            && surface.period_v().is_none()
            && (at(Point2::new(uv.x, vr.start)) || at(Point2::new(uv.x, vr.end))))
}

/// Every (co-edge, successor) pair of a loop.
fn loop_pairs(topo: &Topology, id: LoopId) -> Vec<(CoEdgeId, CoEdgeId)> {
    let coedges = topo.loop_coedges(id);
    let n = coedges.len();
    (0..n).map(|i| (coedges[i], coedges[(i + 1) % n])).collect()
}

/// The sector test of a face: over all its co-edges together, or, on a
/// torus, loop by loop (the first failing loop decides).
pub(crate) fn check_sectors(topo: &Topology, face: &Face) -> Option<FaceLoopProblem> {
    if matches!(face.surface, Surface::Torus(_)) {
        return face
            .loops
            .iter()
            .find_map(|&l| sector_test(topo, face, &loop_pairs(topo, l)));
    }
    let pairs: Vec<_> = face
        .loops
        .iter()
        .flat_map(|&l| loop_pairs(topo, l))
        .collect();
    sector_test(topo, face, &pairs)
}

/// Whether `p` is the singular point of a vortex surface, where loops may
/// meet: a torus whose tube just reaches its axis (the major and minor
/// radii within the resolution of each other), at its centre; or a surface
/// closed in one direction and singular at both ends of that direction.
pub(crate) fn at_vortex_point(surface: &Surface, p: Point3) -> bool {
    if let Surface::Torus(torus) = surface {
        return (torus.major_radius() - torus.minor_radius().abs()).abs() < RESOLUTION
            && torus.origin().distance_to(p) <= RESOLUTION;
    }
    let Some(uv) = crate::loops::project_uv(surface, p) else {
        return false;
    };
    let (ur, vr) = (surface.u_range(), surface.v_range());
    let singular_both = |list: &[f64], lo: f64, hi: f64| {
        list.iter().any(|&s| (s - lo).abs() <= RESOLUTION)
            && list.iter().any(|&s| (s - hi).abs() <= RESOLUTION)
    };
    let at = |q: Point2| {
        surface
            .point_at(q)
            .is_ok_and(|x| x.distance_to(p) <= RESOLUTION)
    };
    (surface.is_closed_in_u()
        && singular_both(surface.singularities_u().as_slice(), ur.start, ur.end)
        && (at(Point2::new(ur.start, uv.y)) || at(Point2::new(ur.end, uv.y))))
        || (surface.is_closed_in_v()
            && singular_both(surface.singularities_v().as_slice(), vr.start, vr.end)
            && (at(Point2::new(uv.x, vr.start)) || at(Point2::new(uv.x, vr.end))))
}

/// A loop of one curve-less co-edge lying on the boundary of another loop
/// of the face: its vertex within the resolution of another loop's vertex,
/// or of the interior of another loop's edge curve. A point loop at a vortex
/// point is exempt.
pub(crate) fn check_point_loops(topo: &Topology, face: &Face) -> Option<FaceLoopProblem> {
    for &l in &face.loops {
        let coedges = topo.loop_coedges(l);
        if coedges.len() != 1 {
            continue;
        }
        let Some(edge) = topo.coedge(coedges[0]).and_then(|c| topo.edge(c.edge)) else {
            continue;
        };
        if !edge.is_degenerate() {
            continue;
        }
        let Some(p) = topo.vertex(edge.start).map(|v| v.point) else {
            continue;
        };
        if at_vortex_point(&face.surface, p) {
            continue;
        }
        for &other in face.loops.iter().filter(|&&o| o != l) {
            for &c in topo.loop_coedges(other) {
                let Some(e) = topo.coedge(c).and_then(|c| topo.edge(c.edge)) else {
                    continue;
                };
                let on_vertex = [e.start, e.end].iter().any(|&v| {
                    topo.vertex(v)
                        .is_some_and(|v| v.point.distance_squared_to(p) <= RESOLUTION * RESOLUTION)
                });
                let on_curve = || {
                    let (Some(curve), Some(range)) = (e.curve.as_ref(), e.parameter_range()) else {
                        return false;
                    };
                    let Ok(t) = curve.parameter_at_point(p) else {
                        return false;
                    };
                    let widen = 1e-10;
                    t > range.start - widen
                        && t < range.end + widen
                        && curve
                            .point_at(t)
                            .is_ok_and(|q| q.distance_to(p) <= RESOLUTION)
                };
                if on_vertex || on_curve() {
                    return Some(FaceLoopProblem::PointLoopOnLoop);
                }
            }
        }
    }
    None
}

/// The signed area a planar face's loops enclose, positive for a boundary
/// running anticlockwise about the face's outward normal, from the loops'
/// boundary points in the plane.
pub(crate) fn planar_face_area(face: &Face, loops: &[Vec<crate::planar::Pt>]) -> f64 {
    let sign = if face.reversed { -1.0 } else { 1.0 };
    sign * loops
        .iter()
        .map(|points| crate::planar::signed_area(points))
        .sum::<f64>()
}

/// The area problem of a planar face none of whose loops is an outer loop
/// and one of whose loops is unclassifiable: zero area under the square of
/// the resolution, or negative area.
pub(crate) fn area_problem(area: f64) -> Option<bool> {
    if area < -AREA_RESOLUTION {
        Some(false)
    } else if area.abs() < AREA_RESOLUTION {
        Some(true)
    } else {
        None
    }
}

/// Whether the area check applies: no outer loop and at least one
/// unclassifiable loop.
pub(crate) fn area_check_applies(topo: &Topology, face: &Face) -> bool {
    let kinds: Vec<LoopType> = face
        .loops
        .iter()
        .map(|&l| crate::loops::loop_type(topo, l))
        .collect();
    !kinds.contains(&LoopType::Outer) && kinds.contains(&LoopType::Unknown)
}

/// The loops of a torus face that run the wrong way round: from the middle
/// of each of the loop's edges, a step of ten resolutions into the face
/// (across the co-edge, to its left about the face normal), projected back
/// onto the surface, must land inside the face for at least one edge.
pub(crate) fn torus_misoriented_loops(topo: &Topology, face: &Face) -> Vec<LoopId> {
    let uv_loops: Vec<UvLoop> = face
        .loops
        .iter()
        .filter_map(|&l| UvLoop::build(topo, l))
        .collect();
    let inside = |q: Point3| -> bool {
        let Some(uv) = crate::loops::project_uv(&face.surface, q) else {
            return false;
        };
        crate::loops::point_in_face(&uv_loops, uv) == Some(true)
    };
    let mut wrong = Vec::new();
    for &l in &face.loops {
        let mut probed = false;
        let mut landed = false;
        for &c in topo.loop_coedges(l) {
            let Some(t) = traversal(topo, c) else {
                continue;
            };
            let Some((t0, t1, sign)) = t.params else {
                continue;
            };
            let Some(curve) = topo.edge(t.edge).and_then(|e| e.curve.as_ref()) else {
                continue;
            };
            let mid = 0.5 * (t0 + t1);
            let (Ok(p), Ok(d)) = (curve.point_at(mid), curve.first_derivative(mid)) else {
                continue;
            };
            let (Some(n), Some(dir)) = (face_normal(face, p), (d * sign).try_normalized()) else {
                continue;
            };
            let Some(into) = n.cross(dir).try_normalized() else {
                continue;
            };
            let probe = p + into * TORUS_PROBE_STEP;
            let Some(uv) = crate::loops::project_uv(&face.surface, probe) else {
                continue;
            };
            let Ok(on) = face.surface.point_at(uv) else {
                continue;
            };
            probed = true;
            if inside(on) {
                landed = true;
                break;
            }
        }
        if probed && !landed {
            wrong.push(l);
        }
    }
    wrong
}
