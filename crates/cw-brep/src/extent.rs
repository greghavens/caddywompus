//! The exact extent of a body: the box spanned by the body's extreme points in the six
//! axis directions.
//!
//! The extreme of a body in a direction lies on a vertex, on an edge (at an end or where
//! the edge's tangent turns across the direction) or inside a face (where the face's
//! normal is parallel to the direction). Edges contribute their exact curve extents.
//! Faces contribute their interior critical points that lie within the face's trimmed
//! region: the sphere's poles along each axis, the torus's analytic extremes, and the
//! critical points of a NURBS surface found by sampling and Newton refinement. Planes,
//! cylinders and cones are straight along a family of lines, so their extremes always
//! lie on their boundary edges. A face without loops is the whole surface; a NURBS face
//! without loops also contributes its parameter-domain boundary.

use cw_geom::{Surface, Torus};
use cw_math::eval::{CurveEvaluator, SurfaceEvaluator};
use cw_math::{BoundingBox3, Point2, Point3, Vector3};
use cw_topology::{FaceId, Topology};

use crate::body::BRepBody;
use crate::kernel::curve_extent;

/// The axis directions, in the order +X, −X, +Y, −Y, +Z, −Z.
const DIRECTIONS: [Vector3; 6] = [
    Vector3::new(1.0, 0.0, 0.0),
    Vector3::new(-1.0, 0.0, 0.0),
    Vector3::new(0.0, 1.0, 0.0),
    Vector3::new(0.0, -1.0, 0.0),
    Vector3::new(0.0, 0.0, 1.0),
    Vector3::new(0.0, 0.0, -1.0),
];

/// Samples per parameter direction when searching a NURBS surface for critical points.
const NURBS_GRID: usize = 24;

/// Samples per coedge when mapping a loop into the surface's parameter plane.
const LOOP_SAMPLES: usize = 48;

/// The exact extent of a body, its reversed faces taken into account: those the body
/// marks reversed and those its topology marks reversed.
pub(crate) fn body_extent(body: &BRepBody) -> BoundingBox3 {
    let topo = body.topology();
    topology_extent(topo, &|f| {
        body.slot_is_param_reversed(f) || topo.face(f).is_some_and(|face| face.reversed)
    })
}

/// The exact extent of every vertex, edge and face of `topo`; the empty box for a
/// topology with no geometry. `reversed` names the faces whose normal runs opposite
/// their surface's normal, which puts their material on the other side of their loops.
pub(crate) fn topology_extent(topo: &Topology, reversed: &dyn Fn(FaceId) -> bool) -> BoundingBox3 {
    let parts = topo.parts();
    let mut points: Vec<Point3> = parts.vertices.iter().map(|v| v.point).collect();
    let mut extent = BoundingBox3::from_points(&points).unwrap_or(BoundingBox3::EMPTY);
    for edge in &parts.edges {
        let Some(curve) = edge.curve.as_ref() else {
            continue;
        };
        extent.combine(&curve_extent(curve));
    }
    points.clear();
    for index in 0..parts.faces.len() {
        let face_id = FaceId::new(index as u32);
        points.extend(face_interior_extremes(topo, face_id, reversed(face_id)));
    }
    if let Some(faces) = BoundingBox3::from_points(&points) {
        extent.combine(&faces);
    }
    extent
}

/// The exact extent of one face: its edges and the interior extremes of its surface
/// inside its loops. `None` for a face whose geometry has no extent (no loops on an
/// unbounded surface).
pub(crate) fn face_extent(
    topo: &Topology,
    face_id: FaceId,
    reversed: bool,
) -> Option<BoundingBox3> {
    let mut extent: Option<BoundingBox3> = None;
    let mut add = |b: BoundingBox3| match &mut extent {
        Some(e) => e.combine(&b),
        None => extent = Some(b),
    };
    for &loop_id in topo.face_loops(face_id) {
        for &c in topo.loop_coedges(loop_id) {
            let Some(edge) = topo.coedge(c).and_then(|c| topo.edge(c.edge)) else {
                continue;
            };
            for v in [edge.start, edge.end] {
                if let Some(vertex) = topo.vertex(v) {
                    add(BoundingBox3 {
                        min: vertex.point,
                        max: vertex.point,
                    });
                }
            }
            if let Some(curve) = &edge.curve {
                add(curve_extent(curve));
            }
        }
    }
    if let Some(b) = BoundingBox3::from_points(&face_interior_extremes(topo, face_id, reversed)) {
        add(b);
    }
    extent
}

/// The interior critical points of a face in the six axis directions that lie within
/// the face, plus the domain-boundary extremes of a loop-less open NURBS face.
fn face_interior_extremes(topo: &Topology, face_id: FaceId, reversed: bool) -> Vec<Point3> {
    let Some(face) = topo.face(face_id) else {
        return Vec::new();
    };
    let surface = &face.surface;
    let candidates: Vec<Point3> = match surface {
        Surface::Sphere(s) => {
            let (center, radius) = s.get_data();
            DIRECTIONS.iter().map(|&d| center + d * radius).collect()
        }
        Surface::Torus(t) => DIRECTIONS
            .iter()
            .filter_map(|&d| torus_extreme(t, d))
            .collect(),
        Surface::Nurbs(_) => {
            let mut pts = nurbs_critical_points(surface);
            if face.loops.is_empty() {
                pts.extend(domain_boundary_extremes(surface));
            }
            pts
        }
        // Straight along a family of lines: the extremes lie on the boundary edges.
        _ => Vec::new(),
    };
    if candidates.is_empty() || face.loops.is_empty() || full_bezier_domain(topo, face_id) {
        return candidates;
    }
    // Loops round a sphere's pole or a torus's seam have no plain polygon in the parameter
    // plane: the points are placed along the surface itself.
    if matches!(surface, Surface::Sphere(_) | Surface::Torus(_))
        && let Some(on) = crate::solid::points_on_face(topo, face_id, reversed, &candidates)
    {
        return on;
    }
    let Some(region) = FaceRegion::new(topo, face_id, reversed) else {
        return Vec::new();
    };
    candidates
        .into_iter()
        .filter(|&p| region.contains(p))
        .collect()
}

/// The point of a torus farthest along `d`. With unit axis `a`, tube centre
/// `O + R·r̂` and tube normal `cos ψ·r̂ + sin ψ·a`, the height along `d` is
/// `O·d + R(r̂·d) + r(cos ψ (r̂·d) + sin ψ (a·d))`; both terms grow with `r̂·d`, so the
/// extreme takes `r̂` along the part of `d` across the axis and `ψ = atan2(a·d, r̂·d)`.
pub(crate) fn torus_extreme(t: &Torus, d: Vector3) -> Option<Point3> {
    let (origin, axis, major, minor) = t.get_data();
    let a = axis.normalized();
    let across = d - a * d.dot(a);
    let r_hat = if across.length() > 1e-12 {
        across.normalized()
    } else {
        // Along the axis every radial direction is extreme: take the reference.
        t.reference_direction().normalized()
    };
    let (rd, ad) = (r_hat.dot(d), a.dot(d));
    let psi = ad.atan2(rd);
    let p = origin + r_hat * major + (r_hat * psi.cos() + a * psi.sin()) * minor;
    p.x.is_finite().then_some(p)
}

/// The interior critical points of a NURBS surface in the six axis directions: the
/// sampled grid's local extremes of `S·d`, refined by Newton's method on the gradient
/// (`S_u·d`, `S_v·d`) and kept when they converge inside the domain.
fn nurbs_critical_points(surface: &Surface) -> Vec<Point3> {
    let ur = surface.u_range();
    let vr = surface.v_range();
    if !(ur.start.is_finite() && ur.end.is_finite() && vr.start.is_finite() && vr.end.is_finite()) {
        return Vec::new();
    }
    let n = NURBS_GRID;
    let uv = |i: usize, j: usize| {
        Point2::new(
            ur.start + (ur.end - ur.start) * i as f64 / n as f64,
            vr.start + (vr.end - vr.start) * j as f64 / n as f64,
        )
    };
    let mut grid: Vec<Option<Point3>> = Vec::with_capacity((n + 1) * (n + 1));
    for i in 0..=n {
        for j in 0..=n {
            grid.push(surface.point_at(uv(i, j)).ok());
        }
    }
    let at = |i: usize, j: usize| grid[i * (n + 1) + j];
    let mut out = Vec::new();
    for d in DIRECTIONS {
        for i in 1..n {
            for j in 1..n {
                let Some(c) = at(i, j) else { continue };
                let h = c.as_vector().dot(d);
                let is_max = [(i - 1, j), (i + 1, j), (i, j - 1), (i, j + 1)]
                    .iter()
                    .all(|&(a, b)| at(a, b).is_none_or(|q| q.as_vector().dot(d) <= h));
                if !is_max {
                    continue;
                }
                // A knot can be a strict maximum where the second derivatives
                // used by Newton are one-sided or the Hessian is singular.
                out.push(newton_critical(surface, uv(i, j), d).unwrap_or(c));
            }
        }
    }
    out
}

/// Newton's method for `∇(S·d) = 0` from `start`; the point when it converges inside
/// the domain.
fn newton_critical(surface: &Surface, start: Point2, d: Vector3) -> Option<Point3> {
    let ur = surface.u_range();
    let vr = surface.v_range();
    let mut q = start;
    for _ in 0..50 {
        let der = surface.evaluate(q, 2).ok()?;
        let (gu, gv) = (der.du.dot(d), der.dv.dot(d));
        let (huu, huv, hvv) = (der.duu.dot(d), der.duv.dot(d), der.dvv.dot(d));
        let det = huu * hvv - huv * huv;
        if det.abs() < 1e-300 {
            return None;
        }
        let du = (gu * hvv - gv * huv) / det;
        let dv = (gv * huu - gu * huv) / det;
        q = Point2::new(q.x - du, q.y - dv);
        if !(ur.start..=ur.end).contains(&q.x) || !(vr.start..=vr.end).contains(&q.y) {
            return None;
        }
        if du.abs() <= 1e-14 * (1.0 + q.x.abs()) && dv.abs() <= 1e-14 * (1.0 + q.y.abs()) {
            break;
        }
    }
    let der = surface.evaluate(q, 1).ok()?;
    let tol = 1e-9 * (der.du.length() + der.dv.length()).max(1.0);
    (der.du.dot(d).abs() <= tol && der.dv.dot(d).abs() <= tol).then_some(der.point)
}

/// The extremes of the four parameter-domain boundary curves of an open surface.
fn domain_boundary_extremes(surface: &Surface) -> Vec<Point3> {
    let ur = surface.u_range();
    let vr = surface.v_range();
    let mut out = Vec::new();
    let sides: [(bool, f64); 4] = [
        (true, vr.start),
        (true, vr.end),
        (false, ur.start),
        (false, ur.end),
    ];
    for (along_u, fixed) in sides {
        let (lo, hi) = if along_u {
            (ur.start, ur.end)
        } else {
            (vr.start, vr.end)
        };
        let at = |t: f64| {
            let q = if along_u {
                Point2::new(t, fixed)
            } else {
                Point2::new(fixed, t)
            };
            surface.evaluate(q, 1).ok().map(|der| {
                let tangent = if along_u { der.du } else { der.dv };
                (der.point, tangent)
            })
        };
        let pieces = 256;
        let mut prev: Option<(f64, Point3, Vector3)> = None;
        for k in 0..=pieces {
            let t = lo + (hi - lo) * k as f64 / pieces as f64;
            let Some((p, tan)) = at(t) else { continue };
            if k == 0 || k == pieces {
                out.push(p);
            }
            if let Some((pt, _, ptan)) = prev {
                for axis in 0..3 {
                    let (fa, fb) = (coord(ptan, axis), coord(tan, axis));
                    if fb == 0. && fa != 0. {
                        out.push(p);
                    } else if fa * fb < 0.0 {
                        let (mut a, mut b, mut fa) = (pt, t, fa);
                        for _ in 0..80 {
                            let m = 0.5 * (a + b);
                            let Some((_, mt)) = at(m) else { break };
                            let fm = coord(mt, axis);
                            if (fm < 0.0) == (fa < 0.0) {
                                a = m;
                                fa = fm;
                            } else {
                                b = m;
                            }
                        }
                        if let Some((mp, _)) = at(0.5 * (a + b)) {
                            out.push(mp);
                        }
                    }
                }
            }
            prev = Some((t, p, tan));
        }
    }
    out
}

fn coord(v: Vector3, axis: usize) -> f64 {
    match axis {
        0 => v.x,
        1 => v.y,
        _ => v.z,
    }
}

/// One loop of a face mapped into the parameter plane, unwrapped across the periods.
pub(crate) struct ParamLoop {
    pub(crate) points: Vec<Point2>,
    /// The net change of u and of v around the loop: about ±period for a loop that wraps
    /// a periodic direction, about zero for a loop that closes in the plane.
    pub(crate) wrap_u: f64,
    pub(crate) wrap_v: f64,
}

/// An untrimmed Bézier patch has just four exact boundary isocurves. Verify
/// all the control points, not just corners: a different trim can share the
/// same endpoints. The integral can then use the parameter rectangle directly.
pub(crate) fn full_bezier_domain(topo: &Topology, slot: FaceId) -> bool {
    let Some(face) = topo.face(slot) else {
        return false;
    };
    let Surface::Nurbs(net) = &face.surface else {
        return false;
    };
    if net.is_periodic_u()
        || net.is_periodic_v()
        || net.is_rational()
        || net.control_point_count_u() != net.degree_u() + 1
        || net.control_point_count_v() != net.degree_v() + 1
        || face.loops.len() != 1
    {
        return false;
    }
    let sides = topo.loop_coedges(face.loops[0]);
    if sides.len() != 4 {
        return false;
    }
    let u = net.degree_u();
    let v = net.degree_v();
    let mut used = [false; 4];
    for &co in sides {
        let Some(edge) = topo.coedge(co).and_then(|c| topo.edge(c.edge)) else {
            return false;
        };
        let Some(cw_geom::Curve3D::Nurbs(spline)) = &edge.curve else {
            return false;
        };
        if edge.range.is_some()
            || spline.is_rational()
            || spline.control_point_count() != spline.degree() + 1
        {
            return false;
        }
        let points = spline.control_points();
        let Some(side) = (0..4).find(|&i| {
            let degree = if i % 2 == 0 { u } else { v };
            if used[i] || spline.degree() != degree {
                return false;
            }
            let point = |j| match i {
                0 => net.control_point(j, 0),
                1 => net.control_point(u, j),
                2 => net.control_point(j, v),
                _ => net.control_point(0, j),
            };
            [false, true].into_iter().any(|reverse| {
                points.iter().enumerate().all(|(i, p)| {
                    p.distance_to(point(if reverse { degree - i } else { i })) <= 1e-12
                })
            })
        }) else {
            return false;
        };
        used[side] = true;
    }
    true
}

/// A face's trimmed region in its surface's parameter plane: the material lies on the
/// left of every co-edge as seen from the face normal.
pub(crate) struct FaceRegion<'a> {
    surface: &'a Surface,
    pub(crate) loops: Vec<ParamLoop>,
    period_u: Option<f64>,
    period_v: Option<f64>,
    /// +1 when the parameter plane's orientation (`S_u × S_v`) agrees with the face
    /// normal, −1 when it is opposite.
    pub(crate) orientation: f64,
}

impl<'a> FaceRegion<'a> {
    pub(crate) fn new(topo: &'a Topology, face_id: FaceId, reversed: bool) -> Option<Self> {
        let face = topo.face(face_id)?;
        let surface = &face.surface;
        let period_u = surface.period_u();
        let period_v = surface.period_v();
        let mut loops = Vec::with_capacity(face.loops.len());
        // The four boundary rails are known in parameter space. Inverting
        // sampled 3-D points at every seam is both expensive and ambiguous.
        let whole = full_bezier_domain(topo, face_id);
        for &loop_id in &face.loops {
            if whole {
                let u = surface.u_range();
                let v = surface.v_range();
                let mut points = vec![
                    Point2::new(u.start, v.start),
                    Point2::new(u.end, v.start),
                    Point2::new(u.end, v.end),
                    Point2::new(u.start, v.end),
                ];
                if reversed {
                    points.reverse();
                }
                loops.push(ParamLoop {
                    points,
                    wrap_u: 0.,
                    wrap_v: 0.,
                });
                continue;
            }
            let mut pts3: Vec<Point3> = Vec::new();
            for &coedge_id in topo.loop_coedges(loop_id) {
                let coedge = topo.coedge(coedge_id)?;
                let edge = topo.edge(coedge.edge)?;
                let Some(curve) = edge.curve.as_ref() else {
                    if let Some(v) = topo.vertex(edge.start) {
                        pts3.push(v.point);
                    }
                    continue;
                };
                // The part of the curve the edge uses, run the way the co-edge
                // goes: along the curve when its sense and the edge's agree.
                let Some(range) = edge.parameter_range() else {
                    continue;
                };
                let along = coedge.forward != edge.reversed;
                for k in 0..LOOP_SAMPLES {
                    let f = k as f64 / LOOP_SAMPLES as f64;
                    let f = if along { f } else { 1.0 - f };
                    let t = range.start + (range.end - range.start) * f;
                    if let Ok(der) = curve.evaluate(t, 0) {
                        pts3.push(der.point);
                    }
                }
            }
            let mut points: Vec<Point2> = Vec::with_capacity(pts3.len());
            for p in pts3 {
                let Ok(mut q) = surface.parameter_at_point(p) else {
                    continue;
                };
                if let Some(prev) = points.last() {
                    q = Point2::new(
                        unwrap_near(q.x, prev.x, period_u),
                        unwrap_near(q.y, prev.y, period_v),
                    );
                }
                points.push(q);
            }
            if points.len() < 2 {
                continue;
            }
            // Close the loop: the step from the last point back to the first.
            let first = points[0];
            let last = points[points.len() - 1];
            let closing = Point2::new(
                unwrap_near(first.x, last.x, period_u),
                unwrap_near(first.y, last.y, period_v),
            );
            let wrap_u = closing.x - first.x;
            let wrap_v = closing.y - first.y;
            loops.push(ParamLoop {
                points,
                wrap_u,
                wrap_v,
            });
        }
        if loops.is_empty() {
            return None;
        }
        let ur = surface.u_range();
        let vr = surface.v_range();
        // The orientation sample: the middle of a bounded range, one unit inside a range
        // bounded on one side only (its bound can be a point where the surface collapses,
        // such as a cone apex, where the parameter plane has no orientation).
        let inner = |a: f64, b: f64| match (a.is_finite(), b.is_finite()) {
            (true, false) => a + 1.0,
            (false, true) => b - 1.0,
            _ => finite_mid(a, b),
        };
        let mid = Point2::new(inner(ur.start, ur.end), inner(vr.start, vr.end));
        let orientation = surface
            .evaluate(mid, 1)
            .ok()
            .and_then(|der| {
                let n = surface.normal_at_parameter(mid).ok()?;
                Some(if der.du.cross(der.dv).dot(n) < 0.0 {
                    -1.0
                } else {
                    1.0
                })
            })
            .unwrap_or(1.0)
            * if reversed { -1.0 } else { 1.0 };
        Some(Self {
            surface,
            loops,
            period_u,
            period_v,
            orientation,
        })
    }

    /// True when `p` (a point on the surface) lies on the material side of every loop.
    pub(crate) fn contains(&self, p: Point3) -> bool {
        let Ok(q) = self.surface.parameter_at_point(p) else {
            return false;
        };
        self.loops.iter().all(|l| self.on_material_side(l, q))
    }

    fn on_material_side(&self, l: &ParamLoop, q: Point2) -> bool {
        let wraps_u = self
            .period_u
            .is_some_and(|p| (l.wrap_u.abs() - p).abs() < 0.25 * p);
        let wraps_v = self
            .period_v
            .is_some_and(|p| (l.wrap_v.abs() - p).abs() < 0.25 * p);
        if wraps_u {
            // The loop runs once around u: the material is above it (+v) when it runs
            // towards +u, below it otherwise.
            let Some(v_on) = crossing_value(&l.points, q.x, self.period_u, true) else {
                return false;
            };
            let up = l.wrap_u * self.orientation > 0.0;
            return (q.y > v_on) == up;
        }
        if wraps_v {
            // Around v: the left of +v is −u.
            let Some(u_on) = crossing_value(&l.points, q.y, self.period_v, false) else {
                return false;
            };
            let left = l.wrap_v * self.orientation > 0.0;
            return (q.x < u_on) == left;
        }
        // A loop closed in the plane: counter-clockwise (after orientation) bounds the
        // material inside it, clockwise bounds a hole.
        let area = signed_area(&l.points) * self.orientation;
        let q = shift_into(q, &l.points, self.period_u, self.period_v);
        let inside = winding_number(&l.points, q) != 0;
        if area > 0.0 { inside } else { !inside }
    }
}

pub(crate) fn finite_mid(a: f64, b: f64) -> f64 {
    match (a.is_finite(), b.is_finite()) {
        (true, true) => 0.5 * (a + b),
        (true, false) => a,
        (false, true) => b,
        (false, false) => 0.0,
    }
}

/// `value` moved by whole periods to lie nearest `reference`.
pub(crate) fn unwrap_near(value: f64, reference: f64, period: Option<f64>) -> f64 {
    match period {
        Some(p) if p > 0.0 => value + ((reference - value) / p).round() * p,
        _ => value,
    }
}

/// `q` moved by whole periods into the parameter box of `points`, when the surface is
/// periodic.
fn shift_into(q: Point2, points: &[Point2], pu: Option<f64>, pv: Option<f64>) -> Point2 {
    let (mut umin, mut umax, mut vmin, mut vmax) = (
        f64::INFINITY,
        f64::NEG_INFINITY,
        f64::INFINITY,
        f64::NEG_INFINITY,
    );
    for p in points {
        umin = umin.min(p.x);
        umax = umax.max(p.x);
        vmin = vmin.min(p.y);
        vmax = vmax.max(p.y);
    }
    Point2::new(
        unwrap_near(q.x, 0.5 * (umin + umax), pu),
        unwrap_near(q.y, 0.5 * (vmin + vmax), pv),
    )
}

/// The other parameter of a wrapping loop where it crosses `at` (u when `along_u`,
/// else v), taken modulo the period.
fn crossing_value(points: &[Point2], at: f64, period: Option<f64>, along_u: bool) -> Option<f64> {
    let p = period?;
    let n = points.len();
    for k in 0..n {
        let a = points[k];
        let b = points[(k + 1) % n];
        let (a0, a1, b0) = if along_u {
            (a.x, a.y, b.x)
        } else {
            (a.y, a.x, b.y)
        };
        let b1 = if along_u { b.y } else { b.x };
        // The closing step may jump a whole period: bring b next to a.
        let b0 = unwrap_near(b0, a0, Some(p));
        let (lo, hi) = if a0 <= b0 { (a0, b0) } else { (b0, a0) };
        if hi - lo <= 0.0 {
            continue;
        }
        let target = unwrap_near(at, 0.5 * (lo + hi), Some(p));
        if (lo..=hi).contains(&target) {
            let f = (target - a0) / (b0 - a0);
            return Some(a1 + (b1 - a1) * f);
        }
    }
    None
}

fn signed_area(points: &[Point2]) -> f64 {
    let n = points.len();
    let mut twice = 0.0;
    for k in 0..n {
        let a = points[k];
        let b = points[(k + 1) % n];
        twice += a.x * b.y - b.x * a.y;
    }
    0.5 * twice
}

fn winding_number(points: &[Point2], q: Point2) -> i32 {
    let n = points.len();
    let mut w = 0;
    for k in 0..n {
        let a = points[k];
        let b = points[(k + 1) % n];
        let cross = (b.x - a.x) * (q.y - a.y) - (q.x - a.x) * (b.y - a.y);
        if a.y <= q.y {
            if b.y > q.y && cross > 0.0 {
                w += 1;
            }
        } else if b.y <= q.y && cross < 0.0 {
            w -= 1;
        }
    }
    w
}

impl BRepBody {
    /// The exact axis-aligned extent of the body's geometry, computed afresh
    /// (the stored [`BRepBody::bounding_box`] is the extent an operation last
    /// recorded).
    #[must_use]
    pub fn exact_extent(&self) -> BoundingBox3 {
        body_extent(self)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use cw_geom::{Circle3D, Curve3D, Plane, Sphere};

    #[test]
    fn loopless_sphere_and_torus_span_their_poles() {
        let mut topo = Topology::new();
        let body = topo.add_body();
        let lump = topo.add_lump(body).expect("lump");
        let shell = topo.add_shell(lump, true).expect("shell");
        topo.add_face(
            Surface::Sphere(Sphere::create(Point3::new(1.0, 2.0, 3.0), 2.0).expect("sphere")),
            shell,
        )
        .expect("face");
        let ext = topology_extent(&topo, &|_| false);
        assert!(ext.min.distance_to(Point3::new(-1.0, 0.0, 1.0)) < 1e-12);
        assert!(ext.max.distance_to(Point3::new(3.0, 4.0, 5.0)) < 1e-12);

        let mut topo = Topology::new();
        let body = topo.add_body();
        let lump = topo.add_lump(body).expect("lump");
        let shell = topo.add_shell(lump, true).expect("shell");
        let axis = Vector3::new(0.0, 1.0, 1.0);
        topo.add_face(
            Surface::Torus(Torus::create(Point3::ORIGIN, axis, 2.0, 0.5).expect("torus")),
            shell,
        )
        .expect("face");
        let ext = topology_extent(&topo, &|_| false);
        // Along X the torus reaches R + r; along Y and Z (45° to the axis) it reaches
        // R·cos45° + r.
        assert!((ext.max.x - 2.5).abs() < 1e-12);
        let yz = 2.0 * std::f64::consts::FRAC_1_SQRT_2 + 0.5;
        assert!((ext.max.y - yz).abs() < 1e-12 && (ext.min.z + yz).abs() < 1e-12);
    }

    #[test]
    fn a_circle_edge_spans_its_full_extent() {
        let mut topo = Topology::new();
        let body = topo.add_body();
        let lump = topo.add_lump(body).expect("lump");
        let shell = topo.add_shell(lump, false).expect("shell");
        let face = topo
            .add_face(
                Surface::Plane(Plane::create(Point3::ORIGIN, Vector3::Z).expect("plane")),
                shell,
            )
            .expect("face");
        let lp = topo.add_loop(face).expect("loop");
        let circle = Circle3D::create_by_center(Point3::ORIGIN, Vector3::Z, 1.0).expect("circle");
        let seam = topo.add_vertex(Point3::new(1.0, 0.0, 0.0));
        let edge = topo
            .add_edge(Curve3D::Circle(circle), seam, seam)
            .expect("edge");
        topo.add_coedge(edge, lp, true).expect("coedge");
        let ext = topology_extent(&topo, &|_| false);
        assert!(ext.min.distance_to(Point3::new(-1.0, -1.0, 0.0)) < 1e-9);
        assert!(ext.max.distance_to(Point3::new(1.0, 1.0, 0.0)) < 1e-9);
    }

    #[test]
    fn a_sphere_face_keeps_only_the_poles_inside_its_loop() {
        // The unit sphere trimmed by the equator running counter-clockwise about +Z:
        // the material lies on the left of the co-edge seen from outside, the northern
        // hemisphere, so the north pole counts and the south pole does not.
        for (forward, top, bottom) in [(true, 1.0, 0.0), (false, 0.0, -1.0)] {
            let mut topo = Topology::new();
            let body = topo.add_body();
            let lump = topo.add_lump(body).expect("lump");
            let shell = topo.add_shell(lump, false).expect("shell");
            let face = topo
                .add_face(
                    Surface::Sphere(Sphere::create(Point3::ORIGIN, 1.0).expect("sphere")),
                    shell,
                )
                .expect("face");
            let lp = topo.add_loop(face).expect("loop");
            let circle =
                Circle3D::create_by_center(Point3::ORIGIN, Vector3::Z, 1.0).expect("circle");
            let seam = topo.add_vertex(Point3::ORIGIN + circle.reference_vector());
            let edge = topo
                .add_edge(Curve3D::Circle(circle), seam, seam)
                .expect("edge");
            topo.add_coedge(edge, lp, forward).expect("coedge");
            let ext = topology_extent(&topo, &|_| false);
            assert!((ext.max.z - top).abs() < 1e-9, "max z {}", ext.max.z);
            assert!((ext.min.z - bottom).abs() < 1e-9, "min z {}", ext.min.z);
        }
    }
}
