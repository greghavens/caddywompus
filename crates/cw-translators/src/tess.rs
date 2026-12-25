//! The B-Rep faceter behind the mesh writers (`EditableASMTessellationSettings`,
//! translators-and-derivatives.md §2.6).
//!
//! The reference mesher is not specified (its output is compared with geometric
//! tolerance, not bytes, D-TD-1); this faceter honours the settled controls — chord
//! deviation (`SurfaceTolerance`), normal deviation (`NormalTolerance`, degrees) and the
//! maximum edge length — and produces watertight output: every edge is stroked once and
//! both faces that share it use the same points.
//!
//! Per face:
//!
//! 1. each loop is collected from its co-edges' strokes and mapped to the surface's
//!    parameter plane; periodic directions are unwrapped;
//! 2. the parameter-plane domain is built: loops that close in the parameter plane become
//!    an outer ring with holes; two loops that wind once around a periodic direction (a
//!    cylinder or cone band) are joined across the seam; one winding loop is closed
//!    against the pole it encloses (a cone apex, a sphere cap); a face without loops
//!    covers the whole periodic domain (sphere, torus);
//! 3. the domain is ear-clipped (holes bridged to the outer ring);
//! 4. curved faces are refined: a triangle whose centre or interior edges deviate from
//!    the surface by more than the chord tolerance, whose interior edges exceed the
//!    maximum length, or whose corner normals differ by more than the normal tolerance
//!    gets a point at its centre, and Lawson flips keep the triangulation Delaunay in a
//!    locally isotropic parameter metric; loop edges are never flipped.
//!
//! The face sense follows the outer loop's orientation (counter-clockwise about the
//! outward normal), so triangles wind counter-clockwise seen from outside.

use std::collections::{HashMap, HashSet};

use cw_brep::BRepBody;
use cw_geom::Surface;
use cw_math::eval::{CurveEvaluator, SurfaceEvaluator};
use cw_math::{Point2, Point3, Vector3};
use cw_topology::{EdgeId, FaceId};

use crate::atf::model::AtfMesh;
use crate::atf::settings::TessellationSettings;
use crate::error::{Result, TranslatorError};

/// The resolved faceting controls.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FacetSettings {
    /// Maximum chord deviation, cm (strictly positive).
    pub chord_tolerance: f64,
    /// Maximum angle between corner normals of one triangle, radians (0 = no limit).
    pub normal_tolerance: f64,
    /// Maximum triangle edge length, cm (0 = no limit).
    pub max_edge_length: f64,
}

/// The faceter's own chord tolerance, used when the settings leave it unset: this
/// fraction of the body's bounding-box diagonal.
pub const DEFAULT_CHORD_FRACTION: f64 = 1.0 / 1000.0;

/// The lower bound of any resolved chord tolerance, cm.
pub const MIN_CHORD_TOLERANCE: f64 = 1e-5;

/// Points inserted per face before refinement stops.
const MAX_FACE_POINTS: usize = 40_000;

impl FacetSettings {
    /// Resolves `settings` for a body whose bounding-box diagonal is `diagonal` (cm).
    #[must_use]
    pub fn resolve(settings: &TessellationSettings, diagonal: f64) -> Self {
        let scaled = |v: f64, relative: bool| if relative { v * diagonal } else { v };
        let chord = if settings.surface_tolerance > 0.0 && settings.surface_tolerance.is_finite() {
            scaled(
                settings.surface_tolerance,
                settings.surface_tolerance_relative,
            )
        } else {
            diagonal * DEFAULT_CHORD_FRACTION
        };
        Self {
            chord_tolerance: chord.max(MIN_CHORD_TOLERANCE),
            normal_tolerance: if settings.normal_tolerance > 0.0 {
                settings.normal_tolerance.to_radians()
            } else {
                0.0
            },
            max_edge_length: if settings.max_edge_length > 0.0
                && settings.max_edge_length.is_finite()
            {
                scaled(settings.max_edge_length, settings.max_edge_length_relative)
            } else {
                0.0
            },
        }
    }
}

/// Facets a whole body. The mesh carries per-vertex normals and the source face index of
/// every triangle (`face_segments`, the body's face order).
///
/// # Errors
/// A face whose surface or edges cannot be evaluated.
pub fn tessellate_body(body: &BRepBody, settings: &TessellationSettings) -> Result<AtfMesh> {
    let bb = body.bounding_box();
    let diagonal = bb.min.distance_to(bb.max);
    let diagonal = if diagonal.is_finite() && diagonal > 0.0 {
        diagonal
    } else {
        1.0
    };
    let s = FacetSettings::resolve(settings, diagonal);
    let mut strokes: HashMap<EdgeId, Vec<Point3>> = HashMap::new();
    for e in body.edges() {
        strokes.insert(e, stroke_edge(body, e, &s)?);
    }
    let mut mesh = AtfMesh::default();
    for (index, f) in body.faces().into_iter().enumerate() {
        let mut face_mesh = tessellate_face(body, f, &strokes, &s)?;
        if face_mesh.triangles.is_empty() {
            continue;
        }
        let index = u32::try_from(index).unwrap_or(u32::MAX);
        face_mesh.face_segments = vec![index; face_mesh.triangles.len()];
        mesh.append(&face_mesh);
    }
    Ok(mesh)
}

/// The polyline of one edge from its start vertex to its end vertex.
fn stroke_edge(body: &BRepBody, id: EdgeId, s: &FacetSettings) -> Result<Vec<Point3>> {
    let topo = body.topology();
    let edge = topo
        .edge(id)
        .ok_or_else(|| TranslatorError::invalid("dangling edge"))?;
    let p0 = topo
        .vertex(edge.start)
        .map(|v| v.point)
        .unwrap_or(Point3::new(0.0, 0.0, 0.0));
    let p1 = topo.vertex(edge.end).map(|v| v.point).unwrap_or(p0);
    // A pole edge has no curve: its polyline is its two ends.
    let Some(curve) = edge.curve.as_ref() else {
        return Ok(vec![p0, p1]);
    };
    let fail = |e| TranslatorError::failed(format!("edge evaluation: {e:?}"));
    let mut t0 = curve.parameter_at_point(p0).map_err(fail)?;
    let mut t1 = curve.parameter_at_point(p1).map_err(fail)?;
    if let Some(period) = curve.period() {
        let closed = p0.distance_to(p1) <= 1e-9 || edge.start == edge.end;
        if closed {
            // A closed edge runs once round from its vertex.
            t1 = t0 + period;
        } else if t1 <= t0 {
            t1 += period;
        }
    } else if edge.start == edge.end || p0.distance_to(p1) <= 1e-9 {
        // A closed edge on a bounded curve (a full arc or a closed spline) runs over the
        // whole curve: both end points project to the same parameter.
        let r = curve.parameter_range();
        t0 = r.start;
        t1 = r.end;
    } else if t1 < t0 {
        std::mem::swap(&mut t0, &mut t1);
    }
    let mut pts = Vec::new();
    curve
        .strokes(t0, t1, s.chord_tolerance, &mut pts)
        .map_err(fail)?;
    // `strokes` may run in the opposite direction when the parameters were swapped.
    if pts.len() >= 2
        && pts[0].distance_to(p1) < pts[0].distance_to(p0)
        && p0.distance_to(p1) > 1e-9
    {
        pts.reverse();
    }
    if pts.len() < 2 {
        pts = vec![p0, p1];
    }
    let last = pts.len() - 1;
    pts[0] = p0;
    pts[last] = p1;
    if s.max_edge_length > 0.0 {
        pts = split_long_segments(curve, &pts, s.max_edge_length);
        let last = pts.len() - 1;
        pts[0] = p0;
        pts[last] = p1;
    }
    Ok(pts)
}

/// Inserts curve points into segments longer than `max_len`.
fn split_long_segments(curve: &cw_geom::Curve3D, pts: &[Point3], max_len: f64) -> Vec<Point3> {
    let mut out = vec![pts[0]];
    for w in pts.windows(2) {
        let len = w[0].distance_to(w[1]);
        let n = (len / max_len).ceil().max(1.0) as usize;
        for k in 1..n {
            let lin = w[0] + (w[1] - w[0]) * (k as f64 / n as f64);
            // Project the linear point back onto the curve.
            let p = curve
                .parameter_at_point(lin)
                .ok()
                .and_then(|t| curve.evaluate(t, 0).ok())
                .map_or(lin, |d| d.point);
            out.push(p);
        }
        out.push(w[1]);
    }
    out
}

/// A parameter-plane point with its 3D position.
#[derive(Clone, Copy, Debug)]
struct Vtx {
    uv: Point2,
    xyz: Point3,
}

struct Domain {
    verts: Vec<Vtx>,
    /// The outer ring and the holes as vertex indices (outer counter-clockwise).
    outer: Vec<usize>,
    holes: Vec<Vec<usize>>,
    /// Boundary edges that must not be flipped (undirected).
    constrained: HashSet<(usize, usize)>,
}

fn signed_area(verts: &[Vtx], ring: &[usize]) -> f64 {
    let mut a = 0.0;
    for i in 0..ring.len() {
        let p = verts[ring[i]].uv;
        let q = verts[ring[(i + 1) % ring.len()]].uv;
        a += p.x * q.y - q.x * p.y;
    }
    a * 0.5
}

/// The period of a surface along u: its own, or the length of its u range when the
/// surface closes on itself there (a spline whose first and last parameter lines
/// coincide, such as the spline form of an elliptic cylinder). Faces on such a surface
/// cross the closing line like a seam.
fn period_u(surface: &Surface) -> Option<f64> {
    surface.period_u().or_else(|| closed_length(surface, true))
}

/// As [`period_u`], along v.
fn period_v(surface: &Surface) -> Option<f64> {
    surface.period_v().or_else(|| closed_length(surface, false))
}

/// The range length along one direction when the surface's two end lines in that
/// direction coincide.
fn closed_length(surface: &Surface, along_u: bool) -> Option<f64> {
    let (r, other) = if along_u {
        (surface.u_range(), surface.v_range())
    } else {
        (surface.v_range(), surface.u_range())
    };
    let finite = |i: cw_math::Interval| i.start.is_finite() && i.end.is_finite() && i.end > i.start;
    if !finite(r) || !finite(other) {
        return None;
    }
    let mut size: f64 = 0.0;
    let mut gap: f64 = 0.0;
    for k in 0..=6 {
        let o = other.start + (other.end - other.start) * f64::from(k) / 6.0;
        let at = |t: f64| {
            let uv = if along_u {
                Point2::new(t, o)
            } else {
                Point2::new(o, t)
            };
            surface.evaluate(uv, 0).ok().map(|d| d.point)
        };
        let (a, b, m) = (at(r.start)?, at(r.end)?, at((r.start + r.end) / 2.0)?);
        gap = gap.max(a.distance_to(b));
        size = size.max(a.distance_to(m));
    }
    (size > 0.0 && gap <= 1e-9 * (1.0 + size)).then_some(r.end - r.start)
}

/// Wraps a parameter into the surface's natural range (periodic) or clamps it.
fn wrap(t: f64, range: cw_math::Interval, period: Option<f64>) -> f64 {
    match period {
        Some(p) if range.start.is_finite() => range.start + (t - range.start).rem_euclid(p),
        _ => {
            if range.start.is_finite() || range.end.is_finite() {
                t.clamp(range.start, range.end)
            } else {
                t
            }
        }
    }
}

/// The parameters of a point on or near a surface. A spline surface answers its closest
/// point's parameters (its own lookup refuses a point off the surface by more than the
/// point tolerance, and boundary points sampled from edge curves can be); the analytic
/// surfaces project.
pub(crate) fn surface_param(
    surface: &Surface,
    p: Point3,
) -> std::result::Result<Point2, cw_math::eval::EvalError> {
    match surface {
        Surface::Nurbs(n) => Ok(n.closest_parameters(p)),
        other => other.parameter_at_point(p),
    }
}

fn eval_surface(surface: &Surface, uv: Point2) -> Option<(Point3, Vector3)> {
    let u = wrap(uv.x, surface.u_range(), period_u(surface));
    let v = wrap(uv.y, surface.v_range(), period_v(surface));
    let p = Point2::new(u, v);
    let d = surface.evaluate(p, 1).ok()?;
    let n = surface
        .normal_at_parameter(p)
        .ok()
        .and_then(|n| n.try_normalized())
        .unwrap_or(Vector3::new(0.0, 0.0, 0.0));
    Some((d.point, n))
}

/// Whether the surface's normal is `∂S/∂u × ∂S/∂v` (true) or the opposite (false): the
/// kernel's surfaces of revolution and ruled surfaces take their normal the other way
/// round from planes and splines. Sampled at `uv` and, where the derivatives vanish
/// there (a pole), at points around it.
pub(crate) fn uv_is_right_handed(surface: &Surface, uv: Point2) -> bool {
    let probe = |uv: Point2| -> Option<f64> {
        let u = wrap(uv.x, surface.u_range(), period_u(surface));
        let v = wrap(uv.y, surface.v_range(), period_v(surface));
        let p = Point2::new(u, v);
        let d = surface.evaluate(p, 1).ok()?;
        let n = surface.normal_at_parameter(p).ok()?;
        let x = d.du.cross(d.dv).dot(n);
        (x.abs() > 1e-300 && x.is_finite()).then_some(x)
    };
    let mut tries = vec![uv];
    for k in 1..=8 {
        let a = f64::from(k) * 0.37;
        let r = 1e-3 * f64::from(k);
        tries.push(Point2::new(uv.x + r * a.cos(), uv.y + r * a.sin()));
    }
    tries.into_iter().find_map(probe).is_none_or(|x| x > 0.0)
}

/// Unwraps a closed list of parameters in place; returns the total winding (in periods).
fn unwrap(values: &mut [f64], period: Option<f64>) -> i64 {
    let Some(p) = period else { return 0 };
    for i in 1..values.len() {
        let mut d = values[i] - values[i - 1];
        while d > p / 2.0 {
            values[i] -= p;
            d -= p;
        }
        while d < -p / 2.0 {
            values[i] += p;
            d += p;
        }
    }
    // The closing step from the last back to the first point.
    if values.len() < 2 {
        return 0;
    }
    let close = values[0] - values[values.len() - 1];
    let mut wrapped = close;
    while wrapped > p / 2.0 {
        wrapped -= p;
    }
    while wrapped < -p / 2.0 {
        wrapped += p;
    }
    -(((close - wrapped) / p).round() as i64)
}

fn loop_points(
    body: &BRepBody,
    l: cw_topology::LoopId,
    strokes: &HashMap<EdgeId, Vec<Point3>>,
) -> Vec<Point3> {
    let topo = body.topology();
    let mut pts: Vec<Point3> = Vec::new();
    for &ce in topo.loop_coedges(l) {
        let Some(co) = topo.coedge(ce) else { continue };
        let Some(s) = strokes.get(&co.edge) else {
            continue;
        };
        let seq: Vec<Point3> = if co.forward {
            s.clone()
        } else {
            s.iter().rev().copied().collect()
        };
        for p in seq {
            if pts.last().is_none_or(|q: &Point3| q.distance_to(p) > 1e-12) {
                pts.push(p);
            }
        }
    }
    if pts.len() > 1 && pts[0].distance_to(pts[pts.len() - 1]) <= 1e-12 {
        pts.pop();
    }
    pts
}

/// Opens the loop points that sit on a surface pole. The pole is one point of the
/// surface but a whole line of the parameter plane, and the parameter its inversion
/// answers along that line is arbitrary; a loop through it runs along the line, from the
/// parameter it arrives with to the one it leaves with. Each such point becomes those two.
fn open_poles(surface: &Surface, pts: &[Point3], uv: &[Point2]) -> (Vec<Point3>, Vec<Point2>) {
    let n = pts.len();
    if n < 3 {
        return (pts.to_vec(), uv.to_vec());
    }
    let at = |q: Point2| eval_surface(surface, q).map(|x| x.0);
    let size = pts
        .iter()
        .fold(0.0_f64, |m, p| m.max(p.distance_to(pts[0])))
        .max(1e-9);
    // Which parameter is free at a point: 1 when moving `v` leaves it in place, 0 for `u`.
    let free = |q: Point2| -> Option<usize> {
        let p = at(q)?;
        let still = |d: Point2| at(d).is_some_and(|x| x.distance_to(p) <= size * 1e-9);
        if still(Point2::new(q.x, q.y + 0.5)) && still(Point2::new(q.x, q.y - 0.5)) {
            Some(1)
        } else if still(Point2::new(q.x + 0.5, q.y)) && still(Point2::new(q.x - 0.5, q.y)) {
            Some(0)
        } else {
            None
        }
    };
    let (mut out_p, mut out_uv) = (Vec::with_capacity(n + 2), Vec::with_capacity(n + 2));
    for i in 0..n {
        let Some(k) = free(uv[i]) else {
            out_p.push(pts[i]);
            out_uv.push(uv[i]);
            continue;
        };
        let (prev, next) = (uv[(i + n - 1) % n], uv[(i + 1) % n]);
        let with = |q: Point2, from: Point2| {
            if k == 1 {
                Point2::new(q.x, from.y)
            } else {
                Point2::new(from.x, q.y)
            }
        };
        out_p.push(pts[i]);
        out_uv.push(with(uv[i], prev));
        out_p.push(pts[i]);
        out_uv.push(with(uv[i], next));
    }
    (out_p, out_uv)
}

fn build_domain(
    body: &BRepBody,
    face: FaceId,
    surface: &Surface,
    strokes: &HashMap<EdgeId, Vec<Point3>>,
    s: &FacetSettings,
) -> Result<Option<Domain>> {
    let topo = body.topology();
    let (pu, pv) = (period_u(surface), period_v(surface));
    let param = |p: Point3| {
        surface_param(surface, p)
            .map_err(|e| TranslatorError::failed(format!("surface parameter: {e:?}")))
    };
    let mut verts: Vec<Vtx> = Vec::new();
    // (ring, winding in u, winding in v)
    let mut rings: Vec<(Vec<usize>, i64, i64)> = Vec::new();
    // Parameter points of degenerate (single-point) loops: surface poles.
    let mut poles: Vec<Point2> = Vec::new();
    let mut constrained = HashSet::new();
    for &l in topo.face_loops(face) {
        let pts = loop_points(body, l, strokes);
        if pts.len() == 1 {
            poles.push(param(pts[0])?);
            continue;
        }
        if pts.len() < 2 {
            continue;
        }
        let raw: Vec<Point2> = pts.iter().map(|&p| param(p)).collect::<Result<_>>()?;
        let (pts, raw) = open_poles(surface, &pts, &raw);
        let mut us: Vec<f64> = raw.iter().map(|uv| uv.x).collect();
        let mut vs: Vec<f64> = raw.iter().map(|uv| uv.y).collect();
        let wu = unwrap(&mut us, pu);
        let wv = unwrap(&mut vs, pv);
        let base = verts.len();
        for (i, &p) in pts.iter().enumerate() {
            verts.push(Vtx {
                uv: Point2::new(us[i], vs[i]),
                xyz: p,
            });
        }
        rings.push(((base..base + pts.len()).collect(), wu, wv));
    }
    let winding: Vec<usize> = (0..rings.len())
        .filter(|&i| rings[i].1 != 0 || rings[i].2 != 0)
        .collect();
    let closed: Vec<usize> = (0..rings.len())
        .filter(|&i| rings[i].1 == 0 && rings[i].2 == 0)
        .collect();
    let eval = |uv: Point2| {
        eval_surface(surface, uv)
            .map(|x| x.0)
            .ok_or_else(|| TranslatorError::failed("surface evaluation"))
    };

    // The outer boundary as (vertex, the edge to the next vertex is a loop edge).
    let mut outer: Vec<(usize, bool)> = Vec::new();
    let mut holes: Vec<Vec<usize>> = Vec::new();
    // Shifts a closed ring by whole periods so its centre lies near (cu, cv).
    let shift_near = |verts: &mut [Vtx], ring: &[usize], cu: f64, cv: f64| {
        let n = ring.len() as f64;
        let (su, sv) = ring.iter().fold((0.0, 0.0), |(a, b), &i| {
            (a + verts[i].uv.x, b + verts[i].uv.y)
        });
        let du = pu.map_or(0.0, |p| ((cu - su / n) / p).round() * p);
        let dv = pv.map_or(0.0, |p| ((cv - sv / n) / p).round() * p);
        for &i in ring {
            verts[i].uv = Point2::new(verts[i].uv.x + du, verts[i].uv.y + dv);
        }
    };

    if rings.is_empty() {
        // A face without loops covers the whole (periodic) domain.
        let (ur, vr) = (surface.u_range(), surface.v_range());
        if !(ur.is_bounded() && vr.is_bounded()) {
            return Ok(None);
        }
        for c in [
            Point2::new(ur.start, vr.start),
            Point2::new(ur.end, vr.start),
            Point2::new(ur.end, vr.end),
            Point2::new(ur.start, vr.end),
        ] {
            verts.push(Vtx {
                uv: c,
                xyz: eval(c)?,
            });
            outer.push((verts.len() - 1, false));
        }
    } else if winding.is_empty() {
        // An ordinary region: the ring enclosing the largest area is the outer boundary,
        // every other ring a hole.
        let main = *closed
            .iter()
            .max_by(|&&a, &&b| {
                signed_area(&verts, &rings[a].0)
                    .abs()
                    .total_cmp(&signed_area(&verts, &rings[b].0).abs())
            })
            .unwrap_or(&closed[0]);
        let ring = rings[main].0.clone();
        let n = ring.len() as f64;
        let (cu, cv) = ring.iter().fold((0.0, 0.0), |(a, b), &i| {
            (a + verts[i].uv.x, b + verts[i].uv.y)
        });
        let (cu, cv) = (cu / n, cv / n);
        outer = ring.iter().map(|&i| (i, true)).collect();
        for &h in &closed {
            if h != main {
                shift_near(&mut verts, &rings[h].0, cu, cv);
                holes.push(rings[h].0.clone());
            }
        }
    } else {
        // Loops winding around a periodic direction. Work in the winding direction `w`
        // (u when the first winding loop winds in u, else v); `c` is the cross direction.
        let in_u = rings[winding[0]].1 != 0;
        let period = if in_u { pu } else { pv }.unwrap_or(std::f64::consts::TAU);
        let get = |p: Point2| if in_u { (p.x, p.y) } else { (p.y, p.x) };
        let put = |w: f64, c: f64| {
            if in_u {
                Point2::new(w, c)
            } else {
                Point2::new(c, w)
            }
        };
        // A loop as a chain (w, c, vertex) running with increasing (or decreasing) w,
        // unwrapped so w is continuous.
        let chain = |verts: &[Vtx], ring: &[usize], increasing: bool| {
            let mut ch: Vec<(f64, f64, usize)> = ring
                .iter()
                .map(|&i| {
                    let (w, c) = get(verts[i].uv);
                    (w, c, i)
                })
                .collect();
            for k in 1..ch.len() {
                while ch[k].0 < ch[k - 1].0 - period / 2.0 {
                    ch[k].0 += period;
                }
                while ch[k].0 > ch[k - 1].0 + period / 2.0 {
                    ch[k].0 -= period;
                }
            }
            let rising = ch[ch.len() - 1].0 >= ch[0].0;
            if rising != increasing {
                ch.reverse();
            }
            ch
        };
        let dup = |verts: &mut Vec<Vtx>, w: f64, c: f64, src: usize| {
            let xyz = verts[src].xyz;
            verts.push(Vtx { uv: put(w, c), xyz });
            verts.len() - 1
        };
        let chain_full = chain(&verts, &rings[winding[0]].0, true);
        // A rotated to start at its vertex `k`: the part before `k` moves one period on.
        let rotate_a = |k: usize| {
            let mut ch: Vec<(f64, f64, usize)> = chain_full[k..].to_vec();
            ch.extend(chain_full[..k].iter().map(|&(w, c, i)| (w + period, c, i)));
            ch
        };
        // B as a decreasing chain starting at the vertex nearest (in w, modulo the
        // period) to `a_start + period`, shifted to sit just below it.
        let arrange_b = |verts: &[Vtx], a_start: f64| {
            let mut chain_b = chain(verts, &rings[winding[1]].0, false);
            let target = a_start + period;
            let dist = |w: f64| {
                let f = ((w - target) / period).rem_euclid(1.0);
                f.min(1.0 - f)
            };
            let k = (0..chain_b.len())
                .min_by(|&i, &j| dist(chain_b[i].0).total_cmp(&dist(chain_b[j].0)))
                .unwrap_or(0);
            chain_b.rotate_left(k);
            for m in 1..chain_b.len() {
                while chain_b[m].0 < chain_b[m - 1].0 - period / 2.0 {
                    chain_b[m].0 += period;
                }
                while chain_b[m].0 > chain_b[m - 1].0 + period / 2.0 {
                    chain_b[m].0 -= period;
                }
            }
            let shift = ((target - chain_b[0].0) / period).round() * period;
            for x in &mut chain_b {
                x.0 += shift;
            }
            chain_b
        };
        // The boundary of the joined band as parameter points: A, the copy of A's start
        // one period on, B, and the copy of B's start one period back. The two seam
        // crossings (A's start copy to B's start, B's start copy to A's start) are the
        // synthetic edges.
        let band = |a: &[(f64, f64, usize)], b: &[(f64, f64, usize)]| {
            let mut pts: Vec<Point2> = a.iter().map(|&(w, c, _)| put(w, c)).collect();
            pts.push(put(a[0].0 + period, a[0].1));
            pts.extend(b.iter().map(|&(w, c, _)| put(w, c)));
            pts.push(put(b[0].0 - period, b[0].1));
            pts
        };
        // True when neither seam crossing cuts an edge of the band: a crossing that
        // runs through a notch of either loop would fold the domain over itself.
        let seams_clear = |pts: &[Point2], a_len: usize| {
            let n = pts.len();
            let seams = [(a_len, a_len + 1), (n - 1, 0)];
            seams.iter().all(|&(s0, s1)| {
                (0..n).all(|k| {
                    let k1 = (k + 1) % n;
                    if k == s0 || k == s1 || k1 == s0 || k1 == s1 {
                        return true;
                    }
                    !segments_cross(pts[s0], pts[s1], pts[k], pts[k1])
                })
            })
        };
        let mut chain_a = rotate_a(0);
        let mut chain_b = Vec::new();
        if winding.len() >= 2 {
            chain_b = arrange_b(&verts, chain_a[0].0);
            if !seams_clear(&band(&chain_a, &chain_b), chain_a.len()) {
                // Start A elsewhere: the first start whose seam crossings stay clear.
                for k in 1..chain_full.len() {
                    let a = rotate_a(k);
                    let b = arrange_b(&verts, a[0].0);
                    if seams_clear(&band(&a, &b), a.len()) {
                        chain_a = a;
                        chain_b = b;
                        break;
                    }
                }
            }
        }
        let a_start = chain_a[0].0;
        let a_cross = chain_a.iter().map(|x| x.1).sum::<f64>() / chain_a.len() as f64;
        for &(w, c, i) in &chain_a {
            let id = dup(&mut verts, w, c, i);
            outer.push((id, true));
        }
        let (w0, c0, i0) = chain_a[0];
        if winding.len() >= 2 {
            // The seam crossing from the end of A to the start of B is synthetic.
            let id = dup(&mut verts, w0 + period, c0, i0);
            outer.push((id, false));
            for &(w, c, i) in &chain_b {
                let id = dup(&mut verts, w, c, i);
                outer.push((id, true));
            }
            let (wb, cb, ib) = chain_b[0];
            let id = dup(&mut verts, wb - period, cb, ib);
            outer.push((id, false));
            // The edge from the last B point to the closing duplicate is a loop edge;
            // the one from the closing duplicate back to A's start is the seam.
        } else {
            // One winding loop: close it against the pole it encloses.
            let pole = if let Some(p) = poles.first() {
                get(*p).1
            } else {
                let cr = if in_u {
                    surface.v_range()
                } else {
                    surface.u_range()
                };
                // A range end where the surface collapses to a point.
                let collapses = |c: f64| {
                    c.is_finite()
                        && eval(put(a_start, c))
                            .ok()
                            .zip(eval(put(a_start + period / 2.0, c)).ok())
                            .is_some_and(|(p, q)| p.distance_to(q) <= s.chord_tolerance * 1e-3)
                };
                let ends: Vec<f64> = [cr.start, cr.end]
                    .into_iter()
                    .filter(|&c| collapses(c))
                    .collect();
                match ends
                    .iter()
                    .min_by(|a, b| (*a - a_cross).abs().total_cmp(&(*b - a_cross).abs()))
                {
                    Some(&c) => c,
                    None => return Ok(None),
                }
            };
            let id = dup(&mut verts, w0 + period, c0, i0);
            outer.push((id, false));
            for w in [w0 + period, w0] {
                let uv = put(w, pole);
                verts.push(Vtx { uv, xyz: eval(uv)? });
                outer.push((verts.len() - 1, false));
            }
        }
        for &h in &closed {
            let ring = rings[h].0.clone();
            let centre = put(a_start + period / 2.0, a_cross);
            shift_near(&mut verts, &ring, centre.x, centre.y);
            holes.push(ring);
        }
    }

    // Counter-clockwise outer boundary (about the surface normal).
    let ids: Vec<usize> = outer.iter().map(|x| x.0).collect();
    if signed_area(&verts, &ids) < 0.0 {
        // Reverse, keeping each edge flag with its edge.
        let n = outer.len();
        let flags: Vec<bool> = outer.iter().map(|x| x.1).collect();
        let mut rev = Vec::with_capacity(n);
        for k in 0..n {
            let v = outer[n - 1 - k].0;
            // The edge from v to the next reversed vertex is the original edge into v.
            let into = flags[(2 * n - 2 - k) % n];
            rev.push((v, into));
        }
        outer = rev;
    }
    // Refine synthetic boundary edges (seams, domain borders) against the surface.
    let mut refined: Vec<usize> = Vec::new();
    for k in 0..outer.len() {
        let (a, loop_edge) = outer[k];
        let b = outer[(k + 1) % outer.len()].0;
        refined.push(a);
        if loop_edge {
            constrained.insert((a.min(b), a.max(b)));
        } else {
            let mut mids = Vec::new();
            subdivide(
                surface,
                s,
                verts[a].uv,
                verts[b].uv,
                verts[a].xyz,
                verts[b].xyz,
                0,
                &mut mids,
            );
            let mut prev = a;
            for (uv, xyz) in mids {
                verts.push(Vtx { uv, xyz });
                let id = verts.len() - 1;
                constrained.insert((prev.min(id), prev.max(id)));
                refined.push(id);
                prev = id;
            }
            constrained.insert((prev.min(b), prev.max(b)));
        }
    }
    for h in &holes {
        for i in 0..h.len() {
            let (x, y) = (h[i], h[(i + 1) % h.len()]);
            constrained.insert((x.min(y), x.max(y)));
        }
    }
    Ok(Some(Domain {
        verts,
        outer: refined,
        holes,
        constrained,
    }))
}

/// Splits the parameter segment `a`–`b` at its midpoint while the surface deviates from
/// the chord by more than the tolerance or the chord exceeds the maximum edge length;
/// the inserted points are appended to `out` in order.
#[allow(clippy::too_many_arguments)]
fn subdivide(
    surface: &Surface,
    s: &FacetSettings,
    a: Point2,
    b: Point2,
    pa: Point3,
    pb: Point3,
    depth: u32,
    out: &mut Vec<(Point2, Point3)>,
) {
    if depth >= 12 {
        return;
    }
    let mid = Point2::new((a.x + b.x) / 2.0, (a.y + b.y) / 2.0);
    let Some((pm, _)) = eval_surface(surface, mid) else {
        return;
    };
    let chord = pa.distance_to(pb);
    let too_long = s.max_edge_length > 0.0 && chord > s.max_edge_length;
    // Sample the quarter points too, so an S-shaped deviation is not missed.
    let deviates = pm.distance_to(pa.midpoint(pb)) > s.chord_tolerance
        || [0.25, 0.75].iter().any(|&t| {
            let q = Point2::new(a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t);
            eval_surface(surface, q)
                .is_some_and(|(p, _)| p.distance_to(pa + (pb - pa) * t) > s.chord_tolerance)
        });
    if too_long || deviates {
        subdivide(surface, s, a, mid, pa, pm, depth + 1, out);
        out.push((mid, pm));
        subdivide(surface, s, mid, b, pm, pb, depth + 1, out);
    }
}

// ---------------------------------------------------------------------------
// Ear clipping with hole bridging.

fn cross(o: Point2, a: Point2, b: Point2) -> f64 {
    (a.x - o.x) * (b.y - o.y) - (a.y - o.y) * (b.x - o.x)
}

/// Sine of the turn at `b` on the path a→b→c: positive for a left turn. Being relative
/// to the edge lengths, it tells a convex corner from a collinear one at any scale.
fn turn(a: Point2, b: Point2, c: Point2) -> f64 {
    let l = a.distance_to(b) * b.distance_to(c);
    if l <= 0.0 { 0.0 } else { cross(a, b, c) / l }
}

/// Turns smaller than this are treated as straight.
const STRAIGHT_TURN: f64 = 1e-9;

/// Whether `p` is inside the counter-clockwise triangle or on (or within rounding of) its
/// boundary: a boundary point a hair outside an edge still blocks an ear through it.
fn point_in_triangle(p: Point2, a: Point2, b: Point2, c: Point2) -> bool {
    let inside = |x: Point2, y: Point2| {
        let l = x.distance_to(y);
        cross(x, y, p) >= -STRAIGHT_TURN * l * l
    };
    inside(a, b) && inside(b, c) && inside(c, a)
}

fn segments_cross(p1: Point2, p2: Point2, q1: Point2, q2: Point2) -> bool {
    let d1 = cross(q1, q2, p1);
    let d2 = cross(q1, q2, p2);
    let d3 = cross(p1, p2, q1);
    let d4 = cross(p1, p2, q2);
    ((d1 > 0.0 && d2 < 0.0) || (d1 < 0.0 && d2 > 0.0))
        && ((d3 > 0.0 && d4 < 0.0) || (d3 < 0.0 && d4 > 0.0))
}

/// Joins the holes into the outer ring with bridge edges (holes are made clockwise).
fn bridge_holes(uv: &[Point2], outer: &[usize], holes: &[Vec<usize>]) -> Vec<usize> {
    let mut ring = outer.to_vec();
    let mut hs: Vec<Vec<usize>> = holes
        .iter()
        .filter(|h| h.len() >= 3)
        .map(|h| {
            let mut h = h.clone();
            let area: f64 = (0..h.len())
                .map(|i| {
                    let (p, q) = (uv[h[i]], uv[h[(i + 1) % h.len()]]);
                    p.x * q.y - q.x * p.y
                })
                .sum();
            if area > 0.0 {
                h.reverse();
            }
            h
        })
        .collect();
    // Process the hole with the largest maximum x first.
    hs.sort_by(|a, b| {
        let ma = a.iter().map(|&i| uv[i].x).fold(f64::MIN, f64::max);
        let mb = b.iter().map(|&i| uv[i].x).fold(f64::MIN, f64::max);
        mb.total_cmp(&ma)
    });
    for h in hs {
        let mi = (0..h.len())
            .max_by(|&a, &b| uv[h[a]].x.total_cmp(&uv[h[b]].x))
            .unwrap_or(0);
        let m = uv[h[mi]];
        // Candidate ring vertices visible from m, nearest first, preferring +x.
        let mut best: Option<(usize, f64)> = None;
        for (ri, &v) in ring.iter().enumerate() {
            let p = uv[v];
            let d = (p.x - m.x).hypot(p.y - m.y);
            let penalty = if p.x >= m.x { 0.0 } else { 1e6 };
            let score = d + penalty;
            if best.is_some_and(|(_, s)| s <= score) {
                continue;
            }
            // The bridge may not cross any ring or hole edge.
            let blocked = (0..ring.len()).any(|k| {
                let (a, b) = (ring[k], ring[(k + 1) % ring.len()]);
                a != v && b != v && segments_cross(m, p, uv[a], uv[b])
            }) || (0..h.len()).any(|k| {
                let (a, b) = (h[k], h[(k + 1) % h.len()]);
                a != h[mi] && b != h[mi] && segments_cross(m, p, uv[a], uv[b])
            });
            if !blocked {
                best = Some((ri, score));
            }
        }
        let Some((ri, _)) = best else { continue };
        let mut joined = Vec::with_capacity(ring.len() + h.len() + 2);
        joined.extend_from_slice(&ring[..=ri]);
        for k in 0..=h.len() {
            joined.push(h[(mi + k) % h.len()]);
        }
        joined.push(ring[ri]);
        joined.extend_from_slice(&ring[ri + 1..]);
        ring = joined;
    }
    ring
}

/// Ear-clips a counter-clockwise (weakly) simple ring of vertex indices.
fn ear_clip(uv: &[Point2], ring: &[usize]) -> Vec<[usize; 3]> {
    let mut poly: Vec<usize> = ring.to_vec();
    let mut tris = Vec::new();
    let mut guard = 0usize;
    while poly.len() > 3 && guard < 10 * ring.len() * ring.len() + 100 {
        guard += 1;
        let n = poly.len();
        let mut clipped = false;
        for i in 0..n {
            let (ia, ib, ic) = (poly[(i + n - 1) % n], poly[i], poly[(i + 1) % n]);
            let (a, b, c) = (uv[ia], uv[ib], uv[ic]);
            if turn(a, b, c) <= STRAIGHT_TURN {
                continue;
            }
            let blocked = poly.iter().any(|&j| {
                j != ia && j != ib && j != ic && {
                    let p = uv[j];
                    !(p == a || p == b || p == c) && point_in_triangle(p, a, b, c)
                }
            });
            if blocked {
                continue;
            }
            tris.push([ia, ib, ic]);
            poly.remove(i);
            clipped = true;
            break;
        }
        if !clipped {
            // Degenerate remainder: cut off a collinear vertex as a flat triangle (the
            // vertex stays a corner of the mesh, so the neighbouring face's edge through
            // it still meets this face), or fan the rest.
            if let Some(i) = (0..poly.len()).find(|&i| {
                let n = poly.len();
                turn(
                    uv[poly[(i + n - 1) % n]],
                    uv[poly[i]],
                    uv[poly[(i + 1) % n]],
                )
                .abs()
                    <= STRAIGHT_TURN
            }) {
                let n = poly.len();
                tris.push([poly[(i + n - 1) % n], poly[i], poly[(i + 1) % n]]);
                poly.remove(i);
                continue;
            }
            for k in 1..poly.len() - 1 {
                tris.push([poly[0], poly[k], poly[k + 1]]);
            }
            return tris;
        }
    }
    if poly.len() == 3 && turn(uv[poly[0]], uv[poly[1]], uv[poly[2]]) > STRAIGHT_TURN {
        tris.push([poly[0], poly[1], poly[2]]);
    }
    tris
}

// ---------------------------------------------------------------------------
// Refinement.

struct Refiner<'a> {
    surface: &'a Surface,
    planar: bool,
    settings: FacetSettings,
    scale: (f64, f64),
    verts: Vec<Vtx>,
    normals: Vec<Vector3>,
    tris: Vec<[usize; 3]>,
    owner: HashMap<(usize, usize), usize>,
    constrained: HashSet<(usize, usize)>,
}

impl Refiner<'_> {
    fn suv(&self, i: usize) -> (f64, f64) {
        let p = self.verts[i].uv;
        (p.x * self.scale.0, p.y * self.scale.1)
    }

    fn register(&mut self, t: usize) {
        let [a, b, c] = self.tris[t];
        self.owner.insert((a, b), t);
        self.owner.insert((b, c), t);
        self.owner.insert((c, a), t);
    }

    fn unregister(&mut self, t: usize) {
        let [a, b, c] = self.tris[t];
        for e in [(a, b), (b, c), (c, a)] {
            if self.owner.get(&e) == Some(&t) {
                self.owner.remove(&e);
            }
        }
    }

    fn is_constrained(&self, a: usize, b: usize) -> bool {
        self.constrained.contains(&(a.min(b), a.max(b)))
    }

    fn in_circle(&self, a: usize, b: usize, c: usize, d: usize) -> bool {
        let (ax, ay) = self.suv(a);
        let (bx, by) = self.suv(b);
        let (cx, cy) = self.suv(c);
        let (dx, dy) = self.suv(d);
        let (adx, ady, bdx, bdy, cdx, cdy) = (ax - dx, ay - dy, bx - dx, by - dy, cx - dx, cy - dy);
        let det = (adx * adx + ady * ady) * (bdx * cdy - cdx * bdy)
            - (bdx * bdx + bdy * bdy) * (adx * cdy - cdx * ady)
            + (cdx * cdx + cdy * cdy) * (adx * bdy - bdx * ady);
        det > 1e-24
    }

    /// Lawson-legalises the edge (a, b) of the triangle whose third vertex is `p`.
    fn legalize(&mut self, mut stack: Vec<(usize, usize, usize)>, touched: &mut Vec<usize>) {
        let mut guard = 0;
        while let Some((a, b, p)) = stack.pop() {
            guard += 1;
            if guard > 100_000 || self.is_constrained(a, b) {
                continue;
            }
            let (Some(&t1), Some(&t2)) = (self.owner.get(&(a, b)), self.owner.get(&(b, a))) else {
                continue;
            };
            let d = self.tris[t2]
                .into_iter()
                .find(|&x| x != a && x != b)
                .unwrap_or(a);
            if d == a || !self.in_circle(a, b, p, d) {
                continue;
            }
            // The flipped pair must stay counter-clockwise in the parameter plane.
            let (pa, pd, pb, pp) = (
                self.verts[a].uv,
                self.verts[d].uv,
                self.verts[b].uv,
                self.verts[p].uv,
            );
            if cross(pa, pd, pp) <= 0.0 || cross(pd, pb, pp) <= 0.0 {
                continue;
            }
            self.unregister(t1);
            self.unregister(t2);
            self.tris[t1] = [a, d, p];
            self.tris[t2] = [d, b, p];
            self.register(t1);
            self.register(t2);
            touched.push(t1);
            touched.push(t2);
            stack.push((a, d, p));
            stack.push((d, b, p));
        }
    }

    /// How triangle `t` has to be split to meet the settings: at the midpoint of an
    /// interior edge that is too long or whose midpoint is off the surface (splitting the
    /// edge itself is what makes that converge next to the boundary, where centre
    /// insertion and flips cannot remove a bad edge), else at its centre when the centre
    /// is off the surface or the corner normals spread too far.
    fn split_of(&self, t: usize) -> Option<Split> {
        let [a, b, c] = self.tris[t];
        let (pa, pb, pc) = (self.verts[a].xyz, self.verts[b].xyz, self.verts[c].xyz);
        let s = &self.settings;
        let interior = |x: usize, y: usize| !self.is_constrained(x, y);
        let edges = [(a, b, pa, pb), (b, c, pb, pc), (c, a, pc, pa)];
        if s.max_edge_length > 0.0 {
            for &(x, y, px, py) in &edges {
                if interior(x, y) && px.distance_to(py) > s.max_edge_length {
                    return Some(Split::Edge(x, y));
                }
            }
        }
        if self.planar {
            return None;
        }
        for &(x, y, px, py) in &edges {
            if !interior(x, y) {
                continue;
            }
            let (ux, uy) = (self.verts[x].uv, self.verts[y].uv);
            let mid = Point2::new((ux.x + uy.x) / 2.0, (ux.y + uy.y) / 2.0);
            if let Some((q, _)) = eval_surface(self.surface, mid)
                && q.distance_to(px.midpoint(py)) > s.chord_tolerance
            {
                return Some(Split::Edge(x, y));
            }
        }
        let (ua, ub, uc) = (self.verts[a].uv, self.verts[b].uv, self.verts[c].uv);
        let centre_uv = Point2::new((ua.x + ub.x + uc.x) / 3.0, (ua.y + ub.y + uc.y) / 3.0);
        let lin = Point3::new(
            (pa.x + pb.x + pc.x) / 3.0,
            (pa.y + pb.y + pc.y) / 3.0,
            (pa.z + pb.z + pc.z) / 3.0,
        );
        if let Some((q, _)) = eval_surface(self.surface, centre_uv)
            && q.distance_to(lin) > s.chord_tolerance
        {
            return Some(Split::Centre);
        }
        if s.normal_tolerance > 0.0 {
            let ns = [self.normals[a], self.normals[b], self.normals[c]];
            for (i, j) in [(0, 1), (1, 2), (2, 0)] {
                if ns[i].length() > 0.5
                    && ns[j].length() > 0.5
                    && ns[i].angle_to(ns[j]) > s.normal_tolerance
                {
                    return Some(Split::Centre);
                }
            }
        }
        None
    }

    /// Inserts a vertex; returns its index.
    fn add_vertex(&mut self, uv: Point2) -> Option<usize> {
        let (xyz, n) = eval_surface(self.surface, uv)?;
        self.verts.push(Vtx { uv, xyz });
        self.normals.push(n);
        Some(self.verts.len() - 1)
    }

    /// Splits triangle `t` at its centre; returns the triangles to look at again.
    fn split_centre(&mut self, t: usize) -> Vec<usize> {
        let [a, b, c] = self.tris[t];
        let (ua, ub, uc) = (self.verts[a].uv, self.verts[b].uv, self.verts[c].uv);
        // Skip slivers whose centre does not move anything.
        if cross(ua, ub, uc).abs() < 1e-20 {
            return Vec::new();
        }
        let uv = Point2::new((ua.x + ub.x + uc.x) / 3.0, (ua.y + ub.y + uc.y) / 3.0);
        let Some(p) = self.add_vertex(uv) else {
            return Vec::new();
        };
        self.unregister(t);
        self.tris[t] = [a, b, p];
        let t2 = self.tris.len();
        self.tris.push([b, c, p]);
        let t3 = self.tris.len();
        self.tris.push([c, a, p]);
        self.register(t);
        self.register(t2);
        self.register(t3);
        let mut touched = vec![t, t2, t3];
        self.legalize(vec![(a, b, p), (b, c, p), (c, a, p)], &mut touched);
        touched
    }

    /// Splits the interior edge `x`–`y` at its parameter midpoint, and both triangles on
    /// it; returns the triangles to look at again.
    fn split_edge(&mut self, x: usize, y: usize) -> Vec<usize> {
        let (Some(&t1), Some(&t2)) = (self.owner.get(&(x, y)), self.owner.get(&(y, x))) else {
            return Vec::new();
        };
        let third =
            |tri: [usize; 3], a: usize, b: usize| tri.into_iter().find(|&v| v != a && v != b);
        let (Some(c), Some(d)) = (third(self.tris[t1], x, y), third(self.tris[t2], x, y)) else {
            return Vec::new();
        };
        let (ux, uy) = (self.verts[x].uv, self.verts[y].uv);
        let Some(p) = self.add_vertex(Point2::new((ux.x + uy.x) / 2.0, (ux.y + uy.y) / 2.0)) else {
            return Vec::new();
        };
        self.unregister(t1);
        self.unregister(t2);
        // t1 runs x→y→c, t2 runs y→x→d.
        self.tris[t1] = [x, p, c];
        self.tris[t2] = [y, p, d];
        let t3 = self.tris.len();
        self.tris.push([p, y, c]);
        let t4 = self.tris.len();
        self.tris.push([p, x, d]);
        for t in [t1, t2, t3, t4] {
            self.register(t);
        }
        let mut touched = vec![t1, t2, t3, t4];
        // Each outer edge (a, b) with the new vertex opposite, directed as in its
        // triangle.
        self.legalize(
            vec![(c, x, p), (y, c, p), (d, y, p), (x, d, p)],
            &mut touched,
        );
        touched
    }

    fn refine(&mut self) {
        for t in 0..self.tris.len() {
            self.register(t);
        }
        let mut queue: Vec<usize> = (0..self.tris.len()).collect();
        while let Some(t) = queue.pop() {
            if self.verts.len() >= MAX_FACE_POINTS {
                break;
            }
            let mut touched = match self.split_of(t) {
                None => continue,
                Some(Split::Centre) => self.split_centre(t),
                Some(Split::Edge(x, y)) => self.split_edge(x, y),
            };
            // Re-examine every triangle the insertion changed.
            touched.sort_unstable();
            touched.dedup();
            queue.extend(touched);
        }
    }
}

/// How a triangle is split during refinement.
#[derive(Clone, Copy, Debug)]
enum Split {
    /// At its centre.
    Centre,
    /// At the midpoint of the interior edge between the two vertices.
    Edge(usize, usize),
}

fn tessellate_face(
    body: &BRepBody,
    face: FaceId,
    strokes: &HashMap<EdgeId, Vec<Point3>>,
    s: &FacetSettings,
) -> Result<AtfMesh> {
    let topo = body.topology();
    let f = topo
        .face(face)
        .ok_or_else(|| TranslatorError::invalid("dangling face"))?;
    let surface = &f.surface;
    let Some(domain) = build_domain(body, face, surface, strokes, s)? else {
        return Ok(AtfMesh::default());
    };
    let uv: Vec<Point2> = domain.verts.iter().map(|v| v.uv).collect();
    let ring = bridge_holes(&uv, &domain.outer, &domain.holes);
    let tris = ear_clip(&uv, &ring);
    let planar = matches!(surface, Surface::Plane(_));
    // Local metric scale at the domain centre.
    let (mut umin, mut umax, mut vmin, mut vmax) = (f64::MAX, f64::MIN, f64::MAX, f64::MIN);
    for p in &uv {
        umin = umin.min(p.x);
        umax = umax.max(p.x);
        vmin = vmin.min(p.y);
        vmax = vmax.max(p.y);
    }
    let centre = Point2::new((umin + umax) / 2.0, (vmin + vmax) / 2.0);
    let wrapped = Point2::new(
        wrap(centre.x, surface.u_range(), period_u(surface)),
        wrap(centre.y, surface.v_range(), period_v(surface)),
    );
    let scale = surface.evaluate(wrapped, 1).ok().map_or((1.0, 1.0), |d| {
        (d.du.length().max(1e-9), d.dv.length().max(1e-9))
    });
    let right_handed = uv_is_right_handed(surface, wrapped);
    let normals = domain
        .verts
        .iter()
        .map(|v| eval_surface(surface, v.uv).map_or(Vector3::new(0.0, 0.0, 0.0), |x| x.1))
        .collect();
    let mut r = Refiner {
        surface,
        planar,
        settings: *s,
        scale,
        verts: domain.verts,
        normals,
        tris,
        owner: HashMap::new(),
        constrained: domain.constrained,
    };
    r.refine();
    let mut mesh = AtfMesh::default();
    // Compact the used vertices. On a periodic surface the domain is unwrapped, so one
    // surface point can appear twice — once on each side of the seam — and the two
    // evaluations differ in the last bits; such copies become one vertex, so the face
    // closes across its seam instead of leaving a hairline crack.
    let mut seam_merge = (period_u(surface).is_some() || period_v(surface).is_some())
        .then(|| SeamMerge::new(s.chord_tolerance * SEAM_MERGE_FRACTION));
    let mut remap = vec![u32::MAX; r.verts.len()];
    for t in &r.tris {
        for &i in t {
            if remap[i] == u32::MAX {
                let xyz = r.verts[i].xyz;
                if let Some(existing) = seam_merge.as_ref().and_then(|m| m.find(xyz)) {
                    remap[i] = existing;
                    continue;
                }
                remap[i] = mesh.positions.len() as u32;
                if let Some(m) = seam_merge.as_mut() {
                    m.insert(xyz, remap[i]);
                }
                mesh.positions.push(xyz);
                mesh.normals.push(if f.reversed {
                    -r.normals[i]
                } else {
                    r.normals[i]
                });
            }
        }
        let mut tri = t.map(|i| remap[i]);
        if tri[0] == tri[1] || tri[1] == tri[2] || tri[0] == tri[2] {
            // A sliver across the seam, closed by the merge.
            continue;
        }
        if right_handed == f.reversed {
            // Counter-clockwise in the parameter plane is clockwise about the normal, and
            // a reversed face runs against its surface's normal.
            tri.swap(1, 2);
        }
        // Drop triangles with two corners at one point (pole fans). A flat triangle
        // whose three corners are distinct stays: it lies along a run of collinear loop
        // points, and dropping it would open a crack against the neighbouring face.
        let [a, b, c] = tri.map(|k| mesh.positions[k as usize]);
        let tiny = s.chord_tolerance * SEAM_MERGE_FRACTION;
        if a.distance_to(b) > tiny && b.distance_to(c) > tiny && c.distance_to(a) > tiny {
            mesh.triangles.push(tri);
        }
    }
    // Fill missing normals (poles) from the triangles.
    if mesh.normals.iter().any(|n| n.length() < 0.5) {
        let computed = mesh.computed_normals();
        for (n, c) in mesh.normals.iter_mut().zip(computed) {
            if n.length() < 0.5 {
                *n = c;
            }
        }
    }
    Ok(mesh)
}

/// Copies of one surface point closer than this fraction of the chord tolerance are one
/// vertex (seam duplicates differ by rounding only, far below any chord tolerance).
const SEAM_MERGE_FRACTION: f64 = 1e-6;

/// A grid of the vertices kept so far, to find the copy of a seam point.
struct SeamMerge {
    cell: f64,
    grid: HashMap<[i64; 3], Vec<(Point3, u32)>>,
}

impl SeamMerge {
    fn new(tolerance: f64) -> Self {
        Self {
            cell: tolerance.max(f64::MIN_POSITIVE),
            grid: HashMap::new(),
        }
    }

    fn key(&self, p: Point3) -> [i64; 3] {
        [p.x, p.y, p.z].map(|c| (c / self.cell).floor() as i64)
    }

    fn find(&self, p: Point3) -> Option<u32> {
        let [x, y, z] = self.key(p);
        for dx in -1..=1 {
            for dy in -1..=1 {
                for dz in -1..=1 {
                    if let Some(list) = self.grid.get(&[x + dx, y + dy, z + dz])
                        && let Some((_, id)) =
                            list.iter().find(|(q, _)| q.distance_to(p) <= self.cell)
                    {
                        return Some(*id);
                    }
                }
            }
        }
        None
    }

    fn insert(&mut self, p: Point3, id: u32) {
        let k = self.key(p);
        self.grid.entry(k).or_default().push((p, id));
    }
}

/// The mesh with bit-identical positions merged (shared vertices across faces), dropping
/// normals, texture coordinates and face segments are kept per triangle.
#[must_use]
pub fn welded(mesh: &AtfMesh) -> AtfMesh {
    let mut map: HashMap<[u64; 3], u32> = HashMap::new();
    let mut out = AtfMesh {
        face_segments: mesh.face_segments.clone(),
        triangle_colors: mesh.triangle_colors.clone(),
        polygon_sizes: mesh.polygon_sizes.clone(),
        ..AtfMesh::default()
    };
    let mut remap = Vec::with_capacity(mesh.positions.len());
    for p in &mesh.positions {
        let key = [p.x.to_bits(), p.y.to_bits(), p.z.to_bits()];
        let id = *map.entry(key).or_insert_with(|| {
            out.positions.push(*p);
            (out.positions.len() - 1) as u32
        });
        remap.push(id);
    }
    out.triangles = mesh
        .triangles
        .iter()
        .map(|t| t.map(|i| remap[i as usize]))
        .collect();
    out
}

/// One loop in the parameter plane: signed area, winding in u and v, mean u and v.
type LoopShape = (f64, i64, i64, f64, f64);

/// For each loop of `face` (in kernel order): true when the face lies to the left of the
/// loop as its co-edges run, seen against the surface normal (the sense a STEP face bound
/// records). Closed loops: the loop enclosing the largest parameter area is the outer
/// one and must run counter-clockwise, the others clockwise. Loops that wind around a
/// periodic direction: the face lies towards the other winding loop, or towards the
/// pole a single winding loop closes against. Degenerate (single-point) loops report true.
///
/// # Errors
/// A loop point that cannot be mapped to the surface.
pub fn loop_senses(body: &BRepBody, face: FaceId) -> Result<Vec<bool>> {
    let topo = body.topology();
    let f = topo
        .face(face)
        .ok_or_else(|| TranslatorError::invalid("dangling face"))?;
    let surface = &f.surface;
    let (pu, pv) = (period_u(surface), period_v(surface));
    let s = FacetSettings {
        chord_tolerance: 1e-2,
        normal_tolerance: 0.0,
        max_edge_length: 0.0,
    };
    let mut strokes: HashMap<EdgeId, Vec<Point3>> = HashMap::new();
    for &l in topo.face_loops(face) {
        for &ce in topo.loop_coedges(l) {
            if let Some(co) = topo.coedge(ce)
                && let std::collections::hash_map::Entry::Vacant(e) = strokes.entry(co.edge)
            {
                e.insert(stroke_edge(body, co.edge, &s)?);
            }
        }
    }
    // Per loop: (signed area, winding u, winding v, mean u, mean v), or None for a point.
    let mut info: Vec<Option<LoopShape>> = Vec::new();
    let mut poles: Vec<Point2> = Vec::new();
    for &l in topo.face_loops(face) {
        let pts = loop_points(body, l, &strokes);
        if pts.len() < 2 {
            if let Some(p) = pts.first()
                && let Ok(uv) = surface_param(surface, *p)
            {
                poles.push(uv);
            }
            info.push(None);
            continue;
        }
        let mut us = Vec::with_capacity(pts.len());
        let mut vs = Vec::with_capacity(pts.len());
        for &p in &pts {
            let uv = surface_param(surface, p)
                .map_err(|e| TranslatorError::failed(format!("surface parameter: {e:?}")))?;
            us.push(uv.x);
            vs.push(uv.y);
        }
        let wu = unwrap(&mut us, pu);
        let wv = unwrap(&mut vs, pv);
        let n = us.len();
        let mut area = 0.0;
        for i in 0..n {
            let j = (i + 1) % n;
            area += us[i] * vs[j] - us[j] * vs[i];
        }
        let mu = us.iter().sum::<f64>() / n as f64;
        let mv = vs.iter().sum::<f64>() / n as f64;
        info.push(Some((area / 2.0, wu, wv, mu, mv)));
    }
    let outer = (0..info.len())
        .filter(|&i| info[i].is_some_and(|x| x.1 == 0 && x.2 == 0))
        .max_by(|&a, &b| {
            let aa = info[a].map_or(0.0, |x| x.0.abs());
            let bb = info[b].map_or(0.0, |x| x.0.abs());
            aa.total_cmp(&bb)
        });
    let winding: Vec<usize> = (0..info.len())
        .filter(|&i| info[i].is_some_and(|x| x.1 != 0 || x.2 != 0))
        .collect();
    // The rules below read "left" in the parameter plane, which is left about the normal
    // only when the parameters are right-handed with it.
    let probe = info
        .iter()
        .flatten()
        .next()
        .map_or(Point2::new(0.0, 0.0), |x| Point2::new(x.3, x.4));
    let right_handed = uv_is_right_handed(surface, probe);
    let mut out = Vec::with_capacity(info.len());
    for (i, x) in info.iter().enumerate() {
        let Some((area, wu, wv, mu, mv)) = *x else {
            out.push(true);
            continue;
        };
        if wu == 0 && wv == 0 {
            let is_outer = winding.is_empty() && Some(i) == outer;
            out.push(((area > 0.0) == is_outer) == right_handed);
            continue;
        }
        let in_u = wu != 0;
        let (w, c_self) = if in_u { (wu, mv) } else { (wv, mu) };
        // Where the face lies across the winding direction.
        let other = winding
            .iter()
            .find(|&&k| k != i)
            .and_then(|&k| info[k].map(|y| if in_u { y.4 } else { y.3 }))
            .or_else(|| poles.first().map(|p| if in_u { p.y } else { p.x }))
            .or_else(|| {
                let r = if in_u {
                    surface.v_range()
                } else {
                    surface.u_range()
                };
                [r.start, r.end]
                    .into_iter()
                    .filter(|c| c.is_finite())
                    .min_by(|a, b| (a - c_self).abs().total_cmp(&(b - c_self).abs()))
            })
            .unwrap_or(c_self + 1.0);
        let face_higher = other > c_self;
        // Increasing u has +v on its left; increasing v has -u on its left.
        let left_is_higher = if in_u { w > 0 } else { w < 0 };
        out.push((face_higher == left_is_higher) == right_handed);
    }
    Ok(out)
}

/// The enclosed volume of a closed, consistently wound mesh (divergence theorem).
#[must_use]
pub fn mesh_volume(mesh: &AtfMesh) -> f64 {
    mesh.triangles
        .iter()
        .map(|t| {
            let [a, b, c] = t.map(|k| mesh.positions[k as usize]);
            a.as_vector().dot(b.as_vector().cross(c.as_vector())) / 6.0
        })
        .sum()
}

#[cfg(test)]
mod tests {
    use super::*;
    use cw_brep::{OrientedBoundingBox3D, TemporaryBRepManager};

    fn settings(tol: f64) -> TessellationSettings {
        TessellationSettings {
            surface_tolerance: tol,
            ..TessellationSettings::default()
        }
    }

    fn edge_count(mesh: &AtfMesh) -> HashMap<(u32, u32), i32> {
        let mut m = HashMap::new();
        for t in &mesh.triangles {
            for (a, b) in [(t[0], t[1]), (t[1], t[2]), (t[2], t[0])] {
                *m.entry((a, b)).or_insert(0) += 1;
            }
        }
        m
    }

    /// Every directed edge of a closed, consistently oriented mesh has its reverse.
    fn assert_closed(mesh: &AtfMesh) {
        let w = welded(mesh);
        let e = edge_count(&w);
        for (&(a, b), &n) in &e {
            assert_eq!(n, 1, "edge {a}-{b} used {n} times in one direction");
            assert_eq!(e.get(&(b, a)), Some(&1), "edge {a}-{b} has no partner");
        }
    }

    #[test]
    fn box_facets_to_twelve_triangles_with_exact_volume() {
        let obb = OrientedBoundingBox3D::create(
            Point3::new(1.0, 1.5, 2.0),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            2.0,
            3.0,
            4.0,
        )
        .unwrap();
        let body = TemporaryBRepManager::get().create_box(&obb).unwrap();
        let mesh = tessellate_body(&body, &settings(0.01)).unwrap();
        assert_eq!(mesh.triangles.len(), 12);
        assert_eq!(mesh.face_segments.len(), 12);
        assert!(
            (mesh_volume(&mesh) - 24.0).abs() < 1e-9,
            "volume {}",
            mesh_volume(&mesh)
        );
        assert_closed(&mesh);
    }

    #[test]
    fn cylinder_is_closed_and_within_tolerance() {
        let body = TemporaryBRepManager::get()
            .create_cylinder_or_cone(
                Point3::new(0.0, 0.0, 0.0),
                1.0,
                Point3::new(0.0, 0.0, 2.0),
                1.0,
            )
            .unwrap();
        let tol = 0.001;
        let mesh = tessellate_body(&body, &settings(tol)).unwrap();
        assert_closed(&mesh);
        let exact = std::f64::consts::PI * 2.0;
        let v = mesh_volume(&mesh);
        assert!(v > 0.0 && v <= exact + 1e-9, "volume {v}");
        assert!(exact - v < exact * 0.01, "volume {v} vs {exact}");
        for p in &mesh.positions {
            let r = (p.x * p.x + p.y * p.y).sqrt();
            assert!(r <= 1.0 + 1e-9);
        }
    }

    #[test]
    fn sphere_without_loops_covers_the_whole_surface() {
        let body = TemporaryBRepManager::get()
            .create_sphere(Point3::new(1.0, 2.0, 3.0), 2.0)
            .unwrap();
        let mesh = tessellate_body(&body, &settings(0.005)).unwrap();
        let exact = 4.0 / 3.0 * std::f64::consts::PI * 8.0;
        let v = mesh_volume(&mesh);
        assert!((v - exact).abs() < exact * 0.02, "volume {v} vs {exact}");
        for p in &mesh.positions {
            let d = p.distance_to(Point3::new(1.0, 2.0, 3.0));
            assert!((d - 2.0).abs() < 1e-9);
        }
    }

    #[test]
    fn cone_with_apex_is_closed() {
        let body = TemporaryBRepManager::get()
            .create_cylinder_or_cone(
                Point3::new(0.0, 0.0, 0.0),
                1.0,
                Point3::new(0.0, 0.0, 3.0),
                0.0,
            )
            .unwrap();
        let mesh = tessellate_body(&body, &settings(0.002)).unwrap();
        let exact = std::f64::consts::PI * 3.0 / 3.0;
        let v = mesh_volume(&mesh);
        assert!((v - exact).abs() < exact * 0.02, "volume {v} vs {exact}");
    }

    #[test]
    fn max_edge_length_subdivides_planar_faces() {
        let obb = OrientedBoundingBox3D::create(
            Point3::new(0.0, 0.0, 0.0),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            10.0,
            10.0,
            10.0,
        )
        .unwrap();
        let body = TemporaryBRepManager::get().create_box(&obb).unwrap();
        let s = TessellationSettings {
            surface_tolerance: 0.01,
            max_edge_length: 3.0,
            ..TessellationSettings::default()
        };
        let mesh = tessellate_body(&body, &s).unwrap();
        assert!(mesh.triangles.len() > 12);
        assert_closed(&mesh);
        assert!((mesh_volume(&mesh) - 1000.0).abs() < 1e-6);
    }

    #[test]
    fn torus_is_closed_with_outward_normals_and_chord_tolerance() {
        let (major, minor) = (3.0, 1.0);
        let body = TemporaryBRepManager::get()
            .create_torus(
                Point3::new(0.0, 0.0, 0.0),
                Vector3::new(0.0, 0.0, 1.0),
                major,
                minor,
            )
            .unwrap();
        let tol = 0.01;
        let mesh = tessellate_body(&body, &settings(tol)).unwrap();
        assert_closed(&mesh);
        let exact = 2.0 * std::f64::consts::PI.powi(2) * major * minor * minor;
        let v = mesh_volume(&mesh);
        assert!(
            v > 0.0 && (v - exact).abs() < exact * 0.02,
            "volume {v} vs {exact}"
        );
        // Every triangle centre lies within the chord tolerance of the torus.
        for t in &mesh.triangles {
            let [a, b, c] = t.map(|k| mesh.positions[k as usize]);
            let m = Point3::new(
                (a.x + b.x + c.x) / 3.0,
                (a.y + b.y + c.y) / 3.0,
                (a.z + b.z + c.z) / 3.0,
            );
            let ring = (m.x.hypot(m.y) - major).hypot(m.z);
            assert!(
                (ring - minor).abs() <= tol * 1.5,
                "deviation {}",
                (ring - minor).abs()
            );
        }
        // Normals point away from the tube centre line.
        for (p, n) in mesh.positions.iter().zip(&mesh.normals) {
            let r = p.x.hypot(p.y);
            let centre = Point3::new(p.x / r * major, p.y / r * major, 0.0);
            assert!((*p - centre).dot(*n) > 0.0);
        }
    }

    #[test]
    fn loop_senses_of_the_kernel_primitives() {
        let m = TemporaryBRepManager::get();
        let cyl = m
            .create_cylinder_or_cone(
                Point3::new(0.0, 0.0, 0.0),
                1.0,
                Point3::new(0.0, 0.0, 2.0),
                1.0,
            )
            .unwrap();
        // The cylinder's loops all run with the face on their left: each cap circle is
        // counter-clockwise about the outward cap normal, and the side band uses the same
        // edges the opposite way, so both its circles also have the band on their left.
        let faces = cyl.faces();
        assert_eq!(loop_senses(&cyl, faces[0]).unwrap(), vec![true, true]);
        assert_eq!(loop_senses(&cyl, faces[1]).unwrap(), vec![true]);
        assert_eq!(loop_senses(&cyl, faces[2]).unwrap(), vec![true]);
        // Box faces are counter-clockwise about their outward normals.
        let obb = OrientedBoundingBox3D::create(
            Point3::new(0.0, 0.0, 0.0),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            1.0,
            1.0,
            1.0,
        )
        .unwrap();
        let bx = m.create_box(&obb).unwrap();
        for f in bx.faces() {
            assert_eq!(loop_senses(&bx, f).unwrap(), vec![true]);
        }
    }

    #[test]
    fn resolve_scales_relative_values_and_ignores_unset_ones() {
        let unset = FacetSettings::resolve(&TessellationSettings::default(), 10.0);
        assert_eq!(unset.chord_tolerance, 10.0 * DEFAULT_CHORD_FRACTION);
        assert_eq!((unset.normal_tolerance, unset.max_edge_length), (0.0, 0.0));
        let rel = FacetSettings::resolve(
            &TessellationSettings {
                surface_tolerance: 0.001,
                surface_tolerance_relative: true,
                max_edge_length: 0.5,
                max_edge_length_relative: true,
                normal_tolerance: 15.0,
                ..TessellationSettings::default()
            },
            10.0,
        );
        assert!((rel.chord_tolerance - 0.01).abs() < 1e-15);
        assert!((rel.max_edge_length - 5.0).abs() < 1e-15);
        assert!((rel.normal_tolerance - 15f64.to_radians()).abs() < 1e-15);
        let abs = FacetSettings::resolve(
            &TessellationSettings {
                surface_tolerance: 0.02,
                max_edge_length: 3.0,
                ..TessellationSettings::default()
            },
            10.0,
        );
        assert_eq!((abs.chord_tolerance, abs.max_edge_length), (0.02, 3.0));
    }

    #[test]
    fn unwrap_reports_winding() {
        let tau = std::f64::consts::TAU;
        let mut v: Vec<f64> = (0..8).map(|k| (k as f64 * tau / 8.0) % tau).collect();
        assert_eq!(unwrap(&mut v, Some(tau)).abs(), 1);
        let mut w = vec![0.1, 0.2, 0.3, 0.2];
        assert_eq!(unwrap(&mut w, Some(tau)), 0);
    }

    #[test]
    fn a_loop_through_a_pole_runs_along_the_pole_line() {
        let body = TemporaryBRepManager::get()
            .create_sphere(Point3::new(0.0, 0.0, 0.0), 1.0)
            .unwrap();
        let f = body.faces()[0];
        let surface = &body.topology().face(f).unwrap().surface;
        let (ur, vr) = (surface.u_range(), surface.v_range());
        let at = |q: Point2| eval_surface(surface, q).unwrap().0;
        // The sphere's latitude is its first parameter: the line u = start collapses to the
        // south pole, and the free parameter there is the second (the longitude).
        assert!(
            at(Point2::new(ur.start, vr.start))
                .distance_to(at(Point2::new(ur.start, vr.start + 1.0)))
                < 1e-9
        );
        let pole = |v: f64| Point2::new(ur.start, v);
        let mid = |v: f64| Point2::new(0.5 * (ur.start + ur.end), v);
        let (v1, v2) = (vr.start + 0.2, vr.start + 1.2);
        // A spherical triangle: the pole, then two points on the equator.
        let uv = [pole(vr.start + 0.7), mid(v1), mid(v2)];
        let pts: Vec<Point3> = uv.iter().map(|&q| at(q)).collect();
        let (p2, uv2) = open_poles(surface, &pts, &uv);
        assert_eq!(p2.len(), 4);
        assert_eq!(uv2.len(), 4);
        // The pole becomes two points: one with the parameter the loop arrives with (from
        // the last point) and one with the parameter it leaves with (to the first).
        assert_eq!(uv2[0], pole(v2));
        assert_eq!(uv2[1], pole(v1));
        assert_eq!(&uv2[2..], &uv[1..]);
        assert_eq!(p2[0], pts[0]);
        assert_eq!(p2[1], pts[0]);
        // A loop away from any pole is left as it is.
        let plain = [uv[1], uv[2], Point2::new(0.3, v1 + 0.5)];
        let pp: Vec<Point3> = plain.iter().map(|&q| at(q)).collect();
        assert_eq!(open_poles(surface, &pp, &plain).1, plain.to_vec());
    }

    #[test]
    fn ear_clip_keeps_every_boundary_edge_of_a_rounded_straight_side() {
        // A 2π × √10 rectangle whose top side has 50 points, one of them a rounding step
        // below the line: the clipper must not cut across the side.
        let top = 10f64.sqrt();
        let mut uv = Vec::new();
        for k in 0..=20 {
            uv.push(Point2::new(
                std::f64::consts::PI * (1.0 + k as f64 / 10.0),
                0.0,
            ));
        }
        for k in (0..50).rev() {
            let x = std::f64::consts::PI * (1.0 + 2.0 * k as f64 / 49.0);
            let y = if k == 30 { top - 4.4e-16 } else { top };
            uv.push(Point2::new(x, y));
        }
        // The top side runs from u = 3π down to u = π; its first point sits above the last
        // bottom point.
        let ring: Vec<usize> = (0..uv.len()).collect();
        let tris = ear_clip(&uv, &ring);
        let edges: HashSet<(usize, usize)> = tris
            .iter()
            .flat_map(|t| [(t[0], t[1]), (t[1], t[2]), (t[2], t[0])])
            .collect();
        let n = ring.len();
        for k in 0..n {
            assert!(
                edges.contains(&(ring[k], ring[(k + 1) % n])),
                "edge {k} lost"
            );
        }
        let area: f64 = tris
            .iter()
            .map(|t| cross(uv[t[0]], uv[t[1]], uv[t[2]]) / 2.0)
            .sum();
        assert!(
            (area - 2.0 * std::f64::consts::PI * top).abs() < 1e-9,
            "area {area}"
        );
        assert!(
            tris.iter()
                .all(|t| cross(uv[t[0]], uv[t[1]], uv[t[2]]) > 0.0)
        );
    }
}
