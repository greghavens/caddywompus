//! Which side of each loop a face lies on, found in the surface's parameter plane: the
//! kernel's own loops do not all run the same way round, and the records need every loop
//! with the face on its left.

use std::collections::HashMap;

use cw_geom::Surface;
use cw_math::eval::{CurveEvaluator, SurfaceEvaluator};
use cw_math::{Point2, Point3};
use cw_topology::{EdgeId, FaceId, LoopId, Topology};

use super::{failed, invalid};
use crate::acis::Result;

/// The chord tolerance (cm) of the edge polylines the loop sides are judged from.
pub(crate) const SENSE_CHORD: f64 = 1e-2;

/// One loop in the parameter plane: signed area, winding in u and v, mean u and v.
type LoopShape = (f64, i64, i64, f64, f64);

/// For each loop of `face` (in kernel order): true when the face lies to the left of the
/// loop as its co-edges run, seen against the surface normal (the sense a face bound
/// of an exchange file records). Closed loops: the loop enclosing the largest parameter area is the outer
/// one and must run counter-clockwise, the others clockwise. Loops that wind around a
/// periodic direction: the face lies towards the other winding loop, or towards the
/// pole a single winding loop closes against. Degenerate (single-point) loops report true.
///
/// # Errors
/// A loop point that cannot be mapped to the surface.
pub fn loop_senses(topo: &Topology, face: FaceId) -> Result<Vec<bool>> {
    let f = topo.face(face).ok_or_else(|| invalid("dangling face"))?;
    let surface = &f.surface;
    let (pu, pv) = (period_u(surface), period_v(surface));
    let mut strokes: HashMap<EdgeId, Vec<Point3>> = HashMap::new();
    for &l in topo.face_loops(face) {
        for &ce in topo.loop_coedges(l) {
            if let Some(co) = topo.coedge(ce)
                && let std::collections::hash_map::Entry::Vacant(e) = strokes.entry(co.edge)
            {
                e.insert(edge_polyline(topo, co.edge, SENSE_CHORD)?);
            }
        }
    }
    // Per loop: (signed area, winding u, winding v, mean u, mean v), or None for a point.
    let mut info: Vec<Option<LoopShape>> = Vec::new();
    let mut poles: Vec<Point2> = Vec::new();
    for &l in topo.face_loops(face) {
        let pts = loop_polyline(topo, l, &strokes);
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
                .map_err(|e| failed(format!("surface parameter: {e:?}")))?;
            us.push(uv.x);
            vs.push(uv.y);
        }
        let wu = unwrap_parameters(&mut us, pu);
        let wv = unwrap_parameters(&mut vs, pv);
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

/// Whether the surface's normal is `∂S/∂u × ∂S/∂v` (true) or the opposite (false): the
/// kernel's surfaces of revolution and ruled surfaces take their normal the other way
/// round from planes and splines. Sampled at `uv` and, where the derivatives vanish
/// there (a pole), at points around it.
#[must_use]
pub fn uv_is_right_handed(surface: &Surface, uv: Point2) -> bool {
    let probe = |p: Point2| -> Option<f64> {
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

/// The polyline of one edge from its start vertex to its end vertex, within `chord` of
/// the curve.
///
/// # Errors
/// A dangling edge or a curve that cannot be evaluated.
pub fn edge_polyline(topo: &Topology, id: EdgeId, chord: f64) -> Result<Vec<Point3>> {
    let edge = topo.edge(id).ok_or_else(|| invalid("dangling edge"))?;
    let p0 = topo
        .vertex(edge.start)
        .map(|v| v.point)
        .unwrap_or(Point3::new(0.0, 0.0, 0.0));
    let p1 = topo.vertex(edge.end).map(|v| v.point).unwrap_or(p0);
    // A pole edge has no curve: its polyline is its two ends.
    let Some(curve) = edge.curve.as_ref() else {
        return Ok(vec![p0, p1]);
    };
    let fail = |e| failed(format!("edge evaluation: {e:?}"));
    let mut t0 = curve.parameter_at_point(p0).map_err(fail)?;
    let mut t1 = curve.parameter_at_point(p1).map_err(fail)?;
    if let Some(period) = curve.period() {
        let closed = p0.distance_to(p1) <= 1e-9 || edge.start == edge.end;
        if closed {
            let r = curve.parameter_range();
            t0 = r.start;
            t1 = r.start + period;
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
    curve.strokes(t0, t1, chord, &mut pts).map_err(fail)?;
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
    Ok(pts)
}

/// The points of a loop as its co-edges run, from the polylines of its edges.
#[must_use]
pub fn loop_polyline(
    topo: &Topology,
    l: LoopId,
    strokes: &HashMap<EdgeId, Vec<Point3>>,
) -> Vec<Point3> {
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

/// The period of a surface along u: its own, or the length of its u range when the
/// surface closes on itself there (a spline whose first and last parameter lines
/// coincide, such as the spline form of an elliptic cylinder). Faces on such a surface
/// cross the closing line like a seam.
pub fn period_u(surface: &Surface) -> Option<f64> {
    surface.period_u().or_else(|| closed_length(surface, true))
}

/// As [`period_u`], along v.
pub fn period_v(surface: &Surface) -> Option<f64> {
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

/// Unwraps a closed list of parameters in place; returns the total winding (in periods).
pub fn unwrap_parameters(values: &mut [f64], period: Option<f64>) -> i64 {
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

/// The parameters of a point on or near a surface. A spline surface answers its closest
/// point's parameters (its own lookup refuses a point off the surface by more than the
/// point tolerance, and boundary points sampled from edge curves can be); the analytic
/// surfaces project.
pub fn surface_param(
    surface: &Surface,
    p: Point3,
) -> std::result::Result<Point2, cw_math::eval::EvalError> {
    match surface {
        Surface::Nurbs(n) => Ok(n.closest_parameters(p)),
        other => other.parameter_at_point(p),
    }
}
