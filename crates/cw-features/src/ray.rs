//! Ray casts against registered body geometry: the farthest-body search a
//! through-all extrude side runs (§5.6).
//!
//! A ray meets a face where it meets the face's surface at a point inside the
//! face's loops. The inside test runs in the surface's parameter plane: the
//! loops are sampled, mapped to parameters (unwrapped across a periodic
//! direction, so a loop that runs once around a periodic surface becomes a
//! band edge), and the crossings of a ray in the second parameter direction
//! are counted. A face with no loops covers its whole surface.

use cw_geom::{Curve3D, InfiniteLine3D, Surface};
use cw_math::eval::{CurveEvaluator, SurfaceEvaluator};
use cw_math::{Point2, Point3, Vector3};
use cw_topology::{FaceId, Topology};

/// The samples taken along each curved loop edge.
const CURVE_SAMPLES: usize = 64;

/// The distances along the unit direction `dir` from `origin` at which the
/// ray meets the faces of `topo`, for distances above `min_distance`.
pub(crate) fn ray_hits(
    topo: &Topology,
    origin: Point3,
    dir: Vector3,
    min_distance: f64,
) -> Vec<f64> {
    let Ok(line) = InfiniteLine3D::create(origin, dir) else {
        return Vec::new();
    };
    let mut out = Vec::new();
    for index in 0..topo.parts().faces.len() {
        let Ok(raw) = u32::try_from(index) else {
            break;
        };
        let face = FaceId::new(raw);
        let Some(f) = topo.face(face) else {
            continue;
        };
        let Ok(hits) = line.intersect_with_surface(&f.surface) else {
            continue;
        };
        for hit in hits.as_slice() {
            let t = (*hit - origin).dot(dir);
            if t > min_distance && point_in_face(topo, face, &f.surface, *hit) {
                out.push(t);
            }
        }
    }
    out
}

/// Whether `p` (on the face's surface) lies inside the face's loops.
fn point_in_face(topo: &Topology, face: FaceId, surface: &Surface, p: Point3) -> bool {
    let loops = topo.face_loops(face);
    if loops.is_empty() {
        return true;
    }
    let (period, swap) = periodic_direction(surface);
    let Some(uv) = face_parameter(surface, p, swap) else {
        return false;
    };
    let mut crossings = 0usize;
    for &loop_id in loops {
        let samples = loop_parameters(topo, loop_id, surface, period, swap);
        let m = samples.len();
        if m < 2 {
            continue;
        }
        // A loop that runs once around a periodic direction does not close in
        // the unwrapped plane: its closing segment is replaced by the band
        // edge, so it counts as a crossing line across the whole period.
        for i in 0..m {
            let a = samples[i];
            let mut b = samples[(i + 1) % m];
            if i + 1 == m
                && let Some(t) = period
            {
                let shift = ((a.x - b.x) / t).round() * t;
                b = Point2::new(b.x + shift, b.y);
            }
            crossings += segment_crossings(a, b, uv, period);
        }
    }
    crossings % 2 == 1
}

/// The surface's periodic parameter direction, if any: its period, and whether
/// it is the second direction (the parameters are then swapped so the
/// periodic one comes first).
fn periodic_direction(surface: &Surface) -> (Option<f64>, bool) {
    match (surface.period_u(), surface.period_v()) {
        (Some(t), _) => (Some(t), false),
        (None, Some(t)) => (Some(t), true),
        (None, None) => (None, false),
    }
}

/// The parameters of `p` on the surface, with the periodic direction first.
fn face_parameter(surface: &Surface, p: Point3, swap: bool) -> Option<Point2> {
    let uv = surface.parameter_at_point(p).ok()?;
    Some(if swap { Point2::new(uv.y, uv.x) } else { uv })
}

/// The loop's sample points in the surface's parameter plane, unwrapped
/// across the periodic first direction.
fn loop_parameters(
    topo: &Topology,
    loop_id: cw_topology::LoopId,
    surface: &Surface,
    period: Option<f64>,
    swap: bool,
) -> Vec<Point2> {
    let mut points: Vec<Point3> = Vec::new();
    for &coedge_id in topo.loop_coedges(loop_id) {
        let Some(coedge) = topo.coedge(coedge_id) else {
            continue;
        };
        let Some(edge) = topo.edge(coedge.edge) else {
            continue;
        };
        // A degenerate edge (no curve) adds nothing to the outline.
        let Some(curve) = &edge.curve else {
            continue;
        };
        let mut edge_points = curve_samples(curve);
        if !coedge.forward {
            edge_points.reverse();
        }
        // Each edge's last sample is the next edge's first.
        edge_points.pop();
        points.extend(edge_points);
    }
    let mut out: Vec<Point2> = Vec::with_capacity(points.len());
    for p in points {
        let Some(mut uv) = face_parameter(surface, p, swap) else {
            continue;
        };
        if let (Some(t), Some(prev)) = (period, out.last()) {
            uv = Point2::new(uv.x + ((prev.x - uv.x) / t).round() * t, uv.y);
        }
        out.push(uv);
    }
    out
}

/// Points along a curve: both ends of a line, evenly spaced samples otherwise.
fn curve_samples(curve: &Curve3D) -> Vec<Point3> {
    let range = curve.parameter_range();
    let count = if matches!(curve, Curve3D::Line(_)) {
        1
    } else {
        CURVE_SAMPLES
    };
    (0..=count)
        .filter_map(|k| {
            let s = range.start + (range.end - range.start) * (k as f64 / count as f64);
            curve.point_at(s).ok()
        })
        .collect()
}

/// The crossings of the ray from `p` in the +v direction with the segment
/// `a`–`b` (half-open in u), counting every periodic copy of `p`.
fn segment_crossings(a: Point2, b: Point2, p: Point2, period: Option<f64>) -> usize {
    let copies: Vec<f64> = match period {
        Some(t) => {
            let lo = a.x.min(b.x);
            let first = p.x + ((lo - p.x) / t).floor() * t;
            (0..3).map(|k| first + t * f64::from(k)).collect()
        }
        None => vec![p.x],
    };
    copies
        .into_iter()
        .filter(|&u| {
            if (a.x <= u) == (b.x <= u) {
                return false;
            }
            let s = (u - a.x) / (b.x - a.x);
            a.y + s * (b.y - a.y) > p.y
        })
        .count()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_ray_through_a_box_meets_both_walls() {
        let obb = cw_brep::OrientedBoundingBox3D::create(
            Point3::new(0.0, 0.0, 0.0),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            2.0,
            2.0,
            2.0,
        )
        .unwrap();
        let body = cw_brep::TemporaryBRepManager::get()
            .create_box(&obb)
            .unwrap();
        let mut hits = ray_hits(
            body.topology(),
            Point3::new(0.2, 0.3, -5.0),
            Vector3::new(0.0, 0.0, 1.0),
            1e-6,
        );
        hits.sort_by(f64::total_cmp);
        assert_eq!(hits.len(), 2);
        assert!((hits[0] - 4.0).abs() < 1e-9 && (hits[1] - 6.0).abs() < 1e-9);
        // A ray beside the box misses.
        assert!(
            ray_hits(
                body.topology(),
                Point3::new(3.0, 0.0, -5.0),
                Vector3::new(0.0, 0.0, 1.0),
                1e-6
            )
            .is_empty()
        );
    }

    #[test]
    fn a_ray_across_a_cylinder_meets_the_band() {
        let body = cw_brep::TemporaryBRepManager::get()
            .create_cylinder_or_cone(
                Point3::new(0.0, 0.0, 0.0),
                1.0,
                Point3::new(0.0, 0.0, 4.0),
                1.0,
            )
            .unwrap();
        let mut hits = ray_hits(
            body.topology(),
            Point3::new(-5.0, 0.0, 2.0),
            Vector3::new(1.0, 0.0, 0.0),
            1e-6,
        );
        hits.sort_by(f64::total_cmp);
        assert_eq!(hits.len(), 2);
        assert!((hits[0] - 4.0).abs() < 1e-9 && (hits[1] - 6.0).abs() < 1e-9);
        // Above the band the ray misses the side face.
        assert!(
            ray_hits(
                body.topology(),
                Point3::new(-5.0, 0.0, 5.0),
                Vector3::new(1.0, 0.0, 0.0),
                1e-6
            )
            .is_empty()
        );
    }
}
