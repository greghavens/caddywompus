//! The face a body is nested on when none is authored: the body's largest planar face.
//!
//! Among the body's planar faces the one with the largest outer area wins (the area its outer
//! loop encloses, holes not subtracted). Outer areas within 1e-5 cm² of each other tie, and the
//! face's own area decides; areas within 1e-5 cm² tie again, and the larger angle between the
//! face normal and `(1, s, 1)` decides, where `s` is 1 in a Y-up scene and −1 in a Z-up one. A
//! face replaces the current choice only when it is strictly ahead, so of exact ties the first
//! face in the body's order stays. The comparison starts from zero areas and a zero angle.

use cw_brep::BRepBody;
use cw_geom::Surface;
use cw_math::eval::{CurveEvaluator, SurfaceEvaluator};
use cw_math::{Point3, Vector3};
use cw_topology::FaceId;

/// Areas closer than this (cm²) count as equal when faces are compared.
const AREA_TIE: f64 = 1e-5;

/// Gauss–Legendre nodes and weights on [−1, 1], eight points.
const GAUSS: [(f64, f64); 8] = [
    (-0.960_289_856_497_536_2, 0.101_228_536_290_376_26),
    (-0.796_666_477_413_626_7, 0.222_381_034_453_374_47),
    (-0.525_532_409_916_329, 0.313_706_645_877_887_3),
    (-0.183_434_642_495_649_8, 0.362_683_783_378_362),
    (0.183_434_642_495_649_8, 0.362_683_783_378_362),
    (0.525_532_409_916_329, 0.313_706_645_877_887_3),
    (0.796_666_477_413_626_7, 0.222_381_034_453_374_47),
    (0.960_289_856_497_536_2, 0.101_228_536_290_376_26),
];

/// Sub-intervals each edge is integrated over.
const PIECES: usize = 64;

/// A planar face's normal as the body sees it (against the surface when the face is reversed),
/// or `None` for a face that is not planar.
fn planar_normal(body: &BRepBody, face: FaceId) -> Option<Vector3> {
    let f = body.face(face)?;
    let Surface::Plane(plane) = &f.surface else {
        return None;
    };
    let n = plane.normal();
    Some(if body.is_param_reversed(face) { -n } else { n })
}

/// The area a loop of a planar face encloses (cm²), integrated along its edge curves:
/// half of `∮ n · ((p − p₀) × dp)`. `None` when an edge cannot be evaluated.
fn loop_area(body: &BRepBody, lp: cw_topology::LoopId, n: Vector3) -> Option<f64> {
    let topo = body.topology();
    let mut origin: Option<Point3> = None;
    let mut twice = 0.0;
    for &co in topo.loop_coedges(lp) {
        let coedge = topo.coedge(co)?;
        let edge = topo.edge(coedge.edge)?;
        let Some(curve) = &edge.curve else {
            continue;
        };
        let range = edge.range.unwrap_or_else(|| curve.parameter_range());
        if !(range.start.is_finite() && range.end.is_finite()) {
            return None;
        }
        // The edge's own direction along the curve, then the co-edge's along the edge.
        let sense = if edge.reversed == coedge.forward {
            -1.0
        } else {
            1.0
        };
        let p0 = *origin.get_or_insert(curve.evaluate(range.start, 0).ok()?.point);
        let width = (range.end - range.start) / PIECES as f64;
        for k in 0..PIECES {
            let a = range.start + width * k as f64;
            let half = 0.5 * width;
            for &(x, w) in &GAUSS {
                let d = curve.evaluate(a + half * (x + 1.0), 1).ok()?;
                let r = d.point - p0;
                twice += sense * w * half * n.dot(r.cross(d.d1));
            }
        }
    }
    Some(0.5 * twice)
}

/// The face's area and its outer area (cm²): the face's own area, and the largest area one of
/// its loops encloses.
fn face_areas(body: &BRepBody, face: FaceId, n: Vector3) -> Option<(f64, f64)> {
    let area = body.face_evaluator(face)?.area().ok()?;
    let f = body.face(face)?;
    let mut outer = 0.0_f64;
    for &lp in &f.loops {
        outer = outer.max(loop_area(body, lp, n)?.abs());
    }
    if f.loops.len() < 2 {
        outer = area;
    }
    Some((area, outer))
}

/// The angle between two vectors, 0 to π.
fn angle_between(a: Vector3, b: Vector3) -> f64 {
    let la = a.length();
    let lb = b.length();
    if la == 0.0 || lb == 0.0 {
        return 0.0;
    }
    (a.dot(b) / (la * lb)).clamp(-1.0, 1.0).acos()
}

/// The body's largest planar face per the module rule, with the transform of the occurrence it
/// is seen through applied to face normals (`to_world`, identity for none). `z_up` is the
/// scene's orientation. `None` when the body has no planar face.
#[must_use]
pub fn largest_area_planar_face(
    body: &BRepBody,
    to_world: impl Fn(Vector3) -> Vector3,
    z_up: bool,
) -> Option<FaceId> {
    let reference = Vector3::new(1.0, if z_up { -1.0 } else { 1.0 }, 1.0);
    let (mut best_outer, mut best_area, mut best_angle) = (0.0, 0.0, 0.0);
    let mut best = None;
    for face in body.faces() {
        let Some(n) = planar_normal(body, face) else {
            continue;
        };
        let Some((area, outer)) = face_areas(body, face, n) else {
            continue;
        };
        let angle = angle_between(to_world(n), reference);
        let ahead = if (best_outer - outer).abs() >= AREA_TIE {
            outer > best_outer
        } else if (area - best_area).abs() >= AREA_TIE {
            area > best_area
        } else {
            angle > best_angle
        };
        if ahead {
            best = Some(face);
            (best_outer, best_area, best_angle) = (outer, area, angle);
        }
    }
    best
}

#[cfg(test)]
mod tests {
    use super::*;
    use cw_brep::{OrientedBoundingBox3D, TemporaryBRepManager};

    fn block(l: f64, w: f64, h: f64) -> BRepBody {
        let obb = OrientedBoundingBox3D::create(Point3::ORIGIN, Vector3::X, Vector3::Y, l, w, h)
            .expect("a valid box");
        TemporaryBRepManager::get()
            .create_box(&obb)
            .expect("the box builds")
    }

    fn normal(body: &BRepBody, face: FaceId) -> Vector3 {
        planar_normal(body, face).expect("a planar face")
    }

    #[test]
    fn the_largest_face_wins_and_the_angle_breaks_a_tie() {
        let body = block(10.0, 4.0, 1.0);
        let pick = |z_up| largest_area_planar_face(&body, |v| v, z_up).expect("a face");
        // Top and bottom tie on both areas; the normal further from (1, ±1, 1) wins, −Z.
        assert_eq!(normal(&body, pick(false)).z, -1.0);
        assert_eq!(normal(&body, pick(true)).z, -1.0);
        // Seen through a transform that turns Z into −Z, the other face wins.
        let flipped = largest_area_planar_face(&body, |v| -v, false).expect("a face");
        assert_eq!(normal(&body, flipped).z, 1.0);
    }

    #[test]
    fn outer_area_ignores_holes() {
        let mut plate = block(10.0, 10.0, 1.0);
        let hole = TemporaryBRepManager::get()
            .create_cylinder_or_cone(
                Point3::new(0.0, 0.0, -1.0),
                4.5,
                Point3::new(0.0, 0.0, 1.0),
                4.5,
            )
            .expect("the cylinder builds");
        TemporaryBRepManager::get()
            .boolean_operation(Some(&mut plate), Some(&hole), 0)
            .expect("the cut succeeds");
        let face = largest_area_planar_face(&plate, |v| v, false).expect("a face");
        let n = normal(&plate, face);
        assert_eq!(n.z.abs(), 1.0);
        let (area, outer) = face_areas(&plate, face, n).expect("areas");
        let hole_area = std::f64::consts::PI * 4.5 * 4.5;
        assert!((outer - 100.0).abs() < 1e-9, "{outer}");
        assert!((area - (100.0 - hole_area)).abs() < 1e-9, "{area}");
    }

    #[test]
    fn a_cone_nests_on_its_base() {
        let rod = TemporaryBRepManager::get()
            .create_cylinder_or_cone(Point3::ORIGIN, 1.0, Point3::new(0.0, 0.0, 2.0), 0.0)
            .expect("the cone builds");
        // A cone has one planar face, its base.
        let face = largest_area_planar_face(&rod, |v| v, false).expect("the base");
        assert_eq!(normal(&rod, face).z, -1.0);
    }
}
