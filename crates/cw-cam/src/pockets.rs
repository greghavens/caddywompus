//! Pocket recognition (`RecognizedPocket`, `RecognizedPocketInput`, `RecognizedPockets`).
//!
//! Recognition looks along attack vectors: tool-axis directions pointing from the holder to
//! the cutting tip, into the material where pocket floors lie. When an input has no attack
//! vectors they are filled in from the body: the distinct face directions, kept once each
//! when every component is equal within 1e-12, in ascending (x, y, z) order. Vectors given by
//! the caller are used as they are, one recognition per vector, after normalisation.

use std::cmp::Ordering;

use cw_math::Vector3;

/// Component tolerance of the automatic attack-vector set.
pub const DIRECTION_TOLERANCE: f64 = 1e-12;

/// The ordering of the automatic attack-vector set: lexicographic on x, then y, then z, two
/// components counting as equal when they differ by less than 1e-12.
#[must_use]
pub fn compare_directions(a: &Vector3, b: &Vector3) -> Ordering {
    for (p, q) in [(a.x, b.x), (a.y, b.y), (a.z, b.z)] {
        if (p - q).abs() < DIRECTION_TOLERANCE {
            continue;
        }
        return if p < q {
            Ordering::Less
        } else {
            Ordering::Greater
        };
    }
    Ordering::Equal
}

/// Inserts each direction into an ordered set under [`compare_directions`]: directions equal
/// to one already in the set are dropped (the first one is kept). Opposite directions are
/// distinct.
#[must_use]
pub fn distinct_directions(directions: impl IntoIterator<Item = Vector3>) -> Vec<Vector3> {
    let mut set: Vec<Vector3> = Vec::new();
    for d in directions {
        match set.binary_search_by(|probe| compare_directions(probe, &d)) {
            Ok(_) => {}
            Err(at) => set.insert(at, d),
        }
    }
    set
}

/// A normalised copy of a vector; a zero vector stays zero (it is not rejected).
#[must_use]
pub fn normalize_or_keep(v: Vector3) -> Vector3 {
    let len = (v.x * v.x + v.y * v.y + v.z * v.z).sqrt();
    if len > 0.0 {
        Vector3::new(v.x / len, v.y / len, v.z / len)
    } else {
        v
    }
}

use crate::model::{DesignModel, EntityRef, PlanarLoop};
use crate::selection::PocketRecognitionSettings;

/// A closed pocket machinable from +Z, in setup coordinates (cm).
#[derive(Clone, Debug, PartialEq)]
pub struct RecognizedPocket {
    /// Solid containing the cut.
    pub body: EntityRef,
    /// Opening height.
    pub top: f64,
    /// Outermost floor loop followed by boundaries of protected islands.
    pub boundaries: Vec<PlanarLoop>,
    /// Whether the opening passes all the way through the part.
    pub through: bool,
    /// Diameter for circular openings.
    pub diameter: Option<f64>,
}

const EPS: f64 = 1e-6;

fn same_rim(a: &PlanarLoop, b: &PlanarLoop) -> bool {
    let n = a.points.len();
    if n < 3 || n != b.points.len() {
        return false;
    }
    let close = |(x, y): (f64, f64), (u, v): (f64, f64)| (x - u).hypot(y - v) < EPS;
    b.points.iter().enumerate().any(|(j, &p)| {
        close(a.points[0], p)
            && [false, true].into_iter().any(|reverse| {
                a.points.iter().enumerate().all(|(i, &q)| {
                    close(
                        q,
                        b.points[if reverse {
                            (j + n - i) % n
                        } else {
                            (j + i) % n
                        }],
                    )
                })
            })
    })
}

fn circle_diameter(r: &PlanarLoop) -> Option<f64> {
    let pts = &r.points;
    if pts.len() < 8 {
        return None;
    }
    let (x, y) = pts[0];
    let (a, b) = pts[pts.len() / 3];
    let (u, v) = pts[2 * pts.len() / 3];
    let (a, b, u, v) = (a - x, b - y, u - x, v - y);
    let det = 2. * (a * v - b * u);
    if det.abs() < 1e-16 {
        return None;
    }
    let (p, q) = (a * a + b * b, u * u + v * v);
    let (cx, cy) = ((p * v - q * b) / det, (q * a - p * u) / det);
    let radius = cx.hypot(cy);
    pts.iter()
        .all(|&(px, py)| ((px - x - cx).hypot(py - y - cy) - radius).abs() < EPS)
        .then_some(2. * radius)
}

/// Find straight-walled cavities by matching each horizontal opening to the
/// closest face below it. A matching inner ring on the underside is a through
/// cut. An outer ring on an upward-facing floor can enclose islands.
#[must_use]
pub fn recognize(
    model: &dyn DesignModel,
    body: &EntityRef,
    limits: &PocketRecognitionSettings,
) -> Vec<RecognizedPocket> {
    let mut faces = model.horizontal_faces(body);
    faces.retain(|(_, loops)| !loops.is_empty());
    faces.sort_by(|a, b| b.1[0].z.total_cmp(&a.1[0].z));
    let mut result = vec![];
    for (i, (normal, rings)) in faces.iter().enumerate() {
        if *normal <= 0. {
            continue;
        }
        for opening in rings.iter().filter(|r| r.signed_area() < 0.) {
            let diameter = circle_diameter(opening);
            if diameter.is_some_and(|d| {
                !limits.are_holes_included || d + EPS < limits.minimum_hole_diameter
            }) {
                continue;
            }
            let radius = diameter.unwrap_or(0.) * 0.5;
            if radius + EPS < limits.minimum_corner_radius
                || radius > limits.maximum_corner_radius + EPS
            {
                continue;
            }
            for (nz, lower) in &faces[i + 1..] {
                let depth = opening.z - lower[0].z;
                if depth <= EPS {
                    continue;
                }
                if depth > limits.maximum_pocket_depth + EPS {
                    break;
                }
                let through = *nz < 0.;
                let Some(matched) = lower
                    .iter()
                    .find(|r| (r.signed_area() < 0.) == through && same_rim(opening, r))
                else {
                    continue;
                };
                if depth + EPS >= limits.minimum_pocket_depth {
                    let boundaries = if through {
                        let mut base = matched.clone();
                        base.points.reverse();
                        vec![base]
                    } else {
                        lower.clone()
                    };
                    result.push(RecognizedPocket {
                        body: body.clone(),
                        top: opening.z,
                        boundaries,
                        through,
                        diameter,
                    });
                }
                break;
            }
        }
    }
    result
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn recognition_pairs_a_blind_mill_and_a_through_bore_with_their_own_bottoms() {
        use crate::model::InMemoryModel;
        use cw_brep::{OrientedBoundingBox3D, TemporaryBRepManager};
        use cw_math::Point3;
        let mgr = TemporaryBRepManager::get();
        let block = |center, l, w, h| {
            mgr.create_box(
                &OrientedBoundingBox3D::create(
                    center,
                    Vector3::new(1., 0., 0.),
                    Vector3::new(0., 1., 0.),
                    l,
                    w,
                    h,
                )
                .unwrap(),
            )
            .unwrap()
        };
        let mut part = block(Point3::new(5., 4., 2.), 10., 8., 4.);
        let cutter = block(Point3::new(3., 3., 3.5), 4., 4., 3.);
        assert!(
            mgr.boolean_operation(Some(&mut part), Some(&cutter), 0)
                .unwrap()
        );
        let bore = mgr
            .create_cylinder_or_cone(Point3::new(8., 4., -1.), 1., Point3::new(8., 4., 5.), 1.)
            .unwrap();
        assert!(
            mgr.boolean_operation(Some(&mut part), Some(&bore), 0)
                .unwrap()
        );
        let mut model = InMemoryModel::new();
        let body = model.add_brep_body("stock", &part);
        let mut cfg = PocketRecognitionSettings::default();
        let found = recognize(&model, &body, &cfg);
        assert_eq!(
            found.len(),
            1,
            "{:?}",
            model
                .horizontal_faces(&body)
                .iter()
                .map(|(z, l)| (
                    *z,
                    l.iter()
                        .map(|r| (r.z, r.signed_area(), r.points.len()))
                        .collect::<Vec<_>>()
                ))
                .collect::<Vec<_>>()
        );
        assert!(!found[0].through);
        assert_eq!(found[0].top, 4.);
        assert_eq!(found[0].boundaries[0].z, 2.);
        cfg.are_holes_included = true;
        cfg.minimum_pocket_depth = 2.5;
        let through = recognize(&model, &body, &cfg);
        assert_eq!(through.len(), 1);
        assert!(through[0].through);
        assert!((through[0].diameter.unwrap() - 2.).abs() < EPS);
        assert!(through[0].boundaries[0].signed_area() > 3.);
        cfg.minimum_hole_diameter = 2.1;
        assert!(recognize(&model, &body, &cfg).is_empty());
    }

    #[test]
    fn automatic_directions_are_sorted_and_merged_within_tolerance() {
        let v = Vector3::new;
        let set = distinct_directions([
            v(0.0, 0.0, 1.0),
            v(0.0, 0.0, -1.0),
            v(1.0, 0.0, 0.0),
            v(0.0, 0.0, 1.0 + 5e-13),
            v(-1.0, 0.0, 0.0),
            v(0.0, 2e-12, 1.0),
        ]);
        assert_eq!(
            set,
            vec![
                v(-1.0, 0.0, 0.0),
                v(0.0, 0.0, -1.0),
                v(0.0, 0.0, 1.0),
                v(0.0, 2e-12, 1.0),
                v(1.0, 0.0, 0.0),
            ]
        );
        assert_eq!(
            compare_directions(&v(0.0, 0.0, 1.0), &v(9e-13, 0.0, 1.0)),
            Ordering::Equal
        );
    }

    #[test]
    fn normalisation_keeps_zero_vectors() {
        let n = normalize_or_keep(Vector3::new(0.0, 3.0, 4.0));
        assert!((n.y - 0.6).abs() < 1e-15 && (n.z - 0.8).abs() < 1e-15);
        assert_eq!(
            normalize_or_keep(Vector3::new(0.0, 0.0, 0.0)),
            Vector3::new(0.0, 0.0, 0.0)
        );
    }
}
