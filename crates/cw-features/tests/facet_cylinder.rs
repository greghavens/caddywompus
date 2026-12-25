//! The faceter's per-face driver on an extruded cylinder, against the render's recorded
//! mesh of the same body.

use cw_brep::BRepBody;
use cw_brep::facet::face::{FaceSettings, facet_body};
use cw_features::extrude::{ExtrudeFeatures, FeatureOperations, ProfileGeometry, ProfileShape};
use cw_features::{Component, ValueInput};
use cw_math::{Point3, Vector3};

/// A circle of radius 2 extruded 3: the cylinder the render case built.
fn cylinder() -> BRepBody {
    let mut c = Component::new();
    let p = c.add_profile(ProfileGeometry {
        normal: Vector3::new(0.0, 0.0, 1.0),
        origin: Point3::ORIGIN,
        shape: ProfileShape::Circle {
            center: Point3::ORIGIN,
            radius: 2.0,
        },
    });
    let id = ExtrudeFeatures::add_simple(
        &mut c,
        Some(p),
        Some(ValueInput::Real(3.0)),
        FeatureOperations::NewBodyFeatureOperation,
    )
    .expect("extrude");
    let computed = c.compute_extrude(id).expect("computed");
    BRepBody::from_built_topology(computed.topology.expect("a body"))
}

/// The extruded circle's vertex sits half a turn from the circle's reference direction,
/// where the render's mesh starts its rim.
#[test]
fn extruded_circle_starts_half_a_turn_round() {
    let body = cylinder();
    let topo = body.topology();
    for e in body.edges() {
        let e = topo.edge(e).expect("edge");
        let p = topo.vertex(e.start).expect("vertex").point;
        assert!((p.x + 2.0).abs() < 1e-12 && p.y.abs() < 1e-12, "{p:?}");
    }
}

/// The render meshes the side as 113 columns by 10 rows, two triangles a cell (2,260),
/// and each cap with its 113 rim points and 124 grid points (237 points, 359
/// triangles): the grid's splits on the rim's chords come off again after
/// triangulation.
#[test]
fn cylinder_gets_the_recorded_render_counts() {
    let body = cylinder();
    let d = 41f64.sqrt();
    let s = FaceSettings {
        surface_tol: d / 8192.0,
        normal_tol: 30.0,
        max_edge_length: d * 0.05,
        grid_aspect_ratio: 25.0,
    };
    let faces = facet_body(&body, &s).expect("facets");
    let mut counts: Vec<_> = faces
        .iter()
        .map(|f| (f.triangles.len(), f.positions.len()))
        .collect();
    counts.sort_unstable();
    assert_eq!(counts, vec![(359, 237), (359, 237), (2260, 1243)]);
    for f in &faces {
        for t in &f.triangles {
            let [a, b, c] = t.map(|i| f.positions[i as usize]);
            let n = (b - a).cross(c - a);
            assert!(n.dot(f.normals[t[0] as usize]) > 0.0, "{a:?} {b:?} {c:?}");
        }
    }
}
